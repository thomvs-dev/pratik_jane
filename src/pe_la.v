// pe_la: logic analyzer capture engine (R7, docs/la.md).
// implements R-LA (v2 "Logic-analyzer mode", v3 SC-16 priority owner > LA > host)
//
// Captures the 16-pin input space into a ring region of DMEM as 32-bit words:
//   event  {pins[15:0], 0, dt[14:0]}          (edge mode: a masked pin changed; sample mode: every tick)
//   marker {tag[7:0], 6'b0, thread[1:0], 1, dt[14:0]}   (TRIG instruction)
// dt counts ticks since the previous word (saturating; a word is forced at 0x7FFF).
// Triggers: TRIG from any thread, or FORCE from a CSR write (thread or host). Pattern
// triggers come from the match unit (v3 section 13), not from here.
// Words go through a 2-entry FIFO and are written only in DMEM cycles no thread uses.
// A word that finds the FIFO full is dropped and sets OVF; threads are never delayed.
`default_nettype none

module pe_la (
    input  wire        clk,
    input  wire        rst,
    input  wire [15:0] time16,
    input  wire [15:0] pins,

    // CSR write (thread in EX or host), offset 0-7 = LA_CFG..LA_TTIME
    input  wire        we,
    input  wire [2:0]  wa,
    input  wire [15:0] wd,
    input  wire [2:0]  ra,
    output reg  [15:0] rd,

    // instructions in EX
    input  wire        trig_v,
    input  wire [7:0]  trig_tag,
    input  wire [1:0]  trig_thr,
    input  wire        arm_v,
    input  wire        stop_v,

    // DMEM write port (used only when mem_free)
    input  wire        mem_free,
    output wire        mem_we,
    output wire [8:0]  mem_addr,
    output wire [31:0] mem_din,
    output wire        done             // DONE and the FIFO drained (ATTN source)
);
    localparam [1:0] S_IDLE = 2'd0, S_ARMED = 2'd1, S_TRIG = 2'd2, S_DONE = 2'd3;

    reg  [1:0]  st;
    reg         mode;
    reg  [3:0]  sz;
    reg  [7:0]  pre;
    reg  [15:0] mask;
    reg  [8:0]  base;
    reg  [9:0]  post_cfg;
    reg  [7:0]  pcnt;
    reg  [14:0] cnt;
    reg  [15:0] last;
    reg         first, ovf, wrap;
    reg  [9:0]  post;
    reg  [8:0]  pptr, wptr, tidx;
    reg  [15:0] ttime;
    reg  [31:0] f0, f1;
    reg  [1:0]  fcnt;

    wire [3:0]  szc  = (sz > 4'd9) ? 4'd9 : sz;
    wire [8:0]  msk  = ~(9'h1FF << szc);
    wire        act  = (st == S_ARMED) || (st == S_TRIG);
    wire        tick = act && pcnt == 8'd0;
    wire [14:0] cnt_n = (tick && cnt != 15'h7FFF) ? cnt + 15'd1 : cnt;
    wire        chg  = |((pins ^ last) & mask);
    wire        mark = act && trig_v;
    wire        ev   = act && (first || (tick && (mode || chg || cnt_n == 15'h7FFF)));
    wire        want = mark || ev;
    wire        full = fcnt == 2'd2;
    wire        push = want && !full;
    wire        drain = fcnt != 2'd0 && mem_free;
    wire [31:0] word = mark ? {trig_tag, 6'd0, trig_thr, 1'b1, cnt_n}
                            : {pins, 1'b0, first ? 15'd0 : cnt_n};

    wire        c_wr  = we && wa == 3'd4;
    wire        w_arm = arm_v || (c_wr && wd[0]);
    wire        w_stop = stop_v || (c_wr && wd[1]);
    wire        trig  = st == S_ARMED && (trig_v || (c_wr && wd[2]));
    wire [8:0]  pnext = (pptr + 9'd1) & msk;

    assign mem_we   = drain;
    assign mem_addr = (base & ~msk) | wptr;
    assign mem_din  = f0;
    assign done     = st == S_DONE && fcnt == 2'd0;

    always @(*) begin
        case (ra)
            3'd0:    rd = {pre, 3'd0, sz, mode};
            3'd1:    rd = mask;
            3'd2:    rd = {7'd0, base};
            3'd3:    rd = {6'd0, post_cfg};
            3'd4:    rd = {11'd0, fcnt != 2'd0, wrap, ovf, st};
            3'd5:    rd = {7'd0, wptr};
            3'd6:    rd = {7'd0, tidx};
            default: rd = ttime;
        endcase
    end

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            st <= S_IDLE; mode <= 1'b0; sz <= 4'd0; pre <= 8'd0; mask <= 16'd0; base <= 9'd0;
            post_cfg <= 10'd0; pcnt <= 8'd0; cnt <= 15'd0; last <= 16'd0; first <= 1'b0;
            ovf <= 1'b0; wrap <= 1'b0; post <= 10'd0; pptr <= 9'd0; wptr <= 9'd0; tidx <= 9'd0;
            ttime <= 16'd0; f0 <= 32'd0; f1 <= 32'd0; fcnt <= 2'd0;
        end else begin
            if (we && wa == 3'd0) begin mode <= wd[0]; sz <= wd[4:1]; pre <= wd[15:8]; end
            if (we && wa == 3'd1) mask <= wd;
            if (we && wa == 3'd2) base <= wd[8:0];
            if (we && wa == 3'd3) post_cfg <= wd[9:0];

            if (w_arm) begin
                st <= S_ARMED; fcnt <= 2'd0; pptr <= 9'd0; wptr <= 9'd0; ovf <= 1'b0; wrap <= 1'b0;
                first <= 1'b1; cnt <= 15'd0; pcnt <= 8'd0; tidx <= 9'd0;
            end else begin
                // FIFO: head f0 drains to DMEM, a pushed word goes behind what stays
                if (drain) begin f0 <= f1; wptr <= (wptr + 9'd1) & msk; end
                if (push) begin
                    if (fcnt == 2'd0 || (fcnt == 2'd1 && drain)) f0 <= word; else f1 <= word;
                end
                fcnt <= fcnt + {1'b0, push} - {1'b0, drain};
                if (push) begin
                    pptr <= pnext;
                    if (pptr == msk) wrap <= 1'b1;
                    cnt <= 15'd0;
                    if (!mark) begin last <= pins; first <= 1'b0; end
                end else begin
                    cnt <= cnt_n;
                end
                if (want && full) ovf <= 1'b1;
                if (act) pcnt <= tick ? pre : pcnt - 8'd1;

                if (w_stop) begin
                    if (st != S_IDLE) st <= S_DONE;
                end else if (trig) begin
                    st    <= (post_cfg == 10'd0) ? S_DONE : S_TRIG;
                    post  <= post_cfg;
                    tidx  <= (push && !mark) ? pnext : pptr;
                    ttime <= time16;
                end else if (st == S_TRIG && push) begin
                    post <= post - 10'd1;
                    if (post == 10'd1) st <= S_DONE;
                end
            end
        end
    end
endmodule
