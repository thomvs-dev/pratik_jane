// pe_lcu: the shared line-coding unit (R6). Behaviour contract: docs/lcu.md.
// implements R-HELP-02 (NRZI, bit stuffing, SE0/EOP, Manchester encode, skip-time decode)
//
// Works on one attached port (selected in the core). Inputs are that port's pre-stall
// signals; the outputs go back to that port only: a stall of the current tick, the decoded
// RX bit, Manchester RX ticks, EOP and STUFFERR, and the coded values of window bits 0 and 1.
`default_nettype none

module pe_lcu (
    input  wire        clk,
    input  wire        rst,

    input  wire        we,
    input  wire [1:0]  wa,              // 0 CFG, 1 SBITS, 2 TPIDL, 3 STAT (W1C SYNC)
    input  wire [15:0] wd,
    input  wire [1:0]  ra,
    output reg  [15:0] rd,
    output wire [1:0]  port_o,

    // attached port, this cycle (pre-stall)
    input  wire        p_shift1,        // SHIFT mode, 1 pin per shift
    input  wire        p_idle,          // PMODE[14]
    input  wire        p_tick,          // divider tick
    input  wire        p_tx,            // TX active
    input  wire        p_rx,            // RX active
    input  wire        p_ld,            // a TX transfer starts (first word loaded)
    input  wire        p_ldb,           // its first data bit
    input  wire        p_txev,          // the tick puts a new data bit on the wire (shift or next word)
    input  wire        p_txb,           // that bit
    input  wire        p_txend,         // the tick ends the transfer
    input  wire        p_s0, p_s1,      // RX samples of window bits 0, 1
    input  wire        p_w0, p_w1,      // input window bits 0, 1 now
    input  wire        p_w0prev,        // window bit 0 last cycle

    output wire        on,
    output wire        stall,
    output wire        rxsel,           // Manchester RX: RX ticks come from rxtick
    output wire        rxtick,
    output wire        rxbit,
    output wire        eop,
    output wire        serr,
    output wire        diff,
    output reg         o0,
    output reg         o1
);
`include "pe_isa.vh"

    reg [15:0] cfg;
    reg [7:0]  sbits;
    reg [3:0]  tpidl;
    wire [2:0] mode   = cfg[2:0];
    wire       eop_en = cfg[3];
    assign     port_o = cfg[5:4];
    assign     diff   = cfg[6];
    wire       sync_en = cfg[7];
    wire [2:0] runl   = cfg[10:8];
    wire [4:0] skip   = cfg[15:11];

    wire m12 = (mode == LM_NRZI) || (mode == LM_USB);
    wire m2  = (mode == LM_USB);
    wire m3  = (mode == LM_CAN);
    wire m4  = (mode == LM_MANCH);
    assign on = (m12 || m3 || m4) && p_shift1;

    // ---------------- TX ----------------
    reg       lvl, lastb, half, cur;
    reg [2:0] run;
    reg [7:0] dcnt;
    reg [3:0] ext;
    wire st_on = (m2 || m3) && runl != 3'd0 && (sbits == 8'd0 || dcnt <= sbits);
    wire t_go  = on && p_tx && p_tick;
    wire c1 = t_go && m4 && half;
    wire c2 = t_go && !c1 && st_on && run == runl;
    wire c3 = t_go && !c1 && !c2 && p_txend && eop_en &&
              ((m12 && ext < 4'd3) || (m4 && ext < tpidl));
    wire tx_stall = c1 | c2 | c3;
    wire snd   = on && (p_ld || (t_go && !tx_stall && p_txev));
    wire sd    = p_ld ? p_ldb : p_txb;
    wire b_lvl = p_ld ? p_idle : lvl;
    wire [2:0] b_run  = p_ld ? 3'd0 : run;
    wire [7:0] b_dcnt = p_ld ? 8'd0 : dcnt;

    // ---------------- RX (MODE 1-3) ----------------
    reg       prv, rlast;
    reg [2:0] rrun;
    reg [7:0] rcnt;
    wire rx_only = on && p_rx && !p_tx;
    wire r_go    = rx_only && p_tick && !m4;
    wire d       = m12 ? (p_s0 == prv) : p_s0;
    wire rst_on  = (m2 || m3) && runl != 3'd0 && (sbits == 8'd0 || rcnt <= sbits);
    wire eop_c   = r_go && eop_en && diff && m12 && !p_s0 && !p_s1;
    wire drop    = r_go && !eop_c && rst_on && rrun == runl;
    wire dlv     = r_go && !eop_c && !drop;
    assign serr  = drop && (m2 ? d : (d == rlast));

    // ---------------- RX (MODE 4, skip-time Manchester) ----------------
    reg [4:0] skc;
    reg [5:0] idl;
    reg       seen, synced, hlast, syncf;
    wire man   = rx_only && m4;
    wire aedge = man && skc == 5'd0 && (p_w0 != p_w0prev);
    wire man_eop = man && eop_en && seen && !aedge && idl >= {skip, 1'b0};
    assign rxsel  = man;
    assign rxtick = aedge && (!sync_en || synced);
    assign rxbit  = m4 ? p_w0 : d;
    assign eop    = eop_c | man_eop;
    assign stall  = tx_stall | eop_c | drop;

    // ---------------- pins ----------------
    always @(*) begin
        if (on && p_tx) begin
            if (m4) begin
                if (ext != 4'd0) begin o0 = 1'b1; o1 = 1'b0; end
                else begin o0 = half ? ~cur : cur; o1 = ~o0; end
            end else if (ext == 4'd1 || ext == 4'd2) begin
                o0 = 1'b0; o1 = 1'b0;
            end else if (ext == 4'd3) begin
                o0 = p_idle; o1 = ~p_idle;
            end else begin
                o0 = lvl; o1 = ~lvl;
            end
        end else begin
            o0 = p_idle; o1 = m4 ? p_idle : ~p_idle;
        end
    end

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            cfg <= 16'd0; sbits <= 8'd0; tpidl <= 4'd0;
            lvl <= 1'b0; lastb <= 1'b0; half <= 1'b0; cur <= 1'b0; run <= 3'd0; dcnt <= 8'd0; ext <= 4'd0;
            prv <= 1'b0; rlast <= 1'b0; rrun <= 3'd0; rcnt <= 8'd0;
            skc <= 5'd0; idl <= 6'd0; seen <= 1'b0; synced <= 1'b0; hlast <= 1'b0; syncf <= 1'b0;
        end else begin
            // TX
            if (!p_tx || !on) begin ext <= 4'd0; half <= 1'b0; end
            if (p_ld && on) begin
                lvl <= p_idle; run <= 3'd0; dcnt <= 8'd0; ext <= 4'd0; half <= 1'b0;
            end
            if (c1) half <= 1'b0;
            if (c2) begin
                if (m2) begin lvl <= ~lvl; run <= 3'd0; end
                else    begin lvl <= ~lastb; lastb <= ~lastb; run <= 3'd1; end
            end
            if (c3) ext <= ext + 4'd1;
            if (snd) begin
                dcnt <= (b_dcnt == 8'hFF) ? 8'hFF : b_dcnt + 8'd1;
                if (m12) begin
                    lvl <= b_lvl ^ ~sd;
                    run <= sd ? b_run + 3'd1 : 3'd0;
                end else if (m3) begin
                    lvl <= sd;
                    run <= (b_dcnt == 8'd0 || sd != lastb) ? 3'd1 : b_run + 3'd1;
                    lastb <= sd;
                end else begin
                    cur <= sd; half <= 1'b1;
                end
            end

            // RX, MODE 1-3
            if (!(on && p_rx)) begin
                prv <= p_idle; rrun <= 3'd0; rcnt <= 8'd0; rlast <= 1'b0;
            end else if (p_tick && !m4) begin
                prv <= p_s0;
            end
            if (drop) begin
                if (m2) rrun <= 3'd0;
                else begin rrun <= 3'd1; rlast <= d; end
            end
            if (dlv) begin
                rcnt <= (rcnt == 8'hFF) ? 8'hFF : rcnt + 8'd1;
                if (m12) rrun <= d ? rrun + 3'd1 : 3'd0;
                else begin
                    rrun <= (rcnt == 8'd0 || d != rlast) ? 3'd1 : rrun + 3'd1;
                    rlast <= d;
                end
            end

            // RX, MODE 4
            if (!man) begin
                skc <= 5'd0; idl <= 6'd0; seen <= 1'b0; synced <= 1'b0; hlast <= 1'b0;
            end else begin
                if (skc != 5'd0) skc <= skc - 5'd1;
                if (aedge) begin
                    skc <= skip; idl <= 6'd0; seen <= 1'b1;
                    if (sync_en && !synced) begin
                        if (p_w0 && hlast) begin synced <= 1'b1; syncf <= 1'b1; end
                        hlast <= p_w0;
                    end
                end else if (idl != 6'd63) begin
                    idl <= idl + 6'd1;
                end
            end

            if (we) begin
                case (wa)
                    2'd0: cfg   <= wd;
                    2'd1: sbits <= wd[7:0];
                    2'd2: tpidl <= wd[3:0];
                    default: if (wd[1]) syncf <= 1'b0;
                endcase
            end
            if (aedge && sync_en && !synced && p_w0 && hlast) syncf <= 1'b1;   // set wins
        end
    end

    always @(*) begin
        case (ra)
            2'd0:    rd = cfg;
            2'd1:    rd = {8'd0, sbits};
            2'd2:    rd = {12'd0, tpidl};
            default: rd = {13'd0, on && p_tx && ext != 4'd0, syncf, !p_w0 && !p_w1};
        endcase
    end
endmodule
