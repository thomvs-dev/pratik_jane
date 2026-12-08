// pe_match: hybrid match unit (v3 section 13, docs/match.md).
//  * CAM: 4 entries {value, care mask, source, action}. Sources: port 0-3 RX word (at the
//    word end), the 16 input pins (fires when a match starts), or INSN (MATCH rd, rs only).
//    A key in cycle c registers the hit at the end of c; the action fires in c+1.
//  * Sequence trigger: entries 0..S as ordered stages with a per-stage timeout.
//  * DMEM lookup: a port RX word indexes a bitmap or 2-bit table in DMEM. One pending key;
//    reads only in DMEM cycles no thread and no LA write uses (owner > LA > lookup > host).
// Actions: set event flag, LA trigger (tag 0x80+entry, 0x90+lookup result), event PSTART.
`default_nettype none

module pe_match (
    input  wire        clk,
    input  wire        rst,
    // CSR write / read, offset = address - 0x80 (0-19)
    input  wire        we,
    input  wire [4:0]  wa,
    input  wire [15:0] wd,
    input  wire [4:0]  ra,
    output reg  [15:0] rd,
    // keys
    input  wire [3:0]  rxw_v,
    input  wire [63:0] rxw_d,          // port p word in [16p +: 16]
    input  wire [15:0] pins,
    input  wire [15:0] mkey,           // MATCH rs (EX)
    output reg         mhit,
    output reg  [1:0]  midx,
    // actions of this cycle
    output reg  [7:0]  a_flag,
    output reg         a_la,
    output reg  [7:0]  a_tag,
    output reg  [3:0]  a_pst,
    // DMEM lookup read
    input  wire        mem_free,
    output wire        lk_re,
    output wire [8:0]  lk_addr,
    input  wire [31:0] mem_dout
);
    localparam [2:0] S_OFF = 3'd0, S_PINS = 3'd5, S_INSN = 3'd6;
    localparam [2:0] A_FLAG = 3'd1, A_LA = 3'd2, A_PST = 3'd4;

    reg  [15:0] val [0:3];
    reg  [15:0] msk [0:3];
    reg  [8:0]  cfg [0:3];
    reg  [3:0]  h1, mprev;
    reg  [5:0]  hit;
    reg         seq_en;
    reg  [1:0]  seq_n, stage;
    reg  [15:0] seqto, tmr;
    reg  [9:0]  lkbase;
    reg  [12:0] lkcfg;
    reg  [14:0] lkact;
    reg  [1:0]  lk_st;                 // 0 idle, 1 waiting for a DMEM cycle, 2 result
    reg  [12:0] lk_key;                // key bits [12:0]: the table index and LKSTAT use no more
    reg  [1:0]  lk_res;
    reg         lk_valid;

    // ---------------- CAM compare ----------------
    reg  [3:0]  h1_n, m_now;
    integer     k;
    reg  [2:0]  src;
    reg  [15:0] key;
    reg         kv, eq;
    reg  [1:0]  psel;
    always @(*) begin
        mhit = 1'b0; midx = 2'd0; psel = 2'd0;
        for (k = 3; k >= 0; k = k - 1) begin
            src = cfg[k][2:0];
            key = 16'd0; kv = 1'b0;
            psel = src[1:0] - 2'd1;
            // one comparator per entry, shared by its source and MATCH (INSN entries)
            if (src >= 3'd1 && src <= 3'd4) begin key = rxw_d[16 * psel +: 16]; kv = rxw_v[psel]; end
            else if (src == S_PINS) begin key = pins; kv = 1'b1; end
            else key = mkey;
            eq        = ((key ^ val[k]) & msk[k]) == 16'd0;
            m_now[k] = kv && eq;
            h1_n[k]  = (src == S_PINS) ? (m_now[k] && !mprev[k]) : m_now[k];
            if (src == S_INSN && eq) begin mhit = 1'b1; midx = k[1:0]; end
        end
    end

    // ---------------- actions (from registered hits) ----------------
    wire [1:0]  lk_port  = lkcfg[1:0];
    wire        lk_en    = lkcfg[3];
    wire        lk_two   = lkcfg[4];
    wire [3:0]  lk_shift = lkcfg[8:5];
    wire [3:0]  lk_wm1   = lkcfg[12:9];
    // halfword address: bitmap = 16 keys per halfword, 2-bit table = 8 keys per halfword
    wire [9:0]  lk_ha    = lkbase + (lk_two ? lk_key[12:3] : {1'b0, lk_key[12:4]});
    reg         lk_hsel;
    wire [15:0] lk_half  = lk_hsel ? mem_dout[31:16] : mem_dout[15:0];
    wire [3:0]  lk_bit   = lk_two ? {lk_key[2:0], 1'b0} : lk_key[3:0];
    wire [15:0] lk_sh    = lk_half >> lk_bit;
    wire [1:0]  lk_r     = lk_two ? lk_sh[1:0] : {1'b0, lk_sh[0]};
    wire        lk_fire  = lk_st == 2'd2 && lk_r != 2'd0;
    wire [4:0]  lk_slot  = lkact[5 * (lk_r - 2'd1) +: 5];

    reg        adv, done;
    reg [2:0]  act, arg;
    always @(*) begin
        a_flag = 8'd0; a_la = 1'b0; a_tag = 8'd0; a_pst = 4'd0; adv = 1'b0; done = 1'b0;
        act = 3'd0; arg = 3'd0;
        // lookup first, so a CAM LA trigger (lower index first) wins the tag
        if (lk_fire) begin
            case (lk_slot[1:0])
                2'd1: a_flag[lk_slot[4:2]] = 1'b1;
                2'd2: begin a_la = 1'b1; a_tag = {6'b100100, lk_r}; end
                2'd3: a_pst[lk_slot[3:2]] = 1'b1;
                default: ;
            endcase
        end
        for (k = 3; k >= 0; k = k - 1) begin
            if (h1[k]) begin
                act = cfg[k][5:3]; arg = cfg[k][8:6];
                if (seq_en && k[1:0] <= seq_n) begin
                    if (stage == k[1:0]) begin
                        if (k[1:0] == seq_n) done = 1'b1; else begin adv = 1'b1; act = 3'd0; end
                    end else act = 3'd0;
                end
                case (act)
                    A_FLAG: a_flag[arg] = 1'b1;
                    A_LA:   begin a_la = 1'b1; a_tag = {6'b100000, k[1:0]}; end
                    A_PST:  a_pst[arg[1:0]] = 1'b1;
                    default: ;
                endcase
            end
        end
    end

    // ---------------- lookup DMEM read ----------------
    assign lk_re   = lk_st == 2'd1 && mem_free;
    assign lk_addr = lk_ha[9:1];
    wire [15:0] lk_word = rxw_d[16 * lk_port +: 16] >> lk_shift;
    wire [15:0] lk_wmask = (lk_wm1 == 4'd15) ? 16'hFFFF : ((16'd1 << (lk_wm1 + 4'd1)) - 16'd1);
    wire        lk_key_v = lk_en && rxw_v[lk_port];

    // ---------------- CSR read ----------------
    always @(*) begin
        case (ra)
            5'd0, 5'd1, 5'd2, 5'd3:   rd = val[ra[1:0]];
            5'd4, 5'd5, 5'd6, 5'd7:   rd = msk[ra[1:0]];
            5'd8, 5'd9, 5'd10, 5'd11: rd = {7'd0, cfg[ra[1:0]]};
            5'd12: rd = {10'd0, hit};
            5'd13: rd = {11'd0, stage, seq_n, seq_en};
            5'd14: rd = seqto;
            5'd16: rd = {6'd0, lkbase};
            5'd17: rd = {3'd0, lkcfg};
            5'd18: rd = {1'b0, lkact};
            5'd19: rd = {1'b0, lk_valid, lk_st != 2'd0, lk_res, lk_key[10:0]};
            default: rd = 16'd0;
        endcase
    end

    integer i;
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            for (i = 0; i < 4; i = i + 1) begin val[i] <= 16'd0; msk[i] <= 16'd0; cfg[i] <= 9'd0; end
            h1 <= 4'd0; mprev <= 4'd0; hit <= 6'd0; seq_en <= 1'b0; seq_n <= 2'd0; stage <= 2'd0;
            seqto <= 16'd0; tmr <= 16'd0; lkbase <= 10'd0; lkcfg <= 13'd0; lkact <= 15'd0;
            lk_st <= 2'd0; lk_key <= 13'd0; lk_res <= 2'd0; lk_valid <= 1'b0; lk_hsel <= 1'b0;
        end else begin
            h1    <= h1_n;
            mprev <= m_now;

            // sequence trigger
            if (adv) begin
                stage <= stage + 2'd1;
                tmr   <= seqto;
            end else if (done) begin
                stage <= 2'd0;
            end else if (stage != 2'd0 && seqto != 16'd0) begin
                if (tmr <= 16'd1) stage <= 2'd0;
                else tmr <= tmr - 16'd1;
            end

            // lookup
            case (lk_st)
                2'd1: if (mem_free) begin lk_st <= 2'd2; lk_hsel <= lk_ha[0]; end
                2'd2: begin
                    lk_st <= 2'd0; lk_res <= lk_r; lk_valid <= 1'b1;
                end
                default: if (lk_key_v) begin lk_st <= 2'd1; lk_key <= lk_word[12:0] & lk_wmask[12:0]; end
            endcase

            // sticky hits (set wins over a write-1-to-clear in the same cycle)
            if (we && wa == 5'd12) hit <= hit & ~wd[5:0];
            for (i = 0; i < 4; i = i + 1) if (h1[i]) hit[i] <= 1'b1;
            if (lk_fire) hit[4] <= 1'b1;
            if (lk_key_v && lk_st != 2'd0) hit[5] <= 1'b1;

            if (we) begin
                case (wa)
                    5'd0, 5'd1, 5'd2, 5'd3:   val[wa[1:0]] <= wd;
                    5'd4, 5'd5, 5'd6, 5'd7:   msk[wa[1:0]] <= wd;
                    5'd8, 5'd9, 5'd10, 5'd11: cfg[wa[1:0]] <= wd[8:0];
                    5'd13: begin seq_en <= wd[0]; seq_n <= wd[2:1]; stage <= 2'd0; end
                    5'd14: seqto  <= wd;
                    5'd16: lkbase <= wd[9:0];
                    5'd17: lkcfg  <= wd[12:0];
                    5'd18: lkact  <= wd[14:0];
                    default: ;
                endcase
            end
        end
    end

    wire _unused = &{lk_word[15:13], lk_wmask[15:13], 1'b0};
endmodule
