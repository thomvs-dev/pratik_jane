// pe_crc: one programmable CRC unit, 4 bits per cycle (R6). Behaviour contract: docs/crc.md.
// implements R-HELP-01 (CRC), v3 3.5 (CRCBUSY status), SC-13
//
// The core decides ownership (SC-2) and the CRCBUSY block; this unit only sees accepted
// operations: CSR writes, CRCCLR, instruction feeds (data already in LSB-first feed order)
// and the snoop bit events of the four ports.
`default_nettype none

module pe_crc #(
    parameter W = 32                    // register size: 16 (unit A) or 32 (unit B)
) (
    input  wire        clk,
    input  wire        rst,

    input  wire        we,              // CSR write (thread EX or host)
    input  wire        we_host,         // host write: also drops a feed in progress
    input  wire [2:0]  wa,
    input  wire [15:0] wd,
    input  wire        clr,             // PCTL CRCCLR
    input  wire        feed_v,          // CRC instruction in EX
    input  wire [15:0] feed_d,          // bits in feed order, first bit in [0]
    input  wire [4:0]  feed_n,          // 1..16

    input  wire [3:0]  sn_tx_v,         // port bit events (docs/crc.md "Snoop")
    input  wire [3:0]  sn_tx_b,
    input  wire [3:0]  sn_rx_v,
    input  wire [3:0]  sn_rx_b,

    input  wire [2:0]  ra,
    output reg  [15:0] rd,
    output wire        busy_next        // still busy in the next cycle (RD-stage CRCBUSY)
);
    reg [15:0]  cfg;
    reg [W-1:0] poly, val;
    wire [15:0] poly_hi, val_hi;
    generate if (W > 16) begin : g_hi
        assign poly_hi = poly[W-1:16];
        assign val_hi  = val[W-1:16];
    end else begin : g_nohi
        assign poly_hi = 16'd0;
        assign val_hi  = 16'd0;
    end endgenerate
    // write data for the whole register: LO writes bits 15:0, HI writes 31:16 (W = 32 only)
    wire [31:0] wd_lo = {16'd0, wd};
    wire [31:0] wd_hi = {wd, 16'd0};
    wire [31:0] m_lo  = 32'h0000_FFFF;
    wire [31:0] m_hi  = 32'hFFFF_0000;
    reg [11:0]  fd;                     // feed bits still to process
    reg [3:0]   left;                   // number of them (0..12)
    reg [4:0]   skp;
    reg         sv_q, sb_q;             // registered snoop event

    wire [5:0]  wraw  = {1'b0, cfg[4:0]} + 6'd1;
    wire [5:0]  w     = (wraw > W) ? W[5:0] : wraw;
    wire        refl  = cfg[5];
    wire        ones  = cfg[6];
    wire        snoop = cfg[7];
    wire        sntx  = cfg[8];
    wire [1:0]  sport = cfg[10:9];
    wire [4:0]  skip  = cfg[15:11];

    wire [W:0]   m1   = ({{W{1'b0}}, 1'b1} << w) - 1;
    wire [W-1:0] mask = m1[W-1:0];
    wire [W-1:0] cm   = val & mask;
    wire [W-1:0] pm   = poly & mask;

    assign busy_next = (left > 4'd4);

    // ---------------- one update of up to 4 bits ----------------
    // bits d[0] first; m = 1..4 bits are used
    reg  [3:0]   s_d;
    reg  [2:0]   s_m;
    reg          s_go;
    // top bits for the MSB-first engine: c[w-1-j], pm[w-1-j], 0 below bit 0
    wire [W+3:0] cx = {cm, 4'b0000};
    wire [W+3:0] px = {pm, 4'b0000};
    wire [W+3:0] cxs = cx >> (w - 6'd1);       // cxs[4-j] = c[w-1-j]
    wire [W+3:0] pxs = px >> (w - 6'd1);
    wire t0 = cxs[4], t1 = cxs[3], t2 = cxs[2], t3 = cxs[1];
    wire q0 = pxs[4], q1 = pxs[3], q2 = pxs[2];
    wire r0 = pm[0], r1 = (W > 1) ? pm[1] : 1'b0, r2 = (W > 2) ? pm[2] : 1'b0;
    wire u0 = cm[0], u1 = cm[1], u2 = cm[2], u3 = cm[3];
    // feedback bits of steps 0..3
    wire n0 = s_d[0] ^ t0;
    wire n1 = s_d[1] ^ t1 ^ (n0 & q0);
    wire n2 = s_d[2] ^ t2 ^ (n0 & q1) ^ (n1 & q0);
    wire n3 = s_d[3] ^ t3 ^ (n0 & q2) ^ (n1 & q1) ^ (n2 & q0);
    wire f0 = s_d[0] ^ u0;
    wire f1 = s_d[1] ^ u1 ^ (f0 & r0);
    wire f2 = s_d[2] ^ u2 ^ (f0 & r1) ^ (f1 & r0);
    wire f3 = s_d[3] ^ u3 ^ (f0 & r2) ^ (f1 & r1) ^ (f2 & r0);
    reg  [W-1:0] nv;
    always @(*) begin
        if (refl) begin
            case (s_m)
                3'd1:    nv = (cm >> 1) ^ ({W{f0}} & pm);
                3'd2:    nv = (cm >> 2) ^ ({W{f0}} & (pm >> 1)) ^ ({W{f1}} & pm);
                3'd3:    nv = (cm >> 3) ^ ({W{f0}} & (pm >> 2)) ^ ({W{f1}} & (pm >> 1)) ^ ({W{f2}} & pm);
                default: nv = (cm >> 4) ^ ({W{f0}} & (pm >> 3)) ^ ({W{f1}} & (pm >> 2)) ^ ({W{f2}} & (pm >> 1)) ^
                              ({W{f3}} & pm);
            endcase
        end else begin
            case (s_m)
                3'd1:    nv = (cm << 1) ^ ({W{n0}} & pm);
                3'd2:    nv = (cm << 2) ^ ({W{n0}} & (pm << 1)) ^ ({W{n1}} & pm);
                3'd3:    nv = (cm << 3) ^ ({W{n0}} & (pm << 2)) ^ ({W{n1}} & (pm << 1)) ^ ({W{n2}} & pm);
                default: nv = (cm << 4) ^ ({W{n0}} & (pm << 3)) ^ ({W{n1}} & (pm << 2)) ^ ({W{n2}} & (pm << 1)) ^
                              ({W{n3}} & pm);
            endcase
        end
        nv = nv & mask;
    end

    // ---------------- what this cycle processes ----------------
    wire wr_any   = we || clr;
    wire do_feed  = !wr_any && feed_v && !snoop;
    wire do_left  = !wr_any && !do_feed && left != 4'd0;
    wire do_snoop = !wr_any && !do_feed && !do_left && sv_q && snoop;
    always @(*) begin
        s_go = 1'b0; s_d = 4'd0; s_m = 3'd4;
        if (do_feed) begin
            s_go = 1'b1; s_d = feed_d[3:0]; s_m = (feed_n > 5'd4) ? 3'd4 : feed_n[2:0];
        end else if (do_left) begin
            s_go = 1'b1; s_d = fd[3:0];     s_m = (left > 4'd4) ? 3'd4 : left[2:0];
        end else if (do_snoop && skp == 5'd0) begin
            s_go = 1'b1; s_d = {3'd0, sb_q}; s_m = 3'd1;
        end
    end

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            cfg <= 16'd0; poly <= {W{1'b0}}; val <= {W{1'b0}};
            fd <= 12'd0; left <= 4'd0; skp <= 5'd0; sv_q <= 1'b0; sb_q <= 1'b0;
        end else begin
            sv_q <= snoop && (sntx ? sn_tx_v[sport] : sn_rx_v[sport]);
            sb_q <= sntx ? sn_tx_b[sport] : sn_rx_b[sport];
            if (s_go) val <= nv;
            if (do_feed) begin
                fd   <= feed_d[15:4];
                left <= (feed_n > 5'd4) ? feed_n[3:0] - 4'd4 : 4'd0;
            end else if (do_left) begin
                fd   <= {4'd0, fd[11:4]};
                left <= (left > 4'd4) ? left - 4'd4 : 4'd0;
            end
            if (do_snoop && skp != 5'd0) skp <= skp - 5'd1;
            if (clr) begin
                val  <= ones ? mask : {W{1'b0}};
                skp  <= skip;
                left <= 4'd0;
            end
            if (we) begin
                case (wa)
                    3'd0: cfg  <= wd;
                    3'd1: poly <= (poly & ~m_lo[W-1:0]) | wd_lo[W-1:0];
                    3'd2: poly <= (poly & ~m_hi[W-1:0]) | wd_hi[W-1:0];
                    3'd3: val  <= (val  & ~m_lo[W-1:0]) | wd_lo[W-1:0];
                    3'd4: val  <= (val  & ~m_hi[W-1:0]) | wd_hi[W-1:0];
                    default: ;
                endcase
                if (we_host) left <= 4'd0;
            end
        end
    end

    always @(*) begin
        rd = 16'd0;
        case (ra)
            3'd0: rd = cfg;
            3'd1: rd = poly[15:0];
            3'd3: rd = val[15:0];
            default: ;
        endcase
        if (ra == 3'd2) rd = poly_hi;
        if (ra == 3'd4) rd = val_hi;
    end
`ifdef FORMAL
    // F8 (formal/crc.sby): every update of 1..4 bits equals that many steps of the 1-bit
    // reference LFSR of docs/crc.md, for every width, polynomial, value and engine. Together
    // with the in-order bit feed (fd/left, checked by test_crc's catalog) this is the 4-bit
    // datapath against the 1-bit reference.
    function automatic [W-1:0] ref_step(input [W-1:0] v, input b);
        reg fb;
        begin
            if (refl) begin
                fb = b ^ v[0];
                ref_step = (v >> 1) ^ (fb ? pm : {W{1'b0}});
            end else begin
                fb = b ^ v[w - 6'd1];
                ref_step = ((v << 1) ^ (fb ? pm : {W{1'b0}})) & mask;
            end
        end
    endfunction
    reg [W-1:0] ref_nv;
    integer k;
    always @(*) begin
        ref_nv = cm;
        for (k = 0; k < 4; k = k + 1)
            if (k < s_m) ref_nv = ref_step(ref_nv, s_d[k]);
    end
    always @(*) if (!rst && s_go) assert(nv == ref_nv);

    // F8 end to end: the bits a CRC instruction feeds reach the update above in order, all of
    // them, each once: g_d/g_n is a ghost queue of the instruction's bits; every update takes
    // min(4, left) bits from its head. With the per-update check this makes VAL after an
    // n-bit instruction equal to n steps of the 1-bit reference. A CSR write or CRCCLR in
    // between ends it (the core blocks the owner while busy; a host write drops the rest of
    // the feed, docs/crc.md). The queue lives at most 4 cycles, so a bmc run of depth 6 from
    // an unconstrained start state (fv_crc has no reset) covers every reachable state.
    reg        g_pend = 1'b0;
    reg [15:0] g_d;
    reg [4:0]  g_n;
    wire [2:0] g_m = (g_n > 5'd4) ? 3'd4 : g_n[2:0];
    always @(posedge clk) begin
        if (wr_any) g_pend <= 1'b0;
        else if (do_feed) begin
            g_pend <= feed_n > 5'd4; g_d <= feed_d >> 4; g_n <= feed_n - 5'd4;
        end else if (do_left && g_pend) begin
            g_pend <= g_n > 5'd4; g_d <= g_d >> 4; g_n <= g_n - 5'd4;
        end
    end
    always @(*) if (!rst) begin
        if (do_feed) assert(s_m == ((feed_n > 5'd4) ? 3'd4 : feed_n[2:0]));
        if (g_pend) begin
            assert({1'b0, left} == g_n && fd[11:0] == g_d[11:0]);
            if (!wr_any && !feed_v) assert(do_left && s_go && s_m == g_m &&
                                         ((s_d ^ g_d[3:0]) & ((4'd1 << g_m) - 4'd1)) == 4'd0);
        end
    end
`endif
endmodule
