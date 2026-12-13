// pe_port: one timed port (R3: GPIO and SHIFT modes, FIFOs, fractional divider,
// pending timed-op slot, timestamp). Behaviour contract: docs/ports.md.
// implements R-TIME-02, R-TIME-05, R-TIME-06, R-TIME-08, R-PORT-01 (GPIO, SHIFT), R-PORT-02,
// R-PORT-05, R-PORT-06, R-PORT-09, SC-8
//
// All commands come from the core's EX stage for this port's thread (or the host CSR path)
// and act at the end of the cycle. Block decisions are the core's, from the status outputs.
`default_nettype none

module pe_port (
    input  wire        clk,
    input  wire        rst,
    input  wire [15:0] time16,      // TIME[15:0] of this cycle
    input  wire [15:0] pins_in,     // synchronised input space I0-I15

    // EX commands (at most one per cycle)
    input  wire        push_v,
    input  wire [15:0] push_d,
    input  wire        pull_v,
    input  wire        pins_v,      // SETP / OUTP / SETOE (INP is a read)
    input  wire [1:0]  pins_kind,
    input  wire        pins_t,      // timed
    input  wire [15:0] pins_d,      // imm8 or rs
    input  wire        pctl_v,
    input  wire [3:0]  pctl_act,
    input  wire [7:0]  pctl_imm,
    input  wire        pctl_t,      // RD saw this START as timed (PSTART read once, in RD)
    input  wire        setpt_v,
    input  wire [15:0] setpt_d,
    input  wire        csr_we,
    input  wire [3:0]  csr_wa,      // CSR address [3:0] within 0x20-0x2F
    input  wire [15:0] csr_wd,
    input  wire [3:0]  csr_ra,

    // WAIT (from the core's RD stage, docs/ports.md "WAIT")
    input  wire        run_i,       // this port's thread is running (unused: HALT keeps the WAIT watcher armed)
    input  wire        w_arm,       // arm the edge watcher
    input  wire [3:0]  w_pin,
    input  wire        w_fall,      // 0 rise, 1 fall
    input  wire        w_ts,        // write PTS at the edge
    input  wire        w_clr,       // WAIT passed: disarm
    input  wire        w_tsnow,     // level/PAT WAIT with TS passed: PTS = TIME now
    input  wire        w_to,        // WAIT passed by timeout: set TIMEOUT
    output wire        w_armed,
    output wire [4:0]  w_key,       // {pin, fall} the watcher is armed with
    output wire        w_seen,
    output wire        pat_ok,
    output wire [15:0] pt_o,

    // reads
    output wire [15:0] pull_d,      // RX FIFO head
    output wire [15:0] inwin,       // input window
    output wire [15:0] pts_o,
    output reg  [15:0] csr_rd,

    // status for RD-stage block decisions
    output wire        tx_full,
    output wire        rx_empty,
    output wire        busy_o,
    output wire        pend_v_o,
    output wire        pend_start_o,
    output wire        start_at_t,
    output wire        late_o,      // sticky LATE (ATTN source)  // PSTART source is "at T" or "on match event" (timed START waits)

    // match unit (docs/match.md): the RX word at its word end, and the PSTART event
    output wire        rxw_v,
    output wire [15:0] rxw_d,
    input  wire        mt_ev,

    // to the pin mux, already in output-pin space: bit j is this port's value for pin Oj
    // (window bit (j - base) mod 16), 0 outside the window
    output wire [15:0] pin_val,
    output wire [15:0] pin_oe,

    // bit events for CRC snoop (docs/crc.md "Snoop")
    output wire        sn_tx_v,
    output wire        sn_tx_b,
    output wire        sn_rx_v,
    output wire        sn_rx_b,

    // line-coding unit (docs/lcu.md): pre-stall view of this port, and the LCU's answers
    output wire        q_shift1,
    output wire        q_idle,
    output wire        q_tick,
    output wire        q_tx,
    output wire        q_rx,
    output wire        q_ld,
    output wire        q_ldb,
    output wire        q_txev,
    output wire        q_txb,
    output wire        q_txend,
    output wire [1:0]  q_samp,
    output wire [1:0]  q_win,
    output wire        q_w0prev,
    input  wire        lcu_sel,      // the LCU is on and attached to this port
    input  wire        lcu_stall,
    input  wire        lcu_rxsel,
    input  wire        lcu_rxtick,
    input  wire        lcu_rxbit,
    input  wire        lcu_eop,
    input  wire        lcu_serr,
    input  wire        lcu_diff,
    input  wire        lcu_o0,
    input  wire        lcu_o1
);
`include "pe_isa.vh"

    // ---------------- configuration ----------------
    reg [15:0] pmode, pdiv, pstart, pt, gout, goe, pts;
    reg [3:0]  pfrac;
    reg [8:0]  poutwin, pinwin;
    reg [9:5]  pcount;
    reg        f_late, f_under, f_over, f_cfgerr, f_tout, f_eop, f_serr;
    reg [3:0]  pclk;
    reg [15:0] pmatch, pmask;

    wire [2:0] mode   = pmode[2:0];
    wire       shiftm = (mode == PM_SHIFT);
    wire       syncm  = (mode == PM_SYNC_MASTER);
    wire       synss  = (mode == PM_SYNC_SLAVE);
    wire       edgets = (mode == PM_EDGE_TS);
    wire       syncx  = syncm | synss;
    wire       xfer   = shiftm | syncx;            // modes that use the shift engine
    wire       cpol   = pmode[7];
    wire       cpha   = pmode[8];
    wire       lsb    = pmode[3];
    wire [3:0] kk     = (pmode[5:4] == 2'd0) ? 4'd1 : (pmode[5:4] == 2'd1) ? 4'd2 :
                        (pmode[5:4] == 2'd2) ? 4'd4 : 4'd8;
    wire       maj_en = pmode[9];
    wire       resync = pmode[10];
    wire       apull  = pmode[12];
    wire       apush  = pmode[13];
    wire       idle   = pmode[14];
    wire [4:0] frame  = pcount[9:5];

    wire [19:0] per_raw = {pdiv, pfrac};
    wire [19:0] per     = (per_raw < 20'd16) ? 20'd16 : per_raw;

    // ---------------- FIFOs (2 x 16) ----------------
    reg [15:0] txf [0:1];
    reg [15:0] rxf [0:1];
    reg        tx_hd, rx_hd;
    reg [1:0]  txn, rxn;
    assign tx_full  = txn[1];
    assign rx_empty = (rxn == 2'd0);
    assign pull_d   = rxf[rx_hd];
    wire [15:0] tx_head = txf[tx_hd];

    // ---------------- input window ----------------
    wire [3:0] in_base = pinwin[3:0];
    wire [4:0] in_cnt  = (pinwin[8:4] > 5'd16) ? 5'd16 : pinwin[8:4];
    wire [31:0] in_dbl = {pins_in, pins_in} >> in_base;
    wire [15:0] in_mask = (in_cnt == 5'd16) ? 16'hFFFF : ((16'd1 << in_cnt) - 16'd1);
    assign inwin = in_dbl[15:0] & in_mask;

    reg  [7:0] h1, h2;                         // input window history for majority-3
    wire [7:0] cur8 = inwin[7:0];
    wire [7:0] maj8 = (cur8 & h1) | (cur8 & h2) | (h1 & h2);
    wire [7:0] samp_p = maj_en ? maj8 : cur8;
    wire [7:0] samp   = lcu_sel ? {samp_p[7:1], lcu_rxbit} : samp_p;   // LCU: decoded data bit

    // ---------------- transfer state ----------------
    reg        tx_act, rx_act, rx_wait;
    reg [19:0] acc;
    reg [15:0] tsr, rsr;
    reg [4:0]  nbits;                           // bits per word, 1..16
    reg [4:0]  tbits;                           // bits already shifted in this word
    reg [4:0]  wdone;                           // words completed in this transfer
    wire       busy = tx_act | rx_act | rx_wait;
    assign busy_o = busy;

    reg         hph;                            // SYNC: 1 between a leading and a trailing tick
    reg         clkprev, e0prev;                // SYNC_SLAVE clock / EDGE_TS bit 0, last cycle
    wire        counting = (tx_act | rx_act) && (shiftm | syncm);
    wire [19:0] nxt  = acc + 20'd16;
    wire        div_tick = counting && (nxt >= per);
    wire        clk_in   = inwin[pclk];
    wire        clk_edge = synss && (tx_act | rx_act) && (clk_in != clkprev);
    wire        tick_raw = div_tick || clk_edge;
    // LCU: a stalled tick does nothing but advance the divider; Manchester RX ticks come from the LCU
    wire        tick     = lcu_rxsel ? lcu_rxtick : (tick_raw && !lcu_stall);
    // SHIFT: every tick samples, shifts and counts a group. SYNC: two ticks per group.
    wire        grp_adv  = syncx ? (tick && hph) : tick;
    wire        samp_ev  = syncx ? (tick && (cpha ? hph : !hph)) : tick;
    wire        tx_shift = syncx ? (tick && (cpha ? (!hph && tbits != 5'd0) : hph)) : tick;
    wire        e_edge   = edgets && rx_act && (inwin[0] != e0prev);

    // TX group on the shift pins
    reg  [7:0] tgrp;
    always @(*) begin
        case (kk)
            4'd1:    tgrp = lsb ? {7'd0, tsr[0]}   : {7'd0, tsr[15]};
            4'd2:    tgrp = lsb ? {6'd0, tsr[1:0]} : {6'd0, tsr[15:14]};
            4'd4:    tgrp = lsb ? {4'd0, tsr[3:0]} : {4'd0, tsr[15:12]};
            default: tgrp = lsb ? tsr[7:0]          : tsr[15:8];
        endcase
    end
    wire [15:0] kmask = (16'd1 << kk) - 16'd1;
    wire [15:0] shpins = tx_act ? {8'd0, tgrp} : (idle ? kmask : 16'd0);
    wire [15:0] dat_raw = xfer ? ((gout & ~kmask) | (shpins & kmask)) : gout;
    wire [15:0] dat_val = lcu_sel ? {dat_raw[15:2], lcu_diff ? lcu_o1 : dat_raw[1], lcu_o0} : dat_raw;
    wire [15:0] clkbit  = 16'd1 << pclk;
    wire [15:0] out_val = syncm ? ((dat_val & ~clkbit) | ({16{cpol ^ hph}} & clkbit)) : dat_val;
    wire [3:0]  out_base = poutwin[3:0];
    wire [15:0] out_mask = (poutwin[8:4] >= 5'd16) ? 16'hFFFF : ((16'd1 << poutwin[8:4]) - 16'd1);
    // rotate left by base: pin j gets window bit (j - base) mod 16
    wire [31:0] val_dbl = {16'd0, out_val & out_mask} << out_base;
    wire [31:0] oe_dbl  = {16'd0, goe & out_mask} << out_base;
    assign pin_val = val_dbl[15:0] | val_dbl[31:16];
    assign pin_oe  = oe_dbl[15:0] | oe_dbl[31:16];

    // shift helpers
    wire [15:0] tsr_sh = lsb ? (tsr >> kk) : (tsr << kk);
    wire [15:0] samp16 = {8'd0, samp} & kmask;
    reg  [15:0] rsr_sh;
    always @(*) begin
        if (lsb) begin
            case (kk)
                4'd1:    rsr_sh = {samp[0],   rsr[15:1]};
                4'd2:    rsr_sh = {samp[1:0], rsr[15:2]};
                4'd4:    rsr_sh = {samp[3:0], rsr[15:4]};
                default: rsr_sh = {samp[7:0], rsr[15:8]};
            endcase
        end else begin
            rsr_sh = (rsr << kk) | samp16;
        end
    end
    wire [4:0]  bits_nx = tbits + {1'b0, kk};
    wire        word_end = grp_adv && (bits_nx >= nbits);
    wire [15:0] nmask = (nbits >= 5'd16) ? 16'hFFFF : ((16'd1 << nbits) - 16'd1);
    wire [15:0] rsr_cur = samp_ev ? rsr_sh : rsr;      // SYNC CPHA=0 ends a word after its last sample
    wire [15:0] rx_word = lsb ? (rsr_cur >> (5'd16 - nbits)) : (rsr_cur & nmask);
    function [15:0] tx_load;
        input [15:0] w;
        input [4:0]  n;
        input        l;
        tx_load = l ? w : (w << (5'd16 - n));
    endfunction

    // more words in this frame after the current one?
    wire [4:0] wdone_nx = wdone + 5'd1;
    wire more_tx = apull && (frame == 5'd0 || wdone_nx < frame);
    wire more_rx = apush && (frame == 5'd0 || wdone_nx < frame);

    // ---------------- pending slot ----------------
    reg        pv, plate, pev;            // pev: the pending START waits for a match event
    reg [1:0]  pkind;                           // 0 SETP, 1 OUTP, 2 SETOE, 3 START
    reg [1:0]  pact;                            // START: 0 TX, 1 RX, 2 TXRX
    reg [15:0] pval, pT;
    assign pend_v_o     = pv;
    assign pend_start_o = pv && pkind == 2'd3;
    assign start_at_t   = (pstart[1:0] == 2'd1) || (pstart[1:0] == 2'd2);
    assign late_o       = f_late;

    wire stop_cmd = pctl_v && pctl_act == PCTL_STOP;
    wire fire = pv && (pev ? mt_ev : (plate || time16 == pT)) && !stop_cmd;   // STOP empties the slot first

    // command decode
    wire [4:0] imm_n = (pctl_imm[4:0] == 5'd0 || pctl_imm[4:0] > 5'd16) ? 5'd16 : pctl_imm[4:0];
    wire is_start = pctl_v && (pctl_act == PCTL_START_TX || pctl_act == PCTL_START_RX ||
                               pctl_act == PCTL_START_TXRX);
    wire timed_start = is_start && pctl_imm[5] && start_at_t && pctl_t;   // F20: never timed unless RD said so
    wire ev_start    = timed_start && pstart[1:0] == 2'd2;
    wire timed_pins  = pins_v && pins_t;
    wire timed_acc   = timed_start || timed_pins;
    wire [15:0] dpt  = pt - time16;
    wire        late = (dpt == 16'd0) || dpt[15];

    // a START that happens this cycle (immediate, or the pending one firing)
    wire        st_now  = (is_start && !timed_start) || (fire && pkind == 2'd3);
    wire [1:0]  st_act  = (fire && pkind == 2'd3) ? pact : pctl_act[1:0];
    wire [4:0]  st_n    = (fire && pkind == 2'd3) ? pval[4:0] : imm_n;
    wire        stop    = stop_cmd;

    // CRC snoop: a new group on the shift pins (load or shift), or an RX sample; not with STOP
    wire        ld_start = st_now && !(st_act == 2'd1 || edgets) && txn != 2'd0;
    wire        ld_next  = word_end && tx_act && more_tx && txn != 2'd0;
    wire        sh_ev    = tx_shift && tx_act && !word_end;
    wire [15:0] ld_w     = tx_load(tx_head, ld_start ? st_n : nbits, lsb);
    wire [15:0] sh_w     = (ld_start || ld_next) ? ld_w : tsr_sh;
    assign sn_tx_v = (ld_start || ld_next || sh_ev) && !stop;
    assign sn_tx_b = lsb ? sh_w[0] : sh_w[15];
    assign sn_rx_v = samp_ev && rx_act && !stop;
    assign rxw_v   = word_end && rx_act && !edgets;
    assign rxw_d   = rx_word;
    assign sn_rx_b = samp[0];

    // pre-stall view for the LCU (SHIFT mode, one pin per shift)
    wire        we_pre   = tick_raw && (bits_nx >= nbits);
    wire        nx_pre   = more_tx && txn != 2'd0;
    wire [15:0] ldn_w    = tx_load(tx_head, nbits, lsb);
    assign q_shift1 = shiftm && pmode[5:4] == 2'd0;
    assign q_idle   = idle;
    assign q_tick   = tick_raw;
    assign q_tx     = tx_act;
    assign q_rx     = rx_act;
    assign q_ld     = ld_start && !stop;
    assign q_ldb    = lsb ? ld_w[0] : ld_w[15];
    assign q_txev   = tick_raw && tx_act && (!we_pre || nx_pre);
    assign q_txb    = we_pre ? (lsb ? ldn_w[0] : ldn_w[15]) : (lsb ? tsr_sh[0] : tsr_sh[15]);
    assign q_txend  = we_pre && tx_act && !nx_pre;
    assign q_samp   = samp_p[1:0];
    assign q_win    = inwin[1:0];
    assign q_w0prev = e0prev;

    // CSR-side config write allowed?
    wire cfg_csr = (csr_wa == 4'h0 || csr_wa == 4'h1 || csr_wa == 4'h2 || csr_wa == 4'h3 || csr_wa == 4'h5 ||
                    csr_wa == 4'h4 || csr_wa == 4'h6 || csr_wa == 4'h7);

    // ---------------- WAIT edge watcher ----------------
    reg        warmed, wseen, wfall, wtsr, wprev;
    reg [3:0]  wpin;
    wire       wcur  = pins_in[wpin];
    wire       wedge = warmed && !wseen && (wfall ? (wprev && !wcur) : (!wprev && wcur));
    assign w_armed = warmed;
    assign w_key   = {wpin, wfall};
    assign w_seen  = wseen;
    assign pat_ok  = ((inwin ^ pmatch) & pmask) == 16'd0;
    assign pt_o    = pt;

    integer i;
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            pmode <= 16'd0; pdiv <= 16'd1; pfrac <= 4'd0; poutwin <= 9'd0; pinwin <= 9'd0;
            pcount <= 5'd0; pstart <= 16'd0; pt <= 16'd0; gout <= 16'd0; goe <= 16'd0; pts <= 16'd0;
            f_late <= 1'b0; f_under <= 1'b0; f_over <= 1'b0; f_cfgerr <= 1'b0; f_tout <= 1'b0;
            f_eop <= 1'b0; f_serr <= 1'b0;
            pclk <= 4'd0; pmatch <= 16'd0; pmask <= 16'd0; hph <= 1'b0; clkprev <= 1'b0; e0prev <= 1'b0;
            warmed <= 1'b0; wseen <= 1'b0; wpin <= 4'd0; wfall <= 1'b0; wtsr <= 1'b0; wprev <= 1'b0;
            tx_hd <= 1'b0; rx_hd <= 1'b0; txn <= 2'd0; rxn <= 2'd0;
            for (i = 0; i < 2; i = i + 1) begin txf[i] <= 16'd0; rxf[i] <= 16'd0; end
            h1 <= 8'd0; h2 <= 8'd0;
            tx_act <= 1'b0; rx_act <= 1'b0; rx_wait <= 1'b0;
            acc <= 20'd0; tsr <= 16'd0; rsr <= 16'd0; nbits <= 5'd16; tbits <= 5'd0; wdone <= 5'd0;
            pv <= 1'b0; plate <= 1'b0; pev <= 1'b0; pkind <= 2'd0; pact <= 2'd0; pval <= 16'd0; pT <= 16'd0;
        end else begin : seq
            reg       tx_pop, rx_push;
            reg [1:0] txn_n, rxn_n;
            tx_pop = 1'b0; rx_push = 1'b0;
            h1 <= cur8;
            h2 <= h1;

            // ---------------- divider and shifting ----------------
            if (counting) acc <= div_tick ? nxt - per : nxt;
            clkprev <= clk_in;
            e0prev  <= inwin[0];
            if (tick && syncx) hph <= ~hph;

            if (grp_adv) tbits <= bits_nx;
            if (tx_shift && tx_act) tsr <= tsr_sh;
            if (samp_ev && rx_act)  rsr <= rsr_sh;

            // EDGE_TS: every change of input window bit 0 is a timestamp word
            if (e_edge) begin
                pts   <= time16;
                wdone <= wdone_nx;
                if (rxn[1]) f_over <= 1'b1;
                else        rx_push = 1'b1;
                if (frame != 5'd0 && wdone_nx >= frame) rx_act <= 1'b0;
            end

            // RX start-edge wait
            if (rx_wait && inwin[0] != idle) begin
                rx_wait <= 1'b0;
                rx_act  <= 1'b1;
                acc     <= {1'b0, per[19:1]};
                tbits   <= 5'd0;
                rsr     <= 16'd0;
                pts     <= time16;
            end

            if (word_end) begin
                tbits <= 5'd0;
                wdone <= wdone_nx;
                // RX side (also the RX half of TXRX): push the word
                if (rx_act) begin
                    if (rxn[1]) f_over <= 1'b1;
                    else rx_push = 1'b1;
                    rsr <= 16'd0;
                end
                if (tx_act) begin
                    // TX and TXRX: TX rules decide whether the frame continues
                    if (more_tx && txn != 2'd0) begin
                        tsr <= tx_load(tx_head, nbits, lsb);
                        tx_pop = 1'b1;
                        pts <= time16 + 16'd1;
                    end else begin
                        if (more_tx && frame != 5'd0) f_under <= 1'b1;
                        tx_act <= 1'b0;
                        rx_act <= 1'b0;
                        acc <= 20'd0;
                    end
                end else begin
                    // RX only
                    if (more_rx) begin
                        if (resync && shiftm && !pmode[11]) begin   // PMODE[11]: frame stays continuous
                            rx_act <= 1'b0;
                            rx_wait <= 1'b1;
                            acc <= 20'd0;
                        end else begin
                            pts <= time16 + 16'd1;
                        end
                    end else begin
                        rx_act <= 1'b0;
                        acc <= 20'd0;
                    end
                end
            end

            // resync on every edge (PMODE[11], RX only), docs/lcu.md
            if (pmode[11] && shiftm && rx_act && !tx_act && inwin[0] != e0prev) acc <= {1'b0, per[19:1]};

            // LCU end of packet: the RX transfer ends, unfinished bits are dropped
            if (lcu_eop) begin
                rx_act <= 1'b0;
                acc    <= 20'd0;
                pts    <= time16;
                f_eop  <= 1'b1;
            end
            if (lcu_serr) f_serr <= 1'b1;

            // ---------------- start (immediate or pending) ----------------
            if (st_now && !stop) begin
                nbits <= st_n;
                tbits <= 5'd0;
                wdone <= 5'd0;
                acc   <= 20'd0;
                rsr   <= 16'd0;
                hph   <= 1'b0;
                if (st_act == 2'd1 || edgets) begin           // RX (EDGE_TS: every START)
                    pts <= time16 + 16'd1;
                    if (resync && shiftm) rx_wait <= 1'b1;
                    else        rx_act  <= 1'b1;
                end else if (txn == 2'd0) begin               // TX / TXRX, empty FIFO
                    f_under <= 1'b1;
                end else begin
                    tsr    <= tx_load(tx_head, st_n, lsb);
                    tx_pop = 1'b1;
                    tx_act <= 1'b1;
                    rx_act <= (st_act == 2'd2);
                    pts    <= time16 + 16'd1;
                end
            end

            // ---------------- pending slot ----------------
            if (fire) begin
                pv <= 1'b0;
                plate <= 1'b0;
                case (pkind)
                    2'd0: gout[7:0] <= pval[7:0];
                    2'd1: gout      <= pval;
                    2'd2: goe[7:0]  <= pval[7:0];
                    default: ;
                endcase
            end
            if (timed_acc) begin
                pv    <= 1'b1;
                pev   <= ev_start;
                plate <= late && !ev_start;
                pT    <= pt;
                if (late && !ev_start) f_late <= 1'b1;
                if (timed_start) begin
                    pkind <= 2'd3; pact <= pctl_act[1:0]; pval <= {11'd0, imm_n};
                end else begin
                    pkind <= (pins_kind == PINS_SETP) ? 2'd0 : (pins_kind == PINS_OUTP) ? 2'd1 : 2'd2;
                    pval  <= pins_d;
                end
            end

            // ---------------- immediate EX commands ----------------
            if (pins_v && !pins_t) begin
                case (pins_kind)
                    PINS_SETP:  gout[7:0] <= pins_d[7:0];
                    PINS_OUTP:  gout      <= pins_d;
                    PINS_SETOE: goe[7:0]  <= pins_d[7:0];
                    default: ;
                endcase
            end
            if (setpt_v) pt <= setpt_d;
            if (pctl_v) begin
                case (pctl_act)
                    PCTL_STOP: begin
                        tx_act <= 1'b0; rx_act <= 1'b0; rx_wait <= 1'b0; acc <= 20'd0; hph <= 1'b0;
                        pv <= 1'b0; plate <= 1'b0;
                    end
                    PCTL_SETMODE: if (busy) f_cfgerr <= 1'b1; else pmode[7:0] <= pctl_imm;
                    default: ;
                endcase
            end

            // ---------------- CSR writes ----------------
            if (csr_we) begin
                if (cfg_csr && busy) begin
                    f_cfgerr <= 1'b1;
                end else begin
                    case (csr_wa)
                        4'h0: pmode   <= csr_wd;
                        4'h1: pdiv    <= csr_wd;
                        4'h2: pfrac   <= csr_wd[3:0];
                        4'h3: poutwin <= {csr_wd[8:2], 2'b00};   // base on a 4-pin boundary
                        4'h4: pinwin  <= csr_wd[8:0];
                        4'h5: pclk    <= csr_wd[3:0];
                        4'h8: pmatch  <= csr_wd;
                        4'h9: pmask   <= csr_wd;
                        4'h6: pcount  <= csr_wd[9:5];
                        4'h7: pstart  <= csr_wd;
                        4'hC: gout    <= csr_wd;
                        4'hD: goe     <= csr_wd;
                        4'hF: pt      <= csr_wd;
                        default: ;
                    endcase
                end
            end

            // ---------------- sticky flags: write-1-to-clear, set wins ----------------
            if (pctl_v && pctl_act == PCTL_CLRFLAGS) begin
                if (pctl_imm[0]) f_late   <= 1'b0;
                if (pctl_imm[1]) f_under  <= 1'b0;
                if (pctl_imm[2]) f_over   <= 1'b0;
                if (pctl_imm[3]) f_eop    <= 1'b0;
                if (pctl_imm[4]) f_serr   <= 1'b0;
                if (pctl_imm[5]) f_tout   <= 1'b0;
                if (pctl_imm[6]) f_cfgerr <= 1'b0;
            end
            if (csr_we && csr_wa == 4'hB) begin
                if (csr_wd[8])  f_late   <= 1'b0;
                if (csr_wd[9])  f_under  <= 1'b0;
                if (csr_wd[10]) f_over   <= 1'b0;
                if (csr_wd[11]) f_eop    <= 1'b0;
                if (csr_wd[12]) f_serr   <= 1'b0;
                if (csr_wd[13]) f_tout   <= 1'b0;
                if (csr_wd[14]) f_cfgerr <= 1'b0;
            end
            // re-apply this cycle's sets so that a set wins over a clear
            if (timed_acc && late && !ev_start) f_late <= 1'b1;
            if (word_end && rx_act && rxn[1]) f_over <= 1'b1;
            if (word_end && tx_act && more_tx && txn == 2'd0 && frame != 5'd0) f_under <= 1'b1;
            if (st_now && !stop && st_act != 2'd1 && !edgets && txn == 2'd0) f_under <= 1'b1;
            if (e_edge && rxn[1]) f_over <= 1'b1;
            if (lcu_eop)  f_eop  <= 1'b1;
            if (lcu_serr) f_serr <= 1'b1;
            if ((pctl_v && pctl_act == PCTL_SETMODE && busy) || (csr_we && cfg_csr && busy)) f_cfgerr <= 1'b1;

            // ---------------- WAIT watcher, level TS, timeout ----------------
            wprev <= wcur;
            if (wedge) begin
                wseen <= 1'b1;
                if (wtsr) pts <= time16;
            end
            if (w_arm) begin
                warmed <= 1'b1; wseen <= 1'b0; wpin <= w_pin; wfall <= w_fall; wtsr <= w_ts;
                wprev  <= pins_in[w_pin];
            end
            if (w_clr) begin warmed <= 1'b0; wseen <= 1'b0; end
            if (w_tsnow) pts <= time16;
            if (w_to) f_tout <= 1'b1;

            // ---------------- FIFO bookkeeping ----------------
            if (pctl_v && pctl_act == PCTL_FLUSH) begin
                txn <= 2'd0; rxn <= 2'd0; tx_hd <= 1'b0; rx_hd <= 1'b0;
            end else begin
                txn_n = txn;
                if (tx_pop) begin tx_hd <= ~tx_hd; txn_n = txn_n - 2'd1; end
                if (push_v) begin txf[tx_hd ^ txn[0]] <= push_d; txn_n = txn_n + 2'd1; end
                txn <= txn_n;
                rxn_n = rxn;
                if (pull_v) begin rx_hd <= ~rx_hd; rxn_n = rxn_n - 2'd1; end
                if (rx_push) begin rxf[rx_hd ^ rxn[0]] <= edgets ? time16 : rx_word; rxn_n = rxn_n + 2'd1; end
                rxn <= rxn_n;
            end
`ifdef FORMAL
            // F5 reference queues: a plain shift-register FIFO driven by the same push/pop
            // events (formal/fv_port.sv). A pop from an empty or a push into a full FIFO
            // would make the reference count wrap and differ from txn/rxn.
            if (pctl_v && pctl_act == PCTL_FLUSH) begin
                r_txn <= 2'd0; r_rxn <= 2'd0;
            end else begin
                case ({tx_pop, push_v})
                    2'b10: begin r_tx0 <= r_tx1; r_txn <= r_txn - 2'd1; end
                    2'b01: begin
                        if (r_txn == 2'd0) r_tx0 <= push_d; else r_tx1 <= push_d;
                        r_txn <= r_txn + 2'd1;
                    end
                    2'b11: begin
                        if (r_txn == 2'd1) r_tx0 <= push_d; else begin r_tx0 <= r_tx1; r_tx1 <= push_d; end
                    end
                    default: ;
                endcase
                case ({pull_v, rx_push})
                    2'b10: begin r_rx0 <= r_rx1; r_rxn <= r_rxn - 2'd1; end
                    2'b01: begin
                        if (r_rxn == 2'd0) r_rx0 <= rx_in_d; else r_rx1 <= rx_in_d;
                        r_rxn <= r_rxn + 2'd1;
                    end
                    2'b11: begin
                        if (r_rxn == 2'd1) r_rx0 <= rx_in_d; else begin r_rx0 <= r_rx1; r_rx1 <= rx_in_d; end
                    end
                    default: ;
                endcase
            end
`endif
        end
    end

    assign pts_o = pts;

`ifdef FORMAL
    // ---------------- F5: FIFOs against the reference queues; F13 divider ----------------
    reg [15:0] r_tx0, r_tx1, r_rx0, r_rx1;
    reg [1:0]  r_txn = 2'd0, r_rxn = 2'd0;
    wire [15:0] rx_in_d = edgets ? time16 : rx_word;
`ifndef FV_NO_F5
    always @(*) if (!rst) begin
        assert(txn <= 2'd2 && rxn <= 2'd2);
        assert(txn == r_txn && rxn == r_rxn);                 // count = pushes - pops
        if (txn != 2'd0) assert(tx_head == r_tx0);            // order and data preserved
        if (txn == 2'd2) assert(txf[~tx_hd] == r_tx1);
        if (rxn != 2'd0) assert(pull_d == r_rx0);
        if (rxn == 2'd2) assert(rxf[~rx_hd] == r_rx1);
        assert(tx_full == (txn == 2'd2) && rx_empty == (rxn == 2'd0));
    end
`endif
    // F13 (with the X2 oracle test): the divider phase never falls a period behind, so tick k
    // of a transfer is in cycle s + ceil(k*P/16) - 1 (docs/ports.md), and the period cannot
    // change while the divider counts (PDIV/PFRAC writes are ignored while BUSY).
`ifndef FV_NO_DIV
    reg [19:0] f_per_q;
    reg        f_cnt_q = 1'b0;
    always @(posedge clk) begin f_per_q <= per; f_cnt_q <= counting && !rst; end
    always @(*) if (!rst && counting) begin
        assert(acc < per);
        if (f_cnt_q) assert(per == f_per_q);
    end
`endif

`ifndef FV_NO_F1
    // ---------------- F1: timed-op exactness and LATE; F20: pending slot ----------------
    // g_*: ghost copy of the last timed op accepted for "at T" (event-started STARTs are not
    // timed). Accepted in cycle a with 0 < T - a < 2^15 it fires in the cycle where TIME == T,
    // which (TIME advancing by one per cycle: the harness assumes it, F21 proves it for the
    // core) is cycle a + (T - a); a late one fires in a + 1. Lateness is recomputed here from
    // the spec, not taken from the RTL.
    reg        g_v = 1'b0;
    reg [15:0] g_T, g_val;
    reg        g_late;
    reg [1:0]  g_kind;
    reg        q_v = 1'b0, q_fire, q_imm, q_late, q_lset, q_lclr, q_hold;
    reg [1:0]  q_kind;
    reg [15:0] q_val, q_gout, q_goe, q_pval, q_poe;
    reg        q_quiet;
    reg [2:0]  g_acc = 3'd0, g_done = 3'd0;      // F20: accepted vs fired-or-stopped (mod 8)
    wire [15:0] f_d    = pt - time16;                 // spec: on time iff 0 < T - a < 2^15
    wire       f_slate = !(f_d != 16'd0 && f_d < 16'h8000);
    wire       f_acc   = timed_acc && !ev_start;
    wire       f_lset  = timed_acc && f_slate && !ev_start;
    wire       f_lclr  = (pctl_v && pctl_act == PCTL_CLRFLAGS && pctl_imm[0]) ||
                         (csr_we && csr_wa == 4'hB && csr_wd[8]);
    wire       f_imm   = (pins_v && !pins_t) || (csr_we && (csr_wa == 4'hC || csr_wa == 4'hD));
    always @(posedge clk) begin
        q_v    <= !rst;
        q_fire <= fire; q_kind <= pkind; q_val <= pval; q_imm <= f_imm;
        q_late <= f_late; q_lset <= f_lset; q_lclr <= f_lclr;
        q_gout <= gout; q_goe <= goe; q_hold <= !fire && !f_imm;
        q_pval <= pin_val; q_poe <= pin_oe;
        q_quiet <= !pins_v && !pctl_v && !csr_we && !fire && !busy && !lcu_sel;
        if (rst) begin
            g_v <= 1'b0; g_acc <= 3'd0; g_done <= 3'd0;
        end else begin
            if (fire || stop_cmd) g_v <= 1'b0;
            if (timed_acc) g_v <= f_acc;
            if (f_acc) begin
                g_T    <= pt;
                g_late <= f_slate;
                g_val  <= timed_start ? {11'd0, imm_n} : pins_d;
                g_kind <= timed_start ? 2'd3 : (pins_kind == PINS_SETP) ? 2'd0 :
                          (pins_kind == PINS_OUTP) ? 2'd1 : 2'd2;
            end
            g_acc  <= g_acc + {2'd0, timed_acc};
            g_done <= g_done + {2'd0, (fire || (stop_cmd && pv))};
        end
    end
    always @(*) if (!rst) begin
        // F1: a timed op fires exactly when its count runs out, never before, never after
        if (g_v) begin
            assert(pv && !pev && pkind == g_kind && pval == g_val);
            if (!stop_cmd) assert(fire == (g_late || time16 == g_T));
        end
        if (pv && !pev) assert(g_v);
        if (q_v) begin
            // the op's value lands in the cycle after it fires (an immediate write in the
            // same cycle is later in program order and wins)
            if (q_fire && !q_imm) case (q_kind)
                2'd0: assert(gout[7:0] == q_val[7:0] && gout[15:8] == q_gout[15:8] && goe == q_goe);
                2'd1: assert(gout == q_val && goe == q_goe);
                2'd2: assert(goe[7:0] == q_val[7:0] && goe[15:8] == q_goe[15:8] && gout == q_gout);
                default: assert(gout == q_gout && goe == q_goe);
            endcase
            // nothing else moves the output registers: pins hold until T
            if (q_hold) assert(gout == q_gout && goe == q_goe);
            // LATE is set exactly in the late case, sticky until written 1, set wins
            assert(f_late == (q_lset || (q_late && !q_lclr)));
        end
        // F7: the port's pin outputs hold unless the port is commanded (EX command or CSR write),
        // a pending op fires, or a transfer or the LCU is active in either cycle
        if (q_v && q_quiet && !busy && !lcu_sel) assert(pin_val == q_pval && pin_oe == q_poe);
`ifdef FV_CORE
        // F20: one slot; every accepted op leaves it exactly once (fired or stopped)
        assert(g_acc - g_done == {2'd0, pv});
        // in the core, a timed op is never accepted over a pending one (RD blocks it)
        assert(!(timed_acc && pv && !fire));
`endif
    end
`endif
`endif
    wire [15:0] pstat = {1'b0, f_cfgerr, f_tout, f_serr, f_eop, f_over, f_under, f_late, pv, busy, 1'b0, rxn, 1'b0, txn};

    always @(*) begin
        case (csr_ra)
            4'h0: csr_rd = pmode;
            4'h1: csr_rd = pdiv;
            4'h2: csr_rd = {12'd0, pfrac};
            4'h3: csr_rd = {7'd0, poutwin};
            4'h4: csr_rd = {7'd0, pinwin};
            4'h5: csr_rd = {12'd0, pclk};
            4'h8: csr_rd = pmatch;
            4'h9: csr_rd = pmask;
            4'h6: csr_rd = {6'd0, pcount, 5'd0};
            4'h7: csr_rd = pstart;
            4'hA: csr_rd = pts;
            4'hB: csr_rd = pstat;
            4'hC: csr_rd = gout;
            4'hD: csr_rd = goe;
            4'hE: csr_rd = inwin;
            4'hF: csr_rd = pt;
            default: csr_rd = 16'd0;
        endcase
    end
endmodule
