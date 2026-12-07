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
    input  wire        setpt_v,
    input  wire [15:0] setpt_d,
    input  wire        csr_we,
    input  wire [3:0]  csr_wa,      // CSR address [3:0] within 0x20-0x2F
    input  wire [15:0] csr_wd,
    input  wire [3:0]  csr_ra,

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
    output wire        start_at_t,  // PSTART source is "at T"

    // to the pin mux, already in output-pin space: bit j is this port's value for pin Oj
    // (window bit (j - base) mod 16), 0 outside the window
    output wire [15:0] pin_val,
    output wire [15:0] pin_oe
);
`include "pe_isa.vh"

    // ---------------- configuration ----------------
    reg [15:0] pmode, pdiv, pstart, pt, gout, goe, pts;
    reg [3:0]  pfrac;
    reg [8:0]  poutwin, pinwin;
    reg [9:5]  pcount;
    reg        f_late, f_under, f_over, f_cfgerr;

    wire [2:0] mode   = pmode[2:0];
    wire       shiftm = (mode == PM_SHIFT);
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
    wire [7:0] samp = maj_en ? maj8 : cur8;

    // ---------------- transfer state ----------------
    reg        tx_act, rx_act, rx_wait;
    reg [19:0] acc;
    reg [15:0] tsr, rsr;
    reg [4:0]  nbits;                           // bits per word, 1..16
    reg [4:0]  tbits;                           // bits already shifted in this word
    reg [4:0]  wdone;                           // words completed in this transfer
    wire       busy = tx_act | rx_act | rx_wait;
    assign busy_o = busy;

    wire        counting = tx_act | rx_act;
    wire [19:0] nxt  = acc + 20'd16;
    wire        tick = counting && (nxt >= per);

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
    wire [15:0] out_val = shiftm ? ((gout & ~kmask) | (shpins & kmask)) : gout;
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
    wire        word_end = tick && (bits_nx >= nbits);
    wire [15:0] nmask = (nbits >= 5'd16) ? 16'hFFFF : ((16'd1 << nbits) - 16'd1);
    wire [15:0] rx_word = lsb ? (rsr_sh >> (5'd16 - nbits)) : (rsr_sh & nmask);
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
    reg        pv, plate;
    reg [1:0]  pkind;                           // 0 SETP, 1 OUTP, 2 SETOE, 3 START
    reg [1:0]  pact;                            // START: 0 TX, 1 RX, 2 TXRX
    reg [15:0] pval, pT;
    assign pend_v_o     = pv;
    assign pend_start_o = pv && pkind == 2'd3;
    assign start_at_t   = (pstart[1:0] == 2'd1);

    wire stop_cmd = pctl_v && pctl_act == PCTL_STOP;
    wire fire = pv && (plate || time16 == pT) && !stop_cmd;      // STOP empties the slot first

    // command decode
    wire [4:0] imm_n = (pctl_imm[4:0] == 5'd0 || pctl_imm[4:0] > 5'd16) ? 5'd16 : pctl_imm[4:0];
    wire is_start = pctl_v && (pctl_act == PCTL_START_TX || pctl_act == PCTL_START_RX ||
                               pctl_act == PCTL_START_TXRX);
    wire timed_start = is_start && pctl_imm[5] && start_at_t;
    wire timed_pins  = pins_v && pins_t;
    wire timed_acc   = timed_start || timed_pins;
    wire [15:0] dpt  = pt - time16;
    wire        late = (dpt == 16'd0) || dpt[15];

    // a START that happens this cycle (immediate, or the pending one firing)
    wire        st_now  = (is_start && !timed_start) || (fire && pkind == 2'd3);
    wire [1:0]  st_act  = (fire && pkind == 2'd3) ? pact : pctl_act[1:0];
    wire [4:0]  st_n    = (fire && pkind == 2'd3) ? pval[4:0] : imm_n;
    wire        stop    = stop_cmd;

    // CSR-side config write allowed?
    wire cfg_csr = (csr_wa == 4'h0 || csr_wa == 4'h1 || csr_wa == 4'h2 || csr_wa == 4'h3 ||
                    csr_wa == 4'h4 || csr_wa == 4'h6 || csr_wa == 4'h7);

    integer i;
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            pmode <= 16'd0; pdiv <= 16'd1; pfrac <= 4'd0; poutwin <= 9'd0; pinwin <= 9'd0;
            pcount <= 5'd0; pstart <= 16'd0; pt <= 16'd0; gout <= 16'd0; goe <= 16'd0; pts <= 16'd0;
            f_late <= 1'b0; f_under <= 1'b0; f_over <= 1'b0; f_cfgerr <= 1'b0;
            tx_hd <= 1'b0; rx_hd <= 1'b0; txn <= 2'd0; rxn <= 2'd0;
            for (i = 0; i < 2; i = i + 1) begin txf[i] <= 16'd0; rxf[i] <= 16'd0; end
            h1 <= 8'd0; h2 <= 8'd0;
            tx_act <= 1'b0; rx_act <= 1'b0; rx_wait <= 1'b0;
            acc <= 20'd0; tsr <= 16'd0; rsr <= 16'd0; nbits <= 5'd16; tbits <= 5'd0; wdone <= 5'd0;
            pv <= 1'b0; plate <= 1'b0; pkind <= 2'd0; pact <= 2'd0; pval <= 16'd0; pT <= 16'd0;
        end else begin : seq
            reg       tx_pop, rx_push;
            reg [1:0] txn_n, rxn_n;
            tx_pop = 1'b0; rx_push = 1'b0;
            h1 <= cur8;
            h2 <= h1;

            // ---------------- divider and shifting ----------------
            if (counting) acc <= tick ? nxt - per : nxt;

            if (tick) begin
                tbits <= bits_nx;
                if (tx_act) tsr <= tsr_sh;
                if (rx_act) rsr <= rsr_sh;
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
                        if (resync) begin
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

            // ---------------- start (immediate or pending) ----------------
            if (st_now && !stop) begin
                nbits <= st_n;
                tbits <= 5'd0;
                wdone <= 5'd0;
                acc   <= 20'd0;
                rsr   <= 16'd0;
                if (st_act == 2'd1) begin                     // RX
                    pts <= time16 + 16'd1;
                    if (resync) rx_wait <= 1'b1;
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
                plate <= late;
                pT    <= pt;
                if (late) f_late <= 1'b1;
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
                        tx_act <= 1'b0; rx_act <= 1'b0; rx_wait <= 1'b0; acc <= 20'd0;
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
                if (pctl_imm[6]) f_cfgerr <= 1'b0;
            end
            if (csr_we && csr_wa == 4'hB) begin
                if (csr_wd[8])  f_late   <= 1'b0;
                if (csr_wd[9])  f_under  <= 1'b0;
                if (csr_wd[10]) f_over   <= 1'b0;
                if (csr_wd[14]) f_cfgerr <= 1'b0;
            end
            // re-apply this cycle's sets so that a set wins over a clear
            if (timed_acc && late) f_late <= 1'b1;
            if (word_end && rx_act && rxn[1]) f_over <= 1'b1;
            if (word_end && tx_act && more_tx && txn == 2'd0 && frame != 5'd0) f_under <= 1'b1;
            if (st_now && !stop && st_act != 2'd1 && txn == 2'd0) f_under <= 1'b1;
            if ((pctl_v && pctl_act == PCTL_SETMODE && busy) || (csr_we && cfg_csr && busy)) f_cfgerr <= 1'b1;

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
                if (rx_push) begin rxf[rx_hd ^ rxn[0]] <= rx_word; rxn_n = rxn_n + 2'd1; end
                rxn <= rxn_n;
            end
        end
    end

    assign pts_o = pts;
    wire [15:0] pstat = {1'b0, f_cfgerr, 3'b000, f_over, f_under, f_late, pv, busy, 1'b0, rxn, 1'b0, txn};

    always @(*) begin
        case (csr_ra)
            4'h0: csr_rd = pmode;
            4'h1: csr_rd = pdiv;
            4'h2: csr_rd = {12'd0, pfrac};
            4'h3: csr_rd = {7'd0, poutwin};
            4'h4: csr_rd = {7'd0, pinwin};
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
