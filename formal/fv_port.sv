// Formal harness for pe_port: F5 (FIFOs) against the reference queues inside pe_port.v
// (`ifdef FORMAL). Every input is free in every cycle except for the core's contract:
//  - at most one EX command per cycle (PUSH, PULL, PINS, PCTL, SETPT come from one EX stage);
//  - the LCU's stall/RX-select/EOP/SERR strobes only reach the selected port;
//  - TIME advances by one per cycle;
//  - PUSH only when the TX FIFO is not full and PULL only when the RX FIFO is not empty (the
//    core blocks them in RD, and no other source fills TX or drains RX between RD and EX).
// Generated port list; regenerate if pe_port's ports change.
`default_nettype none
module fv_port (
    input wire clk,
  input wire [15:0] time16,
  input wire [15:0] pins_in,
  input wire push_v,
  input wire [15:0] push_d,
  input wire pull_v,
  input wire pins_v,
  input wire [1:0] pins_kind,
  input wire pins_t,
  input wire [15:0] pins_d,
  input wire pctl_v,
  input wire [3:0] pctl_act,
  input wire [7:0] pctl_imm,
  input wire pctl_t,
  input wire setpt_v,
  input wire [15:0] setpt_d,
  input wire csr_we,
  input wire [3:0] csr_wa,
  input wire [15:0] csr_wd,
  input wire [3:0] csr_ra,
  input wire run_i,
  input wire w_arm,
  input wire [3:0] w_pin,
  input wire w_fall,
  input wire w_ts,
  input wire w_clr,
  input wire w_tsnow,
  input wire w_to,
  input wire mt_ev,
  input wire lcu_sel,
  input wire lcu_stall,
  input wire lcu_rxsel,
  input wire lcu_rxtick,
  input wire lcu_rxbit,
  input wire lcu_eop,
  input wire lcu_serr,
  input wire lcu_diff,
  input wire lcu_o0,
  input wire lcu_o1
);
    reg rst = 1'b1;
    always @(posedge clk) rst <= 1'b0;
    wire  w_armed;
    wire [4:0] w_key;
    wire  w_seen;
    wire  pat_ok;
    wire [15:0] pt_o;
    wire [15:0] pull_d;
    wire [15:0] inwin;
    wire [15:0] pts_o;
    wire [15:0] csr_rd;
    wire  tx_full;
    wire  rx_empty;
    wire  busy_o;
    wire  pend_v_o;
    wire  pend_start_o;
    wire  start_at_t;
    wire  late_o;
    wire  rxw_v;
    wire [15:0] rxw_d;
    wire [15:0] pin_val;
    wire [15:0] pin_oe;
    wire  sn_tx_v;
    wire  sn_tx_b;
    wire  sn_rx_v;
    wire  sn_rx_b;
    wire  q_shift1;
    wire  q_idle;
    wire  q_tick;
    wire  q_tx;
    wire  q_rx;
    wire  q_ld;
    wire  q_ldb;
    wire  q_txev;
    wire  q_txb;
    wire  q_txend;
    wire [1:0] q_samp;
    wire [1:0] q_win;
    wire  q_w0prev;
    pe_port dut (
        .clk(clk), .rst(rst),
        .time16(time16),
        .pins_in(pins_in),
        .push_v(push_v),
        .push_d(push_d),
        .pull_v(pull_v),
        .pins_v(pins_v),
        .pins_kind(pins_kind),
        .pins_t(pins_t),
        .pins_d(pins_d),
        .pctl_v(pctl_v),
        .pctl_act(pctl_act),
        .pctl_imm(pctl_imm),
        .pctl_t(pctl_t),
        .setpt_v(setpt_v),
        .setpt_d(setpt_d),
        .csr_we(csr_we),
        .csr_wa(csr_wa),
        .csr_wd(csr_wd),
        .csr_ra(csr_ra),
        .run_i(run_i),
        .w_arm(w_arm),
        .w_pin(w_pin),
        .w_fall(w_fall),
        .w_ts(w_ts),
        .w_clr(w_clr),
        .w_tsnow(w_tsnow),
        .w_to(w_to),
        .mt_ev(mt_ev),
        .lcu_sel(lcu_sel),
        .lcu_stall(lcu_stall),
        .lcu_rxsel(lcu_rxsel),
        .lcu_rxtick(lcu_rxtick),
        .lcu_rxbit(lcu_rxbit),
        .lcu_eop(lcu_eop),
        .lcu_serr(lcu_serr),
        .lcu_diff(lcu_diff),
        .lcu_o0(lcu_o0),
        .lcu_o1(lcu_o1),
        .w_armed(w_armed),
        .w_key(w_key),
        .w_seen(w_seen),
        .pat_ok(pat_ok),
        .pt_o(pt_o),
        .pull_d(pull_d),
        .inwin(inwin),
        .pts_o(pts_o),
        .csr_rd(csr_rd),
        .tx_full(tx_full),
        .rx_empty(rx_empty),
        .busy_o(busy_o),
        .pend_v_o(pend_v_o),
        .pend_start_o(pend_start_o),
        .start_at_t(start_at_t),
        .late_o(late_o),
        .rxw_v(rxw_v),
        .rxw_d(rxw_d),
        .pin_val(pin_val),
        .pin_oe(pin_oe),
        .sn_tx_v(sn_tx_v),
        .sn_tx_b(sn_tx_b),
        .sn_rx_v(sn_rx_v),
        .sn_rx_b(sn_rx_b),
        .q_shift1(q_shift1),
        .q_idle(q_idle),
        .q_tick(q_tick),
        .q_tx(q_tx),
        .q_rx(q_rx),
        .q_ld(q_ld),
        .q_ldb(q_ldb),
        .q_txev(q_txev),
        .q_txb(q_txb),
        .q_txend(q_txend),
        .q_samp(q_samp),
        .q_win(q_win),
        .q_w0prev(q_w0prev));
    always @(*) begin
        assume(push_v + pull_v + pins_v + pctl_v + setpt_v <= 1);
        if (push_v) assume(!tx_full);
        if (pull_v) assume(!rx_empty);
        // the core gates the LCU's per-port strobes with the port select
        if (!lcu_sel) assume(!lcu_stall && !lcu_rxsel && !lcu_eop && !lcu_serr);
    end
    // TIME advances by one per cycle (F21 proves it for the core's counter)
    reg [15:0] t_q; reg t_v = 1'b0;
    always @(posedge clk) begin t_q <= time16; t_v <= 1'b1; end
    always @(*) if (t_v) assume(time16 == t_q + 16'd1);
endmodule
