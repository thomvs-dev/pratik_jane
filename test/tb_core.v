`default_nettype none
`timescale 1ns / 1ps
// Core-level harness: pe_core + behavioural SRAMs, host bus and PEFI trace exposed to cocotb.
module tb_core ();
  reg clk = 0;
  reg rst = 1;
  reg        h_req = 0;
  reg [3:0]  h_cmd = 0;
  reg [1:0]  h_thread = 0;
  reg [9:0]  h_addr = 0;
  reg [15:0] h_wdata = 0;
  wire       h_ack, h_err;
  wire [15:0] h_rdata;
  wire [3:0] running;
  wire       attn;
  reg  [15:0] pins_in = 0;
  wire [13:0] pins_out, pins_oe;
  wire       t_valid, t_blocked, t_borrowed;
  wire [1:0] t_thread;
  wire [9:0] t_pc;
  wire [15:0] t_insn;
  wire [2:0] t_slot;
  wire [31:0] t_cycle;

  wire        im_men, im_wen, dm_men, dm_wen;
  wire [8:0]  im_addr, dm_addr;
  wire [31:0] im_din, im_bm, im_dout, dm_din, dm_bm, dm_dout;

  pe_core dut (
      .clk(clk), .rst(rst),
      .imem_men(im_men), .imem_wen(im_wen), .imem_addr(im_addr), .imem_din(im_din), .imem_bm(im_bm), .imem_dout(im_dout),
      .dmem_men(dm_men), .dmem_wen(dm_wen), .dmem_addr(dm_addr), .dmem_din(dm_din), .dmem_bm(dm_bm), .dmem_dout(dm_dout),
      .h_req(h_req), .h_cmd(h_cmd), .h_thread(h_thread), .h_addr(h_addr), .h_wdata(h_wdata),
      .h_ack(h_ack), .h_err(h_err), .h_rdata(h_rdata), .running_o(running), .attn(attn),
      .pins_in(pins_in), .pins_out(pins_out), .pins_oe(pins_oe),
      .t_valid(t_valid), .t_thread(t_thread), .t_pc(t_pc), .t_insn(t_insn), .t_blocked(t_blocked),
      .t_slot(t_slot), .t_borrowed(t_borrowed), .t_cycle(t_cycle));

  sram_wrap #(.MEM_KIND(0)) u_imem (.clk(clk), .men(im_men), .wen(im_wen), .addr(im_addr), .din(im_din), .bm(im_bm), .dout(im_dout));
  sram_wrap #(.MEM_KIND(0)) u_dmem (.clk(clk), .men(dm_men), .wen(dm_wen), .addr(dm_addr), .din(dm_din), .bm(dm_bm), .dout(dm_dout));

  wire [31:0] time_now = dut.time_r;
  wire [2:0]  sched_idx = dut.u_sched.idx;
  wire        sched_restart = dut.sched_restart;
endmodule
