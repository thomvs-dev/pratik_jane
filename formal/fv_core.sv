// Formal harness for pe_core (formal/core.sby): F21 (TIME), F2c with the real scheduler
// eligibility and table commits, SC-11 commit rule, and pe_port's F5 FIFO checks with the
// real core driving PUSH/PULL. Memories return free data; pins are free. The host follows
// the bus contract: h_req and its command stay stable until h_ack, then drop for a cycle.
// Generated port list; regenerate if pe_core's ports change.
`default_nettype none
module fv_core (
    input wire clk,
  input wire [31:0] imem_dout,
  input wire [31:0] dmem_dout,
  input wire h_req,
  input wire [3:0] h_cmd,
  input wire [1:0] h_thread,
  input wire [9:0] h_addr,
  input wire [15:0] h_wdata,
  input wire [15:0] pins_in
);
    reg rst = 1'b1;
    always @(posedge clk) rst <= 1'b0;
    wire  imem_men;
    wire  imem_wen;
    wire [8:0] imem_addr;
    wire [31:0] imem_din;
    wire [31:0] imem_bm;
    wire  dmem_men;
    wire  dmem_wen;
    wire [8:0] dmem_addr;
    wire [31:0] dmem_din;
    wire [31:0] dmem_bm;
    wire  h_ack;
    wire  h_err;
    wire [15:0] h_rdata;
    wire [3:0] running_o;
    wire  attn;
    wire [13:0] pins_out;
    wire [13:0] pins_oe;
    pe_core dut (
        .clk(clk), .rst(rst),
        .imem_dout(imem_dout),
        .dmem_dout(dmem_dout),
        .h_req(h_req),
        .h_cmd(h_cmd),
        .h_thread(h_thread),
        .h_addr(h_addr),
        .h_wdata(h_wdata),
        .pins_in(pins_in),
        .imem_men(imem_men),
        .imem_wen(imem_wen),
        .imem_addr(imem_addr),
        .imem_din(imem_din),
        .imem_bm(imem_bm),
        .dmem_men(dmem_men),
        .dmem_wen(dmem_wen),
        .dmem_addr(dmem_addr),
        .dmem_din(dmem_din),
        .dmem_bm(dmem_bm),
        .h_ack(h_ack),
        .h_err(h_err),
        .h_rdata(h_rdata),
        .running_o(running_o),
        .attn(attn),
        .pins_out(pins_out),
        .pins_oe(pins_oe));
    // host bus contract
    reg        q_req = 1'b0, q_ack = 1'b0;
    reg [3:0]  q_cmd;
    reg [1:0]  q_thread;
    reg [9:0]  q_addr;
    reg [15:0] q_wdata;
    always @(posedge clk) begin
        q_req <= h_req; q_ack <= h_ack; q_cmd <= h_cmd; q_thread <= h_thread; q_addr <= h_addr; q_wdata <= h_wdata;
    end
    always @(*) begin
        if (rst) assume(!h_req);
        if (q_req && !q_ack) assume(h_req && h_cmd == q_cmd && h_thread == q_thread && h_addr == q_addr && h_wdata == q_wdata);
        if (q_ack) assume(!h_req);
    end
endmodule
