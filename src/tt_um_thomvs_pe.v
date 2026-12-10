// tt_um_thomvs_pe: Tiny Tapeout top for the protocol emulator (v3).
// Pin map (README section 12): ui[5] HOST_SCK, ui[6] HOST_CS_n, ui[7] HOST_MOSI,
// uo[7] HOST_MISO, uo[6] ATTN. Protocol pins (docs/ports.md): outputs O0-O7 = uio[0:7],
// O8-O13 = uo[0:5]; inputs I0-I7 = uio_in, I8-I12 = ui[0:4], I13-I15 = host SCK/CS_n/MOSI.
// Every pad output comes from a flop; inputs pass a 2-flop synchroniser.
`default_nettype none

module tt_um_thomvs_pe #(
    parameter MEM_KIND = 1,         // 1 = IHP SRAM macros (hardening); tests override to 0; FPGA 3
    parameter IMEM_INIT = "",       // FPGA only: $readmemh files (seeded random contents)
    parameter DMEM_INIT = ""
) (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);
    wire rst;
    rst_sync u_rst (.clk(clk), .rst_n(rst_n), .rst(rst));

    wire        h_req, h_ack, h_err;
    wire [3:0]  h_cmd;
    wire [1:0]  h_thread;
    wire [9:0]  h_addr;
    wire [15:0] h_wdata, h_rdata;
    wire        miso;

    host_spi u_host (
        .clk(clk), .rst(rst), .sck_in(ui_in[5]), .cs_n_in(ui_in[6]), .mosi_in(ui_in[7]), .miso(miso),
        .h_req(h_req), .h_cmd(h_cmd), .h_thread(h_thread), .h_addr(h_addr), .h_wdata(h_wdata),
        .h_ack(h_ack), .h_err(h_err), .h_rdata(h_rdata));

    wire        im_men, im_wen, dm_men, dm_wen;
    wire [8:0]  im_addr, dm_addr;
    wire [31:0] im_din, im_bm, im_dout, dm_din, dm_bm, dm_dout;
    wire [3:0]  running;
    wire        attn;
    wire [13:0] pins_out, pins_oe;

    // input space I0-I15 (docs/ports.md) through a 2-flop synchroniser
    reg  [15:0] pin_s1, pins_in;
    always @(posedge clk or posedge rst) begin
        if (rst) begin pin_s1 <= 16'd0; pins_in <= 16'd0; end
        else begin pin_s1 <= {ui_in[7:5], ui_in[4:0], uio_in}; pins_in <= pin_s1; end
    end

    pe_core u_core (
        .clk(clk), .rst(rst),
        .imem_men(im_men), .imem_wen(im_wen), .imem_addr(im_addr), .imem_din(im_din), .imem_bm(im_bm), .imem_dout(im_dout),
        .dmem_men(dm_men), .dmem_wen(dm_wen), .dmem_addr(dm_addr), .dmem_din(dm_din), .dmem_bm(dm_bm), .dmem_dout(dm_dout),
        .h_req(h_req), .h_cmd(h_cmd), .h_thread(h_thread), .h_addr(h_addr), .h_wdata(h_wdata),
        .h_ack(h_ack), .h_err(h_err), .h_rdata(h_rdata),
        .running_o(running), .attn(attn),
        .pins_in(pins_in), .pins_out(pins_out), .pins_oe(pins_oe)
`ifdef PEFI
        , .t_valid(), .t_thread(), .t_pc(), .t_insn(), .t_blocked(), .t_slot(), .t_borrowed(), .t_cycle()
`endif
    );

    sram_wrap #(.MEM_KIND(MEM_KIND), .INIT_FILE(IMEM_INIT)) u_imem (.clk(clk), .men(im_men), .wen(im_wen), .addr(im_addr),
        .din(im_din), .bm(im_bm), .dout(im_dout));
    sram_wrap #(.MEM_KIND(MEM_KIND), .INIT_FILE(DMEM_INIT)) u_dmem (.clk(clk), .men(dm_men), .wen(dm_wen), .addr(dm_addr),
        .din(dm_din), .bm(dm_bm), .dout(dm_dout));

    // every pad output comes straight from a flop (design rule 4)
    reg        miso_q, attn_q;
    reg [13:0] pout_q, poe_q;
    always @(posedge clk or posedge rst) begin
        if (rst) begin miso_q <= 1'b0; attn_q <= 1'b0; pout_q <= 14'd0; poe_q <= 14'd0; end
        else begin miso_q <= miso; attn_q <= attn; pout_q <= pins_out; poe_q <= pins_oe; end
    end
    assign uo_out  = {miso_q, attn_q, pout_q[13:8]};
    assign uio_out = pout_q[7:0];
    assign uio_oe  = poe_q[7:0];

    wire _unused = &{ena, running, 1'b0};
endmodule
