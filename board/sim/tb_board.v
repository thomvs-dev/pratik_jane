`default_nettype none
`timescale 1ns / 1ps
// Board stand-in for board/sim/test_board.py: the chip with the ZedBoard wiring the board
// tests assume. Pads are wired-AND of the chip and the outside world, so open-drain I2C and
// the LA seeing the chip's own uio outputs both behave as on the FPGA (IOBUF O = pad).
//   ui0  <- uart_rx (partner TX)      ui1 <- uio4 (SPI loopback jumper JC7 -> JA2)
//   ui5-7 host SCK, CS_n, MOSI         uo7 host MISO, uo6 ATTN
//   uio0 -> uart_tx (partner RX)       uio2/3 SDA/SCL with pull-ups (ext_* = 0 pulls low)
module tb_board ();
  reg clk;
  reg rst_n;
  reg [2:0] host = 3'b010;            // {MOSI, CS_n, SCK}
  reg uart_rx = 1'b1;
  reg ext_sda = 1'b1, ext_scl = 1'b1;
  wire [7:0] uo_out, uio_out, uio_oe;
  wire [7:0] ext = {4'hF, ext_scl, ext_sda, 2'b11};
  wire [7:0] pad = (~uio_oe | uio_out) & ext;
  wire uart_tx = pad[0];
  wire sda = pad[2], scl = pad[3];

  tt_um_thomvs_pe #(.MEM_KIND(0)) user_project (
      .ui_in  ({host, 3'b000, pad[4], uart_rx}),
      .uo_out (uo_out),
      .uio_in (pad),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (1'b1),
      .clk    (clk),
      .rst_n  (rst_n)
  );
endmodule
