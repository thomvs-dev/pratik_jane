// Behavioural stand-ins for the Xilinx primitives used by top_zed (simulation only;
// Vivado uses the real cells). The MMCM stub makes exact 48 and 40 MHz clocks.
`timescale 1ps/1ps
module MMCME2_BASE #(
    parameter real CLKIN1_PERIOD = 10.0, parameter integer DIVCLK_DIVIDE = 5,
    parameter real CLKFBOUT_MULT_F = 48.0, parameter real CLKOUT0_DIVIDE_F = 20.0,
    parameter integer CLKOUT1_DIVIDE = 24
) (
    input CLKIN1, input CLKFBIN, output CLKFBOUT, output CLKFBOUTB, input RST, input PWRDWN,
    output reg CLKOUT0, output CLKOUT0B, output reg CLKOUT1, output CLKOUT1B, output CLKOUT2,
    output CLKOUT2B, output CLKOUT3, output CLKOUT3B, output CLKOUT4, output CLKOUT5,
    output CLKOUT6, output reg LOCKED
);
    real vco_ps = CLKIN1_PERIOD * 1000.0 * DIVCLK_DIVIDE / CLKFBOUT_MULT_F;
    initial begin CLKOUT0 = 0; CLKOUT1 = 0; LOCKED = 0; #200000 LOCKED = 1; end
    always #(vco_ps * CLKOUT0_DIVIDE_F / 2.0) CLKOUT0 = !CLKOUT0;
    always #(vco_ps * CLKOUT1_DIVIDE / 2.0) CLKOUT1 = !CLKOUT1;
    assign CLKFBOUT = CLKIN1;
endmodule

module BUFGMUX_CTRL (input I0, input I1, input S, output O);
    assign O = S ? I1 : I0;
endmodule

module IBUF (input I, output O);
    assign O = I;
endmodule

module IOBUF (input I, input T, output O, inout IO);
    assign IO = T ? 1'bz : I;
    assign O = IO;
endmodule

// The testbench plays the TAP: it drives these outputs by hierarchical reference. Like the real
// cell, TDO is taken on the falling edge of TCK.
module BSCANE2 #(parameter integer JTAG_CHAIN = 1) (
    output reg TCK, output reg TDI, output reg SEL, output reg SHIFT, input TDO,
    output CAPTURE, output DRCK, output RESET, output RUNTEST, output TMS, output UPDATE
);
    reg tdo_q = 0;
    initial begin TCK = 0; TDI = 0; SEL = 0; SHIFT = 0; end
    always @(negedge TCK) tdo_q <= TDO;
endmodule
