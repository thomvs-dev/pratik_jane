// clkgen_zed: design clock for the ZedBoard image (fpga/README.md, plan section 4).
// MMCM from the 100 MHz PL oscillator: /5 = 20 MHz PFD, x48 = 960 MHz VCO, CLKOUT0 /20 = 48.000 MHz,
// CLKOUT1 /24 = 40.000 MHz. (CLKFBOUT_MULT_F only takes steps of 0.125, so x9.6 is not legal;
// -1 grade limits: VCO 600-1200 MHz, PFD 10-450 MHz.) sel40 picks 40 MHz, sel_ext picks the external clock (JD1),
// both through glitch-free BUFGMUX_CTRLs. The design is held in reset while the MMCM is
// unlocked and for 256 oscillator cycles after any change of the select switches.
`default_nettype none
module clkgen_zed (
    input  wire clk100,
    input  wire ext_clk,
    input  wire sel40,       // async switch
    input  wire sel_ext,     // async switch
    output wire clk,
    output wire hold         // to the design reset (synchronous to clk100)
);
    wire fb, c48, c40, locked;
    MMCME2_BASE #(
        .CLKIN1_PERIOD(10.0), .DIVCLK_DIVIDE(5), .CLKFBOUT_MULT_F(48.0),
        .CLKOUT0_DIVIDE_F(20.0), .CLKOUT1_DIVIDE(24)
    ) u_mmcm (
        .CLKIN1(clk100), .CLKFBIN(fb), .CLKFBOUT(fb), .CLKFBOUTB(), .RST(1'b0), .PWRDWN(1'b0),
        .CLKOUT0(c48), .CLKOUT0B(), .CLKOUT1(c40), .CLKOUT1B(), .CLKOUT2(), .CLKOUT2B(),
        .CLKOUT3(), .CLKOUT3B(), .CLKOUT4(), .CLKOUT5(), .CLKOUT6(), .LOCKED(locked));

    // switch synchronisers and change detector in the 100 MHz domain
    reg [2:0] s40, sext;
    reg [7:0] cnt;
    reg       hold_r;
    always @(posedge clk100) begin
        s40  <= {s40[1:0], sel40};
        sext <= {sext[1:0], sel_ext};
        if (!locked || s40[2] != s40[1] || sext[2] != sext[1]) cnt <= 8'hFF;
        else if (cnt != 8'd0) cnt <= cnt - 8'd1;
        hold_r <= cnt != 8'd0;
    end
    assign hold = hold_r;

    wire cint;
    BUFGMUX_CTRL u_mux_int (.I0(c48), .I1(c40), .S(s40[2]), .O(cint));
    BUFGMUX_CTRL u_mux_ext (.I0(cint), .I1(ext_clk), .S(sext[2]), .O(clk));
endmodule
