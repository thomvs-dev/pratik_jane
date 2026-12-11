// F31 (part): rst_sync under an arbitrary rst_n, including pulses and glitches shorter than a
// clock period. multiclock mode: the solver steps a global clock; clk is generated with a
// period of 4 steps and rst_n is free in every step, so it can pulse for a quarter period.
`default_nettype none
module fv_rst_sync (
    input wire rst_n
);
    (* gclk *) reg gclk;
    reg [1:0] ph = 2'd0;
    always @(posedge gclk) ph <= ph + 2'd1;
    wire clk = ph[1];

    wire rst;
    rst_sync dut (.clk(clk), .rst_n(rst_n), .rst(rst));

    // Ghost: rising clk edges seen with rst_n high since rst_n was last low. The design's
    // flops update in the same solver step as the clk rise, so it is counted there. An edge
    // in the same instant rst_n releases is a recovery/removal violation (checked by STA):
    // it is not counted, and the model's flop does not capture on it either.
    reg       rst_n_q = 1'b0;
    reg [1:0] clean = 2'd0;
    wire      rise = (ph == 2'd2) && rst_n_q;
    wire [1:0] clean_now = !rst_n ? 2'd0 : (rise && clean != 2'd3) ? clean + 2'd1 : clean;
    always @(posedge gclk) begin
        rst_n_q <= rst_n;
        clean   <= clean_now;
    end
    initial assume(!rst_n);                  // power-on: reset asserted at time 0

    always @(*) begin
        // asynchronous assert: rst is high in the same instant rst_n is low
        if (!rst_n) assert(rst);
        // synchronous release: rst is high until exactly two clean rising edges, then low
        if (clean_now < 2'd2) assert(rst);
        else assert(!rst);
    end
`ifdef COVER
    always @(*) cover(clean_now == 2'd3 && !rst);
`endif
endmodule
