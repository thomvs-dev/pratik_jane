// rst_sync: asynchronous assert, synchronous deassert (design rule 2).
// Output is active-high so the rest of the design uses a plain synchronous reset.
`default_nettype none
module rst_sync (
    input  wire clk,
    input  wire rst_n,
    output wire rst
);
    reg [1:0] s;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) s <= 2'b00;
        else        s <= {s[0], 1'b1};
    end
    assign rst = !s[1];
endmodule
