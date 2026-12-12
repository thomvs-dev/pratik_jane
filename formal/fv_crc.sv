// F8 harness: pe_crc with every input free and its registers free at the start (no reset
// sequence), so the assertion inside pe_crc.v covers every CFG, POLY, VAL, feed and snoop bit.
`default_nettype none
module fv_crc #(parameter W = 32) (
    input wire clk, input wire we, input wire we_host, input wire [2:0] wa, input wire [15:0] wd,
    input wire clr, input wire feed_v, input wire [15:0] feed_d, input wire [4:0] feed_n,
    input wire [3:0] sn_tx_v, input wire [3:0] sn_tx_b, input wire [3:0] sn_rx_v, input wire [3:0] sn_rx_b,
    input wire [2:0] ra
);
    wire [15:0] rd;
    wire        busy_next;
    always @(*) assume(feed_n >= 5'd1 && feed_n <= 5'd16);
    pe_crc #(.W(W)) dut (
        .clk(clk), .rst(1'b0), .we(we), .we_host(we_host), .wa(wa), .wd(wd), .clr(clr),
        .feed_v(feed_v), .feed_d(feed_d), .feed_n(feed_n),
        .sn_tx_v(sn_tx_v), .sn_tx_b(sn_tx_b), .sn_rx_v(sn_rx_v), .sn_rx_b(sn_rx_b),
        .ra(ra), .rd(rd), .busy_next(busy_next));
endmodule
