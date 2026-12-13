// Formal harness for host_spi (formal/spi.sby): F6, the SPI loader. The reference decoder
// and the properties are in src/host_spi.v under FORMAL (they need the loader's state for
// the induction invariants); this harness supplies the contracts.
// The reference works on the raw pins (CS, SCK, MOSI) and predicts every write the
// host must make on the bus: WR_IMEM / WR_DMEM (auto-increment), WR_CSR, WR_THREAD and
// SET_PC. Properties:
//  - every write-type bus request the loader makes is the one the reference predicts, with
//    the right command, thread, address and data (no write from a partial frame, none while
//    CS is high, none twice);
//  - every predicted write is requested within a few cycles (none dropped).
// SCHED_LOAD makes its own sequence of CSR writes (SCHED_CTRL, TAB0-3), which T-HOST tests
// cover; while the current command is SCHED_LOAD, CSR writes are not checked here.
// Pin contract (mode 0, SCK <= clk/8): CS, SCK and MOSI change at least 4 cycles apart; CS
// and MOSI change only while SCK is low. Bus contract: h_ack only while h_req, within 3
// cycles. h_rdata and h_err are free.
`default_nettype none
module fv_spi (
    input wire        clk,
    input wire        sck_in,
    input wire        cs_n_in,
    input wire        mosi_in,
    input wire        h_ack,
    input wire        h_err,
    input wire [15:0] h_rdata
);

    reg rst = 1'b1;
    always @(posedge clk) rst <= 1'b0;

    wire        miso, h_req;
    wire [3:0]  h_cmd;
    wire [1:0]  h_thread;
    wire [9:0]  h_addr;
    wire [15:0] h_wdata;
    host_spi dut (
        .clk(clk), .rst(rst), .sck_in(sck_in), .cs_n_in(cs_n_in), .mosi_in(mosi_in), .miso(miso),
        .h_req(h_req), .h_cmd(h_cmd), .h_thread(h_thread), .h_addr(h_addr), .h_wdata(h_wdata),
        .h_ack(h_ack), .h_err(h_err), .h_rdata(h_rdata));

    // ---------------- pin and bus contracts ----------------
    reg       p_sck = 1'b0, p_cs = 1'b1, p_mosi = 1'b0;
    reg [2:0] gap = 3'd0;                    // cycles since the last pin change (saturates)
    reg       q_req = 1'b0, q_ack = 1'b0;
    reg [1:0] wait_c = 2'd0;
    wire      chg = (sck_in != p_sck) || (cs_n_in != p_cs) || (mosi_in != p_mosi);
    always @(posedge clk) begin
        p_sck <= sck_in; p_cs <= cs_n_in; p_mosi <= mosi_in;
        gap   <= chg ? 3'd0 : (gap == 3'd7 ? gap : gap + 3'd1);
        q_req <= h_req; q_ack <= h_ack;
        wait_c <= (h_req && !h_ack) ? wait_c + 2'd1 : 2'd0;
    end
    always @(*) begin
        if (rst) assume(cs_n_in && !sck_in);
        if (chg) assume(gap >= 3'd3);
        if (cs_n_in != p_cs || mosi_in != p_mosi) assume(!sck_in && !p_sck);
        if (h_ack) assume(h_req);
        if (wait_c == 2'd3) assume(h_ack);
    end

endmodule
