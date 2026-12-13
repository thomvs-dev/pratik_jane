// top_zed: ZedBoard (XC7Z020) image of tt_um_thomvs_pe, PL only (fpga/README.md).
// The TT module is instantiated unchanged; only the memory kind (block RAM with seeded random
// contents), the clock source and the wrapper below differ from the chip.
//
// Pmods (3.3 V, bank 13), TT demo-board order:
//   JA1-4,7-10 = ui_in[0:7]      (ui5-7 are the host SCK, CS_n, MOSI when SW2 = 0)
//   JB1-4,7-10 = uo_out[0:7]     (uo6 ATTN, uo7 host MISO)
//   JC1-4,7-10 = uio[0:7]        (IOBUF, output enable = uio_oe)
//   JD1 ext clock in, JD2 ext rst_n in (pulled up), JD3 SCK, JD4 CS_n, JD7 MOSI in,
//   JD8 MISO out, JD9 ATTN out, JD10 not used   (host on JD when SW2 = 1)
// JTAG: the host can also come over the programming cable (jtag_host.v). It takes over from the
// Pmod host pins at its first frame and gives them back on BTNC.
// Board: BTNC = reset, SW0 = 40 MHz (else 48), SW1 = external clock on JD1, SW2 = host on JD.
// LEDs: LD0 ATTN, LD1 clock alive (TIME/2^24), LD2 MMCM-side hold released, LD3 SW0 echo,
//       LD4-7 uo_out[0:3].
`default_nettype none
module top_zed #(
    parameter IMEM_INIT = "imem_init.hex",
    parameter DMEM_INIT = "dmem_init.hex"
) (
    input  wire       GCLK,
    input  wire       BTNC,
    input  wire [2:0] SW,
    output wire [7:0] LD,
    input  wire [7:0] JA,
    output wire [7:0] JB,
    inout  wire [7:0] JC,
    input  wire       JD_CLK,
    input  wire       JD_RSTN,
    input  wire       JD_SCK,
    input  wire       JD_CSN,
    input  wire       JD_MOSI,
    output wire       JD_MISO,
    output wire       JD_ATTN
);
    // JD1 is not a clock-capable pin: explicit IBUF so zed.xdc can name the net that needs
    // CLOCK_DEDICATED_ROUTE FALSE (the IBUF output, not the pad net).
    wire jd_clk_ibuf;
    IBUF u_jd_clk (.I(JD_CLK), .O(jd_clk_ibuf));

    wire clk, hold;
    clkgen_zed u_clk (.clk100(GCLK), .ext_clk(jd_clk_ibuf), .sel40(SW[0]), .sel_ext(SW[1]),
                      .clk(clk), .hold(hold));

    // reset: button, external pin, clock switching. tt_um's rst_sync releases it on clk.
    wire jt_active, jt_rst, jt_sck, jt_csn, jt_mosi;
    wire rst_n = !BTNC && JD_RSTN && !hold && !jt_rst;

    // host source: TT order on JA (SW2 = 0) or the JD header (SW2 = 1)
    reg  [1:0] hsel;
    always @(posedge clk) hsel <= {hsel[0], SW[2]};
    wire [7:0] ui = jt_active ? {jt_mosi, jt_csn, jt_sck, JA[4:0]} :
                    hsel[1]   ? {JD_MOSI, JD_CSN, JD_SCK, JA[4:0]} : JA;

    wire [7:0] uo, uio_out, uio_oe, uio_in;
    tt_um_thomvs_pe #(.MEM_KIND(3), .IMEM_INIT(IMEM_INIT), .DMEM_INIT(DMEM_INIT)) u_tt (
        .ui_in(ui), .uo_out(uo), .uio_in(uio_in), .uio_out(uio_out), .uio_oe(uio_oe),
        .ena(1'b1), .clk(clk), .rst_n(rst_n));

    (* ASYNC_REG = "TRUE" *) reg [1:0] jt_clr;
    always @(posedge clk) jt_clr <= {jt_clr[0], BTNC || hold};
    jtag_host u_jtag (
        .clk(clk), .rst(jt_clr[1]), .active(jt_active), .dut_rst(jt_rst),
        .sck(jt_sck), .cs_n(jt_csn), .mosi(jt_mosi), .miso(uo[7]), .attn(uo[6]));

    genvar g;
    generate for (g = 0; g < 8; g = g + 1) begin : g_uio
        IOBUF u_io (.I(uio_out[g]), .T(!uio_oe[g]), .O(uio_in[g]), .IO(JC[g]));
    end endgenerate

    assign JB      = uo;
    assign JD_MISO = uo[7];
    assign JD_ATTN = uo[6];

    reg [24:0] alive;
    always @(posedge clk) alive <= alive + 25'd1;
    assign LD = {uo[3:0], SW[0], !hold, alive[24], uo[6]};
endmodule
