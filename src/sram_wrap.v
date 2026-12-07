// sram_wrap: 512 x 32 single-port memory with a 32-bit bit mask and one-cycle read.
// MEM_KIND: 0 = behavioural model (simulation, FPGA block RAM)
//           1 = IHP macro RM_IHPSG13_1P_512x32_c2_bm_bist (A_DLY tied 1, BIST off)
//           2 = latch fallback (G1 no-go path; not written yet)
//           3 = FPGA block RAM (byte write enables; the core only writes whole halfwords),
//               initialised from INIT_FILE (seeded random data per build, fpga/README.md)
// DOUT holds its value when there is no read, like the macro.
`default_nettype none
module sram_wrap #(
    parameter MEM_KIND = 0,
    parameter INIT_FILE = ""
) (
    input  wire        clk,
    input  wire        men,
    input  wire        wen,
    input  wire [8:0]  addr,
    input  wire [31:0] din,
    input  wire [31:0] bm,
    output wire [31:0] dout
);
    generate
        if (MEM_KIND == 1) begin : g_macro
            RM_IHPSG13_1P_512x32_c2_bm_bist u_mem (
                .A_CLK(clk), .A_MEN(men), .A_WEN(wen), .A_REN(!wen), .A_ADDR(addr),
                .A_DIN(din), .A_DLY(1'b1), .A_DOUT(dout), .A_BM(bm),
                .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
                .A_BIST_REN(1'b0), .A_BIST_ADDR(9'd0), .A_BIST_DIN(32'd0), .A_BIST_BM(32'd0));
        end else if (MEM_KIND == 3) begin : g_fpga
            (* ram_style = "block" *) reg [31:0] mem [0:511];
            reg [31:0] q;
            integer b;
            initial if (INIT_FILE != "") $readmemh(INIT_FILE, mem);
            always @(posedge clk) begin
                if (men && wen) begin
                    for (b = 0; b < 4; b = b + 1)
                        if (bm[8 * b]) mem[addr][8 * b +: 8] <= din[8 * b +: 8];
                end else if (men) q <= mem[addr];
            end
            assign dout = q;
        end else begin : g_behav
            reg [31:0] mem [0:511];
            reg [31:0] q;
`ifdef SIM_RANDOM_INIT
            integer n;
            initial for (n = 0; n < 512; n = n + 1) mem[n] = $random;
`endif
            always @(posedge clk) begin
                if (men && wen) mem[addr] <= (mem[addr] & ~bm) | (din & bm);
                else if (men)   q <= mem[addr];
            end
            assign dout = q;
        end
    endgenerate
endmodule
