// Self-checking simulation of the ZedBoard image (fpga/README.md, B2 shape):
//  1. host on JA (TT order): read the build stamp from DMEM words 510-511 (random-init BRAM),
//     run the boot ROM, decode "PE\n" from JC1 (uio[0]) as 8N1;
//  2. host on JD (SW2 = 1): ID command returns 0x5045.
// Run: make -C fpga/sim
`timescale 1ps/1ps
`default_nettype none
module tb_zed;
    reg        gclk = 0, btnc = 1;
    reg  [2:0] sw = 3'b000;
    wire [7:0] ld, jb;
    wire [7:0] jc;
    reg  [7:0] ja = 8'b0100_0000;
    reg        jd_sck = 0, jd_csn = 1, jd_mosi = 0;
    wire       jd_miso, jd_attn;
    pullup p_jc [7:0] (jc);
    always #5000 gclk = !gclk;

    top_zed #(.IMEM_INIT("imem_init.hex"), .DMEM_INIT("dmem_init.hex")) dut (
        .GCLK(gclk), .BTNC(btnc), .SW(sw), .LD(ld), .JA(ja), .JB(jb), .JC(jc),
        .JD_CLK(1'b0), .JD_RSTN(1'b1), .JD_SCK(jd_sck), .JD_CSN(jd_csn), .JD_MOSI(jd_mosi),
        .JD_MISO(jd_miso), .JD_ATTN(jd_attn));

    localparam HALF = 100000;   // SCK half period 100 ns (5 MHz < 48 MHz / 8)
    reg [7:0] rx [0:15];
    integer   n, errors = 0;
    reg       use_jd = 0;

    task spi_byte(input [7:0] o, output [7:0] r);
        integer i;
        begin
            r = 0;
            for (i = 7; i >= 0; i = i - 1) begin
                if (use_jd) jd_mosi = o[i]; else ja[7] = o[i];
                #HALF;
                if (use_jd) jd_sck = 1; else ja[5] = 1;
                r = {r[6:0], use_jd ? jd_miso : jb[7]};
                #HALF;
                if (use_jd) jd_sck = 0; else ja[5] = 0;
            end
        end
    endtask

    task xfer(input integer len, input [8*16-1:0] bytes);
        integer k;
        reg [7:0] r;
        begin
            if (use_jd) jd_csn = 0; else ja[6] = 0;
            #HALF;
            for (k = 0; k < len; k = k + 1) begin
                spi_byte(bytes[8 * (len - 1 - k) +: 8], r);
                rx[k] = r;
            end
            #HALF;
            if (use_jd) jd_csn = 1; else ja[6] = 1;
            #(4 * HALF);
        end
    endtask

    // 8N1 decoder on JC1 = uio[0] at 16 design cycles per bit (48 MHz)
    localparam BIT = 16 * 20833;
    reg [7:0] got [0:7];
    integer   ng = 0;
    initial begin : uart
        integer b;
        reg [7:0] c;
        forever begin
            @(negedge jc[0]);
            #(BIT / 2);
            if (jc[0] == 0) begin
                for (b = 0; b < 8; b = b + 1) begin #BIT; c[b] = jc[0]; end
                #BIT;
                if (ng < 8) got[ng] = c;
                ng = ng + 1;
            end
        end
    end

    reg [31:0] dmem_init [0:511];
    initial begin
        $readmemh("dmem_init.hex", dmem_init);
        #1000000 btnc = 0;
        #300000000;   // MMCM lock (stub: 200 us) and the switch hold
        // build stamp: DMEM halfwords 1020-1023 (words 510, 511)
        xfer(9, {8'h04, 8'h03, 8'hFC, 8'h00, 40'h0});
        if ({rx[6], rx[7], rx[4], rx[5]} !== dmem_init[510]) begin
            $display("FAIL seed word %h%h%h%h vs %h", rx[6], rx[7], rx[4], rx[5], dmem_init[510]); errors = errors + 1;
        end
        xfer(7, {8'h04, 8'h03, 8'hFF, 8'h00, 24'h0});
        if ({rx[4], rx[5]} !== dmem_init[511][31:16]) begin
            $display("FAIL commit half %h%h", rx[4], rx[5]); errors = errors + 1;
        end
        // boot ROM: r6 = 16 (PDIV) in T0 and T1, T1 PC = 22, RUN T0+T1
        xfer(5, {8'h22, 8'd0, 8'd6, 8'd0, 8'd16});
        xfer(5, {8'h22, 8'd1, 8'd6, 8'd0, 8'd16});
        xfer(4, {8'h13, 8'd1, 8'd0, 8'd22});
        xfer(2, {8'h10, 8'h03});
        #(60 * BIT);
        if (ng < 3 || got[0] != "P" || got[1] != "E" || got[2] != 8'h0A) begin
            $display("FAIL UART: %0d chars %h %h %h", ng, got[0], got[1], got[2]); errors = errors + 1;
        end
        // host on JD
        sw[2] = 1; use_jd = 1;
        #1000000;
        xfer(5, {8'h7F, 32'h0});
        if (rx[1] != 8'h50 || rx[2] != 8'h45) begin
            $display("FAIL JD ID %h %h", rx[1], rx[2]); errors = errors + 1;
        end
        if (errors == 0) $display("PASS tb_zed: stamp, ROM UART \"PE\\n\", JD host");
        else $display("FAIL tb_zed: %0d errors", errors);
        $finish;
    end
    initial begin #900000000; $display("FAIL timeout"); $finish; end
endmodule
