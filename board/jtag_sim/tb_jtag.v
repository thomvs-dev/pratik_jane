// Stands in for xsdb + the board: reads the line protocol of board/jtag_bridge.tcl on stdin and
// plays the scans into the real top_zed. The scan chain has another device in BYPASS on each
// side, as on the ZedBoard (ARM DAP). A jumper loops JC7 (MOSI) to JA2, as in board/README.md.
// Run: make -C board/jtag_sim
`timescale 1ps/1ps
`default_nettype none
module tb_jtag;
    reg        gclk = 0, btnc = 1;
    wire [7:0] ld, jb, jc;
    wire       jd_miso, jd_attn;
    pullup p_jc [7:0] (jc);
    always #5000 gclk = !gclk;
    // host pins of both Pmods at unhelpful levels: the bridge must not depend on them
    top_zed dut (.GCLK(gclk), .BTNC(btnc), .SW(3'b000), .LD(ld), .JA({3'b110, 3'b000, jc[4], 1'b1}),
        .JB(jb), .JC(jc), .JD_CLK(1'b0), .JD_RSTN(1'b1), .JD_SCK(1'b0), .JD_CSN(1'b1),
        .JD_MOSI(1'b0), .JD_MISO(jd_miso), .JD_ATTN(jd_attn));

    localparam HT = 250000;            // 2 MHz TCK, the fastest the Python side uses
    localparam STDIN = 32'h8000_0000;
    reg byp_in = 0, byp_out = 0;
    integer c, n, v;
    reg [8*4-1:0] word;

    task clock_bit(input b, output q);  // one TCK in Shift-DR
        begin
            dut.u_jtag.u_bscan.TDI = byp_in;
            #HT;
            q = byp_out;
            dut.u_jtag.u_bscan.TCK = 1;
            byp_in  = b;
            byp_out = dut.u_jtag.u_bscan.tdo_q;
            #HT;
            dut.u_jtag.u_bscan.TCK = 0;
        end
    endtask

    reg q;
    initial begin
        #1000000 btnc = 0;
        #10000000;
        $display("@@ok sim"); $fflush;
        c = $fgetc(STDIN);
        while (c != -1) begin
            word = 0;
            while (c != " " && c != "\n" && c != -1) begin word = {word[23:0], c[7:0]}; c = $fgetc(STDIN); end
            if (word == "scan") begin
                $write("@@ok ");
                byp_in = 0; byp_out = 0;
                dut.u_jtag.u_bscan.SEL = 1; dut.u_jtag.u_bscan.SHIFT = 1;
                c = $fgetc(STDIN);
                while (c == "0" || c == "1") begin
                    clock_bit(c == "1", q);
                    $write("%0d", q);
                    c = $fgetc(STDIN);
                end
                dut.u_jtag.u_bscan.SHIFT = 0;
                #(4 * HT);
                $display("");
            end else if (word == "idle") begin
                v = 0;
                c = $fgetc(STDIN);
                while (c >= "0" && c <= "9") begin v = v * 10 + c - "0"; c = $fgetc(STDIN); end
                for (n = 0; n < v; n = n + 1) #1000;
                $display("@@ok");
            end else if (word == "open") $display("@@ok tck 2000000");
            else if (word == "quit") $finish;
            else if (word != 0) $display("@@err unknown command");
            $fflush;
            while (c != "\n" && c != -1) c = $fgetc(STDIN);
            if (c != -1) c = $fgetc(STDIN);
        end
        $finish;
    end
endmodule
