// jtag_host: host SPI over the FPGA's own JTAG port, so a laptop with only a JTAG cable can run
// board/selftest.py (--link jtag:). One DR scan of the USER4 register carries one SPI frame.
//
// Bits from the laptop (TDI), first bit first:
//   zeros, 16'hA55A, rst, 2'b00, nbits[12:0], nbits of MOSI, at least 4 padding bits
// Bits back (TDO):
//   zeros, 16'hC33C, ATTN, nbits of MISO, zeros
// The sync words make both directions independent of how many bypass bits the other devices
// in the chain add. nbits = 0 only sets the reset level (rst = 1 holds the design in reset).
//
// TCK is sampled by clk like any other input (no second clock domain), so TCK must be at most
// clk/16; board/pe_host.py uses at most 2 MHz. MOSI changes after TCK rises and SCK rises
// after TCK falls, so the slave sees SPI mode 0 with SCK = TCK.
//
// "active" goes high with the first valid header and stays high until rst: until then the host
// pins on the Pmods work as before. USER4 keeps clear of Vivado's debug hub (USER1).
`default_nettype none
module jtag_host (
    input  wire clk,
    input  wire rst,         // synchronous: button or clock switching, not the bridge's own reset
    output reg  active,
    output reg  dut_rst,
    output reg  sck,
    output reg  cs_n,
    output reg  mosi,
    input  wire miso,
    input  wire attn
);
    localparam [15:0] SYNC_IN = 16'hA55A, SYNC_OUT = 16'hC33C;

    wire jtck, jtdi, jsel, jshift;
    reg  tdo;
    BSCANE2 #(.JTAG_CHAIN(4)) u_bscan (
        .TCK(jtck), .TDI(jtdi), .SEL(jsel), .SHIFT(jshift), .TDO(tdo),
        .CAPTURE(), .DRCK(), .RESET(), .RUNTEST(), .TMS(), .UPDATE());

    (* ASYNC_REG = "TRUE" *) reg [2:0] tck_s;
    (* ASYNC_REG = "TRUE" *) reg [1:0] tdi_s, sh_s;
    always @(posedge clk) begin
        tck_s <= {tck_s[1:0], jtck};
        tdi_s <= {tdi_s[0], jtdi};
        sh_s  <= {sh_s[0], jsel && jshift};
    end
    wire shifting = sh_s[1];
    wire tck_r = shifting &&  tck_s[1] && !tck_s[2];
    wire tck_f = shifting && !tck_s[1] &&  tck_s[2];
    wire d     = tdi_s[1];

    localparam [1:0] S_SYNC = 2'd0, S_HDR = 2'd1, S_XFER = 2'd2, S_DONE = 2'd3;
    reg [1:0]  st;
    reg [15:0] sr;
    reg [3:0]  hcnt;
    reg [12:0] left;         // MOSI bits still to take
    reg        first;        // next XFER tick sends ATTN
    reg        bit_open;     // a MOSI bit is out and waits for its SCK pulse
    reg        miso_q;

    always @(posedge clk) begin
        if (rst) begin
            st <= S_SYNC; sr <= 16'd0; hcnt <= 4'd0; left <= 13'd0; first <= 1'b0; bit_open <= 1'b0;
            miso_q <= 1'b0; tdo <= 1'b0; sck <= 1'b0; cs_n <= 1'b1; mosi <= 1'b0;
            active <= 1'b0; dut_rst <= 1'b0;
        end else if (!shifting) begin
            // between scans, or a scan that ended early: idle SPI, look for a new sync word
            st <= S_SYNC; sr <= 16'd0; hcnt <= 4'd0; bit_open <= 1'b0;
            tdo <= 1'b0; sck <= 1'b0; cs_n <= 1'b1;
        end else begin
            if (tck_r) begin
                sr <= {sr[14:0], d};
                case (st)
                    S_SYNC: if ({sr[14:0], d} == SYNC_IN) begin st <= S_HDR; hcnt <= 4'd0; end
                    S_HDR: begin
                        tdo  <= SYNC_OUT[4'd15 - hcnt];
                        hcnt <= hcnt + 4'd1;
                        if (hcnt == 4'd15) begin
                            active  <= 1'b1;
                            dut_rst <= sr[14];
                            left    <= {sr[11:0], d};
                            first   <= 1'b1;
                            cs_n    <= {sr[11:0], d} == 13'd0;
                            st      <= S_XFER;
                        end
                    end
                    S_XFER: begin
                        tdo   <= first ? attn : miso_q;
                        first <= 1'b0;
                        sck   <= 1'b0;
                        if (left != 13'd0) begin
                            mosi <= d; bit_open <= 1'b1; left <= left - 13'd1;
                        end else st <= S_DONE;
                    end
                    S_DONE: begin tdo <= 1'b0; cs_n <= 1'b1; end
                endcase
            end
            if (tck_f && bit_open) begin
                sck <= 1'b1; miso_q <= miso; bit_open <= 1'b0;
            end
        end
    end
endmodule
