// host_spi: SPI slave (mode 0, MSB first, SCK <= clk/8) and command FSM for the host.
// implements R-HOST-01 (subset), v2 "Host SPI protocol", v3 5.3
//
// A transaction is CS low, a command byte, arguments, then data. Reads insert one dummy
// byte so the free-slot memory access can finish. Byte n of the transaction (n = 0 is
// the command) is shifted out while byte n is shifted in; "idx" below counts bytes
// received so far, so the byte loaded for output when idx == n is byte n.
//
// Command layouts (bytes after the command):
//   01/03 WR_IMEM/WR_DMEM  a_hi a_lo {d_hi d_lo}*           (auto-increment)
//   02/04 RD_IMEM/RD_DMEM  a_hi a_lo dummy {->d_hi ->d_lo}*
//   05 WR_CSR  thread csr d_hi d_lo        06 RD_CSR  thread csr dummy ->d_hi ->d_lo
//   10 RUN mask   11 HALT mask   12 STEP mask   13 SET_PC thread pc_hi pc_lo
//   15 SCHED_LOAD ctrl e0..e7 dummy ->status   (ctrl = LEN-1 [2:0], BORROW_HALT_EN [3])
//   20 STATUS dummy ->4 bytes                  21 RD_THREAD thread idx dummy ->d_hi ->d_lo
//   22 WR_THREAD thread idx d_hi d_lo          (idx 0-7 regs, 8 PC, 9 flags, 10 bp, 11 status)
//   30 MBOX_WR thread d_hi d_lo                31 MBOX_RD thread dummy ->stat ->d_hi ->d_lo
//   7F ID ->0x50 ->0x45 ->0x00 ->version
// Not yet: 0x14 ROMSEL (boot ROM, R5), 0x16 SCHED_READ (use RD_CSR). The logic analyzer is
// driven through WR_CSR/RD_CSR 0x60-0x67 (docs/la.md), so v2's 0x40-0x42 LA commands are not needed.
`default_nettype none

module host_spi (
    input  wire        clk,
    input  wire        rst,
    input  wire        sck_in,
    input  wire        cs_n_in,
    input  wire        mosi_in,
    output wire        miso,

    output reg         h_req,
    output reg  [3:0]  h_cmd,
    output reg  [1:0]  h_thread,
    output reg  [9:0]  h_addr,
    output reg  [15:0] h_wdata,
    input  wire        h_ack,
    input  wire        h_err,
    input  wire [15:0] h_rdata
);
`include "pe_isa.vh"
    localparam [3:0] D_IMEM_WR = 4'd1, D_IMEM_RD = 4'd2, D_DMEM_WR = 4'd3, D_DMEM_RD = 4'd4,
                     D_CSR_WR  = 4'd5, D_CSR_RD  = 4'd6, D_RUN     = 4'd7, D_HALT    = 4'd8,
                     D_STEP    = 4'd9, D_REG_RD  = 4'd10, D_REG_WR = 4'd11, D_STATUS = 4'd12,
                     D_MBOX_WR = 4'd13, D_MBOX_RD = 4'd14;

    // ---------------- synchronisers and edge detection ----------------
    reg [2:0] sck_s, cs_s;
    reg [1:0] mosi_s;
    always @(posedge clk or posedge rst) begin
        if (rst) begin sck_s <= 3'b000; cs_s <= 3'b111; mosi_s <= 2'b00; end
        else begin
            sck_s  <= {sck_s[1:0], sck_in};
            cs_s   <= {cs_s[1:0], cs_n_in};
            mosi_s <= {mosi_s[0], mosi_in};
        end
    end
    wire cs_act = !cs_s[1];
    wire sck_r  = cs_act && sck_s[1] && !sck_s[2];
    wire sck_f  = cs_act && !sck_s[1] && sck_s[2];

    reg  [2:0]  bitc;
    reg  [7:0]  rx_sr, tx_sr;
    reg  [4:0]  idx;          // bytes received; after 31 it alternates 30/31 so the parity that
                              // streaming uses keeps matching the byte number
    reg         rx_stb;
    reg  [7:0]  rx_byte;
    assign miso = tx_sr[7];

    // ---------------- command state ----------------
    reg  [7:0]  cmd;
    reg  [7:0]  arg1, arg2, dhi;
    reg  [9:0]  maddr;
    reg  [31:0] rbuf;
    reg         rerr;
    reg  [47:0] sbuf;          // SCHED_LOAD entries
    reg  [2:0]  sctrl;
    reg         sborrow;

    // job sequencer: one bus operation at a time
    localparam [3:0] J_NONE = 4'd0, J_MRD = 4'd1, J_ONE = 4'd2, J_RD1 = 4'd3, J_STATUS = 4'd4,
                     J_SCHED = 4'd5, J_MBRD = 4'd6;
    reg  [3:0]  job;
    reg  [2:0]  jstep;

    reg  [7:0]  tx_next;
    always @(*) begin
        tx_next = 8'h00;
        case (cmd)
            HC_ID: case (idx)
                5'd1: tx_next = ID_MAGIC[15:8];
                5'd2: tx_next = ID_MAGIC[7:0];
                5'd3: tx_next = 8'h00;
                5'd4: tx_next = ISA_VERSION;
                default: ;
            endcase
            HC_RD_IMEM, HC_RD_DMEM: if (idx >= 5'd4) tx_next = idx[0] ? rbuf[7:0] : rbuf[15:8];
            HC_RD_CSR, HC_RD_THREAD: if (idx == 5'd4) tx_next = rbuf[15:8]; else if (idx == 5'd5) tx_next = rbuf[7:0];
            HC_STATUS: case (idx)
                5'd2: tx_next = rbuf[31:24];
                5'd3: tx_next = rbuf[23:16];
                5'd4: tx_next = rbuf[15:8];
                5'd5: tx_next = rbuf[7:0];
                default: ;
            endcase
            HC_MBOX_RD: case (idx)
                5'd3: tx_next = {7'd0, !rerr};          // 1 = data valid (mailbox was full)
                5'd4: tx_next = rbuf[15:8];
                5'd5: tx_next = rbuf[7:0];
                default: ;
            endcase
            HC_SCHED_LOAD: if (idx == 5'd11) tx_next = rbuf[7:0];
            default: ;
        endcase
    end

    wire tx_load = sck_f && bitc == 3'd0;      // first falling edge after a byte boundary

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            bitc <= 3'd0; rx_sr <= 8'd0; tx_sr <= 8'd0; idx <= 5'd0; rx_stb <= 1'b0; rx_byte <= 8'd0;
            cmd <= 8'd0; arg1 <= 8'd0; arg2 <= 8'd0; dhi <= 8'd0; maddr <= 10'd0; rbuf <= 32'd0; rerr <= 1'b0;
            sbuf <= 48'd0; sctrl <= 3'd0; sborrow <= 1'b0;
            job <= J_NONE; jstep <= 3'd0;
            h_req <= 1'b0; h_cmd <= 4'd0; h_thread <= 2'd0; h_addr <= 10'd0; h_wdata <= 16'd0;
        end else begin
            rx_stb <= 1'b0;
            // ---------------- bit level ----------------
            if (!cs_act) begin
                bitc <= 3'd0;
                idx  <= 5'd0;
            end else begin
                if (sck_r) begin
                    rx_sr <= {rx_sr[6:0], mosi_s[1]};
                    bitc  <= bitc + 3'd1;
                    if (bitc == 3'd7) begin
                        rx_stb  <= 1'b1;
                        rx_byte <= {rx_sr[6:0], mosi_s[1]};
                    end
                end
                if (sck_f) tx_sr <= tx_load ? tx_next : {tx_sr[6:0], 1'b0};
            end
            if (!cs_act) tx_sr <= 8'd0;

            // ---------------- byte level ----------------
            if (rx_stb) begin
                idx <= (idx == 5'd31) ? 5'd30 : idx + 5'd1;
                if (idx == 5'd0) cmd <= rx_byte;
                if (idx == 5'd1) arg1 <= rx_byte;
                if (idx == 5'd2) arg2 <= rx_byte;
                case (idx == 5'd0 ? rx_byte : cmd)
                    HC_WR_IMEM, HC_WR_DMEM: begin
                        if (idx == 5'd1) maddr[9:8] <= rx_byte[1:0];
                        if (idx == 5'd2) maddr[7:0] <= rx_byte;
                        if (idx >= 5'd3 && idx[0]) dhi <= rx_byte;
                        if (idx >= 5'd4 && !idx[0]) begin
                            start(J_ONE, (cmd == HC_WR_IMEM) ? D_IMEM_WR : D_DMEM_WR, 2'd0, maddr, {dhi, rx_byte});
                            maddr <= maddr + 10'd1;
                        end
                    end
                    HC_RD_IMEM, HC_RD_DMEM: begin
                        if (idx == 5'd1) maddr[9:8] <= rx_byte[1:0];
                        if (idx == 5'd2) begin
                            maddr[7:0] <= rx_byte;
                            start(J_MRD, (cmd == HC_RD_IMEM) ? D_IMEM_RD : D_DMEM_RD, 2'd0, {maddr[9:8], rx_byte}, 16'd0);
                            maddr <= {maddr[9:8], rx_byte} + 10'd1;
                        end
                    end
                    HC_WR_CSR, HC_WR_THREAD: begin
                        if (idx == 5'd3) dhi <= rx_byte;
                        if (idx == 5'd4) start(J_ONE, (cmd == HC_WR_CSR) ? D_CSR_WR : D_REG_WR,
                                               arg1[1:0], {2'd0, arg2}, {dhi, rx_byte});
                    end
                    HC_RD_CSR, HC_RD_THREAD: begin
                        if (idx == 5'd2) start(J_RD1, (cmd == HC_RD_CSR) ? D_CSR_RD : D_REG_RD,
                                               arg1[1:0], {2'd0, rx_byte}, 16'd0);
                    end
                    HC_RUN, HC_HALT, HC_STEP: begin
                        if (idx == 5'd1) start(J_ONE, (cmd == HC_RUN) ? D_RUN : (cmd == HC_HALT) ? D_HALT : D_STEP,
                                               2'd0, 10'd0, {8'd0, rx_byte});
                    end
                    HC_SET_PC: begin
                        if (idx == 5'd2) dhi <= rx_byte;
                        if (idx == 5'd3) start(J_ONE, D_REG_WR, arg1[1:0], 10'd8, {dhi, rx_byte});
                    end
                    HC_SCHED_LOAD: begin
                        if (idx == 5'd1) begin sctrl <= rx_byte[2:0]; sborrow <= rx_byte[3]; end
                        if (idx >= 5'd2 && idx <= 5'd9) sbuf <= {rx_byte[5:0], sbuf[47:6]};
                        if (idx == 5'd9) start(J_SCHED, D_CSR_WR, 2'd0, {2'd0, CSR_SCHED_CTRL}, {12'd0, sborrow, sctrl});
                    end
                    HC_STATUS: begin
                        if (idx == 5'd0) start(J_STATUS, D_STATUS, 2'd0, 10'd1, 16'd0);
                    end
                    HC_MBOX_WR: begin
                        if (idx == 5'd2) dhi <= rx_byte;
                        if (idx == 5'd3) start(J_ONE, D_MBOX_WR, arg1[1:0], 10'd0, {dhi, rx_byte});
                    end
                    HC_MBOX_RD: begin
                        if (idx == 5'd1) start(J_MBRD, D_MBOX_RD, rx_byte[1:0], 10'd0, 16'd0);
                    end
                    default: ;
                endcase
            end
            // streaming reads: fetch the next word right after the low byte was loaded
            if (tx_load && (cmd == HC_RD_IMEM || cmd == HC_RD_DMEM) && idx >= 5'd5 && idx[0]) begin
                start(J_MRD, (cmd == HC_RD_IMEM) ? D_IMEM_RD : D_DMEM_RD, 2'd0, maddr, 16'd0);
                maddr <= maddr + 10'd1;
            end

            // ---------------- bus sequencer ----------------
            if (h_req && h_ack) begin
                h_req <= 1'b0;
                case (job)
                    J_MRD, J_RD1: begin rbuf[15:0] <= h_rdata; rerr <= h_err; job <= J_NONE; end
                    J_MBRD:       begin rbuf[15:0] <= h_rdata; rerr <= h_err; job <= J_NONE; end
                    J_STATUS: begin
                        if (jstep == 3'd0) begin
                            rbuf[31:16] <= h_rdata; jstep <= 3'd1;
                            h_req <= 1'b1; h_addr <= 10'd0;
                        end else begin
                            rbuf[15:0] <= h_rdata; job <= J_NONE;
                        end
                    end
                    J_SCHED: begin
                        // step 0 wrote SCHED_CTRL; 1..4 write TAB0..3; 5 reads SCHED_STAT
                        jstep  <= jstep + 3'd1;
                        h_req  <= 1'b1;
                        h_cmd  <= (jstep == 3'd4) ? D_CSR_RD : D_CSR_WR;
                        h_addr <= {2'd0, CSR_SCHED_TAB0} + {7'd0, jstep};
                        case (jstep)
                            3'd0: h_wdata <= {2'd0, sbuf[11:6],  2'd0, sbuf[5:0]};
                            3'd1: h_wdata <= {2'd0, sbuf[23:18], 2'd0, sbuf[17:12]};
                            3'd2: h_wdata <= {2'd0, sbuf[35:30], 2'd0, sbuf[29:24]};
                            3'd3: h_wdata <= {2'd0, sbuf[47:42], 2'd0, sbuf[41:36]};
                            3'd4: h_addr  <= {2'd0, CSR_SCHED_STAT};
                            default: begin h_req <= 1'b0; rbuf[15:0] <= h_rdata; job <= J_NONE; end
                        endcase
                    end
                    default: job <= J_NONE;
                endcase
            end
        end
    end

    task start(input [3:0] j, input [3:0] c, input [1:0] t, input [9:0] a, input [15:0] d);
        begin
            job <= j; jstep <= 3'd0;
            h_req <= 1'b1; h_cmd <= c; h_thread <= t; h_addr <= a; h_wdata <= d;
        end
    endtask

`ifdef FORMAL
    // ---------------- F6 (formal/spi.sby, harness formal/fv_spi.sv) ----------------
    reg       p_sck = 1'b0, p_cs = 1'b1, p_mosi = 1'b0, f_qreq = 1'b0, f_qack = 1'b0;
    reg [2:0] f_gap = 3'd0, f_up = 3'd0;     // f_up: cycles since reset (saturates)
    wire      f_chg = (sck_in != p_sck) || (cs_n_in != p_cs) || (mosi_in != p_mosi);
    always @(posedge clk) begin
        p_sck <= sck_in; p_cs <= cs_n_in; p_mosi <= mosi_in;
        f_gap <= f_chg ? 3'd0 : (f_gap == 3'd7 ? f_gap : f_gap + 3'd1);
        f_qreq <= h_req; f_qack <= h_ack;
        f_up <= rst ? 3'd0 : (f_up == 3'd7 ? f_up : f_up + 3'd1);
    end
    // reference decoder on the raw pins
    reg  [2:0]  r_bit = 3'd0;
    reg  [7:0]  r_sr = 8'd0;
    reg  [4:0]  r_idx = 5'd0;
    reg  [7:0]  r_cmd = 8'd0, r_a1, r_dhi;
    reg  [9:0]  r_addr;
    reg         e_v = 1'b0;
    reg  [3:0]  e_cmd;
    reg  [1:0]  e_thr;
    reg  [9:0]  e_addr;
    reg  [15:0] e_data;
    reg  [3:0]  e_age;
    wire        rise = sck_in && !p_sck && !cs_n_in;
    wire [7:0]  b    = {r_sr[6:0], mosi_in};
    wire        byte_done = rise && r_bit == 3'd7;
    wire [7:0]  c    = (r_idx == 5'd0) ? b : r_cmd;

    // the loader's new bus requests (a request or the next one in a sequence after an ack)
    wire n_op   = h_req && (!f_qreq || f_qack);
    wire n_wr   = n_op && (h_cmd == D_IMEM_WR || h_cmd == D_DMEM_WR || h_cmd == D_CSR_WR || h_cmd == D_REG_WR);
    wire n_chk  = n_wr && !(r_cmd == HC_SCHED_LOAD && h_cmd == D_CSR_WR);

    reg        x_v;                          // write predicted by this byte
    reg [3:0]  x_cmd;
    reg [1:0]  x_thr;
    reg [9:0]  x_addr;
    reg [15:0] x_data;
    always @(*) begin
        x_v = 1'b0; x_cmd = 4'd0; x_thr = 2'd0; x_addr = 10'd0; x_data = {r_dhi, b};
        if (byte_done) case (c)
            HC_WR_IMEM, HC_WR_DMEM: if (r_idx >= 5'd4 && !r_idx[0]) begin
                x_v = 1'b1; x_cmd = (c == HC_WR_IMEM) ? D_IMEM_WR : D_DMEM_WR; x_addr = r_addr;
            end
            HC_WR_CSR, HC_WR_THREAD: if (r_idx == 5'd4) begin
                x_v = 1'b1; x_cmd = (c == HC_WR_CSR) ? D_CSR_WR : D_REG_WR;
                x_thr = r_a1[1:0]; x_addr = {2'd0, r_addr[7:0]};
            end
            HC_SET_PC: if (r_idx == 5'd3) begin
                x_v = 1'b1; x_cmd = D_REG_WR; x_thr = r_a1[1:0]; x_addr = 10'd8;
            end
            default: ;
        endcase
    end

    always @(posedge clk) begin
        if (rst || cs_n_in) begin
            r_bit <= 3'd0; r_idx <= 5'd0;
        end else if (rise) begin
            r_sr  <= b;
            r_bit <= r_bit + 3'd1;
            if (byte_done) begin
                r_idx <= (r_idx == 5'd31) ? 5'd30 : r_idx + 5'd1;
                if (r_idx == 5'd0) r_cmd <= b;
                if (r_idx == 5'd1) begin r_a1 <= b; r_addr[9:8] <= b[1:0]; end
                if (r_idx == 5'd2) r_addr[7:0] <= b;
                if (c == HC_WR_IMEM || c == HC_WR_DMEM) begin
                    if (r_idx >= 5'd3 && r_idx[0]) r_dhi <= b;
                    if (r_idx >= 5'd4 && !r_idx[0]) r_addr <= r_addr + 10'd1;
                end else if (r_idx == 5'd3 || (c == HC_SET_PC && r_idx == 5'd2)) r_dhi <= b;
            end
        end
        if (rst) e_v <= 1'b0;
        else begin
            if (n_chk) e_v <= 1'b0;
            e_age <= e_age + 4'd1;
            if (x_v) begin
                e_v <= 1'b1; e_age <= 4'd0;
                e_cmd <= x_cmd; e_thr <= x_thr; e_addr <= x_addr; e_data <= x_data;
            end
        end
    end

    always @(*) if (!rst) begin
        if (n_chk) begin
            assert(e_v);
            assert(h_cmd == e_cmd && h_addr == e_addr && h_wdata == e_data);
            if (h_cmd == D_CSR_WR || h_cmd == D_REG_WR) assert(h_thread == e_thr);
        end
        if (e_v) assert(e_age < 4'd10);       // requested within 10 cycles of the last edge
        if (x_v) assert(!e_v);                 // (bytes are far apart: the previous one is out)
    end

    // induction helpers: once the pins have been quiet for 3 cycles the loader has caught up
    // with the reference (synchronisers settled, bit and byte state equal)
    always @(*) if (!rst && f_gap >= 3'd3 && !f_chg && f_up >= 3'd4) begin
        assert(sck_s == {3{sck_in}} && cs_s == {3{cs_n_in}} && mosi_s == {2{mosi_in}});
        assert(bitc == r_bit && idx == r_idx && rx_sr == r_sr && cmd == r_cmd && !rx_stb);
        if (r_idx >= 5'd2) assert(arg1 == r_a1);
        if (r_cmd == HC_WR_IMEM || r_cmd == HC_WR_DMEM) begin
            if (r_idx >= 5'd3) assert(maddr == r_addr);
            if (r_idx >= 5'd4 && !r_idx[0]) assert(dhi == r_dhi);
        end else if (r_idx >= 5'd3) assert(arg2 == r_addr[7:0]);
    end
    // a predicted write is requested in the 4th cycle after the edge, so it is gone by the 5th
    always @(*) if (!rst && f_gap >= 3'd5) assert(!e_v);
`endif
endmodule
