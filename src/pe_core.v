// pe_core: v3 barrel core. IF -> RD -> EX -> MEM/WB, 4 hardware threads,
// programmable slot table (pe_sched), RD-stage next PC and block decisions,
// WB->RD bypass, event flags, mailboxes, TIME, CSRs and the host/debug bus.
// implements R-CORE-02, R-CORE-09, R-SCHED-01..03, SC-3, SC-6, SC-9, SC-10, SC-11, SC-15, SC-17
//
// Same-thread spacing is at least 2 (enforced by pe_sched and the table rules), so:
//  * the next PC of every instruction is decided in RD and drives the IMEM address
//    directly when the same thread issues in the next cycle (v3 3.2);
//  * the only register hazard is WB -> RD in the same cycle, handled by the bypass (v3 3.3);
//  * every block decision is made in RD; shared-resource commits (WEV clear, SEND write)
//    also happen in RD, thread-owned actions in EX (v3 3.4).
// Nothing in EX or later changes a PC or squashes an instruction (design rule 12).
//
// Match-unit instructions are decoded but are no-ops until the block lands (P2 slot).
// Ports since R3/R4, CRC units and LCU since R6, logic analyzer since R7.
`default_nettype none

module pe_core #(
    parameter HAS_SCHED  = 1,
    parameter HAS_BORROW = 1,
    parameter HAS_MATCH  = 1,           // 0: MATCH misses (rd = 0, Z = 1), match CSRs read 0 (SC-17)
    parameter HOST_TIMEOUT = 256        // SC-9
) (
    input  wire        clk,
    input  wire        rst,             // active-high, async assert / sync release (rst_sync)

    // IMEM (512 x 32, one-cycle synchronous read)
    output wire        imem_men,
    output wire        imem_wen,
    output wire [8:0]  imem_addr,
    output wire [31:0] imem_din,
    output wire [31:0] imem_bm,
    input  wire [31:0] imem_dout,

    // DMEM (512 x 32)
    output wire        dmem_men,
    output wire        dmem_wen,
    output wire [8:0]  dmem_addr,
    output wire [31:0] dmem_din,
    output wire [31:0] dmem_bm,
    input  wire [31:0] dmem_dout,

    // Host / debug bus (from host_spi). Hold h_req until h_ack (one-cycle pulse).
    input  wire        h_req,
    input  wire [3:0]  h_cmd,
    input  wire [1:0]  h_thread,
    input  wire [9:0]  h_addr,
    input  wire [15:0] h_wdata,
    output reg         h_ack,
    output reg         h_err,
    output reg  [15:0] h_rdata,

    output wire [3:0]  running_o,
    output wire        attn,

    // pins (docs/ports.md): synchronised input space I0-I15, outputs O0-O13
    input  wire [15:0] pins_in,
    output reg  [13:0] pins_out,
    output reg  [13:0] pins_oe

`ifdef PEFI
    ,
    // Retirement trace (simulation only): one record per instruction leaving RD.
    output reg         t_valid,
    output reg  [1:0]  t_thread,
    output reg  [9:0]  t_pc,
    output reg  [15:0] t_insn,
    output reg         t_blocked,
    output reg  [2:0]  t_slot,
    output reg         t_borrowed,
    output reg  [31:0] t_cycle       // TIME of the issue (IF) cycle
`endif
);
`include "pe_isa.vh"
`include "pe_bootrom.vh"

    // host bus commands
    localparam [3:0] D_IMEM_WR = 4'd1, D_IMEM_RD = 4'd2, D_DMEM_WR = 4'd3, D_DMEM_RD = 4'd4,
                     D_CSR_WR  = 4'd5, D_CSR_RD  = 4'd6, D_RUN     = 4'd7, D_HALT    = 4'd8,
                     D_STEP    = 4'd9, D_REG_RD  = 4'd10, D_REG_WR = 4'd11, D_STATUS = 4'd12,
                     D_MBOX_WR = 4'd13, D_MBOX_RD = 4'd14;

    integer i;

    // ------------------------------------------------------------------
    // Global state
    // ------------------------------------------------------------------
    reg [31:0] time_r;
    always @(posedge clk or posedge rst)
        if (rst) time_r <= 32'd0;
        else     time_r <= time_r + 32'd1;

    reg  [3:0]  running, step_pend, blocked, illegal, run_refused;
    reg  [2:0]  blk_reason [0:3];
    reg  [9:0]  pc [0:3];
    reg  [3:0]  fz, fc;                        // flags per thread
    reg  [7:0]  evf;                           // event flags
    reg  [15:0] mbox [0:3];
    reg  [3:0]  mfull;

    // scheduler CSRs
    reg  [47:0] tab;
    reg  [2:0]  len_m1;
    reg         borrow_en;
    reg         sched_err_run;                 // sticky: write while running (SC-11)
    reg         sched_restart;
    reg  [27:0] pinown;                        // 2 bits per output pin O0-O13 (docs/ports.md)
    reg  [7:0]  oden;                          // open drain on O0-O7 (R4)
    reg  [15:0] filt;                          // majority-3 input filter on I0-I15 (R4)
    reg  [15:0] pf1, pf2;                      // pins_in of the last two cycles
    reg  [7:0]  hown;                          // helper owners: CRC A, CRC B, LCU, match unit (SC-2)
    reg  [3:0]  ownerr;                        // TSTAT[1]: helper access by a non-owner
    reg         romsel;                        // R5: PC 0-31 fetch from the boot ROM (docs/bootrom.md)
    reg  [4:0]  attn_en;                       // ATTN pin sources (docs/bootrom.md, docs/debug.md)
    // debug unit (docs/debug.md): one PC breakpoint per thread
    reg  [3:0]  bp_en, bp_skip, bphit;
    reg  [9:0]  bp_pc [0:3];
    reg         rd_bp;                         // the instruction that would be in RD hit its breakpoint
    wire [15:0] pins_f = (filt & ((pins_in & pf1) | (pins_in & pf2) | (pf1 & pf2))) | (~filt & pins_in);

    assign running_o = running;
    wire   la_done;
    wire [3:0]  p_late;
    assign attn = |(attn_en & {|p_late, |bphit, |(illegal | ownerr), la_done, evf[7]});   // docs/bootrom.md "ATTN"

    // ------------------------------------------------------------------
    // Table validity (v3 2.2), computed from the committed table
    // ------------------------------------------------------------------
    reg  [1:0] tv_err;
    reg  [2:0] tv_idx;
    reg  [3:0] owns, is_alt;
    reg  [5:0] ta, tb;
    reg  [2:0] j;
    integer    iv;
    always @(*) begin
        tv_err = SERR_OK;
        tv_idx = 3'd0;
        ta = 6'd0; tb = 6'd0; j = 3'd0;
        owns   = 4'd0;
        is_alt = 4'd0;
        if (len_m1 == 3'd0) begin
            tv_err = SERR_LEN;
        end else begin
            for (iv = 7; iv >= 0; iv = iv - 1) begin
                if (iv[2:0] <= len_m1) begin
                    ta = tab[6*iv +: 6];
                    j  = (iv[2:0] == len_m1) ? 3'd0 : iv[2:0] + 3'd1;
                    tb = tab[6*j +: 6];
                    if (ta[5]) owns[ta[4:3]] = 1'b1;
                    if (ta[5] && ta[2] && borrow_en) is_alt[ta[1:0]] = 1'b1;
                    if (ta[5] && tb[5] && ta[4:3] == tb[4:3]) begin
                        tv_err = SERR_ADJACENT;
                        tv_idx = iv[2:0];
                    end
                end
            end
        end
    end
    wire table_ok = (tv_err == SERR_OK);

    // ------------------------------------------------------------------
    // Pipeline registers
    // ------------------------------------------------------------------
    // IF
    reg        if_valid, if_hit, if_borrowed, if_step;
    reg [1:0]  if_thread;
    reg [2:0]  if_slot;
    reg [9:0]  if_pc;
    // RD
    reg        rd_valid, rd_borrowed;
    reg [1:0]  rd_thread;
    reg [2:0]  rd_slot, rd_ra, rd_rb;
    reg [9:0]  rd_pc;
    reg [15:0] rd_insn;
    reg [31:0] rd_cycle;
    // EX
    reg        ex_valid;
    reg [1:0]  ex_thread;
    reg [9:0]  ex_pc;
    reg [15:0] ex_insn;
    reg [15:0] ex_a, ex_b, ex_mb;
    reg        mfull_at_rd_ex;           // RECV/SEND: mailbox state seen in RD
    reg        ex_pok;                   // PUSH/PULL: FIFO ready in RD (NB failure otherwise)
    reg        ex_ptimed;                // PCTL START: timed as decided in RD (blocking was decided on it)
    // WB
    reg        wb_we, wb_load, wb_half;
    reg [1:0]  wb_thread;
    reg [2:0]  wb_rd;
    reg [15:0] wb_res;

    // ------------------------------------------------------------------
    // Scheduler
    // ------------------------------------------------------------------
    wire [3:0] op_rd = rd_insn[15:12];
    wire rd_is_halt = rd_valid && op_rd == OP_SYS && rd_insn[11:8] == SYS_HALT;
    reg  [3:0] halting;
    always @(*) begin
        halting = 4'd0;
        if (rd_is_halt || rd_bp) halting[rd_thread] = 1'b1;
    end
    wire [3:0] elig_own = (running & ~halting) | step_pend;
    wire [3:0] elig_alt = running & ~halting;

    wire       n_valid, n_borrowed;
    wire [1:0] n_thread;
    wire [2:0] n_slot, cur_idx;
    pe_sched #(.HAS_SCHED(HAS_SCHED), .HAS_BORROW(HAS_BORROW)) u_sched (
        .clk(clk), .rst(rst), .tab_in(tab), .len_m1_in(len_m1), .borrow_en_in(borrow_en),
        .restart(sched_restart), .elig_own(elig_own), .elig_alt(elig_alt),
        .if_valid(if_valid), .if_thread(if_thread),
        .n_valid(n_valid), .n_thread(n_thread), .n_slot(n_slot), .n_borrowed(n_borrowed),
        .cur_idx(cur_idx));
    wire n_step = n_valid && !n_borrowed && !running[n_thread] && step_pend[n_thread];

    // ------------------------------------------------------------------
    // Register file 4 x 8 x 16 with WB -> RD bypass
    // ------------------------------------------------------------------
    reg  [15:0] rf [0:31];
    wire [15:0] wb_data = wb_load ? (wb_half ? dmem_dout[31:16] : dmem_dout[15:0]) : wb_res;

    // host register read uses port B in a cycle with no instruction in RD
    wire        h_regrd = h_req && h_cmd == D_REG_RD && h_addr[3] == 1'b0 && !rd_valid;
    wire [1:0]  pb_thread = rd_valid ? rd_thread : h_thread;
    wire [2:0]  pb_reg    = rd_valid ? rd_rb     : h_addr[2:0];
    wire [15:0] ra_raw = rf[{rd_thread, rd_ra}];
    wire [15:0] rb_raw = rf[{pb_thread, pb_reg}];
    wire byp_a = wb_we && wb_thread == rd_thread && wb_rd == rd_ra;
    wire byp_b = wb_we && wb_thread == pb_thread && wb_rd == pb_reg;
    wire [15:0] va = byp_a ? wb_data : ra_raw;
    wire [15:0] vb = byp_b ? wb_data : rb_raw;

    // ------------------------------------------------------------------
    // RD stage: decode, next PC, block decisions, shared commits
    // ------------------------------------------------------------------
    wire [3:0] sub_rd = rd_insn[11:8];
    wire       nb_rd  = rd_insn[7];
    wire [2:0] f_rd   = rd_insn[2:0];          // event flag index
    wire [1:0] st_rd  = rd_insn[5:4];          // SEND target thread
    wire [9:0] seq_pc = rd_pc + 10'd1;
    wire       z_rd   = fz[rd_thread];
    wire       c_rd   = fc[rd_thread];
    wire [15:0] tdiff = time_r[15:0] - va;     // WAITT: release when TIME - T >= 0 (signed)

    // ------------------------------------------------------------------
    // Ports (one per thread, docs/ports.md): status for the RD stage
    // ------------------------------------------------------------------
    wire [3:0]  p_txfull, p_rxempty, p_busy, p_pend, p_pstart, p_start_t;
    // match unit (docs/match.md)
    wire [3:0]  mt_rxv, mt_pst;
    wire [63:0] mt_rxd;
    wire        mt_hit, mt_la;
    wire [1:0]  mt_idx;
    wire [7:0]  mt_flag, mt_tag;
    wire [15:0] mt_rd;
    wire [15:0] p_pull [0:3];
    wire [15:0] p_inwin [0:3];
    wire [15:0] p_pts [0:3];
    wire [15:0] p_csr [0:3];
    wire [15:0] p_oval [0:3];
    wire [15:0] p_ooe [0:3];
    wire [3:0]  p_warmed, p_wseen, p_pat;
    wire [4:0]  p_wkey [0:3];
    wire [15:0] p_pt [0:3];
    wire [3:0]  sn_tx_v, sn_tx_b, sn_rx_v, sn_rx_b;
    wire [3:0]  q_shift1, q_idle, q_tick, q_tx, q_rx, q_ld, q_ldb, q_txev, q_txb, q_txend, q_w0prev;
    wire [1:0]  q_samp [0:3];
    wire [1:0]  q_win [0:3];
    wire [1:0]  l_port;
    wire [15:0] l_rd;
    wire        l_on, l_stall, l_rxsel, l_rxtick, l_rxbit, l_eop, l_serr, l_diff, l_o0, l_o1;
    // WAIT in RD (docs/ports.md "WAIT")
    wire        wait_rd   = rd_valid && op_rd == OP_WAIT;
    wire        wt_edge   = rd_insn[11];                           // RISE / FALL
    wire        wt_lvl    = pins_f[rd_insn[3:0]];
    wire        wt_match  = p_warmed[rd_thread] && p_wkey[rd_thread] == {rd_insn[3:0], rd_insn[10]};
    wire        wt_cond   = rd_insn[7] ? p_pat[rd_thread] :
                            wt_edge    ? (wt_match && p_wseen[rd_thread]) : (wt_lvl == rd_insn[10]);
    wire [15:0] wt_dt     = time_r[15:0] - p_pt[rd_thread];
    wire        wt_tohit  = rd_insn[9] && !wt_dt[15];
    wire        wt_pass   = wt_cond || wt_tohit;
    wire        wt_arm    = wait_rd && !rd_insn[7] && wt_edge && !wt_match && !wt_pass;
    wire        wt_clr    = wait_rd && wt_pass;
    wire        wt_to     = wait_rd && !wt_cond && wt_tohit;
    wire        wt_tsnow  = wait_rd && wt_cond && rd_insn[8] && (rd_insn[7] || !wt_edge);
    wire        pctl_start_rd = op_rd == OP_PCTL && rd_insn[11:10] == 2'b00 && rd_insn[9:8] != 2'b11;
    wire        pctl_timed_rd = pctl_start_rd && rd_insn[5] && p_start_t[rd_thread];
    wire        pins_timed_rd = op_rd == OP_PINS && rd_insn[9] && rd_insn[11:10] != PINS_INP;

    // CRC units (docs/crc.md): the owner blocks while the unit is still busy in its EX cycle
    wire [1:0]  crc_busy;
    wire        crc_acc_rd  = op_rd == OP_CRC || (op_rd == OP_PCTL && rd_insn[11:8] == PCTL_CRCCLR) ||
                              (op_rd == OP_CSR && rd_insn[7:4] == 4'h4);
    wire        crc_u_rd    = (op_rd == OP_CRC) ? rd_insn[11] : (op_rd == OP_PCTL) ? rd_insn[0] : rd_insn[3];
    wire        crc_own_rd  = (crc_u_rd ? hown[3:2] : hown[1:0]) == rd_thread;
    wire        crc_blk_rd  = crc_acc_rd && crc_own_rd && crc_busy[crc_u_rd];

    reg        blk;        // instruction blocks: retried at the thread's next issue
    reg [2:0]  blk_why;
    reg [9:0]  rd_npc;
    reg        wev_clr, send_go, ill_rd, port_ok;
    always @(*) begin
        blk = 1'b0; blk_why = BLK_NONE; wev_clr = 1'b0; send_go = 1'b0; ill_rd = 1'b0; port_ok = 1'b1;
        rd_npc = seq_pc;
        case (op_rd)
            OP_SYS: case (sub_rd)
                SYS_WEV:   if (!evf[f_rd]) begin blk = 1'b1; blk_why = BLK_WEV; end
                           else wev_clr = 1'b1;
                SYS_JR:    rd_npc = va[9:0];
                SYS_WAITT: if (tdiff[15]) begin blk = 1'b1; blk_why = BLK_WAITT; end
                SYS_SEND:  if (mfull[st_rd]) begin
                               if (!nb_rd) begin blk = 1'b1; blk_why = BLK_SEND; end
                           end else send_go = 1'b1;
                SYS_RECV:  if (!mfull[rd_thread] && !nb_rd) begin blk = 1'b1; blk_why = BLK_RECV; end
                SYS_PUSH:  if (p_txfull[rd_thread]) begin
                               port_ok = 1'b0;
                               if (!nb_rd) begin blk = 1'b1; blk_why = BLK_PORT; end
                           end
                SYS_PULL:  if (p_rxempty[rd_thread]) begin
                               port_ok = 1'b0;
                               if (!nb_rd) begin blk = 1'b1; blk_why = BLK_PORT; end
                           end
                default: ;
            endcase
            OP_PINS: if (pins_timed_rd && p_pend[rd_thread]) begin blk = 1'b1; blk_why = BLK_PORT; end
            OP_WAIT: begin
                if (!wt_pass) begin blk = 1'b1; blk_why = BLK_PORT; end
                port_ok = !(wt_tohit && !wt_cond);             // C for TO
            end
            OP_PCTL: begin
                if (rd_insn[11:8] >= 4'd10) ill_rd = 1'b1;
                if (crc_blk_rd) begin blk = 1'b1; blk_why = BLK_CRCBUSY; end
                if (pctl_start_rd && (p_busy[rd_thread] || p_pstart[rd_thread] ||
                                      (pctl_timed_rd && p_pend[rd_thread]))) begin
                    blk = 1'b1; blk_why = BLK_PORT;
                end
            end
            OP_MOVG: if (rd_insn[2]) ill_rd = 1'b1;
            OP_CRC, OP_CSR: if (crc_blk_rd) begin blk = 1'b1; blk_why = BLK_CRCBUSY; end
            OP_BCC: begin
                case (rd_insn[11:10])
                    BCC_Z:  if (z_rd)  rd_npc = rd_insn[9:0];
                    BCC_NZ: if (!z_rd) rd_npc = rd_insn[9:0];
                    BCC_C:  if (c_rd)  rd_npc = rd_insn[9:0];
                    default: if (!c_rd) rd_npc = rd_insn[9:0];
                endcase
            end
            OP_JMP:  if (rd_insn[11]) ill_rd = 1'b1; else rd_npc = rd_insn[9:0];
            OP_DJNZ: if (va != 16'd1) rd_npc = rd_pc + {rd_insn[8], rd_insn[8:0]};
            default: ;
        endcase
        if (blk) rd_npc = rd_pc;
        if (!rd_valid) begin blk = 1'b0; wev_clr = 1'b0; send_go = 1'b0; ill_rd = 1'b0; end
    end

    // ------------------------------------------------------------------
    // Fetch: per-thread 32-bit buffer + tag, address mux, IMEM arbitration
    // ------------------------------------------------------------------
    reg [31:0] fbuf [0:3];
    reg [8:0]  ftag [0:3];
    reg [3:0]  fvalid;

    wire [9:0] fa = (rd_valid && rd_thread == n_thread) ? rd_npc : pc[n_thread];
    // debug unit: the fetched instruction is at its thread's breakpoint (RUN/STEP step over it once)
    wire       if_bp = if_valid && bp_en[if_thread] && !bp_skip[if_thread] && if_pc == bp_pc[if_thread];
    wire       rom_n = romsel && fa[9:5] == 5'd0;          // boot ROM: no IMEM access
    wire       fhit = fvalid[n_thread] && ftag[n_thread] == fa[9:1] && !rom_n;
    wire       f_req = n_valid && !fhit && !rom_n;
    reg        if_rom;

    wire [31:0] if_word = if_rom ? rom_word(if_pc[4:1]) : if_hit ? fbuf[if_thread] : imem_dout;
    wire [15:0] if_insn = if_pc[0] ? if_word[31:16] : if_word[15:0];

    // predecode register addresses in IF (keeps decode off the RD critical path)
    reg [2:0] pd_ra, pd_rb;
    always @(*) begin
        pd_ra = if_insn[8:6];
        pd_rb = if_insn[5:3];
        case (if_insn[15:12])
            OP_SYS:  pd_ra = if_insn[2:0];
            OP_ALUI, OP_LDI, OP_DJNZ: pd_ra = if_insn[11:9];
            OP_MOVG: pd_rb = if_insn[11:9];                // CMP rd, rs
            OP_ST:   pd_rb = if_insn[11:9];                // store data
            OP_CSR:  pd_ra = if_insn[10:8];
            OP_PINS: pd_ra = if_insn[2:0];                 // OUTP rs
            OP_CRC:  pd_ra = if_insn[10:8];
            default: ;
        endcase
    end

    // ------------------------------------------------------------------
    // EX stage
    // ------------------------------------------------------------------
    wire [3:0]  op_ex  = ex_insn[15:12];
    wire [3:0]  sub_ex = ex_insn[11:8];
    wire [2:0]  rd_ex  = ex_insn[11:9];
    wire [5:0]  imm6   = ex_insn[5:0];
    wire [15:0] sext6  = {{10{imm6[5]}}, imm6};
    wire [9:0]  ea     = ex_a[9:0] + {4'd0, imm6};    // DMEM halfword address
    wire        ex_ld  = ex_valid && op_ex == OP_LD;
    wire        ex_st  = ex_valid && op_ex == OP_ST;

    // shifter shared by ALU (amount rt[3:0]) and ALUI (amount imm6, >= 16 saturates)
    // operands decoded straight from the EX instruction (no feedback through the EX block)
    wire        ex_is_alui = (op_ex == OP_ALUI);
    wire [15:0] sh_in  = ex_a;
    wire [4:0]  sh_amt = ex_is_alui ? ((imm6 > 6'd16) ? 5'd16 : imm6[4:0]) : {1'b0, ex_b[3:0]};
    wire [2:0]  sh_fn  = ex_is_alui ? ex_insn[8:6] : ex_insn[2:0];
    wire [1:0]  sh_kind = ex_is_alui ? ((sh_fn == ALUI_SLLI) ? 2'd0 : (sh_fn == ALUI_SRLI) ? 2'd1 : 2'd2)
                                     : ((sh_fn == ALU_SLL)   ? 2'd0 : (sh_fn == ALU_SRL)   ? 2'd1 : 2'd2);
    reg  [15:0] sh_out;
    reg         sh_c;
    reg  [31:0] sh_tmp;
    always @(*) begin
        // Left: C = last bit shifted out = in[16-amt]. Right: C = in[amt-1]. amt 0: C = 0.
        sh_out = sh_in; sh_c = 1'b0; sh_tmp = 32'd0;
        if (sh_amt != 5'd0) begin
            case (sh_kind)
                2'd0: begin
                    sh_tmp = {16'd0, sh_in} << sh_amt;
                    sh_out = sh_tmp[15:0];
                    sh_c   = sh_tmp[16];
                end
                2'd1: begin
                    sh_tmp = {sh_in, 16'd0} >> sh_amt;
                    sh_out = sh_tmp[31:16];
                    sh_c   = sh_tmp[15];
                end
                default: begin
                    sh_tmp = $signed({sh_in, 16'd0}) >>> sh_amt;
                    sh_out = sh_tmp[31:16];
                    sh_c   = sh_tmp[15];
                end
            endcase
        end
    end

    reg  [16:0] sum;
    reg  [15:0] res;
    reg         we, wz, wc, nz, nc;     // write rd, write Z, write C, new Z, new C
    reg         sev, cev, recv_go;
    reg  [15:0] csr_rd;
    reg  [15:0] tshare;
    always @(*) begin
        we = 1'b0; wz = 1'b0; wc = 1'b0; nz = 1'b0; nc = 1'b0;
        res = 16'd0; sum = 17'd0; sev = 1'b0; cev = 1'b0; recv_go = 1'b0;
        case (op_ex)
            OP_SYS: case (sub_ex)
                SYS_SEV:  sev = 1'b1;
                SYS_CEV:  cev = 1'b1;
                SYS_GETT: begin we = 1'b1; res = time_r[15:0]; end
                SYS_SEND: if (ex_insn[7]) begin wc = 1'b1; nc = mfull_at_rd_ex; end
                SYS_RECV: begin
                    if (!mfull_at_rd_ex) begin wc = ex_insn[7]; nc = 1'b1; end
                    else begin we = 1'b1; res = ex_mb; recv_go = 1'b1; wc = ex_insn[7]; nc = 1'b0; end
                end
                SYS_MATCH: begin we = 1'b1; res = {mt_hit, 13'd0, mt_idx}; wz = 1'b1; nz = !mt_hit; end  // docs/match.md
                SYS_GETTS: begin we = 1'b1; res = p_pts[ex_thread]; end
                SYS_PUSH:  if (ex_insn[7]) begin wc = 1'b1; nc = !ex_pok; end
                SYS_PULL:  begin
                    if (ex_pok) begin we = 1'b1; res = p_pull[ex_thread]; end
                    if (ex_insn[7]) begin wc = 1'b1; nc = !ex_pok; end
                end
                default: ;
            endcase
            OP_PINS: if (ex_insn[11:10] == PINS_INP) begin we = 1'b1; res = p_inwin[ex_thread]; end
            OP_WAIT: if (ex_insn[9]) begin wc = 1'b1; nc = !ex_pok; end
            OP_ALU: begin
                we = 1'b1; wz = 1'b1; wc = 1'b1;
                case (ex_insn[2:0])
                    ALU_ADD: begin sum = {1'b0, ex_a} + {1'b0, ex_b}; res = sum[15:0]; nc = sum[16]; end
                    ALU_SUB: begin sum = {1'b0, ex_a} - {1'b0, ex_b}; res = sum[15:0]; nc = sum[16]; end
                    ALU_AND: res = ex_a & ex_b;
                    ALU_OR:  res = ex_a | ex_b;
                    ALU_XOR: res = ex_a ^ ex_b;
                    default: begin res = sh_out; nc = sh_c; end       // SLL, SRL, SRA
                endcase
                nz = (res == 16'd0);
            end
            OP_ADDI: begin we = 1'b1; res = ex_a + sext6; end
            OP_LDI:  begin we = 1'b1; res = ex_insn[8] ? {ex_insn[7:0], ex_a[7:0]} : {8'd0, ex_insn[7:0]}; end
            OP_ALUI: begin
                case (ex_insn[8:6])
                    ALUI_CMPI: begin
                        sum = {1'b0, ex_a} - {11'd0, imm6};
                        wz = 1'b1; wc = 1'b1; nz = (sum[15:0] == 16'd0); nc = sum[16];
                    end
                    ALUI_ANDI: begin we = 1'b1; wz = 1'b1; wc = 1'b1; res = ex_a & {10'd0, imm6}; nz = (res == 16'd0); end
                    ALUI_SLLI: begin we = 1'b1; wz = 1'b1; wc = 1'b1; res = sh_out; nc = sh_c; nz = (res == 16'd0); end
                    ALUI_SRLI: begin we = 1'b1; wz = 1'b1; wc = 1'b1; res = sh_out; nc = sh_c; nz = (res == 16'd0); end
                    ALUI_SRAI: begin we = 1'b1; wz = 1'b1; wc = 1'b1; res = sh_out; nc = sh_c; nz = (res == 16'd0); end
                    ALUI_BSET: begin we = 1'b1; res = ex_a |  (16'd1 << imm6[3:0]); end
                    ALUI_BCLR: begin we = 1'b1; res = ex_a & ~(16'd1 << imm6[3:0]); end
                    default:   begin wz = 1'b1; nz = !ex_a[imm6[3:0]]; end   // BTST
                endcase
            end
            OP_MOVG: case (ex_insn[2:0])
                MOVG_MOV: begin we = 1'b1; res = ex_a; end
                MOVG_NOT: begin we = 1'b1; res = ~ex_a; wz = 1'b1; wc = 1'b1; nz = (res == 16'd0); end
                MOVG_CMP: begin
                    sum = {1'b0, ex_b} - {1'b0, ex_a};     // CMP rd, rs: flags of rd - rs
                    wz = 1'b1; wc = 1'b1; nz = (sum[15:0] == 16'd0); nc = sum[16];
                end
                MOVG_PAR: begin wc = 1'b1; nc = ^ex_a; end
                default: ;
            endcase
            OP_JMP:  if (ex_insn[11:10] == 2'b01) begin we = 1'b1; res = {6'd0, ex_pc + 10'd1}; end  // CALL
            OP_DJNZ: begin we = 1'b1; res = ex_a - 16'd1; end
            OP_CSR:  if (!ex_insn[11]) begin we = 1'b1; res = csr_rd; end
            default: ;
        endcase
        if (!ex_valid) begin we = 1'b0; wz = 1'b0; wc = 1'b0; sev = 1'b0; cev = 1'b0; recv_go = 1'b0; end
    end
    wire [2:0] wdst = (op_ex == OP_JMP) ? 3'd7 :
                      (op_ex == OP_SYS || op_ex == OP_PINS) ? ex_insn[2:0] :
                      (op_ex == OP_CSR) ? ex_insn[10:8] : rd_ex;


    // ------------------------------------------------------------------
    // CSR read (EX). Thread writes: TSTAT W1C only. Scheduler CSRs are host-only (v3 2.3).
    // ------------------------------------------------------------------
    // TSHARE for the EX thread (or the host's thread): owned entries, LEN, min and max gap
    wire       csr_ex = ex_valid && op_ex == OP_CSR;
    wire        crc_acc_ex = ex_valid && (op_ex == OP_CRC || (op_ex == OP_PCTL && ex_insn[11:8] == PCTL_CRCCLR) ||
                                          (op_ex == OP_CSR && ex_insn[7:4] == 4'h4));
    wire        crc_u_ex   = (op_ex == OP_CRC) ? ex_insn[11] : (op_ex == OP_PCTL) ? ex_insn[0] : ex_insn[3];
    wire        crc_own_ex = (crc_u_ex ? hown[3:2] : hown[1:0]) == ex_thread;
    wire        crc_ok_ex  = crc_acc_ex && crc_own_ex;
    wire [15:0] crc_rdv [0:1];
    wire        lcu_acc_ex = ex_valid && op_ex == OP_CSR && ex_insn[7:2] == 6'b010100;   // 0x50-0x53
    wire        lcu_own_ex = hown[5:4] == ex_thread;
    wire        mt_acc_ex  = csr_ex && ex_insn[7:5] == 3'b100;                              // 0x80-0x9F
    wire        mt_own_ex  = hown[7:6] == ex_thread;
    wire [7:0] csr_a  = csr_ex ? ex_insn[7:0] : h_addr[7:0];
    wire [1:0] csr_t  = csr_ex ? ex_thread : h_thread;
    wire [1:0] ts_thread = csr_t;
    reg [3:0] ts_cnt, ts_min, ts_max, ts_gap;
    reg [3:0] k, p;
    reg       found;
    integer   it;
    reg [5:0] te, tn;
    always @(*) begin
        ts_cnt = 4'd0; ts_min = 4'd15; ts_max = 4'd0;
        te = 6'd0; tn = 6'd0; p = 4'd0; k = 4'd0; found = 1'b0; ts_gap = 4'd0;
        for (it = 0; it < 8; it = it + 1) begin
            te = tab[6*it +: 6];
            if (it[2:0] <= len_m1 && te[5] && te[4:3] == ts_thread) begin
                ts_cnt = ts_cnt + 4'd1;
                found = 1'b0; ts_gap = 4'd0;
                for (k = 1; k <= 8; k = k + 1) begin
                    p = it[3:0] + k;
                    if (p > {1'b0, len_m1}) p = p - {1'b0, len_m1} - 4'd1;
                    tn = tab[6*p[2:0] +: 6];
                    if (!found && k <= {1'b0, len_m1} + 4'd1 && tn[5] && tn[4:3] == ts_thread) begin
                        found = 1'b1; ts_gap = k;
                    end
                end
                if (ts_gap < ts_min) ts_min = ts_gap;
                if (ts_gap > ts_max) ts_max = ts_gap;
            end
        end
        if (ts_cnt == 4'd0) ts_min = 4'd0;
        tshare = {ts_max, ts_min, {1'b0, len_m1} + 4'd1, ts_cnt};
    end

    wire [15:0] sched_stat;
    reg  [1:0]  cnt_t [0:3];
    reg  [5:0]  tc;
    integer     m;
    always @(*) begin
        for (m = 0; m < 4; m = m + 1) cnt_t[m] = 2'd0;
        for (m = 0; m < 8; m = m + 1) begin
            tc = tab[6*m +: 6];
            if (m[2:0] <= len_m1 && tc[5] && cnt_t[tc[4:3]] != 2'd3) cnt_t[tc[4:3]] = cnt_t[tc[4:3]] + 2'd1;
        end
    end
    assign sched_stat = {cnt_t[3], cnt_t[2], cnt_t[1], cnt_t[0], cur_idx, tv_idx,
                         sched_err_run ? SERR_RUNNING : tv_err};

    // One CSR read mux shared by EX (priority) and the host. Written as a plain always @(*)
    // rather than a function so every source is in the simulator's sensitivity list.
    always @(*) begin
        case (csr_a)
            CSR_TID:        csr_rd = {14'd0, csr_t};
            CSR_TSTAT:      csr_rd = {14'd0, ownerr[csr_t], illegal[csr_t]};
            CSR_TSHARE:     csr_rd = tshare;
            CSR_TIME_LO:    csr_rd = time_r[15:0];
            CSR_TIME_HI:    csr_rd = time_r[31:16];
            CSR_EVFLAGS:    csr_rd = {8'd0, evf};
            CSR_MBSTAT:     csr_rd = {12'd0, mfull};
            CSR_SCHED_CTRL: csr_rd = {12'd0, borrow_en, len_m1};
            CSR_SCHED_TAB0: csr_rd = {2'd0, tab[11:6],  2'd0, tab[5:0]};
            CSR_SCHED_TAB1: csr_rd = {2'd0, tab[23:18], 2'd0, tab[17:12]};
            CSR_SCHED_TAB2: csr_rd = {2'd0, tab[35:30], 2'd0, tab[29:24]};
            CSR_SCHED_TAB3: csr_rd = {2'd0, tab[47:42], 2'd0, tab[41:36]};
            CSR_SCHED_STAT: csr_rd = sched_stat;
            CSR_PINOWN_LO:  csr_rd = pinown[15:0];
            CSR_PINOWN_HI:  csr_rd = {4'd0, pinown[27:16]};
            CSR_ODEN:       csr_rd = {8'd0, oden};
            CSR_FILT:       csr_rd = filt;
            CSR_HOWN:       csr_rd = {8'd0, hown};
            CSR_ROMSEL:     csr_rd = {15'd0, romsel};
            CSR_ATTN_EN:    csr_rd = {11'd0, attn_en};
            default:        csr_rd = (csr_a[7:4] == 4'h2) ? p_csr[csr_t] :
                                     (csr_a[7:4] == 4'h4 && !(csr_ex && !crc_own_ex)) ? crc_rdv[csr_a[3]] :
                                     (csr_a[7:2] == 6'b010100 && !(csr_ex && hown[5:4] != ex_thread)) ? l_rd :
                                     (csr_a[7:3] == 5'b01100) ? la_rd :
                                     (csr_a[7:5] == 3'b100 && !(csr_ex && !mt_own_ex)) ? mt_rd : 16'd0;
        endcase
    end

    // ------------------------------------------------------------------
    // Host / debug bus
    // ------------------------------------------------------------------
    reg  [8:0]  h_wait;
    reg         h_rdpend_i, h_rdpend_d;        // memory read issued last cycle
    reg         h_rdhalf;
    wire        h_imem   = h_req && (h_cmd == D_IMEM_WR || h_cmd == D_IMEM_RD) && !h_rdpend_i;
    wire        h_dmem   = h_req && (h_cmd == D_DMEM_WR || h_cmd == D_DMEM_RD) && !h_rdpend_d;
    wire        h_imem_go = h_imem && !f_req;              // owner wins (F3)
    wire        la_we;                                    // logic analyzer (R7): owner > LA > host
    wire [8:0]  la_addr;
    wire [31:0] la_din;
    wire [15:0] la_rd;
    wire        mt_re;                                    // match lookup (docs/match.md): owner > LA > lookup > host
    wire [8:0]  mt_addr;
    wire        h_dmem_go = h_dmem && !(ex_ld || ex_st) && !la_we && !mt_re;
    wire        any_run  = |running;
    // host mailbox access waits for a cycle with no SEND/RECV in RD and no RECV in EX
    wire        mb_busy  = (rd_valid && op_rd == OP_SYS && (sub_rd == SYS_SEND || sub_rd == SYS_RECV)) ||
                           (ex_valid && op_ex == OP_SYS && sub_ex == SYS_RECV);

    // ------------------------------------------------------------------
    // Memory ports
    // ------------------------------------------------------------------
    assign imem_men  = f_req || h_imem_go;
    assign imem_wen  = !f_req && h_imem_go && h_cmd == D_IMEM_WR;
    assign imem_addr = f_req ? fa[9:1] : h_addr[9:1];
    assign imem_din  = {h_wdata, h_wdata};
    assign imem_bm   = h_addr[0] ? 32'hFFFF_0000 : 32'h0000_FFFF;

    wire        core_dm  = ex_ld || ex_st;
    assign dmem_men  = core_dm || la_we || mt_re || h_dmem_go;
    assign dmem_wen  = core_dm ? ex_st : la_we ? 1'b1 : mt_re ? 1'b0 : (h_cmd == D_DMEM_WR);
    assign dmem_addr = core_dm ? ea[9:1] : la_we ? la_addr : mt_re ? mt_addr : h_addr[9:1];
    assign dmem_din  = core_dm ? {ex_b, ex_b} : la_we ? la_din : {h_wdata, h_wdata};
    assign dmem_bm   = (!core_dm && la_we) ? 32'hFFFF_FFFF :
                       (core_dm ? ea[0] : h_addr[0]) ? 32'hFFFF_0000 : 32'h0000_FFFF;

    // ------------------------------------------------------------------
    // Sequential logic
    // ------------------------------------------------------------------
    wire rd_go = rd_valid && !blk;      // instruction continues to EX

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            if_valid <= 1'b0; rd_valid <= 1'b0; ex_valid <= 1'b0; wb_we <= 1'b0; wb_load <= 1'b0;
            if_hit <= 1'b0; if_rom <= 1'b0; romsel <= CSR_ROMSEL_RST[0]; attn_en <= 5'd0; bp_en <= 4'd0; bp_skip <= 4'd0; bphit <= 4'd0; rd_bp <= 1'b0; if_borrowed <= 1'b0; if_step <= 1'b0; if_thread <= 2'd0; if_slot <= 3'd0; if_pc <= 10'd0;
            rd_thread <= 2'd0; rd_slot <= 3'd0; rd_ra <= 3'd0; rd_rb <= 3'd0; rd_pc <= 10'd0; rd_insn <= 16'd0;
            rd_borrowed <= 1'b0; rd_cycle <= 32'd0;
            ex_thread <= 2'd0; ex_pc <= 10'd0; ex_insn <= 16'd0; ex_a <= 16'd0; ex_b <= 16'd0; ex_mb <= 16'd0;
            mfull_at_rd_ex <= 1'b0; ex_pok <= 1'b0; ex_ptimed <= 1'b0; pinown <= 28'd0;
            oden <= 8'd0; filt <= 16'd0; pf1 <= 16'd0; pf2 <= 16'd0; hown <= 8'd0; ownerr <= 4'd0;
            wb_thread <= 2'd0; wb_rd <= 3'd0; wb_res <= 16'd0; wb_half <= 1'b0;
            running <= 4'd0; step_pend <= 4'd0; blocked <= 4'd0; illegal <= 4'd0; run_refused <= 4'd0;
            fz <= 4'd0; fc <= 4'd0; mfull <= 4'd0; fvalid <= 4'd0;
            tab <= {CSR_SCHED_TAB3_RST[13:8], CSR_SCHED_TAB3_RST[5:0], CSR_SCHED_TAB2_RST[13:8], CSR_SCHED_TAB2_RST[5:0],
                    CSR_SCHED_TAB1_RST[13:8], CSR_SCHED_TAB1_RST[5:0], CSR_SCHED_TAB0_RST[13:8], CSR_SCHED_TAB0_RST[5:0]};
            len_m1 <= CSR_SCHED_CTRL_RST[2:0]; borrow_en <= CSR_SCHED_CTRL_RST[3];
            sched_err_run <= 1'b0; sched_restart <= 1'b0;
            h_ack <= 1'b0; h_err <= 1'b0; h_rdata <= 16'd0; h_wait <= 9'd0;
            h_rdpend_i <= 1'b0; h_rdpend_d <= 1'b0; h_rdhalf <= 1'b0;
            for (i = 0; i < 4; i = i + 1) begin
                pc[i] <= 10'd0; bp_pc[i] <= 10'd0; blk_reason[i] <= 3'd0; mbox[i] <= 16'd0; fbuf[i] <= 32'd0; ftag[i] <= 9'd0;
            end
            for (i = 0; i < 32; i = i + 1) rf[i] <= 16'd0;
        end else begin
            sched_restart <= 1'b0;

            // ---------------- IF ----------------
            if_valid    <= n_valid;
            if_thread   <= n_thread;
            if_slot     <= n_slot;
            if_borrowed <= n_borrowed;
            if_step     <= n_step;
            if_pc       <= fa;
            if_hit      <= fhit;
            if_rom      <= rom_n;
            if (n_step) step_pend[n_thread] <= 1'b0;
            if (if_valid && !if_hit && !if_rom) begin
                fbuf[if_thread]   <= imem_dout;
                ftag[if_thread]   <= if_pc[9:1];
                fvalid[if_thread] <= 1'b1;
            end

            // ---------------- IF -> RD ----------------
            // breakpoint: the instruction never enters RD; the thread halts with PC at it
            rd_valid    <= if_valid && !if_bp;
            rd_bp       <= if_bp;
            if (if_valid) bp_skip[if_thread] <= 1'b0;
            rd_thread   <= if_thread;
            rd_slot     <= if_slot;
            rd_borrowed <= if_borrowed;
            rd_pc       <= if_pc;
            rd_insn     <= if_insn;
            rd_ra       <= pd_ra;
            rd_rb       <= pd_rb;
            rd_cycle    <= time_r;

            // ---------------- RD ----------------
            if (rd_valid) begin
                pc[rd_thread]         <= rd_npc;
                blocked[rd_thread]    <= blk;
                blk_reason[rd_thread] <= blk_why;
                if (ill_rd) illegal[rd_thread] <= 1'b1;
                if (rd_is_halt) running[rd_thread] <= 1'b0;
            end
            if (rd_bp) begin
                running[rd_thread] <= 1'b0;
                bphit[rd_thread]   <= 1'b1;
            end
            if (send_go) begin
                mbox[st_rd]  <= va;
                mfull[st_rd] <= 1'b1;
            end

            // ---------------- RD -> EX ----------------
            ex_valid  <= rd_go;
            ex_thread <= rd_thread;
            ex_pc     <= rd_pc;
            ex_insn   <= rd_insn;
            ex_a      <= va;
            ex_b      <= vb;
            ex_mb     <= mbox[rd_thread];
            mfull_at_rd_ex <= (op_rd == OP_SYS && sub_rd == SYS_SEND) ? mfull[st_rd] : mfull[rd_thread];
            ex_pok    <= port_ok;
            ex_ptimed <= pctl_timed_rd;

            // ---------------- EX ----------------
            if (wz) fz[ex_thread] <= nz;
            if (wc) fc[ex_thread] <= nc;
            if (recv_go) mfull[ex_thread] <= 1'b0;
            if (ex_valid && op_ex == OP_CSR && ex_insn[11] && ex_insn[7:0] == CSR_TSTAT && ex_a[0])
                illegal[ex_thread] <= 1'b0;
            if (ex_valid && op_ex == OP_CSR && ex_insn[11] && ex_insn[7:0] == CSR_TSTAT && ex_a[1])
                ownerr[ex_thread] <= 1'b0;
            if (csr_ex && ex_insn[11] && ex_insn[7:0] == CSR_HOWN) hown <= ex_a[7:0];
            if (csr_ex && ex_insn[11] && ex_insn[7:0] == CSR_ATTN_EN) attn_en <= ex_a[4:0];
            if (csr_ex && ex_insn[11] && ex_insn[7:0] == CSR_PINOWN_LO) pinown[15:0]  <= ex_a;
            if (csr_ex && ex_insn[11] && ex_insn[7:0] == CSR_PINOWN_HI) pinown[27:16] <= ex_a[11:0];
            if (csr_ex && ex_insn[11] && ex_insn[7:0] == CSR_ODEN) oden <= ex_a[7:0];
            if (csr_ex && ex_insn[11] && ex_insn[7:0] == CSR_FILT) filt <= ex_a;
            pf1 <= pins_in;
            pf2 <= pf1;

            // ---------------- EX -> WB ----------------
            wb_we     <= we;
            wb_load   <= ex_ld;
            wb_half   <= ea[0];
            wb_thread <= ex_thread;
            wb_rd     <= ex_ld ? rd_ex : wdst;
            wb_res    <= res;
            if (ex_ld) wb_we <= 1'b1;

            // ---------------- WB ----------------
            if (wb_we) rf[{wb_thread, wb_rd}] <= wb_data;

            // ---------------- fetch-buffer invalidation (SC-6) ----------------
            if (imem_men && imem_wen) fvalid <= 4'd0;

            // ---------------- host / debug bus ----------------
            h_ack <= 1'b0;
            h_err <= 1'b0;
            if (h_rdpend_i) begin
                h_rdpend_i <= 1'b0;
                h_rdata <= h_rdhalf ? imem_dout[31:16] : imem_dout[15:0];
                h_ack <= 1'b1;
            end
            if (h_rdpend_d) begin
                h_rdpend_d <= 1'b0;
                h_rdata <= h_rdhalf ? dmem_dout[31:16] : dmem_dout[15:0];
                h_ack <= 1'b1;
            end
            if (h_req && !h_ack && !h_rdpend_i && !h_rdpend_d) begin
                h_wait <= h_wait + 9'd1;
                case (h_cmd)
                    D_IMEM_WR, D_DMEM_WR: if (h_imem_go || h_dmem_go) begin h_ack <= 1'b1; h_wait <= 9'd0; end
                    D_IMEM_RD: if (h_imem_go) begin h_rdpend_i <= 1'b1; h_rdhalf <= h_addr[0]; h_wait <= 9'd0; end
                    D_DMEM_RD: if (h_dmem_go) begin h_rdpend_d <= 1'b1; h_rdhalf <= h_addr[0]; h_wait <= 9'd0; end
                    D_CSR_RD: if (!csr_ex) begin h_rdata <= csr_rd; h_ack <= 1'b1; end
                    D_CSR_WR: if (!csr_ex) begin
                        h_ack <= 1'b1;
                        if (h_addr[7:0] == CSR_PINOWN_LO) pinown[15:0]  <= h_wdata;
                        if (h_addr[7:0] == CSR_PINOWN_HI) pinown[27:16] <= h_wdata[11:0];
                        if (h_addr[7:0] == CSR_ODEN) oden <= h_wdata[7:0];
                        if (h_addr[7:0] == CSR_FILT) filt <= h_wdata;
                        if (h_addr[7:0] == CSR_HOWN) hown <= h_wdata[7:0];
                        if (h_addr[7:0] == CSR_ATTN_EN) attn_en <= h_wdata[4:0];
                        if (h_addr[7:0] >= CSR_SCHED_CTRL && h_addr[7:0] <= CSR_SCHED_TAB3) begin
                            if (any_run || |step_pend) begin     // SC-11: only while every thread is halted
                                sched_err_run <= 1'b1;               // (a pending STEP counts as live)
                                h_err <= 1'b1;
                            end else begin
                                sched_err_run <= 1'b0;
                                sched_restart <= 1'b1;
                                case (h_addr[7:0])
                                    CSR_SCHED_CTRL: begin len_m1 <= h_wdata[2:0]; borrow_en <= h_wdata[3]; end
                                    CSR_SCHED_TAB0: begin tab[5:0]   <= h_wdata[5:0]; tab[11:6]  <= h_wdata[13:8]; end
                                    CSR_SCHED_TAB1: begin tab[17:12] <= h_wdata[5:0]; tab[23:18] <= h_wdata[13:8]; end
                                    CSR_SCHED_TAB2: begin tab[29:24] <= h_wdata[5:0]; tab[35:30] <= h_wdata[13:8]; end
                                    default:        begin tab[41:36] <= h_wdata[5:0]; tab[47:42] <= h_wdata[13:8]; end
                                endcase
                            end
                        end else if (h_addr[7:0] == CSR_ROMSEL) begin
                            if (any_run) h_err <= 1'b1;              // like the slot table (SC-11)
                            else begin romsel <= h_wdata[0]; fvalid <= 4'd0; end
                        end else if (h_addr[7:0] == CSR_TSTAT) begin
                            if (h_wdata[0]) illegal[h_thread] <= 1'b0;
                            if (h_wdata[1]) ownerr[h_thread] <= 1'b0;
                        end
                    end
                    D_RUN: begin
                        h_ack <= 1'b1;
                        for (i = 0; i < 4; i = i + 1) if (h_wdata[i]) begin
                            if (table_ok && (owns[i] || is_alt[i])) begin
                                running[i] <= 1'b1; run_refused[i] <= 1'b0;
                                bp_skip[i] <= 1'b1; bphit[i] <= 1'b0;    // RUN steps over a breakpoint at PC
                            end else begin
                                run_refused[i] <= 1'b1;            // NOSLOT / SCHEDBAD (SC-15)
                            end
                        end
                    end
                    D_HALT: begin
                        h_ack <= 1'b1;
                        for (i = 0; i < 4; i = i + 1) if (h_wdata[i]) begin running[i] <= 1'b0; step_pend[i] <= 1'b0; end
                    end
                    D_STEP: begin
                        h_ack <= 1'b1;
                        for (i = 0; i < 4; i = i + 1) if (h_wdata[i] && !running[i] && owns[i] && table_ok) begin
                            step_pend[i] <= 1'b1; bp_skip[i] <= 1'b1;
                        end
                    end
                    D_REG_RD: begin
                        if (h_addr[3]) begin
                            h_ack <= 1'b1;
                            case (h_addr[2:0])
                                3'd0:    h_rdata <= {6'd0, pc[h_thread]};
                                3'd1:    h_rdata <= {14'd0, fc[h_thread], fz[h_thread]};
                                3'd2:    h_rdata <= {bp_en[h_thread], 5'd0, bp_pc[h_thread]};
                                3'd3:    h_rdata <= {7'd0, bphit[h_thread], blk_reason[h_thread], illegal[h_thread], blocked[h_thread],
                                                     step_pend[h_thread], run_refused[h_thread], running[h_thread]};
                                default: h_rdata <= 16'd0;
                            endcase
                        end else if (h_regrd) begin
                            h_ack <= 1'b1; h_rdata <= vb; h_wait <= 9'd0;
                        end
                    end
                    D_REG_WR: begin
                        if (running[h_thread]) begin
                            h_ack <= 1'b1; h_err <= 1'b1;
                        end else if (h_addr[3]) begin
                            h_ack <= 1'b1;
                            case (h_addr[2:0])
                                3'd0: pc[h_thread] <= h_wdata[9:0];
                                3'd1: begin fz[h_thread] <= h_wdata[0]; fc[h_thread] <= h_wdata[1]; end
                                3'd2: begin bp_en[h_thread] <= h_wdata[15]; bp_pc[h_thread] <= h_wdata[9:0]; end
                                default: ;
                            endcase
                        end else if (!wb_we) begin
                            rf[{h_thread, h_addr[2:0]}] <= h_wdata;
                            h_ack <= 1'b1; h_wait <= 9'd0;
                        end
                    end
                    D_STATUS: begin
                        h_ack <= 1'b1;
                        h_rdata <= h_addr[0] ? {bphit, run_refused, illegal, 2'd0, sched_err_run ? SERR_RUNNING : tv_err}
                                             : {step_pend, blocked, 4'd0, running};
                    end
                    D_MBOX_WR: if (!mb_busy) begin
                        h_ack <= 1'b1;
                        if (mfull[h_thread]) h_err <= 1'b1;
                        else begin mbox[h_thread] <= h_wdata; mfull[h_thread] <= 1'b1; end
                    end
                    D_MBOX_RD: if (!mb_busy) begin
                        h_ack <= 1'b1;
                        h_rdata <= mbox[h_thread];
                        h_err <= !mfull[h_thread];
                        mfull[h_thread] <= 1'b0;
                    end
                    default: begin h_ack <= 1'b1; h_err <= 1'b1; end
                endcase
                if (h_wait == HOST_TIMEOUT[8:0] - 9'd1) begin   // SC-9: give up, report BUSY
                    h_ack <= 1'b1; h_err <= 1'b1; h_wait <= 9'd0;
                end
            end
            if (!h_req) h_wait <= 9'd0;
            // helper access by a non-owner (after the host block: a set wins over a host clear)
            if (crc_acc_ex && !crc_own_ex) ownerr[ex_thread] <= 1'b1;
            if (lcu_acc_ex && !lcu_own_ex) ownerr[ex_thread] <= 1'b1;
            if (mt_acc_ex && !mt_own_ex) ownerr[ex_thread] <= 1'b1;
        end
    end

    // ------------------------------------------------------------------
    // Event flags: set wins over clear (SC-10)
    // ------------------------------------------------------------------
    integer ie;
    always @(posedge clk or posedge rst) begin
        if (rst) evf <= 8'd0;
        else for (ie = 0; ie < 8; ie = ie + 1) begin
            if ((sev && ex_insn[2:0] == ie[2:0]) || mt_flag[ie]) evf[ie] <= 1'b1;
            else if ((cev && ex_insn[2:0] == ie[2:0]) || (wev_clr && f_rd == ie[2:0])) evf[ie] <= 1'b0;
        end
    end

    // ------------------------------------------------------------------
    // Ports: EX commands, CSR access, pin mux (docs/ports.md)
    // ------------------------------------------------------------------
    wire h_csr_wr = h_req && !h_ack && !h_rdpend_i && !h_rdpend_d && h_cmd == D_CSR_WR && !csr_ex;
    wire ex_sys   = ex_valid && op_ex == OP_SYS;
    genvar gp;
    generate for (gp = 0; gp < 4; gp = gp + 1) begin : g_port
        wire me    = ex_valid && ex_thread == gp;
        wire t_csr = csr_ex && ex_insn[11] && ex_thread == gp && ex_insn[7:4] == 4'h2;
        wire h_pcw = h_csr_wr && h_thread == gp && h_addr[7:4] == 4'h2;
        wire lsel  = l_on && l_port == gp;
        pe_port u_port (
            .clk(clk), .rst(rst), .time16(time_r[15:0]), .pins_in(pins_f),
            .push_v(me && ex_sys && sub_ex == SYS_PUSH && ex_pok), .push_d(ex_a),
            .pull_v(me && ex_sys && sub_ex == SYS_PULL && ex_pok),
            .pins_v(me && op_ex == OP_PINS && ex_insn[11:10] != PINS_INP),
            .pins_kind(ex_insn[11:10]), .pins_t(ex_insn[9]),
            .pins_d(ex_insn[11:10] == PINS_OUTP ? ex_a : {8'd0, ex_insn[7:0]}),
            .pctl_v(me && op_ex == OP_PCTL), .pctl_act(ex_insn[11:8]), .pctl_imm(ex_insn[7:0]), .pctl_t(ex_ptimed),
            .setpt_v(me && ex_sys && sub_ex == SYS_SETPT), .setpt_d(ex_a),
            .csr_we(t_csr || h_pcw), .csr_wa(t_csr ? ex_insn[3:0] : h_addr[3:0]),
            .csr_wd(t_csr ? ex_a : h_wdata), .csr_ra(csr_a[3:0]),
            .pull_d(p_pull[gp]), .inwin(p_inwin[gp]), .pts_o(p_pts[gp]), .csr_rd(p_csr[gp]),
            .tx_full(p_txfull[gp]), .rx_empty(p_rxempty[gp]), .busy_o(p_busy[gp]),
            .pend_v_o(p_pend[gp]), .pend_start_o(p_pstart[gp]), .start_at_t(p_start_t[gp]),
            .late_o(p_late[gp]), .rxw_v(mt_rxv[gp]), .rxw_d(mt_rxd[16*gp +: 16]), .mt_ev(mt_pst[gp]),
            .pin_val(p_oval[gp]), .pin_oe(p_ooe[gp]),
            .run_i(running[gp]), .w_arm(wt_arm && rd_thread == gp), .w_pin(rd_insn[3:0]),
            .w_fall(rd_insn[10]), .w_ts(rd_insn[8]), .w_clr(wt_clr && rd_thread == gp),
            .w_tsnow(wt_tsnow && rd_thread == gp), .w_to(wt_to && rd_thread == gp),
            .w_armed(p_warmed[gp]), .w_key(p_wkey[gp]), .w_seen(p_wseen[gp]), .pat_ok(p_pat[gp]),
            .pt_o(p_pt[gp]),
            .sn_tx_v(sn_tx_v[gp]), .sn_tx_b(sn_tx_b[gp]), .sn_rx_v(sn_rx_v[gp]), .sn_rx_b(sn_rx_b[gp]),
            .q_shift1(q_shift1[gp]), .q_idle(q_idle[gp]), .q_tick(q_tick[gp]), .q_tx(q_tx[gp]), .q_rx(q_rx[gp]),
            .q_ld(q_ld[gp]), .q_ldb(q_ldb[gp]), .q_txev(q_txev[gp]), .q_txb(q_txb[gp]), .q_txend(q_txend[gp]),
            .q_samp(q_samp[gp]), .q_win(q_win[gp]), .q_w0prev(q_w0prev[gp]),
            .lcu_sel(lsel), .lcu_stall(lsel && l_stall), .lcu_rxsel(lsel && l_rxsel), .lcu_rxtick(l_rxtick),
            .lcu_rxbit(l_rxbit), .lcu_eop(lsel && l_eop), .lcu_serr(lsel && l_serr), .lcu_diff(l_diff),
            .lcu_o0(l_o0), .lcu_o1(l_o1));
    end endgenerate

    // ------------------------------------------------------------------
    // Line-coding unit (docs/lcu.md): one, attached to port LCU_CFG.PORT
    // ------------------------------------------------------------------
    wire        l_we = (lcu_acc_ex && lcu_own_ex && ex_insn[11]) || (h_csr_wr && h_addr[7:2] == 6'b010100);
    pe_lcu u_lcu (
        .clk(clk), .rst(rst), .we(l_we), .wa(lcu_acc_ex ? ex_insn[1:0] : h_addr[1:0]),
        .wd(lcu_acc_ex ? ex_a : h_wdata), .ra(csr_a[1:0]), .rd(l_rd), .port_o(l_port),
        .p_shift1(q_shift1[l_port]), .p_idle(q_idle[l_port]), .p_tick(q_tick[l_port]), .p_tx(q_tx[l_port]),
        .p_rx(q_rx[l_port]), .p_ld(q_ld[l_port]), .p_ldb(q_ldb[l_port]), .p_txev(q_txev[l_port]),
        .p_txb(q_txb[l_port]), .p_txend(q_txend[l_port]), .p_s0(q_samp[l_port][0]), .p_s1(q_samp[l_port][1]),
        .p_w0(q_win[l_port][0]), .p_w1(q_win[l_port][1]), .p_w0prev(q_w0prev[l_port]),
        .on(l_on), .stall(l_stall), .rxsel(l_rxsel), .rxtick(l_rxtick), .rxbit(l_rxbit), .eop(l_eop),
        .serr(l_serr), .diff(l_diff), .o0(l_o0), .o1(l_o1));

    // ------------------------------------------------------------------
    // CRC units A (16-bit) and B (32-bit), docs/crc.md
    // ------------------------------------------------------------------
    // feed data in feed order: MSB-first feeds rs[n-1] first
    wire [4:0]  crc_n      = {1'b0, ex_insn[7:4]} + 5'd1;
    reg  [15:0] ex_rev;
    integer     ir;
    always @(*) for (ir = 0; ir < 16; ir = ir + 1) ex_rev[ir] = ex_a[15 - ir];
    wire [15:0] crc_d      = ex_insn[3] ? (ex_rev >> (5'd16 - crc_n)) : ex_a;
    wire        h_crcw     = h_csr_wr && h_addr[7:4] == 4'h4;
    genvar gc;
    generate for (gc = 0; gc < 2; gc = gc + 1) begin : g_crc
        wire mine = crc_ok_ex && crc_u_ex == gc;
        wire t_w  = mine && op_ex == OP_CSR && ex_insn[11];
        wire h_w  = h_crcw && h_addr[3] == gc;
        pe_crc #(.W(gc == 0 ? 16 : 32)) u_crc (
            .clk(clk), .rst(rst),
            .we(t_w || h_w), .we_host(h_w), .wa(t_w ? ex_insn[2:0] : h_addr[2:0]), .wd(t_w ? ex_a : h_wdata),
            .clr(mine && op_ex == OP_PCTL),
            .feed_v(mine && op_ex == OP_CRC), .feed_d(crc_d), .feed_n(crc_n),
            .sn_tx_v(sn_tx_v), .sn_tx_b(sn_tx_b), .sn_rx_v(sn_rx_v), .sn_rx_b(sn_rx_b),
            .ra(csr_a[2:0]), .rd(crc_rdv[gc]), .busy_next(crc_busy[gc]));
    end endgenerate

    // ------------------------------------------------------------------
    // Logic analyzer (docs/la.md): any thread or the host, no owner (it never delays a thread)
    // ------------------------------------------------------------------
    wire la_t_w = csr_ex && ex_insn[11] && ex_insn[7:3] == 5'b01100;
    wire ex_trig = ex_sys && sub_ex == SYS_TRIG;               // the instruction wins the marker
    wire la_h_w = h_csr_wr && h_addr[7:3] == 5'b01100;
    pe_la u_la (
        .clk(clk), .rst(rst), .time16(time_r[15:0]), .pins(pins_in),
        .we(la_t_w || la_h_w), .wa(la_t_w ? ex_insn[2:0] : h_addr[2:0]), .wd(la_t_w ? ex_a : h_wdata),
        .ra(csr_a[2:0]), .rd(la_rd),
        .trig_v(ex_trig || mt_la), .trig_tag(ex_trig ? ex_insn[7:0] : mt_tag), .trig_thr(ex_trig ? ex_thread : 2'd0),
        .arm_v(ex_valid && op_ex == OP_PCTL && ex_insn[11:8] == PCTL_LA_ARM),
        .stop_v(ex_valid && op_ex == OP_PCTL && ex_insn[11:8] == PCTL_LA_STOP),
        .mem_free(!core_dm), .mem_we(la_we), .mem_addr(la_addr), .mem_din(la_din), .done(la_done));

    // ------------------------------------------------------------------
    // Match unit (docs/match.md): owner HOWN[7:6] or the host; MATCH is any thread
    // ------------------------------------------------------------------
    wire mt_t_w = mt_acc_ex && mt_own_ex && ex_insn[11];
    wire mt_h_w = h_csr_wr && h_addr[7:5] == 3'b100;
    generate if (HAS_MATCH != 0) begin : g_match
        pe_match u_match (
            .clk(clk), .rst(rst),
            .we(mt_t_w || mt_h_w), .wa(mt_t_w ? ex_insn[4:0] : h_addr[4:0]), .wd(mt_t_w ? ex_a : h_wdata),
            .ra(csr_a[4:0]), .rd(mt_rd),
            .rxw_v(mt_rxv), .rxw_d(mt_rxd), .pins(pins_in), .mkey(ex_b), .mhit(mt_hit), .midx(mt_idx),
            .a_flag(mt_flag), .a_la(mt_la), .a_tag(mt_tag), .a_pst(mt_pst),
            .mem_free(!core_dm && !la_we), .lk_re(mt_re), .lk_addr(mt_addr), .mem_dout(dmem_dout));
    end else begin : g_nomatch
        assign mt_rd = 16'd0; assign mt_hit = 1'b0; assign mt_idx = 2'd0; assign mt_flag = 8'd0;
        assign mt_la = 1'b0; assign mt_tag = 8'd0; assign mt_pst = 4'd0; assign mt_re = 1'b0; assign mt_addr = 9'd0;
    end endgenerate

    // pin mux: pin j shows its owner's value (the ports hand over pin-space vectors)
    integer pj;
    reg [1:0] own;
    always @(*) begin
        pins_out = 14'd0; pins_oe = 14'd0; own = 2'd0;
        for (pj = 0; pj < 14; pj = pj + 1) begin
            own = pinown[2*pj +: 2];
            pins_out[pj] = p_oval[own][pj];
            pins_oe[pj]  = p_ooe[own][pj];
            if (pj < 8 && oden[pj[2:0]]) begin                  // open drain: drive 0 or float
                pins_oe[pj]  = p_ooe[own][pj] & ~p_oval[own][pj];
                pins_out[pj] = 1'b0;
            end
        end
    end

`ifdef PEFI
    always @(posedge clk) begin
        t_valid    <= rd_valid && !rst;
        t_thread   <= rd_thread;
        t_pc       <= rd_pc;
        t_insn     <= rd_insn;
        t_blocked  <= blk;
        t_slot     <= rd_slot;
        t_borrowed <= rd_borrowed;
        t_cycle    <= rd_cycle;
    end
`endif

`ifdef FORMAL
    // ---------------- core-level properties (formal/core.sby) ----------------
    reg        f_init = 1'b1;              // first cycle after the harness reset
    reg [31:0] f_time_q;
    reg        f_past = 1'b0;
    always @(posedge clk) begin
        f_init   <= rst;
        f_time_q <= time_r;
        f_past   <= !rst;
    end
    always @(*) if (!rst) begin
        // F21: TIME is 0 in the first cycle after reset and then counts every cycle, wrapping
        if (f_init) assert(time_r == 32'd0);
        if (f_past) assert(time_r == f_time_q + 32'd1);
        // F2c at core level: no thread issues in two consecutive cycles (spacing >= 2), with
        // the real eligibility (RUN, HALT, STEP, HALT in RD) and real table commits
        if (if_valid && n_valid) assert(n_thread != if_thread);
        // SC-11: a table commit only happens while every thread is halted and no STEP is pending
        if (sched_restart) assert(running == 4'd0 && step_pend == 4'd0);
    end

`ifndef FV_NO_F4
    // ---------------- F4: WAITT exactness ----------------
    // A WAITT in RD passes iff TIME - T >= 0 (signed, so it works across the wrap). While it
    // blocks, the thread's PC stays on it, its next RD is the same WAITT, and nothing of the
    // thread reaches EX; so it resumes in the first issue slot whose RD cycle meets T. (Which
    // slots a thread gets is F2/F29 for every legal table; the core harness writes the table
    // freely.) A host register or PC write ends the wait.
    wire       f_waitt = rd_valid && op_rd == OP_SYS && sub_rd == SYS_WAITT;
    wire [15:0] f_wd   = time_r[15:0] - va;
    reg  [3:0] w_v = 4'd0;
    reg  [9:0] w_pc [0:3];
    integer fw;
    always @(posedge clk) begin
        for (fw = 0; fw < 4; fw = fw + 1) begin
            if (rst || (h_req && h_cmd == D_REG_WR && h_thread == fw)) w_v[fw] <= 1'b0;
            else if (rd_valid && rd_thread == fw) begin
                w_v[fw]  <= f_waitt && blk;
                w_pc[fw] <= rd_pc;
            end
        end
    end
    always @(*) if (!rst) begin
        if (f_waitt) assert(blk == f_wd[15]);
        if (rd_valid && w_v[rd_thread]) assert(rd_pc == w_pc[rd_thread] && !rd_bp);
        if (ex_valid && w_v[ex_thread]) assert(1'b0);
        for (fw = 0; fw < 4; fw = fw + 1) if (w_v[fw]) assert(pc[fw] == w_pc[fw]);
    end

`endif

    // ---------------- F7: pin ownership and open drain ----------------
    // Each pin shows exactly its owner port's bit (PINOWN), each port only takes commands from
    // its own thread's EX stage or CSR writes addressed to it (by construction of g_port), and
    // pe_port proves its outputs hold unless it is commanded or active. Open drain: a pin with
    // ODEN never drives 1.
    integer fj;
    always @(*) if (!rst) for (fj = 0; fj < 14; fj = fj + 1) begin
        if (fj < 8 && oden[fj]) begin
            assert(pins_out[fj] == 1'b0);
            assert(pins_oe[fj] == (p_ooe[pinown[2*fj +: 2]][fj] && !p_oval[pinown[2*fj +: 2]][fj]));
        end else begin
            assert(pins_out[fj] == p_oval[pinown[2*fj +: 2]][fj]);
            assert(pins_oe[fj]  == p_ooe[pinown[2*fj +: 2]][fj]);
        end
    end

`ifndef FV_NO_F14
`ifdef FV_CORE
    // ---------------- F14: instruction buffer coherence ----------------
    // f14_m shadows IMEM word f14_a (any word; its first value is free). The harness IMEM read
    // returns it. Every instruction fetched from that word reaches RD with the word's value
    // as of the fetch cycle: no buffered copy survives an IMEM write.
    (* anyconst *) reg [8:0] f14_a;
    integer     f14i;
    reg  [31:0] f14_m;
    reg         f14_rq = 1'b0, f14_s1 = 1'b0, f14_s2 = 1'b0;
    reg  [31:0] f14_w1, f14_w2;
    reg  [9:0]  f14_p1, f14_p2;
    always @(posedge clk) begin
        if (imem_men && imem_wen && imem_addr == f14_a) f14_m <= (f14_m & ~imem_bm) | (imem_din & imem_bm);
        f14_rq <= imem_men && !imem_wen && imem_addr == f14_a;
        f14_s1 <= !rst && n_valid && !rom_n && fa[9:1] == f14_a;
        f14_w1 <= f14_m; f14_p1 <= fa;
        f14_s2 <= f14_s1 && if_valid && !if_bp;
        f14_w2 <= f14_w1; f14_p2 <= f14_p1;
    end
    always @(*) begin
        if (f14_rq) assume(imem_dout == f14_m);
        // invariant: a valid buffer tagged with the word holds its current value
        for (f14i = 0; f14i < 4; f14i = f14i + 1)
            if (!rst && fvalid[f14i] && ftag[f14i] == f14_a) assert(fbuf[f14i] == f14_m);
        if (!rst && f14_s2) begin
            assert(rd_valid && rd_pc == f14_p2);
            assert(rd_insn == (f14_p2[0] ? f14_w2[31:16] : f14_w2[15:0]));
        end
    end
`endif
`endif
`endif
endmodule
