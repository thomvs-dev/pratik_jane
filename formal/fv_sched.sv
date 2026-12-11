// Formal harness for pe_sched: F2b (static share), F2c (spacing), F29 (borrow guard).
// verification-plan.md 4.6. Runs over a symbolic valid slot table (anyconst), symbolic LEN,
// borrow enable and a symbolic eligibility pattern that may change every cycle.
//
// The harness closes the loop the way pe_core does: the issuer chosen in cycle x
// (n_valid/n_thread) is the IF-stage issuer (if_valid/if_thread) of cycle x+1.
`default_nettype none
module fv_sched (
    input wire       clk,
    input wire [3:0] elig_own,
    input wire [3:0] elig_alt,
    input wire       restart
);
    (* anyconst *) reg [47:0] tab;
    (* anyconst *) reg [2:0]  len_m1;
    (* anyconst *) reg        borrow_en;

    reg rst = 1'b1;
    always @(posedge clk) rst <= 1'b0;

    reg        if_valid;
    reg [1:0]  if_thread;
    wire       n_valid, n_borrowed;
    wire [1:0] n_thread;
    wire [2:0] n_slot, idx;

`ifdef FV_NOPARAM
    pe_sched dut (                           // a mutant netlist has its parameters folded in
`else
    pe_sched #(.HAS_SCHED(1), .HAS_BORROW(1)) dut (
`endif
        .clk(clk), .rst(rst), .tab_in(tab), .len_m1_in(len_m1), .borrow_en_in(borrow_en),
        .restart(restart), .elig_own(elig_own), .elig_alt(elig_alt),
        .if_valid(if_valid), .if_thread(if_thread),
        .n_valid(n_valid), .n_thread(n_thread), .n_slot(n_slot), .n_borrowed(n_borrowed),
        .cur_idx(idx));

    always @(posedge clk) begin
        if (rst) begin if_valid <= 1'b0; if_thread <= 2'd0; end
        else     begin if_valid <= n_valid; if_thread <= n_thread; end
    end

    // ---------------- environment ----------------
    // Valid table (v3 2.2): LEN >= 2; no two cyclically adjacent enabled entries share an owner.
    genvar g;
    generate for (g = 0; g < 8; g = g + 1) begin : g_tab
        wire [5:0] me = tab[6*g +: 6];
        wire [5:0] nx = (g == len_m1) ? tab[5:0] : tab[6*((g+1)%8) +: 6];
        always @(*) if (g <= len_m1) assume(!(me[5] && nx[5] && me[4:3] == nx[4:3]));
    end endgenerate
    always @(*) assume(len_m1 >= 3'd1);
    // Eligibility: borrowing needs "running" (elig_alt), which implies eligible for own entries.
    always @(*) assume((elig_alt & ~elig_own) == 4'd0);
    // The table is committed (restart) only while all threads are halted (v3 2.3) and no
    // STEP is pending. pe_core only checks "halted" (any_run): with a STEP still pending, a
    // commit restarts at entry 0 and the stepping thread can issue in two consecutive cycles
    // (counterexample: run sched.sby with FV_RESTART_WHILE_STEP defined). Over the SPI host a
    // STEP is served within LEN <= 8 cycles, long before the next frame can arrive, so this is
    // unreachable from the pins; see formal/README.md.
`ifdef FV_RESTART_WHILE_STEP
    always @(*) if (restart) assume(elig_alt == 4'd0);
`else
    always @(*) if (restart) assume(elig_own == 4'd0);
`endif

    // ---------------- properties ----------------
    wire [2:0] idx_nx = (idx == len_m1) ? 3'd0 : idx + 3'd1;
    wire [5:0] e    = tab[6*idx    +: 6];
    wire [5:0] e_nx = tab[6*idx_nx +: 6];
    wire       en = e[5], alt_en = e[2];
    wire [1:0] owner = e[4:3], alt = e[1:0];

    // a committed table starts at entry 0 (v3 2.3: the new table takes effect from entry 0)
    reg restart_q = 1'b0;
    always @(posedge clk) restart_q <= restart;
    always @(*) if (!rst && restart_q) assert(idx == 3'd0);

    always @(*) if (!rst) begin
        // index stays inside the table
        assert(idx <= len_m1);
        // F2c: no thread issues in two consecutive cycles
        if (if_valid && n_valid) assert(n_thread != if_thread);
        // EN = 0 entries are idle: nobody issues
        if (!en) assert(!n_valid);
        // F2b: an eligible owner always gets its own entry (never displaced)
        if (en && elig_own[owner]) assert(n_valid && n_thread == owner && !n_borrowed);
        // a non-borrowed issue is the owner of the entry
        if (n_valid && !n_borrowed) assert(en && n_thread == owner && elig_own[owner]);
        // F29: a borrowed issue meets every guard condition
        if (n_borrowed) begin
            assert(n_valid);
            assert(n_thread == alt);
            assert(borrow_en && alt_en && en);
            assert(!elig_own[owner]);                       // owner not eligible (halted)
            assert(elig_alt[alt]);                          // borrower running, not stepping
            assert(!(if_valid && if_thread == alt));        // did not issue in the previous cycle
            assert(!(e_nx[5] && e_nx[4:3] == alt));         // does not own the next entry
        end
        // borrowing is only refused for a guard reason (no lost cycle)
        if (en && !elig_own[owner] && borrow_en && alt_en && elig_alt[alt] &&
            !(if_valid && if_thread == alt) && !(e_nx[5] && e_nx[4:3] == alt))
            assert(n_borrowed);
    end

    // ---------------- covers (vacuity, M3) ----------------
`ifdef COVER
    always @(*) if (!rst) begin
        cover(n_borrowed);
        cover(n_borrowed && len_m1 == 3'd7);
        // refusal reasons
        cover(en && !elig_own[owner] && borrow_en && alt_en && elig_alt[alt] && if_valid && if_thread == alt);
        cover(en && !elig_own[owner] && borrow_en && alt_en && elig_alt[alt] && e_nx[5] && e_nx[4:3] == alt
              && !(if_valid && if_thread == alt));
        // spacing 2 for one thread (USB-style table)
        cover(if_valid && n_valid && n_thread != if_thread && !n_borrowed);
    end
`endif
endmodule
