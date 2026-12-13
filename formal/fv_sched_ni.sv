// F12 at the scheduler (formal/sched.sby task ni): timing non-interference by
// self-composition. Two pe_sched copies share the symbolic valid table, LEN, borrow enable
// and commit; thread t (anyconst) has the same eligibility in both, every other thread's
// eligibility is free and independent per copy. Then t issues in exactly the same cycles
// (and borrows in the same ones) in both copies: nothing another thread does (run, halt,
// block, step, borrow) moves t's issue slots.
//  - t not ALT of any enabled entry: no further assumption.
//  - t an ALT (borrowing on): also assume every owner's halt state (elig_own) is the same in
//    both copies, as verification-plan.md F12 states for ALT threads.
`default_nettype none
module fv_sched_ni (
    input wire       clk,
    input wire [3:0] own_a, alt_a, own_b, alt_b,
    input wire       restart
);
    (* anyconst *) reg [47:0] tab;
    (* anyconst *) reg [2:0]  len_m1;
    (* anyconst *) reg        borrow_en;
    (* anyconst *) reg [1:0]  t;
    reg rst = 1'b1;
    always @(posedge clk) rst <= 1'b0;

    reg        ifv_a, ifv_b;
    reg [1:0]  ift_a, ift_b;
    wire       nv_a, nb_a, nv_b, nb_b;
    wire [1:0] nt_a, nt_b;
    wire [2:0] ns_a, ns_b, ix_a, ix_b;
    pe_sched #(.HAS_SCHED(1), .HAS_BORROW(1)) a (
        .clk(clk), .rst(rst), .tab_in(tab), .len_m1_in(len_m1), .borrow_en_in(borrow_en),
        .restart(restart), .elig_own(own_a), .elig_alt(alt_a), .if_valid(ifv_a), .if_thread(ift_a),
        .n_valid(nv_a), .n_thread(nt_a), .n_slot(ns_a), .n_borrowed(nb_a), .cur_idx(ix_a));
    pe_sched #(.HAS_SCHED(1), .HAS_BORROW(1)) b (
        .clk(clk), .rst(rst), .tab_in(tab), .len_m1_in(len_m1), .borrow_en_in(borrow_en),
        .restart(restart), .elig_own(own_b), .elig_alt(alt_b), .if_valid(ifv_b), .if_thread(ift_b),
        .n_valid(nv_b), .n_thread(nt_b), .n_slot(ns_b), .n_borrowed(nb_b), .cur_idx(ix_b));
    always @(posedge clk) begin
        if (rst) begin ifv_a <= 1'b0; ift_a <= 2'd0; ifv_b <= 1'b0; ift_b <= 2'd0; end
        else begin ifv_a <= nv_a; ift_a <= nt_a; ifv_b <= nv_b; ift_b <= nt_b; end
    end

    // ---------------- environment (as fv_sched.sv) ----------------
    genvar g;
    reg [7:0] is_alt;
    generate for (g = 0; g < 8; g = g + 1) begin : g_tab
        wire [5:0] me = tab[6*g +: 6];
        wire [5:0] nx = (g == len_m1) ? tab[5:0] : tab[6*((g+1)%8) +: 6];
        always @(*) if (g <= len_m1) assume(!(me[5] && nx[5] && me[4:3] == nx[4:3]));
        always @(*) is_alt[g] = (g <= len_m1) && me[5] && me[2] && me[1:0] == t;
    end endgenerate
    wire t_alt = borrow_en && |is_alt;
    always @(*) begin
        assume(len_m1 >= 3'd1);
        assume((alt_a & ~own_a) == 4'd0 && (alt_b & ~own_b) == 4'd0);
        if (restart) assume(own_a == 4'd0 && own_b == 4'd0);
        assume(own_a[t] == own_b[t] && alt_a[t] == alt_b[t]);      // t behaves the same
        if (t_alt) assume(own_a == own_b);                           // ALT: same halt states
    end

    // ---------------- F12 ----------------
    always @(*) if (!rst) begin
        // (also the induction invariants: same entry index, same IF-stage view of t)
        assert(ix_a == ix_b);
        assert((ifv_a && ift_a == t) == (ifv_b && ift_b == t));
        assert((nv_a && nt_a == t) == (nv_b && nt_b == t));
        if (nv_a && nt_a == t) assert(nb_a == nb_b && ns_a == ns_b);
    end
endmodule
