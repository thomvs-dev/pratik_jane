// Mutation-testing miter for pe_sched (tools/mutate_formal.py): the original and a mutant
// (pe_sched_mut) see the same inputs under the same environment as fv_sched.sv. A mutant
// whose outputs can differ but that passes fv_sched's properties is a verification gap.
`default_nettype none
module fv_sched_eq (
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
    wire       a_valid, a_borrowed, b_valid, b_borrowed;
    wire [1:0] a_thread, b_thread;
    wire [2:0] a_slot, a_idx, b_slot, b_idx;
    pe_sched a (.clk(clk), .rst(rst), .tab_in(tab), .len_m1_in(len_m1), .borrow_en_in(borrow_en),
        .restart(restart), .elig_own(elig_own), .elig_alt(elig_alt), .if_valid(if_valid), .if_thread(if_thread),
        .n_valid(a_valid), .n_thread(a_thread), .n_slot(a_slot), .n_borrowed(a_borrowed), .cur_idx(a_idx));
    pe_sched_mut b (.clk(clk), .rst(rst), .tab_in(tab), .len_m1_in(len_m1), .borrow_en_in(borrow_en),
        .restart(restart), .elig_own(elig_own), .elig_alt(elig_alt), .if_valid(if_valid), .if_thread(if_thread),
        .n_valid(b_valid), .n_thread(b_thread), .n_slot(b_slot), .n_borrowed(b_borrowed), .cur_idx(b_idx));
    always @(posedge clk) begin
        if (rst) begin if_valid <= 1'b0; if_thread <= 2'd0; end
        else     begin if_valid <= a_valid; if_thread <= a_thread; end
    end
    genvar g;
    generate for (g = 0; g < 8; g = g + 1) begin : g_tab
        wire [5:0] me = tab[6*g +: 6];
        wire [5:0] nx = (g == len_m1) ? tab[5:0] : tab[6*((g+1)%8) +: 6];
        always @(*) if (g <= len_m1) assume(!(me[5] && nx[5] && me[4:3] == nx[4:3]));
    end endgenerate
    always @(*) assume(len_m1 >= 3'd1);
    always @(*) assume((elig_alt & ~elig_own) == 4'd0);
    always @(*) if (restart) assume(elig_own == 4'd0);
    // Observable behaviour: who issues, whether borrowed, and (when someone issues) the slot.
    always @(*) if (!rst) begin
        assert(a_valid == b_valid);
        assert(a_idx == b_idx);                 // visible in SCHED_STAT
        if (a_valid) assert(a_thread == b_thread && a_borrowed == b_borrowed && a_slot == b_slot);
    end
endmodule
