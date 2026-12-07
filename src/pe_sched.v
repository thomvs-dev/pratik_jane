// pe_sched: v3 programmable slot table and level-1 borrowing (borrow from halted threads).
// implements R-SCHED-01, R-SCHED-03 (spacing), v3 sections 2 and 4.1-4.2
//
// During cycle x this block decides who issues (enters IF) in cycle x+1. The decision
// uses only flops (entry index, committed table, run state, the IF-stage thread) plus
// an early decode of a HALT in RD, so it is never on the RD-stage data path.
// pe_core registers the decision into its IF-stage registers.
//
// Table entry format (6 bits): [5] EN, [4:3] OWNER, [2] ALT_EN, [1:0] ALT.
`default_nettype none

module pe_sched #(
    parameter HAS_SCHED  = 1,   // 0: identity table hard-wired (v2 schedule)
    parameter HAS_BORROW = 1    // 0: never borrow
) (
    input  wire        clk,
    input  wire        rst,           // synchronous, active high (already synchronised)
    input  wire [47:0] tab_in,        // committed table, entry i at [6*i +: 6]
    input  wire [2:0]  len_m1_in,     // LEN-1
    input  wire        borrow_en_in,  // SCHED_CTRL.BORROW_HALT_EN
    input  wire        restart,       // table committed: entry index back to 0
    input  wire [3:0]  elig_own,      // may issue in its own entries (running or stepping)
    input  wire [3:0]  elig_alt,      // may take a borrowed entry (running, not stepping)
    input  wire        if_valid,      // who issued in cycle x (IF stage now)
    input  wire [1:0]  if_thread,
    output reg         n_valid,       // issuer of cycle x+1
    output reg  [1:0]  n_thread,
    output wire [2:0]  n_slot,
    output reg         n_borrowed,
    output wire [2:0]  cur_idx
);
    localparam [47:0] IDENT_TAB = {6'd0, 6'd0, 6'd0, 6'd0, 6'b111000, 6'b110000, 6'b101000, 6'b100000};

    wire [47:0] tab    = HAS_SCHED ? tab_in    : IDENT_TAB;
    wire [2:0]  len_m1 = HAS_SCHED ? len_m1_in : 3'd3;
    wire        borrow_en = (HAS_BORROW != 0) && borrow_en_in;

    // idx = entry index used by cycle x+1
    reg  [2:0] idx;
    wire [2:0] idx_nx = (idx == len_m1) ? 3'd0 : idx + 3'd1;   // entry of cycle x+2

    always @(posedge clk or posedge rst) begin
        if (rst)          idx <= 3'd0;
        else if (restart) idx <= 3'd0;
        else              idx <= idx_nx;
    end
    assign n_slot  = idx;
    assign cur_idx = idx;

    wire [5:0] e      = tab[6*idx    +: 6];
    wire [5:0] e_nx   = tab[6*idx_nx +: 6];
    wire       en     = e[5];
    wire [1:0] owner  = e[4:3];
    wire       alt_en = e[2];
    wire [1:0] alt    = e[1:0];

    // Borrow guard (v3 4.1): ALT may take the cycle only if it did not issue in cycle x
    // and it does not own the entry of cycle x+2.
    wire alt_issued_x  = if_valid && (if_thread == alt);
    wire alt_owns_next = e_nx[5] && (e_nx[4:3] == alt);
    wire own_ok        = en && elig_own[owner];
    wire alt_ok        = en && borrow_en && alt_en && elig_alt[alt] && !alt_issued_x && !alt_owns_next;

    always @(*) begin
        n_valid    = 1'b0;
        n_thread   = owner;
        n_borrowed = 1'b0;
        if (own_ok) begin
            n_valid = 1'b1;
        end else if (alt_ok && !elig_own[owner]) begin
            // Level 1: the owner is halted (not merely blocked: blocked threads stay
            // eligible and keep their cycles).
            n_valid    = 1'b1;
            n_thread   = alt;
            n_borrowed = 1'b1;
        end
    end

`ifdef FORMAL
    // F2c (part): the issuer of x+1 never equals the issuer of x, given a valid table.
    // The table validity assumption lives in the core-level harness.
`endif
endmodule
