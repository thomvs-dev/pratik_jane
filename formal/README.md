# Formal and structural verification

First pieces of the verification plan (project docs, `verification-plan.md`) sections
4.1 (static checks), 4.6 (formal) and 4.8 (mutation). Run everything with `formal/run.sh`
(add `mutation` for the mutation run). CI: `.github/workflows/verify.yaml`.

Tools: Yosys and SymbiYosys from the `yowasp-yosys` pip package (a native OSS CAD Suite works
too), solver z3, and ABC (`yosys-abc` from the distro Yosys) for the larger harnesses: z3 runs out
of memory on the whole port, while ABC's bmc3/pdr handle it in seconds (core prove ~8 min). `run.sh` points `yosys`/`yosys-smtbmc` at the yowasp builds so a distro Yosys
on `PATH` is not mixed in.

## Status

| ID | What | File | Mode | Result |
|---|---|---|---|---|
| F2b | An eligible owner always gets its entry, never displaced | `sched.sby` | prove (k-induction) | proved, unbounded |
| F2c | No thread issues in two consecutive cycles | `sched.sby` | prove | proved, under the restart assumption below |
| F29 | Borrow guard: a borrowed issue meets every condition; no lost cycle when all hold | `sched.sby` | prove | proved, unbounded |
| — | Idle (EN=0) entries issue nothing; index stays inside LEN; a commit restarts at entry 0 | `sched.sby` | prove | proved |
| F31 (part) | `rst_sync`: async assert in the same instant, release after exactly two clean edges, with rst_n pulses shorter than a clock | `reset.sby` | prove (multiclock) | proved |
| F31 (part) | Every pad output flop resets to 0 through the synchronised reset | `tools/netlist_checks.py` | structural | pass |
| S4 | Every `uo_out`, `uio_out`, `uio_oe` bit comes straight from a flop | `tools/netlist_checks.py` | structural | pass |
| S5, S11 | Every flop has an async reset from `rst_sync`; raw `rst_n` reaches only `rst_sync`; reset never used as data | `tools/netlist_checks.py` | structural | pass (418 flop cells, no waivers) |
| S6 | One clock for every flop and both macros | `tools/netlist_checks.py` | structural | pass |
| S10 | Every async input bit goes straight into a synchroniser first stage, which drives exactly one second-stage flop | `tools/netlist_checks.py` | structural | pass (16 inputs, 19 chains) |
| F5 | FIFOs: count = pushes - pops, order and data kept, never over/underflow, FLUSH empties both; against a shift-register reference queue inside `pe_port.v` | `port.sby`, `core.sby` | prove (abc pdr) | proved unbounded, for the port alone (free inputs under the core's contract) and inside the whole core |
| F8 | CRC: every update of 1..4 bits equals that many steps of the 1-bit reference, every width, polynomial, value, engine | `crc.sby` | bmc (registers start free) | pass, units A and B |
| F13 | Divider phase never falls a period behind (`acc < P`), and P is constant while counting; with the recurrence this gives tick k at `s + ceil(kP/16) - 1` | `port.sby` | bmc depth 30 | pass; pdr did not converge on the 20-bit phase. The X2 oracle test checks the closed form for all 16 fractions |
| F21 | TIME is 0 after reset and counts every cycle | `core.sby` | prove | proved unbounded |
| F2c, SC-11 (core) | Spacing >= 2 with the real RUN/HALT/STEP eligibility; a table commit only while every thread is halted and no STEP is pending | `core.sby` | prove | proved unbounded; the pre-fix RTL fails in 5 cycles |
| M (4.8) | Mutation score of the `pe_sched` properties | `tools/mutate_formal.py` | mcy-style | 297 mutants: 275 covered, 22 equivalent, 0 uncovered (100%) |

Injected bugs that the new properties catch: four FIFO bugs (write slot, missing empty guard, no RX
count decrement, FLUSH not clearing RX), two CRC datapath bugs, the divider tick compare (`>`
for `>=`), and the old table-write rule. All `cover` goals are reached (borrow granted at LEN 8, each borrow refusal reason, spacing 2).
The netlist checker was itself checked with injected bugs (an output through logic, logic in
front of a synchroniser, the reset used as data, an output flop resetting to 1); each was caught.

## Findings

1. **Table commit while a STEP is pending (F2c).** `pe_core` accepted a scheduler CSR write
   when no thread was running, though a STEP could still be pending; the commit restarts the
   table at entry 0. The block-level counterexample (`sby -f sched.sby cex_step`, expected to
   fail) has the thread issue twice in a row. In the core the stepping thread loses its
   eligibility in the cycle it issues, so the double issue was not seen in simulation, but
   the proofs rely on "no thread eligible at a commit". Fixed (Thomas, Dec 11): scheduler
   writes are refused while a STEP is pending, like while a thread runs (SC-11);
   `test_core.test_step_then_table_write` checks it, and `core.sby` proves the rule and
   core-level spacing.
2. **HALT while a thread waits for an edge** (`test/test_halt_wait.py`). An edge latched by the
   WAIT watcher in the last cycles before a HALT writes PTS (with `.ts`), and the HALT then
   disarms the watcher, so the edge is dropped and PTS holds a timestamp of a WAIT that never
   passed. docs/ports.md does not say what HALT does to an armed WAIT; the model does the same as
   the RTL, so lockstep cannot see it. Thomas decided (Dec 8) that the watcher stays armed
   through a HALT ("keep"); fixed in PR #11, and both tests pass.
3. **Host pins have two synchronisers each.** `ui_in[5:7]` (SCK, CS_n, MOSI) go through the host
   interface's own synchroniser and the pin-space one (I13-I15). The two can see an edge one cycle
   apart. That is fine as long as nothing compares or combines them; the checker reports it as
   information.

## Not done yet

F30 (metastability model) needs a `sync2` module in the RTL to swap in formal builds. The
chip-level SMT run of the reset claim did not finish with z3 (the design is large), so that
part is structural. Next: F1/F4 timed ops and F20 pending op over a symbolic table, F6 SPI
loader, F7 pin ownership, F14 fetch buffer, F12 non-interference.
