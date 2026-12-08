# Formal and structural verification

First pieces of the verification plan (project docs, `verification-plan.md`) sections
4.1 (static checks), 4.6 (formal) and 4.8 (mutation). Run everything with `formal/run.sh`
(add `mutation` for the mutation run). CI: `.github/workflows/verify.yaml`.

Tools: Yosys and SymbiYosys from the `yowasp-yosys` pip package (a native OSS CAD Suite works
too), solver z3. `run.sh` points `yosys`/`yosys-smtbmc` at the yowasp builds so a distro Yosys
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
| M (4.8) | Mutation score of the `pe_sched` properties | `tools/mutate_formal.py` | mcy-style | 297 mutants: 275 covered, 22 equivalent, 0 uncovered (100%) |

All `cover` goals are reached (borrow granted at LEN 8, each borrow refusal reason, spacing 2).
The netlist checker was itself checked with injected bugs (an output through logic, logic in
front of a synchroniser, the reset used as data, an output flop resetting to 1); each was caught.

## Findings

1. **Table commit while a STEP is pending (F2c).** `pe_core` accepts a scheduler CSR write when
   no thread is running (`any_run`), but a STEP can still be pending. The commit restarts the
   table at entry 0, and the stepping thread can then issue in two consecutive cycles, which
   breaks the spacing rule the pipeline relies on. Counterexample: `sby -f sched.sby cex_step`
   (expected to fail). Over the SPI host a STEP is served within LEN <= 8 cycles, long before the
   next frame, so it is not reachable from the pins; it is reachable on the core-level host
   interface. Suggested fix: refuse scheduler writes while `step_pend != 0` (like `any_run`).
   The proofs assume a commit only happens with no thread eligible.
2. **HALT while a thread waits for an edge** (`test/test_halt_wait.py`). An edge latched by the
   WAIT watcher in the last cycles before a HALT writes PTS (with `.ts`), and the HALT then
   disarms the watcher, so the edge is dropped and PTS holds a timestamp of a WAIT that never
   passed. docs/ports.md does not say what HALT does to an armed WAIT; the model does the same as
   the RTL, so lockstep cannot see it. Thomas decided (Dec 8) that the watcher stays armed
   through a HALT ("keep"). Both tests now check that and are expected-fail until `pe_port.v`
   and `model/pe_port.py` stop disarming on `!run_i` (a two-line change, tested: all 42 core
   tests pass with it); then set `RTL_DISARMS = False`.
3. **Host pins have two synchronisers each.** `ui_in[5:7]` (SCK, CS_n, MOSI) go through the host
   interface's own synchroniser and the pin-space one (I13-I15). The two can see an edge one cycle
   apart. That is fine as long as nothing compares or combines them; the checker reports it as
   information.

## Not done yet

F30 (metastability model) needs a `sync2` module in the RTL to swap in formal builds. The
chip-level SMT run of the reset claim did not finish with z3 (the design is large), so that
part is structural. Next: F21 (TIME), F5 (FIFOs), F8 (CRC against a 1-bit reference), F13
(fractional divider), F1/F4 timed ops over a symbolic table.
