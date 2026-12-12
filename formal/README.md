# Formal and structural verification

First pieces of the verification plan (project docs, `verification-plan.md`) sections
4.1 (static checks), 4.6 (formal) and 4.8 (mutation). Run everything with `formal/run.sh`
(add `mutation` for the mutation run). CI: `.github/workflows/verify.yaml`.

Tools: Yosys and SymbiYosys from the `yowasp-yosys` pip package (a native OSS CAD Suite works
too), solver z3, and ABC (`yosys-abc` from the distro Yosys) for the larger harnesses: z3 runs out
of memory on the whole port, while ABC's bmc3/pdr handle it in seconds (core proofs 10 to 25 min each). `run.sh` points `yosys`/`yosys-smtbmc` at the yowasp builds so a distro Yosys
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
| F8 | CRC: every update of 1..4 bits equals that many steps of the 1-bit reference, every width, polynomial, value, engine; and every CRC instruction of 1..16 bits hands all its bits to those updates in order, each once | `crc.sby` | bmc depth 6 from an unconstrained state | complete (both checks look at most 4 cycles back and the start state is free, so every reachable state is covered); units A and B |
| F13 | Divider phase never falls a period behind (`acc < P`), and P is constant while counting; with the recurrence this gives tick k at `s + ceil(kP/16) - 1` | `port.sby` (`bmc`, `prove_div`) | bmc depth 30; pdr on the divider alone | pass (bmc); pdr did not converge, also on the divider alone (40 min). The X2 oracle test checks the closed form for all 16 fractions |
| F1 | Timed SETP/OUTP/SETOE/START: accepted with `0 < T - a < 2^15` it fires exactly in the cycle where TIME = T (so in `a + (T - a)`), otherwise in `a + 1` with LATE; the value lands in the next cycle; the output registers do not move otherwise; LATE is set exactly in the late case (recomputed from the spec), sticky until written 1, set wins | `port.sby`, `core.sby` | prove (abc pdr) | proved unbounded, for the port and inside the core (`prove_timed`) with a host-written (symbolic) table |
| F20 | One pending slot: every accepted timed op leaves it exactly once (fired or STOPped); in the core a timed op is never accepted over a pending one | `core.sby` | prove | found finding 4; proved unbounded after the fix (`prove_timed`) |
| F4 | WAITT passes in RD iff `TIME - T >= 0` (signed, across the wrap); while blocked the PC stays on it, its next RD is the same WAITT and nothing of the thread reaches EX | `core.sby` | prove | proved unbounded (`prove_waitt`); a mutant that lets blocked SYS ops advance the PC fails |
| F6 | SPI loader: every write request (WR_IMEM/DMEM with auto-increment, WR_CSR, WR_THREAD, SET_PC) is the one a reference decoder on the raw pins predicts, with the right command, thread, address and data, within 10 cycles; nothing from partial frames or with CS high; SCK <= clk/8 | `spi.sby` | prove (abc pdr, with catch-up invariants in `host_spi.v`) | proved unbounded |
| F7 | Every pin shows exactly its owner port's bit (PINOWN); an ODEN pin never drives 1; a port's pin outputs hold unless it is commanded (its thread's EX or a CSR write), a pending op fires, or a transfer/LCU is active | `core.sby`, `port.sby` | prove | proved unbounded (port: `port.sby prove`; core: `core.sby prove`) |
| F14 | Instruction buffer coherence: every instruction fetched from an IMEM word reaches RD with that word's value at fetch time (symbolic word, shadow memory); no buffered copy survives an IMEM write | `core.sby` | prove | bmc depth 24 passes; removing the buffer invalidate fails. pdr did not converge (35 min), also with a buffer invariant |
| F12 (sched) | Self-composition: two schedulers on the same symbolic table; a thread with the same eligibility issues in exactly the same cycles whatever the other threads do (ALT threads: owners' halt state also the same) | `sched.sby` task `ni` | prove (k-induction) | proved unbounded; a mutant that lets an ALT take an eligible owner's cycle fails |
| F21 | TIME is 0 after reset and counts every cycle | `core.sby` | prove | proved unbounded |
| F2c, SC-11 (core) | Spacing >= 2 with the real RUN/HALT/STEP eligibility; a table commit only while every thread is halted and no STEP is pending | `core.sby` | prove | proved unbounded; the pre-fix RTL fails in 5 cycles |
| M (4.8) | Mutation score of the `pe_sched` properties | `tools/mutate_formal.py` | mcy-style | 297 mutants: 275 covered, 22 equivalent, 0 uncovered (100%) |

Round 3 injected bugs that fail: timed op firing one cycle late, LATE not set, `T == a` treated as on time, blocked SYS ops advancing the PC, no fetch-buffer invalidate on an IMEM write, two CRC feed-order bugs (wrong shift, wrong remaining count), an ALT taking an eligible owner's cycle, and in the SPI loader a swapped data byte and a byte count not cleared by CS.

Injected bugs that the earlier properties catch: four FIFO bugs (write slot, missing empty guard, no RX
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

4. **PSTART write between a START's RD and EX (F20).** RD decided whether a START blocks on the
   pending slot from PSTART, and EX read PSTART again to decide whether the START is timed. A
   host PSTART write landing in between turned an immediate START into a timed one, which
   replaced a pending timed SETP: the SETP was lost. Thomas chose (Dec 12) to decide it once,
   in RD: the core passes RD's choice to the port (`pctl_t`), and the model does the same.
   `test_core.test_pstart_race` fails on the old RTL (delay 22) and passes now.

## Not done yet

F30 (metastability model) needs a `sync2` module in the RTL to swap in formal builds. The
chip-level SMT run of the reset claim did not finish with z3 (the design is large), so that
part is structural. F12 at core level (two whole cores, thread t's code, data and pins the
same, everything else free) is not built yet: a single core's proof already takes about 10
minutes, so it needs a cut-down core or a state-equivalence start instead of a reset sequence.
Next: F12 core level, F3, F22, F30, coverage.
