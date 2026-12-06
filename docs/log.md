# Design log

## 2026-12-06: first RTL

- Repo scaffolded from `ttihp-verilog-template` (cmos5l) at 8x4, with the SRAM integration from
  `TinyTapeout/ttihp-cmos5l-sram-example` (ExtendPowerStripes step, matched PDN stripes) for two
  512x32 macros. GDS action pinned to `tt-gds-action@ttihp27a`, as that example uses.
- `spec/isa.yaml` + `tools/gen.py` (spec as code). Behaviour decisions in `docs/isa.md`.
- v3 core: programmable slot table, borrowing from halted threads, RD-stage branches and blocks,
  WB->RD bypass, per-thread fetch buffers, events, mailboxes, TIME, CSRs, host bus; host SPI slave.
- Cycle-level model `model/pe_model.py`, assembler v0 `model/pe_asm.py`.
- Tests: lockstep (trace + final state) over random programs and random valid tables, directed
  ISA tests, borrowing guard tests, SPI tests through the IHP SRAM model.
- Bug-injection check: removing the bypass, breaking TSHARE and removing borrow-guard rule 3 were
  each caught. Rule 3 was missed by the random tests at first, which led to `test_borrowing`.
- 66 MHz study: see `docs/timing.md`. Constraint set to 15 ns.
- Found while bringing up the tests: an Icarus-only combinational feedback between the EX block and
  the shifter (it hung the simulator). Fixed by deriving shifter controls with continuous assigns.
