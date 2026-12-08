# Debug unit: breakpoints and ATTN sources

v2 lists "one PC breakpoint per thread" and ATTN on a breakpoint or a sticky LATE (README
"Debug features"). This file is the contract for them. RTL: `src/pe_core.v` ("debug unit"),
model: `model/pe_model.py`, tests: `test_core.py test_breakpoints`, `test.py test_attn_debug`.
Decisions marked **(new)** were made on 2026-12-08 and are proposals.

## Breakpoint register (thread register index 10)

`RD_THREAD` / `WR_THREAD` index 10 (host bus `D_REG_RD` / `D_REG_WR`, address 8 + 2):
[15] EN, [9:0] PC. Reset 0. Like the other thread registers, a write is refused (error) while
the thread runs.

## Behaviour **(new)**

- When thread t's instruction at PC == BP_PC is fetched with EN = 1, it never enters RD: it
  has no effect at all (no flags, no port arming, no retire record). The thread halts as if by
  HALT in that cycle (its next issue slot is not used; borrowers may take the freed cycles),
  PC stays at the breakpoint address and BPHIT is set.
- RUN and STEP **step over** a breakpoint once: the thread's first instruction after an
  accepted RUN or STEP ignores the breakpoint. So RUN from a breakpoint runs until the next
  time the thread reaches it, and STEP always executes exactly one instruction.
- BPHIT is sticky and is cleared by an accepted RUN of that thread. It is thread status bit 8
  (`RD_THREAD` index 11) and `STATUS` word 1 bits [15:12] (one per thread).

## ATTN sources

`ATTN_EN` (0x76) is now 5 bits: [0] EVF7, [1] LA done, [2] ILLEGAL/OWNERR (docs/bootrom.md),
[3] any thread's BPHIT, [4] any port's sticky LATE (PSTAT bit 8). The mailbox source of v2 is
not built **(new)**: a thread can raise EVF7 instead.
