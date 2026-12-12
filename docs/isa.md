# ISA and spec decisions (v3, core subset)

Encodings live in [spec/isa.yaml](../spec/isa.yaml) and are generated into `src/pe_isa.vh` and
`model/pe_consts.py` by `tools/gen.py`. This file records the **behaviour** that the README and the
v3 architecture leave open. The RTL (`src/pe_core.v`) and the model (`model/pe_model.py`) both
implement what is written here, and the lockstep tests compare them.

Decisions marked **(new)** were made while writing the first RTL on 2026-12-06. They are proposals:
change them here first, then in the RTL and the model.

## Pipeline and timing

- IF -> RD -> EX -> MEM/WB. An instruction issued in cycle c is in RD at c+1, EX at c+2, WB at c+3.
- Same-thread spacing is at least 2 (slot-table rule). Next PC, block decisions, WEV test-and-clear
  and SEND test-and-write happen in RD. SEV, CEV, the RECV mailbox clear, GETT and CSR reads happen
  in EX. Event flags: set wins over clear in the same cycle (SC-10).
- WB -> RD bypass on both register read ports (SC-12, hardware bypass kept: STA has the margin).
- TIME counts cycles from reset release. GETT returns TIME[15:0] of its EX cycle. WAITT compares the
  TIME of its RD cycle: it releases when `(TIME - T) mod 2^16` is non-negative as a signed value.
- A blocked instruction does nothing and is retried at the thread's next issue slot.
- HALT takes effect at once: the thread's next issue slot is not used. Its PC is HALT+1, so RUN
  continues after the HALT.

## Flags

| Instruction | Z | C |
|---|---|---|
| ADD | result == 0 | carry out |
| SUB, CMP, CMPI **(new)** | result == 0 | borrow (1 when the first operand is lower, unsigned) |
| AND, OR, XOR, ANDI, NOT | result == 0 | 0 |
| SLL, SRL, SRA and the immediate forms **(new)** | result == 0 | last bit shifted out (0 for a shift of 0) |
| BTST | !bit | unchanged |
| PAR rs | unchanged | parity of rs |
| MATCH rd, rs | 1 on a miss ([match.md](match.md)) | unchanged |
| SENDNB, RECVNB **(new)** | unchanged | 1 on failure, 0 on success |
| everything else (MOV, ADDI, LDI, LDIH, BSET, BCLR, LD, ST, DJNZ, CALL, GETT, blocking SEND/RECV) | unchanged | unchanged |

## Operand details **(new)**

- ALU shifts use `rt[3:0]` (0 to 15). SLLI/SRLI/SRAI use imm6; 16 or more acts as 16 (result 0, or
  all sign bits for SRAI; C is the last bit out).
- CMP rd, rs sets flags from `rd - rs`. CMPI compares rd with the zero-extended imm6.
- ANDI uses the zero-extended imm6. BSET/BCLR/BTST use `imm[3:0]`.
- DJNZ rd, rel9: `rd -= 1`, branch to `PC + sext(rel9)` (relative to the DJNZ itself) if the old
  value was not 1.
- CALL writes PC+1 to r7. JR rs jumps to `rs[9:0]`.
- LD/ST address = `(rs + uimm6) mod 1024` halfwords. Halfword 2k is bits [15:0] of IMEM/DMEM word k.
- CSRR rd, csr / CSRW rs, csr use bits [10:8] for the register.
- MOVG functions 4 to 7 and JMP kinds 2 and 3 are reserved: NOP plus the sticky ILLEGAL bit (SC-3).
- Port instructions (PINS, PCTL, GETTS, SETPT, PUSH, PULL and the NB forms) are implemented since
  R3 and WAIT since R4; their behaviour is in [ports.md](ports.md). `CRC` and `PCTL CRCCLR` are
  implemented since R6 ([crc.md](crc.md)), and so is the line-coding unit ([lcu.md](lcu.md)).
  `TRIG tag` and `PCTL LA_ARM` / `LA_STOP` drive the logic analyzer since R7 ([la.md](la.md));
  they never block.

## CSRs (thread view)

| Addr | Name | Notes |
|---|---|---|
| 0x00 | TID | thread number |
| 0x01 | TSTAT | bit 0 ILLEGAL, bit 1 OWNERR (helper access by a non-owner, R6); write 1 to clear |
| 0x02 | TSHARE | v3 5.2: owned entries, LEN, min gap, max gap |
| 0x04/0x05 | TIME_LO/TIME_HI | |
| 0x08 | EVFLAGS | 8 event flags |
| 0x09 | MBSTAT | mailbox full bits |
| 0x10 to 0x15 | SCHED_CTRL, SCHED_TAB0..3, SCHED_STAT | v3 5.1; threads can only read them |
| 0x20 to 0x2F | port CSRs | [ports.md](ports.md) |
| 0x40 to 0x4F | CRC A and B | [crc.md](crc.md); owner only |
| 0x50 to 0x53 | LCU_CFG, LCU_SBITS, LCU_TPIDL, LCU_STAT | [lcu.md](lcu.md); owner only |
| 0x60 to 0x67 | LA_CFG, LA_MASK, LA_BASE, LA_POST, LA_CTRL, LA_PTR, LA_TIDX, LA_TTIME | [la.md](la.md); any thread and the host |
| 0x80 to 0x93 | MT_VAL0..3, MT_MASK0..3, MT_CFG0..3, MT_HIT, MT_SEQ, MT_SEQTO, MT_LKBASE, MT_LKCFG, MT_LKACT, MT_LKSTAT | [match.md](match.md); owner (HOWN[7:6]) and the host |
| 0x75 | ROMSEL | [0] boot ROM at PC 0-31, reset 1; host-only write while all threads halted ([bootrom.md](bootrom.md)) |
| 0x76 | ATTN_EN | ATTN pin sources: [0] EVF7, [1] LA done, [2] ILLEGAL/OWNERR, [3] breakpoint hit, [4] LATE ([bootrom.md](bootrom.md), [debug.md](debug.md)) |
| 0x70 to 0x74 | PINOWN_LO/HI, ODEN, FILT, HOWN | global pin and helper ownership (HOWN [7:6] = match unit) |
| other | | read 0, writes ignored |

## Scheduler

As v3 sections 2 and 4.1 to 4.2. Implementation notes **(new)**:

- The table is checked continuously; SCHED_STAT shows the first bad entry. RUN is refused for every
  requested thread while the table is invalid, or for a thread that owns no entry and is no ALT
  (SC-15); the refusal is the `run_refused` bit in the thread status.
- A scheduler CSR write while any thread runs, or while a STEP is still pending, is ignored,
  answers with an error, and sets SCHED_ERR = RUNNING until the next accepted write (SC-11).
  The table changes only while every thread is halted (Thomas, 2026-12-11).
- Writing the table restarts the entry index at 0.
- STEP issues one instruction in the thread's next owned entry (SC-14); background threads cannot step.

## Host bus

Host memory access uses only cycles the owner leaves free and gives up after 256 cycles with an
error (SC-9). Register reads use an RD-stage bubble. Register and PC writes are refused while the
thread runs. Host mailbox access waits for a cycle with no SEND/RECV in flight. Mailbox read clears
the full bit and returns an error flag when the mailbox was empty. Thread register index 10 is
the PC breakpoint and index 11 bit 8 is BPHIT ([debug.md](debug.md)).
