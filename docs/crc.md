# CRC units (R6): behaviour contract

Two programmable CRC units, **A** (unit 0) and **B** (unit 1), shared by all threads. This is
the R6 part of the v2 "Helpers" section and v3 section 3.5 (CRCBUSY), written precisely enough
that the RTL (`src/pe_crc.v`, wired in `src/pe_core.v`) and the model (`model/pe_crc.py`) can be
built independently and compared cycle by cycle. Decisions marked **(new)** fill gaps the
architecture leaves open; change them here first.

## Size **(new)**

- Unit A holds up to 16 bits (USB CRC5/CRC16, CAN CRC15, 1-Wire CRC8, SD CRC7/CRC16, parity).
- Unit B holds up to 32 bits (Ethernet CRC32, plus everything A does).
- A width above the unit's size acts as the unit's size. A's POLY_HI and VAL_HI read 0 and
  ignore writes. (Area: v2 planned two 32-bit units; no protocol needs two 32-bit CRCs at once.)

## Register model

Each unit has `VAL` (the CRC register), `POLY`, and `CFG` (all reset to 0):

| CFG bits | Field | Meaning |
|---|---|---|
| [4:0] | W-1 | width `w` = 1..32 (clamped to the unit size) |
| [5] | REFL | 0: MSB-first engine (shift left). 1: reflected engine (shift right) |
| [6] | ONES | CRCCLR loads all ones (`2^w - 1`) instead of 0 |
| [7] | SNOOP | feed from a port's bit stream instead of instructions |
| [8] | SNTX | snoop the TX stream (1) or the RX stream (0) |
| [10:9] | PORT | snooped port |
| [15:11] | SKIP | snooped bits ignored after each CRCCLR (0-31) |

Let `mask = 2^w - 1` and `pm = POLY & mask`. One input bit `b` is processed as (VAL is first
taken as `VAL & mask`, so bits at and above `w` read as 0 and are cleared by the first bit):

- MSB-first engine: `fb = b ^ VAL[w-1]`; `VAL = ((VAL << 1) ^ (fb ? pm : 0)) & mask`.
- Reflected engine: `fb = b ^ VAL[0]`; `VAL = (VAL >> 1) ^ (fb ? pm : 0)`.

POLY is written in the engine's own bit order: normal for the MSB-first engine (CAN 0x4599,
CRC32 0x04C11DB7), bit-reversed within `w` for the reflected engine (USB CRC16 0xA001, USB CRC5
0x14, CRC32 0xEDB88320, 1-Wire 0x8C). With the reflected engine VAL is already in wire order
(bit 0 is sent first), so there is no separate refin/refout. There is no XOR-out register
**(new)**: firmware applies it (`NOT`, or `XOR` with a constant; USB and Ethernet invert).
Other init values are written to VAL directly.

The rate is 4 bits per cycle (v2), so a feed of `n` bits takes `ceil(n / 4)` cycles.

## Ownership (SC-2)

- Global CSR `HOWN` (0x74): [1:0] owner of A, [3:2] owner of B, [5:4] owner of the LCU (R6),
  [7:6] owner of the match unit (P2, [match.md](match.md)). Reset 0 (thread 0 owns everything). Any thread (CSRW) or the host can write it,
  the same trust model as PINOWN.
- A thread operation on a unit it does not own (CRC instruction, CRCCLR, CSR read or write of
  the unit's CSRs) does nothing, never blocks, reads 0, and sets the thread's sticky `OWNERR`
  (TSTAT bit 1, write 1 to clear) in its EX cycle. So a non-owner can never be delayed by, or
  learn anything from, another thread's unit.
- Host CSR access ignores ownership.

## Instruction feed

`CRC u, rs, n, order` (opcode 0xF): [11] unit, [10:8] rs, [7:4] n-1, [3] MSB-first.
Bits [2:0] are ignored.

- Bit order: LSB-first feeds `rs[0], rs[1], ..., rs[n-1]`; MSB-first feeds
  `rs[n-1], ..., rs[0]`.
- The unit takes the first `min(n, 4)` bits in the instruction's EX cycle `a`, then 4 bits per
  cycle in `a+1, a+2, ...`, so the last bits are processed in `a + ceil(n/4) - 1`. VAL shows
  the result from the cycle after.
- With SNOOP = 1 the instruction does nothing **(new)**.

## CRCBUSY (v3 3.5, SC-13)

The unit is **busy in cycle x** if bits of an instruction feed are still waiting to be processed
in cycle x. An owner's CRC instruction, `CRCCLR u`, or CSR read/write of unit u blocks in RD
(reason `CRCBUSY`, 6) if the unit will still be busy in the instruction's EX cycle, i.e. if more
than 4 bits are left at the start of the RD cycle. At the minimum spacing of 2 that happens only
after a feed of more than 8 bits, and the stall is fixed by `n` and the gap (the timing checker
adds it exactly). Reads of other CSRs (TSTAT, HOWN) never block.

## Snoop

- With SNOOP = 1 the unit is fed one bit per **port bit event** of port PORT:
  - TX (SNTX = 1): every cycle in which the port puts a new group on its shift pins (the first
    group of a word when the word is loaded, and every later shift); the bit is the new value of
    window bit 0 (the bit on the wire from the next cycle).
  - RX (SNTX = 0): every RX sample (`samp_ev` in SHIFT, SYNC_MASTER and SYNC_SLAVE); the bit is
    the sampled window bit 0 (after majority-3 if enabled).
  - No event happens in a cycle in which the port executes STOP.
- Only window bit 0 is fed, so snooping is meant for 1-pin shifting **(new)**.
- A port event in cycle x is processed by the unit in cycle x+1 (the event is registered first,
  to keep the port divider off the CRC path) **(new)**. VAL shows it from x+2.
- After CRCCLR the first SKIP events are counted and ignored (USB: skip SYNC and PID) **(new)**.

## CRCCLR and CSR writes

- `PCTL CRCCLR imm` (action 6): unit = imm[0]. VAL = ONES ? mask : 0, the skip counter = SKIP,
  and any snoop bit of that cycle is dropped.
- CSR writes act in EX. A write to any of the unit's CSRs drops a snoop bit of the same cycle.
  Host writes also drop an instruction feed in progress **(new)**.
- Priority inside one cycle: CSR write or CRCCLR, then instruction feed, then remaining feed
  bits, then a snoop bit. Instruction feeds cannot overlap (CRCBUSY), and snoop and instruction
  feeds exclude each other through SNOOP.

## CSRs (global; 0x40-0x47 unit A, 0x48-0x4F unit B)

| Offset | Name | Notes |
|---|---|---|
| +0 | CCFG | above |
| +1 | CPOLY_LO | POLY[15:0] |
| +2 | CPOLY_HI | POLY[31:16] (B only) |
| +3 | CVAL_LO | VAL[15:0], read/write |
| +4 | CVAL_HI | VAL[31:16] (B only) |
| +5..+7 | | read 0 |

`HOWN` is at 0x74. TSTAT (0x01) gains bit 1 `OWNERR`.

## Example configurations

| Protocol | Unit | CFG | POLY | Init | After the data |
|---|---|---|---|---|---|
| USB CRC5 (tokens) | A | w=5, REFL, ONES | 0x14 | 0x1F | send `VAL ^ 0x1F` LSB first |
| USB CRC16 (data) | A or B | w=16, REFL, ONES | 0xA001 | 0xFFFF | send `~VAL`; RX residue over data+CRC is 0xB001 |
| CAN CRC15 | A | w=15 | 0x4599 | 0 | send VAL MSB first |
| Ethernet CRC32 | B | w=32, REFL, ONES | 0xEDB88320 | all ones | send `~VAL` LSB first |
| 1-Wire CRC8 | A | w=8, REFL | 0x8C | 0 | VAL |
| SD CRC7 | A | w=7 | 0x09 | 0 | VAL |
| SWD parity | A | w=1 | 0x1 | 0 | VAL = parity |
