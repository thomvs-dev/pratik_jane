# Match unit (P2, v3 section 13)

The hybrid match unit has two halves: a 4-entry flop CAM (with a sequence trigger) and a
lookup engine that uses DMEM as a large direct-indexed table. RTL: `src/pe_match.v`, wired in
`src/pe_core.v`. Model: `model/pe_match.py`. Tests: `test/test_match.py`.

Decisions marked **(new)** were made while writing the RTL on 2026-12-08. They are proposals:
change them here first, then in the RTL and the model.

## Ownership

- Owner: `HOWN[7:6]` (HOWN is now 8 bits; see [crc.md](crc.md)). The owner thread and the host
  can read and write the match CSRs 0x80-0x9F. A non-owner thread's access reads 0, writes
  nothing and sets `TSTAT.OWNERR`. It never blocks.
- `MATCH rd, rs` is open to **every** thread: it only returns a result and fires no action.

## CAM

Each entry k (0-3) has `MT_VALk`, `MT_MASKk` (1 = compare this bit) and `MT_CFGk`:

| Bits | Field | Values |
|---|---|---|
| [2:0] | SRC | 0 off, 1-4 port 0-3 RX word, 5 input pins, 6 INSN (MATCH only), 7 off |
| [5:3] | ACT | 0 none, 1 set event flag ARG, 2 LA trigger, 3 none (sequence stage), 4 PSTART event of port ARG[1:0], 5-7 none |
| [8:6] | ARG | flag number or port number |

- **Keys.** Port p's key is the RX word in the cycle its word ends (the value the RX FIFO gets,
  also when the FIFO is full and drops it; EDGE_TS words are not keys). The pins key is the 16
  raw input pins (I0-I15 after the input synchronisers, the same bits the LA records) in every
  cycle; a pins entry hits only when the match **starts** (it matched in this cycle and not in
  the last one). **(new)**
- **Timing.** A key in cycle c is compared in c; the hit is registered at the end of c and the
  action happens in c+1. An event flag is therefore set at the end of c+1 and a `WEV` in RD
  passes from c+2. A PSTART event makes the port begin its START in c+1, so bit 0 is on the
  pin in c+2 (the same as a timed START that fires in c+1).
- **Several hits in one cycle** all act. If more than one wants the LA trigger, the tag is the
  lowest entry's. Flags and PSTART events simply combine.
- **LA trigger.** Tag `0x80 + k` for CAM entry k, `0x90 + r` for a lookup result r. It arms
  the LA trigger exactly like a `TRIG` instruction, and while the LA captures it writes a
  marker word with thread field 0. A `TRIG` in EX in the same cycle wins the marker. **(new)**
- `MT_HIT` [3:0] is set for every registered CAM hit, also when the sequence trigger suppresses
  the action.

## MATCH rd, rs (SYS sub-op 0xF)

Encoding `0000 1111 00 sss ddd`: rd in [2:0], rs in [5:3]; the assembler's `match rd` means
`match rd, rd`. **(new)** In EX, rs is compared with every entry whose SRC is INSN; rd = {hit,
13'b0, index of the lowest hit} and Z = !hit, written like an ALU result (C unchanged). It reads
the CAM as it stands in its EX cycle. INSN entries never fire actions. Each entry has one
comparator, shared by its source and MATCH.

## Sequence trigger

`MT_SEQ`: [0] EN, [2:1] S = stages - 1 (0-3); reads [4:3] the current stage. `MT_SEQTO`:
timeout in cycles, 0 = none. Writing `MT_SEQ` resets the stage to 0 (it wins over an advance in
the same cycle).

- With EN = 1, entries 0..S are the stages. Entry k's hit **advances** the stage (k to k+1) only
  when the stage equals k, and then fires no action. Entry S's hit with stage = S fires entry S's
  own action and returns the stage to 0. Hits of entries 0..S at any other stage do nothing.
  Entries above S act normally. **(new)**
- Timeout: after an advance, the next stage must **hit within SEQTO cycles of the previous
  stage's key** (key cycles d and e: e - d <= SEQTO); otherwise the stage returns to 0.

## DMEM lookup

`MT_LKCFG`: [1:0] port, [3] EN, [4] mode (0 bitmap, 1 2-bit table), [8:5] shift, [12:9] width - 1.
`MT_LKBASE` [9:0] is the table's DMEM halfword address. `MT_LKACT` holds three 5-bit action
slots {ARG[2:0], CODE[1:0]} for results 1-3: code 1 set flag ARG, 2 LA trigger (tag 0x90+r),
3 PSTART event of port ARG[1:0], 0 none.

- Key = `(RX word >> shift)` masked to `width` bits. Only key bits [12:0] are kept (the table
  index uses them and LKSTAT shows [10:0]). **(new)**
- Bitmap: halfword `base + key[12:4]`, bit `key[3:0]`; a 1 gives result 1. 2-bit table:
  halfword `base + key[12:3]`, bits `2*key[2:0] +: 2` give result 0-3. Addresses wrap at 1024.
- One pending key. The unit reads DMEM only in a cycle with no thread load/store in EX and no
  LA write (**owner > LA > lookup > host**): the host waits one more cycle in that case. The
  result is decoded in the cycle after the read and its action fires in that cycle. A key that
  arrives while a lookup is pending or being decoded is dropped and sets `MISSED`.
- Latency: key in c, read in the first free DMEM cycle r >= c+1, action in r+1. With no thread
  loads or stores and the LA off: action at c+2.
- `MT_LKSTAT` (read only): [10:0] last key, [12:11] last result, [13] pending, [14] valid.

## MT_HIT (0x8C)

[3:0] CAM hits, [4] lookup hit (result != 0), [5] MISSED. Sticky; write 1 to clear; a set in
the same cycle wins.

## Port change: PSTART source 2

`PSTART[1:0] = 2` is now **on match event** **(new, replaces "reserved")**: a START with
imm[5] = 1 goes to the pending slot (blocking in RD like a timed START while the slot is full)
and fires in the cycle the match unit's PSTART action for that port happens. It is never LATE.
`STOP` empties the slot as before. Timed `PINS` still use PT.

## CSR map

| Addr | Name | Notes |
|---|---|---|
| 0x80-0x83 | MT_VAL0-3 | entry value |
| 0x84-0x87 | MT_MASK0-3 | care mask |
| 0x88-0x8B | MT_CFG0-3 | [2:0] SRC, [5:3] ACT, [8:6] ARG |
| 0x8C | MT_HIT | W1C, see above |
| 0x8D | MT_SEQ | [0] EN, [2:1] stages - 1, read [4:3] stage |
| 0x8E | MT_SEQTO | 16-bit timeout |
| 0x90 | MT_LKBASE | [9:0] |
| 0x91 | MT_LKCFG | see above |
| 0x92 | MT_LKACT | 3 x {ARG, CODE} |
| 0x93 | MT_LKSTAT | read only |
| 0x8F, 0x94-0x9F | reserved | read 0 |

All reset to 0. Writes land at the end of the CSRW's EX cycle (host: the cycle before its ack).

## Isolation (F12)

The CAM is fully deterministic. The lookup is not cycle-deterministic (it waits for a free DMEM
cycle) but never delays a thread: it only uses cycles no thread uses. Cross-thread effects
(a flag another thread waits on, another port's PSTART) happen only when the owner or the host
configures them.

## Area

yosys (slow corner, flat): pe_match 34.4k um2 (13.3k of it in 272 flops), above the v3 estimate
of 21k. The design total went from 433k to 471k um2.
