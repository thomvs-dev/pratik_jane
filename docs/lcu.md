# Line-coding unit (R6): behaviour contract

One shared line-coding unit (LCU) sits between one port's shift engine and its pins: NRZI,
bit stuffing and SE0/EOP for USB, NRZ with bit stuffing for CAN, and Manchester encode and
skip-time decode for 10BASE-T. This is the v2 "LCU" section, written precisely enough that the
RTL (`src/pe_lcu.v`, wired in `src/pe_core.v` and `src/pe_port.v`) and the model
(`model/pe_lcu.py`) can be compared cycle by cycle. Decisions marked **(new)** fill gaps the
architecture leaves open; change them here first.

## Attaching

- `LCU_CFG.PORT` selects the attached port p. The LCU is **on** when `LCU_CFG.MODE` is 1-4 and
  port p is in SHIFT mode with 1 pin per shift (PMODE[2:0] = 1, PMODE[5:4] = 0). Otherwise it
  does nothing and port p behaves as in docs/ports.md.
- The LCU works on window bit 0 of port p (the data line). With `DIFF` it also drives window
  bit 1 as the complementary line (USB D-, 10BASE-T TD-) and reads window bit 1 for SE0.
- Ownership: `HOWN[5:4]` (docs/crc.md). A non-owner thread's LCU CSR access does nothing, reads
  0 and sets OWNERR. LCU CSRs never block. The attached port may belong to another thread.
- The CRC snoop (docs/crc.md) sees the data bits, before coding on TX and after decoding on RX:
  stuff bits, EOP and Manchester half-bits are not fed.

## CSRs (0x50-0x53)

| Addr | Name | Bits |
|---|---|---|
| 0x50 | LCU_CFG | [2:0] MODE: 0 off, 1 NRZI, 2 USB (NRZI, stuff a 0 after RUN ones), 3 CAN (NRZ, stuff the complement after RUN equal bits), 4 Manchester, 5-7 off; [3] EOP; [5:4] PORT; [6] DIFF; [7] SYNC (Manchester RX hunts for `11`); [10:8] RUN (0 = no stuffing); [15:11] SKIP (Manchester RX, cycles) |
| 0x51 | LCU_SBITS | stuffing covers the first SBITS data bits of a transfer, plus the check after the last one (CAN: SOF to CRC); 0 = the whole transfer. [7:0] |
| 0x52 | LCU_TPIDL | [3:0] Manchester TX end extension, in ticks (half bits) |
| 0x53 | LCU_STAT | read only: [0] SE0 now (window bits 0 and 1 both 0 on the attached port), [1] SYNC found, [2] TX end extension running |

The attached port's PSTAT gets the LCU flags: [11] EOP and [12] STUFFERR, sticky, write 1 to
clear, also cleared by `CLRFLAGS` imm bits 3 and 4. All LCU registers reset to 0; writes act at
the end of their EX cycle at any time **(new)**.

## The stall

The LCU changes timing only by **stalling** a tick of port p: in a stalled tick the divider
phase advances as usual but nothing else happens (no shift, no sample, no bit count, no word
end, no TX snoop or RX snoop event). Stuff bits, the second Manchester half-bit and the TX end
extension each take one stalled tick, so every symbol on the wire lasts exactly one tick period
and the timing checker can count them.

## TX (port p `tx` active, or a START_TX/TXRX firing)

State: line level `lvl`, run counter `run`, last bit `lastb`, data bit counter `dcnt` (saturates
at 255), Manchester half flag `half` and current bit `cur`, end extension counter `ext`.

- **Send bit d** (a data bit or, for CAN, a stuff bit): MODE 1/2: `lvl ^= !d` (NRZI: 0 toggles);
  MODE 2 also `run = d ? run + 1 : 0`. MODE 3: `lvl = d`; `run = (first bit or d != lastb) ? 1 :
  run + 1`; `lastb = d`. MODE 4: `cur = d`, `half = 1`. Data bits (not stuff bits) add 1 to
  `dcnt`.
- **Start:** in the cycle a TX transfer starts (port loads its first word) the state resets
  (`lvl` = the idle level PMODE[14], `run = dcnt = ext = 0`) and the first data bit is sent.
- **Every tick while TX is active**, in priority order:
  1. MODE 4 with `half = 1`: stall; `half = 0` (second half-bit).
  2. Stuffing on (MODE 2 or 3, RUN != 0, SBITS = 0 or `dcnt <= SBITS`) and `run == RUN`: stall
     and send a stuff bit: MODE 2 a 0 (`lvl ^= 1`, `run = 0`), MODE 3 `!lastb`.
  3. The transfer would end at this tick (last word done, no next word) and EOP = 1 and
     (MODE 1/2 and `ext < 3`, or MODE 4 and `ext < TPIDL`): stall; `ext += 1`.
  4. Otherwise the tick goes through; if the port puts a new data bit on the wire, it is sent.
- **Pins while TX is active:** MODE 1-3: `ext` = 1 or 2: SE0 (bit 0 = 0, bit 1 = 0); `ext = 3`:
  J (bit 0 = idle level, bit 1 = its complement); otherwise bit 0 = `lvl`, bit 1 = `!lvl`.
  MODE 4: `ext > 0`: bit 0 = 1, bit 1 = 0 (TP_IDL); otherwise bit 0 = `half ? !cur : cur`
  (IEEE 802.3: a 1 is low then high), bit 1 = its complement.
- **Pins while TX is idle:** bit 0 = idle level; bit 1 = its complement (MODE 1-3: J) or the idle
  level itself (MODE 4: both lines equal). Bit 1 is the LCU's only with DIFF = 1; without DIFF it
  shows the port's normal window bit 1.

So USB sends a packet with NRZI and stuffing, and with EOP = 1 adds SE0, SE0, J (three stalled
ticks) before the transfer ends. CAN sends SOF..CRC with stuffing (SBITS = that length) and the
rest unstuffed in the same transfer. 10BASE-T runs the port divider at the half-bit rate.

## RX (port p `rx` active)

Resync on every edge **(new in R6, PMODE[11])**: in SHIFT mode, while RX is active and TX is
not, a cycle in which input window bit 0 differs from the previous cycle sets the divider phase
to `P >> 1` (a tick in that cycle still happens). This holds with or without the LCU. With
PMODE[11] the RX frame also stays continuous across words: the port does not wait for a new
start edge after each word, even with PMODE[10] (that wait is for UART).

MODE 1-3 use the port's ticks. At each tick, with `s` = window bit 0 sample and `s1` = window
bit 1 sample (after majority-3 if enabled):

1. EOP = 1, DIFF = 1, MODE 1/2, `s = s1 = 0` (SE0): **EOP**: stall; the transfer ends (bits
   of an unfinished word are dropped), PSTAT.EOP is set and PTS = TIME of this cycle.
2. RX only (no TX in the transfer): decode `d` = (MODE 1/2) `s == prv` (NRZI), (MODE 3) `s`.
   With stuffing on (as for TX, counting received data bits `rcnt`) and `rrun == RUN`: this is
   a stuff bit: stall; STUFFERR if `d != 0` (MODE 2) or `d == rlast` (MODE 3); the run restarts
   (MODE 2: 0; MODE 3: 1 with `rlast = d`). Otherwise `d` is the data bit shifted into the port.
3. TXRX: `d` is decoded the same way and stuffing follows the TX side (its stalls drop the
   matching samples); there is no RX stuff check or EOP.

`prv` (last line level) is updated at every tick, stalled or not. While RX is idle the RX state
resets (`prv` = idle level, counters 0).

MODE 4 (Manchester skip-time decode, RX only): the port's own ticks are not used; the LCU makes
the RX ticks. Every cycle, with `w` = input window bit 0 and `e` = (`w` differs from the previous
cycle):

- While the skip counter is non-zero it counts down and edges are ignored.
- Otherwise an edge is a mid-bit transition: the bit is `w` (rising = 1), the skip counter is
  set to SKIP and the idle counter to 0. With SYNC = 1 the bits are dropped until two
  consecutive 1s have been seen (the end of the 802.3 SFD; LCU_STAT.SYNC is set); after that,
  and always with SYNC = 0, the bit is an RX tick of the port with that value.
- The idle counter counts cycles without an accepted edge (saturating at 63). With EOP = 1, after
  the first accepted edge, a cycle that starts with the idle counter at `2 * SKIP` or more is an
  **EOP**: the transfer ends as above.

## Decisions **(new)**

- Turnaround (USB response, CAN ACK slot) uses the EOP timestamp in PTS and a timed START at
  `PTS + delay`, so PSTART source 2 ("LCU event + delay") stays reserved and acts as an
  immediate start. The response time is then fixed by firmware and checkable, without a second
  start path in every port.
- Unfinished words at EOP are dropped: use 8-bit words for USB and Ethernet RX.
- CAN arbitration and the ACK slot use START_TXRX. Resync is off while TX is active, so a
  transmitter does not resync on its own edges.
