# Timed ports (R3): behaviour contract

This is the R3 subset of the v2 "Timed port unit" section (README / architecture v2), written
down precisely enough that the RTL (`src/pe_port.v`) and the model (`model/pe_port.py`) can be
built independently and compared cycle by cycle. Decisions marked **(new)** fill gaps the
architecture leaves open. Change them here first.

R3 implements modes GPIO and SHIFT (asynchronous serial), the TX/RX FIFOs, the fractional bit
divider, the pending timed-op slot and the port timestamp. SYNC_MASTER, SYNC_SLAVE, EDGE_TS,
`WAIT`, PMATCH/PMASK, PCLKPIN, open drain and the pin filters arrive in R4; until then those modes
behave as GPIO, `WAIT` is a NOP and the R4 CSRs read 0.

## Time and cycles

- Cycle `n` is the cycle in which `TIME == n`. A port instruction acts in its **EX** cycle `a`
  (issue + 2). Everything it changes is visible from cycle `a+1`.
- An action "fires in cycle f" when it changes port state at the end of cycle `f`. An untimed
  action fires in its EX cycle. **(new)**
- Pads are flopped (design rule 4): a port output that changes from cycle `f+1` reaches the pad
  in cycle `f+2`. So the pin latency from the firing cycle is **L = 2**. **(new: v2 said L = 1
  before the pad flop was added.)**
- Inputs pass a 2-flop synchroniser in the top level: a pad change in cycle `c` is seen by the
  ports from cycle `c+2`.

## Timed operations and the pending slot

- `SETPT rs` sets the port's armed time `PT = rs` (also CSR `PT`).
- A timed operation is `PINS` with T=1 (SETP, OUTP, SETOE; `INP` ignores T), or `PCTL START_*`
  with imm[5]=1 while `PSTART[1:0] == 1` (start at T).
- On acceptance in EX cycle `a` the port computes `d = (PT - a) mod 2^16`.
  - `0 < d < 2^15`: the operation waits in the pending slot and fires in the cycle with
    `TIME[15:0] == PT` (pad change at `PT + 2`).
  - otherwise (`d == 0`, `d >= 2^15`): it fires in cycle `a+1` and sets LATE.
- One pending slot per port. A timed operation **blocks in RD** while the slot is full
  (T-TIME-04: order kept, nothing lost). The slot is free again from the cycle after it fires.
- PSTART[1:0] = 0 (immediate), 2 (LCU event, R6) and 3 (reserved) make a START with imm[5]=1
  behave as an immediate START in R3. **(new)**

## GPIO

- `POUT` (gout) is the output value and `POE` (goe) the output enable, both indexed by window
  position. `SETP imm8` writes gout[7:0], `SETOE imm8` writes goe[7:0] (bits 15:8 kept), `OUTP rs`
  writes all of gout. **(new)**
- `INP rd` returns the input window (below) in its EX cycle.

## Windows and pins

- `POUTWIN` = {count[8:4], base[3:0]}, `PINWIN` likewise. Count 0 to 16; count > 16 acts as 16.
  The output window base is on a 4-pin boundary: POUTWIN[1:0] are not stored and read 0
  (area trim, Thomas 2026-12-07). The input window base is any value 0-15.
- Output pin `j` (O0-O13) is in port p's output window when `(j - base) mod 16 < count`; it
  then carries window bit `(j - base) mod 16`.
- Output space: O0-O7 = `uio[0:7]`, O8-O13 = `uo[0:5]`. Input space: I0-I7 = `uio_in[0:7]`,
  I8-I12 = `ui[0:4]`, I13-I15 = host SCK, CS_n, MOSI (`ui[5:7]`).
- The input window value is bit `i` = input `(base + i) mod 16` for `i < count`, 0 above.
- Ownership: global CSRs `PINOWN_LO` (O0-O7) and `PINOWN_HI` (O8-O13) hold 2 bits per pin =
  owning port, reset 0. A pin drives the owner's window bit when it is in the owner's window,
  otherwise 0. `uio` pins drive only when the owner's window bit of `goe` is 1 (`uio_oe`);
  `uo[0:5]` are always driven. Any thread (CSRW) or the host can write PINOWN. **(new)**

## SHIFT mode (PMODE[2:0] = 1)

### Divider

- Period `P = PDIV * 16 + PFRAC[3:0]` sixteenths of a cycle; `P < 16` acts as 16.
- A 20-bit phase `acc` (sixteenths). Each counting cycle: `nxt = acc + 16`; if `nxt >= P` the
  cycle **ticks** and `acc = nxt - P`, else `acc = nxt`.
- A transfer that fires in cycle `f` starts counting in cycle `s = f+1` with `acc = 0`, so tick
  `k` happens in cycle `s + ceil(k * P / 16) - 1` and bit `k` (k = 0, 1, ...) is on the port output
  from cycle `s + ceil(k * P / 16)`. That is the divider oracle (X2).

### Shape of a transfer

- `k` = pins per shift (PMODE[5:4]: 1, 2, 4, 8). One tick moves `k` bits. Bits per word
  `n` = imm[4:0] of START (0 or more than 16 means 16). A word takes `ceil(n / k)` ticks. **(new)**
- Bit order: PMODE[3] = 1 is LSB first. TX: the k-bit group on window pins 0..k-1 is `tsr[k-1:0]`
  (LSB first, then `tsr >>= k`) or `tsr[15:16-k]` (MSB first, word left-aligned at load, then
  `tsr <<= k`). RX: LSB first shifts the group in at the top (`rsr = {group, rsr[15:k]}`), the
  pushed word is `rsr >> (16 - n)`; MSB first shifts in at the bottom and pushes `rsr & mask(n)`.
- Frame length `F` = PCOUNT[9:5] words (0 = unlimited). Without autopull/autopush (PMODE[12],
  PMODE[13]) a START moves exactly one word.
- PMODE[14] is the idle level of the k shift pins when no TX is running. PMODE[15] is reserved.
- The other window bits (k and up) always show gout. In GPIO mode all window bits show gout.

### TX (START_TX, and the TX half of START_TXRX)

- Firing in cycle `f`: if the TX FIFO is empty, UNDERFLOW is set and nothing starts. Otherwise
  the word is popped, `tsr` loaded, BUSY set, and bit 0 is on the port output from `f+1`.
- At the tick that ends a word: if more words belong to the frame (autopull and `F == 0` or fewer
  than `F` words sent), the next word is popped and its bit 0 follows without a gap. If the FIFO is
  empty then: `F == 0` ends the transfer cleanly, `F > 0` sets UNDERFLOW and ends it. When the
  transfer ends the shift pins return to the idle level from the next cycle and BUSY clears.

### RX (START_RX, and the RX half of START_TXRX)

- Without resync (PMODE[10] = 0) counting starts at `f+1` like TX and each tick samples the `k`
  input window bits of that cycle.
- With resync (PMODE[10] = 1, START_RX only): the port waits for the first cycle `e` in which
  input window bit 0 differs from the idle level PMODE[14]; then `acc = P >> 1` and counting starts
  in `e+1`, so ticks land in the middle of each bit (the first one samples the start bit). After
  every word the port waits for a new start edge. **(new)**
- Majority-3 (PMODE[9]): the sample is the per-pin majority of the inputs in the tick cycle and
  the two cycles before it.
- At the tick that completes `n` bits the word is pushed to the RX FIFO. A full FIFO drops the new
  word and sets OVERFLOW. With autopush the next word of the frame follows (same rules as TX for
  `F`); otherwise BUSY clears.

### Timestamp

`PTS` is TIME[15:0] of the cycle bit 0 of a transfer starts: `f+1` for TX and RX without
resync, `e` (the start-edge cycle) with resync, updated for every word. `GETTS rd` reads it.

## Instructions

| Instruction | RD (block decision) | EX |
|---|---|---|
| `PUSH rs` / `PUSHNB` | block while the TX FIFO is full (NB: no block, C = 1) | push; NB: C = 0 |
| `PULL rd` / `PULLNB` | block while the RX FIFO is empty (NB: no block, C = 1, rd kept) | pop into rd; NB: C = 0 |
| `PINS` T=0 | - | SETP / OUTP / INP / SETOE |
| `PINS` T=1 | block while the pending slot is full | to the pending slot |
| `PCTL START_*` | block while BUSY or a START is pending; a timed START also blocks while the slot is full | start, or to the pending slot |
| `PCTL STOP` | - | end the transfer (BUSY = 0, shift pins idle) and empty the pending slot |
| `PCTL FLUSH` | - | empty both FIFOs |
| `PCTL SETMODE imm8` | - | PMODE[7:0] = imm8 (CFGERR and ignored while BUSY) |
| `PCTL CLRFLAGS imm8` | - | clear PSTAT[8+i] for each set bit i |
| `PCTL` 6, 7, 8 | - | NOP until R6 / R7 |
| `PCTL` 10-15 | - | NOP + ILLEGAL (SC-3) |
| `SETPT rs` | - | PT = rs |
| `GETTS rd` | - | rd = PTS |

The FIFOs are 2 x 16 (area trim from 4 x 16, Thomas 2026-12-07). A PUSH in EX and a TX pop by the port in the same cycle both happen, and
likewise PULL and an RX push.

## CSRs (own port; 0x20-0x2F)

| Addr | Name | Notes |
|---|---|---|
| 0x20 | PMODE | see above |
| 0x21 | PDIV | 16 bits, reset 1 |
| 0x22 | PFRAC | bits [3:0] |
| 0x23 | POUTWIN | {count[8:4], base[3:2], 2'b00} |
| 0x24 | PINWIN | {count[8:4], base[3:0]} |
| 0x26 | PCOUNT | [4:0] reserved in R3 (bits per word come from START), [9:5] F |
| 0x27 | PSTART | [1:0] start source; [15:4] LCU delay (R6) |
| 0x2A | PTS | read only |
| 0x2B | PSTAT | [2:0] TX level (0-2), [5:3] RX level (0-2), [6] BUSY, [7] PEND, [8] LATE, [9] UNDERFLOW, [10] OVERFLOW, [11] EOP, [12] STUFFERR, [13] TIMEOUT, [14] CFGERR; bits 8-14 sticky, write 1 to clear; set wins over clear |
| 0x2C | POUT | gout |
| 0x2D | POE | goe |
| 0x2E | PIN | input window, read only |
| 0x2F | PT | armed time |

Writes to PMODE, PDIV, PFRAC, POUTWIN, PINWIN, PCOUNT and PSTART while BUSY are ignored and set
CFGERR (SC-8). CSR writes act in EX like any CSRW.
