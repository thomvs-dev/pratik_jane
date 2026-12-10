# Logic analyzer (R7): behaviour contract

The logic analyzer (LA) records the 16-pin input space into a ring buffer in DMEM, on the
emulator's own time base, and can be triggered by a thread's protocol decoder with `TRIG`.
This is the v2 "Logic-analyzer mode" section, written precisely enough that the RTL
(`src/pe_la.v`, wired in `src/pe_core.v`) and the model (`model/pe_la.py`) can be compared
cycle by cycle. Decisions marked **(new)** fill gaps the architecture leaves open; change them
here first.

## What it records

- **Channels:** the 16 input-space pins I0-I15 (docs/ports.md) as they reach the core, after
  the input synchronisers and before FILT **(new)**: the LA shows the wire, not the filtered
  value a thread sees. The synchroniser latency is constant and documented with the pin map.
- **Ticks:** the LA counts ticks of PRE+1 cycles (`LA_CFG.PRE`, 0 = every cycle). The first tick
  is the first cycle after ARM.
- **Words:** each 32-bit DMEM word is one of

  | Kind | [31:16] | [15] | [14:0] |
  |---|---|---|---|
  | event | pins I15-I0 | 0 | dt |
  | marker | [31:24] TRIG tag, [23:18] 0, [17:16] thread | 1 | dt |

  `dt` is the number of ticks since the previous word was written to the FIFO (0 for the
  first word after ARM). Word k of the region is DMEM word `region_base + k`, so the host
  reads it as halfwords 2(base+k) (dt and kind) and 2(base+k)+1 (pins or tag).
- **When an event word is written** (in a cycle where the LA is ARMED or TRIGGERED):
  - the first active cycle after ARM always writes one (the initial pin state, dt 0);
  - **edge mode** (`SAMPLE` = 0): at a tick where `(pins ^ last) & LA_MASK != 0`, where `last` is
    the pins of the previous event word;
  - **sample mode** (`SAMPLE` = 1): at every tick;
  - in both modes, at a tick where dt reaches 0x7FFF (a continuation word, so long quiet periods
    stay decodable: a word with dt 0x7FFF and unchanged pins just adds time).
- **Markers:** `TRIG tag` in EX writes a marker in that cycle (any cycle, not only ticks). A
  marker wins over an event word in the same cycle **(new)**; the edge is then recorded at the
  next tick (with PRE = 0, one cycle late), and in sample mode that one sample is skipped.
  With PRE > 0 a marker's time is rounded down to the tick.

## Region and ring

- `LA_CFG.SZ` gives the region size, 2^SZ words (SZ 0-9, values above 9 mean 9). `LA_BASE`
  gives the base word; its low SZ bits are ignored, so the region is aligned **(new)**.
- Words are written in ring order: index 0, 1, ... 2^SZ - 1, 0, ... `LA_PTR` is the index of the
  next word to be written to DMEM; `WRAP` is set once the ring has been filled. If WRAP is 0 the
  capture is words 0 .. PTR-1; otherwise it is the 2^SZ words starting at PTR.
- The LA writes DMEM, so a thread that loads from the region sees capture data, and a thread
  store into the region can be overwritten. Keep the region out of thread data.

## Triggering and stopping

| State (`LA_CTRL` [1:0]) | Meaning |
|---|---|
| 0 IDLE | after reset; nothing recorded |
| 1 ARMED | recording into the ring, waiting for a trigger |
| 2 TRIGGERED | recording `LA_POST` more words |
| 3 DONE | stopped; words still in the FIFO drain to DMEM (`LA_CTRL` bit 4 PEND) |

- **ARM** (`PCTL LA_ARM`, or `LA_CTRL` bit 0 by a thread or the host): from any state, empties
  the FIFO, clears PTR, TIDX, OVF and WRAP, and goes to ARMED. Words still in the FIFO are lost.
- **Trigger**, only in ARMED: `TRIG tag` from any thread (its marker is the trigger word), a
  match-unit LA action (tag 0x80-0x83 for CAM entries, 0x90-0x93 for lookup results, thread
  field 0; a `TRIG` in the same cycle wins, [match.md](match.md)), or
  FORCE (`LA_CTRL` bit 2 by a thread or the host). The pattern trigger of v2 is not here: the
  match unit's LA-pin source and sequence trigger provide it (v3 section 13) **(new, per the
  v3 cut list)**.
  - `LA_TIDX` = ring index of the trigger word: the marker for TRIG; for FORCE, the index of the
    first word written after the FORCE cycle.
  - `LA_TTIME` = TIME[15:0] of the trigger's cycle (the TRIG's EX cycle, or the cycle of the
    FORCE write).
  - Exactly `LA_POST` more words are written after the trigger word, then the state is DONE.
    POST = 0 stops right after the trigger. Markers from later TRIGs count as POST words.
  - The ring holds 2^SZ words, so the pre-trigger depth is 2^SZ - POST - 1 words. If POST is
    larger than the ring, the trigger word is overwritten.
- **STOP** (`PCTL LA_STOP` or `LA_CTRL` bit 1): ARMED or TRIGGERED -> DONE; IDLE stays IDLE.
- Several commands in the same cycle: ARM wins over STOP, STOP over the trigger **(new)**.
- `TRIG` while IDLE or DONE does nothing. TRIG never blocks and costs one issue like a NOP.

## Memory priority and overflow (F3, SC-16)

- DMEM priority is **owner > LA > host**. The LA writes only in a cycle with no LD or ST in EX;
  a thread is never delayed by the LA (test_la_priority_overflow checks the issue spacing).
- Words wait in a 2-entry FIFO **(new; the v2 text says 4, cut with the port FIFOs)**. A word
  that finds the FIFO full is dropped and sets the sticky `OVF` (`LA_CTRL` bit 2); dt keeps
  counting, so the next word's dt still gives the right time. An edge whose word was dropped is
  retried at the next tick, because `last` did not change.
- The host's DMEM reads and writes wait for a cycle the LA does not use. In sample mode with
  PRE = 0 and no thread memory traffic the LA uses every cycle, so a host DMEM access times out
  with BUSY (SC-9). Stop the LA before reading the capture. The test bench stops it before every
  readback.

## CSRs (0x60-0x67)

Any thread and the host can read and write them. There is no owner **(new)**: the LA cannot
change any thread's timing, so it needs no isolation. 0x68-0x6F read 0.

| Addr | Name | Bits |
|---|---|---|
| 0x60 | LA_CFG | [0] SAMPLE, [4:1] SZ, [15:8] PRE |
| 0x61 | LA_MASK | edge-mode channel mask |
| 0x62 | LA_BASE | [8:0] region base word |
| 0x63 | LA_POST | [9:0] words after the trigger word |
| 0x64 | LA_CTRL | write: [0] ARM, [1] STOP, [2] FORCE. Read: [1:0] state, [2] OVF, [3] WRAP, [4] PEND (FIFO not empty) |
| 0x65 | LA_PTR | [8:0] next ring index written to DMEM (read only) |
| 0x66 | LA_TIDX | [8:0] ring index of the trigger word (read only) |
| 0x67 | LA_TTIME | TIME[15:0] of the trigger (read only) |

All registers reset to 0. Writes act at the end of their cycle. Change CFG, MASK, BASE and POST
only while the LA is IDLE or DONE; a change while recording takes effect at once and the
capture is not meaningful.

## Host flow

1. `WR_CSR` LA_CFG, LA_MASK, LA_BASE, LA_POST; `WR_CSR` LA_CTRL = 1 (or a thread runs `LA_ARM`).
2. A thread's decoder runs `TRIG tag` on the event of interest (or the host writes FORCE).
3. Poll `LA_CTRL` until state = DONE and PEND = 0 (ATTN arrives with the debug unit).
4. Read PTR, WRAP, TIDX, TTIME, then the region with `RD_DMEM`, and convert it to VCD or a
   sigrok session on the host (host software, not on chip).

## Area

`pe_la` is about 20k um2 (yosys, slow corner): 2 x 32 FIFO flops, the configuration and status
registers, and the dt and prescale counters.
