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
- CI lockstep (seed 2023, LEN-2 table) caught a sim-only bug: CSR reads went through a Verilog
  function, and Icarus does not put module signals read inside a function in the `@(*)` list, so
  TSHARE read stale. Replaced with a plain CSR mux shared by EX and the host (EX has priority).

## 2026-12-06: SRAM harden, PSM short on the VDD!/VDDARRAY! gap

First gds run (0eef6f5) routed fully but OpenROAD.IRDropReport failed: PSM-0069
on VPWR, caused by 34 PSM-0043 "shorts" where the full-height VPWR stripes over
the bit-cell array columns cross the macro's Metal4 OBS strip at local y
39.085-45.205 (the gap between each periphery VDD! column and the VDDARRAY!
column above it). VGND (continuous VSS! columns) was clean.

The real GDS has no Metal4 anywhere in that strip within 0.25 um of any of the
32 split columns (checked by flattening RM_IHPSG13_1P_512x32_c2_bm_bist.gds at
PDK e73adb40 with gdstk). So the short is an artefact of the LEF abstract.
Fix: src/macros/ holds the PDK LEF with the strip notched over each split
column (tools/sram_lef_notch.py), and config.json points MACROS.lef at it. GDS,
lib and Verilog views still come from the PDK. Re-run the notch script if the
PDK version changes.

## 2026-12-07: R3 timed ports

- One `pe_port` per thread (docs/ports.md is the contract). Model `model/pe_port.py` runs in
  lockstep with the RTL; pins are compared every cycle.
- test/test_ports.py holds directed oracle tests written from docs/ports.md (divider for all 16
  fractions, timed distances incl. d = 0, 32767, 32768, timed slot blocking, FIFO frames, RX
  resync + majority, windows/ownership). Six seeded RTL mutations (tick compare, resync phase,
  LATE at d = 0, majority bypass, frame underflow, overflow) are all caught; before these tests
  random lockstep missed four of them because the model shared the same mistakes by construction.
- Host SPI bug found by the UART test: the byte counter saturated at 31, so a WR_IMEM/WR_DMEM
  burst silently stopped writing after 14 words. Now it alternates 30/31 so the parity used for
  streaming stays right; test_memories has a 40-word burst.
- Area (yosys, slow lib, pre-layout): pe_port 49.4k um2 each (4 of them ~198k), pe_core 167k,
  host_spi 21.8k; total std cells 387k um2 (was 160k). Place + resize: 598k um2 incl. macros at
  50% utilisation, slow corner at 18 ns worst +0.92 ns (MET, IMEM enable path).
- Routing: the first R3 gds run failed in detailed routing (GRT: Metal3 115%, total 84.5% vs
  20.6% on main; Metal3 is the only horizontal routing layer on this process). Fixes so far:
  async-reset flops (no tie cell + reset gating per flop), pin-space pin mux (ports rotate their
  own window), GRT_ADJUSTMENT 0.1, and two trims Thomas approved on 2026-12-07: FIFOs 2 x 16 and
  output window base on 4-pin boundaries. yosys (slow lib, flat): 364k -> 320k um2.

## 2026-12-07: R4 port modes

- SYNC_MASTER / SYNC_SLAVE, EDGE_TS, WAIT (edge watcher armed by the first evaluation, level,
  PAT, TO, TS), PCLKPIN/PMATCH/PMASK, ODEN, FILT. Contract: docs/ports.md "R4 additions".
- Tests: test_r4.py (SPI modes 0-3 against a divider/clock oracle with loopback, quad, slave vs
  master full duplex, EDGE_TS, WAIT, open drain, filter); test.py test_spi / test_i2c run
  firmware against independent bus models (cocotbext-spi/i2c could not be installed here).
- Random lockstep caught 7 of 8 seeded R4 mutations; the survivor (watcher not cleared when
  the thread stops running) needs a host-halt test.
- Area (yosys, slow lib, flat): 320k -> 353k um2 (+33k for R4). Routing is parked until the
  end (Thomas 2026-12-07).

## 2026-12-07: R6 part 1, CRC units

- Two CRC units (docs/crc.md): A 16-bit, B 32-bit (v2 planned two 32-bit units; no protocol
  needs two 32-bit CRCs at once). MSB-first and reflected engines, 4 bits per cycle, CRCBUSY
  interlock (v3 3.5), helper ownership HOWN + OWNERR (SC-2), snoop of a port's TX or RX bit
  stream with a SKIP count (USB SYNC/PID).
- Tests (test_crc.py): 11 catalogue CRCs against the published "123456789" check values and a
  textbook Rocksoft-model implementation (USB CRC5/CRC16, CAN CRC15, Ethernet CRC32, BZIP2,
  1-Wire, SD CRC7, XMODEM, CCITT, GSM CRC3, SWD parity); CRCBUSY blocks exactly when n > 4 x
  spacing; ownership isolation; USB CRC16 over a looped-back port gives residue 0xB001; STOP mid
  word feeds exactly the bits on the pin wave; CRC-heavy random lockstep.
- Mutations: 9 seeded RTL mutations (busy threshold, reflected feedback term, MSB-first order,
  non-owner read, OWNERR, SKIP, STOP on TX and RX, last-shift event) are all caught by the
  directed tests. Random lockstep alone caught 5 of them.
- Area (yosys, slow lib, flat): 353k -> 396k um2 (+43k: unit A 13.7k, unit B 23.1k, glue).

## 2026-12-07: R6 part 2, line-coding unit

- One LCU (docs/lcu.md) attached to any port in SHIFT mode with one pin per shift: NRZI, USB
  (NRZI + stuff a 0 after six 1s), CAN (NRZ + stuff after five equal bits, limited to SOF..CRC by
  LCU_SBITS), Manchester TX with TP_IDL and skip-time Manchester RX with SFD hunt; USB EOP
  (SE0 SE0 J) on TX and SE0 detection with a timestamp on RX; complementary D-/TD- output.
- All timing changes are whole stalled ticks, so every symbol lasts one tick and the timing
  checker can count them. PMODE[11] (resync on every edge, RX only) added in the port; with it
  an RX frame stays continuous across words.
- Not built: PSTART source 2 (LCU event + delay); turnaround uses the EOP timestamp in PTS and a
  timed START instead.
- Tests (test_lcu.py): USB, CAN and 10BASE-T TX checked symbol by symbol against encoders
  written from the protocol rules; RX of the same waveforms on a 2-3% different bit clock returns
  the original bytes (USB EOP timestamp and STUFFERR, CAN destuffing, Manchester SFD hunt + EOP);
  CRC snoop over USB TX sees only data bits; LCU random lockstep.
- Mutations: 8 seeded LCU/port bugs caught by the directed tests. One more (EOP extension 2
  instead of 3 ticks) produces an identical wire waveform: only BUSY lasts one tick less.
- Area (yosys, slow lib, flat): 396k -> 413k um2 (LCU 8.7k; each port +2.8k for the stall hooks).

## 2026-12-07: R7, logic analyzer

- Capture engine (docs/la.md): 16 input pins into a DMEM ring of 2^SZ words, edge mode (masked
  changes) or sample mode, prescaler PRE, 32-bit words {pins, dt} with continuation at dt 0x7FFF,
  `TRIG tag` markers {tag, thread}, FORCE, POST count, TIDX/TTIME, OVF/WRAP. Owner > LA > host on
  DMEM through a 2-entry FIFO; a full FIFO drops the word and sets OVF, threads never wait.
- CSRs 0x60-0x67 for threads and the host (no owner; the LA cannot change thread timing), so no
  new host SPI commands. Pattern trigger left to the match unit (v3 section 13).
- Tests (test_la.py): edge capture rebuilt from the stimulus (exact dt, masked-only changes not
  recorded); sample + TRIG + POST + ring contents, TIDX, TTIME against an oracle; FORCE with
  WRAP exactly at the ring size; four threads storing in nearly every cycle keep their issue
  spacing while the LA sets OVF; LA-heavy random lockstep over random tables. The bench now
  stops the LA before every readback and compares the LA CSRs.
- Mutations: 10 seeded LA bugs (dt step, mask, prescale, POST count, TIDX, DMEM priority,
  marker thread, WRAP, TTIME, first-word dt) are all caught by the directed tests.
- Area (yosys, slow lib, flat): 413k -> 433k um2 (pe_la 20.2k).

## 2026-12-07: R5, boot ROM and ATTN

- Boot ROM (docs/bootrom.md): 32 instructions from fw/bootrom.s, generated into src/pe_bootrom.vh
  by tools/gen_rom.py (CI checks it). Fetch-mapped at PC 0-31 while ROMSEL = 1 (reset value);
  ROM fetches use no IMEM cycle. ROMSEL is CSR 0x75, host-only, refused while a thread runs.
  The program: T0 UART TX sends "PE\n" and echoes; T1 UART RX forwards frames by mailbox.
  No loads or stores, so it runs with dead SRAM.
- ATTN pin wired: ATTN_EN (0x76) selects EVF7, LA done, ILLEGAL/OWNERR.
- Tests: test.py test_bootrom_uart (no SRAM writes, cocotbext-uart checks "PE\n" and an echo,
  ROMSEL refused while running, ROMSEL = 0 returns PC 0 to IMEM); test_attn; core-level ROM
  lockstep with O0 looped to I8 and the wave decoded as 8N1. The bench clears ROMSEL at start.
- Area: unchanged within noise (433k um2): the ROM is a few hundred gates.

## 2026-12-08: P2, hybrid match unit

- Match unit (docs/match.md): 4-entry CAM {value, care mask, source, action} on the port 0-3
  RX words, the 16 input pins (rising match) or MATCH; actions set an event flag, trigger the
  LA (tag 0x80+entry) or fire a port's START (new PSTART source 2, "on match event").
  Hit registered at the end of the key cycle, action in the next cycle. Sequence trigger over
  entries 0..S with a per-stage timeout. DMEM lookup: a port's RX word (shift, width) indexes a
  bitmap or a 2-bit table; one pending key, MISSED; DMEM priority owner > LA > lookup > host.
- `MATCH rd, rs` (rs in [5:3]) for every thread: rd = {hit, 0, index}, Z = miss. Owner of the
  CSRs (0x80-0x93) is HOWN[7:6]; HOWN is 8 bits now. `HAS_MATCH = 0` keeps SC-17 behaviour.
- Tests (test_match.py): MATCH priority/masks/Z from owner and non-owner plus OWNERR; pins
  rising-match flag with exact WEV wake cycle; 3-stage sequence with the timeout boundary
  (gap 30 fires, 31 does not) and out-of-order keys; lookup bitmap and 2-bit with flags, the
  LA marker 0x92 and LKSTAT; four threads storing in every cycle keep their spacing while the
  lookup waits and sets MISSED; PSTART event with TX bit 0 on the pin at key + 2. Random
  lockstep with a match-heavy generator (CAM, pins, MATCH, sequence, lookups, PSTART events);
  the port lockstep also mixes in match operations and the bench compares the match CSRs.
- Mutations: 12 RTL bugs caught; 6 spec-level bugs put into both RTL and model (level instead
  of rising, timeout off by one, highest index wins, 2-bit index, lookup ignoring the owner,
  event start a cycle late) caught by the directed oracles.
- Area (yosys, slow lib, flat): 433k -> 471k um2 (pe_match 34.4k: 272 flops = 13.3k, CSR read
  mux ~3.4k, lookup key path ~4k). Above the v3 estimate of 21k.

## 2026-12-08: debug unit (breakpoints, ATTN)

- One PC breakpoint per thread (thread register 10: [15] EN, [9:0] PC), docs/debug.md. The
  instruction at the breakpoint never enters RD; the thread halts with PC at it and BPHIT set.
  RUN and STEP step over it once. BPHIT is status bit 8 and STATUS word 1 [15:12].
- ATTN_EN gains [3] BPHIT and [4] any port's LATE.
- Tests: test_breakpoints (halt before the instruction, RUN/STEP over it, disable, the other
  thread's issue cycles unchanged, lockstep) and test_attn_debug at top level over SPI.
- 2026-12-08 (Thomas's decision, verification finding 2): HALT no longer disarms a port's WAIT
  edge watcher; an edge latched while halted passes the WAIT after RUN (docs/ports.md "WAIT").
