# Can we constrain at 66 MHz? (2026-12-06)

**Answer: yes, at the typical corner. `src/config.json` now uses `CLOCK_PERIOD` 15 ns (66.7 MHz).**
The chip still runs at 48 MHz (USB-LS) and 40 MHz (10BASE-T). The tighter constraint buys margin
at those clocks, which matters because Tiny Tapeout signs off at the typical corner only.

## How it was measured

`synth/sta.sh <period> <typ|slow>` synthesises the current RTL (core, scheduler, host SPI, both
SRAM macros as timing models) with Yosys and the IHP CMOS5L libraries, then runs a quick OpenROAD
flow: 8x4 floorplan, SRAMs fixed along the bottom edge, global placement, resizer buffering and
timing repair, and STA with placement parasitics. There is no clock tree and no detailed routing,
so this is an estimate. The real answer comes from the `gds` workflow (LibreLane) on every push.

| Corner | Period | Worst slack | Notes |
|---|---|---|---|
| typ 1.20 V 25 C | 15 ns | **+4.76 ns** | worst path 10.2 ns: DMEM DOUT, load align, bypass, RD decisions |
| typ | 12.5 ns (80 MHz) | +2.26 ns | |
| slow 1.08 V 125 C | 20 ns (50 MHz) | +3.79 ns | |
| slow | 15 ns | -0.21 ns | 66 MHz does not hold at the slow corner |

Pre-layout logic area: about 160K um2 of standard cells (1,322 flops) plus two 79.7K um2 macros,
about 28% of the 8x4 die. That was the core alone; with the ports, CRC, LCU, LA and match unit
the yosys estimate is 471K um2 of standard cells (2026-12-08, docs/log.md).

## What this means

- The v3 estimate of a 10 to 12 ns longest stage holds: the measured worst path is 10.2 ns at typ,
  and it is the load -> bypass -> RD-stage path that v3 section 3.3 predicted.
- 15 ns at typ is comfortable now. It will get tighter as the ports and helpers fill the die and
  routing gets longer. The S9 report should be re-run per PR. If slack at 15 ns drops below about
  1 ns after R4, go back to 20 ns rather than fight it: nothing in the protocol plan needs more
  than 48 MHz.
- The slow corner does not close at 66 MHz, so a 64 or 80 MHz demo is a typical-silicon claim
  only. Tiny Tapeout has confirmed that 60 MHz is acceptable and measured the demo board clock at
  60 MHz (Jane Street FAQ); above that, pads and the board are unverified.
- Pads are unchanged by this: protocol pin rates stay at 12 Mb/s or less.

## Post-route result (LibreLane harden, 2026-12-06)

First full harden at 15 ns (commit 0e343bb, post-PnR STA):

| Corner | Setup WNS @ 15 ns | Violating paths | Hold WNS |
|---|---|---|---|
| typ 1.20 V 25 C | **+4.55 ns** | 0 | +0.29 |
| slow 1.08 V 125 C | **-1.65 ns** (TNS -27.1) | 28 | +0.62 |
| fast 1.32 V -40 C | +8.09 ns | 0 | +0.11 |

Worst slow path: `u_dmem` A_CLK to A_DOUT is 6.85 ns on its own (slow lib), then load
align, WB->RD bypass, RD next-PC and the fetch address mux into `u_imem`'s address pins.
So the real limits are about 95 MHz typical and about 60 MHz worst case. 66 MHz is fine on a
room-temperature demo board but does not sign off at the slow corner.

At 17 ns the slow corner still missed by 0.36 ns (7 paths, typ +6.26 ns), because the
resizer works less hard on a looser target. `CLOCK_PERIOD` is now 18 ns (55.6 MHz), so the
flow signs off at every corner. 66 MHz at all corners
needs this path cut, for example by not letting a just-loaded value feed RD's next-PC/fetch
address in the same cycle. That costs a cycle on load-then-branch and would be done in R4.
