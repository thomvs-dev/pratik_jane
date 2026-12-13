# Why a trading firm would want this chip (draft for the write-up)

Jane Street's own words in the competition post: protocol emulators are "a useful tool for
hardware debugging and reverse engineering, which is a good part of what we do", and their
hardware team builds FPGAs and ASICs for trading systems. The post does not say the chip will
sit in a trading path, so this file does not claim that either. It lists where this design's
features meet a trading hardware team's real work, and what each claim rests on.

## 1. Bring-up and debug of trading hardware

A low-latency FPGA card has a fast path (10/25 GbE) and many slow side buses that have to be
right before the fast path works:

| Bus | On a trading card | What the emulator does |
|---|---|---|
| I2C to optics | SFP+/QSFP module ID and diagnostics (SFF-8472 / SFF-8636) | act as a module, including a broken one (bad checksum, NACKs, clock stretching) to test the host's error handling |
| MDIO (Clause 22) | Ethernet PHY registers | master: read PHY ID and link status; or act as a PHY |
| PMBus / I2C | power regulators, clock chips | sniff with the LA and decode; replay a captured sequence |
| SPI | config flash, clock synthesizers | master at modes 0-3; slave mode exists in the port engine |
| JTAG / SWD | FPGA and MCU debug | firmware on the timed ports (not written yet) |

MDIO is the cheapest new protocol to add: two pins, at most 2.5 MHz, a 32-bit frame. It needs
firmware only.

## 2. Deterministic latency

Trading systems care about the worst case and the spread, not only the mean. This core gives
each thread a fixed issue slot, so one thread's timing cannot depend on another's. The board
harness shows this on hardware instead of asserting it:

- `isolation`: T0's UART edges are cycle-identical with SPI on T1 and DMEM traffic on T2.
- `tick-to-trade`: bytes arrive on a UART, a thread looks each id up in a DMEM table, and a
  second thread pulses an ORDER pin. The LA timestamps the wire and the pin on one clock. In
  RTL simulation the spread is 2 cycles over 6 orders, which comes from where the start edge
  lands within a 4-cycle turn.

Next step: let the match unit's lookup table (docs/match.md) do the filtering in hardware and
measure the same latency, then plot a histogram over a few thousand messages.

## 3. Time and timestamps

Edge timestamps have 1-cycle resolution (about 21 ns at 48 MHz). That is enough to capture a GPS
1PPS pulse and measure a board oscillator's drift in ppm, or to emit PPS or IRIG-B. MiFID II
(RTS 25) asks high-frequency traders for timestamps within 100 microseconds of UTC at 1
microsecond granularity, so a chip like this can check a timing setup but is not the clock.

## 4. Reverse engineering and replay

The LA plus `TRIG` and the match unit's sequence trigger let one thread decode a bus and
trigger a capture on an exact message, on the same time base as the emulator. A second thread
can replay what was captured. This is the use the competition post names directly.

## What this chip is not

- It cannot parse a real market-data feed. Feeds such as ITCH arrive over 10 GbE or faster; the
  fastest link here is 10BASE-T, about 1000 times slower. A message-filter demo over UART, SPI
  or 10BASE-T shows the method (filter, act, measure latency and jitter), not the throughput.
- No new hardware should go in before 18 January 2027. The die is 8x4 and signed off at 18 ns.
  Everything above is firmware and host software, which is also what the judges mean by
  flexibility.
