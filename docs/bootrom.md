# Boot ROM, ROMSEL and ATTN (R5): behaviour contract

The boot ROM lets the chip run a demo with no working SRAM (v2: "the boot ROM is fetch-mapped,
not copied"). This file also covers the ATTN pin. RTL: `src/pe_core.v` with the generated
`src/pe_bootrom.vh`. Model: `model/pe_model.py`. Decisions marked **(new)** fill gaps the
architecture leaves open.

## ROMSEL and fetch

- Global CSR `ROMSEL` (0x75), bit 0, resets to **1**. Only the host can write it (`WR_CSR`), and
  only while no thread runs: a write while any thread runs is refused with BUSY/ERR and changes
  nothing, like the slot table (SC-11). Threads can read it. **(new: v2 named a host command
  0x14; a CSR needs no new SPI command.)**
- While ROMSEL = 1, every fetch of PC 0-31 (by any thread) reads the 32 x 16 ROM instead of
  IMEM. The ROM is combinational logic, so a ROM fetch takes no IMEM cycle and the instruction
  timing is the same as from SRAM. PC 32-1023 still come from IMEM.
- A ROMSEL write empties all fetch buffers (SC-6), so no stale word from the other source is used.
- The host's `RD_IMEM` / `WR_IMEM` always reach the SRAM, whatever ROMSEL is.
- After reset all threads are halted, as before: the host starts the ROM with `RUN` **(new: no
  auto-run, so tests and the host stay in control; the TT demo board's RP2350 is the host)**.

## The ROM program (fw/bootrom.s)

`tools/gen_rom.py` assembles `fw/bootrom.s` into `src/pe_bootrom.vh`; CI checks the file is
current. The model assembles the same file, and the lockstep trace proves both agree.

- **T0 at PC 0:** UART TX on O0 (`uio[0]`), 8N1, LSB first. Sends `PE\n`, then echoes every
  frame T1 hands it through its mailbox.
- **T1 at PC 22:** UART RX on I8 (`ui[0]`), majority-3 sampling, resync on each start bit,
  continuous frames with autopush; sends each raw 10-bit frame to T0.
- No loads or stores, so it works with dead SRAM (test.py `test_bootrom_uart` never writes IMEM
  or DMEM before running it).

Host sequence:

1. `WR_THREAD` T0 r6 = T1 r6 = clock / baud (PDIV, integer divider).
2. `SET_PC` T1 = 22.
3. `RUN` 0x3.

Example: at 50 MHz, r6 = 434 gives 115207 baud. The v2 heartbeat on ATTN did not fit in 32
instructions; firmware can raise ATTN with `SEV 7` instead (below).

## ATTN (uo[6])

`ATTN_EN` (0x76, threads and host, reset 0) picks the sources; ATTN is their OR, through the
pad flop:

| Bit | Source |
|---|---|
| 0 | event flag 7 is set (firmware raises ATTN with `SEV 7`, clears it with `CEV 7` or `WEV 7`) |
| 1 | the logic analyzer is DONE and its FIFO is empty (docs/la.md) |
| 2 | any thread has ILLEGAL or OWNERR set (TSTAT) |
| 3 | any thread stopped at its breakpoint (BPHIT, [debug.md](debug.md)) |
| 4 | any port's sticky LATE flag |

**(new)** v2 also listed a mailbox source; it is not built (a thread can raise EVF7).
