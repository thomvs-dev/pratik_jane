# ZedBoard FPGA image

The unchanged `tt_um_thomvs_pe` on a ZedBoard (XC7Z020-1). This is the first cut. It uses
only the PL, and the host is an external SPI master on a Pmod: a Pico 2 or any other 3.3 V SPI
master. The PS host path (EMIO SPI, AXI trace capture) comes in a later step, as in the plan
(`knowledge/architecture/fpga-bringup-plan.md`).

## Build

```
vivado -mode batch -source fpga/build.tcl            # seed = build time
SEED=0x1234 vivado -mode batch -source fpga/build.tcl
VADJ=2.5 vivado -mode batch -source fpga/build.tcl   # if J18 is on 2V5 (see Board setup)
```

Outputs go to `fpga/build/`:

- `top_zed.bit`
- `stamp.txt` (git commit and BRAM seed)
- `utilization.rpt` and `timing.rpt`

The build fails if setup slack is below 2 ns (10% margin at 48 MHz) or hold slack is negative.
Vivado 2025.2 meets it: 2.245 ns setup and 0.085 ns hold slack, 9351 LUTs. Yosys
`synth_xilinx` (before the JTAG bridge) gives about 11.6k LUT, 3.5k FF,
2 RAMB18, 1 MMCM and 3 BUFG, which is about 22% of the LUTs.

`make -C fpga/sim` simulates the wrapper with iverilog; CI runs it too. Stand-ins replace the
Xilinx primitives in this simulation. It checks three things:

- the build stamp is read back from block RAM;
- the boot ROM prints `PE\n` on `uio[0]`, decoded as 8N1;
- the host works on the JD header.

## Board setup

| Control | Function |
|---|---|
| BTNC | reset (held) |
| SW0 | 0 = 48 MHz, 1 = 40 MHz (MMCM: 100 MHz / 5 x 48 = 960 MHz VCO, /20 and /24) |
| SW1 | 1 = external clock on JD1 (Pico 2 GPOUT, fidelity mode) |
| SW2 | host on JA (0, TT demo-board order) or on JD (1) |
| LD0 | ATTN |
| LD1 | blinks about 1.4 Hz at 48 MHz: the clock runs |
| LD2 | clock settled, reset released |
| LD3 | SW0 |
| LD4-7 | `uo_out[0:3]` |

Changing a switch holds the design in reset for 256 oscillator cycles. The clock muxes are
glitch-free BUFGMUX_CTRLs. Only select the external clock while it is running, because a
BUFGMUX_CTRL cannot switch away from a stopped clock.

| Pmod | Pins 1-4, 7-10 |
|---|---|
| JA | `ui_in[0:7]`; ui5 SCK, ui6 CS_n (pulled up), ui7 MOSI when SW2 = 0 |
| JB | `uo_out[0:7]`; uo6 ATTN, uo7 MISO |
| JC | `uio[0:7]` through IOBUFs; add pull-ups for open-drain protocols, as on the demo board |
| JD | 1 ext clock, 2 ext rst_n (pulled up), 3 SCK, 4 CS_n (pulled up), 7 MOSI, 8 MISO, 9 ATTN, 10 unused |

Pins were checked against the ZedBoard HW User's Guide and Digilent's ZedBoard board file,
which names each connector pin. Two entries in the 2012 guide's Pmod table are wrong: JA3 is
Y10 (not Y19), and on JC/JD pin 1 is pair 1 _P, pin 2 pair 1 _N (the table lists _N first).
All four PL Pmods are on bank 13 at 3.3 V; pins 5/11 are GND and 6/12 are 3.3 V.

BTNC and the switches are on banks 34/35, which run at VADJ (jumper J18: 1V8 or 2V5; the guide
names both as the default). `zed.xdc` uses LVCMOS18; if J18 is on 2V5, build with `VADJ=2.5`.

## Programming the board

1. Jumpers: J18 as built (above). For a PL-only image, set the five boot-mode jumpers (MIO2-6)
   to JTAG mode: MIO3, MIO4 and MIO5 to GND (the board ships in SD mode, MIO4 and MIO5 high).
2. 12 V into the barrel jack, micro-USB into J17 (PROG/JTAG), power switch SW8 on.
3. Vivado Hardware Manager: Open Target > Auto Connect, pick `xc7z020_1`, Program Device with
   `fpga/build/top_zed.bit`. Or in Tcl: `open_hw_manager; connect_hw_server;
   open_hw_target; set_property PROGRAM.FILE fpga/build/top_zed.bit [get_hw_devices xc7z020_1];
   program_hw_devices [get_hw_devices xc7z020_1]`.
4. The image is lost at power-off; reprogram after each power cycle.

What you should see with no host attached and SW0-2 off: the blue DONE LED (LD12) on, LD2 on,
LD1 blinking about 1.4 Hz (about 1.2 Hz with SW0 on, and LD3 follows SW0), LD0 off. Holding
BTNC resets the design but does not stop LD1. With SW1 on and no clock on JD1, LD1 stops.

## First bring-up (B2 and B3 in the plan)

With only a JTAG cable, run `python board/selftest.py --link jtag: --only link`
(`board/README.md`). With an external SPI master:

The host is a 3.3 V SPI master (mode 0, MSB first, SCK at most clock/8, so 6 MHz at 48 MHz),
on JA (SW2 off: JA8 SCK, JA9 CS_n, JA10 MOSI, JB10 MISO) or on JD (SW2 on: JD3 SCK, JD4 CS_n,
JD7 MOSI, JD8 MISO). Tie the master's GND to a Pmod GND pin.

1. Read the ID with SPI command `7F`: send `7F 00 00 00 00` and the last four bytes back
   are `50 45 00 03`.
2. Read DMEM halfwords 1020-1023 (`04 03 FC 00` and so on). Word 510 is the build seed and
   word 511 is the first 8 hex digits of the commit (H26).
3. Run the boot ROM (`docs/bootrom.md`). Set r6 = clock/baud in T0 and T1 (`22 00 06 hi lo`,
   `22 01 06 hi lo`), set T1's PC with `13 01 00 16`, then `10 03`. A 3.3 V USB-serial adapter
   on JC1 (TX) and JA1 (RX) shows `PE` and echoes what you type. r6 = 417 gives 115108 baud
   at 48 MHz.
4. Clear ROMSEL with `05 00 75 00 00`, then load programs with `WR_IMEM`.

## FPGA versus silicon

| Aspect | ZedBoard | Silicon | Consequence |
|---|---|---|---|
| Memory | RAMB18 (MEM_KIND 3), seeded random contents | IHP 1P 512x32 macros | Macro timing, power and BIST are covered only by GL simulation, STA and precheck |
| Clock | MMCM 48/40 MHz or an external clock into a BUFG | RP2350 into the TT clock mux | FPGA timing says nothing about ASIC fmax; the 18 ns sign-off is from STA |
| Host | external SPI master on a Pmod | RP2350 through the TT mux | Host timing claims only from the Pico 2 path |
| Pads | LVCMOS33 through Pmod connectors | IHP pads through the TT mux | Edge rates and pad delay (USB, 10BASE-T) are unproven for silicon |
| Extra logic | clock gen, host select, IOBUFs, LEDs | absent | All of it is outside `tt_um_*` |
| Synthesis | Vivado | Yosys + LibreLane | Synthesis mismatches are covered by ASIC gate-level simulation, not by the FPGA |

## Not yet

- The PS host (EMIO SPI, Linux), signature lockstep, full-trace capture, and the pin tracer
  (plan sections 5 and 6).
- An AXI build-stamp register. DMEM words 510 and 511 carry the stamp until a thread
  overwrites them.
