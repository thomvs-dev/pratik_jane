# ZedBoard FPGA image

The unchanged `tt_um_thomvs_pe` on a ZedBoard (XC7Z020-1). This is the first cut. It uses
only the PL, and the host is an external SPI master on a Pmod: a Pico 2 or any other 3.3 V SPI
master. The PS host path (EMIO SPI, AXI trace capture) comes in a later step, as in the plan
(`knowledge/architecture/fpga-bringup-plan.md`).

## Build

```
vivado -mode batch -source fpga/build.tcl            # seed = build time
SEED=0x1234 vivado -mode batch -source fpga/build.tcl
```

Outputs go to `fpga/build/`:

- `top_zed.bit`
- `stamp.txt` (git commit and BRAM seed)
- `utilization.rpt` and `timing.rpt`

The build fails if setup slack is below 2 ns (10% margin at 48 MHz) or hold slack is negative.
It has not been run in Vivado yet, because this environment has no Vivado: the first run on
your machine is the real check. Yosys `synth_xilinx` gives about 11.6k LUT, 3.5k FF,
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
| SW0 | 0 = 48 MHz, 1 = 40 MHz (MMCM: 100 MHz x 9.6 = 960 MHz VCO, /20 and /24) |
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

Package pins come from Digilent's `Zedboard-Master.xdc`. JC and JD are routed as _P/_N
pairs, and `zed.xdc` assumes connector pin 1 = pair 1 _P and pin 2 = pair 1 _N. Check this
against the ZedBoard schematic before wiring. Buttons and switches are set to LVCMOS18 for the
VADJ jumper at 1.8 V. Use LVCMOS25 if J18 is set to 2.5 V.

## First bring-up (B2 and B3 in the plan)

1. Read the ID with SPI command `7F`: it should return `50 45 00 03`.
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
