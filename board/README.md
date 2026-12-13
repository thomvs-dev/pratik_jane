# Board tests from a laptop

`board/selftest.py` checks every protocol on the ZedBoard image from a laptop and prints a
pass/fail line per test, with measured numbers (baud, SCK, SCL, edge error, latency, jitter).
The same tests run against the RTL first (`make -C board/sim`, and `make -C board/jtag_sim` for
the JTAG link through the whole ZedBoard wrapper), so a failure on the board is
a board, wiring or FPGA-flow problem, not a test bug.

## How a test decides pass or fail

Each test checks two independent things:

1. **End to end.** A partner device plays the other side of the protocol (a USB-UART, the
   Pico's I2C block, a jumper loopback for SPI). The bytes must arrive both ways.
2. **On the wire.** The on-chip logic analyzer records the pins on the chip's own clock. Python
   decodes the capture from the protocol spec (8N1, SPI CPOL/CPHA, I2C) and checks the bytes,
   the SPI mode, the clock rates and how far each edge sits from the ideal fractional divider.

## Hardware

Recommended: one **Raspberry Pi Pico or Pico 2** (about the price of a USB-UART cable). It is
the host SPI master, the UART partner and an I2C target, over one USB cable. The TT demo board
uses the same RP2350, so this setup carries over to the real chip.

1. Flash MicroPython 1.25 or newer on the Pico (needed for `machine.I2CTarget`).
2. `mpremote cp board/pico_bridge.py :main.py`, then reset the Pico.
3. ZedBoard: SW2 = 1 (host on JD), SW1 = 0 (on-board clock), SW0 = 0 (48 MHz).
4. Wire (3.3 V only, and connect GND):

| Pico | ZedBoard | Signal |
|---|---|---|
| GP2 | JD3 | host SCK |
| GP3 | JD7 | host MOSI |
| GP4 | JD8 | host MISO |
| GP5 | JD4 | host CS_n |
| GP6 | JD2 | reset (rst_n) |
| GP7 | JD9 | ATTN |
| GP0 (UART TX) | JA1 | chip UART RX, ui0 |
| GP1 (UART RX) | JC1 | chip UART TX, uio0 |
| GP14 (SDA) | JC3 | I2C SDA, uio2, 4.7 kohm to 3V3 |
| GP15 (SCL) | JC4 | I2C SCL, uio3, 4.7 kohm to 3V3 |
| jumper | JC7 to JA2 | SPI MOSI (uio4) looped to MISO (ui1) |

SPI SCK and CS are on JC8 and JC9; clip a logic analyzer there if you have one. The ORDER
output of the tick-to-trade test is JC2 (uio1).

Check the JC/JD pin order against the ZedBoard schematic first (fpga/README.md): `zed.xdc`
assumes connector pin 1 = pair _P and pin 2 = pair _N.

Alternatives:

- **Only the JTAG cable:** `--link jtag:`. The image has a bridge from the FPGA's USER4 JTAG
  register to the host SPI (`fpga/common/jtag_host.v`), driven by `xsdb`, which comes with Vivado.
  Use the on-board USB-JTAG (J17) or a Xilinx/Digilent cable on the 14-pin JTAG header, not both.
  Nothing else is needed for `link` and `isolation`; the SPI tests need the JC7 to JA2 jumper.
  There is no UART or I2C partner, so `bootrom`, `uart`, `i2c` and `tick-to-trade` are skipped.
  The bridge takes over from the Pmod host pins at its first frame; BTNC gives them back. Close
  the target in Vivado's Hardware Manager first. If xsdb is not found, use `--link jtag:<path>`.
- **FT232H/FT2232H + any USB-UART:** `--link ftdi: --uart /dev/ttyUSB0`. AD0 SCK, AD1 MOSI,
  AD2 MISO, AD3 CS, AD4 reset, AD5 ATTN. No I2C partner, so the I2C test is skipped.
- **No extra hardware (not built):** a Zynq PS bridge. A block design with the PS7, EMIO GPIO
  or AXI Quad SPI on the host pins, and a bare-metal app that speaks the same line protocol as
  `pico_bridge.py` on the ZedBoard's own USB-UART (J14). Then `--link pico:<that port>` works
  unchanged for the host. UART and I2C partners still need a loopback or a second device.

## Run

```
pip install pyserial            # plus pyftdi for the FTDI link
python board/selftest.py --link pico:/dev/ttyACM0            # Linux
python board/selftest.py --link jtag: --only link spi isolation   # JTAG cable only
python board/selftest.py --link pico:COM5 --json run.json    # Windows, keep the numbers
python board/selftest.py --link pico:COM5 --clk 40e6         # SW0 = 1
python board/selftest.py --link pico:COM5 --only spi i2c     # some tests only
```

## Tests

| Test | Partner | Checks |
|---|---|---|
| link | none | ID `50 45 00 03`, build stamp, 300-word IMEM and DMEM write/readback |
| bootrom | UART | reset, boot ROM prints `PE\n` and echoes (no SRAM program) |
| uart@9600/115200/921600 | UART | both directions, LA decode of both lines, TX edges within 1 cycle of the divider |
| spi mode0-3 | jumper | loopback bytes, LA decode in that mode, SCK idle level, SCK rate, MOSI hold after each sampling edge |
| i2c | Pico I2C target 0x50 | ACKs, register write lands in the target, read of preset bytes, NACK from 0x51, SCL rate |
| isolation | none | T0's UART edges are cycle-identical with and without SPI on T1 and memory traffic on T2 |
| tick-to-trade | UART | symbol ids in, ORDER pulse out for watched ids; latency and jitter in cycles from the LA |

## Simulation results (RTL, 50 MHz, 11 Dec 2026)

All pass except SPI modes 1 and 3. In those modes the chip sets MOSI back to its idle level in
the same cycle as the last SCK sampling edge, so a real slave sees zero hold time on the last
bit of every word (`zero_hold_edges = 5`, one per byte with LSB 1). The chip's own loopback
read passes because it samples inside the chip. Expect that last bit to be unreliable with a real
mode 1 or 3 device until `src/pe_port.v` holds the TX group for half an SCK period after the
final edge (or until the next leading edge when autopull loads another word).

Tick-to-trade at 921600 baud: ORDER rises 560-562 cycles after the start bit, which is about
45 cycles after the stop-bit sample. Jitter is 2 cycles (40 ns at 50 MHz) over 6 orders.
