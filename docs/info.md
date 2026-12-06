## How it works

A 4-thread barrel CPU with a 16-bit ISA, built for protocol emulation. A host-programmable slot table
(2 to 8 entries) decides which thread issues in each cycle, so one thread can run every second cycle
(24 MIPS at 48 MHz) while the others share the rest. Instructions and data live in two IHP
512x32 SRAM macros. Protocols (UART, SPI, I2C, USB-LS, CAN, 10BASE-T and more) are firmware on
timed I/O ports. The timed ports, CRC and line-coding units are still being built; this revision
contains the core, the scheduler and the host SPI interface.

## How to test

Drive the host SPI (mode 0, SCK at most clk/8) on ui[5] SCK, ui[6] CS_n, ui[7] MOSI and read
uo[7] MISO. Command 0x7F returns 0x50 0x45 0x00 0x03. Load a program with WR_IMEM (0x01), set a
thread's PC with SET_PC (0x13), start it with RUN (0x10), and read results with RD_DMEM (0x04).
The full command list is in src/host_spi.v.

## External hardware

The Tiny Tapeout demo board's RP2350 acts as the host. Protocol demos need the peripherals listed
in the project README.
