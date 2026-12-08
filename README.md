# Protocol Emulator ASIC

An open-source, reprogrammable protocol emulator for the Jane Street protocol emulator ASIC competition. It targets IHP 130 nm CMOS5L through Tiny Tapeout, 6x4 tiles, with a submission deadline of **18 January 2027**.

The chip is a small multithreaded CPU whose instruction set and I/O ports are built for reading pins, writing pins and hitting exact timing. UART, SPI and I2C are firmware, not fixed logic. Low-speed USB and 10BASE-T transmit are stretch goals.

> **Status (7 Dec 2026):** the v3 core with the programmable slot table, the host SPI interface and both SRAM macros, plus (R3) the timed port engine: one port per thread with GPIO and shift modes, a fractional baud divider, TX/RX FIFOs and timed pin/start operations ([docs/ports.md](docs/ports.md)). R4 adds SPI master/slave modes (CPOL/CPHA, quad), edge timestamping, WAIT on pins and patterns with timeout, open-drain pins and input filters. UART, SPI and I2C run as firmware in the top-level tests against independent bus models. R6 adds the two CRC units (16-bit A, 32-bit B: USB, CAN, Ethernet and catalogue CRCs, snooping a port's bit stream; [docs/crc.md](docs/crc.md)) and the line-coding unit (USB NRZI/stuffing/EOP, CAN stuffing, 10BASE-T Manchester TX and RX; [docs/lcu.md](docs/lcu.md)). R7 adds the logic analyzer: edge or sample capture of the 16 input pins into a DMEM ring, triggered by a thread's `TRIG` or the host ([docs/la.md](docs/la.md)). A cycle-level model runs in lockstep with the RTL. R5 adds the fetch-mapped boot ROM (UART hello + echo with no SRAM needed) and the ATTN pin ([docs/bootrom.md](docs/bootrom.md)). P2 adds the hybrid match unit: a 4-entry CAM with a sequence trigger on port RX words, input pins or `MATCH`, and a DMEM lookup table (bitmap or 2-bit) for exact filtering of up to thousands of IDs, acting on event flags, the LA trigger or a port's START ([docs/match.md](docs/match.md)). Die is **8x4**, signed off at 18 ns / 55.6 MHz at all corners (see [docs/timing.md](docs/timing.md)). The architecture below is v2; v3 changes are in the project docs.

This README holds the architecture (v2) and the plan. Numbers marked *estimate* are not measured. They need a real synthesis run to confirm.

---

## 1. Design in one paragraph

A **4-thread fixed-slot barrel core** with a 16-bit datapath and a 16-bit instruction set. Thread *i* issues in clock cycles where `cycle mod 4 = i`, so every instruction takes exactly one 4-clock turn and threads cannot slow each other down. Each thread owns a **timed port**: a shift engine with a fractional bit-clock divider, "act at time T" outputs and starts, and edge timestamps. Memory is **two IHP SRAM macros** (`RM_IHPSG13_1P_512x32_c2_bm_bist`): one for instructions, one for data plus the logic-analyzer buffer. Shared helpers: two programmable CRC units and one line-coding unit (NRZI with bit-stuffing, Manchester, USB end-of-packet). A host SPI link from the Tiny Tapeout demo board loads firmware and gives halt, step and register readback.

## 2. What this is compared to existing designs

"PIO-style state machine plus a deadline register plus edge timestamps" is already being built by other public entrants (for example BitLoom, Sophos). It is not a differentiator. What this design aims to add:

1. **Formally proven thread isolation.** A barrel ISA with proofs that no thread can change another thread's timing.
2. **A deep logic analyzer with firmware triggers.** A `TRIG` instruction lets any thread's protocol decoder start a capture, on the same time base as the emulator.
3. **An assembler timing checker** whose static claims are cross-checked by a hardware `LATE` flag at runtime.
4. **Demonstrated low-speed USB and 10BASE-T transmit**, on FPGA before submission. No other entrant has shown either.

| Prior art | Takeaway for this design |
|---|---|
| RP2040 / RP2350 PIO | 9 instructions, 32 shared words, no arithmetic. Side-set and delay fields are worth borrowing. RP2350 can use the RX FIFO as storage. |
| TI PRU | Single-cycle and deterministic, but timing is counted by hand. |
| XMOS xCORE | Closest match: threads plus timed ports (`SETPT` / `GETTS`, 16-bit port counters). Scheduler skips idle threads, so timing is only a minimum rate. Closed silicon. |
| Padauk FPPA | Strict alternating context slots, so each context gets exactly half the speed. This design copies the fixed-slot idea. |
| FlexPRET (PRET machines) | Thread-interleaved pipeline with no hazards. `delay_until` style timing instructions. |
| NXP FlexIO | Shifters and timers without a CPU. I2C has no clock stretching or arbitration. |
| Propeller 2 | Eight cogs and smart pins, but shared-memory access time varies. |
| Pico-PIO-USB | LS/FS USB used one whole PIO block (3 state machines, 32 instructions). Receive needs 8x oversampling. |
| Pico-10BASE-T | Transmit only. Receive was never delivered. |

## 3. Constraints that bind

| Item | Value | Source / note |
|---|---|---|
| Real 6x4 block | 1289.28 x 710.64 µm = **0.916 mm²** | tt-support-tools tile sizes. The competition blog says ~0.7 mm², which is low. |
| 8x4 block | 1724.16 x 710.64 µm (+33.7%) | In the tooling since 21 Sep 2026. Not announced as approved. Design to 6x4. |
| Cell budget | ~1K cells per tile, about 24K for 6x4 | Blog figure. Probably conservative. |
| Routing | Metal1 to Metal4 only | TopMetal1 is forbidden. Expect congestion. |
| Flip-flop | 48.99 µm² per bit raw | About 45% of the die for 1 KB of flip-flop memory. |
| SRAM 1P 512x32 | 79,720 µm² (8.7% of 6x4), 3.81 ns clock to data | Used twice = 17.4% of the die. |
| Pins | 8 in, 8 out, 8 bidirectional with per-pin OE, plus clk and rst_n | |
| Pad speed | 33 MHz out, 66 MHz in, ~20 ns round trip | **SKY130 numbers.** No IHP number published. |
| Flow | LibreLane 3.1.0.dev3, 60% default density, 20 ns default clock | `tt-gds-action@ihp-cmos5l` |
| Host board | RP2350-based Tiny Tapeout demo board, 3.3 V I/O | Exact 48 / 40 MHz clock output unconfirmed. |
| Silicon | March 2027 shuttle, chips around Q1 2028 | Judging is on RTL, verification and FPGA evidence. |

## 4. Block diagram

```
                      RP2350 on TT demo board (host)
        ui5 SCK   ui6 CS_n   ui7 MOSI          uo7 MISO   uo6 ATTN
            |         |         |                  ^         ^
       +----v---------v---------v------------------+---------+----+
       | 2FF sync -> Host SPI slave -> command FSM -> debug unit  |
       +----+--------------------+------------------+-------------+
            | free IMEM slots    | free DMEM slots  | CSR / run / halt / step
   +--------v---------+   +------v--------------------------+
   | IMEM SRAM        |   | DMEM SRAM                        |
   | 1P 512x32        |   | 1P 512x32                        |
   | 1024 x 16b insn  |   | 1024 x 16b data + LA ring buffer |
   +--------+---------+   +------^----------------^----------+
            | 32b  (+ 32x16 boot ROM mux) |                |
   +--------v-----------------------------+---+      +-----+------+
   | 4-thread fixed-slot barrel pipeline      |      | LA capture |
   | IF -> RD -> EX -> MEM/WB  (1 instr/turn) |      | engine     |
   | RF 4 x 8 x 16b | PC x4 | insn buffer x4  |      | 4-entry FIFO|
   | 32-bit TIME | 8 event flags | 4 mailboxes|      +-----^------+
   +---+--------+--------+--------+-----------+            |
       |        |        |        |    port ops / CSR       |
   +---v--+ +---v--+ +---v--+ +---v--+   +------------+  +--+------+
   |Port 0| |Port 1| |Port 2| |Port 3|<->| LCU (1x)   |  | CRC A,B |
   |timed | |timed | |timed | |timed |   | NRZI/stuff |  | snoop or|
   |shift | |shift | |shift | |shift |   | Manchester |  | feed    |
   +--+---+ +--+---+ +--+---+ +--+---+   | SE0/EOP    |  +---------+
      |        |        |        |       +------------+
   +--v--------v--------v--------v---------------------------------+
   | Pin layer: owner mux per output pin, OE / open-drain (uio),    |
   | 2FF synchronisers + optional 3-sample majority filter         |
   +------+-------------------+--------------------+---------------+
       uo[5:0]             uio[7:0]              ui[4:0]
```

## 5. Core and scheduling

- Thread *i* issues when `cycle mod 4 = i`. A **turn** is 4 cycles. At 48 MHz each thread runs at 12 MIPS.
- Pipeline: **IF -> RD -> EX -> MEM/WB**. Each stage holds a different thread, so there are no hazards, no forwarding and no branch penalty.
- **Every instruction takes exactly one turn.** Blocking instructions (`WAIT`, `WAITT`, `WEV`, `PUSH` when full, `PULL` when empty, `SEND`, `RECV`, a timed op with a full pending slot, `START` while busy) re-check each turn and release in the first turn whose condition holds.
- Thread-level time has 4-cycle resolution. Pin-level time comes from the ports and has 1-cycle resolution.
- **Priority rule:** the thread that owns a memory slot always wins. The host and the logic analyzer only use slots the owner leaves idle.
- Instruction fetch is 32 bits wide with a one-word buffer per thread, so a 16-bit instruction does not cost a fetch every turn.

| Pipeline stage | Work |
|---|---|
| IF | Instruction memory read, or boot ROM when `ROMSEL=1` and `PC<32`. Pick low or high half. |
| RD | Decode, read two register-file ports, read port and CSR status. |
| EX | 16-bit ALU and flags, branch resolve, port op issue, CSR access, CRC feed, data address. |
| MEM/WB | Data memory access in the thread's own slot, register writeback. |

### Per-thread state

| State | Width | Notes |
|---|---|---|
| r0 to r7 | 8 x 16 | General purpose. `CALL` writes the link into r7. |
| PC | 10 | 1024 instructions. |
| Flags | Z, C | C also reports timeout and failed non-blocking operations. |
| Instruction buffer | 32 + 9-bit tag | One instruction memory word. |
| Run state | 2 | RUN, HALT or BLOCKED, with a reason code the host can read. |
| Breakpoint | 10 + enable | Halts the thread when the PC matches. |

## 6. Memory map

| Space | Size | Implementation | Access |
|---|---|---|---|
| IMEM | 1024 x 16 | `RM_IHPSG13_1P_512x32_c2_bm_bist` | Fetch in owner slot. Host read/write in free slots. |
| Boot ROM | 32 x 16 | Combinational constants | Fetch when `ROMSEL=1` (reset default). Lets the chip demo with dead SRAM. |
| DMEM | 1024 x 16 | `RM_IHPSG13_1P_512x32_c2_bm_bist` | `LD`/`ST` in owner slot. Host and logic analyzer in free slots. |
| LA ring buffer | Part of DMEM (default upper 512 halfwords) | Shares DMEM | Logic analyzer writes, host reads. |
| CSR space | 8-bit address per thread | Flops | `CSRR` / `CSRW` and host. |

SRAM hookup: tie `A_DLY=1`, tie the BIST inputs off, connect `VDDARRAY` to power. Tiny Tapeout calls the power hookup "non-trivial", which is why it is the first gate.

## 7. Instruction set (16-bit, opcode = bits [15:12])

| Op | Mnemonic | Fields | Semantics |
|---|---|---|---|
| 0x0 | SYS group | `[11:8]` sub, `[7]` NB, `[7:0]` arg | 0 NOP, 1 HALT, 2 SEV, 3 CEV, 4 WEV, 5 TRIG tag, 6 JR, 7 GETT, 8 GETTS, 9 SETPT, A WAITT, B SEND, C RECV, D PUSH, E PULL, F reserved. NB=1 makes B to E non-blocking. |
| 0x1 | ALU rd, rs, rt | `[11:9]` rd, `[8:6]` rs, `[5:3]` rt, `[2:0]` fn | ADD, SUB, AND, OR, XOR, SLL, SRL, SRA. Sets Z, C. |
| 0x2 | ADDI rd, rs, simm6 | | `rd = rs + sext(imm)` |
| 0x3 | LDI / LDIH rd, imm8 | `[8]` H | H=0: `rd = zext(imm)`. H=1: `rd[15:8] = imm`. |
| 0x4 | ALUI rd, imm6 | `[8:6]` fn | CMPI, ANDI, SLLI, SRLI, SRAI, BSET, BCLR, BTST |
| 0x5 | MOV / NOT / CMP / PAR | `[2:0]` fn | PAR sets C to parity. |
| 0x6 | Bcc target | `[11:10]` cond (Z, NZ, C, NC), `[9:0]` abs | Conditional jump, no penalty. |
| 0x7 | JMP / CALL target | `[11:10]` 00 JMP, 01 CALL | `CALL` sets r7 = PC+1. |
| 0x8 | DJNZ rd, rel9 | | Decrement and branch if non-zero. |
| 0x9 | WAIT | `[11:10]` low/high/rise/fall, `[9]` TO, `[8]` TS, `[7]` PAT, `[3:0]` pin | Block until the pin condition holds. TO aborts at the armed time. TS latches the edge timestamp. |
| 0xA | PINS | `[11:10]` SETP / OUTP / INP / SETOE, `[9]` T | Write or read the port window, set direction. T=1 applies at the armed time. |
| 0xB | PCTL action, imm8 | `[11:8]` action | START_TX, START_RX, START_TXRX, STOP, FLUSH, SETMODE, CRCCLR, LA_ARM, LA_STOP, CLRFLAGS. |
| 0xC | LD rd, [rs+uimm6] | | Halfword load. |
| 0xD | ST rt, [rs+uimm6] | | Halfword store with byte mask. |
| 0xE | CSRR / CSRW | `[11]` W, `[10:8]` reg, `[7:0]` csr | Port, CRC, LCU, LA, pin and global registers. |
| 0xF | CRC u, rs, n | `[11]` unit, `[7:4]` n-1, `[3]` MSB-first | Feed 1 to 16 bits to a CRC unit. |

SYS sub-op `0x0F` and several function codes are left free on purpose, so late additions do not need a re-encode.

## 8. Timed port unit (one per thread)

A global 32-bit `TIME` counter counts core cycles. Ports compare against `TIME[15:0]`, which wraps every 1.31 ms at 50 MHz.

**Timed-op rule.** An op accepted at time `a` with target `T` computes `d = (T - a) mod 2^16`.
- If `0 < d < 2^15`: the action takes effect when `TIME == T`. The pin changes at a fixed latency of 1 cycle after that.
- Otherwise: it fires at `a + 1` and sets the sticky **LATE** flag.
- Maximum horizon is 32,767 cycles (655 µs at 50 MHz). Longer delays use a loop.

| Register | Function |
|---|---|
| `PMODE` | Mode: GPIO, SHIFT (async), SYNC_MASTER, SYNC_SLAVE, EDGE_TS. LSB-first, pins per shift (1/2/4/8), LCU attach, CPOL, CPHA, RX majority-3, resync on start edge or every edge, autopull, autopush, idle level. |
| `PDIV` / `PFRAC` | 16-bit integer plus 4-bit fractional bit-tick period, in cycles. |
| `POUTWIN` / `PINWIN` | Base and count of the output and input pin windows, in a 16-pin space. |
| `PCLKPIN` | Clock pin for SYNC modes. |
| `PCOUNT` | Bits per op and autopush/pull threshold. |
| `PSTART` | Start source: immediate, at armed time, or on LCU event plus delay in bit-ticks. |
| `PMATCH` / `PMASK` | Pattern for `WAIT PAT`. |
| `PTS` (read-only) | Last timestamp: start edge, EOP, `WAIT TS`, every transfer. |
| `PSTAT` | FIFO levels, BUSY, LATE, UNDERFLOW, OVERFLOW, EOP, STUFFERR, TIMEOUT. Sticky, write-1-to-clear. |

Each port has 16-bit TX and RX shift registers, 2-deep x 16 TX and RX FIFOs, a 20-bit phase accumulator, a pending timed-op slot and a timestamp register.

## 9. Helpers, events and mailboxes

**CRC A / B.** Programmable polynomial, initial value, width 1 to 32, reflect options, 4 bits per cycle. Source is an instruction or a snoop of a port's TX/RX bit stream. Configurations: USB CRC5 and CRC16, CAN CRC15, Ethernet CRC32, 1-Wire CRC8, SD CRC7/CRC16, and parity as width 1.

**LCU (line-coding unit).** Modes: off, NRZI, NRZI plus stuffing (run length 5 or 6), Manchester. Also complementary output enable, J/K polarity for LS vs FS USB, SE0 detection on a pin pair, a Manchester skip window, and idle length. EOP and SYNC events carry timestamps into the attached port and can trigger a delayed start. That is how USB turnaround works without a dedicated responder.

**Events and mailboxes.** 8 global event flags (`SEV` / `CEV` / `WEV`). 4 mailboxes of 16 bits with a full flag. `SEND` blocks while the target mailbox is full, `RECV` blocks while the own mailbox is empty. The host can read and write any mailbox, which is the streaming path between the RP2350 and a thread.

## 10. Host SPI protocol

SPI mode 0, MSB first, `SCK <= clk/8`. Reads insert one dummy byte.

| Cmd | Name | Function |
|---|---|---|
| 0x01 / 0x02 | WR_IMEM / RD_IMEM | 16-bit address, then words with auto-increment. |
| 0x03 / 0x04 | WR_DMEM / RD_DMEM | Same for data memory. |
| 0x05 / 0x06 | WR_CSR / RD_CSR | Thread and CSR address, 16-bit data. |
| 0x10 | RUN | Thread mask. |
| 0x11 | HALT | Thread mask, effective at the next turn boundary. |
| 0x12 | STEP | Execute exactly one instruction. |
| 0x13 | SET_PC | Thread and PC. |
| 0x14 | ROMSEL | Choose boot ROM or SRAM. |
| 0x20 | STATUS | Run/halt/blocked per thread, sticky LATE/UNDERFLOW/OVERFLOW, LA state. |
| 0x21 / 0x22 | RD_THREAD / WR_THREAD | Registers, PC, flags, breakpoint. |
| 0x30 / 0x31 | MBOX_WR / MBOX_RD | Mailbox access with full/empty status. |
| 0x40 / 0x41 / 0x42 | LA_CFG / LA_ARM / LA_STATUS | Logic analyzer control. |
| 0x7F | ID | Returns magic `0x5045` plus version. |

The **ATTN pin (`uo6`)** is asserted by a thread halt or breakpoint, an LA trigger or full buffer, a mailbox for the host, or a sticky LATE. The RP2350 does not need to poll.

**Debug features:** halt, single-step, register and PC read/write, one PC breakpoint per thread, blocked-reason codes, sticky LATE flags, and the boot ROM fallback.

## 11. Logic-analyzer mode

- 16 channels from the input pin space, sampled after the synchronizers (constant 2-cycle latency).
- **Edge mode** writes a 32-bit word `{pins[15:0], delta[15:0]}` on any change in the masked channels. A continuation word is written when the delta saturates. 512 events fit in 2 KB.
- **Sample mode** writes every N prescaled ticks.
- **Triggers:** a pin pattern/mask/edge, a host command, or a `TRIG tag` instruction from any thread. The `TRIG` path is the novel one: a thread running an I2C or USB decoder can fire it on "address 0x50 NACK".
- Pre-trigger ring buffer lives in DMEM. The LA writes through a 2-entry FIFO in free slots and sets OVERFLOW rather than ever delaying a thread (as built: [docs/la.md](docs/la.md)).
- sigrok/SUMP is host-side only: a Python dump to VCD or a sigrok session file. SUMP details were not researched.

## 12. Pin map

| Pin | Function |
|---|---|
| `ui[0]` to `ui[4]` | General inputs (I8 to I12): protocol RX, LA channels |
| `ui[5]` | HOST_SCK (also readable as I13) |
| `ui[6]` | HOST_CS_n (also I14) |
| `ui[7]` | HOST_MOSI (also I15) |
| `uo[0]` to `uo[5]` | General outputs (O8 to O13), for example 10BASE-T TX+/TX- on `uo[0]`/`uo[1]` |
| `uo[6]` | ATTN to the host |
| `uo[7]` | HOST_MISO |
| `uio[0]` to `uio[7]` | Bidirectional (O0 to O7 / I0 to I7), per-pin OE and open-drain mask. I2C, SWD, USB D+/D-, 1-Wire, PS/2 |
| `clk` | From the RP2350. Sign-off 50 MHz. Run 48 MHz (USB) or 40 MHz (10BASE-T). |
| `rst_n` | Async assert, 2-flop synchronized deassert |

Open-drain is emulated: the output value is held at 0 and the output enable is toggled. This is an inference. No Tiny Tapeout page endorses it.

## 13. Area budget (6x4 = 916,214 µm², all logic numbers are estimates)

| Block | Area (µm²) | % of 6x4 | Cells (est.) |
|---|---|---|---|
| IMEM 1P 512x32 (exact) | 79,720 | 8.7% | macro |
| DMEM 1P 512x32 (exact) | 79,720 | 8.7% | macro |
| Macro halos / keep-outs | ~25,000 | 2.7% | |
| Pipeline, decode, ALU, control | ~40,000 | 4.4% | ~2,900 |
| Register files 4 x 8 x 16 plus read muxes | ~52,000 | 5.7% | ~3,000 |
| PCs and instruction buffers | ~14,000 | 1.5% | ~600 |
| 4 timed ports with FIFOs | ~120,000 | 13.1% | ~7,500 |
| LCU | ~10,000 | 1.1% | ~600 |
| 2 CRC units | ~20,000 | 2.2% | ~1,200 |
| Pin layer, sync, filters | ~12,000 | 1.3% | ~800 |
| TIME, events, mailboxes | ~10,000 | 1.1% | ~600 |
| Host SPI, command FSM, debug | ~18,000 | 2.0% | ~1,100 |
| LA capture engine | ~20,000 | 2.2% | ~1,200 |
| Boot ROM | ~3,000 | 0.3% | ~250 |
| **Logic subtotal** | **~319,000** | **34.8%** | **~19,750** |
| Clock tree, hold and repair buffers (+15%) | ~48,000 | 5.2% | ~3,500 |
| **Total placed** | **~552,000** | **~60%** | **~23K logic cells plus macros** |

Standard-cell density over the non-macro area comes to roughly 50%. That is only real after the first full synthesis.

**Cut list, in order:** drop CRC B; FIFOs from 4 to 2 deep; simplify LA triggers to host plus `TRIG`; make port 3 GPIO-only; shrink DMEM to a 256x32 macro.

## 14. Clock target

Sign-off at **50 MHz typical** (the template default), with demos at 48 MHz and 40 MHz.

- IF: SRAM clock-to-data 3.81 ns plus half-select, about 7 to 8 ns.
- RD: 32:1 register mux, about 2 ns.
- EX: 16-bit add, compare and next-PC mux, about 5 to 7 ns.
- MEM: SRAM plus writeback, about 6 ns.

Each stage is under 10 ns against a 20 ns budget, kept on purpose because the slow corner was not extracted and four-layer routing adds wire delay. Comparable IHP designs: TinyQV 64 MHz, Sophos 40 MHz.

**10BASE-T needs exactly 40 MHz.** At 50 MHz a half-bit is 2.5 cycles, which gives unusable jitter.

## 15. Protocol mapping

| Protocol | Threads and port | Helpers | Clock | Rate (est.) |
|---|---|---|---|---|
| UART (up to 4) | 1 thread + port each, SHIFT with start-edge resync | CRC optional | any | 1 Mbaud target |
| SPI master, modes 0 to 3 | 1 + port, SYNC_MASTER | none | any | SCK up to f/4 |
| SPI slave | 1 + port, SYNC_SLAVE | none | any | SCK up to about f/8 |
| I2C master/slave | 1 + port, `uio` open-drain, filter | none | any | 100 / 400 kHz |
| JTAG / SWD host | 1 + port, SYNC_MASTER, timed OE turnaround | CRC width-1 parity | any | TCK 5 to 10 MHz |
| PS/2, 1-Wire, CEC, IR, WS2812, DMX | 1 + port each | CRC8 for 1-Wire | any | Native rates |
| CAN up to 1 Mb/s | 1 + port, every-edge resync | LCU stuff 5, CRC15 | any | 500 kb/s target |
| **USB low-speed host/device** | 2 threads, port 0, 2 `uio` pins | LCU NRZI+stuff 6+EOP, CRC16 snoop, CRC5 | **48 MHz** (32 cycles per bit) | 1.5 Mb/s |
| **10BASE-T transmit** | 1 streaming thread + 1 NLP thread | LCU Manchester, CRC32 | **40 MHz** | 10 Mb/s |
| 10BASE-T receive | Lab demo only | LCU skip-window decode, CRC32 | 40 to 50 MHz | Fragile, no squelch |
| USB full-speed | Not claimed | | | Needs 48 to 96 MHz sampling and 625 ns turnaround |

External parts: USB LS needs a 1.5 kΩ pull-up and 22 Ω series resistors. 10BASE-T transmit needs a resistor network (for example 2 x 47 Ω plus 470 Ω) and a pulse transformer. CAN needs a 3.3 V transceiver.

## 16. Verification plan

One Python model is the reference for every layer.

- **Golden model and lockstep.** `model/pe_model.py` is cycle-accurate. The core exports a retirement trace (**PEFI**, modelled on RVFI). A cocotb scoreboard compares each retire and every pin edge (cycle, pin, value) against the model.
- **cocotb with protocol checkers.** Run on Icarus. `GATES=yes` reruns the same tests on the post-layout netlist. The SRAM macro Verilog model has to be added to the gate-level source list.
- **Constrained random** with cocotb-coverage 2.0 (needs cocotb 2.0 and Python 3.11). Randomize instruction mix, timed targets (now, now+1, at wrap, in the past), simultaneous events and FIFO pressure. CI fails below a coverage threshold.
- **Coverage-guided seeds** on Verilator with `--coverage`.
- **Formal (SymbiYosys).** The SRAMs are replaced by a memory oracle.

| # | Property |
|---|---|
| F1 | **Timed-output exactness.** A timed op accepted at `a` with `0 < (T-a) mod 2^16 < 2^15` leaves the pin unchanged until `T+L-1` and has the right value at `T+L`. Otherwise it fires at `a+1` and sets LATE. |
| F2 | **Slot fairness and isolation.** Thread *i* retires only in cycles `= i+3 mod 4`. A running thread retires once per 4 cycles. No thread writes another thread's registers, PC, flags or port. |
| F3 | **Memory priority.** The owner is never delayed by the host or the LA. Host and LA requests finish in bounded time when the owner is idle. |
| F4 | **WAITT exactness.** Release in the first owner slot with signed `TIME - T >= 0`. |
| F5 | **FIFOs.** No overflow or underflow, count equals writes minus reads, order preserved. |
| F6 | **SPI loader.** One write per complete frame, no writes while CS is high, partial frames discarded. |
| F7 | **Pin ownership.** An output changes only due to its owner. Open-drain pins never drive 1. |
| F8 | **CRC unit.** The 4-bit-per-cycle datapath equals a 1-bit reference for every polynomial and width. |
| F9 | **Per-instruction spec.** One spec per opcode plus consistency checks. |
| F10 | **Logic analyzer.** Words in order, never past the region, trigger index correct. |
| F11 | **Reset.** All state defined two cycles after `rst_n` deasserts. |

- **FPGA.** A reduced 2-thread build on the Tiny Tapeout FPGA breakout (iCE40 UP5K, may not fit the full design). The full design on a Tang Nano 20K or ECP5 board with block RAM behind the same SRAM wrapper.
- **Firmware timing checker.** The assembler (`pe-as`) builds a control-flow graph with exact cycle counts per instruction and reports slack per protocol bit. Cocotb checks measured timing falls inside the checker's range. The on-chip `LATE` flag is the runtime check.
- **AI-assisted assertions, gated.** An LLM drafts properties. A draft is kept only if it parses, proves or gives a triaged counterexample, has a reachable trigger (`cover`), and kills mutants. Prompts and acceptance rates are logged in the repo.
- **Optional Hardcaml** for one block (CRC unit or one port), dropped at the week-8 gate if it slips.
- **CI:** the template's `test`, `gds`, `docs`, `fpga` workflows plus `formal`, `model` and a nightly random-test run.

## 17. Roadmap

Weeks start Thursday. Submission is Monday 18 Jan 2027. Internal target is Friday 15 Jan.

| Week | Dates | Work | Deliverable / gate |
|---|---|---|---|
| 1 | Oct 15 to 21 | Repo from the `cmos5l` template, CI green, ISA spec v0.9, Python model skeleton, SRAM wrapper, UP5K synthesis smoke test | Spec doc, CI badges |
| 2 | Oct 22 to 28 | 1 thread + 1 port + IMEM macro through LibreLane. Email Tiny Tapeout and Jane Street. | **G1 (Oct 28): SRAM hardened and precheck clean?** If not, decide by Nov 4 between retry and the latch-memory config. |
| 3 | Oct 29 to Nov 4 | 4-thread pipeline, register file, branch, LD/ST, PEFI port, lockstep scoreboard, assembler v1 | Random-program lockstep passes |
| 4 | Nov 5 to 11 | Timed port (modes 0 to 2), TIME, timed ops, FIFOs, F1/F2/F5 | UART and SPI master tests |
| 5 | Nov 12 to 18 | Sync slave, WAIT/PAT/TO, open-drain, filters, events, mailboxes, host SPI commands, full-chip synthesis | **G2 (Nov 18): UART/SPI/I2C pass in RTL, area within budget +10%.** Else apply cuts 1 to 3. |
| 6 | Nov 19 to 25 | Debug unit, boot ROM, first full hardening at 50 MHz, gate-level test, FPGA bring-up | First GDS, FPGA UART/I2C |
| 7 | Nov 26 to Dec 2 | CRC units, LCU, F3/F4/F6 to F8, timing checker v1 | CRC and LCU proven |
| 8 | Dec 3 to 9 | USB-LS firmware on FPGA, LA engine, JTAG/SWD | **G3 (Dec 9): full chip hardens with positive slack at 50 MHz, gate-level passes, FPGA shows UART/SPI/I2C.** Decide whether USB-LS ships. Hardcaml go/no-go. |
| 9 | Dec 10 to 16 | 10BASE-T transmit at 40 MHz on FPGA, LA triggers via `TRIG`, sigrok export | Demo videos |
| 10 | Dec 17 to 23 | Random-test coverage closure, AI-assertion pass with mutation metrics | **G4 (Dec 23): feature freeze** |
| 11 | Dec 24 to 30 | Bug fixing only, final area and timing tuning, docs | Buffer |
| 12 | Dec 31 to Jan 6 | **RTL freeze Jan 6.** Final GDS, gate-level regression. | Frozen tag |
| 13 | Jan 7 to 13 | Documentation, verification report, datasheet, demos, re-check rules and 8x4 | Release candidate |
| 14 | Jan 14 to 18 | Submit by Jan 15. Jan 16 to 18 reserve. | Submission |

**What to cut if late, in order:** 10BASE-T receive, Hardcaml block, 10BASE-T transmit, the LA pattern trigger, CAN, CRC B, USB-LS, then drop to 2 threads and 2 ports. UART/SPI/I2C, timed ports, formal F1/F2 and lockstep are never cut.

**Work split.**
- *One person:* do the weeks in order. Skip Hardcaml, 10BASE-T and CAN. USB-LS is the only stretch.
- *Two people:* A owns RTL (core, ports, helpers) and hardening. B owns the model, assembler, timing checker, cocotb and FPGA. Each person writes formal properties for the other's blocks.
- *Three people:* A core, memory, host, hardening. B ports, LCU, CRC, LA. C model, assembler, verification, FPGA, demos.

## 18. Planned repo layout

```
info.yaml        # tiles: 6x4, clock_hz 50000000, pinout
src/             # tt_um_<name>.v, core/ port/ helpers/ host/ la/ mem/ config.json
test/            # Makefile, tb.v, test_*.py, bfm/, crv/, coverage/
model/           # pe_model.py, pe_as.py, timing_check.py, tests/
fw/              # uart.s spi_m.s i2c_m.s i2c_s.s swd.s usb_ls_dev.s eth10_tx.s la_i2c_trig.s
formal/          # *.sby, props/, pefi/spec_*.sv
fpga/            # ice40_reduced/, tang20k_full/
hardcaml/        # optional
docs/            # spec.md, isa.md, verification.md, ai_log/
.github/workflows/
```

**Toolchain:** LibreLane 3.1.0.dev3 via `tt-gds-action@ihp-cmos5l`, IHP-Open-PDK at commit 2bbec755, Icarus and Verilator, cocotb 2.0 with cocotb-coverage 2.0 on Python 3.11 or later, OSS CAD Suite (SymbiYosys, eqy), Yosys and nextpnr for FPGA, sigrok/PulseView.

## 19. Risks

| Risk | Likelihood / impact | Mitigation |
|---|---|---|
| SRAM power or precheck failure on CMOS5L | Medium / high | Gate G1 in week 2. Keep a latch-memory config buildable in CI. Boot ROM works without SRAM. |
| Scope overrun | High / high | Fixed cut list, gates G2 to G4, parameterised RTL. |
| Cell count above estimate or Metal4 congestion | Medium / medium | Synthesize from week 1. No crossbars. Cut list. |
| Slow-corner timing | Low to medium / medium | 2x stage margin. Sign off at 50, run at 40 to 48. |
| IHP pad speed worse than SKY130 | Unknown / medium | Host SCK up to clk/8. Keep protocol pin rates under 12 MHz. Ask Tiny Tapeout. |
| RP2350 cannot make exact 48 / 40 MHz | Unknown / medium | Fractional divider for USB (low-speed tolerance ±1.5%). External oscillator as fallback. |
| UP5K too small for the full design | High / low | Reduced build there, full build on Tang Nano 20K or ECP5. |
| Other entrants converge on the same ideas | Medium / medium | Lead with USB-LS/10BASE-T demos, LA with protocol triggers, checker plus LATE, proofs F1 to F3. |

### Open questions for Jane Street and Tiny Tapeout

1. Is the SRAM macro supported on the CMOS5L shuttle, and how should `VDDARRAY` connect in a project's power grid? Is there a reference project?
2. What are the measured pad frequency limits, insertion delay and drive for IHP Tiny Tapeout chips? Is I/O 3.3 V on every board?
3. Is 8x4 approved, and when is it decided?
4. Is there a judging rubric, and when does the submission form open?
5. Do pre-silicon FPGA demos count toward functionality?
6. Which demo board ships with CMOS5L chips, and which exact clocks can it generate?
7. Is the core at 1.2 V or 1.5 V?
8. Does the gate-level flow include SDF timing?

## 20. Sources

- Jane Street competition announcement: https://blog.janestreet.com/protocol-emulator-asic-competition/
- Tiny Tapeout CMOS5L template: https://github.com/TinyTapeout/ttihp-verilog-template/tree/cmos5l
- tt-gds-action (CMOS5L): https://github.com/TinyTapeout/tt-gds-action/tree/ihp-cmos5l
- tt-support-tools (tile sizes): https://github.com/TinyTapeout/tt-support-tools/tree/ihp-sg13cmos5l
- IHP Open PDK: https://github.com/IHP-GmbH/IHP-Open-PDK
- Tiny Tapeout specs: https://tinytapeout.com/specs/gpio/, https://tinytapeout.com/specs/clock/, https://tinytapeout.com/specs/memory/
- ETR demo board guide: https://tinytapeout.com/guides/get-started-demoboard-etr/
- Tiny Tapeout shuttle list: https://tinytapeout.com/runs
- SRAM silicon test on TTIHP0p2: https://tinytapeout.com/chips/ttihp0p2/tt_um_urish_sram_test
- TinyQV on TTIHP25a: https://tinytapeout.com/chips/ttihp25a/780
- Pico-PIO-USB: https://github.com/sekigon-gonnoc/Pico-PIO-USB
- Pico-10BASE-T: https://github.com/kingyoPiyo/Pico-10BASE-T
- RVFI trace format: https://github.com/YosysHQ/riscv-formal/blob/main/docs/rvfi.md
- SymbiYosys reference: https://yosyshq.readthedocs.io/projects/sby/en/latest/reference.html
- cocotb-coverage: https://pypi.org/project/cocotb-coverage/
- Hardcaml: https://github.com/janestreet/hardcaml
- Basilisk (open EDA on IHP 130 nm): https://arxiv.org/abs/2505.10060
- XMOS XS1 ports specification: https://www.xmos.ai/download/XS1-Ports-Specification(1_02).pdf

Competition entrant figures (BitLoom, Sophos, Abagel) are self-reported by their repos and were not independently checked.

## License

To be decided before submission. The competition requires an open-source release.
