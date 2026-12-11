# SPDX-License-Identifier: Apache-2.0
"""Top-level tests through the host SPI pins only, so they also run on the gate-level netlist.

ui[5] SCK, ui[6] CS_n, ui[7] MOSI, uo[7] MISO. SPI mode 0, SCK = clk/16 here.
"""
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, with_timeout

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "model"))
import pe_consts as K  # noqa: E402
from pe_asm import assemble  # noqa: E402

HALF = 8          # clk cycles per SCK half period


class Host:
    def __init__(self, dut):
        self.dut = dut
        self.ui = 0b0100_0000          # CS_n high, SCK low

    def _drive(self):
        self.dut.ui_in.value = self.ui

    async def _bit(self, b):
        self.ui = (self.ui & ~0x80) | (b << 7)
        self._drive()
        await ClockCycles(self.dut.clk, HALF)
        self.ui |= 0x20                # SCK high: both sides sample
        self._drive()
        await ClockCycles(self.dut.clk, 1)
        miso = int(self.dut.uo_out.value) >> 7 & 1
        await ClockCycles(self.dut.clk, HALF - 1)
        self.ui &= ~0x20
        self._drive()
        return miso

    async def xfer(self, out_bytes):
        self.ui &= ~0x40               # CS low
        self._drive()
        await ClockCycles(self.dut.clk, HALF)
        rx = []
        for byte in out_bytes:
            v = 0
            for i in range(7, -1, -1):
                v = v << 1 | await self._bit(byte >> i & 1)
            rx.append(v)
        await ClockCycles(self.dut.clk, HALF)
        self.ui |= 0x40                # CS high
        self._drive()
        await ClockCycles(self.dut.clk, 4 * HALF)
        return rx

    async def wr_mem(self, cmd, addr, words):
        data = [cmd, addr >> 8, addr & 0xFF]
        for w in words:
            data += [w >> 8, w & 0xFF]
        await self.xfer(data)

    async def rd_mem(self, cmd, addr, n):
        rx = await self.xfer([cmd, addr >> 8, addr & 0xFF, 0] + [0] * (2 * n))
        return [rx[4 + 2 * i] << 8 | rx[5 + 2 * i] for i in range(n)]

    async def rd_thread(self, t, idx):
        rx = await self.xfer([K.HC_RD_THREAD, t, idx, 0, 0, 0])
        return rx[4] << 8 | rx[5]

    async def rd_csr(self, t, csr):
        rx = await self.xfer([K.HC_RD_CSR, t, csr, 0, 0, 0])
        return rx[4] << 8 | rx[5]


async def start(dut, rom=False):
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0b0100_0000
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)
    h = Host(dut)
    if not rom:                                   # programs at PC 0-31 come from IMEM
        await h.xfer([K.HC_WR_CSR, 0, K.CSR_ROMSEL, 0, 0])
    return h


@cocotb.test()
async def test_id(dut):
    """T-HOST: ID command returns 0x5045 and the ISA version."""
    h = await start(dut)
    rx = await h.xfer([K.HC_ID, 0, 0, 0, 0])
    assert rx[1:] == [0x50, 0x45, 0x00, K.ISA_VERSION], rx


@cocotb.test()
async def test_memories(dut):
    """T-HOST: IMEM and DMEM write/read with auto-increment through the SRAM macros."""
    h = await start(dut)
    words = [0x1234, 0xBEEF, 0x0001, 0x8000, 0xFFFF]
    await h.wr_mem(K.HC_WR_IMEM, 0x101, words)
    assert await h.rd_mem(K.HC_RD_IMEM, 0x101, len(words)) == words
    await h.wr_mem(K.HC_WR_DMEM, 0x3FE, words[:2])
    assert await h.rd_mem(K.HC_RD_DMEM, 0x3FE, 2) == words[:2]
    # long bursts: the byte counter must keep its parity past byte 31
    burst = [(0x9E37 * i + 0x1234) & 0xFFFF for i in range(40)]
    await h.wr_mem(K.HC_WR_IMEM, 0x200, burst)
    assert await h.rd_mem(K.HC_RD_IMEM, 0x200, len(burst)) == burst


@cocotb.test()
async def test_run_program(dut):
    """T-HOST + core: load a program over SPI, run it, read results from DMEM and registers."""
    h = await start(dut)
    prog = assemble("""
        ldi r1, 0x10
        ldi r2, 0xAB
        ldih r2, 0xCD
        st r2, [r1+0]
        csrr r4, TSHARE
        st r4, [r1+1]
        ldi r5, 7
    loop:
        addi r6, r6, 2
        djnz r5, loop
        st r6, [r1+2]
        halt
    """)
    await h.wr_mem(K.HC_WR_IMEM, 0, [prog[a] for a in range(len(prog))])
    await h.wr_mem(K.HC_WR_DMEM, 0x10, [0, 0, 0])
    for t in range(4):
        await h.xfer([K.HC_WR_THREAD, t, 6, 0, 0])
    await h.xfer([K.HC_SET_PC, 0, 0, 0])
    await h.xfer([K.HC_RUN, 0x1])
    await ClockCycles(dut.clk, 200)
    res = await h.rd_mem(K.HC_RD_DMEM, 0x10, 3)
    assert res[0] == 0xCDAB, hex(res[0])
    assert res[1] == (4 << 12 | 4 << 8 | 4 << 4 | 1), hex(res[1])     # TSHARE on the reset table
    assert res[2] == 14, res
    st = await h.xfer([K.HC_STATUS, 0, 0, 0, 0, 0])
    assert st[5] & 0xF == 0, f"T0 should have halted, status {st}"
    assert await h.rd_thread(0, 6) == 14


@cocotb.test()
async def test_sched_load(dut):
    """T-SCHED via SPI: SCHED_LOAD reports ADJACENT for a bad table and OK for a good one."""
    h = await start(dut)
    bad = [0x20, 0x20, 0x28, 0x30, 0, 0, 0, 0]
    rx = await h.xfer([K.HC_SCHED_LOAD, 3] + bad + [0, 0])
    assert rx[11] & 3 == K.SERR_ADJACENT, rx
    good = [0x20, 0x28, 0x20, 0x30, 0x20, 0x38, 0x20, 0x28]
    rx = await h.xfer([K.HC_SCHED_LOAD, 7] + good + [0, 0])
    assert rx[11] & 3 == K.SERR_OK, rx
    assert await h.rd_csr(0, K.CSR_TSHARE) == (2 << 12 | 2 << 8 | 8 << 4 | 4)


@cocotb.test()
async def test_mailbox(dut):
    """Host mailbox write, thread echoes it back +1 to its own mailbox, host reads it."""
    h = await start(dut)
    prog = assemble("""
        recv r1
        addi r1, r1, 1
        send r1, 0
        halt
    """)
    await h.wr_mem(K.HC_WR_IMEM, 0, [prog[a] for a in range(len(prog))])
    await h.xfer([K.HC_SET_PC, 0, 0, 0])
    await h.xfer([K.HC_RUN, 0x1])
    await h.xfer([K.HC_MBOX_WR, 0, 0x12, 0x34])
    await ClockCycles(dut.clk, 100)
    rx = await h.xfer([K.HC_MBOX_RD, 0, 0, 0, 0, 0])
    assert rx[3] == 1 and (rx[4] << 8 | rx[5]) == 0x1235, rx


UART_BAUD = 921600      # 50 MHz / 921600 = 54.25 cycles: PDIV 54, PFRAC 4 (fractional divider)


@cocotb.test()
async def test_uart(dut):
    """R3 UART firmware on the port engine at 921600 baud, checked with cocotbext-uart.
    Thread 0 sends 12 bytes from DMEM on uio[0]; thread 1 receives 12 bytes on ui[0] with
    start-edge resync and majority-3, and stores them in DMEM."""
    from cocotbext.uart import UartSink, UartSource
    h = await start(dut)
    tx_msg = list(b"Hello R3\n") + [0x00, 0xFF, 0x55]
    rx_msg = list(b"rx ok ") + [0x00, 0xFF, 0xA5, 0x5A, 0x81, 0x7E]
    pm_tx = K.PM_SHIFT | 1 << 3 | 1 << 14
    pm_rx = K.PM_SHIFT | 1 << 3 | 1 << 9 | 1 << 10 | 1 << 13 | 1 << 14
    prog = assemble(f"""
        ldi r1, 0x10                    ; thread 0: UART TX on O0 = uio[0]
        csrw r1, POUTWIN
        ldi r1, {pm_tx & 0xFF}
        ldih r1, {pm_tx >> 8}
        csrw r1, PMODE
        ldi r1, 54
        csrw r1, PDIV
        ldi r1, 4
        csrw r1, PFRAC
        setoe 1
        ldi r3, 0
        ldih r3, 1                      ; message at DMEM 0x100
        ldi r5, {len(tx_msg)}
    tl: ld r2, [r3+0]
        add r2, r2, r2                  ; start bit 0 below the data
        bset r2, 9                      ; stop bit
        push r2
        start_tx 10                     ; blocks while the previous frame is still going
        addi r3, r3, 1
        djnz r5, tl
    tw: csrr r6, PSTAT
        btst r6, 6
        bnz tw
        halt

        .org 0x80
        ldi r1, 0x18                    ; thread 1: UART RX on I8 = ui[0]
        csrw r1, PINWIN
        ldi r1, {pm_rx & 0xFF}
        ldih r1, {pm_rx >> 8}
        csrw r1, PMODE
        ldi r1, 54
        csrw r1, PDIV
        ldi r1, 4
        csrw r1, PFRAC
        ldi r3, 0
        ldih r3, 2                      ; received bytes to DMEM 0x200
        ldi r5, {len(rx_msg)}
        ldi r6, 0xFF
        start_rx 10                     ; unlimited frame, autopush, resync on every start bit
    rl: pull r4
        st r4, [r3+0x20]                ; raw 10-bit frame to 0x220
        srli r4, 1
        and r4, r4, r6
        st r4, [r3+0]
        addi r3, r3, 1
        djnz r5, rl
        stop
        halt
    """)
    await h.wr_mem(K.HC_WR_IMEM, 0, [prog.get(a, 0) for a in range(max(prog) + 1)])
    await h.wr_mem(K.HC_WR_DMEM, 0x100, tx_msg)
    words = [prog.get(a, 0) for a in range(max(prog) + 1)]
    back = await h.rd_mem(K.HC_RD_IMEM, 0, len(words))
    assert back == words, [(a, hex(w), hex(r)) for a, (w, r) in enumerate(zip(words, back)) if w != r][:8]
    await h.xfer([K.HC_SET_PC, 1, 0, 0x80])
    await h.xfer([K.HC_SET_PC, 0, 0, 0])
    sink = UartSink(dut.uart_tx, baud=UART_BAUD, bits=8)
    source = UartSource(dut.uart_rx, baud=UART_BAUD, bits=8)
    await h.xfer([K.HC_RUN, 0x3])
    await source.write(bytes(rx_msg))
    await with_timeout(source.wait(), 400, "us")
    await ClockCycles(dut.clk, 2000)
    got = bytes(sink.read_nowait(sink.count()))
    if got != bytes(tx_msg):
        st = await h.xfer([K.HC_STATUS, 0, 0, 0, 0, 0])
        dut._log.info(f"status {st} pc0 {await h.rd_thread(0, 8):#x} pc1 {await h.rd_thread(1, 8):#x} "
                      f"pstat0 {await h.rd_csr(0, K.CSR_PSTAT):#x} pstat1 {await h.rd_csr(1, K.CSR_PSTAT):#x} "
                      f"rx {await h.rd_mem(K.HC_RD_DMEM, 0x200, len(rx_msg))}")
    assert got == bytes(tx_msg), got
    await ClockCycles(dut.clk, 200)
    st = await h.xfer([K.HC_STATUS, 0, 0, 0, 0, 0])
    assert st[5] & 0x3 == 0, f"both threads should have halted, status {st}"
    assert await h.rd_mem(K.HC_RD_DMEM, 0x200, len(rx_msg)) == rx_msg
    raw = await h.rd_mem(K.HC_RD_DMEM, 0x220, len(rx_msg))
    assert all(w == (0x200 | b << 1) for w, b in zip(raw, rx_msg)), "start 0 and stop 1 in every frame"
    pstat = await h.rd_csr(1, K.CSR_PSTAT)
    assert pstat >> 8 & 0x7F == 0, f"no sticky errors on the RX port, PSTAT {pstat:#x}"


@cocotb.test()
async def test_bootrom_uart(dut):
    """T-MEM-05 / H3 shape: ROMSEL = 1 after reset. With IMEM and DMEM never written (dead
    SRAM), the boot ROM prints "PE\\n" and echoes bytes, checked with cocotbext-uart. Then
    ROMSEL = 0 makes PC 0 fetch IMEM again, and ROMSEL writes while a thread runs are refused."""
    from cocotbext.uart import UartSink, UartSource
    h = await start(dut, rom=True)
    assert await h.rd_csr(0, K.CSR_ROMSEL) == 1
    pdiv = 54                                     # 50 MHz / 54 = 925926 baud
    for t in range(2):
        await h.xfer([K.HC_WR_THREAD, t, 6, 0, pdiv])
    await h.xfer([K.HC_SET_PC, 1, 0, 22])
    sink = UartSink(dut.uart_tx, baud=50e6 / pdiv, bits=8)
    source = UartSource(dut.uart_rx, baud=50e6 / pdiv, bits=8)
    await h.xfer([K.HC_RUN, 0x3])
    rx = await h.xfer([K.HC_WR_CSR, 0, K.CSR_ROMSEL, 0, 0])
    assert await h.rd_csr(0, K.CSR_ROMSEL) == 1, "ROMSEL changed while threads run"
    await ClockCycles(dut.clk, 2000)
    msg = b"echo \x00\xff\x5a"
    await source.write(msg)
    await with_timeout(source.wait(), 400, "us")
    await ClockCycles(dut.clk, 1500)
    got = bytes(sink.read_nowait(sink.count()))
    assert got == b"PE\n" + msg, got
    # back to IMEM: a program at PC 0 now runs from SRAM
    await h.xfer([K.HC_HALT, 0xF])
    prog = assemble("ldi r3, 0x77\nhalt")
    await h.wr_mem(K.HC_WR_IMEM, 0, [prog[0], prog[1]])
    await h.xfer([K.HC_WR_CSR, 0, K.CSR_ROMSEL, 0, 0])
    assert await h.rd_csr(0, K.CSR_ROMSEL) == 0
    await h.xfer([K.HC_SET_PC, 2, 0, 0])
    await h.xfer([K.HC_RUN, 0x4])
    await ClockCycles(dut.clk, 200)
    assert await h.rd_thread(2, 3) == 0x77


@cocotb.test()
async def test_attn(dut):
    """ATTN pin (uo[6]): event flag 7 raised and cleared by a thread, LA done, and nothing while
    ATTN_EN is 0."""
    h = await start(dut)
    attn = lambda: int(dut.uo_out.value) >> 6 & 1
    await load_and_run(dut, h, """
        sev 7
        ldi r2, 40
    a:  djnz r2, a
        ldi r1, 1
        csrw r1, ATTN_EN
        ldi r2, 40
    b:  djnz r2, b
        cev 7
        halt
    """)
    seen = []
    for _ in range(1200):
        await ClockCycles(dut.clk, 1)
        seen.append(attn())
    assert seen[0] == 0 and 1 in seen and seen[-1] == 0, "EVF7 ATTN while enabled only"
    i = seen.index(1)
    assert all(seen[i:i + 100]), "ATTN held while EVF7 is set"
    await h.xfer([K.HC_WR_CSR, 0, K.CSR_ATTN_EN, 0, 2])
    await h.xfer([K.HC_WR_CSR, 0, K.CSR_LA_CTRL, 0, 1])          # ARM, POST = 0
    await ClockCycles(dut.clk, 20)
    assert attn() == 0
    await h.xfer([K.HC_WR_CSR, 0, K.CSR_LA_CTRL, 0, 4])          # FORCE -> DONE
    await ClockCycles(dut.clk, 20)
    assert attn() == 1
    await h.xfer([K.HC_WR_CSR, 0, K.CSR_ATTN_EN, 0, 0])
    await ClockCycles(dut.clk, 5)
    assert attn() == 0


@cocotb.test()
async def test_attn_debug(dut):
    """ATTN sources 3 (a breakpoint hit, cleared by RUN) and 4 (sticky LATE on any port), and
    the breakpoint register over the SPI host interface."""
    h = await start(dut)
    attn = lambda: int(dut.uo_out.value) >> 6 & 1
    await h.xfer([K.HC_WR_CSR, 0, K.CSR_ATTN_EN, 0, 8])
    await h.xfer([K.HC_WR_THREAD, 0, 10, 0x80, 2])               # breakpoint at PC 2, enabled
    assert await h.rd_thread(0, 10) == 0x8002
    await load_and_run(dut, h, """
    a:  nop
        nop
        nop
        jmp a
    """)
    await ClockCycles(dut.clk, 50)
    assert attn() == 1, "breakpoint hit raises ATTN"
    assert await h.rd_thread(0, 8) == 2 and await h.rd_thread(0, 11) >> 8 & 1
    await h.xfer([K.HC_WR_THREAD, 0, 10, 0, 2])                  # disable, RUN clears BPHIT
    await h.xfer([K.HC_RUN, 1])
    await ClockCycles(dut.clk, 20)
    assert attn() == 0
    await h.xfer([K.HC_HALT, 1])
    await h.xfer([K.HC_WR_CSR, 0, K.CSR_ATTN_EN, 0, 16])
    await load_and_run(dut, h, """
        ldi r1, 0
        setpt r1
        setp.t 1
        ldi r2, 40
    a:  djnz r2, a
        clrflags 1
        halt
    """)
    seen = []
    for _ in range(400):
        await ClockCycles(dut.clk, 1)
        seen.append(attn())
    assert 1 in seen and seen[-1] == 0, "LATE raises ATTN until CLRFLAGS"


async def load_and_run(dut, h, src, dmem=None, mask=0x1):
    prog = assemble(src)
    await h.wr_mem(K.HC_WR_IMEM, 0, [prog.get(a, 0) for a in range(max(prog) + 1)])
    for a, words in (dmem or {}).items():
        await h.wr_mem(K.HC_WR_DMEM, a, words)
    for t in range(4):
        if mask >> t & 1:
            await h.xfer([K.HC_SET_PC, t, 0, 0x80 * t])
    await h.xfer([K.HC_RUN, mask])


@cocotb.test()
async def test_spi(dut):
    """R4 SPI master firmware (SYNC_MASTER, mode 0, MSB first, SCK = clk/16) against an
    independent bit-level SPI slave model: MOSI = uio[0], SCK = uio[1], CS = uio[2] (GPIO bit
    of the same window), MISO = ui[0]."""
    from cocotb.triggers import RisingEdge
    h = await start(dut)
    tx = [0x9F, 0x00, 0xA5, 0x3C]
    resp = [0xFF, 0xC2, 0x20, 0x17]          # what the slave sends back, byte by byte
    seen, sent = [], []

    async def slave():
        cs0 = sck0 = 1
        bits = rx = cnt = 0
        out = list(resp)
        cur = None
        while True:
            await RisingEdge(dut.clk)
            o, oe = int(dut.uio_out.value), int(dut.uio_oe.value)
            cs = (o >> 2 & 1) if oe >> 2 & 1 else 1
            sck, mosi = o >> 1 & 1, o & 1
            if cs0 and not cs:                         # select: first MISO bit now
                cur = out.pop(0) if out else 0
                sent.append(cur)
                bits = rx = cnt = 0
                dut.uart_rx.value = cur >> 7 & 1
            elif not cs and sck and not sck0:          # rising: sample MOSI
                rx = rx << 1 | mosi
                cnt += 1
            elif not cs and sck0 and not sck:          # falling: next MISO bit
                if cnt == 8:
                    seen.append(rx)
                    rx = cnt = 0
                    cur = out.pop(0) if out else 0
                    sent.append(cur)
                    dut.uart_rx.value = cur >> 7 & 1
                else:
                    dut.uart_rx.value = cur >> (7 - cnt) & 1
            cs0, sck0 = cs, sck

    cocotb.start_soon(slave())
    src = f"""
        ldi r1, 0x30                    ; window O0-O2: MOSI, SCK (PCLKPIN 1), CS (gout bit 2)
        csrw r1, POUTWIN
        ldi r1, 0x18                    ; MISO = I8 = ui[0]
        csrw r1, PINWIN
        ldi r1, 1
        csrw r1, PCLKPIN
        ldi r1, {K.PM_SYNC_MASTER}      ; mode 0, MSB first
        csrw r1, PMODE
        ldi r1, 8
        csrw r1, PDIV
        setp 4                          ; CS high
        setoe 7
        setp 0                          ; CS low
        ldi r3, 0
        ldih r3, 1
        ldi r5, {len(tx)}
    l:  ld r2, [r3+0]
        push r2
        start_txrx 8
        pull r4                         ; blocks until the byte is in
        st r4, [r3+16]
        addi r3, r3, 1
        djnz r5, l
        setp 4                          ; CS high
        halt
    """
    await load_and_run(dut, h, src, {0x100: tx})
    await ClockCycles(dut.clk, 1500)
    st = await h.xfer([K.HC_STATUS, 0, 0, 0, 0, 0])
    assert st[5] & 1 == 0, "firmware halted"
    assert seen == tx, f"slave saw {[hex(x) for x in seen]}"
    got = await h.rd_mem(K.HC_RD_DMEM, 0x110, len(tx))
    assert got == resp, f"master read {[hex(x) for x in got]}"


def i2c_master_fw(ops, half=3):
    """Straight-line I2C master firmware for SDA = O0/I0, SCL = O1/I1 (open drain, filtered).
    ops: list of ("start",) ("stop",) ("wbyte", v, dmem_ack_addr) ("rbyte", dmem_addr, nack)."""
    L = ["ldi r1, 0x20", "csrw r1, POUTWIN", "ldi r1, 0x20", "csrw r1, PINWIN",
         "ldi r1, 3", "csrw r1, ODEN", "csrw r1, FILT", "setp 3", "setoe 3"]
    n = [0]

    def dly():
        n[0] += 1
        return [f"ldi r6, {half}", f"dl{n[0]}: djnz r6, dl{n[0]}"]

    def clock(sda, read_to=None):
        out = [f"setp {sda}"] + dly() + [f"setp {sda | 2}", "wait high, 1"] + dly()
        if read_to:
            out += ["inp r4", "andi r4, 1", "add r5, r5, r5", "or r5, r5, r4"]
        return out + [f"setp {sda}"]

    for op in ops:
        if op[0] == "start":
            L += ["setp 3"] + dly() + ["setp 2"] + dly() + ["setp 0"]
        elif op[0] == "stop":
            L += ["setp 0"] + dly() + ["setp 2", "wait high, 1"] + dly() + ["setp 3"]
        elif op[0] == "wbyte":
            for i in range(7, -1, -1):
                L += clock(op[1] >> i & 1)
            L += ["ldi r5, 0"] + clock(1, read_to=True) + [f"st r5, [r0+{op[2]}]"]
        elif op[0] == "rbyte":
            L += ["ldi r5, 0"]
            for _ in range(8):
                L += clock(1, read_to=True)
            L += [f"st r5, [r0+{op[1]}]"] + clock(1 if op[2] else 0)
    return "\n".join(L + ["halt"])


@cocotb.test()
async def test_i2c(dut):
    """R4 I2C master firmware on open-drain uio pins with input filters and clock stretching
    (WAIT high on SCL), against an independent I2C slave model at address 0x50: write one byte,
    then read one byte back. Bus = wired-AND of the chip's open-drain pins and the slave."""
    from cocotb.triggers import RisingEdge
    h = await start(dut)
    addr, wdata, rdata = 0x50, 0xA7, 0x3C
    log = {"rx": [], "start": 0, "stop": 0, "acked_read": None}

    async def slave():
        sda_low = scl_low = False
        sda0 = scl0 = 1
        st = "idle"
        bits = byte = cnt = 0
        rw = 0
        stretch = 0
        tx = rdata
        while True:
            await RisingEdge(dut.clk)
            o, oe = int(dut.uio_out.value), int(dut.uio_oe.value)
            m_sda = not (oe & 1 and not o & 1)
            m_scl = not (oe >> 1 & 1 and not o >> 1 & 1)
            if stretch:
                stretch -= 1
                scl_low = stretch > 0
            sda = int(m_sda and not sda_low)
            scl = int(m_scl and not scl_low)
            dut.uio_in.value = sda | scl << 1
            if scl and scl0 and sda0 and not sda:              # START
                log["start"] += 1
                st, cnt, byte = "addr", 0, 0
            elif scl and scl0 and not sda0 and sda:            # STOP
                log["stop"] += 1
                st, sda_low = "idle", False
            elif scl and not scl0 and st in ("addr", "wr", "ack_in"):    # SCL rising: sample
                if st == "ack_in":
                    log["acked_read"] = sda == 0
                    st = "idle"
                else:
                    byte = byte << 1 | sda
                    cnt += 1
            elif not scl and scl0:                              # SCL falling: drive
                if st in ("addr", "wr") and cnt == 8:
                    if st == "addr":
                        rw = byte & 1
                        ok = byte >> 1 == addr
                    else:
                        log["rx"].append(byte)
                        ok = True
                    sda_low = ok
                    st = ("ack_r" if rw else "ack_w") if st == "addr" else "ack_w"
                    if not ok:
                        st = "idle"
                    cnt = byte = 0
                elif st == "ack_w":                             # end of our ACK
                    sda_low = False
                    st = "wr"
                    stretch = 30                                # hold SCL low a while
                    scl_low = True
                elif st == "ack_r" or st == "rd":
                    if st == "ack_r":
                        bits = 0
                    if bits < 8:
                        sda_low = not (tx >> (7 - bits) & 1)
                        bits += 1
                        st = "rd"
                    else:
                        sda_low = False
                        st = "ack_in"
            sda0, scl0 = sda, scl

    cocotb.start_soon(slave())
    fw = i2c_master_fw([("start",), ("wbyte", addr << 1, 0), ("wbyte", wdata, 1), ("stop",),
                        ("start",), ("wbyte", addr << 1 | 1, 2), ("rbyte", 3, True), ("stop",)])
    await load_and_run(dut, h, fw)
    for _ in range(40):
        await ClockCycles(dut.clk, 500)
        st = await h.xfer([K.HC_STATUS, 0, 0, 0, 0, 0])
        if st[5] & 1 == 0:
            break
    assert st[5] & 1 == 0, "firmware halted"
    acks = await h.rd_mem(K.HC_RD_DMEM, 0, 4)
    assert acks[:3] == [0, 0, 0], f"ACK bits (0 = ACK) {acks[:3]}"
    assert log["rx"] == [wdata], f"slave received {log['rx']}"
    assert acks[3] == rdata, f"master read {acks[3]:#x}"
    assert log["acked_read"] is False, "master NACKs the last read byte"
    assert log["start"] == 2 and log["stop"] == 2
