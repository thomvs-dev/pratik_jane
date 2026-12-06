# SPDX-License-Identifier: Apache-2.0
"""Top-level tests through the host SPI pins only, so they also run on the gate-level netlist.

ui[5] SCK, ui[6] CS_n, ui[7] MOSI, uo[7] MISO. SPI mode 0, SCK = clk/16 here.
"""
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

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


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    dut.ena.value = 1
    dut.ui_in.value = 0b0100_0000
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)
    return Host(dut)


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
