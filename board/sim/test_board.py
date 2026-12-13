# SPDX-License-Identifier: Apache-2.0
"""Run the board tests (board/tests.py) unchanged against the RTL, before they touch hardware.

SimTransport bit-bangs the host SPI pins; SimPartner is a cocotbext-uart pair and an I2C
target with the same memory behaviour as the Pico's (first written byte = register pointer).
The blocking test code runs in a thread through cocotb's bridge/resume.
"""
import os
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

try:
    from cocotb._bridge import bridge, resume
except ImportError:                     # cocotb 1.x names
    from cocotb import external as bridge, function as resume  # type: ignore

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from partners import Partner  # noqa: E402
from pe_host import Host, Transport  # noqa: E402
from selftest import run  # noqa: E402

CLK_HZ = 50e6
HALF = 4                                # clk cycles per SCK half period (SCK = clk/8, the limit)


class SimTransport(Transport):
    def __init__(self, dut):
        self.dut = dut

    async def _bit(self, b, cs):
        d = self.dut
        d.host.value = b << 2 | cs << 1
        await ClockCycles(d.clk, HALF)
        d.host.value = b << 2 | cs << 1 | 1
        await ClockCycles(d.clk, 1)
        miso = 1 if str(d.uo_out.value)[0] == "1" else 0     # X (unwritten memory) reads 0
        await ClockCycles(d.clk, HALF - 1)
        d.host.value = b << 2 | cs << 1
        return miso

    async def _xfer(self, data):
        d = self.dut
        d.host.value = 0
        await ClockCycles(d.clk, HALF)
        rx = []
        for byte in data:
            v = 0
            for i in range(7, -1, -1):
                v = v << 1 | await self._bit(byte >> i & 1, 0)
            rx.append(v)
        await ClockCycles(d.clk, HALF)
        d.host.value = 0b010
        await ClockCycles(d.clk, 4 * HALF)
        return bytes(rx)

    async def _sleep(self, s):
        await Timer(max(int(s * 1e9), 20), unit="ns")

    async def _reset(self):
        self.dut.rst_n.value = 0
        await ClockCycles(self.dut.clk, 10)
        self.dut.rst_n.value = 1
        await ClockCycles(self.dut.clk, 10)

    def xfer(self, data):
        return resume(self._xfer)(data)

    def sleep(self, s):
        resume(self._sleep)(s)

    def reset(self):
        resume(self._reset)()

    def attn(self):
        return bool(int(self.dut.uo_out.value) >> 6 & 1)


class SimPartner(Partner):
    has_uart = True
    has_i2c = True

    def __init__(self, dut):
        self.dut = dut
        self.sink = self.source = None
        self.mem = bytearray(256)
        self.addr = None

    # UART ------------------------------------------------------------------
    async def _uopen(self, baud):
        from cocotbext.uart import UartSink, UartSource
        self.sink = UartSink(self.dut.uart_tx, baud=baud, bits=8)
        self.source = UartSource(self.dut.uart_rx, baud=baud, bits=8)

    async def _uread(self, n, timeout_s):
        steps = max(1, int(timeout_s / 20e-6))
        for _ in range(steps):
            if self.sink.count() >= n:
                break
            await Timer(20, unit="us")
        return bytes(self.sink.read_nowait(min(n, self.sink.count())))

    async def _uwrite(self, data):
        await self.source.write(bytes(data))

    def uart_open(self, baud):
        resume(self._uopen)(baud)

    def uart_write(self, data):
        resume(self._uwrite)(data)

    def uart_read(self, n, timeout_s):
        return resume(self._uread)(n, timeout_s)

    # I2C target -----------------------------------------------------------------
    async def _i2c(self):
        d = self.dut
        sda0 = scl0 = 1
        st, cnt, byte, rw, first, ptr, bi, tx, nack = "idle", 0, 0, 0, True, 0, 0, 0, True

        def drive(bit):
            d.ext_sda.value = bit

        while True:
            await RisingEdge(d.clk)
            sda, scl = int(d.sda.value), int(d.scl.value)
            if scl and scl0 and sda0 and not sda:                       # START
                st, cnt, byte, first = "addr", 0, 0, True
                drive(1)
            elif scl and scl0 and not sda0 and sda:                     # STOP
                st = "idle"
                drive(1)
            elif scl and not scl0:                                      # rising: sample
                if st in ("addr", "wr"):
                    byte = byte << 1 | sda
                    cnt += 1
                elif st == "mack":
                    nack = bool(sda)
            elif scl0 and not scl:                                      # falling: drive
                if st in ("addr", "wr") and cnt == 8:
                    if st == "addr":
                        if byte >> 1 == self.addr:
                            rw = byte & 1
                            st = "ack_addr"
                            drive(0)
                        else:
                            st = "idle"
                    else:
                        if first:
                            ptr, first = byte, False
                        else:
                            self.mem[ptr % len(self.mem)] = byte
                            ptr += 1
                        st = "ack_wr"
                        drive(0)
                    cnt = byte = 0
                elif st == "ack_addr":
                    if rw:
                        tx, bi, st = self.mem[ptr % len(self.mem)], 0, "rd"
                        drive(tx >> 7 & 1)
                    else:
                        st = "wr"
                        drive(1)
                elif st == "ack_wr":
                    st = "wr"
                    drive(1)
                elif st == "rd":
                    bi += 1
                    if bi < 8:
                        drive(tx >> (7 - bi) & 1)
                    else:
                        st = "mack"
                        drive(1)
                elif st == "mack":
                    ptr += 1
                    if nack:
                        st = "idle"
                    else:
                        tx, bi, st = self.mem[ptr % len(self.mem)], 0, "rd"
                        drive(tx >> 7 & 1)
            sda0, scl0 = sda, scl

    async def _istart(self):
        cocotb.start_soon(self._i2c())

    def i2c_target(self, addr, size=256):
        self.mem = bytearray(size)
        if self.addr is None:
            resume(self._istart)()
        self.addr = addr

    def i2c_mem(self):
        return bytes(self.mem)

    def i2c_set(self, off, data):
        self.mem[off:off + len(data)] = bytes(data)


@cocotb.test()
async def test_board(dut):
    """Every board test through the host SPI pins, as on the ZedBoard."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)
    link, partner = SimTransport(dut), SimPartner(dut)
    h = Host(link, CLK_HZ)
    cfg = {"baud": 921600, "bauds": [115200, 921600], "sck_hz": 3e6, "i2c_half": 4}
    only = os.environ.get("ONLY", "").split() or None
    res = await bridge(run)(h, partner, cfg, only, dut._log.info)
    bad = [r.name for r in res if not r.ok]
    assert not bad, f"failed: {bad}"
