# SPDX-License-Identifier: Apache-2.0
"""Laptop-side host for the protocol emulator (ZedBoard image now, TT demo board later).

The chip's host port is the SPI slave on ui[5:7]/uo[7] (src/host_spi.v): mode 0, MSB first,
SCK <= clk/8. This module builds the command frames and talks to the board through a
Transport. Four transports exist:

  PicoTransport   laptop -> USB serial -> Pico / Pico 2 running board/pico_bridge.py -> SPI
                  (the bridge also plays the other side of UART and I2C, see partners.py)
  FtdiTransport   laptop -> FT232H / FT2232H (pyftdi, MPSSE SPI) -> SPI
  JtagTransport   laptop -> xsdb -> the FPGA's JTAG cable -> fpga/common/jtag_host.v -> SPI
                  (no extra hardware; ZedBoard image only)
  SimTransport    the same calls against the RTL in cocotb (board/sim), so this file and the
                  tests are checked in simulation before they touch the board

Everything above the Transport (Host, tests) is the same for all of them.
"""
import os
import queue
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "model"))
import pe_consts as K  # noqa: E402
from pe_asm import assemble  # noqa: E402


class HostError(Exception):
    pass


# --------------------------------------------------------------------------- transports
class Transport:
    """xfer(bytes) -> bytes of the same length, CS low for the whole frame."""

    def xfer(self, data):
        raise NotImplementedError

    def reset(self):
        """Pulse the board reset (ZedBoard JD2 / TT rst_n). Optional."""
        raise HostError("this transport has no reset line: press BTNC")

    def attn(self):
        return None

    def sleep(self, seconds):
        time.sleep(seconds)

    def close(self):
        pass


class PicoTransport(Transport):
    """Line protocol to board/pico_bridge.py over the Pico's USB serial port."""

    def __init__(self, port, timeout=2.0):
        import serial  # pyserial
        self.ser = serial.Serial(port, 115200, timeout=timeout)
        time.sleep(0.2)
        self.ser.reset_input_buffer()
        v = self.cmd("v")
        if not v.startswith("pe-bridge"):
            raise HostError(f"no bridge on {port}: {v!r}")

    def cmd(self, line, timeout=None):
        old = self.ser.timeout
        if timeout is not None:
            self.ser.timeout = timeout
        try:
            self.ser.write((line + "\n").encode())
            while True:
                r = self.ser.readline().decode(errors="replace").strip()
                if not r:
                    raise HostError(f"bridge timeout on {line.split()[0]!r}")
                if r.startswith("ok"):
                    return r[2:].strip()
                if r.startswith("err"):
                    raise HostError(f"bridge: {r}")
                # anything else is debug output from the bridge: ignore
        finally:
            self.ser.timeout = old

    def xfer(self, data):
        return bytes.fromhex(self.cmd("x " + bytes(data).hex()))

    def reset(self):
        self.cmd("rst")

    def attn(self):
        return self.cmd("a") == "1"

    def close(self):
        self.ser.close()


class FtdiTransport(Transport):
    """FT232H/FT2232H in MPSSE SPI mode (pyftdi). AD0 SCK, AD1 MOSI, AD2 MISO, AD3 CS,
    AD4 -> board reset (JD2), AD5 <- ATTN (JD9)."""

    def __init__(self, url="ftdi://ftdi:232h/1", freq=1e6):
        from pyftdi.spi import SpiController
        self.ctrl = SpiController()
        self.ctrl.configure(url)
        self.spi = self.ctrl.get_port(cs=0, freq=freq, mode=0)
        self.gpio = self.ctrl.get_gpio()
        self.gpio.set_direction(0x30, 0x10)       # AD4 out, AD5 in
        self.gpio.write(0x10)

    def xfer(self, data):
        return bytes(self.spi.exchange(bytes(data), duplex=True))

    def reset(self):
        self.gpio.write(0x00)
        time.sleep(0.01)
        self.gpio.write(0x10)
        time.sleep(0.01)

    def attn(self):
        return bool(self.gpio.read() & 0x20)

    def close(self):
        self.ctrl.terminate()


class JtagTransport(Transport):
    """One USER4 DR scan per SPI frame (bit layout: fpga/common/jtag_host.v).

    cmd is the program that does the scans: xsdb with board/jtag_bridge.tcl, or the simulation
    in board/jtag_sim, which speaks the same line protocol."""

    SYNC_IN = f"{0xA55A:016b}"
    SYNC_OUT = f"{0xC33C:016b}"
    PAD = "0" * 16
    MAX_TCK = 2_000_000

    def __init__(self, cmd, start_timeout=600, timeout=30):
        self.timeout = timeout
        self.is_sim = False
        self.lines = queue.Queue()
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, text=True, bufsize=1)
        threading.Thread(target=self._reader, daemon=True).start()
        try:
            self.is_sim = self._reply(start_timeout, "start") == "sim"
            self.info = self.cmd(f"open {self.MAX_TCK}", 120)
            self.reset()
        except Exception:
            self.close()
            raise

    def _reader(self):
        for line in self.proc.stdout:
            self.lines.put(line)
        self.lines.put(None)

    def _reply(self, timeout, what):
        end = time.time() + timeout
        seen = []
        while True:
            try:
                line = self.lines.get(timeout=max(0.01, end - time.time()))
            except queue.Empty:
                raise HostError(f"JTAG helper: no answer to {what!r}. {' | '.join(seen[-5:])}") from None
            if line is None:
                raise HostError(f"JTAG helper stopped. {' | '.join(seen[-5:])}")
            # xsdb may print its prompt or progress text in front of a reply
            if "@@ok" in line:
                return line.split("@@ok", 1)[1].strip()
            if "@@err" in line:
                raise HostError("JTAG: " + line.split("@@err", 1)[1].strip())
            if line.strip():
                seen.append(line.strip())

    def cmd(self, line, timeout=None):
        try:
            self.proc.stdin.write(line + "\n")
            self.proc.stdin.flush()
        except OSError as e:
            raise HostError(f"JTAG helper stopped: {e}") from None
        return self._reply(timeout or self.timeout, line.split()[0])

    def frame(self, data, rst=0):
        """One scan. Returns (attn, MISO bytes)."""
        mosi = "".join(f"{b:08b}" for b in data)
        if len(mosi) > 0x1FFF:
            raise HostError(f"frame too long: {len(data)} bytes")
        tx = self.PAD + self.SYNC_IN + f"{rst:d}00{len(mosi):013b}" + mosi + self.PAD
        rx = self.cmd("scan " + tx)
        at = rx.find(self.SYNC_OUT)
        body = rx[at + 16:at + 17 + len(mosi)]
        if at < 0 or len(body) != len(mosi) + 1:
            raise HostError("no answer from the FPGA's JTAG bridge: is the current top_zed.bit loaded, "
                            "SW1 off and BTNC released?")
        return body[0] == "1", bytes(int(body[1 + i:9 + i], 2) for i in range(0, len(mosi), 8))

    def xfer(self, data):
        return self.frame(data)[1]

    def reset(self):
        self.frame(b"", rst=1)
        self.sleep(0.00001 if self.is_sim else 0.005)
        self.frame(b"", rst=0)
        self.sleep(0.00001 if self.is_sim else 0.005)

    def attn(self):
        return self.frame(b"")[0]

    def sleep(self, seconds):
        if self.is_sim:
            self.cmd(f"idle {int(seconds * 1e9) + 1}", 600)
        else:
            time.sleep(seconds)

    def close(self):
        if self.proc.poll() is None:
            try:
                self.proc.stdin.write("quit\n")
                self.proc.stdin.flush()
                self.proc.wait(10)
            except (OSError, subprocess.TimeoutExpired):
                self.proc.kill()


def find_xsdb(arg=""):
    """The argument of --link jtag:, $XSDB, PATH, then the usual Vivado folders."""
    exe = "xsdb.bat" if os.name == "nt" else "xsdb"
    for c in (arg, os.environ.get("XSDB", "")):
        if c:
            if Path(c).is_file():
                return c
            raise HostError(f"xsdb not found at {c}")
    if shutil.which(exe):
        return shutil.which(exe)
    roots = [f"{d}:/{v}" for d in "CDEF" for v in ("Xilinx", "Vivado", "AMDDesignTools")] if os.name == "nt" \
        else ["/opt/Xilinx", "/tools/Xilinx"]
    for r in roots:
        for pat in (f"*/Vivado/bin/{exe}", f"Vivado/*/bin/{exe}"):
            hits = sorted(Path(r).glob(pat)) if Path(r).is_dir() else []
            if hits:
                return str(hits[-1])
    raise HostError("xsdb not found: use --link jtag:<path to xsdb>")


# --------------------------------------------------------------------------- host
class Host:
    """The SPI command set of src/host_spi.v."""

    def __init__(self, link, clk_hz=48e6):
        self.link = link
        self.clk_hz = clk_hz

    # raw frames -----------------------------------------------------------------
    def xfer(self, data):
        rx = self.link.xfer(bytes(data))
        if len(rx) != len(data):
            raise HostError(f"short transfer {len(rx)}/{len(data)}")
        return list(rx)

    def id(self):
        return self.xfer([K.HC_ID, 0, 0, 0, 0])[1:]

    def wr_mem(self, cmd, addr, words, chunk=256):
        for i in range(0, len(words), chunk):
            part = words[i:i + chunk]
            a = addr + i
            data = [cmd, a >> 8, a & 0xFF]
            for w in part:
                data += [w >> 8 & 0xFF, w & 0xFF]
            self.xfer(data)

    def rd_mem(self, cmd, addr, n, chunk=256):
        out = []
        for i in range(0, n, chunk):
            m = min(chunk, n - i)
            a = addr + i
            rx = self.xfer([cmd, a >> 8, a & 0xFF, 0] + [0] * (2 * m))
            out += [rx[4 + 2 * j] << 8 | rx[5 + 2 * j] for j in range(m)]
        return out

    def wr_imem(self, addr, words):
        self.wr_mem(K.HC_WR_IMEM, addr, words)

    def rd_imem(self, addr, n):
        return self.rd_mem(K.HC_RD_IMEM, addr, n)

    def wr_dmem(self, addr, words):
        self.wr_mem(K.HC_WR_DMEM, addr, words)

    def rd_dmem(self, addr, n):
        return self.rd_mem(K.HC_RD_DMEM, addr, n)

    def wr_csr(self, t, csr, v):
        self.xfer([K.HC_WR_CSR, t, csr, v >> 8 & 0xFF, v & 0xFF])

    def rd_csr(self, t, csr):
        rx = self.xfer([K.HC_RD_CSR, t, csr, 0, 0, 0])
        return rx[4] << 8 | rx[5]

    def run(self, mask):
        self.xfer([K.HC_RUN, mask])

    def halt(self, mask=0xF):
        self.xfer([K.HC_HALT, mask])

    def set_pc(self, t, pc):
        self.xfer([K.HC_SET_PC, t, pc >> 8, pc & 0xFF])

    def status(self):
        return self.xfer([K.HC_STATUS, 0, 0, 0, 0, 0])[2:]

    def running(self):
        """Bit mask of threads still running (test.py uses STATUS byte 3 bits [3:0])."""
        return self.status()[3] & 0xF

    def rd_thread(self, t, idx):
        rx = self.xfer([K.HC_RD_THREAD, t, idx, 0, 0, 0])
        return rx[4] << 8 | rx[5]

    def wr_thread(self, t, idx, v):
        self.xfer([K.HC_WR_THREAD, t, idx, v >> 8 & 0xFF, v & 0xFF])

    # helpers ------------------------------------------------------------------------
    def sleep(self, seconds):
        self.link.sleep(seconds)

    def cycles(self, n):
        self.link.sleep(n / self.clk_hz)

    def clean(self):
        """Halt everything and put pins and ports back to reset values, so one test cannot
        leave a driven pin behind for the next. Uses only host CSR writes."""
        self.halt(0xF)
        self.wr_csr(0, K.CSR_ROMSEL, 0)
        self.wr_csr(0, K.CSR_LA_CTRL, 2)                  # STOP the LA if it runs
        # HALT does not stop a port, and port config CSRs ignore writes while it is BUSY, so
        # every thread runs STOP / FLUSH / CLRFLAGS once from a scratch spot at the top of IMEM
        stop = assemble(".org 0x3F8\nstop\nflush\nclrflags 0x7F\nhalt")
        self.wr_imem(0x3F8, [stop[a] for a in sorted(stop)])
        for t in range(4):
            self.set_pc(t, 0x3F8)
        self.run(0xF)
        self.cycles(200)
        self.halt(0xF)
        for t in range(4):
            self.wr_csr(t, K.CSR_POE, 0)
            self.wr_csr(t, K.CSR_PMODE, 0)
        for c in (K.CSR_PINOWN_LO, K.CSR_PINOWN_HI, K.CSR_ODEN, K.CSR_FILT, K.CSR_ATTN_EN):
            self.wr_csr(0, c, 0)

    def load(self, src, pcs):
        """Assemble, write IMEM, read it back, set the PCs. pcs: {thread: pc}."""
        prog = assemble(src)
        words = [prog.get(a, 0) for a in range(max(prog) + 1)]
        self.wr_imem(0, words)
        back = self.rd_imem(0, len(words))
        if back != words:
            bad = [a for a, (w, r) in enumerate(zip(words, back)) if w != r]
            raise HostError(f"IMEM readback mismatch at {bad[:8]}")
        for t, pc in pcs.items():
            self.set_pc(t, pc)
        return words

    def wait_halt(self, mask, timeout_s, poll_s=0.002):
        n = max(1, int(timeout_s / poll_s))
        for _ in range(n):
            if self.running() & mask == 0:
                return True
            self.sleep(poll_s)
        return self.running() & mask == 0

    # logic analyzer (docs/la.md) ----------------------------------------------------
    LA_BASE = 256                     # DMEM words 256-511 = halfwords 512-1023
    LA_SZ = 8                         # 2^8 = 256 words

    def la_arm(self, mask, pre=0, sample=False):
        self.wr_csr(0, K.CSR_LA_CTRL, 2)
        self.wr_csr(0, K.CSR_LA_CFG, (pre & 0xFF) << 8 | self.LA_SZ << 1 | int(sample))
        self.wr_csr(0, K.CSR_LA_MASK, mask)
        self.wr_csr(0, K.CSR_LA_BASE, self.LA_BASE)
        self.wr_csr(0, K.CSR_LA_POST, 0)
        self.wr_csr(0, K.CSR_LA_CTRL, 1)

    def la_read(self, pre=0):
        """Stop the LA and return [(cycle, pins, kind, tag)] in time order. Cycle 0 is the
        first word after ARM. kind 'e' event, 'm' marker."""
        self.wr_csr(0, K.CSR_LA_CTRL, 2)
        for _ in range(50):
            if not self.rd_csr(0, K.CSR_LA_CTRL) & 0x10:
                break
            self.sleep(0.001)
        ctrl = self.rd_csr(0, K.CSR_LA_CTRL)
        ptr = self.rd_csr(0, K.CSR_LA_PTR) & 0x1FF
        n = 1 << self.LA_SZ
        wrap = bool(ctrl & 0x8)
        raw = self.rd_dmem(2 * self.LA_BASE, 2 * n)
        order = [(ptr + i) % n for i in range(n)] if wrap else list(range(ptr))
        t, out = 0, []
        for k in order:
            lo, hi = raw[2 * k], raw[2 * k + 1]
            t += (lo & 0x7FFF) * (pre + 1)
            if lo & 0x8000:
                out.append((t, None, "m", hi >> 8))
            else:
                out.append((t, hi, "e", None))
        return out, {"overflow": bool(ctrl & 0x4), "wrapped": wrap}


def open_link(spec, clk_hz):
    """'pico:/dev/ttyACM0', 'pico:COM5', 'ftdi:ftdi://ftdi:232h/1', 'jtag:'"""
    kind, _, arg = spec.partition(":")
    if kind == "pico":
        return PicoTransport(arg)
    if kind == "ftdi":
        return FtdiTransport(arg or "ftdi://ftdi:232h/1")
    if kind == "jtag":
        return JtagTransport([find_xsdb(arg), str(Path(__file__).resolve().parent / "jtag_bridge.tcl")])
    if kind == "jtagsim":
        return JtagTransport(["vvp", "-n", arg])
    raise HostError(f"unknown link {spec!r}")
