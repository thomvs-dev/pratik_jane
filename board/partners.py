# SPDX-License-Identifier: Apache-2.0
"""The other side of each protocol: what the emulator talks to during a board test.

A partner is independent of the chip, so a pass means the chip spoke the protocol to a real
device and not only to itself:

  PicoPartner     the Pico running board/pico_bridge.py (same USB cable as PicoTransport):
                  hardware UART and the RP2040/RP2350 I2C block as an I2C target with memory
  SerialPartner   any 3.3 V USB-UART adapter (pyserial) for the UART tests only
  SPI             jumper loopback (MOSI -> MISO) plus the on-chip logic analyzer, decoded in
                  Python (tests.py); or a real SPI flash for the JEDEC ID test

The SimPartner in board/sim/test_board.py implements the same calls with cocotb models.
"""
import time


class Partner:
    has_uart = False
    has_i2c = False

    def uart_open(self, baud):
        raise NotImplementedError

    def uart_write(self, data):
        raise NotImplementedError

    def uart_read(self, n, timeout_s):
        """Up to n bytes, waiting at most timeout_s."""
        raise NotImplementedError

    def i2c_target(self, addr, size=256):
        raise NotImplementedError

    def i2c_mem(self):
        raise NotImplementedError

    def i2c_set(self, off, data):
        raise NotImplementedError


class PicoPartner(Partner):
    has_uart = True
    has_i2c = True

    def __init__(self, pico_transport):
        self.p = pico_transport

    def uart_open(self, baud):
        self.p.cmd(f"ub {int(baud)}")

    def uart_write(self, data):
        self.p.cmd("uw " + bytes(data).hex())

    def uart_read(self, n, timeout_s):
        r = self.p.cmd(f"ur {n} {int(timeout_s * 1000)}", timeout=timeout_s + 2)
        return bytes.fromhex(r)

    def i2c_target(self, addr, size=256):
        self.p.cmd(f"it {addr} {size}")

    def i2c_mem(self):
        return bytes.fromhex(self.p.cmd("im"))

    def i2c_set(self, off, data):
        self.p.cmd(f"iw {off} {bytes(data).hex()}")


class SerialPartner(Partner):
    has_uart = True

    def __init__(self, port):
        import serial
        self.port = port
        self.ser = None
        self.serial = serial

    def uart_open(self, baud):
        if self.ser:
            self.ser.close()
        self.ser = self.serial.Serial(self.port, int(baud), timeout=0.05)
        self.ser.reset_input_buffer()

    def uart_write(self, data):
        self.ser.write(bytes(data))
        self.ser.flush()

    def uart_read(self, n, timeout_s):
        end = time.time() + timeout_s
        out = b""
        while len(out) < n and time.time() < end:
            out += self.ser.read(n - len(out))
        return out


class NoPartner(Partner):
    pass
