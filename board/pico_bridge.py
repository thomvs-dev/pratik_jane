# SPDX-License-Identifier: Apache-2.0
# MicroPython (>= 1.25 for machine.I2CTarget) on a Raspberry Pi Pico or Pico 2.
# Copy to the board as main.py:  mpremote cp board/pico_bridge.py :main.py
#
# One USB cable from the laptop gives three things:
#   1. the chip's host SPI (mode 0) plus reset and ATTN      -> board/pe_host.py PicoTransport
#   2. a UART partner (hardware UART0)                       -> board/partners.py PicoPartner
#   3. an I2C target with a 256-byte memory (I2C1)           -> PicoPartner
#
# Wiring (ZedBoard, SW2 = 1 so the host is on JD; all 3.3 V; connect GND):
#   GP2 SCK  -> JD3      GP3 MOSI -> JD7     GP4 MISO <- JD8    GP5 CS_n -> JD4
#   GP6 RST  -> JD2      GP7 ATTN <- JD9
#   GP0 UART TX -> JA1 (ui0, chip RX)        GP1 UART RX <- JC1 (uio0, chip TX)
#   GP14 SDA <-> JC3 (uio2)   GP15 SCL <-> JC4 (uio3), 4.7 kohm pull-ups to 3V3 on both
#
# Protocol: one ASCII line per command, reply "ok <hex>" or "err <text>".
#   v                 version
#   x <hex>           SPI transfer (CS low for the whole frame), returns the MISO bytes
#   rst               reset pulse          a      ATTN level
#   ub <baud>         open UART            uw <hex>   send     ur <n> <ms>   read up to n bytes
#   it <addr> <size>  start I2C target     im     read its memory     iw <off> <hex>  write it
import sys
import time
from machine import SPI, UART, Pin

VERSION = "pe-bridge 1"

spi = SPI(0, baudrate=1_000_000, polarity=0, phase=0, bits=8, firstbit=SPI.MSB,
          sck=Pin(2), mosi=Pin(3), miso=Pin(4))
cs = Pin(5, Pin.OUT, value=1)
rst = Pin(6, Pin.OUT, value=1)
attn = Pin(7, Pin.IN, Pin.PULL_DOWN)
uart = None
tgt = None
mem = bytearray(256)


def do(line):
    global uart, tgt, mem
    p = line.split()
    if not p:
        return ""
    c = p[0]
    if c == "v":
        return VERSION
    if c == "x":
        tx = bytes.fromhex(p[1]) if len(p) > 1 else b""
        rx = bytearray(len(tx))
        cs(0)
        spi.write_readinto(tx, rx)
        cs(1)
        return rx.hex()
    if c == "rst":
        rst(0)
        time.sleep_ms(5)
        rst(1)
        time.sleep_ms(5)
        return ""
    if c == "a":
        return str(attn())
    if c == "ub":
        uart = UART(0, baudrate=int(p[1]), bits=8, parity=None, stop=1,
                    tx=Pin(0), rx=Pin(1), rxbuf=2048, timeout=0)
        while uart.any():
            uart.read()
        return ""
    if c == "uw":
        uart.write(bytes.fromhex(p[1]))
        uart.flush()
        return ""
    if c == "ur":
        n, ms = int(p[1]), int(p[2])
        out = b""
        t0 = time.ticks_ms()
        while len(out) < n and time.ticks_diff(time.ticks_ms(), t0) < ms:
            if uart.any():
                out += uart.read(min(uart.any(), n - len(out)))
        return out.hex()
    if c == "it":
        from machine import I2CTarget
        if tgt:
            tgt.deinit()
        mem = bytearray(int(p[2]))
        tgt = I2CTarget(1, int(p[1]), mem=mem, scl=Pin(15), sda=Pin(14))
        return ""
    if c == "im":
        return bytes(mem).hex()
    if c == "iw":
        off, d = int(p[1]), bytes.fromhex(p[2])
        mem[off:off + len(d)] = d
        return ""
    raise ValueError("unknown command " + c)


while True:
    line = sys.stdin.readline()
    try:
        r = do(line.strip())
        print("ok " + r)
    except Exception as e:  # noqa: BLE001  (report anything to the laptop)
        print("err " + repr(e))
