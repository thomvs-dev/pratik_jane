# SPDX-License-Identifier: Apache-2.0
"""Per-protocol board tests. Each test loads firmware over the host SPI, lets a partner device
play the other side, and checks the result twice where it can:

  1. end to end: the partner (or the chip's DMEM) holds the expected bytes;
  2. on the wire: the on-chip logic analyzer (docs/la.md) records the pins, and a Python
     decoder written from the protocol spec (not from the RTL) decodes the capture and checks
     framing, mode and timing against the ideal divider.

Pin plan (Pmod letters for the ZedBoard image, see board/README.md):
  UART  TX O0 = uio0 (JC1)        RX I8 = ui0 (JA1)
  I2C   SDA O2/I2 = uio2 (JC3)    SCL O3/I3 = uio3 (JC4), open drain, external pull-ups
  SPI   MOSI O4 = uio4 (JC7)      SCK O5 = uio5 (JC8)   CS O6 = uio6 (JC9)   MISO I9 = ui1 (JA2)
        loopback jumper JC7 -> JA2 for the SPI test
  ORDER O1 = uio1 (JC2)           output pin of the tick-to-trade demo
"""
import random
from dataclasses import dataclass, field

import pe_consts as K

PM_TX = K.PM_SHIFT | 1 << 3 | 1 << 14
PM_RX = K.PM_SHIFT | 1 << 3 | 1 << 9 | 1 << 10 | 1 << 13 | 1 << 14


@dataclass
class Result:
    name: str
    ok: bool
    detail: str = ""
    metrics: dict = field(default_factory=dict)


def divider(clk_hz, rate):
    """(PDIV, PFRAC) for one bit (SHIFT) or one half SCK period (SYNC) at rate Hz."""
    p = round(clk_hz / rate * 16)
    return p >> 4, p & 15


def ld16(r, v):
    return f"ldi {r}, {v & 0xFF}\n        ldih {r}, {v >> 8 & 0xFF}"


# --------------------------------------------------------------------------- LA decoding
def level_at(events, bit, t):
    """Pin level at cycle t from an LA capture (last event word at or before t)."""
    v = None
    for te, pins, kind, _ in events:
        if kind != "e":
            continue
        if te > t:
            break
        v = pins >> bit & 1
    return v


def edges(events, bit):
    """[(cycle, new_level)] for one input pin."""
    out, last = [], None
    for t, pins, kind, _ in events:
        if kind != "e":
            continue
        v = pins >> bit & 1
        if last is not None and v != last:
            out.append((t, v))
        last = v
    return out


def uart_decode(events, bit, bit_cycles):
    """8N1 decoder on LA events. Returns [(start_cycle, byte, stop_ok)]."""
    fr, busy_until = [], -1
    for t, v in edges(events, bit):
        if v == 0 and t > busy_until:
            b = 0
            for i in range(8):
                b |= (level_at(events, bit, t + int((1.5 + i) * bit_cycles)) or 0) << i
            stop = level_at(events, bit, t + int(9.5 * bit_cycles))
            fr.append((t, b, stop == 1))
            busy_until = t + int(9.5 * bit_cycles)
    return fr


def frame_timing(events, bit, unit):
    """UART TX timing inside each frame: measured cycles per bit, and the worst distance of an
    edge from the ideal fractional divider (bit k starts ceil(k * unit) cycles after the start
    edge, docs/ports.md), in cycles. Gaps between frames are not counted."""
    es = [t for t, _ in edges(events, bit)]
    num = den = 0
    worst = 0.0
    for t0, _, _ in uart_decode(events, bit, unit):
        for t in es:
            if t0 < t < t0 + 9.5 * unit:
                k = round((t - t0) / unit)
                worst = max(worst, abs((t - t0) - k * unit))
                num += t - t0
                den += k
    return (num / den if den else 0.0), worst


def burst_timing(edge_times, unit):
    """SCK half period from edges inside a byte (gaps between bytes are skipped)."""
    num = den = 0
    worst = 0.0
    for a, b in zip(edge_times, edge_times[1:]):
        if b - a > 1.5 * unit:
            continue
        num += b - a
        den += 1
        worst = max(worst, abs((b - a) - unit))
    return (num / den if den else 0.0), worst


# --------------------------------------------------------------------------- tests
def t_link(h, p, cfg):
    """ID, build stamp and SRAM/BRAM read/write over the host SPI."""
    ident = h.id()
    ok = ident[:3] == [0x50, 0x45, 0x00]
    stamp = h.rd_dmem(1020, 4)
    h.clean()
    rnd = random.Random(1)
    words = [rnd.randrange(65536) for _ in range(300)]
    h.wr_imem(0x100, words)
    im = h.rd_imem(0x100, len(words)) == words
    h.wr_dmem(0x000, words[:200])
    dm = h.rd_dmem(0x000, 200) == words[:200]
    det = (f"ID {' '.join(f'{b:02x}' for b in ident)}, stamp seed {stamp[0]:04x}{stamp[1]:04x} "
           f"commit {stamp[2]:04x}{stamp[3]:04x}, IMEM {'ok' if im else 'BAD'}, DMEM {'ok' if dm else 'BAD'}")
    return Result("link", ok and im and dm, det, {"isa_version": ident[3]})


def t_bootrom(h, p, cfg):
    """Boot ROM UART hello + echo (docs/bootrom.md). Needs a reset first: ROMSEL = 1."""
    if not p.has_uart:
        return Result("bootrom", False, "skipped: no UART partner")
    try:
        h.link.reset()
    except Exception as e:  # noqa: BLE001
        return Result("bootrom", False, f"skipped: {e}")
    baud = cfg.get("baud", 115200)
    r6 = round(h.clk_hz / baud)
    p.uart_open(h.clk_hz / r6)
    for t in range(2):
        h.wr_thread(t, 6, r6)
    h.set_pc(1, 22)
    h.run(0x3)
    hello = p.uart_read(3, 0.5)
    msg = b"echo \x00\xff\x5a"
    p.uart_write(msg)
    back = p.uart_read(len(msg), 0.5)
    h.halt(0xF)
    ok = hello == b"PE\n" and back == msg
    return Result("bootrom", ok, f"hello {hello!r}, echo {back!r}")


def uart_fw(clk_hz, baud, n_tx, n_rx):
    pdiv, pfrac = divider(clk_hz, baud)
    return f"""
        ldi r1, 0x10                    ; T0: UART TX on O0 = uio0
        csrw r1, POUTWIN
        {ld16('r1', PM_TX)}
        csrw r1, PMODE
        {ld16('r1', pdiv)}
        csrw r1, PDIV
        ldi r1, {pfrac}
        csrw r1, PFRAC
        setoe 1
        {ld16('r3', 0x100)}
        ldi r5, {n_tx}
    tl: ld r2, [r3+0]
        add r2, r2, r2
        bset r2, 9
        push r2
        start_tx 10
        addi r3, r3, 1
        djnz r5, tl
    tw: csrr r6, PSTAT
        btst r6, 6
        bnz tw
        halt

        .org 0x80
        ldi r1, 0x18                    ; T1: UART RX on I8 = ui0
        csrw r1, PINWIN
        {ld16('r1', PM_RX)}
        csrw r1, PMODE
        {ld16('r1', pdiv)}
        csrw r1, PDIV
        ldi r1, {pfrac}
        csrw r1, PFRAC
        {ld16('r3', 0x180)}
        ldi r5, {n_rx}
        ldi r6, 0xFF
        start_rx 10
    rl: pull r4
        st r4, [r3+32]
        srli r4, 1
        and r4, r4, r6
        st r4, [r3+0]
        addi r3, r3, 1
        djnz r5, rl
        stop
        halt
    """


def t_uart(h, p, cfg, baud):
    name = f"uart@{baud}"
    if not p.has_uart:
        return Result(name, False, "skipped: no UART partner")
    h.clean()
    tx = list(b"PE uart ") + [0x00, 0xFF, 0x55, 0xAA]
    rx = list(b"laptop  ") + [0x01, 0x80, 0xA5, 0x5A]
    pdiv, pfrac = divider(h.clk_hz, baud)
    unit = (pdiv * 16 + pfrac) / 16
    p.uart_open(baud)
    h.load(uart_fw(h.clk_hz, baud, len(tx), len(rx)), {0: 0, 1: 0x80})
    h.wr_dmem(0x100, tx)
    h.la_arm(1 << 0 | 1 << 8)
    h.run(0x3)
    h.cycles(200 * unit)
    p.uart_write(bytes(rx))
    frame_s = 10 / baud
    got = p.uart_read(len(tx), 0.2 + 3 * len(tx) * frame_s)
    halted = h.wait_halt(0x3, 0.005 + 2 * len(rx) * frame_s, poll_s=frame_s)
    chip_rx = h.rd_dmem(0x180, len(rx))
    ev, la = h.la_read()
    wire_tx = [b for _, b, _ in uart_decode(ev, 0, unit)]
    wire_rx = [b for _, b, _ in uart_decode(ev, 8, unit)]
    meas, worst = frame_timing(ev, 0, unit)
    m = {"baud_set": baud, "baud_divider": h.clk_hz / unit,
         "baud_measured": h.clk_hz / meas if meas else 0, "worst_edge_err_cycles": worst,
         "la_overflow": la["overflow"]}
    checks = {
        "partner got chip TX": got == bytes(tx),
        "chip got partner TX": chip_rx == rx,
        "LA decode of TX": wire_tx == tx,
        "LA decode of RX": wire_rx == rx,
        "edges within 1 cycle of divider": worst <= 1.0,
        "threads halted": halted,
    }
    bad = [k for k, v in checks.items() if not v]
    det = "all checks pass" if not bad else "FAILED: " + ", ".join(bad) + f" (partner got {got!r}, chip got {chip_rx})"
    return Result(name, not bad, det, m)


def spi_fw(clk_hz, sck_hz, cpol, cpha, n, base=0x100):
    pdiv, pfrac = divider(clk_hz, 2 * sck_hz)
    pm = K.PM_SYNC_MASTER | cpol << 7 | cpha << 8
    return f"""
        ldi r1, 0x34                    ; O4 MOSI, O5 SCK (PCLKPIN 1), O6 CS (gout bit 2)
        csrw r1, POUTWIN
        ldi r1, 0x19                    ; MISO = I9 = ui1
        csrw r1, PINWIN
        ldi r1, 1
        csrw r1, PCLKPIN
        {ld16('r1', pm)}
        csrw r1, PMODE
        {ld16('r1', pdiv)}
        csrw r1, PDIV
        ldi r1, {pfrac}
        csrw r1, PFRAC
        setp 4
        setoe 7
        setp 0
        {ld16('r3', base)}
        ldi r5, {n}
    l:  ld r2, [r3+0]
        push r2
        start_txrx 8
        pull r4
        st r4, [r3+32]
        addi r3, r3, 1
        djnz r5, l
        setp 4
        halt
    """


def spi_decode(events, cpol, cpha, mosi=4, sck=5, cs=6, miso=9):
    """Decode SPI from the LA: sample on the edge the mode says. Returns (mosi, miso) bytes."""
    lead = 1 if cpol == 0 else 0           # level after a leading edge
    samp = lead if cpha == 0 else 1 - lead
    mo, mi, bm, bi, nb = [], [], 0, 0, 0
    last = None
    for t, pins, kind, _ in events:
        if kind != "e":
            continue
        s = pins >> sck & 1
        if pins >> cs & 1:
            bm = bi = nb = 0
        elif last is not None and s != last and s == samp:
            bm = bm << 1 | pins >> mosi & 1
            bi = bi << 1 | pins >> miso & 1
            nb += 1
            if nb == 8:
                mo.append(bm)
                mi.append(bi)
                bm = bi = nb = 0
        last = s
    return mo, mi


def spi_zero_hold(events, cpol, cpha, mosi=4, sck=5, cs=6):
    """Sampling SCK edges in the same LA word as a MOSI change (both pins pass identical
    synchronisers, so the same word means the same cycle at the pins)."""
    lead = 1 if cpol == 0 else 0
    samp = lead if cpha == 0 else 1 - lead
    n, last = 0, None
    for t, pins, kind, _ in events:
        if kind != "e":
            continue
        if last is not None:
            s_chg = (pins ^ last) >> sck & 1
            m_chg = (pins ^ last) >> mosi & 1
            if s_chg and m_chg and (pins >> sck & 1) == samp and not last >> cs & 1:
                n += 1
        last = pins
    return n


def t_spi(h, p, cfg, mode):
    """SPI master in one mode, MOSI looped to MISO by a jumper, checked by the LA decoder."""
    cpol, cpha = mode >> 1, mode & 1
    name = f"spi mode{mode}"
    sck = cfg.get("sck_hz", 1e6)
    h.clean()
    tx = [0x9F, 0x00, 0xA5, 0x3C, 0x81, 0x7E, 0x55, 0xC3]
    h.load(spi_fw(h.clk_hz, sck, cpol, cpha, len(tx)), {0: 0})
    h.wr_dmem(0x100, tx)
    h.la_arm(1 << 4 | 1 << 5 | 1 << 6 | 1 << 9)
    h.run(0x1)
    halted = h.wait_halt(0x1, 0.1)
    back = h.rd_dmem(0x120, len(tx))
    ev, la = h.la_read()
    mo, mi = spi_decode(ev, cpol, cpha)
    sck_e = [t for t, _ in edges(ev, 5)]
    pdiv, pfrac = divider(h.clk_hz, 2 * sck)
    half, worst = burst_timing(sck_e, (pdiv * 16 + pfrac) / 16)
    cs_fall = next((t for t, v in edges(ev, 6) if v == 0), None)
    idle = level_at(ev, 5, cs_fall) if cs_fall is not None else None
    # hold time: a slave samples MOSI on the edge; count sampling edges where MOSI changes in
    # the same cycle (zero hold at the pad)
    hold0 = spi_zero_hold(ev, cpol, cpha)
    checks = {
        "loopback MISO == MOSI": back == tx,
        "LA decode MOSI": mo == tx,
        "LA decode MISO": mi == tx,
        f"SCK idles at CPOL={cpol}": idle == cpol,
        "MOSI held after every sampling edge": hold0 == 0,
        "halted": halted,
    }
    bad = [k for k, v in checks.items() if not v]
    m = {"sck_hz_measured": h.clk_hz / (2 * half) if half else 0, "worst_edge_err_cycles": worst,
         "zero_hold_edges": hold0, "la_overflow": la["overflow"]}
    det = "all checks pass" if not bad else "FAILED: " + ", ".join(bad) + f" (read {back}, LA {mo}/{mi})"
    return Result(name, not bad, det, m)


def i2c_fw(ops, half):
    """I2C master on SDA = O2/I2, SCL = O3/I3 (open drain, filtered). Window O0-O3, bits 2-3,
    so O0 (UART TX) is never driven by this port (goe bits 0-1 stay 0). Same shape as
    test/test.py i2c_master_fw, moved to the board pins."""
    L = ["ldi r1, 0x40", "csrw r1, POUTWIN", "ldi r1, 0x22", "csrw r1, PINWIN",
         "ldi r1, 12", "csrw r1, ODEN", "csrw r1, FILT", "setp 12", "setoe 12"]
    n = [0]

    def dly():
        n[0] += 1
        return [f"ldi r6, {half}", f"dl{n[0]}: djnz r6, dl{n[0]}"]

    def clock(sda, read_to=False):
        out = [f"setp {sda << 2}"] + dly() + [f"setp {sda << 2 | 8}", "wait high, 3"] + dly()
        if read_to:
            out += ["inp r4", "andi r4, 1", "add r5, r5, r5", "or r5, r5, r4"]
        return out + [f"setp {sda << 2}"]

    for op in ops:
        if op[0] == "start":
            L += ["setp 12"] + dly() + ["setp 8"] + dly() + ["setp 0"]
        elif op[0] == "stop":
            L += ["setp 0"] + dly() + ["setp 8", "wait high, 3"] + dly() + ["setp 12"]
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


def t_i2c(h, p, cfg):
    """I2C master against a real I2C target (the Pico's I2C block, memory mode, address 0x50):
    write two registers, read two preset ones back, and probe an absent address for a NACK."""
    if not p.has_i2c:
        return Result("i2c", False, "skipped: no I2C partner")
    h.clean()
    a = 0x50
    p.i2c_target(a, 256)
    p.i2c_set(0x20, b"\x3c\xc3")
    half = cfg.get("i2c_half", 40)
    ops = [("start",), ("wbyte", a << 1, 0), ("wbyte", 0x10, 1), ("wbyte", 0xA7, 2),
           ("wbyte", 0x5C, 3), ("stop",),
           ("start",), ("wbyte", a << 1, 4), ("wbyte", 0x20, 5), ("stop",),
           ("start",), ("wbyte", a << 1 | 1, 6), ("rbyte", 7, False), ("rbyte", 8, True), ("stop",),
           ("start",), ("wbyte", (a + 1) << 1, 9), ("stop",)]
    h.load(i2c_fw(ops, half), {0: 0})
    h.la_arm(1 << 2 | 1 << 3)
    h.run(0x1)
    halted = h.wait_halt(0x1, 0.5)
    r = h.rd_dmem(0, 10)
    ev, la = h.la_read()
    mem = p.i2c_mem()
    scl = [t for t, v in edges(ev, 3) if v == 1]
    per = [b - a_ for a_, b in zip(scl, scl[1:]) if b - a_ < 4 * (scl[1] - scl[0] if len(scl) > 1 else 1)]
    f_scl = h.clk_hz / min(per) if per else 0
    checks = {
        "ACKs from target": r[0:7] == [0] * 7,
        "target memory written": mem[0x10:0x12] == b"\xa7\x5c",
        "read back preset bytes": r[7:9] == [0x3C, 0xC3],
        "NACK from absent address": r[9] == 1,
        "halted": halted,
    }
    bad = [k for k, v in checks.items() if not v]
    det = "all checks pass" if not bad else "FAILED: " + ", ".join(bad) + f" (dmem {r}, mem {mem[0x10:0x12].hex()})"
    return Result("i2c", not bad, det, {"scl_hz_max": f_scl, "la_overflow": la["overflow"]})


def t_isolation(h, p, cfg):
    """Thread isolation on hardware: T0's UART TX edges must land on exactly the same cycles
    (relative to its first edge) whether T1 runs SPI and T2 hammers DMEM or not."""
    baud = 921600
    pdiv, pfrac = divider(h.clk_hz, baud)
    unit = (pdiv * 16 + pfrac) / 16
    tx = list(b"isolation") + [0x00, 0xFF, 0x55]
    base_fw = uart_fw(h.clk_hz, baud, len(tx), 1).split(".org 0x80")[0]
    spi = spi_fw(h.clk_hz, 1e6, 0, 0, 24, base=0x140)
    busy = """
    b2: ld r1, [r0+0]
        st r1, [r0+1]
        jmp b2
    """
    runs = []
    for loaded in (False, True):
        h.clean()
        src = base_fw + "\n.org 0x80\n" + spi + "\n.org 0x100\n" + busy
        h.load(src, {0: 0, 1: 0x80, 2: 0x100})
        h.wr_dmem(0x100, tx)
        h.wr_dmem(0x140, list(range(24)))
        if loaded:
            h.wr_csr(0, K.CSR_PINOWN_LO, 0x1500)          # O4-O6 to port 1
        h.la_arm(1 << 0)
        h.run(0x7 if loaded else 0x1)
        h.wait_halt(0x1, 0.05)
        h.halt(0xF)
        ev, la = h.la_read()
        e = [t for t, _ in edges(ev, 0)]
        runs.append(([t - e[0] for t in e] if e else [], la["overflow"]))
    (a, oa), (b, ob) = runs
    ok = bool(a) and a == b and not oa and not ob
    det = (f"{len(a)} TX edges, identical with SPI + memory load on other threads" if ok else
           f"FAILED: {len(a)} vs {len(b)} edges, first difference at "
           f"{next((i for i, (x, y) in enumerate(zip(a, b)) if x != y), None)}, overflow {oa}/{ob}")
    return Result("isolation", ok, det, {"edges": len(a), "bit_cycles": unit})


def ttt_fw(clk_hz, baud):
    """Tick-to-trade in miniature. T1 receives bytes (each byte = a symbol id), looks the id up
    in a 256-entry watch table in DMEM, and on a hit raises event flag 1. T2 waits on the flag
    and pulses the ORDER pin O1. Every step is a fixed number of turns."""
    pdiv, pfrac = divider(clk_hz, baud)
    return f"""
        .org 0x80
        ldi r1, 0x18                    ; T1: RX on I8
        csrw r1, PINWIN
        {ld16('r1', PM_RX)}
        csrw r1, PMODE
        {ld16('r1', pdiv)}
        csrw r1, PDIV
        ldi r1, {pfrac}
        csrw r1, PFRAC
        ldi r6, 0xFF
        {ld16('r7', 0x100)}
        start_rx 10
    rl: pull r4
        srli r4, 1
        and r4, r4, r6
        add r5, r4, r7
        ld r2, [r5+0]
        btst r2, 0
        bz rl
        sev 1
        jmp rl

        .org 0x100
        ldi r1, 0x20                    ; T2: GPIO window O0-O1, owns O1 only
        csrw r1, POUTWIN
        setp 0
        setoe 2
    ol: wev 1
        setp 2
        nop
        nop
        setp 0
        jmp ol
    """


def t_tick_to_trade(h, p, cfg):
    """Feed symbol ids over UART; the chip fires ORDER (O1) for ids in its watch table. The LA
    timestamps both the wire and the ORDER pin on one clock, so latency and jitter are exact."""
    if not p.has_uart:
        return Result("tick-to-trade", False, "skipped: no UART partner")
    baud = cfg.get("baud", 115200)
    pdiv, pfrac = divider(h.clk_hz, baud)
    unit = (pdiv * 16 + pfrac) / 16
    rnd = random.Random(7)
    watch = set(rnd.sample(range(256), 40))
    stream = [rnd.randrange(256) for _ in range(16)]
    w = sorted(watch)
    for i, j in zip((1, 3, 6, 9, 12, 14), (0, 5, 9, 17, 23, 31)):
        stream[i] = w[j]
    h.clean()
    p.uart_open(baud)
    h.load(ttt_fw(h.clk_hz, baud), {1: 0x80, 2: 0x100})
    h.wr_dmem(0x100, [1 if s in watch else 0 for s in range(256)])
    h.wr_csr(0, K.CSR_PINOWN_LO, 0x0008)              # O1 to port 2
    h.la_arm(1 << 8 | 1 << 1)
    h.run(0x6)
    h.cycles(100 * unit)
    p.uart_write(bytes(stream))
    h.sleep(0.002 + 12 * len(stream) / baud)
    h.halt(0xF)
    ev, la = h.la_read()
    frames = uart_decode(ev, 8, unit)
    orders = [t for t, v in edges(ev, 1) if v == 1]
    exp = [f for f in frames if f[1] in watch]
    lat = []
    for (t0, b, _), to in zip(exp, orders):
        lat.append(to - t0)
    ok = [b for _, b, _ in frames] == stream and len(orders) == len(exp) and bool(lat)
    if lat:
        m = {"orders": len(orders), "expected": len(exp),
             "start_bit_to_order_cycles_min": min(lat),
             "start_bit_to_order_cycles_max": max(lat),
             "after_stop_bit_sample_cycles_min": min(lat) - 9.5 * unit,
             "jitter_cycles": max(lat) - min(lat),
             "jitter_ns": (max(lat) - min(lat)) / h.clk_hz * 1e9}
    else:
        m = {"orders": len(orders), "expected": len(exp)}
    det = (f"{len(orders)} orders for {len(exp)} watched ids in {len(stream)} messages"
           + ("" if ok else f"; FAILED (decoded {[b for _, b, _ in frames]})"))
    return Result("tick-to-trade", ok, det, m)


def all_tests(cfg):
    t = [("link", t_link), ("bootrom", t_bootrom)]
    for b in cfg.get("bauds", [9600, 115200, 921600]):
        t.append((f"uart@{b}", lambda h, p, c, b=b: t_uart(h, p, c, b)))
    for m in range(4):
        t.append((f"spi mode{m}", lambda h, p, c, m=m: t_spi(h, p, c, m)))
    t += [("i2c", t_i2c), ("isolation", t_isolation), ("tick-to-trade", t_tick_to_trade)]
    return t
