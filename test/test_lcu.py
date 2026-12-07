"""R6 directed line-coding tests (T-LCU) at core level.

Every test runs in lockstep with the model (retire trace, state, pins every cycle). The oracles
are written here from the protocol rules, not from docs/lcu.md's state machine:
  * USB: LSB-first bytes, a 0 stuffed after six 1s, NRZI from J, EOP = SE0 SE0 J
  * CAN: MSB-first frame (SOF..EOF, CRC15), the complement stuffed after five equal bits from
    SOF to the end of the CRC
  * 10BASE-T: IEEE 802.3 Manchester (1 = low then high), TP_IDL high after the last bit
TX is checked symbol by symbol on the pin wave; RX gets waveforms built by the same encoders,
on a slightly different bit clock, and must return the original bytes.
"""
import random

import cocotb

from test_core import K
from test_crc import rocksoft, setup_asm
from test_ports import WAIT_IDLE, ex_cycles, is_pctl, lit, pin_wave, port_run

PM_LSB, PM_RESYNC, PM_EDGE, PM_APULL, PM_APUSH, PM_IDLE1 = 1 << 3, 1 << 10, 1 << 11, 1 << 12, 1 << 13, 1 << 14


# ---------------------------------------------------------------- encoders (oracles)
def lsb_bits(data):
    return [b >> i & 1 for b in data for i in range(8)]


def usb_stuff(bits):
    out, run = [], 0
    for b in bits:
        if run == 6:
            out.append(0)
            run = 0
        out.append(b)
        run = run + 1 if b else 0
    if run == 6:
        out.append(0)
    return out


def nrzi(sym, level):
    out = []
    for s in sym:
        if s == 0:
            level ^= 1
        out.append(level)
    return out


def usb_wire(data):
    """(D+, D-) per bit time for a packet, FS idle J = (1, 0), EOP = SE0 SE0 J."""
    lv = nrzi(usb_stuff(lsb_bits(data)), 1)
    return [(v, 1 - v) for v in lv] + [(0, 0), (0, 0), (1, 0)]


def can_frame(ident, data):
    bits = [0] + [ident >> (10 - i) & 1 for i in range(11)] + [0, 0, 0] + [len(data) >> (3 - i) & 1 for i in range(4)]
    for b in data:
        bits += [b >> (7 - i) & 1 for i in range(8)]
    crc = 0
    for b in bits:                                   # CRC15, MSB first, from SOF to the data end
        fb = b ^ (crc >> 14 & 1)
        crc = (crc << 1) & 0x7FFF
        if fb:
            crc ^= 0x4599
    bits += [crc >> (14 - i) & 1 for i in range(15)]
    region = len(bits)
    bits += [1, 1, 1] + [1] * 7                      # CRC delimiter, ACK slot (recessive), ACK delimiter, EOF
    return bits, region


def can_stuff(bits, region):
    out, run, last = [], 0, None
    for i, b in enumerate(bits):
        if i <= region and run == 5:                 # check also after the last region bit
            last = 1 - last
            out.append(last)
            run = 1
        if i >= region:
            out.append(b)
            continue
        run = run + 1 if b == last else 1
        last = b
        out.append(b)
    if run == 5 and len(bits) == region:
        out.append(1 - last)
    return out


def manchester(bits):
    """Half-bit levels, IEEE 802.3: a 1 is low then high."""
    out = []
    for b in bits:
        out += [1 - b, b]
    return out


def words16(bits, msb):
    bits = bits + [1] * (-len(bits) % 16)
    ws = []
    for i in range(0, len(bits), 16):
        ch = bits[i:i + 16]
        ws.append(sum(b << (15 - j) for j, b in enumerate(ch)) if msb else sum(b << j for j, b in enumerate(ch)))
    return ws


def tx_prog(words, nbits=16):
    s = lit("r2", words[0]) + "push r2\n"
    if len(words) > 1:
        s += lit("r2", words[1]) + "push r2\n"
    s += f"start_tx {nbits}\n"
    for w in words[2:]:
        s += lit("r2", w) + "push r2\n"
    return s


def port_setup(pmode, pdiv, outwin=2 << 4, inwin=2 << 4):
    return (lit("r1", outwin) + "csrw r1, POUTWIN\n" + lit("r1", inwin) + "csrw r1, PINWIN\n" +
            lit("r1", K.PM_SHIFT | pmode) + "csrw r1, PMODE\n" + lit("r1", pdiv) + "csrw r1, PDIV\n")


def lcu_setup(mode, eop=0, diff=0, run=0, sync=0, skip=0, sbits=0, tpidl=0, port=0):
    cfg = mode | eop << 3 | port << 4 | diff << 6 | sync << 7 | run << 8 | skip << 11
    return (lit("r1", sbits) + "csrw r1, LCU_SBITS\n" + lit("r1", tpidl) + "csrw r1, LCU_TPIDL\n" +
            lit("r1", cfg) + "csrw r1, LCU_CFG\n")


def check_symbols(wave, s, P, syms, what, mask=3):
    for k, sym in enumerate(syms):
        v = sym if isinstance(sym, int) else sym[0] | sym[1] << 1
        for c in range(s + k * P, s + (k + 1) * P):
            assert wave[c] & mask == v & mask, f"{what}: symbol {k} cycle {c - s}: {wave[c] & mask:#x} != {v:#x}"


def waveform(levels, t0, period, idle):
    """Input-space function: levels[i] (bits 0..1) from t0 + i*period (period may be fractional)."""
    def f(n):
        if n < t0:
            return idle
        i = int((n - t0) / period)
        return levels[i] if i < len(levels) else idle
    return f


class Stim:
    """Stimulus whose start time is set when the threads start running."""
    def __init__(self, levels, period, idle, lead=300):
        self.levels, self.period, self.idle, self.lead, self.t0 = levels, period, idle, lead, None
        self._f = None

    def on_run(self, now):
        self.t0 = now + self.lead
        self._f = waveform(self.levels, self.t0, self.period, self.idle)

    def __call__(self, n):
        return self._f(n) if self._f else self.idle


DRAIN = """
rx{i}:  pullnb r4
        bc nx{i}
        st r4, [r0+0]
        addi r0, r0, 1
nx{i}:  csrr r5, PSTAT
        btst r5, 6
        bnz rx{i}
        pullnb r4
        bc dn{i}
        st r4, [r0+0]
        addi r0, r0, 1
dn{i}:  csrr r5, PSTAT
        ldi r1, {s}
        st r5, [r1+0]
        getts r6
        st r6, [r1+1]
"""


# ---------------------------------------------------------------- USB
USB_PKT = [0x80, 0xC3, 0xFF, 0xFF, 0xFF, 0x7E, 0x3F, 0x00]


@cocotb.test()
async def test_usb_tx(dut):
    """T-LCU-01: USB NRZI + stuffing + EOP, D+/D- on O0/O1, symbol by symbol."""
    P = 3
    src = port_setup(PM_LSB | PM_IDLE1 | PM_APULL, P) + lcu_setup(K.LM_USB, eop=1, diff=1, run=6)
    # CRC A snoops the TX data bits (stuff bits and EOP must not be fed)
    src += setup_asm(0, 15 | 1 << 5 | 1 << 6 | 1 << 7 | 1 << 8, 0xA001)
    src += tx_prog(words16(lsb_bits(USB_PKT), False))
    src += WAIT_IDLE.format(i=0) + "ldi r0, 0\ncsrr r3, CRCA_VAL_LO\nst r3, [r0+0]\nhalt\n"
    b, model, st = await port_run(dut, [src], 900, bases=[0])
    crc = rocksoft(bytes(USB_PKT), 16, 0x8005, 0xFFFF, 1, 1, 0)
    assert st["dmem"][0] == crc, f"CRC snoop over the data bits {st['dmem'][0]:#x} != {crc:#x}"
    f = ex_cycles(b, is_pctl(K.PCTL_START_TX))[0]
    wave = pin_wave(b)
    syms = usb_wire(USB_PKT)
    assert len(syms) > len(USB_PKT) * 8 + 3, "the packet must contain stuff bits"
    assert wave[f] & 3 == 1, "idle J before the packet"
    check_symbols(wave, f + 1, P, syms, "USB TX")
    end = f + 1 + len(syms) * P
    assert all(wave[c] & 3 == 1 for c in range(end, end + 20)), "idle J after EOP"


@cocotb.test()
async def test_usb_rx(dut):
    """T-LCU-02: USB RX on a 2.5% slower bit clock (resync on every edge), NRZI decode,
    destuffing, EOP with timestamp; then a packet with seven 1s sets STUFFERR."""
    P = 8
    good = usb_wire(USB_PKT)
    bad_bits = lsb_bits([0x80]) + [1] * 7 + [0] * 9          # seven 1s without the stuffed 0
    bad = [(v, 1 - v) for v in nrzi(bad_bits, 1)] + [(0, 0), (0, 0), (1, 0)]
    gap = [(1, 0)] * 40
    levels = [a | b << 1 for a, b in good + gap + bad]
    stim = Stim(levels, P * 1.025, 1)
    rx = PM_LSB | PM_IDLE1 | PM_RESYNC | PM_EDGE | PM_APUSH
    src = "ldi r0, 0\n" + port_setup(rx, P) + lcu_setup(K.LM_USB, eop=1, diff=1, run=6)
    src += "start_rx 8\n" + DRAIN.format(i=0, s=40)
    src += "clrflags 0x18\nldi r0, 20\nstart_rx 8\n" + DRAIN.format(i=1, s=60) + "halt\n"
    b, model, st = await port_run(dut, [src], 3000, stim=stim, bases=[0], on_run=stim.on_run)
    got = st["dmem"][0:len(USB_PKT)]
    assert got == USB_PKT, f"RX bytes {[hex(x) for x in got]}"
    pstat, pts = st["dmem"][40], st["dmem"][41]
    assert pstat >> 11 & 1 and not pstat >> 12 & 1, f"EOP set, no STUFFERR: PSTAT {pstat:#x}"
    se0 = stim.t0 + len(good) - 3
    lo, hi = int(stim.t0 + (len(good) - 3) * P * 1.025), int(stim.t0 + (len(good) - 2) * P * 1.025) + 2
    assert lo <= pts <= hi, f"EOP timestamp {pts} outside the first SE0 bit [{lo}, {hi}] ({se0})"
    assert st["dmem"][60] >> 12 & 1, f"STUFFERR on seven 1s: PSTAT {st['dmem'][60]:#x}"


# ---------------------------------------------------------------- CAN
CAN_ID, CAN_DATA = 0x0F0, [0x00, 0x00, 0xFF, 0x1F]


@cocotb.test()
async def test_can_tx(dut):
    """T-LCU-03: CAN NRZ with stuffing from SOF to the CRC (SBITS), unstuffed tail."""
    P = 4
    bits, region = can_frame(CAN_ID, CAN_DATA)
    wire = can_stuff(bits, region)
    assert len(wire) > len(bits) + 2
    src = port_setup(PM_IDLE1 | PM_APULL, P, outwin=1 << 4) + lcu_setup(K.LM_CAN, run=5, sbits=region)
    src += tx_prog(words16(bits, True)) + "halt\n"
    b, model, st = await port_run(dut, [src], 1500, bases=[0])
    f = ex_cycles(b, is_pctl(K.PCTL_START_TX))[0]
    check_symbols(pin_wave(b), f + 1, P, wire, "CAN TX", mask=1)


@cocotb.test()
async def test_can_rx(dut):
    """T-LCU-04: CAN RX on a 2% faster clock: destuffed bits come back as words, no STUFFERR."""
    P = 8
    bits, region = can_frame(CAN_ID, CAN_DATA)
    wire = can_stuff(bits, region)
    stim = Stim(wire, P * 0.98, 1)
    nw = (len(bits) + 15) // 16
    rx = PM_IDLE1 | PM_RESYNC | PM_EDGE | PM_APUSH
    src = "ldi r0, 0\n" + port_setup(rx, P, inwin=1 << 4) + lcu_setup(K.LM_CAN, run=5, sbits=region)
    src += f"ldi r3, {nw}\nstart_rx 16\nlp: pull r4\nst r4, [r0+0]\naddi r0, r0, 1\ndjnz r3, lp\nstop\n"
    src += "csrr r5, PSTAT\nst r5, [r0+40]\nhalt\n"
    b, model, st = await port_run(dut, [src], 4000, stim=stim, bases=[0], on_run=stim.on_run)
    exp = words16(bits, True)
    assert st["dmem"][0:nw] == exp, f"RX words {[hex(x) for x in st['dmem'][0:nw]]} != {[hex(x) for x in exp]}"
    assert not st["dmem"][nw + 40] >> 12 & 1, "no STUFFERR"


# ---------------------------------------------------------------- 10BASE-T
ETH = [0x55] * 3 + [0xD5] + [0x12, 0x34, 0xA5, 0xFF, 0x00, 0x81]


@cocotb.test()
async def test_manchester_tx(dut):
    """T-LCU-05: Manchester TX at the half-bit rate, TD+/TD- complementary, TP_IDL, then 0/0."""
    P, TPIDL = 2, 5
    src = port_setup(PM_LSB | PM_APULL, P) + lcu_setup(K.LM_MANCH, eop=1, diff=1, tpidl=TPIDL)
    src += tx_prog(words16(lsb_bits(ETH), False)) + "halt\n"
    b, model, st = await port_run(dut, [src], 900, bases=[0])
    f = ex_cycles(b, is_pctl(K.PCTL_START_TX))[0]
    halves = manchester(lsb_bits(ETH)) + [1] * TPIDL
    wave = pin_wave(b)
    assert wave[f] & 3 == 0, "idle 0/0 before"
    check_symbols(wave, f + 1, P, [(h, 1 - h) for h in halves], "Manchester TX")
    end = f + 1 + len(halves) * P
    assert all(wave[c] & 3 == 0 for c in range(end, end + 10)), "idle 0/0 after TP_IDL"


@cocotb.test()
async def test_manchester_rx(dut):
    """T-LCU-06: skip-time Manchester decode at 6 cycles per bit (+3%), SFD hunt, EOP."""
    halves = manchester(lsb_bits(ETH)) + [1, 1, 1, 1]      # line high after the last bit, then idle 0
    stim = Stim(halves, 3 * 1.03, 0)
    src = "ldi r0, 0\n" + port_setup(PM_LSB | PM_APUSH, 4, inwin=1 << 4)
    src += lcu_setup(K.LM_MANCH, eop=1, sync=1, skip=4) + "start_rx 8\n" + DRAIN.format(i=0, s=40)
    src += "csrr r5, LCU_STAT\nst r5, [r1+2]\nhalt\n"
    b, model, st = await port_run(dut, [src], 1500, stim=stim, bases=[0], on_run=stim.on_run)
    n = len(ETH) - 4
    got = st["dmem"][0:n]
    assert got == ETH[4:], f"RX bytes {[hex(x) for x in got]}"
    assert st["dmem"][40] >> 11 & 1, "EOP"
    assert st["dmem"][42] >> 1 & 1, "SYNC found"


# ---------------------------------------------------------------- random lockstep
def lcu_program(rng, t):
    """Thread 0 owns the LCU and reconfigures it; every thread runs SHIFT transfers on its port
    (one pin per shift, often looped back); some threads poke the LCU as non-owners."""
    L = [f"ldi r0, {t * 64}"]

    def lit_(reg, v):
        return [f"ldi {reg}, {v & 0xFF}", f"ldih {reg}, {v >> 8 & 0xFF}"]

    if t == 0:                                     # O4t, O4t+1 belong to port t
        L += lit_("r1", 0x0500) + ["csrw r1, PINOWN_LO"] + lit_("r1", 0x0F02) + ["csrw r1, PINOWN_HI"]
    L.append("top:")
    for _ in range(rng.randint(2, 3)):
        pm = (K.PM_SHIFT | rng.getrandbits(1) << 3 | (0 if rng.random() < 0.85 else 1) << 4 |
              rng.getrandbits(1) << 9 | rng.getrandbits(1) << 10 | rng.getrandbits(1) << 11 |
              rng.getrandbits(1) << 12 | rng.getrandbits(1) << 13 | rng.getrandbits(1) << 14)
        ib = 4 * t if t < 2 and rng.random() < 0.6 else 8 + 2 * rng.randrange(4)   # own loopback or random input
        L += lit_("r1", 2 << 4 | 4 * (t % 4)) + ["csrw r1, POUTWIN"] + lit_("r1", 2 << 4 | ib) + ["csrw r1, PINWIN"]
        L += lit_("r1", pm) + ["csrw r1, PMODE"] + lit_("r1", rng.choice([1, 2, 3, 5, 8, 12])) + ["csrw r1, PDIV"]
        L += lit_("r1", rng.choice([0, 0, 1, 2]) << 5) + ["csrw r1, PCOUNT"]
        if t == 0 or rng.random() < 0.15:
            port = t if rng.random() < 0.7 else rng.randrange(4)
            cfg = (rng.choice([1, 2, 2, 3, 3, 4, 4, 0]) | (rng.random() < 0.7) << 3 | port << 4 |
                   (rng.random() < 0.7) << 6 | rng.getrandbits(1) << 7 | rng.choice([2, 5, 6, 3, 1]) << 8 |
                   rng.randrange(1, 6) << 11)
            L += lit_("r1", rng.choice([0, 0, rng.randrange(40)])) + ["csrw r1, LCU_SBITS"]
            L += [f"ldi r1, {rng.randrange(6)}", "csrw r1, LCU_TPIDL"] + lit_("r1", cfg) + ["csrw r1, LCU_CFG"]
        for _ in range(rng.randint(4, 10)):
            c = rng.randrange(7)
            if c <= 2:
                pre = []
                for _ in range(rng.randint(1, 2)):
                    pre += lit_("r2", rng.getrandbits(16)) + ["pushnb r2"]
                L += pre + [f"{rng.choice(['start_tx', 'start_tx', 'start_rx', 'start_txrx'])} {rng.randint(1, 16)}"]
            elif c == 6:
                L += ["pullnb r4", f"st r4, [r0+{rng.randrange(32)}]", "csrr r5, PSTAT", f"st r5, [r0+{rng.randrange(32)}]"]
            elif c == 3:
                L += ["csrr r5, LCU_STAT", f"st r5, [r0+{rng.randrange(32)}]", "getts r6", f"st r6, [r0+{rng.randrange(32)}]"]
            elif c == 4:
                L += [rng.choice(["stop", "clrflags 0x18", "nop", "flush"])]
            elif c == 5:
                L += lit_("r2", rng.getrandbits(16)) + ["pushnb r2", "nop", "nop"]
            else:
                L += [f"ldi r5, {rng.randint(2, 20)}", f"w{len(L)}:", f"djnz r5, w{len(L)}"]
            if rng.random() < 0.5:
                L += ["pullnb r4", f"st r4, [r0+{rng.randrange(32)}]", "csrr r5, PSTAT", f"st r5, [r0+{rng.randrange(32)}]"]
    L.append("jmp top")
    return "\n".join(L)


@cocotb.test()
async def test_lockstep_lcu(dut):
    """X1 for the LCU: random LCU modes on random ports with looped-back pins, every cycle compared."""
    from test_core import SEEDS, SEED_OFFSET, pin_stim, random_table
    for seed in range(max(2, SEEDS // 2)):
        rng = random.Random(6000 + SEED_OFFSET + seed)
        srcs = [lcu_program(rng, t) for t in range(4)]
        tbl = random_table(rng) if rng.random() < 0.5 else None
        await port_run(dut, srcs, 3000, stim=pin_stim(6000 + seed), loop=True, table=tbl, clock=seed == 0)
