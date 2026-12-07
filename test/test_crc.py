"""R6 directed CRC tests (T-CRC) at core level.

Every test runs in lockstep with the model (retire trace, state, CRC CSRs, pins). The oracles
here are independent of docs/crc.md's engine formulation:
  * results: the published check values of the CRC catalogue for "123456789", computed again
    with a textbook Rocksoft-model implementation (MSB-first register, input/output reflection)
  * CRCBUSY: a read right after a feed of n bits blocks exactly once iff n > 4 * spacing
  * snoop: the USB CRC16 receive residue (0xB001 in the reflected register)
"""
import random

import cocotb

from test_core import K
from test_ports import WAIT_IDLE, lit, port_run

T0, T1, T2 = 0x20, 0x28, 0x30         # table entries: enabled, owner thread


def refl(v, w):
    return int(format(v, f"0{w}b")[::-1], 2)


def rocksoft(data, w, poly, init, refin, refout, xorout):
    reg, top, mask = init, 1 << (w - 1), (1 << w) - 1
    for byte in data:
        if refin:
            byte = refl(byte, 8)
        for i in range(7, -1, -1):
            fb = bool(reg & top) ^ (byte >> i & 1)
            reg = ((reg << 1) & mask) ^ (poly if fb else 0)
    if refout:
        reg = refl(reg, w)
    return reg ^ xorout


# name, w, poly, init, refin(=refout), xorout, check("123456789")
CATALOG = [
    ("CRC-5/USB", 5, 0x05, 0x1F, 1, 0x1F, 0x19),
    ("CRC-16/USB", 16, 0x8005, 0xFFFF, 1, 0xFFFF, 0xB4C8),
    ("CRC-16/ARC", 16, 0x8005, 0, 1, 0, 0xBB3D),
    ("CRC-15/CAN", 15, 0x4599, 0, 0, 0, 0x059E),
    ("CRC-32/ISO-HDLC", 32, 0x04C11DB7, 0xFFFFFFFF, 1, 0xFFFFFFFF, 0xCBF43926),
    ("CRC-32/BZIP2", 32, 0x04C11DB7, 0xFFFFFFFF, 0, 0xFFFFFFFF, 0xFC891918),
    ("CRC-8/MAXIM-DOW", 8, 0x31, 0, 1, 0, 0xA1),
    ("CRC-7/MMC", 7, 0x09, 0, 0, 0, 0x75),
    ("CRC-16/XMODEM", 16, 0x1021, 0, 0, 0, 0x31C3),
    ("CRC-16/IBM-3740", 16, 0x1021, 0xFFFF, 0, 0, 0x29B1),
    ("CRC-3/GSM", 3, 0x3, 0, 0, 0x7, 0x4),
]
CHECK = b"123456789"


def unit_cfg(w, poly, init, r):
    """(CFG, POLY in the engine's order) for a catalogue entry; init must be 0 or all ones."""
    assert init in (0, (1 << w) - 1)
    return (w - 1) | r << 5 | (init != 0) << 6, refl(poly, w) if r else poly


def wire_bits(data, r):
    """Bit sequence in feed order: LSB first per byte for reflected CRCs, MSB first otherwise."""
    return [b >> i & 1 for b in data for i in (range(8) if r else range(7, -1, -1))]


def feed_asm(u, bits, rng):
    """Feed `bits` in random chunks of 1..16 with CRC / CRC.MSB (whichever order fits)."""
    out, i = "", 0
    while i < len(bits):
        n = min(rng.randint(1, 16), len(bits) - i)
        ch = bits[i:i + n]
        if rng.random() < 0.5:                    # LSB-first: first bit in rs[0]
            v, mn = sum(b << j for j, b in enumerate(ch)), "crc"
        else:                                     # MSB-first: first bit in rs[n-1]
            v, mn = sum(b << (n - 1 - j) for j, b in enumerate(ch)), "crc.msb"
        out += lit("r2", v) + f"{mn} {u}, r2, {n}\n"
        i += n
    return out


def setup_asm(u, cfg, poly):
    p = "CRCB_" if u else "CRCA_"
    s = lit("r1", cfg) + f"csrw r1, {p}CFG\n" + lit("r1", poly & 0xFFFF) + f"csrw r1, {p}POLY_LO\n"
    if u:
        s += lit("r1", poly >> 16) + f"csrw r1, {p}POLY_HI\n"
    return s + f"crcclr {u}\n"


@cocotb.test()
async def test_crc_catalog(dut):
    """T-CRC-01: 11 catalogue CRCs on unit A (w <= 16) and B, random feed chunking and order."""
    rng = random.Random(7)
    src, cases, slot = "ldi r0, 0\n", [], 0
    for name, w, poly, init, r, xo, chk in CATALOG:
        assert rocksoft(CHECK, w, poly, init, r, r, xo) == chk, name
        cfg, p = unit_cfg(w, poly, init, r)
        for u in ([0, 1] if w <= 16 else [1]):
            src += setup_asm(u, cfg, p) + feed_asm(u, wire_bits(CHECK, r), rng)
            pre = "CRCB_" if u else "CRCA_"
            src += f"csrr r3, {pre}VAL_LO\nst r3, [r0+{slot}]\ncsrr r3, {pre}VAL_HI\nst r3, [r0+{slot + 1}]\n"
            cases.append((name, u, xo, chk, slot))
            slot += 2
    # SWD parity: width 1, x + 1
    src += setup_asm(0, 0, 1) + lit("r2", 0xB5A3) + "crc 0, r2, 16\n" + lit("r2", 0x0F01) + "crc 0, r2, 16\n"
    src += f"csrr r3, CRCA_VAL_LO\nst r3, [r0+{slot}]\nhalt\n"
    b, model, st = await port_run(dut, [src], 6000, bases=[0])
    for name, u, xo, chk, sl in cases:
        val = st["dmem"][sl] | st["dmem"][sl + 1] << 16
        assert val ^ xo == chk, f"{name} on unit {'AB'[u]}: {val ^ xo:#x} != {chk:#x}"
    assert st["dmem"][slot] == bin(0xB5A3 ^ 0x0F01).count("1") & 1, "parity"
    assert not any(st["own"]), "owner accesses must not set OWNERR"


@cocotb.test()
async def test_crcbusy_timing(dut):
    """T-CRC-02 / SC-13: CSRR right after a feed of n bits blocks once iff n > 4 * spacing."""
    for run, (gap, table) in enumerate(((2, (2, 0, [T0, T1])), (3, (3, 0, [T0, T1, T2])))):
        src = "ldi r0, 0\n" + setup_asm(0, 15 | 1 << 5, 0xA001) + lit("r2", 0x5AC3)
        for n in range(1, 17):
            src += f"crc 0, r2, {n}\ncsrr r3, CRCA_VAL_LO\nst r3, [r0+{n}]\n"
        src += "halt\n"
        srcs = [src] + ["halt"] * (len(table[2]) - 1)
        b, model, st = await port_run(dut, srcs, 1500, bases=[0, 512, 768][:len(srcs)], table=table,
                                      clock=run == 0)
        from pe_asm import assemble
        reads = {}
        prog = assemble(src, base=0)
        for n in range(1, 17):                    # pc of the CSRR after the feed of n bits
            pc = [a for a, w in sorted(prog.items()) if w >> 12 == K.OP_CRC and (w >> 4 & 15) == n - 1][0] + 1
            reads[n] = pc
        for n, pc in reads.items():
            blocks = sum(1 for (cyc, t, p, insn, blk, slot, bor) in b.trace if t == 0 and p == pc and blk)
            assert blocks == (1 if n > 4 * gap else 0), f"spacing {gap}, n={n}: {blocks} blocked retries"
        # every read already sees all bits of its feed
        from pe_crc import crc_bits
        v = 0
        for n in range(1, 17):
            v = crc_bits(v, 0xA001, 16, True, [0x5AC3 >> i & 1 for i in range(n)])
            assert st["dmem"][n] == v, f"spacing {gap}, n={n}: read {st['dmem'][n]:#x} expected {v:#x}"


@cocotb.test()
async def test_crc_ownership(dut):
    """T-CRC-03 / SC-2: a non-owner is never blocked, reads 0, changes nothing, sets OWNERR."""
    data = bytes(range(0x30, 0x30 + 12))
    cfg, p = unit_cfg(16, 0x8005, 0xFFFF, 1)
    # thread 1 owns unit A; thread 0 owns B (HOWN = 0b0001 -> A: 1, B: 0)
    t1 = setup_asm(0, cfg, p)
    for i in range(0, len(data), 2):
        t1 += lit("r2", data[i] | data[i + 1] << 8) + "crc 0, r2, 16\n"
    t1 += "csrr r3, CRCA_VAL_LO\nldi r0, 100\nst r3, [r0+0]\nhalt\n"
    t0 = "ldi r0, 0\n"
    for i in range(8):
        t0 += lit("r2", 0xFFFF) + "crc 0, r2, 16\ncsrr r3, CRCA_VAL_LO\ncrcclr 0\n" + f"st r3, [r0+{i}]\n"
    t0 += "csrr r4, TSTAT\nst r4, [r0+20]\nldi r1, 2\ncsrw r1, TSTAT\ncsrr r4, TSTAT\nst r4, [r0+21]\n"
    t0 += "csrr r4, CRCA_CFG\nhalt\n"                # leaves OWNERR set at the end
    b, model, st = await port_run(dut, [t0, t1], 1200, host_csrs=[(0, K.CSR_HOWN, 0b0001)],
                                  table=(2, 0, [T0, T1]))
    assert all(v == 0 for v in st["dmem"][0:8]), "non-owner reads return 0"
    assert st["dmem"][20] == 2 and st["dmem"][21] == 0, "OWNERR set, then cleared by W1C"
    assert st["own"][0] == 1 and st["own"][1] == 0
    assert not any(blk for (cyc, t, p, insn, blk, slot, bor) in b.trace if t == 0), "non-owner blocked"
    assert st["dmem"][100] ^ 0xFFFF == rocksoft(data, 16, 0x8005, 0xFFFF, 1, 1, 0xFFFF), "owner's CRC disturbed"


@cocotb.test()
async def test_crc_snoop_usb_residue(dut):
    """T-CRC-04: TX snoop computes CRC16 of the sent data, RX snoop of data + CRC gives the
    USB residue 0xB001; both skip an 8-bit SYNC byte (CFG.SKIP) after CRCCLR."""
    data = [0x1234, 0xBEEF, 0x00C5]
    cfg, p = unit_cfg(16, 0x8005, 0xFFFF, 1)
    sk = 8 << 11 | 1 << 7                         # SKIP 8, SNOOP
    src = "ldi r0, 0\n" + lit("r1", 1 << 4) + "csrw r1, POUTWIN\n" + lit("r1", 1 << 4) + "csrw r1, PINWIN\n"
    src += lit("r1", K.PM_SHIFT | 1 << 3 | 1 << 14) + "csrw r1, PMODE\n" + lit("r1", 8) + "csrw r1, PDIV\n"
    src += setup_asm(0, cfg | sk | 1 << 8, p) + setup_asm(1, cfg | sk, p)   # A: TX snoop, B: RX snoop
    words = [(0x80, 8)] + [(w, 16) for w in data]                         # SYNC byte, then data
    for i, (w, n) in enumerate(words):
        src += lit("r2", w) + f"push r2\nstart_txrx {n}\n" + WAIT_IDLE.format(i=i) + f"pull r4\nst r4, [r0+{i}]\n"
    src += "csrr r3, CRCA_VAL_LO\nst r3, [r0+10]\nnot r3, r3\npush r3\nstart_txrx 16\n" + WAIT_IDLE.format(i=9)
    src += "pull r4\nst r4, [r0+9]\ncsrr r3, CRCB_VAL_LO\nst r3, [r0+11]\ncsrr r3, CRCA_VAL_LO\nst r3, [r0+12]\nhalt\n"
    b, model, st = await port_run(dut, [src], 4000, bases=[0], loop=True)
    raw = b"".join(w.to_bytes(2, "little") for w in data)
    assert [st["dmem"][i] for i in range(4)] == [0x80] + data, "loopback words"
    assert st["dmem"][10] ^ 0xFFFF == rocksoft(raw, 16, 0x8005, 0xFFFF, 1, 1, 0xFFFF), "TX snoop CRC16"
    assert st["dmem"][11] == 0xB001, f"RX residue {st['dmem'][11]:#x}"



@cocotb.test()
async def test_crc_snoop_stop(dut):
    """T-CRC-05: TX snoop at one bit per cycle (PDIV 1) with STOP part-way: exactly the bits
    that reached the port output are fed (oracle: the pin wave), RX snoop likewise."""
    from test_ports import ex_cycles, is_pctl, pin_wave
    from pe_crc import crc_bits
    src = "ldi r0, 0\n" + lit("r1", 1 << 4) + "csrw r1, POUTWIN\n" + lit("r1", 1 << 4) + "csrw r1, PINWIN\n"
    src += lit("r1", K.PM_SHIFT | 1 << 3) + "csrw r1, PMODE\n" + lit("r1", 1) + "csrw r1, PDIV\n"
    src += setup_asm(0, 15 | 1 << 5 | 1 << 7 | 1 << 8, 0xA001) + setup_asm(1, 15 | 1 << 5 | 1 << 7, 0xA001)
    stops = [0, 1, 2, 3, 5]                     # STOP 4, 8, 12, 16 and 24 cycles after the start
    for i, gap in enumerate(stops):
        src += lit("r2", 0xC5A3 ^ (i * 0x1111)) + "push r2\nstart_txrx 16\n" + "nop\n" * gap + "stop\nflush\n"
        src += f"csrr r3, CRCA_VAL_LO\nst r3, [r0+{i}]\ncsrr r3, CRCB_VAL_LO\nst r3, [r0+{8 + i}]\n"
        src += "crcclr 0\ncrcclr 1\n"
    src += "halt\n"
    b, model, st = await port_run(dut, [src], 1500, bases=[0], loop=True)
    wave = pin_wave(b)
    starts = ex_cycles(b, is_pctl(K.PCTL_START_TXRX))
    ends = ex_cycles(b, is_pctl(K.PCTL_STOP))
    for i, (f, x) in enumerate(zip(starts, ends)):
        sent = [wave[c] & 1 for c in range(f + 1, min(x, f + 16) + 1)]   # on the output until STOP
        assert st["dmem"][i] == crc_bits(0, 0xA001, 16, True, sent), f"TX snoop, stop {i}"
        # RX samples at each tick = every cycle from f+1, input = output two cycles earlier
        got = [wave.get(c - 2, 0) & 1 for c in range(f + 1, min(x - 1, f + 16) + 1)]
        assert st["dmem"][8 + i] == crc_bits(0, 0xA001, 16, True, got), f"RX snoop, stop {i}"


def crc_program(rng, t):
    """Random CRC-heavy program for thread t. Threads 0 and 1 own A and B (HOWN set by the host)
    and mostly feed and read their own unit; threads 2 and 3 run port transfers that the units
    snoop, and poke the units as non-owners."""
    L = [f"ldi r0, {t * 64}", "top:"]

    def lit_(reg, v):
        return [f"ldi {reg}, {v & 0xFF}", f"ldih {reg}, {v >> 8 & 0xFF}"]

    if t >= 2:
        L += lit_("r1", 1 << 4 | 2 * t) + ["csrw r1, POUTWIN"] + lit_("r1", 1 << 4 | 2 * t) + ["csrw r1, PINWIN"]
        L += lit_("r1", K.PM_SHIFT | rng.getrandbits(1) << 3 | 1 << 14) + ["csrw r1, PMODE"]
        L += lit_("r1", rng.choice([1, 2, 3])) + ["csrw r1, PDIV"]
        for _ in range(rng.randint(4, 10)):
            c = rng.randrange(4)
            if c == 0:
                L += lit_("r2", rng.getrandbits(16)) + ["pushnb r2", f"start_txrx {rng.randint(1, 16)}", "pullnb r4"]
            elif c == 1:
                L += [f"crc {rng.randrange(2)}, r2, {rng.randint(1, 16)}", "csrr r5, CRCA_VAL_LO",
                      f"st r5, [r0+{rng.randrange(32)}]"]
            elif c == 2:
                L += ["pullnb r4", "stop"]
            else:
                L += ["nop"] * rng.randint(1, 6)
        L.append("jmp top")
        return "\n".join(L)
    u = t
    pre = "CRCB_" if u else "CRCA_"
    for _ in range(rng.randint(2, 4)):
        snoop = rng.random() < 0.3
        cfgv = (rng.choice([rng.randrange(32), 15, 31, 4, 7]) | rng.getrandbits(2) << 5 | snoop << 7 |
                rng.getrandbits(1) << 8 | (2 + rng.randrange(2)) << 9 | rng.choice([0, 0, 2]) << 11)
        L += lit_("r1", cfgv) + [f"csrw r1, {pre}CFG"] + lit_("r1", rng.getrandbits(16) | 1) + [f"csrw r1, {pre}POLY_LO"]
        L += lit_("r1", rng.getrandbits(16)) + [f"csrw r1, {pre}POLY_HI", f"crcclr {u}"]
        for _ in range(rng.randint(3, 10)):
            c = rng.randrange(5)
            if c <= 1:
                for _ in range(rng.randint(1, 3)):
                    L += lit_("r2", rng.getrandbits(16)) + [f"{rng.choice(['crc', 'crc.msb'])} {u}, r2, {rng.randint(1, 16)}"]
                L += [f"csrr r5, {pre}{rng.choice(['VAL_LO', 'VAL_HI', 'VAL_LO'])}", f"st r5, [r0+{rng.randrange(32)}]"]
            elif c == 2:
                L += [f"crc {u}, r2, 16", f"crc {u}, r2, {rng.randint(1, 16)}", f"crcclr {u}"]
            elif c == 3:
                L += lit_("r1", rng.getrandbits(16)) + [f"csrw r1, {pre}VAL_LO", f"csrr r5, {pre}VAL_LO",
                                                        f"st r5, [r0+{rng.randrange(32)}]"]
            else:
                L += [f"csrr r5, {'CRCA_' if u else 'CRCB_'}VAL_LO", f"crc {1 - u}, r2, 9",   # non-owner
                      "csrr r6, TSTAT", f"st r6, [r0+{rng.randrange(32)}]", "ldi r1, 2", "csrw r1, TSTAT"]
    L.append("jmp top")
    return "\n".join(L)


@cocotb.test()
async def test_lockstep_crc(dut):
    """X1 for R6: random CRC-heavy programs (feeds of every length back to back, snoop of
    running ports, non-owner pokes) over random tables, in lockstep with the model."""
    from test_core import SEEDS, SEED_OFFSET, pin_stim, random_table
    for seed in range(max(2, SEEDS // 2)):
        rng = random.Random(5000 + SEED_OFFSET + seed)
        srcs = [crc_program(rng, t) for t in range(4)]
        tbl = random_table(rng) if rng.random() < 0.7 else None
        await port_run(dut, srcs, 2500, stim=pin_stim(5000 + seed), host_csrs=[(0, K.CSR_HOWN, 0 | 1 << 2)],
                       loop=True, table=tbl, clock=seed == 0)
