"""P2 directed match-unit tests (T-MATCH) at core level.

Every test runs in lockstep with the model (retire trace, state, DMEM, match CSRs, pins). The
oracles here are written from docs/match.md, not from the model:
  * MATCH: lowest matching INSN entry, rd = {hit, 13'b0, idx}, Z = miss; any thread may use it;
    CSR access by a non-owner reads 0, writes nothing and sets OWNERR
  * pins source: one hit per rising match; a key in cycle c sets the flag at the end of c+1, so
    a WEV in RD passes from c+2 on
  * sequence: stage k+1 must hit within SEQTO cycles of stage k's key; only the last stage acts
  * lookup: bitmap and 2-bit tables in DMEM, priority owner > LA > lookup > host (a thread is
    never delayed), one pending key, MISSED
  * PSTART event: a START with imm[5] while PSTART = 2 begins in the action cycle (c+1)
"""
import random

import cocotb

from test_core import D_CSR_RD, K
from test_ports import ex_cycles, lit, pin_wave, port_run

MT = {nm: getattr(K, f"CSR_MT_{nm}") for nm in
      ("VAL0", "MASK0", "CFG0", "HIT", "SEQ", "SEQTO", "LKBASE", "LKCFG", "LKACT", "LKSTAT")}


def cfg(src, act=0, arg=0):
    return src | act << 3 | arg << 6


def entry(k, val, mask, c):
    return (lit("r1", val) + f"csrw r1, MT_VAL{k}\n" + lit("r1", mask) + f"csrw r1, MT_MASK{k}\n" +
            lit("r1", c) + f"csrw r1, MT_CFG{k}\n")


def is_sys(sub):
    return lambda t, insn: insn >> 12 == K.OP_SYS and (insn >> 8 & 15) == sub


def wev_passes(b, t=0):
    """RD cycles of thread t's WEVs that passed, and of the blocked attempt just before each."""
    out, last_blk = [], None
    for cyc, th, pc, insn, blk, slot, bor in b.trace:
        if th != t or insn >> 12 != K.OP_SYS or (insn >> 8 & 15) != K.SYS_WEV:
            continue
        if blk:
            last_blk = cyc + 1
        else:
            out.append((cyc + 1, last_blk))
            last_blk = None
    return out


@cocotb.test()
async def test_match_insn_and_ownership(dut):
    """MATCH over INSN entries (lowest index wins, masks, Z), from the owner and from another
    thread; non-owner CSR access; entries of other sources never answer MATCH."""
    rng = random.Random(80)
    ents = [(0x1230, 0xFFF0, 6), (0x0034, 0x00FF, 6), (0xBEEF, 0xFFFF, 1), (0x0000, 0x8000, 6)]
    ents[2] = (0x5555, 0x0000, 2)            # port-1 RX source: matches anything, but not MATCH
    keys = [0x1234, 0x0034, 0x1237, 0x9934, 0x8000, 0x7FFF, 0x5555, 0x1A34, 0xFFFF]
    keys += [rng.getrandbits(16) for _ in range(8)]

    def oracle(key):
        for k, (v, m, c) in enumerate(ents):
            if c & 7 == 6 and (key ^ v) & m == 0:
                return 1 << 15 | k, 0
        return 0, 1

    def prog(base):
        s = ""
        for i, key in enumerate(keys):
            s += lit("r2", key) + f"match r5, r2\nldi r6, 0\nbnz h{base}_{i}\nldi r6, 1\nh{base}_{i}:\n"
            s += f"st r5, [r0+{base + 2 * i}]\nst r6, [r0+{base + 2 * i + 1}]\n"
        return s
    t0 = "".join(entry(k, *e) for k, e in enumerate(ents)) + "ldi r1, 1\nsev 0\n" + prog(0) + "halt\n"
    # thread 1: waits for the configuration, uses MATCH, then pokes the CSRs as a non-owner
    t1 = ("ldi r0, 64\nwev 0\n" + prog(0) + lit("r1", 0xDEAD) + "csrw r1, MT_VAL0\ncsrr r5, MT_VAL1\n"
          "st r5, [r0+60]\ncsrr r5, TSTAT\nst r5, [r0+61]\nhalt\n")
    b, model, st = await port_run(dut, [t0, t1], 2500)
    for base, who in ((0, "T0"), (64, "T1")):
        for i, key in enumerate(keys):
            got = (st["dmem"][base + 2 * i], st["dmem"][base + 2 * i + 1])
            assert got == oracle(key), f"{who} key {key:#06x}: got {got} want {oracle(key)}"
    assert st["dmem"][64 + 60] == 0, "non-owner read must return 0"
    assert st["dmem"][64 + 61] & 2, "OWNERR after a non-owner access"
    assert (await b.op(D_CSR_RD, addr=MT["VAL0"]))[0] == ents[0][0], "non-owner write ignored"
    assert st["own"] == [0, 1, 0, 0]


@cocotb.test()
async def test_match_pins_rising_exact(dut):
    """Pins source with a care mask: one hit per rising match (none while the match holds),
    flag action lands for a WEV in RD at key + 2 exactly; MT_HIT is sticky and W1C."""
    c0 = {}

    def stim(n):
        if "t" not in c0:
            return 0
        s = c0["t"]
        v = 0x1200
        for a, b in ((s, s + 60), (s + 61, s + 62), (s + 150, s + 151)):   # 3 rising matches
            if a <= n < b:
                v = 0xA5C3
        if s + 20 <= n < s + 40:
            v = 0xA5FF                       # still matching (low byte not cared): no new hit
        return v
    t0 = entry(1, 0xA500, 0xFF00, cfg(5, 1, 5)) + "".join(
        f"wev 5\ngett r3\nst r3, [r0+{i}]\n" for i in range(3)) + "csrr r5, MT_HIT\nst r5, [r0+8]\n"
    t0 += "ldi r1, 2\ncsrw r1, MT_HIT\ncsrr r5, MT_HIT\nst r5, [r0+9]\nwev 5\nhalt\n"
    b, model, st = await port_run(dut, [t0], 700, stim=stim, on_run=lambda now: c0.update(t=now + 200))
    keys = [c0["t"], c0["t"] + 61, c0["t"] + 150]
    passes = wev_passes(b)
    assert len(passes) == 3, f"three wakes, got {passes}"
    for (rd, prev), k in zip(passes, keys):
        assert rd >= k + 2 and prev is not None and prev < k + 2, f"key {k}: WEV passed in RD {rd}, blocked {prev}"
    assert st["dmem"][8] == 0x2 and st["dmem"][9] == 0, (st["dmem"][8], st["dmem"][9])


@cocotb.test()
async def test_match_sequence_timeout(dut):
    """Three-stage sequence on the pins with SEQTO = 30: a stage must hit within 30 cycles of the
    previous stage's key; out-of-order keys do nothing; only the last stage's action fires."""
    A, B, C = 0x0A0A, 0x0B0B, 0x0C0C
    # (offset, value) key schedule relative to t0; each value held 3 cycles, then 0
    plan = [(0, A), (30, B), (60, C),                 # gaps of 30: fires
            (200, A), (230, B), (261, C),             # second gap 31: times out
            (400, B), (420, C),                       # no stage 0: nothing
            (600, A), (610, C), (620, A), (625, B), (650, A), (655, C)]   # out-of-order keys ignored
    fires = [60, 655]
    c0 = {}

    def stim(n):
        if "t" not in c0:
            return 0
        for off, v in plan:
            if c0["t"] + off <= n < c0["t"] + off + 3:
                return v
        return 0
    t0 = (entry(0, A, 0xFFFF, cfg(5, 1, 7)) + entry(1, B, 0xFFFF, cfg(5, 1, 7)) +
          entry(2, C, 0xFFFF, cfg(5, 1, 1)) + lit("r1", 30) + "csrw r1, MT_SEQTO\n" +
          "ldi r1, 5\ncsrw r1, MT_SEQ\n")             # enable, 3 stages
    t0 += "".join(f"wev 1\ngett r3\nst r3, [r0+{i}]\n" for i in range(3)) + "halt\n"
    b, model, st = await port_run(dut, [t0], 1200, stim=stim, on_run=lambda now: c0.update(t=now + 150))
    passes = wev_passes(b)
    assert len(passes) == len(fires), f"wakes {passes}, want {len(fires)}"
    for (rd, prev), f in zip(passes, fires):
        k = c0["t"] + f
        assert rd >= k + 2 and prev is not None and prev < k + 2, f"fire for key at +{f}: WEV RD {rd} {prev}"
    assert model.evf >> 7 & 1 == 0, "stage actions must not fire"
    assert model.mt.stats["seq_to"] >= 1 and model.mt.stats["seq_done"] == 2


UART = K.PM_SHIFT | 1 << 3 | 1 << 10 | 1 << 13 | 1 << 14     # LSB first, start-edge wait, autopush, idle 1


def uart_stim(frames, at, P=8, gap=140):
    def stim(n):
        if "t0" not in at:
            return 1
        for i, fr in enumerate(frames):
            s = at["t0"] + i * gap
            if s <= n < s + 10 * P:
                return fr >> ((n - s) // P) & 1
        return 1
    return stim


@cocotb.test()
async def test_match_lookup_bitmap_and_2bit(dut):
    """Port-1 UART bytes looked up in DMEM: bitmap mode (slot 1 sets flag 2) and 2-bit mode
    (1 = flag 2, 2 = LA trigger tag 0x92, 3 = flag 4). LKSTAT keeps the last key and result."""
    data = [0x41, 0x42, 0x7E, 0x00, 0xC3, 0x41]
    frames = [0x200 | d << 1 for d in data]
    for two in (False, True):
        at = {}
        if two:
            val = {0x41: 1, 0x42: 2, 0x7E: 3, 0xC3: 1}
            tab = [0] * 32
            for key, v in val.items():
                tab[key >> 3] |= v << 2 * (key & 7)
        else:
            hit = {0x41, 0x7E, 0x00}
            tab = [0] * 16
            for key in hit:
                tab[key >> 4] |= 1 << (key & 15)
        base = 0x203                                   # odd halfword base: upper halves too
        t0 = lit("r0", base) + "".join(lit("r2", w) + f"st r2, [r0+{i}]\n" for i, w in enumerate(tab) if w)
        slots = (2 << 2 | 1) | (0 << 2 | 2) << 5 | (4 << 2 | 1) << 10
        lkcfg = 1 | 1 << 3 | two << 4 | 1 << 5 | 7 << 9    # port 1, shift 1, 8 bits
        t0 += (lit("r1", base) + "csrw r1, MT_LKBASE\n" + lit("r1", lkcfg) + "csrw r1, MT_LKCFG\n" +
               lit("r1", slots) + "csrw r1, MT_LKACT\n")
        t0 += "ldi r0, 0\n" + lit("r1", 1 | 4 << 1 | 3 << 8) + "csrw r1, LA_CFG\nla_arm\n"
        t0 += "sev 0\nx: jmp x\n"
        t1 = ("ldi r0, 64\nwev 0\n" + lit("r1", 1 << 4) + "csrw r1, PINWIN\n" + lit("r1", UART) +
              "csrw r1, PMODE\nldi r1, 8\ncsrw r1, PDIV\nstart_rx 10\n")
        for i in range(len(data)):
            t1 += f"pull r4\nst r4, [r0+{i}]\ncsrr r5, MT_LKSTAT\n"
        t1 += "y: jmp y\n"
        stim = uart_stim(frames, at)
        b, model, st = await port_run(dut, [t0, t1], len(frames) * 140 + 800, stim=stim,
                                      on_run=lambda now: at.update(t0=now + 500), clock=not two)
        assert st["dmem"][64:64 + len(data)] == frames, "UART words"
        if two:
            exp_flag2 = any(val.get(d) == 1 for d in data)
            assert model.evf >> 2 & 1 == exp_flag2 and model.evf >> 4 & 1 == 1
            hit_reg = (await b.op(D_CSR_RD, addr=MT["HIT"]))[0]
            assert hit_reg == 0x10, f"MT_HIT {hit_reg:#x}"
            assert model.la.ttime != 0 and model.la.st != 1, "LA triggered by the lookup"
            words = [st["dmem"][2 * a] | st["dmem"][2 * a + 1] << 16 for a in range(16)]
            assert any(w >> 15 & 1 and w >> 24 == 0x92 for w in words), "marker tag 0x92"
        else:
            assert model.evf >> 2 & 1 == 1
        stat = (await b.op(D_CSR_RD, addr=MT["LKSTAT"]))[0]
        last = data[-1]
        want_r = (val.get(last, 0) if two else int(last in hit))
        assert stat == 1 << 14 | want_r << 11 | last, f"LKSTAT {stat:#x}"
        assert model.mt.stats["lk_read"] == len(data) and model.mt.stats["lk_miss"] == 0


@cocotb.test()
async def test_match_lookup_priority_missed(dut):
    """Four threads store in every DMEM cycle while port 0 receives bytes: no thread is ever
    delayed, the lookup waits (pending), the next key sets MISSED; when the stores stop, the
    pending key completes and fires (every key hits: thread 0 wrote 0xFFFF over the table)."""
    data = [0x11, 0x22, 0x33]
    frames = [0x200 | d << 1 for d in data]
    at = {}
    N = 112                                            # straight-line stores: about run + 460
    srcs = []
    for t in range(4):
        s = lit("r0", 0x100 + 16 * t) + lit("r1", 0xFFFF if t == 0 else t)
        s += "start_rx 10\n" if t == 0 else ""
        s += "".join(f"st r1, [r0+{i % 14}]\n" for i in range(N)) + "halt\n"
        srcs.append(s)
    host = [(0, K.CSR_PINWIN, 1 << 4), (0, K.CSR_PMODE, UART), (0, K.CSR_PDIV, 4),
            (0, MT["LKBASE"], 0x100), (0, MT["LKCFG"], 0 | 1 << 3 | 1 << 5 | 7 << 9), (0, MT["LKACT"], 6 << 2 | 1)]
    stim = uart_stim(frames, at, P=4, gap=60)
    b, model, st = await port_run(dut, srcs, 900, stim=stim, host_csrs=host,
                                  on_run=lambda now: at.update(t0=now + 330))
    assert not any(r[4] for r in b.trace), "a thread was blocked"
    for t in range(4):
        cyc = [r[0] for r in b.trace if r[1] == t]
        assert all(y - x == 4 for x, y in zip(cyc, cyc[1:])), f"T{t} issue spacing changed"
    hit = (await b.op(D_CSR_RD, addr=MT["HIT"]))[0]
    stat = (await b.op(D_CSR_RD, addr=MT["LKSTAT"]))[0]
    assert hit & 0x20, f"MISSED not set: {hit:#x}"
    assert hit & 0x10 and model.evf >> 6 & 1, "the pending key finished after the stores stopped"
    assert stat & 0x7FF in (0x11, 0x33) and stat >> 14 & 1 and not stat >> 13 & 1, f"LKSTAT {stat:#x}"
    assert model.mt.stats["lk_wait"] > 30, model.mt.stats


@cocotb.test()
async def test_match_pstart_event(dut):
    """PSTART = 2: a timed START waits in the pending slot (PEND, no LATE) until the CAM action
    for that port; it begins in the action cycle, so bit 0 is on the pin at key + 2."""
    c0 = {}

    def stim(n):
        return 0x0F00 if "t" in c0 and c0["t"] <= n < c0["t"] + 5 else 0
    t2 = (lit("r1", 1 << 4 | 4) + "csrw r1, POUTWIN\n" + lit("r1", K.PM_SHIFT | 1 << 3 | 1 << 14) +
          "csrw r1, PMODE\nldi r1, 2\ncsrw r1, PDIV\nldi r1, 2\ncsrw r1, PSTART\n" +
          lit("r2", 0x00F0) + "push r2\nstart_tx.t 16\ncsrr r5, PSTAT\nst r5, [r0+0]\n" +
          "w: csrr r5, PSTAT\nbtst r5, 6\nbz w\ncsrr r5, PSTAT\nst r5, [r0+1]\nhalt\n")
    t0 = (lit("r1", 2 << 8) + "csrw r1, PINOWN_LO\n" +           # O4 to port 2
          entry(0, 0x0F00, 0x0F00, cfg(5, 4, 2)) + "halt\n")
    b, model, st = await port_run(dut, [t0, "halt\n", t2], 600, stim=stim,
                                  on_run=lambda now: c0.update(t=now + 250))
    wave = pin_wave(b)
    k = c0["t"]
    assert st["dmem"][0] >> 7 & 1 and not st["dmem"][0] >> 8 & 1, f"PEND without LATE: {st['dmem'][0]:#x}"
    assert all(wave[c] >> 4 & 1 == 1 for c in range(k - 100, k + 2)), "idle until the action cycle"
    bits = [wave[k + 2 + 2 * i] >> 4 & 1 for i in range(16)]
    assert bits == [0x00F0 >> i & 1 for i in range(16)], f"TX bits {bits}"
    assert not st["dmem"][1] >> 8 & 1, "no LATE"


def rx_program(rng, t):
    """Threads 1-3 for the match lockstep: a port receiving continuously (keys every few
    cycles), PULL + MATCH on the words, restarts, and timed / match-event TX starts."""
    L = [f"ldi r0, {64 * t}"]

    def cfg():
        pm = K.PM_SHIFT | rng.getrandbits(1) << 3 | rng.choice([0, 0, 1, 2]) << 4 | 1 << 13 | rng.getrandbits(1) << 14
        return [lit("r1", rng.choice([16, 8, 4]) << 4 | rng.randrange(8)).strip(), "csrw r1, PINWIN",
                lit("r1", pm).strip(), "csrw r1, PMODE", f"ldi r1, {rng.randint(1, 3)}", "csrw r1, PDIV",
                f"ldi r1, {rng.choice([0, 1, 2, 2])}", "csrw r1, PSTART",
                lit("r1", 1 << 4 | 2 * t).strip(), "csrw r1, POUTWIN",
                f"start_rx {rng.choice([4, 8, 11, 16])}"]
    L += cfg() + ["top:"]
    for _ in range(rng.randint(8, 20)):
        c = rng.randrange(10)
        if c < 4:
            L += ["pullnb r4", f"st r4, [r0+{rng.randrange(32)}]"]
        elif c < 6:
            L += ["pullnb r4", "match r5, r4", f"st r5, [r0+{rng.randrange(32)}]"]
        elif c == 6:
            L += ["stop"] + cfg()
        elif c == 7:
            L += ["stop", lit("r2", rng.getrandbits(16)).strip(), "pushnb r2",
                  "gett r3", f"addi r3, r3, {rng.randint(4, 30)}", "setpt r3",
                  f"start_tx.t {rng.randint(1, 16)}", f"start_rx {rng.choice([4, 8, 16])}"]
        elif c == 8:
            L += ["csrr r5, PSTAT", f"st r5, [r0+{rng.randrange(32)}]", "ldi r1, 255", "csrw r1, PSTAT"]
        else:
            L += [rng.choice(["csrr r5, MT_HIT", "csrr r5, MT_LKSTAT", "nop"]), f"st r5, [r0+{rng.randrange(32)}]"]
    L.append("jmp top")
    return "\n".join(L)


def match_program(rng, t):
    """Thread 0 owns the match unit and mostly configures it (wide masks, so keys hit); the
    other threads run random port programs with some MATCH and non-owner accesses."""
    from test_core import match_op, port_program
    if t != 0:
        return rx_program(rng, t), t * 256
    L = [f"ldi r0, 0", lit("r1", rng.randrange(4) << 8 | rng.choice([0, 1, 1, 2]) << 0).strip(),
         "csrw r1, PSTART"]
    own = sum(((j // 2) % 4 if j < 8 else rng.randrange(4)) << 2 * j for j in range(14))
    L += [lit("r1", own & 0xFFFF).strip(), "csrw r1, PINOWN_LO", lit("r1", own >> 16).strip(), "csrw r1, PINOWN_HI"]
    L += [f"ldi r1, {2 << 2}", "csrw r1, HOWN"]   # CRC A 0, B 2, LCU 0, match 0
    L += [lit("r3", 0x300).strip(), lit("r2", rng.choice([0xFFFF, 0x5A5A])).strip()]
    L += [f"st r2, [r3+{i}]" for i in list(range(8)) + list(range(32, 40))] + ["top:"]   # dense table
    for _ in range(rng.randint(20, 40)):
        if rng.random() < 0.15:                 # table data for lookups: dense bits
            a = rng.choice([0x300, 0x320]) + rng.randrange(40)
            L += [lit("r2", rng.choice([0xFFFF, 0x5555, rng.getrandbits(16)])).strip(), lit("r3", a).strip(),
                  "st r2, [r3+0]"]
        elif rng.random() < 0.1:
            L += ["nop"] * rng.randint(1, 4)
        else:
            L += match_op(rng, lambda r, v: [f"ldi {r}, {v & 0xFF}", f"ldih {r}, {v >> 8 & 0xFF}"], wide=True)
    L.append("jmp top")
    return "\n".join(L), 0


@cocotb.test()
async def test_lockstep_match(dut):
    """X1 for P2: random port programs with many match-unit operations (CAM on RX words and
    pins, MATCH, sequences, lookups, PSTART events) over random tables and pins, in lockstep."""
    from test_core import SEEDS, SEED_OFFSET, assemble, pin_stim, random_table
    tot = {}
    for seed in range(max(2, SEEDS // 2)):
        rng = random.Random(8000 + SEED_OFFSET + seed)
        srcs = []
        for t in range(4):
            while True:
                src, base = match_program(rng, t)
                if max(assemble(src, base=base)) < base + 256:
                    break
            srcs.append(src)
        tbl = random_table(rng) if rng.random() < 0.5 else None
        _, model, _ = await port_run(dut, srcs, 2500, stim=pin_stim(8000 + seed), table=tbl,
                                     loop=rng.random() < 0.5, clock=seed == 0)
        dut._log.info("seed %d match coverage %s", seed, model.mt.stats)
        for k, v in model.mt.stats.items():
            tot[k] = tot.get(k, 0) + v
    dut._log.info("total match coverage %s", tot)
    for k in ("cam", "pins", "insn", "seq_adv", "lk_read", "lk_fire"):
        assert tot[k] > 0, f"no coverage of {k}"
