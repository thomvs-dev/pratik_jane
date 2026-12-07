"""R7 directed logic-analyzer tests (T-LA) at core level.

Every test runs in lockstep with the model (retire trace, state, DMEM, LA CSRs, pins). The
oracles here rebuild the expected capture from the stimulus and the word format in
docs/la.md, not from the model:
  * edge mode: one word per change of the masked pins, dt = cycles since the previous word
  * sample mode + TRIG: one word per PRE+1 cycles, the marker at TIDX, exactly POST words
    after it, the ring holding the last 2^SZ words
  * priority: with every DMEM cycle taken by stores, no thread is ever delayed and the LA
    reports OVF instead
"""
import random

import cocotb

from test_core import D_CSR_RD, K
from test_ports import ex_cycles, is_pctl, lit, port_run

IDLE, ARMED, TRIG, DONE = 0, 1, 2, 3


def ring_words(st, base, n):
    """Words 0..n-1 of the region at word address base, from the DMEM readback."""
    d = st["dmem"]
    return [d[2 * (base + i)] | d[2 * (base + i) + 1] << 16 for i in range(n)]


def la_cfg(sample, sz, pre, mask, base, post):
    return (lit("r1", pre << 8 | sz << 1 | sample) + "csrw r1, LA_CFG\n" + lit("r1", mask) + "csrw r1, LA_MASK\n" +
            lit("r1", base) + "csrw r1, LA_BASE\n" + lit("r1", post) + "csrw r1, LA_POST\n")


async def la_csrs(b):
    names = ("CFG", "MASK", "BASE", "POST", "CTRL", "PTR", "TIDX", "TTIME")
    return {nm: (await b.op(D_CSR_RD, addr=0x60 + i))[0] for i, nm in enumerate(names)}


@cocotb.test()
async def test_la_edge_capture(dut):
    """Edge mode, no prescale: initial word, then one word per masked change with exact dt;
    changes of unmasked pins only are not recorded."""
    rng = random.Random(70)
    MASK = 0x0FF0
    ch = {}

    def stim(n):
        return ch.get(max([c for c in ch if c <= n], default=-1), 0x1234)

    def on_run(now):
        t, v = now + 120, 0x1234
        for _ in range(40):
            t += rng.choice([1, 2, 3, 7, 25, 90])
            nv = rng.getrandbits(16)
            if rng.random() < 0.2:
                nv = (v & MASK) | (nv & ~MASK & 0xFFFF)   # unmasked bits only
            ch[t] = v = nv

    src = la_cfg(0, 6, 0, MASK, 0x100, 1000) + "la_arm\nx: jmp x\n"
    b, model, st = await port_run(dut, [src], 2200, stim=stim, on_run=on_run)
    a = ex_cycles(b, is_pctl(K.PCTL_LA_ARM))[0]
    # oracle
    exp, last = [(a + 1, stim(a + 1))], stim(a + 1)
    for c in range(a + 2, b.pin_trace[-1][0]):
        if (stim(c) ^ last) & MASK:
            exp.append((c, stim(c)))
            last = stim(c)
    assert 30 < len(exp) < 64
    regs = await la_csrs(b)
    assert regs["PTR"] == len(exp) and regs["CTRL"] & 0xF == DONE, regs   # stopped by the host
    words = ring_words(st, 0x100, len(exp))
    t, got = a + 1, []
    for i, w in enumerate(words):
        assert not w >> 15 & 1, f"word {i} is a marker"
        dt = w & 0x7FFF
        assert (dt == 0) == (i == 0)
        t += dt
        got.append((t, w >> 16))
    assert got == exp, f"capture differs at {next(i for i in range(len(exp)) if got[i] != exp[i])}"


@cocotb.test()
async def test_la_trig_post_ring(dut):
    """Sample mode with PRE=3, a 16-word ring, TRIG from thread 1, POST=5: the ring holds the
    last 16 words, the marker sits at TIDX with its tag and thread, exactly 5 words follow."""
    rng = random.Random(71)
    vals = [rng.getrandbits(16) for _ in range(4000)]

    def stim(n):
        return vals[n % 4000]

    t0 = la_cfg(1, 4, 3, 0, 0x40, 5) + "la_arm\nx: jmp x\n"
    t1 = "ldi r2, 60\nl: djnz r2, l\ntrig 0xA5\ny: jmp y\n"
    b, model, st = await port_run(dut, [t0, t1], 1200, stim=stim)
    a = ex_cycles(b, is_pctl(K.PCTL_LA_ARM))[0]
    tr = ex_cycles(b, lambda t, i: i >> 12 == K.OP_SYS and (i >> 8 & 15) == K.SYS_TRIG)[0]
    assert tr > a + 70
    # oracle: ticks at a+1, a+5, ...; the first word is the initial one (dt 0)
    words, prev_tick_count, ticks = [], 0, 0
    c, post = a + 1, None
    while post is None or post > 0:
        tick = (c - a - 1) % 4 == 0
        ticks += tick
        if c == tr:
            words.append(0xA5 << 24 | 1 << 16 | 1 << 15 | (ticks - prev_tick_count))
            prev_tick_count, post, tidx = ticks, 5, len(words) - 1
        elif tick:
            words.append(stim(c) << 16 | (0 if not words else ticks - prev_tick_count))
            prev_tick_count = ticks
            if post is not None:
                post -= 1
        c += 1
    n = len(words)
    regs = await la_csrs(b)
    assert regs["CTRL"] == 1 << 3 | DONE, regs                     # WRAP, no OVF, FIFO empty
    assert regs["PTR"] == n % 16 and regs["TIDX"] == tidx % 16, (regs, n, tidx)
    assert regs["TTIME"] == tr & 0xFFFF
    ring = ring_words(st, 0x40, 16)
    for i in range(n - 16, n):
        assert ring[i % 16] == words[i], f"word {i}: rtl {ring[i % 16]:08x} oracle {words[i]:08x}"


@cocotb.test()
async def test_la_priority_overflow(dut):
    """F3 for the LA: four threads store in (almost) every DMEM cycle while the LA samples every
    cycle. No instruction is ever delayed (each thread issues every 4 cycles), the stores all
    land, and the LA reports OVF instead."""
    st_loop = "ldi r0, {b}\nldi r1, {v}\nx: " + "\n".join(f"st r1, [r0+{i}]" for i in range(14)) + "\njmp x\n"
    srcs = [st_loop.format(b=16 * t, v=t + 1) for t in range(4)]
    srcs[0] = la_cfg(1, 5, 0, 0, 0x180, 0) + "la_arm\n" + srcs[0]
    b, model, st = await port_run(dut, srcs, 1500, stim=lambda n: n & 0xFFFF)
    assert not any(r[4] for r in b.trace), "a thread was blocked"
    for t in range(4):
        cyc = [r[0] for r in b.trace if r[1] == t]
        assert all(y - x == 4 for x, y in zip(cyc, cyc[1:])), f"T{t} issue spacing changed"
        assert st["dmem"][16 * t:16 * t + 14] == [t + 1] * 14
    regs = await la_csrs(b)
    assert regs["CTRL"] & 1 << 2, f"no OVF: {regs}"


@cocotb.test()
async def test_la_force_wrap(dut):
    """FORCE by a CSR write, TIDX of a forced trigger, and WRAP set exactly when the word count
    reaches the region size (8 words): POST 5 gives 7 words, POST 6 gives 8."""
    for post, first in ((5, True), (6, False)):
        src = la_cfg(1, 3, 7, 0, 0x20, post) + "la_arm\n" + lit("r1", 4) + "csrw r1, LA_CTRL\nx: jmp x\n"
        b, model, st = await port_run(dut, [src], 300, stim=lambda n: (n * 40503) & 0xFFFF, clock=first)
        a = ex_cycles(b, is_pctl(K.PCTL_LA_ARM))[0]
        f = ex_cycles(b, lambda t, i: i >> 12 == K.OP_CSR and i >> 11 & 1 and (i & 0xFF) == K.CSR_LA_CTRL)[0]
        pre = len([c for c in range(a + 1, f + 1) if (c - a - 1) % 8 == 0])
        assert pre == 2, (a, f)
        total = pre + post
        regs = await la_csrs(b)
        assert regs["TIDX"] == pre and regs["TTIME"] == f & 0xFFFF, regs
        assert regs["CTRL"] == (total >= 8) << 3 | DONE, (post, regs)
        assert regs["PTR"] == total % 8


def la_program(rng, t):
    """Random LA-heavy program: configuration, ARM/STOP/FORCE, TRIG, status reads, and loads
    and stores in and around the capture region."""
    L = [f"ldi r0, {0xF0 + 8 * t}", "top:"]
    for _ in range(rng.randint(6, 14)):
        c = rng.randrange(8)
        if c == 0:
            L.append(la_cfg(rng.getrandbits(1), rng.choice([0, 1, 2, 3, 4, 9, 12]), rng.choice([0, 0, 1, 3, 255]),
                            rng.choice([0xFFFF, 0x00FF, 0x8001, 0]), rng.choice([0x80, 0x87, 0x1F0]),
                            rng.choice([0, 1, 3, 9, 1023])))
        elif c == 1:
            L.append("la_arm")
        elif c == 2:
            L.append(rng.choice(["la_stop", "trig 0", f"trig {rng.randrange(256)}"]))
        elif c == 3:
            L.append(lit("r1", rng.randrange(8)) + "csrw r1, LA_CTRL")
        elif c == 4:
            L.append(f"csrr r5, {rng.choice(['LA_CTRL', 'LA_PTR', 'LA_TIDX', 'LA_TTIME', 'LA_CFG'])}\n"
                     f"st r5, [r0+{rng.randrange(16)}]")
        elif c == 5:
            L.append(f"ld r6, [r0+{rng.randrange(64)}]\nst r6, [r0+{rng.randrange(16)}]")
        elif c == 6:
            L.append("\n".join(f"st r{rng.randrange(8)}, [r0+{rng.randrange(16)}]" for _ in range(rng.randint(1, 5))))
        else:
            L.append("nop\n" * rng.randint(1, 30))
    L.append("jmp top")
    return "\n".join(L)


@cocotb.test()
async def test_lockstep_la(dut):
    """X1 for R7: random LA-heavy programs over random tables and random pins, in lockstep."""
    from test_core import SEEDS, SEED_OFFSET, pin_stim, random_table
    for seed in range(max(2, SEEDS // 2)):
        rng = random.Random(7000 + SEED_OFFSET + seed)
        srcs = [la_program(rng, t) for t in range(4)]
        tbl = random_table(rng) if rng.random() < 0.7 else None
        _, model, _ = await port_run(dut, srcs, 2500, stim=pin_stim(7000 + seed), table=tbl, clock=seed == 0)
        dut._log.info("seed %d LA coverage %s", seed, model.la.stats)
