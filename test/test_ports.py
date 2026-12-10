"""R3 directed port tests (T-TIME, T-PORT) at core level.

Every test runs in lockstep with the model (retire trace, state, pins every cycle), and in
addition checks the pins against an oracle written here from docs/ports.md:
  * divider: bit k of a transfer that fires in cycle f is on the port from f + 1 + ceil(k*P/16)
  * timed ops: the port output changes in cycle T + 1 (the pad, one flop later, in T + 2)
At core level pins_out is the port output (the pad flop is in the top level).
"""
import math
import random

import cocotb

from test_core import (D_CSR_RD, D_CSR_WR, D_REG_WR, Bench, K, Model, assemble, compare,
                       compare_pins, loopback, replay)

PSTAT_BUSY = 1 << 6


async def port_run(dut, srcs, cycles, stim=None, bases=None, host_csrs=(), r7_ahead=None, on_run=None, loop=False,
                   table=None, clock=True):
    """Assemble one program per thread (thread t at bases[t]), run, lockstep-check, return
    (bench, model, state)."""
    b = Bench(dut, stim)
    if loop:                                     # I0-I7 = O0-O7 two cycles earlier
        base_stim = stim or (lambda n: 0)
        b.pins = loopback(base_stim, b.outs)
    await b.start(clock=clock)
    imem = [0] * 1024
    bases = bases or [t * 256 for t in range(len(srcs))]
    for src, base in zip(srcs, bases):
        for a, w in assemble(src, base=base).items():
            imem[a] = w
    model = Model(romsel=False)
    model.imem = list(imem)
    model.idx0 = 1
    model.pins_in = stim
    if loop:
        mouts = {}
        model.pins_in = loopback(base_stim, mouts)
        model.pin_hook = mouts
    await b.load(imem, [0] * 1024, [[0] * 8 for _ in range(4)])
    for t, p in enumerate(bases):
        await b.op(D_REG_WR, thread=t, addr=8, wdata=p)
        model.pc[t] = p
    if r7_ahead is not None:                     # r7 = TIME + r7_ahead in every thread
        b.r7 = (await b.now() + r7_ahead) & 0xFFFF
        for t in range(len(srcs)):
            await b.op(D_REG_WR, thread=t, addr=7, wdata=b.r7)
            model.regs[t][7] = b.r7
    for t, a, v in host_csrs:
        await b.op(D_CSR_WR, thread=t, addr=a, wdata=v)
        b.events.append((None, "csr", (t, a, v)))
    if table:
        await b.load_table(*table)
    if on_run:
        on_run(await b.now())
    await b.run((1 << len(srcs)) - 1)
    await b.wait(cycles)
    await b.halt(0xF)
    await b.wait(8)
    st = await b.readback()
    # host CSR writes happened before RUN: apply them to the model up front
    for _, kind, (t, a, v) in [e for e in b.events if e[1] == "csr"]:
        model.host_csr_write(t, a, v)
    b.events = [e for e in b.events if e[1] != "csr"]
    replay(model, b.events, await b.now(), st)
    compare(model, st, b.trace, dut._log)
    compare_pins(model, b.pin_trace)
    return b, model, st


def pin_wave(bench):
    return {c: o for c, o, _ in bench.pin_trace}


def ex_cycles(bench, pred):
    """EX cycles of the non-blocked instructions (from the RTL retire trace) matching pred."""
    return [cyc + 2 for (cyc, t, pc, insn, blk, slot, bor) in bench.trace if not blk and pred(t, insn)]


def is_pctl(act):
    return lambda t, insn: insn >> 12 == K.OP_PCTL and (insn >> 8 & 15) == act


def lit(reg, v):
    return f"ldi {reg}, {v & 0xFF}\nldih {reg}, {v >> 8 & 0xFF}\n"


WAIT_IDLE = """
w{i}:   csrr r5, PSTAT
        btst r5, 6
        bnz w{i}
"""


@cocotb.test()
async def test_tx_divider_all_fractions(dut):
    """T-PORT-02 / X2: SHIFT TX, LSB first, 16 bits, PDIV 1-3 and 7 with all 16 PFRAC values."""
    rng = random.Random(42)
    cfgs = [(d, f) for d in (1, 2, 3, 7) for f in range(16)]
    words = [rng.getrandbits(16) for _ in cfgs]
    src = lit("r1", 1 << 4 | 0) + "csrw r1, POUTWIN\n"
    src += lit("r1", K.PM_SHIFT | 1 << 3 | 1 << 14) + "csrw r1, PMODE\n"
    for i, ((d, f), w) in enumerate(zip(cfgs, words)):
        src += lit("r1", d) + "csrw r1, PDIV\n" + f"ldi r1, {f}\ncsrw r1, PFRAC\n"
        src += lit("r2", w) + "push r2\nstart_tx 16\n" + WAIT_IDLE.format(i=i)
    src += "halt\n"
    b, model, st = await port_run(dut, [src], 9000, bases=[0])
    starts = ex_cycles(b, is_pctl(K.PCTL_START_TX))
    assert len(starts) == len(cfgs)
    wave = pin_wave(b)
    for (d, f), w, fc in zip(cfgs, words, starts):
        P = d * 16 + f
        s = fc + 1
        assert wave[fc] & 1 == 1, "idle level before the start"
        for k in range(16):
            lo, hi = s + math.ceil(k * P / 16), s + math.ceil((k + 1) * P / 16)
            for c in range(lo, hi):
                assert wave[c] & 1 == w >> k & 1, f"P={P}/16 bit {k} cycle {c - s}"
        end = s + math.ceil(16 * P / 16)
        assert wave[end] & 1 == 1, f"P={P}/16: idle after the last bit"


@cocotb.test()
async def test_tx_groups_and_msb(dut):
    """T-PORT-02: MSB first, 2 and 4 pins per shift, odd bit counts, windows not at 0."""
    cases = [(0, 1, 9, 0x1A5), (0, 2, 12, 0xBEE), (0, 4, 16, 0xC3A5), (1, 2, 10, 0x2F1), (1, 4, 8, 0x5A)]
    src = ""
    for i, (lsb, k, n, w) in enumerate(cases):
        pm = K.PM_SHIFT | lsb << 3 | {1: 0, 2: 1, 4: 2, 8: 3}[k] << 4
        src += lit("r1", 8 << 4 | 4) + "csrw r1, POUTWIN\n"            # pins 4..11
        src += lit("r1", pm) + "csrw r1, PMODE\n" + lit("r1", 2) + "csrw r1, PDIV\n"
        src += lit("r2", w) + f"push r2\nstart_tx {n}\n" + WAIT_IDLE.format(i=i)
    src += "halt\n"
    b, model, st = await port_run(dut, [src], 2500, bases=[0])
    starts = ex_cycles(b, is_pctl(K.PCTL_START_TX))
    wave = pin_wave(b)
    for (lsb, k, n, w), fc in zip(cases, starts):
        s = fc + 1
        ticks = math.ceil(n / k)
        reg = w if lsb else (w << (16 - n)) & 0xFFFF
        for g in range(ticks):
            grp = reg & ((1 << k) - 1) if lsb else reg >> (16 - k)
            for c in (s + 2 * g, s + 2 * g + 1):
                assert (wave[c] >> 4) & ((1 << k) - 1) == grp, f"lsb={lsb} k={k} group {g}"
            reg = (reg >> k) if lsb else (reg << k) & 0xFFFF
        assert (wave[s + 2 * ticks] >> 4) & ((1 << k) - 1) == 0, "idle low after the word"


@cocotb.test()
async def test_timed_distances(dut):
    """T-TIME-02/03: timed SETP at d = 1..5, 100, 32767 fires in cycle T; d = 0, 32768 and the
    past fire at a+1 and set LATE."""
    dists = [1, 2, 3, 4, 5, 100, 32767, 0, 32768, 40000]
    src = lit("r1", 1 << 4) + "csrw r1, POUTWIN\n"
    for i, d in enumerate(dists):
        # T = TIME(gett EX) + 20 + d: setp.t is the 5th instruction after gett and a single
        # thread on the reset table issues every 4th cycle, so it reaches EX 20 cycles later.
        src += f"gett r3\n{lit('r4', (d + 20) & 0xFFFF)}add r3, r3, r4\nsetpt r3\nsetp.t {(i + 1) & 1}\n"
        wait = (d if d < 0x8000 else 0) // 4 + 20      # one djnz per iteration = 4 cycles
        src += lit("r6", wait) + f"d{i}: djnz r6, d{i}\n"
        src += "csrr r5, PSTAT\nst r5, [r0+" + str(i) + "]\nclrflags 1\n"
    src += "halt\n"
    b, model, st = await port_run(dut, [src], 40000, bases=[0])
    gets = ex_cycles(b, lambda t, insn: insn >> 12 == K.OP_SYS and (insn >> 8 & 15) == K.SYS_GETT)
    accs = ex_cycles(b, lambda t, insn: insn >> 12 == K.OP_PINS)
    assert len(gets) == len(accs) == len(dists), "all cases ran"
    wave = pin_wave(b)
    for i, (d, g, a) in enumerate(zip(dists, gets, accs)):
        assert a - g == 20, f"case {i}: setp.t reaches EX {a - g} cycles after gett"
        T = (g + d + 20) & 0xFFFF
        dd = (T - a) & 0xFFFF
        late = dd == 0 or dd >= 0x8000
        fire = a + 1 if late else a + dd
        want = (i + 1) & 1
        assert wave[fire] & 1 != want and wave[fire + 1] & 1 == want, f"d={d}: change at cycle {fire + 1}"
        assert bool(st["dmem"][i] >> 8 & 1) == late, f"d={d}: LATE flag"


@cocotb.test()
async def test_timed_slot_and_four_threads(dut):
    """T-TIME-04: back-to-back timed ops block until the slot frees, order kept.
    T-TIME-07: four threads, same T, all four pins change in the same cycle."""
    own = 1 << 8 | 2 << 16 | 3 << 24                  # O0, O4, O8, O12 owned by ports 0..3
    srcs = []
    for t in range(4):
        s = lit("r1", 1 << 4 | 4 * t) + "csrw r1, POUTWIN\n"
        if t == 0:
            s += lit("r1", own & 0xFFFF) + "csrw r1, PINOWN_LO\n" + lit("r1", own >> 16) + "csrw r1, PINOWN_HI\n"
        s += "ldi r3, 8\nadd r3, r7, r3\nldi r4, 16\nadd r4, r7, r4\n"
        s += "setpt r7\nsetp.t 1\n"                    # T = r7 (host-written TIME + 400)
        s += "setpt r3\nsetp.t 0\n"                    # blocks until the first fires
        s += "setpt r4\nsetp.t 1\nhalt\n"
        srcs.append(s)
    b, model, st = await port_run(dut, srcs, 600, r7_ahead=400)
    wave = {c & 0xFFFF: o for c, o in pin_wave(b).items()}
    T = b.r7
    for t in range(4):
        assert wave[T] >> 4 * t & 1 == 0 and wave[T + 1] >> 4 * t & 1 == 1, f"T{t} first edge at T+1"
        # each thread issues every 4th cycle, so the blocked op is accepted by T+4 < T+8
        assert wave[T + 8] >> 4 * t & 1 == 1 and wave[T + 9] >> 4 * t & 1 == 0, f"T{t} second edge at T+9"
        assert wave[T + 16] >> 4 * t & 1 == 0 and wave[T + 17] >> 4 * t & 1 == 1, f"T{t} third edge at T+17"
    blocked = [r for r in b.trace if r[4] and r[3] >> 12 == K.OP_PINS]
    assert blocked, "the second timed op should have blocked on the full slot"


@cocotb.test()
async def test_fifo_frames_underflow_overflow(dut):
    """T-PORT-07/08/09: autopull frame of 3 words; underflow mid-frame; RX overflow drops the new word."""
    src = lit("r1", 1 << 4) + "csrw r1, POUTWIN\n" + lit("r1", 1 << 4) + "csrw r1, PINWIN\n"
    src += lit("r1", K.PM_SHIFT | 1 << 3 | 1 << 12 | 1 << 14) + "csrw r1, PMODE\n"
    src += lit("r1", 3 << 5) + "csrw r1, PCOUNT\n"
    # 2-deep FIFO: the third word is pushed while the first is on the wire
    src += lit("r2", 0x00A5) + "push r2\n" + lit("r2", 0x005A) + "push r2\n" + lit("r3", 0x00FF)
    src += "start_tx 8\npush r3\n" + WAIT_IDLE.format(i=0)
    src += "csrr r5, PSTAT\nst r5, [r0+0]\n"                 # no underflow expected
    src += lit("r2", 0x0011) + "push r2\nstart_tx 8\n" + WAIT_IDLE.format(i=1)
    src += "csrr r5, PSTAT\nst r5, [r0+1]\nclrflags 255\n"   # underflow after word 1 of 3
    # unlimited frame (F = 0): the FIFO running empty ends the transfer cleanly
    src += "csrw r0, PCOUNT\n" + lit("r2", 0x0033) + "push r2\npush r2\nstart_tx 8\n" + WAIT_IDLE.format(i=3)
    src += "csrr r5, PSTAT\nst r5, [r0+7]\n"
    # RX, autopush, unlimited frame, no resync: 5 words into a 2-deep FIFO -> overflow
    src += lit("r1", K.PM_SHIFT | 1 << 3 | 1 << 13) + "csrw r1, PMODE\n"
    src += lit("r1", 5 << 5) + "csrw r1, PCOUNT\n"
    src += "start_rx 4\n" + WAIT_IDLE.format(i=2)
    src += "csrr r5, PSTAT\nst r5, [r0+2]\n"
    for i in range(2):
        src += f"pull r4\nst r4, [r0+{3 + i}]\n"
    src += "halt\n"
    stim = lambda n: 0x0001 if (n // 4) % 2 else 0x0000        # I0 toggles every 4 cycles
    b, model, st = await port_run(dut, [src], 1500, stim=stim, bases=[0])
    d = st["dmem"]
    assert not d[0] >> 9 & 1, "no underflow on a full frame"
    assert d[1] >> 9 & 1, "underflow mid-frame"
    assert not d[7] >> 9 & 1, "F = 0: an empty FIFO ends the frame without underflow"
    assert d[2] >> 10 & 1 and (d[2] >> 3 & 7) == 2, "overflow, FIFO full"
    wave = pin_wave(b)
    f0 = ex_cycles(b, is_pctl(K.PCTL_START_TX))[0]
    bits = [wave[f0 + 1 + k] & 1 for k in range(24)]
    exp = [(w >> k) & 1 for w in (0xA5, 0x5A, 0xFF) for k in range(8)]
    assert bits == exp, "three words back to back with no gap"
    assert wave[f0 + 25] & 1 == 1, "idle high after the frame"


@cocotb.test()
async def test_rx_resync_majority(dut):
    """T-PORT-03: UART-style RX with start-edge resync, mid-bit sampling and majority-3 against
    one-cycle glitches; PTS = start-edge cycle."""
    P = 8                                           # bit period in cycles
    frames = [0x200 | d << 1 for d in (0xD2, 0x61, 0xFF, 0x00)]   # start 0, 8 data, stop 1 (LSB first)
    gap = 140
    at = {"t0": 1 << 40}                            # set to RUN + 300 when the program starts

    def stim(n):
        for i, fr in enumerate(frames):
            s = at["t0"] + i * gap
            if s <= n < s + 10 * P:
                k = (n - s) // P
                v = fr >> k & 1
                if (n - s) % P == 3 + i % 3 and 0 < k < 9:   # one-cycle glitch around mid-bit
                    v ^= 1
                return v
        return 1
    src = lit("r1", 1 << 4) + "csrw r1, PINWIN\n"
    src += lit("r1", K.PM_SHIFT | 1 << 3 | 1 << 9 | 1 << 10 | 1 << 13 | 1 << 14) + "csrw r1, PMODE\n"
    src += lit("r1", P) + "csrw r1, PDIV\n"
    src += "start_rx 10\n"
    for i in range(len(frames)):
        src += f"pull r4\nst r4, [r0+{i}]\ngetts r6\nst r6, [r0+{8 + i}]\n"
    src += "stop\nhalt\n"
    b, model, st = await port_run(dut, [src], 1200, stim=stim, bases=[0],
                                  on_run=lambda now: at.update(t0=now + 300))
    edges = [at["t0"] + i * gap for i in range(len(frames))]
    for i, fr in enumerate(frames):
        assert st["dmem"][i] == fr, f"frame {i}: got {st['dmem'][i]:#x} want {fr:#x}"
        # majority filter delays the detected edge by one cycle only when the glitch hits;
        # the edge itself is clean here, so PTS is the first cycle the input showed 0
        assert st["dmem"][8 + i] in (edges[i] & 0xFFFF, (edges[i] + 1) & 0xFFFF), f"PTS frame {i}"


@cocotb.test()
async def test_gpio_windows_and_ownership(dut):
    """T-PORT-01/18: windows at the edges (base 0, base 15, count 1, 8, 16), OE, INP over the
    input space including the host pins, two ports sharing the pins through PINOWN."""
    own = 0
    for j in range(14):
        own |= (1 if j >= 8 else 0) << 2 * j        # O8..O13 to port 1
    s0 = lit("r1", 16 << 4 | 15) + "csrw r1, POUTWIN\n"   # base 15 is stored as 12: O0 = bit 4
    s0 += lit("r1", own & 0xFFFF) + "csrw r1, PINOWN_LO\n" + lit("r1", own >> 16) + "csrw r1, PINOWN_HI\n"
    s0 += lit("r2", 0xA5C3) + "outp r2\nsetoe 0xF0\n"
    s0 += lit("r1", 16 << 4 | 8) + "csrw r1, PINWIN\ninp r4\nst r4, [r0+0]\n"
    s0 += lit("r1", 1 << 4 | 15) + "csrw r1, PINWIN\ninp r4\nst r4, [r0+1]\nhalt\n"
    s1 = lit("r1", 8 << 4 | 8) + "csrw r1, POUTWIN\n" + lit("r2", 0x00FF) + "outp r2\nsetoe 0xFF\nhalt\n"
    stim = lambda n: 0xB6D3
    b, model, st = await port_run(dut, [s0, s1], 200, stim=stim)
    o, e = b.pin_trace[-1][1], b.pin_trace[-1][2]
    exp_o = exp_e = 0
    for j in range(14):
        if j < 8:
            bit = (j - 12) % 16
            exp_o |= (0xA5C3 >> bit & 1) << j
            exp_e |= (0x00F0 >> bit & 1) << j
        else:
            bit = j - 8
            if bit < 8:
                exp_o |= (0x00FF >> bit & 1) << j
                exp_e |= (0x00FF >> bit & 1) << j
    assert (o, e) == (exp_o, exp_e), f"pins {o:04x}/{e:04x} want {exp_o:04x}/{exp_e:04x}"
    v = 0xB6D3
    assert st["dmem"][0] == ((v >> 8) | (v << 8)) & 0xFFFF, "INP base 8 count 16 wraps"
    assert st["dmem"][1] == v >> 15 & 1, "INP base 15 count 1 = host MOSI"
