"""Directed oracle tests: a thread halted by the host while it is blocked in WAIT.

docs/ports.md says what WAIT does while a thread runs but not what happens when the host
halts a thread that is blocked in it. These tests pin down the behaviour, written from the
spec's rules rather than from the model:

  * HALT stops the thread at the WAIT: its PC stays at the WAIT, nothing retires for it.
  * TS: "on pass, PTS = TIME of the latched edge". A halted WAIT never passes, so PTS must
    not change while the thread is halted, whatever the pin does.
  * Edge WAIT: "an edge before the first evaluation does not count". After RUN the WAIT is
    evaluated afresh, so an edge that happened while the thread was halted does not pass it;
    the next edge after RUN does.
  * Level WAIT: checked in RD each turn, so it passes in the first turn after RUN if the
    level holds by then.
  * TO: passes in the first turn whose RD cycle has reached PT, so a timeout that expired
    while halted passes in the first turn after RUN, with C = 1 and TIMEOUT set.

Each test also runs in lockstep with the model (retire trace, state, pins), as the other
core-level tests do.
"""
import cocotb

from test_core import D_CSR_RD, Bench, K, Model, assemble, compare, compare_pins, replay
from test_core import D_REG_WR

PSTAT_TIMEOUT = 1 << 13

# What HALT does to an armed WAIT edge watcher. Thomas chose "keep" on 2026-12-08: the port
# keeps its edge watcher armed while the thread is halted, like the rest of the port, so an
# edge after the WAIT armed is never missed and passes the WAIT in the first turn after RUN.
# The RTL and model still disarm on HALT ("disarm"), so both tests are expected to fail until
# pe_port.v and model/pe_port.py implement "keep"; then drop RTL_DISARMS.
HALT_POLICY = "keep"
RTL_DISARMS = False


class Stim:
    """Input space I0-I15 as a function of the cycle, with changes scheduled while running."""

    def __init__(self, init=0):
        self.chg = [(0, init)]
        self.last_read = -1

    def at(self, cycle, value):
        assert cycle > self.chg[-1][0]
        assert cycle > self.last_read, "stimulus change scheduled in the past"
        self.chg.append((cycle, value))

    def value_now(self):
        return self.chg[-1][1]

    def drive(self, n):
        """Called by the bench for the cycle it drives: later changes must be after it."""
        self.last_read = max(self.last_read, n)
        return self(n)

    def __call__(self, n):
        v = self.chg[0][1]
        for c, val in self.chg:
            if c <= n:
                v = val
        return v


async def setup(dut, srcs, stim, pts_r7=None):
    b = Bench(dut, stim.drive)
    await b.start()
    imem = [0] * 1024
    bases = [t * 64 for t in range(len(srcs))]
    for src, base in zip(srcs, bases):
        for a, w in assemble(src, base=base).items():
            imem[a] = w
    try:                                        # with the boot ROM (R5) the bench runs from RAM
        model = Model(romsel=False)
    except TypeError:                           # model without ROMSEL (before R5)
        model = Model()
    model.imem = list(imem)
    model.idx0 = 1
    model.pins_in = stim
    await b.load(imem, [0] * 1024, [[0] * 8 for _ in range(4)])
    for t, p in enumerate(bases):
        await b.op(D_REG_WR, thread=t, addr=8, wdata=p)
        model.pc[t] = p
    if pts_r7 is not None:                      # r7 = TIME + pts_r7 in every thread
        b.r7 = (await b.now() + pts_r7) & 0xFFFF
        for t in range(len(srcs)):
            await b.op(D_REG_WR, thread=t, addr=7, wdata=b.r7)
            model.regs[t][7] = b.r7
    return b, model, bases


async def finish(dut, b, model):
    await b.halt(0xF)
    await b.wait(8)
    st = await b.readback()
    replay(model, b.events, await b.now(), st)
    compare(model, st, b.trace, dut._log)
    compare_pins(model, b.pin_trace)
    return st


def retired(b, t, pc):
    """Non-blocked retire records of thread t at pc."""
    return [r for r in b.trace if r[1] == t and r[2] == pc and not r[4]]


async def pts(b, t):
    v, _, _ = await b.op(D_CSR_RD, thread=t, addr=K.CSR_PTS)
    return v


@cocotb.test(expect_fail=HALT_POLICY == "keep" and RTL_DISARMS)
async def test_halt_while_waiting(dut):
    """Four threads blocked in WAIT (rise+TS, high, rise with TO, fall) are halted; while
    halted, every condition becomes true and the timeout expires. After RUN the level and TO
    waits pass in their first turn. "keep": the edge waits also pass in their first turn,
    T0 with PTS = the edge seen while halted. "disarm": they need a new edge after RUN."""
    keep = HALT_POLICY == "keep"
    I8, I9, I10, I11 = 1 << 8, 1 << 9, 1 << 10, 1 << 11
    stim = Stim(init=I11)                       # I11 starts high for the fall wait
    t0 = "ldi r0, 32\nwait.ts rise, 8\ngett r5\ngetts r6\nst r5, [r0+0]\nst r6, [r0+1]\nhalt\n"
    t1 = "ldi r0, 40\nwait high, 9\ngett r5\nst r5, [r0+0]\nhalt\n"
    t2 = ("ldi r0, 48\nsetpt r7\nwait.to rise, 10\nbnc nto\nldi r4, 1\nst r4, [r0+0]\n"
          "nto: gett r5\nst r5, [r0+1]\ncsrr r5, PSTAT\nst r5, [r0+2]\nhalt\n")
    t3 = "ldi r0, 56\nwait fall, 11\ngett r5\nst r5, [r0+0]\nhalt\n"
    b, model, bases = await setup(dut, [t0, t1, t2, t3], stim, pts_r7=400)
    wait_pc = [bases[0] + 1, bases[1] + 1, bases[2] + 2, bases[3] + 1]

    await b.run(0xF)
    await b.wait(60)                            # all four are blocked and armed
    for t in range(4):
        assert not retired(b, t, wait_pc[t]), f"T{t} passed its WAIT before any pin moved"
    pts0 = [await pts(b, t) for t in range(4)]

    await b.halt(0xF)
    h = await b.now()
    stim.at(h + 20, I8 | I9 | I11)              # T0 rise, T1 high
    stim.at(h + 30, I8 | I9)                    # T3 fall
    await b.wait(T_HALTED := 500)               # T2's PT (r7 = run + 400) expires while halted
    n_before = len(b.trace)
    assert all(r[0] < h + 2 for r in b.trace), "a halted thread retired an instruction"
    for t in range(1, 4) if keep else range(4):     # "keep": T0's watcher may latch the edge
        assert await pts(b, t) == pts0[t], f"T{t}: PTS changed while the thread was halted"

    await b.run(0xF)
    r = await b.now()
    await b.wait(60)
    assert retired(b, 1, wait_pc[1]), "T1: level WAIT (high) holds after RUN and must pass"
    assert retired(b, 2, wait_pc[2]), "T2: the timeout expired while halted; WAIT.TO must pass"
    if keep:
        assert retired(b, 0, wait_pc[0]), "T0: the rise seen while halted must pass the WAIT after RUN"
        assert retired(b, 3, wait_pc[3]), "T3: the fall seen while halted must pass the WAIT after RUN"
    else:
        assert not retired(b, 0, wait_pc[0]), "T0: the rise happened while halted and must not count"
        assert not retired(b, 3, wait_pc[3]), "T3: the fall happened while halted and must not count"
    for rec in b.trace[n_before:]:
        if rec[2] == wait_pc[rec[1]] and not rec[4] and (keep or rec[1] in (1, 2)):
            assert rec[0] - r <= 12, f"T{rec[1]}: WAIT passed {rec[0] - r} cycles after RUN, not in its first turns"

    m16 = lambda v: v & 0xFFFF
    if not keep:
        e = await b.now() + 10
        stim.at(e, I9)                              # I8 low
        stim.at(e + 20, I8 | I9 | I11)              # new rise on I8 (and I11 back high)
        stim.at(e + 40, I8 | I9)                    # new fall on I11
        await b.wait(120)
        assert retired(b, 0, wait_pc[0]), "T0: WAIT rise must pass on the first rise after RUN"
        assert retired(b, 3, wait_pc[3]), "T3: WAIT fall must pass on the first fall after RUN"

    st = await finish(dut, b, model)
    d = st["dmem"]
    if keep:
        assert d[33] == m16(h + 20), f"T0 PTS = cycle of the rise seen while halted ({m16(h + 20)}), got {d[33]}"
        assert 0 < m16(d[32] - r) <= 12, "T0 passes in its first turns after RUN"
        assert 0 < m16(d[56] - r) <= 12, "T3 passes in its first turns after RUN"
    else:
        assert d[33] == m16(e + 20), f"T0 PTS = cycle of the rise after RUN ({m16(e + 20)}), got {d[33]}"
        assert 0 < m16(d[32] - (e + 20)) <= 12, "T0 passes within a turn of the new rise"
        assert 0 < m16(d[56] - (e + 40)) <= 12, "T3 passes within a turn of the new fall"
    assert d[48] == 1, "T2: C = 1 (timed out)"
    assert d[50] & PSTAT_TIMEOUT, "T2: TIMEOUT set"


@cocotb.test(expect_fail=HALT_POLICY == "disarm" or RTL_DISARMS)
async def test_halt_edge_race(dut):
    """A rising edge on I8 lands around the HALT of a thread blocked in WAIT.TS rise, at
    offsets from about 10 cycles before the HALT acknowledge to 4 after.

    "disarm" policy: if the WAIT did not pass before the HALT, PTS must not change (TS writes
    PTS only on a pass) and the WAIT must not pass after RUN without a new edge.
    "keep" policy: the edge is never missed: the WAIT passes (before the HALT or in the first
    turn after RUN) with PTS = the edge cycle, without a new edge.

    Expected to fail until the RTL and model implement "keep": today an edge latched in the
    last cycles before the HALT writes PTS and is then dropped."""
    I8 = 1 << 8
    stim = Stim(init=0)
    # Loop: wait for a rise with TS, store PTS and a counter, wait for the fall, repeat.
    t0 = ("ldi r0, 32\nloop: wait.ts rise, 8\ngetts r6\nst r6, [r0+0]\naddi r0, r0, 1\n"
          "wait fall, 8\njmp loop\n")
    b, model, bases = await setup(dut, [t0], stim)
    rise_pc = bases[0] + 1
    await b.run(1)
    await b.wait(40)
    # measure the host HALT latency once: cycles from `now` to the acknowledged HALT
    now = await b.now()
    await b.halt(1)
    lat = b.events[-1][0] - now
    await b.run(1)
    await b.wait(20)
    errors, outcome = [], {}
    for plan in range(-10, 5):
        n0 = len(retired(b, 0, rise_pc))
        p0 = await pts(b, 0)
        now = await b.now()
        edge = now + 16 + plan                  # planned offset of the edge from the HALT ack
        stim.at(edge, I8)                       # (always in the future: the stimulus is causal)
        await b.wait(16 - lat)
        await b.halt(1)
        off = edge - b.events[-1][0]            # actual offset (host latency varies by a cycle)
        await b.wait(12)
        passed = len(retired(b, 0, rise_pc)) > n0
        p1 = await pts(b, 0)
        await b.run(1)
        await b.wait(30)
        after = len(retired(b, 0, rise_pc)) > n0
        p2 = await pts(b, 0)
        outcome[off] = "before HALT" if passed else ("after RUN" if after else "dropped")
        if passed and p1 != edge & 0xFFFF:
            errors.append(f"offset {off}: WAIT passed, PTS {p1} want edge {edge & 0xFFFF}")
        if HALT_POLICY == "disarm" and not passed:
            if p1 != p0:
                errors.append(f"offset {off}: WAIT did not pass before the HALT but PTS changed {p0} -> {p1}")
            if after:
                errors.append(f"offset {off}: an edge from before RUN passed the WAIT")
        if HALT_POLICY == "keep":
            if not (passed or after):
                errors.append(f"offset {off}: the edge was missed (WAIT did not pass after RUN)")
            elif p2 != edge & 0xFFFF:
                errors.append(f"offset {off}: PTS {p2} want edge {edge & 0xFFFF}")
        if not (passed or after):               # give it a fresh edge so the loop moves on
            now = await b.now()
            stim.at(now + 2, 0)
            stim.at(now + 12, I8)
            await b.wait(40)
            if len(retired(b, 0, rise_pc)) != n0 + 1:
                errors.append(f"offset {off}: a new rise after RUN did not pass the WAIT")
        now = await b.now()
        stim.at(now + 2, 0)                     # fall: the loop goes back to the rise wait
        await b.wait(40)
    dut._log.info("edge around HALT, offset -> outcome: %s", dict(sorted(outcome.items())))
    await finish(dut, b, model)                 # lockstep still holds: the model does the same
    assert "before HALT" in outcome.values(), "the sweep must reach edges that pass before the HALT"
    assert not errors, "\n".join(errors)
