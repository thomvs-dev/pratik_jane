"""Core-level tests: directed ISA checks and lockstep against model/pe_model.py.

Lockstep (X1): the same initial state goes into the RTL and the model, host events
(RUN, HALT, STEP, table loads) are replayed into the model at the exact cycles the
RTL acknowledged them, and then:
  * every instruction leaving RD must match (issue cycle, thread, PC, opcode,
    blocked, slot index, borrowed) record by record, and
  * registers, PCs, flags, ILLEGAL, event flags, mailbox state and all of DMEM must
    match after the run.
"""
import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly, RisingEdge

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "model"))
import pe_consts as K  # noqa: E402
from pe_asm import assemble  # noqa: E402
from pe_model import Model  # noqa: E402

D_IMEM_WR, D_IMEM_RD, D_DMEM_WR, D_DMEM_RD = 1, 2, 3, 4
D_CSR_WR, D_CSR_RD, D_RUN, D_HALT, D_STEP = 5, 6, 7, 8, 9
D_REG_RD, D_REG_WR, D_STATUS, D_MBOX_WR, D_MBOX_RD = 10, 11, 12, 13, 14

SEEDS = int(os.environ.get("LOCKSTEP_SEEDS", "12"))
SEED_OFFSET = int(os.environ.get("LOCKSTEP_SEED_OFFSET", "0"))   # rerun one failing seed
CYCLES = int(os.environ.get("LOCKSTEP_CYCLES", "3000"))


class Bench:
    def __init__(self, dut):
        self.dut = dut
        self.events = []          # (cycle, kind, arg) for the model
        self.trace = []

    async def start(self, clock=True):
        d = self.dut
        if clock:                      # cocotb stops the clock at the end of each test
            Clock(d.clk, 10, unit="ns").start()
        else:
            await FallingEdge(d.clk)
        d.rst.value = 1
        d.h_req.value = 0
        for _ in range(3):
            await RisingEdge(d.clk)
        await FallingEdge(d.clk)
        d.rst.value = 0
        cocotb.start_soon(self.monitor())

    async def monitor(self):
        d = self.dut
        while True:
            await RisingEdge(d.clk)
            await ReadOnly()
            if int(d.t_valid.value):
                self.trace.append((int(d.t_cycle.value), int(d.t_thread.value), int(d.t_pc.value),
                                   int(d.t_insn.value), bool(int(d.t_blocked.value)),
                                   int(d.t_slot.value), bool(int(d.t_borrowed.value))))

    async def op(self, cmd, thread=0, addr=0, wdata=0):
        d = self.dut
        await FallingEdge(d.clk)
        d.h_cmd.value, d.h_thread.value, d.h_addr.value, d.h_wdata.value = cmd, thread, addr, wdata & 0xFFFF
        d.h_req.value = 1
        while True:
            await RisingEdge(d.clk)
            await ReadOnly()
            if int(d.h_ack.value):
                res = (int(d.h_rdata.value), int(d.h_err.value), int(d.time_now.value))
                break
        await FallingEdge(d.clk)
        d.h_req.value = 0
        return res

    async def run(self, mask):
        _, _, t = await self.op(D_RUN, wdata=mask)
        self.events.append((t, "run", mask))

    async def halt(self, mask):
        _, _, t = await self.op(D_HALT, wdata=mask)
        self.events.append((t, "halt", mask))

    async def step(self, mask):
        _, _, t = await self.op(D_STEP, wdata=mask)
        self.events.append((t, "step", mask))

    async def load_table(self, length, borrow, entries):
        tab = list(entries) + [0] * (8 - len(entries))
        await self.op(D_CSR_WR, addr=K.CSR_SCHED_CTRL, wdata=(length - 1) | borrow << 3)
        for i in range(4):
            _, err, t = await self.op(D_CSR_WR, addr=K.CSR_SCHED_TAB0 + i, wdata=tab[2 * i + 1] << 8 | tab[2 * i])
            assert not err
        self.events.append((t, "table", (length, bool(borrow), tab)))

    async def wait(self, n):
        for _ in range(n):
            await RisingEdge(self.dut.clk)

    async def now(self):
        await ReadOnly()
        return int(self.dut.time_now.value)

    async def load(self, imem, dmem, regs):
        for a, w in enumerate(imem):
            await self.op(D_IMEM_WR, addr=a, wdata=w)
        for a, w in enumerate(dmem):
            await self.op(D_DMEM_WR, addr=a, wdata=w)
        for t in range(4):
            for r in range(8):
                await self.op(D_REG_WR, thread=t, addr=r, wdata=regs[t][r])

    async def readback(self):
        st = {"regs": [], "pc": [], "z": [], "c": [], "ill": []}
        for t in range(4):
            st["regs"].append([(await self.op(D_REG_RD, thread=t, addr=r))[0] for r in range(8)])
            st["pc"].append((await self.op(D_REG_RD, thread=t, addr=8))[0])
            f = (await self.op(D_REG_RD, thread=t, addr=9))[0]
            st["z"].append(f & 1)
            st["c"].append(f >> 1 & 1)
            st["ill"].append((await self.op(D_CSR_RD, thread=t, addr=K.CSR_TSTAT))[0] & 1)
        st["evf"] = (await self.op(D_CSR_RD, addr=K.CSR_EVFLAGS))[0]
        st["mfull"] = (await self.op(D_CSR_RD, addr=K.CSR_MBSTAT))[0]
        st["dmem"] = [(await self.op(D_DMEM_RD, addr=a))[0] for a in range(1024)]
        return st


def replay(model, events, end):
    """Run the model to cycle `end`, applying host events at their RTL cycles."""
    ev = sorted(events, key=lambda e: e[0])
    i = 0
    while model.now < end:
        while i < len(ev) and ev[i][0] <= model.now:
            t, kind, arg = ev[i]
            if kind == "run":
                model.run(arg)
            elif kind == "halt":
                model.halt(arg)
            elif kind == "step":
                model.step_req(arg)
            elif kind == "table":
                ln, br, tab = arg
                model.load_table(ln, br, tab, t + 2)
            i += 1
        model.cycle()


def compare(model, st, rtl_trace, log):
    mt = [r.key() for r in model.trace]
    n = min(len(mt), len(rtl_trace))
    for i in range(n):
        if mt[i] != rtl_trace[i]:
            ctx = "\n".join(f"  model {mt[j]}  rtl {rtl_trace[j]}" for j in range(max(0, i - 4), min(n, i + 3)))
            raise AssertionError(f"trace mismatch at record {i}:\n{ctx}")
    assert len(mt) == len(rtl_trace), f"trace length model {len(mt)} rtl {len(rtl_trace)}"
    if os.environ.get("LOCKSTEP_DUMP"):
        with open(os.environ["LOCKSTEP_DUMP"], "w") as f:
            for r in model.trace:
                f.write(f"{r.cycle} T{r.thread} pc={r.pc} insn={r.insn:04x} blk={int(r.blocked)} slot={r.slot} b={int(r.borrowed)}\n")
    for t in range(4):
        assert st["regs"][t] == model.regs[t], f"T{t} regs rtl {st['regs'][t]} model {model.regs[t]}"
        assert st["pc"][t] == model.pc[t], f"T{t} pc rtl {st['pc'][t]} model {model.pc[t]}"
        assert st["z"][t] == model.z[t] and st["c"][t] == model.c[t], f"T{t} flags"
        assert st["ill"][t] == model.illegal[t], f"T{t} ILLEGAL"
    assert st["evf"] == model.evf, f"event flags rtl {st['evf']:02x} model {model.evf:02x}"
    assert st["mfull"] == sum(int(f) << i for i, f in enumerate(model.mfull)), "mailbox full bits"
    bad = [a for a in range(1024) if st["dmem"][a] != model.dmem[a]]
    assert not bad, f"DMEM differs at {bad[:8]}"
    log.info("lockstep OK: %d retire records, %d blocked", len(mt), sum(r.blocked for r in model.trace))


# ---------------------------------------------------------------- random programs
def random_insn(rng):
    w = rng.getrandbits(16)
    op, sub = w >> 12, w >> 8 & 15
    if op == K.OP_SYS and sub == K.SYS_HALT and rng.random() < 0.9:
        w &= ~0x0F00                      # mostly NOP instead of HALT
    if op in (K.OP_LD, K.OP_ST) and rng.random() < 0.5:
        w = (w & ~(7 << 6)) | (rng.choice([0, 1]) << 6)    # reuse a couple of base registers
    if op == K.OP_SYS and sub == K.SYS_WAITT and rng.random() < 0.7:
        w = (w & 0xFFF8) | 0               # r0, often a small value: short waits
    return w


def random_table(rng):
    while True:
        ln = rng.randint(2, 8)
        ent = []
        for _ in range(ln):
            en = rng.random() < 0.85
            ent.append(en << 5 | rng.randrange(4) << 3 | (rng.random() < 0.5) << 2 | rng.randrange(4))
        ok = all(not (ent[i] >> 5 & 1 and ent[(i + 1) % ln] >> 5 & 1 and
                      (ent[i] >> 3 & 3) == (ent[(i + 1) % ln] >> 3 & 3)) for i in range(ln))
        if ok and any(e >> 5 & 1 for e in ent):
            return ln, rng.random() < 0.6, ent


async def lockstep_case(bench, rng, use_table, log):
    imem = [random_insn(rng) for _ in range(1024)]
    # a few tight loops so threads do not wander off at once
    for t in range(4):
        base = rng.randrange(0, 1000)
        imem[base] = assemble(f"djnz r{rng.randrange(1, 7)}, {base}", base=base).get(base, imem[base])
    dmem = [rng.getrandbits(16) for _ in range(1024)]
    regs = [[rng.getrandbits(16) if rng.random() < 0.7 else rng.randrange(4) for _ in range(8)] for _ in range(4)]
    model = Model()
    model.imem, model.dmem = list(imem), list(dmem)
    model.regs = [list(r) for r in regs]
    model.idx0 = 1
    pcs = [rng.randrange(1024) for _ in range(4)]
    await bench.load(imem, dmem, regs)
    for t in range(4):
        await bench.op(D_REG_WR, thread=t, addr=8, wdata=pcs[t])
        model.pc[t] = pcs[t]
    if use_table:
        tbl = random_table(rng)
        log.info("table %s", tbl)
        await bench.load_table(*tbl)
    mask = rng.choice([0xF, 0x7, 0x5, 0x3, 0x1, 0xE, 0xD, 0xB, 0x9, 0x6])
    await bench.run(mask)
    await bench.wait(CYCLES)
    if rng.random() < 0.3:                 # exercise STEP after a halt
        await bench.halt(0xF)
        await bench.wait(5)
        for _ in range(3):
            await bench.step(rng.randrange(1, 16))
            await bench.wait(12)
    await bench.halt(0xF)
    await bench.wait(8)
    st = await bench.readback()
    end = await bench.now()
    replay(model, bench.events, end)
    compare(model, st, bench.trace, log)


@cocotb.test()
async def test_lockstep_identity(dut):
    """X1: random programs on the reset (v2) schedule."""
    for seed in range(SEEDS // 2):
        b = Bench(dut)
        await b.start(clock=seed == 0)
        await lockstep_case(b, random.Random(1000 + SEED_OFFSET + seed), False, dut._log)


@cocotb.test()
async def test_lockstep_tables(dut):
    """X1 + T-SCHED: random programs over random valid slot tables, with borrowing."""
    for seed in range(SEEDS):
        b = Bench(dut)
        await b.start(clock=seed == 0)
        await lockstep_case(b, random.Random(2000 + SEED_OFFSET + seed), True, dut._log)


# ---------------------------------------------------------------- directed tests
async def run_prog(dut, src_per_thread, cycles=400, table=None, regs=None):
    b = Bench(dut)
    await b.start()
    imem = [0] * 1024
    pcs = []
    for t, src in enumerate(src_per_thread):
        base = t * 256
        pcs.append(base)
        for a, w in assemble(src, base=base).items():
            imem[a] = w
    model = Model()
    model.imem = list(imem)
    model.idx0 = 1
    await b.load(imem, [0] * 1024, [[0] * 8 for _ in range(4)])
    for t, p in enumerate(pcs):
        await b.op(D_REG_WR, thread=t, addr=8, wdata=p)
        model.pc[t] = p
    if regs:
        for (t, r), v in regs.items():
            await b.op(D_REG_WR, thread=t, addr=r, wdata=v)
            model.regs[t][r] = v
    if table:
        await b.load_table(*table)
    await b.run((1 << len(src_per_thread)) - 1)
    await b.wait(cycles)
    await b.halt(0xF)
    await b.wait(8)
    st = await b.readback()
    replay(model, b.events, await b.now())
    compare(model, st, b.trace, dut._log)
    return st, b


@cocotb.test()
async def test_alu_and_branches(dut):
    """T-CORE-02..07: ALU results and flags, loops, CALL/JR, DJNZ, against hand values."""
    src = """
        ldi r1, 0xff
        ldih r1, 0x7f        ; r1 = 0x7fff
        addi r2, r1, 1       ; r2 = 0x8000
        add r3, r1, r2       ; 0xffff, C=0
        ldi r4, 1
        add r5, r3, r4       ; 0x0000, Z=1 C=1
        bnz fail
        bnc fail
        sub r6, r4, r2       ; 1 - 0x8000 -> borrow
        bnc fail
        ldi r0, 5
        ldi r6, 0
    loop:
        addi r6, r6, 3
        djnz r0, loop        ; r6 = 15
        call sub1            ; r7 = link
        halt
    fail:
        ldi r6, 0xEE
        halt
    sub1:
        slli r6, 2           ; 60
        jr r7
    """
    st, _ = await run_prog(dut, [src])
    r = st["regs"][0]
    assert r[1] == 0x7FFF and r[2] == 0x8000 and r[3] == 0xFFFF and r[5] == 0
    assert r[6] == 60, f"r6 = {r[6]:#x} (0xEE means a flag check branched to fail)"


@cocotb.test()
async def test_shifts_and_alui(dut):
    """T-CORE-05: shift amounts 0, 1, 15, 16+; BSET/BCLR/BTST; PAR."""
    src = """
        ldi r1, 0x81
        ldih r1, 0x80        ; 0x8081
        mov r2, r1
        srai r2, 63          ; >=16 -> 0xffff, C = sign
        mov r3, r1
        slli r3, 16          ; 0, C = bit0 = 1
        mov r4, r1
        srli r4, 15          ; 1
        mov r5, r1
        bset r5, 3           ; 0x8089
        bclr r5, 15          ; 0x0089
        btst r5, 7           ; Z = 0
        par r5               ; 0x89 has 3 ones -> C = 1
        halt
    """
    st, _ = await run_prog(dut, [src])
    r = st["regs"][0]
    assert r[2] == 0xFFFF and r[3] == 0 and r[4] == 1 and r[5] == 0x0089
    assert st["z"][0] == 0 and st["c"][0] == 1


@cocotb.test()
async def test_load_use_spacing2(dut):
    """T-SCHED: load followed at spacing 2 by a use and a DJNZ on the loaded value (bypass path)."""
    t0 = """
        ldi r1, 0x40
        ldi r2, 3
        st r2, [r1+0]
        ld r3, [r1+0]
        djnz r3, skip        ; loaded 3 -> branch
        ldi r6, 0xEE
    skip:
        ld r4, [r1+0]
        add r5, r4, r4       ; 6
        halt
    """
    t1 = "loop:\n nop\n jmp loop"
    # T0 every 2nd cycle: table 0 1 (LEN 2)
    st, _ = await run_prog(dut, [t0, t1], table=(2, 0, [0x20, 0x28]))
    r = st["regs"][0]
    assert r[5] == 6 and r[6] != 0xEE and r[3] == 2


@cocotb.test()
async def test_mailbox_and_events(dut):
    """T-EVT-01 / mailboxes: T0 sends to T1, T1 waits on a flag, WEV auto-clear."""
    t0 = """
        ldi r1, 0x55
        send r1, 1
        sev 3
        halt
    """
    t1 = """
        wev 3
        recv r2
        recvnb r3            ; empty -> C = 1
        halt
    """
    st, _ = await run_prog(dut, [t0, t1])
    assert st["regs"][1][2] == 0x55
    assert st["c"][1] == 1
    assert st["evf"] == 0 and st["mfull"] == 0


@cocotb.test()
async def test_waitt_exact(dut):
    """T-TIME / F4 shape: WAITT releases in the first owned slot with TIME - T >= 0."""
    t0 = """
        gett r1
        addi r2, r1, 31      ; T = now + 31
        waitt r2
        gett r3
        halt
    """
    st, b = await run_prog(dut, [t0])
    r = st["regs"][0]
    d = (r[3] - r[2]) & 0xFFFF
    assert d < 8, f"released {d} cycles late"


@cocotb.test()
async def test_sched_csrs_and_errors(dut):
    """T-SCHED: TSHARE values, SCHED_STAT, invalid table refuses RUN, write while running is ignored."""
    b = Bench(dut)
    await b.start()
    # adjacent owners -> invalid
    await b.load_table(4, 0, [0x20, 0x20, 0x28, 0x30])
    stat = (await b.op(D_CSR_RD, addr=K.CSR_SCHED_STAT))[0]
    assert stat & 3 == K.SERR_ADJACENT
    await b.op(D_RUN, wdata=1)
    s = (await b.op(D_REG_RD, thread=0, addr=11))[0]
    assert s & 1 == 0 and s >> 1 & 1 == 1, "RUN must be refused on an invalid table"
    # USB table 0 1 0 2 0 3 0 1
    tab = [0x20, 0x28, 0x20, 0x30, 0x20, 0x38, 0x20, 0x28]
    await b.load_table(8, 0, tab)
    ts0 = (await b.op(D_CSR_RD, thread=0, addr=K.CSR_TSHARE))[0]
    ts1 = (await b.op(D_CSR_RD, thread=1, addr=K.CSR_TSHARE))[0]
    assert ts0 == (2 << 12 | 2 << 8 | 8 << 4 | 4), hex(ts0)
    assert ts1 == (6 << 12 | 2 << 8 | 8 << 4 | 2), hex(ts1)
    await b.op(D_IMEM_WR, addr=0, wdata=assemble("x: jmp x")[0])
    await b.op(D_RUN, wdata=1)
    _, err, _ = await b.op(D_CSR_WR, addr=K.CSR_SCHED_CTRL, wdata=1)
    assert err, "scheduler write while running must be refused (SC-11)"
    stat = (await b.op(D_CSR_RD, addr=K.CSR_SCHED_STAT))[0]
    assert stat & 3 == K.SERR_RUNNING


@cocotb.test()
async def test_borrowing(dut):
    """T-SCHED / F29 shape: borrow guard rules 2 and 3, borrowed cycles only from halted owners."""
    spin = "x: addi r1, r1, 1\n jmp x"
    E = lambda owner, alt=None: 0x20 | owner << 3 | ((0x4 | alt) if alt is not None else 0)
    cases = [
        # T1 halted. Entry 2 lends to T0 (T0 issued in entry 1? no: T2 did) -> T0 gets entries 0 and 2.
        ((4, 1, [E(0), E(2), E(1, 0), E(3)]), 0b1101, {0: 2, 2: 1, 3: 1}),
        # Rule 3: entry 0's ALT is T0 but T0 owns entry 1 -> refused, idle.
        ((4, 1, [E(1, 0), E(0), E(2), E(3)]), 0b1101, {0: 1, 2: 1, 3: 1}),
        # Rule 2: entry 1's ALT is T0, which issued in entry 0 -> refused, idle.
        ((4, 1, [E(0), E(1, 0), E(2), E(3)]), 0b1101, {0: 1, 2: 1, 3: 1}),
        # Background thread T3 owns nothing, runs only on T2's cycles while T2 is halted.
        ((4, 1, [E(0), E(1), E(0), E(2, 3)]), 0b1011, {0: 2, 1: 1, 3: 1}),
    ]
    first = True
    for table, mask, share in cases:
        b = Bench(dut)
        await b.start(clock=first)
        first = False
        imem = [0] * 1024
        for t in range(4):
            for a, w in assemble(spin, base=t * 256).items():
                imem[a] = w
        await b.load(imem, [0] * 1024, [[0] * 8 for _ in range(4)])
        model = Model()
        model.imem, model.idx0 = list(imem), 1
        for t in range(4):
            await b.op(D_REG_WR, thread=t, addr=8, wdata=t * 256)
            model.pc[t] = t * 256
        await b.load_table(*table)
        await b.run(mask)
        await b.wait(400)
        await b.halt(0xF)
        await b.wait(8)
        st = await b.readback()
        replay(model, b.events, await b.now())
        compare(model, st, b.trace, dut._log)
        # per-thread issue counts over a steady window of 4 * 50 cycles
        recs = [r for r in b.trace if 200 <= r[0] - b.events[-2][0] < 400]
        got = {t: sum(1 for r in recs if r[1] == t) / 50 for t in range(4)}
        for t in range(4):
            assert abs(got[t] - share.get(t, 0)) < 0.05, f"table {table}: thread {t} issued {got[t]} per turn"
        # spacing >= 2 for every thread (F2c)
        last = {}
        for r in b.trace:
            if r[1] in last:
                assert r[0] - last[r[1]] >= 2, f"spacing violation {r}"
            last[r[1]] = r[0]
