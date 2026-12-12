"""Core-level tests: directed ISA checks and lockstep against model/pe_model.py.

Lockstep (X1): the same initial state goes into the RTL and the model, host events
(RUN, HALT, STEP, table loads) are replayed into the model at the exact cycles the
RTL acknowledged them, and then:
  * every instruction leaving RD must match (issue cycle, thread, PC, opcode,
    blocked, slot index, borrowed) record by record, and
  * registers, PCs, flags, ILLEGAL, event flags, mailbox state and all of DMEM must
    match after the run.
"""
import bisect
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


CRC_CSRS = [0x40, 0x41, 0x42, 0x43, 0x44, 0x48, 0x49, 0x4A, 0x4B, 0x4C]
LA_CSRS = list(range(0x60, 0x68)) + [0x68, 0x75, 0x76]   # + ROMSEL, ATTN_EN
MT_CSRS = list(range(0x80, 0x94)) + [0x9F]                # match unit (docs/match.md)
PORT_CSRS = [0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27, 0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x2D, 0x2F]


def pin_stim(seed):
    """Input space stimulus: a new random value every 4 to 40 cycles, as a function of the cycle."""
    rng = random.Random(seed * 7919 + 17)
    edges, vals = [0], [rng.getrandbits(16)]
    cache = {}

    def f(n):
        if n in cache:
            return cache[n]
        while edges[-1] <= n:
            edges.append(edges[-1] + rng.randint(4, 40))
            vals.append(rng.getrandbits(16))
        i = bisect.bisect_right(edges, n) - 1
        cache[n] = vals[i]
        return vals[i]
    return f


def loopback(stim, outs):
    """Input space for cycle n: I0-I7 = pins_out O0-O7 of cycle n-2 (the top level's
    synchroniser delay), I8-I15 = stimulus. `outs` maps cycle -> pins_out."""
    def f(n):
        return (stim(n) & 0xFF00) | (outs.get(n - 2, 0) & 0xFF)
    return f


class Bench:
    def __init__(self, dut, pins=None):
        self.dut = dut
        self.events = []          # (cycle, kind, arg) for the model
        self.trace = []
        self.pins = pins          # callable cycle -> input space value, or None
        self.pin_trace = []
        self.outs = {}            # cycle -> pins_out (for loopback stimulus)

    async def start(self, clock=True, rom=False):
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
        d.pins_in.value = 0
        d.rst.value = 0
        cocotb.start_soon(self.monitor())
        if self.pins:
            cocotb.start_soon(self.drive_pins())
        if not rom:
            await self.op(D_CSR_WR, addr=K.CSR_ROMSEL, wdata=0)  # fetch PC 0-31 from IMEM, not the boot ROM

    async def drive_pins(self):
        d = self.dut
        while True:
            await FallingEdge(d.clk)
            d.pins_in.value = self.pins(int(d.time_now.value))

    async def monitor(self):
        d = self.dut
        while True:
            await RisingEdge(d.clk)
            await ReadOnly()
            if not int(d.rst.value):
                self.pin_trace.append((int(d.time_now.value), int(d.pins_out.value), int(d.pins_oe.value)))
                self.outs[self.pin_trace[-1][0]] = self.pin_trace[-1][1]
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
        # stop the logic analyzer so DMEM stops changing, and let its FIFO drain
        _, _, t = await self.op(D_CSR_WR, addr=K.CSR_LA_CTRL, wdata=2)
        self.events.append((t - 1, "csrt", (0, K.CSR_LA_CTRL, 2)))
        await self.wait(4)
        for t in range(4):
            st["regs"].append([(await self.op(D_REG_RD, thread=t, addr=r))[0] for r in range(8)])
            st["pc"].append((await self.op(D_REG_RD, thread=t, addr=8))[0])
            f = (await self.op(D_REG_RD, thread=t, addr=9))[0]
            st["z"].append(f & 1)
            st["c"].append(f >> 1 & 1)
            ts = (await self.op(D_CSR_RD, thread=t, addr=K.CSR_TSTAT))[0]
            st["ill"].append(ts & 1)
            st.setdefault("own", []).append(ts >> 1 & 1)
        st["evf"] = (await self.op(D_CSR_RD, addr=K.CSR_EVFLAGS))[0]
        st["mfull"] = (await self.op(D_CSR_RD, addr=K.CSR_MBSTAT))[0]
        st["dmem"] = [(await self.op(D_DMEM_RD, addr=a))[0] for a in range(1024)]
        # ports keep running while the threads are halted: remember when each value was read
        st["port"] = []
        for t in range(4):
            for a in PORT_CSRS:
                v, _, when = await self.op(D_CSR_RD, thread=t, addr=a)
                st["port"].append((when - 1, t, a, v))       # value of the cycle before the ack
        st["pinown"] = [(await self.op(D_CSR_RD, addr=a))[0] for a in (K.CSR_PINOWN_LO, K.CSR_PINOWN_HI)]
        st["odfl"] = [(await self.op(D_CSR_RD, addr=a))[0] for a in (K.CSR_ODEN, K.CSR_FILT)]
        st["hown"] = (await self.op(D_CSR_RD, addr=K.CSR_HOWN))[0]
        for a in CRC_CSRS + LA_CSRS + MT_CSRS:   # CRC units keep snooping running ports
            v, _, when = await self.op(D_CSR_RD, addr=a)
            st["port"].append((when - 1, None, a, v))
        return st


def replay(model, events, end, st=None):
    """Run the model to cycle `end`, applying host events at their RTL cycles. Port CSR
    reads in st["port"] are sampled from the model at the cycle the RTL read them."""
    ev = sorted(events, key=lambda e: e[0])
    probes = sorted(st["port"], key=lambda p: p[0]) if st and "port" in st else []
    model.port_probe = []
    j = 0
    i = 0
    while model.now < end:
        while j < len(probes) and probes[j][0] <= model.now:
            c, t, a, v = probes[j]
            mv = model.ports[t].csr_read(a, 0) if t is not None else model.csr_read(a, 0)
            model.port_probe.append((c, t, a, v, mv))
            j += 1
        while i < len(ev) and ev[i][0] <= model.now:
            t, kind, arg = ev[i]
            if kind == "run":
                model.run(arg)
            elif kind == "halt":
                model.halt(arg)
            elif kind == "step":
                model.step_req(arg)
            elif kind == "bp":                 # breakpoint register write (thread halted)
                th, v = arg
                model.bp_en[th], model.bp_pc[th] = v >> 15 & 1, v & 0x3FF
            elif kind == "csrt":               # host CSR write acknowledged in cycle t + 1
                model.host_csr_write(*arg)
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
        assert st["own"][t] == model.ownerr[t], f"T{t} OWNERR"
    assert st["evf"] == model.evf, f"event flags rtl {st['evf']:02x} model {model.evf:02x}"
    assert st["mfull"] == sum(int(f) << i for i, f in enumerate(model.mfull)), "mailbox full bits"
    bad = [a for a in range(1024) if st["dmem"][a] != model.dmem[a]]
    assert not bad, f"DMEM differs at {bad[:8]}"
    for c, t, a, rv, mv in getattr(model, "port_probe", []):
        assert rv == mv, f"T{t} CSR {a:#x} at cycle {c}: rtl {rv:#06x} model {mv:#06x}"
    assert st["pinown"] == [model.pinown & 0xFFFF, model.pinown >> 16], "PINOWN"
    assert st["odfl"] == [model.oden, model.filt], "ODEN / FILT"
    assert st["hown"] == model.hown, "HOWN"
    log.info("lockstep OK: %d retire records, %d blocked", len(mt), sum(r.blocked for r in model.trace))


def compare_pins(model, rtl_pins):
    mp = {c: (o, e) for c, o, e in model.pin_trace}
    n = 0
    for c, o, e in rtl_pins:
        if c in mp:
            n += 1
            assert mp[c] == (o, e), (f"pins differ at cycle {c}: rtl out {o:04x} oe {e:04x} "
                                     f"model out {mp[c][0]:04x} oe {mp[c][1]:04x}")
    assert n > 0
    return n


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
    if op == K.OP_CSR and rng.random() < 0.5:   # port and pin CSRs
        w = (w & 0xFF00) | rng.choice([0x20, 0x21, 0x22, 0x23, 0x24, 0x26, 0x27, 0x2A, 0x2B,
                                       0x2C, 0x2D, 0x2E, 0x2F, 0x70, 0x71, 0x25, 0x28, 0x29,
                                       0x72, 0x73])
    if op == K.OP_SYS and sub in (K.SYS_SEV, K.SYS_CEV) and rng.random() < 0.5:
        w = (w & 0xF0FF) | rng.choice([K.SYS_PUSH, K.SYS_PULL, K.SYS_SETPT, K.SYS_GETTS]) << 8
    if op == K.OP_WAIT and rng.random() < 0.8:
        w |= 1 << 9                        # mostly with timeout: keep threads moving
    if op == K.OP_SYS and (w >> 8 & 15) in (K.SYS_PUSH, K.SYS_PULL) and rng.random() < 0.8:
        w |= 0x80                          # mostly non-blocking: keep threads moving
    return w


def match_op(rng, lit, wide=False):
    """One random match-unit operation (assembly lines). Keys come from the ports' RX words,
    the pins and MATCH; actions set flags, trigger the LA and fire event PSTARTs."""
    c = rng.randrange(8)
    k = rng.randrange(4)
    if c == 0:
        return (lit("r1", rng.getrandbits(16)) + [f"csrw r1, MT_VAL{k}"] +
                lit("r1", rng.choice([0, 0, 1, 3, 0x11, 0xF] if wide else [0, 1, 3, 0xF, 0xFF, rng.getrandbits(16)])) +
                [f"csrw r1, MT_MASK{k}"])
    if c == 1:
        src = rng.choice([1, 2, 3, 4, 5, 5, 6, 6, 0, 7])
        cfgv = src | rng.choice([0, 1, 2, 3, 4, 5]) << 3 | rng.randrange(8) << 6
        return lit("r1", cfgv) + [f"csrw r1, MT_CFG{k}"]
    if c == 2:
        return (lit("r1", rng.getrandbits(3)) + ["csrw r1, MT_SEQ"] +
                lit("r1", rng.choice([0, 3, 10, 40, rng.getrandbits(16)])) + ["csrw r1, MT_SEQTO"])
    if c == 3:
        wm1 = rng.choice([3, 4, 5, 7]) if wide else rng.randrange(16)
        lk = (rng.randrange(4) | (rng.random() < 0.8) << 3 | rng.getrandbits(1) << 4 |
              rng.choice([0, 0, 2, 5]) << 5 | wm1 << 9)
        lkb = rng.choice([0x300, 0x301, 0x320]) if wide else rng.randrange(1024)
        return (lit("r1", lkb) + ["csrw r1, MT_LKBASE"] + lit("r1", lk) + ["csrw r1, MT_LKCFG"] +
                lit("r1", rng.getrandbits(15)) + ["csrw r1, MT_LKACT"])
    if c == 4:
        pre = lit("r1", cfg_insn := 6 | rng.choice([0, 1, 2]) << 3) + [f"csrw r1, MT_CFG{k}"] if wide else []
        return pre + lit("r2", rng.getrandbits(16)) + ["match r5, r2", f"st r5, [r0+{rng.randrange(64)}]"]
    if c == 5:
        reg = rng.choice(["MT_HIT", "MT_SEQ", "MT_LKSTAT", "MT_LKSTAT", "MT_CFG0"])
        return [f"csrr r5, {reg}", f"st r5, [r0+{rng.randrange(64)}]"]
    if c == 6:
        return lit("r1", rng.getrandbits(6)) + ["csrw r1, MT_HIT"]
    return [f"wev {rng.randrange(8)}"] if rng.random() < 0.1 else [f"cev {rng.randrange(8)}"]


def port_program(rng, t, p_match=0.0):
    """Structured random port program for thread t (assembly text, base t*256)."""
    base = t * 256
    L = [f"ldi r0, {t * 64}"]
    if t == 0:                    # thread 0 hands out the pins: mostly 2 per port on uio, rest random
        own = 0
        for j in range(14):
            o = (j // 2) % 4 if j < 8 and rng.random() < 0.8 else rng.randrange(4)
            own |= o << 2 * j
        L += [f"ldi r1, {own & 0xFF}", f"ldih r1, {own >> 8 & 0xFF}", "csrw r1, PINOWN_LO"]
        L += [f"ldi r1, {own >> 16 & 0xFF}", f"ldih r1, {own >> 24 & 0xFF}", "csrw r1, PINOWN_HI"]
        # CRC A to thread 0 or 2, B to 1 or 3: threads mostly use unit t & 1 (see op 17/18)
        hown = rng.choice([0, 2]) | rng.choice([1, 3]) << 2 | rng.randrange(4) << 6
        L += [f"ldi r1, {hown & 0xFF}", "csrw r1, HOWN"]
    L.append("top:")

    def lit(reg, v):
        return [f"ldi {reg}, {v & 0xFF}", f"ldih {reg}, {v >> 8 & 0xFF}"]

    def cfg():
        mode = rng.choice([0, 1, 1, 2, 2, 3, 3, 4])
        k = rng.choice([0, 0, 0, 1, 2, 3])
        pm = (mode | rng.getrandbits(1) << 3 | k << 4 | rng.getrandbits(1) << 9 |
              rng.getrandbits(1) << 10 | rng.getrandbits(1) << 12 | rng.getrandbits(1) << 13 |
              rng.getrandbits(1) << 14 | rng.getrandbits(2) << 7)
        out = []
        out += lit("r1", pm) + ["csrw r1, PMODE"]
        out += lit("r1", rng.choice([0, 1, 1, 2, 3, 5])) + ["csrw r1, PDIV"]
        out += [f"ldi r1, {rng.randrange(16)}", "csrw r1, PFRAC"]
        ob = 2 * t if rng.random() < 0.7 else rng.randrange(16)
        out += lit("r1", rng.randrange(1, 17) << 4 | ob) + ["csrw r1, POUTWIN"]
        ib = rng.randrange(8) if rng.random() < 0.8 else rng.randrange(16)
        out += lit("r1", rng.randrange(1, 17) << 4 | ib) + ["csrw r1, PINWIN"]
        out += lit("r1", rng.choice([0, 1, 2, 3]) << 5) + ["csrw r1, PCOUNT"]
        out += [f"ldi r1, {rng.choice([0, 1, 1, 2])}", "csrw r1, PSTART"]
        out += [f"ldi r1, {rng.choice([k + 1, k + 2, rng.randrange(16)])}", "csrw r1, PCLKPIN"]
        return out

    def op():
        if p_match and rng.random() < p_match:
            return match_op(rng, lit)
        c = rng.randrange(20)
        n = rng.randint(1, 16)
        if c == 0:
            return lit("r2", rng.getrandbits(16)) + [rng.choice(["push r2", "pushnb r2", "pushnb r2"])]
        if c == 1:
            kind = rng.choice(['start_tx', 'start_tx', 'start_rx', 'start_rx', 'start_txrx'])
            pre = []
            if kind != "start_rx":
                for _ in range(rng.randint(0, 3)):
                    pre += lit("r2", rng.getrandbits(16)) + ["pushnb r2"]
            return pre + [f"{kind}{rng.choice(['', '', '.t'])} {n}"]
        if c == 2:
            return ["gett r3", f"addi r3, r3, {rng.randint(-4, 31)}", "setpt r3"]
        if c == 3:
            k = rng.choice(["setp", "setoe"])
            return [f"{k}{rng.choice(['', '.t'])} {rng.getrandbits(8)}"]
        if c == 4:
            return lit("r2", rng.getrandbits(16)) + [f"outp{rng.choice(['', '.t'])} r2"]
        if c == 5:
            return ["pullnb r4", f"st r4, [r0+{rng.randrange(64)}]"]
        if c == 6:
            return ["csrr r5, PSTAT", f"st r5, [r0+{rng.randrange(64)}]"]
        if c == 7:
            return ["getts r6", f"st r6, [r0+{rng.randrange(64)}]"]
        if c == 8:
            return [rng.choice(["stop", "flush", "clrflags 255", f"setmode {rng.getrandbits(8)}"])]
        if c == 9:
            return ["inp r7", f"st r7, [r0+{rng.randrange(64)}]"]
        if c == 10:
            return [f"ldi r5, {rng.randint(1, 30)}", f"d{len(L)}_{rng.getrandbits(20)}:", ]
        if c == 11:
            return ["csrr r5, PIN", f"st r5, [r0+{rng.randrange(64)}]"]
        if c == 12:
            return lit("r1", rng.getrandbits(16)) + [rng.choice(["csrw r1, POUT", "csrw r1, POE", "csrw r1, PT",
                                                                  "csrw r1, PSTAT", "csrw r1, PDIV"])]
        if c == 14:          # WAIT with a timeout armed a little ahead
            w = rng.choice(["wait.to low", "wait.to high", "wait.to rise", "wait.to fall",
                            "wait.to.ts rise", "wait.to.ts fall", "wait.to.ts high"])
            pre = ["gett r3", f"addi r3, r3, {rng.randint(4, 31)}", "setpt r3"]
            return pre + [f"{w}, {rng.randrange(16)}", "csrr r5, PSTAT", f"st r5, [r0+{rng.randrange(64)}]"]
        if c == 15:
            pre = ["gett r3", f"addi r3, r3, {rng.randint(4, 31)}", "setpt r3"]
            return (pre + lit("r1", rng.getrandbits(16)) + ["csrw r1, PMATCH"] +
                    lit("r1", rng.choice([1, 3, 0xF, rng.getrandbits(16)])) + ["csrw r1, PMASK",
                    rng.choice(["waitp.to", "waitp.to.ts"]), "getts r6", f"st r6, [r0+{rng.randrange(64)}]"])
        if c == 16:
            return lit("r1", rng.getrandbits(16)) + [rng.choice(["csrw r1, ODEN", "csrw r1, FILT"])]
        if c == 17:          # CRC unit config (docs/crc.md), sometimes snooping a port
            u = t & 1 if rng.random() < 0.85 else rng.randrange(2)
            pre = "CRCB_" if u else "CRCA_"
            cfgv = (rng.randrange(32) | rng.getrandbits(2) << 5 | (rng.random() < 0.4) << 7 |
                    rng.getrandbits(3) << 8 | rng.choice([0, 0, 1, 3]) << 11)
            return (lit("r1", cfgv) + [f"csrw r1, {pre}CFG"] + lit("r1", rng.getrandbits(16)) +
                    [f"csrw r1, {pre}POLY_LO"] + lit("r1", rng.getrandbits(16)) +
                    [f"csrw r1, {pre}{rng.choice(['POLY_HI', 'VAL_HI', 'VAL_LO'])}", f"crcclr {u}"])
        if c == 18:          # CRC feeds, often back to back (CRCBUSY), then read the value
            u = t & 1 if rng.random() < 0.85 else rng.randrange(2)
            out = []
            for _ in range(rng.randint(1, 3)):
                out += lit("r2", rng.getrandbits(16)) + [f"{rng.choice(['crc', 'crc.msb'])} {u}, r2, {rng.randint(1, 16)}"]
            if rng.random() < 0.3:
                out.insert(len(out) - 1, f"crc {u}, r2, {rng.randint(9, 16)}")
            reg = rng.choice(["VAL_LO", "VAL_HI", "CFG"])
            return out + [f"csrr r5, CRC{'B' if u else 'A'}_{reg}", f"st r5, [r0+{rng.randrange(64)}]"]
        if c == 13:          # match unit (docs/match.md): config, MATCH, status
            return match_op(rng, lit)
        if c == 19:          # helper ownership and OWNERR
            if rng.random() < 0.25:
                return [f"ldi r1, {rng.getrandbits(8)}", "csrw r1, HOWN"]
            return ["csrr r5, TSTAT", f"st r5, [r0+{rng.randrange(64)}]", "ldi r1, 2", "csrw r1, TSTAT"]
        return ["pull r4", f"st r4, [r0+{rng.randrange(64)}]"] if rng.random() < 0.3 else ["nop"]

    for _ in range(rng.randint(1, 3)):
        L += cfg()
        for _ in range(rng.randint(6, 16)):
            ins = op()
            if ins[-1].endswith(":"):             # delay loop
                lab = ins[-1][:-1]
                L += [ins[0], f"{lab}:", f"djnz r5, {lab}"]
            else:
                L += ins
    L.append("jmp top")
    return "\n".join(L), base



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
    model = Model(romsel=False)
    model.imem, model.dmem = list(imem), list(dmem)
    model.regs = [list(r) for r in regs]
    model.idx0 = 1
    model.pins_in = bench.pins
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
    replay(model, bench.events, end, st)
    compare(model, st, bench.trace, log)
    log.info("pins matched on %d cycles", compare_pins(model, bench.pin_trace))


async def port_lockstep_case(bench, rng, log):
    imem = [0] * 1024
    pcs = []
    for t in range(4):
        while True:                       # draw again if the program does not fit in 256 words
            src, base = port_program(rng, t)
            prog = assemble(src, base=base)
            if max(prog) < base + 256:
                break
        for a, w in prog.items():
            imem[a] = w
        pcs.append(base)
    model = Model(romsel=False)
    model.imem = list(imem)
    model.idx0 = 1
    mouts = {}
    model.pins_in = loopback(bench.stim, mouts)
    model.pin_hook = mouts
    await bench.load(imem, [0] * 1024, [[0] * 8 for _ in range(4)])
    for t in range(4):
        await bench.op(D_REG_WR, thread=t, addr=8, wdata=pcs[t])
        model.pc[t] = pcs[t]
    if rng.random() < 0.5:
        await bench.load_table(*random_table(rng))
    await bench.run(0xF)
    await bench.wait(CYCLES)
    await bench.halt(0xF)
    await bench.wait(8)
    st = await bench.readback()
    end = await bench.now()
    replay(model, bench.events, end, st)
    compare(model, st, bench.trace, log)
    log.info("pins matched on %d cycles", compare_pins(model, bench.pin_trace))


@cocotb.test()
async def test_lockstep_ports(dut):
    """X1 for R3: structured random port programs on all four threads, pins compared every cycle."""
    for seed in range(SEEDS):
        b = Bench(dut)
        b.stim = pin_stim(3000 + SEED_OFFSET + seed)
        b.pins = loopback(b.stim, b.outs)
        await b.start(clock=seed == 0)
        await port_lockstep_case(b, random.Random(3000 + SEED_OFFSET + seed), dut._log)


@cocotb.test()
async def test_lockstep_identity(dut):
    """X1: random programs on the reset (v2) schedule."""
    for seed in range(SEEDS // 2):
        b = Bench(dut, pin_stim(1000 + SEED_OFFSET + seed))
        await b.start(clock=seed == 0)
        await lockstep_case(b, random.Random(1000 + SEED_OFFSET + seed), False, dut._log)


@cocotb.test()
async def test_lockstep_tables(dut):
    """X1 + T-SCHED: random programs over random valid slot tables, with borrowing."""
    for seed in range(SEEDS):
        b = Bench(dut, pin_stim(2000 + SEED_OFFSET + seed))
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
    model = Model(romsel=False)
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
    replay(model, b.events, await b.now(), st)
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
async def test_step_then_table_write(dut):
    """SC-11 extended (Thomas, 2026-12-11): a scheduler write while a STEP is still pending
    is refused like a write while a thread runs, so a table commit can never restart the
    entry index under a stepping thread (formal/sched.sby cex_step showed that thread could
    then issue in two consecutive cycles). Old table: LEN 8, T0 owns only entry 7, so a STEP
    can stay pending for up to 8 cycles. The write moves T0 to entry 1. The STEP lands at every phase of the table; whenever the write comes
    while the STEP is pending it must fail and leave the table unchanged, and no thread may
    ever issue in two consecutive cycles."""
    b = Bench(dut)
    await b.start()
    await b.op(D_IMEM_WR, addr=0, wdata=assemble("x: jmp x")[0])
    old = [0x28, 0, 0, 0, 0, 0, 0, 0x20]               # T1 in entry 0, T0 in entry 7
    refused = accepted = 0
    for delay in range(10):
        await b.load_table(8, 0, old)
        await b.op(D_REG_WR, thread=0, addr=8, wdata=0)
        await b.wait(delay)
        await b.op(D_STEP, wdata=1)
        _, err, _ = await b.op(D_CSR_WR, addr=K.CSR_SCHED_TAB0, wdata=0x20 << 8 | 0x28)
        tab0 = (await b.op(D_CSR_RD, addr=K.CSR_SCHED_TAB0))[0]
        if err:
            refused += 1
            assert tab0 == old[1] << 8 | old[0], f"delay {delay}: refused write changed the table ({tab0:#x})"
            stat = (await b.op(D_CSR_RD, addr=K.CSR_SCHED_STAT))[0]
            assert stat & 3 == K.SERR_RUNNING, f"delay {delay}: SCHED_ERR {stat & 3} want RUNNING"
        else:
            accepted += 1
            assert tab0 == 0x20 << 8 | 0x28, f"delay {delay}: accepted write did not land ({tab0:#x})"
        await b.wait(20)
    for (c0, t0, *_), (c1, t1, *_) in zip(b.trace, b.trace[1:]):
        assert not (c1 == c0 + 1 and t1 == t0), f"T{t0} issued in cycles {c0} and {c1}"
    dut._log.info("table write after STEP: %d refused (STEP pending), %d accepted", refused, accepted)
    assert refused, "no write landed while the STEP was pending: the test lost its purpose"
    assert accepted, "every write was refused: a write after the STEP was served must be accepted"


@cocotb.test()
async def test_pstart_race(dut):
    """F20 finding (formal/core.sby): a START is classed timed or immediate in RD, where the
    pending-slot block is decided. A host PSTART write that lands between RD and EX must not
    turn an immediate START into a timed one, which would overwrite (drop) a pending SETP.
    T0 queues SETP.T 1 at T = now + 200, then an immediate START (PSTART = 0); the host writes
    PSTART = 1 at every delay around it. The pending SETP must always fire."""
    b = Bench(dut)
    await b.start()
    src = ("gett r3\nldi r4, 200\nadd r3, r3, r4\nsetpt r3\nsetp.t 1\nstart_tx.t 8\nx: jmp x\n")
    for a, w in sorted(assemble(src).items()):
        await b.op(D_IMEM_WR, addr=a, wdata=w)
    for delay in range(24):
        await b.halt(0xF)
        await b.op(D_CSR_WR, thread=0, addr=0x27, wdata=0)              # PSTART = 0
        await b.op(D_CSR_WR, thread=0, addr=0x2C, wdata=0)              # GOUT = 0
        await b.op(D_CSR_WR, thread=0, addr=0x2B, wdata=0x7F00)         # clear flags
        await b.op(D_REG_WR, thread=0, addr=8, wdata=0)
        await b.run(1)
        await b.wait(delay)
        await b.op(D_CSR_WR, thread=0, addr=0x27, wdata=1)              # PSTART = at T
        await b.wait(300)
        gout = (await b.op(D_CSR_RD, thread=0, addr=0x2C))[0]
        assert gout & 1, f"delay {delay}: the pending SETP.T was dropped (GOUT {gout:#x})"


@cocotb.test()
async def test_bootrom_lockstep(dut):
    """R5 boot ROM in lockstep: ROMSEL = 1 from reset, IMEM all zero. T0 sends "PE\\n" on O0,
    which is looped back to I8, T1 receives the frames and T0 echoes them. The retire trace
    proves the RTL ROM holds fw/bootrom.s; the pin wave is decoded independently."""
    outs = {}
    b = Bench(dut, pins=lambda n: (outs.get(n - 2, 0) & 1) << 8)
    b.outs = outs
    await b.start(rom=True)
    model = Model()
    model.idx0 = 1
    mouts = {}
    model.pins_in = lambda n: (mouts.get(n - 2, 0) & 1) << 8
    model.pin_hook = mouts
    await b.load([0] * 1024, [0] * 1024, [[0] * 8 for _ in range(4)])   # defined readback values
    for t in range(2):
        await b.op(D_REG_WR, thread=t, addr=6, wdata=8)
        model.regs[t][6] = 8
    await b.op(D_REG_WR, thread=1, addr=8, wdata=22)
    model.pc[1] = 22
    await b.run(0x3)
    await b.wait(2500)
    await b.halt(0xF)
    await b.wait(8)
    st = await b.readback()
    replay(model, b.events, await b.now(), st)
    compare(model, st, b.trace, dut._log)
    compare_pins(model, b.pin_trace)
    assert (await b.op(D_CSR_RD, addr=K.CSR_ROMSEL))[0] == 1
    # decode O0 as 8N1 at 8 cycles per bit (idle high once SETOE ran)
    wave = [o & 1 for _, o, _ in b.pin_trace]
    got, i = [], 0
    while i < len(wave) - 80:
        if wave[i] == 1 and wave[i + 1] == 0:
            c = i + 1 + 4
            got.append(sum(wave[c + 8 * (k + 1)] << k for k in range(8)))
            i = c + 8 * 9
        else:
            i += 1
    assert got[:6] == list(b"PE\nPE\n"), got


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
        model = Model(romsel=False)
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
        replay(model, b.events, await b.now(), st)
        compare(model, st, b.trace, dut._log)
        # per-thread issue counts over a steady window of 4 * 50 cycles
        recs = [r for r in b.trace if 200 <= r[0] - [e for e in b.events if e[1] == "run"][-1][0] < 400]
        got = {t: sum(1 for r in recs if r[1] == t) / 50 for t in range(4)}
        for t in range(4):
            assert abs(got[t] - share.get(t, 0)) < 0.05, f"table {table}: thread {t} issued {got[t]} per turn"
        # spacing >= 2 for every thread (F2c)
        last = {}
        for r in b.trace:
            if r[1] in last:
                assert r[0] - last[r[1]] >= 2, f"spacing violation {r}"
            last[r[1]] = r[0]


@cocotb.test()
async def test_breakpoints(dut):
    """T-CORE-18 / T-HOST-05: one PC breakpoint per thread halts it before the instruction runs;
    RUN and STEP step over it once; BPHIT status; disabling it; the other thread's issue cycles
    never change. Lockstep with the model throughout."""
    src0 = """
        ldi r1, 0
        ldi r2, 0
    top: addi r1, r1, 1
        st r1, [r0+0]
        addi r2, r2, 2
        st r2, [r0+1]
        jmp top
    """
    X = 4                                      # addi r2: the breakpoint
    b = Bench(dut)
    await b.start()
    imem = [0] * 1024
    for t, src in enumerate([src0, "x: addi r3, r3, 1\njmp x"]):
        for a, w in assemble(src, base=t * 256).items():
            imem[a] = w
    model = Model(romsel=False)
    model.imem, model.idx0 = list(imem), 1
    await b.load(imem, [0] * 1024, [[0] * 8 for _ in range(4)])
    for t in range(2):
        await b.op(D_REG_WR, thread=t, addr=8, wdata=t * 256)
        model.pc[t] = t * 256

    async def set_bp(t, v):
        _, err, when = await b.op(D_REG_WR, thread=t, addr=10, wdata=v)
        assert not err
        b.events.append((when, "bp", (t, v)))
        assert (await b.op(D_REG_RD, thread=t, addr=10))[0] == v

    async def t0_state():
        await b.wait(60)
        pc = (await b.op(D_REG_RD, thread=0, addr=8))[0]
        stat = (await b.op(D_REG_RD, thread=0, addr=11))[0]
        r1 = (await b.op(D_REG_RD, thread=0, addr=1))[0]
        r2 = (await b.op(D_REG_RD, thread=0, addr=2))[0]
        return pc, stat & 1, stat >> 8 & 1, r1, r2

    await set_bp(0, 0x8000 | X)
    await b.run(0b11)
    assert await t0_state() == (X, 0, 1, 1, 0), "halted before the breakpoint instruction"
    await b.run(0b01)                           # steps over X once, stops at X again
    assert await t0_state() == (X, 0, 1, 2, 2)
    await b.step(0b01)                          # STEP runs X even though it is the breakpoint
    assert await t0_state() == (X + 1, 0, 1, 2, 4)
    await b.step(0b01)
    assert await t0_state() == (X + 2, 0, 1, 2, 4)
    await b.run(0b01)
    assert await t0_state() == (X, 0, 1, 3, 4), "runs to the breakpoint again"
    await set_bp(0, X)                          # disabled
    await b.run(0b01)
    pc, run, hit, r1, r2 = await t0_state()
    assert run == 1 and hit == 0 and r1 > 5
    await b.halt(0xF)
    await b.wait(8)
    st = await b.readback()
    replay(model, b.events, await b.now(), st)
    compare(model, st, b.trace, dut._log)
    cyc = [r[0] for r in b.trace if r[1] == 1]
    assert all(y - x == 4 for x, y in zip(cyc, cyc[1:])), "T1 issue cycles changed"
    assert model.bphit[0] == 0 and not any(r[2] == X and r[4] for r in b.trace if r[1] == 0)
