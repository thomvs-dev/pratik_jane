"""Cycle-level golden model of the v3 protocol emulator core (pe_model, M1).

Written from the prose spec (docs/isa.md, v3 architecture sections 2 to 4), not from the
RTL. Encodings come from pe_consts.py, which is generated from spec/isa.yaml.

Timing model
------------
Cycle n is the value of TIME during that cycle (TIME counts from reset release).
An instruction issued (IF) in cycle c is in RD in c+1 and EX in c+2.

* The issuer of cycle n+1 is decided during cycle n from the slot table entry
  idx(n+1), the run state (minus a HALT sitting in RD in cycle n), the step
  requests, and the issuer of cycle n (borrow guard, v3 4.1).
* Everything private to a thread (registers, flags, PC, DMEM in issue order) is
  applied atomically in the instruction's RD cycle. This is exact because the same
  thread's next instruction reaches RD no earlier than c+3, and DMEM accesses
  happen in issue order (one instruction per EX/MEM cycle).
* Shared state follows the stage timing: WEV test-and-clear and SEND test-and-write
  in RD (c+1); SEV, CEV, the RECV mailbox clear, GETT and CSR reads in EX (c+2).
  Flag updates at the end of a cycle: set wins over clear (SC-10).
* WAITT compares TIME in the RD cycle.
* Ports (model/pe_port.py, docs/ports.md): block decisions in RD from the port state at
  the start of the cycle; port commands and port reads in EX; every port change at the
  end of the cycle. pin_trace holds (cycle, pins_out, pins_oe) for every cycle.
"""
from dataclasses import dataclass, field
import pe_consts as K
from pe_port import Port
from pe_crc import Crc
from pe_lcu import Lcu
from pe_la import La
from pe_match import Match
from pe_asm import assemble
from pathlib import Path

# R5 boot ROM (docs/bootrom.md): fw/bootrom.s, fetched at PC 0-31 while ROMSEL = 1
_ROM_W = assemble((Path(__file__).resolve().parent.parent / "fw" / "bootrom.s").read_text())
BOOTROM = [_ROM_W.get(a, 0) for a in range(32)]

M16 = 0xFFFF


def sx(v, bits):
    v &= (1 << bits) - 1
    return v - (1 << bits) if v >> (bits - 1) else v


@dataclass
class Retire:
    """One record per instruction leaving RD (blocked instructions included)."""
    cycle: int        # issue (IF) cycle
    thread: int
    pc: int
    insn: int
    blocked: bool
    slot: int
    borrowed: bool

    def key(self):
        return (self.cycle, self.thread, self.pc, self.insn, self.blocked, self.slot, self.borrowed)


@dataclass
class Model:
    imem: list = field(default_factory=lambda: [0] * 1024)
    dmem: list = field(default_factory=lambda: [0] * 1024)
    regs: list = field(default_factory=lambda: [[0] * 8 for _ in range(4)])
    pc: list = field(default_factory=lambda: [0] * 4)
    z: list = field(default_factory=lambda: [0] * 4)
    c: list = field(default_factory=lambda: [0] * 4)
    running: list = field(default_factory=lambda: [False] * 4)
    step_pend: list = field(default_factory=lambda: [False] * 4)
    illegal: list = field(default_factory=lambda: [0] * 4)
    blocked: list = field(default_factory=lambda: [False] * 4)
    evf: int = 0
    mbox: list = field(default_factory=lambda: [0] * 4)
    mfull: list = field(default_factory=lambda: [False] * 4)
    # scheduler CSRs (reset = v2 identity schedule)
    tab: list = field(default_factory=lambda: [0x20, 0x28, 0x30, 0x38, 0, 0, 0, 0])
    length: int = 4
    borrow_en: bool = False
    idx0: int = 0              # cycle whose issue uses entry 0 (restart point)
    now: int = 0               # current cycle n
    if_stage: tuple = None     # (thread, slot, borrowed, pc) issued in cycle now
    rd_stage: tuple = None     # issued in now-1
    ex_stage: tuple = None     # (thread, insn, pc, extra) in EX in cycle now
    trace: list = field(default_factory=list)
    ports: list = field(default_factory=lambda: [Port() for _ in range(4)])
    pinown: int = 0
    pins_in: object = None     # callable cycle -> 16-bit input space value (None = all 0)
    pin_trace: list = field(default_factory=list)
    _pinown_w: object = None
    pin_hook: object = None    # optional dict cycle -> pins_out, filled every cycle (loopback)
    oden: int = 0              # R4 open drain on O0-O7
    filt: int = 0              # R4 majority-3 filter on I0-I15
    pf1: int = 0               # raw pins_in one and two cycles ago
    pf2: int = 0
    _glob_w: dict = field(default_factory=dict)
    crcs: list = field(default_factory=lambda: [Crc(16), Crc(32)])   # R6 units A and B
    hown: int = 0              # helper owners [1:0] CRC A, [3:2] CRC B, [5:4] LCU, [7:6] match
    ownerr: list = field(default_factory=lambda: [0] * 4)
    _crc_ops: list = field(default_factory=lambda: [None, None])
    lcu: Lcu = field(default_factory=Lcu)
    _lcu_w: list = field(default_factory=list)
    romsel: bool = True                         # R5: reset value 1 (host-only CSR ROMSEL)
    attn_en: int = 0                            # R5: ATTN sources (the pin itself is not modelled)
    bp_en: list = field(default_factory=lambda: [0] * 4)        # debug unit (docs/debug.md)
    bp_pc: list = field(default_factory=lambda: [0] * 4)
    bp_skip: list = field(default_factory=lambda: [False] * 4)
    bphit: list = field(default_factory=lambda: [0] * 4)
    la: La = field(default_factory=La)          # R7 logic analyzer (docs/la.md)
    _la_hw: list = field(default_factory=list)  # host LA CSR writes of the current cycle
    mt: Match = field(default_factory=Match)    # P2 match unit (docs/match.md)
    _mt_hw: list = field(default_factory=list)  # host match CSR writes of the current cycle

    # ------------------------------------------------------------ scheduler
    def entry(self, n):
        e = self.tab[(n - self.idx0) % self.length]
        return dict(en=bool(e >> 5 & 1), owner=e >> 3 & 3, alt_en=bool(e >> 2 & 1), alt=e & 3)

    def table_error(self):
        if self.length < 2:
            return K.SERR_LEN, 0
        err, bad = K.SERR_OK, 0
        for i in range(self.length):
            a, b = self.tab[i], self.tab[(i + 1) % self.length]
            if a >> 5 & 1 and b >> 5 & 1 and (a >> 3 & 3) == (b >> 3 & 3):
                err, bad = K.SERR_ADJACENT, i       # lowest bad index reported
                break
        return err, bad

    def owns(self, t):
        return any(self.tab[i] >> 5 & 1 and (self.tab[i] >> 3 & 3) == t for i in range(self.length))

    def is_alt(self, t):
        return self.borrow_en and any(self.tab[i] >> 5 & 1 and self.tab[i] >> 2 & 1 and (self.tab[i] & 3) == t
                                      for i in range(self.length))

    def decide(self, halting):
        """Issuer of cycle now+1, decided in cycle now."""
        n1 = self.now + 1
        e, e2 = self.entry(n1), self.entry(n1 + 1)
        slot = (n1 - self.idx0) % self.length
        if not e["en"]:
            return None
        o = e["owner"]
        own_ok = (self.running[o] and o not in halting) or self.step_pend[o]
        if own_ok:
            return (o, slot, False)
        a = e["alt"]
        prev = self.if_stage[0] if self.if_stage else None
        if (self.borrow_en and e["alt_en"] and self.running[a] and a not in halting
                and prev != a and not (e2["en"] and e2["owner"] == a)):
            return (a, slot, True)
        return None

    # ------------------------------------------------------------ host side
    def run(self, mask):
        err, _ = self.table_error()
        for t in range(4):
            if mask >> t & 1 and err == K.SERR_OK and (self.owns(t) or self.is_alt(t)):
                self.running[t] = True
                self.bp_skip[t], self.bphit[t] = True, 0

    def halt(self, mask):
        for t in range(4):
            if mask >> t & 1:
                self.running[t] = False
                self.step_pend[t] = False

    def step_req(self, mask):
        err, _ = self.table_error()
        for t in range(4):
            if mask >> t & 1 and not self.running[t] and self.owns(t) and err == K.SERR_OK:
                self.step_pend[t] = True
                self.bp_skip[t] = True

    def load_table(self, length, borrow_en, entries, restart_cycle):
        self.length, self.borrow_en, self.tab = length, borrow_en, list(entries)
        self.idx0 = restart_cycle

    # ------------------------------------------------------------ one cycle
    def cycle(self):
        n = self.now
        ev_set = ev_clr = 0
        mb_writes, mb_clears = [], []
        raw = self.pins_in(n) if self.pins_in else 0
        pins = self._pins()
        port_cmd = [None] * 4
        wait_cmd = [None] * 4
        self._crc_ops = [dict(writes=[], clr=False, feed=None, host=False) for _ in range(2)]
        ownerr_set = None
        la_w, la_trig, la_arm, la_stop = list(self._la_hw), None, False, False
        self._la_hw = []
        mt_w = list(self._mt_hw)
        self._mt_hw = []
        mt_a = self.mt.actions()                 # from last cycle's registered hits (docs/match.md)
        ev_set |= mt_a["flag"]
        if mt_a["la"]:
            la_trig = (mt_a["tag"], 0)

        # ---- LA DMEM write in a cycle no thread uses (owner > LA > host). Applied before the
        # RD phase, whose loads and stores are the hardware's EX accesses of cycle n+1.
        exop = self.ex_stage[1] >> 12 if self.ex_stage else None
        law = self.la.drain(exop not in (K.OP_LD, K.OP_ST))
        if law is not None:
            a, w = law
            self.dmem[2 * a], self.dmem[2 * a + 1] = w & M16, w >> 16
        # match lookup read in a DMEM cycle no thread and no LA uses (owner > LA > lookup > host)
        self.mt.lookup_read(exop not in (K.OP_LD, K.OP_ST) and law is None, self.dmem)

        # ---- EX phase: instruction issued in n-2
        if self.ex_stage:
            t, insn, ipc, ex = self.ex_stage
            op, sub = insn >> 12, insn >> 8 & 15
            if op == K.OP_SYS:
                if sub == K.SYS_SEV:
                    ev_set |= 1 << (insn & 7)
                elif sub == K.SYS_CEV:
                    ev_clr |= 1 << (insn & 7)
                elif sub == K.SYS_GETT:
                    self.regs[t][insn & 7] = n & M16
                elif sub == K.SYS_RECV and ex.get("recv"):
                    mb_clears.append(t)
                elif sub == K.SYS_TRIG:
                    la_trig = (insn & 0xFF, t)             # the instruction wins the marker
                elif sub == K.SYS_MATCH:
                    hit, idx = self.mt.match(self.regs[t][insn >> 3 & 7])
                    self.regs[t][insn & 7] = int(hit) << 15 | idx
                    self.z[t] = int(not hit)
            elif op == K.OP_PCTL and (insn >> 8 & 15) == K.PCTL_LA_ARM:
                la_arm = True
            elif op == K.OP_PCTL and (insn >> 8 & 15) == K.PCTL_LA_STOP:
                la_stop = True
            elif op == K.OP_CSR and not insn >> 11 & 1:
                self.regs[t][insn >> 8 & 7] = self.csr_read(insn & 0xFF, t, thread_access=True)
            if op == K.OP_CSR and insn >> 11 & 1 and (insn & 0xF8) == 0x60:   # LA CSRs (docs/la.md)
                la_w.append((insn & 7, self.regs[t][insn >> 8 & 7]))
            if op == K.OP_CSR and (insn & 0xE0) == 0x80:          # match unit CSRs (docs/match.md)
                if (self.hown >> 6 & 3) != t:
                    ownerr_set = t
                elif insn >> 11 & 1:
                    mt_w.append((insn & 31, self.regs[t][insn >> 8 & 7]))
            if op == K.OP_CSR and (insn & 0xFC) == 0x50:          # LCU CSRs (docs/lcu.md)
                if (self.hown >> 4 & 3) != t:
                    ownerr_set = t
                elif insn >> 11 & 1:
                    self._lcu_w.append((insn & 3, self.regs[t][insn >> 8 & 7]))
            if self.crc_access(insn) is not None:
                u = self.crc_access(insn)
                if not self.crc_owner(u, t):
                    ownerr_set = t
                else:
                    self.crc_ex(t, insn, u)
            elif op == K.OP_CSR and insn >> 11 & 1 and (insn & 0xFF) == K.CSR_TSTAT and self.regs[t][insn >> 8 & 7] & 2:
                self.ownerr[t] = 0
            port_cmd[t] = self.port_ex(t, insn, ex, pins)

        # ---- RD phase: instruction issued in n-1
        halting = set()
        nxt_ex = None
        if self.rd_stage and self.rd_stage[4]:            # breakpoint: never executes, thread halts
            t = self.rd_stage[0]
            halting.add(t)
            self.bphit[t] = 1
        elif self.rd_stage:
            t, slot, borrowed, ipc, _ = self.rd_stage
            insn = BOOTROM[ipc] if self.romsel and ipc < 32 else self.imem[ipc]
            blocked, why, extra = self.execute_rd(t, insn, ipc, n)
            wait_cmd[t] = extra.pop("wcmd", None)
            if not blocked:
                if extra.get("wev") is not None:
                    ev_clr |= 1 << extra["wev"]
                if extra.get("send") is not None:
                    mb_writes.append(extra["send"])
                nxt_ex = (t, insn, ipc, extra)
            self.blocked[t] = blocked
            if insn >> 12 == K.OP_SYS and (insn >> 8 & 15) == K.SYS_HALT:
                halting.add(t)
            self.trace.append(Retire(n - 1, t, ipc, insn, blocked, slot, borrowed))

        # ---- scheduler: issuer of n+1
        nxt_if = self.decide(halting)
        if nxt_if is not None:
            th, slot, borrowed = nxt_if
            if not borrowed and not self.running[th] and self.step_pend[th]:
                self.step_pend[th] = False
            nxt_if = (th, slot, borrowed, None)

        # ---- pins of cycle n, then end-of-cycle port updates
        self.pin_trace.append((n,) + self.pin_outputs())
        if self.pin_hook is not None:
            self.pin_hook[n] = self.pin_trace[-1][1]
        lp = self.lcu.port
        for t in range(4):
            self.ports[t].end_cycle(n, pins, port_cmd[t], wait_cmd[t], self.running[t],
                                    lcu=self.lcu if t == lp else None, mt_ev=bool(mt_a["pst"] >> t & 1))
        for off, v in self._lcu_w:
            self.lcu.csr_write(off, v)
        self._lcu_w = []
        self.la.end_cycle(n, raw, la_w, la_trig, la_arm, la_stop)
        self.mt.end_cycle([p.rxw for p in self.ports], raw, mt_w)
        tx_ev = [p.sn_tx for p in self.ports]
        rx_ev = [p.sn_rx for p in self.ports]
        for u, c in enumerate(self.crcs):
            o = self._crc_ops[u]
            c.end_cycle(o["writes"], o["clr"], o["feed"], o["host"], c.snoop_select(tx_ev, rx_ev))
        if ownerr_set is not None:
            self.ownerr[ownerr_set] = 1
        if self._pinown_w is not None:
            self.pinown, self._pinown_w = self._pinown_w, None
        for name, v in self._glob_w.items():
            setattr(self, name, v)
        self._glob_w = {}
        self.pf1, self.pf2 = raw, self.pf1

        # ---- end of cycle n: shared-state updates
        for t in halting:
            self.running[t] = False
        for b in range(8):
            if ev_set >> b & 1:
                self.evf |= 1 << b
            elif ev_clr >> b & 1:
                self.evf &= ~(1 << b)
        for tgt, val in mb_writes:
            self.mbox[tgt] = val
            self.mfull[tgt] = True
        for tgt in mb_clears:
            self.mfull[tgt] = False

        # ---- advance the pipeline
        self.ex_stage = nxt_ex
        if self.if_stage:
            th, slot, borrowed, _ = self.if_stage
            bp = bool(self.bp_en[th]) and self.pc[th] == self.bp_pc[th] and not self.bp_skip[th]
            self.bp_skip[th] = False
            self.rd_stage = (th, slot, borrowed, self.pc[th], bp)
        else:
            self.rd_stage = None
        self.if_stage = nxt_if
        self.now = n + 1

    # The IF stage fetches pc[thread] as it stands when the instruction reaches RD:
    # the previous same-thread instruction has left RD by then (spacing >= 2), so
    # this equals the address the hardware put on IMEM.

    # ------------------------------------------------------------ RD-stage execution
    def execute_rd(self, t, insn, pc, n):
        r = self.regs[t]
        op = insn >> 12
        rdi, rsi, rti = insn >> 9 & 7, insn >> 6 & 7, insn >> 3 & 7
        seq = (pc + 1) & 0x3FF
        npc = seq
        extra = {}

        u = self.crc_access(insn)            # CRCBUSY (docs/crc.md): owner only
        if u is not None and self.crc_owner(u, t) and self.crcs[u].busy_next():
            self.pc[t] = pc
            return True, K.BLK_CRCBUSY, extra

        def setf(z=None, c=None):
            if z is not None:
                self.z[t] = int(bool(z))
            if c is not None:
                self.c[t] = int(bool(c))

        if op == K.OP_SYS:
            sub, nb, a3 = insn >> 8 & 15, insn >> 7 & 1, insn & 7
            if sub == K.SYS_WEV:
                if not self.evf >> a3 & 1:
                    self.pc[t] = pc
                    return True, K.BLK_WEV, extra
                extra["wev"] = a3
            elif sub == K.SYS_JR:
                npc = r[a3] & 0x3FF
            elif sub == K.SYS_WAITT:
                if sx((n - r[a3]) & M16, 16) < 0:
                    self.pc[t] = pc
                    return True, K.BLK_WAITT, extra
            elif sub == K.SYS_SEND:
                tgt = insn >> 4 & 3
                if self.mfull[tgt]:
                    if not nb:
                        self.pc[t] = pc
                        return True, K.BLK_SEND, extra
                    setf(c=1)                       # non-blocking failure
                else:
                    extra["send"] = (tgt, r[a3])
                    if nb:
                        setf(c=0)
            elif sub == K.SYS_RECV:
                if not self.mfull[t]:
                    if not nb:
                        self.pc[t] = pc
                        return True, K.BLK_RECV, extra
                    setf(c=1)
                else:
                    r[a3] = self.mbox[t]
                    extra["recv"] = True
                    if nb:
                        setf(c=0)
            elif sub in (K.SYS_PUSH, K.SYS_PULL):
                st = self.ports[t].status()
                ok = not (st["tx_full"] if sub == K.SYS_PUSH else st["rx_empty"])
                if not ok and not nb:
                    self.pc[t] = pc
                    return True, K.BLK_PORT, extra
                extra["pok"] = ok
                if nb:
                    setf(c=not ok)
            # MATCH: EX phase (it reads the CAM as it stands in its EX cycle)
            # NOP, HALT, SEV, CEV, GETT, TRIG and port sub-ops: nothing here
        elif op == K.OP_ALU:
            a, b, fn = r[rsi], r[rti], insn & 7
            res, cf = self.alu(fn, a, b)
            r[rdi] = res
            setf(z=res == 0, c=cf)
        elif op == K.OP_ADDI:
            r[rdi] = (r[rsi] + sx(insn & 63, 6)) & M16
        elif op == K.OP_LDI:
            imm = insn & 0xFF
            r[rdi] = (imm << 8 | r[rdi] & 0xFF) if insn >> 8 & 1 else imm
        elif op == K.OP_ALUI:
            fn, imm, a = insn >> 6 & 7, insn & 63, r[rdi]
            if fn == K.ALUI_CMPI:
                d = a - imm
                setf(z=(d & M16) == 0, c=d < 0)
            elif fn == K.ALUI_ANDI:
                r[rdi] = a & imm
                setf(z=r[rdi] == 0, c=0)
            elif fn in (K.ALUI_SLLI, K.ALUI_SRLI, K.ALUI_SRAI):
                kind = {K.ALUI_SLLI: K.ALU_SLL, K.ALUI_SRLI: K.ALU_SRL, K.ALUI_SRAI: K.ALU_SRA}[fn]
                res, cf = self.shift(kind, a, min(imm, 16))
                r[rdi] = res
                setf(z=res == 0, c=cf)
            elif fn == K.ALUI_BSET:
                r[rdi] = a | 1 << (imm & 15)
            elif fn == K.ALUI_BCLR:
                r[rdi] = a & ~(1 << (imm & 15)) & M16
            else:                                   # BTST: Z = !bit
                setf(z=not a >> (imm & 15) & 1)
        elif op == K.OP_MOVG:
            fn, a, b = insn & 7, r[rsi], r[rdi]
            if fn == K.MOVG_MOV:
                r[rdi] = a
            elif fn == K.MOVG_NOT:
                r[rdi] = ~a & M16
                setf(z=r[rdi] == 0, c=0)
            elif fn == K.MOVG_CMP:
                d = b - a
                setf(z=(d & M16) == 0, c=d < 0)
            elif fn == K.MOVG_PAR:
                setf(c=bin(a).count("1") & 1)
            else:
                self.illegal[t] = 1                 # SC-3
        elif op == K.OP_BCC:
            cond = insn >> 10 & 3
            take = [self.z[t], not self.z[t], self.c[t], not self.c[t]][cond]
            if take:
                npc = insn & 0x3FF
        elif op == K.OP_JMP:
            kind = insn >> 10 & 3
            if kind >= 2:
                self.illegal[t] = 1
            else:
                if kind == 1:
                    r[7] = seq
                npc = insn & 0x3FF
        elif op == K.OP_DJNZ:
            old = r[rdi]
            r[rdi] = (old - 1) & M16
            if old != 1:
                npc = (pc + sx(insn & 0x1FF, 9)) & 0x3FF
        elif op == K.OP_LD:
            ea = (r[rsi] + (insn & 63)) & 0x3FF
            r[rdi] = self.dmem[ea]
        elif op == K.OP_ST:
            ea = (r[rsi] + (insn & 63)) & 0x3FF
            self.dmem[ea] = r[rdi]
        elif op == K.OP_CSR:
            if insn >> 11 & 1:
                if (insn & 0xFF) == K.CSR_TSTAT and r[insn >> 8 & 7] & 1:
                    self.illegal[t] = 0
        elif op == K.OP_PINS:
            if insn >> 9 & 1 and (insn >> 10 & 3) != K.PINS_INP and self.ports[t].status()["pend"]:
                self.pc[t] = pc
                return True, K.BLK_PORT, extra
        elif op == K.OP_PCTL:
            act, imm = insn >> 8 & 15, insn & 0xFF
            if act >= 10:
                self.illegal[t] = 1
            if act in (K.PCTL_START_TX, K.PCTL_START_RX, K.PCTL_START_TXRX):
                st = self.ports[t].status()
                timed = imm >> 5 & 1 and st["start_at_t"]
                extra["ptimed"] = bool(timed)          # EX uses RD's choice (F20)
                if st["busy"] or st["pend_start"] or (timed and st["pend"]):
                    self.pc[t] = pc
                    return True, K.BLK_PORT, extra
        elif op == K.OP_WAIT:
            p = self.ports[t]
            pins = self._pins()
            cond, to, ts, pat, pin = insn >> 10 & 3, insn >> 9 & 1, insn >> 8 & 1, insn >> 7 & 1, insn & 15
            edge = cond >= K.WC_RISE
            match = p.warmed and (p.wpin, p.wfall) == (pin, cond & 1)
            if pat:
                ok = p.pat_ok(pins)
            elif edge:
                ok = match and p.wseen
            else:
                ok = (pins >> pin & 1) == (cond & 1)
            tohit = bool(to) and ((n - p.pt) & M16) < 0x8000
            if not (ok or tohit):
                if not pat and edge and not match:
                    extra["wcmd"] = dict(arm=True, pin=pin, fall=cond & 1, ts=bool(ts))
                self.pc[t] = pc
                return True, K.BLK_PORT, extra
            extra["wcmd"] = dict(clr=True, to=not ok, tsnow=ok and bool(ts) and (pat or not edge))
            if to:
                setf(c=not ok)
        self.pc[t] = npc
        return False, K.BLK_NONE, extra

    @staticmethod
    def shift(kind, a, amt):
        if amt == 0:
            return a, 0
        if kind == K.ALU_SLL:
            v = a << amt
            return v & M16, v >> 16 & 1
        if kind == K.ALU_SRL:
            return (a >> amt) & M16, a >> (amt - 1) & 1
        s = sx(a, 16)
        return (s >> amt) & M16, (s >> (amt - 1)) & 1

    def alu(self, fn, a, b):
        if fn == K.ALU_ADD:
            v = a + b
            return v & M16, v >> 16
        if fn == K.ALU_SUB:
            return (a - b) & M16, int(a < b)
        if fn == K.ALU_AND:
            return a & b, 0
        if fn == K.ALU_OR:
            return a | b, 0
        if fn == K.ALU_XOR:
            return a ^ b, 0
        return self.shift(fn, a, b & 15)

    # ------------------------------------------------------------ CSRs (EX)
    def tshare(self, t):
        L = self.length
        owned = [i for i in range(L) if self.tab[i] >> 5 & 1 and (self.tab[i] >> 3 & 3) == t]
        gaps = [((owned[(k + 1) % len(owned)] - owned[k]) % L) or L for k in range(len(owned))]
        mn = min(gaps) if gaps else 0
        mx = max(gaps) if gaps else 0
        return (mx & 15) << 12 | (mn & 15) << 8 | (L & 15) << 4 | len(owned) & 15

    def sched_stat(self):
        err, bad = self.table_error()
        cnt = [0] * 4
        for i in range(self.length):
            e = self.tab[i]
            if e >> 5 & 1:
                cnt[e >> 3 & 3] = min(3, cnt[e >> 3 & 3] + 1)
        cur = (self.now + 1 - self.idx0) % self.length
        return cnt[3] << 14 | cnt[2] << 12 | cnt[1] << 10 | cnt[0] << 8 | cur << 5 | bad << 2 | err

    def csr_read(self, a, t, thread_access=False):
        n = self.now
        tab = self.tab
        if a >> 4 == 4:
            if thread_access and not self.crc_owner(a >> 3 & 1, t):
                return 0
            return self.crcs[a >> 3 & 1].csr_read(a & 7)
        if a & 0xFC == 0x50:
            if thread_access and (self.hown >> 4 & 3) != t:
                return 0
            lp = self.ports[self.lcu.port]
            return self.lcu.csr_read(a & 3, lp, lp.inwin(self._pins()))
        if a & 0xF8 == 0x60:
            return self.la.csr_read(a & 7)
        if a & 0xE0 == 0x80:
            if thread_access and (self.hown >> 6 & 3) != t:
                return 0
            return self.mt.csr_read(a & 31)
        return {
            K.CSR_TID: t,
            K.CSR_TSTAT: self.ownerr[t] << 1 | self.illegal[t],
            K.CSR_HOWN: self.hown,
            K.CSR_ROMSEL: int(self.romsel),
            K.CSR_ATTN_EN: self.attn_en,
            K.CSR_TSHARE: self.tshare(t),
            K.CSR_TIME_LO: n & M16,
            K.CSR_TIME_HI: n >> 16 & M16,
            K.CSR_EVFLAGS: self.evf,
            K.CSR_MBSTAT: sum(int(f) << i for i, f in enumerate(self.mfull)),
            K.CSR_SCHED_CTRL: int(self.borrow_en) << 3 | (self.length - 1),
            K.CSR_SCHED_TAB0: tab[1] << 8 | tab[0],
            K.CSR_SCHED_TAB1: tab[3] << 8 | tab[2],
            K.CSR_SCHED_TAB2: tab[5] << 8 | tab[4],
            K.CSR_SCHED_TAB3: tab[7] << 8 | tab[6],
            K.CSR_SCHED_STAT: self.sched_stat(),
            K.CSR_PINOWN_LO: self.pinown & M16,
            K.CSR_PINOWN_HI: self.pinown >> 16 & 0xFFF,
            K.CSR_ODEN: self.oden,
            K.CSR_FILT: self.filt,
        }.get(a, self.ports[t].csr_read(a, self._pins()) if a >> 4 == 2 else 0)

    # ------------------------------------------------------------ ports
    def _pins(self):
        """Filtered input space of the current cycle (FILT, docs/ports.md)."""
        a = self.pins_in(self.now) if self.pins_in else 0
        b, c = self.pf1, self.pf2
        return (self.filt & ((a & b) | (a & c) | (b & c))) | (~self.filt & a & M16)

    def port_ex(self, t, insn, ex, pins):
        """EX-stage port work of thread t in this cycle: register reads now, the command
        for the end of the cycle returned."""
        op, sub, r = insn >> 12, insn >> 8 & 15, self.regs[t]
        p = self.ports[t]
        if op == K.OP_SYS:
            if sub == K.SYS_GETTS:
                r[insn & 7] = p.pts
            elif sub == K.SYS_SETPT:
                return dict(kind="setpt", val=r[insn & 7])
            elif sub == K.SYS_PUSH and ex.get("pok"):
                return dict(kind="push", val=r[insn & 7])
            elif sub == K.SYS_PULL and ex.get("pok"):
                r[insn & 7] = p.pull_head()
                return dict(kind="pull")
        elif op == K.OP_PINS:
            pk = insn >> 10 & 3
            if pk == K.PINS_INP:
                r[insn & 7] = p.inwin(pins)
                return None
            val = r[insn & 7] if pk == K.PINS_OUTP else insn & 0xFF
            return dict(kind="pins", pk=pk, timed=bool(insn >> 9 & 1), val=val)
        elif op == K.OP_PCTL:
            return dict(kind="pctl", act=insn >> 8 & 15, imm=insn & 0xFF, timed=ex.get("ptimed", False))
        elif op == K.OP_CSR and insn >> 11 & 1:
            a, v = insn & 0xFF, r[insn >> 8 & 7]
            if a >> 4 == 2:
                return dict(kind="csrw", addr=a, val=v)
            if a == K.CSR_PINOWN_LO:
                self._pinown_w = (self.pinown & ~M16) | v
            elif a == K.CSR_PINOWN_HI:
                self._pinown_w = (self.pinown & M16) | (v & 0xFFF) << 16
            elif a == K.CSR_ODEN:
                self._glob_w["oden"] = v & 0xFF
            elif a == K.CSR_FILT:
                self._glob_w["filt"] = v
            elif a == K.CSR_HOWN:
                self._glob_w["hown"] = v & 0xFF
            elif a == K.CSR_ATTN_EN:
                self._glob_w["attn_en"] = v & 0x1F
        return None

    # ------------------------------------------------------------ CRC units (docs/crc.md)
    @staticmethod
    def crc_access(insn):
        """Unit number if insn is a CRC unit access (CRC, CRCCLR, CSR 0x40-0x4F), else None."""
        op = insn >> 12
        if op == K.OP_CRC:
            return insn >> 11 & 1
        if op == K.OP_PCTL and (insn >> 8 & 15) == K.PCTL_CRCCLR:
            return insn & 1
        if op == K.OP_CSR and (insn & 0xF0) == 0x40:
            return insn >> 3 & 1
        return None

    def crc_owner(self, u, t):
        return (self.hown >> 2 * u & 3) == t

    def crc_ex(self, t, insn, u):
        """EX-stage work of an owner's CRC access: record it for the end of the cycle."""
        op, o = insn >> 12, self._crc_ops[u]
        if op == K.OP_CRC:
            v, n = self.regs[t][insn >> 8 & 7], (insn >> 4 & 15) + 1
            order = range(n - 1, -1, -1) if insn >> 3 & 1 else range(n)
            o["feed"] = [v >> i & 1 for i in order]
        elif op == K.OP_PCTL:
            o["clr"] = True
        elif insn >> 11 & 1:
            o["writes"].append((insn & 7, self.regs[t][insn >> 8 & 7]))

    def pin_outputs(self):
        outs = [p.outputs(self.lcu if i == self.lcu.port else None) for i, p in enumerate(self.ports)]
        po = oe = 0
        for j in range(14):
            val, en, base, cnt = outs[self.pinown >> 2 * j & 3]
            b = (j - base) % 16
            if b < cnt:
                v, e = val >> b & 1, en >> b & 1
                if j < 8 and self.oden >> j & 1:      # open drain: drive 0 or float
                    v, e = 0, e & (1 - v)
                po |= v << j
                oe |= e << j
        return po, oe

    def host_csr_write(self, t, a, v):
        """Host CSR write that the RTL acknowledged in this cycle (applied before it)."""
        if a >> 4 == 2:
            p = self.ports[t]
            p._sets = set()
            p.csr_write(a, v, p.busy)
        elif a == K.CSR_PINOWN_LO:
            self.pinown = (self.pinown & ~M16) | v
        elif a == K.CSR_PINOWN_HI:
            self.pinown = (self.pinown & M16) | (v & 0xFFF) << 16
        elif a == K.CSR_ODEN:
            self.oden = v & 0xFF
        elif a == K.CSR_FILT:
            self.filt = v
        elif a == K.CSR_HOWN:
            self.hown = v & 0xFF
        elif a == K.CSR_ATTN_EN:
            self.attn_en = v & 0x1F
        elif a == K.CSR_ROMSEL:
            if not any(self.running):
                self.romsel = bool(v & 1)
        elif a & 0xF8 == 0x60:
            # the RTL applies it at the end of the cycle it acknowledged: replay calls this
            # before that cycle runs (event time = ack cycle - 1)
            self._la_hw.append((a & 7, v))
        elif a & 0xE0 == 0x80:
            self._mt_hw.append((a & 31, v))         # like the LA: lands at the end of the ack cycle - 1
        elif a & 0xFC == 0x50:
            self.lcu._syncset = False
            self.lcu.csr_write(a & 3, v)
        elif a >> 4 == 4:
            c = self.crcs[a >> 3 & 1]
            c.end_cycle([(a & 7, v)], False, None, True, c.sq)   # no snoop while nothing runs
        elif a == K.CSR_TSTAT:
            if v & 1:
                self.illegal[t] = 0
            if v & 2:
                self.ownerr[t] = 0
