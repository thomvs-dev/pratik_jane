"""Cycle model of one timed port (R3 + R4), written from docs/ports.md.

The core model calls, for every cycle n:
  * the read helpers (pull_head, inwin, csr_read, status) with the state at the start of n,
  * outputs() for the window-relative pin values of cycle n,
  * end_cycle(n, pins_in, cmd, wcmd, run) once, with the EX command of this port's thread (or
    None), the WAIT command from RD (or None) and whether the thread runs; it applies every
    change that happens at the end of cycle n. pins_in is the filtered input space.
"""
from collections import deque

import pe_consts as K

M16 = 0xFFFF


def clamp_n(v):
    v &= 31
    return 16 if v == 0 or v > 16 else v


class Port:
    CFG = {0x0, 0x1, 0x2, 0x3, 0x4, 0x5, 0x6, 0x7}
    DEPTH = 2                                   # TX and RX FIFO words

    def __init__(self):
        self.pmode = 0
        self.pdiv = 1
        self.pfrac = 0
        self.poutwin = 0
        self.pinwin = 0
        self.frame = 0          # PCOUNT[9:5]
        self.pstart = 0
        self.pt = 0
        self.gout = 0
        self.goe = 0
        self.pts = 0
        self.late = self.under = self.over = self.cfgerr = self.tout = False
        self.pclk = 0
        self.pmatch = self.pmask = 0
        self.hph = 0            # SYNC: between a leading and a trailing tick
        self.clkprev = self.e0prev = 0
        # WAIT edge watcher
        self.warmed = self.wseen = False
        self.wpin, self.wfall, self.wts, self.wprev = 0, 0, False, 0
        self.txf = deque()
        self.rxf = deque()
        self.hist = [0, 0]      # input window [7:0] one and two cycles ago
        # transfer
        self.tx = False
        self.rx = False
        self.rxw = None
        self.wait_edge = False
        self.acc = 0
        self.tsr = 0
        self.rsr = 0
        self.n = 16
        self.done_bits = 0
        self.words = 0
        # pending slot: dict(kind, val, act, T, late) or None
        self.pend = None
        self._sets = set()
        self.eop = self.serr = False
        self._lcu = None        # the LCU while it is on for this port (docs/lcu.md)
        self.sn_tx = None       # CRC snoop bit events of the last end_cycle (docs/crc.md)
        self.sn_rx = None

    # ------------------------------------------------------------ derived config
    @property
    def k(self):
        return [1, 2, 4, 8][self.pmode >> 4 & 3]

    @property
    def lsb(self):
        return bool(self.pmode >> 3 & 1)

    @property
    def idle(self):
        return self.pmode >> 14 & 1

    @property
    def period(self):
        return max(16, self.pdiv * 16 + self.pfrac)

    @property
    def busy(self):
        return self.tx or self.rx or self.wait_edge

    def pat_ok(self, pins_in):
        return ((self.inwin(pins_in) ^ self.pmatch) & self.pmask) == 0

    def status(self):
        return dict(tx_full=len(self.txf) == self.DEPTH, rx_empty=not self.rxf, busy=self.busy,
                    pend=self.pend is not None,
                    pend_start=self.pend is not None and self.pend["kind"] == "start",
                    start_at_t=(self.pstart & 3) in (1, 2))

    # ------------------------------------------------------------ reads
    def pull_head(self):
        return self.rxf[0] if self.rxf else 0

    def inwin(self, pins_in):
        base, cnt = self.pinwin & 15, min(16, self.pinwin >> 4 & 31)
        v = 0
        for i in range(cnt):
            v |= (pins_in >> ((base + i) % 16) & 1) << i
        return v

    def pstat(self):
        return (len(self.txf) | len(self.rxf) << 3 | int(self.busy) << 6 | int(self.pend is not None) << 7 |
                int(self.late) << 8 | int(self.under) << 9 | int(self.over) << 10 | int(self.eop) << 11 |
                int(self.serr) << 12 | int(self.tout) << 13 | int(self.cfgerr) << 14)

    def csr_read(self, a, pins_in):
        return {0x0: self.pmode, 0x1: self.pdiv, 0x2: self.pfrac, 0x3: self.poutwin, 0x4: self.pinwin,
                0x5: self.pclk, 0x8: self.pmatch, 0x9: self.pmask, 0x6: self.frame << 5, 0x7: self.pstart, 0xA: self.pts, 0xB: self.pstat(), 0xC: self.gout,
                0xD: self.goe, 0xE: self.inwin(pins_in), 0xF: self.pt}.get(a & 15, 0)

    def outputs(self, lcu=None):
        """(value, oe, base, count) of the output window in this cycle; lcu = the LCU if it is
        attached to this port."""
        val = self.gout
        mode = self.pmode & 7
        if mode in (K.PM_SHIFT, K.PM_SYNC_MASTER, K.PM_SYNC_SLAVE):
            km = (1 << self.k) - 1
            if self.tx:
                grp = self.tsr & km if self.lsb else self.tsr >> (16 - self.k)
            else:
                grp = km if self.idle else 0
            val = (val & ~km & M16) | grp
        if mode == K.PM_SYNC_MASTER:
            ck = (self.pmode >> 7 & 1) ^ self.hph
            val = (val & ~(1 << self.pclk) & M16) | ck << self.pclk
        if lcu is not None and lcu.on(self):
            b0, b1 = lcu.pins(self)
            val = (val & ~1 & M16) | b0
            if lcu.diff:
                val = (val & ~2 & M16) | b1 << 1
        return val, self.goe, self.poutwin & 15, min(16, self.poutwin >> 4 & 31)

    # ------------------------------------------------------------ helpers
    def load_tx(self, word, n):
        return word if self.lsb else (word << (16 - n)) & M16

    def pin0(self):
        """Window bit 0 of the TX shift register (the bit on the wire)."""
        return self.tsr & 1 if self.lsb else self.tsr >> 15 & 1

    def end_transfer(self):
        self.tx = self.rx = self.wait_edge = False
        self.acc = 0

    def begin(self, act, n, now):
        """START firing at the end of cycle `now`."""
        self.n, self.done_bits, self.words, self.acc, self.rsr = n, 0, 0, 0, 0
        self.hph = 0
        mode = self.pmode & 7
        if act == 1 or mode == K.PM_EDGE_TS:
            self.pts = (now + 1) & M16
            if self.pmode >> 10 & 1 and mode == K.PM_SHIFT:
                self.wait_edge = True
            else:
                self.rx = True
            return
        if not self.txf:
            self._set('under')
            return
        self.tsr = self.load_tx(self.txf.popleft(), n)
        self.sn_tx = self.pin0()
        if self._lcu is not None:
            self._lcu.load(self, self.sn_tx)
        self.tx = True
        self.rx = act == 2
        self.pts = (now + 1) & M16

    # ------------------------------------------------------------ one cycle
    def end_cycle(self, now, pins_in, cmd, wcmd=None, run=True, lcu=None, mt_ev=False):
        self._sets = set()
        self.rxw = None                            # RX word ending this cycle (match unit)
        self._lcu = lcu if lcu is not None and lcu.on(self) else None
        self.sn_tx = self.sn_rx = None
        win = self.inwin(pins_in)
        cur8 = win & 0xFF
        h1, h2 = self.hist
        samp = ((cur8 & h1) | (cur8 & h2) | (h1 & h2)) if self.pmode >> 9 & 1 else cur8
        self.hist = [cur8, h1]
        P = self.period
        k = self.k
        mode = self.pmode & 7
        syncx = mode in (K.PM_SYNC_MASTER, K.PM_SYNC_SLAVE)
        cpha = self.pmode >> 8 & 1
        clk_in, e0 = win >> self.pclk & 1, win & 1
        kind = cmd["kind"] if cmd else None
        stop = kind == "pctl" and cmd["act"] == K.PCTL_STOP
        tx_len0, rx_len0 = len(self.txf), len(self.rxf)     # state at the start of the cycle
        busy0 = self.busy
        more_tx = more_rx = False
        # watcher state at the start of the cycle
        wcur = pins_in >> self.wpin & 1
        wedge = self.warmed and not self.wseen and (
            (self.wprev and not wcur) if self.wfall else (not self.wprev and wcur))

        # ---- divider / clock edges, shifting, word ends
        active = self.tx or self.rx
        tick = False
        if active and mode in (K.PM_SHIFT, K.PM_SYNC_MASTER):
            nxt = self.acc + 16
            tick = nxt >= P
            self.acc = nxt - P if tick else nxt
        elif active and mode == K.PM_SYNC_SLAVE:
            tick = clk_in != self.clkprev
        tx0, rx0 = self.tx, self.rx
        dec = None
        if self._lcu is not None:                  # docs/lcu.md: pre-stall view, then the stall
            pre = dict(txev=False, txb=0, txend=False)
            if tick and self.tx:
                we = self.done_bits + 1 >= self.n
                nx = bool(self.pmode >> 12 & 1) and (self.frame == 0 or self.words + 1 < self.frame) and tx_len0 > 0
                pre["txev"] = not we or nx
                pre["txend"] = we and not nx
                if we:
                    w = self.load_tx(self.txf[0], self.n) if self.txf else 0
                    pre["txb"] = w & 1 if self.lsb else w >> 15 & 1
                else:
                    t = (self.tsr >> 1 if self.lsb else self.tsr << 1) & M16
                    pre["txb"] = t & 1 if self.lsb else t >> 15 & 1
            dec = self._lcu.step(self, tick, pre, samp, win, self.e0prev)
            tick = dec["rxtick"] if dec["rxsel"] else (tick and not dec["stall"])
            samp = (samp & ~1) | dec["rxbit"]
        elif lcu is not None:                      # attached but not on
            lcu.off(self)
        if tick:
            if syncx:
                hph = self.hph
                grp, samp_ev = hph, (hph if cpha else not hph)
                tx_sh = (not hph and self.done_bits != 0) if cpha else hph
                self.hph ^= 1
            else:
                grp = samp_ev = tx_sh = True
            word_end = grp and self.done_bits + k >= self.n
            if samp_ev and self.rx:
                self.sn_rx = samp & 1
                g = samp & ((1 << k) - 1)
                if self.lsb:
                    self.rsr = (g << (16 - k) | self.rsr >> k) & M16
                else:
                    self.rsr = (self.rsr << k | g) & M16
            if tx_sh and self.tx:
                self.tsr = (self.tsr >> k if self.lsb else self.tsr << k) & M16
                if not word_end:
                    self.sn_tx = self.pin0()
            if grp:
                self.done_bits += k
                if self.done_bits >= self.n:
                    self.done_bits = 0
                    self.words += 1
                    frame_left = self.frame == 0 or self.words < self.frame
                    if self.rx:
                        word = (self.rsr >> (16 - self.n)) if self.lsb else self.rsr & ((1 << self.n) - 1)
                        self.rxw = word
                        if rx_len0 == self.DEPTH:
                            self._set('over')
                        else:
                            self.rxf.append(word)
                        self.rsr = 0
                    if self.tx:
                        more_tx = bool(self.pmode >> 12 & 1) and frame_left
                        if more_tx and tx_len0:
                            self.tsr = self.load_tx(self.txf.popleft(), self.n)
                            self.sn_tx = self.pin0()
                            self.pts = (now + 1) & M16
                        else:
                            if more_tx and self.frame:
                                self._set('under')
                            self.end_transfer()
                    else:
                        more_rx = bool(self.pmode >> 13 & 1) and frame_left
                        if more_rx:
                            if self.pmode >> 10 & 1 and mode == K.PM_SHIFT and not self.pmode >> 11 & 1:
                                self.rx, self.wait_edge, self.acc = False, True, 0
                            else:
                                self.pts = (now + 1) & M16
                        else:
                            self.end_transfer()
        elif self.wait_edge and (win & 1) != self.idle:
            self.wait_edge, self.rx = False, True
            self.acc = P >> 1
            self.done_bits, self.rsr = 0, 0
            self.pts = now & M16
        if mode == K.PM_EDGE_TS and self.rx and e0 != self.e0prev:
            self.pts = now & M16
            self.words += 1
            if rx_len0 == self.DEPTH:
                self._set('over')
            else:
                self.rxf.append(now & M16)
            if self.frame and self.words >= self.frame:
                self.rx = False
        # resync on every edge (PMODE[11], RX only), then the LCU's end of packet
        if self.pmode >> 11 & 1 and mode == K.PM_SHIFT and rx0 and not tx0 and e0 != self.e0prev:
            self.acc = P >> 1
        if dec is not None and dec["eop"]:
            self.rx, self.acc = False, 0
            self.pts = now & M16
            self._set('eop')
        if dec is not None and dec["serr"]:
            self._set('serr')
        self.clkprev, self.e0prev = clk_in, e0

        # ---- pending slot firing (STOP empties it first)
        fire = None
        if self.pend is not None and not stop and (
                mt_ev if self.pend.get("ev") else (self.pend["late"] or (now & M16) == self.pend["T"])):
            fire, self.pend = self.pend, None
        if fire is not None:
            if fire["kind"] == "setp":
                self.gout = (self.gout & 0xFF00) | (fire["val"] & 0xFF)
            elif fire["kind"] == "outp":
                self.gout = fire["val"]
            elif fire["kind"] == "setoe":
                self.goe = (self.goe & 0xFF00) | (fire["val"] & 0xFF)
            else:
                self.begin(fire["act"], fire["val"], now)

        # ---- this cycle's EX command
        if kind == "push":
            self.txf.append(cmd["val"])
        elif kind == "pull":
            self.rxf.popleft()
        elif kind == "pins":
            pk = {K.PINS_SETP: "setp", K.PINS_OUTP: "outp", K.PINS_SETOE: "setoe"}[cmd["pk"]]
            if cmd["timed"]:
                self.accept_timed(now, dict(kind=pk, val=cmd["val"]))
            elif pk == "setp":
                self.gout = (self.gout & 0xFF00) | (cmd["val"] & 0xFF)
            elif pk == "outp":
                self.gout = cmd["val"]
            else:
                self.goe = (self.goe & 0xFF00) | (cmd["val"] & 0xFF)
        elif kind == "setpt":
            self.pt = cmd["val"]
        elif kind == "pctl":
            act, imm = cmd["act"], cmd["imm"]
            if act in (K.PCTL_START_TX, K.PCTL_START_RX, K.PCTL_START_TXRX):
                if imm >> 5 & 1 and cmd.get("timed", True) and (self.pstart & 3) in (1, 2):
                    self.accept_timed(now, dict(kind="start", act=act, val=clamp_n(imm),
                                                ev=(self.pstart & 3) == 2))
                else:
                    self.begin(act, clamp_n(imm), now)
            elif act == K.PCTL_STOP:
                self.sn_tx = self.sn_rx = None          # no snoop event in a STOP cycle
                self.end_transfer()
                self.hph = 0
                self.pend = None
            elif act == K.PCTL_FLUSH:
                self.txf.clear()
                self.rxf.clear()
            elif act == K.PCTL_SETMODE:
                if busy0:
                    self._set('cfgerr')
                else:
                    self.pmode = (self.pmode & 0xFF00) | imm
            elif act == K.PCTL_CLRFLAGS:
                self.clear_flags(imm)
        elif kind == "csrw":
            self.csr_write(cmd["addr"], cmd["val"], busy0)

        # ---- WAIT watcher (after the transfer and flags, as in the RTL)
        self.wprev = wcur
        if wedge:
            self.wseen = True
            if self.wts:
                self.pts = now & M16
        if wcmd and wcmd.get("arm"):
            self.warmed, self.wseen = True, False
            self.wpin, self.wfall, self.wts = wcmd["pin"], wcmd["fall"], wcmd["ts"]
            self.wprev = pins_in >> self.wpin & 1
        if wcmd and wcmd.get("clr"):
            self.warmed = self.wseen = False
        if wcmd and wcmd.get("tsnow"):
            self.pts = now & M16
        if wcmd and wcmd.get("to"):
            self._set('tout')
        return fire

    def _set(self, name):
        setattr(self, name, True)
        self._sets.add(name)

    def accept_timed(self, now, p):
        d = (self.pt - now) & M16
        late = (d == 0 or d >= 0x8000) and not p.get("ev")    # a match-event START is never late
        p.update(T=self.pt, late=late)
        self.pend = p
        if late:
            self._set('late')

    def clear_flags(self, m):
        # set wins over clear: a flag set earlier in this cycle stays set
        for bit, name in ((1, "late"), (2, "under"), (4, "over"), (8, "eop"), (0x10, "serr"), (0x20, "tout"),
                          (0x40, "cfgerr")):
            if m & bit and name not in self._sets:
                setattr(self, name, False)

    def csr_write(self, a, v, busy0):
        a &= 15
        if a in self.CFG and busy0:
            self._set('cfgerr')
            return
        if a == 0x0:
            self.pmode = v
        elif a == 0x1:
            self.pdiv = v
        elif a == 0x2:
            self.pfrac = v & 15
        elif a == 0x3:
            self.poutwin = v & 0x1FC              # base on a 4-pin boundary
        elif a == 0x4:
            self.pinwin = v & 0x1FF
        elif a == 0x5:
            self.pclk = v & 15
        elif a == 0x8:
            self.pmatch = v
        elif a == 0x9:
            self.pmask = v
        elif a == 0x6:
            self.frame = v >> 5 & 31
        elif a == 0x7:
            self.pstart = v
        elif a == 0xB:
            self.clear_flags(v >> 8 & 0x7F)
        elif a == 0xC:
            self.gout = v
        elif a == 0xD:
            self.goe = v
        elif a == 0xF:
            self.pt = v
