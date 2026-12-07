"""Cycle model of the line-coding unit (R6), written from docs/lcu.md.

The attached port model calls, in its end_cycle:
  * step(port, now, tick, samp, win) once per cycle with its pre-stall view; it returns the
    LCU's decision for this cycle (stall, Manchester RX tick and bit, decoded RX bit, EOP,
    STUFFERR) and commits the LCU's own state for the end of the cycle;
  * load(port, bit) when a TX transfer starts and its first data bit goes out.
pins(port) gives the coded window bits 0 and 1 of the current cycle.
"""
import pe_consts as K

M16 = 0xFFFF


class Lcu:
    def __init__(self):
        self.cfg = 0
        self.sbits = 0
        self.tpidl = 0
        # TX
        self.lvl = self.lastb = self.half = self.cur = 0
        self.run = self.dcnt = self.ext = 0
        # RX, MODE 1-3
        self.prv = self.rlast = 0
        self.rrun = self.rcnt = 0
        # RX, MODE 4
        self.skc = self.idl = 0
        self.seen = self.synced = self.hlast = False
        self.syncf = False
        self._syncset = False

    # ------------------------------------------------------------ config
    @property
    def mode(self):
        return self.cfg & 7

    @property
    def port(self):
        return self.cfg >> 4 & 3

    @property
    def diff(self):
        return bool(self.cfg >> 6 & 1)

    def on(self, p):
        return self.mode in (K.LM_NRZI, K.LM_USB, K.LM_CAN, K.LM_MANCH) and (p.pmode & 7) == K.PM_SHIFT and \
            (p.pmode >> 4 & 3) == 0

    def csr_read(self, off, p, win):
        """p: the attached port, win: its input window this cycle."""
        if off == 0:
            return self.cfg
        if off == 1:
            return self.sbits
        if off == 2:
            return self.tpidl
        se0 = int((win & 3) == 0)
        ext = int(self.on(p) and p.tx and self.ext != 0)
        return ext << 2 | int(self.syncf) << 1 | se0

    def csr_write(self, off, v):
        if off == 0:
            self.cfg = v & M16
        elif off == 1:
            self.sbits = v & 0xFF
        elif off == 2:
            self.tpidl = v & 15
        elif v & 2 and not self._syncset:
            self.syncf = False                  # a set in the same cycle wins

    # ------------------------------------------------------------ pins
    def pins(self, p):
        """(bit0, bit1) of the attached port's window this cycle."""
        idle = p.idle
        if p.tx:
            if self.mode == K.LM_MANCH:
                if self.ext:
                    return 1, 0
                b = (1 - self.cur) if self.half else self.cur
                return b, 1 - b
            if self.ext in (1, 2):
                return 0, 0
            if self.ext == 3:
                return idle, 1 - idle
            return self.lvl, 1 - self.lvl
        return idle, (idle if self.mode == K.LM_MANCH else 1 - idle)

    # ------------------------------------------------------------ helpers
    def _send(self, d, base_lvl, base_run, base_dcnt):
        m = self.mode
        self.dcnt = min(255, base_dcnt + 1)
        if m in (K.LM_NRZI, K.LM_USB):
            self.lvl = base_lvl ^ (1 - d)
            self.run = base_run + 1 if d else 0
        elif m == K.LM_CAN:
            self.run = 1 if (base_dcnt == 0 or d != self.lastb) else base_run + 1
            self.lvl = d
            self.lastb = d
        else:
            self.cur, self.half = d, 1

    def _stuff_on(self, cnt):
        runl = self.cfg >> 8 & 7
        return self.mode in (K.LM_USB, K.LM_CAN) and runl != 0 and (self.sbits == 0 or cnt <= self.sbits)

    def load(self, p, bit):
        """A TX transfer starts on the attached port this cycle, first data bit `bit`."""
        self.ext, self.half = 0, 0
        self._send(bit, p.idle, 0, 0)

    def off(self, p):
        """A cycle in which the LCU is not on (state that resets while idle)."""
        self._syncset = False
        self.ext, self.half = 0, 0
        self.prv, self.rrun, self.rcnt, self.rlast = p.idle, 0, 0, 0
        self.skc, self.idl, self.seen, self.synced, self.hlast = 0, 0, False, False, 0

    # ------------------------------------------------------------ one cycle
    def step(self, p, tick, pre, samp, win, w0prev):
        """pre: dict(txev, txb, txend) at a tick with TX active. Returns the decision."""
        m = self.mode
        runl = self.cfg >> 8 & 7
        eop_en = bool(self.cfg >> 3 & 1)
        res = dict(stall=False, rxsel=False, rxtick=False, rxbit=0, eop=False, serr=False)
        self._syncset = False
        tx0, rx0 = p.tx, p.rx
        man = m == K.LM_MANCH
        # ---- TX
        if not tx0:
            self.ext, self.half = 0, 0
        elif tick:
            if man and self.half:
                res["stall"] = True
                self.half = 0
            elif self._stuff_on(self.dcnt) and self.run == runl:
                res["stall"] = True
                if m == K.LM_USB:
                    self.lvl ^= 1
                    self.run = 0
                else:
                    self.lastb ^= 1
                    self.lvl = self.lastb
                    self.run = 1
            elif pre["txend"] and eop_en and ((m in (K.LM_NRZI, K.LM_USB) and self.ext < 3) or
                                              (man and self.ext < self.tpidl)):
                res["stall"] = True
                self.ext += 1
            elif pre["txev"]:
                self._send(pre["txb"], self.lvl, self.run, self.dcnt)
        # ---- RX, MODE 1-3
        s0, s1 = samp & 1, samp >> 1 & 1
        d = int(s0 == self.prv) if m in (K.LM_NRZI, K.LM_USB) else s0
        res["rxbit"] = (win & 1) if man else d
        rx_only = rx0 and not tx0
        if rx_only and tick and not man:
            if eop_en and self.diff and m in (K.LM_NRZI, K.LM_USB) and s0 == 0 and s1 == 0:
                res["eop"] = res["stall"] = True
            elif self._stuff_on(self.rcnt) and self.rrun == runl:
                res["stall"] = True
                res["serr"] = bool(d) if m == K.LM_USB else d == self.rlast
                if m == K.LM_USB:
                    self.rrun = 0
                else:
                    self.rrun, self.rlast = 1, d
            else:
                prev_cnt = self.rcnt
                self.rcnt = min(255, self.rcnt + 1)
                if m in (K.LM_NRZI, K.LM_USB):
                    self.rrun = self.rrun + 1 if d else 0
                else:
                    self.rrun = 1 if (prev_cnt == 0 or d != self.rlast) else self.rrun + 1
                    self.rlast = d
        if not rx0:
            self.prv, self.rrun, self.rcnt, self.rlast = p.idle, 0, 0, 0
        elif tick and not man:
            self.prv = s0
        # ---- RX, MODE 4
        if rx_only and man:
            w0 = win & 1
            res["rxsel"] = True
            res["rxbit"] = w0
            aedge = self.skc == 0 and w0 != w0prev
            skip = self.cfg >> 11 & 31
            res["eop"] = eop_en and self.seen and not aedge and self.idl >= 2 * skip
            if self.skc:
                self.skc -= 1
            if aedge:
                sync_en = bool(self.cfg >> 7 & 1)
                res["rxtick"] = not sync_en or self.synced
                self.skc, self.idl, self.seen = skip, 0, True
                if sync_en and not self.synced:
                    if w0 and self.hlast:
                        self.synced = self.syncf = self._syncset = True
                    self.hlast = w0
            elif self.idl != 63:
                self.idl += 1
        else:
            self.skc, self.idl, self.seen, self.synced, self.hlast = 0, 0, False, False, 0
        return res
