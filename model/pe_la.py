"""Logic analyzer model (R7), written from docs/la.md.

One call to end_cycle per cycle with that cycle's inputs; it returns nothing and changes the
state at the end of the cycle. drain() is called at the start of the cycle, before any
thread's DMEM access of the next cycle is modelled, and returns the (word address, value)
written to DMEM in this cycle, or None.
"""
IDLE, ARMED, TRIG, DONE = 0, 1, 2, 3


class La:
    def __init__(self):
        self.st = IDLE
        self.mode = self.sz = self.pre = self.mask = self.base = self.post_cfg = 0
        self.pcnt = self.cnt = self.last = 0
        self.first = self.ovf = self.wrap = False
        self.post = self.pptr = self.wptr = self.tidx = self.ttime = 0
        self.fifo = []
        self._drained = False
        self.stats = dict(words=0, markers=0, trig=0, ovf=0, wraps=0)   # coverage counters only

    # ---------------------------------------------------------------- helpers
    def msk(self):
        return (1 << min(self.sz, 9)) - 1

    def active(self):
        return self.st in (ARMED, TRIG)

    def drain(self, mem_free):
        """DMEM write of this cycle (owner > LA > host)."""
        self._drained = bool(self.fifo) and mem_free
        if not self._drained:
            return None
        self.stats["words"] += 1
        addr = (self.base & ~self.msk() & 0x1FF) | self.wptr
        return addr, self.fifo[0]

    # ---------------------------------------------------------------- CSRs
    def csr_read(self, off):
        return [
            self.pre << 8 | self.sz << 1 | self.mode,
            self.mask,
            self.base,
            self.post_cfg,
            int(bool(self.fifo)) << 4 | int(self.wrap) << 3 | int(self.ovf) << 2 | self.st,
            self.wptr,
            self.tidx,
            self.ttime,
        ][off & 7]

    # ---------------------------------------------------------------- one cycle
    def end_cycle(self, now, pins, writes=(), trig=None, arm=False, stop=False):
        """writes: [(offset, value)] CSR writes of this cycle; trig: (tag, thread) of a TRIG
        in EX; arm/stop: PCTL LA_ARM / LA_STOP in EX."""
        ctrl = [v for o, v in writes if o == 4]
        c = ctrl[-1] if ctrl else 0
        arm = arm or bool(c & 1)
        stop = stop or bool(c & 2)
        force = bool(c & 4)
        st0, fifo_n = self.st, len(self.fifo)
        act = self.active()
        tick = act and self.pcnt == 0
        cnt_n = self.cnt + 1 if tick and self.cnt != 0x7FFF else self.cnt
        mark = act and trig is not None
        changed = (pins ^ self.last) & self.mask
        ev = act and (self.first or (tick and (self.mode or changed or cnt_n == 0x7FFF)))
        want = mark or ev
        push = want and fifo_n < 2
        if mark:
            word = trig[0] << 24 | trig[1] << 16 | 1 << 15 | cnt_n
        else:
            word = pins << 16 | (0 if self.first else cnt_n)
        msk = self.msk()
        p0 = self.pptr
        pnext = (self.pptr + 1) & msk
        triggered = st0 == ARMED and (trig is not None or force)

        if arm:
            self.st = ARMED
            self.fifo = []
            self.pptr = self.wptr = self.tidx = 0
            self.ovf = self.wrap = False
            self.first = True
            self.cnt = self.pcnt = 0
        else:
            if self._drained:
                self.fifo.pop(0)
                self.wptr = (self.wptr + 1) & msk
            if push:
                self.fifo.append(word)
                if self.pptr == msk:
                    self.wrap = True
                self.pptr = pnext
                self.cnt = 0
                if not mark:
                    self.last = pins
                    self.first = False
            else:
                self.cnt = cnt_n
            if want and fifo_n == 2:
                self.ovf = True
                self.stats["ovf"] += 1
            self.stats["markers"] += push and mark
            self.stats["wraps"] += push and p0 == msk
            if act:
                self.pcnt = self.pre if tick else self.pcnt - 1
            if stop:
                if st0 != IDLE:
                    self.st = DONE
            elif triggered:
                self.st = DONE if self.post_cfg == 0 else TRIG
                self.stats["trig"] += 1
                self.post = self.post_cfg
                self.tidx = pnext if (push and not mark) else p0
                self.ttime = now & 0xFFFF
            elif st0 == TRIG and push:
                self.post -= 1
                if self.post == 0:
                    self.st = DONE
        self._drained = False
        # configuration writes land at the end of the cycle, after this cycle used the old values
        for o, v in writes:
            if o == 0:
                self.mode, self.sz, self.pre = v & 1, v >> 1 & 15, v >> 8 & 0xFF
            elif o == 1:
                self.mask = v
            elif o == 2:
                self.base = v & 0x1FF
            elif o == 3:
                self.post_cfg = v & 0x3FF
