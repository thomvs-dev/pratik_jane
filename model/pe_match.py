"""Hybrid match unit model (P2), written from docs/match.md.

Per cycle, in this order:
  actions()          start of the cycle: what fires now (from last cycle's registered hits
                     and the lookup result), as dict(flag, la, tag, pst)
  lookup_read(free, dmem)  the lookup's DMEM read of this cycle (owner > LA > lookup > host)
  match(key)         MATCH rs in EX: (hit, index) from the entries with source INSN
  csr_read(off)      CSR read (state at the start of the cycle)
  end_cycle(rxw, pins, writes)  end of the cycle: register hits, sequence, lookup, CSR writes
"""
M16 = 0xFFFF
S_PINS, S_INSN = 5, 6
A_FLAG, A_LA, A_PST = 1, 2, 4


class Match:
    def __init__(self):
        self.val = [0] * 4
        self.msk = [0] * 4
        self.cfg = [0] * 4
        self.h1 = [False] * 4          # hits registered at the end of the key cycle
        self.mprev = [False] * 4       # pins source: match state of the last cycle
        self.hit = 0                   # MT_HIT sticky bits
        self.seq_en, self.seq_n, self.stage = 0, 0, 0
        self.seqto = self.tmr = 0
        self.lkbase = self.lkcfg = self.lkact = 0
        self.lk_st = 0                 # 0 idle, 1 waiting for a DMEM cycle, 2 result
        self.lk_key = self.lk_res = 0
        self.lk_valid = False
        self.lk_half = 0               # halfword read in state 1 (the RTL's mem_dout half)
        self._read = False
        self._act = None
        self.stats = dict(cam=0, pins=0, insn=0, seq_adv=0, seq_done=0, seq_to=0,
                          lk_read=0, lk_fire=0, lk_miss=0, lk_wait=0)   # coverage counters only

    # ---------------------------------------------------------------- helpers
    def _lk(self):
        c = self.lkcfg
        return dict(port=c & 3, en=c >> 3 & 1, two=c >> 4 & 1, shift=c >> 5 & 15, wm1=c >> 9 & 15)

    def _ha(self):
        two = self.lkcfg >> 4 & 1
        k = self.lk_key
        return (self.lkbase + ((k >> 3) if two else (k >> 4))) & 0x3FF

    def _lk_r(self):
        two = self.lkcfg >> 4 & 1
        if two:
            return self.lk_half >> ((self.lk_key & 7) * 2) & 3
        return self.lk_half >> (self.lk_key & 15) & 1

    # ---------------------------------------------------------------- start of the cycle
    def actions(self):
        a = dict(flag=0, la=False, tag=0, pst=0, adv=False, done=False)
        lk_fire = self.lk_st == 2 and self._lk_r() != 0
        if lk_fire:
            r = self._lk_r()
            slot = self.lkact >> (5 * (r - 1)) & 31
            code, arg = slot & 3, slot >> 2
            if code == 1:
                a["flag"] |= 1 << arg
            elif code == 2:
                a["la"], a["tag"] = True, 0x90 | r
            elif code == 3:
                a["pst"] |= 1 << (arg & 3)
        a["lk_fire"] = lk_fire
        for k in range(3, -1, -1):          # lowest index last, so it wins the LA tag
            if not self.h1[k]:
                continue
            act, arg = self.cfg[k] >> 3 & 7, self.cfg[k] >> 6 & 7
            if self.seq_en and k <= self.seq_n:
                if self.stage == k:
                    if k == self.seq_n:
                        a["done"] = True
                    else:
                        a["adv"], act = True, 0
                else:
                    act = 0
            if act == A_FLAG:
                a["flag"] |= 1 << arg
            elif act == A_LA:
                a["la"], a["tag"] = True, 0x80 | k
            elif act == A_PST:
                a["pst"] |= 1 << (arg & 3)
        self._act = a
        return a

    def lookup_read(self, free, dmem):
        """The lookup's read in a DMEM cycle no thread and no LA write uses."""
        self._read = self.lk_st == 1 and free
        if self.lk_st == 1 and not free:
            self.stats["lk_wait"] += 1
        if self._read:
            self.stats["lk_read"] += 1
            self.lk_half = dmem[self._ha()]
        return self._read

    def match(self, key):
        hit, idx = False, 0
        for k in range(3, -1, -1):
            if self.cfg[k] & 7 == S_INSN and ((key ^ self.val[k]) & self.msk[k]) == 0:
                hit, idx = True, k
        self.stats["insn"] += hit
        return hit, idx

    def csr_read(self, off):
        if off < 4:
            return self.val[off]
        if off < 8:
            return self.msk[off - 4]
        if off < 12:
            return self.cfg[off - 8]
        return {
            12: self.hit,
            13: self.stage << 3 | self.seq_n << 1 | self.seq_en,
            14: self.seqto,
            16: self.lkbase,
            17: self.lkcfg,
            18: self.lkact,
            19: int(self.lk_valid) << 14 | int(self.lk_st != 0) << 13 | self.lk_res << 11 | (self.lk_key & 0x7FF),
        }.get(off, 0)

    # ---------------------------------------------------------------- end of the cycle
    def end_cycle(self, rxw, pins, writes=()):
        """rxw: per port the RX word that ended this cycle, or None; pins: raw input pins;
        writes: [(offset, value)] CSR writes of this cycle (thread owner or host)."""
        a = self._act or self.actions()
        h1_n, m_now = [False] * 4, [False] * 4
        for k in range(4):
            src = self.cfg[k] & 7
            key, kv = 0, False
            if 1 <= src <= 4 and rxw[src - 1] is not None:
                key, kv = rxw[src - 1], True
            elif src == S_PINS:
                key, kv = pins, True
            m_now[k] = kv and ((key ^ self.val[k]) & self.msk[k]) == 0
            h1_n[k] = (m_now[k] and not self.mprev[k]) if src == S_PINS else m_now[k]
            if h1_n[k]:
                self.stats["pins" if src == S_PINS else "cam"] += 1
        old_h1 = self.h1
        self.h1, self.mprev = h1_n, m_now

        # sequence trigger
        if a["adv"]:
            self.stage = (self.stage + 1) & 3
            self.tmr = self.seqto
            self.stats["seq_adv"] += 1
        elif a["done"]:
            self.stage = 0
            self.stats["seq_done"] += 1
        elif self.stage != 0 and self.seqto != 0:
            if self.tmr <= 1:
                self.stage = 0
                self.stats["seq_to"] += 1
            else:
                self.tmr -= 1

        # lookup
        lk = self._lk()
        key_v = lk["en"] and rxw[lk["port"]] is not None
        st0 = self.lk_st
        if st0 == 1:
            if self._read:
                self.lk_st = 2
        elif st0 == 2:
            self.lk_st, self.lk_res, self.lk_valid = 0, self._lk_r(), True
        elif key_v:
            wmask = 0xFFFF if lk["wm1"] == 15 else (1 << (lk["wm1"] + 1)) - 1
            self.lk_st, self.lk_key = 1, (rxw[lk["port"]] >> lk["shift"]) & wmask & 0x1FFF

        # sticky hits: set wins over a write-1-to-clear in the same cycle
        hit = self.hit
        for o, v in writes:
            if o == 12:
                hit &= ~v & 0x3F
        for k in range(4):
            if old_h1[k]:
                hit |= 1 << k
        if a["lk_fire"]:
            hit |= 0x10
            self.stats["lk_fire"] += 1
        if key_v and st0 != 0:
            hit |= 0x20
            self.stats["lk_miss"] += 1
        self.hit = hit

        for o, v in writes:
            if o < 4:
                self.val[o] = v & M16
            elif o < 8:
                self.msk[o - 4] = v & M16
            elif o < 12:
                self.cfg[o - 8] = v & 0x1FF
            elif o == 13:
                self.seq_en, self.seq_n, self.stage = v & 1, v >> 1 & 3, 0
            elif o == 14:
                self.seqto = v & M16
            elif o == 16:
                self.lkbase = v & 0x3FF
            elif o == 17:
                self.lkcfg = v & 0x1FFF
            elif o == 18:
                self.lkact = v & 0x7FFF
        self._read = False
        self._act = None
