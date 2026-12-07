"""Cycle model of one CRC unit (R6), written from docs/crc.md.

Bit-serial on purpose: the RTL processes up to 4 bits per cycle with an unrolled update, the
model applies the one-bit rule of the contract that many times, so the lockstep compares the
two forms (the F8 property in miniature).

The core model calls, for every cycle n:
  * busy_next() and csr_read() with the state at the start of n (RD block, EX reads),
  * end_cycle(writes, clr, feed, snoop_event) once with this cycle's accepted operations.
"""
M16 = 0xFFFF


def crc_bits(val, poly, w, refl, bits):
    """Apply the one-bit rule of docs/crc.md for each bit in `bits` (first bit first)."""
    mask = (1 << w) - 1
    pm = poly & mask
    for b in bits:
        val &= mask
        if refl:
            fb = b ^ (val & 1)
            val = (val >> 1) ^ (pm if fb else 0)
        else:
            fb = b ^ (val >> (w - 1) & 1)
            val = ((val << 1) ^ (pm if fb else 0)) & mask
    return val & mask


class Crc:
    def __init__(self, size):
        self.size = size              # 16 (unit A) or 32 (unit B)
        self.cfg = 0
        self.poly = 0
        self.val = 0
        self.fd = []                  # feed bits still to process
        self.skp = 0
        self.sq = None                # snoop bit registered last cycle (None = no event)

    @property
    def w(self):
        return min((self.cfg & 31) + 1, self.size)

    @property
    def snoop(self):
        return bool(self.cfg >> 7 & 1)

    def busy_next(self):
        return len(self.fd) > 4

    def csr_read(self, off):
        hi = self.size > 16
        return {0: self.cfg, 1: self.poly & M16, 2: (self.poly >> 16) & M16 if hi else 0,
                3: self.val & M16, 4: (self.val >> 16) & M16 if hi else 0}.get(off & 7, 0)

    def _bits(self, bits):
        self.val = crc_bits(self.val, self.poly, self.w, bool(self.cfg >> 5 & 1), bits)

    def snoop_select(self, tx_ev, rx_ev):
        """Port events of this cycle -> the bit registered for the next cycle (or None)."""
        if not self.snoop:
            return None
        port = self.cfg >> 9 & 3
        return (tx_ev if self.cfg >> 8 & 1 else rx_ev)[port]

    def end_cycle(self, writes, clr, feed, host_write, nxt_sq):
        """writes: list of (offset, value); clr: CRCCLR; feed: (bits list) or None."""
        sq, self.sq = self.sq, nxt_sq
        wr_any = bool(writes) or clr
        if not wr_any and feed is not None and not self.snoop:
            self._bits(feed[:4])
            self.fd = feed[4:]
        elif not wr_any and self.fd:
            self._bits(self.fd[:4])
            self.fd = self.fd[4:]
        elif not wr_any and sq is not None and self.snoop:
            if self.skp:
                self.skp -= 1
            else:
                self._bits([sq])
        if clr:
            mask = (1 << self.w) - 1
            self.val = mask if self.cfg >> 6 & 1 else 0
            self.skp = self.cfg >> 11 & 31
            self.fd = []
        szm = (1 << self.size) - 1
        for off, v in writes:
            if off == 0:
                self.cfg = v
            elif off == 1:
                self.poly = (self.poly & ~M16 & szm) | v
            elif off == 2 and self.size > 16:
                self.poly = (self.poly & M16) | v << 16
            elif off == 3:
                self.val = (self.val & ~M16 & szm) | v
            elif off == 4 and self.size > 16:
                self.val = (self.val & M16) | v << 16
            if host_write:
                self.fd = []
