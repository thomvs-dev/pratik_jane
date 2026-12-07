"""R4 directed tests (T-PORT-10..20, T-PIN) at core level, each also in lockstep with the model.

Oracles are written from docs/ports.md "R4 additions":
  * SYNC_MASTER: tick m of a transfer firing in cycle f is in cycle s + ceil(m*P/16) - 1
    (s = f+1); the clock pin after tick m is CPOL ^ (m odd); data groups change after the
    shift ticks (CPHA 0: even ticks, CPHA 1: odd ticks from 3).
  * loopback: I0-I7 in cycle n = O0-O7 in cycle n-2 (the top level's synchroniser).
"""
import math

import cocotb

from test_core import K
from test_ports import WAIT_IDLE, ex_cycles, is_pctl, lit, pin_wave, port_run


def sync_master_oracle(s, P, n, cpol, cpha, w, msb, idle=0):
    """{cycle: (data bit on window bit 0, clock)} for an 8-or-fewer-bit k=1 transfer."""
    ticks = [s + math.ceil(m * P / 16) - 1 for m in range(1, 2 * n + 1)]
    shifts = [ticks[m - 1] for m in range(1, 2 * n + 1)
              if (cpha == 0 and m % 2 == 0 and m < 2 * n) or (cpha == 1 and m % 2 == 1 and m >= 3)]
    exp = {}
    for c in range(s, ticks[-1] + 3):
        nt = sum(1 for t in ticks if t < c)
        g = sum(1 for t in shifts if t < c)
        clk = cpol ^ (nt % 2)
        if c > ticks[-1]:
            exp[c] = (idle, cpol)
        else:
            bit = (n - 1 - g) if msb else g
            exp[c] = (w >> bit & 1, clk)
    return exp


@cocotb.test()
async def test_spi_master_modes_loopback(dut):
    """T-PORT-10: SYNC_MASTER in SPI modes 0-3, MSB and LSB first, MOSI looped back to MISO;
    an odd fractional period checks the clock against the divider oracle."""
    cases = [(0, 0, 1, 64, 0xA5), (0, 1, 1, 64, 0x3C), (1, 0, 1, 64, 0x96), (1, 1, 0, 64, 0x5A),
             (0, 0, 1, 37, 0xC3), (1, 1, 1, 21, 0x81)]
    src = lit("r1", 2 << 4 | 0) + "csrw r1, POUTWIN\n" + lit("r1", 1 << 4 | 0) + "csrw r1, PINWIN\n"
    src += "ldi r1, 1\ncsrw r1, PCLKPIN\nsetoe 3\n"
    for i, (cpol, cpha, msb, P, w) in enumerate(cases):
        pm = K.PM_SYNC_MASTER | (0 if msb else 1 << 3) | cpol << 7 | cpha << 8
        src += lit("r1", pm) + "csrw r1, PMODE\n" + lit("r1", P >> 4) + "csrw r1, PDIV\n"
        src += f"ldi r1, {P & 15}\ncsrw r1, PFRAC\n"
        src += lit("r2", w) + "push r2\nstart_txrx 8\n" + WAIT_IDLE.format(i=i)
        src += f"pull r4\nst r4, [r0+{i}]\n"
    src += "halt\n"
    b, model, st = await port_run(dut, [src], 3000, bases=[0], loop=True)
    wave = pin_wave(b)
    starts = ex_cycles(b, is_pctl(K.PCTL_START_TXRX))
    assert len(starts) == len(cases)
    for i, ((cpol, cpha, msb, P, w), f) in enumerate(zip(cases, starts)):
        for c, (d, clk) in sync_master_oracle(f + 1, P, 8, cpol, cpha, w, msb).items():
            got = wave[c]
            assert (got & 1, got >> 1 & 1) == (d, clk), \
                f"mode {cpol}{cpha} P={P}: cycle {c - f - 1} data/clk {got & 3:02b} want {d}{clk}"
        if P >= 64:
            assert st["dmem"][i] == w, f"mode {cpol}{cpha}: loopback read {st['dmem'][i]:#x} want {w:#x}"


@cocotb.test()
async def test_spi_master_quad(dut):
    """T-PORT-11: 4 data pins per shift (quad), clock on window bit 4, 16-bit word."""
    w = 0xBEEF
    src = lit("r1", 5 << 4) + "csrw r1, POUTWIN\n" + lit("r1", 4 << 4) + "csrw r1, PINWIN\n"
    src += "ldi r1, 4\ncsrw r1, PCLKPIN\nsetoe 31\n"
    src += lit("r1", K.PM_SYNC_MASTER | 2 << 4) + "csrw r1, PMODE\n" + "ldi r1, 4\ncsrw r1, PDIV\n"
    src += lit("r2", w) + "push r2\nstart_txrx 16\n" + WAIT_IDLE.format(i=0) + "pull r4\nst r4, [r0+0]\nhalt\n"
    b, model, st = await port_run(dut, [src], 600, bases=[0], loop=True)
    f = ex_cycles(b, is_pctl(K.PCTL_START_TXRX))[0]
    wave = pin_wave(b)
    s = f + 1
    for g in range(4):                       # group g visible until the trailing tick 2g+2 (+1)
        lo, hi = s + 8 * g, s + 8 * g + 8
        for c in range(lo, hi):
            assert wave[c] & 15 == (w >> (12 - 4 * g)) & 15, f"quad group {g}"
    assert st["dmem"][0] == w


@cocotb.test()
async def test_spi_slave_against_master(dut):
    """T-PORT-12: port 1 as SYNC_SLAVE clocked by port 0 (SYNC_MASTER) through the loopback,
    modes 0 and 3, full duplex: each side reads the other's word."""
    own = 1 << 8                                   # O4 (slave MISO) belongs to port 1
    m = lit("r1", own) + "csrw r1, PINOWN_LO\n"
    m += lit("r1", 2 << 4) + "csrw r1, POUTWIN\n" + lit("r1", 1 << 4 | 4) + "csrw r1, PINWIN\n"
    m += "ldi r1, 1\ncsrw r1, PCLKPIN\nsetoe 3\nldi r1, 8\ncsrw r1, PDIV\n"
    s = "ldi r0, 64\n" + lit("r1", 1 << 4 | 4) + "csrw r1, POUTWIN\n" + lit("r1", 2 << 4) + "csrw r1, PINWIN\n"
    s += "ldi r1, 1\ncsrw r1, PCLKPIN\nsetoe 1\n"
    words = [(0xA7, 0x4D), (0x1E, 0xF2)]
    for i, ((cpol, cpha), (wm, ws)) in enumerate(zip([(0, 0), (1, 1)], words)):
        pm = cpol << 7 | cpha << 8
        # master sets its clock idle level first (event i), then the slave starts (event 4+i)
        m += lit("r1", K.PM_SYNC_MASTER | pm) + "csrw r1, PMODE\n" + f"sev {i}\n"
        s += f"wev {i}\n" + lit("r1", K.PM_SYNC_SLAVE | pm) + "csrw r1, PMODE\n"
        s += lit("r2", ws) + "push r2\nstart_txrx 8\n" + f"sev {4 + i}\n"
        s += WAIT_IDLE.format(i=10 + i) + f"pull r4\nst r4, [r0+{i}]\n"
        m += f"wev {4 + i}\n" + lit("r2", wm) + "push r2\nstart_txrx 8\n"
        m += WAIT_IDLE.format(i=i) + f"pull r4\nst r4, [r0+{i}]\n"
    m += "halt\n"
    s += "halt\n"
    b, model, st = await port_run(dut, [m, s], 2500, loop=True)
    for i, (wm, ws) in enumerate(words):
        assert st["dmem"][i] == ws, f"master read {st['dmem'][i]:#x} want {ws:#x}"
        assert st["dmem"][64 + i] == wm, f"slave read {st['dmem'][64 + i]:#x} want {wm:#x}"


@cocotb.test()
async def test_edge_ts_and_wait(dut):
    """T-PORT-13 (EDGE_TS) and T-PORT-14..17 (WAIT): thread 0 toggles O0 at timed T values
    (r7 = TIME + 400); thread 1 timestamps the edges in EDGE_TS; thread 2 waits for the rise
    with TS, then for a level, then a pattern; thread 3 times out on a pin that never moves."""
    own = 0                                     # all pins to port 0
    t0 = lit("r1", 3 << 4) + "csrw r1, POUTWIN\nsetoe 1\n"
    t0 += "setpt r7\nsetp.t 1\n"                                  # rise: O0 from T+1, I0 from T+3
    t0 += "ldi r3, 40\nadd r3, r7, r3\nsetpt r3\nsetp.t 0\n"      # fall at T+40
    t0 += "ldi r3, 60\nadd r3, r7, r3\nsetpt r3\nsetp.t 1\n"      # rise at T+60
    t0 += "ldi r3, 100\nadd r3, r7, r3\nsetpt r3\nsetp.t 5\nhalt\n"   # pattern 101 at T+100
    t1 = "ldi r0, 64\n" + lit("r1", 1 << 4) + "csrw r1, PINWIN\n" + lit("r1", K.PM_EDGE_TS) + "csrw r1, PMODE\n"
    t1 += lit("r1", 3 << 5) + "csrw r1, PCOUNT\nstart_rx 1\n"
    for i in range(3):
        t1 += f"pull r4\nst r4, [r0+{i}]\n"
    t1 += "csrr r5, PSTAT\nst r5, [r0+3]\nhalt\n"
    t2 = "ldi r0, 128\nwait.ts rise, 0\ngett r5\ngetts r6\nst r5, [r0+0]\nst r6, [r0+1]\n"
    t2 += "wait low, 0\ngett r5\nst r5, [r0+2]\n"
    t2 += lit("r1", 3 << 4) + "csrw r1, PINWIN\n" + "ldi r1, 5\ncsrw r1, PMATCH\nldi r1, 7\ncsrw r1, PMASK\n"
    t2 += "waitp.ts\ngett r5\ngetts r6\nst r5, [r0+3]\nst r6, [r0+4]\nhalt\n"
    t3 = "ldi r0, 192\nldi r3, 200\nadd r3, r7, r3\nsetpt r3\nwait.to rise, 9\nbnc nto\nldi r4, 1\nst r4, [r0+0]\n"
    t3 += "nto: gett r5\nst r5, [r0+1]\ncsrr r5, PSTAT\nst r5, [r0+2]\nhalt\n"
    b, model, st = await port_run(dut, [t0, t1, t2, t3], 900, r7_ahead=400, loop=True)
    T = b.r7
    d = st["dmem"]
    m16 = lambda v: v & 0xFFFF
    assert d[64:67] == [m16(T + 3), m16(T + 43), m16(T + 63)], f"EDGE_TS {d[64:67]} T={T}"
    assert not d[67] >> 6 & 1, "EDGE_TS ends after F = 3 timestamps"
    assert d[129] == m16(T + 3), "WAIT rise TS = edge cycle"
    assert 0 < m16(d[128] - (T + 3)) <= 8, "WAIT rise passes within a turn of the edge"
    assert 0 < m16(d[130] - (T + 43)) <= 8, "WAIT low passes after the fall"
    assert 0 < m16(d[131] - (T + 103)) <= 8 and m16(d[132] - (T + 103)) <= 4, "WAITP after the pattern"
    assert d[192] == 1, "timeout sets C"
    assert 0 <= m16(d[193] - (T + 200)) <= 24, f"timeout at T+200, gett 3 insns later: {m16(d[193] - T)}"
    assert d[194] >> 13 & 1, "TIMEOUT flag"


@cocotb.test()
async def test_open_drain_and_filter(dut):
    """T-PIN: ODEN turns O0 into open drain (drives 0 or floats); FILT removes a one-cycle
    spike on I8 that EDGE_TS would otherwise timestamp."""
    at = {"t0": 1 << 40}

    def stim(n):
        r = n - at["t0"]
        v = 1 if (r == 100 or r == 1400 or r >= 1600) else 0   # two 1-cycle spikes, then a real rise
        return v << 8

    src = lit("r1", 1 << 4) + "csrw r1, POUTWIN\nsetoe 1\nldi r1, 1\ncsrw r1, ODEN\n"
    src += "setp 1\nnop\nnop\nsetp 0\nnop\nnop\nsetp 1\n"
    # thread 0: EDGE_TS on I8, unfiltered first (both spikes = 4 edges), then filtered
    src += lit("r1", 1 << 4 | 8) + "csrw r1, PINWIN\n" + lit("r1", K.PM_EDGE_TS) + "csrw r1, PMODE\n"
    src += "start_rx 1\n"
    src += lit("r3", 250) + "w0: djnz r3, w0\n"           # past the first spike
    src += "csrr r5, PSTAT\nst r5, [r0+0]\nstop\nflush\n"
    src += lit("r1", 1 << 8) + "csrw r1, FILT\nstart_rx 1\n"
    src += lit("r3", 200) + "w1: djnz r3, w1\n"           # past the second spike and the rise
    src += "csrr r5, PSTAT\nst r5, [r0+1]\nhalt\n"
    b, model, st = await port_run(dut, [src], 2200, stim=stim, bases=[0],
                                  on_run=lambda now: at.update(t0=now))
    d = st["dmem"]
    assert d[0] >> 3 & 7 == 2, f"unfiltered spike: 2 timestamps (PSTAT {d[0]:#x})"
    assert d[1] >> 3 & 7 == 1, f"filtered: spike gone, the real rise only (PSTAT {d[1]:#x})"
    # open drain: value 1 floats (oe 0), value 0 drives low (oe 1, out 0)
    vals = {(o & 1, e & 1) for _, o, e in b.pin_trace}
    assert (1, 1) not in vals, "an open-drain pin never drives 1"
    assert (0, 1) in vals and (0, 0) in vals
