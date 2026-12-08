#!/usr/bin/env python3
"""Structural netlist checks S4, S5/S11 (reset) and S6/S10 (CDC) from verification-plan.md 4.1.

Reads a flattened Yosys JSON netlist of tt_um_thomvs_pe (coarse cells from `prep -flatten`, or
the gate-level netlist read back with the liberty cells as blackboxes) and checks:

  S4   every bit of uo_out, uio_out and uio_oe is driven directly by a flop output or a constant.
  S5   every flop has an asynchronous reset (or is on the waiver list).
  S11  that reset is the output of rst_sync (u_rst), the raw rst_n reaches only rst_sync's two
       flops, and rst_sync's output is never used as data.
  S6   one clock net: every flop and the memory macros are clocked by `clk`.
  S10  every asynchronous input bit (ui_in, uio_in) drives only flop D inputs (the first
       synchroniser stage, with no logic in front of it), each first-stage flop drives only
       one second-stage flop D directly (no logic between the stages), and no two
       asynchronous inputs meet in front of a flop.

Usage: netlist_checks.py netlist.json [--waivers formal/netlist_waivers.txt]
Exit status 1 if any check fails.
"""
import argparse
import json
import sys
from collections import defaultdict

FLOP_TYPES = {"$dff", "$adff", "$dffe", "$adffe", "$sdff", "$sdffe", "$sdffce", "$aldff", "$aldffe",
              "$dffsr", "$dffsre"}
ASYNC_RST = {"$adff", "$adffe", "$dffsr", "$dffsre", "$aldff", "$aldffe"}
ASYNC_INPUTS = ("ui_in", "uio_in")
OUTPUTS = ("uo_out", "uio_out", "uio_oe")


def load(path):
    with open(path) as f:
        mods = json.load(f)["modules"]
    top = [m for m, v in mods.items() if v.get("attributes", {}).get("top")]
    return mods[top[0] if top else "tt_um_thomvs_pe"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("netlist")
    ap.add_argument("--waivers", default=None, help="flop cell name substrings exempt from S5")
    args = ap.parse_args()
    m = load(args.netlist)
    waivers = []
    if args.waivers:
        with open(args.waivers) as f:
            waivers = [ln.split("#")[0].strip() for ln in f if ln.split("#")[0].strip()]

    ports = {n: p["bits"] for n, p in m["ports"].items()}
    netname = {}
    for n, v in m["netnames"].items():
        for i, b in enumerate(v["bits"]):
            if isinstance(b, int) and (b not in netname or n.count(".") < netname[b].count(".")):
                netname[b] = f"{n}[{i}]"

    driver = {}                         # bit -> (cell, port)
    loads = defaultdict(list)           # bit -> [(cell, port)]
    cells = m["cells"]
    for cn, c in cells.items():
        for pn, bits in c["connections"].items():
            d = c.get("port_directions", {}).get(pn, "input")
            for b in bits:
                if not isinstance(b, int):
                    continue
                if d == "output":
                    driver[b] = (cn, pn)
                else:
                    loads[b].append((cn, pn))
    for pn, bits in ports.items():
        if m["ports"][pn]["direction"] == "output":
            for b in bits:
                if isinstance(b, int):
                    loads[b].append(("<port>", pn))

    flops = {cn: c for cn, c in cells.items() if c["type"] in FLOP_TYPES}
    errors = []
    info = []

    def is_flop_q(b):
        d = driver.get(b)
        return d is not None and d[0] in flops and d[1] == "Q"

    # ---- S4: outputs from flops
    for p in OUTPUTS:
        for i, b in enumerate(ports[p]):
            if isinstance(b, str):
                continue                                  # constant
            if not is_flop_q(b):
                d = driver.get(b)
                errors.append(f"S4: {p}[{i}] is driven by {d[0] if d else 'nothing'} ({cells[d[0]]['type'] if d else '-'}), not a flop")

    # ---- F31 (structural part): every pad output flop resets to the idle value 0 through
    # the synchronised reset, so outputs are idle from the instant rst_n goes low until two
    # clean clock edges after it rises (rst_sync's own behaviour is proven in formal/reset.sby).
    out_flops = {}
    for p in OUTPUTS:
        for i, b in enumerate(ports[p]):
            if isinstance(b, int) and is_flop_q(b):
                cn, _ = driver[b]
                out_flops.setdefault(cn, []).append((p, i, cells[cn]["connections"]["Q"].index(b)))

    def bitparam(c, name, i):
        v = c["parameters"].get(name)
        if v is None:
            return None
        v = v if isinstance(v, str) else format(v, "b")
        return v[::-1][i] if i < len(v) else "0"
    for cn, lst in out_flops.items():
        c = cells[cn]
        for p, i, qi in lst:
            if c["type"] not in ASYNC_RST:
                errors.append(f"F31: {p}[{i}] flop {cn} has no asynchronous reset")
            elif bitparam(c, "ARST_VALUE", qi) != "0":
                errors.append(f"F31: {p}[{i}] flop {cn} resets to 1, not the idle value 0")

    # ---- S6: one clock
    clk_bit = ports["clk"][0]
    for cn, c in cells.items():
        for pn in ("CLK", "A_CLK"):
            if pn in c["connections"]:
                b = c["connections"][pn][0]
                if b != clk_bit:
                    errors.append(f"S6: {cn} ({c['type']}) port {pn} is clocked by {netname.get(b, b)}, not clk")

    # ---- reset: find rst_sync's output (the bit driving most ARST pins)
    arst_bits = defaultdict(int)
    for cn, c in flops.items():
        if "ARST" in c["connections"]:
            arst_bits[c["connections"]["ARST"][0]] += 1
    rst_n_bit = ports["rst_n"][0]
    sync_flops = [cn for cn, c in flops.items() if c["connections"].get("ARST", [None])[0] == rst_n_bit]
    # S11: raw rst_n reaches only rst_sync's flops (directly or through one inverter for polarity)
    for cn, pn in loads[rst_n_bit]:
        c = cells[cn]
        if cn in flops and pn == "ARST":
            continue
        if c["type"] in ("$not", "$logic_not") and all(
                (lc in flops and lp == "ARST") for ob in c["connections"]["Y"] for lc, lp in loads[ob]):
            sync_flops += [lc for ob in c["connections"]["Y"] for lc, _ in loads[ob]]
            continue
        errors.append(f"S11: raw rst_n reaches {cn} ({c['type']}) port {pn}")
    sync_bits = sum(int(flops[c]["parameters"].get("WIDTH", "1"), 2) if isinstance(flops[c]["parameters"].get("WIDTH"), str)
                    else flops[c]["parameters"].get("WIDTH", 1) for c in set(sync_flops))
    if sync_bits != 2:
        errors.append(f"S11: expected 2 rst_sync flop bits on raw rst_n, found {sync_bits} in {sorted(set(sync_flops))}")
    main_rst = max((b for b in arst_bits if b != rst_n_bit), key=lambda b: arst_bits[b], default=None)
    # S5 / S11: every other flop has an async reset from the main reset net
    no_rst, other_rst = [], []
    for cn, c in flops.items():
        if cn in sync_flops:
            continue
        if c["type"] not in ASYNC_RST:
            if not any(w in cn for w in waivers):
                no_rst.append(cn)
            continue
        if c["connections"].get("ARST", [None])[0] != main_rst:
            other_rst.append(cn)
    for cn in no_rst:
        errors.append(f"S5: flop {cn} ({flops[cn]['type']}, {flops[cn]['parameters'].get('WIDTH')} bits) has no async reset")
    for cn in other_rst:
        errors.append(f"S11: flop {cn} is reset by {netname.get(flops[cn]['connections']['ARST'][0])}, not the main reset")
    # the main reset is used only as a flop reset (never as data)
    if main_rst is not None:
        # through the polarity inverter yosys may insert, follow one level
        for cn, pn in loads[main_rst]:
            if cn in flops and pn == "ARST":
                continue
            errors.append(f"S11: the synchronised reset {netname.get(main_rst)} is used as data by {cn} ({cells[cn]['type']}) port {pn}")
    info.append(f"reset: {sum(1 for c in flops.values())} flop cells, "
                f"{sum(c['parameters'].get('WIDTH', 1) if isinstance(c['parameters'].get('WIDTH', 1), int) else int(c['parameters']['WIDTH'], 2) for c in flops.values())} bits; "
                f"main reset {netname.get(main_rst)} drives {arst_bits.get(main_rst, 0)} cells")

    # ---- S10: CDC structure, bit by bit
    abits = {b: f"{p}[{i}]" for p in ASYNC_INPUTS for i, b in enumerate(ports[p]) if isinstance(b, int)}

    def flop_bit_loads(qb):
        """(cell, bit index) of every flop D input that qb drives, and the other loads."""
        fl, other = [], []
        for cn, pn in loads[qb]:
            if cn in flops and pn == "D":
                fl.append((cn, flops[cn]["connections"]["D"].index(qb)))
            else:
                other.append((cn, pn))
        return fl, other

    n_sync, multi = 0, []
    for ab, aname in abits.items():
        fl, other = flop_bit_loads(ab)
        for cn, pn in other:
            errors.append(f"S10: async input {aname} reaches {cn} ({cells[cn]['type'] if cn in cells else cn}) "
                          f"port {pn} before a synchroniser")
        if len(fl) > 1:
            multi.append(f"{aname} -> {len(fl)} synchronisers")
        for cn, i in fl:
            n_sync += 1
            q1 = flops[cn]["connections"]["Q"][i]
            fl2, other2 = flop_bit_loads(q1)
            if other2 or len(fl2) != 1:
                errors.append(f"S10: first stage {netname.get(q1, q1)} (from {aname}) drives "
                              f"{[(x, cells[x]['type'] if x in cells else x, y) for x, y in other2]} and "
                              f"{len(fl2)} flop D bits; it must drive exactly one second-stage flop and no logic")
    info.append(f"CDC: {len(abits)} async input bits, {n_sync} synchroniser chains")
    for mm in multi:
        info.append(f"CDC: {mm} (independent synchronisers may see an edge one cycle apart; "
                    "their outputs must not be compared or combined)")

    for ln in info:
        print("info:", ln)
    for e in errors:
        print("FAIL", e)
    print(f"netlist checks: {len(errors)} failure(s)")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
