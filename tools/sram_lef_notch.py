#!/usr/bin/env python3
"""Open the Metal4 obstruction across the IHP SRAM's split VDD!/VDDARRAY! columns.

The 1P SRAM LEF abstracts draw a Metal4 OBS strip (y 39.085..45.205) across
the gap between each periphery VDD! column and the VDDARRAY! column above it
on the same x.  The real GDS has no Metal4 there (checked for every split
column of RM_IHPSG13_1P_512x32_c2_bm_bist at PDK e73adb40, 0.25 um margin;
TT's ttihp-cmos5l-sram-example notes the same), but OpenROAD PSM treats the
full-height VPWR stripe that ExtendPowerStripes draws over the column as a
short to the instance (PSM-0043) and fails IRDropReport with PSM-0069.

This writes a copy of the LEF whose gap strips are notched over each split
column, matching the opening the full-height OBS rects already leave around
the column.  Usage: sram_lef_notch.py <pdk lef> <out lef>
"""
import re
import sys

src, dst = sys.argv[1], sys.argv[2]
text = open(src).read()

def pin_rects(pin):
    blk = text.split(f"PIN {pin}\n")[1].split(f"END {pin}")[0]
    return [tuple(map(float, m.groups()))
            for m in re.finditer(r"RECT ([\d.]+) ([\d.]+) ([\d.]+) ([\d.]+)", blk)]

h = float(re.search(r"SIZE [\d.]+ BY ([\d.]+)", text).group(1))
split = sorted({(x0, x1) for pin in ("VDD!", "VDDARRAY!") for (x0, _, x1, y1) in
                [(r[0], r[1], r[2], r[3]) for r in pin_rects(pin)] if 0 < y1 - _ < 0.9 * h})

head, obs = text.split("\n  OBS\n", 1)
out, layer, notched = [], None, 0
for line in obs.split("\n"):
    m = re.match(r"(\s*)LAYER (\S+)", line)
    if m:
        layer = m.group(2)
    r = re.match(r"(\s*)RECT ([\d.]+) 39.085 ([\d.]+) 45.205 ;", line)
    if layer == "Metal4" and r:
        ind, x0, x1 = r.group(1), float(r.group(2)), float(r.group(3))
        cuts = [(c0 - 0.26, c1 + 0.26) for (c0, c1) in split if c1 > x0 and c0 < x1]
        if cuts:
            notched += len(cuts)
            pos = x0
            for a, b in cuts:
                if a - pos > 1e-6:
                    out.append(f"{ind}RECT {pos:.3f} 39.085 {a:.3f} 45.205 ;")
                pos = max(pos, b)
            if x1 - pos > 1e-6:
                out.append(f"{ind}RECT {pos:.3f} 39.085 {x1:.3f} 45.205 ;")
            continue
    out.append(line)
open(dst, "w").write(head + "\n  OBS\n" + "\n".join(out))
print(f"{len(split)} split columns, {notched} notches")
assert notched == len(split), "every split column must be notched exactly once"
