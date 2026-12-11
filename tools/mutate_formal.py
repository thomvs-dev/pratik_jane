#!/usr/bin/env python3
"""mcy-style mutation testing of pe_sched against its formal properties (verification-plan 4.8).

mcy itself is not in the tool set here, so this does the same thing with Yosys's `mutate`
pass and SymbiYosys:

  1. `mutate -list N` picks N mutations of the coarse netlist of src/pe_sched.v.
  2. Each mutant replaces pe_sched in formal/fv_sched.sv (the F2b/F2c/F29 properties) and runs
     the bmc task. A failing property kills it: COVERED.
  3. A surviving mutant is checked against the original with the miter formal/fv_sched_eq.sv
     (k-induction). Equivalent: NOCHANGE (excluded from the score). Different: UNCOVERED, a
     gap in the properties.

Score = COVERED / (COVERED + UNCOVERED). Usage:
  tools/mutate_formal.py [-n 60] [--seed 1] [-j 4]    (needs yowasp-yosys/yowasp-sby or yosys/sby)
Writes formal/mutation/report.txt.
"""
import argparse
import os
import shutil
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
FORMAL = ROOT / "formal"
WORK = FORMAL / "mutation"


def tool(name):
    for cand in (f"yowasp-{name}", name):
        if shutil.which(cand):
            return cand
    sys.exit(f"{name} not found")


YOSYS, SBY = tool("yosys"), tool("sby")


def yosys(script, cwd):
    (cwd / "run.ys").write_text(script)
    r = subprocess.run([YOSYS, "-q", "run.ys"], cwd=cwd, capture_output=True, text=True)
    if r.returncode:
        raise RuntimeError(r.stdout + r.stderr)


def sby(cfg, cwd, task=None):
    (cwd / "run.sby").write_text(cfg)
    cmd = [SBY, "-f", "run.sby"] + ([task] if task else [])
    r = subprocess.run(cmd, cwd=cwd, capture_output=True, text=True, timeout=1800)
    out = r.stdout
    if "DONE (PASS" in out:
        return "PASS"
    if "DONE (FAIL" in out:
        return "FAIL"
    return "ERROR:" + out[-400:]


PROP_SBY = """[options]
mode bmc
depth 16
[engines]
smtbmc z3
[script]
read -formal mut.v
read -define FV_NOPARAM
read -formal -sv fv_sched.sv
prep -top fv_sched
[files]
mut.v
{formal}/fv_sched.sv
"""

EQ_SBY = """[options]
mode prove
depth 12
[engines]
smtbmc z3
[script]
read -formal pe_sched.v
read -formal mut_eq.v
read -formal -sv fv_sched_eq.sv
prep -top fv_sched_eq
[files]
{src}/pe_sched.v
mut_eq.v
{formal}/fv_sched_eq.sv
"""


def run_one(i, line):
    d = WORK / f"m{i:03d}"
    if d.exists():
        shutil.rmtree(d)
    d.mkdir(parents=True)
    shutil.copy(ROOT / "src" / "pe_sched.v", d / "pe_sched.v")
    base = "read_verilog pe_sched.v\nprep -top pe_sched\n" + line + "\nopt_clean\n"
    yosys(base + "write_verilog -noattr mut.v\nrename pe_sched pe_sched_mut\nwrite_verilog -noattr mut_eq.v\n", d)
    res = sby(PROP_SBY.format(formal=FORMAL), d)
    if res == "FAIL":
        tag = "COVERED"
    elif res == "PASS":
        eq = sby(EQ_SBY.format(src=ROOT / "src", formal=FORMAL), d)
        tag = {"PASS": "NOCHANGE", "FAIL": "UNCOVERED"}.get(eq, "ERROR")
    else:
        tag = "ERROR"
    if tag in ("COVERED", "NOCHANGE"):
        shutil.rmtree(d)
    return i, line, tag


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-n", type=int, default=60)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("-j", type=int, default=os.cpu_count() or 2)
    a = ap.parse_args()
    WORK.mkdir(exist_ok=True)
    shutil.copy(ROOT / "src" / "pe_sched.v", WORK / "pe_sched.v")
    yosys(f"read_verilog pe_sched.v\nprep -top pe_sched\nmutate -list {a.n} -seed {a.seed} -none -o mutations.ys\n", WORK)
    lines = [ln.strip() for ln in (WORK / "mutations.ys").read_text().splitlines() if ln.strip().startswith("mutate")]
    # a mutated clock pin needs a multiclock model; the single-clock harness cannot judge it
    lines = [ln for ln in lines if "-port CLK" not in ln]
    with ThreadPoolExecutor(a.j) as ex:
        results = sorted(ex.map(lambda il: run_one(*il), enumerate(lines)))
    counts = {}
    for _, _, t in results:
        counts[t] = counts.get(t, 0) + 1
    cov, unc = counts.get("COVERED", 0), counts.get("UNCOVERED", 0)
    score = 100.0 * cov / (cov + unc) if cov + unc else 0.0
    rep = [f"pe_sched mutation run: {len(lines)} mutants, seed {a.seed}",
           "  " + ", ".join(f"{k} {v}" for k, v in sorted(counts.items())),
           f"  score COVERED/(COVERED+UNCOVERED) = {score:.1f}%", ""]
    rep += [f"m{i:03d} {t:9s} {ln}" for i, ln, t in results if t not in ("COVERED", "NOCHANGE")]
    (WORK / "report.txt").write_text("\n".join(rep) + "\n")
    print("\n".join(rep))
    return 0 if unc == 0 and "ERROR" not in counts else 1


if __name__ == "__main__":
    sys.exit(main())
