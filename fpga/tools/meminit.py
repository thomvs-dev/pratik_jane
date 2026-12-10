#!/usr/bin/env python3
"""Seeded random contents for the FPGA block RAMs (never zeros: the IHP macro powers up with
unknown data, and zeros would hide reads of uninitialised memory). Writes imem_init.hex and
dmem_init.hex (512 x 32-bit words, $readmemh format) into the given directory.

usage: meminit.py OUTDIR SEED [COMMIT]

Build stamp (H26): DMEM word 510 = SEED[31:0], word 511 = COMMIT (first 8 hex digits of the git
hash), so the host can read which build and seed it runs on before anything writes DMEM.
"""
import pathlib
import random
import sys

out, seed = pathlib.Path(sys.argv[1]), int(sys.argv[2], 0)
rng = random.Random(seed)
out.mkdir(parents=True, exist_ok=True)
commit = int(sys.argv[3][:8], 16) if len(sys.argv) > 3 else 0
for name in ("imem_init.hex", "dmem_init.hex"):
    words = [rng.getrandbits(32) for _ in range(512)]
    if name == "dmem_init.hex":
        words[510], words[511] = seed & 0xFFFFFFFF, commit
    (out / name).write_text("".join(f"{w:08x}\n" for w in words))
print(f"meminit seed {seed:#x} -> {out}")
