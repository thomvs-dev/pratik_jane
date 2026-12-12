#!/usr/bin/env bash
# Formal and structural checks (verification-plan.md 4.1, 4.6, 4.8). Usage:
#   formal/run.sh            every .sby task (the core.sby proofs take 10-25 min each), the netlist checks
#   formal/run.sh mutation   also the pe_sched mutation run (300 mutants, a few minutes on 4 cores)
# Tools: Yosys + SymbiYosys from the yowasp-yosys pip package (or a native install), z3, and
# yosys-abc from a native Yosys (apt install yosys) for the ABC engines.
set -euo pipefail
cd "$(dirname "$0")"
here=$(pwd)

# yowasp-sby calls `yosys`, `yosys-smtbmc` and `yosys-witness`: point them at the yowasp builds
# so the versions match (a distro yosys on PATH would otherwise be picked up).
if command -v yowasp-sby >/dev/null; then
    mkdir -p .bin
    for t in yosys yosys-smtbmc yosys-witness; do
        printf '#!/bin/sh\nexec yowasp-%s "$@"\n' "$t" > ".bin/$t"
        chmod +x ".bin/$t"
    done
    # ABC comes from a native install (yowasp has none). The Ubuntu 24.04 one (yosys 0.33)
    # does not know the "pdr -l" option newer sby passes: drop it.
    if [ -x /usr/bin/yosys-abc ]; then
        cat > .bin/yosys-abc <<'SH'
#!/bin/sh
for a in "$@"; do shift; set -- "$@" "$(printf '%s' "$a" | sed 's/pdr -v -l/pdr -v/')"; done
exec /usr/bin/yosys-abc "$@"
SH
        chmod +x .bin/yosys-abc
    fi
    export PATH="$here/.bin:$PATH"
    SBY=yowasp-sby
else
    SBY=sby
fi

fail=0
for f in sched.sby reset.sby port.sby crc.sby spi.sby core.sby; do
    echo "== $f"
    if ! $SBY -f "$f" 2>&1 | tee "${f%.sby}.log" | grep -E "DONE|summary: +(failed|unreached)"; then fail=1; fi
    grep -q "The following tasks failed" "${f%.sby}.log" && fail=1
done

echo "== netlist checks (S4, S5, S6, S10, S11, F31 outputs)"
mkdir -p work
cp ../src/*.v ../src/*.vh work/
cat > work/n.ys <<'YS'
read_verilog -I. -DSYNTHESIS tt_um_thomvs_pe.v pe_core.v pe_sched.v pe_port.v pe_crc.v pe_lcu.v pe_la.v pe_match.v host_spi.v sram_wrap.v rst_sync.v sram_bb.v
chparam -set MEM_KIND 1 tt_um_thomvs_pe
hierarchy -check -top tt_um_thomvs_pe
prep -flatten -top tt_um_thomvs_pe
opt_clean -purge
write_json n.json
YS
(cd work && yosys -q n.ys >/dev/null)
python3 ../tools/netlist_checks.py work/n.json --waivers netlist_waivers.txt || fail=1

if [ "${1:-}" = mutation ]; then
    echo "== pe_sched mutation run"
    python3 ../tools/mutate_formal.py -n 300 || fail=1
fi
exit $fail
