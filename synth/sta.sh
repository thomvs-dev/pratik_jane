#!/usr/bin/env bash
# Usage: PDK_ROOT=... ./sta.sh [period_ns] [corner typ|slow] [derate]
# Synthesises the top with the IHP SRAM macros as timing models and runs OpenSTA.
set -euo pipefail
cd "$(dirname "$0")"
PERIOD=${1:-15}; CORNER=${2:-typ}; DERATE=${3:-1.25}
case $CORNER in
  typ)  SC=typ_1p20V_25C;  SR=typ_1p20V_25C ;;
  slow) SC=slow_1p08V_125C; SR=slow_1p08V_125C ;;
  *) echo "corner?"; exit 1 ;;
esac
LIB=$PDK_ROOT/ihp-sg13cmos5l/libs.ref/sg13cmos5l_stdcell/lib/sg13cmos5l_stdcell_$SC.lib
SRAMLIB=$PDK_ROOT/ihp-sg13cmos5l/libs.ref/sg13cmos5l_sram/lib/RM_IHPSG13_1P_512x32_c2_bm_bist_$SR.lib
mkdir -p out
PERIOD_PS=$(python3 -c "print(int($PERIOD*1000))")
sed -e "s#@LIB@#$LIB#g" -e "s#@SRAMLIB@#$SRAMLIB#g" -e "s#@PERIOD_PS@#$PERIOD_PS#g" synth.ys.in > out/synth.ys
yosys -q -l out/yosys.log out/synth.ys
LIB=$LIB SRAMLIB=$SRAMLIB PERIOD=$PERIOD CORNER=$CORNER WIRE_DERATE=$DERATE sta -no_splash -exit sta.tcl | tee out/sta_${CORNER}_${PERIOD}.txt
if [ "${PLACE:-1}" = "1" ]; then
  LIB=$LIB SRAMLIB=$SRAMLIB PERIOD=$PERIOD CORNER=$CORNER openroad -no_splash -exit place_sta.tcl 2>&1 | tee out/place_${CORNER}_${PERIOD}.txt
fi
