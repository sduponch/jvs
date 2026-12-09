#!/bin/bash
# Bench of the JVS host (soft/rtl) against a behavioural I/O board (jvs_dev.sv).
#   ./run_tests.sh [tb_jvs|tb_seq]     Verilator 5.030 in docker (verilator/verilator:v5.030)
# Exit status 0 if all pass.
set -eu
HERE="$(cd "$(dirname "$0")" && pwd)"; R="$(cd "$HERE/.." && pwd)"
TOP="${1:-tb_jvs}"
case "$TOP" in
  tb_jvs) SRC="rtl/jvs_host.sv sim/jvs_dev.sv sim/tb_jvs.sv" ;;
  tb_seq) SRC="rtl/jvs_host.sv rtl/jvs_host_seq.sv sim/jvs_dev.sv sim/tb_seq.sv" ;;
  *) echo "unknown bench $TOP"; exit 2 ;;
esac
OBJ=/tmp/obj_$TOP
docker run --rm -v "$R:/work" -w /work --user "$(id -u):$(id -g)" -e HOME=/tmp --entrypoint sh verilator/verilator:v5.030 -c "
  verilator --binary -j 8 -O2 -Wall -Wno-fatal -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-BLKSEQ \
    -Wno-INITIALDLY -Wno-MULTIDRIVEN -Wno-UNOPTFLAT -Wno-REALCVT --top-module $TOP -Mdir $OBJ $SRC -o tb > $OBJ.log 2>&1 \
    || { grep -E '%Error' $OBJ.log | head -20; echo 'build failed'; exit 1; }
  grep -E '%Warning' $OBJ.log | grep -v -E 'UNUSED|PINCONNECTEMPTY' | head -20
  $OBJ/tb" | tee /tmp/$TOP.run.log
grep -q '^ALL PASS' /tmp/$TOP.run.log
