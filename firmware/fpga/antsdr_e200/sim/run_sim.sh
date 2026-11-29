#!/bin/bash
# Simulates deep_fifo_core with Vivado xsim: ./run_sim.sh [core.v] [seed ...]
set -eo pipefail
cd "$(dirname "$0")"
# xsim exits 0 even after $fatal, so a run passes only if it exits 0, prints PASS and no Fatal.
run_xsim() {
  local pattern=$1; shift
  xsim "$@" > xsim.out || { cat xsim.out; return 1; }
  grep -E "$pattern" xsim.out || true
  ! grep -q "^Fatal" xsim.out && grep -q "PASS" xsim.out
}
C=${1:-../ip/deep_fifo/src/deep_fifo_core.v}; CORE=$(realpath "${C:-../ip/deep_fifo/src/deep_fifo_core.v}"); shift || true
SEEDS=${@:-1 2 3}
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
cp "$CORE" "$WORK/deep_fifo_core.v"; cp tb_deep_fifo_core.sv "$WORK/"
cd "$WORK"
xvlog -nolog deep_fifo_core.v >/dev/null
xvlog -nolog -sv tb_deep_fifo_core.sv >/dev/null
xelab -nolog -debug off tb_deep_fifo_core -s tb >/dev/null
for s in $SEEDS; do run_xsim "seed=|got|bad|overflow|Fatal" -nolog tb -R -sv_seed $s -testplusarg seed=$s; done
