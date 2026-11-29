#!/bin/bash
# Simulates deep_fifo_core with Vivado xsim: ./run_sim.sh [core.v] [seed ...]
set -e
cd "$(dirname "$0")"
C=${1:-../ip/deep_fifo/src/deep_fifo_core.v}; CORE=$(realpath "${C:-../ip/deep_fifo/src/deep_fifo_core.v}"); shift || true
SEEDS=${@:-1 2 3}
WORK=$(mktemp -d)
cp "$CORE" "$WORK/deep_fifo_core.v"; cp tb_deep_fifo_core.sv "$WORK/"
cd "$WORK"
xvlog -nolog deep_fifo_core.v >/dev/null
xvlog -nolog -sv tb_deep_fifo_core.sv >/dev/null
xelab -nolog -debug off tb_deep_fifo_core -s tb >/dev/null
for s in $SEEDS; do xsim -nolog tb -R -sv_seed $s -testplusarg seed=$s | grep -E "seed=|got|bad|overflow"; done
rm -rf "$WORK"
