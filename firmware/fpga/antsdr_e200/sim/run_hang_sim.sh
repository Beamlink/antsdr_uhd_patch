#!/bin/bash
# Runs tb_hang_fixes with Vivado xsim. Pass a directory to take lib/ from (default: this tree).
set -eo pipefail
cd "$(dirname "$0")"
# xsim exits 0 even after $fatal, so a run passes only if it exits 0, prints PASS and no Fatal.
run_xsim() {
  local pattern=$1; shift
  xsim "$@" > xsim.out || { cat xsim.out; return 1; }
  grep -E "$pattern" xsim.out || true
  ! grep -q "^Fatal" xsim.out && grep -q "PASS" xsim.out
}
LIB=$(realpath "${1:-../../lib}")
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT
cp tb_hang_fixes.sv "$WORK/"
cd "$WORK"
xvlog -nolog "$LIB/timing/time_compare.v" "$LIB/control/setting_reg.v" "$LIB/vita_200/new_tx_control.v" \
  "$LIB/control/stream_split.v" "$LIB/control/deep_fifo_to_radio.v" >/dev/null
xvlog -nolog -sv tb_hang_fixes.sv >/dev/null
xelab -nolog -debug off -timescale 1ns/1ps tb_hang_fixes -s tb >/dev/null
run_xsim "^(ok|FAIL|PASS|Fatal)" -nolog tb -R
