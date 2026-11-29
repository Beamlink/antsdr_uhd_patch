#!/bin/bash
# Runs tb_hang_fixes with Vivado xsim. Pass a directory to take lib/ from (default: this tree).
set -e
cd "$(dirname "$0")"
LIB=$(realpath "${1:-../../lib}")
WORK=$(mktemp -d)
cp tb_hang_fixes.sv "$WORK/"
cd "$WORK"
xvlog -nolog "$LIB/timing/time_compare.v" "$LIB/control/setting_reg.v" "$LIB/vita_200/new_tx_control.v" \
  "$LIB/control/stream_split.v" "$LIB/control/deep_fifo_to_radio.v" >/dev/null
xvlog -nolog -sv tb_hang_fixes.sv >/dev/null
xelab -nolog -debug off -timescale 1ns/1ps tb_hang_fixes -s tb >/dev/null
xsim -nolog tb -R | grep -E "^(ok|FAIL|PASS)"
rm -rf "$WORK"
