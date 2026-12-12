#!/bin/bash
# RTL simulation of hash_table_top with xsim (tb_hash_table.sv).
#   HLS_DIR=<build>/hls ./run_hash_table.sh      # default ../../buildip64/hls
#   KEY_W=66 ./run_hash_table.sh                 # four interface branch (key with interface number)
#   MAX_ENTRIES=1000                             # TCP_STACK_MAX_SESSIONS of the hash_table build
set -e
VIVADO_SETTINGS=${VIVADO_SETTINGS:-/home/nvm/tools/Vivado/2022.1/settings64.sh}
D=$(cd "$(dirname "$0")" && pwd)
HLS_DIR=${HLS_DIR:-$D/../../buildip64/hls}
V=$HLS_DIR/hash_table/hash_table_prj/solution1/syn/verilog
[ -f "$V/hash_table_top.v" ] || { echo "ERROR: no RTL in $V" >&2; exit 1; }
W=$D/run_ht${WORK_TAG}
mkdir -p "$W" && cd "$W"
source "$VIVADO_SETTINGS"
cp -f "$V"/*.dat . 2>/dev/null || true
xvlog --incr "$V"/*.v > xvlog_rtl.log 2>&1
xvlog --incr -sv "$D/tb_hash_table.sv" > xvlog_tb.log 2>&1
xelab tb_hash_table -generic_top KEY_W=${KEY_W:-64} -generic_top MAX_ENTRIES=${MAX_ENTRIES:-1000} -s ht_snap > xelab.log 2>&1
xsim ht_snap -R > xsim.log 2>&1
grep -E "^(ok|info|ERROR|RESULT)" xsim.log
grep -q "RESULT: PASS" xsim.log
