#!/bin/bash
# RTL simulation of ethernet_frame_padding (64 bit) with xsim (tb_eth_padding.sv).
#   RTL_DIR=<verilog dir of the HLS build> ./run_eth_padding.sh
# The core is not in the top CMakeLists.txt; build it on its own, for example
#   mkdir buildpad64 && cd buildpad64 && cmake ../hls/ethernet_frame_padding -DFPGA_PART=... -DDATA_WIDTH=8 -DCLOCK_PERIOD=6.4 && make synthesis
set -e
VIVADO_SETTINGS=${VIVADO_SETTINGS:-/home/nvm/tools/Vivado/2022.1/settings64.sh}
D=$(cd "$(dirname "$0")" && pwd)
RTL_DIR=${RTL_DIR:-$(ls -d $D/../../buildpad64/*/solution1/syn/verilog)}
[ -f "$RTL_DIR/ethernet_frame_padding.v" ] || { echo "ERROR: no RTL in $RTL_DIR" >&2; exit 1; }
W=$D/run_pad${WORK_TAG}
mkdir -p "$W" && cd "$W"
source "$VIVADO_SETTINGS"
xvlog --incr "$RTL_DIR"/*.v > xvlog_rtl.log 2>&1
xvlog --incr -sv "$D/tb_eth_padding.sv" > xvlog_tb.log 2>&1
xelab tb_eth_padding -s pad_snap > xelab.log 2>&1
xsim pad_snap -R > xsim.log 2>&1
grep -E "^(info|ERROR|RESULT)" xsim.log | head -20
echo "errors: $(grep -c '^ERROR' xsim.log)"
grep -q "RESULT: PASS" xsim.log
