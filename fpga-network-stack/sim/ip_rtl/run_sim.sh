#!/bin/bash
# RTL simulation of ip_handler + arp_server_subnet + mac_ip_encode (512 or 64 bit) with xsim.
#
# The cores have to be synthesized first, with DATA_WIDTH=64 (bytes: 512 bit) or 8 (64 bit), for example
#   mkdir buildip && cd buildip && cmake .. -DDATA_WIDTH=64 -DCLOCK_PERIOD=3.2 -DFPGA_PART=<part>
#   make synthesis.arp_server_subnet synthesis.ip_handler synthesis.mac_ip_encode
#
# Usage:
#   ./run_sim.sh                 # all tests
#   ./run_sim.sh miss_wait       # one test
#   HLS_DIR=<build dir>/hls WORK_TAG=_x ./run_sim.sh
#   MULTI_IF=1 IFID=2 ./run_sim.sh   # cores with several local interfaces, test on interface 2
#   TB_W=64 HLS_DIR=<64 bit build dir>/hls ./run_sim.sh   # 64 bit cores (6.4 ns clock)
#   STACK=1 TB_W=64 HLS_DIR=... ./run_sim.sh   # with icmp_server, ipv4 and udp (64 bit only; synthesize them as well)
set -e
VIVADO_SETTINGS=${VIVADO_SETTINGS:-/home/nvm/tools/Vivado/2022.1/settings64.sh}
SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
HLS_DIR=${HLS_DIR:-${SCRIPT_DIR}/../../buildip/hls}
WORK_DIR="${SCRIPT_DIR}/run${WORK_TAG}"
source "${VIVADO_SETTINGS}"
mkdir -p "${WORK_DIR}" && cd "${WORK_DIR}"

FILES=""
MODULES="arp_server_subnet ip_handler mac_ip_encode"
if [ -n "${STACK}" ]; then MODULES="${MODULES} icmp_server ipv4 udp"; fi
for m in ${MODULES}; do
    V=${HLS_DIR}/$m/${m}_prj/solution1/syn/verilog
    [ -f $V/${m}_top.v ] || { echo "no RTL of $m in $V"; exit 1; }
    FILES="${FILES} $V/*.v"
    cp -f $V/*.dat . 2>/dev/null || true
done
xvlog ${FILES} > xvlog_rtl.log 2>&1 || { tail -30 xvlog_rtl.log; exit 1; }
DEFINES=""
if [ -n "${MULTI_IF}" ]; then DEFINES="-d MULTI_IF -d TB_IFID=${IFID:-0}"; fi
if [ -n "${TB_W}" ]; then DEFINES="${DEFINES} -d TB_W=${TB_W}"; fi
if [ -n "${STACK}" ]; then DEFINES="${DEFINES} -d TB_STACK"; fi
xvlog -sv ${DEFINES} "${SCRIPT_DIR}/tb_ip_arp.sv" > xvlog_tb.log 2>&1 || { tail -40 xvlog_tb.log; exit 1; }
xelab tb_ip_arp -s tb_ip_arp_snap --timescale 1ns/1ps > xelab.log 2>&1 || { tail -40 xelab.log; exit 1; }

ARGS=()
if [ -n "$1" ]; then ARGS=(--testplusarg "TESTNAME=$1"); fi
xsim tb_ip_arp_snap -R "${ARGS[@]}" > xsim.log 2>&1 || true
grep -E "^=== .*: (PASS|FAIL)|TB-RESET-SWEEP|TB-RESULT" xsim.log
grep -E "TB-ERROR" xsim.log | head -20
grep -q "TB-RESULT: PASS" xsim.log
