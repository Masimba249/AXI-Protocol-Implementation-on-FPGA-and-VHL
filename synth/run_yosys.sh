#!/usr/bin/env bash
# Synthesis check of the RTL with Yosys for Xilinx 7-series (synth_xilinx).
# Proves every block is synthesizable and gives LUT / FF / DSP / BRAM counts.
# It does NOT replace Vivado: no placement, routing or timing closure.
#
# Uses `yosys` if on PATH, otherwise `yowasp-yosys` (pip install yowasp-yosys).
# Run from the repository root:  ./synth/run_yosys.sh [top ...]
set -e
cd "$(dirname "$0")/.."
YOSYS=$(command -v yosys || command -v yowasp-yosys || true)
[ -n "$YOSYS" ] || { echo "yosys / yowasp-yosys not found"; exit 1; }
mkdir -p synth/reports

TOPS=${*:-"fpga_top axi_stream_fifo axi_lite_conv_ctrl_slave fpga_converter_top axi_lite_sync_unit axi_lite_foc_drive zynq_motion_pl"}
RTL=$(ls rtl/*.v | tr '\n' ' ')

for top in $TOPS; do
    echo "=== $top"
    "$YOSYS" -q -l "synth/reports/$top.log" -p "
        read_verilog -I rtl $RTL
        synth_xilinx -family xc7 -top $top -flatten
        tee -o synth/reports/$top.stat.txt stat
        check -assert
    " > /dev/null
    grep -E "^\s+[0-9]+ +cells$|LUT[1-6]|FDRE|FDCE|FDPE|FDSE|DSP48E1|RAMB|CARRY4|SRL" "synth/reports/$top.stat.txt" | sed 's/^/    /'
done
