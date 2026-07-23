#!/usr/bin/env bash
# Compile and run the AXI4-Stream FIFO testbench with Icarus Verilog.
# Run from the repository root: ./sim/run_axi_stream_sim.sh
set -e
cd "$(dirname "$0")/.."

mkdir -p sim/results

iverilog -g2005 -o sim/results/axi_stream_sim.out \
    -I rtl \
    rtl/axi_stream_fifo.v \
    tb/tb_axi_stream_fifo.v

vvp sim/results/axi_stream_sim.out
