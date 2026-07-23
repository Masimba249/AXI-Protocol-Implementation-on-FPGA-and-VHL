# Compile and run the AXI4-Stream FIFO testbench with Icarus Verilog.
# Run from the repository root: .\sim\run_axi_stream_sim.ps1
$ErrorActionPreference = "Stop"
Set-Location (Join-Path $PSScriptRoot "..")

New-Item -ItemType Directory -Force -Path "sim\results" | Out-Null

iverilog -g2005 -o sim/results/axi_stream_sim.out `
    -I rtl `
    rtl/axi_stream_fifo.v `
    tb/tb_axi_stream_fifo.v

vvp sim/results/axi_stream_sim.out
