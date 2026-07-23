# Compile and run the AXI4-Lite testbench with Icarus Verilog.
# Run from the repository root: .\sim\run_axi_lite_sim.ps1
$ErrorActionPreference = "Stop"
Set-Location (Join-Path $PSScriptRoot "..")

New-Item -ItemType Directory -Force -Path "sim\results" | Out-Null

iverilog -g2005 -o sim/results/axi_lite_sim.out `
    -I rtl `
    rtl/axi_lite_master_bfm.v `
    rtl/axi_lite_interconnect.v `
    rtl/axi_lite_regfile_slave.v `
    rtl/axi_lite_mem_slave.v `
    rtl/axi_lite_gpio_slave.v `
    tb/tb_axi_lite_top.v

vvp sim/results/axi_lite_sim.out
