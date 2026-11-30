# Compile and run the fieldbus sync-unit system testbench (sync unit + converter
# + plant + modelled RTOS) with Icarus Verilog.
# Run from the repository root: .\sim\run_sync_sim.ps1
$ErrorActionPreference = "Stop"
Set-Location (Join-Path $PSScriptRoot "..")

New-Item -ItemType Directory -Force -Path "sim\results" | Out-Null

iverilog -g2005 -o sim/results/sync_sim.out `
    -I rtl `
    rtl/axi_lite_master_bfm.v `
    rtl/axi_lite_sync_unit.v `
    rtl/conv_pwm.v `
    rtl/conv_pi_ctrl.v `
    rtl/conv_adc_ad7476.v `
    rtl/axi_lite_conv_ctrl_slave.v `
    tb/buck_plant_model.v `
    tb/ad7476_model.v `
    tb/tb_sync_unit.v

vvp sim/results/sync_sim.out
