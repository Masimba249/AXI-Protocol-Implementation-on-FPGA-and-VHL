# Compile and run the FOC drive testbenches with Icarus Verilog:
#   tb_foc_cordic : CORDIC unit test (seconds)
#   tb_foc_drive  : sync unit + FOC drive + PMSM model + modelled RTOS (~10 min)
# Run from the repository root: .\sim\run_foc_sim.ps1
$ErrorActionPreference = "Stop"
Set-Location (Join-Path $PSScriptRoot "..")

New-Item -ItemType Directory -Force -Path "sim\results" | Out-Null

iverilog -g2005 -o sim/results/foc_cordic.out rtl/foc_cordic.v tb/tb_foc_cordic.v
vvp sim/results/foc_cordic.out

iverilog -g2005 -o sim/results/foc_sim.out `
    -I rtl `
    rtl/axi_lite_master_bfm.v `
    rtl/axi_lite_sync_unit.v `
    rtl/axi_lite_foc_drive.v `
    rtl/foc_core.v `
    rtl/foc_cordic.v `
    rtl/foc_pwm3.v `
    rtl/foc_qei.v `
    rtl/adc_ad7476_dual.v `
    tb/ad7476_model.v `
    tb/pmsm_plant_model.v `
    tb/tb_foc_drive.v

vvp sim/results/foc_sim.out
