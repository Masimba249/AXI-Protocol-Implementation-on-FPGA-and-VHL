# Compile and run the converter-control closed-loop testbench with Icarus Verilog.
# Run from the repository root: .\sim\run_converter_sim.ps1
$ErrorActionPreference = "Stop"
Set-Location (Join-Path $PSScriptRoot "..")

New-Item -ItemType Directory -Force -Path "sim\results" | Out-Null

iverilog -g2005 -o sim/results/converter_sim.out `
    -I rtl `
    rtl/axi_lite_master_bfm.v `
    rtl/conv_pwm.v `
    rtl/conv_pi_ctrl.v `
    rtl/conv_adc_ad7476.v `
    rtl/axi_lite_conv_ctrl_slave.v `
    tb/buck_plant_model.v `
    tb/ad7476_model.v `
    tb/tb_converter_ctrl.v

vvp sim/results/converter_sim.out

# Board-level smoke test (fpga_converter_top + init sequencer)
iverilog -g2005 -o sim/results/converter_top_sim.out `
    -I rtl `
    rtl/axi_lite_master_bfm.v `
    rtl/conv_pwm.v `
    rtl/conv_pi_ctrl.v `
    rtl/conv_adc_ad7476.v `
    rtl/axi_lite_conv_ctrl_slave.v `
    rtl/btn_debounce.v `
    rtl/conv_init_seq.v `
    rtl/fpga_converter_top.v `
    tb/buck_plant_model.v `
    tb/ad7476_model.v `
    tb/tb_fpga_converter_top.v

vvp sim/results/converter_top_sim.out
