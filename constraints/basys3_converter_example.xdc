# ---------------------------------------------------------------------------
# basys3_converter_example.xdc
#
# EXAMPLE / UNOFFICIAL pin mapping for rtl/fpga_converter_top.v on a Digilent
# Basys 3 (Xilinx Artix-7 XC7A35T). Verify every pin against your board's
# official reference .xdc and your power-stage wiring before building.
#
#   Pmod JA (top row)  : Pmod AD1 -- JA1 = CS, JA2 = D0 (channel 0), JA4 = SCLK
#   Pmod JB (top row)  : JB1 = pwm_h, JB2 = pwm_l, JB3 = ocp_n
#   btnC = rst, btnU = btn_set, btnD = btn_clr
#   sw[15] = ARM, sw[11:0] = VREF code, led[15:0] = status / vmeas bar
# ---------------------------------------------------------------------------

# Clock: 100 MHz onboard oscillator
set_property PACKAGE_PIN W5 [get_ports clk]
set_property IOSTANDARD LVCMOS33 [get_ports clk]
create_clock -period 10.000 -name sys_clk_pin -waveform {0.000 5.000} -add [get_ports clk]

# Buttons
set_property PACKAGE_PIN U18 [get_ports rst]
set_property PACKAGE_PIN T18 [get_ports btn_set]
set_property PACKAGE_PIN U17 [get_ports btn_clr]
set_property IOSTANDARD LVCMOS33 [get_ports {rst btn_set btn_clr}]

# Switches sw[15:0]
set_property PACKAGE_PIN V17 [get_ports {sw[0]}]
set_property PACKAGE_PIN V16 [get_ports {sw[1]}]
set_property PACKAGE_PIN W16 [get_ports {sw[2]}]
set_property PACKAGE_PIN W17 [get_ports {sw[3]}]
set_property PACKAGE_PIN W15 [get_ports {sw[4]}]
set_property PACKAGE_PIN V15 [get_ports {sw[5]}]
set_property PACKAGE_PIN W14 [get_ports {sw[6]}]
set_property PACKAGE_PIN W13 [get_ports {sw[7]}]
set_property PACKAGE_PIN V2  [get_ports {sw[8]}]
set_property PACKAGE_PIN T3  [get_ports {sw[9]}]
set_property PACKAGE_PIN T2  [get_ports {sw[10]}]
set_property PACKAGE_PIN R3  [get_ports {sw[11]}]
set_property PACKAGE_PIN W2  [get_ports {sw[12]}]
set_property PACKAGE_PIN U1  [get_ports {sw[13]}]
set_property PACKAGE_PIN T1  [get_ports {sw[14]}]
set_property PACKAGE_PIN R2  [get_ports {sw[15]}]
set_property IOSTANDARD LVCMOS33 [get_ports {sw[*]}]

# LEDs led[15:0]
set_property PACKAGE_PIN U16 [get_ports {led[0]}]
set_property PACKAGE_PIN E19 [get_ports {led[1]}]
set_property PACKAGE_PIN U19 [get_ports {led[2]}]
set_property PACKAGE_PIN V19 [get_ports {led[3]}]
set_property PACKAGE_PIN W18 [get_ports {led[4]}]
set_property PACKAGE_PIN U15 [get_ports {led[5]}]
set_property PACKAGE_PIN U14 [get_ports {led[6]}]
set_property PACKAGE_PIN V14 [get_ports {led[7]}]
set_property PACKAGE_PIN V13 [get_ports {led[8]}]
set_property PACKAGE_PIN V3  [get_ports {led[9]}]
set_property PACKAGE_PIN W3  [get_ports {led[10]}]
set_property PACKAGE_PIN U3  [get_ports {led[11]}]
set_property PACKAGE_PIN P3  [get_ports {led[12]}]
set_property PACKAGE_PIN N3  [get_ports {led[13]}]
set_property PACKAGE_PIN P1  [get_ports {led[14]}]
set_property PACKAGE_PIN L1  [get_ports {led[15]}]
set_property IOSTANDARD LVCMOS33 [get_ports {led[*]}]

# Pmod JA: Pmod AD1 (AD7476A)
set_property PACKAGE_PIN J1 [get_ports adc_cs_n]
set_property PACKAGE_PIN L2 [get_ports adc_miso]
set_property PACKAGE_PIN G2 [get_ports adc_sclk]
set_property IOSTANDARD LVCMOS33 [get_ports {adc_cs_n adc_miso adc_sclk}]
set_property PULLDOWN true [get_ports adc_miso]

# Pmod JB: gate-driver commands + over-current comparator
set_property PACKAGE_PIN A14 [get_ports pwm_h]
set_property PACKAGE_PIN A16 [get_ports pwm_l]
set_property PACKAGE_PIN B15 [get_ports ocp_n]
set_property IOSTANDARD LVCMOS33 [get_ports {pwm_h pwm_l ocp_n}]
set_property DRIVE 8 [get_ports {pwm_h pwm_l}]
set_property SLEW FAST [get_ports {pwm_h pwm_l}]
# Fail-safe: an unconnected ocp_n reads low = over-current fault
set_property PULLDOWN true [get_ports ocp_n]

# Asynchronous inputs are synchronized in RTL
set_false_path -from [get_ports {rst btn_set btn_clr sw[*] ocp_n adc_miso}]
