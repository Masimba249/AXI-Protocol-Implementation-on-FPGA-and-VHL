# ---------------------------------------------------------------------------
# zybo_z7_motion.xdc
#
# EXAMPLE pin mapping for the Zynq motion node (vivado/zybo_motion_bd.tcl) on
# a Digilent Zybo Z7-10 / Z7-20. Uses only Pmods JC, JD, JE (present on both
# variants). Pins follow Digilent's Zybo-Z7-Master.xdc -- verify every pin
# against it, and against your gate driver / sensor wiring, before building.
#
#   JE  1..6  : ah al bh bl ch cl  (3-phase gate driver, active high)
#   JE  9,10  : enc_a enc_b        (3.3 V encoder signals)
#   JD  1..4  : Pmod AD1 -- CS, D0 (phase A current), D1 (phase B current), SCLK
#   JC  1..4  : LAN9252 SPI -- CS, MOSI, MISO, SCLK (PS SPI0 via EMIO)
#   JC  7,8   : LAN9252 SYNC0, IRQ
#   LD0..LD3  : drive running, PWM locked to SYNC0, drive fault, sync fault
#
# The PL clock comes from the PS (FCLK_CLK0), so no clock pin is needed here.
# ---------------------------------------------------------------------------

# ---- gate driver (Pmod JE top row + JE7/8) ----
set_property PACKAGE_PIN V12 [get_ports ah]
set_property PACKAGE_PIN W16 [get_ports al]
set_property PACKAGE_PIN J15 [get_ports bh]
set_property PACKAGE_PIN H15 [get_ports bl]
set_property PACKAGE_PIN V13 [get_ports ch]
set_property PACKAGE_PIN U17 [get_ports cl]
set_property IOSTANDARD LVCMOS33 [get_ports {ah al bh bl ch cl}]
set_property DRIVE 8 [get_ports {ah al bh bl ch cl}]
set_property SLEW FAST [get_ports {ah al bh bl ch cl}]
# Gates must be LOW (off) while the FPGA is unconfigured / in reset: use gate
# drivers with input pull-downs; the FPGA pins are pulled down here as well.
set_property PULLDOWN true [get_ports {ah al bh bl ch cl}]

# ---- encoder (JE9/10) ----
set_property PACKAGE_PIN T17 [get_ports enc_a]
set_property PACKAGE_PIN Y17 [get_ports enc_b]
set_property IOSTANDARD LVCMOS33 [get_ports {enc_a enc_b}]
set_property PULLUP true [get_ports {enc_a enc_b}]

# ---- Pmod AD1 on JD (two AD7476A, simultaneous sampling) ----
set_property PACKAGE_PIN T14 [get_ports adc_cs_n]
set_property PACKAGE_PIN T15 [get_ports adc_miso0]
set_property PACKAGE_PIN P14 [get_ports adc_miso1]
set_property PACKAGE_PIN R14 [get_ports adc_sclk]
set_property IOSTANDARD LVCMOS33 [get_ports {adc_cs_n adc_miso0 adc_miso1 adc_sclk}]
set_property PULLDOWN true [get_ports {adc_miso0 adc_miso1}]

# ---- LAN9252 on JC ----
set_property PACKAGE_PIN V15 [get_ports spi0_ss_n]
set_property PACKAGE_PIN W15 [get_ports spi0_mosi]
set_property PACKAGE_PIN T11 [get_ports spi0_miso]
set_property PACKAGE_PIN T10 [get_ports spi0_sclk]
set_property PACKAGE_PIN W14 [get_ports sync0]
set_property PACKAGE_PIN Y14 [get_ports lan9252_irq]
set_property IOSTANDARD LVCMOS33 [get_ports {spi0_ss_n spi0_mosi spi0_miso spi0_sclk sync0 lan9252_irq}]

# ---- LEDs ----
set_property PACKAGE_PIN M14 [get_ports {led[0]}]
set_property PACKAGE_PIN M15 [get_ports {led[1]}]
set_property PACKAGE_PIN G14 [get_ports {led[2]}]
set_property PACKAGE_PIN D18 [get_ports {led[3]}]
set_property IOSTANDARD LVCMOS33 [get_ports {led[*]}]

# ---- timing ----
# All slow board inputs are synchronized in RTL (2-FF): SYNC0, encoder, ADC
# MISO, LAN9252 IRQ (to the GIC). Outputs are registered in the fabric.
set_false_path -from [get_ports {sync0 enc_a enc_b adc_miso0 adc_miso1 lan9252_irq}]
set_false_path -to   [get_ports {ah al bh bl ch cl adc_cs_n adc_sclk led[*]}]
