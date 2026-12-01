# ---------------------------------------------------------------------------
# zybo_motion_bd.tcl
#
# Builds the Zynq motion-node design for a Digilent Zybo Z7:
#
#   PS7 (ARM Cortex-A9, FreeRTOS)
#     FCLK_CLK0 100 MHz ---------------------------------> PL clock
#     M_AXI_GP0 --> SmartConnect --> zynq_motion_pl/S_AXI_SYNC  @ 0x43C0_0000
#                                \-> zynq_motion_pl/S_AXI_FOC   @ 0x43C1_0000
#     IRQ_F2P[0] <-- zynq_motion_pl/irq   (sync-unit cycle IRQ, GIC ID 61)
#     IRQ_F2P[1] <-- lan9252_irq          (EtherCAT ESC IRQ,   GIC ID 62)
#     SPI0 via EMIO --> LAN9252 (Pmod JC)
#   zynq_motion_pl (rtl/zynq_motion_pl.v, module reference):
#     sync unit + FOC drive + dual current ADC; gates on JE, ADC on JD.
#
# Usage (Vivado 2020.2 or later, Digilent board files installed):
#   vivado -mode batch -source vivado/zybo_motion_bd.tcl -tclargs z7-20
#   vivado -mode batch -source vivado/zybo_motion_bd.tcl -tclargs z7-10 build
# Second argument "build" also runs synthesis, implementation, bitstream and
# exports vivado/build/zybo_motion.xsa for Vitis (FreeRTOS BSP).
#
# NOTE: written without access to Vivado -- not yet run. The most likely
# places to need a touch-up for your Vivado version are the PS7 CONFIG names
# and the address-segment names (pl/S_AXI_*/reg0).
# ---------------------------------------------------------------------------
set variant [expr {$argc > 0 ? [lindex $argv 0] : "z7-20"}]
set do_build [expr {$argc > 1 && [lindex $argv 1] eq "build"}]

switch -- $variant {
    z7-20   { set part xc7z020clg400-1; set board_pat "*zybo-z7-20*" }
    z7-10   { set part xc7z010clg400-1; set board_pat "*zybo-z7-10*" }
    default { puts "ERROR: variant must be z7-20 or z7-10"; exit 1 }
}

set root  [file normalize [file join [file dirname [info script]] ..]]
set build [file join $root vivado build]

create_project zybo_motion $build -part $part -force

set board [lindex [lsort [get_board_parts -quiet $board_pat]] end]
if {$board eq ""} {
    puts "ERROR: Digilent Zybo Z7 board files not found."
    puts "       Install them from https://github.com/Digilent/vivado-boards (PS7 DDR/MIO presets come from them)."
    exit 1
}
set_property board_part $board [current_project]

# ---------------- sources -----------------------------------------------------
add_files -norecurse [glob [file join $root rtl *.v]]
add_files -norecurse [glob [file join $root rtl *.vh]]
foreach vh [get_files *.vh] { set_property file_type {Verilog Header} $vh }
set_property include_dirs [file join $root rtl] [current_fileset]
add_files -fileset constrs_1 -norecurse [file join $root constraints zybo_z7_motion.xdc]
update_compile_order -fileset sources_1

# ---------------- block design ------------------------------------------------
create_bd_design motion

create_bd_cell -type ip -vlnv xilinx.com:ip:processing_system7:5.5 ps7
apply_bd_automation -rule xilinx.com:bd_rule:processing_system7 \
    -config {make_external "FIXED_IO, DDR" apply_board_preset "1" Master "Disable" Slave "Disable"} \
    [get_bd_cells ps7]
set_property -dict [list \
    CONFIG.PCW_FPGA0_PERIPHERAL_FREQMHZ {100} \
    CONFIG.PCW_USE_M_AXI_GP0 {1} \
    CONFIG.PCW_USE_FABRIC_INTERRUPT {1} \
    CONFIG.PCW_IRQ_F2P_INTR {1} \
    CONFIG.PCW_SPI0_PERIPHERAL_ENABLE {1} \
    CONFIG.PCW_SPI0_SPI0_IO {EMIO} \
    CONFIG.PCW_SPI_PERIPHERAL_FREQMHZ {166.666666} \
] [get_bd_cells ps7]

create_bd_cell -type module -reference zynq_motion_pl pl

create_bd_cell -type ip -vlnv xilinx.com:ip:smartconnect:1.0 sc
set_property -dict [list CONFIG.NUM_SI {1} CONFIG.NUM_MI {2}] [get_bd_cells sc]

create_bd_cell -type ip -vlnv xilinx.com:ip:proc_sys_reset:5.0 rst

create_bd_cell -type ip -vlnv xilinx.com:ip:xlconcat:2.1 irq_cat
set_property CONFIG.NUM_PORTS {2} [get_bd_cells irq_cat]

create_bd_cell -type ip -vlnv xilinx.com:ip:xlconstant:1.1 one
set_property -dict [list CONFIG.CONST_WIDTH {1} CONFIG.CONST_VAL {1}] [get_bd_cells one]

# clocks and resets
connect_bd_net [get_bd_pins ps7/FCLK_CLK0] \
    [get_bd_pins ps7/M_AXI_GP0_ACLK] [get_bd_pins sc/aclk] [get_bd_pins pl/clk] [get_bd_pins rst/slowest_sync_clk]
connect_bd_net [get_bd_pins ps7/FCLK_RESET0_N] [get_bd_pins rst/ext_reset_in]
connect_bd_net [get_bd_pins rst/peripheral_aresetn] [get_bd_pins sc/aresetn] [get_bd_pins pl/rst_n]

# AXI
connect_bd_intf_net [get_bd_intf_pins ps7/M_AXI_GP0] [get_bd_intf_pins sc/S00_AXI]
connect_bd_intf_net [get_bd_intf_pins sc/M00_AXI]    [get_bd_intf_pins pl/S_AXI_SYNC]
connect_bd_intf_net [get_bd_intf_pins sc/M01_AXI]    [get_bd_intf_pins pl/S_AXI_FOC]

# interrupts: IRQ_F2P[0] = sync unit, IRQ_F2P[1] = LAN9252
create_bd_port -dir I -type intr lan9252_irq
set_property CONFIG.SENSITIVITY LEVEL_HIGH [get_bd_ports lan9252_irq]
connect_bd_net [get_bd_pins pl/irq]       [get_bd_pins irq_cat/In0]
connect_bd_net [get_bd_ports lan9252_irq] [get_bd_pins irq_cat/In1]
connect_bd_net [get_bd_pins irq_cat/dout] [get_bd_pins ps7/IRQ_F2P]

# SPI0 over EMIO to the LAN9252 (master: SS_I must be held high)
foreach {pin port} {SPI0_SCLK_O spi0_sclk SPI0_MOSI_O spi0_mosi SPI0_SS_O spi0_ss_n SPI0_MISO_I spi0_miso} {
    make_bd_pins_external [get_bd_pins ps7/$pin]
    set_property name $port [get_bd_ports ${pin}_0]
}
connect_bd_net [get_bd_pins one/dout] [get_bd_pins ps7/SPI0_SS_I]

# PL board I/O: external ports named exactly as in the RTL
foreach pin {sync0 ah al bh bl ch cl adc_cs_n adc_sclk adc_miso0 adc_miso1 enc_a enc_b led} {
    make_bd_pins_external [get_bd_pins pl/$pin]
    set_property name $pin [get_bd_ports ${pin}_0]
}

# address map (the C side uses the same values: sw/motion_node/example_app_zynq.c)
assign_bd_address -offset 0x43C00000 -range 64K -target_address_space [get_bd_addr_spaces ps7/Data] \
    [get_bd_addr_segs pl/S_AXI_SYNC/reg0] -force
assign_bd_address -offset 0x43C10000 -range 64K -target_address_space [get_bd_addr_spaces ps7/Data] \
    [get_bd_addr_segs pl/S_AXI_FOC/reg0] -force

validate_bd_design
save_bd_design

make_wrapper -files [get_files motion.bd] -top
add_files -norecurse [file join $build zybo_motion.gen sources_1 bd motion hdl motion_wrapper.v]
set_property top motion_wrapper [current_fileset]
update_compile_order -fileset sources_1

if {$do_build} {
    launch_runs impl_1 -to_step write_bitstream -jobs 4
    wait_on_run impl_1
    open_run impl_1
    report_timing_summary -file [file join $build timing_summary.rpt]
    report_utilization    -file [file join $build utilization.rpt]
    write_hw_platform -fixed -include_bit -force -file [file join $build zybo_motion.xsa]
    puts "Exported [file join $build zybo_motion.xsa]"
}
