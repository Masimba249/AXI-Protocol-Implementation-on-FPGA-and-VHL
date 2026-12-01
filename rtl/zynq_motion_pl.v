// ---------------------------------------------------------------------------
// zynq_motion_pl.v
//
// Programmable-logic side of the Zynq motion node (Zybo Z7): the fieldbus
// sync unit and the FOC servo drive behind two AXI4-Lite slave ports, plus
// the dual current ADC reader. Instantiated in the Vivado block design as a
// module reference (vivado/zybo_motion_bd.tcl); the X_INTERFACE attributes
// let Vivado infer the AXI4-Lite, clock, reset and interrupt interfaces.
//
//   PS (ARM + FreeRTOS) --M_AXI_GP0--> SmartConnect --> S_AXI_SYNC (sync unit)
//                                                   \--> S_AXI_FOC  (FOC drive)
//   LAN9252 SYNC0 ------------------------------------> sync0
//   sync unit irq ------------------------------------> IRQ_F2P[0] (GIC ID 61)
//
// External I/O (Pmod mapping in constraints/zybo_z7_motion.xdc):
//   gates ah..cl -> 3-phase gate driver, adc_* -> Pmod AD1 (2 x AD7476A on
//   the phase-current shunt amplifiers), enc_a/enc_b -> encoder,
//   sync0 <- LAN9252, led[3:0] status.
// ---------------------------------------------------------------------------
module zynq_motion_pl (
    (* X_INTERFACE_INFO = "xilinx.com:signal:clock:1.0 clk CLK" *)
    (* X_INTERFACE_PARAMETER = "ASSOCIATED_BUSIF S_AXI_SYNC:S_AXI_FOC, ASSOCIATED_RESET rst_n, FREQ_HZ 100000000" *)
    input  wire        clk,
    (* X_INTERFACE_INFO = "xilinx.com:signal:reset:1.0 rst_n RST" *)
    (* X_INTERFACE_PARAMETER = "POLARITY ACTIVE_LOW" *)
    input  wire        rst_n,

    // ---------------- S_AXI_SYNC ----------------
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC AWADDR" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4LITE, DATA_WIDTH 32, ADDR_WIDTH 32, FREQ_HZ 100000000" *)
    input  wire [31:0] s_axi_sync_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC AWVALID" *) input  wire        s_axi_sync_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC AWREADY" *) output wire        s_axi_sync_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC WDATA"   *) input  wire [31:0] s_axi_sync_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC WSTRB"   *) input  wire [3:0]  s_axi_sync_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC WVALID"  *) input  wire        s_axi_sync_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC WREADY"  *) output wire        s_axi_sync_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC BRESP"   *) output wire [1:0]  s_axi_sync_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC BVALID"  *) output wire        s_axi_sync_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC BREADY"  *) input  wire        s_axi_sync_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC ARADDR"  *) input  wire [31:0] s_axi_sync_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC ARVALID" *) input  wire        s_axi_sync_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC ARREADY" *) output wire        s_axi_sync_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC RDATA"   *) output wire [31:0] s_axi_sync_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC RRESP"   *) output wire [1:0]  s_axi_sync_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC RVALID"  *) output wire        s_axi_sync_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_SYNC RREADY"  *) input  wire        s_axi_sync_rready,

    // ---------------- S_AXI_FOC -----------------
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC AWADDR" *)
    (* X_INTERFACE_PARAMETER = "PROTOCOL AXI4LITE, DATA_WIDTH 32, ADDR_WIDTH 32, FREQ_HZ 100000000" *)
    input  wire [31:0] s_axi_foc_awaddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC AWVALID" *) input  wire        s_axi_foc_awvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC AWREADY" *) output wire        s_axi_foc_awready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC WDATA"   *) input  wire [31:0] s_axi_foc_wdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC WSTRB"   *) input  wire [3:0]  s_axi_foc_wstrb,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC WVALID"  *) input  wire        s_axi_foc_wvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC WREADY"  *) output wire        s_axi_foc_wready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC BRESP"   *) output wire [1:0]  s_axi_foc_bresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC BVALID"  *) output wire        s_axi_foc_bvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC BREADY"  *) input  wire        s_axi_foc_bready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC ARADDR"  *) input  wire [31:0] s_axi_foc_araddr,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC ARVALID" *) input  wire        s_axi_foc_arvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC ARREADY" *) output wire        s_axi_foc_arready,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC RDATA"   *) output wire [31:0] s_axi_foc_rdata,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC RRESP"   *) output wire [1:0]  s_axi_foc_rresp,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC RVALID"  *) output wire        s_axi_foc_rvalid,
    (* X_INTERFACE_INFO = "xilinx.com:interface:aximm:1.0 S_AXI_FOC RREADY"  *) input  wire        s_axi_foc_rready,

    // ---------------- interrupt to the PS ------
    (* X_INTERFACE_INFO = "xilinx.com:signal:interrupt:1.0 irq INTERRUPT" *)
    (* X_INTERFACE_PARAMETER = "SENSITIVITY LEVEL_HIGH" *)
    output wire        irq,

    // ---------------- board I/O ----------------
    input  wire        sync0,            // from the LAN9252 (EtherCAT DC SYNC0)
    output wire        ah, al, bh, bl, ch, cl,
    output wire        adc_cs_n,
    output wire        adc_sclk,
    input  wire        adc_miso0,
    input  wire        adc_miso1,
    input  wire        enc_a,
    input  wire        enc_b,
    output wire [3:0]  led
);

    wire [31:0] sp0, sp1, sp2, sp3, fb_pos, fb_vel, fb_iq, fb_status;
    wire        sync_fault, locked, period_start, adc_trig, adc_valid;
    wire signed [7:0] pwm_trim;
    wire [11:0] adc_a, adc_b;

    axi_lite_sync_unit u_sync (
        .clk (clk), .rst_n (rst_n),
        .s_axi_awaddr (s_axi_sync_awaddr), .s_axi_awvalid (s_axi_sync_awvalid), .s_axi_awready (s_axi_sync_awready),
        .s_axi_wdata (s_axi_sync_wdata), .s_axi_wstrb (s_axi_sync_wstrb), .s_axi_wvalid (s_axi_sync_wvalid), .s_axi_wready (s_axi_sync_wready),
        .s_axi_bresp (s_axi_sync_bresp), .s_axi_bvalid (s_axi_sync_bvalid), .s_axi_bready (s_axi_sync_bready),
        .s_axi_araddr (s_axi_sync_araddr), .s_axi_arvalid (s_axi_sync_arvalid), .s_axi_arready (s_axi_sync_arready),
        .s_axi_rdata (s_axi_sync_rdata), .s_axi_rresp (s_axi_sync_rresp), .s_axi_rvalid (s_axi_sync_rvalid), .s_axi_rready (s_axi_sync_rready),
        .sync0 (sync0),
        .fb0 (fb_pos), .fb1 (fb_vel), .fb2 (fb_iq), .fb3 (fb_status),
        .sp0 (sp0), .sp1 (sp1), .sp2 (sp2), .sp3 (sp3),
        .sp_strobe (), .sp_valid (), .irq (irq), .fault (sync_fault),
        .pwm_period (16'd5000), .pwm_period_start (period_start), .pwm_trim (pwm_trim), .locked (locked));

    axi_lite_foc_drive u_foc (
        .clk (clk), .rst_n (rst_n),
        .s_axi_awaddr (s_axi_foc_awaddr), .s_axi_awvalid (s_axi_foc_awvalid), .s_axi_awready (s_axi_foc_awready),
        .s_axi_wdata (s_axi_foc_wdata), .s_axi_wstrb (s_axi_foc_wstrb), .s_axi_wvalid (s_axi_foc_wvalid), .s_axi_wready (s_axi_foc_wready),
        .s_axi_bresp (s_axi_foc_bresp), .s_axi_bvalid (s_axi_foc_bvalid), .s_axi_bready (s_axi_foc_bready),
        .s_axi_araddr (s_axi_foc_araddr), .s_axi_arvalid (s_axi_foc_arvalid), .s_axi_arready (s_axi_foc_arready),
        .s_axi_rdata (s_axi_foc_rdata), .s_axi_rresp (s_axi_foc_rresp), .s_axi_rvalid (s_axi_foc_rvalid), .s_axi_rready (s_axi_foc_rready),
        .adc_trig (adc_trig), .adc_a (adc_a), .adc_b (adc_b), .adc_valid (adc_valid),
        .enc_a (enc_a), .enc_b (enc_b),
        .ah (ah), .al (al), .bh (bh), .bl (bl), .ch (ch), .cl (cl),
        .sp0 (sp0), .sp1 (sp1), .sp2 (sp2), .sp3 (sp3), .ext_fault (sync_fault),
        .period_trim (pwm_trim), .period_start_o (period_start),
        .pos_o (fb_pos), .vel_o (fb_vel), .iq_o (fb_iq), .status_o (fb_status));

    adc_ad7476_dual #(.HALF_DIV(8)) u_adc (
        .clk (clk), .rst_n (rst_n), .trigger (adc_trig),
        .adc_cs_n (adc_cs_n), .adc_sclk (adc_sclk), .adc_miso0 (adc_miso0), .adc_miso1 (adc_miso1),
        .data0 (adc_a), .data1 (adc_b), .valid (adc_valid), .busy ());

    // LD0 drive running, LD1 PWM locked to SYNC0, LD2 any drive fault, LD3 sync fault
    assign led = {sync_fault, |fb_status[4:1], locked, fb_status[0]};

endmodule
