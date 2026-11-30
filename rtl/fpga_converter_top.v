// ---------------------------------------------------------------------------
// fpga_converter_top.v
//
// FPGA top level for the DC-DC buck converter controller.
//
//   conv_init_seq --cmd--> axi_lite_master_bfm --AXI4-Lite--> axi_lite_conv_ctrl_slave
//                                                                 |  ^         |
//                                                          adc_trig  adc_data  pwm_h / pwm_l
//                                                                 v  |         v
//                                                           conv_adc_ad7476  gate driver
//                                                             (SPI, Pmod AD1)
//
// Board controls (Basys 3 mapping in constraints/basys3_converter_example.xdc):
//   sw[15]     ARM: 1 = enable converter (soft-starts), 0 = stop switching.
//              Also gates the PWM pins directly in hardware, independent of
//              the AXI path, as an extra safety interlock.
//   sw[11:0]   new VREF value (ADC codes), applied on btn_set
//   btn_set    write sw[11:0] -> VREF
//   btn_clr    clear latched faults (restarts with a soft-start if armed)
//   rst        reset everything (gates off)
//
//   led[0]     running          led[4]  soft-start done
//   led[1]     OVP fault        led[5]  duty saturated
//   led[2]     OCP fault        led[6]  init sequence done
//   led[3]     ADC timeout      led[15:7] vmeas[11:3] (output-voltage bar)
//
// Power-stage interface:
//   pwm_h / pwm_l  gate commands for a half-bridge driver (active high)
//   ocp_n          active-low over-current comparator output. Fail-safe:
//                  the pin has a pull-down in the XDC, so if nothing is
//                  connected the controller sees a permanent OCP fault and
//                  will not switch. Tie it high (3V3) only for bench tests
//                  without a power stage.
//   adc_*          Pmod AD1 (AD7476A) channel 0 on the output-voltage
//                  divider
//
// Reset and buttons are synchronized/debounced here (unlike fpga_top.v).
// This is still a teaching design: verify gate polarity, dead time and the
// OVP/OCP thresholds against your actual power stage before applying
// input power.
// ---------------------------------------------------------------------------
`include "axi_lite_defines.vh"
`include "conv_ctrl_defines.vh"

module fpga_converter_top #(
    parameter DEBOUNCE_CYCLES = 100_000    // 1 ms @ 100 MHz
) (
    input  wire        clk,
    input  wire        rst,          // active-high pushbutton
    input  wire        btn_set,
    input  wire        btn_clr,
    input  wire [15:0] sw,
    output wire [15:0] led,

    output wire        pwm_h,
    output wire        pwm_l,
    input  wire        ocp_n,

    output wire        adc_cs_n,
    output wire        adc_sclk,
    input  wire        adc_miso
);

    // ---------------- reset: async assert, sync de-assert -----------------
    reg [2:0] rst_sync;
    always @(posedge clk or posedge rst) begin
        if (rst) rst_sync <= 3'b000;
        else     rst_sync <= {rst_sync[1:0], 1'b1};
    end
    wire rst_n = rst_sync[2];

    // ---------------- debounced user inputs --------------------------------
    wire arm_lvl, set_rise, clr_rise;

    btn_debounce #(.STABLE_CYCLES(DEBOUNCE_CYCLES)) u_db_arm (
        .clk (clk), .rst_n (rst_n), .din (sw[15]), .level (arm_lvl), .rise (), .fall ());
    btn_debounce #(.STABLE_CYCLES(DEBOUNCE_CYCLES)) u_db_set (
        .clk (clk), .rst_n (rst_n), .din (btn_set), .level (), .rise (set_rise), .fall ());
    btn_debounce #(.STABLE_CYCLES(DEBOUNCE_CYCLES)) u_db_clr (
        .clk (clk), .rst_n (rst_n), .din (btn_clr), .level (), .rise (clr_rise), .fall ());

    // VREF switches: synchronize (only sampled on btn_set, so no debounce)
    reg [11:0] vref_sw_s1, vref_sw_s2;
    always @(posedge clk) begin
        vref_sw_s1 <= sw[11:0];
        vref_sw_s2 <= vref_sw_s1;
    end

    // ---------------- sequencer -> AXI4-Lite master ------------------------
    wire        cmd_start, cmd_rw, cmd_busy, cmd_done;
    wire [31:0] cmd_addr, cmd_wdata, cmd_rdata;
    wire [3:0]  cmd_wstrb;
    wire [1:0]  cmd_resp;
    wire        init_done;

    conv_init_seq u_seq (
        .clk (clk), .rst_n (rst_n),
        .arm (arm_lvl), .set_pulse (set_rise), .clr_pulse (clr_rise),
        .vref_in (vref_sw_s2),
        .start (cmd_start), .rw (cmd_rw), .addr (cmd_addr),
        .wdata (cmd_wdata), .wstrb (cmd_wstrb), .done (cmd_done),
        .init_done (init_done)
    );

    wire [31:0] awaddr, wdata, araddr, rdata;
    wire [3:0]  wstrb;
    wire [1:0]  bresp, rresp;
    wire awvalid, awready, wvalid, wready, bvalid, bready;
    wire arvalid, arready, rvalid, rready;

    axi_lite_master_bfm u_master (
        .clk (clk), .rst_n (rst_n),
        .start (cmd_start), .rw (cmd_rw), .addr (cmd_addr),
        .wdata (cmd_wdata), .wstrb (cmd_wstrb),
        .busy (cmd_busy), .done (cmd_done), .rdata (cmd_rdata), .resp (cmd_resp),
        .m_axi_awaddr (awaddr), .m_axi_awvalid (awvalid), .m_axi_awready (awready),
        .m_axi_wdata (wdata), .m_axi_wstrb (wstrb), .m_axi_wvalid (wvalid), .m_axi_wready (wready),
        .m_axi_bresp (bresp), .m_axi_bvalid (bvalid), .m_axi_bready (bready),
        .m_axi_araddr (araddr), .m_axi_arvalid (arvalid), .m_axi_arready (arready),
        .m_axi_rdata (rdata), .m_axi_rresp (rresp), .m_axi_rvalid (rvalid), .m_axi_rready (rready)
    );

    // ---------------- converter controller ---------------------------------
    wire        adc_trig, adc_valid;
    wire [11:0] adc_data;
    wire [7:0]  status;
    wire [11:0] vmeas;
    wire        pwm_h_i, pwm_l_i;

    axi_lite_conv_ctrl_slave u_conv (
        .clk (clk), .rst_n (rst_n),
        .s_axi_awaddr (awaddr), .s_axi_awvalid (awvalid), .s_axi_awready (awready),
        .s_axi_wdata (wdata), .s_axi_wstrb (wstrb), .s_axi_wvalid (wvalid), .s_axi_wready (wready),
        .s_axi_bresp (bresp), .s_axi_bvalid (bvalid), .s_axi_bready (bready),
        .s_axi_araddr (araddr), .s_axi_arvalid (arvalid), .s_axi_arready (arready),
        .s_axi_rdata (rdata), .s_axi_rresp (rresp), .s_axi_rvalid (rvalid), .s_axi_rready (rready),
        .adc_data (adc_data), .adc_valid (adc_valid), .adc_trig (adc_trig),
        .ocp_n (ocp_n),
        .pwm_h (pwm_h_i), .pwm_l (pwm_l_i),
        .status_o (status), .vmeas_o (vmeas),
        .period_trim (2'sb00), .ext_fault (1'b0), .vref_ext (12'd0),
        .period_start_o (), .duty_o ()
    );

    conv_adc_ad7476 #(.HALF_DIV(8)) u_adc (
        .clk (clk), .rst_n (rst_n), .trigger (adc_trig),
        .adc_cs_n (adc_cs_n), .adc_sclk (adc_sclk), .adc_miso (adc_miso),
        .data (adc_data), .valid (adc_valid), .busy ()
    );

    // ---------------- hardware interlock on the gate outputs ---------------
    // Registered so the pins are glitch-free; the arm switch can kill the
    // gates even if the AXI configuration path were misbehaving.
    reg pwm_h_q, pwm_l_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            pwm_h_q <= 1'b0;
            pwm_l_q <= 1'b0;
        end else begin
            pwm_h_q <= pwm_h_i & arm_lvl;
            pwm_l_q <= pwm_l_i & arm_lvl;
        end
    end
    assign pwm_h = pwm_h_q;
    assign pwm_l = pwm_l_q;

    assign led = {vmeas[11:3], init_done, status[5:0]};

endmodule
