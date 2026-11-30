// ---------------------------------------------------------------------------
// axi_lite_conv_ctrl_slave.v
//
// AXI4-Lite slave: digital controller for a synchronous DC-DC buck
// converter. Register map in rtl/conv_ctrl_defines.vh (only address bits
// [6:2] are decoded, so it can sit at any 128-byte-aligned base).
//
//              +-------------------- AXI4-Lite registers --------------------+
//   AXI4-Lite  |  CTRL PERIOD DEADTIME VREF KP KI DUTY_MAX DUTY_MAN ...       |
//   ---------->|                                                              |
//              |   adc_data/valid    +-------------+  duty   +----------+     |--> pwm_h
//   ---------->|-------------------->| conv_pi_ctrl|-------->| conv_pwm |     |--> pwm_l
//              |                     +-------------+         +----------+     |--> adc_trig
//   ocp_n ---->|  protection: OVP (vmeas > OVP_LIMIT), OCP (ocp_n low),       |
//              |  ADC timeout (no sample for N periods)  -> latched, PWM off  |
//              +--------------------------------------------------------------+
//
// Protection is fully in hardware -- it does not depend on software
// polling. Any fault immediately turns both switches off, clears the PI
// state and is latched until software writes CTRL.FAULT_CLR. When a fault
// is cleared with EN still set, the converter restarts through a fresh
// soft-start ramp.
//
// AXI behaviour matches the other slaves in this project: independent
// write (AW/W/B) and read (AR/R) FSMs with one outstanding transaction
// each, byte-strobed writes, SLVERR on unaligned accesses, and writes to
// read-only registers silently ignored (OKAY, no side effect).
// ---------------------------------------------------------------------------
`include "axi_lite_defines.vh"
`include "conv_ctrl_defines.vh"

module axi_lite_conv_ctrl_slave (
    input  wire        clk,
    input  wire        rst_n,

    // ------------------------- AXI4-Lite slave port ------------------------
    input  wire [31:0] s_axi_awaddr,
    input  wire        s_axi_awvalid,
    output reg         s_axi_awready,

    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire        s_axi_wvalid,
    output reg         s_axi_wready,

    output reg  [1:0]  s_axi_bresp,
    output reg         s_axi_bvalid,
    input  wire        s_axi_bready,

    input  wire [31:0] s_axi_araddr,
    input  wire        s_axi_arvalid,
    output reg         s_axi_arready,

    output reg  [31:0] s_axi_rdata,
    output reg  [1:0]  s_axi_rresp,
    output reg         s_axi_rvalid,
    input  wire        s_axi_rready,

    // ------------------------- converter interface ------------------------
    input  wire [11:0] adc_data,      // output-voltage sample (ADC codes)
    input  wire        adc_valid,     // 1-cycle strobe per sample
    output wire        adc_trig,      // request a conversion (mid on-time)
    input  wire        ocp_n,         // active-low over-current comparator (async)

    output wire        pwm_h,
    output wire        pwm_l,

    output wire [7:0]  status_o,      // STATUS register, for LEDs / debug
    output wire [11:0] vmeas_o,

    // ------------------------- fieldbus sync hooks ------------------------
    // (tie period_trim / ext_fault / vref_ext to 0 when no sync unit is used)
    input  wire signed [1:0] period_trim, // PWM phase-lock trim from the sync unit
    input  wire        ext_fault,     // latched as STATUS.EXT, stops the converter
    input  wire [11:0] vref_ext,      // reference used when CTRL.VREF_SRC = 1
    output wire        period_start_o,
    output wire [15:0] duty_o
);

    // ======================================================================
    // Registers
    // ======================================================================
    reg        ctrl_en, ctrl_cl, ctrl_vref_src;
    reg [15:0] r_period;
    reg [7:0]  r_deadtime;
    reg [11:0] r_vref;
    reg [15:0] r_kp, r_ki;
    reg [15:0] r_duty_max, r_duty_man;
    reg [11:0] r_ramp_step;
    reg [11:0] r_ovp_limit;
    reg [15:0] r_ff_gain;

    reg [11:0] vmeas;
    reg [31:0] sample_cnt;
    reg        fault_clr;                 // 1-cycle pulse from CTRL write

    reg        ovp_fault, ocp_fault, adc_to_fault, ext_fault_l;
    wire       any_fault = ovp_fault | ocp_fault | adc_to_fault | ext_fault_l;
    wire [11:0] vref_sel = ctrl_vref_src ? vref_ext : r_vref;
    wire       run       = ctrl_en & ~any_fault;

    wire [15:0] pi_duty, pwm_duty_applied;
    wire [11:0] vref_active;
    wire        ss_done, startup_done, duty_sat;
    wire        period_start;

    // Low side switches only once the (pre-bias safe) soft-start is done,
    // or always in open-loop bring-up mode.
    wire        sync_en = startup_done | ~ctrl_cl;

    wire [31:0] status_word = {24'd0,
                               ext_fault_l,    // [7]
                               sync_en & run,  // [6]
                               duty_sat,       // [5]
                               ss_done & run,  // [4]
                               adc_to_fault,   // [3]
                               ocp_fault,      // [2]
                               ovp_fault,      // [1]
                               run};           // [0]

    assign status_o = status_word[7:0];
    assign vmeas_o  = vmeas;
    assign period_start_o = period_start;
    assign duty_o   = pwm_duty_applied;

    // ======================================================================
    // Datapath: PI controller + PWM
    // ======================================================================
    conv_pi_ctrl #(.FRAC(`CONV_GAIN_FRAC)) u_pi (
        .clk          (clk),
        .rst_n        (rst_n),
        .run          (run),
        .closed_loop  (ctrl_cl),
        .sample_valid (adc_valid & run),
        .tick         (period_start),
        .vmeas        (adc_data),
        .vref_target  (vref_sel),
        .ramp_step    (r_ramp_step),
        .kp           (r_kp),
        .ki           (r_ki),
        .duty_max     (r_duty_max),
        .duty_manual  (r_duty_man),
        .ff_gain      (r_ff_gain),
        .deadtime     (r_deadtime),
        .duty         (pi_duty),
        .vref_active  (vref_active),
        .ss_done      (ss_done),
        .startup_done (startup_done),
        .saturated    (duty_sat)
    );

    conv_pwm u_pwm (
        .clk          (clk),
        .rst_n        (rst_n),
        .en           (run),
        .period       (r_period),
        .duty         (pi_duty),
        .deadtime     (r_deadtime),
        .sync_en      (sync_en),
        .period_trim  (period_trim),
        .pwm_h        (pwm_h),
        .pwm_l        (pwm_l),
        .adc_trig     (adc_trig),
        .period_start (period_start),
        .duty_applied (pwm_duty_applied)
    );

    // ======================================================================
    // Protection (hardware, latched)
    // ======================================================================
    reg [1:0] ocp_sync;
    reg [3:0] periods_since_sample;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ocp_sync             <= 2'b11;
            ovp_fault            <= 1'b0;
            ocp_fault            <= 1'b0;
            adc_to_fault         <= 1'b0;
            ext_fault_l          <= 1'b0;
            vmeas                <= 12'd0;
            sample_cnt           <= 32'd0;
            periods_since_sample <= 4'd0;
        end else begin
            ocp_sync <= {ocp_sync[0], ocp_n};

            if (adc_valid) begin
                vmeas      <= adc_data;
                sample_cnt <= sample_cnt + 32'd1;
            end

            // ADC watchdog: only meaningful while the loop depends on it
            if (!run || !ctrl_cl || adc_valid)
                periods_since_sample <= 4'd0;
            else if (period_start && periods_since_sample != 4'hF)
                periods_since_sample <= periods_since_sample + 4'd1;

            if (fault_clr) begin
                // A fault whose cause is still present stays latched (OCP
                // is level-checked here; OVP / timeout re-trip on the next
                // bad sample / timeout window).
                ovp_fault    <= 1'b0;
                ocp_fault    <= ~ocp_sync[1];
                adc_to_fault <= 1'b0;
                ext_fault_l  <= ext_fault;   // stays latched while still asserted
            end else begin
                if (adc_valid && (adc_data > r_ovp_limit))
                    ovp_fault <= 1'b1;
                if (!ocp_sync[1])
                    ocp_fault <= 1'b1;
                if (periods_since_sample >= `CONV_ADC_TIMEOUT_PERIODS)
                    adc_to_fault <= 1'b1;
                if (ext_fault)
                    ext_fault_l <= 1'b1;
            end
        end
    end

    // ======================================================================
    // AXI4-Lite write path
    // ======================================================================
    localparam W_IDLE = 1'b0, W_RESP = 1'b1;
    reg        wstate;
    reg [31:0] aw_addr_r, w_data_r;
    reg [3:0]  w_strb_r;
    reg        aw_done_r, w_done_r;

    wire aw_hs = s_axi_awvalid && s_axi_awready;
    wire w_hs  = s_axi_wvalid  && s_axi_wready;
    wire write_commit = (wstate == W_IDLE) && (aw_done_r || aw_hs) && (w_done_r || w_hs);

    wire [31:0] eff_awaddr = aw_hs ? s_axi_awaddr : aw_addr_r;
    wire [31:0] eff_wdata  = w_hs  ? s_axi_wdata  : w_data_r;
    wire [3:0]  eff_wstrb  = w_hs  ? s_axi_wstrb  : w_strb_r;
    wire [7:0]  w_off      = {1'b0, eff_awaddr[6:2], 2'b00};

    // Byte-strobe merge of new data into an existing register value
    function [31:0] strb_merge;
        input [31:0] old_val;
        input [31:0] new_val;
        input [3:0]  strb;
        begin
            strb_merge[7:0]   = strb[0] ? new_val[7:0]   : old_val[7:0];
            strb_merge[15:8]  = strb[1] ? new_val[15:8]  : old_val[15:8];
            strb_merge[23:16] = strb[2] ? new_val[23:16] : old_val[23:16];
            strb_merge[31:24] = strb[3] ? new_val[31:24] : old_val[31:24];
        end
    endfunction

    reg [31:0] wr_old;
    always @* begin
        case (w_off)
            `CONV_REG_CTRL:      wr_old = {28'd0, ctrl_vref_src, 1'b0, ctrl_cl, ctrl_en};
            `CONV_REG_PERIOD:    wr_old = {16'd0, r_period};
            `CONV_REG_DEADTIME:  wr_old = {24'd0, r_deadtime};
            `CONV_REG_VREF:      wr_old = {20'd0, r_vref};
            `CONV_REG_KP:        wr_old = {16'd0, r_kp};
            `CONV_REG_KI:        wr_old = {16'd0, r_ki};
            `CONV_REG_DUTY_MAX:  wr_old = {16'd0, r_duty_max};
            `CONV_REG_DUTY_MAN:  wr_old = {16'd0, r_duty_man};
            `CONV_REG_RAMP_STEP: wr_old = {20'd0, r_ramp_step};
            `CONV_REG_OVP_LIMIT: wr_old = {20'd0, r_ovp_limit};
            `CONV_REG_FF_GAIN:   wr_old = {16'd0, r_ff_gain};
            default:             wr_old = 32'd0;
        endcase
    end
    wire [31:0] wr_val = strb_merge(wr_old, eff_wdata, eff_wstrb);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wstate       <= W_IDLE;
            aw_done_r    <= 1'b0;
            w_done_r     <= 1'b0;
            aw_addr_r    <= 32'h0;
            w_data_r     <= 32'h0;
            w_strb_r     <= 4'h0;
            s_axi_bvalid <= 1'b0;
            s_axi_bresp  <= `AXI_RESP_OKAY;
            fault_clr    <= 1'b0;
            // Safe reset defaults: disabled, and DUTY_MAX = 0 so the stage
            // cannot deliver energy until software sets a duty limit.
            // OVP_LIMIT resets to full scale -- program it before enabling.
            ctrl_en      <= 1'b0;
            ctrl_cl      <= 1'b0;
            ctrl_vref_src <= 1'b0;
            r_period     <= 16'd1000;  // 100 kHz at 100 MHz
            r_deadtime   <= 8'd10;     // 100 ns
            r_vref       <= 12'd0;
            r_kp         <= 16'd0;
            r_ki         <= 16'd0;
            r_duty_max   <= 16'd0;
            r_duty_man   <= 16'd0;
            r_ramp_step  <= 12'd1;
            r_ovp_limit  <= 12'hFFF;
            r_ff_gain    <= 16'd0;
        end else begin
            fault_clr <= 1'b0;

            case (wstate)
                W_IDLE: begin
                    if (aw_hs) begin
                        aw_done_r <= 1'b1;
                        aw_addr_r <= s_axi_awaddr;
                    end
                    if (w_hs) begin
                        w_done_r <= 1'b1;
                        w_data_r <= s_axi_wdata;
                        w_strb_r <= s_axi_wstrb;
                    end

                    if (write_commit) begin
                        wstate       <= W_RESP;
                        s_axi_bvalid <= 1'b1;
                        if (|eff_awaddr[1:0]) begin
                            s_axi_bresp <= `AXI_RESP_SLVERR;
                        end else begin
                            s_axi_bresp <= `AXI_RESP_OKAY;
                            case (w_off)
                                `CONV_REG_CTRL: begin
                                    ctrl_en <= wr_val[`CONV_CTRL_EN];
                                    ctrl_cl <= wr_val[`CONV_CTRL_CL];
                                    ctrl_vref_src <= wr_val[`CONV_CTRL_VREF_SRC];
                                    // FAULT_CLR is write-1-to-pulse; only
                                    // honoured if byte 0 is actually written
                                    fault_clr <= eff_wstrb[0] & eff_wdata[`CONV_CTRL_FCLR];
                                end
                                `CONV_REG_PERIOD:    r_period    <= wr_val[15:0];
                                `CONV_REG_DEADTIME:  r_deadtime  <= wr_val[7:0];
                                `CONV_REG_VREF:      r_vref      <= wr_val[11:0];
                                `CONV_REG_KP:        r_kp        <= wr_val[15:0];
                                `CONV_REG_KI:        r_ki        <= wr_val[15:0];
                                `CONV_REG_DUTY_MAX:  r_duty_max  <= wr_val[15:0];
                                `CONV_REG_DUTY_MAN:  r_duty_man  <= wr_val[15:0];
                                `CONV_REG_RAMP_STEP: r_ramp_step <= wr_val[11:0];
                                `CONV_REG_OVP_LIMIT: r_ovp_limit <= wr_val[11:0];
                                `CONV_REG_FF_GAIN:   r_ff_gain   <= wr_val[15:0];
                                default: ; // read-only registers: ignored, still OKAY
                            endcase
                        end
                    end
                end
                W_RESP: begin
                    if (s_axi_bvalid && s_axi_bready) begin
                        s_axi_bvalid <= 1'b0;
                        wstate       <= W_IDLE;
                        aw_done_r    <= 1'b0;
                        w_done_r     <= 1'b0;
                    end
                end
            endcase
        end
    end

    always @* begin
        s_axi_awready = (wstate == W_IDLE) && !aw_done_r;
        s_axi_wready  = (wstate == W_IDLE) && !w_done_r;
    end

    // ======================================================================
    // AXI4-Lite read path
    // ======================================================================
    localparam R_IDLE = 1'b0, R_DATA = 1'b1;
    reg rstate;

    reg [31:0] rd_val;
    always @* begin
        case ({1'b0, s_axi_araddr[6:2], 2'b00})
            `CONV_REG_CTRL:      rd_val = {28'd0, ctrl_vref_src, 1'b0, ctrl_cl, ctrl_en};
            `CONV_REG_STATUS:    rd_val = status_word;
            `CONV_REG_PERIOD:    rd_val = {16'd0, r_period};
            `CONV_REG_DEADTIME:  rd_val = {24'd0, r_deadtime};
            `CONV_REG_VREF:      rd_val = {20'd0, r_vref};
            `CONV_REG_KP:        rd_val = {16'd0, r_kp};
            `CONV_REG_KI:        rd_val = {16'd0, r_ki};
            `CONV_REG_DUTY_MAX:  rd_val = {16'd0, r_duty_max};
            `CONV_REG_DUTY_MAN:  rd_val = {16'd0, r_duty_man};
            `CONV_REG_RAMP_STEP: rd_val = {20'd0, r_ramp_step};
            `CONV_REG_OVP_LIMIT: rd_val = {20'd0, r_ovp_limit};
            `CONV_REG_VMEAS:     rd_val = {20'd0, vmeas};
            `CONV_REG_DUTY:      rd_val = {16'd0, pwm_duty_applied};
            `CONV_REG_VREF_ACT:  rd_val = {20'd0, vref_active};
            `CONV_REG_SAMPLES:   rd_val = sample_cnt;
            `CONV_REG_ID:        rd_val = `CONV_ID_VALUE;
            `CONV_REG_FF_GAIN:   rd_val = {16'd0, r_ff_gain};
            default:             rd_val = 32'd0;
        endcase
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rstate       <= R_IDLE;
            s_axi_rvalid <= 1'b0;
            s_axi_rdata  <= 32'h0;
            s_axi_rresp  <= `AXI_RESP_OKAY;
        end else begin
            case (rstate)
                R_IDLE: begin
                    if (s_axi_arvalid && s_axi_arready) begin
                        rstate       <= R_DATA;
                        s_axi_rvalid <= 1'b1;
                        if (|s_axi_araddr[1:0]) begin
                            s_axi_rresp <= `AXI_RESP_SLVERR;
                            s_axi_rdata <= 32'h0;
                        end else begin
                            s_axi_rresp <= `AXI_RESP_OKAY;
                            s_axi_rdata <= rd_val;
                        end
                    end
                end
                R_DATA: begin
                    if (s_axi_rvalid && s_axi_rready) begin
                        s_axi_rvalid <= 1'b0;
                        rstate       <= R_IDLE;
                    end
                end
            endcase
        end
    end

    always @* begin
        s_axi_arready = (rstate == R_IDLE);
    end

endmodule
