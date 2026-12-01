// ---------------------------------------------------------------------------
// axi_lite_foc_drive.v
//
// AXI4-Lite slave: field-oriented-control servo drive for a 3-phase PMSM /
// BLDC motor with incremental encoder. Register map: rtl/foc_defines.vh.
//
//            +-------------------------------------------------------------+
//  AXI4-Lite | registers: gains, limits, offsets, mode, targets            |
//  --------->|                                                             |
//  sync unit | SP0 target pos / SP1 target vel / SP2 target iq / SP3 mode  |  (CTRL.SRC = 1)
//  --------->|        |                                                    |
//            |        v                                                    |
//  adc a/b ->| foc_core: Clarke/Park, d-q current PI, inverse Park, SVPWM, |
//  enc A/B ->|   CSP / CSV / CST motion loops      -> duties                |
//            |        |                                                    |
//            |        v                                                    |
//            | foc_pwm3: center-aligned 3-phase PWM, dead time, ADC trigger |--> 6 gates
//            |   at the valley, period trim from the sync unit PLL         |
//            | protection: over-current, following error, ADC timeout,     |
//            |   external (sync unit) -> latched, all gates off            |
//            +-------------------------------------------------------------+
//
// Feedback for the sync unit: pos_o (live encoder count), vel_o, iq_o, status_o.
// AXI behaviour matches the other slaves in this project.
// ---------------------------------------------------------------------------
`include "axi_lite_defines.vh"
`include "foc_defines.vh"

module axi_lite_foc_drive (
    input  wire        clk,
    input  wire        rst_n,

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

    // current ADC (two simultaneous channels) and encoder
    output wire        adc_trig,
    input  wire [11:0] adc_a,
    input  wire [11:0] adc_b,
    input  wire        adc_valid,
    input  wire        enc_a,
    input  wire        enc_b,

    // inverter gates
    output wire        ah, al, bh, bl, ch, cl,

    // fieldbus sync unit
    input  wire [31:0] sp0, sp1, sp2, sp3,
    input  wire        ext_fault,
    input  wire signed [7:0] period_trim,
    output wire        period_start_o,
    output wire [31:0] pos_o,
    output wire [31:0] vel_o,
    output wire [31:0] iq_o,
    output wire [31:0] status_o
);

    // ======================================================================
    // Registers
    // ======================================================================
    reg        c_en, c_src;
    reg [15:0] r_period;
    reg [7:0]  r_deadtime, r_mode;
    reg [31:0] r_tpos, r_tvel, r_tiq;
    reg [15:0] r_align_id, r_kp_i, r_ki_i, r_kp_v, r_ki_v, r_kp_p, r_pos_ff;
    reg [15:0] r_iq_lim, r_vel_lim, r_v_lim, r_oc_lim, r_bemf_k, r_dt_comp, r_vel_spw;
    reg [31:0] r_follow_lim, r_enc_offset;
    reg [23:0] r_elec_scale;
    reg [11:0] r_off_a, r_off_b;
    reg        fault_clr;

    reg        f_oc, f_follow, f_ext, f_adc_to;
    wire       any_fault = f_oc | f_follow | f_ext | f_adc_to;

    wire [7:0]  mode     = c_src ? sp3[7:0] : r_mode;
    wire [31:0] tpos     = c_src ? sp0 : r_tpos;
    wire [31:0] tvel     = c_src ? sp1 : r_tvel;
    wire [31:0] tiq      = c_src ? sp2 : r_tiq;
    wire        bridge   = c_en & ~any_fault & (mode != `FOC_MODE_OFF);

    // ======================================================================
    // Datapath
    // ======================================================================
    wire [31:0] enc_pos;
    wire [15:0] enc_err;
    wire [15:0] duty_a, duty_b, duty_c, theta;
    wire signed [15:0] ia, ib, id, iq, vd, vq, iq_ref;
    wire signed [31:0] vel;
    wire [31:0] pos_s;
    wire        oc_trip, follow_trip, v_sat, iq_sat, core_done;
    wire        period_start;
    reg  [31:0] samples;
    reg  [11:0] raw_a, raw_b;

    foc_qei u_qei (.clk (clk), .rst_n (rst_n), .enc_a (enc_a), .enc_b (enc_b),
                   .pos (enc_pos), .err_cnt (enc_err));

    foc_pwm3 u_pwm (
        .clk (clk), .rst_n (rst_n), .en (c_en), .bridge_en (bridge),
        .period (r_period), .deadtime (r_deadtime), .period_trim (period_trim),
        .duty_a (duty_a), .duty_b (duty_b), .duty_c (duty_c),
        .ah (ah), .al (al), .bh (bh), .bl (bl), .ch (ch), .cl (cl),
        .adc_trig (adc_trig), .period_start (period_start));

    foc_core u_core (
        .clk (clk), .rst_n (rst_n),
        .sample (adc_valid & c_en), .adc_a (adc_a), .adc_b (adc_b), .pos (enc_pos),
        .active (bridge), .mode (mode),
        .half (r_period >> 1), .off_a (r_off_a), .off_b (r_off_b),
        .enc_offset (r_enc_offset), .elec_scale (r_elec_scale), .align_id (r_align_id),
        .target_pos (tpos), .target_vel (tvel), .target_iq (tiq),
        .kp_i (r_kp_i), .ki_i (r_ki_i), .kp_v (r_kp_v), .ki_v (r_ki_v),
        .kp_p (r_kp_p), .pos_ff (r_pos_ff),
        .iq_lim (r_iq_lim), .vel_lim (r_vel_lim), .v_lim (r_v_lim), .oc_lim (r_oc_lim),
        .follow_lim (r_follow_lim), .bemf_k (r_bemf_k), .dt_comp (r_dt_comp), .vel_spw (r_vel_spw),
        .duty_a (duty_a), .duty_b (duty_b), .duty_c (duty_c),
        .ia (ia), .ib (ib), .id (id), .iq (iq), .vd (vd), .vq (vq), .iq_ref (iq_ref),
        .vel (vel), .theta (theta), .pos_s (pos_s),
        .oc_trip (oc_trip), .follow_trip (follow_trip), .v_sat (v_sat), .iq_sat (iq_sat),
        .done (core_done));

    wire [31:0] status_word = {25'd0, iq_sat & bridge, v_sat & bridge,
                               f_adc_to, f_ext, f_follow, f_oc, bridge};

    assign period_start_o = period_start;
    assign pos_o    = enc_pos;
    assign vel_o    = vel;
    assign iq_o     = {{16{iq[15]}}, iq};
    assign status_o = status_word;

    // ======================================================================
    // Protection + telemetry
    // ======================================================================
    reg [2:0] periods_since_sample;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            f_oc <= 1'b0; f_follow <= 1'b0; f_ext <= 1'b0; f_adc_to <= 1'b0;
            periods_since_sample <= 3'd0; samples <= 32'd0; raw_a <= 12'd0; raw_b <= 12'd0;
        end else begin
            if (adc_valid) begin
                samples <= samples + 32'd1;
                raw_a <= adc_a; raw_b <= adc_b;
            end
            if (!c_en || adc_valid)
                periods_since_sample <= 3'd0;
            else if (period_start && periods_since_sample != 3'd7)
                periods_since_sample <= periods_since_sample + 3'd1;

            if (fault_clr) begin
                f_oc <= 1'b0; f_follow <= 1'b0; f_adc_to <= 1'b0;
                f_ext <= ext_fault;                       // stays while still asserted
            end else begin
                if (oc_trip && c_en)                  f_oc     <= 1'b1;
                if (follow_trip)                      f_follow <= 1'b1;
                if (ext_fault)                        f_ext    <= 1'b1;
                if (periods_since_sample >= 3'd4)     f_adc_to <= 1'b1;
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
    wire [7:0]  w_off      = {eff_awaddr[7:2], 2'b00};

    function [31:0] strb_merge;
        input [31:0] o, n;
        input [3:0]  s;
        begin
            strb_merge[7:0]   = s[0] ? n[7:0]   : o[7:0];
            strb_merge[15:8]  = s[1] ? n[15:8]  : o[15:8];
            strb_merge[23:16] = s[2] ? n[23:16] : o[23:16];
            strb_merge[31:24] = s[3] ? n[31:24] : o[31:24];
        end
    endfunction

    reg [31:0] cfg_rd;      // value of writable register at `off` (shared by read + merge)
    reg [7:0]  cfg_off;
    always @* begin
        case (cfg_off)
            `FOC_REG_CTRL:         cfg_rd = {29'd0, c_src, 1'b0, c_en};
            `FOC_REG_PERIOD:       cfg_rd = {16'd0, r_period};
            `FOC_REG_DEADTIME:     cfg_rd = {24'd0, r_deadtime};
            `FOC_REG_MODE:         cfg_rd = {24'd0, r_mode};
            `FOC_REG_TARGET_POS:   cfg_rd = r_tpos;
            `FOC_REG_TARGET_VEL:   cfg_rd = r_tvel;
            `FOC_REG_TARGET_IQ:    cfg_rd = r_tiq;
            `FOC_REG_ALIGN_ID:     cfg_rd = {{16{r_align_id[15]}}, r_align_id};
            `FOC_REG_KP_I:         cfg_rd = {16'd0, r_kp_i};
            `FOC_REG_KI_I:         cfg_rd = {16'd0, r_ki_i};
            `FOC_REG_KP_V:         cfg_rd = {16'd0, r_kp_v};
            `FOC_REG_KI_V:         cfg_rd = {16'd0, r_ki_v};
            `FOC_REG_KP_P:         cfg_rd = {16'd0, r_kp_p};
            `FOC_REG_POS_FF:       cfg_rd = {16'd0, r_pos_ff};
            `FOC_REG_IQ_LIMIT:     cfg_rd = {16'd0, r_iq_lim};
            `FOC_REG_VEL_LIMIT:    cfg_rd = {16'd0, r_vel_lim};
            `FOC_REG_V_LIMIT:      cfg_rd = {16'd0, r_v_lim};
            `FOC_REG_OC_LIMIT:     cfg_rd = {16'd0, r_oc_lim};
            `FOC_REG_FOLLOW_LIMIT: cfg_rd = r_follow_lim;
            `FOC_REG_ELEC_SCALE:   cfg_rd = {8'd0, r_elec_scale};
            `FOC_REG_ENC_OFFSET:   cfg_rd = r_enc_offset;
            `FOC_REG_I_OFFSET_A:   cfg_rd = {20'd0, r_off_a};
            `FOC_REG_I_OFFSET_B:   cfg_rd = {20'd0, r_off_b};
            `FOC_REG_BEMF_K:       cfg_rd = {16'd0, r_bemf_k};
            `FOC_REG_DT_COMP:      cfg_rd = {16'd0, r_dt_comp};
            `FOC_REG_VEL_SPW:      cfg_rd = {16'd0, r_vel_spw};
            default:               cfg_rd = 32'd0;
        endcase
    end
    always @* cfg_off = (wstate == W_IDLE && write_commit) ? w_off : {s_axi_araddr[7:2], 2'b00};

    wire [31:0] wr_val = strb_merge(cfg_rd, eff_wdata, eff_wstrb);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wstate <= W_IDLE; aw_done_r <= 1'b0; w_done_r <= 1'b0;
            aw_addr_r <= 32'h0; w_data_r <= 32'h0; w_strb_r <= 4'h0;
            s_axi_bvalid <= 1'b0; s_axi_bresp <= `AXI_RESP_OKAY; fault_clr <= 1'b0;
            c_en <= 1'b0; c_src <= 1'b0;
            r_period <= 16'd5000;        // 20 kHz at 100 MHz
            r_deadtime <= 8'd50;         // 500 ns
            r_mode <= `FOC_MODE_OFF;
            r_tpos <= 32'd0; r_tvel <= 32'd0; r_tiq <= 32'd0; r_align_id <= 16'd0;
            r_kp_i <= 16'd0; r_ki_i <= 16'd0; r_kp_v <= 16'd0; r_ki_v <= 16'd0;
            r_kp_p <= 16'd0; r_pos_ff <= 16'd0;
            r_iq_lim <= 16'd0; r_vel_lim <= 16'd0; r_v_lim <= 16'd0;   // safe: no torque / voltage
            r_oc_lim <= 16'd2000; r_follow_lim <= 32'd0; r_bemf_k <= 16'd0; r_dt_comp <= 16'd0;
            r_vel_spw <= 16'd4096;       // plain PI until tuned
            r_elec_scale <= 24'd0; r_enc_offset <= 32'd0;
            r_off_a <= 12'd2048; r_off_b <= 12'd2048;
        end else begin
            fault_clr <= 1'b0;
            case (wstate)
                W_IDLE: begin
                    if (aw_hs) begin aw_done_r <= 1'b1; aw_addr_r <= s_axi_awaddr; end
                    if (w_hs)  begin w_done_r <= 1'b1; w_data_r <= s_axi_wdata; w_strb_r <= s_axi_wstrb; end
                    if (write_commit) begin
                        wstate <= W_RESP; s_axi_bvalid <= 1'b1;
                        if (|eff_awaddr[1:0]) s_axi_bresp <= `AXI_RESP_SLVERR;
                        else begin
                            s_axi_bresp <= `AXI_RESP_OKAY;
                            case (w_off)
                                `FOC_REG_CTRL: begin
                                    c_en  <= wr_val[`FOC_CTRL_EN];
                                    c_src <= wr_val[`FOC_CTRL_SRC];
                                    fault_clr <= eff_wstrb[0] & eff_wdata[`FOC_CTRL_FAULT_CLR];
                                end
                                `FOC_REG_PERIOD:       r_period     <= wr_val[15:0];
                                `FOC_REG_DEADTIME:     r_deadtime   <= wr_val[7:0];
                                `FOC_REG_MODE:         r_mode       <= wr_val[7:0];
                                `FOC_REG_TARGET_POS:   r_tpos       <= wr_val;
                                `FOC_REG_TARGET_VEL:   r_tvel       <= wr_val;
                                `FOC_REG_TARGET_IQ:    r_tiq        <= wr_val;
                                `FOC_REG_ALIGN_ID:     r_align_id   <= wr_val[15:0];
                                `FOC_REG_KP_I:         r_kp_i       <= wr_val[15:0];
                                `FOC_REG_KI_I:         r_ki_i       <= wr_val[15:0];
                                `FOC_REG_KP_V:         r_kp_v       <= wr_val[15:0];
                                `FOC_REG_KI_V:         r_ki_v       <= wr_val[15:0];
                                `FOC_REG_KP_P:         r_kp_p       <= wr_val[15:0];
                                `FOC_REG_POS_FF:       r_pos_ff     <= wr_val[15:0];
                                `FOC_REG_IQ_LIMIT:     r_iq_lim     <= wr_val[15:0];
                                `FOC_REG_VEL_LIMIT:    r_vel_lim    <= wr_val[15:0];
                                `FOC_REG_V_LIMIT:      r_v_lim      <= wr_val[15:0];
                                `FOC_REG_OC_LIMIT:     r_oc_lim     <= wr_val[15:0];
                                `FOC_REG_FOLLOW_LIMIT: r_follow_lim <= wr_val;
                                `FOC_REG_ELEC_SCALE:   r_elec_scale <= wr_val[23:0];
                                `FOC_REG_ENC_OFFSET:   r_enc_offset <= wr_val;
                                `FOC_REG_I_OFFSET_A:   r_off_a      <= wr_val[11:0];
                                `FOC_REG_I_OFFSET_B:   r_off_b      <= wr_val[11:0];
                                `FOC_REG_BEMF_K:       r_bemf_k     <= wr_val[15:0];
                                `FOC_REG_DT_COMP:      r_dt_comp    <= wr_val[15:0];
                                `FOC_REG_VEL_SPW:      r_vel_spw    <= wr_val[15:0];
                                default: ;
                            endcase
                        end
                    end
                end
                W_RESP: if (s_axi_bvalid && s_axi_bready) begin
                    s_axi_bvalid <= 1'b0; wstate <= W_IDLE; aw_done_r <= 1'b0; w_done_r <= 1'b0;
                end
            endcase
        end
    end

    always @* begin
        s_axi_awready = (wstate == W_IDLE) && !aw_done_r;
        s_axi_wready  = (wstate == W_IDLE) && !w_done_r;
    end

    // ======================================================================
    // AXI4-Lite read path (registered; cfg_rd is reused when no write commits
    // in the same cycle, otherwise the read waits one cycle)
    // ======================================================================
    reg [31:0] rd_val;
    always @* begin
        case ({s_axi_araddr[7:2], 2'b00})
            `FOC_REG_STATUS:  rd_val = status_word;
            `FOC_REG_POS:     rd_val = enc_pos;
            `FOC_REG_VEL:     rd_val = vel;
            `FOC_REG_IA:      rd_val = {{16{ia[15]}}, ia};
            `FOC_REG_IB:      rd_val = {{16{ib[15]}}, ib};
            `FOC_REG_ID:      rd_val = {{16{id[15]}}, id};
            `FOC_REG_IQ:      rd_val = {{16{iq[15]}}, iq};
            `FOC_REG_THETA:   rd_val = {16'd0, theta};
            `FOC_REG_IQ_REF:  rd_val = {{16{iq_ref[15]}}, iq_ref};
            `FOC_REG_VD:      rd_val = {{16{vd[15]}}, vd};
            `FOC_REG_VQ:      rd_val = {{16{vq[15]}}, vq};
            `FOC_REG_RAW_ADC: rd_val = {4'd0, raw_b, 4'd0, raw_a};
            `FOC_REG_SAMPLES: rd_val = samples;
            `FOC_REG_ID_REG:  rd_val = `FOC_ID_VALUE;
            default:          rd_val = cfg_rd;
        endcase
    end

    localparam R_IDLE = 1'b0, R_DATA = 1'b1;
    reg rstate;
    wire rd_ok = !(wstate == W_IDLE && write_commit);    // cfg_rd busy with a write this cycle
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rstate <= R_IDLE; s_axi_rvalid <= 1'b0; s_axi_rdata <= 32'h0; s_axi_rresp <= `AXI_RESP_OKAY;
        end else case (rstate)
            R_IDLE: if (s_axi_arvalid && s_axi_arready) begin
                rstate <= R_DATA; s_axi_rvalid <= 1'b1;
                if (|s_axi_araddr[1:0]) begin s_axi_rresp <= `AXI_RESP_SLVERR; s_axi_rdata <= 32'h0; end
                else begin s_axi_rresp <= `AXI_RESP_OKAY; s_axi_rdata <= rd_val; end
            end
            R_DATA: if (s_axi_rvalid && s_axi_rready) begin
                s_axi_rvalid <= 1'b0; rstate <= R_IDLE;
            end
        endcase
    end
    always @* s_axi_arready = (rstate == R_IDLE) && rd_ok;

endmodule
