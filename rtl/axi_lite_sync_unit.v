// ---------------------------------------------------------------------------
// axi_lite_sync_unit.v
//
// Fieldbus synchronization unit: makes the *hardware* responsible for WHEN
// things happen in a motion / power control cycle, so that the RTOS on the
// CPU only has to meet a deadline, not hit an instant.
//
//            SYNC0 (EtherCAT DC / PROFINET IRT isochronous signal)
//              |
//              v
//   +------------------------------------------------------------------+
//   | 2-FF sync + edge detect (fixed 2-3 clk latency, +-1 clk jitter)  |
//   |                                                                  |
//   |  SYNC0 edge ----> ACT0..3 <= SP0..3   if the CPU committed        |  sp0..3, sp_strobe
//   |              \                        else: hold last, count late|
//   |               +-> timestamp, period / jitter statistics          |
//   |               +-> PWM phase error -> PI -> +/-1-cycle trims       |  pwm_trim
//   |                                                                  |
//   |  SYNC0 + CAPTURE_SHIFT ---> FB0..3 <= fb_in, raise IRQ           |  irq
//   |                                                                  |
//   |  watchdogs: LATE_LIMIT consecutive cycles without COMMIT         |
//   |             -> SP_FAULT;  no SYNC0 for 1.5 x CYCLE_NOM            |
//   |             -> SYNC_LOST.  Both latched, both drive `fault`.     |  fault
//   +------------------------------------------------------------------+
//
// Intended RTOS usage per cycle (see sw/motion_node/motion_task.c):
//   IRQ -> task wakes -> read FB0..3 -> compute -> write SP0..3 -> write
//   COMMIT -> write IRQ_ACK. The new setpoints take effect at the *next*
//   SYNC0 edge, a fixed number of clk cycles after it, however long the
//   task took -- as long as it committed before that edge. COMMIT_LAT /
//   COMMIT_LAT_MAX measure the task's response time in hardware, so the
//   remaining margin to the deadline can be monitored on the target.
//
// A COMMIT written in the same clk cycle as a SYNC0 edge applies at the
// following edge (never half-applied).
//
// PWM phase lock: at each SYNC0 the unit measures where the PWM carrier is
// (cycles since its last period start, wrapped to +-period/2) relative to
// PHASE_TARGET and spreads a correction of up to PLL_CFG[7:0] clk cycles
// over the following PWM periods, at most PLL_CFG[15:8] cycles per period
// (default 1, i.e. +-1 cycle per period). A PI law (P = 1/2, I = 1/16 per cycle)
// removes both phase offset and the frequency offset between the local
// oscillator and the fieldbus clock (ppm drift). The SYNC0 period must be an
// integer number of PWM periods.
// ---------------------------------------------------------------------------
`include "axi_lite_defines.vh"
`include "sync_unit_defines.vh"

module axi_lite_sync_unit (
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

    // ------------------------- fieldbus side -------------------------------
    input  wire        sync0,            // asynchronous, from the ESC / IRT ASIC

    // ------------------------- application side ----------------------------
    input  wire [31:0] fb0, fb1, fb2, fb3,   // live feedback, captured at SYNC0 + shift
    output reg  [31:0] sp0, sp1, sp2, sp3,   // active setpoints, updated at SYNC0
    output reg         sp_strobe,            // 1-cycle pulse when sp0..3 were updated
    output reg         sp_valid,             // a commit has been applied since enable
    output wire        irq,                  // level: cycle interrupt pending (IRQ_EN)
    output wire        fault,                // SP_FAULT | SYNC_LOST

    input  wire [15:0] pwm_period,           // nominal PWM period, clk cycles
    input  wire        pwm_period_start,     // 1-cycle pulse per PWM period
    output wire signed [7:0] pwm_trim,       // clk cycles to add to the next PWM period
    output reg         locked
);

    // ======================================================================
    // Configuration registers
    // ======================================================================
    reg        c_en, c_pll_en, c_irq_en;
    reg [31:0] r_cycle_nom;
    reg [31:0] r_capture_shift;
    reg [7:0]  r_late_limit;
    reg [7:0]  r_trim_max;
    reg [7:0]  r_trim_step;
    reg [15:0] r_phase_target;
    reg [31:0] sh0, sh1, sh2, sh3;           // setpoint shadows

    // pulses from the AXI write path
    reg        fault_clr, stats_clr, irq_ack, commit_wr;

    // ======================================================================
    // SYNC0 input: synchronizer + rising-edge detect
    // ======================================================================
    reg [2:0] sync0_s;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) sync0_s <= 3'b000;
        else        sync0_s <= {sync0_s[1:0], sync0};
    end
    wire sync_edge = c_en & sync0_s[1] & ~sync0_s[2];

    // ======================================================================
    // Timestamps, statistics, watchdogs, commit / apply, capture
    // ======================================================================
    reg [31:0] ts_now, sync_ts, sync_period, period_min, period_max;
    reg [31:0] cycle_cnt, late_cnt, commit_lat, commit_lat_max;
    reg [31:0] since_sync;
    reg [31:0] fb0_r, fb1_r, fb2_r, fb3_r;
    reg        active;
    reg        commit_pend, capture_armed, irq_pend;
    reg        sp_fault, sync_lost;
    reg [7:0]  late_consec;

    wire [31:0] lost_limit = r_cycle_nom + (r_cycle_nom >> 1);
    wire [7:0]  late_lim_eff = (r_late_limit == 8'd0) ? 8'd1 : r_late_limit;
    wire        capture_now = (sync_edge && r_capture_shift == 32'd0) ||
                              (capture_armed && since_sync == r_capture_shift);

    assign irq   = irq_pend & c_irq_en;
    assign fault = sp_fault | sync_lost;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ts_now <= 32'd0; sync_ts <= 32'd0; sync_period <= 32'd0;
            period_min <= 32'hFFFF_FFFF; period_max <= 32'd0;
            cycle_cnt <= 32'd0; late_cnt <= 32'd0;
            commit_lat <= 32'd0; commit_lat_max <= 32'd0;
            since_sync <= 32'd0;
            fb0_r <= 32'd0; fb1_r <= 32'd0; fb2_r <= 32'd0; fb3_r <= 32'd0;
            sp0 <= 32'd0; sp1 <= 32'd0; sp2 <= 32'd0; sp3 <= 32'd0;
            sp_strobe <= 1'b0; sp_valid <= 1'b0;
            active <= 1'b0;
            commit_pend <= 1'b0; capture_armed <= 1'b0; irq_pend <= 1'b0;
            sp_fault <= 1'b0; sync_lost <= 1'b0; late_consec <= 8'd0;
        end else begin
            ts_now    <= ts_now + 32'd1;
            sp_strobe <= 1'b0;
            if (since_sync != 32'hFFFF_FFFF) since_sync <= since_sync + 32'd1;

            if (stats_clr) begin
                period_min     <= 32'hFFFF_FFFF;
                period_max     <= 32'd0;
                commit_lat_max <= 32'd0;
                late_cnt       <= 32'd0;
            end

            if (irq_ack) irq_pend <= 1'b0;

            // ---------------- COMMIT from the CPU --------------------------
            if (commit_wr) begin
                commit_pend <= 1'b1;
                commit_lat  <= since_sync;
                if (since_sync > commit_lat_max && !stats_clr)
                    commit_lat_max <= since_sync;
            end

            if (!c_en) begin
                active        <= 1'b0;
                commit_pend   <= 1'b0;
                capture_armed <= 1'b0;
                irq_pend      <= 1'b0;
                sp_valid      <= 1'b0;
                late_consec   <= 8'd0;
            end else begin
                // ---------------- SYNC0 edge -------------------------------
                if (sync_edge) begin
                    sync_ts    <= ts_now;
                    since_sync <= 32'd1;
                    cycle_cnt  <= cycle_cnt + 32'd1;
                    active     <= 1'b1;
                    capture_armed <= (r_capture_shift != 32'd0);

                    // period statistics need two consecutive edges
                    if (active) begin
                        sync_period <= ts_now - sync_ts;
                        if (ts_now - sync_ts < period_min) period_min <= ts_now - sync_ts;
                        if (ts_now - sync_ts > period_max) period_max <= ts_now - sync_ts;
                    end

                    // apply committed setpoints, or hold and count a miss
                    if (commit_pend) begin
                        sp0 <= sh0; sp1 <= sh1; sp2 <= sh2; sp3 <= sh3;
                        sp_strobe   <= 1'b1;
                        sp_valid    <= 1'b1;
                        late_consec <= 8'd0;
                    end else if (sp_valid) begin
                        late_cnt    <= late_cnt + 32'd1;
                        late_consec <= late_consec + 8'd1;
                        if (late_consec + 8'd1 >= late_lim_eff)
                            sp_fault <= 1'b1;
                    end
                    // a commit landing in this very cycle counts for the next edge
                    commit_pend <= commit_wr;
                end

                // ---------------- feedback capture + IRQ -------------------
                if (capture_now) begin
                    fb0_r <= fb0; fb1_r <= fb1; fb2_r <= fb2; fb3_r <= fb3;
                    capture_armed <= 1'b0;
                    irq_pend      <= 1'b1;
                end

                // ---------------- SYNC0-loss watchdog ----------------------
                if (active && !sync_edge && since_sync > lost_limit) begin
                    sync_lost <= 1'b1;
                    active    <= 1'b0;
                end
            end

            if (fault_clr) begin
                sp_fault    <= 1'b0;
                sync_lost   <= 1'b0;
                late_consec <= 8'd0;
                sp_valid    <= 1'b0;   // RTOS must commit again before misses count
            end
        end
    end

    // ======================================================================
    // PWM phase lock
    // ======================================================================
    reg  [15:0]        phase_cnt;            // clk cycles since last PWM period start
    reg  signed [15:0] phase_err;
    reg  signed [15:0] trim_rem;             // pending +-1 trims (sign = direction)
    reg  signed [19:0] drift_q4;             // frequency correction, 1/16 cycle per SYNC0 cycle
    reg  signed [19:0] frac_q4;
    reg  [3:0]         lock_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)                phase_cnt <= 16'd0;
        else if (pwm_period_start) phase_cnt <= 16'd0;
        else if (phase_cnt != 16'hFFFF) phase_cnt <= phase_cnt + 16'd1;
    end

    // Phase error, wrapped into (-P/2, P/2]
    wire signed [17:0] e_raw  = $signed({2'b00, phase_cnt}) - $signed({2'b00, r_phase_target});
    wire signed [17:0] p_half = $signed({3'b000, pwm_period[15:1]});
    wire signed [17:0] p_full = $signed({2'b00, pwm_period});
    wire signed [17:0] e_wrap = (e_raw >  p_half) ? e_raw - p_full :
                                (e_raw <= -p_half) ? e_raw + p_full : e_raw;
    // P term: ceil(|e| / 2) with the sign of e
    wire signed [17:0] p_term = (e_wrap >= 0) ? ((e_wrap + 18'sd1) >>> 1) : -((-e_wrap + 18'sd1) >>> 1);
    // I term: accumulate drift, emit whole cycles, keep the fraction
    wire signed [19:0] drift_next = drift_q4 + {{2{e_wrap[17]}}, e_wrap};
    wire signed [19:0] frac_sum   = frac_q4 + drift_next;
    wire signed [19:0] i_whole    = frac_sum >>> 4;
    wire signed [19:0] corr_raw   = {{2{p_term[17]}}, p_term} + i_whole;
    wire signed [19:0] tmax       = $signed({12'd0, r_trim_max});
    wire signed [19:0] corr       = (corr_raw > tmax) ? tmax : (corr_raw < -tmax) ? -tmax : corr_raw;
    wire        [17:0] e_abs      = e_wrap[17] ? -e_wrap : e_wrap;

    wire signed [15:0] step_s   = (r_trim_step == 8'd0) ? 16'sd1 : $signed({8'd0, r_trim_step});
    wire signed [15:0] trim_now = (trim_rem >  step_s) ?  step_s :
                                  (trim_rem < -step_s) ? -step_s : trim_rem;
    assign pwm_trim = trim_now[7:0];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            phase_err <= 16'sd0;
            trim_rem  <= 16'sd0;
            drift_q4  <= 20'sd0;
            frac_q4   <= 20'sd0;
            lock_cnt  <= 4'd0;
            locked    <= 1'b0;
        end else if (!c_en || !c_pll_en) begin
            trim_rem <= 16'sd0;
            drift_q4 <= 20'sd0;
            frac_q4  <= 20'sd0;
            lock_cnt <= 4'd0;
            locked   <= 1'b0;
        end else begin
            // one +-1 trim is consumed by each PWM period
            if (pwm_period_start && trim_rem != 0)
                trim_rem <= trim_rem - trim_now;

            if (sync_edge) begin
                phase_err <= e_wrap[15:0];
                trim_rem  <= corr[15:0];
                // integrate only once roughly in phase, so acquisition of a
                // large initial offset does not wind up the drift estimate
                if (e_abs <= 18'd64) begin
                    drift_q4 <= drift_next;
                    frac_q4  <= frac_sum - (i_whole <<< 4);
                end
                if (e_abs <= 18'd4) begin
                    if (lock_cnt != 4'd8) lock_cnt <= lock_cnt + 4'd1;
                    if (lock_cnt >= 4'd7) locked <= 1'b1;
                end else if (e_abs > 18'd16) begin
                    lock_cnt <= 4'd0;
                    locked   <= 1'b0;
                end
            end
            if (sync_lost) begin
                lock_cnt <= 4'd0;
                locked   <= 1'b0;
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

    function [31:0] strb_merge;
        input [31:0] old_val, new_val;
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
            `SYNC_REG_CTRL:          wr_old = {28'd0, c_irq_en, 1'b0, c_pll_en, c_en};
            `SYNC_REG_CYCLE_NOM:     wr_old = r_cycle_nom;
            `SYNC_REG_CAPTURE_SHIFT: wr_old = r_capture_shift;
            `SYNC_REG_LATE_LIMIT:    wr_old = {24'd0, r_late_limit};
            `SYNC_REG_PLL_CFG:       wr_old = {16'd0, r_trim_step, r_trim_max};
            `SYNC_REG_PHASE_TARGET:  wr_old = {16'd0, r_phase_target};
            `SYNC_REG_SP0:           wr_old = sh0;
            `SYNC_REG_SP1:           wr_old = sh1;
            `SYNC_REG_SP2:           wr_old = sh2;
            `SYNC_REG_SP3:           wr_old = sh3;
            default:                 wr_old = 32'd0;
        endcase
    end
    wire [31:0] wr_val = strb_merge(wr_old, eff_wdata, eff_wstrb);
    wire        wr_ok  = write_commit && !(|eff_awaddr[1:0]);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wstate <= W_IDLE; aw_done_r <= 1'b0; w_done_r <= 1'b0;
            aw_addr_r <= 32'h0; w_data_r <= 32'h0; w_strb_r <= 4'h0;
            s_axi_bvalid <= 1'b0; s_axi_bresp <= `AXI_RESP_OKAY;
            fault_clr <= 1'b0; stats_clr <= 1'b0; irq_ack <= 1'b0; commit_wr <= 1'b0;
            c_en <= 1'b0; c_pll_en <= 1'b0; c_irq_en <= 1'b0;
            r_cycle_nom     <= 32'd100_000;   // 1 ms at 100 MHz
            r_capture_shift <= 32'd0;
            r_late_limit    <= 8'd3;
            r_trim_max      <= 8'd16;
            r_trim_step     <= 8'd1;
            r_phase_target  <= 16'd0;
            sh0 <= 32'd0; sh1 <= 32'd0; sh2 <= 32'd0; sh3 <= 32'd0;
        end else begin
            fault_clr <= 1'b0; stats_clr <= 1'b0; irq_ack <= 1'b0; commit_wr <= 1'b0;

            case (wstate)
                W_IDLE: begin
                    if (aw_hs) begin aw_done_r <= 1'b1; aw_addr_r <= s_axi_awaddr; end
                    if (w_hs)  begin w_done_r <= 1'b1; w_data_r <= s_axi_wdata; w_strb_r <= s_axi_wstrb; end
                    if (write_commit) begin
                        wstate       <= W_RESP;
                        s_axi_bvalid <= 1'b1;
                        s_axi_bresp  <= (|eff_awaddr[1:0]) ? `AXI_RESP_SLVERR : `AXI_RESP_OKAY;
                    end
                    if (wr_ok) begin
                        case (w_off)
                            `SYNC_REG_CTRL: begin
                                c_en      <= wr_val[`SYNC_CTRL_EN];
                                c_pll_en  <= wr_val[`SYNC_CTRL_PLL_EN];
                                c_irq_en  <= wr_val[`SYNC_CTRL_IRQ_EN];
                                fault_clr <= eff_wstrb[0] & eff_wdata[`SYNC_CTRL_FAULT_CLR];
                                stats_clr <= eff_wstrb[0] & eff_wdata[`SYNC_CTRL_STATS_CLR];
                            end
                            `SYNC_REG_IRQ_ACK:       irq_ack   <= eff_wstrb[0] & eff_wdata[0];
                            `SYNC_REG_COMMIT:        commit_wr <= eff_wstrb[0] & eff_wdata[0];
                            `SYNC_REG_CYCLE_NOM:     r_cycle_nom     <= wr_val;
                            `SYNC_REG_CAPTURE_SHIFT: r_capture_shift <= wr_val;
                            `SYNC_REG_LATE_LIMIT:    r_late_limit    <= wr_val[7:0];
                            `SYNC_REG_PLL_CFG: begin
                                r_trim_max  <= wr_val[7:0];
                                r_trim_step <= wr_val[15:8];
                            end
                            `SYNC_REG_PHASE_TARGET:  r_phase_target  <= wr_val[15:0];
                            `SYNC_REG_SP0:           sh0 <= wr_val;
                            `SYNC_REG_SP1:           sh1 <= wr_val;
                            `SYNC_REG_SP2:           sh2 <= wr_val;
                            `SYNC_REG_SP3:           sh3 <= wr_val;
                            default: ;               // read-only: ignored, OKAY
                        endcase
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
    wire [31:0] status_word = {25'd0, sp_valid, commit_pend, irq_pend,
                               sync_lost, sp_fault, locked, active};

    reg [31:0] rd_val;
    always @* begin
        case ({1'b0, s_axi_araddr[6:2], 2'b00})
            `SYNC_REG_CTRL:           rd_val = {28'd0, c_irq_en, 1'b0, c_pll_en, c_en};
            `SYNC_REG_STATUS:         rd_val = status_word;
            `SYNC_REG_CYCLE_NOM:      rd_val = r_cycle_nom;
            `SYNC_REG_CAPTURE_SHIFT:  rd_val = r_capture_shift;
            `SYNC_REG_LATE_LIMIT:     rd_val = {24'd0, r_late_limit};
            `SYNC_REG_PLL_CFG:        rd_val = {16'd0, r_trim_step, r_trim_max};
            `SYNC_REG_PHASE_TARGET:   rd_val = {16'd0, r_phase_target};
            `SYNC_REG_COMMIT:         rd_val = {31'd0, commit_pend};
            `SYNC_REG_SP0:            rd_val = sh0;
            `SYNC_REG_SP1:            rd_val = sh1;
            `SYNC_REG_SP2:            rd_val = sh2;
            `SYNC_REG_SP3:            rd_val = sh3;
            `SYNC_REG_FB0:            rd_val = fb0_r;
            `SYNC_REG_FB1:            rd_val = fb1_r;
            `SYNC_REG_FB2:            rd_val = fb2_r;
            `SYNC_REG_FB3:            rd_val = fb3_r;
            `SYNC_REG_SYNC_TS:        rd_val = sync_ts;
            `SYNC_REG_SYNC_PERIOD:    rd_val = sync_period;
            `SYNC_REG_PERIOD_MIN:     rd_val = period_min;
            `SYNC_REG_PERIOD_MAX:     rd_val = period_max;
            `SYNC_REG_CYCLE_CNT:      rd_val = cycle_cnt;
            `SYNC_REG_LATE_CNT:       rd_val = late_cnt;
            `SYNC_REG_COMMIT_LAT:     rd_val = commit_lat;
            `SYNC_REG_COMMIT_LAT_MAX: rd_val = commit_lat_max;
            `SYNC_REG_PHASE_ERR:      rd_val = {{16{phase_err[15]}}, phase_err};
            `SYNC_REG_TS_NOW:         rd_val = ts_now;
            `SYNC_REG_ID:             rd_val = `SYNC_ID_VALUE;
            default:                  rd_val = 32'd0;
        endcase
    end

    localparam R_IDLE = 1'b0, R_DATA = 1'b1;
    reg rstate;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rstate <= R_IDLE; s_axi_rvalid <= 1'b0; s_axi_rdata <= 32'h0; s_axi_rresp <= `AXI_RESP_OKAY;
        end else begin
            case (rstate)
                R_IDLE: if (s_axi_arvalid && s_axi_arready) begin
                    rstate       <= R_DATA;
                    s_axi_rvalid <= 1'b1;
                    if (|s_axi_araddr[1:0]) begin
                        s_axi_rresp <= `AXI_RESP_SLVERR; s_axi_rdata <= 32'h0;
                    end else begin
                        s_axi_rresp <= `AXI_RESP_OKAY;   s_axi_rdata <= rd_val;
                    end
                end
                R_DATA: if (s_axi_rvalid && s_axi_rready) begin
                    s_axi_rvalid <= 1'b0;
                    rstate       <= R_IDLE;
                end
            endcase
        end
    end

    always @* s_axi_arready = (rstate == R_IDLE);

endmodule
