// ---------------------------------------------------------------------------
// tb_foc_drive.v
//
// Closed-loop verification of the FOC servo drive on a simulated PMSM:
//
//   RTOS model --AXI--> axi_lite_sync_unit --SP0..3--> axi_lite_foc_drive --6 gates--> pmsm_plant_model
//        ^  irq           ^ SYNC0 (250 us)    FB <---- pos/vel/iq/status |   ^ enc A/B     | currents
//        |                |                                    adc_trig  v   |             v
//   test sequence --AXI-----------------------------> drive regs   adc_ad7476_dual <-SPI- 2 x ad7476_model
//
// Motor: 24 V bus, 0.5 ohm, 0.5 mH, 4 pole pairs, psi 0.01 Wb (Kt 0.06 N m/A),
// J 5e-6 kg m^2, 16384-count encoder starting at an arbitrary rotor angle,
// current sense 160 codes/A with per-phase offset errors.
//
// Steps (each adds PASS/FAIL checks):
//   [1] IDs, defaults, register access
//   [2] current-sense offset calibration with the bridge off
//   [3] encoder alignment (ALIGN mode) -> electrical angle matches the rotor
//   [4] CST: torque control -- iq tracks, id ~ 0, real torque = Kt * iq
//   [5] CSV: velocity control, then a load-torque step
//   [6] CSP through the sync unit: RTOS streams a trapezoidal move each
//       SYNC0 cycle; following error, final position, PWM phase lock
//   [7] over-current trip, [8] sync-unit fault -> gates off; recovery
//   continuous: no shoot-through on any leg, dead time on every turn-on
// ---------------------------------------------------------------------------
`timescale 1ns/1ps
`include "axi_lite_defines.vh"
`include "foc_defines.vh"
`include "sync_unit_defines.vh"

module tb_foc_drive;

    localparam real CODES_PER_A = 160.0;
    localparam real KT          = 0.06;            // N m / A
    localparam integer CPR      = 16384;
    localparam real VEL_PER_RADS = CPR / 6.283185307179586 * 400.0e-6;   // velocity units per rad/s
    localparam real SYNC_NS     = 250_000.0;

    reg clk, rst_n;
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // ======================================================================
    // AXI masters: one for the sync unit (RTOS model + test, mutex), one for
    // the drive (test sequence only)
    // ======================================================================
    reg         s_start, s_rw; reg [31:0] s_addr, s_wdata;
    wire        s_done; wire [31:0] s_rdata; wire [1:0] s_resp;
    reg         d_start, d_rw; reg [31:0] d_addr, d_wdata;
    wire        d_done; wire [31:0] d_rdata; wire [1:0] d_resp;

    wire [31:0] sa_awaddr, sa_wdata, sa_araddr, sa_rdata; wire [3:0] sa_wstrb; wire [1:0] sa_bresp, sa_rresp;
    wire sa_awvalid, sa_awready, sa_wvalid, sa_wready, sa_bvalid, sa_bready, sa_arvalid, sa_arready, sa_rvalid, sa_rready;
    wire [31:0] da_awaddr, da_wdata, da_araddr, da_rdata; wire [3:0] da_wstrb; wire [1:0] da_bresp, da_rresp;
    wire da_awvalid, da_awready, da_wvalid, da_wready, da_bvalid, da_bready, da_arvalid, da_arready, da_rvalid, da_rready;

    axi_lite_master_bfm u_bfm_s (
        .clk (clk), .rst_n (rst_n), .start (s_start), .rw (s_rw), .addr (s_addr), .wdata (s_wdata), .wstrb (4'hF),
        .busy (), .done (s_done), .rdata (s_rdata), .resp (s_resp),
        .m_axi_awaddr (sa_awaddr), .m_axi_awvalid (sa_awvalid), .m_axi_awready (sa_awready),
        .m_axi_wdata (sa_wdata), .m_axi_wstrb (sa_wstrb), .m_axi_wvalid (sa_wvalid), .m_axi_wready (sa_wready),
        .m_axi_bresp (sa_bresp), .m_axi_bvalid (sa_bvalid), .m_axi_bready (sa_bready),
        .m_axi_araddr (sa_araddr), .m_axi_arvalid (sa_arvalid), .m_axi_arready (sa_arready),
        .m_axi_rdata (sa_rdata), .m_axi_rresp (sa_rresp), .m_axi_rvalid (sa_rvalid), .m_axi_rready (sa_rready));

    axi_lite_master_bfm u_bfm_d (
        .clk (clk), .rst_n (rst_n), .start (d_start), .rw (d_rw), .addr (d_addr), .wdata (d_wdata), .wstrb (4'hF),
        .busy (), .done (d_done), .rdata (d_rdata), .resp (d_resp),
        .m_axi_awaddr (da_awaddr), .m_axi_awvalid (da_awvalid), .m_axi_awready (da_awready),
        .m_axi_wdata (da_wdata), .m_axi_wstrb (da_wstrb), .m_axi_wvalid (da_wvalid), .m_axi_wready (da_wready),
        .m_axi_bresp (da_bresp), .m_axi_bvalid (da_bvalid), .m_axi_bready (da_bready),
        .m_axi_araddr (da_araddr), .m_axi_arvalid (da_arvalid), .m_axi_arready (da_arready),
        .m_axi_rdata (da_rdata), .m_axi_rresp (da_rresp), .m_axi_rvalid (da_rvalid), .m_axi_rready (da_rready));

    // ======================================================================
    // DUTs + environment
    // ======================================================================
    reg  sync0;
    wire irq, sync_fault, locked, sp_strobe, sp_valid;
    wire signed [7:0] pwm_trim;
    wire [31:0] sp0, sp1, sp2, sp3, fb_pos, fb_vel, fb_iq, fb_status;
    wire ah, al, bh, bl, ch, cl, enc_a, enc_b, period_start;
    wire adc_trig, adc_cs_n, adc_sclk, miso0, miso1, adc_valid;
    wire [11:0] adc_a, adc_b, code_a, code_b;

    pulldown (miso0);
    pulldown (miso1);

    axi_lite_sync_unit u_sync (
        .clk (clk), .rst_n (rst_n),
        .s_axi_awaddr (sa_awaddr), .s_axi_awvalid (sa_awvalid), .s_axi_awready (sa_awready),
        .s_axi_wdata (sa_wdata), .s_axi_wstrb (sa_wstrb), .s_axi_wvalid (sa_wvalid), .s_axi_wready (sa_wready),
        .s_axi_bresp (sa_bresp), .s_axi_bvalid (sa_bvalid), .s_axi_bready (sa_bready),
        .s_axi_araddr (sa_araddr), .s_axi_arvalid (sa_arvalid), .s_axi_arready (sa_arready),
        .s_axi_rdata (sa_rdata), .s_axi_rresp (sa_rresp), .s_axi_rvalid (sa_rvalid), .s_axi_rready (sa_rready),
        .sync0 (sync0), .fb0 (fb_pos), .fb1 (fb_vel), .fb2 (fb_iq), .fb3 (fb_status),
        .sp0 (sp0), .sp1 (sp1), .sp2 (sp2), .sp3 (sp3),
        .sp_strobe (sp_strobe), .sp_valid (sp_valid), .irq (irq), .fault (sync_fault),
        .pwm_period (16'd5000), .pwm_period_start (period_start), .pwm_trim (pwm_trim), .locked (locked));

    axi_lite_foc_drive u_drv (
        .clk (clk), .rst_n (rst_n),
        .s_axi_awaddr (da_awaddr), .s_axi_awvalid (da_awvalid), .s_axi_awready (da_awready),
        .s_axi_wdata (da_wdata), .s_axi_wstrb (da_wstrb), .s_axi_wvalid (da_wvalid), .s_axi_wready (da_wready),
        .s_axi_bresp (da_bresp), .s_axi_bvalid (da_bvalid), .s_axi_bready (da_bready),
        .s_axi_araddr (da_araddr), .s_axi_arvalid (da_arvalid), .s_axi_arready (da_arready),
        .s_axi_rdata (da_rdata), .s_axi_rresp (da_rresp), .s_axi_rvalid (da_rvalid), .s_axi_rready (da_rready),
        .adc_trig (adc_trig), .adc_a (adc_a), .adc_b (adc_b), .adc_valid (adc_valid),
        .enc_a (enc_a), .enc_b (enc_b),
        .ah (ah), .al (al), .bh (bh), .bl (bl), .ch (ch), .cl (cl),
        .sp0 (sp0), .sp1 (sp1), .sp2 (sp2), .sp3 (sp3), .ext_fault (sync_fault),
        .period_trim (pwm_trim), .period_start_o (period_start),
        .pos_o (fb_pos), .vel_o (fb_vel), .iq_o (fb_iq), .status_o (fb_status));

    adc_ad7476_dual #(.HALF_DIV(8)) u_adc (
        .clk (clk), .rst_n (rst_n), .trigger (adc_trig),
        .adc_cs_n (adc_cs_n), .adc_sclk (adc_sclk), .adc_miso0 (miso0), .adc_miso1 (miso1),
        .data0 (adc_a), .data1 (adc_b), .valid (adc_valid), .busy ());
    ad7476_model u_chip_a (.cs_n (adc_cs_n), .sclk (adc_sclk), .analog_code (code_a), .sdata (miso0));
    ad7476_model u_chip_b (.cs_n (adc_cs_n), .sclk (adc_sclk), .analog_code (code_b), .sdata (miso1));

    pmsm_plant_model u_motor (
        .clk (clk), .ah (ah), .al (al), .bh (bh), .bl (bl), .ch (ch), .cl (cl),
        .enc_a (enc_a), .enc_b (enc_b), .adc_code_a (code_a), .adc_code_b (code_b));

    // ======================================================================
    // Checks + AXI helpers
    // ======================================================================
    integer n_pass, n_fail, sum_fd, trace_fd;
    task check;
        input cond;
        input [8*72-1:0] name;
        begin
            if (cond) begin n_pass = n_pass + 1; $display("  PASS  %0s", name); $fdisplay(sum_fd, "PASS %0s", name); end
            else      begin n_fail = n_fail + 1; $display("  FAIL  %0s", name); $fdisplay(sum_fd, "FAIL %0s", name); end
        end
    endtask

    reg s_lock;
    initial s_lock = 1'b0;
    task automatic s_xfer;
        input rw; input [7:0] off; input [31:0] data; output [31:0] rd;
        integer to;
        begin
            @(posedge clk); #1;
            while (s_lock) begin @(posedge clk); #1; end
            s_lock = 1'b1;
            s_rw = rw; s_addr = `SYNC_BASE + off; s_wdata = data; s_start = 1'b1;
            @(posedge clk); #1 s_start = 1'b0;
            to = 0;
            while (!s_done && to < 1000) begin @(posedge clk); #1 to = to + 1; end
            if (to >= 1000) begin $display("ERROR: sync AXI timeout"); $finish; end
            rd = s_rdata;
            s_lock = 1'b0;
        end
    endtask
    task automatic s_wr; input [7:0] off; input [31:0] data; reg [31:0] d; begin s_xfer(1'b1, off, data, d); end endtask
    task automatic s_rd; input [7:0] off; output [31:0] data; begin s_xfer(1'b0, off, 32'h0, data); end endtask

    task d_xfer;
        input rw; input [7:0] off; input [31:0] data; output [31:0] rd;
        integer to;
        begin
            @(posedge clk); #1;
            d_rw = rw; d_addr = `FOC_BASE + off; d_wdata = data; d_start = 1'b1;
            @(posedge clk); #1 d_start = 1'b0;
            to = 0;
            while (!d_done && to < 1000) begin @(posedge clk); #1 to = to + 1; end
            if (to >= 1000) begin $display("ERROR: drive AXI timeout"); $finish; end
            rd = d_rdata;
        end
    endtask
    reg [31:0] d_tmp;
    task d_wr; input [7:0] off; input [31:0] data; begin d_xfer(1'b1, off, data, d_tmp); end endtask
    task d_rd; input [7:0] off; output [31:0] data; begin d_xfer(1'b0, off, 32'h0, data); end endtask

    task wait_us; input integer us; begin repeat (us * 100) @(posedge clk); end endtask

    // ======================================================================
    // SYNC0 (250 us, +30 ppm drift, +-20 ns jitter)
    // ======================================================================
    integer seed, jit;
    reg     sync_gen_en;
    real    next_ideal;
    initial begin
        seed = 1234; sync0 = 1'b0; sync_gen_en = 1'b1; next_ideal = 77_777.0;
        forever begin
            jit = $random(seed) % 21;
            #(next_ideal + jit - $realtime);
            if (sync_gen_en) begin sync0 = 1'b1; #1000 sync0 = 1'b0; end
            next_ideal = next_ideal + SYNC_NS * (1.0 + 30.0e-6);
        end
    end

    // ======================================================================
    // RTOS model: CSP trajectory generator (CiA 402 master-side profile,
    // evaluated in the drive's motion task each cycle)
    // ======================================================================
    reg     rtos_run;
    integer traj_k, base_pos;
    reg     traj_init;
    real    tr_d, tr_v, tr_a, tr_ta, tr_tc, tr_t, tr_p;
    reg [31:0] fbp, tgt;
    integer isr_ns;

    real pr_v, pr_a;                  // profile velocity (counts/s), acceleration (counts/s^2)
    function real profile;            // trapezoid position at time t (s); sets pr_v, pr_a
        input real t;
        real ta, tc, tt;
        begin
            ta = tr_v / tr_a; tc = (tr_d - tr_v * ta) / tr_v; tt = 2.0 * ta + tc;
            if (t <= 0.0)         begin profile = 0.0; pr_v = 0.0; pr_a = 0.0; end
            else if (t < ta)      begin profile = 0.5 * tr_a * t * t; pr_v = tr_a * t; pr_a = tr_a; end
            else if (t < ta + tc) begin profile = 0.5 * tr_a * ta * ta + tr_v * (t - ta); pr_v = tr_v; pr_a = 0.0; end
            else if (t < tt)      begin profile = tr_d - 0.5 * tr_a * (tt - t) * (tt - t); pr_v = tr_a * (tt - t); pr_a = -tr_a; end
            else                  begin profile = tr_d; pr_v = 0.0; pr_a = 0.0; end
        end
    endfunction

    // CiA 402 offsets from the profile (what a master's trajectory
    // generator sends in 0x60B1 / 0x60B2): velocity in drive units
    // (counts per 400 us) and torque in q-current codes (J * alpha / Kt).
    localparam real J_MODEL = 5.0e-6;
    function integer vel_offset; input real v; begin vel_offset = $rtoi(v * 400.0e-6 + (v >= 0.0 ? 0.5 : -0.5)); end endfunction
    function integer iq_offset;
        input real a;
        real alpha;
        begin
            alpha = a * 6.283185307179586 / CPR;
            iq_offset = $rtoi(J_MODEL * alpha / KT * CODES_PER_A + (a >= 0.0 ? 0.5 : -0.5));
        end
    endfunction

    initial begin
        rtos_run = 1'b0; traj_k = 0; traj_init = 1'b0; base_pos = 0;
        tr_d = 4096.0; tr_v = 150_000.0; tr_a = 3.0e7;
        wait (rst_n === 1'b1);
        forever begin
            wait (irq === 1'b1 && rtos_run);
            isr_ns = 1000 + ({$random(seed)} % 40000);      // 1-41 us response
            #(isr_ns);
            s_wr(`SYNC_REG_IRQ_ACK, 32'h1);
            s_rd(`SYNC_REG_FB0, fbp);
            if (!traj_init) begin base_pos = fbp; traj_init = 1'b1; traj_k = 0; end
            tr_t = traj_k * SYNC_NS * 1.0e-9;
            tr_p = profile(tr_t);
            tgt  = base_pos + $rtoi(tr_p + 0.5);
            traj_k = traj_k + 1;
            if (rtos_run) begin
                s_wr(`SYNC_REG_SP0, tgt);
                s_wr(`SYNC_REG_SP1, vel_offset(pr_v));
                s_wr(`SYNC_REG_SP2, iq_offset(pr_a));
                s_wr(`SYNC_REG_SP3, `FOC_MODE_CSP);
                s_wr(`SYNC_REG_COMMIT, 32'h1);
            end
            @(posedge clk);
        end
    end

    // ======================================================================
    // Monitors
    // ======================================================================
    // gate safety: shoot-through and dead time before every turn-on
    integer shoot, turn_ons, min_dead;
    integer off_a, off_b, off_c;
    reg ah_d, al_d, bh_d, bl_d, ch_d, cl_d;
    initial begin shoot = 0; turn_ons = 0; min_dead = 1 << 30; off_a = 0; off_b = 0; off_c = 0;
                  ah_d = 0; al_d = 0; bh_d = 0; bl_d = 0; ch_d = 0; cl_d = 0; end
    always @(posedge clk) begin
        if ((ah && al) || (bh && bl) || (ch && cl)) shoot = shoot + 1;
        if ((ah && !ah_d) || (al && !al_d)) begin turn_ons = turn_ons + 1; if (off_a < min_dead) min_dead = off_a; end
        if ((bh && !bh_d) || (bl && !bl_d)) begin turn_ons = turn_ons + 1; if (off_b < min_dead) min_dead = off_b; end
        if ((ch && !ch_d) || (cl && !cl_d)) begin turn_ons = turn_ons + 1; if (off_c < min_dead) min_dead = off_c; end
        off_a = (!ah && !al) ? off_a + 1 : 0;
        off_b = (!bh && !bl) ? off_b + 1 : 0;
        off_c = (!ch && !cl) ? off_c + 1 : 0;
        ah_d = ah; al_d = al; bh_d = bh; bl_d = bl; ch_d = ch; cl_d = cl;
    end

    // CSP following error (target applied by the sync unit vs encoder)
    integer fe, fe_max;
    reg     fe_on;
    initial begin fe_max = 0; fe_on = 1'b0; end
    always @(posedge clk) if (fe_on) begin
        fe = $signed(sp0) - $signed(fb_pos);
        if (fe < 0) fe = -fe;
        if (fe > fe_max) fe_max = fe;
    end

    // gates-off latency after a fault
    real t_fault_evt, gates_off_lat;
    reg  fault_armed;
    initial begin fault_armed = 1'b0; gates_off_lat = -1.0; end
    always @(posedge clk) if (fault_armed && !ah && !al && !bh && !bl && !ch && !cl) begin
        gates_off_lat = $realtime - t_fault_evt; fault_armed = 1'b0;
    end

    // trace: one line per 50 us sample
    always @(posedge clk) if (u_drv.u_core.done && trace_fd != 0)
        $fdisplay(trace_fd, "%0.2f %0d %0d %0.4f %0.4f %0.4f %0d %0d %0d %0d",
                  $realtime / 1000.0, u_drv.u_core.iq, u_drv.u_core.id,
                  u_motor.i_q * CODES_PER_A, u_motor.w_m * VEL_PER_RADS, u_motor.torque,
                  $signed(fb_pos), $signed(sp0), u_drv.u_core.iq_ref, fb_status);

    // ======================================================================
    // Test sequence
    // ======================================================================
    reg [31:0] v, v2;
    integer    k, acc_a, acc_b, sa, sb;
    real       r, err_deg, th_drv, vavg, tq, t0, t_rise;

    task avg_reg;          // average of n reads of a signed drive register
        input [7:0] off; input integer n; output real avg;
        integer j; reg [31:0] x; real a;
        begin
            a = 0.0;
            for (j = 0; j < n; j = j + 1) begin d_rd(off, x); a = a + $signed(x); wait_us(50); end
            avg = a / n;
        end
    endtask

    initial begin
        sum_fd = $fopen("sim/results/foc_summary.txt", "w");
        trace_fd = 0; n_pass = 0; n_fail = 0;
        s_start = 0; s_rw = 0; s_addr = 0; s_wdata = 0;
        d_start = 0; d_rw = 0; d_addr = 0; d_wdata = 0;
        rst_n = 1'b0; repeat (5) @(posedge clk); #1 rst_n = 1'b1; repeat (3) @(posedge clk);
        trace_fd = $fopen("sim/results/foc_trace.txt", "w");
        $fdisplay(trace_fd, "# t_us iq_meas id_meas iq_true_codes vel_true torque_Nm pos target iq_ref status");

        // ------------------------------------------------------------------
        $display("\n[1] IDs, defaults, register access");
        d_rd(`FOC_REG_ID_REG, v);     check(v == `FOC_ID_VALUE, "drive ID");
        d_rd(`FOC_REG_PERIOD, v);     check(v == 32'd5000, "PERIOD resets to 5000 (20 kHz)");
        d_rd(`FOC_REG_IQ_LIMIT, v);   check(v == 32'd0, "IQ_LIMIT resets to 0 (no torque)");
        d_rd(`FOC_REG_V_LIMIT, v);    check(v == 32'd0, "V_LIMIT resets to 0 (no voltage)");
        d_wr(`FOC_REG_TARGET_POS, 32'hFFFF_FF00);
        d_rd(`FOC_REG_TARGET_POS, v); check(v == 32'hFFFF_FF00, "signed target write/readback");
        d_wr(`FOC_REG_TARGET_POS, 32'd0);
        check(!ah && !al && !bh && !bl && !ch && !cl, "all gates off after reset");

        // ------------------------------------------------------------------
        $display("\n[2] Current-sense offset calibration (bridge off)");
        d_wr(`FOC_REG_CTRL, 32'h1);                    // carrier + ADC running, MODE_OFF
        wait_us(200);
        check(!ah && !al && !bh && !bl && !ch && !cl, "MODE_OFF: carrier running, bridge off");
        acc_a = 0; acc_b = 0;
        for (k = 0; k < 16; k = k + 1) begin
            d_rd(`FOC_REG_RAW_ADC, v); acc_a = acc_a + v[11:0]; acc_b = acc_b + v[27:16]; wait_us(50);
        end
        sa = (acc_a + 8) / 16; sb = (acc_b + 8) / 16;
        $display("        measured offsets A=%0d B=%0d (true 2055 / 2043)", sa, sb);
        check(sa == 2055 && sb == 2043, "offsets measured exactly");
        d_wr(`FOC_REG_I_OFFSET_A, sa);
        d_wr(`FOC_REG_I_OFFSET_B, sb);

        // drive tuning (derivation in README section 10.3)
        d_wr(`FOC_REG_KP_I, 32'd8360);  d_wr(`FOC_REG_KI_I, 32'd418);
        d_wr(`FOC_REG_KP_V, 32'd19660); d_wr(`FOC_REG_KI_V, 32'd123);
        d_wr(`FOC_REG_KP_P, 32'd150);   d_wr(`FOC_REG_POS_FF, 32'd0);   // master sends offsets
        d_wr(`FOC_REG_VEL_SPW, 32'd3072);                 // CSV set-point weight b = 0.75
        d_wr(`FOC_REG_DT_COMP, 32'd25);                   // DEADTIME / 2
        d_wr(`FOC_REG_IQ_LIMIT, 32'd320);                 // 2 A
        d_wr(`FOC_REG_VEL_LIMIT, 32'd120);
        d_wr(`FOC_REG_V_LIMIT, 32'd1000);
        d_wr(`FOC_REG_OC_LIMIT, 32'd1600);                // 10 A
        d_wr(`FOC_REG_FOLLOW_LIMIT, 32'd1000);
        d_wr(`FOC_REG_ELEC_SCALE, 32'd4096);              // 4 pole pairs, 16384 cpr
        d_wr(`FOC_REG_ALIGN_ID, 32'd160);                 // 1 A
        d_wr(`FOC_REG_BEMF_K, 32'd16364);                 // 4.0 counts / velocity unit

        // ------------------------------------------------------------------
        $display("\n[3] Encoder alignment");
        u_motor.b_visc = 2.0e-3;                          // test fixture: damped load so the rotor
                                                          // settles in ~15 ms (hardware: wait ~0.5 s)
        d_wr(`FOC_REG_MODE, `FOC_MODE_ALIGN);
        wait_us(25000);
        d_rd(`FOC_REG_ID, v);  $display("        id during align = %0d codes", $signed(v));
        check($signed(v) > 150 && $signed(v) < 170, "ALIGN: d current regulated to ALIGN_ID");
        d_rd(`FOC_REG_POS, v);
        d_wr(`FOC_REG_ENC_OFFSET, v);
        d_wr(`FOC_REG_TARGET_VEL, 32'd0);
        d_wr(`FOC_REG_MODE, `FOC_MODE_CSV);              // hold still, real angle now in use
        u_motor.b_visc = 5.0e-5;
        wait_us(2000);
        d_rd(`FOC_REG_THETA, v);
        th_drv  = v * 6.283185307179586 / 65536.0;
        r       = th_drv - u_motor.th_e;
        while (r >  3.141592653589793) r = r - 6.283185307179586;
        while (r < -3.141592653589793) r = r + 6.283185307179586;
        err_deg = r * 57.29577951308232;
        $display("        electrical angle error after alignment = %0.2f deg", err_deg);
        check(err_deg < 5.0 && err_deg > -5.0, "encoder aligned: |angle error| < 5 deg electrical");

        // ------------------------------------------------------------------
        $display("\n[4] CST: torque control, iq = 80 codes (0.5 A)");
        d_wr(`FOC_REG_TARGET_IQ, 32'd0);                 // (in CSV this is a torque offset)
        d_wr(`FOC_REG_MODE, `FOC_MODE_CST);
        wait_us(500);
        t0 = $realtime; t_rise = -1.0;
        d_wr(`FOC_REG_TARGET_IQ, 32'd80);                // clean 0 -> 80 code step
        while (t_rise < 0.0 && $realtime - t0 < 3_000_000.0) begin
            @(posedge clk);
            if (u_drv.u_core.iq >= 72) t_rise = $realtime - t0;
        end
        $display("        iq reached 90%% in %0.0f us", t_rise / 1000.0);
        check(t_rise > 0.0 && t_rise < 600_000.0, "current loop: 90% rise < 600 us");
        wait_us(1500);
        avg_reg(`FOC_REG_IQ, 10, vavg);
        tq = u_motor.torque;
        $display("        iq meas %0.1f codes, plant iq %0.1f codes, id %0.1f codes, torque %0.4f N m (Kt*0.5 A = %0.4f)",
                 vavg, u_motor.i_q * CODES_PER_A, u_motor.i_d * CODES_PER_A, tq, KT * 0.5);
        check(vavg > 76.0 && vavg < 84.0, "iq regulated to target (+-5%)");
        check(u_motor.i_d * CODES_PER_A > -6.0 && u_motor.i_d * CODES_PER_A < 6.0, "id held near 0 (field oriented)");
        check(tq > 0.95 * KT * 0.5 && tq < 1.05 * KT * 0.5, "motor torque = Kt * iq within 5%");

        // ------------------------------------------------------------------
        $display("\n[5] CSV: velocity 60 units (%0.1f rad/s)", 60.0 / VEL_PER_RADS);
        d_wr(`FOC_REG_TARGET_IQ, 32'd0);                 // torque offset off in CSV
        d_wr(`FOC_REG_TARGET_VEL, 32'd60);
        d_wr(`FOC_REG_MODE, `FOC_MODE_CSV);
        wait_us(15000);
        avg_reg(`FOC_REG_VEL, 20, vavg);
        $display("        velocity %0.2f units, plant %0.2f units", vavg, u_motor.w_m * VEL_PER_RADS);
        check(vavg > 58.8 && vavg < 61.2, "velocity regulated within 2%");
        check(u_motor.w_m * VEL_PER_RADS > 58.0 && u_motor.w_m * VEL_PER_RADS < 62.0, "true rotor speed matches");
        // load step
        r = 1.0e9;
        u_motor.t_load = 0.01;
        for (k = 0; k < 100; k = k + 1) begin
            wait_us(50);
            if (u_motor.w_m * VEL_PER_RADS < r) r = u_motor.w_m * VEL_PER_RADS;
        end
        $display("        load step 0.01 N m: speed dip to %0.2f units", r);
        check(r > 51.0, "load-step speed dip < 15%");
        wait_us(10000);
        avg_reg(`FOC_REG_VEL, 20, vavg);
        check(vavg > 58.8 && vavg < 61.2, "velocity recovers within 2% under load");

        // ------------------------------------------------------------------
        $display("\n[6] CSP through the sync unit (4096-count trapezoidal move)");
        d_wr(`FOC_REG_TARGET_VEL, 32'd0);
        wait_us(10000);                                  // come to rest (under load)
        s_wr(`SYNC_REG_CYCLE_NOM, 32'd25000);
        s_wr(`SYNC_REG_CAPTURE_SHIFT, 32'd200);
        s_wr(`SYNC_REG_PLL_CFG, (32'd32 << 8) | 32'd160);   // up to 32 clk per PWM period
        rtos_run = 1'b1;
        s_wr(`SYNC_REG_CTRL, 32'hB);                     // EN | PLL | IRQ
        wait (sp_valid === 1'b1);
        repeat (2) @(posedge sync0);
        d_wr(`FOC_REG_CTRL, (32'h1 << `FOC_CTRL_EN) | (32'h1 << `FOC_CTRL_SRC));
        fe_max = 0; fe_on = 1'b1;
        k = 0;
        while (k < 200) begin @(posedge sync0); k = k + 1; end   // 50 ms: move + settle
        fe_on = 1'b0;
        d_rd(`FOC_REG_POS, v);
        $display("        final position error %0d counts, max following error %0d counts",
                 $signed(sp0) - $signed(v), fe_max);
        check(sp0 == base_pos + 4096, "trajectory end point = start + 4096");
        check(($signed(sp0) - $signed(v)) <= 3 && ($signed(sp0) - $signed(v)) >= -3, "final position within 3 counts");
        check(fe_max < 150, "max following error during the move < 150 counts (3.3 deg)");
        check(locked, "PWM carrier phase-locked to SYNC0");
        d_rd(`FOC_REG_STATUS, v);
        check(v[`FOC_ST_RUNNING] && !v[`FOC_ST_FOLLOW], "running, no following-error fault");

        // ------------------------------------------------------------------
        $display("\n[7] Over-current trip");
        fault_armed = 1'b1; t_fault_evt = $realtime;
        d_wr(`FOC_REG_OC_LIMIT, 32'd10);                 // holding current under load > 10 codes
        wait_us(200);
        d_rd(`FOC_REG_STATUS, v);
        $display("        gates off %0.1f us after the limit was lowered", gates_off_lat / 1000.0);
        check(v[`FOC_ST_OC] && !v[`FOC_ST_RUNNING], "OC fault latched, bridge off");
        check(gates_off_lat >= 0.0 && gates_off_lat < 120_000.0, "gates off within 2 current samples");
        d_wr(`FOC_REG_OC_LIMIT, 32'd1600);
        d_wr(`FOC_REG_CTRL, 32'h7);                      // EN | FAULT_CLR | SRC
        wait_us(15000);
        d_rd(`FOC_REG_STATUS, v);
        check(v[`FOC_ST_RUNNING] && !v[`FOC_ST_OC], "cleared, running");
        d_rd(`FOC_REG_POS, v);
        check(($signed(sp0) - $signed(v)) <= 3 && ($signed(sp0) - $signed(v)) >= -3, "position recovered after restart");

        // ------------------------------------------------------------------
        $display("\n[8] RTOS stall -> sync fault -> drive stops");
        rtos_run = 1'b0;
        @(posedge sync_fault); t_fault_evt = $realtime; fault_armed = 1'b1;
        wait_us(10);
        $display("        gates off %0.1f ns after the sync fault", gates_off_lat);
        check(gates_off_lat >= 0.0 && gates_off_lat < 50.0, "gates off within 50 ns of the sync fault");
        d_rd(`FOC_REG_STATUS, v);
        check(v[`FOC_ST_EXT] && !v[`FOC_ST_RUNNING], "drive STATUS.EXT latched");

        // ------------------------------------------------------------------
        $display("\n[*] Gate monitors");
        $display("        %0d turn-ons, minimum dead time %0d cycles", turn_ons, min_dead);
        check(shoot == 0, "no shoot-through on any leg");
        check(turn_ons > 1000 && min_dead >= 50, "dead time >= DEADTIME on every turn-on");

        $fclose(trace_fd); trace_fd = 0;
        if (n_fail == 0) begin
            $display("\nPASS: all %0d FOC-drive checks passed", n_pass);
            $fdisplay(sum_fd, "RESULT PASS %0d %0d", n_pass, n_fail);
        end else begin
            $display("\nFAIL: %0d of %0d FOC-drive checks failed", n_fail, n_pass + n_fail);
            $fdisplay(sum_fd, "RESULT FAIL %0d %0d", n_pass, n_fail);
        end
        $fclose(sum_fd);
        $finish;
    end

endmodule
