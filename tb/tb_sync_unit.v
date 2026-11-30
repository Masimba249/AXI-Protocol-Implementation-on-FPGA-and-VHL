// ---------------------------------------------------------------------------
// tb_sync_unit.v
//
// System-level testbench for the fieldbus synchronization unit driving the
// converter controller -- the "FPGA owns the timing, RTOS owns the deadline"
// architecture:
//
//   SYNC0 model ---> axi_lite_sync_unit ---sp0[11:0]--> axi_lite_conv_ctrl_slave ---> buck plant
//   (250 us cycle,     ^  |irq    |pwm_trim     ^ fb: vmeas/duty/status   |  ^
//    +50 ppm drift,    |  v       +-------------+-------------------------+  | ADC (SPI)
//    +-20 ns jitter)  RTOS model (random ISR latency + compute time, AXI master)
//
// The RTOS is modelled as a task that wakes on the cycle interrupt after a
// random 1-20 us ISR latency, "computes" for a random 5-60 us, then reads
// the captured feedback, writes the next setpoint of a motion-style
// trajectory and commits it. Its timing varies by tens of microseconds per
// cycle; the checks prove that none of that variation reaches the plant.
//
// Checks:
//   [1] IDs, defaults, register access
//   [2] without phase lock the PWM carrier drifts against SYNC0 (the beat
//       the PLL has to remove)
//   [3] phase lock acquires and holds against drift + jitter
//   [4] trajectory run: setpoints applied at a fixed delay after SYNC0
//       regardless of RTOS timing, never mid-cycle, none lost or torn;
//       feedback captured at a fixed instant; COMMIT_LAT_MAX matches the
//       RTOS response time; output follows the trajectory
//   [5] commit landing in the same clk cycle as SYNC0 applies one edge later
//   [6] one RTOS overrun: setpoint held, counted, no fault
//   [7] RTOS stall: SP_FAULT after LATE_LIMIT cycles, converter gates off
//       within a few clk cycles, clean recovery
//   [8] SYNC0 loss: SYNC_LOST, converter stops, recovery + relock
// ---------------------------------------------------------------------------
`timescale 1ns/1ps
`include "axi_lite_defines.vh"
`include "conv_ctrl_defines.vh"
`include "sync_unit_defines.vh"

module tb_sync_unit;

    // ---------------- scenario constants -----------------------------------
    localparam real SYNC_PERIOD_NS = 250_000.0;   // 4 kHz cycle
    localparam real DRIFT_PPM      = 50.0;        // fieldbus clock vs local oscillator
    localparam integer JITTER_NS   = 20;          // SYNC0 edge jitter, +-
    localparam real SYNC_START_NS  = 103_457.0;   // arbitrary initial phase
    localparam real PWM_PERIOD_NS  = 10_000.0;

    localparam [31:0] CYCLE_NOM     = 32'd25_000;
    localparam [31:0] CAPTURE_SHIFT = 32'd500;    // capture + IRQ 5 us after SYNC0
    localparam [11:0] V_3V3 = 12'd1024, V_5V0 = 12'd1552;
    localparam integer TRAJ_CYCLES  = 40;         // 3.3 V -> 5.0 V over 10 ms

    localparam [31:0] SYNC_CTRL_RUN     = 32'h9;  // EN | IRQ_EN
    localparam [31:0] SYNC_CTRL_RUN_PLL = 32'hB;  // EN | PLL_EN | IRQ_EN
    localparam [31:0] CONV_CTRL_RUN     = 32'hB;  // EN | CL | VREF_SRC

    reg clk, rst_n;
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // ======================================================================
    // DUT + environment
    // ======================================================================
    // Two AXI masters: one for the sync unit (shared by the RTOS model and the
    // test sequence through a mutex), one for the converter.
    reg         s_start, s_rw; reg [31:0] s_addr, s_wdata; reg [3:0] s_wstrb;
    wire        s_busy, s_done; wire [31:0] s_rdata; wire [1:0] s_resp;
    reg         c_start, c_rw; reg [31:0] c_addr, c_wdata; reg [3:0] c_wstrb;
    wire        c_busy, c_done; wire [31:0] c_rdata; wire [1:0] c_resp;

    wire [31:0] sa_awaddr, sa_wdata, sa_araddr, sa_rdata; wire [3:0] sa_wstrb; wire [1:0] sa_bresp, sa_rresp;
    wire sa_awvalid, sa_awready, sa_wvalid, sa_wready, sa_bvalid, sa_bready, sa_arvalid, sa_arready, sa_rvalid, sa_rready;
    wire [31:0] ca_awaddr, ca_wdata, ca_araddr, ca_rdata; wire [3:0] ca_wstrb; wire [1:0] ca_bresp, ca_rresp;
    wire ca_awvalid, ca_awready, ca_wvalid, ca_wready, ca_bvalid, ca_bready, ca_arvalid, ca_arready, ca_rvalid, ca_rready;

    axi_lite_master_bfm u_bfm_sync (
        .clk (clk), .rst_n (rst_n), .start (s_start), .rw (s_rw), .addr (s_addr), .wdata (s_wdata), .wstrb (s_wstrb),
        .busy (s_busy), .done (s_done), .rdata (s_rdata), .resp (s_resp),
        .m_axi_awaddr (sa_awaddr), .m_axi_awvalid (sa_awvalid), .m_axi_awready (sa_awready),
        .m_axi_wdata (sa_wdata), .m_axi_wstrb (sa_wstrb), .m_axi_wvalid (sa_wvalid), .m_axi_wready (sa_wready),
        .m_axi_bresp (sa_bresp), .m_axi_bvalid (sa_bvalid), .m_axi_bready (sa_bready),
        .m_axi_araddr (sa_araddr), .m_axi_arvalid (sa_arvalid), .m_axi_arready (sa_arready),
        .m_axi_rdata (sa_rdata), .m_axi_rresp (sa_rresp), .m_axi_rvalid (sa_rvalid), .m_axi_rready (sa_rready));

    axi_lite_master_bfm u_bfm_conv (
        .clk (clk), .rst_n (rst_n), .start (c_start), .rw (c_rw), .addr (c_addr), .wdata (c_wdata), .wstrb (c_wstrb),
        .busy (c_busy), .done (c_done), .rdata (c_rdata), .resp (c_resp),
        .m_axi_awaddr (ca_awaddr), .m_axi_awvalid (ca_awvalid), .m_axi_awready (ca_awready),
        .m_axi_wdata (ca_wdata), .m_axi_wstrb (ca_wstrb), .m_axi_wvalid (ca_wvalid), .m_axi_wready (ca_wready),
        .m_axi_bresp (ca_bresp), .m_axi_bvalid (ca_bvalid), .m_axi_bready (ca_bready),
        .m_axi_araddr (ca_araddr), .m_axi_arvalid (ca_arvalid), .m_axi_arready (ca_arready),
        .m_axi_rdata (ca_rdata), .m_axi_rresp (ca_rresp), .m_axi_rvalid (ca_rvalid), .m_axi_rready (ca_rready));

    reg  sync0;
    wire irq, sync_fault, locked, sp_strobe, sp_valid;
    wire signed [1:0] pwm_trim;
    wire [31:0] sp0, sp1, sp2, sp3;

    wire        pwm_h, pwm_l, adc_trig, adc_cs_n, adc_sclk, adc_miso, adc_valid;
    wire [11:0] adc_data, plant_code, vmeas;
    wire [7:0]  conv_status;
    wire        period_start;
    wire [15:0] duty;

    pulldown (adc_miso);

    axi_lite_sync_unit u_sync (
        .clk (clk), .rst_n (rst_n),
        .s_axi_awaddr (sa_awaddr), .s_axi_awvalid (sa_awvalid), .s_axi_awready (sa_awready),
        .s_axi_wdata (sa_wdata), .s_axi_wstrb (sa_wstrb), .s_axi_wvalid (sa_wvalid), .s_axi_wready (sa_wready),
        .s_axi_bresp (sa_bresp), .s_axi_bvalid (sa_bvalid), .s_axi_bready (sa_bready),
        .s_axi_araddr (sa_araddr), .s_axi_arvalid (sa_arvalid), .s_axi_arready (sa_arready),
        .s_axi_rdata (sa_rdata), .s_axi_rresp (sa_rresp), .s_axi_rvalid (sa_rvalid), .s_axi_rready (sa_rready),
        .sync0 (sync0),
        .fb0 ({20'd0, vmeas}), .fb1 ({16'd0, duty}), .fb2 ({24'd0, conv_status}), .fb3 (32'd0),
        .sp0 (sp0), .sp1 (sp1), .sp2 (sp2), .sp3 (sp3),
        .sp_strobe (sp_strobe), .sp_valid (sp_valid), .irq (irq), .fault (sync_fault),
        .pwm_period (16'd1000), .pwm_period_start (period_start), .pwm_trim (pwm_trim), .locked (locked));

    axi_lite_conv_ctrl_slave u_conv (
        .clk (clk), .rst_n (rst_n),
        .s_axi_awaddr (ca_awaddr), .s_axi_awvalid (ca_awvalid), .s_axi_awready (ca_awready),
        .s_axi_wdata (ca_wdata), .s_axi_wstrb (ca_wstrb), .s_axi_wvalid (ca_wvalid), .s_axi_wready (ca_wready),
        .s_axi_bresp (ca_bresp), .s_axi_bvalid (ca_bvalid), .s_axi_bready (ca_bready),
        .s_axi_araddr (ca_araddr), .s_axi_arvalid (ca_arvalid), .s_axi_arready (ca_arready),
        .s_axi_rdata (ca_rdata), .s_axi_rresp (ca_rresp), .s_axi_rvalid (ca_rvalid), .s_axi_rready (ca_rready),
        .adc_data (adc_data), .adc_valid (adc_valid), .adc_trig (adc_trig), .ocp_n (1'b1),
        .pwm_h (pwm_h), .pwm_l (pwm_l), .status_o (conv_status), .vmeas_o (vmeas),
        .period_trim (pwm_trim), .ext_fault (sync_fault), .vref_ext (sp0[11:0]),
        .period_start_o (period_start), .duty_o (duty));

    conv_adc_ad7476 #(.HALF_DIV(8)) u_adc (
        .clk (clk), .rst_n (rst_n), .trigger (adc_trig),
        .adc_cs_n (adc_cs_n), .adc_sclk (adc_sclk), .adc_miso (adc_miso),
        .data (adc_data), .valid (adc_valid), .busy ());
    ad7476_model u_adc_chip (.cs_n (adc_cs_n), .sclk (adc_sclk), .analog_code (plant_code), .sdata (adc_miso));
    buck_plant_model u_plant (.clk (clk), .hs_on (pwm_h), .ls_on (pwm_l), .adc_code (plant_code));

    // ======================================================================
    // Checks
    // ======================================================================
    integer n_pass, n_fail, sum_fd, trace_fd;
    task check;
        input            cond;
        input [8*72-1:0] name;
        begin
            if (cond) begin n_pass = n_pass + 1; $display("  PASS  %0s", name); $fdisplay(sum_fd, "PASS %0s", name); end
            else      begin n_fail = n_fail + 1; $display("  FAIL  %0s", name); $fdisplay(sum_fd, "FAIL %0s", name); end
        end
    endtask

    // ======================================================================
    // AXI helpers. The sync-unit master is shared by two processes (test
    // sequence and RTOS model), so its task is automatic and guarded by a
    // mutex -- like two RTOS tasks sharing one peripheral bus.
    // ======================================================================
    reg s_lock;
    initial s_lock = 1'b0;

    task automatic s_xfer;
        input         rw;
        input  [7:0]  off;
        input  [31:0] data;
        output [31:0] rd;
        output [1:0]  resp;
        integer to;
        begin
            @(posedge clk); #1;
            while (s_lock) begin @(posedge clk); #1; end
            s_lock = 1'b1;
            s_rw = rw; s_addr = `SYNC_BASE + off; s_wdata = data; s_wstrb = 4'hF; s_start = 1'b1;
            @(posedge clk); #1 s_start = 1'b0;
            to = 0;
            while (!s_done && to < 1000) begin @(posedge clk); #1 to = to + 1; end
            if (to >= 1000) begin $display("ERROR: sync AXI timeout"); $finish; end
            rd = s_rdata; resp = s_resp;
            s_lock = 1'b0;
        end
    endtask

    task automatic s_wr;
        input [7:0] off; input [31:0] data;
        reg [31:0] d; reg [1:0] r;
        begin s_xfer(1'b1, off, data, d, r); end
    endtask

    task automatic s_rd;
        input [7:0] off; output [31:0] data;
        reg [1:0] r;
        begin s_xfer(1'b0, off, 32'h0, data, r); end
    endtask

    task c_xfer;
        input         rw;
        input  [7:0]  off;
        input  [31:0] data;
        output [31:0] rd;
        integer to;
        begin
            @(posedge clk); #1;
            c_rw = rw; c_addr = `CONV_BASE + off; c_wdata = data; c_wstrb = 4'hF; c_start = 1'b1;
            @(posedge clk); #1 c_start = 1'b0;
            to = 0;
            while (!c_done && to < 1000) begin @(posedge clk); #1 to = to + 1; end
            if (to >= 1000) begin $display("ERROR: conv AXI timeout"); $finish; end
            rd = c_rdata;
        end
    endtask
    reg [31:0] c_tmp;
    task c_wr; input [7:0] off; input [31:0] data; begin c_xfer(1'b1, off, data, c_tmp); end endtask
    task c_rd; input [7:0] off; output [31:0] data; begin c_xfer(1'b0, off, 32'h0, data); end endtask

    task wait_us; input integer us; begin repeat (us * 100) @(posedge clk); end endtask
    task wait_cycles; input integer n; integer k; begin for (k = 0; k < n; k = k + 1) @(posedge sync0); end endtask

    // ======================================================================
    // SYNC0 generator: drifting + jittery, can be switched off
    // ======================================================================
    integer seed;
    reg     sync_gen_en;
    real    t_sync_last, next_ideal, t_ideal_last;
    integer n_sync, jit;

    initial begin
        seed = 20261130;
        if ($value$plusargs("seed=%d", seed)) $display("SYNC0 / RTOS random seed = %0d", seed);
        sync0 = 1'b0; sync_gen_en = 1'b1; n_sync = 0; t_sync_last = 0.0;
        next_ideal = SYNC_START_NS;
        forever begin
            jit = $random(seed) % (JITTER_NS + 1);          // -JITTER..+JITTER ns
            #(next_ideal + jit - $realtime);
            if (sync_gen_en) begin
                sync0 = 1'b1; t_sync_last = $realtime; t_ideal_last = next_ideal; n_sync = n_sync + 1;
                #1000 sync0 = 1'b0;
            end
            next_ideal = next_ideal + SYNC_PERIOD_NS * (1.0 + DRIFT_PPM * 1.0e-6);
        end
    end

    // ======================================================================
    // RTOS model
    // ======================================================================
    reg     rtos_run;
    integer overrun_req;          // > 0: next activation takes 300 us (misses an edge)
    integer traj_k, tag;
    reg [11:0] traj_from, traj_to, sp_now;
    real    t_wake, rt_resp, rt_resp_max, rt_resp_min;
    integer isr_ns, comp_ns;
    reg [31:0] fb_v;

    function [11:0] traj_point;
        input integer k;
        begin
            if (k >= TRAJ_CYCLES) traj_point = traj_to;
            else traj_point = traj_from + ((traj_to - traj_from) * k) / TRAJ_CYCLES;
        end
    endfunction

    initial begin
        rtos_run = 1'b0; overrun_req = 0; traj_k = 0; tag = 0;
        traj_from = V_3V3; traj_to = V_3V3;
        rt_resp_max = 0.0; rt_resp_min = 1.0e12;
        wait (rst_n === 1'b1);
        forever begin
            wait (irq === 1'b1 && rtos_run);
            t_wake = $realtime;
            isr_ns  = 1000 + ({$random(seed)} % 19001);     // 1-20 us interrupt latency
            comp_ns = 5000 + ({$random(seed)} % 55001);     // 5-60 us task execution
            if (overrun_req > 0) begin
                isr_ns = 300_000; comp_ns = 0;              // overrun: > one cycle
                overrun_req = overrun_req - 1;
            end
            #(isr_ns);
            s_wr(`SYNC_REG_IRQ_ACK, 32'h1);
            #(comp_ns);
            s_rd(`SYNC_REG_FB0, fb_v);                       // measured output (unused by the
                                                             // profile, but read like a real task)
            if (rtos_run) begin                              // (test may pause the task)
                sp_now = traj_point(traj_k);
                traj_k = traj_k + 1;
                tag    = tag + 1;
                s_wr(`SYNC_REG_SP0, {20'd0, sp_now});
                s_wr(`SYNC_REG_SP1, tag);
                s_wr(`SYNC_REG_COMMIT, 32'h1);
                rt_resp = $realtime - t_sync_last;
                if (rt_resp > rt_resp_max) rt_resp_max = rt_resp;
                if (rt_resp < rt_resp_min) rt_resp_min = rt_resp;
            end
            @(posedge clk);
        end
    end

    // ======================================================================
    // Monitors
    // ======================================================================
    // (a) setpoint apply delay after SYNC0 + tag continuity
    real    ap_min, ap_max, d;
    integer n_apply, tag_err, last_tag;
    // (b) converter reference changes outside the apply window
    integer vref_mid_cycle;
    reg [11:0] vref_prev;
    // (c) feedback capture / IRQ delay after SYNC0
    real    cap_min, cap_max;
    integer n_cap;
    reg     irq_d;
    // (d) PWM carrier phase vs SYNC0
    real    t_ps, ph;
    // (e) gates-off latency after a sync fault
    real    t_fault;
    real    gates_off_lat;
    reg     fault_d;

    task stats_reset;
        begin
            ap_min = 1.0e12; ap_max = -1.0e12; n_apply = 0; tag_err = 0;
            cap_min = 1.0e12; cap_max = -1.0e12; n_cap = 0;
            vref_mid_cycle = 0;
        end
    endtask

    initial begin
        stats_reset; last_tag = 0; irq_d = 0; t_ps = 0.0; ph = 0.0; fault_d = 0;
        vref_prev = 12'd0; t_fault = -1.0; gates_off_lat = -1.0;
    end

    always @(posedge clk) begin
        if (sp_strobe) begin
            d = $realtime - t_sync_last;
            if (d < ap_min) ap_min = d;
            if (d > ap_max) ap_max = d;
            n_apply = n_apply + 1;
            if (last_tag != 0 && sp1 != last_tag + 1) tag_err = tag_err + 1;
            last_tag = sp1;
        end
        if (u_conv.vref_sel != vref_prev) begin
            if ($realtime - t_sync_last > 100.0) vref_mid_cycle = vref_mid_cycle + 1;
            vref_prev = u_conv.vref_sel;
        end
        if (u_sync.irq_pend && !irq_d) begin
            d = $realtime - t_sync_last;
            if (d < cap_min) cap_min = d;
            if (d > cap_max) cap_max = d;
            n_cap = n_cap + 1;
        end
        irq_d = u_sync.irq_pend;
        if (period_start) t_ps = $realtime;
        if (sync_fault && !fault_d) begin t_fault = $realtime; gates_off_lat = -1.0; end
        if (t_fault > 0.0 && gates_off_lat < 0.0 && !pwm_h && !pwm_l && $realtime > t_fault)
            gates_off_lat = $realtime - t_fault;
        fault_d = sync_fault;
    end

    // PWM phase at each SYNC0 edge: time since the last carrier period start,
    // wrapped into (-P/2, P/2]  (negative = period start comes after SYNC0)
    // ...and against the master's ideal (jitter-free) time grid, which is what
    // multi-axis coordination actually depends on
    real ph_min, ph_max, ph_first, phi, phi_min, phi_max;
    integer n_ph;
    task ph_reset; begin ph_min = 1.0e12; ph_max = -1.0e12; phi_min = 1.0e12; phi_max = -1.0e12; n_ph = 0; end endtask
    initial ph_reset;

    always @(posedge sync0) begin
        ph = $realtime - t_ps;
        while (ph > PWM_PERIOD_NS / 2.0) ph = ph - PWM_PERIOD_NS;
        if (n_ph == 0) ph_first = ph;
        if (ph < ph_min) ph_min = ph;
        if (ph > ph_max) ph_max = ph;
        phi = t_ideal_last - t_ps;
        while (phi > PWM_PERIOD_NS / 2.0) phi = phi - PWM_PERIOD_NS;
        if (phi < phi_min) phi_min = phi;
        if (phi > phi_max) phi_max = phi;
        n_ph = n_ph + 1;
        if (trace_fd != 0)
            $fdisplay(trace_fd, "%0d %0.3f %0.1f %0d %0d %0d %0.5f %0d %0d",
                      n_sync, $realtime / 1000.0, ph, locked, u_sync.phase_err,
                      sp0[11:0], u_plant.v_out, u_sync.late_cnt, sync_fault);
    end

    // ======================================================================
    // Test sequence
    // ======================================================================
    reg [31:0] v, v2;
    real       vavg;
    integer    k;
    reg [11:0] held;

    task avg_vout;
        output real avg;
        integer j; real acc;
        begin
            acc = 0.0;
            for (j = 0; j < 20000; j = j + 1) begin @(posedge clk); acc = acc + u_plant.v_out; end
            avg = acc / 20000.0;
        end
    endtask

    initial begin
        sum_fd   = $fopen("sim/results/sync_summary.txt", "w");
        trace_fd = 0;
        n_pass = 0; n_fail = 0;
        s_start = 0; s_rw = 0; s_addr = 0; s_wdata = 0; s_wstrb = 0;
        c_start = 0; c_rw = 0; c_addr = 0; c_wdata = 0; c_wstrb = 0;

        rst_n = 1'b0;
        repeat (5) @(posedge clk);
        #1 rst_n = 1'b1;
        repeat (3) @(posedge clk);

        trace_fd = $fopen("sim/results/sync_trace.txt", "w");
        $fdisplay(trace_fd, "# cycle t_us pwm_phase_ns locked phase_err_clk sp0 vout_V late_cnt fault");

        // ------------------------------------------------------------------
        $display("\n[1] IDs, defaults, register access");
        s_rd(`SYNC_REG_ID, v);          check(v == `SYNC_ID_VALUE, "sync unit ID");
        s_rd(`SYNC_REG_CYCLE_NOM, v);   check(v == 32'd100_000,    "CYCLE_NOM resets to 1 ms");
        s_rd(`SYNC_REG_LATE_LIMIT, v);  check(v == 32'd3,          "LATE_LIMIT resets to 3");
        s_rd(`SYNC_REG_STATUS, v);      check(v == 32'd0,          "STATUS resets to 0");
        s_wr(`SYNC_REG_SP2, 32'hDEAD_BEEF);
        s_rd(`SYNC_REG_SP2, v);         check(v == 32'hDEAD_BEEF,  "setpoint shadow write/readback");
        check(sp2 == 32'd0, "shadow write does not reach the active setpoint");
        s_wr(`SYNC_REG_SYNC_TS, 32'h1234);
        s_rd(`SYNC_REG_SYNC_TS, v);     check(v == 32'd0, "write to read-only register ignored");
        s_rd(`SYNC_REG_TS_NOW, v);  s_rd(`SYNC_REG_TS_NOW, v2);
        check(v2 > v, "free-running timestamp advances");

        // configure sync unit (no PLL yet) and start the RTOS task
        s_wr(`SYNC_REG_CYCLE_NOM,     CYCLE_NOM);
        s_wr(`SYNC_REG_CAPTURE_SHIFT, CAPTURE_SHIFT);
        s_wr(`SYNC_REG_PLL_CFG,       32'd16);
        s_wr(`SYNC_REG_SP2,           32'd0);
        rtos_run = 1'b1;
        s_wr(`SYNC_REG_CTRL, SYNC_CTRL_RUN);
        wait_cycles(3);
        s_rd(`SYNC_REG_STATUS, v);
        check(v[`SYNC_ST_ACTIVE] && v[`SYNC_ST_SP_VALID], "SYNC0 received, RTOS commits applied");
        check(sp0[11:0] == V_3V3, "active setpoint SP0 = 3.3 V code");

        // configure + start the converter, reference taken from SP0
        c_wr(`CONV_REG_PERIOD, 32'd1000);  c_wr(`CONV_REG_DEADTIME, 32'd10);
        c_wr(`CONV_REG_DUTY_MAX, 32'd900); c_wr(`CONV_REG_OVP_LIMIT, 32'd1862);
        c_wr(`CONV_REG_KP, 32'd128);       c_wr(`CONV_REG_KI, 32'd20);
        c_wr(`CONV_REG_RAMP_STEP, 32'd8);  c_wr(`CONV_REG_FF_GAIN, 32'd1250);
        c_wr(`CONV_REG_CTRL, CONV_CTRL_RUN);

        // ------------------------------------------------------------------
        $display("\n[2] Free-running PWM vs SYNC0 (phase lock off)");
        wait_cycles(4);
        ph_reset;
        wait_cycles(16);
        $display("        carrier phase moved %0.1f ns over 16 cycles (%0.1f .. %0.1f ns)",
                 ph - ph_first, ph_min, ph_max);
        check((ph - ph_first) > 100.0 || (ph - ph_first) < -100.0,
              "without phase lock the PWM drifts against SYNC0 (> 100 ns / 16 cycles)");

        // ------------------------------------------------------------------
        $display("\n[3] Phase lock");
        s_wr(`SYNC_REG_CTRL, SYNC_CTRL_RUN_PLL);
        k = 0;
        while (!locked && k < 200) begin @(posedge sync0); k = k + 1; end
        $display("        locked after %0d SYNC0 cycles", k);
        check(locked, "PLL locks to SYNC0 (within 200 cycles)");
        wait_cycles(8);
        ph_reset;
        wait_cycles(32);
        $display("        locked carrier phase vs SYNC0 edge : %0.1f .. %0.1f ns (SYNC0 jitter +-%0d ns, drift %0.0f ppm)",
                 ph_min, ph_max, JITTER_NS, DRIFT_PPM);
        $display("        locked carrier phase vs ideal grid : %0.1f .. %0.1f ns", phi_min, phi_max);
        check(locked, "PLL stays locked under drift + jitter");
        check(phi_max - phi_min < 60.0, "carrier phase vs master time grid: spread < 60 ns");
        check(ph_max < 100.0 && ph_min > -100.0, "carrier period start within 100 ns of every SYNC0 edge");

        // ------------------------------------------------------------------
        $display("\n[4] Trajectory 3.3 V -> 5.0 V with a jittery RTOS");
        s_wr(`SYNC_REG_CTRL, SYNC_CTRL_RUN_PLL | (32'h1 << `SYNC_CTRL_STATS_CLR));
        stats_reset;
        rt_resp_max = 0.0; rt_resp_min = 1.0e12;
        traj_from = V_3V3; traj_to = V_5V0; traj_k = 0;
        wait_cycles(TRAJ_CYCLES + 20);
        $display("        RTOS commit time after SYNC0: %0.1f .. %0.1f us", rt_resp_min / 1000.0, rt_resp_max / 1000.0);
        $display("        setpoint applied %0.1f .. %0.1f ns after SYNC0 (%0d cycles)", ap_min, ap_max, n_apply);
        $display("        feedback captured / IRQ %0.1f .. %0.1f ns after SYNC0", cap_min, cap_max);
        check(rt_resp_max - rt_resp_min > 20_000.0, "RTOS response time varies by > 20 us (test is meaningful)");
        check(n_apply >= TRAJ_CYCLES && tag_err == 0, "every commit applied once, in order (no lost or torn setpoints)");
        check(ap_max - ap_min <= 12.0, "setpoint apply instant: jitter <= 1 clk regardless of RTOS timing");
        check(ap_max < 60.0, "setpoint applied < 60 ns after SYNC0");
        check(vref_mid_cycle == 0, "converter reference never changes mid-cycle");
        check(cap_max - cap_min <= 12.0 && cap_min >= CAPTURE_SHIFT * 10.0,
              "feedback capture at SYNC0 + CAPTURE_SHIFT, jitter <= 1 clk");
        s_rd(`SYNC_REG_COMMIT_LAT_MAX, v);
        $display("        COMMIT_LAT_MAX = %0d clk = %0.1f us", v, v / 100.0);
        check((v * 10.0 > rt_resp_max - 500.0) && (v * 10.0 < rt_resp_max + 500.0),
              "COMMIT_LAT_MAX matches the RTOS worst-case response (+-0.5 us)");
        s_rd(`SYNC_REG_LATE_CNT, v);    check(v == 0, "no late cycles");
        s_rd(`SYNC_REG_PERIOD_MIN, v);  s_rd(`SYNC_REG_PERIOD_MAX, v2);
        $display("        measured SYNC0 period %0d .. %0d clk", v, v2);
        check(v >= 24_995 && v2 <= 25_007, "SYNC0 period statistics match drift + jitter");
        check(sp0[11:0] == V_5V0, "trajectory end point applied");
        avg_vout(vavg);
        $display("        Vout = %0.4f V", vavg);
        check(vavg > 4.95 && vavg < 5.05, "converter output follows trajectory to 5.0 V");
        check(locked, "PLL still locked");

        // ------------------------------------------------------------------
        $display("\n[5] COMMIT in the same clk cycle as the SYNC0 edge");
        rtos_run = 1'b0;
        @(posedge sync0);                       // let any in-flight RTOS write finish
        wait_us(100);
        s_wr(`SYNC_REG_SP0, {20'd0, V_5V0});
        tag = tag + 1;                          // keep the RTOS sequence numbering
        s_wr(`SYNC_REG_SP1, tag);
        @(posedge clk);
        while (!u_sync.sync_edge) @(posedge clk);
        #1 force u_sync.commit_wr = 1'b1;       // commit pulse exactly on the edge cycle
        @(posedge clk); #1 release u_sync.commit_wr;
        check(!sp_strobe, "same-cycle commit not applied at this edge");
        check(u_sync.commit_pend, "same-cycle commit pending for the next edge");
        @(posedge sync0); repeat (10) @(posedge clk);
        check(sp1 == tag, "same-cycle commit applied at the following edge");
        rtos_run = 1'b1;
        wait_cycles(4);

        // ------------------------------------------------------------------
        $display("\n[6] Single RTOS overrun");
        s_rd(`SYNC_REG_LATE_CNT, v2);
        held = sp0[11:0];
        overrun_req = 1;
        wait_cycles(4);
        s_rd(`SYNC_REG_LATE_CNT, v);
        check(v == v2 + 1, "overrun counted as exactly one late cycle");
        s_rd(`SYNC_REG_STATUS, v);
        check(!v[`SYNC_ST_SP_FAULT] && conv_status[`CONV_ST_RUNNING], "one late cycle: no fault, converter keeps running");
        check(tag_err == 0, "setpoint held across the late cycle, sequence intact");

        // ------------------------------------------------------------------
        $display("\n[7] RTOS stall -> SP_FAULT");
        rtos_run = 1'b0;
        wait_cycles(5);
        s_rd(`SYNC_REG_STATUS, v);
        check(v[`SYNC_ST_SP_FAULT], "SP_FAULT latched after LATE_LIMIT missed cycles");
        check(conv_status[`CONV_ST_EXT] && !conv_status[`CONV_ST_RUNNING], "converter stopped on sync fault (STATUS.EXT)");
        $display("        gates off %0.1f ns after the fault", gates_off_lat);
        check(gates_off_lat >= 0.0 && gates_off_lat <= 50.0, "gates off within 50 ns of the fault");
        // recovery: RTOS back, clear sync fault, then converter fault
        traj_from = V_5V0; traj_to = V_5V0; traj_k = 0;
        rtos_run = 1'b1;
        s_wr(`SYNC_REG_CTRL, SYNC_CTRL_RUN_PLL | (32'h1 << `SYNC_CTRL_FAULT_CLR));
        wait_cycles(2);
        c_wr(`CONV_REG_CTRL, CONV_CTRL_RUN | (32'h1 << `CONV_CTRL_FCLR));
        wait_cycles(40);
        s_rd(`SYNC_REG_STATUS, v);
        check(!v[`SYNC_ST_SP_FAULT] && v[`SYNC_ST_LOCKED], "sync fault cleared, PLL relocked");
        check(conv_status[`CONV_ST_RUNNING] && !conv_status[`CONV_ST_EXT], "converter running again");
        avg_vout(vavg);
        check(vavg > 4.95 && vavg < 5.05, "output back at 5.0 V after recovery");

        // ------------------------------------------------------------------
        $display("\n[8] SYNC0 loss");
        sync_gen_en = 1'b0;
        wait_us(500);                             // 2 cycles
        s_rd(`SYNC_REG_STATUS, v);
        check(v[`SYNC_ST_SYNC_LOST] && !v[`SYNC_ST_ACTIVE], "SYNC_LOST latched after 1.5 x CYCLE_NOM");
        check(!conv_status[`CONV_ST_RUNNING] && !pwm_h && !pwm_l, "converter stopped, gates off");
        sync_gen_en = 1'b1;
        wait_cycles(3);
        s_wr(`SYNC_REG_CTRL, SYNC_CTRL_RUN_PLL | (32'h1 << `SYNC_CTRL_FAULT_CLR));
        wait_cycles(2);
        c_wr(`CONV_REG_CTRL, CONV_CTRL_RUN | (32'h1 << `CONV_CTRL_FCLR));
        wait_cycles(40);
        s_rd(`SYNC_REG_STATUS, v);
        check(v[`SYNC_ST_ACTIVE] && v[`SYNC_ST_LOCKED] && !v[`SYNC_ST_SYNC_LOST], "SYNC0 back: active and relocked");
        avg_vout(vavg);
        check(conv_status[`CONV_ST_RUNNING] && vavg > 4.95 && vavg < 5.05, "converter back in regulation");

        // ------------------------------------------------------------------
        $fclose(trace_fd); trace_fd = 0;
        if (n_fail == 0) begin
            $display("\nPASS: all %0d sync-unit checks passed", n_pass);
            $fdisplay(sum_fd, "RESULT PASS %0d %0d", n_pass, n_fail);
        end else begin
            $display("\nFAIL: %0d of %0d sync-unit checks failed", n_fail, n_pass + n_fail);
            $fdisplay(sum_fd, "RESULT FAIL %0d %0d", n_pass, n_fail);
        end
        $fclose(sum_fd);
        $finish;
    end

endmodule
