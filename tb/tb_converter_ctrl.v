// ---------------------------------------------------------------------------
// tb_converter_ctrl.v
//
// Closed-loop, self-checking testbench for the converter-control slave.
//
//   axi_lite_master_bfm --AXI4-Lite--> axi_lite_conv_ctrl_slave --pwm_h/l--> buck_plant_model
//                                             ^        |adc_trig                 |
//                                             |        v                         | adc_code
//                                        adc_data  conv_adc_ad7476 <--SPI--> ad7476_model
//
// Everything between the AXI port and the power stage is the real RTL
// (including the SPI ADC reader), so the loop is closed through the same
// path it would be on hardware. The power stage is a switching (not
// averaged) buck model: 12 V in, 10 uH / 47 uF, 5 ohm load, 100 kHz PWM.
//
// Test sequence (each step adds PASS/FAIL checks):
//   1. ID + reset defaults
//   2. register access: readback, byte strobes, SLVERR, RO write ignored
//   3. open-loop operation at a fixed duty
//   4. closed-loop soft-start to 5.0 V (overshoot, accuracy, ripple)
//   5. load step 5 ohm -> 2.5 ohm (dip + recovery)
//   6. reference step 5.0 V -> 3.3 V
//   7. over-voltage protection trip + fault clear + pre-biased restart
//   8. over-current (ocp_n) trip + fault clear + pre-biased restart
//   9. ADC-timeout watchdog trip + fault clear + pre-biased restart
//  and continuously: shoot-through / dead-time monitor on pwm_h/pwm_l.
//
// Outputs:
//   sim/results/conv_trace.txt   one line per ADC sample (for plotting)
//   sim/results/conv_summary.txt PASS/FAIL per check
//   sim/results/conv_wave.vcd    waveforms (controller + ADC, not plant reals)
// ---------------------------------------------------------------------------
`timescale 1ns/1ps
`include "axi_lite_defines.vh"
`include "conv_ctrl_defines.vh"

module tb_converter_ctrl #(
    // Loop gains (Q4.12). Overridable from the command line, e.g.
    //   iverilog -Ptb_converter_ctrl.KI=16 ...
    parameter [15:0] KP = 16'd128,   // 0.031 duty-counts per code of error
    parameter [15:0] KI = 16'd20     // 0.0049 duty-counts per code per sample
);

    // ---------------- plant / scaling constants (must match plant params) --
    localparam real VIN        = 12.0;
    localparam real CODE_PER_V = 0.25 / 3.3 * 4096.0;    // ~310.3 codes / V

    localparam [11:0] VREF_5V0 = 12'd1552;   // 5.00 V
    localparam [11:0] VREF_3V3 = 12'd1024;   // 3.30 V
    localparam [11:0] OVP_6V0  = 12'd1862;   // 6.00 V

    localparam [15:0] PERIOD   = 16'd1000;   // 100 kHz
    localparam [7:0]  DEADTIME = 8'd10;      // 100 ns
    localparam [15:0] DUTY_MAX = 16'd900;
    localparam [11:0] RAMP     = 12'd8;      // codes / sample -> ~2 ms soft-start
    // Duty preload gain, Q4.12. Ideal-switch value is PERIOD / (VIN in ADC
    // codes) = 1000*4096/(12*310.3) ~= 1100; calibrated ~14% higher because
    // start-up runs in diode emulation, where the 0.7 V body-diode drop
    // needs extra duty to hold a pre-biased output.
    localparam [15:0] FF_GAIN  = 16'd1250;
    localparam integer SETTLE_US = 5000;     // settle time after a disturbance

    reg clk;
    reg rst_n;

    initial clk = 1'b0;
    always #5 clk = ~clk;   // 100 MHz

    // ---------------- BFM command interface --------------------------------
    reg         cmd_start, cmd_rw;
    reg  [31:0] cmd_addr, cmd_wdata;
    reg  [3:0]  cmd_wstrb;
    wire        cmd_busy, cmd_done;
    wire [31:0] cmd_rdata;
    wire [1:0]  cmd_resp;

    wire [31:0] awaddr, wdata, araddr, rdata;
    wire [3:0]  wstrb;
    wire [1:0]  bresp, rresp;
    wire awvalid, awready, wvalid, wready, bvalid, bready;
    wire arvalid, arready, rvalid, rready;

    // ---------------- converter signals ------------------------------------
    wire        pwm_h, pwm_l, adc_trig;
    wire        adc_cs_n, adc_sclk;
    wire        adc_miso;
    wire [11:0] adc_data;
    wire        adc_valid;
    wire [11:0] plant_code;
    wire [7:0]  status;
    wire [11:0] vmeas;

    reg         ocp_n;
    reg         adc_kill;        // test hook: drop ADC samples (watchdog test)

    pulldown (adc_miso);         // SDATA is high-Z between conversions

    // ---------------- DUT + environment ------------------------------------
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

    axi_lite_conv_ctrl_slave u_dut (
        .clk (clk), .rst_n (rst_n),
        .s_axi_awaddr (awaddr), .s_axi_awvalid (awvalid), .s_axi_awready (awready),
        .s_axi_wdata (wdata), .s_axi_wstrb (wstrb), .s_axi_wvalid (wvalid), .s_axi_wready (wready),
        .s_axi_bresp (bresp), .s_axi_bvalid (bvalid), .s_axi_bready (bready),
        .s_axi_araddr (araddr), .s_axi_arvalid (arvalid), .s_axi_arready (arready),
        .s_axi_rdata (rdata), .s_axi_rresp (rresp), .s_axi_rvalid (rvalid), .s_axi_rready (rready),
        .adc_data (adc_data), .adc_valid (adc_valid & ~adc_kill), .adc_trig (adc_trig),
        .ocp_n (ocp_n),
        .pwm_h (pwm_h), .pwm_l (pwm_l),
        .status_o (status), .vmeas_o (vmeas),
        .period_trim (2'sb00), .ext_fault (1'b0), .vref_ext (12'd0),
        .period_start_o (), .duty_o ()
    );

    conv_adc_ad7476 #(.HALF_DIV(8)) u_adc (
        .clk (clk), .rst_n (rst_n), .trigger (adc_trig),
        .adc_cs_n (adc_cs_n), .adc_sclk (adc_sclk), .adc_miso (adc_miso),
        .data (adc_data), .valid (adc_valid), .busy ()
    );

    ad7476_model u_adc_chip (
        .cs_n (adc_cs_n), .sclk (adc_sclk), .analog_code (plant_code), .sdata (adc_miso)
    );

    buck_plant_model #(.VIN(VIN)) u_plant (
        .clk (clk), .hs_on (pwm_h), .ls_on (pwm_l), .adc_code (plant_code)
    );

    // ======================================================================
    // Check bookkeeping
    // ======================================================================
    integer n_pass, n_fail;
    integer sum_fd, trace_fd;

    task check;
        input        cond;
        input [8*72-1:0] name;
        begin
            if (cond) begin
                n_pass = n_pass + 1;
                $display("  PASS  %0s", name);
                $fdisplay(sum_fd, "PASS %0s", name);
            end else begin
                n_fail = n_fail + 1;
                $display("  FAIL  %0s", name);
                $fdisplay(sum_fd, "FAIL %0s", name);
            end
        end
    endtask

    // ======================================================================
    // AXI4-Lite helpers (drive just after the edge -- same race-free idiom
    // as tb_axi_stream_fifo.v)
    // ======================================================================
    task axi_xfer;
        input         rw;
        input  [31:0] addr;
        input  [31:0] data;
        input  [3:0]  strb;
        output [31:0] rd;
        output [1:0]  resp;
        integer       to;
        begin
            @(posedge clk); #1;
            cmd_rw = rw; cmd_addr = addr; cmd_wdata = data; cmd_wstrb = strb;
            cmd_start = 1'b1;
            @(posedge clk); #1;
            cmd_start = 1'b0;
            to = 0;
            while (!cmd_done && to < 1000) begin
                @(posedge clk); #1;
                to = to + 1;
            end
            if (to >= 1000) begin
                $display("ERROR: AXI transaction timed out (rw=%0d addr=%08h)", rw, addr);
                $finish;
            end
            rd   = cmd_rdata;
            resp = cmd_resp;
        end
    endtask

    reg [31:0] rd_tmp;
    reg [1:0]  resp_tmp;

    task wr;      // full-word write, expects OKAY
        input [7:0]  off;
        input [31:0] data;
        begin
            axi_xfer(1'b1, `CONV_BASE + off, data, 4'hF, rd_tmp, resp_tmp);
            if (resp_tmp != `AXI_RESP_OKAY)
                $display("WARNING: write to offset %02h returned resp %0d", off, resp_tmp);
        end
    endtask

    task rd;
        input  [7:0]  off;
        output [31:0] data;
        begin
            axi_xfer(1'b0, `CONV_BASE + off, 32'h0, 4'h0, data, resp_tmp);
        end
    endtask

    task wait_us;
        input integer us;
        begin
            repeat (us * 100) @(posedge clk);
        end
    endtask

    // Wait until STATUS has `bit` set (polling over AXI), up to `max_us`
    task wait_status_bit;
        input integer bitn;
        input integer max_us;
        output        seen;
        integer       t;
        reg [31:0]    st;
        begin
            seen = 1'b0;
            t    = 0;
            while (!seen && t < max_us) begin
                rd(`CONV_REG_STATUS, st);
                if (st[bitn]) seen = 1'b1;
                else begin wait_us(10); t = t + 10; end
            end
        end
    endtask

    // ======================================================================
    // Continuous monitors
    // ======================================================================
    // Shoot-through + dead-time: count cycles with both switches off before
    // each switch turn-on; the minimum must be >= DEADTIME.
    integer shoot_through_cnt;
    integer off_run, min_dead, n_turn_on;
    reg     pwm_h_d, pwm_l_d;

    initial begin
        shoot_through_cnt = 0;
        off_run   = 0;
        min_dead  = 1 << 30;
        n_turn_on = 0;
        pwm_h_d   = 1'b0;
        pwm_l_d   = 1'b0;
    end

    always @(posedge clk) begin
        if (pwm_h && pwm_l)
            shoot_through_cnt = shoot_through_cnt + 1;
        if ((pwm_h && !pwm_h_d) || (pwm_l && !pwm_l_d)) begin
            n_turn_on = n_turn_on + 1;
            if (off_run < min_dead) min_dead = off_run;
        end
        if (!pwm_h && !pwm_l) off_run = off_run + 1;
        else                  off_run = 0;
        pwm_h_d = pwm_h;
        pwm_l_d = pwm_l;
    end

    // Output-voltage window statistics (reset by the test sequence)
    real win_min, win_max, win_imin, win_imax;
    task win_reset;
        begin
            win_min  = 1.0e9;
            win_max  = -1.0e9;
            win_imin = 1.0e9;
            win_imax = -1.0e9;
        end
    endtask
    always @(posedge clk) begin
        if (u_plant.v_out < win_min) win_min = u_plant.v_out;
        if (u_plant.v_out > win_max) win_max = u_plant.v_out;
        if (u_plant.i_l < win_imin)  win_imin = u_plant.i_l;
        if (u_plant.i_l > win_imax)  win_imax = u_plant.i_l;
    end

    // Diode-emulation monitor: while the controller is running with the low
    // side held off (start-up), the stage must never sink current -- this
    // is what makes start-up into a pre-biased output safe.
    integer de_cycles, de_reverse;
    initial begin de_cycles = 0; de_reverse = 0; end
    always @(posedge clk) begin
        if (u_dut.run && !u_dut.sync_en) begin
            de_cycles = de_cycles + 1;
            if (u_plant.i_l < -0.001) de_reverse = de_reverse + 1;
        end
    end

    // Restart into a pre-biased output. After hand-over to synchronous
    // (forced-CCM) mode some negative valley current is normal -- the limit
    // is the steady-state ripple valley at no load, -dI/2, with dI ~= 1.1 A
    // p-p at 3.3 V out -- but nothing like the multi-amp reverse current of
    // a controller that starts a synchronous stage at zero duty.
    real prebias_v;
    task check_prebias_restart;
        input [8*24-1:0] tag;
        begin
            $display("        %0s restart: pre-bias %0.3f V, min Vout %0.3f V, min iL %0.3f A",
                     tag, prebias_v, win_min, win_imin);
            check(win_imin > -0.6, "pre-biased restart: reverse current within ripple valley");
            check(win_min > prebias_v - 0.15, "pre-biased restart: Vout dip < 150 mV");
        end
    endtask

    // Trace: one line per ADC sample
    always @(posedge clk) begin
        if (adc_valid && trace_fd != 0)
            $fdisplay(trace_fd, "%0.3f %0.5f %0.5f %0d %0d %0d %0d",
                      $realtime / 1000.0, u_plant.v_out, u_plant.i_l,
                      u_dut.pwm_duty_applied, u_dut.vref_active, adc_data, status);
    end

    function real code2v;
        input [11:0] code;
        begin
            code2v = code / CODE_PER_V;
        end
    endfunction

    function within;   // |a - b| <= tol * |b|
        input real a, b, tol;
        begin
            within = ((a - b) <= tol * b) && ((b - a) <= tol * b);
        end
    endfunction

    // Average v_out over n PWM periods (removes switching ripple)
    task avg_vout;
        input  integer periods;
        output real    avg;
        integer        k;
        real           acc;
        begin
            acc = 0.0;
            for (k = 0; k < periods * PERIOD; k = k + 1) begin
                @(posedge clk);
                acc = acc + u_plant.v_out;
            end
            avg = acc / (periods * PERIOD);
        end
    endtask

    // ======================================================================
    // Test sequence
    // ======================================================================
    reg [31:0] v;
    reg        seen;
    real       vavg, vexp, vpeak, vdip;
    integer    hs_cycles, k;

    initial begin
        $dumpfile("sim/results/conv_wave.vcd");
        $dumpvars(0, u_dut);
        $dumpvars(0, u_adc);

        sum_fd   = $fopen("sim/results/conv_summary.txt", "w");
        trace_fd = 0;
        n_pass = 0; n_fail = 0;

        cmd_start = 1'b0; cmd_rw = 1'b0; cmd_addr = 32'h0; cmd_wdata = 32'h0; cmd_wstrb = 4'h0;
        ocp_n    = 1'b1;
        adc_kill = 1'b0;
        win_reset;

        rst_n = 1'b0;
        repeat (5) @(posedge clk);
        #1 rst_n = 1'b1;
        repeat (3) @(posedge clk);

        trace_fd = $fopen("sim/results/conv_trace.txt", "w");
        $fdisplay(trace_fd, "# t_us vout_V iL_A duty vref_active vmeas_code status");

        // ------------------------------------------------------------------
        $display("\n[1] ID and reset defaults");
        rd(`CONV_REG_ID, v);         check(v == `CONV_ID_VALUE, "ID register reads CONV_ID_VALUE");
        rd(`CONV_REG_PERIOD, v);     check(v == 32'd1000,       "PERIOD resets to 1000");
        rd(`CONV_REG_DEADTIME, v);   check(v == 32'd10,         "DEADTIME resets to 10");
        rd(`CONV_REG_DUTY_MAX, v);   check(v == 32'd0,          "DUTY_MAX resets to 0 (safe)");
        rd(`CONV_REG_STATUS, v);     check(v == 32'd0,          "STATUS resets to 0 (not running, no faults)");
        check(!pwm_h && !pwm_l, "both gates off after reset");

        // ------------------------------------------------------------------
        $display("\n[2] Register access");
        wr(`CONV_REG_KP, 32'h0000_1234);
        rd(`CONV_REG_KP, v);         check(v == 32'h1234, "KP write/readback");
        axi_xfer(1'b1, `CONV_BASE + `CONV_REG_KP, 32'h0000_AB55, 4'b0001, rd_tmp, resp_tmp);
        rd(`CONV_REG_KP, v);         check(v == 32'h1255, "KP byte-strobed write (WSTRB=0001)");
        wr(`CONV_REG_VREF, 32'hFFFF_FFFF);
        rd(`CONV_REG_VREF, v);       check(v == 32'h0FFF, "VREF truncated to 12 bits");
        axi_xfer(1'b1, `CONV_BASE + 32'h12, 32'h0, 4'hF, rd_tmp, resp_tmp);
        check(resp_tmp == `AXI_RESP_SLVERR, "unaligned write -> SLVERR");
        axi_xfer(1'b0, `CONV_BASE + 32'h05, 32'h0, 4'h0, rd_tmp, resp_tmp);
        check(resp_tmp == `AXI_RESP_SLVERR, "unaligned read -> SLVERR");
        axi_xfer(1'b1, `CONV_BASE + `CONV_REG_ID, 32'h1234_5678, 4'hF, rd_tmp, resp_tmp);
        rd(`CONV_REG_ID, v);
        check(resp_tmp == `AXI_RESP_OKAY && v == `CONV_ID_VALUE, "write to read-only ID ignored (OKAY)");
        wr(`CONV_REG_VREF, 32'h0);

        // ------------------------------------------------------------------
        $display("\n[3] Open-loop operation (DUTY_MAN = 250 / 1000)");
        wr(`CONV_REG_PERIOD,    PERIOD);
        wr(`CONV_REG_DEADTIME,  DEADTIME);
        wr(`CONV_REG_DUTY_MAX,  DUTY_MAX);
        wr(`CONV_REG_DUTY_MAN,  32'd250);
        wr(`CONV_REG_OVP_LIMIT, OVP_6V0);
        wr(`CONV_REG_KP,        KP);
        wr(`CONV_REG_KI,        KI);
        wr(`CONV_REG_RAMP_STEP, RAMP);
        wr(`CONV_REG_FF_GAIN,   FF_GAIN);
        rd(`CONV_REG_FF_GAIN, v);    check(v == FF_GAIN, "FF_GAIN write/readback");
        rd(8'h44, v);                check(v == 32'd0,   "unused register slot reads 0");
        win_reset;
        wr(`CONV_REG_CTRL,      32'h1);              // EN, open loop
        wait_us(1000);
        rd(`CONV_REG_DUTY, v);       check(v > 32'd50 && v < 32'd150, "open-loop duty slews (no step to DUTY_MAN)");
        wait_us(2500);
        rd(`CONV_REG_DUTY, v);       check(v == 32'd250, "DUTY readback = DUTY_MAN in open loop");
        rd(`CONV_REG_STATUS, v);     check(v[`CONV_ST_RUNNING], "STATUS.RUNNING set");
        // Measure actual high-side on-time over one period
        hs_cycles = 0;
        for (k = 0; k < PERIOD; k = k + 1) begin
            @(posedge clk); if (pwm_h) hs_cycles = hs_cycles + 1;
        end
        check(hs_cycles == 250 - DEADTIME - 1, "high-side on-time = duty - deadtime - 1 cycles");
        avg_vout(20, vavg);
        vexp = VIN * hs_cycles / PERIOD;              // ideal, before diode/DCR losses
        $display("        open-loop Vout avg = %0.3f V (ideal %0.3f V)", vavg, vexp);
        check(within(vavg, vexp, 0.05), "open-loop Vout within 5% of VIN * D_eff");

        wr(`CONV_REG_CTRL, 32'h0);                   // disable, let output discharge
        $display("        open-loop start-up: peak Vout %0.3f V, peak iL %0.3f A", win_max, win_imax);
        check(win_max < vexp * 1.10, "open-loop start-up overshoot < 10% (duty slew)");
        wait_us(20);
        check(!pwm_h && !pwm_l, "both gates off when disabled");
        wait_us(2000);

        // ------------------------------------------------------------------
        $display("\n[4] Closed-loop soft-start to 5.0 V");
        wr(`CONV_REG_VREF, VREF_5V0);
        win_reset;
        wr(`CONV_REG_CTRL, 32'h3);                   // EN | CLOSED_LOOP
        wait_status_bit(`CONV_ST_SS_DONE, 5000, seen);
        check(seen, "soft-start completes (STATUS.SS_DONE)");
        wait_us(SETTLE_US);
        vpeak = win_max;
        $display("        start-up peak = %0.3f V", vpeak);
        check(vpeak < 5.0 * 1.05, "start-up overshoot < 5%");
        avg_vout(20, vavg);
        $display("        regulated Vout avg = %0.4f V (target %0.4f V)", vavg, code2v(VREF_5V0));
        check(within(vavg, code2v(VREF_5V0), 0.01), "regulated Vout within 1% of 5.0 V");
        win_reset;
        wait_us(500);
        $display("        ripple p-p = %0.1f mV", (win_max - win_min) * 1000.0);
        check((win_max - win_min) < 0.05, "output ripple < 50 mV p-p at steady state");
        rd(`CONV_REG_STATUS, v);
        check(v[`CONV_ST_RUNNING] && !v[`CONV_ST_DUTY_SAT] && v[3:1] == 3'b000,
              "STATUS: running, not saturated, no faults");

        // ------------------------------------------------------------------
        $display("\n[5] Load step 5 ohm -> 2.5 ohm (1 A -> 2 A)");
        win_reset;
        u_plant.r_load = 2.5;
        wait_us(SETTLE_US);
        vdip = win_min;
        $display("        load-step dip min = %0.3f V", vdip);
        check(vdip > 5.0 * 0.85, "load-step undershoot < 15%");
        avg_vout(20, vavg);
        $display("        recovered Vout avg = %0.4f V", vavg);
        check(within(vavg, code2v(VREF_5V0), 0.01), "Vout recovers to within 1% after load step");
        u_plant.r_load = 5.0;
        wait_us(SETTLE_US);

        // ------------------------------------------------------------------
        $display("\n[6] Reference step 5.0 V -> 3.3 V");
        wr(`CONV_REG_VREF, VREF_3V3);
        wait_us(SETTLE_US + 1000);
        rd(`CONV_REG_VREF_ACT, v);   check(v == VREF_3V3, "VREF_ACTIVE ramped to new target");
        avg_vout(20, vavg);
        $display("        regulated Vout avg = %0.4f V (target %0.4f V)", vavg, code2v(VREF_3V3));
        check(within(vavg, code2v(VREF_3V3), 0.01), "regulated Vout within 1% of 3.3 V");

        // ------------------------------------------------------------------
        $display("\n[7] Over-voltage protection");
        wr(`CONV_REG_OVP_LIMIT, 32'd900);            // below present output -> must trip
        wait_us(50);
        rd(`CONV_REG_STATUS, v);
        check(v[`CONV_ST_OVP] && !v[`CONV_ST_RUNNING], "OVP latched, converter stopped");
        check(!pwm_h && !pwm_l, "both gates off after OVP");
        wr(`CONV_REG_OVP_LIMIT, OVP_6V0);
        wait_us(50);
        rd(`CONV_REG_STATUS, v);     check(v[`CONV_ST_OVP], "OVP stays latched until FAULT_CLR");
        prebias_v = u_plant.v_out;
        win_reset;
        wr(`CONV_REG_CTRL, 32'h7);                   // EN | CL | FAULT_CLR
        rd(`CONV_REG_STATUS, v);     check(!v[`CONV_ST_OVP] && v[`CONV_ST_RUNNING], "FAULT_CLR clears OVP, restarts");
        check(!v[`CONV_ST_SYNC], "low side held off (diode emulation) during soft-start");
        rd(`CONV_REG_CTRL, v);       check(v == 32'h3, "FAULT_CLR is self-clearing (CTRL reads 3)");
        wait_status_bit(`CONV_ST_SS_DONE, 5000, seen);
        wait_us(SETTLE_US);
        check_prebias_restart("OVP");
        rd(`CONV_REG_STATUS, v);     check(v[`CONV_ST_SYNC], "synchronous mode re-enabled after soft-start");
        avg_vout(20, vavg);
        $display("        after OVP restart: Vout avg = %0.4f V", vavg);
        check(within(vavg, code2v(VREF_3V3), 0.01), "Vout back in regulation after OVP restart");

        // ------------------------------------------------------------------
        $display("\n[8] Over-current protection (ocp_n)");
        @(posedge clk); #1 ocp_n = 1'b0;
        wait_us(1);
        #1 ocp_n = 1'b1;
        repeat (5) @(posedge clk);
        check(!pwm_h && !pwm_l, "both gates off within 1 us of OCP");
        rd(`CONV_REG_STATUS, v);     check(v[`CONV_ST_OCP] && !v[`CONV_ST_RUNNING], "OCP latched, converter stopped");
        @(posedge clk); #1 ocp_n = 1'b0;
        wr(`CONV_REG_CTRL, 32'h7);                   // clear while ocp_n still low
        rd(`CONV_REG_STATUS, v);     check(v[`CONV_ST_OCP], "FAULT_CLR ignored while OCP still active");
        #1 ocp_n = 1'b1;
        prebias_v = u_plant.v_out;
        win_reset;
        wr(`CONV_REG_CTRL, 32'h7);
        rd(`CONV_REG_STATUS, v);     check(!v[`CONV_ST_OCP] && v[`CONV_ST_RUNNING], "FAULT_CLR clears OCP once released");
        wait_status_bit(`CONV_ST_SS_DONE, 5000, seen);
        wait_us(SETTLE_US);
        check_prebias_restart("OCP");
        avg_vout(20, vavg);
        $display("        after OCP restart: Vout avg = %0.4f V", vavg);
        check(within(vavg, code2v(VREF_3V3), 0.01), "Vout back in regulation after OCP restart");

        // ------------------------------------------------------------------
        $display("\n[9] ADC-timeout watchdog");
        @(posedge clk); #1 adc_kill = 1'b1;
        wait_us(150);                                // > 8 PWM periods
        rd(`CONV_REG_STATUS, v);
        check(v[`CONV_ST_ADC_TO] && !v[`CONV_ST_RUNNING], "ADC timeout latched, converter stopped");
        #1 adc_kill = 1'b0;
        prebias_v = u_plant.v_out;
        win_reset;
        wr(`CONV_REG_CTRL, 32'h7);
        wait_status_bit(`CONV_ST_SS_DONE, 5000, seen);
        wait_us(SETTLE_US);
        check_prebias_restart("ADC-timeout");
        rd(`CONV_REG_STATUS, v);     check(!v[`CONV_ST_ADC_TO] && v[`CONV_ST_RUNNING], "ADC timeout cleared, running");
        avg_vout(20, vavg);
        $display("        after ADC-timeout restart: Vout avg = %0.4f V", vavg);
        check(within(vavg, code2v(VREF_3V3), 0.01), "Vout back in regulation after ADC-timeout restart");

        // ------------------------------------------------------------------
        $display("\n[*] Continuous monitors");
        $display("        %0d switch turn-ons, minimum dead time %0d cycles", n_turn_on, min_dead);
        check(shoot_through_cnt == 0, "no shoot-through (pwm_h && pwm_l never both high)");
        $display("        %0d cycles in diode emulation, %0d with reverse current", de_cycles, de_reverse);
        check(de_cycles > 0 && de_reverse == 0, "diode emulation: never sinks current during start-up");
        check(n_turn_on > 1000 && min_dead >= DEADTIME, "dead time >= DEADTIME before every turn-on");
        rd(`CONV_REG_SAMPLES, v);
        $display("        %0d ADC samples consumed", v);
        check(v > 1000, "ADC sample counter advancing");

        // ------------------------------------------------------------------
        $fclose(trace_fd);
        trace_fd = 0;
        if (n_fail == 0) begin
            $display("\nPASS: all %0d converter-control checks passed", n_pass);
            $fdisplay(sum_fd, "RESULT PASS %0d %0d", n_pass, n_fail);
        end else begin
            $display("\nFAIL: %0d of %0d converter-control checks failed", n_fail, n_pass + n_fail);
            $fdisplay(sum_fd, "RESULT FAIL %0d %0d", n_pass, n_fail);
        end
        $fclose(sum_fd);
        $finish;
    end

endmodule
