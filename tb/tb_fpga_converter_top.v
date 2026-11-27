// ---------------------------------------------------------------------------
// tb_fpga_converter_top.v
//
// Board-level smoke test of rtl/fpga_converter_top.v: buttons/switches in,
// gate pins out, closed through the buck plant + AD7476A models. Checks
// that the init sequencer configures the controller over AXI4-Lite, that
// the ARM switch starts/stops the converter, that btn_set retargets VREF,
// and that the OCP pin + btn_clr fault path works from the board pins.
// Debounce time is shortened to 1 us so the test runs quickly.
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_fpga_converter_top;

    localparam real CODE_PER_V = 0.25 / 3.3 * 4096.0;

    reg         clk, rst, btn_set, btn_clr, ocp_n;
    reg  [15:0] sw;
    wire [15:0] led;
    wire        pwm_h, pwm_l, adc_cs_n, adc_sclk, adc_miso;
    wire [11:0] plant_code;

    initial clk = 1'b0;
    always #5 clk = ~clk;

    pulldown (adc_miso);

    fpga_converter_top #(.DEBOUNCE_CYCLES(100)) u_top (
        .clk (clk), .rst (rst), .btn_set (btn_set), .btn_clr (btn_clr),
        .sw (sw), .led (led),
        .pwm_h (pwm_h), .pwm_l (pwm_l), .ocp_n (ocp_n),
        .adc_cs_n (adc_cs_n), .adc_sclk (adc_sclk), .adc_miso (adc_miso)
    );

    ad7476_model u_adc_chip (
        .cs_n (adc_cs_n), .sclk (adc_sclk), .analog_code (plant_code), .sdata (adc_miso)
    );

    buck_plant_model u_plant (
        .clk (clk), .hs_on (pwm_h), .ls_on (pwm_l), .adc_code (plant_code)
    );

    integer n_pass, n_fail;
    task check;
        input            cond;
        input [8*64-1:0] name;
        begin
            if (cond) begin n_pass = n_pass + 1; $display("  PASS  %0s", name); end
            else      begin n_fail = n_fail + 1; $display("  FAIL  %0s", name); end
        end
    endtask

    task wait_us;
        input integer us;
        begin repeat (us * 100) @(posedge clk); end
    endtask

    task avg_vout;
        output real avg;
        integer k;
        real acc;
        begin
            acc = 0.0;
            for (k = 0; k < 20000; k = k + 1) begin
                @(posedge clk);
                acc = acc + u_plant.v_out;
            end
            avg = acc / 20000.0;
        end
    endtask

    // (task arguments are copied in/out, so the button is selected by index
    //  rather than passed by reference)
    task press;
        input which;   // 0 = btn_set, 1 = btn_clr
        begin
            @(posedge clk); #1;
            if (which) btn_clr = 1'b1; else btn_set = 1'b1;
            wait_us(5);
            #1 btn_set = 1'b0; btn_clr = 1'b0;
            wait_us(5);
        end
    endtask

    real vavg;
    integer gate_activity, k;

    initial begin
        n_pass = 0; n_fail = 0;
        rst = 1'b1; btn_set = 1'b0; btn_clr = 1'b0; ocp_n = 1'b1;
        sw  = 16'h0000;
        wait_us(1);
        #1 rst = 1'b0;

        $display("\n[1] Init sequence, disarmed");
        wait_us(20);
        check(led[6], "init sequence done (led[6])");
        check(!led[0] && !pwm_h && !pwm_l, "disarmed: not running, gates off");
        check(u_top.u_conv.r_period == 16'd1000 && u_top.u_conv.r_duty_max == 16'd900,
              "configuration registers written over AXI");

        $display("\n[2] ARM -> soft-start to 5.0 V");
        #1 sw[15] = 1'b1;
        wait_us(8000);
        check(led[0] && led[4], "running and soft-start done (led[0], led[4])");
        avg_vout(vavg);
        $display("        Vout avg = %0.4f V", vavg);
        check(vavg > 4.95 && vavg < 5.05, "Vout regulated at 5.0 V");

        $display("\n[3] btn_set with sw[11:0] = 1024 -> 3.3 V");
        #1 sw[11:0] = 12'd1024;
        press(1'b0);
        wait_us(8000);
        avg_vout(vavg);
        $display("        Vout avg = %0.4f V", vavg);
        check(vavg > 3.267 && vavg < 3.333, "Vout regulated at 3.3 V");

        $display("\n[4] OCP pin fault + btn_clr");
        @(posedge clk); #1 ocp_n = 1'b0;
        wait_us(1);
        #1 ocp_n = 1'b1;
        wait_us(1);
        check(led[2] && !led[0] && !pwm_h && !pwm_l, "OCP latched (led[2]), gates off");
        press(1'b1);
        wait_us(8000);
        check(!led[2] && led[0], "fault cleared, running again");
        avg_vout(vavg);
        check(vavg > 3.267 && vavg < 3.333, "Vout back at 3.3 V after restart");

        $display("\n[5] Disarm");
        #1 sw[15] = 1'b0;
        wait_us(10);
        gate_activity = 0;
        for (k = 0; k < 5000; k = k + 1) begin
            @(posedge clk); if (pwm_h || pwm_l) gate_activity = gate_activity + 1;
        end
        check(gate_activity == 0 && !led[0], "disarmed: gates stay off");

        if (n_fail == 0) $display("\nPASS: all %0d board-level checks passed", n_pass);
        else             $display("\nFAIL: %0d of %0d board-level checks failed", n_fail, n_pass + n_fail);
        $finish;
    end

endmodule
