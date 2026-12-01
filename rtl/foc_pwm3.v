// ---------------------------------------------------------------------------
// foc_pwm3.v
//
// Center-aligned 3-phase PWM for a two-level inverter (6 gates).
//
//   - Phase counter p = 0 .. P-1, triangle c = (p <= P/2) ? p : P - p.
//     P (the full period) and the duty compare values are shadowed at
//     p == 0 (the valley), so they never change mid-period.
//   - Leg x high side commanded when c >= H - duty_x (H = PERIOD/2), i.e. the
//     high-side pulse is centred on the triangle peak and all low sides are
//     on at the valley -- the instant at which low-side shunt current
//     sensing is valid. `adc_trig` fires there.
//     Leg average voltage = Vdc * duty_x / H.
//   - Per-leg dead time: whenever a leg's command changes both of its
//     switches are held off for `deadtime` clk cycles (never both on).
//   - `period_trim` (signed clk cycles, from the fieldbus sync unit) is added
//     to the period loaded at the valley, so the carrier can be phase-locked
//     to SYNC0.
//   - `bridge_en` = 0 keeps all six gates off while the carrier (and so the
//     current ADC) keeps running -- used for offset calibration and for
//     faults. `en` = 0 stops everything.
// ---------------------------------------------------------------------------
module foc_pwm3 #(
    parameter MIN_PERIOD = 64
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire        bridge_en,
    input  wire [15:0] period,          // full carrier period, clk cycles
    input  wire [7:0]  deadtime,
    input  wire signed [7:0] period_trim,
    input  wire [15:0] duty_a, duty_b, duty_c,   // 0 .. PERIOD/2

    output wire        ah, al, bh, bl, ch, cl,  // gate commands
    output reg         adc_trig,        // 1-cycle pulse at the valley
    output reg         period_start     // 1-cycle pulse at the valley (sync-unit PLL)
);

    reg [15:0] p, p_sh, half;
    reg [15:0] da_sh, db_sh, dc_sh;

    wire [15:0] period_eff = (period < MIN_PERIOD) ? MIN_PERIOD[15:0] : period;
    wire [15:0] p_half     = p_sh >> 1;
    wire [15:0] tri_c        = (p <= p_half) ? p : (p_sh - p);
    wire        wrap       = (p >= p_sh - 16'd1);

    // Ideal leg commands
    wire ra = (tri_c + da_sh >= half) & (da_sh != 16'd0);
    wire rb = (tri_c + db_sh >= half) & (db_sh != 16'd0);
    wire rc = (tri_c + dc_sh >= half) & (dc_sh != 16'd0);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            p <= 16'd0; p_sh <= MIN_PERIOD[15:0]; half <= MIN_PERIOD[15:0] >> 1;
            da_sh <= 16'd0; db_sh <= 16'd0; dc_sh <= 16'd0;
            adc_trig <= 1'b0; period_start <= 1'b0;
        end else if (!en) begin
            p <= 16'd0; p_sh <= period_eff; half <= period_eff >> 1;
            da_sh <= period_eff >> 2; db_sh <= period_eff >> 2; dc_sh <= period_eff >> 2;
            adc_trig <= 1'b0; period_start <= 1'b0;
        end else begin
            if (wrap) begin
                p     <= 16'd0;
                p_sh  <= period_eff + {{8{period_trim[7]}}, period_trim};
                half  <= period_eff >> 1;
                da_sh <= duty_a; db_sh <= duty_b; dc_sh <= duty_c;
            end else begin
                p <= p + 16'd1;
            end
            adc_trig     <= (p == 16'd0);
            period_start <= (p == 16'd0);
        end
    end

    foc_pwm_leg u_la (.clk (clk), .rst_n (rst_n), .en (en & bridge_en), .raw (ra), .deadtime (deadtime), .hs (ah), .ls (al));
    foc_pwm_leg u_lb (.clk (clk), .rst_n (rst_n), .en (en & bridge_en), .raw (rb), .deadtime (deadtime), .hs (bh), .ls (bl));
    foc_pwm_leg u_lc (.clk (clk), .rst_n (rst_n), .en (en & bridge_en), .raw (rc), .deadtime (deadtime), .hs (ch), .ls (cl));

endmodule

// ---------------------------------------------------------------------------
// One inverter leg: registered complementary outputs with dead time.
// ---------------------------------------------------------------------------
module foc_pwm_leg (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       en,
    input  wire       raw,
    input  wire [7:0] deadtime,
    output reg        hs,
    output reg        ls
);
    reg       raw_d;
    reg [7:0] dt_cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            raw_d <= 1'b0; dt_cnt <= 8'd0; hs <= 1'b0; ls <= 1'b0;
        end else if (!en) begin
            raw_d <= raw; dt_cnt <= deadtime; hs <= 1'b0; ls <= 1'b0;
        end else begin
            raw_d <= raw;
            if (raw != raw_d)        dt_cnt <= deadtime;
            else if (dt_cnt != 8'd0) dt_cnt <= dt_cnt - 8'd1;

            if ((raw != raw_d) || (dt_cnt != 8'd0)) begin
                hs <= 1'b0; ls <= 1'b0;
            end else begin
                hs <= raw_d; ls <= ~raw_d;
            end
        end
    end
endmodule
