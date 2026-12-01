// ---------------------------------------------------------------------------
// conv_pwm.v
//
// Complementary PWM generator for a synchronous buck half-bridge.
//
//   - Edge-aligned up-counter carrier: cnt = 0 .. period-1.
//   - `period` and `duty` are shadowed and only take effect at the start of
//     a new PWM period, so a register write or a control-loop update can
//     never produce a runt pulse mid-period.
//   - Dead time: whenever the ideal (raw) switch command changes, BOTH
//     outputs are held low for `deadtime` clk cycles before the newly
//     selected switch turns on. pwm_h and pwm_l are therefore never high at
//     the same time (no shoot-through), and an on-time shorter than the
//     dead time is simply swallowed.
//   - `adc_trig` pulses once per period in the middle of the high-side
//     on-time, away from both switching edges (cleanest sampling instant).
//     With zero duty it fires at the period start instead.
//   - `sync_en` = 0 keeps the low-side switch off (non-synchronous /
//     diode-emulation operation: the stage can only source current). Used
//     during start-up into a pre-biased output.
//   - Soft synchronous-rectifier enable: when `sync_en` rises, the low-side
//     on-time is not applied all at once. It is limited to the first
//     `ls_limit` cycles of each off-time, and ls_limit grows by SR_STEP
//     every period until it covers the whole off-time (diode conducts for
//     the remainder). An abrupt diode-emulation -> synchronous hand-over
//     changes the stage's duty-to-voltage gain in one step (the 0.7 V diode
//     drop disappears, DCM is forced into CCM) and kicks the output; the
//     gradual hand-over lets the loop follow.
//   - `period_trim` (signed clk cycles) is added to the period loaded at each
//     wrap. The fieldbus sync unit uses it to phase-lock the carrier to
//     SYNC0 (tie to 0 when unused).
//   - When `en` is low both outputs are off (half-bridge tri-stated) and the
//     counter is held at 0. On re-enable the first edge still honours the
//     dead time.
//
// Outputs are registered (glitch-free) so they can drive gate-driver pins
// directly.
// ---------------------------------------------------------------------------
module conv_pwm #(
    parameter MIN_PERIOD = 16,
    parameter SR_STEP    = 4      // low-side on-time growth, clk cycles per period
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        en,
    input  wire [15:0] period,      // clk cycles per PWM period
    input  wire [15:0] duty,        // high-side on-time, clk cycles (>= period -> 100 %)
    input  wire [7:0]  deadtime,    // clk cycles
    input  wire        sync_en,     // 0 = low side held off (diode emulation)
    input  wire signed [7:0] period_trim, // clk cycles added to the next period (phase lock)

    output reg         pwm_h,       // high-side gate command
    output reg         pwm_l,       // low-side gate command
    output reg         adc_trig,    // 1-cycle pulse, mid on-time
    output reg         period_start,// 1-cycle pulse at cnt == 0
    output reg  [15:0] duty_applied // shadowed duty actually in use this period
);

    reg [15:0] cnt;
    reg [15:0] period_sh;
    reg [15:0] duty_sh;
    reg        raw_d;
    reg [7:0]  dt_cnt;
    reg [15:0] ls_limit;

    wire [15:0] period_eff = (period < MIN_PERIOD) ? MIN_PERIOD[15:0] : period;
    wire        wrap       = (cnt >= period_sh - 16'd1);

    // Ideal switch command for the *current* counter value
    wire        raw        = (cnt < duty_sh);

    // Low side allowed only during the first ls_limit cycles of the off-time
    wire        ls_window  = ((cnt - duty_sh) < ls_limit);

    // Sampling instant: middle of the on-time (or mid-period at 100 % duty)
    wire [15:0] trig_pt    = (duty_sh >= period_sh) ? (period_sh >> 1) : (duty_sh >> 1);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt          <= 16'd0;
            period_sh    <= MIN_PERIOD[15:0];
            duty_sh      <= 16'd0;
            raw_d        <= 1'b0;
            dt_cnt       <= 8'd0;
            ls_limit     <= 16'd0;
            pwm_h        <= 1'b0;
            pwm_l        <= 1'b0;
            adc_trig     <= 1'b0;
            period_start <= 1'b0;
            duty_applied <= 16'd0;
        end else if (!en) begin
            cnt          <= 16'd0;
            period_sh    <= period_eff;
            duty_sh      <= duty;
            raw_d        <= 1'b0;
            dt_cnt       <= deadtime;   // first turn-on after enable waits a dead time
            ls_limit     <= 16'd0;
            pwm_h        <= 1'b0;
            pwm_l        <= 1'b0;
            adc_trig     <= 1'b0;
            period_start <= 1'b0;
            duty_applied <= 16'd0;
        end else begin
            // ---------------- carrier + shadow registers ----------------
            if (wrap) begin
                cnt       <= 16'd0;
                period_sh <= period_eff + {{8{period_trim[7]}}, period_trim};
                duty_sh   <= duty;
            end else begin
                cnt <= cnt + 16'd1;
            end

            // ---------------- soft synchronous-rectifier enable ---------
            if (!sync_en)
                ls_limit <= 16'd0;
            else if (wrap && ls_limit < period_sh)
                ls_limit <= ls_limit + SR_STEP[15:0];

            period_start <= (cnt == 16'd0);
            adc_trig     <= (cnt == trig_pt);
            duty_applied <= duty_sh;

            // ---------------- dead-time insertion -----------------------
            raw_d <= raw;
            if (raw != raw_d)
                dt_cnt <= deadtime;
            else if (dt_cnt != 8'd0)
                dt_cnt <= dt_cnt - 8'd1;

            // Output is decided from the *delayed* command so a change in
            // `raw` first forces both switches off (dt_cnt reload above
            // takes effect next cycle; raw != raw_d covers this cycle).
            if ((raw != raw_d) || (dt_cnt != 8'd0)) begin
                pwm_h <= 1'b0;
                pwm_l <= 1'b0;
            end else begin
                pwm_h <=  raw_d;
                pwm_l <= ~raw_d & sync_en & ls_window;
            end
        end
    end

endmodule
