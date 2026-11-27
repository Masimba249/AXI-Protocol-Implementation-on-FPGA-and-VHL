// ---------------------------------------------------------------------------
// conv_pi_ctrl.v
//
// Fixed-point PI voltage-mode controller with soft-start and anti-windup,
// executed once per ADC sample (`sample_valid` strobe).
//
//   err      = vref_active - vmeas                     (signed, ADC codes)
//   integ   += KI * err        clamped to [0, DUTY_MAX << FRAC]  (anti-windup)
//   u        = integ + KP * err
//   duty     = clamp(u >>> FRAC, 0, DUTY_MAX)          (clk cycles)
//
// KP and KI are unsigned Q4.12 (FRAC = 12): 16'h1000 = 1.0 duty-count per
// ADC code. Clamping the integrator itself (rather than only the output)
// means it can never wind up past what the PWM can actually deliver, so
// recovery from saturation (start-up, load dump, fault) is immediate.
//
// Soft-start: the reference actually used by the loop (`vref_active`)
// slews toward the programmed target by `ramp_step` codes per sample
// (ramp_step = 0 jumps straight to the target). Every start-up -- including
// the restart after a fault is cleared -- is a controlled ramp.
//
// Pre-biased start-up: the ramp does not start from 0 but from the output
// voltage measured on the first sample after (re-)enable, so a converter
// restarting into a still-charged output capacitor neither discharges it
// nor dips. `startup_done` goes high once that first ramp has completed AND
// the loop has caught up with it (|error| <= SYNC_TOL codes), and stays high
// until the next stop. The slave uses it to keep the low-side switch off
// (diode emulation) during start-up, so the stage cannot sink current out
// of a pre-biased output. Waiting for the loop to catch up matters: the
// integrator starts from 0, so enabling the low side as soon as the ramp
// ends would apply a duty far below what the charged output needs and ring
// the LC filter negative.
//
// Duty preload (`ff_gain`): on that same first sample the integrator is
// preloaded with vmeas * ff_gain, i.e. the duty that would hold the present
// output voltage (ff_gain ~= PERIOD / VIN, both in ADC-code units), plus
// the dead time (which the PWM subtracts from every on-time). With it
// a restart into a charged output starts at the right duty instead of
// sagging while the integrator winds up from 0. ff_gain = 0 disables it.
//
// Open-loop mode (closed_loop = 0): duty slews toward
// min(duty_manual, duty_max) by one count per PWM period (`tick`), so even
// open-loop bring-up has a soft start instead of an LC-filter inrush. No
// ADC samples are needed, and the integrator tracks the duty so switching
// to closed loop is bumpless.
//
// Pipeline: 2 clk cycles from `sample_valid` to an updated `duty` (the
// PWM shadows it to the next period anyway, so latency is irrelevant at
// these loop rates). Two 17x13 signed multiplies -> 2 DSP slices.
// ---------------------------------------------------------------------------
module conv_pi_ctrl #(
    parameter FRAC     = 12,
    parameter SYNC_TOL  = 8     // ADC codes: "loop has caught up" window
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        run,           // 0 -> state cleared, duty forced to 0
    input  wire        closed_loop,
    input  wire        sample_valid,  // one-cycle strobe: new vmeas
    input  wire        tick,          // one-cycle strobe per PWM period
    input  wire [11:0] vmeas,
    input  wire [11:0] vref_target,
    input  wire [11:0] ramp_step,
    input  wire [15:0] kp,
    input  wire [15:0] ki,
    input  wire [15:0] duty_max,
    input  wire [15:0] duty_manual,
    input  wire [15:0] ff_gain,       // Q4.12 duty counts per ADC code
    input  wire [7:0]  deadtime,      // added to the preload (PWM loses it per period)

    output reg  [15:0] duty,
    output reg  [11:0] vref_active,
    output wire        ss_done,
    output reg         startup_done,
    output reg         saturated
);

    // ----------------------------------------------------------------------
    // Widths: err 13b signed, gains 17b signed (zero-extended) -> 30b product.
    // Integrator / sum held in 36 bits: DUTY_MAX << 12 needs 28 bits, plus
    // headroom for a full-scale proportional term.
    // ----------------------------------------------------------------------
    localparam ACC_W = 36;

    reg                     stage1;          // err_r valid -> products next cycle
    reg                     stage2;          // products valid
    reg  signed [12:0]      err_r;
    reg  signed [29:0]      p_prod, i_prod;
    reg  signed [ACC_W-1:0] integ;

    wire signed [ACC_W-1:0] integ_max = $signed({{(ACC_W-16-FRAC){1'b0}}, duty_max, {FRAC{1'b0}}});
    wire signed [ACC_W-1:0] integ_sum = integ + {{(ACC_W-30){i_prod[29]}}, i_prod};
    wire signed [ACC_W-1:0] integ_clamped =
        (integ_sum < 0)         ? {ACC_W{1'b0}} :
        (integ_sum > integ_max) ? integ_max     : integ_sum;

    wire signed [ACC_W-1:0] u_sum   = integ_clamped + {{(ACC_W-30){p_prod[29]}}, p_prod};
    wire signed [ACC_W-1:0] u_shift = u_sum >>> FRAC;

    // Start-up preload: vmeas * ff_gain is already in integrator (<< FRAC) units
    wire [27:0]             preload_raw = vmeas * ff_gain;
    wire [28:0]             preload_dt  = (ff_gain == 16'd0) ? 29'd0
                                        : preload_raw + {deadtime + 9'd1, {FRAC{1'b0}}};
    wire signed [ACC_W-1:0] preload_ext = $signed({{(ACC_W-29){1'b0}}, preload_dt});
    wire signed [ACC_W-1:0] preload     = (preload_ext > integ_max) ? integ_max : preload_ext;

    wire [15:0] duty_man_clamped = (duty_manual > duty_max) ? duty_max : duty_manual;

    assign ss_done = (vref_active == vref_target);

    // First sample after (re-)enable: start the ramp at the measured output
    // (clamped to the target) instead of at 0 -> pre-bias safe.
    reg first;
    wire [11:0] vref_prebias = (vmeas < vref_target) ? vmeas : vref_target;

    // Next soft-start reference value
    reg [11:0] vref_next;
    always @* begin
        if (first)
            vref_next = (ramp_step == 12'd0) ? vref_target : vref_prebias;
        else if (ramp_step == 12'd0)
            vref_next = vref_target;
        else if (vref_active < vref_target)
            vref_next = (vref_target - vref_active > ramp_step) ? vref_active + ramp_step : vref_target;
        else if (vref_active > vref_target)
            vref_next = (vref_active - vref_target > ramp_step) ? vref_active - ramp_step : vref_target;
        else
            vref_next = vref_active;
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            stage1      <= 1'b0;
            err_r       <= 13'sd0;
            p_prod      <= 30'sd0;
            i_prod      <= 30'sd0;
            integ       <= {ACC_W{1'b0}};
            duty        <= 16'd0;
            vref_active <= 12'd0;
            saturated   <= 1'b0;
            first       <= 1'b1;
            startup_done <= 1'b0;
        end else if (!run) begin
            stage1      <= 1'b0;
            integ       <= {ACC_W{1'b0}};
            duty        <= 16'd0;
            vref_active <= 12'd0;
            saturated   <= 1'b0;
            first       <= 1'b1;
            startup_done <= 1'b0;
        end else begin
            stage1 <= 1'b0;
            if (stage1 && !first && ss_done &&
                (err_r <= $signed(SYNC_TOL)) && (err_r >= -$signed(SYNC_TOL)))
                startup_done <= 1'b1;

            // ---- stage 0: new sample -> error, soft-start step -----------
            if (sample_valid) begin
                vref_active <= vref_next;
                first       <= 1'b0;
                if (first && closed_loop)
                    integ <= preload;
                err_r       <= $signed({1'b0, vref_next}) - $signed({1'b0, vmeas});
                stage1      <= 1'b1;
            end

            // ---- stage 1 -> products (registered for DSP inference) ------
            // (computed every cycle from err_r; only consumed when stage1)
            p_prod <= err_r * $signed({1'b0, kp});
            i_prod <= err_r * $signed({1'b0, ki});

            // ---- stage 2: integrate, sum, clamp --------------------------
            if (!closed_loop) begin
                // open loop: slew toward the manual duty (no ADC needed),
                // and keep the integrator equal to the applied duty so a
                // switch to closed loop is bumpless.
                if (tick) begin
                    if (duty < duty_man_clamped)      duty <= duty + 16'd1;
                    else if (duty > duty_man_clamped) duty <= duty - 16'd1;
                end
                integ     <= $signed({{(ACC_W-16-FRAC){1'b0}}, duty, {FRAC{1'b0}}});
                saturated <= 1'b0;
            end else if (stage2) begin
                integ <= integ_clamped;
                if (u_shift < 0) begin
                    duty      <= 16'd0;
                    saturated <= 1'b1;
                end else if (u_shift > $signed({{(ACC_W-16){1'b0}}, duty_max})) begin
                    duty      <= duty_max;
                    saturated <= 1'b1;
                end else begin
                    duty      <= u_shift[15:0];
                    saturated <= 1'b0;
                end
            end
        end
    end

    // stage2 = stage1 delayed by one cycle (products registered in between)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)    stage2 <= 1'b0;
        else if (!run) stage2 <= 1'b0;
        else           stage2 <= stage1;
    end

endmodule
