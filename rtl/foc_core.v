// ---------------------------------------------------------------------------
// foc_core.v
//
// Field-oriented control datapath, executed once per current sample (PWM
// valley), plus the CiA 402 style cyclic motion loops:
//
//   ADC a,b -> offsets -> ia, ib, ic -> over-current check
//                |
//                v Clarke                 Park (CORDIC, -theta)
//          i_alpha, i_beta ---------------------------------> id, iq
//                                                             |  ^ id_ref (0 / ALIGN_ID)
//   encoder -> theta_e = (pos - ENC_OFFSET) * ELEC_SCALE      |  ^ iq_ref <- motion loops
//                                                             v
//                                       d/q PI (anti-windup, +-V_LIMIT)
//                                                             | vd, vq
//                            inverse Park (CORDIC, +theta)    v
//          v_alpha, v_beta -> inverse Clarke -> min/max zero-sequence
//          injection (equivalent to space-vector PWM) -> duty = H/2 + v + v_off
//   vq additionally gets back-EMF feed-forward BEMF_K * velocity, and each
//   duty gets dead-time compensation +-DT_COMP by the sign of its current.
//
// Motion loops (same sample rate, computed while the Park CORDIC runs):
//   CSP : vel_cmd = KP_P*(target_pos - pos) + target_vel (velocity offset)
//                   [+ POS_FF*(target change per update) if no offset is sent]
//   CSV : vel_cmd = target_vel
//   CSP/CSV : iq_ref = KP_V*(b*vel_cmd - vel) + KI_V*sum(vel_cmd - vel) + target_iq
//             (set-point weight b = VEL_SPW, CSV only: b < 1 removes the step-
//             response overshoot of a plain PI without changing disturbance
//             rejection; CSP uses b = 1 so the velocity feed-forward is intact;
//             velocity command / error in Q12, conditional-integration anti-windup)
//   CST : iq_ref = target_iq
// Velocity / torque offsets are how a CiA 402 master feeds the trajectory's
// own velocity and acceleration forward (objects 0x60B1 / 0x60B2), so the
// cascade does not have to lag the profile to produce them.
//   ALIGN: theta forced to 0, id_ref = ALIGN_ID, iq_ref = 0
//
// Latency from `sample` to new duties: ~50 clk cycles (two CORDIC passes);
// the PWM applies them at the next valley.
// ---------------------------------------------------------------------------
`include "foc_defines.vh"

module foc_core (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        sample,          // 1-cycle: new adc_a/adc_b
    input  wire [11:0] adc_a, adc_b,
    input  wire [31:0] pos,             // encoder position (live)
    input  wire        active,          // bridge switching: loops may integrate
    input  wire [7:0]  mode,

    input  wire [15:0] half,            // PERIOD / 2
    input  wire [11:0] off_a, off_b,
    input  wire [31:0] enc_offset,
    input  wire [23:0] elec_scale,
    input  wire signed [15:0] align_id,
    input  wire [31:0] target_pos,
    input  wire signed [31:0] target_vel,
    input  wire signed [31:0] target_iq,
    input  wire [15:0] kp_i, ki_i, kp_v, ki_v, kp_p, pos_ff,
    input  wire [15:0] iq_lim, vel_lim, v_lim, oc_lim,
    input  wire [15:0] bemf_k,          // vq feed-forward per velocity unit, Q4.12
    input  wire [15:0] dt_comp,         // dead-time compensation, PWM counts
    input  wire [15:0] vel_spw,         // velocity-loop set-point weight, Q4.12
    input  wire [31:0] follow_lim,

    output reg  [15:0] duty_a, duty_b, duty_c,
    output reg  signed [15:0] ia, ib, id, iq, vd, vq,
    output reg  signed [15:0] iq_ref,
    output reg  signed [31:0] vel,
    output reg  [15:0] theta,
    output reg  [31:0] pos_s,
    output reg         oc_trip,         // 1-cycle pulses
    output reg         follow_trip,
    output reg         v_sat,
    output reg         iq_sat,
    output reg         done
);
    localparam W = `FOC_VEL_WINDOW;

    function signed [15:0] sat16;
        input signed [47:0] v;
        sat16 = (v > 48'sd32767) ? 16'sd32767 : (v < -48'sd32768) ? -16'sd32768 : v[15:0];
    endfunction

    function signed [47:0] clamp;
        input signed [47:0] v;
        input signed [47:0] lim;
        clamp = (v > lim) ? lim : (v < -lim) ? -lim : v;
    endfunction

    // ---------------- CORDIC (shared by Park and inverse Park) ------------
    reg               c_start;
    reg signed [15:0] c_x, c_y;
    reg        [15:0] c_ang;
    wire signed [15:0] c_xo, c_yo;
    wire              c_done;

    foc_cordic u_cordic (
        .clk (clk), .rst_n (rst_n), .start (c_start),
        .xi (c_x), .yi (c_y), .angle (c_ang),
        .xo (c_xo), .yo (c_yo), .done (c_done), .busy ());

    // ---------------- FOC sequencer ---------------------------------------
    localparam S_IDLE = 4'd0, S_CLARKE = 4'd1, S_PARK_GO = 4'd2, S_PARK_WAIT = 4'd3,
               S_PI1 = 4'd4, S_PI2 = 4'd5, S_IPARK_GO = 4'd6, S_IPARK_WAIT = 4'd7,
               S_SV1 = 4'd8, S_SV2 = 4'd9;
    reg [3:0] st;

    reg signed [15:0] i_al, i_be, v_al, v_be, va, vb, vc, id_ref;
    reg signed [47:0] integ_d, integ_q, pd, pq, kd, kq;
    reg [7:0]         mode_prev;
    reg [31:0]        hist [0:W-1];
    integer           k;

    wire signed [12:0] ia_n = $signed({1'b0, adc_a}) - $signed({1'b0, off_a});
    wire signed [12:0] ib_n = $signed({1'b0, adc_b}) - $signed({1'b0, off_b});
    wire        [31:0] pos_rel = pos - enc_offset;
    wire        [47:0] th_prod = pos_rel[23:0] * elec_scale;

    wire signed [15:0] oc_s   = $signed({1'b0, oc_lim[14:0]});
    wire signed [15:0] ic_now = -ia - ib;

    wire signed [47:0] v_lim_s = $signed({32'd0, v_lim});
    wire signed [47:0] vi_lim  = v_lim_s <<< 12;

    wire signed [47:0] integ_d_n = clamp(integ_d + kd, vi_lim);
    wire signed [47:0] integ_q_n = clamp(integ_q + kq, vi_lim);
    // back-EMF feed-forward: the q-axis voltage the rotor's own EMF needs,
    // so the PI only has to supply R*i + L di/dt (no lag on a speed ramp)
    wire signed [47:0] vq_ff = (vel * $signed({1'b0, bemf_k})) >>> 12;
    wire signed [47:0] ud = (integ_d_n + pd) >>> 12;
    wire signed [47:0] uq = ((integ_q_n + pq) >>> 12) + vq_ff;

    wire signed [31:0] t_be = (v_be * 32'sd28378) >>> 15;        // sqrt(3)/2 * v_beta
    wire signed [15:0] vmax = (va > vb) ? ((va > vc) ? va : vc) : ((vb > vc) ? vb : vc);
    wire signed [15:0] vmin = (va < vb) ? ((va < vc) ? va : vc) : ((vb < vc) ? vb : vc);
    // (concatenations are unsigned in Verilog: cast before the arithmetic shift)
    wire signed [16:0] voff = -(($signed({vmax[15], vmax}) + $signed({vmin[15], vmin})) >>> 1);
    wire signed [17:0] mid  = $signed({2'b00, half}) >>> 1;

    // Dead-time compensation: a leg loses ~DEADTIME/2 counts of effective
    // duty in the direction of its current. Linear through a +-16-code band
    // around zero so the correction does not chatter at current reversal.
    function signed [15:0] dtc;
        input signed [15:0] i;
        input [15:0]        c;
        reg signed [31:0]   t;
        begin
            if (i > 16)        dtc = $signed({1'b0, c[14:0]});
            else if (i < -16)  dtc = -$signed({1'b0, c[14:0]});
            else begin
                t = (i * $signed({1'b0, c[14:0]})) >>> 4;
                dtc = t[15:0];
            end
        end
    endfunction

    function [15:0] to_duty;
        input signed [17:0] m;
        input signed [15:0] v;
        input signed [16:0] o;
        input [15:0]        h;
        reg signed [19:0]   d;
        begin
            d = m + v + o;
            to_duty = (d < 0) ? 16'd0 : (d > $signed({4'd0, h})) ? h : d[15:0];
        end
    endfunction

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; c_start <= 1'b0; c_x <= 0; c_y <= 0; c_ang <= 0;
            duty_a <= 0; duty_b <= 0; duty_c <= 0;
            ia <= 0; ib <= 0; id <= 0; iq <= 0; vd <= 0; vq <= 0;
            i_al <= 0; i_be <= 0; v_al <= 0; v_be <= 0; va <= 0; vb <= 0; vc <= 0;
            id_ref <= 0; vel <= 0; theta <= 0; pos_s <= 0;
            integ_d <= 0; integ_q <= 0; pd <= 0; pq <= 0; kd <= 0; kq <= 0;
            oc_trip <= 1'b0; v_sat <= 1'b0; done <= 1'b0;
            mode_prev <= 8'd0;
            for (k = 0; k < W; k = k + 1) hist[k] <= 32'd0;
        end else begin
            c_start <= 1'b0; oc_trip <= 1'b0; done <= 1'b0;

            case (st)
                S_IDLE: if (sample) begin
                    ia    <= {{3{ia_n[12]}}, ia_n};
                    ib    <= {{3{ib_n[12]}}, ib_n};
                    pos_s <= pos;
                    theta <= (mode == `FOC_MODE_ALIGN) ? 16'd0 : th_prod[23:8];
                    st    <= S_CLARKE;
                end

                S_CLARKE: begin
                    i_al <= ia;
                    i_be <= sat16(((ia + (ib <<< 1)) * 32'sd18919) >>> 15);   // (ia + 2 ib) / sqrt3

                    vel <= pos_s - hist[W-1];                    // W-sample difference
                    for (k = W-1; k > 0; k = k - 1) hist[k] <= hist[k-1];
                    hist[0] <= pos_s;

                    if (ia > oc_s || ia < -oc_s || ib > oc_s || ib < -oc_s ||
                        ic_now > oc_s || ic_now < -oc_s)
                        oc_trip <= 1'b1;

                    if (mode != mode_prev || !active) begin
                        integ_d <= 0; integ_q <= 0;
                    end
                    mode_prev <= mode;
                    id_ref <= (mode == `FOC_MODE_ALIGN) ? align_id : 16'sd0;
                    st <= S_PARK_GO;
                end

                S_PARK_GO: begin
                    c_x <= i_al; c_y <= i_be; c_ang <= 16'd0 - theta; c_start <= 1'b1;
                    st <= S_PARK_WAIT;
                end

                S_PARK_WAIT: if (c_done) begin
                    id <= c_xo; iq <= c_yo;
                    st <= S_PI1;
                end

                S_PI1: begin
                    pd <= (id_ref - id) * $signed({1'b0, kp_i});
                    pq <= (iq_ref - iq) * $signed({1'b0, kp_i});
                    kd <= (id_ref - id) * $signed({1'b0, ki_i});
                    kq <= (iq_ref - iq) * $signed({1'b0, ki_i});
                    st <= S_PI2;
                end

                S_PI2: begin
                    if (active) begin
                        integ_d <= integ_d_n;
                        integ_q <= integ_q_n;
                    end
                    vd    <= active ? sat16(clamp(ud, v_lim_s)) : 16'sd0;
                    vq    <= active ? sat16(clamp(uq, v_lim_s)) : 16'sd0;
                    v_sat <= active && (ud > v_lim_s || ud < -v_lim_s || uq > v_lim_s || uq < -v_lim_s);
                    st    <= S_IPARK_GO;
                end

                S_IPARK_GO: begin
                    c_x <= vd; c_y <= vq; c_ang <= theta; c_start <= 1'b1;
                    st <= S_IPARK_WAIT;
                end

                S_IPARK_WAIT: if (c_done) begin
                    v_al <= c_xo; v_be <= c_yo;
                    st <= S_SV1;
                end

                S_SV1: begin
                    va <= v_al;
                    vb <= sat16(-(v_al >>> 1) + t_be);
                    vc <= sat16(-(v_al >>> 1) - t_be);
                    st <= S_SV2;
                end

                S_SV2: begin
                    duty_a <= to_duty(mid, va + dtc(ia, dt_comp), voff, half);
                    duty_b <= to_duty(mid, vb + dtc(ib, dt_comp), voff, half);
                    duty_c <= to_duty(mid, vc + dtc(-ia - ib, dt_comp), voff, half);
                    done   <= 1'b1;
                    st     <= S_IDLE;
                end

                default: st <= S_IDLE;
            endcase
        end
    end

    // ---------------------------------------------------------------------
    // Motion loops: 5-stage pipeline started when the sequencer enters
    // S_PARK_GO; iq_ref is final ~6 cycles later, well before S_PI1 (the
    // Park CORDIC takes ~19 cycles).
    // ---------------------------------------------------------------------
    reg  [2:0]          m_st;
    reg  [31:0]         tp_last;
    reg  signed [31:0]  ff_delta;
    reg  [7:0]          ff_age;
    reg  [7:0]          m_mode_prev;
    reg  signed [47:0]  vcmd, ev, ev_p, pv, iv, integ_v;

    wire signed [47:0]  iq_lim_s  = $signed({32'd0, iq_lim});
    wire signed [47:0]  vel_lim_s = $signed({32'd0, vel_lim});
    wire signed [47:0]  vel_lim_q = vel_lim_s <<< 12;          // Q12 velocity limit
    wire signed [47:0]  tvel_q    = $signed({{16{target_vel[31]}}, target_vel}) <<< 12;
    wire signed [47:0]  vel_q     = $signed({{16{vel[31]}}, vel}) <<< 12;
    wire signed [47:0]  iqi_lim   = iq_lim_s <<< 12;

    wire signed [31:0]  tgt_delta = target_pos - tp_last;
    wire signed [31:0]  perr_raw  = target_pos - pos_s;
    wire signed [31:0]  perr_sat  = (perr_raw > 32'sd8388607) ? 32'sd8388607 :
                                    (perr_raw < -32'sd8388607) ? -32'sd8388607 : perr_raw;
    wire        [31:0]  perr_abs  = perr_raw[31] ? -perr_raw : perr_raw;
    wire signed [47:0]  integ_v_n = clamp(integ_v + iv, iqi_lim);
    wire signed [47:0]  tiq_s     = $signed({{16{target_iq[31]}}, target_iq});
    wire signed [47:0]  iq_u      = ((integ_v_n + pv) >>> 12) + tiq_s;      // all-signed (see vcmd)
    // conditional integration: freeze the integrator while the output is
    // saturated in the direction the integrator would push it further
    wire signed [47:0]  iq_u_old  = ((integ_v + pv) >>> 12) + tiq_s;
    wire                wind_up   = (iq_u_old >  iq_lim_s && iv > 0) ||
                                    (iq_u_old < -iq_lim_s && iv < 0);
    wire                vel_mode  = (mode == `FOC_MODE_CSP) || (mode == `FOC_MODE_CSV);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            m_st <= 3'd0; tp_last <= 0; ff_delta <= 0; ff_age <= 0; m_mode_prev <= 8'd0;
            vcmd <= 0; ev <= 0; ev_p <= 0; pv <= 0; iv <= 0; integ_v <= 0;
            iq_ref <= 0; iq_sat <= 1'b0; follow_trip <= 1'b0;
        end else begin
            follow_trip <= 1'b0;
            case (m_st)
                3'd0: if (st == S_PARK_GO) m_st <= 3'd1;

                3'd1: begin
                    m_mode_prev <= mode;
                    if (mode != m_mode_prev || !active) begin   // restart on mode change / stop
                        integ_v <= 0; tp_last <= target_pos; ff_delta <= 0; ff_age <= 8'd0;
                    end else if (target_pos != tp_last) begin
                        ff_delta <= tgt_delta; tp_last <= target_pos; ff_age <= 8'd0;
                    end else if (ff_age != 8'd255) begin
                        ff_age <= ff_age + 8'd1;
                        if (ff_age >= 8'd16) ff_delta <= 0;          // target has stopped
                    end
                    if (mode == `FOC_MODE_CSP && active && follow_lim != 32'd0 && perr_abs > follow_lim)
                        follow_trip <= 1'b1;
                    m_st <= 3'd2;
                end

                // Velocity command and error are kept in Q12 (12 fractional bits):
                // truncating KP_P * error to whole velocity units would leave a
                // dead band of |error| < 1 / KP_P counts in which the position
                // loop commands exactly nothing (41 counts at KP_P = 0.024).
                3'd2: begin
                    if (mode == `FOC_MODE_CSP)
                        // every operand signed: one unsigned term would make the
                        // whole sum unsigned and turn >>> into a logical shift
                        vcmd <= clamp((perr_sat * $signed({1'b0, kp_p})) +
                                      (ff_delta * $signed({1'b0, pos_ff})) +
                                      tvel_q, vel_lim_q);
                    else
                        vcmd <= clamp(tvel_q, vel_lim_q);
                    m_st <= 3'd3;
                end

                3'd3: begin
                    ev   <= clamp(vcmd - vel_q, 48'sd32767 <<< 12);
                    // set-point weighting in CSV only: in CSP the command carries the
                    // master's velocity feed-forward, which must reach the P term in full
                    ev_p <= (mode == `FOC_MODE_CSV)
                          ? clamp(((vcmd * $signed({1'b0, vel_spw})) >>> 12) - vel_q, 48'sd32767 <<< 12)
                          : clamp(vcmd - vel_q, 48'sd32767 <<< 12);
                    m_st <= 3'd4;
                end

                3'd4: begin
                    pv   <= (ev_p * $signed({1'b0, kp_v})) >>> 12;   // back to the integer-error scale
                    iv   <= (ev   * $signed({1'b0, ki_v})) >>> 12;
                    m_st <= 3'd5;
                end

                3'd5: begin
                    if (vel_mode) begin
                        if (active && !wind_up) integ_v <= integ_v_n;
                        iq_ref <= active ? sat16(clamp(iq_u, iq_lim_s)) : 16'sd0;
                        iq_sat <= active && ((iq_u > iq_lim_s) || (iq_u < -iq_lim_s));
                    end else if (mode == `FOC_MODE_CST) begin
                        iq_ref <= sat16(clamp({{16{target_iq[31]}}, target_iq}, iq_lim_s));
                        iq_sat <= 1'b0;
                    end else begin
                        iq_ref <= 16'sd0;
                        iq_sat <= 1'b0;
                    end
                    m_st <= 3'd0;
                end

                default: m_st <= 3'd0;
            endcase
        end
    end

endmodule
