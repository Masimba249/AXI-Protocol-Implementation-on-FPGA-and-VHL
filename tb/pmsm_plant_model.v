// ---------------------------------------------------------------------------
// pmsm_plant_model.v  (simulation only -- not synthesizable)
//
// Two-level inverter + surface PMSM + mechanics + incremental encoder +
// current-sense front end, stepped with forward Euler once per `clk` edge
// and driven by the real gate signals:
//
//   inverter : leg = VDC (high side on), 0 (low side on); during dead time
//              the body diodes set the leg by current sign (-VD / VDC+VD).
//              With all six gates off the phase currents decay into the DC
//              bus at VDC/L (diode freewheeling, simplified).
//   motor    : alpha/beta frame,  L di/dt = v - R i - e,
//              e_alpha = -we*psi*sin(th_e), e_beta = we*psi*cos(th_e)
//              Te = 1.5 * PP * psi * iq
//   mechanics: J dw/dt = Te - B*w - T_load - Coulomb friction (stick/slip)
//   encoder  : CPR counts per mechanical rev, x4 quadrature A/B; counting
//              starts at 0 at the (random) power-up rotor angle THETA0
//   sensing  : adc = offset + I_GAIN * i  (12-bit), per-phase offset errors
//
// Public reals for the testbench: i_a, i_b, i_d, i_q, w_m, th_m, th_e,
// torque, and the adjustable t_load and b_visc (test fixture).
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

module pmsm_plant_model #(
    parameter real VDC    = 24.0,      // V
    parameter real VD     = 0.7,       // V, body diode
    parameter real RS     = 0.5,       // ohm, phase resistance
    parameter real LS     = 0.5e-3,    // H, phase inductance
    parameter real PSI    = 0.01,      // Wb, PM flux linkage
    parameter integer PP  = 4,         // pole pairs
    parameter real JM     = 5.0e-6,    // kg m^2
    parameter real B0     = 5.0e-5,    // N m s / rad
    parameter real TC     = 0.003,     // N m, Coulomb friction
    parameter integer CPR = 16384,     // encoder counts / rev (x4)
    parameter real THETA0 = 1.2345,    // rad, rotor angle at power-up
    parameter real I_GAIN = 160.0,     // ADC codes per A
    parameter integer OFF_A = 2055,    // true zero-current codes (not 2048:
    parameter integer OFF_B = 2043,    //  the drive must calibrate them)
    parameter real DT     = 10.0e-9
) (
    input  wire        clk,
    input  wire        ah, al, bh, bl, ch, cl,
    output reg         enc_a,
    output reg         enc_b,
    output reg  [11:0] adc_code_a,
    output reg  [11:0] adc_code_b
);
    localparam real TWO_PI = 6.283185307179586;
    localparam real SQ3    = 1.7320508075688772;

    real t_load, b_visc;
    real i_al, i_be, i_a, i_b, i_c, i_d, i_q;
    real w_m, th_m, th_e, torque, w_e;
    real va, vb, vc, vn, v_al, v_be, e_al, e_be, s, c, acc, tf, code;
    integer cnt, cnt_prev;

    function real leg;
        input hs, ls;
        input real i;
        begin
            if (hs)            leg = VDC;
            else if (ls)       leg = 0.0;
            else if (i > 0.0)  leg = -VD;
            else if (i < 0.0)  leg = VDC + VD;
            else               leg = VDC / 2.0;
        end
    endfunction

    function [11:0] to_code;
        input integer off;
        input real i;
        begin
            code = off + I_GAIN * i;
            if (code < 0.0)         to_code = 12'd0;
            else if (code > 4095.0) to_code = 12'd4095;
            else                    to_code = $rtoi(code + 0.5);
        end
    endfunction

    initial begin
        t_load = 0.0; b_visc = B0;
        i_al = 0.0; i_be = 0.0; i_a = 0.0; i_b = 0.0; i_c = 0.0; i_d = 0.0; i_q = 0.0;
        w_m = 0.0; th_m = THETA0; th_e = PP * THETA0; torque = 0.0;
        cnt = 0; cnt_prev = 0; enc_a = 1'b0; enc_b = 1'b0;
        adc_code_a = OFF_A; adc_code_b = OFF_B;
    end

    always @(posedge clk) begin
        if ((ah && al) || (bh && bl) || (ch && cl))
            $display("[%0t] PLANT: SHOOT-THROUGH", $time);

        s = $sin(th_e);
        c = $cos(th_e);
        w_e = PP * w_m;

        if (!ah && !al && !bh && !bl && !ch && !cl) begin
            // bridge off: diode freewheeling returns the current to the bus
            if (i_al > 0.0) i_al = (i_al > VDC / LS * DT) ? i_al - VDC / LS * DT : 0.0;
            else            i_al = (i_al < -VDC / LS * DT) ? i_al + VDC / LS * DT : 0.0;
            if (i_be > 0.0) i_be = (i_be > VDC / LS * DT) ? i_be - VDC / LS * DT : 0.0;
            else            i_be = (i_be < -VDC / LS * DT) ? i_be + VDC / LS * DT : 0.0;
        end else begin
            va = leg(ah, al, i_a);
            vb = leg(bh, bl, i_b);
            vc = leg(ch, cl, i_c);
            vn = (va + vb + vc) / 3.0;
            v_al = va - vn;
            v_be = ((vb - vn) - (vc - vn)) / SQ3;
            e_al = -w_e * PSI * s;
            e_be =  w_e * PSI * c;
            i_al = i_al + (v_al - RS * i_al - e_al) / LS * DT;
            i_be = i_be + (v_be - RS * i_be - e_be) / LS * DT;
        end

        i_a = i_al;
        i_b = -0.5 * i_al + 0.5 * SQ3 * i_be;
        i_c = -i_a - i_b;
        i_d =  i_al * c + i_be * s;
        i_q = -i_al * s + i_be * c;
        torque = 1.5 * PP * PSI * i_q;

        // mechanics with stick-slip Coulomb friction
        acc = torque - b_visc * w_m - t_load;
        if (w_m > 1.0e-4)       tf = TC;
        else if (w_m < -1.0e-4) tf = -TC;
        else if (acc > TC)      tf = TC;
        else if (acc < -TC)     tf = -TC;
        else                    tf = acc;            // stuck
        w_m  = w_m + (acc - tf) / JM * DT;
        th_m = th_m + w_m * DT;
        th_e = PP * th_m;

        // encoder: x4 counts from the power-up angle
        code = (th_m - THETA0) * CPR / TWO_PI;          // (reuse scratch real)
        cnt  = $rtoi(code);
        if (code < 0.0 && cnt != code) cnt = cnt - 1;   // floor
        if (cnt != cnt_prev) begin
            case (((cnt % 4) + 4) % 4)
                0: begin enc_a = 1'b0; enc_b = 1'b0; end
                1: begin enc_a = 1'b1; enc_b = 1'b0; end
                2: begin enc_a = 1'b1; enc_b = 1'b1; end
                default: begin enc_a = 1'b0; enc_b = 1'b1; end
            endcase
            cnt_prev = cnt;
        end

        adc_code_a = to_code(OFF_A, i_a);
        adc_code_b = to_code(OFF_B, i_b);
    end
endmodule
