// ---------------------------------------------------------------------------
// buck_plant_model.v  (simulation only -- not synthesizable)
//
// Switching (not averaged) model of a synchronous buck power stage, stepped
// with forward Euler once per `clk` rising edge. It is driven by the real
// gate commands so dead time, minimum pulses and DCM all show up exactly as
// they would on hardware:
//
//   hs_on           : switch node = VIN
//   ls_on           : switch node = 0 (synchronous rectifier, current may
//                     go negative)
//   both off, iL>0  : low-side body diode conducts, switch node = -VDIODE
//   both off, iL<0  : high-side body diode conducts, switch node = VIN+VDIODE
//   both off, iL=0  : no current path (DCM / disabled stage); a diode
//                     current that reaches zero stays at zero
//
//     L diL/dt = v_sw - iL*DCR - v_out
//     C dvC/dt = iL - v_out/R_LOAD
//     v_out    = vC + ESR*(iL - v_out/R_LOAD)   (solved for v_out)
//
// The sensed output voltage is scaled by a resistive divider and quantized
// to a 12-bit ADC code (`adc_code`), which the AD7476A model samples.
//
// `r_load` is a public real so the testbench can apply load steps via a
// hierarchical assignment (u_plant.r_load = 2.5;).
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

module buck_plant_model #(
    parameter real VIN      = 12.0,     // V
    parameter real L        = 22.0e-6,  // H
    parameter real C        = 220.0e-6, // F
    parameter real DCR      = 0.030,    // ohm, inductor
    parameter real ESR      = 0.010,    // ohm, output capacitor
    parameter real VDIODE   = 0.7,      // V, low-side body diode
    parameter real DT       = 10.0e-9,  // s, one clk period
    parameter real DIV_GAIN = 0.25,     // sense divider (Vout -> ADC pin)
    parameter real ADC_VREF = 3.3       // V, ADC full scale
) (
    input  wire        clk,
    input  wire        hs_on,
    input  wire        ls_on,
    output reg  [11:0] adc_code
);

    real r_load;
    real i_l;
    real v_c;
    real v_out;
    real v_sw;
    real code_r;
    real i_prev;

    initial begin
        r_load   = 5.0;
        i_l      = 0.0;
        v_c      = 0.0;
        v_out    = 0.0;
        adc_code = 12'd0;
    end

    always @(posedge clk) begin
        if (hs_on && ls_on) begin
            // Shoot-through: should never happen (the testbench also flags it)
            $display("[%0t] PLANT: SHOOT-THROUGH (hs_on && ls_on)", $time);
        end

        if (hs_on)
            v_sw = VIN;
        else if (ls_on)
            v_sw = 0.0;
        else if (i_l > 0.0)
            v_sw = -VDIODE;         // low-side body diode
        else if (i_l < 0.0)
            v_sw = VIN + VDIODE;    // high-side body diode
        else
            v_sw = v_out;           // no current path: inductor has no voltage

        v_out = (v_c + ESR * i_l) / (1.0 + ESR / r_load);

        i_prev = i_l;
        i_l = i_l + (v_sw - i_l * DCR - v_out) / L * DT;
        if (!hs_on && !ls_on && ((i_prev > 0.0 && i_l < 0.0) || (i_prev < 0.0 && i_l > 0.0) || i_prev == 0.0))
            i_l = 0.0;              // conducting diode turns off at zero current

        v_c = v_c + (i_l - v_out / r_load) / C * DT;

        code_r = v_out * DIV_GAIN / ADC_VREF * 4096.0;
        if (code_r < 0.0)
            adc_code = 12'd0;
        else if (code_r > 4095.0)
            adc_code = 12'd4095;
        else
            adc_code = $rtoi(code_r + 0.5);
    end

endmodule
