// ---------------------------------------------------------------------------
// foc_cordic.v
//
// Iterative CORDIC vector rotator: (xo, yo) = R(angle) * (xi, yi)
//   xo = xi*cos(a) - yi*sin(a)
//   yo = xi*sin(a) + yi*cos(a)
// with the CORDIC gain removed. One rotator serves both FOC transforms:
//   Park         : (id, iq) = rotate(i_alpha, i_beta, -theta)
//   inverse Park : (v_alpha, v_beta) = rotate(vd, vq, +theta)
//
// angle: 16-bit, 65536 = 360 deg. 16 iterations + quadrant pre-rotation +
// gain multiply: `done` pulses 19 clk cycles after `start`. Four guard bits
// keep shift truncation out of the result: error <= 2 LSB for inputs up to
// +-8000 (tb/tb_foc_cordic.v).
// ---------------------------------------------------------------------------
module foc_cordic (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               start,
    input  wire signed [15:0] xi,
    input  wire signed [15:0] yi,
    input  wire        [15:0] angle,
    output reg  signed [15:0] xo,
    output reg  signed [15:0] yo,
    output reg                done,
    output wire               busy
);
    localparam G = 4;                        // fractional guard bits (shift truncation)
    localparam W = 20 + G;                   // headroom: |v| * 1.647 * sqrt(2)

    reg signed [W-1:0] x, y;
    reg signed [20:0]  z;                    // angle, 4 fractional bits
    reg        [4:0]   it;
    reg                run, fin;

    // atan(2^-i) in 1/16 angle LSB (20-bit angle path, 4 fractional bits)
    function signed [20:0] atan_lut;
        input [3:0] i;
        case (i)
            4'd0: atan_lut = 21'sd131072;
            4'd1: atan_lut = 21'sd77376;
            4'd2: atan_lut = 21'sd40884;
            4'd3: atan_lut = 21'sd20753;
            4'd4: atan_lut = 21'sd10417;
            4'd5: atan_lut = 21'sd5213;
            4'd6: atan_lut = 21'sd2607;
            4'd7: atan_lut = 21'sd1304;
            4'd8: atan_lut = 21'sd652;
            4'd9: atan_lut = 21'sd326;
            4'd10: atan_lut = 21'sd163;
            4'd11: atan_lut = 21'sd81;
            4'd12: atan_lut = 21'sd41;
            4'd13: atan_lut = 21'sd20;
            4'd14: atan_lut = 21'sd10;
            default: atan_lut = 21'sd5;
        endcase
    endfunction

    // signed angle in (-32768, 32767]
    wire signed [20:0] a_s  = {angle[15], angle, 4'b0000};
    wire signed [W-1:0] xe  = {{(W-16-G){xi[15]}}, xi, {G{1'b0}}};
    wire signed [W-1:0] ye  = {{(W-16-G){yi[15]}}, yi, {G{1'b0}}};

    wire signed [W-1:0] xs  = x >>> it[3:0];
    wire signed [W-1:0] ys  = y >>> it[3:0];

    // gain compensation K = 0.6072529 (Q16 39797)
    wire signed [W+17:0] xk = x * $signed(18'sd39797);
    wire signed [W+17:0] yk = y * $signed(18'sd39797);

    assign busy = run | fin;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            x <= 0; y <= 0; z <= 0; it <= 0; run <= 1'b0; fin <= 1'b0;
            xo <= 16'sd0; yo <= 16'sd0; done <= 1'b0;
        end else begin
            done <= 1'b0;
            if (start && !run && !fin) begin
                // pre-rotate by +-90 deg so the residual angle is within +-90
                if (a_s > 21'sd262144) begin
                    x <= -ye; y <= xe; z <= a_s - 21'sd262144;
                end else if (a_s < -21'sd262144) begin
                    x <= ye;  y <= -xe; z <= a_s + 21'sd262144;
                end else begin
                    x <= xe;  y <= ye;  z <= a_s;
                end
                it  <= 5'd0;
                run <= 1'b1;
            end else if (run) begin
                if (z >= 0) begin
                    x <= x - ys; y <= y + xs; z <= z - atan_lut(it[3:0]);
                end else begin
                    x <= x + ys; y <= y - xs; z <= z + atan_lut(it[3:0]);
                end
                if (it == 5'd15) begin
                    run <= 1'b0;
                    fin <= 1'b1;
                end
                it <= it + 5'd1;
            end else if (fin) begin
                fin <= 1'b0;
                done <= 1'b1;
                // round to nearest while removing the gain and guard bits
                xo <= sat16((xk + (1 <<< (15 + G))) >>> (16 + G));
                yo <= sat16((yk + (1 <<< (15 + G))) >>> (16 + G));
            end
        end
    end

    function signed [15:0] sat16;
        input signed [W+17:0] v;
        sat16 = (v > 32767) ? 16'sd32767 : (v < -32768) ? -16'sd32768 : v[15:0];
    endfunction

endmodule
