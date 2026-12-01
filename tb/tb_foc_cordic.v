// ---------------------------------------------------------------------------
// tb_foc_cordic.v -- unit test of rtl/foc_cordic.v against real-valued
// rotation: 2000 random vectors (up to +-8000) and angles, plus the four
// quadrant boundaries. Pass: |error| <= 2 LSB on both outputs.
// ---------------------------------------------------------------------------
`timescale 1ns/1ps
module tb_foc_cordic;
    reg clk = 1'b0, rst_n = 1'b0;
    always #5 clk = ~clk;

    reg               start = 1'b0;
    reg signed [15:0] xi, yi;
    reg        [15:0] ang;
    wire signed [15:0] xo, yo;
    wire              done;

    foc_cordic dut (.clk (clk), .rst_n (rst_n), .start (start), .xi (xi), .yi (yi),
                    .angle (ang), .xo (xo), .yo (yo), .done (done), .busy ());

    integer n, seed, err, max_err, fails, lat;
    real a, ex, ey, e1, e2;

    task run_one;
        input signed [15:0] x, y;
        input [15:0] an;
        begin
            @(posedge clk); #1 xi = x; yi = y; ang = an; start = 1'b1;
            @(posedge clk); #1 start = 1'b0;
            lat = 1;
            while (!done) begin @(posedge clk); lat = lat + 1; end
            a  = an * 6.283185307179586 / 65536.0;
            ex = x * $cos(a) - y * $sin(a);
            ey = x * $sin(a) + y * $cos(a);
            e1 = xo - ex; if (e1 < 0) e1 = -e1;
            e2 = yo - ey; if (e2 < 0) e2 = -e2;
            if (e1 > max_err) max_err = e1;
            if (e2 > max_err) max_err = e2;
            if (e1 > 2.0 || e2 > 2.0) begin
                fails = fails + 1;
                if (fails < 5) $display("  mismatch x=%0d y=%0d ang=%0d -> (%0d,%0d) expected (%0.1f,%0.1f)",
                                        x, y, an, xo, yo, ex, ey);
            end
        end
    endtask

    initial begin
        seed = 42; max_err = 0; fails = 0;
        repeat (3) @(posedge clk); rst_n = 1'b1;
        run_one(16'sd1000, 16'sd0, 16'd0);
        run_one(16'sd1000, 16'sd0, 16'd16384);
        run_one(16'sd1000, 16'sd0, 16'd32768);
        run_one(16'sd1000, 16'sd0, 16'd49152);
        run_one(16'sd1000, 16'sd500, 16'd16385);
        run_one(-16'sd700, 16'sd1200, 16'd49151);
        for (n = 0; n < 2000; n = n + 1)
            run_one($random(seed) % 8000, $random(seed) % 8000, $random(seed));
        $display("CORDIC: %0d vectors, max error %0d LSB, latency %0d clk", 2006, max_err, lat);
        if (fails == 0) $display("PASS: foc_cordic within 2 LSB");
        else            $display("FAIL: %0d vectors outside 2 LSB", fails);
        $finish;
    end
endmodule
