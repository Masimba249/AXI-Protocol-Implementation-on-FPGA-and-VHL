// ---------------------------------------------------------------------------
// foc_qei.v
//
// Quadrature encoder interface: 2-FF synchronizers, a digital glitch filter
// (an input must be stable for FILT clk cycles to be accepted) and x4
// decoding into a signed 32-bit position counter. A transition that changes
// both A and B at once is impossible for a valid encoder signal; it is
// counted in `err_cnt` and ignored.
// Direction: A leading B counts up.
// ---------------------------------------------------------------------------
module foc_qei #(
    parameter FILT = 4
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        enc_a,
    input  wire        enc_b,
    output reg  [31:0] pos,
    output reg  [15:0] err_cnt
);
    reg [1:0] sa, sb;
    reg       fa, fb;                    // filtered levels
    reg [3:0] ca, cb;
    reg [1:0] prev;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sa <= 2'b00; sb <= 2'b00; fa <= 1'b0; fb <= 1'b0; ca <= 4'd0; cb <= 4'd0;
        end else begin
            sa <= {sa[0], enc_a};
            sb <= {sb[0], enc_b};
            if (sa[1] == fa) ca <= 4'd0;
            else if (ca == FILT - 1) begin ca <= 4'd0; fa <= sa[1]; end
            else ca <= ca + 4'd1;
            if (sb[1] == fb) cb <= 4'd0;
            else if (cb == FILT - 1) begin cb <= 4'd0; fb <= sb[1]; end
            else cb <= cb + 4'd1;
        end
    end

    // Gray sequence 00 -> 10 -> 11 -> 01 -> 00 (A,B) counts up
    wire [1:0] cur = {fa, fb};
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prev <= 2'b00; pos <= 32'd0; err_cnt <= 16'd0;
        end else begin
            prev <= cur;
            case ({prev, cur})
                4'b00_10, 4'b10_11, 4'b11_01, 4'b01_00: pos <= pos + 32'd1;
                4'b00_01, 4'b01_11, 4'b11_10, 4'b10_00: pos <= pos - 32'd1;
                4'b00_11, 4'b11_00, 4'b01_10, 4'b10_01:
                    if (err_cnt != 16'hFFFF) err_cnt <= err_cnt + 16'd1;
                default: ;
            endcase
        end
    end
endmodule
