// ---------------------------------------------------------------------------
// adc_ad7476_dual.v
//
// Reads two AD7476A ADCs that share CS_N and SCLK and are converted
// simultaneously (e.g. both channels of a Digilent Pmod AD1) -- used for the
// two phase-current samples of the FOC drive, which must be taken at the
// same instant. Same timing as conv_adc_ad7476.v: SCLK idles high, each
// bit sampled at the end of the SCLK-high phase through a 2-FF synchronizer,
// 16 SCLKs per conversion (4 leading zeros + 12 data bits).
// ---------------------------------------------------------------------------
module adc_ad7476_dual #(
    parameter HALF_DIV = 8
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        trigger,
    output reg         adc_cs_n,
    output reg         adc_sclk,
    input  wire        adc_miso0,
    input  wire        adc_miso1,
    output reg  [11:0] data0,
    output reg  [11:0] data1,
    output reg         valid,
    output wire        busy
);
    localparam S_IDLE = 2'd0, S_HIGH = 2'd1, S_LOW = 2'd2, S_QUIET = 2'd3;

    reg [1:0]  state;
    reg [7:0]  div_cnt;
    reg [4:0]  bit_cnt;
    reg [15:0] sh0, sh1;
    reg [1:0]  m0, m1;

    assign busy = (state != S_IDLE);
    wire half_done = (div_cnt == HALF_DIV - 1);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin m0 <= 2'b00; m1 <= 2'b00; end
        else begin m0 <= {m0[0], adc_miso0}; m1 <= {m1[0], adc_miso1}; end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE; div_cnt <= 8'd0; bit_cnt <= 5'd0; sh0 <= 16'd0; sh1 <= 16'd0;
            adc_cs_n <= 1'b1; adc_sclk <= 1'b1; data0 <= 12'd0; data1 <= 12'd0; valid <= 1'b0;
        end else begin
            valid <= 1'b0;
            case (state)
                S_IDLE: begin
                    adc_cs_n <= 1'b1; adc_sclk <= 1'b1; div_cnt <= 8'd0; bit_cnt <= 5'd0;
                    if (trigger) begin adc_cs_n <= 1'b0; state <= S_HIGH; end
                end
                S_HIGH: begin
                    div_cnt <= div_cnt + 8'd1;
                    if (half_done) begin
                        sh0 <= {sh0[14:0], m0[1]};
                        sh1 <= {sh1[14:0], m1[1]};
                        adc_sclk <= 1'b0; div_cnt <= 8'd0; state <= S_LOW;
                    end
                end
                S_LOW: begin
                    div_cnt <= div_cnt + 8'd1;
                    if (half_done) begin
                        adc_sclk <= 1'b1; div_cnt <= 8'd0;
                        if (bit_cnt == 5'd15) begin
                            adc_cs_n <= 1'b1;
                            data0 <= sh0[11:0]; data1 <= sh1[11:0];
                            valid <= 1'b1;
                            state <= S_QUIET;
                        end else begin
                            bit_cnt <= bit_cnt + 5'd1; state <= S_HIGH;
                        end
                    end
                end
                S_QUIET: begin
                    div_cnt <= div_cnt + 8'd1;
                    if (half_done) state <= S_IDLE;
                end
            endcase
        end
    end
endmodule
