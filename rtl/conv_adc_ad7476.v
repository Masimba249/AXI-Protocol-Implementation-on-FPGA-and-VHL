// ---------------------------------------------------------------------------
// conv_adc_ad7476.v
//
// SPI reader for an AD7476A-style 12-bit serial ADC (e.g. the ADC on a
// Digilent Pmod AD1). One `trigger` pulse -> one conversion:
//
//   CS_N falls  : ADC samples its input and drives the first of 16 bits
//   16 x SCLK   : 4 leading zeros + 12 data bits, MSB first; the ADC
//                 updates SDATA on each SCLK falling edge
//   CS_N rises  : `data` updated, `valid` pulses for one clk cycle
//
// SCLK idles high. Each bit is sampled at the very end of the SCLK-high
// phase, i.e. just before the falling edge that makes the ADC shift out
// the next one -- the point of maximum setup margin. MISO is passed
// through a 2-FF synchronizer (it is an asynchronous off-chip input);
// with HALF_DIV >= 4 the 2-cycle synchronizer latency still lands well
// inside the stable window of every bit.
//
// SCLK frequency = f_clk / (2 * HALF_DIV). Default HALF_DIV = 8 gives
// 6.25 MHz at 100 MHz (AD7476A max is 20 MHz), so a conversion takes
// ~2.7 us -- comfortably inside a 10 us (100 kHz) PWM period.
//
// A trigger that arrives while a conversion is in progress is ignored.
// ---------------------------------------------------------------------------
module conv_adc_ad7476 #(
    parameter HALF_DIV = 8          // clk cycles per SCLK half-period (>= 4)
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        trigger,

    output reg         adc_cs_n,
    output reg         adc_sclk,
    input  wire        adc_miso,

    output reg  [11:0] data,
    output reg         valid,
    output wire        busy
);

    localparam S_IDLE  = 2'd0,
               S_HIGH  = 2'd1,   // SCLK high, bit stable -> sample at end
               S_LOW   = 2'd2,   // SCLK low, ADC shifting next bit out
               S_QUIET = 2'd3;   // CS_N high, quiet time before next conversion

    reg [1:0]  state;
    reg [7:0]  div_cnt;
    reg [4:0]  bit_cnt;
    reg [15:0] shreg;
    reg [1:0]  miso_sync;

    assign busy = (state != S_IDLE);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) miso_sync <= 2'b00;
        else        miso_sync <= {miso_sync[0], adc_miso};
    end

    wire half_done = (div_cnt == HALF_DIV - 1);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state    <= S_IDLE;
            div_cnt  <= 8'd0;
            bit_cnt  <= 5'd0;
            shreg    <= 16'd0;
            adc_cs_n <= 1'b1;
            adc_sclk <= 1'b1;
            data     <= 12'd0;
            valid    <= 1'b0;
        end else begin
            valid <= 1'b0;

            case (state)
                S_IDLE: begin
                    adc_cs_n <= 1'b1;
                    adc_sclk <= 1'b1;
                    div_cnt  <= 8'd0;
                    bit_cnt  <= 5'd0;
                    if (trigger) begin
                        adc_cs_n <= 1'b0;
                        state    <= S_HIGH;
                    end
                end

                S_HIGH: begin
                    div_cnt <= div_cnt + 8'd1;
                    if (half_done) begin
                        shreg    <= {shreg[14:0], miso_sync[1]};
                        adc_sclk <= 1'b0;
                        div_cnt  <= 8'd0;
                        state    <= S_LOW;
                    end
                end

                S_LOW: begin
                    div_cnt <= div_cnt + 8'd1;
                    if (half_done) begin
                        adc_sclk <= 1'b1;
                        div_cnt  <= 8'd0;
                        if (bit_cnt == 5'd15) begin
                            adc_cs_n <= 1'b1;
                            data     <= shreg[11:0];
                            valid    <= 1'b1;
                            state    <= S_QUIET;
                        end else begin
                            bit_cnt <= bit_cnt + 5'd1;
                            state   <= S_HIGH;
                        end
                    end
                end

                S_QUIET: begin
                    div_cnt <= div_cnt + 8'd1;
                    if (half_done)
                        state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
