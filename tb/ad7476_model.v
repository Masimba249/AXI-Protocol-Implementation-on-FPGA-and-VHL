// ---------------------------------------------------------------------------
// ad7476_model.v  (simulation only -- not synthesizable)
//
// Behavioural model of an AD7476A 12-bit serial ADC, enough to exercise
// rtl/conv_adc_ad7476.v the way the real part would:
//   - CS_N falling edge samples `analog_code` (track-and-hold) and, after
//     T_EN, drives the first of 16 bits (4 leading zeros + 12 data, MSB
//     first) on SDATA.
//   - Each SCLK falling edge while CS_N is low shifts out the next bit
//     after T_ACC (data-access delay).
//   - SDATA is released (high-Z) T_DIS after CS_N rises.
// Timing values are typical-ish AD7476A numbers at 3.3 V.
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

module ad7476_model #(
    parameter real T_EN  = 20.0,   // ns, CS_N low -> first bit valid
    parameter real T_ACC = 30.0,   // ns, SCLK fall -> next bit valid
    parameter real T_DIS = 25.0    // ns, CS_N high -> SDATA high-Z
) (
    input  wire        cs_n,
    input  wire        sclk,
    input  wire [11:0] analog_code,
    output reg         sdata
);

    reg [15:0] frame;
    integer    nbit;

    initial sdata = 1'bz;

    always @(negedge cs_n) begin
        frame = {4'b0000, analog_code};
        nbit  = 15;
        #(T_EN) if (!cs_n) sdata = frame[15];
    end

    always @(negedge sclk) begin
        if (!cs_n && nbit > 0) begin
            nbit = nbit - 1;
            #(T_ACC) if (!cs_n) sdata = frame[nbit];
        end
    end

    always @(posedge cs_n) begin
        #(T_DIS) if (cs_n) sdata = 1'bz;
    end

endmodule
