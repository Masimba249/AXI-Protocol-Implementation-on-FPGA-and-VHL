// ---------------------------------------------------------------------------
// demo_master_seq.v
//
// Tiny button-triggered sequencer used only by fpga_top.v. On a rising edge
// of `btn_write` it drives one AXI4-Lite write of `sw_data` to the GPIO LED
// register through axi_lite_master_bfm; on a rising edge of `btn_read` it
// issues a read of the same register (result is unused on the board but
// exercises the read path / can be hooked to a debug output).
// No debouncing is done here -- this is an illustrative FPGA demo, not a
// production-grade input path. Add a debounce/synchronizer stage if you
// wire this to a physical button.
// ---------------------------------------------------------------------------
`include "axi_lite_defines.vh"

module demo_master_seq (
    input  wire        clk,
    input  wire        rst_n,

    input  wire         btn_write,
    input  wire         btn_read,
    input  wire [31:0] sw_data,

    output reg          start,
    output reg          rw,
    output reg  [31:0] addr,
    output reg  [31:0] wdata,
    output reg  [3:0]  wstrb,
    input  wire         busy
);

    reg btn_write_d, btn_read_d;

    wire write_pulse = btn_write & ~btn_write_d;
    wire read_pulse  = btn_read  & ~btn_read_d;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            btn_write_d <= 1'b0;
            btn_read_d  <= 1'b0;
            start       <= 1'b0;
            rw          <= 1'b0;
            addr        <= 32'h0;
            wdata       <= 32'h0;
            wstrb       <= 4'hF;
        end else begin
            btn_write_d <= btn_write;
            btn_read_d  <= btn_read;
            start       <= 1'b0;

            if (!busy) begin
                if (write_pulse) begin
                    start <= 1'b1;
                    rw    <= 1'b1;
                    addr  <= `GPIO_BASE + `GPIO_LED_OFFSET;
                    wdata <= sw_data;
                    wstrb <= 4'hF;
                end else if (read_pulse) begin
                    start <= 1'b1;
                    rw    <= 1'b0;
                    addr  <= `GPIO_BASE + `GPIO_SWITCH_OFFSET;
                end
            end
        end
    end

endmodule
