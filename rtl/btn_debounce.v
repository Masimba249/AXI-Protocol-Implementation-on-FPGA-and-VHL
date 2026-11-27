// ---------------------------------------------------------------------------
// btn_debounce.v
//
// 2-FF synchronizer + counter debouncer for a mechanical button or switch.
// `level` follows the input only after it has been stable for STABLE_CYCLES
// clk cycles (default 1 ms at 100 MHz); `rise` pulses for one cycle on each
// debounced 0 -> 1 transition, `fall` on each 1 -> 0.
// ---------------------------------------------------------------------------
module btn_debounce #(
    parameter STABLE_CYCLES = 100_000,
    parameter CNT_W         = 17
) (
    input  wire clk,
    input  wire rst_n,
    input  wire din,      // raw, asynchronous
    output reg  level,
    output reg  rise,
    output reg  fall
);

    reg [1:0]       sync;
    reg [CNT_W-1:0] cnt;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sync  <= 2'b00;
            cnt   <= {CNT_W{1'b0}};
            level <= 1'b0;
            rise  <= 1'b0;
            fall  <= 1'b0;
        end else begin
            sync <= {sync[0], din};
            rise <= 1'b0;
            fall <= 1'b0;

            if (sync[1] == level) begin
                cnt <= {CNT_W{1'b0}};
            end else if (cnt == STABLE_CYCLES - 1) begin
                cnt   <= {CNT_W{1'b0}};
                level <= sync[1];
                rise  <=  sync[1];
                fall  <= ~sync[1];
            end else begin
                cnt <= cnt + 1'b1;
            end
        end
    end

endmodule
