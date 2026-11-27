// ---------------------------------------------------------------------------
// conv_init_seq.v
//
// Board-level "software" for fpga_converter_top.v: a small sequencer that
// drives axi_lite_master_bfm's command interface, so the converter
// controller is configured over real AXI4-Lite transactions without a CPU.
//
//   after reset : writes the configuration table below (PERIOD, DEADTIME,
//                 gains, limits, initial VREF, FF_GAIN, DUTY_MAX) -- CTRL
//                 is left disabled
//   arm edge    : arm = 1 -> CTRL = EN | CLOSED_LOOP   (soft-starts)
//                 arm = 0 -> CTRL = 0                  (stops switching)
//   set pulse   : VREF  = vref_in (e.g. from board switches)
//   clr pulse   : CTRL  = current EN/CL | FAULT_CLR
//
// Requests that arrive while a transaction is in flight are remembered and
// issued in turn (arm changes first, then set, then clear), so no button
// press is lost. Inputs are expected to be synchronized/debounced already.
//
// The defaults match the power stage simulated in tb/tb_converter_ctrl.v
// (12 V -> 5 V buck, 22 uH / 220 uF, 0.25 sense divider, 3.3 V ADC).
// Re-tune KP/KI/OVP for your own hardware before connecting a power stage.
// ---------------------------------------------------------------------------
`include "conv_ctrl_defines.vh"

module conv_init_seq #(
    parameter [31:0] BASE      = `CONV_BASE,
    parameter [15:0] PERIOD    = 16'd1000,   // 100 kHz @ 100 MHz
    parameter [7:0]  DEADTIME  = 8'd10,      // 100 ns
    parameter [15:0] DUTY_MAX  = 16'd900,    // 90 %
    parameter [15:0] KP        = 16'd128,
    parameter [15:0] KI        = 16'd20,
    parameter [11:0] RAMP_STEP = 12'd8,      // ~2 ms soft-start to 5 V
    parameter [11:0] OVP_LIMIT = 12'd1862,   // 6.0 V
    parameter [11:0] VREF_INIT = 12'd1552,   // 5.0 V
    parameter [15:0] FF_GAIN   = 16'd1250    // ~PERIOD / VIN(codes), Q4.12, +diode-drop margin
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        arm,        // level: 1 = converter enabled
    input  wire        set_pulse,  // write vref_in to VREF
    input  wire        clr_pulse,  // clear latched faults
    input  wire [11:0] vref_in,

    // axi_lite_master_bfm command interface
    output reg         start,
    output reg         rw,
    output reg  [31:0] addr,
    output reg  [31:0] wdata,
    output reg  [3:0]  wstrb,
    input  wire        done,

    output reg         init_done
);

    localparam N_INIT = 9;

    localparam S_INIT  = 2'd0,   // issue table entry idx
               S_WAIT  = 2'd1,   // wait for BFM done
               S_READY = 2'd2;   // service run-time requests

    reg [1:0] state;
    reg [3:0] idx;
    reg       arm_applied;       // arm level last written to CTRL
    reg       set_req, clr_req;

    // Configuration table (offset, value)
    reg [7:0]  tbl_off;
    reg [31:0] tbl_val;
    always @* begin
        case (idx)
            4'd0: begin tbl_off = `CONV_REG_PERIOD;    tbl_val = {16'd0, PERIOD};    end
            4'd1: begin tbl_off = `CONV_REG_DEADTIME;  tbl_val = {24'd0, DEADTIME};  end
            4'd2: begin tbl_off = `CONV_REG_OVP_LIMIT; tbl_val = {20'd0, OVP_LIMIT}; end
            4'd3: begin tbl_off = `CONV_REG_KP;        tbl_val = {16'd0, KP};        end
            4'd4: begin tbl_off = `CONV_REG_KI;        tbl_val = {16'd0, KI};        end
            4'd5: begin tbl_off = `CONV_REG_RAMP_STEP; tbl_val = {20'd0, RAMP_STEP}; end
            4'd6: begin tbl_off = `CONV_REG_VREF;      tbl_val = {20'd0, VREF_INIT}; end
            4'd7: begin tbl_off = `CONV_REG_FF_GAIN;   tbl_val = {16'd0, FF_GAIN};   end
            default: begin tbl_off = `CONV_REG_DUTY_MAX; tbl_val = {16'd0, DUTY_MAX}; end
        endcase
    end


    wire [31:0] ctrl_run = arm_applied ? 32'h3 : 32'h0;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state       <= S_INIT;
            idx         <= 4'd0;
            start       <= 1'b0;
            rw          <= 1'b1;
            addr        <= 32'h0;
            wdata       <= 32'h0;
            wstrb       <= 4'hF;
            init_done   <= 1'b0;
            arm_applied <= 1'b0;
            set_req     <= 1'b0;
            clr_req     <= 1'b0;
        end else begin
            start <= 1'b0;
            if (set_pulse) set_req <= 1'b1;
            if (clr_pulse) clr_req <= 1'b1;

            case (state)
                S_INIT: begin
                    start <= 1'b1;
                    rw    <= 1'b1;
                    wstrb <= 4'hF;
                    addr  <= BASE + tbl_off;
                    wdata <= tbl_val;
                    state <= S_WAIT;
                end

                S_WAIT: begin
                    if (done) begin
                        if (!init_done) begin
                            if (idx == N_INIT - 1) begin
                                init_done <= 1'b1;
                                state     <= S_READY;
                            end else begin
                                idx   <= idx + 4'd1;
                                state <= S_INIT;
                            end
                        end else begin
                            state <= S_READY;
                        end
                    end
                end

                S_READY: begin
                    if (arm != arm_applied) begin
                        start       <= 1'b1;
                        addr        <= BASE + `CONV_REG_CTRL;
                        wdata       <= arm ? 32'h3 : 32'h0;
                        arm_applied <= arm;
                        state       <= S_WAIT;
                    end else if (set_req) begin
                        start   <= 1'b1;
                        addr    <= BASE + `CONV_REG_VREF;
                        wdata   <= {20'd0, vref_in};
                        set_req <= set_pulse;   // keep a pulse that lands this cycle
                        state   <= S_WAIT;
                    end else if (clr_req) begin
                        start   <= 1'b1;
                        addr    <= BASE + `CONV_REG_CTRL;
                        wdata   <= ctrl_run | (32'h1 << `CONV_CTRL_FCLR);
                        clr_req <= clr_pulse;
                        state   <= S_WAIT;
                    end
                end

                default: state <= S_INIT;
            endcase
        end
    end

endmodule
