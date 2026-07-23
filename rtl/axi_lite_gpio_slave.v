// ---------------------------------------------------------------------------
// axi_lite_gpio_slave.v
//
// AXI4-Lite slave: 2 registers mapped at base 0x0000_2000.
//   offset 0x0 : LED register  (read/write) -> drives `led_out`
//   offset 0x4 : SWITCH register (read-only) -> reflects `switch_in`
// Writes to the SWITCH register are silently ignored (still ack OKAY, no
// side effect), matching the MATLAB golden model. Unaligned accesses
// return SLVERR, same convention as the other two slaves.
// ---------------------------------------------------------------------------
`include "axi_lite_defines.vh"

module axi_lite_gpio_slave #(
    parameter GPIO_WIDTH = 32
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire [31:0] s_axi_awaddr,
    input  wire         s_axi_awvalid,
    output reg           s_axi_awready,

    input  wire [31:0] s_axi_wdata,
    input  wire [3:0]  s_axi_wstrb,
    input  wire         s_axi_wvalid,
    output reg           s_axi_wready,

    output reg  [1:0]  s_axi_bresp,
    output reg           s_axi_bvalid,
    input  wire          s_axi_bready,

    input  wire [31:0] s_axi_araddr,
    input  wire         s_axi_arvalid,
    output reg           s_axi_arready,

    output reg  [31:0] s_axi_rdata,
    output reg  [1:0]  s_axi_rresp,
    output reg           s_axi_rvalid,
    input  wire          s_axi_rready,

    output reg  [GPIO_WIDTH-1:0] led_out,
    input  wire [GPIO_WIDTH-1:0] switch_in
);

    // ---------------------------- WRITE PATH ------------------------------
    localparam W_IDLE = 2'd0, W_RESP = 2'd1;
    reg [1:0]  wstate;
    reg [31:0] aw_addr_r;
    reg [31:0] w_data_r;
    reg [3:0]  w_strb_r;
    reg        aw_done_r, w_done_r;

    wire aw_hs = s_axi_awvalid && s_axi_awready;
    wire w_hs  = s_axi_wvalid  && s_axi_wready;
    wire write_commit = (wstate == W_IDLE) && (aw_done_r || aw_hs) && (w_done_r || w_hs);

    wire [31:0] eff_awaddr = aw_hs ? s_axi_awaddr : aw_addr_r;
    wire [31:0] eff_wdata  = w_hs  ? s_axi_wdata  : w_data_r;
    wire [3:0]  eff_wstrb  = w_hs  ? s_axi_wstrb  : w_strb_r;
    wire        eff_unaligned = |eff_awaddr[1:0];
    wire        eff_is_led    = (eff_awaddr[2] == 1'b0); // offset 0x0 = LED, 0x4 = SWITCH

    // Byte-strobed merge of the write data into the current LED value,
    // computed at full 32-bit width then truncated to GPIO_WIDTH on write.
    reg [31:0] led_merged;
    always @* begin
        led_merged = {{(32-GPIO_WIDTH){1'b0}}, led_out};
        if (eff_wstrb[0]) led_merged[7:0]   = eff_wdata[7:0];
        if (eff_wstrb[1]) led_merged[15:8]  = eff_wdata[15:8];
        if (eff_wstrb[2]) led_merged[23:16] = eff_wdata[23:16];
        if (eff_wstrb[3]) led_merged[31:24] = eff_wdata[31:24];
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wstate    <= W_IDLE;
            aw_done_r <= 1'b0;
            w_done_r  <= 1'b0;
            aw_addr_r <= 32'h0;
            w_data_r  <= 32'h0;
            w_strb_r  <= 4'h0;
            s_axi_bvalid <= 1'b0;
            s_axi_bresp  <= `AXI_RESP_OKAY;
            led_out      <= {GPIO_WIDTH{1'b0}};
        end else begin
            case (wstate)
                W_IDLE: begin
                    if (aw_hs) begin
                        aw_done_r <= 1'b1;
                        aw_addr_r <= s_axi_awaddr;
                    end
                    if (w_hs) begin
                        w_done_r <= 1'b1;
                        w_data_r <= s_axi_wdata;
                        w_strb_r <= s_axi_wstrb;
                    end

                    if (write_commit) begin
                        wstate       <= W_RESP;
                        s_axi_bvalid <= 1'b1;
                        if (eff_unaligned) begin
                            s_axi_bresp <= `AXI_RESP_SLVERR;
                        end else begin
                            s_axi_bresp <= `AXI_RESP_OKAY;
                            if (eff_is_led)
                                led_out <= led_merged[GPIO_WIDTH-1:0];
                            // writes to the SWITCH register (offset 0x4) are
                            // silently ignored: still OKAY, no side effect
                        end
                    end
                end
                W_RESP: begin
                    if (s_axi_bvalid && s_axi_bready) begin
                        s_axi_bvalid <= 1'b0;
                        wstate       <= W_IDLE;
                        aw_done_r    <= 1'b0;
                        w_done_r     <= 1'b0;
                    end
                end
                default: wstate <= W_IDLE;
            endcase
        end
    end

    always @* begin
        s_axi_awready = (wstate == W_IDLE) && !aw_done_r;
        s_axi_wready  = (wstate == W_IDLE) && !w_done_r;
    end

    // ---------------------------- READ PATH -------------------------------
    localparam R_IDLE = 2'd0, R_DATA = 2'd1;
    reg [1:0] rstate;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rstate       <= R_IDLE;
            s_axi_rvalid <= 1'b0;
            s_axi_rdata  <= 32'h0;
            s_axi_rresp  <= `AXI_RESP_OKAY;
        end else begin
            case (rstate)
                R_IDLE: begin
                    if (s_axi_arvalid && s_axi_arready) begin
                        rstate       <= R_DATA;
                        s_axi_rvalid <= 1'b1;
                        if (|s_axi_araddr[1:0]) begin
                            s_axi_rresp <= `AXI_RESP_SLVERR;
                            s_axi_rdata <= 32'h0;
                        end else if (s_axi_araddr[2] == 1'b0) begin
                            s_axi_rresp <= `AXI_RESP_OKAY;
                            s_axi_rdata <= {{(32-GPIO_WIDTH){1'b0}}, led_out};
                        end else begin
                            s_axi_rresp <= `AXI_RESP_OKAY;
                            s_axi_rdata <= {{(32-GPIO_WIDTH){1'b0}}, switch_in};
                        end
                    end
                end
                R_DATA: begin
                    if (s_axi_rvalid && s_axi_rready) begin
                        s_axi_rvalid <= 1'b0;
                        rstate       <= R_IDLE;
                    end
                end
                default: rstate <= R_IDLE;
            endcase
        end
    end

    always @* begin
        s_axi_arready = (rstate == R_IDLE);
    end

endmodule
