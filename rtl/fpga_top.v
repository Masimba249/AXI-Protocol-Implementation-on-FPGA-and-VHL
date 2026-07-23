// ---------------------------------------------------------------------------
// fpga_top.v
//
// Illustrative FPGA top level tying the whole AXI4-Lite fabric to physical
// board I/O:
//   - press `btn_write`  -> AXI4-Lite write of the current switches to the
//                            GPIO LED register (through the full
//                            master -> interconnect -> gpio slave path)
//   - `led`               -> driven live by the GPIO slave's LED register
//   - the regfile and mem slaves are also instantiated (address space
//     reachable, but nothing on this particular board demo drives them --
//     they exist so the interconnect is exercised with all 3 slaves on
//     real hardware, not just in simulation)
//
// This is a teaching/demo top level, not a production design: no button
// debouncing, no clock-domain crossing, no PLL. See constraints/ for an
// example (unofficial) pin mapping that must be adapted to your actual
// board before use.
// ---------------------------------------------------------------------------
`include "axi_lite_defines.vh"

module fpga_top #(
    parameter GPIO_WIDTH = 16
) (
    input  wire                    clk,
    input  wire                    rst,        // active-high board reset button
    input  wire                    btn_write,
    input  wire                    btn_read,
    input  wire [GPIO_WIDTH-1:0]   sw,
    output wire [GPIO_WIDTH-1:0]   led
);

    wire rst_n = ~rst;

    // ---------------- demo master sequencer <-> BFM command interface ------
    wire         cmd_start, cmd_rw, cmd_busy, cmd_done;
    wire [31:0] cmd_addr, cmd_wdata, cmd_rdata;
    wire [3:0]  cmd_wstrb;
    wire [1:0]  cmd_resp;

    demo_master_seq u_demo_seq (
        .clk       (clk),
        .rst_n     (rst_n),
        .btn_write (btn_write),
        .btn_read  (btn_read),
        .sw_data   ({{(32-GPIO_WIDTH){1'b0}}, sw}),
        .start     (cmd_start),
        .rw        (cmd_rw),
        .addr      (cmd_addr),
        .wdata     (cmd_wdata),
        .wstrb     (cmd_wstrb),
        .busy      (cmd_busy)
    );

    // ---------------- AXI4-Lite master BFM ---------------------------------
    wire [31:0] m_awaddr, m_wdata, m_araddr;
    wire [3:0]  m_wstrb;
    wire        m_awvalid, m_awready, m_wvalid, m_wready;
    wire [1:0]  m_bresp; wire m_bvalid, m_bready;
    wire        m_arvalid, m_arready;
    wire [31:0] m_rdata; wire [1:0] m_rresp; wire m_rvalid, m_rready;

    axi_lite_master_bfm u_master (
        .clk (clk), .rst_n (rst_n),
        .start (cmd_start), .rw (cmd_rw), .addr (cmd_addr),
        .wdata (cmd_wdata), .wstrb (cmd_wstrb),
        .busy (cmd_busy), .done (cmd_done), .rdata (cmd_rdata), .resp (cmd_resp),
        .m_axi_awaddr (m_awaddr), .m_axi_awvalid (m_awvalid), .m_axi_awready (m_awready),
        .m_axi_wdata (m_wdata), .m_axi_wstrb (m_wstrb), .m_axi_wvalid (m_wvalid), .m_axi_wready (m_wready),
        .m_axi_bresp (m_bresp), .m_axi_bvalid (m_bvalid), .m_axi_bready (m_bready),
        .m_axi_araddr (m_araddr), .m_axi_arvalid (m_arvalid), .m_axi_arready (m_arready),
        .m_axi_rdata (m_rdata), .m_axi_rresp (m_rresp), .m_axi_rvalid (m_rvalid), .m_axi_rready (m_rready)
    );

    // ---------------- interconnect <-> slave ports -------------------------
    wire [31:0] m0_awaddr, m0_wdata, m0_araddr, m0_rdata;
    wire [3:0]  m0_wstrb; wire [1:0] m0_bresp, m0_rresp;
    wire m0_awvalid, m0_awready, m0_wvalid, m0_wready, m0_bvalid, m0_bready;
    wire m0_arvalid, m0_arready, m0_rvalid, m0_rready;

    wire [31:0] m1_awaddr, m1_wdata, m1_araddr, m1_rdata;
    wire [3:0]  m1_wstrb; wire [1:0] m1_bresp, m1_rresp;
    wire m1_awvalid, m1_awready, m1_wvalid, m1_wready, m1_bvalid, m1_bready;
    wire m1_arvalid, m1_arready, m1_rvalid, m1_rready;

    wire [31:0] m2_awaddr, m2_wdata, m2_araddr, m2_rdata;
    wire [3:0]  m2_wstrb; wire [1:0] m2_bresp, m2_rresp;
    wire m2_awvalid, m2_awready, m2_wvalid, m2_wready, m2_bvalid, m2_bready;
    wire m2_arvalid, m2_arready, m2_rvalid, m2_rready;

    axi_lite_interconnect u_ic (
        .clk (clk), .rst_n (rst_n),
        .s_axi_awaddr (m_awaddr), .s_axi_awvalid (m_awvalid), .s_axi_awready (m_awready),
        .s_axi_wdata (m_wdata), .s_axi_wstrb (m_wstrb), .s_axi_wvalid (m_wvalid), .s_axi_wready (m_wready),
        .s_axi_bresp (m_bresp), .s_axi_bvalid (m_bvalid), .s_axi_bready (m_bready),
        .s_axi_araddr (m_araddr), .s_axi_arvalid (m_arvalid), .s_axi_arready (m_arready),
        .s_axi_rdata (m_rdata), .s_axi_rresp (m_rresp), .s_axi_rvalid (m_rvalid), .s_axi_rready (m_rready),

        .m0_axi_awaddr (m0_awaddr), .m0_axi_awvalid (m0_awvalid), .m0_axi_awready (m0_awready),
        .m0_axi_wdata (m0_wdata), .m0_axi_wstrb (m0_wstrb), .m0_axi_wvalid (m0_wvalid), .m0_axi_wready (m0_wready),
        .m0_axi_bresp (m0_bresp), .m0_axi_bvalid (m0_bvalid), .m0_axi_bready (m0_bready),
        .m0_axi_araddr (m0_araddr), .m0_axi_arvalid (m0_arvalid), .m0_axi_arready (m0_arready),
        .m0_axi_rdata (m0_rdata), .m0_axi_rresp (m0_rresp), .m0_axi_rvalid (m0_rvalid), .m0_axi_rready (m0_rready),

        .m1_axi_awaddr (m1_awaddr), .m1_axi_awvalid (m1_awvalid), .m1_axi_awready (m1_awready),
        .m1_axi_wdata (m1_wdata), .m1_axi_wstrb (m1_wstrb), .m1_axi_wvalid (m1_wvalid), .m1_axi_wready (m1_wready),
        .m1_axi_bresp (m1_bresp), .m1_axi_bvalid (m1_bvalid), .m1_axi_bready (m1_bready),
        .m1_axi_araddr (m1_araddr), .m1_axi_arvalid (m1_arvalid), .m1_axi_arready (m1_arready),
        .m1_axi_rdata (m1_rdata), .m1_axi_rresp (m1_rresp), .m1_axi_rvalid (m1_rvalid), .m1_axi_rready (m1_rready),

        .m2_axi_awaddr (m2_awaddr), .m2_axi_awvalid (m2_awvalid), .m2_axi_awready (m2_awready),
        .m2_axi_wdata (m2_wdata), .m2_axi_wstrb (m2_wstrb), .m2_axi_wvalid (m2_wvalid), .m2_axi_wready (m2_wready),
        .m2_axi_bresp (m2_bresp), .m2_axi_bvalid (m2_bvalid), .m2_axi_bready (m2_bready),
        .m2_axi_araddr (m2_araddr), .m2_axi_arvalid (m2_arvalid), .m2_axi_arready (m2_arready),
        .m2_axi_rdata (m2_rdata), .m2_axi_rresp (m2_rresp), .m2_axi_rvalid (m2_rvalid), .m2_axi_rready (m2_rready)
    );

    axi_lite_regfile_slave u_regfile (
        .clk (clk), .rst_n (rst_n),
        .s_axi_awaddr (m0_awaddr), .s_axi_awvalid (m0_awvalid), .s_axi_awready (m0_awready),
        .s_axi_wdata (m0_wdata), .s_axi_wstrb (m0_wstrb), .s_axi_wvalid (m0_wvalid), .s_axi_wready (m0_wready),
        .s_axi_bresp (m0_bresp), .s_axi_bvalid (m0_bvalid), .s_axi_bready (m0_bready),
        .s_axi_araddr (m0_araddr), .s_axi_arvalid (m0_arvalid), .s_axi_arready (m0_arready),
        .s_axi_rdata (m0_rdata), .s_axi_rresp (m0_rresp), .s_axi_rvalid (m0_rvalid), .s_axi_rready (m0_rready)
    );

    axi_lite_mem_slave u_mem (
        .clk (clk), .rst_n (rst_n),
        .s_axi_awaddr (m1_awaddr), .s_axi_awvalid (m1_awvalid), .s_axi_awready (m1_awready),
        .s_axi_wdata (m1_wdata), .s_axi_wstrb (m1_wstrb), .s_axi_wvalid (m1_wvalid), .s_axi_wready (m1_wready),
        .s_axi_bresp (m1_bresp), .s_axi_bvalid (m1_bvalid), .s_axi_bready (m1_bready),
        .s_axi_araddr (m1_araddr), .s_axi_arvalid (m1_arvalid), .s_axi_arready (m1_arready),
        .s_axi_rdata (m1_rdata), .s_axi_rresp (m1_rresp), .s_axi_rvalid (m1_rvalid), .s_axi_rready (m1_rready)
    );

    axi_lite_gpio_slave #(.GPIO_WIDTH (GPIO_WIDTH)) u_gpio (
        .clk (clk), .rst_n (rst_n),
        .s_axi_awaddr (m2_awaddr), .s_axi_awvalid (m2_awvalid), .s_axi_awready (m2_awready),
        .s_axi_wdata (m2_wdata), .s_axi_wstrb (m2_wstrb), .s_axi_wvalid (m2_wvalid), .s_axi_wready (m2_wready),
        .s_axi_bresp (m2_bresp), .s_axi_bvalid (m2_bvalid), .s_axi_bready (m2_bready),
        .s_axi_araddr (m2_araddr), .s_axi_arvalid (m2_arvalid), .s_axi_arready (m2_arready),
        .s_axi_rdata (m2_rdata), .s_axi_rresp (m2_rresp), .s_axi_rvalid (m2_rvalid), .s_axi_rready (m2_rready),
        .led_out (led), .switch_in (sw)
    );

endmodule
