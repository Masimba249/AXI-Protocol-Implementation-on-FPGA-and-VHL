// ---------------------------------------------------------------------------
// axi_lite_interconnect.v
//
// 1 master port x 3 slave ports AXI4-Lite interconnect with static address
// decoding. See rtl/axi_lite_defines.vh for the memory map:
//   Slave 0 (regfile) : 0x0000_0000 - 0x0000_003F
//   Slave 1 (mem)     : 0x0000_1000 - 0x0000_13FF
//   Slave 2 (gpio)    : 0x0000_2000 - 0x0000_2007
// Any address outside those ranges is answered internally with DECERR,
// without forwarding the transaction to any slave.
//
// Write and read channels are independent FSMs (as AXI4-Lite allows), each
// supporting a single outstanding transaction. The write FSM tracks AW and
// W handshakes independently (they may complete on different cycles) and
// freezes the routing decision (`aw_sel`) the moment the AW handshake
// occurs, so W/B are always routed to the slave that was actually addressed.
//
// This is a hand-written, from-scratch design (not derived from any vendor
// IP), written for a from-scratch AXI4-Lite teaching/verification project.
// ---------------------------------------------------------------------------
`include "axi_lite_defines.vh"

module axi_lite_interconnect (
    input  wire        clk,
    input  wire        rst_n,

    // ---------------- Slave port: connects to the master ------------------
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

    // ---------------- Master port 0: regfile slave --------------------
    output reg  [31:0] m0_axi_awaddr,
    output reg           m0_axi_awvalid,
    input  wire          m0_axi_awready,
    output reg  [31:0] m0_axi_wdata,
    output reg  [3:0]  m0_axi_wstrb,
    output reg           m0_axi_wvalid,
    input  wire          m0_axi_wready,
    input  wire [1:0]  m0_axi_bresp,
    input  wire          m0_axi_bvalid,
    output reg           m0_axi_bready,
    output reg  [31:0] m0_axi_araddr,
    output reg           m0_axi_arvalid,
    input  wire          m0_axi_arready,
    input  wire [31:0] m0_axi_rdata,
    input  wire [1:0]  m0_axi_rresp,
    input  wire          m0_axi_rvalid,
    output reg           m0_axi_rready,

    // ---------------- Master port 1: mem slave --------------------------
    output reg  [31:0] m1_axi_awaddr,
    output reg           m1_axi_awvalid,
    input  wire          m1_axi_awready,
    output reg  [31:0] m1_axi_wdata,
    output reg  [3:0]  m1_axi_wstrb,
    output reg           m1_axi_wvalid,
    input  wire          m1_axi_wready,
    input  wire [1:0]  m1_axi_bresp,
    input  wire          m1_axi_bvalid,
    output reg           m1_axi_bready,
    output reg  [31:0] m1_axi_araddr,
    output reg           m1_axi_arvalid,
    input  wire          m1_axi_arready,
    input  wire [31:0] m1_axi_rdata,
    input  wire [1:0]  m1_axi_rresp,
    input  wire          m1_axi_rvalid,
    output reg           m1_axi_rready,

    // ---------------- Master port 2: gpio slave -------------------------
    output reg  [31:0] m2_axi_awaddr,
    output reg           m2_axi_awvalid,
    input  wire          m2_axi_awready,
    output reg  [31:0] m2_axi_wdata,
    output reg  [3:0]  m2_axi_wstrb,
    output reg           m2_axi_wvalid,
    input  wire          m2_axi_wready,
    input  wire [1:0]  m2_axi_bresp,
    input  wire          m2_axi_bvalid,
    output reg           m2_axi_bready,
    output reg  [31:0] m2_axi_araddr,
    output reg           m2_axi_arvalid,
    input  wire          m2_axi_arready,
    input  wire [31:0] m2_axi_rdata,
    input  wire [1:0]  m2_axi_rresp,
    input  wire          m2_axi_rvalid,
    output reg           m2_axi_rready
);

    // ------------------------------------------------------------------
    // Address decode function, shared by write and read paths
    // ------------------------------------------------------------------
    function [1:0] decode_addr;
        input [31:0] addr;
        begin
            if (addr >= `REGFILE_BASE && addr <= `REGFILE_HIGH)
                decode_addr = `SEL_REGFILE;
            else if (addr >= `MEM_BASE && addr <= `MEM_HIGH)
                decode_addr = `SEL_MEM;
            else if (addr >= `GPIO_BASE && addr <= `GPIO_HIGH)
                decode_addr = `SEL_GPIO;
            else
                decode_addr = `SEL_NONE;
        end
    endfunction

    // ==================================================================
    // WRITE PATH
    // ==================================================================
    localparam W_IDLE = 2'd0, W_RESP = 2'd1;

    reg [1:0] wstate;
    reg [1:0] aw_sel;      // frozen slave select for this write transaction
    reg       aw_done_r, w_done_r;

    wire [1:0] aw_sel_live = decode_addr(s_axi_awaddr);
    wire       aw_hs = s_axi_awvalid && s_axi_awready;
    wire       w_hs  = s_axi_wvalid  && s_axi_wready;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wstate    <= W_IDLE;
            aw_sel    <= `SEL_NONE;
            aw_done_r <= 1'b0;
            w_done_r  <= 1'b0;
        end else begin
            case (wstate)
                W_IDLE: begin
                    if (aw_hs) begin
                        aw_done_r <= 1'b1;
                        aw_sel    <= aw_sel_live;
                    end
                    if (w_hs)
                        w_done_r <= 1'b1;

                    if ((aw_done_r || aw_hs) && (w_done_r || w_hs))
                        wstate <= W_RESP;
                end

                W_RESP: begin
                    if (s_axi_bvalid && s_axi_bready) begin
                        wstate    <= W_IDLE;
                        aw_done_r <= 1'b0;
                        w_done_r  <= 1'b0;
                        aw_sel    <= `SEL_NONE;
                    end
                end

                default: wstate <= W_IDLE;
            endcase
        end
    end

    // Combinational routing for the write path
    always @* begin
        // Defaults: nobody selected
        m0_axi_awaddr = s_axi_awaddr; m0_axi_awvalid = 1'b0;
        m1_axi_awaddr = s_axi_awaddr; m1_axi_awvalid = 1'b0;
        m2_axi_awaddr = s_axi_awaddr; m2_axi_awvalid = 1'b0;
        m0_axi_wdata = s_axi_wdata; m0_axi_wstrb = s_axi_wstrb; m0_axi_wvalid = 1'b0;
        m1_axi_wdata = s_axi_wdata; m1_axi_wstrb = s_axi_wstrb; m1_axi_wvalid = 1'b0;
        m2_axi_wdata = s_axi_wdata; m2_axi_wstrb = s_axi_wstrb; m2_axi_wvalid = 1'b0;
        m0_axi_bready = 1'b0; m1_axi_bready = 1'b0; m2_axi_bready = 1'b0;

        s_axi_awready = 1'b0;
        s_axi_wready  = 1'b0;
        s_axi_bvalid  = 1'b0;
        s_axi_bresp   = `AXI_RESP_OKAY;

        if (wstate == W_IDLE) begin
            case (aw_sel_live)
                `SEL_REGFILE: begin
                    if (!aw_done_r) begin
                        m0_axi_awvalid = s_axi_awvalid;
                        s_axi_awready  = m0_axi_awready;
                    end
                    if (!w_done_r) begin
                        m0_axi_wvalid = s_axi_wvalid;
                        s_axi_wready  = m0_axi_wready;
                    end
                end
                `SEL_MEM: begin
                    if (!aw_done_r) begin
                        m1_axi_awvalid = s_axi_awvalid;
                        s_axi_awready  = m1_axi_awready;
                    end
                    if (!w_done_r) begin
                        m1_axi_wvalid = s_axi_wvalid;
                        s_axi_wready  = m1_axi_wready;
                    end
                end
                `SEL_GPIO: begin
                    if (!aw_done_r) begin
                        m2_axi_awvalid = s_axi_awvalid;
                        s_axi_awready  = m2_axi_awready;
                    end
                    if (!w_done_r) begin
                        m2_axi_wvalid = s_axi_wvalid;
                        s_axi_wready  = m2_axi_wready;
                    end
                end
                default: begin // SEL_NONE -> internal DECERR, accept immediately
                    if (!aw_done_r) s_axi_awready = s_axi_awvalid;
                    if (!w_done_r)  s_axi_wready  = s_axi_wvalid;
                end
            endcase
        end else begin // W_RESP: drive BVALID/BRESP from the selected slave (or DECERR)
            case (aw_sel)
                `SEL_REGFILE: begin
                    s_axi_bvalid  = m0_axi_bvalid;
                    s_axi_bresp   = m0_axi_bresp;
                    m0_axi_bready = s_axi_bready;
                end
                `SEL_MEM: begin
                    s_axi_bvalid  = m1_axi_bvalid;
                    s_axi_bresp   = m1_axi_bresp;
                    m1_axi_bready = s_axi_bready;
                end
                `SEL_GPIO: begin
                    s_axi_bvalid  = m2_axi_bvalid;
                    s_axi_bresp   = m2_axi_bresp;
                    m2_axi_bready = s_axi_bready;
                end
                default: begin // DECERR: fabricate the B response ourselves
                    s_axi_bvalid = 1'b1;
                    s_axi_bresp  = `AXI_RESP_DECERR;
                end
            endcase
        end
    end

    // ==================================================================
    // READ PATH
    // ==================================================================
    localparam R_IDLE = 2'd0, R_DATA = 2'd1;

    reg [1:0] rstate;
    reg [1:0] ar_sel;

    wire [1:0] ar_sel_live = decode_addr(s_axi_araddr);
    wire       ar_hs = s_axi_arvalid && s_axi_arready;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rstate <= R_IDLE;
            ar_sel <= `SEL_NONE;
        end else begin
            case (rstate)
                R_IDLE: begin
                    if (ar_hs) begin
                        ar_sel <= ar_sel_live;
                        rstate <= R_DATA;
                    end
                end
                R_DATA: begin
                    if (s_axi_rvalid && s_axi_rready) begin
                        rstate <= R_IDLE;
                        ar_sel <= `SEL_NONE;
                    end
                end
                default: rstate <= R_IDLE;
            endcase
        end
    end

    always @* begin
        m0_axi_araddr = s_axi_araddr; m0_axi_arvalid = 1'b0; m0_axi_rready = 1'b0;
        m1_axi_araddr = s_axi_araddr; m1_axi_arvalid = 1'b0; m1_axi_rready = 1'b0;
        m2_axi_araddr = s_axi_araddr; m2_axi_arvalid = 1'b0; m2_axi_rready = 1'b0;

        s_axi_arready = 1'b0;
        s_axi_rvalid  = 1'b0;
        s_axi_rdata   = 32'h0;
        s_axi_rresp   = `AXI_RESP_OKAY;

        if (rstate == R_IDLE) begin
            case (ar_sel_live)
                `SEL_REGFILE: begin
                    m0_axi_arvalid = s_axi_arvalid;
                    s_axi_arready  = m0_axi_arready;
                end
                `SEL_MEM: begin
                    m1_axi_arvalid = s_axi_arvalid;
                    s_axi_arready  = m1_axi_arready;
                end
                `SEL_GPIO: begin
                    m2_axi_arvalid = s_axi_arvalid;
                    s_axi_arready  = m2_axi_arready;
                end
                default: begin // SEL_NONE -> internal DECERR
                    s_axi_arready = s_axi_arvalid;
                end
            endcase
        end else begin // R_DATA
            case (ar_sel)
                `SEL_REGFILE: begin
                    s_axi_rvalid  = m0_axi_rvalid;
                    s_axi_rdata   = m0_axi_rdata;
                    s_axi_rresp   = m0_axi_rresp;
                    m0_axi_rready = s_axi_rready;
                end
                `SEL_MEM: begin
                    s_axi_rvalid  = m1_axi_rvalid;
                    s_axi_rdata   = m1_axi_rdata;
                    s_axi_rresp   = m1_axi_rresp;
                    m1_axi_rready = s_axi_rready;
                end
                `SEL_GPIO: begin
                    s_axi_rvalid  = m2_axi_rvalid;
                    s_axi_rdata   = m2_axi_rdata;
                    s_axi_rresp   = m2_axi_rresp;
                    m2_axi_rready = s_axi_rready;
                end
                default: begin // DECERR: fabricate the R response ourselves
                    s_axi_rvalid = 1'b1;
                    s_axi_rdata  = 32'h0;
                    s_axi_rresp  = `AXI_RESP_DECERR;
                end
            endcase
        end
    end

endmodule
