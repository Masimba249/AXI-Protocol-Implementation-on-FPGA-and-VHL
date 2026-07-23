// ---------------------------------------------------------------------------
// axi_lite_master_bfm.v
//
// Command-driven AXI4-Lite master. It is NOT a testbench in itself: it owns
// no file I/O and no stimulus. A driver (a testbench, or fpga_top's
// demo_master_seq) pulses `start` with `rw`/`addr`/`wdata`/`wstrb` set, and
// the BFM runs one full AXI4-Lite write or read transaction to completion,
// then pulses `done` for one cycle with `rdata`/`resp` valid.
//
// Only one transaction may be outstanding at a time (start is ignored while
// busy) -- this matches how the AXI4-Lite interconnect in this project
// tracks a single write-select / read-select register.
// ---------------------------------------------------------------------------
`include "axi_lite_defines.vh"

module axi_lite_master_bfm (
    input  wire        clk,
    input  wire        rst_n,

    // Simple command interface
    input  wire        start,
    input  wire        rw,          // 1 = write, 0 = read
    input  wire [31:0] addr,
    input  wire [31:0] wdata,
    input  wire [3:0]  wstrb,
    output reg         busy,
    output reg         done,        // pulses for 1 cycle when transaction completes
    output reg  [31:0] rdata,
    output reg  [1:0]  resp,

    // AXI4-Lite master port
    output reg  [31:0] m_axi_awaddr,
    output reg          m_axi_awvalid,
    input  wire         m_axi_awready,

    output reg  [31:0] m_axi_wdata,
    output reg  [3:0]  m_axi_wstrb,
    output reg          m_axi_wvalid,
    input  wire         m_axi_wready,

    input  wire [1:0]  m_axi_bresp,
    input  wire         m_axi_bvalid,
    output reg          m_axi_bready,

    output reg  [31:0] m_axi_araddr,
    output reg          m_axi_arvalid,
    input  wire         m_axi_arready,

    input  wire [31:0] m_axi_rdata,
    input  wire [1:0]  m_axi_rresp,
    input  wire         m_axi_rvalid,
    output reg          m_axi_rready
);

    localparam S_IDLE       = 4'd0,
               S_WRITE_ADDR = 4'd1, // AWVALID/WVALID asserted, waiting for both readys
               S_WRITE_RESP = 4'd2, // waiting for BVALID
               S_READ_ADDR  = 4'd3, // ARVALID asserted, waiting for ARREADY
               S_READ_DATA  = 4'd4, // waiting for RVALID
               S_DONE       = 4'd5;

    reg [3:0] state;
    reg       aw_done, w_done;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            busy          <= 1'b0;
            done          <= 1'b0;
            rdata         <= 32'h0;
            resp          <= 2'b00;
            aw_done       <= 1'b0;
            w_done        <= 1'b0;
            m_axi_awaddr  <= 32'h0;
            m_axi_awvalid <= 1'b0;
            m_axi_wdata   <= 32'h0;
            m_axi_wstrb   <= 4'h0;
            m_axi_wvalid  <= 1'b0;
            m_axi_bready  <= 1'b0;
            m_axi_araddr  <= 32'h0;
            m_axi_arvalid <= 1'b0;
            m_axi_rready  <= 1'b0;
        end else begin
            done <= 1'b0;

            case (state)
                S_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        busy <= 1'b1;
                        if (rw) begin
                            // Launch write: AW and W together
                            m_axi_awaddr  <= addr;
                            m_axi_awvalid <= 1'b1;
                            m_axi_wdata   <= wdata;
                            m_axi_wstrb   <= wstrb;
                            m_axi_wvalid  <= 1'b1;
                            aw_done       <= 1'b0;
                            w_done        <= 1'b0;
                            state         <= S_WRITE_ADDR;
                        end else begin
                            m_axi_araddr  <= addr;
                            m_axi_arvalid <= 1'b1;
                            state         <= S_READ_ADDR;
                        end
                    end
                end

                S_WRITE_ADDR: begin
                    if (m_axi_awvalid && m_axi_awready) begin
                        m_axi_awvalid <= 1'b0;
                        aw_done       <= 1'b1;
                    end
                    if (m_axi_wvalid && m_axi_wready) begin
                        m_axi_wvalid <= 1'b0;
                        w_done       <= 1'b1;
                    end
                    if ((aw_done || (m_axi_awvalid && m_axi_awready)) &&
                        (w_done  || (m_axi_wvalid  && m_axi_wready))) begin
                        m_axi_bready <= 1'b1;
                        state        <= S_WRITE_RESP;
                    end
                end

                S_WRITE_RESP: begin
                    if (m_axi_bvalid && m_axi_bready) begin
                        m_axi_bready <= 1'b0;
                        resp         <= m_axi_bresp;
                        rdata        <= 32'h0;
                        state        <= S_DONE;
                    end
                end

                S_READ_ADDR: begin
                    if (m_axi_arvalid && m_axi_arready) begin
                        m_axi_arvalid <= 1'b0;
                        m_axi_rready  <= 1'b1;
                        state         <= S_READ_DATA;
                    end
                end

                S_READ_DATA: begin
                    if (m_axi_rvalid && m_axi_rready) begin
                        m_axi_rready <= 1'b0;
                        rdata        <= m_axi_rdata;
                        resp         <= m_axi_rresp;
                        state        <= S_DONE;
                    end
                end

                S_DONE: begin
                    done  <= 1'b1;
                    busy  <= 1'b0;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
