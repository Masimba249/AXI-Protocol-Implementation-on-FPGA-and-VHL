// ---------------------------------------------------------------------------
// axi_stream_fifo.v
//
// Synchronous FIFO with an AXI4-Stream slave (input) port and an AXI4-Stream
// master (output) port. TDATA + TLAST are stored together so packet
// boundaries survive the FIFO. Standard AXI4-Stream handshake rules are
// honoured: TVALID is never withdrawn before the beat is accepted (no
// data-drop), and TREADY is free to fall/rise from the downstream side at
// any time (backpressure).
// ---------------------------------------------------------------------------

module axi_stream_fifo #(
    parameter DATA_WIDTH = 8,
    parameter DEPTH      = 16                      // must be a power of 2
) (
    input  wire                    clk,
    input  wire                    rst_n,

    // Slave (input) side
    input  wire [DATA_WIDTH-1:0]   s_axis_tdata,
    input  wire                    s_axis_tlast,
    input  wire                    s_axis_tvalid,
    output wire                    s_axis_tready,

    // Master (output) side
    output wire [DATA_WIDTH-1:0]   m_axis_tdata,
    output wire                    m_axis_tlast,
    output wire                    m_axis_tvalid,
    input  wire                    m_axis_tready,

    // Status (not part of AXI4-Stream, useful for debug/board demo)
    output wire                    full,
    output wire                    empty,
    output wire [$clog2(DEPTH):0]  count
);

    localparam PTR_W = $clog2(DEPTH);

    reg [DATA_WIDTH:0] mem [0:DEPTH-1]; // {tlast, tdata}
    reg [PTR_W-1:0] wr_ptr, rd_ptr;
    reg [PTR_W:0]   fifo_count;

    wire push = s_axis_tvalid && s_axis_tready;
    wire pop  = m_axis_tvalid && m_axis_tready;

    assign full  = (fifo_count == DEPTH);
    assign empty = (fifo_count == 0);
    assign count = fifo_count;

    assign s_axis_tready = !full;
    assign m_axis_tvalid = !empty;
    assign {m_axis_tlast, m_axis_tdata} = mem[rd_ptr];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr <= {PTR_W{1'b0}};
        end else if (push) begin
            mem[wr_ptr] <= {s_axis_tlast, s_axis_tdata};
            wr_ptr      <= wr_ptr + 1'b1;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_ptr <= {PTR_W{1'b0}};
        end else if (pop) begin
            rd_ptr <= rd_ptr + 1'b1;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fifo_count <= {(PTR_W+1){1'b0}};
        end else begin
            case ({push, pop})
                2'b10:   fifo_count <= fifo_count + 1'b1;
                2'b01:   fifo_count <= fifo_count - 1'b1;
                default: fifo_count <= fifo_count; // 00: hold, 11: simultaneous push+pop nets to 0
            endcase
        end
    end

endmodule
