// ---------------------------------------------------------------------------
// tb_axi_stream_fifo.v
//
// Self-contained testbench for axi_stream_fifo.v.
//
// Stimulus is read from sim/stimulus/axis_stimulus.txt, one beat per line:
//     <tdata_hex> <tlast>
//   tdata : 8-bit data byte (2 hex digits)
//   tlast : 0 or 1          (decimal)
//
// The driver injects the beats on S_AXIS with randomized idle gaps between
// beats (to exercise TVALID deassertion / re-assertion), and the monitor
// applies randomized backpressure on M_AXIS_TREADY while logging every
// accepted output beat, in the same "<tdata_hex> <tlast>" format, to
// sim/results/axis_results.txt.
//
// Because the FIFO is a strict in-order pass-through, the golden model in
// matlab/generate_axi_stream_stimulus.m simply expects the results file to
// equal the stimulus file, beat for beat -- matlab/check_axi_stream_results.m
// verifies that (and that no beats were dropped or duplicated).
// ---------------------------------------------------------------------------
`timescale 1ns/1ps

module tb_axi_stream_fifo;

    localparam DATA_WIDTH = 8;
    localparam DEPTH      = 16;
    localparam MAX_ITEMS  = 4096;

    reg clk;
    reg rst_n;

    reg  [DATA_WIDTH-1:0] s_axis_tdata;
    reg                    s_axis_tlast;
    reg                    s_axis_tvalid;
    wire                   s_axis_tready;

    wire [DATA_WIDTH-1:0] m_axis_tdata;
    wire                    m_axis_tlast;
    wire                    m_axis_tvalid;
    reg                     m_axis_tready;

    wire full, empty;
    wire [$clog2(DEPTH):0] count;

    initial clk = 1'b0;
    always #5 clk = ~clk; // 100 MHz

    initial begin
        rst_n = 1'b0;
        repeat (5) @(posedge clk);
        rst_n = 1'b1;
    end

    axi_stream_fifo #(
        .DATA_WIDTH (DATA_WIDTH),
        .DEPTH      (DEPTH)
    ) u_dut (
        .clk (clk), .rst_n (rst_n),
        .s_axis_tdata (s_axis_tdata), .s_axis_tlast (s_axis_tlast),
        .s_axis_tvalid (s_axis_tvalid), .s_axis_tready (s_axis_tready),
        .m_axis_tdata (m_axis_tdata), .m_axis_tlast (m_axis_tlast),
        .m_axis_tvalid (m_axis_tvalid), .m_axis_tready (m_axis_tready),
        .full (full), .empty (empty), .count (count)
    );

    // ---------------- load stimulus into arrays -----------------------------
    reg [DATA_WIDTH-1:0] stim_tdata [0:MAX_ITEMS-1];
    reg                    stim_tlast [0:MAX_ITEMS-1];
    integer total_items;
    integer stim_fd, code, td_i, tl_i;

    initial begin
        total_items = 0;
        stim_fd = $fopen("sim/stimulus/axis_stimulus.txt", "r");
        if (stim_fd == 0) begin
            $display("ERROR: could not open sim/stimulus/axis_stimulus.txt");
            $finish;
        end
        while (!$feof(stim_fd)) begin
            code = $fscanf(stim_fd, "%h %d\n", td_i, tl_i);
            if (code == 2) begin
                stim_tdata[total_items] = td_i[DATA_WIDTH-1:0];
                stim_tlast[total_items] = tl_i[0];
                total_items = total_items + 1;
            end
        end
        $fclose(stim_fd);
        $display("tb_axi_stream_fifo: loaded %0d stimulus beats", total_items);
    end

    // ---------------- driver: push beats onto S_AXIS with random gaps -------
    integer push_idx;
    integer gap, g;

    task automatic seed_wait_reset;
        begin
            @(posedge rst_n);
            repeat (3) @(posedge clk);
        end
    endtask

    initial begin
        s_axis_tvalid = 1'b0;
        s_axis_tdata  = {DATA_WIDTH{1'b0}};
        s_axis_tlast  = 1'b0;
        push_idx      = 0;

        wait (total_items >= 0); // arrays populated in the block above (same time step)
        seed_wait_reset;

        while (push_idx < total_items) begin
            // Randomized idle gap before asserting TVALID (0-2 cycles)
            gap = ($random % 3 + 3) % 3;
            for (g = 0; g < gap; g = g + 1) @(posedge clk);

            s_axis_tdata  = stim_tdata[push_idx];
            s_axis_tlast  = stim_tlast[push_idx];
            s_axis_tvalid = 1'b1;

            @(posedge clk);
            while (!s_axis_tready) @(posedge clk);
            // Handshake happened on this edge (checked with no delay, so we
            // see exactly the value the DUT itself used for its decision).
            // Only now delay, before mutating our own driven signals, so we
            // don't race the DUT's NBA that just captured s_axis_tdata for
            // this transaction.
            #1;
            push_idx = push_idx + 1;
            s_axis_tvalid = 1'b0;
        end
    end

    // ---------------- monitor: randomized backpressure + result logging -----
    integer res_fd;
    integer pop_count;

    initial begin
        m_axis_tready = 1'b0;
        pop_count     = 0;
        res_fd = $fopen("sim/results/axis_results.txt", "w");

        seed_wait_reset;

        while (pop_count < total_items) begin
            m_axis_tready = (($random % 4 + 4) % 4 != 0); // ~75% ready
            @(posedge clk);
            // Read tvalid/tdata with no delay, so we see exactly the value
            // the DUT itself used for its pop decision on this edge.
            if (m_axis_tvalid && m_axis_tready) begin
                $fdisplay(res_fd, "%02h %0d", m_axis_tdata, m_axis_tlast);
                pop_count = pop_count + 1;
            end
            // Delay before re-rolling m_axis_tready (next iteration) so we
            // don't race the DUT's NBA that just captured it this edge.
            #1;
        end

        m_axis_tready = 1'b0;
        $fclose(res_fd);
        $display("tb_axi_stream_fifo: %0d beats popped, results in sim/results/axis_results.txt", pop_count);
        repeat (5) @(posedge clk);
        $finish;
    end

    initial begin
        $dumpfile("sim/results/axis_wave.vcd");
        $dumpvars(0, tb_axi_stream_fifo);
    end

endmodule
