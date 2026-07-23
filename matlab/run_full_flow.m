function run_full_flow()
%RUN_FULL_FLOW End-to-end AXI4-Lite + AXI4-Stream simulation & verification.
%   RUN_FULL_FLOW() runs the entire flow from plain MATLAB:
%     1. Generate AXI4-Lite and AXI4-Stream stimulus + golden expectations
%     2. Compile and run both Icarus Verilog testbenches (iverilog + vvp
%        must be on the system PATH)
%     3. Compare the DUT's logged output against the golden model and plot
%        the results
%
%   Just run:  >> run_full_flow
%   from MATLAB with the current folder anywhere inside the repo (this
%   function locates the repo root itself from its own file location).

    this_dir = fileparts(mfilename('fullpath'));
    root = fileparts(this_dir);
    old_dir = pwd;
    cleanupObj = onCleanup(@() cd(old_dir)); %#ok<NASGU>
    addpath(this_dir); % so sibling functions in matlab/ resolve after cd(root)
    cd(root);

    mkdir_if_needed(fullfile('sim', 'stimulus'));
    mkdir_if_needed(fullfile('sim', 'results'));

    fprintf('=== Step 1/4: Generating AXI4-Lite stimulus ===\n');
    generate_axi_lite_stimulus();

    fprintf('\n=== Step 2/4: Generating AXI4-Stream stimulus ===\n');
    generate_axi_stream_stimulus();

    fprintf('\n=== Step 3/4: Compiling + running Icarus Verilog simulations ===\n');
    run_sim('AXI4-Lite', { ...
        fullfile('rtl','axi_lite_master_bfm.v'), ...
        fullfile('rtl','axi_lite_interconnect.v'), ...
        fullfile('rtl','axi_lite_regfile_slave.v'), ...
        fullfile('rtl','axi_lite_mem_slave.v'), ...
        fullfile('rtl','axi_lite_gpio_slave.v'), ...
        fullfile('tb','tb_axi_lite_top.v') }, ...
        fullfile('sim','results','axi_lite_sim.out'));

    run_sim('AXI4-Stream', { ...
        fullfile('rtl','axi_stream_fifo.v'), ...
        fullfile('tb','tb_axi_stream_fifo.v') }, ...
        fullfile('sim','results','axi_stream_sim.out'));

    fprintf('\n=== Step 4/4: Checking results against the golden model ===\n');
    pass1 = check_axi_lite_results();
    pass2 = check_axi_stream_results();

    if pass1 && pass2
        fprintf('\n*** ALL CHECKS PASSED ***\n');
    else
        fprintf(2, '\n*** SOME CHECKS FAILED - see log above ***\n');
    end
end

function run_sim(label, src_files, out_path)
    fprintf('  Compiling %s testbench...\n', label);
    file_list = strjoin(src_files, ' ');
    [status, out] = system(sprintf('iverilog -g2005 -I rtl -o %s %s', out_path, file_list));
    disp(out);
    if status ~= 0
        error('run_full_flow:compile', '%s compilation failed (iverilog exit %d). Is Icarus Verilog installed and on PATH?', label, status);
    end

    fprintf('  Running %s simulation...\n', label);
    [status, out] = system(sprintf('vvp %s', out_path));
    disp(out);
    if status ~= 0
        error('run_full_flow:sim', '%s simulation failed (vvp exit %d)', label, status);
    end
end

function mkdir_if_needed(p)
    if ~exist(p, 'dir')
        mkdir(p);
    end
end
