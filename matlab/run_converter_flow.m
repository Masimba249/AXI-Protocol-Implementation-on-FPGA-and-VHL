function pass = run_converter_flow()
%RUN_CONVERTER_FLOW Simulate + check the DC-DC converter controller.
%   PASS = RUN_CONVERTER_FLOW() compiles and runs both converter testbenches
%   with Icarus Verilog (iverilog + vvp must be on the system PATH):
%     tb/tb_converter_ctrl.v      closed-loop controller verification
%     tb/tb_fpga_converter_top.v  board-level smoke test
%   then summarizes the checks and plots the closed-loop trace
%   (sim/results/conv_check.png). Takes a few minutes: the power stage is
%   simulated cycle-by-cycle at 100 MHz for ~70 ms of simulated time.

    this_dir = fileparts(mfilename('fullpath'));
    root = fileparts(this_dir);
    old_dir = pwd;
    cleanupObj = onCleanup(@() cd(old_dir)); %#ok<NASGU>
    addpath(this_dir);
    cd(root);
    if ~exist(fullfile('sim', 'results'), 'dir')
        mkdir(fullfile('sim', 'results'));
    end

    core = {'rtl/axi_lite_master_bfm.v', 'rtl/conv_pwm.v', 'rtl/conv_pi_ctrl.v', ...
            'rtl/conv_adc_ad7476.v', 'rtl/axi_lite_conv_ctrl_slave.v', ...
            'tb/buck_plant_model.v', 'tb/ad7476_model.v'};

    fprintf('=== Step 1/3: Controller closed-loop testbench ===\n');
    out1 = run_sim([core, {'tb/tb_converter_ctrl.v'}], 'sim/results/converter_sim.out');

    fprintf('\n=== Step 2/3: Board-level testbench ===\n');
    out2 = run_sim([core, {'rtl/btn_debounce.v', 'rtl/conv_init_seq.v', ...
                   'rtl/fpga_converter_top.v', 'tb/tb_fpga_converter_top.v'}], ...
                   'sim/results/converter_top_sim.out');
    pass_top = contains(out2, 'PASS: all') && ~contains(out2, 'FAIL');

    fprintf('\n=== Step 3/3: Checking results ===\n');
    pass_ctrl = check_converter_results() && contains(out1, 'PASS: all');
    if pass_top
        fprintf('PASS: board-level smoke test\n');
    else
        fprintf(2, 'FAIL: board-level smoke test - see log above\n');
    end

    pass = pass_ctrl && pass_top;
    if pass
        fprintf('\n*** ALL CONVERTER CHECKS PASSED ***\n');
    else
        fprintf(2, '\n*** SOME CONVERTER CHECKS FAILED - see log above ***\n');
    end
end

function out = run_sim(src_files, out_path)
    [status, out] = system(sprintf('iverilog -g2005 -I rtl -o %s %s', out_path, strjoin(src_files, ' ')));
    disp(out);
    if status ~= 0
        error('run_converter_flow:compile', 'compilation failed (iverilog exit %d)', status);
    end
    fprintf('  running %s (this takes a while)...\n', out_path);
    [status, out] = system(sprintf('vvp %s', out_path));
    disp(out);
    if status ~= 0
        error('run_converter_flow:sim', 'simulation failed (vvp exit %d)', status);
    end
end
