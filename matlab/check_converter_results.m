function pass = check_converter_results()
%CHECK_CONVERTER_RESULTS Report + plot the converter-control closed-loop run.
%   PASS = CHECK_CONVERTER_RESULTS() reads the files written by
%   tb/tb_converter_ctrl.v:
%     sim/results/conv_summary.txt  one "PASS <name>" / "FAIL <name>" per check
%     sim/results/conv_trace.txt    one line per ADC sample:
%                                   t_us vout_V iL_A duty vref_active vmeas_code status
%   prints the check summary, plots output voltage / inductor current / duty
%   against the (ramped) reference, and saves sim/results/conv_check.png.
%   Must be called with the repo root as the current folder (run_converter_flow
%   does this for you).

    code_per_v = 0.25 / 3.3 * 4096;   % sense divider + ADC scaling (matches TB)

    sum_file   = fullfile('sim', 'results', 'conv_summary.txt');
    trace_file = fullfile('sim', 'results', 'conv_trace.txt');
    if ~exist(sum_file, 'file') || ~exist(trace_file, 'file')
        error('check_converter_results:missing', ...
              'Run the converter simulation first (sim/run_converter_sim.*).');
    end

    % ---------------- check summary ----------------------------------------
    lines = splitlines(strtrim(fileread(sum_file)));
    n_pass = sum(startsWith(lines, 'PASS '));
    n_fail = sum(startsWith(lines, 'FAIL '));
    failed = lines(startsWith(lines, 'FAIL '));
    for k = 1:numel(failed)
        fprintf(2, '  %s\n', failed{k});
    end
    pass = (n_fail == 0) && (n_pass > 0);
    if pass
        fprintf('PASS: all %d converter-control checks passed\n', n_pass);
    else
        fprintf(2, 'FAIL: %d of %d converter-control checks failed\n', n_fail, n_pass + n_fail);
    end

    % ---------------- trace plot -------------------------------------------
    fid = fopen(trace_file, 'r');
    c = textscan(fid, '%f %f %f %f %f %f %f', 'CommentStyle', '#');
    fclose(fid);
    t_ms  = c{1} / 1000;
    vout  = c{2};
    il    = c{3};
    duty  = c{4};
    vref  = c{5} / code_per_v;

    % No ADC samples are taken while the converter is stopped (disabled or
    % faulted): break the lines across those gaps instead of interpolating.
    gap = [false; diff(c{1}) > 50];
    t_ms(gap) = NaN;

    fig = figure('Name', 'Converter control: closed-loop run', 'Position', [100 100 1100 750]);

    ax1 = subplot(3, 1, 1);
    plot(t_ms, vout, 'LineWidth', 1); hold on;
    plot(t_ms, vref, '--', 'LineWidth', 1.2);
    hold off; grid on;
    ylabel('V_{out} [V]');
    legend({'V_{out} (plant)', 'V_{ref} (soft-start ramp)'}, 'Location', 'best');
    title('Output voltage vs. reference (gaps = converter stopped / faulted)');

    ax2 = subplot(3, 1, 2);
    plot(t_ms, il, 'LineWidth', 1); grid on;
    ylabel('i_L [A]');
    title('Inductor current (sampled mid on-time)');

    ax3 = subplot(3, 1, 3);
    plot(t_ms, duty, 'LineWidth', 1); grid on;
    ylabel('duty [clk cycles / 1000]');
    xlabel('time [ms]');
    title('Applied PWM duty');

    linkaxes([ax1 ax2 ax3], 'x');
    saveas(fig, fullfile('sim', 'results', 'conv_check.png'));
end
