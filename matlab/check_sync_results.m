function pass = check_sync_results()
%CHECK_SYNC_RESULTS Report + plot the fieldbus sync-unit system run.
%   PASS = CHECK_SYNC_RESULTS() reads sim/results/sync_summary.txt and
%   sim/results/sync_trace.txt (written by tb/tb_sync_unit.v, one trace line
%   per SYNC0 edge:  cycle t_us pwm_phase_ns locked phase_err_clk sp0 vout_V
%   late_cnt fault), prints the check summary and saves
%   sim/results/sync_check.png. Run with the repo root as current folder.

    code_per_v = 0.25 / 3.3 * 4096;

    lines  = splitlines(strtrim(fileread(fullfile('sim', 'results', 'sync_summary.txt'))));
    n_pass = sum(startsWith(lines, 'PASS '));
    n_fail = sum(startsWith(lines, 'FAIL '));
    failed = lines(startsWith(lines, 'FAIL '));
    for k = 1:numel(failed), fprintf(2, '  %s\n', failed{k}); end
    pass = (n_fail == 0) && (n_pass > 0);
    if pass
        fprintf('PASS: all %d sync-unit checks passed\n', n_pass);
    else
        fprintf(2, 'FAIL: %d of %d sync-unit checks failed\n', n_fail, n_pass + n_fail);
    end

    fid = fopen(fullfile('sim', 'results', 'sync_trace.txt'), 'r');
    c = textscan(fid, '%f %f %f %f %f %f %f %f %f', 'CommentStyle', '#');
    fclose(fid);
    t_ms   = c{2} / 1000;
    phase  = c{3};
    locked = c{4} ~= 0;
    sp0_v  = c{6} / code_per_v;
    vout   = c{7};
    fault  = c{9} ~= 0;

    fig = figure('Name', 'Fieldbus sync unit', 'Position', [100 100 1100 700]);

    subplot(2, 1, 1);
    plot(t_ms, phase, '.-'); hold on;
    plot(t_ms(locked), phase(locked), 'o', 'MarkerSize', 4);
    hold off; grid on;
    ylim([-500 100]);
    ylabel('PWM phase at SYNC0 [ns]');
    legend({'carrier phase vs. SYNC0 edge', 'PLL locked'}, 'Location', 'southeast');
    title('PWM carrier phase: drifting while free-running, locked once the PLL is enabled');

    subplot(2, 1, 2);
    stairs(t_ms, sp0_v, 'LineWidth', 1.2); hold on;
    plot(t_ms, vout, 'LineWidth', 1);
    yl = ylim;
    if any(fault)
        plot(t_ms(fault), yl(1) * ones(nnz(fault), 1) + 0.1, 'rv', 'MarkerFaceColor', 'r');
    end
    hold off; grid on;
    xlabel('time [ms]'); ylabel('voltage [V]');
    legend({'setpoint SP0 (applied at SYNC0)', 'converter output (at SYNC0)', 'sync fault latched'}, ...
           'Location', 'southeast');
    title('RTOS setpoints applied at SYNC0; faults stop the converter in hardware');

    saveas(fig, fullfile('sim', 'results', 'sync_check.png'));
end
