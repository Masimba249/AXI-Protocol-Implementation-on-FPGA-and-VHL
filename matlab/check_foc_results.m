function pass = check_foc_results()
%CHECK_FOC_RESULTS Report + plot the FOC servo-drive closed-loop run.
%   PASS = CHECK_FOC_RESULTS() reads sim/results/foc_summary.txt and
%   sim/results/foc_trace.txt (written by tb/tb_foc_drive.v, one line per
%   50 us current-loop sample:
%     t_us iq_meas id_meas iq_true_codes vel_true torque_Nm pos target iq_ref status)
%   prints the check summary and saves sim/results/foc_check.png.
%   Run with the repository root as the current folder.

    lines  = splitlines(strtrim(fileread(fullfile('sim', 'results', 'foc_summary.txt'))));
    n_pass = sum(startsWith(lines, 'PASS '));
    n_fail = sum(startsWith(lines, 'FAIL '));
    failed = lines(startsWith(lines, 'FAIL '));
    for k = 1:numel(failed), fprintf(2, '  %s\n', failed{k}); end
    pass = (n_fail == 0) && (n_pass > 0);
    if pass
        fprintf('PASS: all %d FOC-drive checks passed\n', n_pass);
    else
        fprintf(2, 'FAIL: %d of %d FOC-drive checks failed\n', n_fail, n_pass + n_fail);
    end

    fid = fopen(fullfile('sim', 'results', 'foc_trace.txt'), 'r');
    c = textscan(fid, '%f %f %f %f %f %f %f %f %f %f', 'CommentStyle', '#');
    fclose(fid);
    t_ms   = c{1} / 1000;
    iq     = c{2};
    id     = c{3};
    vel    = c{5};
    pos    = c{7};
    target = c{8};
    iqref  = c{9};
    csp    = target ~= 0;                 % sync-unit target only set in the CSP phase

    fig = figure('Name', 'FOC drive', 'Position', [100 100 1100 800]);

    subplot(3, 1, 1);
    plot(t_ms, iqref, 'LineWidth', 1); hold on;
    plot(t_ms, iq, 'LineWidth', 1);
    plot(t_ms, id, 'LineWidth', 1); hold off; grid on;
    ylabel('current [ADC codes]');
    legend({'i_q reference', 'i_q measured', 'i_d measured'}, 'Location', 'best');
    title('Current loop: torque-producing i_q tracks its reference, i_d held at 0');

    subplot(3, 1, 2);
    plot(t_ms, vel, 'LineWidth', 1); grid on;
    ylabel('velocity [counts / 400 us]');
    title('Rotor speed (plant): CST acceleration, CSV step + load step, CSP move');

    subplot(3, 1, 3);
    t_csp = t_ms(csp);
    plot(t_csp, target(csp), 'LineWidth', 1.2); hold on;
    plot(t_csp, pos(csp), '--', 'LineWidth', 1); hold off; grid on;
    xlabel('time [ms]'); ylabel('position [counts]');
    legend({'target (sync unit SP0)', 'encoder position'}, 'Location', 'best');
    title('CSP: RTOS trajectory applied at SYNC0, followed by the drive');

    saveas(fig, fullfile('sim', 'results', 'foc_check.png'));
end
