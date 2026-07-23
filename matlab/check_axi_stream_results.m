function pass = check_axi_stream_results(expected_path, results_path)
%CHECK_AXI_STREAM_RESULTS Compare AXI4-Stream FIFO sim output vs. expected.
%   PASS = CHECK_AXI_STREAM_RESULTS(EXPECTED_PATH, RESULTS_PATH) checks that
%   every beat produced by tb/tb_axi_stream_fifo.v on M_AXIS matches, in
%   order, the beat that was pushed in on S_AXIS (axi_stream_fifo.v is a
%   strict pass-through FIFO, so TDATA/TLAST must come out unchanged and in
%   the same order despite randomized back-pressure in the testbench).

    if nargin < 1, expected_path = fullfile('sim', 'stimulus', 'axis_expected.txt'); end
    if nargin < 2, results_path  = fullfile('sim', 'results', 'axis_results.txt'); end

    exp = read_beats(expected_path);
    act = read_beats(results_path);

    pass = true;
    n_exp = size(exp, 1);
    n_act = size(act, 1);

    if n_exp ~= n_act
        fprintf(2, 'FAIL: expected %d beats but DUT produced %d (dropped/duplicated data)\n', n_exp, n_act);
        pass = false;
    end

    n = min(n_exp, n_act);
    n_fail = 0;
    for i = 1:n
        if exp(i,1) ~= act(i,1) || exp(i,2) ~= act(i,2)
            n_fail = n_fail + 1;
            pass = false;
            fprintf(2, 'FAIL beat %4d: expected (tdata=0x%02X,tlast=%d) got (tdata=0x%02X,tlast=%d)\n', ...
                i, exp(i,1), exp(i,2), act(i,1), act(i,2));
        end
    end

    if pass
        fprintf('PASS: all %d AXI4-Stream beats matched (order + TDATA + TLAST preserved)\n', n);
    else
        fprintf(2, 'RESULT: %d/%d beats mismatched\n', n_fail, n);
    end

    plot_axi_stream(exp, act);
end

function data = read_beats(path)
    fid = fopen(path, 'r');
    if fid < 0
        error('check_axi_stream_results:io', 'Could not open %s', path);
    end
    % Both fields parsed as hex (tlast is a hex-safe single digit 0/1) so
    % textscan's CollectOutput merges them into one matrix, not one per type.
    c = textscan(fid, '%x %x', 'CollectOutput', true);
    fclose(fid);
    data = double(c{1});
end

function plot_axi_stream(exp, act)
    n = size(exp, 1);
    if n == 0, return; end

    fig = figure('Name', 'AXI4-Stream FIFO golden vs. DUT', 'Color', 'w');

    subplot(2,1,1);
    plot(1:n, exp(:,1), '-o', 'DisplayName', 'expected TDATA'); hold on;
    m = min(n, size(act,1));
    plot(1:m, act(1:m,1), '--x', 'DisplayName', 'DUT TDATA');
    xlabel('Beat #'); ylabel('TDATA');
    title('AXI4-Stream FIFO data ordering');
    legend('Location', 'best'); grid on;

    subplot(2,1,2);
    last_idx = find(exp(:,2) == 1);
    stem(last_idx, ones(size(last_idx)), 'filled');
    xlabel('Beat #'); ylabel('TLAST');
    title('Packet boundaries (expected TLAST beats)');
    xlim([1 n]); ylim([0 1.2]); grid on;

    try
        saveas(fig, fullfile('sim', 'results', 'axis_check.png'));
    catch
        % non-fatal if the results dir is not writable in this context
    end
end
