function pass = check_axi_lite_results(expected_path, results_path)
%CHECK_AXI_LITE_RESULTS Compare Icarus Verilog sim output vs. the golden model.
%   PASS = CHECK_AXI_LITE_RESULTS(EXPECTED_PATH, RESULTS_PATH) reads the
%   golden-model expectations (from generate_axi_lite_stimulus.m) and the
%   actual DUT output (from tb/tb_axi_lite_top.v, sim/results/axi_lite_results.txt),
%   compares them transaction-by-transaction, prints a PASS/FAIL summary,
%   and plots per-transaction address/data/response for a visual check.

    if nargin < 1, expected_path = fullfile('sim', 'stimulus', 'axi_lite_expected.txt'); end
    if nargin < 2, results_path  = fullfile('sim', 'results', 'axi_lite_results.txt'); end

    exp = read_txns(expected_path);
    act = read_txns(results_path);

    pass = true;
    n_exp = size(exp, 1);
    n_act = size(act, 1);

    if n_exp ~= n_act
        fprintf(2, 'FAIL: expected %d transactions but DUT log has %d\n', n_exp, n_act);
        pass = false;
    end

    n = min(n_exp, n_act);
    n_fail = 0;
    resp_names = containers.Map({0, 1, 2, 3}, {'OKAY', 'EXOKAY', 'SLVERR', 'DECERR'});

    for i = 1:n
        rw_e = exp(i,1); addr_e = exp(i,2); data_e = exp(i,3); resp_e = exp(i,4);
        rw_a = act(i,1); addr_a = act(i,2); data_a = act(i,3); resp_a = act(i,4);

        ok = (rw_e == rw_a) && (addr_e == addr_a) && (resp_e == resp_a) && ...
             (rw_e == 1 || data_e == data_a); % data only meaningful on reads

        if ~ok
            n_fail = n_fail + 1;
            pass = false;
            kind = 'READ'; if rw_e, kind = 'WRITE'; end
            fprintf(2, ['FAIL txn %3d [%s] addr=0x%08X  ' ...
                'expected(data=0x%08X,resp=%s)  got(data=0x%08X,resp=%s)\n'], ...
                i, kind, addr_e, data_e, resp_lookup(resp_names, resp_e), ...
                data_a, resp_lookup(resp_names, resp_a));
        end
    end

    if pass
        fprintf('PASS: all %d AXI4-Lite transactions matched the golden model\n', n);
    else
        fprintf(2, 'RESULT: %d/%d transactions mismatched\n', n_fail, n);
    end

    plot_axi_lite(exp, act);
end

function s = resp_lookup(m, code)
    if isKey(m, code)
        s = m(code);
    else
        s = sprintf('0x%X', code);
    end
end

function data = read_txns(path)
    fid = fopen(path, 'r');
    if fid < 0
        error('check_axi_lite_results:io', 'Could not open %s', path);
    end
    % All 4 fields parsed as hex (rw and resp are single hex-safe digits 0/1/2/3)
    % so textscan's CollectOutput merges them into one matrix, not one per type.
    c = textscan(fid, '%x %x %x %x', 'CollectOutput', true);
    fclose(fid);
    data = double(c{1});
end

function plot_axi_lite(exp, act)
    n = size(exp, 1);
    if n == 0, return; end

    fig = figure('Name', 'AXI4-Lite golden vs. DUT', 'Color', 'w');

    subplot(2,1,1);
    stem(1:n, exp(:,2), 'o', 'DisplayName', 'expected addr'); hold on;
    stem(1:min(n,size(act,1)), act(1:min(n,size(act,1)),2), 'x', 'DisplayName', 'DUT addr');
    xlabel('Transaction #'); ylabel('Address');
    title('AXI4-Lite transaction addresses');
    legend('Location', 'best'); grid on;

    subplot(2,1,2);
    m = min(n, size(act,1));
    resp_match = double(exp(1:m,4) == act(1:m,4));
    stairs(1:m, resp_match, 'LineWidth', 1.5);
    ylim([-0.2 1.2]); yticks([0 1]); yticklabels({'MISMATCH','MATCH'});
    xlabel('Transaction #'); title('RESP match (expected vs. DUT)');
    grid on;

    try
        saveas(fig, fullfile('sim', 'results', 'axi_lite_check.png'));
    catch
        % non-fatal if the results dir is not writable in this context
    end
end
