function n_beats = generate_axi_stream_stimulus(stim_path, expected_path)
%GENERATE_AXI_STREAM_STIMULUS Build AXI4-Stream test vectors for the FIFO.
%   N = GENERATE_AXI_STREAM_STIMULUS(STIM_PATH, EXPECTED_PATH) generates a
%   sequence of packets (random length 1-16 bytes, TLAST on the final byte
%   of each packet) and writes them to STIM_PATH for tb/tb_axi_stream_fifo.v.
%
%   axi_stream_fifo.v is a strict in-order pass-through, so the golden
%   "expected" outcome is simply the same beat sequence -- EXPECTED_PATH is
%   written identically to STIM_PATH. check_axi_stream_results.m compares
%   this file against what the DUT actually produced on M_AXIS, which
%   verifies ordering, TDATA/TLAST integrity, and that no beats were
%   dropped or duplicated despite randomized back-pressure in the testbench.

    if nargin < 1, stim_path = fullfile('sim', 'stimulus', 'axis_stimulus.txt'); end
    if nargin < 2, expected_path = fullfile('sim', 'stimulus', 'axis_expected.txt'); end

    rng(7); % reproducible run, independent seed from the AXI-Lite generator

    N_PACKETS = 12;
    tdata = uint8([]);
    tlast = logical([]);

    for p = 1:N_PACKETS
        plen = randi([1, 16]);
        bytes = uint8(randi([0, 255], 1, plen));
        last  = false(1, plen);
        last(end) = true;
        tdata = [tdata, bytes]; %#ok<AGROW>
        tlast = [tlast, last];  %#ok<AGROW>
    end

    fid = fopen(stim_path, 'w');
    if fid < 0
        error('generate_axi_stream_stimulus:io', 'Could not open %s for writing.', stim_path);
    end
    for k = 1:numel(tdata)
        fprintf(fid, '%02X %d\n', tdata(k), tlast(k));
    end
    fclose(fid);

    % FIFO is order-preserving, so the expected file is a byte-identical copy
    copyfile(stim_path, expected_path);

    n_beats = numel(tdata);
    fprintf('generate_axi_stream_stimulus: wrote %d beats (%d packets) to %s\n', ...
        n_beats, N_PACKETS, stim_path);
end
