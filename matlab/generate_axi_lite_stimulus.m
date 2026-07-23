function n_transactions = generate_axi_lite_stimulus(stim_path, expected_path)
%GENERATE_AXI_LITE_STIMULUS Build AXI4-Lite test vectors + golden expectations.
%   N = GENERATE_AXI_LITE_STIMULUS(STIM_PATH, EXPECTED_PATH) creates a
%   directed + randomized sequence of AXI4-Lite transactions, runs it
%   through the golden reference model (axi_lite_golden_step.m) to compute
%   the expected outcome of every transaction, and writes:
%     STIM_PATH     - stimulus for tb/tb_axi_lite_top.v
%     EXPECTED_PATH - expected results, same format, for check_axi_lite_results.m
%
%   Both files use one line per transaction:
%       <rw> <addr_hex8> <data_hex8> <resp_or_strb_hex1>
%   In the stimulus file the last field is WSTRB; in the expected file it
%   is the AXI response code (0=OKAY, 2=SLVERR, 3=DECERR).

    if nargin < 1, stim_path = fullfile('sim', 'stimulus', 'axi_lite_stimulus.txt'); end
    if nargin < 2, expected_path = fullfile('sim', 'stimulus', 'axi_lite_expected.txt'); end

    REGFILE_BASE = uint32(0);
    MEM_BASE     = uint32(hex2dec('1000'));
    GPIO_BASE    = uint32(hex2dec('2000'));

    txns = struct('rw', {}, 'addr', {}, 'wdata', {}, 'wstrb', {});

    % ---------------- directed: sweep every regfile register --------------
    rng(42); % reproducible run
    for i = 0:15
        addr = REGFILE_BASE + 4 * i;
        wval = uint32(randi([0, intmax('uint32')], 1, 1, 'uint32'));
        txns(end+1) = mktxn(1, addr, wval, hex2dec('F')); %#ok<AGROW>
        txns(end+1) = mktxn(0, addr, 0, 0);               %#ok<AGROW>
    end

    % Byte-strobe test: write only byte 0, then only byte 2, then read back
    addr = REGFILE_BASE + 4 * 3;
    txns(end+1) = mktxn(1, addr, uint32(hex2dec('11111111')), hex2dec('F'));
    txns(end+1) = mktxn(1, addr, uint32(hex2dec('AAAAAA22')), hex2dec('1')); % byte0 <- 0x22
    txns(end+1) = mktxn(1, addr, uint32(hex2dec('33BBBBBB')), hex2dec('4')); % byte2 <- 0x33
    txns(end+1) = mktxn(0, addr, 0, 0);

    % ---------------- directed: sweep several mem words ---------------------
    mem_offsets = [0, 4, 40, 100, 252, 508, 1020];
    for k = 1:numel(mem_offsets)
        addr = MEM_BASE + mem_offsets(k);
        wval = uint32(randi([0, intmax('uint32')], 1, 1, 'uint32'));
        txns(end+1) = mktxn(1, addr, wval, hex2dec('F')); %#ok<AGROW>
        txns(end+1) = mktxn(0, addr, 0, 0);               %#ok<AGROW>
    end

    % ---------------- directed: GPIO LED (r/w) + SWITCH (read-only) --------
    led_addr = GPIO_BASE + 0;
    sw_addr  = GPIO_BASE + 4;
    txns(end+1) = mktxn(1, led_addr, uint32(hex2dec('0000CAFE')), hex2dec('F'));
    txns(end+1) = mktxn(0, led_addr, 0, 0);
    txns(end+1) = mktxn(0, sw_addr, 0, 0);
    txns(end+1) = mktxn(1, sw_addr, uint32(hex2dec('FFFFFFFF')), hex2dec('F')); % ignored write
    txns(end+1) = mktxn(0, sw_addr, 0, 0); % must be unchanged

    % ---------------- directed: protocol error cases -----------------------
    txns(end+1) = mktxn(1, REGFILE_BASE + 1, uint32(hex2dec('DEADBEEF')), hex2dec('F')); % unaligned write -> SLVERR
    txns(end+1) = mktxn(0, MEM_BASE + 2, 0, 0);                                          % unaligned read  -> SLVERR
    txns(end+1) = mktxn(0, uint32(hex2dec('50000000')), 0, 0);                           % unmapped read  -> DECERR
    txns(end+1) = mktxn(1, uint32(hex2dec('99990000')), uint32(hex2dec('12345678')), hex2dec('F')); % unmapped write -> DECERR

    % ---------------- randomized transactions ------------------------------
    N_RAND = 30;
    for k = 1:N_RAND
        region = randi([0, 2]);
        switch region
            case 0
                addr = REGFILE_BASE + 4 * randi([0, 15]);
            case 1
                addr = MEM_BASE + 4 * randi([0, 255]);
            case 2
                addr = GPIO_BASE + 4 * randi([0, 1]);
        end
        rw = randi([0, 1]);
        wval = uint32(randi([0, intmax('uint32')], 1, 1, 'uint32'));
        txns(end+1) = mktxn(rw, addr, wval, hex2dec('F')); %#ok<AGROW>
    end

    % ---------------- run through the golden model, write both files -------
    state = axi_lite_golden_init();

    stim_fid = fopen(stim_path, 'w');
    exp_fid  = fopen(expected_path, 'w');
    if stim_fid < 0 || exp_fid < 0
        error('generate_axi_lite_stimulus:io', 'Could not open output files for writing.');
    end

    for k = 1:numel(txns)
        t = txns(k);
        fprintf(stim_fid, '%d %08X %08X %01X\n', t.rw, t.addr, t.wdata, t.wstrb);

        [state, rdata, resp] = axi_lite_golden_step(state, t.rw, t.addr, t.wdata, t.wstrb);
        if t.rw
            fprintf(exp_fid, '%d %08X %08X %01X\n', 1, t.addr, 0, resp);
        else
            fprintf(exp_fid, '%d %08X %08X %01X\n', 0, t.addr, rdata, resp);
        end
    end

    fclose(stim_fid);
    fclose(exp_fid);

    n_transactions = numel(txns);
    fprintf('generate_axi_lite_stimulus: wrote %d transactions to %s\n', n_transactions, stim_path);
end

function t = mktxn(rw, addr, wdata, wstrb)
    t.rw    = uint8(rw);
    t.addr  = uint32(addr);
    t.wdata = uint32(wdata);
    t.wstrb = uint8(wstrb);
end
