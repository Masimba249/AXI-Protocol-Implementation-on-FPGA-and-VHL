function state = axi_lite_golden_init()
%AXI_LITE_GOLDEN_INIT Initial state of the AXI4-Lite golden reference model.
%   Mirrors the reset state of the Verilog slaves in rtl/:
%     - 16 x 32-bit regfile registers, all zero
%     - 256 x 32-bit memory words, all zero
%     - 16-bit LED register, zero
%     - 16-bit SWITCH register, fixed at 0xBEEF (matches tb_axi_lite_top.v,
%       which drives gpio_sw = 16'hBEEF for the whole simulation)
    state.regs   = zeros(1, 16, 'uint32');
    state.mem    = zeros(1, 256, 'uint32');
    state.led    = uint32(0);
    state.switch = uint32(hex2dec('BEEF'));
end
