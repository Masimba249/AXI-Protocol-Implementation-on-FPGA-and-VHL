function [state, rdata, resp] = axi_lite_golden_step(state, rw, addr, wdata, wstrb)
%AXI_LITE_GOLDEN_STEP One AXI4-Lite transaction against the golden model.
%   [state, rdata, resp] = AXI_LITE_GOLDEN_STEP(state, rw, addr, wdata, wstrb)
%   applies one transaction (rw=1 write, rw=0 read) to `state` and returns
%   the updated state plus what the DUT is expected to report: rdata (only
%   meaningful for reads) and resp (AXI4 response code: 0=OKAY, 2=SLVERR,
%   3=DECERR).
%
%   This function is the software twin of:
%     rtl/axi_lite_interconnect.v   (address decode -> DECERR)
%     rtl/axi_lite_regfile_slave.v  (alignment -> SLVERR, byte strobes)
%     rtl/axi_lite_mem_slave.v      (alignment -> SLVERR, byte strobes)
%     rtl/axi_lite_gpio_slave.v     (LED r/w, SWITCH read-only)
%   Keep the address map constants below in sync with rtl/axi_lite_defines.vh.

    REGFILE_BASE = uint32(0);          REGFILE_HIGH = uint32(hex2dec('3F'));
    MEM_BASE     = uint32(hex2dec('1000')); MEM_HIGH = uint32(hex2dec('13FF'));
    GPIO_BASE    = uint32(hex2dec('2000'));  GPIO_HIGH = uint32(hex2dec('2007'));

    RESP_OKAY   = uint8(0);
    RESP_SLVERR = uint8(2);
    RESP_DECERR = uint8(3);

    addr  = uint32(addr);
    wdata = uint32(wdata);
    wstrb = uint32(wstrb);
    rdata = uint32(0);

    if addr >= REGFILE_BASE && addr <= REGFILE_HIGH
        sel = "regfile";
    elseif addr >= MEM_BASE && addr <= MEM_HIGH
        sel = "mem";
    elseif addr >= GPIO_BASE && addr <= GPIO_HIGH
        sel = "gpio";
    else
        sel = "none";
    end

    if sel == "none"
        resp = RESP_DECERR;
        return
    end

    unaligned = (mod(addr, 4) ~= 0);

    switch sel
        case "regfile"
            idx = floor(double(addr - REGFILE_BASE) / 4) + 1;
            if rw
                if unaligned
                    resp = RESP_SLVERR;
                else
                    resp = RESP_OKAY;
                    state.regs(idx) = apply_wstrb(state.regs(idx), wdata, wstrb);
                end
            else
                if unaligned
                    resp = RESP_SLVERR;
                else
                    resp  = RESP_OKAY;
                    rdata = state.regs(idx);
                end
            end

        case "mem"
            idx = floor(double(addr - MEM_BASE) / 4) + 1;
            if rw
                if unaligned
                    resp = RESP_SLVERR;
                else
                    resp = RESP_OKAY;
                    state.mem(idx) = apply_wstrb(state.mem(idx), wdata, wstrb);
                end
            else
                if unaligned
                    resp = RESP_SLVERR;
                else
                    resp  = RESP_OKAY;
                    rdata = state.mem(idx);
                end
            end

        case "gpio"
            offset = mod(addr - GPIO_BASE, 8);
            if rw
                if unaligned
                    resp = RESP_SLVERR;
                else
                    resp = RESP_OKAY;
                    if offset == 0
                        state.led = bitand(apply_wstrb(state.led, wdata, wstrb), uint32(65535));
                    end
                    % offset == 4 (SWITCH) is read-only: write is accepted (OKAY) but ignored
                end
            else
                if unaligned
                    resp = RESP_SLVERR;
                else
                    resp = RESP_OKAY;
                    if offset == 0
                        rdata = bitand(state.led, uint32(65535));
                    else
                        rdata = bitand(state.switch, uint32(65535));
                    end
                end
            end
    end
end

function v = apply_wstrb(cur, wdata, wstrb)
    cur = uint32(cur); wdata = uint32(wdata); wstrb = uint32(wstrb);
    v = cur;
    for b = 0:3
        if bitand(bitshift(wstrb, -b), uint32(1)) == 1
            byte_mask = bitshift(uint32(255), 8 * b);
            new_byte  = bitand(bitshift(wdata, -8 * b), uint32(255));
            v = bitand(v, bitcmp(byte_mask));
            v = bitor(v, bitshift(new_byte, 8 * b));
        end
    end
end
