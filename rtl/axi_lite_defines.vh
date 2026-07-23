// ---------------------------------------------------------------------------
// axi_lite_defines.vh
// Shared address map and response-code constants for the AXI4-Lite fabric.
// Included by the interconnect, the testbench and fpga_top so every block
// agrees on the same memory map. The MATLAB golden model mirrors these
// exact values (see matlab/axi_lite_golden_model.m) -- if you change the
// map here, update the MATLAB constants too.
// ---------------------------------------------------------------------------
`ifndef AXI_LITE_DEFINES_VH
`define AXI_LITE_DEFINES_VH

`define AXI_ADDR_WIDTH 32
`define AXI_DATA_WIDTH 32
`define AXI_STRB_WIDTH 4

// Memory map (byte addresses, inclusive ranges)
`define REGFILE_BASE 32'h0000_0000
`define REGFILE_HIGH 32'h0000_003F   // 16 x 32-bit registers

`define MEM_BASE     32'h0000_1000
`define MEM_HIGH     32'h0000_13FF   // 256 x 32-bit words

`define GPIO_BASE    32'h0000_2000
`define GPIO_HIGH    32'h0000_2007   // 2 x 32-bit registers (LED, SWITCH)
`define GPIO_LED_OFFSET    4'h0
`define GPIO_SWITCH_OFFSET 4'h4

// AXI4 response codes
`define AXI_RESP_OKAY   2'b00
`define AXI_RESP_EXOKAY 2'b01
`define AXI_RESP_SLVERR 2'b10
`define AXI_RESP_DECERR 2'b11

// Slave select encoding used inside the interconnect
`define SEL_REGFILE 2'b00
`define SEL_MEM     2'b01
`define SEL_GPIO    2'b10
`define SEL_NONE    2'b11

`endif
