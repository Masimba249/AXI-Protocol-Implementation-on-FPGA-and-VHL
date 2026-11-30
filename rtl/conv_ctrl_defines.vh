// ---------------------------------------------------------------------------
// conv_ctrl_defines.vh
// Register map and bit definitions for the converter-control AXI4-Lite slave
// (rtl/axi_lite_conv_ctrl_slave.v). Shared by the slave, the board-level
// init sequencer (rtl/conv_init_seq.v) and the testbench
// (tb/tb_converter_ctrl.v) so they all agree on the same layout.
//
// The slave decodes only address bits [6:2] (32 x 32-bit slots, 128 B; the
// unused slots read 0 and ignore writes), so it can sit at any 128-byte-
// aligned base. CONV_BASE is the base used by
// the standalone board top and the testbench.
// ---------------------------------------------------------------------------
`ifndef CONV_CTRL_DEFINES_VH
`define CONV_CTRL_DEFINES_VH

`define CONV_BASE         32'h0000_3000

// Register offsets (byte addresses relative to CONV_BASE)
`define CONV_REG_CTRL        8'h00  // rw  [0]=EN [1]=CLOSED_LOOP [2]=FAULT_CLR (write-1 pulse, reads 0)
                                    //     [3]=VREF_SRC (0 = VREF register, 1 = vref_ext, e.g. sync unit SP0)
`define CONV_REG_STATUS      8'h04  // ro  see CONV_ST_* below
`define CONV_REG_PERIOD      8'h08  // rw  [15:0] PWM period, clk cycles (min 16)
`define CONV_REG_DEADTIME    8'h0C  // rw  [7:0]  dead time, clk cycles
`define CONV_REG_VREF        8'h10  // rw  [11:0] output-voltage target, ADC codes
`define CONV_REG_KP          8'h14  // rw  [15:0] proportional gain, unsigned Q4.12
`define CONV_REG_KI          8'h18  // rw  [15:0] integral gain (per sample), unsigned Q4.12
`define CONV_REG_DUTY_MAX    8'h1C  // rw  [15:0] duty clamp, clk cycles (0 = output held off)
`define CONV_REG_DUTY_MAN    8'h20  // rw  [15:0] open-loop duty, clk cycles
`define CONV_REG_RAMP_STEP   8'h24  // rw  [11:0] soft-start step, ADC codes per sample (0 = no ramp)
`define CONV_REG_OVP_LIMIT   8'h28  // rw  [11:0] over-voltage trip level, ADC codes
`define CONV_REG_VMEAS       8'h2C  // ro  [11:0] last ADC sample
`define CONV_REG_DUTY        8'h30  // ro  [15:0] duty currently applied by the PWM
`define CONV_REG_VREF_ACT    8'h34  // ro  [11:0] soft-start (ramped) reference
`define CONV_REG_SAMPLES     8'h38  // ro  [31:0] ADC samples consumed since reset
`define CONV_REG_ID          8'h3C  // ro  [31:0] CONV_ID_VALUE
`define CONV_REG_FF_GAIN     8'h40  // rw  [15:0] start-up duty preload, duty counts per ADC code,
                                    //     unsigned Q4.12 ~= PERIOD / (VIN in ADC codes); 0 = off

`define CONV_ID_VALUE     32'hC0DE_0C01

// CTRL bits
`define CONV_CTRL_EN        0
`define CONV_CTRL_CL        1
`define CONV_CTRL_FCLR      2
`define CONV_CTRL_VREF_SRC  3

// STATUS bits
`define CONV_ST_RUNNING     0   // PWM is switching (EN=1 and no fault latched)
`define CONV_ST_OVP         1   // over-voltage fault latched
`define CONV_ST_OCP         2   // over-current fault latched (ocp_n input went low)
`define CONV_ST_ADC_TO      3   // ADC timeout fault latched (no samples while running)
`define CONV_ST_SS_DONE     4   // soft-start ramp has reached VREF
`define CONV_ST_DUTY_SAT    5   // PI output is clamped at 0 or DUTY_MAX
`define CONV_ST_SYNC        6   // low-side switch active (synchronous mode);
                                // 0 during closed-loop start-up = diode emulation
`define CONV_ST_EXT         7   // external fault latched (ext_fault input, e.g. sync unit)

// Fixed-point fraction bits for KP / KI (Q4.12)
`define CONV_GAIN_FRAC      12

// Number of PWM periods without an ADC sample before an ADC-timeout fault
`define CONV_ADC_TIMEOUT_PERIODS 8

`endif
