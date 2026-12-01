// ---------------------------------------------------------------------------
// foc_defines.vh
// Register map of rtl/axi_lite_foc_drive.v -- field-oriented-control drive
// for a 3-phase PMSM / BLDC motor with incremental encoder. Mirrored for C in
// sw/motion_node/foc_drive_regs.h (checked by sw/motion_node/check_regmap.py).
//
// Only address bits [7:2] are decoded (64 x 32-bit slots, 256 B).
//
// Units
//   current  : ADC codes after offset removal (signed); +ve = into the motor
//   voltage  : PWM counts, 1 count = Vdc / (PERIOD / 2)  (phase to bus midpoint)
//   angle    : 16-bit electrical angle, 65536 = 360 deg
//   position : encoder counts (signed 32-bit)
//   velocity : encoder counts per FOC_VEL_WINDOW current-loop samples
// ---------------------------------------------------------------------------
`ifndef FOC_DEFINES_VH
`define FOC_DEFINES_VH

`define FOC_BASE              32'h0000_5000

`define FOC_REG_CTRL           8'h00  // rw  see FOC_CTRL_*
`define FOC_REG_STATUS         8'h04  // ro  see FOC_ST_*
`define FOC_REG_PERIOD         8'h08  // rw  [15:0] full PWM period, clk cycles (center-aligned)
`define FOC_REG_DEADTIME       8'h0C  // rw  [7:0]  dead time, clk cycles
`define FOC_REG_MODE           8'h10  // rw  [7:0]  mode when CTRL.SRC = 0 (FOC_MODE_*)
`define FOC_REG_TARGET_POS     8'h14  // rw  target position   (CSP), counts
`define FOC_REG_TARGET_VEL     8'h18  // rw  CSV: target velocity; CSP: velocity offset (feed-forward, CiA 402 0x60B1)
`define FOC_REG_TARGET_IQ      8'h1C  // rw  CST: target q current; CSP/CSV: torque offset (0x60B2), signed codes
`define FOC_REG_ALIGN_ID       8'h20  // rw  d current used for rotor alignment, codes
`define FOC_REG_KP_I           8'h24  // rw  current-loop Kp, Q4.12, counts per code
`define FOC_REG_KI_I           8'h28  // rw  current-loop Ki per sample, Q4.12
`define FOC_REG_KP_V           8'h2C  // rw  velocity-loop Kp, Q4.12, codes per velocity unit
`define FOC_REG_KI_V           8'h30  // rw  velocity-loop Ki per sample, Q4.12
`define FOC_REG_KP_P           8'h34  // rw  position-loop Kp, Q4.12, velocity units per count
`define FOC_REG_POS_FF         8'h38  // rw  velocity feed-forward, Q4.12 x (target change per update)
`define FOC_REG_IQ_LIMIT       8'h3C  // rw  |iq_ref| clamp, codes
`define FOC_REG_VEL_LIMIT      8'h40  // rw  |velocity command| clamp
`define FOC_REG_V_LIMIT        8'h44  // rw  |vd|, |vq| clamp, PWM counts
`define FOC_REG_OC_LIMIT       8'h48  // rw  phase over-current trip, codes
`define FOC_REG_FOLLOW_LIMIT   8'h4C  // rw  CSP following-error trip, counts (0 = off)
`define FOC_REG_ELEC_SCALE     8'h50  // rw  electrical angle per encoder count, Q8 (pole_pairs*65536*256/CPR)
`define FOC_REG_ENC_OFFSET     8'h54  // rw  encoder count at electrical angle 0
`define FOC_REG_I_OFFSET_A     8'h58  // rw  ADC zero-current code, phase A
`define FOC_REG_I_OFFSET_B     8'h5C  // rw  ADC zero-current code, phase B
`define FOC_REG_POS            8'h60  // ro  encoder position, counts
`define FOC_REG_VEL            8'h64  // ro  measured velocity
`define FOC_REG_IA             8'h68  // ro  phase A current (signed codes)
`define FOC_REG_IB             8'h6C  // ro  phase B current
`define FOC_REG_ID             8'h70  // ro  d current
`define FOC_REG_IQ             8'h74  // ro  q current
`define FOC_REG_THETA          8'h78  // ro  electrical angle in use
`define FOC_REG_IQ_REF         8'h7C  // ro  q current reference from the motion loops
`define FOC_REG_VD             8'h80  // ro  d voltage
`define FOC_REG_VQ             8'h84  // ro  q voltage
`define FOC_REG_RAW_ADC        8'h88  // ro  {adc_b[11:0] at [27:16], adc_a[11:0] at [11:0]} (calibration)
`define FOC_REG_SAMPLES        8'h8C  // ro  current-loop samples since reset
`define FOC_REG_BEMF_K         8'h90  // rw  back-EMF feed-forward, Q4.12, PWM counts per velocity unit
`define FOC_REG_DT_COMP        8'h94  // rw  dead-time compensation, PWM counts (~ DEADTIME / 2)
`define FOC_REG_VEL_SPW        8'h98  // rw  CSV set-point weight b, Q4.12 (P acts on b*cmd - vel; 4096 = plain PI)
`define FOC_REG_ID_REG         8'hFC  // ro  FOC_ID_VALUE

`define FOC_ID_VALUE          32'hF0C0_0001

// CTRL bits
`define FOC_CTRL_EN         0   // PWM carrier + current sampling running (bridge off in MODE_OFF)
`define FOC_CTRL_FAULT_CLR  1   // pulse: clear latched faults
`define FOC_CTRL_SRC        2   // 1 = mode and targets from the sync unit (SP0..3)

// STATUS bits
`define FOC_ST_RUNNING      0   // bridge switching
`define FOC_ST_OC           1   // over-current fault latched
`define FOC_ST_FOLLOW       2   // following-error fault latched
`define FOC_ST_EXT          3   // external (sync unit) fault latched
`define FOC_ST_ADC_TO       4   // current ADC timeout latched
`define FOC_ST_V_SAT        5   // a current PI output is at V_LIMIT
`define FOC_ST_IQ_SAT       6   // iq reference at IQ_LIMIT

// Modes (CiA 402 "modes of operation" values where one exists)
`define FOC_MODE_OFF        8'd0
`define FOC_MODE_ALIGN      8'd1    // drive ALIGN_ID at angle 0 (encoder alignment)
`define FOC_MODE_CSP        8'd8    // cyclic synchronous position
`define FOC_MODE_CSV        8'd9    // cyclic synchronous velocity
`define FOC_MODE_CST        8'd10   // cyclic synchronous torque

`define FOC_VEL_WINDOW      8       // samples in the velocity difference window (power of 2)

`endif
