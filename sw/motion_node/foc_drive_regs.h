/* ---------------------------------------------------------------------------
 * foc_drive_regs.h
 *
 * Register map of rtl/axi_lite_foc_drive.v for software. Mirrors
 * rtl/foc_defines.vh; sw/motion_node/check_regmap.py verifies they match.
 * Units: see rtl/foc_defines.vh.
 * ------------------------------------------------------------------------- */
#ifndef FOC_DRIVE_REGS_H
#define FOC_DRIVE_REGS_H

#define FOC_REG_CTRL           0x00u   /* rw  see FOC_CTRL_* */
#define FOC_REG_STATUS         0x04u   /* ro  see FOC_ST_* */
#define FOC_REG_PERIOD         0x08u   /* rw  [15:0] full PWM period, clk cycles (center-aligned) */
#define FOC_REG_DEADTIME       0x0Cu   /* rw  [7:0]  dead time, clk cycles */
#define FOC_REG_MODE           0x10u   /* rw  [7:0]  mode when CTRL.SRC = 0 (FOC_MODE_*) */
#define FOC_REG_TARGET_POS     0x14u   /* rw  target position   (CSP), counts */
#define FOC_REG_TARGET_VEL     0x18u   /* rw  CSV: target velocity; CSP: velocity offset (feed-forward, CiA 402 0x60B1) */
#define FOC_REG_TARGET_IQ      0x1Cu   /* rw  CST: target q current; CSP/CSV: torque offset (0x60B2), signed codes */
#define FOC_REG_ALIGN_ID       0x20u   /* rw  d current used for rotor alignment, codes */
#define FOC_REG_KP_I           0x24u   /* rw  current-loop Kp, Q4.12, counts per code */
#define FOC_REG_KI_I           0x28u   /* rw  current-loop Ki per sample, Q4.12 */
#define FOC_REG_KP_V           0x2Cu   /* rw  velocity-loop Kp, Q4.12, codes per velocity unit */
#define FOC_REG_KI_V           0x30u   /* rw  velocity-loop Ki per sample, Q4.12 */
#define FOC_REG_KP_P           0x34u   /* rw  position-loop Kp, Q4.12, velocity units per count */
#define FOC_REG_POS_FF         0x38u   /* rw  velocity feed-forward, Q4.12 x (target change per update) */
#define FOC_REG_IQ_LIMIT       0x3Cu   /* rw  |iq_ref| clamp, codes */
#define FOC_REG_VEL_LIMIT      0x40u   /* rw  |velocity command| clamp */
#define FOC_REG_V_LIMIT        0x44u   /* rw  |vd|, |vq| clamp, PWM counts */
#define FOC_REG_OC_LIMIT       0x48u   /* rw  phase over-current trip, codes */
#define FOC_REG_FOLLOW_LIMIT   0x4Cu   /* rw  CSP following-error trip, counts (0 = off) */
#define FOC_REG_ELEC_SCALE     0x50u   /* rw  electrical angle per encoder count, Q8 (pole_pairs*65536*256/CPR) */
#define FOC_REG_ENC_OFFSET     0x54u   /* rw  encoder count at electrical angle 0 */
#define FOC_REG_I_OFFSET_A     0x58u   /* rw  ADC zero-current code, phase A */
#define FOC_REG_I_OFFSET_B     0x5Cu   /* rw  ADC zero-current code, phase B */
#define FOC_REG_POS            0x60u   /* ro  encoder position, counts */
#define FOC_REG_VEL            0x64u   /* ro  measured velocity */
#define FOC_REG_IA             0x68u   /* ro  phase A current (signed codes) */
#define FOC_REG_IB             0x6Cu   /* ro  phase B current */
#define FOC_REG_ID             0x70u   /* ro  d current */
#define FOC_REG_IQ             0x74u   /* ro  q current */
#define FOC_REG_THETA          0x78u   /* ro  electrical angle in use */
#define FOC_REG_IQ_REF         0x7Cu   /* ro  q current reference from the motion loops */
#define FOC_REG_VD             0x80u   /* ro  d voltage */
#define FOC_REG_VQ             0x84u   /* ro  q voltage */
#define FOC_REG_RAW_ADC        0x88u   /* ro  {adc_b[11:0] at [27:16], adc_a[11:0] at [11:0]} (calibration) */
#define FOC_REG_SAMPLES        0x8Cu   /* ro  current-loop samples since reset */
#define FOC_REG_BEMF_K         0x90u   /* rw  back-EMF feed-forward, Q4.12, PWM counts per velocity unit */
#define FOC_REG_DT_COMP        0x94u   /* rw  dead-time compensation, PWM counts (~ DEADTIME / 2) */
#define FOC_REG_VEL_SPW        0x98u   /* rw  CSV set-point weight b, Q4.12 (P acts on b*cmd - vel; 4096 = plain PI) */
#define FOC_REG_ID_REG         0xFCu   /* ro  FOC_ID_VALUE */

#define FOC_ID_VALUE           0xF0C00001u

#define FOC_CTRL_EN            (1u << 0)
#define FOC_CTRL_FAULT_CLR     (1u << 1)
#define FOC_CTRL_SRC           (1u << 2)
#define FOC_ST_RUNNING         (1u << 0)
#define FOC_ST_OC              (1u << 1)
#define FOC_ST_FOLLOW          (1u << 2)
#define FOC_ST_EXT             (1u << 3)
#define FOC_ST_ADC_TO          (1u << 4)
#define FOC_ST_V_SAT           (1u << 5)
#define FOC_ST_IQ_SAT          (1u << 6)

#define FOC_MODE_OFF           0x00u
#define FOC_MODE_ALIGN         0x01u
#define FOC_MODE_CSP           0x08u
#define FOC_MODE_CSV           0x09u
#define FOC_MODE_CST           0x0Au

#endif /* FOC_DRIVE_REGS_H */
