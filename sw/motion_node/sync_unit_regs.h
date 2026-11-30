/* ---------------------------------------------------------------------------
 * sync_unit_regs.h
 *
 * Register map of rtl/axi_lite_sync_unit.v and rtl/axi_lite_conv_ctrl_slave.v
 * for software. Mirrors rtl/sync_unit_defines.vh and rtl/conv_ctrl_defines.vh;
 * sw/motion_node/check_regmap.py verifies that the two stay identical.
 * ------------------------------------------------------------------------- */
#ifndef SYNC_UNIT_REGS_H
#define SYNC_UNIT_REGS_H

#include <stdint.h>

#define REG32(base, off) (*(volatile uint32_t *)((uintptr_t)(base) + (uintptr_t)(off)))

/* ---------------- sync unit --------------------------------------------- */
#define SYNC_REG_CTRL            0x00u
#define SYNC_REG_STATUS          0x04u
#define SYNC_REG_IRQ_ACK         0x08u
#define SYNC_REG_CYCLE_NOM       0x0Cu
#define SYNC_REG_CAPTURE_SHIFT   0x10u
#define SYNC_REG_LATE_LIMIT      0x14u
#define SYNC_REG_PLL_CFG         0x18u
#define SYNC_REG_PHASE_TARGET    0x1Cu
#define SYNC_REG_COMMIT          0x20u
#define SYNC_REG_SP0             0x24u
#define SYNC_REG_SP1             0x28u
#define SYNC_REG_SP2             0x2Cu
#define SYNC_REG_SP3             0x30u
#define SYNC_REG_FB0             0x34u
#define SYNC_REG_FB1             0x38u
#define SYNC_REG_FB2             0x3Cu
#define SYNC_REG_FB3             0x40u
#define SYNC_REG_SYNC_TS         0x44u
#define SYNC_REG_SYNC_PERIOD     0x48u
#define SYNC_REG_PERIOD_MIN      0x4Cu
#define SYNC_REG_PERIOD_MAX      0x50u
#define SYNC_REG_CYCLE_CNT       0x54u
#define SYNC_REG_LATE_CNT        0x58u
#define SYNC_REG_COMMIT_LAT      0x5Cu
#define SYNC_REG_COMMIT_LAT_MAX  0x60u
#define SYNC_REG_PHASE_ERR       0x64u
#define SYNC_REG_TS_NOW          0x68u
#define SYNC_REG_ID              0x7Cu

#define SYNC_ID_VALUE            0x5C0E0001u

#define SYNC_CTRL_EN             (1u << 0)
#define SYNC_CTRL_PLL_EN         (1u << 1)
#define SYNC_CTRL_FAULT_CLR      (1u << 2)
#define SYNC_CTRL_IRQ_EN         (1u << 3)
#define SYNC_CTRL_STATS_CLR      (1u << 4)

#define SYNC_ST_ACTIVE           (1u << 0)
#define SYNC_ST_LOCKED           (1u << 1)
#define SYNC_ST_SP_FAULT         (1u << 2)
#define SYNC_ST_SYNC_LOST        (1u << 3)
#define SYNC_ST_IRQ              (1u << 4)
#define SYNC_ST_COMMIT_PEND      (1u << 5)
#define SYNC_ST_SP_VALID         (1u << 6)

/* ---------------- converter controller ---------------------------------- */
#define CONV_REG_CTRL            0x00u
#define CONV_REG_STATUS          0x04u
#define CONV_REG_PERIOD          0x08u
#define CONV_REG_DEADTIME        0x0Cu
#define CONV_REG_VREF            0x10u
#define CONV_REG_KP              0x14u
#define CONV_REG_KI              0x18u
#define CONV_REG_DUTY_MAX        0x1Cu
#define CONV_REG_DUTY_MAN        0x20u
#define CONV_REG_RAMP_STEP       0x24u
#define CONV_REG_OVP_LIMIT       0x28u
#define CONV_REG_VMEAS           0x2Cu
#define CONV_REG_DUTY            0x30u
#define CONV_REG_VREF_ACT        0x34u
#define CONV_REG_SAMPLES         0x38u
#define CONV_REG_ID              0x3Cu
#define CONV_REG_FF_GAIN         0x40u

#define CONV_ID_VALUE            0xC0DE0C01u

#define CONV_CTRL_EN             (1u << 0)
#define CONV_CTRL_CL             (1u << 1)
#define CONV_CTRL_FCLR           (1u << 2)
#define CONV_CTRL_VREF_SRC       (1u << 3)

#define CONV_ST_RUNNING          (1u << 0)
#define CONV_ST_OVP              (1u << 1)
#define CONV_ST_OCP              (1u << 2)
#define CONV_ST_ADC_TO           (1u << 3)
#define CONV_ST_SS_DONE          (1u << 4)
#define CONV_ST_DUTY_SAT         (1u << 5)
#define CONV_ST_SYNC             (1u << 6)
#define CONV_ST_EXT              (1u << 7)

#endif /* SYNC_UNIT_REGS_H */
