/* ---------------------------------------------------------------------------
 * ethercat_app.h -- EtherCAT CiA 402 servo-drive application.
 *
 * Joins three pieces, all running in the SYNC0-driven motion task:
 *   SOES (process data in / out)  <->  CiA 402 state machine  <->  FPGA
 *   (sync unit setpoints SP0..3, FOC drive registers)
 *
 * Per SYNC0 cycle (ethercat_app_cycle, the motion_node compute callback):
 *   1. DIG_process(outputs + watchdog): latest RxPDO from the master
 *   2. CiA 402 step from the controlword and the drive / sync faults
 *   3. setpoints for the next SYNC0 edge: mode + targets + offsets when
 *      OPERATION_ENABLED, zero-speed hold during quick stop, otherwise
 *      MODE_OFF with the position target tracking the actual position
 *      (so enabling never makes the axis jump)
 *   4. TxPDO values + DIG_process(inputs)
 * The EtherCAT state machine and mailboxes run separately in a
 * low-priority task (ethercat_app_background).
 *
 * No FreeRTOS calls in this file, so it is tested on the host
 * (test/test_ethercat_app.c). Task creation and platform glue live in
 * ethercat_main_zynq.c.
 * ------------------------------------------------------------------------- */
#ifndef ETHERCAT_APP_H
#define ETHERCAT_APP_H

#include <stdint.h>
#include "motion_node.h"

typedef struct {
    uintptr_t sync_base;          /* axi_lite_sync_unit */
    uintptr_t foc_base;           /* axi_lite_foc_drive */
    uint32_t  watchdog_cycles;    /* SOES output watchdog, in SYNC0 cycles */

    /* drive tuning written at init (see README section 10 for derivation) */
    uint16_t  period, deadtime, dt_comp;
    uint16_t  kp_i, ki_i, kp_v, ki_v, kp_p, bemf_k, vel_spw;
    uint16_t  iq_limit, vel_limit, v_limit, oc_limit;
    uint32_t  elec_scale, enc_offset;
    uint16_t  i_offset_a, i_offset_b;
} ethercat_app_cfg_t;

/* CiA 402 / CiA 301 error codes reported in 0x603F */
#define ECAT_ERR_NONE            0x0000u
#define ECAT_ERR_OVERCURRENT     0x2310u
#define ECAT_ERR_MEASUREMENT     0x5210u   /* current ADC timeout */
#define ECAT_ERR_MODE            0x6320u   /* unsupported mode of operation */
#define ECAT_ERR_SYNC            0x8700u   /* SYNC0 lost / setpoints late */
#define ECAT_ERR_FOLLOWING       0x8611u

/* Configures the drive registers and initialises SOES (ecat_slv_init). */
void ethercat_app_init(const ethercat_app_cfg_t *cfg);

/* motion_node compute callback: one SYNC0 cycle (see above). */
void ethercat_app_cycle(const motion_feedback_t *fb, motion_setpoint_t *sp, void *ctx);

/* EtherCAT state machine + mailboxes; call every ~1 ms from a low-priority task. */
void ethercat_app_background(void);

#endif /* ETHERCAT_APP_H */
