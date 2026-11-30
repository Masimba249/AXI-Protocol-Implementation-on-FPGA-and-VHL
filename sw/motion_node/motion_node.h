/* ---------------------------------------------------------------------------
 * motion_node.h
 *
 * FreeRTOS driver for the fieldbus sync unit: one highest-priority task per
 * SYNC0 cycle, woken from the sync unit's cycle interrupt.
 *
 * Division of labour (see README section 9):
 *   - the FPGA decides WHEN: feedback is captured at SYNC0 + CAPTURE_SHIFT,
 *     setpoints take effect at the next SYNC0 edge, PWM is phase-locked;
 *   - this task only has to finish before that next edge. Its worst-case
 *     response time is measured in hardware (COMMIT_LAT_MAX) and exposed
 *     through motion_node_get_stats().
 * ------------------------------------------------------------------------- */
#ifndef MOTION_NODE_H
#define MOTION_NODE_H

#include <stdint.h>

typedef struct {
    uint32_t fb[4];          /* FB0..3, captured at SYNC0 + CAPTURE_SHIFT        */
    uint32_t cycle;          /* SYNC0 cycle counter at activation                */
} motion_feedback_t;

typedef struct {
    uint32_t sp[4];          /* SP0..3, applied at the next SYNC0 edge           */
} motion_setpoint_t;

/* Application control law: runs in the motion task once per cycle. Must be
 * bounded in time -- no blocking calls, no heap. */
typedef void (*motion_compute_fn)(const motion_feedback_t *fb,
                                  motion_setpoint_t *sp, void *ctx);

/* Called from the motion task when the sync unit reports SP_FAULT or
 * SYNC_LOST (the hardware has already stopped the converter). */
typedef void (*motion_fault_fn)(uint32_t sync_status, void *ctx);

typedef struct {
    uintptr_t sync_base;       /* AXI base address of axi_lite_sync_unit       */
    uintptr_t conv_base;       /* AXI base address of axi_lite_conv_ctrl_slave */
    uint32_t  cycle_clk;       /* nominal SYNC0 period in FPGA clk cycles      */
    uint32_t  capture_shift;   /* feedback capture / IRQ offset, clk cycles    */
    uint8_t   late_limit;      /* consecutive missed cycles -> SP_FAULT        */
    uint8_t   pll_trim_max;    /* PWM phase-lock slew, clk cycles per cycle    */
    uint32_t  task_priority;   /* should be configMAX_PRIORITIES - 1           */
    uint32_t  task_stack_words;
    motion_compute_fn compute;
    motion_fault_fn   on_fault;
    void     *ctx;
} motion_node_cfg_t;

typedef struct {
    uint32_t status;           /* SYNC_REG_STATUS                              */
    uint32_t cycles;           /* SYNC0 edges seen                             */
    uint32_t late_cycles;      /* edges that found no commit                   */
    uint32_t commit_lat_max;   /* worst SYNC0 -> COMMIT latency, clk cycles    */
    uint32_t period_min;       /* SYNC0 period jitter window, clk cycles       */
    uint32_t period_max;
    int32_t  phase_err;        /* last PWM phase error, clk cycles             */
} motion_node_stats_t;

/* Returns 0 on success, < 0 if a unit is missing (bad ID) or the task could
 * not be created. Leaves the converter disabled; call motion_node_start(). */
int  motion_node_init(const motion_node_cfg_t *cfg);

/* Enables the sync unit (with phase lock) and, once the first setpoint has
 * been committed and applied, the converter with VREF taken from SP0. */
int  motion_node_start(void);

/* Clears latched sync-unit and converter faults and restarts. */
void motion_node_clear_faults(void);

/* Register this as the handler of the sync unit's irq line (e.g. via the
 * AXI interrupt controller). Acknowledges the interrupt and wakes the task. */
void motion_node_sync_isr(void *unused);

void motion_node_get_stats(motion_node_stats_t *out);

#endif /* MOTION_NODE_H */
