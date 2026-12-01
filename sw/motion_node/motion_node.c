/* ---------------------------------------------------------------------------
 * motion_node.c
 *
 * FreeRTOS motion task driven by the FPGA fieldbus sync unit.
 *
 *   SYNC0 edge (hardware)  : ACT <= committed setpoints, PWM phase-locked
 *   SYNC0 + CAPTURE_SHIFT  : FB0..3 captured, IRQ raised
 *   ISR                    : ack IRQ, notify motion task      (a few lines)
 *   motion task            : read FB -> compute() -> write SP -> COMMIT
 *   next SYNC0 edge        : hardware applies the commit
 *
 * The task's own timing jitter (interrupt latency, cache misses, other
 * interrupts) therefore does not reach the plant: it only consumes margin
 * against the deadline, and that margin is measured by the hardware
 * (COMMIT_LAT_MAX) rather than estimated.
 *
 * Platform glue that is NOT in this file (board/BSP specific):
 *   - connecting motion_node_sync_isr() to the sync unit's irq line
 *     (e.g. XIntc_Connect + XIntc_Enable on MicroBlaze, or the GIC on Zynq);
 *   - the fieldbus stack (e.g. SOES for EtherCAT) feeding targets into the
 *     application's compute() callback through process data.
 * ------------------------------------------------------------------------- */
#include "motion_node.h"
#include "sync_unit_regs.h"

#include "FreeRTOS.h"
#include "task.h"

static motion_node_cfg_t s_cfg;
static TaskHandle_t      s_task;

#define SYNC(off) REG32(s_cfg.sync_base, (off))
#define CONV(off) REG32(s_cfg.conv_base, (off))

static const uint32_t SYNC_RUN = SYNC_CTRL_EN | SYNC_CTRL_PLL_EN | SYNC_CTRL_IRQ_EN;
static const uint32_t CONV_RUN = CONV_CTRL_EN | CONV_CTRL_CL | CONV_CTRL_VREF_SRC;

/* ------------------------------------------------------------------------ */
void motion_node_sync_isr(void *unused)
{
    BaseType_t woken = pdFALSE;
    (void)unused;

    SYNC(SYNC_REG_IRQ_ACK) = 1u;               /* level irq: ack before return */
    vTaskNotifyGiveFromISR(s_task, &woken);
    portYIELD_FROM_ISR(woken);
}

/* ------------------------------------------------------------------------ */
static void motion_task(void *arg)
{
    motion_feedback_t fb;
    motion_setpoint_t sp;
    uint32_t status, faulted = 0;
    (void)arg;

    for (;;) {
        /* one activation per cycle; a count > 1 means we fell behind and
         * the hardware already held the previous setpoint for us */
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        status = SYNC(SYNC_REG_STATUS);
        if (status & (SYNC_ST_SP_FAULT | SYNC_ST_SYNC_LOST)) {
            if (!faulted && s_cfg.on_fault != 0)
                s_cfg.on_fault(status, s_cfg.ctx);
            faulted = 1;
        } else {
            faulted = 0;
        }

        fb.fb[0] = SYNC(SYNC_REG_FB0);
        fb.fb[1] = SYNC(SYNC_REG_FB1);
        fb.fb[2] = SYNC(SYNC_REG_FB2);
        fb.fb[3] = SYNC(SYNC_REG_FB3);
        fb.cycle = SYNC(SYNC_REG_CYCLE_CNT);
        fb.sync_status = status;

        s_cfg.compute(&fb, &sp, s_cfg.ctx);

        SYNC(SYNC_REG_SP0) = sp.sp[0];
        SYNC(SYNC_REG_SP1) = sp.sp[1];
        SYNC(SYNC_REG_SP2) = sp.sp[2];
        SYNC(SYNC_REG_SP3) = sp.sp[3];
        SYNC(SYNC_REG_COMMIT) = 1u;            /* applied atomically at next SYNC0 */
    }
}

/* ------------------------------------------------------------------------ */
int motion_node_init(const motion_node_cfg_t *cfg)
{
    if (cfg == 0 || cfg->compute == 0)
        return -1;
    s_cfg = *cfg;

    if (SYNC(SYNC_REG_ID) != SYNC_ID_VALUE ||
        (s_cfg.conv_base != 0u && CONV(CONV_REG_ID) != CONV_ID_VALUE))
        return -2;

    /* everything off while configuring */
    SYNC(SYNC_REG_CTRL) = 0u;
    if (s_cfg.conv_base != 0u)
        CONV(CONV_REG_CTRL) = 0u;

    SYNC(SYNC_REG_CYCLE_NOM)     = s_cfg.cycle_clk;
    SYNC(SYNC_REG_CAPTURE_SHIFT) = s_cfg.capture_shift;
    SYNC(SYNC_REG_LATE_LIMIT)    = s_cfg.late_limit ? s_cfg.late_limit : 3u;
    SYNC(SYNC_REG_PLL_CFG)       = ((uint32_t)s_cfg.pll_trim_step << 8) |
                                   (s_cfg.pll_trim_max ? s_cfg.pll_trim_max : 16u);
    SYNC(SYNC_REG_PHASE_TARGET)  = 0u;

    if (xTaskCreate(motion_task, "motion", (configSTACK_DEPTH_TYPE)s_cfg.task_stack_words,
                    0, (UBaseType_t)s_cfg.task_priority, &s_task) != pdPASS)
        return -3;
    return 0;
}

/* ------------------------------------------------------------------------ */
static int wait_status(uint32_t mask, uint32_t timeout_ms)
{
    while (timeout_ms-- != 0u) {
        if ((SYNC(SYNC_REG_STATUS) & mask) == mask)
            return 0;
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    return -1;
}

int motion_node_start(void)
{
    SYNC(SYNC_REG_CTRL) = SYNC_RUN | SYNC_CTRL_STATS_CLR;

    /* the converter only starts once SP0 holds a real setpoint from the task */
    if (wait_status(SYNC_ST_ACTIVE | SYNC_ST_SP_VALID, 100u) != 0)
        return -1;                             /* no SYNC0 from the fieldbus master? */

    if (s_cfg.conv_base != 0u)
        CONV(CONV_REG_CTRL) = CONV_RUN;
    return wait_status(SYNC_ST_LOCKED, 100u);  /* PWM phase-locked to SYNC0 */
}

void motion_node_clear_faults(void)
{
    /* sync unit first: the converter refuses to clear while ext_fault is set */
    SYNC(SYNC_REG_CTRL) = SYNC_RUN | SYNC_CTRL_FAULT_CLR;
    (void)wait_status(SYNC_ST_SP_VALID, 100u);
    if (s_cfg.conv_base != 0u)
        CONV(CONV_REG_CTRL) = CONV_RUN | CONV_CTRL_FCLR;
}

void motion_node_request_sync_fault_clear(void)
{
    SYNC(SYNC_REG_CTRL) = SYNC_RUN | SYNC_CTRL_FAULT_CLR;
}

void motion_node_get_stats(motion_node_stats_t *out)
{
    out->status         = SYNC(SYNC_REG_STATUS);
    out->cycles         = SYNC(SYNC_REG_CYCLE_CNT);
    out->late_cycles    = SYNC(SYNC_REG_LATE_CNT);
    out->commit_lat_max = SYNC(SYNC_REG_COMMIT_LAT_MAX);
    out->period_min     = SYNC(SYNC_REG_PERIOD_MIN);
    out->period_max     = SYNC(SYNC_REG_PERIOD_MAX);
    out->phase_err      = (int32_t)SYNC(SYNC_REG_PHASE_ERR);
}
