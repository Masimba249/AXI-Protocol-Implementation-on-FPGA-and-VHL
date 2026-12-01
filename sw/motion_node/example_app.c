/* ---------------------------------------------------------------------------
 * example_app.c
 *
 * Example application: the fieldbus master sends a target output voltage
 * each cycle (cyclic process data, like a CSP position target in CiA 402);
 * the motion task limits its rate of change and hands it to the converter
 * through SP0. A low-priority task reports the deadline margin measured by
 * the hardware.
 *
 * fieldbus_read_target_code() is a placeholder for the process-data
 * interface of the fieldbus stack (e.g. an RxPDO object in SOES).
 * ------------------------------------------------------------------------- */
#include "motion_node.h"
#include "sync_unit_regs.h"

#include "FreeRTOS.h"
#include "task.h"

#define SYNC_BASE     0x44A10000u   /* example addresses from a Vivado block design */
#define CONV_BASE     0x44A00000u
#define CLK_HZ        100000000u
#define CYCLE_US      250u          /* 4 kHz fieldbus cycle */
#define MAX_STEP_CODE 16u           /* slew limit per cycle, ADC codes */

extern uint32_t fieldbus_read_target_code(void);              /* from the fieldbus stack */
extern void     fieldbus_report(uint32_t vmeas, uint32_t status);
extern void     platform_connect_sync_irq(void (*isr)(void *)); /* BSP interrupt glue */

typedef struct {
    uint32_t sp0;                   /* last commanded reference, ADC codes */
    uint32_t tag;
} app_state_t;

static app_state_t s_app;

/* Runs in the highest-priority task once per SYNC0 cycle: bounded, no blocking. */
static void compute(const motion_feedback_t *fb, motion_setpoint_t *sp, void *ctx)
{
    app_state_t *st = (app_state_t *)ctx;
    uint32_t target = fieldbus_read_target_code() & 0xFFFu;

    if (target > st->sp0 + MAX_STEP_CODE)       st->sp0 += MAX_STEP_CODE;
    else if (target + MAX_STEP_CODE < st->sp0)  st->sp0 -= MAX_STEP_CODE;
    else                                        st->sp0 = target;

    sp->sp[0] = st->sp0;            /* -> converter VREF (CTRL.VREF_SRC = 1) */
    sp->sp[1] = ++st->tag;          /* sequence number, handy on a logic analyser */
    sp->sp[2] = 0u;
    sp->sp[3] = 0u;

    fieldbus_report(fb->fb[0], fb->fb[2]);      /* vmeas, converter status -> TxPDO */
}

static void on_fault(uint32_t sync_status, void *ctx)
{
    (void)ctx;
    /* Hardware has already stopped switching. Report it; recovery is a
     * deliberate decision (fieldbus "fault reset" or operator action). */
    fieldbus_report(0u, sync_status);
}

/* Low-priority supervision: deadline margin from the hardware's own measurement. */
static void supervisor_task(void *arg)
{
    motion_node_stats_t st;
    const uint32_t cycle_clk = CLK_HZ / 1000000u * CYCLE_US;
    (void)arg;

    for (;;) {
        motion_node_get_stats(&st);
        if (st.commit_lat_max > cycle_clk - cycle_clk / 5u) {
            /* < 20 % margin left: shed non-critical work, raise a warning */
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void app_main(void)
{
    static const motion_node_cfg_t cfg = {
        .sync_base        = SYNC_BASE,
        .conv_base        = CONV_BASE,
        .cycle_clk        = CLK_HZ / 1000000u * CYCLE_US,
        .capture_shift    = 500u,                     /* 5 us after SYNC0 */
        .late_limit       = 3u,
        .pll_trim_max     = 16u,
        .pll_trim_step    = 1u,                       /* 100 kHz converter carrier */
        .task_priority    = configMAX_PRIORITIES - 1,
        .task_stack_words = 512u,
        .compute          = compute,
        .on_fault         = on_fault,
        .ctx              = &s_app,
    };

    /* converter tuning for the power stage (same values as the testbenches) */
    REG32(CONV_BASE, CONV_REG_PERIOD)    = 1000u;
    REG32(CONV_BASE, CONV_REG_DEADTIME)  = 10u;
    REG32(CONV_BASE, CONV_REG_KP)        = 128u;
    REG32(CONV_BASE, CONV_REG_KI)        = 20u;
    REG32(CONV_BASE, CONV_REG_RAMP_STEP) = 8u;
    REG32(CONV_BASE, CONV_REG_FF_GAIN)   = 1250u;
    REG32(CONV_BASE, CONV_REG_OVP_LIMIT) = 1862u;
    REG32(CONV_BASE, CONV_REG_DUTY_MAX)  = 900u;

    s_app.sp0 = REG32(CONV_BASE, CONV_REG_VMEAS);     /* start from the present output */

    if (motion_node_init(&cfg) != 0)
        for (;;) { }
    platform_connect_sync_irq(motion_node_sync_isr);
    xTaskCreate(supervisor_task, "superv", 256, 0, 1, 0);
    vTaskStartScheduler();
}

/* motion_node_start() must run from a task (it waits on STATUS); a typical
 * place is the fieldbus state machine's transition to Operational. */
