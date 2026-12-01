/* ---------------------------------------------------------------------------
 * ethercat_main_zynq.c -- FreeRTOS entry point of the Zynq motion node
 * (Zybo Z7, vivado/zybo_motion_bd.tcl).
 *
 * Tasks
 *   motion   (configMAX_PRIORITIES-1): woken by the sync-unit IRQ every
 *            SYNC0 cycle, runs ethercat_app_cycle (PDO in, CiA 402, setpoints,
 *            PDO out). Created by motion_node_init.
 *   ecat     (priority 2): EtherCAT state machine + mailboxes, every 1 ms.
 *   superv   (priority 1): deadline margin from the hardware's COMMIT_LAT_MAX.
 *
 * NOT YET BUILT: needs a Vitis FreeRTOS BSP for the exported .xsa. The GIC
 * hookup uses the Xilinx Cortex-A9 FreeRTOS port (xPortInstallInterruptHandler,
 * vPortEnableInterrupt, xInterruptController) -- check these names against
 * the port shipped with your Vitis version.
 * ------------------------------------------------------------------------- */
#include "FreeRTOS.h"
#include "task.h"
#include "xscugic.h"
#include "ethercat_app.h"
#include "motion_node.h"
#include "sync_unit_regs.h"

/* PL addresses assigned in vivado/zybo_motion_bd.tcl */
#define SYNC_BASE      0x43C00000u
#define FOC_BASE       0x43C10000u
#define SYNC_IRQ_ID    61u            /* IRQ_F2P[0] on Zynq-7000 */
#define CLK_HZ         100000000u
#define CYCLE_US       250u           /* must match the master's DC SYNC0 cycle */

extern XScuGic xInterruptController;  /* owned by the FreeRTOS Zynq port */
extern int     lan9252_port_init(void);

void platform_connect_sync_irq(void (*isr)(void *))
{
    /* level-high, the most urgent priority still allowed to call FreeRTOS APIs */
    XScuGic_SetPriorityTriggerType(&xInterruptController, SYNC_IRQ_ID,
                                   configMAX_API_CALL_INTERRUPT_PRIORITY << portPRIORITY_SHIFT, 0x1);
    xPortInstallInterruptHandler(SYNC_IRQ_ID, (XInterruptHandler)isr, NULL);
    vPortEnableInterrupt(SYNC_IRQ_ID);
}

static void ecat_task(void *arg)
{
    (void)arg;
    for (;;) {
        ethercat_app_background();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

static void superv_task(void *arg)
{
    motion_node_stats_t st;
    const uint32_t cycle_clk = CLK_HZ / 1000000u * CYCLE_US;
    (void)arg;
    for (;;) {
        motion_node_get_stats(&st);
        if (st.commit_lat_max > cycle_clk - cycle_clk / 5u) {
            /* < 20 % of the cycle left: report through a diagnosis object / LED */
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void start_task(void *arg)
{
    (void)arg;
    /* motion_node_start waits for SYNC0, which the master only enables
     * after it has configured DC (PREOP -> SAFEOP); retry until then. */
    while (motion_node_start() != 0)
        vTaskDelay(pdMS_TO_TICKS(10));
    vTaskDelete(NULL);
}

int main(void)
{
    /* Drive tuning: the values verified in tb/tb_foc_drive.v for the
     * simulated motor. Re-derive them for your motor (README section 10). */
    static const ethercat_app_cfg_t app = {
        .sync_base = SYNC_BASE, .foc_base = FOC_BASE, .watchdog_cycles = 40,
        .period = 5000, .deadtime = 50, .dt_comp = 25,
        .kp_i = 8360, .ki_i = 418, .kp_v = 19660, .ki_v = 123, .kp_p = 150, .bemf_k = 16364,
        .vel_spw = 3072,
        .iq_limit = 320, .vel_limit = 120, .v_limit = 1000, .oc_limit = 1600,
        .elec_scale = 4096, .enc_offset = 0,            /* run ALIGN first (README 10.4) */
        .i_offset_a = 2048, .i_offset_b = 2048,         /* calibrate (README 10.4) */
    };
    static const motion_node_cfg_t node = {
        .sync_base = SYNC_BASE, .conv_base = 0u,
        .cycle_clk = CLK_HZ / 1000000u * CYCLE_US, .capture_shift = 200u,
        .late_limit = 3u, .pll_trim_max = 160u,
        .pll_trim_step = 32u,                         /* 20 kHz carrier: lock in a few cycles */
        .task_priority = configMAX_PRIORITIES - 1, .task_stack_words = 1024u,
        .compute = ethercat_app_cycle, .on_fault = NULL, .ctx = NULL,
    };

    if (lan9252_port_init() != 0)
        for (;;) { }
    ethercat_app_init(&app);                          /* drive registers + SOES */
    if (motion_node_init(&node) != 0)
        for (;;) { }
    platform_connect_sync_irq(motion_node_sync_isr);

    xTaskCreate(ecat_task,   "ecat",   1024, NULL, 2, NULL);
    xTaskCreate(superv_task, "superv", 256,  NULL, 1, NULL);
    xTaskCreate(start_task,  "start",  256,  NULL, 1, NULL);
    vTaskStartScheduler();
    for (;;) { }
}
