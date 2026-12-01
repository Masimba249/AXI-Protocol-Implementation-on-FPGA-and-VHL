/* ---------------------------------------------------------------------------
 * cia402.c -- CiA 402 drive state machine (see cia402.h).
 * Transition numbers in comments follow IEC 61800-7-201 / CiA 402 part 2.
 * ------------------------------------------------------------------------- */
#include "cia402.h"

/* controlword commands (bits 0..3 and 7) */
static int cmd_disable_voltage(uint16_t cw) { return (cw & 0x0002u) == 0u; }
static int cmd_quick_stop(uint16_t cw)      { return (cw & 0x0006u) == 0x0002u; }
static int cmd_shutdown(uint16_t cw)        { return (cw & 0x0007u) == 0x0006u; }
static int cmd_switch_on(uint16_t cw)       { return (cw & 0x000Fu) == 0x0007u; }
static int cmd_enable_op(uint16_t cw)       { return (cw & 0x000Fu) == 0x000Fu; }

void cia402_init(cia402_t *s)
{
    s->state = CIA402_NOT_READY;
    s->prev_cw = 0;
    s->fault_reset_req = 0;
}

int cia402_power_on(const cia402_t *s)
{
    return s->state == CIA402_OPERATION_ENABLED || s->state == CIA402_QUICK_STOP_ACTIVE;
}

uint16_t cia402_step(cia402_t *s, uint16_t cw, int drive_fault, int standstill, int target_reached)
{
    int reset_edge = (cw & CIA402_CW_FAULT_RESET) && !(s->prev_cw & CIA402_CW_FAULT_RESET);
    uint16_t sw;

    s->fault_reset_req = 0;
    s->prev_cw = cw;

    /* 13: a fault in any state except FAULT itself. Entering the fault
     * reaction ends this cycle's processing, so the master sees the
     * FAULT_REACTION_ACTIVE statusword for at least one cycle. */
    if (drive_fault && s->state != CIA402_FAULT && s->state != CIA402_FAULT_REACTION_ACTIVE)
        s->state = CIA402_FAULT_REACTION_ACTIVE;
    else switch (s->state) {
    case CIA402_NOT_READY:                                 /* 1: self-test done */
        s->state = CIA402_SWITCH_ON_DISABLED;
        break;
    case CIA402_SWITCH_ON_DISABLED:
        if (cmd_shutdown(cw)) s->state = CIA402_READY_TO_SWITCH_ON;               /* 2 */
        break;
    case CIA402_READY_TO_SWITCH_ON:
        if (cmd_disable_voltage(cw) || cmd_quick_stop(cw)) s->state = CIA402_SWITCH_ON_DISABLED; /* 7 */
        else if (cmd_switch_on(cw) || cmd_enable_op(cw))  s->state = CIA402_SWITCHED_ON;        /* 3 */
        break;
    case CIA402_SWITCHED_ON:
        if (cmd_disable_voltage(cw) || cmd_quick_stop(cw)) s->state = CIA402_SWITCH_ON_DISABLED; /* 10 */
        else if (cmd_shutdown(cw))                         s->state = CIA402_READY_TO_SWITCH_ON; /* 6 */
        else if (cmd_enable_op(cw))                        s->state = CIA402_OPERATION_ENABLED;  /* 4 */
        break;
    case CIA402_OPERATION_ENABLED:
        if (cmd_disable_voltage(cw))  s->state = CIA402_SWITCH_ON_DISABLED;      /* 9 */
        else if (cmd_quick_stop(cw))  s->state = CIA402_QUICK_STOP_ACTIVE;       /* 11 */
        else if (cmd_shutdown(cw))    s->state = CIA402_READY_TO_SWITCH_ON;      /* 8 */
        else if (cmd_switch_on(cw))   s->state = CIA402_SWITCHED_ON;             /* 5 */
        break;
    case CIA402_QUICK_STOP_ACTIVE:
        if (cmd_disable_voltage(cw) || standstill) s->state = CIA402_SWITCH_ON_DISABLED; /* 12 */
        break;
    case CIA402_FAULT_REACTION_ACTIVE:
        /* the FPGA has already switched the bridge off -- reaction complete */
        s->state = CIA402_FAULT;                                                  /* 14 */
        break;
    case CIA402_FAULT:
        if (reset_edge) {                                                         /* 15 */
            s->fault_reset_req = 1;               /* caller clears the hardware faults */
            if (!drive_fault) s->state = CIA402_SWITCH_ON_DISABLED;
        }
        break;
    }

    switch (s->state) {
    case CIA402_NOT_READY:             sw = 0x0000u; break;
    case CIA402_SWITCH_ON_DISABLED:    sw = CIA402_SW_SWITCH_ON_DISABLED; break;
    case CIA402_READY_TO_SWITCH_ON:    sw = CIA402_SW_QUICK_STOP | CIA402_SW_READY_TO_SWITCH_ON; break;
    case CIA402_SWITCHED_ON:           sw = CIA402_SW_QUICK_STOP | CIA402_SW_SWITCHED_ON |
                                            CIA402_SW_READY_TO_SWITCH_ON | CIA402_SW_VOLTAGE_ENABLED; break;
    case CIA402_OPERATION_ENABLED:     sw = CIA402_SW_QUICK_STOP | CIA402_SW_OPERATION_ENABLED |
                                            CIA402_SW_SWITCHED_ON | CIA402_SW_READY_TO_SWITCH_ON |
                                            CIA402_SW_VOLTAGE_ENABLED | CIA402_SW_FOLLOWING_CMD; break;
    case CIA402_QUICK_STOP_ACTIVE:     sw = CIA402_SW_OPERATION_ENABLED | CIA402_SW_SWITCHED_ON |
                                            CIA402_SW_READY_TO_SWITCH_ON | CIA402_SW_VOLTAGE_ENABLED; break;
    case CIA402_FAULT_REACTION_ACTIVE: sw = CIA402_SW_FAULT | CIA402_SW_OPERATION_ENABLED |
                                            CIA402_SW_SWITCHED_ON | CIA402_SW_READY_TO_SWITCH_ON; break;
    default:                           sw = CIA402_SW_FAULT; break;
    }
    if (target_reached) sw |= CIA402_SW_TARGET_REACHED;
    return (uint16_t)(sw | CIA402_SW_REMOTE);
}

const char *cia402_name(cia402_state_t st)
{
    static const char *const n[] = { "NOT_READY", "SWITCH_ON_DISABLED", "READY_TO_SWITCH_ON",
        "SWITCHED_ON", "OPERATION_ENABLED", "QUICK_STOP_ACTIVE", "FAULT_REACTION_ACTIVE", "FAULT" };
    return (unsigned)st < 8u ? n[st] : "?";
}
