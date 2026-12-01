/* ---------------------------------------------------------------------------
 * cia402.h -- CiA 402 (IEC 61800-7-201) drive state machine.
 *
 * Pure function of (controlword, drive fault, standstill) per cycle, so it
 * can run inside the SYNC0 motion task and be tested on a host.
 *
 *   NOT_READY -> SWITCH_ON_DISABLED <-> READY_TO_SWITCH_ON <-> SWITCHED_ON
 *                                                              <-> OPERATION_ENABLED
 *   OPERATION_ENABLED --quick stop--> QUICK_STOP_ACTIVE --standstill--> SWITCH_ON_DISABLED
 *   any --fault--> FAULT_REACTION_ACTIVE --> FAULT --fault reset (bit 7 rising)--> SWITCH_ON_DISABLED
 * ------------------------------------------------------------------------- */
#ifndef CIA402_H
#define CIA402_H

#include <stdint.h>

typedef enum {
    CIA402_NOT_READY = 0,
    CIA402_SWITCH_ON_DISABLED,
    CIA402_READY_TO_SWITCH_ON,
    CIA402_SWITCHED_ON,
    CIA402_OPERATION_ENABLED,
    CIA402_QUICK_STOP_ACTIVE,
    CIA402_FAULT_REACTION_ACTIVE,
    CIA402_FAULT
} cia402_state_t;

/* statusword bits */
#define CIA402_SW_READY_TO_SWITCH_ON  (1u << 0)
#define CIA402_SW_SWITCHED_ON         (1u << 1)
#define CIA402_SW_OPERATION_ENABLED   (1u << 2)
#define CIA402_SW_FAULT               (1u << 3)
#define CIA402_SW_VOLTAGE_ENABLED     (1u << 4)
#define CIA402_SW_QUICK_STOP          (1u << 5)   /* 0 = quick stop active */
#define CIA402_SW_SWITCH_ON_DISABLED  (1u << 6)
#define CIA402_SW_REMOTE              (1u << 9)
#define CIA402_SW_TARGET_REACHED      (1u << 10)
#define CIA402_SW_FOLLOWING_CMD       (1u << 12)  /* CSx: drive follows the command value */

/* controlword bits */
#define CIA402_CW_FAULT_RESET         (1u << 7)

typedef struct {
    cia402_state_t state;
    uint16_t       prev_cw;
    uint8_t        fault_reset_req;   /* 1 for the cycle a fault reset was accepted */
} cia402_t;

void     cia402_init(cia402_t *s);

/* One cycle. drive_fault: any latched drive / sync fault. standstill: motor
 * at rest (ends a quick stop). target_reached: mode-specific bit 10.
 * Returns the statusword for this cycle. */
uint16_t cia402_step(cia402_t *s, uint16_t controlword, int drive_fault,
                     int standstill, int target_reached);

/* Power stage may switch (OPERATION_ENABLED or decelerating in QUICK_STOP). */
int      cia402_power_on(const cia402_t *s);

const char *cia402_name(cia402_state_t st);

#endif /* CIA402_H */
