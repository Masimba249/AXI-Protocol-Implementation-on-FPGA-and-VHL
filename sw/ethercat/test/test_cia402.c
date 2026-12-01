/* ---------------------------------------------------------------------------
 * test_cia402.c -- host test of the CiA 402 state machine: every standard
 * transition used by the cyclic synchronous modes, the statusword pattern
 * of every state (bits 0-3, 5, 6 per IEC 61800-7-201), fault handling with
 * fault-reset edge detection, and quick stop.
 * ------------------------------------------------------------------------- */
#include <stdio.h>
#include "../cia402.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* state-defining statusword bits: 0,1,2,3,5,6 */
#define SW_STATE(sw) ((sw) & 0x006Fu)

static uint16_t step(cia402_t *s, uint16_t cw, int fault, int still)
{
    return cia402_step(s, cw, fault, still, 0);
}

static void expect(cia402_t *s, uint16_t sw, cia402_state_t st, uint16_t pattern, const char *what)
{
    CHECK(s->state == st, "%s: state %s, expected %s", what, cia402_name(s->state), cia402_name(st));
    CHECK(SW_STATE(sw) == pattern, "%s: statusword 0x%04x, expected pattern 0x%04x", what, sw, pattern);
    CHECK(sw & (1u << 9), "%s: remote bit not set", what);
}

int main(void)
{
    cia402_t s;
    uint16_t sw;

    cia402_init(&s);
    sw = step(&s, 0x0000, 0, 1);  expect(&s, sw, CIA402_SWITCH_ON_DISABLED, 0x0040, "power-up");
    sw = step(&s, 0x000F, 0, 1);  expect(&s, sw, CIA402_SWITCH_ON_DISABLED, 0x0040, "enable from SOD ignored");
    sw = step(&s, 0x0006, 0, 1);  expect(&s, sw, CIA402_READY_TO_SWITCH_ON, 0x0021, "2 shutdown");
    sw = step(&s, 0x0007, 0, 1);  expect(&s, sw, CIA402_SWITCHED_ON,        0x0023, "3 switch on");
    CHECK(!cia402_power_on(&s), "no power in SWITCHED_ON");
    sw = step(&s, 0x000F, 0, 1);  expect(&s, sw, CIA402_OPERATION_ENABLED,  0x0027, "4 enable operation");
    CHECK(cia402_power_on(&s), "power in OPERATION_ENABLED");
    CHECK(sw & (1u << 12), "CSx bit 12 set in OPERATION_ENABLED");
    sw = step(&s, 0x0007, 0, 0);  expect(&s, sw, CIA402_SWITCHED_ON,        0x0023, "5 disable operation");
    sw = step(&s, 0x0006, 0, 0);  expect(&s, sw, CIA402_READY_TO_SWITCH_ON, 0x0021, "6 shutdown");
    sw = step(&s, 0x000F, 0, 0);  expect(&s, sw, CIA402_SWITCHED_ON,        0x0023, "3 (enable from RTSO goes via SO)");
    sw = step(&s, 0x000F, 0, 0);  expect(&s, sw, CIA402_OPERATION_ENABLED,  0x0027, "4 again");
    sw = step(&s, 0x0006, 0, 0);  expect(&s, sw, CIA402_READY_TO_SWITCH_ON, 0x0021, "8 shutdown from OE");
    sw = step(&s, 0x0000, 0, 0);  expect(&s, sw, CIA402_SWITCH_ON_DISABLED, 0x0040, "7 disable voltage");

    /* 9: disable voltage straight from OPERATION_ENABLED */
    step(&s, 0x0006, 0, 0); step(&s, 0x0007, 0, 0); step(&s, 0x000F, 0, 0);
    sw = step(&s, 0x0000, 0, 0);  expect(&s, sw, CIA402_SWITCH_ON_DISABLED, 0x0040, "9 disable voltage from OE");

    /* 11 / 12: quick stop, ends at standstill */
    step(&s, 0x0006, 0, 0); step(&s, 0x0007, 0, 0); step(&s, 0x000F, 0, 0);
    sw = step(&s, 0x000B, 0, 0);  expect(&s, sw, CIA402_QUICK_STOP_ACTIVE,  0x0007, "11 quick stop");
    CHECK(cia402_power_on(&s), "power kept while decelerating in quick stop");
    sw = step(&s, 0x000B, 0, 0);  expect(&s, sw, CIA402_QUICK_STOP_ACTIVE,  0x0007, "quick stop held while moving");
    sw = step(&s, 0x000B, 0, 1);  expect(&s, sw, CIA402_SWITCH_ON_DISABLED, 0x0040, "12 standstill ends quick stop");

    /* 10: quick stop from SWITCHED_ON */
    step(&s, 0x0006, 0, 0); step(&s, 0x0007, 0, 0);
    sw = step(&s, 0x0002, 0, 0);  expect(&s, sw, CIA402_SWITCH_ON_DISABLED, 0x0040, "10 quick stop from SO");

    /* 13 / 14 / 15: fault while running */
    step(&s, 0x0006, 0, 0); step(&s, 0x0007, 0, 0); step(&s, 0x000F, 0, 0);
    sw = step(&s, 0x000F, 1, 0);  expect(&s, sw, CIA402_FAULT_REACTION_ACTIVE, 0x000F, "13 fault");
    sw = step(&s, 0x000F, 1, 0);  expect(&s, sw, CIA402_FAULT,              0x0008, "14 fault reaction done");
    CHECK(!cia402_power_on(&s), "no power in FAULT");
    sw = step(&s, 0x0080, 1, 0);  expect(&s, sw, CIA402_FAULT,              0x0008, "reset while fault persists");
    CHECK(s.fault_reset_req == 1, "fault reset forwarded to the hardware");
    sw = step(&s, 0x0080, 0, 0);  expect(&s, sw, CIA402_FAULT,              0x0008, "reset bit held high: no edge");
    CHECK(s.fault_reset_req == 0, "no second reset without an edge");
    sw = step(&s, 0x0000, 0, 0);  expect(&s, sw, CIA402_FAULT,              0x0008, "reset bit low");
    sw = step(&s, 0x0080, 0, 0);  expect(&s, sw, CIA402_SWITCH_ON_DISABLED, 0x0040, "15 fault reset edge");
    sw = step(&s, 0x0006, 0, 0);  expect(&s, sw, CIA402_READY_TO_SWITCH_ON, 0x0021, "back in service");

    /* fault in SWITCH_ON_DISABLED also latches */
    sw = step(&s, 0x0000, 1, 0);  expect(&s, sw, CIA402_FAULT_REACTION_ACTIVE, 0x000F, "13 from SOD");

    CHECK(cia402_step(&s, 0, 1, 0, 1) & (1u << 10), "target reached passed through");

    printf("CiA 402 state machine: %d checks\n", checks);
    if (fails == 0) printf("PASS: all CiA 402 transitions and statusword patterns correct\n");
    else            printf("FAIL: %d of %d checks failed\n", fails, checks);
    return fails ? 1 : 0;
}
