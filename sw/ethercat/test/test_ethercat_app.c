/* ---------------------------------------------------------------------------
 * test_ethercat_app.c -- end-to-end host test of the EtherCAT drive firmware:
 * SOES + lan9252_hal + CiA 402 object dictionary + cia402 + ethercat_app,
 * against the LAN9252 register model, with plain arrays standing in for the
 * FPGA's sync-unit and FOC-drive registers.
 *
 * Plays the master: brings the slave to OP, then each "SYNC0 cycle" writes
 * an RxPDO into process RAM, runs ethercat_app_cycle, and checks both the
 * setpoints handed to the sync unit and the TxPDO the master reads back.
 * ------------------------------------------------------------------------- */
#include <stdio.h>
#include <string.h>
#include "ecat_slv.h"
#include "utypes.h"
#include "../ethercat_app.h"
#include "../cia402.h"
#include "sync_unit_regs.h"
#include "foc_drive_regs.h"
#include "fake_lan9252.h"

static uint32_t sync_regs[64], foc_regs[64];
static int sync_clear_requests;
void motion_node_request_sync_fault_clear(void) { sync_clear_requests++; }

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void put16(uint16_t a, uint16_t v) { fake_mem[a] = (uint8_t)v; fake_mem[a + 1] = (uint8_t)(v >> 8); }
static uint16_t get16(uint16_t a) { return (uint16_t)(fake_mem[a] | (fake_mem[a + 1] << 8)); }
static void put32(uint16_t a, uint32_t v) { put16(a, (uint16_t)v); put16((uint16_t)(a + 2), (uint16_t)(v >> 16)); }
static uint32_t get32(uint16_t a) { return get16(a) | ((uint32_t)get16((uint16_t)(a + 2)) << 16); }

static void sm(int n, uint16_t start, uint16_t len, uint8_t ctrl)
{
    uint16_t b = (uint16_t)(0x0800 + 8 * n);
    put16(b, start); put16((uint16_t)(b + 2), len);
    fake_mem[b + 4] = ctrl; fake_mem[b + 5] = 0; fake_mem[b + 6] = 1; fake_mem[b + 7] = 0;
}

static int request_state(uint8_t st)
{
    int i;
    put16(0x0120, st);
    fake_mem[0x0220] |= 0x01;
    for (i = 0; i < 50; i++) {
        ecat_slv();
        if ((fake_mem[0x0130] & 0x0F) == st) return 1;
    }
    return 0;
}

/* one SYNC0 cycle as seen by the drive */
static motion_setpoint_t sp;
static int32_t pos = 1000, vel = 0;
static uint32_t foc_st = 0, sync_st = 0;

static uint16_t cycle(uint16_t cw, int8_t mode, int32_t tpos, int32_t tvel, int16_t ttq, int32_t voff, int16_t toff)
{
    motion_feedback_t fb;
    put16(0x1100, cw); put32(0x1102, (uint32_t)tpos); put32(0x1106, (uint32_t)tvel);
    put16(0x110A, (uint16_t)ttq); fake_mem[0x110C] = (uint8_t)mode;
    put32(0x110D, (uint32_t)voff); put16(0x1111, (uint16_t)toff);
    fake_mem[0x0221] |= 0x04;                               /* SM2 event: new RxPDO */
    memset(&fb, 0, sizeof fb);
    fb.fb[0] = (uint32_t)pos; fb.fb[1] = (uint32_t)vel; fb.fb[2] = (uint32_t)-25; fb.fb[3] = foc_st;
    fb.sync_status = sync_st;
    ethercat_app_cycle(&fb, &sp, 0);
    return get16(0x1180);                                    /* statusword as the master reads it */
}

#define SW_STATE(sw) ((sw) & 0x006Fu)

int main(void)
{
    ethercat_app_cfg_t cfg;
    uint16_t sw;

    memset(&cfg, 0, sizeof cfg);
    cfg.sync_base = (uintptr_t)sync_regs; cfg.foc_base = (uintptr_t)foc_regs;
    cfg.watchdog_cycles = 100; cfg.period = 5000; cfg.deadtime = 50; cfg.dt_comp = 25;
    cfg.kp_i = 8360; cfg.ki_i = 418; cfg.kp_v = 19660; cfg.ki_v = 123; cfg.kp_p = 150; cfg.bemf_k = 16364; cfg.vel_spw = 3072;
    cfg.iq_limit = 320; cfg.vel_limit = 120; cfg.v_limit = 1000; cfg.oc_limit = 1600;
    cfg.elec_scale = 4096; cfg.enc_offset = 12345; cfg.i_offset_a = 2055; cfg.i_offset_b = 2043;

    fake_lan9252_reset();
    fake_mem[0x0110] = 0x01;
    ethercat_app_init(&cfg);
    CHECK(foc_regs[FOC_REG_CTRL / 4] == (FOC_CTRL_EN | FOC_CTRL_SRC), "drive CTRL after init = 0x%x", foc_regs[FOC_REG_CTRL / 4]);
    CHECK(foc_regs[FOC_REG_KP_I / 4] == 8360 && foc_regs[FOC_REG_ENC_OFFSET / 4] == 12345 &&
          foc_regs[FOC_REG_DT_COMP / 4] == 25 && foc_regs[FOC_REG_POS_FF / 4] == 0 &&
          foc_regs[FOC_REG_VEL_SPW / 4] == 3072, "drive tuning written");

    sm(0, 0x1000, 128, 0x26); sm(1, 0x1080, 128, 0x22);
    CHECK(request_state(ESCpreop), "PREOP");
    sm(2, 0x1100, 19, 0x24);  sm(3, 0x1180, 15, 0x20);
    CHECK(request_state(ESCsafeop), "SAFEOP");
    CHECK(request_state(ESCop), "OP (AL status 0x%02x code 0x%04x)", fake_mem[0x0130], get16(0x0134));

    /* --- CiA 402 power-up sequence ------------------------------------ */
    sw = cycle(0x0000, 8, 0, 0, 0, 0, 0);
    CHECK(SW_STATE(sw) == 0x40, "SWITCH_ON_DISABLED statusword 0x%04x", sw);
    CHECK(sp.sp[3] == FOC_MODE_OFF && sp.sp[0] == 1000, "disabled: MODE_OFF, target tracks actual (%u)", sp.sp[0]);
    CHECK((int32_t)get32(0x1182) == 1000 && (int16_t)get16(0x118A) == -25, "TxPDO actual position / torque");
    sw = cycle(0x0006, 8, 1000, 0, 0, 0, 0);  CHECK(SW_STATE(sw) == 0x21, "READY_TO_SWITCH_ON 0x%04x", sw);
    sw = cycle(0x0007, 8, 1000, 0, 0, 0, 0);  CHECK(SW_STATE(sw) == 0x23, "SWITCHED_ON 0x%04x", sw);
    CHECK(sp.sp[3] == FOC_MODE_OFF, "bridge still off in SWITCHED_ON");
    sw = cycle(0x000F, 8, 1500, 0, 0, 12, -3);
    CHECK(SW_STATE(sw) == 0x27, "OPERATION_ENABLED 0x%04x", sw);
    CHECK(sp.sp[3] == FOC_MODE_CSP && (int32_t)sp.sp[0] == 1500 && (int32_t)sp.sp[1] == 12 && (int32_t)sp.sp[2] == -3,
          "CSP setpoints: mode %u pos %d voff %d toff %d", sp.sp[3], (int)sp.sp[0], (int)sp.sp[1], (int)sp.sp[2]);
    CHECK(fake_mem[0x118C] == 8, "mode display = 8 (CSP)");

    /* --- CSV and CST ------------------------------------------------- */
    cycle(0x000F, 9, 0, 40, 0, 5, 2);
    CHECK(sp.sp[3] == FOC_MODE_CSV && (int32_t)sp.sp[1] == 45 && (int32_t)sp.sp[2] == 2, "CSV: velocity = target + offset");
    cycle(0x000F, 10, 0, 0, 70, 0, 5);
    CHECK(sp.sp[3] == FOC_MODE_CST && (int32_t)sp.sp[2] == 75, "CST: torque = target + offset");
    cycle(0x000F, 3, 0, 0, 0, 0, 0);
    CHECK(sp.sp[3] == FOC_MODE_OFF && get16(0x118D) == ECAT_ERR_MODE, "unsupported mode 3: bridge off, error 0x6320");

    /* --- SDO parameter reaches the drive ------------------------------ */
    Obj.FollowingErrorWindow = 500;
    cycle(0x000F, 8, 1000, 0, 0, 0, 0);
    CHECK(foc_regs[FOC_REG_FOLLOW_LIMIT / 4] == 500, "0x6065 -> FOLLOW_LIMIT (%u)", foc_regs[FOC_REG_FOLLOW_LIMIT / 4]);

    /* --- drive fault ------------------------------------------------- */
    foc_st = FOC_ST_OC;
    sw = cycle(0x000F, 8, 1000, 0, 0, 0, 0);
    CHECK(SW_STATE(sw) == 0x0F && sp.sp[3] == FOC_MODE_OFF, "over-current: FAULT_REACTION_ACTIVE, bridge off");
    sw = cycle(0x000F, 8, 1000, 0, 0, 0, 0);
    CHECK(SW_STATE(sw) == 0x08 && get16(0x118D) == ECAT_ERR_OVERCURRENT, "FAULT, error 0x%04x", get16(0x118D));
    foc_regs[FOC_REG_CTRL / 4] = 0;
    sw = cycle(0x0080, 8, 1000, 0, 0, 0, 0);
    CHECK(foc_regs[FOC_REG_CTRL / 4] == (FOC_CTRL_EN | FOC_CTRL_SRC | FOC_CTRL_FAULT_CLR), "fault reset -> drive FAULT_CLR");
    CHECK(SW_STATE(sw) == 0x08, "still FAULT while the drive fault persists");
    foc_st = 0;
    cycle(0x0000, 8, 1000, 0, 0, 0, 0);
    sw = cycle(0x0080, 8, 1000, 0, 0, 0, 0);
    CHECK(SW_STATE(sw) == 0x40 && get16(0x118D) == 0, "fault cleared: SWITCH_ON_DISABLED, error 0");

    /* --- sync fault (RTOS late / SYNC0 lost) -------------------------- */
    cycle(0x0006, 8, 1000, 0, 0, 0, 0); cycle(0x0007, 8, 1000, 0, 0, 0, 0); cycle(0x000F, 8, 1000, 0, 0, 0, 0);
    sync_st = SYNC_ST_SP_FAULT;
    cycle(0x000F, 8, 1000, 0, 0, 0, 0); sw = cycle(0x000F, 8, 1000, 0, 0, 0, 0);
    CHECK(SW_STATE(sw) == 0x08 && get16(0x118D) == ECAT_ERR_SYNC, "sync fault -> FAULT, error 0x8700");
    cycle(0x0000, 8, 1000, 0, 0, 0, 0); cycle(0x0080, 8, 1000, 0, 0, 0, 0);
    CHECK(sync_clear_requests == 1, "fault reset clears the sync unit (%d)", sync_clear_requests);
    sync_st = 0;
    cycle(0x0000, 8, 1000, 0, 0, 0, 0); sw = cycle(0x0080, 8, 1000, 0, 0, 0, 0);
    CHECK(SW_STATE(sw) == 0x40, "recovered from sync fault");

    /* --- quick stop --------------------------------------------------- */
    cycle(0x0006, 9, 0, 0, 0, 0, 0); cycle(0x0007, 9, 0, 0, 0, 0, 0); cycle(0x000F, 9, 0, 60, 0, 0, 0);
    vel = 55;
    sw = cycle(0x000B, 9, 0, 60, 0, 0, 0);
    CHECK(SW_STATE(sw) == 0x07 && sp.sp[3] == FOC_MODE_CSV && sp.sp[1] == 0, "QUICK_STOP: zero-velocity hold while moving");
    vel = 0;
    sw = cycle(0x000B, 9, 0, 60, 0, 0, 0);
    CHECK(SW_STATE(sw) == 0x40 && sp.sp[3] == FOC_MODE_OFF, "standstill ends quick stop, bridge off");

    CHECK(fake_errors == 0, "LAN9252 model saw %u protocol errors", fake_errors);

    printf("EtherCAT drive application: %d checks, %u SPI transfers\n", checks, fake_transfers);
    if (fails == 0) printf("PASS: master-side behaviour of the CiA 402 drive is correct\n");
    else            printf("FAIL: %d of %d checks failed\n", fails, checks);
    return fails ? 1 : 0;
}
