/* ---------------------------------------------------------------------------
 * test_stack_smoke.c -- the real SOES stack + this project's LAN9252 HAL and
 * CiA 402 object dictionary, run against the LAN9252 register model, driven
 * the way an EtherCAT master would drive the ESC:
 *
 *   1. ecat_slv_init: HAL init, ESC start-up, object dictionary defaults
 *   2. master configures SM0/SM1 (mailboxes) and requests PREOP
 *   3. master configures SM2/SM3 with the PDO sizes it derived from the
 *      ESI file (19 / 15 bytes) and requests SAFEOP -- SOES accepts only if
 *      the sizes computed from our 0x1600 / 0x1A00 mappings agree
 *   4. TxPDO: drive values in Obj are packed into process RAM in mapping order
 *   5. RxPDO: bytes written by the "master" are unpacked into Obj; OP request
 *
 * This exercises integration, not EtherCAT timing; a real master on real
 * hardware is still the final test.
 * ------------------------------------------------------------------------- */
#include <stdio.h>
#include <string.h>
#include "ecat_slv.h"
#include "utypes.h"
#include "fake_lan9252.h"

_Objects Obj;
void cb_get_inputs(void)  { }
void cb_set_outputs(void) { }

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

/* master writes AL control; the ESC raises the AL-control event */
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

int main(void)
{
    static esc_cfg_t config = { .watchdog_cnt = 1000 };
    fake_lan9252_reset();
    fake_mem[0x0110] = 0x01;                       /* DL status: PDI operational */

    ecat_slv_init(&config);
    CHECK((fake_mem[0x0130] & 0x0F) == ESCinit, "AL status after init = 0x%02x (want INIT)", fake_mem[0x0130]);
    CHECK(Obj.FollowingErrorWindow == 1000, "OD default 0x6065 = %u (want 1000)", (unsigned)Obj.FollowingErrorWindow);

    /* INIT -> PREOP */
    sm(0, 0x1000, 128, 0x26);
    sm(1, 0x1080, 128, 0x22);
    CHECK(request_state(ESCpreop), "PREOP reached (AL status 0x%02x, code 0x%04x)", fake_mem[0x0130], get16(0x0134));

    /* PREOP -> SAFEOP with the PDO sizes a master derives from the ESI */
    sm(2, 0x1100, 19, 0x24);
    sm(3, 0x1180, 15, 0x20);
    CHECK(request_state(ESCsafeop), "SAFEOP reached (AL status 0x%02x, code 0x%04x)", fake_mem[0x0130], get16(0x0134));
    CHECK(ESCvar.ESC_SM2_sml == 19 && ESCvar.ESC_SM3_sml == 15,
          "PDO sizes from the OD: Rx %u / Tx %u bytes (want 19 / 15)", ESCvar.ESC_SM2_sml, ESCvar.ESC_SM3_sml);

    /* TxPDO packing: 6041 6064 606C 6077 6061 603F */
    Obj.Statusword = 0x0237; Obj.PositionActual = -123456; Obj.VelocityActual = 789;
    Obj.TorqueActual = -42;  Obj.ModesOfOperationDisplay = 8; Obj.ErrorCode = 0x2310;
    DIG_process(DIG_PROCESS_INPUTS_FLAG);
    CHECK(get16(0x1180) == 0x0237, "TxPDO statusword 0x%04x", get16(0x1180));
    CHECK((int32_t)get32(0x1182) == -123456, "TxPDO position actual %d", (int)(int32_t)get32(0x1182));
    CHECK((int32_t)get32(0x1186) == 789, "TxPDO velocity actual %d", (int)(int32_t)get32(0x1186));
    CHECK((int16_t)get16(0x118A) == -42, "TxPDO torque actual %d", (int16_t)get16(0x118A));
    CHECK(fake_mem[0x118C] == 8, "TxPDO mode display %u", fake_mem[0x118C]);
    CHECK(get16(0x118D) == 0x2310, "TxPDO error code 0x%04x", get16(0x118D));

    /* RxPDO from the master, then OP */
    put16(0x1100, 0x000F); put32(0x1102, 0x00ABCDEFu); put32(0x1106, (uint32_t)-55);
    put16(0x110A, 77); fake_mem[0x110C] = 8; put32(0x110D, 1234u); put16(0x1111, (uint16_t)-9);
    fake_mem[0x0221] |= 0x04;                      /* AL event SM2 (bit 10) */
    CHECK(request_state(ESCop), "OP reached (AL status 0x%02x, code 0x%04x)", fake_mem[0x0130], get16(0x0134));
    fake_mem[0x0221] |= 0x04;
    DIG_process(DIG_PROCESS_OUTPUTS_FLAG);
    CHECK(Obj.Controlword == 0x000F, "RxPDO controlword 0x%04x", Obj.Controlword);
    CHECK(Obj.TargetPosition == 0x00ABCDEF, "RxPDO target position 0x%08x", (unsigned)Obj.TargetPosition);
    CHECK(Obj.TargetVelocity == -55, "RxPDO target velocity %d", (int)Obj.TargetVelocity);
    CHECK(Obj.TargetTorque == 77, "RxPDO target torque %d", Obj.TargetTorque);
    CHECK(Obj.ModesOfOperation == 8, "RxPDO mode %d", Obj.ModesOfOperation);
    CHECK(Obj.VelocityOffset == 1234, "RxPDO velocity offset %d", (int)Obj.VelocityOffset);
    CHECK(Obj.TorqueOffset == -9, "RxPDO torque offset %d", Obj.TorqueOffset);

    CHECK(fake_errors == 0, "LAN9252 model saw %u protocol errors", fake_errors);

    printf("SOES + LAN9252 HAL + CiA 402 OD: %d checks, %u SPI transfers\n", checks, fake_transfers);
    if (fails == 0) printf("PASS: stack reaches OP and moves PDOs in mapping order\n");
    else            printf("FAIL: %d of %d checks failed\n", fails, checks);
    return fails ? 1 : 0;
}
