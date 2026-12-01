/* ---------------------------------------------------------------------------
 * test_lan9252_hal.c -- host test of lan9252_hal.c against fake_lan9252.c.
 *
 * 20000 random ESC_write / ESC_read operations over the register space
 * (< 0x1000, 1..16 bytes, any alignment) and process RAM (0x1000..0x2FFF,
 * 1..200 bytes, any alignment), checked byte-for-byte against a reference
 * copy, plus: ESC_init, AL-event refresh after every access, zero protocol
 * errors in the model and zero poll timeouts in the HAL.
 * ------------------------------------------------------------------------- */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esc.h"
#include "fake_lan9252.h"

_ESCvar ESCvar;                       /* normally defined by SOES esc.c */
extern volatile uint32_t lan9252_timeouts;

static uint8_t ref[0x10000];
static int fails;

#define CHECK(c, ...) do { if (!(c)) { fails++; if (fails < 10) { printf("  FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

int main(void)
{
    uint8_t  buf[256], got[256];
    esc_cfg_t cfg;
    int      op, i, csr_ops = 0, pram_ops = 0;

    srand(20261201);
    fake_lan9252_reset();
    memset(&cfg, 0, sizeof cfg);

    ESC_init(&cfg);
    CHECK(fake_errors == 0 && lan9252_timeouts == 0, "ESC_init: errors=%u timeouts=%u", fake_errors, (unsigned)lan9252_timeouts);

    /* AL event register is refreshed on every access */
    fake_mem[ESCREG_ALEVENT] = 0x34; fake_mem[ESCREG_ALEVENT + 1] = 0x12;
    ESC_read(0x0130, got, 2);
    CHECK(ESCvar.ALevent == 0x1234, "ALevent refresh: 0x%04x", ESCvar.ALevent);

    memcpy(ref, fake_mem, sizeof ref);
    for (op = 0; op < 20000; op++) {
        int pram = rand() & 1;
        uint16_t len  = pram ? (uint16_t)(1 + rand() % 200) : (uint16_t)(1 + rand() % 16);
        uint16_t addr = pram ? (uint16_t)(0x1000 + rand() % (0x2000 - len))
                             : (uint16_t)(0x0300 + rand() % (0x0D00 - len));   /* keep clear of AL event */
        if (pram) pram_ops++; else csr_ops++;
        if (rand() & 1) {
            for (i = 0; i < len; i++) buf[i] = (uint8_t)rand();
            ESC_write(addr, buf, len);
            memcpy(&ref[addr], buf, len);
            CHECK(memcmp(&fake_mem[addr], buf, len) == 0, "write addr=0x%04x len=%u", addr, len);
        } else {
            memset(got, 0xA5, sizeof got);
            ESC_read(addr, got, len);
            CHECK(memcmp(got, &ref[addr], len) == 0, "read addr=0x%04x len=%u", addr, len);
            CHECK(got[len] == 0xA5, "read overran buffer addr=0x%04x len=%u", addr, len);
        }
    }
    CHECK(memcmp(fake_mem + 0x300, ref + 0x300, 0x2000 - 0x300) == 0, "final memory image differs");
    CHECK(fake_errors == 0, "model saw %u protocol errors", fake_errors);
    CHECK(lan9252_timeouts == 0, "HAL poll timeouts: %u", (unsigned)lan9252_timeouts);

    printf("lan9252 HAL: %d register ops, %d process-RAM ops, %u SPI transfers, %u protocol errors\n",
           csr_ops, pram_ops, fake_transfers, fake_errors);
    if (fails == 0) printf("PASS: lan9252_hal matches the reference on every access\n");
    else            printf("FAIL: %d check(s) failed\n", fails);
    return fails ? 1 : 0;
}
