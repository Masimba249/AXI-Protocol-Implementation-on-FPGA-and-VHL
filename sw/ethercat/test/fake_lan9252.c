/* ---------------------------------------------------------------------------
 * fake_lan9252.c -- register-level model of a LAN9252 behind SPI, for host
 * tests of lan9252_hal.c. Implements the lan9252_port.h hooks.
 *
 * Modelled: SPI WRITE (0x02) / FAST READ (0x0B, one dummy byte) with address
 * auto-increment; BYTE_TEST, HW_CFG ready, RESET_CTRL; the CSR command/data
 * window with a random number of busy polls; the process-RAM read and write
 * FIFOs, which report a random 1..16 DWORDs available at a time (more than
 * the 8-DWORD FIFO address window, so burst limits are exercised).
 *
 * Every protocol violation the real chip would not tolerate is counted in
 * fake_errors: misaligned / illegal CSR access sizes, reading or writing
 * more FIFO DWORDs than reported available, FIFO bursts that leave the
 * 32-byte FIFO window, starting a command while one is busy, and unbalanced
 * lock / unlock.
 * ------------------------------------------------------------------------- */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "fake_lan9252.h"
#include "../lan9252_port.h"

uint8_t  fake_mem[0x10000];
unsigned fake_errors;
unsigned fake_transfers;
static int lock_depth;

static uint32_t csr_data, csr_cmd;
static int      csr_busy_polls;
static int      reset_polls;

/* process RAM FIFOs */
static struct {
    uint32_t addr_len, cmd;
    uint32_t total, done;          /* DWORDs in the transfer / moved so far */
    uint32_t avail;                /* DWORDs the FIFO currently reports */
    uint8_t  wbuf[0x10000 + 8];
} rd, wr;

static unsigned rnd(unsigned n) { return (unsigned)rand() % n; }
static void     err(void)       { fake_errors++; }

void fake_lan9252_reset(void)
{
    memset(fake_mem, 0, sizeof fake_mem);
    memset(&rd, 0, sizeof rd);
    memset(&wr, 0, sizeof wr);
    csr_data = csr_cmd = 0;
    csr_busy_polls = 0;
    reset_polls = 0;
    fake_errors = 0;
    fake_transfers = 0;
    lock_depth = 0;
}

static void refill(void *p)        /* new FIFO availability, never past the end */
{
    if (p == &rd) { uint32_t left = rd.total - rd.done; rd.avail = left ? 1u + rnd(left < 16 ? left : 16) : 0; }
    else          { uint32_t left = wr.total - wr.done; wr.avail = left ? 1u + rnd(left < 16 ? left : 16) : 0; }
}

static uint32_t reg_read(uint16_t r)
{
    switch (r) {
    case 0x064: return 0x87654321u;
    case 0x074: return 1u << 27;
    case 0x1F8: if (reset_polls > 0) { reset_polls--; return 1u << 6; } return 0;
    case 0x300: return csr_data;
    case 0x304:
        if (csr_busy_polls > 0) { csr_busy_polls--; return csr_cmd | (1u << 31); }
        return csr_cmd & ~(1u << 31);
    case 0x308: return rd.addr_len;
    case 0x30C: {
        uint32_t busy = (rd.done < rd.total) ? (1u << 31) : 0;
        if (busy && rd.avail == 0) refill(&rd);
        return busy | (rd.avail << 8) | (rd.avail ? 1u : 0u);
    }
    case 0x310: return wr.addr_len;
    case 0x314: {
        uint32_t busy = (wr.done < wr.total) ? (1u << 31) : 0;
        if (busy && wr.avail == 0) refill(&wr);
        return busy | (wr.avail << 8) | (wr.avail ? 1u : 0u);
    }
    default:    return 0;
    }
}

static void csr_execute(uint32_t cmd)
{
    uint16_t a = (uint16_t)(cmd & 0xFFFFu);
    uint32_t size = (cmd >> 16) & 0x7u;
    uint32_t i;
    if (!(size == 1 || size == 2 || size == 4) || (a % size) != 0 || a >= 0x1000) { err(); return; }
    if (cmd & (1u << 30)) {
        csr_data = 0;
        for (i = 0; i < size; i++) csr_data |= (uint32_t)fake_mem[a + i] << (8 * i);
        if (a <= 0x0120 && a + size > 0x0120) fake_mem[0x0220] &= (uint8_t)~0x01u;  /* reading AL control acks its event */
    } else {
        for (i = 0; i < size; i++) fake_mem[a + i] = (uint8_t)(csr_data >> (8 * i));
    }
    csr_cmd = cmd;
    csr_busy_polls = (int)rnd(4);
}

static void reg_write(uint16_t r, uint32_t v)
{
    switch (r) {
    case 0x1F8: if (v & (1u << 6)) reset_polls = 3; break;
    case 0x300: csr_data = v; break;
    case 0x304: if (csr_busy_polls > 0) err(); csr_execute(v); break;
    case 0x308: rd.addr_len = v; break;
    case 0x30C:
        if (v & (1u << 30)) { rd.total = rd.done = rd.avail = 0; break; }        /* abort */
        if (v & (1u << 31)) {
            uint32_t a = rd.addr_len & 0xFFFFu, len = rd.addr_len >> 16;
            if (rd.done < rd.total) err();
            rd.total = ((a & 3u) + len + 3u) / 4u; rd.done = 0; rd.avail = 0;
            rd.cmd = v;
        }
        break;
    case 0x310: wr.addr_len = v; break;
    case 0x314:
        if (v & (1u << 30)) { wr.total = wr.done = wr.avail = 0; break; }
        if (v & (1u << 31)) {
            uint32_t a = wr.addr_len & 0xFFFFu, len = wr.addr_len >> 16;
            if (wr.done < wr.total) err();
            wr.total = ((a & 3u) + len + 3u) / 4u; wr.done = 0; wr.avail = 0;
            wr.cmd = v;
        }
        break;
    default: break;
    }
}

static uint32_t fifo_pop(void)
{
    uint32_t a = rd.addr_len & 0xFFFFu, base = a & ~3u, v = 0, i;
    if (rd.avail == 0 || rd.done >= rd.total) { err(); return 0xDEADBEEFu; }
    for (i = 0; i < 4; i++) v |= (uint32_t)fake_mem[(base + 4 * rd.done + i) & 0xFFFFu] << (8 * i);
    rd.done++; rd.avail--;
    return v;
}

static void fifo_push(uint32_t v)
{
    uint32_t a = wr.addr_len & 0xFFFFu, len = wr.addr_len >> 16, skip = a & 3u, i;
    if (wr.avail == 0 || wr.done >= wr.total) { err(); return; }
    for (i = 0; i < 4; i++) {
        uint32_t pos = 4 * wr.done + i;                 /* byte index in the stream */
        if (pos >= skip && pos < skip + len)
            fake_mem[(a + pos - skip) & 0xFFFFu] = (uint8_t)(v >> (8 * i));
    }
    wr.done++; wr.avail--;
}

int lan9252_spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    size_t   i;
    uint16_t a;
    fake_transfers++;
    if (lock_depth != 1) err();                            /* every access must hold the lock */
    if (len < 3) { err(); return -1; }
    a = (uint16_t)((tx[1] << 8) | tx[2]);
    if (rx) memset(rx, 0, len);

    if (tx[0] == 0x02) {                                   /* WRITE, DWORD granular */
        if ((len - 3) % 4) err();
        for (i = 3; i + 3 < len; i += 4, a = (uint16_t)(a + 4)) {
            uint32_t v = tx[i] | (tx[i+1] << 8) | (tx[i+2] << 16) | ((uint32_t)tx[i+3] << 24);
            if (a >= 0x020 && a < 0x040)      fifo_push(v);
            else if (a < 0x040)               err();      /* wrote into the read FIFO window */
            else if ((a & 3u) == 0)           reg_write(a, v);
            else                              err();
        }
        if ((tx[1] << 8 | tx[2]) >= 0x020 && (tx[1] << 8 | tx[2]) < 0x040 && a > 0x040) err();
    } else if (tx[0] == 0x0B) {                            /* FAST READ, 1 dummy byte */
        uint16_t start = a;
        if (len < 4 || (len - 4) % 4) err();
        for (i = 4; i + 3 < len; i += 4, a = (uint16_t)(a + 4)) {
            uint32_t v = (a < 0x020) ? fifo_pop() : reg_read(a);
            if (rx) { rx[i] = (uint8_t)v; rx[i+1] = (uint8_t)(v >> 8); rx[i+2] = (uint8_t)(v >> 16); rx[i+3] = (uint8_t)(v >> 24); }
        }
        if (start < 0x020 && a > 0x020) err();             /* burst left the read FIFO window */
    } else {
        err();
    }
    return 0;
}

void lan9252_lock(void)       { if (lock_depth++ != 0) err(); }
void lan9252_unlock(void)     { if (--lock_depth != 0) err(); }
void lan9252_poll_delay(void) { }
