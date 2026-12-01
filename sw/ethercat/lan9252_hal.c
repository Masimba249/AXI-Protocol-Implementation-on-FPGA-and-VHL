/* ---------------------------------------------------------------------------
 * lan9252_hal.c
 *
 * ESC hardware layer for the SOES EtherCAT slave stack on a Microchip
 * LAN9252 attached over SPI. Implements the four functions SOES requires
 * (ESC_read, ESC_write, ESC_init, ESC_reset); SPI and locking come from
 * lan9252_port.h, so the same file runs on the Zynq and in the host tests.
 *
 * The LAN9252 does not map the EtherCAT core directly onto SPI. Its
 * registers are reached indirectly:
 *   - ESC registers (< 0x1000): write ECAT_CSR_CMD with {busy, read/write,
 *     size, address}, poll busy, move data through ECAT_CSR_DATA. Size is
 *     1, 2 or 4 bytes and must be naturally aligned.
 *   - process RAM (>= 0x1000): program ECAT_PRAM_{RD,WR}_ADDR_LEN, start the
 *     command, then stream DWORDs through the read / write FIFO, never more
 *     than the FIFO reports available. Bursts are capped at 8 DWORDs so they
 *     stay inside the FIFO's 32-byte address window.
 * Every poll loop is bounded; a timeout is counted in lan9252_timeouts.
 *
 * Original implementation for this project (not derived from SOES's HALs);
 * SOES itself is GPLv2 (with exceptions) / commercial -- see README.
 * ------------------------------------------------------------------------- */
#include <string.h>
#include "esc.h"
#include "lan9252_port.h"

/* SPI instructions */
#define CMD_WRITE        0x02u
#define CMD_FAST_READ    0x0Bu

/* LAN9252 system registers */
#define REG_PRAM_RD_FIFO      0x000u
#define REG_PRAM_WR_FIFO      0x020u
#define REG_BYTE_TEST         0x064u
#define REG_HW_CFG            0x074u
#define REG_RESET_CTRL        0x1F8u
#define REG_CSR_DATA          0x300u
#define REG_CSR_CMD           0x304u
#define REG_PRAM_RD_ADDR_LEN  0x308u
#define REG_PRAM_RD_CMD       0x30Cu
#define REG_PRAM_WR_ADDR_LEN  0x310u
#define REG_PRAM_WR_CMD       0x314u

#define BYTE_TEST_VALUE       0x87654321u
#define HW_CFG_READY          (1u << 27)
#define RESET_DIGITAL_ECAT    (1u << 6)
#define CSR_BUSY              (1u << 31)
#define CSR_READ              (1u << 30)
#define PRAM_BUSY             (1u << 31)
#define PRAM_ABORT            (1u << 30)
#define PRAM_AVAIL            (1u << 0)
#define PRAM_CNT(v)           (((v) >> 8) & 0x1Fu)

#define POLL_LIMIT            100000u
#define FIFO_BURST_DWORDS     8u

volatile uint32_t lan9252_timeouts;

/* ------------------------------------------------------------------------ */
static void reg_write32(uint16_t reg, uint32_t v)
{
    uint8_t tx[7] = { CMD_WRITE, (uint8_t)(reg >> 8), (uint8_t)reg,
                      (uint8_t)v, (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24) };
    (void)lan9252_spi_transfer(tx, 0, sizeof tx);
}

static uint32_t reg_read32(uint16_t reg)
{
    uint8_t tx[8] = { CMD_FAST_READ, (uint8_t)(reg >> 8), (uint8_t)reg, 0x01u, 0, 0, 0, 0 };
    uint8_t rx[8] = { 0 };
    (void)lan9252_spi_transfer(tx, rx, sizeof tx);
    return (uint32_t)rx[4] | ((uint32_t)rx[5] << 8) | ((uint32_t)rx[6] << 16) | ((uint32_t)rx[7] << 24);
}

/* Poll `reg` until (value & mask) == want; returns the last value read. */
static uint32_t poll_reg(uint16_t reg, uint32_t mask, uint32_t want)
{
    uint32_t v = 0, n;
    for (n = 0; n < POLL_LIMIT; n++) {
        v = reg_read32(reg);
        if ((v & mask) == want)
            return v;
        lan9252_poll_delay();
    }
    lan9252_timeouts++;
    return v;
}

/* ---------------- ESC registers through the CSR window ----------------- */
static void csr_read(uint16_t addr, uint8_t *buf, uint16_t size)
{
    uint32_t v;
    uint16_t i;
    reg_write32(REG_CSR_CMD, CSR_BUSY | CSR_READ | ((uint32_t)size << 16) | addr);
    (void)poll_reg(REG_CSR_CMD, CSR_BUSY, 0);
    v = reg_read32(REG_CSR_DATA);
    for (i = 0; i < size; i++)
        buf[i] = (uint8_t)(v >> (8u * i));
}

static void csr_write(uint16_t addr, const uint8_t *buf, uint16_t size)
{
    uint32_t v = 0;
    uint16_t i;
    for (i = 0; i < size; i++)
        v |= (uint32_t)buf[i] << (8u * i);
    reg_write32(REG_CSR_DATA, v);
    reg_write32(REG_CSR_CMD, CSR_BUSY | ((uint32_t)size << 16) | addr);
    (void)poll_reg(REG_CSR_CMD, CSR_BUSY, 0);
}

/* Largest legal CSR access (1, 2 or 4 bytes, naturally aligned) at addr. */
static uint16_t csr_chunk(uint16_t addr, uint16_t len)
{
    if ((addr & 3u) == 0u && len >= 4u) return 4u;
    if ((addr & 1u) == 0u && len >= 2u) return 2u;
    return 1u;
}

/* ---------------- process RAM through the FIFOs ------------------------- */
static void pram_read(uint16_t addr, uint8_t *buf, uint16_t len)
{
    uint8_t  tx[4 + 4 * FIFO_BURST_DWORDS], rx[4 + 4 * FIFO_BURST_DWORDS];
    uint16_t skip  = addr & 3u;                 /* leading bytes of the first DWORD */
    uint32_t total = ((uint32_t)skip + len + 3u) / 4u;  /* DWORDs to drain */
    uint32_t got = 0, st, n, i;
    uint16_t out = 0;

    reg_write32(REG_PRAM_RD_CMD, PRAM_ABORT);
    (void)poll_reg(REG_PRAM_RD_CMD, PRAM_BUSY, 0);
    reg_write32(REG_PRAM_RD_ADDR_LEN, ((uint32_t)len << 16) | addr);
    reg_write32(REG_PRAM_RD_CMD, PRAM_BUSY);

    while (got < total) {
        st = poll_reg(REG_PRAM_RD_CMD, PRAM_AVAIL, PRAM_AVAIL);
        n  = PRAM_CNT(st);
        if (n == 0u) { lan9252_timeouts++; return; }
        if (n > total - got)        n = total - got;
        if (n > FIFO_BURST_DWORDS)  n = FIFO_BURST_DWORDS;

        memset(tx, 0, sizeof tx);
        tx[0] = CMD_FAST_READ; tx[1] = 0; tx[2] = (uint8_t)REG_PRAM_RD_FIFO; tx[3] = 0x01u;
        (void)lan9252_spi_transfer(tx, rx, 4u + 4u * n);
        for (i = 0; i < 4u * n; i++) {
            uint32_t pos = 4u * got + i;          /* byte index within the stream */
            if (pos >= skip && out < len)
                buf[out++] = rx[4u + i];
        }
        got += n;
    }
}

static void pram_write(uint16_t addr, const uint8_t *buf, uint16_t len)
{
    uint8_t  tx[3 + 4 * FIFO_BURST_DWORDS];
    uint16_t skip  = addr & 3u;
    uint32_t total = ((uint32_t)skip + len + 3u) / 4u;
    uint32_t put = 0, st, n, i;
    uint16_t in = 0;

    reg_write32(REG_PRAM_WR_CMD, PRAM_ABORT);
    (void)poll_reg(REG_PRAM_WR_CMD, PRAM_BUSY, 0);
    reg_write32(REG_PRAM_WR_ADDR_LEN, ((uint32_t)len << 16) | addr);
    reg_write32(REG_PRAM_WR_CMD, PRAM_BUSY);

    while (put < total) {
        st = poll_reg(REG_PRAM_WR_CMD, PRAM_AVAIL, PRAM_AVAIL);
        n  = PRAM_CNT(st);                        /* free DWORDs in the FIFO */
        if (n == 0u) { lan9252_timeouts++; return; }
        if (n > total - put)        n = total - put;
        if (n > FIFO_BURST_DWORDS)  n = FIFO_BURST_DWORDS;

        tx[0] = CMD_WRITE; tx[1] = 0; tx[2] = (uint8_t)REG_PRAM_WR_FIFO;
        for (i = 0; i < 4u * n; i++) {
            uint32_t pos = 4u * put + i;
            tx[3u + i] = (pos >= skip && in < len) ? buf[in++] : 0u;
        }
        (void)lan9252_spi_transfer(tx, 0, 3u + 4u * n);
        put += n;
    }
}

/* SOES expects AL event to be refreshed by every access (as an ET1100 does). */
static void refresh_alevent(void)
{
    uint8_t b[2];
    csr_read(ESCREG_ALEVENT, b, 2);
    ESCvar.ALevent = (uint16_t)(b[0] | (b[1] << 8));
}

/* ------------------------------------------------------------------------ */
void ESC_read(uint16_t address, void *buf, uint16_t len)
{
    uint8_t *p = (uint8_t *)buf;
    lan9252_lock();
    if (address >= 0x1000u) {
        pram_read(address, p, len);
    } else {
        while (len > 0u) {
            uint16_t c = csr_chunk(address, len);
            csr_read(address, p, c);
            address = (uint16_t)(address + c); p += c; len = (uint16_t)(len - c);
        }
    }
    refresh_alevent();
    lan9252_unlock();
}

void ESC_write(uint16_t address, void *buf, uint16_t len)
{
    const uint8_t *p = (const uint8_t *)buf;
    lan9252_lock();
    if (address >= 0x1000u) {
        pram_write(address, p, len);
    } else {
        while (len > 0u) {
            uint16_t c = csr_chunk(address, len);
            csr_write(address, p, c);
            address = (uint16_t)(address + c); p += c; len = (uint16_t)(len - c);
        }
    }
    refresh_alevent();
    lan9252_unlock();
}

void ESC_reset(void)
{
    /* The LAN9252 is reset in ESC_init (no dedicated reset GPIO is wired). */
}

void ESC_init(const esc_cfg_t *config)
{
    (void)config;
    lan9252_lock();
    /* SPI is not usable until BYTE_TEST reads back correctly */
    (void)poll_reg(REG_BYTE_TEST, 0xFFFFFFFFu, BYTE_TEST_VALUE);
    reg_write32(REG_RESET_CTRL, RESET_DIGITAL_ECAT);
    (void)poll_reg(REG_RESET_CTRL, RESET_DIGITAL_ECAT, 0);
    (void)poll_reg(REG_BYTE_TEST, 0xFFFFFFFFu, BYTE_TEST_VALUE);
    (void)poll_reg(REG_HW_CFG, HW_CFG_READY, HW_CFG_READY);
    lan9252_unlock();
}
