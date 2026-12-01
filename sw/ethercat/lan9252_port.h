/* ---------------------------------------------------------------------------
 * lan9252_port.h
 *
 * Platform hooks used by lan9252_hal.c. Implemented for the Zynq PS SPI in
 * lan9252_port_zynq.c and, for host tests, by test/fake_lan9252.c.
 * ------------------------------------------------------------------------- */
#ifndef LAN9252_PORT_H
#define LAN9252_PORT_H

#include <stddef.h>
#include <stdint.h>

/* Full-duplex SPI transfer of `len` bytes (mode 0 or 3) with the LAN9252
 * chip select held asserted for the whole call. `rx` may be NULL.
 * Returns 0 on success. */
int  lan9252_spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len);

/* Serialise ESC access between tasks (the SYNC0 motion task exchanges
 * process data while a background task runs the EtherCAT state machine and
 * mailboxes). Must be callable from task context; may be a no-op on a
 * single-threaded system. */
void lan9252_lock(void);
void lan9252_unlock(void);

/* Optional bounded busy-wait hook between status polls (may be empty). */
void lan9252_poll_delay(void);

#endif /* LAN9252_PORT_H */
