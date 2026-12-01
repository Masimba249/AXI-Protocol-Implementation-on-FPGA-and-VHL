/* ---------------------------------------------------------------------------
 * lan9252_port_zynq.c -- lan9252_port.h for the Zynq PS SPI0 (routed over
 * EMIO to Pmod JC by vivado/zybo_motion_bd.tcl) under FreeRTOS.
 *
 * NOT YET BUILT: needs the Xilinx standalone BSP (xspips) and the FreeRTOS
 * port from Vitis. Written against the documented XSpiPs API.
 *
 *   - SPI mode 0, manual (forced) chip select so CS stays asserted for the
 *     whole XSpiPs_PolledTransfer, ~10.4 MHz (166.67 MHz ref / 16).
 *   - A FreeRTOS mutex serialises the motion task (process data every
 *     SYNC0 cycle) and the background task (state machine, mailboxes).
 *     The mutex has priority inheritance, so the motion task waits at most
 *     one background ESC access (~tens of us at this SPI rate).
 * ------------------------------------------------------------------------- */
#include "lan9252_port.h"
#include "xparameters.h"
#include "xspips.h"
#include "FreeRTOS.h"
#include "semphr.h"

static XSpiPs            s_spi;
static SemaphoreHandle_t s_mutex;

int lan9252_port_init(void)
{
    XSpiPs_Config *cfg = XSpiPs_LookupConfig(XPAR_XSPIPS_0_DEVICE_ID);
    if (cfg == NULL)
        return -1;
    if (XSpiPs_CfgInitialize(&s_spi, cfg, cfg->BaseAddress) != XST_SUCCESS)
        return -2;
    if (XSpiPs_SelfTest(&s_spi) != XST_SUCCESS)
        return -3;
    XSpiPs_SetOptions(&s_spi, XSPIPS_MASTER_OPTION | XSPIPS_FORCE_SSELECT_OPTION);
    XSpiPs_SetClkPrescaler(&s_spi, XSPIPS_CLK_PRESCALE_16);
    s_mutex = xSemaphoreCreateMutex();
    return (s_mutex != NULL) ? 0 : -4;
}

int lan9252_spi_transfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    XSpiPs_SetSlaveSelect(&s_spi, 0);       /* SS0 asserted for this transfer */
    return (XSpiPs_PolledTransfer(&s_spi, (u8 *)tx, rx, (u32)len) == XST_SUCCESS) ? 0 : -1;
}

void lan9252_lock(void)       { (void)xSemaphoreTake(s_mutex, portMAX_DELAY); }
void lan9252_unlock(void)     { (void)xSemaphoreGive(s_mutex); }
void lan9252_poll_delay(void) { }
