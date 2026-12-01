#ifndef FAKE_LAN9252_H
#define FAKE_LAN9252_H
#include <stdint.h>
extern uint8_t  fake_mem[0x10000];   /* ESC address space (registers + process RAM) */
extern unsigned fake_errors;         /* protocol violations seen by the model */
extern unsigned fake_transfers;
void fake_lan9252_reset(void);
#endif
