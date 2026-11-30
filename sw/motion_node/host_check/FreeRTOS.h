/* Minimal FreeRTOS API stand-in, ONLY for compile-checking the motion-node
 * driver on a host (sw/motion_node/check.sh). Build the real firmware against
 * the FreeRTOS kernel and your port's FreeRTOSConfig.h instead. */
#ifndef FREERTOS_H_HOST_STUB
#define FREERTOS_H_HOST_STUB
#include <stdint.h>
typedef long          BaseType_t;
typedef unsigned long UBaseType_t;
typedef uint32_t      TickType_t;
typedef uint16_t      configSTACK_DEPTH_TYPE;
#define pdFALSE       ((BaseType_t)0)
#define pdTRUE        ((BaseType_t)1)
#define pdPASS        pdTRUE
#define portMAX_DELAY ((TickType_t)0xFFFFFFFFu)
#define configMAX_PRIORITIES 8
#define configTICK_RATE_HZ   1000u
#define pdMS_TO_TICKS(ms) ((TickType_t)(((TickType_t)(ms) * configTICK_RATE_HZ) / 1000u))
#define portYIELD_FROM_ISR(x) ((void)(x))
#endif
