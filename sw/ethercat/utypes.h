/* ---------------------------------------------------------------------------
 * utypes.h -- object dictionary storage for the CiA 402 motion node.
 * ------------------------------------------------------------------------- */
#ifndef __UTYPES_H__
#define __UTYPES_H__

#include "cc.h"

typedef struct
{
   /* RxPDO 0x1600 (master -> drive) */
   uint16_t Controlword;            /* 0x6040 */
   int32_t  TargetPosition;         /* 0x607A, encoder counts */
   int32_t  TargetVelocity;         /* 0x60FF, velocity units (counts / 8 samples) */
   int16_t  TargetTorque;           /* 0x6071, q-current codes */
   int8_t   ModesOfOperation;       /* 0x6060: 8 CSP, 9 CSV, 10 CST */
   int32_t  VelocityOffset;         /* 0x60B1, CSP/CSV velocity feed-forward */
   int16_t  TorqueOffset;           /* 0x60B2, CSP/CSV/CST torque feed-forward */

   /* TxPDO 0x1A00 (drive -> master) */
   uint16_t Statusword;             /* 0x6041 */
   int32_t  PositionActual;         /* 0x6064 */
   int32_t  VelocityActual;         /* 0x606C */
   int16_t  TorqueActual;           /* 0x6077 */
   int8_t   ModesOfOperationDisplay;/* 0x6061 */
   uint16_t ErrorCode;              /* 0x603F */

   /* SDO parameters */
   uint32_t FollowingErrorWindow;   /* 0x6065, counts */
} _Objects;

extern _Objects Obj;

#endif /* __UTYPES_H__ */
