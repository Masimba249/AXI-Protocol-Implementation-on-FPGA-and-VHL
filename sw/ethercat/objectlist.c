/* ---------------------------------------------------------------------------
 * objectlist.c -- CoE object dictionary of the motion node, a CiA 402
 * (IEC 61800-7-201) servo drive supporting the cyclic synchronous modes.
 *
 *   RxPDO 0x1600: 6040 controlword, 607A target position, 60FF target
 *                 velocity, 6071 target torque, 6060 modes of operation,
 *                 60B1 velocity offset, 60B2 torque offset (trajectory
 *                 feed-forward from the master)
 *   TxPDO 0x1A00: 6041 statusword, 6064 position actual, 606C velocity
 *                 actual, 6077 torque actual, 6061 mode display, 603F error
 *
 * Units are the drive's native units (encoder counts, counts per 8 current
 * samples, q-current ADC codes), documented in rtl/foc_defines.vh; a master
 * scales them with 0x608F/0x6091-style factors if it needs SI units.
 *
 * Vendor ID 0 is a placeholder: a product on a real network needs a vendor
 * ID from the EtherCAT Technology Group.
 * ------------------------------------------------------------------------- */
#include <stddef.h>
#include "esc_coe.h"
#include "utypes.h"

static const char acName1000[] = "Device Type";
static const char acName1008[] = "Device Name";
static const char acName1009[] = "Hardware Version";
static const char acName100A[] = "Software Version";
static const char acName1018[] = "Identity Object";
static const char acNameMax[]  = "Max SubIndex";
static const char acName1018_01[] = "Vendor ID";
static const char acName1018_02[] = "Product Code";
static const char acName1018_03[] = "Revision Number";
static const char acName1018_04[] = "Serial Number";
static const char acName1600[] = "RxPDO Map";
static const char acName1A00[] = "TxPDO Map";
static const char acNameEntry[] = "Mapped Object";
static const char acName1C00[] = "Sync Manager Communication Type";
static const char acName1C00_01[] = "Communications Type SM0";
static const char acName1C00_02[] = "Communications Type SM1";
static const char acName1C00_03[] = "Communications Type SM2";
static const char acName1C00_04[] = "Communications Type SM3";
static const char acName1C12[] = "Sync Manager 2 PDO Assignment";
static const char acName1C13[] = "Sync Manager 3 PDO Assignment";
static const char acNamePdo[]  = "PDO Mapping";
static const char acName603F[] = "Error Code";
static const char acName6040[] = "Controlword";
static const char acName6041[] = "Statusword";
static const char acName6060[] = "Modes of Operation";
static const char acName6061[] = "Modes of Operation Display";
static const char acName6064[] = "Position Actual Value";
static const char acName6065[] = "Following Error Window";
static const char acName606C[] = "Velocity Actual Value";
static const char acName6071[] = "Target Torque";
static const char acName6077[] = "Torque Actual Value";
static const char acName607A[] = "Target Position";
static const char acName60FF[] = "Target Velocity";
static const char acName60B1[] = "Velocity Offset";
static const char acName60B2[] = "Torque Offset";
static const char acName6502[] = "Supported Drive Modes";

#define RX (ATYPE_RW | ATYPE_RXPDO)
#define TX (ATYPE_RO | ATYPE_TXPDO)

const _objd SDO1000[] = { {0x0, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1000, 0x00020192, NULL} };  /* CiA 402 servo */
const _objd SDO1008[] = { {0x0, DTYPE_VISIBLE_STRING, 160, ATYPE_RO, acName1008, 0, "FPGA FOC motion node"} };
const _objd SDO1009[] = { {0x0, DTYPE_VISIBLE_STRING, 0, ATYPE_RO, acName1009, 0, "1.0"} };
const _objd SDO100A[] = { {0x0, DTYPE_VISIBLE_STRING, 0, ATYPE_RO, acName100A, 0, "1.0"} };
const _objd SDO1018[] =
{
  {0x00, DTYPE_UNSIGNED8,  8,  ATYPE_RO, acNameMax,     4, NULL},
  {0x01, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1018_01, 0x00000000, NULL},
  {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1018_02, 0x00009402, NULL},
  {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1018_03, 0x00010000, NULL},
  {0x04, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName1018_04, 0x00000001, NULL},
};
const _objd SDO1600[] =
{
  {0x00, DTYPE_UNSIGNED8,  8,  ATYPE_RO, acNameMax,   7, NULL},
  {0x01, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameEntry, 0x60400010, NULL},
  {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameEntry, 0x607A0020, NULL},
  {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameEntry, 0x60FF0020, NULL},
  {0x04, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameEntry, 0x60710010, NULL},
  {0x05, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameEntry, 0x60600008, NULL},
  {0x06, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameEntry, 0x60B10020, NULL},
  {0x07, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameEntry, 0x60B20010, NULL},
};
const _objd SDO1A00[] =
{
  {0x00, DTYPE_UNSIGNED8,  8,  ATYPE_RO, acNameMax,   6, NULL},
  {0x01, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameEntry, 0x60410010, NULL},
  {0x02, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameEntry, 0x60640020, NULL},
  {0x03, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameEntry, 0x606C0020, NULL},
  {0x04, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameEntry, 0x60770010, NULL},
  {0x05, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameEntry, 0x60610008, NULL},
  {0x06, DTYPE_UNSIGNED32, 32, ATYPE_RO, acNameEntry, 0x603F0010, NULL},
};
const _objd SDO1C00[] =
{
  {0x00, DTYPE_UNSIGNED8, 8, ATYPE_RO, acNameMax,     4, NULL},
  {0x01, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C00_01, 1, NULL},
  {0x02, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C00_02, 2, NULL},
  {0x03, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C00_03, 3, NULL},
  {0x04, DTYPE_UNSIGNED8, 8, ATYPE_RO, acName1C00_04, 4, NULL},
};
const _objd SDO1C12[] =
{
  {0x00, DTYPE_UNSIGNED8,  8,  ATYPE_RO, acNameMax, 1, NULL},
  {0x01, DTYPE_UNSIGNED16, 16, ATYPE_RO, acNamePdo, 0x1600, NULL},
};
const _objd SDO1C13[] =
{
  {0x00, DTYPE_UNSIGNED8,  8,  ATYPE_RO, acNameMax, 1, NULL},
  {0x01, DTYPE_UNSIGNED16, 16, ATYPE_RO, acNamePdo, 0x1A00, NULL},
};
const _objd SDO603F[] = { {0x0, DTYPE_UNSIGNED16, 16, TX, acName603F, 0, &Obj.ErrorCode} };
const _objd SDO6040[] = { {0x0, DTYPE_UNSIGNED16, 16, RX, acName6040, 0, &Obj.Controlword} };
const _objd SDO6041[] = { {0x0, DTYPE_UNSIGNED16, 16, TX, acName6041, 0, &Obj.Statusword} };
const _objd SDO6060[] = { {0x0, DTYPE_INTEGER8,   8,  RX, acName6060, 0, &Obj.ModesOfOperation} };
const _objd SDO6061[] = { {0x0, DTYPE_INTEGER8,   8,  TX, acName6061, 0, &Obj.ModesOfOperationDisplay} };
const _objd SDO6064[] = { {0x0, DTYPE_INTEGER32,  32, TX, acName6064, 0, &Obj.PositionActual} };
const _objd SDO6065[] = { {0x0, DTYPE_UNSIGNED32, 32, ATYPE_RW, acName6065, 1000, &Obj.FollowingErrorWindow} };
const _objd SDO606C[] = { {0x0, DTYPE_INTEGER32,  32, TX, acName606C, 0, &Obj.VelocityActual} };
const _objd SDO6071[] = { {0x0, DTYPE_INTEGER16,  16, RX, acName6071, 0, &Obj.TargetTorque} };
const _objd SDO6077[] = { {0x0, DTYPE_INTEGER16,  16, TX, acName6077, 0, &Obj.TorqueActual} };
const _objd SDO607A[] = { {0x0, DTYPE_INTEGER32,  32, RX, acName607A, 0, &Obj.TargetPosition} };
const _objd SDO60FF[] = { {0x0, DTYPE_INTEGER32,  32, RX, acName60FF, 0, &Obj.TargetVelocity} };
/* 6502: bit 7 CSP, bit 8 CSV, bit 9 CST */
const _objd SDO60B1[] = { {0x0, DTYPE_INTEGER32,  32, RX, acName60B1, 0, &Obj.VelocityOffset} };
const _objd SDO60B2[] = { {0x0, DTYPE_INTEGER16,  16, RX, acName60B2, 0, &Obj.TorqueOffset} };
const _objd SDO6502[] = { {0x0, DTYPE_UNSIGNED32, 32, ATYPE_RO, acName6502, 0x00000380, NULL} };

const _objectlist SDOobjects[] =
{
  {0x1000, OTYPE_VAR,    0, 0, acName1000, SDO1000},
  {0x1008, OTYPE_VAR,    0, 0, acName1008, SDO1008},
  {0x1009, OTYPE_VAR,    0, 0, acName1009, SDO1009},
  {0x100A, OTYPE_VAR,    0, 0, acName100A, SDO100A},
  {0x1018, OTYPE_RECORD, 4, 0, acName1018, SDO1018},
  {0x1600, OTYPE_RECORD, 7, 0, acName1600, SDO1600},
  {0x1A00, OTYPE_RECORD, 6, 0, acName1A00, SDO1A00},
  {0x1C00, OTYPE_ARRAY,  4, 0, acName1C00, SDO1C00},
  {0x1C12, OTYPE_ARRAY,  1, 0, acName1C12, SDO1C12},
  {0x1C13, OTYPE_ARRAY,  1, 0, acName1C13, SDO1C13},
  {0x603F, OTYPE_VAR,    0, 0, acName603F, SDO603F},
  {0x6040, OTYPE_VAR,    0, 0, acName6040, SDO6040},
  {0x6041, OTYPE_VAR,    0, 0, acName6041, SDO6041},
  {0x6060, OTYPE_VAR,    0, 0, acName6060, SDO6060},
  {0x6061, OTYPE_VAR,    0, 0, acName6061, SDO6061},
  {0x6064, OTYPE_VAR,    0, 0, acName6064, SDO6064},
  {0x6065, OTYPE_VAR,    0, 0, acName6065, SDO6065},
  {0x606C, OTYPE_VAR,    0, 0, acName606C, SDO606C},
  {0x6071, OTYPE_VAR,    0, 0, acName6071, SDO6071},
  {0x6077, OTYPE_VAR,    0, 0, acName6077, SDO6077},
  {0x607A, OTYPE_VAR,    0, 0, acName607A, SDO607A},
  {0x60B1, OTYPE_VAR,    0, 0, acName60B1, SDO60B1},
  {0x60B2, OTYPE_VAR,    0, 0, acName60B2, SDO60B2},
  {0x60FF, OTYPE_VAR,    0, 0, acName60FF, SDO60FF},
  {0x6502, OTYPE_VAR,    0, 0, acName6502, SDO6502},
  {0xffff, 0xff, 0xff, 0xff, NULL, NULL}
};
