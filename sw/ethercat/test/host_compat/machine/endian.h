/* Host-test shim: MinGW has no <machine/endian.h>, which SOES's gcc cc.h
 * includes on non-Linux hosts. Only the byte-order macros are needed. */
#ifndef HOST_COMPAT_MACHINE_ENDIAN_H
#define HOST_COMPAT_MACHINE_ENDIAN_H
#ifndef LITTLE_ENDIAN
#define LITTLE_ENDIAN __ORDER_LITTLE_ENDIAN__
#endif
#ifndef BIG_ENDIAN
#define BIG_ENDIAN    __ORDER_BIG_ENDIAN__
#endif
#ifndef BYTE_ORDER
#define BYTE_ORDER    __BYTE_ORDER__
#endif
#endif
