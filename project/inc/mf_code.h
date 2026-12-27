#ifndef MF_CODE_H_
#define MF_CODE_H_

#include <stdint.h>

/*
 * 51-chip +/-1 BPSK code used by the matched filter.
 *
 * Bit k of MF_BPSK_CODE_BITS is code[k]:
 *     0 -> code[k] = +1
 *     1 -> code[k] = -1
 *
 * This is the default/fallback code passed to MF_Init() at power-on.  The
 * matched-filter kernel itself is runtime-configurable: a per-device code
 * can be read from the device configuration area and passed to MF_Init()
 * without rebuilding the kernel.  This macro remains useful as a fallback
 * when no provisioned code is present.
 */
#ifndef MF_BPSK_CODE_BITS
#define MF_BPSK_CODE_BITS       UINT64_C(0x0001BB49C5E51841)
#endif

#endif /* MF_CODE_H_ */
