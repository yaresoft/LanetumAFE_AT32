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
 * Placeholder: this is the 51-chip m-sequence currently used while the
 * project sequence is being confirmed.  Replace it with the actual sequence.
 * The matched-filter CPU cost does not depend on the sign pattern.
 */
#ifndef MF_BPSK_CODE_BITS
#define MF_BPSK_CODE_BITS       UINT64_C(0x0001BB49C5E51841)
#endif

#endif /* MF_CODE_H_ */
