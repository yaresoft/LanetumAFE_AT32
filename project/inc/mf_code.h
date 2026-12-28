#ifndef MF_CODE_H_
#define MF_CODE_H_

/*
 * 102-chip +/-1 BPSK code used by the matched filter.
 *
 * Bit k of the 128-bit code is code[k]:
 *     0 -> code[k] = +1
 *     1 -> code[k] = -1
 *
 *     MF_BPSK_CODE_BITS_LO  holds chips  0.. 63
 *     MF_BPSK_CODE_BITS_HI  holds chips 64..101 (bits 38..127 must be zero)
 *
 * The macros are raw hexadecimal constants so the same header can be read by
 * the C compiler and by the assembler (GNU as) for mf_kernel.inc.
 *
 * Placeholder: the second 51 chips repeat the current 51-chip m-sequence
 * while the project sequence is being confirmed.  Replace the two values
 * with the actual 102-chip sequence.  The matched-filter CPU cost does not
 * depend on the sign pattern.
 */
#ifndef MF_BPSK_CODE_BITS_LO
#define MF_BPSK_CODE_BITS_LO   0xc209bb49c5e51841
#endif
#ifndef MF_BPSK_CODE_BITS_HI
#define MF_BPSK_CODE_BITS_HI   0x0000000dda4e2f28
#endif

#endif /* MF_CODE_H_ */
