#ifndef MF_CODE_H_
#define MF_CODE_H_

#include <stdint.h>

/*
 * 102-chip +/-1 BPSK code used by the matched filter.
 *
 * Bit k of the 128-bit code is code[k]:
 *     0 -> code[k] = +1
 *     1 -> code[k] = -1
 *
 *     MF_BPSK_CODE_BITS_W0  holds chips  0.. 31
 *     MF_BPSK_CODE_BITS_W1  holds chips 32.. 63
 *     MF_BPSK_CODE_BITS_W2  holds chips 64.. 95
 *     MF_BPSK_CODE_BITS_W3  holds chips 96..101 (bits 6..31 must be zero)
 *
 * The four 32-bit words are the source of truth.  They are raw 32-bit
 * hexadecimal constants because the assembler evaluates every expression as
 * a 32-bit value on some toolchains, so 64-bit constants cannot be passed to
 * it.  MF_BPSK_CODE_BITS_LO/HI are the C view of the same bits.
 *
 * Placeholder: the second 51 chips repeat the current 51-chip m-sequence
 * while the project sequence is being confirmed.  Replace the four words
 * with the actual 102-chip sequence.  The matched-filter CPU cost does not
 * depend on the sign pattern.
 */
#ifndef MF_BPSK_CODE_BITS_W0
#define MF_BPSK_CODE_BITS_W0   0xc5e51841
#endif
#ifndef MF_BPSK_CODE_BITS_W1
#define MF_BPSK_CODE_BITS_W1   0xc254bb49
#endif
#ifndef MF_BPSK_CODE_BITS_W2
#define MF_BPSK_CODE_BITS_W2   0xd4657f28
#endif
#ifndef MF_BPSK_CODE_BITS_W3
#define MF_BPSK_CODE_BITS_W3   0x0000000d
#endif

#define MF_BPSK_CODE_BITS_LO                                           \
    (((uint64_t)MF_BPSK_CODE_BITS_W0) |                                \
     (((uint64_t)MF_BPSK_CODE_BITS_W1) << 32))
#define MF_BPSK_CODE_BITS_HI                                           \
    (((uint64_t)MF_BPSK_CODE_BITS_W2) |                                \
     (((uint64_t)MF_BPSK_CODE_BITS_W3) << 32))

/*
 * Compile-time test for the common "two repetitions of the same 51-chip
 * code" case.  When this is true, the 102-tap matched filter can be computed
 * as a 51-tap matched filter plus a 51-sample delay:
 *
 *     y[n] = z[n] + z[n - 51]
 *
 * which halves the number of MACs.  The test uses only 32-bit
 * expressions so it works in the C preprocessor on every host.
 */
#define MF_CODE_IS_REPEATED_51                                         \
    ((((MF_BPSK_CODE_BITS_W0) & 0x1FFFu) ==                           \
      (((MF_BPSK_CODE_BITS_W1) >> 19) & 0x1FFFu)) &&                  \
     (((MF_BPSK_CODE_BITS_W0) >> 13) ==                               \
      ((MF_BPSK_CODE_BITS_W2) & 0x7FFFFu)) &&                         \
     (((MF_BPSK_CODE_BITS_W1) & 0x1FFFu) ==                           \
      (((MF_BPSK_CODE_BITS_W2) >> 19) & 0x1FFFu)) &&                  \
     ((((MF_BPSK_CODE_BITS_W1) >> 13) & 0x3Fu) ==                     \
      ((MF_BPSK_CODE_BITS_W3) & 0x3Fu)))

#endif /* MF_CODE_H_ */
