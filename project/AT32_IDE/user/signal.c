/*
 * signal.c
 *
 *  Created on: 2026 Dec 5
 *      Author: yiz
 *
 *  Digital Down Converter (DDC) implementation for the AT32F455.
 *
 *      NCO (Fs/4) /2  ->  2-stage CIC /10  ->  49-tap symmetric FIR /2
 *
 *  Processing is fused: the NCO, the /2 separation and the CIC integrators
 *  run in one pass over the 640 input samples, so no 320-sample I/Q
 *  intermediate array is ever stored.  The CIC output is scaled once into
 *  the FIR history and the FIR subsequently produces the 16 complex output
 *  samples.  All arithmetic is integer / fixed point.
 *
 *  The custom FIR uses the Cortex-M4 SMLAD instruction.  Each SMLAD performs
 *  two signed 16x16 multiplies and adds both products to a 32-bit
 *  accumulator.  With 49 taps the worst-case sum still fits signed 32-bit;
 *  see the accumulator bound in the FIR section below.
 */

#include "signal.h"
#include "mf_code.h"

#include <stddef.h>
#include <string.h>

/*
 * The cycle budget assumes an optimised build.  The AT32 IDE Debug profile
 * defaults to -O0, which is several times slower for this module.
 */
#if defined(__GNUC__) && !defined(__OPTIMIZE__) && !defined(DDC_NO_OPT_WARNING)
#warning "DDC: build with -O2 or -O3; -O0 does not meet the cycle budget"
#endif

/* ------------------------------------------------------------------------- */
/* Cortex-M4 DSP support                                                     */
/* ------------------------------------------------------------------------- */
#if defined(__ARM_ARCH_7EM__) || defined(__ARM_ARCH_7M__)
#include "cmsis_gcc.h"
#define DDC_HAVE_CMSIS_DSP  1
#else
#define DDC_HAVE_CMSIS_DSP  0
#endif

#if DDC_FIR_ENGINE_CMSIS
#include "arm_math.h"
#endif

/*
 * Placement of the FIR tables and stage kernels.
 *
 * The tables are read-only, but they may be placed in SRAM to avoid flash
 * data wait states.  The stage kernels may be placed in SRAM to avoid flash
 * instruction wait states.  Both choices are compile-time selectable because
 * on this board SRAM code is measurably SLOWER than flash code (the custom
 * memcpy in mem.c showed the same): instruction fetch from SRAM competes
 * with the ADC/SPI DMA traffic and the filter state, while flash code uses
 * the I-bus/ART.  Keep DDC_STAGES_IN_RAM=0 and treat
 * DDC_FIR_TABLES_IN_RAM as an isolated data-placement experiment.
 */
#if DDC_FIR_TABLES_IN_RAM
#if defined(__GNUC__)
#define DDC_TABLE_ATTR __attribute__((section(".data")))
#else
#define DDC_TABLE_ATTR
#endif
#define DDC_TABLE_CONST
#else
#define DDC_TABLE_ATTR
#define DDC_TABLE_CONST const
#endif

#if DDC_STAGES_IN_RAM && DDC_HAVE_CMSIS_DSP
#define DDC_STAGE_SPEC static __attribute__((section(".ramfunc"), noinline))
#else
#define DDC_STAGE_SPEC static inline __attribute__((always_inline))
#endif

/* FIR pair-loop unroll hint (see DDC_FIR_UNROLL in signal.h). */
#if defined(__GNUC__)
#if DDC_FIR_UNROLL <= 1
#define DDC_FIR_UNROLL_PRAGMA _Pragma("GCC unroll 1")
#elif DDC_FIR_UNROLL <= 4
#define DDC_FIR_UNROLL_PRAGMA _Pragma("GCC unroll 4")
#elif DDC_FIR_UNROLL <= 10
#define DDC_FIR_UNROLL_PRAGMA _Pragma("GCC unroll 10")
#else
#define DDC_FIR_UNROLL_PRAGMA _Pragma("GCC unroll 20")
#endif
#else
#define DDC_FIR_UNROLL_PRAGMA
#endif

/* ------------------------------------------------------------------------- */
/* Fixed-point scaling                                                       */
/* ------------------------------------------------------------------------- */
/*
 * CIC output scaling before the FIR.
 *
 * The CIC is 2-stage, so its DC gain is R^2 = 100.  The offset-corrected ADC
 * input is bounded by +/-2048, so the CIC output is bounded by +/-204,800.
 *
 *   custom engine: shift 3 -> +/-25,600, FIR coefficient sum 41,979,
 *                  output shift 19.
 *   CMSIS engine : shift 7 -> +/-1,600,  arm_fir_decimate_q15 applies
 *                  >>15 internally, so the same coefficient table gives
 *                  unity gain.
 *
 * Both paths map the full-scale input to the same DDC output amplitude.
 */
#if DDC_FIR_ENGINE_CMSIS
#define DDC_CIC_TO_FIR_SHIFT    7
#else
#define DDC_CIC_TO_FIR_SHIFT    3
#endif

/*
 * FIR output scaling (custom engine only).
 *
 * The FIR coefficients are Q15 values of a normalised low-pass filter h[k]
 * (DC gain 1) that also compensates the 2-stage CIC droop.  They are scaled
 * by
 *
 *      S = 2^DDC_FIR_OUT_SHIFT * 2^DDC_CIC_TO_FIR_SHIFT / DDC_CIC_GAIN
 *        = 2^19 * 2^3 / 100
 *        = 2^22 / 100
 *        = 41943.04
 *
 * so that
 *
 *      y = (sum q[k] * (CIC >> 3) + 2^18) >> 19
 *
 * has unity gain.  The CMSIS engine uses the same table with CIC>>7 and its
 * internal >>15, which gives the same unity gain.
 *
 * Accumulator width:
 *   custom engine : 32-bit is sufficient for the 49-tap table.  The sum of
 *                   |q[k]| is 78,191 and the CIC input to the FIR is bounded
 *                   by +/-25,600, so the worst-case sum is
 *                   78,191 * 25,600 = 2,001,689,600, below INT32_MAX.
 *                   The 32-bit accumulator also removes the register-pair
 *                   shuffling that the 64-bit SMLALD form generated.
 *                   Recheck this bound whenever the coefficient table or
 *                   the CIC->FIR scaling changes.
 *   CMSIS engine  : arm_fir_decimate_q15 accumulates internally in 64 bits.
 */
#define DDC_FIR_OUT_SHIFT       19
#define DDC_CIC_GAIN            100

#if DDC_FIR_ENGINE_CMSIS && !DDC_HAVE_CMSIS_DSP
#error "DDC_FIR_ENGINE_CMSIS requires a Cortex-M build with CMSIS-DSP"
#endif

_Static_assert((DDC_IQ_SAMPLES == (DDC_INPUT_SAMPLES / DDC_NCO_DECIM)),
               "I/Q sample count mismatch");
_Static_assert((DDC_CIC_OUTPUT_SAMPLES == (DDC_IQ_SAMPLES / DDC_CIC_DECIM)),
               "CIC output count mismatch");
_Static_assert((DDC_OUTPUT_SAMPLES == (DDC_CIC_OUTPUT_SAMPLES / DDC_FIR_DECIM)),
               "FIR output count mismatch");
_Static_assert(((DDC_CHANNELS / DDC_CHANNELS_PER_PAIR) == 2) &&
               ((DDC_CHANNELS % DDC_CHANNELS_PER_PAIR) == 0),
               "interleaved API expects two two-channel ADC buffers");
_Static_assert((MF_TAPS % 2) == 0,
               "matched-filter kernel is specialized for an even tap count");
_Static_assert(MF_TAPS == 102,
               "matched-filter kernel is specialized for 102 taps");
_Static_assert((((uint64_t)(MF_BPSK_CODE_BITS_HI)) >> (MF_TAPS - 64)) == 0,
               "matched-filter code has bits above the 102 chips");
_Static_assert((MF_HISTORY_LEN % 2) == 0,
               "matched-filter history row must be word aligned");
_Static_assert((offsetof(mf_state_t, hist) % 4) == 0,
               "matched-filter history must be word aligned");
_Static_assert((offsetof(mf_state_t, offset) % 4) == 0,
               "matched-filter offset must be word aligned");
_Static_assert((MF_Z_RING & (MF_Z_RING - 1)) == 0,
               "matched-filter z ring must be a power of two");
_Static_assert((MF_Z_RING % DDC_OUTPUT_SAMPLES) == 0,
               "matched-filter z ring must hold whole blocks");
_Static_assert(MF_Z_MIRROR >= DDC_OUTPUT_SAMPLES,
               "matched-filter z mirror is too short");
_Static_assert(MF_Z_RING >= (51 + DDC_OUTPUT_SAMPLES),
               "matched-filter z ring is too short");
_Static_assert((offsetof(mf_state_t, zhist) % 4) == 0,
               "matched-filter z history must be word aligned");
_Static_assert(MF_HISTORY_LEN >= (MF_TAPS + DDC_OUTPUT_SAMPLES + 1),
               "matched-filter history too short");
_Static_assert((sizeof(mf_state_t) % sizeof(uint32_t)) == 0,
               "matched-filter state size must be a whole number of words");

#if (DDC_CIC_UNROLL != 1) && (DDC_CIC_UNROLL != 2) && (DDC_CIC_UNROLL != 4)
#error "DDC_CIC_UNROLL must be 1, 2, or 4"
#endif
_Static_assert((DDC_CIC_OUTPUT_SAMPLES % DDC_CIC_UNROLL) == 0,
               "CIC output count must be divisible by DDC_CIC_UNROLL");
#if (DDC_CIC_UNROLL != 1) && DDC_CIC_BLOCK_UPDATE
#error "CIC unroll and block update are separate experiments"
#endif
_Static_assert((DDC_FIR_HISTORY_LEN % 2) == 0,
               "FIR history length must be even for word-aligned rows");
_Static_assert((offsetof(ddc_channel_state_t, fir_history) % 4) == 0,
               "FIR history must be word aligned");
_Static_assert((sizeof(ddc_state_t) % sizeof(uint32_t)) == 0,
               "DDC state size must be a whole number of words");

#if DDC_FIR_ENGINE_CMSIS
_Static_assert((DDC_FIR_HISTORY_LEN ==
                (DDC_FIR_TAPS + DDC_CIC_OUTPUT_SAMPLES - 1)),
               "CMSIS FIR state length must be numTaps+blockSize-1");
_Static_assert((DDC_FIR_NEW_OFFSET == (DDC_FIR_TAPS - 1)),
               "CMSIS FIR new-sample offset mismatch");
#else
_Static_assert((DDC_FIR_HISTORY_LEN == DDC_FIR_KEEP + DDC_CIC_OUTPUT_SAMPLES),
               "FIR history layout mismatch");
_Static_assert((DDC_FIR_COMPACT_SRC == DDC_FIR_HISTORY_LEN - DDC_FIR_KEEP),
               "FIR compaction source mismatch");
_Static_assert((DDC_FIR_NEW_OFFSET == DDC_FIR_HISTORY_LEN - DDC_CIC_OUTPUT_SAMPLES),
               "FIR new-sample offset mismatch");
#endif

#if DDC_FIR_QUAD_OUTPUT
_Static_assert(DDC_FIR_TAPS == 49,
               "four-output FIR kernel is specialized for 49 taps");
_Static_assert(DDC_FIR_PAIRS == 12,
               "four-output FIR kernel is specialized for 12 coefficient pairs");
_Static_assert((DDC_OUTPUT_SAMPLES % 4) == 0,
               "four-output FIR kernel needs a multiple of four outputs");
#endif

/* ------------------------------------------------------------------------- */
/* FIR coefficients                                                          */
/* ------------------------------------------------------------------------- */
/*
 * 49-tap linear-phase low-pass, symmetric, signed Q15.
 *
 * Design targets (combined 2-stage CIC + FIR response, 125 kHz FIR rate):
 *      passband            DC .. 20 kHz, ripple <= 0.2 dB
 *      stopband            31.25 kHz .. 62.5 kHz, attenuation >= 60 dB
 *
 * The passband target is the inverse of the normalised 2-stage CIC response
 *
 *      C(f) = [ sin(pi*f*10/1.25e6) / (10*sin(pi*f/1.25e6)) ]^2
 *
 * so the table compensates the CIC droop and normalises the CIC gain of 100.
 *
 * With only 49 taps the transition cannot be placed at 26 kHz while keeping
 * the 20 kHz passband flat.  It is placed at 30 kHz: this still meets the
 * 0.2 dB / 60 dB specification, and is the tightest transition that keeps a
 * useful passband margin for the 100 kHz -> 25 kHz decimation alias.
 *
 * Achieved (Q15 table, including coefficient quantisation) :
 *      passband ripple   0.0905 dB
 *      stopband max     -82.3 dB     (31.25 kHz .. 62.5 kHz)
 *      100 kHz alias    -34.2 dB     (folds to 25 kHz)
 *      group delay      24 samples   (192 us at 125 kHz)
 *
 * Compared with the previous 81-tap / 26 kHz design (ripple 0.098 dB,
 * stopband -78.7 dB, 100 kHz alias -60.6 dB), the 49-tap filter gives up
 * about 26 dB of 100 kHz alias rejection in exchange for ~40% fewer FIR
 * cycles.  The CIC first-decimation aliases that fold inside 0-20 kHz are
 * unchanged (about -29 dB at 20 kHz); only the analog filter can address
 * those.
 */
static DDC_TABLE_CONST int16_t ddc_fir_coef[DDC_FIR_TAPS] DDC_TABLE_ATTR =
{
         8,     25,     30,    -11,    -77,    -71,     62,    192,
        89,   -230,   -363,     21,    580,    494,   -430,  -1122,
      -353,   1372,   1770,   -531,  -3401,  -2464,   4178,  12819,
     16805,  12819,   4178,  -2464,  -3401,   -531,   1770,   1372,
      -353,  -1122,   -430,    494,    580,     21,   -363,   -230,
        89,    192,     62,    -71,    -77,    -11,     30,     25,
         8
};

#if DDC_FIR_ENGINE_CMSIS
/*
 * arm_fir_decimate_q15 expects the coefficients in time-reversed order:
 * {q[N-1], q[N-2], ..., q[0]}.  Filled in DDC_Init(); kept in SRAM.
 */
static int16_t ddc_fir_coef_rev[DDC_FIR_TAPS];
#else
/*
 * Packed coefficient pairs, little-endian: low half = first coefficient.
 *
 * forward half k = 0..N/2-1 : pair_fwd[i] = (q[2i], q[2i+1])
 * reverse half k = N/2..N-1 : pair_rev[i] = (q[C-2i], q[C-1-2i]),
 *                             C = DDC_FIR_CENTER = 24
 *
 * The reverse table is stored in reversed pair order so both halves can use
 * SMLAD on naturally ordered sample pairs.
 */
static DDC_TABLE_CONST uint32_t ddc_fir_pair_fwd[DDC_FIR_PAIRS] DDC_TABLE_ATTR =
{
    0x00190008U, 0xFFF5001EU, 0xFFB9FFB3U, 0x00C0003EU,
    0xFF1A0059U, 0x0015FE95U, 0x01EE0244U, 0xFB9EFE52U,
    0x055CFE9FU, 0xFDED06EAU, 0xF660F2B7U, 0x32131052U
};

static DDC_TABLE_CONST uint32_t ddc_fir_pair_rev[DDC_FIR_PAIRS] DDC_TABLE_ATTR =
{
    0x321341A5U, 0xF6601052U, 0xFDEDF2B7U, 0x055C06EAU,
    0xFB9EFE9FU, 0x01EEFE52U, 0x00150244U, 0xFF1AFE95U,
    0x00C00059U, 0xFFB9003EU, 0xFFF5FFB3U, 0x0019001EU
};
#endif /* DDC_FIR_ENGINE_CMSIS */
ddc_state_t ddc_state;
/* ------------------------------------------------------------------------- */
/* Small helpers                                                             */
/* ------------------------------------------------------------------------- */
static inline uint32_t ddc_ld32(const int16_t *p)
{
#if DDC_HAVE_CMSIS_DSP
    return __UNALIGNED_UINT32_READ(p);
#else
    uint32_t v;
    memcpy(&v, p, sizeof(v));
    return v;
#endif
}

#if !DDC_HAVE_CMSIS_DSP
static inline int32_t ddc_smlad(uint32_t a, uint32_t b, int32_t acc)
{
    int32_t a0 = (int16_t)(a & 0xFFFFu);
    int32_t a1 = (int16_t)(a >> 16);
    int32_t b0 = (int16_t)(b & 0xFFFFu);
    int32_t b1 = (int16_t)(b >> 16);
    int64_t sum = (int64_t)a0 * b0 + (int64_t)a1 * b1 + acc;

    return (int32_t)sum;
}
#endif

#if DDC_HAVE_CMSIS_DSP
#define DDC_SMLAD(a, b, acc) \
    ((int32_t)__SMLAD((uint32_t)(a), (uint32_t)(b), (uint32_t)(acc)))
#else
#define DDC_SMLAD(a, b, acc) \
    ddc_smlad((uint32_t)(a), (uint32_t)(b), (int32_t)(acc))
#endif

/* ------------------------------------------------------------------------- */
/* CIC accelerator                                                           */
/* ------------------------------------------------------------------------- */
/*
 * One NCO/2 + CIC input sample.  "sgn" is a compile-time +1 or -1 literal,
 * so the compiler folds it into an add or a subtract.  The NCO never uses a
 * multiplication or a lookup table.
 *
 * The accumulator variables are uint32_t on purpose.  A CIC integrator is
 * not bounded by the filter's DC gain: even a one-LSB residual ADC offset
 * makes the second integrator grow without limit.  Unsigned arithmetic wraps
 * modulo 2^32, which is exactly the two's-complement behaviour a CIC needs;
 * the comb differences below recover the true signed result as long as it
 * fits in int32 (it does: |CIC output| <= 100 * 2048).
 *
 * This is the 2-stage CIC.  The /10 timing is unchanged: each group still
 * consumes ten NCO/2 samples and produces one output, but only two
 * integrator updates and two comb stages remain.
 *
 * "stride" is the distance, in uint16_t units, between two consecutive
 * samples of the same NCO/2 component:
 *      2 = one channel stored contiguously
 *          (I samples at 0,2,4...; Q samples at 1,3,5...)
 *      4 = two channels interleaved in one buffer
 *          (I samples at lane+0,4,8...; Q samples at lane+2,6,10...)
 * The callers pass a compile-time constant, and the stage kernel is inlined,
 * so every offset below folds into a constant load displacement.
 */
#define DDC_CIC_ADD(pp, idx, stride, sgn)                   \
    do                                                      \
    {                                                       \
        int32_t ddc_v_ =                                    \
            (int32_t)(pp)[(idx) * (stride)] - adc_offset;   \
        u1 += (uint32_t)((sgn) * ddc_v_);                   \
        u2 += u1;                                           \
    } while (0)

/*
 * One CIC output group: ten NCO/2 samples of one component (= 20 ADC
 * samples of this channel), then the two comb stages and the scaling into
 * the FIR history.  This is the CIC /10 decimation for the I/Q stream.
 *
 * For a 12-bit ADC input the CIC output after the >>3 scaling is bounded by
 * +/-25,600 (the two-stage CIC has gain 100 and the alternating NCO signs
 * split the triangular impulse response into two equal halves of 50).  The
 * value therefore always fits int16_t, so no saturation check is needed
 * here.  Removing that check saves a compare/branch per output sample.
 */
#define DDC_CIC_GROUP(first_sign, out_idx, stride)        \
    do                                                    \
    {                                                     \
        DDC_CIC_ADD(p, 0, stride, +(first_sign));         \
        DDC_CIC_ADD(p, 1, stride, -(first_sign));         \
        DDC_CIC_ADD(p, 2, stride, +(first_sign));         \
        DDC_CIC_ADD(p, 3, stride, -(first_sign));         \
        DDC_CIC_ADD(p, 4, stride, +(first_sign));         \
        DDC_CIC_ADD(p, 5, stride, -(first_sign));         \
        DDC_CIC_ADD(p, 6, stride, +(first_sign));         \
        DDC_CIC_ADD(p, 7, stride, -(first_sign));         \
        DDC_CIC_ADD(p, 8, stride, +(first_sign));         \
        DDC_CIC_ADD(p, 9, stride, -(first_sign));         \
                                                          \
        p += DDC_CIC_DECIM * (stride);                    \
                                                          \
        {                                                 \
            uint32_t c1 = u2 - ud1;  ud1 = u2;            \
            uint32_t c2 = c1 - ud2;  ud2 = c1;            \
            int32_t  y  = (int32_t)c2;                    \
            int32_t  v  = (y + (1 << (DDC_CIC_TO_FIR_SHIFT - 1))) \
                          >> DDC_CIC_TO_FIR_SHIFT;        \
            cic_dst[(out_idx)] = (int16_t)v;              \
        }                                                 \
    } while (0)

#if DDC_CIC_UNROLL == 1
#define DDC_CIC_RUN(first_sign, stride)                   \
    do                                                    \
    {                                                     \
        for (g = 0; g < DDC_CIC_OUTPUT_SAMPLES; g++)      \
        {                                                 \
            DDC_CIC_GROUP(first_sign, g, stride);         \
        }                                                 \
    } while (0)
#elif DDC_CIC_UNROLL == 2
#define DDC_CIC_RUN(first_sign, stride)                   \
    do                                                    \
    {                                                     \
        for (g = 0; g < DDC_CIC_OUTPUT_SAMPLES; g += 2)   \
        {                                                 \
            DDC_CIC_GROUP(first_sign, g, stride);         \
            DDC_CIC_GROUP(first_sign, g + 1, stride);     \
        }                                                 \
    } while (0)
#elif DDC_CIC_UNROLL == 4
#define DDC_CIC_RUN(first_sign, stride)                   \
    do                                                    \
    {                                                     \
        for (g = 0; g < DDC_CIC_OUTPUT_SAMPLES; g += 4)   \
        {                                                 \
            DDC_CIC_GROUP(first_sign, g, stride);         \
            DDC_CIC_GROUP(first_sign, g + 1, stride);     \
            DDC_CIC_GROUP(first_sign, g + 2, stride);     \
            DDC_CIC_GROUP(first_sign, g + 3, stride);     \
        }                                                 \
    } while (0)
#endif

#if DDC_CIC_BLOCK_UPDATE
/*
 * 10-sample block update of the two-stage integrator.
 *
 * a_i = s_i * (ADC_i - offset), i = 1..10
 *   u1' = U1 + sum(a_i)
 *   u2' = U2 + 10*U1 + sum((11-i)*a_i)
 *
 * This is algebraically identical to the sample-by-sample cascade modulo
 * 2^32.  sum and wsum are unsigned so the wrap behaviour matches; the two
 * accumulation chains are independent, which lets the CPU overlap them.
 */
#define DDC_CIC_BLOCK_TERM(idx, sgn, weight, stride)          \
    do                                                        \
    {                                                         \
        int32_t ddc_v_ =                                      \
            (int32_t)(p)[(idx) * (stride)] - adc_offset;      \
        sum  += (uint32_t)((sgn) * ddc_v_);                   \
        wsum += (uint32_t)((sgn) * (weight) * ddc_v_);        \
    } while (0)

#define DDC_CIC_BLOCK_GROUP(first_sign, stride)               \
    do                                                        \
    {                                                         \
        uint32_t sum = 0;                                     \
        uint32_t wsum = 0;                                    \
        uint32_t u1_old = u1;                                 \
        DDC_CIC_BLOCK_TERM(0, +(first_sign), 10, stride);     \
        DDC_CIC_BLOCK_TERM(1, -(first_sign),  9, stride);     \
        DDC_CIC_BLOCK_TERM(2, +(first_sign),  8, stride);     \
        DDC_CIC_BLOCK_TERM(3, -(first_sign),  7, stride);     \
        DDC_CIC_BLOCK_TERM(4, +(first_sign),  6, stride);     \
        DDC_CIC_BLOCK_TERM(5, -(first_sign),  5, stride);     \
        DDC_CIC_BLOCK_TERM(6, +(first_sign),  4, stride);     \
        DDC_CIC_BLOCK_TERM(7, -(first_sign),  3, stride);     \
        DDC_CIC_BLOCK_TERM(8, +(first_sign),  2, stride);     \
        DDC_CIC_BLOCK_TERM(9, -(first_sign),  1, stride);     \
        p += DDC_CIC_DECIM * (stride);                        \
        u1 = u1_old + sum;                                    \
        u2 = u2 + 10u * u1_old + wsum;                        \
        {                                                     \
            uint32_t c1 = u2 - ud1;  ud1 = u2;                \
            uint32_t c2 = c1 - ud2;  ud2 = c1;                \
            int32_t  y  = (int32_t)c2;                        \
            int32_t  v  = (y + (1 << (DDC_CIC_TO_FIR_SHIFT - 1))) \
                          >> DDC_CIC_TO_FIR_SHIFT;            \
            cic_dst[g] = (int16_t)v;                          \
        }                                                     \
    } while (0)

#define DDC_CIC_BLOCK_RUN(first_sign, stride)                 \
    do                                                        \
    {                                                         \
        for (g = 0; g < DDC_CIC_OUTPUT_SAMPLES; g++)          \
        {                                                     \
            DDC_CIC_BLOCK_GROUP(first_sign, stride);          \
        }                                                     \
    } while (0)
#endif /* DDC_CIC_BLOCK_UPDATE */

/* ------------------------------------------------------------------------- */
/* FIR accelerator                                                           */
/* ------------------------------------------------------------------------- */
/*
 * One 49-tap symmetric FIR output, single-output form.
 *
 * x[0]  .. x[23] : forward half, 12 SMLAD pairs, q[0] .. q[23]
 * x[24] .. x[47] : reverse half, 12 SMLAD pairs, q[24] .. q[47]
 * x[48]          : centre/edge tap q[0] * x[n], added separately
 *
 * The forward and reverse halves are separate SMLAD streams; each SMLAD
 * covers two adjacent taps and accumulates into a signed 32-bit result.
 * Every 32-bit sample load is word aligned
 * because the window starts at an even index and the history is aligned.
 */
#if !DDC_FIR_ENGINE_CMSIS
static inline __attribute__((always_inline))
int16_t ddc_fir_quantize(int32_t acc)
{
    int32_t y = (acc + (1 << (DDC_FIR_OUT_SHIFT - 1)))
                >> DDC_FIR_OUT_SHIFT;

    /*
     * With the 49-tap table the worst-case FIR output magnitude is
     * 2,001,689,600 >> 19 ~= 3,817, so the result cannot leave int16_t.
     */
    return (int16_t)y;
}

static inline __attribute__((always_inline))
int16_t ddc_fir_output1(const int16_t *x)
{
    int32_t acc = 0;
    int k;

    DDC_FIR_UNROLL_PRAGMA
    for (k = 0; k < DDC_FIR_PAIRS; k++)
    {
        acc = DDC_SMLAD(ddc_fir_pair_fwd[k], ddc_ld32(x + 2 * k), acc);
        acc = DDC_SMLAD(ddc_fir_pair_rev[k], ddc_ld32(x + DDC_FIR_CENTER + 2 * k), acc);
    }

    acc += (int32_t)ddc_fir_coef[0] * (int32_t)x[DDC_FIR_TAPS - 1];

    return ddc_fir_quantize(acc);
}

/*
 * Dual-output form: two adjacent outputs share each coefficient pair load
 * and each loop iteration.  The arithmetic is identical to two calls of
 * ddc_fir_output1(); only the load schedule and loop control are shared.
 * This cuts the FIR instruction count by roughly 14% on Cortex-M4.
 */
static inline __attribute__((always_inline))
void ddc_fir_output2(const int16_t *x0, const int16_t *x1,
                     int16_t *y0, int16_t *y1)
{
    int32_t acc0 = 0;
    int32_t acc1 = 0;
    int k;

    DDC_FIR_UNROLL_PRAGMA
    for (k = 0; k < DDC_FIR_PAIRS; k++)
    {
        uint32_t cf = ddc_fir_pair_fwd[k];
        uint32_t cr = ddc_fir_pair_rev[k];

        acc0 = DDC_SMLAD(cf, ddc_ld32(x0 + 2 * k), acc0);
        acc1 = DDC_SMLAD(cf, ddc_ld32(x1 + 2 * k), acc1);
        acc0 = DDC_SMLAD(cr, ddc_ld32(x0 + DDC_FIR_CENTER + 2 * k), acc0);
        acc1 = DDC_SMLAD(cr, ddc_ld32(x1 + DDC_FIR_CENTER + 2 * k), acc1);
    }

    acc0 += (int32_t)ddc_fir_coef[0] * (int32_t)x0[DDC_FIR_TAPS - 1];
    acc1 += (int32_t)ddc_fir_coef[0] * (int32_t)x1[DDC_FIR_TAPS - 1];

    *y0 = ddc_fir_quantize(acc0);
    *y1 = ddc_fir_quantize(acc1);
}

#if DDC_FIR_QUAD_OUTPUT && (DDC_FIR_TAPS == 49)
/*
 * Four-output form.  Four adjacent outputs use windows that are offset by
 * one 32-bit sample pair per output.  The forward half therefore needs the
 * 15 words W[0..14] and the reverse half the 15 words W[12..26]; the two
 * ranges overlap in W[12..14].  A four-word sliding register window loads
 * each of the 27 unique words exactly once, and each coefficient pair is
 * loaded once for four MACs.  The centre samples are already available as
 * the low halves of W[24..26], except for the fourth output.
 */
#define DDC_FIR4_ACC(coefs, k, a, b, c, d)             \
    do                                                 \
    {                                                  \
        uint32_t ddc_c_ = (coefs)[(k)];                \
        acc0 = DDC_SMLAD(ddc_c_, (a), acc0);           \
        acc1 = DDC_SMLAD(ddc_c_, (b), acc1);           \
        acc2 = DDC_SMLAD(ddc_c_, (c), acc2);           \
        acc3 = DDC_SMLAD(ddc_c_, (d), acc3);           \
    } while (0)

#define DDC_FIR4_STEP(coefs, k, a, b, c, d, load_off)  \
    do                                                 \
    {                                                  \
        DDC_FIR4_ACC(coefs, k, a, b, c, d);            \
        (a) = ddc_ld32(x + (load_off));                \
    } while (0)

#define DDC_FIR4_FWD(k, a, b, c, d)                    \
    DDC_FIR4_STEP(ddc_fir_pair_fwd, k, a, b, c, d,     \
                  (2 * ((k) + 4)))
#define DDC_FIR4_REV(k, a, b, c, d)                    \
    DDC_FIR4_STEP(ddc_fir_pair_rev, k, a, b, c, d,     \
                  (2 * (16 + (k))))

static inline __attribute__((always_inline))
void ddc_fir_output4(const int16_t *x, int16_t *y)
{
    int32_t acc0 = 0;
    int32_t acc1 = 0;
    int32_t acc2 = 0;
    int32_t acc3 = 0;
    uint32_t a = ddc_ld32(x + 0);
    uint32_t b = ddc_ld32(x + 2);
    uint32_t c = ddc_ld32(x + 4);
    uint32_t d = ddc_ld32(x + 6);

    DDC_FIR4_FWD(0,  a, b, c, d);
    DDC_FIR4_FWD(1,  b, c, d, a);
    DDC_FIR4_FWD(2,  c, d, a, b);
    DDC_FIR4_FWD(3,  d, a, b, c);
    DDC_FIR4_FWD(4,  a, b, c, d);
    DDC_FIR4_FWD(5,  b, c, d, a);
    DDC_FIR4_FWD(6,  c, d, a, b);
    DDC_FIR4_FWD(7,  d, a, b, c);
    DDC_FIR4_FWD(8,  a, b, c, d);
    DDC_FIR4_FWD(9,  b, c, d, a);
    DDC_FIR4_FWD(10, c, d, a, b);
    DDC_FIR4_ACC(ddc_fir_pair_fwd, 11, d, a, b, c);

    /* After the forward pass a,b,c hold W[12],W[13],W[14]. */
    d = ddc_ld32(x + 2 * 15);

    DDC_FIR4_REV(0,  a, b, c, d);
    DDC_FIR4_REV(1,  b, c, d, a);
    DDC_FIR4_REV(2,  c, d, a, b);
    DDC_FIR4_REV(3,  d, a, b, c);
    DDC_FIR4_REV(4,  a, b, c, d);
    DDC_FIR4_REV(5,  b, c, d, a);
    DDC_FIR4_REV(6,  c, d, a, b);
    DDC_FIR4_REV(7,  d, a, b, c);
    DDC_FIR4_REV(8,  a, b, c, d);
    DDC_FIR4_REV(9,  b, c, d, a);
    DDC_FIR4_REV(10, c, d, a, b);
    DDC_FIR4_ACC(ddc_fir_pair_rev, 11, d, a, b, c);

    /* Low halves of W[24..26] are x[48], x[50], x[52]. */
    acc0 += (int32_t)ddc_fir_coef[0] * (int32_t)(int16_t)a;
    acc1 += (int32_t)ddc_fir_coef[0] * (int32_t)(int16_t)b;
    acc2 += (int32_t)ddc_fir_coef[0] * (int32_t)(int16_t)c;
    acc3 += (int32_t)ddc_fir_coef[0] * (int32_t)x[54];

    y[0] = ddc_fir_quantize(acc0);
    y[1] = ddc_fir_quantize(acc1);
    y[2] = ddc_fir_quantize(acc2);
    y[3] = ddc_fir_quantize(acc3);
}

#undef DDC_FIR4_ACC
#undef DDC_FIR4_STEP
#undef DDC_FIR4_FWD
#undef DDC_FIR4_REV
#endif /* DDC_FIR_QUAD_OUTPUT && (DDC_FIR_TAPS == 49) */

static inline void ddc_fir_run(const int16_t *hist, int16_t *out)
{
    int j;

#if DDC_FIR_QUAD_OUTPUT && (DDC_FIR_TAPS == 49)
    for (j = 0; j < DDC_OUTPUT_SAMPLES; j += 4)
    {
        ddc_fir_output4(hist + 2 + 2 * j, &out[j]);
    }
#elif DDC_FIR_DUAL_OUTPUT
    for (j = 0; j < DDC_OUTPUT_SAMPLES; j += 2)
    {
        /* output j sees x[2j-80] .. x[2j]; the window starts at 2 + 2j */
        ddc_fir_output2(hist + 2 + 2 * j,
                        hist + 2 + 2 * (j + 1),
                        &out[j],
                        &out[j + 1]);
    }
#else
    for (j = 0; j < DDC_OUTPUT_SAMPLES; j++)
    {
        out[j] = ddc_fir_output1(hist + 2 + 2 * j);
    }
#endif
}

/*
 * Retain the newest 50 samples for the next block.  The source starts 32
 * samples into the buffer and the destination is the front; the regions
 * overlap, so the copy is performed forwards (destination below source),
 * which is safe.  The loop is deliberately not written as memcpy().
 */
static inline __attribute__((always_inline)) void ddc_fir_compact(int16_t *hist)
{
    /*
     * Volatile prevents the compiler from replacing the overlapping copy
     * with a call to memmove()/memcpy(); the explicit word loop is much
     * cheaper for this fixed 100-byte size on Cortex-M4.
     */
    volatile uint32_t *dst = (volatile uint32_t *)(void *)hist;
    const uint32_t *src =
        (const uint32_t *)(const void *)(hist + DDC_FIR_COMPACT_SRC);
    int k;

    for (k = 0; k < (DDC_FIR_KEEP / 2); k++)
    {
        dst[k] = src[k];
    }
}
#endif /* !DDC_FIR_ENGINE_CMSIS */

/* ------------------------------------------------------------------------- */
/* DDC stages                                                                */
/* ------------------------------------------------------------------------- */
/*
 * Stage 1 + 2 for one ADC channel: NCO (Fs/4) /2 and the 2-stage CIC /10.
 * The I and Q components are processed separately so that only four 32-bit
 * state variables are live at a time.  A combined I/Q loop was prototyped
 * and measured slightly slower because of register pressure.
 *
 * "in" is the first sample of this channel's NCO/2 input.  "stride" is the
 * uint16_t step between consecutive NCO/2 samples of one component: 2 for
 * a contiguous per-channel array, 4 for a two-channel interleaved ADC
 * buffer.  The caller always supplies a compile-time constant.
 */
DDC_STAGE_SPEC void ddc_cic_channel(ddc_channel_state_t *st,
                                    const uint16_t *in,
                                    int stride)
{
    int comp;

    for (comp = 0; comp < 2; comp++)
    {
        uint32_t u1 = (uint32_t)st->cic_integrator[comp][0];
        uint32_t u2 = (uint32_t)st->cic_integrator[comp][1];
        uint32_t ud1 = (uint32_t)st->cic_comb_delay[comp][0];
        uint32_t ud2 = (uint32_t)st->cic_comb_delay[comp][1];
#if DDC_FIR_ENGINE_CMSIS
        int16_t *cic_dst = st->fir_in[comp];
#else
        int16_t *cic_dst = st->fir_history[comp] + DDC_FIR_NEW_OFFSET;
#endif
        /* I: even samples, Q: odd samples; comp * stride/2 selects I or Q. */
        const uint16_t *p = in + comp * (stride >> 1);
#if DDC_CIC_OFFSET_SUBTRACT
        const int32_t adc_offset = (int32_t)DDC_ADC_OFFSET;
#else
        const int32_t adc_offset = 0;
#endif
        int g;

        /*
         * I[m] = (-1)^m x[2m]      -> first I sign is +
         * Q[m] = -(-1)^m x[2m+1]   -> first Q sign is -
         */
#if DDC_CIC_BLOCK_UPDATE
        if (comp == 0)
        {
            DDC_CIC_BLOCK_RUN(+1, stride);
        }
        else
        {
            DDC_CIC_BLOCK_RUN(-1, stride);
        }
#else
        if (comp == 0)
        {
            DDC_CIC_RUN(+1, stride);
        }
        else
        {
            DDC_CIC_RUN(-1, stride);
        }
#endif

        st->cic_integrator[comp][0] = (int32_t)u1;
        st->cic_integrator[comp][1] = (int32_t)u2;
        st->cic_comb_delay[comp][0] = (int32_t)ud1;
        st->cic_comb_delay[comp][1] = (int32_t)ud2;
    }
}

/* Stage 3 for one ADC channel: 49-tap FIR /2, I and Q. */
DDC_STAGE_SPEC void ddc_fir_channel(ddc_channel_state_t *st, ddc_iq_t *out)
{
    int16_t fir_i[DDC_OUTPUT_SAMPLES];
    int16_t fir_q[DDC_OUTPUT_SAMPLES];
    int j;

#if DDC_FIR_ENGINE_CMSIS
    arm_fir_decimate_instance_q15 inst;

    inst.M = DDC_FIR_DECIM;
    inst.numTaps = DDC_FIR_TAPS;
    inst.pCoeffs = ddc_fir_coef_rev;

    inst.pState = st->fir_history[0];
    arm_fir_decimate_q15(&inst, st->fir_in[0], fir_i, DDC_CIC_OUTPUT_SAMPLES);

    inst.pState = st->fir_history[1];
    arm_fir_decimate_q15(&inst, st->fir_in[1], fir_q, DDC_CIC_OUTPUT_SAMPLES);
#else
    ddc_fir_run(st->fir_history[0], fir_i);
    ddc_fir_run(st->fir_history[1], fir_q);
#endif

    for (j = 0; j < DDC_OUTPUT_SAMPLES; j++)
    {
        out[j].i = fir_i[j];
        out[j].q = fir_q[j];
    }
}

DDC_STAGE_SPEC void ddc_fir_compact_channel(ddc_channel_state_t *st)
{
#if DDC_FIR_ENGINE_CMSIS
    (void)st;   /* arm_fir_decimate_q15 compacts its own state buffer */
#else
    ddc_fir_compact(st->fir_history[0]);
    ddc_fir_compact(st->fir_history[1]);
#endif
}

/* ------------------------------------------------------------------------- */
/* Public API                                                                */
/* ------------------------------------------------------------------------- */
void DDC_Init(ddc_state_t *state)
{
    /*
     * Clear every phase, integrator, comb delay and FIR history sample.
     * Volatile word stores keep the compiler from turning this one-time
     * initialisation into a library memset() call; the loop is also
     * independent of the field layout.
     */
    volatile uint32_t *p;
    size_t n;

    if (state == NULL)
    {
        return;
    }

    p = (volatile uint32_t *)(void *)state;

    for (n = 0; n < (sizeof(*state) / sizeof(uint32_t)); n++)
    {
        p[n] = 0;
    }

#if DDC_FIR_ENGINE_CMSIS
    /*
     * arm_fir_decimate_q15 expects the coefficient array in time-reversed
     * order.  Build it once from the single Q15 source table.
     */
    {
        int i;

        for (i = 0; i < DDC_FIR_TAPS; i++)
        {
            ddc_fir_coef_rev[i] = ddc_fir_coef[DDC_FIR_TAPS - 1 - i];
        }
    }
#endif
}

void DDC_Process(
    ddc_state_t *state,
    const uint16_t input[DDC_CHANNELS][DDC_INPUT_SAMPLES],
    ddc_iq_t output[DDC_CHANNELS][DDC_OUTPUT_SAMPLES])
{
    int ch;

    if (state == NULL || input == NULL || output == NULL)
    {
        return;
    }

    for (ch = 0; ch < DDC_CHANNELS; ch++)
    {
        ddc_cic_channel(&state->channel[ch], input[ch], 2);
        ddc_fir_channel(&state->channel[ch], output[ch]);
        ddc_fir_compact_channel(&state->channel[ch]);
    }

    /*
     * Every phase returns to its entry value because the block sizes are
     * integer multiples of the decimation factors:
     *      NCO   : 640 mod 4  = 0
     *      CIC   : 320 mod 10 = 0
     *      FIR   :  32 mod 2  = 0
     * The fields remain part of the state for future variable-length
     * block support; DDC_Init() establishes the zero phase assumed by
     * the fast paths above.
     */
}

void DDC_ProcessInterleaved(
    ddc_state_t *state,
    const uint16_t *input_ch01,
    const uint16_t *input_ch23,
    ddc_iq_t output[DDC_CHANNELS][DDC_OUTPUT_SAMPLES])
{
    const uint16_t *pair[2];
    int p;
    int lane;

    if (state == NULL || input_ch01 == NULL || input_ch23 == NULL ||
        output == NULL)
    {
        return;
    }

    /*
     * Each ADC buffer holds two channels interleaved by sample:
     *     buffer[2 * n + lane] = channel (2 * p + lane), sample n
     * so one lane is read with a stride of 4 uint16_t per NCO/2 sample.
     * No de-interleaving copy is needed; the CIC reads the buffer directly.
     */
    pair[0] = input_ch01;
    pair[1] = input_ch23;

    for (p = 0; p < 2; p++)
    {
        for (lane = 0; lane < 2; lane++)
        {
            int ch = 2 * p + lane;

            ddc_cic_channel(&state->channel[ch], pair[p] + lane, 4);
            ddc_fir_channel(&state->channel[ch], output[ch]);
            ddc_fir_compact_channel(&state->channel[ch]);
        }
    }
}

/* ------------------------------------------------------------------------- */
/* 102-tap +/-1 BPSK matched filter                                          */
/* ------------------------------------------------------------------------- */
/*
 * Two implementations are selected at compile time from mf_code.h:
 *
 *   - If the 102-chip code is two repetitions of the same 51-chip sequence,
 *     MF_CODE_IS_REPEATED_51 is true and MF_Process() uses the much cheaper
 *     51-tap kernel plus a 51-sample delay (y[n] = z[n] + z[n-51]).
 *   - Otherwise the generic 102-tap kernel in mf_kernel.inc processes all
 *     taps.  It is written in assembly so that the +/-1 coefficients, the
 *     load reuse between consecutive output samples and the accumulation
 *     order are explicit.  The code bits are passed to the assembler, which
 *     selects the final SMLAD/SMLSD instruction form from those bits.
 *
 * Changing mf_code.h does not require editing either kernel.
 */
#if defined(__arm__)
#define MF_ASM_STR_(x)  #x
#define MF_ASM_STR(x)   MF_ASM_STR_(x)

__asm__(
    ".equ MF_CODE_W0, " MF_ASM_STR(MF_BPSK_CODE_BITS_W0) "\n"
    ".equ MF_CODE_W1, " MF_ASM_STR(MF_BPSK_CODE_BITS_W1) "\n"
    ".equ MF_CODE_W2, " MF_ASM_STR(MF_BPSK_CODE_BITS_W2) "\n"
    ".equ MF_CODE_W3, " MF_ASM_STR(MF_BPSK_CODE_BITS_W3) "\n"
    ".equ MF_ASM_TAPS, " MF_ASM_STR(MF_TAPS) "\n"
    ".equ MF_ASM_HISTORY_LEN, " MF_ASM_STR(MF_HISTORY_LEN) "\n"
    ".include \"mf_kernel.inc\"\n"
);

extern void mf_process_component_asm(const int16_t *hist, int32_t *out);
extern void mf_load_block_asm(
    mf_state_t *state,
    const ddc_iq_t input[DDC_CHANNELS][DDC_OUTPUT_SAMPLES],
    uint32_t offset);
extern void mf_fold_asm(int16_t *hist_base, uint32_t offset);
extern void mf_copy51_asm(int16_t *dst, const int16_t *src);
extern void mf_mirror_asm(int32_t *src, int32_t *dst);
extern void mf_combine_asm(const int32_t *znew, int32_t *out,
                           const int32_t *zold);
#endif

/*
 * Fold the linear history: hist[offset .. offset+101] -> hist[0 .. 101].
 * Both source and destination are word aligned because the offset is a
 * multiple of 16 samples and the history row has an even length.  This is
 * only called once per MF_BLOCKS calls.  On the Cortex-M4 the copy is done
 * with 8-word LDM/STM chunks in mf_kernel.inc.
 */
static inline void mf_fold(int16_t *hist_base, uint32_t offset)
{
#if defined(__arm__)
    mf_fold_asm(hist_base, offset);
#else
    uint32_t *dst = (uint32_t *)(void *)hist_base;
    const uint32_t *src =
        (const uint32_t *)(const void *)(hist_base + offset);
    int k;

    for (k = 0; k < (MF_TAPS / 2); k++)
    {
        dst[k] = src[k];
    }
#endif
}

static inline void mf_load_block(
    mf_state_t *state,
    const ddc_iq_t input[DDC_CHANNELS][DDC_OUTPUT_SAMPLES])
{
#if defined(__arm__)
    mf_load_block_asm(state, input, state->offset);
#else
    int ch;
    int j;

    for (ch = 0; ch < DDC_CHANNELS; ch++)
    {
        uint32_t off = state->offset + MF_TAPS;
        int16_t *hi = state->hist[ch][0] + off;
        int16_t *hq = state->hist[ch][1] + off;
        const int16_t *src = (const int16_t *)(const void *)&input[ch][0];

        for (j = 0; j < DDC_OUTPUT_SAMPLES; j++)
        {
            uint32_t iq = ddc_ld32(src + 2 * j);

            hi[j] = (int16_t)(iq & 0xFFFFu);
            hq[j] = (int16_t)(iq >> 16);
        }
    }
#endif
}

#if !MF_CODE_IS_REPEATED_51
/*
 * Process one component (I or Q) of one channel: 16 outputs for 102 taps.
 * The Cortex-M4 implementation is the unrolled SMLAD kernel in
 * mf_kernel.inc.  A scalar C version is kept for host-side builds/tests.
 */
static void mf_process_component(int16_t *hist, int32_t *out)
{
#if defined(__arm__)
    mf_process_component_asm(hist, out);
#else
    int j;

    for (j = 0; j < DDC_OUTPUT_SAMPLES; j++)
    {
        int32_t sum = 0;
        int k;

        for (k = 0; k < MF_TAPS; k++)
        {
            uint64_t bits;
            unsigned shift;
            int32_t sign;

            if (k < 64)
            {
                bits = (uint64_t)MF_BPSK_CODE_BITS_LO;
                shift = (unsigned)k;
            }
            else
            {
                bits = (uint64_t)MF_BPSK_CODE_BITS_HI;
                shift = (unsigned)(k - 64);
            }

            sign = ((bits >> shift) & 1u) ? -1 : 1;
            sum += sign * (int32_t)hist[j + MF_TAPS - k];
        }

        out[2 * j] = sum;
    }
#endif
}
#endif /* !MF_CODE_IS_REPEATED_51 */

#if MF_CODE_IS_REPEATED_51
/*
 * Fast path for the common case where the 102-chip sequence is two
 * repetitions of the same 51-chip sequence:
 *
 *     y[n] = sum(k=0..101) c[k] x[n-k] = z[n] + z[n-51]
 *
 * where z is the same sequence applied as a 51-tap filter.  This halves the
 * number of MAC operations.  The 51-tap kernel below is the original
 * compile-time-coefficient kernel, writing 16 contiguous z values.
 */
#define MF51_BIT(k)       ((((uint64_t)(MF_BPSK_CODE_BITS_LO)) >> (k)) & 1u)
#define MF51_SIGN(k)      (MF51_BIT(k) ? (int16_t)-1 : (int16_t)1)
#define MF51_PACK_PAIR(ka, kb)                                \
    ((uint32_t)(uint16_t)MF51_SIGN(ka) |                      \
     ((uint32_t)(uint16_t)MF51_SIGN(kb) << 16))
#define MF51_COEF_EVEN(t) MF51_PACK_PAIR(49 - 2 * (t), 48 - 2 * (t))
#define MF51_COEF_ODD(t)  MF51_PACK_PAIR(50 - 2 * (t), 49 - 2 * (t))

#define MF51_STEP(t)                                          \
    do                                                        \
    {                                                         \
        uint32_t mf51_w0_ = ddc_ld32(p + 2 * (t));            \
        uint32_t mf51_w1_ = ddc_ld32(p + 2 + 2 * (t));        \
        uint32_t mf51_ce_ = MF51_COEF_EVEN(t);                \
        uint32_t mf51_co_ = MF51_COEF_ODD(t);                 \
        acc_e0 = DDC_SMLAD(mf51_ce_, mf51_w0_, acc_e0);       \
        acc_o0 = DDC_SMLAD(mf51_co_, mf51_w0_, acc_o0);       \
        acc_e1 = DDC_SMLAD(mf51_ce_, mf51_w1_, acc_e1);       \
        acc_o1 = DDC_SMLAD(mf51_co_, mf51_w1_, acc_o1);       \
    } while (0)

static __attribute__((noinline)) void mf_process_component_51(
    const int16_t *hist, int32_t *out)
{
    int32_t edge_first = MF51_SIGN(0);
    int32_t edge_last = MF51_SIGN(50);
    int g;

    for (g = 0; g < DDC_OUTPUT_SAMPLES / 4; g++)
    {
        int j0 = 4 * g;
        const int16_t *p = hist + j0 + 2;
        int32_t acc_e0 = 0;
        int32_t acc_o0 = 0;
        int32_t acc_e1 = 0;
        int32_t acc_o1 = 0;

        MF51_STEP(0);
        MF51_STEP(1);
        MF51_STEP(2);
        MF51_STEP(3);
        MF51_STEP(4);
        MF51_STEP(5);
        MF51_STEP(6);
        MF51_STEP(7);
        MF51_STEP(8);
        MF51_STEP(9);
        MF51_STEP(10);
        MF51_STEP(11);
        MF51_STEP(12);
        MF51_STEP(13);
        MF51_STEP(14);
        MF51_STEP(15);
        MF51_STEP(16);
        MF51_STEP(17);
        MF51_STEP(18);
        MF51_STEP(19);
        MF51_STEP(20);
        MF51_STEP(21);
        MF51_STEP(22);
        MF51_STEP(23);
        MF51_STEP(24);

        acc_e0 += edge_last * (int32_t)hist[j0 + 1];
        acc_o0 += edge_first * (int32_t)hist[j0 + 52];
        acc_e1 += edge_last * (int32_t)hist[j0 + 3];
        acc_o1 += edge_first * (int32_t)hist[j0 + 54];

        out[j0 + 0] = acc_e0;
        out[j0 + 1] = acc_o0;
        out[j0 + 2] = acc_e1;
        out[j0 + 3] = acc_o1;
    }
}
#endif /* MF_CODE_IS_REPEATED_51 */

void MF_Init(mf_state_t *state)
{
    volatile uint32_t *p;
    size_t n;

    if (state == NULL)
    {
        return;
    }

    p = (volatile uint32_t *)(void *)state;
    for (n = 0; n < (sizeof(*state) / sizeof(uint32_t)); n++)
    {
        p[n] = 0;
    }
}

void MF_Process(
    mf_state_t *state,
    const ddc_iq_t input[DDC_CHANNELS][DDC_OUTPUT_SAMPLES],
    mf_iq32_t output[DDC_CHANNELS][DDC_OUTPUT_SAMPLES])
{
    int ch;
    uint32_t offset;

    if (state == NULL || input == NULL || output == NULL)
    {
        return;
    }

    offset = state->offset;
    if (offset > (uint32_t)(MF_HISTORY_LEN -
                            (MF_TAPS + DDC_OUTPUT_SAMPLES)))
    {
        for (ch = 0; ch < DDC_CHANNELS; ch++)
        {
            mf_fold(state->hist[ch][0], offset);
            mf_fold(state->hist[ch][1], offset);
        }
        offset = 0;
        state->offset = 0;
    }

    mf_load_block(state, input);

#if MF_CODE_IS_REPEATED_51
    /*
     * The first 51 taps are the code; the next 51 are identical, so the
     * 102-tap result is the 51-tap result plus itself delayed by 51 samples.
     * The 51-tap window starts 51 samples before the new block, which is not
     * word aligned in the 102-tap history; copy it to an aligned stack buffer
     * so the 51-tap kernel keeps its aligned word loads.
     */
    {
        int16_t mf51_tmp[MF_TAPS / 2 + DDC_OUTPUT_SAMPLES]
            __attribute__((aligned(4)));
        uint32_t zpos = state->z_pos;
        const uint32_t zold_step = MF_Z_RING - (MF_TAPS / 2);

        for (ch = 0; ch < DDC_CHANNELS; ch++)
        {
            int comp;

            for (comp = 0; comp < 2; comp++)
            {
                int32_t *zr = state->zhist[ch][comp];
                int32_t *znew = zr + zpos;
                const int16_t *src = state->hist[ch][comp] + offset
                                     + (MF_TAPS / 2);
                int32_t *outp = (comp == 0)
                                    ? &output[ch][0].i
                                    : &output[ch][0].q;
                const int32_t *zold = zr
                    + ((zpos + zold_step) & (MF_Z_RING - 1u));

#if defined(__arm__)
                mf_copy51_asm(mf51_tmp, src);
#else
                memcpy(mf51_tmp, src, sizeof(mf51_tmp));
#endif
                mf_process_component_51(mf51_tmp, znew);

                if (zpos == 0)
                {
#if defined(__arm__)
                    mf_mirror_asm(znew, zr + MF_Z_RING);
#else
                    int j;

                    for (j = 0; j < DDC_OUTPUT_SAMPLES; j++)
                    {
                        zr[MF_Z_RING + j] = znew[j];
                    }
#endif
                }

#if defined(__arm__)
                mf_combine_asm(znew, outp, zold);
#else
                {
                    int j;

                    for (j = 0; j < DDC_OUTPUT_SAMPLES; j++)
                    {
                        outp[2 * j] = znew[j] + zold[j];
                    }
                }
#endif
            }
        }

        state->z_pos = (zpos + DDC_OUTPUT_SAMPLES) & (MF_Z_RING - 1u);
    }
#else
    for (ch = 0; ch < DDC_CHANNELS; ch++)
    {
        mf_process_component(state->hist[ch][0] + offset,
                             &output[ch][0].i);
        mf_process_component(state->hist[ch][1] + offset,
                             &output[ch][0].q);
    }
#endif

    state->offset = offset + DDC_OUTPUT_SAMPLES;
}

/* ------------------------------------------------------------------------- */
/* 16-bit matched-filter output scaling                                      */
/* ------------------------------------------------------------------------- */
#if defined(__arm__)
extern void mf_scale_asm(const mf_iq32_t *input, ddc_iq_t *output);

__asm__(
    ".syntax unified\n"
    ".include \"mf_scale_kernel.inc\"\n"
);
#endif

void MF_Scale(
    const mf_iq32_t input[DDC_CHANNELS][DDC_OUTPUT_SAMPLES],
    ddc_iq_t output[DDC_CHANNELS][DDC_OUTPUT_SAMPLES])
{
    if (input == NULL || output == NULL)
    {
        return;
    }

#if defined(__arm__)
    mf_scale_asm(&input[0][0], &output[0][0]);
#else
    int ch;
    int j;

    for (ch = 0; ch < DDC_CHANNELS; ch++)
    {
        for (j = 0; j < DDC_OUTPUT_SAMPLES; j++)
        {
            output[ch][j].i = (int16_t)(input[ch][j].i >> 4);
            output[ch][j].q = (int16_t)(input[ch][j].q >> 4);
        }
    }
#endif
}

/* ------------------------------------------------------------------------- */
/* Cycle measurement                                                         */
/* ------------------------------------------------------------------------- */
/*
 * DWT CYCCNT on Cortex-M4.  The project's DWT_Init() enables the counter.
 * The macro can be overridden if a different cycle source is used.
 */
#if DDC_HAVE_CMSIS_DSP
#ifndef DDC_CYCCNT
#define DDC_CYCCNT (*(volatile uint32_t *)0xE0001004UL)
#endif
#else
#define DDC_CYCCNT 0U
#endif

static void ddc_bench_channel(ddc_state_t *state, int ch,
                              const uint16_t *in, int stride,
                              ddc_iq_t *out,
                              ddc_bench_cycles_t *cycles)
{
    uint32_t t0 = DDC_CYCCNT;
    uint32_t t1;
    uint32_t t2;
    uint32_t t3;

    ddc_cic_channel(&state->channel[ch], in, stride);
    t1 = DDC_CYCCNT;

    ddc_fir_channel(&state->channel[ch], out);
    t2 = DDC_CYCCNT;

    ddc_fir_compact_channel(&state->channel[ch]);
    t3 = DDC_CYCCNT;

    cycles->nco_cic += t1 - t0;
    cycles->fir += t2 - t1;
    cycles->compact += t3 - t2;
}

void DDC_ProcessBench(
    ddc_state_t *state,
    const uint16_t input[DDC_CHANNELS][DDC_INPUT_SAMPLES],
    ddc_iq_t output[DDC_CHANNELS][DDC_OUTPUT_SAMPLES],
    ddc_bench_cycles_t *cycles)
{
    int ch;
    uint32_t t_start;

    if (cycles == NULL)
    {
        DDC_Process(state, input, output);
        return;
    }

    cycles->nco_cic = 0;
    cycles->fir = 0;
    cycles->compact = 0;
    cycles->total = 0;

    if (state == NULL || input == NULL || output == NULL)
    {
        return;
    }

    t_start = DDC_CYCCNT;

    for (ch = 0; ch < DDC_CHANNELS; ch++)
    {
        ddc_bench_channel(state, ch, input[ch], 2, output[ch], cycles);
    }

    cycles->total = DDC_CYCCNT - t_start;
}

void DDC_ProcessInterleavedBench(
    ddc_state_t *state,
    const uint16_t *input_ch01,
    const uint16_t *input_ch23,
    ddc_iq_t output[DDC_CHANNELS][DDC_OUTPUT_SAMPLES],
    ddc_bench_cycles_t *cycles)
{
    const uint16_t *pair[2];
    int p;
    int lane;
    uint32_t t_start;

    if (cycles == NULL)
    {
        DDC_ProcessInterleaved(state, input_ch01, input_ch23, output);
        return;
    }

    cycles->nco_cic = 0;
    cycles->fir = 0;
    cycles->compact = 0;
    cycles->total = 0;

    if (state == NULL || input_ch01 == NULL || input_ch23 == NULL ||
        output == NULL)
    {
        return;
    }

    pair[0] = input_ch01;
    pair[1] = input_ch23;

    t_start = DDC_CYCCNT;

    for (p = 0; p < 2; p++)
    {
        for (lane = 0; lane < 2; lane++)
        {
            int ch = 2 * p + lane;

            ddc_bench_channel(state, ch, pair[p] + lane, 4, output[ch],
                              cycles);
        }
    }

    cycles->total = DDC_CYCCNT - t_start;
}
