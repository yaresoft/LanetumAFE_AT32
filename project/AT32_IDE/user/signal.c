/*
 * signal.c
 *
 *  Created on: 2026 Dec 5
 *      Author: yiz
 *
 *  Digital Down Converter (DDC) implementation for the AT32F455.
 *
 *      NCO (Fs/4) /2  ->  2-stage CIC /10  ->  81-tap symmetric FIR /2
 *
 *  Processing is fused: the NCO, the /2 separation and the CIC integrators
 *  run in one pass over the 640 input samples, so no 320-sample I/Q
 *  intermediate array is ever stored.  The CIC output is scaled once into
 *  the FIR history and the FIR subsequently produces the 16 complex output
 *  samples.  All arithmetic is integer / fixed point.
 *
 *  The FIR uses the Cortex-M4 SMLALD instruction.  Each SMLALD performs two
 *  signed 16x16 multiplies and adds both products to a 64-bit accumulator,
 *  which matches the 64-bit accumulator required by the specification.
 */

#include "signal.h"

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
 *   custom engine: shift 3 -> +/-25,600, FIR coefficient sum ~41,928,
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
 * The 64-bit accumulator is required in both cases: the custom worst case
 * is about 2.2e9, just above the signed 32-bit range.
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

/* ------------------------------------------------------------------------- */
/* FIR coefficients                                                          */
/* ------------------------------------------------------------------------- */
/*
 * 81-tap linear-phase low-pass, symmetric, signed Q15.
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
 * The transition was deliberately placed at 26 kHz (rather than the 31.25 kHz
 * specification limit) so that the 100 kHz -> 25 kHz decimation alias is
 * attenuated by the FIR instead of falling into the transition band.  The
 * 20 kHz passband requirement is still met with ample margin.
 *
 * Designed by weighted least squares on a dense frequency grid, then
 * quantised to Q15 with S = 41943.04.
 *
 * Achieved (Q15 table, including coefficient quantisation) :
 *      passband ripple   0.098 dB
 *      stopband max     -78.7 dB    (31.25 kHz .. 62.5 kHz)
 *      100 kHz alias    -60.6 dB    (folds to 25 kHz)
 *
 * NOTE: the CIC first-decimation aliases that fold *inside* the 0-20 kHz
 * passband (for example 105 kHz -> 20 kHz) are set by the 2-stage CIC itself
 * and cannot be corrected by the FIR: they are about -29 dB.  The analog
 * anti-alias filter must handle that band.
 *
 * NOTE: q[k] and the two packed pair tables below are generated together.
 * If the filter design or either scaling constant changes, regenerate all
 * three tables.
 */
static DDC_TABLE_CONST int16_t ddc_fir_coef[DDC_FIR_TAPS] DDC_TABLE_ATTR =
{
        -3,    -10,    -13,     -4,     18,     29,      9,    -34,
       -54,    -10,     66,     87,      0,   -120,   -125,     33,
       201,    161,   -102,   -313,   -179,    227,    454,    157,
      -427,   -618,    -60,    731,    794,   -162,  -1189,   -967,
       614,   1935,   1138,  -1608,  -3524,  -1423,   5063,  12391,
     15602,  12391,   5063,  -1423,  -3524,  -1608,   1138,   1935,
       614,   -967,  -1189,   -162,    794,    731,    -60,   -618,
      -427,    157,    454,    227,   -179,   -313,   -102,    161,
       201,     33,   -125,   -120,      0,     87,     66,    -10,
       -54,    -34,      9,     29,     18,     -4,    -13,    -10,
        -3
};

/*
 * Packed coefficient pairs, little-endian: low half = first coefficient.
 *
 * forward half  k = 0..39 : pair_fwd[i] = (q[2i], q[2i+1])
 * reverse half  k = 40..79: pair_rev[i] = (q[40-2i], q[39-2i])
 *
 * The reverse table is stored in reversed pair order so both halves can use
 * SMLALD on naturally ordered sample pairs.
 */
#if DDC_FIR_ENGINE_CMSIS
/*
 * arm_fir_decimate_q15 expects the coefficients in time-reversed order:
 * {q[80], q[79], ..., q[0]}.  Filled in DDC_Init(); kept in SRAM because it
 * is read once per tap per output.
 */
static int16_t ddc_fir_coef_rev[DDC_FIR_TAPS];
#else
static DDC_TABLE_CONST uint32_t ddc_fir_pair_fwd[DDC_FIR_PAIRS] DDC_TABLE_ATTR =
{
    0xFFF6FFFDU, 0xFFFCFFF3U, 0x001D0012U, 0xFFDE0009U,
    0xFFF6FFCAU, 0x00570042U, 0xFF880000U, 0x0021FF83U,
    0x00A100C9U, 0xFEC7FF9AU, 0x00E3FF4DU, 0x009D01C6U,
    0xFD96FE55U, 0x02DBFFC4U, 0xFF5E031AU, 0xFC39FB5BU,
    0x078F0266U, 0xF9B80472U, 0xFA71F23CU, 0x306713C7U
};

static DDC_TABLE_CONST uint32_t ddc_fir_pair_rev[DDC_FIR_PAIRS] DDC_TABLE_ATTR =
{
    0x30673CF2U, 0xFA7113C7U, 0xF9B8F23CU, 0x078F0472U,
    0xFC390266U, 0xFF5EFB5BU, 0x02DB031AU, 0xFD96FFC4U,
    0x009DFE55U, 0x00E301C6U, 0xFEC7FF4DU, 0x00A1FF9AU,
    0x002100C9U, 0xFF88FF83U, 0x00570000U, 0xFFF60042U,
    0xFFDEFFCAU, 0x001D0009U, 0xFFFC0012U, 0xFFF6FFF3U
};
#endif /* DDC_FIR_ENGINE_CMSIS */
ddc_state_t ddc_state;

/* ------------------------------------------------------------------------- */
/* Small helpers                                                             */
/* ------------------------------------------------------------------------- */
static inline int16_t ddc_sat16(int32_t v)
{
    if (v > 32767)
    {
        return (int16_t)32767;
    }
    if (v < -32768)
    {
        return (int16_t)-32768;
    }
    return (int16_t)v;
}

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
static inline uint64_t ddc_smlald(uint32_t a, uint32_t b, uint64_t acc)
{
    int32_t a0 = (int16_t)(a & 0xFFFFu);
    int32_t a1 = (int16_t)(a >> 16);
    int32_t b0 = (int16_t)(b & 0xFFFFu);
    int32_t b1 = (int16_t)(b >> 16);

    return acc + (uint64_t)((int64_t)a0 * b0 + (int64_t)a1 * b1);
}
#endif

#if DDC_HAVE_CMSIS_DSP
#define DDC_SMLALD(a, b, acc) \
    __SMLALD((uint32_t)(a), (uint32_t)(b), (uint64_t)(acc))
#else
#define DDC_SMLALD(a, b, acc) \
    ddc_smlald((uint32_t)(a), (uint32_t)(b), (uint64_t)(acc))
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
 */
#define DDC_CIC_ADD(pp, idx, sgn)                           \
    do                                                      \
    {                                                       \
        int32_t ddc_v_ = (int32_t)(pp)[(idx)] - adc_offset; \
        u1 += (uint32_t)((sgn) * ddc_v_);                   \
        u2 += u1;                                           \
    } while (0)

/*
 * One CIC output group: ten NCO/2 samples of one component (= 20 ADC
 * samples), then the two comb stages and the /8 scaling into the FIR
 * history.  This is the CIC /10 decimation for the I/Q stream.
 */
#define DDC_CIC_GROUP(first_sign)                         \
    do                                                    \
    {                                                     \
        DDC_CIC_ADD(p,  0, +(first_sign));                \
        DDC_CIC_ADD(p,  2, -(first_sign));                \
        DDC_CIC_ADD(p,  4, +(first_sign));                \
        DDC_CIC_ADD(p,  6, -(first_sign));                \
        DDC_CIC_ADD(p,  8, +(first_sign));                \
        DDC_CIC_ADD(p, 10, -(first_sign));                \
        DDC_CIC_ADD(p, 12, +(first_sign));                \
        DDC_CIC_ADD(p, 14, -(first_sign));                \
        DDC_CIC_ADD(p, 16, +(first_sign));                \
        DDC_CIC_ADD(p, 18, -(first_sign));                \
                                                          \
        p += 2 * DDC_CIC_DECIM;                           \
                                                          \
        {                                                 \
            uint32_t c1 = u2 - ud1;  ud1 = u2;            \
            uint32_t c2 = c1 - ud2;  ud2 = c1;            \
            int32_t  y  = (int32_t)c2;                    \
            int32_t  v  = (y + (1 << (DDC_CIC_TO_FIR_SHIFT - 1))) \
                          >> DDC_CIC_TO_FIR_SHIFT;        \
            cic_dst[g] = ddc_sat16(v);                    \
        }                                                 \
    } while (0)

#define DDC_CIC_RUN(first_sign)                           \
    do                                                    \
    {                                                     \
        for (g = 0; g < DDC_CIC_OUTPUT_SAMPLES; g++)      \
        {                                                 \
            DDC_CIC_GROUP(first_sign);                    \
        }                                                 \
    } while (0)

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
#define DDC_CIC_BLOCK_TERM(idx, sgn, weight)                  \
    do                                                        \
    {                                                         \
        int32_t ddc_v_ = (int32_t)(p)[(idx)] - adc_offset;    \
        sum  += (uint32_t)((sgn) * ddc_v_);                   \
        wsum += (uint32_t)((sgn) * (weight) * ddc_v_);        \
    } while (0)

#define DDC_CIC_BLOCK_GROUP(first_sign)                       \
    do                                                        \
    {                                                         \
        uint32_t sum = 0;                                     \
        uint32_t wsum = 0;                                    \
        uint32_t u1_old = u1;                                 \
        DDC_CIC_BLOCK_TERM(0,  +(first_sign), 10);            \
        DDC_CIC_BLOCK_TERM(2,  -(first_sign),  9);            \
        DDC_CIC_BLOCK_TERM(4,  +(first_sign),  8);            \
        DDC_CIC_BLOCK_TERM(6,  -(first_sign),  7);            \
        DDC_CIC_BLOCK_TERM(8,  +(first_sign),  6);            \
        DDC_CIC_BLOCK_TERM(10, -(first_sign),  5);            \
        DDC_CIC_BLOCK_TERM(12, +(first_sign),  4);            \
        DDC_CIC_BLOCK_TERM(14, -(first_sign),  3);            \
        DDC_CIC_BLOCK_TERM(16, +(first_sign),  2);            \
        DDC_CIC_BLOCK_TERM(18, -(first_sign),  1);            \
        p += 2 * DDC_CIC_DECIM;                               \
        u1 = u1_old + sum;                                    \
        u2 = u2 + 10u * u1_old + wsum;                        \
        {                                                     \
            uint32_t c1 = u2 - ud1;  ud1 = u2;                \
            uint32_t c2 = c1 - ud2;  ud2 = c1;                \
            int32_t  y  = (int32_t)c2;                        \
            int32_t  v  = (y + (1 << (DDC_CIC_TO_FIR_SHIFT - 1))) \
                          >> DDC_CIC_TO_FIR_SHIFT;            \
            cic_dst[g] = ddc_sat16(v);                        \
        }                                                     \
    } while (0)

#define DDC_CIC_BLOCK_RUN(first_sign)                         \
    do                                                        \
    {                                                         \
        for (g = 0; g < DDC_CIC_OUTPUT_SAMPLES; g++)          \
        {                                                     \
            DDC_CIC_BLOCK_GROUP(first_sign);                  \
        }                                                     \
    } while (0)
#endif /* DDC_CIC_BLOCK_UPDATE */

/* ------------------------------------------------------------------------- */
/* FIR accelerator                                                           */
/* ------------------------------------------------------------------------- */
/*
 * One 81-tap symmetric FIR output, single-output form.
 *
 * x[0]   .. x[39]  : forward half, 20 SMLALD pairs, q[0] .. q[39]
 * x[40]  .. x[79]  : reverse half, 20 SMLALD pairs, q[40] .. q[1]
 * x[80]            : centre/edge tap q[0] * x[n]
 *
 * The forward and reverse halves are separate SMLALD streams; each SMLALD
 * covers two adjacent taps.  Every 32-bit sample load is word aligned
 * because the window starts at an even index and the history is aligned.
 */
#if !DDC_FIR_ENGINE_CMSIS
static inline __attribute__((always_inline))
int16_t ddc_fir_quantize(uint64_t acc)
{
    int64_t y = ((int64_t)acc
                 + (int64_t)(1LL << (DDC_FIR_OUT_SHIFT - 1)))
                >> DDC_FIR_OUT_SHIFT;

    if (y > 32767)
    {
        return (int16_t)32767;
    }
    if (y < -32768)
    {
        return (int16_t)-32768;
    }
    return (int16_t)y;
}

static inline __attribute__((always_inline))
int16_t ddc_fir_output1(const int16_t *x)
{
    uint64_t acc = 0;
    int k;

    DDC_FIR_UNROLL_PRAGMA
    for (k = 0; k < DDC_FIR_PAIRS; k++)
    {
        acc = DDC_SMLALD(ddc_fir_pair_fwd[k], ddc_ld32(x + 2 * k), acc);
        acc = DDC_SMLALD(ddc_fir_pair_rev[k], ddc_ld32(x + 40 + 2 * k), acc);
    }

    acc += (uint64_t)((int64_t)ddc_fir_coef[0] * (int64_t)x[80]);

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
    uint64_t acc0 = 0;
    uint64_t acc1 = 0;
    int k;

    DDC_FIR_UNROLL_PRAGMA
    for (k = 0; k < DDC_FIR_PAIRS; k++)
    {
        uint32_t cf = ddc_fir_pair_fwd[k];
        uint32_t cr = ddc_fir_pair_rev[k];

        acc0 = DDC_SMLALD(cf, ddc_ld32(x0 + 2 * k), acc0);
        acc1 = DDC_SMLALD(cf, ddc_ld32(x1 + 2 * k), acc1);
        acc0 = DDC_SMLALD(cr, ddc_ld32(x0 + 40 + 2 * k), acc0);
        acc1 = DDC_SMLALD(cr, ddc_ld32(x1 + 40 + 2 * k), acc1);
    }

    acc0 += (uint64_t)((int64_t)ddc_fir_coef[0] * (int64_t)x0[80]);
    acc1 += (uint64_t)((int64_t)ddc_fir_coef[0] * (int64_t)x1[80]);

    *y0 = ddc_fir_quantize(acc0);
    *y1 = ddc_fir_quantize(acc1);
}

static inline void ddc_fir_run(const int16_t *hist, int16_t *out)
{
    int j;

#if DDC_FIR_DUAL_OUTPUT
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
 * Retain the newest 82 samples for the next block.  The source starts 32
 * samples into the buffer and the destination is the front; the regions
 * overlap, so the copy is performed forwards (destination below source),
 * which is safe.  The loop is deliberately not written as memcpy().
 */
static inline __attribute__((always_inline)) void ddc_fir_compact(int16_t *hist)
{
    /*
     * Volatile prevents the compiler from replacing the overlapping copy
     * with a call to memmove()/memcpy(); the explicit word loop is much
     * cheaper for this fixed 164-byte size on Cortex-M4.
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
 */
DDC_STAGE_SPEC void ddc_cic_channel(ddc_channel_state_t *st, const uint16_t *in)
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
        const uint16_t *p = in + comp;   /* I: even, Q: odd samples */
        const int32_t adc_offset = (int32_t)DDC_ADC_OFFSET;
        int g;

        /*
         * I[m] = (-1)^m x[2m]      -> first I sign is +
         * Q[m] = -(-1)^m x[2m+1]   -> first Q sign is -
         */
#if DDC_CIC_BLOCK_UPDATE
        if (comp == 0)
        {
            DDC_CIC_BLOCK_RUN(+1);
        }
        else
        {
            DDC_CIC_BLOCK_RUN(-1);
        }
#else
        if (comp == 0)
        {
            DDC_CIC_RUN(+1);
        }
        else
        {
            DDC_CIC_RUN(-1);
        }
#endif

        st->cic_integrator[comp][0] = (int32_t)u1;
        st->cic_integrator[comp][1] = (int32_t)u2;
        st->cic_comb_delay[comp][0] = (int32_t)ud1;
        st->cic_comb_delay[comp][1] = (int32_t)ud2;
    }
}

/* Stage 3 for one ADC channel: 81-tap FIR /2, I and Q. */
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
        ddc_cic_channel(&state->channel[ch], input[ch]);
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
        uint32_t t0 = DDC_CYCCNT;
        uint32_t t1;
        uint32_t t2;
        uint32_t t3;

        ddc_cic_channel(&state->channel[ch], input[ch]);
        t1 = DDC_CYCCNT;

        ddc_fir_channel(&state->channel[ch], output[ch]);
        t2 = DDC_CYCCNT;

        ddc_fir_compact_channel(&state->channel[ch]);
        t3 = DDC_CYCCNT;

        cycles->nco_cic += t1 - t0;
        cycles->fir += t2 - t1;
        cycles->compact += t3 - t2;
    }

    cycles->total = DDC_CYCCNT - t_start;
}
