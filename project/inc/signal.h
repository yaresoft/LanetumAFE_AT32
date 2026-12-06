/*
 * signal.h
 *
 *  Created on: 2026 Dec 5
 *      Author: yiz
 *
 *  Digital Down Converter (DDC) for the Lanetum AFE.
 *
 *  Pipeline:  NCO (Fs/4) /2  ->  2-stage CIC /10  ->  81-tap FIR /2
 *
 *  The module is stateful: every call consumes exactly 640 ADC samples per
 *  channel and produces exactly 16 complex I/Q samples per channel.  All
 *  filter states and decimation phases persist between calls, so the block
 *  stream is processed as one continuous signal.
 *
 *  Fixed-point formats:
 *      ADC input              : 12-bit unsigned, right aligned
 *      Offset-corrected input : signed 16-bit
 *      NCO output             : signed 16-bit (select / negate only)
 *      CIC integrator / comb  : signed 32-bit
 *      FIR coefficients       : signed Q15
 *      FIR accumulator        : signed 64-bit
 *      DDC output             : signed 16-bit I and Q
 *
 *  Build note:
 *      Compile this module with -O2 or -O3.  The Debug configuration of the
 *      AT32 IDE defaults to -O0, which is not representative of the DDC
 *      cycle cost.  Use DDC_ProcessBench() to measure the NCO+CIC, FIR and
 *      compaction stages separately with DWT->CYCCNT; the specification
 *      limit is 12,902 cycles/call.
 *
 *      DDC_FIR_DUAL_OUTPUT selects the production dual-output FIR kernel
 *      (1) or the original one-output kernel (0) for A/B measurements.
 *      Both are bit-exact.
 */

#ifndef USER_SIGNAL_H_
#define USER_SIGNAL_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------- */
/* System parameters (fixed by the DDC specification)                        */
/* ------------------------------------------------------------------------- */
#define DDC_CHANNELS            4
#define DDC_INPUT_SAMPLES       640
#define DDC_OUTPUT_SAMPLES      16
#define DDC_FIR_TAPS            81

#define DDC_NCO_DECIM           2
#define DDC_CIC_STAGES          2       /* 2-stage CIC: gain 100       */
#define DDC_CIC_DECIM           10
#define DDC_CIC_DIFF_DELAY      1
#define DDC_FIR_DECIM           2

/* Derived stage sizes (must match the specification). */
#define DDC_IQ_SAMPLES          320     /* 640 / 2                    */
#define DDC_CIC_OUTPUT_SAMPLES  32      /* 320 / 10                   */

/*
 * FIR history layout.
 *
 * The FIR needs the 81 samples x[n-80] .. x[n].  To keep every 81-tap window
 * contiguous and 4-byte aligned, the history stores 82 old samples followed
 * by the 32 samples produced by the CIC during the current block:
 *
 *      [ 0 .. 81 ]  82 previous samples, oldest first
 *      [ 82 .. 113 ] 32 samples of the current block
 *
 * A window for output j starts at index 2 + 2*j, so all 32-bit pair loads in
 * the SMLALD inner loop are word aligned.  After the block the last 82
 * samples are moved to the front; the array is never shifted per sample.
 */
#define DDC_FIR_HISTORY_LEN     114     /* 82 previous + 32 current    */
#define DDC_FIR_NEW_OFFSET      82      /* first new sample            */
#define DDC_FIR_KEEP            82      /* samples retained per block  */
#define DDC_FIR_COMPACT_SRC     32      /* first sample to retain      */
#define DDC_FIR_PAIRS           20      /* 40 taps per half / 2        */

/*
 * ADC mid-scale.  Override on the compiler command line when the board
 * offset is calibrated differently.  The input is converted with
 *     x_signed = (int32_t)ADC_raw - DDC_ADC_OFFSET
 */
#ifndef DDC_ADC_OFFSET
#define DDC_ADC_OFFSET          2048
#endif

/*
 * FIR kernel selection.
 *
 *   1 = dual-output kernel: two adjacent outputs share each coefficient
 *       pair load and each loop iteration.  This is the production default.
 *   0 = one-output-at-a-time kernel, retained for A/B cycle measurements.
 *
 * Both kernels are bit-exact; only the instruction schedule differs.
 */
#ifndef DDC_FIR_DUAL_OUTPUT
#define DDC_FIR_DUAL_OUTPUT     1
#endif

/* ------------------------------------------------------------------------- */
/* Data types                                                                */
/* ------------------------------------------------------------------------- */
typedef struct
{
    int16_t i;
    int16_t q;
} ddc_iq_t;

typedef struct
{
    /* NCO phase (0..3).  Preserved across calls. */
    uint8_t nco_phase;

    /* CIC decimation phase (0..9).  Preserved across calls. */
    uint8_t cic_decim_phase;

    /* FIR decimation phase (0..1).  Preserved across calls. */
    uint8_t fir_decim_phase;

    /* Reserved for future circular-history variants. */
    uint8_t fir_index;

    /* CIC integrator states: [I/Q][stage]. */
    int32_t cic_integrator[2][DDC_CIC_STAGES];

    /* CIC comb delay states: [I/Q][stage]. */
    int32_t cic_comb_delay[2][DDC_CIC_STAGES];

    /*
     * FIR history: [I/Q][DDC_FIR_HISTORY_LEN].
     * The field order above puts this array on a 4-byte boundary, and the
     * length 114 is even, so both rows are word aligned.
     */
    int16_t fir_history[2][DDC_FIR_HISTORY_LEN];

} ddc_channel_state_t;

typedef struct
{
    ddc_channel_state_t channel[DDC_CHANNELS];
} ddc_state_t;

/*
 * Per-stage cycle counts returned by DDC_ProcessBench().  The counters are
 * accumulated over all four channels, so they sum to the DDC call cost
 * (apart from the DWT read overhead).
 */
typedef struct
{
    uint32_t nco_cic;   /* stage 1 + 2: NCO /2 and CIC /10        */
    uint32_t fir;       /* stage 3: 81-tap FIR /2                 */
    uint32_t compact;   /* FIR history compaction                 */
    uint32_t total;     /* complete DDC_ProcessBench() call       */
} ddc_bench_cycles_t;

/* ------------------------------------------------------------------------- */
/* API                                                                       */
/* ------------------------------------------------------------------------- */

/**
 * @brief  Reset every NCO, CIC and FIR state.  Call once when a new
 *         acquisition sequence starts.  Must not be called between blocks of
 *         a continuous stream.
 */
void DDC_Init(ddc_state_t *state);

/**
 * @brief  Process one block of four ADC channels.
 *
 * @param  state   persistent DDC state, initialised by DDC_Init()
 * @param  input   four arrays of 640 unsigned 12-bit ADC samples
 * @param  output  four arrays of 16 complex signed 16-bit I/Q samples
 *
 * The function performs no allocation, no floating-point arithmetic and no
 * ADC/DMA access.  It is not re-entrant for the same state object.
 */
void DDC_Process(
    ddc_state_t *state,
    const uint16_t input[DDC_CHANNELS][DDC_INPUT_SAMPLES],
    ddc_iq_t output[DDC_CHANNELS][DDC_OUTPUT_SAMPLES]
);

/**
 * @brief  Identical to DDC_Process(), but measures the individual stages
 *         with the Cortex-M DWT cycle counter.
 *
 * DWT->CYCCNT must be enabled (DWT_Init() in main.c does this).  On a
 * non-ARM host build the counters are returned as zero.  The function is
 * intended for bring-up / benchmarking, not for the production path.
 */
void DDC_ProcessBench(
    ddc_state_t *state,
    const uint16_t input[DDC_CHANNELS][DDC_INPUT_SAMPLES],
    ddc_iq_t output[DDC_CHANNELS][DDC_OUTPUT_SAMPLES],
    ddc_bench_cycles_t *cycles
);

#ifdef __cplusplus
}
#endif

#endif /* USER_SIGNAL_H_ */
