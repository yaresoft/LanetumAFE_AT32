/*
 * signal.h
 *
 *  Created on: 2026 Dec 5
 *      Author: yiz
 *
 *  Digital Down Converter (DDC) for the Lanetum AFE.
 *
 *  Pipeline:  NCO (Fs/4) /2  ->  2-stage CIC /10  ->  49-tap FIR /2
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
 *      FIR accumulator        : signed 32-bit (custom engine; CMSIS uses 64)
 *      DDC output             : signed 16-bit I and Q
 *
 *  Build note:
 *      Compile this module with -O2 or -O3.  The Debug configuration of the
 *      AT32 IDE defaults to -O0, which is not representative of the DDC
 *      cycle cost.  Use DDC_ProcessBench() or
 *      DDC_ProcessInterleavedBench() to measure the NCO+CIC, FIR and
 *      compaction stages separately with DWT->CYCCNT; the specification
 *      limit is 12,902 cycles/call.
 *
 *      DDC_FIR_QUAD_OUTPUT selects the production four-output FIR kernel
 *      (1).  DDC_FIR_DUAL_OUTPUT / the single-output kernel remain for A/B
 *      measurements and as fallbacks; all variants are bit-exact.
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
#define DDC_FIR_TAPS            49

/*
 * Native ADC DMA layout.  Each of the two ADCs scans two channels, so its
 * buffer interleaves a channel pair sample by sample:
 *     buffer[2 * n + 0] = first  channel of the pair, sample n
 *     buffer[2 * n + 1] = second channel of the pair, sample n
 */
#define DDC_CHANNELS_PER_PAIR   2
#define DDC_INTERLEAVED_SAMPLES (DDC_INPUT_SAMPLES * DDC_CHANNELS_PER_PAIR)

#define DDC_NCO_DECIM           2
#define DDC_CIC_STAGES          2       /* 2-stage CIC: gain 100       */
#define DDC_CIC_DECIM           10

/*
 * CIC execution style.
 *
 *   0 = sample-by-sample cascade (baseline)
 *   1 = 10-sample block update:
 *           u1' = U1 + sum(a_i)
 *           u2' = U2 + 10*U1 + sum((11-i)*a_i)
 *       where a_i = s_i * (ADC_i - offset).  Identical modulo 2^32, but the
 *       u1 -> u2 dependency chain is replaced by two independent
 *       accumulations (sum and weighted_sum).
 */
#ifndef DDC_CIC_BLOCK_UPDATE
#define DDC_CIC_BLOCK_UPDATE    0
#endif

/*
 * CIC outer-group unrolling.
 *
 *   1 = one output group per iteration (baseline)
 *   2 = two output groups per iteration
 *   4 = four output groups per iteration
 *
 * This only removes outer-loop branch overhead; the ten-sample group body
 * is unchanged.  It is independent of DDC_CIC_BLOCK_UPDATE (do not combine
 * the two experiments).
 */
#ifndef DDC_CIC_UNROLL
#define DDC_CIC_UNROLL          4
#endif

/*
 * Per-sample ADC offset subtraction.
 *
 * The Fs/4 NCO turns a constant ADC offset into a Nyquist-rate sequence, and
 * the 2-stage CIC has a zero at that frequency.  The offset is therefore
 * already rejected by the CIC; subtracting it per sample is not required for
 * the steady-state output.
 *
 *   1 = subtract DDC_ADC_OFFSET (baseline, zero startup transient)
 *   0 = process the raw ADC values (saves one instruction per sample; the
 *       first block has a small transient and the integrator state ramps
 *       faster, which the modulo-2^32 arithmetic handles)
 */
#ifndef DDC_CIC_OFFSET_SUBTRACT
#define DDC_CIC_OFFSET_SUBTRACT 0
#endif
#define DDC_CIC_DIFF_DELAY      1
#define DDC_FIR_DECIM           2

/* Derived stage sizes (must match the specification). */
#define DDC_IQ_SAMPLES          320     /* 640 / 2                    */
#define DDC_CIC_OUTPUT_SAMPLES  32      /* 320 / 10                   */

/*
 * FIR engine selection.
 *
 *   0 = custom packed-SMLAD kernel with a 32-bit accumulator (default)
 *   1 = CMSIS-DSP arm_fir_decimate_q15 (64-bit accumulator, compact loop)
 *
 * The CMSIS engine uses a CIC->FIR shift of 7 and the Q15 table in
 * time-reversed order.  The custom engine uses shift 3 and packed pairs.
 */
#ifndef DDC_FIR_ENGINE_CMSIS
#define DDC_FIR_ENGINE_CMSIS    0
#endif

/*
 * FIR history layout.
 *
 * Custom engine: 50 previous samples followed by the 32 current CIC samples
 * (82 entries).  A window for output j starts at index 2 + 2*j, keeping all
 * 32-bit pair loads word aligned.
 *
 * CMSIS engine: arm_fir_decimate_q15 expects 80 previous samples followed by
 * the 32 new samples (112 entries); the library writes the new samples and
 * compacts the state itself.
 */
#if DDC_FIR_ENGINE_CMSIS
#define DDC_FIR_HISTORY_LEN     (DDC_FIR_TAPS + DDC_CIC_OUTPUT_SAMPLES - 1)
#define DDC_FIR_NEW_OFFSET      (DDC_FIR_TAPS - 1)
#define DDC_FIR_KEEP            (DDC_FIR_TAPS + DDC_CIC_OUTPUT_SAMPLES - 1)
#define DDC_FIR_COMPACT_SRC     DDC_CIC_OUTPUT_SAMPLES
#else
/*
 * Custom layout: TAPS+1 previous samples followed by the 32 current CIC
 * samples.  The +1 keeps the first window start at index 2, so all 32-bit
 * pair loads stay word aligned.  For 49 taps: 50 old + 32 new = 82 entries.
 */
#define DDC_FIR_HISTORY_LEN     (DDC_FIR_TAPS + DDC_CIC_OUTPUT_SAMPLES + 1)
#define DDC_FIR_NEW_OFFSET      (DDC_FIR_TAPS + 1)
#define DDC_FIR_KEEP            (DDC_FIR_TAPS + 1)
#define DDC_FIR_COMPACT_SRC     DDC_CIC_OUTPUT_SAMPLES
#endif
#define DDC_FIR_CENTER          (DDC_FIR_TAPS / 2)
#define DDC_FIR_PAIRS           ((DDC_FIR_TAPS - 1) / 4)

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
 *       pair load and each loop iteration.
 *   0 = one-output-at-a-time kernel, retained for A/B cycle measurements.
 *   Used when DDC_FIR_QUAD_OUTPUT is 0; otherwise the four-output kernel
 *   below takes precedence.
 *
 * Both kernels are bit-exact; only the instruction schedule differs.
 */
#ifndef DDC_FIR_DUAL_OUTPUT
#define DDC_FIR_DUAL_OUTPUT     1
#endif

/*
 * Four-output FIR kernel.
 *
 *   1 = process four adjacent outputs together, sharing every coefficient
 *       load across four MACs and reusing the overlapping sample-pair words
 *       through a sliding window (default).
 *   0 = use the older dual-output / single-output kernels above.
 *
 * This kernel is specialized for the 49-tap symmetric filter.  It is
 * bit-exact with the dual-output kernel.
 */
#ifndef DDC_FIR_QUAD_OUTPUT
#define DDC_FIR_QUAD_OUTPUT     1
#endif

/*
 * Placement A/B switches for the 144 MHz / 4-flash-wait-state target.
 *
 *   DDC_FIR_TABLES_IN_RAM
 *       0 = coefficient tables in flash (.rodata)  [baseline]
 *       1 = coefficient tables in SRAM (.data)
 *
 *   DDC_STAGES_IN_RAM
 *       0 = NCO/CIC/FIR kernels in flash, inlined   [baseline]
 *       1 = NCO/CIC/FIR kernels in SRAM (.ramfunc)
 *
 * Empirical note for this board: code in SRAM is SLOWER than code in flash,
 * despite the four flash wait states.  The custom memcpy in mem.c shows the
 * same effect.  Instruction fetch from SRAM shares the bus with the ADC/SPI
 * DMA traffic and the filter state, while flash code uses the I-bus/ART.
 * Keep DDC_STAGES_IN_RAM=0; only use DDC_FIR_TABLES_IN_RAM for a data
 * placement A/B test.  The .ramfunc section remains useful for routines that
 * must execute while flash is being erased/programmed, not for speed here.
 */
#ifndef DDC_FIR_TABLES_IN_RAM
#define DDC_FIR_TABLES_IN_RAM   1   /* measured ~11% faster on this board */
#endif

#ifndef DDC_STAGES_IN_RAM
#define DDC_STAGES_IN_RAM       0
#endif

/*
 * FIR pair-loop unroll factor.
 *
 *   20 = fully unrolled (recommended; best measured)
 *   10 / 4 / 1 = partially or fully rolled (smaller code, more loop control)
 *
 * The earlier 81-tap, 64-bit kernel measured 24,758 cycles at unroll=20 and
 * 45,866 cycles at unroll=1.  The rolled loop loses badly because the
 * load -> MAC -> accumulator dependency chain is not hidden; the unrolled
 * body lets the compiler interleave independent loads and MACs.  Keep 20.
 */
#ifndef DDC_FIR_UNROLL
#define DDC_FIR_UNROLL          20
#endif

/* ------------------------------------------------------------------------- */
/* 102-tap +/-1 BPSK matched filter                                         */
/* ------------------------------------------------------------------------- */
/*
 * The matched filter runs at the DDC output rate (62.5 kSPS per channel) and
 * produces a full-rate output for every complex DDC sample.  It is a real
 * FIR applied independently to I and Q:
 *
 *     y[n] = sum(k = 0 .. 101) code[k] * x[n - k],  code[k] = +/-1
 *
 * Each 16-sample DDC block therefore produces 16 complex matched-filter
 * outputs per channel.  The history is a linear buffer that is advanced by
 * 16 samples per call.  It holds MF_BLOCKS consecutive windows so the old
 * "shift the whole history down" step is needed only once every MF_BLOCKS
 * calls.  Two pad entries make every row word aligned.
 */
#define MF_TAPS                 102
/* Reduce MF_BLOCKS if RAM is tight; it only changes the fold frequency. */
#define MF_BLOCKS               32      /* windows stored before folding */
#define MF_HISTORY_LEN          (MF_TAPS + DDC_OUTPUT_SAMPLES * MF_BLOCKS + 2)

/*
 * A repeated 102-chip code is processed as a 51-tap filter plus a 51-sample
 * delay.  The 51-tap outputs are kept in a small circular buffer.  128 is a
 * power of two, holds more than the required 51+16 samples, and leaves the
 * current block and the 51-sample-old block disjoint in the ring.
 * The 16 words at the end mirror the first 16 ring entries so that the
 * 51-sample-old block is always contiguous even when it wraps the ring.
 */
#define MF_Z_RING               128
#define MF_Z_MIRROR             16
#define MF_Z_STORE              (MF_Z_RING + MF_Z_MIRROR)

/* ------------------------------------------------------------------------- */
/* Data types                                                                */
/* ------------------------------------------------------------------------- */
typedef struct
{
    int16_t i;
    int16_t q;
} ddc_iq_t;

/*
 * Full precision matched-filter output.  A 102-tap +/-1 correlation of signed
 * 16-bit inputs needs at most 102 * 32768, which fits comfortably in int32.
 */
typedef struct
{
    int32_t i;
    int32_t q;
} mf_iq32_t;

typedef struct
{
    /* History: [channel][I/Q][102 previous + MF_BLOCKS*16 new + 2 pad]. */
    int16_t hist[DDC_CHANNELS][2][MF_HISTORY_LEN];

    /* Sample offset of the current 102+16 window; multiple of 16. */
    uint32_t offset;

    /*
     * Only used when MF_CODE_IS_REPEATED_51 is true: z[n] of the 51-tap
     * half filter, indexed by the absolute output sample number modulo
     * MF_Z_RING.
     */
    int32_t zhist[DDC_CHANNELS][2][MF_Z_STORE];
    uint32_t z_pos;
} mf_state_t;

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
     * length 82 is even, so both rows are word aligned.
     */
    int16_t fir_history[2][DDC_FIR_HISTORY_LEN];

#if DDC_FIR_ENGINE_CMSIS
    /* CIC block staging for arm_fir_decimate_q15 (it copies pSrc into pState). */
    int16_t fir_in[2][DDC_CIC_OUTPUT_SAMPLES];
#endif

} ddc_channel_state_t;

typedef struct
{
    ddc_channel_state_t channel[DDC_CHANNELS];
} ddc_state_t;
extern ddc_state_t ddc_state;

/*
 * Per-stage cycle counts returned by DDC_ProcessBench().  The counters are
 * accumulated over all four channels, so they sum to the DDC call cost
 * (apart from the DWT read overhead).
 */
typedef struct
{
    uint32_t nco_cic;   /* stage 1 + 2: NCO /2 and CIC /10        */
    uint32_t fir;       /* stage 3: 49-tap FIR /2                 */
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
 * @brief  Process one block straight from the two interleaved ADC buffers.
 *
 * @param  state      persistent DDC state, initialised by DDC_Init()
 * @param  input_ch01 ADC1 buffer: CH0/CH1 interleaved, 1280 uint16 samples
 * @param  input_ch23 ADC2 buffer: CH2/CH3 interleaved, 1280 uint16 samples
 * @param  output     four arrays of 16 complex signed 16-bit I/Q samples
 *
 * The samples of one channel are spaced 4 uint16_t apart in the pair buffer,
 * so the NCO/CIC reads the DMA buffer directly with no de-interleaving copy.
 * The arithmetic and state updates are identical to DDC_Process(), which
 * remains available for contiguous per-channel input arrays.
 */
void DDC_ProcessInterleaved(
    ddc_state_t *state,
    const uint16_t *input_ch01,
    const uint16_t *input_ch23,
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

/**
 * @brief  Identical to DDC_ProcessInterleaved(), but measures the individual
 *         stages with the Cortex-M DWT cycle counter.
 */
void DDC_ProcessInterleavedBench(
    ddc_state_t *state,
    const uint16_t *input_ch01,
    const uint16_t *input_ch23,
    ddc_iq_t output[DDC_CHANNELS][DDC_OUTPUT_SAMPLES],
    ddc_bench_cycles_t *cycles
);

/**
 * @brief  Initialise a matched-filter state.
 *
 * @param  state  matched-filter state, zeroed by this call
 *
 * The 102-chip +/-1 code is compiled in from mf_code.h
 * (MF_BPSK_CODE_BITS_LO / MF_BPSK_CODE_BITS_HI).  The full-rate matched
 * filter then consumes 16 complex samples per channel per call.
 */
void MF_Init(mf_state_t *state);

/**
 * @brief  Process one 16-sample block of DDC output for all four channels.
 *
 * @param  state   persistent matched-filter state
 * @param  input   DDC output, 16 complex samples per channel
 * @param  output  full-precision matched-filter output, same block size
 *
 * Input samples are I/Q interleaved as ddc_iq_t.  The function performs no
 * allocation and preserves all history between calls.
 */
void MF_Process(
    mf_state_t *state,
    const ddc_iq_t input[DDC_CHANNELS][DDC_OUTPUT_SAMPLES],
    mf_iq32_t output[DDC_CHANNELS][DDC_OUTPUT_SAMPLES]
);

/**
 * @brief  Scale full-precision matched-filter output to 16-bit I/Q.
 *
 * @param  input   full-precision MF output, 16 complex samples per channel
 * @param  output  16-bit I/Q output, same block size
 *
 * Each I and Q value is arithmetic-shifted right by 4 bits and then
 * truncated to 16 bits.  The packed output layout matches ddc_iq_t
 * (int16_t i followed by int16_t q).  Both buffers must be 4-byte aligned.
 */
void MF_Scale(
    const mf_iq32_t input[DDC_CHANNELS][DDC_OUTPUT_SAMPLES],
    ddc_iq_t output[DDC_CHANNELS][DDC_OUTPUT_SAMPLES]
);

#ifdef __cplusplus
}
#endif

#endif /* USER_SIGNAL_H_ */
