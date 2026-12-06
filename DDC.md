# **DDC Software Implementation Specification**

## **AT32F455 — NCO/2 → CIC/10 → FIR/2**

**Revision: CPU Budget and Processing Requirements Updated**

### **1. Objective**

Implement the complete Digital Down Conversion (DDC) pipeline as a standalone, stateful software module.

The module processes four ADC channels simultaneously. Each function call receives four input arrays, each containing exactly 640 ADC samples, and produces four output arrays, each containing exactly 16 complex I/Q samples.

ADC acquisition and DMA data transfer are outside the scope of this module.

The processing architecture is fixed:

\\[ \boxed{\text{NCO}/2\rightarrow\text{CIC}/10\rightarrow\text{FIR}/2} \\]

The implementation shall use fixed-point arithmetic and ARM Cortex-M4 DSP instructions where appropriate.

**The primary implementation constraint is that the complete DDC pipeline must consume no more than 35% of the available CPU cycles.** CPU resources must remain available for matched filtering, data transfer, SPI management, and other firmware tasks.

### **2. System Parameters**

| Parameter               | Value                      |
| ----------------------- | -------------------------- |
| MCU                     | AT32F455                    |
| CPU frequency           | 144 MHz                    |
| CPU core                | ARM Cortex-M4F             |
| ADC channels            | 4                          |
| ADC sampling rate       | 2.5 MSPS/channel           |
| Input samples per call  | 640/channel                |
| Carrier frequency       | 625 kHz                    |
| NCO frequency           | Fs/4                       |
| NCO decimation          | /2                         |
| CIC stages              | 3                          |
| CIC decimation          | /10                        |
| CIC differential delay  | 1                          |
| FIR taps                | 81                         |
| FIR decimation          | /2                         |
| Final I/Q sampling rate | 62.5 kSPS                  |
| Output samples per call | 16 complex samples/channel |
| Output format           | Signed 16-bit I/Q          |

Overall decimation ratio:

\\[ D=2\times10\times2=40 \\]

Therefore:

\\[ N\_{\text{output}}=\frac{640}{40}=16 \\]

Each processing call generates exactly 16 complex I/Q samples per channel.

Input block duration:

\\[ T\_{\text{block}}=\frac{640}{2.5\times10^6} =256\ \mu s \\]

Function call frequency:

\\[ F\_{\text{block}}=\frac{2.5\times10^6}{640} =3906.25\text{ calls/s} \\]

### **3. Overall Processing Architecture**

**Four ADC input arrays**

640 samples/channel

**Fs/4 NCO + /2**

320 I + 320 Q samples/channel

**Three-stage CIC /10**

32 I + 32 Q samples/channel

**81-tap symmetric FIR /2**

16 I + 16 Q samples/channel

**Four output I/Q arrays**

16 complex samples/channel

The DDC shall be implemented as a continuous pipeline. All filter states and decimation phases must be preserved across function calls.

### **4. Software Interface**

Implement the DDC as a stateful processing module.

```
#include <stdint.h>

#define DDC_CHANNELS       4
#define DDC_INPUT_SAMPLES  640
#define DDC_OUTPUT_SAMPLES 16
#define DDC_FIR_TAPS       81

typedef struct
{
    int16_t i;
    int16_t q;
} ddc_iq_t;

typedef struct
{
    /* NCO state */
    uint8_t nco_phase;

    /* CIC integrator states: [I/Q][3 stages] */
    int32_t cic_integrator[2][3];

    /* CIC comb delay states: [I/Q][3 stages] */
    int32_t cic_comb_delay[2][3];

    /* CIC decimation phase */
    uint8_t cic_decim_phase;

    /* FIR history: [I/Q][81 samples] */
    int16_t fir_history[2][DDC_FIR_TAPS];

    /* FIR circular buffer index */
    uint8_t fir_index;

    /* FIR decimation phase */
    uint8_t fir_decim_phase;

} ddc_channel_state_t;

typedef struct
{
    ddc_channel_state_t channel[DDC_CHANNELS];
} ddc_state_t;

void DDC_Init(ddc_state_t *state);

void DDC_Process(
    ddc_state_t *state,
    const uint16_t input[DDC_CHANNELS][DDC_INPUT_SAMPLES],
    ddc_iq_t output[DDC_CHANNELS][DDC_OUTPUT_SAMPLES]
);
```

Function behavior:

- Input: four arrays of 640 ADC samples.
- Output: four arrays of 16 complex I/Q samples.
- Output length is fixed.
- No dynamic allocation.
- No ADC acquisition or DMA handling.
- All internal processing states persist between calls.

### **5. Stage 1 — Fs/4 NCO Mixer and /2 Sample Separation**

The ADC sampling frequency is:

\\[ F_s=2.5\text{ MHz} \\]

The carrier frequency is:

\\[ F_c=625\text{ kHz}=\frac{F_s}{4} \\]

Use the following quadrature mixing convention:

\\[ I[n]=x[n]\cos\left(\frac{\pi n}{2}\right) \\]

\\[ Q[n]=-x[n]\sin\left(\frac{\pi n}{2}\right) \\]

| n mod 4 | I coefficient | Q coefficient |
| ------- | ------------- | ------------- |
| 0       | +1            | 0             |
| 1       | 0             | -1            |
| 2       | -1            | 0             |
| 3       | 0             | +1            |

Separate the even and odd ADC samples:

\\[ I[m]=(-1)^m x[2m] \\]

\\[ Q[m]=-(-1)^m x[2m+1] \\]

For each 640-sample input block:

- Generate 320 I samples.
- Generate 320 Q samples.
- Both streams operate at 1.25 MSPS.

Implementation requirements:

- No general-purpose multiplications.
- No lookup tables.
- Use sample selection and sign inversion.
- Preserve the NCO phase across calls.
- Correct ADC offset before or during mixing.

The I/Q sample timestamps differ by 200 ns. Preserve this timing relationship throughout the subsequent filtering stages.

This operation performs Fs/4 mixing and sample separation. It does not replace anti-alias filtering.

### **6. Stage 2 — Three-Stage CIC Decimator /10**

Use a third-order CIC decimator:

\\[ R=10,\quad N=3,\quad M=1 \\]

\\[ H(z)= \left( \frac{1-z^{-10}}{1-z^{-1}} \right)^3 \\]

| Parameter          | Value               |
| ------------------ | ------------------- |
| CIC stages         | 3                   |
| Decimation factor  | 10                  |
| Differential delay | 1                   |
| Input rate         | 1.25 MHz            |
| Output rate        | 125 kHz             |
| Arithmetic         | Fixed-point integer |

Processing structure:

1. Three cascaded integrators operating at 1.25 MHz.
2. Downsample by 10.
3. Three cascaded comb stages operating at 125 kHz.

Apply the CIC independently to all eight I/Q streams.

For each input block:

\\[ 320/10=32 \\]

Each channel generates 32 I samples and 32 Q samples.

#### **Word length**

The maximum CIC DC gain is:

\\[ G=10^3=1000 \\]

The required growth is:

\\[ B\_{\text{growth}}= \lceil\log_2(1000)\rceil=10 \\]

Use:

- Signed 16-bit NCO output.
- Signed 32-bit integrator states.
- Signed 32-bit comb states.
- Signed 32-bit CIC output.

Do not truncate intermediate CIC results.

All integrator and comb states must persist between calls.

### **7. Stage 3 — 81-Tap FIR Decimator /2**

Use one 81-tap symmetric, linear-phase FIR low-pass filter for each I/Q stream.

| Parameter            | Value            |
| -------------------- | ---------------- |
| Filter type          | Linear-phase FIR |
| Number of taps       | 81               |
| Filter order         | 80               |
| Coefficient symmetry | Symmetric        |
| Coefficient format   | Q15              |
| Input rate           | 125 kHz          |
| Output rate          | 62.5 kHz         |
| Decimation           | 2                |
| Accumulator          | Signed 64-bit    |

The FIR shall provide:

1. CIC passband droop compensation.
2. Anti-alias filtering before final /2 decimation.
3. Linear-phase filtering.

#### **Frequency response targets**

| Parameter                   | Target    |
| --------------------------- | --------- |
| Passband                    | DC–20 kHz |
| Passband ripple             | ≤ 0.2 dB  |
| Stopband starting frequency | 31.25 kHz |
| Stopband attenuation        | ≥ 60 dB   |

The filter coefficients must be designed against the combined CIC/FIR response:

\\[ H\_{\text{total}}(f)=H\_{\text{CIC}}(f)H\_{\text{FIR}}(f) \\]

Include CIC gain normalization and passband droop compensation in the FIR coefficient design.

The 20 kHz passband intentionally does not preserve the entire theoretical main lobe of the 32 μs rectangular BPSK chip waveform, whose first spectral null is at 31.25 kHz. This bandwidth limitation must be considered when evaluating matched-filter performance.

#### **FIR implementation**

Exploit coefficient symmetry:

\\[ h[k]=h[80-k] \\]

\\[ y[n]= \sum\_{k=0}^{39} h[k]\(x[n-k]+x[n-80+k]) +h[40]x[n-40] \\]

For each output sample:

- 40 sample pre-additions.
- 41 coefficient multiplications.
- Accumulation into a 64-bit result.

Implementation requirements:

- Use a circular history buffer.
- Use ARM Cortex-M4 DSP instructions, particularly `SMLAD`, where practical.
- Implement /2 decimation using a polyphase structure.
- Preserve FIR history between calls.
- Avoid unnecessary memory copying.
- Avoid floating-point arithmetic in the runtime processing path.

For each input block, the FIR receives 32 samples per I/Q component and generates exactly 16 output samples per component.

### **8. Fixed-Point Data Format**

| Processing stage     | Data format       |
| -------------------- | ----------------- |
| ADC                  | 12-bit unsigned   |
| Offset-corrected ADC | Signed 16-bit     |
| NCO output           | Signed 16-bit     |
| CIC integrators      | Signed 32-bit     |
| CIC comb stages      | Signed 32-bit     |
| FIR coefficients     | Signed Q15        |
| FIR accumulator      | Signed 64-bit     |
| FIR output           | Signed 16-bit     |
| DDC output           | Signed 16-bit I/Q |

ADC samples must be converted to signed, offset-corrected values:

\\[ x\_{\text{signed}}=ADC\_{\text{raw}}-ADC\_{\text{offset}} \\]

FIR output scaling must account for CIC gain compensation, Q15 coefficient scaling, and accumulator headroom.

Use saturating conversion when reducing the FIR output to 16 bits. Avoid silent overflow.

### **9. Output Data Format**

Use interleaved complex I/Q samples:

```
typedef struct
{
    int16_t i;
    int16_t q;
} ddc_iq_t;
```

The output buffers are:

```
ddc_iq_t output[4][16];
```

Each call generates:

| Output    | Samples                |
| --------- | ---------------------- |
| Channel 0 | 16 complex samples     |
| Channel 1 | 16 complex samples     |
| Channel 2 | 16 complex samples     |
| Channel 3 | 16 complex samples     |
| **Total** | **64 complex samples** |

Total payload per call:

\\[ 4\times16\times4=256\text{ bytes} \\]

### **10. CPU Budget and Performance Requirements**

The previous 80% DDC allocation is replaced by a dedicated system-wide CPU budget.

The 144 MHz CPU budget shall be allocated as follows:

| Processing module                   | CPU allocation | Cycles/second |
| ----------------------------------- | -------------- | ------------- |
| DDC: NCO + CIC + FIR                | **35%**        | **50.4 M**    |
| 50-chip BPSK matched filter         | 25%            | 36.0 M        |
| Data transfer and SPI management    | 16%            | 23.04 M       |
| Other firmware tasks and interrupts | 4%             | 5.76 M        |
| Reserved CPU headroom               | 20%            | 28.8 M        |
| **Total**                           | **100%**       | **144 M**     |

The 16% data-transfer allocation is a planning allowance, not a measured CPU cost. DMA should be used to minimize CPU involvement.

#### **10.1 DDC execution-time limit**

The DDC function runs at:

\\[ F\_{\text{block}}=3906.25\text{ calls/s} \\]

The maximum allowable cycles per call are:

\\[ C\_{\text{DDC}}= \frac{50.4\times10^6}{3906.25} \\]

\\[ \boxed{C\_{\text{DDC}}\leq12,902\text{ cycles/call}} \\]

This is the primary DDC performance acceptance criterion.

The complete `DDC_Process()` execution, including all four channels and all three processing stages, must remain within this limit.

#### **10.2 Optimization requirements**

The implementation must prioritize CPU efficiency:

1. **NCO:** Use only sample selection and sign inversion. No multiplication or lookup table.
2. **CIC:** Use integer arithmetic and avoid unnecessary scaling operations or intermediate memory copies.
3. **FIR:** Use 81-tap symmetry and polyphase /2 processing.
4. **DSP instructions:** Use `SMLAD` and other suitable Cortex-M4 DSP instructions.
5. **Memory:** Use circular buffers and avoid moving the FIR history array after every sample.
6. **Processing:** Minimize function-call overhead and loop-control overhead in the inner processing loops.
7. **Runtime:** Do not use floating-point operations in the DDC processing path.

#### **10.3 Performance measurement**

Use DWT CYCCNT to measure the execution time of `DDC_Process()` under continuous four-channel operation.

Convert measured cycles per call into cycles per second:

\\[ C\_{\text{per second}}= C\_{\text{per call}}\times3906.25 \\]

Acceptance criterion:

\\[ \boxed{C\_{\text{per second}}\leq50.4\text{ M cycles/s}} \\]

The DDC must meet this target before integrating the matched filter and SPI processing into the complete firmware.

### **11. State Management and Block Continuity**

`DDC_Init()` shall:

1. Clear all CIC integrator states.
2. Clear all CIC comb delay states.
3. Clear all FIR history buffers.
4. Reset NCO phase.
5. Reset CIC decimation phase.
6. Reset FIR decimation phase.
7. Initialize FIR coefficient references.

Initialization shall only occur when starting a new acquisition sequence.

Do not reset any processing state inside `DDC_Process()`.

Because the input block length is 640 and the total decimation factor is 40, each call starts and ends at the same decimation phase, assuming the initial phase is zero.

The processing counts are:

| Stage        | Samples per channel |
| ------------ | ------------------- |
| ADC input    | 640                 |
| NCO/2        | 320 I + 320 Q       |
| CIC/10       | 32 I + 32 Q         |
| FIR/2        | 16 I + 16 Q         |
| Final output | 16 complex I/Q      |

CIC integrator states, comb delays, and FIR history must remain continuous between calls.

### **12. RAM Requirements**

The FIR history storage is:

\\[ 4\times2\times81\times2=1296\text{ bytes} \\]

The shared FIR coefficient table requires:

\\[ 81\times2=162\text{ bytes} \\]

The CIC state storage is small relative to the available SRAM.

Use static allocation for all processing states and buffers. Dynamic memory allocation is not permitted in the runtime processing path.

### **13. Verification Requirements**

Verify the complete DDC pipeline using the following tests:

1. A 625 kHz sinusoidal input produces a DC-centered complex baseband signal.
2. A small positive carrier frequency offset produces a positive baseband frequency.
3. A small negative carrier frequency offset produces a negative baseband frequency.
4. I/Q amplitude and phase relationships are correct.
5. The combined CIC/FIR frequency response meets the selected specifications.
6. Every call produces exactly 16 complex output samples per channel.
7. Consecutive input blocks produce continuous output without discontinuities.
8. All four channels operate simultaneously without arithmetic overflow.
9. `DDC_Process()` completes within 12,902 CPU cycles per call.
10. Continuous operation maintains the DDC CPU allocation below 35%.

Frequency-response verification must include decimation aliases, not just passband magnitude response.

### **14. Final Implementation Configuration**

| Block                  | Selected implementation             |
| ---------------------- | ----------------------------------- |
| Input                  | 4 × 640 ADC samples                 |
| ADC rate               | 2.5 MSPS/channel                    |
| NCO                    | Fs/4 sign-switching mixer           |
| First decimation       | /2                                  |
| NCO output             | 320 I + 320 Q samples/channel       |
| CIC                    | 3 stages, /10, differential delay 1 |
| CIC output             | 32 I + 32 Q samples/channel         |
| FIR                    | 81 taps, symmetric Q15, /2          |
| Final output           | 16 complex I/Q samples/channel      |
| Output format          | Signed 16-bit I + 16-bit Q          |
| Output payload         | 256 bytes/call                      |
| Function frequency     | 3906.25 calls/s                     |
| **DDC CPU allocation** | **35% maximum**                     |
| **DDC cycle limit**    | **12,902 cycles/call**              |
| System CPU headroom    | 20%                                 |

**Final design decision:** Implement the fixed 640-sample input / 16-complex-sample output DDC pipeline using NCO/2 → three-stage CIC/10 → 81-tap symmetric FIR/2. The DDC must meet the 35% CPU allocation, leaving dedicated processing capacity for the 50-chip BPSK matched filter, data transfer, SPI management, and other firmware tasks.

The CPU figures are acceptance targets, not claims of measured performance. The complete pipeline must be benchmarked on the actual AT32F455 hardware before the CPU budget can be considered validated.