/*
 * 16-bit matched-filter output scaling kernel for the AT32F455 (Cortex-M4).
 *
 * Included from signal.c with:
 *
 *     __asm__(".syntax unified\n"
 *             ".include \"mf_scale_kernel.inc\"\n");
 *
 * This file is independent of the matched-filter convolution kernel.
 *
 * Input : mf_iq32_t[4][16]  (64 complex samples, 8 bytes each)
 * Output: ddc_iq_t[4][16]   (64 complex samples, 4 bytes each)
 *
 * Both I and Q are arithmetic-shifted right by 4 bits, then packed into one
 * 32-bit word per complex sample:
 *
 *     word[15:0]  = scaled I
 *     word[31:16] = scaled Q
 *
 * Four samples are loaded with one LDMIA, packed with PKHBT, and stored with
 * one STMIA.  The 64 samples are covered by 16 unrolled groups (224 core
 * instructions, no loop branches).
 *
 * Both buffers must be 4-byte aligned because the kernel uses LDMIA/STMIA.
 */
.syntax unified
.thumb

.macro MF_SCALE_GROUP
    ldmia   r0!, {r2-r9}

    asrs    r2, r2, #4
    asrs    r3, r3, #4
    pkhbt   r2, r2, r3, lsl #16

    asrs    r4, r4, #4
    asrs    r5, r5, #4
    pkhbt   r4, r4, r5, lsl #16

    asrs    r6, r6, #4
    asrs    r7, r7, #4
    pkhbt   r6, r6, r7, lsl #16

    asrs    r8, r8, #4
    asrs    r9, r9, #4
    pkhbt   r8, r8, r9, lsl #16

    stmia   r1!, {r2, r4, r6, r8}
.endm

.section .text.mf_scale, "ax", %progbits
.p2align 2

.thumb_func
.global mf_scale_asm
mf_scale_asm:
    push    {r4-r9}

    .rept 16
        MF_SCALE_GROUP
    .endr

    pop     {r4-r9}
    bx      lr
