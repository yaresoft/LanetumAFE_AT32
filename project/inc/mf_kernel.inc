/*
 * 102-tap +/-1 matched-filter kernel for the AT32F455 (Cortex-M4).
 *
 * This file is assembled as part of signal.c:
 *
 *     __asm__(".equ MF_CODE_W0, ...\n"
 *             ".equ MF_CODE_W1, ...\n"
 *             ".equ MF_CODE_W2, ...\n"
 *             ".equ MF_CODE_W3, ...\n"
 *             ".equ MF_ASM_TAPS, ...\n"
 *             ".equ MF_ASM_HISTORY_LEN, ...\n"
 *             ".include \"mf_kernel.inc\"\n");
 *
 * It must not be compiled as a standalone translation unit.
 *
 * MF_CODE_W0..W3 hold the 102 code chips as four 32-bit words, because the
 * assembler evaluates expressions as 32-bit values on some toolchains.
 * A single coefficient register is enough for all four +/-1 pairs:
 *
 *     r2 = (low +1, high -1) = 0xFFFF0001
 *
 *   pair (+1,+1) : SMLSD  (lo*1 - hi*(-1))
 *   pair (+1,-1) : SMLAD  (lo*1 + hi*(-1))
 *   pair (-1,+1) : SMLADX (lo*(-1) + hi*(+1))
 *   pair (-1,-1) : SMLSDX (lo*(-1) - hi*(+1))
 *
 * The same four non-accumulating forms (SMUSD/SMUAD/SMUADX/SMUSDX) initialise
 * the odd accumulators on the first tap-pair step, so those accumulators do
 * not need an explicit zeroing MOV.
 *
 * One 32-bit word contains two adjacent history samples.  Six outputs are
 * processed per group (three even/odd output pairs) using five word registers;
 * the last four outputs use two pairs and seven word registers.  Each load is
 * one LDMIA that refills three or six consecutive word registers.
 *
 * The history is a linear buffer that advances by 16 samples per call.  It is
 * folded (the newest 102 samples copied back to the start) only when the
 * linear buffer is exhausted, not after every block, so the per-call
 * compaction cost of the old implementation disappears.
 *
 * The kernel stays in flash.  The project's placement A/B tests found SRAM
 * execution slower on this board because instruction fetch then shares the
 * bus with the ADC/SPI DMA traffic; flash code uses the I-bus/ART instead.
 */

.syntax unified
.thumb

/* Extract one code bit into an assembler symbol. */
.macro MF_BITVAL out, idx
    .if (\idx) >= 96
        .set \out, (MF_CODE_W3 >> ((\idx) - 96)) & 1
    .elseif (\idx) >= 64
        .set \out, (MF_CODE_W2 >> ((\idx) - 64)) & 1
    .elseif (\idx) >= 32
        .set \out, (MF_CODE_W1 >> ((\idx) - 32)) & 1
    .else
        .set \out, (MF_CODE_W0 >> (\idx)) & 1
    .endif
.endm

/* acc += sign(code[lo]) * word[15:0] + sign(code[hi]) * word[31:16]. */
.macro MF_DOT acc, word, lo, hi
    MF_BITVAL mf_bl, \lo
    MF_BITVAL mf_bh, \hi
    .if (mf_bl == 0) && (mf_bh == 0)
        smlsd   \acc, \word, r2, \acc
    .elseif (mf_bl == 0) && (mf_bh == 1)
        smlad   \acc, \word, r2, \acc
    .elseif (mf_bl == 1) && (mf_bh == 0)
        smladx  \acc, \word, r2, \acc
    .else
        smlsdx  \acc, \word, r2, \acc
    .endif
.endm

/* Same operation without an input accumulator; used for the first step. */
.macro MF_DOT_FIRST acc, word, lo, hi
    MF_BITVAL mf_bl, \lo
    MF_BITVAL mf_bh, \hi
    .if (mf_bl == 0) && (mf_bh == 0)
        smusd   \acc, \word, r2
    .elseif (mf_bl == 0) && (mf_bh == 1)
        smuad   \acc, \word, r2
    .elseif (mf_bl == 1) && (mf_bh == 0)
        smuadx  \acc, \word, r2
    .else
        smusdx  \acc, \word, r2
    .endif
.endm

/*
 * Tap-pair step for a six-output group.  wa uses outputs j0/j0+1, wb uses
 * j0+2/j0+3 and wc uses j0+4/j0+5.
 */
.macro MF_STEP6 t, wa, wb, wc
    MF_DOT r3, \wa, (100 - 2 * (\t)), (99  - 2 * (\t))
    MF_DOT r4, \wa, (101 - 2 * (\t)), (100 - 2 * (\t))
    MF_DOT r5, \wb, (100 - 2 * (\t)), (99  - 2 * (\t))
    MF_DOT r6, \wb, (101 - 2 * (\t)), (100 - 2 * (\t))
    MF_DOT r7, \wc, (100 - 2 * (\t)), (99  - 2 * (\t))
    MF_DOT r8, \wc, (101 - 2 * (\t)), (100 - 2 * (\t))
.endm

/* t = 0: the odd accumulators are initialised instead of accumulated. */
.macro MF_STEP6_INIT wa, wb, wc
    MF_DOT       r3, \wa, 100, 99
    MF_DOT_FIRST r4, \wa, 101, 100
    MF_DOT       r5, \wb, 100, 99
    MF_DOT_FIRST r6, \wb, 101, 100
    MF_DOT       r7, \wc, 100, 99
    MF_DOT_FIRST r8, \wc, 101, 100
.endm

/*
 * One three-step block of a six-output group.  Word registers:
 *   r9=A, r10=B, r11=C, r12=D, lr=E.
 *
 * P(t): D and E survive, A/B/C are loaded with W(t+2..t+4).
 * Q(t): B and C survive, A/D/E are loaded with W(t+2..t+4).
 */
.macro MF_P6 t
    ldmia   r1!, {r9, r10, r11}
    MF_STEP6 (\t),     r12, lr, r9
    MF_STEP6 ((\t) + 1), lr,  r9,  r10
    MF_STEP6 ((\t) + 2), r9,  r10, r11
.endm

.macro MF_Q6 t
    ldmia   r1!, {r9, r12, lr}
    MF_STEP6 (\t),     r10, r11, r9
    MF_STEP6 ((\t) + 1), r11, r9,  r12
    MF_STEP6 ((\t) + 2), r9,  r12, lr
.endm

/*
 * Complete six-output group.  On entry r1 points at W0 of the group, so the
 * leading tap hist[j0+1] is at r1-2.  r1 is advanced past W52 on exit.
 * so is the byte offset of output j0 from the output base.
 */
.macro MF_GROUP6 so
    /* Leading tap for the three even outputs. */
    ldrsh   r3,  [r1, #-2]
    .if mf_edge == 1
        negs    r3, r3
    .endif

    /* W0..W4 -> A,B,C,D,E */
    ldmia   r1!, {r9, r10, r11, r12, lr}

    asrs    r5,  r9, #16
    .if mf_edge == 1
        negs    r5, r5
    .endif
    asrs    r7,  r10, #16
    .if mf_edge == 1
        negs    r7, r7
    .endif

    MF_STEP6_INIT r9, r10, r11
    MF_STEP6 1, r10, r11, r12
    MF_STEP6 2, r11, r12, lr

    .set mf_k, 0
    .rept 15
        .if (mf_k & 1)
            MF_Q6 (3 + 3 * mf_k)
        .else
            MF_P6 (3 + 3 * mf_k)
        .endif
        .set mf_k, mf_k + 1
    .endr

    /* Last block t = 48, 49, 50.  It is a Q block by construction. */
    ldmia   r1!, {r9, r12, lr}

    MF_STEP6 48, r10, r11, r9
    MF_STEP6 49, r11, r9,  r12

    /* t = 50: full pair (c[1], c[0]) for the odd outputs. */
    MF_DOT r4, r9,  1, 0
    MF_DOT r6, r12, 1, 0
    MF_DOT r8, lr,  1, 0

    /* t = 50: single c[0] tap (low half only) for the even outputs. */
    sxth    r10, r9
    .if mf_c0 == 0
        add     r3, r3, r10
    .else
        sub     r3, r3, r10
    .endif
    sxth    r10, r12
    .if mf_c0 == 0
        add     r5, r5, r10
    .else
        sub     r5, r5, r10
    .endif
    sxth    r10, lr
    .if mf_c0 == 0
        add     r7, r7, r10
    .else
        sub     r7, r7, r10
    .endif

    str     r3, [r0, #(\so + 0)]
    str     r4, [r0, #(\so + 8)]
    str     r5, [r0, #(\so + 16)]
    str     r6, [r0, #(\so + 24)]
    str     r7, [r0, #(\so + 32)]
    str     r8, [r0, #(\so + 40)]
.endm

/* Tap-pair step for a four-output group. */
.macro MF_STEP4 t, wa, wb
    MF_DOT r3, \wa, (100 - 2 * (\t)), (99  - 2 * (\t))
    MF_DOT r4, \wa, (101 - 2 * (\t)), (100 - 2 * (\t))
    MF_DOT r5, \wb, (100 - 2 * (\t)), (99  - 2 * (\t))
    MF_DOT r6, \wb, (101 - 2 * (\t)), (100 - 2 * (\t))
.endm

.macro MF_STEP4_INIT wa, wb
    MF_DOT       r3, \wa, 100, 99
    MF_DOT_FIRST r4, \wa, 101, 100
    MF_DOT       r5, \wb, 100, 99
    MF_DOT_FIRST r6, \wb, 101, 100
.endm

/*
 * Six-step blocks for the four-output group.  Word registers:
 *   r7=F, r8=G, r9=H, r10=I, r11=J, r12=K, lr=L.
 * P(t): L survives, F..K are loaded with W(t+1..t+6).
 * Q(t): K survives, F..J and L are loaded with W(t+1..t+6).
 */
.macro MF_P4 t
    ldmia   r1!, {r7, r8, r9, r10, r11, r12}
    MF_STEP4 (\t),     lr,  r7
    MF_STEP4 ((\t) + 1), r7,  r8
    MF_STEP4 ((\t) + 2), r8,  r9
    MF_STEP4 ((\t) + 3), r9,  r10
    MF_STEP4 ((\t) + 4), r10, r11
    MF_STEP4 ((\t) + 5), r11, r12
.endm

.macro MF_Q4 t
    ldmia   r1!, {r7, r8, r9, r10, r11, lr}
    MF_STEP4 (\t),     r12, r7
    MF_STEP4 ((\t) + 1), r7,  r8
    MF_STEP4 ((\t) + 2), r8,  r9
    MF_STEP4 ((\t) + 3), r9,  r10
    MF_STEP4 ((\t) + 4), r10, r11
    MF_STEP4 ((\t) + 5), r11, lr
.endm

.macro MF_GROUP4 so
    ldrsh   r3,  [r1, #-2]
    .if mf_edge == 1
        negs    r3, r3
    .endif

    /* W0..W6 -> F,G,H,I,J,K,L */
    ldmia   r1!, {r7, r8, r9, r10, r11, r12, lr}

    asrs    r5,  r7, #16
    .if mf_edge == 1
        negs    r5, r5
    .endif

    MF_STEP4_INIT r7, r8
    MF_STEP4 1, r8,  r9
    MF_STEP4 2, r9,  r10
    MF_STEP4 3, r10, r11
    MF_STEP4 4, r11, r12
    MF_STEP4 5, r12, lr

    .set mf_k, 0
    .rept 7
        .if (mf_k & 1)
            MF_Q4 (6 + 6 * mf_k)
        .else
            MF_P4 (6 + 6 * mf_k)
        .endif
        .set mf_k, mf_k + 1
    .endr

    /* Last three steps t = 48, 49, 50. */
    ldmia   r1!, {r7, r8, r9}

    MF_STEP4 48, r12, r7
    MF_STEP4 49, r7,  r8

    MF_DOT r4, r8, 1, 0
    MF_DOT r6, r9, 1, 0

    sxth    r12, r8
    .if mf_c0 == 0
        add     r3, r3, r12
    .else
        sub     r3, r3, r12
    .endif
    sxth    r12, r9
    .if mf_c0 == 0
        add     r5, r5, r12
    .else
        sub     r5, r5, r12
    .endif

    str     r3, [r0, #(\so + 0)]
    str     r4, [r0, #(\so + 8)]
    str     r5, [r0, #(\so + 16)]
    str     r6, [r0, #(\so + 24)]
.endm

.section .text.mf_kernel, "ax", %progbits
.p2align 2

/*
 * void mf_process_component_asm(const int16_t *hist, int32_t *out)
 *
 * hist points at the start of the current 102+16-sample window.
 * out points at output[0].i or output[0].q; outputs are 8 bytes apart.
 *
 * r0 output pointer, r1 history pointer, r2 packed coefficient,
 * r3-r8 six accumulators, word registers as documented above.
 */
.thumb_func
.global mf_process_component_asm
mf_process_component_asm:
    push    {r0, r4-r11, lr}

    mov     r12, r0
    mov     r0, r1              /* output pointer */
    mov     r1, r12             /* history pointer */

    movw    r2, #0x0001
    movt    r2, #0xFFFF         /* (low +1, high -1) */

    MF_BITVAL mf_edge, 101
    MF_BITVAL mf_c0, 0

    /* Outputs 0..5, 6..11, then 12..15.
     * A six-output group consumes 53 words (212 bytes), but the next group
     * starts only 6 samples (12 bytes) later, so the pointer moves back by
     * 200 bytes between the groups. */
    add     r1, r1, #4          /* W0 of the first group */
    MF_GROUP6 0
    sub     r1, r1, #200
    MF_GROUP6 48
    sub     r1, r1, #200
    MF_GROUP4 96

    pop     {r0, r4-r11, lr}
    bx      lr

/* ------------------------------------------------------------------------- */
/*
 * void mf_load_block_asm(mf_state_t *state,
 *                        const ddc_iq_t input[4][16],
 *                        uint32_t offset)
 *
 * Write the 16 new I and Q samples of all four channels at
 *     hist[ch][0/1] + offset + MF_TAPS
 * using LDM to read the interleaved I/Q stream and PKHBT/PKHTB to pack the
 * I and Q streams into 32-bit stores.
 */
.macro MF_LOAD4
    ldmia   r1!, {r4-r7}
    pkhbt   r10, r4, r5, lsl #16
    pkhtb   r11, r5, r4, asr #16
    str     r10, [r2], #4
    str     r11, [r3], #4
    pkhbt   r10, r6, r7, lsl #16
    pkhtb   r11, r7, r6, asr #16
    str     r10, [r2], #4
    str     r11, [r3], #4
.endm

.thumb_func
.global mf_load_block_asm
mf_load_block_asm:
    push    {r4-r7, r10, r11}

    add     r0, r0, r2, lsl #1      /* state + 2*offset */
    add     r0, r0, #(MF_ASM_TAPS * 2)
    mov     r12, #4

.Lmf_load_ch:
    mov     r2, r0
    add     r3, r0, #(MF_ASM_HISTORY_LEN * 2)

    MF_LOAD4
    MF_LOAD4
    MF_LOAD4
    MF_LOAD4

    add     r0, r0, #(MF_ASM_HISTORY_LEN * 4)
    subs    r12, r12, #1
    bne     .Lmf_load_ch

    pop     {r4-r7, r10, r11}
    bx      lr

/* ------------------------------------------------------------------------- */
/*
 * void mf_copy51_asm(int16_t *dst, const int16_t *src)
 *
 * Copy 67 int16 samples (the 51 old + 16 new window of the 51-tap
 * half-filter) from a 2-byte-aligned source to a 4-byte-aligned destination.
 * The source is halfword aligned in the 102-tap history, so the word reads
 * are deliberately unaligned single LDRs; the destination is aligned and
 * uses STMIA.  This replaces the general memcpy call in the repeated-code
 * fast path.
 */
.macro MF_COPY_WORDS8
    ldr     r2, [r1, #0]
    ldr     r3, [r1, #4]
    ldr     r4, [r1, #8]
    ldr     r5, [r1, #12]
    ldr     r6, [r1, #16]
    ldr     r7, [r1, #20]
    ldr     r8, [r1, #24]
    ldr     r9, [r1, #28]
    stmia   r0!, {r2-r9}
    add     r1, r1, #32
.endm

.thumb_func
.global mf_copy51_asm
mf_copy51_asm:
    push    {r4-r9}

    MF_COPY_WORDS8
    MF_COPY_WORDS8
    MF_COPY_WORDS8
    MF_COPY_WORDS8

    ldr     r2, [r1, #0]
    str     r2, [r0], #4
    ldrh    r2, [r1, #4]
    strh    r2, [r0]

    pop     {r4-r9}
    bx      lr

/* ------------------------------------------------------------------------- */
/*
 * void mf_mirror_asm(int32_t *src, int32_t *dst)
 *
 * Copy 16 int32 values (the first 16 entries of the z ring) to the mirror
 * slots at the end of the ring.  Called only when z_pos wraps to zero.
 */
.thumb_func
.global mf_mirror_asm
mf_mirror_asm:
    push    {r4-r11}
    ldmia   r0!, {r4-r11}
    stmia   r1!, {r4-r11}
    ldmia   r0!, {r4-r11}
    stmia   r1!, {r4-r11}
    pop     {r4-r11}
    bx      lr

/* ------------------------------------------------------------------------- */
/*
 * void mf_combine_asm(const int32_t *znew, int32_t *out,
 *                     const int32_t *zold)
 *
 * out points at output[0].i or output[0].q; consecutive outputs are 8 bytes
 * apart.  znew and zold are both 16 contiguous int32 values.  Only
 * caller-saved registers are used.
 */
.macro MF_COMBINE_ONE j
    ldr     r3,  [r0, #(4 * (\j))]
    ldr     r12, [r2, #(4 * (\j))]
    add     r3,  r3, r12
    str     r3,  [r1, #(8 * (\j))]
.endm

.thumb_func
.global mf_combine_asm
mf_combine_asm:
    MF_COMBINE_ONE 0
    MF_COMBINE_ONE 1
    MF_COMBINE_ONE 2
    MF_COMBINE_ONE 3
    MF_COMBINE_ONE 4
    MF_COMBINE_ONE 5
    MF_COMBINE_ONE 6
    MF_COMBINE_ONE 7
    MF_COMBINE_ONE 8
    MF_COMBINE_ONE 9
    MF_COMBINE_ONE 10
    MF_COMBINE_ONE 11
    MF_COMBINE_ONE 12
    MF_COMBINE_ONE 13
    MF_COMBINE_ONE 14
    MF_COMBINE_ONE 15
    bx      lr

/* ------------------------------------------------------------------------- */
/*
 * void mf_fold_asm(int16_t *hist_base, uint32_t offset)
 *
 * Copy the newest 102 samples (51 words) from hist_base+offset to hist_base.
 * This is called only once per MF_BLOCKS calls, so the per-block compaction
 * cost of the old implementation is removed.
 */
.thumb_func
.global mf_fold_asm
mf_fold_asm:
    push    {r4-r9}
    add     r1, r0, r1, lsl #1      /* src = base + 2*offset */

    ldmia   r1!, {r2-r9}
    stmia   r0!, {r2-r9}
    ldmia   r1!, {r2-r9}
    stmia   r0!, {r2-r9}
    ldmia   r1!, {r2-r9}
    stmia   r0!, {r2-r9}
    ldmia   r1!, {r2-r9}
    stmia   r0!, {r2-r9}
    ldmia   r1!, {r2-r9}
    stmia   r0!, {r2-r9}
    ldmia   r1!, {r2-r9}
    stmia   r0!, {r2-r9}

    ldmia   r1!, {r2-r4}
    stmia   r0!, {r2-r4}
    pop     {r4-r9}
    bx      lr
