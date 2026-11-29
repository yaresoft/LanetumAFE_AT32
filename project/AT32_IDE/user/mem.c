#include <stdint.h>
#include <stddef.h>

#include <stdint.h>
#include <stddef.h>

/*
 * Cortex-M4 fast memcpy
 *
 * Supports:
 *   - Arbitrary source alignment
 *   - Arbitrary destination alignment
 *   - Arbitrary length
 *
 * Requirements:
 *   - Source and destination must not overlap.
 *   - Source must point to normal memory (SRAM).
 *   - Cortex-M4 UNALIGN_TRP must be disabled for
 *     the unaligned LDR path.
 *
 * Copies 32 bytes per iteration.
 */

__attribute__((noinline))
void *memcpy(void * restrict dst, const void * restrict src, size_t len)
{
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;

    /* Align destination to 4 bytes. */
    while (len && ((uintptr_t)d & 3U))
    {
        *d++ = *s++;
        len--;
    }

    /* Number of 32-byte blocks. */
    size_t blocks = len >> 5;

    if (blocks)
    {
        if (((uintptr_t)s & 3U) == 0U)
        {
            /*
             * Both addresses aligned.
             * 8 x 32-bit LDMIA / STMIA.
             */
            __asm__ volatile(
                "1:                             \n"
                "ldmia %[src]!, {r4-r11}        \n"
                "stmia %[dst]!, {r4-r11}        \n"
                "subs  %[cnt], %[cnt], #1       \n"
                "bne   1b                       \n"
                : [src] "+r" (s),
                  [dst] "+r" (d),
                  [cnt] "+r" (blocks)
                :
                : "r4", "r5", "r6", "r7",
                  "r8", "r9", "r10", "r11",
                  "cc", "memory"
            );
        }
        else
        {
            /*
             * Destination aligned.
             * Source unaligned.
             *
             * Cortex-M4 supports unaligned single-word
             * LDR accesses to normal SRAM.
             */
            __asm__ volatile(
                "1:                             \n"
                "ldr   r4,  [%[src], #0]        \n"
                "ldr   r5,  [%[src], #4]        \n"
                "ldr   r6,  [%[src], #8]        \n"
                "ldr   r7,  [%[src], #12]       \n"
                "ldr   r8,  [%[src], #16]       \n"
                "ldr   r9,  [%[src], #20]       \n"
                "ldr   r10, [%[src], #24]       \n"
                "ldr   r11, [%[src], #28]       \n"
                "stmia %[dst]!, {r4-r11}        \n"
                "adds  %[src], %[src], #32      \n"
                "subs  %[cnt], %[cnt], #1       \n"
                "bne   1b                       \n"
                : [src] "+r" (s),
                  [dst] "+r" (d),
                  [cnt] "+r" (blocks)
                :
                : "r4", "r5", "r6", "r7",
                  "r8", "r9", "r10", "r11",
                  "cc", "memory"
            );
        }

        len &= 31U;
    }

    /* Remaining bytes: 0~31. */
    while (len--)
    {
        *d++ = *s++;
    }

    return dst;
}



/*
 * Cortex-M4 fast memset
 *
 * Supports:
 *   - Arbitrary destination alignment
 *   - Arbitrary length
 *
 * Writes 32 bytes per iteration.
 */

__attribute__((noinline))
void *memset(void *dst, int value, size_t len)
{
    uint8_t *d = (uint8_t *)dst;
    uint8_t v = (uint8_t)value;

    /* Align destination to 4 bytes. */
    while (len && ((uintptr_t)d & 3U))
    {
        *d++ = v;
        len--;
    }

    uint32_t pattern = (uint32_t)v * 0x01010101U;

    size_t blocks = len >> 5;

    if (blocks)
    {
        __asm__ volatile(
            "mov r4, %[val]                 \n"
            "mov r5, %[val]                 \n"
            "mov r6, %[val]                 \n"
            "mov r7, %[val]                 \n"
            "mov r8, %[val]                 \n"
            "mov r9, %[val]                 \n"
            "mov r10, %[val]                \n"
            "mov r11, %[val]                \n"
            "1:                             \n"
            "stmia %[dst]!, {r4-r11}        \n"
            "subs %[cnt], %[cnt], #1        \n"
            "bne 1b                         \n"
            : [dst] "+r" (d),
              [cnt] "+r" (blocks)
            : [val] "r" (pattern)
            : "r4", "r5", "r6", "r7",
              "r8", "r9", "r10", "r11",
              "cc", "memory"
        );

        len &= 31U;
    }

    /* Remaining complete words: 0~7. */
    size_t words = len >> 2;

    if (words)
    {
        __asm__ volatile(
            "mov r4, %[val]                 \n"
            "1:                             \n"
            "str r4, [%[dst]], #4            \n"
            "subs %[cnt], %[cnt], #1        \n"
            "bne 1b                         \n"
            : [dst] "+r" (d),
              [cnt] "+r" (words)
            : [val] "r" (pattern)
            : "r4", "cc", "memory"
        );

        len &= 3U;
    }

    /* Remaining bytes: 0~3. */
    while (len--)
    {
        *d++ = v;
    }

    return dst;
}


__attribute__((section(".ramfunc"), noinline))
void split_copy_fast(const uint16_t * restrict src,
                     uint16_t * restrict d1,
                     uint16_t * restrict d2)
{
    const uint32_t * restrict s  = (const uint32_t *)src;
    uint16_t * restrict p1 = d1;
    uint16_t * restrict p2 = d2;

    for (int i = 0; i < 508; i++) {
        uint32_t v = *s++;          // 一次读 src[2i], src[2i+1]
        *p1++ = (uint16_t)v;
        *p2++ = (uint16_t)(v >> 16);
    }
}


void split_copy_ptr(const uint16_t * restrict src,
                    uint16_t * restrict d1,
                    uint16_t * restrict d2)
{
    const uint16_t * restrict s  = src;
    uint16_t * restrict p1 = d1;
    uint16_t * restrict p2 = d2;

    for (int i = 0; i < 508; i++) {
        *p1++ = *s++;
        *p2++ = *s++;
    }
}

static inline void split_copy_32_inline(const uint16_t * restrict src,
                                        uint16_t * restrict d1,
                                        uint16_t * restrict d2)
{
    const uint32_t * restrict s  = (const uint32_t *)__builtin_assume_aligned(src, 4);
    uint16_t * restrict p1 = d1;
    uint16_t * restrict p2 = d2;

    for (int i = 0; i < 508; i++) {
        uint32_t v = *s++;
        *p1++ = (uint16_t)v;
        *p2++ = (uint16_t)(v >> 16);
    }
}
static inline void split_copy_pkhbt(const uint16_t * restrict src,
                                    uint16_t * restrict d1,
                                    uint16_t * restrict d2)
{
    const uint32_t * restrict s  = (const uint32_t *)__builtin_assume_aligned(src, 4);
    uint32_t * restrict p1 = (uint32_t *)__builtin_assume_aligned(d1, 4);
    uint32_t * restrict p2 = (uint32_t *)__builtin_assume_aligned(d2, 4);

    for (int k = 0; k < 254; k++) {
        uint32_t v0 = *s++;
        uint32_t v1 = *s++;
        uint32_t r1, r2;
        __asm volatile (
            "pkhbt %0, %2, %3, lsl #16\n\t"
            "pkhtb %1, %3, %2, asr #16"
            : "=&r"(r1), "=&r"(r2) : "r"(v0), "r"(v1)
        );
        *p1++ = r1;
        *p2++ = r2;
    }
}

__attribute__((noinline))
void split_copy_ldm_func(const uint16_t * restrict src,
                         uint16_t * restrict d1,
                         uint16_t * restrict d2)
{
    const uint32_t *s  = (const uint32_t *)__builtin_assume_aligned(src, 4);
    uint32_t *p1 = (uint32_t *)__builtin_assume_aligned(d1, 4);
    uint32_t *p2 = (uint32_t *)__builtin_assume_aligned(d2, 4);
    uint32_t count = 128;

    __asm__ volatile (
        "1:\n\t"
        "ldmia  %[s]!, {r4-r7}\n\t"
        "pkhbt  r8, r4, r5, lsl #16\n\t"
        "pkhbt  r9, r6, r7, lsl #16\n\t"
        "pkhtb  r10, r5, r4, asr #16\n\t"
        "pkhtb  r11, r7, r6, asr #16\n\t"
        "stmia  %[p1]!, {r8-r9}\n\t"
        "stmia  %[p2]!, {r10-r11}\n\t"
        "subs   %[cnt], %[cnt], #1\n\t"
        "bne    1b\n\t"
        : [s]   "+r"(s),
          [p1]  "+r"(p1),
          [p2]  "+r"(p2),
          [cnt] "+r"(count)
        :
        : "r4", "r5", "r6", "r7", "r8", "r9", "r10", "r11",
          "cc", "memory"
    );
}


//__attribute__((noinline))
//void *memcpy(void * restrict dst, const void * restrict src, size_t len)
//{
//    uint8_t *d = (uint8_t *)dst;
//    const uint8_t *s = (const uint8_t *)src;
//
//    size_t blocks = len >> 5;
//    size_t words  = (len >> 2) & 7U;
//    size_t bytes  = len & 3U;
//
//    if (blocks)
//    {
//        __asm__ volatile(
//            "1:                             \n"
//            "ldmia %[src]!, {r4-r11}        \n"
//            "stmia %[dst]!, {r4-r11}        \n"
//            "subs  %[cnt], %[cnt], #1       \n"
//            "bne   1b                       \n"
//            : [src] "+r" (s),
//              [dst] "+r" (d),
//              [cnt] "+r" (blocks)
//            :
//            : "r4", "r5", "r6", "r7",
//              "r8", "r9", "r10", "r11",
//              "cc", "memory"
//        );
//    }
//
//    if (words)
//    {
//        uint32_t *dw = (uint32_t *)d;
//        const uint32_t *sw = (const uint32_t *)s;
//
//        while (words--)
//            *dw++ = *sw++;
//
//        d = (uint8_t *)dw;
//        s = (const uint8_t *)sw;
//    }
//
//    while (bytes--)
//        *d++ = *s++;
//
//    return dst;
//}
//
//
///*
// * Fast memset using STMIA
// *
// * dst can be initially unaligned.
// * len can be any value.
// * Writes 32 bytes per iteration.
// */
//__attribute__((noinline))
//void *memset(void *dst, int value, size_t len)
//{
//    uint8_t *d = (uint8_t *)dst;
//    uint8_t v = (uint8_t)value;
//
//    /* Align destination to 4 bytes. */
//    while (len && ((uintptr_t)d & 3U))
//    {
//        *d++ = v;
//        len--;
//    }
//
//    uint32_t pattern = (uint32_t)v * 0x01010101U;
//
//    size_t blocks = len >> 5;
//    size_t words  = (len >> 2) & 7U;
//    size_t bytes  = len & 3U;
//
//    if (blocks)
//    {
//        __asm__ volatile(
//            "mov r4, %[val]                 \n"
//            "mov r5, %[val]                 \n"
//            "mov r6, %[val]                 \n"
//            "mov r7, %[val]                 \n"
//            "mov r8, %[val]                 \n"
//            "mov r9, %[val]                 \n"
//            "mov r10, %[val]                \n"
//            "mov r11, %[val]                \n"
//            "1:                             \n"
//            "stmia %[dst]!, {r4-r11}        \n"
//            "subs %[cnt], %[cnt], #1        \n"
//            "bne 1b                         \n"
//            : [dst] "+r" (d),
//              [cnt] "+r" (blocks)
//            : [val] "r" (pattern)
//            : "r4", "r5", "r6", "r7",
//              "r8", "r9", "r10", "r11",
//              "cc", "memory"
//        );
//    }
//
//    uint32_t *dw = (uint32_t *)d;
//
//    while (words--)
//        *dw++ = pattern;
//
//    d = (uint8_t *)dw;
//
//    while (bytes--)
//        *d++ = v;
//
//    return dst;
//}
//void *memcpy(void * restrict dst, const void * restrict src, size_t n)
//{
//    void *ret = dst;
//    uintptr_t d = (uintptr_t)dst;
//    uintptr_t s = (uintptr_t)src;
//    uint32_t  len = (uint32_t)n;
//
//    /*
//     * 汇编内部使用 r3 做临时、r4-r7 做 LDM/STM 批量传输。
//     * 这些寄存器全部列在 clobber 里，GCC 会自动在函数序言/尾声
//     * push/pop r4-r7（callee-saved），不需要手动 push/pop。
//     *
//     * 标签 1-8 在汇编块内各只定义一次，1b/1f 引用无歧义。
//     */
//    __asm__ volatile (
//        /* --- 检查 d/s 是否都 4 字节对齐 --- */
//        "orr    r3, %[d], %[s]\n\t"
//        "tst    r3, #3\n\t"
//        "bne    7f\n\t"                    /* 不对齐 -> 7 逐字节 */
//
//        /* --- 对齐快速路径: 16 字节/轮 4 字批量 --- */
//        "lsrs   r3, %[n], #4\n\t"
//        "beq    2f\n\t"                    /* 不足 16 字节 -> 2 */
//        "and    %[n], %[n], #15\n\t"       /* 保留尾部 0~15 字节 */
//        "1:\n\t"
//        "ldmia  %[s]!, {r4-r7}\n\t"
//        "stmia  %[d]!, {r4-r7}\n\t"
//        "subs   r3, r3, #1\n\t"
//        "bne    1b\n\t"
//
//        /* --- 剩余 0~15 字节: 先按 4 字节 --- */
//        "2:\n\t"
//        "lsrs   r3, %[n], #2\n\t"
//        "beq    4f\n\t"                    /* 无字 -> 4 尾部字节 */
//        "and    %[n], %[n], #3\n\t"
//        "3:\n\t"
//        "ldr    r4, [%[s]], #4\n\t"
//        "str    r4, [%[d]], #4\n\t"
//        "subs   r3, r3, #1\n\t"
//        "bne    3b\n\t"
//
//        /* --- 尾部剩余 0~3 字节 --- */
//        "4:\n\t"
//        "cbz    %[n], 6f\n\t"              /* 无尾部 -> 6 结束 */
//        "5:\n\t"
//        "ldrb   r4, [%[s]], #1\n\t"
//        "strb   r4, [%[d]], #1\n\t"
//        "subs   %[n], %[n], #1\n\t"
//        "bne    5b\n\t"
//        "b      6f\n\t"
//
//        /* --- 未对齐慢路径: 逐字节 --- */
//        "7:\n\t"
//        "cbz    %[n], 6f\n\t"
//        "8:\n\t"
//        "ldrb   r4, [%[s]], #1\n\t"
//        "strb   r4, [%[d]], #1\n\t"
//        "subs   %[n], %[n], #1\n\t"
//        "bne    8b\n\t"
//
//        /* --- 结束 --- */
//        "6:\n\t"
//        : [d] "+r"(d), [s] "+r"(s), [n] "+r"(len)
//        :
//        : "r3", "r4", "r5", "r6", "r7", "cc", "memory"
//    );
//
//    return ret;
//}
//
//void *memset(void *dst, int c, size_t n)
//{
//    void *ret = dst;
//    uintptr_t d = (uintptr_t)dst;
//    uint32_t  val = (uint8_t)c;
//    uint32_t  len = (uint32_t)n;
//
//    /* c 广播成 32 位: c | c<<8 | c<<16 | c<<24 */
//    val |= val << 8;
//    val |= val << 16;
//
//    __asm__ volatile (
//        /* --- 头部: 逐字节补齐到 4 字节对齐 --- */
//        "tst    %[d], #3\n\t"
//        "beq    3f\n\t"                    /* 已对齐 -> 3 主体 */
//        "1:\n\t"
//        "cbz    %[n], 8f\n\t"              /* n=0 -> 8 结束 */
//        "strb   %[v], [%[d]], #1\n\t"
//        "subs   %[n], %[n], #1\n\t"
//        "beq    8f\n\t"
//        "tst    %[d], #3\n\t"
//        "bne    1b\n\t"
//
//        /* --- 主体: 16 字节/轮 --- */
//        "3:\n\t"
//        "lsrs   r3, %[n], #4\n\t"
//        "beq    4f\n\t"                    /* 不足 16 -> 4 */
//        "and    %[n], %[n], #15\n\t"
//        "2:\n\t"
//        "str    %[v], [%[d]], #4\n\t"
//        "str    %[v], [%[d]], #4\n\t"
//        "str    %[v], [%[d]], #4\n\t"
//        "str    %[v], [%[d]], #4\n\t"
//        "subs   r3, r3, #1\n\t"
//        "bne    2b\n\t"
//
//        /* --- 剩余 0~15 字节: 先按 4 字节 --- */
//        "4:\n\t"
//        "lsrs   r3, %[n], #2\n\t"
//        "beq    6f\n\t"                    /* 无字 -> 6 尾部 */
//        "and    %[n], %[n], #3\n\t"
//        "5:\n\t"
//        "str    %[v], [%[d]], #4\n\t"
//        "subs   r3, r3, #1\n\t"
//        "bne    5b\n\t"
//
//        /* --- 尾部剩余 0~3 字节 --- */
//        "6:\n\t"
//        "cbz    %[n], 8f\n\t"
//        "7:\n\t"
//        "strb   %[v], [%[d]], #1\n\t"
//        "subs   %[n], %[n], #1\n\t"
//        "bne    7b\n\t"
//
//        /* --- 结束 --- */
//        "8:\n\t"
//        : [d] "+r"(d), [n] "+r"(len)
//        : [v] "r"(val)
//        : "r3", "cc", "memory"
//    );
//
//    return ret;
//}
