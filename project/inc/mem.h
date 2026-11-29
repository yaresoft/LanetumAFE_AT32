/*
 * mem.h
 *
 *  Created on: 2026 Nov 28
 *      Author: yiz
 */

#ifndef MEM_H_
#define MEM_H_


void *memcpy(void * restrict dst, const void * restrict src, size_t len);
void *memset(void *dst, int value, size_t len);
void split_copy_ldm_func(const uint16_t * restrict src,uint16_t * restrict d1,uint16_t * restrict d2);

#endif /* MEM_H_ */
