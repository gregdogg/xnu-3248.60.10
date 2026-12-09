/*
 * Copyright (c) 2016 Apple Inc. All rights reserved.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_START@
 *
 * This file contains Original Code and/or Modifications of Original Code
 * as defined in and that are subject to the Apple Public Source License
 * Version 2.0 (the 'License'). You may not use this file except in
 * compliance with the License. The rights granted to you under the License
 * may not be used to create, or enable the creation or redistribution of,
 * unlawful or unlicensed copies of an Apple operating system, or to
 * circumvent, violate, or enable the circumvention or violation of, any
 * terms of an Apple operating system software license agreement.
 *
 * Please obtain a copy of the License at
 * http://www.opensource.apple.com/apsl/ and read it before using this file.
 *
 * The Original Code and all software distributed under the License are
 * distributed on an 'AS IS' basis, WITHOUT WARRANTY OF ANY KIND, EITHER
 * EXPRESS OR IMPLIED, AND APPLE HEREBY DISCLAIMS ALL SUCH WARRANTIES,
 * INCLUDING WITHOUT LIMITATION, ANY WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE, QUIET ENJOYMENT OR NON-INFRINGEMENT.
 * Please see the License for the specific language governing rights and
 * limitations under the License.
 *
 * @APPLE_OSREFERENCE_LICENSE_HEADER_END@
 */

/*
 * Portable C implementation of the WKdm page compressor interface
 * (vm/WKdm_new.h) for 32-bit ARM.  x86_64 uses hand-written assembly.
 *
 * The compressed format is private to the kernel: only vm_compressor uses
 * it, and the data never leaves this machine (hibernation is off on ARM).
 *
 * Algorithm (Wilson-Kaplan, direct-mapped dictionary of 16 words): each
 * input word gets a 2-bit tag:
 *	ZERO	word == 0
 *	EXACT	word == dict[h]			-> 4-bit index
 *	PARTIAL	word>>10 == dict[h]>>10		-> 4-bit index + 10 low bits
 *	MISS	otherwise			-> full 32-bit word
 * where h is a hash of word>>10.  PARTIAL and MISS store word in dict[h].
 *
 * Layout, every region 32-bit aligned:
 *	header	3 words: number of full words, indices, low-bit fields
 *	tags	NWORDS/4 bytes, 4 tags per byte, low bits first
 *	full	one word per MISS
 *	indices	8 per word, 4 bits each, low bits first
 *	lowbits	3 per word, 10 bits each, low bits first
 *
 * Return values follow the x86_64 implementation:
 *	0	page is a single repeated 32-bit value (nothing is written)
 *	-1	result would exceed `limit` bytes
 *	n	compressed size in bytes; always >= HEADER + TAG bytes, so it
 *		never collides with the "4 bytes = single value" convention.
 */

#include <sys/cdefs.h>
#include <string.h>
#include <stdint.h>
#include <vm/WKdm_new.h>

#define WK_NWORDS		(PAGE_SIZE / sizeof(WK_word))
#define WK_HEADER_WORDS		3
#define WK_TAG_BYTES		(WK_NWORDS / 4)
#define WK_FULL_OFFSET		(WK_HEADER_WORDS * sizeof(WK_word) + WK_TAG_BYTES)

#define WK_IDX_WORDS_MAX	((WK_NWORDS + 7) / 8)
#define WK_LOW_WORDS_MAX	((WK_NWORDS + 2) / 3)

#define TAG_ZERO	0
#define TAG_EXACT	1
#define TAG_PARTIAL	2
#define TAG_MISS	3

#define LOW_BITS	10
#define LOW_MASK	((1u << LOW_BITS) - 1)

/* Compile-time checks: tag bytes keep alignment; scratch holds idx + low. */
typedef char wk_tag_align_check[(WK_NWORDS % 16) == 0 ? 1 : -1];
typedef char wk_scratch_check[
    (WK_IDX_WORDS_MAX + WK_LOW_WORDS_MAX) * sizeof(WK_word) <=
    WKdm_SCRATCH_BUF_SIZE ? 1 : -1];

static inline unsigned int
wk_hash(WK_word w)
{
	/* Fibonacci hash of the high 22 bits, top 4 bits of the product. */
	return ((w >> LOW_BITS) * 2654435761u) >> 28;
}

int
WKdm_compress_new(const WK_word *src_buf, WK_word *dest_buf,
    WK_word *scratch, unsigned int limit)
{
	WK_word		dict[16];
	const WK_word	first = src_buf[0];
	WK_word		*full, *full_end;
	WK_word		*idx_out, *low_out;
	uint8_t		*tags;
	WK_word		idx_acc = 0, low_acc = 0;
	unsigned int	idx_n = 0, low_n = 0;
	unsigned int	n_full, idx_words, low_words, total;
	unsigned int	i;

	/* Single-value page: the caller stores the value itself. */
	for (i = 1; i < WK_NWORDS; i++) {
		if (src_buf[i] != first)
			break;
	}
	if (i == WK_NWORDS)
		return 0;

	if (limit < WK_FULL_OFFSET)
		return -1;

	memset(dict, 0, sizeof(dict));
	tags = (uint8_t *)(dest_buf + WK_HEADER_WORDS);
	full = (WK_word *)((uintptr_t)dest_buf + WK_FULL_OFFSET);
	full_end = (WK_word *)((uintptr_t)dest_buf + (limit & ~3u));
	idx_out = scratch;
	low_out = scratch + WK_IDX_WORDS_MAX;

	for (i = 0; i < WK_NWORDS; i += 4) {
		unsigned int	tagbyte = 0;
		unsigned int	j;

		for (j = 0; j < 4; j++) {
			WK_word		w = src_buf[i + j];
			unsigned int	h, tag;

			if (w == 0) {
				tag = TAG_ZERO;
			} else {
				h = wk_hash(w);
				if (dict[h] == w) {
					tag = TAG_EXACT;
				} else if (((dict[h] ^ w) >> LOW_BITS) == 0) {
					tag = TAG_PARTIAL;
					low_acc |= (w & LOW_MASK) << (LOW_BITS * low_n);
					if (++low_n == 3) {
						*low_out++ = low_acc;
						low_acc = 0;
						low_n = 0;
					}
					dict[h] = w;
				} else {
					tag = TAG_MISS;
					if (full >= full_end)
						return -1;
					*full++ = w;
					dict[h] = w;
				}
				if (tag != TAG_MISS) {
					idx_acc |= (WK_word)h << (4 * idx_n);
					if (++idx_n == 8) {
						*idx_out++ = idx_acc;
						idx_acc = 0;
						idx_n = 0;
					}
				}
			}
			tagbyte |= tag << (2 * j);
		}
		tags[i / 4] = (uint8_t)tagbyte;
	}
	if (idx_n)
		*idx_out++ = idx_acc;
	if (low_n)
		*low_out++ = low_acc;

	n_full = (unsigned int)(full - (WK_word *)((uintptr_t)dest_buf + WK_FULL_OFFSET));
	idx_words = (unsigned int)(idx_out - scratch);
	low_words = (unsigned int)(low_out - (scratch + WK_IDX_WORDS_MAX));
	total = (unsigned int)WK_FULL_OFFSET +
	    (n_full + idx_words + low_words) * (unsigned int)sizeof(WK_word);
	if (total > limit)
		return -1;

	/* Counts of index and low-bit fields, not words, for the decoder. */
	dest_buf[0] = n_full;
	dest_buf[1] = idx_words * 8 - (idx_n ? 8 - idx_n : 0);
	dest_buf[2] = low_words * 3 - (low_n ? 3 - low_n : 0);
	memcpy(full, scratch, idx_words * sizeof(WK_word));
	memcpy(full + idx_words, scratch + WK_IDX_WORDS_MAX,
	    low_words * sizeof(WK_word));

	return (int)total;
}

void
WKdm_decompress_new(WK_word *src_buf, WK_word *dest_buf,
    __unused WK_word *scratch, __unused unsigned int bytes)
{
	WK_word		dict[16];
	const uint8_t	*tags = (const uint8_t *)(src_buf + WK_HEADER_WORDS);
	const WK_word	*full = (const WK_word *)((uintptr_t)src_buf + WK_FULL_OFFSET);
	const WK_word	*idx_in = full + src_buf[0];
	const WK_word	*low_in = idx_in + (src_buf[1] + 7) / 8;
	WK_word		idx_acc = 0, low_acc = 0;
	unsigned int	idx_n = 0, low_n = 0;
	unsigned int	i;

	memset(dict, 0, sizeof(dict));

	for (i = 0; i < WK_NWORDS; i += 4) {
		unsigned int	tagbyte = tags[i / 4];
		unsigned int	j;

		for (j = 0; j < 4; j++, tagbyte >>= 2) {
			unsigned int	tag = tagbyte & 3;
			unsigned int	h;
			WK_word		w;

			switch (tag) {
			case TAG_ZERO:
				w = 0;
				break;
			case TAG_MISS:
				w = *full++;
				dict[wk_hash(w)] = w;
				break;
			default:
				if (idx_n == 0) {
					idx_acc = *idx_in++;
					idx_n = 8;
				}
				h = idx_acc & 0xf;
				idx_acc >>= 4;
				idx_n--;
				w = dict[h];
				if (tag == TAG_PARTIAL) {
					if (low_n == 0) {
						low_acc = *low_in++;
						low_n = 3;
					}
					w = (w & ~LOW_MASK) | (low_acc & LOW_MASK);
					low_acc >>= LOW_BITS;
					low_n--;
					dict[h] = w;
				}
				break;
			}
			dest_buf[i + j] = w;
		}
	}
}
