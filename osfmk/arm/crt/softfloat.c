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
 * IEEE-754 soft-float runtime for the 32-bit ARM kernel.
 *
 * The kernel is built soft-float, so the compiler lowers float/double
 * arithmetic to the compiler-rt helpers below.  The toolchain's
 * libclang_rt.cc_kext.a has no armv7 slice, so the kernel supplies them.
 *
 * Darwin armv7 soft-float ABI: a float travels in r0, a double in r0:r1,
 * exactly like uint32_t / uint64_t.  Everything here is written with
 * integer types only, so this file can never call back into itself.
 *
 * Results match compiler-rt bit for bit: round-to-nearest-even, gradual
 * underflow, overflow to infinity, quiet-NaN propagation, and compiler-rt's
 * saturating float-to-integer conversions and comparison return values.
 */

#include <stdint.h>

typedef uint32_t sf_t;		/* IEEE single, as bits */
typedef uint64_t df_t;		/* IEEE double, as bits */

#define F32_SIGN	0x80000000U
#define F32_INF		0x7F800000U
#define F32_QNAN	0x7FC00000U
#define F32_QUIET	0x00400000U
#define F32_FRAC	0x007FFFFFU

#define F64_SIGN	0x8000000000000000ULL
#define F64_INF		0x7FF0000000000000ULL
#define F64_QNAN	0x7FF8000000000000ULL
#define F64_QUIET	0x0008000000000000ULL
#define F64_FRAC	0x000FFFFFFFFFFFFFULL

#define SF_INLINE	static inline __attribute__((always_inline))

/* Prototypes keep -Wmissing-prototypes quiet; the compiler calls these. */
sf_t __addsf3(sf_t, sf_t);
sf_t __subsf3(sf_t, sf_t);
sf_t __mulsf3(sf_t, sf_t);
sf_t __divsf3(sf_t, sf_t);
sf_t __negsf2(sf_t);
df_t __adddf3(df_t, df_t);
df_t __subdf3(df_t, df_t);
df_t __muldf3(df_t, df_t);
df_t __divdf3(df_t, df_t);
df_t __negdf2(df_t);
df_t __extendsfdf2(sf_t);
sf_t __truncdfsf2(df_t);
int32_t __fixsfsi(sf_t);
int32_t __fixdfsi(df_t);
int64_t __fixsfdi(sf_t);
int64_t __fixdfdi(df_t);
uint32_t __fixunssfsi(sf_t);
uint32_t __fixunsdfsi(df_t);
uint64_t __fixunssfdi(sf_t);
uint64_t __fixunsdfdi(df_t);
sf_t __floatsisf(int32_t);
sf_t __floatunsisf(uint32_t);
sf_t __floatdisf(int64_t);
sf_t __floatundisf(uint64_t);
df_t __floatsidf(int32_t);
df_t __floatunsidf(uint32_t);
df_t __floatdidf(int64_t);
df_t __floatundidf(uint64_t);
int __eqsf2(sf_t, sf_t);
int __nesf2(sf_t, sf_t);
int __ltsf2(sf_t, sf_t);
int __lesf2(sf_t, sf_t);
int __gtsf2(sf_t, sf_t);
int __gesf2(sf_t, sf_t);
int __unordsf2(sf_t, sf_t);
int __eqdf2(df_t, df_t);
int __nedf2(df_t, df_t);
int __ltdf2(df_t, df_t);
int __ledf2(df_t, df_t);
int __gtdf2(df_t, df_t);
int __gedf2(df_t, df_t);
int __unorddf2(df_t, df_t);

/* ------------------------------------------------------------------ */
/* Helpers                                                              */
/* ------------------------------------------------------------------ */

/* Shift right, OR-ing every bit shifted out into bit 0 ("sticky"). */
SF_INLINE uint64_t
jam64(uint64_t a, unsigned int dist)
{
	if (dist == 0)
		return a;
	if (dist >= 64)
		return a != 0;
	return (a >> dist) | ((a << (64 - dist)) != 0);
}

SF_INLINE uint32_t
jam32(uint32_t a, unsigned int dist)
{
	if (dist == 0)
		return a;
	if (dist >= 32)
		return a != 0;
	return (a >> dist) | ((a << (32 - dist)) != 0);
}

/*
 * Round and pack a double.  The value is sig * 2^(exp - 1084), with the
 * leading bit of sig at bit 62 for a normal result; exp is then the
 * biased exponent minus one (the leading bit carries into the exponent
 * field when packed).
 */
static df_t
round_pack64(uint32_t sign, int exp, uint64_t sig)
{
	uint32_t round_bits = (uint32_t)sig & 0x3FF;

	if ((unsigned int)exp >= 0x7FD) {
		if (exp < 0) {
			/* Subnormal (or zero) result: denormalize, then round. */
			sig = jam64(sig, (unsigned int)-exp);
			exp = 0;
			round_bits = (uint32_t)sig & 0x3FF;
		} else if (exp > 0x7FD || sig + 0x200 >= F64_SIGN) {
			return ((df_t)sign << 63) | F64_INF;
		}
	}
	sig = (sig + 0x200) >> 10;
	if (round_bits == 0x200)
		sig &= ~1ULL;		/* tie: round to even */
	if (sig == 0)
		exp = 0;
	return ((df_t)sign << 63) + ((uint64_t)exp << 52) + sig;
}

/* Round and pack a double whose value is sig * 2^x, sig != 0, sig < 2^63. */
static df_t
norm_round_pack64(uint32_t sign, int x, uint64_t sig)
{
	int shift = __builtin_clzll(sig) - 1;

	return round_pack64(sign, x + 1084 - shift, sig << shift);
}

/* As round_pack64, for a float: value = sig * 2^(exp - 156), leading bit 30. */
static sf_t
round_pack32(uint32_t sign, int exp, uint32_t sig)
{
	uint32_t round_bits = sig & 0x7F;

	if ((unsigned int)exp >= 0xFD) {
		if (exp < 0) {
			sig = jam32(sig, (unsigned int)-exp);
			exp = 0;
			round_bits = sig & 0x7F;
		} else if (exp > 0xFD || sig + 0x40 >= F32_SIGN) {
			return (sign << 31) | F32_INF;
		}
	}
	sig = (sig + 0x40) >> 7;
	if (round_bits == 0x40)
		sig &= ~1U;
	if (sig == 0)
		exp = 0;
	return (sign << 31) + ((uint32_t)exp << 23) + sig;
}

/* Round and pack a float whose value is sig * 2^x, sig != 0 (any 64 bits). */
static sf_t
norm_round_pack32(uint32_t sign, int x, uint64_t sig)
{
	int shift;

	if (sig >> 63) {
		sig = jam64(sig, 1);
		x += 1;
	}
	shift = __builtin_clzll(sig) - 1;	/* leading bit to bit 62 */
	sig <<= shift;
	x -= shift;
	return round_pack32(sign, x + 32 + 156, (uint32_t)jam64(sig, 32));
}

/*
 * Unpack a finite non-zero value into (x, m) with value m * 2^x and the
 * leading bit of m at bit 52 (double) or 23 (float); subnormals are
 * normalized.
 */
SF_INLINE void
unpack64(df_t a, int *x, uint64_t *m)
{
	int e = (int)((a >> 52) & 0x7FF);
	uint64_t f = a & F64_FRAC;

	if (e == 0) {
		int shift = __builtin_clzll(f) - 11;
		*m = f << shift;
		*x = 1 - 1075 - shift;
	} else {
		*m = f | (1ULL << 52);
		*x = e - 1075;
	}
}

SF_INLINE void
unpack32(sf_t a, int *x, uint32_t *m)
{
	int e = (int)((a >> 23) & 0xFF);
	uint32_t f = a & F32_FRAC;

	if (e == 0) {
		int shift = __builtin_clz(f) - 8;
		*m = f << shift;
		*x = 1 - 150 - shift;
	} else {
		*m = f | (1U << 23);
		*x = e - 150;
	}
}

/* ------------------------------------------------------------------ */
/* Addition / subtraction                                               */
/* ------------------------------------------------------------------ */

df_t
__adddf3(df_t a, df_t b)
{
	df_t aabs = a & ~F64_SIGN, babs = b & ~F64_SIGN;
	uint32_t sa = (uint32_t)(a >> 63), sb = (uint32_t)(b >> 63);
	int xa, xb;
	uint64_t ma, mb;
	unsigned int d;

	if (aabs >= F64_INF || babs >= F64_INF) {
		if (aabs > F64_INF)
			return a | F64_QUIET;
		if (babs > F64_INF)
			return b | F64_QUIET;
		if (aabs == F64_INF)
			return (babs == F64_INF && sa != sb) ? F64_QNAN : a;
		return b;
	}
	if (aabs == 0)
		return babs == 0 ? (a & b) : b;	/* -0 + -0 = -0, else +0 */
	if (babs == 0)
		return a;

	if (babs > aabs) {			/* make a the larger magnitude */
		df_t t = a; a = b; b = t;
		uint32_t s = sa; sa = sb; sb = s;
	}
	unpack64(a, &xa, &ma);
	unpack64(b, &xb, &mb);
	/* 9 guard bits: leading bit at 61, room for a carry into bit 62. */
	ma <<= 9;
	mb <<= 9;
	d = (unsigned int)(xa - xb);
	mb = jam64(mb, d);
	if (sa == sb) {
		ma += mb;
	} else {
		ma -= mb;
		if (ma == 0)
			return 0;			/* x - x = +0 */
	}
	return norm_round_pack64(sa, xa - 9, ma);
}

df_t
__subdf3(df_t a, df_t b)
{
	return __adddf3(a, b ^ F64_SIGN);
}

sf_t
__addsf3(sf_t a, sf_t b)
{
	sf_t aabs = a & ~F32_SIGN, babs = b & ~F32_SIGN;
	uint32_t sa = a >> 31, sb = b >> 31;
	int xa, xb;
	uint32_t ma32, mb32;
	uint64_t ma, mb;
	unsigned int d;

	if (aabs >= F32_INF || babs >= F32_INF) {
		if (aabs > F32_INF)
			return a | F32_QUIET;
		if (babs > F32_INF)
			return b | F32_QUIET;
		if (aabs == F32_INF)
			return (babs == F32_INF && sa != sb) ? F32_QNAN : a;
		return b;
	}
	if (aabs == 0)
		return babs == 0 ? (a & b) : b;
	if (babs == 0)
		return a;

	if (babs > aabs) {
		sf_t t = a; a = b; b = t;
		uint32_t s = sa; sa = sb; sb = s;
	}
	unpack32(a, &xa, &ma32);
	unpack32(b, &xb, &mb32);
	ma = (uint64_t)ma32 << 38;		/* leading bit at 61 */
	mb = (uint64_t)mb32 << 38;
	d = (unsigned int)(xa - xb);
	mb = jam64(mb, d);
	if (sa == sb) {
		ma += mb;
	} else {
		ma -= mb;
		if (ma == 0)
			return 0;
	}
	return norm_round_pack32(sa, xa - 38, ma);
}

sf_t
__subsf3(sf_t a, sf_t b)
{
	return __addsf3(a, b ^ F32_SIGN);
}

df_t
__negdf2(df_t a)
{
	return a ^ F64_SIGN;
}

sf_t
__negsf2(sf_t a)
{
	return a ^ F32_SIGN;
}

/* ------------------------------------------------------------------ */
/* Multiplication                                                       */
/* ------------------------------------------------------------------ */

df_t
__muldf3(df_t a, df_t b)
{
	df_t aabs = a & ~F64_SIGN, babs = b & ~F64_SIGN;
	uint32_t sign = (uint32_t)((a ^ b) >> 63);
	int xa, xb;
	uint64_t ma, mb, p00, p01, p10, p11, mid, hi, lo;

	if (aabs >= F64_INF || babs >= F64_INF) {
		if (aabs > F64_INF)
			return a | F64_QUIET;
		if (babs > F64_INF)
			return b | F64_QUIET;
		if (aabs == 0 || babs == 0)
			return F64_QNAN;		/* inf * 0 */
		return ((df_t)sign << 63) | F64_INF;
	}
	if (aabs == 0 || babs == 0)
		return (df_t)sign << 63;

	unpack64(a, &xa, &ma);
	unpack64(b, &xb, &mb);
	/* Leading bits at 62 and 63: the 128-bit product's lies at 125/126. */
	ma <<= 10;
	mb <<= 11;
	p00 = (uint64_t)(uint32_t)ma * (uint32_t)mb;
	p01 = (uint64_t)(uint32_t)ma * (uint32_t)(mb >> 32);
	p10 = (uint64_t)(uint32_t)(ma >> 32) * (uint32_t)mb;
	p11 = (uint64_t)(uint32_t)(ma >> 32) * (uint32_t)(mb >> 32);
	mid = (p00 >> 32) + (uint32_t)p01 + (uint32_t)p10;
	lo = (mid << 32) | (uint32_t)p00;
	hi = p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32);
	return norm_round_pack64(sign, xa + xb + 64 - 21, hi | (lo != 0));
}

sf_t
__mulsf3(sf_t a, sf_t b)
{
	sf_t aabs = a & ~F32_SIGN, babs = b & ~F32_SIGN;
	uint32_t sign = (a ^ b) >> 31;
	int xa, xb;
	uint32_t ma, mb;

	if (aabs >= F32_INF || babs >= F32_INF) {
		if (aabs > F32_INF)
			return a | F32_QUIET;
		if (babs > F32_INF)
			return b | F32_QUIET;
		if (aabs == 0 || babs == 0)
			return F32_QNAN;
		return (sign << 31) | F32_INF;
	}
	if (aabs == 0 || babs == 0)
		return sign << 31;

	unpack32(a, &xa, &ma);
	unpack32(b, &xb, &mb);
	return norm_round_pack32(sign, xa + xb, (uint64_t)ma * mb);	/* exact */
}

/* ------------------------------------------------------------------ */
/* Division                                                             */
/* ------------------------------------------------------------------ */

df_t
__divdf3(df_t a, df_t b)
{
	df_t aabs = a & ~F64_SIGN, babs = b & ~F64_SIGN;
	uint32_t sign = (uint32_t)((a ^ b) >> 63);
	int xa, xb, i;
	uint64_t ma, mb, q;

	if (aabs >= F64_INF || babs >= F64_INF) {
		if (aabs > F64_INF)
			return a | F64_QUIET;
		if (babs > F64_INF)
			return b | F64_QUIET;
		if (aabs == F64_INF)
			return babs == F64_INF ? F64_QNAN : (((df_t)sign << 63) | F64_INF);
		return (df_t)sign << 63;		/* x / inf */
	}
	if (babs == 0)
		return aabs == 0 ? F64_QNAN : (((df_t)sign << 63) | F64_INF);
	if (aabs == 0)
		return (df_t)sign << 63;

	unpack64(a, &xa, &ma);
	unpack64(b, &xb, &mb);
	/*
	 * Restoring division, two quotient bits per step.  ma, mb lie in
	 * [2^52, 2^53), so ma < 2*mb holds throughout and the remainder
	 * never needs more than 55 bits.  62 quotient bits leave ample
	 * room below the 53 that survive rounding.
	 */
	q = 0;
	for (i = 0; i < 31; i++) {
		q <<= 2;
		if (ma >= mb) {
			ma -= mb;
			q |= 2;
		}
		ma <<= 1;
		if (ma >= mb) {
			ma -= mb;
			q |= 1;
		}
		ma <<= 1;
	}
	return norm_round_pack64(sign, xa - xb - 61, q | (ma != 0));
}

sf_t
__divsf3(sf_t a, sf_t b)
{
	sf_t aabs = a & ~F32_SIGN, babs = b & ~F32_SIGN;
	uint32_t sign = (a ^ b) >> 31;
	int xa, xb;
	uint32_t ma, mb, q, r;
	uint64_t n;

	if (aabs >= F32_INF || babs >= F32_INF) {
		if (aabs > F32_INF)
			return a | F32_QUIET;
		if (babs > F32_INF)
			return b | F32_QUIET;
		if (aabs == F32_INF)
			return babs == F32_INF ? F32_QNAN : ((sign << 31) | F32_INF);
		return sign << 31;
	}
	if (babs == 0)
		return aabs == 0 ? F32_QNAN : ((sign << 31) | F32_INF);
	if (aabs == 0)
		return sign << 31;

	unpack32(a, &xa, &ma);
	unpack32(b, &xb, &mb);
	/* ma, mb in [2^23, 2^24): (ma << 31) / mb gives a 31- or 32-bit q. */
	n = (uint64_t)ma << 31;
	q = (uint32_t)(n / mb);
	r = (uint32_t)(n - (uint64_t)q * mb);
	return norm_round_pack32(sign, xa - xb - 31, (uint64_t)(q | (r != 0)));
}

/* ------------------------------------------------------------------ */
/* Float <-> double                                                     */
/* ------------------------------------------------------------------ */

df_t
__extendsfdf2(sf_t a)
{
	sf_t aabs = a & ~F32_SIGN;
	uint32_t sign = a >> 31;
	int x;
	uint32_t m;

	if (aabs >= F32_INF) {
		df_t r = ((df_t)sign << 63) | F64_INF;
		if (aabs > F32_INF)
			r |= F64_QUIET | ((df_t)(aabs & F32_FRAC) << 29);
		return r;
	}
	if (aabs == 0)
		return (df_t)sign << 63;
	unpack32(a, &x, &m);
	/* Exact: every float is a normal double. */
	return ((df_t)sign << 63) | ((df_t)(x + 150 - 127 + 1023) << 52) |
	    (((df_t)m << 29) & F64_FRAC);
}

sf_t
__truncdfsf2(df_t a)
{
	df_t aabs = a & ~F64_SIGN;
	uint32_t sign = (uint32_t)(a >> 63);
	int x;
	uint64_t m;

	if (aabs >= F64_INF) {
		sf_t r = (sign << 31) | F32_INF;
		if (aabs > F64_INF)
			r |= F32_QUIET | (uint32_t)((aabs & F64_FRAC) >> 29);
		return r;
	}
	if (aabs == 0)
		return sign << 31;
	unpack64(a, &x, &m);
	return norm_round_pack32(sign, x, m);
}

/* ------------------------------------------------------------------ */
/* Floating point -> integer (truncate; saturate like compiler-rt)      */
/* ------------------------------------------------------------------ */

/*
 * |value| truncated, given that it fits in `bits` bits; returns 0 and
 * sets *big when |value| >= 2^bits (NaN and infinity included).
 */
SF_INLINE uint64_t
df_to_uint(df_t aabs, int bits, int *big)
{
	int e = (int)(aabs >> 52) - 1023;
	uint64_t m = (aabs & F64_FRAC) | (1ULL << 52);

	*big = 0;
	if (e < 0)
		return 0;
	if (e >= bits) {
		*big = 1;
		return 0;
	}
	return e >= 52 ? m << (e - 52) : m >> (52 - e);
}

SF_INLINE uint64_t
sf_to_uint(sf_t aabs, int bits, int *big)
{
	int e = (int)(aabs >> 23) - 127;
	uint64_t m = (aabs & F32_FRAC) | (1U << 23);

	*big = 0;
	if (e < 0)
		return 0;
	if (e >= bits) {
		*big = 1;
		return 0;
	}
	return e >= 23 ? m << (e - 23) : m >> (23 - e);
}

int32_t
__fixdfsi(df_t a)
{
	int big;
	uint32_t u = (uint32_t)df_to_uint(a & ~F64_SIGN, 31, &big);

	if (a >> 63)
		return big ? INT32_MIN : -(int32_t)u;
	return big ? INT32_MAX : (int32_t)u;
}

int64_t
__fixdfdi(df_t a)
{
	int big;
	uint64_t u = df_to_uint(a & ~F64_SIGN, 63, &big);

	if (a >> 63)
		return big ? INT64_MIN : -(int64_t)u;
	return big ? INT64_MAX : (int64_t)u;
}

uint32_t
__fixunsdfsi(df_t a)
{
	int big;
	uint32_t u;

	if (a >> 63)
		return 0;
	u = (uint32_t)df_to_uint(a, 32, &big);
	return big ? UINT32_MAX : u;
}

uint64_t
__fixunsdfdi(df_t a)
{
	int big;
	uint64_t u;

	if (a >> 63)
		return 0;
	u = df_to_uint(a, 64, &big);
	return big ? UINT64_MAX : u;
}

int32_t
__fixsfsi(sf_t a)
{
	int big;
	uint32_t u = (uint32_t)sf_to_uint(a & ~F32_SIGN, 31, &big);

	if (a >> 31)
		return big ? INT32_MIN : -(int32_t)u;
	return big ? INT32_MAX : (int32_t)u;
}

int64_t
__fixsfdi(sf_t a)
{
	int big;
	uint64_t u = sf_to_uint(a & ~F32_SIGN, 63, &big);

	if (a >> 31)
		return big ? INT64_MIN : -(int64_t)u;
	return big ? INT64_MAX : (int64_t)u;
}

uint32_t
__fixunssfsi(sf_t a)
{
	int big;
	uint32_t u;

	if (a >> 31)
		return 0;
	u = (uint32_t)sf_to_uint(a, 32, &big);
	return big ? UINT32_MAX : u;
}

uint64_t
__fixunssfdi(sf_t a)
{
	int big;
	uint64_t u;

	if (a >> 31)
		return 0;
	u = sf_to_uint(a, 64, &big);
	return big ? UINT64_MAX : u;
}

/* ------------------------------------------------------------------ */
/* Integer -> floating point                                            */
/* ------------------------------------------------------------------ */

df_t
__floatsidf(int32_t i)
{
	if (i == 0)
		return 0;
	return norm_round_pack64(i < 0, 0, i < 0 ? -(uint64_t)i & 0xFFFFFFFFU : (uint64_t)i);
}

df_t
__floatunsidf(uint32_t u)
{
	return u ? norm_round_pack64(0, 0, u) : 0;
}

df_t
__floatundidf(uint64_t u)
{
	if (u == 0)
		return 0;
	if (u >> 63)
		return norm_round_pack64(0, 1, jam64(u, 1));
	return norm_round_pack64(0, 0, u);
}

df_t
__floatdidf(int64_t i)
{
	if (i < 0)
		return __floatundidf(-(uint64_t)i) | F64_SIGN;
	return __floatundidf((uint64_t)i);
}

sf_t
__floatsisf(int32_t i)
{
	if (i == 0)
		return 0;
	return norm_round_pack32(i < 0, 0, i < 0 ? -(uint64_t)i & 0xFFFFFFFFU : (uint64_t)i);
}

sf_t
__floatunsisf(uint32_t u)
{
	return u ? norm_round_pack32(0, 0, u) : 0;
}

sf_t
__floatundisf(uint64_t u)
{
	return u ? norm_round_pack32(0, 0, u) : 0;
}

sf_t
__floatdisf(int64_t i)
{
	if (i < 0)
		return __floatundisf(-(uint64_t)i) | F32_SIGN;
	return __floatundisf((uint64_t)i);
}

/* ------------------------------------------------------------------ */
/* Comparisons (compiler-rt return conventions)                         */
/* ------------------------------------------------------------------ */

/* -1, 0, 1 for less, equal, greater; `unord` when either is NaN. */
SF_INLINE int
cmp64(df_t a, df_t b, int unord)
{
	df_t aabs = a & ~F64_SIGN, babs = b & ~F64_SIGN;
	int64_t ai = (int64_t)a, bi = (int64_t)b;

	if (aabs > F64_INF || babs > F64_INF)
		return unord;
	if ((aabs | babs) == 0)
		return 0;			/* +0 == -0 */
	if ((ai & bi) >= 0)			/* at least one non-negative */
		return ai < bi ? -1 : ai > bi;
	return ai > bi ? -1 : ai < bi;		/* both negative */
}

SF_INLINE int
cmp32(sf_t a, sf_t b, int unord)
{
	sf_t aabs = a & ~F32_SIGN, babs = b & ~F32_SIGN;
	int32_t ai = (int32_t)a, bi = (int32_t)b;

	if (aabs > F32_INF || babs > F32_INF)
		return unord;
	if ((aabs | babs) == 0)
		return 0;
	if ((ai & bi) >= 0)
		return ai < bi ? -1 : ai > bi;
	return ai > bi ? -1 : ai < bi;
}

int __ledf2(df_t a, df_t b) { return cmp64(a, b, 1); }
int __eqdf2(df_t a, df_t b) { return cmp64(a, b, 1); }
int __ltdf2(df_t a, df_t b) { return cmp64(a, b, 1); }
int __nedf2(df_t a, df_t b) { return cmp64(a, b, 1); }
int __gedf2(df_t a, df_t b) { return cmp64(a, b, -1); }
int __gtdf2(df_t a, df_t b) { return cmp64(a, b, -1); }

int
__unorddf2(df_t a, df_t b)
{
	return (a & ~F64_SIGN) > F64_INF || (b & ~F64_SIGN) > F64_INF;
}

int __lesf2(sf_t a, sf_t b) { return cmp32(a, b, 1); }
int __eqsf2(sf_t a, sf_t b) { return cmp32(a, b, 1); }
int __ltsf2(sf_t a, sf_t b) { return cmp32(a, b, 1); }
int __nesf2(sf_t a, sf_t b) { return cmp32(a, b, 1); }
int __gesf2(sf_t a, sf_t b) { return cmp32(a, b, -1); }
int __gtsf2(sf_t a, sf_t b) { return cmp32(a, b, -1); }

int
__unordsf2(sf_t a, sf_t b)
{
	return (a & ~F32_SIGN) > F32_INF || (b & ~F32_SIGN) > F32_INF;
}
