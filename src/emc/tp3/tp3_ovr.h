/* TP3 M3b C1 ( DELTA section 4): , the exact downward binary64 cap of "programmed speed x override".
 *
 * tp3_ovr_mul(v, ovr) is RD(v * ovr): the largest binary64 that is not above the exact real product, for every finite
 * positive v and ovr (subnormal and underflowing products included; a product that overflows gives DBL_MAX, the largest word
 * below the exact product, and not +Inf). It differs from the plain product v * ovr in one case only: the rounded product
 * is above the exact one (40.0 * 0.29 = 0x4027333333333333 is above 11.5999999999999992006...), and then it is the next
 * binary64 toward zero. Everything else returns the plain product exactly as the callers computed it before: a zero of
 * either sign, a negative, NaN or infinite operand. ovr == 1.0 returns at once (v * 1.0 is exact).
 *
 * No input window: there is no lower or upper acceptance bound on v or ovr beyond "finite and positive".
 *
 * nRT path (no TP3_RTAPI; C11, links libm): e = fma(v, ovr, -r) is the exactly signed residual; step down when signbit(e).
 * signbit and not "e < 0": a residual below half the smallest subnormal rounds to -0.0 (v = 0x1.fffffffffffffp-538,
 * ovr = 0x1p-537: exact (1 - 2^-53) 2^-1074, r = 2^-1074, e = -2^-1127, fma gives -0.0), and an exact zero residual
 * gives +0.0. Round-to-nearest is assumed for that rule (under round toward -inf an exact zero would be -0.0).
 *
 * RT path (TP3_RTAPI; no libm: the RTAI kernel branch of rtapi_math.h has neither fma nor nextafter): an exact integer
 * comparison of the operand words and the rounded product word. With v = mv 2^ev, ovr = mo 2^eo, r = mr 2^er (the
 * integer significand and the lsb exponent, from the bits; subnormals use mr < 2^52 and 2^-1074), P = mv mo < 2^106 and
 * s = er - ev - eo, the exact product is P 2^(ev+eo) and the product word mr 2^er = (mr 2^s) 2^(ev+eo). r is a faithful
 * rounding, so |P - mr 2^s| < 2^s (at most 2^(s-1) for round to nearest). Then:
 *   s <= 0:   P 2^-s and mr are integers closer than 1, so equal: the product is exact, keep r.
 *   1..63:    |P - mr 2^s| < 2^63, so the sign of (P mod 2^64) - ((mr << s) mod 2^64) taken modulo 2^64 is the sign of
 *             P - mr 2^s: clamp when negative (r above the exact product).
 *   64..105:  P < mr 2^s  iff  floor(P / 2^s) < mr, and floor(P / 2^s) = high64(P) >> (s - 64).
 *   >= 106:   P < 2^106 <= 2^s <= mr 2^s: clamp.
 * Clamp = the bits of r minus one (r > 0 is finite: the next word toward zero, as nextafter(r, 0.0); the minimum
 * normal goes to the maximum subnormal and the minimum subnormal to +0.0). r == 0: below the exact product, keep.
 * r == +Inf: DBL_MAX. Straight-line integer code, one 64-bit multiply (and four 32 x 32 limb products
 * more only for s >= 64, i.e. a subnormal product), no loop, no call, no libm, no 128-bit type, no division.
 *
 * What both paths need from the platform: the plain product r = v * ovr is a binary64 value within one ulp of the
 * exact product (round to nearest, or any faithful rounding; this holds for an x87 build too, where the product is
 * staged through a volatile double so that it is a binary64 word, and double rounding keeps it faithful). Neither
 * path depends on -ffp-contract: r is formed alone and no add consumes a product. The nRT path also needs the default
 * rounding mode (see above) and an fma that is exact (C11); flush-to-zero or denormals-are-zero in the FP control word
 * can only turn a tiny product into 0, which is below the exact product and so never wrong in the safe direction.
 * t_od5_clamp checks these assumptions at run time on the bench. */
#ifndef TP3_OVR_H
#define TP3_OVR_H
#include "tp3_port.h"

#define TP3_OVR_MANT  0x000fffffffffffffull      /* the 52 fraction bits */
#define TP3_OVR_HIDE  0x0010000000000000ull      /* the hidden bit of a normal number */
#define TP3_OVR_POSMX 0x7fefffffffffffffull      /* the bits of DBL_MAX: the largest positive finite word */
#define TP3_OVR_INF   0x7ff0000000000000ull

/* the plain product as a binary64 word (a volatile store only where the compiler may keep excess precision) */
static inline double tp3_ovr_prod(double v, double ovr)
{
#if defined(__FLT_EVAL_METHOD__) && __FLT_EVAL_METHOD__ == 0
    return v * ovr;
#else
    volatile double r = v * ovr;
    return r;
#endif
}

static inline uint64_t tp3_ovr_bits(double d)
{
    uint64_t u;
    memcpy(&u, &d, sizeof u);
    return u;
}

static inline double tp3_ovr_word(uint64_t u)
{
    double d;
    memcpy(&d, &u, sizeof d);
    return d;
}

/* u = the bits of a positive finite nonzero binary64: x = *m * 2^*e, *m < 2^53 (subnormal: *m < 2^52, *e = -1074) */
static inline void tp3_ovr_split(uint64_t u, uint64_t *m, int *e)
{
    int ex = (int)(u >> 52);
    *m = (u & TP3_OVR_MANT) | (ex != 0 ? TP3_OVR_HIDE : 0u);
    *e = (ex != 0 ? ex : 1) - 1075;
}

/* the high 64 bits of a * b for a, b < 2^53 (32-bit limbs; no 128-bit type) */
static inline uint64_t tp3_ovr_mulhi(uint64_t a, uint64_t b)
{
    uint64_t a0 = a & 0xffffffffu, a1 = a >> 32, b0 = b & 0xffffffffu, b1 = b >> 32;
    uint64_t t = a0 * b0;
    uint64_t u = a1 * b0 + (t >> 32);
    uint64_t w = a0 * b1 + (u & 0xffffffffu);
    return a1 * b1 + (u >> 32) + (w >> 32);
}

/* the RT path: exact integer comparison, no libm */
static inline double tp3_ovr_mul_int(double v, double ovr)
{
    double r = tp3_ovr_prod(v, ovr);
    if (ovr == 1.0) return r;                                       /* the common case: v * 1.0 is exact */
    uint64_t uv = tp3_ovr_bits(v), uo = tp3_ovr_bits(ovr), ur = tp3_ovr_bits(r);
    if (uv - 1u >= TP3_OVR_POSMX || uo - 1u >= TP3_OVR_POSMX) return r;   /* zero, negative, NaN, infinite: the plain product */
    if (ur == 0u) return r;                                         /* below the exact product */
    if (ur > TP3_OVR_POSMX) return ur == TP3_OVR_INF ? tp3_ovr_word(TP3_OVR_POSMX) : r;   /* overflow: DBL_MAX */
    uint64_t mv, mo, mr;
    int ev, eo, er, s, clamp;
    tp3_ovr_split(uv, &mv, &ev);
    tp3_ovr_split(uo, &mo, &eo);
    tp3_ovr_split(ur, &mr, &er);
    s = er - ev - eo;
    if (s <= 0) return r;                                           /* the product is exact */
    if (s < 64) {
        clamp = ((mv * mo - (mr << s)) >> 63) != 0u;                /* sign of P - mr 2^s, modulo 2^64 */
    } else if (s < 106) {
        clamp = (tp3_ovr_mulhi(mv, mo) >> (s - 64)) < mr;           /* P < mr 2^s */
    } else {
        clamp = 1;
    }
    return clamp ? tp3_ovr_word(ur - 1u) : r;
}

#ifndef TP3_RTAPI
/* the nRT path: C11 fma and nextafter */
static inline double tp3_ovr_mul_fma(double v, double ovr)
{
    double r = tp3_ovr_prod(v, ovr);
    if (ovr == 1.0) return r;
    if (!(v > 0.0 && v <= DBL_MAX && ovr > 0.0 && ovr <= DBL_MAX)) return r;
    if (r > DBL_MAX) return DBL_MAX;                                /* overflow of finite operands */
    if (r > 0.0 && signbit(fma(v, ovr, -r))) return nextafter(r, 0.0);
    return r;
}
#endif

/* the product the callers use: RT objects take the libm-free path, nRT objects the C11 one; the same function of (v, ovr) */
static inline double tp3_ovr_mul(double v, double ovr)
{
#ifdef TP3_RTAPI
    return tp3_ovr_mul_int(v, ovr);
#else
    return tp3_ovr_mul_fma(v, ovr);
#endif
}
#endif
