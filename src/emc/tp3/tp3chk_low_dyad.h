/*  exact binary64-derived dyadics, for the userspace checker.
 *  bounds all magnitude intermediates at 144 64-bit limbs. */
#ifndef TP3CHK_LOW_DYAD_H
#define TP3CHK_LOW_DYAD_H

#define OD62_LIMBS 144
typedef struct {
    uint64_t limb[OD62_LIMBS];  /* little-endian magnitude */
    unsigned n;
    int shift;                 /* mathematical factor 2^shift */
    int sign;
} od62_dyad;

/* Used only for binary64 words which the caller already checked finite. */
static inline od62_dyad od62_word(double x)
{
    od62_dyad v;
    const uint64_t bits = chk_dbits(x);
    const unsigned expo = (unsigned)(bits >> 52) & 0x7ffu;
    v.limb[0] = (bits & UINT64_C(0xfffffffffffff)) | (expo ? UINT64_C(1) << 52 : 0);
    v.n = v.limb[0] != 0;
    v.shift = expo ? (int)expo - 1075 : -1074;
    v.sign = v.n ? ((bits >> 63) ? -1 : 1) : 0;
    return v;
}

static inline void od62_copy(od62_dyad *out, const od62_dyad *in)
{
    if (out == in) return;
    out->n = in->n;
    out->shift = in->shift;
    out->sign = in->sign;
    memcpy(out->limb, in->limb, in->n * sizeof(in->limb[0]));
}

static inline void od62_trim(od62_dyad *x)
{
    while (x->n && x->limb[x->n - 1] == 0) --x->n;
    if (!x->n) x->sign = 0;
}

static inline unsigned od62_bits(const od62_dyad *v)
{
    return v->n ? (v->n - 1u) * 64u + 64u - (unsigned)__builtin_clzll(v->limb[v->n - 1]) : 0;
}

/* Word of the magnitude after alignment to the common (smaller) exponent. */
static inline uint64_t od62_aligned(const od62_dyad *v, unsigned i, int shift)
{
    const unsigned gap = (unsigned)(v->shift - shift);
    const unsigned words = gap / 64u, bits = gap % 64u;
    if (i < words) return 0;
    const unsigned k = i - words;
    uint64_t result = k < v->n ? v->limb[k] << bits : 0;
    if (bits && k > 0 && k - 1 < v->n) result |= v->limb[k - 1] >> (64u - bits);
    return result;
}

static inline int od62_compare_magnitude(const od62_dyad *a, const od62_dyad *b)
{
    if (!a->n || !b->n) return (a->n != 0) - (b->n != 0);
    const int atop = a->shift + (int)od62_bits(a);
    const int btop = b->shift + (int)od62_bits(b);
    if (atop != btop) return atop > btop ? 1 : -1;
    const int shift = a->shift < b->shift ? a->shift : b->shift;
    unsigned i = (unsigned)(atop - shift + 63) / 64u;
    while (i) {
        --i;
        const uint64_t x = od62_aligned(a, i, shift);
        const uint64_t y = od62_aligned(b, i, shift);
        if (x != y) return x > y ? 1 : -1;
    }
    return 0;
}

static inline int od62_compare(const od62_dyad *a, const od62_dyad *b)
{
    if (a->sign != b->sign) return (a->sign > b->sign) - (a->sign < b->sign);
    return a->sign * od62_compare_magnitude(a, b);
}

static inline int od62_sum(od62_dyad *out, const od62_dyad *a, const od62_dyad *b, int sub)
{
    const int bsign = sub ? -b->sign : b->sign;
    if (!a->sign || !bsign) {
        const int sign = a->sign ? a->sign : bsign;
        od62_copy(out, a->sign ? a : b);
        out->sign = sign;
        return 1;
    }
    od62_dyad r;
    r.shift = a->shift < b->shift ? a->shift : b->shift;
    const unsigned abit = od62_bits(a) + (unsigned)(a->shift - r.shift);
    const unsigned bbit = od62_bits(b) + (unsigned)(b->shift - r.shift);
    r.n = ((abit > bbit ? abit : bbit) + 63u) / 64u;
    if (r.n > OD62_LIMBS) return 0;
    r.sign = a->sign;
    if (a->sign == bsign) {
        uint64_t carry = 0;
        for (unsigned i = 0; i < r.n; i++) {
            const __uint128_t w = (__uint128_t)od62_aligned(a, i, r.shift)
                + od62_aligned(b, i, r.shift) + carry;
            r.limb[i] = (uint64_t)w;
            carry = (uint64_t)(w >> 64);
        }
        if (carry) {
            if (r.n == OD62_LIMBS) return 0;
            r.limb[r.n++] = carry;
        }
    } else {
        const int order = od62_compare_magnitude(a, b);
        const od62_dyad *larger = order < 0 ? b : a;
        const od62_dyad *smaller = order < 0 ? a : b;
        uint64_t borrow = 0;
        if (order < 0) r.sign = bsign;
        for (unsigned i = 0; i < r.n; i++) {
            const uint64_t x = od62_aligned(larger, i, r.shift);
            const uint64_t y = od62_aligned(smaller, i, r.shift);
            const __uint128_t term = (__uint128_t)y + borrow;
            r.limb[i] = (uint64_t)((__uint128_t)x - term);
            borrow = (__uint128_t)x < term;
        }
    }
    od62_trim(&r);
    od62_copy(out, &r);
    return 1;
}

static inline int od62_product(od62_dyad *out, const od62_dyad *a, const od62_dyad *b)
{
    od62_dyad r;
    if (!a->n || !b->n) {
        out->n = 0;
        out->sign = 0;
        out->shift = 0;
        return 1;
    }
    r.n = a->n + b->n;
    if (r.n > OD62_LIMBS + 1u) return 0;
    if (r.n > OD62_LIMBS) r.n = OD62_LIMBS;
    r.sign = a->sign * b->sign;
    r.shift = a->shift + b->shift;
    memset(r.limb, 0, r.n * sizeof(r.limb[0]));
    for (unsigned i = 0; i < a->n; i++) {
        uint64_t carry = 0;
        for (unsigned j = 0; j < b->n; j++) {
            const __uint128_t w = (__uint128_t)a->limb[i] * b->limb[j] + r.limb[i + j] + carry;
            r.limb[i + j] = (uint64_t)w;
            carry = (uint64_t)(w >> 64);
        }
        if (i + b->n == r.n) {
            if (carry) return 0;
        } else {
            r.limb[i + b->n] = carry;
        }
    }
    od62_trim(&r);
    od62_copy(out, &r);
    return 1;
}

#endif
