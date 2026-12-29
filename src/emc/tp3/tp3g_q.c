/* tp3g_q.c: stage 2, S1.1b (see tp3g_q.h). Every function accepts its result aliasing an operand. */
#include <math.h>
#include <string.h>
#include "tp3g_q.h"

static void zcp(tp3g_z *r, const tp3g_z *a)
{
    if (r != a) {
        r->neg = a->neg;
        r->n = a->n;
        memcpy(r->d, a->d, sizeof(uint32_t) * a->n);
    }
}

static void norm(tp3g_z *r)
{
    while (r->n > 0 && r->d[r->n - 1] == 0)
        r->n--;
    if (r->n == 0)
        r->neg = 0;
}

int tp3g_z_bits(const tp3g_z *a)
{
    uint32_t t;
    int b = 0;

    if (a->n == 0)
        return 0;
    for (t = a->d[a->n - 1]; t; t >>= 1)
        b++;
    return 32 * (a->n - 1) + b;
}

/* the overflow rule (s.3.2) on a normalized result */
static void check(tp3g_qc *c, tp3g_z *r)
{
    int b = tp3g_z_bits(r);

    if (b > TP3G_Q_MAXBITS) {
        c->ovf = 1;
        r->n = r->neg = 0;
    } else if (b > c->maxbits) {
        c->maxbits = b;
    }
}

void tp3g_z_u64(tp3g_z *r, uint64_t u, int neg)
{
    r->d[0] = (uint32_t)u;
    r->d[1] = (uint32_t)(u >> 32);
    r->n = 2;
    r->neg = neg;
    norm(r);
}

int tp3g_z_sign(const tp3g_z *a)
{
    return a->n == 0 ? 0 : (a->neg ? -1 : 1);
}

static int cmpmag(const tp3g_z *a, const tp3g_z *b)
{
    int i;

    if (a->n != b->n)
        return a->n < b->n ? -1 : 1;
    for (i = a->n - 1; i >= 0; i--)
        if (a->d[i] != b->d[i])
            return a->d[i] < b->d[i] ? -1 : 1;
    return 0;
}

int tp3g_z_cmp(const tp3g_z *a, const tp3g_z *b)
{
    int sa = tp3g_z_sign(a), sb = tp3g_z_sign(b);

    if (sa != sb)
        return sa < sb ? -1 : 1;
    return sa >= 0 ? cmpmag(a, b) : -cmpmag(a, b);
}

/* |a| - |b| into r, |a| >= |b|; r may be a (each limb is read before it is written) */
static void submag(tp3g_z *r, const tp3g_z *a, const tp3g_z *b)
{
    int64_t br = 0;
    int i;

    for (i = 0; i < a->n; i++) {
        br += (int64_t)a->d[i] - (i < b->n ? b->d[i] : 0);
        r->d[i] = (uint32_t)br;
        br = br < 0 ? -1 : 0;
    }
    r->n = a->n;
    norm(r);
}

/* a + (-1)^bneg |b| */
static void addsg(tp3g_qc *c, tp3g_z *r, const tp3g_z *a, const tp3g_z *b, int bneg)
{
    tp3g_z t;
    int i;

    if (a->neg == bneg || b->n == 0) {
        const tp3g_z *x = a->n >= b->n ? a : b, *y = x == a ? b : a;
        uint64_t cy = 0;
        for (i = 0; i < x->n; i++) {
            cy += (uint64_t)x->d[i] + (i < y->n ? y->d[i] : 0);
            t.d[i] = (uint32_t)cy;
            cy >>= 32;
        }
        t.n = x->n;
        if (cy && t.n == TP3G_Q_LIMBS) {
            c->ovf = 1;           /* unreachable while every operand has <= 4,095 bits */
            t.n = 0;
        } else if (cy)
            t.d[t.n++] = (uint32_t)cy;
        t.neg = a->n ? a->neg : bneg;
    } else if (cmpmag(a, b) >= 0) {
        submag(&t, a, b);
        t.neg = a->neg;
    } else {
        submag(&t, b, a);
        t.neg = bneg;
    }
    norm(&t);
    check(c, &t);
    zcp(r, &t);
}

void tp3g_z_add(tp3g_qc *c, tp3g_z *r, const tp3g_z *a, const tp3g_z *b) { addsg(c, r, a, b, b->neg); }
void tp3g_z_sub(tp3g_qc *c, tp3g_z *r, const tp3g_z *a, const tp3g_z *b) { addsg(c, r, a, b, !b->neg); }

void tp3g_z_mul(tp3g_qc *c, tp3g_z *r, const tp3g_z *a, const tp3g_z *b)
{
    uint32_t t[2 * TP3G_Q_LIMBS];
    int i, k, n = a->n + b->n, neg = a->neg != b->neg;

    if (a->n == 0 || b->n == 0 || tp3g_z_bits(a) + tp3g_z_bits(b) - 1 > TP3G_Q_MAXBITS) {
        if (a->n && b->n)
            c->ovf = 1;           /* the product has at least bits(a) + bits(b) - 1 bits */
        r->n = r->neg = 0;
        return;
    }
    memset(t, 0, sizeof(uint32_t) * n);
    for (i = 0; i < a->n; i++) {
        uint64_t cy = 0;
        for (k = 0; k < b->n; k++) {
            cy += (uint64_t)a->d[i] * b->d[k] + t[i + k];
            t[i + k] = (uint32_t)cy;
            cy >>= 32;
        }
        t[i + b->n] = (uint32_t)cy;
    }
    while (n > 0 && t[n - 1] == 0)
        n--;
    if (n > TP3G_Q_LIMBS) {
        c->ovf = 1;
        r->n = r->neg = 0;
        return;
    }
    memcpy(r->d, t, sizeof(uint32_t) * n);
    r->n = n;
    r->neg = neg;
    norm(r);
    check(c, r);
}

void tp3g_z_mulu(tp3g_qc *c, tp3g_z *r, const tp3g_z *a, uint64_t u)
{
    tp3g_z w;

    tp3g_z_u64(&w, u, 0);
    tp3g_z_mul(c, r, a, &w);
}

void tp3g_z_shl(tp3g_qc *c, tp3g_z *r, const tp3g_z *a, int s)
{
    tp3g_z t;
    int i, w = s / 32, sh = s % 32;

    if (a->n == 0 || s == 0) {
        zcp(r, a);
        return;
    }
    if (tp3g_z_bits(a) + s > TP3G_Q_MAXBITS) {
        c->ovf = 1;
        r->n = r->neg = 0;
        return;
    }
    t.n = a->n + w + 1 < TP3G_Q_LIMBS ? a->n + w + 1 : TP3G_Q_LIMBS;
    memset(t.d, 0, sizeof(uint32_t) * t.n);
    for (i = 0; i < a->n; i++) {
        uint64_t v = (uint64_t)a->d[i] << sh;
        t.d[i + w] |= (uint32_t)v;
        if (i + w + 1 < TP3G_Q_LIMBS)
            t.d[i + w + 1] |= (uint32_t)(v >> 32);
    }
    t.neg = a->neg;
    norm(&t);
    check(c, &t);
    zcp(r, &t);
}

/* |p| = q |d| + r, 0 <= r < |d|, d != 0: binary long division over the quotient's bits only */
static void divmag(tp3g_qc *c, tp3g_z *q, tp3g_z *r, const tp3g_z *p, const tp3g_z *d)
{
    tp3g_z b;
    int i, s = tp3g_z_bits(p) - tp3g_z_bits(d);

    zcp(r, p);
    r->neg = 0;
    q->n = q->neg = 0;
    if (s < 0)
        return;
    tp3g_z_shl(c, &b, d, s);
    b.neg = 0;
    q->n = s / 32 + 1;
    memset(q->d, 0, sizeof(uint32_t) * q->n);
    for (i = s; i >= 0; i--) {
        int k;
        if (cmpmag(r, &b) >= 0) {
            submag(r, r, &b);
            q->d[i / 32] |= 1u << (i % 32);
        }
        for (k = 0; k < b.n; k++)          /* b >>= 1 */
            b.d[k] = (b.d[k] >> 1) | (k + 1 < b.n ? b.d[k + 1] << 31 : 0);
        norm(&b);
    }
    norm(q);
}

int tp3g_z_round_he(tp3g_qc *c, tp3g_z *q, const tp3g_z *p, const tp3g_z *d, int *tie)
{
    tp3g_z f, r, one, r2;
    int cmp, up;

    *tie = 0;
    if (tp3g_z_sign(d) <= 0) {
        c->ovf = 1;
        q->n = q->neg = 0;
        return 0;
    }
    divmag(c, &f, &r, p, d);
    tp3g_z_u64(&one, 1, 0);
    if (p->neg) {                           /* floor for p < 0: -(q0 + (r0 > 0)), r = d - r0 */
        f.neg = f.n > 0;
        if (r.n) {
            tp3g_z_sub(c, &f, &f, &one);
            tp3g_z_sub(c, &r, d, &r);
        }
    }
    tp3g_z_add(c, &r2, &r, &r);
    cmp = cmpmag(&r2, d);
    *tie = cmp == 0;
    up = cmp > 0 || (cmp == 0 && f.n > 0 && (f.d[0] & 1));
    if (up)
        tp3g_z_add(c, &f, &f, &one);
    zcp(q, &f);
    return up;
}

void tp3g_dy_of(tp3g_qc *c, tp3g_dy *r, double x)
{
    int e, k;
    double f = frexp(x, &e);

    tp3g_z_u64(&r->m, (uint64_t)ldexp(fabs(f), 53), x < 0.0);
    k = 53 - e;
    if (k < 0) {
        tp3g_z_shl(c, &r->m, &r->m, -k);
        k = 0;
    }
    r->k = r->m.n ? k : 0;
}

/* a and b on the common exponent max(ka, kb): shifted up, never down (no loss) */
static int align(tp3g_qc *c, tp3g_z *sa, tp3g_z *sb, const tp3g_dy *a, const tp3g_dy *b)
{
    int k = a->k > b->k ? a->k : b->k;

    tp3g_z_shl(c, sa, &a->m, k - a->k);
    tp3g_z_shl(c, sb, &b->m, k - b->k);
    return k;
}

void tp3g_dy_add(tp3g_qc *c, tp3g_dy *r, const tp3g_dy *a, const tp3g_dy *b)
{
    tp3g_z sa, sb;

    r->k = align(c, &sa, &sb, a, b);
    tp3g_z_add(c, &r->m, &sa, &sb);
}

void tp3g_dy_sub(tp3g_qc *c, tp3g_dy *r, const tp3g_dy *a, const tp3g_dy *b)
{
    tp3g_z sa, sb;

    r->k = align(c, &sa, &sb, a, b);
    tp3g_z_sub(c, &r->m, &sa, &sb);
}

void tp3g_dy_mul(tp3g_qc *c, tp3g_dy *r, const tp3g_dy *a, const tp3g_dy *b)
{
    int k = a->k + b->k;

    tp3g_z_mul(c, &r->m, &a->m, &b->m);
    r->k = k;
}

void tp3g_dy_mulu(tp3g_qc *c, tp3g_dy *r, const tp3g_dy *a, uint64_t u)
{
    tp3g_z_mulu(c, &r->m, &a->m, u);
    r->k = a->k;
}

int tp3g_dy_cmp(tp3g_qc *c, const tp3g_dy *a, const tp3g_dy *b)
{
    tp3g_z sa, sb;

    align(c, &sa, &sb, a, b);
    return tp3g_z_cmp(&sa, &sb);
}

static int bit(const tp3g_z *a, int i) { return (a->d[i / 32] >> (i % 32)) & 1; }

int tp3g_dy_to_double(const tp3g_dy *a, double *x)
{
    int nb = tp3g_z_bits(&a->m), sh = nb - 53, i, half = 0, sticky = 0;
    uint64_t top = 0;
    double r;

    if (nb == 0 || nb - 1 - a->k < -1022)   /* zero or below the normal range */
        return TP3G_Q_INVALID;
    if (sh < 0)
        sh = 0;
    for (i = nb - 1; i >= sh; i--)
        top = (top << 1) | (uint64_t)bit(&a->m, i);
    if (sh > 0) {
        half = bit(&a->m, sh - 1);
        for (i = 0; i < sh - 1 && !sticky; i++)
            sticky = bit(&a->m, i);
    }
    if (half && (sticky || (top & 1)))         /* half-even */
        top++;
    r = ldexp((double)top, sh - a->k);          /* exact: top <= 2^53 in the normal range */
    if (isinf(r))
        return TP3G_Q_INVALID;
    *x = a->m.neg ? -r : r;
    return 0;
}

/* S1.5c: float(Fraction(m, 2^k 5^n)), Python's correctly rounded half-even float of the scaled E8 values (s1lib.py
 * stream_ticks_time: v = V / 10^6, a = A / 10^3, d = D / 10^3, t0 = T0 / 10^3). One long division of |m| 2^s by 5^n with s chosen so the
 * quotient has at least 56 bits; the remainder joins the sticky bit. Zero -> +0.0. Outside the normal range (below 2^-1022, or 2^1024 and
 * above) and n outside 0..27 -> TP3G_Q_INVALID (Python would give a subnormal or raise OverflowError: never a wrong value here). */
int tp3g_dy_to_double5(const tp3g_dy *a, int n5, double *x)
{
    tp3g_qc c = { 0, 0 };
    tp3g_z d, p, q, r;
    int i, s, nb, sh, half = 0, sticky = 0, e;
    uint64_t top = 0;
    double v;

    if (n5 < 0 || n5 > 27)
        return TP3G_Q_INVALID;
    if (a->m.n == 0) {
        *x = 0.0;
        return 0;
    }
    tp3g_z_u64(&d, 1, 0);
    for (i = 0; i < n5; i++)
        tp3g_z_mulu(&c, &d, &d, 5);
    zcp(&p, &a->m);
    p.neg = 0;
    s = 56 + tp3g_z_bits(&d) - tp3g_z_bits(&p);
    if (s < 0)
        s = 0;
    tp3g_z_shl(&c, &p, &p, s);
    if (c.ovf)
        return TP3G_Q_INVALID;
    divmag(&c, &q, &r, &p, &d);
    if (c.ovf)
        return TP3G_Q_INVALID;
    nb = tp3g_z_bits(&q);                       /* >= 56 by the choice of s */
    sh = nb - 53;
    for (i = nb - 1; i >= sh; i--)
        top = (top << 1) | (uint64_t)bit(&q, i);
    half = bit(&q, sh - 1);
    for (i = 0; i < sh - 1 && !sticky; i++)
        sticky = bit(&q, i);
    if (r.n)
        sticky = 1;
    if (half && (sticky || (top & 1)))          /* half-even */
        top++;
    e = sh - s - a->k;                          /* value = top 2^e */
    if (nb - 1 - s - a->k < -1022)              /* below the normal range (top's rounding carry can only raise it) */
        return TP3G_Q_INVALID;
    v = ldexp((double)top, e);                  /* exact: top <= 2^53, e >= -1074 */
    if (isinf(v))
        return TP3G_Q_INVALID;
    *x = a->m.neg ? -v : v;
    return 0;
}
