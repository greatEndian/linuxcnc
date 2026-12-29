/* axjudge.h: the judge of the limits axis by axis, stand-alone.
 * Does constant-jerk motion along lines, arcs and blends keep, for EVERY axis at EVERY moment, with their signs,
 *     U = v r',   B = a r' + v^2 r'',   Q = j r' + 3 v a r'' + v^3 r'''
 * inside that axis's speed, acceleration and jerk limit? The limit that counts is C = L (1 + 1e-7). Motion and geometry
 * words are exact binary64 numbers of a continuous-time path. AXJ_OK is a proof; what is not proved is REFUSED.
 * Not here: the joins of the path (the checker's join tests stay), packet and chain checks, feed rules.
 * Rounding (no libm function is trusted for it): round to nearest, then every result r widened by
 * d = |r| 2^-52 + 2^-400 >= ulp(r), so fl(r - d) <= r - ulp(r) <= exact, likewise above. Blend derivatives: one Taylor shift
 * per node in binary64 with the a-priori bound 32 2^-53 sum C(j,k)|c_j| (a term passes at most 14 operations, |q| <= 1.01).
 * Sine, cosine: own reduction by pi/2 in four parts and Taylor series, error <= 2^-49 for |x| < 1e6. State between pieces:
 * 6 s, v and a as exact sums of doubles, so rest and border decisions are exact.
 * Build: -std=c11 -ffp-contract=off, no -ffast-math. No heap, no global state. Per span judged: at most AXJ_MAXNODE nodes,
 * depth at most AXJ_DEPTH, a fixed amount of work per node; a line has no bisection; a border costs at most AXJ_BRK + 32
 * position evaluations. */
#ifndef AXJUDGE_H
#define AXJUDGE_H
#include <math.h>
#include "tpn_geom.h"               /* tpn_geom, tpn_blend, tpn_axlim */
#include "tp3_ring.h"               /* tp3_piece: kind, u0, bdeg */
#define AXJ_NAX 9
#define AXJ_DEPTH 30                /* deepest bisection of one time span */
#define AXJ_MAXNODE 512             /* most nodes of one time span */
#define AXJ_BRK 60                  /* bisection steps that bracket a border crossing, each side */
#define AXJ_XN 48                   /* terms of an exact sum */
#define AXJ_REV 1e-9                /* a speed below -AXJ_REV (1 + |v|) is backward travel: refused. Above it the motion stands: the floor of the walks of the checker;
                                     * rounding leaves up to 2e-11 mm/s at the end of a stop. The way back is below 1e-9 mm. It is judged on the piece where
                                     * the walk stands, not on the piece behind it: 3 v a r'' of that piece is below 3e-9 a / R there, under 1e-2 mm/s^3 at
                                     * 20000 mm/s^2 on a radius of 0.01 mm; an axis that only the piece behind has gets its jerk for some microseconds at most
                                     * and moves less than 1e-14 mm by it, which no servo cycle shows */
#define AXJ_REST_V 1e-9             /* the end of a stop, the same words as realtime (TP3_X1_REST_V, TP3_X1_REST_A) and the walk of the checker */
#define AXJ_REST_A 1e-6
enum { AXJ_OK = 0, AXJ_LIMIT, AXJ_UNDECIDED, AXJ_COVERAGE, AXJ_REST, AXJ_REVERSE, AXJ_BAD_INPUT };
enum { AXJ_SPEED = 0, AXJ_ACC = 1, AXJ_JERK = 2 };
typedef struct {
    int code;                       /* AXJ_OK or the reason of the refusal */
    int axis, quantity;             /* 0..8 (X..W) and AXJ_SPEED / ACC / JERK; -1 where it has no meaning */
    int mpiece, ppiece;             /* motion piece and path piece */
    double t;                       /* s from the start of the walk (of the piece for axj_piece) */
    double value, limit;            /* signed axis value (LIMIT: certainly beyond; UNDECIDED: far end of the range), L */
    int depth, nodes;               /* largest depth and total nodes used (also when accepted) */
} axj_why;
typedef struct { const tp3_piece *q; double s0, s1; } axj_span;     /* one path piece on [s0, s1] */
typedef struct { double j, h; } axj_mp;                             /* one motion piece of constant jerk */
typedef struct { int n, bad; double x[AXJ_XN]; } axj_x;             /* exact sum, smallest term first */
typedef struct { axj_x s6, v, a; double t; } axj_state;             /* exact 6 s, v, a; time walked */
/* ---- intervals ------------------------------------------------------------------------------------------------------- */
typedef struct { double lo, hi; } axj_iv;
static inline double axj_dn(double r) { return r - (fabs(r) * 0x1p-52 + 0x1p-400); }
static inline double axj_up(double r) { return r + (fabs(r) * 0x1p-52 + 0x1p-400); }
static inline axj_iv axj_pt(double x) { axj_iv r = { x, x }; return r; }
static inline axj_iv axj_mk(double lo, double hi) { axj_iv r = { lo, hi }; return r; }
static inline axj_iv axj_add(axj_iv a, axj_iv b) { return axj_mk(axj_dn(a.lo + b.lo), axj_up(a.hi + b.hi)); }
static inline axj_iv axj_sub(axj_iv a, axj_iv b) { return axj_mk(axj_dn(a.lo - b.hi), axj_up(a.hi - b.lo)); }
static inline axj_iv axj_mul(axj_iv a, axj_iv b)
{
    double p = a.lo * b.lo, q = a.lo * b.hi, r = a.hi * b.lo, s = a.hi * b.hi;
    double l1 = p < q ? p : q, l2 = r < s ? r : s, h1 = p < q ? q : p, h2 = r < s ? s : r;
    return axj_mk(axj_dn(l1 < l2 ? l1 : l2), axj_up(h1 < h2 ? h2 : h1));
}
static inline axj_iv axj_scl(double k, axj_iv a)          /* exact scalar k */
{
    return k >= 0.0 ? axj_mk(axj_dn(k * a.lo), axj_up(k * a.hi)) : axj_mk(axj_dn(k * a.hi), axj_up(k * a.lo));
}
static inline axj_iv axj_sq(axj_iv a)
{
    double l = a.lo * a.lo, h = a.hi * a.hi, m = l < h ? h : l, n = a.lo > 0.0 ? l : a.hi < 0.0 ? h : 0.0;
    if (a.lo == 0.0 && a.hi == 0.0) return a;             /* exactly zero stays exactly zero: a / j with a tiny j would blow the padding up */
    return axj_mk(n > 0.0 ? axj_dn(n) : 0.0, axj_up(m));
}
static inline axj_iv axj_quot(double n, double d)         /* exact n / d, d != 0 */
{
    double q = n / d;
    return axj_mk(axj_dn(q), axj_up(q));
}
static inline axj_iv axj_hull(axj_iv a, axj_iv b) { return axj_mk(a.lo < b.lo ? a.lo : b.lo, a.hi > b.hi ? a.hi : b.hi); }
static inline axj_iv axj_meet(axj_iv a, axj_iv b)         /* both enclose the same set: keep the tighter ends */
{
    return axj_mk(a.lo > b.lo ? a.lo : b.lo, a.hi < b.hi ? a.hi : b.hi);
}
/* ---- exact sums (two-sum / two-product) ------------------------------------------------------------------------------ */
static inline void axj_xcompress(axj_x *e)
{
    double g[AXJ_XN], q, s, err;
    int i, b = AXJ_XN - 1, m = 0;
    if (e->n < 2) return;
    q = e->x[e->n - 1];
    for (i = e->n - 2; i >= 0; i--) {
        s = q + e->x[i];
        err = e->x[i] - (s - q);
        if (err != 0.0) { g[b--] = s; q = err; } else q = s;
    }
    g[b] = q;
    for (i = b + 1; i < AXJ_XN; i++) {
        s = g[i] + q;
        err = q - (s - g[i]);
        q = s;
        if (err != 0.0) e->x[m++] = err;
    }
    if (q != 0.0) e->x[m++] = q;
    e->n = m;
}
static inline void axj_xadd(axj_x *e, double b)
{
    double q = b, s, bb, err;
    int i, m = 0;
    if (b == 0.0) return;
    for (i = 0; i < e->n; i++) {
        s = q + e->x[i];
        bb = s - q;
        err = (q - (s - bb)) + (e->x[i] - bb);
        if (err != 0.0) e->x[m++] = err;
        q = s;
    }
    if (q != 0.0) {
        if (m < AXJ_XN) e->x[m++] = q;
        else e->bad = 1;
    }
    e->n = m;
    if (m > 8) axj_xcompress(e);
}
/* add k times the exact product of f[0..n-1], k a small integer or 0.5; n <= 4 */
static inline void axj_xaddprod(axj_x *e, double k, const double *f, int n)
{
    double t[16], p, r;
    int c = 1, i, m;
    t[0] = k;
    for (i = 0; i < n; i++) {
        if (f[i] == 0.0) return;
        for (m = c - 1; m >= 0; m--) {
            p = t[m] * f[i];
            r = fma(t[m], f[i], -p);
            if (t[m] != 0.0 && fabs(p) < 1e-270) e->bad = 1;  /* underflow: the product would not be exact */
            t[2 * m] = p;
            t[2 * m + 1] = r;
        }
        c *= 2;
    }
    for (m = c - 1; m >= 0; m--) axj_xadd(e, t[m]);
}
static inline axj_iv axj_xiv(const axj_x *e)
{
    double s = 0.0;
    int i;
    if (e->n == 0) return axj_pt(0.0);
    if (e->n == 1) return axj_pt(e->x[0]);
    for (i = 0; i < e->n; i++) s += e->x[i];
    return axj_mk(s - (fabs(s) * 0x1p-50 + 0x1p-400), s + (fabs(s) * 0x1p-50 + 0x1p-400));
}
static inline int axj_xsign(const axj_x *e) { return e->n == 0 ? 0 : e->x[e->n - 1] > 0.0 ? 1 : -1; }
static inline int axj_cmp_s(const axj_x *s6, double e)    /* the sign of s - e, exact */
{
    axj_x d = *s6;
    double f[1] = { e };
    axj_xaddprod(&d, -6.0, f, 1);
    return axj_xsign(&d);
}
static inline int axj_state_init(axj_state *st, double s, double v, double a)
{
    double f[1] = { s };
    st->s6.n = st->v.n = st->a.n = 0;
    st->s6.bad = st->v.bad = st->a.bad = 0;
    st->t = 0.0;
    if (!(fabs(s) <= 1e9) || !(fabs(v) <= 1e9) || !(fabs(a) <= 1e12)) return AXJ_BAD_INPUT;
    axj_xaddprod(&st->s6, 6.0, f, 1);
    axj_xadd(&st->v, v);
    axj_xadd(&st->a, a);
    return AXJ_OK;
}
/* the exact constant-jerk step: 6 s += 6 v h + 3 a h^2 + j h^3, v += a h + j h^2 / 2, a += j h */
static inline void axj_advance(axj_state *st, double j, double h)
{
    double f[4];
    axj_x v0 = st->v, a0 = st->a;
    int i;
    for (i = 0; i < v0.n; i++) {
        f[0] = v0.x[i]; f[1] = h;
        axj_xaddprod(&st->s6, 6.0, f, 2);
    }
    for (i = 0; i < a0.n; i++) {
        f[0] = a0.x[i]; f[1] = h; f[2] = h;
        axj_xaddprod(&st->s6, 3.0, f, 3);
        axj_xaddprod(&st->v, 1.0, f, 2);
    }
    f[0] = j; f[1] = h; f[2] = h; f[3] = h;
    axj_xaddprod(&st->s6, 1.0, f, 4);
    axj_xaddprod(&st->v, 0.5, f, 3);
    axj_xaddprod(&st->a, 1.0, f, 2);
}
/* ---- sine and cosine ------------------------------------------------------------------------------------------------- */
static inline void axj_sincos(double x, double *sn, double *cs)     /* |x| < 1e6, error <= 2^-49 */
{
    double n = floor(x * 0x1.45f306dc9c883p-1 + 0.5), r, z, s, c;
    int k = (int)(n - 4.0 * floor(n * 0.25));
    r = x - n * 0x1.921fb544p+0;                 /* exact: 33-bit part, n below 2^20 */
    r -= n * 0x1.0b4611a6p-34;
    r -= n * 0x1.3198a2ep-69;
    r -= n * 0x1.b839a252049c1p-104;
    z = r * r;
    s = r + r * z * (-1.0 / 6.0 + z * (1.0 / 120.0 + z * (-1.0 / 5040.0 + z * (1.0 / 362880.0 + z * (-1.0 / 39916800.0
        + z * (1.0 / 6227020800.0 + z * (-1.0 / 1307674368000.0 + z * (1.0 / 355687428096000.0))))))));
    c = 1.0 + z * (-0.5 + z * (1.0 / 24.0 + z * (-1.0 / 720.0 + z * (1.0 / 40320.0 + z * (-1.0 / 3628800.0
        + z * (1.0 / 479001600.0 + z * (-1.0 / 87178291200.0 + z * (1.0 / 20922789888000.0))))))));
    *sn = k == 0 ? s : k == 1 ? c : k == 2 ? -s : -c;
    *cs = k == 0 ? c : k == 1 ? -s : k == 2 ? -c : s;
}
/* signed ranges of sine and cosine over the angle interval */
static inline void axj_trig(axj_iv p, axj_iv *sn, axj_iv *cs)
{
    double s0, c0, s1, c1, m, m0, m1;
    const double e = 0x1p-49;
    axj_sincos(p.lo, &s0, &c0);
    if (p.hi > p.lo) axj_sincos(p.hi, &s1, &c1);
    else { s1 = s0; c1 = c0; }
    *sn = axj_mk((s0 < s1 ? s0 : s1) - e, (s0 > s1 ? s0 : s1) + e);
    *cs = axj_mk((c0 < c1 ? c0 : c1) - e, (c0 > c1 ? c0 : c1) + e);
    if (!(p.hi - p.lo < 6.0)) { *sn = *cs = axj_mk(-1.0, 1.0); return; }
    /* extrema at whole multiples of pi / 2; 1e-9 of a quarter turn covers the rounding of p / (pi / 2) */
    m0 = ceil(p.lo * 0x1.45f306dc9c883p-1 - 1e-9);
    m1 = floor(p.hi * 0x1.45f306dc9c883p-1 + 1e-9);
    for (m = m0; m <= m1; m += 1.0) {
        int k = (int)(m - 4.0 * floor(m * 0.25));
        if (k == 0) cs->hi = 1.0;
        else if (k == 1) sn->hi = 1.0;
        else if (k == 2) cs->lo = -1.0;
        else sn->lo = -1.0;
    }
}
/* ---- the path piece -------------------------------------------------------------------------------------------------- */
typedef struct {
    int kind, deg;
    unsigned curved, moving;        /* axis bits: bisection needed; r' not identically zero */
    double s0, s1, u0;
    axj_iv lin[AXJ_NAX];            /* r' of an axis that is linear on the piece */
    /* arc */
    axj_iv k[5], sp, T[3], P[3], hx[3];             /* k^1..k^4, spiral / angle, rTan / R, rPerp / R, rHelix / angle */
    double radius;
    /* blend */
    axj_iv iq, ih[5];                               /* 1 / H and 1 / H^d */
    double c[AXJ_NAX][8], err[AXJ_NAX][5];          /* coefficients and Taylor-shift error bound, per axis */
} axj_geo;
static inline int axj_fin(double x, double lim) { return fabs(x) <= lim; }  /* false for NaN and infinity */
static inline int axj_prep(axj_geo *g, const tp3_piece *q, double s0, double s1)
{
    int i, j, k, d;
    double len = s1 - s0;
    g->kind = q->kind;
    g->curved = g->moving = 0u;
    g->s0 = s0; g->s1 = s1; g->u0 = q->u0;
    if (!axj_fin(s0, 1e9) || !axj_fin(s1, 1e9) || !(s1 >= s0) || !axj_fin(q->u0, 1e9)) return AXJ_BAD_INPUT;
    if (q->sync != 0) return AXJ_BAD_INPUT;               /* a piece that follows the spindle is never judged here */
    for (i = 0; i < AXJ_NAX; i++) g->lin[i] = axj_pt(0.0);
    if (q->kind == TP3_PIECE_LINE) {
        for (i = 0; i < AXJ_NAX; i++) {
            if (!axj_fin(q->geom.g.v[i], 1e12)) return AXJ_BAD_INPUT;
            g->lin[i] = axj_pt(q->geom.g.v[i]);
            if (q->geom.g.v[i] != 0.0) g->moving |= 1u << i;
        }
        return AXJ_OK;
    }
    if (q->kind == TP3_PIECE_ARC) {
        const tpn_geom *a = &q->geom;
        const double rt[3] = { a->rTan.x, a->rTan.y, a->rTan.z }, rq[3] = { a->rPerp.x, a->rPerp.y, a->rPerp.z };
        const double rh[3] = { a->rHelix.x, a->rHelix.y, a->rHelix.z };
        if (!(a->radius >= 1e-9 && a->radius <= 1e9) || !(a->angle >= 1e-12 && a->angle <= 1e6) || !(a->L >= 1e-9 && a->L <= 1e12)
                || !axj_fin(a->spiral, 1e9) || !(q->u0 >= -1e-6) || !(q->u0 * (a->angle / a->L) > -9e5)
                || !((q->u0 + len) * (a->angle / a->L) < 9e5)) return AXJ_BAD_INPUT;      /* the angle stays inside axj_sincos */
        g->radius = a->radius;
        g->k[1] = axj_quot(a->angle, a->L);
        g->k[2] = axj_sq(g->k[1]);
        g->k[3] = axj_mul(g->k[2], g->k[1]);
        g->k[4] = axj_sq(g->k[2]);
        g->sp = axj_quot(a->spiral, a->angle);
        for (i = 0; i < 3; i++) {
            if (!axj_fin(rt[i], 1e9) || !axj_fin(rq[i], 1e9) || !axj_fin(rh[i], 1e9)) return AXJ_BAD_INPUT;
            g->T[i] = axj_quot(rt[i], a->radius);
            g->P[i] = axj_quot(rq[i], a->radius);
            g->hx[i] = axj_quot(rh[i], a->angle);
            if (rt[i] != 0.0 || rq[i] != 0.0) g->curved |= 1u << i;
            else g->lin[i] = axj_mul(g->k[1], g->hx[i]);
            if (rt[i] != 0.0 || rq[i] != 0.0 || rh[i] != 0.0) g->moving |= 1u << i;
        }
        for (i = 3; i < AXJ_NAX; i++) {
            if (!axj_fin(a->g.v[i], 1e12)) return AXJ_BAD_INPUT;
            g->lin[i] = axj_pt(a->g.v[i]);
            if (a->g.v[i] != 0.0) g->moving |= 1u << i;
        }
        g->moving |= g->curved;
        return AXJ_OK;
    }
    if (q->kind != TP3_PIECE_BLEND || (q->bdeg != TP3_BDEG_QUINTIC && q->bdeg != TP3_BDEG_SEPTIC)) return AXJ_BAD_INPUT;
    {
        const double H = q->blend.H;
        static const double ch[8][8] = { { 1 }, { 1, 1 }, { 1, 2, 1 }, { 1, 3, 3, 1 }, { 1, 4, 6, 4, 1 },
            { 1, 5, 10, 10, 5, 1 }, { 1, 6, 15, 20, 15, 6, 1 }, { 1, 7, 21, 35, 35, 21, 7, 1 } };
        g->deg = q->bdeg;
        if (!(H >= 1e-9 && H <= 1e9) || !(q->u0 >= -1e-6 * H) || !(q->u0 + len <= 1.000001 * H)) return AXJ_BAD_INPUT;
        g->iq = axj_quot(1.0, H);
        g->ih[1] = g->iq;
        g->ih[2] = axj_sq(g->iq);
        g->ih[3] = axj_mul(g->ih[2], g->iq);
        g->ih[4] = axj_sq(g->ih[2]);
        for (i = 0; i < AXJ_NAX; i++) {
            double T[8];
            int high = 0, any = 0;
            for (k = 0; k <= g->deg; k++) {
                if (!axj_fin(q->blend.c[k][i], 1e12)) return AXJ_BAD_INPUT;
                g->c[i][k] = q->blend.c[k][i];
                if (k >= 1 && g->c[i][k] != 0.0) any = 1;
                if (k >= 2 && g->c[i][k] != 0.0) high = 1;
            }
            if (!any) continue;
            g->moving |= 1u << i;
            if (!high) { g->lin[i] = axj_mul(axj_pt(g->c[i][1]), g->iq); continue; }
            g->curved |= 1u << i;
            for (j = 0; j <= g->deg; j++) {
                T[j] = 0.0;
                for (k = j; k <= g->deg; k++) T[j] += ch[k][j] * fabs(g->c[i][k]);
            }
            for (d = 1; d <= 4; d++) {
                double sum = 0.0, f;
                for (k = 0; d + k <= g->deg; k++) {
                    for (f = 1.0, j = k + 1; j <= k + d; j++) f *= j;          /* (d + k)! / k! */
                    sum += f * T[d + k];
                }
                g->err[i][d] = 32.0 * 0x1p-53 * sum * (1.0 + 0x1p-40);
            }
        }
    }
    return AXJ_OK;
}
/* signed ranges of r', r'', r''', r'''' of the curved axes for u in the interval */
static inline void axj_range(const axj_geo *g, axj_iv u, unsigned axes, axj_iv r[4][AXJ_NAX])
{
    int i, k, m, d;
    if (g->kind == TP3_PIECE_ARC) {
        axj_iv phi = axj_mul(g->k[1], u), C, S, rho = axj_add(axj_pt(g->radius), axj_mul(g->sp, phi));
        axj_trig(phi, &S, &C);
        for (i = 0; i < 3; i++) {
            axj_iv D, E, bD, bE, rD, rE;
            if (!(axes >> i & 1u)) continue;
            D = axj_add(axj_mul(g->T[i], C), axj_mul(g->P[i], S));
            E = axj_sub(axj_mul(g->P[i], C), axj_mul(g->T[i], S));
            bD = axj_mul(g->sp, D); bE = axj_mul(g->sp, E);
            rD = axj_mul(rho, D); rE = axj_mul(rho, E);
            r[0][i] = axj_mul(g->k[1], axj_add(axj_add(bD, rE), g->hx[i]));
            r[1][i] = axj_mul(g->k[2], axj_sub(axj_scl(2.0, bE), rD));
            r[2][i] = axj_mul(g->k[3], axj_sub(axj_scl(-3.0, bD), rE));
            r[3][i] = axj_mul(g->k[4], axj_sub(rD, axj_scl(4.0, bE)));
        }
        return;
    }
    {
        static const double fac[5] = { 1.0, 1.0, 2.0, 6.0, 24.0 };
        static const double mult[5][8] = { { 0 }, { 0, 2, 3, 4, 5, 6, 7 }, { 0, 6, 12, 20, 30, 42 },      /* (d + k)! / k! */
            { 0, 24, 60, 120, 210 }, { 0, 120, 360, 840 } };
        axj_iv q = axj_mul(u, g->iq);
        const double mid = 0.5 * (q.lo + q.hi);
        const double rad = axj_up(q.hi - mid > mid - q.lo ? q.hi - mid : mid - q.lo);
        const int n = g->deg;
        const int out = !(q.lo >= -0.01 && q.hi <= 1.01);    /* outside the error bound: decide nothing */
        for (i = 0; i < AXJ_NAX; i++) {
            double b[8];
            if (!(axes >> i & 1u)) continue;
            for (k = 0; k <= n; k++) b[k] = g->c[i][k];
            for (m = 0; m < n; m++) for (k = n - 1; k >= m; k--) b[k] += mid * b[k + 1];   /* b[k] = P^(k)(mid) / k! */
            for (d = 1; d <= 4; d++) {
                double c = fac[d] * b[d], sp = 0.0, up = 0.0, dn = 0.0, p = rad;
                /* offsets e in [-rad, rad]: an odd power takes both signs, an even power only one */
                for (k = 1; d + k <= n; k++) {
                    double t = mult[d][k] * b[d + k] * p;
                    if (k & 1) sp += fabs(t);
                    else if (t > 0.0) up += t;
                    else dn -= t;
                    p *= rad;
                }
                up = (sp + up) * (1.0 + 0x1p-40) + g->err[i][d];
                dn = (sp + dn) * (1.0 + 0x1p-40) + g->err[i][d];
                r[d - 1][i] = out ? axj_mk(-1e100, 1e100) : axj_mul(axj_mk(axj_dn(c - dn), axj_up(c + up)), g->ih[d]);
            }
        }
    }
}
/* ---- time ------------------------------------------------------------------------------------------------------------ */
typedef struct { axj_iv d0, v0, a0, j6; double j, t0; } axj_mot;    /* d0: s - s0 of the path piece at t = 0 */
typedef struct { axj_iv v, a, d; } axj_tr;
static inline axj_iv axj_vat(const axj_mot *m, double t)
{
    axj_iv T = axj_pt(t);
    return axj_add(m->v0, axj_mul(T, axj_add(m->a0, axj_scl(0.5 * m->j, T))));
}
static inline axj_iv axj_aat(const axj_mot *m, double t) { return axj_add(m->a0, axj_scl(t, axj_pt(m->j))); }
static inline axj_iv axj_dat(const axj_mot *m, double t)
{
    axj_iv T = axj_pt(t);
    return axj_add(m->d0, axj_mul(T, axj_add(m->v0, axj_mul(T, axj_add(axj_scl(0.5, m->a0), axj_mul(T, m->j6))))));
}
/* the signed range of the speed over [tl, tr], with the vertex */
static inline axj_iv axj_vrange(const axj_mot *m, double tl, double tr)
{
    axj_iv al = axj_aat(m, tl), ar = axj_aat(m, tr), v = axj_hull(axj_vat(m, tl), axj_vat(m, tr));
    if (m->j != 0.0 && !(al.lo > 0.0 && ar.lo > 0.0) && !(al.hi < 0.0 && ar.hi < 0.0))
        v = axj_hull(v, axj_sub(m->v0, axj_mul(axj_sq(m->a0), axj_quot(0.5, m->j))));
    return v;
}
/* signed ranges of speed, acceleration and position over [tl, tr]; tl == tr is a point */
static inline void axj_time(const axj_mot *m, double tl, double tr, axj_tr *o)
{
    o->v = axj_vat(m, tl);
    o->a = axj_aat(m, tl);
    o->d = axj_dat(m, tl);
    if (tr > tl) {
        o->v = axj_vrange(m, tl, tr);
        o->a = axj_hull(o->a, axj_aat(m, tr));
        if (o->v.lo >= 0.0) o->d = axj_hull(o->d, axj_dat(m, tr));
        else {
            double w = axj_up(tr - tl);
            o->d = axj_add(o->d, axj_mk(axj_dn(o->v.lo * w), o->v.hi > 0.0 ? axj_up(o->v.hi * w) : 0.0));
        }
    }
}
/* ---- one time span on one path piece --------------------------------------------------------------------------------- */
typedef struct {
    axj_tr st;
    axj_iv r[4][AXJ_NAX], F[3][AXJ_NAX];
} axj_node;
static inline void axj_quant(axj_node *n, double j, int i)     /* U, B, Q of axis i */
{
    axj_iv v = n->st.v, a = n->st.a, v2 = axj_sq(v), t1, t2;
    n->F[0][i] = axj_mul(v, n->r[0][i]);
    t1 = axj_mul(a, n->r[0][i]);
    t2 = axj_mul(v2, n->r[1][i]);
    n->F[1][i] = axj_add(t1, t2);
    t1 = axj_add(axj_scl(j, n->r[0][i]), axj_mul(axj_mul(v2, v), n->r[2][i]));
    t1 = axj_add(t1, axj_scl(3.0, axj_mul(axj_mul(v, a), n->r[1][i])));
    n->F[2][i] = t1;
}
static inline void axj_values(const axj_geo *g, const axj_mot *m, double tl, double tr, unsigned axes, axj_node *n)
{
    int i;
    axj_time(m, tl, tr, &n->st);
    axj_range(g, axj_add(n->st.d, axj_pt(g->u0)), axes, n->r);
    for (i = 0; i < AXJ_NAX; i++) if (axes >> i & 1u) axj_quant(n, m->j, i);
}
/* point values, kept: a node's ends are its parent's middle or ends. An entry used by the current node is not replaced */
typedef struct { double t; unsigned axes; int stamp; axj_node n; } axj_pnt;
static inline const axj_node *axj_point(const axj_geo *g, const axj_mot *m, double t, unsigned axes, axj_pnt *c, int stamp)
{
    int k, f = 0;
    for (k = 0; k < 4; k++)
        if (c[k].stamp >= 0 && c[k].t == t && !(axes & ~c[k].axes)) { c[k].stamp = stamp; return &c[k].n; }
    for (k = 3; k >= 0; k--) if (c[k].stamp != stamp) f = k;
    c[f].t = t; c[f].axes = axes; c[f].stamp = stamp;
    axj_values(g, m, t, t, axes, &c[f].n);
    return &c[f].n;
}
static inline double axj_lim(const tpn_axlim *l, int q, int i) { return q == 0 ? l->vel[i] : q == 1 ? l->acc[i] : l->jerk[i]; }
static inline double axj_cap(double L) { return axj_dn(L + L * 1e-7); }     /* a value exactly on L (1 + 1e-7) may be refused: 1e-7 is the allowance for rounding, nobody plans up to it */
static inline int axj_inside(axj_iv F, double C) { return F.lo >= -C && F.hi <= C; }
static inline int axj_refuse(axj_why *w, int code, int axis, int q, double t, double value, double limit)
{
    w->code = code; w->axis = axis; w->quantity = q; w->t = t; w->value = value; w->limit = limit;
    return code;
}
/* the axes with constant r': the extrema of v and a are exact, no bisection */
static inline int axj_linear(const tpn_axlim *lim, const axj_geo *g, const axj_mot *m, double tl, double tr, axj_why *w)
{
    axj_tr st;
    int i, q, k;
    unsigned set = g->moving & ~g->curved;
    if (!set) return AXJ_OK;
    st.v = axj_vrange(m, tl, tr);
    st.a = axj_hull(axj_aat(m, tl), axj_aat(m, tr));
    for (i = 0; i < AXJ_NAX; i++) {
        if (!(set >> i & 1u)) continue;
        for (q = 0; q < 3; q++) {
            axj_iv F = axj_mul(q == 0 ? st.v : q == 1 ? st.a : axj_pt(m->j), g->lin[i]);
            double L = axj_lim(lim, q, i), C = axj_cap(L), cand[3];
            if (axj_inside(F, C)) continue;
            cand[0] = tl; cand[1] = tr; cand[2] = m->j != 0.0 ? -m->a0.lo / m->j : tl;
            for (k = 0; k < 3; k++) {
                double t = cand[k] >= tl && cand[k] <= tr ? cand[k] : tl;
                axj_iv P = axj_mul(q == 0 ? axj_vat(m, t) : q == 1 ? axj_aat(m, t) : axj_pt(m->j), g->lin[i]);
                if (P.lo > C || P.hi < -C)
                    return axj_refuse(w, AXJ_LIMIT, i, q, m->t0 + t, P.lo > C ? P.lo : P.hi, L);
            }
            return axj_refuse(w, AXJ_UNDECIDED, i, q, m->t0 + tl, F.hi > -F.lo ? F.hi : F.lo, L);
        }
    }
    return AXJ_OK;
}
/* bisection in time, depth first, left before right. A quantity proved on a node is not looked at again below it */
static inline int axj_judge(const tpn_axlim *lim, const axj_geo *g, const axj_mot *m, double t0, double t1, axj_why *w)
{
    struct { double tl, tr; unsigned open; int depth; } stk[AXJ_DEPTH + 2];
    axj_node n;
    axj_pnt c[4];
    unsigned open = 0u;
    int sp = 0, i, q, nodes = 0, rc;
    rc = axj_linear(lim, g, m, t0, t1, w);
    if (rc) return rc;
    if (!g->curved) return AXJ_OK;
    for (i = 0; i < AXJ_NAX; i++) if (g->curved >> i & 1u) open |= 7u << (3 * i);
    for (i = 0; i < 4; i++) { c[i].stamp = -1; c[i].t = 0.0; c[i].axes = 0u; }
    stk[0].tl = t0; stk[0].tr = t1; stk[0].open = open; stk[0].depth = 0;
    sp = 1;
    while (sp > 0) {
        double tl, tr, mid;
        unsigned left, axes = 0u;
        int depth, far_i = -1, far_q = -1;
        double far_v = 0.0;
        sp--;
        tl = stk[sp].tl; tr = stk[sp].tr; open = stk[sp].open; depth = stk[sp].depth;
        mid = 0.5 * (tl + tr);
        nodes++;
        w->nodes++;
        if (depth > w->depth) w->depth = depth;
        for (i = 0; i < AXJ_NAX; i++) if (open >> (3 * i) & 7u) axes |= 1u << i;
        left = 0u;
        axj_values(g, m, tl, tr, axes, &n);
        for (i = 0; i < AXJ_NAX; i++) for (q = 0; q < 3; q++)
            if ((open >> (3 * i + q) & 1u) && !axj_inside(n.F[q][i], axj_cap(axj_lim(lim, q, i)))) left |= 1u << (3 * i + q);
        for (i = 0; i < AXJ_NAX; i++) {
            if (!(left >> (3 * i) & 7u)) continue;
            for (q = 0; q < 3; q++) {
                const axj_node *pa, *pb;
                double L = axj_lim(lim, q, i), C = axj_cap(L), ta = tl, tb = tr;
                axj_iv D, F, G;
                int k, mono;
                if (!(left >> (3 * i + q) & 1u)) continue;
                /* the time derivative of the quantity over the node: dU = B, dB = Q, dQ as below */
                if (q < 2) D = n.F[q + 1][i];
                else {
                    axj_iv v2 = axj_sq(n.st.v);
                    D = axj_mul(axj_add(axj_scl(4.0 * m->j, n.st.v), axj_scl(3.0, axj_sq(n.st.a))), n.r[1][i]);
                    D = axj_add(D, axj_scl(6.0, axj_mul(axj_mul(v2, n.st.a), n.r[2][i])));
                    D = axj_add(D, axj_mul(axj_sq(v2), n.r[3][i]));
                }
                mono = D.lo >= 0.0 || D.hi <= 0.0;
                if (!mono) ta = tb = mid;
                pa = axj_point(g, m, ta, axes, c, nodes);          /* point values: witnesses, ends of monotone parts */
                pb = axj_point(g, m, tb, axes, c, nodes);
                for (k = 0; k < 2; k++) {
                    G = (k ? pb : pa)->F[q][i];
                    if (G.lo > C || G.hi < -C)
                        return axj_refuse(w, AXJ_LIMIT, i, q, m->t0 + (k ? tb : ta), G.lo > C ? G.lo : G.hi, L);
                }
                if (mono) F = axj_hull(pa->F[q][i], pb->F[q][i]);
                else F = axj_add(pa->F[q][i], axj_mul(D, axj_mk(axj_dn(tl - mid), axj_up(tr - mid))));
                F = axj_meet(F, n.F[q][i]);
                if (axj_inside(F, C)) left &= ~(1u << (3 * i + q));
                else if (far_i < 0) { far_i = i; far_q = q; far_v = F.hi > -F.lo ? F.hi : F.lo; }
            }
        }
        if (!left) continue;
        if (depth >= AXJ_DEPTH || nodes + sp + 2 > AXJ_MAXNODE || !(mid > tl && mid < tr))
            return axj_refuse(w, AXJ_UNDECIDED, far_i, far_q, m->t0 + tl, far_v, far_i < 0 ? 0.0 : axj_lim(lim, far_q, far_i));
        stk[sp].tl = mid; stk[sp].tr = tr; stk[sp].open = left; stk[sp].depth = depth + 1;
        sp++;
        stk[sp].tl = tl; stk[sp].tr = mid; stk[sp].open = left; stk[sp].depth = depth + 1;
        sp++;
    }
    return AXJ_OK;
}
/* ---- the walk -------------------------------------------------------------------------------------------------------- */
static inline void axj_why_clear(axj_why *w)
{
    w->code = AXJ_OK; w->axis = w->quantity = -1; w->mpiece = w->ppiece = 0;
    w->t = w->value = w->limit = 0.0; w->depth = w->nodes = 0;
}
static inline int axj_limits_ok(const tpn_axlim *l)
{
    int i;
    for (i = 0; i < AXJ_NAX; i++)
        if (!(l->vel[i] > 0.0 && l->vel[i] <= 1e31 && l->acc[i] > 0.0 && l->acc[i] <= 1e31 && l->jerk[i] > 0.0
                && l->jerk[i] <= 1e31)) return 0;
    return 1;
}
/* the start of a motion piece on a path piece: s - s0 from the exact sum, v and a enclosed */
static inline void axj_mot_set(axj_mot *m, const axj_state *st, double s0, double j)
{
    axj_x d = st->s6;
    double f[1] = { s0 };
    axj_xaddprod(&d, -6.0, f, 1);
    m->d0 = axj_mul(axj_xiv(&d), axj_quot(1.0, 6.0));
    m->v0 = axj_xiv(&st->v);
    m->a0 = axj_xiv(&st->a);
    m->j = j;
    m->j6 = axj_quot(j, 6.0);
    m->t0 = st->t;
}
/* the time bracket [*lo, *hi] around the crossing of d(t) = len on [tc, h]: up to *lo the position is certainly below len,
 * from *hi certainly above (forward travel). A plain bisection guesses the place, intervals prove both ends */
static inline void axj_bracket(const axj_mot *m, axj_iv len, double tc, double h, double *lo, double *hi)
{
    const double d0 = m->d0.lo, v0 = m->v0.lo, a0 = m->a0.lo, j6 = m->j / 6.0;
    double a = tc, b = h, t, w, c;
    int k;
    for (k = 0; k < AXJ_BRK; k++) {
        t = 0.5 * (a + b);
        if (!(t > a && t < b)) break;
        if (d0 + t * (v0 + t * (0.5 * a0 + t * j6)) < len.lo) a = t; else b = t;
    }
    *lo = tc; *hi = h;
    for (k = 0, w = (h - tc) * 0x1p-50; k < 16; k++, w *= 16.0) {
        c = a - w;
        if (!(c > tc)) break;
        if (axj_dat(m, c).hi < len.lo) { *lo = c; break; }
    }
    for (k = 0, w = (h - tc) * 0x1p-50; k < 16; k++, w *= 16.0) {
        c = a + w;
        if (!(c < h)) break;
        if (axj_dat(m, c).lo > len.hi) { *hi = c; break; }
    }
}
/* judge the motion pieces mo[0..nm-1] from *st over the path pieces path[0..np-1] (one frame of s, each starting where the one
 * before ends). rest_at_end: a stop, |v| <= AXJ_REST_V and |a| <= AXJ_REST_A after the last piece. On AXJ_OK *st is the exact end state, so a
 * step and its stored stop are judged as: walk(step), copy the state, walk(stop, rest_at_end = 1). */
static inline int axj_walk(const tpn_axlim *lim, const axj_span *path, int np, axj_state *st, const axj_mp *mo, int nm,
        int rest_at_end, axj_why *w)
{
    axj_geo g;
    int i, k = 0, have = -1, rc;
    axj_why_clear(w);
    if (np < 1 || nm < 0 || !axj_limits_ok(lim)) return axj_refuse(w, AXJ_BAD_INPUT, -1, -1, 0.0, 0.0, 0.0);
    for (i = 1; i < np; i++)
        if (path[i].s0 != path[i - 1].s1) return axj_refuse(w, AXJ_BAD_INPUT, -1, -1, 0.0, path[i].s0, path[i - 1].s1);
    for (i = 0; i < nm; i++) {
        const double j = mo[i].j, h = mo[i].h;
        axj_state end;
        axj_mot m;
        axj_iv vr;
        double tc = 0.0;
        w->mpiece = i;
        w->ppiece = k;
        if (!(h >= 0.0 && h <= 1e3) || !(fabs(j) <= 1e12)) return axj_refuse(w, AXJ_BAD_INPUT, -1, -1, st->t, h, j);
        if (h == 0.0) continue;
        /* a border reached exactly: the piece behind it is not occupied by this motion piece */
        while (k + 1 < np && axj_cmp_s(&st->s6, path[k].s1) >= 0) k++;
        w->ppiece = k;
        if (axj_cmp_s(&st->s6, path[k].s0) < 0 || axj_cmp_s(&st->s6, path[k].s1) > 0)
            return axj_refuse(w, AXJ_COVERAGE, -1, -1, st->t, 0.0, path[k].s1);
        end = *st;
        axj_advance(&end, j, h);
        end.t = st->t + h;
        if (end.s6.bad || end.v.bad || end.a.bad) return axj_refuse(w, AXJ_BAD_INPUT, -1, -1, st->t, h, j);
        axj_mot_set(&m, st, path[k].s0, j);
        vr = axj_vrange(&m, 0.0, h);
        if (!(vr.lo >= -AXJ_REV * (1.0 + fabs(m.v0.lo)))) return axj_refuse(w, AXJ_REVERSE, -1, -1, st->t, vr.lo, 0.0);
        for (;;) {
            while (k + 1 < np && path[k].s1 == path[k].s0) {  /* a path piece without length is never occupied */
                k++;
                axj_mot_set(&m, st, path[k].s0, j);
            }
            const int beyond = axj_cmp_s(&end.s6, path[k].s1) > 0;
            double th = h, tlo = 0.0;
            w->ppiece = k;
            if (have != k) {
                if (axj_prep(&g, path[k].q, path[k].s0, path[k].s1))
                    return axj_refuse(w, AXJ_BAD_INPUT, -1, -1, st->t, path[k].s0, path[k].s1);
                have = k;
            }
            if (beyond) {
                if (k + 1 >= np) return axj_refuse(w, AXJ_COVERAGE, -1, -1, end.t, axj_xiv(&end.s6).lo / 6.0, path[k].s1);
                axj_bracket(&m, axj_sub(axj_pt(path[k].s1), axj_pt(path[k].s0)), tc, h, &tlo, &th);
            }
            if (th >= tc) {
                rc = axj_judge(lim, &g, &m, tc, th, w);
                if (rc) return rc;
            }
            if (!beyond) break;
            k++;
            tc = tlo > 0.0 ? tlo : 0.0;
            axj_mot_set(&m, st, path[k].s0, j);
        }
        *st = end;
    }
    if (rest_at_end) {
        const axj_iv v = axj_xiv(&st->v), a = axj_xiv(&st->a);
        const int slow = v.lo >= -AXJ_REST_V && v.hi <= AXJ_REST_V;
        if (!slow || !(a.lo >= -AXJ_REST_A && a.hi <= AXJ_REST_A))
            return axj_refuse(w, AXJ_REST, -1, slow ? AXJ_ACC : AXJ_SPEED, st->t, slow ? a.lo : v.lo, slow ? AXJ_REST_A : AXJ_REST_V);
    }
    return AXJ_OK;
}
/* one piece of constant jerk j and duration h from the state (s, v, a) on the path piece q over [s0, s1] */
static inline int axj_piece(const tpn_axlim *lim, const tp3_piece *q, double s0, double s1, double s, double v, double a,
        double j, double h, axj_why *w)
{
    const axj_span p = { q, s0, s1 };
    const axj_mp mo = { j, h };
    axj_state st;
    axj_why_clear(w);
    if (axj_state_init(&st, s, v, a)) return axj_refuse(w, AXJ_BAD_INPUT, -1, -1, 0.0, s, v);
    return axj_walk(lim, &p, 1, &st, &mo, 1, 0, w);
}
#endif
