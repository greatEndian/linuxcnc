/* tp3chk_eval.h: the CHECKER's own arithmetic (S0, SPLIT-DESIGN part 2a fix 3 (b), part 2b B8 / s.2, part2-errata s.6): the constant-jerk piece
 * evaluator, the peak speed of the GP gate, the word and byte hashes and the axis-limit rule. It is a SEPARATE copy, never tp3_piece.h. r4:
 * the association is the contract's (X0-SPEC r2 s.5,  A-1: left to right, as tp3_piece.h), so the checker judges exactly the
 * trajectory RT plays; the independence is the separate code, the cell derivation, the certification and the seals. The test build's pin
 * (tp3chk_pin.c) holds the two copies bit-equal. User space only (tp3chk); build with -ffp-contract=off (Submakefile). Header only, static inline, no state. */
#ifndef TP3CHK_EVAL_H
#define TP3CHK_EVAL_H
#include <stdint.h>
#include <string.h>

/* x2 = x + (v h + a h h / 2 + j h h h / 6), v2 = v + a h + j h h / 2, a2 = a + j h, left to right */
static inline void chk_eval(double x, double v, double a, double j, double h, double *x2, double *v2, double *a2)
{
    *x2 = x + (v * h + a * h * h / 2.0 + j * h * h * h / 6.0);
    *v2 = v + a * h + j * h * h / 2.0;
    *a2 = a + j * h;
}

/* the speed at the time ts where the acceleration of the piece is zero (j != 0, ts = -a / j as X1) */
static inline double chk_vpeak(double v, double a, double j, double ts)
{
    return v + a * ts + j * ts * ts / 2.0;
}

/* the 64-bit word hash of the packets, cells, limit block, intake records and the stamp: (h ^ w) * P, the checker's own copy (errata E8) */
#define CHK_FNV0 0xcbf29ce484222325ull
#define CHK_FNVP 0x100000001b3ull
static inline uint64_t chk_hw(uint64_t h, uint64_t w)
{
    return (h ^ w) * CHK_FNVP;
}

static inline uint64_t chk_dbits(double d)
{
    uint64_t u;
    memcpy(&u, &d, sizeof u);
    return u;
}

static inline double chk_bitsd(uint64_t u)
{
    double d;
    memcpy(&d, &u, sizeof d);
    return d;
}

/* the 32-bit byte FNV of the chunk checksum, the checker's own copy (errata E8) */
static inline uint32_t chk_fnv32(uint32_t h, const void *p, unsigned n)
{
    const unsigned char *b = (const unsigned char *)p;
    unsigned i;
    for (i = 0; i < n; i++) {
        h ^= b[i];
        h *= 16777619u;
    }
    return h;
}

/* the per-axis limit rule of a move (as tp3_axis_limits, the checker's own copy): a limit <= 0 is none (big); the jerk is the axis jerk under
 * planner_type 1 where 0 < jerk < acc / (2 T), else acc / (2 T). : the cells use planner_type 1 (never looser than either type). */
#define CHK_BIG 1e30
static inline void chk_axis(double vel, double acc, double jerk, int planner_type, double T, double *v, double *a, double *j)
{
    double jt;
    if (!(T > 0.0)) T = 0.001;
    *v = vel > 0.0 ? vel : CHK_BIG;
    *a = acc > 0.0 ? acc : CHK_BIG;
    jt = *a / (2.0 * T);
    *j = planner_type == 1 && jerk > 0.0 && jerk < jt ? jerk : jt;
}

/* ---------------------------------------------------------------------------------------------------------------------------------------------
 *  ( cost 2;  + r2a): the BLEND certificate's own evaluator. A blend chunk's path is P(sigma) = sum_k c_k tau^k, tau = sigma / H,
 * sigma = u0 + s - s0 (u0 = 0, whole chunks only), per axis. The checker never calls tpnBlend* / tp3_blend: this is its own copy of the FORM (the planner's
 * data, the chunk's c[6][9] and H, are the only shared things). Names: Gp, Gpp, Gppp = per-axis bounds of |P'|, |P''|, |P'''| in sigma (1/H, 1/H^2, 1/H^3 scaling
 * stated: the tau derivatives are divided by H, H^2, H^3). Every bound is a Bernstein enclosure over a sub-interval of sigma, never lower than the exact maximum
 * (a rounding margin of 64 eps x the sum of the coefficient magnitudes is added); the sub-intervals are at most H / 48 long (8 per part of the planner's 6 parts),
 * so the enclosure is never above the planner's own per-part hull bound. Header only, static inline, no state. */
#include <math.h>
#include <float.h>
#define CHK_BAX 9
#ifndef CHK_BSUB_LEN
#define CHK_BSUB_LEN 48.0                /* sub-interval length H / 48 (the test build overrides it: mutant "NSUB 5" = 5.0) */
#endif
#define CHK_BSUB_MAX 512                 /* a cap on the sub-intervals of one enclosure */
#ifndef TP3_BDEG_SEPTIC
#define TP3_BDEG_SEPTIC 7
#endif
typedef struct { double c[8][CHK_BAX]; double H; int deg; } chk_poly;    /* eight rows (rows 6, 7 = the degree-7 widening); deg = the published bdeg (5 production; 7 only with -DTP3_TEST_ADMIT_DEG7) */
/* a maximum is raised by "not (v <= m)", so a NaN raises it (the bound becomes NaN: refused by every comparison and by the isfinite test); the r1 `v > m` dropped a NaN (bound 0).
 * Hook 93 restores the r1 comparison; hook 88 drops the last sub-interval (the "off by one" of this design: the bound falls below the exact maximum where it sits at the end). */
#define CHK_RAISE(v, m) ((m) == (m) && !((v) <= (m)))      /* a NaN v raises m to NaN; once m is NaN it stays NaN */
#define CHK_NSKIP 0

/* max |q| over tau in [ta, tb] for q = sum_{k=0..n} a[k] tau^k (n <= 4): Bernstein coefficients of the shifted, scaled polynomial; the largest magnitude plus the margin */
static inline double chk_bern_max(const double *a, int n, double ta, double tb)
{
    static const double bin[7][7] = { {1, 0, 0, 0, 0, 0, 0}, {1, 1, 0, 0, 0, 0, 0}, {1, 2, 1, 0, 0, 0, 0}, {1, 3, 3, 1, 0, 0, 0}, {1, 4, 6, 4, 1, 0, 0}, {1, 5, 10, 10, 5, 1, 0}, {1, 6, 15, 20, 15, 6, 1} };
    double d = tb - ta, cp[7], dk = 1.0, mx = 0.0, sum = 0.0;
    int k, m, j;
    for (k = 0; k <= n; k++) {                                  /* q(ta + d u) = sum_k cp[k] u^k */
        double s = 0.0, tp = 1.0;
        for (m = k; m <= n; m++) {
            s += bin[m][k] * a[m] * tp;
            tp *= ta;
        }
        cp[k] = s * dk;
        dk *= d;
    }
    for (j = 0; j <= n; j++) {                                  /* Bernstein coefficients b_j = sum_{k <= j} C(j,k) / C(n,k) cp[k] */
        double s = 0.0;
        for (k = 0; k <= j; k++) s += bin[j][k] / bin[n][k] * cp[k];
        if (CHK_RAISE(fabs(s), mx)) mx = fabs(s);                  /* fail-closed, a NaN raises the maximum */
        sum += fabs(s);
    }
    return mx + 64.0 * DBL_EPSILON * sum;
}

/* the checker's OWN degree-7 enclosure (scratch / test builds only): P' is degree 6, P'' degree 5, P''' degree 4, each by Bernstein coefficients per sub-interval of sigma as the quintic form. */
static inline int chk_blend_bounds7(const chk_poly *p, int ax, double sa, double sb, double *g1, double *g2, double *g3)
{
    double H = p->H, c1 = p->c[1][ax], c2 = p->c[2][ax], c3 = p->c[3][ax], c4 = p->c[4][ax], c5 = p->c[5][ax], c6 = p->c[6][ax], c7 = p->c[7][ax];
    double a1[7] = { c1, 2.0 * c2, 3.0 * c3, 4.0 * c4, 5.0 * c5, 6.0 * c6, 7.0 * c7 };          /* P'(tau) / (1/H): degree 6 */
    double a2[6] = { 2.0 * c2, 6.0 * c3, 12.0 * c4, 20.0 * c5, 30.0 * c6, 42.0 * c7 };          /* P'' : degree 5 */
    double a3[5] = { 6.0 * c3, 24.0 * c4, 60.0 * c5, 120.0 * c6, 210.0 * c7 };                  /* P''' : degree 4 */
    double ta, tb, w, m1 = 0.0, m2 = 0.0, m3 = 0.0;
    int i, ns;
    if (!(H > 0.0) || !isfinite(H) || !isfinite(sa) || !isfinite(sb)) return 0;
    if (sa < 0.0) sa = 0.0;
    if (sb > H) sb = H;
    if (!(sb >= sa)) sb = sa;
    ta = sa / H; tb = sb / H;
    ns = (int)ceil((tb - ta) * CHK_BSUB_LEN);
    if (ns < 1) ns = 1;
    if (ns > CHK_BSUB_MAX) ns = CHK_BSUB_MAX;
    w = (tb - ta) / (double)ns;
    for (i = 0; i < ns - CHK_NSKIP; i++) {
        double lo = ta + w * (double)i, hi = i + 1 == ns ? tb : ta + w * (double)(i + 1), v;
        v = chk_bern_max(a1, 6, lo, hi); if (CHK_RAISE(v, m1)) m1 = v;
        v = chk_bern_max(a2, 5, lo, hi); if (CHK_RAISE(v, m2)) m2 = v;
        v = chk_bern_max(a3, 4, lo, hi); if (CHK_RAISE(v, m3)) m3 = v;
    }
    *g1 = m1 / H; *g2 = m2 / (H * H); *g3 = m3 / (H * H * H);
    return isfinite(*g1) && isfinite(*g2) && isfinite(*g3);
}

/* the three bounds of one axis over sigma in [sa, sb] (clamped to [0, H]): returns 0 if H is not usable. *g1 = max |P'|, *g2 = max |P''|, *g3 = max |P'''| */
static inline int chk_blend_bounds(const chk_poly *p, int ax, double sa, double sb, double *g1, double *g2, double *g3)
{
    double H = p->H, c1 = p->c[1][ax], c2 = p->c[2][ax], c3 = p->c[3][ax], c4 = p->c[4][ax], c5 = p->c[5][ax];
    double a1[5] = { c1, 2.0 * c2, 3.0 * c3, 4.0 * c4, 5.0 * c5 };          /* P'(tau) / (1/H): degree 4 */
    double a2[4] = { 2.0 * c2, 6.0 * c3, 12.0 * c4, 20.0 * c5 };            /* P'' : degree 3 */
    double a3[3] = { 6.0 * c3, 24.0 * c4, 60.0 * c5 };                      /* P''' : degree 2 */
    double ta, tb, w, m1 = 0.0, m2 = 0.0, m3 = 0.0;
    int i, ns;
    if (p->deg == TP3_BDEG_SEPTIC) return chk_blend_bounds7(p, ax, sa, sb, g1, g2, g3);
    if (!(H > 0.0) || !isfinite(H) || !isfinite(sa) || !isfinite(sb)) return 0;
    if (sa < 0.0) sa = 0.0;
    if (sb > H) sb = H;
    if (!(sb >= sa)) sb = sa;
    ta = sa / H; tb = sb / H;
    ns = (int)ceil((tb - ta) * CHK_BSUB_LEN);
    if (ns < 1) ns = 1;
    if (ns > CHK_BSUB_MAX) ns = CHK_BSUB_MAX;
    w = (tb - ta) / (double)ns;
    for (i = 0; i < ns - CHK_NSKIP; i++) {
        double lo = ta + w * (double)i, hi = i + 1 == ns ? tb : ta + w * (double)(i + 1), v;
        v = chk_bern_max(a1, 4, lo, hi); if (CHK_RAISE(v, m1)) m1 = v;
        v = chk_bern_max(a2, 3, lo, hi); if (CHK_RAISE(v, m2)) m2 = v;
        v = chk_bern_max(a3, 2, lo, hi); if (CHK_RAISE(v, m3)) m3 = v;
    }
    *g1 = m1 / H; *g2 = m2 / (H * H); *g3 = m3 / (H * H * H);
    return isfinite(*g1) && isfinite(*g2) && isfinite(*g3);
}

/* the three demands of ONE axis over sigma in [sa, sb] (the caller widens by chk_sigma_slack): V Gp <= vlim; A Gp + V^2 Gpp <= alim; J Gp + 3 V A Gpp + V^3 Gppp <= jlim, each at (1 + tol) (E6: tol = 1e-12);
 * a NaN anywhere refuses (the comparisons are written so). Returns 1 if all three hold. The test build's rows call this very function (chk_enclosure_test.c). */
static inline int chk_blend_axis_ok(const chk_poly *p, int ax, double sa, double sb, double V, double A, double J, double vlim, double alim, double jlim, double tol)
{
    double g1, g2, g3;
    if (!chk_blend_bounds(p, ax, sa, sb, &g1, &g2, &g3)) return 0;
    if (!(V * g1 <= vlim * (1.0 + tol))) return 0;
    if (!(A * g1 + V * V * g2 <= alim * (1.0 + tol))) return 0;
    if (!(J * g1 + 3.0 * V * A * g2 + V * V * V * g3 <= jlim * (1.0 + tol))) return 0;
    return 1;
}

/* the pose, the tangent P' (per sigma) and the curvature P'' (per sigma^2) of the blend at sigma, Horner in tau, the checker's own form (the pin of the form row: within 1e-12 relative of the product's tpnBlendEval) */
static inline void chk_blend_eval7(const chk_poly *p, double sigma, double *pos, double *d1, double *d2)   /* the degree-7 form, Horner in tau (scratch only) */
{
    double H = p->H, t = sigma / H;
    int i;
    for (i = 0; i < CHK_BAX; i++) {
        const double c0 = p->c[0][i], c1 = p->c[1][i], c2 = p->c[2][i], c3 = p->c[3][i], c4 = p->c[4][i], c5 = p->c[5][i], c6 = p->c[6][i], c7 = p->c[7][i];
        pos[i] = c0 + t * (c1 + t * (c2 + t * (c3 + t * (c4 + t * (c5 + t * (c6 + t * c7))))));
        d1[i] = (c1 + t * (2.0 * c2 + t * (3.0 * c3 + t * (4.0 * c4 + t * (5.0 * c5 + t * (6.0 * c6 + t * 7.0 * c7)))))) / H;
        d2[i] = (2.0 * c2 + t * (6.0 * c3 + t * (12.0 * c4 + t * (20.0 * c5 + t * (30.0 * c6 + t * 42.0 * c7))))) / (H * H);
    }
}
static inline void chk_blend_eval(const chk_poly *p, double sigma, double *pos, double *d1, double *d2)
{
    double H = p->H, t = sigma / H;
    int i;
    if (p->deg == TP3_BDEG_SEPTIC) { chk_blend_eval7(p, sigma, pos, d1, d2); return; }
    for (i = 0; i < CHK_BAX; i++) {
        const double c0 = p->c[0][i], c1 = p->c[1][i], c2 = p->c[2][i], c3 = p->c[3][i], c4 = p->c[4][i], c5 = p->c[5][i];
        pos[i] = c0 + t * (c1 + t * (c2 + t * (c3 + t * (c4 + t * c5))));
        d1[i] = (c1 + t * (2.0 * c2 + t * (3.0 * c3 + t * (4.0 * c4 + t * 5.0 * c5)))) / H;
        d2[i] = (2.0 * c2 + t * (6.0 * c3 + t * (12.0 * c4 + t * 20.0 * c5))) / (H * H);
    }
}

/* the safe-side slack of an interval end in sigma (RT's, tp3_ring.c:174-184: the rounding of s): widening only raises a bound, never lowers it */
static inline double chk_sigma_slack(double s0, double s1)
{
    return 64.0 * DBL_EPSILON * (fabs(s0) + fabs(s1)) + 1e-12;
}

/* ---------------------------------------------------------------------------------------------------------------------------------------------
 * pure arithmetic of the checker's cell-edge window and X4 enclosure, shared with the producer's mirrors (tp3g_stream.c ge_ck_*,
 * tp3g_section.c x4s_*) so that both sides use the same words in the same order of operations. No state, no refusal, no diagnostic. */
#define CHK_EPS 1e-9                     /* cell edges, as X1 (TP3_X1_EPS) */

/* the width of a cell-edge window at s_e */
static inline double chk_win_w(double se)
{
    return CHK_EPS + chk_sigma_slack(se, se);
}

/* ---------------------------------------------------------------------------------------------------------------------------------------------
 *  (v28 Build 2, predicates P44 + P46): the pure certificate arithmetic of the checker's line / arc demand, its overlap decision and its edge-window tests: ONE judge.
 * tp3chk.c (cert_one, cert_arcb, ovl_ok, chk_arc_bounds, the window loops of cell_cert / win_cover_kept / do_chunk) and the producer's fences (tp3g_cert.h) call these very functions: the same
 * words, the same order of operations, the E6 tolerance as an argument. No state, no refusal text, no diagnostic (the checker keeps its own why records at its own sites). */
static inline double chk_min2(double a, double b)
{
    return a < b ? a : b;
}

#define CHK_E6_TOL 1e-12                /* E6: the tolerance of every certificate demand (tp3chk.c CHK_TOL, the producer fences of tp3g_cert.h) */
/* 1 = over the limit, a NaN refuses (the checker's over: val <= limv (1 + tol) holds); test mutant 31: val >= limv refuses */
static inline int chk_over(double val, double limv, double tol)
{
    return !(val <= limv * (1.0 + tol));
}

/* the line demand of ONE axis: V |g| <= v, A |g| <= a, J |g| <= j (E6, G1 = G2 = 0); an axis that does not move (g == 0) is not judged. 1 = holds */
static inline int chk_cert_line_axis(double V, double A, double J, double g, double vlim, double alim, double jlim, double tol)
{
    double G = fabs(g);
    if (G == 0.0) return 1;
    return !(chk_over(V * G, vlim, tol) || chk_over(A * G, alim, tol) || chk_over(J * G, jlim, tol));
}

/* the arc demand of ONE axis with the bounds G, G1, G2: V G <= v; A G + V^2 G1 <= a; J G + 3 V A G1 + V^3 G2 <= j; an axis with all three bounds 0 is not judged. 1 = holds */
static inline int chk_cert_arc_axis(double V, double A, double J, double G, double G1, double G2, double vlim, double alim, double jlim, double tol)
{
    if (G == 0.0 && G1 == 0.0 && G2 == 0.0) return 1;
    return !(chk_over(V * G, vlim, tol) || chk_over(A * G + V * V * G1, alim, tol) || chk_over(J * G + 3.0 * V * A * G1 + V * V * V * G2, jlim, tol));
}

/* the whole move (CHK_BAX axes): 1 = every axis holds */
static inline int chk_cert_line(double V, double A, double J, const double *g, const double *av, const double *aa, const double *aj, double tol)
{
    int i;
    for (i = 0; i < CHK_BAX; i++)
        if (!chk_cert_line_axis(V, A, J, g[i], av[i], aa[i], aj[i], tol)) return 0;
    return 1;
}
static inline int chk_cert_arc(double V, double A, double J, const double *G, const double *G1, const double *G2, const double *av, const double *aa, const double *aj, double tol)
{
    int i;
    for (i = 0; i < CHK_BAX; i++)
        if (!chk_cert_arc_axis(V, A, J, G[i], G1[i], G2[i], av[i], aa[i], aj[i], tol)) return 0;
    return 1;
}

/* the blend, over sigma in [sa, sb] (the caller widens by chk_sigma_slack): the first axis that fails chk_blend_axis_ok, or -1 when every axis holds */
static inline int chk_cert_blend_fail(const chk_poly *p, double sa, double sb, double V, double A, double J, const double *av, const double *aa, const double *aj, double tol)
{
    int ax;
    for (ax = 0; ax < CHK_BAX; ax++)
        if (!chk_blend_axis_ok(p, ax, sa, sb, V, A, J, av[ax], aa[ax], aj[ax], tol)) return ax;
    return -1;
}

/* the arc's own bounds per axis (any arc, sound by the triangle inequality: ARCS-G5-MATH-AND-DESIGN.md 1.4), from the piece's words: rTan rt, rPerp rq, rHelix rh (xyz), radius, spiral, angle, the arc length L
 * and the per-axis rates gv of the other axes: G = k (rp m + rmax m + |rh| / angle), G1 = k^2 (2 rp m + rmax m), G2 = k^3 (3 rp m + rmax m), m = |(rt, rq)| / radius; a non-xyz axis: G = |gv|, G1 = G2 = 0 */
static inline void chk_arc_bounds_w(const double *rt, const double *rq, const double *rh, double radius, double spiral, double angle, double L, const double *gv, double *G, double *G1, double *G2)
{
    double k = angle / L, R = radius, rmax = R + fmax(0.0, spiral), rp = fabs(spiral / angle);
    int i;
    for (i = 0; i < 3; i++) {
        double m = sqrt(rt[i] * rt[i] + rq[i] * rq[i]) / R;
        G[i] = k * (rp * m + rmax * m + fabs(rh[i]) / angle);
        G1[i] = k * k * (2.0 * rp * m + rmax * m);
        G2[i] = k * k * k * (3.0 * rp * m + rmax * m);
    }
    for (i = 3; i < CHK_BAX; i++) { G[i] = fabs(gv[i]); G1[i] = 0.0; G2[i] = 0.0; }
}

/* the overlap decision of a cell [cs0, cs1] with a chunk [s0, s1] ( R-3): a cell that covers the whole chunk certifies it; else only an overlap longer than the window(s) of the edge(s) that
 * bound it (w0 at cs0, w1 at cs1) is certified by the cell, the window cover judges the rest. 1 = the cell is certified on the chunk over the overlap */
static inline int chk_ovl_decide(double cs0, double cs1, double s0, double s1, double w0, double w1)
{
    double lo = cs0 > s0 ? cs0 : s0, hi = cs1 < s1 ? cs1 : s1;
    if (cs0 <= s0 && cs1 >= s1) return 1;
    if (!(hi > lo)) return 0;
    if (lo == cs0 && hi == cs1) return cs1 - cs0 > w0 + w1;
    if (hi == cs1) return hi - lo > w1;
    if (lo == cs0) return hi - lo > w0;
    return 1;
}
static inline int chk_ovl_ok(double cs0, double cs1, double s0, double s1)
{
    return chk_ovl_decide(cs0, cs1, s0, s1, chk_win_w(cs0), chk_win_w(cs1));
}

/* the window of the cell edge se (half width we = chk_win_w(se)) meets the chunk [s0, s1] */
static inline int chk_win_meets(double se, double we, double s0, double s1)
{
    return se + we >= s0 && se - we <= s1;
}

/* the cells [first_s0 .. last_s1] cover the chunk [s0, s1): the chunk's `covered` of the checker (the table end within the cell-edge tolerance CHK_EPS) */
static inline int chk_cells_cover(double first_s0, double last_s1, double s0, double s1)
{
    return first_s0 <= s0 && last_s1 >= s1 - CHK_EPS;
}

/* the time bracket [lo, hi] in [0, h] where the piece crosses x = xe: 64 halvings */
static inline void chk_cross_bracket(double x, double v, double a, double j, double h, double xe, double *lo, double *hi)
{
    double l = 0.0, u = h, xt, vt, at;
    int it;
    for (it = 0; it < 64; it++) {
        double mid = 0.5 * (l + u);
        chk_eval(x, v, a, j, mid, &xt, &vt, &at);
        if (xt < xe) l = mid; else u = mid;
    }
    *lo = l;
    *hi = u;
}

/* the largest v(t) = v + a t + j t^2 / 2 on [t0, t1] */
static inline double chk_x4_vmax(double v, double a, double j, double t0, double t1)
{
    double vm = v + a * t0 + j * t0 * t0 / 2.0, v1 = v + a * t1 + j * t1 * t1 / 2.0;
    if (v1 > vm) vm = v1;
    if (j < 0.0) {                                              /* the interior maximum */
        double ts = -a / j;
        if (ts > t0 && ts < t1) {
            double vs = v + a * ts + j * ts * ts / 2.0;
            if (vs > vm) vm = vs;
        }
    }
    return vm;
}

static inline double chk_x4_position(double x, double v, double a, double j, double t)
{
    return x + (v * t + a * t * t / 2.0 + j * t * t * t / 6.0);
}

/* the velocity roots of the piece (v + a t + j t^2 / 2 = 0), ascending, by the conjugate root: returns their count, -1 = the discriminant is not finite */
static inline int chk_x4_roots(double v, double a, double j, double r[2])
{
    int nr = 0;
    if (j == 0.0) {
        if (a != 0.0) r[nr++] = -v / a;
    } else {
        long double d = (long double)a * a - 2.0L * j * v;
        if (!isfinite(d)) return -1;
        if (d > 0.0L) {
            long double q = -(long double)a - copysignl(sqrtl(d), a);
            r[0] = (double)(q / j);
            r[1] = (double)(2.0L * v / q);
            if (r[0] > r[1]) {
                double swap = r[0]; r[0] = r[1]; r[1] = swap;
            }
            nr = 2;
        }
    }
    return nr;
}

/* the outward enclosure of the part [t0, end] (tp3chk.c x4_cap_interval, the bound is derived there): reach = its largest excursion from
 * x(t0), ex = the rounding margin of the computed x(t0) */
static inline void chk_x4_margin(double x, double v, double a, double j, double t0, double end, double *reach, double *ex)
{
    double tt = end - t0;
    double vb = fabs(v + a * t0 + j * t0 * t0 / 2.0) + 0x1p-46 * (fabs(v) + fabs(a) * t0 + fabs(j) * t0 * t0 / 2.0);
    double ab = fabs(a + j * t0) + 0x1p-46 * (fabs(a) + fabs(j) * t0);
    *reach = (vb * tt + ab * tt * tt / 2.0 + fabs(j) * tt * tt * tt / 6.0) * (1.0 + 0x1p-40) + DBL_MIN;
    *ex = 0x1p-46 * (fabs(x) + fabs(v) * t0 + fabs(a) * t0 * t0 / 2.0 + fabs(j) * t0 * t0 * t0 / 6.0) + DBL_MIN;
}

/* the byte FNV-1a 64 of an input file (the case, the publog, the limit file), printed by the offline summary so the reader of record can bind them to the run's manifest */
static inline uint64_t chk_fnv64(const void *p, size_t n)
{
    const unsigned char *b = (const unsigned char *)p;
    uint64_t h = 0xcbf29ce484222325ull;
    size_t i;
    for (i = 0; i < n; i++) {
        h ^= b[i];
        h *= 0x100000001b3ull;
    }
    return h;
}

/* ---- P2''g: the stop law has begun by tau = (N - 1) ms, judged PER TICK ---------------------------------------
 * The builder works in fixed 1 ms ticks (tp3g_h9.c:554-666), so the checker judges the stop on the builder's grid, never per piece. chk_p2_tick walks the stop words (j, h pairs of doubles as 64-bit
 * words, from the stop's start state, the step end E): the pieces are cut at the tick ends int((t + 1e-9) / 1e-3) of the stop's own time grid and at tau, every tick has an exact START state (x, v, a), END
 * state (v', a'), duration d and MEAN jerk jbar = sum(j h) / d from the words (not from a state difference). Ticks that start at or after tau are classed by the START state:
 *   A: a > EA          refused iff a' > EA AND jbar > -B (1 - eps), B = (1 - 1e-7) Jh: a tick either steps at the full rate or ENDS at a <= EA (the builder's ah = max(lo, a - Jw T), lo <= 0 while a > 0, ease < 0).
 *                      kind: jbar > 0 REACC, jbar == 0 HOLD, jbar < 0 SLOW.
 *   C: |a| <= EA, v > VR (the cruise region)   refused iff a' >= -EA and v' > VR: CRUISE (REACC if a' > EA)   B: a < -EA   refused iff a' > EA: REACC.   Rest (v <= VR, |a| <= EA): not judged.
 * Jh = B2 = min(Jw, the smallest J of the checker's OWN cells from the STOP's start cell to the cell of its end); Jw = the builder's lookahead (tp3g_h9.c:554-559): ci(x) = max(0, bisect_right(s0, x) - 1),
 * J0 = J[ci(x)], Delta = max(0, v T + a T^2 / 2 + J0 T^3 / 6), Jw = min J[ci(x - 1e-9) .. ci(x + Delta + 1e-9)], computed from the tick's (x, v, a): lo and the ease are NOT recomputed (only their invariant a' <= 0).
 * (1 - 1e-7) = TP3G_MARGIN_M (tp3g_gate.h:20): the builder plans on the margined table (tp3g_tab.c:90-104, tp3g_section.c:369).
 * eps (DERIVED, relative to B, t-math oracle p2gg_oracle.py): eps = (1 + 1e-6) u [(3 + |a| / (Jh T)) + (2 q + 3) R + 4 (m + 1)(n + 1) R], u = 2^-53, q = parts in the tick, m = parts of
 * the stop through the tick, n = the tick index since the stop start, R = max(J on the stop's path cells, Jh) / Jh. A tick with eps > CHK_P2_EPSCAP (1e-8) is REFUSED (SLOW): never passed by its allowance.
 * outside the final ramp-out (v <= a^2 / (F Jh)), refuse two consecutive judged ticks whose start states have v > VR and -Fl < a <= EA.
 * Fl = (1 - 1e-12) F min(Jh T, A_path) - EA, F = 1 - CHK_P2_MARGIN. The last partial tick is judged too.
 * FAIL (refused as CG_CAP, never OK): no cells, more words than TP3_X1_CAP2, more than CHK_P2_PARTS parts, or a stop longer than CHK_P2_TMAX s.
 * Pieces that are not finite or have h <= 0 are skipped (the stop walk's gates
 * GH / GJ / over refuse them). Units: mm, mm/s, mm/s^2, s. EA, VR = the checker's end floors (END_A 1e-6, END_V 1e-9). */
#define CHK_P2_EA 1e-6
#define CHK_P2_VR 1e-9
#define CHK_P2_MARGIN 1e-7
#define CHK_P2_T 1e-3
#define CHK_P2_CE 1e-9
#define CHK_P2_EPSCAP 1e-8
#define CHK_P2_PARTS 100000u
#define CHK_P2_TMAX 100.0
#define CHK_P2_MAXP 520                                 /* chk_p2_dense: TP3_X1_CAP2 (512) + room */
enum { CHK_P2_OK = 0, CHK_P2_CRUISE = 1, CHK_P2_HOLD = 2, CHK_P2_REACC = 3, CHK_P2_SLOW = 4, CHK_P2_FAIL = 5, CHK_P2_FLOOR = 6 };
typedef struct { double s0, s1, V, A, J; } chk_cell_t;  /* the checker's cell (tp3chk.c cell_t is this type) */
typedef struct {
    int tick, rate_failure, second_subfloor;
    uint32_t parts, ticks, floor_samples, subfloor_ticks, ramp_out_ticks;
    double start, duration, jerk, a_start, a_end, mean, bound, jh;
    double min_rate_margin, min_deceleration_margin, max_ramp_out_speed;
} chk_p2_trace;  /* optional nRT test observations */
static inline int chk_p2_finite(double x) { return x - x == 0.0; }
/* the derived allowance of one tick, relative to B (see the block comment) */
static inline double chk_p2_eps(double a, double jh, uint32_t q, uint32_t m, int n, double R)
{
    const double u = 1.1102230246251565e-16;
    return (1.0 + 1e-6) * u * ((3.0 + (a < 0.0 ? -a : a) / (jh * CHK_P2_T)) + (2.0 * (double)q + 3.0) * R + 4.0 * ((double)m + 1.0) * ((double)n + 1.0) * R);
}
/* ci(x): the number of cells with s0 <= x, minus 1, at least 0 (the builder's bisect_right(s0, x) - 1, clamped) */
static inline int chk_ci(const chk_cell_t *c, int nc, double p)
{
    int lo = 0, hi = nc;
    while (lo < hi) {
        int mid = (lo + hi) / 2;
        if (p < c[mid].s0) hi = mid;
        else lo = mid + 1;
    }
    return lo > 0 ? lo - 1 : 0;
}
/* the cell of a position as the walk holds it: the first cell with p < s1 - CE, else the last */
static inline int chk_cs(const chk_cell_t *c, int nc, double p)
{
    int lo = 0, hi = nc - 1;
    while (lo < hi) {
        int mid = (lo + hi) / 2;
        if (p < c[mid].s1 - CHK_P2_CE) hi = mid;
        else lo = mid + 1;
    }
    return lo;
}
/* the cut parts of a stop, one at a time (the same sequence in both passes) */
typedef struct { const uint64_t *w; uint32_t n, k; double rem, j, x, v, a, t, tau; int fail; } chk_p2_it;
static inline void chk_p2_it_init(chk_p2_it *it, const uint64_t *w, uint32_t n, double x, double v, double a, double tau)
{
    it->w = w; it->n = n; it->k = 0; it->rem = 0.0; it->j = 0.0; it->x = x; it->v = v; it->a = a; it->t = 0.0; it->tau = tau; it->fail = 0;
}
static inline int chk_p2_next(chk_p2_it *it, double *pj, double *ph, double *px, double *pv, double *pa, double *pt)
{
    for (;;) {
        if (it->rem > 0.0) {
            int ti;
            double nb, part, x2, v2, a2;
            if (!(it->t < CHK_P2_TMAX)) { it->fail = 1; return 0; }
            ti = (int)((it->t + 1e-9) / CHK_P2_T);
            nb = (double)(ti + 1) * CHK_P2_T;
            part = it->rem;
            if (it->t < it->tau - 1e-12 && it->t + part > it->tau + 1e-12) part = it->tau - it->t;     /* a piece that straddles tau is cut there */
            else if (nb - it->t > 1e-12 && nb - it->t < part) part = nb - it->t;                         /* cut at the tick end */
            *pj = it->j; *ph = part; *px = it->x; *pv = it->v; *pa = it->a; *pt = it->t;
            chk_eval(it->x, it->v, it->a, it->j, part, &x2, &v2, &a2);
            it->x = x2; it->v = v2; it->a = a2; it->t += part; it->rem -= part;
            return 1;
        }
        if (it->k >= it->n) return 0;
        {
            double j = chk_bitsd(it->w[2u * it->k]), h = chk_bitsd(it->w[2u * it->k + 1u]);
            it->k++;
            if (!chk_p2_finite(j) || !chk_p2_finite(h) || !(h > 0.0)) continue;
            it->j = j; it->rem = h;
        }
    }
}
typedef struct { double jmin, jmax, amin; } chk_p2_bounds;
typedef struct { int start, end; chk_p2_bounds bounds; double floor_upper; } chk_p2_path;

static inline double chk_p2_floor(chk_p2_bounds b)
{
    const double jt = b.jmin * CHK_P2_T;
    const double step = b.amin < jt ? b.amin : jt;
    return (1.0 - CHK_P2_MARGIN) * step * (1.0 - 1e-12) - CHK_P2_EA;
}

static inline chk_p2_bounds chk_p2_cell_bounds(const chk_cell_t *c, int first, int last)
{
    chk_p2_bounds b = { c[first].J, c[first].J, c[first].A };
    int i;
    for (i = first + 1; i <= last; i++) {
        if (c[i].J < b.jmin) b.jmin = c[i].J;
        if (c[i].J > b.jmax) b.jmax = c[i].J;
        if (c[i].A < b.amin) b.amin = c[i].A;
    }
    return b;
}

/* B2 keeps the original interval [min(start, max(end, tick)), max(end, tick)]. */
static inline chk_p2_bounds chk_p2_tick_bounds(const chk_cell_t *c, int nc, const chk_p2_path *path,
                                              double x, double v, double a)
{
    const double j0 = c[chk_ci(c, nc, x)].J;
    const double d = v * CHK_P2_T + a * CHK_P2_T * CHK_P2_T / 2.0 + j0 * CHK_P2_T * CHK_P2_T * CHK_P2_T / 6.0;
    const int lo = chk_ci(c, nc, x - CHK_P2_CE);
    const int hi = chk_ci(c, nc, x + (d > 0.0 ? d : 0.0) + CHK_P2_CE);
    const int tick_cell = chk_cs(c, nc, x);
    chk_p2_bounds b = path->bounds;
    double jw = c[lo].J;
    int i;
    if (tick_cell > path->end) {
        if (path->start > path->end) {
            const int first = path->start < tick_cell ? path->start : tick_cell;
            b = chk_p2_cell_bounds(c, first, tick_cell);
        } else {
            const chk_p2_bounds extra = chk_p2_cell_bounds(c, path->end + 1, tick_cell);
            if (extra.jmin < b.jmin) b.jmin = extra.jmin;
            if (extra.jmax > b.jmax) b.jmax = extra.jmax;
            if (extra.amin < b.amin) b.amin = extra.amin;
        }
    }
    for (i = lo + 1; i <= hi; i++) if (c[i].J < jw) jw = c[i].J;
    if (jw < b.jmin) b.jmin = jw;
    if (jw > b.jmax) b.jmax = jw;
    return b;
}

static int chk_p2_axes;         /* set by the checker before it asks: 1 = limits axis by axis. The jerk such motion could use is not in the rows; asked is that the acceleration falls */

/* The pre-existing r9 start-rate judge retains precedence for a coincident violation. */
static inline int chk_p2_rate(const chk_cell_t *c, int nc, const chk_p2_path *path, double px, double pv, double pa,
                             double ae, double ve, uint32_t q, double sjh, double sh, uint32_t m, int ti, chk_p2_trace *trace)
{
    if (pa > CHK_P2_EA) {                                       /* class A */
        chk_p2_bounds b;
        double eps, bound, mean;
        if (ae <= CHK_P2_EA) return CHK_P2_OK;                  /* the tick ends at a <= EA, measured at the tick end */
        if (chk_p2_axes) return pa - ae > CHK_P2_EA ? CHK_P2_OK : ae - pa > CHK_P2_EA ? CHK_P2_REACC : CHK_P2_HOLD;      /* no rate is asked for: the acceleration has to fall in this ms, by more than the accuracy of the rule */
        b = chk_p2_tick_bounds(c, nc, path, px, pv, pa);
        eps = chk_p2_eps(pa, b.jmin, q, m, ti, b.jmax / b.jmin);
        mean = sjh / sh;
        if (eps > CHK_P2_EPSCAP) return CHK_P2_SLOW;            /* fail closed: a tick whose allowance is above the cap is refused */
        bound = (1.0 - CHK_P2_MARGIN) * b.jmin * (1.0 - eps);
        if (trace != 0) {
            const double margin = -mean - bound;
            if (margin < trace->min_rate_margin) trace->min_rate_margin = margin;
            trace->rate_failure = -mean < bound;
            trace->mean = mean;
            trace->bound = bound;
            trace->jh = b.jmin;
        }
        if (-mean >= bound) return CHK_P2_OK;
        return mean > 0.0 ? CHK_P2_REACC : (mean == 0.0 ? CHK_P2_HOLD : CHK_P2_SLOW);
    }
    if (pa >= -CHK_P2_EA) {                                     /* class C (or rest) */
        if (pv <= CHK_P2_VR) return CHK_P2_OK;                  /* at rest */
        if (ae >= -CHK_P2_EA && ve > CHK_P2_VR) return ae > CHK_P2_EA ? CHK_P2_REACC : CHK_P2_CRUISE;
        return CHK_P2_OK;
    }
    return ae > CHK_P2_EA ? CHK_P2_REACC : CHK_P2_OK;           /* class B */
}
static inline int chk_p2_judge(const chk_cell_t *c, int nc, const chk_p2_path *path, double px, double pv, double pa,
                               double pt, double ae, double ve, uint32_t q, double sjh, double sh, uint32_t m,
                               int ti, double tau, double jerk, chk_p2_trace *trace)
{
    if (pt < tau - 1e-12) return CHK_P2_OK;
    if (trace != 0) {
        trace->ticks++;
        trace->tick = ti;
        trace->parts = q;
        trace->start = pt;
        trace->duration = sh;
        trace->jerk = jerk;
        trace->a_start = pa;
        trace->a_end = ae;
        trace->rate_failure = 0;
        trace->second_subfloor = 0;
    }
    return chk_p2_rate(c, nc, path, px, pv, pa, ae, ve, q, sjh, sh, m, ti, trace);
}

static inline int chk_p2_floor_sample(const chk_cell_t *c, int nc, const chk_p2_path *path,
                                     double x, double v, double a, int *previous_subfloor, chk_p2_trace *trace)
{
    const double F = 1.0 - CHK_P2_MARGIN;
    const int previous = *previous_subfloor;
    chk_p2_bounds b;
    double fl, margin;
    *previous_subfloor = 0;
    if (trace != 0) trace->floor_samples++;
    /* For start <= end the path scan is a subset of every tick's B2 path.
     * Both minima can only decrease when the interval and lookahead are included. */
    if (!(a <= CHK_P2_EA && v > CHK_P2_VR)) return 0;
    if (trace == 0 && path->start <= path->end && -a >= path->floor_upper) return 0;
    b = chk_p2_tick_bounds(c, nc, path, x, v, a);
    fl = chk_p2_floor(b);
    margin = -a - fl;
    if (trace != 0 && margin < trace->min_deceleration_margin) trace->min_deceleration_margin = margin;
    if (!(-a < fl)) return 0;
    if (v <= a * a / (F * b.jmin)) {
        if (trace != 0) {
            trace->ramp_out_ticks++;
            if (v > trace->max_ramp_out_speed) trace->max_ramp_out_speed = v;
        }
        return 0;
    }
    if (trace != 0) trace->subfloor_ticks++;
    *previous_subfloor = 1;
    return previous;
}

static inline int chk_p2_floor_result(int tick, chk_p2_trace *trace)
{
    if (trace != 0) {
        trace->tick = tick;
        trace->rate_failure = 0;
        trace->second_subfloor = 1;
    }
    return CHK_P2_FLOOR;
}

#include "tp3chk_low.h"

static inline int chk_p2_tick_trace(const chk_cell_t *c, int nc, double x0, double v0, double a0, const uint64_t *w,
                                   uint32_t n, double tau, chk_p2_trace *trace)
{
    chk_p2_it it;
    chk_p2_path path;
    double j, h, px, pv, pa, pt, tpx = 0.0, tpv = 0.0, tpa = 0.0, tpt = 0.0, sjh = 0.0, sh = 0.0, lx = 0.0, lv = 0.0, la = 0.0, lj = 0.0, lh = 0.0;
    uint32_t parts = 0, m = 0, q = 0, mprev = 0;
    int cur = -1, have = 0, ti, previous_subfloor = 0, floor_refusal = -1;
    int floor_tick = (int)((tau + 1e-12) / CHK_P2_T);
    double floor_time = tau;
    if (trace != 0) *trace = (chk_p2_trace){ .tick = -1, .min_rate_margin = DBL_MAX, .min_deceleration_margin = DBL_MAX };
    if (nc < 1 || n > 512u) return CHK_P2_FAIL;                 /* r4 finding 5: never OK when it cannot judge */
    const int low = chk_p2_axes ? OD62_NORMAL : chk_p2_try_low(c, nc, x0, v0, a0, w, n, tau, trace);
    if (low != OD62_NORMAL) return low;
    chk_p2_it_init(&it, w, n, x0, v0, a0, tau);
    while (chk_p2_next(&it, &j, &h, &px, &pv, &pa, &pt)) if (++parts > CHK_P2_PARTS) return CHK_P2_FAIL;
    if (it.fail) return CHK_P2_FAIL;
    path.start = chk_cs(c, nc, x0);
    path.end = chk_cs(c, nc, it.x);
    path.bounds = chk_p2_cell_bounds(c, path.start < path.end ? path.start : path.end, path.end);
    path.floor_upper = chk_p2_floor(path.bounds);
    chk_p2_it_init(&it, w, n, x0, v0, a0, tau);
    while (chk_p2_next(&it, &j, &h, &px, &pv, &pa, &pt)) {
        ti = (int)((pt + 1e-9) / CHK_P2_T);
        if (!have || ti != cur) {
            if (have) {
                double xe, ve, ae;
                int r;
                chk_eval(lx, lv, la, lj, lh, &xe, &ve, &ae);
                r = chk_p2_judge(c, nc, &path, tpx, tpv, tpa, tpt, ae, ve, q, sjh, sh, mprev, cur, tau, lj, trace);
                if (floor_refusal >= 0 && (floor_refusal < cur || (floor_refusal == cur && r == CHK_P2_OK)))
                    return chk_p2_floor_result(floor_refusal, trace);
                if (r != CHK_P2_OK) return r;
            }
            cur = ti; have = 1; q = 0; sjh = 0.0; sh = 0.0; tpx = px; tpv = pv; tpa = pa; tpt = pt;
        }
        m++; mprev = m; q++; sjh += j * h; sh += h; lx = px; lv = pv; la = pa; lj = j; lh = h;
        /* The legacy +1 ns index only groups the rate check. Consume the exact
         *  grid independently in [pt, it.t), including a sample inside a
         * part with an early index. An endpoint belongs to the next part. */
        while (floor_refusal < 0 && floor_time < it.t) {
            double x = px, v = pv, a = pa;
            if (floor_time > pt) chk_eval(px, pv, pa, j, floor_time - pt, &x, &v, &a);
            if (chk_p2_floor_sample(c, nc, &path, x, v, a, &previous_subfloor, trace)) floor_refusal = floor_tick;
            floor_time = (double)++floor_tick * CHK_P2_T;
        }
    }
    if (have) {
        double xe, ve, ae;
        int r;
        chk_eval(lx, lv, la, lj, lh, &xe, &ve, &ae);
        r = chk_p2_judge(c, nc, &path, tpx, tpv, tpa, tpt, ae, ve, q, sjh, sh, mprev, cur, tau, lj, trace);
        if (floor_refusal >= 0 && (floor_refusal < cur || r == CHK_P2_OK))
            return chk_p2_floor_result(floor_refusal, trace);
        return r;
    }
    return CHK_P2_OK;
}
static inline int chk_p2_tick(const chk_cell_t *c, int nc, double x0, double v0, double a0, const uint64_t *w, uint32_t n, double tau)
{
    return chk_p2_tick_trace(c, nc, x0, v0, a0, w, n, tau, 0);
}

/* ---- : at most 489 stop-piece ENDS in any servo period -----------------------------------------------------------
 * The X3 follower crosses every due stored-stop piece in ONE tick (tp3_x3.c:734-760 follow_sample, `while (q->fk < n2)` at :739, due when `dt >= cum`; per tick ftau = fprev + fP at :1376, so the pieces
 * crossed in a tick are the piece ends in (ftau_prev, ftau], a P-window; the FIRST tick after the switch has ftau = tau, :725 / :1376, so it crosses every end in [0, tau], and the first sample is 1 ms
 * after the switch in the  rows: the window [0, 1 ms]). The bound 489 is the accepted  C cell's load minus one. The checker
 * counts EXACTLY, from the stop start and in its own cumulative-sum order: the largest number of piece ends in any window (t, t + P] (windows anchored at every end: the worst phase; two pointers) and the
 * number of ends in [0, 1 ms]; either above 489 refuses (CG_P2DENSE). Pieces that are not finite or have h <= 0 are skipped (walk_piece raises them). P is the run's declared servo period (tp3chk -P us,
 * no default: missing = INVALID, like N it comes from the one pinned kit value and is written into every record). *cfirst = the count in [0, 1 ms]; the return value = the largest P-window count. */
#ifndef CHK_P2_DENSE_MAX
#define CHK_P2_DENSE_MAX 489u
#endif
static inline uint32_t chk_p2_dense(const uint64_t *w, uint32_t n, double P, uint32_t *cfirst)
{
    double ends[CHK_P2_MAXP], t = 0.0;
    uint32_t k, m = 0, i, j = 0, best = 0;
    *cfirst = 0;
    if (n > CHK_P2_MAXP) n = CHK_P2_MAXP;
    for (k = 0; k < n; k++) {
        double h = chk_bitsd(w[2u * k + 1u]);
        if (!chk_p2_finite(chk_bitsd(w[2u * k])) || !chk_p2_finite(h) || !(h > 0.0)) continue;
        t += h;
        ends[m++] = t;
        if (t <= CHK_P2_T) (*cfirst)++;
    }
    for (i = 0; i < m; i++) {
        uint32_t c;
        while (ends[j] <= ends[i] - P) j++;
        c = i - j + 1u;
        if (c > best) best = c;
    }
    return best;
}

/* ---- : dust and the per-tick crossing bound ------------------------------------------------------------------------------------------------------------
 * Dust = a NON-final stored-stop piece with h not finite or below 2^-200 s (tp3_hrule.h; the final piece only needs h > 0, walk_piece raises it). The crossing bound: the X3 follower crosses every due piece
 * end in one tick (tp3_x3.c follow_sample), so the per-tick count is chk_p2_dense's largest P-window count (and the [0, 1 ms] first-tick count); the bounds are 14 at
 * P = 125 us and 102 at P = 1000 us, both equal to floor(P / 10 us) + 2, so that formula is the bound for the declared period P (tp3chk -P, no default). */
#include "tp3_hrule.h"                   /* TP3_H_FLOOR, tp3_h_valid; CHK_HMIN = 1 ns, a report threshold only */
static inline int chk_dust_piece(uint32_t n2, uint32_t k, double h)
{
    return n2 > 1u && k + 1u < n2 && !tp3_h_valid(h);
}

/* ---- : the processors tp3chk may run on, from the system's online list (never 0 .. ncpu - 1) -------------------
 * chk_cpulist parses a kernel cpu list ("0-3", "0,2-3", a trailing newline allowed) into a bit mask of the processors 0 .. 63; any other text (empty, a sign, a space, a gap in the list,
 * a number above 63, lo > hi) returns -1 and writes nothing: the caller refuses (no fallback). chk_cpu_pick: the mask = the online processors minus the RESERVED ones: the RT processor
 * rt_env (>= 0 when RTAPI_CPU_NUMBER is set), the HIGHEST online one (the servo thread's: uspace_rtapi_app.cc takes the highest isolated cpu, 3 on both test machines) and CPU 0 (the
 * housekeeping cpu: no FIFO task of ours on it) unless allow0 (TP3CHK_CPU0_OK=1, set only by a test kit after it read sched_rt_runtime_us as not -1); nothing left =
 * -1 (the caller refuses). *rt is the processor the stderr line names (rt_env if set, else the highest online); the return value is the number of online processors (0: none, -1: nothing
 * left to run on). chk_rt_throttle_ok: the text of /proc/sys/kernel/sched_rt_runtime_us must be a plain integer that is not -1 (the throttle is on): else 0. */
#include "tp3_cpu_list.h"
static inline int chk_rt_throttle_ok(const char *s)
{
    const char *p = s;
    int neg = 0, nd = 0;
    long v = 0;
    if (!p) return 0;
    if (*p == '-') { neg = 1; p++; }
    while (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); if (++nd > 12) return 0; p++; }
    if (nd == 0) return 0;
    if (*p == '\n') p++;
    if (*p != '\0') return 0;
    return !(neg && v == 1);
}

/* ---------------------------------------------------------------------------------------------------------------------------------------------
 * the chunk ENDPOINT evaluator and the chunk JOIN judge, ONE copy for the checker (tp3chk.c do_chunk, ktab_add) and the producer (tp3planner.c
 * construction fence and outbox admission). Pure, static inline, no state, no diagnostic macro: the checker keeps its own why_* sites and replays them from the result record
 * of chk_join_check (same source lines, same words, same order); the producer reads only the verdict mask. Compiled only where the includer defines TP3CHK_EVAL_JOIN first
 * (tp3chk.c, tp3planner.c): no other includer sees a changed header, tp3mod.so does not include it at all. Needs tp3_ring.h (tp3_chunk, tp3_piece) before this header.
 *   endpoint: the pose, tangent P' and curvature P'' of the piece at its start (atend = 0, sigma = u0) or its end (atend = 1, sigma = u0 + s1 - s0; for a whole blend
 *             sigma = H exactly,  5), by the form of the piece (line, arc formula, blend polynomial).
 *   join:     of the successor chunk c against the predecessor's end record (position always; tangent and curvature unless the predecessor ends a planned stop or a tap is
 *             involved; the iseq rule of RT, tp3_exec.c:262-275) and the blend's own start / end curvature. The tolerances are the checker's, unchanged.
 * Test mutants of tp3chk.c (TP3CHK_MUT 75, 76, 77, 78, 94, 95, 99) act here at the same places as before. */
#ifdef TP3CHK_EVAL_JOIN
#if defined(TP3CHK_MUT)
#define CHK_JMUT TP3CHK_MUT
#else
#define CHK_JMUT 0
#endif

static inline void chk_arc_eval(const tpn_geom *g, double u, double *p, double *d1, double *d2)
{
    const double rt[3] = { g->rTan.x, g->rTan.y, g->rTan.z }, rq[3] = { g->rPerp.x, g->rPerp.y, g->rPerp.z };
    const double rh[3] = { g->rHelix.x, g->rHelix.y, g->rHelix.z }, ce[3] = { g->center.x, g->center.y, g->center.z };
    double k = g->angle / g->L, phi = k * u, cs = cos(phi), sn = sin(phi), R = g->radius;
    double r = R + g->spiral * phi / g->angle, rp = g->spiral / g->angle;
    int i;
    for (i = 0; i < 3; i++) {
        double dir = (rt[i] * cs + rq[i] * sn) / R, dirp = (-rt[i] * sn + rq[i] * cs) / R;
        p[i] = ce[i] + r * dir + rh[i] * phi / g->angle;
        d1[i] = k * (rp * dir + r * dirp + rh[i] / g->angle);
        d2[i] = k * k * (2.0 * rp * dirp - r * dir);
    }
    for (i = 3; i < TPN_NAX; i++) { p[i] = g->p0.v[i] + g->g.v[i] * u; d1[i] = g->g.v[i]; d2[i] = 0.0; }
    if (u >= g->L) for (i = 0; i < TPN_NAX; i++) p[i] = g->p1.v[i];   /* tpnGeomEval: at u >= L the pose is p1 (the tangent and curvature stay the formula's) */
}

/* a degree-7 blend is admitted only as h7, the blend between two lines: rows 2, 3 and 7 are 0, rows 4, 5 and 6 are 5, -6 and 2 times one vector (each rounded once). In that form place and tangent at both ends (chk_join_check) fix the whole curve and H;
 * any other polynomial of degree 7 could leave the path in its middle unseen. A NaN is refused */
static inline int chk_h7_ok(const tp3_piece *q)
{
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        const double c4 = q->blend.c[4][i], tol = 64.0 * DBL_EPSILON * fabs(c4);
        if (q->blend.c[2][i] != 0.0 || q->blend.c[3][i] != 0.0 || q->blend.c[7][i] != 0.0
                || !(fabs(5.0 * q->blend.c[5][i] + 6.0 * c4) <= tol) || !(fabs(5.0 * q->blend.c[6][i] - 2.0 * c4) <= tol)) return 0;
    }
    return 1;
}

/* q7f, the blend between two lines whose length is m = 2.25 or 2.5 half lengths (2 is h7, above): rows 2 and 3 are 0, the second and the third derivative are 0 at its end, and on every axis m times the way is the sum of the rates at both ends. In that form place and tangent
 * at both ends (chk_join_check) fix the whole curve and H, as for h7. Each sum may differ from 0 by the rounding of its terms. A NaN is refused */
static inline int chk_q7_ok(const tp3_piece *q, double m)
{
    const double T = 64.0 * DBL_EPSILON;
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        const double c1 = q->blend.c[1][i], c4 = q->blend.c[4][i], c5 = q->blend.c[5][i], c6 = q->blend.c[6][i], c7 = q->blend.c[7][i];
        if (q->blend.c[2][i] != 0.0 || q->blend.c[3][i] != 0.0
                || !(fabs(6.0 * c4 + 10.0 * c5 + 15.0 * c6 + 21.0 * c7) <= T * (6.0 * fabs(c4) + 10.0 * fabs(c5) + 15.0 * fabs(c6) + 21.0 * fabs(c7)))
                || !(fabs(4.0 * c4 + 10.0 * c5 + 20.0 * c6 + 35.0 * c7) <= T * (4.0 * fabs(c4) + 10.0 * fabs(c5) + 20.0 * fabs(c6) + 35.0 * fabs(c7)))
                || !(fabs((m - 2.0) * c1 + (m - 4.0) * c4 + (m - 5.0) * c5 + (m - 6.0) * c6 + (m - 7.0) * c7)
                    <= T * ((m - 2.0) * fabs(c1) + (4.0 - m) * fabs(c4) + (5.0 - m) * fabs(c5) + (6.0 - m) * fabs(c6) + (7.0 - m) * fabs(c7)))) return 0;
    }
    return 1;
}

/* where the rates at the two ends of a blend of degree 7 cancel (a reversal within about one degree; the planner always stops within two) its ends would leave H open: refused */
static inline int chk_b7_turn_ok(const tp3_piece *q, double m)
{
    double way2 = 0.0;
    int i, k;
    for (i = 0; i < TPN_NAX; i++) {
        double way = 0.0;
        for (k = 1; k < TP3_BLEND_ROWS; k++) way += q->blend.c[k][i];
        way2 += way * way;
    }
    return 2500.0 * m * m * way2 > q->blend.H * q->blend.H;
}

/* the checker's own degree admission, for every kind: 5 or 7 (h7, q7f) on a BLEND, 0 on any other kind */
static inline int chk_bdeg_ok(const tp3_piece *q)
{
    if (q->kind != TP3_PIECE_BLEND) return q->bdeg == 0;
    if (q->bdeg == TP3_BDEG_QUINTIC) return 1;
    if (q->bdeg != TP3_BDEG_SEPTIC) return 0;
    return chk_h7_ok(q) ? chk_b7_turn_ok(q, 2.0) : (chk_q7_ok(q, 2.25) && chk_b7_turn_ok(q, 2.25)) || (chk_q7_ok(q, 2.5) && chk_b7_turn_ok(q, 2.5));
}

static inline void chk_poly_of(const tp3_piece *q, chk_poly *p)
{
    int i, a;
    for (i = 0; i < TP3_BLEND_ROWS; i++) for (a = 0; a < CHK_BAX; a++) p->c[i][a] = q->blend.c[i][a];   /* all eight rows and the degree word */
    p->H = q->blend.H;
    p->deg = q->bdeg;
}

/* the pose, tangent and curvature of a chunk at its start (atend = 0) or its end (1), the checker's own evaluation (a line: p0 + g u, g, 0; a blend: the polynomial; an arc: the formula) */
static inline void chk_chunk_state(const tp3_chunk *c, int atend, double *pos, double *d1, double *d2)
{
    const tp3_piece *q = &c->piece;
    double sigma = q->u0 + (atend ? c->s1 - c->s0 : 0.0);
    if (CHK_JMUT != 99 && atend && q->kind == TP3_PIECE_BLEND && q->u0 == 0.0 && isfinite(q->blend.H) && q->blend.H > 0.0) sigma = q->blend.H;   /* 5: the end of a whole blend is sigma = H exactly (s1 - s0 differs from H by rounding; mutant 99: the old text) */
    int i;
    if (q->kind == TP3_PIECE_BLEND) {
        chk_poly p;
        chk_poly_of(q, &p);
        chk_blend_eval(&p, sigma, pos, d1, d2);
    } else if (q->kind == TP3_PIECE_ARC) {                      /* (X-1): the arc formula of section 1.1: P, P', P'' (the curvature of a circle is 1 / radius, not 0) */
        chk_arc_eval(&q->geom, sigma, pos, d1, d2);
    } else {
        const int back = q->kind == TP3_PIECE_TAP && atend;     /* a whole tap ends where it began, coming back */
        if (back) sigma = 0.0;
        for (i = 0; i < TPN_NAX; i++) { pos[i] = q->geom.p0.v[i] + q->geom.g.v[i] * sigma; d1[i] = back ? -q->geom.g.v[i] : q->geom.g.v[i]; d2[i] = 0.0; }
    }
}

/* the largest |c_k|, k >= 2, of a blend (the scale of the curvature its polynomial can carry); a NaN raises it to NaN */
static inline double chk_join_cmax(const tp3_piece *q)
{
    double cmax = 0.0;
    int kq, aq;
    for (kq = 2; kq < (q->bdeg == TP3_BDEG_SEPTIC ? TP3_BLEND_ROWS : 6); kq++) for (aq = 0; aq < TPN_NAX; aq++) { double cv = fabs(q->blend.c[kq][aq]); if (!(cv <= cmax)) cmax = cv; }
    return cmax;
}

/* a chunk's own blend curvature rounding scale (cmax / H^2), 0 for a line, an arc or a blend with no usable H (ktab_add's kscale; do_chunk's qscale) */
static inline double chk_join_kscale(const tp3_piece *q)
{
    if (q->kind == TP3_PIECE_BLEND && isfinite(q->blend.H) && q->blend.H > 0.0) return chk_join_cmax(q) / (q->blend.H * q->blend.H);
    return 0.0;
}

typedef struct {                        /* what a join needs of the predecessor: the end state, the scale and the piece words of its kept record */
    double endp[TPN_NAX], endt[TPN_NAX], endk[TPN_NAX];
    double kscale;
    uint64_t iseq;
    int32_t kind, stop_end, seg_end, nmid;
} chk_jend;

static inline void chk_join_end_of(const tp3_chunk *c, chk_jend *e)
{
    chk_chunk_state(c, 1, e->endp, e->endt, e->endk);
    e->kscale = chk_join_kscale(&c->piece);
    e->iseq = c->piece.iseq;
    e->kind = c->piece.kind; e->stop_end = c->piece.stop_end; e->seg_end = c->piece.seg_end; e->nmid = c->piece.nmid;
}

enum { CHK_J_BLEND = 1, CHK_J_POS = 2, CHK_J_TAN = 4, CHK_J_CURV = 8, CHK_J_GAP = 16 };    /* geometry: BLEND | POS | TAN | CURV (CG_GEOM); sequence: GAP (CG_GAP) */

typedef struct {                        /* the compared words of the first failing item of each part, for the checker's own diagnostics (the producer reads the mask only) */
    int bcode[TPN_NAX];                 /* blend ends, per axis: 0 passes, 1 tolk not finite (bl_l), 2 start curvature, 3 end curvature (bl_l <= bl_r failed) */
    double bl_l[TPN_NAX], bl_r[TPN_NAX];
    int pos_i, tan_i, curv_i;           /* first failing axis, -1 = the part passes (or is not judged) */
    double pos_l, pos_r, tan_l, tan_r, curv_l, curv_r;
    uint64_t last;                      /* RT's last_iseq of the predecessor */
} chk_jres;

/* a piece of a run of short lines (tp3_run.c): it begins on the very move on which the chunk before it ends; the rounding of one corner carries the number of the next move. Moves may end inside it, and it
 * may be bent at its end: that is judged at the next join, as the bend of an arc is */
static inline int chk_run_piece(const chk_jend *pk, const tp3_piece *q)
{
    return pk && q->kind == TP3_PIECE_BLEND && !pk->stop_end && !pk->seg_end && q->iseq == pk->iseq + (uint64_t)pk->nmid;
}

/* sp / st / sk and ep / ek: the start state and the end state of c (chk_chunk_state); pk: the predecessor's end record, 0 = none (a blend then is judged against curvature 0 at its start);
 * succ_arc: the blend's successor is an arc (its end curvature is the arc's, judged at the arc's own join). Returns the mask of failed parts. */
static inline unsigned chk_join_check(const chk_jend *pk, const tp3_chunk *c, const double *sp, const double *st, const double *sk, const double *ep, const double *ek,
                                      int succ_arc, chk_jres *r)
{
    const tp3_piece *q = &c->piece;
    const double ulp_s = 4.0 * DBL_EPSILON * fabs(c->s0);
    unsigned m = 0u;
    double qscale = 0.0;
    int i;
    for (i = 0; i < TPN_NAX; i++) { r->bcode[i] = 0; r->bl_l[i] = 0.0; r->bl_r[i] = 0.0; }
    r->pos_i = r->tan_i = r->curv_i = -1;
    r->pos_l = r->pos_r = r->tan_l = r->tan_r = r->curv_l = r->curv_r = 0.0;
    r->last = 0u;
    if (q->kind == TP3_PIECE_BLEND) {
        const double Hh = q->blend.H;
        const double cmax = chk_join_cmax(q);
        const int run = chk_run_piece(pk, q);
        qscale = cmax / (Hh * Hh);
        for (i = 0; i < TPN_NAX; i++) {                         /* P'' at the blend's start equals the predecessor's own end curvature (a line: 0); at its end it is 0 for a line successor */
            double pm = fabs(sp[i]) > fabs(ep[i]) ? fabs(sp[i]) : fabs(ep[i]);
            double want = pk ? pk->endk[i] : 0.0;
            double tolk = 1e-9 + 256.0 * DBL_EPSILON * ((CHK_JMUT == 94 ? pm + 1.0 : cmax) / (Hh * Hh) + fabs(want));   /* scaled by the coefficients, not by the pose (mutant 94: the r1 pose scale) */
            if (CHK_JMUT == 77) continue;
            if (CHK_JMUT == 95) {
                if (fabs(sk[i] - want) > tolk || (!succ_arc && fabs(ek[i]) > tolk)) { r->bcode[i] = 3; m |= CHK_J_BLEND; }
            } else if (!isfinite(tolk)) { r->bcode[i] = 1; r->bl_l[i] = tolk; m |= CHK_J_BLEND; }                  /* fail-closed: a NaN or Inf in tolk, sk or ek is refused */
            else if (!(fabs(sk[i] - want) <= tolk)) { r->bcode[i] = 2; r->bl_l[i] = fabs(sk[i] - want); r->bl_r[i] = tolk; m |= CHK_J_BLEND; }
            else if (!(succ_arc || run || fabs(ek[i]) <= tolk)) { r->bcode[i] = 3; r->bl_l[i] = fabs(ek[i]); r->bl_r[i] = tolk; m |= CHK_J_BLEND; }
        }
    }
    if (pk) {
        uint64_t last = pk->iseq + (uint64_t)pk->nmid;          /* RT's last_iseq (tp3_exec.c:365) */
        int iok;
        r->last = last;
        for (i = 0; i < TPN_NAX; i++)
            if (CHK_JMUT != 75 && !(fabs(pk->endp[i] - sp[i]) <= 1e-9 + 1e-12 * fabs(pk->endp[i]) + ulp_s)) {
                r->pos_i = i; r->pos_l = fabs(pk->endp[i] - sp[i]); r->pos_r = 1e-9 + 1e-12 * fabs(pk->endp[i]) + ulp_s; m |= CHK_J_POS; break;
            }
        if (!pk->stop_end && pk->kind != TP3_PIECE_TAP && q->kind != TP3_PIECE_TAP) {   /* a planned stop at the predecessor's end: only the position and the iseq are joined */
            for (i = 0; i < TPN_NAX; i++)
                if (CHK_JMUT != 76 && !(fabs(pk->endt[i] - st[i]) <= 1e-9 + ulp_s * (fabs(pk->endk[i]) + fabs(sk[i])))) {
                    r->tan_i = i; r->tan_l = fabs(pk->endt[i] - st[i]); r->tan_r = 1e-9 + ulp_s * (fabs(pk->endk[i]) + fabs(sk[i])); m |= CHK_J_TAN; break;
                }
            for (i = 0; i < TPN_NAX; i++) {
                double tolj = 1e-9 + 256.0 * DBL_EPSILON * (fabs(pk->endk[i]) + fabs(sk[i]) + pk->kscale + qscale);
                if (!(fabs(pk->endk[i] - sk[i]) <= tolj)) { r->curv_i = i; r->curv_l = fabs(pk->endk[i] - sk[i]); r->curv_r = tolj; m |= CHK_J_CURV; break; }
            }
        }
        iok = pk->seg_end ? q->iseq == last + 1u : (q->iseq == last || (q->iseq == last + 1u && q->kind == TP3_PIECE_BLEND));   /* RT's rule (tp3_exec.c:262-275) */
        if (CHK_JMUT != 78 && !iok) m |= CHK_J_GAP;
    }
    return m;
}
#endif /* TP3CHK_EVAL_JOIN */
#endif
