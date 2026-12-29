/* tp3_rprime.h --  (Build 2 product fix,  and 2; Round 2 closes ): the shared PURE arithmetic of the legacy arc-blend |r'| feed cap.
 *
 * Producer (tp3planner.c, tp3g_section.c) and checker (tp3chk.c) both include this one header, so both derive the bound R from the same published
 * quintic words with the same rounding. It has no state, no allocation, no I/O and needs only <math.h>, <stdint.h>. Build with -ffp-contract=off.
 *
 *   tp3_rprime_bound   R_up = max(1, max U): an outward-rounded upper bound of max |r'(sigma)| over the whole blend, XYZ, UVW or ABC group,
 *                      by the degree-4 Bernstein blossom of r'(u) = P'(u) / H on the six closed subintervals [0, RN(1/6)], ..., [RN(5/6), 1].
 *   tp3_exact_product_le(R, v, C)  1 iff the EXACT real product R * v <= C (not the rounded product); 0 otherwise, also for any invalid word.
 *   tp3_rd_div(C, R)   the largest binary64 q >= 0 with R * q <= C exactly (R >= 1, C >= 0, finite), i.e. RD(C / R); -1.0 for an invalid input.
 *
 *   tp3_rp_speed_le(R, C, v, a, j, t0, t1): the EXACT real product R |v(t)| <= C on [t0, t1] (1 holds, 0 violated, -1 unprovable), C / R never rounded.
 *
 * Zero tolerance anywhere: no near-one bypass, no arc-only path, line-line goes through the same enclosure and the same division.
 */
#ifndef TP3_RPRIME_H
#define TP3_RPRIME_H

#include <math.h>
#include <stdint.h>
#include <string.h>

#define TP3_RP_NAX 9                    /* tpn_blend.c[6][TPN_NAX]: axes X Y Z A B C U V W */
#define TP3_RP_GRP_XYZ 0
#define TP3_RP_GRP_UVW 1
#define TP3_RP_GRP_ABC 2
#define TP3_RP_OK 0
#define TP3_RP_BAD_INPUT 1              /* a nonfinite coefficient, H <= 0 or nonfinite, group outside 0..2 */
#define TP3_RP_NOT_FINITE 2             /* the enclosure left the finite range (overflow): it cannot authorize motion */

__extension__ typedef unsigned __int128 tp3_rp_u128;     /* the 106-bit significand product; __extension__ keeps -Wpedantic quiet */
typedef struct { double lo, hi; } tp3_rp_iv;

static inline double tp3_rp_dn(double z) { return nextafter(z, -INFINITY); }
static inline double tp3_rp_up(double z) { return nextafter(z, INFINITY); }
static inline int tp3_rp_is0(tp3_rp_iv a) { return a.lo == 0.0 && a.hi == 0.0; }
static inline int tp3_rp_is1(tp3_rp_iv a) { return a.lo == 1.0 && a.hi == 1.0; }
static inline int tp3_rp_ivfin(tp3_rp_iv a) { return isfinite(a.lo) && isfinite(a.hi) && a.lo <= a.hi; }
static inline tp3_rp_iv tp3_rp_bad(void) { tp3_rp_iv r = { NAN, NAN }; return r; }

/* addition: matching endpoints, one adjacent word of padding each; an exact zero operand is the identity */
static inline tp3_rp_iv tp3_rp_add(tp3_rp_iv a, tp3_rp_iv b)
{
    tp3_rp_iv r;
    if (!tp3_rp_ivfin(a) || !tp3_rp_ivfin(b)) return tp3_rp_bad();
    if (tp3_rp_is0(a)) return b;
    if (tp3_rp_is0(b)) return a;
    r.lo = tp3_rp_dn(a.lo + b.lo);
    r.hi = tp3_rp_up(a.hi + b.hi);
    return tp3_rp_ivfin(r) ? r : tp3_rp_bad();
}

/* subtraction: opposite endpoints */
static inline tp3_rp_iv tp3_rp_sub(tp3_rp_iv a, tp3_rp_iv b)
{
    tp3_rp_iv r;
    if (!tp3_rp_ivfin(a) || !tp3_rp_ivfin(b)) return tp3_rp_bad();
    if (tp3_rp_is0(b)) return a;
    r.lo = tp3_rp_dn(a.lo - b.hi);
    r.hi = tp3_rp_up(a.hi - b.lo);
    return tp3_rp_ivfin(r) ? r : tp3_rp_bad();
}

/* multiplication: the least of the four downward-rounded corner products and the greatest of the four upward-rounded ones; x * 0 = 0 and
 * x * 1 = x are exact identities */
static inline tp3_rp_iv tp3_rp_mul(tp3_rp_iv a, tp3_rp_iv b)
{
    tp3_rp_iv r;
    double p[4], lo, hi;
    int i;
    if (!tp3_rp_ivfin(a) || !tp3_rp_ivfin(b)) return tp3_rp_bad();
    if (tp3_rp_is0(a) || tp3_rp_is0(b)) { r.lo = 0.0; r.hi = 0.0; return r; }
    if (tp3_rp_is1(a)) return b;
    if (tp3_rp_is1(b)) return a;
    p[0] = a.lo * b.lo; p[1] = a.lo * b.hi; p[2] = a.hi * b.lo; p[3] = a.hi * b.hi;
    for (i = 0; i < 4; i++) if (!isfinite(p[i])) return tp3_rp_bad();
    lo = tp3_rp_dn(p[0]); hi = tp3_rp_up(p[0]);
    for (i = 1; i < 4; i++) {
        double d = tp3_rp_dn(p[i]), u = tp3_rp_up(p[i]);
        if (d < lo) lo = d;
        if (u > hi) hi = u;
    }
    r.lo = lo; r.hi = hi;
    return tp3_rp_ivfin(r) ? r : tp3_rp_bad();
}


static inline tp3_rp_iv tp3_rp_pt(double x) { tp3_rp_iv r; r.lo = x; r.hi = x; return r; }

/* the integer ratio n / d as an enclosure: exact when d is 1, 2 or 4 or n == d (a binary fraction), else one word each way */
static inline tp3_rp_iv tp3_rp_ratio(int n, int d)
{
    tp3_rp_iv r;
    double q = (double)n / (double)d;
    if (n == d || d == 1 || d == 2 || d == 4) return tp3_rp_pt(q);
    r.lo = tp3_rp_dn(q); r.hi = tp3_rp_up(q);
    return r;
}

/* one blossom step with the argument word z in [0, 1]: (1 - z) * left + z * right; z = 0 and z = 1 are exact endpoint identities */
static inline tp3_rp_iv tp3_rp_lerp(double z, tp3_rp_iv left, tp3_rp_iv right)
{
    tp3_rp_iv w;
    if (z == 0.0) return left;
    if (z == 1.0) return right;
    w = tp3_rp_sub(tp3_rp_pt(1.0), tp3_rp_pt(z));
    return tp3_rp_add(tp3_rp_mul(w, left), tp3_rp_mul(tp3_rp_pt(z), right));
}

/* the enclosure of the five degree-4 Bernstein controls of P'(u): A_k = (k + 1) c_(k+1), B_i = sum_(k <= i) C(i,k) / C(4,k) A_k.
 * cax[k] = the published coefficient c_k of ONE axis, k = 0 .. 5 */
static inline int tp3_rp_controls(const double *cax, tp3_rp_iv B[5])
{
    static const int ch4[5] = { 1, 4, 6, 4, 1 };
    static const int chi[5][5] = { { 1, 0, 0, 0, 0 }, { 1, 1, 0, 0, 0 }, { 1, 2, 1, 0, 0 }, { 1, 3, 3, 1, 0 }, { 1, 4, 6, 4, 1 } };
    tp3_rp_iv A[5];
    int i, k;
    for (k = 0; k < 5; k++) A[k] = tp3_rp_mul(tp3_rp_pt((double)(k + 1)), tp3_rp_pt(cax[k + 1]));
    for (i = 0; i < 5; i++) {
        tp3_rp_iv s = tp3_rp_pt(0.0);
        for (k = 0; k <= i; k++)
            s = tp3_rp_add(s, tp3_rp_mul(tp3_rp_ratio(chi[i][k], ch4[k]), A[k]));
        B[i] = s;
        if (!tp3_rp_ivfin(B[i])) return TP3_RP_NOT_FINITE;
    }
    return TP3_RP_OK;
}

/* D_i on [a, b]: the blossom of the controls with 4 - i copies of a, then i copies of b; the row shrinks by one per argument */
static inline tp3_rp_iv tp3_rp_blossom(const tp3_rp_iv B[5], int i, double a, double b)
{
    tp3_rp_iv t[5];
    int n, j, step;
    for (j = 0; j < 5; j++) t[j] = B[j];
    n = 5;
    for (step = 0; step < 4; step++) {
        double z = step < 4 - i ? a : b;
        for (j = 0; j + 1 < n; j++) t[j] = tp3_rp_lerp(z, t[j], t[j + 1]);
        n--;
    }
    return t[0];
}

static inline double tp3_rp_ru(double z) { return z == 0.0 ? 0.0 : tp3_rp_up(z); }

/* the upper norm bound U of a joint control: w[g] = max(|lo|, |hi|), m = max w; zero when m == 0; else
 * q_g = RU(w_g / m), L = RU(RU(q0^2 + q1^2) + q2^2) (each square upward), U = RU(RU(m / H) * RU(sqrt(L))). Returns a negative word if nonfinite */
static inline double tp3_rp_norm_up(const tp3_rp_iv c[3], double H)
{
    double w[3], q[3], m = 0.0, L, s, mh, rt, U;
    int g;
    for (g = 0; g < 3; g++) {
        w[g] = fmax(fabs(c[g].lo), fabs(c[g].hi));
        if (!isfinite(w[g])) return -1.0;
        if (w[g] > m) m = w[g];
    }
    if (m == 0.0) return 0.0;
    for (g = 0; g < 3; g++) q[g] = w[g] == m ? 1.0 : tp3_rp_ru(w[g] / m);
    s = tp3_rp_ru(q[0] * q[0]);
    s = tp3_rp_ru(s + tp3_rp_ru(q[1] * q[1]));
    L = tp3_rp_ru(s + tp3_rp_ru(q[2] * q[2]));
    mh = H == 1.0 ? m : tp3_rp_ru(m / H);
    rt = tp3_rp_ru(sqrt(L));
    U = tp3_rp_ru(mh * rt);
    return isfinite(U) ? U : -1.0;
}

/* THE HULL FIRST. The hodograph stays inside the hull of its n Bernstein controls over the whole blend, so the largest joint norm of the controls is a bound of |r'|. Between two lines of one feed group every control is one of the two end rates or a mean of them, so this gives 1 and some rounding, and no subdivision can give
 * less than 1. A bound of at most 1 + 2^-30 is as good as 1: the caps keep the programmed feed bit for bit up to 1 + 1e-7 (tp3_k7rup.h, tp3_k7rup_preserve); the strict cap feed / R, used only while a feed change is taken over, is lower by less than 1e-9 of the feed. Returns the bound (>= 1), or -1 if nonfinite */
#define TP3_RP_HULL 0x1p-30
static inline double tp3_rp_hull(const tp3_rp_iv *x, const tp3_rp_iv *y, const tp3_rp_iv *z, int n, double H)
{
    double R = 1.0;
    int i;
    for (i = 0; i < n; i++) {
        const tp3_rp_iv D[3] = { x[i], y[i], z[i] };
        const double U = tp3_rp_norm_up(D, H);
        if (U < 0.0) return -1.0;
        if (U > R) R = U;
    }
    return R;
}

/* R_up of one blend from its published words. : c is a POINTER TO ROWS, const double (*)[TP3_RP_NAX] (the caller's c[6][TP3_RP_NAX] array), and every word is
 * read as c[k][axis] with k = 0 .. 5 and axis < TP3_RP_NAX: never an offset past the first row through a scalar pointer. H = the blend length, grp = 0 XYZ,
 * 1 UVW, 2 ABC (axes 0..2, 6..8, 3..5). Returns TP3_RP_OK and *Rup >= 1, or a TP3_RP_* code and *Rup = 0 (never usable) */
static inline int tp3_rprime_bound(const double (*c)[TP3_RP_NAX], double H, int grp, double *Rup)
{
    static const int ax0[3] = { 0, 6, 3 };
    tp3_rp_iv B[3][5];
    double R = 1.0, cut[7];
    int g, j, i, rc;
    if (!Rup) return TP3_RP_BAD_INPUT;
    *Rup = 0.0;
    if (!c || grp < 0 || grp > 2 || !isfinite(H) || !(H > 0.0)) return TP3_RP_BAD_INPUT;
    for (g = 0; g < 3; g++) {
        double cax[6];
        for (j = 0; j < 6; j++) {
            cax[j] = c[j][ax0[grp] + g];
            if (!isfinite(cax[j])) return TP3_RP_BAD_INPUT;
        }
        rc = tp3_rp_controls(cax, B[g]);
        if (rc) return rc;
    }
    R = tp3_rp_hull(B[0], B[1], B[2], 5, H);
    if (R < 0.0) return TP3_RP_NOT_FINITE;
    if (R <= 1.0 + TP3_RP_HULL) { *Rup = R; return TP3_RP_OK; }
    R = 1.0;
    for (j = 0; j <= 6; j++) cut[j] = j == 0 ? 0.0 : j == 6 ? 1.0 : (double)j / 6.0;      /* 0, RN(1/6) .. RN(5/6), 1 */
    for (j = 0; j < 6; j++)
        for (i = 0; i < 5; i++) {
            tp3_rp_iv D[3];
            double U;
            for (g = 0; g < 3; g++) {
                D[g] = tp3_rp_blossom(B[g], i, cut[j], cut[j + 1]);
                if (!tp3_rp_ivfin(D[g])) return TP3_RP_NOT_FINITE;
            }
            U = tp3_rp_norm_up(D, H);
            if (U < 0.0) return TP3_RP_NOT_FINITE;
            if (U > R) R = U;
        }
    if (!isfinite(R)) return TP3_RP_NOT_FINITE;
    *Rup = R;
    return TP3_RP_OK;
}

/* ---- : the degree-7 (septic) hodograph enclosure, for the blend h7.
 *
 * The published words are POWER-basis coefficients c_k (k = 0 .. 7) of P(t), t = sigma / H in [0, 1] (tpnBlendEval7: Horner in t), exactly as for the quintic. The hodograph
 * r'(sigma) = P'(t) / H is a degree-6 polynomial with the seven power coefficients A_k = (k + 1) c_(k+1), k = 0 .. 6 (the "7 controls" of the hodograph), whose seven Bernstein
 * controls are B_i = sum_(k <= i) C(i,k) / C(6,k) A_k. The enclosure is the quintic's, one degree up: the same interval operations (outward-rounded, one adjacent word each way), the same
 * six closed subintervals [0, RN(1/6)] .. [RN(5/6), 1], the same blossom (6 steps for D_i: 6 - i copies of a, then i copies of b), the same joint-norm bound tp3_rp_norm_up and the same
 * feed-group convention (grp 0 XYZ, 1 UVW, 2 ABC = axes 0..2, 6..8, 3..5). A degree-elevated quintic gives controls inside the hull of the quintic's, so the septic bound of a quintic-embedded
 * blend is at most the quintic bound (plus rounding). Returns TP3_RP_OK and *Rup >= 1, or a TP3_RP_* code and *Rup = 0 (never usable). c is a pointer to rows (8 rows read, rows 0..7). */
static inline int tp3_rp_controls7(const double *cax, tp3_rp_iv B[7])
{
    static const int ch6[7] = { 1, 6, 15, 20, 15, 6, 1 };
    static const int chi[7][7] = { { 1, 0, 0, 0, 0, 0, 0 }, { 1, 1, 0, 0, 0, 0, 0 }, { 1, 2, 1, 0, 0, 0, 0 }, { 1, 3, 3, 1, 0, 0, 0 },
                                   { 1, 4, 6, 4, 1, 0, 0 }, { 1, 5, 10, 10, 5, 1, 0 }, { 1, 6, 15, 20, 15, 6, 1 } };
    tp3_rp_iv A[7];
    int i, k;
    for (k = 0; k < 7; k++) A[k] = tp3_rp_mul(tp3_rp_pt((double)(k + 1)), tp3_rp_pt(cax[k + 1]));
    for (i = 0; i < 7; i++) {
        tp3_rp_iv s = tp3_rp_pt(0.0);
        for (k = 0; k <= i; k++)
            s = tp3_rp_add(s, tp3_rp_mul(tp3_rp_ratio(chi[i][k], ch6[k]), A[k]));
        B[i] = s;
        if (!tp3_rp_ivfin(B[i])) return TP3_RP_NOT_FINITE;
    }
    return TP3_RP_OK;
}

/* D_i on [a, b] of the degree-6 hodograph: the blossom of the controls with 6 - i copies of a, then i copies of b; the row shrinks by one per argument */
static inline tp3_rp_iv tp3_rp_blossom7(const tp3_rp_iv B[7], int i, double a, double b)
{
    tp3_rp_iv t[7];
    int n, j, step;
    for (j = 0; j < 7; j++) t[j] = B[j];
    n = 7;
    for (step = 0; step < 6; step++) {
        double z = step < 6 - i ? a : b;
        for (j = 0; j + 1 < n; j++) t[j] = tp3_rp_lerp(z, t[j], t[j + 1]);
        n--;
    }
    return t[0];
}

static inline int tp3_rprime_bound7(const double (*c)[TP3_RP_NAX], double H, int grp, double *Rup)
{
    static const int ax0[3] = { 0, 6, 3 };
    tp3_rp_iv B[3][7];
    double R = 1.0, cut[7];
    int g, j, i, rc;
    if (!Rup) return TP3_RP_BAD_INPUT;
    *Rup = 0.0;
    if (!c || grp < 0 || grp > 2 || !isfinite(H) || !(H > 0.0)) return TP3_RP_BAD_INPUT;
    for (g = 0; g < 3; g++) {
        double cax[8];
        for (j = 0; j < 8; j++) {
            cax[j] = c[j][ax0[grp] + g];
            if (!isfinite(cax[j])) return TP3_RP_BAD_INPUT;
        }
        rc = tp3_rp_controls7(cax, B[g]);
        if (rc) return rc;
    }
    R = tp3_rp_hull(B[0], B[1], B[2], 7, H);
    if (R < 0.0) return TP3_RP_NOT_FINITE;
    if (R <= 1.0 + TP3_RP_HULL) { *Rup = R; return TP3_RP_OK; }
    R = 1.0;
    for (j = 0; j <= 6; j++) cut[j] = j == 0 ? 0.0 : j == 6 ? 1.0 : (double)j / 6.0;      /* 0, RN(1/6) .. RN(5/6), 1 */
    for (j = 0; j < 6; j++)
        for (i = 0; i < 7; i++) {
            tp3_rp_iv D[3];
            double U;
            for (g = 0; g < 3; g++) {
                D[g] = tp3_rp_blossom7(B[g], i, cut[j], cut[j + 1]);
                if (!tp3_rp_ivfin(D[g])) return TP3_RP_NOT_FINITE;
            }
            U = tp3_rp_norm_up(D, H);
            if (U < 0.0) return TP3_RP_NOT_FINITE;
            if (U > R) R = U;
        }
    if (!isfinite(R)) return TP3_RP_NOT_FINITE;
    *Rup = R;
    return TP3_RP_OK;
}

/* R_up of a blend by its published degree word bdeg. bdeg 5 = the quintic bound above (the same function, bit for bit); bdeg 7 = the septic bound, scratch builds only; every other
 * word (0, 1, 4, 6, 8, -1, ...), and 7 in a production build, is TP3_RP_BAD_INPUT with *Rup = 0. The checker (tp3chk.c, online blend judgment) calls it through the macro below. */
static inline int tp3_rprime_bound_deg(const double (*c)[TP3_RP_NAX], int bdeg, double H, int grp, double *Rup)
{
    if (bdeg == 5) return tp3_rprime_bound(c, H, grp, Rup);
    if (bdeg == 7) return tp3_rprime_bound7(c, H, grp, Rup);
    if (Rup) *Rup = 0.0;
    return TP3_RP_BAD_INPUT;
}

/* the feed group of ONE programmed leg from its original intake displacement (9 words, before snapping / translation / coalescing): an arc is
 * always XYZ; a line is XYZ if its XYZ norm is > 1e-9, else UVW if its UVW norm is > 1e-9, else ABC (the stock feedLength rule) */
static inline int tp3_rprime_leg_group(int is_arc, const double *d9)
{
    if (is_arc) return TP3_RP_GRP_XYZ;
    if (sqrt(d9[0] * d9[0] + d9[1] * d9[1] + d9[2] * d9[2]) > 1e-9) return TP3_RP_GRP_XYZ;
    if (sqrt(d9[6] * d9[6] + d9[7] * d9[7] + d9[8] * d9[8]) > 1e-9) return TP3_RP_GRP_UVW;
    return TP3_RP_GRP_ABC;
}

/* ---- the way over all axes ----
 *
 * The way of a move is its length over all axes, one degree of A, B, C counting as `turn` units of length (one millimetre). What LinuxCNC's feed counts, X Y Z, else U V W, else A B C, goes only a share of that way.
 * So a piece has the feed word F / share, and its R bounds the rates of that group against the share: a speed of at most word x scale / R keeps the group within F x scale, all along the piece. Where nothing but X Y Z
 * (or U V W) moves the share is 1: the word is F and R the bound above, bit for bit. */
#define TP3_RP_SHARE 1e-6               /* a group that stands at both ends of a blend counts with this much, R says the rest */
#define TP3_RP_FREE 1e9                 /* the factor of the velocity slider where it counts nothing */

/* the rate of the group grp, the larger one at the two ends of a piece; a, b: the rates of the nine axes there */
static inline double tp3_rprime_share(const double *a, const double *b, int grp, double turn)
{
    static const int ax0[3] = { 0, 6, 3 };
    double na = 0.0, nb = 0.0;
    int i, others = 0;
    for (i = 0; i < TP3_RP_NAX; i++) {
        if (i >= ax0[grp] && i < ax0[grp] + 3) {
            na += a[i] * a[i];
            nb += b[i] * b[i];
        } else {
            others |= a[i] != 0.0 || b[i] != 0.0;
        }
    }
    return others ? sqrt(fmax(na, nb)) : grp == TP3_RP_GRP_ABC ? 1.0 / turn : 1.0;
}

/* The feed of the program on a move, for the group its F counts. What LinuxCNC hands over (vel) is F cut down to the speed at which the first axis of the move is at its limit. Where that is a turning axis, vel can be a thousandth of F
 * or less: true along this move, and wrong for every piece that goes on to the next one. So across moves only F itself counts, here f (tp3_seg.h, fword, in the unit of the machine). HUGE_VAL = the move says nothing about the feed
 * beside it: in G93 F is a time for each move, and a rapid has none */
static inline double tp3_rprime_feed(double vel, double f)
{
    return f == 0.0 ? vel : f > 0.0 ? fmax(vel, f) : HUGE_VAL;
}

/* The length of a line over all axes for each unit of the length its feed counts (group grp): so much faster its speed along the way is than what LinuxCNC hands over. d9: from start to end as programmed, not as planned: behind an arc
 * the start is moved by a hair, and that can be as much as all of X Y Z that a turning axis has beside it. 1 where nothing but X Y Z moves */
static inline double tp3_rprime_way(const double *d9, int grp, double turn)
{
    const double n[3] = { d9[0] * d9[0] + d9[1] * d9[1] + d9[2] * d9[2], d9[6] * d9[6] + d9[7] * d9[7] + d9[8] * d9[8], d9[3] * d9[3] + d9[4] * d9[4] + d9[5] * d9[5] };
    return sqrt((n[0] + n[1] + turn * turn * n[2]) / n[grp]);
}

/* What X Y Z go together on an arc for each unit of its way L. Its words have no rates for them: planner and checker take this one, from the same published words */
static inline double tp3_rprime_arc_rate(double angle, double radius, double spiral, double hx, double hy, double hz, double L)
{
    const double arc = angle * (radius + 0.5 * spiral);
    return sqrt(arc * arc + hx * hx + hy * hy + hz * hz) / L;
}

typedef struct {
    double word;                        /* the feed word of the piece */
    double R;                           /* its bound, 1 on a line or an arc */
    double slide;                       /* the slider counts X Y Z, else U V W, and no turn alone: its value times this is the limit of the speed along the way */
} tp3_rp_caps;

/* what the planner and its generator keep beside a row, in their own process only: the bound of its piece and the factor of the slider */
typedef struct { double R, slide; } tp3_rp_row;
static inline double tp3_rp_bound(const tp3_rp_row *b, int k) { return b ? b[k].R : 1.0; }
static inline double tp3_rp_slider(const tp3_rp_row *b, int k, double vl) { return b ? vl * b[k].slide : vl; }     /* 0 = no limit, and stays it */

/* A blend with its coefficients c, or (c = 0) a line or an arc with the rates g. Two rules make its feed word. Along the way: top, the lowest speed that one of its moves asks for along its own way. And what the program's F counts
 * is never faster than F: F[grp] = the lowest one of the moves under it for the group grp (tp3_rprime_feed), HUGE_VAL = none. turn: 1 for a synchronized piece, its way is the length LinuxCNC counts, degrees where nothing but
 * A B C moves */
static inline int tp3_rprime_caps(const double (*c)[TP3_RP_NAX], int deg, double H, const double *g, const double *F, double turn, double top, tp3_rp_caps *o)
{
    double a[TP3_RP_NAX], b[TP3_RP_NAX], s[3], w[3] = { HUGE_VAL, HUGE_VAL, HUGE_VAL }, r[3] = { 1.0, 1.0, 1.0 };
    int i, k, rc, sl;
    for (i = 0; i < TP3_RP_NAX; i++) {
        a[i] = c ? c[1][i] / H : g[i];
        b[i] = c ? 0.0 : g[i];
        for (k = 1; c && k <= deg; k++) b[i] += k * c[k][i] / H;
    }
    for (k = 0; k < 3; k++) s[k] = tp3_rprime_share(a, b, k, turn);
    sl = s[TP3_RP_GRP_XYZ] > 1e-9 ? TP3_RP_GRP_XYZ : s[TP3_RP_GRP_UVW] > 1e-9 ? TP3_RP_GRP_UVW : -1;     /* what the slider counts */
    o->word = top;
    for (k = 0; k < 3; k++) {
        if (!(F[k] < HUGE_VAL) && k != sl) continue;
        if (c) s[k] = fmax(s[k], TP3_RP_SHARE);
        rc = c ? tp3_rprime_bound_deg(c, deg, s[k] == 1.0 ? H : nextafter(H * s[k], 0.0), k, &r[k]) : TP3_RP_OK;
        if (rc != TP3_RP_OK) return rc;
        if (F[k] < HUGE_VAL) w[k] = s[k] == 1.0 ? F[k] : nextafter(F[k] / s[k], 0.0);
        o->word = fmin(o->word, w[k]);
    }
    o->R = 1.0;
    for (k = 0; k < 3; k++)
        if (F[k] < HUGE_VAL) o->R = fmax(o->R, w[k] == o->word ? r[k] : tp3_rp_ru(r[k] * tp3_rp_ru(o->word / w[k])));
    o->slide = sl < 0 ? TP3_RP_FREE : s[sl] == 1.0 && r[sl] == 1.0 ? 1.0 : nextafter(1.0 / (s[sl] * r[sl]), 0.0);
    return isfinite(o->word) && isfinite(o->R) && isfinite(o->slide) ? TP3_RP_OK : TP3_RP_NOT_FINITE;
}

/* ---- exact comparison of the real product R * v with C ---- */

/* a positive finite word x = m * 2^(e - 53) with the integer m in [2^52, 2^53): exact for normals and subnormals */
static inline void tp3_rp_decode(double x, uint64_t *m, int *e)
{
    int ex;
    double f = frexp(x, &ex);                                   /* x = f * 2^ex, f in [0.5, 1) */
    *m = (uint64_t)ldexp(f, 53);                                /* f has at most 53 significant bits: exact */
    *e = ex;
}

static inline int tp3_rp_hb128(tp3_rp_u128 x)             /* index of the leading bit, x != 0 */
{
    uint64_t hi = (uint64_t)(x >> 64);
    return hi ? 127 - __builtin_clzll(hi) : 63 - __builtin_clzll((uint64_t)x);
}

/* 1 iff R * v <= C as real numbers. Finite non-negative words only (R, v, C); anything else returns 0 (fail closed) */
static inline int tp3_exact_product_le(double R, double v, double C)
{
    uint64_t mR, mv, mC;
    int eR, ev, eC, hb, EP, EC;
    tp3_rp_u128 P, Pn, Cn;
    if (!isfinite(R) || !isfinite(v) || !isfinite(C) || R < 0.0 || v < 0.0 || C < 0.0) return 0;
    if (R == 0.0 || v == 0.0) return 1;                         /* the product is 0 <= C */
    if (C == 0.0) return 0;                                     /* a positive product against a zero cap */
    tp3_rp_decode(R, &mR, &eR);
    tp3_rp_decode(v, &mv, &ev);
    tp3_rp_decode(C, &mC, &eC);
    P = (tp3_rp_u128)mR * mv;                             /* 2^104 <= P < 2^106 */
    hb = tp3_rp_hb128(P);
    EP = (eR - 53) + (ev - 53) + hb;                            /* exponent of the leading bit of the product */
    EC = (eC - 53) + 52;                                        /* .. and of the cap */
    if (EP != EC) return EP < EC;
    Pn = P << (127 - hb);
    Cn = (tp3_rp_u128)mC << 75;
    return Pn <= Cn;
}

/* RD(C / R): q = C / R (round to nearest); if the exact product R * q is above C the nearest word was the upper bracket, and ONE predecessor
 * is the lower one (never a second). -1.0 for an invalid input (C not finite or < 0, R not finite or < 1) */
static inline double tp3_rd_div(double C, double R)
{
    double q;
    if (!isfinite(C) || !isfinite(R) || C < 0.0 || R < 1.0) return -1.0;
    q = C / R;
    if (!tp3_exact_product_le(R, q, C)) q = nextafter(q, 0.0);
    return q;
}

/* the corrected cap of a folded feed: C = tp3_ovr_mul(F, scale) is folded FIRST (by the caller), then divided downward by the row's bound R (R <= 1.0 or none: C unchanged, bit for bit) */
static inline double tp3_rp_cap(double C, double R) { return R > 1.0 ? tp3_rd_div(C, R) : C; }

/* ----  (frozen Base v6 requirement V28-BUILD2-BASE.md:26): the EXACT PRODUCT decision "R |v(t)| <= C on [t0, t1]" ----
 *
 * v(t) = v + a t + j t^2 / 2 is the real polynomial of the binary64 words v, a, j; R is the blend's bound R_up and C the published (folded) feed cap, both binary64
 * words. The decision is the real inequality R |v(t)| <= C itself: C / R is NOT rounded to a binary64 quotient here (the producer keeps Q = RD(C / R), so its speed lands at
 * or below C / R by construction; the checker accepts every real polynomial whose exact product stays within C, including values BETWEEN two adjacent words of Q).
 * The extrema of v on [t0, t1] are at the two ends and, for j != 0, at the vertex t* = -a / j when t0 < t* < t1. Every test is the SIGN of a short integer-coefficient
 * polynomial in the words, evaluated exactly in a fixed-width two's-complement integer (every term is a product of at most four 53-bit significands times a power of two):
 *   end:     R (2v + 2 a t + j t^2) - 2C <= 0   and   R (2v + 2 a t + j t^2) + 2C >= 0                    (t = t0, t1; per term <= 4 x 53 = 212 bits)
 *   vertex:  j < 0 (a maximum):  2 j (R v - C) - R a^2 >= 0     j > 0 (a minimum):  2 j (R v + C) - R a^2 >= 0     (per term <= 3 x 53 = 159 bits)
 *   inside:  t0 < -a / j < t1  <=>  sgn(-a - j t0) sgn(j) > 0  and  sgn(j t1 + a) sgn(j) > 0                  (no R, no C)
 * Size: the accumulator holds TP3_RP_NL x 64 = 2560 bits; the lowest bit of the sum is the lowest exponent of any term, a term may sit at most 64 (NL - 6) = 2176 bits above it,
 * its magnitude is at most 212 bits, and a sum of at most 6 terms adds 3 bits: 2176 + 212 + 3 = 2391 < 2559 (the sign bit), so the sum can never wrap. A pair of terms whose
 * exponents are further apart returns -2 (unprovable) and the decision is -1: never accepted.
 * Returns 1 = holds, 0 = a violation, -1 = unprovable or an invalid word (fail closed). */
#define TP3_RP_NL 40                                            /* 40 x 64 = 2560 bits */
#define TP3_RP_SPAN (64 * (TP3_RP_NL - 6))                      /* the largest accepted exponent span between two terms: 2176 bits */
typedef struct { uint64_t w[TP3_RP_NL]; } tp3_rp_big;
typedef struct { double f[4]; int nf; int neg; int ex; } tp3_rp_term;   /* the value (-1)^neg f0 .. f(nf-1) 2^ex, nf factors (1 .. 4) */

/* the exact sign (-1, 0, 1) of the sum of n <= 6 terms, or -2 when the terms do not fit; -1 stands for a negative sum */
static inline int tp3_rp_sum_sign(const tp3_rp_term *t, int n)
{
    uint64_t mag[6][4];
    int sh[6], neg[6], i, k, l, emin = 0x7fffffff, live = 0;
    tp3_rp_big B;
    if (n < 0 || n > 6) return -2;
    for (i = 0; i < n; i++) {
        uint64_t m[4] = { 1u, 1u, 1u, 1u }, acc[4];
        int e = t[i].ex, zero = 0, sg = t[i].neg;
        if (t[i].nf < 1 || t[i].nf > 4) return -2;
        for (k = 0; k < t[i].nf; k++) {
            double x = fabs(t[i].f[k]);
            int ex;
            if (!isfinite(x)) return -2;
            if (x == 0.0) { zero = 1; break; }
            tp3_rp_decode(x, &m[k], &ex);
            e += ex - 53;
            if (t[i].f[k] < 0.0) sg ^= 1;
        }
        if (zero) continue;
        acc[0] = m[0]; acc[1] = acc[2] = acc[3] = 0u;           /* the magnitude m0 m1 m2 m3: at most 4 x 53 = 212 bits in 4 limbs */
        for (k = 1; k < t[i].nf; k++) {
            tp3_rp_u128 carry = 0;
            for (l = 0; l < 4; l++) {
                tp3_rp_u128 x = (tp3_rp_u128)acc[l] * m[k] + carry;
                acc[l] = (uint64_t)x; carry = x >> 64;
            }
            if (carry) return -2;                               /* cannot happen (at most 212 bits); fail closed */
        }
        for (l = 0; l < 4; l++) mag[live][l] = acc[l];
        neg[live] = sg;
        sh[live] = e;                                           /* the exponent of the lowest bit of this magnitude */
        if (e < emin) emin = e;
        live++;
    }
    if (live == 0) return 0;
    memset(&B, 0, sizeof B);
    for (i = 0; i < live; i++) {
        int s = sh[i] - emin, limb = s / 64, bit = s % 64;
        uint64_t sm[TP3_RP_NL];
        unsigned carry = 0;
        if (s < 0 || s > TP3_RP_SPAN) return -2;
        memset(sm, 0, sizeof sm);
        for (k = 0; k < 4; k++) {
            sm[limb + k] |= mag[i][k] << bit;
            if (bit) sm[limb + k + 1] |= mag[i][k] >> (64 - bit);
        }
        if (neg[i]) {                                           /* B -= sm: add the two's complement */
            for (k = 0; k < TP3_RP_NL; k++) {
                uint64_t x = ~sm[k], y = B.w[k] + x, c1 = y < x;
                uint64_t z = y + (k == 0 ? 1u : 0u), c2 = z < y;
                uint64_t r = z + carry, c3 = r < z;
                B.w[k] = r; carry = (unsigned)(c1 | c2 | c3);
            }
        } else {
            for (k = 0; k < TP3_RP_NL; k++) {
                uint64_t y = B.w[k] + sm[k], c1 = y < sm[k];
                uint64_t r = y + carry, c2 = r < y;
                B.w[k] = r; carry = (unsigned)(c1 | c2);
            }
        }
    }
    if (B.w[TP3_RP_NL - 1] >> 63) return -1;
    for (i = 0; i < TP3_RP_NL; i++) if (B.w[i]) return 1;
    return 0;
}

/* the helper of the tests below: sign of R (2v + 2 a t + j t^2) + w 2 C, w = -1 (upper test) or +1 (lower test) */
static inline int tp3_rp_endsign(double R, double C, double v, double a, double j, double t, int plus)
{
    tp3_rp_term T[4];
    T[0].f[0] = R; T[0].f[1] = v; T[0].nf = 2; T[0].neg = 0; T[0].ex = 1;
    T[1].f[0] = R; T[1].f[1] = a; T[1].f[2] = t; T[1].nf = 3; T[1].neg = 0; T[1].ex = 1;
    T[2].f[0] = R; T[2].f[1] = j; T[2].f[2] = t; T[2].f[3] = t; T[2].nf = 4; T[2].neg = 0; T[2].ex = 0;
    T[3].f[0] = C; T[3].nf = 1; T[3].neg = !plus; T[3].ex = 1;
    return tp3_rp_sum_sign(T, 4);
}

static inline int tp3_rp_speed_le(double R, double C, double v, double a, double j, double t0, double t1)
{
    int s;
    if (!isfinite(R) || !isfinite(C) || !isfinite(v) || !isfinite(a) || !isfinite(j) || !isfinite(t0) || !isfinite(t1) || R < 0.0 || C < 0.0 || t0 < 0.0 || t1 < t0) return -1;
    s = tp3_rp_endsign(R, C, v, a, j, t0, 0); if (s == -2) return -1; if (s > 0) return 0;
    s = tp3_rp_endsign(R, C, v, a, j, t0, 1); if (s == -2) return -1; if (s < 0) return 0;
    s = tp3_rp_endsign(R, C, v, a, j, t1, 0); if (s == -2) return -1; if (s > 0) return 0;
    s = tp3_rp_endsign(R, C, v, a, j, t1, 1); if (s == -2) return -1; if (s < 0) return 0;
    if (j != 0.0) {
        tp3_rp_term A[2], B2[2], V[3];
        int sj = j > 0.0 ? 1 : -1, g0, g1;
        A[0].f[0] = a; A[0].nf = 1; A[0].neg = 1; A[0].ex = 0;                         /* -a - j t0 */
        A[1].f[0] = j; A[1].f[1] = t0; A[1].nf = 2; A[1].neg = 1; A[1].ex = 0;
        g0 = tp3_rp_sum_sign(A, 2);
        B2[0].f[0] = j; B2[0].f[1] = t1; B2[0].nf = 2; B2[0].neg = 0; B2[0].ex = 0;    /* j t1 + a */
        B2[1].f[0] = a; B2[1].nf = 1; B2[1].neg = 0; B2[1].ex = 0;
        g1 = tp3_rp_sum_sign(B2, 2);
        if (g0 == -2 || g1 == -2) return -1;
        if (g0 * sj > 0 && g1 * sj > 0) {                                              /* the vertex is strictly inside the window */
            V[0].f[0] = R; V[0].f[1] = j; V[0].f[2] = v; V[0].nf = 3; V[0].neg = 0; V[0].ex = 1;           /* 2 R j v */
            V[1].f[0] = j; V[1].f[1] = C; V[1].nf = 2; V[1].neg = j < 0.0; V[1].ex = 1;                    /* j > 0: + 2 j C (minimum >= -C); j < 0: - 2 j C (maximum <= C) */
            V[2].f[0] = R; V[2].f[1] = a; V[2].f[2] = a; V[2].nf = 3; V[2].neg = 1; V[2].ex = 0;           /* - R a^2 */
            s = tp3_rp_sum_sign(V, 3);
            if (s == -2) return -1;
            if (s < 0) return 0;
        }
    }
    return 1;
}

#endif /* TP3_RPRIME_H */
