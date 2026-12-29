/********************************************************************
* Description: tp3_blend.c
*   Corner blends of the TP3 planner process (userspace).
*
*   Ported from Luca Toniolo's tpnext (grandixximo/linuxcnc tpnext-ma @
*   7e141aae4d, src/emc/tpnext/tpn_plan.c: blendBuild, blendDevAt,
*   blendDeviation, blendParts, partLimits, sideTime, cornerTime and
*   joinMoves). Left out: the joint channels (identity kinematics only
*   for now), the reachable test and the start-ahead-of-the-controller
*   cap, which TP3 does not need because a blend is only ever appended
*   beyond the published horizon, where the governor can meet any limit.
*
*   The deviation check was Luca's: sampled, then refined around the worst
*   sample, against 0.98 of the tolerance. That is a search, not a bound; tp3_join
*   now accepts on the certified upper bound blendDeviationCert (H6, W36) and
*   keeps the sampled estimate for guidance and as a diagnostic.
*   Changed: the corner time is judged on the regions as published and
*   follows the speed through them with their own acceleration and jerk
*   (Luca's estimate takes every part at its cap, which picks slow blends
*   through cusps); the limits of the blend taken always come from its own
*   coefficients (Luca scales the first candidate's bounds between two
*   lines, which is exact geometry but lets rounding noise of a small
*   blend exceed the limits by ~3e-5; test_blend).
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#include <rtapi_math.h>
#include <string.h>
#include <float.h>
#include "tp3_blend.h"
#include "tp3_ovr.h"                    /* the exact downward cap of feed x override */
#include "motion_types.h"
#include "../tp/tc_types.h"

/* fraction of the blend tolerance the blend may use */
#define TPN_TOL_SCALE 0.98
#define TPN_DEV_SAMPLES 16
#define TPN_DEV_REFINE 14
/* blend sizes tried between two rapids, each half the one before, down
 * to TPN_SIZE_TRIES halvings (1e-6 mm at the least); P2: no lower bound from the servo period, so the decision is the same at every period */
#define TPN_SIZE_TRIES 6
/* the corner time estimate brakes with this fraction of the limits */
#define TPN_BRAKE_SCALE 0.97
/* smallest half length the shrinking to the requested speed goes to (TP3) */
#define TP3_BLEND_HMIN 1e-4
/* what a blend leaves of the move before it, at least (TP3) */
#define TP3_BLEND_REST_REL 1e-3
#define TP3_BLEND_REST_ABS 1e-8
static double speedFactor(tp3_bctx const *cx)
{
    return fmax(cx->max_feed_scale, 1.0);
}

/* The blend between two lines whose length is kap half lengths (q5f, q7f): r(u) = V + h [g(u) t1 - g(1 - u) t0], u = sigma / (kap h), g(0) = 0, g(1) = 1, g'(1) = kap, every other end derivative 0 up to the second (degree 5) or third (degree 7).
 * The factors are exact in binary for kap 2, 2.25 and 2.5; + 0.0 leaves no -0.0 in a row */
static void blendLines(tpn_blend *b, int deg, double kap, double h, tpn_vec const *p0, tpn_vec const *t0, tpn_vec const *t1)
{
    double const f7[4][2] = { { 35.0 - 20.0 * kap, 35.0 - 15.0 * kap }, { 45.0 * kap - 84.0, 39.0 * kap - 84.0 }, { 70.0 - 36.0 * kap, 70.0 - 34.0 * kap }, { 10.0 * kap - 20.0, 10.0 * kap - 20.0 } };
    double const f5[3][2] = { { 10.0 - 6.0 * kap, 10.0 - 4.0 * kap }, { 8.0 * kap - 15.0, 7.0 * kap - 15.0 }, { 6.0 - 3.0 * kap, 6.0 - 3.0 * kap } };
    double const (*f)[2] = deg == 7 ? f7 : f5;
    int const k0 = deg == 7 ? 4 : 3;
    int i, k;
    b->H = kap * h;
    for (i = 0; i < TPN_NAX; i++) {
        b->c[0][i] = p0->v[i];
        b->c[1][i] = b->H * t0->v[i];
        for (k = 2; k < (int)(sizeof b->c / sizeof b->c[0]); k++) {
            b->c[k][i] = k < k0 || k > deg ? 0.0 : f[k - k0][0] * h * t0->v[i] + f[k - k0][1] * h * t1->v[i] + 0.0;
        }
    }
}

static void blendBuild(tp3_bmove const *prev, tp3_bmove const *sg, double h, int deg, double kap, tpn_blend *b)
{
    tpn_vec p0, d0, dd0, p1, d1, dd1;
    if (kap != 2.0) {
        tpnGeomEval(&prev->geom, prev->geom.L - h, &p0, 0, 0);
        blendLines(b, deg, kap, h, &p0, &prev->geom.g, &sg->geom.g);
        return;
    }
    if (deg == 7) {                             /* two lines: their rates are the end tangents */
        tpnGeomEval(&prev->geom, prev->geom.L - h, &p0, 0, 0);
        tpnBlendInit7(b, h, &p0, &prev->geom.g, &sg->geom.g);
        return;
    }
    tpnGeomEval(&prev->geom, prev->geom.L - h, &p0, &d0, &dd0);
    tpnGeomEval(&sg->geom, h, &p1, &d1, &dd1);
    tpnBlendInit(b, 2.0 * h, &p0, &d0, &dd0, &p1, &d1, &dd1);
}

/* Distance of the blend point at sigma from the path. Once the distance
 * to the nearer move is no more than floor, the other one cannot lift
 * the result above floor, and is skipped. */
static double blendDevAt(tp3_bmove const *prev, tp3_bmove const *sg, tpn_blend const *b,
        double sigma, tpn_vec const *w, double floor)
{
    tpn_vec p;
    tpnBlendEval(b, sigma, &p, 0);
    int first_prev = sigma < 0.5 * b->H;
    double d = tpnGeomDist(first_prev ? &prev->geom : &sg->geom, &p, w);
    if (d <= floor) {
        return d;
    }
    return fmin(d, tpnGeomDist(first_prev ? &sg->geom : &prev->geom, &p, w));
}

/* Largest distance of the blend from the programmed path, the linear
 * axes in units of G64 P and the angular ones in units of G64 E, so a
 * value up to 1 keeps every blend point within P and E of one point of
 * the path. Sampled, then refined around the worst sample. */
static double blendDeviation(tp3_bmove const *prev, tp3_bmove const *sg, tpn_blend const *b,
        tpn_vec const *w)
{
    double dev = 0.0, h = b->H / TPN_DEV_SAMPLES;
    int k, kmax = 1;
    for (k = 1; k < TPN_DEV_SAMPLES; k++) {
        double d = blendDevAt(prev, sg, b, h * k, w, dev);
        if (d > dev) {
            dev = d;
            kmax = k;
        }
    }
    /* golden section, one new point per step */
    double const g = 0.6180339887498949;
    double lo = h * (kmax - 1), hi = h * (kmax + 1);
    double m1 = hi - g * (hi - lo), m2 = lo + g * (hi - lo);
    double d1 = blendDevAt(prev, sg, b, m1, w, -1.0);
    double d2 = blendDevAt(prev, sg, b, m2, w, -1.0);
    for (k = 0; k < TPN_DEV_REFINE; k++) {
        if (d1 > d2) {
            hi = m2;
            m2 = m1;
            d2 = d1;
            m1 = hi - g * (hi - lo);
            d1 = blendDevAt(prev, sg, b, m1, w, -1.0);
        } else {
            lo = m1;
            m1 = m2;
            d1 = d2;
            m2 = lo + g * (hi - lo);
            d2 = blendDevAt(prev, sg, b, m2, w, -1.0);
        }
    }
    return fmax(dev, fmax(d1, d2));
}

/* ------------------------------------------------------------------------------------------------------------
 * H6 (W36): a certified UPPER bound of the blend deviation.
 *
 * blendDeviation above is a sampled maximum: it can understate. This section bounds
 *      D(sigma) = min over the two moves of the weighted 9-axis distance of B(sigma) to the move
 * from above, for every sigma in [0, H], by an explicit choice of the path point ("correspondence"): any point
 * Gamma(u), u in [0, L] of a move gives D(sigma) <= |B(sigma) - Gamma(u)|_w, so the smallest bound over the
 * candidates that are valid on an interval I of sigma is valid on I. B and the moves' data (doubles) are taken
 * as EXACT numbers; every quantity computed from them carries an a-priori outward rounding bound
 * (u = 2^-53, Higham gamma_n). The interval ends are exact doubles (multiples of 2^-50 in tau = sigma / H).
 *   line   u(sigma) = clamp(T(sigma), 0, L), T the weighted projection, a quintic with the double coefficients T_j
 *          (used as DEFINED, so its own rounding is irrelevant). e = B - p0 - g T is a quintic per axis,
 *          |e_k| <= max_j |Bernstein_kj| on I; the clamp adds |g|_w times the largest overshoot of the Bernstein
 *          hull of T outside [0, L]. u = 0 and u = L (the end points) are always valid candidates.
 *   arc    (a) u(sigma) linear on I between witnesses u_a, u_b in [0, L] (nearest parameters at the interval
 *          ends): e_k = lerp of the end values + r_k, |r_k| <= (1/8) (max_j |20 D2 Bernstein_kj(B)| +
 *          (u_b-u_a)^2 sup|Gamma_k''|) [Dsigma^2 cancels: B'' Dsigma^2 = d2B/ds2 in the local s in [0,1]].
 *          (b) with rotary / UVW axes that move along the arc: u = T(sigma) as for lines from those axes (their
 *          error polynomial is exact, no remainder), the xyz axes by the end values plus the remainder
 *          (1/8) (max|20 D2 B| + sup|Gamma''| (u' Dsigma)^2 + sup|Gamma'| (u'' Dsigma^2)).
 * The interval is split where a projection parameter crosses 0 or L (else in the middle) until every bound is
 * <= 1. Not certified (depth TP3_CERT_DEPTH or TP3_CERT_MAXIV intervals reached, or a real point beyond the
 * tolerance) means reject: the caller shrinks the blend or stops. */
#define TP3_U 1.1102230246251565e-16
#define TP3_CERT_DEPTH 12
#define TP3_CERT_MAXIV 256

tp3_cert_stats_t tp3_cert_stats;

static double gam(int n)
{
    return n * TP3_U / (1.0 - n * TP3_U);
}

typedef struct {
    double B[TPN_NAX][6], eB[TPN_NAX];          /* Bernstein form of the blend on the interval, abs error per axis */
    double E[2][TPN_NAX][6], eE[2][TPN_NAX];    /* projection candidate: B - p0 - g T on the linearly moving axes */
    double T[2][6], eT[2];                      /* projection candidate: the parameter T(sigma) */
} civ;

/* A move that is closed or wound several times passes the same point at several parameters; each end of an interval
 * keeps every witness (up to TP3_CERT_NW, those within 1.5 tolerances) and the bound takes the best pair */
#define TP3_CERT_NW 8
typedef struct {
    double tau;
    tpn_vec P, errP;
    int nw[2];
    double u[2][TP3_CERT_NW];
    tpn_vec e[2][TP3_CERT_NW], err[2][TP3_CERT_NW];   /* arc, linear witnesses: B - Gamma(u) and its error bound */
    tpn_vec ep[2], errp[2];                     /* arc, projection candidate: B - Gamma(T(tau)) (xyz) and its error */
    double d;                                   /* actual distance (tpnGeomDist) */
} cend;

typedef struct {
    tp3_bmove const *mv[2];
    tpn_blend const *bl;
    tpn_vec w;
    int line[2], proj[2];
    double Tpow[2][6], eTh[2];                  /* power coefficients of T, Horner bound of its evaluation */
    double lip[2];                              /* |Gamma'|_w over all axes, rounded up: Lipschitz constant of u -> Gamma */
    tpn_vec dG[2], G0[2], G1[2];                /* arcs: eval error, sup |Gamma'|, sup |Gamma''| per axis, u in [0, L] */
    /* the same for the projection candidate, whose u = T(sigma) may lie anywhere in [-L/2, 3L/2] (arcBoundProj
     * returns BIG beyond that), i.e. phi = k u in [-angle/2, 1.5 angle]: the radius r(phi) = R + spiral phi / angle is
     * linear in phi, so its extremes over that range are at its ends, rext = max(|R - spiral/2|, |R + 1.5 spiral|) >=
     * rmax */
    tpn_vec dGx[2], G0x[2], G1x[2];
    double lipx[2];
    int nev, fail, rej;
    double umax, ufail, dseen;
} cctx;

static void certArcPoint(tpn_geom const *g, double u, tpn_vec *p, tpn_vec *d1, tpn_vec *d2)
{
    /* the formula of tpnGeomEval for an arc without its u >= L shortcut */
    int i;
    double k = g->angle / g->L, phi = k * u, cs = cos(phi), sn = sin(phi), R = g->radius;
    double r = R + g->spiral * phi / g->angle, rp = g->spiral / g->angle;
    double const rt[3] = {g->rTan.x, g->rTan.y, g->rTan.z};
    double const rq[3] = {g->rPerp.x, g->rPerp.y, g->rPerp.z};
    double const rh[3] = {g->rHelix.x, g->rHelix.y, g->rHelix.z};
    double const ce[3] = {g->center.x, g->center.y, g->center.z};
    for (i = 0; i < 3; i++) {
        double dir = (rt[i] * cs + rq[i] * sn) / R, dirp = (-rt[i] * sn + rq[i] * cs) / R;
        if (p) {
            p->v[i] = ce[i] + r * dir + rh[i] * phi / g->angle;
        }
        if (d1) {
            d1->v[i] = k * (rp * dir + r * dirp + rh[i] / g->angle);
        }
        if (d2) {
            d2->v[i] = k * k * (2.0 * rp * dirp - r * dir);
        }
    }
    for (i = 3; i < TPN_NAX; i++) {
        if (p) {
            p->v[i] = g->p0.v[i] + g->g.v[i] * u;
        }
        if (d1) {
            d1->v[i] = g->g.v[i];
        }
        if (d2) {
            d2->v[i] = 0.0;
        }
    }
}

static double certArcDist2(tpn_geom const *g, double u, tpn_vec const *q, tpn_vec const *w)
{
    tpn_vec p;
    double s = 0.0;
    int i;
    certArcPoint(g, u, &p, 0, 0);
    for (i = 0; i < TPN_NAX; i++) {
        double e = (p.v[i] - q->v[i]) * w->v[i];
        s += e * e;
    }
    return s;
}

static double arcNewton(tpn_geom const *g, tpn_vec const *q, tpn_vec const *w, double u)
{
    tpn_vec p, d1, d2;
    int k, i;
    for (k = 0; k < 12; k++) {
        double f1 = 0.0, f2 = 0.0;
        certArcPoint(g, u, &p, &d1, &d2);
        for (i = 0; i < TPN_NAX; i++) {
            double w2 = w->v[i] * w->v[i], e = p.v[i] - q->v[i];
            f1 += w2 * e * d1.v[i];
            f2 += w2 * (d1.v[i] * d1.v[i] + e * d2.v[i]);
        }
        if (!(f2 > TPN_TINY)) {
            break;
        }
        double un = fmin(g->L, fmax(0.0, u - f1 / f2));
        if (fabs(un - u) < 1e-15 * g->L) {
            u = un;
            break;
        }
        u = un;
    }
    return u;
}

/* parameters in [0, L] of the arc near local minima of the distance to q (any values in range are valid witnesses),
 * the nearest first, at most nmax.
 * Candidate buffer: TP3_CERT_NC entries in three groups, every write guarded by the array size:
 *   2 end points (u = 0, u = L), always;
 *   TP3_CERT_NSEED = 9 seeds of the moving rotary / UVW axes (only when such an axis moves), reserved;
 *   the turn candidates, at most TP3_CERT_NC - 2 - TP3_CERT_NSEED, one per passage of q's angle, phi_j = phi0 + 2 pi j.
 * Rule when a helix has more turns than that: the turns nearest BOTH ends are seeded first, the lowest ceil(nt / 2)
 * indices (j = 0.., next to u = 0) and the highest floor(nt / 2) (j = nt - 1.., next to u = L, where the blend of the
 * previous move attaches); the middle turns are the ones dropped. The nearest, distinct parameters are then selected;
 * candidates whose distances agree within TP3_CERT_TIE (weighted units, 1 = the tolerance; a circle passes q at every
 * turn, all equally near) are ordered by their distance in u from uref, the end of the move where the blend attaches
 * (L for the move before the blend, 0 for the one after), so that with more turns than witness slots the kept ones
 * are the turns next to the blend and both ends of an interval keep the same turns. */
#define TP3_CERT_TIE 1e-6
#define TP3_CERT_NC 64
#define TP3_CERT_NSEED 9
static int arcWitnesses(tpn_geom const *g, tpn_vec const *q, tpn_vec const *w, double uref, double *ou, int nmax)
{
    double const rt[3] = {g->rTan.x, g->rTan.y, g->rTan.z};
    double const rq[3] = {g->rPerp.x, g->rPerp.y, g->rPerp.z};
    double const ce[3] = {g->center.x, g->center.y, g->center.z};
    double cu[TP3_CERT_NC], cd[TP3_CERT_NC];
    double x = 0.0, y = 0.0, phi0, ntd;
    int i, k, n = 0, m = 0, nt, head, tail, moving = 0;
    cu[n] = 0.0;
    cd[n++] = certArcDist2(g, 0.0, q, w);
    cu[n] = g->L;
    cd[n++] = certArcDist2(g, g->L, q, w);
    for (i = 3; i < TPN_NAX; i++) {
        if (g->g.v[i] != 0.0) {
            moving = 1;
        }
    }
    for (i = 0; i < 3; i++) {
        double dd = q->v[i] - ce[i];
        x += dd * rt[i];
        y += dd * rq[i];
    }
    phi0 = atan2(y, x);
    if (phi0 < 0.0) {
        phi0 += 2.0 * M_PI;
    }
    /* number of turn candidates phi0 + 2 pi j <= angle + pi; nt = 0 for a non-finite count */
    ntd = floor((g->angle + M_PI - phi0) / (2.0 * M_PI)) + 1.0;
    nt = ntd >= 1.0 && ntd < 1e9 ? (int)ntd : 0;
    {
        int room = TP3_CERT_NC - n - (moving ? TP3_CERT_NSEED : 0);   /* > 0 by the constants */
        head = nt <= room ? nt : (room + 1) / 2;
        tail = nt <= room ? 0 : room / 2;
    }
    for (i = 0; i < head + tail && n < TP3_CERT_NC; i++) {
        double j = i < head ? (double)i : (double)(nt - tail + (i - head));
        double u = arcNewton(g, q, w, fmin(g->L, (phi0 + 2.0 * M_PI * j) * g->L / g->angle));
        cu[n] = u;
        cd[n++] = certArcDist2(g, u, q, w);
    }
    if (moving) {
        for (k = 0; k <= 8 && n < TP3_CERT_NC; k++) {
            double u = arcNewton(g, q, w, g->L * k / 8.0);
            cu[n] = u;
            cd[n++] = certArcDist2(g, u, q, w);
        }
    }
    /* selection of the nearest, distinct parameters */
    while (m < nmax) {
        int best = -1;
        for (i = 0; i < n; i++) {
            int dup = 0;
            for (k = 0; k < m; k++) {
                if (fabs(cu[i] - ou[k]) <= 1e-9 * g->L) {
                    dup = 1;
                }
            }
            if (!dup && (best < 0 || sqrt(cd[i]) < sqrt(cd[best]) - TP3_CERT_TIE
                    || (sqrt(cd[i]) <= sqrt(cd[best]) + TP3_CERT_TIE && fabs(cu[i] - uref) < fabs(cu[best] - uref)))) {
                best = i;
            }
        }
        if (best < 0) {
            break;
        }
        ou[m++] = cu[best];
    }
    return m;
}

/* power -> Bernstein, degree 5; every coefficient carries at most gam(12) sum |c_j| (6 terms, at most 3 operations
 * each on a term, 5 additions) */
static void bern5(double const c[6], double bz[6])
{
    bz[0] = c[0];
    bz[1] = c[0] + c[1] / 5.0;
    bz[2] = c[0] + 2.0 * c[1] / 5.0 + c[2] / 10.0;
    bz[3] = c[0] + 3.0 * c[1] / 5.0 + 3.0 * c[2] / 10.0 + c[3] / 10.0;
    bz[4] = c[0] + 4.0 * c[1] / 5.0 + 6.0 * c[2] / 10.0 + 4.0 * c[3] / 10.0 + c[4] / 5.0;
    bz[5] = c[0] + c[1] + c[2] + c[3] + c[4] + c[5];
}

static double abssum6(double const c[6])
{
    double s = 0.0;
    int j;
    for (j = 0; j < 6; j++) {
        s += fabs(c[j]);
    }
    return s * (1.0 + 8.0 * TP3_U);
}

static double absmax6(double const c[6])
{
    double m = 0.0;
    int j;
    for (j = 0; j < 6; j++) {
        m = fmax(m, fabs(c[j]));
    }
    return m;
}

/* de Casteljau at the rational parameter wr / den, wl = den - wr (integers below 2^51, exact doubles): each value is
 * (wl a + wr b) / den, four roundings of at most u each relative to max(|a|, |b|) (two products, a sum, a quotient);
 * at wl == wr it is 0.5 (a + b), one rounding of the sum. Five rounds of the triangle: the error bound of a
 * coefficient grows by 24 u M resp. 6 u M per split (M >= the largest computed coefficient), and the sub-polynomial
 * is that of the exact split point */
static void bsplit(double const in[6], double e, double wl, double wr, double den, double l[6], double r[6],
        double *el, double *er)
{
    double t[6];
    int i, lv, half = wl == wr;
    double add = (half ? 6.0 : 24.0) * TP3_U * absmax6(in) * (1.0 + 8.0 * TP3_U);
    for (i = 0; i < 6; i++) {
        t[i] = in[i];
    }
    l[0] = t[0];
    r[5] = t[5];
    for (lv = 1; lv < 6; lv++) {
        for (i = 0; i < 6 - lv; i++) {
            t[i] = half ? 0.5 * (t[i] + t[i + 1]) : (wl * t[i] + wr * t[i + 1]) / den;
        }
        l[lv] = t[0];
        r[5 - lv] = t[5 - lv];
    }
    *el = *er = e + add + 6.0 * TP3_U * e;
}

static void civSplit(cctx const *cx, civ const *p, double wl, double wr, double den, civ *l, civ *r)
{
    int k, m;
    for (k = 0; k < TPN_NAX; k++) {
        bsplit(p->B[k], p->eB[k], wl, wr, den, l->B[k], r->B[k], &l->eB[k], &r->eB[k]);
    }
    for (m = 0; m < 2; m++) {
        if (!cx->proj[m]) {
            continue;
        }
        for (k = cx->line[m] ? 0 : 3; k < TPN_NAX; k++) {
            bsplit(p->E[m][k], p->eE[m][k], wl, wr, den, l->E[m][k], r->E[m][k], &l->eE[m][k], &r->eE[m][k]);
        }
        bsplit(p->T[m], p->eT[m], wl, wr, den, l->T[m], r->T[m], &l->eT[m], &r->eT[m]);
    }
}

static double bval(double const b[6], double sp)
{
    double t[6];
    int i, lv;
    for (i = 0; i < 6; i++) {
        t[i] = b[i];
    }
    for (lv = 1; lv < 6; lv++) {
        for (i = 0; i < 6 - lv; i++) {
            t[i] = (1.0 - sp) * t[i] + sp * t[i + 1];
        }
    }
    return t[0];
}

/* Where to split an interval: where the projection parameter T of a move leaves [0, L] (its clamped projection is
 * exact on each side of that point; a split in the middle would leave the overshoot times |Gamma'|_w in the bound,
 * which at a rotary weight of 1e9 per degree is fatal). The point is only a heuristic, any s is a valid split point.
 * Returns its relative position in (0, 1), or -1 for the middle: a crossing within 1e-6 of an end of the interval
 * (the interval starts or ends at the crossing, up to the grid) is not split again. */
static double splitPoint(cctx const *cx, civ const *iv)
{
    int m;
    for (m = 0; m < 2; m++) {
        double c = m == 0 ? cx->mv[0]->geom.L : 0.0, f0, f1;
        if (!cx->proj[m]) {
            continue;
        }
        f0 = iv->T[m][0] - c;
        f1 = iv->T[m][5] - c;
        if (((f0 < 0.0 && f1 > 0.0) || (f0 > 0.0 && f1 < 0.0)) && fabs(f0) > 4.0 * iv->eT[m]
                && fabs(f1) > 4.0 * iv->eT[m]) {
            double lo = 0.0, hi = 1.0, sp;
            int it;
            for (it = 0; it < 60; it++) {
                double mid = 0.5 * (lo + hi), fm = bval(iv->T[m], mid) - c;
                if ((fm < 0.0) == (f0 < 0.0)) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            sp = 0.5 * (lo + hi);
            if (sp > 1e-6 && sp < 1.0 - 1e-6) {
                return sp;
            }
        }
    }
    return -1.0;
}

/* weighted norm of |a| + err, rounded outward (9 squares, 8 sums, a root, 2 more for the products) */
static double wnorm(tpn_vec const *w, tpn_vec const *a, tpn_vec const *err)
{
    double s = 0.0;
    int k;
    for (k = 0; k < TPN_NAX; k++) {
        double t = w->v[k] * (fabs(a->v[k]) + (err ? err->v[k] : 0.0));
        s += t * t;
    }
    return sqrt(s) * (1.0 + 32.0 * TP3_U);
}

/* per axis bound of |b - sub| over the interval from the Bernstein hull, axes k0.. (the others 0) */
static void famMax(double const b[TPN_NAX][6], double const *eb, double const *sub, int k0, tpn_vec *m)
{
    int k, j;
    for (k = 0; k < TPN_NAX; k++) {
        double mx = 0.0, mb = 0.0, s = sub ? fabs(sub[k]) : 0.0;
        if (k < k0) {
            m->v[k] = 0.0;
            continue;
        }
        for (j = 0; j < 6; j++) {
            mx = fmax(mx, fabs(b[k][j] - (sub ? sub[k] : 0.0)));
            mb = fmax(mb, fabs(b[k][j]));
        }
        m->v[k] = mx + eb[k] + 2.0 * TP3_U * (mb + s);
    }
}

static double famUpper(cctx const *cx, double const b[TPN_NAX][6], double const *eb, double const *sub)
{
    tpn_vec m;
    famMax(b, eb, sub, 0, &m);
    return wnorm(&cx->w, &m, 0);
}

/* largest overshoot of T over the interval outside [lo0, hi0] (zero where its hull lies inside) */
static double tOvershoot(civ const *iv, int m, double lo0, double hi0)
{
    double lo = iv->T[m][0], hi = iv->T[m][0];
    int j;
    for (j = 1; j < 6; j++) {
        lo = fmin(lo, iv->T[m][j]);
        hi = fmax(hi, iv->T[m][j]);
    }
    return fmax(0.0, fmax(hi + iv->eT[m] - hi0, lo0 - (lo - iv->eT[m])));
}

/* line, correspondence to the end points u = 0 and u = L (always valid) */
static double lineBoundEnds(cctx const *cx, int m, civ const *iv)
{
    tpn_geom const *g = &cx->mv[m]->geom;
    return fmin(famUpper(cx, iv->B, iv->eB, g->p0.v), famUpper(cx, iv->B, iv->eB, g->p1.v));
}

/* line, projection correspondence u = clamp(t, 0, L), t = T(sigma) (needs cx->proj[m]) */
static double lineBoundProj(cctx const *cx, int m, civ const *iv)
{
    tpn_geom const *g = &cx->mv[m]->geom;
    /* u = clamp(t, 0, L) is a valid correspondence everywhere: B - Gamma(clamp t) = e + g (t - clamp t), so the
     * bound is that of e plus |g|_w times the largest overshoot of t outside [0, L] over the interval (zero
     * where the hull of t lies inside; the rounding of a t that ends exactly at L or 0 is what it saves) */
    double ov = tOvershoot(iv, m, 0.0, g->L);
    return famUpper(cx, iv->E[m], iv->eE[m], 0) + cx->lip[m] * ov * (1.0 + 8.0 * TP3_U);
}

static double lineBound(cctx const *cx, int m, civ const *iv)
{
    double best = lineBoundEnds(cx, m, iv);
    if (cx->proj[m]) {
        best = fmin(best, lineBoundProj(cx, m, iv));
    }
    return best;
}

/* second derivative bound (times Dsigma^2) of the blend on the interval, per axis: min of the Bernstein form of the
 * interval and the power form of the whole blend (exact data, no subdivision error: the rounding noise of a rotary
 * axis that follows its line reads as ~1e-16 |angle| there, not amplified 80 times) */
static void blendD2(cctx const *cx, civ const *iv, double ta, double tb, tpn_vec *Mb)
{
    double dt2 = (tb - ta) * (tb - ta);
    int k, j;
    for (k = 0; k < TPN_NAX; k++) {
        double const *b = iv->B[k];
        double bm = absmax6(b), bern = 0.0, pw;
        double c2 = fabs(cx->bl->c[2][k]), c3 = fabs(cx->bl->c[3][k]), c4 = fabs(cx->bl->c[4][k]);
        double c5 = fabs(cx->bl->c[5][k]);
        for (j = 0; j < 4; j++) {
            bern = fmax(bern, fabs(20.0 * (b[j + 2] - 2.0 * b[j + 1] + b[j])));
        }
        bern = (bern + 20.0 * (4.0 * iv->eB[k] + 16.0 * TP3_U * bm)) * (1.0 + 8.0 * TP3_U);
        pw = dt2 * (2.0 * c2 + tb * (6.0 * c3 + tb * (12.0 * c4 + tb * 20.0 * c5))) * (1.0 + 32.0 * TP3_U);
        Mb->v[k] = fmin(bern, pw);
    }
}

/* arc, linear correspondence between the witnesses of the two ends */
static double arcBoundLin(cctx const *cx, int m, civ const *iv, cend const *ea, cend const *eb, double ta, double tb)
{
    double best = TPN_BIG, ua[TP3_CERT_NW] = {0.0}, ub[TP3_CERT_NW] = {0.0};
    tpn_vec Mb;
    int k, i, i2;
    for (i = 0; i < ea->nw[m]; i++) {
        ua[i] = wnorm(&cx->w, &ea->e[m][i], &ea->err[m][i]);
    }
    for (i = 0; i < eb->nw[m]; i++) {
        ub[i] = wnorm(&cx->w, &eb->e[m][i], &eb->err[m][i]);
    }
    blendD2(cx, iv, ta, tb, &Mb);
    for (i = 0; i < ea->nw[m]; i++) {
        for (i2 = 0; i2 < eb->nw[m]; i2++) {
            double du = eb->u[m][i2] - ea->u[m][i], du2 = du * du * (1.0 + 8.0 * TP3_U);
            tpn_vec rho;
            for (k = 0; k < TPN_NAX; k++) {
                rho.v[k] = 0.125 * (Mb.v[k] + du2 * cx->G1[m].v[k]) * (1.0 + 16.0 * TP3_U);
            }
            best = fmin(best, (fmax(ua[i], ub[i2]) + wnorm(&cx->w, &rho, 0)) * (1.0 + 8.0 * TP3_U));
        }
    }
    return best;
}

/* arc, projection correspondence u = T(sigma) chosen to match the linearly moving axes exactly: those axes carry the
 * exact error polynomial (no remainder), the xyz axes the interpolation of their end values plus the remainder
 * (1/8) [ Mb + sup|Gamma''| (u' Dsigma)^2 + sup|Gamma'| (u'' Dsigma^2) ] from e'' = B'' - Gamma'' u'^2 - Gamma' u'' */
static double arcBoundProjE(cctx const *cx, int m, civ const *iv, cend const *ea, cend const *eb, double ta, double tb)
{
    double const *T = iv->T[m], eT = iv->eT[m];
    double tm = absmax6(T), d1 = 0.0, d2 = 0.0, V, A;
    tpn_vec Mb, mk;
    int k, j;
    for (j = 0; j < 5; j++) {
        d1 = fmax(d1, fabs(5.0 * (T[j + 1] - T[j])));
    }
    for (j = 0; j < 4; j++) {
        d2 = fmax(d2, fabs(20.0 * (T[j + 2] - 2.0 * T[j + 1] + T[j])));
    }
    V = (d1 + 10.0 * eT + 20.0 * TP3_U * tm) * (1.0 + 8.0 * TP3_U);
    A = (d2 + 80.0 * eT + 320.0 * TP3_U * tm) * (1.0 + 8.0 * TP3_U);
    blendD2(cx, iv, ta, tb, &Mb);
    famMax(iv->E[m], iv->eE[m], 0, 3, &mk);
    for (k = 0; k < 3; k++) {
        double me = fmax(fabs(ea->ep[m].v[k]) + ea->errp[m].v[k], fabs(eb->ep[m].v[k]) + eb->errp[m].v[k]);
        double rem = 0.125 * (Mb.v[k] + cx->G1x[m].v[k] * V * V + cx->G0x[m].v[k] * A) * (1.0 + 32.0 * TP3_U);
        mk.v[k] = me + rem;
    }
    /* the formula of the arc is used for T beyond [0, L]: G0x, G1x, lipx and dGx are sized for T in [-L/2, 3L/2] */
    if (tOvershoot(iv, m, -0.5 * cx->mv[m]->geom.L, 1.5 * cx->mv[m]->geom.L) > 0.0) {
        return TPN_BIG;
    }
    return wnorm(&cx->w, &mk, 0);
}

/* the clamp u = clamp(T, 0, L): B - Gamma(clamp T) = (B - Gamma(T)) + (Gamma(T) - Gamma(clamp T)), the second part at
 * most lipx times the overshoot */
static double arcBoundProj(cctx const *cx, int m, civ const *iv, cend const *ea, cend const *eb, double ta, double tb)
{
    double e = arcBoundProjE(cx, m, iv, ea, eb, ta, tb), ov = tOvershoot(iv, m, 0.0, cx->mv[m]->geom.L);
    if (e >= TPN_BIG) {
        return TPN_BIG;
    }
    return (e + cx->lipx[m] * ov) * (1.0 + 8.0 * TP3_U);
}

static double arcBound(cctx const *cx, int m, civ const *iv, cend const *ea, cend const *eb, double ta, double tb)
{
    double best = arcBoundLin(cx, m, iv, ea, eb, ta, tb);
    if (cx->proj[m]) {
        best = fmin(best, arcBoundProj(cx, m, iv, ea, eb, ta, tb));
    }
    return best;
}

/* the blend at tau (exact dyadic), with the Horner bound gam(10) sum |c_j| */
static void blendAtTau(tpn_blend const *b, double tau, tpn_vec *p, tpn_vec *err)
{
    int k;
    for (k = 0; k < TPN_NAX; k++) {
        double c[6], s = 0.0;
        int j;
        for (j = 0; j < 6; j++) {
            c[j] = b->c[j][k];
            s += fabs(c[j]);
        }
        p->v[k] = c[0] + tau * (c[1] + tau * (c[2] + tau * (c[3] + tau * (c[4] + tau * c[5]))));
        err->v[k] = gam(10) * s * (1.0 + 8.0 * TP3_U);
    }
}

static void evalEnd(cctx *cx, double tau, cend *e)
{
    int m, k, i, n;
    e->tau = tau;
    blendAtTau(cx->bl, tau, &e->P, &e->errP);
    e->d = TPN_BIG;
    for (m = 0; m < 2; m++) {
        e->d = fmin(e->d, tpnGeomDist(&cx->mv[m]->geom, &e->P, &cx->w));
        e->nw[m] = 0;
        if (!cx->line[m]) {
            double wu[TP3_CERT_NW];
            n = arcWitnesses(&cx->mv[m]->geom, &e->P, &cx->w, m == 0 ? cx->mv[0]->geom.L : 0.0, wu, TP3_CERT_NW);
            for (i = 0; i < n; i++) {
                tpn_vec G;
                int j = e->nw[m];
                certArcPoint(&cx->mv[m]->geom, wu[i], &G, 0, 0);
                for (k = 0; k < TPN_NAX; k++) {
                    e->e[m][j].v[k] = e->P.v[k] - G.v[k];
                    e->err[m][j].v[k] = e->errP.v[k] + cx->dG[m].v[k] + 2.0 * TP3_U * fabs(e->e[m][j].v[k]);
                }
                /* the nearest is always kept; the others only while they can still matter */
                if (j > 0 && wnorm(&cx->w, &e->e[m][j], &e->err[m][j]) > 1.5) {
                    continue;
                }
                e->u[m][j] = wu[i];
                e->nw[m]++;
            }
            if (cx->proj[m]) {
                /* u = T(tau) by Horner; the true T differs from it by eTh, which Gamma' carries into the error */
                tpn_vec G;
                double u = cx->Tpow[m][0] + tau * (cx->Tpow[m][1] + tau * (cx->Tpow[m][2] + tau * (cx->Tpow[m][3]
                        + tau * (cx->Tpow[m][4] + tau * cx->Tpow[m][5]))));
                certArcPoint(&cx->mv[m]->geom, u, &G, 0, 0);
                for (k = 0; k < 3; k++) {
                    e->ep[m].v[k] = e->P.v[k] - G.v[k];
                    e->errp[m].v[k] = e->errP.v[k] + cx->dGx[m].v[k] + cx->G0x[m].v[k] * cx->eTh[m]
                        + 2.0 * TP3_U * fabs(e->ep[m].v[k]);
                }
                for (k = 3; k < TPN_NAX; k++) {
                    e->ep[m].v[k] = e->errp[m].v[k] = 0.0;
                }
            }
        }
    }
}

/* The interval is [ka, kb] 2^-TP3_CERT_GRID with integers ka < kb <= 2^TP3_CERT_GRID: its ends and every split point
 * are exact doubles (and exact points of the split of the Bernstein form). */
#define TP3_CERT_GRID 50
static void certRec(cctx *cx, civ const *iv, cend const *ea, cend const *eb, long long ka, long long kb, int depth)
{
    double U = TPN_BIG, ta = ldexp((double)ka, -TP3_CERT_GRID), tb = ldexp((double)kb, -TP3_CERT_GRID);
    int m;
    if (cx->fail) {
        return;
    }
    if (++cx->nev > TP3_CERT_MAXIV) {
        cx->fail = 1;
        return;
    }
    for (m = 0; m < 2; m++) {
        U = fmin(U, cx->line[m] ? lineBound(cx, m, iv) : arcBound(cx, m, iv, ea, eb, ta, tb));
    }
    if (U <= 1.0) {
        cx->umax = fmax(cx->umax, U);
        return;
    }
    if (depth >= TP3_CERT_DEPTH || kb - ka < 2) {
        cx->ufail = fmax(cx->ufail, U);
        cx->fail = 1;
        return;
    }
    {
        cend em;
        civ l, r;
        double sp = splitPoint(cx, iv);
        long long ks = ka + (kb - ka) / 2;
        if (sp > 0.0) {
            ks = ka + (long long)(sp * (double)(kb - ka) + 0.5);
            if (ks <= ka) {
                ks = ka + 1;
            }
            if (ks >= kb) {
                ks = kb - 1;
            }
        }
        evalEnd(cx, ldexp((double)ks, -TP3_CERT_GRID), &em);
        cx->dseen = fmax(cx->dseen, em.d);
        if (em.d > 1.0) {
            cx->fail = cx->rej = 1;
            return;
        }
        memset(&l, 0, sizeof l);
        memset(&r, 0, sizeof r);
        civSplit(cx, iv, (double)(kb - ks), (double)(ks - ka), (double)(kb - ka), &l, &r);
        certRec(cx, &l, ea, &em, ka, ks, depth + 1);
        certRec(cx, &r, &em, eb, ks, kb, depth + 1);
    }
}

/* everything the recursion needs of a blend and its two moves: the Bernstein families of the whole blend, the candidate
 * polynomials, the arc constants; -1 for non-finite input */
static int certSetup(cctx *cxp, civ *ivp, tp3_bmove const *prev, tp3_bmove const *sg, tpn_blend const *b, tpn_vec const *w)
{
    cctx cx;
    civ iv;
    int m, k, j;
    memset(&cx, 0, sizeof cx);
    memset(&iv, 0, sizeof iv);
    cx.mv[0] = prev;
    cx.mv[1] = sg;
    cx.bl = b;
    cx.w = *w;
    for (k = 0; k < TPN_NAX; k++) {
        double c[6];
        for (j = 0; j < 6; j++) {
            c[j] = b->c[j][k];
        }
        bern5(c, iv.B[k]);
        iv.eB[k] = gam(12) * abssum6(c);
        if (!isfinite(iv.eB[k]) || !isfinite(w->v[k])) {
            return -1;
        }
    }
    for (m = 0; m < 2; m++) {
        tpn_geom const *g = &cx.mv[m]->geom;
        int k0 = g->type == TPN_LINE ? 0 : 3;
        cx.line[m] = g->type == TPN_LINE;
        if (!cx.line[m]) {
            double kk = g->angle / g->L, R = g->radius, rp = fabs(g->spiral / g->angle);
            double rmax = fmax(R, fabs(R + g->spiral));
            double rext = fmax(rmax, fmax(fabs(R - 0.5 * g->spiral), fabs(R + 1.5 * g->spiral)));
            double const rt[3] = {g->rTan.x, g->rTan.y, g->rTan.z};
            double const rq[3] = {g->rPerp.x, g->rPerp.y, g->rPerp.z};
            double const rh[3] = {g->rHelix.x, g->rHelix.y, g->rHelix.z};
            double const ce[3] = {g->center.x, g->center.y, g->center.z};
            tpn_vec G;
            certArcPoint(g, g->L, &G, 0, 0);
            for (k = 0; k < 3; k++) {
                double mm = sqrt(rt[k] * rt[k] + rq[k] * rq[k]) / R, m2 = (fabs(rt[k]) + fabs(rq[k])) / R;
                cx.G1[m].v[k] = kk * kk * (2.0 * rp * mm + rmax * mm) * (1.0 + 64.0 * TP3_U);
                cx.G0[m].v[k] = kk * ((rp + rmax) * mm + fabs(rh[k]) / g->angle) * (1.0 + 64.0 * TP3_U);
                cx.dG[m].v[k] = (24.0 * TP3_U * (fabs(ce[k]) + rmax * m2 + fabs(rh[k]))
                        + 1.2 * TP3_U * (g->angle * (rp + rmax) * m2 + fabs(rh[k]))) * (1.0 + 8.0 * TP3_U)
                    + fabs(G.v[k] - g->p1.v[k]);
                /* extended range, |phi| <= 1.5 angle, |phi / angle| <= 1.5, radius <= rext. Every term of dG that
                 * depends on the range is scaled by what it depends on: 24u (|ce| + r m2 + |rh phi / angle|) with
                 * r <= rext and |rh phi / angle| <= 1.5 |rh|; the phi-dependent 1.2u term (rounding of phi = k u,
                 * |phi| u, times |dGamma/dphi| <= (rp + rext) m2 + |rh| / angle) is 1.5 times larger, for both parts.
                 * The factor 2 of the old "2 dG" argument is kept on top as a margin (a bound only gets larger). */
                cx.G1x[m].v[k] = kk * kk * (2.0 * rp * mm + rext * mm) * (1.0 + 64.0 * TP3_U);
                cx.G0x[m].v[k] = kk * ((rp + rext) * mm + fabs(rh[k]) / g->angle) * (1.0 + 64.0 * TP3_U);
                cx.dGx[m].v[k] = 2.0 * ((24.0 * TP3_U * (fabs(ce[k]) + rext * m2 + 1.5 * fabs(rh[k]))
                        + 1.5 * 1.2 * TP3_U * (g->angle * (rp + rext) * m2 + fabs(rh[k]))) * (1.0 + 8.0 * TP3_U)
                    + fabs(G.v[k] - g->p1.v[k]));
            }
            for (k = 3; k < TPN_NAX; k++) {
                cx.G1[m].v[k] = 0.0;
                cx.G0[m].v[k] = fabs(g->g.v[k]);
                cx.dG[m].v[k] = 12.0 * TP3_U * (fabs(g->p0.v[k]) + fabs(g->p1.v[k]));
                cx.G1x[m].v[k] = 0.0;
                cx.G0x[m].v[k] = cx.G0[m].v[k];
                cx.dGx[m].v[k] = 2.0 * cx.dG[m].v[k];
            }
        } else {
            for (k = 0; k < TPN_NAX; k++) {
                cx.G0[m].v[k] = fabs(g->g.v[k]);
            }
        }
        cx.lip[m] = wnorm(w, &cx.G0[m], 0);
        if (cx.line[m]) {
            cx.G0x[m] = cx.G0[m];
        }
        cx.lipx[m] = wnorm(w, &cx.G0x[m], 0);
        {
            double L2 = 0.0;
            for (k = k0; k < TPN_NAX; k++) {
                L2 += w->v[k] * w->v[k] * g->g.v[k] * g->g.v[k];
            }
            cx.proj[m] = L2 > TPN_TINY;
            if (cx.proj[m]) {
                double T[6];
                for (j = 0; j < 6; j++) {
                    double s = 0.0;
                    for (k = k0; k < TPN_NAX; k++) {
                        s += w->v[k] * w->v[k] * (j == 0 ? b->c[0][k] - g->p0.v[k] : b->c[j][k]) * g->g.v[k];
                    }
                    T[j] = s / L2;
                    cx.Tpow[m][j] = T[j];
                }
                cx.eTh[m] = gam(10) * abssum6(T);
                bern5(T, iv.T[m]);
                iv.eT[m] = gam(12) * abssum6(T);
                for (k = k0; k < TPN_NAX; k++) {
                    double eta = 0.0, ec[6], d = g->p1.v[k] - g->p0.v[k], gl = g->g.v[k] * g->L;
                    for (j = 0; j < 6; j++) {
                        double gt = g->g.v[k] * T[j];
                        double c0 = b->c[0][k] - g->p0.v[k];
                        ec[j] = j == 0 ? c0 - gt : b->c[j][k] - gt;
                        /* the error of a floating point difference is at most u |its result|, so the rounding of
                         * c0 - p0 (two nearby large numbers, an excursion) is small, not u |p0| */
                        eta += 3.0 * TP3_U * ((j == 0 ? fabs(c0) : fabs(b->c[j][k])) + fabs(gt));
                    }
                    bern5(ec, iv.E[m][k]);
                    /* The path point p0 + g t at t = L is p1 as evaluated (tpnGeomEval): add the closure of the model,
                     * |g L - (p1 - p0)| computed, plus the rounding of the pieces (u each on d, g L, the product) */
                    iv.eE[m][k] = gam(12) * abssum6(ec) + eta * (1.0 + 8.0 * TP3_U)
                        + (fabs(gl - d) + 4.0 * TP3_U * (fabs(gl) + fabs(d))) * (1.0 + 8.0 * TP3_U);
                }
            }
        }
    }
    *cxp = cx;
    *ivp = iv;
    return 0;
}

/* Certified upper bound *U >= max over sigma in [0, H] of the weighted distance of the blend to the nearer move
 * (the D of blendDeviation, in the same units), and 1 returned; or 0: not certified (*U is then the best figure
 * seen, for the caller's shrinking: never a bound, and never below the largest actual distance found). */
int blendDeviationCert(tp3_bmove const *prev, tp3_bmove const *sg, tpn_blend const *b, tpn_vec const *w, double *U)
{
    cctx cx;
    civ iv;
    cend e0, e1;
    tp3_cert_stats.calls++;
    if (certSetup(&cx, &iv, prev, sg, b, w)) {
        *U = TPN_BIG;
        tp3_cert_stats.fail++;
        return 0;
    }
    evalEnd(&cx, 0.0, &e0);
    evalEnd(&cx, 1.0, &e1);
    cx.dseen = fmax(e0.d, e1.d);
    if (e0.d > 1.0 || e1.d > 1.0) {
        cx.fail = cx.rej = 1;
    } else {
        certRec(&cx, &iv, &e0, &e1, 0, 1LL << TP3_CERT_GRID, 0);
    }
    tp3_cert_stats.intervals += cx.nev;
    if ((unsigned long)cx.nev > tp3_cert_stats.maxiv) {
        tp3_cert_stats.maxiv = cx.nev;
    }
    if (!cx.fail) {
        *U = cx.umax;
        return 1;
    }
    tp3_cert_stats.fail++;
    *U = fmax(cx.ufail, cx.dseen);
    return 0;
}

/* S4: G64 P is measured from the programmed point -- "the actual path will be
 * no more than P away from the programmed endpoint" (g-code.adoc, G64; stock sizes its blend arc from the corner,
 * blendmath.c h_tol). blendDeviation alone bounds the distance to the two moves, which lets a sharp corner be missed
 * by about P / sin(half its angle) and a reversal by millimetres. This is the blend's smallest distance to the
 * junction point, in the same units (1 = the tolerance). Sampled, then refined around the smallest sample: every
 * value found is the distance of an actual blend point, never below the true minimum, so a blend accepted on it
 * certainly passes within the tolerance. */
static double cornerDistAt(tpn_blend const *b, double sigma, tpn_vec const *J, tpn_vec const *w)
{
    tpn_vec p;
    double s = 0.0;
    int k;
    tpnBlendEval(b, sigma, &p, 0);
    for (k = 0; k < TPN_NAX; k++) {
        double e = (p.v[k] - J->v[k]) * w->v[k];
        s += e * e;
    }
    return sqrt(s);
}

static double cornerDistSampled(tp3_bmove const *prev, tpn_blend const *b, tpn_vec const *w)
{
    tpn_vec J;
    double best, h = b->H / TPN_DEV_SAMPLES;
    int k, kmin = 0;
    tpnGeomEval(&prev->geom, prev->geom.L, &J, 0, 0);
    best = cornerDistAt(b, 0.0, &J, w);
    for (k = 1; k <= TPN_DEV_SAMPLES; k++) {
        double d = cornerDistAt(b, h * k, &J, w);
        if (d < best) {
            best = d;
            kmin = k;
        }
    }
    /* golden section for the smallest value, one new point per step */
    double const g = 0.6180339887498949;
    double lo = h * (kmin > 0 ? kmin - 1 : 0), hi = h * (kmin < TPN_DEV_SAMPLES ? kmin + 1 : TPN_DEV_SAMPLES);
    double m1 = hi - g * (hi - lo), m2 = lo + g * (hi - lo);
    double d1 = cornerDistAt(b, m1, &J, w), d2 = cornerDistAt(b, m2, &J, w);
    for (k = 0; k < TPN_DEV_REFINE; k++) {
        if (d1 < d2) {
            hi = m2;
            m2 = m1;
            d2 = d1;
            m1 = hi - g * (hi - lo);
            d1 = cornerDistAt(b, m1, &J, w);
        } else {
            lo = m1;
            m1 = m2;
            d1 = d2;
            m2 = lo + g * (hi - lo);
            d2 = cornerDistAt(b, m2, &J, w);
        }
    }
    return fmin(best, fmin(d1, d2));
}

/* H6: the smallest weighted distance of the blend from the junction point, found exactly. The squared distance is a
 * polynomial of degree 10 in sigma; with a very large weight on some axes (angular tolerance 0 = 1e9 per degree) its
 * valley is far narrower than any sampling step (sampling + golden section returned ratios of 1e3 for a blend that
 * passes the junction within 1e-3 of P, and shrank it to a stop). So: the derivative, a polynomial of degree 9, is
 * sampled for sign changes from - to +, each bracket is bisected to the resolution of a double, and the value at
 * every local minimum and at both ends is taken, together with the sampled estimate. Every value is the distance of an
 * actual blend point, never below the true minimum, and the true minimum is among them. */
#define TP3_CORNER_BRACKETS 128
static double cornerDistDeriv(tpn_blend const *b, double sigma, tpn_vec const *J, tpn_vec const *w)
{
    tpn_vec p, d;
    double f = 0.0;
    int k;
    tpnBlendEval(b, sigma, &p, &d);
    for (k = 0; k < TPN_NAX; k++) {
        f += w->v[k] * w->v[k] * (p.v[k] - J->v[k]) * d.v[k];
    }
    return f;
}

static double blendCornerDistance(tp3_bmove const *prev, tpn_blend const *b, tpn_vec const *w)
{
    tpn_vec J;
    double best = cornerDistSampled(prev, b, w);
    double h = b->H / TP3_CORNER_BRACKETS;
    double f0;
    int k, it;
    tpnGeomEval(&prev->geom, prev->geom.L, &J, 0, 0);
    f0 = cornerDistDeriv(b, 0.0, &J, w);
    for (k = 1; k <= TP3_CORNER_BRACKETS; k++) {
        double f1 = cornerDistDeriv(b, h * k, &J, w);
        if (f0 < 0.0 && f1 >= 0.0) {
            double lo = h * (k - 1), hi = h * k;
            for (it = 0; it < 100; it++) {
                double mid = 0.5 * (lo + hi);
                if (mid <= lo || mid >= hi) {
                    break;
                }
                if (cornerDistDeriv(b, mid, &J, w) < 0.0) {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            best = fmin(best, fmin(cornerDistAt(b, lo, &J, w), cornerDistAt(b, hi, &J, w)));
        }
        f0 = f1;
    }
    return best;
}

/* derivative bounds and speed caps of each part of the blend */
/* THE TOLERANCE OF h7 IN CLOSED FORM. With the corner V, the rates T0 and T1 and phi = 5u^4 - 6u^5 + 2u^6 the blend is V + h [(2u - 1) T0 + phi (T1 - T0)]. For u <= 1/2 the point V + h (2u - 1) T0 lies on the first line, h phi (T1 - T0)
 * away from the blend; phi grows, to 5/32 at u = 1/2. The second half is the same with the lines changed over, and at u = 1/2 that vector is the way from V to the blend. So one number bounds the distance from the path and is the distance of the corner:
 * 5/32 h |T1 - T0|, in units of the tolerances. err: the rounding of the start point (its place along the first line, up to the line's length) and of the rows. No search, no subdivision.
 * For the other lengths and for degree 5 the same holds with g(u) in place of phi (blendLines): |g| is largest at u = 1/2 on the first half, g(1/2) = (32 - 11 kap) / 64 with degree 7, (16 - 5 kap) / 32 with degree 5, and V - h (g(1 - u) - g(u)) T0 lies on the first line; the rows are larger, so is err */
static double lineDev(tp3_bmove const *prev, tp3_bmove const *sg, int deg, double kap, double h, tpn_vec const *w)
{
    double const *a = prev->geom.g.v, *b = sg->geom.g.v, mid = deg == 7 ? (32.0 - 11.0 * kap) / 64.0 : (16.0 - 5.0 * kap) / 32.0, rows = kap == 2.0 ? 4.0 : 32.0;
    tpn_vec d, err;
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        d.v[i] = mid * h * (b[i] - a[i]);
        err.v[i] = 16.0 * TP3_U * (fabs(prev->geom.p0.v[i]) + fabs(prev->geom.p1.v[i]) + rows * h * (fabs(a[i]) + fabs(b[i])));
    }
    return wnorm(w, &d, &err);
}

/* the certified deviation *U of the blend b (half length h) from the path and the distance *cdist of the corner from it, both in units of the tolerances: 0 = not certified */
static int blendDev(tp3_bmove const *prev, tp3_bmove const *sg, tpn_blend const *b, int deg, double kap, double h, tpn_vec const *w, double *U, double *cdist)
{
    int cert;
    if (deg == 7 || kap != 2.0) {
        *U = *cdist = lineDev(prev, sg, deg, kap, h, w);
        return 1;
    }
    cert = blendDeviationCert(prev, sg, b, w, U);
    *cdist = blendCornerDistance(prev, b, w);
    return cert;
}

typedef struct {
    tpn_vec G[TPN_NSUB], G1[TPN_NSUB], G2[TPN_NSUB];
    tpn_caps caps[TPN_NSUB];
    double vcap[TPN_NSUB];
    double vwant;           /* programmed feed through the blend */
    double vtop;            /* the higher cap of the two moves */
} tpn_parts;

static void blendParts(tp3_bctx const *cx, tpn_axlim const *ax, tp3_bmove const *prev,
        tp3_bmove const *sg, tpn_blend const *b, int deg, tpn_parts *pt)
{
    double vcap = tp3_ovr_mul(fmin(prev->vreq, sg->vreq), speedFactor(cx));   /* never above the exact feed x override */
    int k;
    pt->vwant = fmin(prev->vreq, sg->vreq);
    /* a blend part between two arcs may bound the curvature closer than
     * the arcs do, but a speed above both only makes the S-curve
     * controller speed up and slow down again */
    pt->vtop = cx->planner_type == 1 && prev->geom.type == TPN_ARC && sg->geom.type == TPN_ARC
        ? fmax(prev->lim.V, sg->lim.V) : TPN_BIG;
    for (k = 0; k < TPN_NSUB; k++) {
        tpn_blend part;
        /* cppcheck-suppress uninitvar ; false: tpnBlendPart and tpnBlendPart7 write all of part (c, H) before it is read */
        (deg == 7 ? tpnBlendPart7 : tpnBlendPart)(b, (double)k / TPN_NSUB, (double)(k + 1) / TPN_NSUB, &part);
        (deg == 7 ? tpnBlendBounds7 : tpnBlendBounds)(&part, &pt->G[k], &pt->G1[k], &pt->G2[k]);
        tpnLimitCaps(ax, &pt->G[k], &pt->G1[k], &pt->G2[k], &pt->caps[k]);
        pt->vcap[k] = fmin(vcap, pt->caps[k].Vg);
    }
}

/* limits of each part of the blend, with its second and third derivative
 * bounds scaled by r and r^2, and the smallest of them in lim */
static void partLimits(tpn_axlim const *ax, tpn_parts const *pt, double r, tpn_lim *lim,
        tpn_lim *sub)
{
    int k;
    lim->V = lim->A = lim->J = TPN_BIG;
    for (k = 0; k < TPN_NSUB; k++) {
        tpn_lim l;
        double V = fmin(fmin(pt->vcap[k], pt->vtop), tpnCurveCap(&pt->caps[k], r, pt->vwant));
        tpnLimitsAt(ax, &pt->G[k], &pt->G1[k], &pt->G2[k], r, V, pt->caps[k].curved, &l);
        lim->V = fmin(lim->V, l.V);
        lim->A = fmin(lim->A, l.A);
        lim->J = fmin(lim->J, l.J);
        if (sub) {
            sub[k] = l;
        }
    }
}

/* dv / A + A / J is least for A = c / (3 V G1 + sqrt(c G / dv)), c = what turning leaves of the jerk; J is then the rest */
void tp3_split_a(int n, const double *acc, const double *jerk, const double *G, const double *G1, const double *G2, double V, double dv, double *A)
{
    int i;
    for (i = 0; i < n; i++) {
        const double c = jerk[i] - V * V * V * G2[i];
        if (G[i] > 0.0) {
            *A = fmin(*A, (acc[i] - V * V * G1[i]) / G[i]);
        }
        if (G1[i] > 0.0) {
            *A = c > 0.0 ? fmin(*A, c / (3.0 * V * G1[i] + sqrt(c * G[i] / dv))) : 0.0;
        }
    }
}

void tp3_split_j(int n, const double *jerk, const double *G, const double *G1, const double *G2, double V, double A, double *J)
{
    int i;
    for (i = 0; i < n; i++) {
        if (G[i] > 0.0) {
            const double c = jerk[i] - V * V * V * G2[i];
            *J = fmin(*J, (c - 3.0 * V * A * G1[i]) / G[i]);
        }
    }
}

int tp3_lim_split(const tpn_axlim *ax, const tpn_vec *G, const tpn_vec *G1, const tpn_vec *G2, double V, double dv, tpn_lim *l)
{
    double A = TPN_BIG, J = TPN_BIG;
    tp3_split_a(TPN_NAX, ax->acc, ax->jerk, G->v, G1->v, G2->v, V, dv, &A);
    if (!(A > 0.0 && A < TPN_BIG)) {
        return 0;
    }
    tp3_split_j(TPN_NAX, ax->jerk, G->v, G1->v, G2->v, V, A, &J);
    l->V = V;
    l->A = A;
    l->J = J;
    return J > 0.0 && J < TPN_BIG;
}

/* Time to cover D from speed V, speeding up to at most vr under A and J;
 * the speed at the end in *vend when vend is not 0 (TP3) */
static double sideTimeV(double V, double vr, double A, double J, double D, double *vend)
{
    if (vend) {
        *vend = V < vr ? V : vr;
    }
    if (D <= 0.0) {
        return 0.0;
    }
    if (V >= vr) {
        return D / vr;
    }
    double T = tpnRampTime(vr - V, A, J);
    double d = 0.5 * (V + vr) * T;
    if (d <= D) {
        if (vend) {
            *vend = vr;
        }
        return T + (D - d) / vr;
    }
    /* D ends before vr. A jerk limited ramp by dv = x^2 covers
     * (2 V x + x^3) / sqrt(J), so x solves x^3 + 2 V x = D sqrt(J), whose
     * one real root is Cardano's; past dv = A^2 / J the ramp holds A and
     * covers (V + dv / 2) (dv / A + A / J), a quadratic in dv. */
    double q = D * sqrt(J), p3 = 2.0 * V / 3.0;
    double disc = sqrt(0.25 * q * q + p3 * p3 * p3);
    double ca = pow(disc + 0.5 * q, 1.0 / 3.0), cb = pow(fmax(disc - 0.5 * q, 0.0), 1.0 / 3.0);
    /* ca - cb without the cancellation: ca^3 - cb^3 = q */
    double x = q / (ca * ca + ca * cb + cb * cb);
    double dv = x * x;
    if (dv * J > A * A) {
        /* dv^2 / (2A) + dv (V / A + A / (2J)) - (D - V A / J) = 0 */
        double a2 = 0.5 / A, b2 = V / A + 0.5 * A / J, c2 = D - V * A / J;
        dv = 2.0 * c2 / (b2 + sqrt(b2 * b2 + 4.0 * a2 * c2));
    }
    if (vend) {
        *vend = V + dv;
    }
    return tpnRampTime(dv, A, J);
}

static double sideTime(double V, double vr, double A, double J, double D)
{
    return sideTimeV(V, vr, A, J, D, 0);
}

/* adjacent parts with limits within TP3_BLEND_MERGE of each other become one
 * region with their smallest limits (TP3: keeps the look-ahead window for
 * moves where a corner is gentle, per part speeds where it is sharp) */
static int similar(tpn_lim const *a, tpn_lim const *b)
{
    return fmin(a->V, b->V) >= TP3_BLEND_MERGE * fmax(a->V, b->V)
        && fmin(a->A, b->A) >= TP3_BLEND_MERGE * fmax(a->A, b->A)
        && fmin(a->J, b->J) >= TP3_BLEND_MERGE * fmax(a->J, b->J);
}

/* at most this many regions per blend, 0 = no cap ([TP3]BLEND_MAX_PARTS, read by the planner) */
int tp3_blend_max_parts;

static void mergeParts(tpn_lim const *sub, tp3_bparts *gp)
{
    int k;
    tpn_lim hi = sub[0];         /* largest limits in the current group */
    gp->n = 1;
    gp->f0[0] = 0.0;
    gp->lim[0] = sub[0];
    for (k = 1; k < TPN_NSUB; k++) {
        tpn_lim *g = &gp->lim[gp->n - 1];
        tpn_lim lo = { fmin(g->V, sub[k].V), fmin(g->A, sub[k].A), fmin(g->J, sub[k].J) };
        tpn_lim up = { fmax(hi.V, sub[k].V), fmax(hi.A, sub[k].A), fmax(hi.J, sub[k].J) };
        if (similar(&lo, &up)) {
            *g = lo;
            hi = up;
        } else {
            gp->f0[gp->n] = (double)k / TPN_NSUB;
            gp->lim[gp->n] = sub[k];
            gp->n++;
            hi = sub[k];
        }
    }
    /*  (S15: fewer certified subdivisions): while there are more regions than the cap, the two
     * adjacent ones most alike become one with their smallest limits -- lower limits only, so every region stays certified
     * (band 2 follows: each region takes the smallest band-2 limits over its parts) */
    while (tp3_blend_max_parts > 0 && gp->n > tp3_blend_max_parts) {
        int best = 0;
        double bs = -1.0;
        for (k = 0; k + 1 < gp->n; k++) {
            tpn_lim const *a = &gp->lim[k], *b = &gp->lim[k + 1];
            double s = fmin(fmin(fmin(a->V, b->V) / fmax(a->V, b->V), fmin(a->A, b->A) / fmax(a->A, b->A)),
                            fmin(a->J, b->J) / fmax(a->J, b->J));
            if (s > bs) { bs = s; best = k; }
        }
        tpn_lim *a = &gp->lim[best];
        tpn_lim const *b = &gp->lim[best + 1];
        a->V = fmin(a->V, b->V); a->A = fmin(a->A, b->A); a->J = fmin(a->J, b->J);
        for (k = best + 1; k + 1 < gp->n; k++) { gp->lim[k] = gp->lim[k + 1]; gp->f0[k] = gp->f0[k + 1]; }
        gp->n--;
    }
}

/* the distance of a speed change from v0 to v1 with zero acceleration at both ends (mean speed (v0 + v1) / 2) */
static double rampDist(double v0, double v1, double A, double J)
{
    return 0.5 * (v0 + v1) * tpnRampTime(fabs(v1 - v0), A, J);
}

/* Time over a region of length L under one set of limits, entered at v0 and left at v1, as a profile that can be run:
 * up to a peak w <= cap, cruise, down to v1, zero acceleration where the regions join; w the largest that fits
 * (bisection, at most 40 steps). Before (C10), a region took the larger of a speed-up time and a braking time, which
 * no single profile need achieve. */
static double regionTime(double v0, double v1, double cap, double A, double J, double L)
{
    double lo = fmax(v0, v1), hi = fmax(cap, lo);
    int i;
    if (rampDist(v0, lo, A, J) + rampDist(lo, v1, A, J) > L * (1.0 + 1e-12)) {
        /* the entry and exit given cannot both be met with zero acceleration at the joins: bound it as before */
        return fmax(sideTime(v0, cap, A, J, L), sideTime(v1, cap, A, J, L));
    }
    if (rampDist(v0, hi, A, J) + rampDist(hi, v1, A, J) > L) {
        for (i = 0; i < 40; i++) {
            double m = 0.5 * (lo + hi);
            if (rampDist(v0, m, A, J) + rampDist(m, v1, A, J) <= L) {
                lo = m;
            } else {
                hi = m;
            }
        }
        hi = lo;
    }
    if (!(hi > 0.0)) {
        return 0.0;
    }
    return tpnRampTime(hi - v0, A, J) + tpnRampTime(hi - v1, A, J)
        + fmax(L - rampDist(v0, hi, A, J) - rampDist(hi, v1, A, J), 0.0) / hi;
}

/* a corner's estimated time and the speeds at the two ends of the stretch it covers (the far end of the interior
 * before the corner, the middle of the next move): alternatives are compared at equal end speeds (cornerCmp) */
typedef struct {
    double t, uin, uout;
} tp3_ctime;

/* Estimated time over the interior before the corner, the blend of half
 * length h with the limits sub of its parts (none for a stop) and half of
 * the next move (TP3). Speeding up on the interiors on both sides, and
 * through the blend as the governor follows its regions: it brakes ahead
 * of a region with a lower cap and reaches that cap at the region's start,
 * at a = 0, with the limits of where it is (tp3_governor.c reach_limits
 * leaves out a region its profile only reaches at a = 0), and it carries
 * speed into gentler regions (two-segment continuations, P3 B1; ramp-out,
 * S8). So each region of the blend is entered at no more than the highest
 * speed from which the regions after it can still be followed with their
 * own acceleration and jerk (a backward pass), left at no more than it can
 * reach, and crossed as a profile that can be run (regionTime). (C10, S14:
 * this replaces a rule that judged a blend entered while the speed
 * changed, into much gentler limits, as passed at 0; it made the stop win
 * at most small corners of dense CAM paths, the notes of the project .) */
static tp3_ctime regionsTime(tp3_bmove const *prev, tp3_bmove const *sg, double h, double h0, double kap, tp3_bparts const *gp,
        double vr)
{
    double A = fmin(prev->lim.A, sg->lim.A) * TPN_BRAKE_SCALE;
    double J = fmin(prev->lim.J, sg->lim.J) * TPN_BRAKE_SCALE;
    double Vin = 0.0, Vout = 0.0, tb = 0.0;
    tp3_ctime r;
    int k;
    if (gp) {
        /* judged on the regions as published; a region that bends hard
         * leaves little acceleration along the path, and a blend through it
         * is slower than its caps say */
        double ve[TPN_NSUB + 1], cap[TPN_NSUB + 1], len[TPN_NSUB];
        ve[gp->n] = cap[gp->n] = fmin(sg->lim.V, vr);
        for (k = gp->n - 1; k >= 0; k--) {
            double f1 = k + 1 < gp->n ? gp->f0[k + 1] : 1.0, vb;
            len[k] = kap * h * (f1 - gp->f0[k]);
            cap[k] = fmin(gp->lim[k].V, vr);
            /* braking to ve[k + 1] over the region, as speeding up from it run backwards */
            sideTimeV(ve[k + 1], cap[k], gp->lim[k].A * TPN_BRAKE_SCALE, gp->lim[k].J * TPN_BRAKE_SCALE, len[k], &vb);
            ve[k] = fmin(cap[k], vb);
        }
        double v = fmin(vr, ve[0]);
        Vin = v;
        for (k = 0; k < gp->n; k++) {
            double As = gp->lim[k].A * TPN_BRAKE_SCALE, Js = gp->lim[k].J * TPN_BRAKE_SCALE, vf;
            sideTimeV(v, cap[k], As, Js, len[k], &vf);          /* the most it can leave with */
            double v1 = fmin(vf, ve[k + 1]);
            tb += regionTime(v, v1, cap[k], As, Js, len[k]);
            v = v1;
        }
        Vout = v;
    }
    /* P2 chunk 2 (the specification): every candidate size and the stop are timed between the same two stations, the corner
     * minus Lin_local and plus Lout_local: the reach on each side is cut to the local horizon H_local BEFORE h is subtracted (never clamp Din / Dout
     * after it: the blend and the stop would then both get the same Din and the distance h the blend already covers would be lost). h0 is the
     * tolerance-certified half length before the size ladder (tp3_join). prev->back is the straight length already published behind
     * the run (a split of one straight line at the marker capacity), so the horizon sees the real line; the blend itself never takes from it. H_local = h0 + the distance of a ramp 0 to vr [reasoned]: beyond it the
     * speed has settled at vr on both alternatives, so a longer line adds the same time to each and cannot decide the comparison. */
    double Hloc = h0 + rampDist(0.0, vr, A, J);
    double Lin = fmin(prev->geom.L - prev->h_in + prev->back, Hloc), Lout = fmin(0.5 * sg->geom.L, Hloc);
    double Din = Lin - h;
    double Dout = Lout - h;
    r.t = tb + sideTimeV(Vin, vr, A, J, Din, &r.uin) + sideTimeV(Vout, vr, A, J, Dout, &r.uout);
    return r;
}

static tp3_ctime cornerTime(tp3_bmove const *prev, tp3_bmove const *sg, double h, double h0, double kap, tpn_lim const *sub, double vr)
{
    tp3_bparts gp;
    if (sub) {
        mergeParts(sub, &gp);
    }
    return regionsTime(prev, sg, h, h0, kap, sub ? &gp : 0, vr);
}

/* the time an end speed u loses against a faster U: a ramp of mean speed (u + U) / 2 where the other runs at U */
static double endLoss(double u, double U, double A, double J)
{
    return U > u && U > 0.0 ? tpnRampTime(U - u, A, J) * (U - u) / (2.0 * U) : 0.0;
}

/* x against y at equal end speeds (a corner left slower still has to make up the speed after it): below 0 when x is
 * faster; A and J those of the moves (cornerTime's interiors) */
static double cornerCmp(tp3_ctime x, tp3_ctime y, double A, double J)
{
    double Ui = fmax(x.uin, y.uin), Uo = fmax(x.uout, y.uout);
    return (x.t + endLoss(x.uin, Ui, A, J) + endLoss(x.uout, Uo, A, J))
        - (y.t + endLoss(y.uin, Ui, A, J) + endLoss(y.uout, Uo, A, J));
}

/* A junction within TP3_REVERSAL_DEG of an exact reversal is a stop, as in stock (tp.c, SHARP_CORNER_DEG 2): a
 * blend there turns back on the path short of the programmed point, and G64 P is measured from that point ("no
 * more than P away from the programmed endpoint", g-code.adoc) -- 1.16 mm short at P0.01, F600 before this rule.
 * All nine axes together have to turn back, one degree as long as one millimetre: at both ends of every loop around a cylinder
 * X turns back while A goes on, and nothing has to wait there (stock leaves this test out where A B C U V W move: tp.c,
 * tpSetupTangent). And where A turns back it stands for a moment, whatever little X goes on beside it. */
#ifndef TP3_REVERSAL_DEG
#define TP3_REVERSAL_DEG 2.0
#endif
double tp3_way_turn = 1.0;

static int reversal(tp3_bmove const *prev, tp3_bmove const *sg)
{
    double const eps = 3.14159265358979323846 * TP3_REVERSAL_DEG / 180.0;
    tpn_vec p, d0, d1, dd;
    double n0 = 0.0, n1 = 0.0, sum = 0.0;
    int k;
    tpnGeomEval(&prev->geom, prev->geom.L, &p, &d0, &dd);
    tpnGeomEval(&sg->geom, 0.0, &p, &d1, &dd);
    for (k = 0; k < TPN_NAX; k++) {
        double const w = k >= 3 && k < 6 ? tp3_way_turn : 1.0;
        d0.v[k] *= w;
        d1.v[k] *= w;
        n0 += d0.v[k] * d0.v[k];
        n1 += d1.v[k] * d1.v[k];
    }
    if (!(n0 > 0.0 && n1 > 0.0)) {
        return 0;
    }
    n0 = sqrt(n0);
    n1 = sqrt(n1);
    for (k = 0; k < TPN_NAX; k++) {
        double const t = d0.v[k] / n0 + d1.v[k] / n1;
        sum += t * t;
    }
    return sum < eps * eps;
}

int tp3_must_stop(tp3_bmove const *prev, tp3_bmove const *sg)
{
    if (prev->term_cond == TC_TERM_COND_STOP || (prev->term_cond == TC_TERM_COND_EXACT && !tp3_straight_join(prev, sg) && !tp3_circle_join(prev, sg))) {     /* G61.1; G61, unless the path simply goes on (as stock) */
        return 1;
    }
    if (reversal(prev, sg)) {
        return 1;
    }
    if ((prev->canon_type == EMC_MOTION_TYPE_TRAVERSE) ^ (sg->canon_type == EMC_MOTION_TYPE_TRAVERSE)) {
        return 1;
    }
    if (prev->sync != sg->sync) {
        return 1;               /* as stock: a thread starts from rest on the index; and every other change of the spindle-sync mode (G33 / G76 to G1 / G2 / G3, G94 <-> G95, G33 <-> G95) is a stop: the blend piece would run under the later move's mode */
    }
    if (sg->sync == TC_SYNC_POSITION && prev->spindle != sg->spindle) {
        return 1;               /* a thread on another spindle begins at the index of that one */
    }
    return sg->atspeed != 0;
}

int tp3_straight_join(tp3_bmove const *prev, tp3_bmove const *sg)
{
    int i;
    if (prev->geom.type != TPN_LINE || sg->geom.type != TPN_LINE) {
        return 0;
    }
    for (i = 0; i < TPN_NAX; i++) {
        if (!(fabs(prev->geom.g.v[i] - sg->geom.g.v[i]) <= 1e-12)) {
            return 0;
        }
    }
    return 1;
}

int tp3_circle_join(tp3_bmove const *prev, tp3_bmove const *sg)
{
    tpn_geom const *a = &prev->geom, *b = &sg->geom;
    if (a->type != TPN_ARC || b->type != TPN_ARC || !a->flat || !b->flat) {
        return 0;
    }
    /* one circle: the same radius and centre, the same plane and sense of rotation, and b starts where a ends (G-code
     * gives both from the same numbers, so the rounding of pmCircleInit only); anything else keeps its blend or stop */
    double tol = 1e-9 * fmax(1.0, a->radius);
    double dx = a->center.x - b->center.x, dy = a->center.y - b->center.y, dz = a->center.z - b->center.z;
    if (!(fabs(a->radius - b->radius) <= tol) || !(sqrt(dx * dx + dy * dy + dz * dz) <= tol)) {
        return 0;
    }
    double nax = a->rTan.y * a->rPerp.z - a->rTan.z * a->rPerp.y, nay = a->rTan.z * a->rPerp.x - a->rTan.x * a->rPerp.z,
           naz = a->rTan.x * a->rPerp.y - a->rTan.y * a->rPerp.x;
    double nbx = b->rTan.y * b->rPerp.z - b->rTan.z * b->rPerp.y, nby = b->rTan.z * b->rPerp.x - b->rTan.x * b->rPerp.z,
           nbz = b->rTan.x * b->rPerp.y - b->rTan.y * b->rPerp.x;
    double ma = sqrt(nax * nax + nay * nay + naz * naz), mb = sqrt(nbx * nbx + nby * nby + nbz * nbz);
    if (!(ma > 0.0 && mb > 0.0) || !((nax * nbx + nay * nby + naz * nbz) / (ma * mb) >= 1.0 - 1e-12)) {
        return 0;
    }
    for (int i = 0; i < 3; i++) {
        if (!(fabs(a->p1.v[i] - b->p0.v[i]) <= tol)) {
            return 0;
        }
    }
    return 1;
}

/* ---------------------------------------------------------------------------------------------------------------------------------
 * P2 chunk 3 ( = A, the complete form): the planner proves the limits of each blend before it publishes the blend.
 * The judge (the checker r8) refuses a blend when, on a span it forms, the derivative bounds of the quintic (Bernstein coefficients per sub-interval
 * of at most H / 48, plus 64 eps sum|b|, then V G <= v, A G + V^2 G1 <= a, J G + 3 V A G1 + V^3 G2 <= j per axis, limits x (1 + 1e-12)) exceed the
 * limits of the region (band 1 and band 2) over [region start - sl, next start + sl]. The planner's own bounds were over 6 equal parts without
 * a rounding allowance: 831 of 1,774 blends refused (recounted), the largest excess 17 ppm. Here the bound of a span is taken over WINDOWS of
 * twice the judge's largest sub-interval, stepped by one, clipped to the span widened by delta, with a larger allowance: it is never below the
 * judge's on any span it uses (c1_check.py.r1.md C1). The limits are then lowered, only lowered, in closed form, and verified on exactly the
 * values emitted. The planner's own code: nothing is shared with the checker. Constants:
 *   TP3_PROVE_WIN 48 [reasoned: the judge's sub-interval count per blend length, tp3chk_eval.h chk_blend_bounds]
 *   TP3_PROVE_ULP 512 [reasoned: 6 x 64 for the judge's allowance with sum|b_sub| <= 6 sum|b_win|, the rest for both computations' rounding]
 *   delta = TP3_PROVE_DELTA_ABS 2e-9 + TP3_PROVE_DELTA_ADD 8e-12 + 512 eps (|s0| + |s1|) [reasoned: the cell-edge mismatch m <= CHK_EPS 1e-9, the judge's edge window
 *       we = CHK_EPS + sl(se, se), and its span widened by sl each side (sl = 64 eps (|s0| + |s1|) + 1e-12): need = m + we + 2 sl <= delta at every s, tied to the
 *       judge's constants by P2/c3/test_c3_delta_tie.py, which fails when either side changes]
 *   TP3_PROVE_VMIN 1e-6 [reasoned: tp3_join already stops a blend below V 1e-6]; A and J floors TP3_A_MIN, TP3_J_MIN 1e-3 [reasoned: lim_ok of the planner]
 *   TP3_PROVE_STEPS 8 and TP3_PROVE_REL 1e-15 [fitted: the verify pass lowers all limits by 1e-15 x 2^k, k < 8, if rounding left one term above]
 * A blend that a non-finite input, a floor, the verify pass or two bit-equal neighbours refuses is a stop (tp3_join returns 0), counted in tp3_prove_stats. */
#ifndef TP3_PROVE_WIN
#define TP3_PROVE_WIN 48
#endif
#define TP3_PROVE_ULP 512.0
#define TP3_PROVE_DELTA_ABS 2.0e-9           /* [reasoned] 2 x CHK_EPS: the edge position of a cell may differ from a region edge by CHK_EPS and the window reaches CHK_EPS beyond it */
#define TP3_PROVE_DELTA_ADD 8e-12             /* [reasoned] 2 sl + we + the sliver terms 1e-12 each, 3e-12 and 5e-12 of margin */
#ifndef TP3_PROVE_VMIN
#define TP3_PROVE_VMIN 1e-6
#endif
#ifndef TP3_PROVE_AMIN
#define TP3_PROVE_AMIN 1e-3
#endif
#ifndef TP3_PROVE_JMIN
#define TP3_PROVE_JMIN 1e-3
#endif
#define TP3_PROVE_STEPS 8
#define TP3_PROVE_REL 1e-15

tp3_prove_stats_t tp3_prove_stats;

/* delta of the notes.r2: 2e-9 + 8e-12 + 512 eps (|s0| + |s1|) mm; covers |m| + we + 2 sl (m <= CHK_EPS the cell-edge mismatch, we = CHK_EPS + 64 eps 2 |se| + 1e-12, sl = 64 eps (|s0| + |s1|) + 1e-12) at every s */
double tp3_prove_delta(double s0, double s1)
{
    return TP3_PROVE_DELTA_ABS + TP3_PROVE_DELTA_ADD + 512.0 * DBL_EPSILON * (fabs(s0) + fabs(s1));
}

/* max |Bernstein coefficient| + allowance, of the degree d polynomial a[0..d] (power basis) on [ta, tb] */
/* the maxima are fail-closed, as the judge's CHK_RAISE: a NaN raises the maximum to NaN and it stays (fmax drops a NaN) */
static double proveRaise(double m, double v)
{
    return (m == m && !(v <= m)) ? v : m;
}

static double proveWin(double const *a, int d, double ta, double tb)
{
    static double br[7][7][7];                  /* C(j, k) / C(d, k) */
    static int init;
    double p[7], w = tb - ta, wp = 1.0, m = 0.0, sum = 0.0;
    int n = d + 1, i, j, k;
    if (!init) {
        for (i = 0; i <= 6; i++) {
            for (j = 0; j <= i; j++) {
                for (k = 0; k <= j; k++) {
                    double cj = 1.0, ci = 1.0;
                    int q;
                    for (q = 1; q <= k; q++) {
                        cj = cj * (double)(j - k + q) / (double)q;
                        ci = ci * (double)(i - k + q) / (double)q;
                    }
                    br[i][j][k] = cj / ci;
                }
            }
        }
        init = 1;
    }
    for (i = 0; i < n; i++) {
        p[i] = a[i];
    }
    for (i = 0; i < n - 1; i++) {               /* Taylor shift to ta */
        for (j = n - 2; j >= i; j--) {
            p[j] += ta * p[j + 1];
        }
    }
    for (k = 0; k < n; k++) {                   /* scale to [0, 1] */
        p[k] *= wp;
        wp *= w;
    }
    for (j = 0; j <= d; j++) {
        double s = 0.0;
        for (k = 0; k <= j; k++) {
            s += br[d][j][k] * p[k];
        }
        m = proveRaise(m, fabs(s));
        sum += fabs(s);
    }
    return m + TP3_PROVE_ULP * DBL_EPSILON * sum;
}

/* the bound of the degree d polynomial over the span [ta, tb] of [0, 1]: the largest over windows of twice the judge's largest
 * sub-interval, stepped by one, each clipped to the span */
static double proveSpan(double const *a, int d, double ta, double tb)
{
    double u = 1.0 / TP3_PROVE_WIN, best = 0.0;
    int k;
    for (k = (int)floor(ta / u); (double)k * u < tb; k++) {
        double lo = fmax((double)k * u, ta), hi = fmin((double)(k + 2) * u, tb);
        if (hi > lo) {
            best = proveRaise(best, proveWin(a, d, lo, hi));
        }
    }
    return best;
}

/* per axis the bounds the judge calls g1, g2, g3 (the first, second and third derivative of the position along the blend) over [ta, tb] */
static void proveBounds(tpn_blend const *b, int deg, double ta, double tb, double *g1, double *g2, double *g3)
{
    double H = b->H;
    int i, k;
    for (i = 0; i < TPN_NAX; i++) {
        double d1[7] = { 0.0 }, d2[7] = { 0.0 }, d3[7] = { 0.0 };     /* the derivatives in the power basis: degree deg - 1, deg - 2, deg - 3 */
        int moves = 0;
        for (k = 1; k <= deg; k++) {
            double const c = b->c[k][i];
            moves |= c != 0.0;
            d1[k - 1] = (double)k * c;
            if (k > 1) d2[k - 2] = (double)(k * (k - 1)) * c;
            if (k > 2) d3[k - 3] = (double)(k * (k - 1) * (k - 2)) * c;
        }
        if (!moves) {
            g1[i] = g2[i] = g3[i] = 0.0;
            continue;
        }
        g1[i] = proveSpan(d1, deg - 1, ta, tb) / H;
        g2[i] = proveSpan(d2, deg - 2, ta, tb) / (H * H);
        g3[i] = proveSpan(d3, deg - 3, ta, tb) / (H * H * H);
    }
}

/* the three terms on every axis, exactly (tolerance 0); NaN fails */
static int proveHolds(tpn_axlim const *ax, double const *g1, double const *g2, double const *g3, tpn_lim const *l)
{
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        if (!(l->V * g1[i] <= ax->vel[i]) || !(l->A * g1[i] + l->V * l->V * g2[i] <= ax->acc[i])
                || !(l->J * g1[i] + 3.0 * l->V * l->A * g2[i] + l->V * l->V * l->V * g3[i] <= ax->jerk[i])) {
            return 0;
        }
    }
    return 1;
}

/* with the speed V, can the acceleration still be at least AMIN and the jerk at least JMIN on every axis (both fall with V) */
static int proveFeasible(tpn_axlim const *ax, double const *g1, double const *g2, double const *g3, double V)
{
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        if (!(ax->acc[i] - V * V * g2[i] >= TP3_PROVE_AMIN * g1[i])
                || !(ax->jerk[i] - 3.0 * V * TP3_PROVE_AMIN * g2[i] - V * V * V * g3[i] >= TP3_PROVE_JMIN * g1[i])) {
            return 0;
        }
    }
    return 1;
}

/* lower (V, A, J) of *l, and only lower them, until the three terms hold for the bounds g1, g2, g3: the speed term first (V), then the
 * acceleration (A), then the jerk (J); if the speed term alone leaves less than AMIN (or the jerk less than JMIN) V gives way further;
 * 1 = done, 0 = a floor refuses */
static int proveLower(tpn_axlim const *ax, double const *g1, double const *g2, double const *g3, tpn_lim *l)
{
    double V = l->V, A = l->A, J = l->J;
    int i, it;
    for (i = 0; i < TPN_NAX; i++) {
        if (g1[i] > 0.0) {
            V = fmin(V, ax->vel[i] / g1[i]);
        }
    }
    if (!proveFeasible(ax, g1, g2, g3, V)) {
        double lo = TP3_PROVE_VMIN, hi = V;
        if (!proveFeasible(ax, g1, g2, g3, lo)) {
            return 0;
        }
        for (it = 0; it < 60; it++) {
            double mid = 0.5 * (lo + hi);
            if (proveFeasible(ax, g1, g2, g3, mid)) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        V = lo;
    }
    for (i = 0; i < TPN_NAX; i++) {
        if (g1[i] > 0.0) {
            A = fmin(A, (ax->acc[i] - V * V * g2[i]) / g1[i]);
        }
        if (g2[i] > 0.0 && V > 0.0) {            /* keep the jerk term able to reach JMIN */
            A = fmin(A, (ax->jerk[i] - V * V * V * g3[i] - TP3_PROVE_JMIN * g1[i]) / (3.0 * V * g2[i]));
        }
    }
    for (i = 0; i < TPN_NAX; i++) {
        if (g1[i] > 0.0) {
            J = fmin(J, (ax->jerk[i] - 3.0 * V * A * g2[i] - V * V * V * g3[i]) / g1[i]);
        }
    }
    if (!(V >= TP3_PROVE_VMIN) || !(A >= TP3_PROVE_AMIN) || !(J >= TP3_PROVE_JMIN)) {
        return 0;
    }
    l->V = fmin(l->V, V);
    l->A = fmin(l->A, A);
    l->J = fmin(l->J, J);
    return 1;
}

static int proveSame(tpn_lim const *a, tpn_lim const *b)
{
    return a->V == b->V && a->A == b->A && a->J == b->J;
}

/* The proof. parts: the regions of blend b as tp3_join built them (band 1 in lim, band 2 in lim2; band2 = 0: only band 1 is published);
 * s0: the s at which the blend's chunk starts. On 1 the limits of *parts are lowered in place and verified; on 0 the blend is refused (a stop at the corner).
 * Refused, counted by kind: a non-finite input (H, a coefficient, s0, a region fraction), a floor, the verify pass, two neighbouring regions that end bit-equal in both
 * bands (the judge forms one cell over such a run, spanning an internal boundary; the planner does not prove spans of runs: it refuses the blend, which no
 * planner output reached in 62,070 blends). */
int tp3_blend_prove(tpn_axlim const *ax, tpn_blend const *b, int deg, double s0, tp3_bparts *parts, int band2)
{
    double g1[TPN_NSUB][TPN_NAX], g2[TPN_NSUB][TPN_NAX], g3[TPN_NSUB][TPN_NAX];
    tp3_bparts orig = *parts;
    double H = b->H;
    double wid;
    int n = parts->n, r, step, ok = 1, i, k, changed = 0;
    tp3_prove_stats.calls++;
    /* fail closed on entry: the judge refuses a non-finite coefficient or H (tp3chk_eval.h chk_blend_bounds), so a blend with one is never proved */
    if (!isfinite(H) || !(H > 0.0) || !isfinite(s0) || n < 1 || n > TPN_NSUB) {
        tp3_prove_stats.refused_nonfinite++;
        return 0;
    }
    for (k = 0; k <= deg; k++) {
        for (i = 0; i < TPN_NAX; i++) {
            if (!isfinite(b->c[k][i])) {
                tp3_prove_stats.refused_nonfinite++;
                return 0;
            }
        }
    }
    for (r = 0; r < n; r++) {
        if (!isfinite(parts->f0[r]) || !isfinite(parts->lim[r].V) || !isfinite(parts->lim[r].A) || !isfinite(parts->lim[r].J)
                || (band2 && (!isfinite(parts->lim2[r].V) || !isfinite(parts->lim2[r].A) || !isfinite(parts->lim2[r].J)))) {
            tp3_prove_stats.refused_nonfinite++;
            return 0;
        }
    }
    wid = tp3_prove_delta(s0, s0 + H) / H;
    for (r = 0; r < n; r++) {
        double ta = fmax(0.0, parts->f0[r] - wid), tb = fmin(1.0, (r + 1 < n ? parts->f0[r + 1] : 1.0) + wid);
        proveBounds(b, deg, ta, tb, g1[r], g2[r], g3[r]);
        if (!proveLower(ax, g1[r], g2[r], g3[r], &parts->lim[r])
                || (band2 && parts->lim2[r].V > 0.0 && !proveLower(ax, g1[r], g2[r], g3[r], &parts->lim2[r]))) {
            tp3_prove_stats.refused_floor++;
            return 0;
        }
    }
    if (band2) {            /* the format rule of band 2 (V2 >= V1, A2 <= A1, J2 <= J1), met by lowering, never by raising; lowering one region touches no other */
        for (r = 0; r < n; r++) {
            tpn_lim *l1 = &parts->lim[r], *l2 = &parts->lim2[r];
            if (l2->V > 0.0) {
                l1->V = fmin(l1->V, l2->V);
                l2->A = fmin(l2->A, l1->A);
                l2->J = fmin(l2->J, l1->J);
            }
        }
    }
    for (r = 0; r + 1 < n; r++) {       /* neighbours that end bit-equal in both bands: refused (see above) */
        if (proveSame(&parts->lim[r], &parts->lim[r + 1]) && (!band2 || proveSame(&parts->lim2[r], &parts->lim2[r + 1]))) {
            tp3_prove_stats.refused_equal++;
            return 0;
        }
    }
    /* the verify pass, the last step, on exactly the values to be emitted: every region, both bands, against the bounds of the first pass (they depend on the blend and the region borders only); a NaN anywhere fails (the comparisons are written so) */
    for (step = 0; step <= TP3_PROVE_STEPS; step++) {
        ok = 1;
        for (r = 0; r < n && ok; r++) {
            ok = proveHolds(ax, g1[r], g2[r], g3[r], &parts->lim[r])
                && (!band2 || !(parts->lim2[r].V > 0.0) || proveHolds(ax, g1[r], g2[r], g3[r], &parts->lim2[r]));
        }
        if (ok || step == TP3_PROVE_STEPS) {
            break;
        }
        {   /* rounding left a term above: lower every limit of the blend by 1e-15 x 2^step, then verify again */
            double f = 1.0 - TP3_PROVE_REL * (double)(1u << step);
            for (r = 0; r < n; r++) {
                parts->lim[r].V *= f; parts->lim[r].A *= f; parts->lim[r].J *= f;
                parts->lim2[r].V *= f; parts->lim2[r].A *= f; parts->lim2[r].J *= f;
            }
        }
    }
    if (!ok) {
        tp3_prove_stats.refused_verify++;
        return 0;
    }
    for (r = 0; r < n; r++) {       /* the band relation must still hold after the lowering steps (they scale both bands alike); the floors too */
        if (band2 && parts->lim2[r].V > 0.0 && (parts->lim[r].V > parts->lim2[r].V || parts->lim2[r].A > parts->lim[r].A || parts->lim2[r].J > parts->lim[r].J)) {
            tp3_prove_stats.refused_verify++;
            return 0;
        }
        if (!(parts->lim[r].V >= TP3_PROVE_VMIN) || !(parts->lim[r].A >= TP3_PROVE_AMIN) || !(parts->lim[r].J >= TP3_PROVE_JMIN)) {
            tp3_prove_stats.refused_floor++;
            return 0;
        }
        {
            double rv = 1.0 - parts->lim[r].V / orig.lim[r].V, ra = 1.0 - parts->lim[r].A / orig.lim[r].A, rj = 1.0 - parts->lim[r].J / orig.lim[r].J;
            if (rv > 0.0 || ra > 0.0 || rj > 0.0) {
                changed = 1;
            }
            tp3_prove_stats.max_rel_V = fmax(tp3_prove_stats.max_rel_V, rv);
            tp3_prove_stats.max_rel_A = fmax(tp3_prove_stats.max_rel_A, ra);
            tp3_prove_stats.max_rel_J = fmax(tp3_prove_stats.max_rel_J, rj);
            {   /* the distribution: regions lowered by more than 1e-9, 1e-6, 1e-3, 1e-2, 1e-1 */
                static const double th[5] = { 1e-9, 1e-6, 1e-3, 1e-2, 1e-1 };
                double rr[3] = { rv, ra, rj };
                int q, w;
                for (q = 0; q < 3; q++) {
                    for (w = 0; w < 5; w++) {
                        if (rr[q] > th[w]) {
                            tp3_prove_stats.hist[0][q][w]++;
                        }
                    }
                    if (band2 && orig.lim2[r].V > 0.0) {
                        double r2[3] = { 1.0 - parts->lim2[r].V / orig.lim2[r].V, 1.0 - parts->lim2[r].A / orig.lim2[r].A, 1.0 - parts->lim2[r].J / orig.lim2[r].J };
                        for (w = 0; w < 5; w++) {
                            if (r2[q] > th[w]) {
                                tp3_prove_stats.hist[1][q][w]++;
                            }
                        }
                    }
                }
            }
        }
    }
    if (changed) {
        tp3_prove_stats.lowered++;
    }
    return 1;
}

/* An arc is part of the join, only X Y Z move there (as in stock: with ABC or UVW motion no tangent join, tp.c, tcRotaryMotionCheck) and the directions differ by less than 1 degree: no corner, only the curvature jumps */
static int tangentJoin(tp3_bmove const *prev, tp3_bmove const *sg)
{
    tpn_vec d0, d1;
    double c = 0.0, a = 0.0, b = 0.0;
    int i;
    if (prev->geom.type == TPN_LINE && sg->geom.type == TPN_LINE) {
        return 0;
    }
    tpnGeomEval(&prev->geom, prev->geom.L, 0, &d0, 0);
    tpnGeomEval(&sg->geom, 0.0, 0, &d1, 0);
    for (i = 3; i < TPN_NAX; i++) {
        if (d0.v[i] != 0.0 || d1.v[i] != 0.0) {
            return 0;
        }
    }
    for (i = 0; i < 3; i++) {
        c += d0.v[i] * d1.v[i];
        a += d0.v[i] * d0.v[i];
        b += d1.v[i] * d1.v[i];
    }
    return c > 0.99984769515639124 * sqrt(a * b);
}

/* how much the speed of the turning axes changes at the corner, at the most: degrees per mm of path */
static double turnChange(tp3_bctx const *cx, tp3_bmove const *prev, tp3_bmove const *sg)
{
    tpn_vec d0, d1;
    double m = 0.0;
    int i;
    tpnGeomEval(&prev->geom, prev->geom.L, 0, &d0, 0);
    tpnGeomEval(&sg->geom, 0.0, 0, &d1, 0);
    for (i = 0; i < TPN_NAX; i++) {
        if (cx->ang_mask & (1u << i)) {
            m = fmax(m, fabs(d1.v[i] - d0.v[i]));
        }
    }
    return m;
}

/* one of the blends q5f and q7f choose from: half length, length along it / half length, regions */
typedef struct {
    double h, kap;
    tp3_bparts const *parts;
} tp3_cand;

/* is the corner passed faster with a than with b, by more than a hundredth (as for the sizes between two rapids)? At the programmed feed, between the same two stations */
static int candFaster(tp3_bmove const *prev, tp3_bmove const *sg, tp3_cand const *a, tp3_cand const *b)
{
    double const vr = fmin(fmin(prev->vreq, sg->vreq), fmin(prev->lim.V, sg->lim.V)), h0 = fmax(a->h, b->h);
    tp3_ctime const ta = regionsTime(prev, sg, a->h, h0, a->kap, a->parts, vr), tb = regionsTime(prev, sg, b->h, h0, b->kap, b->parts, vr);
    return cornerCmp(ta, tb, fmin(prev->lim.A, sg->lim.A) * TPN_BRAKE_SCALE, fmin(prev->lim.J, sg->lim.J) * TPN_BRAKE_SCALE) < -0.01 * tb.t;
}

/* A CORNER INSIDE A THREAD. The spindle does not wait. All regions have one speed V: a faster one between two slower ones would only cost acceleration. A and J of a region come from its own bounds, the same as in the proof
 * (proveBounds), as the shortest change of speed by V (tp3_lim_split). Sixths are joined where that costs none of them more than a tenth of its A or J, as in mergeParts. The limits of single sixths put together do not do: every one has used
 * up the jerk in its own way, and the region they make would need more than there is */
#define TP3_THREAD_JMAX 0.8     /* the most of the jerk turning may take there, as for the joints (TPN_JCURVE_JMAX) */

typedef struct {
    tpn_vec g[TPN_NSUB][TPN_NSUB][3];       /* the bounds over the sixths a to c, worked out when they are needed */
    char on[TPN_NSUB][TPN_NSUB];
} tp3_spans;

static int spanLimits(tpn_axlim const *ax, tpn_blend const *b, int deg, double wid, tp3_spans *sp, int a, int c, double V, tpn_lim *l)
{
    tpn_vec *g = sp->g[a][c];
    if (!sp->on[a][c]) {
        proveBounds(b, deg, fmax(0.0, (double)a / TPN_NSUB - wid), fmin(1.0, (c + 1 < TPN_NSUB ? (double)(c + 1) / TPN_NSUB : 1.0) + wid), g[0].v, g[1].v, g[2].v);
        sp->on[a][c] = 1;
    }
    return tp3_lim_split(ax, &g[0], &g[1], &g[2], V, V, l);
}

static int threadRegions(tpn_axlim const *ax, tpn_blend const *b, int deg, double wid, tp3_spans *sp, double V, tp3_bparts *gp)
{
    tpn_lim one[TPN_NSUB], t = { 0.0, 0.0, 0.0 };
    int a = 0, k, q;
    for (k = 0; k < TPN_NSUB; k++) {
        if (!spanLimits(ax, b, deg, wid, sp, k, k, V, &one[k])) {
            return 0;
        }
    }
    gp->n = 1;
    gp->f0[0] = 0.0;
    gp->lim[0] = one[0];
    for (k = 1; k < TPN_NSUB; k++) {
        int join = spanLimits(ax, b, deg, wid, sp, a, k, V, &t);
        if (tp3_blend_max_parts > 0 && gp->n >= tp3_blend_max_parts) {
            if (!join) {
                return 0;
            }
        } else {
            for (q = a; q <= k; q++) {
                join = join && t.A >= TP3_BLEND_MERGE * one[q].A && t.J >= TP3_BLEND_MERGE * one[q].J;
            }
        }
        if (join) {
            gp->lim[gp->n - 1] = t;
        } else {
            a = k;
            gp->f0[gp->n] = (double)k / TPN_NSUB;
            gp->lim[gp->n++] = one[k];
        }
    }
    return 1;
}

int tp3_thread_stops(tp3_bparts const *p, double h, double V, double T, tp3_bmove const *sg)
{
    double A = TPN_BIG, J = TPN_BIG;
    int r, i;
    for (r = p->n - 1; r >= 0; r--) {
        double near = 2.0 * h * (1.0 - (r + 1 < p->n ? p->f0[r + 1] : 1.0)) - V * T, a, j;
        int ok;
        a = A = fmin(A, p->lim[r].A);
        j = J = fmin(J, p->lim[r].J);
        ok = 0.5 * V * tpnRampTime(V, a, j) <= near;
        near -= h;                              /* beh counts from the corner itself */
        for (i = 0; !ok && i < sg->nbeh && sg->beh[i].V >= V * (1.0 - 1e-9); i++) {
            near += sg->beh[i].way;
            a = fmin(a, sg->beh[i].A);
            j = fmin(j, sg->beh[i].J);
            ok = 0.5 * V * tpnRampTime(V, a, j) <= near;
        }
        if (!ok) {
            return 0;
        }
    }
    return 1;
}

/* the limits of blend b (length H along it), which begins at s0; sg = the move behind the corner, h its part in the rounding. V is the highest speed that turning may have (tpnCurveCap), or w, what the thread asks for, when that is more and turning at w leaves
 * enough of the jerk (TP3_THREAD_JMAX); from every region, where its limits still hold, a stop has to fit behind it (tp3_thread_stops). Where it does not, the highest of the speeds turning may have for which it does. 0 = there is none */
static int threadLimits(tpn_axlim const *ax, tpn_blend const *b, int deg, tpn_parts const *pt, double s0, tp3_bmove const *sg, double h, double w, double T, tp3_bparts *gp)
{
    double const wid = tp3_prove_delta(s0, s0 + b->H) / b->H;
    double cap = TPN_BIG, top = TPN_BIG, most = TPN_BIG, lo = 0.0, hi, V;
    tp3_spans sp;
    int i, k, found = 0;
    memset(sp.on, 0, sizeof sp.on);
    for (k = 0; k < TPN_NSUB; k++) {
        cap = fmin(cap, pt->vcap[k]);
        top = fmin(top, tpnCurveCap(&pt->caps[k], 1.0, TPN_BIG));
        most = fmin(most, fmin(pt->caps[k].V2max, pt->caps[k].V3 * pow(TP3_THREAD_JMAX / 0.25, 1.0 / 3.0)));      /* V3: a quarter of the jerk (tpnLimitCaps) */
    }
    hi = fmin(cap, top);
    V = fmin(cap, w <= most ? fmax(top, w) : top);
    for (i = 0; i <= 16; i++) {
        tp3_bparts p;
        memset(&p, 0, sizeof p);
        if (threadRegions(ax, b, deg, wid, &sp, V, &p) && tp3_thread_stops(&p, h, V, T, sg)) {
            *gp = p;
            found = 1;
            lo = V;
            if (i == 0 || V >= hi) {
                break;
            }
        } else if (V < hi) {
            hi = V;
        }
        V = i == 0 && V > hi ? hi : 0.5 * (lo + hi);
    }
    return found;
}

static int joinDeg(tp3_bctx const *cx, tpn_axlim const *ax, tp3_bmove const *prev, double hmax,
        tp3_bmove const *sg, int deg, double kap, tp3_cand const *best_yet, double *hout, tpn_blend *bout, tp3_bparts *parts, double s_at_u0)
{
    tpn_lim sub[TPN_NSUB];
    if (tp3_must_stop(prev, sg)) {
        return 0;
    }
    /* leave prev a positive rest: every move needs a piece of its own, RT checks the moves in order (a blend
     * that took all of a short CAM move made the next piece skip it, P3.10 S-A8) */
    int const thread = prev->sync == TC_SYNC_POSITION && prev->vthread > 0.0 && sg->vthread > 0.0;    /* both are moves of one thread (tp3_must_stop) */
    double avail = fmin(hmax, prev->geom.L - prev->h_in);
    if (thread && !(prev->h_in > 0.0)) {
        avail *= 0.5;           /* it starts from rest: the other half is the way to the speed of the spindle */
    }
    hmax = fmin(fmin(prev->reach, sg->reach), fmin(avail - fmax(TP3_BLEND_REST_ABS, TP3_BLEND_REST_REL * avail), 0.5 * sg->geom.L));
    if (hmax < 1e-6) {
        return 0;
    }
    /* H6: the turning axes have no tolerance here, and one changes its speed by more than the numbers are exact: a stop. A blend small enough for them would be some nanometres long */
    if (!(prev->ang_tolerance > 0.0) && turnChange(cx, prev, sg) * hmax > TP3_ANG_EPS) {
        return 0;
    }

    /* the tighter tolerance of the two moves, 0 = none, as in stock (tc.c, tcFindBlendTolerance) */
    double tol = TPN_TOL_SCALE * (prev->tolerance > 0.0 && sg->tolerance > 0.0 ? fmin(prev->tolerance, sg->tolerance) : fmax(prev->tolerance, sg->tolerance));
    if (thread) {
        tol = 0.0;              /* the spindle does not wait: the corner is as round as the speed of the thread needs it (below), at most hmax */
    } else if (tol > 0.0 && TPN_TOL_SCALE * cx->tan_tol > tol && tangentJoin(prev, sg)) {
        tol = TPN_TOL_SCALE * cx->tan_tol;
    }
    /* H6: E > 0 bounds the angles by E; E == 0 by the numerical allowance only (never unbounded): their speed does not change here (above) */
    double atol = prev->ang_tolerance > 0.0 ? prev->ang_tolerance * TPN_TOL_SCALE : TP3_ANG_EPS;
    double h = hmax;
    tpn_blend b;
    tpn_lim lim;
    int k, i;
    int lines = prev->geom.type == TPN_LINE && sg->geom.type == TPN_LINE;
    blendBuild(prev, sg, h, deg, kap, &b);
    if (tol > 0.0 || atol > 0.0) {
        tpn_vec w;
        for (k = 0; k < TPN_NAX; k++) {
            double t = (cx->ang_mask & (1u << k)) ? atol : tol;
            w.v[k] = t > 0.0 ? 1.0 / t : 0.0;
        }
        /* between two lines the blend only scales about the corner, and
         * its deviation with it */
        for (k = 0; k < 40; k++) {
            /* within P of the path and within P of the programmed junction point (section 1). H6 (W36): the
             * deviation is the certified upper bound, never the sampled estimate (which can understate); a blend
             * that cannot be certified counts as beyond the tolerance, and the sampled figure only guides how
             * much to shrink */
            double U, r, cdist;
            int cert = blendDev(prev, sg, &b, deg, kap, h, &w, &U, &cdist);
            if (U != U || cdist != cdist) {
                return 0;       /* fail closed: fmax would drop a NaN and certify the blend on the other figure */
            }
            r = fmax(U, cdist);
            if (!cert) {
                r = fmax(fmax(r, blendDeviation(prev, sg, &b, &w)), 1.0 + 1e-3);
            }
            if (r <= 1.0) {
                break;
            }
            if (lines) {
                /* exact scaling about the corner; aim a hair inside (the bound carries a rounding allowance that
                 * does not scale), and verify the new size on the next pass */
                h *= 0.9999 / r;
                blendBuild(prev, sg, h, deg, kap, &b);
                continue;
            }
            /* aim a little inside so a nearly linear corner ends here */
            h *= fmax(0.1, 0.99 / r);
            blendBuild(prev, sg, h, deg, kap, &b);
        }
        if (k == 40) {
            return 0;
        }
    }
    /* In a cut the longest blend inside the tolerance is taken: between two
     * lines it has the highest speed (the caps of tpnCurveCap fall with
     * 1 / sqrt(r) and r^(-2/3), r = h0 / h; at an arc a shorter one can have a
     * higher one when one axis is the limit). A corner that has a blend is never
     * a stop, as in stock (tp.c, tpChooseBestBlend: the kinds of blend are compared
     * with each other, never with a stop). Between two rapids (tp3_must_stop:
     * both are or none is) nothing is cut: there the fastest of a few sizes
     * and a stop is taken, since a longer blend is faster where it turns
     * hardest, but only with about the cube root of its length when the
     * jerk limits it, and it takes longer to cross. */
    double vwant = tp3_ovr_mul(fmin(prev->vreq, sg->vreq), speedFactor(cx));   /* the same word as blendParts' vcap: it is compared with lim.V below */
    /* judged at the programmed feed */
    double vr = fmin(fmin(prev->vreq, sg->vreq), fmin(prev->lim.V, sg->lim.V));
    /* The candidates are judged on the bounds of this blend scaled to
     * their size: exact between two lines, where the blend only scales
     * about the corner, an estimate elsewhere. The one taken gets its own
     * bounds. */
    tpn_parts pt;
    double h0 = h;
    blendParts(cx, ax, prev, sg, &b, deg, &pt);
    if (thread) {
        pt.vwant = 0.0;         /* the size below: with the shares of a corner that is not asked for more */
        vwant = fmax(prev->vthread, sg->vthread);
    }
    partLimits(ax, &pt, 1.0, &lim, sub);
    if (prev->canon_type == EMC_MOTION_TYPE_TRAVERSE && vr > 1e-6) {
        double hc = h;
        double Am = fmin(prev->lim.A, sg->lim.A) * TPN_BRAKE_SCALE, Jm = fmin(prev->lim.J, sg->lim.J) * TPN_BRAKE_SCALE;
        tp3_ctime best = { TPN_BIG, 0.0, 0.0 };
        int found = 0, worse = 0;
        for (k = 0; k <= TPN_SIZE_TRIES; k++, hc *= 0.5) {
            tpn_lim lc = lim, subc[TPN_NSUB];
            if (hc < 1e-6) {
                break;
            }
            if (k > 0) {
                partLimits(ax, &pt, h0 / hc, &lc, subc);
            } else {
                for (i = 0; i < TPN_NSUB; i++) {
                    subc[i] = sub[i];
                }
            }
            if (lc.V < 1e-6 || lc.A < 1e-9) {
                continue;
            }
            tp3_ctime t = cornerTime(prev, sg, hc, h0, kap, subc, vr);
            /* the time has one valley over the sizes: two sizes in a row
             * slower than the best end the search */
            if (found && cornerCmp(t, best, Am, Jm) >= 0.0 && ++worse >= 2) {
                break;
            }
            if (!found || cornerCmp(t, best, Am, Jm) < -0.01 * best.t) {
                worse = 0;
                found = 1;
                best = t;
                h = hc;
                lim = lc;
                for (i = 0; i < TPN_NSUB; i++) {
                    sub[i] = subc[i];
                }
            }
        }
        /* and a stop at the corner, which is also all that is left when no
         * blend is admissible */
        if (!found || cornerCmp(cornerTime(prev, sg, 0.0, h0, kap, 0, vr), best, Am, Jm) < -0.01 * best.t) {
            return 0;
        }
    }
    /* no longer than needed for the requested speed, but not below
     * TP3_BLEND_HMIN: the quintic's coefficients carry rounding of the
     * order 1e-16 |p|, which its bounds divide by H^2 and H^3, so a
     * micron blend far from the origin reads as curvature (TP3) */
    if (lim.V >= vwant && h > TP3_BLEND_HMIN) {
        double lo = fmax(h * 1e-3, TP3_BLEND_HMIN), hi = h;
        for (k = 0; k < 14; k++) {
            double mid = 0.5 * (lo + hi);
            tpn_lim lm;
            partLimits(ax, &pt, h0 / mid, &lm, 0);
            if (lm.V >= vwant) {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        h = hi;
        partLimits(ax, &pt, h0 / h, &lim, sub);
    }
    if (h != h0) {
        /* the limits of the blend taken, from its own coefficients: the
         * scaled bounds are exact for two lines in exact arithmetic, but
         * the rounding of a small blend does not scale with it (TP3 runs
         * this outside RT, so the extra evaluation costs nothing there) */
        blendBuild(prev, sg, h, deg, kap, &b);
        if (tol > 0.0 || atol > 0.0) {
            /* H6 (W36): the size search and the shrink to the requested speed pick h without looking at the
             * tolerances again; verify the blend taken, and fall back to the size the loop certified */
            tpn_vec w;
            double U, cdist;
            for (k = 0; k < TPN_NAX; k++) {
                double t = (cx->ang_mask & (1u << k)) ? atol : tol;
                w.v[k] = t > 0.0 ? 1.0 / t : 0.0;
            }
            if (!blendDev(prev, sg, &b, deg, kap, h, &w, &U, &cdist) || !(U <= 1.0) || !(cdist <= 1.0)) {
                tp3_cert_stats.join_recheck_fail++;
                h = h0;
                blendBuild(prev, sg, h, deg, kap, &b);
            }
        }
        blendParts(cx, ax, prev, sg, &b, deg, &pt);
        partLimits(ax, &pt, 1.0, &lim, sub);
    }
    if (thread) {
        for (k = 0; k < TPN_NSUB && prev->vcorner > 0.0; k++) {
            pt.vcap[k] = fmin(pt.vcap[k], prev->vcorner);
        }
        if (!threadLimits(ax, &b, deg, &pt, s_at_u0 + prev->geom.L - h, sg, h, vwant, cx->T, parts)) {
            return 0;
        }
    } else if (lim.V < 1e-6 || lim.A < 1e-9) {
        return 0;
    }
    *hout = h;
    *bout = b;
    if (!thread) {
        mergeParts(sub, parts);
    }
    for (i = 0; thread && i < parts->n; i++) {
        parts->lim2[i] = parts->lim[i];         /* a thread has no feed override */
    }
    if (!thread) {      /* D1 (B5): band 2, the same parts for the highest feed override (their speed cap for that feed, the
         * acceleration and jerk left at it); each region takes the smallest over its parts */
        tpn_lim sub2[TPN_NSUB], lim2;
        double vw = pt.vwant, vt = pt.vtop;
        pt.vwant = tp3_ovr_mul(vw, speedFactor(cx));
        if (pt.vtop < TPN_BIG) pt.vtop = fmax(prev->lim2.V, sg->lim2.V);
        partLimits(ax, &pt, 1.0, &lim2, sub2);
        pt.vwant = vw; pt.vtop = vt;
        for (i = 0; i < parts->n; i++) {
            int k0 = (int)(parts->f0[i] * TPN_NSUB + 0.5);
            int k1 = i + 1 < parts->n ? (int)(parts->f0[i + 1] * TPN_NSUB + 0.5) : TPN_NSUB;
            tpn_lim m = sub2[k0];
            for (k = k0 + 1; k < k1; k++) {
                m.V = fmin(m.V, sub2[k].V); m.A = fmin(m.A, sub2[k].A); m.J = fmin(m.J, sub2[k].J);
            }
            parts->lim2[i] = m;
        }
    }
    if (best_yet && !candFaster(prev, sg, &(tp3_cand){ h, kap, parts }, best_yet)) {
        return 0;       /* the proof below only lowers limits: what is no faster now is not faster after it */
    }
    /* chunk 3: the limits of the regions are proved against the judge's windows; a blend that cannot be
     * proved is refused (a stop at the corner), never published with limits the judge may reject */
    return tp3_blend_prove(ax, &b, deg, s_at_u0 + prev->geom.L - h, parts, 1);
}

/* q5f, q7f: the length along the blend is 2, 2.25 or 2.5 half lengths (never below 2: the tool would pass the corner faster than programmed). Each is a join of its own, with its size, tolerance, limits and proof; the fastest through the corner is taken.
 * Where the first keeps the programmed feed all the way, no other can be faster: its length is the way itself */
static int joinBest(tp3_bctx const *cx, tpn_axlim const *ax, tp3_bmove const *prev, double hmax,
        tp3_bmove const *sg, int deg, double *hout, tpn_blend *bout, tp3_bparts *parts, double s_at_u0)
{
    static const double kaps[3] = { 2.0, 2.25, 2.5 };
    double const vr = fmin(fmin(prev->vreq, sg->vreq), fmin(prev->lim.V, sg->lim.V));
    tp3_cand best = { 0.0, 0.0, parts };
    int k, i;
    for (k = 0; k < 3; k++) {
        tp3_bparts p;
        tpn_blend b;
        double h = 0.0;
        if (!joinDeg(cx, ax, prev, hmax, sg, deg, kaps[k], best.h > 0.0 ? &best : 0, &h, &b, &p, s_at_u0)
                || (best.h > 0.0 && !candFaster(prev, sg, &(tp3_cand){ h, kaps[k], &p }, &best))) {
            continue;
        }
        *hout = best.h = h;
        best.kap = kaps[k];
        *bout = b;
        *parts = p;
        if (k == 0) {
            for (i = 0; i < p.n && p.lim[i].V >= vr; i++) {
            }
            if (i == p.n) {
                break;
            }
        }
    }
    return best.h > 0.0;
}

/* the blend of the chosen shape; where h7 or q7f finds none (or has none: at an arc, in a synchronized run) the one of degree 5, as ever */
int tp3_join(tp3_bctx const *cx, tpn_axlim const *ax, tp3_bmove const *prev, double hmax,
        tp3_bmove const *sg, double *hout, tpn_blend *bout, int *bdeg, tp3_bparts *parts, double s_at_u0)
{
    int const lines = prev->geom.type == TPN_LINE && sg->geom.type == TPN_LINE && !prev->sync && !sg->sync;
    *bdeg = 7;
    if (lines && cx->shape == TP3_SHAPE_H7 && joinDeg(cx, ax, prev, hmax, sg, 7, 2.0, 0, hout, bout, parts, s_at_u0)) {
        return 1;
    }
    if (lines && cx->shape == TP3_SHAPE_Q7F && joinBest(cx, ax, prev, hmax, sg, 7, hout, bout, parts, s_at_u0)) {
        return 1;
    }
    *bdeg = 5;
    if (lines && cx->shape == TP3_SHAPE_Q5F) {
        return joinBest(cx, ax, prev, hmax, sg, 5, hout, bout, parts, s_at_u0);
    }
    return joinDeg(cx, ax, prev, hmax, sg, 5, 2.0, 0, hout, bout, parts, s_at_u0);
}

/* what the rates G allow along the way: the acceleration, and the jerk for the speed that is reached when the acceleration need not be taken back at the end: from rest v^3 = 4.5 J d^2, where a whole ramp
 * (tpnRampTime) has v^3 = J d^2 */
static void along(tpn_axlim const *ax, tpn_vec const *G, double *A, double *J)
{
    int i;
    *A = *J = TPN_BIG;
    for (i = 0; i < TPN_NAX; i++) {
        if (G->v[i] > 0.0) {
            *A = fmin(*A, ax->acc[i] / G->v[i]);
            *J = fmin(*J, 4.5 * ax->jerk[i] / G->v[i]);
        }
    }
}

double tp3_run_need(tpn_axlim const *ax, tp3_run_six const *q, double H, double v, double far)
{
    double A, J, need = 0.0;
    int k;
    for (k = 0; k < TPN_NSUB; k++) {
        const double u = fmin(q->cap[k], v);
        along(ax, &q->G[k], &A, &J);
        need = fmax(need, (k + 0.5) / TPN_NSUB * H + fmin(far, 0.5 * u * tpnRampTime(u, A, J)));
    }
    return need;
}

void tp3_run_caps(tpn_axlim const *ax, tpn_blend const *b, double top, double far, tp3_run_six *q)
{
    int i, k;
    for (k = 0; k < TPN_NSUB; k++) {
        tpn_blend part;
        double v = top;
        tpnBlendPart(b, (double)k / TPN_NSUB, (double)(k + 1) / TPN_NSUB, &part);
        tpnBlendBounds(&part, &q->G[k], &q->G1[k], &q->G2[k]);
        for (i = 0; i < TPN_NAX; i++) {
            const double g = q->G[k].v[i], g1 = q->G1[k].v[i], g2 = q->G2[k].v[i];
            v = g > 0.0 ? fmin(v, ax->vel[i] / g) : v;
            v = g1 > 0.0 ? fmin(v, sqrt(TP3_RUN_BEND * ax->acc[i] / g1)) : v;
            v = g2 > 0.0 ? fmin(v, cbrt(TP3_RUN_BEND * ax->jerk[i] / g2)) : v;
        }
        q->cap[k] = v;
    }
    q->need = tp3_run_need(ax, q, b->H, HUGE_VAL, far);
}

double tp3_run_speed(tpn_axlim const *ax, tp3_run_six const *q, int k, double const *at, double const *cap, int n, int i, double far)
{
    double A, J, v = cap[i], e;
    int j, dir;
    along(ax, &q->G[k], &A, &J);
    for (dir = -1; dir <= 1; dir += 2) {
        for (j = i + dir; j >= 0 && j < n; j += dir) {
            const double d = fabs(at[j] - at[i]);
            if (d > far || d >= 0.5 * v * tpnRampTime(v, A, J)) {
                break;          /* over this way v is reached even from rest */
            }
            if (cap[j] < v) {
                (void)sideTimeV(cap[j], v, A, J, d, &e);
                v = fmin(v, e);
            }
        }
    }
    return v;
}

/* the set for the sixths k0 .. k1 - 1 of a piece as one region: their lowest speed, and the split anew for the worst values of all of them. The lowest values of their own sets would not do: on an axis that hardly
 * moves there the worst bend of one sixth and that of another add up, and the proof takes the difference from the jerk, down to none */
static int runSet(tpn_axlim const *ax, tp3_run_six const *q, double const *v, int k0, int k1, tpn_lim *l)
{
    tpn_vec G = q->G[k0], G1 = q->G1[k0], G2 = q->G2[k0];
    double V = v[k0];
    int i, k;
    for (k = k0 + 1; k < k1; k++) {
        V = fmin(V, v[k]);
        for (i = 0; i < TPN_NAX; i++) {
            /* cppcheck-suppress arrayIndexOutOfBounds ; false: k < k1 and every caller has k1 <= TPN_NSUB */
            G.v[i] = fmax(G.v[i], q->G[k].v[i]);
            /* cppcheck-suppress arrayIndexOutOfBounds ; false: k < k1 and every caller has k1 <= TPN_NSUB */
            G1.v[i] = fmax(G1.v[i], q->G1[k].v[i]);
            /* cppcheck-suppress arrayIndexOutOfBounds ; false: k < k1 and every caller has k1 <= TPN_NSUB */
            G2.v[i] = fmax(G2.v[i], q->G2[k].v[i]);
        }
    }
    return V > 0.0 && tp3_lim_split(ax, &G, &G1, &G2, V, V, l);
}

int tp3_run_sets(tpn_axlim const *ax, tpn_blend const *b, tp3_run_six const *q, double const *v, double s0, tp3_bparts *parts)
{
    tpn_lim own, both, hi = { 0.0, 0.0, 0.0 };          /* hi: the largest own values in the region so far */
    int k, k0 = 0, n = 0;
    for (k = 0; k < TPN_NSUB; k++) {
        if (!runSet(ax, q, v, k, k + 1, &own)) {
            return 0;
        }
        if (n > 0) {            /* one region with the sixths before it, when that costs each of them little (TP3_BLEND_MERGE) */
            const tpn_lim up = { fmax(hi.V, own.V), fmax(hi.A, own.A), fmax(hi.J, own.J) };
            if (runSet(ax, q, v, k0, k + 1, &both) && similar(&both, &up)) {
                parts->lim[n - 1] = both;
                hi = up;
                continue;
            }
        }
        k0 = k;
        hi = own;
        parts->f0[n] = (double)k / TPN_NSUB;
        parts->lim[n++] = own;
    }
    parts->n = n;
    memcpy(parts->lim2, parts->lim, sizeof parts->lim2);        /* one set for every feed override */
    if (tp3_blend_prove(ax, b, 5, s0, parts, 0)) {
        return 1;
    }
    /* there is no stop at a corner to fall back to: where the regions cannot be proved one by one (two neighbours that end equal), the piece gets one */
    parts->n = 1;
    if (!runSet(ax, q, v, 0, TPN_NSUB, &parts->lim[0])) {
        return 0;
    }
    parts->lim2[0] = parts->lim[0];
    return tp3_blend_prove(ax, b, 5, s0, parts, 0);
}
