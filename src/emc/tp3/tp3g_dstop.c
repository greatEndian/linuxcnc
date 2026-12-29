/* tp3g_dstop.c: the direct stop. See tp3g_dstop.h for the rule. Port of dstop.py (version 22): the names in the comments are its functions.
 * Build flags as every generator module: -ffp-contract=off -fno-builtin-pow. */
#include <math.h>
#include <string.h>
#include "tp3g_dstop.h"

#define DS_EPS 2.220446049250313e-16
#define DS_MARG 1e-10                   /* neighbouring rows that differ by less are equal: real tables show rounding <= 1e-11, real differences >= 1e-7 */
#define DS_TOLA (1.0 + 1e-12)           /* rounding tolerance of the planner's own check (TP3G_TOL_NOISE) */
#define DS_TOLB (1.0 + 5e-13)           /* half of it, for speed and acceleration at a row border: the check's own rounding has the other half */
#define DS_AIM (1.0 - 2e-11)            /* ramps aim this much below the allowed braking, at most 5e-7 mm/s^2 (the checker's braking rule lets 1e-6 pass): rounding never leaves the table */
#define DS_RSV 0x1p-30                  /* mm/s^2, and at least so much: the reserve of the speed curve (S7_CAP_DA). Up to half of it can be hidden in the state a stop starts from (tp3g_stream7.c: a rest of
                                         * acceleration below that counts as zero), and it is still there where the stop brakes hardest. Below 46 mm/s^2 DS_AIM alone is less than that */
#define DS_HM 1.000001e-9               /* the publisher's shortest piece (1 ns): no change of jerk closer than that to a border */
#ifndef DS_ZT
#define DS_ZT DS_HM                     /* s: the border zones are at least that long. TEST ONLY: -DDS_ZT=1.000001e-5 = the zone of version S1 */
#endif
#define DS_HMAX 1e6                     /* s: longer than any real piece */
#define DS_NIT 40                       /* upper limit of steps of one root; the answer is always the last moment known to be good */

enum { DS_SPEED, DS_RESERVE };          /* what ds_last keeps >= 0: the speed left, or the reserve of allowed braking */

const char *tp3g_dstop_why(int code)
{
    static const char *const nm[TP3G_DSW_N] = { "-", "range", "late", "jerk", "let", "seg", "pieces", "input", "outside", "fast" };

    return code >= 0 && code < TP3G_DSW_N ? nm[code] : "?";
}

static double ds_sq(double y) { return y > 0.0 ? sqrt(y) : 0.0; }                          /* sq */
static int ds_low(double p, double q) { return p < q * (1.0 - DS_MARG); }                  /* low: really lower */
static double ds_ne(double p, double q) { return p < q && !ds_low(p, q) ? p : q; }          /* ne: q, or p when it is lower by rounding only */

static double ds_wz(double s)                                                               /* WZ: the checker's border zone (chk_win_w) */
{
    s = fabs(s);
    return 1e-9 + (64.0 * DS_EPS * (s + s) + 1e-12);
}

/* WA: the place at which the border tests look, a hair in front of that zone: 8 rounding steps of a place (at 0.01 mm/s one of them already changes the
 * acceleration by 1e-6 mm/s^2) */
static double ds_wa(double s) { return ds_wz(s) + 16.0 * DS_EPS * fabs(s); }

static tp3g_dst ds_ev(double x, double v, double a, double j, double h)                     /* ev: chk_eval, same order of operations */
{
    tp3g_dst o;

    o.x = x + (v * h + a * h * h / 2.0 + j * h * h * h / 6.0);
    o.v = v + a * h + j * h * h / 2.0;
    o.a = a + j * h;
    return o;
}

static double ds_dist(double v, double a, double A, double J)                               /* dist: length of the plain stop (-J, hold -A, +J) */
{
    double w = v + a * a / (2.0 * J), D;

    if (w < 0.0)
        w = 0.0;
    D = w <= A * A / J ? w * sqrt(w / J) : w * w / (2.0 * A) + w * A / (2.0 * J);
    return D + w * a / J - a * a * a / (6.0 * J * J);
}

static double ds_cross(double x, double v, double a, double j, double h, double xe)         /* tcross: time in [0, h] at which the piece reaches xe */
{
    const double d = xe - x, tol = 1e-13 + 2.0 * DS_EPS * fabs(xe);
    double lo = 0.0, hi = h, t;
    int i;

    if (!(d > 0.0))
        return 0.0;
    t = v > 0.0 ? d / v : 0.5 * h;
    if (!(0.0 < t && t < h))
        t = 0.5 * h;
    for (i = 0; i < 80; i++) {                                                              /* Newton inside a bracket */
        const double f = v * t + a * t * t / 2.0 + j * t * t * t / 6.0 - d;
        double s, n;

        if (fabs(f) <= tol)
            return t;
        if (f < 0.0)
            lo = t;
        else
            hi = t;
        s = v + a * t + j * t * t / 2.0;
        n = s > 0.0 ? t - f / s : 0.5 * (lo + hi);
        if (!(lo < n && n < hi))
            n = 0.5 * (lo + hi);
        if (n == t)
            return t;
        t = n;
    }
    return t;
}

static void ds_add(tp3g_dsres *r, double xb, double J, double A, int m, int row, double vb)
{
    tp3g_dsg *g = &r->g[r->ns++];

    g->xb = xb;
    g->J = J;
    g->A = A;
    g->m = m;
    g->r = row;
    g->vb = vb;
}

static double ds_s1(const tp3g_tab *t, int m) { return m < t->n - 1 ? t->s0[m + 1] : t->s1end; }

static int ds_rowof(const tp3g_tab *t, double x)                                            /* rowof: the row a stop from x starts in */
{
    int lo = 0, hi = t->n - 1;

    while (lo < hi) {
        const int m = lo + (hi - lo) / 2;

        if (x < ds_s1(t, m) - 1e-9)
            hi = m;
        else
            lo = m + 1;
    }
    return lo;
}

static int ds_rowok(const tp3g_tab *t, int m)                                               /* every row is looked at once, before its first use; its allowed braking takes */
{
    const double e = ds_s1(t, m);                                                           /* at least 2 ns to reach */

    return 0.0 < t->J[m] && t->J[m] < INFINITY && 2.0 * DS_HM * t->J[m] <= t->A[m] && t->A[m] < INFINITY && t->V[m] > 0.0 && t->V[m] < INFINITY &&
           t->s0[m] <= e && e < INFINITY;
}

/* left: does a stop from x (row i) touch the row before row m? Every later row is entered from the row before it; the first one only when x lies in its
 * border zone */
static int ds_left(const tp3g_tab *t, int m, int i, double x) { return m > i || (m > 0 && x <= t->s0[m] + ds_wz(t->s0[m])); }

/* own: the jerk of row m when the next row is not touched */
static double ds_own(const tp3g_tab *t, int m, int i, double x) { return ds_left(t, m, i, x) ? ds_ne(t->J[m - 1], t->J[m]) : t->J[m]; }

/* a stop that comes to rest in segment s may end a hair behind an inner border (inside the checker's border window), never behind the end of the table */
static double ds_xe(const tp3g_dsres *r, int s) { return tp3g_pymin(r->g[s].xb + 0.4e-9, r->g[r->ns - 1].xb); }

/* Tab: the segments of the rows the stop can touch: from the row of x to one row behind the farthest place that the plain stop with the smallest
 * limits so far can reach. A plain stop that ends in the border zone at the end of a row (below, tz) can not use that row's limits to its end, so the
 * row counts as passed. Braking harder ends earlier, so the direct stop never needs a row behind that. Returns a TP3G_DSW_ code */
static int ds_table(tp3g_dsres *r, const tp3g_tab *t, double x, double v, double a)
{
    const double *s0 = t->s0, *V = t->V, *A = t->A, *J = t->J;
    const int n = t->n;
    int i = ds_rowof(t, x), e, m, k;
    double Jm, Am, xe, vp;

    r->ns = 0;
    if (!i && t->released)
        tp3g_ring_refuse(__FILE__, __LINE__, "direct stop row i - 1", x);                   /* a released row stood before this one: its border zone cannot be judged */
    if (!ds_rowok(t, i) || (i > 0 && !ds_rowok(t, i - 1)))
        return TP3G_DSW_INPUT;
    Jm = J[i];
    Am = A[i];
    if (i > 0) {
        Jm = tp3g_pymin(Jm, J[i - 1]);
        Am = tp3g_pymin(Am, A[i - 1]);
    }
    xe = x + ds_dist(v, a, Am, Jm);
    vp = v + (a > 0.0 ? a * a / (2.0 * Jm) : 0.0);                                          /* the highest speed; the zones are DS_ZT of it long, or 4 ds_wz, which is below 1e-6 */
    for (e = i; e < n - 1 && xe + tp3g_pymax(1e-6, DS_ZT * vp) > ds_s1(t, e); ) {
        e++;
        if (!ds_rowok(t, e))
            return TP3G_DSW_INPUT;
        if (J[e] < Jm || A[e] < Am) {
            Jm = tp3g_pymin(Jm, J[e]);
            Am = tp3g_pymin(Am, A[e]);
            xe = x + ds_dist(v, a, Am, Jm);
            vp = v + (a > 0.0 ? a * a / (2.0 * Jm) : 0.0);
        }
    }
    if (e == n - 1 && xe > ds_s1(t, e)) {                                                    /* the plain stop does not fit: can any braking take this speed away before the */
        double w = A[i] * (ds_s1(t, i) - x);                                                /* end? v dv = a dx >= -A dx in every stop: if not, no stop exists */

        for (m = i + 1; m < n; m++)
            w += A[m] * (ds_s1(t, m) - s0[m]);
        if (0.5 * v * v > (1.0 + 1e-9) * w)
            return TP3G_DSW_RANGE;
    }
    for (m = e + 1; m < n && m - e < 3; m++)
        if (!ds_rowok(t, m))
            return TP3G_DSW_INPUT;
    e = e < n - 1 ? e + 1 : n - 1;
    if (e - i + 1 > TP3G_DS_MAXS / 3)
        return TP3G_DSW_PIECES;
    for (m = i; m <= e; m++) {
        const double b = ds_s1(t, m), vb = tp3g_pymin(vp, V[m]);
        double jm = J[m], am = A[m], hz = x, tz = b, Jh, Jt, Ah, At;

        if (ds_left(t, m, i, x)) {                                                          /* a neighbour that is lower by rounding only: its value for the whole row, */
            jm = ds_ne(J[m - 1], jm);                                                       /* so that no piece has to be changed afterwards */
            am = ds_ne(A[m - 1], am);
        }
        if (m < n - 1) {
            jm = ds_ne(J[m + 1], jm);
            am = ds_ne(A[m + 1], am);
        }
        Jh = Jt = jm;
        Ah = At = am;
        if (m > 0 && x < s0[m] + 2.0 * ds_wz(s0[m]) && (ds_low(J[m - 1], J[m]) || ds_low(A[m - 1], A[m]))) {
            hz = s0[m] + tp3g_pymax(4.0 * ds_wz(s0[m]), DS_ZT * vp);
            Jh = tp3g_pymin(J[m - 1], jm);
            Ah = tp3g_pymin(A[m - 1], am);
        }
        if (m < n - 1 && (ds_low(J[m + 1], J[m]) || ds_low(A[m + 1], A[m]))) {
            tz = b - tp3g_pymax(4.0 * ds_wz(b), DS_ZT * vp);
            Jt = tp3g_pymin(J[m + 1], jm);
            At = tp3g_pymin(A[m + 1], am);
            if (tz < x + 1.1e-9 * vp)                                                       /* less than 1 ns to the zone: its limits from here on */
                tz = x;
        }
        if (hz >= tz - 1.1e-9 * vp && (hz > x || tz < b)) {
            ds_add(r, b, tp3g_pymin(Jh, Jt), tp3g_pymin(Ah, At), m, m, vb);
            continue;
        }
        if (hz > x)
            ds_add(r, hz, Jh, Ah, -1, m, vb);
        if (tz < b) {
            if (tz > x)
                ds_add(r, tz, jm, am, -1, m, vb);
            ds_add(r, b, Jt, At, m, m, vb);
        } else
            ds_add(r, b, jm, am, m, m, vb);
    }
    for (k = r->ns - 1; k >= 0; k--) {
        tp3g_dsg *g = &r->g[k];

        g->U = tp3g_pymax(tp3g_pymin(g->A * DS_AIM, g->A - DS_RSV), g->A - 5e-7);
        g->ca = INFINITY;
        g->jx = g->jr = g->J;
        if (k < r->ns - 1) {
            const tp3g_dsg *q = g + 1;

            g->ca = tp3g_pymin(q->A, q->ca + q->J * (q->xb - g->xb) / q->vb);
            g->jr = tp3g_pymin(g->J, q->jr);
            g->jx = tp3g_pymax(g->J, q->jx);
        }
    }
    return TP3G_DSW_NONE;
}

/* time at which the braking b of (v, -b) is eased away with the jerk J, or at which the speed ends before that */
static double ds_tease(double v, double b, double J)
{
    const double w = v - b * b / (2.0 * J);

    return w >= 0.0 ? b / J : (b - ds_sq(b * b - 2.0 * J * v)) / J;
}

enum { DS_ALL, DS_BORDERS, DS_SIGNS };                                                       /* what is asked of the walk: everything; only *c and *z (it ends at the first
 * border that forbids it, or when the braking is certainly early enough for all of them); only whether speed 0 comes first and whether a border forbids it */
/* E: ease from X (in segment s) with the full jerk of each segment. Returns the speed left when the braking reaches 0, negative = speed 0 comes
 * first; *c = the first segment entered with more braking than it allows, or -1; *z = the smallest reserve of allowed braking at the borders passed
 * (as a part of it). When the work of this stop is used up, every answer is "forbidden" and tp3g_dstop refuses the stop */
static double ds_ease(tp3g_dsres *r, tp3g_dst X, int s, int *c, double *z, int ask)
{
    *c = -1;
    *z = 1.0;
    for (;;) {
        const tp3g_dsg *g = &r->g[s];
        const double b = -X.a, J = g->J;
        double t, q;

        if (++r->work > TP3G_DS_MAXW) {
            *c = s;
            *z = -1.0;
            return -1.0;
        }
        if (b <= 0.0)
            return X.v;
        if (ask != DS_ALL && (*c >= 0 || b <= g->ca) && (ask == DS_BORDERS || 2.0 * g->jr * X.v >= b * b))
            return X.v;
        if (ask == DS_SIGNS && 2.0 * g->jx * X.v < b * b)
            return -1.0;
        t = ds_tease(X.v, b, J);
        if (s == r->ns - 1 || X.x + (X.v * t - b * t * t / 2.0 + J * t * t * t / 6.0) <= g->xb)
            return X.v - b * b / (2.0 * J);
        t = ds_cross(X.x, X.v, X.a, J, t, g->xb);
        X = ds_ev(X.x, X.v, X.a, J, t);
        s++;
        if (!(X.v > 0.0))
            return -1e-300;
        q = 1.0 + X.a / r->g[s].U;
        if (q < *z)
            *z = q;
        if (*c < 0 && -X.a > r->g[s].A * DS_TOLA)
            *c = s;
    }
}

static int ds_bad(tp3g_dsres *r, tp3g_dst X, int s)                                   /* bad: easing from here is forbidden by a border ahead */
{
    double z;
    int c;

    (void)ds_ease(r, X, s, &c, &z, DS_BORDERS);
    return c >= 0 || -X.a > r->g[s].A * DS_TOLA;
}

static tp3g_dsp ds_piece(tp3g_dst X, double j, double h, int s)
{
    tp3g_dsp p;

    p.x = X.x;
    p.v = X.v;
    p.a = X.a;
    p.j = j;
    p.h = h;
    p.s = s;
    return p;
}

static tp3g_dst ds_at(const tp3g_dsp *p, double t)                                          /* the state t behind the start of the piece */
{
    tp3g_dst X;

    if (t > 0.0)
        return ds_ev(p->x, p->v, p->a, p->j, t);
    X.x = p->x;
    X.v = p->v;
    X.a = p->a;
    return X;
}

/* step: the hardest braking from X to the end of segment s, at most 3 pieces in Q. *Y = its end; returns 1 = the end of the segment is reached,
 * 0 = speed 0 comes before */
static int ds_step(const tp3g_dsres *r, tp3g_dst X, int s, tp3g_dsp *Q, int *nq, tp3g_dst *Y)
{
    const tp3g_dsg *g = &r->g[s];
    const double J = g->J, A = g->U, d = X.a + A;                                           /* d = braking still missing, or (negative) too much of it */
    double Lj[3] = { 0.0, 0.0, 0.0 }, Lh[3] = { INFINITY, INFINITY, INFINITY };
    int nl = 1, n = 0, i;

    if (X.a > 0.0) {
        Lj[0] = Lj[1] = -J;
        Lh[0] = X.a / J;
        Lh[1] = A / J;
        nl = 3;
    } else if (d > 5e-7 || X.a < -g->A * DS_TOLA) {
        if (fabs(d) < J * DS_HM) {                                                          /* less than 1 ns of full jerk away: the jerk that fits into 1 ns, so the hold has */
            Lj[0] = -d / DS_HM;                                                             /* the full braking (held a little lower for the whole stop, the checker's braking */
            Lh[0] = DS_HM;                                                                  /* rule sees it) */
        } else {
            Lj[0] = d > 0.0 ? -J : J;
            Lh[0] = fabs(d) / J;
        }
        nl = 2;
    }
    for (i = 0; i < nl; i++) {
        double j = Lj[i], h = Lh[i];

        if (j <= 0.0 && (h == INFINITY || X.v + X.a * h + j * h * h / 2.0 <= 0.0))          /* speed 0 inside this piece */
            h = j == 0.0 ? X.v / -X.a : (X.a + ds_sq(X.a * X.a - 2.0 * j * X.v)) / -j;
        *Y = ds_ev(X.x, X.v, X.a, j, h);
        if (Y->x >= g->xb) {
            h = ds_cross(X.x, X.v, X.a, j, h, g->xb);
            if (j == 0.0 && h < DS_HM && n > 0 && Q[n - 1].j < 0.0) {                       /* the hold would last less than 1 ns: the ramp before it */
                const double h1 = Q[--n].h;                                                 /* runs on to the border with a hair less jerk */

                X = ds_at(&Q[n], 0.0);
                j = -(A + X.a) / (h1 + h);
                h = ds_cross(X.x, X.v, X.a, j, (h1 + h) * (1.0 + 1e-6), g->xb);
            }
            *Y = ds_ev(X.x, X.v, X.a, j, h);
            Q[n++] = ds_piece(X, j, h, s);
            *nq = n;
            return 1;
        }
        Q[n++] = ds_piece(X, j, h, s);
        X = *Y;
        if (j != 0.0 && X.v > 0.0)
            X.a = X.a > 0.0 || n < nl - 1 ? 0.0 : -A;
        else
            break;
    }
    *Y = X;
    *nq = n;
    return 0;
}

/* alone: the moment in the piece from which easing with the jerk J all the way ends with speed 0 and braking 0 together; INFINITY = none in this piece */
static double ds_alone(const tp3g_dsp *p, double J)
{
    if (p->j == -J)
        return (p->a + ds_sq(J * p->v + p->a * p->a / 2.0)) / J;
    return p->j == 0.0 && p->a < 0.0 ? (p->v - p->a * p->a / (2.0 * J)) / -p->a : INFINITY;
}

/* the kept value of ds_last when letting go at the time t of the piece */
static double ds_kept(tp3g_dsres *r, const tp3g_dsp *p, double t, int kind)
{
    const tp3g_dst Y = ds_at(p, t);
    double w, z;
    int c;

    if (!(Y.v > 0.0))
        return -1.0;
    w = ds_ease(r, Y, p->s, &c, &z, kind == DS_SPEED ? DS_ALL : DS_BORDERS);
    return kind == DS_SPEED ? w : z;
}

/* last: the largest time in the piece at which the kept value is still >= 0, to the tolerance tol; -1 = nowhere. *g = its value at the end of the piece (< 0); after
 * "nowhere" its value at the start, which is the end of the piece before. The kept value can change its sign more than once (rows with little jerk further on), so the search goes
 * back from the first guess t, when that lies inside the piece, and finds the change next to it */
static double ds_last(tp3g_dsres *r, const tp3g_dsp *p, int kind, double *g, double tol, double t)
{
    double lo = 0.0, hi = p->h, gh = *g, gl, keep, d = 0.0, f = -1.0;
    int side = 0, n = 0;

    while (0.0 < t && t < p->h && n < DS_NIT) {
        n++;
        f = ds_kept(r, p, t, kind);
        if (f >= 0.0) {
            lo = t;
            break;
        }
        hi = t;
        gh = f;
        d = tp3g_pymax(tp3g_pymax(2.0 * d, f / (p->a + p->j * t)), 1e-6 * p->h);
        t -= d;
    }
    if (!(f >= 0.0)) {
        f = ds_kept(r, p, 0.0, kind);
        if (!(f >= 0.0)) {
            *g = f;
            return -1.0;
        }
    }
    keep = gl = f;
    while (n < DS_NIT && keep > tol && hi - lo > 1e-15) {
        t = lo + (hi - lo) * gl / (gl - gh);
        n++;
        if (!(lo < t && t < hi) || n % 8 == 0)
            t = 0.5 * (lo + hi);
        f = ds_kept(r, p, t, kind);
        if (f >= 0.0) {
            lo = t;
            keep = gl = f;
            if (side == 1)
                gh *= 0.5;
            side = 1;
        } else {
            hi = t;
            gh = f;
            if (side == -1)
                gl *= 0.5;
            side = -1;
        }
    }
    return lo;
}

static double ds_snap(double h, double t, int border)                                       /* snap: right before a border = 1 ns before it, right behind one = at it */
{
    if (border && 0.0 < h - t && h - t < DS_HM)
        t = h - DS_HM;
    return t >= DS_HM ? t : 0.0;
}

/* land: the stop that ends inside this segment. *k, *tk = the piece and the moment to let go, *Z = the state there. 0 = none */
static int ds_land(const tp3g_dsres *r, const tp3g_dsp *Q, int nq, int s, int *k, double *tk, tp3g_dst *Z)
{
    const double J = r->g[s].J;
    int i;

    for (i = 0; i < nq; i++) {
        const tp3g_dsp *p = &Q[i];
        double t;

        if (p->a > 0.0 || p->j > 0.0 || (p->j < 0.0 && p->j != -J))
            continue;
        t = ds_alone(p, J);
        if (t < 0.0)
            return 0;                                                                       /* already past it */
        if (t <= p->h) {
            if (t < DS_HM)
                t = 0.0;
            *Z = ds_at(p, t);
            if (!(Z->v > 0.0 && Z->a < 0.0) || Z->x + 2.0 * Z->v * Z->v / (-3.0 * Z->a) > ds_xe(r, s))
                return 0;
            *k = i;
            *tk = t;
            return 1;
        }
    }
    return 0;
}

/* before: the state at the place where the checker's border zone begins, one zone before the border at the end of segment s: the next row's V and A hold from
 * there on */
static tp3g_dst ds_before(const tp3g_dsres *r, const tp3g_dsp *Q, int nq, int s)
{
    const double xb = r->g[s].xb, xw = xb - ds_wa(xb);
    int i;

    for (i = nq - 1; i >= 0; i--)
        if (Q[i].x < xw)
            return ds_ev(Q[i].x, Q[i].v, Q[i].a, Q[i].j, ds_cross(Q[i].x, Q[i].v, Q[i].a, Q[i].j, Q[i].h, xw));
    return ds_at(&Q[0], 0.0);                                                               /* the segment (or the start) lies inside the zone */
}

/* peak: the start still accelerates. The planner's check compares the speed peak inside a piece with the lowest V of ALL rows the piece touches
 * (reach 1e-9 mm). Where a row that is only touched at an end allows less than the peak, the piece is cut 1 ns wide around its peak. */
static void ds_peak(const tp3g_tab *t, tp3g_dsres *r, tp3g_dst X)
{
    int m = r->g[0].r, i, k;

    for (i = 0; i < r->npc && X.a > 0.0; i++) {
        const double j = r->pc[i].j, h = r->pc[i].h;
        const tp3g_dst Y = ds_ev(X.x, X.v, X.a, j, h);

        if (Y.a < 0.0) {
            const double tp = -X.a / j;
            double q[3], vl;
            int lo, hi, n = 0;

            while (m < t->n - 1 && X.x >= ds_s1(t, m) - 1e-9)
                m++;
            lo = m > 0 && X.x <= t->s0[m] + 2e-9 ? m - 1 : m;
            hi = m < t->n - 1 && Y.x >= ds_s1(t, m) - 2e-9 ? m + 1 : m;
            for (vl = t->V[lo], k = lo + 1; k <= hi; k++)
                vl = tp3g_pymin(vl, t->V[k]);
            if (!(X.v - X.a * X.a / (2.0 * j) > vl * (1.0 - 1e-9)) || r->npc > TP3G_DS_MAXP - 2)
                return;
            q[0] = tp - 0.5 * DS_HM;
            q[2] = h - tp3g_pymax(tp + 0.5 * DS_HM, DS_HM);                                 /* a peak at the very start: not shorter than 1 ns either */
            if (q[0] < DS_HM)
                q[0] = 0.0;
            if (q[2] < DS_HM)
                q[2] = 0.0;
            q[1] = h - q[0] - q[2];
            for (k = 0; k < 3; k++)
                n += q[k] > 0.0;
            memmove(&r->pc[i + n], &r->pc[i + 1], (size_t)(r->npc - i - 1) * sizeof(r->pc[0]));
            r->npc += n - 1;
            for (k = 0; k < 3; k++)
                if (q[k] > 0.0) {
                    r->pc[i].j = j;
                    r->pc[i].h = q[k];
                    TP3G_PO(r->pc[i]);
                    i++;
                }
            return;
        }
        X = Y;
    }
}

/* finish: let go at X in segment s, behind the np pieces of r->p: full jerk by segment, the last stretch lands exactly; then the pieces are joined.
 * The landing jerk is what the state needs. When rounding of the state asks for more than the allowed one, the allowed jerk takes the acceleration to 0;
 * the speed left over, v (over - 1), stays under half of the bound for rest of the planner's own check (tp3g_finish_s: 1e-9 mm/s). Returns a TP3G_DSW_ code */
static int ds_finish(tp3g_dsres *r, const tp3g_tab *t, int np, tp3g_dst X, int s)
{
    tp3g_dsp *P = r->p;
    int k, brk = 1;

    for (;;) {
        const tp3g_dsg *g = &r->g[s];
        const double b = -X.a;
        double d, jl, over, h;

        if (np > TP3G_DS_MAXP - 8)
            return TP3G_DSW_PIECES;
        if (!(b > 0.0 && X.v > 0.0))
            return TP3G_DSW_LET;
        d = 2.0 * X.v * X.v / (3.0 * b);
        jl = b * b / (2.0 * X.v);
        over = jl / g->J;
        if (X.x + d <= ds_xe(r, s) && (over - 1.0) * X.v <= 5e-10) {                        /* one jerk to v = a = 0, inside this segment */
            if (!(2.0 * X.v / b <= DS_HMAX))
                return TP3G_DSW_RANGE;
            P[np++] = over > 1.0 ? ds_piece(X, g->J, b / g->J, s) : ds_piece(X, jl, 2.0 * X.v / b, s);
            break;
        }
        if (X.x + d <= g->xb)
            return TP3G_DSW_JERK;
        if (s == r->ns - 1)
            return TP3G_DSW_RANGE;
        h = ds_cross(X.x, X.v, X.a, g->J, ds_tease(X.v, b, g->J), g->xb);
        P[np++] = ds_piece(X, g->J, h, s);
        X = ds_ev(X.x, X.v, X.a, g->J, h);
        s++;
    }
    r->npc = 0;
    for (k = 0; k < np; k++) {                                                              /* neighbours with the same jerk inside one row = one piece */
        const tp3g_dsg *g = &r->g[P[k].s];
        const double j = P[k].j, h = P[k].h;
        const int b = k + 1 < np && g->m >= 0 && P[k + 1].s > P[k].s;
        double vk = P[k].v;

        if (k + 1 < np && P[k + 1].s == P[k].s && P[k + 1].j == j) {                        /* one jerk in one segment is one piece */
            const double h2 = P[k + 1].h;

            P[k + 1] = P[k];
            P[k + 1].h = h + h2;
            continue;
        }
        if (k > 0 && P[k].s > P[k - 1].s && r->g[P[k - 1].s].m >= 0 && P[k].a < 0.0) {      /* its highest speed in this segment's reach: the next row's V holds from one */
            const double w = r->g[P[k - 1].s].xb;                                           /* zone before the border on */

            vk = tp3g_pymin(P[0].v, sqrt(vk * vk - 2.0 * P[k].a * tp3g_pymax(0.0, tp3g_pymin(ds_wa(w), w - P[0].x))));
        }
        if (tp3g_pymax(vk, P[k].v) > g->vb * DS_TOLB)                                       /* the easing knows only the braking ahead, not the speed (cannot happen */
            return TP3G_DSW_FAST;                                                           /* on a path that keeps the limits) */
        if (!(h > 0.0)) {
            brk = brk || b;
            continue;
        }
        if (!brk && r->pc[r->npc - 1].j == j)
            r->pc[r->npc - 1].h += h;
        else {
            r->pc[r->npc].j = j;
            r->pc[r->npc].h = h;
            TP3G_PO(r->pc[r->npc]);
            r->npc++;
        }
        brk = b;
    }
    if (P[0].a > 0.0)
        ds_peak(t, r, ds_at(&P[0], 0.0));
    return TP3G_DSW_NONE;
}

/* plan: the rule. P = r->p, the pieces chosen so far; "mark" = the last segment start from which letting go was legal. Returns a TP3G_DSW_ code */
static int ds_plan(tp3g_dsres *r, const tp3g_tab *t, tp3g_dst X)
{
    const int N = r->ns;
    tp3g_dsp *P = r->p, Q[4], p = { 0.0, 0.0, 0.0, 0.0, 0.0, 0 };
    const double x0 = X.x;
    tp3g_dst Y = { 0.0, 0.0, 0.0 }, Z = Y, mx = Y;
    int s = 0, np = 0, mark = 0, mn = 0, ms = 0, nq = 0, reach = 0, s2, k = 0, c = -1, end, sz, kl, hit, got;
    double w, z, tk = 0.0, tl, ge, h;

    for (;;) {
        r->work++;
        if (np > TP3G_DS_MAXP - 8 || r->work > TP3G_DS_MAXW)
            return TP3G_DSW_PIECES;
        if (s >= N)
            return TP3G_DSW_RANGE;
        if (!(r->g[s].xb > X.x)) {
            s++;
            continue;
        }
        got = 0;
        if (X.a > 0.0) {
            const double jl = r->g[s].J, jo = ds_own(t, r->g[s].r, r->g[0].r, x0);

            if (jl < jo && !ds_low(jl, jo)) {                                               /* the next row allows less by rounding only. When the stop ends before it, that */
                r->g[s].J = jo;                                                             /* row is not touched: the whole jerk of this row, as the checker's braking rule */
                reach = ds_step(r, X, s, Q, &nq, &Y);                                       /* wants while the acceleration of the start is taken back */
                got = (nq > 1 ? Q[1].v : Y.v) <= r->g[s].vb * DS_TOLB && ds_land(r, Q, nq, s, &k, &tk, &Z) &&
                      Z.x + 2.0 * Z.v * Z.v / (-3.0 * Z.a) <= r->g[s].xb - 2.0 * ds_wz(r->g[s].xb);
                if (!got)
                    r->g[s].J = jl;
            }
        }
        if (!got) {
            reach = ds_step(r, X, s, Q, &nq, &Y);
            if (X.a > 0.0 && (nq > 1 ? Q[1].v : Y.v) > r->g[s].vb * DS_TOLB)                /* the speed must peak above what the row allows: full jerk is the fastest way */
                return TP3G_DSW_LATE;                                                       /* to end an acceleration */
            got = ds_land(r, Q, nq, s, &k, &tk, &Z);
        }
        s2 = reach ? s + 1 : s;
        if (got) {
            memcpy(&P[np], Q, (size_t)k * sizeof(Q[0]));
            np += k;
            if (tk > 0.0) {
                P[np] = Q[k];
                P[np++].h = tk;
            }
            return ds_finish(r, t, np, Z, s);
        }
        if (reach && s2 >= N)
            return TP3G_DSW_RANGE;
        if (reach && r->g[s].m >= 0) {                                                      /* the same at a row border: too fast, or accelerating too much */
            Z = ds_before(r, Q, nq, s);
            if (tp3g_pymax(Z.a, Y.a) > r->g[s2].A * DS_TOLB || tp3g_pymax(Z.v, Y.v) > r->g[s2].vb * DS_TOLB)
                return TP3G_DSW_LATE;
        }
        end = 0;                                                                            /* letting go at the end of this segment: 0 legal, 1 speed 0 comes first, */
        if (!(Y.v > 0.0))                                                                   /* 2 a border ahead forbids it */
            end = 1;
        else if (Y.a < 0.0 && !(Y.v >= Y.a * Y.a / (2.0 * r->g[s2].jr) && -Y.a <= (reach ? r->g[s].ca * DS_TOLA : r->g[s].ca))) {
            w = ds_ease(r, Y, s2, &c, &z, DS_SIGNS);
            if (reach && c < 0 && -Y.a > r->g[s2].A * DS_TOLA)
                c = s2;
            end = w < 0.0 ? 1 : c >= 0 ? 2 : 0;
        }
        if (end != 0 && !mark) {
            mark = 1;
            mn = np;
            mx = X;
            ms = s;
        }
        /* legal, or a later moment can still be right (the stop then ends before the border that spoils this one): go on along the hardest braking */
        if (end == 0 || (reach && -Y.a <= r->g[s2].A * DS_TOLA && Y.v > Y.a * Y.a / (2.0 * r->g[s2].jx))) {
            memcpy(&P[np], Q, (size_t)nq * sizeof(Q[0]));
            np += nq;
            X = Y;
            s = s2;
            if (end == 0)
                mark = 0;
            continue;
        }
        /* nothing ahead: back to where letting go was still legal; the moment lies in that segment. Is it this one, its braking (Q, Y) and its end are at hand */
        mark = 0;
        if (s != ms) {
            np = mn;
            X = mx;
            s = ms;
            reach = ds_step(r, X, s, Q, &nq, &Y);
            s2 = reach ? s + 1 : s;
            end = !(Y.v > 0.0) || ds_ease(r, Y, s2, &c, &z, DS_SIGNS) < 0.0 ? 1 : 2;
        }
        kl = -1;                                                                            /* the moment in this segment at which the easing is known to be */
        tl = 0.0;                                                                           /* forbidden: piece kl, time tl */
        if (end == 1) {                                                                     /* the moment with speed 0 at the end lies in this segment */
            w = Y.v > 0.0 ? ds_ease(r, Y, s2, &c, &z, DS_ALL) : -1.0;                       /* w = the value at the end of piece k */
            for (k = nq - 1; ; k--) {                                                       /* the last piece with a legal moment */
                p = Q[k];
                tl = ds_last(r, &p, DS_SPEED, &w, 1e-9 * p.v, ds_alone(&p, r->g[s].J));
                if (tl >= 0.0 || k == 0)
                    break;
            }
            if (!(tl >= 0.0)) {
                if (np == 0 && ds_finish(r, t, np, ds_at(&p, 0.0), s) == TP3G_DSW_NONE)
                    return TP3G_DSW_NONE;                                                   /* the start already lies on its last easing: it lands from here */
                return TP3G_DSW_LATE;
            }
            tl = ds_snap(p.h, tl, reach && k == nq - 1);
            Z = ds_at(&p, tl);
            (void)ds_ease(r, Z, s, &c, &z, DS_BORDERS);
            if (c < 0) {                                                                    /* and it keeps the allowed braking at every border: the end */
                memcpy(&P[np], Q, (size_t)k * sizeof(Q[0]));
                np += k;
                if (tl > 0.0) {
                    P[np] = p;
                    P[np++].h = tl;
                }
                return ds_finish(r, t, np, Z, s);
            }
            kl = k;
        }
        /* a border ahead forbids it: ease just in time for that border, pass it and go on */
        for (hit = 0, k = 0; k < nq; k++) {
            p = Q[k];
            if (k == kl) {
                p.h = tl;
                Z = ds_at(&p, tl);
                hit = 1;
                break;
            }
            Z = ds_ev(p.x, p.v, p.a, p.j, p.h);
            if (!(Z.v > 0.0) || ds_bad(r, Z, reach && k == nq - 1 ? s2 : s)) {
                hit = 1;
                break;
            }
        }
        if (!hit)
            return TP3G_DSW_SEG;                                                            /* cannot happen: said loudly, never a silent loop */
        if (ds_bad(r, ds_at(&p, 0.0), s)) {                                                 /* the start itself: easing at once with the full jerk; if that is still too */
            (void)ds_ease(r, ds_at(&p, 0.0), s, &c, &z, DS_BORDERS);                        /* much braking at a border ahead: too late */
            if (c >= 0)
                return TP3G_DSW_LATE;
            tk = 0.0;
        } else {
            sz = reach && k == nq - 1 && k != kl ? s2 : s;
            ge = -1.0;
            if (Z.v > 0.0) {
                (void)ds_ease(r, Z, sz, &c, &z, DS_BORDERS);
                ge = tp3g_pymin(z, 1.0 + Z.a / r->g[sz].U);
            }
            if (ge >= 0.0)                                                                  /* the moment (kl, tl) is known to be forbidden */
                ge = -1.0;
            tk = ds_snap(p.h, tp3g_pymax(0.0, ds_last(r, &p, DS_RESERVE, &ge, 1e-9, 0.0)), reach && k == nq - 1);
        }
        memcpy(&P[np], Q, (size_t)k * sizeof(Q[0]));
        np += k;
        Z = ds_at(&p, tk);
        if (tk > 0.0) {
            P[np] = p;
            P[np++].h = tk;
        }
        Y = ds_ev(p.x, p.v, p.a, p.j, tp3g_pymin(p.h, tk + tp3g_pymax(1e-9, 1e-6 * p.h)));  /* the border that forbids more */
        c = -1;
        if (Y.v > 0.0)
            (void)ds_ease(r, Y, s, &c, &z, DS_BORDERS);
        if (c < 0)
            c = reach ? s2 : s + 1 < N - 1 ? s + 1 : N - 1;
        for (X = Z; s < c; s++) {                                                           /* ease up to that border */
            const tp3g_dsg *g = &r->g[s];
            const double b = -X.a;

            if (np > TP3G_DS_MAXP - 8)
                return TP3G_DSW_PIECES;
            if (!(b > 0.0 && X.v > 0.0))
                return TP3G_DSW_SEG;
            h = ds_tease(X.v, b, g->J);
            if (X.x + (X.v * h - b * h * h / 2.0 + g->J * h * h * h / 6.0) <= g->xb)        /* the easing ends before the border: only where the allowed braking is a matter of */
                return TP3G_DSW_SEG;                                                        /* some ns; said loudly, never a silent loop */
            h = ds_cross(X.x, X.v, X.a, g->J, h, g->xb);
            P[np++] = ds_piece(X, g->J, h, s);
            X = ds_ev(X.x, X.v, X.a, g->J, h);
        }
    }
}

static int ds_start(const tp3g_dsres *r, const tp3g_tab *t, tp3g_dst X)                     /* the start keeps the limits, in the border zone those of both rows */
{
    const double w = ds_wz(X.x);
    const int m = r->g[0].r, lo = m > 0 && X.x <= t->s0[m] + w ? m - 1 : m, hi = m < t->n - 1 && X.x >= ds_s1(t, m) - w ? m + 1 : m;
    double V = t->V[lo], A = t->A[lo];
    int k;

    for (k = lo + 1; k <= hi; k++) {
        V = tp3g_pymin(V, t->V[k]);
        A = tp3g_pymin(A, t->A[k]);
    }
    return !(X.v > V * DS_TOLA || fabs(X.a) > A * DS_TOLA);
}

void tp3g_dstop(const tp3g_tab *t, double x, double v, double a, tp3g_dsres *r)             /* build */
{
    tp3g_dst X;

    X.x = x;
    X.v = v;
    X.a = a;
    r->ok = r->npc = r->work = 0;
    r->why = TP3G_DSW_NONE;
    if (!(t->n > 0 && fabs(x) < INFINITY && v < INFINITY && fabs(a) < INFINITY && v >= -1e-9 && x >= t->s0[0] - 1e-9 && t->s1end < INFINITY))
        r->why = TP3G_DSW_INPUT;                                                            /* not a start on this table (also when one of them is not a number) */
    else if (x > t->s1end + 1e-9)
        r->why = TP3G_DSW_RANGE;                                                            /* behind the end of the table: every stop ends there too */
    else if (fabs(v) <= 1e-9 && fabs(a) <= 1e-9)                                            /* at rest within the end bounds of tp3g_gate_t0: nothing to do */
        r->why = ds_rowok(t, ds_rowof(t, x)) ? TP3G_DSW_NONE : TP3G_DSW_INPUT;
    else {
        r->why = ds_table(r, t, x, v, a);
        if (r->why == TP3G_DSW_NONE)
            r->why = ds_start(r, t, X) ? ds_plan(r, t, X) : TP3G_DSW_OUTSIDE;
        if (r->work > TP3G_DS_MAXW)                                                         /* the answers of the last walks were not real ones */
            r->why = TP3G_DSW_PIECES;
    }
    r->ok = r->why == TP3G_DSW_NONE;
    if (!r->ok)
        r->npc = 0;
}
