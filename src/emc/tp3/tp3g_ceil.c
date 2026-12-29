/* tp3g_ceil.c:  chunk S1.5a (see tp3g_ceil.h). Every expression in Python's order: `+` and `*` left to right, Python's min(a, b)
 * as "b < a ? b: a" and max(a, b) as "b > a ? b: a" (the first argument kept on a tie or a NaN), abs as fabs; built with
 * -ffp-contract=off -fno-builtin-pow. A refusal (TP3G_GATE_INVALID) sits where the reference raises (C1). */
#include <math.h>
#include <stddef.h>
#include <string.h>
#include "tp3g_ceil.h"
#include "tp3g_arith.h"


/* gen13.py:566-572 Ceil.dur */
int tp3g_ceil_dur(double D, double A, double J, double *out)
{
    double r = J * D, q = 0.0, t = 0.0;

    if (r < 0.0)
        return TP3G_GATE_INVALID;                                   /* math.sqrt(J * D) raises ValueError (568) */
    q = sqrt(r);
    q = A < q ? A : q;                                              /* min(sqrt(J * D), A) */
    if (J == 0.0)
        return TP3G_GATE_INVALID;                                   /* 2.0 * q / J: ZeroDivisionError (569) */
    t = 2.0 * q / J;
    if (q >= A) {
        double u = D - q * q / J;

        if (A == 0.0)
            return TP3G_GATE_INVALID;                               /* (D - q * q / J) / A: ZeroDivisionError (571) */
        t += u / A;
    }
    *out = t;
    return 0;
}

/* gen13.py:574-578 Ceil.dist_down: h6.stop_phases(m - V, 0.0, A, J) (h6.py:61-67), h6.integrate(..., 1e30)[0] + V x the three durations.
 * stop_phases' raise sites first: a * a / (2 * J) (62), sqrt(J * w) (63), (w - q * q / J) / A (65). */
int tp3g_ceil_dist_down(double m, double V, double A, double J, double *out)
{
    double vv = m - V, w = 0.0, q = 0.0, o[3] = { 0.0, 0.0, 0.0 };
    tp3g_pc ph[3];

    if (2.0 * J == 0.0)
        return TP3G_GATE_INVALID;
    w = vv + 0.0 * 0.0 / (2.0 * J);
    w = 0.0 > w ? 0.0 : w;                                          /* max(v + a * a / (2 * J), 0.0) */
    if (J * w < 0.0)
        return TP3G_GATE_INVALID;
    q = sqrt(J * w);
    q = A < q ? A : q;
    if (q >= A && A == 0.0)
        return TP3G_GATE_INVALID;
    tp3g_stop_phases(vv, 0.0, A, J, ph);
    tp3g_h6_integrate(vv, 0.0, ph, 3, 1e30, o);
    *out = o[0] + V * (ph[0].h + ph[1].h + ph[2].h);
    return 0;
}

/* pull_dt's S(u, y) = (u + y) / 2.0 * dur(abs(y - u), A, J) */
static int pd_S(double u, double y, double A, double J, double *o)
{
    double d = 0.0;
    int rc = tp3g_ceil_dur(fabs(y - u), A, J, &d);

    if (rc)
        return rc;
    *o = (u + y) / 2.0 * d;
    return 0;
}

/* Rr(p) = S(v, p) + S(p, w) */
static int pd_R(double v, double w, double p, double A, double J, double *o)
{
    double s1 = 0.0, s2 = 0.0;
    int rc = pd_S(v, p, A, J, &s1);

    if (rc || (rc = pd_S(p, w, A, J, &s2)))
        return rc;
    *o = s1 + s2;
    return 0;
}

/* tp(p) = dur(abs(p - v), A, J) + dur(abs(p - w), A, J) + (D - Rr(p)) / p */
static int pd_tp(double v, double w, double D, double p, double A, double J, double *o)
{
    double d1 = 0.0, d2 = 0.0, rr = 0.0;
    int rc = tp3g_ceil_dur(fabs(p - v), A, J, &d1);

    if (rc || (rc = tp3g_ceil_dur(fabs(p - w), A, J, &d2)) || (rc = pd_R(v, w, p, A, J, &rr)))
        return rc;
    if (p == 0.0)
        return TP3G_GATE_INVALID;                                   /* / p: ZeroDivisionError (58); p >= w > 0 past the BAD test */
    *o = d1 + d2 + (D - rr) / p;
    return 0;
}

/* gen13.py:47-85 pull_dt -> out = (dt, t_with, t_without, peak), *kind */
int tp3g_ceil_pull_dt(double v, double c, double w, double D, double A, double J, double out[4], int *kind)
{
    double Sd = 0.0, tw = 0.0, two = 0.0, d = 0.0, rc_ = 0.0, p = 0.0, dt = 0.0;
    int rc = 0, k = 0;

    out[0] = out[1] = out[2] = 0.0;
    out[3] = -1.0;
    if (w <= 0.0 || c < w) {
        *kind = TP3G_CK_BAD;                                        /* 59-60 */
        return 0;
    }
    if ((rc = pd_S(v, w, A, J, &Sd)))
        return rc;
    if (D <= Sd) {
        *kind = TP3G_CK_FORCED;                                     /* 62-63 */
        return 0;
    }
    if ((rc = tp3g_ceil_dur(fabs(v - w), A, J, &d)))
        return rc;
    tw = d + (D - Sd) / w;                                          /* 64; w > 0 here */
    if ((rc = pd_R(v, w, c, A, J, &rc_)))
        return rc;
    if (rc_ <= D) {                                                 /* 65-67 FULL */
        *kind = TP3G_CK_FULL;
        p = c;
        if ((rc = pd_tp(v, w, D, c, A, J, &two)))
            return rc;
    } else if (v > c) {                                             /* 68-69 DIRECT */
        *kind = TP3G_CK_DIRECT;
        out[0] = 0.0;
        out[1] = tw;
        out[2] = tw;
        out[3] = -1.0;
        return 0;
    } else {                                                        /* 70-80 PEAK */
        double lo = w > v ? w : v, hi = c, mid = 0.0, r = 0.0;      /* max(v, w), c */

        *kind = TP3G_CK_PEAK;
        for (k = 0; k < TP3G_CEIL_PEAKIT; k++) {
            mid = 0.5 * (lo + hi);
            if ((rc = pd_R(v, w, mid, A, J, &r)))
                return rc;
            if (r < D)
                lo = mid;
            else
                hi = mid;
        }
        p = 0.5 * (lo + hi);
        if ((rc = pd_tp(v, w, D, p, A, J, &two)))
            return rc;
    }
    dt = tw - two;
    out[0] = dt > 0.0 ? dt : 0.0;                                   /* 81-82 */
    out[1] = tw;
    out[2] = two;
    out[3] = p;
    return 0;
}

int tp3g_ceil_init(tp3g_ceil *c, const tp3g_tab *t, const double *s1, int n, tp3g_ceil_sinkf sink, void *ctx)
{
    int k = 0;

    if (!c || !t)
        return TP3G_GATE_INVALID;
    if (n != t->n)
        return TP3G_GATE_INVALID;
    if (!tp3g_gate_tab_ok(t))
        return TP3G_GATE_INVALID;
    if (!s1)
        return TP3G_GATE_INVALID;
    for (k = 0; k < n; k++)
        if (!isfinite(s1[k]) || s1[k] < t->s0[k])
            return TP3G_GATE_INVALID;
    c->t = t;
    c->s1 = s1;
    c->n = n;
    c->cnt = (tp3g_ceilcnt){ 0 };
    c->nlog = 0;
    c->sink = sink;
    c->ctx = ctx;
    return 0;
}

/* gen13.py:580-626 Ceil.ceiling */
int tp3g_ceil_ceiling(tp3g_ceil *c, double x, double v, double *out)
{
    const tp3g_tab *t = c->t;
    const double *s0 = t->s0, *V = t->V, *A = t->A, *J = t->J;
    double m = 0.0;
    int i0 = 0, j = 0, jend = 0, k = 0, rc = 0;

    c->cnt.ceil_calls++;
    i0 = tp3g_bisect_right(s0, c->n, x) - 1;                        /* ci (564-565) */
    i0 = i0 > 0 ? i0 : 0;
    m = V[i0];
    jend = i0 + 1 + TP3G_CEIL_NMAX < c->n ? i0 + 1 + TP3G_CEIL_NMAX : c->n;
    for (j = i0 + 1; j < jend; j++) {
        double Vj = 0.0;

        if (s0[j] - x > TP3G_CEIL_HLOOK)
            break;
        Vj = V[j];
        if (Vj <= m * (1.0 + TP3G_CEIL_GAIN)) {
            if (Vj < m) {
                double Am = A[i0], Jm = J[i0], need = 0.0, d = 0.0, p2 = 0.0, e2 = 0.0;

                for (k = i0 + 1; k < j; k++) {                      /* min(t.A[i0:j]), min(t.J[i0:j]) */
                    Am = A[k] < Am ? A[k] : Am;
                    Jm = J[k] < Jm ? J[k] : Jm;
                }
                if (v > Vj) {
                    if ((rc = tp3g_ceil_dist_down(v, Vj, Am, Jm, &need)))
                        return rc;
                } else {
                    if ((rc = tp3g_ceil_dur(Vj - v, Am, Jm, &d)))
                        return rc;
                    need = (v + Vj) * d;
                }
                p2 = TP3G_CEIL_F * Vj < m ? TP3G_CEIL_F * Vj : m;   /* min(m, R2_F * Vj) */
                if ((rc = tp3g_ceil_dur(p2 - Vj, Am, Jm, &d)))
                    return rc;
                e2 = (Vj + p2) * d;
                need = e2 > need ? e2 : need;                       /* max(need, ...) */
                if (s0[j] - x <= need) {
                    double Dd = s0[j] - x, o[4] = { 0.0, 0.0, 0.0, 0.0 };
                    int kind = 0, take = 0;

                    if ((rc = tp3g_ceil_pull_dt(v, m, Vj, Dd, Am, Jm, o, &kind)))
                        return rc;
                    take = ((double)TP3G_CEIL_TAU == (double)INFINITY) || o[0] <= TP3G_CEIL_TAU;
                    c->nlog++;
                    if (c->sink) {
                        tp3g_ceilrow lr = { 0 };

                        lr.row = 1;
                        lr.k = c->cnt.ceil_calls;
                        lr.x = x;
                        lr.v = v;
                        lr.j = j;
                        lr.s0j = s0[j];
                        lr.Vj = Vj;
                        lr.m = m;
                        lr.Am = Am;
                        lr.Jm = Jm;
                        lr.Dd = Dd;
                        lr.need = need;
                        lr.dt = o[0];
                        lr.tw = o[1];
                        lr.two = o[2];
                        lr.kind = kind;
                        lr.take = take;
                        c->sink(c->ctx, &lr);
                    }
                    if (take) {
                        c->cnt.pull_made++;
                        m = Vj;
                    } else {
                        c->cnt.pull_refused++;
                        break;
                    }
                } else
                    break;
            }
        } else {
            double p = TP3G_CEIL_F * m < Vj ? TP3G_CEIL_F * m : Vj; /* min(Vj, R2_F * m) */
            double d = 0.0, E = 0.0;

            if ((rc = tp3g_ceil_dur(p - m, A[j], J[j], &d)))
                return rc;
            E = (m + p) * d;
            if (c->s1[j] - s0[j] >= E) {
                c->cnt.nlong++;
                if ((rc = tp3g_ceil_dur(Vj - m, A[j], J[j], &d)))
                    return rc;
                if ((m + Vj) * d > c->s1[j] - s0[j])
                    c->cnt.capdec++;
                break;
            }
            c->cnt.nsk++;
        }
    }
    *out = m;
    return 0;
}

/* gen13.py:628-641 Ceil.target: the ladder and its guard. : the braking pass is removed, the stored braking curve drives the braking */
int tp3g_ceil_target(tp3g_ceil *c, double vt, double x, double v, double *out)
{
    double m = 0.0, res = vt;
    long n0 = c->nlog;
    int rc = 0;

    c->cnt.calls++;
    if ((rc = tp3g_ceil_ceiling(c, x, v, &m)))
        return rc;
    if (m < vt) {
        c->cnt.below_target++;
        if (v <= TP3G_CEIL_F * m) {
            c->cnt.applied++;
            if (m < v)
                c->cnt.lowered_steps++;
            res = m;
        } else
            c->cnt.guard_off++;
    }
    if (c->sink) {
        tp3g_ceilrow cr = { 0 };

        cr.row = 0;
        cr.k = c->cnt.calls;
        cr.x = x;
        cr.v = v;
        cr.vt = vt;
        cr.m = m;
        cr.res = res;
        cr.nlog = c->nlog - n0;
        c->sink(c->ctx, &cr);
    }
    *out = res;
    return 0;
}
