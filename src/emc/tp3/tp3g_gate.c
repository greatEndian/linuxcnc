/* tp3g_gate.c:  stage 2, S1.2a. See tp3g_gate.h. Every expression is written in Python's order (.2a.md s.3): `+` and `*`
 * left to right, `x ** 3` as pow(x, 3.0), `1 + TOL` as 1.0 + tol computed per test; built with -ffp-contract=off -fno-builtin-pow.
 * The D-ids in the comments are the plan's s.2 rows. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "tp3chk_eval.h"   /* chk_win_w */
#include "tp3g_gate.h"
#include "tp3g_split.h"

/* ---- guard (s.2.6) */
static int fin(double x) { return isfinite(x) != 0; }

static int cols_ok(int n, const double *s0, const double *V, const double *A, const double *J, double end)
{
    int k;

    if (n < 1 || !fin(end))
        return 0;
    for (k = 0; k < n; k++) {
        if (!fin(s0[k]) || !fin(V[k]) || !fin(A[k]) || !fin(J[k]) || !(V[k] > 0.0) || !(A[k] > 0.0) || !(J[k] > 0.0))
            return 0;
        if (k > 0 && !(s0[k - 1] <= s0[k]))
            return 0;
    }
    return 1;
}

/* P1: the registered tab / env of the running loop (tp3g_gate.h); NULL outside a run */
static _Thread_local const tp3g_tab *held_tab = NULL;
static _Thread_local const tp3g_env *held_env = NULL;

void tp3g_gate_hold(const tp3g_tab *t, const tp3g_env *e, tp3g_gate_held *prev)
{
    prev->t = held_tab;
    prev->e = held_env;
    held_tab = t;
    held_env = e;
}

void tp3g_gate_restore(const tp3g_gate_held *prev)
{
    held_tab = prev->t;
    held_env = prev->e;
}

int tp3g_gate_tab_ok(const tp3g_tab *t) { return (t != NULL && t == held_tab) || cols_ok(t->n, t->s0, t->V, t->A, t->J, t->s1end); }
int tp3g_gate_env_ok(const tp3g_env *e) { return (e != NULL && e == held_env) || cols_ok(e->n, e->s0, e->V, e->A, e->J, e->end); }

static int list_ok(double x, double v, double a, const tp3g_pc *p, int n)
{
    int k;

    if (!fin(x) || !fin(v) || !fin(a))
        return 0;
    for (k = 0; k < n; k++)
        if (!fin(p[k].j) || !fin(p[k].h))
            return 0;
    return 1;
}

/* ---- h6 Run (G13): loc[i] = s0[i] - sref (h6.py:171), probed in place */
static int loc_bisect_right(const tp3g_tab *t, double sref, double x)
{
    int lo = 0, hi = t->n;

    while (lo < hi) {
        int mid = (lo + hi) / 2;
        if (x < t->s0[mid] - sref)
            hi = mid;
        else
            lo = mid + 1;
    }
    return lo;
}

static int loc_bisect_left(const tp3g_tab *t, double sref, double x)
{
    int lo = 0, hi = t->n;

    while (lo < hi) {
        int mid = (lo + hi) / 2;
        if (t->s0[mid] - sref < x)
            lo = mid + 1;
        else
            hi = mid;
    }
    return lo;
}

/* h6.py:173-175 ci: bisect_right(loc, x) - 1, clamped at 0 */
static int run_ci(const tp3g_tab *t, double sref, double x)
{
    int i = loc_bisect_right(t, sref, x) - 1;
    return i > 0 ? i : 0;
}

/* Python min over v[i0..i1]: the first unless strictly smaller */
static double smin(const double *c, int i0, int i1)
{
    double m = c[i0];
    int k;

    for (k = i0 + 1; k <= i1; k++)
        m = tp3g_pymin(m, c[k]);
    return m;
}

/* h6.py:177-179 closed_range; -1 on i0 > i1 (DEFENSIVE, s.2.6 item 3: unreachable for finite xa, xb on a checked table) */
static int run_closed(const tp3g_tab *t, double sref, double xa, double xb, int *i0, int *i1)
{
    *i0 = run_ci(t, sref, xa - chk_win_w(sref + xa)), *i1 = run_ci(t, sref, xb + chk_win_w(sref + xb));   /* the checker's own cell-edge window */
    return *i0 > *i1 ? -1 : 0;
}

/* h6.py:181-184 lim_closed -> (V, A) (its J is unused by the gate) */
static int run_lim_closed(const tp3g_tab *t, double sref, double x, double *V, double *A)
{
    int i0, i1;

    if (run_closed(t, sref, x, x, &i0, &i1))
        return -1;
    *V = smin(t->V, i0, i1);
    *A = smin(t->A, i0, i1);
    return 0;
}

/* h6.py:396-406 _chk_av (G09, G10, G11) */
static void chk_av(double tol, tp3g_gct *ct, tp3g_gworst *w, double a_, double v_, double A_, double V_, tp3g_gpath *p)
{
    double ra = fabs(a_) / A_, rv;

    if (ra > w->a_ratio) {
        w->a_ratio = ra;
        p->a399++;
    }
    if (fabs(a_) > A_ * (1.0 + tol) + TP3G_H6_ABS) {
        ct->oA++;
        p->a401++;
    }
    rv = v_ / V_;
    if (rv > w->v_ratio) {
        w->v_ratio = rv;
        p->a404++;
    }
    if (v_ > V_ * (1.0 + tol) + TP3G_H6_ABS) {
        ct->oV++;
        p->a406++;
    }
}

/* the shared records (tp3g_gate.h). bq = equal bit for bit (a NaN equals itself, -0.0 differs from 0.0): the key test of every record */
static int bq(double a, double b) { return memcmp(&a, &b, sizeof(double)) == 0; }

void tp3g_gsh_begin(tp3g_gshare *sh)
{
    sh->hn = 0;                                                     /* both record sets emptied: nothing of an earlier list can be read */
    sh->xn = 0;
    sh->xr = 0;
}

/* pow(h, 3.0) of piece k of the list: the recorded value when its h is bit-equal (pow is a pure function of h), else computed and recorded.
 * Entries below hn were all written since tp3g_gsh_begin; a jump over skipped pieces marks them not ok. */
static double gsh_h3(tp3g_gshare *sh, int k, double h)
{
    if (sh && k >= 0 && k < TP3G_GSH_H) {
        tp3g_gh3 *e = &sh->he[k];

        if (k < sh->hn && e->ok && bq(e->h, h))
            return e->h3;
        while (sh->hn < k)
            sh->he[sh->hn++].ok = 0;
        if (sh->hn == k)
            sh->hn = k + 1;
        e->h = h;
        e->h3 = pow(h, 3.0);
        e->ok = 1;
        return e->h3;
    }
    return pow(h, 3.0);
}

/* the cell-crossing bisection of gate_piece (h6.py:429-440) and ck_gate (chk1c.py:171-183): the same loop, a pure function of (x, v, a, j, h, c) */
static double cross_tc(double x, double v, double a, double j, double h, double c)
{
    double tl = 0.0, th = h, tm_;
    int n_;

    for (n_ = 0; n_ < TP3G_GATE_STEPS; n_++) {
        double tl0 = tl, th0 = th;

        tm_ = 0.5 * (tl + th);
        if (x + v * tm_ + a * tm_ * tm_ / 2.0 + j * pow(tm_, 3.0) / 6.0 < c)
            tl = tm_;
        else
            th = tm_;
        if (tp3g_bis_fixed(tl, th, tl0, th0))
            break;                                                  /* P2: a fixed point */
    }
    return 0.5 * (tl + th);
}

/* rd = 0 (the step gate's pass): compute and append the record. rd = 1 (the env pass): the next record of the list (looked at from the read
 * position, at most 4 ahead) whose six operands are all bit-equal, else computed (no record is added) */
static double gsh_cross(tp3g_gshare *sh, int rd, double x, double v, double a, double j, double h, double c)
{
    double tc;
    int q;

    if (!sh)
        return cross_tc(x, v, a, j, h, c);
    if (rd) {
        for (q = sh->xr; q < sh->xn && q < sh->xr + 4; q++) {
            const tp3g_gxr *e = &sh->xe[q];

            if (bq(e->x, x) && bq(e->v, v) && bq(e->a, a) && bq(e->j, j) && bq(e->h, h) && bq(e->c, c)) {
                sh->xr = q + 1;
                return e->tc;
            }
        }
        return cross_tc(x, v, a, j, h, c);
    }
    tc = cross_tc(x, v, a, j, h, c);
    if (sh->xn < TP3G_GSH_X) {
        tp3g_gxr *e = &sh->xe[sh->xn++];

        e->x = x;
        e->v = v;
        e->a = a;
        e->j = j;
        e->h = h;
        e->c = c;
        e->tc = tc;
    }
    return tc;
}

static int gate_piece_s(const tp3g_tab *t, double sref, double tol, tp3g_gct *ct, tp3g_gworst *w, double x, double v, double a, double j,
                        double h, double out[3], tp3g_gpath *pp, tp3g_gshare *sh, int pk)
{
    tp3g_gpath dummy;
    tp3g_gpath *p = pp ? pp : &dummy;
    double a2, v2, x2, h3, xlo, xhi, Jm, r, Ve, Ae;
    int i0, i1, kk;

    memset(p, 0, sizeof(*p));
    if (!tp3g_gate_tab_ok(t) || !fin(sref) || !fin(tol) || !fin(x) || !fin(v) || !fin(a) || !fin(j) || !fin(h))
        return TP3G_GATE_INVALID;                                   /* s.2.6 items 1, 2 */
    h3 = gsh_h3(sh, pk, h);
    if (!fin(h3))
        return TP3G_GATE_INVALID;                                   /* item 4: OverflowError of h ** 3 (h6.py:415) */
    a2 = a + j * h;                                                 /* G03 h6.py:413-415 */
    v2 = v + a * h + j * h * h / 2.0;
    x2 = x + v * h + a * h * h / 2.0 + j * h3 / 6.0;
    if (!fin(x2) || !fin(v2) || !fin(a2))
        return TP3G_GATE_INVALID;                                   /* item 3 */
    if (x <= x2) {                                                  /* G14 h6.py:416 */
        xlo = x;
        xhi = x2;
    } else {
        xlo = x2;
        xhi = x;
    }
    if (run_closed(t, sref, xlo, xhi, &i0, &i1))                    /* G13 h6.py:417 */
        return TP3G_GATE_INVALID;
    p->i0 = i0;
    p->i1 = i1;
    Jm = smin(t->J, i0, i1);                                        /* G02 h6.py:418-423 */
    r = fabs(j) / Jm;
    if (r > w->ji_ratio) {
        w->ji_ratio = r;
        p->l421++;
    }
    if (fabs(j) > Jm * (1.0 + tol) + TP3G_H6_ABS) {
        ct->oJ++;
        p->l423++;
    }
    if (run_lim_closed(t, sref, x2, &Ve, &Ae))                      /* h6.py:424-425 */
        return TP3G_GATE_INVALID;
    chk_av(tol, ct, w, a2, v2, Ae, Ve, p);
    p->ka = loc_bisect_right(t, sref, xlo + TP3G_CLOSED_EPS);       /* G08 h6.py:427-428 */
    p->kb = loc_bisect_left(t, sref, xhi - TP3G_CLOSED_EPS);
    for (kk = p->ka; kk < p->kb; kk++) {                            /* G07 h6.py:429-440 */
        double c = t->s0[kk] - sref, tc, ac, vc, Vc, Ac;

        tc = gsh_cross(sh, 0, x, v, a, j, h, c);                /* the loop of h6.py:432-438, recorded for the env pass */
        p->tc = tc;
        p->has_tc = 1;
        ac = a + j * tc;
        vc = v + a * tc + j * tc * tc / 2.0;
        if (run_lim_closed(t, sref, c, &Vc, &Ac))                   /* ac, vc literal */
            return TP3G_GATE_INVALID;                               /* DEFENSIVE (s.2.6 item 3) */
        chk_av(tol, ct, w, ac, vc, Ac, Vc, p);
    }
    p->br = 0;
    if (j != 0.0) {                                                 /* G04-G06 h6.py:441-454 */
        double tm = -a / j;
        p->br = 1;
        if (0.0 < tm && tm < h) {
            double vm = v - a * a / (2.0 * j);                      /* literal: may be +-inf or NaN, as in h6 */
            p->br = 2;
            if (vm < w->vmin) {
                w->vmin = vm;
                p->l446++;
            }
            if (vm < -TP3G_H6_VNEG) {
                ct->vneg++;
                p->l448++;
            }
            if (j < 0.0) {
                double Vp = smin(t->V, i0, i1);
                p->br = 3;
                if (vm / Vp > w->v_ratio) {
                    w->v_ratio = vm / Vp;
                    p->l452++;
                }
                if (vm > Vp * (1.0 + tol) + TP3G_H6_ABS) {
                    ct->oV++;
                    p->l454++;
                }
            }
        }
    }
    if (v2 < -TP3G_H6_VNEG) {                                       /* G12 h6.py:455-458 */
        ct->vneg++;
        p->l456++;
    }
    if (v2 < w->vend) {
        w->vend = v2;
        p->l458++;
    }
    out[0] = x2;
    out[1] = v2;
    out[2] = a2;
    return 0;
}


/* ---- gen2 StepGate.check */
int tp3g_step_gate_s(const tp3g_tab *t, double tol, double x, double v, double a, const tp3g_pc *p, int n, tp3g_sgres *r, tp3g_gshare *sh,
                     double fin3[3])
{
    double xe = x, ve = v, ae = a, o[3];
    int k;

    memset(r, 0, sizeof(*r));
    r->w.vend = 1e300;                                              /* gen2.py:91 */
    if (!tp3g_gate_tab_ok(t) || !list_ok(x, v, a, p, n))
        return TP3G_GATE_INVALID;
    for (k = 0; k < n; k++) {
        r->l95++;
        if (p[k].h > 0.0) {                                         /* gen2.py:95 */
            r->l96++;
            if (gate_piece_s(t, 0.0, tol, &r->ct, &r->w, xe, ve, ae, p[k].j, p[k].h, o, NULL, sh, k))
                return TP3G_GATE_INVALID;
            if (o[0] - xe < -TP3G_H6_DS_NEG) {                      /* gen2.py:97-98 */
                r->rev++;
                r->l98++;
            }
            xe = o[0];
            ve = o[1];
            ae = o[2];
        }
    }
    r->bad = r->ct.oV + r->ct.oA + r->ct.oJ + r->ct.vneg + r->rev;  /* gen2.py:100 */
    if (fin3) {                                                     /* the chain's end state = tp3g_integ's on the same list */
        fin3[0] = xe;
        fin3[1] = ve;
        fin3[2] = ae;
    }
    return 0;
}

int tp3g_step_gate(const tp3g_tab *t, double tol, double x, double v, double a, const tp3g_pc *p, int n, tp3g_sgres *r)
{
    return tp3g_step_gate_s(t, tol, x, v, a, p, n, r, NULL, NULL);
}

/* ---- M StepGateN.check (N01-N05): the guard first, then COALESCE's raw length, then KD_CAPS' nsplit, then the judge */
int tp3g_step_gate_n(const tp3g_tab *t, const double *S1, int ns1, double x, double v, double a, const tp3g_pc *p, int n,
                     long *co_cap1, long *kd_cap1s, tp3g_sgres *r, int *nsplit, int l[3])
{
    int ns;

    memset(r, 0, sizeof(*r));
    l[0] = l[1] = l[2] = 0;
    *nsplit = -1;
    if (!tp3g_gate_tab_ok(t) || !list_ok(x, v, a, p, n))
        return TP3G_GATE_INVALID;
    if (n > TP3G_GATE_CAP1) {                                       /* M:517-519 (COALESCE is 2: truthy) */
        (*co_cap1)++;
        r->bad = 1;
        r->cap1 = 1;
        l[0] = 1;
        return 0;
    }
    ns = tp3g_nsplit(S1, ns1, x, v, a, p, n, NULL);                 /* M:520-522 (KD_CAPS is True) */
    *nsplit = ns;
    if (ns > TP3G_GATE_CAP1) {
        (*kd_cap1s)++;
        r->bad = 1;
        r->cap1 = 1;
        l[1] = 1;
        return 0;
    }
    l[2] = 1;                                                       /* M:525-529: judged at TOL_NOISE, then 0.0 (no global) */
    return tp3g_step_gate(t, TP3G_TOL_NOISE, x, v, a, p, n, r);
}

/* ---- chk1c (K01-K10) */
void tp3g_ckg_init(tp3g_ckg *g)
{
    memset(g, 0, sizeof(*g));
    g->wvmin = 1e300;                                               /* chk1c.py:123 */
    g->wdsmin = 1e300;
}

/* chk1c.py:145-152 chk_av */
static int ck_av(const tp3g_env *e, double tol, double abs_, tp3g_ckg *g, double x, double v, double a, tp3g_ckpath *p)
{
    double lim[3];

    if (tp3g_env_lim(e, x, x, lim))
        return -1;                                                  /* DEFENSIVE (s.2.6 item 3) */
    g->wA = tp3g_pymax(g->wA, fabs(a) / lim[1]);
    g->wV = tp3g_pymax(g->wV, v / lim[0]);
    if (fabs(a) > lim[1] * (1.0 + tol) + abs_) {
        g->oA++;
        p->c150++;
    }
    if (v > lim[0] * (1.0 + tol) + abs_) {
        g->oV++;
        p->c152++;
    }
    return 0;
}

int tp3g_ck_gate_s(const tp3g_env *e, double tol, double abs_, tp3g_ckg *g, double x, double v, double a, const tp3g_pc *p, int n,
                   double out[3], tp3g_ckpath *pp, tp3g_gshare *sh)
{
    tp3g_ckpath dummy;
    tp3g_ckpath *q = pp ? pp : &dummy;
    int k, kk;

    memset(q, 0, sizeof(*q));
    if (!tp3g_gate_env_ok(e) || !fin(tol) || !fin(abs_) || !list_ok(x, v, a, p, n))
        return TP3G_GATE_INVALID;
    if (sh)
        sh->xr = 0;                                                 /* this pass reads the step pass's crossing records from the first */
    for (k = 0; k < n; k++) {                                       /* K09 chk1c.py:156 */
        double j = p[k].j, h = p[k].h, a2, v2, x2, h3, xlo, xhi, lim[3];
        int ka, kb;
        if (h <= 0.0) {                                             /* K01 chk1c.py:157-158 */
            q->l158++;
            continue;
        }
        g->pieces++;
        q->l159++;
        h3 = gsh_h3(sh, k, h);                                      /* pow(h, 3.0), the step pass's value when h is bit-equal */
        if (!fin(h3))
            return TP3G_GATE_INVALID;                               /* item 4 (chk1c.py:162) */
        a2 = a + j * h;                                             /* K02 chk1c.py:160-162 */
        v2 = v + a * h + j * h * h / 2.0;
        x2 = x + v * h + a * h * h / 2.0 + j * h3 / 6.0;
        if (!fin(x2) || !fin(v2) || !fin(a2))
            return TP3G_GATE_INVALID;                               /* item 3 */
        if (x <= x2) {                                              /* K10 chk1c.py:163 */
            xlo = x;
            xhi = x2;
        } else {
            xlo = x2;
            xhi = x;
        }
        if (tp3g_env_lim(e, xlo, xhi, lim))                         /* chk1c.py:164 (V, A, J) */
            return TP3G_GATE_INVALID;                               /* DEFENSIVE */
        g->wJ = tp3g_pymax(g->wJ, fabs(j) / lim[2]);                /* chk1c.py:165 */
        if (fabs(j) > lim[2] * (1.0 + tol) + abs_) {                /* chk1c.py:168-169 */
            g->oJ++;
            q->l169++;
        }
        if (ck_av(e, tol, abs_, g, x2, v2, a2, q))                  /* K03 chk1c.py:170 */
            return TP3G_GATE_INVALID;
        ka = tp3g_bisect_right(e->s0, e->n, xlo + TP3G_ENV_EPS);    /* K04 chk1c.py:171-183 */
        kb = tp3g_bisect_left(e->s0, e->n, xhi - TP3G_ENV_EPS);
        for (kk = ka; kk < kb; kk++) {
            double cc = e->s0[kk], tc, vc, ac;

            q->l174++;
            tc = gsh_cross(sh, 1, x, v, a, j, h, cc);               /* the loop of chk1c.py:176-182, the step pass's record when its six operands are equal */
            vc = v + a * tc + j * tc * tc / 2.0;
            ac = a + j * tc;
            if (ck_av(e, tol, abs_, g, cc, vc, ac, q))              /* vc, ac literal */
                return TP3G_GATE_INVALID;                           /* DEFENSIVE (s.2.6 item 3) */
        }
        if (j != 0.0) {                                             /* K05, K06 chk1c.py:184-196 */
            double tm = -a / j;
            if (0.0 < tm && tm < h) {
                double vm = v - a * a / (2.0 * j);                  /* literal: may be +-inf or NaN, as in chk1c */
                q->l187++;
                g->wvmin = tp3g_pymin(g->wvmin, vm);
                if (vm < -TP3G_CK_VNEG) {
                    g->vneg++;
                    q->l190++;
                }
                if (j < 0.0) {
                    double xm = x + v * tm + a * tm * tm / 2.0 + j * pow(tm, 3.0) / 6.0, lp[3];
                    q->l192++;
                    /* xm literal (the !fin(xm) check dropped): env.lim(xm, xm) of one point is never empty, a NaN or inf xm
                     * included (both bounds clamp to the same index, chk1c.py:35-37), so the reference never raises here */
                    if (tp3g_env_lim(e, xm, xm, lp))
                        return TP3G_GATE_INVALID;                   /* DEFENSIVE (s.2.6 item 3) */
                    g->wV = tp3g_pymax(g->wV, vm / lp[0]);          /* chk1c.py:194 */
                    if (vm > lp[0] * (1.0 + tol) + abs_) {
                        g->oV++;
                        q->l196++;
                    }
                }
            }
        }
        g->wvmin = tp3g_pymin(g->wvmin, v2);                        /* K07 chk1c.py:197-199 */
        if (v2 < -TP3G_CK_VNEG) {
            g->vneg++;
            q->l199++;
        }
        g->wdsmin = tp3g_pymin(g->wdsmin, x2 - x);                  /* K08 chk1c.py:200-202 */
        if (x2 - x < -TP3G_CK_DSNEG) {
            g->rev++;
            q->l202++;
        }
        x = x2;                                                     /* chk1c.py:203 */
        v = v2;
        a = a2;
    }
    out[0] = x;
    out[1] = v;
    out[2] = a;
    return 0;
}


/* ---- M StopSet.gate_T0 (T01-T05) */
static void reason(char *why, int wn, int *len, const char *s, long c)
{
    int m;

    if (*len >= wn)
        return;
    if (c < 0)
        m = snprintf(why + *len, (size_t)(wn - *len), "%s%s", *len ? "," : "", s);
    else
        m = snprintf(why + *len, (size_t)(wn - *len), "%s%s:%ld", *len ? "," : "", s, c);
    *len += m > 0 ? m : 0;
}

int tp3g_gate_t0_s(const tp3g_env *e, double x, double v, double a, const tp3g_pc *p, int n, char *why, int wn, tp3g_t0info *info,
                   tp3g_gshare *sh)
{
    tp3g_t0info dummy;
    tp3g_t0info *I = info ? info : &dummy;
    tp3g_ckg g;
    double o[3], xe[3];
    int len = 0, k;
    static const char *const nm[7] = { "oJ", "oA", "oV", "vneg", "rev", "norest", "beyond" };
    long cv[7];

    memset(I, 0, sizeof(*I));
    if (wn > 0)
        why[0] = '\0';
    tp3g_ckg_init(&g);                                              /* M:565 */
    if (tp3g_ck_gate_s(e, TP3G_T0_TOL, TP3G_T0_ABS, &g, x, v, a, p, n, o, NULL, sh))    /* M:564, 566 */
        return TP3G_GATE_INVALID;
    /* M:567 tp3g_integ(x, v, a, p, n, xe), the end state of ck_gate's chain on the same list, bit for bit (both skip h <= 0, both
     * evaluate x + v h + a h h / 2 + j pow(h, 3) / 6, v + a h + j h h / 2, a + j h from the previous state; the list was checked finite) */
    xe[0] = o[0];
    xe[1] = o[1];
    xe[2] = o[2];
    I->xe = xe[0];
    I->ve = xe[1];
    I->ae = xe[2];
    I->rest_ok = fabs(xe[1]) <= TP3G_T0_VREL * tp3g_pymax(1.0, v) + TP3G_T0_VABS &&
                 fabs(xe[2]) <= TP3G_T0_AREL * tp3g_pymax(1.0, fabs(a)) + TP3G_T0_AABS;   /* M:568 */
    I->end_ok = xe[0] <= e->end + TP3G_T0_END;                      /* M:569 */
    cv[0] = g.oJ;                                                   /* M:570: g.c's order, "pieces" excluded, nonzero only */
    cv[1] = g.oA;
    cv[2] = g.oV;
    cv[3] = g.vneg;
    cv[4] = g.rev;
    cv[5] = g.norest;
    cv[6] = g.beyond;
    for (k = 0; k < 7; k++)
        if (cv[k])
            reason(why, wn, &len, nm[k], cv[k]);
    if (!I->rest_ok) {                                              /* M:571-574 */
        reason(why, wn, &len, "rest", -1);
        I->l572 = 1;
    }
    if (!I->end_ok) {
        reason(why, wn, &len, "end", -1);
        I->l574 = 1;
    }
    if (len >= wn)
        return TP3G_GATE_INVALID;                                   /* the caller's buffer is too small: never a truncated reason */
    return len == 0;                                                /* M:575 */
}

int tp3g_gate_t0(const tp3g_env *e, double x, double v, double a, const tp3g_pc *p, int n, char *why, int wn, tp3g_t0info *info)
{
    return tp3g_gate_t0_s(e, x, v, a, p, n, why, wn, info, NULL);
}

/* ---- M StopSet.admit (A01) */
int tp3g_admit(const tp3g_env *e, double x, double v, double a, const tp3g_pc *p, int n, char *why, int wn, tp3g_admitlog *log)
{
    int r = tp3g_gate_t0(e, x, v, a, p, n, why, wn, NULL);

    if (r == 0) {                                                   /* M:580-581; nothing on INVALID */
        log->n++;
        log->x = x;
        log->v = v;
        log->a = a;
        snprintf(log->why, sizeof(log->why), "%s", why);
    }
    return r;
}

/* the column check of the held table, on the appended rows only (from - 1 is read for the order test); the rows below were checked and do not change */
int tp3g_gate_append_ok(const tp3g_tab *t, const tp3g_env *e, int from, int to)
{
    const int k = from > 0 ? from - 1 : 0;

    return cols_ok(to - k, t->s0 + k, t->V + k, t->A + k, t->J + k, t->s1end) && cols_ok(to - k, e->s0 + k, e->V + k, e->A + k, e->J + k, e->end);
}
