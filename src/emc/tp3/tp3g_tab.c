/* tp3g_tab.c: stage 2, S1.1a (see tp3g_tab.h). */
#include <math.h>
#include <stdio.h>
#include "tp3g_arith.h"
#include "tp3g_msg.h"
#include "tp3g_tab.h"
#define TP3G_ROW_DONE(t, k) (!(t)->open || (k) < TP3G_ROW_HI(t))

int (tp3g_bisect_right)(const double *a, int n, double x)
{
    int lo = 0, hi = n;

    while (lo < hi) {
        int mid = (lo + hi) / 2;
        if (x < a[mid])
            hi = mid;
        else
            lo = mid + 1;
    }
    return lo;
}

void tp3g_tab_make(tp3g_tab *t, const tp3g_row *rows, int n, double *s0, double *V, double *A, double *J, tp3g_cellc *cc)
{
    int k;

    for (k = 0; k < n; k++) {
        s0[RR_IDX(k, TP3G_DENSE_MASK)] = rows[RR_IDX(k, TP3G_DENSE_MASK)].s0;
        V[RR_IDX(k, TP3G_DENSE_MASK)] = rows[RR_IDX(k, TP3G_DENSE_MASK)].V;
        A[RR_IDX(k, TP3G_DENSE_MASK)] = rows[RR_IDX(k, TP3G_DENSE_MASK)].A;
        J[RR_IDX(k, TP3G_DENSE_MASK)] = rows[RR_IDX(k, TP3G_DENSE_MASK)].J;
        cc[RR_IDX(k, TP3G_DENSE_MASK)].done = 0;
    }
    t->n = n; t->tail_row = 0u; t->head_row = (uint64_t)n; t->slot_mask = TP3G_DENSE_MASK; t->open = 0; t->cc_off = 0; t->released = 0; t->job = 0u; t->rtail = 0u;
    t->s1end = rows[RR_IDX(n - 1, TP3G_DENSE_MASK)].s1;
    t->s0 = s0;
    t->V = V;
    t->A = A;
    t->J = J;
    t->cc = cc;
}

int tp3g_tab_cell(tp3g_tab *t, int i, const tp3g_cellc **out)
{
    tp3g_cellc *c;
    double A0, J0, nxt, reach_end, minA, minJ, jrun, jspan;
    int k;
    if (i < TP3G_ROW_LO(t) || i >= TP3G_ROW_HI(t)) { if (t->released) tp3g_ring_refuse(__FILE__, __LINE__, "tp3g_tab_cell row outside [tail, head)", (double)i); return -1; } c = &t->cc[RR_IDX(i + t->cc_off, t->slot_mask)];    /* not a resident row is refused before its slot pointer is formed */
    if (c->done) {                      /* h6.py:133-135: the cache returns the same lists */
        *out = c;
        return 0;
    }
    A0 = t->A[RR_IDX(i, t->slot_mask)];
    J0 = t->J[RR_IDX(i, t->slot_mask)];
    if (6 * J0 * J0 == 0.0)
        return -1;                      /* h6.py:138 -> :58: d_stop divides by 6 * J * J (ZeroDivisionError) */
    nxt = (i + 1 < TP3G_ROW_HI(t)) ? t->s0[RR_IDX(i + 1, t->slot_mask)] : t->s1end;
    reach_end = nxt + tp3g_d_stop(t->V[RR_IDX(i, t->slot_mask)], 0.0, A0, J0);
    c->ne = c->nl = 0;
    minA = A0;
    minJ = J0;
    jrun = J0;
    k = i + 1;
    while (k < TP3G_ROW_HI(t) && t->s0[RR_IDX(k, t->slot_mask)] < reach_end) {
        jspan = jrun;                   /* the smallest J over cell .. k - 1, taken before the update */
        if (t->J[RR_IDX(k, t->slot_mask)] < jrun)
            jrun = t->J[RR_IDX(k, t->slot_mask)];
        if (t->A[RR_IDX(k, t->slot_mask)] < minA) {
            minA = t->A[RR_IDX(k, t->slot_mask)];
            if (c->ne >= TP3G_CELL_MAX)
                return -1;
            c->e[c->ne].c = t->s0[RR_IDX(k, t->slot_mask)];
            c->e[c->ne].A = minA;
            c->e[c->ne].J = t->J[RR_IDX(k, t->slot_mask)];
            c->e[c->ne].Jspan = jspan;
            c->ne++;
        }
        if (t->J[RR_IDX(k, t->slot_mask)] < minJ) {
            minJ = t->J[RR_IDX(k, t->slot_mask)];
            if (c->nl >= TP3G_CELL_MAX)
                return -1;
            c->l[c->nl].c = t->s0[RR_IDX(k, t->slot_mask)];
            c->l[c->nl].J = minJ;
            c->nl++;
        }
        k++;
    }
    c->done = TP3G_ROW_DONE(t, k);    /* an open table: a scan that ended at the table end is not kept; a later row may belong to it */
    *out = c;
    return 0;
}

void tp3g_margined(const tp3g_row *rows, int n, double m, tp3g_row *out)
{
    int k;

    if (m == 0.0) {
        for (k = 0; k < n; k++)
            out[RR_IDX(k, TP3G_DENSE_MASK)] = rows[RR_IDX(k, TP3G_DENSE_MASK)];
        return;
    }
    {
        double f = 1.0 - m;
        for (k = 0; k < n; k++) {
            out[RR_IDX(k, TP3G_DENSE_MASK)].s0 = rows[RR_IDX(k, TP3G_DENSE_MASK)].s0;
            out[RR_IDX(k, TP3G_DENSE_MASK)].s1 = rows[RR_IDX(k, TP3G_DENSE_MASK)].s1;
            out[RR_IDX(k, TP3G_DENSE_MASK)].V = rows[RR_IDX(k, TP3G_DENSE_MASK)].V * f;
            out[RR_IDX(k, TP3G_DENSE_MASK)].A = rows[RR_IDX(k, TP3G_DENSE_MASK)].A * f;
            out[RR_IDX(k, TP3G_DENSE_MASK)].J = rows[RR_IDX(k, TP3G_DENSE_MASK)].J * f;
        }
    }
}

static int ci_clamp(const double *s0, uint64_t lo, uint64_t hi, double p, uint64_t mask)
{
    int i = tp3g_row_above(s0, lo, hi, p, mask) - 1;
    return (i > (int)lo) ? i : (int)lo;
}

static double slice_min(const double *a, int lo, int hi, uint64_t mask)    /* Python min(a[lo:hi + 1]), first of equals */
{
    double m = a[RR_IDX(lo, mask)];
    int k;

    for (k = lo + 1; k <= hi; k++)
        if (a[RR_IDX(k, mask)] < m)
            m = a[RR_IDX(k, mask)];
    return m;
}

void tp3g_limits(const tp3g_tab *t, double x, double v, double a, double out[3])
{
    const double T = TP3G_T;
    double J0 = t->J[RR_IDX(ci_clamp(t->s0, t->tail_row, t->head_row, x, t->slot_mask), t->slot_mask)];
    double Delta = tp3g_pymax(0.0, v * T + a * T * T / 2.0 + J0 * pow(T, 3.0) / 6.0);
    int ic = ci_clamp(t->s0, t->tail_row, t->head_row, x - TP3G_CLOSED_EPS, t->slot_mask);
    int ie = ci_clamp(t->s0, t->tail_row, t->head_row, x + Delta + TP3G_CLOSED_EPS, t->slot_mask);

    out[0] = slice_min(t->J, ic, ie, t->slot_mask);
    out[1] = slice_min(t->A, ic, ie, t->slot_mask);
    out[2] = slice_min(t->V, ic, ie, t->slot_mask);
}

void tp3g_env_make(tp3g_env *e, const tp3g_row *rows, int n, double *s0, double *s1, double *V, double *A, double *J)
{
    int k;

    for (k = 0; k < n; k++) {
        s0[RR_IDX(k, TP3G_DENSE_MASK)] = rows[RR_IDX(k, TP3G_DENSE_MASK)].s0;
        s1[RR_IDX(k, TP3G_DENSE_MASK)] = rows[RR_IDX(k, TP3G_DENSE_MASK)].s1;
        V[RR_IDX(k, TP3G_DENSE_MASK)] = rows[RR_IDX(k, TP3G_DENSE_MASK)].V;
        A[RR_IDX(k, TP3G_DENSE_MASK)] = rows[RR_IDX(k, TP3G_DENSE_MASK)].A;
        J[RR_IDX(k, TP3G_DENSE_MASK)] = rows[RR_IDX(k, TP3G_DENSE_MASK)].J;
    }
    e->n = n; e->tail_row = 0u; e->head_row = (uint64_t)n; e->slot_mask = TP3G_DENSE_MASK;
    e->end = s1[RR_IDX(n - 1, TP3G_DENSE_MASK)];
    e->s0 = s0;
    e->s1 = s1;
    e->V = V;
    e->A = A;
    e->J = J;
}

void tp3g_env_cr(const tp3g_env *e, double lo, double hi, int *i0, int *i1)
{
    *i0 = ci_clamp(e->s0, e->tail_row, e->head_row, lo - TP3G_ENV_EPS, e->slot_mask);
    *i1 = ci_clamp(e->s0, e->tail_row, e->head_row, hi + TP3G_ENV_EPS, e->slot_mask);
}

int tp3g_env_lim(const tp3g_env *e, double lo, double hi, double out[3])
{
    int i0, i1;

    tp3g_env_cr(e, lo, hi, &i0, &i1);
    if (i1 < i0)
        return -1;
    out[0] = slice_min(e->V, i0, i1, e->slot_mask);
    out[1] = slice_min(e->A, i0, i1, e->slot_mask);
    out[2] = slice_min(e->J, i0, i1, e->slot_mask);
    return 0;
}

/* see tp3g_tab.h. Every word is a function of its own row alone. */
void tp3g_tab_put(tp3g_tab *t, tp3g_env *e, const tp3g_row *row, const tp3g_row *mrow, uint64_t id)
{
    const size_t s = (size_t)(id & TP3G_RR_MASK), m = s + TP3G_ROWRING_N;

    e->s0[s] = e->s0[m] = row->s0;
    e->s1[s] = e->s1[m] = row->s1;
    e->V[s] = e->V[m] = row->V;           /* e, t here: the BASE views (slot 0), set by the caller */
    e->A[s] = e->A[m] = row->A;
    e->J[s] = e->J[m] = row->J;
    t->s0[s] = t->s0[m] = mrow->s0;
    t->V[s] = t->V[m] = mrow->V;
    t->A[s] = t->A[m] = mrow->A;
    t->J[s] = t->J[m] = mrow->J;
    t->cc[s].done = 0;
}

__thread tp3g_ringwin tp3g_rw;
void tp3g_ring_refuse(const char *file, int line, const char *reader, double asked)
{
    if (!tp3g_rw.n++)
        fprintf(TP3G_ERR, "%s:%d REFUSED ring read by %s: tail %llu head %llu asked %.17g floor F_gen %llu held by %s\n", file, line, reader, tp3g_rw.tail, tp3g_rw.head,
                asked, tp3g_rw.tail, tp3g_rw.who == 1 ? "K7 observer" : tp3g_rw.who == 2 ? "rest observer" : "row of x");
}

int tp3g_ring_floor_step(const double *s0, int cnt, double fx, int lookback)
{
    const int ix = (tp3g_bisect_right)(s0, cnt, fx) - 1;
    int d = (ix < 0 ? 0 : ix) - lookback;

    if (d > cnt - 1)
        d = cnt - 1;
    return d > 0 ? d : 0;
}
