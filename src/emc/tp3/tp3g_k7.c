/* tp3g_k7.c:  chunk S1.5c (see tp3g_k7.h). Line references are to the unchanged reference: audit.py 418197db6c6a9436,
 * K7/k7jerk.py f2be50602c747651, S1/s1lib.py 928324acd6efc41d. */
#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include "tp3g_k7.h"


/* ------------------------------------------------------------------ E8 (s1lib.py:269-300) */
static void dy_int(tp3g_dy *r, long v)
{
    tp3g_z_u64(&r->m, (uint64_t)(v < 0 ? -v : v), v < 0);
    r->k = 0;
}

static void dy_half(tp3g_dy *r)
{
    if (r->m.n)
        r->k++;
}

/* float(r / 10^p): the dyadic r 2^-p over 5^p */
static int f10(const tp3g_dy *r, int p, double *x)
{
    tp3g_dy t = *r;

    if (t.m.n)
        t.k += p;
    return tp3g_dy_to_double5(&t, p, x);
}

int tp3g_k7_qval(tp3g_qc *c, tp3g_dy *q, const tp3g_dy *V, const tp3g_dy *A, const tp3g_dy *j, const tp3g_dy *D)
{
    tp3g_dy t1, t2;

    tp3g_dy_mul(c, &t1, A, D);
    tp3g_dy_add(c, &t1, V, &t1);
    tp3g_dy_mul(c, &t2, j, D);
    tp3g_dy_mul(c, &t2, &t2, D);
    dy_half(&t2);
    tp3g_dy_add(c, q, &t1, &t2);
    return c->ovf ? TP3G_Q_INVALID : 0;
}

/* round(q) half-even as int64 (|value| < 2^60), and Python's tie test abs(float(q - floor(q)) - 0.5) < 1e-9 */
static int nv_of(tp3g_qc *c, const tp3g_dy *q, int64_t *nv, int *tie)
{
    tp3g_z p2, f, t, fr;
    tp3g_dy fd;
    double x = 0.0;
    int tz = 0, rc;
    uint64_t u;

    tp3g_z_u64(&p2, 1, 0);
    tp3g_z_shl(c, &p2, &p2, q->k);
    tp3g_z_round_he(c, &f, &q->m, &p2, &tz);
    if (c->ovf)
        return TP3G_Q_INVALID;
    if (tp3g_z_bits(&f) > 60)
        return TP3G_Q_INVALID;
    u = (uint64_t)(f.n > 0 ? f.d[0] : 0) | ((uint64_t)(f.n > 1 ? f.d[1] : 0) << 32);
    *nv = f.neg ? -(int64_t)u : (int64_t)u;
    tp3g_z_mul(c, &t, &f, &p2);                   /* floor: the nearest, one lower when it lies above q */
    if (tp3g_z_cmp(&t, &q->m) > 0) {
        tp3g_z one;
        tp3g_z_u64(&one, 1, 0);
        tp3g_z_sub(c, &f, &f, &one);
        tp3g_z_mul(c, &t, &f, &p2);
    }
    tp3g_z_sub(c, &fr, &q->m, &t);                /* the fraction, 0 <= fr < 2^k */
    if (c->ovf)
        return TP3G_Q_INVALID;
    *tie = 0;
    if (fr.n == 0)
        return 0;
    fd.m = fr;
    fd.k = q->k;
    rc = tp3g_dy_to_double5(&fd, 0, &x);
    if (rc)                                       /* only below 2^-1022 (fr < 1): Python's float is ~0, no tie */
        return 0;
    *tie = fabs(x - 0.5) < 1e-9;
    return 0;
}


/* ------------------------------------------------------------------ instrument */
int tp3g_k7_jmin(const tp3g_k7row *tab, int first, int n, double xa, double xb, double *m, uint64_t slot_mask)
{
    int lo = first, hi = n, i, found = 0;
    double x = 0.0;

    if (xb < xa) {
        x = xa;
        xa = xb;
        xb = x;
    }
    x = xa - TP3G_K7_EPS;
    while (lo < hi) {                                 /* bisect.bisect_left(S1, xa - EPS) */
        int mid = lo + (hi - lo) / 2;
        if (tab[RR_IDX(mid, slot_mask)].s1 < x)
            lo = mid + 1;
        else
            hi = mid;
    }
    for (i = lo; i < n && tab[RR_IDX(i, slot_mask)].s0 <= xb + TP3G_K7_EPS; i++)
        if (!found || tab[RR_IDX(i, slot_mask)].J < *m) {
            *m = tab[RR_IDX(i, slot_mask)].J;
            found = 1;
        }
    return found;
}


/* ------------------------------------------------------------------ the incremental form (port item 5a)
 * The same term, fed the pieces as the generator publishes them: E8's tick samples from the exact end state of the pieces so far (the loop of e8 per piece, verbatim),
 * jerk3 and jerk_local on a window of three samples, and the episodes as maximal runs of sign flips (a run of at least TP3G_K7_RUN flips is one episode, counted when the run ends,
 * seen as soon as it reaches TP3G_K7_RUN). After the last piece tp3g_k7s_finish adds the one more tick at rest and closes the last run: the count then equals tp3g_k7_term on the whole list. */
int tp3g_k7s_init(tp3g_k7s *g, const tp3g_k7row *tab, int ntab)
{
    if (!g || !tab || ntab < 1)
        return TP3G_Q_INVALID;
    memset(g, 0, sizeof(*g));
    dy_int(&g->V, 0);
    dy_int(&g->A, 0);
    dy_int(&g->T0, 0);
    g->tab = tab;
    g->ntab = ntab; g->tail_row = 0u; g->slot_mask = TP3G_DENSE_MASK;
    g->first_q0 = -1;
    return 0;
}

/*  ( Option C): the onset-preserving capture of k7s_sample. Scalar stores and compares only; nothing allocates, nothing here changes the term (g->nep, g->seen, g->first_q0, g->run are read, never written).
 * k7s_ep_add: one sample of the locked episode: stored while the array has room, the three peaks go on to the end of the episode (the array full or not) */
static void k7s_ep_add(tp3g_k7s *g, long q, double js, double Jq, double j, int sg, double x)
{
    int n = g->ep_n;
    double ajs = fabs(js), aj = fabs(j), pct = Jq > 0.0 ? 100.0 * aj / Jq : 0.0;

    if (n < TP3G_K7_EP_CAP) {
        g->ep_q[n] = q;
        g->ep_js[n] = js;
        g->ep_Jq[n] = Jq;
        g->ep_j[n] = j;
        g->ep_sg[n] = sg;
        g->ep_x[n] = x;
        g->ep_n = n + 1;
    }
    if (ajs > g->ep_peak_js)
        g->ep_peak_js = ajs;
    if (aj > g->ep_peak_j)
        g->ep_peak_j = aj;
    if (pct > g->ep_peak_pct)
        g->ep_peak_pct = pct;
}

/* every sample goes into the ring first (so the ring always holds the last TP3G_K7_PRE samples, a later episode finds its own q0 - 2); the 3rd flip of a run (run == TP3G_K7_RUN at sample q = runq + 2 = q0 + 3, q0 = runq - 1)
 * locks the capture and copies the ring's samples from q0 - 2 (q 0 at the least); a locked capture takes every following sample */
static void k7s_capture(tp3g_k7s *g, long q, double js, double Jq, int flip)
{
    long h = g->ph;
    double x = g->xr[(q + 2) % 3];

    g->pq[h] = q;
    g->pjs[h] = js;
    g->pJq[h] = Jq;
    g->pj[h] = g->cur_j;
    g->px[h] = x;
    g->psg[h] = g->sg;
    g->ph = h + 1 == TP3G_K7_PRE ? 0 : h + 1;
    g->pn++;
    if (flip && g->run == TP3G_K7_RUN && g->ep_locked && g->runq != g->ep_runq)
        g->ep_more++;                                   /* another episode began inside a capture still held */
    if (flip && g->run == TP3G_K7_RUN && !g->ep_locked) {
        long q0 = g->runq - 1, from = q0 - 2 > 0 ? q0 - 2 : 0, base = g->pn >= TP3G_K7_PRE ? g->ph : 0;
        int cnt = g->pn >= TP3G_K7_PRE ? TP3G_K7_PRE : (int)g->pn, i;

        g->ep_locked = 1;
        g->ep_n = 0;
        g->ep_q0 = q0;
        g->ep_runq = g->runq;
        g->ep_flips = g->run;
        g->ep_q1 = q;
        g->ep_peak_js = 0.0;
        g->ep_peak_j = 0.0;
        g->ep_peak_pct = 0.0;
        g->ep_seen++;
        for (i = 0; i < cnt; i++) {                     /* oldest first: from the slot the next sample would overwrite */
            long k = (base + i) % TP3G_K7_PRE;

            if (g->pq[k] >= from)
                k7s_ep_add(g, g->pq[k], g->pjs[k], g->pJq[k], g->pj[k], g->psg[k], g->px[k]);
        }
    } else if (g->ep_locked) {
        if (flip && g->runq == g->ep_runq) {            /* the captured run goes on */
            g->ep_q1 = q;
            g->ep_flips = g->run;
        }
        k7s_ep_add(g, q, js, Jq, g->cur_j, g->sg, x);
    }
}

void tp3g_k7s_ep_clear(tp3g_k7s *g)
{
    if (!g)
        return;
    g->ep_reported = g->ep_seen;
    g->ep_locked = 0;
    g->ep_n = 0;
    g->ep_q0 = 0;
    g->ep_q1 = 0;
    g->ep_runq = 0;
    g->ep_flips = 0;
    g->ep_peak_js = 0.0;
    g->ep_peak_j = 0.0;
    g->ep_peak_pct = 0.0;
}

static void k7s_sample(tp3g_k7s *g, int64_t nv, double x)
{
    long s = g->ns, q = 0;

    g->nvr[s % 3] = nv;
    g->xr[s % 3] = x;
    g->ns = s + 1;
    if (g->ns < 3)
        return;
    q = g->ns - 3;
    {
        int64_t n0 = g->nvr[q % 3], n1 = g->nvr[(q + 1) % 3], n2 = g->nvr[(q + 2) % 3];
        double js = (double)(n2 - 2 * n1 + n0), Jq = 1.0, m = 0.0;
        int flip;

        if (tp3g_k7_jmin(g->tab, (int)g->tail_row, g->ntab, g->xr[q % 3], g->xr[(q + 2) % 3], &m, g->slot_mask) && m != 0.0)
            Jq = m;
        if (fabs(js) > TP3G_K7_THR * Jq)
            g->sg = js > 0 ? 1 : -1;
        flip = q >= 1 && g->prev != 0 && g->sg != 0 && g->sg != g->prev;
        if (flip) {
            if (g->run == 0)
                g->runq = q;
            g->run++;
            if (g->run >= TP3G_K7_RUN) {
                if (!g->seen)
                    g->first_q0 = g->runq - 1;
                g->seen = 1;
            }
        } else {
            if (g->run >= TP3G_K7_RUN)
                g->nep++;
            g->run = 0;
        }
        g->prev = g->sg;
        k7s_capture(g, q, js, Jq, flip);                 /* the onset-preserving capture (reads the run state above, writes none of it) */
    }
}

int tp3g_k7s_feed(tp3g_k7s *g, const tp3g_k7pc *pc, int npc)
{
    tp3g_qc c = { 0, 0 };
    tp3g_dy jd, H, te, D, q, nkd, t;
    double fv, fa, fj, df, hf;
    int i, tie = 0;
    int64_t nv = 0;

    if (!g || !g->tab || (npc > 0 && !pc))
        return TP3G_Q_INVALID;
    for (i = 0; i < npc; i++) {
        const tp3g_k7pc *p = &pc[i];

        tp3g_dy_of(&c, &jd, p->j);
        if (p->tg) {
            dy_int(&H, 1);
        } else {
            tp3g_dy_of(&c, &H, p->h);
            tp3g_dy_mulu(&c, &H, &H, 1000);
        }
        tp3g_dy_add(&c, &te, &g->T0, &H);
        if (c.ovf || f10(&g->V, 6, &fv) || f10(&g->A, 3, &fa))
            return TP3G_Q_INVALID;
        fj = p->j == 0.0 ? 0.0 : p->j;
        for (;;) {
            dy_int(&nkd, g->nk);
            if (tp3g_dy_cmp(&c, &nkd, &te) > 0)
                break;
            tp3g_dy_sub(&c, &D, &nkd, &g->T0);
            if (tp3g_k7_qval(&c, &q, &g->V, &g->A, &jd, &D) || nv_of(&c, &q, &nv, &tie) || f10(&D, 3, &df))
                return TP3G_Q_INVALID;
            g->cur_j = fj;                                 /* the jerk of the piece in effect at this tick */
            k7s_sample(g, nv, g->x + fv * df + fa * df * df / 2 + fj * pow(df, 3) / 6);
            g->nk++;
        }
        hf = p->tg ? 0.001 : p->h;
        g->x += fv * hf + fa * hf * hf / 2 + fj * pow(hf, 3) / 6;
        tp3g_dy_mul(&c, &t, &g->A, &H);
        tp3g_dy_add(&c, &g->V, &g->V, &t);
        tp3g_dy_mul(&c, &t, &jd, &H);
        tp3g_dy_mul(&c, &t, &t, &H);
        dy_half(&t);
        tp3g_dy_add(&c, &g->V, &g->V, &t);
        tp3g_dy_mul(&c, &t, &jd, &H);
        tp3g_dy_add(&c, &g->A, &g->A, &t);
        g->T0 = te;
        if (c.ovf)
            return TP3G_Q_INVALID;
        g->npc++;
    }
    return 0;
}

int tp3g_k7s_finish(tp3g_k7s *g, int *term)
{
    tp3g_qc c = { 0, 0 };
    int64_t nv = 0;
    int tie = 0;

    if (!g || !term || g->npc < 1)
        return TP3G_Q_INVALID;
    if (nv_of(&c, &g->V, &nv, &tie))
        return TP3G_Q_INVALID;
    g->cur_j = 0.0;                                   /* the closing sample is at rest */
    k7s_sample(g, nv, g->x);
    if (g->run >= TP3G_K7_RUN) {                      /* the run that reaches the end of the list */
        g->nep++;
        g->run = 0;
    }
    *term = (int)g->nep;
    return 0;
}

/* the incremental K7 term in the absolute word domain. Identical to tp3g_k7s_init except that the reconstructed position g->x starts at the
 * section's planned origin x0, so every sample asks jmin of the absolute table at the absolute position of the stream (the old init left g->x = +0.0, a relative position against
 * an absolute table for any origin != 0). THR, the J selection, the run rule and every sample time are unchanged. x0 = +0.0 gives exactly tp3g_k7s_init. */
int tp3g_k7s_init_x0(tp3g_k7s *g, const tp3g_k7row *tab, int ntab, double x0)
{
    int rc;
    if (!isfinite(x0))
        return TP3G_Q_INVALID;
    rc = tp3g_k7s_init(g, tab, ntab);
    if (rc == 0)
        g->x = x0;
    return rc;
}

/* exact moving state in the existing K7 time / velocity units.
 * No binary64 multiplication before conversion to the dyadic observer. */
int tp3g_k7s_init_xva(tp3g_k7s *g, const tp3g_k7row *tab, int ntab,
                      double x0, double v0, double a0)
{
    tp3g_qc c = { 0, 0 };
    if (!(isfinite(v0) && v0 >= 0.0 && isfinite(a0)) ||
        tp3g_k7s_init_x0(g, tab, ntab, x0))
        return TP3G_Q_INVALID;
    tp3g_dy_of(&c, &g->V, v0);
    tp3g_dy_mulu(&c, &g->V, &g->V, 1000000u);
    tp3g_dy_of(&c, &g->A, a0);
    tp3g_dy_mulu(&c, &g->A, &g->A, 1000u);
    return c.ovf ? TP3G_Q_INVALID : 0;
}
