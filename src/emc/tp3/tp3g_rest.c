/* tp3g_rest.c: , chunk S1.5b (PORT-MAP.r3 P52): K2/k2smp.py Traj (52-87), PERIODS[:6] (16) and rests (113-135, strict).
 * Operation order exactly as Python's: `x += v dt + a dt dt / 2 + j dt ** 3 / 6` adds the whole right-hand side to x; the sample sums run
 * left to right; `max(ve, 0.0)` returns ve unless 0.0 > ve (so -0.0 stays -0.0, which fmax does not promise). */
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>
#include "tp3g_rest.h"
#include "tp3g_msg.h"
#define UDG_INIT(env)
#define UDG_SAMPLE(s, i, k, P, v, x, a)
#define UDG_FIN(s)

const double tp3g_rest_P[TP3G_REST_NP] = { 2000e-6, 1000e-6, 500e-6, 333333e-9, 250e-6, 125e-6 };

static double hof(const tp3g_k7pc *p)
{
    return p->tg ? 0.001 : p->h;
}


/* ---- the incremental form (port item 5a): Traj.__init__, Traj.sample and rests for the six periods, fed the pieces as they are published.
 * A sample at time tm = k P is final as soon as tm < the end time of the pieces fed (it then lies in the piece that ends after it, as the whole list's search finds it); the samples at tm >= T
 * (the end of all pieces) are the end state and are added by tp3g_rs_finish. rests becomes a scan: a run of samples with v < REST_V counts when a moving sample (v >= REST_V) follows it and the run has
 * MINTICKS samples and keeps EXCL from both ends; a run after the last moving sample and a run before the first one never count. Same operation order as tp3g_traj_init / tp3g_traj_sample / tp3g_rests. */
int tp3g_rs_init(tp3g_rs *s, double L, const tp3g_renv *env)
{
    int i;

    if (!s || !isfinite(L))
        return TP3G_Q_INVALID;
    memset(s, 0, sizeof(*s));
    s->L = L;
    s->env = env; UDG_INIT(env)
    for (i = 0; i < TP3G_REST_NP; i++)
        s->first[i] = -1;
    return 0;
}

/* the record of the rest just counted for period i (print only) */
static void rs_ep_add(tp3g_rs *s, int i)
{
    const tp3g_rsp *p = &s->p[i];
    tp3g_rsep *e;

    if (s->ep_n >= TP3G_REST_EPQ) {
        s->ep_lost++;
        return;
    }
    e = &s->ep[s->ep_n++];
    e->i = i;
    e->nr = p->nr;
    e->k = p->lowk;
    e->n = p->lown;
    e->x0 = p->lowx0;
    e->xq = p->lowxq;
    e->vmin = p->lowvmin;
    e->n_slow = p->n_slow;
    e->n_env = p->n_env;
    e->n_cnt = p->n_cnt;
    e->npc = s->npc;
    e->first_pc = s->first[i];
}

/* a run of samples below TP3G_REST_V ends (at a moving sample or at an exempt one): it counts as a rest when it has TP3G_REST_MINTICKS samples and keeps TP3G_REST_EXCL from both ends */
static void rs_end_run(tp3g_rs *s, int i)
{
    tp3g_rsp *p = &s->p[i];

    if (p->low) {
        if (p->lown >= TP3G_REST_MINTICKS && p->lowx0 >= s->xs + TP3G_REST_EXCL && p->lowxq <= s->L - TP3G_REST_EXCL) {    /* EXCL from the absolute start s->xs (+0.0 + EXCL == EXCL bit for bit for the old init) and from the table end L, as before */
            if (p->nr == 0) {
                p->first_k = p->lowk;
                p->first_n = p->lown;
                p->first_x = p->lowx0;
            }
            p->nr++;
            if (s->first[i] < 0)
                s->first[i] = s->npc;
            rs_ep_add(s, i);
        }
        p->low = 0;
    }
}

static void rs_sample(tp3g_rs *s, int i, double v, double x)
{
    tp3g_rsp *p = &s->p[i];
    int kd = tp3g_renv_kind(s->env, x);

    if (v < TP3G_REST_V) {
        if (kd == 1)
            p->n_slow++;
        else if (kd == 2)
            p->n_env++;
        else
            p->n_cnt++;
    }
    if (kd) {                                                       /* forced by the table (tp3g_rest.h): it ENDS a pending run (a run that already meets the rest rule counts, as at a moving sample) and is not a moving sample */
        rs_end_run(s, i);
        return;
    }
    if (v >= TP3G_REST_V) {
        rs_end_run(s, i);
        p->seen = 1;
    } else if (p->seen) {
        if (!p->low) {
            p->low = 1;
            p->lown = 0;
            p->lowx0 = x;
            p->lowk = p->k;
            p->lowvmin = v;
        }
        if (v < p->lowvmin)
            p->lowvmin = v;
        p->lown++;
        p->lowxq = x;
    }
}

int tp3g_rs_feed(tp3g_rs *s, const tp3g_k7pc *pc, int npc)
{
    int n, i;

    if (!s || (npc > 0 && !pc))
        return TP3G_Q_INVALID;
    for (n = 0; n < npc; n++) {
        double dt = hof(&pc[n]), t0 = s->t, x0 = s->x, v0 = s->v, a0 = s->a, e, e3, tt;

        if (!isfinite(pc[n].j) || !isfinite(dt))
            return TP3G_Q_INVALID;
        {                                                            /* the piece and its start state, before the samples of this piece (print only) */
            tp3g_rspc *h = &s->hpc[s->npc % TP3G_REST_HPC];

            h->idx = s->npc;
            h->j = pc[n].j;
            h->h = dt;
            h->t0 = t0;
            h->x0 = x0;
            h->v0 = v0;
            h->a0 = a0;
            h->tg = pc[n].tg;
        }
        e3 = pc[n].j * pow(dt, 3.0) / 6.0;
        e = v0 * dt + a0 * dt * dt / 2.0;
        e = e + e3;
        s->x = x0 + e;
        e = a0 * dt + pc[n].j * dt * dt / 2.0;
        s->v = v0 + e;
        s->a = a0 + pc[n].j * dt;
        tt = t0 + dt;
        s->t = tt;
        s->npc++;
        for (i = 0; i < TP3G_REST_NP; i++) {
            tp3g_rsp *p = &s->p[i];
            double P = tp3g_rest_P[i];

            for (;;) {
                double tm = (double)p->k * P, tau, xs, vs;

                if (!(tm < tt))
                    break;
                tau = tm - t0;
                e = x0 + v0 * tau;
                e = e + a0 * tau * tau / 2.0;
                e = e + pc[n].j * pow(tau, 3.0) / 6.0;
                xs = e;
                e = v0 + a0 * tau;
                e = e + pc[n].j * tau * tau / 2.0;
                vs = e;
                rs_sample(s, i, vs, xs); UDG_SAMPLE(s, i, p->k, P, vs, xs, a0 + pc[n].j * tau)
                p->k++;
            }
        }
    }
    return 0;
}

int tp3g_rs_finish(tp3g_rs *s)
{
    int i;

    if (!s || s->npc < 1 || !isfinite(s->t) || !isfinite(s->x) || !isfinite(s->v) || !isfinite(s->a))
        return TP3G_Q_INVALID;
    for (i = 0; i < TP3G_REST_NP; i++) {
        tp3g_rsp *p = &s->p[i];
        double P = tp3g_rest_P[i], q = s->t / P - 1e-9;
        long n, k;

        if (!isfinite(q) || q > (double)(INT_MAX - 4) || q < -(double)(INT_MAX - 4))
            return TP3G_Q_INVALID;
        n = (long)ceil(q) + 1;
        for (k = p->k; k < n + 1; k++) {
            p->k = k;
            rs_sample(s, i, (0.0 > s->v) ? 0.0 : s->v, s->x);
        }
    }
    UDG_FIN(s) return 0;
}

/* see tp3g_rest.h; the expressions are those of the sampling loop of tp3g_rs_feed, so the words are the observer's own */
const tp3g_rspc *tp3g_rs_held(const tp3g_rs *s, double t, double *x, double *v, double *a)
{
    long n, lo;

    if (!s || !x || !v || !a)
        return NULL;
    lo = s->npc > TP3G_REST_HPC ? s->npc - TP3G_REST_HPC : 0;
    for (n = s->npc - 1; n >= lo; n--) {
        const tp3g_rspc *h = &s->hpc[n % TP3G_REST_HPC];
        double tau, e;

        if (!(t >= h->t0 && t < h->t0 + h->h))
            continue;
        tau = t - h->t0;
        e = h->x0 + h->v0 * tau;
        e = e + h->a0 * tau * tau / 2.0;
        e = e + h->j * pow(tau, 3.0) / 6.0;
        *x = e;
        e = h->v0 + h->a0 * tau;
        e = e + h->j * tau * tau / 2.0;
        *v = e;
        *a = h->a0 + h->j * tau;
        return h;
    }
    return NULL;
}

/* ---- the table-forced exemption (port item 5a; see tp3g_rest.h) */
static double renv_t(double ve, double A, double J, double vt)       /* the tau where ve + A tau + J tau^2 / 2 reaches vt */
{
    return (-A + sqrt(A * A + 2.0 * J * (vt - ve))) / J;
}

static double renv_d(double ve, double A, double J, double T)       /* the distance over tau = T: ve T + A T^2 / 2 + J T^3 / 6, the operations in this order */
{
    return ve * T + A * T * T / 2.0 + J * pow(T, 3.0) / 6.0;
}

/* the window distance beside a group of slow rows: the SHORTEST distance at which the strongest table-legal profile reaches TP3G_REST_V. At tau before the boundary the deceleration is at most Ad + J tau (Ad: the boundary deceleration, at most the boundary row's A; J: the jerk limit),
 * so the speed is at most ve + Ad tau + J tau^2 / 2 from the boundary speed ve in [0, V] (V: the boundary row's cap). Over ve in [0, V] the distance has no interior minimum (dd/dve = (J T^2 / 2 - ve) / (Ad + J T) changes sign at most once, from + to -), so the shortest is
 * min(d(0), d(V)); it falls as Ad rises, so Ad = A. The state (ve = 0, Ad = A) is not reachable: this is a relaxation that can only NARROW the window (derived and probed with sympy / mpmath: FP/decide/rest_window_oracle.r1.py). */
static double renv_win(double V, double A, double J)
{
    double d0 = renv_d(0.0, A, J, renv_t(0.0, A, J, TP3G_REST_V));
    double d1 = renv_d(V, A, J, renv_t(V, A, J, TP3G_REST_V));

    return d0 < d1 ? d0 : d1;
}

static int renv_scan(const tp3g_k7row *tab, int first, int ntab, int i, tp3g_renv *e, uint64_t slot_mask, double passed_x)
{
    int a = 0, b = 0;

    while (i < ntab) {
        double xa, xb, Jin, Jout, d0 = 0.0, d1 = 0.0;
        int it, k;

        if (!(tab[RR_IDX(i, slot_mask)].V < TP3G_REST_V)) {
            i++;
            continue;
        }
        a = i;
        while (i + 1 < ntab && tab[RR_IDX(i + 1, slot_mask)].V < TP3G_REST_V)
            i++;
        b = i;
        i++;
        if (e->n + 3 > TP3G_RENV_MAX) {                              /* the groups the observers have passed give their room back */
            int drop = 0, k2;

            while (3 * drop < e->n && e->iv[3 * drop + 2].b < passed_x)
                drop++;
            if (!drop)
                return TP3G_Q_INVALID;
            memmove(e->iv, e->iv + 3 * drop, sizeof(e->iv[0]) * (size_t)(e->n - 3 * drop));
            for (k2 = drop; 3 * k2 < e->n; k2++) {
                e->gb[k2 - drop] = e->gb[k2];
                e->gend[k2 - drop] = e->gend[k2];
                e->g[k2 - drop] = e->g[k2];
            }
            e->n -= 3 * drop;
        }
        xa = tab[RR_IDX(a, slot_mask)].s0;
        xb = tab[RR_IDX(b, slot_mask)].s1;
        Jin = a > first ? tab[RR_IDX(a - 1, slot_mask)].J : tab[RR_IDX(a, slot_mask)].J;
        Jout = b + 1 < ntab ? tab[RR_IDX(b + 1, slot_mask)].J : tab[RR_IDX(b, slot_mask)].J;
        const double J0 = Jin;
        for (it = 0; it < 32; it++) {                                /* the jerk limit of EVERY row the window reaches (a larger J only shortens the reach): raised until the rows reached are all within it */
            double J2 = Jin;

            d0 = renv_win(tab[RR_IDX(a, slot_mask)].V, tab[RR_IDX(a, slot_mask)].A, Jin);
            for (k = a - 1; k >= first && tab[RR_IDX(k, slot_mask)].s1 > xa - d0; k--)
                if (tab[RR_IDX(k, slot_mask)].J > J2)
                    J2 = tab[RR_IDX(k, slot_mask)].J;
            if (!(J2 > Jin))
                break;
            Jin = J2;
        }
        /* the widest approach reach goes below the lowest retained row: at least the largest J of the job so far (never a wider window than the full table) */
        if (first > 0 && e->jr > Jin && tab[RR_IDX(first, slot_mask)].s0 > xa - renv_win(tab[RR_IDX(a, slot_mask)].V, tab[RR_IDX(a, slot_mask)].A, J0))
            Jin = e->jr;
        e->gb[e->n / 3] = b;
        e->g[e->n / 3].V = tab[RR_IDX(b, slot_mask)].V;
        e->g[e->n / 3].A = tab[RR_IDX(b, slot_mask)].A;
        e->g[e->n / 3].J1 = Jout;
        e->gend[e->n / 3] = (unsigned char)(b + 1 >= ntab || tab[RR_IDX(ntab - 1, slot_mask)].s0 < xb + renv_win(tab[RR_IDX(b, slot_mask)].V, tab[RR_IDX(b, slot_mask)].A, Jout));   /* the widest exit reach (the first J) could take a later row */
        for (it = 0; it < 32; it++) {
            double J2 = Jout;

            d1 = renv_win(tab[RR_IDX(b, slot_mask)].V, tab[RR_IDX(b, slot_mask)].A, Jout);
            for (k = b + 1; k < ntab && tab[RR_IDX(k, slot_mask)].s0 < xb + d1; k++)
                if (tab[RR_IDX(k, slot_mask)].J > J2)
                    J2 = tab[RR_IDX(k, slot_mask)].J;
            if (!(J2 > Jout))
                break;
            Jout = J2;
        }
        d0 = renv_win(tab[RR_IDX(a, slot_mask)].V, tab[RR_IDX(a, slot_mask)].A, Jin);                      /* with the final jerk limits (the loops stop on a stable J or at their bound: never a wider window) */
        d1 = renv_win(tab[RR_IDX(b, slot_mask)].V, tab[RR_IDX(b, slot_mask)].A, Jout);
        if (!isfinite(xa) || !isfinite(xb) || !isfinite(d0) || !isfinite(d1))
            return TP3G_Q_INVALID;
        e->g[e->n / 3].Jm = Jout;
        e->iv[e->n].a = xa - d0;
        e->iv[e->n].b = xa;
        e->iv[e->n++].kind = 2;
        e->iv[e->n].a = xa;
        e->iv[e->n].b = xb;
        e->iv[e->n++].kind = 1;
        e->iv[e->n].a = xb;
        e->iv[e->n].b = xb + d1;
        e->iv[e->n++].kind = 2;
    }
    e->nt = ntab;
    return 0;
}
static void renv_jmax(const tp3g_k7row *tab, int i, int ntab, tp3g_renv *e, uint64_t slot_mask)   /* the running maximum of J over rows [i, ntab) */
{
    for (; i < ntab; i++)
        if (tab[RR_IDX(i, slot_mask)].J > e->jr)
            e->jr = tab[RR_IDX(i, slot_mask)].J;
}
int tp3g_renv_build(const tp3g_k7row *tab, int first, int ntab, tp3g_renv *e, uint64_t slot_mask)
{
    if (!tab || !e || ntab - first < 1)
        return TP3G_Q_INVALID;
    e->n = 0;
    e->jr = 0.0;
    renv_jmax(tab, first, ntab, e, slot_mask);
    return renv_scan(tab, first, ntab, first, e, slot_mask, -HUGE_VAL);
}
/* an append of rows [nt, ntab) CONTINUES every open group, it never starts it again; no row below nt is read for an open group, and the search for new
 * groups starts at the first new row no open group used */
int tp3g_renv_append(const tp3g_k7row *tab, int first, int ntab, tp3g_renv *e, uint64_t slot_mask, double passed_x)
{
    int g, i, nt;

    if (!tab || !e || ntab - first < 1 || e->nt < first || ntab < e->nt)
        return TP3G_Q_INVALID;
    nt = i = e->nt;
    if (ntab == nt)
        return 0;
    for (g = 0; 3 * g < e->n; g++) {
        tp3g_renv_g *q = &e->g[g];
        tp3g_renv_iv *iv = &e->iv[3 * g];                       /* approach, slow rows, exit */
        int lo = nt, k = nt;
        double xb, w1, d1;

        if (!e->gend[g])
            continue;
        if (e->gb[g] == nt - 1) {                               /* 1: the group ends at the old table end: new slow rows extend it */
            while (k < ntab && tab[RR_IDX(k, slot_mask)].V < TP3G_REST_V)
                k++;
            if (k > nt) {
                e->gb[g] = k - 1;
                q->V = tab[RR_IDX(k - 1, slot_mask)].V;
                q->A = tab[RR_IDX(k - 1, slot_mask)].A;
                iv[1].b = tab[RR_IDX(k - 1, slot_mask)].s1;
            }
            q->J1 = q->Jm = tab[RR_IDX(k < ntab ? k : k - 1, slot_mask)].J;
            lo = i = k;
        }
        xb = iv[1].b;
        w1 = renv_win(q->V, q->A, q->J1);                       /* 2: the reach is always that of the FIRST J, never of the raised one */
        for (; lo < ntab && tab[RR_IDX(lo, slot_mask)].s0 < xb + w1; lo++)
            if (tab[RR_IDX(lo, slot_mask)].J > q->Jm)
                q->Jm = tab[RR_IDX(lo, slot_mask)].J;
        e->gend[g] = (unsigned char)(e->gb[g] + 1 >= ntab || tab[RR_IDX(ntab - 1, slot_mask)].s0 < xb + w1);
        d1 = renv_win(q->V, q->A, q->Jm);                       /* 3: the exit window from the raised J */
        if (!isfinite(xb) || !isfinite(d1))
            return TP3G_Q_INVALID;
        iv[2].a = xb;
        iv[2].b = xb + d1;
    }
    {                                                           /* 4; e->jr is still the job maximum of the rows BEFORE this append: rows below the lowest retained one are among them */
        const int rc = renv_scan(tab, first, ntab, i, e, slot_mask, passed_x);

        if (rc == 0)
            renv_jmax(tab, nt, ntab, e, slot_mask);
        return rc;
    }
}

int tp3g_renv_kind(const tp3g_renv *e, double x)
{
    int i;

    if (!e)
        return 0;
    for (i = 0; i < e->n; i++)
        if (e->iv[i].a <= x && x <= e->iv[i].b)
            return e->iv[i].kind;
    return 0;
}


/* the incremental rest observer in the absolute word domain: identical to tp3g_rs_init except that the sampled position starts at the planned
 * origin x0 and the start-side EXCL guard is measured from x0 (the end side keeps L - EXCL with L = the absolute table end, as before). REST_V, MINTICKS, EXCL, the periods and the
 * forced-envelope kinds (absolute table coordinates, tp3g_renv_kind) are unchanged. x0 = +0.0 gives exactly tp3g_rs_init. */
int tp3g_rs_init_x0(tp3g_rs *s, double x0, double L, const tp3g_renv *env)
{
    int rc;
    if (!isfinite(x0) || !(L > x0))
        return TP3G_Q_INVALID;
    rc = tp3g_rs_init(s, L, env);
    if (rc == 0) {
        s->x = x0;
        s->xs = x0;
    }
    return rc;
}
