/* tp3g_stopset.c: the stored stop of a state: the direct stop, judged whole (see tp3g_stopset.h). Build flags as every generator module: -ffp-contract=off
 * -fno-builtin-pow. */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "tp3g_stopset.h"
#include "tp3g_msg.h"

#define SS_PRINT 64                     /* refused stops that are printed; all are counted */

void (*tp3g_s7_ck)(void) = NULL;
long tp3g_ss_ds_calls, tp3g_ss_ds_none, tp3g_ss_ds_back;

static int fin(double x) { return isfinite(x) != 0; }

/* the running stage stamp of one call ( 3.1): the time since *last goes to stage k (k < 0: to none). Compiled to nothing without S1
 * diagnostics; no decision reads s1_ns */
static void ss_stamp(tp3g_stopset *s, long long *last, int k)
{
    struct timespec c;
    long long t;

    clock_gettime(CLOCK_MONOTONIC, &c);
    t = (long long)c.tv_sec * 1000000000LL + (long long)c.tv_nsec;
    if (k >= 0)
        s->s1_ns[k] += t - *last;
    *last = t;
}

/* the direct stop into ws->ds; with a lead: the lead piece, then the direct stop from its end, as one list */
static void ss_dstop(const tp3g_tab *t, tp3g_ssws *ws, double x, double v, double a)
{
    tp3g_dsres *d = &ws->ds;
    double s[3] = { x, v, a };

    if (ws->lead.h > 0.0)
        tp3g_integ(x, v, a, &ws->lead, 1, s);
    tp3g_dstop(t, s[0], s[1], s[2], d);
    if (!(ws->lead.h > 0.0) || !d->ok)
        return;
    if (d->npc >= TP3G_DS_MAXP) {
        d->ok = 0;
        d->why = TP3G_DSW_PIECES;
        return;
    }
    memmove(d->pc + 1, d->pc, sizeof(d->pc[0]) * (size_t)d->npc);
    d->pc[0] = ws->lead;
    d->npc++;
}

/* M:191 FlatRec.nt = max(1, int(ceil(tot / T - 1e-9))) with R-1's bound (tp3g_stopset.h) */
int tp3g_cs_ticks(double total, long *nt)
{
    double q = total / TP3G_T - 1e-9;

    if (!fin(total) || total < 0.0 || !(ceil(q) < TP3G_CS_NTMAX))    /* math.ceil raises on inf / NaN (M:191); a negative total (unreachable) is refused, stricter */
        return TP3G_GATE_INVALID;
    *nt = (long)ceil(q);
    if (*nt < 1)
        *nt = 1;
    return 0;
}

static int ss_inv(tp3g_ssres *r, int site)
{
    r->inv = site;
    return TP3G_GATE_INVALID;
}

/* refused: the bin and the reason */
static int ss_no(tp3g_stopset *s, tp3g_ssres *r, int bin, const char *stage, const char *text)
{
    s->s1_refbin = bin;
    snprintf(r->why, sizeof(r->why), "%.8s%.150s", stage, text);
    return 0;
}

/* the calculated stop ws->ds, judged whole; the first check that refuses it ends the call. An accepted one is the result */
static int ss_judge(tp3g_stopset *s, tp3g_ssws *ws, double x, double v, double a, tp3g_ssres *r, long long *tl)
{
    const tp3g_pc *const p = ws->ds.pc;
    const int n = ws->ds.npc;
    char t0[TP3G_SS_WL];
    tp3g_finres f;
    int k, nsp;

    if (tp3g_s7_ck)
        tp3g_s7_ck();
    tp3g_gsh_begin(&ws->gsh);                                       /* finish and gate_T0 judge this one list: they share its records */
    if (tp3g_finish_s(s->tab, TP3G_TOL_NOISE, x, v, a, p, n, &f, &ws->gsh))
        return ss_inv(r, TP3G_SI_GATE);
    ss_stamp(s, tl, TP3G_S1S_FIN);
    if (!f.legal)
        return ss_no(s, r, S1_B_FINISH, "fin:", tp3g_walk_why(f.r[0]));
    if (tp3g_s7_ck)
        tp3g_s7_ck();
    k = tp3g_gate_t0_s(s->env, x, v, a, p, n, t0, sizeof(t0), NULL, &ws->gsh);
    if (k != 0 && k != 1)
        return ss_inv(r, TP3G_SI_GATE);
    ss_stamp(s, tl, TP3G_S1S_GATE);
    if (!k)
        return ss_no(s, r, S1_B_GATE_T0, "T0:", t0);
    if (n > TP3G_SS_CAP2)
        return ss_no(s, r, S1_B_CAP2_NSPLIT, "cap2", "");
    nsp = tp3g_nsplit(s->env->s1, s->env->n, x, v, a, p, n, NULL);
    if (nsp > TP3G_SS_CAP2)
        return ss_no(s, r, S1_B_CAP2_NSPLIT, "cap2s", "");
    if (tp3g_s7_ck)
        tp3g_s7_ck();
    if (s->pubchk) {
        k = s->pubchk(s->pubctx, p, n);
        if (k < 0)
            return ss_inv(r, TP3G_SI_DEF);
#ifdef TP3G_GE_PRECHECK
        if (k == 2)
            return ss_no(s, r, S1_B_PUBCHK_GEPRE, "gepre", "");
#endif
        if (k)
            return ss_no(s, r, S1_B_PUBCHK_DUST, "dust", "");
    }
    k = tp3g_tick_max_above(s->env->s1, s->env->n, x, v, a, p, n, ws->tw, (int)(sizeof(ws->tw) / sizeof(ws->tw[0])), s->tm_hmax, s->tm_budget, TP3G_SS_CAP1);
    if (k == TP3G_Q_INVALID)
        return ss_inv(r, TP3G_SI_TMAX);
    if (k < 0)
        return ss_inv(r, TP3G_SI_DEF);
    if (k > TP3G_SS_CAP1)
        return ss_no(s, r, S1_B_PUBCHK_CAP1, "cap1t", "");
    if (nsp > TP3G_SS_KDN - TP3G_SS_CAP1)
        return ss_no(s, r, S1_B_CAP_N, "capN", "");
    ss_stamp(s, tl, TP3G_S1S_PASS2);
    r->pc = p;
    r->npc = n;
    r->dist = f.d;
    for (k = 0; k < n; k++)
        r->total += p[k].h;
    if (n > 0 && tp3g_cs_ticks(r->total, &r->nt))                   /* 0 pieces: at rest already, no tick */
        return ss_inv(r, TP3G_SI_NT);
    r->ok = 1;
    return 0;
}

int tp3g_stopset_run(tp3g_stopset *s, tp3g_ssws *ws, double x, double v, double a, tp3g_ssres *r)
{
    long long tl = 0;
    int rc;

    if (tp3g_s7_ck)
        tp3g_s7_ck();
    memset(r, 0, sizeof(*r));
    if (!s || !ws || !s->tab || !s->env)                            /* the entry guard, one site per clause */
        return ss_inv(r, TP3G_SI_NULLP);
    if (!tp3g_gate_tab_ok(s->tab))
        return ss_inv(r, TP3G_SI_TAB);
    if (!tp3g_gate_env_ok(s->env))
        return ss_inv(r, TP3G_SI_ENV);
    if (!fin(x) || !fin(v) || !fin(a))
        return ss_inv(r, TP3G_SI_STATE);
    s->s1_refbin = S1_B_OK;
    tp3g_ss_ds_calls++;
    ss_stamp(s, &tl, -1);
    ss_dstop(s->tab, ws, x, v, a);
    ss_stamp(s, &tl, TP3G_S1S_BUILD);
    rc = ws->ds.ok ? ss_judge(s, ws, x, v, a, r, &tl) : ss_no(s, r, S1_B_NO_BUILDER, "DS:", tp3g_dstop_why(ws->ds.why));
    if (rc || r->ok || ws->lead.h > 0.0)                            /* a lengthened stop is good or not: the landing asks again, from nearer or with a shorter one */
        return rc;
    if (!ws->ds.ok && (ws->ds.why == TP3G_DSW_RANGE || ws->ds.why == TP3G_DSW_LATE || ws->ds.why == TP3G_DSW_FAST)) {
        tp3g_ss_ds_none++;                                          /* the usual answer to a step that goes too far */
        return 0;
    }
    if (tp3g_ss_ds_back++ < SS_PRINT)
        fprintf(TP3G_ERR, "DSTOP_BACK %ld of %ld x %a v %a a %a code %s reason %s\n", tp3g_ss_ds_back, tp3g_ss_ds_calls, x, v, a, tp3g_dstop_why(ws->ds.why), r->why);
    return 0;
}
