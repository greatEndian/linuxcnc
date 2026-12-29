/* tp3g_igate.c: port item 5a (see tp3g_igate.h). */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "tp3g_igate.h"
#include "tp3g_msg.h"

static int row_ok(const tp3g_k7row *r)
{
    if (!isfinite(r->s0) || !isfinite(r->s1) || !isfinite(r->V) || !isfinite(r->A) || !isfinite(r->J))
        return 0;
    if (!(r->s1 > r->s0))
        return 0;
    return r->V > 0.0 && r->A > 0.0 && r->J > 0.0;
}

/* the validation and set-up shared by the two initializers (no domain rule here) */
static int ig_init_core(tp3g_ig *g, const tp3g_k7row *tab, int ntab)
{
    int i;

    if (!g || !tab || ntab < 1)
        return TP3G_GATE_INVALID;
    for (i = 0; i < ntab; i++) {
        if (!row_ok(&tab[RR_IDX(i, TP3G_DENSE_MASK)]))
            return TP3G_GATE_INVALID;
        if (i > 0 && tab[RR_IDX(i, TP3G_DENSE_MASK)].s0 < tab[RR_IDX(i - 1, TP3G_DENSE_MASK)].s0)
            return TP3G_GATE_INVALID;
    }
    memset(g, 0, sizeof(*g));
    if (tp3g_renv_build(tab, 0, ntab, &g->env, TP3G_DENSE_MASK) || tp3g_k7s_init(&g->k7, tab, ntab) || tp3g_rs_init(&g->rs, tab[RR_IDX(ntab - 1, TP3G_DENSE_MASK)].s1, &g->env))
        return TP3G_GATE_INVALID;
    g->k7_first_row = -1;
    for (i = 0; i < TP3G_REST_NP; i++)
        g->judge_first_row[i] = -1;
    return 0;
}


int tp3g_ig_feed(tp3g_ig *g, const tp3g_k7pc *pc, int npc, long row)
{
    int i;

    if (!g || g->fin || npc < 0 || (npc > 0 && !pc))
        return TP3G_GATE_INVALID;
    if (tp3g_k7s_feed(&g->k7, pc, npc) || tp3g_rs_feed(&g->rs, pc, npc))
        return TP3G_GATE_INVALID;
    g->rows = row + 1;
    g->fed_pieces += npc;
    if (g->k7_first_row < 0 && (g->k7.seen || g->k7.nep > 0))
        g->k7_first_row = row;
    for (i = 0; i < TP3G_REST_NP; i++)
        if (g->judge_first_row[i] < 0 && g->rs.p[i].nr > 0)
            g->judge_first_row[i] = row;
    return 0;
}

void tp3g_ig_peek(const tp3g_ig *g, int *k7, int judge[TP3G_REST_NP])
{
    int i;

    *k7 = (g->k7.seen || g->k7.nep > 0) ? (int)(g->k7.nep > 0 ? g->k7.nep : 1) : 0;
    for (i = 0; i < TP3G_REST_NP; i++)
        judge[i] = (int)g->rs.p[i].nr;
}

int tp3g_ig_finish(tp3g_ig *g, const tp3g_secres *r, tp3g_gterm *g_out)
{
    tp3g_gterm t;
    int k7 = 0, i;

    if (!g || !r || !g_out || g->fin || g->fed_pieces < 1)
        return TP3G_GATE_INVALID;
    if (tp3g_k7s_finish(&g->k7, &k7) || tp3g_rs_finish(&g->rs))
        return TP3G_GATE_INVALID;
    g->fin = 1;
    memset(&t, 0, sizeof(t));
    t.code = r->code;
    t.dead = r->dead;
    t.miss = (r->landing_miss == -1) ? 0 : r->landing_miss;
    t.admit_fail = r->st.admit_fail;
    t.interior = r->st.ninterior;
    t.k7 = k7;                                          /* ( Option C): K7 is counted and reported (t.k7), never a refusal in the normal build */
    for (i = 0; i < TP3G_REST_NP; i++)
        t.judge[i] = (int)g->rs.p[i].nr;                /* ( Part B): the rest counts are reported (t.judge), never a refusal in the normal build */
    t.reason = TP3G_GR_NONE;
    if (t.code)
        t.reason = TP3G_GR_CODE;
    else if (t.dead)
        t.reason = TP3G_GR_DEAD;
    else if (t.miss)
        t.reason = TP3G_GR_MISS;
    else if (t.admit_fail)
        t.reason = TP3G_GR_ADMIT;
    else if (t.interior)
        fprintf(TP3G_ERR, "tp3g_igate.c:%d INTERIOR_REST_END sid %#llx c %ld x %.17g v %.17g a %.17g s_end-x %.17g ninterior %d: reported, not refused\n", __LINE__, tp3g_rest_sid, r->st.ni_c, r->st.interior, r->st.ni_v, r->st.ni_a, r->st.ni_gap, r->st.ninterior);
    t.pass = (t.reason == TP3G_GR_NONE);
    *g_out = t;
    return 0;
}

/* the incremental gate in the absolute word domain. The same validation and the same envelope as tp3g_ig_init; the K7 term and the rest observer
 * start at the section's planned origin x0 (tp3g_k7s_init_x0, tp3g_rs_init_x0), so both compare the absolute stream with the absolute table in one coordinate. Nothing else changes. */
int tp3g_ig_init_x0(tp3g_ig *g, const tp3g_k7row *tab, int ntab, double x0)
{
    int rc = ig_init_core(g, tab, ntab);   /* the domain rule is below, per origin */
    const double pz = 0.0;
    if (rc)
        return rc;
    if (memcmp(&x0, &pz, sizeof x0) == 0) {
        if (memcmp(&tab[RR_IDX(0, TP3G_DENSE_MASK)].s0, &pz, sizeof x0) != 0)
            return TP3G_GATE_INVALID;   /* x0 = +0.0 with a table that does not start at +0.0 is a mixed domain: refused, never the old initializer */
        return 0;                       /* +0.0 with tab[0].s0 = +0.0: exactly tp3g_ig_init (k 0, every existing caller and test) */
    }
    if (!isfinite(x0) || !(x0 <= tab[RR_IDX(0, TP3G_DENSE_MASK)].s0 && x0 >= tab[RR_IDX(0, TP3G_DENSE_MASK)].s0))         /* the origin is the table's first s0, bit for bit (no -0.0 / +0.0 mix-up by the numeric test alone) */
        return TP3G_GATE_INVALID;
    if (memcmp(&x0, &tab[RR_IDX(0, TP3G_DENSE_MASK)].s0, sizeof x0) != 0)
        return TP3G_GATE_INVALID;
    if (tp3g_k7s_init_x0(&g->k7, tab, ntab, x0) || tp3g_rs_init_x0(&g->rs, x0, tab[RR_IDX(ntab - 1, TP3G_DENSE_MASK)].s1, &g->env))
        return TP3G_GATE_INVALID;
    return 0;
}

/* a suffix starts inside the ORIGINAL canonical table, not a
 * newly invented section/rest origin. Preserve the canonical exclusion
 * origin in the rest judge and seed both observers with the same state. */
int tp3g_ig_init_xva(tp3g_ig *g, const tp3g_k7row *tab, int ntab,
                     double x0, double v0, double a0)
{
    if (!g || !tab || ntab < 1 ||
        !(isfinite(x0) && isfinite(v0) && isfinite(a0) && v0 >= 0.0 &&
          tab[RR_IDX(0, TP3G_DENSE_MASK)].s0 <= x0 && x0 < tab[RR_IDX(ntab - 1, TP3G_DENSE_MASK)].s1))
        return TP3G_GATE_INVALID;
    if (ig_init_core(g, tab, ntab) ||
        tp3g_k7s_init_xva(&g->k7, tab, ntab, x0, v0, a0) ||
        tp3g_rs_init_x0(&g->rs, tab[RR_IDX(0, TP3G_DENSE_MASK)].s0, tab[RR_IDX(ntab - 1, TP3G_DENSE_MASK)].s1, &g->env))
        return TP3G_GATE_INVALID;
    g->rs.x = x0;
    g->rs.v = v0;
    g->rs.a = a0;
    return 0;
}
