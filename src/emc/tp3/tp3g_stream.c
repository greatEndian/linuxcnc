/* tp3g_stream.c: stage 2, S1.1b (see tp3g_stream.h). */
#include <math.h>
#include "tp3g_stream.h"
#include "tp3_hrule.h"                  /* the 2^-200 s piece floor */
unsigned long long tp3g_hfloor_refused; /* refusals at the floor, all producer files (one producer thread) */

void tp3g_kd_open(tp3g_kd *kd, const double *S1, int ns1, double x, double v, double a)
{
    int lo = 0, hi = ns1 - 1;

    while (lo < hi) {
        const int mid = lo + (hi - lo) / 2;

        if (S1[mid] + TP3G_CUR_EPS >= x)
            hi = mid;
        else
            lo = mid + 1;
    }
    /* a start at rest on the border of two rows goes on in the row behind it, as in the checker (tp3chk.c, the head of a job): only a step that arrives moves the cursor on */
    if (v == 0.0 && a == 0.0 && lo + 1 < ns1 && x >= S1[lo] - TP3G_CUR_EPS)
        lo++;
    kd->xd[0] = x;
    kd->xd[1] = v;
    kd->xd[2] = a;
    kd->ck = lo;
}

int tp3g_kd_step(tp3g_kd *kd, const double *S1, int ns1, const tp3g_pc *p, int n, tp3g_tok *out, tp3g_tok *scr, int cap)
{
    int e, k, m = tp3g_kd_split(&kd->sk, S1, ns1, kd->xd[0], kd->xd[1], kd->xd[2], p, n, out, scr, cap, &e);

    if (m < 0)
        return m;
    if (n > kd->n1_max_raw)                     /* D43 M:1101: max(n1_max_raw, len(pcs)) */
        kd->n1_max_raw = n;
    if (m > TP3G_CAP1) {                        /* D44 M:1102-1104 */
        kd->pub_cap1++;
        return TP3G_KD_NONE;
    }
    if (m > kd->n1_max)                         /* D45 M:1105-1106 */
        kd->n1_max = m;
    for (k = 0; k < m; k++) {                   /* D46 M:1107: xd = pev_list(xd, sp) */
        double x2, v2, a2;
        tp3_piece_eval(kd->xd[0], kd->xd[1], kd->xd[2], out[k].j, out[k].h, &x2, &v2, &a2);
        kd->xd[0] = x2;
        kd->xd[1] = v2;
        kd->xd[2] = a2;
        if (kd->ck + 1 < ns1 && x2 >= S1[kd->ck] - TP3G_CUR_EPS)    /* tp3chk.c walk_piece: one cell, never two */
            kd->ck++;
    }
    return m;
}

/* the row goes out as the cell split cuts it; no word of it is changed afterwards */
int tp3g_kd_row(tp3g_kd *kd, const double *S1, int ns1, double x, double v, double a, const tp3g_pc *p, int n, tp3g_tok *out,
                tp3g_tok *scr, int cap, int *ok, double w[3])
{
    int e, m = tp3g_kd_split(&kd->sk, S1, ns1, kd->xd[0], kd->xd[1], kd->xd[2], p, n, out, scr, cap, &e);

    if (m < 0)
        return m;
    if (n > kd->n2_max_raw)                     /* D47 M:1113 */
        kd->n2_max_raw = n;
    *ok = 0;
    w[0] = x;
    w[1] = v;
    w[2] = a;
    if (m > TP3G_CAP2) {                        /* D48 M:1114-1116 */
        kd->pub_cap2++;
        return m;
    }
    if (m > kd->n2_max)                         /* D49 M:1117-1118 */
        kd->n2_max = m;
    kd->xd_dx = tp3g_pymax(kd->xd_dx, fabs(kd->xd[0] - x));     /* D50 M:1119-1120 */
    kd->xd_dv = tp3g_pymax(kd->xd_dv, fabs(kd->xd[1] - v));
    kd->xd_da = tp3g_pymax(kd->xd_da, fabs(kd->xd[2] - a));
    kd->xd_rows++;
    if (fabs(kd->xd[0] - x) > TP3G_KD_MARG / 2.0)              /* D51 M:1121-1122 */
        kd->drift_over++;
    *ok = 1;                                    /* D52 M:1123-1125: KD_XD, the declared words */
    w[0] = kd->xd[0];
    w[1] = kd->xd[1];
    w[2] = kd->xd[2];
    return m;
}

int tp3g_ge_row(const tp3g_kd *kd, const double *S1, int ns1, const tp3g_tok *t, int m, tp3g_gebad *bad)
{
    double x = kd->xd[0], v = kd->xd[1], a = kd->xd[2], x2, v2, a2;
    long k = kd->ck;                                                /* the checker's cursor at xd */
    int i;

    if (ns1 < 1)
        return 0;
    for (i = 0; i < m; i++) {
        tp3_piece_eval(x, v, a, t[i].j, t[i].h, &x2, &v2, &a2);
        if (!(x2 <= S1[k] + TP3G_GE_EPS)) {
            if (bad)
                *bad = (tp3g_gebad){ i, k, S1[k], x2 };
            return 1;
        }
        if (x2 >= S1[k] - TP3G_GE_EPS && k + 1 < ns1)               /* one cell, never two */
            k++;
        x = x2;
        v = v2;
        a = a2;
    }
    return 0;
}

/* a finished stop list, piece by piece exactly as the checker
 * of record walks a stored stop (tp3chk.c @4102ffe863: walk_start :661-669 + win_start :600-612, walk_gates :671-678, walk_piece :681-714
 * with win_piece :630-659 and win_cross :615-628), byte-equal arithmetic: over :528-535 (CHK_TOL :70), CHK_EPS :77, CHK_VNEG :78,
 * win_w :557-560 + chk_sigma_slack tp3chk_eval.h:194-200, chk_eval :13-18, chk_vpeak :21-24, win_first :562-567, win_lim :569-574,
 * locate :733-738. NOT replicated (stated in the notes PROOF-MAP.md): (b) the kept-chunk junction slivers (win_junctions; the generator has
 * no chunk table) and walk_end / end_cert. The cursor cell is carried in the checker and here (tp3g_kd.ck), so the one walk below is the
 * checker's. */
#include "tp3chk_eval.h"                /* the checker's window width, crossing bracket and evaluator, one definition */
#define GE_CK_EPS CHK_EPS
#define GE_CK_VNEG (-1e-9)
#define GE_CK_TOL 1e-12

static int ge_ck_over(double val, double limv)
{
    return !(val <= limv * (1.0 + GE_CK_TOL));
}

static double ge_ck_slack(double s0, double s1)
{
    return chk_sigma_slack(s0, s1);
}

static double ge_ck_w(double se)
{
    return chk_win_w(se);
}

static void ge_ck_eval(double x, double v, double a, double j, double h, double *x2, double *v2, double *a2)
{
    chk_eval(x, v, a, j, h, x2, v2, a2);
}

static double ge_ck_vpeak(double v, double a, double j, double ts)
{
    return chk_vpeak(v, a, j, ts);
}

static int ge_ck_first(const tp3g_env *e, double target)
{
    int lo = TP3G_ROW_LO(e), hi = TP3G_ROW_HI(e) - 1, mid;

    while (lo < hi) { mid = lo + (hi - lo) / 2; if (e->s1[RR_IDX(mid, e->slot_mask)] >= target) hi = mid; else lo = mid + 1; }
    return lo;
}

static void ge_ck_lim(const tp3g_env *e, int q, double *V, double *A, double *J)
{
    *V = e->V[RR_IDX(q, e->slot_mask)] < e->V[RR_IDX(q + 1, e->slot_mask)] ? e->V[RR_IDX(q, e->slot_mask)] : e->V[RR_IDX(q + 1, e->slot_mask)];
    *A = e->A[RR_IDX(q, e->slot_mask)] < e->A[RR_IDX(q + 1, e->slot_mask)] ? e->A[RR_IDX(q, e->slot_mask)] : e->A[RR_IDX(q + 1, e->slot_mask)];
    *J = e->J[RR_IDX(q, e->slot_mask)] < e->J[RR_IDX(q + 1, e->slot_mask)] ? e->J[RR_IDX(q, e->slot_mask)] : e->J[RR_IDX(q + 1, e->slot_mask)];
}

/* win_start: 1 = refused (CG_WIN) */
static int ge_ck_win_start(const tp3g_env *e, double x, double v, double a)
{
    double wb;
    int q, r = 0;

    if (TP3G_ROW_CNT(e) < 2 || !isfinite(x))
        return 0;
    wb = GE_CK_EPS + ge_ck_slack(x - 2.0, x + 2.0);
    for (q = ge_ck_first(e, x - wb); q + 1 < TP3G_ROW_HI(e) && e->s1[RR_IDX(q, e->slot_mask)] <= x + wb; q++) {
        double se = e->s1[RR_IDX(q, e->slot_mask)], Vm, Am, Jm;
        if (fabs(x - se) > ge_ck_w(se)) continue;
        ge_ck_lim(e, q, &Vm, &Am, &Jm);
        if (ge_ck_over(v, Vm) || ge_ck_over(fabs(a), Am)) r = 1;
    }
    return r;
}

static int ge_ck_cross(double x, double v, double a, double j, double h, double xe, double Vm, double Am)
{
    double lo, hi, xt, vt, at;
    int r = 0;

    chk_cross_bracket(x, v, a, j, h, xe, &lo, &hi);
    ge_ck_eval(x, v, a, j, lo, &xt, &vt, &at);
    if (ge_ck_over(vt, Vm) || ge_ck_over(fabs(at), Am)) r = 1;
    ge_ck_eval(x, v, a, j, hi, &xt, &vt, &at);
    if (ge_ck_over(vt, Vm) || ge_ck_over(fabs(at), Am)) r = 1;
    return r;
}

/* win_piece without (b): 1 = refused (CG_WIN) */
static int ge_ck_win_piece(const tp3g_env *e, double x, double v, double a, double j, double h, double x2, double v2, double a2)
{
    double xl = x < x2 ? x : x2, xh = x < x2 ? x2 : x, wb;
    int q, r = 0;

    if (TP3G_ROW_CNT(e) < 2 || !(isfinite(x2) && isfinite(x)))
        return 0;
    wb = GE_CK_EPS + ge_ck_slack(xl - 2.0, xh + 2.0);
    for (q = ge_ck_first(e, xl - wb); q + 1 < TP3G_ROW_HI(e) && e->s1[RR_IDX(q, e->slot_mask)] <= xh + wb; q++) {
        double se = e->s1[RR_IDX(q, e->slot_mask)], we = ge_ck_w(se), Vm, Am, Jm;
        ge_ck_lim(e, q, &Vm, &Am, &Jm);
        if (fabs(x2 - se) <= we && (ge_ck_over(v2, Vm) || ge_ck_over(fabs(a2), Am))) r = 1;
        if (xh >= se - we && xl <= se + we) {
            if (ge_ck_over(fabs(j), Jm)) r = 1;
            if (j != 0.0) {
                double ts = -a / j;
                if (0.0 < ts && ts < h) {
                    double xp, vp, ap;
                    ge_ck_eval(x, v, a, j, ts, &xp, &vp, &ap);
                    if (fabs(xp - se) <= we && ge_ck_over(ge_ck_vpeak(v, a, j, ts), Vm)) r = 1;
                }
            }
        }
        if (x < se && se <= x2 && ge_ck_cross(x, v, a, j, h, se, Vm, Am)) r = 1;
    }
    return r;
}

/* the stop walk from (x, v, a) with cursor k: 0 = every gate passed, else a gate id (1 ST, 2 GH, 3 GJ, 4 WIN, 5 GV, 6 GA, 7 GP, 8 GN, 9 GE,
 * 10 GB, 11 DUST) with *bad = the piece (-1 = the start state) */
static int ge_ck_walk(const tp3g_env *e, const tp3g_tok *t, int m, double x, double v, double a, int k, int *bad)
{
    int i;

    *bad = -1;
    if (ge_ck_win_start(e, x, v, a))
        return 4;
    if (ge_ck_over(v, e->V[RR_IDX(k, e->slot_mask)]) || ge_ck_over(fabs(a), e->A[RR_IDX(k, e->slot_mask)]) || !(v >= GE_CK_VNEG) || !(e->s0[RR_IDX(k, e->slot_mask)] - GE_CK_EPS <= x && x <= e->s1[RR_IDX(k, e->slot_mask)] + GE_CK_EPS))
        return 1;
    for (i = 0; i < m; i++) {
        double j = t[i].j, h = t[i].h, x2, v2, a2;
        *bad = i;
        if (!tp3_h_valid(h)) {                                           /* gate ids as before (11 dust, 2) */
            tp3g_hfloor_refused++;
            return i < m - 1 && h < TP3G_H_MIN ? 11 : 2;
        }
        if (ge_ck_over(fabs(j), e->J[k])) return 3;
        ge_ck_eval(x, v, a, j, h, &x2, &v2, &a2);
        if (ge_ck_win_piece(e, x, v, a, j, h, x2, v2, a2)) return 4;
        if (ge_ck_over(v2, e->V[RR_IDX(k, e->slot_mask)])) return 5;
        if (ge_ck_over(fabs(a2), e->A[RR_IDX(k, e->slot_mask)])) return 6;
        if (j != 0.0) {
            double ts = -a / j;
            if (0.0 < ts && ts < h) {
                double vp = ge_ck_vpeak(v, a, j, ts);
                if (ge_ck_over(vp, e->V[RR_IDX(k, e->slot_mask)]) || !(vp >= GE_CK_VNEG)) return 7;
            }
        }
        if (!(v2 >= GE_CK_VNEG)) return 8;
        if (!(x2 <= e->s1[RR_IDX(k, e->slot_mask)] + GE_CK_EPS)) return 9;
        if (x2 >= e->s1[RR_IDX(k, e->slot_mask)] - GE_CK_EPS && k + 1 < TP3G_ROW_HI(e)) {
            if (ge_ck_over(v2, e->V[RR_IDX(k + 1, e->slot_mask)]) || ge_ck_over(fabs(a2), e->A[RR_IDX(k + 1, e->slot_mask)])) return 10;
            k++;
        }
        x = x2; v = v2; a = a2;
    }
    return 0;
}

/* a finished list from its own start state st in cell ck, read only (no word is changed): 0 or the gate id */
int tp3g_ge_check(const tp3g_env *e, long ck, const double st[3], const tp3g_tok *t, int m)
{
    int g, bad = 0;
    const unsigned long long hf = tp3g_hfloor_refused;              /* a proof walk counts nothing */

    if (!e || e->n < 1)
        return 1;
    g = ge_ck_walk(e, t, m, st[0], st[1], st[2], (int)ck, &bad);
    tp3g_hfloor_refused = hf;
    return g;
}
