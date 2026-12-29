/* tp3g_stream7.c: , chunk S1.4b (see tp3g_stream7.h). */
#include <math.h>
#include <stdio.h>
#include "tp3g_stream7.h"
#include "tp3g_msg.h"
#include "tp3_hrule.h"                  /* the 2^-200 s piece floor */
extern unsigned long long tp3g_hfloor_refused;   /* tp3g_stream.c */
#include <stdlib.h>                     /* Lever 1: getenv for TP3G_DIAG_TAILCHK (above the #line, no tag moves) */
static int s7_land_zone(const tp3g_tab *t, double xr);
#include <string.h>
void (*tp3g_s7_pump)(void) = NULL;      unsigned long long tp3g_rest_sid;
/* Stage 1: the name tables, the heavy-row ring, the flat vector and the clock calibration. Read-only diagnostics: nothing here is read by a decision of the generator. */
#include <time.h>
const char *const tp3g_s1_kname[S1_K_N] = { "other", "blk_tail", "blk_first", "blk_halved", "pp", "tgt", "bis", "latch", "land", "plat", "rmacc" };
const char *const tp3g_s1_wname[S1_W_N] = { "commit_blk", "commit_row" };
const char *const tp3g_s1_bname[S1_B_N] = { "ok", "no_builder", "finish", "gate_T0", "cap2_nsplit", "pubchk_dust", "pubchk_gepre", "pubchk_cap1", "cap_n", "rho",
                                            "tick_max", "k7_would", "unbinned" };
const char *const tp3g_s1_hname[S1_H_N] = { "stored_stop_unprovable", "cut_block_end", "cut_trigger", "axis_lim_V", "axis_lim_A", "axis_lim_J", "axis_lim_vneg",
                                            "axis_lim_cap1", "kd_dry", "comp_stop", "gepre", "fit_admit", "nominal", "window_gate", "other" };
const char *const tp3g_s1_cname[S1_C_N] = { "trigger", "gate_V", "gate_A", "gate_J", "gate_vneg", "gate_cap1", "maxsteps" };
long tp3g_s1_hrow_n, tp3g_s1_hrow_seen, tp3g_s1_hrow_dropped;
tp3g_s1_hrow tp3g_s1_hrow_ring[S1_HROW_MAX];
static long long s1_now(void)
{
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000000000LL + (long long)ts.tv_nsec;
}
void tp3g_s1_clk_cal(int pairs, long long *pair_ns_min, long long *pair_ns_mean)
{
    long long mn = -1, sum = 0;
    int i;

    for (i = 0; i < pairs; i++) {
        long long t0 = s1_now(), t1 = s1_now();

        if (mn < 0 || t1 - t0 < mn)
            mn = t1 - t0;
        sum += t1 - t0;
    }
    *pair_ns_min = mn < 0 ? 0 : mn;
    *pair_ns_mean = pairs > 0 ? sum / pairs : 0;
}
void tp3g_s1_flat(const tp3g_s7res *r, long *v)
{
    const tp3g_s1d *d = &r->s1;
    int n = 0, i, j;

    v[n++] = r->steps;
    for (i = 0; i < 2; i++)
        for (j = 0; j < S1_H_N; j++)
            v[n++] = d->hb_why[i][j];
    for (i = 0; i < 2; i++)
        for (j = 0; j < S1_B_N; j++)
            v[n++] = d->hb_ss[i][j];
    for (i = 0; i < S1_K_N; i++)
        v[n++] = d->call_n[i];
    for (i = 0; i < S1_K_N; i++)
        v[n++] = (long)d->call_ns[i];
    for (i = 0; i < S1_K_N; i++)
        v[n++] = d->gate_refused_before_run[i];
    for (i = 0; i < S1_HIST; i++)
        v[n++] = d->row_hist[i];
    for (i = 0; i < S1_C_N; i++)
        v[n++] = d->cut_why[i];
    for (i = 0; i < S1_W_N; i++)
        v[n++] = d->work_n[i];
    for (i = 0; i < S1_W_N; i++)
        v[n++] = (long)d->work_ns[i];
    v[n++] = d->row_calls_max;                                      /* the last entry of the per-batch part (S1_NVB): a running maximum */
    for (i = 0; i < S1_K_N; i++)
        v[n++] = (long)d->call_max_ns[i];                           /* from here the run-only part: call_max_ns is a running maximum */
    for (i = 0; i < S1_K_N; i++)
        for (j = 0; j < S1_B_N; j++)
            v[n++] = d->ref_n[i][j];
    v[n++] = d->heads;
    v[n++] = d->win_stop;                                           /* n == S1_NVX here */
    for (i = 0; i < S1_SS_N; i++)
        v[n++] = (long)d->ss_ns[i];
    v[n++] = d->ss_skip;
    for (i = 0; i < TP3G_SK_N; i++)
        v[n++] = d->rho_kind[i];
    for (i = 0; i < TP3G_SK_N; i++)
        v[n++] = d->kd_rho_kind[i];
    v[n++] = d->nobld_seen;
    v[n++] = d->nobld_kept;                                         /* n == S1_NV */
}
/* ( 3.1 / 3.2(d)): the names of the new lists and the formatters. Read-only diagnostics, as above; no snprintf. */
_Static_assert(sizeof(((tp3g_stopset *)0)->s1_ns) == S1_SS_N * sizeof(long long), "the stage count of tp3g_stopset.s1_ns");
static const char *const s1_ssname[S1_SS_N] = { "builders", "coalesce", "finish", "gate_t0", "pass2", "raw_rerun" };
static const char *const s1_skname[TP3G_SK_N] = { "cap2", "cap2s", "cap1t", "capN", "?", "dust",
#ifdef TP3G_GE_PRECHECK
                                                  "gepre",
#endif
};
static void s1_px_names(FILE *fp, const char *const *nm, int n)
{
    int i;

    for (i = 0; i < n; i++)
        fprintf(fp, "%s%s", i ? "," : "", nm[i]);
}
void tp3g_s1_print_names(FILE *fp)                                  /* one whole _NAMES line: the two new name lists */
{
    flockfile(fp);
    fputs("tp3_prod: TP3_NAMES ss_stage ", fp);
    s1_px_names(fp, s1_ssname, S1_SS_N);
    fputs(" skn ", fp);
    s1_px_names(fp, s1_skname, TP3G_SK_N);
    fputc('\n', fp);
    fflush(fp);
    funlockfile(fp);
}
static void s1_px_line(FILE *fp, const char *name, const long *v, int n)    /* one whole _SUM line */
{
    int i;

    flockfile(fp);
    fprintf(fp, "tp3_prod: TP3_SUM %s ", name);
    for (i = 0; i < n; i++)
        fprintf(fp, "%s%ld", i ? "," : "", v[i]);
    fputc('\n', fp);
    fflush(fp);
    funlockfile(fp);
}
void tp3g_s1_print_ext(FILE *fp, const long *tot)
{
    const long *v = tot + S1_NVX;   /* the order of tp3g_s1_flat */

    s1_px_line(fp, "ss_stage_ns", v, S1_SS_N);
    s1_px_line(fp, "ss_skip", v + S1_SS_N, 1);
    s1_px_line(fp, "rho_kind", v + S1_SS_N + 1, TP3G_SK_N);
    s1_px_line(fp, "kd_rho_kind", v + S1_SS_N + 1 + TP3G_SK_N, TP3G_SK_N);
    s1_px_line(fp, "nobld", v + S1_SS_N + 1 + 2 * TP3G_SK_N, 2);
}
#define W10T_TICK(c, in)
#define W10T_END(in, r)
#define W10T_FIN(in, r, rc)
#define W10T_MODE(m)
#define W10T_PB()
#define W10T_PE(s)

#define PO_DUMP(c, t, m) ((void)0)

static const char *const K7[TP3G_K7_N] = { "H9", "CS", "C4", "C5", "tail", "rest" };
static const char *const R7[TP3G_R_N] = { "target", "bisect", "ah", "latch", "final", "tail", "plat", "land" };

const char *tp3g_s7_kind(int k) { return (k >= 0 && k < TP3G_K7_N) ? K7[k] : "?"; }

/*  (M4 family (a), I-28 and; rounds ): two caps may not change under a release that is already running.
 * s7_cruise_vt: the target law caps a swept cell at V - J T^2 / 2 (tp3g_arme_Tl) while the ceiling hands out the cell's own V until that cell is swept,
 * so the target fell in the middle of the release. A target that IS a cell's V (bit equal), within the ceiling's own look-ahead, is lowered from the first
 * step to V - S7_CRUISE_M J T^2 / 2. It only lowers vt; a value that is not positive is not taken.
 * S7_CRUISE_M is MEASURED, not derived: on the 347 chips section tables 1.7, 1.75, 1.8 and 1.9 give no K7 episode, 1.6 and below leave one (job017) and
 * 2.0 adds two at other sites. Any change of this value, of the law or of the tables needs that replay again.
 * s7_release_j: the law sizes a release with the J of the swept cells. When a low-J cell is left behind, J rises and the law braked again (a new -J / +J
 * pair). While the state still lands exactly on vt with the previous cell's lower J (within S7_REL_DV), that J is kept. It only ever lowers J. */
#define S7_CRUISE_M 1.8                                             /* working value, chosen by trial, clean band 1.7-1.9 */
#define S7_REL_DV 1e-5                                              /* mm/s: "the state is on the release path that the previous cell's J gives" */
static double s7_cruise_vt(const tp3g_tab *t, double x, double vt)
{
    int j = tp3g_row_above(t->s0, t->tail_row, t->head_row, x - TP3G_CLOSED_EPS, t->slot_mask) - 1;
    double res = vt;

    for (j = j > TP3G_ROW_LO(t) ? j : TP3G_ROW_LO(t); j < TP3G_ROW_HI(t) && t->s0[RR_IDX(j, t->slot_mask)] - x <= TP3G_CEIL_HLOOK; j++) {
        double w = t->V[RR_IDX(j, t->slot_mask)] - S7_CRUISE_M * t->J[RR_IDX(j, t->slot_mask)] * TP3G_T * TP3G_T / 2.0;

        if (vt == t->V[RR_IDX(j, t->slot_mask)] && w < res && w > 0.0)
            res = w;
    }
    return res;
}

static double s7_release_j(const tp3g_tab *t, double x, double v, double a, double vt, double J)
{
    int i = tp3g_row_above(t->s0, t->tail_row, t->head_row, x - TP3G_CLOSED_EPS, t->slot_mask) - 1;

    if (i == TP3G_ROW_LO(t) && t->released && a < 0.0 && v > vt) tp3g_ring_refuse(__FILE__, __LINE__, "s7_release_j row i - 1", (double)i - 1.0);
    if (a < 0.0 && v > vt && i > TP3G_ROW_LO(t) && t->J[RR_IDX(i - 1, t->slot_mask)] < J && fabs(v - a * a / (2.0 * t->J[RR_IDX(i - 1, t->slot_mask)]) - vt) <= S7_REL_DV)
        return t->J[RR_IDX(i - 1, t->slot_mask)];
    return J;
}
int tp3g_target(const tp3g_s7in *in, long c, double x, double v, double *vt)
{
    double vt0 = in->feed;                                          /* M:1082: vt0 = vstar(c) */
    int rc = 0;

    (void)c;
    if (in->row_target) {
        int lo = TP3G_ROW_LO(in->env), hi = in->ns1 - 1;
        tp3g_ring_guard(__FILE__, __LINE__, in->env->s0, x);
        while (lo < hi) {
            int mid = lo + (hi - lo) / 2;
            if (in->S1[RR_IDX(mid, in->env->slot_mask)] <= x) lo = mid + 1;
            else hi = mid;
        }
        vt0 = in->row_target[RR_IDX(lo, in->env->slot_mask)];
    }
    if (!in->ceil)
        *vt = vt0;                                                  /* M:1083: ceil is None (SMOOTH_ON off) */
    else
        rc = tp3g_ceil_target(in->ceil, vt0, x, v, vt);             /* M:1083: ceil.target(vt0, x, v) (S1.5a) */
    if (!rc)
        *vt = s7_cruise_vt(in->tab, x, *vt);
    return rc;
}

/* the target law on a moving suffix, where the checker holds the
 * command cap exactly. The law lands on its target in two 1 ms steps and
 * can pass it by up to about 0.075 J T^2 on either side. It keeps a speed
 * limit V by aiming at Vcap = V - J T^2 / 2 (tp3g_arme_Tl). Above
 * the target it may turn the acceleration positive while the speed is
 * still above it, which the checker's decreasing cap phase refuses. Below
 * it, a step or a stored stop braking at once can pass an exact cap by
 * the overshoot or by binary64 rounding. So, on a moving suffix only, the
 * law treats vt - S7_CAP_DV as its speed limit at or below vt and on the
 * step that lands from above, and a step that starts above vt never ends
 * with a above -S7_CAP_DA. The decreasing phase before that landing step
 * keeps the unchanged law. */
#define S7_CAP_DV 0x1p-30                                           /* mm/s: binary64 margin below the cap */
#define S7_CAP_DA 0x1p-30                                           /* mm/s^2 */
static double s7_target_law(const tp3g_s7in *in, double x, double v, double a, double vt, const double lim[3], int cv)
{
    const double lj[3] = { s7_release_j(in->tab, x, v, a, vt, lim[0]), lim[1], lim[2] };

    lim = lj;
    /* cv: the curve judges the step (its end and its speed peak, in every row it touches), so the law may aim at the speed limit itself: its own distance J T^2 / 2 is given back */
    const double up = cv ? lim[0] * TP3G_T * TP3G_T / 2.0 : 0.0;
    double law = tp3g_arme_Tl(in->tab, x, v, a, vt, lim[0], lim[1], lim[2] + up, TP3G_T), ap = law, vc = vt - S7_CAP_DV, ss[4];

    if (!(in->v0 > 0.0) || !(vc - lim[0] * TP3G_T * TP3G_T > 0.0) || !(v > 0.0))
        return law;
    tp3g_step_state(x, v, a, law, ss);
    if ((v <= vt || ss[1] <= vt + S7_CAP_DV) && vc < lim[2])
        ap = tp3g_arme_Tl(in->tab, x, v, a, vt, lim[0], lim[1], vc + up, TP3G_T);
    if (v > vt && a <= 0.0 && ap > -S7_CAP_DA &&
        a - lim[0] * TP3G_T <= -S7_CAP_DA && lim[1] >= S7_CAP_DA)  /* the jerk and acceleration bounds hold at -S7_CAP_DA */
        ap = -S7_CAP_DA;
    if (ap != law) {                                                /* the law keeps its own J and A bounds with the lower V */
        tp3g_step_state(x, v, a, ap, ss);
        if (!(ss[1] > 0.0))
            return law;
    }
    return ap;
}

/* the loop's state (M's closure variables) */
typedef struct {
    const tp3g_s7in *in;
    tp3g_s7ws *w;
    const tp3g_sink *sk;
    tp3g_s7res *r;
    double x, v, a;
    long c;
    int latch, nb;
    tp3g_s7rec *cur;
    const tp3g_kd *kdp;            /* the published chain at the state the stop set judges (s7_run), NULL = check off */
    int blk_backoff;               /* this block try backs off its halvings (s7_blk_try: the row steps down a stored-stop tail) */  int ts_ref;  /* this row's full first block try: -1 none, 0 no stop-set call, 1 accepted, 2 ordinary refusal */  long pc_runs, pc_off;  /* stop-set runs of this stream / of them without the published chain (pubchk off) */
    long long s1_t0, s1_cb_t0, s1_w_t0, s1_row_ns;                 /* Stage 1 (read-only): written only by the S1_ macros below, read by nothing that decides */
    int s1_kind, s1_site, s1_gate, s1_lastbin, s1_cut, s1_in_cb, s1_wdepth, s1_open, s1_nrow, s1_nrec, s1_ovfl, s1_trig, s1_hlatch, s1_hck, s1_pkind;
    long s1_hc, s1_hnt, s1_pnt;
    double s1_hx, s1_hv, s1_ha, s1_hleft, s1_lim[3], s1_hdist;
    const char *s1_pub;
    tp3g_s1_hcall s1_rec[S1_HCALLS];
    double rcl_vsum, kdp_vsum;     /* rounding scale of the published chain since its last exact rest: sum of |v| + |a h| + |j h^2 / 2|; kdp_vsum = the same after the pending steps of *kdp */
    int rcl_n, rcl_ndry;           /* _REST_FIT lines printed (publication sites / dry-run admit) */
    int base;                      /* 2 C3: rows released so far: window row + base = logical row */
    double p19_ch[3];              /* the checker's chain state, the state tp3chk.c's walk of the next entry starts its stop from: the head's declared state, then chk_eval over every published step word; valid once p19_hd is set */
    int p19_hd;                    /* the head branch (the first of the section) has been written; before that the declared state is the seed */
    /* the held run (tp3g_s7ws sa_step / sa_tok). sa_src = the record of the run's first row, pinned in its slot; sa_A / sa_J = the minima of the first remainder */
    int sa_n, sa_ntok, sa_ncell, sa_refused, sa_drop;
    int sa_done, sa_latch0;                         /* held steps committed by the running close; the latch at the run start */
    char sa_dead_why[400];
    const tp3g_s7rec *sa_src;
    double sa_A, sa_J, sa_x0[3], sa_vsum0, sa_p19_0[3];
    long sa_c0, sa_rsteps0, sa_bytes0, sa_lstep0;
    tp3g_kd sa_kd0, sa_kacc;                        /* sa_kacc: the KD counts of the committed branches of the running close */
    tp3g_kd sa_bkd[TP3G_SA_DEPTH];                  /* the counts that go with w->sa_btok */
    tp3g_curve_rows cvr;                            /* the curve's row view of this run */
    int cv_on;                                      /* 1: the curve drives (updated at the run's start) */
    tp3g_axis *ax;                                  /* LIMITS AXIS BY AXIS: the pairs of this job; NULL = an ordinary job, or left by s7_axis_leave */
    long cv_c;                                      /* cv_car belongs to the state after row cv_c */
    tp3g_curve_carried cv_car; int rl_on;           /* 1 = after a moving start or a row of the stored stop, until the curve's next own step: s7_rl_step gives the joining step where the curve has none */
} s7;
#define S7_CV_COUNT(S, k) ((void)0)
/*  (Order S step S-B2): one 1 ms step the stored curve proposes from a state. kind 1 = one constant-jerk piece to the end acceleration ap (s7_cand's
 * words); kind 2 = the curve's own way (n phase pieces). car = the curve's carried words for the end state */
#define S7_CV_PC 10
#define S7_CV_IT 10                   /* bisections of a refused fastest step (the reference drive, c9_drive.c) */
/* law = the law's own step was admitted at once; slow = it was not, and what binds is a place BEFORE the section end: the ramp ends there, or an acceleration is still being released for a row
 * ahead; last = what binds is the ramp to the section end itself (the exact landing's part) */
typedef struct { int kind, n, c0, slow, last, join, law; double ap, e[3]; tp3g_pc p[S7_CV_PC]; tp3g_curve_carried car; } s7_cv;   /* join = a release-lookahead step, not one the curve admits */
/* Stage 1: the helpers of the S1_ macros. Each is a store, an increment, a sum or a clock read; none returns a value a decision uses. */
static int s1_role_kind(int role)
{
    switch (role) {
    case TP3G_R_TARGET:
        return S1_K_TGT;
    case TP3G_R_BISECT:
        return S1_K_BIS;
    case TP3G_R_LATCH:
        return S1_K_LATCH;
    case TP3G_R_LAND:
        return S1_K_LAND;
    default:
        return S1_K_OTHER;
    }
}
static int s1_gate_code(const tp3g_sgres *g)                        /* the failed check of s7_gate: 1 V, 2 A, 3 J, 4 vneg, 5 cap1, 0 = not refused */
{
    if (!g->bad)
        return 0;
    return g->cap1 ? 5 : g->ct.oV ? 1 : g->ct.oA ? 2 : g->ct.oJ ? 3 : 4;
}
static void s1_t0_mark(s7 *S)                                        /* before the stop-set call: its stage times start at 0 */
{
    int i;

    for (i = 0; i < S1_SS_N; i++)
        S->in->ss->s1_ns[i] = 0;
    S->s1_t0 = s1_now();
}
static void s1_t1(s7 *S, int rc, int okv)                           /* after one s7_run stop-set call: count, time, outcome bin, per-row record */
{
    tp3g_s1d *d = &S->r->s1;
    long long dt = s1_now() - S->s1_t0;
    int k = S->s1_kind, b = S1_B_OK, i;

    if (k < 0 || k >= S1_K_N)
        k = S1_K_OTHER;
    if (rc)
        b = S->w->sr.inv == TP3G_SI_TMAX ? S1_B_TICK_MAX : S1_B_UNBINNED;
    else if (!okv) {
        b = S->in->ss->s1_refbin;
        if (b <= S1_B_OK || b >= S1_B_N)
            b = S1_B_UNBINNED;
    }
    d->call_n[k]++;
    d->call_ns[k] += dt;
    if (dt > d->call_max_ns[k])
        d->call_max_ns[k] = dt;
    d->ref_n[k][b]++;
    for (i = 0; i < S1_SS_N; i++)                                    /* the stage times of this call */
        d->ss_ns[i] += S->in->ss->s1_ns[i];
    S->s1_lastbin = b;
    S->s1_row_ns += dt;
    if (S->s1_nrow < S1_HCALLS) {
        tp3g_s1_hcall *h = &S->s1_rec[S->s1_nrow];

        h->line = S->s1_site;
        h->kind = k;
        h->ok = b == S1_B_OK;
        h->bin = b;
        h->ns = dt;
        S->s1_nrec = S->s1_nrow + 1;
    } else
        S->s1_ovfl = 1;
    S->s1_nrow++;
}
static void s1_hb(s7 *S, int which, int bin)                        /* which: 0 s7_block, 1 s7_pblock */
{
    S->r->s1.hb_why[which][bin]++;
}
static void s1_hb_main(s7 *S, int which, int m)                     /* the site "mm < 2 || !ok": m = the steps planned */
{
    tp3g_s1d *d = &S->r->s1;
    int bin;

    if (m >= 2) {
        bin = S1_H_STORED_STOP_UNPROVABLE;
        d->hb_ss[which][S->s1_lastbin]++;
    } else if (S->s1_cut == 1)
        bin = S1_H_CUT_TRIGGER;
    else if (S->s1_cut == 2)
        bin = S1_H_AXIS_V + (S->s1_gate >= 1 && S->s1_gate <= 5 ? S->s1_gate - 1 : 3);
    else
        bin = S1_H_CUT_BLOCK_END;
    d->hb_why[which][bin]++;
}
static void s1_cut_add(s7 *S, int why)                              /* why: an S1_C_ index; s1_cut 1 trigger, 2 gate, 3 maxsteps */
{
    S->r->s1.cut_why[why]++;
    S->s1_cut = why == S1_C_TRIGGER ? 1 : why == S1_C_MAXSTEPS ? 3 : 2;
}
static void s1_cut_gate(s7 *S)
{
    s1_cut_add(S, S1_C_GATE_V + (S->s1_gate >= 1 && S->s1_gate <= 5 ? S->s1_gate - 1 : 3));
}
static void s1_blk_end(s7 *S, int short_run)                       /* after the planning loop of s7_block: a loop that ended before its period without a cut ended at maxsteps */
{
    if (short_run && !S->s1_cut)
        s1_cut_add(S, S1_C_MAXSTEPS);
}
static void s1_cb_begin(s7 *S)
{
    S->s1_in_cb = 1;
    S->s1_cb_t0 = s1_now();
}
static void s1_cb_end(s7 *S)
{
    if (!S->s1_in_cb)
        return;
    S->s1_in_cb = 0;
    S->r->s1.work_n[S1_W_COMMIT_BLK]++;
    S->r->s1.work_ns[S1_W_COMMIT_BLK] += s1_now() - S->s1_cb_t0;
}
static int s1_w_begin(s7 *S)                                        /* commit_row work outside a block commit; 1 = this call times it */
{
    if (S->s1_in_cb || S->s1_wdepth)
        return 0;
    S->s1_wdepth = 1;
    S->s1_w_t0 = s1_now();
    return 1;
}
static void s1_w_end(s7 *S, int on)
{
    if (!on)
        return;
    S->s1_wdepth = 0;
    S->r->s1.work_n[S1_W_COMMIT_ROW]++;
    S->r->s1.work_ns[S1_W_COMMIT_ROW] += s1_now() - S->s1_w_t0;
}
static void s1_lim_set(s7 *S, const double *l)
{
    S->s1_lim[0] = l[0];
    S->s1_lim[1] = l[1];
    S->s1_lim[2] = l[2];
}
static void s1_row_close(s7 *S)                                     /* closes the open head row: histogram, maximum and the heavy-row ring */
{
    tp3g_s1d *d = &S->r->s1;
    long n = S->s1_nrow;
    int b, k;

    if (!S->s1_open)
        return;
    S->s1_open = 0;
    b = n < (long)(S1_HIST - 1) ? (int)n : S1_HIST - 1;
    d->row_hist[b]++;
    if (n > d->row_calls_max)
        d->row_calls_max = n;
    if (n >= 4 || S->s1_row_ns >= 2000000LL) {
        tp3g_s1_hrow *h = NULL;

        tp3g_s1_hrow_seen++;
        if (tp3g_s1_hrow_n < S1_HROW_MAX)
            h = &tp3g_s1_hrow_ring[tp3g_s1_hrow_n++];
        else {                                                      /* 3.2(c): the window's heaviest S1_HROW_MAX rows are kept */
            int m = 0;

            for (k = 1; k < S1_HROW_MAX; k++)
                if (tp3g_s1_hrow_ring[k].row_ns < tp3g_s1_hrow_ring[m].row_ns)
                    m = k;
            tp3g_s1_hrow_dropped++;                                 /* the new row is rejected or the smallest one is evicted: printed = seen - dropped */
            if (S->s1_row_ns > tp3g_s1_hrow_ring[m].row_ns)
                h = &tp3g_s1_hrow_ring[m];
        }
        if (h) {
            h->seq = tp3g_s1_hrow_seen;
            h->c = S->s1_hc;
            h->x = S->s1_hx;
            h->v = S->s1_hv;
            h->a = S->s1_ha;
            h->lim[0] = S->s1_lim[0];
            h->lim[1] = S->s1_lim[1];
            h->lim[2] = S->s1_lim[2];
            h->left = S->s1_hleft;
            h->cell_len = 0.0;                                      /* not computed: no extra search is made for a diagnostic */
            h->trig = S->s1_trig;
            h->latch = S->s1_hlatch;
            h->ck_kind = S->s1_hck;
            h->nt = S->s1_hnt;
            h->dist = S->s1_hdist;
            h->ncalls = (int)n;
            h->nrec = S->s1_nrec;
            h->ovfl = S->s1_ovfl;
            h->row_ns = S->s1_row_ns;
            h->dead = S->r->dead != 0;
            h->pub = S->s1_pub;
            h->pkind = S->s1_pkind;
            h->pnt = S->s1_pnt;
            h->sid = 0ull;
            for (k = 0; k < S->s1_nrec; k++)
                h->call[k] = S->s1_rec[k];
        }
    }
}
static void s1_head(s7 *S, const tp3g_s7in *in)                     /* the head of one main-loop iteration: closes the previous row, opens this one */
{
    s1_row_close(S);
    S->r->s1.heads++;
    S->s1_open = 1;
    S->s1_nrow = 0;
    S->s1_nrec = 0;
    S->s1_ovfl = 0;
    S->s1_row_ns = 0;
    S->s1_hc = S->c;
    S->s1_hx = S->x;
    S->s1_hv = S->v;
    S->s1_ha = S->a;
    S->s1_lim[0] = S->s1_lim[1] = S->s1_lim[2] = 0.0;               /* the cell limits are stored where the loop computes them (S1_LIM), else 0 */
    S->s1_trig = 0;
    S->s1_hleft = in->tab->s1end - S->x;
    S->s1_hlatch = S->latch;
    S->s1_hck = S->cur ? S->cur->kind : -1;
    S->s1_hnt = S->cur ? S->cur->nt : 0;
    S->s1_hdist = S->cur ? S->cur->dist : 0.0;
    S->s1_pub = NULL;
    S->s1_pkind = -1;
    S->s1_pnt = 0;
}
static void s1_tail(s7 *S)                                           /* the stream's end: close the last head row */
{
    s1_row_close(S);
}
#define S1_T0(S) s1_t0_mark(S)
#define S1_T1(S, rc, okv) s1_t1((S), (rc), (okv))
#define S1_KS(S, k) ((S)->s1_kind = (k), (S)->s1_site = __LINE__)
#define S1_KROLE(S, role) S1_KS((S), s1_role_kind(role))
#define S1_GATE(S, g) ((S)->s1_gate = s1_gate_code(g))
#define S1_GREF(S, role) ((S)->r->s1.gate_refused_before_run[s1_role_kind(role)]++)
#define S1_HB(S, which, bin) s1_hb((S), (which), (bin))
#define S1_HBM(S, which, m) s1_hb_main((S), (which), (m))
#define S1_BLK_BEGIN(S) ((S)->s1_cut = 0)
#define S1_CUT(S, why) s1_cut_add((S), (why))
#define S1_CUT_GATE(S) s1_cut_gate(S)
#define S1_BLK_END(S, c) s1_blk_end((S), (c))
#define S1_CB_BEGIN(S) s1_cb_begin(S)
#define S1_HEAD(S, in) s1_head((S), (in))
#define S1_TAIL(S) s1_tail(S)
#define S1_LIM(S, l) s1_lim_set((S), (l))
#define S1_TRIG(S, f) ((S)->s1_trig = (f) != 0)
#define S1_WSTOP(S) ((S)->r->s1.win_stop++)

/*  lever 1: s7_block's halving tries, backed off while the row steps down a stored-stop tail after a block refusal.
 * On the normal step, s7_block plans up to N steps and asks the stop set at the block's end state; a refusal halves the block (N, N / 2,
 * ... >= 2), one more stop-set call each. When the current stored stop is a tail (the previous row played the first tick of its stored
 * stop because its TARGET probe and every bisect probe were refused), the first try at the full block end still runs, and after it is
 * refused the halving tries are not made: the block is handed back as after the last refused halving (today's per-step path follows).
 * The rule reads only the row's own state (the stored stop's kind, the first try's verdict), which a window's replay pass shares with its
 * first pass (tp3g_win.c same_ck: the ck rows, kind included, match before the cut), so both passes make the same tries. A refused try
 * writes no row and leaves the run as it was; a skipped halving raises no counter (r->pn.stop_calls, halvings, the step-set and stop-set
 * counters, r->srst: the per-row runs / ticks of the ck rows). A skipped halving that the stop set would have accepted would change the
 * motion: the test-only audit below makes every one. Rows not on a tail and the plan-release block keep every halving.
 * TEST ONLY: -DTP3G_S7_BLK_AUDIT makes every backed-off halving for real (the real result is used, so the motion stays as without the
 * back-off) and counts a block in which a backed-off try is accepted as bad; one line per block with a backed-off try (row, state and
 * every backed-off try's block-end words and verdict), one summary line. -DTP3G_S7_BLK_NEG (negative test case, needs the audit) backs
 * off every try of every block, the first try included: a block that commits must be counted bad. */
/*  Lever 2B. Triage: the block plan of s7_block ran open loop past the V and A caps of the cell it was about
 * to enter (sid 0x77 c 54..76 gate_A at the Cell 1 boundary, sec_0005 c 26..43 gate_V), a CALCULUS error of the step law, not a rounding
 * residue; s7_gate and the table limits stay exactly as they are.
 * Part A (stock rule: plan inside the upcoming caps, tp.c 1754-1812 and 1899-1915): s7_l2b_cap lowers (or, for a negative a, raises) the
 * candidate acceleration ac of a block step to the extreme value for which the state after the step still has a jerk-limited way into every
 * cell ahead (s7_l2b_bad). The way is the extreme path, stretch by stretch: jerk -Jr (brake, a1 > 0) or +Jr (raise, a1 < 0) from (v1, a1) until
 * |a| = Ab, then a held, with the J and A of the cell the stretch lies in (the lower of two cells for the step across their boundary);
 * cell j is judged at s0[j] - mg (mg = x1 - x, one step length), because the step that crosses a boundary is gated against both cells. A
 * cell binds only when its cap is out of reach of that path, so cruise and acceleration far from a tight cell keep ac unchanged. On a stretch
 * with the constant jerk -Jr the ramp distance of a1 down to A_j is d = v1 dt + a1 dt^2 / 2 - Jr dt^3 / 6 with dt = (a1 - A_j) / Jr
 * (s7_l2b_path solves it in general).
 * -DTP3_MUTANT_LEVER2B (control only) puts part A back to the unconstrained block of the notes. */
#define S7_L2B_OFF 0
#define S7_L2B_BIS 28                                               /* bisection steps of the path (time root, interval <= the ramp time) */
#define S7_L2B_CIT 20                                               /* bisection steps of the cap: the end that is kept is always accepted by s7_l2b_bad, 20 halvings leave <= 1e-5 mm/s^2 unused */
#define S7_L2B_NCELL 64                                             /* cells looked ahead at most */

static int s7_l2b_ci(const tp3g_tab *t, double x)
{
    int i = tp3g_row_above(t->s0, t->tail_row, t->head_row, x, t->slot_mask) - 1;

    return i > TP3G_ROW_LO(t) ? i : TP3G_ROW_LO(t);
}

/* The state after the distance D along a jerk path from (v, a): jerk sg * Jr (sg -1 brakes, +1 raises a) until a = sg * Al, then that a held.
 * 1 with *ve, *ae when the path covers D with a speed above zero; 0 when its speed reaches zero first (the path stops short) or v is not above 0. */
static int s7_l2b_path(double v, double a, double D, double sg, double Jr, double Al, double *ve, double *ae)
{
    double t1 = (Al - sg * a) / Jr, te, tl, th, xe, disc, a2, v2, d2, s2;
    int zero_hit = 0, i;

    if (!(v > 0.0))
        return 0;
    if (!(D > 0.0)) {
        *ve = v;
        *ae = a;
        return 1;
    }
    if (t1 < 0.0)
        t1 = 0.0;
    te = t1;
    disc = a * a - 2.0 * sg * Jr * v;                               /* v + a t + sg Jr t^2 / 2 = 0 */
    if (disc >= 0.0) {
        double sq = sqrt(disc), r1 = (-a - sq) / (sg * Jr), r2 = (-a + sq) / (sg * Jr), tz = -1.0;

        if (r1 > 0.0)
            tz = r1;
        if (r2 > 0.0 && (tz < 0.0 || r2 < tz))
            tz = r2;
        if (tz > 0.0 && tz < te) {
            te = tz;
            zero_hit = 1;
        }
    }
    xe = v * te + a * te * te / 2.0 + sg * Jr * te * te * te / 6.0;
    if (xe >= D) {
        tl = 0.0;
        th = te;
        for (i = 0; i < S7_L2B_BIS; i++) {
            double tm = 0.5 * (tl + th);

            if (v * tm + a * tm * tm / 2.0 + sg * Jr * tm * tm * tm / 6.0 < D)
                tl = tm;
            else
                th = tm;
        }
        *ve = v + a * th + sg * Jr * th * th / 2.0;
        *ae = a + sg * Jr * th;
        return *ve > 0.0;
    }
    if (zero_hit)
        return 0;
    v2 = v + a * t1 + sg * Jr * t1 * t1 / 2.0;                      /* the held part: a2 = a + sg Jr t1 */
    a2 = a + sg * Jr * t1;
    d2 = D - xe;
    disc = v2 * v2 + 2.0 * a2 * d2;
    if (disc < 0.0)
        return 0;
    s2 = v2 + sqrt(disc);
    if (!(s2 > 0.0))
        return 0;
    *ve = v2 + a2 * (2.0 * d2 / s2);
    *ae = a2;
    return *ve > 0.0;
}

/* 0: the step (x, v, a) -> ac ends in a state that keeps every cap of the cells it touches and of the cells ahead within its stopping distance;
 * 1: ac must be lower; 2: ac must be higher (a below -A of a cell ahead). The checks: the step itself, by the very test s7_gate applies
 * (tp3g_step_gate at TP3G_TOL_NOISE: speed peak, every cell crossing, end state, jerk); the caps of the cells at the end x1 (|a1| <= A,
 * v1 + a1^2 / (2 J) <= V for a1 > 0); then each cell j ahead (the brake path for a1 > 0: it must reach s0[j] - mg with a <= A_j and v + a^2 / (2 J_j) <= V_j; a lower V reached by braking is the
 * target law's own look-ahead; the raise path for a1 < 0: a >= -A_j). A screen skips the path when no cap ahead is below what a1 and v1 alone reach. */
static int s7_l2b_bad(const tp3g_tab *t, double x, double v, double a, double ac)
{
    double ss[4], x1, v1, a1, mg, jr, ab, l[3], xh, dh, p, vv, aa, sg, ve = 0.0, ae = 0.0;
    tp3g_pc pc;
    tp3g_sgres g;
    int ic, ie, j, nc = 0;

    tp3g_step_state(x, v, a, ac, ss);
    x1 = ss[0];
    v1 = ss[1];
    a1 = ss[2];
    mg = x1 - x;
    if (mg < 0.0)
        mg = 0.0;
    memset(&pc, 0, sizeof(pc));
    pc.j = ss[3];
    pc.h = TP3G_T;
    if (tp3g_step_gate(t, TP3G_TOL_NOISE, x, v, a, &pc, 1, &g))
        return 0;                                                   /* the gate refuses the table or the state itself: not judged here */
    if (g.bad) {                                                    /* the step itself, exactly as s7_gate will judge it: peak, crossings, end state */
        if (g.ct.oV)
            return 1;
        if (g.ct.oA)
            return a1 < 0.0 && -a1 >= a ? 2 : 1;
        return pc.j < 0.0 || g.ct.vneg ? 2 : 1;
    }
    ic = s7_l2b_ci(t, x1 - TP3G_CLOSED_EPS);
    ie = s7_l2b_ci(t, x1 + TP3G_CLOSED_EPS);
    jr = t->J[RR_IDX(ic, t->slot_mask)];
    ab = t->A[RR_IDX(ic, t->slot_mask)];
    for (j = ic; j <= ie; j++) {
        if (t->J[RR_IDX(j, t->slot_mask)] < jr)
            jr = t->J[RR_IDX(j, t->slot_mask)];
        if (t->A[RR_IDX(j, t->slot_mask)] < ab)
            ab = t->A[RR_IDX(j, t->slot_mask)];
        if (a1 > t->A[RR_IDX(j, t->slot_mask)])
            return 1;
        if (-a1 > t->A[RR_IDX(j, t->slot_mask)])
            return 2;
        if (v1 + (a1 > 0.0 ? a1 * a1 / (2.0 * t->J[RR_IDX(j, t->slot_mask)]) : 0.0) > t->V[RR_IDX(j, t->slot_mask)])
            return 1;
    }
    tp3g_limits(t, x1, v1, a1, l);
    dh = tp3g_d_stop(v1, a1, l[1], l[0]);
    xh = x1 + (dh > 0.0 ? dh : 0.0) + mg;
    if (a1 == 0.0)
        return 0;
    {                                                               /* the screen: no cell ahead can bind while its caps are above what the state alone reaches */
        double amin = INFINITY, vmin = INFINITY, jmin = jr;

        for (j = ie + 1, nc = 0; j < TP3G_ROW_HI(t) && t->s0[RR_IDX(j, t->slot_mask)] - mg < xh && nc < S7_L2B_NCELL; j++, nc++) {
            if (t->A[RR_IDX(j, t->slot_mask)] < amin)
                amin = t->A[RR_IDX(j, t->slot_mask)];
            if (t->V[RR_IDX(j, t->slot_mask)] < vmin)
                vmin = t->V[RR_IDX(j, t->slot_mask)];
            if (t->J[RR_IDX(j, t->slot_mask)] < jmin)
                jmin = t->J[RR_IDX(j, t->slot_mask)];
        }
        if (a1 > 0.0 ? a1 <= amin && v1 + a1 * a1 / (2.0 * jmin) <= vmin : -a1 <= amin)
            return 0;
    }
    sg = a1 > 0.0 ? -1.0 : 1.0;
    p = x1;
    vv = v1;
    aa = a1;
    for (j = ie + 1, nc = 0; j < TP3G_ROW_HI(t) && t->s0[RR_IDX(j, t->slot_mask)] - mg < xh && nc < S7_L2B_NCELL; j++, nc++) {
        double tg = t->s0[RR_IDX(j, t->slot_mask)] - mg;                                  /* where the step that reaches cell j starts: cell j's caps must hold there */

        if (tg < p)
            tg = p;
        if (tg > p) {
            if (!s7_l2b_path(vv, aa, tg - p, sg, jr, ab, &ve, &ae))
                return 0;                                           /* the extreme path stops short of cell j: nothing ahead can bind */
            vv = ve;
            aa = ae;
            p = tg;
        }
        if (sg < 0.0) {
            if (aa > t->A[RR_IDX(j, t->slot_mask)] || vv + (aa > 0.0 ? aa * aa / (2.0 * t->J[RR_IDX(j, t->slot_mask)]) : 0.0) > t->V[RR_IDX(j, t->slot_mask)])
                return 1;
        } else if (aa < -t->A[RR_IDX(j, t->slot_mask)])
            return 2;
        jr = t->J[RR_IDX(j - 1, t->slot_mask)] < t->J[RR_IDX(j, t->slot_mask)] ? t->J[RR_IDX(j - 1, t->slot_mask)] : t->J[RR_IDX(j, t->slot_mask)];         /* the next stretch: cell j's own limits, the lower of the two for the step across the boundary */
        ab = t->A[RR_IDX(j - 1, t->slot_mask)] < t->A[RR_IDX(j, t->slot_mask)] ? t->A[RR_IDX(j - 1, t->slot_mask)] : t->A[RR_IDX(j, t->slot_mask)];
    }
    return 0;
}

/* Part A: the candidate acceleration ac of a block step, held inside the caps ahead. Unchanged when s7_l2b_bad accepts it. Otherwise the
 * bisection between ac and the jerk limit of the step (a -+ J T, at most the A of the step's cells) keeps the end that s7_l2b_bad accepts;
 * when even the limit is refused the limit itself is returned (the lowest or highest ac the jerk allows: the gate and the stop set then
 * judge it as before). */
static double s7_l2b_cap(const tp3g_tab *t, double x, double v, double a, double ac)
{
    double l[3], lo, hi;
    int w, i;

    if (S7_L2B_OFF)
        return ac;
    w = s7_l2b_bad(t, x, v, a, ac);
    if (!w)
        return ac;
    tp3g_limits(t, x, v, a, l);
    if (w == 1) {
        lo = a - l[0] * TP3G_T;
        if (lo < -l[1])
            lo = -l[1];
        if (!(lo < ac))
            return ac;
        if (s7_l2b_bad(t, x, v, a, lo))
            return lo;
        hi = ac;
        for (i = 0; i < S7_L2B_CIT; i++) {
            double mid = 0.5 * (lo + hi);

            if (s7_l2b_bad(t, x, v, a, mid))
                hi = mid;
            else
                lo = mid;
        }
        return lo;
    }
    hi = a + l[0] * TP3G_T;
    if (hi > l[1])
        hi = l[1];
    if (!(hi > ac))
        return ac;
    if (s7_l2b_bad(t, x, v, a, hi))
        return hi;
    lo = ac;
    for (i = 0; i < S7_L2B_CIT; i++) {
        double mid = 0.5 * (lo + hi);

        if (s7_l2b_bad(t, x, v, a, mid))
            lo = mid;
        else
            hi = mid;
    }
    return hi;
}
#define S7_L2B_CAP(t, x, v, a, ac) s7_l2b_cap((t), (x), (v), (a), (ac))

static int s7_block(s7 *S, double ac0, const s7_cv *cv0, long runs0, long ticks0, int *done);
static int s7_blk_try(s7 *S, const tp3g_s7rec *rec, double ac, const s7_cv *cv0, long runs0, long ticks0, int *done)
{
    int rc;

    S->ts_ref = 0; S->r->pn.blk_try++;                              /* set by the full first try below; one more block try */
    S->blk_backoff = rec->kind == TP3G_K7_TAIL;
    rc = s7_block(S, ac, cv0, runs0, ticks0, done);
    S->blk_backoff = 0;
    if (*done == 3)                                                 /* not taken this time (rows are held): nothing counted */
        S->r->pn.blk_try--;
    return rc;
}
#define S7_BLK_BEGIN(S) ((void)0)
#define S7_BLK_SEEN(S, mm, e, ok) ((void)0)
#define S7_BLK_BACKOFF(S) if ((S)->blk_backoff) break
#define S7_BLK_END(S, ok) ((void)0)
/*  lever 3, narrowed by the notes: on a normal-step row whose stored stop is a tail (rec->kind ==
 * TP3G_K7_TAIL) the TARGET probe and the 6-probe BISECT are not made only when that same row's own full first block try (s7_blk_try,
 * mm == m >= 2) reached an ordinary stop-set refusal (s7_run rc 0, ok 0: S->ts_ref 2); the row then goes to the tail step as when every
 * probe is refused. S->ts_ref is reset on every normal-step row (-1: no block try, period 0 or 1), set to 0 by s7_blk_try before its
 * block (a cut below two steps makes no stop-set call and leaves 0) and to 1 when the first try is accepted (a later KD dry-run or GE
 * hand-back keeps 1). Every row other than ts_ref 2 keeps TARGET and BISECT as in the notes. The fact is this row's own, so the window
 * retry pass makes the same decision. Lever 1 is unchanged. Not active under TP3G_U1X2.
 * Test only: -DTP3G_S7_TS_AUDIT makes every skipped probe for real and counts bad when one is accepted (the skip would then change the
 * motion); it counts every tail row at the TARGET site by its ts_ref (the kept and the skipped branches) and prints the first block
 * try's end words and verdict of every skipped row. -DTP3G_S7_TS_NEG (with the audit) audits every normal-step row, so accepted
 * probes must be flagged. */
#define S7_TS_REF(S, mm, m, e, ok) do { if ((mm) == (m)) (S)->ts_ref = (ok) ? 1 : 2; } while (0)
#define S7_TS_SKIP(Sp, rec) ((rec)->kind == TP3G_K7_TAIL && (Sp)->ts_ref == 2)
#define S7_TS_CAND(S, rec, role, a, okp) (S7_TS_SKIP((S), (rec)) ? (*(okp) = 0) : s7_cand((S), (role), (a), (okp)))

static int fin(double z) { return isfinite(z) != 0; }

static int s7_inv_at(tp3g_s7res *r, int site, int line)
{
    r->inv = site; fprintf(TP3G_ERR, "tp3g_stream7.c:%d S7_REFUSED code %d published state x %a v %a a %a\n", line, site, r->kd.xd[0], r->kd.xd[1], r->kd.xd[2]);
    return TP3G_GATE_INVALID;
}
#define s7_inv(r, site) s7_inv_at((r), (site), __LINE__)

/* M:1179-1183 dead */
static void s7_dead(s7 *S, const char *why)
{
    S->r->dead = 1;
    snprintf(S->r->dead_why, sizeof(S->r->dead_why), "%s", why);
}

/* a stored stop from the stop set's answer */
static void rec_from_ss(s7 *S, tp3g_s7rec *d)
{
    const tp3g_ssres *sr = &S->w->sr;

    memcpy(d->pc, sr->pc, sizeof(tp3g_pc) * (size_t)sr->npc);
    d->n = sr->npc;
    d->kind = d->origin = TP3G_K7_C5;                               /* the direct stop's place in the printed lists */
    d->nt = sr->nt;
    d->dist = sr->dist;
    d->total = sr->total;
}

static tp3g_s7rec *s7_take(s7 *S, const tp3g_s7rec *busy1, const tp3g_s7rec *busy2, const tp3g_s7rec *busy3)
{
    int k;

    for (k = 0; k < 6; k++) {
        tp3g_s7rec *p = &S->w->rec[k];
        if (p != S->cur && p != busy1 && p != busy2 && p != busy3 && p != S->sa_src)   /* the held run's source record stays */
            return p;
    }
    return NULL;
}

#ifdef TP3G_GE_PRECHECK
/*  (CO-1a): publication's no-crossing rule, asked for a row's m tokens before the row is written, from the chain *kdc that publication will read.
 * 1 = publication would refuse the row: the stop is refused (s7_pubchk) or the dry run hands the block back (s7_block); 0 = it passes. Publication stays the
 * judge and fails closed (s7_ge). */
enum { GP_PUB, GP_BLK, GP_N };
static long gepre_n[GP_N], gepre_ref[GP_N];

static int s7_gepre(const s7 *S, const tp3g_kd *kdc, const tp3g_tok *t, int m, int site)
{
    if (m < 1 || m > TP3G_S7_TOK)
        return 0;                                                   /* not a row the rule reads: publication's own paths decide */
    gepre_n[site]++;
    if (!tp3g_ge_row(kdc, S->in->S1, S->in->ns1, t, m, NULL))
        return 0;
    gepre_ref[site]++;
    return 1;
}
#endif

/* ( §2): admission before commit, defined below the stop fit */
static int s7_fit_stop_admit(s7 *S, long c, const tp3g_kd *kd, const double w[3], const tp3g_tok *t, int m, double vsum);

/* the stop set from (x, v, a): *ok; its stop stays in ws until the next call */
/* the stop set's hook (tp3g_stopset.h pubchk). The stop's full published pieces, as s7_write_ck would publish them
 * (tp3g_kd_row) from the published chain S->kdp, on a COPY of it: 1 = a
 * piece below the 2^-200 s floor is left, 0 = clean or not publishable for another reason (cap2, a split refusal: publication's own paths decide) */
static int s7_pubchk(void *ctx, const tp3g_pc *p, int n)
{
    s7 *S = ctx;
    tp3g_kd kdc;
    double w[3];
    int okr = 0, m, k;

    if (!S || !S->kdp)
        return 0;                                                   /* never reached unarmed (s7_run sets pubchk only with kdp); see the note before s7_ge_text */
    kdc = *S->kdp;
    m = tp3g_kd_row(&kdc, S->in->S1, S->in->ns1, kdc.xd[0], kdc.xd[1], kdc.xd[2], p, n, S->w->dtok, S->w->dscr, TP3G_S7_TOK, &okr, w);
    if (m < 0 || !okr)
        return 0;                                                   /* publication's own cap2 / split paths name these (s7_write_ck) */
    for (k = 0; k < m; k++)
        if (!tp3_h_valid(S->w->dtok[k].h)) {
            tp3g_hfloor_refused++;
            return 1;
        }
#ifdef TP3G_GE_PRECHECK
    if (s7_gepre(S, &kdc, S->w->dtok, m, GP_PUB))                  /* (CO-1a): 2 = publication would refuse this row */
        return 2;
#endif
    if (!s7_fit_stop_admit(S, S->c, &kdc, w, S->w->dtok, m, S->kdp_vsum))    /* 2 = the written stop would pass the end word; judged on the pending chain's post-step rounding scale */
        return 2;
    return 0;
}

/* the published chain after the pending steps p[0..n-1] (one tp3g_kd_step each, as s7_pub), on the copy *kdc: kdc, or NULL when a step
 * would not be written (KD cap1) or the split refuses (publication's own paths decide then; the check is off for that run) */
static double s7_rcl_vsum_next(double vsum, const double x0[3], const tp3g_tok *t, int m, const double xd[3]);   /* defined with s7_rcl_chain */
static const tp3g_kd *s7_pend(s7 *S, tp3g_kd *kdc, const tp3g_pc *p, int n)
{
    tp3g_tok t1[TP3G_DRY_TOK], t2[TP3G_DRY_TOK];
    int m = 0;

    *kdc = S->r->kd;
    S->kdp_vsum = S->rcl_vsum;                                      /* the rounding scale after the pending steps, as s7_pub will leave rcl_vsum */
    if (n > 0 && (m = tp3g_kd_step(kdc, S->in->S1, S->in->ns1, p, n, t1, t2, TP3G_DRY_TOK)) < 0)
        return NULL;
    if (m > 0)
        S->kdp_vsum = s7_rcl_vsum_next(S->rcl_vsum, S->r->kd.xd, t1, m, kdc->xd);
    return kdc;
}

/*  (DIAGNOSTIC ONLY): the tail row (the remainder of the last proved stop after its first tick) is the one stored-stop
 * producer that no stop-set pass judges (s7_pubchk runs only where s7_run armed S->kdp). Before the tail step is published, run the same check on
 * it: the pending chain is the pre-state plus the first tick cut1 (nf pieces), the candidate is the remainder tailpc (nr pieces). chk is s7_pubchk
 * in production (a seam for the control): 1 = a dust piece is left, 2 = the gate / fit pre-check would refuse, 0 = clean. The result is COUNTED
 * and printed (one loud line when it is not 0) and is never used by the caller: no behaviour change; S->kdp is put back to what it was (NULL on
 * this branch) before returning. Returns the check's result; 0 without a call when nr <= 0 or the pending chain cannot be built */
long tp3g_tail_pc_calls, tp3g_tail_pc_dust, tp3g_tail_pc_other; static int s7_diag_tailchk(void) { static int on = -1; if (on < 0) { const char *e = getenv("TP3G_DIAG_TAILCHK"); on = e != NULL && e[0] == '1' && e[1] == 0; } return on; } /* Lever 1: OFF unless TP3G_DIAG_TAILCHK=1 */

static int s7_tailchk(s7 *S, const tp3g_pc *cut1, int nf, const tp3g_pc *tailpc, int nr, long row, int (*chk)(void *, const tp3g_pc *, int))
{
    tp3g_kd tkd;
    const tp3g_kd *keep = S->kdp;
    const double keepv = S->kdp_vsum;                               /* s7_pend writes kdp_vsum */
    int rc;

    if (nr <= 0)
        return 0;
    S->kdp = s7_pend(S, &tkd, cut1, nf);
    if (!S->kdp) {
        S->kdp = keep;
        S->kdp_vsum = keepv;
        return 0;
    }
    rc = chk(S, tailpc, nr);
    S->kdp = keep;
    S->kdp_vsum = keepv;
    tp3g_tail_pc_calls++;
    if (rc == 1)
        tp3g_tail_pc_dust++;
    else if (rc != 0)
        tp3g_tail_pc_other++;
    if (rc != 0)
        fprintf(TP3G_ERR, "TAILPUBCHK row %ld dust %d result %d\n", row, rc == 1, rc);
    return rc;
}

static int s7_run(s7 *S, double x, double v, double a, int *ok)
{
    int rc;

    if (tp3g_s7_pump)
        tp3g_s7_pump();                                             /* publish queued batches between stop searches */

    S->in->ss->pubchk = S->kdp ? s7_pubchk : NULL; S->pc_runs++; S->pc_off += S->kdp == NULL;
    S->in->ss->pubctx = S;
    S1_T0(S); rc = tp3g_stopset_run(S->in->ss, &S->w->ss, x, v, a, &S->w->sr); S1_T1(S, rc, S->w->sr.ok);   /* the clock reads around the call only */
    S->in->ss->pubchk = NULL;
    S->in->ss->pubctx = NULL;
    S->kdp = NULL;
    if (rc)
        return s7_inv(S->r, TP3G_S7I_STOPSET);
    *ok = S->w->sr.ok;
    return 0;
}

/* StepGateN(tab).check (M:513-530): *bad; txt the dead-end text's "{...} rev n" part */
static int s7_gate(s7 *S, double x, double v, double a, const tp3g_pc *p, int n, int *bad, char *txt, size_t tn)
{
    tp3g_sgres g;
    int ns = 0, l[3] = { 0, 0, 0 }, o = 0;

    memset(&g, 0, sizeof(g));
    if (tp3g_step_gate_n(S->in->tab, S->in->S1, S->in->ns1, x, v, a, p, n, &S->r->co_cap1, &S->r->kd_cap1s, &g, &ns, l))
        return s7_inv(S->r, TP3G_S7I_GATE);
    *bad = g.bad != 0; S1_GATE(S, &g);
    if (*bad && txt) {
        const char *nm[4] = { "over_V_inst", "over_A_inst", "over_J_inst", "vneg" };
        long val[4];
        int k, first = 1;

        val[0] = g.cap1 ? 0 : g.ct.oV;
        val[1] = g.cap1 ? 0 : g.ct.oA;
        val[2] = g.cap1 ? 0 : g.ct.oJ;
        val[3] = g.cap1 ? 0 : g.ct.vneg;
        o += snprintf(txt + o, tn - (size_t)o, "{");
        for (k = 0; k < 4; k++)
            if (val[k]) {
                o += snprintf(txt + o, tn - (size_t)o, "%s'%s': %ld", first ? "" : ", ", nm[k], val[k]);
                first = 0;
            }
        if (g.cap1)
            o += snprintf(txt + o, tn - (size_t)o, "'cap1': 1");
        snprintf(txt + o, tn - (size_t)o, "} rev %ld", g.cap1 ? 0L : g.rev);
    }
    return 0;
}

/* G.bytes_of over the last 100 branch rows (M:1566-1572) */
static void s7_bsize(s7 *S, long b)
{
    S->r->bytes_branch_all += b;
    S->w->bsz[S->nb % 100] = b;
    S->nb++;
    {
        long roll = 0;
        int k, m = S->nb < 100 ? S->nb : 100;
        for (k = 0; k < m; k++)
            roll += S->w->bsz[k];
        if (roll > S->r->bytes_branch_last100)
            S->r->bytes_branch_last100 = roll;
    }
}

/* the stream row of a published step (M:1250-1254 and its siblings): kd_step, then the row. 1 written, 0 KD cap1 (not written) */
static int s7_end_walk(const s7 *S, const double w[3], const tp3g_tok *t, int m, double out[3]);

#include "tp3chk_eval.h"                                            /* chk_eval, the checker's own piece replay (include-guarded; the standard build has not included it above, it is under TP3G__LOW_PICK) */
#define TP3G_P19_ON 1
/* the checker's absolute rest test (tp3chk.c walk_end: |v_e| <= 1e-9 and |a_e| <= 1e-6; TP3G_RCL_V / TP3G_RCL_A are the same two numbers) on the final stored-stop words t[0 .. m - 1],
 * replayed piece by piece from the step end w with the checker's own evaluator chk_eval (tp3chk_eval.h, the very expression of tp3_piece_eval, same flags: the RC1 control prints the addition order both builds use).
 * every route that publishes or admits a stop ends in this test (nominal bypass, bounded close, creep: tp3g_rest_site), seeded with the CHECKER's step end (s7_p19_seed). A NaN end state fails the test.
 * -DTP3_MUTANT_P19_OFF = the Base v6 behaviour (control only). */
static inline int s7_p19_rest_ok(const double w[3], const tp3g_tok *t, int m, double *v_end, double *a_end)
{
    double x = w[0], v = w[1], a = w[2];

    for (int k = 0; k < m; k++) {
        double x2, v2, a2;

        chk_eval(x, v, a, t[k].j, t[k].h, &x2, &v2, &a2);
        x = x2;
        v = v2;
        a = a2;
    }
    if (v_end)
        *v_end = v;
    if (a_end)
        *a_end = a;
    return fabs(v) <= TP3G_RCL_V && fabs(a) <= TP3G_RCL_A;
}

/* the CHECKER's step end. tp3chk.c judges an entry's stop from its chain state c (tmp = *c: the head's declared state, then chk_eval over the step words of every entry since; the declared anchor of an entry is only joined to it
 * within 1e-9), not from the producer's declared w. p19_ch is that chain: opened by the head branch with its declared state, advanced by s7_pub over exactly the words the sink received. Before the head it is the declared state. */
static inline void s7_p19_adv(s7 *S, const tp3g_tok *t, int m)
{
    double x, v, a;

    if (!S->p19_hd)
        return;
    x = S->p19_ch[0];
    v = S->p19_ch[1];
    a = S->p19_ch[2];
    for (int k = 0; k < m; k++) {
        double x2, v2, a2;

        chk_eval(x, v, a, t[k].j, t[k].h, &x2, &v2, &a2);
        x = x2;
        v = v2;
        a = a2;
    }
    S->p19_ch[0] = x;
    S->p19_ch[1] = v;
    S->p19_ch[2] = a;
}

static inline void s7_p19_head(s7 *S, const double w[3])
{
    if (S->p19_hd)
        return;
    memcpy(S->p19_ch, w, sizeof S->p19_ch);
    S->p19_hd = 1;
}

static inline const double *s7_p19_seed(const s7 *S, const double w[3])
{
    return S->p19_hd ? S->p19_ch : w;
}

/*  (B2 / B3): the checker's step end of a STAGED step p[0..n-1], before s7_pub writes it: the chain seed plus the words the step is published as (tp3g_kd_step on a copy, as s7_pub).
 * 1 = e is that end state; 0 = not judged here (no step, KD none / cap1 / split / nominal refusal: s7_pub's own paths decide) */
static inline int s7_p19_step_end(s7 *S, const tp3g_pc *p, int n, double e[3])
{
    tp3g_kd kdc = S->r->kd;
    tp3g_tok t1[TP3G_DRY_TOK], t2[TP3G_DRY_TOK];
    int m;

    if (n <= 0)
        return 0;
    m = tp3g_kd_step(&kdc, S->in->S1, S->in->ns1, p, n, t1, t2, TP3G_DRY_TOK);
    if (m < 0)
        return 0;
    memcpy(e, s7_p19_seed(S, S->r->kd.xd), 3 * sizeof(double));
    for (int k = 0; k < m; k++)
        chk_eval(e[0], e[1], e[2], t1[k].j, t1[k].h, &e[0], &e[1], &e[2]);
    return 1;
}

/* walk t[0..m-1] from w with tp3_piece_eval. out = the end state; *kl = the last token with h > 0 and j != 0 (-1 none), sk = the state
 * entering it. Returns the rounding scale: the sum over the tokens of |v| + |a h| + |j h^2 / 2| */
static double rcl_walk(const double w[3], const tp3g_tok *t, int m, double out[3], double sk[3], int *kl)
{
    double x = w[0], v = w[1], a = w[2], s = 0.0;

    *kl = -1;
    sk[0] = x;
    sk[1] = v;
    sk[2] = a;
    for (int i = 0; i < m; i++) {
        double j = t[i].j, h = t[i].h;

        if (h > 0.0 && j != 0.0) {
            *kl = i;
            sk[0] = x;
            sk[1] = v;
            sk[2] = a;
        }
        s += fabs(v) + fabs(a * h) + fabs(j * h * h * 0.5);
        tp3_piece_eval(x, v, a, j, h, &x, &v, &a);
    }
    out[0] = x;
    out[1] = v;
    out[2] = a;
    return s;
}

/* a step moved the chain from x0 to the state xd through t[0..m-1]; an exact +0.0 / +0.0 rest restarts the sum. : the rule as a function, so the dry passes and s7_pub share it */
static double s7_rcl_vsum_next(double vsum, const double x0[3], const tp3g_tok *t, int m, const double xd[3])
{
    const double zero = 0.0;
    double out[3], sk[3], s;
    int k;

    s = rcl_walk(x0, t, m, out, sk, &k);
    if (!memcmp(&xd[1], &zero, sizeof zero) && !memcmp(&xd[2], &zero, sizeof zero))
        return 0.0;
    return vsum + s;
}

/* a published step moved the chain from S->r->kd.xd to the state xd through S->w->tok[0..m-1] */
static void s7_rcl_chain(s7 *S, const double xd[3], int m)
{
    S->rcl_vsum = s7_rcl_vsum_next(S->rcl_vsum, S->r->kd.xd, S->w->tok, m, xd);
}
/* the published play may rest ON the section end word env->end. : no piece may start at or beyond it and no turn may
 * reach it (tp3chk.c:1928 finds no cell there); only the last piece may end on it. 0 = none; else the failing sub-test (1 start state
 * or piece start, 2 interior velocity root, 3 piece end), with the piece *kf, its start state st[] and the offending position st[3]. */
static int s7_play_over(double end, const double w[3], const tp3g_tok *t, int m, double out[3], int *kf, double st[4])
{
    double x = w[0], v = w[1], a = w[2];
    int bad = 0;

    *kf = 0;
    st[0] = x;
    st[1] = v;
    st[2] = a;
    st[3] = x;
    if (!(x <= end))
        bad = 1;
    for (int k = 0; k < m; k++) {
        double j = t[k].j, h = t[k].h, r[2], x0 = x, v0 = v, a0 = a, xf = x;
        int nr = 0, sub = !(x < end);                               /* a piece that starts at or beyond the end word */

        if (j == 0.0) {
            if (a != 0.0)
                r[nr++] = -v / a;
        } else {
            long double d = (long double)a * a - 2.0L * j * v;
            if (d > 0.0L) {
                long double q = -(long double)a - copysignl(sqrtl(d), a);
                r[nr++] = (double)(q / j);
                r[nr++] = (double)(2.0L * v / q);
            }
        }
        for (int i = 0; i < nr && !sub; i++) {
            double xr, vr, ar;

            if (!(r[i] > 0.0 && r[i] < h))
                continue;
            tp3_piece_eval(x0, v0, a0, j, r[i], &xr, &vr, &ar);
            if (!(xr < end)) {
                sub = 2;
                xf = xr;
            }
        }
        tp3_piece_eval(x, v, a, j, h, &x, &v, &a);
        if (!sub && !(x <= end)) {
            sub = 3;
            xf = x;
        }
        if (sub && !bad) {
            bad = sub;
            *kf = k;
            st[0] = x0;
            st[1] = v0;
            st[2] = a0;
            st[3] = xf;
        }
    }
    out[0] = x;
    out[1] = v;
    out[2] = a;
    return bad;
}

static void s7_p19_adv(s7 *S, const tp3g_tok *t, int m);          /* advance the checker's chain over the published step words (defined with the P19 helpers below) */
static int s7_sa_close(s7 *S);                                      /* fit, judge and emit the held run (nothing held: 0) */
/* a step's preparation, everything s7_pub does but the sink call: *wrote 1 = the *mo words in w->tok are the step's exact published words and the chain has moved over them */
static int s7_step_prep(s7 *S, const tp3g_pc *p, int n, int *wrote, int *mo)
{
    tp3g_kd kdc = S->r->kd;                                         /* 1(b): the step runs on a copy first */
    int m = tp3g_kd_step(&kdc, S->in->S1, S->in->ns1, p, n, S->w->tok, S->w->scr, TP3G_S7_TOK);

    *wrote = 0;
    if (m > 0) {
        double out[3], st[4];
        int k, sub = s7_play_over(S->in->env->end, S->r->kd.xd, S->w->tok, m, out, &k, st);

        if (sub) {
            uint64_t eb, xb;

            memcpy(&eb, &S->in->env->end, sizeof eb);
            memcpy(&xb, &out[0], sizeof xb);
            fprintf(TP3G_ERR, "TP3_LOG play overshoot refused row %ld end_bits %016llx x_bits %016llx "
                    "subtest %d piece %d/%d x %a v %a a %a j %a h %a over %a\n", S->c, (unsigned long long)eb, (unsigned long long)xb, sub, k, m,
                    st[0], st[1], st[2], m > 0 ? S->w->tok[k].j : 0.0, m > 0 ? S->w->tok[k].h : 0.0, st[3] - S->in->env->end);
            return s7_inv(S->r, TP3G_S7I_DEF);                      /* nothing committed, no row */
        }
        s7_rcl_chain(S, kdc.xd, m);
    }
    S->r->kd = kdc;
    if (m == TP3G_KD_NONE)
        return 0;
    if (m < 0)
        return s7_inv(S->r, m == -1 ? TP3G_S7I_DEF : TP3G_S7I_SPLIT);
    s7_p19_adv(S, S->w->tok, m);                                    /* the checker's chain moves over exactly the words the sink got */
    S->r->bytes_stream += tp3g_bytes_of(p, n);
    *wrote = 1;
    *mo = m;
    return 0;
}
#define s7_pub s7_pub_raw                                           /* the wrapper below times the row commit outside a block commit */
static int s7_pub(s7 *S, const tp3g_pc *p, int n, int *wrote)
{
    int m = 0, rc;

    *wrote = 0;
    if (S->sa_n)                                                    /* every exit from the tail rows closes the held run first; a run held here is a code error */
        return s7_inv(S->r, TP3G_S7I_DEF);
    if ((rc = s7_step_prep(S, p, n, wrote, &m)) || !*wrote)
        return rc;
    S->sk->stream(S->sk->ctx, S->c, S->w->tok, m);
    return 0;
}
#undef s7_pub
static int s7_pub(s7 *S, const tp3g_pc *p, int n, int *wrote)
{
    int on = s1_w_begin(S), rc = s7_pub_raw(S, p, n, wrote);

    s1_w_end(S, on);
    return rc;
}
/*  (Family 2b; dev-phase diagnostics, nRT, refusal paths only): the words the two publication refusals of the notes lacked.
 * S->kdp is NULL at EVERY publication (s7_run clears it after each stop-set run), so it cannot say whether the stop set's pre-check was armed
 * for the run that picked the row; pc_runs / pc_off count that per stream instead: the runs, and the runs with kdp == NULL, i.e. with
 * s7_pubchk (dust, GE pre-check,  admit) switched off. kdp is NULL only after s7_pend / the block loops saw a pending step that is not
 * written (tp3g_kd_step < 0: KD cap1 or a split refusal). By the source read (not run): every caller that goes on to publish that step
 * (s7_pub -> TP3G_KD_NONE -> !wrote) ends the stream at its own "KD cap1 at publication" / s7_inv site before any stop row of that step is
 * written, so an unarmed run does not by itself let a dust or GE row through; the counters make it visible if a run ever shows otherwise. */
/* the text: the piece that ends behind its cell, the pubchk counters and, where the pre-check is compiled, its calls and refusals of this stream */
static void s7_ge_text(const s7 *S, char *why, size_t cap, long c, int m, const tp3g_gebad *b)
{
    int n = snprintf(why, cap, "GE refused at publication: stored stop at row %ld (%d pieces) not written: piece %d ends %.3e "
                     "mm behind its cell %ld, cell_end %.12g mm x2 %.12g mm; pubchk off in %ld of %ld stop-set runs",
                     c, m, b->piece, b->x - b->end, b->cell, b->end, b->x, S->pc_off, S->pc_runs);

#ifdef TP3G_GE_PRECHECK
    if (n > 0 && (size_t)n < cap)
        snprintf(why + n, cap - (size_t)n, "; gepre calls %ld refused %ld", gepre_n[GP_PUB], gepre_ref[GP_PUB]);
#else
    (void)n;
#endif
}

/* the stored-stop row writer's one place for the no-crossing rule (tp3g_ge_row) on the row in S->w->tok from
 * the kd counters' declared state; 1 = refused: the stream ends there (s7_dead), never a row that crosses */
static int s7_ge(s7 *S, long c, int m)
{
    char why[384];
    tp3g_gebad b;

    if (!tp3g_ge_row(&S->r->kd, S->in->S1, S->in->ns1, S->w->tok, m, &b))
        return 0;
    s7_ge_text(S, why, sizeof(why), c, m, &b);
    s7_dead(S, why);
    return 1;
}

/* A lower bound on the first positive velocity root of a braking ramp.
 * If its minimum speed is positive, bound the time of zero acceleration
 * instead. Round the discriminant and root bracket outwards. */
static double s7_stop_ramp_end(double v, double a, double j)
{
    long double aa = nextafterl((long double)a * a, INFINITY);
    long double jv = nextafterl(2.0L * j * v, -INFINITY);
    long double d = nextafterl(aa - jv, INFINITY);
    long double t = -(long double)a / j;

    if (d >= 0.0L) {
        long double q = nextafterl(-(long double)a + nextafterl(sqrtl(d), INFINITY), INFINITY);
        t = 2.0L * v / q;
    }
    t = nextafterl(t, 0.0L);
    double h = (double)t;
    return h > t ? nextafter(h, 0.0) : h;
}

/* Fit the stored STOP from the exact published join. Shortening a ramp
 * to its first root can leave too much negative acceleration for rest.
 * In that case move the preceding braking endpoint back by a few binary64
 * time words and walk the new join. Both jerk words stay the same. */
static void s7_fit_stop_ramp(const s7 *S, const double w[3], tp3g_tok *t, int n)
{
    double s[3], join[3], end[3], lim[3];
    double h, hp, j, jp, xmax;
    const double rest_v = 1e-9, rest_a = 1e-6;                      /* tp3chk.c walk_end */

    if (!(S->in->v0 > 0.0) || n < 1 || !(t[n - 1].j > 0.0))
        return;
    memcpy(s, w, sizeof s);
    for (int k = 0; k < n - 2; k++)
        tp3_piece_eval(s[0], s[1], s[2], t[k].j, t[k].h, &s[0], &s[1], &s[2]);
    j = t[n - 1].j;
    h = t[n - 1].h;
    jp = n >= 2 ? t[n - 2].j : 0.0;
    hp = n >= 2 ? t[n - 2].h : 0.0;
    tp3_piece_eval(s[0], s[1], s[2], jp, hp, &join[0], &join[1], &join[2]);
    tp3_piece_eval(join[0], join[1], join[2], j, h, &end[0], &end[1], &end[2]);
    if (!(join[1] > 0.0 && join[2] < 0.0 && fabs(end[1]) <= rest_v && fabs(end[2]) <= rest_a))
        return;

    /* Use the checker's rounded first root for the original position extent. */
    long double d = (long double)join[2] * join[2] - 2.0L * j * join[1];
    double root = d > 0.0L ? (double)(2.0L * join[1] / (-(long double)join[2] + sqrtl(d))) : INFINITY;
    if (h <= root && end[1] >= 0.0 && end[2] <= 0.0)
        return;
    xmax = end[0];
    if (root < h) {
        double peak[3];
        tp3_piece_eval(join[0], join[1], join[2], j, root, &peak[0], &peak[1], &peak[2]);
        xmax = fmax(xmax, peak[0]);
    }

    /* Both pieces are braking, so their speed maximum is at the start
     * and their acceleration magnitude is largest at the join. Keep
     * the existing cell join position when moving the earlier endpoint.
     * The end acceleration must not be positive (tp3chk tests its sign). The
     * computed end speed can round below zero at the longest ramp time, so up
     * to 4 shorter binary64 times are tried too, with the same tests. */
    for (int k = 0; k <= 32; k++) {
        double fit[3], dt = fmin(h, s7_stop_ramp_end(join[1], join[2], j));
        for (int q = 0; q <= 4; q++, dt = nextafter(dt, 0.0)) {
            tp3_piece_eval(join[0], join[1], join[2], j, dt, &fit[0], &fit[1], &fit[2]);
            if (dt > 0.0 && fit[1] >= 0.0 && fit[1] <= rest_v && fit[2] <= 0.0 && fit[2] >= -rest_a &&
                fit[0] >= join[0] && fit[0] <= xmax && fit[0] <= S->in->env->end &&
                !tp3g_env_lim(S->in->env, k ? s[0] : join[0], fit[0], lim) &&
                (k ? s[1] : join[1]) <= lim[0] && -join[2] <= lim[1] &&
                (k ? fmax(j, -jp) : j) <= lim[2]) {
                if (k) {
                    t[n - 2].h = hp;
                    t[n - 2].lng = !tp3g_tok_is_short(jp, hp);
                }
                t[n - 1].h = dt;
                t[n - 1].lng = !tp3g_tok_is_short(j, dt);
                return;
            }
        }
        if (n < 2 || s[2] > 0.0 || jp > 0.0 || k == 32)          /* F2: a zero-jerk piece can give speed back too */
            break;
        double xj = join[0];
        hp = nextafter(hp, 0.0);
        tp3_piece_eval(s[0], s[1], s[2], jp, hp, &join[0], &join[1], &join[2]);
        if (!(hp >= TP3G_H_MIN && join[0] == xj))
            break;
    }
}

/* the fits aim at tab->s1end (the section end word less the margin, tp3g_stream7); this walk bounds them by
 * the declared word env->end. Walk tok[0..m-1] from w with tp3_piece_eval. 1 = no piece end beyond the word, no piece that starts at
 * or beyond it and no velocity-root position at or beyond it. */
static int rcl_end_walk(double end, const double w[3], const tp3g_tok *t, int m, double out[3])
{
    double x = w[0], v = w[1], a = w[2];
    int ok = x <= end;

    for (int k = 0; k < m; k++) {
        double j = t[k].j, h = t[k].h, r[2];
        int nr = 0;

        if (!(x < end))                                             /* no piece starts at or beyond the end word */
            ok = 0;
        if (j == 0.0) {
            if (a != 0.0)
                r[nr++] = -v / a;
        } else {
            long double d = (long double)a * a - 2.0L * j * v;
            if (d > 0.0L) {
                long double q = -(long double)a - copysignl(sqrtl(d), a);
                r[nr++] = (double)(q / j);
                r[nr++] = (double)(2.0L * v / q);
            }
        }
        for (int i = 0; i < nr; i++) {
            double xr, vr, ar;

            if (!(r[i] > 0.0 && r[i] < h))
                continue;
            tp3_piece_eval(x, v, a, j, r[i], &xr, &vr, &ar);
            /* the checker splits a piece at its velocity roots and each part is a window of its own (tp3chk.c
             * x4_cap_piece / x4_cap_interval), so a turn at or beyond the end word would start a part there: refused.
             * This replaces the former tests of the speed after a root that lies on the word: a turn on the word is
             * now refused whatever the speed after it. */
            if (!(xr < end))
                ok = 0;
        }
        tp3_piece_eval(x, v, a, j, h, &x, &v, &a);
        if (!(x <= end))
            ok = 0;
    }
    out[0] = x;
    out[1] = v;
    out[2] = a;
    return ok;
}

static int s7_end_walk(const s7 *S, const double w[3], const tp3g_tok *t, int m, double out[3])
{
    return rcl_end_walk(S->in->env->end, w, t, m, out);
}

#define RCL_NH 25                      /* binary64 neighbours of the closed-form duration on each side */
#define RCL_NJ 2                       /* and of the jerk word -a / h of each of them */

/* z moved by 0, +1, -1, +2, -2 .. binary64 steps for q = 0, 1, 2, 3, 4 .. */
static double rcl_near(double z, int q)
{
    const double to = (q & 1) ? INFINITY : -INFINITY;

    for (int u = (q + 1) / 2; u > 0; u--)
        z = nextafter(z, to);
    return z;
}

/* see tp3g_stream7.h. The construction is tp3_prod.c cf_land_exact's: for the last ramp entered at (vk, ak), vk ak < 0,
 * h0 = -2 vk / ak and j0 = -ak / h0 end at rest. Neighbouring words are tried for exact +0.0 / +0.0; else the first words inside the checker's
 * bounds that do not cross rest. No jerk above Jlim (no tolerance), never past the end word, never a state the words do not produce. */
int tp3g_rest_close(const double w[3], tp3g_tok *t, int m, double end, double Jlim, double B, double *vr, double *ar)
{
    double out[3], sk[3];
    int k;

    (void)rcl_walk(w, t, m, out, sk, &k);
    *vr = out[1];
    *ar = out[2];
    if (fabs(out[1]) <= TP3G_RCL_V && fabs(out[2]) <= TP3G_RCL_A)
        return 0;
    {
        const double zero = 0.0;
        double pre[3], h0;
        tp3g_tok old, best;
        int have = 0;

        if (!(fabs(out[1]) <= B && fabs(out[2]) <= TP3G_RCL_A))
            return -1;                                              /* above the rounding bound: a calculus error */
        if (k < 0 || !(sk[1] * sk[2] < 0.0) || !rcl_end_walk(end, w, t, k, pre))
            return -1;
        h0 = -2.0 * sk[1] / sk[2];
        old = t[k];
        best = old;
        for (int qh = 0; qh <= 2 * RCL_NH; qh++) {
            const double h = rcl_near(h0, qh);

            if (!(h > 0.0))
                continue;
            for (int qj = 0; qj <= 2 * RCL_NJ; qj++) {
                const double j = rcl_near(-sk[2] / h, qj);
                double e[3];

                if (!(fabs(j) <= Jlim && j * old.j > 0.0))
                    continue;
                t[k].j = j;
                t[k].h = h;
                t[k].lng = !tp3g_tok_is_short(j, h);
                if (!rcl_end_walk(end, sk, t + k, m - k, e))
                    continue;
                if (!memcmp(&e[1], &zero, sizeof zero) && !memcmp(&e[2], &zero, sizeof zero))
                    return 1;
                if (!have && fabs(e[1]) <= TP3G_RCL_V && fabs(e[2]) <= TP3G_RCL_A && e[1] * sk[1] >= 0.0 && e[2] * sk[2] >= 0.0) {
                    best = t[k];
                    have = 1;
                }
            }
        }
        t[k] = best;
        return have ? 1 : -1;
    }
}

int tp3g_rest_site(const tp3g_env *env, const double w[3], tp3g_tok *t, int m, double vsum, double vin, tp3g_rcl *o)
{
    double out[3], sk[3], lim[3], lo, hi, sum, Jlim = 0.0, vr, ar;
    int k, rc;

    sum = rcl_walk(w, t, m, out, sk, &k);
    o->hit = !(fabs(out[1]) <= TP3G_RCL_V && fabs(out[2]) <= TP3G_RCL_A);
    if (!o->hit)
#ifdef TP3G_P19_ON
        return s7_p19_rest_ok(w, t, m, NULL, NULL) ? 0 : -1;        /* untouched words stay only if the checker's own replay (chk_eval from the same seed) accepts them: ordinary, composed, tail and both creep passes end here */
#else
        return 0;
#endif
    lo = fmin(sk[0], out[0]);
    hi = fmin(fmax(sk[0], out[0]), env->end);
    if (lo <= hi && !tp3g_env_lim(env, lo, hi, lim))
        Jlim = lim[2];                                              /* else 0: every candidate is refused */
    o->v = out[1];
    o->a = out[2];
    o->B = fmax(TP3G_RCL_V, vin + 4.0 * 0x1p-53 * (vsum + sum));
    o->emx = env->end - out[0];
    rc = tp3g_rest_close(w, t, m, env->end, Jlim, o->B, &vr, &ar);
    o->lastj = k >= 0 ? t[k].j : 0.0;
    o->lasth = k >= 0 ? t[k].h : 0.0;
#ifdef TP3G_P19_ON
    if (rc >= 0 && !s7_p19_rest_ok(w, t, m, NULL, NULL))            /* the closed (or retained) words are validated with the checker's chk_eval from the same seed; else refused, as an unclosable stop */
        rc = -1;
#endif
    return rc;
}

void tp3g_rest_diag(int *nprint, const char *site, long row, int kind, const tp3g_rcl *o, int rc)
{
    if (nprint && (*nprint)++ >= TP3G_RCL_PRINT)
        return;
    fprintf(TP3G_ERR, "tp3g_s7: TP3_REST_FIT site %s row %ld kind %d v %a a %a B %a lastj %a lasth %a end_minus_x %a result %s\n",
            site, row, kind, o->v, o->a, o->B, o->lastj, o->lasth, o->emx, rc > 0 ? "fitted" : rc < 0 ? "refused" : "untouched");
}

/* |j| within the cell limit over the positions of one replacement piece */
static int s7_end_jerk_ok(const s7 *S, double x0, double x1, double j)
{
    double lim[3];

    return x0 <= x1 && !tp3g_env_lim(S->in->env, x0, x1, lim) && fabs(j) <= lim[2];
}

static void s7_end_diag(const s7 *S, int line, long row, double x)
{
    uint64_t eb, xb;

    memcpy(&eb, &S->in->tab->s1end, sizeof eb);
    memcpy(&xb, &x, sizeof xb);
    fprintf(TP3G_ERR, "TP3_LOG end fit none site tp3g_stream7.c:%d row %ld end_bits %016llx x_bits %016llx\n", line, row,
            (unsigned long long)eb, (unsigned long long)xb);
}

#define S7_END_EVALS 64                     /* shapes evaluated per fit call, all retries together */
#define S7_END_FIRST 40                     /* of these, the most the first stop solve may use */
#define S7_END_NU 0x1p-32                   /* mm/s, start value of the closing speed (rest bound 1e-9) */

typedef struct {
    double f;                               /* miss against the target position */
    double j[3], h[3], p1[3], p2[3], e[3];  /* pieces, state after piece 0, state before the closing piece, end state */
    int n;                                  /* number of pieces set */
} s7_shape;

/* One or two braking pieces from s to closing speed nu at zero acceleration. split <= 0: one piece;
 * else the first piece takes jerk j1 for the time split and the second is tangent to nu.
 * total < 0: stored stop, the closing piece is added by s7_end_accept (target p2 = end - margin).
 * total >= 0: play list, the closing zero-jerk piece keeps the list duration (head + pieces = total). */
static int s7_end_shape(const double s[3], double end, double split, double j1, double nu, double total, double head,
                        double margin, s7_shape *o)
{
    const double *p = s;
    double sum;

    o->n = 0;
    if (split > 0.0) {
        o->j[0] = j1;
        o->h[0] = split;
        tp3_piece_eval(s[0], s[1], s[2], j1, split, &o->p1[0], &o->p1[1], &o->p1[2]);
        p = o->p1;
        o->n = 1;
    }
    if (!(p[1] > nu && p[2] < 0.0))
        return 0;
    o->j[o->n] = (double)((long double)p[2] * p[2] / (2.0L * ((long double)p[1] - nu)));
    o->h[o->n] = -p[2] / o->j[o->n];
    if (!(o->h[0] >= TP3G_H_MIN && o->h[o->n] >= TP3G_H_MIN))
        return 0;
    tp3_piece_eval(p[0], p[1], p[2], o->j[o->n], o->h[o->n], &o->p2[0], &o->p2[1], &o->p2[2]);
    if (o->n == 0)
        memcpy(o->p1, o->p2, sizeof o->p1);
    o->n++;
    if (total < 0.0) {
        o->f = o->p2[0] - (end - margin);
        return 1;
    }
    sum = head;
    for (int q = 0; q < o->n; q++)
        sum += o->h[q];
    o->j[o->n] = 0.0;
    o->h[o->n] = total - sum;
    if (!(o->h[o->n] >= TP3G_H_MIN && sum + o->h[o->n] == total))
        return 0;
    tp3_piece_eval(o->p2[0], o->p2[1], o->p2[2], 0.0, o->h[o->n], &o->e[0], &o->e[1], &o->e[2]);
    o->n++;
    o->f = o->e[0] - end;
    return 1;
}

/* Complete and judge one shape: the end word bit for bit, rest bounds, cell jerk, no position beyond the end. */
static int s7_end_accept(const s7 *S, const double s[3], double total, s7_shape *o)
{
    const double end = S->in->tab->s1end;
    double out[3];
    tp3g_tok t[3];

    memset(t, 0, sizeof t);
    if (total < 0.0) {
        double h0, h;
        int u;

        if (!(o->p2[0] < end && o->p2[1] > 0.0))
            return 0;
        h0 = (end - o->p2[0]) / o->p2[1];
        for (u = 0; u < 3; u++) {
            h = u ? nextafter(h0, u == 1 ? INFINITY : 0.0) : h0;
            if (!(h >= TP3G_H_MIN && h <= 0.001))
                continue;
            tp3_piece_eval(o->p2[0], o->p2[1], o->p2[2], 0.0, h, &o->e[0], &o->e[1], &o->e[2]);
            if (o->e[0] == end)
                break;
        }
        if (u == 3)
            return 0;
        o->j[o->n] = 0.0;
        o->h[o->n] = h;
        o->n++;
    }
    if (o->e[0] != end || !(fabs(o->e[1]) <= 1e-9) || !(fabs(o->e[2]) <= (total < 0.0 ? 1e-6 : 1e-9)))
        return 0;
    for (int q = 0; q < o->n; q++) {
        t[q].j = o->j[q];
        t[q].h = o->h[q];
    }
    /* cell jerk limit over each braking piece; with one braking piece p1 == p2 */
    if (!s7_end_jerk_ok(S, s[0], o->p1[0], o->j[0]) || (o->n == 3 && !s7_end_jerk_ok(S, o->p1[0], o->p2[0], o->j[1])))
        return 0;
    return s7_end_walk(S, s, t, o->n, out);
}

/* two braking pieces that end exactly at rest on the section end word (no closing piece) */
static int s7_end_rest(const s7 *S, const double s[3], s7_shape *o)
{
    double out[3];
    tp3g_tok t[2];

    if (!(o->n == 2 && o->p2[0] == S->in->tab->s1end && o->p2[1] == 0.0 && o->p2[2] == 0.0))
        return 0;
    if (!s7_end_jerk_ok(S, s[0], o->p1[0], o->j[0]) || !s7_end_jerk_ok(S, o->p1[0], o->p2[0], o->j[1]))
        return 0;
    memset(t, 0, sizeof t);
    for (int q = 0; q < 2; q++) {
        t[q].j = o->j[q];
        t[q].h = o->h[q];
    }
    memcpy(o->e, o->p2, sizeof o->e);
    return s7_end_walk(S, s, t, 2, out);
}

/* the checker's x4 cap split (tp3chk x4_cap_piece) for one piece from s with j != 0: a part between its velocity
 * roots that has a positive speed but ends below its own start is enclosed outward and refused at the section end.
 * 1 = the piece has no such part. */
static int s7_end_nofall(const double s[3], double j, double h)
{
    double r[2], from = 0.0;
    long double d = (long double)s[2] * s[2] - 2.0L * j * s[1];
    int nr = 0;

    if (j != 0.0 && d > 0.0L) {
        long double q = -(long double)s[2] - copysignl(sqrtl(d), s[2]);

        r[0] = (double)(q / j);
        r[1] = (double)(2.0L * s[1] / q);
        if (r[0] > r[1]) {
            double swap = r[0];

            r[0] = r[1];
            r[1] = swap;
        }
        nr = 2;
    }
    for (int i = 0; i <= nr; i++) {
        double t1 = i < nr ? r[i] : h, x0, v0, a0, x1, v1, a1, ts = j < 0.0 ? -s[2] / j : 0.0;

        if (i < nr && !(r[i] > from && r[i] < h))
            continue;
        tp3_piece_eval(s[0], s[1], s[2], j, from, &x0, &v0, &a0);
        tp3_piece_eval(s[0], s[1], s[2], j, t1, &x1, &v1, &a1);
        if (x1 < x0 && (v0 > 0.0 || v1 > 0.0 || (j < 0.0 && ts > from && ts < t1 && tp3_piece_vpeak(s[1], s[2], j, ts) > 0.0)))
            return 0;
        from = t1;
    }
    return 1;
}

/* used when no exact fit exists and the stop reaches beyond the end word. One tangent piece from s to a closing
 * speed at or slightly below zero (inside the checker's rest and negative-speed bounds 1e-9) lands before the natural
 * landing, so the list rests at or before the end word. At most 45 shapes (5 closing speeds x 9 jerk words), no search. 1 = o is set. */
static int s7_end_under(const s7 *S, const double s[3], s7_shape *o)
{
    static const double nu[] = { 0.0, -0x1p-33, -0x1p-32, -0x1p-31, -0x1.ep-31 };
    static const int dj[] = { 0, 1, -1, 2, -2, 4, -4, 8, -8 };
    const double end = S->in->tab->s1end;
    s7_shape c;
    int have = 0;

    for (int i = 0; i < 5; i++) {
        s7_shape b;

        if (!s7_end_shape(s, end, 0.0, 0.0, nu[i], -1.0, 0.0, 0.0, &b))
            continue;
        for (int k = 0; k < 9; k++) {
            double out[3];
            tp3g_tok t;

            c = b;
            for (int q = dj[k]; q; q += q > 0 ? -1 : 1)
                c.j[0] = nextafter(c.j[0], q > 0 ? INFINITY : 0.0);
            c.h[0] = -s[2] / c.j[0];
            if (!(c.h[0] >= TP3G_H_MIN))
                continue;
            tp3_piece_eval(s[0], s[1], s[2], c.j[0], c.h[0], &c.p2[0], &c.p2[1], &c.p2[2]);
            if (!(c.p2[0] <= end && end - c.p2[0] <= 1e-9 && fabs(c.p2[1]) <= 1e-9 && fabs(c.p2[2]) <= 1e-6))
                continue;
            if (have && !(c.p2[0] > o->p2[0]))
                continue;
            memset(&t, 0, sizeof t);
            t.j = c.j[0];
            t.h = c.h[0];
            if (!s7_end_jerk_ok(S, s[0], c.p2[0], c.j[0]) || !s7_end_walk(S, s, &t, 1, out) || !s7_end_nofall(s, c.j[0], c.h[0]))
                continue;
            memcpy(c.p1, c.p2, sizeof c.p1);
            memcpy(c.e, c.p2, sizeof c.e);
            *o = c;
            have = 1;
            if (c.p2[0] == end)
                return 1;
        }
    }
    return have;
}

/* Direct solve of the last braking ramp (state s, jerk j0, duration H) onto the section end word.
 * Stage 1: one braking piece; the closing speed follows in closed form from the gap between the tangent
 * landing and the end word. Stage 2: two pieces, the first jerk by secant (the landing is monotone in it),
 * then single steps of the fine variable. No search grid; at most S7_END_EVALS shapes. 1 = o is set. */
static int s7_end_direct(const s7 *S, const double s[3], double j0, double H, double total, double head, int *evals, int limit,
                         s7_shape *o)
{
    static const double fr[] = { 0.5, 0.25, 0.75 };
    static const double mg[] = { 4.0, 32.0 };
    static const double ex[] = { 0.75, 0.25 };          /* stage 0 split points */
    const double end = S->in->tab->s1end, u = nextafter(end, INFINITY) - end;
    double jt, ht, g, den, p[3];

    if (!(s[1] > 0.0 && s[2] < 0.0 && u > 0.0))
        return 0;
    jt = (double)((long double)s[2] * s[2] / (2.0L * s[1]));
    ht = -s[2] / jt;
    tp3_piece_eval(s[0], s[1], s[2], jt, ht, &p[0], &p[1], &p[2]);
    g = end - p[0];
    /* stage 0, stored stop: two braking pieces to closing speed 0 that end on the word with v == 0 and a == 0 */
    for (int f = 0; total < 0.0 && f < 2; f++) {
        const double split = H * ex[f];
        double ja = j0, jb = j0 * (1.0 - 0x1p-20), slope = 0.0, step;
        s7_shape a, b;
        int ga, gb;

        if (*evals + 2 > limit)
            break;
        ga = s7_end_shape(s, end, split, ja, 0.0, total, head, 0.0, &a);
        gb = s7_end_shape(s, end, split, jb, 0.0, total, head, 0.0, &b);
        *evals += 2;
        for (int it = 0; it < 5 && ga && gb && b.f != a.f && *evals < limit; it++) {
            double jn;

            slope = (b.f - a.f) / (jb - ja);
            jn = jb - b.f / slope;
            ja = jb;
            a = b;
            jb = jn;
            gb = s7_end_shape(s, end, split, jb, 0.0, total, head, 0.0, &b);
            (*evals)++;
            if (gb && fabs(b.f) <= u)
                break;
        }
        if (!ga || !gb)
            continue;
        step = nextafter(fabs(jb), INFINITY) - fabs(jb);
        if (slope != 0.0 && u / fabs(slope) > step)
            step = u / fabs(slope);
        for (int k = 0; k < 3 && *evals < limit; k++) {
            const int d = (k & 1) ? (k + 1) / 2 : -(k / 2);

            (*evals)++;
            if (s7_end_shape(s, end, split, jb + d * step, 0.0, total, head, 0.0, o) && s7_end_rest(S, s, o))
                return 1;
        }
    }
    /* d(end position)/d(closing speed): total - head - 2 ht / 3 (play); closing time 5e-4 s + ht / 3 (stop) */
    den = total >= 0.0 ? total - head - ht / 1.5 : 5e-4 + ht / 3.0;
    if (g > 0.0 && den > 0.0)
        for (int k = 0; k < 17; k++) {
            int d = (k & 1) ? (k + 1) / 2 : -(k / 2);
            double nu = g / den + d * 0.25 * u / den;

            if (!(nu > 0.0 && nu <= 1e-9))
                continue;
            if (*evals >= limit)
                return 0;
            (*evals)++;
            if (s7_end_shape(s, end, 0.0, 0.0, nu, total, head, 0.0, o) && s7_end_accept(S, s, total, o))
                return 1;
        }
    for (int f = 0; f < 3; f++)
        for (int m = 0; m < (total < 0.0 ? 2 : 1); m++) {
            const double split = H * fr[f], margin = total < 0.0 ? mg[m] * u : 0.0;
            double ja = j0, jb = j0 * (1.0 - 0x1p-20), slope = 0.0, step, dnu;
            s7_shape a, b;
            int ga, gb;

            if (*evals + 2 > limit)
                return 0;
            ga = s7_end_shape(s, end, split, ja, S7_END_NU, total, head, margin, &a);
            gb = s7_end_shape(s, end, split, jb, S7_END_NU, total, head, margin, &b);
            *evals += 2;
            if (!ga || !gb)
                continue;
            for (int it = 0; it < 5; it++) {
                double jn;

                if (b.f == a.f || *evals >= limit)
                    break;
                slope = (b.f - a.f) / (jb - ja);
                jn = jb - b.f / slope;
                ja = jb;
                a = b;
                jb = jn;
                gb = s7_end_shape(s, end, split, jb, S7_END_NU, total, head, margin, &b);
                (*evals)++;
                if (!gb || fabs(b.f) <= u)
                    break;
            }
            if (!gb)
                continue;
            step = nextafter(fabs(jb), INFINITY) - fabs(jb);
            if (slope != 0.0 && u / fabs(slope) > step)
                step = u / fabs(slope);
            dnu = total >= 0.0 ? 0.5 * u / b.h[b.n - 1] : 0.0;     /* play: the closing speed is the fine variable */
            for (int k = 0; k < (total < 0.0 ? 9 : 17); k++) {
                int d = (k & 1) ? (k + 1) / 2 : -(k / 2);

                if (k) {
                    if (*evals >= limit)
                        return 0;
                    (*evals)++;
                }
                if (s7_end_shape(s, end, split, total >= 0.0 ? jb : jb + d * step, total >= 0.0 ? S7_END_NU + d * dnu : S7_END_NU,
                                 total, head, margin, o) && s7_end_accept(S, s, total, o))
                    return 1;
            }
        }
    return 0;
}

static void s7_end_put(tp3g_tok *t, double j, double h)
{
    t->j = j;
    t->h = h;
    t->lng = !tp3g_tok_is_short(j, h);
}

/* A stored stop that reaches the section end: keep it when it already ends on the exact word with no
 * piece beyond. Else replace its trailing braking ramp (the last one or two pieces with j > 0). If the
 * ramp from its start state already passes the word, the piece before it is shortened by the overrun
 * divided by its end speed. A stop ending more than 1e-9 short is not a section-end stop. */
/* the checker's cell walk of a stored stop (tp3chk.c walk_piece, G_GE) over the words t from the step end w, where its cursor stands in cell ck (tp3g_kd.ck of the chain after the
 * step): no piece ends past the cell of its cursor */
static int s7_end_cells_ok(const s7 *S, long ck, const double w[3], const tp3g_tok *t, int m)
{
    const double *s1 = S->in->S1;
    double x = w[0], v = w[1], a = w[2];

    for (int q = 0; q < m; q++) {
        double x2, v2, a2;

        chk_eval(x, v, a, t[q].j, t[q].h, &x2, &v2, &a2);
        if (!(x2 <= s1[ck] + CHK_EPS))
            return 0;
        if (ck + 1 < S->in->ns1 && x2 >= s1[ck] - CHK_EPS)
            ck++;
        x = x2; v = v2; a = a2;
    }
    return 1;
}

static int s7_fit_stop_end(s7 *S, long c, const double w[3], tp3g_tok *t, int m, int quiet)
{
    const double end = S->in->tab->s1end;
    double o[3], s[3], H = 0.0;
    s7_shape sh;
    int k = m, ok, got, evals = 0, cut = 0;
    double hk;                                                       /* the length of the piece before the ramp (number kh - 1): put back when there is no room for the fit */
    int kh;

    ok = s7_end_walk(S, w, t, m, o);
    if (m < 1 || (ok && (o[0] == end || end - o[0] > 1e-9)))
        return m;
    while (k > 0 && m - k < 2 && t[k - 1].j > 0.0) H += t[--k].h;
    for (; k < m && S->in->ns1 >= 2 && (s7_end_walk(S, w, t, k, s), s[0] < S->in->S1[S->in->ns1 - 2] - 1e-9); cut = 1) H -= t[k++].h;   /* the fit starts at or beyond the last row edge: the no-crossing cut on it stays */
    if (end - o[0] > 1e-9 || (k == m && ok)) {
        if (!quiet) s7_end_diag(S, __LINE__, c, o[0]);
        return m;
    }
    s7_end_walk(S, w, t, k, s);
    kh = k;
    hk = k > 0 ? t[k - 1].h : 0.0;
    got = k < m && s7_end_direct(S, s, t[k].j, H, -1.0, 0.0, &evals, S7_END_FIRST, &sh);
    if (!got && !cut && k < m && k > 0 && s[1] > 0.0 && s[2] < 0.0) {   /* cut: the piece before ends on the row edge, it keeps its length */
        static const double mg[] = { 4.0, 16.0, 64.0 };
        const double u = nextafter(end, INFINITY) - end, hp = t[k - 1].h;
        double jt = (double)((long double)s[2] * s[2] / (2.0L * s[1])), p[3], s2[3];

        tp3_piece_eval(s[0], s[1], s[2], jt, -s[2] / jt, &p[0], &p[1], &p[2]);
        for (int i = 0; i < 3 && !got; i++) {
            double hn = hp - (p[0] - (end - mg[i] * u)) / s[1];

            if (!(hn >= TP3G_H_MIN && hn < hp))
                continue;
            t[k - 1].h = hn;
            s7_end_walk(S, w, t, k, s2);
            /* 6: a shorter piece before a start on the last cell edge moves the fit back across it */
            if (S->in->ns1 >= 2 && s2[0] < S->in->S1[S->in->ns1 - 2] - 1e-9 && !(s[0] < S->in->S1[S->in->ns1 - 2] - 1e-9)) {
                t[k - 1].h = hp;
                continue;
            }
            got = s7_end_direct(S, s2, t[k].j, H, -1.0, 0.0, &evals, S7_END_EVALS, &sh);
            if (got)
                t[k - 1].lng = !tp3g_tok_is_short(t[k - 1].j, hn);
            else
                t[k - 1].h = hp;
        }
    }
    /* no exact fit and the stop reaches beyond the end: rest at or before the end word instead. Replace the
     * braking ramp from its start; if that start admits no such piece, from each later piece of the ramp. A list with no
     * trailing braking piece (k == m: it closes with a zero-jerk piece) is replaced from up to three pieces back. */
    for (int from = k < m ? k : m > 3 ? m - 3 : 0; !got && !ok && from < m && from < TP3G_CAP2; from++) {
        double sf[3];

        if (!s7_end_walk(S, w, t, from, sf))
            break;
        if (S->in->ns1 - TP3G_ROW_LO(S->in->env) >= 2 && !(from > 0 ? sf[0] >= S->in->S1[RR_IDX(S->in->ns1 - 2, S->in->env->slot_mask)] - 1e-9
                                          : sf[0] >  S->in->S1[RR_IDX(S->in->ns1 - 2, S->in->env->slot_mask)] + 1e-9))
            continue;                       /* one unsplit piece from here would cross the last cell edge */
        if (s7_end_under(S, sf, &sh)) {
            got = 1;
            k = from;
        }
    }
    /* a list that rests at or before the end word inside the rest bounds needs no replacement */
    if (!got && ok && fabs(o[1]) <= 1e-9 && fabs(o[2]) <= 1e-6)
        return m;
    if (!got || k + sh.n > TP3G_CAP2) {
        if (kh > 0 && t[kh - 1].h != hk) {                           /* no room for the fit: the shortened piece gets its length back */
            t[kh - 1].h = hk;
            t[kh - 1].lng = !tp3g_tok_is_short(t[kh - 1].j, hk);
        }
        if (!quiet) s7_end_diag(S, __LINE__, c, o[0]);
        return m;
    }
    for (int q = 0; q < sh.n; q++)
        s7_end_put(&t[k + q], sh.j[q], sh.h[q]);
    return k + sh.n;
}

/* The fit for a row writer. With the  nominal chain ready the fitted words must pass the same
 * published-word check as the stop they replace; else the unfitted words stay (the checker judges them). */
static int s7_fit_stop_guarded(s7 *S, const tp3g_kd *kd, long c, const double w[3], tp3g_tok *t, int m, int quiet)
{
    (void)kd;
    return s7_fit_stop_end(S, c, w, t, m, quiet);
}

/* The end fit can leave a positive end acceleration: run the ramp fit again on its
 * result. Undone when the end walk breaks or an exact section-end landing moves. */
static void s7_fit_stop_sign(s7 *S, const double w[3], tp3g_tok *t, int m)
{
    double o0[3], o1[3];
    tp3g_tok last, prev;
    int ok0, ok1;

    if (!(S->in->v0 > 0.0) || m < 1)
        return;
    last = t[m - 1];
    prev = t[m >= 2 ? m - 2 : 0];
    ok0 = s7_end_walk(S, w, t, m, o0);
    s7_fit_stop_ramp(S, w, t, m);
    ok1 = s7_end_walk(S, w, t, m, o1);
    if ((ok0 && !ok1) || (o0[0] == S->in->tab->s1end && o1[0] != o0[0])) {
        if (m >= 2)
            t[m - 2] = prev;
        t[m - 1] = last;
    }
}

/* would the row writer's stop from w (tokens t[0..m-1], kd the chain after the row) pass s7_end_walk? Runs the writer's steps on a
 * COPY, quiet: the GE step (counters restored), the ramp fit (ramp = 1: s7_write_ck and s7_comp_write) and the guarded end fit.
 * 1 = admit (a row GE refuses stays GE's to judge), 0 = the writer would store a stop that fails the walk. No committed state is written. */
static tp3g_tok admit_tok[TP3G_S7_TOK];

/* nothing to close: the walked end is inside the bounds, or the  proven words stay as they are (only if the checker's exact rest replay accepts them;
 * and on the other rows too, the checker's replay is the same test, from the same seed) */
static int s7_rcl_clean(const s7 *S, const double w[3], const tp3g_tok *t, int m, const double out[3])
{
    (void)w;
    (void)t;
    (void)m;
    (void)S;
#ifdef TP3G_P19_ON
    if (!s7_p19_rest_ok(w, t, m, NULL, NULL))                       /* the walk above is tp3_piece_eval's; the checker's chk_eval has the last word (same expression: equal in every run, proved by the RC1 control) */
        return 0;
#endif
    return fabs(out[1]) <= TP3G_RCL_V && fabs(out[2]) <= TP3G_RCL_A;
}

/* at a publication site: 1 = go on (words at rest or refitted), 0 = refused, the stream is dead */
static int s7_rcl_write(s7 *S, long c, int kind, const char *site, const double w[3], tp3g_tok *t, int m)
{
    tp3g_rcl o = { 0 };
    int rc;
#ifdef TP3G_P19_ON
    const double *sd = s7_p19_seed(S, w);                           /* the checker's step end, the state its stop walk starts from (= w while the chain is open and in step with the declared state) */
#else
    const double *sd = w;
#endif

    rc = tp3g_rest_site(S->in->env, sd, t, m, S->rcl_vsum, 0.0, &o);
    if (rc > 0 && !s7_end_cells_ok(S, S->r->kd.ck, sd, t, m))       /* the close has changed the last words: walked once more */
        rc = -1;
    if (o.hit)
        tp3g_rest_diag(rc < 0 ? NULL : &S->rcl_n, site, c, kind, &o, rc);
    if (rc < 0) {
        s7_dead(S, "rest close refused at publication: the stored stop does not end at rest (TP3_REST_FIT line)");
        return 0;
    }
    return 1;
}

/*  in the dry run of the writer (admit = publish): the same close on the copy, after s7_fin_fit. 0 = would be refused.
 * vsum = the rounding scale after the pending steps, what s7_pub leaves in rcl_vsum before the writer's close (-DTP3_MUTANT_P17_OFF keeps the Base v6 read of S->rcl_vsum: control only) */
#define S7_DRY_VSUM(S, v) (v)
static int s7_rcl_dry(s7 *S, long c, long ck, const double w[3], tp3g_tok *t, int m, double vsum)   /* ck = the checker's cell at w */
{
    double out[3];
    tp3g_rcl o = { 0 };
    int rc;

    (void)vsum;
    (void)s7_end_walk(S, w, t, m, out);
    if (s7_rcl_clean(S, w, t, m, out))
        return 1;
    rc = tp3g_rest_site(S->in->env, w, t, m, S7_DRY_VSUM(S, vsum), 0.0, &o);
    if (rc > 0 && !s7_end_cells_ok(S, ck, w, t, m))
        rc = -1;
    if (o.hit)
        tp3g_rest_diag(&S->rcl_ndry, "admit", c, -1, &o, rc);
    return rc >= 0;
}

#include "tp3chk_eval.h"                                            /* chk_p2_dense, the checker's own predicate (include-guarded; no header change) */
#define TP3G_P17_ON 1
/* stored-stop piece density, producer side. The checker (tp3chk.c:1175-1180) takes mx = max(pieces ending in [0, 1 ms], the largest count in any
 * half-open window (t - P, t]) over the stored stop's cumulative ends and refuses mx > 489 (CG_P2DENSE) and mx > floor(P_ns / 10000) + 2 (CG_XING). This is the same predicate on the same
 * final (j, h) words, called at every publication of a stored stop (ordinary and composed: the dry pass s7_fit_stop_admit and the writes s7_write_ck / s7_comp_write; creep: both passes of
 * tp3g_section.c). P_ns = the pinned servo period, tp3g_p17_period_ns (set once by the planner from the servo period it already reads); it is NOT the stop period N. P's double is built exactly
 * as the checker builds it (-P: us * 1e-6; --period-ns: ns / 1e9). -DTP3_MUTANT_P17_OFF = the Base v6 behaviour (control only).
 * P_ns == 0 is not "no check": a nonempty stop is refused without a validated period (tp3g_p17_period_valid), and the direct non-RT publishing entries refuse before any callback.
 * the list cap of the producer (TP3G_CAP2, 512) is at most the checker's (CHK_P2_MAXP, 520), proved at compile time; a longer list is refused here, never clipped as chk_p2_dense clips it. */
uint64_t tp3g_p17_period_ns;
long tp3g_p17_calls[TP3G_P17_NSITE], tp3g_p17_refused[TP3G_P17_NSITE], tp3g_p17_skipped[TP3G_P17_NSITE];   /* per call site: checks made, refusals, checks proved by the piece count alone; diagnostics and controls only */
uint32_t tp3g_p17_maxmx[TP3G_P17_NSITE];                            /* per call site: the largest count evaluated */
_Static_assert(TP3G_CAP2 <= CHK_P2_MAXP, "the producer's list cap must not exceed the checker's chk_p2_dense list cap");
int tp3g_p17_period_valid(void)
{
#ifdef TP3G_P17_ON
    return tp3g_p17_period_ns != 0u && tp3g_p17_period_ns < 1000000000u;   /* the range tp3planner.c accepts (pns < 10^9; 0 = missing or refused) */
#else
    return 1;
#endif
}
int tp3g_p17_dense_ok(int site, const tp3g_tok *t, int m, uint32_t *mx_out, uint32_t *bound_out)
{
#ifdef TP3G_P17_ON
    uint64_t w[2u * CHK_P2_MAXP];
    uint32_t cfirst = 0u, mx, bound, lim;
    double P;
    int k;

    if (mx_out)
        *mx_out = 0u;
    if (bound_out)
        *bound_out = 0u;
    if (m < 1)
        return 1;                                                   /* an empty list has no piece end to count */
    tp3g_p17_calls[site]++;
    if (!tp3g_p17_period_valid()) {                                 /* no validated period: a nonempty stop cannot be judged, fail closed */
        tp3g_p17_refused[site]++;
        return 0;
    }
    bound = (uint32_t)(tp3g_p17_period_ns / 10000u + 2u);
    if (bound_out)
        *bound_out = bound;
    if (m > (int)CHK_P2_MAXP) {                                     /* longer than the checker's list: refused, not clipped */
        if (mx_out)
            *mx_out = (uint32_t)m;
        tp3g_p17_refused[site]++;
        return 0;
    }
    lim = bound < CHK_P2_DENSE_MAX ? bound : CHK_P2_DENSE_MAX;
    if ((uint32_t)m <= lim) {                                       /* a count of piece ends cannot exceed the count of pieces: within the bound, nothing to evaluate (mx_out stays 0) */
        tp3g_p17_skipped[site]++;
        return 1;
    }
    for (k = 0; k < m; k++) {
        w[2 * k] = chk_dbits(t[k].j);
        w[2 * k + 1] = chk_dbits(t[k].h);
    }
    P = tp3g_p17_period_ns % 1000u == 0u ? (double)(tp3g_p17_period_ns / 1000u) * 1e-6 : (double)tp3g_p17_period_ns / 1000000000.0;
    /* cppcheck-suppress uninitvar ; false: m is above lim here, so the loop above has filled w */
    mx = chk_p2_dense(w, (uint32_t)m, P, &cfirst);
    if (cfirst > mx)
        mx = cfirst;
    if (mx_out)
        *mx_out = mx;
    if (mx > tp3g_p17_maxmx[site])
        tp3g_p17_maxmx[site] = mx;
    if (mx > CHK_P2_DENSE_MAX || mx > bound) {
        tp3g_p17_refused[site]++;
        return 0;
    }
#else
    (void)site;
    (void)t;
    (void)m;
    (void)mx_out;
    (void)bound_out;
#endif
    return 1;
}

/* 1 = the stored stop t[0 .. m - 1] is within the P17 bound; 0 = over it, with the refusal text in why when it is not NULL (site = a TP3G_P17_S_* value) */
static int s7_p17_ok(int site, long c, const tp3g_tok *t, int m, char *why, size_t cap)
{
    static const char *const nm[TP3G_P17_NSITE] = { "admit", "write_ck", "comp_write", "creep_dry", "creep_row", "tail" };
    uint32_t mx, bound;

    if (tp3g_p17_dense_ok(site, t, m, &mx, &bound))
        return 1;
    if (why) {
        if (!tp3g_p17_period_valid())
            snprintf(why, cap, "P17 PUB_DENSE %s row %ld: no validated servo period (P_ns %llu), a stored stop of %d pieces cannot be judged", nm[site], c, (unsigned long long)tp3g_p17_period_ns, m);
        else if (m > (int)CHK_P2_MAXP)
            snprintf(why, cap, "P17 PUB_DENSE %s row %ld: a stored stop of %d pieces is longer than the checker's list cap %u", nm[site], c, m, (unsigned)CHK_P2_MAXP);
        else
            snprintf(why, cap, "P17 PUB_DENSE %s row %ld: %u stored-stop piece ends in the worst window (first 1 ms or P) of %d pieces, bound min(%u, floor(%llu / 10000) + 2 = %u)", nm[site], c, mx, m,
                     (unsigned)CHK_P2_DENSE_MAX, (unsigned long long)tp3g_p17_period_ns, bound);
    }
    return 0;
}

/* limits axis by axis: a stored stop was judged word for word. Words a fit has rewritten since are judged again: by the judge of the axes, and by the rule for prompt stops as the checker asks it (from 23 ms on, with
 * the rows from its cell ck at the step end to the one in which the stop ends); refused, the judged words stay */
static int s7_fin_axes_ok(s7 *S, long ck, const double w[3], const tp3g_tok *t, int m)
{
    static tp3g_pc pc[TP3G_CAP2];
    static chk_cell_t cell[TP3G_CAP2];
    static uint64_t wd[2 * TP3G_CAP2];
    const tp3g_env *env = S->in->env;
    double x = w[0], v = w[1], a = w[2];
    int nc = 0, prompt;

    if (!S->ax)
        return 1;
    if (m > TP3G_CAP2)
        return 0;
    for (int i = 0; i < m; i++) {
        pc[i] = (tp3g_pc){ .j = t[i].j, .h = t[i].h };
        wd[2 * i] = chk_dbits(t[i].j);
        wd[2 * i + 1] = chk_dbits(t[i].h);
        chk_eval(x, v, a, t[i].j, t[i].h, &x, &v, &a);
    }
    for (long k = ck; k < S->in->ns1; k++) {                         /* at most the words a stop may have: each row it touches is one of them at least */
        if (nc == TP3G_CAP2)
            return 0;
        cell[nc++] = (chk_cell_t){ env->s0[k], env->s1[k], env->V[k], env->A[k], env->J[k] };
        if (env->s1[k] > x + CHK_EPS)
            break;
    }
    chk_p2_axes = 1;
    prompt = chk_p2_tick(cell, nc, w[0], w[1], w[2], wd, (uint32_t)m, 23 * CHK_P2_T) == CHK_P2_OK;
    chk_p2_axes = 0;
    return prompt && tp3g_axis_ok(S->ax, w, NULL, 0, w, pc, m);
}

/* the writer's word finalization after its GE step, ONE function for the writers (quiet 0) and the dry passes (quiet 1): ramp fit, guarded end fit, sign fit (the rest close follows it) */
static void s7_fin_fit(s7 *S, const tp3g_kd *kd, long c, const double w[3], tp3g_tok *t, int *m, int quiet)
{
    const int m0 = *m, k0 = m0 > 4 ? m0 - 4 : 0;
    tp3g_tok keep[4];                                                /* the proved words the fits may rewrite: the end fit from m - 3 on, the sign fit from one before its result */

    if (m0 > 0)
        memcpy(keep, &t[k0], (size_t)(m0 - k0) * sizeof(*t));

    s7_fit_stop_ramp(S, w, t, *m);
    *m = s7_fit_stop_guarded(S, kd, c, w, t, *m, quiet);
    s7_fit_stop_sign(S, w, t, *m);
    if (m0 > 0 && (*m != m0 || memcmp(keep, &t[k0], (size_t)(m0 - k0) * sizeof(*t))) && !(s7_end_cells_ok(S, kd->ck, w, t, *m) && s7_fin_axes_ok(S, kd->ck, w, t, *m))) {   /* judged once, after the last fit; refused: the proved words stay */
        memcpy(&t[k0], keep, (size_t)(m0 - k0) * sizeof(*t));
        *m = m0;
        if (!quiet) s7_end_diag(S, __LINE__, c, w[0]);
    }
}

static tp3g_tok fin_tok[TP3G_S7_TOK];                               /* the dry pass's scratch copy of the post-GE words, finalized for the P17 judgement */
#define S7_P17_GROW ((int)(sizeof(((s7_shape *)0)->j) / sizeof(double)) - 1)   /* the end fit replaces from a piece k <= m - 1 by at most 3 pieces; every other finalization step edits the words in place */

/* 1 = the finalization of a list of m post-GE pieces can end above the P17 bound (a count of piece ends cannot exceed the final count of pieces, <= m + S7_P17_GROW); 0 = it cannot, nothing to judge */
static int s7_p17_need(int m)
{
#ifdef TP3G_P17_ON
    uint32_t lim;

    if (!tp3g_p17_period_valid() || m > (int)CHK_P2_MAXP - S7_P17_GROW)
        return 1;                                                   /* judged: tp3g_p17_dense_ok refuses what cannot be judged */
    lim = (uint32_t)(tp3g_p17_period_ns / 10000u + 2u);
    if (lim > CHK_P2_DENSE_MAX)
        lim = CHK_P2_DENSE_MAX;
    return (uint32_t)(m + S7_P17_GROW) > lim;
#else
    (void)m;
    return 0;
#endif
}

/* 1 = the stored stop the writer will serialize from the post-GE words t[0 .. m - 1] is within the P17 bound. w = the stop's start state, kd = the chain after the row, vsum = the rounding scale
 * after the row (the pending steps' post-step state, what rcl_vsum is when the writer closes). The same finalization as the writers (s7_fin_fit, then the rest close) on t, a scratch copy: no state is written.
 * A close the writer would refuse is not P17's to judge here (the writer refuses it as before): 1. 0 = over the bound, with the refusal text in why when it is not NULL */
static int s7_p17_final(s7 *S, const tp3g_kd *kd, long c, const double w[3], tp3g_tok *t, int m, double vsum, int site, char *why, size_t cap)
{
    tp3g_rcl o = { 0 };

    s7_fin_fit(S, kd, c, w, t, &m, 1);
        if (tp3g_rest_site(S->in->env, w, t, m, vsum, 0.0, &o) < 0)
            return 1;
    return s7_p17_ok(site, c, t, m, why, cap);
}

/* realtime plays a stored stop in whole ms, and what is left behind each of them is a stored stop again: its first ms is judged like that of every other one. So every ms of a new stop has to keep the bound, else the
 * generator could follow it into a rest it may not write. An end within 1 ns of the border of two ms counts in both. When a rest is written its end is fitted again (s7_fin_fit): up to S7_P17_GROW pieces more, in place of
 * the last four at most, so every ms these four touch keeps room for them */
static int s7_p17_rests(const tp3g_tok *t, int m)
{
    const double T = CHK_P2_T, d = 1e-9;
    const uint32_t bound = (uint32_t)(tp3g_p17_period_ns / 10000u + 2u);
    double at = 0.0, fit = 0.0;
    uint32_t n = 0u, next = 0u;
    long ms = 0, last;
    int k;

    if (tp3g_p17_period_ns >= 1000000u)
        return 1;                                                   /* the count in any window of one period covers it */
    for (k = 0; k < m - 4; k++)
        fit += t[k].h;
    last = fit > d ? (long)((fit - d) / T) : 0;                     /* the ms in which the last four begin */
    for (k = 0; k < m; k++) {
        long a, b;

        at += t[k].h;
        a = at > d ? (long)((at - d) / T) : 0;
        b = (long)((at + d) / T);
        if (a > ms) {
            if (ms > 0 && n + (ms >= last ? (uint32_t)S7_P17_GROW : 0u) > bound)
                return 0;
            n = a == ms + 1 ? next : 0u;
            next = 0u;
            ms = a;
        }
        n++;
        next += b > a;
    }
    return ms == 0 || (n + (uint32_t)S7_P17_GROW <= bound && next + (uint32_t)S7_P17_GROW <= bound);
}

static int s7_fit_stop_admit(s7 *S, long c, const tp3g_kd *kd, const double w[3], const tp3g_tok *t, int m, double vsum)
{
    double out[3];
    int fin, fm;

    if (m < 1 || m > TP3G_S7_TOK) {
        return 1;                                                   /* not a token list: publication's own paths decide */
    }
    memcpy(admit_tok, t, sizeof(*t) * (size_t)m);
    fm = m;                                                         /* the words as cut are kept; the P17 judgement is on the words the WRITER serializes (s7_p17_final), not on the walk's */
    if ((fin = s7_p17_need(m)))
        memcpy(fin_tok, admit_tok, sizeof(*t) * (size_t)m);
    if (!(s7_end_walk(S, w, admit_tok, m, out) && s7_rcl_clean(S, w, admit_tok, m, out))) {
        s7_fin_fit(S, kd, c, w, admit_tok, &m, 1);                  /* the writer's own finalization */
        if (!s7_rcl_dry(S, c, kd->ck, w, admit_tok, m, vsum))
            return 0;
        if (!s7_end_walk(S, w, admit_tok, m, out))
            return 0;
    }
    return !fin || (s7_p17_final(S, kd, c, w, fin_tok, fm, vsum, TP3G_P17_S_ADMIT, NULL, 0) && s7_p17_rests(t, fm));
}

/* the tail row (the remainder tailpc[0 .. nr - 1] of the last proved stop after its first tick cut1[0 .. nf - 1]) is the one stored-stop producer no stop-set pass judges, and the full stop's acceptance
 * does not carry over to its remainder (the ends after the cut move into the first millisecond). Before the tail step is published (s7_pub reaches the stream sink): the words the writer will serialize for the
 * remainder, on the pending chain (the first tick published, its post-step rounding scale), through the same finalization as the writer, judged by the P17 bound. 1 = within it or not judged here (the pending chain
 * cannot be built, or publication's own paths refuse the row), 0 = over it, with the refusal text in why. No state is written; S->kdp / kdp_vsum are as before. */
static int s7_tail_p17(s7 *S, const tp3g_pc *cut1, int nf, const tp3g_pc *tailpc, int nr, long row, char *why, size_t cap)
{
#ifdef TP3G_P17_ON
    tp3g_kd tkd, kdc;
    const tp3g_kd *pend;
    const double keepv = S->kdp_vsum;
    double w[3], vsum;
    int okr = 0, m;

    if (nr <= 0)
        return 1;
    pend = s7_pend(S, &tkd, cut1, nf);
    vsum = S->kdp_vsum;
    S->kdp_vsum = keepv;
    if (!pend)
        return 1;
    kdc = *pend;
    m = tp3g_kd_row(&kdc, S->in->S1, S->in->ns1, kdc.xd[0], kdc.xd[1], kdc.xd[2], tailpc, nr, S->w->dtok, S->w->dscr, TP3G_S7_TOK, &okr, w);
    if (m < 1 || !okr || m > TP3G_S7_TOK)
        return 1;
    memcpy(fin_tok, S->w->dtok, sizeof(*fin_tok) * (size_t)m);
    if (tp3g_ge_row(&kdc, S->in->S1, S->in->ns1, fin_tok, m, NULL))
        return 1;                                                   /* the no-crossing rule refuses the row: s7_ge's to judge */
    if (!s7_p17_need(m))
        return 1;
    return s7_p17_final(S, &kdc, row, w, fin_tok, m, vsum, TP3G_P17_S_TAIL, why, cap);
#else
    (void)S; (void)cut1; (void)nf; (void)tailpc; (void)nr; (void)row; (void)why; (void)cap;
    return 1;
#endif
}

/* the first piece of a stored-stop list (any position) that is not a lawful duration (finite, >= 2^-200 s), else -1.
 * A piece of [2^-200 s, 1 ns) is accepted and counted at publication (tp3_prod.c sk_branch) */
static int s7_dust_at(const tp3g_tok *t, int m)
{
    int k;

    for (k = 0; k < m; k++)
        if (!tp3_h_valid(t[k].h)) {
            tp3g_hfloor_refused++;
            return k;
        }
    return -1;
}

/* M:1153-1177 write_ck (the candidate log, P33, not ported) */
#define s7_write_ck s7_write_ck_raw                                 /* the wrapper below times the row commit outside a block commit */
/* a branch's preparation, everything the writer does before the sink: *mo >= 0 = the *mo words in w->tok, declared at w, are admitted; *mo = -1 = refused (dead set). Nonzero = invalid */
static int s7_write_prep(s7 *S, long c, double x, double v, double a, const tp3g_s7rec *rec, int kind, int *mo, double w[3])
{
    int okr = 0, m;
    char why[400];

    *mo = -1;
    m = tp3g_kd_row(&S->r->kd, S->in->S1, S->in->ns1, x, v, a, rec->pc, rec->n, S->w->tok, S->w->scr, TP3G_S7_TOK, &okr, w);
    if (m < 0)
        return s7_inv(S->r, m == -1 ? TP3G_S7I_DEF : TP3G_S7I_SPLIT);
    if (!okr) {
        int ns = tp3g_nsplit(S->in->S1, S->in->ns1, x, v, a, rec->pc, rec->n, NULL);
        if (ns < 0)
            return s7_inv(S->r, TP3G_S7I_SPLIT);
        snprintf(why, sizeof(why), "KD cap2 at publication: stored stop of %d pieces at row %ld not written (gate count from xg %d, xd - xg %.3e)",
                 m, c, ns, S->r->kd.xd[0] - x);
        s7_dead(S, why);
        return 0;
    }
    if (s7_ge(S, c, m))                                            /* the no-crossing rule, fail closed */
        return 0;
    {                                                               /* fail-closed; the stop set's check must have seen it */
        const int k = s7_dust_at(S->w->tok, m);

        if (k >= 0) {
            snprintf(why, sizeof(why), "dust at publication: stored stop at row %ld piece %d of %d h %.3e s not written", c, k, m, S->w->tok[k].h);
            s7_dead(S, why);
            return 0;
        }
    }
    s7_fin_fit(S, &S->r->kd, c, w, S->w->tok, &m, 0);              /* the one finalization, shared with the dry passes */
    if (!s7_rcl_write(S, c, kind, "write_ck", w, S->w->tok, m))
        return 0;
    {                                                               /* fail-closed backstop after the last word edit */
        const int dk = s7_dust_at(S->w->tok, m);

        if (dk >= 0) {
            snprintf(why, sizeof(why), "PUB_DUST write_ck row %ld piece %d of %d h %a %.17g", c, dk, m, S->w->tok[dk].h,
                     S->w->tok[dk].h);
            s7_dead(S, why);
            return 0;
        }
    }
    if (!s7_p17_ok(TP3G_P17_S_WRITE, c, S->w->tok, m, why, sizeof(why))) {   /* the checker's density predicate on the final words; the dry pass refuses first, this is the fail-closed backstop */
        s7_dead(S, why);
        return 0;
    }
    *mo = m;
    return 0;
}
/* the sink calls of an admitted branch (the words in w->tok, no second fit) */
static void s7_write_emit(s7 *S, long c, double x, double v, double a, const tp3g_s7rec *rec, const char *pub, long runs, long ticks, int latch,
                          int kind, const double w[3], int m)
{
    (void)x;
    (void)v;
    (void)a;
    S->sk->branch(S->sk->ctx, c, w[0], w[1], w[2], S->w->tok, m); s7_p19_head(S, w);   /* the first branch is the head: the checker's chain opens at its declared state */
    PO_DUMP(c, S->w->tok, m);
    s7_bsize(S, tp3g_bytes_of(rec->pc, rec->n));
    S->sk->ck(S->sk->ctx, c, w[0], w[1], w[2], rec->dist, rec->nt, pub, runs, ticks, latch, tp3g_s7_kind(kind));
    S->r->kinds[kind]++;
}
static int s7_write_ck(s7 *S, long c, double x, double v, double a, const tp3g_s7rec *rec, const char *pub, long runs, long ticks, int latch,
                       int kind)
{
    int m, rc;
    double w[3];

    if (S->sa_n)                                                    /* closed by the loop before any other row */
        return s7_inv(S->r, TP3G_S7I_DEF);
    if ((rc = s7_write_prep(S, c, x, v, a, rec, kind, &m, w)) || m < 0)
        return rc;
    s7_write_emit(S, c, x, v, a, rec, pub, runs, ticks, latch, kind, w, m);
    return 0;
}
#undef s7_write_ck
static int s7_write_ck(s7 *S, long c, double x, double v, double a, const tp3g_s7rec *rec, const char *pub, long runs, long ticks, int latch,
                       int kind)
{
    int on, rc;

    S->s1_pub = pub;                                                /* the last row written in the open head row: its role word, kind and tick count */
    S->s1_pkind = kind;
    S->s1_pnt = rec ? rec->nt : 0;
    on = s1_w_begin(S);
    rc = s7_write_ck_raw(S, c, x, v, a, rec, pub, runs, ticks, latch, kind);
    s1_w_end(S, on);
    return rc;
}

/* ----  (Order S step S-A; code plan ): the held run of qualified tail rows ----
 * Each held row's step is prepared (exact published words, the chain after it) but not yet given to the sink. At the close one branch is fitted at the run's end; the stop after held step i is the
 * exact words of the later held steps, then that branch (tp3_prod.c try_emit composes the same list and tp3chk judges it). Every such composed stop is judged here first, from its own start state
 * and its own time origin: the list cap, the step durations, the checker's piece density, the GE checker walk (no word is changed) and the checker's P2''g. All pass: the held steps, then the branch.
 * One refused: the run is halved at a step boundary and each half closed by its own fit; a run of one row is the ordinary step / branch pair.
 * the commit unit is one offered pair: a refused row leaves the generator exactly at the last offered pair (or the run start). The windowed producer's sinks are in-memory captures (no wait
 * inside a pair); publication itself is judged by the producer at the window head, as for every other row. */
enum { SA_OK, SA_CAP2, SA_LEN, SA_P17, SA_GE, SA_P2, SA_JOIN, SA_BRANCH, SA_NWHY };
enum { SA_BRK_NONE, SA_BRK_CANNOT, SA_BRK_FULL, SA_BRK_AJ };
/* every exit from the tail rows closes the held run first (inside the main loop: a refused row ends it) */
#define SA_BOUNDARY() if (S.sa_n) { if ((rc = s7_sa_close(&S))) return rc; if (S.sa_refused) break; } else (void)0

/* does this row stay in the held run: SA_BRK_NONE = yes. can = the row qualifies at all, lim = its remainder's (V, A, J) minima */
static int s7_sa_break(const s7 *S, int can, const double lim[3])
{
    if (!can)
        return SA_BRK_CANNOT;
    if (S->sa_n >= TP3G_SA_STEPS || S->sa_ntok + TP3G_CAP1 > TP3G_SA_TOK)
        return SA_BRK_FULL;
    return lim[1] > S->sa_A || lim[2] > S->sa_J ? SA_BRK_AJ : SA_BRK_NONE;    /* a rise of the remaining minimum A or J raises the P2''g floor */
}

/* the typed cell view, once per stream call (the env does not change inside it). 0 = a cell is not wider than twice the edge tolerance: the checker's cursor is then not bounded to two neighbours,
 * no row is held */
static int s7_sa_cells(s7 *S)
{
    const tp3g_env *env = S->in->env;
    int i;

    if (S->sa_ncell)
        return S->sa_ncell > 0;
    for (i = 0; i < env->n; i++) {
        if (!(env->s1[i] - env->s0[i] > 2.0 * CHK_EPS)) {
            S->sa_ncell = -1;
            return 0;
        }
        S->w->sa_cell[i] = (chk_cell_t){ env->s0[i], env->s1[i], env->V[i], env->A[i], env->J[i] };
    }
    S->sa_ncell = env->n;
    return 1;
}

/* a run opens on the record src: the state before its first step and the minima of its first remainder */
static void s7_sa_begin(s7 *S, const tp3g_s7rec *src, const double lim[3])
{
    S->sa_src = src;
    S->sa_A = lim[1];
    S->sa_J = lim[2];
    S->sa_x0[0] = S->x;
    S->sa_x0[1] = S->v;
    S->sa_x0[2] = S->a;
    S->sa_c0 = S->c;
    S->sa_rsteps0 = S->r->steps;
    S->sa_kd0 = S->r->kd;
    S->sa_vsum0 = S->rcl_vsum;
    S->sa_latch0 = S->latch;
    S->sa_lstep0 = S->r->latch_step;
    S->sa_bytes0 = S->r->bytes_stream;
    memcpy(S->sa_p19_0, S->p19_ch, sizeof S->sa_p19_0);
}

/* the checker's STEP duration sum on the m serialized words of one held step */
static int s7_sa_steplen(const tp3g_tok *t, int m)
{
    double sum = 0.0;
    int k;

    for (k = 0; k < m; k++)
        sum = sum + (t[k].lng ? t[k].h : TP3G_T);
    return fabs(sum - 1e-3) <= 1e-12;
}

/* hold the step just prepared (its m words in w->tok, the state after it in S) with its remainder tail */
static int s7_sa_hold(s7 *S, const tp3g_s7rec *tail, int m, long runs, long ticks)
{
    tp3g_sa_step *d = &S->w->sa_step[S->sa_n];
    const tp3g_s7rec *src = S->sa_src;

    /* the remainder is kept as its first piece and a count: the rest are the source record's last pieces (cut_first copies them word for word; compared word by word in the control build) */
    if (tail->n < 1 || tail->n - 1 > src->n)
        return s7_inv(S->r, TP3G_S7I_DEF);
    d->tok_off = S->sa_ntok;
    d->tok_n = m;
    memcpy(S->w->sa_tok + S->sa_ntok, S->w->tok, sizeof(tp3g_tok) * (size_t)m);
    d->len_ok = s7_sa_steplen(S->w->tok, m);
    d->c = S->c - 1;
    d->x = S->x;
    d->v = S->v;
    d->a = S->a;
    memcpy(d->p19, S->p19_ch, sizeof d->p19);
    d->vsum = S->rcl_vsum;
    d->kd = S->r->kd;
    d->nr = tail->n;
    d->p0 = tail->pc[0];
    d->rdist = tail->dist;
    d->rtotal = tail->total;
    d->rnt = tail->nt;
    d->rorigin = tail->origin;
    d->rkind = tail->kind;
    d->runs = runs;
    d->ticks = ticks;
    d->latch = S->latch;
    d->latch_after = S->latch || s7_land_zone(S->in->tab, S->x + tail->dist);    /* the latch test the loop applies after this row */
    d->lstep = !S->latch && d->latch_after ? S->c : S->r->latch_step;
    d->bytes = S->r->bytes_stream;
    S->sa_ntok += m;
    S->sa_n++;
    return 0;
}

/* the remainder record after held step e, its pieces built in pc */
static void s7_sa_rec(const s7 *S, const tp3g_sa_step *e, tp3g_s7rec *rec, tp3g_pc *pc)
{
    pc[0] = e->p0;
    memcpy(pc + 1, S->sa_src->pc + S->sa_src->n - (e->nr - 1), sizeof(tp3g_pc) * (size_t)(e->nr - 1));
    rec->pc = pc;
    rec->n = e->nr;
    rec->kind = e->rkind;
    rec->origin = e->rorigin;
    rec->nt = e->rnt;
    rec->dist = e->rdist;
    rec->total = e->rtotal;
}

/* the judgment of one composed stop, for the held rows and for the rows inside a block alike: the words c[0 .. n - 1] (in w->dtok) from the state st, with the checker's own
 * rules (its P17 count, GE, and P2''g over the declared stop period). SA_OK or the first failing test */
static int s7_sa_words(s7 *S, long ck, const double st[3], tp3g_tok *c, int n)   /* ck = the checker's cell at st */
{
    const int period = S->in->period > 0 ? S->in->period : 1;       /* the declared stop period N, as tp3g_decl_n */
    uint64_t wd[2 * TP3G_CAP2];
    uint32_t mx, cf = 0u, bound;
    double P;
    int k;

    if (n > TP3G_CAP2)
        return SA_CAP2;
    for (k = 0; k < n; k++) {
        if (!c[k].lng)
            c[k].h = TP3G_T;                                        /* the sink's duration (tp3_prod.c tok_h) */
        wd[2 * k] = chk_dbits(c[k].j);
        wd[2 * k + 1] = chk_dbits(c[k].h);
    }
    /* P17, the checker's own count on the whole list from its own origin (no list-length shortcut) */
    if (!tp3g_p17_period_valid())
        return SA_P17;
    P = tp3g_p17_period_ns % 1000u == 0u ? (double)(tp3g_p17_period_ns / 1000u) * 1e-6 : (double)tp3g_p17_period_ns / 1000000000.0;
    bound = (uint32_t)(tp3g_p17_period_ns / 10000u + 2u);
    if (bound > CHK_P2_DENSE_MAX)
        bound = CHK_P2_DENSE_MAX;
    mx = chk_p2_dense(wd, (uint32_t)n, P, &cf);
    if (mx > bound || cf > bound)
        return SA_P17;
    if (tp3g_ge_check(S->in->env, ck, st, c, n))
        return SA_GE;
    if (chk_p2_tick(S->w->sa_cell, S->sa_ncell, st[0], st[1], st[2], wd, (uint32_t)n, (double)(period - 1) * 1e-3) != CHK_P2_OK)
        return SA_P2;
    return SA_OK;
}

/* the composed stop after held step i of the run that ends at step hi - 1 with the branch words bt[0 .. m - 1]: SA_OK or the first failing test */
static int s7_sa_judge(s7 *S, int i, int hi, const tp3g_tok *bt, int m)
{
    const tp3g_sa_step *s = &S->w->sa_step[i], *last = &S->w->sa_step[hi - 1];
    const int t0 = s[1].tok_off, nt = last->tok_off + last->tok_n - t0, n = nt + m;
    tp3g_tok *c = S->w->dtok;
    double st[3];

    if (n > TP3G_CAP2)
        return SA_CAP2;
    memcpy(st, s->p19, sizeof st);
    memcpy(c, S->w->sa_tok + t0, sizeof(*c) * (size_t)nt);
    memcpy(c + nt, bt, sizeof(*c) * (size_t)m);
    return s7_sa_words(S, s->kd.ck, st, c, n);
}

/* acc += the branch counts a has over b (tp3g_kd_row writes counts and maxima only; xd is not moved) */
static void s7_sa_kdacc(tp3g_kd *acc, const tp3g_kd *a, const tp3g_kd *b)
{
    int k;

#define SA_MAX(f) do { if (a->f > acc->f) acc->f = a->f; } while (0)
#define SA_SUM(f) do { acc->f += a->f - b->f; } while (0)
    SA_MAX(n2_max_raw); SA_MAX(n2_max); SA_MAX(xd_dx); SA_MAX(xd_dv); SA_MAX(xd_da);
    SA_SUM(pub_cap2); SA_SUM(xd_rows); SA_SUM(drift_over);
    SA_SUM(sk.cuts);
    for (k = 0; k < 3; k++)
        SA_SUM(sk.skip[k]);
#undef SA_MAX
#undef SA_SUM
}

/* steps lo .. hi - 1 of the held run, then the branch at the state after step hi - 1. Refused: halved; one row refused: nothing offered, sa_refused.
 * have >= 0: the parent group's fitted branch for the same end step is in w->sa_btok[have] (same inputs: it is not fitted again) */
static int s7_sa_emit(s7 *S, int lo, int hi, int depth, int have, int hm)
{
    const tp3g_sa_step *e = &S->w->sa_step[hi - 1];
    tp3g_s7rec rec = { 0 };
    const tp3g_tok *bt = S->w->tok;
    tp3g_kd bkd;
    double w[3];
    int i, m, rc = 0, mid, why = SA_OK;
    int on;

    S->r->kd = e->kd;
    S->rcl_vsum = e->vsum;
    memcpy(S->p19_ch, e->p19, sizeof S->p19_ch);
    s7_sa_rec(S, e, &rec, S->w->comp);                              /* the remainder at this state: the same cuts of the pinned source record */
    S->r->dead = 0;
    S->s1_pub = "tail";
    S->s1_pkind = TP3G_K7_TAIL;
    S->s1_pnt = e->rnt;
    on = s1_w_begin(S);                                             /* prepare, proof and offer of this group are the row commit's time */
    if (have >= 0) {                                               /* same end state, remainder and counts as the parent's fit: its words are taken as they are */
        m = hm;
        memcpy(S->w->tok, S->w->sa_btok[have], sizeof(tp3g_tok) * (size_t)m);
        memcpy(w, e->p19, sizeof w);                                /* the parent passed the join test */
        S->r->kd = S->sa_bkd[have];
    } else
        rc = s7_write_prep(S, e->c + 1, e->x, e->v, e->a, &rec, TP3G_K7_TAIL, &m, w);
    bkd = S->r->kd;                                                 /* the counts after this fit */
    if (rc || m < 0)
        why = SA_BRANCH;
    else if (hi - lo > 1 && memcmp(w, e->p19, sizeof w))            /* the branch starts on the checker chain's own words */
        why = SA_JOIN;
    for (i = lo; i < hi && why == SA_OK; i++)                       /* every held step, a single one too */
        if (!S->w->sa_step[i].len_ok)
            why = SA_LEN;
    if (hi - lo > 1) {
        for (i = lo; i < hi - 1 && why == SA_OK; i++)
            why = s7_sa_judge(S, i, hi, bt, m);
    }
    if (why == SA_OK) {
        for (i = lo; i < hi; i++)
            S->sk->stream(S->sk->ctx, S->w->sa_step[i].c, S->w->sa_tok + S->w->sa_step[i].tok_off, S->w->sa_step[i].tok_n);
        s7_write_emit(S, e->c + 1, e->x, e->v, e->a, &rec, "tail", e->runs, e->ticks, e->latch, TP3G_K7_TAIL, w, m);
        s7_sa_kdacc(&S->sa_kacc, &S->r->kd, &e->kd);
        S->sa_done = hi;                                            /* the commit point */
    }
    s1_w_end(S, on);
    if (rc || why == SA_OK)
        return rc;
    if (hi - lo == 1) {                                             /* the ordinary pair refused: the last offered step keeps its stop, with the writer's reason */
        if (why == SA_LEN)
            s7_dead(S, "held step refused: its serialized STEP duration differs from 1 ms");
        S->sa_refused = 1;
        memcpy(S->sa_dead_why, S->r->dead_why, sizeof S->sa_dead_why);
        return 0;
    }
    mid = lo + (hi - lo) / 2;
    have = -1;
    if (m >= 0 && m <= TP3G_CAP2 && depth < TP3G_SA_DEPTH && why != SA_JOIN && why != SA_BRANCH) {
        have = depth;
        memcpy(S->w->sa_btok[depth], bt, sizeof(tp3g_tok) * (size_t)m);
        S->sa_bkd[depth] = bkd;
    }
    if ((rc = s7_sa_emit(S, lo, mid, depth + 1, -1, 0)) || S->sa_refused)
        return rc;
    return s7_sa_emit(S, mid, hi, depth + 1, have, m);
}

/* the generator at the last commit point of the running close: done steps of the run are offered, the other held rows do not exist. n = the rows that were held */
static void s7_sa_restore(s7 *S, int done, int n)
{
    const tp3g_sa_step *d = done ? &S->w->sa_step[done - 1] : NULL;
    const tp3g_kd *k = d ? &d->kd : &S->sa_kd0;
    const tp3g_kd *a = &S->sa_kacc;                                  /* sums from zero and maxima of the offered branches */
    tp3g_kd kd = *k;
    const int u = n - done;
    int i;

    if (a->n2_max_raw > kd.n2_max_raw) kd.n2_max_raw = a->n2_max_raw;
    if (a->n2_max > kd.n2_max) kd.n2_max = a->n2_max;
    kd.xd_dx = tp3g_pymax(kd.xd_dx, a->xd_dx);
    kd.xd_dv = tp3g_pymax(kd.xd_dv, a->xd_dv);
    kd.xd_da = tp3g_pymax(kd.xd_da, a->xd_da);
    kd.pub_cap2 += a->pub_cap2;
    kd.xd_rows += a->xd_rows;
    kd.drift_over += a->drift_over;
    kd.sk.cuts += a->sk.cuts;
    for (i = 0; i < 3; i++)
        kd.sk.skip[i] += a->sk.skip[i];
    S->r->kd = kd;
    if (!u)
        return;                                                     /* all offered: the position, the record and the chain are the loop's own */
    S->x = d ? d->x : S->sa_x0[0];
    S->v = d ? d->v : S->sa_x0[1];
    S->a = d ? d->a : S->sa_x0[2];
    S->c = d ? d->c + 1 : S->sa_c0;
    S->r->steps = S->sa_rsteps0 + done;
    S->rcl_vsum = d ? d->vsum : S->sa_vsum0;
    memcpy(S->p19_ch, d ? d->p19 : S->sa_p19_0, sizeof S->p19_ch);
    S->latch = d ? d->latch_after : S->sa_latch0;
    S->r->latch_step = d ? d->lstep : S->sa_lstep0;
    S->r->bytes_stream = d ? d->bytes : S->sa_bytes0;
    S->r->pub[TP3G_R_TAIL] -= u;
    S->r->tail_origin[S->sa_src->origin] -= u;
    if (S->in->period > 1)
        S->r->pn.tail_periods -= u;
}

/* fit, judge and offer the held run. After it: sa_refused = a row was refused (the loop ends) */
static int s7_sa_close(s7 *S)
{
    const int n = S->sa_n, dead = S->r->dead;
    const tp3g_kd *kdp = S->kdp;
    const double kvsum = S->kdp_vsum;
    double p19[3], vsum;
    char dwhy[sizeof S->r->dead_why];
    int rc = 0;

    if (!n)
        return 0;
    S->sa_done = 0;
    memset(&S->sa_kacc, 0, sizeof S->sa_kacc);
    S->sa_n = 0;                                                    /* nothing below may close again */
    memcpy(p19, S->p19_ch, sizeof p19);
    vsum = S->rcl_vsum;
    memcpy(dwhy, S->r->dead_why, sizeof dwhy);
    S->kdp = NULL;
    rc = s7_sa_emit(S, 0, n, 0, -1, 0);
    memcpy(S->p19_ch, p19, sizeof p19);
    S->rcl_vsum = vsum;
    S->kdp = kdp;
    S->kdp_vsum = kvsum;
    S->r->dead = S->sa_refused ? 1 : dead;
    memcpy(S->r->dead_why, S->sa_refused ? S->sa_dead_why : dwhy, sizeof dwhy);
    s7_sa_restore(S, S->sa_done, n);
    if (S->sa_done < n) {                                           /* the carried record of the commit point */
        if (!S->sa_done)
            S->cur = (tp3g_s7rec *)S->sa_src;
        else {
            tp3g_s7rec *slot = s7_take(S, NULL, NULL, NULL);

            if (!slot)
                return s7_inv(S->r, TP3G_S7I_DEF);
            s7_sa_rec(S, &S->w->sa_step[S->sa_done - 1], slot, slot->pc);
            S->cur = slot;
        }
    }
    S->sa_ntok = 0;
    S->sa_src = NULL;
    return rc;
}

/* the moving opportunity expired: the held rows are not offered; the reported end is the run start */
static void s7_sa_drop(s7 *S)
{
    const int n = S->sa_n;

    if (!n)
        return;
    memset(&S->sa_kacc, 0, sizeof S->sa_kacc);
    s7_sa_restore(S, 0, n);
    S->cur = (tp3g_s7rec *)S->sa_src;
    S->sa_n = 0;
    S->sa_ntok = 0;
    S->sa_src = NULL;
}

/* publish one 1 ms step of n given pieces: a moving STEP behind the step gate, a stop search and the admission of that stop. txt: the three refusal texts (step, stop, chain) */
#include "tp3g_section.h"               /* tp3g_creep_limits */

static int fixed_step(s7 *S, const tp3g_pc *p, int n, const char *const txt[3], long runs, long ticks)
{
    int rc, bad, ok, wrote;
    char why[160];
    tp3g_kd pending;
    const double *xd = S->r->kd.xd;
    if ((rc = s7_gate(S, xd[0], xd[1], xd[2], p, n, &bad, why, sizeof why))) return rc;
    if (bad || !(S->kdp = s7_pend(S, &pending, p, n))) {
        s7_dead(S, txt[0]);
        return 0;
    }
    S1_KS(S, S1_K_RMACC); if ((rc = s7_run(S, pending.xd[0], pending.xd[1], pending.xd[2], &ok))) return rc;
    /* The 1 ms piece is a moving STEP. Apply the rest predicate to the
     * complete stop from its exact published endpoint. */
    if (!ok || tp3g_admit(S->in->env, pending.xd[0], pending.xd[1], pending.xd[2],
                          S->w->sr.pc, S->w->sr.npc, why, sizeof why, &S->r->alog) != 1) {
        s7_dead(S, txt[1]);
        return 0;
    }
    rec_from_ss(S, S->cur);
    if ((rc = s7_pub(S, p, n, &wrote))) return rc;
    if (!wrote || memcmp(xd, pending.xd, sizeof pending.xd)) {
        s7_dead(S, txt[2]);
        return 0;
    }
    S->x = xd[0]; S->v = xd[1]; S->a = xd[2];
    S->c++;
    S->r->steps++;
    S->r->pub[TP3G_R_TARGET]++;
    return s7_write_ck(S, S->c, S->x, S->v, S->a, S->cur, "target",
                       S->r->srst.runs - runs, S->r->srst.ticks - ticks, 0, S->cur->kind);
}

/* Emit an exact jerk word while removing positive acceleration. Recreating
 * it by subtracting two rounded acceleration endpoints can change one bit. */
static int remove_acceleration(s7 *S, long runs, long ticks)
{
    static const char *const txt[3] = { "positive acceleration removal refused", "no checked stop after acceleration removal",
                                        "acceleration removal differs from checked chain" };
    /* one full step, as before the notes */
    /* blank lines keep every later __LINE__ */

    double lim[3];
    tp3g_pc step = {0};
    const double *xd = S->r->kd.xd;
    tp3g_limits(S->in->tab, xd[0], xd[1], xd[2], lim);
    step.j = -lim[0];
    step.h = TP3G_T;
    TP3G_PO(step);
    return fixed_step(S, &step, 1, txt, runs, ticks);
}

/* is the way from a rest at x to the section end longer than the exact final step (tp3g_section.c creep_aim, one step of 1 ms) drives, and than the landing leaves (TP3G_LAND_TOL)?
 * That step is used up to 1/4 of its reach (8/3 x 2^-39 s^3 x J); a longer way is driven from the rest like from every other rest inside the section */
static int way_left(const tp3g_s7in *in, double x)
{
    const double g = in->tab->s1end - x;
    double J = 0.0, A = 0.0, vcap = 0.0, jc = 0.0;
    int ic = 0, ie = 0;

    return g > TP3G_LAND_TOL && !tp3g_creep_limits(in->tab, in->row_target, x, g, &ic, &ie, &J, &A, &vcap, &jc) && g > fmin(J, jc) * (2.0 / 3.0) * 0x1p-39;
}

/* Walk the same split words and binary64 positions used by the checker.
 * A cubic can cross the end and come back, so also check the interior
 * roots of its velocity. No geometry tolerance is added here. */
static int s7_final_fits(s7 *S, const tp3g_pc *p, int n, int exact_end)
{
    tp3g_kdsk split = S->r->kd.sk;
    double x = S->r->kd.xd[0], v = S->r->kd.xd[1], a = S->r->kd.xd[2];
    double end = S->in->env->end;                                   /* the declared word, not the aim */
    int early;
    int m = tp3g_kd_split(&split, S->in->S1, S->in->ns1, x, v, a, p, n,
                         S->w->tok, S->w->scr, TP3G_S7_TOK, &early);

    if (m < 1 || m > TP3G_CAP1 || !(x <= end))
        return 0;
    for (int k = 0; k < m; k++) {
        double j = S->w->tok[k].j, h = S->w->tok[k].h, roots[2];
        int nr = 0;
        if (!(x < end)) return 0;                                   /* no piece starts at or beyond the end word */
        if (j == 0.0) {
            if (a != 0.0)
                roots[nr++] = -v / a;
        } else {
            long double d = (long double)a * a - 2.0L * j * v;
            if (d > 0.0L) {
                long double q = -(long double)a - copysignl(sqrtl(d), a);
                roots[nr++] = (double)(q / j);
                roots[nr++] = (double)(2.0L * v / q);
            }
        }
        for (int i = 0; i < nr; i++) {
            double t = roots[i];
            if (t > 0.0 && t < h) {
                double peak = x + (v * t + a * t * t / 2.0 + j * t * t * t / 6.0);
                if (!(peak < end))
                    return 0;
            }
        }
        tp3_piece_eval(x, v, a, j, h, &x, &v, &a);
        if (!(x <= end))
            return 0;
    }
    return !exact_end || x == end;
}

/* a moving-suffix final list short of the table end. Its last
 * braking jerk piece lands at the tangent rest of its speed. The position
 * is stationary there and fixed by the piece's start state, so neither its
 * duration, a subdivision nor its jerk word can raise the largest position.
 * On the moving chain the checker also refuses a positive-speed interval
 * that starts at the table end (no cell holds it), so the speed must reach
 * its root exactly there. Split the piece at half its duration: the first
 * half takes the jerk word raised in steps of 2^-30 of itself, up to 256
 * steps (about 0.06 of a position word per step for a 1 ms landing near
 * 50 mm); the second half takes the tangent jerk a^2 / (2 v) of its start
 * state lowered by 2^-40 of itself, so its speed has two close real roots,
 * and ends at its zero of acceleration between them. The zero-jerk rest
 * padding after it takes the remaining time; the summed duration must stay
 * the same binary64 word. Keep the first list that ends exactly at the
 * table end with every interior position at or below it, no positive speed
 * from there on, and the end inside both the checker's and the admission
 * gate's rest bounds; else return the list unchanged. Only a moving suffix
 * reaches this.
 * neither half's jerk word may exceed the tick's jerk limit J
 * (tp3g_limits, exact, no tolerance): the raised words stop at J, and a list
 * that lands only beyond J is not taken ( live-b row 3810, over_J). */
static int s7_fit_final_jerk(s7 *S, tp3g_pc *p, int n, int cap)
{
    const double rest_v = 1e-9, rest_a = 1e-9;                      /* tp3chk.c walk_end v; tp3g_gate.h TP3G_T0_AABS */
    double s0[3] = { S->r->kd.xd[0], S->r->kd.xd[1], S->r->kd.xd[2] }, total = 0.0;
    double lim[3];
    int k = n - 1;

    tp3g_limits(S->in->tab, s0[0], s0[1], s0[2], lim);              /* (J, A, V) over the tick's reach */

    while (k >= 0 && p[k].j == 0.0)
        k--;
    if (k < 0 || k != n - 2 || n + 1 > cap || !(p[k].j > 0.0) || !(p[k].h > 0.0))
        return n;
    for (int q = 0; q < n; q++)
        total += p[q].h;
    for (int q = 0; q < k; q++)
        tp3_piece_eval(s0[0], s0[1], s0[2], p[q].j, p[q].h, &s0[0], &s0[1], &s0[2]);
    if (!(s0[1] > 0.0 && s0[2] < 0.0))
        return n;
    tp3g_pc whole = p[k], pad = p[k + 1];
    double h1 = whole.h * 0.5;
    if (!(h1 > 0.0 && whole.h - h1 == h1))
        return n;
    for (int i = 0; i <= 256; i++) {
        double j1 = whole.j + whole.j * ldexp((double)i, -30), s[3], j2, h2, sum = 0.0;

        if (!(j1 <= lim[0]))                                        /* j1 only grows with i */
            break;
        tp3_piece_eval(s0[0], s0[1], s0[2], j1, h1, &s[0], &s[1], &s[2]);
        if (!(s[1] > 0.0 && s[2] < 0.0))
            continue;
        j2 = (double)((long double)s[2] * s[2] / (2.0L * s[1]));
        j2 -= j2 * 0x1p-40;
        if (!(j2 <= lim[0]))
            continue;
        h2 = -s[2] / j2;
        p[k].j = j1;
        p[k].h = h1;
        p[k + 1].j = j2;
        p[k + 1].h = h2;
        p[k + 2] = pad;
        for (int q = 0; q <= k + 1; q++)
            sum += p[q].h;
        p[k + 2].h = total - sum;
        if (!(p[k + 2].h > 0.0 && sum + p[k + 2].h == total))
            continue;
        tp3_piece_eval(s[0], s[1], s[2], j2, h2, &s[0], &s[1], &s[2]);
        double v_pad = s[1] + s[2] * p[k + 2].h;                    /* the padding's end speed (zero jerk) */
        if (s[1] <= 0.0 && v_pad <= 0.0 && s[1] >= -rest_v && fabs(s[2]) <= rest_a &&
            s7_final_fits(S, p, n + 1, 1))
            return n + 1;
    }
    p[k] = whole;
    p[k + 1] = pad;
    return n;
}

/*  ( Stop 4b row 72): the final tick starts at rest within the
 * checker's and the admission gate's bounds (v <= 1e-9, |a| <= 1e-9, at most
 * 1e-9 below the table end) but keeps a positive speed word, and a list of
 * the recorded pieces plus zero-jerk padding carries that speed for the rest
 * of the tick past the end. Stop it first: jerk -J down to a1, jerk +J back
 * to zero acceleration (v + (a^2 - 2 a1^2) / (2 J) = 0), then zero-jerk
 * padding for the remaining time, the summed duration the same binary64
 * word. J is the tick's jerk limit, |a1| <= A. Taken only where no other
 * list stays at or below the end; s7_final_fits judges it like any other
 * (every position at or below the end). Returns 3, or 0 (refusal). */
static int s7_fit_final_rest(s7 *S, tp3g_pc *p, int n, int cap)
{
    const double rest_v = 1e-9, rest_a = 1e-9, rest_x = 1e-9;
    const double *xd = S->r->kd.xd;
    double lim[3], total = 0.0, a1, h1, h2, h3;

    if (cap < 3 || !(xd[1] > 0.0 && xd[1] <= rest_v && fabs(xd[2]) <= rest_a && S->in->tab->s1end - xd[0] <= rest_x))
        return 0;
    for (int q = 0; q < n; q++)
        total += p[q].h;
    tp3g_limits(S->in->tab, xd[0], xd[1], xd[2], lim);
    a1 = -sqrt(xd[1] * lim[0] + xd[2] * xd[2] / 2.0);
    h1 = (xd[2] - a1) / lim[0];
    h2 = -a1 / lim[0];
    h3 = total - (h1 + h2);
    if (!(h1 > 0.0 && h2 > 0.0 && h3 > 0.0 && (h1 + h2) + h3 == total && -a1 <= lim[1]))
        return 0;
    p[0].j = -lim[0];
    p[0].h = h1, TP3G_PO(p[0]);
    p[1].j = lim[0];
    p[1].h = h2, TP3G_PO(p[1]);
    p[2].j = 0.0;
    p[2].h = h3, TP3G_PO(p[2]);
    return s7_final_fits(S, p, 3, 0) ? 3 : 0;
}

/* a moving-zero (normal_zero) candidate may close only where
 * the published chain ends at exactly +0.0 speed and +0.0 acceleration (the
 * writer, X1 and tp3chk compare the bits). 1 = the list p[0..n-1], published as
 * s7_pub will publish it (cell-end splits included), stays below the section end
 * and ends there. -0.0 and any nonzero bit are refused. S->r is not changed. */
static int s7_rests_exact(s7 *S, const tp3g_pc *p, int n)
{
    tp3g_kd kd = S->r->kd;
    const double zero = 0.0;

    if (!s7_final_fits(S, p, n, 0) ||
        tp3g_kd_step(&kd, S->in->S1, S->in->ns1, p, n, S->w->tok, S->w->scr, TP3G_S7_TOK) < 1)
        return 0;
    return kd.xd[0] < S->in->env->end && !memcmp(&kd.xd[1], &zero, sizeof zero) &&
           !memcmp(&kd.xd[2], &zero, sizeof zero);
}

/* z moved by 0, +1, -1, +2, -2, +3, -3 binary64 steps for q = 0 .. 6 */
static double s7_ulp_near(double z, int q)
{
    const double to = (q & 1) ? INFINITY : -INFINITY;

    for (int u = (q + 1) / 2; u > 0; u--)
        z = nextafter(z, to);
    return z;
}

/* the last braking ramp of the final tick leaves a
 * rounding residue in v or a. Replace it by two ramp pieces that end at exactly
 * +0.0 / +0.0: a first part with a jerk word moved by i * 2^-36 of itself, then
 * a landing part whose duration and jerk word are searched among neighbouring
 * binary64 words. No jerk word exceeds the tick's margined limit J. The total
 * duration stays the same binary64 word. Bounded: 5 * 129 * 7 * 7 = 31605
 * landing words at most. The list that already rests exactly is returned as it
 * is. Returns the new count, or 0 with p unchanged (the candidate is assembled
 * in a local array, never in the work space that the rest check reads or
 * writes, and copied to p only on success; cap is held to TP3G_SS_RECP + 8,
 * the size of that array). */
static int s7_fit_zero_rest(s7 *S, tp3g_pc *p, int n, int cap)
{
    static const double fractions[] = { 0.5, 0.25, 0.75, 0.375, 0.625 };
    const double zero = 0.0;
    double total = 0.0, prefix = 0.0, lim[3], limk[3], jlim;
    double x = S->r->kd.xd[0], v = S->r->kd.xd[1], a = S->r->kd.xd[2];
    tp3g_pc c[TP3G_SS_RECP + 8];
    int k = n - 1;

    if (s7_rests_exact(S, p, n))
        return n;
    if (cap > TP3G_SS_RECP + 8)
        cap = TP3G_SS_RECP + 8;
    while (k >= 0 && p[k].j == 0.0)
        k--;
    if (k < 0 || k < n - 2 || !(p[k].j > 0.0) || !(p[k].h > 0.0) || k + 3 > cap)
        return 0;
    for (int q = 0; q < n; q++)
        total += p[q].h;
    if (!fin(total) || !(total > 0.0))
        return 0;
    tp3g_limits(S->in->tab, x, v, a, lim);                          /* (J, A, V) over the tick's reach */
    jlim = lim[0];
    for (int q = 0; q < k; q++) {
        tp3_piece_eval(x, v, a, p[q].j, p[q].h, &x, &v, &a);
        prefix += p[q].h;
    }
    if (k > 0) {
        tp3g_limits(S->in->tab, x, v, a, limk);
        if (limk[0] < jlim)
            jlim = limk[0];
    }
    if (!(v > 0.0 && a < 0.0))
        return 0;
    for (unsigned f = 0; f < sizeof fractions / sizeof fractions[0]; f++) {
        const double h1 = p[k].h * fractions[f];

        if (!(h1 > 0.0 && h1 < total))
            continue;
        for (int m = 0; m <= 128; m++) {                            /* i = 0, +1, -1, +2, -2 .. +64, -64 */
            const int i = (m & 1) ? (m + 1) / 2 : -(m / 2);
            const double j1 = p[k].j + p[k].j * ldexp((double)i, -36);
            double x1, v1, a1, h20;

            if (!(j1 > 0.0 && j1 <= jlim))
                continue;
            tp3_piece_eval(x, v, a, j1, h1, &x1, &v1, &a1);
            if (!(v1 > 0.0 && a1 < 0.0))
                continue;
            h20 = (2.0 * v1) / (-a1);
            for (int qh = 0; qh < 7; qh++) {
                const double h2 = s7_ulp_near(h20, qh);
                const double sum = (prefix + h1) + h2;
                double j20;

                if (!(h2 > 0.0 && sum <= total))
                    continue;
                j20 = -a1 / h2;
                for (int qj = 0; qj < 7; qj++) {
                    const double j2 = s7_ulp_near(j20, qj);
                    double x2, v2, a2;
                    int nn = k + 2;

                    if (!(j2 > 0.0 && j2 <= jlim))
                        continue;
                    tp3_piece_eval(x1, v1, a1, j2, h2, &x2, &v2, &a2);
                    if (memcmp(&v2, &zero, sizeof zero) || memcmp(&a2, &zero, sizeof zero))
                        continue;
                    memcpy(c, p, sizeof(*c) * (size_t)k);
                    c[k] = p[k];
                    c[k].j = j1;
                    c[k].h = h1, TP3G_PO(c[k]);
                    c[k + 1] = p[k];
                    c[k + 1].j = j2;
                    c[k + 1].h = h2, TP3G_PO(c[k + 1]);
                    if (sum < total) {
                        const double pad = total - sum;

                        if (!(pad > 0.0 && sum + pad == total))
                            continue;
                        c[nn] = p[k];
                        c[nn].j = 0.0;
                        c[nn].h = pad, TP3G_PO(c[nn]);
                        nn++;
                    }
                    if (s7_rests_exact(S, c, nn)) {
                        memcpy(p, c, sizeof(*p) * (size_t)nn);
                        return nn;
                    }
                }
            }
        }
    }
    return 0;
}

/* Subdivide at dyadic fractions of a constant-jerk piece. This retains
 * the continuous jerk profile and duration while changing the rounding
 * points. The existing STEP and stop gates still run on the chosen list.
 * on a moving suffix a list that stays short of the table end is
 * kept only when neither a subdivision nor the jerk walk below reaches the
 * end exactly. */
static int s7_fit_final(s7 *S, tp3g_pc *p, int n, int cap)
{
    static const double fractions[] = { 0.5, 0.25, 0.75 };
    int keep = s7_final_fits(S, p, n, 0);

    if (keep && (!(S->in->v0 > 0.0) || s7_final_fits(S, p, n, 1)))
        return n;
    if (n >= cap)
        return keep ? s7_fit_final_jerk(S, p, n, cap) : s7_fit_final_rest(S, p, n, cap);
    for (int k = n - 1; k >= 0; k--) {
        tp3g_pc whole = p[k];
        if (whole.h <= 0.0 || whole.j == 0.0)
            continue;
        memmove(p + k + 2, p + k + 1, (size_t)(n - k - 1) * sizeof(*p));
        p[k + 1] = whole;
        for (unsigned i = 0; i < sizeof fractions / sizeof fractions[0]; i++) {
            double h = whole.h * fractions[i], tail = whole.h - h;
            if (h <= 0.0 || tail <= 0.0 || whole.h - tail != h)
                continue;
            p[k].h = h;
            p[k + 1].h = tail;
            if (s7_final_fits(S, p, n + 1, 1))
                return n + 1;
        }
        p[k] = whole;
        memmove(p + k + 1, p + k + 2, (size_t)(n - k - 1) * sizeof(*p));
    }
    return keep ? s7_fit_final_jerk(S, p, n, cap) : s7_fit_final_rest(S, p, n, cap);
}
/*  ( Rung 2): terminal endpoint polish of a LAND candidate. Same pieces and durations; only the last nonzero jerk word moves:
 * the algebraic one-ramp word -a0/h and binary64 neighbours of it and of the current word, never past the tick's jerk limit. Every candidate is
 * walked as s7_pub publishes it and must pass the end word, the h floor, the STEP gate and the admission gate; otherwise the words stay. */
static int s7_i715_rest(const double xd[3])                         /* exactly +0.0 speed and +0.0 acceleration (bits) */
{
    const double zero = 0.0;

    return !memcmp(&xd[1], &zero, sizeof zero) && !memcmp(&xd[2], &zero, sizeof zero);
}

static int s7_i715_walk(s7 *S, const tp3g_pc *p, int n, double xd[3])      /* the token count of the published walk, 0 = not publishable */
{
    tp3g_kd e = S->r->kd;
    const int m = tp3g_kd_step(&e, S->in->S1, S->in->ns1, p, n, S->w->tok, S->w->scr, TP3G_S7_TOK);

    if (m < 1 || m > TP3G_CAP1)
        return 0;
    memcpy(xd, e.xd, sizeof(e.xd));
    return m;
}

static int s7_i715_legal(s7 *S, const tp3g_pc *p, int n, double xd[3])
{
    tp3g_admitlog lg = S->r->alog;                                  /* a tried candidate counts nothing */
    tp3g_sgres g;
    double out[3], st[4];
    long co = 0, kc = 0;
    int m, k, kf, ns = 0, l[3] = { 0, 0, 0 };
    char why[256] = "";

    if (!s7_final_fits(S, p, n, 0))
        return 0;
    m = s7_i715_walk(S, p, n, xd);
    if (!m || s7_play_over(S->in->env->end, S->r->kd.xd, S->w->tok, m, out, &kf, st))
        return 0;
    for (k = 0; k < m; k++)
        if (!tp3_h_valid(S->w->tok[k].h))
            return 0;
    if (!(xd[1] >= 0.0) || signbit(xd[1]))
        return 0;
    memset(&g, 0, sizeof(g));
    if (tp3g_step_gate_n(S->in->tab, S->in->S1, S->in->ns1, S->x, S->v, S->a, p, n, &co, &kc, &g, &ns, l) || g.bad)
        return 0;
    return tp3g_admit(S->in->env, S->x, S->v, S->a, p, n, why, (int)sizeof(why), &lg) == 1;
}

static int s7_i715_polish(s7 *S, tp3g_pc *p, int n)
{
    const double end = S->in->env->end, pe = fmax(1.0, fabs(end));
    const double el = fmax(1e-9, 532.0 * (nextafter(pe, INFINITY) - pe));    /* tp3chk.c END_L */
    double best[3], pre[3], lim[3], limk[3], cxd[3], jlim, ja, bj, bgap;
    tp3g_pc c[TP3G_SS_RECP + 8];
    int k = n - 1;

    if (n < 1 || n > TP3G_SS_RECP + 8 || S->in->normal_zero)
        return n;
    if (!s7_i715_walk(S, p, n, best))
        return n;
    bgap = end - best[0];
    if (!(bgap >= 0.0 && bgap <= el) || !(fabs(best[1]) <= TP3G_RCL_V && fabs(best[2]) <= TP3G_RCL_A) || s7_i715_rest(best))
        return n;                                                   /* not a LAND candidate, outside the band (F2 owns it), or exact already */
    while (k >= 0 && p[k].j == 0.0)
        k--;
    if (k < 0 || !(p[k].h > 0.0))
        return n;
    memcpy(pre, S->r->kd.xd, sizeof(pre));
    if (k > 0 && !s7_i715_walk(S, p, k, pre))
        return n;
    tp3g_limits(S->in->tab, S->r->kd.xd[0], S->r->kd.xd[1], S->r->kd.xd[2], lim);
    tp3g_limits(S->in->tab, pre[0], pre[1], pre[2], limk);
    jlim = limk[0] < lim[0] ? limk[0] : lim[0];
    ja = -pre[2] / p[k].h;
    bj = p[k].j;
    memcpy(c, p, sizeof(*c) * (size_t)n);
    for (int q = 0; q < 13; q++) {                                  /* ja, then +-1 .. +-3 steps of ja and of the current word */
        const double j = q < 7 ? s7_ulp_near(ja, q) : s7_ulp_near(p[k].j, q - 6);
        double gap;
        int take;

        if (!(j * p[k].j > 0.0 && fabs(j) <= jlim) || j == p[k].j)
            continue;
        c[k].j = j, TP3G_PO(c[k]);
        if (!s7_i715_legal(S, c, n, cxd))
            continue;
        gap = end - cxd[0];
        if (!(gap >= 0.0 && gap <= el))
            continue;
        if (s7_i715_rest(cxd))                                      /* exact rest wins; among exact the smallest shortfall */
            take = gap <= bgap && (!s7_i715_rest(best) || gap < bgap);
        else                                                        /* else: nothing worse, something better */
            take = !s7_i715_rest(best) && fabs(cxd[1]) <= fabs(best[1]) && fabs(cxd[2]) <= fabs(best[2]) &&
                   (fabs(cxd[1]) < fabs(best[1]) || fabs(cxd[2]) < fabs(best[2])) && gap <= bgap;
        if (take) {
            bj = j;
            bgap = gap;
            memcpy(best, cxd, sizeof(best));
        }
    }
    if (bj != p[k].j)
        p[k].j = bj, TP3G_PO(p[k]);
    return n;
}
#define S7_I715(S, p, n) s7_i715_polish(S, p, n)

/* the final row of a section that ends at rest (M:1265-1270, 1343-1347): landing_x (M:251-257), kd_row of no pieces */
static int s7_final_row(s7 *S, long c, double x)
{
    double xw = x, w[3];
    int okr = 0, m;

    if (S->sa_n)                                                    /* closed by the loop before any other row */
        return s7_inv(S->r, TP3G_S7I_DEF);


    if (S->in->normal_zero) {
        if (S->r->kd.xd[1] != 0.0 || S->r->kd.xd[2] != 0.0 || signbit(S->r->kd.xd[1]) || signbit(S->r->kd.xd[2])) {
            fprintf(TP3G_ERR, "tp3g_stream7: TP3_LOG normal_zero final_row nonzero site s7_final_row line %d x %a v %a a %a\n",
                    __LINE__, S->r->kd.xd[0], S->r->kd.xd[1], S->r->kd.xd[2]);
            return s7_inv(S->r, TP3G_S7I_GATE);
        }
        xw = S->r->kd.xd[0];
    } else
    if (x != S->in->env->end && fabs(S->in->env->end - x) <= 1e-9)
        xw = S->in->env->end;
    m = tp3g_kd_row(&S->r->kd, S->in->S1, S->in->ns1, xw, 0.0, 0.0, NULL, 0, S->w->tok, S->w->scr, TP3G_S7_TOK, &okr, w);
if (m < 0)
    return s7_inv(S->r, TP3G_S7I_SPLIT);
#ifdef TP3G_P19_ON
{                                                               /* an empty stop (n2 = 0) ends where its step ended: v_e = v_step, a_e = a_step, the checker's chain state (walk_end judges END_V / END_A on it, whatever state the row declares); both builds (the declared state of the non-nominal row is rest) */
    double vp = 0.0, ap = 0.0;

    if (!s7_p19_rest_ok(s7_p19_seed(S, w), NULL, 0, &vp, &ap)) {
        char why[320];

        snprintf(why, sizeof(why), "P19 PUB_REST s7_final_row row %ld: the empty terminal stop ends at the step end v %a a %a, outside the checker's rest bounds (|v| <= 1e-9, |a| <= 1e-6)", c, vp, ap);
        s7_dead(S, why);
        return 0;
    }
    }
#endif
    S->sk->branch(S->sk->ctx, c, w[0], w[1], w[2], S->w->tok, 0); s7_p19_head(S, w);
    s7_bsize(S, 0);
    S->sk->ck(S->sk->ctx, c, w[0], w[1], w[2], 0.0, 0, "final", 0, 0, S->latch, "-");
    return 0;
}

/* M:268-271 st_ah of a FlatRec */
static int s7_ah(s7 *S, const tp3g_s7rec *rec, double o[3])          /* the state after the first ms of rec */
{
    int nf = 0, nr = 0;

    if (tp3g_cut_first(rec->pc, rec->n, S->w->cut1, TP3G_SS_RECP + 8, &nf, S->w->cut2, TP3G_SS_RECP + 8, &nr) < 0)
        return s7_inv(S->r, TP3G_S7I_SPLIT);
    tp3g_integ(S->x, S->v, S->a, S->w->cut1, nf, o);
    return 0;
}

/* M:1374-1386 cand(role, ap): RULE G's step gate on (j2, T), then the stop test from x+. *ok; on ok the winner is in ws */
/*  (Order S step S-B2): the curve's step proposals. Rows are the margined table's cells; a row's speed limit is min(V, row target or feed). The curve
 * only proposes: every published word still passes the step gate, a proved stored stop and the unchanged checker */
static int s7_cv_row(const tp3g_tab *t, double x)                    /* the last row that starts at or before x */
{
    int lo = 0, hi = t->n - 1;

    while (lo < hi) {
        const int mid = hi - (hi - lo) / 2;

        if (t->s0[mid] <= x) lo = mid;
        else hi = mid - 1;
    }
    if (!lo && t->released)
        tp3g_ring_refuse(__FILE__, __LINE__, "curve row i - 1", x);  /* the row before the first resident one is judged with it (its limits count in the border window) */
    return lo;
}

static inline uint64_t s7_cv_id(const s7 *S, int i) { return (uint64_t)S->base + (uint64_t)i; }     /* the curve counts logical rows: window row + the rows released so far */

static double s7_cv_eff(const s7 *S, int i)
{
    const double t = S->cvr.T ? S->cvr.T[(S->base + i) & (TP3G_CURVE_ROWS - 1)] : S->cvr.feed, V = S->in->tab->V[i];

    return t < V ? t : V;
}

static int s7_cv_admit(s7 *S, int q, const double s[3])              /* tp3g_curve_admit_c9 of the state s in row q, on the curve's present carried words */
{
    const tp3g_tab *t = S->in->tab;
    tp3g_curve_lim l = { 0.0, 0.0, 0.0 };

    if (q > 0) {
        l.V = s7_cv_eff(S, q - 1);
        l.A = t->A[q - 1];
        l.J = t->J[q - 1];
    }
    return tp3g_curve_admit_c9(S->in->curve, &S->cvr, s7_cv_id(S, q), s[0], s[1], s[2], q > 0 ? &l : NULL);
}

static void s7_cv_when(const double s[3], double j, double xe, double h, double *lo, double *hi)   /* times on the step (its first h s) just before / at or after x passes xe */
{
    double l = 0.0;
    int i;

    for (i = 0; i < 80; i++) {
        const double m = 0.5 * (l + h);
        double x, v, a;

        if (m == l || m == h)
            break;
        chk_eval(s[0], s[1], s[2], j, m, &x, &v, &a);
        if (x < xe) l = m;
        else h = m;
    }
    *lo = l;
    *hi = h;
}

/* the reference drive's row limits of one constant-jerk step from s to e (rows r .. q), edge windows included */
static int s7_cv_lawful(const s7 *S, const double s[3], double j, const double e[3], int r, int q)
{
    const tp3g_tab *t = S->in->tab;
    double A = INFINITY, J = INFINITY, Tm = INFINITY;
    const int lo = r > 0 && s[0] <= t->s0[r] + chk_win_w(t->s0[r]) ? r - 1 : r;
    const int hi = q + 1 < t->n && e[0] >= t->s0[q + 1] - chk_win_w(t->s0[q + 1]) ? q + 1 : q;
    int m, k;

    for (m = lo; m <= hi; m++) {
        A = fmin(A, t->A[m]);
        J = fmin(J, t->J[m]);
        if (m >= q) Tm = fmin(Tm, s7_cv_eff(S, m));
    }
    if (!(fabs(j) <= J) || !(fabs(e[2]) <= A) || !(e[1] <= Tm))
        return 0;
    for (m = r + 1; m <= q; m++)
        if (!(e[1] <= s7_cv_eff(S, m)))
            return 0;
    if (s[2] > 0.0 && e[2] < 0.0) {                                  /* the speed peak inside the step */
        const double vp = s[1] - s[2] * s[2] / (2.0 * j);

        for (m = r; m <= q; m++)
            if (!(vp <= s7_cv_eff(S, m)))
                return 0;
    }
    for (m = r + 1; m <= hi; m++) {
        const double xk = t->s0[m], W = chk_win_w(xk);
        const double al = fmin(t->A[m - 1], t->A[m]), vl = fmin(s7_cv_eff(S, m - 1), s7_cv_eff(S, m));

        for (k = 0; k < 2; k++) {
            const double xe = k ? xk + W : xk - W;
            double tl, th, x, v, a, b;

            if (!(s[0] < xe && xe < e[0]))
                continue;
            s7_cv_when(s, j, xe, TP3G_T, &tl, &th);
            chk_eval(s[0], s[1], s[2], j, th, &x, &v, &a);
            chk_eval(s[0], s[1], s[2], j, tl, &x, &x, &b);
            if (!(v <= vl) || !(fabs(a) <= al) || !(fabs(b) <= al))
                return 0;
        }
    }
    return 1;
}

/* 1 = the step to the end acceleration ap keeps the row limits and the curve admits its end state (out: kind 1) */
static int s7_cv_try(s7 *S, const tp3g_curve_carried *from, const double s[3], int r, double ap, s7_cv *out)
{
    const tp3g_tab *t = S->in->tab;
    double ss[4];
    const int c0 = tp3g_step_state(s[0], s[1], s[2], ap, ss);
    int q;

    if (!(ss[1] >= 0.0) || !(ss[0] >= s[0]) || !(ss[0] <= t->s1end))
        return 0;
    q = s7_cv_row(t, ss[0]);
    if (!s7_cv_lawful(S, s, ss[3], ss, r, q))
        return 0;
    S->in->curve->carried = *from;                                   /* every probe starts from the way held for the present state */
    if (!s7_cv_admit(S, q, ss))
        return 0;
    out->kind = 1;
    out->slow = out->last = out->join = out->law = 0;
    out->n = 1;
    out->c0 = c0;
    out->ap = ap;
    memcpy(out->e, ss, sizeof(out->e));
    out->p[0].j = ss[3];
    out->p[0].h = TP3G_T, TP3G_PO(out->p[0]);
    out->car = S->in->curve->carried;
    return 1;
}

/* the curve's own way from s (ADDENDUM-C9.md section 5): its phase words for one step, across a ramp's end point by the row that starts there; never asked
 * again. held = from belongs to s, else s is admitted first. 0 = no way (refused state, refused hand-over, the table end) */
static int s7_cv_way(s7 *S, const tp3g_curve_carried *from, int held, const double st[3], s7_cv *out)
{
    const tp3g_tab *t = S->in->tab;
    tp3g_curve *cu = S->in->curve;
    double s[3] = { st[0], st[1], st[2] }, left = TP3G_T;
    int m = 0, hop, i;

    cu->carried = *from;
    if (!held && !s7_cv_admit(S, s7_cv_row(t, s[0]), s))
        return 0;
    for (hop = 0; hop < S7_CV_PC; hop++) {
        const int q = s7_cv_row(t, s[0]);
        tp3g_curve_piece pc[S7_CV_PC];
        tp3g_curve_lim l = { 0.0, 0.0, 0.0 };
        double es[3], rest = 0.0;
        int np = 0, rc, e;

        if (q > 0) {
            l.V = s7_cv_eff(S, q - 1);
            l.A = t->A[q - 1];
            l.J = t->J[q - 1];
        }
        rc = tp3g_curve_step_way(cu, &S->cvr, s7_cv_id(S, q), s[0], s[1], s[2], left, q > 0 ? &l : NULL, pc, S7_CV_PC - m, &np, es, &rest);
        if (rc < 0)
            return 0;
        for (i = 0; i < np; i++, m++) {
            out->p[m].j = pc[i].j;
            out->p[m].h = pc[i].h, TP3G_PO(out->p[m]);
        }
        memcpy(s, es, sizeof(s));
        if (rc == 0)
            break;
        left = rest;
        if (cu->carried.end_row_id >= s7_cv_id(S, t->n))
            return 0;                                                /* the end of the known rows: the existing landing, or the rest that asks for more */
        e = (int)(cu->carried.end_row_id - s7_cv_id(S, 0));
        cu->carried.end_row_id = TP3G_CURVE_NO_ROW;                  /* the way ends at this point: only the row that starts here is asked */
        cu->carried.c9_active = 0;
        if (!s7_cv_admit(S, e, s))
            return 0;                                                /* a refused hand-over: no way, the stored stop is followed; no state edit */
    }
    if (hop == S7_CV_PC || !m)
        return 0;
    out->kind = 2, out->join = 0;
    out->n = m;
    out->car = cu->carried;
    tp3g_integ(st[0], st[1], st[2], out->p, m, out->e);              /* the generator's chain over the words, as for the tail step */
    out->c0 = -TP3G_VNEG < out->e[1] && out->e[1] < 0.0;
    if (out->c0)
        out->e[1] = 0.0;
    return 1;
}

/* the end acceleration nearest to want that the jerk word tp3g_step_state forms, (ap - a) / T, reaches within |j| <= J. A rounding of the quotient is taken back
 * towards a: the first double from ap with the quotient within J (two neighbours, else by halving between ap and a, where the quotient is 0: it always ends, also when |a| >> |ap|) */
static double s7_cv_reach(double a, double want, double J)
{
    double ap = fmin(fmax(want, a - J * TP3G_T), a + J * TP3G_T);
    for (int n = 0; n < 2 && fabs((ap - a) / TP3G_T) > J; n++)       /* the usual case, word for word as part D */
        ap = nextafter(ap, a);
    if (fabs((ap - a) / TP3G_T) > J) {
        double lo = ap, hi = a, mid = 0.5 * (lo + hi);
        while (mid != lo && mid != hi) {
            if (fabs((mid - a) / TP3G_T) > J) lo = mid; else hi = mid;
            mid = 0.5 * (lo + hi);
        }
        ap = hi;
    }
    return ap;
}

/* the law's end acceleration for a curve proposal: its target is the reduced limit of the rows this step touches (a cruise step is admitted at once). No look-ahead:
 * every slower place further on is the curve's alone (the ceiling of tp3g_target slowed down for them a second time and earlier). A step of the law can reach J T^2 / 2 in
 * speed: at or below a target that is lower than that it is called with J <= vt / (4 T^2), but only from an |acceleration| which that jerk takes back in 2 ms (vt / (2 T)) */
static double s7_cv_law(const s7 *S, double x, double v, double a, const double lim[3])
{
    const tp3g_tab *t = S->in->tab;
    const int qn = s7_cv_row(t, x + v * TP3G_T);
    double vt = INFINITY, low[3] = { lim[0], lim[1], lim[2] };
    int m;

    for (m = s7_cv_row(t, x); m <= qn; m++)
        vt = fmin(vt, s7_cv_eff(S, m));
    if (vt > 0.0 && v <= vt && fabs(a) <= vt / (2.0 * TP3G_T))
        low[0] = fmin(low[0], vt / (4.0 * TP3G_T * TP3G_T));
    return s7_target_law(S->in, x, v, a, vt > 0.0 ? vt - fmin(S7_CAP_DV, 0.125 * vt) : vt, low, 1);   /* 5: the curve reserve of a very low limit */
}

/* a probe of the search after a refused stop proof is a step the curve has not seen: where the curve drives it is asked first (1 = admitted, out = its answer; no curve: 1, as before) */
static int s7_probe_admit(s7 *S, double ap, s7_cv *out)
{
    static const tp3g_curve_carried none = { .end_row_id = TP3G_CURVE_NO_ROW };
    const double st[3] = { S->x, S->v, S->a };

    if (!S->cv_on)
        return 1;
    return s7_cv_try(S, S->cv_c == S->c ? &S->cv_car : &none, st, s7_cv_row(S->in->tab, S->x), ap, out);
}

/*  (SPEC.md sections 2, 3): after a moving start or a row of the stored stop, until the curve's next own step, a row without one takes the joining step: the
 * least braking whose following strongest release is legal and ends in a state the curve admits. The rows on the way are judged on tab->V and tab->A, the highest
 * feed used so far in this publication, not on the new feed. */
/* the largest speed (returned) and |acceleration| *a where the constant-jerk step from s passes xe in its first h s: both ends of the time bracket, and the speed peak
 * when the acceleration crosses 0 inside it ( 3b: on a braking release both fall, so the late end alone reads low) */
static double s7_rl_at(const double s[3], double j, double h, double xe, double *a)
{
    double lo, hi, x, v, al, ah, vl, vh;

    s7_cv_when(s, j, xe, h, &lo, &hi);
    chk_eval(s[0], s[1], s[2], j, lo, &x, &vl, &al);
    chk_eval(s[0], s[1], s[2], j, hi, &x, &vh, &ah);
    v = fmax(vl, vh);
    if (al * ah < 0.0)
        v = fmax(v, s[1] - s[2] * s[2] / (2.0 * j));
    *a = fmax(fabs(al), fabs(ah));
    return v;
}

/* the moving part of the step s -> ss (the speed can end inside the step): its time *h; returns its far end */
static double s7_rl_far(const double s[3], const double ss[4], double *h_)
{
    double h = TP3G_T, xm = ss[0];

    if (!(ss[1] > 0.0)) {
        double l = 0.0, x, v, a;
        int i;

        for (i = 0; i < 80; i++) {
            const double mid = 0.5 * (l + h);

            if (mid == l || mid == h)
                break;
            chk_eval(s[0], s[1], s[2], ss[3], mid, &x, &v, &a);
            if (v > 0.0) l = mid;
            else h = mid;
        }
        chk_eval(s[0], s[1], s[2], ss[3], h, &xm, &v, &a);
    }
    *h_ = h;
    return xm;
}

/* every row border the moving part (h, xm, its far row q) of the step s -> ss passes: speed and, in the release, |acceleration| within the entered row, and the
 * part ends inside the section. 0 = no */
static int s7_rl_borders(const tp3g_tab *t, const double s[3], const double ss[4], double h, double xm, int k, int q, int accel)
{
    double ab;
    int m;

    if (!(xm <= t->s1end))
        return 0;
    for (m = k + 1; m <= q; m++)
        if (!(s7_rl_at(s, ss[3], h, t->s0[m], &ab) <= t->V[m]) || (accel && !(ab <= t->A[m])))
            return 0;
    return 1;
}

/* ask(ap): the step from s to the end acceleration ap (<= 0), then the strongest release until a = 0, each ms with the smallest J of the rows it touches.
 * 1 = yes; 0 = no: not braked enough, or a limit on the way; 2 = the speed ends before the release does: braked too much, only a direction for the halving */
static int s7_rl_ask(s7 *S, const double s[3], double ap)
{
    const tp3g_tab *t = S->in->tab;
    double ss[4], x, v, a, h, xm;
    int k = s7_cv_row(t, s[0]), q, m;

    (void)tp3g_step_state(s[0], s[1], s[2], ap, ss);
    xm = s7_rl_far(s, ss, &h);
    q = s7_cv_row(t, xm);
    if (!s7_rl_borders(t, s, ss, h, xm, k, q, 0))                    /* the step itself: speed only (its acceleration is the step gate's) */
        return 0;
    if (!(ss[1] > 0.0))
        return 2;
    for (x = ss[0], v = ss[1], a = ss[2], k = q; a != 0.0; x = ss[0], v = ss[1], a = ss[2], k = q) {   /* |a| falls by J T each ms or reaches 0 */
        const double st[3] = { x, v, a };
        double J, Jn = t->J[k], an;

        do {
            J = Jn;
            an = s7_cv_reach(a, 0.0, J);
            (void)tp3g_step_state(x, v, a, an, ss);
            xm = s7_rl_far(st, ss, &h);
            q = s7_cv_row(t, xm);
            for (m = k + 1; m <= q; m++)
                Jn = fmin(Jn, t->J[m]);
        } while (Jn < J);
        if (!s7_rl_borders(t, st, ss, h, xm, k, q, 1))
            return 0;
        if (!(ss[1] > 0.0))
            return 2;
        if (!(fabs(ss[2]) < fabs(a)))                                /* 3c: a release that no longer moves a never ends */
            return 0;
    }
    {
        const double e[3] = { x, v, 0.0 };

        S->in->curve->carried = (tp3g_curve_carried){ .end_row_id = TP3G_CURVE_NO_ROW };
        return s7_cv_admit(S, k, e);
    }
}

/* the row's joining step (out: kind 1, join 1; the step gate and the stored-stop proof judge it like every other step). Above J T of positive acceleration: the full
 * -J step, no question. Else the strongest release of this ms (top) if it answers yes, else the least braking that does, by 14 halvings from the hardest braking of
 * this ms (lo): at most 16 questions; taken is the last step that answered yes. When even top ends the speed first, or no question answers yes, there is no joining
 * step: the stored stop is followed. A, J = the smallest of the rows this ms occupies. 0 = no joining step */
static int s7_rl_step(s7 *S, const double s[3], double A, double J, s7_cv *out)
{
    const tp3g_tab *t = S->in->tab;
    double ss[4], ap, Js;
    int c0, i, w;

    do {                                                             /* 3a: a > 0 carries the step past x + v T: the rows the strongest release occupies */
        const int r = s7_cv_row(t, s[0]);
        int q, m, hi;

        Js = J;
        ap = s7_cv_reach(s[2], 0.0, J);
        (void)tp3g_step_state(s[0], s[1], s[2], ap, ss);
        q = s7_cv_row(t, ss[0]);
        hi = q + 1 < t->n && ss[0] >= t->s0[q + 1] - chk_win_w(t->s0[q + 1]) ? q + 1 : q;
        for (m = r > 0 && s[0] <= t->s0[r] + chk_win_w(t->s0[r]) ? r - 1 : r; m <= hi; m++) {
            A = fmin(A, t->A[m] - S7_CAP_DA);
            J = fmin(J, t->J[m]);
        }
    } while (J < Js);
    if (!(s[2] > J * TP3G_T) && (w = s7_rl_ask(S, s, ap)) != 1) {
        double no = ap, yes;
        int have;

        if (w == 2)
            return 0;
        ap = yes = s7_cv_reach(s[2], -A, J);
        if (!(ap < no) || !(w = s7_rl_ask(S, s, ap)))
            return 0;
        have = w == 1;
        for (i = 0; i < 14; i++) {
            const double mid = 0.5 * (ap + no);

            if (mid == ap || mid == no)
                break;                                               /* 3c: no double between: the answer is known */
            w = s7_rl_ask(S, s, mid);
            if (w) ap = mid;
            else no = mid;
            if (w == 1) { yes = mid; have = 1; }
        }
        if (!have)
            return 0;
        ap = yes;
    }
    c0 = tp3g_step_state(s[0], s[1], s[2], ap, ss);
    if (!(ss[1] > 0.0) || !(ss[0] >= s[0]) || !(ss[0] <= t->s1end))
        return 0;
    out->kind = 1;
    out->slow = out->last = 0;
    out->join = 1;
    out->n = 1;
    out->c0 = c0;
    out->ap = ap;
    memcpy(out->e, ss, sizeof(out->e));
    out->p[0].j = ss[3];
    out->p[0].h = TP3G_T, TP3G_PO(out->p[0]);
    out->car = (tp3g_curve_carried){ .end_row_id = TP3G_CURVE_NO_ROW };
    return 1;
}
/* blank lines keep every later __LINE__ */

/* one step's proposal from the state s. First the law's end acceleration inside the curve's reserve and the jerk. Refused: the way out has begun, a braking or the release
 * of a positive acceleration. Its FIRST step is the largest end acceleration the curve admits, by bisection from the hardest braking step (from a > 0: the release to 0,
 * the search must not turn a release into braking; from rest: jerk 0,  point 2). From then on (from->follow) the curve's own way (ADDENDUM-C9.md section 5) is
 * followed until the law's step is admitted again. Searching the largest admitted step anew in every ms rides on the edge of the ramp: it eases, brakes again and swings
 * (jerk reversals, K7). While speeding up, the acceleration limit of the rows of the next ms counts too, else a falling limit is met with a step back. from = the carried
 * words for s when held, else empty. Returns the kind, 0 = no proposal */
static int s7_curve_step(s7 *S, const double s[3], const tp3g_curve_carried *from, int held, double a_law, const double lim[3], s7_cv *out)
{
    const tp3g_tab *t = S->in->tab;
    const int r = s7_cv_row(t, s[0]), qn = s7_cv_row(t, s[0] + s[1] * TP3G_T);
    const int rest = s[1] == 0.0 && s[2] == 0.0, fol = from->follow && !rest;
    double A = lim[1] - S7_CAP_DA, J = lim[0], An, hi, lo;
    s7_cv p;
    int m, i, on;

    for (m = r; m <= qn; m++) {
        A = fmin(A, t->A[m] - S7_CAP_DA);
        J = fmin(J, t->J[m]);
    }
    An = A;
    if (!rest && s[2] >= 0.0) {                                      /* m = qn + 1: the rows of the next ms */
        const double x2 = s[0] + (2.0 * s[1] + 0.5 * (s[2] + fmin(s[2] + J * TP3G_T, A)) * TP3G_T) * TP3G_T;

        for (; m < t->n && t->s0[m] <= x2; m++)
            An = fmin(An, t->A[m] - S7_CAP_DA);
        An = fmin(A, fmax(An, s[2]));
    }
    hi = s7_cv_reach(s[2], fmin(a_law, An), J);
    out->kind = out->slow = out->last = out->join = out->law = 0;
    if (s7_cv_try(S, from, s, r, hi, out)) {
        out->car.follow = 0;
        out->law = 1;
        return S7_CV_COUNT(S, 0), out->kind;
    }
    if (fol && s7_cv_way(S, from, held, s, out) && out->n == 1 && out->p[0].h == TP3G_T && s7_cv_try(S, from, s, r, s7_cv_reach(s[2], out->e[2], J), &p))
        *out = p;                                                    /* one phase over the whole ms is a step like every other one (kind 1): it can be bisected */
    lo = rest ? 0.0 : s7_cv_reach(s[2], s[2] > 0.0 ? 0.0 : -A, J);
    on = !out->kind && (rest || (lo < hi && s7_cv_try(S, from, s, r, lo, out)));
    for (i = 0; on && i < S7_CV_IT; i++) {
        const double mid = 0.5 * (lo + hi);

        if (s7_cv_try(S, from, s, r, mid, &p)) { lo = mid; *out = p; }
        else hi = mid;
    }
    S7_CV_COUNT(S, !out->kind || fol ? 3 : rest ? 1 : 2);
    if (!out->kind && !rest && S->rl_on && s7_rl_step(S, s, A, J, out))
        return out->kind;                                            /* not the curve's step: neither slow nor last */
    if (!out->kind && (rest || fol || !s7_cv_way(S, from, held, s, out)))
        return S7_CV_COUNT(S, 4), out->kind = 0;
    out->car.follow = !rest;
    out->last = !t->open && !out->car.c9_active && out->car.end_row_id == s7_cv_id(S, t->n);        /* an end that may still grow is a slow place like every other one, never the landing */
    out->slow = t->open || out->car.end_row_id != s7_cv_id(S, t->n) || (out->car.c9_active && s[2] > 0.5 * S7_CAP_DA && s7_cv_id(S, r) <= out->car.c9_target_row);
    return out->kind;
}

/* the curve's own way as one step: the step gate, then a proved stop from its end (s7_cand for a list of pieces) */
static int s7_cv_run(s7 *S, const s7_cv *cv, int *ok)
{
    tp3g_kd kdc;
    int bad = 0, rc;

    if ((rc = s7_gate(S, S->x, S->v, S->a, cv->p, cv->n, &bad, NULL, 0)))
        return rc;
    S->r->sg_calls[TP3G_R_TARGET]++;
    *ok = 0;
    if (bad) {
        S->r->sg_refused[TP3G_R_TARGET]++; S1_GREF(S, TP3G_R_TARGET);
        return 0;
    }
    S->kdp = s7_pend(S, &kdc, cv->p, cv->n); S1_KROLE(S, TP3G_R_TARGET);
    if ((rc = s7_run(S, cv->e[0], cv->e[1], cv->e[2], ok)))
        return rc;
    if (!*ok)
        S->r->stop_refused[TP3G_R_TARGET]++;
    return 0;
}

/* ---- the landing (S.latch) ---- */
/* does the landing begin? The stored stop, which ends at xr, ends inside TP3G_ZONE before the section end and behind the last row border at which the allowed braking falls. From
 * there on the place where a stop ends moves continuously with the step. In front of such a border it does not: a stop that ends before the border brakes too hard to be
 * lengthened across it any more, and an aim would be caught there */
static int s7_land_zone(const tp3g_tab *t, double xr)
{
    int k = t->n - 1;

    if (t->open || !(t->s1end - xr <= TP3G_ZONE))                   /* open: more rows may come, the last known one is not the end of the job */
        return 0;
    for (; k > 0 && t->s0[k] > xr; k--)
        if (t->A[k] < t->A[k - 1] * (1.0 - 1e-10))                  /* really lower: rows of the same limit differ by rounding only */
            return 0;
    return 1;
}

/* the highest end acceleration of a step whose speed peak keeps the speed limit of the place (row or feed): the peak in the step and in a next ms that takes the acceleration back to 0
 * with one jerk. In the landing the stored stop is played, so its peak is commanded motion; a cap that needs the full jerk behind the step lets the speed swing around the limit. Above the
 * limit already: no cap, the law brakes. vt = the target speed of a run without a curve */
static double s7_land_cap(const s7 *S, double vt)
{
    const tp3g_tab *t = S->in->tab;
    const int q = s7_cv_row(t, S->x + 1e-9);
    const double J = t->J[q], d = (S->cv_on ? s7_cv_eff(S, q) : fmin(t->V[q], vt)) - 0.5 * S7_CAP_DV - S->v, r = d - 0.5 * S->a * TP3G_T;

    if (r >= 0.0)
        return fmin(r / TP3G_T, J * (sqrt(0.25 * TP3G_T * TP3G_T + 2.0 * r / J) - 0.5 * TP3G_T));
    return d > 0.0 ? S->a - S->a * S->a * TP3G_T / (2.0 * d) : HUGE_VAL;
}

/* how far before the end the stop ends that follows h seconds of the jerk j: negative = past it, NAN = there is no stop, or these h seconds break a limit on their way. on = the table with
 * its last row running on */
static int s7_land_gap(s7 *S, const tp3g_tab *on, double j, double h, double *gap)
{
    tp3g_dsres *d = &S->w->ss.ds;
    double e[3], o[3];
    tp3g_pc p;
    int bad = 0, rc;

    S->r->land_iters++;
    *gap = NAN;
    p.j = j;
    p.h = h, TP3G_PO(p);
    if ((rc = s7_gate(S, S->x, S->v, S->a, &p, 1, &bad, NULL, 0)))
        return rc;
    tp3g_integ(S->x, S->v, S->a, &p, 1, e);
    if (bad || e[1] < 0.0)
        return 0;
    tp3g_dstop(on, e[0], e[1], e[2], d);
    if (d->ok) {
        tp3g_integ(e[0], e[1], e[2], d->pc, d->npc, o);
        *gap = S->in->tab->s1end - o[0];
    }
    return 0;
}

static int s7_cand_at(s7 *S, int role, const double ss[4], int *ok);

long tp3g_s7_land_sum[4];                                           /* of the run: landing aims, their bare tries (not counted: the first one, over the whole ms), aims that hit, most tries of one aim */

/* a row of the landing whose stored stop rec does not end on the end word yet. h3 = the state after this ms along rec, a_law = the law's end acceleration (curve), pr = the curve's
 * proposal or NULL. *ok:
 * 1 = the target step (end acceleration *ap): as far as the law wants, its speed peak kept under the limit; the stop behind it still ends before the end. *own: it is the curve's own step
 *     and its carried words are kept; dropped, the curve would forget the slow place ahead.
 * 2 = the brake must be put on in this ms: the stored stop is LENGTHENED, the target's jerk for a time h, then the direct stop. With h = 0 the stop ends before the end, with h = T past it,
 *     so there is an h whose stop ends ON the end. It is solved with bare stop calculations (the straight line through both ends of the bracket, the middle whenever a try has kept more
 *     than half of it), then judged once, whole, like every stored stop (S->w->sr). It takes the place of the stored stop. When the aim has hit, nothing is calculated again on the
 *     way down. When it has not (the place where the stop ends jumps over the end word, or too many tries), the longest stop found that ends before the end is taken: this ms of it is
 *     played and the next row asks again, from nearer. Every such aim is counted (land_stall).
 * 0 = the stored stop is played for this ms and the next row asks again: it is at least as fast as the target and brakes no harder, or the target is refused for another reason */
static int s7_land(s7 *S, const tp3g_s7rec *rec, const double h3[3], double a_law, const s7_cv *pr, const double lim[3], double *ap, int *own, int *ok)
{
    const tp3g_s7in *in = S->in;
    const double w = 0.5 * TP3G_LAND_TOL;
    double e[4], vt = 0.0, c, hi, lo = 0.0, up = TP3G_T, fl = in->tab->s1end - (S->x + rec->dist) - w, fh;
    tp3g_tab on = *in->tab;
    tp3g_kd kdc;
    int it, rc, mid = 0, hit = 0;

    *ok = 0;
    if (!S->cv_on) {                                                /* no curve in this run: the law alone */
        if (tp3g_target(in, S->c, S->x, S->v, &vt))
            return s7_inv(S->r, TP3G_S7I_CEIL);
        a_law = s7_target_law(in, S->x, S->v, S->a, vt, lim, 0);
    }
    c = fmax(s7_land_cap(S, vt), fmax(S->a - lim[0] * TP3G_T, -lim[1]));
    *own = pr && pr->law && pr->ap <= c;
    hi = *own ? pr->ap : fmin(pr && pr->join ? pr->ap : a_law, c);
    tp3g_step_state(S->x, S->v, S->a, hi, e);
    if (e[1] <= h3[1] && hi <= h3[2])
        return 0;
    if ((rc = s7_cand_at(S, TP3G_R_LAND, e, ok)) || *ok) {          /* the target step: step gate and the proof of its stop, as every step */
        *ap = hi;
        return rc;
    }
    if (in->open && S->a != S->r->kd.xd[2]) {                       /* a rest of acceleration that counted as zero: the lengthened stop is played to its end, so it starts from the published state */
        S->a = S->r->kd.xd[2];
        tp3g_step_state(S->x, S->v, S->a, hi, e);
    }
    on.s1end += 10.0;                                               /* mm, far more than one ms moves the end of a stop */
    if ((rc = s7_land_gap(S, &on, e[3], TP3G_T, &fh)) || fh >= 0.0)
        return rc;                                                  /* refused, and not because of the end */
    S->r->land_aims++;
    fh -= w;
    for (it = 0; it < TP3G_LAND_IT && !hit; it++) {
        const double wid = up - lo;
        double g, h = mid || !(fh < 0.0) ? 0.5 * (lo + up) : lo + wid * fl / (fl - fh);            /* no stop behind up: the middle */

        if (!(lo < h && h < up))
            h = 0.5 * (lo + up);
        if (!(lo < h && h < up))
            break;                                                  /* no number between the two: the place where the stop ends jumps here */
        if ((rc = s7_land_gap(S, &on, e[3], h, &g)))
            return rc;
        if (g >= 0.0) {
            lo = h;
            fl = g - w;
            hit = g <= 0.8 * TP3G_LAND_TOL;                         /* the rest of the tolerance is for the rounding between this figure and the stored stop's own length */
        } else {
            up = h;
            fh = g - w;
        }
        mid = up - lo > 0.5 * wid;
    }
    S->r->land_hit += hit;
    S->r->land_stall += !hit;
    tp3g_s7_land_sum[0]++;
    tp3g_s7_land_sum[1] += it;
    tp3g_s7_land_sum[2] += hit;
    if (it > tp3g_s7_land_sum[3])
        tp3g_s7_land_sum[3] = it;
    if (!(lo > 0.0))
        return 0;
    S->w->ss.lead.j = e[3];
    S->w->ss.lead.h = lo, TP3G_PO(S->w->ss.lead);
    S->kdp = s7_pend(S, &kdc, NULL, 0); S1_KROLE(S, TP3G_R_LAND);   /* a stop from the present state: nothing is pending */
    rc = s7_run(S, S->x, S->v, S->a, ok);
    S->w->ss.lead.h = 0.0;
    if (*ok)
        *ok = 2;
    return rc;
}

static int s7_cand_at(s7 *S, int role, const double ss[4], int *ok)  /* ss = the state after the step and its jerk (tp3g_step_state) */
{
    tp3g_pc p1;
    tp3g_kd kdc;
    int bad = 0, rc;

    p1.j = ss[3];
    p1.h = TP3G_T, TP3G_PO(p1);
    if ((rc = s7_gate(S, S->x, S->v, S->a, &p1, 1, &bad, NULL, 0)))
        return rc;
    S->r->sg_calls[role]++;
    *ok = 0;
    if (bad) {
        S->r->sg_refused[role]++; S1_GREF(S, role);
        return 0;
    }
    S->kdp = s7_pend(S, &kdc, &p1, 1); S1_KROLE(S, role);                          /* the step is published as p1 (s7_pub) */
    if ((rc = s7_run(S, ss[0], ss[1], ss[2], ok)))
        return rc;
    if (!*ok)
        S->r->stop_refused[role]++;
    return 0;
}

static int s7_cand(s7 *S, int role, double ap, int *ok)
{
    double ss[4];

    tp3g_step_state(S->x, S->v, S->a, ap, ss);
    return s7_cand_at(S, role, ss, ok);
}

#ifdef TP3G_S7_KDMEMO
#include <stdlib.h>
/*  A: the composed row of an interior step is computed twice per block call, bit for bit alike: in the dry run on the copy kdc, and again in the write loop on the real kd. tp3g_kd_row is a pure function of (kd, S1, ns1, x, v, a, the list) that
 * returns (m, the tokens, ok, w) and writes kd; scr is scratch (kd_split writes every scr[k] before it reads it). The dry run keeps its row per step slot; the write loop takes it back only when its own kd, x, v, a, S1, ns1 and
 * list are bit-identical (memcmp: signed zeros, every counter and, under TP3G_PIECE_ORIGIN, every origin tag of the list count; the tp3g_kd prefix up to sk and tp3g_pc have no padding, checked below; the  nominal fields by value, s7_kdm_kdeq), else it computes as before. Slots are single use, cleared at every dry run and at
 * every run's start. The tokens are copied whole (all fields, origin tags included); a hit therefore returns what the second call would have written. S1, the cell table and the env are fixed for the run (tp3g_stream7's gate hold), so S1 is keyed by pointer and ns1. */
/* tp3g_kd: the bytes of the prefix up to and including sk (everything tp3g_kd_row reads or writes) are all fields, no padding (checked: std=gnu11, x86-64: 152 bytes, every member 8-aligned). Under TP3G__LOW_PICK (the ordinary build, via tp3g_tab.h) nominal[3]
 * (long double: 10 value bytes + 6 padding each, and 8 alignment bytes before the first) and nominal_ready (+ tail padding) follow: never compared by bytes, see s7_kdm_kdeq. kd_row and its tree never touch them. */
#include <stddef.h>
#define S7_KDM_KDPFX (offsetof(tp3g_kd, sk) + sizeof(((tp3g_kd *)0)->sk))
typedef char tp3g_kdm_kd_nopad[(S7_KDM_KDPFX == sizeof(double) * 6 + sizeof(long) * 9 + sizeof(tp3g_kdsk)) ? 1 : -1];
typedef char tp3g_kdm_kd_whole[(sizeof(tp3g_kd) == S7_KDM_KDPFX) ? 1 : -1];                   /* without the fields the prefix is the whole struct, as in R2 */
typedef char tp3g_kdm_pc_nopad[(sizeof(tp3g_pc) == sizeof(double) * 2
                                ) ? 1 : -1];
#define KDM_STAT(i) ((void)0)

static int s7_kdm_kdeq(const tp3g_kd *a, const tp3g_kd *b)          /* every counter and word by bits (signed zeros, NaN payloads), then the fields; 1 = alike */
{
    return !memcmp(a, b, S7_KDM_KDPFX)
        ;
}

static void s7_kdm_begin(s7 *S)                                     /* every dry run: no slot of an earlier block call */
{
    tp3g_s7kdm *K = &S->w->kdm;
    int k;

    for (k = 0; k < TP3G_PERIOD_MAX; k++)
        K->slot[k].valid = 0;
    K->dead = 0;
    K->nrec = -1;
}

/* the dry run's row of step slot, after its successful tp3g_kd_row (kd0 = the counters before the call; the list is in w->comp) */
static void s7_kdm_store(s7 *S, int slot, const tp3g_kd *kd0, const tp3g_kd *kd1, double x, double v, double a, int npre, const tp3g_s7rec *rec, int nc, int m, const double w[3])
{
    tp3g_s7kdm *K = &S->w->kdm;
    tp3g_s7kdm_slot *P;
    int k;

    if (slot < 0 || slot >= TP3G_PERIOD_MAX || K->dead)
        return;
    if (m < 0 || m > TP3G_CAP2 || npre < 0 || npre > TP3G_S7_KDM_PRE || rec->n < 0 || rec->n > TP3G_SS_RECP + 8) {
        KDM_STAT(5);
        return;
    }
    if (K->nrec < 0) {                                              /* the block end's stop: copied once per dry run, then every row must see the same one */
        memcpy(K->rec, S->w->comp + npre, sizeof(tp3g_pc) * (size_t)rec->n);
        K->nrec = rec->n;
    } else if (K->nrec != rec->n || memcmp(K->rec, S->w->comp + npre, sizeof(tp3g_pc) * (size_t)rec->n)) {
        K->dead = 1;
        KDM_STAT(6);
        return;
    }
    P = &K->slot[slot];
    P->valid = 0;
    P->m = m;
    P->nc = nc;
    P->npre = npre;
    P->ns1 = S->in->ns1;
    P->S1 = S->in->S1;
    P->xva[0] = x;
    P->xva[1] = v;
    P->xva[2] = a;
    P->w[0] = w[0];
    P->w[1] = w[1];
    P->w[2] = w[2];
    P->kd0 = *kd0;
    P->kd1 = *kd1;
    if (npre > 0)
        memcpy(P->pre, S->w->comp, sizeof(tp3g_pc) * (size_t)npre);
    for (k = 0; k < m; k++)
        P->tok[k] = S->w->tok[k];
    P->valid = 1;
    KDM_STAT(0);
}

#define s7_kdm_audit_ret(rc) (rc)

/* the write loop's row of step slot: 1 = P is the slot to take back (all inputs bit-identical; the slot is spent either way), 0 = compute as today; the list is already in w->comp */
static int s7_kdm_try(s7 *S, const tp3g_kd *kd, int slot, double x, double v, double a, int npre, const tp3g_s7rec *rec, int nc, tp3g_s7kdm_slot **out)
{
    tp3g_s7kdm *K = &S->w->kdm;
    tp3g_s7kdm_slot *P;
    double xva[3];
    int ok;

    if (slot < 0 || slot >= TP3G_PERIOD_MAX)
        return 0;
    P = &K->slot[slot];
    if (K->dead || !P->valid) {
        KDM_STAT(2);
        return 0;
    }
    P->valid = 0;
    xva[0] = x;
    xva[1] = v;
    xva[2] = a;
    ok = P->nc == nc && P->npre == npre && K->nrec == rec->n && P->S1 == S->in->S1 && P->ns1 == S->in->ns1 && !memcmp(P->xva, xva, sizeof(xva)) &&
         s7_kdm_kdeq(&P->kd0, kd) && (npre == 0 || !memcmp(P->pre, S->w->comp, sizeof(tp3g_pc) * (size_t)npre)) &&
         !memcmp(K->rec, S->w->comp + npre, sizeof(tp3g_pc) * (size_t)rec->n);
    if (!ok) {
        KDM_STAT(3);
        return 0;
    }
    *out = P;
    return 1;
}

/* the taken-back row: kd, the tokens and the words as tp3g_kd_row leaves them. TEST ONLY audit: the row is computed as today and compared with the slot, bit for bit */
static int s7_kdm_apply(s7 *S, tp3g_kd *kd, const tp3g_s7kdm_slot *P, double x, double v, double a, int nc, int *ok, double w[3])
{
    int m = P->m, k;
    (void)x;
    (void)v;
    (void)a;
    (void)nc;
    memcpy(kd, &P->kd1, S7_KDM_KDPFX);                              /* the prefix only: kd_row never writes nominal / nominal_ready, so the real ones stay as they are */
    for (k = 0; k < m; k++)
        S->w->tok[k] = P->tok[k];
    w[0] = P->w[0];
    w[1] = P->w[1];
    w[2] = P->w[2];
    *ok = 1;
    return m;
}
#else
#define s7_kdm_begin(S) ((void)0)
#define s7_kdm_audit_ret(rc) (rc)
#endif

/* port item 4 (option B): the composed stored stop of an interior state of a block: the pieces of the steps still to play (pre[0..npre-1]), then the block end's stored stop (rec). Built in w->comp; split from the kd counters' own state xd (the
 * state the published steps reached) by tp3g_kd_row, as the block end's stop is. kd is the real counters when the row is written, a COPY in the dry run. *ok 0 = the composed stop is above TP3G_CAP2 tokens (not publishable). m tokens in w->tok, w[3] the declared words;
 * -1 = no row: the list does not fit w->comp (DEFENSIVE: 24 steps of 8 pieces and a stop of at most TP3G_SS_RECP + 8 pieces fit by construction) */
static int s7_comp_kd(s7 *S, tp3g_kd *kd, double x, double v, double a, const tp3g_pc *pre, int npre, const tp3g_s7rec *rec, int *ok, double w[3], int *nc, int slot, int wr)
{ if (tp3g_s7_ck) tp3g_s7_ck();
#ifdef TP3G_S7_KDMEMO
    tp3g_kd kd0 = { .xd = { 0.0 } };                                /* set by the dry run's branch below before use; zeroed so no path can read an unset one */
    tp3g_s7kdm_slot *P = NULL;
    const int use = slot >= 0;
#endif
    int m;

    *nc = npre + rec->n;
    *ok = 0;
    if (npre < 0 || *nc < 1 || *nc > TP3G_SS_RECP + 8 + TP3G_PERIOD_MAX * 8)
        return -1;
    memcpy(S->w->comp, pre, sizeof(tp3g_pc) * (size_t)npre);
    memcpy(S->w->comp + npre, rec->pc, sizeof(tp3g_pc) * (size_t)rec->n);
#ifdef TP3G_S7_KDMEMO
    if (use && wr) {                                                /* the write loop: the dry run's row of this step, if every input is bit-identical */
        if (s7_kdm_try(S, kd, slot, x, v, a, npre, rec, *nc, &P))
            return s7_kdm_apply(S, kd, P, x, v, a, *nc, ok, w);
    } else if (use) {                                               /* the dry run: keep the counters before the call */
        kd0 = *kd;
    }
#else
    (void)slot;
    (void)wr;
#endif
    m = tp3g_kd_row(kd, S->in->S1, S->in->ns1, x, v, a, S->w->comp, *nc, S->w->tok, S->w->scr, TP3G_S7_TOK, ok, w);
#ifdef TP3G_S7_KDMEMO
    if (use && !wr && m >= 0 && *ok)
        s7_kdm_store(S, slot, &kd0, kd, x, v, a, npre, rec, *nc, m, w);
#endif
    return m;
}

/* writes the composed branch row of key c (the state after the published step c - 1) on the real kd counters; *wrote 0 = above TP3G_CAP2 tokens (not written; the dry run makes this unreachable) */
static int s7_comp_write(s7 *S, long c, double x, double v, double a, const tp3g_pc *pre, int npre, const tp3g_s7rec *rec, int *wrote, int slot)
{
    double w[3];
    int ok = 0, nc = 0;
    int m;

    *wrote = 0;
    if (S->sa_n)                                                    /* closed by the loop before any other row */
        return s7_inv(S->r, TP3G_S7I_DEF);
    m = s7_comp_kd(S, &S->r->kd, x, v, a, pre, npre, rec, &ok, w, &nc, slot, 1);

    if (m < 0)
        return s7_inv(S->r, m == -1 ? TP3G_S7I_DEF : TP3G_S7I_SPLIT);
    if (!ok)
        return 0;
    if (s7_ge(S, c, m))                                            /* the no-crossing rule, fail closed */
        return 0;
    s7_fin_fit(S, &S->r->kd, c, w, S->w->tok, &m, 0);              /* the one finalization, shared with the dry passes */
    if (!s7_rcl_write(S, c, rec->kind, "comp_write", w, S->w->tok, m))
        return 0;
    {                                                               /* fail-closed backstop after the last word edit */
        const int dk = s7_dust_at(S->w->tok, m);

        if (dk >= 0) {
            char why[320];

            snprintf(why, sizeof(why), "PUB_DUST comp_write row %ld piece %d of %d h %a %.17g", c, dk, m, S->w->tok[dk].h,
                     S->w->tok[dk].h);
            s7_dead(S, why);
            return 0;
        }
    }
    {                                                               /* the checker's density predicate on the final words; the dry pass refuses first, this is the fail-closed backstop */
        char why[400];

        if (!s7_p17_ok(TP3G_P17_S_COMP, c, S->w->tok, m, why, sizeof(why))) {
            s7_dead(S, why);
            return 0;
        }
    }
    S->sk->branch(S->sk->ctx, c, w[0], w[1], w[2], S->w->tok, m); s7_p19_head(S, w);
    PO_DUMP(c, S->w->tok, m);
    s7_bsize(S, tp3g_bytes_of(S->w->comp, nc));
    S->r->pn.comp_rows++;
    S->r->pn.comp_tokens += m;
    if (m > S->r->pn.comp_max)
        S->r->pn.comp_max = m;
    *wrote = 1;
    return 0;
}
#define s7_block s7_block_raw                                       /* the wrapper below closes the commit_blk timer on every return */

/* the loop itself (M:1079 run_stream7); tp3g_stream7 below wraps it with P1's one guard per run */
/* port item 1 (pN): one PROVED stop per block of up to N = in->period steps of 1 ms. Called at the normal step (the target step without an approach plan, no latch) with a_c, the first step's acceleration. The block is PLANNED first: up to N steps by the
 * target rule, each passing the approach trigger of the loop head (a plan found there ends the block before that step) and its step gate; no stop call inside the block. ONE stop-set call at the block's end state; on a refusal the block is halved
 * (N, N / 2, ... while >= 2), the longer plan's tail being dropped (the target values are pure in x and v, so planning again is the same arithmetic). A block that cannot be proved at size 2 or more is handed back (*done 0): today's per-step path then
 * admits its first step exactly as before. Plan steps, latch steps, tail steps, the final single tick and the rest rows stay per step. Interior steps carry no stored stop: the branch and ck rows are written at the block's end only.
 * Nothing is written before the block is proved and every step's row is known to be writable (the kd dry run below, on a COPY of the kd counters), so a hand-back leaves the run as it was. *done: 0 handed back, 1 committed, 2 dead. */
static int s7_block(s7 *S, double ac0, const s7_cv *cv0, long runs0, long ticks0, int *done)
{
    const tp3g_s7in *in = S->in;
    tp3g_s7res *r = S->r;
    struct { double x, v, a, ss[4]; int c0, join; tp3g_curve_carried car; } q[TP3G_PERIOD_MAX + 1];
    tp3g_kd kdc;
    double x = S->x, v = S->v, a = S->a, lim[3], vt = 0.0, ac = ac0;
    long c = S->c;
    int m = 0, k, rc, bad = 0, mm, ok = 0, j, wrote, dry = 0;       /* dry: why the last dry run refused (0 = it did not) */
    tp3g_pc p1, pa[TP3G_PERIOD_MAX];                                /* pa: one piece per step (the composed lists' first part) */
    tp3g_s7rec *got = NULL;                                          /* taken per tried length inside the halving loop; publication is reached only after an accepted length */
    char why[320]; const int rl0 = S->rl_on;                        /* the block plans ahead; nothing of the lookahead's state is kept unless its steps are published */

    *done = 0; S7_BLK_BEGIN(S); S1_BLK_BEGIN(S);
    for (k = 0; k < in->period && c < in->maxsteps; k++) { if (tp3g_s7_ck) tp3g_s7_ck();
        double ss[4];
        int c0;

        if (k > 0) {
            tp3g_limits(in->tab, x, v, a, lim);
            if (!S->cv_on && tp3g_target(in, c, x, v, &vt))
                return s7_inv(r, TP3G_S7I_CEIL);
            ac = S->cv_on ? s7_cv_law(S, x, v, a, lim) : s7_target_law(in, x, v, a, vt, lim, 0);
        }
        const s7_cv *cv = NULL;
        s7_cv pk;

        if (S->cv_on) {                                             /* the curve proposes; a multi-piece way or no proposal ends the block */
            if (k == 0)
                cv = cv0;
            else {
                const double st[3] = { x, v, a };

                if (s7_curve_step(S, st, &q[m - 1].car, !q[m - 1].join, ac, lim, &pk) && !pk.last)
                    cv = &pk;                                       /* the brake to the section end is not blocked over: its first row opens the exact landing */
            }
            if (!cv || cv->n != 1 || cv->p[0].h != TP3G_T)
                break;
            memcpy(ss, cv->e, sizeof(cv->e)); ss[3] = cv->p[0].j; c0 = cv->c0;
        } else {
            ac = S7_L2B_CAP(in->tab, x, v, a, ac); c0 = tp3g_step_state(x, v, a, ac, ss);   /* part A: the step stays inside the caps ahead */
        }
        p1.j = ss[3];
        p1.h = TP3G_T, TP3G_PO(p1);
        if ((rc = s7_gate(S, x, v, a, &p1, 1, &bad, NULL, 0)))
            return rc;
        if (bad) {
            r->pn.cut_gate++; S1_CUT_GATE(S);
            break;
        }
        q[m].x = x;
        q[m].v = v;
        q[m].a = a;
        memcpy(q[m].ss, ss, sizeof(ss));
        q[m].c0 = c0; q[m].join = cv && cv->join; if (cv && !cv->join) S->rl_on = 0;
        if (cv)
            q[m].car = cv->car;
        m++;
        x = ss[0];
        v = ss[1];
        a = ss[2];
        c++;
    }
    S->rl_on = rl0; r->pn.planned += m; S1_BLK_END(S, k < in->period);
    for (mm = m; mm >= 2; mm /= 2) {
        const double *e = q[mm - 1].ss;

        /* cppcheck-suppress autoVariables ; false: s7_run below clears S->kdp before it returns */
        S->kdp = &kdc; S1_KS(S, mm < m ? S1_K_BLK_HALVED : S->blk_backoff ? S1_K_BLK_TAIL : S1_K_BLK_FIRST);                                            /* the block's mm steps pending, each published as p1 */
        kdc = r->kd; S->kdp_vsum = S->rcl_vsum;                     /* the rounding scale after the pending steps */
        for (j = 0; j < mm && S->kdp; j++) {
            tp3g_tok t1[TP3G_DRY_TOK], t2[TP3G_DRY_TOK];
            const double pre[3] = { kdc.xd[0], kdc.xd[1], kdc.xd[2] };
            int rcd;
            p1.j = q[j].ss[3];
            p1.h = TP3G_T, TP3G_PO(p1);
            if ((rcd = tp3g_kd_step(&kdc, in->S1, in->ns1, &p1, 1, t1, t2, TP3G_DRY_TOK)) < 0)
                S->kdp = NULL;
            else if (rcd > 0)
                S->kdp_vsum = s7_rcl_vsum_next(S->kdp_vsum, pre, t1, rcd, kdc.xd);
        }
        if ((rc = s7_run(S, e[0], e[1], e[2], &ok)))
            return rc;
        r->pn.stop_calls++; S7_BLK_SEEN(S, mm, e, ok); S7_TS_REF(S, mm, m, e, ok);
        if (!ok) {                                                  /* the block end's stop is refused: a shorter block */
            r->pn.halvings++; S7_BLK_BACKOFF(S);                    /* on a stored-stop tail the halvings are backed off */
            continue;
        }
    S1_CB_BEGIN(S); got = s7_take(S, NULL, NULL, NULL);                             /* taken before the dry run: the composed rows (item 4) need the block end's stop; nothing is changed by it */
    if (!got)
        return s7_inv(r, TP3G_S7I_DEF);
    rec_from_ss(S, got);
    for (j = 0; j < mm; j++) {
        pa[j].j = q[j].ss[3];
        pa[j].h = TP3G_T, TP3G_PO(pa[j]);
    }
    {                                                               /* the dry run: every step of the block must be writable (KD cap1), and with in->composed every composed stop (at most TP3G_CAP2 tokens), on a copy of the kd counters; a refused composed stop hands the block back before anything is written */
        tp3g_kd kdc = r->kd; double dv = S->rcl_vsum, pre[3];       /* dv = the rounding scale after the steps of this dry run, as s7_pub leaves rcl_vsum */
        tp3g_tok t1[TP3G_DRY_TOK], t2[TP3G_DRY_TOK]; s7_kdm_begin(S);   /* A: this dry run's composed rows only */

        for (dry = 0, j = 0; j < mm; j++) {
            p1.j = q[j].ss[3];
            p1.h = TP3G_T, TP3G_PO(p1);
            memcpy(pre, kdc.xd, sizeof pre); rc = tp3g_kd_step(&kdc, in->S1, in->ns1, &p1, 1, t1, t2, TP3G_DRY_TOK);
            if (rc < 0 && rc != TP3G_KD_NONE && rc != -1)
                return s7_inv(r, TP3G_S7I_SPLIT);                  /* as s7_pub: any other negative code is the split refusing */
            if (rc < 0) {
                r->pn.handed_back++; S1_HB(S, 0, S1_H_KD_DRY);
                return 0;
            }
            if (rc > 0)
                dv = s7_rcl_vsum_next(dv, pre, t1, rc, kdc.xd);
            if (in->composed && j < mm - 1) {
                double wq[3];
                int okc = 0, nc = 0;

                rc = s7_comp_kd(S, &kdc, q[j].ss[0], q[j].ss[1], q[j].ss[2], pa + j + 1, mm - 1 - j, got, &okc, wq, &nc, j, 0);
                if (rc < 0)
                    return s7_inv(r, rc == -1 ? TP3G_S7I_DEF : TP3G_S7I_SPLIT);
                if (!okc) {
                    r->pn.comp_handed_back++;
                    dry = 1;
                    break;
                }
                {                                                   /* a composed row with dust is never written: refused as for !okc */
                    const int dk = s7_dust_at(S->w->tok, rc);

                    if (dk >= 0) {
                        fprintf(TP3G_ERR, "TP3_COMP_DUST s7_block row %ld piece %d of %d h %a %.17g\n", S->c + j + 1, dk, rc,
                                S->w->tok[dk].h, S->w->tok[dk].h);
                        r->pn.comp_handed_back++;
                        dry = 1;
                        break;
                    }
                }
#ifdef TP3G_GE_PRECHECK
                if (s7_gepre(S, &kdc, S->w->tok, rc, GP_BLK)) {     /* (CO-1a): publication would refuse this composed row */
                    r->pn.comp_handed_back++;
                    dry = 2;
                    break;
                }
#endif
                memcpy(S->w->dtok, S->w->tok, sizeof(tp3g_tok) * (size_t)rc);
                if (in->env->n > TP3G_SA_CELLS || !s7_sa_cells(S) || s7_sa_words(S, kdc.ck, kdc.xd, S->w->dtok, rc) != SA_OK) {     /* the checker would refuse this row's composed stop: refused */
                    r->pn.comp_handed_back++;
                    dry = 1;
                    break;
                }
                if (!s7_fit_stop_admit(S, S->c + j + 1, &kdc, wq, S->w->tok, rc, dv)) {   /* the composed stop would pass the end word: refused */
                    r->pn.comp_handed_back++;
                    dry = 3;
                    break;
                }
            }
        }
    }
        ok = !dry;                                                   /* an inner stop is refused: handed back, its reason in dry */
        break;
    } S7_BLK_END(S, ok);
    if (mm < 2 || !ok) {
        r->pn.handed_back++; if (dry == 1) { S1_HB(S, 0, S1_H_COMP_STOP); } else if (dry == 2) { S1_HB(S, 0, S1_H_GEPRE); } else if (dry == 3) { S1_HB(S, 0, S1_H_FIT_ADMIT); } else { S1_HBM(S, 0, m); }
        return 0;                                                   /* handed back: today's per-step path */
    }
    if (S->sa_n) {                                                  /* this block would publish while rows are held: the loop closes the run first and takes the row again from the commit point */
        *done = 3;
        return 0;
    }
    for (j = 0; j < mm; j++) {
        p1.j = q[j].ss[3];
        p1.h = TP3G_T, TP3G_PO(p1);
        r->pub[TP3G_R_TARGET]++;
        r->clamp_v0 += q[j].c0;
        if ((rc = s7_pub(S, &p1, 1, &wrote)))
            return rc;
        if (!wrote) {                                               /* not reachable after the dry run; as the per-step path would */
            int ns = tp3g_nsplit(in->S1, in->ns1, S->x, S->v, S->a, &p1, 1, NULL);

            if (ns < 0)
                return s7_inv(r, TP3G_S7I_SPLIT);
            snprintf(why, sizeof(why), "KD cap1 at publication: step not written (block step %d of %d; gate count from xg %d, xd - xg %.3e)", j, mm, ns, r->kd.xd[0] - S->x);
            s7_dead(S, why);
            *done = 2;
            return 0;
        }
        S->x = q[j].ss[0];
        S->v = q[j].ss[1];
        S->a = q[j].ss[2];
        S->c++;
        r->steps++; if (S->cv_on && !q[j].join) S->rl_on = 0;       /* the curve's own step was taken */
        if (in->composed && j < mm - 1) {                           /* option B: the interior state's composed stored stop, in row order */
            if ((rc = s7_comp_write(S, S->c, S->x, S->v, S->a, pa + j + 1, mm - 1 - j, got, &wrote, j)))
                return rc;
            if (!wrote) {                                           /* reached only when publication GE refuses a row the dry-run pre-check passed (fail closed) */
                if (!S->r->dead) {                                  /* GE's own text is kept */
                    snprintf(why, sizeof(why), "KD cap2 at publication: composed stop of row %ld not written (block step %d of %d)", S->c, j, mm);
                    s7_dead(S, why);
                }
                *done = 2;
                return 0;
            }
        }
    }
    S->cur = got;
    if (S->cv_on) {
        S->cv_car = q[mm - 1].car;
        S->cv_c = q[mm - 1].join ? -1 : S->c;
    }
    if ((rc = s7_write_ck(S, S->c, S->x, S->v, S->a, got, R7[TP3G_R_TARGET], r->srst.runs - runs0, r->srst.ticks - ticks0, S->latch, got->kind)))
        return rc;
    if (!S->latch && s7_land_zone(in->tab, S->x + got->dist)) {
        S->latch = 1;
        r->latch_step = S->c;
    }
    r->pn.blocks++;
    r->pn.steps += mm;
    *done = 1;
    return 0;
}
#undef s7_block
static int s7_block(s7 *S, double ac0, const s7_cv *cv0, long runs0, long ticks0, int *done)
{
    int rc = s7_block_raw(S, ac0, cv0, runs0, ticks0, done);

    s1_cb_end(S);
    return rc;
}

typedef char tp3g_dry_tok_check[(TP3G_DRY_TOK > TP3G_CAP1) ? 1 : -1];

#ifdef TP3G_GE_PRECHECK
static int s7_body0(const tp3g_s7in *in, tp3g_s7ws *w, const tp3g_sink *sk, tp3g_s7res *r);

/* (W5, W2b): the body with the pre-check's counters of this stream reset before it */
static int s7_body(const tp3g_s7in *in, tp3g_s7ws *w, const tp3g_sink *sk, tp3g_s7res *r)
{
    int rc;

    memset(gepre_n, 0, sizeof(gepre_n));
    memset(gepre_ref, 0, sizeof(gepre_ref));
    rc = s7_body0(in, w, sk, r); W10T_FIN(in, r, rc)
    return rc;
}
#else
#define s7_body0 s7_body
#endif

/* 2 C3: d rows were released below the window: the one stored row number of this loop follows, the checker's cell at the published state (the KD chain). The curve,
 * its row view and its carried words hold logical rows and slots: nothing of them moves */
static void s7_moved(s7 *S, int d)
{
    S->base += d;
    S->sa_ncell = 0;                                   /* the held run's copy of the cells starts at the window's first row */
    if (S->r->kd.ck < d)
        tp3g_ring_refuse(__FILE__, __LINE__, "checker's cell at the published state", S->r->kd.xd[0]);
    S->r->kd.ck -= d;
}

/* The curve over the rows known now. Full at the run's start; later only the new rows and as far back as they change it (tp3g_curve_update stops by itself): the row view is the base columns
 * of the mirrored table, slot = logical row & 2047. first_changed = the first logical row that is new */
static void s7_curve_rows(s7 *S, uint64_t first_changed)
{
    const tp3g_s7in *in = S->in;

    S->cvr.first = s7_cv_id(S, 0);
    S->cvr.end_x = in->tab->s1end;
    S->cvr.feed = in->feed;
    S->cv_on = tp3g_curve_update(in->curve, &S->cvr, first_changed, s7_cv_id(S, in->tab->n)) == 0;
    S->cv_c = -1;                                      /* an append is a moving start: the way held so far is forgotten, the joining step is armed */
    S->rl_on = S->cv_on && S->v > 0.0;
}

/* the table has new rows, or its end is now the true end with another end word: what was derived from the old end is taken again */
static void s7_grown(s7 *S)
{
    const tp3g_tab *t = S->in->tab;

    S->sa_ncell = 0;
    if (S->r->kd.ck + 1 < S->in->ns1 && S->r->kd.xd[0] >= S->in->S1[S->r->kd.ck] - TP3G_CUR_EPS)
        S->r->kd.ck++;                                 /* the published chain ended on the last driven row: the checker had the next cell already and went one on with that piece (tp3chk.c walk_piece); the chain here could not (tp3g_kd_step). Only with a last driven row thinner than the end margin */
    if (S->cvr.x)
        s7_curve_rows(S, S->in->curve->end);
    S->latch = S->cur && s7_land_zone(t, S->x + S->cur->dist);
}

/* the curve of this run from its first row on (the tables do not change mid-run) */
static void s7_curve_start(s7 *S)
{
    const tp3g_s7in *in = S->in;
    const int cc = in->tab->cc_off;                                 /* the base of the mirrored columns; 0 in a dense table */

    if (!in->curve || in->tab->n < 1 || in->tab->n > TP3G_CURVE_ROWS || in->normal_zero)
        return;
    S->cvr = (tp3g_curve_rows){ in->tab->s0 - cc, in->tab->V - cc, in->tab->A - cc, in->tab->J - cc, in->row_target, in->feed, 0, 0, in->tab->s1end, 0.0, 0.0, 0 };
    in->curve->valid = 0;
    s7_curve_rows(S, 0);
}

/* ---- LIMITS AXIS BY AXIS (tp3g_axis.h). V, A and J of the rows do not count for such a job. The end, the borders of the rows, the rest and the words that go out keep the rules of every other job ----
 * the pair as it goes out: the step p (NULL: none) and the stop got behind it are cut at the borders of the rows on copies of the chain, by the writer's own trial run, and have to be writable. The judge looks at the
 * motion itself, not at every cut of it. *ok = 1: the record is complete */
static int s7_axis_words(s7 *S, const tp3g_pc *p, const double e[3], tp3g_s7rec *got, int *ok)
{
    tp3g_tok t1[TP3G_DRY_TOK], t2[TP3G_DRY_TOK];
    tp3g_kd k1 = S->r->kd, k2;
    double w[3], o[3], vsum = S->rcl_vsum;
    int m, okr = 0, k;

    *ok = 0;
    if (p) {
        m = tp3g_kd_step(&k1, S->in->S1, S->in->ns1, p, 1, t1, t2, TP3G_DRY_TOK);
        if (m < 1 || m > TP3G_CAP1)
            return 0;
        vsum = s7_rcl_vsum_next(vsum, S->r->kd.xd, t1, m, k1.xd);
    }
    if (got->n) {                                                   /* as s7_pubchk */
        k2 = k1;
        m = tp3g_kd_row(&k2, S->in->S1, S->in->ns1, k1.xd[0], k1.xd[1], k1.xd[2], got->pc, got->n, S->w->dtok, S->w->dscr, TP3G_S7_TOK, &okr, w);
        if (m < 0 || !okr)
            return 0;
        for (k = 0; k < m; k++)
            if (!tp3_h_valid(S->w->dtok[k].h))
                return 0;
#ifdef TP3G_GE_PRECHECK
        if (s7_gepre(S, &k2, S->w->dtok, m, GP_PUB))
            return 0;
#endif
        if (!s7_fit_stop_admit(S, S->c, &k2, w, S->w->dtok, m, vsum))
            return 0;
    }
    if (!tp3g_axis_ok(S->ax, S->r->kd.xd, p, p ? 1 : 0, k1.xd, got->pc, got->n))
        return 0;
    tp3g_axis_keep(k1.xd, got->pc, got->n);
    got->total = 0.0;
    for (k = 0; k < got->n; k++)
        got->total += got->pc[k].h;
    got->nt = 0;
    got->dist = 0.0;
    if (got->n) {
        tp3g_integ(e[0], e[1], e[2], got->pc, got->n, o);
        got->dist = o[0] - e[0];
        if (tp3g_cs_ticks(got->total, &got->nt))
            return s7_inv(S->r, TP3G_S7I_TICKS);
    }
    got->kind = got->origin = TP3G_K7_C5;
    *ok = 1;
    return 0;
}

/* the stop behind the start state: at rest an empty one, in motion the one that is stored there */
static int s7_axis_first(s7 *S, tp3g_s7rec *got, int *ok)
{
    const double st[3] = { S->x, S->v, S->a };

    *ok = 0;
    got->n = 0;
    if ((S->v != 0.0 || S->a != 0.0) && !tp3g_axis_start(S->ax, st, got->pc, TP3G_SS_RECP, &got->n))
        return 0;
    return s7_axis_words(S, NULL, st, got, ok);
}

/* the pair of this row: its step (*ap = the acceleration at its end) and the complete stop behind it in got. *ok = 0: none, the stored stop goes on */
static int s7_axis(s7 *S, const tp3g_s7rec *rec, tp3g_s7rec *got, double *ap, int *ok)
{
    const double st[3] = { S->x, S->v, S->a };
    tp3g_pc p;
    double ss[4];

    *ok = 0;
    if (tp3g_s7_pump)
        tp3g_s7_pump();                                             /* publish queued batches between the searches */
    if (!tp3g_axis_find(S->ax, S->c, st, rec->pc, rec->n, S->in->tab->s1end, !S->in->tab->open, &p.j, got->pc, TP3G_SS_RECP, &got->n))
        return 0;
    *ap = S->a + p.j * TP3G_T;
    tp3g_step_state(S->x, S->v, S->a, *ap, ss);                     /* the step as the commit of the loop writes it */
    p.j = ss[3];
    p.h = TP3G_T, TP3G_PO(p);
    return s7_axis_words(S, &p, ss, got, ok);
}

/* from this rest on the rows drive, as in an ordinary job: no pair was found from it. What obeys the rows obeys every axis */
static void s7_axis_leave(s7 *S)
{
    S->ax = NULL;
    s7_curve_start(S);
    S->latch = s7_land_zone(S->in->tab, S->x);
}

static int s7_body0(const tp3g_s7in *in, tp3g_s7ws *w, const tp3g_sink *sk, tp3g_s7res *r)
{
    s7 S;
    tp3g_s7in without_ceil;
    tp3g_s7rec *got = NULL, *tmp;
    tp3g_pc *pp = w ? w->pad : NULL;
    long runs0, ticks0;
    long win_next = 0;                                              /* port item 5c-1: the next window boundary (a row index) */
    int rc, ok = 0, bad = 0, k, nf = 0, nr = 0;
    char why[320], gt[160];

    if (!r)
        return TP3G_GATE_INVALID;
    memset(r, 0, sizeof(*r));
    if (!in || !w || !sk || !sk->stream || !sk->branch || !sk->ck || !in->tab || !in->env || !in->S1 || !in->ss ||
        !tp3g_gate_tab_ok(in->tab) || !tp3g_gate_env_ok(in->env) || in->ss->tab != in->tab ||
        !fin(in->x0) || !fin(in->v0) || !fin(in->a0) || !fin(in->feed) || in->maxsteps < 0)
        return s7_inv(r, TP3G_S7I_ENTRY);
    if (in->period < 0 || in->period > TP3G_PERIOD_MAX || in->period > TP3G_PERIOD_BUILT || in->composed < 0 || in->composed > 1)   /* port step 1: 0 and 1 are today's generator; a larger setting is refused, never run as N = 1 */
        return s7_inv(r, TP3G_S7I_PERIOD);
    if (in->ax && (in->period > 1 || in->composed || in->ceil))     /* a job judged axis by axis has a stop of its own behind every step (tp3g_section.c sets it so) */
        return s7_inv(r, TP3G_S7I_PERIOD);
    if (!tp3g_p17_period_valid()) {                                 /* a direct non-RT entry without a validated servo period publishes nothing (no callback has run yet) */
        fprintf(TP3G_ERR, "P17 entry refused: tp3g_p17_period_ns %llu is not a validated servo period (0 < P_ns < 10^9); nothing was published\n", (unsigned long long)tp3g_p17_period_ns);
        return s7_inv(r, TP3G_S7I_ENTRY);
    }
    memset(&S, 0, sizeof(S));
    if (in->ceil && tp3g_ceil_init(in->ceil, in->tab, in->env->s1, in->env->n, sk->ceil, sk->ctx))   /* P-1: the env's own n */
        return s7_inv(r, TP3G_S7I_CEIL);                            /* M:1080 ceil = SMOOTH.Ceil(tab), new for every run (S1.5a) */
    S.in = in;
    S.w = w;
    S.sk = sk;
    S.r = r; s7_kdm_begin(&S);                                      /* A: nothing of an earlier run's rows */
    S.cv_c = -1;
    S.ax = in->ax;
    if (!S.ax)
        s7_curve_start(&S);
    for (k = 0; k < 6; k++)
        w->rec[k].pc = w->buf[k];
    r->latch_step = -1; w->ss.lead.h = 0.0;
    tp3g_kd_open(&r->kd, in->S1, in->ns1, in->x0, in->v0, in->a0);  /* M:1095 xd */
    S.x = in->x0;
    S.v = in->v0;
    S.a = in->a0;
    /* (SPEC.md section 2): armed at every moving start, until the curve's first own step; a row takes the joining step only when the curve has none */

    S.rl_on = S.cv_on && S.v > 0.0;

    S.kdp = &r->kd; S1_KS(&S, S1_K_OTHER);                                               /* nothing pending at the start state */
    if (S.ax) {
        if ((rc = s7_axis_first(&S, &w->rec[0], &ok)))
            return rc;
        if (!ok) {                                                  /* no stop is stored behind this state: the rows drive */
            fprintf(TP3G_ERR, "tp3g_stream7: limits axis by axis: no stop is stored behind the start at %.9g mm with %.9g mm/s: the rows drive\n", S.x, S.v);
            s7_axis_leave(&S);
            S.rl_on = S.cv_on && S.v > 0.0;
        }
    }
    if (!S.ax && (rc = s7_run(&S, S.x, S.v, S.a, &ok)))      /* M:1141-1147 the start state */
        return rc;
    r->start_runs = r->srst.runs;
    r->start_ticks = r->srst.ticks;
    S.cur = &w->rec[0];
    if (!ok) {
        r->dead = 1;
        snprintf(r->dead_why, sizeof(r->dead_why), "start state has no legal stop");
        S.cur->n = 0;                                               /* cur = (None, None, None): never read (the loop does not run) */
    } else if (!S.ax)
        rec_from_ss(&S, S.cur);
    S.c = 0;
    S.latch = 0;
    if (!r->dead) {                                                 /* M:1185-1188 */
        if ((rc = s7_write_ck(&S, 0, S.x, S.v, S.a, S.cur, "start", r->start_runs, r->start_ticks, S.latch, S.cur->kind)))
            return rc;
        if (s7_land_zone(in->tab, S.x + S.cur->dist)) {
            S.latch = 1;
            r->latch_step = 0;
        }
    }
    long aimed_c = -1;                                              /* the row whose stored stop has just been lengthened to the end */
    long one_c = -1;                                                /* the row whose stored stop is shorter than one tick and that found no step: the padded final tick plays it */
    long pg_row = 0, pg_c = -1, pg_it = 0;                          /* progress guard: window start row, last row seen, iterations on it */
    double pg_x = in->x0;
    while (!r->dead && S.c < in->maxsteps) { W10T_TICK(S.c, in) S1_HEAD(&S, in); /* M:1189 */
        {   /* no row count ends a section; this refuses a run that does not advance. It counts only while the commanded feed is > 0:
             * normal_zero (set exactly when ovr == 0.0) or a zero commanded speed restarts the window. Pause, held start and dwell never reach this
             * head (the run is blocked inside the sink, or the generator is not running). Reads S.c / S.x only; writes nothing the generator reads. */
            long gc = S.c;
            double gx = S.x, vcmd = in->feed;
            const char *pg_why = NULL;
            long pg_n = 0, pg_lim = 0;
            int held = 0;
            if (in->row_target) {
                int lo = TP3G_ROW_LO(in->env), hi = in->ns1 - 1;
                while (lo < hi) {
                    int mid = lo + (hi - lo) / 2;
                    if (in->S1[RR_IDX(mid, in->env->slot_mask)] <= S.x) lo = mid + 1;
                    else hi = mid;
                }
                vcmd = in->row_target[RR_IDX(lo, in->env->slot_mask)];
            }
            held = in->normal_zero;
            if (held || !(vcmd > 0.0)) {
                pg_row = gc; pg_x = gx; pg_c = gc; pg_it = 0;
            } else {
                if (gc - pg_row >= TP3G_PG_ROWS) {                   /* tumbling window */
                    if (!(gx - pg_x > TP3G_PG_DS)) {                 /* stalled, backward or NaN */
                        pg_why = "rows"; pg_n = gc - pg_row; pg_lim = TP3G_PG_ROWS;
                    } else {
                        pg_row = gc; pg_x = gx;
                    }
                }
                if (gc != pg_c) {
                    pg_c = gc; pg_it = 0;
                } else if (++pg_it > TP3G_PG_ITERS && !pg_why) {     /* a loop that writes no row */
                    pg_why = "iters"; pg_n = pg_it; pg_lim = TP3G_PG_ITERS;
                }
            }
            if (pg_why) {
                char pg_msg[384];
                int cell = TP3G_ROW_LO(in->tab);
                while (cell + 1 < TP3G_ROW_HI(in->tab) && in->tab->s0[RR_IDX(cell + 1, in->tab->slot_mask)] <= S.x) cell++;
                snprintf(pg_msg, sizeof(pg_msg), "tp3g_s7: PROGRESS_STALL site tp3g_stream7.c:%d reason %s row %ld cell %d s_now %.17g s_prev %.17g v %.17g a %.17g"
                         " stall_steps %ld limit %ld s_end %.17g", __LINE__, pg_why, (long)S.c, cell, gx, pg_x, S.v, S.a, pg_n, pg_lim, in->env->end);
                fprintf(TP3G_ERR, "%s\n", pg_msg);
                s7_dead(&S, pg_msg);
                break;
            }
        }
        if (in->opportunity && !in->opportunity()) {
            S.sa_drop = 1;                                          /* the private opportunity expired: the held rows are not published */
            s7_dead(&S, "moving opportunity expired");
            break;
        }
        if (in->open) { S.x = r->kd.xd[0]; S.v = r->kd.xd[1]; S.a = fabs(r->kd.xd[2]) <= 0.5 * S7_CAP_DA ? 0.0 : r->kd.xd[2]; }   /* the rule of tp3g_curve.h: within half the reserve it counts as zero, as in a closed run; else what is left of an acceleration is corrected step by step down below 2^-300, where the splitter refuses it. : an open run continues from the published state, the words the checker replays */
        tp3g_s7rec *rec = S.cur;
        if (in->winfn && in->winrows > 0 && S.c > 0 && S.c >= win_next) {       /* port item 5c-1: the window head */
            SA_BOUNDARY();                                          /* the held run ends before the window head call */
            win_next = (S.c / in->winrows + 1) * in->winrows;
            if (in->stop_x) *in->stop_x = S.cur ? S.x + S.cur->dist : S.x;
            if (in->at_x) *in->at_x = S.x;
            const double end0 = in->env->end, stop0 = S.cur ? S.x + S.cur->dist : S.x; const int wfr = in->winfn(in->winctx, S.c);
            if (in->open && in->open->moved) { s7_moved(&S, in->open->moved); in->open->moved = 0; }
            if (wfr == 2) {
                if (in->open) { in->open->gc = S.c; in->open->gend = end0; in->open->gstop = stop0; if (end0 - stop0 <= TP3G_ZONE) { in->open->pend = stop0; in->open->pend_on = 1; } } s7_grown(&S);   /* the rows came while this stop runs to the old end: a rest there is a rest at the open end */
            } else if (wfr) {
                r->stopped = 1; S1_WSTOP(&S);
                r->stopped_c = S.c;
                break;
            }
        }
        /* 5c-2 retry only (ceil_off_row > 0): once, here in the main loop after the last released head callback, the ceiling is dropped. The steps of a
         * block planned before this row (s7_block / s7_pblock read S.in at their start) keep the ceiling their real start used. */
        if (in->ceil && in->ceil_off_row > 0 && S.c >= in->ceil_off_row) {
            SA_BOUNDARY();                                          /* the held run ends at the context change */
            without_ceil = *in;
            without_ceil.ceil = NULL;
            in = S.in = &without_ceil;
        }
        long nt = rec->nt;
        double a_h = 0.0, h3[3] = { 0.0, 0.0, 0.0 }, lim[3];        /* h3 = the state after this ms along the stored stop, a_h = its acceleration */
        /* the stored stop ends on the end word (or has just been lengthened to it): it is played, nothing is calculated any more */
        const int play = nt > 0 &&
                         (S.ax || !in->normal_zero) &&              /* feed 0 brakes at once, wherever the stored stop ends; axis by axis the stored stop is this braking */
                         ((S.ax && in->normal_zero) || aimed_c == S.c || (S.latch && in->tab->s1end - (S.x + rec->dist) <= TP3G_LAND_TOL));
        int mode = -1, have_got = 0;
        double got_ap = 0.0;
        int got_cv = 0;                                             /* the taken step is the curve's proposal (its kind) */
        s7_cv pr, pr6;

        runs0 = r->srst.runs;
        ticks0 = r->srst.ticks;
        got = NULL;
        if (!S.ax && !S.cv_on && in->row_target && r->kd.xd[2] > TP3G_RCL_A) {   /* up to the standstill bound it counts as none; only where the curve does not drive */
            double target, jl[3], J, peak;
            if (tp3g_target(in, S.c, r->kd.xd[0], r->kd.xd[1], &target) ||
                tp3g_env_lim(in->env, r->kd.xd[0], r->kd.xd[0], jl))
                return s7_inv(r, TP3G_S7I_CEIL);
            /* bridge rows compare the speed peak of the state, the same expression as producer and checker */
            J = jl[2] * (1.0 - 1e-7);
            peak = r->kd.xd[2] > 0.0 ? r->kd.xd[1] + (r->kd.xd[2] / J) * (r->kd.xd[2] * 0.5) : r->kd.xd[1];
            if (peak > target) {
                SA_BOUNDARY();
                if ((rc = remove_acceleration(&S, runs0, ticks0))) return rc;
                continue;
            }
        }
        if (in->normal_zero) {
            S.latch = 0;
            if (nt == 0 && S.c > 0) {
                if (r->kd.xd[1] != 0.0 || r->kd.xd[2] != 0.0)
                    s7_dead(&S, "zero target has a nonzero checked endpoint");
                else r->rest = 1;
                break;
            }
        }
        if (nt == 0) {                                              /* P37 / P38 M:1297-1320 */
            SA_BOUNDARY();
            /* a restart (feed 0, hold, pause) that stands at the section end has nothing left to drive: it is finished like every other rest at the end, and the exact final
             * step closes the gap. Stock does the same (tp.c tpCheckEndCondition: close to the target, so it is done) */
            if (S.c > 0 || (in->x0 > in->tab->s0[0] && !in->normal_zero && in->env->end - S.x <= TP3G_ZONE && !way_left(in, r->kd.xd[0]))) {
                const double gap = in->env->end - S.x;
                int go = gap > TP3G_ZONE;                           /* the motion drives on from this rest */

                go = go || ((!in->open || in->open->closed) && way_left(in, r->kd.xd[0]));      /* an open job takes the rows or the close first (below) */
                if (!go && S.x != in->env->end && fabs(S.v) <= 1e-9 && fabs(S.a) <= 1e-6 && fabs(in->env->end - S.x) <= 1e-9
                ) {
                    r->snaps++;
                    S.x = in->env->end;
                    S.v = 0.0;
                    S.a = 0.0;
                }
                if (in->open && (in->open->mark == S.c + 1 || (in->open->pend_on && fabs(S.x - in->open->pend) <= 2.0 * TP3G_LAND_TOL)) && in->env->end - S.x > 0.0 && (go || !in->open->closed)) {   /* ADDENDUM-W2 2.2 / 2.3: counted apart, also for 0 < gap <= ZONE; restart from rest */
                    in->open->mark = 0; in->open->pend_on = 0;
                    in->open->nrest++;
                    fprintf(TP3G_ERR, "tp3g_stream7.c:%d TP3_OPEN_REST nopen_rest %d row %ld x %.9f end %.9f gap %.9f latch %d\n", __LINE__, in->open->nrest, (long)S.c, S.x, in->env->end, gap, (int)S.latch);
                    S.latch = s7_land_zone(in->tab, S.x);           /* as at every rest the motion drives on from */
                    a_h = 0.0;
                } else if (go) {
                    const double x_i = r->interior;                 /* the interior rest before this one */
                    int n_i;

                    r->interior = S.x;
                    r->nstall = r->ninterior && x_i + 1e-9 >= in->tab->s0[s7_cv_row(in->tab, S.x + 1e-9)] ? r->nstall + 1 : 1;       /* in a further row: progress */
                    n_i = ++r->ninterior; r->ni_c = S.c; r->ni_v = S.v; r->ni_a = S.a; r->ni_gap = gap; fprintf(TP3G_ERR, "tp3g_stream7.c:%d INTERIOR_REST sid %#llx c %ld x %.17g v %.17g a %.17g s_end-x %.17g ninterior %d\n", __LINE__, tp3g_rest_sid, (long)S.c, S.x, S.v, S.a, gap, r->ninterior); if (in->open) fprintf(TP3G_ERR, "tp3g_stream7.c:%d OPEN_REST_UNMATCHED c %ld x %.17g last growth at c %ld: known end %.17g stop end %.17g; place awaited %d %.17g mark %ld\n", __LINE__, (long)S.c, S.x, in->open->gc, in->open->gend, in->open->gstop, in->open->pend_on, in->open->pend, in->open->mark);
                    if (r->nstall > TP3G_S7_STALL) {
                        s7_dead(&S, "stall loop: more than 20 interior rests in one row of the table");
                        break;
                    }
                    if (n_i >= 2 && gap > TP3G_ZONE && S.x - x_i < 1e-6) {
                        snprintf(why, sizeof(why), "stall loop: an interior rest gained under 1e-6 mm since the previous one (x %.9f)", S.x);
                        s7_dead(&S, why);
                        break;
                    }
                    S.latch = s7_land_zone(in->tab, S.x);           /* as at a run's start: the stored stop is empty and ends here */
                    a_h = 0.0;
                } else {
                    if (fabs(r->kd.xd[1]) > TP3G_RCL_V || fabs(r->kd.xd[2]) > TP3G_RCL_A) {   /* the stream end */
                        tp3g_rcl o = { r->kd.xd[1], r->kd.xd[2], TP3G_RCL_V, 0.0, 0.0, in->env->end - r->kd.xd[0], 1 };

                        tp3g_rest_diag(NULL, "nt0_end", S.c, -1, &o, -1);
                        s7_dead(&S, "rest refused at the stream end: the published chain is not at rest (TP3_REST_FIT line)");
                        break;
                    }
                    if (in->open && !in->open->closed) {    /* 2: an open job never rests on a provisional end: take the rows or the close first (the poll waits for them) */
                        if (in->stop_x) *in->stop_x = S.cur ? S.x + S.cur->dist : S.x;
                        if (in->at_x) *in->at_x = S.x;
                        const int pfr = in->open->poll ? in->open->poll(in->open->ctx, S.c) : 0;
                        if (pfr == 3) {                             /* one step that stands: the block is filled up (tp3_prod.c, open_grow) */
                            int wrote;
                            pp[0].j = 0.0;
                            pp[0].h = TP3G_T, TP3G_PO(pp[0]);
                            if ((rc = s7_pub(&S, pp, 1, &wrote)))
                                return rc;
                            if (!wrote) {
                                s7_dead(&S, "a step that stands was not written");
                                break;
                            }
                            S.c++;
                            r->steps++;
                            if ((rc = s7_final_row(&S, S.c, S.x)))
                                return rc;
                            continue;
                        }
                        if (in->open->moved) { s7_moved(&S, in->open->moved); in->open->moved = 0; }
                        if (pfr == 2) in->open->mark = S.c + 1;     /* ADDENDUM-W2 2.1: an OPEN REST: rows arrived at rest on the known end */
                        if (pfr == 2) {
                            s7_grown(&S);
                            continue;
                        }
                        if (pfr || !in->open->closed) fprintf(TP3G_ERR, "tp3g_stream7.c:%d TP3_STOP rest poll rc %d closed %d row %ld x %.9f end %.9f\n", __LINE__, pfr, in->open->closed, (long)S.c, S.x, in->env->end);
                        if (pfr || !in->open->closed) { r->stopped = 1; S1_WSTOP(&S); r->stopped_c = S.c; break; }   /* rebuild error, or nothing came (abort / supersede): no rest, no creep */
                        if (way_left(in, r->kd.xd[0]))
                            continue;                               /* the close came at rest with a way left: once more, now as a rest of a closed job */
                    }
                    r->rest = 1; W10T_MODE('r')
                    break;
                }
            } else
                a_h = 0.0;
        /* P39 M:1321-1356 the final single tick: a stored stop of one tick that ends at the section end, or whose row found no other step. Elsewhere (at very low speed
         * every stop is that short: v <= J T^2 / 4) the row goes the normal way like every other row; played at once it was a standstill inside the section */
        } else if (nt == 1 && (one_c == S.c || in->tab->s1end - (S.x + rec->dist) <= TP3G_LAND_TOL
                               || in->normal_zero
                              )) {
            SA_BOUNDARY();
            int npp, wrote;
            double tot, xe;

            npp = tp3g_pad_rest(rec->pc, rec->n, pp, TP3G_SS_RECP + 8, &tot); W10T_MODE('1')
            if (npp < 0)
                return s7_inv(r, TP3G_S7I_DEF);
            npp = s7_fit_final(&S, pp, npp, TP3G_SS_RECP + 8);
            if (npp && in->normal_zero) {                           /* a moving zero ends at exact rest or not at all */
                const int n0 = npp;

                npp = s7_fit_zero_rest(&S, pp, n0, TP3G_SS_RECP + 8);
                if (!npp) {
                    tp3g_kd e;
                    const int ok_e = s7_pend(&S, &e, pp, n0) != NULL;

                    snprintf(why, sizeof(why), "normal zero: no exact rest words (s7_fit_zero_rest) chain %d x %a v %a a %a",
                             ok_e, ok_e ? e.xd[0] : 0.0, ok_e ? e.xd[1] : 0.0, ok_e ? e.xd[2] : 0.0);
                    s7_dead(&S, why);
                    break;
                }
            }
            if (npp && !in->normal_zero                             /* the step end of the final tick, as published */
            ) {
                tp3g_kd e = r->kd;
                tp3g_tok t1[TP3G_DRY_TOK], t2[TP3G_DRY_TOK];
                const int me = tp3g_kd_step(&e, in->S1, in->ns1, pp, npp, t1, t2, TP3G_DRY_TOK);

                if (me >= 1 && me <= TP3G_CAP1 && (fabs(e.xd[1]) > TP3G_RCL_V || fabs(e.xd[2]) > TP3G_RCL_A)) {
                    const int n0 = npp;
                    double sk0[3], out0[3];
                    int k0;
                    const double s0 = rcl_walk(r->kd.xd, t1, me, out0, sk0, &k0);
                    tp3g_rcl o = { e.xd[1], e.xd[2], fmax(TP3G_RCL_V, 4.0 * 0x1p-53 * (S.rcl_vsum + s0)), k0 >= 0 ? t1[k0].j : 0.0,
                                   k0 >= 0 ? t1[k0].h : 0.0, in->env->end - e.xd[0], 1 };

                    npp = fabs(e.xd[1]) <= o.B && fabs(e.xd[2]) <= TP3G_RCL_A ? s7_fit_zero_rest(&S, pp, n0, TP3G_SS_RECP + 8) : 0;
                    tp3g_rest_diag(npp ? &S.rcl_n : NULL, "final_tick", S.c + 1, -1, &o, npp ? 1 : -1);
                    if (!npp) {
                        s7_dead(&S, "rest refused at the final tick: no exact rest words for the step end (TP3_REST_FIT line)");
                        break;
                    }
                }
            }
            if (npp)                                                /* the final tick's terminal words */
                npp = s7_i715_polish(&S, pp, npp);
            if (!npp) {
                s7_dead(&S, "final single-tick step exceeds the table end");
                break;
            }
            bad = 0;
            if (!S.ax && (rc = s7_gate(&S, S.x, S.v, S.a, pp, npp, &bad, gt, sizeof(gt))))      /* S.ax: judged when the stop was found */
                return rc;
            r->sg_calls[TP3G_R_FINAL]++;
            if (bad) {
                r->sg_refused[TP3G_R_FINAL]++;
                snprintf(why, sizeof(why), "final single-tick step fails its own step gate: %s", gt);
                s7_dead(&S, why);
                break;
            }
            if (!S.ax) {
                int ad = tp3g_admit(in->env, S.x, S.v, S.a, pp, npp, gt, (int)sizeof(gt), &r->alog);
                if (ad == TP3G_GATE_INVALID)
                    return s7_inv(r, TP3G_S7I_GATE);
                if (ad != 1) {
                    r->admit_fail++;
                    snprintf(why, sizeof(why), "final single-tick stop fails the admission gate: %s", gt);
                    s7_dead(&S, why);
                    break;
                }
            }
#ifdef TP3G_P19_ON
            {                                                       /* the padded final tick ends where the empty branch will stand: its serialized step end at the checker's chain, judged before s7_pub writes the step (both builds) */
                double pe[3];

                if (s7_p19_step_end(&S, pp, npp, pe) && !(fabs(pe[1]) <= TP3G_RCL_V && fabs(pe[2]) <= TP3G_RCL_A)) {
                    snprintf(why, sizeof(why), "P19 PUB_REST final padded tick row %ld: the terminal step ends at v %a a %a, outside the checker's rest bounds (|v| <= 1e-9, |a| <= 1e-6)", S.c, pe[1], pe[2]);
                    s7_dead(&S, why);
                    break;
                }
            }
#endif
            if ((rc = s7_pub(&S, pp, npp, &wrote)))
                return rc;
            if (!wrote) {
                snprintf(why, sizeof(why), "KD cap1 at publication: final tick of %d pieces not written", npp);
                s7_dead(&S, why);
                break;
            }
            xe = S.x + rec->dist;
            S.c++;
            r->steps++;
            r->final_single++;
            if ((rc = s7_final_row(&S, S.c, xe)))
                return rc;
            S.x = xe;
            S.v = 0.0;
            S.a = 0.0;
            tmp = s7_take(&S, NULL, NULL, NULL);
            if (!tmp)
                return s7_inv(r, TP3G_S7I_DEF);
            tmp->n = 0;
            tmp->nt = 0;
            tmp->dist = tmp->total = 0.0;
            tmp->kind = tmp->origin = TP3G_K7_REST;
            S.cur = tmp;
            continue;
        } else if (!play && !S.ax && (rc = s7_ah(&S, rec, h3)))
            return rc;
        if (S.ax && !play && tp3g_axis_other(S.ax)) {               /* a piece on which the way is no measure for an axis (a turn with little way) has come into view. What obeys the rows obeys every axis: they drive on from the first row
                                                                     * from which they have a complete stop, found as at every start in motion; until then the pairs of this job go on */
            ok = nt == 0;
            if (!ok) {
                S.kdp = &r->kd; S1_KS(&S, S1_K_OTHER);
                if ((rc = s7_run(&S, S.x, S.v, S.a, &ok)))
                    return rc;
            }
            if (ok) {
                SA_BOUNDARY();
                fprintf(TP3G_ERR, "tp3g_stream7: limits axis by axis: a turn, or U, V or W farther than the path, comes into view at %.9g mm with %.9g mm/s: the rows drive on\n", S.x, S.v);
                s7_axis_leave(&S);
                if (nt > 0) {
                    got = s7_take(&S, NULL, NULL, NULL);
                    if (!got)
                        return s7_inv(r, TP3G_S7I_DEF);
                    rec_from_ss(&S, got);
                    S.cur = got;
                    S.latch = s7_land_zone(in->tab, S.x + got->dist);
                    continue;                                       /* the row is taken again with this stop, as behind a stop that was made longer */
                }
            }
        }
        if (S.ax && !play) {
            got = s7_take(&S, NULL, NULL, NULL);
            if (!got)
                return s7_inv(r, TP3G_S7I_DEF);
            mode = TP3G_R_TARGET;
            const int seen = tp3g_axis_other(S.ax);

            if ((rc = s7_axis(&S, rec, got, &got_ap, &have_got)))
                return rc;
            if (!seen && tp3g_axis_other(S.ax))                     /* it has come into view in this very row: the rows are asked before a step goes out that knows it */
                continue;
            if (!have_got) {                                        /* no pair: the stored stop goes on; a rest without one is driven from the rows in this very row */
                got = NULL;
                if (nt == 0)
                    s7_axis_leave(&S);
            }
        }
        if (!S.ax) {
            a_h = h3[2]; tp3g_limits(in->tab, S.x, S.v, S.a, lim); S1_LIM(&S, lim);
        }
        /* every tail row is probed. The blind pT tail period (1, 2, 4, ... rows played from the same stored
         * stop without a probe) is gone: acceptance along a stored stop is not monotone (k8b_084, k8b_110, k8b_112), so a blind row could
         * skip a row the probe accepts and the stream's phase would depend on the period's grid */
        double vt = 0.0, a_c = 0.0, a_law = 0.0;
        int cvk = 0;
        if (S.cv_on && !play) {                                              /* the curve proposes on EVERY moving row, in the latch zone too: what the removed approach plan did there */
            const double st[3] = { S.x, S.v, S.a };
            const int held = S.cv_c == S.c;
            static const tp3g_curve_carried cv_none = { .end_row_id = TP3G_CURVE_NO_ROW };

            a_c = a_law = s7_cv_law(&S, S.x, S.v, S.a, lim);
            cvk = s7_curve_step(&S, st, held ? &S.cv_car : &cv_none, held, a_c, lim, &pr);
            if (cvk == 1)
                a_c = pr.ap;
            if (S.latch && cvk && pr.slow)
                S7_CV_COUNT(&S, 5);
        }
        /* the landing (S.latch, s7_land_zone) takes every row, except while a slow place before the end binds: there the curve drives on (SOLUTION.md section 2). It also takes a row at
         * rest from which no step of a whole ms fits any more: the whole move is one aim */
        if (play || S.ax) {                                         /* the tail step below plays it; axis by axis: the pair of this row is there, or the tail step follows */
        } else if ((S.latch && !(cvk && pr.slow)) || (nt == 0 && S.cv_on && !cvk)) {
            int own = 0;

            mode = TP3G_R_LAND; W10T_MODE('D') W10T_PB()
            if ((rc = s7_land(&S, rec, h3, a_law, cvk ? &pr : NULL, lim, &got_ap, &own, &ok)))
                return rc; W10T_PE(8)
            if (ok) {
                got = s7_take(&S, NULL, NULL, NULL);
                if (!got)
                    return s7_inv(r, TP3G_S7I_DEF);
                rec_from_ss(&S, got);
            }
            if (ok == 2) {                                          /* the lengthened stop is the stored stop of this row now: the row is taken again and plays it */
                SA_BOUNDARY();
                S.cur = got;
                aimed_c = S.c;
                continue;
            }
            got_cv = own;
            have_got = ok;
        } else {                                                    /* P42 M:1431-1457 the normal step (ILAND off) */
            S.ts_ref = -1;                                                 /* the row's block-try fact, reset */

            if (!S.cv_on) {                                         /* no curve in this run: the law alone */
                if (tp3g_target(in, S.c, S.x, S.v, &vt))                   /* M:1430 */
                    return s7_inv(r, TP3G_S7I_CEIL);
                a_c = s7_target_law(in, S.x, S.v, S.a, vt, lim, 0);
            }

            if (in->period > 1 && (!S.cv_on || (cvk && !pr.last && pr.n == 1 && pr.p[0].h == TP3G_T))) {   /* port item 1: a block of up to N steps with ONE proved stop at its end */
                int pdone = 0; W10T_MODE('B') W10T_PB()

                if ((rc = s7_blk_try(&S, rec, a_c, cvk ? &pr : NULL, runs0, ticks0, &pdone)))   /* halvings backed off on a stored-stop tail */
                    return rc; W10T_PE(0)
                if (pdone == 3) {
                    SA_BOUNDARY();                                  /* close (a refusal ends the loop), then the row is taken again */
                    continue;
                }
                if (pdone == 2)
                    break;
                if (pdone == 1)
                    continue;
            } W10T_MODE('t') W10T_PB()
            if (cvk == 2) {                                         /* the curve's own way: gate and stored stop, not asked of the curve again */
                if ((rc = s7_cv_run(&S, &pr, &ok)))
                    return rc;
            } else if (S.cv_on && !cvk) {
                ok = 0;                                             /* no proposal: the stored stop is followed, never a step the curve did not give */
            } else {                                                /* one constant-jerk step (the curve's kind 1, or the law when no curve drives) */
            r->pn.tgt_calls += !S7_TS_SKIP(&S, rec); if ((rc = S7_TS_CAND(&S, rec, TP3G_R_TARGET, a_c, &ok)))   /* not made on a tail row whose full first block try was refused */
                return rc; W10T_PE(1)
            }
            if (ok) {
                mode = TP3G_R_TARGET;
                got = s7_take(&S, NULL, NULL, NULL);
                if (!got)
                    return s7_inv(r, TP3G_S7I_DEF);
                rec_from_ss(&S, got);
                got_ap = a_c;
                got_cv = cvk;
                have_got = 1;
            } else {
                double lo = a_h, hi = a_c, mid;
                int i, ok_m = 0;

                /* a refused own way (or a row without a proposal) is not replaced by a bisection: the stored stop is followed */
                for (i = 0; i < 6 && (!S.cv_on || (cvk == 1 && !pr.join)) && !S7_TS_SKIP(&S, rec); i++) {
                    mid = 0.5 * (lo + hi); r->pn.bis_calls++; W10T_PB()
                    ok_m = 0; if (s7_probe_admit(&S, mid, &pr6) && (rc = S7_TS_CAND(&S, rec, TP3G_R_BISECT, mid, &ok_m)))
                        return rc; W10T_PE(2 + i)
                    if (ok_m) {
                        lo = mid;
                        if (!got) {
                            got = s7_take(&S, NULL, NULL, NULL);
                            if (!got)
                                return s7_inv(r, TP3G_S7I_DEF);
                        }
                        rec_from_ss(&S, got);
                        got_ap = mid; if (S.cv_on) { pr = pr6; got_cv = 1; }
                        have_got = 1;
                        mode = TP3G_R_BISECT; W10T_MODE('b')
                    } else
                        hi = mid;
                }
            }
        }
        if (in->normal_zero && !have_got && !S.ax) {
            s7_dead(&S, "no feasible normal zero-target step");
            break;
        }
        if (!have_got) {                                            /* P45 M:1459-1508 the tail step */
            double o[3], x2, v2, a2, tot = 0.0;
            int wrote;
            tp3g_s7rec *tail;

            if (nt == 0) {
                s7_dead(&S, "no legal step from rest (stored stop empty): stall");
                break;
            }
            if (nt == 1) {                                          /* shorter than a tick: the padded final tick above plays it */
                one_c = S.c;
                continue;
            }
            if (tp3g_cut_first(rec->pc, rec->n, w->cut1, TP3G_SS_RECP + 8, &nf, w->cut2, TP3G_SS_RECP + 8, &nr) < 0)
                return s7_inv(r, TP3G_S7I_SPLIT);
            bad = 0;
            if (!S.ax && (rc = s7_gate(&S, S.x, S.v, S.a, w->cut1, nf, &bad, gt, sizeof(gt))))   /* S.ax: judged when the stop was found */
                return rc;
            r->sg_calls[TP3G_R_TAIL]++;
            if (bad) {
                r->sg_refused[TP3G_R_TAIL]++;
                snprintf(why, sizeof(why), "tail step (first tick of the stored stop) fails its own step gate: %s", gt);
                s7_dead(&S, why);
                break;
            }
            tp3g_integ(S.x, S.v, S.a, w->cut1, nf, o);
            x2 = o[0];
            v2 = o[1];
            a2 = o[2];
            if (-TP3G_VNEG < v2 && v2 < 0.0) {
                v2 = 0.0;
                r->clamp_v0++;
            }
            for (k = 0; k < nr; k++)
                tot += w->cut2[k].h;
            if (tot <= 1e-12)
                nr = 0;
            tail = s7_take(&S, rec, NULL, NULL); W10T_MODE('T')
            if (!tail)
                return s7_inv(r, TP3G_S7I_DEF);
            memcpy(tail->pc, w->cut2, sizeof(tp3g_pc) * (size_t)nr);
            tail->n = nr;
            tail->kind = TP3G_K7_TAIL;
            tail->origin = rec->origin;
            tail->total = 0.0;
            for (k = 0; k < nr; k++)
                tail->total += tail->pc[k].h;
            if (nr) {
                tp3g_integ(x2, v2, a2, tail->pc, nr, o);
                tail->dist = o[0] - x2;
            } else
                tail->dist = 0.0;
            if (nr == 0)
                tail->nt = 0;
            else if (tp3g_cs_ticks(tail->total, &tail->nt))
                return s7_inv(r, TP3G_S7I_TICKS);
            if (nr && !S.ax) {                                      /* M:1476-1481 R3's gate on the rest */
                int ad = tp3g_admit(in->env, x2, v2, a2, tail->pc, nr, gt, (int)sizeof(gt), &r->alog);
                if (ad == TP3G_GATE_INVALID)
                    return s7_inv(r, TP3G_S7I_GATE);
                if (ad != 1) {
                    r->admit_fail++;
                    snprintf(why, sizeof(why), "tail stored stop fails the admission gate: %s", gt);
                    s7_dead(&S, why);
                    break;
                }
            }
            if (s7_diag_tailchk()) (void)s7_tailchk(&S, w->cut1, nf, tail->pc, nr, S.c + 1, s7_pubchk);   /* counted and printed only, the result is not used; OFF by default */
            /* does this row join the held run (its step prepared and held, one branch fitted at the run's end)? Not the path, not a held feed, not an empty remainder */
            double sa_lim[3] = { 0.0, 0.0, 0.0 };
            const int sa_can = in->composed && in->period > 1 && nr > 0 && S.p19_hd && in->env->n <= TP3G_SA_CELLS && s7_sa_cells(&S) && tp3g_p17_period_valid()
                               && !in->normal_zero
                               && !tp3g_env_lim(in->env, x2, x2 + tail->dist, sa_lim);
            if (S.sa_n) {
                const int brk = s7_sa_break(&S, sa_can, sa_lim);

                if (brk) {
                    if ((rc = s7_sa_close(&S)))
                        return rc;
                }
                if (S.sa_refused)
                    break;
            }
            if (!sa_can && !s7_tail_p17(&S, w->cut1, nf, tail->pc, nr, S.c + 1, why, sizeof(why))) {   /* the remainder's P17 verdict BEFORE its paired step reaches the stream sink (s7_pub) */
                s7_dead(&S, why);
                break;
            }
            int sa_m = 0;
            if (sa_can) {
                if (!S.sa_n)
                    s7_sa_begin(&S, rec, sa_lim);
                const int on = s1_w_begin(&S);                      /* the preparation is row-commit time, as s7_pub's */
                rc = s7_step_prep(&S, w->cut1, nf, &wrote, &sa_m);     /* the exact published words, held */
                s1_w_end(&S, on);
            } else
                rc = s7_pub(&S, w->cut1, nf, &wrote);
            if (rc)
                return rc;
            if (!wrote) {
                if (!S.sa_n)
                    S.sa_src = NULL;
                snprintf(why, sizeof(why), "KD cap1 at publication: tail step of %d pieces not written", nf);
                s7_dead(&S, why);
                break;
            }
            r->pub[TP3G_R_TAIL]++;
            r->tail_origin[rec->origin]++;
            if (in->period > 1)                                     /* port item 2 (pT V2), every tail step is probe-decided, none is blind */
                r->pn.tail_periods++;
            S.x = x2;
            S.v = v2;
            S.a = a2;
            S.c++;
            r->steps++;
            S.cur = tail;
            if (S.ax)                                               /* a feed change may start from this state */
                tp3g_axis_keep(r->kd.xd, tail->pc, tail->n);
            if (!sa_can) {
                if ((rc = s7_write_ck(&S, S.c, S.x, S.v, S.a, tail, "tail", r->srst.runs - runs0, r->srst.ticks - ticks0, S.latch, TP3G_K7_TAIL)))
                    return rc;
            } else {
                if ((rc = s7_sa_hold(&S, tail, sa_m, r->srst.runs - runs0, r->srst.ticks - ticks0)))
                    return rc;
                if (S.c % in->period == 0) {                        /* the period boundary row writes its branch: the run ends here */
                    if ((rc = s7_sa_close(&S)))
                        return rc;
                    if (S.sa_refused)
                        break;
                }
            }
            if (!S.latch && s7_land_zone(in->tab, S.x + tail->dist)) {
                S.latch = 1;
                r->latch_step = S.c;
            }
            if (!S.latch)                                           /* the stored stop brakes harder than the curve: behind this row the curve may have no step, as at a moving start */
                S.rl_on = S.cv_on && S.v > 0.0;
            continue;
        }
        {                                                           /* M:1509-1543 the step published */
            SA_BOUNDARY();
            double ss[4];
            tp3g_pc p1;
            int c0, wrote;

            if (got_cv == 2) {                                      /* the curve's own way is published as the words it was proved on */
                r->pub[mode]++;
                r->clamp_v0 += pr.c0;
                if ((rc = s7_pub(&S, pr.p, pr.n, &wrote)))
                    return rc;
                if (!wrote) {
                    int ns = tp3g_nsplit(in->S1, in->ns1, S.x, S.v, S.a, pr.p, pr.n, NULL);
                    if (ns < 0)
                        return s7_inv(r, TP3G_S7I_SPLIT);
                    snprintf(why, sizeof(why), "KD cap1 at publication: step not written (gate count from xg %d, xd - xg %.3e)", ns, r->kd.xd[0] - S.x);
                    s7_dead(&S, why);
                    break;
                }
                S.x = pr.e[0];
                S.v = pr.e[1];
                S.a = pr.e[2];
            } else {
            c0 = tp3g_step_state(S.x, S.v, S.a, got_ap, ss);
            p1.j = ss[3];
            p1.h = TP3G_T, TP3G_PO(p1);
            r->pub[mode]++;
            r->clamp_v0 += c0;
            if ((rc = s7_pub(&S, &p1, 1, &wrote)))
                return rc;
            if (!wrote) {
                int ns = tp3g_nsplit(in->S1, in->ns1, S.x, S.v, S.a, &p1, 1, NULL);
                if (ns < 0)
                    return s7_inv(r, TP3G_S7I_SPLIT);
                snprintf(why, sizeof(why), "KD cap1 at publication: step not written (gate count from xg %d, xd - xg %.3e)", ns, r->kd.xd[0] - S.x);
                s7_dead(&S, why);
                break;
            }
            S.x = ss[0];
            S.v = ss[1];
            S.a = ss[2];
            }
            S.c++;
            r->steps++;
            S.cur = got;
            if (got_cv) {
                S.cv_car = pr.car;
                S.cv_c = pr.join ? -1 : S.c; if (!pr.join) S.rl_on = 0;
            }
            if ((rc = s7_write_ck(&S, S.c, S.x, S.v, S.a, got, R7[mode], r->srst.runs - runs0, r->srst.ticks - ticks0, S.latch, got->kind)))
                return rc;
            if (!S.latch && s7_land_zone(in->tab, S.x + got->dist)) {
                S.latch = 1;
                r->latch_step = S.c;
            }
        }
    } W10T_END(in, r) S1_TAIL(&S);
    if (S.sa_drop)
        s7_sa_drop(&S);
    else if ((rc = s7_sa_close(&S)))                                /* no held step is left behind */
        return rc;
    if (S.sa_refused) {                                             /* the writer's own reason for the refused row */
        r->dead = 1;
        memcpy(r->dead_why, S.sa_dead_why, sizeof r->dead_why);
    }
    if (!r->dead && !r->rest && !r->stopped) {                      /* P46 M:1544-1547 (a loop ended by winfn is not a maxsteps death) */
        r->dead = 1;
        snprintf(r->dead_why, sizeof(r->dead_why), "maxsteps (%ld) reached without rest", in->maxsteps);
    }
    r->runs = r->srst.runs;
    r->ticks = r->srst.ticks;
    r->x_end = S.x;
    r->v_end = S.v;
    r->a_end = S.a;
    r->xd_end[0] = r->kd.xd[0];
    r->xd_end[1] = r->kd.xd[1];
    r->xd_end[2] = r->kd.xd[2];
    return 0;
}

/* the one section-end rule. Every stop and end plan of a run aims at the end word less
 * M; only the aim moves. env->end (the declared word: publication, checker, rest rows, RT snap) is never changed, and the planner's
 * copy of the table gets its word back before the call returns.
 *
 *   M = (S7_END_M_ULP_TICK x n + S7_END_M_ULP_BASE) x ulp(max(1, |x0|, |end|)),   n = s7_end_ticks(in)
 *
 * Effect of one tp3_piece_eval on the END position of a stop, in U = ulp(P), P = max(1, |x0|, |end|), u = 2^-53, u P < U,
 * travel D <= P (path coordinates are >= 0), stop speed V, duration t, D = V t / 2:
 *   per tick (the one extra evaluation the 1 ms cut adds; the sum over the n cuts): position sum 0.5, speed rounding 2 u V carried
 *   to the end 1.5, acceleration rounding carried to the end 1.0, the cut duration h - room 0.75: 3.75 -> 4.
 *   base: CAP1 pieces in the replay and in the planned walk, each with the whole remaining time, 0.5 + 4 + 4 -> 9, and the rounding
 *   of the cubic's own difference term, gamma_6 x 3 D -> 18 per walk: 2 x (16 x 9 + 18) = 324.
 * NOT bounded by the per-tick term: the re-rounding of the pieces that both walks share when a stored stop holds more than CAP1
 * pieces (tick-cut stops); that is covered by measurement only ( RESULT.md). */
#define S7_END_M_ULP_TICK 4.0
#define S7_END_M_ULP_BASE (2.0 * (TP3G_CAP1 * 9.0 + 18.0))

/* n: the 1 ms ticks of the longest stop any ONE cell's limits allow in this run, from the run's inputs. Per cell i: the reach speed is
 * the lowest of V[i] and the speeds from which a jerk- or acceleration-limited stop still fits in the travel; the acceleration such a
 * stop can start with is taken off first; the cell that holds x0 also carries v0 and a0. A stop that crosses cells of different limits
 * can take longer than one cell's stop: that is not bounded here ( RESULT.md). */
/* the stop time (s) of cell i's own limits with travel D, the one formula of both scans below. D only lowers a and v, so
 * D = INFINITY (an open job: its travel is not known yet) is never smaller than any finite D. */
static double s7_row_stop_s(const tp3g_s7in *in, int i, double D)
{
    const tp3g_tab *t = in->tab;
    double V = t->V[RR_IDX(i, t->slot_mask)], A = t->A[RR_IDX(i, t->slot_mask)], J = t->J[RR_IDX(i, t->slot_mask)];
    int head = ((i == TP3G_ROW_LO(t) && !t->released) || t->s0[RR_IDX(i, t->slot_mask)] <= in->x0) && (i == TP3G_ROW_HI(t) - 1 || t->s0[RR_IDX(i + 1, t->slot_mask)] > in->x0);
    double a = fmin(A, cbrt(6.0 * D * J * J));
    double v = fmin(V, fmin(cbrt(D * D * J), sqrt(2.0 * A * D)));

    if (head) {
        a = fmax(a, fabs(in->a0));
        v = fmax(v, fabs(in->v0));
    }
    v += a * a / (2.0 * J);
    return a / J + (v * J >= A * A ? v / A + A / J : 2.0 * sqrt(v / J));
}

/* The ticks of the longest of these stops. A closed section (in->open NULL or closed): every row of the table, D = its travel, as before;
 * the result is kept, so a later call on the same rows reads nothing. An open job: only the rows appended since the last call, without D,
 * a running maximum. At the close the caller sets closed = 1, n = 0, ts = 0.0: the next call is the one exact scan. */
static double s7_end_ticks(const tp3g_s7in *in)
{
    const tp3g_tab *t = in->tab;
    struct tp3g_s7open *o = in->open;
    const double D = o && o->nod ? INFINITY : fabs(in->env->end - in->x0);
    double ts = o ? o->ts : 0.0;

    for (int i = o && o->n > TP3G_ROW_LO(t) ? o->n : TP3G_ROW_LO(t); i < TP3G_ROW_HI(t); i++)
        ts = fmax(ts, s7_row_stop_s(in, i, D));
    if (o) {
        o->ts = ts;
        o->n = TP3G_ROW_HI(t);
    }
    return ceil(ts / TP3G_T) + 2.0;
}

static double s7_end_margin(const tp3g_s7in *in)
{
    double p = fmax(1.0, fmax(fabs(in->x0), fabs(in->env->end)));
    const double m = (S7_END_M_ULP_TICK * s7_end_ticks(in) + S7_END_M_ULP_BASE) * (nextafter(p, INFINITY) - p);

    /* the end of an open job is only the last row it may drive on: a stop must not end in the window of the row behind it, whose limits it has not seen */
    return in->open && !in->open->closed ? m + 2.0 * chk_win_w(in->env->end) : m;
}

/* P1: the full table guard once per run. When in->tab and in->env pass it, they are registered for the body's run
 * (tp3g_gate_hold) and the previous registration is put back after it; a table or env that fails is not registered, and the body refuses
 * it at its own entry test (TP3G_S7I_ENTRY) exactly as before. Every result and every refusal site is unchanged.
 * P3 F1: the guard runs only after the body's own pointer tests (s7_body's entry, in its order: r, in, w, sk and its three sinks,
 * tab, env, S1, ss, ap), so a call the body refuses on a NULL pointer reads no table, as before P1. */
int tp3g_stream7(const tp3g_s7in *in, tp3g_s7ws *w, const tp3g_sink *sk, tp3g_s7res *r)
{
    tp3g_gate_held prev = { NULL, NULL };
    double word = 0.0;
    int held = 0, aimed = 0, rc = 0;

    if (r && in && w && sk && sk->stream && sk->branch && sk->ck && in->tab && in->env && in->S1 && in->ss &&
        tp3g_gate_tab_ok(in->tab) && tp3g_gate_env_ok(in->env)) {
        tp3g_gate_hold(in->tab, in->env, &prev);
        held = 1;
    }
    /* the stop builders, the approach and the fits read tab->s1end. A start state at or past the aim, or a last cell shorter
     * than M, keeps the word itself. */
    if (held) {
        double aim = in->env->end - s7_end_margin(in);

        word = in->tab->s1end;
        if (word == in->env->end && aim > in->tab->s0[RR_IDX(TP3G_ROW_HI(in->tab) - 1, in->tab->slot_mask)] && in->x0 < aim) {
            in->tab->s1end = aim;
            aimed = 1;
        }
    }
    rc = s7_body(in, w, sk, r);
    if (aimed || (held && in->stop_x))
        in->tab->s1end = in->env->end;                              /* the declared word again for the caller (section.c, creep); word == env->end when aimed; a grown table has the new end */
    if (held)
        tp3g_gate_restore(&prev);
    return s7_kdm_audit_ret(rc);                                    /* A: TEST ONLY audit summary, else rc */
}

/* (R-A): after the table of an open job grew, aim the stop builders at the new end again (the rule of tp3g_stream7 above) */
void tp3g_stream7_reaim(const tp3g_s7in *in)
{
    const double aim = in->env->end - s7_end_margin(in);
    if (in->tab->s1end == in->env->end && aim > in->tab->s0[RR_IDX(TP3G_ROW_HI(in->tab) - 1, in->tab->slot_mask)])
        in->tab->s1end = aim;
}
