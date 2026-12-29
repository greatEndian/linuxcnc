/* tp3g_stream7.h: , chunk S1.4b (PORT-MAP.r3 P36-P42, P43, P45, P46, P36b, P46b): M's run_stream7 (M:1079-1577) with
 * the frozen switches (KD_LAND, KD_CAPS, KD_XD, MODE set, COALESCE 2, SNAP, GRIDEND; ILAND off); target(c, x, v) = vstar(c) = feed, or Ceil.target(feed, x, v) when in->ceil is set (S1.5a, SMOOTH_ON); the
 * one place the global target enters the loop: tp3g_target). StopSet.ref and the candidate log s0_cand.tsv (P33) are not ported: the
 * three published files do not depend on them (the S1.4b control). The rows go to the caller's sink as M writes them. nRT only; the
 * caller owns the work space (tp3g_s7ws, about 6 MB). */
#ifndef TP3G_STREAM7_H
#define TP3G_STREAM7_H
#include <limits.h>                    /* LONG_MAX */
#include <stdio.h>                     /* FILE, for the Stage 1 formatters below */
#include "tp3g_stream.h"
#include "tp3g_stopset.h"
#include "tp3g_curve.h"
#include "tp3g_io.h"
#include "tp3g_ceil.h"
#include "tp3g_axis.h"
#include "tp3chk_eval.h"                 /* chk_cell_t, the checker's own cell type */

#define TP3G_ZONE 0.05                 /* gen2.py:26 ZONE (M:43) */
#define TP3G_MAXSTEPS6 40000           /* M:53; no product bound any more, kept for the legacy test drivers only */
/* the product passes TP3G_S7_UNBOUNDED; a run that does not advance is refused by progress, not by a row count. */
#define TP3G_S7_UNBOUNDED LONG_MAX
#define TP3G_PG_ROWS 2000              /* = TP3G_CREEP_MAX (tp3g_section.h), asserted in tp3_prod.c */
#define TP3G_PG_DS (TP3G_RCL_V * TP3G_T * TP3G_PG_ROWS)   /* 2e-9 mm: s must advance more than this per TP3G_PG_ROWS rows */
#define TP3G_PG_ITERS 4096                               /* loop iterations without a new row */
#define TP3G_LAND_TOL 5e-10            /* M:70 */
#define TP3G_LAND_IT 60                /* bare stop calculations of one landing aim: the upper bound of its cost */
extern long tp3g_s7_land_sum[4];       /* of the run: landing aims, their bare tries, aims that hit, most tries of one aim */
#define TP3G_S7_TOK 65536              /* tokens of one published list (a stored stop of RECP pieces and its cuts; DEFENSIVE above) */
/* (Order S step S-B2): the approach plan lists are gone with the approach plans */
#define TP3G_S7_STALL 20               /* interior rests in one row of the table: one more is the stall dead end (M:1310 counted them over the section) */
enum { TP3G_R_TARGET, TP3G_R_BISECT, TP3G_R_AH, TP3G_R_LATCH, TP3G_R_FINAL, TP3G_R_TAIL, TP3G_R_PLAT, TP3G_R_LAND, TP3G_R_N };   /* ROLES7 */
enum { TP3G_K7_H9, TP3G_K7_CS, TP3G_K7_C4, TP3G_K7_C5, TP3G_K7_TAIL, TP3G_K7_REST, TP3G_K7_N };   /* a stored stop's kind / origin */
/* where a refusal came from: the entry guard, a callee's own refusal (the stop set, the gate, the approach, the split), a buffer (DEFENSIVE) */
enum { TP3G_S7I_NONE, TP3G_S7I_ENTRY, TP3G_S7I_STOPSET, TP3G_S7I_GATE, TP3G_S7I_APPR, TP3G_S7I_SPLIT, TP3G_S7I_TICKS, TP3G_S7I_DEF, TP3G_S7I_CEIL, TP3G_S7I_PERIOD };   /* CEIL appended (S1.5a): the ceiling refused; PERIOD (port step 1): the stop period is out of range or not built yet */
/* the stop period N, in steps of 1 ms: one proved stop per N steps (the stop period). 0 and 1 are one proved stop per step, today's rule, byte for byte.
 * TP3G_PERIOD_MAX is the largest accepted setting; TP3G_PERIOD_BUILT is the largest setting the generator implements (1 at port step 1; 24 from port item 1, the pN blocks):
 * a setting above it is refused at TP3G_S7I_PERIOD, never run as N = 1. */
#define TP3G_PERIOD_MAX 24
#define TP3G_PERIOD_BUILT 24
/* scratch tokens of the kd dry run before a block is written (items 1 and 3): larger than TP3G_CAP1, so a step the real write would refuse (above CAP1 tokens) is refused by the dry run too (checked at compile time in tp3g_stream7.c) */
#define TP3G_DRY_TOK 64

/* the rows as M writes them: s0_stream.tsv (c, tokens), s0_branch.tsv (c, x, v, a, tokens), s0_ck.tsv (c, x, v, a, dist, nticks, pub,
 * runs, ticks, latch, kind; M's wall column is a process time and is not produced) */
typedef struct {
    void *ctx;
    void (*stream)(void *ctx, long c, const tp3g_tok *t, int n);
    void (*branch)(void *ctx, long c, double x, double v, double a, const tp3g_tok *t, int n);
    void (*ck)(void *ctx, long c, double x, double v, double a, double dist, long nt, const char *pub, long runs, long ticks, int latch,
               const char *kind);
    void (*ceil)(void *ctx, const tp3g_ceilrow *row);              /* S1.5a: the Ceil rows (read only when in->ceil is set) */
} tp3g_sink;
/* the inputs: the margined table, the original rows' env and cell ends (KD_S1), the stop set and the approach on the margined table */
typedef struct {
    tp3g_tab *tab;
    const tp3g_env *env;
    const double *S1;
    int ns1;
    tp3g_stopset *ss;
    tp3g_curve *curve;              /* the stored backward braking curve (the caller's storage); NULL = no curve proposals */
    double x0, v0, a0, feed;
    int use_latch;
    long maxsteps;
    tp3g_ceil *ceil;                                                /* S1.5a: SMOOTH_ON: the caller's ceiling workspace, set up at the run's start (M:1080); NULL = off */
    int period;                                                     /* port step 1: the stop period N (TP3G_PERIOD_MAX); 0 = 1 = one proved stop per step; a zeroed struct is today's generator (composed below is the last field) */
    int composed;                                                   /* port item 4: 1 = option B: a composed stored stop at every interior row of a block (needs period >= 2; 0 = today) */
    int (*winfn)(void *ctx, long c);                                /* port item 5c-1: called at the head of the first loop iteration at or after every winrows-th row (never at row 0), BEFORE that head's step runs: nonzero ends the loop (res.stopped 1, res.stopped_c = c) with the head's stored stop still held by the caller's sink; NULL = none */
    void *winctx;
    long winrows;                                                   /* the window in rows (0 = no hook) */
    long ceil_off_row;                                              /* used only by a retry: stop using the ceiling at c >= this positive row */
    const double *row_target;
    int (*opportunity)(void); /* speculative zero solve, before any publication */
    int normal_zero;
    tp3g_axis *ax;            /* LIMITS AXIS BY AXIS: the pairs of step and stop of this job come from there; NULL = from the rows */
    double *stop_x, *at_x; struct tp3g_s7open { double ts; int n, closed; int (*poll)(void *ctx, long c); void *ctx; int nod, moved; long mark; int nrest; double pend; int pend_on; long gc; double gend, gstop; } *open; /* stop_x written before winfn = the end of the held stored stop, NULL = none; winfn return 2 = the table grew: the plan is dropped. : open = end-margin state of an OPEN job, NULL = closed section */
} tp3g_s7in;
/* the stop period's counters (port item 1; all 0 at period 0 / 1): blocks proved and committed, the steps in them, the stop-set calls made for blocks (committed or not), the halvings after a refusal, the blocks handed back to the per-step path,
 * the steps planned, the plans cut before a step by the approach trigger or by the step gate; (item 2, pT V2) the probe-decided tail steps and the blind tail steps (no probe; always 0 since the notes: every tail row is probed) */
typedef struct {
    long blocks, steps, stop_calls, halvings, handed_back, planned,  cut_gate, tail_periods, tail_blind;
    long comp_rows, comp_tokens, comp_max, comp_handed_back;                                                /* item 4 (composed stops): rows written, their tokens, the largest, the blocks handed back because a composed stop would exceed TP3G_CAP2 tokens */
    long blk_try, tgt_calls, bis_calls;                                                                     /* kept by the notes: s7_blk_try calls; TARGET and BISECT probes made (not the skipped ones); read by tp3_prod.c bt_c6_take */
} tp3g_s7pn;
/*  ( STAGE 1, spec  STAGE1-COUNTERS-SPEC.md): READ-ONLY cost / refusal counters of the generator. Every member is written by a
 * statement of the form x++ / x += y / a store; no decision of the generator reads one. The types and name tables are always present (the layout does not
 * depend on a define); the code that fills them is compiled out by the CONTROL define -DTP3_MUTANT_S1_DIAG_OFF (never on a product line). The enumerator
 * order below is the order of every printed list (the producer also prints the names once, _NAMES). A zeroed struct is "nothing counted". */
enum { S1_K_OTHER, S1_K_BLK_TAIL, S1_K_BLK_FIRST, S1_K_BLK_HALVED, S1_K_PP, S1_K_TGT, S1_K_BIS, S1_K_LATCH, S1_K_LAND, S1_K_PLAT, S1_K_RMACC, S1_K_N };   /* the calls that go through s7_run; OTHER (0) is the default of an unmarked call */
enum { S1_W_COMMIT_BLK, S1_W_COMMIT_ROW, S1_W_N };                  /* work that is not an s7_run call */
/* S1_B_*, the outcome bin of one stop-set call, is defined in tp3g_stopset.h (the stop set sets it): 0 OK, 1..9 the stages in order, TICK_MAX, K7_WOULD (0 in Option C), UNBINNED */
enum { S1_H_STORED_STOP_UNPROVABLE, S1_H_CUT_BLOCK_END, S1_H_CUT_TRIGGER, S1_H_AXIS_V, S1_H_AXIS_A, S1_H_AXIS_J, S1_H_AXIS_VNEG, S1_H_AXIS_CAP1, S1_H_KD_DRY,
       S1_H_COMP_STOP, S1_H_GEPRE, S1_H_FIT_ADMIT, S1_H_NOMINAL, S1_H_WINDOW_GATE, S1_H_OTHER, S1_H_N };  /* the reason of one hand-back; WINDOW_GATE and OTHER stay 0 (see win_stop) */
enum { S1_C_TRIGGER, S1_C_GATE_V, S1_C_GATE_A, S1_C_GATE_J, S1_C_GATE_VNEG, S1_C_GATE_CAP1, S1_C_MAXSTEPS, S1_C_N };   /* a block planned shorter than its period */
enum { S1_HIST = 9 };                                               /* calls per search head row: 0..7, 8 and more */
#define S1_HROW_MAX 64                                              /* heavy head rows kept per flush window ( 3.2(c): the smallest row_ns is replaced) */
#define S1_HCALLS 16                                                /* calls recorded per heavy head row */
#define S1_NVB (1 + 2 * S1_H_N + 2 * S1_B_N + 3 * S1_K_N + S1_HIST + S1_C_N + 2 * S1_W_N + 1)   /* the per-batch vector: rows_gen, hb_why[2], hb_ss[2], call_n, call_ns, gate_refused, row_hist, cut_why, work_n, work_ns, row_max (tp3g_s1_flat) */
#define S1_SS_N 6                                                   /* 3.1: the timed stages of one stop-set call (tp3g_stopset.s1_ns): builders, coalesce, finish, gate_t0, pass2, raw_rerun */
#define S1_NVX (S1_NVB + S1_K_N + S1_K_N * S1_B_N + 2)              /* the run vector up to win_stop: the per-batch vector, then call_max_ns, ref_n[kind][bin], heads (S1_NVX - 2), win_stop (S1_NVX - 1) */
#define S1_NV (S1_NVX + S1_SS_N + 1 + 2 * TP3G_SK_N + 2)            /* 3.1: then ss_ns, ss_skip, rho_kind, kd_rho_kind, nobld_seen, nobld_kept */
typedef struct {
    long call_n[S1_K_N];
    long long call_ns[S1_K_N], call_max_ns[S1_K_N];
    long ref_n[S1_K_N][S1_B_N];                                     /* every call by kind and outcome bin (bin OK = accepted) */
    long gate_refused_before_run[S1_K_N];                           /* s7_cand: the step gate refused, no s7_run call was made */
    long work_n[S1_W_N];
    long long work_ns[S1_W_N];
    long hb_why[2][S1_H_N], hb_ss[2][S1_B_N];                       /* [0] s7_block, [1] s7_pblock; hb_ss = the bin of the last refused try of a stored_stop_unprovable hand-back */
    long cut_why[S1_C_N];
    long row_hist[S1_HIST], row_calls_max;
    long heads, win_stop;                                           /* main-loop iterations entered; streams ended by the window hook */
    /*  3.1: ss_ns summed from tp3g_stopset after each call. ss_skip, rho_kind, kd_rho_kind, nobld_seen and nobld_kept counted the searching
     * builders, which are gone: always 0, the printed lists keep their form for their readers */
    long long ss_ns[S1_SS_N];
    long ss_skip, rho_kind[TP3G_SK_N], kd_rho_kind[TP3G_SK_N], nobld_seen, nobld_kept;
} tp3g_s1d;
typedef struct { int line, kind, ok, bin; long long ns; } tp3g_s1_hcall;
typedef struct {                                                    /* one heavy head row (ring tp3g_s1_hrow_ring); sid is stamped by the producer */
    long c, nt, pnt;
    double x, v, a, lim[3], left, cell_len, dist;
    int trig, latch, ck_kind, ncalls, nrec, ovfl, dead, pkind;
    long long row_ns;
    unsigned long long sid;
    const char *pub;
    long seq;                                                       /* 3.2(c): tp3g_s1_hrow_seen at capture, printed as n */
    tp3g_s1_hcall call[S1_HCALLS];
} tp3g_s1_hrow;
/* st (M:1088-1091) and KD's land counters, as ints; the lists by their compared fields */
typedef struct {
    long steps, dead, rest, pub[TP3G_R_N], final_single, runs, ticks, start_runs, start_ticks, clamp_v0, admit_fail, bytes_stream;
    long bytes_branch_all, bytes_branch_last100, latch_step, snaps;
    long sg_calls[TP3G_R_N], sg_refused[TP3G_R_N], stop_refused[TP3G_R_N], kinds[TP3G_K7_N], tail_origin[TP3G_K7_N];
    long land_aims, land_iters, land_hit, land_stall, co_cap1, kd_cap1s;
    int ninterior, nstall, inv; long ni_c; double ni_v, ni_a, ni_gap;   /* the last interior rest (nstall: how many there were in its row of the table): its row, speed, acceleration, distance to the section end */
    double interior, x_end, v_end, a_end, xd_end[3];
    char dead_why[400];
    tp3g_srstat srst;
    tp3g_admitlog alog;            /* StopSet.admit_fail (the last one; M keeps the list) */
    tp3g_kd kd;
    tp3g_s7pn pn;                  /* the stop period's counters (port item 1) */
    tp3g_s1d s1;                   /* the Stage 1 read-only counters (zeroed with the result) */
    int stopped;                 /* port item 5c-1: 1 = the loop was ended by winfn at the head of row stopped_c: no dead mark, no landing */
    long stopped_c;
} tp3g_s7res;
/* a stored stop (FlatRec, M:179-191) */
typedef struct { int n, kind, origin; long nt; double dist, total; tp3g_pc *pc;
} tp3g_s7rec;
/*  A: the composed stored-stop rows of ONE block call, computed in its dry run and reused by its write loop when every input of tp3g_kd_row is bit-identical (tp3g_stream7.c s7_kdm_*).
 * -DTP3G_NO_S7_KDMEMO = without it (the control). The origin tags of -DTP3G_PIECE_ORIGIN are part of the compared key and of the copied tokens. nRT only; no allocation: the slots live
 * in the caller's work space. */
#define TP3G_S7_KDMEMO
#define TP3G_S7_KDM_PRE (TP3G_PERIOD_MAX * 8)   /* the pieces of the steps still to play in one composed list (s7_comp_kd's own bound) */
typedef struct {
    int valid, m, nc, npre, ns1;
    const double *S1;
    double xva[3], w[3];
    tp3g_kd kd0, kd1;                  /* the counters before and after the call */
    tp3g_pc pre[TP3G_S7_KDM_PRE];
    tp3g_tok tok[TP3G_CAP2];           /* written only when the call returned ok, so at most TP3G_CAP2 */
} tp3g_s7kdm_slot;
typedef struct {
    int dead, nrec;                    /* dead: the block end's stop changed between two slots: no hit; nrec: its piece count in rec, -1 = none stored */
    tp3g_s7kdm_slot slot[TP3G_PERIOD_MAX];
    tp3g_pc rec[TP3G_SS_RECP + 8];     /* the block end's stored stop as the dry run's rows saw it */
} tp3g_s7kdm;

/*  (Order S step S-A): the held run of qualified tail rows. Each row's step is prepared (its exact published words, the chain after it) and held; one branch is
 * fitted at the run's end and every composed stop (the later step words, then that branch) is judged before any held step reaches the sink. */
#define TP3G_SA_STEPS 24
#define TP3G_SA_TOK (TP3G_SA_STEPS * TP3G_CAP1)
#define TP3G_SA_CELLS 2048
#define TP3G_SA_DEPTH 5               /* split levels of a run: 24, 12, 6, 3, 2 */
typedef struct {
    int tok_off, tok_n, nr, latch, latch_after, rorigin, rkind;
    long c, rnt, runs, ticks, lstep, bytes;    /* c: the index of the step; lstep / bytes: r->latch_step and r->bytes_stream after the step */
    double x, v, a, p19[3], vsum, rdist, rtotal;    /* the state after the step: the branch row's arguments, the checker chain, the rounding scale */
    tp3g_pc p0;                        /* the remainder record after the step = p0, then the last nr - 1 pieces of the run's source record */
    tp3g_kd kd;                        /* the KD counters after the step */
    int len_ok;                        /* the checker's STEP duration verdict of the held words, once per row: a split does not sum them again */
} tp3g_sa_step;

typedef struct {
    tp3g_ssws ss;
    tp3g_ssres sr;
    tp3g_sa_step sa_step[TP3G_SA_STEPS];
    tp3g_tok sa_tok[TP3G_SA_TOK];
    chk_cell_t sa_cell[TP3G_SA_CELLS];  /* the env's cells of this stream call, as the checker's cell type */
    tp3g_tok sa_btok[TP3G_SA_DEPTH][TP3G_CAP2];   /* a split group's fitted branch words, kept for its right half */
    tp3g_pc buf[6][TP3G_SS_RECP + 8];
    tp3g_s7rec rec[6];
    tp3g_tok tok[TP3G_S7_TOK], scr[TP3G_S7_TOK];
    tp3g_tok dtok[TP3G_S7_TOK], dscr[TP3G_S7_TOK];  /* the stop set's published-pieces check (s7_pubchk) only */
    tp3g_pc cut1[TP3G_SS_RECP + 8], cut2[TP3G_SS_RECP + 8], pad[TP3G_SS_RECP + 8];
    long bsz[100];
    tp3g_pc comp[TP3G_SS_RECP + 8 + TP3G_PERIOD_MAX * 8];            /* port item 4: the composed list of one interior row (the pieces of the steps still to play, then the block end's stop) */
#ifdef TP3G_S7_KDMEMO
    tp3g_s7kdm kdm;                                                  /* A: the composed rows of the current block call (never read before s7_kdm_begin) */
#endif
} tp3g_s7ws;

/* P40 M:1081-1084 target(c, x, v): vt0 = vstar(c) = feed (run_section7's lambda c: FEED, M:1765); with in->ceil (S1.5a)
 * Ceil.target(vt0, x, v). 0, or TP3G_GATE_INVALID where the ceiling refuses */
int tp3g_target(const tp3g_s7in *in, long c, double x, double v, double *vt);
/* run_stream7: 0, or TP3G_GATE_INVALID (r->inv the site). r->dead and r->dead_why as M's st */
int tp3g_stream7(const tp3g_s7in *in, tp3g_s7ws *w, const tp3g_sink *sk, tp3g_s7res *r);
void tp3g_stream7_reaim(const tp3g_s7in *in);
const char *tp3g_s7_kind(int k);

/* called first in every s7_run when non-NULL (the producer's publish pump); defined in tp3g_stream7.c, NULL by default */
extern void (*tp3g_s7_pump)(void); extern unsigned long long tp3g_rest_sid;   /* the section the producer runs, for the interior-rest reports */

/* Stage 1 name tables, the heavy-row ring and the flat vector; all defined in tp3g_stream7.c unless -DTP3_MUTANT_S1_DIAG_OFF (the producer
 * uses them only without it). The vector order is the one of S1_NVB / S1_NV above and of the enumerators. */
extern const char *const tp3g_s1_kname[S1_K_N], *const tp3g_s1_wname[S1_W_N], *const tp3g_s1_bname[S1_B_N], *const tp3g_s1_hname[S1_H_N], *const tp3g_s1_cname[S1_C_N];
extern long tp3g_s1_hrow_n, tp3g_s1_hrow_seen, tp3g_s1_hrow_dropped;
extern tp3g_s1_hrow tp3g_s1_hrow_ring[S1_HROW_MAX];
void tp3g_s1_flat(const tp3g_s7res *r, long *v);                    /* v[S1_NV]: the counters of one stream result; v[0] = steps (rows generated) */
void tp3g_s1_clk_cal(int pairs, long long *pair_ns_min, long long *pair_ns_mean);   /* the cost of one back-to-back pair of clock reads, CLOCK_MONOTONIC */
/*  3.1 / 3.2: the formatters (defined with the tables above; no snprintf).
 * print_names writes one whole second line "tp3_prod: _NAMES ss_stage <6 names> skn <TP3G_SK_N names>" (the reader merges the NAMES lines).
 * print_ext writes the five whole "tp3_prod: _SUM <name> <list>" lines from a run vector tot[S1_NV].
 * Both end every line with fflush under flockfile(fp). */
void tp3g_s1_print_names(FILE *fp);
void tp3g_s1_print_ext(FILE *fp, const long *tot);

/*  ( Part A, spec ): a published stop, or the stream end, must be at rest as tp3chk.c:957 judges it (|v| <= 1e-9, absolute).
 * Words whose walked end is inside TP3G_RCL_V / TP3G_RCL_A are never touched. Outside: the last ramp is refitted in closed form, or the words are refused. */
#define TP3G_RCL_V 1e-9                /* mm/s */
#define TP3G_RCL_A 1e-6                /* mm/s^2 */
#define TP3G_RCL_PRINT 8               /* _REST_FIT lines per counter (publication, dry run, creep); a publication refusal always prints */
typedef struct {
    double v, a, B, lastj, lasth, emx;  /* walked end before any change, the rounding bound, the last ramp after the call, end word minus walked end */
    int hit;                            /* 0 = at rest, nothing else is filled; 1 = outside the bounds */
} tp3g_rcl;
/* 0 = words untouched (already at rest), 1 = last ramp refitted in place, -1 = refused (words unchanged). B: the rounding bound on |v| */
int tp3g_rest_close(const double w[3], tp3g_tok *t, int m, double end, double Jlim, double B, double *vr, double *ar);
/* the same with B = max(TP3G_RCL_V, vin + 4 * 2^-53 * (vsum + the list's own sum)) and Jlim = the env's J over the last ramp; returns as above */
int tp3g_rest_site(const tp3g_env *env, const double w[3], tp3g_tok *t, int m, double vsum, double vin, tp3g_rcl *o);
/* one _REST_FIT line; nprint == NULL: always printed; else only while *nprint < TP3G_RCL_PRINT. rc: 1 fitted, -1 refused, 0 untouched */
void tp3g_rest_diag(int *nprint, const char *site, long row, int kind, const tp3g_rcl *o, int rc);

/* the stored-stop piece density predicate of the checker (chk_p2_dense), called at every producer publication of a stored stop. tp3g_p17_period_ns = the pinned servo
 * period in ns (the planner sets it once); tp3g_p17_dense_ok: 1 = within min(489, floor(P_ns / 10000) + 2), 0 = over it; *mx_out / *bound_out = the count and the bound (either may be NULL).
 * an unset period (0) is NOT "no check": tp3g_p17_dense_ok refuses every nonempty stop then, and the direct non-RT publishing entries (tp3g_stream7, tp3g_creep_land_grid) refuse before any
 * callback unless tp3g_p17_period_valid (0 < P_ns < 10^9, the range the planner accepts); -DTP3_MUTANT_P17_OFF (control only) = the Base v6 behaviour: valid always, no check.
 * a list longer than the checker's list cap CHK_P2_MAXP (520) is refused, never clipped. The per-site counters (checks made, refusals, largest evaluated count, checks proved by the piece count
 * alone) are diagnostics for the controls. */
#include <stdint.h>
enum { TP3G_P17_S_ADMIT, TP3G_P17_S_WRITE, TP3G_P17_S_COMP, TP3G_P17_S_CREEP_DRY, TP3G_P17_S_CREEP_ROW, TP3G_P17_S_TAIL, TP3G_P17_NSITE };
extern uint64_t tp3g_p17_period_ns;
extern long tp3g_p17_calls[TP3G_P17_NSITE], tp3g_p17_refused[TP3G_P17_NSITE], tp3g_p17_skipped[TP3G_P17_NSITE];
extern uint32_t tp3g_p17_maxmx[TP3G_P17_NSITE];
int tp3g_p17_dense_ok(int site, const tp3g_tok *t, int m, uint32_t *mx_out, uint32_t *bound_out);
int tp3g_p17_period_valid(void);

#endif
