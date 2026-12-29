/* tp3g_section.h: , chunk S1.4c (PORT-MAP.r3 P47, P48): M's creep_land_grid (M:1645-1747) and the section driver run_section7
 * (M:1748-1873) of R315 source/iland_current_stops.py 7b6314a5e807eda5, with the frozen switches (GRIDEND, SNAP, KD_CAPS, KD_XD, MODE
 * set) and Ceil off. The driver builds the tables, the stop set and the approach (M:1749-1764), runs tp3g_stream7 and then the
 * creep; a creep that passes every check replaces the loop's last branch / ck row (row N = st["steps"]) by its rows N .. N + n. Not
 * ported (no published byte depends on them): table.tsv / table_m.tsv, calls.tsv.gz, cliffs.tsv, h9ref.tsv, steps.tsv, gen.txt, meta,
 * analyze6, cliff_cross, the per-step flops. nRT only; the caller owns the work space (tp3g_secws, about 9 MB). */
#ifndef TP3G_SECTION_H
#define TP3G_SECTION_H
#include "tp3g_stream7.h"
#include "tp3g_rest.h"
#include "tp3_rprime.h"

#define TP3G_EPSC 1e-9                 /* gen5.py:18 EPSC (M:1655) */
#define TP3G_FEED 300.0                /* M:44 FEED (run_section7's vstar, M:1765) */
#define TP3G_CREEP_MAX 2000            /* M:1670: "more than 2000 steps" */
#define TP3G_CREEP_PC 8                /* pieces of one creep step / stored stop (at most 4 + 1 cut + 1 pad; DEFENSIVE above) */
#ifndef TP3G_SEC_ROWS
#define TP3G_SEC_ROWS 2048             /* table rows (1024 -> 2048 = TP3G_CELLS_CAP; the qualified full-program largest is 1467 (k77); DEFENSIVE above) */
#endif
/* where a refusal came from (tp3g_secres.inv): the driver's guard, the stream loop (tp3g_s7res.inv), the creep's callees, M's two asserts
 * (M:1727, 1732: the last branch / ck row is row N) */
enum { TP3G_SECI_NONE, TP3G_SECI_ENTRY, TP3G_SECI_STREAM, TP3G_SECI_CUT, TP3G_SECI_PAD, TP3G_SECI_GATE, TP3G_SECI_ADMIT, TP3G_SECI_SPLIT,
       TP3G_SECI_ASSERT, TP3G_SECI_DEF, TP3G_SECI_FEED };

/* the creep's dict (M:1652, 1660, 1663-1666, 1691-1696, 1745-1746); J / bad / x_land.. / snap are present only where M sets them */
typedef struct {
    double g, t, J, time, x_land, v_land, a_land;
    int creep, ok, has_bad, has_land, has_snap, has_worst, has_xd, ncell;    /* ncell: the cells J's minimum ran over (ie - ic + 1) */
    long bad, n_steps, bytes_stream, bytes_branch;
    long snap_c;
    double snap_x, snap_gap, snap_v, snap_a;
    double worst[5];                   /* a gate refusal's worst (a_ratio, v_ratio, ji_ratio, vmin, vend); M prints it with repr, the C does not */
    double xd_end[3];                  /* KD["creep_xd_end"] (M:1719) */
    char why[400];                     /* M's text; after a gate refusal it ends at " worst " (the dict's repr is not produced) */
} tp3g_creep;

/* the creep's arrays (M:1667: steps, states, stops; M:1699: xds) */
typedef struct {
    tp3g_pc step[TP3G_CREEP_MAX + 1][TP3G_CREEP_PC];
    tp3g_pc stop[TP3G_CREEP_MAX + 2][TP3G_CREEP_PC];
    int nstep[TP3G_CREEP_MAX + 1], nstop[TP3G_CREEP_MAX + 2];
    double st[TP3G_CREEP_MAX + 2][3], xd[TP3G_CREEP_MAX + 2][3];
    tp3g_pc fb[2][TP3G_CREEP_PC], first[TP3G_CREEP_PC], pad[TP3G_CREEP_PC];
    tp3g_tok tok[TP3G_S7_TOK], scr[TP3G_S7_TOK];
} tp3g_crws;

/* the creep's inputs: the margined table, the original env (StopSet.admit), KD_S1, the stream's end (st: x_end, v_end, a_end, steps,
 * xd_end) and whether the last branch / ck rows written are row N (M's asserts) */
typedef struct {
    tp3g_tab *tab;
    const tp3g_env *env;
    const double *S1;
    int ns1;
    double x, v, a, xd[3];
    long N;
    int last_ok;
    int (*opportunity)(void);
    const double *vt;           /* UNK (a): the per-row target (min(F x scale, vLimit, row V)) of a parent-ceiling run, else NULL: the creep may not pass it */
} tp3g_crin;

/* M:1645-1747 creep_land_grid. kd: KD (n1_max, n2_max, pub_cap1 / 2, xd_d*, xd_rows, split counters; kd->xd is not read or written);
 * co_cap1 / kd_cap1s: StepGateN's counters; log: StopSet.admit_fail. On ok the rows go to sk (stream N .. N + n - 1, branch and ck
 * N .. N + n). 0, or TP3G_GATE_INVALID with *site a TP3G_SECI_* value */
/* the limits of the gap [x, x + g] (tp3g_section.c, shared by creep_body and way_left of tp3g_stream7.c) */
int tp3g_creep_limits(const tp3g_tab *t, const double *vt, double x, double g, int *ic, int *ie, double *J, double *A, double *vcap, double *jc);

/* run_section7's inputs (the defaults of the drivers: x0 = v0 = a0 = 0, use_latch, maxsteps MAXSTEPS6 in the test drivers, TP3G_S7_UNBOUNDED in the product, feed FEED, m 1e-7);
 * hmax / budget: the stop set's tick_max bounds (the CALLER's, no production value here) */
typedef struct {
    const tp3g_row *rows;
    int n, use_latch;
    double m, feed, hmax;
    long budget, maxsteps;
    int smooth;                                                     /* S1.5a: SMOOTH_ON (the ceiling); 0 = off */
    int period;                                                     /* port step 1: the stop period N in steps of 1 ms (tp3g_stream7.h TP3G_PERIOD_MAX); 0 = 1 = one proved stop per step, today's rule (composed below is the last field) */
    int composed;                                                   /* port item 4: 1 = option B, a composed stored stop at every interior row of a block (period >= 2); 0 = today */
    int (*winfn)(void *ctx, long c);                                /* port item 5c-1: the window hook of tp3g_s7in; the run ends with code TP3G_SEC_STOPPED and the head's stored stop still HELD (not delivered) when it returns nonzero */
    void *winctx;
    long winrows;                                                   /* 0 = no hook */
    long ceil_off_row;                                              /* 0 keeps the configured smoothing for the whole section */
    const double *rowF;                                             /* the programmed feed F_k (mm/s) of each region, rows[0 .. n - 1]; NULL = off: today's scalar feed, bit for bit */
    double ovr;                                                     /* the override the ceiling is folded with (finite, > 0); read only when rowF != NULL, 0 there is refused */
    double x0;                                                      /* the absolute planned origin the section starts at (stream x0, K7 and rest observers); 0.0 (memset) = the old relative start, bit for bit */
    int bridge_row; const tp3_rp_row *rowR;                          /* of each region (same count as rowF): the private |r'| bound R >= 1, the cap folds RD(RD(F x ovr) / R), and the factor of the slider (vcap, parent_vlim); NULL = 1 and 1 */
    double parent_scale, parent_vlim;
    double old_to;                                                   /* after a lowered feed or slider what was allowed before stays the ceiling as far as this: the end of the stop that is stored at the change. A row that begins
                                                                      * behind it has the new one as its ceiling, so what comes after a faster row is entered at its own speed (as stock: tp.c, tpGetRealFinalVel) */
    int moving_suffix;                                               /* explicit source input; no implicit change to old rest domain rule */
    double v0, a0;                                                  /* exact generator start state at x0 (mm/s, mm/s^2); zero-initialized rest path unchanged */
    double vcap;                                                    /* v15: the X4 latch's vLimit, times the factor of the row an upper bound on its folded V (read only when rowF != NULL); 0.0 (memset) = none, bit for bit as before */
    int (*opportunity)(void); /* speculative zero solve, before any publication */
    /* (R-A): the table of an OPEN job grows while it is generated; all zero = a closed section, bit for bit as before. grow returns the new row count */
    int (*grow)(void *ctx, long c, double stop_x);
    void *growctx; const int *growclosed; int growfull; /* *growclosed = every row of the closed job is in the table; growfull: so already at the start */
    int (*wingrow)(void *win, int n); double (*winfloor)(void *win, int *holder);
    tp3g_axis *ax;                                                  /* tp3g_s7in.ax: the job is judged axis by axis (tp3g_axis.h); NULL = by the rows */
    int src_ring, *floor_out, *at_rest, *stand;  /* rows / rowF / rowR are a ring of TP3G_SEC_ROWS; F_gen out; 1 while the generator asks at rest */
} tp3g_secin;
#define TP3G_SEC_STOPPED 4                                          /* res.code of a run ended by winfn (M's codes are 0 and 3) */
/* the result (res): st, the landing, code, and the totals M computes from them */
typedef struct {
    tp3g_s7res st;
    tp3g_creep cr;
    int code, dead, landing_miss, inv, inv_stream;      /* landing_miss -1: absent (a dead end, M:1793-1800) */
    long N_total_steps, bytes_stream_total, bytes_branch_total, nsnap;
    double T_stream;
    int stopped;                                                    /* port item 5c-1: 1 = ended by winfn at the head of row stopped_c (code TP3G_SEC_STOPPED) */
    long stopped_c;
    int declared_n, declared_composed;                  /* port item 6: the stop period N this run USED (1 .. TP3G_DECL_N_MAX; 0 = the period or composed setting is not valid) and the item 4 flag; set BEFORE the first sink call. INFORMATIONAL: it is NOT a stream's declaration, which is tp3g_admres.declared_n / tp3g_winres.declared_n (non-zero only for a stream that was admitted or released) */
} tp3g_secres;
/* port item 6 / 6b: the declaration of the stop period N of a stream. It leaves the generator ONLY as tp3g_admres.declared_n / tp3g_winres.declared_n and the word N << 32 built from it (tp3g_decl_word_n): it is NOT written into any stream row or entry word (W[6]'s high half stays 0: tp3_x1.c:608 and tp3chk.c:378 refuse a non-zero one);
 * the carrier the checker reads is line A's. WORD 0 = UNDECLARED, never N = 1: a refused, absent or unadmitted stream has word 0. The cap is a constant: a period above it is refused, never
 * truncated. [reasoned] 24 = 's 24 ms working period at the 1 ms step; revisit when the safety controller's discrepancy time is known. */
#define TP3G_DECL_N_MAX 24
int tp3g_decl_n(int period);                                        /* the declared N for a stop period: 0 -> 1, 1 .. TP3G_DECL_N_MAX as is, anything else 0 (refused) */
/* the driver's work space: tables, the stop set, the approach, the loop's and the creep's arrays, and the held last branch / ck row */
typedef struct {
    tp3g_s7ws s7;
    tp3g_crws cr;
    tp3g_stopset ss;
    tp3g_curve curve;               /* the stored backward braking curve */
    tp3g_tab tab;
    tp3g_env env;
    tp3g_row mrows[TP3G_SEC_ROWS];
    double es0[2 * TP3G_SEC_ROWS], es1[2 * TP3G_SEC_ROWS], eV[2 * TP3G_SEC_ROWS], eA[2 * TP3G_SEC_ROWS], eJ[2 * TP3G_SEC_ROWS];
    double ts0[2 * TP3G_SEC_ROWS], tV[2 * TP3G_SEC_ROWS], tA[2 * TP3G_SEC_ROWS], tJ[2 * TP3G_SEC_ROWS];
    tp3g_cellc tcc[TP3G_SEC_ROWS];
    uint64_t ring_tail; int ring_holder;          /* row number of the first resident row; which reader held the last floor (0 x, 1 K7, 2 rest) */
    const tp3g_sink *real;
    tp3g_sink hold;
    int bh, ch, bn;
    long bc, cc, cnt, cruns, cticks;
    double bw[3], cw[3], cdist;
    int clatch;
    char cpub[16], ckind[16];
    tp3g_tok btok[TP3G_S7_TOK];
    tp3g_ceil ceil;                                                 /* S1.5a: the ceiling of the run (set up by tp3g_stream7) */
    double target[2 * TP3G_SEC_ROWS]; /* commanded target in each row during a transition; an open job: mirrored, as the columns above */
    tp3g_row frows[TP3G_SEC_ROWS];                                  /* the rows with V folded to min(V, RD(F x ovr)); written only when in->rowF is set */
} tp3g_secws;

/* M:1748-1873 run_section7 (the published rows to sk). 0 with r->code 0 or 3 (M:1800, 1872), or TP3G_GATE_INVALID (r->inv a
 * TP3G_SECI_* value; r->inv_stream the loop's own site) */
int tp3g_run_section(const tp3g_secin *in, tp3g_secws *w, const tp3g_sink *sk, tp3g_secres *r);

/* ---- S1.5b (PORT-MAP.r3 P51, P53, P53r.5b.md r2): the rest gate and the bounded retry. nRT only; called after a section. */
/* the gate's reasons, in the order of its terms (q0_rest_guard.py:34) */
enum { TP3G_GR_NONE, TP3G_GR_CODE, TP3G_GR_DEAD, TP3G_GR_MISS, TP3G_GR_ADMIT, TP3G_GR_INTERIOR, TP3G_GR_K7, TP3G_GR_JUDGE };
/* every term computed (no short cut); pass 1 when every term is 0; reason = the first nonzero term in the order above */
typedef struct { int code, dead, miss, interior, k7, judge[TP3G_REST_NP], pass, reason; long admit_fail; } tp3g_gterm;
/* the gate's work space (the caller's arrays): the pieces, the K7 term's buffers, the trajectory, one period's samples */
typedef struct {
    tp3g_k7pc *pc;
    int cap_pc;
    tp3g_k7ws k7;
    tp3g_trajws tw;                    /* tw.cap entries in each of its four arrays */
    double *xs, *vs;
    int cap_x;
} tp3g_gatews;

/* the capture of one pass: every row the section writes, in order, with its tokens and ck strings (the caller's arrays, cap_* entries) */
typedef struct { int kind, i; } tp3g_capev;                       /* kind 0 stream, 1 branch, 2 ck, 3 ceil; i indexes that kind's array */
typedef struct { long c; int off, n; } tp3g_caps;
typedef struct { long c; double x, v, a; int off, n; } tp3g_capb;
typedef struct { long c, nt, runs, ticks; double x, v, a, dist; int latch; char pub[16], kind[16]; } tp3g_capk;
typedef struct {
    tp3g_capev *ev;
    tp3g_caps *s;
    tp3g_capb *b;
    tp3g_capk *k;
    tp3g_ceilrow *cl;
    tp3g_tok *tok;
    int cap_ev, cap_s, cap_b, cap_k, cap_c, cap_tok;
    int nev, ns, nb, nk, ncl, ntok;
    int full;                                                      /* a row did not fit: the capture is not the pass's rows */
} tp3g_seccap;
typedef struct { int passes, admitted, reason, inv_pass, declared_n; tp3g_gterm g[2]; tp3g_secres r[2]; } tp3g_admres;     /* declared_n: the ADMITTED pass's r.declared_n (port item 6b); 0 when nothing was admitted or a pass was INVALID */
/* P53r: pass 1 = tp3g_run_section(in) captured, then the gate; FAIL and in->smooth: pass 2 = the same input with smooth 0, captured,
 * gated. Admitted (a->admitted 1): only that pass's rows are replayed to sk, in order. Unadmitted (0; a->reason = the last pass's): sk
 * gets nothing. TP3G_GATE_INVALID (a NULL argument; a pass's run_section INVALID; the capture full or its stream not rows 0 .. n - 1 of
 * one or more tokens each; the gate INVALID; a->inv_pass 1 or 2): sk gets nothing. At most 2 passes; in->smooth 0: one pass. The
 * caller's incumbent is kept on "unadmitted" and on INVALID (refuse-and-keep). tab / ntab: the ORIGINAL rows as tp3g_k7row. */
/* port item 5c-1: the capture helpers of the admission driver, shared with the window driver (tp3g_win.h): reset a capture, a sink that fills it, replay it to a real sink in order, and the gate's pieces of its stream rows first_row .. (0, or -1 as build_pieces) */
void tp3g_cap_reset(tp3g_seccap *c);
void tp3g_cap_sink(tp3g_sink *cs, tp3g_seccap *cap);
void tp3g_cap_replay(const tp3g_seccap *c, const tp3g_sink *sk);
int tp3g_cap_pieces(const tp3g_seccap *c, long first_row, tp3g_k7pc *pc, int cap_pc, int *npc);

/* the per-region programmed feed. out[k] = rows[k] with V := min(V, RD(F[k] x ovr)) (RD = tp3_ovr_mul, 's exact downward
 * product), so a ceiling the generator already honours only goes DOWN; A, J, s0, s1 are copied unchanged. *vmax = max over k of RD(F[k] x ovr):
 * the scalar target of the run (an upper bound; the ceilings govern, also from a high feed into a lower one). vl: the velocity slider, 0 = none. 0, or TP3G_GATE_INVALID with
 * nothing written beyond out[0 .. k - 1]: a NULL argument, n outside 1 .. TP3G_SEC_ROWS, ovr not finite or <= 0, or any F[k] not finite, <= 0
 * or above TP3_V_MAX (a missing / zero / negative / NaN feed is refused, never replaced by TP3G_FEED). O(n), no allocation. */
int tp3g_feed_fold(const tp3g_row *rows, const double *F, int n, double ovr, double vl, tp3g_row *out, double *vmax, const tp3_rp_row *R, double m);
#endif
