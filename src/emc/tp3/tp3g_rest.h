/* tp3g_rest.h: , chunk S1.5b (PORT-MAP.r3 P52.5b.md r2 a724483bb32e9c75 s.1), line B. The judge's rest count: K2/k2smp.py
 * PERIODS[:6] (16), Traj (52-87, E6 init, E7 sample) and rests (113-135, the strict rule), as q0_rest_guard.py:19-34 reads them. The
 * caller owns every array; nothing allocates. nRT only (generator code, called after a section). Floating point as Python: no
 * contraction (-ffp-contract=off), pow not the builtin (-fno-builtin-pow), the same operation order. */
#ifndef TP3G_REST_H
#define TP3G_REST_H
#include "tp3g_k7.h"

#define TP3G_REST_NP 6                  /* PERIODS[:6]: 2000, 1000, 500, 333.333, 250, 125 us */
#define TP3G_REST_V 0.05                /* k2smp.py:17 REST_V */
#define TP3G_REST_MINTICKS 4            /* k2smp.py:21 MINTICKS */
#define TP3G_REST_EXCL 0.011            /* k2smp.py:20 EXCL */

extern const double tp3g_rest_P[TP3G_REST_NP];

/* the caller's arrays (cap entries each), one entry per piece */
typedef struct { double *t0, *x0, *v0, *a0; int cap; } tp3g_trajws;
typedef struct { const tp3g_k7pc *pc; int m; double T, xe, ve, ae; } tp3g_traj;
typedef struct { int k, n; double x, dur, de; } tp3g_rest;

/* Traj.__init__: 0, or TP3G_Q_INVALID (a NULL argument, m < 1, m > cap, a non-finite piece, a non-finite end state): nothing usable.
 * A piece with tg set has h 0.001 (tp3g_k7pc). */
/* Traj.sample(P): xs / vs hold n + 1 entries (n = ceil(T / P - 1e-9) + 1), *ns = n + 1. 0, or TP3G_Q_INVALID (a NULL argument: nothing written; P not
 * finite or <= 0, T / P beyond INT_MAX, n + 1 > cap): *ns = 0, never a truncated list. */

/* port item 5a: the rests the TABLE forces are not rests. A SLOW ROW is a table row with V < TP3G_REST_V. For a group of adjacent slow rows the speed is forced below TP3G_REST_V beside it too, within the SHORTEST distance
 * at which any table-legal trajectory could have reached TP3G_REST_V: at tau before the group's boundary the deceleration is at most Ad + J tau (Ad <= the boundary row's A, J the largest jerk limit of the rows reached) so the speed is at most ve + Ad tau + J tau^2 / 2 from a
 * boundary speed ve in [0, V]; the distance over the tau where that reaches TP3G_REST_V is shortest at Ad = A and at ve = 0 or ve = V (tp3g_rest.c renv_win; derived with sympy / mpmath, rest_window_oracle.r1.py). The exit side is the same from the exit boundary with the
 * last row's V and A and the jerk limits of the rows after the group. Table values are never touched. Three intervals per group, in this order: approach [xa - d, xa] (kind 2), the slow rows [xa, xb] (kind 1), exit [xb, xb + d] (kind 2); a sample takes the first interval that holds it
 * (inclusive bounds, no margin: a margin could only narrow the window). Kind 1 exempts any speed inside a slow row, also v >= V: the row's cap is judged by the checker's limit check, not by the rest rule. RULE: an exempt sample is not a moving sample; it ENDS a pending run of samples
 * below TP3G_REST_V, and a run that already meets the rest rule (MINTICKS samples, EXCL from both ends) counts as a rest there exactly as at a moving sample ("a stall outside the envelope stays refused"); a sample below TP3G_REST_V outside the intervals counts as before. */
#define TP3G_RENV_MAX 96                /* intervals (3 per group of slow rows) */
typedef struct { double a, b; int kind; } tp3g_renv_iv;
/* per group, what an append needs to continue it: V / A of its end row, J1 = J of the first row behind it (the end row's own J while there is none), Jm = the largest J found beside its exit */
typedef struct { double V, A, J1, Jm; } tp3g_renv_g;
typedef struct { int n; tp3g_renv_iv iv[TP3G_RENV_MAX]; int nt, gb[TP3G_RENV_MAX / 3]; unsigned char gend[TP3G_RENV_MAX / 3]; tp3g_renv_g g[TP3G_RENV_MAX / 3]; int jn; double jr; } tp3g_renv;   /* V5 rows scanned (nt); per group the number of its end row (gb) and whether it is open (gend); jr the running jerk maximum of the job */
/* 2 V5: rows [nt, ntab) were appended: the groups below the first one that touched the old end are kept as values (also after their rows are passed) */
int tp3g_renv_append(const tp3g_k7row *tab, int first, int ntab, tp3g_renv *e, uint64_t slot_mask, double passed_x);
int tp3g_renv_build(const tp3g_k7row *tab, int first, int ntab, tp3g_renv *e, uint64_t slot_mask);         /* 0, or TP3G_Q_INVALID (a NULL argument, more groups than fit, a non-finite value); a table with no slow row: n = 0 */
int tp3g_renv_kind(const tp3g_renv *e, double x);                            /* 0 not forced, 1 inside a slow row, 2 inside the forced approach / exit */
/* rests with the exemption: the same scan as tp3g_rests (count only); e NULL or e->n == 0 gives tp3g_rests' count */
/*  ( Part B, option 0): the rest-episode capture, for print only: no count and no verdict reads it. Every counted rest of a period appends one record; every fed piece goes into a ring of the newest
 * TP3G_REST_HPC pieces, from which the samples around a dwell are recomputed (tp3g_rs_held). The reader (tp3g_win.c) prints the records and clears them at each window head and at the section's end. */
#define TP3G_REST_EPQ 24                /* records held between two reports (one dwell gives at most one per period); more are counted in ep_lost */
#define TP3G_REST_HPC 128               /* pieces held: piece n of the feed (0-based) is in slot n % TP3G_REST_HPC */
typedef struct { long idx; double j, h, t0, x0, v0, a0; int tg; } tp3g_rspc;            /* idx: 0-based feed index; h: the duration the scan used (0.001 with tg); t0, x0, v0, a0: the state at the piece's start */
typedef struct { long nr, k, n, n_slow, n_env, n_cnt, npc, first_pc; double x0, xq, vmin; int i; } tp3g_rsep;   /* period index i, its nr-th rest: first low sample k, n samples, x of the first and last, smallest v; the period's n_slow / n_env / n_cnt, the pieces fed and first[i] when it was counted */
/* port item 5a: the incremental judge term: one trajectory state and, per period, the next sample index k, whether a moving sample was seen, the pending run of samples below TP3G_REST_V
 * (its length, the first and the last sample's x) and the rests counted. first[i]: the number of pieces fed when the first rest of the period was counted (-1: none). */
typedef struct { long k, lown, lowk, nr, first_k, first_n, n_slow, n_env, n_cnt; int seen, low; double lowx0, lowxq, first_x, lowvmin; } tp3g_rsp;   /* first_*: the first counted run (its first sample index, length, x); n_slow / n_env / n_cnt: the samples below TP3G_REST_V inside a slow row / inside the forced approach or exit / outside both (counted) */
typedef struct { double L, t, x, v, a; long npc; const tp3g_renv *env; tp3g_rsp p[TP3G_REST_NP]; long first[TP3G_REST_NP]; double xs; long ep_lost; int ep_n; tp3g_rsep ep[TP3G_REST_EPQ]; tp3g_rspc hpc[TP3G_REST_HPC]; } tp3g_rs;   /* xs: the absolute start (origin) the EXCL guard is measured from; 0.0 = the old relative start */
int tp3g_rs_init_x0(tp3g_rs *s, double x0, double L, const tp3g_renv *env);   /* the same with the sampled position starting at the absolute origin x0 and EXCL kept from x0 and from L; x0 = +0.0 is tp3g_rs_init */
int tp3g_rs_init(tp3g_rs *s, double L, const tp3g_renv *env);          /* L: the table's last s1; env: the table's forced intervals (kept by pointer; NULL: none); 0, or TP3G_Q_INVALID (not finite) */
int tp3g_rs_feed(tp3g_rs *s, const tp3g_k7pc *pc, int npc);          /* pieces in order; 0, or TP3G_Q_INVALID (a non-finite piece) */
int tp3g_rs_finish(tp3g_rs *s);                                       /* the end state's samples; then s->p[i].nr is the rest count of period i, as tp3g_rests */
/* the held piece that owns time t (t0 <= t < t0 + h, the piece tp3g_rs_feed sampled that time in) and the state there, with the feed's operations in the feed's order; reads s only. NULL (nothing written): not held
 * (overwritten in the ring, or t beyond the pieces fed) */
const tp3g_rspc *tp3g_rs_held(const tp3g_rs *s, double t, double *x, double *v, double *a);
#endif
