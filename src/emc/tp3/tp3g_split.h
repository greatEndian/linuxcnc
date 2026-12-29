/* tp3g_split.h:  stage 2, S1.1b (SPLIT-S1.1b.md). S1.1b1 the exact root (PORT-MAP.r3 P10): C3's split.root (C3/split.py
 * bc6c603c36f32f6b, SP:43-86) on tp3g_q's exact arithmetic. S1.1b2 the cell split (P10-P13): C3's parse_tok and split_list (SP:89-177) and
 * M's nsplit, kd_split, cut_first and tick_max (R315 source/iland_current_stops.py 7b6314a5e807eda5, M:83-106, 194-228), with the switches
 * frozen (KD_SPLIT = KD_CAPS = KD_XD = True, GRIDEND = True; their False sides are not ported.1b.r2.md s.1). D-ids are the plan's
 * s.2. nRT only, user space; no allocation: the caller owns every array. Build as S1.1a: -ffp-contract=off -fno-builtin-pow (tp3g_arith.h). */
#ifndef TP3G_SPLIT_H
#define TP3G_SPLIT_H
#include "tp3g_arith.h"
#include "tp3g_q.h"

#define TP3G_SHIFT_BITS 120    /* SP:10 SHIFT = 1 << 120 */
#define TP3G_T0 0.001          /* SP:9 T0: a SHORT token's h (the same double as TP3G_T) */
#define TP3G_KD_MARG 1e-9      /* M:73 KD_MARG */
#define TP3G_EPS12 1e-12       /* M:201, 204, 220 */

/* tp3g_root results (SP:43-86); the skip reasons of split_list are TP3G_ROOT_NOROOT .. TP3G_ROOT_END, index r - TP3G_ROOT_NOROOT */
#define TP3G_ROOT_NEWTON 0
#define TP3G_ROOT_BISECT 1
#define TP3G_ROOT_NOROOT 2     /* "exact X(T) <= b" (skip index 0) */
#define TP3G_ROOT_END 3        /* "root rounds to an end" (skip index 1); "not increasing" is skip index 2 */

/* the optional path record of one root call (the recorded side columns, plan s.4) */
typedef struct {
    tp3g_dy t;                 /* the exact t at return */
    int fts;                   /* sign of f(T) (D02) */
    int dbi, dbb, dbside, dbtie;   /* D03: steps, break, its side (1 m == lo, 2 m == hi), float ties f == 0.0 (to hi) */
    int na, nb, dsign, rtie, rtup, t2side;   /* D05-D08: accepted, break kind ('d', 't', 0), d at a d-break (1 < 0, 2 small),
                                                rounding ties, ties taken up, t2 at a t-break (1 < 0, 2 == 0, 3 == T, 4 > T) */
    int bis, ok, bxtie;        /* D09-D10: exact bisection run, ok, ties f(m) == 0 (to h) */
    int qbits;                 /* the largest bit length of the call */
} tp3g_rpath;

/* SP:43-86 root: the root of X(t) = b on (0, T). Returns TP3G_ROOT_* (*tc set for NEWTON / BISECT), or TP3G_Q_INVALID on a guard failure
 * (s.3.2: x, v, a, j, b each 0 or 2^-300 <= |q| < 2^100; T in [2^-300, 1]), an overflow or a to-double outside the normal range. The exact
 * residual (SP:86) is not returned: only C3's Stat reads it (D13). p may be NULL. */
int tp3g_root(double x, double v, double a, double j, double T, double b, double *tc, tp3g_rpath *p);

/* ---- S1.1b2 */
/* a token as G.tok wrote it (S1.1b s.1): (j, h) and its form, lng 0 SHORT "repr(j)" (h == T0), 1 LONG "repr(j):repr(h)" */
typedef struct { double j, h; int lng; } tp3g_tok;
#define TP3G_TOP(d, s) ((void)0)
#define TP3G_TOC(d, s) ((void)0)
#define TP3G_TOR(d) ((void)0)

/* split_list's counters read by M (S.cuts, S.skipped per reason) and the executed sides of one call (the recorded tag) */
#define TP3G_SL_NP 1           /* SP:129 T <= 0 */
#define TP3G_SL_ADV 2          /* SP:137 x2 > ux */
#define TP3G_SL_CROSS 4        /* SP:140 ib > ia */
#define TP3G_SL_SKIPR 8        /* SP:145 root None */
#define TP3G_SL_SKIPI 16       /* SP:148 not increasing */
#define TP3G_SL_CUT 32         /* SP:161 cut */
typedef struct { long cuts, skip[3]; unsigned fl; } tp3g_slst;

/* Python bisect.bisect_left(a, x): the first index whose value is >= x */
int tp3g_bisect_left(const double *a, int n, double x);
/* SP:120-177 split_list from (x, v, a) over the cell ends S1: the out tokens (count returned; -1 above cap; TP3G_Q_INVALID from root),
 * u = the unsplit walk's end (SP:174); st accumulates. The split walk (SP:170, 173) is not ported: M discards it (D26). */
int tp3g_split_list(const double *S1, int ns1, double x, double v, double a, const tp3g_tok *in, int n, tp3g_tok *out, int cap,
                    double u[3], tp3g_slst *st);
/* an upper bound of the pieces kd_split makes of p; a cell end at which two pieces meet does not count (M:83-93 counted it for both); *adv (may be NULL) is set when a piece advances */
int tp3g_nsplit(const double *S1, int ns1, double x, double v, double a, const tp3g_pc *p, int n, int *adv);

/* KD's split_cuts and split_skipped per reason (M:103-105) */
typedef struct { long cuts, skip[3]; } tp3g_kdsk;
/* M:96-106 kd_split: the tokens as written (count returned; -1 above cap; TP3G_Q_INVALID); the pieces are (out[k].j, out[k].h) (M:106
 * parse_tok). scr: cap tokens of scratch for the input tokens. *early: the empty list's early return (M:100). */
int tp3g_kd_split(tp3g_kdsk *kd, const double *S1, int ns1, double x, double v, double a, const tp3g_pc *p, int n, tp3g_tok *out,
                  tp3g_tok *scr, int cap, int *early);

/* M:194-211 cut_first: first has room for capf pieces, rest for capr (each at least n). Returns the kind: 0 the list ends (M:211), 1 room
 * <= 1e-12 (M:202), 2 a piece split at the grid time (M:209); or TP3G_Q_INVALID with *nf = *nr = 0 and nothing written:
 * n < 0, a NULL pointer, capf or capr below n, flat / first / rest sharing storage, a piece with a non-finite j or h or a negative h. */
int tp3g_cut_first(const tp3g_pc *flat, int n, tp3g_pc *first, int capf, int *nf, tp3g_pc *rest, int capr, int *nr);

/* tick_max's path record: ticks (M:219), raises (M:225), nonempty rests dropped (M:221) and of those with sum == 1e-12, padded ticks
 * (M:222), and the pieces of each tick after the pad (M:223) in L[0..nL-1] (L may be NULL; the caller sets L and capL) */
typedef struct { int ticks, raises, tiny, eq, npad, nL, capL; int *L; } tp3g_tmpath;
/* M:214-228 tick_max: returns mx, -1 when a buffer is short, or TP3G_Q_INVALID. w: capw >= 4 n + 6 pieces of scratch, not
 * sharing storage with flat. hmax (finite, > 0): the longest stop the caller admits, in seconds; budget (1 .. INT_MAX): the ticks the caller
 * allows. Refused before w is written: n < 0 or 4 n + 6 above INT_MAX, a NULL pointer, capw short, shared storage, hmax or budget out of
 * range, a piece with a non-finite j or h or a negative h, sum(h) above hmax. Refused in the walk: the budget spent while a rest remains
 * (never a partial maximum), cut_first's or nsplit's refusal. hmax and budget are the CALLER's (no production value here: M3's S4.1
 * tp3planner job and S4.2 tp3stopd take them from each job's supported domain). p may be NULL. */
/* P3: tick_max for a caller that reads only whether mx > above (the stop set: CAP1). Every refusal and -1 is tick_max's;
 * a result <= above is tick_max's mx; a result > above is SOME count > above (the walk stops counting once mx passes above; it keeps
 * cutting the ticks, so the budget refusal is unchanged). No path record. */
int tp3g_tick_max_above(const double *S1, int ns1, double x, double v, double a, const tp3g_pc *flat, int n, tp3g_pc *w, int capw,
                        double hmax, long budget, int above);

#endif
