/* tp3g_ceil.h:  chunk S1.5a (P40, P50; NOTICE-S1.5a.md), line B. The ladder ceiling of the target, gen13.py's Ceil
 * (gen13.py:551-641) with pull_dt (gen13.py:47-85) and its constants (gen13.py:43-44, TAU = 0.003 as nominal95_current.py:31 sets it),
 * section-local, for M's target(c, x, v) = Ceil.target(vstar(c), x, v) when SMOOTH_ON (M:1080-1084). nRT; no realtime use.
 * State: the counters and the log (Ceil.cnt / Ceil.log). : the braking pass and its certificate are removed. */
#ifndef TP3G_CEIL_H
#define TP3G_CEIL_H
#include <stdint.h>
#include "tp3g_tab.h"
#include "tp3g_gate.h"

#define TP3G_CEIL_F 2.0         /* R2_F [fitted: B7-RULES ladder constant] */
#define TP3G_CEIL_GAIN 0.05     /* R2_GAIN [fitted: B7-RULES ladder constant] */
#define TP3G_CEIL_HLOOK 10.0    /* R2_HLOOK, mm [fitted: B7-RULES ladder constant] */
#define TP3G_CEIL_NMAX 64       /* R2_NMAX rows [fitted: B7-RULES ladder constant] */
#define TP3G_CEIL_TAU 0.003     /* TAU, s [fitted: nominal95_current.py:31] */
#define TP3G_CEIL_PEAKIT 100    /* pull_dt's bisection steps (gen13.py:74) [reasoned: past the double resolution of [lo, hi]] */

enum { TP3G_CK_FORCED, TP3G_CK_DIRECT, TP3G_CK_FULL, TP3G_CK_PEAK, TP3G_CK_BAD, TP3G_CK_N };

/* Ceil.cnt (gen13.py:560-561) */
typedef struct { long calls, below_target, applied, guard_off, lowered_steps, ceil_calls, pull_made, pull_refused, nsk, nlong, capdec; } tp3g_ceilcnt;
/* one row to the sink: kind 0 = a target call (k = calls, x, v, vt, m = the ceiling, res = the result, nlog = log rows of the call);
 * kind 1 = a Ceil.log row (gen13.py:604: k = ceil_calls, x, v, j, s0j, Vj, m, Am, Jm, Dd, need, dt, tw, two, kind, take) */
typedef struct {
    int row;
    long k, nlog, j;
    double x, v, vt, m, res, s0j, Vj, Am, Jm, Dd, need, dt, tw, two;
    int kind, take;
} tp3g_ceilrow;
typedef void (*tp3g_ceil_sinkf)(void *ctx, const tp3g_ceilrow *row);
typedef struct {
    const tp3g_tab *t;          /* the margined table (Ceil(tab), M:1080) */
    const double *s1;           /* the rows' s1 (tab.b1[i]["s1"], gen13.py:557) */
    int n;
    tp3g_ceilcnt cnt;
    long nlog;                  /* Ceil.log rows so far (len(self.log)) */
    tp3g_ceil_sinkf sink;       /* may be NULL */
    void *ctx;
} tp3g_ceil;

/* Ceil(tab) (gen13.py:555-562): counters zero.
 * Refused (TP3G_GATE_INVALID), one clause each: c NULL; t NULL; n != t->n; the table fails tp3g_gate_tab_ok; s1 NULL; an s1 that is
 * not finite or below its s0. s1: the cell ends (the env's s1 = the margined rows' s1). */
int tp3g_ceil_init(tp3g_ceil *c, const tp3g_tab *t, const double *s1, int n, tp3g_ceil_sinkf sink, void *ctx);
/* Ceil.target(vt, x, v) (gen13.py:628-641) -> *out; 0, or TP3G_GATE_INVALID where the reference raises (C1: dur's /J, /A and its sqrt;
 * dist_down's stop_phases /J, /A and sqrt) */
int tp3g_ceil_target(tp3g_ceil *c, double vt, double x, double v, double *out);
/* the parts, for the unit rows */
int tp3g_ceil_dur(double D, double A, double J, double *out);
int tp3g_ceil_dist_down(double m, double V, double A, double J, double *out);
/* pull_dt -> (dt, tw, two, kind, peak); 0 or TP3G_GATE_INVALID */
int tp3g_ceil_pull_dt(double v, double c, double w, double D, double A, double J, double out[4], int *kind);
int tp3g_ceil_ceiling(tp3g_ceil *c, double x, double v, double *out);

#endif
