/* tp3g_tab.h:  stage 2, S1.1a. The generator's limit tables: gen2.make_tab / h6.Tab (columns, the per-cell staircases),
 * M.margined, gen2.limits, and chk1c.Env (the original-table window of the admission gate). nRT only; the caller owns every array. */
#ifndef TP3G_TAB_H
#define TP3G_TAB_H

/* Enable the minimum-jerk stop proof only in the ordinary offline native build. */

#define TP3G_ENV_EPS 1e-9      /* chk1c.py:10 EPS */
#define TP3G_CELL_MAX 64       /* staircase entries kept per cell; more is an error (-1), never a truncation */
#include "tp3g_rowring.h"            /* the resident row view [tail_row, head_row), slot = id & slot_mask */
typedef struct { double s0, s1, V, A, J; } tp3g_row;
typedef struct { double c, A, J, Jspan; } tp3g_ease;            /* (s0[k], minA, J[k], jspan) */
typedef struct { double c, J; } tp3g_land;                      /* (s0[k], minJ) */
typedef struct { int done, ne, nl; tp3g_ease e[TP3G_CELL_MAX]; tp3g_land l[TP3G_CELL_MAX]; } tp3g_cellc;

/* h6.Tab built by gen2.make_tab: columns s0 / V / A / J, n, s1end = the last row's s1; cc: n cache slots (h6.Tab._cells) */
typedef struct { int n; double s1end; double *s0, *V, *A, *J; tp3g_cellc *cc; uint64_t tail_row, head_row, slot_mask; int open, cc_off, released; unsigned long long job, rtail; } tp3g_tab;      /* n == head_row for the readers not yet on the view; open: rows may still be appended behind */
/* chk1c.Env */
typedef struct { int n; double end; double *s0, *s1, *V, *A, *J; uint64_t tail_row, head_row, slot_mask; } tp3g_env;

/* Python bisect.bisect_right(a, x): the first index whose value is > x */
int tp3g_bisect_right(const double *a, int n, double x);
/* gen2.py:71-73 + h6.py:102-117 (D27); the caller gives five arrays of n (columns, cache) */
void tp3g_tab_make(tp3g_tab *t, const tp3g_row *rows, int n, double *s0, double *V, double *A, double *J, tp3g_cellc *cc);
/* h6.py:128-156 Tab.cell (D28-D34): the (ease, land) staircases of cell i; returns 0, or -1 above TP3G_CELL_MAX or where the reference
 * raises (6 * J[i] * J[i] == 0.0: d_stop's divisor at h6.py:138 -> :58; the cache slot stays not done) */
int tp3g_tab_cell(tp3g_tab *t, int i, const tp3g_cellc **out);
/* M:506-510 margined (D35) */
void tp3g_margined(const tp3g_row *rows, int n, double m, tp3g_row *out);
/* gen2.py:172-182 limits (D36-D40): out = (J, A, V) */
void tp3g_limits(const tp3g_tab *t, double x, double v, double a, double out[3]);
/* tp3g_arme_T with the V-cap 2-step landing from above (tp3g_arith.c); t == NULL is tp3g_arme_T unchanged */
double tp3g_arme_Tl(const tp3g_tab *t, double x, double v, double a, double vt, double J, double A, double V, double Tg);
#define TP3G_VCAP_NC 8
extern long tp3g_vcap_cnt[TP3G_VCAP_NC];
/* chk1c.py:25-32 (D41) */
void tp3g_env_make(tp3g_env *e, const tp3g_row *rows, int n, double *s0, double *s1, double *V, double *A, double *J);
/* chk1c.py:34-37 cr (D42) */
void tp3g_env_cr(const tp3g_env *e, double lo, double hi, int *i0, int *i1);
/* chk1c.py:39-41 lim (D43): out = (V, A, J); -1 on an empty range (Python's min of an empty slice raises) */
int tp3g_env_lim(const tp3g_env *e, double lo, double hi, double out[3]);

/* ring: one appended row (number id) written into slot id & (N - 1) and its mirror slot, so the resident window is one dense run; its staircase slot is cleared (C1) */
void tp3g_tab_put(tp3g_tab *t, tp3g_env *e, const tp3g_row *row, const tp3g_row *mrow, uint64_t id);
/* 2 C4: the resident window of this thread's ring table. tail 0 = nothing released: every guard is off. A read below the tail (or a row outside
 * [tail, head)) is counted and named; the section is then refused. */
typedef struct { const double *s0t, *s0e, *s1; unsigned long long tail, head; int who; long n; } tp3g_ringwin;
extern __thread tp3g_ringwin tp3g_rw;
void tp3g_ring_refuse(const char *file, int line, const char *reader, double asked);
static inline void tp3g_ring_guard(const char *file, int line, const double *a, double x)
{
    if (tp3g_rw.tail && (a == tp3g_rw.s0t || a == tp3g_rw.s0e || a == tp3g_rw.s1) && x < tp3g_rw.s0e[0])
        tp3g_ring_refuse(file, line, "position below the tail", x);
}
/* every position -> row lookup of a generator module carries its own file:line into the guard */
#define tp3g_bisect_right(a, n, x) (tp3g_ring_guard(__FILE__, __LINE__, (a), (x)), (tp3g_bisect_right)((a), (n), (x)))
#define tp3g_row_above(a, lo, hi, x, mask) (tp3g_ring_guard(__FILE__, __LINE__, (a), (x)), (tp3g_row_above)((a), (lo), (hi), (x), (mask)))
/* the floor of one growth point: the row of fx (window index) less the look-back, never above cnt - 1, never below 0 */
int tp3g_ring_floor_step(const double *s0, int cnt, double fx, int lookback);

#endif
