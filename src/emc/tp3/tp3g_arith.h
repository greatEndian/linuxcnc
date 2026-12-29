/* tp3g_arith.h:  stage 2, S1.1a. The native r2 generator's piece arithmetic, ported operation for operation from the
 * module of record (R315 source/iland_current_stops.py 7b6314a5e807eda5) and the files it imports (gen2.py, h6.py).
 * nRT only, user space; no allocation. Bit equality with the reference needs: -ffp-contract=off (no FMA contraction) and
 * -fno-builtin-pow (every pow a run-time libm call, as CPython's float ** is; gcc would otherwise fold constant pows and rewrite
 * pow(x, 2.0)). Python's min / max keep the first of equal values: tp3g_pymin / tp3g_pymax, never fmin / fmax. */
#ifndef TP3G_ARITH_H
#define TP3G_ARITH_H
#include <math.h>
#include <string.h>
#include "tp3_piece.h"

#define TP3G_T 1e-3            /* gen2.py:25 T */
#define TP3G_H_MIN 1e-9        /* dust = a stored-stop piece shorter than 1 ns */
#define TP3G_VNEG 1e-9         /* h6.py:39 VNEG (gen2.py:18) */
#define TP3G_CLOSED_EPS 1e-9   /* h6.py:43 CLOSED_EPS */

typedef struct { double j, h; } tp3g_pc;     /* one constant-jerk piece (j, h) */
#define TP3G_PO(x) ((void)0)
#define TP3G_POC(d, s) ((void)0)

/* Python max(a, b): b only if b > a; Python min(a, b): b only if b < a (D13-D15, D20, D38) */
static inline double tp3g_pymax(double a, double b) { return (b > a) ? b : a; }
static inline double tp3g_pymin(double a, double b) { return (b < a) ? b : a; }

/* M:114-119 pev_list: tp3_piece_eval over EVERY piece, no h <= 0 skip (D01, D02) */
/* gen2.py:523-527 integ: pieces with h > 0.0 only, order E2 with pow(h, 3.0) (D03, D04) */
void tp3g_integ(double x, double v, double a, const tp3g_pc *p, int n, double out[3]);
/* gen2.py:219-227 step_state: -> x2, v2, ap, j and c0 (the -VNEG < v2 < 0 clamp) (D05-D08) */
int tp3g_step_state(double x, double v, double a, double ap, double out[4]);
/* h6.py:53-58 d_stop (D09-D12) */
double tp3g_d_stop(double v, double a, double A, double J);
/* h6.py:61-67 stop_phases -> ((-J, t1), (0.0, t2), (J, t3)) (D13-D18) */
void tp3g_stop_phases(double v, double a, double A, double J, tp3g_pc ph[3]);
extern long tp3g_od66_stretch, tp3g_od66_left, tp3g_i757_land; /* stop_phases stretch: done / kept (counted); landed */
/* h6.py:70-81 integrate: -> ds, v, a in out[0..2]; returns done = (left > 0.0) at the end (D19-D22) */
int tp3g_h6_integrate(double v, double a, const tp3g_pc *ph, int n, double left, double out[3]);
/* M:139-153 coal: merge consecutive pieces whose j has the same 8 bytes (D26). Returns the piece count, or -1 above cap. */
/* Python 3.11 builtin sum of doubles: left to right from 0 (P71, D45, D47) */
/* M:241-248 pad_rest with GRIDEND = True (the selected configuration; D44 not ported): a step shorter than T - 1e-12 gets a (0.0, T - tot)
 * rest piece (D45, D46). *tot receives the sum. Returns the piece count, or -1 above cap. */
int tp3g_pad_rest(const tp3g_pc *in, int n, tp3g_pc *out, int cap, double *tot);

/* P2: a bisection step left (lo, hi) unchanged bit for bit, and neither is a NaN: the next step has the same inputs, so
 * it and every later one repeat it (a fixed point) and the loop may end with the same lo, hi as its full count. A NaN never matches. */
static inline int tp3g_bis_fixed(double lo, double hi, double lo0, double hi0)
{
    return !isnan(lo) && !isnan(hi) && memcmp(&lo, &lo0, sizeof(lo)) == 0 && memcmp(&hi, &hi0, sizeof(hi)) == 0;
}

#endif
