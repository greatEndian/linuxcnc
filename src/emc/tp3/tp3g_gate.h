/* tp3g_gate.h:  stage 2, S1.2a (.2a.md r3, PORT-MAP.r3 P15-P17). The generator's step gate and the independent admission,
 * bit for bit with the module of record (M = iland_current_stops.py 7b6314a5e807eda5) in mode set under the frozen switches:
 *   tp3g_gate_piece   h6.py:396-459 Run._chk_av / _gate_piece, with Run.ci / closed_range / lim_closed (h6.py:171-184) on loc = s0 - sref
 *   tp3g_step_gate    gen2.py:84-100 StepGate.check at an explicit tolerance (no global: G01)
 *   tp3g_step_gate_n  M:513-529 StepGateN.check: the guard, the two cap1 tests, then tp3g_step_gate at TP3G_TOL_NOISE
 *   tp3g_ck_gate      chk1c.py:145-204 chk_av / gate_pieces at an explicit TOL / ABS; chk1c.G as the record tp3g_ckg (g.c and g.w)
 *   tp3g_gate_t0      M:562-575 StopSet.gate_T0 (TOL 1e-12, ABS 0, the original table's env, rest + end, the reason string)
 *   tp3g_admit        M:577-582 StopSet.admit
 * Every entry point returns TP3G_GATE_INVALID, with no result, on the guard of plan s.2.6: a malformed table / env, a non-finite input, a
 * non-finite piece end (or crossing / peak value), pow(h, 3.0) overflowing for a finite h. nRT only; nothing is allocated. */
#ifndef TP3G_GATE_H
#define TP3G_GATE_H
#include "tp3g_arith.h"
#include "tp3g_tab.h"

#define TP3G_GATE_INVALID (-2)

/* M's mode-set constants (configure / set_inst become constants: C01, C02) */
#define TP3G_TOL_NOISE 1e-12          /* M:48 TOL_NOISE */
#define TP3G_MARGIN_M 1e-7            /* M:47 MARGIN_M, configure("set")'s return (M:503) */
#define TP3G_TOLV_SET 0.0             /* M:499-501 TOLV, R1.TOLV, L2R.TOLV in mode set */
#define TP3G_TOL_INST_SET 0.0         /* M:502 set_inst(0.0): h6 / h7 TOL_INST outside StepGateN */
#define TP3G_GATE_CAP1 16             /* M:133 CAP1 */
/* h6.py's constants */
#define TP3G_H6_TOL_INST_DEFAULT 1e-6 /* h6.py:38 TOL_INST (StopSet.ref only, P33) */
#define TP3G_H6_VNEG 1e-9             /* h6.py:39 VNEG */
#define TP3G_H6_DS_NEG 1e-12          /* h6.py:40 DS_NEG */
#define TP3G_H6_ABS 1e-12             /* h6.py:400, 405, 422, 453: the gates' absolute term */
#define TP3G_GATE_STEPS 80            /* h6.py:432, chk1c.py:176: the crossing bisection */
/* chk1c.py's constants (EPS is tp3g_tab.h's TP3G_ENV_EPS, chk1c.py:10) */
#define TP3G_CK_VNEG 1e-9             /* chk1c.py:11 VNEG */
#define TP3G_CK_DSNEG 1e-12           /* chk1c.py:12 DSNEG */
/* gate_T0 (M:564, 568-569) */
#define TP3G_T0_TOL 1e-12             /* M:564 chk1c.TOL = TOL_NOISE */
#define TP3G_T0_ABS 0.0               /* M:564 chk1c.ABS = 0.0 */
#define TP3G_T0_VREL 1e-9             /* M:568 abs(ve) <= 1e-9 max(1.0, v) + 1e-12 */
#define TP3G_T0_VABS 1e-12
#define TP3G_T0_AREL 1e-9             /* M:568 abs(ae) <= 1e-9 max(1.0, abs(a)) + 1e-9 */
#define TP3G_T0_AABS 1e-9
#define TP3G_T0_END 1e-9              /* M:569 xe <= env.end + 1e-9 */

/* h6's ct (the four counters the gate raises) and worst (gen2.py:90-91's set) */
typedef struct { long oV, oA, oJ, vneg; } tp3g_gct;
typedef struct { double a_ratio, v_ratio, ji_ratio, vmin, vend; } tp3g_gworst;
/* the executed path of one tp3g_gate_piece call (the fixture's path columns): br 0 j == 0, 1 tm outside (0, h), 2 dip, 3 peak; the
 * counts are of h6.py's lines 421, 423, 446, 448, 452, 454, 456, 458 and _chk_av's 399, 401, 404, 406 (over the end and every crossing) */
typedef struct {
    int i0, i1, ka, kb, has_tc, br;
    double tc;
    int l421, l423, l446, l448, l452, l454, l456, l458, a399, a401, a404, a406;
} tp3g_gpath;
/* StepGate.check's result: bad = sum(ct) + rev; cap1 = 1 on StepGateN's cap path (Python: (True, {.. cap1: 1}, 0, None), worst absent) */
typedef struct { long bad, rev; int cap1; tp3g_gct ct; tp3g_gworst w; int l95, l96, l98; } tp3g_sgres;
/* chk1c.G: c (oJ, oA, oV, vneg, rev, norest, beyond, pieces) and w (J, A, V, vmin, dsmin); chk1c.py:122-123 */
typedef struct { long oJ, oA, oV, vneg, rev, norest, beyond, pieces; double wJ, wA, wV, wvmin, wdsmin; } tp3g_ckg;
typedef struct { int l158, l159, l169, l174, l187, l190, l192, l196, l199, l202, c150, c152; } tp3g_ckpath;
/* gate_T0's locals at return (M:567-569) and its two appends */
typedef struct { double xe, ve, ae; int rest_ok, end_ok, l572, l574; } tp3g_t0info;
/* StopSet.admit_fail: the count and the last appended (x, v, a, why) */
typedef struct { long n; double x, v, a; char why[256]; } tp3g_admitlog;

/*  ( step 3): records shared by the two passes that judge ONE piece list, tp3g_finish (the step gate on the margined table) and
 * then tp3g_gate_t0 (chk1c on the original env), called from ss_legal. Every record is a pure function of its key, compared bit for bit
 * before use (a miss recomputes): he[k] = (h, pow(h, 3.0)) of piece k; xe[] = the crossing times of the cell-boundary bisection, keyed by
 * all six operands (x, v, a, j, h, c). A list is opened by tp3g_gsh_begin, which empties both record sets (hn = xn = 0): only entries written
 * since are ever read (he[k] is read only for k < hn, and every entry below hn was written, ok = 0 for a piece the step pass skipped), so
 * no earlier list's record is valid and no initial memory content matters. The struct is a work-space member (nRT, no allocation). NULL
 * in every call = the code as it was. */
#define TP3G_GSH_H 4096
#define TP3G_GSH_X 1024
typedef struct { double h, h3; int ok; } tp3g_gh3;
typedef struct { double x, v, a, j, h, c, tc; } tp3g_gxr;
typedef struct {
    int hn, xn, xr;
    tp3g_gh3 he[TP3G_GSH_H];
    tp3g_gxr xe[TP3G_GSH_X];
} tp3g_gshare;
void tp3g_gsh_begin(tp3g_gshare *sh);

/* plan s.2.6 item 1: n >= 1, s0 finite and non-decreasing, V / A / J > 0 and finite, the end finite; 1 ok, 0 malformed */
int tp3g_gate_tab_ok(const tp3g_tab *t);
int tp3g_gate_env_ok(const tp3g_env *e);
/* P1: the guard once per run. A loop that has run the full guard on its tab and env registers them (hold) for its run and
 * puts the previous registration back at its end (restore); while registered, tp3g_gate_tab_ok / tp3g_gate_env_ok return 1 for exactly
 * that pointer without re-reading the columns (no code writes a table's n, s1end / end or columns during a run: only tp3g_tab_make /
 * tp3g_env_make do). Any other pointer, and every call outside a run, gets the full check. One registration per thread. */
typedef struct { const tp3g_tab *t; const tp3g_env *e; } tp3g_gate_held;
void tp3g_gate_hold(const tp3g_tab *t, const tp3g_env *e, tp3g_gate_held *prev);
void tp3g_gate_restore(const tp3g_gate_held *prev);
/* h6 Run(tab, sref, ...)._gate_piece at TOL_INST tol: ct / w raised in place, out = (x2, v2, a2); p may be NULL. 0 or TP3G_GATE_INVALID */
/* gen2 StepGate(tab).check at tol (sref 0). 0 or TP3G_GATE_INVALID */
int tp3g_step_gate(const tp3g_tab *t, double tol, double x, double v, double a, const tp3g_pc *p, int n, tp3g_sgres *r);
/* M StepGateN(tab).check: S1 / ns1 = KD_S1 (the original table's s1 column). co_cap1 / kd_cap1s are CO["cap1"] / KD["cap1s"]; *nsplit
 * is set to tp3g_nsplit's count, or -1 when it is not called; *l = the executed lines M:518, 521, 525 (l[0..2]). 0 or TP3G_GATE_INVALID */
int tp3g_step_gate_n(const tp3g_tab *t, const double *S1, int ns1, double x, double v, double a, const tp3g_pc *p, int n,
                     long *co_cap1, long *kd_cap1s, tp3g_sgres *r, int *nsplit, int l[3]);
/* chk1c.G */
void tp3g_ckg_init(tp3g_ckg *g);
/* chk1c.gate_pieces(env, x, v, a, pieces, g) at TOL / ABS (jl None): g raised, out = the end state; p may be NULL. 0 or INVALID */
/* StopSet.gate_T0: 1 legal, 0 not, TP3G_GATE_INVALID; why = the reason string (",".join(rs), "" when legal); info may be NULL */
int tp3g_gate_t0(const tp3g_env *e, double x, double v, double a, const tp3g_pc *p, int n, char *why, int wn, tp3g_t0info *info);
/* tp3g_step_gate / tp3g_ck_gate / tp3g_gate_t0 with the shared records sh (NULL = the plain call). tp3g_step_gate_s also returns the
 * end state of its chain (fin; NULL allowed). The plain calls are these with sh = NULL. */
int tp3g_step_gate_s(const tp3g_tab *t, double tol, double x, double v, double a, const tp3g_pc *p, int n, tp3g_sgres *r, tp3g_gshare *sh,
                     double fin[3]);
int tp3g_ck_gate_s(const tp3g_env *e, double tol, double abs_, tp3g_ckg *g, double x, double v, double a, const tp3g_pc *p, int n,
                   double out[3], tp3g_ckpath *path, tp3g_gshare *sh);
int tp3g_gate_t0_s(const tp3g_env *e, double x, double v, double a, const tp3g_pc *p, int n, char *why, int wn, tp3g_t0info *info,
                   tp3g_gshare *sh);
/* StopSet.admit: as gate_t0; on 0 the (x, v, a, why) is appended to log; on TP3G_GATE_INVALID nothing is appended */
int tp3g_admit(const tp3g_env *e, double x, double v, double a, const tp3g_pc *p, int n, char *why, int wn, tp3g_admitlog *log);

/* 1 = rows [from, to) of the table and its env pass the held table's column check */
int tp3g_gate_append_ok(const tp3g_tab *t, const tp3g_env *e, int from, int to);

#endif
