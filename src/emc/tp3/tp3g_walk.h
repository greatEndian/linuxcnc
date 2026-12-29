/* tp3g_walk.h: the planner's own check of a finished stop list, bit for bit with l1run.py:175-190 finish(tab, gate, x, v, a, pieces): the step gate on
 * the planner's margined table at an explicit tolerance, the rest test and the end test (chunk S1.2d, PORT-MAP.r3 P24; the walking stop
 * builders of that chunk are gone: the stop is calculated, tp3g_dstop.h). nRT only; nothing is allocated. */
#ifndef TP3G_WALK_H
#define TP3G_WALK_H
#include "tp3g_gate.h"

#define TP3G_FIN_NLN 4                /* finish 182, 184, 187, 189 */
/* the reason strings (tp3g_walk_why), one code each */
enum { TP3G_WR_NONE, TP3G_WR_END, TP3G_WR_GV, TP3G_WR_GA, TP3G_WR_GJ, TP3G_WR_GVNEG, TP3G_WR_GREV, TP3G_WR_REST, TP3G_WR_N };
/* where an invalid call came from: the entry guard, the step gate */
enum { TP3G_WI_NONE, TP3G_WI_ENTRY, TP3G_WI_GATE };

typedef struct { int legal, nr, r[8], inv; long bad, rev, ln[TP3G_FIN_NLN]; double d, xe, ve, ae; } tp3g_finres;

const char *tp3g_walk_why(int code);
/* finish: 0 or TP3G_GATE_INVALID (f->inv the site) */
/* tp3g_finish with the shared records sh (tp3g_gate.h; NULL = tp3g_finish) */
int tp3g_finish_s(const tp3g_tab *t, double tol, double x, double v, double a, const tp3g_pc *p, int n, tp3g_finres *f, tp3g_gshare *sh);

#endif
