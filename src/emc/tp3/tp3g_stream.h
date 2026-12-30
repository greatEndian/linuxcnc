/* tp3g_stream.h:  stage 2, S1.1b (PORT-MAP.r3 P14). The declared anchors' publication walk and caps: run_stream7's closures
 * kd_step and kd_row (R315 source/iland_current_stops.py 7b6314a5e807eda5, M:1097-1125) and their counters KD. KD_CAPS and KD_XD are
 * True (the frozen switches); the dead-end wiring of a cap (M:1156-1158) is S1.4b's. nRT only; no allocation.
 * A row goes out as the cell split cuts it, a stored stop's row too: no word is changed afterwards; a row that breaks the checker's rule is refused (tp3g_ge_row). */
#ifndef TP3G_STREAM_H
#define TP3G_STREAM_H
#include "tp3g_split.h"
#include "tp3g_tab.h"

#ifndef TP3G_CAP1
#define TP3G_CAP1 16           /* M:133; overridable at build time ONLY for the planted cap1 test of the stop period (port kits: -DTP3G_CAP1=1) */
#endif
#ifndef TP3G_CAP2
#define TP3G_CAP2 512          /* M:134; overridable at build time ONLY for the planted cap2 test of the composed stops (port kits: -DTP3G_CAP2=16) */
#endif
#define TP3G_KD_NONE (-3)      /* kd_step's None (M:1104) */

typedef struct {
    double xd[3];              /* the declared chain (M:1095) */
    double xd_dx, xd_dv, xd_da;
    long n1_max_raw, n1_max, pub_cap1, n2_max_raw, n2_max, pub_cap2, xd_rows, drift_over;
    long ck;                   /* the cell in which the cursor of the checker (and of realtime) stands at xd: found by position only where the chain opens (tp3g_kd_open), from there on one cell
                                * further at every piece end that reaches the end of its cell. Never looked up from xd: beside a border the position alone does not tell the cell */
    tp3g_kdsk sk;              /* split_cuts, split_skipped per reason */
} tp3g_kd;

#define TP3G_CUR_EPS 1e-9      /* mm: tp3chk.c CHK_EPS = tp3_x1.h TP3_X1_EPS */
/* a chain opens at (x, v, a): xd, and ck = the lowest cell whose end + TP3G_CUR_EPS is not below x (tp3chk.c locate), at rest on that end the next one */
void tp3g_kd_open(tp3g_kd *kd, const double *S1, int ns1, double x, double v, double a);
/* M:1097-1108 kd_step: the tokens to write (count), TP3G_KD_NONE (above CAP1: not written), -1 above cap, TP3G_Q_INVALID */
int tp3g_kd_step(tp3g_kd *kd, const double *S1, int ns1, const tp3g_pc *p, int n, tp3g_tok *out, tp3g_tok *scr, int cap);
/* M:1110-1125 kd_row: the tokens (count; also on a cap, M:1116), *ok, and the declared words w (x, v, a on a cap) */
int tp3g_kd_row(tp3g_kd *kd, const double *S1, int ns1, double x, double v, double a, const tp3g_pc *p, int n, tp3g_tok *out,
                tp3g_tok *scr, int cap, int *ok, double w[3]);
/* the no-crossing rule of a stored stop's row, walked from the declared state kd->xd as the checker walks it (tp3chk.c walk_piece): the cursor starts in cell
 * kd->ck, every piece ends in its cell (at most TP3G_GE_EPS behind its end), a piece that reaches the cell's end moves the cursor by one cell. 1 = refused, *bad (may be NULL) = the first piece
 * that ends behind its cell and where; 0 = the row holds the rule. No word is changed */
#define TP3G_GE_EPS 1e-9       /* mm: the checker's CHK_EPS */
typedef struct { int piece; long cell; double end, x; } tp3g_gebad;
int tp3g_ge_row(const tp3g_kd *kd, const double *S1, int ns1, const tp3g_tok *t, int m, tp3g_gebad *bad);
int tp3g_ge_check(const tp3g_env *e, long ck, const double st[3], const tp3g_tok *t, int m);    /* the read-only checker walk of a finished stop list; ck = the cursor's cell at st */

#endif
