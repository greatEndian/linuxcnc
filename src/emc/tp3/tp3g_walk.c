/* tp3g_walk.c: the planner's own check of a finished stop list (see tp3g_walk.h). Every expression in Python's order (`+` and `*` left to right); built with
 * -ffp-contract=off -fno-builtin-pow. The W ids are the decision points of chunk S1.2d's NOTICE. */
#include <math.h>
#include <string.h>
#include "tp3g_walk.h"

static int fin(double x) { return isfinite(x) != 0; }

static const char *const WHYS[TP3G_WR_N] = { "-", "end", "gate:over_V_inst", "gate:over_A_inst", "gate:over_J_inst", "gate:vneg", "gate:rev", "rest" };

const char *tp3g_walk_why(int c) { return (c >= 0 && c < TP3G_WR_N) ? WHYS[c] : "?"; }

int tp3g_finish_s(const tp3g_tab *t, double tol, double x, double v, double a, const tp3g_pc *p, int n, tp3g_finres *f, tp3g_gshare *sh)
{
    tp3g_sgres sg;
    double o[3];

    memset(f, 0, sizeof(*f));
    if (!tp3g_gate_tab_ok(t) || !fin(tol) || !fin(x) || !fin(v) || !fin(a) || n < 0) {
        f->inv = TP3G_WI_ENTRY;
        return TP3G_GATE_INVALID;
    }
    if (tp3g_step_gate_s(t, tol, x, v, a, p, n, &sg, sh, o)) {      /* W20 :178 */
        f->inv = TP3G_WI_GATE;
        return TP3G_GATE_INVALID;
    }
    f->bad = sg.bad;
    f->rev = sg.rev;
    if (sg.bad) {                                                   /* 179-184, CTKEYS' order */
        const long c[4] = { sg.ct.oV, sg.ct.oA, sg.ct.oJ, sg.ct.vneg };
        int k;

        for (k = 0; k < 4; k++)
            if (c[k]) {
                f->r[f->nr++] = TP3G_WR_GV + k;
                f->ln[0]++;
            }
        if (sg.rev) {
            f->r[f->nr++] = TP3G_WR_GREV;
            f->ln[1]++;
        }
    }
    /* tp3g_integ(x, v, a, p, n, o), o is the end state of the step gate's chain on the same list, set by tp3g_step_gate_s above, bit
     * for bit (both skip h <= 0, both evaluate x + v h + a h h / 2 + j pow(h, 3) / 6, v + a h + j h h / 2, a + j h from the previous state) */
    f->xe = o[0];
    f->ve = o[1];
    f->ae = o[2];
    if (fabs(o[1]) > 1e-9 * tp3g_pymax(1.0, v) + 1e-12 || fabs(o[2]) > 1e-9 * tp3g_pymax(1.0, fabs(a)) + 1e-9) {    /* W21 :186-187 */
        f->r[f->nr++] = TP3G_WR_REST;
        f->ln[2]++;
    }
    if (o[0] > t->s1end + 1e-9) {                                   /* W22 :188-189 */
        f->r[f->nr++] = TP3G_WR_END;
        f->ln[3]++;
    }
    f->legal = f->nr == 0;
    f->d = o[0] - x;
    return 0;
}

