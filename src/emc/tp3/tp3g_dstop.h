/* tp3g_dstop.h: the direct stop. One continuous braking to standstill, computed once from the limit table (V, A, J by place), without a search
 * over shapes. It is a port of the model dstop.py (version 22), operation for operation: the same input gives the same pieces, bit for bit
 * (test: t_dstop.c against vec22n, made by vectors22.py with ZT=1.000001e-9).
 *
 * THE RULE. Brake as hard as the place allows: full jerk down to the allowed braking, then hold. If the moment at which this place's own full
 * jerk brings speed and braking to 0 together (v = a^2 / (2 J)) comes in the current segment and the stop ends inside it, let go there: by
 * formula, this is the shortest stop. Otherwise let go at the LAST moment from which the easing keeps the allowed braking at every border it
 * passes and still has speed >= 0 when the braking reaches 0. If letting go at the end of a segment is forbidden, go on along the hardest braking
 * as long as the next segment allows the present braking and a later moment can still be right; if none comes, go back to the first forbidden
 * border, ease just in time for it, pass it, go on. The last stretch gets the one jerk j = a^2 / (2 v), with which speed and braking reach 0 at
 * the same moment. A start that this braking does not bring inside the limits ahead (too fast, too much acceleration, too much braking to be eased
 * away in time) is answered with TP3G_DSW_LATE. The computed end is never behind the end of the table.
 * PIECES. A piece never crosses a row border: it ends there, or before it where the jerk changes. Near a border at which the allowed braking or jerk
 * changes, the lower ones of both rows hold: over four times the checker's border zone, and at least the way of 1 ns. Whether the stop enters a row
 * within its speed and its allowed braking is asked where the checker begins to ask it: one of its border zones (and 8 rounding steps of a place)
 * before the border.
 * WORK. Every pass of the rule moves the state on by a segment or adds a piece, or it goes back once and then passes the border that forbade the
 * later moment. All passes and all segments that a look-ahead walks through are counted: at most TP3G_DS_MAXW, then the stop is refused.
 * nRT only, no allocation; the caller owns the result with its work space. */
#ifndef TP3G_DSTOP_H
#define TP3G_DSTOP_H
#include "tp3g_arith.h"
#include "tp3g_tab.h"

#define TP3G_DS_MAXP 1024      /* pieces of one stop before joining; more is refused (TP3G_DSW_PIECES), never cut off */
#define TP3G_DS_MAXS 6144      /* segments one stop may touch (at most 3 per row); more is refused (TP3G_DSW_PIECES) */
#define TP3G_DS_MAXW 20000     /* passes and look-ahead segments of one stop: the upper bound of its time; more is refused (TP3G_DSW_PIECES). Largest seen: 1,702 */

/* why there is no stop.
 * No room: RANGE = this stop ends behind the end of the table, or the start lies behind it; LATE = the start is past its last moment to let go, or this
 * braking does not keep the limits ahead; FAST = it would enter a row faster than the row allows. That is no proof that no other stop exists: the ramps
 * aim 2e-11 of the allowed braking below it, so a stop that needs the very last hair is not found, and in the border zones the lower limits of both rows
 * hold. What the caller does with these three answers: tp3g_stopset_run (tp3g_stopset.c).
 * This calculation has none: JERK = the landing would need more jerk than the place allows; LET = letting go without braking or speed; SEG = the
 * forbidden moment is not in its segment, or the easing for a border does not reach it (tables whose allowed braking is a matter of some ns);
 * PIECES = too many pieces, rows or passes; INPUT = no start on this table, or a row of it is no real limit (not a finite number above 0, rows out of
 * order, allowed braking reached in under 2 ns); OUTSIDE = the start itself is outside the limits */
enum { TP3G_DSW_NONE, TP3G_DSW_RANGE, TP3G_DSW_LATE, TP3G_DSW_JERK, TP3G_DSW_LET, TP3G_DSW_SEG, TP3G_DSW_PIECES, TP3G_DSW_INPUT, TP3G_DSW_OUTSIDE,
       TP3G_DSW_FAST, TP3G_DSW_N };

typedef struct { double x, v, a; } tp3g_dst;                            /* a state */
typedef struct { double x, v, a, j, h; int s; } tp3g_dsp;               /* a piece with its start state and its segment */
/* a segment: end place, jerk, allowed braking, the braking a ramp aims at; ca = a braking that is certainly early enough for everything ahead;
 * jx / jr = largest / smallest jerk from here on; vb = highest speed possible here; m = the row whose border the end is, or -1; r = its row */
typedef struct { double xb, J, A, U, ca, jx, jr, vb; int m, r; } tp3g_dsg;
typedef struct {
    int ok, why, npc;
    tp3g_pc pc[TP3G_DS_MAXP];
    /* work space */
    int ns, work;                                                       /* segments; passes and look-ahead segments so far */
    tp3g_dsp p[TP3G_DS_MAXP];
    tp3g_dsg g[TP3G_DS_MAXS];
} tp3g_dsres;

const char *tp3g_dstop_why(int code);
/* the stop from (x, v, a) on t (the planner's margined table, which has passed tp3g_gate_tab_ok; only the rows a stop can touch are looked at again
 * here): r->ok 1 with r->npc pieces (0 pieces = already at rest), or r->ok 0 with r->why.
 * The pieces are joined already; joining them once more would lose the cut around a speed peak. */
void tp3g_dstop(const tp3g_tab *t, double x, double v, double a, tp3g_dsres *r);
#endif
