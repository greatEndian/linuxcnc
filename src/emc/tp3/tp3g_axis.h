/* tp3g_axis.h: LIMITS AXIS BY AXIS. The next step of 1 ms and a complete stop behind it, found together along the real path: every axis keeps its own speed, acceleration and jerk, with their signs, at
 * every moment. The main loop (tp3g_stream7.c, s7_axis) asks for one pair for each row. Without an answer the stored stop goes on by one step, so there is always a way out. nRT only, no allocation.
 * One scratch is shared by both objects: tp3g_axis_find, _ok, _start and the row function never wait, never call out and are never entered twice. */
#ifndef TP3G_AXIS_H
#define TP3G_AXIS_H
#include "tp3g_arith.h"
#include "tp3g_split.h"
#include "tpn_geom.h"
#include "tp3_ring.h"

typedef struct tp3g_axis tp3g_axis;

#define TP3G_AXIS_STOP_CAP 128         /* the pieces of one stored stop, at most; every piece lasts a whole number of steps of 1 ms */

/* one row of the view: from s0 to s1, on the piece q from its parameter u0 on, at most vf (feed x slider, velocity limit) */
typedef struct { double s0, s1; const tp3_piece *q; double u0, vf, vp, J, A; } tp3g_axis_way;    /* vp: the highest speed still allowed: what was asked for before the feed was lowered; else vp = vf.
                                                                                      * J, A: the limits of the row. Only the rule for prompt stops takes its smallest braking from them */
/* row k of the view; 0 = not there (it may be there at a later call) */
typedef int (*tp3g_axis_row)(void *ctx, int k, tp3g_axis_way *o);
/* what an object did since it was asked last. none: no pair, the stored stop went on; simple .. land: how the pair was found (land: its stop ends on the end of the way); low: whole stops refused because they brake too little somewhere or have
 * too many words; the bound on computing time: bound_plan = ms without plan and solver's stop, bound_all = ms answered 0 at once */
/* steps: that the found pairs brought, one each or a whole block; held: ms whose step was in the track already; shorter: blocks without a stop behind them, made shorter; refused: blocks whose words were refused */
typedef struct { long tries, samples, refusals, solves, judged, judge_refused, found, none, simple, brake, along, less, land, low, bound_plan, bound_all, steps, held, shorter, refused; } tp3g_axis_counts;

/* 1 = this processor runs the calculation (AVX2 and FMA); without them it is never used */
int tp3g_axis_able(void);
/* once, before the first job: how many mm the machine's unit of length is (1, or 25.4 on an inch machine). Everything handed over stays in machine units */
void tp3g_axis_unit(double mm);
/* the object of generator 0 or 1 (a feed change is calculated by the second one while the first goes on) */
tp3g_axis *tp3g_axis_of(int gen);
/* once for each call of the main loop: forgets every node and the last plan. words = how many pieces may end in one ms of a stored stop (tp3g_axis_words) */
void tp3g_axis_begin(tp3g_axis *a, const tpn_axlim *lim, tp3g_axis_row row, void *ctx, int words);
/* the words for a servo period: the writer takes 16 in one step, and writer and checker let at most P / 10 us + 2 end in the first ms of a stop; one is left for a border on the very edge of a ms */
static inline int tp3g_axis_words(uint64_t period_ns) { return (int)(period_ns < 140000u ? period_ns / 10000u + 2u : 16u) - 1; }
/* how much work one ms of motion may take, in counted units: 0 all of it; 1, 2 less, for a slow PC: rougher motion that takes a little longer. Gives the units; set: from the next ms on, for both objects */
#define TP3G_AXIS_WORKS 3
long tp3g_axis_work(int less, int set);
/* the motion an object has calculated since its begin or the last call of this, ms, the units of work it has used for it, and the CPU time they took, ns */
void tp3g_axis_spent(tp3g_axis *a, double *ms, double *units, double *ns);
/* what it did since the last call of this */
void tp3g_axis_counters(tp3g_axis *a, tp3g_axis_counts *c);

/* the stop pc is stored behind the state s from now on: called for every step that goes out, also for one played from a stored stop. The last 1024 are kept */
void tp3g_axis_keep(const double s[3], const tp3g_pc *pc, int n);
/* a start in motion: the stop that the motion so far has stored behind its state st. 1 = there is one (pc[0 .. *n - 1]) */
int tp3g_axis_start(tp3g_axis *a, const double st[3], tp3g_pc *pc, int cap, int *n);
/* the pair for the state st (way, speed, acceleration) at row c. stop[0 .. ns - 1] = the stored stop from st on, empty at rest; end = the end of the known way. *j = the jerk of the step,
 * closed = it is the true end: the last stop ends on it. pc[0 .. *n - 1] = the stop behind the step, whole steps of 1 ms, at rest not behind end. 1 = found, 0 = none */
int tp3g_axis_find(tp3g_axis *a, long c, const double st[3], const tp3g_pc *stop, int ns, double end, int closed, double *j, tp3g_pc *pc, int cap, int *n);
/* the stop period of the machine, steps of 1 ms (tp3_ini_period.h): the braking of a stored track begins at most tp3g_stop_n - 1 ms behind its step. Set once at the start, before the first job */
extern int tp3g_stop_n;
/* THE STOP PERIOD in use, in steps of 1 ms: one braking track is calculated behind every so many steps (1: behind every one; at most 24). With more than one, find answers with the first step of a block, and pc begins with
 * the other steps of it, then comes the stop: a complete stop behind every step, as before. For the steps of the block find says 0 (the stored track goes on) without any calculation */
void tp3g_axis_stops(int steps);
/* calm motion in long bends: 1 (the start) = on an arc or helix at least as long as the view the plan leaves room for a prompt stop, 0 = without that room. A change counts for
 * the top speed at once, for a place of the way when its node is made again: no stop, no new job */
void tp3g_axis_calm(int on);
/* the words of the last pair were refused: 1 = it was a block, ask find again from the same state, it will be half as long; 0 = it was one step */
int tp3g_axis_less(tp3g_axis *a);
/* the judge on the motion that goes out: the step (m1 = 0: none) from s0, the stop from s1, the state behind the step. 1 = every axis inside its limits and the feed, at rest at the end. It is a little
 * stricter than the checker (3 parts in 1e8 against 1 in 1e7): a stored stop is cut and written anew for every step that is played from it, which moves its last digits */
int tp3g_axis_ok(tp3g_axis *a, const double s0[3], const tp3g_pc *step, int m1, const double s1[3], const tp3g_pc *stop, int m2);

#endif
