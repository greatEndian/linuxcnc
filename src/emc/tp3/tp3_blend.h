/********************************************************************
* Description: tp3_blend.h
*   Corner blends of the TP3 planner process: whether two moves stop at
*   their junction or blend, and the blend with the limits of its parts.
*
*   Ported from Luca Toniolo's tpnext (grandixximo/linuxcnc tpnext-ma @
*   7e141aae4d, src/emc/tpnext/tpn_plan.c: joinMoves and its helpers),
*   without the joint channels and without the checks that tie a blend
*   to the controller's live state: in TP3 a blend always lies beyond the
*   published horizon, so the governor can meet any limit it carries.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TP3_BLEND_H
#define TP3_BLEND_H

#include "tpn_geom.h"

/* the way of a move is its length over all axes; one degree of A B C counts as this much of it: a millimetre, in units of the machine. Set once, by the planner, before the first move */
extern double tp3_way_turn;

/* the thread behind one of its corners, stretch after stretch (a straight, a corner, a straight ...): way, highest speed, least A and J */
typedef struct { double way, V, A, J; } tp3_stretch;

/* what the junction needs to know about one move */
typedef struct {
    tpn_geom geom;
    tpn_lim lim;            /* limits of its interior */
    tpn_lim lim2;           /* D1 (B5): band 2, the same for the highest feed override (= lim if none) */
    double vreq;            /* programmed feed, along the way */
    double prog;            /* the F of the program for the moves beside it too (tp3_rprime_feed), HUGE_VAL = none, */
    int grp;                /* and what it counts: TP3_RP_GRP_* of the programmed words, before snapping, translation and coalescing */
    const tp3_stretch *beh; int nbeh;       /* a move of a thread: what follows the corner at its start, counted from the corner itself; as far as it is known (tp3planner.c, thread_join) */
    double vcorner;         /* a move of a thread: the most the corner at its end may have, for the sake of those behind it; 0 = no such limit */
    int spindle;            /* the spindle it follows */
    double vthread;         /* a move of a thread: pitch x commanded speed of the spindle; vreq is its cap */
    double h_in;            /* half length of the blend at its start, 0 = none */
    double back;            /* P2 c2: the straight length already published behind this run (a collinear split of one line at the marker capacity), 0 after a blend, corner, stop, arc or reset; read only by cornerTime */
    int canon_type;         /* EMC_MOTION_TYPE_* */
    int term_cond;          /* TC_TERM_COND_* in force when it was queued */
    double tolerance;       /* G64 P, 0 = none; at a corner the tighter one of the two moves */
    double reach;           /* G64.1 P, Q: the rounding at its ends begins at most this far from the corner; HUGE_VAL = no such limit */
    double ang_tolerance;   /* G64 E, or [TP3]ANGULAR_TOLERANCE, degrees; 0 = no intentional rounding (H6: exact up to TP3_ANG_EPS) */
    int atspeed;            /* waits for the spindle at its start */
    int sync;               /* TC_SYNC_*: spindle-synchronized (P3.8) */
} tp3_bmove;

/* A and J beside turning at the speed V, on every axis V^3 G2 + 3 V A G1 + J G <= jerk and V^2 G1 + A G <= acceleration (G, G1, G2: the bounds of the place): those with the shortest change of speed by dv. 1 = l is a set */
int tp3_lim_split(const tpn_axlim *ax, const tpn_vec *G, const tpn_vec *G1, const tpn_vec *G2, double V, double dv, tpn_lim *l);
/* its two halves, for any n rows (axes, joints): A is lowered to what they allow, then J to what A leaves of the jerk */
void tp3_split_a(int n, const double *acc, const double *jerk, const double *G, const double *G1, const double *G2, double V, double dv, double *A);
void tp3_split_j(int n, const double *jerk, const double *G, const double *G1, const double *G2, double V, double A, double *J);

/* H6: the angular tolerance 0 means "no intentional angular corner rounding", not
 * "unbounded". The blend is then held to TP3_ANG_EPS degrees of the programmed angles. That is NOT a geometric
 * tolerance: it is the allowance for the double-precision error of building a blend and measuring its distance
 * to the path, which grows with |angle| (unwrapped). Measured on the host (W30 test_ang.c, rates that are not
 * exactly representable): the worst blend-to-path angle error is 6e-14 deg at |angle| 1e3, 1e-12 at 1e4,
 * 8e-12 at 1e5, 6.5e-11 at 1e6 (about 1e-16 |angle|), 2e-9 at 1e7. 1e-9 deg is 100x the noise at 1e5 deg
 * (278 turns) and still passes blends unchanged at 1e6 deg; beyond ~1e7 deg the noise reaches it and blends
 * degrade to stops (the safe direction). 1e-9 deg = 1.7e-11 rad = 1.7e-8 mm at a 1 m radius. Never used
 * when E > 0. */
#define TP3_ANG_EPS 1e-9

enum { TP3_SHAPE_H5 = 0, TP3_SHAPE_H7, TP3_SHAPE_Q5F, TP3_SHAPE_Q7F, TP3_SHAPES };        /* degree 5: the curvature fits at both ends; degree 7: its rate too, so the jerk has no step there; q5f, q7f: the length along the blend is 2, 2.25 or 2.5 half lengths, chosen per corner */
typedef struct {
    double max_feed_scale;
    double T;               /* the servo period, s; 0 = not known */
    int planner_type;
    unsigned ang_mask; int shape;       /* bit i set: axis i is angular; shape: TP3_SHAPE_*, the blend between two lines ([TP3]BLEND_SHAPE) */ double tan_tol;     /* [TP3]TANGENT_TOLERANCE, 0 = none */
} tp3_bctx;

/* H6 (W36): counters of the certified deviation bound (planner process, for tests and diagnostics) */
typedef struct {
    unsigned long calls, fail, intervals, maxiv;
    unsigned long join_recheck_fail;    /* final blend of tp3_join failed its re-verification */
} tp3_cert_stats_t;
extern tp3_cert_stats_t tp3_cert_stats;

/* certified upper bound of the weighted deviation of blend b from the nearer of the moves prev and sg (see
 * tp3_blend.c); returns 1 with *U >= the true maximum, or 0 (not certified: reject) with *U the best figure seen */
int blendDeviationCert(tp3_bmove const *prev, tp3_bmove const *sg, tpn_blend const *b, tpn_vec const *w, double *U);

/* the junction of a and b is a stop whatever the geometry (G61 / G61.1,
 * rapid <-> feed, b waits for the spindle, b starts a position-synchronized
 * run: it starts from rest on the spindle index; the spindle-sync
 * mode differs between a and b) */
int tp3_must_stop(tp3_bmove const *a, tp3_bmove const *b);
/* a and b are collinear lines: the path is already G2 there, b simply
 * continues a (no blend, no stop) */
int tp3_straight_join(tp3_bmove const *a, tp3_bmove const *b);
/* a and b are flat arcs of one circle, b going on where a ends in the same direction: tangent and curvature
 * continue there, so b simply continues a as well (no blend, no stop) */
int tp3_circle_join(tp3_bmove const *a, tp3_bmove const *b);
/* at most this many regions per blend, 0 = no cap (set by the planner from [TP3]BLEND_MAX_PARTS) */
extern int tp3_blend_max_parts;

/* the regions a blend is published with: its TPN_NSUB parts, adjacent
 * ones merged where their limits are within TP3_BLEND_MERGE of each other
 * (each region takes the smallest limits of its parts); region i starts at
 * the fraction f0[i] of the blend */
#define TP3_BLEND_MERGE 0.9
typedef struct {
    int n;
    double f0[TPN_NSUB];
    tpn_lim lim[TPN_NSUB];
    tpn_lim lim2[TPN_NSUB];  /* D1 (B5): band 2 of each region (the smallest over its parts) */
} tp3_bparts;

/* does ONE braking from the speed V at the end of every region p of a corner (half length h) end on the way that is known behind it (sg->beh), and before a place that is slower than V? With the least A and J of its way, as realtime brakes
 * (tp3_stop_profile), and a cycle T late, as it decides */
int tp3_thread_stops(tp3_bparts const *p, double h, double V, double T, tp3_bmove const *sg);

/* Junction of a (its tail from L - hmax on still open) and b. Returns 0
 * for a stop there, 1 for a blend of half length *h: the quintic *bl,
 * sigma in [0, bl->H] (2h; q5f and q7f up to 2.5h), and its regions in *parts. In a cut the longest blend
 * the tolerance allows; between two rapids stop against blend and the
 * blend size are judged on the regions before their proof. */
/* P2 chunk 3 ( = A): the planner proves the limits of a blend before it publishes it (tp3_blend.c, tp3_blend_prove). Counters: calls, blends whose limits were lowered,
 * refusals by kind (a floor, the verify pass, a non-finite input, two neighbours that end bit-equal in both bands), the largest
 * relative lowering of V, A, J, and the number of regions lowered by more than 1e-9, 1e-6, 1e-3, 1e-2, 1e-1 (band 1 and 2, V, A, J). */
typedef struct {
    unsigned long calls, lowered, refused_floor, refused_verify, refused_nonfinite, refused_equal;
    double max_rel_V, max_rel_A, max_rel_J;
    unsigned long hist[2][3][5];
} tp3_prove_stats_t;
extern tp3_prove_stats_t tp3_prove_stats;
/* the widening of the proof: delta of the plan (mm) for a chunk from s0 to s1, tied to the judge's edge window and sliver by a test */
double tp3_prove_delta(double s0, double s1);
int tp3_blend_prove(tpn_axlim const *ax, tpn_blend const *b, int deg, double s0, tp3_bparts *parts, int band2);
/* the limits of the pieces of a run of short lines (tp3_run.c). A bend uses up acceleration and jerk the more the faster it is driven, and what it leaves changes the speed. So every sixth of a piece gets the
 * highest speed that is really reached there, not more, and for that speed the shortest change of speed, as an arc does (tp3_lim_split).
 * tp3_run_caps: the bounds of the sixths, and for each the speed at which its bend takes TP3_RUN_BEND of the acceleration or the jerk (top: the highest speed that may be wanted); need = so much of the run, from the
 * start of the piece, decides about it. tp3_run_speed: the speed reached at sixth k: its cap, or less where a slower place is near. at, cap: the middles (along the run) and the caps of the n places around it in their
 * order, i = its own; none farther than far counts. tp3_run_sets: the regions for the speeds v, neighbours joined where one set for both costs little, and proved like those of a rounding (s0: the s at which its chunk starts); 1 = *parts is a set, 0 = it cannot be driven */
#define TP3_RUN_BEND 0.75       /* the motion time is flat around it: 0.65 to 0.85 differ by 1 to 3 % on four programs */
typedef struct {
    tpn_vec G[TPN_NSUB], G1[TPN_NSUB], G2[TPN_NSUB];
    double cap[TPN_NSUB], need;
} tp3_run_six;
void tp3_run_caps(tpn_axlim const *ax, tpn_blend const *b, double top, double far, tp3_run_six *q);
double tp3_run_need(tpn_axlim const *ax, tp3_run_six const *q, double H, double v, double far);     /* the way, from the start of a piece of length H, that decides about its limits when it gets no more than v */
double tp3_run_speed(tpn_axlim const *ax, tp3_run_six const *q, int k, double const *at, double const *cap, int n, int i, double far);
int tp3_run_sets(tpn_axlim const *ax, tpn_blend const *b, tp3_run_six const *q, double const *v, double s0, tp3_bparts *parts);

int tp3_join(tp3_bctx const *cx, tpn_axlim const *ax, tp3_bmove const *a, double hmax,
        tp3_bmove const *b, double *h, tpn_blend *bl, int *bdeg, tp3_bparts *parts, double s_at_u0);     /* *bdeg: the degree of *bl, 5 or 7 */

#endif
