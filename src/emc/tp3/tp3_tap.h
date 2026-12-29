/********************************************************************
* Description: tp3_tap.h
*   Rigid tapping (G33.1) for TP3: the tap follows the spindle both
*   ways along its line, through the spindle's reversals.
*
*   The spindle estimate and the jerk-limited follower are ported from
*   Luca Toniolo's tpnext (grandixximo/linuxcnc tpnext-ma @ 7e141aae4d,
*   src/emc/tpnext/tpn_sync.c tpnSpindleEstimate, tpn_run.c followJerk
*   and tpnTapAdvance). TP3 adds the bound: every step is taken only if a
*   stop from the state it leads to stays within the tap's allowed
*   overrun (stock: ten spindle turns past either end), otherwise the tap
*   brakes from where it is and reports it.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TP3_TAP_H
#define TP3_TAP_H

#include "tp3_governor.h"

typedef enum {
    TP3_TAP_IDLE = 0,
    TP3_TAP_RAMP,           /* at rest until its angle comes, then up to the spindle's speed onto the line u = (turns - r0) p */
    TP3_TAP_IN,             /* into the hole, following the spindle */
    TP3_TAP_OUT,            /* the spindle was reversed at depth: following it out */
    TP3_TAP_TOP,            /* the spindle was turned forward again above the start */
    TP3_TAP_STOP,           /* braking to rest (placement, abort, or the bound) */
    TP3_TAP_PLACE,          /* rest-to-rest back to the start */
    TP3_TAP_DONE,           /* at rest on the start */
    TP3_TAP_HALTED          /* at rest where an abort or the bound stopped it */
} tp3_tap_state;

typedef struct {
    tp3_tap_state state;
    double L;               /* programmed depth along the line */
    double p;               /* path units per spindle revolution */
    double sgn;             /* +1: the spindle count grows going in , -1  */
    double over;            /* allowed travel past either end */
    double V, A, J;         /* limits along the line */
    double u, v, a;         /* along the tap from its start, + into the hole */
    double r0;              /* the line begins this whole number of turns behind the index */
    double ep, ev, ea, ej;  /* spindle estimate: position, speed, acceleration, jerk */
    int halt_why;           /* 1 abort, 2 the bound, 3 the spindle count is not finite, 4 the output is held (tp3mod) */
    int next_place;         /* after the brake: place on the start */
    tp3_profile prof; tp3_state org; double t;   /* the brake or placement under way */
} tp3_tap;

/* spindle commands a cycle returns */
enum { TP3_TAP_KEEP = 0, TP3_TAP_REVERSE = 1, TP3_TAP_FORWARD = 2 };

/* at the index: count the spindle from here (revs = its raw count, speed its measured speed in rev/s, both
 * raw: the count falls when the spindle turns in reverse) */
void tp3_tap_start(tp3_tap *t, double L, double p, double sgn, double V, double A, double J, double revs,
        double speed);
/* one cycle of length T: advance the estimate with the raw spindle count, move the tap; returns a spindle
 * command (reverse it at depth, forward again above the start) */
int tp3_tap_cycle(tp3_tap *t, double revs, int abort, double T);

#endif
