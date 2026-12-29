/********************************************************************
* Description: tp3_period.h
*   TP3's trajectory period rule (the notes of the project
*  ): TP3 plans for, and its jerk bound holds for, a planner
*   called once every servo period. [EMCMOT]TRAJ_PERIOD must be unset or
*   equal to SERVO_PERIOD; a remainder (TRAJ_PERIOD mod SERVO_PERIOD) or a
*   multiple of the servo period is refused. (Motion itself runs the
*   planner every servo period whatever TRAJ_PERIOD says, but then scales
*   the joints' vel-cmd by the ratio: the setting is inconsistent.)
*
*   Pure arithmetic, for the host tests too.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TP3_PERIOD_H
#define TP3_PERIOD_H

#include <rtapi_math64.h>

enum { TP3_PERIOD_OK = 0, TP3_PERIOD_BAD = 1, TP3_PERIOD_REMAINDER = 2, TP3_PERIOD_MULTIPLE = 3 };

/* (closures): the largest servo period tp3_period_check accepts, ns: the same value as TP3_X2_P_MAX (tp3_x2.h; tp3mod.c asserts the two equal). A servo period of 0 or above it is BAD in every stage. */
#define TP3_PERIOD_SERVO_MAX 100000000LL

/* traj and servo in ns; the remainder and the whole ratio in *rem and *n */
static inline int tp3_period_check(long long traj, long long servo, long long *rem, long long *n)
{
    rtapi_u32 r = 0;
    *rem = 0;
    *n = 0;
    if (!(traj > 0 && servo > 0 && servo <= TP3_PERIOD_SERVO_MAX)) {   /* (closures): the upper bound was 0xffffffff (the divisor width), now the X2 period range */
        return TP3_PERIOD_BAD;
    }
    *n = (long long)rtapi_div_u64_rem((rtapi_u64)traj, (rtapi_u32)servo, &r);
    *rem = (long long)r;
    if (r != 0) {
        return TP3_PERIOD_REMAINDER;
    }
    return *n == 1 ? TP3_PERIOD_OK : TP3_PERIOD_MULTIPLE;
}

#endif
