/********************************************************************
* Description: tp3_cold.h
*   When a trajectory cycle counts as cache-cold for the search budget
*   (tp3mod budget_cold, T10).
*
*   The search's code and data leave the caches when the planner does
*   little or nothing for a while: cold_after light calls in a row
*   (each doing fewer work units than budget_cold), or a gap in the
*   calls: motion calls the planner only in coordinated mode, so MANUAL
*   and the time before the first call look like no activity at all to
*   a count of calls. Every trajectory period without a call counts as
*   a light call, and the first call after the module is loaded is
*   cold. A gap of g ns at the trajectory period T ns adds round(g/T) - 1
*   light calls, so a gap alone makes the next call cold once it is
*   (cold_after + 1/2) periods long.
*
*   The cold state holds through light calls, so an idle call does not
*   use it up before the first heavy one; the first call that does
*   budget_cold units or more ends it, and the calls after it are warm
*   until the next cold_after light calls or gap.
*
*   Pure state and arithmetic, for the host tests too.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TP3_COLD_H
#define TP3_COLD_H

#include <rtapi_math64.h>

typedef struct {
    long light_run;             /* light calls and periods without a call since the last heavy call, at most cold_after */
    long long last_ns;          /* time of the previous call */
    int called;                 /* 0 until the first call */
} tp3_cold;

static inline void tp3_cold_add(tp3_cold *c, rtapi_u64 n, long cold_after)
{
    if (n == 0 || c->light_run >= cold_after) {
        return;
    }
    c->light_run = n >= (rtapi_u64)(cold_after - c->light_run) ? cold_after : c->light_run + (long)n;
}

/* At the start of a call at now_ns (monotonic) with the trajectory period
 * period_ns: nonzero if this call is cold. A period that is not positive
 * leaves only the count of light calls and the first call */
static inline int tp3_cold_enter(tp3_cold *c, long long now_ns, long long period_ns, long cold_after)
{
    if (!c->called) {
        c->light_run = cold_after > 0 ? cold_after : 0;
    } else if (period_ns > 0 && period_ns <= 0xffffffffLL && now_ns > c->last_ns) {
        rtapi_u64 n = rtapi_div_u64((rtapi_u64)(now_ns - c->last_ns) + (rtapi_u64)(period_ns / 2), (rtapi_u32)period_ns);
        tp3_cold_add(c, n > 0 ? n - 1 : 0, cold_after);
    }
    c->called = 1;
    c->last_ns = now_ns;
    return c->light_run >= cold_after;
}

/* At the end of the call, with the work units it did */
static inline void tp3_cold_leave(tp3_cold *c, unsigned long units, unsigned long budget_cold, long cold_after)
{
    if (units < budget_cold) {
        tp3_cold_add(c, 1, cold_after);
    } else {
        c->light_run = 0;
    }
}

#endif
