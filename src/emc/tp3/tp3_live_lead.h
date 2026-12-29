/* tp3_live_lead.h: the ONE definition of the live lead policy. nRT only (tp3_prod.c, tp3planner.c and their controls); no RT object,
 * no checker object and no shared-memory layout depends on it. Every function here is pure.
 *
 * It replaces the historical count TP3_X3_NLEAD 78 in the planner's need gate (0 passes in 3,342 calls, unreachable under the
 * producer's own cap of 22 .. 26 entries). The planner's need gate only advises where deadline cuts the published path: a wrong pass can
 * cost continuity (a stop along a stored stop), never a safety limit. RT's own COVER check and the checker stay the enforcement. */
#ifndef TP3_LIVE_LEAD_H
#define TP3_LIVE_LEAD_H
#include <stdint.h>
#include "tp3_split.h"
#include "tp3_x1.h"
#include "tp3_x2.h"

/* The time the sealed, not yet consumed Seg-V entries have to outlast until the planner's next decision, beside one servo period.
 * working value: the loop asks sleep_ms(1); 6 ms is the upper end of the 4 .. 6 ms of the notes. The X2 queue
 * behind the entries counted here is not counted, which is the conservative side. */
#define TP3_X3_WAKE_NS 6000000u

/* ---- the producer's cap on old published rows ahead of X1 (moved unchanged from tp3_prod.c old_lead_limit) ----
 * Leave time for the HEAD, FIRST and a maximum recovery STEP, rounded
 * separately to ticks. A single tick cannot promote both HEAD and FIRST.
 * This producer bound can only exclude an attempt. RT alone owns FIRST.
 * rate is 64 bits wide on purpose: the report word is, and a word above 32 bits must give 0, not be cut. */
static inline uint64_t tp3_live_div_up(uint64_t a, uint64_t b)
{
    return a / b + (a % b != 0u);
}

static inline unsigned tp3_old_lead_limit(uint64_t period_ns, uint64_t rate)
{
    const uint64_t p = period_ns;
    if (!tp3_x4_credit_period(p) || rate == 0 || rate > UINT32_MAX) return 0;
    uint64_t budget = tp3_x1_budget((uint32_t)rate, (long)p);
    if (budget <= 191u) return 0;
    unsigned pieces = TP3_X1_CAP1 + TP3_X1_CAP2;
    unsigned parent = 4u * (14u + 2u * pieces) + 32u + 12u + 96u;
    unsigned step = 113u + 52u * pieces;
    unsigned head = 113u + 3u * TP3_X1_PRECW + 52u * TP3_X1_CAP2;
    uint64_t work_ticks = tp3_live_div_up(head + parent + 80u, budget - 191u) +
        tp3_live_div_up(step + parent + 80u + 56u + 8u, budget - 191u) +
        tp3_live_div_up(step + 88u, budget - 191u);
    uint64_t elapsed = (2u + work_ticks) * p; /* two adverse sample edges */
    if (elapsed >= TP3_X4_T7_NS) return 0;
    unsigned timed = (unsigned)((TP3_X4_T7_NS - elapsed) / 1000000u);
    unsigned maximum = p < 1000000u ? 31u : p == 1000000u ? 30u : 29u;
    return timed < maximum ? timed : maximum;
}

/* The need gate's lead in Seg-V entries (one normal STEP = TP3_X2_STEP_NS of stream time): N = ceil((TP3_X3_WAKE_NS + P) / G).
 * 0 = no valid lead, the gate stays closed: unsupported period or rate, or N above what the producer keeps after one whole batch
 * (old_lead_limit - TP3_X4_BATCH). N is never lowered to fit. */
static inline uint64_t tp3_x3_live_nlead(uint64_t period_ns, uint64_t rate)
{
    const unsigned cap = tp3_old_lead_limit(period_ns, rate);
    if (cap <= TP3_X4_BATCH) return 0u;
    const uint64_t n = (TP3_X3_WAKE_NS + period_ns + TP3_X2_STEP_NS - 1u) / TP3_X2_STEP_NS;
    return n <= cap - TP3_X4_BATCH ? n : 0u;
}

#endif
