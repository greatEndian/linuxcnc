#ifndef TP3_KEEP_H
#define TP3_KEEP_H
#include "tp3_split.h"

/* May an issued attempt outlive one newer latch? One rule for
 * RT (tp3_x1.c) and the producer (tp3_prod.c). issued: the history words of the
 * latch the attempt was built for; prev: the latch before this one; e: this
 * one; base: the NET word of the value in force (the parent's latch).
 * A raise is kept while the newer value is not below the issued one. A lowering
 * is kept while the newer value is below the value in force, on either side of
 * the issued one. */
static inline double tp3_keep_value(uint64_t u)
{
    union { uint64_t u; double d; } x = {u};
    return x.d;
}

static inline int tp3_keep_latch(const uint64_t *issued, const uint64_t *prev,
                                 const uint64_t *e, uint64_t base)
{
    /* The other route's scale is not this attempt's value. */
    const unsigned other = (issued[TP3_X4H_ER] >> 8) == TP3_X4_ROUTE_FEED ? TP3_X4H_FSR : TP3_X4H_FSF;
    if (e[TP3_X4H_ER] != issued[TP3_X4H_ER] || e[TP3_X4H_VLIM] != issued[TP3_X4H_VLIM] ||
        e[other] != issued[other]) return 0;                    /* route, enables, limit, other scale */
    if (e[TP3_X4H_NET] == prev[TP3_X4H_NET] && e[TP3_X4H_FSF] == prev[TP3_X4H_FSF] &&
        e[TP3_X4H_FSR] == prev[TP3_X4H_FSR]) return 0;          /* a latch with no value change */
    const double v = tp3_keep_value(e[TP3_X4H_NET]), i = tp3_keep_value(issued[TP3_X4H_NET]),
                 b = tp3_keep_value(base);
    if (!(v > 0.0)) return 0;                                   /* a newer 0.00 */
    if (i > b) return v >= i;                                   /* issued raise */
    if (i < b) return v < b;                                    /* issued lowering */
    return 0;                                                   /* no direction to go on in */
}
#endif
