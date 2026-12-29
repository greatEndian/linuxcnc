/*  (SCRATCH): the shared row numbering of plan, used by the generator table views (slice 1: tail_row held at 0).
 *
 * row_id is uint64, 0 for the first canonical kept row of one checked job / stream; it grows by one per row and never wraps.
 * The resident window is [tail, head) with head - tail <= TP3G_ROWRING_N; the physical slot of a row is id & (N - 1).
 * One writer advances head, the last reader advances tail. A full window refuses the push (backpressure): a slot is never reused
 * while its row is inside the window. This header holds no memory order: the owner of the two words adds release / acquire. */
#ifndef TP3G_ROWRING_H
#define TP3G_ROWRING_H

#include <stddef.h>
#include <stdint.h>

#ifndef TP3G_ROWRING_N
#define TP3G_ROWRING_N 2048u
#endif
_Static_assert((TP3G_ROWRING_N & (TP3G_ROWRING_N - 1u)) == 0u, "the slot mask needs a power of two");

typedef struct { uint64_t tail, head; } tp3g_rowring;

enum {
    TP3G_RR_OK = 0,
    TP3G_RR_BAD,        /* head < tail or head - tail > N: the two words are not a window */
    TP3G_RR_FULL,       /* no free slot: the writer keeps the row and retries after a release */
    TP3G_RR_END,        /* logical ids exhausted */
    TP3G_RR_BACK        /* release below tail or above head */
};

/* the storage of a table view. A read is a[id & mask]: the ring keeps 2,048 slots, a dense caller-sized array keeps slot = id. */
#define TP3G_RR_MASK ((uint64_t)(TP3G_ROWRING_N - 1u))
#define TP3G_DENSE_MASK (~(uint64_t)0)
/*  check A (TEST BUILD ONLY, -DTP3G_RR_CHECK): every read through RR_IDX with the job ring's mask, through TP3P_RM and through GW_RM checks tail <= id < head at
 * that moment; else file:line, id, tail, head, abort. NOT covered: the generator's mirrored plain views (mask TP3G_RR_MASK) and reads with an inline "& (N - 1)". */
#define TP3G_RR_RING_MASK TP3G_RR_MASK
#define RR_IDX(id, mask) ((size_t)((uint64_t)(id) & (mask)))

/* the first id in [lo, hi) whose word is above x; hi when none. a grows with the logical id and is read through mask. */
static inline uint64_t tp3g_first_above_masked(const double *a, uint64_t lo, uint64_t hi, double x, uint64_t mask)
{
    while (lo < hi) {
        const uint64_t mid = lo + (hi - lo) / 2u;

        if (a[RR_IDX(mid, mask)] > x)
            hi = mid;
        else
            lo = mid + 1u;
    }
    return lo;
}


/* the table views (tp3g_tab, tp3g_env, borrowed row tables) are read by logical row id in [tail_row, head_row) */
#define TP3G_ROW_LO(v) ((int)(v)->tail_row)
#define TP3G_ROW_HI(v) ((int)(v)->head_row)
#define TP3G_ROW_CNT(v) ((int)((v)->head_row - (v)->tail_row))
/* tp3g_bisect_right on the view: the first logical id whose word is above x; head when none */
static inline int tp3g_row_above(const double *a, uint64_t lo, uint64_t hi, double x, uint64_t mask)
{
    return (int)tp3g_first_above_masked(a, lo, hi, x, mask);
}

#endif
