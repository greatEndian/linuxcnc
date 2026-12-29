#ifndef TP3_ATTEMPT_H
#define TP3_ATTEMPT_H
#include "tp3_port.h"

/* Each array has exactly one writer. Sequences and C/V cursors
 * are absolute. No thread may turn a failed snapshot into a decision. */
enum {
    A_SEQ, A_XE, A_CFG, A_JOB, A_PSER, A_SID, A_W4, A_PUB, A_TICK,
    A_PARENT, A_PARENT_W4, A_PARENT_PUB, A_JOIN, A_COUNT, A_PHASE,
    A_BASE, A_GAP, A_PLANNED, A_END
};
enum { Q_PIN = 1, Q_ISSUE, Q_FREEZE, Q_CANCEL, Q_CONSUMED };
enum { J_PINNED = 1, J_LOST, J_TRACKING, J_CLOSED, J_RELEASED, J_CANCEL, J_FLUSHED };
enum { D_OPEN, D_PROMOTED, D_CANCELLED, D_STOPPED, D_INVALIDATED };
enum { J_ISSUED = 19, J_SEALED, J_DISCARD, J_REFUSE, J_DEFERRED, J_SERIAL,
       J_PIN = 28, J_DECISION, J_REQUEST, J_REASON, J_HASH };
enum { D_REASON = 15, D_TICK, D_PARENT_SERIAL, D_PARENT_HASH, D_REVISION,
       D_POS, D_SLOT, D_COMMIT, D_FIRST, D_RETIRED, D_FINAL_J, D_CONS,
       D_TAIL, D_RESULT_REV, D_DRAIN, D_SEAM };

typedef struct { _Atomic uint64_t w[24]; } __attribute__((aligned(64))) tp3_attempt_q;
typedef struct { _Atomic uint64_t w[40]; } __attribute__((aligned(64))) tp3_attempt_j;
typedef struct { _Atomic uint64_t w[32]; } __attribute__((aligned(64))) tp3_attempt_d;

/* 1 = stable, 0 = empty, -1 = changing. One try, including in RT. */
static inline int tp3_attempt_read(const _Atomic uint64_t *src, uint64_t *dst, unsigned n)
{
    uint64_t seq = atomic_load_explicit(src, memory_order_acquire);
    dst[0] = seq;
    if (!seq) return 0;
    if (seq & 1u) return -1;
    for (unsigned i = 1; i < n; ++i)
        dst[i] = atomic_load_explicit(src + i, memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    return atomic_load_explicit(src, memory_order_relaxed) == seq ? 1 : -1;
}

static inline int tp3_attempt_write(_Atomic uint64_t *dst, uint64_t *src, unsigned n)
{
    uint64_t seq = atomic_load_explicit(dst, memory_order_relaxed);
    if ((seq & 1u) || seq >= ~(uint64_t)0 - 1u) return 0;
    atomic_store_explicit(dst, seq + 1u, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    for (unsigned i = 1; i < n; ++i)
        atomic_store_explicit(dst + i, src[i], memory_order_relaxed);
    src[0] = seq + 2u;
    atomic_store_explicit(dst, src[0], memory_order_release);
    return 1;
}

static inline int tp3_attempt_same(const uint64_t *a, const uint64_t *b)
{
    for (unsigned i = A_XE; i <= A_COUNT; ++i)
        if (a[i] != b[i]) return 0;
    return 1;
}
#endif
