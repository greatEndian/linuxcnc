/********************************************************************
* Description: tp3_jobid.h
*   the widened job number. Non-RT only: no file compiled into tp3mod includes this header, tp3_seg.h and the
*   shared-memory layout are unchanged.
*     job = ((k / 1023) << 32) | (E x 1024 + 1 + (k % 1023)),  E < 2^22 (stream epoch), k <= 0xFFFFFFFE (job index in the epoch)
*   For k <= 1022 the word is bit-identical to the former E x 1024 + 1 + k.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TP3_JOBID_H
#define TP3_JOBID_H

#include <stdint.h>
#include "tp3_seg.h"                     /* tp3_seg_i, tp3_refusal_receipt (tp3_refusal_matches_w) */

#define TP3_JOB_KSPAN 1023u
#define TP3_JOB_KMAX 0xFFFFFFFEu

/* E < 2^22 and k <= TP3_JOB_KMAX are the caller's: the producer bounds both before it numbers a job */
static inline uint64_t tp3_job_encode(uint32_t E, uint32_t k)
{
    return ((uint64_t)(k / TP3_JOB_KSPAN) << 32) | ((uint64_t)E * 1024u + 1u + (k % TP3_JOB_KSPAN));
}

/* 1 = valid, *E and *k written; 0 = not a job word, *E and *k untouched */
static inline int tp3_job_decode(uint64_t job, uint32_t *E, uint32_t *k)
{
    uint32_t lo32 = (uint32_t)job, hi = (uint32_t)(job >> 32), lo;
    uint64_t kk;
    if (lo32 == 0u) return 0;
    lo = (lo32 - 1u) % 1024u;
    if (lo > TP3_JOB_KSPAN - 1u || hi > 0xFFFFFFFFu / TP3_JOB_KSPAN) return 0;
    kk = (uint64_t)hi * TP3_JOB_KSPAN + lo;
    if (kk > TP3_JOB_KMAX) return 0;
    *E = (lo32 - 1u) / 1024u;
    *k = (uint32_t)kk;
    return 1;
}

/* tp3_refusal_matches (tp3_seg.h) with only the epoch decode of the job word replaced by tp3_job_decode */
static inline int tp3_refusal_matches_w(const tp3_seg_i *i, uint64_t target,
        uint64_t job, uint64_t cfg, uint64_t iseq, uint64_t end_bits,
        uint64_t pub, uint64_t xe)
{
    const tp3_refusal_receipt *r = &i->refusal;
    uint32_t E = 0u, k = 0u;
    if (!target || !job || i->h.checked_writer != 1u ||
        atomic_load_explicit(&r->target, memory_order_acquire) != target) return 0;
    if (!tp3_job_decode(job, &E, &k)) return 0;
    uint64_t source = atomic_load_explicit(&r->xe, memory_order_relaxed);
    uint64_t sid = atomic_load_explicit(&r->sid, memory_order_relaxed);
    int match = (source >> 32) == E && (source >> 32) < target &&
        (sid >> 32) == (source >> 32) && (uint32_t)sid && (!pub || (pub == sid && xe == source)) &&
        atomic_load_explicit(&r->rs, memory_order_relaxed) &&
        atomic_load_explicit(&r->job, memory_order_relaxed) == job &&
        atomic_load_explicit(&r->cfg, memory_order_relaxed) == cfg &&
        atomic_load_explicit(&r->iseq, memory_order_relaxed) == iseq &&
        atomic_load_explicit(&r->x, memory_order_relaxed) == end_bits;
    atomic_thread_fence(memory_order_acquire);
    return match && atomic_load_explicit(&r->target, memory_order_relaxed) == target &&
        atomic_load_explicit(&i->rt_epoch, memory_order_acquire) == target;
}

#endif
