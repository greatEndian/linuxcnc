/* tp3_x2.c: the X2 player in shadow (X2-SPEC.r3, sha16 88dc30eb9621ea0f; errata E3-1 .. E3-3). One call per servo tick (tp3_x2_tick), placed
 * where X1's call was. It plays the entries X1 has checked and committed, out of a private queue of checked copies, and writes what it
 * plays to the play log. It drives no motion and keeps no state of today's planner.
 *
 * The piece function is the one of tp3_piece.h, the same call and the same operands as the check's walk (r3 s.2.5): this file has no formula
 * for a position, a speed or an acceleration. Time is an integer (r3 s.2.3); the one 64-bit division goes through rtapi_div_u64_rem, so no
 * libgcc helper is referenced. Every loop is bounded by a constant (r3 s.2.9): the pop loop by TP3_X2_PQ, the piece walk by TP3_X1_CAP1,
 * the status packing by 14. No allocation, no recursion, no libm (fabs only), no print, no lock, no blocking call, no array on the stack. */
#include "tp3_x2.h"
#include <rtapi_math64.h>

static inline uint64_t dbits(double d)
{
    uint64_t u;
    memcpy(&u, &d, sizeof u);
    return u;
}
static inline double bitsd(uint64_t u)
{
    double d;
    memcpy(&d, &u, sizeof d);
    return d;
}

static inline void cnt_inc(tp3_x2 *p, unsigned k)               /* saturating u32 counter */
{
    if (p->cnt[k] != TP3_U32_MAX) p->cnt[k]++;
}

static inline tp3_x2_slot *slot_of(tp3_x2 *p, uint64_t q)       /* the slot of queue position q */
{
    return tp3_x2_slot_of(p, q);
}

/* X1's working buffer is the slot at qt (r3 s.2.2 [E-10]) */
static inline void aim(tp3_x2 *p)
{
    p->chk->W = slot_of(p, p->qt)->W;
}

/* ------------------------------------------------------------------------------------------------ play log (r3 s.2.7) */
static void plog(tp3_x2 *p, uint32_t kind, uint32_t flags, uint64_t sid, uint64_t gidx, uint64_t w3, uint64_t w4, uint64_t w5, uint64_t w6)
{
    tp3_x2_plog *l = p->pl;
    uint64_t prod = atomic_load_explicit(&l->pprod, memory_order_relaxed);
    uint64_t cons = atomic_load_explicit(&l->pcons, memory_order_acquire);
    uint64_t g = gidx & TP3_X2_GMASK;                           /* [V27-8] the mask is applied to every record */
    volatile uint64_t *r;
    if (prod - cons >= TP3_X2_PLOG) {                           /* a full log drops and counts, never waits */
        cnt_inc(p, TP3_X2_C_PLAY_LOG_DROPPED);
        return;
    }
    if (kind == TP3_X2_K_REFUSE && g != gidx) flags |= TP3_X2_F_TRUNC;   /* [V27-8] a gidx that does not fit 48 bits is marked, never spilled */
    r = (volatile uint64_t *)&l->rec[prod & (TP3_X2_PLOG - 1u)][0];
    r[0] = p->n;
    r[1] = sid;
    r[2] = g | ((uint64_t)(kind & 0xFFu) << 48) | ((uint64_t)(flags & 0xFFu) << 56);
    r[3] = w3;
    r[4] = w4;
    r[5] = w5;
    r[6] = w6;
    atomic_thread_fence(memory_order_release);
    r[7] = p->n;                                                /* last */
    atomic_store_explicit(&l->pprod, prod + 1u, memory_order_release);
}

/* ------------------------------------------------------------------------------------------------ end_stream (r3 s.2.6) */
static void end_stream(tp3_x2 *p, uint32_t reason)
{
    uint32_t flags = p->started_flag ? 0u : (uint32_t)TP3_X2_F_NOSTART;   /* no START record was logged: the flag says so [E-3] */
    switch (reason) {
    case TP3_X2_E_REFUSED:
        cnt_inc(p, TP3_X2_C_ENDED_REFUSED);
        break;
    case TP3_X2_E_EPOCH:
        cnt_inc(p, TP3_X2_C_ENDED_EPOCH);
        break;
    case TP3_X2_E_PERIOD:                                       /* [V27-15] F-12.6: ended_period and period_chg count the same event */
        cnt_inc(p, TP3_X2_C_ENDED_PERIOD);
        cnt_inc(p, TP3_X2_C_PERIOD_CHG);
        break;
    case TP3_X2_E_RANGE:
        cnt_inc(p, TP3_X2_C_ENDED_RANGE);
        break;
    case TP3_X2_E_EMPTY:
        cnt_inc(p, TP3_X2_C_ENDED_EMPTY);
        break;
    default:
        break;
    }
    p->st = TP3_X2_ST_ENDED;
    plog(p, TP3_X2_K_END, flags, p->sid, 0u, 0u, 0u, 0u, reason);
}

/* ------------------------------------------------------------------------------------------------ the sample (r3 s.2.5) */
/* the state at dt seconds into the step of entry e, from the checked copy and nothing else; returns the floating-point operations counted */
static uint32_t step_state(tp3_x2 *p, const tp3_x2_slot *e, uint32_t r, double dt, double *ox, double *ov, double *oa)
{
    double x = e->m.anc[0], v = e->m.anc[1], a = e->m.anc[2];   /* the carried state E of the check */
    double acc = 0.0;
    uint32_t n1 = (uint32_t)(e->W[5] >> 32), k, ops = 0u;
    if (r == 0u) {                                              /* the anchor itself, no evaluation: bit-equal to the check's chain */
        *ox = x;
        *ov = v;
        *oa = a;
        return 0u;
    }
    if (n1 > TP3_X1_CAP1) n1 = TP3_X1_CAP1;                     /* X1 refused n1 > 16 before the commit; the bound is kept explicit */
    for (k = 0u; k < n1; k++) {                                 /* BOUND: n1 <= 16 */
        double j = bitsd(e->W[TP3_X1_HDRW + 2u * k]);
        double h = bitsd(e->W[TP3_X1_HDRW + 2u * k + 1u]);
        double cum = acc + h;
        double nx, nv, na;
        ops += TP3_X2_OPS_PIECE;
        if (dt >= cum) {                                        /* a FULL piece: same call, same operands as the check */
            tp3_piece_eval(x, v, a, j, h, &nx, &nv, &na);
            x = nx;
            v = nv;
            a = na;
            acc = cum;
        } else {                                                /* the PARTIAL piece: the same function, h := dt - acc */
            tp3_piece_eval(x, v, a, j, dt - acc, &nx, &nv, &na);
            *ox = nx;
            *ov = nv;
            *oa = na;
            return ops;
        }
    }
    cnt_inc(p, TP3_X2_C_PAST);                                  /* dt >= sum h: excluded by STEPLEN; counted, expected 0 */
    *ox = x;
    *ov = v;
    *oa = a;
    return ops;
}

/* play_sample(n): returns the counted play work of the tick */
static uint32_t play_sample(tp3_x2 *p)
{
    uint64_t n = p->n, T, i, g;
    rtapi_u32 r32 = 0;
    uint32_t k, ops = 0u;
    tp3_x2_slot *e;
    if (p->st == TP3_X2_ST_ENDED) {                             /* [V27-9] the ticks in ENDED are counted, not logged */
        cnt_inc(p, TP3_X2_C_ENDED_HOLD_TICKS);
        return 0u;
    }
    if (p->st != TP3_X2_ST_ACTIVE) return 0u;                   /* WAIT, NOSTREAM: nothing is played, nothing logged */
    if (p->epoch_arg != p->epoch) {                             /* [V27-5] the epoch key of the stream against this tick's argument */
        end_stream(p, TP3_X2_E_EPOCH);
        return 0u;
    }
    if (p->P_now != p->P) {                                     /* a change of the period ends the play */
        end_stream(p, TP3_X2_E_PERIOD);
        return 0u;
    }
    if (n - p->n0 > TP3_X2_RANGE_TICKS) {
        end_stream(p, TP3_X2_E_RANGE);
        return 0u;
    }
    T = (n - p->n0) * (uint64_t)p->P + 1000000ull * p->g0;      /* P in [1, 1e8] and n - n0 <= 2^32: no wrap (r3 s.2.3) */
    i = (uint64_t)rtapi_div_u64_rem((rtapi_u64)T, (rtapi_u32)TP3_X2_STEP_NS, &r32);   /* one helper call, no plain 64-bit division */
    /* 1. drop the entries whose interval is over (BOUND: PQ iterations, qt - qh <= PQ) */
    for (k = 0u; k < TP3_X2_PQ && p->qh != p->qt; k++) {
        g = slot_of(p, p->qh)->W[3];
        if (g > i) break;                                       /* G <= i is false */
        if (p->sampled) p->sampled = 0;                         /* played: its interval is over, no count (r3 s.3.5: only never-sampled entries are counted) */
        else if (p->hG == g) cnt_inc(p, TP3_X2_C_STALE);        /* a hold tick waited for exactly this entry [E-13] */
        else cnt_inc(p, TP3_X2_C_SKIPPED);
        if (p->nstep_q) p->nstep_q--;
        p->qh++;
    }
    /* 2. the entry of this tick */
    if (p->qh != p->qt && slot_of(p, p->qh)->W[3] == i + 1u) {
        double dt = (double)r32 / 1e9;                          /* two exactly representable numbers: one correctly rounded quotient */
        double x, v, a;
        long long s;
        e = slot_of(p, p->qh);
        if (e->m.epoch != p->epoch) {                           /* [V27-5] the slot's epoch key against the stream's */
            end_stream(p, TP3_X2_E_EPOCH);
            return 0u;
        }
        if (e->m.commit_tick >= n) cnt_inc(p, TP3_X2_C_TICK_SKEW);   /* [V27-9] invariant, counted, never a hold branch */
        ops = TP3_X2_OPS_DT + step_state(p, e, (uint32_t)r32, dt, &x, &v, &a);
        if (e->W[3] != p->slack_G) {                            /* reported only: commit-to-need margin at the first sample of the entry */
            s = (long long)(p->hG == e->W[3] ? p->need_tick : n) - (long long)e->m.commit_tick;
            if (s > 0x7fffffffLL) s = 0x7fffffffLL;
            if (s < -0x7fffffffLL) s = -0x7fffffffLL;
            p->slack_G = e->W[3];
            if (s < (long long)p->slack_min) p->slack_min = (int)s;
        }
        if (p->held) {                                          /* [V27-9] the RESUME record is written before the sample record */
            cnt_inc(p, TP3_X2_C_LATE_RESUMES);
            p->held = 0;
            plog(p, TP3_X2_K_RESUME, 0u, p->sid, e->W[3], 0u, 0u, 0u, 0u);
        }
        p->out_x = x;
        p->out_v = v;
        p->out_a = a;
        p->sampled = 1;                                         /* the entry at qh has now been played */
        plog(p, r32 == 0u ? TP3_X2_K_SAMPLE_ANCHOR : TP3_X2_K_SAMPLE_PARTIAL, 0u, p->sid, e->W[3], dbits(x), dbits(v), dbits(a), T);
        cnt_inc(p, r32 == 0u ? TP3_X2_C_SAMPLES_ANCHOR : TP3_X2_C_SAMPLES_PARTIAL);
    } else if (p->closed && p->qh == p->qt) {                   /* the play has reached the refusal (r3 s.2.6) */
        end_stream(p, TP3_X2_E_REFUSED);
        return 0u;
    } else {                                                    /* the entry is not (yet) there: LATE */
        if (!p->held) {
            cnt_inc(p, TP3_X2_C_LATE_EVENTS);                   /* transition only */
            p->held = 1;
        }
        cnt_inc(p, TP3_X2_C_HOLD_TICKS);
        if (p->hG != i + 1u) p->need_tick = n;                  /* reported only: the tick at which the step was first needed */
        p->hG = i + 1u;
        plog(p, TP3_X2_K_HOLD, 0u, p->sid, i + 1u, dbits(p->out_x), dbits(p->out_v), dbits(p->out_a), T);   /* the last output is repeated (C-8) */
    }
    return ops;
}

/* ------------------------------------------------------------------------------------------------ stream start (r3 s.2.4) */
static int period_ok(long long period)
{
    return period >= 1 && period <= TP3_X2_P_MAX;
}

/* Keep the oldest missed change through every supersession. The checker
 * history has its own lifetime. This 512-byte RT ring is indexed only for
 * a waiting publication of the current epoch. Unsigned subtraction lifts
 * a retained u32 tick into the current report clock. */
static void wait_change(tp3_x2 *p, const tp3_x1 *x, uint64_t count)
{
    if (!x->scout_enabled || p->oldest_change_tick || !count || count >= x->latch) return;
    uint64_t first = count + 1u;
    int short_ring = x->latch - count > TP3_X1_WAIT_HISTORY;
    if (short_ring) first = x->latch - (TP3_X1_WAIT_HISTORY - 1u);
    uint32_t raw = x->latch_ticks[first % TP3_X1_WAIT_HISTORY];
    p->oldest_change_tick = x->command_tick - (uint32_t)(x->command_tick - raw);
    if (short_ring) {
        if (p->latch_ring_short != TP3_U32_MAX) ++p->latch_ring_short;
        plog(p, TP3_X2_K_WAIT_SHORT, 0u, p->sid, p->g0,
             count, first, p->oldest_change_tick, p->latch_ring_short);
    }
}

/* the end of a tick with st == WAIT; timed = 1 when the start timeout starts the play */
static void start_stream(tp3_x2 *p, int timed)
{
    if (!period_ok(p->P_now)) {                                 /* [V27-4] P validated again at START: END_PERIOD with NOSTART, no START record */
        end_stream(p, TP3_X2_E_PERIOD);
        return;
    }
    if (p->chk->scout_enabled && p->qh != p->qt) {
        uint64_t count = slot_of(p, p->qh)->W[4] >> 16;
        if (count < p->chk->latch) {
            if (p->wait_stale_start != TP3_U32_MAX) ++p->wait_stale_start;
            plog(p, TP3_X2_K_STALE_START, 0u, p->sid, p->g0,
                 count, p->chk->latch, p->oldest_change_tick, p->wait_stale_start);
        }
    }
    if (p->qh != p->qt) p->qh++;                                /* the HEAD is popped */
    p->P = p->P_now;
    p->n0 = p->n + 1u;                                          /* checkpoint g0 falls exactly on tick n0 */
    p->off_ns = (long long)(p->n0 * (uint64_t)p->P - 1000000ull * p->g0);
    p->held = 0;
    p->hG = 0u;
    p->sampled = 0;
    p->epoch = p->epoch_arg;                                    /* [V27-5] the epoch key of the stream */
    p->out_x = p->e0[0];                                        /* [E-5] a HOLD before any SAMPLE repeats E0 */
    p->out_v = p->e0[1];
    p->out_a = p->e0[2];
    p->st = TP3_X2_ST_ACTIVE;
    p->started_sid = p->sid;
    p->started_flag = 1;
    cnt_inc(p, TP3_X2_C_STARTED);
    if (timed) cnt_inc(p, TP3_X2_C_START_TIMEOUTS);
    plog(p, TP3_X2_K_START, 0u, p->sid, p->g0, dbits(p->e0[0]), dbits(p->e0[1]), dbits(p->e0[2]), (uint64_t)p->off_ns);
    plog(p, TP3_X2_K_START_P, 0u, p->sid, p->g0, (uint64_t)p->P, p->n0, 0u, 0u);
}

static void wait_check(tp3_x2 *p)
{
    if (p->st != TP3_X2_ST_WAIT) return;
    if (p->closed && p->nstep_q == 0u) {                        /* WAIT-closed [E-3] (a) */
        end_stream(p, TP3_X2_E_REFUSED);
        return;
    }
#ifdef TP3_S4G_X2
    uint32_t ovr_mask = 0u;                                     /* the override-scout reasons of THIS call (0 = none; also 0 when the scout block is skipped) */
#endif
    if (p->chk->scout_enabled && p->qh != p->qt) {
        tp3_x1 *x = p->chk;
        uint64_t count = slot_of(p, p->qh)->W[4] >> 16;
#ifdef TP3_S4G_X2
        ovr_mask = (!count ? TP3_X2_OVR_HOLD_NO_STAMP : 0u) | (count > x->latch ? TP3_X2_OVR_HOLD_AHEAD_LATCH : 0u) |
                   (!x->command_valid ? TP3_X2_OVR_HOLD_CMD_INVALID : 0u) | (p->wait_stamp_sid != p->sid ? TP3_X2_OVR_HOLD_SID_MISMATCH : 0u);
        if (ovr_mask != 0u)
            p->start_hold = 1;
#else
        if (!count || count > x->latch || !x->command_valid || p->wait_stamp_sid != p->sid)
            p->start_hold = 1;
#endif
        if (count < x->latch) wait_change(p, x, count);         /* noted for STALE_START only. Nobody replaces a first start for a newer factor (tp3_prod.c start_dead): the plan behind it takes the value over, so a wait gains nothing */
    }
    if (p->nstep_q >= (uint64_t)p->lead) {
        if (p->start_hold) {                                    /* D-9 / R5 (X3): a stop level is true: the START is withheld, the stream stays queued */
#ifdef TP3_S4G_X2
            if (ovr_mask != 0u) {                               /* a due START withheld with an override-scout reason active (O(1): one compare, one saturating increment, one store) */
                if (p->ovr_start_blocked != TP3_U32_MAX) p->ovr_start_blocked++;
                p->ovr_start_reason = ovr_mask;
            }
#endif
            p->start_blocked = 1;
            return;
        }
        start_stream(p, 0);
        return;
    }
    if (p->n - p->wait_n0 >= (uint64_t)p->wait_ticks) {         /* the timeout: wait_ticks was computed once, at WAIT entry */
        if (p->nstep_q >= 1u && p->start_hold) {
#ifdef TP3_S4G_X2
            if (ovr_mask != 0u) {                               /* the timeout route of the same withholding */
                if (p->ovr_start_blocked != TP3_U32_MAX) p->ovr_start_blocked++;
                p->ovr_start_reason = ovr_mask;
            }
#endif
            p->start_blocked = 1;
            return;
        }
        if (p->nstep_q >= 1u) start_stream(p, 1);
        else end_stream(p, TP3_X2_E_EMPTY);                     /* WAIT-empty [E-3] (b): not closed here, the test above took that case */
    }
}

/* ------------------------------------------------------------------------------------------------ the commit hook (r3 s.3.1 to s.3.3) */
static int refuse_play(tp3_x2 *p, const tp3_x1 *x, int head, uint32_t why)
{
    switch (why) {
    case TP3_X2_R_PENDING:
        cnt_inc(p, TP3_X2_C_REFUSE_PENDING);
        break;
    case TP3_X2_R_ORPHAN:
        cnt_inc(p, TP3_X2_C_REFUSE_ORPHAN);
        break;
    case TP3_X2_R_ILLEGAL:
        cnt_inc(p, TP3_X2_C_REFUSE_ILLEGAL);
        break;
    case TP3_X2_R_FORMAT:
        cnt_inc(p, TP3_X2_C_REFUSE_FORMAT);
        break;
    case TP3_X2_R_STEPLEN:
        cnt_inc(p, TP3_X2_C_REFUSE_STEPLEN);
        break;
    case TP3_X2_R_ROOM:
        cnt_inc(p, TP3_X2_C_PQ_FULL_TICKS);                     /* gate 5 cannot fail; counted pq_full_ticks otherwise (r3 s.3.2) */
        break;
    default:
        break;
    }
    /* a refused STEP entry of the active stream closes it (gates 2, 4, 5); gate 1 refusals never close, and a HEAD has no stream to close */
    if (!head && (why & (TP3_X2_R_ILLEGAL | TP3_X2_R_STEPLEN | TP3_X2_R_ROOM))) p->closed = 1;
    plog(p, TP3_X2_K_REFUSE, 0u, x->W[2], x->W[3], 0u, 0u, (uint64_t)x->flags, why);   /* E3-9: word 5 = X1 entry flags */
    if (p->x3p && !head && (why & (TP3_X2_R_ILLEGAL | TP3_X2_R_STEPLEN | TP3_X2_R_ROOM))) tp3_x3_refused(p->x3p);   /* M-3: step 9 of X3 s.2.1, after the record, the last statement */
    return (int)why;
}

/* Called at an entry boundary (or with X1 IDLE). Never release the old
 * extension chain just because a proposal was observed or refused. */
void tp3_x2_cancel_proposal(tp3_x2 *p)
{
    if (p->proposal.sid) {
        tp3_x1_chain_release(p->chk, p->proposal.sid);
        for (unsigned i = 0; i < 4u; i++)
            if (p->chk->fd[i].sid == p->proposal.sid) p->chk->fd[i].sid = 0;
    }
    p->proposal.sid = 0u;
}

/* Only a still-resident FUTURE parent of the current authorized tail can
 * provide a seam. Positional lookup is valid across consecutive grid indices. */
static tp3_x2_slot *resident_parent(tp3_x2 *p, uint64_t g, uint64_t *pos)
{
    uint64_t last, d;
    tp3_x2_slot *s;
    if (!p->takeover_ok || p->st != TP3_X2_ST_ACTIVE || p->closed ||
        p->qh == p->qt || g <= p->takeover_next) return 0;
    last = slot_of(p, p->qt - 1u)->W[3];
    if (g > last) return 0;
    d = last - g;
    if (d >= p->qt - p->qh) return 0;
    *pos = p->qt - 1u - d;
    s = slot_of(p, *pos);
    if (s->m.sid != p->tail_sid || s->W[2] != s->m.sid ||
        s->m.epoch != p->epoch || !s->W[TP3_X1_W_JOB] ||
        !s->W[TP3_X1_W_PUB] ||
        (s->m.flags & (TP3_X1_F_HEAD | TP3_X1_F_LAND | TP3_X1_F_ZERO_END | TP3_X1_F_INTERNAL_STOP)) ||
        s->W[3] != g || s->W[1] != p->epoch || s->m.flags != tp3_x1_flags(s->W[5]) ||
        (s->W[5] >> 32) > TP3_X1_CAP1 || (s->W[6] & 0xFFFFFFFFull) > TP3_X1_CAP2) return 0;
    return s;
}

static tp3_x2_slot *takeover_parent(tp3_x2 *p, uint64_t g, uint64_t *pos)
{
    tp3_x2_slot *s = resident_parent(p, g, pos);
    if (!s || !p->check_parent.verified || p->check_parent.revision != p->queue_revision ||
        p->check_parent.physical != p->slot_id[*pos & (TP3_X2_PQ - 1u)] ||
        p->check_parent.pos != *pos || p->check_parent.entry != p->chk->idx ||
        s->m.commit_tick != p->check_parent.tick || s->m.sid != p->check_parent.sid ||
        s->m.epoch != p->check_parent.xe || s->W[TP3_X1_W_CFG] != p->check_parent.cfg ||
        s->W[11] != p->check_parent.w11 || s->m.msum != p->check_parent.msum) return 0;
    /* The first successor STEP begins a new span after pos. If all
     * three current joins survive the cut the wire has no room for it. */
    if (p->join_count == 3u && p->joins[(p->join_head + 2u) & 3u].pos <= *pos)
        return 0;
    return s;
}

/* One X1 verdict remains in flight while hashing the private checked parent.
 * No other X1 writer can reuse its work slot. Re-locate on every tick since
 * the player may pop the seam, stop, change epoch or cancel the proposal. */
int tp3_x2_prepare_commit(tp3_x2 *p, tp3_x1 *x, unsigned *left, int *attempted)
{
    int head = (x->flags & TP3_X1_F_HEAD) != 0;
    int first = !head && p->proposal.sid && x->W[2] == p->proposal.sid;
    int takeover = first || (head && p->st == TP3_X2_ST_ACTIVE && x->W[TP3_X1_W_JOB]);
    unsigned cost = 80u; /* verdict log, metadata hash/stores and chain/descriptor retirement */
    /* The per-entry zero/terminal tests belong to this verdict. The
     * existing 80 already includes ordinary chain/descriptor retirement. */
    if (tp3_x1_mapped(x) >= 0) cost += 160u; /* map, gate and both D writes */
    if (!head) cost += (x->flags & TP3_X1_F_ZERO_END) ? 20u : 8u;
    uint64_t pos = 0;
    tp3_x2_slot *s = 0;
    p->check_parent.verified = 0;
    p->check_parent.corrupt = 0;
    if (takeover) {
        if (*attempted || *left < 32u) return 0;
        *attempted = 1;
        *left -= 32u;
        if (!(x->rtm || x->sgm || x->pgm) && p->queue_revision != ~0ull)
            s = resident_parent(p, head ? x->W[3] : p->proposal.g, &pos);
    }
    if (s) {
        unsigned nw = tp3_x1_bodyw(s->W[5], s->W[6]);
        if (!p->check_parent.cursor || p->check_parent.revision != p->queue_revision ||
            p->check_parent.physical != p->slot_id[pos & (TP3_X2_PQ - 1u)] ||
            p->check_parent.pos != pos || p->check_parent.entry != x->idx ||
            s->m.commit_tick != p->check_parent.tick || s->m.sid != p->check_parent.sid ||
            s->m.epoch != p->check_parent.xe || s->W[TP3_X1_W_CFG] != p->check_parent.cfg ||
            s->W[11] != p->check_parent.w11 || s->m.msum != p->check_parent.msum) {
            /* Bind the twelve cursor/hash/identity words afresh on reuse. */
            if (*left < 12u) return 0;
            *left -= 12u;
            p->check_parent.revision = p->queue_revision;
            p->check_parent.pos = pos;
            p->check_parent.physical = p->slot_id[pos & (TP3_X2_PQ - 1u)];
            p->check_parent.entry = x->idx;
            p->check_parent.tick = s->m.commit_tick;
            p->check_parent.sid = s->m.sid;
            p->check_parent.xe = s->m.epoch;
            p->check_parent.cfg = s->W[TP3_X1_W_CFG];
            p->check_parent.w11 = s->W[11];
            p->check_parent.msum = s->m.msum;
            p->check_parent.hash = TP3_X1_FNV0;
            p->check_parent.cursor = 0;
        }
        while (*left >= 4u && p->check_parent.cursor < 14u + nw) {
            unsigned k = p->check_parent.cursor++;
            unsigned wi = k < 11u ? k : k < 11u + nw ?
                tp3_x1_bodycopy(s->W[5], k - 11u) : TP3_X1_W_CFG + (k - 11u - nw);
            p->check_parent.hash = tp3_x1_hash_word(p->check_parent.hash, s->W[wi]);
            *left -= 4u;
        }
        if (p->check_parent.cursor != 14u + nw) return 0;
        cost += 96u; /* constant span-capacity and residency check */
        if (first) cost += 56u; /* three suffix comparisons and one join insertion */
        if (first && pos + 1u != p->qt)
            cost += 8u; /* index both positions, read and exchange their physical ids */
    }
    if (*left < cost) return 0;
    *left -= cost;
    if (s) {
        p->check_parent.verified = p->check_parent.hash == s->W[11] && tp3_x3_parent_meta_ok(p->x3p, s);
        p->check_parent.corrupt = !p->check_parent.verified;
    }
    return 1;
}

static int seam_equal(const tp3_x1 *x, const tp3_x2_slot *parent)
{
    unsigned k;
    for (k = 0; k < 3u; k++)
        if (x->W[7u + k] != dbits(parent->m.end[k]) ||
            dbits(x->anc[k]) != dbits(parent->m.end[k])) return 0;
    return 1;
}

/* Loss of the checked join retires only this issued attempt. */
static int missed_join(tp3_x2 *p, tp3_x1 *x, int head, unsigned cause)
{
    if (tp3_x1_mapped(x) >= 0 && x->decided[A_PHASE] == D_OPEN) {
        uint64_t *d = x->decided;
        d[A_PHASE] = D_CANCELLED;
        d[D_REASON] = cause;
        d[D_TICK] = x->tick;
        d[D_SEAM] = x->judged[A_JOIN];
        d[D_TAIL] = p->tail_sid;
        d[D_RESULT_REV] = p->queue_revision;
        tp3_attempt_write(x->decision->w, d, 32);
    }
    return refuse_play(p, x, head, TP3_X2_R_ORPHAN);
}

int tp3_x2_commit(tp3_x2 *p, tp3_x1 *x)
{
    uint64_t sid = x->W[2], gidx = x->W[3];
    int head = (x->flags & TP3_X1_F_HEAD) != 0u;
    uint32_t why = 0u, waited;
    tp3_x2_slot *s;
    uint64_t d;
    uint64_t replace = p->qt;
    const uint64_t *prec = &x->W[TP3_X1_PRECOPY];
    int promoting = 0, superseding = 0;
    int ordinal = tp3_x1_mapped(x);
    const uint64_t *j = x->judged;
    int checked_candidate = ordinal >= 0;
    if (checked_candidate) {
        int cancelled = x->decided[A_PHASE] == D_CANCELLED || x->decided[A_PHASE] == D_STOPPED;
        int valid = x->body_verified && x->idx + 1u == x->W[0] &&
            x->W[12] == x->W[0] && x->W[1] == j[A_XE] && sid == j[A_SID] &&
            gidx == j[A_JOIN] + (unsigned)ordinal && x->W[4] == j[A_W4] &&
            x->W[TP3_X1_W_CFG] == j[A_CFG] && x->W[TP3_X1_W_JOB] == j[A_JOB] &&
            x->W[TP3_X1_W_PUB] == j[A_PUB] && x->hash == j[J_HASH+ordinal] &&
            x->W[11] == x->hash && head == (ordinal == 0) &&
            !!(x->flags & TP3_X1_F_FIRST) == (ordinal == 1);
        if (!valid || x->sgm || x->pgm ||
            (x->rtm && !(cancelled && x->rtm == TP3_R_ORPHAN)) ||
            p->check_parent.corrupt) {
            if (head && p->x3p) tp3_x3_refused(p->x3p);
            return refuse_play(p, x, head, TP3_X2_R_ILLEGAL);
        }
        if (cancelled) return refuse_play(p, x, head, TP3_X2_R_ORPHAN);
    }
    if (head && x->scout_enabled && p->st == TP3_X2_ST_WAIT && p->qh != p->qt) {
        const tp3_x2_slot *old = slot_of(p, p->qh);
        const uint64_t count = x->W[4] >> 16;
        superseding = sid > p->sid && x->W[4] > old->W[4] &&
            count && count <= x->latch && gidx == p->g0 &&
            ((tp3_x1_tag_start(prec[TP3_X1_PR_TAG]) && !prec[TP3_X1_PR_PARENT]) ||
             (prec[TP3_X1_PR_TAG] == TP3_X1_REST_TAG && old->W[TP3_X1_PRECOPY] == TP3_X1_REST_TAG)) &&
            prec[TP3_X1_PR_LATCH] == count && x->W[1] == old->W[1] &&
            x->W[TP3_X1_W_CFG] == old->W[TP3_X1_W_CFG] &&
            x->W[TP3_X1_W_JOB] && x->W[TP3_X1_W_JOB] == old->W[TP3_X1_W_JOB] &&
            x->W[TP3_X1_W_PUB] && x->W[TP3_X1_W_PUB] != old->W[TP3_X1_W_PUB] &&
            x->W[7] == dbits(p->e0[0] - (double)((TP3_X1_FRAME(x->W[5]) - p->e0_fr) & 63u) * TP3_S_FRAME) && x->W[8] == dbits(p->e0[1]) &&
            x->W[9] == dbits(p->e0[2]);
    }
    if (head && !x->rtm && !x->sgm && !x->pgm && x->W[TP3_X1_W_JOB] &&
        prec[TP3_X1_PR_TAG] != TP3_X1_REST_TAG && prec[TP3_X1_PR_PARENT] && p->st != TP3_X2_ST_ACTIVE) {
        return missed_join(p, x, 1, 4);
    }
    if (p->x3p && p->st == TP3_X2_ST_ACTIVE && head && x->W[TP3_X1_W_JOB]) {
        if (x->ordered_fifo && prec[TP3_X1_PR_TAG] == TP3_X1_FIFO_TAG && !checked_candidate)
            return refuse_play(p, x, 1, TP3_X2_R_PENDING);
        /* HEAD is a proposal only. The check's work slot remains free, and
         * the current queue and all stored stops remain authoritative. */
        const tp3_x2_slot *parent = 0;
        if (!x->rtm && !x->sgm && !x->pgm && !(x->flags & TP3_X1_F_LAND) && gidx <= TP3_X2_G0_MAX &&
            sid > p->tail_sid && (!p->proposal.sid ||
                (sid > p->proposal.sid && x->W[4] > p->proposal.w4 && gidx > p->proposal.g)) &&
            (tp3_x1_tag_start(prec[TP3_X1_PR_TAG]) || prec[TP3_X1_PR_TAG] == TP3_X1_FIFO_TAG) &&
            prec[TP3_X1_PR_JOIN] == gidx)
            parent = takeover_parent(p, gidx, &replace);
        int zero = (prec[TP3_X1_PR_SCALE] << 1) == 0u;
        if (checked_candidate && parent && !seam_equal(x, parent)) {
            tp3_x3_refused(p->x3p);
            return refuse_play(p, x, 1, TP3_X2_R_ILLEGAL);
        }
        if ((zero && (prec[TP3_X1_PR_TAG] != TP3_X1_FIFO_TAG || !x->moving_zero_valid ||
                      prec[TP3_X1_PR_LATCH] != x->latch || !(x->anc[1] > 0.0))) ||
            !parent || prec[TP3_X1_PR_PARENT] != parent->m.sid ||
            prec[TP3_X1_PR_PARENT_HASH] != parent->W[prec[TP3_X1_PR_TAG] == TP3_X1_FIFO_TAG ? TP3_X1_W_PUB : 11u] ||
            x->W[1] != parent->W[1] ||
            x->W[TP3_X1_W_JOB] != parent->W[TP3_X1_W_JOB] ||
            x->W[TP3_X1_W_CFG] != parent->W[TP3_X1_W_CFG] ||
            x->W[4] <= parent->W[4] || !x->W[TP3_X1_W_PUB] ||
            !seam_equal(x, parent)) {
            if (checked_candidate) return missed_join(p, x, 1, 4);
            return refuse_play(p, x, 1, TP3_X2_R_PENDING);
        }
        tp3_x2_cancel_proposal(p); /* supersede only after successful validation */
        p->proposal.sid = sid;
        p->proposal.parent_sid = parent->m.sid;
        p->proposal.parent_hash = parent->W[11];
        p->proposal.parent_revision = p->queue_revision;
        p->proposal.parent_physical = p->slot_id[replace & (TP3_X2_PQ - 1u)];
        p->proposal.parent_tick = parent->m.commit_tick;
        p->proposal.parent_pos = replace;
        p->proposal.zero = zero;
        p->proposal.fifo = prec[TP3_X1_PR_TAG] == TP3_X1_FIFO_TAG;
        p->proposal.send = bitsd(prec[TP3_X1_PR_SEND]);
        p->proposal.parent_serial = parent->W[0];
        p->proposal.parent_pub = parent->W[TP3_X1_W_PUB];
        p->proposal.g = gidx;
        p->proposal.xe = x->W[1];
        p->proposal.cfg = x->W[TP3_X1_W_CFG];
        p->proposal.job = x->W[TP3_X1_W_JOB];
        p->proposal.pub = x->W[TP3_X1_W_PUB];
        p->proposal.w4 = x->W[4];
        for (unsigned k = 0; k < 3u; k++) p->proposal.seam[k] = x->W[7u+k];
        return 0;
    }
    if (!head && p->proposal.sid && sid == p->proposal.sid) {
        if (p->proposal.fifo && x->ordered_fifo && !checked_candidate)
            return refuse_play(p, x, 0, TP3_X2_R_ORPHAN);
        const tp3_x2_slot *parent = takeover_parent(p, p->proposal.g, &replace);
        /* Format/identity of the checked FIRST remains judgeable even
         * when the opportunity has expired in the same tick. */
        if (!(x->flags & TP3_X1_F_FIRST) || x->rtm || x->sgm || x->pgm ||
            gidx != p->proposal.g + 1u || x->W[1] != p->proposal.xe ||
            x->W[TP3_X1_W_CFG] != p->proposal.cfg || x->W[TP3_X1_W_JOB] != p->proposal.job ||
            x->W[TP3_X1_W_PUB] != p->proposal.pub || x->W[4] != p->proposal.w4 ||
            x->W[7] != p->proposal.seam[0] || x->W[8] != p->proposal.seam[1] ||
            x->W[9] != p->proposal.seam[2]) why = TP3_X2_R_ILLEGAL;
        else if (!(fabs(x->sumh - TP3_X2_STEPLEN_NOM) <= TP3_X2_STEPLEN_TOL))
            why = TP3_X2_R_STEPLEN;
        if (why) {
            tp3_x2_cancel_proposal(p);
            return refuse_play(p, x, 0, checked_candidate ? why : TP3_X2_R_ORPHAN);
        }
        if (!parent || p->queue_revision != p->proposal.parent_revision || replace != p->proposal.parent_pos ||
            p->slot_id[replace & (TP3_X2_PQ - 1u)] != p->proposal.parent_physical ||
            parent->m.commit_tick != p->proposal.parent_tick ||
            (p->proposal.zero && (!x->moving_zero_valid || (x->W[4] >> 16) != x->latch))) {
            tp3_x2_cancel_proposal(p);
            return missed_join(p, x, 0, 4);
        }
        if (parent->m.sid != p->proposal.parent_sid ||
            parent->W[11] != p->proposal.parent_hash || parent->W[0] != p->proposal.parent_serial ||
            parent->W[TP3_X1_W_PUB] != p->proposal.parent_pub || !seam_equal(x, parent)) {
            tp3_x2_cancel_proposal(p);
            return refuse_play(p, x, 0, checked_candidate ? TP3_X2_R_ILLEGAL : TP3_X2_R_ORPHAN);
        }
        replace++; /* retain the parent as well as every entry before it */
        promoting = 1;
    }
    if (p->x3p && head) {                                       /* (X3 s.4.3): a HEAD while X3 is not IDLE: NOTREST / RESUMESTATE before X2's gates */
        why = (uint32_t)tp3_x3_gate_head(p->x3p, p, x);
        if (why) return (int)why;
    }
    /* gate 1: stream state and stream id [E-1] */
    if (head) {
        if ((p->st == TP3_X2_ST_WAIT && !superseding) || p->st == TP3_X2_ST_ACTIVE) why = TP3_X2_R_PENDING;
        else if (p->st == TP3_X2_ST_ENDED) why = TP3_X2_R_ORPHAN;
    } else if (p->st == TP3_X2_ST_ENDED || p->st == TP3_X2_ST_NOSTREAM ||
               (!promoting && sid != p->tail_sid) || p->closed) {
        /* A foreign ACTIVE row has no authenticated terminal receipt. */
        why = checked_candidate ? TP3_X2_R_ILLEGAL : TP3_X2_R_ORPHAN;
    }
    if (!why && p->x3p && !head) {                              /* (X3 s.2.5 item 2): STOPPING after gate 1, before the legal / format / steplen / room gates */
        why = (uint32_t)tp3_x3_gate_step(p->x3p, p, x);
        if (why) return (int)why;
    }
    /* gate 2: X1's fully legal verdict */
    if (!why && !(x->rtm == 0u && x->sgm == 0u && x->pgm == 0u)) why = TP3_X2_R_ILLEGAL;
    if (!why && !head && !promoting && p->x3p && p->qt) {
        const tp3_x2_slot *tail = slot_of(p, p->qt - 1u);
        if ((tail->m.flags & TP3_X1_F_ZERO_END) || x->W[1] != tail->W[1] || x->W[4] != tail->W[4] ||
            x->W[TP3_X1_W_CFG] != tail->W[TP3_X1_W_CFG] ||
            x->W[TP3_X1_W_JOB] != tail->W[TP3_X1_W_JOB] ||
            x->W[TP3_X1_W_PUB] != tail->W[TP3_X1_W_PUB]) why = TP3_X2_R_ILLEGAL;
    }
    if (!why && !head && p->x3p) {
        int zero = promoting ? p->proposal.zero : p->tail_zero;
        if ((zero && (x->flags & TP3_X1_F_LAND)) ||
            ((x->flags & TP3_X1_F_ZERO_END) &&
             (!zero || x->n2 || dbits(x->ev) || dbits(x->ea) ||
              !(x->ex > (promoting ? bitsd(p->proposal.seam[0]) : p->zero_origin) &&
                x->ex < (promoting ? p->proposal.send : p->zero_send)))))
            why = TP3_X2_R_FORMAT;
    }
    /* gate 3: format for play (HEAD) */
    if (!why && head && gidx > TP3_X2_G0_MAX) why = TP3_X2_R_FORMAT;
    if (!why && !head && !promoting && p->have_last && p->qt != 0u &&
        (tp3_x2_slot_of(p, p->qt - 1u)->m.flags & TP3_X1_F_INTERNAL_STOP) &&
        (x->W[7] != p->last_end[0] || x->W[8] != 0u || x->W[9] != 0u)) why = TP3_X2_R_FORMAT;
    /* gate 4: STEPLEN (step entries); NaN is refused */
    if (!why && !head && !(fabs(x->sumh - TP3_X2_STEPLEN_NOM) <= TP3_X2_STEPLEN_TOL)) why = TP3_X2_R_STEPLEN;
    /* gate 5: room */
    if (!why && p->qt - p->qh >= TP3_X2_PQ - p->room_m) why = TP3_X2_R_ROOM;
    if (!why && !superseding && ((promoting ? replace : p->qt) - p->qh >= TP3_X2_PQ - p->room_m ||
        (promoting && replace - p->qh >= TP3_X2_HCAP + 1u))) why = TP3_X2_R_ROOM;   /* M-1 / D-5: room_m = 0 without X3 (X2's own rule) */
    if (why) {
        if (promoting) {
            tp3_x2_cancel_proposal(p);
            if (!checked_candidate || why == TP3_X2_R_ROOM) return missed_join(p, x, 0, 4);
            if (why == TP3_X2_R_FORMAT && p->x3p) tp3_x3_refused(p->x3p);
        }
        return refuse_play(p, x, head, why);
    }

    if (promoting && p->proposal.fifo && x->ordered_fifo &&
        (!checked_candidate || ordinal != 1 || x->decided[A_PHASE] != D_OPEN ||
         j[A_PHASE] != J_TRACKING || j[A_PARENT] != p->proposal.parent_sid ||
         j[A_PARENT_PUB] != p->proposal.parent_pub || j[A_JOIN] != p->proposal.g ||
         j[A_PARENT_W4] != slot_of(p, replace-1u)->W[4] ||
         !(x->decided[D_RETIRED] & 1u))) {
        tp3_x2_cancel_proposal(p);
        return refuse_play(p, x, 0, checked_candidate ? TP3_X2_R_ILLEGAL : TP3_X2_R_ORPHAN);
    }

    /* commit: the check worked IN the slot at qt, so the commit is qt + 1 */
    tp3_x2_queue_changed(p);
    s = slot_of(p, p->qt);
    s->m.anc[0] = x->anc[0]; s->m.anc[1] = x->anc[1]; s->m.anc[2] = x->anc[2];
    s->m.end[0] = x->ex; s->m.end[1] = x->ev; s->m.end[2] = x->ea;
    s->m.sumh = x->sumh;
    s->m.commit_tick = p->n;
    s->m.flags = x->flags;
    s->m.spare = dbits(x->wk.x);                                /* Exact stored-stop endpoint, retained and bound in msum. */
    s->m.epoch = x->epoch;
    s->m.sid = sid;
    if (p->x3p) {                                               /* D-4 / M-2: the end of a HEAD is its declared E0; msum covers anc, end, sumh (X3 s.2.3) */
        uint64_t h = TP3_X1_FNV0;
        if (head) { s->m.end[0] = s->m.anc[0]; s->m.end[1] = s->m.anc[1]; s->m.end[2] = s->m.anc[2]; }
        h = tp3_x1_hash_word(h, dbits(s->m.anc[0])); h = tp3_x1_hash_word(h, dbits(s->m.anc[1])); h = tp3_x1_hash_word(h, dbits(s->m.anc[2]));
        h = tp3_x1_hash_word(h, dbits(s->m.end[0])); h = tp3_x1_hash_word(h, dbits(s->m.end[1])); h = tp3_x1_hash_word(h, dbits(s->m.end[2]));
        h = tp3_x1_hash_word(h, dbits(s->m.sumh));
        h = tp3_x1_hash_word(h, s->m.sid);
        h = tp3_x1_hash_word(h, s->m.spare);
        h = tp3_x1_hash_word(h, s->m.epoch);
        h = tp3_x1_hash_word(h, s->m.flags);
        h = tp3_x1_hash_word(h, s->W[11]);
        s->m.msum = h;
    }
    if (superseding) {
        uint64_t old_count = slot_of(p, p->qh)->W[4] >> 16;
        wait_change(p, x, old_count);
        p->superseded_sid = p->sid;
        tp3_x1_chain_release(x, p->sid);
        p->qh = p->qt; /* actual RT retirement; new HEAD is already in this slot */
        p->closed = 0;
        plog(p, TP3_X2_K_WAIT_SUPERSEDE, 0, sid, gidx, p->superseded_sid, x->W[4], 0, 0);
    }
    if (promoting) {
        /* Reorder only the discarded suffix and X1's finished work slot.
         * All retained slots, including the reserved popped stop slots,
         * keep their addresses. aim selects the next free slot below. */
        if (replace != p->qt) {
            unsigned dst = replace & (TP3_X2_PQ - 1u);
            unsigned src = p->qt & (TP3_X2_PQ - 1u);
            unsigned char displaced = p->slot_id[dst];
            p->slot_id[dst] = p->slot_id[src];
            p->slot_id[src] = displaced;
        }
        if (checked_candidate) {
            uint64_t *d = x->decided;
            d[A_PHASE] = D_PROMOTED;
            d[D_REASON] = 10;
            d[D_TICK] = x->tick;
            d[D_PARENT_SERIAL] = p->proposal.parent_serial;
            d[D_PARENT_HASH] = p->proposal.parent_hash;
            d[D_REVISION] = p->proposal.parent_revision;
            d[D_POS] = p->proposal.parent_pos;
            d[D_SLOT] = p->proposal.parent_physical;
            d[D_COMMIT] = p->proposal.parent_tick;
            d[D_FIRST] = x->idx + 1u;
            d[D_TAIL] = sid;
            d[D_RESULT_REV] = p->queue_revision;
            d[D_SEAM] = p->proposal.g;
            /* finish_verdict publishes D after the slot exchange and retirement. */
        }
        tp3_x1_chain_release(x, p->tail_sid);
        p->tail_zero = p->proposal.zero;
        p->zero_origin = bitsd(p->proposal.seam[0]);
        p->zero_send = p->proposal.send;
        p->tail_sid = sid;
        p->proposal.sid = 0u;
        while (p->join_count &&
               p->joins[(p->join_head + p->join_count - 1u) & 3u].pos >= replace)
            --p->join_count;
        unsigned join = (p->join_head + p->join_count) & 3u;
        p->joins[join].pos = replace;
        p->joins[join].g = gidx;
        p->joins[join].sid = sid;
        ++p->join_count;
        p->qt = replace;
        p->nstep_q = replace - p->qh; /* actual retained active prefix, before inserting the STEP */
    }
    if (!head && !promoting && p->have_last && gidx == p->last_gidx + 1u &&
        (dbits(TP3_X1_FRAME(x->W[5]) != p->last_fr ? x->anc[0] + (double)((TP3_X1_FRAME(x->W[5]) - p->last_fr) & 63u) * TP3_S_FRAME : x->anc[0]) != p->last_end[0] || dbits(x->anc[1]) != p->last_end[1] ||
         dbits(x->anc[2]) != p->last_end[2]))
        cnt_inc(p, TP3_X2_C_ANCHOR_BAD);                        /* end(G) against anchor(G + 1), bit for bit, checked at the commit of G + 1 */
    p->have_last = 1;
    p->last_gidx = gidx;
    p->last_end[0] = dbits(x->ex); p->last_end[1] = dbits(x->ev); p->last_end[2] = dbits(x->ea); p->last_fr = TP3_X1_FRAME(x->W[5]);
    p->qt++;
    aim(p);                                                     /* [E-10] W re-aimed at the next in-flight slot */
    d = p->qt - p->qh;
    if (d > p->cnt[TP3_X2_C_PQ_MAX]) p->cnt[TP3_X2_C_PQ_MAX] = (uint32_t)d;   /* d <= PQ = 128 */
    cnt_inc(p, TP3_X2_C_COMMITS);
    waited = (uint32_t)((uint32_t)x->tick - x->arr[x->idx & (TP3_X1_RING - 1u)]);   /* the check-to-commit wait, as X1's own log computes it */
    plog(p, TP3_X2_K_COMMIT, 0u, sid, gidx, dbits(x->sumh), (uint64_t)waited, (uint64_t)x->flags, p->n);   /* E3-9: word 5 = X1 entry flags */

    if (head) {                                                 /* the HEAD enters WAIT (only possible from NOSTREAM, gate 1) */
        rtapi_u32 r32 = 0;
        p->join_count = 0;
        p->wait_stamp_sid = 0;
        if (!superseding) p->oldest_change_tick = 0;
        p->tail_zero = 0;
        p->st = TP3_X2_ST_WAIT;
        p->sid = sid;
        p->tail_sid = sid;
        p->g0 = gidx;
        wait_change(p, x, s->W[4] >> 16);
        p->e0[0] = x->anc[0]; p->e0[1] = x->anc[1]; p->e0[2] = x->anc[2]; p->e0_fr = TP3_X1_FRAME(s->W[5]);   /* the HEAD's declared state (x->W is the next slot already, aim above) */
        p->nstep_q = 0u;
        p->wait_n0 = p->n;
        if (!period_ok(p->P_now)) {                             /* [V27-4] P validated before any division by it */
            end_stream(p, TP3_X2_E_PERIOD);
        } else {                                                /* the timeout, computed once: ceil(20,000,000 / P) */
            p->wait_ticks = (uint32_t)rtapi_div_u64_rem((rtapi_u64)(TP3_X2_TIMEOUT_NS + (uint64_t)p->P_now - 1u), (rtapi_u32)p->P_now, &r32);
        }
    } else {
        p->nstep_q++;
    }
    return 0;
}

/* (X3Ki): the wrapper X1 calls (tp3_x1.c stop_complete and the COVER phase); 0 when X3 is off */
int tp3_x2_cover_wait(tp3_x2 *p, double s_from, double x_end)
{
    return p->x3p ? tp3_x3_cover_wait(p->x3p, s_from, x_end) : 0;
}

int tp3_x2_internal_stop(tp3_x2 *p, double s)
{
    return p->x3p && p->st == TP3_X2_ST_ACTIVE && tp3_x3_internal_stop(p->x3p, s);
}

extern int tp3_x3_stopping(const struct tp3_x3 *q);

int tp3_x2_room(tp3_x2 *p, const tp3_x4_header *h)
{
    uint64_t depth = p->qt - p->qh;
    int wait_head = h && (h->flags & TP3_X1_F_HEAD) && p->st == TP3_X2_ST_WAIT &&
        depth && h->sid > p->sid && h->seq > slot_of(p, p->qh)->W[4];
    int proposal = h && p->takeover_ok && (h->flags & TP3_X1_F_HEAD) &&
        h->sid > p->tail_sid && h->g > p->takeover_next;
    int first = h && p->takeover_ok && p->proposal.sid && h->sid == p->proposal.sid &&
        h->g > 0 && h->g - 1u == p->proposal.g;
    /* a step the commit gate refuses (STOPPING) takes no queue slot, so X1 may check it above H_cap and drain a stopped stream */
    int dead = h && !(h->flags & TP3_X1_F_HEAD) && p->st == TP3_X2_ST_ACTIVE && h->sid &&
        (h->sid == p->sid || h->sid == p->tail_sid) && p->x3p && tp3_x3_stopping(p->x3p);
    /* The X1 scratch at qt must also preserve the last room_m popped slots.
     * A prospective truncation cannot provide room for this earlier write. */
    if (depth >= TP3_X2_PQ - p->room_m) {
        cnt_inc(p, TP3_X2_C_PQ_FULL_TICKS);
        return 0;
    }
    if (first) {
        uint64_t last = depth ? slot_of(p, p->qt - 1u)->W[3] : 0u;
        uint64_t join = p->proposal.g;
        if (!depth || join > last || last - join >= depth) first = 0;
        else {
            uint64_t retained = depth - (last - join);
            first = retained < TP3_X2_PQ - p->room_m && retained < TP3_X2_HCAP + 1u;
        }
    }
    if (p->x3p && tp3_x3_wait_cap(p->x3p) && !wait_head) return 0;            /* (X3Ki): before START at most the HEAD and `lead` steps are committed (X3's cap; read-only, uncounted, false without x3_drive) */
    if (depth >= TP3_X2_HCAP + 1u && !(proposal || first || wait_head || dead)) {                    /* S0 (errata s.9): H_cap, a deferral, no verdict, no chain break; O(1) */
        if (p->hcap_defer != TP3_U32_MAX) p->hcap_defer++;
        return 0;
    }
    return 1;
}

/* ------------------------------------------------------------------------------------------------ the flush (r3 s.3.7) */
void tp3_x2_new_epoch(tp3_x2 *p)
{
    if (p->x3p) tp3_x3_flush(p->x3p);                           /* X3 counts dead_entries and resets its state BEFORE the queue is emptied */
    if (p->st == TP3_X2_ST_WAIT || p->st == TP3_X2_ST_ACTIVE) end_stream(p, TP3_X2_E_EPOCH);
    tp3_x2_queue_changed(p);
    p->join_count = 0u;
    p->qh = 0u;
    p->qt = 0u;
    p->tail_zero = 0;
    p->tail_sid = 0u;
    p->proposal.sid = 0u;
    p->takeover_ok = 0;
    p->st = TP3_X2_ST_NOSTREAM;
    p->held = 0;
    p->nstep_q = 0u;
    p->closed = 0;
    p->hG = 0u;
    p->sampled = 0;
    p->started_sid = 0;
    p->started_flag = 0;
    p->have_last = 0;
    p->slack_G = 0u;
    aim(p);                                                     /* [E-10] W at pq[0].W (qt = 0) */
}

/* ------------------------------------------------------------------------------------------------ status block 2 and the tick (r3 s.2.7, s.2.1) */
static void status_out(tp3_x2 *p)
{
    tp3_x2_status *s = p->ss;
    unsigned k;
    for (k = 0u; k < TP3_X2_NCNT / 2u; k++)                     /* BOUND: 14 words; counter 2k low half, 2k + 1 high half */
        atomic_store_explicit(&s->w[k], (uint64_t)p->cnt[2u * k] | ((uint64_t)p->cnt[2u * k + 1u] << 32), memory_order_relaxed);
    atomic_store_explicit(&s->w[14], (uint64_t)p->work_max | ((uint64_t)p->ns_max << 32), memory_order_relaxed);
    atomic_store_explicit(&s->w[15], (uint64_t)(uint32_t)p->slack_min, memory_order_relaxed);
}

void tp3_x2_tick(tp3_x2 *p, uint64_t epoch, uint32_t budget, double ex_x_s, int ex_nlook, long period_ns)
{
    long long (*clk)(void) = p->chk->clock;                     /* NULL in the harness: no timing */
    long long t0 = 0;
    uint32_t ops;
    p->n++;                                                     /* (1) */
    p->epoch_arg = epoch;
    p->P_now = (long long)period_ns;
    if (clk) t0 = clk();
    ops = play_sample(p);                                       /* (2) the play, before the check */
    if (clk) {
        long long dt = clk() - t0;
        uint64_t ns = (uint64_t)(dt > 0 ? dt : 0);
        if (ns > 0xFFFFFFFFull) ns = 0xFFFFFFFFull;
        if ((uint32_t)ns > p->ns_max) p->ns_max = (uint32_t)ns;
    }
    if (ops > p->work_max) p->work_max = ops;
    tp3_x1_tick(p->chk, epoch, budget, ex_x_s, ex_nlook);       /* (3) the check and the commits of this tick */
    if (p->chk->tick != p->n) cnt_inc(p, TP3_X2_C_TICK_SKEW);   /* expected 0 */
    wait_check(p);                                              /* the stream starts or ends at the end of the tick (r3 s.2.4) */
    status_out(p);
}

/* ------------------------------------------------------------------------------------------------ setup (not RT) */
int tp3_x2_init(tp3_x2 *p, tp3_x1 *chk, tp3_x2_plog *pl, tp3_x2_status *ss, uint32_t lead)
{
    volatile unsigned char *b;
    size_t off;
    if (lead < 1u || lead > TP3_X2_PQ - 1u) return -1;          /* [E-9] the HEAD plus lead steps must fit the queue */
    memset(p, 0, sizeof *p);
    _Static_assert(TP3_X2_PQ <= 256u, "physical queue ids fit in one byte");
    for (unsigned i = 0; i < TP3_X2_PQ; ++i) p->slot_id[i] = (unsigned char)i;
    p->chk = chk;
    p->pl = pl;
    p->ss = ss;
    p->lead = lead;
    p->st = TP3_X2_ST_NOSTREAM;
    p->slack_min = 0x7fffffff;
    chk->x2p = p;
    aim(p);                                                     /* qt = 0: W at pq[0].W */
    b = (volatile unsigned char *)p;                            /* [V27-16] prefault: touch every 4 KiB page of the state, in non-RT context */
    /* cppcheck-suppress selfAssignment ; b is volatile: the read and write-back touch every page */
    for (off = 0u; off < sizeof *p; off += 4096u) b[off] = b[off];
    /* cppcheck-suppress selfAssignment ; b is volatile: the write-back touches the last page */
    b[sizeof *p - 1u] = b[sizeof *p - 1u];
    return 0;
}

/* ------------------------------------------------------------------------------------------------ the interface of X3 (declared in tp3_x2.h) */
void tp3_x2_log(tp3_x2 *p, uint32_t kind, uint32_t flags, uint64_t sid, uint64_t gidx, uint64_t w3, uint64_t w4, uint64_t w5, uint64_t w6)
{
    plog(p, kind, flags, sid, gidx, w3, w4, w5, w6);            /* / M-9: the same writer, kinds 10 .. 16 */
}

uint32_t tp3_x2_sample(tp3_x2 *p, const tp3_x2_slot *e, uint32_t r, double dt, double *ox, double *ov, double *oa)
{
    return step_state(p, e, r, dt, ox, ov, oa);                 /* D-7 */
}

void tp3_x2_end(tp3_x2 *p, uint32_t reason)
{
    end_stream(p, reason);
}

void tp3_x2_wait(tp3_x2 *p)
{
    wait_check(p);                                              /* D-9 */
}

void tp3_x2_status_write(tp3_x2 *p)
{
    status_out(p);
}
