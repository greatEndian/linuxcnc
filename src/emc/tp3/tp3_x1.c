/* tp3_x1.c: the X1 check in shadow (X0-SPEC.r2 s.2 to s.4, s.6). One resumable, work-counted entry state machine per servo tick.
 *
 * Every loop is bounded by a constant (spec s.3.8): the unit loop by TP3_X1_MAX_UNITS (each unit charges >= 6 operations, the budget is
 * clamped to 6 x that), the completions per tick by 4, the body copy by blocks of <= 64 words, the walks by n1 <= 16 / n2 <= 512 (tested
 * before any body read), the locate by TP3_X1_LOCATE_IT = 12 iterations (11 in v12, 9 up to v11), the retire by 4 cells per unit. No allocation, no recursion, no libm (+ - * / and
 * fabs only), no print, no lock, no blocking call, no array above 64 B on the stack. */
#include "tp3_x1.h"
#include "tp3_keep.h"
#include "tp3_x2.h"                     /* X2 r3 s.2.8: the three hook prototypes only (tp3_x2_commit, tp3_x2_room, tp3_x2_new_epoch) */

#define NANBITS 0x7ff8000000000000ull
#define TP3_X1_C_INTERNAL_STOP 40u     /* raw rest and exact adopted edge checks */

static inline uint64_t ldw(const uint64_t *p)           /* one volatile load: the producer may write the slot */
{
    return *(const volatile uint64_t *)p;
}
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

/* THE ZERO POINT OF A LONG PATH GOES ALONG (tp3_frame.h). The window is not rewritten when a step comes with the next frame: the edges of a cell are formed again, from the words that came, when it is first
 * used there */
static inline double cw_way(const tp3_x1 *x, const tp3_x1_cw *c) { return (double)(int32_t)(x->fr - c->wf) * TP3_S_FRAME; }
static void cw_edges(tp3_x1_cw *c, uint32_t fr)
{
    const double off = (double)(int32_t)(fr - c->wf) * TP3_S_FRAME, s0 = c->s0 - off, s1 = c->s1 - off;
    c->S0m = s0 - TP3_X1_EPS;
    c->S1m = s1 - TP3_X1_EPS;
    c->S1e = s1 + TP3_X1_EPS;
    c->fr = fr;
}
static inline const tp3_x1_cw *cw_at(const tp3_x1 *x, uint64_t k)
{
    tp3_x1_cw *c = (tp3_x1_cw *)&x->cw[k & (TP3_X1_WIN - 1u)];
    if (c->fr != x->fr) cw_edges(c, x->fr);
    return c;
}

void tp3_x1_init(tp3_x1 *x, tp3_x1_steps *st, tp3_x1_cells *ce, tp3_x1_log *lg, tp3_x1_status *ss, uint64_t *w)
{
    memset(x, 0, sizeof *x);
    x->W = w;                           /* X2 r3 s.2.2 [V27-6]: the working buffer is slot pq[0] whether or not X2 runs; x2p stays NULL here */
    x->st = st;
    x->ce = ce;
    x->lg = lg;
    x->ss = ss;
    x->hb_timeout = 1000u;
    x->need_topup = 1;
    x->intake_lead_min = -1;
}

/* keeps the watched stream in step with X2. Called before the intake and again after it, because the intake can promote a new
 * tail sid: nothing of the old tail (steady, draining) is carried over. O(1). */
static void steady_sync(tp3_x1 *x)
{
    tp3_x2 *p = x->x2p;
    if (!p || p->st != TP3_X2_ST_ACTIVE || p->closed || (x->x3_st && *x->x3_st != TP3_X1_X3_PLAY)) {
        x->steady = 0;
        x->steady_sid = 0;
        x->steady_draining = 0;
        return;
    }
    if (x->steady_sid != p->tail_sid) {             /* a new stream, or a takeover cut the queue: wait for steady play again */
        x->steady_sid = p->tail_sid;
        x->steady_from = p->n;
        x->steady = 0;
        x->steady_draining = 0;
    }
    /* latched: X2 can pop the last entry and stay ACTIVE and open (X2 only), so the queue's tail alone does not say it */
    if (p->qt > p->qh && (tp3_x2_slot_of(p, p->qt - 1u)->m.flags & (TP3_X1_F_LAND | TP3_X1_F_ZERO_END))) x->steady_draining = 1;
}

/* X3 holds the play clock on an INTERNAL_STOP (X2 ACTIVE, X3 PLAY) */
static int parked(const tp3_x1 *x)
{
    return x->x3_internal_stop_n && *x->x3_internal_stop_n != 0u;
}

/* may this tick be judged? Call after steady_sync. X2 plays an open stream, X3 (if any) is in PLAY and not parked, and the
 * stream is not draining to its LAND / ZERO_END. O(1). */
static int playing_on(const tp3_x1 *x)
{
    const tp3_x2 *p = x->x2p;
    if (!p || p->st != TP3_X2_ST_ACTIVE || p->closed || (x->x3_st && *x->x3_st != TP3_X1_X3_PLAY)) return 0;
    return !parked(x) && !x->steady_draining;
}

/* called once per tick before the intake, after the tick's playback. Records the intake lead of a steady stream. */
static void lead_sample(tp3_x1 *x)
{
    tp3_x2 *p = x->x2p;
    uint64_t depth;
    steady_sync(x);
    if (!x->steady_sid) return;
    if (parked(x)) {                                /* the 42 ms timer pauses; a stream that was steady stays steady */
        if (p->n != x->steady_from) x->steady_from++;
        return;
    }
    if (!x->steady && (long long)(p->n - x->steady_from) * p->P >= TP3_X1_STEADY_NS) x->steady = 1;
    if (!x->steady || !playing_on(x)) return;
    depth = p->qt - p->qh;                          /* <= TP3_X2_PQ */
    if (x->intake_lead_min < 0 || depth < (uint64_t)x->intake_lead_min) x->intake_lead_min = (int32_t)depth;
}

static inline void stall_inc(uint32_t *c)
{
    if (*c != TP3_U32_MAX) ++*c;
}

/* called once per tick after the intake: at most one stall counter moves, strictly by the reason recorded at the loop's exit
 * (the ring is not read again here), then the full-queue arming. O(1). */
static void stall_count(tp3_x1 *x, int why)
{
    tp3_x2 *p = x->x2p;
    steady_sync(x);
    if (!p) return;
    if (x->steady && why != TP3_X1_WHY_NONE && playing_on(x) && p->qt - p->qh < TP3_X2_HCAP + 1u) {
        if (why == TP3_X1_WHY_UNITS) stall_inc(&x->stall_units);
        else if (why == TP3_X1_WHY_COVER) stall_inc(&x->stall_cover);
        else if (why == TP3_X1_WHY_COMMIT) stall_inc(&x->stall_commit);
        else if (why == TP3_X1_WHY_EMPTY) stall_inc(&x->stall_empty);
    }
    if (p->st == TP3_X2_ST_ACTIVE && !p->closed && x->steady_sid == p->tail_sid && !x->steady_draining &&
        p->qt - p->qh >= TP3_X2_HCAP + 1u)
        x->steady = 1;
}

/* ------------------------------------------------------------------------------------------------ verdict log */
static void log_emit(tp3_x1 *x, uint64_t eseq, uint32_t flags, uint32_t n1, uint32_t n2, int abandoned)
{
    uint64_t p = atomic_load_explicit(&x->lg->lprod, memory_order_relaxed);
    uint64_t c = atomic_load_explicit(&x->lg->lcons, memory_order_acquire);
    volatile uint64_t *r;
    uint64_t ns = 0, wait = 0;
    if (p - c >= TP3_X1_LOG) {                          /* a full log drops and counts, never waits */
        x->log_dropped++;
        return;
    }
    if (x->clock) {                                     /* ns of the ticks in which this entry progressed, plus the part of this tick so far */
        long long dt = x->clock() - x->t0;
        ns = (uint64_t)x->ns_acc + (uint64_t)(dt > 0 ? dt : 0);
        if (ns > 0xFFFFFFFFull) ns = 0xFFFFFFFFull;
    }
    wait = (uint32_t)((uint32_t)x->tick - x->arr[(eseq - 1u) & (TP3_X1_RING - 1u)]);
    if (wait > x->max_wait) x->max_wait = (uint32_t)wait;
    r = (volatile uint64_t *)&x->lg->rec[p % TP3_X1_LOG][0];
    r[0] = eseq;
    r[1] = x->W[2];
    r[2] = x->W[3];
    r[3] = (uint64_t)(x->sgm & 0xFFFFu) | ((uint64_t)(x->pgm & 0xFFFFu) << 16) | ((uint64_t)(x->rtm & 0xFFFFu) << 32);
    r[4] = (uint64_t)flags | (wait << 32);
    r[5] = (uint64_t)x->ops_real | ((uint64_t)x->ops_chg << 32);
    r[6] = x->tick;
    r[7] = (ns & 0xFFFFFFFFull) | ((uint64_t)(x->scells > 0xFFFFu ? 0xFFFFu : x->scells) << 32) |
           ((uint64_t)(x->pcells > 0xFFFFu ? 0xFFFFu : x->pcells) << 48);
#define S16(v) ((uint64_t)((v) > 0xFFFFu ? 0xFFFFu : (v)))
    r[8] = S16(x->sc[0]) | (S16(x->sc[1]) << 16) | (S16(x->sc[2]) << 32) | (S16(x->sc[3]) << 48);
    r[9] = S16(x->pc[0]) | (S16(x->pc[1]) << 16) | (S16(x->pc[2]) << 32) | (S16(x->pc[3]) << 48);
    r[10] = S16(n1) | (S16(n2) << 16) | ((uint64_t)(x->sff & 0xFFFFu) << 32) | ((uint64_t)(x->pff & 0xFFFFu) << 48);
#undef S16
    r[11] = x->gap_sx;
    r[12] = x->gap_send;
    r[13] = x->end_v;
    r[14] = x->end_a;
    (void)abandoned;
    atomic_thread_fence(memory_order_release);
    r[15] = eseq;                                       /* last */
    atomic_store_explicit(&x->lg->lprod, p + 1u, memory_order_release);
}

/* ------------------------------------------------------------------------------------------------ per-entry bookkeeping */
static void entry_reset(tp3_x1 *x)
{
    x->rtm = x->sgm = x->pgm = 0;
    x->ops_real = 0;
    x->ops_chg = 0;
    x->sff = x->pff = 0xFFFEu;
    x->scells = x->pcells = 0;
    x->sc[0] = x->sc[1] = x->sc[2] = x->sc[3] = 0;
    x->pc[0] = x->pc[1] = x->pc[2] = x->pc[3] = 0;
    x->gap_sx = x->gap_send = x->end_v = x->end_a = NANBITS;
    x->n1 = x->n2 = x->flags = x->nw = x->bw_done = x->pi = 0;
    x->head_chain_allocated = 0;
    x->step_chain_advanced = 0;
    x->body_verified = 0;
    x->carry_end = 0;
    x->stop_started = 0;
    x->ns_acc = 0;
    x->sumh = 0.0;                      /* X2 r3 s.3.3 (1): the sum of h starts at 0.0 when the entry starts */
}

static uint32_t ops_of(const tp3_x1_walk *w, int start, int stop_end)
{
    uint32_t mul = 10u * w->n + 3u * w->ins;
    uint32_t add = 6u * w->n + 2u * w->ins + w->band;
    uint32_t div = 3u * w->n + w->jnz + w->ins;
    uint32_t cmp = 11u * w->n + 2u * w->jnz + 2u * w->ins + 4u * w->band + w->bandlast + (start ? 6u : 0u) + (stop_end ? 5u : 0u);
    return mul + add + div + cmp;
}

static void break_chain(tp3_x1 *x, uint64_t sid)
{
    unsigned i;
    for (i = 0; i < 3u; i++)
        if (x->ch[i].valid && x->ch[i].sid == sid) {
            x->ch[i].broken = 1;
            x->ch[i].valid = 0;
        }
}

static void entry_count(tp3_x1 *x)
{
    tp3_x1_cnt *c = &x->cnt;
    c->checked++;
    if (x->rtm == 0 && x->sgm == 0 && x->pgm == 0) c->legal++;
    if (x->rtm) {
        c->refused++;
        if (x->rtm & (TP3_R_CAP_STEP | TP3_R_CAP_STOP)) c->r_cap++;
        if (x->rtm & (TP3_R_TORN | TP3_R_CKSUM)) c->r_torn++;
        if (x->rtm & TP3_R_FORMAT) c->r_format++;
        if (x->rtm & TP3_R_EPOCH) c->r_epoch++;
        if (x->rtm & TP3_R_GAP) c->r_gap++;
        if (x->rtm & TP3_R_STATE) c->r_state++;
        if (x->rtm & TP3_R_ORPHAN) c->r_orphan++;
        if (x->rtm & TP3_R_ABANDON) c->r_abandon++;
        if (x->rtm & TP3_R_CHAINS) c->r_chains++;
    }
    if (x->sgm || x->pgm) c->r_gate++;
}

/* the verdict is final: log it, free the slot (cons), count, and ask for the next top-up */
static void retire_fd(tp3_x1 *x, uint64_t sid);

/* R-6. Emit the first position and the length of one contiguous skipped
 * run. There is one closing sequence word in the existing X1 log. */
static void log_skips(tp3_x1 *x, uint64_t first, uint64_t sid, uint64_t g, unsigned n)
{
    uint64_t p = atomic_load_explicit(&x->lg->lprod, memory_order_relaxed);
    uint64_t c = atomic_load_explicit(&x->lg->lcons, memory_order_acquire);
    if (p - c >= TP3_X1_LOG) {
        x->log_dropped++;
        return;
    }
    volatile uint64_t *w = x->lg->rec[p % TP3_X1_LOG];
    w[0] = first;
    w[1] = sid;
    w[2] = g;
    w[3] = (uint64_t)TP3_R_FLUSHED << 32;
    w[4] = n;
    w[5] = (uint64_t)n * 8u << 32;
    for (unsigned i = 6; i < 15; i++) w[i] = 0;
    atomic_thread_fence(memory_order_release);
    w[15] = first;
    atomic_store_explicit(&x->lg->lprod, p + 1u, memory_order_release);
}

/* Look up the actual released V serial, independently of the untrusted
 * row words. A changed SID or W11 on a mapped serial is still corruption. */
int tp3_x1_mapped(const tp3_x1 *x)
{
    if (!x->judged[A_SID] || x->judged[A_XE] != x->epoch) return -1;
    for (unsigned i = 0; i < 4; ++i)
        if ((x->judged[J_SEALED] & (1u << i)) &&
            x->judged[J_SERIAL+i] == x->idx + 1u) return (int)i;
    return -1;
}

/* one entry of RT's own latch history (written by x4_report in this
 * thread, after this tick's check). 0 = not written or already overwritten. */
static int hist_words(const tp3_x1 *x, uint64_t c, uint64_t *e)
{
    if (!c) return 0;
    const _Atomic uint64_t *h = x->hist->e[c % TP3_X4_HIST];
    for (unsigned k = 0; k < 8u; k++) e[k] = atomic_load_explicit(&h[k], memory_order_relaxed);
    return e[TP3_X4H_SEQ] == c << 1 && e[TP3_X4H_COUNT] == c;
}

/* The newer-latch test of an issued attempt: every latch after the attempt's,
 * in order. 1 = end it, 0 = keep it, -1 = not all examined yet (the caller
 * must not let anything commit this tick). Work: at most KEEP_PER_TICK + 2
 * history entries; the backlog is below TP3_X4_HIST and grows by at most one
 * latch per tick. */
static int newer_ends(tp3_x1 *x, const uint64_t *j, unsigned *left)
{
    const uint64_t c0 = j[A_COUNT];
    if (x->latch == c0) return 0;
    if (!x->hist || x->latch < c0 || x->latch - c0 >= TP3_X4_HIST) return 1;
    if (x->keep_sid != j[A_SID]) {
        uint64_t parent[8];
        if (*left < 2u*TP3_X1_C_KEEP) return -1;
        *left -= 2u*TP3_X1_C_KEEP;
        if (!hist_words(x, c0, x->keep_issued) ||
            !hist_words(x, j[A_PARENT_W4] >> 16, parent)) return 1; /* value in force unknown */
        for (unsigned k = 0; k < 8u; k++) x->keep_prev[k] = x->keep_issued[k];
        x->keep_base = parent[TP3_X4H_NET];
        x->keep_seen = c0;
        x->keep_sid = j[A_SID];
    }
    for (unsigned n = 0; x->keep_seen < x->latch; n++) {
        uint64_t e[8];
        if (n == TP3_X1_KEEP_PER_TICK || *left < TP3_X1_C_KEEP) return -1;
        *left -= TP3_X1_C_KEEP;
        if (!hist_words(x, x->keep_seen + 1u, e) ||
            !tp3_keep_latch(x->keep_issued, x->keep_prev, e, x->keep_base)) return 1;
        for (unsigned k = 0; k < 8u; k++) x->keep_prev[k] = e[k];
        x->keep_seen++;
    }
    return 0;
}

static int poll_attempt(tp3_x1 *x, unsigned *left)
{
    if (!x->disposition) return 1;
    if (*left < 1u) return 0;
    --*left;
    uint64_t seq = atomic_load_explicit(x->disposition->w, memory_order_acquire);
    if (seq != x->judged[0]) {
        uint64_t j[40];
        /* Reserve the snapshot/key work and the epoch/closed-phase
         * checks once per changed disposition. */
        if (*left < 138u) return 0;
        *left -= 138u;
        if (tp3_attempt_read(x->disposition->w, j, 40) != 1) return 0;
        if (!x->epoch_valid || !j[A_XE] || !j[A_SID] || j[A_XE] > x->epoch) return 0;
        if (j[A_PHASE] == J_FLUSHED && (j[J_PIN] != 3 || j[J_DEFERRED])) return 0;
        if (!tp3_attempt_same(j, x->decided)) {
            if (x->decided[A_SID] && !x->decided[D_DRAIN]) return 0;
            if (j[A_PHASE] == J_CLOSED || j[A_PHASE] == J_FLUSHED ||
                j[A_PHASE] == J_RELEASED) return 0;
            memset(x->decided, 0, sizeof x->decided);
            x->attempt_integrity_failure = 0;
            memcpy(x->decided+1, j+1, A_COUNT*sizeof(*j));
        }
        memcpy(x->judged, j, sizeof j);
    }
    uint64_t *d = x->decided;
    const uint64_t *j = x->judged;
    /* new_epoch flushed the RT rings before installing this exclusive
     * upper bound. A checker may first report the key several XEs later. */
    if (j[A_SID] && j[A_XE] < x->attempt_flushed_xe &&
        x->attempt_flushed_xe == x->epoch) {
        if (d[A_PHASE] == D_OPEN) {
            if (*left < 96u) return 0;
            *left -= 96u;
            d[A_PHASE] = D_INVALIDATED;
            d[D_REASON] = 7;
            d[D_TICK] = x->tick;
            d[D_SEAM] = j[A_JOIN];
            if (!tp3_attempt_write(x->decision->w, d, 32)) return 0;
        }
        if (j[A_PHASE] == J_FLUSHED && j[J_DECISION] == d[A_PHASE] &&
            d[D_FINAL_J] != j[0]) {
            if (*left < 48u) return 0;
            *left -= 48u;
            d[D_FINAL_J] = j[0];
            d[D_CONS] = atomic_load_explicit(&x->st->cons, memory_order_relaxed);
            d[D_DRAIN] = 2;
            if (!tp3_attempt_write(x->decision->w, d, 32)) return 0;
        }
        return 1;
    }
    if (!j[A_SID] || j[A_XE] != x->epoch || d[D_DRAIN]) return 1;
    unsigned stop = j[J_REFUSE] ? 6u : x->attempt_stop_cause;
    int lost = 0, newer = 0;
    if (d[A_PHASE] == D_OPEN && !stop && j[A_PHASE] == J_TRACKING) {
        lost = (!x->command_valid && !x->moving_zero_valid) || !x->x2p->takeover_ok ||
            x->x2p->takeover_next >= j[A_JOIN];
        if (!lost) newer = newer_ends(x, j, left);
        if (newer < 0) return 0;    /* attempt_ready = 0: no commit of this attempt this tick */
    }
    if (d[A_PHASE] == D_OPEN && (stop || j[A_PHASE] == J_CANCEL ||
        (j[A_PHASE] == J_TRACKING && (newer || lost)))) {
        if (*left < 96u) return 0;
        *left -= 96u;
        d[A_PHASE] = stop ? D_STOPPED : D_CANCELLED;
        d[D_REASON] = stop ? stop : j[A_PHASE] == J_CANCEL ? j[J_REASON] : 2;
        d[D_TICK] = x->tick;
        d[D_SEAM] = j[A_JOIN];
        d[D_TAIL] = x->x2p->tail_sid;
        d[D_RESULT_REV] = x->x2p->queue_revision;
        if (x->x2p->proposal.sid == j[A_SID]) tp3_x2_cancel_proposal(x->x2p);
        retire_fd(x, j[A_SID]);
        if (!tp3_attempt_write(x->decision->w, d, 32)) return 0;
    }
    if (!x->attempt_integrity_failure && j[A_PHASE] == J_CLOSED && j[J_DECISION] == d[A_PHASE] &&
        d[D_RETIRED] == j[J_SEALED] && !j[J_DEFERRED]) {
        if (*left < 48u) return 0;
        *left -= 48u;
        d[D_FINAL_J] = j[0];
        d[D_CONS] = atomic_load_explicit(&x->st->cons, memory_order_relaxed);
        d[D_DRAIN] = 1;
        if (!tp3_attempt_write(x->decision->w, d, 32)) return 0;
    }
    return 1;
}

static void finish_verdict(tp3_x1 *x)
{
    uint32_t pn1 = x->n1, pn2 = x->n2;
    if (x->body_verified && !(x->flags & TP3_X1_F_HEAD) && pn1 + pn2 > x->n1n2_hw) x->n1n2_hw = pn1 + pn2;
    if (x->carry_end) {
        tp3_x1_chain *c = &x->ch[x->cidx];
        if (c->valid && c->sid == x->W[2] && c->seq == x->W[4]) {
            c->x = x->ex; c->v = x->ev; c->a = x->ea; c->k = x->ek;
        }
    }
    if (x->rtm) {
        if (!(x->flags & TP3_X1_F_HEAD) || x->head_chain_allocated)
            break_chain(x, x->W[2]);
        if (x->rtm & TP3_R_WIN_EDGE) {
            x->win_edge++;
            x->cnt.win_edge++;
        }
    }
    log_emit(x, x->idx + 1u, x->flags, pn1, pn2, 0);
    entry_count(x);
    x->completed++;
    atomic_store_explicit(&x->st->cons, x->idx + 1u, memory_order_release);
    x->need_topup = 1;
    x->ph = TP3_X1_IDLE;
    if (x->x2p) {
        int own_head = (x->flags & TP3_X1_F_HEAD) && x->head_chain_allocated;
        uint64_t sid = x->W[2];
        int ordinal = tp3_x1_mapped(x);
        int rc = tp3_x2_commit(x->x2p, x);
        x->x2p->check_parent.verified = 0;
        if (rc && own_head) tp3_x1_chain_release(x, sid);
        if (x->scout_enabled && ((x->flags & TP3_X1_F_FIRST) ||
            ((x->flags & TP3_X1_F_HEAD) && (rc || x->rtm || x->sgm || x->pgm)))) retire_fd(x, sid);
        if (ordinal >= 0) {
            if (rc & (TP3_X2_R_ILLEGAL | TP3_X2_R_STEPLEN | TP3_X2_R_FORMAT)) {
                x->attempt_integrity_failure = 1;
                if (x->decided[A_PHASE] == D_OPEN) {
                    x->decided[A_PHASE] = D_STOPPED;
                    x->decided[D_REASON] = 6;
                    x->decided[D_TICK] = x->tick;
                }
            }
            x->decided[D_RETIRED] |= 1u << ordinal;
            tp3_attempt_write(x->decision->w, x->decided, 32);
        }
    }   /* X2 may re-aim W. All release and retirement decisions above use the captured sid. */
}

static void entry_done(tp3_x1 *x)
{
    if (x->scout_enabled && x->x2p) {
        x->x2p->check_parent.cursor = 0;
        x->x2p->check_parent.verified = 0;
        x->ph = TP3_X1_COMMIT;
    } else {
        finish_verdict(x);
    }
}

static void refuse(tp3_x1 *x, uint32_t bit)
{
    x->rtm = bit;
    entry_done(x);
}

/* ------------------------------------------------------------------------------------------------ cell side (s.2.5, s.3.7) */
static int cell_waiting(const tp3_x1 *x)
{
    return x->cbroken || atomic_load_explicit(&x->ce->cprod, memory_order_acquire) != x->ccons;
}

/* one CELL unit: copy the waiting cell, verify the copy, validate, compute the six constants; 1 = loaded, 0 = refused whole */
static int load_cell(tp3_x1 *x)
{
    const uint64_t *src = &x->ce->cell[x->ccons % TP3_X1_CELLS][0];
    uint64_t c[8], h = TP3_X1_FNV0;
    double s0, s1, V, A, J;
    unsigned i;
    int ok, follows;
    tp3_x1_cw *w;
    for (i = 0; i < 8u; i++) c[i] = ldw(&src[i]);
    atomic_thread_fence(memory_order_acquire);
    ok = (c[0] == x->ccons + 1u) && (ldw(&src[0]) == c[0]) && (ldw(&src[7]) == c[7]);
    for (i = 0; i < 7u; i++) h = tp3_x1_hash_word(h, c[i]);
    ok = ok && (h == c[7]) && (c[1] == x->epoch);
    s0 = bitsd(c[2]);
    s1 = bitsd(c[3]);
    V = bitsd(c[4]);
    A = bitsd(c[5]);
    J = bitsd(c[6]); follows = x->cells_total == 0 ? 1 : tp3_s_follows(x->last_s1, s0);
    ok = ok && tp3_isfinite(s0) && tp3_isfinite(s1) && tp3_isfinite(V) && tp3_isfinite(A) && tp3_isfinite(J) &&
         fabs(s0) <= TP3_S_MAX && fabs(s1) <= TP3_S_MAX && s1 > s0 && follows != 0 &&
         V >= 0.0 && A > 0.0 && J > 0.0 && V <= TP3_V_MAX && A >= TP3_A_MIN && A <= TP3_A_MAX && J >= TP3_J_MIN && J <= TP3_J_MAX;
    if (!ok) {
        x->cbroken = 1;                                 /* refused whole: RT pops nothing more in this epoch */
        x->cells_refused++;
        x->cnt.cell_refused++;
        return 0;
    }
    w = &x->cw[x->top & (TP3_X1_WIN - 1u)];
    w->s0 = s0; w->s1 = s1; w->V = V; w->A = A; w->J = J;
    w->Vt = V * (1.0 + TP3_X1_TOL);
    w->At = A * (1.0 + TP3_X1_TOL);
    w->Jt = J * (1.0 + TP3_X1_TOL);
    if (follows == 2) x->wfr++;
    w->wf = x->wfr;
    cw_edges(w, x->wfr);
    x->top++;
    x->ccons++;
    x->cells_total++;
    x->last_s1 = s1;
    x->cells_loaded++;
    if (x->top - x->base > x->win_max_case) x->win_max_case = x->top - x->base;
    if (x->top - x->base > x->win_max) {
        x->win_max = (uint32_t)(x->top - x->base);
        x->cnt.win_max = x->win_max;
    }
    return 1;
}

static inline void publish_cells(tp3_x1 *x, uint64_t *published)
{
    if (*published != x->ccons) {
        atomic_store_explicit(&x->ce->ccons, x->ccons, memory_order_release);
        *published = x->ccons;
    }
}

/* the table of a section realtime plays itself (a thread). No step of it ever comes, and the intake loads rows only between steps: they are loaded here, at rest, at most four a cycle, checked as always (load_cell).
 * 1 = a row was refused: this section cannot be played */
int tp3_x1_own_cells(tp3_x1 *x)
{
    uint64_t published = x->ccons;
    unsigned n = 0u;
    while (n < 4u && x->ph == TP3_X1_IDLE && !x->cbroken && cell_waiting(x) && x->top - x->base < TP3_X1_WIN) {     /* BOUND: 4 */
        n += load_cell(x) ? 1u : 4u;
    }
    publish_cells(x, &published);
    return x->cbroken;
}

/* the lowest cursor number any live, unbroken chain holds; 0 = no such chain (nothing may be retired) */
static int cursor_floor(const tp3_x1 *x, uint64_t *fl)
{
    unsigned i;
    int have = 0;
    for (i = 0; i < 3u; i++) {
        if (x->ch[i].valid && !x->ch[i].broken) {
            if (!have || x->ch[i].k < *fl) *fl = x->ch[i].k;
            have = 1;
        }
    }
    return have;
}

/* one RETIRE unit: examine <= 4 cells from base, drop each whose number is below the cursor floor; returns the number dropped */
static unsigned retire(tp3_x1 *x)
{
    uint64_t fl = 0;
    unsigned n = 0, d = 0;
    if (!cursor_floor(x, &fl)) return 0;
    while (n < 4u && x->base < x->top && x->base < fl) {
        x->base++;
        d++;
        n++;
    }
    x->cells_retired += d;
    return d;
}

/* ------------------------------------------------------------------------------------------------ the walk (s.3.2) */
static inline void gflag(tp3_x1_walk *w, uint32_t bit, uint32_t idx)
{
    w->mask |= bit;
    if (w->ff == 0xFFFEu) w->ff = idx & 0xFFFFu;
}

static void walk_start(tp3_x1_walk *w, double x0, double v0, double a0, uint64_t k)
{
    memset(w, 0, sizeof *w);
    w->x = x0;
    w->v = v0;
    w->a = a0;
    w->k = w->k0 = k;
    w->ff = 0xFFFEu;
}

static void walk_gates(const tp3_x1 *x, tp3_x1_walk *w)       /* the four start gates, 6 operations. x->axes: V and A of the cell do not count, both values are finite numbers */
{
    const tp3_x1_cw *c = cw_at(x, w->k);
    if (!(x->axes ? tp3_isfinite(w->v) : w->v <= c->Vt)) gflag(w, TP3_G_ST_V, 0xFFFFu);
    if (!(x->axes ? tp3_isfinite(w->a) : fabs(w->a) <= c->At)) gflag(w, TP3_G_ST_A, 0xFFFFu);
    if (!(w->v >= TP3_X1_VNEG)) gflag(w, TP3_G_ST_N, 0xFFFFu);
    if (!(c->S0m <= w->x && w->x <= c->S1e)) gflag(w, TP3_G_ST_CUR, 0xFFFFu);
}

/* one piece; returns 1 if the window edge was reached while a cell waits (the walk of the entry ends).
 * nolim = 1 (every piece of a publication with the mark TP3_X1_AXES; else a STOP piece with x1_rewalk = 0, TP3_X1_SKIP_STOP) skips ONLY the compares against the cell's J / A / V limits (the piece's jerk, end
 * speed and end acceleration, the upper interior speed, the next cell's V / A at a boundary); a finite jerk and a finite evaluated state replace them. The positive finite
 * duration, the nonnegative speed (end and interior), the geometry, the cursor and the pending window edge are the same code in both modes. */
static int walk_piece(const tp3_x1 *x, tp3_x1_walk *w, double j, double h, int nolim)
{
    const tp3_x1_cw *c = cw_at(x, w->k);
    double x2, v2, a2;
    uint32_t n = w->n;
    if (!(h > 0.0 && tp3_isfinite(h))) gflag(w, TP3_G_GH, n);
    if (nolim) { if (!tp3_isfinite(j)) gflag(w, TP3_G_GJ, n); }
    else if (!(fabs(j) <= c->Jt)) gflag(w, TP3_G_GJ, n);
    tp3_piece_eval(w->x, w->v, w->a, j, h, &x2, &v2, &a2);
    if (nolim) {
        if (!(tp3_isfinite(x2) && tp3_isfinite(v2) && tp3_isfinite(a2))) gflag(w, TP3_G_GV, n);
    } else {
        if (!(v2 <= c->Vt)) gflag(w, TP3_G_GV, n);
        if (!(fabs(a2) <= c->At)) gflag(w, TP3_G_GA, n);
    }
    if (j != 0.0) {
        w->jnz++;
        if (((w->a < 0.0 && j > 0.0) || (w->a > 0.0 && j < 0.0)) &&
            tp3_isfinite(w->a) && tp3_isfinite(j)) {
            double ts = -w->a / j;
            if (0.0 < ts && ts < h) {
                double vp = tp3_piece_vpeak(w->v, w->a, j, ts);
                w->ins++;
                if (!nolim && !(vp <= c->Vt)) gflag(w, TP3_G_GP, n);
                if (!(vp >= TP3_X1_VNEG)) gflag(w, TP3_G_GP, n);
            }
        }
    }
    if (!(v2 >= TP3_X1_VNEG)) gflag(w, TP3_G_GN, n);
    if (!(x2 <= c->S1e)) gflag(w, TP3_G_GE, n);
    if (x2 >= c->S1m) {
        if (w->k + 1u < x->top) {                        /* closed cells: the end state must meet the next cell */
            const tp3_x1_cw *c1 = cw_at(x, w->k + 1u);
            w->band++;
            if (!nolim) {
                if (!(v2 <= c1->Vt)) gflag(w, TP3_G_GB, n);
                if (!(fabs(a2) <= c1->At)) gflag(w, TP3_G_GB, n);
            }
            w->k++;
        } else if (x->waiting) {                         /* the window edge, not the table end */
            w->n = n + 1u;
            w->edge = 1;
            return 1;
        } else {
            w->bandlast++;                               /* the true table end */
        }
    }
    w->x = x2;
    w->v = v2;
    w->a = a2;
    w->n = n + 1u;
    return 0;
}

/* the stop's end gates; stores the end values of the record */
static void walk_end(const tp3_x1 *x, tp3_x1_walk *w, int land, double s_x, uint64_t *gsx, uint64_t *gse, uint64_t *ev, uint64_t *ea)
{
    const tp3_x1_cw *c = cw_at(x, x->top - 1u);   /* the newest cell: the table end once the cell ring is empty */
    *gsx = NANBITS;
    if (!(fabs(w->v) <= TP3_X1_REST_V)) gflag(w, TP3_G_END_V, w->n);
    if (!(fabs(w->a) <= TP3_X1_REST_A)) gflag(w, TP3_G_END_A, w->n);
    if (!(w->x <= c->S1e)) gflag(w, TP3_G_END_S, w->n);
    if (land) {
        const double p = fmax(1.0, fabs(s_x));  /* END_L; max(1e-9 mm, 532 x ulp(max(1 mm, |s_end|))), the same bound as tp3chk.c walk_end and tp3_x3.c complete; NaN fails */
        if (!(fabs(w->x - s_x) <= fmax(1e-9, 532.0 * (nextafter(p, INFINITY) - p)))) gflag(w, TP3_G_END_L, w->n);
        *gsx = dbits(w->x - s_x);
    }
    *gse = dbits(w->x - (c->s1 - cw_way(x, c)));
    *ev = dbits(fabs(w->v));
    *ea = dbits(fabs(w->a));
}

/* the step walk is complete: record it, carry E and the cursor */
static void step_done(tp3_x1 *x, int first)
{
    const tp3_x1_walk *w = &x->wk;
    x->sgm = w->mask & 0xFFFFu;
    x->sc[0] = w->jnz; x->sc[1] = w->ins; x->sc[2] = w->band; x->sc[3] = w->bandlast;
    x->sff = w->ff;
    x->scells = (uint32_t)(w->k - w->k0 + 1u);
    x->ops_real += ops_of(w, first, 0);
    x->ex = w->x; x->ev = w->v; x->ea = w->a; x->ek = w->k;
}

/* ------------------------------------------------------------------------------------------------ G2: chain, continuity, locate */
static tp3_x1_chain *chain_of(tp3_x1 *x, uint64_t sid)
{
    unsigned i;
    for (i = 0; i < 3u; i++)
        if (x->ch[i].valid && x->ch[i].sid == sid) return &x->ch[i];
    return 0;
}

/* returns 0 = go on, else the RT mask bit of the refusal */
static uint32_t g2(tp3_x1 *x)
{
    uint64_t sid = x->W[2], gidx = x->W[3];
    double dx = bitsd(x->W[7]), dv = bitsd(x->W[8]), da = bitsd(x->W[9]);
    tp3_x1_chain *c = chain_of(x, sid);
    if (x->W[5] & TP3_X1_F_OPEN) {                      /* the frame of its numbers: that of the last step, or the next one: then the chains go with it */
        const uint32_t next = (TP3_X1_FRAME(x->W[5]) - x->fr) & 63u;
        if (next > 1u) return TP3_R_FORMAT;
        if (next) {
            for (unsigned n = 0; n < 3u; n++) x->ch[n].x -= TP3_S_FRAME;
            x->fr++;
        }
    }
    if (x->flags & TP3_X1_F_HEAD) {
        unsigned i;
        if (!(sid > x->last_sid)) return TP3_R_GAP;
        c = 0;
        /* The existing proposal is not released until the new HEAD has
         * completed all X1 and X2 gates. Allow precisely one scratch chain
         * in that case; legacy consumers keep their two-chain limit. */
        unsigned nch = (x->x2p && x->x2p->proposal.sid &&
            x->W[TP3_X1_W_JOB] && sid > x->x2p->proposal.sid) ? 3u : 2u;
        for (i = 0; i < nch; i++) {
            if (!x->ch[i].valid) { c = &x->ch[i]; x->cidx = i; break; }
        }
        if (!c) return TP3_R_CHAINS;
        x->head_chain_allocated = 1;
        c->valid = 1;
        c->broken = 0;
        c->sid = sid;
        c->seq = x->W[4];
        c->last_gidx = gidx;
        c->x = dx; c->v = dv; c->a = da;
        c->k = 0;
        c->axes = (x->W[TP3_X1_PRECOPY + TP3_X1_PR_PSER] & TP3_X1_AXES) != 0u;
        x->last_sid = sid;
        if (!(tp3_isfinite(dx) && tp3_isfinite(dv) && tp3_isfinite(da))) return TP3_R_STATE;
        if (x->top == x->base) return TP3_R_NOTABLE;
        {   /* locate: the lowest live cell whose S1e >= x (ties to the lower cell); <= TP3_X1_LOCATE_IT = 12 iterations for top - base <= 2048 (11 and 1024 in v12, 9 and 256 up to v11) */
            uint64_t lo = x->base, hi = x->top, mid;
            unsigned it;
            for (it = 0; it < TP3_X1_LOCATE_IT && lo < hi; it++) {
                mid = (lo + hi) / 2u;
                if (cw_at(x, mid)->S1e >= dx) hi = mid; else lo = mid + 1u;
            }
            c->k = lo < x->top ? lo : x->top - 1u;
            /* a head at rest on the end of a row whose next row begins at that very word (a planned stop inside the job) goes on in that next row */
            if (dv == 0.0 && da == 0.0 && c->k + 1u < x->top) {
                const tp3_x1_cw *const w0 = cw_at(x, c->k), *const w1 = cw_at(x, c->k + 1u);
                if (dx >= w0->S1m && tp3_s_follows(w0->s1, w1->s0)) c->k++;
            }
        }
    } else {
        if (!c || c->broken) return TP3_R_ORPHAN;
        if (gidx != c->last_gidx + 1u) return TP3_R_GAP;
        if (!(fabs(dx - c->x) <= 1e-9) || !(fabs(dv - c->v) <= 1e-6) || !(fabs(da - c->a) <= 1e-3)) return TP3_R_STATE;
        c->last_gidx = gidx;
        x->step_chain_advanced = 1;
        x->cidx = (unsigned)(c - &x->ch[0]);
    }
    if (!(x->base <= c->k && c->k < x->top)) return TP3_R_NOTABLE;
    x->axes = c->axes;
    if (c->axes) x->axes_on = 1;
    return 0;
}

/* ------------------------------------------------------------------------------------------------ epoch flush */
/* the real program epoch E of an epoch argument. With X3 the argument is xe = E << 32 | gen (tp3_x3.c:79 a new E with gen 0, :1754 a resume's generation bump in the
 * same E), so E = xe >> 32, as the judge word reads it (1461); without X3 (X1 / X2 stages, tp3mod.c:530, the harnesses) the argument is E itself. Two loads, no division. */
static inline uint64_t real_e(const tp3_x1 *x, uint64_t epoch)
{
    return (x->x2p && x->x2p->x3p) ? epoch >> 32 : epoch;
}

void tp3_x1_new_epoch(tp3_x1 *x, uint64_t epoch)
{
    uint64_t prod, cons;
    x->command_valid = x->moving_zero_valid = 0;
    if (x->ph >= TP3_X1_H) {                            /* an entry in flight: abandoned, logged (s.2.4) */
        uint32_t f = x->flags, a1 = x->n1, a2 = x->n2;
        if (x->ph == TP3_X1_H) {
            x->W[2] = 0; x->W[3] = 0;
            f = 0; a1 = 0; a2 = 0;
        }
        x->rtm = TP3_R_ABANDON;
        x->sgm = x->pgm = 0;
        x->ops_real = x->ops_chg = 0;
        x->sff = x->pff = 0xFFFEu;
        x->scells = x->pcells = 0;
        x->sc[0] = x->sc[1] = x->sc[2] = x->sc[3] = 0;
        x->pc[0] = x->pc[1] = x->pc[2] = x->pc[3] = 0;
        x->gap_sx = x->gap_send = x->end_v = x->end_a = NANBITS;
        log_emit(x, x->idx + 1u, f, a1, a2, 1);
        entry_count(x);
        x->completed++;
    }
    uint64_t cp = atomic_load_explicit(&x->ce->cprod, memory_order_acquire);
    prod = atomic_load_explicit(&x->st->prod, memory_order_acquire);
    cons = atomic_load_explicit(&x->st->cons, memory_order_relaxed);
    x->flushed += prod - cons;
    atomic_store_explicit(&x->st->cons, prod, memory_order_release);
    atomic_store_explicit(&x->ce->ccons, cp, memory_order_release);
    x->ccons = cp;
    x->cbroken = 0;
    x->cells_total = 0;
    x->last_s1 = 0.0; x->wfr = x->fr = 0u;
    x->base = x->top = 0;
    x->win_max_case = 0;
    memset(x->ch, 0, sizeof x->ch);
    x->axes_on = 0;
    x->last_sid = 0;
    x->need_topup = 1;
    x->ph = TP3_X1_IDLE;
    x->seen = prod;
    x->disposition_vprod = prod;
    x->scout = x->scout_prod = prod; /* actual RT flush establishes this epoch’s empty origin */
    x->scout_xe = 0;
    for (unsigned i = 0; i < 4u; i++) x->fd[i].sid = 0;
    if (!x->epoch_valid || real_e(x, epoch) != real_e(x, x->epoch)) {   /* a NEW real epoch E (never a generation bump of the same E) ends the rewind latch and the stale */
        x->hb_rw = 0;                                                   /* episode; hb_last, hb_seen, hb_age (no fresh timeout grace without a forward beat) and every counter are kept */
        x->hb_stale = 0;
    }
    x->attempt_flushed_xe = epoch;
    x->epoch = epoch;
    x->epoch_valid = 1;
    if (x->x2p) tp3_x2_new_epoch(x->x2p);   /* X2 r3 s.3.7 [V27-2]: LAST statement, after the ABANDON log_emit above (which reads W[2], W[3]) */
}

/* releases the chain slot of the ended stream sid, called when X3 enters REST, so that a planned END followed by a resume WITHOUT a flush
 * does not refuse the third stream CHAINS (X0 s.3.6). The flush of R2 clears both slots anyway (tp3_x1_new_epoch: memset(x->ch)); in the X3 stages every resume flushes,
 * so the release is specified, not exercised. last_sid is kept: a released sid can never be used again (GAP rule). */
void tp3_x1_chain_release(tp3_x1 *x, uint64_t sid)
{
    unsigned i;
    for (i = 0; i < 3u; i++)
        if (x->ch[i].valid && x->ch[i].sid == sid) {
            /* G2 initializes every field on allocation. G1 also looks at
             * broken on invalid slots, so clear both validity bits. */
            x->ch[i].valid = 0;
            x->ch[i].broken = 0;
        }
}

/* the stop walk reached the window edge while a cell waits: refuse whole (the stop record keeps what was walked) */
static void stop_edge(tp3_x1 *x)
{
    x->pgm = x->wk.mask & 0xFFFFu;
    x->pc[0] = x->wk.jnz; x->pc[1] = x->wk.ins; x->pc[2] = x->wk.band; x->pc[3] = x->wk.bandlast;
    x->pff = x->wk.ff;
    x->pcells = (uint32_t)(x->wk.k - x->wk.k0 + 1u);
    x->ops_real += ops_of(&x->wk, 1, 1);
    refuse(x, TP3_R_WIN_EDGE);
}

/* (X3Ki): the tail of stop_complete, the two statements moved here unchanged: the chain-state stores and the verdict. Called at once, or by the COVER phase when the wait is over. */
static void stop_finish(tp3_x1 *x)
{
    if ((x->flags & TP3_X1_F_INTERNAL_STOP) && x->rtm == 0u && x->sgm == 0u && x->pgm == 0u) {
        double s = bitsd(x->W[10]);
        if (!x->x2p || !tp3_x2_internal_stop(x->x2p, s)) {
            refuse(x, TP3_R_STATE);
            return;
        }
        x->ex = s;
        x->ev = x->ea = 0.0;
    }
    x->carry_end = 1;
    entry_done(x);
}

/* the stop walk is complete: end gates, record, carry the step's E (the stop never changes E), verdict */
static void stop_complete(tp3_x1 *x)
{
    int internal_stop = (x->flags & TP3_X1_F_INTERNAL_STOP) != 0u;
    double s = bitsd(x->W[10]);
    walk_end(x, &x->wk, (x->flags & TP3_X1_F_LAND) != 0u || internal_stop, s, &x->gap_sx, &x->gap_send, &x->end_v, &x->end_a);
    if ((x->flags & TP3_X1_F_ZERO_END) && (!x->W[TP3_X1_W_JOB] || !x->W[TP3_X1_W_PUB] || dbits(x->ev) || dbits(x->ea))) {
        refuse(x, TP3_R_STATE);
        return;
    }
    if (internal_stop && !(fabs(x->ev) <= TP3_X1_INTERNAL_REST && fabs(x->ea) <= TP3_X1_INTERNAL_REST &&
                           x->ek >= x->base && x->ek < x->top && x->cw[x->ek & (TP3_X1_WIN - 1u)].s0 - cw_way(x, &x->cw[x->ek & (TP3_X1_WIN - 1u)]) == s)) {
        refuse(x, TP3_R_STATE);
        return;
    }
    x->pgm = x->wk.mask & 0xFFFFu;
    x->pc[0] = x->wk.jnz; x->pc[1] = x->wk.ins; x->pc[2] = x->wk.band; x->pc[3] = x->wk.bandlast;
    x->pff = x->wk.ff;
    x->pcells = (uint32_t)(x->wk.k - x->wk.k0 + 1u);
    x->ops_real += ops_of(&x->wk, 1, 1);
    /*  (r3 s.3.3, O-X72-2): the verdict above is formed ONCE; then the GUARD: a legal STEP entry waits here while its stored stop would end beyond the bound (tp3_x3_cover_wait: 0 unless X3 drives and X2 is
     * ACTIVE, so with x3_drive = 0 the phase is never entered). An entry with a non-zero verdict never waits (it goes to X2's gate 2 and is refused); the HEAD is exempt. The COVER case of the tick retries only the
     * wait and stop_finish: walk_end and ops_real are never repeated, so the verdict of a waiting entry cannot change. */
    if (x->x2p && !(x->flags & TP3_X1_F_HEAD) && x->rtm == 0u && x->sgm == 0u && x->pgm == 0u && tp3_x2_cover_wait(x->x2p, x->ex, x->wk.x)) {
        x->ph = TP3_X1_COVER;
        return;
    }
    stop_finish(x);
}

/* ------------------------------------------------------------------------------------------------ the tick */
static void status_out(tp3_x1 *x, uint64_t e_inflight)
{
    tp3_x1_status *s = x->ss;
    uint64_t xs;
    atomic_store_explicit(&s->w[0], x->tick, memory_order_relaxed);
    atomic_store_explicit(&s->w[1], x->completed, memory_order_relaxed);
    atomic_store_explicit(&s->w[2], e_inflight, memory_order_relaxed);
    atomic_store_explicit(&s->w[3], (uint64_t)x->ph, memory_order_relaxed);
    atomic_store_explicit(&s->w[4], x->last_tick_chg, memory_order_relaxed);
    atomic_store_explicit(&s->w[5], x->max_tick_chg, memory_order_relaxed);
    atomic_store_explicit(&s->w[6], x->max_wait, memory_order_relaxed);
    atomic_store_explicit(&s->w[7], x->log_dropped, memory_order_relaxed);
    atomic_store_explicit(&s->w[8], x->cells_loaded, memory_order_relaxed);
    atomic_store_explicit(&s->w[9], x->cells_refused, memory_order_relaxed);
    atomic_store_explicit(&s->w[10], x->cells_retired, memory_order_relaxed);
    atomic_store_explicit(&s->w[11], x->win_max, memory_order_relaxed);
    atomic_store_explicit(&s->w[12], x->win_edge, memory_order_relaxed);
    atomic_store_explicit(&s->w[13], (x->hb_stale_events & 0xFFFFFFFFull) | ((uint64_t)x->hb_age_max << 32), memory_order_relaxed);
    atomic_store_explicit(&s->w[14], (x->nlook_max & 0xFFFFFFFFull) | ((uint64_t)x->hb_stale_ticks << 32), memory_order_relaxed);
    xs = dbits(x->xs_max);
    atomic_store_explicit(&s->w[15], xs, memory_order_relaxed);
}

static tp3_x4_header read_header(const tp3_x1 *x, uint64_t pos)
{
    const uint64_t *w = x->st->slot[pos % TP3_X1_RING].w;
    tp3_x4_header h;
    h.first = ldw(w);
    atomic_thread_fence(memory_order_acquire);
    h.epoch = ldw(w + 1);
    h.sid = ldw(w + 2);
    h.g = ldw(w + 3);
    h.seq = ldw(w + 4);
    h.flags = (uint32_t)ldw(w + 5);
    h.last = ldw(w + 12);
    return h;
}

static int header_key(const tp3_x1 *x, const tp3_x4_header *h, uint64_t pos)
{
    return pos != ~0ull && h->epoch == x->epoch &&
           h->first == pos + 1u && h->last == h->first;
}

static void scout_head(tp3_x1 *x, const tp3_x4_header *h, uint32_t *left)
{
    tp3_x2 *p = x->x2p;
    tp3_x4_fd *free_fd = 0;
    unsigned i;
    if ((x->decided[A_PHASE] == D_CANCELLED || x->decided[A_PHASE] == D_STOPPED) &&
        x->decided[A_XE] == h->epoch &&
        x->decided[A_SID] == h->sid && x->decided[A_W4] == h->seq) return;
    if (!p || !p->takeover_ok || h->sid <= x->last_sid ||
        h->g <= p->takeover_next || (p->proposal.sid && h->seq <= p->proposal.w4)) return;
    if (p->qh != p->qt && h->seq <= tp3_x2_slot_of(p, p->qh)->W[4]) return;
    for (i = 0; i < sizeof x->ch / sizeof x->ch[0]; i++)
        if (x->ch[i].valid && h->seq <= x->ch[i].seq) return;
    for (i = 0; i < 4u; i++) {
        if (x->fd[i].sid && h->seq <= x->fd[i].seq) return;
        if (!x->fd[i].sid) free_fd = &x->fd[i];
    }
    if (free_fd) {
        *free_fd = (tp3_x4_fd){ h->sid, h->seq, h->g, h->first };
        x->fd_clear = 0;
        *left -= 5u;
    } else {
        x->fd_overflow++;
        *left -= 1u;
    }
}

/* returns TP3_X1_WHY_UNITS when the unit budget ended the scout short of prod, else TP3_X1_WHY_NONE (prod reached, per-tick cap) */
static int scout_headers(tp3_x1 *x, uint64_t prod, uint32_t *left)
{
    unsigned n;
    int why = TP3_X1_WHY_NONE;
    x->scout_xe = 0;
    x->scout_start = x->scout;
    x->scout_head_mask = 0u;
    if (prod < x->scout || prod - x->scout > TP3_X1_RING) return why;
    x->scout_prod = prod;
    for (n = 0; n < TP3_X4_SCOUT_MAX && x->scout < prod; n++) {
        if (*left < 8u) { why = TP3_X1_WHY_UNITS; break; }
        /* Reserve the eight header operations and at most one four-op
         * comparison group for each live player/proposal/chain/descriptor. */
        const unsigned comparisons = 2u + sizeof x->ch / sizeof x->ch[0] + 4u;
        if (*left < 8u + 4u * comparisons) { why = TP3_X1_WHY_UNITS; break; }
        tp3_x4_header h = read_header(x, x->scout);
        *left -= 8u;
        if (header_key(x, &h, x->scout) && (h.flags & TP3_X1_F_HEAD)) {
            /* The cursor and mask acknowledge only a completed header.
             * The eight reads above are paid even if this HEAD must retry. */
            if (x->x2p->takeover_ok && *left < 4u * comparisons + 5u) { why = TP3_X1_WHY_UNITS; break; }
            x->scout_heads++;
            x->scout_head_mask |= 1u << n;
            if (x->x2p->takeover_ok) {
                *left -= 4u * comparisons;
                scout_head(x, &h, left);
            }
        }
        x->scout++;
    }
    x->scout_xe = x->epoch;
    return why;
}

static void retire_fd(tp3_x1 *x, uint64_t sid)
{
    unsigned i;
    for (i = 0; i < 4u; i++) if (x->fd[i].sid == sid) x->fd[i].sid = 0;
}

static int flush_match(const tp3_x1 *x, const tp3_x4_header *h)
{
    unsigned i;
    for (i = 0; i < 4u; i++) {
        const tp3_x4_fd *f = &x->fd[i];
        if (f->sid && f->sid != h->sid && h->seq < f->seq &&
            (h->g > f->join || (h->g == f->join && (h->flags & TP3_X1_F_HEAD)))) return 1;
    }
    return 0;
}

long long tp3_x1_diag_tick_ns, tp3_x1_diag_commit_ns;      /* compiled in every build (diagnostic-only pins tp3mod.x1-ns / tp3mod.commit-ns) */
uint32_t tp3_x1_diag_commit_n;

static void x1_tick_body(tp3_x1 *x, uint64_t epoch, uint32_t budget, double ex_x_s, int ex_nlook);

void tp3_x1_tick(tp3_x1 *x, uint64_t epoch, uint32_t budget, double ex_x_s, int ex_nlook)
{
    long long d0 = x->clock ? x->clock() : 0;
    x1_tick_body(x, epoch, budget, ex_x_s, ex_nlook);
    if (x->clock) tp3_x1_diag_tick_ns += x->clock() - d0;
}

static void x1_tick_body(tp3_x1 *x, uint64_t epoch, uint32_t budget, double ex_x_s, int ex_nlook)
{
    uint32_t left, it, done = 0, c;
    const uint32_t step_max = x->max_adopt_per_tick ? x->max_adopt_per_tick : TP3_X1_STEP_ADOPT_PER_TICK;
    long long t0 = 0;
    uint64_t prod;
    if (x->clock) t0 = x->clock();
    x->t0 = t0;
    x->tick++;
    if (!x->epoch_valid || epoch != x->epoch) tp3_x1_new_epoch(x, epoch);   /* normally already done by the module's own hook */
    uint64_t published = x->ccons;
    /* governor idle assertion: maxima of ex->nlook and |ex->x.s| (both expected 0) */
    lead_sample(x);                     /* playback of this tick is done, its intake is not */
    int why = TP3_X1_WHY_UNITS;         /* the stall reason; budget exits keep this value, every other exit sets its own */
    if (ex_nlook > 0 && (uint64_t)ex_nlook > x->nlook_max) x->nlook_max = (uint64_t)ex_nlook;
    if (tp3_isfinite(ex_x_s) && fabs(ex_x_s) > x->xs_max) x->xs_max = fabs(ex_x_s);
    {   /* steps-ring heartbeat: counted, never faulted (DEC-1) */
        /*  DP-3: only a value ABOVE the last accepted one is a beat (the first value above the init value 0 arms the check); an equal value is no beat. Once armed, with
         * hb_timeout > 0, a value BELOW the last accepted one (2^64 - 1 -> 0 included: the compare is unsigned) is refused: hb_last stays, ONE stale event (none when this
         * episode already counted one), and the rewind latch hb_rw makes every later value of this real epoch E no beat. The writer of record only adds 1 (s0_pub.c:88). */
        uint64_t hb = atomic_load_explicit(x->hb_src ? x->hb_src : &x->st->hb, memory_order_relaxed);   /* S0: the Seg-I counter (errata s.2), the counter only */
        if (!x->hb_rw && hb > x->hb_last) {
            x->hb_last = hb; x->hb_age = 0; x->hb_seen = 1; x->hb_stale = 0;
        } else if (x->hb_seen && x->hb_timeout > 0u) {
            if (!x->hb_rw && hb < x->hb_last) {
                x->hb_rw = 1;
                x->hb_rewinds++;
                if (!x->hb_stale) { x->hb_stale = 1; x->hb_stale_events++; x->cnt.hb_stale++; }
            }
            if (x->hb_age < 0xFFFFFFFFu) x->hb_age++;
            if (x->hb_age > x->hb_age_max) x->hb_age_max = x->hb_age;
            if (x->hb_age > x->hb_timeout) {
                if (!x->hb_stale) { x->hb_stale = 1; x->hb_stale_events++; x->cnt.hb_stale++; }
                if (x->hb_stale_ticks < 0xFFFFFFFFu) x->hb_stale_ticks++;
            }
        }
    }
    prod = atomic_load_explicit(&x->st->prod, memory_order_acquire);
    const uint64_t raw_prod = prod;     /* the ring as this tick saw it, before the disposition bound */
    {   /* arrival tick of every newly visible entry (bounded by the ring depth) */
        unsigned n = 0;
        while (x->seen != prod && n < TP3_X1_RING) {
            x->arr[x->seen & (TP3_X1_RING - 1u)] = (uint32_t)x->tick;
            x->seen++;
            n++;
        }
        x->seen = prod;
    }
    left = budget > TP3_X1_MAX_BUDGET ? TP3_X1_MAX_BUDGET : budget;
    left = left > x->report_ops ? left - x->report_ops : 0u;
    int attempt_ready = poll_attempt(x, &left);
    /* J precedes V.prod. Only a stable disposition extends the bound.
     * A paused checker cannot suspend verification of the known old prefix. */
    if (attempt_ready) x->disposition_vprod = prod;
    else prod = x->disposition_vprod;
    int scout_why = TP3_X1_WHY_NONE;
    if (x->scout_enabled) scout_why = scout_headers(x, prod, &left);
    if (x->scout_enabled && !x->x2p->takeover_ok) {
        /* Match, allocation and retirement all use sid as the validity word. */
        unsigned cost = 1u;
        if (!x->fd_clear) {
            for (unsigned i = 0; i < 4u; i++) x->fd[i].sid = 0;
            x->fd_clear = 1;
            cost += 5u;
        }
        left = left > cost ? left - cost : 0u;
    }
    unsigned skips = 0u, records = 0u, run_n = 0u;
    uint64_t run_first = 0, run_sid = 0, run_g = 0;
    int checked_front = 0, takeover_attempt = 0;
    for (it = 0; it < TP3_X1_MAX_UNITS + 16u; it++) {
        if (x->scout_enabled && !checked_front) {
            uint64_t pos = atomic_load_explicit(&x->st->cons, memory_order_relaxed);
            if (pos >= x->scout || pos >= prod) {
                if (pos >= raw_prod) why = TP3_X1_WHY_EMPTY;            /* nothing was in the ring */
                else if (pos >= prod) why = TP3_X1_WHY_COMMIT;          /* held back by the checker's disposition */
                else why = scout_why;                                   /* not scouted yet: units, or the scout's cap */
                break;
            }
            unsigned fd_cost = x->ordered_fifo || x->fd_clear ? 1u : 5u;
            if (left < fd_cost) break;
            left -= fd_cost;
            if (!x->ordered_fifo && !x->fd_clear &&
                (x->fd[0].sid || x->fd[1].sid || x->fd[2].sid || x->fd[3].sid)) {
                if (left < 8u + 4u * 4u + 8u) break;
                tp3_x4_header h = read_header(x, pos);
                left -= 8u + 4u * 4u; /* header inspection and up to four descriptor tests */
                if (header_key(x, &h, pos) && flush_match(x, &h)) {
                    int abandoned = x->ph >= TP3_X1_H;
                    if (run_n && (abandoned || h.sid != run_sid || pos + 1u != run_first + run_n)) {
                        log_skips(x, run_first, run_sid, run_g, run_n);
                        run_n = 0;
                    }
                    if (skips == 16u || (!abandoned && !run_n && records == 4u) ||
                        (abandoned && done >= step_max)) {
                        why = TP3_X1_WHY_NONE;
                        break;
                    }
                    unsigned cleanup = 8u; /* skip and current chain lookup */
                    if (abandoned) cleanup += 64u; /* verdict record and entry counters */
                    else if (!run_n) cleanup += 20u; /* reserve one eventual log_skips record */
                    if (h.flags & (TP3_X1_F_HEAD | TP3_X1_F_FIRST)) cleanup += 8u;
                    if (abandoned && (h.flags & TP3_X1_F_HEAD)) cleanup += 8u;
                    if (x->x2p->proposal.sid == h.sid) cleanup += 20u;
                    if (left < cleanup) break;
                    left -= cleanup;
                    tp3_x1_chain *chain = chain_of(x, h.sid);
                    if (abandoned && (x->head_chain_allocated || x->step_chain_advanced) &&
                        chain == &x->ch[x->cidx] && chain->last_gidx == h.g) {
                        if (h.flags & TP3_X1_F_HEAD) tp3_x1_chain_release(x, h.sid);
                        else if (chain->last_gidx) chain->last_gidx--;
                    }
                    if (h.flags & (TP3_X1_F_HEAD | TP3_X1_F_FIRST)) retire_fd(x, h.sid);
                    if (x->x2p->proposal.sid == h.sid) tp3_x2_cancel_proposal(x->x2p);
                    if (abandoned) {
                        x->W[2] = h.sid;
                        x->W[3] = h.g;
                        x->rtm = TP3_R_ABANDON;
                        log_emit(x, h.first, h.flags, x->n1, x->n2, 1);
                        entry_count(x);
                        x->completed++;
                        done++;
                    } else {
                        if (!run_n) {
                            run_first = h.first;
                            run_sid = h.sid;
                            run_g = h.g;
                            records++;
                        }
                        run_n++;
                    }
                    skips++;
                    x->flushed++;
                    atomic_store_explicit(&x->st->cons, pos + 1u, memory_order_release);
                    x->ph = TP3_X1_IDLE;
                    x->need_topup = 1;
                    if (done >= step_max) {
                        why = TP3_X1_WHY_NONE;
                        break;
                    }
                    continue;
                }
            }
            if (run_n) {
                log_skips(x, run_first, run_sid, run_g, run_n);
                run_n = 0;
            }
            checked_front = 1;
        }
        if (x->ph == TP3_X1_IDLE) {                     /* start an entry when one is visible */
            if (atomic_load_explicit(&x->st->prod, memory_order_acquire) == atomic_load_explicit(&x->st->cons, memory_order_relaxed)) {
                why = TP3_X1_WHY_EMPTY;
                break;
            }
            tp3_x4_header h;
            const tp3_x4_header *hint = 0;
            if (x->scout_enabled) {
                uint64_t pos = atomic_load_explicit(&x->st->cons, memory_order_relaxed);
                if (left < 8u) break;
                left -= 8u;
                h = read_header(x, pos);
                if (header_key(x, &h, pos)) hint = &h;
            }
            if (x->x2p && !tp3_x2_room(x->x2p, hint)) {      /* X2 r3 s.2.2: no new entry while qt - qh == PQ (counted pq_full_ticks) */
                why = TP3_X1_WHY_NONE;
                break;
            }
            x->idx = atomic_load_explicit(&x->st->cons, memory_order_relaxed);
            entry_reset(x);
            x->ph = x->need_topup ? TP3_X1_TOPUP : TP3_X1_H;
            continue;
        }
        switch (x->ph) {
        case TP3_X1_COMMIT: {
            unsigned before = left;
            if (x->disposition && tp3_x1_mapped(x) >= 0) {
                if (!attempt_ready || left < 1u) {
                    if (!attempt_ready) why = TP3_X1_WHY_COMMIT;            /* else: no unit left for the disposition load */
                    goto out;
                }
                --left;
                if (atomic_load_explicit(x->disposition->w, memory_order_acquire) != x->judged[0]) {
                    why = TP3_X1_WHY_COMMIT;
                    goto out;
                }
            }
            int dtimed = x->clock && tp3_x1_diag_commit_n < TP3_X1_DIAG_COMMIT_TIMED;    /* unconditional (the first TP3_X1_DIAG_COMMIT_TIMED passes of a tick are timed) */
            long long dc0 = dtimed ? x->clock() : 0;
            if (tp3_x1_diag_commit_n != TP3_U32_MAX) tp3_x1_diag_commit_n++;
            /* prepare_commit returns 0 for two reasons: the one takeover per tick is used up (a count cap), or too few units */
            const int attempted_before = takeover_attempt;
            const int is_head = (x->flags & TP3_X1_F_HEAD) != 0;
            const int is_takeover = (!is_head && x->x2p->proposal.sid && x->W[2] == x->x2p->proposal.sid) ||
                                    (is_head && x->x2p->st == TP3_X2_ST_ACTIVE && x->W[TP3_X1_W_JOB]);
            int ready = tp3_x2_prepare_commit(x->x2p, x, &left, &takeover_attempt);
            unsigned used = before - left;
            x->ops_chg = used > TP3_U32_MAX - x->ops_chg ? TP3_U32_MAX : x->ops_chg + used;
            if (!ready && is_takeover && attempted_before) why = TP3_X1_WHY_NONE;
            if (ready) finish_verdict(x);
            if (dtimed) tp3_x1_diag_commit_ns += x->clock() - dc0;
            if (!ready) goto out;
            break;
        }
        case TP3_X1_TOPUP:                              /* between entries: retire, then load (s.3.7) */
            if (x->cbroken || atomic_load_explicit(&x->ce->cprod, memory_order_acquire) == x->ccons) {
                x->need_topup = 0; x->ph = TP3_X1_H;
            } else if (x->top - x->base == TP3_X1_WIN) {
                if (TP3_X1_C_RETIRE > left) goto out;
                left -= TP3_X1_C_RETIRE;
                if (retire(x) == 0u) { x->need_topup = 0; x->ph = TP3_X1_H; }
            } else {
                if (TP3_X1_C_CELL > left) goto out;             /* a true unit shortfall: why stays UNITS */
                left -= TP3_X1_C_CELL;
                if (!load_cell(x)) { x->need_topup = 0; x->ph = TP3_X1_H; }
            }
            if (x->ph != TP3_X1_TOPUP) publish_cells(x, &published);
            break;
        case TP3_X1_H: {                                /* header copy, hash of words 0..10 */
            const uint64_t *s = &x->st->slot[x->idx & (TP3_X1_RING - 1u)].w[0];
            unsigned i;
            if (TP3_X1_C_H > left) goto out;
            left -= TP3_X1_C_H;
            x->ops_chg = TP3_X1_C_H;
            x->W[0] = ldw(&s[0]);                       /* w0 first, then an acquire fence, then the rest (s.2.3) */
            atomic_thread_fence(memory_order_acquire);
            for (i = 1; i < TP3_X1_HDRW; i++) x->W[i] = ldw(&s[i]);
            atomic_thread_fence(memory_order_acquire);
            x->hash = TP3_X1_FNV0;
            for (i = 0; i <= 10u; i++) x->hash = tp3_x1_hash_word(x->hash, x->W[i]);
            x->flags = tp3_x1_flags(x->W[5]);   /* an open record keeps its coverage fields out of the flags */
            x->n1 = (uint32_t)(x->W[5] >> 32);
            x->n2 = (uint32_t)(x->W[6] & 0xFFFFFFFFull);
            x->waiting = cell_waiting(x);
            x->ph = TP3_X1_G1;
            break;
        }
        case TP3_X1_G1: {                               /* caps first, before any body read (s.3.5) */
            double sx = bitsd(x->W[10]);
            uint32_t flags = x->flags, rsv = (uint32_t)(x->W[6] >> 32);
            int head = (flags & TP3_X1_F_HEAD) != 0;
            int land = (flags & TP3_X1_F_LAND) != 0, internal_stop = (flags & TP3_X1_F_INTERNAL_STOP) != 0;
            c = TP3_X1_C_G1;
            if (x->scout_enabled)
                c += (flags & TP3_X1_F_ZERO_END) ? 8u : 2u; /* format flag and six zero-END predicates */
            if (c > left) goto out;
            left -= c;
            x->ops_chg += c;
            if (!(x->n1 <= TP3_X1_CAP1)) { refuse(x, TP3_R_CAP_STEP); break; }
            if (!(x->n2 <= TP3_X1_CAP2)) { refuse(x, TP3_R_CAP_STOP); break; }
            /* F-13: s_x must be +0.0 when LAND is clear: tested as bits (W[10] != 0), so -0.0 is refused as well as any non-zero value */
            if ((flags & ~(TP3_X1_F_HEAD | TP3_X1_F_FIRST | TP3_X1_F_LAND | TP3_X1_F_ZERO_END | TP3_X1_F_INTERNAL_STOP | TP3_X1_F_OPEN)) != 0u ||
                ((flags & TP3_X1_F_ZERO_END) && (head || land || internal_stop ||
                    !x->scout_enabled || !x->n1 || x->n2)) ||
                (rsv != 0u && (!(flags & TP3_X1_F_OPEN) || head)) ||
                (head && x->n1 != 0u) || (head && (flags & TP3_X1_F_FIRST)) ||
                (internal_stop && (head || land || x->n1 == 0u || x->n2 != 0u)) ||
                ((land || internal_stop) ? !tp3_isfinite(sx)
                                       : (x->W[10] != 0u && (!(flags & TP3_X1_F_OPEN) || head || !tp3_isfinite(sx))))) {   /* an open step carries its feed scale in W10 */
                refuse(x, TP3_R_FORMAT); break;
            }
            if (x->W[0] != x->W[12] || x->W[0] != x->idx + 1u) { refuse(x, TP3_R_TORN); break; }
            if (x->W[1] != x->epoch) { refuse(x, TP3_R_EPOCH); break; }
            if (!head) {                                /* a broken chain: no body copy (s.3.4) */
                unsigned i;
                for (i = 0; i < 3u; i++)
                    if (x->ch[i].broken && x->ch[i].sid == x->W[2]) break;
                if (i < 3u && tp3_x1_mapped(x) < 0) { refuse(x, TP3_R_ORPHAN); break; }
            }
            x->nw = tp3_x1_bodyw(x->W[5], x->W[6]);    /* v15: a HEAD (n1 = 0 above) reads its TP3_X1_PRECW record words before its stop words; a step 2 (n1 + n2) as before */
            x->bw_done = 0;
            x->ph = x->nw ? TP3_X1_BLOCK : TP3_X1_TAIL;
            break;
        }
        case TP3_X1_BLOCK: {                            /* a block of <= 64 words of the body, copied and hashed (s.3.3 step 3) */
            const uint64_t *s = &x->st->slot[x->idx & (TP3_X1_RING - 1u)].w[0];
            uint32_t w = x->nw - x->bw_done, b, e;
            if (w > TP3_X1_BLOCKW) w = TP3_X1_BLOCKW;
            c = 3u * w;
            if (c > left) goto out;
            left -= c;
            x->ops_chg += c;
            e = x->bw_done + w;
            for (b = x->bw_done; b < e; b++) {          /* b < 1056 (a step: n1 <= 16 and n2 <= 512 hold) or b < 20 + 1024 (a HEAD: n1 = 0, n2 <= 512) */
                uint32_t wi = tp3_x1_bodyslot(x->W[5], b);   /* v15: the ring word of body word b; a step's mapping is the v14 one */
                uint64_t v = ldw(&s[wi]);
                x->W[tp3_x1_bodycopy(x->W[5], b)] = v;  /* v15: the pieces at TP3_X1_HDRW + piece word as before, a HEAD's record at TP3_X1_PRECOPY */
                x->hash = tp3_x1_hash_word(x->hash, v);
            }
            x->bw_done = e;
            if (e == x->nw) x->ph = TP3_X1_TAIL;
            break;
        }
        case TP3_X1_TAIL: {                             /* re-read w0 / w1, compare the checksum */
            const uint64_t *s = &x->st->slot[x->idx & (TP3_X1_RING - 1u)].w[0];
            uint64_t r0, r1;
            if (TP3_X1_C_TAIL > left) goto out;
            left -= TP3_X1_C_TAIL;
            x->ops_chg += TP3_X1_C_TAIL;
            x->W[TP3_X1_W_CFG] = ldw(&s[TP3_X1_W_CFG]);   /* v15: the three identity words, read with the body (before the closing re-read), hashed last */
            x->W[TP3_X1_W_JOB] = ldw(&s[TP3_X1_W_JOB]);
            x->W[TP3_X1_W_PUB] = ldw(&s[TP3_X1_W_PUB]);
            x->hash = tp3_x1_hash_word(x->hash, x->W[TP3_X1_W_CFG]);
            x->hash = tp3_x1_hash_word(x->hash, x->W[TP3_X1_W_JOB]);
            x->hash = tp3_x1_hash_word(x->hash, x->W[TP3_X1_W_PUB]);
            atomic_thread_fence(memory_order_acquire);
            r0 = ldw(&s[0]);
            r1 = ldw(&s[12]);
            if (r0 != x->W[0] || r1 != x->W[12]) { refuse(x, TP3_R_TORN); break; }
            if (x->hash != x->W[11]) { refuse(x, TP3_R_CKSUM); break; }
            x->body_verified = 1;
            if ((x->decided[A_PHASE] == D_CANCELLED || x->decided[A_PHASE] == D_STOPPED) &&
                tp3_x1_mapped(x) >= 0) {
                entry_done(x);
                break;
            }
            x->ph = TP3_X1_G2;
            break;
        }
        case TP3_X1_G2: {                               /* chain, continuity or locate, step start gates */
            uint32_t r;
            if (TP3_X1_C_G2 > left) goto out;
            left -= TP3_X1_C_G2;
            x->ops_chg += TP3_X1_C_G2;
            r = g2(x);
            if (r) { refuse(x, r); break; }
            x->ex = x->ch[x->cidx].x; x->ev = x->ch[x->cidx].v; x->ea = x->ch[x->cidx].a; x->ek = x->ch[x->cidx].k;
            x->anc[0] = x->ex; x->anc[1] = x->ev; x->anc[2] = x->ea;   /* X2 r3 [V27-7]: the anchor of the entry, before step_done overwrites ex, ev, ea */
            x->pi = 0;
            if (x->flags & TP3_X1_F_HEAD) {
                x->ph = TP3_X1_STOPF;
            } else {
                walk_start(&x->wk, x->ex, x->ev, x->ea, x->ek);
                if (x->flags & TP3_X1_F_FIRST) walk_gates(x, &x->wk);
                if (x->n1 == 0u) { step_done(x, (x->flags & TP3_X1_F_FIRST) != 0u); x->ph = TP3_X1_STOPF; }
                else x->ph = TP3_X1_STEP;
            }
            break;
        }
        case TP3_X1_STEP: {                             /* one piece of the step record */
            double j, h;
            if (TP3_X1_C_PIECE > left) goto out;
            left -= TP3_X1_C_PIECE;
            x->ops_chg += TP3_X1_C_PIECE;
            j = bitsd(x->W[TP3_X1_HDRW + 2u * x->pi]);
            h = bitsd(x->W[TP3_X1_HDRW + 2u * x->pi + 1u]);
            x->sumh = x->sumh + h;                      /* X2 r3 s.3.3 (1): one addition per STEP piece, in piece order, inside the piece's charge */
            x->pi++;
            if (walk_piece(x, &x->wk, j, h, x->axes)) {
                step_done(x, (x->flags & TP3_X1_F_FIRST) != 0u);
                refuse(x, TP3_R_WIN_EDGE);
                break;
            }
            if (x->pi == x->n1) { step_done(x, (x->flags & TP3_X1_F_FIRST) != 0u); x->pi = 0; x->ph = TP3_X1_STOPF; }
            break;
        }
        case TP3_X1_STOPF:                              /* the stop starts from a COPY of E; start gates; E itself is not changed by it */
            c = TP3_X1_C_STOPF + ((x->flags & TP3_X1_F_INTERNAL_STOP) ? TP3_X1_C_INTERNAL_STOP : 0u);
            if (x->scout_enabled && !x->n2)
                c += (x->flags & TP3_X1_F_ZERO_END) ? 8u : 2u; /* stop_complete's exact identity and v/a */
            if (c > left) goto out;
            left -= c;
            x->ops_chg += c;
            walk_start(&x->wk, x->ex, x->ev, x->ea, x->ek);
            walk_gates(x, &x->wk);
            x->pi = 0;
            x->stop_started = 1;
            x->ph = TP3_X1_STOP;
            if (x->n2 == 0u) stop_complete(x);          /* an empty stop (the HEAD's): the end gates now */
            break;
        case TP3_X1_STOP: {                             /* one piece of the stop record */
            double j, h;
            uint32_t base1 = TP3_X1_HDRW + 2u * x->n1;
            c = TP3_X1_C_PIECE;
            if (x->scout_enabled && x->pi + 1u == x->n2) c += 2u; /* normal stop_complete flag test */
            if (c > left) goto out;
            left -= c;
            x->ops_chg += c;
            j = bitsd(x->W[base1 + 2u * x->pi]);
            h = bitsd(x->W[base1 + 2u * x->pi + 1u]);
            x->pi++;
            if (walk_piece(x, &x->wk, j, h, x->axes || TP3_X1_SKIP_STOP(x))) stop_edge(x);
            else if (x->pi == x->n2) stop_complete(x);
            break;
        }
        case TP3_X1_COVER:                              /* a retry of the wait only (at most one attempt per iteration, one budget charge); the verdict is not re-formed */
            c = TP3_X1_C_COVER + ((x->flags & TP3_X1_F_INTERNAL_STOP) ? TP3_X1_C_INTERNAL_STOP : 0u);
            if (c > left) goto out;
            left -= c;
            if ((x->decided[A_PHASE] == D_CANCELLED || x->decided[A_PHASE] == D_STOPPED) &&
                x->body_verified && !x->rtm && !x->sgm && !x->pgm && tp3_x1_mapped(x) >= 0) {
                entry_done(x);
                break;
            }
            if (tp3_x2_cover_wait(x->x2p, x->ex, x->wk.x)) {
                why = TP3_X1_WHY_COVER;
                goto out;
            }
            stop_finish(x);
            break;
        default:
            x->ph = TP3_X1_IDLE;
            break;
        }
        if (x->ph == TP3_X1_IDLE) checked_front = 0;
        if (x->ph == TP3_X1_IDLE && ++done >= step_max) {      /* a verdict was written: at most 4 per tick (A-4) */
            why = TP3_X1_WHY_NONE;
            break;
        }
    }
    if (it == TP3_X1_MAX_UNITS + 16u) why = TP3_X1_WHY_NONE;     /* the loop cap is a count cap (break and goto leave it below) */
out:
    publish_cells(x, &published);
    if (run_n) log_skips(x, run_first, run_sid, run_g, run_n);
    c = budget > TP3_X1_MAX_BUDGET ? TP3_X1_MAX_BUDGET : budget;
    x->last_tick_chg = c - left;
    if (x->last_tick_chg > x->max_tick_chg) x->max_tick_chg = x->last_tick_chg;
    if (x->last_tick_chg > x->units_max) x->units_max = x->last_tick_chg;
    stall_count(x, why);
    if (x->clock && x->ph != TP3_X1_IDLE) {
        long long dt = x->clock() - t0;
        uint64_t s = (uint64_t)x->ns_acc + (uint64_t)(dt > 0 ? dt : 0);
        x->ns_acc = s > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)s;
    }
    if (done > x->cnt.completed_max) x->cnt.completed_max = done;
    status_out(x, x->ph != TP3_X1_IDLE ? x->idx + 1u : 0u);
}
