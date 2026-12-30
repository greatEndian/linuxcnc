/* tp3_x3.c: the X3 stored-stop follower (sha16 6b9ddf1f294bc369; erratum  AMENDMENT 1:  decide every record word
 * and reading that r2 leaves open, and the X3R reference ochk_x3.py (INTERFACE-X3R.md, CHANGES-X3R.md  .. ) is the contract for them).
 * One call per servo tick (tp3_x3_tick) replaces tp3_x2_tick when x3_enable = 1 and keeps its tick order (r2 s.2.1). The piece function is tp3_piece.h's:
 * this file has no formula for a position, a speed or an acceleration. Time is an integer (r2 s.2.2); 64-bit divisions go through rtapi_div_u64_rem, so no
 * libgcc helper is referenced. Every loop is bounded by a constant (r2 s.5.3): the pop loop by TP3_X2_PQ, the follower walk by n2 <= 512 (tested at the
 * latch), the hash by 1,067 words (caps tested first), the status packing by 25. No allocation, no recursion, no libm (fabs only), no print, no lock, no
 * blocking call, no array on the stack. The only libc call of this file is memcpy of 8 bytes (dbits / bitsd), plus (C10 / ) one memcpy of sizeof(tp3_x2_slot) = 8,672 B per latch. */
#include "tp3_x3.h"
#include <rtapi_math64.h>

static inline uint64_t dbits(double d) { uint64_t u; memcpy(&u, &d, sizeof u); return u; }
static inline double bitsd(uint64_t u) { double d; memcpy(&d, &u, sizeof d); return d; }
/* THE ZERO POINT OF A LONG PATH GOES ALONG (tp3_frame.h): how far the numbers of an entry lie below those kept here and in the executor: 0, or TP3_S_FRAME until the first step of the new frame is played. At a job
 * change (rebase_req) the words kept here are in the new section already, the executor is not */
static inline double fr_way(const tp3_x3 *q, uint64_t w5)
{
    return q->exv && !q->rebase_req && (w5 & TP3_X1_F_OPEN) ? (double)((int32_t)((TP3_X1_FRAME(w5) - q->exv->fr) << 26) / (1 << 26)) * TP3_S_FRAME : 0.0;     /* mod 64, with its sign */
}
static inline double cw_way(const tp3_x3_exv *v, const tp3_x1_cw *w) { return (double)(int32_t)(v->fr - w->wf) * TP3_S_FRAME; }     /* the same for a cell of X1's window, whose words are as they came */

static inline void cinc(tp3_x3 *q, unsigned k) { if (q->cnt[k] != TP3_U32_MAX) q->cnt[k]++; }
static inline void cadd(tp3_x3 *q, unsigned k, uint64_t v)
{
    uint64_t s = (uint64_t)q->cnt[k] + v;
    q->cnt[k] = s > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)s;
}
static inline void cmax(tp3_x3 *q, unsigned k, uint64_t v)
{
    uint32_t w = v > 0xFFFFFFFFull ? 0xFFFFFFFFu : (uint32_t)v;
    if (w > q->cnt[k]) q->cnt[k] = w;
}

/* m = the popped entries that stay addressable (r2 K-7, []); the LASTPOP mutants weaken it (r2 s.9) */
static inline uint32_t keep_m(long long period)
{
    return period >= 1000000 ? 2u : 1u;
}

static inline tp3_x2_slot *slot_of(tp3_x3 *q, uint64_t pos) { return tp3_x2_slot_of(q->x2, pos); }
static void rec(tp3_x3 *q, uint32_t kind, uint32_t flags, uint64_t sid, uint64_t g, uint64_t w3, uint64_t w4, uint64_t w5, uint64_t w6)
{
    tp3_x2_log(q->x2, kind, flags, sid, g, w3, w4, w5, w6);
}

/* ------------------------------------------------------------------------------------------------ v14: the one-word grant / commit protocol on Seg-I x3_req
 * Invariant I1: while RT's last write of the word was GRANT(G) (gr_live = 1) RT's authority tuple of G (E, xe, cfg, L, sid, rest_seq, rest_x bits, the exact LAND / END REST with v = a = +0.0, no fault / abort
 * pending) is unchanged: every change of any of these is preceded, in RT program order, by gr_revoke (the atomic exchange to NONE). Invariant I2: the producer writes the word only by ONE CAS GRANT(G) -> COMMIT(G).
 * Hence a successful producer CAS linearizes at an instant at which the word is GRANT(G) (no revoke yet), i.e. at which G's tuple is RT's live state: no stale +1 can be published ( closed); a revoke
 * before the CAS makes it fail (the word is NONE, or GRANT(G') with G' != G, tokens never reused); a CAS before the revoke is a valid publication that the revoke finds as COMMIT(G) and records as CANCELLED,
 * never acted. Every exchange is one native lock-free RMW (tp3_seg.h static assert); none is ever retried; no loop, no wait. */
static inline uint64_t gr_word_g(const tp3_x3 *q) { return TP3_XW(TP3_XW_GRANT, q->gr_tok); }
static inline uint64_t gr_word_c(const tp3_x3 *q) { return TP3_XW(TP3_XW_COMMIT, q->gr_tok); }

/* the revoke: at most ONE atomic exchange, only while a grant is live (else one compare). site = TP3_X3_RV_*; the old word is classified and recorded, so no commit is ever lost */
static uint64_t gr_revoke(tp3_x3 *q, uint32_t site)
{
    uint64_t old;
    uint32_t cls;
    if (!q->gr_live) return TP3_XW_NONE;
    q->gr_live = 0;
    old = atomic_exchange_explicit(q->wreq, TP3_XW_NONE, memory_order_acq_rel);
    if (old == gr_word_g(q)) {
        cls = TP3_X3_RVC_UNUSED;
        if (q->gr_revoked != TP3_U32_MAX) q->gr_revoked++;
    } else if (old == gr_word_c(q)) {
        cls = TP3_X3_RVC_CANCELLED;                             /* committed before this revoke: valid at its instant, never acted (the producer's ack wait ends loud on the epoch / state change that follows) */
        if (q->gr_cancelled != TP3_U32_MAX) q->gr_cancelled++;
    } else {
        cls = TP3_X3_RVC_FOREIGN;
        if (q->gr_bad != TP3_U32_MAX) q->gr_bad++;
    }
    rec(q, TP3_X3_K_REVOKE, cls, q->gr_sid, q->gr_g, old, q->gr_rs, site, q->gr_xe);
    return old;
}

uint64_t tp3_x3_revoke(tp3_x3 *q, uint32_t site)
{
    return gr_revoke(q, site);
}

/* every X3 state assignment after init goes through here: a live grant is only ever at REST, so any assignment while it is live (REST -> anything) is preceded by its revoke (R5) */
static inline void x3_st(tp3_x3 *q, uint32_t st)
{
    gr_revoke(q, TP3_X3_RV_ST);
    q->stopped.rs = 0;
    q->stopped.ready = 0;
    q->stopped.permitted = 0;
    if (st == TP3_X3_ST_PLAY || st == TP3_X3_ST_IDLE || st == TP3_X3_ST_FAULT)
        q->pause_resumed = 0;
    q->held_land_rs = 0;
    q->st = st;
}

/* the one grant site: the LAST statement of tp3_x3_tick. Grants only at the full v13 act predicate, once per rest lifetime, with a fresh token; one release store (the word is NONE here: gr_live = 0 means
 * RT's own last write was NONE (or the load-time zero) and the producer cannot write without a live grant) */
static void gr_grant(tp3_x3 *q, const tp3_x3_in *in)
{
    tp3_x2 *p = q->x2;
    if (!q->wreq || q->gr_live) return;
    if (!(q->st == TP3_X3_ST_REST && q->rest_reason == TP3_X3_RS_END && q->rest_seq != 0u && q->land_rest_seq == q->rest_seq && q->land_xe == q->xe
          && dbits(q->rest_x) == q->land_xbits && dbits(q->out_v) == 0ull && dbits(q->out_a) == 0ull && !q->fault_pending3 && q->ffault == 0u && !q->abort_pending
          && q->gen != 0xFFFFFFFFu && in->ex_epoch == q->ex_epoch && q->gr_rs_last != q->rest_seq)) return;
    if (q->gr_next >= TP3_XW_TOK_MAX) {                         /* exhausted: no grant, never a wrap or a reuse; the producer's bounded wait ends loud */
        if (q->gr_exhausted != TP3_U32_MAX) q->gr_exhausted++;
        return;
    }
    q->gr_next++;
    q->gr_tok = q->gr_next;
    q->gr_E = q->ex_epoch;
    q->gr_xe = q->xe;
    q->gr_cfg = q->sp.cfg_id;
    q->gr_L = q->sp.L;
    q->gr_sid = (uint64_t)p->sid;
    q->gr_rs = q->rest_seq;
    q->gr_xbits = q->land_xbits;
    q->gr_g = q->rest_g;
    q->gr_rs_last = q->rest_seq;
    q->gr_live = 1;
    if (q->gr_issued != TP3_U32_MAX) q->gr_issued++;
    atomic_store_explicit(q->wreq, gr_word_g(q), memory_order_release);   /* after status_out: a producer that acquires GRANT(G) sees this tick's status block 3 (REST, gen, rest_seq, LANDX) or newer */
    rec(q, TP3_X3_K_GRANT, 0u, q->gr_sid, q->gr_g, gr_word_g(q), q->gr_rs, q->gr_xe, q->gr_cfg);
}

void tp3_x3_gr_wire(tp3_x3 *q, _Atomic uint64_t *word, const _Atomic uint64_t *rs_word, uint64_t tok0)
{
    q->wreq = word;
    q->wreq_rs = rs_word;
    q->gr_live = 0;
    q->gr_next = tok0 > TP3_XW_TOK_MAX ? TP3_XW_TOK_MAX : tok0;   /* > every token of an earlier load (each load issues at most one token per tick, ticks >= 1 ns apart, the clock is monotonic) */
    if (word) atomic_store_explicit(word, TP3_XW_NONE, memory_order_release);   /* setup, before the magic: the zeroed segment already holds NONE */
}

/* C9 r2 (A1): the stream time of this tick, ns: the X2 formula (tp3_x2.c play_sample) plus t_off. t_off is 0 except after an A1 re-base (a valid period change) or a repeat call under an A1 stop, so every other
 * caller gets the bits of the old expression. P in [1, 1e8] and n - n0 <= 2^32 + a few ticks: no wrap; the sum fits a signed 64-bit value. */
static inline uint64_t stream_T(const tp3_x3 *q)
{
    const tp3_x2 *p = q->x2;
    return (uint64_t)((long long)((p->n - p->n0) * (uint64_t)p->P + 1000000ull * p->g0) + q->t_off);
}

/* ------------------------------------------------------------------------------------------------ setup (not RT) */
int tp3_x3_init(tp3_x3 *q, tp3_x1 *x1, tp3_x2 *x2, tp3_x3_status *ss, tp3_x3_ctl *ctl, uint32_t test, uint32_t drive)
{
    if (x2->lead + 2u > TP3_X2_PQ - 2u) return -1;               /* M-1: PQ - m >= x2_lead + 2 with m = 2 */
    memset(q, 0, sizeof *q);
    q->x1 = x1;
    q->x2 = x2;
    q->ss = ss;
    q->ctl = ctl;
    q->test = test;
    q->drive = drive != 0u;                                     /* / A.1 (X3Ki): a copy of x3_drive; 0 in the harness and the shadow stages, then every drive line below is inert */
    q->st = TP3_X3_ST_IDLE;
    q->range_max = TP3_X2_RANGE_TICKS;                          /* the limit X2 uses (tp3_x2.c :156) */
    x2->x3p = q;
    x2->room_m = keep_m(1000000);
    return 0;
}

/* the generation-flux word. RT opens it (odd) BEFORE a flush of its stream generation and closes it (even) AFTER the ack word x3_ctl.xe, both release; one writer, strictly growing, no loop, no lock. A reader that sampled an even value
 * and finds it unchanged and even again knows that no flush started in between */
static void gen_open(tp3_x3 *q)
{
    if (!q->gen_w) return;
    q->gen_n |= 1u;
    __atomic_store_n(q->gen_w, q->gen_n, __ATOMIC_RELEASE);
    atomic_thread_fence(memory_order_release);              /* the open store is ordered before every store of the flush below */
}
static void gen_close(tp3_x3 *q)
{
    /* the call sites keep their place, but the word is NOT closed here: it stays odd (gen_n odd) until the end of the tick, where gen_close_pub closes it AFTER split_out has published the snapshot of the new
     * stream epoch. Order of the stores: flush, ctl->xe (release), snapshot (split_out), flux even (release): an even flux word read with acquire therefore proves the new ctl->xe AND the new snapshot are visible */
    (void)q;
}
static void gen_close_pub(tp3_x3 *q)
{
    if (!q->gen_w || !(q->gen_n & 1u)) return;              /* nothing open: no store */
    q->gen_n += 1u;                                         /* odd -> the next even, after the snapshot */
    __atomic_store_n(q->gen_w, q->gen_n, __ATOMIC_RELEASE);
}

/* ------------------------------------------------------------------------------------------------ the epoch (r2 s.4.1) */
void tp3_x3_set_epoch(tp3_x3 *q, uint64_t ex_epoch)
{
    gr_revoke(q, TP3_X3_RV_SETEP);                             /* v14 R2: before gen / xe / the flush change the authority */
    gen_open(q);                                                /* the flux word is odd for the whole transition */
    q->gen = 0u;
    q->ex_epoch = ex_epoch;
    q->xe = (ex_epoch << 32);
    tp3_x1_new_epoch(q->x1, q->xe);                             /* X1, then X2 (its last statement), then X3's flush hook (first in X2's flush) */
    q->abort_flush = 0;                                         /* (E8r2 s.2.2, the second line of defence): the mark never outlives the flush it announces */
    atomic_store_explicit(&q->ctl->xe, q->xe, memory_order_release);   /* AFTER the flush */
    gen_close(q);                                               /* even again, after the ack */
}

/*  (E8r2 s.2.2, s.2.7): the module's real abort epoch (the executor's abort rule at rest, then forget_queue -> publish_epoch -> tp3_x3_set_epoch -> the flush hook) is an ABORT EPOCH for X3.
 * tp3mod.c calls this at its one site, immediately before forget_queue(tp), guarded by x3_enable && ex.epoch != epoch_published (the guard is load-bearing: X3's own modelled discard also
 * changes ex.epoch inside the tick, after publish_epoch has run). The flush hook then asserts abort_moving on the old state and ends the fault latch (V-032 M1). Bounded: two stores.
 *  (X3Ki): ex_rest_pre is the executor's rest judged BEFORE its tick (the module computes it as the LAST statement before tp3_exec_tick: X3's stream rest flag when the executor is stream
 * driven, else the numeric rest); the drive stage's abort_moving judge reads it (tp3_x3_flush); with drive = 0 it is not stored (the judge is the numeric out_v / out_a test of X3Kh). The harness passes 0. */
void tp3_x3_mark_abort_epoch(tp3_x3 *q, int ex_rest_pre)
{
    q->abort_flush = 1;
    if (q->drive) q->abort_ex_rest = ex_rest_pre != 0;
}

/* the flush hook: called first by tp3_x2_new_epoch, so the old state and qt - qh are still visible */
void tp3_x3_flush(struct tp3_x3 *q)
{
    gr_revoke(q, TP3_X3_RV_FLUSH);                             /* v14 R3: before the LAND latch and the stream state go (every X2 new epoch) */
    int abort_epoch = q->abort_flush; (void)abort_epoch;                          /* M1 (below): this flush is the abort-caused epoch change (ochk_x3.py flush(abort=True)) */
    q->stopped.rs = 0;
    q->stopped.ready = 0;
    q->stopped.permitted = 0;
    q->pause_resumed = 0;
    q->held_land_rs = 0;
    q->land_rest_seq = 0u;                                      /* every stream-epoch change (xe) clears the LAND latch explicitly, the accepted transition's own flush included */
    q->land_xe = 0u;
    q->land_xbits = 0u;
    if (q->abort_flush) {                                       /* r2:240 item 3: the flush hook asserts abort_moving at the abort-caused epoch change, on the OLD state (ochk_x3.py flush :206-209, X3Rc) */
        if (q->st == TP3_X3_ST_PLAY || q->st == TP3_X3_ST_PENDING || q->st == TP3_X3_ST_FOLLOW ||
            (q->drive ? !q->abort_ex_rest : (dbits(q->out_v) != 0ull || dbits(q->out_a) != 0ull)))   /* (X3Ki): in the drive stage the judge is the executor's rest before its tick (mark_abort_epoch); with drive = 0 it is the X3Kh test */
            cinc(q, TP3_X3_C_ABORT_MOVING);                     /* moving = PLAY, PENDING or FOLLOW, or the last output has v != +0.0 or a != +0.0; FAULT, REST and IDLE are not moving states */
        q->abort_flush = 0;
    }
    if (q->st != TP3_X3_ST_IDLE) cadd(q, TP3_X3_C_DEAD_ENTRIES, q->x2->qt - q->x2->qh);   /* X3R flush: qt - qh at every flush of a non-IDLE X3 */
    q->lat_valid = 0;
    q->lat_slot = 0;
    q->lat_ring = 0;                                            /* C10 */
    q->ffault = 0u;                                             /* C10: a flush ends the stop and with it the latched second fault */
    q->ffxe = 0;
    q->fcmask = 0u;                                             /* C10 r2 (P3): and the per-why latch of follow_continue */
    q->a1_why = 0u;                                             /* C9 r2 (A1): the FAULT-class why of an A1 latch and the stream-clock offset end with the stream */
    q->t_off = 0;
    q->internal_stop_n = 0u; q->out_fr = 0u; q->frame_req = 0;
    q->refuse_flag = 0;
    /* V-032 M1 (X3Ke; X3Re/X3Rf ochk_x3.py flush :232-236): the fault latch ends at an ABORT epoch. r2:105 (X3_FAULT "latched until an abort"), r2:245 ("X3 -> X3_FAULT until
       that epoch" = the new executor epoch that task's tpAbort opens), r2:131 rule 1 (fault_pending3 = "the fault latch at rest, s.3.5"). The gen-bump flush (resume, keep_state = 1) is NOT an
       abort epoch and keeps the latch (r2:259: X3 stays FAULT). Replaces a ("not cleared at a flush"), which V-032 M1 found to latch every later stop into FAULT. */
    if (abort_epoch) {
        q->fault_pending3 = 0;
        q->fault_why = 0u;
    }
    /* V-032 M2 (X3Ke; ochk_x3.py flush :237-240): abort_pending is the request "discard at rest" (r2:131 rule 1, r2:241 item 4, r2:238-239); an epoch change by any path IS that
       discard, so the request ends at EVERY flush (the abort flush, the gen-bump flush, an executor epoch change). Before: kept, and a later unrelated stop fired a spurious new_epoch_now. */
    q->abort_pending = 0;
    q->fk = 0u;
    if (!q->keep_state) {                                       /* a resume flush keeps REST / FAULT (r2 s.4.2 R2) */
        x3_st(q, TP3_X3_ST_IDLE);
        q->out_v = 0.0;                                         /* R-5 (F2): a flush that leaves X3 IDLE zeroes the last output v and a (x is kept), after the abort_moving assertion above; the resume flush that keeps REST / FAULT does not */
        q->out_a = 0.0;
    }
    if (q->drive) {                                             /*  (V52-1), FIRST clear site (the second is the WAIT entry in drive_step9): every flush, the resume flush included, empties both caches and
                                                                 * the verified bounds: with the cap every new stream reaches the same (qt, qh), so a cached PASS of the previous stream could otherwise be reused unchecked */
        q->teq_valid = 0;
        q->sc_valid = 0;
        q->verified_s1 = 0.0;                                   /* C6 (START gate): the epoch start: V := 0, verified_ok := 0 (this is the base code, unchanged), and the new per-epoch state of C4 / C13 / C14 */
        q->verified_ok = 0;
        q->teq_equal_ep = 0u;
        q->tcur_ok = 0;
        q->tcur_cv = 0u;
        q->tcur_sv = 0.0;
        q->teq_dead = 0;
        q->teq_cv = 0u;
        q->teq_sv = 0.0;
        q->dg_n = 0u;                                           /* A: the START decision record of the new epoch: nothing evaluated yet */
        q->dg_ws0 = 0u;
        q->dg_rs0 = 0u;
        q->dg_ns0 = 0u;                                         /* A */
        q->dg_mask = 0u;
        q->dg_teq = -1;
        q->dg_hit = 0;
        q->dg_at = TP3_X3_DG_NONE;
        q->dg_k = -1;
        q->dg_nlook = 0;
        q->dg_skip = 0;
        q->dg_cmp = 0;
        q->live_waits = 0u;
        q->live_n = 0u;
        q->live_raised = 0;
        q->refuse_wait = 0;                                   /* cleared at the flush */
        q->wait_ep = 0u;                                        /* the episode restarts */
        q->wait_raised = 0;
        q->ss_bad_prev = 0;
        if (!q->keep_state) {                                   /* a resume flush keeps REST / FAULT and so the snap that stands */
            q->rest_valid = 0;
            q->fb_from_stream = 0;
        }
    }
}

/* ------------------------------------------------------------------------------------------------ small helpers */
static int any_level(const tp3_x3 *q)                           /* START is withheld while hold, pause or abort is true or a fault is latched (X3R any_level) */
{
    return q->lv[TP3_X3_L_HOLD] || q->lv[TP3_X3_L_PAUSE] || q->lv[TP3_X3_L_ABORT] || q->st == TP3_X3_ST_FAULT;
}

static uint64_t newest_g(tp3_x3 *q, int *have)                  /* L = gidx of the newest committed entry of the active sid */
{
    tp3_x2 *p = q->x2;
    if (p->qt == 0u) { *have = 0; return 0u; }
    *have = 1;
    return slot_of(q, p->qt - 1u)->W[3];
}

/* the stored stop of checkpoint g: found by position (the gidx of one stream are consecutive) and verified by its keys (r2 s.2.3, rt-safety-audit class 8) */
static tp3_x2_slot *lookup(tp3_x3 *q, uint64_t g, uint64_t L)
{
    tp3_x2 *p = q->x2;
    uint64_t d;
    tp3_x2_slot *s;
    if (p->qt == 0u || g > L) return 0;
    d = L - g;
    if (d >= p->qt || d >= TP3_X2_PQ) return 0;
    s = slot_of(q, p->qt - 1u - d);
    if (s->W[3] != g || s->W[2] != s->m.sid || s->W[1] != q->xe || s->m.epoch != q->xe) return 0;
    return s;
}

static int meta_ok(const tp3_x2_slot *s)
{
    uint64_t m = TP3_X1_FNV0;
    m = tp3_x1_hash_word(m, dbits(s->m.anc[0])); m = tp3_x1_hash_word(m, dbits(s->m.anc[1])); m = tp3_x1_hash_word(m, dbits(s->m.anc[2]));
    m = tp3_x1_hash_word(m, dbits(s->m.end[0])); m = tp3_x1_hash_word(m, dbits(s->m.end[1])); m = tp3_x1_hash_word(m, dbits(s->m.end[2]));
    m = tp3_x1_hash_word(m, dbits(s->m.sumh));
    m = tp3_x1_hash_word(m, s->m.sid);
    m = tp3_x1_hash_word(m, s->m.spare);
    m = tp3_x1_hash_word(m, s->m.epoch);
    m = tp3_x1_hash_word(m, s->m.flags);
    m = tp3_x1_hash_word(m, s->W[11]);
    if (m != s->m.msum) return 0;
    if (!(tp3_isfinite(s->m.end[0]) && tp3_isfinite(s->m.end[1]) && tp3_isfinite(s->m.end[2]))) return 0;
    return 1;
}

int tp3_x3_parent_meta_ok(const tp3_x3 *q, const tp3_x2_slot *s)
{
    return q && q->sp.cfg_id == s->W[TP3_X1_W_CFG] && q->xe == s->m.epoch && meta_ok(s);
}

/* r2 s.2.3: the re-verification, pure; bound 11 + 2 (16 + 512) + 3 = 1,070 words (v15: a HEAD 11 + 20 + 1,024 + 3 = 1,058), caps tested first. 0 = good, 1 = STOPSUM. n2 is returned for the cache. */
static int reverify(const tp3_x3 *q, const tp3_x2_slot *s, uint64_t g, uint32_t *n2_out)
{
    uint32_t n1 = (uint32_t)(s->W[5] >> 32), n2 = (uint32_t)(s->W[6] & 0xFFFFFFFFull), k, nw;
    uint64_t h = TP3_X1_FNV0;
    *n2_out = n2;
    if (!(n1 <= TP3_X3_CAP_N1 && n2 <= TP3_X3_CAP_N2)) return 1;
    if ((s->W[5] & TP3_X1_F_HEAD) && n1 != 0u) return 1;       /* v15: a HEAD carries its record where a step's step words would be (X1 G1 refused n1 != 0 already) */
    if (!(s->W[1] == q->xe && s->m.epoch == q->xe && s->W[3] == g &&
          s->W[2] == s->m.sid && tp3_x1_flags(s->W[5]) == s->m.flags)) return 1;
    for (k = 0u; k <= 10u; k++) h = tp3_x1_hash_word(h, s->W[k]);
    nw = tp3_x1_bodyw(s->W[5], s->W[6]);                        /* v15: the body order of the hash (a HEAD's record first, from its compact place), then the identity words */
    for (k = 0u; k < nw; k++) h = tp3_x1_hash_word(h, s->W[tp3_x1_bodycopy(s->W[5], k)]);
    h = tp3_x1_hash_word(h, s->W[TP3_X1_W_CFG]);
    h = tp3_x1_hash_word(h, s->W[TP3_X1_W_JOB]);
    h = tp3_x1_hash_word(h, s->W[TP3_X1_W_PUB]);
    if (h != s->W[11]) return 1;
    return !meta_ok(s);
}

/* rid = the residual id of this exit (TP3_X3_C_A1_R_* 64 .. 73 or TP3_X3_C_R_* 80 .. 86), REQUIRED: counted here, in the drive stage only (the exit becomes kind FALLBACK there), so that the
 * module's FALLBACK edges equal the sum of the residual ids; with drive = 0 nothing new is counted (the kit's counters against the oracle do not move) */
static void to_fault_nostop(tp3_x3 *q, uint32_t why, unsigned rid)   /* r2 s.3.5, no stored stop; faults_raised counts too */
{
    q->internal_stop_n = 0u;
    cinc(q, TP3_X3_C_NOSTOP);
    cinc(q, TP3_X3_C_FALLBACK_CALLS);
    cinc(q, TP3_X3_C_FAULTS_RAISED);
    if (why != TP3_X3_FW_STOPSUM) cinc(q, TP3_X3_C_TRIG_FAULT);   /* AMENDMENT 1 / D10: r2 s.1.2 FAULT row (r2:116) lists trig_fault; a failed re-verification (STOPSUM) counted it at the latch already */
    rec(q, TP3_X3_K_FAULT, 0u, q->lat_valid ? q->lat_sid : q->x2->sid, q->lat_valid ? q->lat_g : 0u, 0u, 0u, 0u, why);
    x3_st(q, TP3_X3_ST_FAULT);
    if (q->drive) {                                             /* (X3Ki): a no-stop FAULT of a stream that was driving: no snap stands (kind FALLBACK from drive_final) */
        if (why == TP3_X3_FW_EXIT || why == TP3_X3_FW_NOSAMPLE) cinc(q, TP3_X3_C_DRIVE_EXIT_BAD);   /* word 31 low; the record's why tells the two apart */
        if (!q->fb_from_stream) cinc(q, rid);                   /* A: the residual id, counted only by the exit that turns fb_from_stream from 0 to 1 (the first cause stands; a second exit in the same FALLBACK counts none) */
        q->rest_valid = 0;
        q->fb_from_stream = 1;
    }
}

/* C10 / : a SECOND fault while a verified stored stop plays in FOLLOW continues that stop instead of the executor's fallback. follow_cont_ok = the drive stage (drive = 0, the shadow
 * stage and the reference, keeps the base class: to_fault_nostop; C10 r2 P1) with X3 in FOLLOW and the latched copy verified (lat_bad == 0). follow_continue counts the fault as to_fault_nostop does for
 * faults_raised and trig_fault (never NOSTOP, FALLBACK_CALLS, DRIVE_EXIT_BAD) and writes its FAULT record with its why, ONCE per why per stop (fcmask: FW_EXIT and FW_XE can both occur, a tick with two
 * whys writes two; a repeat of a why does nothing); FOLLOW_CONTINUES is counted once per stop (with the first why, which is latched in ffault). X3 stays FOLLOW and the copy keeps playing. `complete`
 * ends the stop as FAULT at rest. Constant time (C10 r2 P3). */
static inline int follow_cont_ok(const tp3_x3 *q)
{
    return q->drive && q->st == TP3_X3_ST_FOLLOW && q->lat_valid && q->lat_slot != 0 && q->lat_bad == 0;
}
static void follow_continue(tp3_x3 *q, uint32_t why)
{
    uint32_t bit = 1u << (why & 31u);                           /* why is 1 .. 12 */
    if (q->fcmask & bit) return;                                /* this why was already counted and recorded in this stop */
    q->fcmask |= bit;
    cinc(q, TP3_X3_C_FAULTS_RAISED);
    cinc(q, TP3_X3_C_TRIG_FAULT);                               /* why is never STOPSUM here (the copy verified), as to_fault_nostop counts it */
    rec(q, TP3_X3_K_FAULT, 0u, q->lat_sid, q->lat_g, 0u, 0u, 0u, why);
    if (!q->ffault) {                                           /* the first why of the stop */
        cinc(q, TP3_X3_C_FOLLOW_CONTINUES);
        { gr_revoke(q, TP3_X3_RV_FAULT); q->ffault = why; }
    }
}

/*  R-2 (E8r2 s.1.2, s.1.6): the transition of a true FAULT level at X3_REST or X3_IDLE: faults_raised +1, one FAULT record (kind 16, why 2 = FW_FORCED; G = rest_g at REST, 0 at IDLE, the G of the TRIG record
 * of the same tick), X3 = X3_FAULT. No trig_* count, no nostop, no fallback_calls, no sample; rest_ticks_since, lat and fol untouched. Constant time, no loop, no I/O. */
static void to_fault_level(tp3_x3 *q)
{
    cinc(q, TP3_X3_C_FAULTS_RAISED);
    rec(q, TP3_X3_K_FAULT, 0u, q->x2->sid, q->st == TP3_X3_ST_REST ? q->rest_g : 0u, 0u, 0u, 0u, TP3_X3_FW_FORCED);
    if (q->drive && q->st == TP3_X3_ST_REST) q->rest_valid = 1;   /* (X3Ki): REST -> FAULT by a level keeps the snap that stands (HOLD at rest_x); IDLE -> FAULT has none (kind NONE) */
    x3_st(q, TP3_X3_ST_FAULT);
}

static void abort_discard(tp3_x3 *q)                            /* r2 s.3.3: the record, the counter and then the epoch change (discard_fn) at once, inside the tick */
{
    int vz = dbits(q->out_v) == 0ull, az = dbits(q->out_a) == 0ull;
    int calm = (q->st == TP3_X3_ST_REST || q->st == TP3_X3_ST_IDLE);   /* AMENDMENT 1 / D7: r2 s.6.2:349 "bit2 X3 in REST or IDLE" (unchanged by the notes): FAULT is not REST */
    uint64_t b = (vz ? 1u : 0u) | (az ? 2u : 0u) | (calm ? 4u : 0u);
    cinc(q, TP3_X3_C_ABORT_DISCARDS);
    rec(q, TP3_X3_K_ADISC, 0u, q->x2->sid, q->rest_g, 0u, 0u, 0u, b);
    q->abort_pending = 0;
    q->abort_flush = (q->discard_fn != 0 || !q->drive) ? 1 : 0; /* abort_moving is no longer counted here; the flush hook (tp3_x3_flush) counts it on the old state.  m-3 (X3Ki, ruled  3): in the drive stage the flag is set only when a discard_fn will flush
                                                                 * in this call (the module sets none, so the real abort path at rest is mark_abort_epoch only); with drive = 0 the line is the X3Kh store 1 (`|| !q->drive`) */
    /*  (S-3): the flush is the LAST statement of the discard, as ochk_x3.py abort_discard :793 (`self.flush(n, abort=True)`): it runs inside the tick, so the
       check and the commits of step 8 and the START rule of step 9 of this tick see the flushed state (NOSTREAM: an old-stream entry completing now is refused ORPHAN, not
       STOPPING). Nothing of this tick reads X3 state that the flush resets after the call: the callers are `complete` (its last statement), the dup path (front = 0 follows)
       and the ABORT_EARLY mutant (the last statement of `latch`). */
    if (q->discard_fn) q->discard_fn(q->discard_ctx);
}

/* The executor and effect cursors have advanced through the last stop sample
 * before this view is read. A new READY requires a verified, non-LAND stop.
 * Preserve the cursor pair until START, even across a later command change. */
static int recoverable_rest(const tp3_x3 *q)
{
    /* The end of what is known (END without LAND: an open job whose path has not come yet, or a zero end) is a planned stop, as at the end of stock's queue; after late data (LATE) the machine
     * stands on a stored stop that was verified like every other. From both the job goes on. */
    const int own = q->lat_valid && !q->lat_bad && q->lat_slot == &q->lat_copy && !(q->lat_copy.m.flags & TP3_X1_F_LAND);
    return q->rest_reason == TP3_X3_RS_HOLD || q->rest_reason == TP3_X3_RS_PAUSE ||
        (own && (q->rest_reason == TP3_X3_RS_LATE || (q->rest_reason == TP3_X3_RS_END && q->lat_end)));
}

static void stopped_frontier(tp3_x3 *q)
{
    const tp3_x3_exv *v = q->exv;
    const tp3_x2_slot *e = q->lat_slot;
    if (!q->drive || !v || !q->x1->scout_enabled ||
        q->st != TP3_X3_ST_REST || !q->rest_valid || !q->rest_seq ||
        !recoverable_rest(q) ||
        !q->lat_valid || q->lat_bad || !e || (e->m.flags & TP3_X1_F_LAND) ||
        !e->W[TP3_X1_W_JOB] || !e->W[TP3_X1_W_PUB] ||
        e->m.epoch != q->xe || e->m.sid != q->lat_sid ||
        e->W[TP3_X1_W_CFG] != q->sp.cfg_id || e->m.spare != dbits(q->rest_x) ||
        (q->rest_reason == TP3_X3_RS_END && v->zero_pose_rs != q->rest_seq) ||
        !v->queued || v->effects < v->move || v->effects - v->move > 1u ||
        dbits(v->x_s) != dbits(q->rest_x) || dbits(v->x_v) || dbits(v->x_a) ||
        v->faulted || v->fault_pending || v->pose_held || v->land_active ||
        v->tap_active || q->ffault || q->fault_pending3 || q->abort_pending ||
        q->lv[TP3_X3_L_ABORT] || q->lv[TP3_X3_L_FAULT] || q->drv_req) {
        q->stopped.ready = 0;
        q->stopped.permitted = 0;
        return;
    }
    if (!q->stopped.rs) {
        if (q->rest_reason == TP3_X3_RS_END)
            memcpy(q->stopped.pose, v->zero_pose, sizeof q->stopped.pose);
        q->stopped.ready = 1;
        q->stopped.rs = q->rest_seq;
        q->stopped.xe = q->xe;
        q->stopped.cfg = q->sp.cfg_id;
        q->stopped.job = e->W[TP3_X1_W_JOB];
        q->stopped.sid = e->m.sid;
        q->stopped.proof = e->W[11];
        q->stopped.pos = dbits(v->x_s);
        q->stopped.move = v->move;
        q->stopped.effects = v->effects;
        q->stopped.latch = e->W[4] >> 16;
    }
    if ((q->rest_reason == TP3_X3_RS_END &&
         memcmp(q->stopped.pose, v->zero_pose, sizeof q->stopped.pose)) ||
        v->move != q->stopped.move || v->effects != q->stopped.effects ||
        q->rest_seq != q->stopped.rs || q->xe != q->stopped.xe ||
        q->sp.cfg_id != q->stopped.cfg || e->m.sid != q->stopped.sid ||
        e->W[TP3_X1_W_JOB] != q->stopped.job || e->W[11] != q->stopped.proof) {
        q->stopped.ready = 0;
        q->stopped.permitted = 0;
    }
    /* The motion report is invalid during a hold, inhibit or pause. Its
     * first valid unheld sample gets a fresh count. A PAUSE additionally
     * needs tpResume for this stopping episode. */
    if (q->lv[TP3_X3_L_HOLD] || q->lv[TP3_X3_L_PAUSE])
        q->stopped.latch = q->x1->latch;
    q->stopped.permitted = q->stopped.ready && !any_level(q) && v->dir > 0 &&
        q->x1->command_valid && q->x1->latch > q->stopped.latch &&
        (q->rest_reason != TP3_X3_RS_PAUSE || q->pause_resumed);
}

/* ------------------------------------------------------------------------------------------------ the commit gates (r2 s.2.5, s.4.3, s.4.4) */
int tp3_x3_gate_head(struct tp3_x3 *q, tp3_x2 *p, tp3_x1 *x)
{
    uint64_t sid = x->W[2], g = x->W[3], bg;
    double dx, dv, da, big;
    (void)p;
    gr_revoke(q, TP3_X3_RV_HEAD);                              /* v14 R9: a HEAD can open a stream with another sid: revoked before X2 may commit it */
    const uint64_t *record = &x->W[TP3_X1_PRECOPY];
    if (record[TP3_X1_PR_TAG] == TP3_X1_REST_TAG &&
        !(q->drive && x->scout_enabled && q->st == TP3_X3_ST_REST &&
          recoverable_rest(q))) {
        cinc(q, TP3_X3_C_REFUSE_RESUMESTATE);
        rec(q, TP3_X2_K_REFUSE, 0u, sid, g, 0u, 0u, x->flags, TP3_X3_R_RESUMESTATE);
        return TP3_X3_R_RESUMESTATE;
    }
    if (q->st == TP3_X3_ST_IDLE) return 0;                      /* no play state: X2's own gates */
    if (q->st != TP3_X3_ST_REST) {                              /* PENDING, FOLLOW, PLAY, FAULT: NOTREST before X2's PENDING */
        cinc(q, TP3_X3_C_REFUSE_NOTREST);
        rec(q, TP3_X2_K_REFUSE, 0u, sid, g, 0u, 0u, (uint64_t)x->flags, TP3_X3_R_NOTREST);
        rec(q, TP3_X3_K_GATE, 0u, sid, g, dbits(x->anc[0]), dbits(q->rest_x), dbits(0.0), 1u);
        return TP3_X3_R_NOTREST;
    }
    if (q->drive && x->scout_enabled && x->W[TP3_X1_W_JOB] &&
        (q->rest_reason == TP3_X3_RS_ABORT || q->rest_reason == TP3_X3_RS_FAULT ||
         q->abort_pending || q->fault_pending3 || q->ffault || q->drv_req)) {
        cinc(q, TP3_X3_C_REFUSE_RESUMESTATE);
        rec(q, TP3_X2_K_REFUSE, 0u, sid, g, 0u, 0u, x->flags, TP3_X3_R_RESUMESTATE);
        return TP3_X3_R_RESUMESTATE;
    }
    if (q->drive && x->scout_enabled && (x->W[TP3_X1_W_JOB] || q->stopped.rs) &&
        recoverable_rest(q)) {
        if (record[TP3_X1_PR_TAG] != TP3_X1_REST_TAG ||
            record[TP3_X1_PR_PARENT] != q->stopped.sid ||
            record[TP3_X1_PR_JOIN] != q->stopped.rs ||
            record[TP3_X1_PR_PARENT_HASH] != q->stopped.proof ||
            !q->stopped.ready || !q->exv || !q->lat_slot ||      /* may it start now, with the newest command and no hold: asked where it starts (drive_step9). One that came too late waits there until the next one replaces it (tp3_prod.c start_dead) */
            !q->stopped.rs || q->rest_seq != q->stopped.rs ||
            q->xe != q->stopped.xe || q->sp.cfg_id != q->stopped.cfg ||
            q->exv->move != q->stopped.move || q->exv->effects != q->stopped.effects ||
            sid <= q->stopped.sid || x->W[1] != q->stopped.xe ||
            x->W[TP3_X1_W_CFG] != q->stopped.cfg ||
            x->W[TP3_X1_W_JOB] != q->stopped.job || q->lat_slot->W[11] != q->stopped.proof ||
            x->W[7] != dbits(bitsd(q->stopped.pos) - fr_way(q, x->W[5])) || x->W[8] || x->W[9] ||
            record[TP3_X1_PR_ACT] != q->stopped.move) {
            cinc(q, TP3_X3_C_REFUSE_RESUMESTATE);
            rec(q, TP3_X2_K_REFUSE, 0u, sid, g, 0u, 0u, x->flags, TP3_X3_R_RESUMESTATE);
            return TP3_X3_R_RESUMESTATE;
        }
    }
    dx = fabs(x->anc[0] - (q->rest_x - fr_way(q, x->W[5])));
    dv = fabs(x->anc[1]);
    da = fabs(x->anc[2]);
    if (tp3_isfinite(dx) && tp3_isfinite(dv) && tp3_isfinite(da)) {   /* max(|dx|, |dv|, |da|) as a double, the canonical NaN if one is not finite */
        big = dx;
        if (dv > big) big = dv;
        if (da > big) big = da;
        bg = dbits(big);
    } else {
        bg = TP3_X3_NANBITS;
    }
    if (!((dx <= 1e-9) && (dv <= 1e-6) && (da <= 1e-3))) {      /* r2 s.4.3 item 2, fail-closed (NaN fails) */
        cinc(q, TP3_X3_C_REFUSE_RESUMESTATE);
        rec(q, TP3_X2_K_REFUSE, 0u, sid, g, 0u, 0u, (uint64_t)x->flags, TP3_X3_R_RESUMESTATE);
        rec(q, TP3_X3_K_GATE, 0u, sid, g, dbits(x->anc[0]), dbits(q->rest_x), bg, 2u);
        return TP3_X3_R_RESUMESTATE;
    }
    rec(q, TP3_X3_K_GATE, 0u, sid, g, dbits(x->anc[0]), dbits(q->rest_x), bg, any_level(q) ? 3u : 0u);   /* 3 = committed while a stop level is true */
    return 0;
}

int tp3_x3_gate_step(struct tp3_x3 *q, tp3_x2 *p, tp3_x1 *x)
{
    if (p->st == TP3_X2_ST_ACTIVE && (q->st == TP3_X3_ST_PENDING || q->st == TP3_X3_ST_FOLLOW || q->st == TP3_X3_ST_REST || q->st == TP3_X3_ST_FAULT)) {
        cinc(q, TP3_X3_C_REFUSE_STOPPING);
        rec(q, TP3_X2_K_REFUSE, 0u, x->W[2], x->W[3], 0u, 0u, (uint64_t)x->flags, TP3_X3_R_STOPPING);
        return TP3_X3_R_STOPPING;
    }
    return 0;
}

void tp3_x3_refused(struct tp3_x3 *q)                           /* M-3, step 9: after the hook; acted on at step 4 of the next tick */
{
    if (q->st == TP3_X3_ST_PLAY) {
        q->refuse_flag = 1;
        q->refuse_n = q->x2->n;
    } else if (q->drive && q->x2->st == TP3_X2_ST_WAIT) {       /* (X3Ki): a step refused in WAIT is never silent: step 9 of this tick reads refuse_wait (hold), the module raises the drive FAULT level for code 2; cleared at the flush */
        q->refuse_wait = 1;
        cinc(q, TP3_X3_C_TRIG_REFUSE);
        if (!q->drv_req) q->drv_req = TP3_X3_DQ_REFUSED;        /* the first code of the tick wins */
    }
}

/* ------------------------------------------------------------------------------------------------ (X3Ki): the drive helpers. Every function from here to drive_step9 is called only behind `q->drive` (or from the drive-only hooks tp3_x3_cover_wait / tp3_x3_wait_cap, which return 0 first). */
/* A2: X3_PIECE_NONE is defined in tp3_x3.h now (same value 0), so that tp3mod.c can assert it against TP3_PIECE_NONE */

/* the executor is moving at speed under a stream: the last drive kind was STREAM and its (v, a) are not numerically 0 (a NaN counts as moving: fail closed) */
static int drive_at_speed(const tp3_x3 *q)
{
    const tp3_x3_exv *v = q->exv;
    if (!q->drive || v == 0 || q->drv.kind != TP3_X3_DK_STREAM) return 0;
    return !(fabs(v->x_v) <= 1e-12 && fabs(v->x_a) <= 1e-12);
}

static int at_internal_rest(const tp3_x3 *q)
{
    const tp3_x3_exv *v = q->exv;
    return v && !v->land_active && dbits(v->x_s) == dbits(q->internal_stop_s) &&
           dbits(v->x_v) == 0u && dbits(v->x_a) == 0u;
}

static void internal_stop_fault(tp3_x3 *q, uint32_t why)
{
    q->internal_stop_n = 0u;
    if (!at_internal_rest(q)) {
        to_fault_nostop(q, why, TP3_X3_C_R_END_GATE);
        return;
    }
    if (q->x2->st == TP3_X2_ST_ACTIVE) tp3_x2_end(q->x2, TP3_X2_E_REFUSED);
    gr_revoke(q, TP3_X3_RV_OUT);                                /* v14 R7: the rest position changes */
    q->rest_x = q->internal_stop_s;
    q->rest_valid = 1;
    x3_st(q, TP3_X3_ST_FAULT);
    cinc(q, TP3_X3_C_FAULTS_RAISED);
    rec(q, TP3_X3_K_FAULT, 0u, q->x2->sid, q->internal_stop_g, 0u, 0u, 0u, why);
}

/* leaving the stream at an exit that X3Kh answers with IDLE. With drive = 0 this is `q->st = IDLE` (X3Kh); in the drive stage, at speed, it is a FAULT without stored stop (FW_EXIT, kind FALLBACK). */
static void exit_idle(tp3_x3 *q, unsigned rid)                  /* rid = the residual id of the at-speed FAULT (required) */
{
    if (q->internal_stop_n) internal_stop_fault(q, TP3_X3_FW_EXIT);
    else if (drive_at_speed(q)) to_fault_nostop(q, TP3_X3_FW_EXIT, rid);
    else {
        x3_st(q, TP3_X3_ST_IDLE);
        if (q->drive) { q->rest_valid = 0; q->fb_from_stream = 0; }   /* A4 (V57-1): IDLE holds no stale rest position or fallback (a later FAULT level at IDLE gives kind NONE); drive stage only */
    }
}

/*  / ruling 1 of the notes (A12, by a byte copy): the executor's piece ring is read ONLY by xp_at, which copies the head of a tp3_xpiece into a local tp3_x3_xp (tp3_x3_xp = the head of tp3_xpiece: s0, s1, then tp3_piece's kind and stop_end; stride = sizeof(tp3_xpiece)). tp3_exec.h needs
 * posemath, which the harness build line cannot reach, and r3 N-9 allows only five base edits, so the type is mirrored here and tp3mod.c asserts the offsets at compile time. X3 never writes the ring.
 * Aliasing (A12): the ring is read only by this byte copy (sizeof(tp3_x3_xp) bytes into a local, returned by value); no lvalue of the mirror type designates a tp3_xpiece, so this read needs neither -fno-strict-aliasing nor the absence of LTO.
 * The ring is WRITTEN in tp3_exec.c (adoption, retire); the reads of one tick see the state the executor left at the end of its previous tick (the module builds the view before tp3_x3_tick). No division: the ring index is one conditional subtract (pc_ok bounds pc_head and j). */
static inline tp3_x3_xp xp_at(const tp3_x3_exv *v, int j)       /* A12: by value (was: const tp3_x3_xp *) */
{
    tp3_x3_xp r;                                                /* A12 */
    int ix = v->pc_head + j;
    if (ix >= v->pc_cap) ix -= v->pc_cap;
    __builtin_memcpy(&r, (const unsigned char *)v->pc + (unsigned long)ix * (unsigned long)v->pc_stride, sizeof r);   /* A12: the byte copy (the compiler's builtin: no header); unsigned long, not size_t: no header beyond the RT ones is needed */
    return r;                                                   /* A12 */
}
static inline int pc_ok(const tp3_x3_exv *v)                    /* fail closed on a view that cannot be walked */
{
    return v->pc != 0 && v->pc_stride >= (unsigned)sizeof(tp3_x3_xp) && v->pc_cap > 0 && v->pc_cap <= (int)TP3_MAX_PIECES && v->pc_head >= 0 && v->pc_head < v->pc_cap && v->npc >= 0 && v->npc <= v->pc_cap;
}

int tp3_x3_internal_stop(tp3_x3 *q, double s)
{
    const tp3_x3_exv *v = q->exv;
    if (!(q->drive && q->st == TP3_X3_ST_PLAY && q->x2->P == TP3_X3_GRID && q->x2->P_now == TP3_X3_GRID &&
          v && v->dir > 0 && !v->gov_wait && !v->faulted && !v->fault_pending && !v->pose_held && !v->land_active &&
          q->verified_ok && s <= q->verified_s1 && dbits(s) == dbits(v->prev_s1) && pc_ok(v) && v->npc > 0)) return 0;
    tp3_x3_xp piece = xp_at(v, v->npc - 1);
    return piece.kind != X3_PIECE_NONE && piece.stop_end == 1 && dbits(piece.s1) == dbits(s);
}

static inline int rel_ok(double a, double b)                    /* |a - b| <= 1e-12 of the larger magnitude (0 against 0 passes; NaN fails) */
{
    double ma = fabs(a), mb = fabs(b), m = ma > mb ? ma : mb;
    if (a - a != 0.0 || b - b != 0.0) return 0;                 /* a non-finite operand (+Inf, -Inf, NaN) never compares equal: Inf <= 1e-12 * Inf was true; no libm */
    return fabs(a - b) <= 1e-12 * m;
}

/*  (TEQ-M): the span of ONE cell against the look regions that start at k. The planner cuts a cell into several chunks (L_max, tp3planner.c), each chunk adds its own
 * region, so a cell can stand over several consecutive regions that carry the same limits. Returns 0: the run k .. *km ends at the cell's s1 (within 1e-9) and every region of it has BIT-EQUAL V, A, J to region k;
 * *rs1 = the end of the run. The 1:1 case (the end of region k is already the cell's s1) is the first test and returns as before. 1: the run reaches the end of look (prev_s1) short of the cell: the cell is only PARTLY
 * adopted (the caller treats it as not adopted yet). 2: BAD (the run ends beyond the cell: the cell is finer than the regions; a region with other limits; a non-ascending look). The extension runs ONLY while the run is
 * short of the cell's end. look is contiguous and ascending by adoption (tp3_chunk_validate: s0 == prev_s1 exact), so the end of region m is look[m + 1].s0. BOUND: m only moves forward, <= nlook <= 64 steps in all. */
static inline int teq_span(const tp3_x3_exv *v, int k, double s1, int *km, double *rs1)
{
    int m = k;
    double e = (m + 1 < v->nlook) ? v->look[m + 1].s0 : v->prev_s1;
    if (s1 - s1 != 0.0) return 2;                               /* a cell end that is not finite (Inf, NaN) stays BAD, as before the merge (no libm) */
    for (;;) {                                                  /* BOUND: m only moves forward, <= nlook */
        if (fabs(s1 - e) <= 1e-9) { *km = m; *rs1 = e; return 0; }
        if (!(e < s1)) return 2;                                /* the run ends beyond the cell (NaN included) */
        if (m + 1 >= v->nlook) return 1;                        /* e = prev_s1 < s1: only partly adopted */
        if (!(v->look[m + 1].s0 > v->look[m].s0)) return 2;     /* non-ascending look */
        if (dbits(v->look[m + 1].V) != dbits(v->look[k].V) || dbits(v->look[m + 1].A) != dbits(v->look[k].A) || dbits(v->look[m + 1].J) != dbits(v->look[k].J)) return 2;
        if (v->look2 == 0 || dbits(v->look2[m + 1].V) != dbits(v->look2[k].V) || dbits(v->look2[m + 1].A) != dbits(v->look2[k].A) || dbits(v->look2[m + 1].J) != dbits(v->look2[k].J)) return 2;   /* the band-2 set of every region of the run must be bit-equal too (band 2 is the planner's per-move set, not a function of V, A, J); no look2 in the view: not verifiable, BAD */
        m++;
        e = (m + 1 < v->nlook) ? v->look[m + 1].s0 : v->prev_s1;
    }
}

/*  TABLE-EQ over the window [x1.base, x1.top) (<= TP3_X1_WIN = 2048 cells; 1024 in v12, 256 up to v11) against look[0 .. nlook) (<= 64 regions) by ONE pointer k ( 6): a cell entirely behind the first region (s1 <= look[0].s0 + 1e-9) is skipped (a resume
 * keeps retired regions out of the window); the first other cell with s0 >= prev_s1 is not adopted yet and ENDS the walk (C1, START gate: PASS if at least one cell was compared, else wait); a covered cell is compared with region k (s0 and s1 within 1e-9, V, A, J within 1e-12 relative; the region's s1 is
 * look[k + 1].s0, the last region's is prev_s1); a covered cell without a region, or one that differs, is BAD (table_eq_bad, once per pass). At least one cell must have been compared, else the result is wait (never a pass on nothing).
 * Result 0 pass / 1 wait / 2 bad. A pass sets V = max(V, the s1 of the last matched region) (C2) and verified_ok = 1 and defines or advances the cursor (cv = the first cell not compared, sv = its s0, C4); a wait leaves verified_ok and V as they are (C2:
 * verified_ok falls only on a BAD); a bad sets verified_ok = 0. Cached by (base, top, nlook, prev_s1 bits), with the cursor of the entry (C4); the flush and the WAIT entry clear the cache. Runs only while X2 is WAIT (drive_step9), as the
 * pre-START gate; after START the compare is teq_step's (C3: no vfrozen). Bound: TP3_X1_WIN = 2048 cell iterations (1024 in v12, 256 up to v11), each <= 12 loads / compares; no division. */
static void teq_cache(tp3_x3 *q, int res)                       /* the TABLE-EQ cache entry for the current (base, top, nlook, prev_s1) with result res (0 pass / 1 wait / 2 bad) and the cursor as it stands */
{
    const tp3_x3_exv *v = q->exv;
    const tp3_x1 *x = q->x1;
    q->teq_valid = 1;
    q->teq_res = res;
    q->teq_base = x->base;
    q->teq_top = x->top;
    q->teq_nlook = v->nlook;
    q->teq_prev_bits = dbits(v->prev_s1);
    q->teq_cv = q->tcur_cv;                                     /* C4: the cache stores (cv, sv) */
    q->teq_sv = q->tcur_sv;
}

static int teq_eval(tp3_x3 *q)
{
    const tp3_x3_exv *v = q->exv;
    const tp3_x1 *x = q->x1;
    uint64_t pb = dbits(v->prev_s1), c = 0u;
    double last_s1 = 0.0;
    unsigned n, cmp = 0u, neq = 0u;
    int k = 0, res = 0, open = 0, at = TP3_X3_DG_PASS;          /* open = the walk ended at a cell that is not adopted yet (C1); at = A: where the walk ended (dg_at) */
    if (q->teq_valid && q->teq_base == x->base && q->teq_top == x->top && q->teq_nlook == v->nlook && q->teq_prev_bits == pb) {
        if (q->teq_res == 0 && !q->tcur_ok) {                   /* C4: a cache hit at START with the cursor undefined takes the cursor of the entry (not reachable while the flush clears both; kept as the spec's "cache stores (cv, sv)") */
            q->tcur_cv = q->teq_cv;
            q->tcur_sv = q->teq_sv;
            q->tcur_ok = 1;
        }
        q->dg_teq = q->teq_res;                                 /* A: the cached result; dg_at .. dg_rs0 stay those of the walk that made the entry (the same key, the same view) */
        q->dg_hit = 1;
        return q->teq_res;
    }
    q->dg_hit = 0;                                              /* A: a new walk: its record starts empty (no comparison reached) */
    q->dg_cmp = 0;
    q->dg_k = -1;
    q->dg_skip = 0;
    q->dg_nlook = v->nlook;
    q->dg_ws0 = 0u;
    q->dg_rs0 = 0u;
    q->dg_ns0 = 0u;                                             /* A */
    if (v->nlook <= 0 || x->top == x->base) {
        res = 1;                                                /* nlook = 0 or an EMPTY window is not a pass */
        at = TP3_X3_DG_EMPTY;
    } else {
        uint64_t past = x->base, hi = x->top;                   /* the first row that is not wholly behind the first region: the rows are contiguous and ascending (tp3_x1.c checks every one), and most of the window of a ring job is past */
        while (past < hi) {                                     /* BOUND: 12 halvings of at most TP3_X1_WIN = 2048 rows */
            const uint64_t mid = past + (hi - past) / 2u;
            const tp3_x1_cw *w = &x->cw[mid & (TP3_X1_WIN - 1u)];
            if (w->s1 - cw_way(v, w) <= v->look[0].s0 + 1e-9) past = mid + 1u;
            else hi = mid;
        }
        for (c = past, n = 0u; c != x->top && n < TP3_X1_WIN; c++, n++) {   /* BOUND: TP3_X1_WIN = 2048 cells (1024 in v12, 256 up to v11); it ends at the first row that is not adopted yet, at most TP3_MAX_REGIONS rows on */
            const tp3_x1_cw *w = &x->cw[c & (TP3_X1_WIN - 1u)];
            double rs1 = 0.0; const double ws0 = w->s0 - cw_way(v, w), ws1 = w->s1 - cw_way(v, w);
            const tp3_region *r;
            int sp, km = 0, eq;
            if (!(ws0 < v->prev_s1)) { open = 1; if (cmp == 0u) at = TP3_X3_DG_OPEN; break; }   /* C1: not adopted yet: the walk ends here (PASS below when a cell matched, else wait) */
            if (cmp == 0u) {
                /*  A ( A),  ( A): align the initial region index with the first covered cell. A region retained behind it (the finished rapid of an exact
                 * LAND, in one region or several) ends at or before the cell's start (the next region starts at or before w->s0 + 1e-9, the comparison's own tolerance): it is history,
                 * not part of this table. Skip whole such regions; never a region that reaches beyond that point (a NaN compares false: no skip, the comparison below decides, fail closed).
                 * The cell boundary alone decides ( A): the executor position is not an operand here; START-STATE judges it after a TABLE-EQ pass. k + 1 < nlook keeps k < nlook
                 * (the last region is never left). BOUND: k only moves forward, < nlook <= TP3_MAX_REGIONS = 64 steps, once per walk (cmp is 0 only before the first comparison, which
                 * either passes (cmp + 1) or ends the walk); one load, one add and one compare a step; no division, no allocation. */
                while (k + 1 < v->nlook && v->look[k + 1].s0 <= ws0 + 1e-9) k++;
                q->dg_skip = k;
            }
            if (k >= v->nlook) { res = 2; at = TP3_X3_DG_NOREG; break; }   /* below prev_s1 and no region left: the table and the executor disagree */
            r = &v->look[k];
            eq = fabs(ws0 - r->s0) <= 1e-9 && rel_ok(w->V, r->V) && rel_ok(w->A, r->A) && rel_ok(w->J, r->J);   /* the existing comparison, unchanged; its value is kept for the record */
            if (cmp == 0u || !eq) {                             /* A: the operands as evaluated: the first compared pair, or the pair that failed */
                q->dg_cmp = 1;
                q->dg_k = k;
                q->dg_ws0 = dbits(ws0);
                q->dg_rs0 = dbits(r->s0);
                q->dg_ns0 = (k + 1 < v->nlook) ? dbits(v->look[k + 1].s0) : 0u;   /* A: the start word of the next region (the alignment's operand), 0 when there is none */
            }
            if (!eq) { res = 2; at = TP3_X3_DG_NEQ; break; }
            sp = teq_span(v, k, ws1, &km, &rs1);                /* the cell over ONE region (as before) or over a run of regions with the same limits */
            if (sp == 2) { res = 2; at = TP3_X3_DG_SPAN; break; }
            if (sp == 1) { open = 1; if (cmp == 0u) at = TP3_X3_DG_PART; break; }   /* only partly adopted: not adopted yet (the walk ends, never BAD) */
            last_s1 = rs1;
            cmp++;
            k = km + 1;
            if (!q->tcur_ok || c >= q->tcur_cv) neq++;          /* C4: TEQ_EQUAL counts a cell once: only those at or beyond the cursor (the walk restarts at base) */
        }
        if (res == 0 && !open && c != x->top) { res = 2; at = TP3_X3_DG_LONG; }   /* a window longer than its bound cannot be: fail closed (C1: a walk that ended at a not adopted cell (open) is not this case) */
        if (res == 0 && cmp == 0u) { res = 1; if (at == TP3_X3_DG_PASS) at = TP3_X3_DG_NOCMP; }   /* nothing was compared: wait (OPEN / PART keep their own code) */
    }
    q->dg_at = at;
    q->dg_teq = res;
    if (res == 2) {
        cinc(q, TP3_X3_C_TABLE_EQ_BAD);
        q->verified_ok = 0;                                     /* C2: verified_ok falls only on a BAD, never on a wait */
    } else if (res == 0) {
        if (!q->tcur_ok || last_s1 > q->verified_s1) q->verified_s1 = last_s1;   /* C2: V := max(V, last_s1) (the first pass of the epoch sets it) */
        q->verified_ok = !q->teq_dead;                          /* C13: after a latched mismatch in this epoch a pass does not re-open the gate (START stays withheld, fail closed) */
        if (neq != 0u) {
            cadd(q, TP3_X3_C_TEQ_EQUAL, neq);
            q->teq_equal_ep += neq;
        }
        if (!q->tcur_ok || c > q->tcur_cv) {                    /* C4: the START pass defines the cursor; a later pass only moves it forward */
            q->tcur_cv = c;
            q->tcur_sv = (c != x->top) ? x->cw[c & (TP3_X1_WIN - 1u)].s0 - cw_way(v, &x->cw[c & (TP3_X1_WIN - 1u)]) : last_s1;   /* the s0 of the first cell not compared; no such cell yet: the end of the last compared region (cells are contiguous) */
            q->tcur_ok = 1;
        }
    }
    teq_cache(q, res);
    return res;
}

/* C13 (START gate): the TABLE-EQ mismatch latch, taken by teq_step on a cell that differs from its region (after TABLE_EQ_BAD +1) or on a lost cursor (after TEQ_CURSOR +1). verified_ok := 0 FIRST, so start_check and the cover test fail closed from
 * the next evaluation on; teq_dead stops teq_step (one latch per epoch); TEQ_LATCH +1. Then by the X3 state:
 *   IDLE with X2 WAIT: the existing pre-START gate: the cache entry is set to BAD, so teq_eval answers 2 (G_TEQ) and START is withheld (and the supervisor of the notes counts it); no drive request;
 *   PLAY: refuse_flag, exactly as tp3_x3_refused does (refuse_n = this tick): the next tick's step 4 latches class REFUSE at the stream time of this tick, the stored stop plays, FAULT at rest;
 *   PENDING / FOLLOW / REST, and IDLE with X2 in NOSTREAM / ENDED (X3 state IDLE there): drv_req = TP3_X3_DQ_TEQ, the first code of the tick wins (the module raises the drive FAULT level, FAULT at rest);
 *   FAULT: counted only.
 * Constant time, no loop. */
static void teq_latch(tp3_x3 *q)
{
    tp3_x2 *p = q->x2;
    q->verified_ok = 0;
    q->teq_dead = 1;
    cinc(q, TP3_X3_C_TEQ_LATCH);
    if (q->st == TP3_X3_ST_FAULT) return;
    if (q->st == TP3_X3_ST_PLAY) {
        q->refuse_flag = 1;
        q->refuse_n = p->n;
    } else if (q->st == TP3_X3_ST_IDLE && p->st == TP3_X2_ST_WAIT) {
        teq_cache(q, 2);
        q->dg_at = TP3_X3_DG_LATCH;                             /* A: the BAD entry came from teq_step's latch, not from a teq_eval walk */
        q->dg_cmp = 0;                                          /* A ( A): no teq_eval pair belongs to the latch: pair, index and cmp are cleared (the line prints 0 words) */
        q->dg_k = -1;
        q->dg_ws0 = 0u;
        q->dg_rs0 = 0u;
        q->dg_ns0 = 0u;
    } else if (!q->drv_req) {
        q->drv_req = TP3_X3_DQ_TEQ;
    }
}

/* C4 / C5 / C16 (START gate): teq_step, once per tick from tp3_x3_tick just before split_out, in every X2 state, only with the drive stage and a view. It continues the compare that teq_eval started (the cursor) so that V (verified_s1) grows
 * with the executor's adoption after START too: at most K_T = TP3_X3_K_T = 16 compares a tick, each the compare of teq_eval's cell loop (s0 and s1 within 1e-9, V, A, J within 1e-12 relative; the region's s1 is look[k + 1].s0, the last
 * region's is prev_s1). The cursor is (cv, sv): cv the first window cell not compared, sv its s0; it is re-located by s0 every tick: a forward scan of look[] for the first region with s0 >= sv - 1e-9 (look[] is the executor's window and moves),
 * then ONE pointer k as in teq_eval. A cell entirely behind the first region is skipped (as teq_eval); the first cell with s0 >= prev_s1 is not adopted yet: the walk stops there and V waits (V lags, never runs ahead); a covered cell with no
 * region, or one that differs, is BAD: TABLE_EQ_BAD +1 and the C13 latch. cv below x1.base (the cell was evicted), or beyond x1.top: fail closed, TEQ_CURSOR +1 and the latch. A tick that used all K_T compares and left an adopted cell counts
 * TEQ_KT_CAP. V := max(V, the s1 of the last cell compared equal); TEQ_EQUAL and teq_equal_ep count the cells. After a latch teq_step does nothing until the flush; with no cursor yet (no pass in this epoch) it does nothing (V = 0).
 * BOUND: the look scan <= nlook <= TP3_MAX_REGIONS = 64 steps; the cell loop <= TP3_X1_WIN = 2048 iterations (1024 in v12, 256 up to v11) (skipped cells) and <= K_T = 16 compares (<= 12 loads / compares each); no division, no allocation. */
static void teq_step(tp3_x3 *q)
{
    const tp3_x3_exv *v = q->exv;
    const tp3_x1 *x = q->x1;
    uint64_t c;
    double last_s1 = 0.0, sv;
    unsigned n, cmp = 0u;
    int k, nlook = v->nlook, bad = 0;
    if (!q->tcur_ok || q->teq_dead) return;
    c = q->tcur_cv;
    if (c < x->base || c > x->top) {                            /* the cell the cursor stands on is gone from the window (or the window was reset under it): fail closed */
        cinc(q, TP3_X3_C_TEQ_CURSOR);
        teq_latch(q);
        return;
    }
    if (c == x->top || nlook <= 0 || nlook > (int)TP3_MAX_REGIONS) return;   /* no new cell, or no adopted region (a view beyond its bound is not walked): V waits */
    sv = q->tcur_sv;
    for (k = 0; k < nlook && v->look[k].s0 < sv - 1e-9; k++) {}   /* BOUND: nlook <= 64; re-locate the region of the cursor cell by s0 */
    for (n = 0u; c != x->top && n < TP3_X1_WIN && cmp < TP3_X3_K_T; c++, n++) {   /* BOUND: TP3_X1_WIN = 2048 cells (1024 in v12, 256 up to v11), K_T = 16 compares */
        const tp3_x1_cw *w = &x->cw[c & (TP3_X1_WIN - 1u)];
        double rs1 = 0.0; const double ws0 = w->s0 - cw_way(v, w), ws1 = w->s1 - cw_way(v, w);
        const tp3_region *r;
        int sp, km = 0;
        if (ws1 <= v->look[0].s0 + 1e-9) continue;              /* behind the first region */
        if (!(ws0 < v->prev_s1)) break;                         /* not adopted yet: V waits */
        if (k >= nlook) { bad = 1; break; }                     /* below prev_s1 and no region left: the table and the executor disagree */
        r = &v->look[k];
        if (!(fabs(ws0 - r->s0) <= 1e-9 && rel_ok(w->V, r->V) && rel_ok(w->A, r->A) && rel_ok(w->J, r->J))) { bad = 1; break; }
        sp = teq_span(v, k, ws1, &km, &rs1);                    /* the cell over ONE region (as before) or over a run of regions with the same limits */
        if (sp == 2) { bad = 1; break; }
        if (sp == 1) break;                                     /* only partly adopted: V waits (never BAD) */
        last_s1 = rs1;
        cmp++;
        k = km + 1;
    }
    if (cmp != 0u) {                                            /* the cells compared equal count and move V before a BAD of the same tick is latched */
        if (last_s1 > q->verified_s1) q->verified_s1 = last_s1;
        cadd(q, TP3_X3_C_TEQ_EQUAL, cmp);
        q->teq_equal_ep += cmp;
    }
    if (bad) {
        if (!(q->teq_valid && q->teq_res == 2 && q->teq_base == x->base && q->teq_top == x->top && q->teq_nlook == v->nlook && q->teq_prev_bits == dbits(v->prev_s1)))   /* PROPOSAL (T3-IDLE, NOT built): one count per bad WINDOW, not per comparison: skipped when teq_eval's cache already holds this key (base, top, nlook, prev_s1 bits) as BAD (res 2), i.e. teq_eval counted the window earlier, on this tick or on an earlier one (teq_step's walk is capped at K_T compares per tick and can reach the bad cell ticks later; that second count is skipped too); teq_latch below is unchanged */
            cinc(q, TP3_X3_C_TABLE_EQ_BAD);
        teq_latch(q);
        return;
    }
    if (cmp == TP3_X3_K_T && c != x->top && x->cw[c & (TP3_X1_WIN - 1u)].s0 - cw_way(v, &x->cw[c & (TP3_X1_WIN - 1u)]) < v->prev_s1) cinc(q, TP3_X3_C_TEQ_KT_CAP);   /* C16: the bound was reached and an adopted cell is left: V lags this tick */
    q->tcur_cv = c;
    q->tcur_sv = (c != x->top) ? x->cw[c & (TP3_X1_WIN - 1u)].s0 - cw_way(v, &x->cw[c & (TP3_X1_WIN - 1u)]) : (cmp != 0u ? last_s1 : sv);
}

/* START-STATE (1 = bad): every compare is `!(cond)`, so a NaN fails. E0 = X2's declared state of the HEAD. */
static int state_bad(const tp3_x3 *q)
{
    const tp3_x3_exv *v = q->exv;
    const double *e0 = q->x2->e0;
    if (!(fabs(e0[0] - (v->x_s - (double)((q->x2->e0_fr - v->fr) & 63u) * TP3_S_FRAME)) <= 1e-9)) return 1;              /* group 1: E0.x against the executor's position */
    if (!(fabs(e0[1]) <= 1e-6)) return 1;                       /* group 2: the E0 floors (the RESUMESTATE floors of X3C) */
    if (!(fabs(e0[2]) <= 1e-3)) return 1;
    if (!(fabs(e0[1] - v->x_v) <= 1e-6)) return 1;              /* group 3: E0 against the executor's v, a */
    if (!(fabs(e0[2] - v->x_a) <= 1e-3)) return 1;
    if (!(fabs(v->x_v) <= 1e-12)) return 1;                     /* group 4: the executor at numeric rest (1e-12 kept: C9 r2 / sets 1e-11 for the step test's rest only, and the step test has no rest test of its own; START stays fail-closed; lead 2026-11-11) */
    if (!(fabs(v->x_a) <= 1e-12)) return 1;
    if (!(v->dir > 0)) return 1;
    if (!(v->nlook > 0)) return 1;
    if (!(v->land_active == 0 && v->tap_active == 0 && v->faulted == 0 && v->fault_pending == 0 && v->pose_held == 0)) return 1;
    return 0;
}

/* the gate bits of this tick (X2 is WAIT, exv set): G_GOV = the wait type (hold, sync, tap, reverse); TABLE-EQ; START-STATE only on a tick on which TABLE-EQ passes, with the rising-edge count `start_state_bad`
 * (the edge memory ss_bad_prev is left as it is on a tick on which START-STATE is not evaluated). */
static unsigned drive_gate(tp3_x3 *q)
{
    unsigned g = 0u;
    if (q->exv->gov_wait != 0u) g |= TP3_X3_G_GOV;
    if (q->rebase_req) {                                        /* the section entry is pending: the executor still holds the old section's frame and regions, the cells are in the next one: START waits (no compare, no counters) */
        g |= TP3_X3_G_TEQ;
    } else if (teq_eval(q) != 0) {
        g |= TP3_X3_G_TEQ;
    } else {
        int bad = state_bad(q);
        if (bad && !q->ss_bad_prev) cinc(q, TP3_X3_C_START_STATE_BAD);
        q->ss_bad_prev = bad;
        if (bad) g |= TP3_X3_G_STATE;
    }
    return g;
}

/* start_due: X2's two START conditions (tp3_x2.c wait_check): WAIT, not (closed with nothing queued), and the lead reached or the timeout with at least one step queued */
static int start_due(const tp3_x2 *p)
{
    if (p->st != TP3_X2_ST_WAIT || (p->closed && p->nstep_q == 0u)) return 0;
    return p->nstep_q >= (uint64_t)p->lead || (p->n - p->wait_n0 >= (uint64_t)p->wait_ticks && p->nstep_q >= 1u);
}

/*  (r3 s.3.3a), the START check: for every committed step slot of pq[qh .. qt) (the HEAD skipped) the end of its stored stop (m.spare,  a) must lie within min(prev_s1, verified_s1 [Ki-T: - start_shrink], the s1 of the
 * first stop_end piece that ends beyond the slot's stop start m.end[0]) + 1e-9, and not before the stop's start (an unwritten, zero spare word fails). One merged two-pointer pass: the piece pointer j only moves forward.
 * Fail closed: slot starts not ascending (NaN included), a piece ring that is not ascending in s1 (checked while j advances, then j is walked to npc), a view that cannot be walked, verified_ok = 0.
 * LOOP BOUND (stated in operations): the slot loop runs at most qt - qh <= PQ - m = 126 iterations, of which one is the HEAD's (a skip) and at most 125 are step slots (r3 counts the step slots: 125 / 126); the pointer j makes at most
 * npc <= TP3_MAX_PIECES = 64 steps over the whole pass: <= 126 + 64 = 190 loop steps. With the cap ( b) the slots are the HEAD and <= lead (default 8): 8 + 64 = 72 steps (73 iterations counting the HEAD's skip). Each slot also examines
 * the piece at j once without moving it (<= 8 loads / compares inside the slot's constant work; no division, no libm, no allocation, no print, no lock). Cached by (qt, qh, prev_s1 bits, npc, pc_head, verified_s1 bits, verified_ok, start_shrink bits); the cache is cleared at the flush and at the WAIT entry. 1 = pass. */
static int start_check(tp3_x3 *q)
{
    tp3_x2 *p = q->x2;
    const tp3_x3_exv *v = q->exv;
    tp3_x3_xp pj;                                               /* A12: a copy, not a pointer (was: const tp3_x3_xp *pj) */
    double sh = 0.0, from, stop, b, prev_from = 0.0;
    uint64_t i, kp = dbits(v->prev_s1), kv = dbits(q->verified_s1), ksh;
    unsigned steps;
    int j = 0, npc = v->npc, ok = 1, first = 1, hs = 0;        /* hs: the slot of this iteration is a HEAD with a stored stop */
    ksh = dbits(sh);
    if (q->sc_valid && q->sc_qt == p->qt && q->sc_qh == p->qh && q->sc_prev_bits == kp && q->sc_vs_bits == kv && q->sc_shrink_bits == ksh &&
        q->sc_npc == npc && q->sc_pch == v->pc_head && q->sc_vok == q->verified_ok) return q->sc_res;
    if (!pc_ok(v) || !q->verified_ok) ok = 0;
    for (i = p->qh, steps = 0u; ok && i != p->qt && steps < TP3_X2_PQ; i++, steps++) {   /* BOUND: PQ = 128 slots */
        const tp3_x2_slot *s = tp3_x2_slot_of(p, i);
        hs = 0;
        if (s->m.flags & TP3_X1_F_HEAD) {
            /* a HEAD with an empty stop (n2 = W[6] low half = 0, as X1 reads it, tp3_x1.c:593) is skipped as before: it cannot move. A HEAD WITH a stored stop (legal: X1 refuses a HEAD only for n1 != 0,
             * tp3_x1.c:608, and walks its stop, :666 / :702; a HEAD whose E0.v is above END_V's 1e-9 needs one, xdrive_base XB-03) was skipped here AND by X1's cover test (tp3_x1.c:485): its end was bounded
             * by nothing. It now takes the step bound below (its m.spare is its stop's end, tp3_x2.c:339); a HEAD that fails it withholds START, counted HEAD_STOP (fail closed). */
            if ((uint32_t)(s->W[6] & 0xFFFFFFFFull) == 0u) continue;
            hs = 1;
        }
        from = s->m.end[0] + fr_way(q, s->W[5]);
        stop = bitsd(s->m.spare) + fr_way(q, s->W[5]);
        if (!first && !(from >= prev_from)) { ok = 0; break; }  /* not ordered (NaN included): the pointer j cannot step back */
        first = 0;
        prev_from = from;
        while (j < npc) {                                       /* BOUND: j only moves forward, <= npc <= 64 */
            pj = xp_at(v, j);
            if (j > 0 && !(pj.s1 >= xp_at(v, j - 1).s1)) { ok = 0; break; }   /* (V52-6): a non-ascending ring fails closed; A12: pj.s1 and xp_at(..).s1 of the copies */
            if (pj.kind != X3_PIECE_NONE && pj.stop_end != 0 && pj.s1 > from + 1e-9) break;   /* A12 */
            j++;
        }
        if (!ok) break;
        b = v->prev_s1;
        if (q->verified_s1 < b) b = q->verified_s1;
        b -= sh;                                                /* Ki-T only (sh = 0.0 in Ki-A) */
        if (j < npc) {
            pj = xp_at(v, j);
            if (pj.s1 < b) b = pj.s1;                           /* A12 */
        }
        if (!(stop <= b + 1e-9)) { ok = 0; if (hs) cinc(q, TP3_X3_C_HEAD_STOP); break; }   /* C: a HEAD with a stored stop beyond the bound */
        if (!(stop >= from - 1e-9)) { ok = 0; if (hs) cinc(q, TP3_X3_C_HEAD_STOP); break; }   /* C: HEAD_STOP only at the two bound compares */         /* (V52-3): a stop cannot end before it starts; 0.0 (an unwritten word) fails unless `from` is within 1e-9 of 0 */
    }
    if (ok && i != p->qt) ok = 0;                               /* the slot loop hit its bound: fail closed */
    for (; ok && j < npc; j++) {                                /* walk the rest of the ring for the ascending test (the pointer only moves forward: the 64-step total above) */
        if (j > 0 && !(xp_at(v, j).s1 >= xp_at(v, j - 1).s1)) ok = 0;   /* A12 */
    }
    q->sc_valid = 1;
    q->sc_res = ok;
    q->sc_qt = p->qt;
    q->sc_qh = p->qh;
    q->sc_prev_bits = kp;
    q->sc_vs_bits = kv;
    q->sc_shrink_bits = ksh;
    q->sc_npc = npc;
    q->sc_pch = v->pc_head;
    q->sc_vok = q->verified_ok;
    return ok;
}

/* ------------------------------------------------------------------------------------------------ : the acting snapshot age (drive = 1 and a stamp block only)
 * a = p->n - sp->snap_tick, unsigned 64-bit ticks, S <= n by the future guard. a <= B plays; a = B + 1 is a miss. The miss is found in split_stamp (before this tick's adoption), sets the E latch
 * and a pending flag; the EVENTS step of the same tick ORs the STALE class into ev_mask, so latch selects the stored stop before OUTPUT. No drive request is raised by the age path.
 * Per tick: 1 subtraction + 1 compare (+ 1 compare for the latch); per new stamp: <= 8 compares and 4 loads for the key; per tick 4 stores of the history. No loop, no division, no allocation, no lock. */
static inline int age_have(const tp3_x3 *q)                     /* a snapshot tick is adopted in this run under the xe now (a flush, a resume or a new epoch makes an older adoption void) */
{
    return q->sp.snap_have && q->sp.snap_xe == q->xe;
}

static inline int age_lat_on(const tp3_x3 *q)                   /* the miss latch, scoped by the true E = xe >> 32, read at use: only a new E clears it */
{
    return q->sp.ag_lat && q->sp.ag_e == (q->xe >> 32);
}

/* a miss edge: once per E (a second miss in a latched E is not a new edge). AGE / FIRST_LATE ask for the stop (pending); PERIOD is silent (the existing period paths decide what stops). */
static void age_miss(tp3_x3 *q, uint32_t reason, uint64_t a)
{
    tp3_x3_sp *sp = &q->sp;
    if (age_lat_on(q)) return;
    sp->ag_lat = 1;
    sp->ag_e = q->xe >> 32;
    sp->ag_reason = reason;
    sp->ag_n_over++;
    sp->ag_miss_tick = q->x2->n;
    sp->ag_miss_a = a;
    if (reason == TP3_AG_R_FIRST_LATE) sp->ag_n_first_late++;
    if (reason == TP3_AG_R_PERIOD) sp->ag_n_period++;
    if (reason != TP3_AG_R_PERIOD) {
        sp->ag_pend = 1;
        sp->ag_pend_n = q->x2->n;
    }
}

/* the key of a stamp's snapshot tick against RT's own history: tick, xe, sid and gold must all match, S in [1, n - 1], S not below the last adopted S of this run, and a = n - S at most H (the window) */
static int age_key_ok(const tp3_x3 *q, const uint64_t *w)
{
    const tp3_x3_sp *sp = &q->sp;
    const tp3_x2 *p = q->x2;
    uint64_t S = w[TP3_ST_SNAP_TICK], d;
    uint32_t i, dd;
    if (S == 0u || S >= p->n || S > sp->snh_n) return 0;       /* none, or from the future: refused */
    if (age_have(q) && S < sp->snap_tick) return 0;            /* the adopted tick never moves backwards */
    d = sp->snh_n - S;
    if (p->P_now >= 125000 ? d >= 193u : d * (uint64_t)p->P_now > TP3_X3_AGE_NS) return 0;     /* older than 24 ms and one tick: no entry can match */
    dd = (uint32_t)d;
    i = sp->snh_w >= dd ? sp->snh_w - dd : sp->snh_w + TP3_X3_AGE_H - dd;   /* the ring index by distance, no division */
    return sp->snh[i].tick == S && sp->snh[i].xe == w[TP3_ST_EPOCH] &&
        sp->snh[i].sid == w[TP3_ST_SID] && sp->snh[i].gold == w[TP3_ST_GFIRST];
}

/* a START hold of the age rules, read in step 9: first = no snapshot tick adopted in this run yet (counted as a DATA gate, bounded by the existing supervisor); lat = the E latch (a plain hold, no count, no request) */
static inline int age_first_hold(const tp3_x3 *q)
{
    return q->drive && q->sp.stamp && !(q->sp.ag_run && age_have(q));   /* the age run (sp.ag_run: X2 WAIT or ACTIVE with X3 IDLE, PLAY, PENDING, FOLLOW, or a resume stream in REST-WAIT), not the observer run: START stays held until the normal full key, hash, horizon, exact xe and age checks adopted a fresh stamp */
}

static inline int age_lat_hold(const tp3_x3 *q)
{
    return q->drive && q->sp.stamp && age_lat_on(q);
}

/* step 9 in the drive stage, before tp3_x2_wait. hold = a stop level or a refused step (any_level includes FAULT). On a tick on which X2 is WAIT: the WAIT entry (X2 wrote wait_n0 = n at the HEAD commit of
 * THIS tick, step 8;  5: nothing else writes wait_n0, n grows by one per tick, so the test is true on exactly one tick per WAIT entry) clears both caches and the episode (SECOND clear site); then the gates, the START
 * check only when due and nothing else withholds START, and the supervisor of the notes: a tick with nlook > 0 and a DATA gate adds one to the episode and to the reported total (counting stops at the raise: the total ends at
 * 10 W + 1); beyond 10 W ticks the request code 1 is set (first code wins) and wait_raised latches. G_GOV alone adds nothing. p->start_hold = hold || any gate. */
static void drive_step9(tp3_x3 *q)
{
    tp3_x2 *p = q->x2;
    const tp3_x3_exv *v = q->exv;
    int hold = any_level(q) || q->refuse_wait || age_lat_hold(q);   /* the E latch of a snapshot age miss withholds START for the whole E (counted and bounded by G_AGE below) */
    unsigned gates = 0u;
    if (p->st == TP3_X2_ST_WAIT) {
        if (p->wait_n0 == p->n) {
            q->teq_valid = 0;
            q->sc_valid = 0;
            q->wait_ep = 0u;
            q->wait_raised = 0;
        }
        if (age_first_hold(q) || age_lat_hold(q)) q->sp.ag_n_hold++;   /* observation, ticks of X2 WAIT with START withheld by the age rules */
        q->dg_teq = -1;                                         /* A: set by teq_eval when drive_gate runs on this tick; stays -1 without a view */
        q->dg_hit = 0;
        if (v == 0) {
            gates = TP3_X3_G_GOV;                               /* a drive build always gets a view; without one START stays withheld (fail closed) */
            q->dg_mask = gates;                                 /* A: the final mask of this tick (no view) */
            q->dg_n = p->n;
        } else {
            gates = drive_gate(q);
            if (p->chk->scout_enabled && q->st == TP3_X3_ST_REST &&
                recoverable_rest(q) &&
                p->qh != p->qt) {
                const tp3_x2_slot *head = tp3_x2_slot_of(p, p->qh);
                if (head->W[TP3_X1_W_JOB] || q->stopped.rs) {
                    const uint64_t *record = &head->W[TP3_X1_PRECOPY];
                    if (record[TP3_X1_PR_TAG] != TP3_X1_REST_TAG ||
                        record[TP3_X1_PR_PARENT] != q->stopped.sid ||
                        record[TP3_X1_PR_JOIN] != q->stopped.rs ||
                        record[TP3_X1_PR_PARENT_HASH] != q->stopped.proof ||
                        record[TP3_X1_PR_ACT] != q->stopped.move || !q->stopped.ready || !q->stopped.permitted || !p->chk->command_valid ||
                        head->W[TP3_X1_W_JOB] != q->stopped.job ||
                        (head->W[4] >> 16) != p->chk->latch || head->W[7] != dbits(bitsd(q->stopped.pos) - fr_way(q, head->W[5])) ||
                        head->W[8] || head->W[9]) gates |= TP3_X3_G_STOP;
                }
            }
            if (age_first_hold(q) || age_lat_hold(q)) gates |= TP3_X3_G_AGE;   /* no snapshot tick adopted in this run yet; or the E latch of a miss holds: the existing bounded DATA start-wait gate (the 10 x wait_ticks supervisor below: code 1 once, START never passed, the latch kept) until the first eligible stamp / a new E */
            if (!hold && gates == 0u && start_due(p) && !start_check(q)) gates |= TP3_X3_G_STOP;
            q->dg_mask = gates;                                 /* A: the final gate mask of this tick, after the START check, before the supervisor (constant stores) */
            q->dg_n = p->n;
            if (q->lv[TP3_X3_L_HOLD] || q->lv[TP3_X3_L_PAUSE]) {  /* feed 0, feed hold, Pause: nobody may start, so nothing is late; the wait for data begins when the hold is over */
                q->wait_ep = 0u;
            } else if (v->nlook > 0 && (gates & TP3_X3_G_DATA) != 0u && !(gates & TP3_X3_G_GOV) && !q->wait_raised) {   /* A1 (r3 ): a tick with G_GOV set is never counted */
                q->wait_ep++;
                cadd(q, TP3_X3_C_START_DATA_WAIT_TICKS, 1u);
                if ((uint64_t)q->wait_ep > 10ull * (uint64_t)p->wait_ticks) {
                    if (!q->drv_req) q->drv_req = TP3_X3_DQ_SUPERVISOR;
                    q->wait_raised = 1;
                }
            }
        }
    }
    p->start_hold = hold || gates != 0u;
}

/* the COVER wait X1 asks before it completes a step entry (1 = wait). Returns 0 unless X3 drives, the view is set and X2 is ACTIVE (nothing waits before START: the START check covers the WAIT entries).
 * The bound: min(prev_s1, verified_s1) [Ki-T: - cover_shrink, read ONLY here] + 1e-9 for the stop end, then the first stop_end piece that ends beyond the stop's start. verified_ok = 0, or a view that cannot be walked,
 * waits. A wait counts cover_wait_ticks (it counts EVALUATIONS: the first evaluation of an entry and each retry). C14: more than 10 x wait_ticks consecutive TICKS with a wait (not evaluations; live_n, lead) raise TP3_X3_DQ_LIVENESS once per epoch (live_waits, live_raised); a pass resets the run. Const on X3 except those counters and C9 r2's step_end_max (a pass); walk <= TP3_MAX_PIECES x 5 ops, only when the first two compares pass. */
int tp3_x3_cover_wait(struct tp3_x3 *q, double s_from, double x_end)
{
    const tp3_x3_exv *v = q->exv;
    double bound, e;
    int j, wait = 0;
    if (!q->drive || v == 0 || q->x2->st != TP3_X2_ST_ACTIVE) return 0;
    if (q->st == TP3_X3_ST_FOLLOW || q->st == TP3_X3_ST_REST) return 0;         /* a stopped publication: its steps are not played any more (tp3_x3_gate_step). Without motion no path comes, and as long as one waits the publication does not drain and nothing new starts */
    if (q->x1->fr != v->fr) {                                   /* asked in the numbers of the step X1 judges (tp3_frame.h) */
        s_from += TP3_S_FRAME;
        x_end += TP3_S_FRAME;
    }
    if (!q->verified_ok || !pc_ok(v)) {
        wait = 1;
    } else {
        bound = v->prev_s1;
        if (q->verified_s1 < bound) bound = q->verified_s1;
        if (!(x_end <= bound + 1e-9)) {
            wait = 1;
        } else {
            e = bound;
            for (j = 0; j < v->npc; j++) {                      /* BOUND: npc <= pc_cap <= TP3_MAX_PIECES (pc_ok) */
                const tp3_x3_xp pj = xp_at(v, j);               /* A12: a copy (was: const tp3_x3_xp *pj) */
                if (pj.kind != X3_PIECE_NONE && pj.stop_end != 0 && pj.s1 > s_from + 1e-9 && pj.s1 < e) e = pj.s1;   /* A12 */
            }
            if (!(x_end <= e + 1e-9)) wait = 1;
            else if (x_end > bound) cmax(q, TP3_X3_C_STEP_END_MAX, (uint64_t)(long long)((x_end - bound) * 1e12 + 0.5));   /* C9 r2 (A1): the step test is THIS rule unchanged (x_end = the end of the entry's stored stop, X1's walk, tp3_x1.c stop_complete; V = bound; slack 1e-9); the regression-set counter is the largest (end - V) of a step that passed, in 1e-12 mm: 0 = every end <= V, 1,000 = the slack used up. x_end - bound <= 1e-9 here (x_end <= e + 1e-9, e <= bound), so the cast cannot overflow; NaN fails the tests above */
        }
    }
    if (wait) {
        cinc(q, TP3_X3_C_COVER_WAIT_TICKS);
        if (q->live_waits == 0u || (q->live_n != q->x2->n && q->live_n + 1u != q->x2->n)) {   /* C14 (START gate, lead): consecutive TICKS with a cover wait, not evaluations (X1 may ask more than once a tick): a new run starts at 1 */
            q->live_waits = 1u;
        } else if (q->live_n + 1u == q->x2->n && q->live_waits != TP3_U32_MAX) {
            q->live_waits++;                                    /* the next tick of the run; a second wait in the same tick counts nothing */
        }
        q->live_n = q->x2->n;
        if (!q->live_raised && (uint64_t)q->live_waits > 10ull * (uint64_t)q->x2->wait_ticks) {   /* more than 10 x wait_ticks in a row (the bound of the notes's supervisor): raised once per epoch */
            q->live_raised = 1;
            cinc(q, TP3_X3_C_LIVENESS);
            if (!q->drv_req) q->drv_req = TP3_X3_DQ_LIVENESS;   /* the first code of the tick wins; the module answers with the stored stop, then FAULT at rest */
        }
    } else {
        q->live_waits = 0u;                                     /* a completed step (the cover test passed) ends the run of waits */
    }
    return wait;
}

/* the pre-START cap of X2's room rule: with X3 driving, X2 WAIT and `lead` steps queued X1 starts no new entry (read-only, uncounted, false after START and in non-drive builds) */
int tp3_x3_wait_cap(struct tp3_x3 *q)
{
    return q->drive && q->x2->st == TP3_X2_ST_WAIT && q->x2->nstep_q >= (uint64_t)q->x2->lead;
}

/* a stored stop is being followed or rests: tp3_x3_gate_step refuses every step of an ACTIVE stream (read-only, uncounted) */
int tp3_x3_stopping(const struct tp3_x3 *q);
int tp3_x3_stopping(const struct tp3_x3 *q)
{
    return q && (q->st == TP3_X3_ST_FOLLOW || q->st == TP3_X3_ST_REST);
}

/* ------------------------------------------------------------------------------------------------ the latch (r2 s.2.2) */
static inline uint64_t divg(uint64_t T, uint32_t *r)            /* T / 1e6 and the remainder through the helper, no plain 64-bit division */
{
    rtapi_u32 r32 = 0;
    uint64_t i = (uint64_t)rtapi_div_u64_rem((rtapi_u64)T, (rtapi_u32)TP3_X3_GRID, &r32);
    *r = (uint32_t)r32;
    return i;
}

/* mask = every class bit of the latch tick, cls = the primary class. T = this tick's stream time, i, r unused for the REFUSE time (recomputed).
 * C9 r2 (A1): fg_set = 1 forces g* = fg (the A1 sites whose head entry cannot be played: a1_head_bad); 0 for every other caller (the old selection, unchanged). */
static void latch(tp3_x3 *q, uint32_t cls, uint32_t mask, uint64_t T, int fg_set, uint64_t fg)
{
    tp3_x2 *p = q->x2;
    uint64_t Tl = T, i, gc, L, g, t_g;
    long long gR;
    uint32_t r, n2 = 0u;
    int have = 0, via_r = 0, bad;
    tp3_x2_slot *e, *cp;                                        /* e = the RING slot, cp = the private copy (C10) */
    L = newest_g(q, &have);
    if (mask & TP3_X3_C_STALE) {                                /* a stored stop requested by the snapshot age (alone or OR-ed with other classes, counted like HB through the class mask); counted before any lookup, so a lost slot below still shows the request */
        q->sp.ag_n_stop++;
        q->sp.ag_stop_tick = p->n;
        q->sp.ag_stop_s = q->sp.snap_tick;
    }
    if (cls == TP3_X3_C_REFUSE && !fg_set) {                    /* verdict tick in stream time, including any completed internal hold */
        Tl = (uint64_t)((long long)((q->refuse_n - p->n0) * (uint64_t)p->P + 1000000ull * p->g0) + q->t_off);
    }
    if (mask & TP3_X3_C_REFUSE) q->refuse_flag = 0;             /* RC-3 (reconciliation, precedence): ochk_x3.py do_latch :542 clears the flag when the GROUP has REFUSE, not only when REFUSE is the primary class */
    i = divg(Tl, &r);
    gc = (r == 0u) ? i : i + 1u;
    gR = (r == 0u) ? (long long)i - 1ll : (long long)i;
    if (fg_set) {
        g = fg;                                                 /* C9 r2: forced (the checkpoint just before the unplayable head entry); lookup below finds it or the latch takes its lost-slot FAULT */
        via_r = 1;
    } else if (cls == TP3_X3_C_LATE) {
        g = L;
    } else if (cls == TP3_X3_C_REFUSE) {
        g = gc < L ? gc : L;
    } else if (gR >= (long long)p->g0 && 1000000ll * gR >= (long long)Tl - (long long)p->P
               && lookup(q, (uint64_t)gR, L) != 0                 /* not tested in the LASTPOP builds, so that a lost slot is found by the key check below */
              ) {
        g = (uint64_t)gR < L ? (uint64_t)gR : L;                  /* variant R */
        via_r = 1;
    } else {
        g = gc < L ? gc : L;                                      /* r1's rule */
    }
    e = lookup(q, g, L);
    q->lat_valid = 1;
    q->lat_g = g;
    q->lat_sid = e ? e->m.sid : p->sid;
    q->lat_gc = gc;
    q->lat_L = have ? L : 0u;
    q->lat_n = p->n;
    q->lat_cls = cls;
    q->lat_mask = mask;
    q->held_land_pause = (mask & TP3_X3_C_PAUSE) != 0;
    q->held_land_hb = q->x1->cnt.hb_stale;
    q->lat_T = (long long)Tl;
    q->lat_Tn = (long long)T;
    q->lat_tg = (long long)(1000000ull * g);
    q->lat_via_r = via_r;
    q->lat_r0 = (r == 0u);
    q->lat_bad = 0;
    q->lat_end = 0;
    q->internal_stop_n = 0u;
    q->ffault = 0u;                                             /* C10: a new stop starts with no second fault */
    q->ffxe = 0;
    q->fcmask = 0u;                                             /* C10 r2 (P3) */
    q->a1_why = 0u;                                             /* C9 r2: set by the A1 caller after a good latch */
    if (!have || e == 0) {                                      /* no resident stored stop (r2 s.2.6 lastpop_lost / nostop; the FAULT, no fallback to g + 1) */
        cinc(q, TP3_X3_C_LASTPOP_LOST);
        cinc(q, TP3_X3_C_NOSTOP);
        cinc(q, TP3_X3_C_TRIG_FAULT);                           /* RC-1 (reconciliation, precedence; D10): ochk_x3.py do_latch :571 counts trig_fault for the lost slot too (r2:116 does not list it, r2 silent) */
        q->lat_slot = 0;
        q->lat_ring = 0;                                        /* C10 */
        x3_st(q, TP3_X3_ST_FAULT);
        rec(q, TP3_X3_K_TRIG, 0u, p->sid, g, (uint64_t)Tl, mask, (L & 0xFFFFFFFFull) | (gc << 32), TP3_X3_D_NOSTOP);
        rec(q, TP3_X3_K_FAULT, 0u, p->sid, g, 0u, 0u, 0u, TP3_X3_FW_STOPSUM);
        cinc(q, TP3_X3_C_FALLBACK_CALLS);
        cinc(q, TP3_X3_C_FAULTS_RAISED);
        if (q->drive) {                                         /* (X3Ki): the lost slot is a no-stop FAULT of a driving stream (kind FALLBACK) */
            if (!q->fb_from_stream) cinc(q, q->a1_latching ? TP3_X3_C_A1_R_LOST : TP3_X3_C_R_LATCH_LOST);   /* A */   /* its residual id (A1's latch, or any other) */
            q->rest_valid = 0;
            q->fb_from_stream = 1;
        }
        return;
    }
    if (mask & TP3_X3_C_HOLD) cinc(q, TP3_X3_C_TRIG_HOLD);       /* each class of the tick counts */
    if (mask & TP3_X3_C_PAUSE) cinc(q, TP3_X3_C_TRIG_PAUSE);
    if (mask & TP3_X3_C_ABORT) cinc(q, TP3_X3_C_TRIG_ABORT);
    if (mask & TP3_X3_C_LATE) cinc(q, TP3_X3_C_TRIG_LATE);
    if (mask & TP3_X3_C_REFUSE) cinc(q, TP3_X3_C_TRIG_REFUSE);
    if (mask & TP3_X3_C_FAULT) cinc(q, TP3_X3_C_TRIG_FAULT);
    if (mask & TP3_X3_C_HB) cinc(q, TP3_X3_C_TRIG_HB);
    /* C10 /  (K2 A), COPY FIRST. The whole slot (a fixed sizeof, 8,672 B: W 8,576 B + meta 96 B, no padding, constant time) goes into the private copy AFTER the armed corrupt blocks
       above (they act on the ring slot, so a corruption present at the latch is caught by the re-verification of the copy, as before) and BEFORE the re-verification. From here on the stop's data is
       read only from the copy (lat_slot); the ring pointer lat_ring is kept for the FW_XE key test alone. */
    memcpy(&q->lat_copy, e, sizeof q->lat_copy);
    cp = &q->lat_copy;
    bad = reverify(q, cp, g, &n2);
    if (bad) cinc(q, TP3_X3_C_STOPSUM_BAD);
    q->lat_bad = bad;
    q->lat_n2 = n2 <= TP3_X3_CAP_N2 ? n2 : 0u;
    q->lat_n1 = (uint32_t)(cp->W[5] >> 32) <= TP3_X3_CAP_N1 ? (uint32_t)(cp->W[5] >> 32) : 0u;
    q->lat_slot = cp;
    q->lat_ring = e;
    q->lat_end = (cls == TP3_X3_C_LATE && n2 == 0u);            /* r2 s.3.4: the planned end */
    t_g = 1000000ull * g;
    (void)t_g;
    x3_st(q, TP3_X3_ST_PENDING);
    rec(q, TP3_X3_K_TRIG, 0u, q->lat_sid, g, (uint64_t)Tl, mask | (bad ? TP3_X3_C_STOPSUM : 0u), (L & 0xFFFFFFFFull) | (gc << 32),
        q->lat_end ? TP3_X3_D_END : TP3_X3_D_SCHED);             /* w5 = L | gc << 32; a failed re-verification writes decision 0 with the STOPSUM bit */
    if (bad) cinc(q, TP3_X3_C_TRIG_FAULT);
    if ((mask & TP3_X3_C_ABORT) && cls != TP3_X3_C_ABORT) { gr_revoke(q, TP3_X3_RV_ABORT); q->abort_pending = 1; }   /* an ABORT that is not the primary class still discards at rest (ochk_x3.py do_latch :620; RC-2: as the primary ABORT, `complete` discards by `cls == ABORT`) */
    /* a (entailed): X3K's earlier latch-time `fault_pending3 = 1; fault_why = ...` for a fault-class mask is removed. `complete` already treats the primary class
       (FAULT > REFUSE > HB, above ABORT / HOLD / PAUSE) as a fault, so the line changed nothing then; with the flag no longer cleared at a flush it would have left a stale
       fault latch that makes every later stop a FAULT. ochk_x3.py do_latch (498-580) sets neither; fault_pending3 / fault_why are set only by a further FAULT event (475-477). */
}

/* ------------------------------------------------------------------------------------------------ the switch (r2 s.2.4) */
static void do_switch(tp3_x3 *q, uint64_t T)
{
    tp3_x2 *p = q->x2;
    const tp3_x2_slot *e = q->lat_slot;
    long long tau = (long long)T - q->lat_tg;
    long long wait_ns = (long long)(p->n - q->lat_n) * p->P;
    uint32_t fl = (q->lat_r0 ? 1u : 0u) | (q->lat_via_r ? 2u : 0u);
    q->lat_tau_s = tau;
    q->lat_n_s = (long long)p->n;
    if (q->lat_L > q->lat_g) {                                  /* AMENDMENT 1 / D3, r2 s.2.6 (r2:217): switch_gap_bad = entry g* + 1, if resident, has anchor != end(g*) bit for bit */
        const tp3_x2_slot *nx = lookup(q, q->lat_g + 1u, q->lat_L);   /* qt is frozen since the latch (commits are refused STOPPING), so lat_L is still the newest */
        const double way = nx ? fr_way(q, nx->W[5]) - fr_way(q, e->W[5]) : 0.0; if (nx && (dbits(way != 0.0 ? nx->m.anc[0] + way : nx->m.anc[0]) != dbits(e->m.end[0]) || dbits(nx->m.anc[1]) != dbits(e->m.end[1]) || dbits(nx->m.anc[2]) != dbits(e->m.end[2])))
            cinc(q, TP3_X3_C_SWITCH_GAP_BAD);
    }
    cmax(q, TP3_X3_C_WAIT_MAX_NS, (uint64_t)wait_ns);
    cmax(q, TP3_X3_C_MFIRST_MAX_NS, (uint64_t)(wait_ns + (tau == 0 ? p->P : 0)));   /* wait = T(n_s) - T(n_l); M_first = wait (+ P when tau_s = 0) */
    cadd(q, TP3_X3_C_PENDING_TICKS, p->n - q->lat_n);
    cinc(q, TP3_X3_C_FOLLOW_STARTS);
    switch (q->lat_cls) {
    case TP3_X3_C_HOLD: case TP3_X3_C_PAUSE: cinc(q, TP3_X3_C_FOLLOWS_HOLD); break;
    case TP3_X3_C_ABORT: cinc(q, TP3_X3_C_FOLLOWS_ABORT); break;
    case TP3_X3_C_LATE: cinc(q, q->lat_end ? TP3_X3_C_FOLLOWS_END : TP3_X3_C_FOLLOWS_LATE); break;
    case TP3_X3_C_REFUSE: cinc(q, TP3_X3_C_FOLLOWS_REFUSE); break;
    default: cinc(q, TP3_X3_C_FOLLOWS_FAULT); break;             /* FAULT, HB, STALE */
    }
    q->fk = 0u;                                                 /* the cursor (r2 s.2.4 switch) */
    q->facc = 0.0;
    q->fsx = e->m.end[0];
    q->fsv = e->m.end[1];
    q->fsa = e->m.end[2];
    q->ftau = tau;
    q->fprev = tau;
    q->fP = p->P;
    q->ffirst = 1;
    x3_st(q, TP3_X3_ST_FOLLOW);
    rec(q, TP3_X3_K_SWITCH, fl, q->lat_sid, q->lat_g, dbits(e->m.end[0]), dbits(e->m.end[1]), dbits(e->m.end[2]), (uint64_t)tau);
}

/* the follower sample of this tick: -1 = a piece failed the finite test (C-15), 0 = a partial piece (state in *o), 1 = the stop is complete. *crossed = pieces crossed. */
static int follow_sample(tp3_x3 *q, double *ox, double *ov, double *oa, uint32_t *crossed)
{
    const tp3_x2_slot *e = q->lat_slot;
    double dt = (double)q->ftau / 1e9;                          /* two exactly representable numbers: one correctly rounded quotient */
    uint32_t n2 = q->lat_n2, cr = 0u;
    while (q->fk < n2) {                                        /* BOUND: n2 <= 512, tested at the latch; the sum over the whole stop is <= 512 */
        uint32_t w = TP3_X1_HDRW + 2u * q->lat_n1 + 2u * q->fk;       /* n1 and n2 are the values cached at the latch (class 8) */
        double j = bitsd(e->W[w]), h = bitsd(e->W[w + 1u]), cum = q->facc + h, nx, nv, na;
        if (!(tp3_isfinite(j) && h > 0.0 && tp3_isfinite(h))) return -1;
        if (dt >= cum) {                                        /* a FULL piece: the same call and operands as the check's chain */
            tp3_piece_eval(q->fsx, q->fsv, q->fsa, j, h, &nx, &nv, &na);
            q->fsx = nx; q->fsv = nv; q->fsa = na;
            q->facc = cum;
            q->fk++;
            cr++;
        } else {                                                /* the PARTIAL piece, cursor unchanged */
            tp3_piece_eval(q->fsx, q->fsv, q->fsa, j, dt - q->facc, ox, ov, oa);
            *crossed = cr;
            return 0;
        }
    }
    *ox = q->fsx; *ov = q->fsv; *oa = q->fsa;
    *crossed = cr;
    return 1;
}

/* END_L; max(1e-9 mm, k x ulp(max(1 mm, |s_end|))), k = 532 of the formal bound, as tp3chk.c walk_end (1e-9 mm below 16384 mm). Used by both landing compares of complete. */
static inline double x3_end_l(double s)
{
    const double p = fmax(1.0, fabs(s));
    return fmax(1e-9, 532.0 * (nextafter(p, INFINITY) - p));
}

static void complete(tp3_x3 *q, double x_e, double v_e, double a_e)
{
    tp3_x2 *p = q->x2;
    const tp3_x2_slot *e = q->lat_slot;
    int land = (e->W[5] & TP3_X1_F_LAND) != 0u, bad_end = 0;
    double s_x = bitsd(e->W[10]), x_r = x_e, gap = 0.0, x_d = x_e;   /* x_d (X3Ki): the drive value; the SNAP record keeps x_r; x_d == x_r in every case but a drive LAND snap within END_L of prev_s1 */
    uint32_t cls = q->lat_cls, reason;
    int land_x_ok = 0;                                          /* 1 only when the executor's actual prev_s1 equals s_x bit for bit (raw 64-bit), proved in the drive stage below */
    uint64_t px = TP3_X3_NANBITS, w2e = 0u;                     /* the executor's prev_s1 bits for the LANDX record (NaN without the drive / executor view); the word-2 eligibility bits */
    if (!(fabs(v_e) <= 1e-9) || !(fabs(a_e) <= 1e-6)) bad_end = 1;   /* END_V, END_A; fail-closed */
    if ((e->m.flags & TP3_X1_F_ZERO_END) && (dbits(v_e) || dbits(a_e))) bad_end = 1;
    if (land && !(fabs(x_e - s_x) <= x3_end_l(s_x))) bad_end = 1;   /* END_L; NaN fails */
    if (bad_end) {
        /* V-032 M2 at the failed END gate (X3Ke; ochk_x3.py complete :774-777): the stop did not reach an exact rest, so the discard "at rest" (r2:131, r2:241 item 4, r2:239
           "at_rest") cannot happen and the request ends here. After FAULT(END) X3 does no discard of its own: the fault chain carries the abort (also settles V-032 m6). The END-gate
           clear is the weaker side (r2:224 says only "-> FAULT(END)";  reading, CHANGES-X3Rd-X3Re s.1). */
        q->abort_pending = 0;
        cinc(q, TP3_X3_C_END_BAD);
        rec(q, TP3_X3_K_FAULT, 0u, q->lat_sid, q->lat_g, 0u, 0u, 0u, TP3_X3_FW_END);
        x3_st(q, TP3_X3_ST_FAULT);
        cinc(q, TP3_X3_C_FAULTS_RAISED);
        if (q->drive) {                                         /* (X3Ki): the failed END gate is a no-stop FAULT: no snap stands (kind FALLBACK) */
            if (!q->fb_from_stream) cinc(q, TP3_X3_C_R_END_GATE);   /* A: only the exit that starts the FALLBACK counts */                     /* its residual id (no NOSTOP / FALLBACK_CALLS added: the kit's counters stay as the oracle's) */
            q->rest_valid = 0;
            q->fb_from_stream = 1;
        }
        return;
    }
    if (land) {
        gap = x_e - s_x;
        x_r = s_x;                                              /* R-5 / A-2 literally, p = s_x only (r2 s.3.1 [V28-9]); the END_L test above passed */
        x_d = x_r;
        if (q->drive && q->exv) {                               /* (X3Ki): the executor stands at prev_s1 bit for bit after the program's last stop (adopt's gate, mark_done); one band, END_L above stays */
            const double prev_s1 = q->exv->prev_s1 - fr_way(q, e->W[5]); px = dbits(prev_s1);                        /* the actual prev_s1 word, recorded as is (LANDX w3) */
            if (fabs(x_e - prev_s1) <= x3_end_l(s_x)) {   /* the END_L band above; NaN takes the else branch */
                x_d = prev_s1;
                land_x_ok = dbits(prev_s1) == dbits(s_x);   /* the exact chain ex.prev_s1 == s_x, raw word equality (no adjustment, no tolerance); the producer then requires rest_x == planned s_end bits */
            } else {
                cinc(q, TP3_X3_C_SX_MISMATCH);                  /* the outside-END_L branch keeps x_d = s_x for the HOLD target as before, but it NEVER latches (land_x_ok stays 0): the request refuses at this rest */
            }
        }
    }
    q->out_v = 0.0;
    q->out_a = 0.0;
    cinc(q, TP3_X3_C_SNAPS);
    if (land) cinc(q, TP3_X3_C_SNAP_LAND);
    cinc(q, TP3_X3_C_REST_ENTRIES);
    switch (cls) {
    case TP3_X3_C_HOLD: reason = TP3_X3_RS_HOLD; break;
    case TP3_X3_C_PAUSE: reason = TP3_X3_RS_PAUSE; break;
    case TP3_X3_C_ABORT: reason = TP3_X3_RS_ABORT; break;
    case TP3_X3_C_LATE: reason = TP3_X3_RS_LATE; break;
    case TP3_X3_C_REFUSE: reason = TP3_X3_RS_REFUSE; break;
    case TP3_X3_C_HB: reason = TP3_X3_RS_HB; break;
    case TP3_X3_C_STALE: reason = TP3_X3_RS_STALE; break;
    default: reason = TP3_X3_RS_FAULT; break;
    }
    if (q->lat_end) reason = TP3_X3_RS_END;
    p->sid = q->lat_sid;                                        /* REST's actual stop identity, including a natural LAND */
    rec(q, TP3_X3_K_SNAP, land ? 1u : 0u, q->lat_sid, q->lat_g, dbits(x_e), dbits(x_r), land ? dbits(gap) : TP3_X3_NANBITS, reason);   /* no kind-12 record on this tick */
    /* R0 (r2 s.4.2): rest_x, rest_g, reason, then rest_seq last, release */
    q->rest_x = x_d;                                            /* (X3Ki): rest_x, status word 1 and the drive's HOLD target take x_d (= x_r with drive = 0) */
    if (q->drive) q->rest_valid = 1;                            /* a completed snap stands (HOLD at rest_x) */
    q->rest_g = q->lat_g;
    q->rest_reason = reason;
    atomic_store_explicit(&q->ss->w[1], dbits(x_d), memory_order_release);   /* release (as word 2): a reader that acquires a NEW word 1 / 2 also sees the state change that preceded this snap, so its word-0 / word-3 re-check detects the tear */
    if (land) w2e |= TP3_X3_W2_LAND;                            /* the coherent eligibility of THIS rest, published with it (word 2 before the word-0 release below) */
    if (land && reason == TP3_X3_RS_END && land_x_ok) w2e |= TP3_X3_W2_LANDX;   /* exactly the latch condition below: LANDX published <=> the latch is set */
    atomic_store_explicit(&q->ss->w[2], (q->lat_g & TP3_X2_GMASK) | ((uint64_t)reason << 48) | w2e, memory_order_release);
    q->rest_seq++;
    if (land) rec(q, TP3_X3_K_LANDX, (w2e & TP3_X3_W2_LANDX) ? 1u : 0u, p->sid, q->lat_g, px, dbits(s_x), dbits(x_d), q->rest_seq);   /* the raw boundary receipt, right after the SNAP record */
    if (land && reason == TP3_X3_RS_END && !land_x_ok && q->xland_refused != TP3_U32_MAX) q->xland_refused++;   /* a LAND / END rest without the exact chain: no latch, counted */
    if (land && reason == TP3_X3_RS_END && land_x_ok) {        /* the persistent LAND-at-rest latch of THIS snap; any later snap (new rest_seq) or stream epoch (xe) voids it. : only with the exact chain prev_s1 == s_x bits */
        q->land_rest_seq = q->rest_seq;
        q->land_xe = q->xe;
        q->land_xbits = dbits(x_d);                             /* the exact rest_x of this LAND rest (status word 1 above carries the same bits) */
    } else {
        q->land_rest_seq = 0u;                                  /* any other snap clears the latch explicitly (rest_seq moved anyway) */
        q->land_xe = 0u;
        q->land_xbits = 0u;
    }
    atomic_store_explicit(&q->ss->w[0], q->rest_seq, memory_order_release);
    if (cls == TP3_X3_C_REFUSE || cls == TP3_X3_C_FAULT || cls == TP3_X3_C_HB || cls == TP3_X3_C_STALE || q->fault_pending3) {   /* r2 s.3.5 */
        cinc(q, TP3_X3_C_FAULTS_RAISED);
        rec(q, TP3_X3_K_FAULT, 0u, p->sid, q->lat_g, 0u, 0u, 0u,
            cls == TP3_X3_C_REFUSE ? TP3_X3_FW_REFUSED : (cls == TP3_X3_C_FAULT ? (q->a1_why ? q->a1_why : TP3_X3_FW_FORCED) : (cls == TP3_X3_C_HB ? TP3_X3_FW_HB : (cls == TP3_X3_C_STALE ? TP3_X3_FW_STALE :   /* C9 r2: an A1 latch records the why of its site (a1_why is 0 for every other FAULT-class stop) */
                (q->fault_why ? q->fault_why : TP3_X3_FW_FORCED)))));
        x3_st(q, TP3_X3_ST_FAULT);
    } else if (q->ffault) {
        /* C10 / : a second fault latched in FOLLOW (ffault) ends the stop as FAULT at rest. It was counted (faults_raised, trig_fault) and recorded when it was raised, so nothing is counted or recorded
           again here. The snap above stands exactly as for any completed stop (rest_x = x_d, rest_valid = 1 in the drive stage, rest_seq, SNAP record): drive_final's FAULT case then holds rest_x (kind HOLD),
           the same FAULT-at-rest the fault_pending3 branch above gives. fb_from_stream stays 0 and no executor fallback runs. */
        x3_st(q, TP3_X3_ST_FAULT);
    } else {
        x3_st(q, TP3_X3_ST_REST);                                 /* tp3_x1_chain_release is NOT called in the X3 stages (r2:282 "specified, not exercised"); the function stays in tp3_x1.c */
    }
    if (land_x_ok && q->drive && !q->test && q->x1->scout_enabled &&
        q->st == TP3_X3_ST_REST && !q->abort_pending && !q->lat_bad &&
        (reason == TP3_X3_RS_HOLD || reason == TP3_X3_RS_PAUSE) &&
        q->lat_slot == &q->lat_copy && q->lat_g == q->lat_L &&
        e->m.epoch == q->xe && e->W[TP3_X1_W_CFG] == q->sp.cfg_id &&
        e->W[TP3_X1_W_JOB] && e->W[TP3_X1_W_PUB]) {
        q->held_land_rs = q->rest_seq;
        if (q->lv[TP3_X3_L_PAUSE]) q->held_land_pause = 1;
    }
    if (cls == TP3_X3_C_ABORT || q->abort_pending) abort_discard(q);
}

/* The held SNAP records the winning stop. Only after the executor has
 * applied it may that same LAND satisfy the job boundary. Word 2 changes
 * atomically. Position, grid, sequence and SNAP count stay with the
 * physical stop. A fresh grant, if eligible, comes from gr_grant. */
static void release_held_land(tp3_x3 *q)
{
    const tp3_x3_exv *v = q->exv;
    const tp3_x2_slot *e = q->lat_slot;
    const tp3_x2 *p = q->x2;
    if (q->lv[TP3_X3_L_PAUSE]) q->held_land_pause = 1;
    if (!v || !q->lat_valid || q->lat_bad || e != &q->lat_copy ||
        q->st != TP3_X3_ST_REST || !q->rest_valid || q->rest_seq != q->held_land_rs ||
        (q->rest_reason != TP3_X3_RS_HOLD && q->rest_reason != TP3_X3_RS_PAUSE) ||
        e->m.epoch != q->xe || e->m.sid != q->lat_sid || e->m.sid != p->sid ||
        e->m.sid != p->tail_sid || e->W[3] != q->rest_g || e->W[3] != p->last_gidx ||
        e->W[TP3_X1_W_CFG] != q->sp.cfg_id || e->W[10] != dbits(q->rest_x) ||
        !(e->m.flags & TP3_X1_F_LAND) || !e->W[TP3_X1_W_JOB] || !e->W[TP3_X1_W_PUB] ||
        p->st != TP3_X2_ST_ACTIVE || p->closed || q->ffault || q->fault_pending3 ||
        q->abort_pending || q->lv[TP3_X3_L_ABORT] || q->lv[TP3_X3_L_FAULT] ||
        v->faulted || v->fault_pending || v->pose_held || v->land_active || v->tap_active ||
        q->held_land_hb != q->x1->cnt.hb_stale || q->teq_dead || !q->verified_ok || age_lat_on(q) || q->drv_req || q->refuse_flag ||
        q->gr_live || !q->wreq || atomic_load_explicit(q->wreq, memory_order_acquire) != TP3_XW_NONE ||
        v->dir <= 0) {
        q->held_land_rs = 0;
        return;
    }
    if (v->final_pose_rs != q->rest_seq || any_level(q) ||
        (q->held_land_pause && !q->pause_resumed) || p->qh != p->qt ||
        p->nstep_q || p->proposal.sid || q->x1->ph != TP3_X1_IDLE) return;

    rec(q, TP3_X3_K_LAND_RELEASE, q->rest_reason, p->sid, q->rest_g,
        e->W[11], v->move, v->effects, q->rest_seq);
    q->held_land_rs = 0;
    q->land_rest_seq = q->rest_seq;
    q->land_xe = q->xe;
    q->land_xbits = e->W[10];
    uint64_t before_seq = atomic_load_explicit(&q->ss->w[0], memory_order_relaxed);
    uint64_t before_word = atomic_load_explicit(&q->ss->w[2], memory_order_relaxed);
    q->rest_reason = TP3_X3_RS_END;
    atomic_store_explicit(&q->ss->w[2], (q->rest_g & TP3_X2_GMASK) |
        ((uint64_t)TP3_X3_RS_END << 48) | TP3_X3_W2_LAND | TP3_X3_W2_LANDX, memory_order_release);
    uint64_t after_word = atomic_load_explicit(&q->ss->w[2], memory_order_relaxed);
    uint64_t after_seq = atomic_load_explicit(&q->ss->w[0], memory_order_relaxed);
    rec(q, TP3_X3_K_LAND_WORDS, 0u, p->sid, q->rest_g,
        before_seq, before_word, after_word, after_seq);
}

/* the FOLLOW output of step 7: one follower sample. C9 r2: this is the body of step 7's FOLLOW branch, moved here unchanged except the two R_PIECE counts (drive stage), so that a1_head_bad can play the first
 * follower sample of the tick in which it switches. Returns the counted work (0 after a fault). */
static uint32_t follow_out(tp3_x3 *q)
{
    double x = 0.0, v = 0.0, a = 0.0;
    uint32_t cr = 0u, ops = 0u;
    int rc;
    if (!q->ffirst) q->ftau = q->fprev + q->fP;                  /* C-9: tau_prev + P */
    q->fprev = q->ftau;
    rc = follow_sample(q, &x, &v, &a, &cr);
    if (rc < 0) {
        cinc(q, TP3_X3_C_NONFINITE);
        to_fault_nostop(q, TP3_X3_FW_PIECE, TP3_X3_C_A1_R_PIECE);   /* C9 r2 residual exit: a non-finite stored-stop piece (the id is counted inside, drive stage only) */
    } else if (!(tp3_isfinite(x) && tp3_isfinite(v) && tp3_isfinite(a))) {
        cinc(q, TP3_X3_C_NONFINITE);
        to_fault_nostop(q, TP3_X3_FW_NONFINITE, TP3_X3_C_A1_R_PIECE);   /* C9 r2 residual exit: a non-finite follower state */
    } else {
        cmax(q, TP3_X3_C_ADV_MAX, cr);
        ops = 1u + cr * (TP3_X2_OPS_PIECE + 3u);
        if (rc == 0) {
            if (q->ffirst && q->ftau == 0 && (dbits(x) != dbits(q->lat_slot->m.end[0]) || dbits(v) != dbits(q->lat_slot->m.end[1]) ||
                                              dbits(a) != dbits(q->lat_slot->m.end[2]))) cinc(q, TP3_X3_C_JUMP_BAD);
            cinc(q, TP3_X3_C_FOLLOW_TICKS);
            if (q->drive) { q->smp_x = x; q->smp_v = v; q->smp_a = a; q->smp_valid = 1; q->out_fr = TP3_X1_FRAME(q->lat_slot->W[5]); }   /* (X3Ki): the FOLLOW partial sample (site 2 of 2) */
            /*  (S-2): no update of out_v / out_a at a FOLLOW partial sample. The last output (v, a) changes at START (below, step 9), at the stream sample
               (step 7, PLAY / PENDING) and at the snap (`complete`), exactly where ochk_x3.py sets `self.out` (366, :681, :767; its FOLLOW partial branch :711-718 does not). */
            rec(q, TP3_X3_K_FOLLOW, 1u, q->lat_sid, q->lat_g, dbits(x), dbits(v), dbits(a), (uint64_t)q->ftau);
            q->ffirst = 0;
        } else {
            q->ffirst = 0; q->out_fr = TP3_X1_FRAME(q->lat_slot->W[5]);
            complete(q, x, v, a);
        }
    }
    return ops;
}

/* ------------------------------------------------------------------------------------------------ C9 r2 = candidate A1: the fault exits of PLAY / PENDING at speed follow the committed stream to g*, then g*'s stored stop
 * from the copy, and end FAULT at rest; they no longer hand the executor to the fallback stop. Drive stage and drive_at_speed only (q->drive = 0: every function below returns 0 at its first test and the base code of the
 * caller runs unchanged). The mechanism is the existing one: latch with class FAULT takes the private copy of g*'s whole slot (C10, 8,672 B, once, at the fault tick) and re-verifies the COPY; PENDING plays the
 * committed entries to g*; do_switch starts FOLLOW from the copy; `complete` ends FAULT at rest (cls == FAULT, why = a1_why). No copy per commit: g*'s slot is resident at the fault tick, because
 *   (a) g* is the newest committed entry or one of the (at most m = 1 at P < 1 ms, 2 at P >= 1 ms) newest POPPED entries: latch selects g* <= L = newest_g and finds it by lookup, position qt - 1 - (L - g*), key W[3] and
 *       sid (x3 lookup); the pop loop (step 3) only advances qh, it never overwrites a slot; the m newest popped entries stay addressable by the room rule (tp3_x2_commit gate 5 and tp3_x2_room: no entry starts while
 *       qt - qh >= PQ - m; keep_m; tp3_x3_init refuses lead + 2 > PQ - 2), so the only slot X1 writes (the one at qt, aliasing position qt - 128) is never one of them;
 *   (b) a slot is written only by X1 in the servo thread (tp3_x1.c, W aimed at slot qt by tp3_x2.c aim), never concurrently with the memcpy of the same thread; a torn or overwritten copy would fail the
 *       re-verification of the COPY (reverify: W[0..10] and the pieces under W[11], anc / end / sumh under msum), which is the counted residual exit R_REVERIFY;
 *   (c) after the latch qt is frozen: tp3_x3_gate_step refuses every step STOPPING (ACTIVE) and gate 1 ORPHAN (ENDED), so the copy is not even needed for residency, only for the FW_XE overwrite case C10 covers;
 *   (d) a lost slot, or no committed entry at all (qt = 0, after a flush), is the counted residual exit R_LOST / R_NOENTRY.
 * Return of a1_fault / a1_head_bad: 1 = X3 plays on (PENDING or FOLLOW, this tick's sample comes from the normal output step or from follow_out), 0 = not applicable (drive off, not at speed, state): nothing changed, the
 * caller's base code runs; -1 = a residual exit: to_fault_nostop (or the latch's own lost-slot FAULT) was taken here with its own counter, the caller only leaves the tick's play steps. Constant time: one latch at most. */
static int a1_after_latch(tp3_x3 *q, uint32_t a1_why, unsigned c_site)
{
    if (q->st == TP3_X3_ST_FAULT) {                             /* the latch took its lost-slot FAULT (LASTPOP_LOST, NOSTOP, fb_from_stream): a residual exit */
        /* R_LOST is counted by latch itself (a1_latching), at the FAULT it takes */
        return -1;
    }
    if (q->lat_bad) {                                           /* the copy failed its re-verification (STOPSUM_BAD counted by the latch): a residual exit, now, not at the switch */
        to_fault_nostop(q, TP3_X3_FW_STOPSUM, TP3_X3_C_A1_R_REVERIFY);   /* the residual id is counted inside (drive stage) */
        return -1;
    }
    q->a1_why = a1_why;                                         /* PENDING, class FAULT: complete will write a1_why in the FAULT record */
    cinc(q, c_site);
    return 1;
}

/* the sites whose played sample is fine (live tick, call gap, epoch key of the stream, period, range): latch on the standard selection (variant R, else the next checkpoint) at this tick's stream time; PENDING then plays
 * the entries up to g*. A second fault in PENDING continues the stop of the earlier latch from its copy (as C10 does in FOLLOW). a1_why = the FAULT record's why; res_why = the why of the base nostop. */
static int a1_fault(tp3_x3 *q, uint32_t a1_why, uint32_t res_why, unsigned c_site)
{
    int have = 0;
    /* (closures): in PENDING the latched stop continues from its verified copy at any speed (exit 85: site 4 not at speed; site 3 keeps its at-speed gate at its call); PLAY keeps its at-speed test. Sites 1 and 2 test drive_at_speed themselves before they call. */
    if (!q->drive || (q->st != TP3_X3_ST_PLAY && q->st != TP3_X3_ST_PENDING) || (q->st == TP3_X3_ST_PLAY && !drive_at_speed(q))) return 0;
    if (q->st == TP3_X3_ST_PENDING) {
        if (q->lat_valid && q->lat_slot != 0 && q->lat_bad == 0) {   /* the copy of the earlier latch, verified: no new copy */
            follow_continue(q, a1_why);
            cinc(q, c_site);
            return 1;
        }
        to_fault_nostop(q, res_why, TP3_X3_C_A1_R_PEND);   /* the residual id is counted inside (drive stage) */
        return -1;
    }
    (void)newest_g(q, &have);
    if (!have) {                                                /* no committed entry at all */
        to_fault_nostop(q, res_why, TP3_X3_C_A1_R_NOENTRY);   /* the residual id is counted inside (drive stage) */
        return -1;
    }
    q->a1_latching = 1;                                         /* a lost slot of this latch counts R_LOST */
    latch(q, TP3_X3_C_FAULT, TP3_X3_C_FAULT, stream_T(q), 0, 0u);
    q->a1_latching = 0;
    return a1_after_latch(q, a1_why, c_site);
}

/* the sites whose HEAD entry cannot be played (non-finite state, epoch key of the slot, no entry for the tick): the stop must start on the checkpoint before it, g* = ghead - 1 (the newest popped entry, resident), and
 * only when it starts within one period before this tick (r <= P: the variant R rule, 1e6 g* >= T - P), else the executor would jump from the stream to a stop that began earlier; X3 switches at once (T >= 1e6 g*) and
 * plays this tick's follower sample (follow_out). In PENDING the stop needs the head entry itself: residual. */
static int a1_head_bad(tp3_x3 *q, uint32_t why, unsigned c_site, uint64_t ghead, uint32_t r, uint32_t *ops)
{
    int have = 0, ar;
    uint64_t T;
    if (!q->drive || (q->st != TP3_X3_ST_PLAY && q->st != TP3_X3_ST_PENDING) || !drive_at_speed(q)) return 0;
    if (q->st == TP3_X3_ST_PENDING) {
        to_fault_nostop(q, why, TP3_X3_C_A1_R_HEAD_PEND);   /* the residual id is counted inside (drive stage) */
        return -1;
    }
    if (ghead == 0u || (long long)r > q->x2->P) {
        to_fault_nostop(q, why, TP3_X3_C_A1_R_HEAD_PHASE);   /* the residual id is counted inside (drive stage) */
        return -1;
    }
    (void)newest_g(q, &have);
    if (!have) {
        to_fault_nostop(q, why, TP3_X3_C_A1_R_NOENTRY);   /* the residual id is counted inside (drive stage) */
        return -1;
    }
    T = stream_T(q);
    q->a1_latching = 1;
    latch(q, TP3_X3_C_FAULT, TP3_X3_C_FAULT, T, 1, ghead - 1u);
    q->a1_latching = 0;
    ar = a1_after_latch(q, why, c_site);
    if (ar > 0) {
        do_switch(q, T);                                        /* T >= 1e6 g* = lat_tg: the same-tick switch of step 6, which has already run */
        *ops += follow_out(q);
    }
    return ar;
}

/* a valid new period under an A1 stop at speed (site 4): the stream clock is re-based so that this tick's time is the previous output's time plus one NEW period; P := the new period (do_switch hands it to the
 * follower, fP). K3: the stop's full pieces carry no dt, so FOLLOW itself only sets fP. */
static void a1_rebase(tp3_x3 *q)
{
    tp3_x2 *p = q->x2;
    long long tn = (long long)stream_T(q) - p->P + p->P_now;
    p->P = p->P_now;
    q->t_off += tn - (long long)stream_T(q);
}

/* ------------------------------------------------------------------------------------------------ : the one drive output (M-1) */
/* drive_final: the LAST statement of tp3_x3_tick before the status writes, on every path out (the tick has one exit): it computes q->drv from the state AFTER step 9 and rewrites it unconditionally (r3 s.2 table).
 * A PLAY / PENDING / FOLLOW tick that is not the START tick (started_now in PLAY) and has no sample is converted to a FAULT without stored stop (FW_NOSAMPLE, kind FALLBACK). Kinds: IDLE NONE; PLAY and started_now HOLD at
 * (E0.x, +0.0, +0.0) literal constants; PLAY / PENDING / FOLLOW with a sample STREAM; REST HOLD at (rest_x, +0.0, +0.0); FAULT with a standing snap HOLD, FAULT of a driving stream FALLBACK, any other FAULT NONE (the executor
 * keeps its own motion). Constant time: <= 14 stores. */
static void drive_final(tp3_x3 *q)
{
    int st = q->st;
    int start_tick = q->started_now && st == TP3_X3_ST_PLAY;
    int kind = TP3_X3_DK_NONE;
    double x = 0.0, v = 0.0, a = 0.0;
    if ((st == TP3_X3_ST_PLAY || st == TP3_X3_ST_PENDING || st == TP3_X3_ST_FOLLOW) && !q->smp_valid && !start_tick) {
        to_fault_nostop(q, TP3_X3_FW_NOSAMPLE, TP3_X3_C_A1_R_NOSAMPLE);   /* the id is counted inside */
        st = q->st;
    }
    switch (st) {
    case TP3_X3_ST_PLAY: case TP3_X3_ST_PENDING: case TP3_X3_ST_FOLLOW:
        if (start_tick) {
            kind = TP3_X3_DK_HOLD;
            x = q->x2->e0[0]; q->out_fr = q->x2->e0_fr;         /* the START tick: (E0.x, +0.0, +0.0), literal constants for v and a */
        } else if (q->internal_stop_n) {
            kind = TP3_X3_DK_HOLD;
            x = q->internal_stop_s;
        } else {
            kind = TP3_X3_DK_STREAM;
            x = q->smp_x; v = q->smp_v; a = q->smp_a;
        }
        break;
    case TP3_X3_ST_REST:
        kind = TP3_X3_DK_HOLD;
        x = q->rest_x;
        break;
    case TP3_X3_ST_FAULT:
        if (q->rest_valid) { kind = TP3_X3_DK_HOLD; x = q->rest_x; }
        else if (q->fb_from_stream) kind = TP3_X3_DK_FALLBACK;
        break;
    default:
        break;                                                  /* IDLE: NONE */
    }
    q->drv.kind = kind;
    q->drv.x = x;
    q->drv.v = v;
    q->drv.a = a;
    q->frame_req = (kind == TP3_X3_DK_HOLD || kind == TP3_X3_DK_STREAM) && q->exv && !q->rebase_req && ((q->out_fr - q->exv->fr) & 63u) == 1u;     /* what goes out is in the next frame (tp3_frame.h) */
}
/* the last words of a tick with frame_req: what X3 keeps in the executor's numbers goes down with them; the two caches are keyed by those numbers */
static void frame_next(tp3_x3 *q)
{
    q->verified_s1 -= TP3_S_FRAME;
    q->tcur_sv -= TP3_S_FRAME;
    q->teq_valid = 0;
    q->sc_valid = 0;
}

/* At a checked grid endpoint the executor has the preceding command from the last tick.
 * Park before LATE, keep that grid time, and let the ordinary checker and adoption run. */
static int internal_stop_tick(tp3_x3 *q, uint64_t T, uint64_t g, uint32_t r, uint32_t *ops)
{
    tp3_x2 *p = q->x2;
    if (q->internal_stop_n) {
        const tp3_x3_exv *v = q->exv;
        if (!(g == q->internal_stop_g && r == 0u && at_internal_rest(q))) {
            internal_stop_fault(q, TP3_X3_FW_END);
            return 1;
        }
        if (!v->gov_wait && !v->faulted && !v->fault_pending && !v->pose_held && q->verified_ok &&
            q->verified_s1 > q->internal_stop_s && v->prev_s1 > q->internal_stop_s && p->qh != p->qt) {
            const tp3_x2_slot *next = slot_of(q, p->qh);
            if (!(next->W[1] == q->xe && next->W[2] == p->sid && next->m.sid == p->sid && next->W[3] == g + 1u && next->m.epoch == q->xe &&
                  dbits(next->m.anc[0]) == dbits(q->internal_stop_s) && dbits(next->m.anc[1]) == 0u && dbits(next->m.anc[2]) == 0u)) {
                internal_stop_fault(q, TP3_X3_FW_END);
                return 1;
            }
            rec(q, TP3_X3_K_INTERNAL_RESUME, 0u, p->sid, g, dbits(q->internal_stop_s), p->n - q->internal_stop_n, q->xe, T);
            q->internal_stop_n = 0u;
            return 0;
        }
        if (p->n - q->internal_stop_n > 10ull * (uint64_t)p->wait_ticks) {
            if (!q->live_raised) {
                q->live_raised = 1;
                cinc(q, TP3_X3_C_LIVENESS);
                if (!q->drv_req) q->drv_req = TP3_X3_DQ_LIVENESS;
            }
            internal_stop_fault(q, TP3_X3_FW_END);
            return 1;
        }
    } else {
        if (!q->drive || p->qh == 0u) return 0;
        const tp3_x2_slot *entry = slot_of(q, p->qh - 1u);
        if (!(entry->m.flags & TP3_X1_F_INTERNAL_STOP)) return 0;
        uint32_t n1 = (uint32_t)(entry->W[5] >> 32), n2;
        double s = bitsd(entry->W[10]), x, v, a;
        if (!(r == 0u && entry->m.epoch == q->xe && entry->m.commit_tick < p->n &&
              (entry->W[5] & TP3_X1_F_INTERNAL_STOP) && !(entry->W[5] & (TP3_X1_F_HEAD | TP3_X1_F_LAND)) &&
              n1 > 0u && n1 <= TP3_X1_CAP1 && (uint32_t)entry->W[6] == 0u && tp3_x3_internal_stop(q, s) &&
              !reverify(q, entry, g, &n2) && dbits(entry->m.end[0]) == dbits(s) &&
              dbits(entry->m.end[1]) == 0u && dbits(entry->m.end[2]) == 0u)) {
            to_fault_nostop(q, TP3_X3_FW_END, TP3_X3_C_R_END_GATE);
            return 1;
        }
        double anc_v = entry->m.anc[1];
        if (anc_v < 0.0 && anc_v >= TP3_X1_VNEG) anc_v = 0.0;   /* same as the preceding drive command */
        x = entry->m.anc[0]; v = entry->m.anc[1]; a = entry->m.anc[2];
        /* Reconstruct the complete step without the partial player's PAST counter. */
        for (uint32_t k = 0u; k < n1; k++) {
            double j = bitsd(entry->W[TP3_X1_HDRW + 2u * k]);
            double h = bitsd(entry->W[TP3_X1_HDRW + 2u * k + 1u]);
            tp3_piece_eval(x, v, a, j, h, &x, &v, &a);
        }
        *ops = n1 * TP3_X2_OPS_PIECE + 4u;                      /* endpoint difference and three absolute values */
        if (!(fabs(x - s) <= TP3_X1_EPS && fabs(v) <= TP3_X1_INTERNAL_REST && fabs(a) <= TP3_X1_INTERNAL_REST &&
              dbits(q->exv->x_s) == dbits(entry->m.anc[0]) && dbits(q->exv->x_v) == dbits(anc_v) &&
              dbits(q->exv->x_a) == dbits(entry->m.anc[2]))) {
            to_fault_nostop(q, TP3_X3_FW_END, TP3_X3_C_R_END_GATE);
            return 1;
        }
        q->internal_stop_n = p->n;
        q->internal_stop_g = g;
        q->internal_stop_s = s;
        p->sid = entry->m.sid;
        rec(q, TP3_X3_K_INTERNAL_REST, 0u, p->sid, g, dbits(s), dbits(x), dbits(v), dbits(a));
    }
    p->out_x = q->internal_stop_s;
    p->out_v = p->out_a = q->out_v = q->out_a = 0.0;
    q->smp_valid = 1;
    q->t_off -= p->P;
    return 1;
}

const tp3_x3_drv *tp3_x3_drive_out(const tp3_x3 *q) { return &q->drv; }   /* read by tp3mod.c's x3_drive_glue after tp3_x3_tick */

int tp3_x3_drive_req(tp3_x3 *q)                                 /* b / : 0 or a TP3_X3_DQ_* code of this tick, read AND cleared once per tick */
{
    int r = q->drv_req;
    q->drv_req = 0;
    return r;
}

int tp3_x3_fault_latched(const tp3_x3 *q)                       /* a fault-class stop (REFUSE, FAULT, HB, or fault_pending3) is latched and not yet at rest */
{
    if (q->st != TP3_X3_ST_PENDING && q->st != TP3_X3_ST_FOLLOW) return 0;
    return q->lat_cls == TP3_X3_C_REFUSE || q->lat_cls == TP3_X3_C_FAULT || q->lat_cls == TP3_X3_C_HB || q->lat_cls == TP3_X3_C_STALE || q->fault_pending3 != 0 || q->ffault != 0u;   /* C10: a second fault latched in FOLLOW is a fault-class stop until it is at rest */
}

/* C1-C16 (START gate): the accessors of the compared span, read by the module's span gate after tp3_x3_tick. Constant time, no side effect. */
double tp3_x3_span(const tp3_x3 *q) { return q->verified_s1; }   /* V: 0.0 before the first pass of an epoch (the flush zeroes it) */
int tp3_x3_span_on(const tp3_x3 *q)                             /* 1 iff the drive stage runs, in every X2 / X3 state (a governed forward tick outside a stream, kind NONE, is capped at V too) */
{
    return q->drive != 0;
}
uint64_t tp3_x3_teq_equal_ep(const tp3_x3 *q) { return q->teq_equal_ep; }

/* ------------------------------------------------------------------------------------------------ status block 3 */
static void status_out(tp3_x3 *q)
{
    tp3_x3_status *s = q->ss;
    unsigned k;
    for (k = 0u; k < TP3_X3_NCNT_ALL / 2u; k++) {               /* BOUND: 28 words (4 .. 31); counter 2k low half, 2k + 1 high half; id 49 = FOLLOW_CONTINUES (C10; 0 until a second fault continues a stored stop); words 29 .. 31 are the six drive counters (0 with drive = 0) */
        uint64_t lo = q->cnt[2u * k], hi = q->cnt[2u * k + 1u];
        atomic_store_explicit(&s->w[TP3_X3_CNTW + k], lo | (hi << 32), memory_order_relaxed);
    }
    atomic_store_explicit(&s->w[3], (uint64_t)(uint32_t)q->st | ((uint64_t)q->gen << 32), memory_order_release);   /* word 3 LAST and release: a reader that acquires it sees this tick's counters (SX_MISMATCH) or newer */
}

/* ------------------------------------------------------------------------------------------------ S0 (B7): the shadow refresh stamp */
void tp3_x3_split_init(tp3_x3 *q, const _Atomic uint64_t *stamp, tp3_snap *snap, tp3_split_status *sst, tp3_spl_log *slog)
{
    memset(&q->sp, 0, sizeof q->sp);
    q->sp.stamp = stamp;
    q->sp.snap = snap;
    q->sp.sst = sst;
    q->sp.slog = slog;
}

void tp3_x3_split_cfg(tp3_x3 *q, uint64_t cfg_id, uint64_t L)
{
    if (cfg_id != q->sp.cfg_id || L != q->sp.L) {
        q->held_land_rs = 0;
        gr_revoke(q, TP3_X3_RV_SPLITCFG);
    }   /* v14 R10: X3's own cfg identity changes (the module's cfg_take revoked first, R4) */
    q->sp.cfg_id = cfg_id;
    q->sp.L = L;
}

void tp3_x3_split_age_init(tp3_x3 *q, tp3_split_age *age)       /* setup only (after tp3_x3_split_init, which zeroes the state) */
{
    q->sp.age_blk = age;
}

static void spl(tp3_x3 *q, uint32_t kind, uint32_t reason, uint64_t w2, uint64_t w3, uint64_t w4, uint64_t w5, uint64_t w6)   /* one split-log record; a full log drops and counts */
{
    tp3_spl_log *l = q->sp.slog;
    uint64_t prod = atomic_load_explicit(&l->prod, memory_order_relaxed), cons = atomic_load_explicit(&l->cons, memory_order_acquire);
    volatile uint64_t *r;
    if (prod - cons >= TP3_SPL_LOG) {
        q->sp.logdrop++;
        return;
    }
    r = (volatile uint64_t *)&l->rec[prod & (TP3_SPL_LOG - 1u)][0];
    r[0] = q->x2->n;
    r[1] = (uint64_t)kind | ((uint64_t)reason << 8);
    r[2] = w2;
    r[3] = w3;
    r[4] = w4;
    r[5] = w5;
    r[6] = w6;
    atomic_thread_fence(memory_order_release);
    r[7] = q->x2->n;                                            /* last */
    atomic_store_explicit(&l->prod, prod + 1u, memory_order_release);
}

static inline uint64_t sat32(long long v) { return v <= 0 ? 0u : (v > 0xFFFFFFFFll ? 0xFFFFFFFFull : (uint64_t)v); }

/* the JUDGE REFUSAL WORD. The judge (tp3chk) is the only writer of Seg-V steps.hb in the product (the word is otherwise unused there; X1 takes its heartbeat from Seg-I
 * steps_hb, tp3mod.c:2559; the Seg-V word is read as a heartbeat only by the harness fallback at tp3_x1.c:529). One 64-bit word, one aligned atomic store by the judge, one acquire load here:
 *   bits 63..32 E = the executor epoch counter (xe >> 32), bits 31..24 G = the low 8 bits of the stream generation (xe & 0xFF; INFORMATION ONLY, never compared), bits 23..20 kind (1 step, 2 cell,
 *   3 chunk, as the judge's RK_ enum; other = unknown), bits 19..0 count (1 .. 0xFFFFF, wraps to 1, never 0), counting every REFUSE verdict of the judge in the live E; written BEFORE the judge's log record.
 * Decode (fail-safe, on the epoch counter E ALONE, on both sides): E of the word equals this tick's q->xe >> 32, AND the count differs from jr_cnt, AND the kind is nonzero = a refusal, whatever the kind
 * and whatever the generation (an unknown kind counts in jr_unk and still faults); another E, or an unchanged count, is ignored. jr_cnt restarts at 0 only when E changes (the judge's count restarts
 * only when E changes, so after a generation change both counts go on). Work: one load, up to four compares, no loop. Action (the existing machinery of the C13 / C14 requests): request
 * TP3_X3_DQ_JUDGE (the first code of the tick wins) -> the module raises the drive FAULT level, prints ONE error line per epoch, plays the stored stop if a stream plays, FAULT at rest; while no stream
 * is ACTIVE (X2 NOSTREAM, WAIT, ENDED) refuse_wait holds START in the tick of the request (step 9 reads hold = any_level || refuse_wait, drive_step9) and from the NEXT tick on the X3 FAULT STATE holds it: the module raises the drive FAULT level after this tick, the next tick takes it as lv[L_FAULT] and the FAULT-level rule (to_fault_level, for X3 IDLE or REST) makes X3 FAULT before step 9, and any_level tests st == FAULT, not the level; a resume (gen bump) flush clears refuse_wait but keeps REST / FAULT (keep_state), so START stays withheld until an abort-epoch flush sets X3 IDLE and the epoch counter changes:
 * tp3_x2.c wait_check starts the stream only at :258 and :263, both after the start_hold test (257, :262); the HEAD commit sets nstep_q = 0 and wait_n0 = n (369-370), so the tick of the HEAD
 * commit starts nothing (nstep_q >= lead and n - wait_n0 >= wait_ticks are both false), and the 20 ms timeout honours the hold (262). In X3 FAULT nothing is added. */
void tp3_x3_judge_init(tp3_x3 *q, const _Atomic uint64_t *word)
{
    q->jr = word;
    q->jr_cnt = 0u;
    q->jr_xe = q->xe >> 32;
}
static void judge_word(tp3_x3 *q)
{
    uint64_t w;
    uint32_t cnt, kind;
    if (!q->jr) return;
    if (q->jr_xe != (q->xe >> 32)) { q->jr_xe = q->xe >> 32; q->jr_cnt = 0u; }
    w = atomic_load_explicit(q->jr, memory_order_acquire);
    if ((uint32_t)(w >> 32) != (uint32_t)(q->xe >> 32)) return;   /* another epoch: ignored (the generation bits are never looked at) */
    cnt = (uint32_t)(w & 0xFFFFFu);
    if (cnt == q->jr_cnt) return;
    q->jr_cnt = cnt;
    kind = (uint32_t)((w >> 20) & 0xFu);
    if (kind == 0u) return;                                     /* no refusal recorded under this count */
    if (kind > 3u) q->jr_unk++;
    q->jr_n++;
    if (q->st == TP3_X3_ST_FAULT || !q->drive) return;
    if (!q->drv_req) q->drv_req = TP3_X3_DQ_JUDGE;
    if (q->x2->st != TP3_X2_ST_ACTIVE) q->refuse_wait = 1;     /* START stays withheld for the rest of the epoch whatever the X2 state (step 9 reads refuse_wait); cleared at the flush */
}
/* B7, once per tick in the X3 tick before the EVENTS step (2a s.4 "RT operations"). The age clock runs while a stream is committed: X2 WAIT or ACTIVE and X3 IDLE,
 * PLAY, PENDING or FOLLOW (it restarts at 0 when it starts; REST is not counted). Trip: age > N_trip = floor(4 ms / P) ticks; the episode latch counts one
 * missed refresh per run of ticks above N_trip (errata s.9). A new stamp (W0 != the last one read whole) is copied, its tail re-read (W0, W15 equal, else retried
 * next tick, counted torn), then checked ONCE: hash over W1 .. W7, W9, W10; epoch = xe; (cfg_id, L) = RT's own; serial > the last adopted; the committed horizon:
 * g_first <= the oldest unplayed (gidx at qh) <= g_last <= the newest committed, every g_first .. g_last resident in the queue by position and key, and D = the
 * word hash of their W11 words (no pending slot). A stamp whose g_last is below the oldest unplayed, or one that comes while no stream runs, counts
 * STALE. Bounds: idle 4 compares + 1 load; a new stamp 16 copies + 2 re-reads + 10 hashed words (+ the snapshot tick, W11) + <= 128 x (2 key compares + 1 hashed word). NOTHING ACTS. F3: a torn read on more than N_trip consecutive ticks (torn_run, reset by any whole or unchanged read) counts ONE REF_BAD, reason TORN, at run N_trip + 1; +1 store on an idle or new-stamp tick, ~5 ops on a torn tick. */
static void split_stamp(tp3_x3 *q, unsigned *charge)
{
    tp3_x3_sp *sp = &q->sp;
    tp3_x2 *p = q->x2;
    const _Atomic uint64_t *s = sp->stamp;
    uint64_t *w = sp->cp, h = TP3_X1_FNV0, r0;                  /* the copy lives in the state (no array on the stack) */
    uint32_t reason = 0u;
    unsigned k;
    int run, arun;
    if (!s) return;
    run = (p->st == TP3_X2_ST_WAIT || p->st == TP3_X2_ST_ACTIVE) &&
          (q->st == TP3_X3_ST_IDLE || q->st == TP3_X3_ST_PLAY || q->st == TP3_X3_ST_PENDING || q->st == TP3_X3_ST_FOLLOW);
    /*  (candidate): the age run. arun = run (the observer, unchanged) OR a freshly committed resume stream: drive, X2 WAIT and X3 REST (the HEAD gate has proved the anchor at rest_x, v = a = 0). X3 REST with X2 NOSTREAM, ENDED or ACTIVE is NOT an age run (stamp = STALE as before).
     * The age state (snap_have, ag_pend, ag_a, ag_bok, ag_P) starts once per age run and is kept through REST-WAIT -> ACTIVE: START does not touch it. A new stream (sid) or an interruption of the age run starts it again; xe in age_have voids an adoption of an older generation. No loop, no division here. */
    arun = run || (q->drive && p->st == TP3_X2_ST_WAIT && q->st == TP3_X3_ST_REST);
    if (!arun) {
        sp->ag_run = 0;
    } else if (!sp->ag_run || (sp->ag_sid != (uint64_t)p->sid && p->st == TP3_X2_ST_WAIT)) { /* A PLAY seam does not restart age. */
        sp->ag_run = 1;
        sp->ag_sid = (uint64_t)p->sid;
        sp->snap_have = 0;
        sp->ag_pend = 0;
        sp->ag_a = 0u;
        sp->ag_bok = 0;
        sp->ag_P = 0;
    }
    if (q->drive && arun && sp->ag_P != p->P_now) {             /* B = floor(24 ms / P) for this age run, recomputed at a period change (once per age run and per change, the K division helper); a valid change inside an age run is a miss */
        rtapi_u32 rb = 0;
        int pv = p->P_now >= 1 && p->P_now <= TP3_X2_P_MAX;
        sp->ag_bok = pv;
        sp->ag_b = pv ? (uint32_t)rtapi_div_u64_rem((rtapi_u64)TP3_X3_AGE_NS, (rtapi_u32)p->P_now, &rb) : 0u;
        if (pv && sp->ag_P != 0) age_miss(q, TP3_AG_R_PERIOD, age_have(q) ? p->n - sp->snap_tick : 0u);
        sp->ag_P = p->P_now;
    }
    if (q->drive && arun && sp->ag_bok && age_have(q) && p->qh != p->qt) {        /* the age of the adopted snapshot tick, a = n - S, checked BEFORE this tick's stamp read and adoption; a = B is compliant, a = B + 1 is the miss (idiom !(a <= B)). Only while a step is left to play: without one no stamp can be adopted (STALE below), and the stored stop is running anyway */
        uint64_t a = p->n - sp->snap_tick;
        sp->ag_a = a > (uint64_t)TP3_U32_MAX ? (uint32_t)TP3_U32_MAX : (uint32_t)a;
        if (a > sp->ag_amax) sp->ag_amax = a;
        if (!(a <= (uint64_t)sp->ag_b)) age_miss(q, TP3_AG_R_AGE, a);
    }
    if (!run) {
        sp->run = 0;
    } else {
        if (!sp->run) { sp->run = 1; sp->age = 0u; sp->miss_latched = 0; sp->have_adopt = 0; sp->P = 0; sp->torn_run = 0u; }
        if (sp->P != p->P_now) {                                /* N_trip from the period, once per run and at a period change (the K division helper) */
            rtapi_u32 r32 = 0;
            sp->P = p->P_now;
            sp->ntrip = (sp->P >= 1 && sp->P <= TP3_X2_P_MAX) ? (uint32_t)rtapi_div_u64_rem((rtapi_u64)4000000u, (rtapi_u32)sp->P, &r32) : 0u;
        }
        if (sp->age != TP3_U32_MAX) sp->age++;
        if (sp->ntrip && sp->age > sp->ntrip) {
            if (!sp->miss_latched) {
                sp->miss_latched = 1;
                sp->n_miss++;
                if (p->st == TP3_X2_ST_WAIT) sp->n_miss_wait++;        /* 2a s.4 row WAIT / START: MISSED_REF_WAIT */
                spl(q, TP3_SPL_K_MISS, 0u, sp->last_serial, sp->age, sp->ntrip, sp->n_miss, (uint64_t)(uint32_t)p->st | ((uint64_t)(uint32_t)q->st << 8));
            }
            if (sp->miss_ticks != TP3_U32_MAX) sp->miss_ticks++;
        }
    }
    /* a seqlock read: the checker writes W0 (start mark), a release fence, W1 .. W14, a release fence, W15 (end mark); RT reads W15 first (acquire), the body,
     * an acquire fence, then W0: equal, or the checker was writing (read again next tick) */
    w[TP3_ST_SEQ2] = atomic_load_explicit(&s[TP3_ST_SEQ2], memory_order_acquire);
    if (q->x1->scout_enabled) *charge += 1u; /* stamp end mark */
    if (w[TP3_ST_SEQ2] == sp->last_seq) {
        sp->torn_run = 0u;                                      /* F3: the torn run counts consecutive torn reads only */
        return;
    }
    if (q->x1->scout_enabled) *charge += 16u; /* 15 copied words and one re-read */
    for (k = 0u; k < 15u; k++) w[k] = atomic_load_explicit(&s[k], memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    r0 = atomic_load_explicit(&s[TP3_ST_SEQ], memory_order_relaxed);
    if (r0 != w[TP3_ST_SEQ2] || w[0] != w[TP3_ST_SEQ2]) {      /* the checker is writing it: read again next tick */
        sp->n_torn++;
        if (run) {                                              /* F3: a stamp torn on more than N_trip consecutive ticks is ONE refresh failure (REF_BAD, reason TORN), as the age path's episode: counted once, at the tick the run reaches N_trip + 1 */
            if (sp->torn_run != TP3_U32_MAX) sp->torn_run++;
            if (sp->ntrip && sp->torn_run == sp->ntrip + 1u) {
                sp->n_bad++;
                spl(q, TP3_SPL_K_BAD, TP3_SPL_R_TORN, sp->last_serial, sp->torn_run, sp->ntrip, sp->n_torn, (uint64_t)(uint32_t)p->st | ((uint64_t)(uint32_t)q->st << 8));   /* BAD / TORN: w2 last serial, w3 torn run, w4 N_trip, w5 n_torn, w6 x2 state | x3 state << 8 */
            }
        }
        return;
    }
    sp->last_seq = w[0];
    sp->torn_run = 0u;                                          /* F3: a whole stamp ends the torn run */
    sp->n_seen++;
    if (!arun) {                                                /* no stream is committed (a stamp in flight at a stream end or an epoch change; REST with no WAIT stream is bare REST): nothing to judge */
        sp->n_stale++;
        spl(q, TP3_SPL_K_STALE, 0u, w[TP3_ST_SERIAL], w[TP3_ST_GFIRST], w[TP3_ST_GLAST], 0u, 0u);
        return;
    }
    if (q->x1->scout_enabled) *charge += 11u; /* W1..7, SNAP/PUB ns, source tick and SID */
    for (k = 1u; k <= 7u; k++) h = tp3_x1_hash_word(h, w[k]);
    h = tp3_x1_hash_word(h, w[TP3_ST_SNAP_NS]);
    h = tp3_x1_hash_word(h, w[TP3_ST_PUB_NS]);
    h = tp3_x1_hash_word(h, w[TP3_ST_SNAP_TICK]);               /* the snapshot tick is sealed with the stamp (format version 11); a mismatch is the existing REF_BAD / R_HASH, nothing else reads it here */
    h = tp3_x1_hash_word(h, w[TP3_ST_SID]);
    if (h != w[TP3_ST_HASH]) reason |= TP3_SPL_R_HASH;
    if (w[TP3_ST_EPOCH] != q->xe) reason |= TP3_SPL_R_EPOCH;
    if (w[TP3_ST_CFG] != sp->cfg_id || w[TP3_ST_L] != sp->L) reason |= TP3_SPL_R_CFG;
    if (!(w[TP3_ST_SERIAL] > sp->last_serial)) reason |= TP3_SPL_R_SERIAL;
    if (!reason && q->drive && !age_key_ok(q, w)) {             /* bad provenance (no matching entry of RT's own tick history, from the future, backwards, or older than the window): REF_BAD below, no adoption, the known age is neither refreshed nor lost, no instant miss */
        reason |= TP3_SPL_R_SNAPKEY;
        sp->ag_n_keybad++;
    }
    if (!reason && (p->qh == p->qt || w[TP3_ST_GLAST] < tp3_x2_slot_of(p, p->qh)->W[3])) {   /* nothing of it is still unplayed */
        sp->n_stale++;
        spl(q, TP3_SPL_K_STALE, 0u, w[TP3_ST_SERIAL], w[TP3_ST_GFIRST], w[TP3_ST_GLAST], 0u, 0u);
        return;
    }
    if (!reason) {
        uint64_t g0 = w[TP3_ST_GFIRST], g1 = w[TP3_ST_GLAST], gold = tp3_x2_slot_of(p, p->qh)->W[3], L, d = TP3_X1_FNV0;
        int have = 0;
        L = newest_g(q, &have);
        if (!(g0 <= gold)) reason |= TP3_SPL_R_COVER;
        if (!have || g1 > L || g1 - g0 >= TP3_X2_PQ) reason |= TP3_SPL_R_RANGE;
        if (!reason && (L - g0 >= p->qt || L - g0 >= TP3_X2_PQ)) reason |= TP3_SPL_R_RESIDENT;   /* r2 ( RT MINOR-1): the position bounds once, at g0 (L - g is largest there) */
        uint64_t key[8] = {p->queue_revision, p->qh, p->qt, q->xe,
                           g0, g1, w[TP3_ST_D], w[TP3_ST_SID]};
        int cacheable = q->x1->sparse_wait && p->queue_revision != ~0ull;
        int hit = cacheable && sp->resident_valid &&
            memcmp(key, sp->resident_key, sizeof key) == 0;
        if (q->x1->sparse_wait) *charge += 8u;
        if (!hit && !reason && q->x1->scout_enabled)
            *charge += 8u * (unsigned)(g1 - g0 + 1u); /* slot lookup, identity and digest */
        for (uint64_t off = 0; !hit && !reason && off <= g1 - g0; off++) { /* BOUND: g1 - g0 < PQ */
            uint64_t g = g0 + off;
            const tp3_x2_slot *e = tp3_x2_slot_of(p, p->qt - 1u - (L - g));
            if (e->W[3] != g || e->W[2] != e->m.sid || e->W[1] != q->xe || e->m.epoch != q->xe ||
                (g == g0 && e->m.sid != w[TP3_ST_SID])) { reason |= TP3_SPL_R_RESIDENT; break; }
            d = tp3_x1_hash_word(d, e->W[11]);
        }
        if (!hit && !reason && d != w[TP3_ST_D]) reason |= TP3_SPL_R_DIGEST;
        if (cacheable && !reason && !hit) {
            memcpy(sp->resident_key, key, sizeof key);
            sp->resident_valid = 1;
            *charge += 8u;
        }
    }
    if (reason) {                                               /* REF_BAD: counted and logged, no reset (the missed-refresh path) */
        sp->n_bad++;
        spl(q, TP3_SPL_K_BAD, reason, w[TP3_ST_SERIAL], w[TP3_ST_GFIRST], w[TP3_ST_GLAST], 0u, 0u);
        return;
    }
    {   /* adopted: L_c = t_adopt - W9 on the one system clock (errata s.3); one clock read per adopted stamp, not per tick */
        long long t = q->x2->chk->clock ? q->x2->chk->clock() : 0, lc = t - (long long)w[TP3_ST_SNAP_NS];
        long long d1 = (long long)w[TP3_ST_PUB_NS] - (long long)w[TP3_ST_SNAP_NS], d2 = t - (long long)w[TP3_ST_PUB_NS];
        if (run) {                                              /* the observer statistics and the 4 ms clock move only in an observer run; an adoption in REST-WAIT (arun, not run) leaves every one of them as it was */
            if (d1 < 0 || d2 < 0) sp->n_clock++;
            if (lc > sp->lc_max) sp->lc_max = lc;
            sp->lc_last = lc;
            sp->lc_sum += sat32(lc);
            if (sp->have_adopt && p->n - sp->last_adopt > sp->gap_max) sp->gap_max = (uint32_t)(p->n - sp->last_adopt > 0xFFFFFFFFull ? 0xFFFFFFFFull : p->n - sp->last_adopt);
            sp->have_adopt = 1;
            sp->last_adopt = p->n;
            sp->age = 0u;
            sp->miss_latched = 0;
        }
        if (p->st == TP3_X2_ST_WAIT && w[TP3_ST_SID] == p->sid)
            p->wait_stamp_sid = p->sid;
        sp->last_serial = w[TP3_ST_SERIAL];
        q->sp_auth_hash = w[TP3_ST_HASH];                       /* the hash of THIS adopted stamp (verified above: R_HASH), kept with its serial; cp[] is overwritten by later, possibly refused, stamps */
        if (q->drive) {                                         /* the age of record. a is set to n - S (never to 0): a late read keeps its true age; counted before the adoption took effect on the tick check, and here a first adoption with a > B is a miss (E latch, pending stop) */
            int first = !age_have(q);
            uint64_t a = p->n - w[TP3_ST_SNAP_TICK];
            sp->snap_tick = w[TP3_ST_SNAP_TICK];
            sp->snap_xe = q->xe;
            sp->snap_have = 1;
            sp->ag_a = a > (uint64_t)TP3_U32_MAX ? (uint32_t)TP3_U32_MAX : (uint32_t)a;
            if (a > sp->ag_amax) sp->ag_amax = a;
            if (sp->ag_bok && !(a <= (uint64_t)sp->ag_b)) age_miss(q, first ? TP3_AG_R_FIRST_LATE : TP3_AG_R_AGE, a);
        }
        sp->n_ok++;
        spl(q, TP3_SPL_K_OK, 0u, w[TP3_ST_SERIAL], w[TP3_ST_GFIRST], w[TP3_ST_GLAST], (uint64_t)(lc > 0 ? lc : 0), sat32(d1) | (sat32(d2) << 32));
    }
}

/* RT is the sole writer. AGE is a tick sample. Every other counter is
 * visible on its first dirty tick and at a full report or regime exit. */
static void status_word(_Atomic uint64_t *dst, uint64_t *last,
                        unsigned index, uint64_t value, int full)
{
    if (!last) {
        atomic_store_explicit(&dst[index], value, memory_order_relaxed);
        return;
    }
    if (full || last[index] != value) {
        atomic_store_explicit(&dst[index], value, memory_order_relaxed);
        last[index] = value;
    }
}

/* B7 / : the snapshot for the checker and the split counters, at the end of the X3 tick (after status block 3): 16 + 16 stores */
static void split_out(tp3_x3 *q)
{
    tp3_x3_sp *sp = &q->sp;
    tp3_x2 *p = q->x2;
    _Atomic uint64_t *n, *c;
    int have = 0, hold = p->qh != p->qt;
    uint64_t gnew, first_sid = p->sid;
    if (!sp->stamp) return;
    n = sp->snap->w;
    c = sp->sst->w;
    gnew = newest_g(q, &have);
    if (hold) first_sid = tp3_x2_slot_of(p, p->qh)->m.sid;
    if (q->drive) {                                             /* RT's own history of the snapshot it publishes this tick (tick, xe, sid, gold), the key a stamp's snapshot tick must match: 4 plain stores, an index step with a compare (no division, no modulo) */
        uint32_t hi = sp->snh_w + 1u;
        if (hi >= TP3_X3_AGE_H) hi = 0u;
        sp->snh_w = hi;
        sp->snh[hi].tick = p->n;
        sp->snh[hi].xe = q->xe;
        sp->snh[hi].sid = first_sid;
        sp->snh[hi].gold = hold ? tp3_x2_slot_of(p, p->qh)->W[3] : 0u;
        sp->snh_n = p->n;
    }
    atomic_store_explicit(&n[TP3_SN_SEQ], p->n, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    atomic_store_explicit(&n[TP3_SN_TICK], p->n, memory_order_relaxed);
    int sparse = q->x1->sparse_wait && q->drive && p->st == TP3_X2_ST_WAIT &&
                 q->st == TP3_X3_ST_IDLE;
    int full = !sparse || !sp->snapshot_valid || q->x1->full_report;
    uint64_t *split_last = sparse ? sp->sp_published : NULL;
    uint64_t *age_last = sparse ? sp->age_published : NULL;
    uint64_t key[8] = {p->st, q->st, p->qh, p->qt, p->queue_revision,
                       p->join_count, q->xe, p->sid};
    if (full || !sp->snapshot_valid || p->queue_revision == ~0ull ||
        memcmp(sp->snapshot_key, key, sizeof key)) {
        atomic_store_explicit(&n[TP3_SN_XE], q->xe, memory_order_relaxed);
        atomic_store_explicit(&n[TP3_SN_SID], first_sid, memory_order_relaxed);
        atomic_store_explicit(&n[TP3_SN_GOLD], hold ? tp3_x2_slot_of(p, p->qh)->W[3] : 0u, memory_order_relaxed);
        atomic_store_explicit(&n[TP3_SN_GNEW], have ? gnew : 0u, memory_order_relaxed);
        atomic_store_explicit(&n[TP3_SN_ST], (uint64_t)(uint32_t)p->st | ((uint64_t)(uint32_t)q->st << 8) | ((uint64_t)hold << 16) | ((uint64_t)have << 17), memory_order_relaxed);
        atomic_store_explicit(&n[TP3_SN_DEPTH], p->qt - p->qh, memory_order_relaxed);
        atomic_store_explicit(&n[TP3_SN_NS], 0u, memory_order_relaxed);   /* reserved: no clock read per tick (the stamp tick reads the clock once) */
        for (unsigned k = 0; k < TP3_SN_JOINS; k++) {
            uint64_t g = 0, sid = 0;
            if (k < p->join_count) {
                unsigned i = (p->join_head + k) & 3u;
                g = p->joins[i].g;
                sid = p->joins[i].sid;
            }
            atomic_store_explicit(&n[TP3_SN_JOIN0 + 2u * k], g, memory_order_relaxed);
            atomic_store_explicit(&n[TP3_SN_JOIN0 + 2u * k + 1u], sid, memory_order_relaxed);
        }
        if (sparse) memcpy(sp->snapshot_key, key, sizeof key);
        sp->snapshot_valid = sparse;
    }
    atomic_thread_fence(memory_order_release);
    atomic_store_explicit(&n[TP3_SN_SEQ2], p->n, memory_order_relaxed);
    status_word(c, split_last, TP3_SP_OK, sp->n_ok, full);
    status_word(c, split_last, TP3_SP_BAD, sp->n_bad, full);
    status_word(c, split_last, TP3_SP_STALE, sp->n_stale, full);
    status_word(c, split_last, TP3_SP_MISS, (sp->n_miss & 0xFFFFFFFFull) | (sp->n_miss_wait << 32), full);
    status_word(c, split_last, TP3_SP_MISS_TICKS, sp->miss_ticks, full);
    status_word(c, split_last, TP3_SP_SERIAL, sp->last_serial, full);
    status_word(c, split_last, TP3_SP_AGE, (uint64_t)sp->age | ((uint64_t)sp->ntrip << 32), 1);
    status_word(c, split_last, TP3_SP_LC_MAX, (uint64_t)(sp->lc_max > 0 ? sp->lc_max : 0), full);
    status_word(c, split_last, TP3_SP_LC_SUM, sp->lc_sum, full);
    status_word(c, split_last, TP3_SP_GAP_MAX, sp->gap_max, full);
    status_word(c, split_last, TP3_SP_DEFER, (uint64_t)p->hcap_defer | ((sp->room_defer > 0xFFFFFFFFull ? 0xFFFFFFFFull : sp->room_defer) << 32), full);
    status_word(c, split_last, TP3_SP_LOGDROP, sp->logdrop, full);
    status_word(c, split_last, TP3_SP_TORN, sp->n_torn, full);
    status_word(c, split_last, TP3_SP_CLOCK, sp->n_clock, full);
    status_word(c, split_last, TP3_SP_SEEN, sp->n_seen, full);
    status_word(c, split_last, TP3_SP_LC_LAST, (uint64_t)(sp->lc_last > 0 ? sp->lc_last : 0), full);
    if (q->drive && sp->age_blk) {                              /* the age observation block, 16 relaxed stores; observation only (nothing in RT reads it) */
        _Atomic uint64_t *g = sp->age_blk->w;
        status_word(g, age_last, TP3_AG_AGE, (uint64_t)sp->ag_a | ((uint64_t)sp->ag_b << 32), 1);
        status_word(g, age_last, TP3_AG_SNAP, sp->snap_have ? sp->snap_tick : 0u, full);
        status_word(g, age_last, TP3_AG_AMAX, sp->ag_amax, full);
        status_word(g, age_last, TP3_AG_N_OVER, sp->ag_n_over, full);
        status_word(g, age_last, TP3_AG_N_KEYBAD, sp->ag_n_keybad, full);
        status_word(g, age_last, TP3_AG_N_STOP, sp->ag_n_stop, full);
        status_word(g, age_last, TP3_AG_LAT, (sp->ag_lat ? (1ull << 63) : 0ull) | ((uint64_t)sp->ag_reason << 32) | (sp->ag_e & 0xFFFFFFFFull), full);
        status_word(g, age_last, TP3_AG_MISS_TICK, sp->ag_miss_tick, full);
        status_word(g, age_last, TP3_AG_MISS_A, sp->ag_miss_a, full);
        status_word(g, age_last, TP3_AG_N_FIRST_LATE, sp->ag_n_first_late, full);
        status_word(g, age_last, TP3_AG_N_PERIOD, sp->ag_n_period, full);
        status_word(g, age_last, TP3_AG_N_NOACT, sp->ag_n_noact, full);
        status_word(g, age_last, TP3_AG_N_WAKE, sp->ag_n_wake, full);
        status_word(g, age_last, TP3_AG_N_HOLD, sp->ag_n_hold, full);
        status_word(g, age_last, TP3_AG_STOP_TICK, sp->ag_stop_tick, full);
        status_word(g, age_last, TP3_AG_STOP_S, sp->ag_stop_s, full);
    }
}

/* ------------------------------------------------------------------------------------------------ the tick (r2 s.2.1) */
/* v28: the accepted job transition ends the section. The job's LAND rest at the section end s = L is s = +0.0 of the next section: every position word X3 / X2 carry across the flush
 * moves there. rest_seq, rest_g and reason stay (the producer's stage 4 reads state and rest_seq); status word 1 follows rest_x. O(1) */
static void x3_rebase_words(tp3_x3 *q)
{
    q->rest_x = 0.0;
    atomic_store_explicit(&q->ss->w[1], dbits(0.0), memory_order_release);
    q->smp_x = 0.0;
    q->internal_stop_s = 0.0;
    q->internal_stop_n = 0u;
    q->land_xbits = 0u;
    memset(&q->stopped, 0, sizeof q->stopped);
    q->x2->out_x = 0.0;
    q->rebase_req = 1;
}

/* a section realtime plays itself (a thread, G33) stands between two exact stops and has no stream. X3's part, always with the executor at rest and no stream waiting or playing (tp3mod.c own_section):
 * own_table   loads its table and compares it with the executor's regions the first time, which the START of a stream makes otherwise (drive_gate); from there teq_step carries V on. A difference or a refused row is loud, as at a START
 * let_go      REST at its start -> IDLE: the executor's own law has the axes, inside V as always (C7, C11, C12)
 * take_back   IDLE at its end -> REST with the words of a landing: the next job is granted and opened as after a stream (gr_grant, the request block of the tick) */
int tp3_x3_own_table(tp3_x3 *q)
{
    int r;
    if (!q->drive || !q->exv || q->rebase_req || q->teq_dead) return 0;
    r = tp3_x1_own_cells(q->x1) ? 2 : q->tcur_ok ? 0 : teq_eval(q);
    if (r == 2 && !q->drv_req) q->drv_req = TP3_X3_DQ_TEQ;
    return r == 0;
}

int tp3_x3_let_go(tp3_x3 *q)
{
    const tp3_x2 *p = q->x2;
    if (!q->drive || q->st != TP3_X3_ST_REST || q->rebase_req || q->gr_live || p->qh != p->qt || p->nstep_q != 0u || q->fault_pending3 || q->ffault != 0u || q->abort_pending || dbits(q->rest_x) != 0ull) return 0;
    x3_st(q, TP3_X3_ST_IDLE);
    q->rest_valid = 0;
    q->fb_from_stream = 0;
    q->lat_valid = 0;
    q->fk = 0u;
    return 1;
}

int tp3_x3_take_back(tp3_x3 *q, double s)
{
    if (!q->drive || q->st != TP3_X3_ST_IDLE || !q->exv || q->rebase_req || q->fault_pending3 || q->ffault != 0u || q->abort_pending) return 0;
    q->rest_x = s;
    q->rest_valid = 1;
    q->rest_g = 0u;
    q->rest_reason = TP3_X3_RS_END;
    q->out_v = 0.0;
    q->out_a = 0.0;
    q->out_fr = q->exv->fr;
    atomic_store_explicit(&q->ss->w[1], dbits(s), memory_order_release);
    atomic_store_explicit(&q->ss->w[2], ((uint64_t)TP3_X3_RS_END << 48) | TP3_X3_W2_LAND | TP3_X3_W2_LANDX, memory_order_release);
    q->rest_seq++;
    q->land_rest_seq = q->rest_seq;
    q->land_xe = q->xe;
    q->land_xbits = dbits(s);
    atomic_store_explicit(&q->ss->w[0], q->rest_seq, memory_order_release);
    x3_st(q, TP3_X3_ST_REST);
    return 1;
}

void tp3_x3_tick(tp3_x3 *q, const tp3_x3_in *in, uint32_t budget, double ex_x_s, int ex_nlook, long period_ns, const tp3_x3_exv *exv)
{
    tp3_x2 *p = q->x2;
    long long (*clk)(void) = p->chk->clock;
    long long t0 = 0;
    uint64_t T = 0, i = 0, g;
    uint32_t r = 0, k, ops = 0u, ev_mask = 0u, nstop = 0u, dupmask = 0u;
    int haveT = 0, edge[TP3_X3_NL] = { 0, 0, 0, 0, 0 }, live = in->live != 0, front = !live, internal_rest = 0;
    int fol_live = 0, repeat = 0, ar = 0;                       /* C10: fol_live = a live tick that continues the stored stop (C9 r2: or the A1 stop, in PENDING too: steps 1, 2, 3, 6 and 7 run, nothing else); repeat = a second call in one servo cycle (no new sample, the last one again); ar = the result of the A1 helpers */
    unsigned s;
    if (!q->drive) q->rebase_req = 0;                           /* v28: a request of this tick only. : in the drive stage the request stays pending across ticks until the module's tp3_exec_section_enter call returns DONE or REJECT and clears it (X3's words are already in the next frame, the executor's commit waits for the authenticated successor) */
    q->exv = exv;                                               /* (X3Ki): the executor's view (module static storage; NULL in the harness): the COVER gate X1 calls in step 8 reads it */
    if (q->drive) {                                             /* the sample candidate and the START mark are set only inside this call */
        q->smp_valid = 0;
        q->started_now = 0;
    }
    p->n++;                                                     /* (1) */
    p->P_now = (long long)period_ns;
    p->room_m = keep_m(p->P_now);                               /* M-1: the slot rule for this tick */
    if (clk) t0 = clk();
    if (live) {
        /* live_ticks (r2 s.1.5:137, :333): the only source is AF_ENABLED (in->live). A live tick is counted and X3 does nothing on it: X3 steps 1 to 7 do not run
           (front = 0 from here), the levels, edges and the corrupt / bump events of this tick are not taken, as ochk_x3.py tick :382-388 (the reference returns there; it
           raises Unspecified when X3 is not IDLE, the ruling replaces the raise by "counted, nothing else happens"). The check (step 8) and the START rule (step 9) still run. */
        cinc(q, TP3_X3_C_LIVE_TICKS);
        if (q->drive && (q->st == TP3_X3_ST_PLAY || q->st == TP3_X3_ST_PENDING || q->st == TP3_X3_ST_FOLLOW) && drive_at_speed(q)) {
            if (follow_cont_ok(q)) {                            /* C10 / : in FOLLOW with the copy verified the stored stop continues: the fault is counted and latched, X3 stays FOLLOW, and ONLY step 7's FOLLOW output branch runs on this live tick (levels, edges, bump stay untaken); drive_final outputs it as STREAM */
                follow_continue(q, TP3_X3_FW_EXIT);
                fol_live = 1;
            } else if (q->st != TP3_X3_ST_FOLLOW && (ar = a1_fault(q, TP3_X3_FW_EXIT, TP3_X3_FW_EXIT, TP3_X3_C_A1_LIVE)) != 0) {
                if (ar > 0) fol_live = 1;                       /* C9 r2 site 1 (A1): PLAY / PENDING at speed: the stop is latched (PLAY) or continued (PENDING); steps 1, 2, 3, 6 and 7 run on this live tick (PENDING output, or the switch and FOLLOW); ar < 0: a residual exit, the nostop FAULT was taken in a1_fault */
            } else {
                to_fault_nostop(q, TP3_X3_FW_EXIT, TP3_X3_C_R_DEFENSIVE);             /* (X3Ki): a live (governed) tick while a stream drives the executor at speed: no stored stop, the executor's fallback stop runs (C9 r2: FOLLOW without a verified copy only) */
            }
        }
        /*  (UNTESTED on both sides): a bump or hb event on a live tick is not taken, as ochk_x3.py (tick returns at :389, before the bump at :395 and the hb event at :458;
           the scripted events are one-tick events and are gone). The bump edge is already lost below (`e2 && !live`). The hb event of X1 (hb_stale count) is consumed here, so that it
           is not taken one tick late at the next X3 tick (step 4 compares hb_prev with the count only when front is set). */
        q->hb_prev = p->chk->cnt.hb_stale;
    } else {
        q->lv[TP3_X3_L_HOLD] = in->hold != 0;
        q->lv[TP3_X3_L_PAUSE] = in->pause != 0;
        if (in->pause) {
            q->pause_resumed = 0;
            if (q->st == TP3_X3_ST_PENDING || q->st == TP3_X3_ST_FOLLOW || q->held_land_rs)
                q->held_land_pause = 1;
        }
        q->lv[TP3_X3_L_ABORT] = in->abort_ != 0;
        q->lv[TP3_X3_L_OV0] = in->ov0 != 0;
        q->lv[TP3_X3_L_FAULT] = in->fault != 0;
        for (s = 0u; s < (unsigned)TP3_X3_NL; s++) edge[s] = q->lv[s] && !q->lvp[s];
        for (s = 0u; s < (unsigned)TP3_X3_NL; s++) q->lvp[s] = q->lv[s];
    }
    /* call gap (r2 s.1.4 rule 5, C-16): heartbeat step of more than one servo cycle between two calls (the planner runs once per servo cycle in the test trees) */
    /*  (R-29, X3Ki): in the drive stage a heartbeat step of 0 (a SECOND call in one servo cycle) is a call gap too.  (V52-7): the guard stops a second SAMPLE, not a second call: the second call still runs the exec tick (the
     * FALLBACK stop, or nothing at rest), so the cycle moves two ticks of travel (one stream tick plus one stop tick) before the stream ends. Whether a double call can occur at equal periods stays [UNK] (the cubic interpolator is not in this
     * tree). A healthy call sees a step of exactly 1 (heartbeat++ follows get_pos_cmds in the same servo cycle). Inert with drive = 0 (the term is `q->drive &&`). */
    if (q->hb_seen && p->started_flag && (in->heartbeat - q->hb_last >= 2u || (q->drive && in->heartbeat == q->hb_last))) {   /* counted (and acted on) only while a stream has started in this epoch, as ochk_x3.py run3 :867-873 (`pl.started_flag`); r2:135 is silent on state */
        cinc(q, TP3_X3_C_CALL_GAP);
        if (q->drive && follow_cont_ok(q) && drive_at_speed(q)) {   /* C10 / : in FOLLOW at speed with the copy verified the stored stop continues, it is not left (the exit below would reset the cursor): the fault is counted and latched, X3 stays FOLLOW and */
            follow_continue(q, TP3_X3_FW_EXIT);                 /* step 7 plays the NEXT sample: ftau advances by one fP per call that outputs (never fP x the heartbeat step); a step of 0 (a second call in one servo cycle) computes no sample and repeats the last */
            repeat = in->heartbeat == q->hb_last;
        } else if (q->drive && (q->st == TP3_X3_ST_PLAY || q->st == TP3_X3_ST_PENDING) && drive_at_speed(q)) {
            /* C9 r2 site 2 (A1): PLAY / PENDING at speed: latch FAULT (PLAY) or continue the earlier stop (PENDING) and play on. Next sample per outputting call: every call advances p->n by one, so T moves by P per call;
             * a step of 0 (a second call in one servo cycle) must not move the stream time: t_off -= P gives this call the time of the last output, so the same sample (bits) is computed again. The tick then runs normally. */
            repeat = in->heartbeat == q->hb_last;
            if (repeat) q->t_off -= p->P;
            ar = a1_fault(q, TP3_X3_FW_EXIT, TP3_X3_FW_EXIT, TP3_X3_C_A1_GAP);
            if (ar < 0) {                                       /* a residual exit: the nostop FAULT was taken in a1_fault; the same cleanup as the base exit below */
                q->lat_valid = 0;
                q->fk = 0u;
            }
        } else {
        exit_idle(q, TP3_X3_C_R_DEFENSIVE);                                         /* IDLE (X3Kh), or in the drive stage a FAULT without stored stop when the executor is moving under a stream */
        if (q->st == TP3_X3_ST_IDLE) {                          /* the R-5 stores are for the IDLE exit only (a FAULT keeps the last output) */
            q->out_v = 0.0;                                     /* R-5 (F2): the call gap takes X3 to IDLE without a flush: the last output v and a become +0.0 */
            q->out_a = 0.0;
        }
        if (q->drive && q->st == TP3_X3_ST_IDLE) { q->rest_valid = 0; q->fb_from_stream = 0; }   /* A4 (V57-1): the call-gap exit to IDLE in the drive stage clears the stale rest position and fallback flag (the same two clears as exit_idle; outside the F2 mutant switch) */
        q->lat_valid = 0;
        q->fk = 0u;
        }
    }
    q->hb_seen = 1;
    q->hb_last = in->heartbeat;
    /* R2 (r2 s.4.2): the rising edge of x3-gen-bump, acted on only in REST / FAULT [V28-4] */
    {
        int bump = in->gen_bump != 0, e2 = bump && !q->bump_last;
        q->bump_last = bump;
        if (e2 && !live) {                                      /* a bump edge on a live tick is lost, as the reference's scripted bump event (tick :382-388 returns before :394) */
            if (q->st == TP3_X3_ST_REST || q->st == TP3_X3_ST_FAULT) {
                if (q->gen == 0xFFFFFFFFu) {
                    cinc(q, TP3_X3_C_BUMP_REFUSED);             /* a gen bump at 2^32 - 1 is refused (K-4) */
                } else {
                    gr_revoke(q, TP3_X3_RV_BUMP);               /* v14 R8: the test bump changes gen / xe (inert: x3_test leaves the word unwired) */
                    gen_open(q);
                    q->gen++;
                    q->ex_epoch = in->ex_epoch;
                    q->xe = (q->ex_epoch << 32) | (uint64_t)q->gen;
                    q->keep_state = 1;
                    tp3_x1_new_epoch(q->x1, q->xe);             /* X1, X2, X3's hook, in the order of tp3_x1_new_epoch (M-10) */
                    q->keep_state = 0;
                    atomic_store_explicit(&q->ctl->xe, q->xe, memory_order_release);   /* flush BEFORE publish */
                    gen_close(q);
                    cinc(q, TP3_X3_C_RESUMES);                  /* counted at the accepted bump */
                }
            } else {
                cinc(q, TP3_X3_C_BUMP_REFUSED);
            }
        }
    }
    /* v14: the two v13 comment blocks below are LINEAGE; the request mechanics they describe (count, acted rebaseline, pending branch) are replaced by the v14 block after the latch clear.
     *  ( with the notes-C4): the producer's job-transition request. Between two jobs RT rests with the next job's moves queued, so the tick is LIVE
     * (tp3mod.c: live = iseq_done < iseq_next && AF) and the test bump above never acts; this is the ONE product path that opens the next stream epoch. O(1): one compare of the
     * request word, then (only on an exact +1) a fixed set of loads and the existing bump body (R7-R9: gen++, xe, keep_state, tp3_x1_new_epoch = X1 flush, X2 new epoch (X3 flush
     * first, one END(EPOCH)), release-store of ctl->xe AFTER the flush = the ack). No loop over cells or slots, no new wait, no timing allowance.
     *  - C3: acted := xreq at every executor-epoch change (a stale request of an aborted epoch never acts); only xreq - acted == 1 (mod 2^64) can act; 0 = nothing; any other
     *    difference (skip, duplicate, corrupt) is consumed and counted (BUMP_REFUSED), never collapsed into a bump.
     *  - C1: only at REST from the snap of a LAND with reason END (land_rest_seq == rest_seq, land_xe == xe, rest_seq != 0); FAULT / HOLD / PAUSE / ABORT / LATE / STALE rests,
     *    or a rest left and re-entered, never act: the request is consumed and counted (BUMP_REFUSED), so the producer's bounded wait ends loud (TP3P_AB_REARM).
     *  - C2 + the job-local drains: X2 queue drained (qh == qt, nstep_q == 0), X2 not WAIT, not closed (ACTIVE in its LATE hold, ENDED or NOSTREAM are fine); X1 IDLE; the Seg-V
     *    steps ring and cell ring fully consumed (prod == cons, cprod == ccons). The two Seg-C rings are the producer's to check before it requests (tp3_prod.c rearm). The chunk
     *    rings are NOT required empty (they legitimately hold the next job's chunks behind the stop gate).  ( literal): an undrained job-local state at an
     *    eligible exact +1 is a FAULT with why FW_XDRAIN and no flush (the earlier "stays pending" branch is removed); a nonzero flush delta at the accepted transition is FW_XFLUSH.
     *  - gen 2^32 - 1: refused (K-4), consumed and counted. */
    /*  corrections of the branch below:
     *  - H1: an exact +1 that arrives while X3 is still moving (PLAY / PENDING / FOLLOW: the previous job has not reached its actual LAND rest) is NOT consumed; it stays pending
     *    and is re-tested each tick (xreq_pend counts the ticks). The producer requests only after it has observed this RT's actual LAND / END rest in status block 3
     *    (tp3_prod.c rearm), and binds the request to that rest's rest_seq (x3_req_rs); RT acts only if x3_req_rs == rest_seq == land_rest_seq, so a request can never act on
     *    another rest than the one the producer saw (a rest left and re-entered has a new rest_seq: refused).
     *  - H1 exact identity at the act: rest_x bits == the LAND latch bits, the last output v and a are exactly +0.0 (REST = the latched stop completed; lat_valid stays 1 until the flush), no pending fault / second fault
     *    / abort (fault_pending3, ffault, abort_pending), same executor epoch, gen < 2^32 - 1.
     *  - H2 ( literal): any NONZERO d != 1 is a FAULT with its own why TP3_X3_FW_XREQ (record + BUMP_REFUSED + xreq_faults), in every state: at REST / IDLE the FAULT is
     *    taken now (REST keeps its snap: HOLD at rest_x, as a FAULT level at REST); in FAULT only recorded; in a moving state it is the fault latch at rest (fault_pending3 with
     *    why FW_XREQ: the running job ends in FAULT at its rest, no new stop, no residual id). Never acted, never collapsed into a bump.
     *  - an exact +1 at an ineligible rest (FAULT, IDLE, a rest reason other than END, a void latch, a rest_seq mismatch, gen max, epoch mismatch, a pending fault / abort) is
     *    consumed and counted ( "kept": refused and counted, never acted; BUMP_REFUSED + xreq_refused); the producer's bounded wait then ends loud.
     *  - the LAND latch is cleared on every tick X3 is not at REST (below), at every other snap (complete) and at every xe change (tp3_x3_flush). */
    if (q->st != TP3_X3_ST_REST) {
        q->land_rest_seq = 0u;
        q->land_xe = 0u;
        q->land_xbits = 0u;
    }
    /* v14 replaces the v13 count compare: ONE acquire load of the grant word here (the module's per-tick load of x3_req is removed), then by its value:
     *  - NONE, or GRANT(G) of the live grant: nothing (granted, not committed);
     *  - COMMIT(G) of the live grant: the one logical +1. Consumed by ONE exchange to NONE (site ACT, REVOKE record class CONSUMED) BEFORE anything else; then the v13 H1 act predicate and the exact grant
     *    tuple (E, xe, cfg, L, sid, rest_seq, rest_x bits) and the bound x3_req_rs == rest_seq are re-tested (all hold by invariant I1; a failure is the v13 consumed refusal, counted, never acted); then
     *    the F2 drains (undrained: FW_XDRAIN FAULT, no flush), the literal bump / full flush / ack / XACT and the FW_XFLUSH delta FAULT exactly as v13;
     *  - anything else (tag 3, a token that is not the live grant's, a non-NONE word without a live grant): foreign. ONE exchange to NONE (site WORD, class FOREIGN) and the v13 FW_XREQ FAULT branch.
     * A commit while moving cannot occur (the grant is revoked when X3 leaves REST): the v13 pending branch is gone (xreq_pend stays 0). */
    if (q->wreq) {
        uint64_t w = atomic_load_explicit(q->wreq, memory_order_acquire), old;
        if (w == TP3_XW_NONE && !q->gr_live) {
            /* nothing granted, nothing requested */
        } else if (q->gr_live && w == gr_word_g(q)) {
            /* granted, not committed */
        } else if (q->gr_live && w == gr_word_c(q)) {
            uint64_t rsb = atomic_load_explicit(q->wreq_rs, memory_order_relaxed);   /* stored by the producer before its CAS (release on success): visible after the acquire above */
            int land_rest;
            q->gr_live = 0;
            old = atomic_exchange_explicit(q->wreq, TP3_XW_NONE, memory_order_acq_rel);   /* consume: the ONE exchange of site ACT; only RT changes a COMMIT, so old == COMMIT(G) unless the word is corrupt */
            if (old == gr_word_c(q)) {
                if (q->gr_consumed != TP3_U32_MAX) q->gr_consumed++;
            } else if (q->gr_bad != TP3_U32_MAX) {
                q->gr_bad++;
            }
            rec(q, TP3_X3_K_REVOKE, old == gr_word_c(q) ? TP3_X3_RVC_CONSUMED : TP3_X3_RVC_FOREIGN, q->gr_sid, q->gr_g, old, q->gr_rs, TP3_X3_RV_ACT, q->gr_xe);
            land_rest = old == gr_word_c(q) && q->st == TP3_X3_ST_REST && q->rest_reason == TP3_X3_RS_END && q->rest_seq != 0u && q->land_rest_seq == q->rest_seq && q->land_xe == q->xe
                        && rsb == q->rest_seq && dbits(q->rest_x) == q->land_xbits && dbits(q->out_v) == 0ull && dbits(q->out_a) == 0ull
                        && !q->fault_pending3 && q->ffault == 0u && !q->abort_pending
                        && q->gr_rs == q->rest_seq && q->gr_xe == q->xe && q->gr_E == q->ex_epoch && q->gr_cfg == q->sp.cfg_id && q->gr_L == q->sp.L
                        && q->gr_sid == (uint64_t)p->sid && q->gr_xbits == q->land_xbits;   /* the v13 H1 predicate + the exact grant tuple (lat_valid stays 1 at a completed stop until the flush) */
            if (!land_rest || q->gen == 0xFFFFFFFFu || in->ex_epoch != q->ex_epoch) {
                cinc(q, TP3_X3_C_BUMP_REFUSED);                 /* consumed: never acted on, never retried (unreachable while I1 holds) */
                if (q->xreq_refused != TP3_U32_MAX) q->xreq_refused++;
            } else {
                /* ( literal, form): the job-local preconditions, each as one raw bit; any bit set at this eligible exact +1 is a FAULT with its own why and NO flush */
                uint64_t dm = 0u;
                if (p->qh != p->qt || p->nstep_q != 0u) dm |= TP3_X3_XD_X2Q;
                if (p->st == TP3_X2_ST_WAIT) dm |= TP3_X3_XD_X2WAIT;
                if (p->closed) dm |= TP3_X3_XD_X2CLOSED;
                if (q->x1->ph != TP3_X1_IDLE) dm |= TP3_X3_XD_X1;
                if (atomic_load_explicit(&q->x1->st->prod, memory_order_acquire) != atomic_load_explicit(&q->x1->st->cons, memory_order_relaxed)) dm |= TP3_X3_XD_VSTEPS;
                if (atomic_load_explicit(&q->x1->ce->cprod, memory_order_acquire) != q->x1->ccons) dm |= TP3_X3_XD_VCELLS;
                if (dm != 0u) {
                    cinc(q, TP3_X3_C_FAULTS_RAISED);            /* consumed: never acted on, never retried, nothing flushed */
                    if (q->xdrain_faults != TP3_U32_MAX) q->xdrain_faults++;
                    rec(q, TP3_X3_K_FAULT, 0u, p->sid, q->rest_g, old, rsb, dm, TP3_X3_FW_XDRAIN);
                    if (q->drive) q->rest_valid = 1;            /* REST -> FAULT keeps the snap that stands (HOLD at rest_x), as to_fault_level */
                    q->land_rest_seq = 0u;
                    q->land_xe = 0u;
                    q->land_xbits = 0u;
                    x3_st(q, TP3_X3_ST_FAULT);
                } else {
                    uint64_t sid0 = p->sid, rs0 = q->rest_seq, fl0 = q->x1->flushed, fl1;
                    uint32_t de0 = q->cnt[TP3_X3_C_DEAD_ENTRIES], de1;
                    q->acted++;                                 /* v14: the count of acted logical requests (one per consumed commit) */
                    gen_open(q);                                /* the flux word is odd from before the generation bump's flush until after the ack */
                    q->gen++;
                    q->xe = (q->ex_epoch << 32) | (uint64_t)q->gen;
                    q->keep_state = 1;
                    tp3_x1_new_epoch(q->x1, q->xe);             /* the existing flush order (M-10): nothing is left to flush by the drain test above, so no data is abandoned */
                    q->keep_state = 0;
                    fl1 = q->x1->flushed;                       /* the exact old / new X1 flushed and X3 DEAD_ENTRIES words around the flush */
                    de1 = q->cnt[TP3_X3_C_DEAD_ENTRIES];
                    atomic_store_explicit(&q->ctl->xe, q->xe, memory_order_release);   /* the ack: after the full flush (truthful: xe did change) */
                    gen_close(q);
                    cinc(q, TP3_X3_C_RESUMES);
                    rec(q, TP3_X3_K_XACT, 0u, sid0, q->rest_g, q->xe, rs0, fl1 - fl0, (uint64_t)(uint32_t)(de1 - de0));   /* the per-job raw transition receipt */
                    if (fl1 != fl0 || de1 != de0) {             /* a nonzero delta is asserted as a FAULT; the producer's stage 4 (still REST) then ends the route loud */
                        cinc(q, TP3_X3_C_FAULTS_RAISED);
                        if (q->xflush_faults != TP3_U32_MAX) q->xflush_faults++;
                        rec(q, TP3_X3_K_FAULT, 0u, sid0, q->rest_g, fl1 - fl0, (uint64_t)(uint32_t)(de1 - de0), q->xe, TP3_X3_FW_XFLUSH);
                        if (q->drive) q->rest_valid = 1;
                        x3_st(q, TP3_X3_ST_FAULT);
                    } else {
                        x3_rebase_words(q);     /* v28: every X3 / X2 position word to the next section's frame, before anything of this tick publishes or plays */
                        ex_x_s = 0.0;           /* v28: X1's window retire of this tick sees the rebased position */
                    }
                }
            }
        } else {
            /* foreign word: never acted, never collapsed into a bump (H2, literal) */
            q->gr_live = 0;
            old = atomic_exchange_explicit(q->wreq, TP3_XW_NONE, memory_order_acq_rel);   /* the ONE exchange of site WORD */
            if (q->gr_bad != TP3_U32_MAX) q->gr_bad++;
            rec(q, TP3_X3_K_REVOKE, TP3_X3_RVC_FOREIGN, q->gr_sid, q->gr_g, old, q->gr_rs, TP3_X3_RV_WORD, q->gr_xe);
            cinc(q, TP3_X3_C_BUMP_REFUSED);
            if (q->xreq_faults != TP3_U32_MAX) q->xreq_faults++;
            rec(q, TP3_X3_K_FAULT, 0u, p->sid, (q->st == TP3_X3_ST_REST || q->st == TP3_X3_ST_FAULT) ? q->rest_g : 0u, old, 0u, 0u, TP3_X3_FW_XREQ);
            if (q->st == TP3_X3_ST_REST || q->st == TP3_X3_ST_IDLE) {
                cinc(q, TP3_X3_C_FAULTS_RAISED);
                if (q->drive && q->st == TP3_X3_ST_REST) q->rest_valid = 1;   /* as to_fault_level: REST -> FAULT keeps the snap that stands (HOLD at rest_x); IDLE -> FAULT has none */
                q->land_rest_seq = 0u;
                q->land_xe = 0u;
                q->land_xbits = 0u;
                x3_st(q, TP3_X3_ST_FAULT);
            } else if (q->st != TP3_X3_ST_FAULT) {
                { gr_revoke(q, TP3_X3_RV_FAULT); q->fault_pending3 = 1; }   /* the fault latch at rest (r2 s.3.5): `complete` ends the running job's stop as FAULT with this why */
                if (!q->fault_why) q->fault_why = TP3_X3_FW_XREQ;
            }
        }
    }
    p->epoch_arg = q->xe;
    /* step 1 tests */
    if ((front || fol_live) && q->st == TP3_X3_ST_FOLLOW) {     /* C10 r2 (P2): the period test also runs on the live tick that continues the stored stop (fol_live), before the sample of step 7; the key test below stays under `front` */
        if (p->P_now != q->fP) {
            if (!(p->P_now >= 1 && p->P_now <= TP3_X2_P_MAX)) {   /* F-6b: fail-closed before the re-base */
                cinc(q, TP3_X3_C_PERIOD_BAD);
                to_fault_nostop(q, TP3_X3_FW_PERIOD, TP3_X3_C_R_FOL_PERIOD);
                front = 0;
                fol_live = 0;                                   /* C10 r2 (P2): the base fault stands, no sample on this tick */
            } else {
                cinc(q, TP3_X3_C_PERIOD_IN_FOLLOW);
                q->fP = p->P_now;
            }
        }
        /* C10 /  (a, b): the key test reads the RING slot, through lat_ring and only here, three words W[1], W[2], W[3] (and the epoch): DETECTION. Its only effects are the FW_XE count and the latched
         * FAULT (follow_continue); it never changes, stops or re-bases the continuation, which plays from the copy. Counted once per stop (ffxe): the key stays different. The base fault (nostop, to_fault_nostop) stays for
         * every state that cannot continue: drive = 0 (the shadow stage and the reference, C10 r2 P1) and a latch that did not verify (follow_cont_ok fails). */
        if (front && !q->ffxe && (p->epoch_arg != p->epoch || (q->lat_ring != 0 && (q->lat_ring->W[1] != q->xe || q->lat_ring->W[2] != q->lat_sid || q->lat_ring->m.sid != q->lat_sid || q->lat_ring->W[3] != q->lat_g)))) {   /* the key: xe, sid, g* */
            if (follow_cont_ok(q)) {
                follow_continue(q, TP3_X3_FW_XE);
                q->ffxe = 1;
            } else {
                to_fault_nostop(q, TP3_X3_FW_XE, TP3_X3_C_R_DEFENSIVE);   /* in the drive stage only a FOLLOW without a verified copy, which the switch never enters */
                front = 0;
            }
        }
    } else if ((front || fol_live) && (q->st == TP3_X3_ST_PLAY || q->st == TP3_X3_ST_PENDING) && p->st == TP3_X2_ST_ACTIVE) {   /* C9 r2: also on the live tick that continues an A1 stop (fol_live) */
        if (p->epoch_arg != p->epoch) {
            tp3_x2_end(p, TP3_X2_E_EPOCH);
            ar = 0;
            if (in->ex_epoch == q->ex_epoch && drive_at_speed(q)) ar = a1_fault(q, TP3_X3_FW_EXIT, TP3_X3_FW_EXIT, TP3_X3_C_A1_EPOCH);   /* site 3 keeps its at-speed gate AT THE CALL (not at speed: exit_idle below, X3 IDLE as before the closures); a1_fault itself continues PENDING at any speed for site 4 (exit 85) only */   /* C9 r2 site 3 (A1): the executor epoch did not move under the stream (the epoch words agree): latch / continue at speed */
            if (ar == 0) exit_idle(q, in->ex_epoch == q->ex_epoch ? TP3_X3_C_R_DEFENSIVE : TP3_X3_C_A1_R_EPOCH_MOVED);                              /* (X3Ki): IDLE, or the no-stop FAULT (FW_EXIT) when the executor is moving under the stream */
            if (ar <= 0) { q->lat_valid = 0; front = 0; fol_live = 0; }
        } else if (p->P_now != p->P || p->n - p->n0 > q->range_max) {   /* range_max = TP3_X2_RANGE_TICKS except in the harness (ochk_x3.py :448 self.range_max) */
            int pend = q->st == TP3_X3_ST_PENDING;
            int pinv = 0;                                       /* the new period is invalid (residual R_PERIOD, counted at the exit) */
            uint32_t why = p->P_now != p->P ? TP3_X3_FW_PERIOD : TP3_X3_FW_RANGE;
            if (why == TP3_X3_FW_PERIOD && p->P_now >= 1 && p->P_now <= TP3_X2_P_MAX && q->drive && q->sp.stamp) age_miss(q, TP3_AG_R_PERIOD, age_have(q) ? p->n - q->sp.snap_tick : 0u);   /* a valid period change in a run is a miss of the age (tick age is undefined across P): the E latch is set here, silently; A1 (or the existing exit) decides what stops, STALE requests nothing */
            tp3_x2_end(p, p->P_now != p->P ? TP3_X2_E_PERIOD : TP3_X2_E_RANGE);
            ar = 0;
            if (why == TP3_X3_FW_PERIOD && !(p->P_now >= 1 && p->P_now <= TP3_X2_P_MAX)) {
                pinv = 1;                                          /* C9 r2 site 4: an invalid new period stays the base exit (residual (c)) */
            } else if (q->drive && (drive_at_speed(q) || pend)) {         /* C9 r2 site 4 (A1): a valid new period (re-based first) or the range end: latch / continue at speed; (closures): in PENDING at any speed (exit 85: the stop continues from its verified copy) */
                if (why == TP3_X3_FW_PERIOD) a1_rebase(q);
                ar = a1_fault(q, why, pend ? why : TP3_X3_FW_EXIT, why == TP3_X3_FW_PERIOD ? TP3_X3_C_A1_PERIOD : TP3_X3_C_A1_RANGE);
            }
            /*  (X3Ke; ochk_x3.py :449-459): a stop latched in PENDING is never dropped by a stream end (V-032 m2). X2 still ends the stream and logs END (above), then X3 raises
               FAULT without a stored stop, why 9 (period) or 10 (range end): nostop, trig_fault, fallback_calls, faults_raised +1 each (to_fault_nostop), FAULT record with g* (lat_valid is still
               1 here), no SWITCH / FOLLOW / SNAP, period_bad NOT counted, the rest of the X3 tick is skipped. r2:132 rule 2 "A latched event is never cancelled"; r2:204 / r2:523 exclude FOLLOW
               only, so PENDING stays under X2's END_PERIOD / END_RANGE, which ends the stream but not the latched stop. At P >= G there is no PENDING tick (variant R switches in the latch tick),
               so the branch has no reach there. PLAY keeps the old action (IDLE, as the reference :460-461). C9 r2: the base action below runs when ar == 0 (drive off, not at speed, invalid period). */
            if (ar == 0) {
                if (pend) {
                    to_fault_nostop(q, why, pinv ? TP3_X3_C_A1_R_PERIOD : TP3_X3_C_R_PEND_END);   /* an invalid period, or a valid end in PENDING not at speed */
                } else {
                    exit_idle(q, pinv ? TP3_X3_C_A1_R_PERIOD : TP3_X3_C_R_DEFENSIVE);                                   /* (X3Ki): IDLE (X3Kh), or FW_EXIT at speed in the drive stage */
                }
            }
            if (ar <= 0) { q->lat_valid = 0; front = 0; fol_live = 0; }
        }
    }
    if ((front || fol_live) && (q->st == TP3_X3_ST_PLAY || q->st == TP3_X3_ST_PENDING)) {   /* (2) the stream clock (C9 r2: T = stream_T, the old expression plus t_off, which is 0 unless an A1 stop re-based it) */
        T = stream_T(q);
        i = divg(T, &r);
        haveT = 1;
    }
    unsigned stamp_charge = 0;
    if ((front || fol_live) && haveT) {                         /* (3) POP the entries with G <= i; the m newest popped stay addressable by the room rule */
        for (k = 0u; k < TP3_X2_PQ && p->qh != p->qt; k++) {
            g = tp3_x2_slot_of(p, p->qh)->W[3];
            if (g > i) break;
            if (p->sampled) p->sampled = 0;
            else if (p->hG == g) tp3_x2_cnt_inc(p, TP3_X2_C_STALE);
            else tp3_x2_cnt_inc(p, TP3_X2_C_SKIPPED);
            if (p->nstep_q) p->nstep_q--;
            p->qh++;
            stamp_charge += 3u;
            if (p->join_count && p->joins[p->join_head].pos == p->qh) {
                p->join_head = (p->join_head + 1u) & 3u;
                --p->join_count;
                stamp_charge += 4u;
            }
        }
    }
    split_stamp(q, &stamp_charge);                                             /* S0 (B7): the shadow stamp, every tick, before the EVENTS step; it changes no X3 / X2 state */
    judge_word(q);                                              /* the judge refusal word, every tick, before the EVENTS step (one load; acts only on a refusal of the live epoch) */
    if (q->internal_stop_n && (live || !at_internal_rest(q))) {
        internal_stop_fault(q, live ? TP3_X3_FW_EXIT : TP3_X3_FW_END);
        front = 0;
    }
    if (front) {                                                /* (4) EVENTS */
        uint32_t hb_now = p->chk->cnt.hb_stale, nhb = 0u, hbd = 0u;
        if (q->hb_prev != hb_now) { hbd = hb_now - (uint32_t)q->hb_prev; q->hb_prev = hb_now; nhb = 1u; }
        (void)hbd;
        if (edge[TP3_X3_L_OV0]) {                                /* OV0: counted, nothing else (r2 K-1) */
            cinc(q, TP3_X3_C_TRIG_OV0);
            rec(q, TP3_X3_K_TRIG, 0u, q->lat_valid ? q->lat_sid : p->sid, q->lat_valid ? q->lat_g : 0u, haveT ? T : 0u, TP3_X3_C_OV0, 0u, TP3_X3_D_OV0);
        }
        if (edge[TP3_X3_L_HOLD]) ev_mask |= TP3_X3_C_HOLD;
        if (edge[TP3_X3_L_PAUSE]) ev_mask |= TP3_X3_C_PAUSE;
        if (edge[TP3_X3_L_ABORT]) ev_mask |= TP3_X3_C_ABORT;
        if (edge[TP3_X3_L_FAULT]) ev_mask |= TP3_X3_C_FAULT;
        if (q->refuse_flag && q->st == TP3_X3_ST_PLAY) ev_mask |= TP3_X3_C_REFUSE;
        if (nhb) ev_mask |= TP3_X3_C_HB;
        if (q->sp.ag_pend) ev_mask |= TP3_X3_C_STALE;           /* the snapshot age passed B (found in split_stamp this tick or held from a tick without EVENTS); STALE is placed after HB and before ABORT */
        if (q->st == TP3_X3_ST_PLAY && p->st == TP3_X2_ST_ACTIVE && haveT) {
            if (ev_mask & ~TP3_X3_C_HB) {
                nstop = 1u;
            } else if (ev_mask & TP3_X3_C_HB) {
                nstop = 1u;
            }
            if (nstop) {                                        /* ONE stop, the classes OR-ed; the primary: FAULT > REFUSE > HB > ABORT > HOLD > PAUSE */
                uint32_t cls = (ev_mask & TP3_X3_C_FAULT) ? TP3_X3_C_FAULT : (ev_mask & TP3_X3_C_REFUSE) ? TP3_X3_C_REFUSE : (ev_mask & TP3_X3_C_HB) ? TP3_X3_C_HB : (ev_mask & TP3_X3_C_STALE) ? TP3_X3_C_STALE :
                               (ev_mask & TP3_X3_C_ABORT) ? TP3_X3_C_ABORT : (ev_mask & TP3_X3_C_HOLD) ? TP3_X3_C_HOLD : TP3_X3_C_PAUSE;
                latch(q, cls, ev_mask, T, q->internal_stop_n != 0u, q->internal_stop_g);
                if (ev_mask & TP3_X3_C_STALE) {                 /* the pending age miss is taken by this stop (one stop for all classes of the tick) */
                    if (q->sp.ag_pend_n != p->n) q->sp.ag_n_wake++;
                    q->sp.ag_pend = 0;
                }
            }
        } else if (ev_mask) {                                    /* a further event, or an event while nothing plays (r2 s.1.4 rules 1 and 3) */
            if (ev_mask & TP3_X3_C_STALE) {                     /* an age miss while nothing can select a new stop (a stop already latched, FOLLOW, IDLE, REST, FAULT, X2 not ACTIVE): the E latch stands, no latch, no TRIG record, no count of the trigger classes, no drive request */
                q->sp.ag_n_noact++;
                if (q->sp.ag_pend_n != p->n) q->sp.ag_n_wake++;
                q->sp.ag_pend = 0;
                ev_mask &= ~(uint32_t)TP3_X3_C_STALE;
            }
            if (ev_mask & TP3_X3_C_HB) cinc(q, TP3_X3_C_HB_STALE_REST);   /* counted in every state but PLAY; no TRIG record (X3R) */
            ev_mask &= ~(uint32_t)TP3_X3_C_HB;
            for (s = 0u; s < 4u; s++) {                          /* HOLD, PAUSE, ABORT, FAULT: one event each (X3R loop order); the events of ONE tick share ONE TRIG record (r2:356) */
                static const uint32_t bit[4] = { TP3_X3_C_HOLD, TP3_X3_C_PAUSE, TP3_X3_C_ABORT, TP3_X3_C_FAULT };
                static const unsigned cn[4] = { TP3_X3_C_TRIG_HOLD, TP3_X3_C_TRIG_PAUSE, TP3_X3_C_TRIG_ABORT, TP3_X3_C_TRIG_FAULT };
                if (!(ev_mask & bit[s])) continue;
                cinc(q, cn[s]);                                  /* a further event also increments its own trig_* (every class counts) */
                dupmask |= bit[s];
                if (q->st == TP3_X3_ST_IDLE) {
                    cinc(q, TP3_X3_C_TRIG_IDLE);
                } else {
                    cinc(q, TP3_X3_C_TRIG_DUP);                  /* per event, as the reference (ochk_x3.py :495-503) */
                    if (bit[s] == TP3_X3_C_ABORT) { gr_revoke(q, TP3_X3_RV_ABORT); q->abort_pending = 1; }          /* ABORT: the discard only after every event of the tick is processed (below) */
                    if (bit[s] == TP3_X3_C_FAULT) { { gr_revoke(q, TP3_X3_RV_FAULT); q->fault_pending3 = 1; } if (!q->fault_why) q->fault_why = TP3_X3_FW_FORCED; }   /* FAULT only sets fault_pending3 */
                }
            }
            if (dupmask) {                                       /* ONE record, w4 = the OR of the classes (ochk_x3.py :504-508) */
                if (q->st == TP3_X3_ST_IDLE)
                    rec(q, TP3_X3_K_TRIG, 0u, p->sid, 0u, 0u, dupmask, 0u, TP3_X3_D_IDLE);
                else
                    rec(q, TP3_X3_K_TRIG, 0u, q->lat_valid ? q->lat_sid : p->sid, (q->st == TP3_X3_ST_REST || q->st == TP3_X3_ST_FAULT) ? q->rest_g : q->lat_g, haveT ? T : 0u, dupmask, 0u,
                        TP3_X3_D_DUP);
            }
            if (q->abort_pending && (q->st == TP3_X3_ST_REST || q->st == TP3_X3_ST_FAULT)) {
                abort_discard(q);                                /* ABORT at REST: the discard at once (the rest is already exact); the rest of the X3 tick is skipped */
                front = 0;
            }
        }
    }
    /*  R-3 (E8r2 s.1.2, s.1.6): after the discard test and outside the EVENTS block, a true FAULT LEVEL (not only its edge) at X3_REST or X3_IDLE takes the R-2 transition in this tick. `front` is 0 on a
       live tick and after the discard (the level is read again at the next tick's step 4, before step 9's START). Only the FAULT source counts (the hook bit, a forced fault), not HB, not REFUSE, not OV0. */
    if (front && q->lv[TP3_X3_L_FAULT] && (q->st == TP3_X3_ST_IDLE || q->st == TP3_X3_ST_REST)) to_fault_level(q);
    if (front && q->st == TP3_X3_ST_PLAY && p->st == TP3_X2_ST_ACTIVE && haveT) {   /* (5) LATE */
        internal_rest = internal_stop_tick(q, T, i, r, &ops);
        tp3_x2_slot *hd = (p->qh != p->qt) ? tp3_x2_slot_of(p, p->qh) : 0;
        if (!internal_rest && !(hd && hd->W[3] == i + 1u)) {
            int have = 0;
            uint64_t L = newest_g(q, &have);
            if (have && i >= L) latch(q, TP3_X3_C_LATE, TP3_X3_C_LATE, T, 0, 0u);
        }
    }
    if ((front || fol_live) && q->st == TP3_X3_ST_PENDING && haveT && (long long)T >= q->lat_tg) {   /* (6) SWITCH (C9 r2: also on the live tick that continues an A1 stop) */
        if (q->lat_bad) {                                        /* a failed re-verification is acted on at the switch (step 6 text) */
            to_fault_nostop(q, TP3_X3_FW_STOPSUM, TP3_X3_C_R_SWITCH_BAD);   /* a latch that is not A1's (A1's own failed copy exits at the latch: R_REVERIFY) */
            front = 0;
            fol_live = 0;
        } else {
            do_switch(q, T);
        }
    }
    if (front || fol_live) {                                    /* (7) OUTPUT (C10: fol_live = the live tick that continues the stored stop; C9 r2: or an A1 stop in PLAY / PENDING, then st is PENDING, or FOLLOW after the switch) */
        if (!internal_rest && (q->st == TP3_X3_ST_PLAY || q->st == TP3_X3_ST_PENDING)) {
            tp3_x2_slot *hd = (haveT && p->qh != p->qt) ? tp3_x2_slot_of(p, p->qh) : 0;
            if (hd && hd->W[3] == i + 1u) {
                double dt = (double)r / 1e9, x, v, a;
                if (hd->m.epoch != p->epoch || hd->W[2] != hd->m.sid || hd->W[1] != q->xe) {
                    tp3_x2_end(p, TP3_X2_E_EPOCH);
                    ar = 0;
                    if (in->ex_epoch == q->ex_epoch) ar = a1_head_bad(q, TP3_X3_FW_EXIT, TP3_X3_C_A1_EPOCH_HEAD, hd->W[3], r, &ops);   /* C9 r2 site 3 (step 7), A1: the head entry's epoch key differs and the executor epoch did not move: latch on the entry before the head */
                    if (ar == 0) exit_idle(q, in->ex_epoch == q->ex_epoch ? TP3_X3_C_R_DEFENSIVE : TP3_X3_C_A1_R_EPOCH_MOVED);   /* at speed only a moved executor epoch reaches the FAULT (unmoved: A1 latched) */                  /* (X3Ki): IDLE, or FW_EXIT at speed in the drive stage */
                    if (ar <= 0) q->lat_valid = 0;
                } else {
                    if (hd->m.commit_tick >= p->n) tp3_x2_cnt_inc(p, TP3_X2_C_TICK_SKEW);
                    ops = TP3_X2_OPS_DT + tp3_x2_sample(p, hd, r, dt, &x, &v, &a);
                    /* V-032 M3 (X3Ke; ochk_x3.py output :709-715): the played state of PLAY and PENDING is tested like the follower's sample. r2:116 (FAULT row: "a non-finite follower
                       or player state ... !(isfinite(x) && isfinite(v) && isfinite(a)) of the played state", seen "step 7 (state tests on the output)", NO stored stop), r2:208 ("Non-finite test
                       of the played state every tick (3 isfinite)"), r2:246. Effect as the follower's test: nonfinite, nostop, trig_fault, fallback_calls, faults_raised +1 each, FAULT record why 6
                       (to_fault_nostop), X3 -> FAULT; no sample record, p->out_*, q->out_*, p->sampled and the slack figures keep their values (the reference sets self.out / sampled_G only after
                       the test). The stream is not ended here (X2 stays ACTIVE as in the reference); the tick's check (step 8) still runs. */
                    if (!(tp3_isfinite(x) && tp3_isfinite(v) && tp3_isfinite(a))) {
                        cinc(q, TP3_X3_C_NONFINITE);
                        ar = a1_head_bad(q, TP3_X3_FW_NONFINITE, TP3_X3_C_A1_NONFINITE, hd->W[3], r, &ops);   /* C9 r2 site 5 (A1): at speed in PLAY, latch on the entry before the head (resident, verified) and play its stop from this tick on; PENDING, r > P, a lost or bad slot: the base nostop below / inside */
                        if (ar == 0) to_fault_nostop(q, TP3_X3_FW_NONFINITE, TP3_X3_C_R_HEAD_SLOW);   /* not at speed (A1 site 5 applies at speed only) */
                    } else {
                        if (hd->W[3] != p->slack_G) {           /* reported only (X2 status word 15) */
                            long long sl = (long long)(p->hG == hd->W[3] ? p->need_tick : p->n) - (long long)hd->m.commit_tick;
                            if (sl > 0x7fffffffLL) sl = 0x7fffffffLL;
                            if (sl < -0x7fffffffLL) sl = -0x7fffffffLL;
                            p->slack_G = hd->W[3];
                            if (sl < (long long)p->slack_min) p->slack_min = (int)sl;
                        }
                        p->sid = hd->m.sid;                     /* promote played identity only at the sampled frontier */
                        p->out_x = x; p->out_v = v; p->out_a = a;
                        p->sampled = 1;
                        q->out_v = v; q->out_a = a;
                        if (q->drive) { q->smp_x = x; q->smp_v = v; q->smp_a = a; q->smp_valid = 1; q->out_fr = TP3_X1_FRAME(hd->W[5]); }   /* (X3Ki): the sample candidate, after the finite test (site 1 of 2 in step 7; the snap needs none: drive_final holds rest_x) */
                        tp3_x2_log(p, r == 0u ? TP3_X2_K_SAMPLE_ANCHOR : TP3_X2_K_SAMPLE_PARTIAL, 0u, p->sid, hd->W[3], dbits(x), dbits(v), dbits(a), T);
                        tp3_x2_cnt_inc(p, r == 0u ? TP3_X2_C_SAMPLES_ANCHOR : TP3_X2_C_SAMPLES_PARTIAL);
                    }
                }
            } else {
                /* C9 r2 site 6 (A1): no entry for this tick (a hole in the committed run: starvation is the LATE latch of step 5 and never reaches here). At speed in PLAY: latch on the entry before the missing one (g* = i, resident, verified)
                 * and play its stop from this tick on (the stop of g* starts at 1e6 g*, within one period: a1_head_bad). PENDING (R_HEAD_PEND), r > P (R_HEAD_PHASE), a lost or bad slot (R_LOST, R_REVERIFY): the counted residual exit inside a1_head_bad (nostop, FW_NOSAMPLE); not at speed / drive off: drive_final's base nostop (R_NOSAMPLE) */
                ar = a1_head_bad(q, TP3_X3_FW_NOSAMPLE, TP3_X3_C_A1_NOSAMPLE, i + 1u, r, &ops);
            }
        } else if (q->st == TP3_X3_ST_FOLLOW && repeat) {
            q->smp_valid = 1;                                   /* C10 / : a second call in one servo cycle: no new sample, ftau, fprev and the cursor stay; the drive outputs the last sample (smp_x, smp_v, smp_a) again as STREAM, so drive_final sees no FW_NOSAMPLE. `repeat` is set only in the drive stage */
        } else if (q->st == TP3_X3_ST_FOLLOW) {
            ops = follow_out(q);                                 /* C9 r2: the body of this branch moved unchanged to follow_out (a1_head_bad plays the first follower sample of the tick it switches in) */
        } else if (q->st == TP3_X3_ST_REST) {
            cinc(q, TP3_X3_C_REST_TICKS);                        /* r2 s.3.2: the constant (x_r, +0, +0); no record */
        }
    }
    if (clk) {                                                  /* the X3 part of the tick: two clock reads (r2 s.5.3), reported in X2's word 14 */
        long long dtn = clk() - t0;
        uint64_t ns = (uint64_t)(dtn > 0 ? dtn : 0);
        if (ns > 0xFFFFFFFFull) ns = 0xFFFFFFFFull;
        if ((uint32_t)ns > p->ns_max) p->ns_max = (uint32_t)ns;
    }
    if (ops > p->work_max) p->work_max = ops;
    /* Stop/age/fault decisions and the actual sample precede the commit.
     * No pending proposal gets authority in a stopping or invalid cycle. */
    p->takeover_ok = p->chk->scout_enabled && front && haveT && q->st == TP3_X3_ST_PLAY &&
        p->st == TP3_X2_ST_ACTIVE && !any_level(q) && !q->lv[TP3_X3_L_FAULT] &&
        !q->fault_pending3 && !q->abort_pending && !q->refuse_flag && !q->sp.ag_pend && !q->internal_stop_n && !q->drv_req &&
        p->P > 0 && T <= ~0ull - (uint64_t)p->P;
    if (!p->takeover_ok) {
        p->check_parent.cursor = 0;
        p->check_parent.verified = 0;
    }
    if (p->takeover_ok) {
        /* i and r came from this tick's stream_T before the pop. */
        uint64_t delta = (uint64_t)r + (uint64_t)p->P;
        q->play_sample_ns = T;
        stamp_charge++;
        p->takeover_next = i;
        if (delta >= 1000000u) {
            uint32_t rem;
            p->takeover_next += delta < 2000000u ? 1u : divg(delta, &rem);
        }
    }
    if (p->proposal.sid && (!p->takeover_ok || p->proposal.g <= p->takeover_next)) {
        stamp_charge += 20u; /* cancel at the first idle boundary, before or after X1 */
        if (p->chk->ph == TP3_X1_IDLE) tp3_x2_cancel_proposal(p);
    }
    if (q->drive && q->st == TP3_X3_ST_REST &&
        recoverable_rest(q)) stopped_frontier(q);
    /* At the verified non-LAND stop the latched copy is the authority.
     * Retire only the old private playback suffix, at an X1 entry boundary.
     * Keep cells, stream epoch, actual pose, effects and producer indices. */
    if (q->stopped.ready && q->st == TP3_X3_ST_REST && p->st == TP3_X2_ST_ACTIVE &&
        q->exv && q->exv->drained_sid == q->stopped.sid && p->tail_sid == q->stopped.sid &&
        atomic_load_explicit(&p->chk->st->prod, memory_order_acquire) ==
        atomic_load_explicit(&p->chk->st->cons, memory_order_relaxed) &&
        p->chk->ph == TP3_X1_IDLE && !p->closed && !q->abort_pending &&
        !q->fault_pending3 && !q->ffault && !q->drv_req) {
        /* REST already cancelled any pending proposal at the idle boundary above. */
        tp3_x1_chain_release(p->chk, p->tail_sid);
        tp3_x2_queue_changed(p);
        rec(q, TP3_X3_K_RETIRE, 0u, q->stopped.sid, q->rest_g,
            q->xe, q->stopped.rs, q->stopped.proof, p->qt - p->qh);
        p->join_count = 0u;
        p->qh = p->qt;
        p->nstep_q = 0;
        p->tail_sid = 0;
        p->have_last = 0;
        p->held = 0;
        p->st = TP3_X2_ST_NOSTREAM;
    }
    if (p->chk->scout_enabled) {
        if (q->st == TP3_X3_ST_REST) stamp_charge += 96u;
        if (q->st == TP3_X3_ST_FOLLOW) stamp_charge += 24u; /* report the evaluated stop sample */
        if (p->st == TP3_X2_ST_WAIT) stamp_charge += 16u; /* deadline read and possible START receipt */
        /* Charge reading the first sid and existing joins. A new join
         * produced inside X1 pays for its first report at promotion. */
        if (q->sp.stamp) {
            /* split_out writes all 16 snapshot and 16 status words.
             * The drive history has six stores. The age block has 16. */
            /* Dirty-word tests, shadow writes and snapshot-key comparisons.
             * X1 may change the tuple later in this tick. Reserve a miss
             * and every dirty output up front, including a same-tick exit. */
            if (p->chk->sparse_wait) stamp_charge += 16u + 2u * 32u;
            stamp_charge += 32u + 4u + 6u * p->join_count;
            if (q->drive) stamp_charge += 6u + (q->sp.age_blk ? 16u : 0u);
        }
        budget = budget > stamp_charge ? budget - stamp_charge : 0u;
    }
    /* The snap can arm the release during this tick, after the glue's
     * pre-tick reservation. Cover the release scan on that edge too. */
    if (q->held_land_rs && front) {
        unsigned release_cost = 112u; /* all invalidation and release guards */
        if (exv && exv->final_pose_rs == q->held_land_rs)
            release_cost += 80u; /* possible records 30/31, status reads and release */
        budget = budget > release_cost ? budget - release_cost : 0u;
    }
    if (q->rebase_req) ex_x_s = 0.0;                            /* while the section entry is pending (granted tick and every wait tick) X1's window retire sees the next section's frame, as the R2 rebase tick did, though the executor has not shifted yet */
    tp3_x1_tick(p->chk, q->xe, budget, ex_x_s, ex_nlook);        /* (8) the check and the commits of this tick (hook: tp3_x2_commit, tp3_x3_gate_*) */
    if (p->proposal.sid && p->chk->ph == TP3_X1_IDLE &&
        (!p->takeover_ok || p->proposal.g <= p->takeover_next))
        tp3_x2_cancel_proposal(p);
    if (p->chk->tick != p->n) tp3_x2_cnt_inc(p, TP3_X2_C_TICK_SKEW);
    p->start_hold = any_level(q);                               /* (9) START by X2's rule, withheld while a stop level is true (r2 s.4.2 R5, s.4.4) */
    p->start_blocked = 0;
    if (q->drive) drive_step9(q);                               /* (X3Ki): the gates, the START check and the supervisor; sets p->start_hold = hold || any gate (a superset of the line above) */
    {
        int st_before = p->st;
        tp3_x2_wait(p);
        if (p->start_blocked) cinc(q, TP3_X3_C_START_BLOCKED_TICKS);
        if (st_before != TP3_X2_ST_ACTIVE && p->st == TP3_X2_ST_ACTIVE) {   /* START (X2's start_stream has just run) */
            gr_revoke(q, TP3_X3_RV_OUT);                        /* v14 R7: START changes the last output (and the state below): revoked first */
            q->out_v = p->out_v;                                /* the last output at START is E0 = the HEAD's declared state (ochk_x3.py start :366 `self.out = self.E0`; tp3_x2.c start_stream :238-240 copies e0 to p->out_*) */
            q->out_a = p->out_a;
            q->t_off = 0;                                       /* C9 r2: a new stream starts on the plain X2 clock (t_off is set only under an A1 stop, and the flush clears it too) */
            if (q->st == TP3_X3_ST_IDLE || q->st == TP3_X3_ST_REST) x3_st(q, TP3_X3_ST_PLAY);   /* START: IDLE or REST -> PLAY */
            if (q->drive) {                                     /* (X3Ki): the START tick is HOLD at E0 (drive_final); C3 (START gate): the verified bounds no longer freeze here (teq_step grows V after START); no snap and no fallback mark stands while a stream plays */
                q->started_now = 1;
                q->rest_valid = 0;
                q->fb_from_stream = 0;
                {   /* the stamp that authorized THIS START (age_first_hold passed: an adoption under this xe in this age run), one fixed record, O(1) */
                    uint64_t aa = p->n - q->sp.snap_tick;       /* the exact age of the authorizing snapshot at THIS START tick, from its source tick (one subtraction) */
                    uint64_t ga = aa > 0xFFFFFFu ? 0xFFFFFFu : aa, gb = q->sp.ag_b > 0xFFFFFFu ? 0xFFFFFFu : q->sp.ag_b;
                    rec(q, TP3_X3_K_STAMP, 0u, p->sid, ga | (gb << 24), q->sp.last_serial, q->sp.snap_tick, q->sp.snap_xe, q->sp_auth_hash);
                }
            }
        }
        if (q->drive && st_before == TP3_X2_ST_WAIT && p->st == TP3_X2_ST_ENDED && !q->drv_req) q->drv_req = TP3_X3_DQ_ENDED;   /* (ii): the stream ended in WAIT without START (END_EMPTY / END_PERIOD / END_REFUSED): code 3, the first code of the tick wins */
    }
    if (q->drive) drive_final(q);                               /* (M-1): the last statement before the status writes, on every path out of the tick */
    tp3_x2_status_write(p);
    status_out(q);
    if (q->drive && q->exv && !q->rebase_req) teq_step(q);      /* v28: not while the rebase request is pending (the view still holds the old section's s until the executor commits). C5 (START gate): the compare that grows V, once per tick in every X2 state, after the START rule of step 9 (teq_eval stays the pre-START gate); a mismatch latches here (C13) and its request is read by the module after the tick */
    if (q->frame_req) frame_next(q);
    split_out(q);                                             /* S0 (B7): the snapshot for the checker and the split counters */
    gen_close_pub(q);                                         /* the flux word closes only now, after ctl->xe and the new snapshot (a checker can never read a new even flux around the old snapshot) */
    if (q->held_land_rs && front) release_held_land(q);
    gr_grant(q, in);                                            /* v14: the ONE grant site, the LAST statement of the tick (after status_out, teq_step and split_out): a fresh token for a live exact LAND / END rest */
}
