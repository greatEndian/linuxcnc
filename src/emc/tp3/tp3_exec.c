/* TP3-R11 model: executor state machine (architecture §A.4, §D.1). One call per servo tick. */
#include "tp3_exec.h"
#include "tp3_ovr.h"                      /* the exact downward cap of feed x override */

/* v14: the invalidation hook (tp3_exec.h inval_fn), O(1) */
static inline void ex_inval(tp3_exec *ex, uint32_t site)
{
    if (ex->inval_fn) ex->inval_fn(ex->inval_ctx, site);
}

int tp3_exec_init(tp3_exec *ex, double T)
{
    memset(ex, 0, sizeof *ex);
    if (!(T > 0.0 && T <= 0.1)) { ex->st = TP3_FAULT; ex->fault_why = TP3_FW_NOSTATE; return -1; }   /* setup error */
    ex->T = T;
    ex->st = TP3_IDLE;
    ex->last_mode = TP3_GO;
    ex->dir = 1;
    ex->R_ret = 50.0;
    ex->out_hold = UINT64_MAX;
    return 0;
}

static double region_end(const tp3_exec *ex, int i)
{
    return i + 1 < ex->nlook ? ex->look[i + 1].s0 : ex->prev_s1;
}

static void retire_behind(tp3_exec *ex)
{
    int keep = 0;                                   /* first region still inside the retention window */
    double s_keep = ex->x.s - ex->R_ret;
    for (int i = 0; i < ex->nlook; i++) {
        double end = i + 1 < ex->nlook ? ex->look[i + 1].s0 : ex->prev_s1;
        if (end <= s_keep && ex->x.s >= ex->look[i].s0) keep = i + 1;
        else break;
    }
    if (keep >= ex->nlook) keep = ex->nlook - 1;
    if (keep > 0) {
        memmove(ex->look, ex->look + keep, (size_t)(ex->nlook - keep) * sizeof ex->look[0]);
        memmove(ex->look2, ex->look2 + keep, (size_t)(ex->nlook - keep) * sizeof ex->look2[0]);
        ex->nlook -= keep;
    }
}

/* forward only: make room for adoption by dropping retained regions that lie entirely behind s. The forward
 * governor never reads behind s, so nothing it uses changes; reverse retention becomes "up to R_ret, as
 * capacity allows". Without this, short regions fill the window with history and adoption deadlocks (P2.3). */
static void evict_behind(tp3_exec *ex, int need)
{
    int drop = 0;
    while (drop < need && drop + 1 < ex->nlook && region_end(ex, drop) <= ex->x.s) drop++;
    if (drop > 0) {
        memmove(ex->look, ex->look + drop, (size_t)(ex->nlook - drop) * sizeof ex->look[0]);
        memmove(ex->look2, ex->look2 + drop, (size_t)(ex->nlook - drop) * sizeof ex->look2[0]);
        ex->nlook -= drop; ex->evicted += (uint64_t)drop;
    }
}

/* P3: pieces follow the regions: drop those behind the retention window, or behind s when room is needed.
 * The window is a ring, so dropping is O(1) (a memmove of up to 54 KB per call was an RT cost, M-A audit). */
static tp3_xpiece *pc_at(tp3_exec *ex, int i)
{
    return &ex->pc[(ex->pc_head + i) % TP3_MAX_PIECES];
}

static const tp3_xpiece *pc_at_c(const tp3_exec *ex, int i)
{
    return &ex->pc[(ex->pc_head + i) % TP3_MAX_PIECES];
}

static void retire_pieces(tp3_exec *ex, int need)
{
    double s_keep = ex->x.s - ex->R_ret;
    while (ex->npc > 1 && (pc_at(ex, 0)->s1 <= s_keep || (need > 0 && pc_at(ex, 0)->s1 <= ex->x.s))) {
        ex->pc_head = (ex->pc_head + 1) % TP3_MAX_PIECES;
        ex->npc--;
        if (need > 0) need--;
    }
}

const tp3_xpiece *tp3_exec_piece_at(const tp3_exec *ex, double s)
{
    const tp3_xpiece *best = 0;
    for (int i = 0; i < ex->npc; i++) {
        if (pc_at_c(ex, i)->s0 <= s) best = pc_at_c(ex, i);
        else break;
    }
    if (!best && ex->npc > 0) best = pc_at_c(ex, 0);
    return best;
}

/* mirrored view for reverse run: regions behind s, reflected s' = -s; horizon end = -(end of reverse travel) */
static int build_rev_env(const tp3_exec *ex, tp3_region *buf, tp3_env *env)
{
    int m = 0;
    for (int i = ex->nlook - 1; i >= 0 && m < TP3_MAX_REGIONS; i--) {
        if (ex->look[i].s0 >= ex->x.s + 1e-12 && i > 0) continue;       /* entirely ahead of s */
        buf[m].s0 = -region_end(ex, i);
        buf[m].V = ex->look[i].V; buf[m].A = ex->look[i].A; buf[m].J = ex->look[i].J;
        m++;
    }
    env->r = buf; env->n = m; env->s_end = ex->nlook > 0 ? -tp3_exec_travel_end(ex, -1, 0) : 0.0;
    env->soft = 0; env->nsoft = 0;
    return m;
}

/* D1 (B5): some adopted region has band-2 limits that differ from band 1 */
int tp3_exec_band2(const tp3_exec *ex)
{
    for (int i = 0; i < ex->nlook; i++)
        if (ex->look2[i].V != ex->look[i].V || ex->look2[i].A != ex->look[i].A || ex->look2[i].J != ex->look[i].J)
            return 1;
    return 0;
}


/* C7 (START gate): *vbind (when given) = 1 iff span_on cut the forward end: span_v is below the end the horizon / stop points give. Forward only; 0 otherwise.
 * span_v that is not a number in [0, DBL_MAX] is taken as 0 (fail closed: a NaN would fail every compare of the governor open). BOUND: npc <= TP3_MAX_PIECES. */
static double travel_end2(const tp3_exec *ex, int dir, int *stop_point, int *vbind)
{
    int sp = 0;
    double e;
    if (vbind) *vbind = 0;
    if (dir > 0) {
        e = ex->prev_s1;
        for (int i = 0; i < ex->npc; i++) {
            const tp3_xpiece *q = pc_at_c(ex, i);
            if (q->p.kind != TP3_PIECE_NONE && q->p.stop_end && q->s1 > ex->x.s && q->s1 < e) { e = q->s1; sp = 1; }
        }
        if (ex->span_on) {                           /* C7: never travel beyond the compared span */
            double V = ex->span_v >= 0.0 && ex->span_v <= DBL_MAX ? ex->span_v : 0.0;
            if (V < e) { e = V; if (vbind) *vbind = 1; }
        }
    } else {
        e = ex->nlook > 0 ? ex->look[0].s0 : ex->x.s;
        if (ex->has_rev_floor && ex->rev_floor > e) e = ex->rev_floor;
        for (int i = 0; i < ex->npc; i++) {
            const tp3_xpiece *q = pc_at_c(ex, i);
            if (q->p.kind != TP3_PIECE_NONE && q->p.stop_end && q->s1 < ex->x.s && q->s1 > e) { e = q->s1; sp = 1; }
            /* P3.8: never back into a spindle-synchronized piece (stock refuses them in reverse) */
            if (q->p.kind != TP3_PIECE_NONE && q->p.sync && q->s0 < ex->x.s) {
                double lim = q->s1 < ex->x.s ? q->s1 : ex->x.s;
                if (lim > e) { e = lim; sp = q->s1 < ex->x.s; }
            }
        }
        if (e > ex->x.s) { e = ex->x.s; sp = 0; }  /* never ahead of s: no reverse travel at all */
    }
    if (stop_point) *stop_point = sp;
    return e;
}

double tp3_exec_travel_end(const tp3_exec *ex, int dir, int *stop_point)
{
    return travel_end2(ex, dir, stop_point, 0);
}

const tp3_xpiece *tp3_exec_piece_dir(const tp3_exec *ex, double s, int dir)
{
    if (dir > 0) return tp3_exec_piece_at(ex, s);
    const tp3_xpiece *best = 0;
    for (int i = 0; i < ex->npc; i++) {
        if (pc_at_c(ex, i)->s0 < s) best = pc_at_c(ex, i);
        else break;
    }
    return best ? best : tp3_exec_piece_at(ex, s);
}

int tp3_exec_move_at(const tp3_exec *ex, double s, uint64_t *iseq)
{
    const tp3_xpiece *q = tp3_exec_piece_at(ex, s);
    if (!q || q->p.kind == TP3_PIECE_NONE) return 0;
    uint64_t at = q->p.iseq;
    for (int k = 0; k < q->p.nmid && s >= q->p.mid_s[k]; k++) at = q->p.iseq + (uint64_t)k + 1;
    *iseq = at;
    return 1;
}

int tp3_exec_move_start(const tp3_exec *ex, uint64_t iseq, double *s)
{
    for (int i = 0; i < ex->npc; i++) {
        const tp3_xpiece *q = pc_at_c(ex, i);
        if (q->p.kind == TP3_PIECE_NONE) continue;
        if (iseq == q->p.iseq) { *s = q->s0; return 1; }
        if (iseq > q->p.iseq && iseq <= q->p.iseq + (uint64_t)q->p.nmid) { *s = q->p.mid_s[iseq - q->p.iseq - 1]; return 1; }
    }
    return 0;
}

/* P3.7: the programmed feed of the pieces ahead in direction dir, times the feed scale, as target-only caps
 * (in the mirrored frame for a reverse run); the piece at s is the target itself */
static void build_soft(tp3_exec *ex, const tp3_inputs *in, int dir)
{
    ex->nsoft = 0;
    if (!in->feed_caps || !(in->feed_scale >= 0.0 && in->feed_scale <= DBL_MAX)) return;
    for (int k = 0; k < ex->npc; k++) {
        const tp3_xpiece *q = pc_at_c(ex, dir > 0 ? k : ex->npc - 1 - k);
        if (q->p.kind == TP3_PIECE_NONE || !(q->p.feed > 0.0)) continue;
        if (dir > 0 ? !(q->s0 > ex->x.s) : !(q->s1 < ex->x.s)) continue;
        tp3_region *c = &ex->soft[ex->nsoft++];
        c->s0 = dir > 0 ? q->s0 : -q->s1;
        c->V = tp3_ovr_mul(q->p.feed, in->feed_scale);   /* never above the exact feed x override */
        c->A = 0.0; c->J = 0.0;
    }
}

static int exec_at_rest(const tp3_exec *ex);

void tp3_exec_piece_pose(const tp3_xpiece *q, double s, tpn_vec *p, tpn_vec *d1)
{
    double u = q->p.u0 + (s - q->s0);
    if (q->p.kind == TP3_PIECE_BLEND && q->p.bdeg == TP3_BDEG_SEPTIC) { tpnBlendEval7(&q->p.blend, u, p, d1); return; }
    if (q->p.kind == TP3_PIECE_BLEND) { tpnBlendEval(&q->p.blend, u, p, d1); return; }
    if (q->p.kind == TP3_PIECE_TAP) {
        const tpn_geom *g = &q->p.geom;
        double w = u <= g->L ? u : 2.0 * g->L - u, sg = u <= g->L ? 1.0 : -1.0;
        if (w < 0.0) w = 0.0;
        for (int i = 0; i < TPN_NAX; i++) {
            p->v[i] = g->p0.v[i] + g->g.v[i] * w;
            if (d1) d1->v[i] = sg * g->g.v[i];
        }
        return;
    }
    tpnGeomEval(&q->p.geom, u, p, d1, 0);
}

int tp3_exec_skip_tap(tp3_exec *ex)
{
    const tp3_xpiece *q = tp3_exec_piece_at(ex, ex->x.s);
    if (!q || q->p.kind != TP3_PIECE_TAP || ex->x.s != q->s0 || !exec_at_rest(ex) || ex->land_active) return 0;
    ex->x.s = q->s1;
    ex->gov.brake_active = 0; ex->gov.ref_valid = 0; ex->gov.pend_valid = 0;
    return 1;
}

int tp3_exec_pose_ok(const tpn_vec *p)
{
    for (int i = 0; i < TPN_NAX; i++)
        if (!tp3_isfinite(p->v[i])) return 0;
    return 1;
}

static int piece_eval(const tp3_piece *q, double s0, double s, tpn_vec *p)
{
    double u = q->u0 + (s - s0);
    if (q->kind == TP3_PIECE_TAP) {
        tp3_xpiece x; x.s0 = s0; x.s1 = s0 + 2.0 * q->geom.L; x.p = *q;
        tp3_exec_piece_pose(&x, s, p, 0);
        return 0;
    }
    if (q->kind == TP3_PIECE_LINE || q->kind == TP3_PIECE_ARC) { tpnGeomEval(&q->geom, u, p, 0, 0); return 0; }
    if (q->kind == TP3_PIECE_BLEND && q->bdeg == TP3_BDEG_SEPTIC) { tpnBlendEval7(&q->blend, u, p, 0); return 0; }
    if (q->kind == TP3_PIECE_BLEND) { tpnBlendEval(&q->blend, u, p, 0); return 0; }
    return -1;
}

/* What the checks of a piece read from the piece before it (p = 0: there is none): the sequence number and the start it must have, the last move and whether its end was reported, and that piece from s0 to s1 */
typedef struct { uint64_t seq, iseq; double want, s0, s1; const tp3_piece *p; int have_iseq, seg_end; } tp3_before;

/* P3 checks that need the previous piece: intake order, and p(s) continuous across the join (P-16) */
static tp3_chunk_reason piece_link(const tp3_exec *ex, const tp3_before *b, const tp3_chunk *c)
{
    const tp3_piece *q = &c->piece;
    /* C5: a pose at u = u0 + (s - s0) carries the rounding of s (an ulp of |s| per unit of path rate) */
    double ulp_s = 4.0 * DBL_EPSILON * fabs(c->s0);
    if (q->kind == TP3_PIECE_NONE) return TP3_CHUNK_OK;
    if (!b->p && ex->have_anchor) {                 /* first piece after a reset starts where the machine is */
        tpn_vec pb;
        if (piece_eval(q, c->s0, c->s0, &pb)) return TP3_CHUNK_BAD_GEOM;
        for (int i = 0; i < TPN_NAX; i++)
            if (!(fabs(ex->anchor.v[i] - pb.v[i]) <= 1e-9 + 1e-12 * fabs(ex->anchor.v[i]) + ulp_s))
                return TP3_CHUNK_DISCONTINUOUS;
    }
    if (b->have_iseq) {
        /* the same record, or the next one once the last one's end was reported (seg_end); without that,
         * only a blend may start the next one -- its start is that end. Any other jump skipped a move end
         * no chunk reported: rejected, so line numbers and synced outputs never jump silently */
        int ok = b->seg_end ? q->iseq == b->iseq + 1
                            : (q->iseq == b->iseq
                               || (q->iseq == b->iseq + 1 && q->kind == TP3_PIECE_BLEND));
        if (!ok) return TP3_CHUNK_BAD_SEGMENT;
    }
    if (b->p && b->p->kind != TP3_PIECE_NONE) {
        tpn_vec pa, pb;
        if (piece_eval(b->p, b->s0, b->s1, &pa) || piece_eval(q, c->s0, c->s0, &pb)) return TP3_CHUNK_BAD_GEOM;
        for (int i = 0; i < TPN_NAX; i++)
            if (!(fabs(pa.v[i] - pb.v[i]) <= 1e-9 + 1e-12 * fabs(pa.v[i]) + ulp_s)) return TP3_CHUNK_DISCONTINUOUS;
        /* C4 (E6-05): where the planner published no stop the direction goes on: a collinear line, the same
         * primitive, or a blend matching both moves; anything else is a corner run at speed */
        if (!b->p->stop_end && b->p->kind != TP3_PIECE_TAP && q->kind != TP3_PIECE_TAP) {
            tpn_vec ta, tb, ea, eb;
            tp3_piece_tangent(b->p, b->s0, b->s1, &ta, &ea);
            tp3_piece_tangent(q, c->s0, c->s0, &tb, &eb);
            for (int i = 0; i < TPN_NAX; i++)
                if (!(fabs(ta.v[i] - tb.v[i]) <= TP3_KINK_EPS + ea.v[i] + eb.v[i])) return TP3_CHUNK_KINK;
        }
    }
    return TP3_CHUNK_OK;
}

static int exec_at_rest(const tp3_exec *ex)
{
    return ex->x.v <= 1e-12 && ex->x.v >= -1e-12 && ex->x.a <= 1e-12 && ex->x.a >= -1e-12;
}

/* S0 (errata s.9): the conservative O(1) room pre-check: nreg read once from the peek (after the acquire of prod in
 * tp3_ring_available), clamped; no state change. A lying nreg only defers until the window drains; the real room test and the checksum still run. */
static int room_blocked(const tp3_exec *ex, const tp3_chunk *c)
{
    int n = *(const volatile int *)&c->nreg, blocked = 0;
    if (n < 0) n = 0;
    if (n > TP3_CHUNK_REGIONS) n = TP3_CHUNK_REGIONS;
    if (ex->nlook + n > TP3_MAX_REGIONS) {
        int ev = 0;                         /* regions evict_behind could drop: at most 8 scanned, never nlook - 1 or more */
        while (ev < 8 && ev + 1 < ex->nlook && region_end(ex, ev) <= ex->x.s) ev++;
        blocked = ex->dir <= 0 || ev < ex->nlook + n - TP3_MAX_REGIONS;
    }
    if (ex->npc >= TP3_MAX_PIECES && ex->dir <= 0) blocked = 1;
    return blocked;
}

/* 1 = the chunk at the ring head would cost work in this tick (adopt or old-epoch discard). A chunk held by the exact-stop gate,
 * the window room or a fault is not due: it may wait for many ticks. Read only. */
/* every stored path position L lower. Bounded: nlook <= TP3_MAX_REGIONS (two arrays), npc <= TP3_MAX_PIECES (s0, s1 and the nmid <= TP3_PIECE_MIDS move ends) */
static void lower_all(tp3_exec *ex, double L)
{
    ex->x.s -= L;
    ex->x_ok.s -= L;
    ex->prev_s1 -= L;
    for (int i = 0; i < ex->nlook && i < TP3_MAX_REGIONS; i++) {
        ex->look[i].s0 -= L;
        ex->look2[i].s0 -= L;
    }
    for (int i = 0; i < ex->npc && i < TP3_MAX_PIECES; i++) {
        tp3_xpiece *q = pc_at(ex, i);
        q->s0 -= L;
        q->s1 -= L;
        for (int k = 0; k < q->p.nmid && k < TP3_PIECE_MIDS; k++) q->p.mid_s[k] -= L;
    }
    ex->travel_end -= L;
    if (ex->has_rev_floor) ex->rev_floor -= L;
    if (ex->sync_phase && ex->sync_upr > 0.0) ex->offset += L / ex->sync_upr;   /* position sync: the tracking error stays the same */
    ex->fore.send -= L; ex->fore.st = ex->fore.tries = ex->fore.near = 0;          /* a start run ahead is made anew in the new numbers */
    ex->gov.brake_active = 0; ex->gov_rev.brake_active = 0;
    ex->gov.ref_valid = 0; ex->gov_rev.ref_valid = 0;
    ex->gov.pend_valid = 0; ex->gov_rev.pend_valid = 0;
}
/* THE ZERO POINT OF A LONG PATH GOES ALONG (tp3_frame.h): in motion or at rest, only the numbers change */
void tp3_exec_frame_next(tp3_exec *ex)
{
    lower_all(ex, TP3_S_FRAME);
    ex->stream_x.s -= TP3_S_FRAME;
    ex->fr++;
}
static uint32_t head_frame(const tp3_exec *ex)      /* the frame of the next chunk's numbers */
{
    return ex->sec_closed ? 0u : ex->wfr + (ex->wire_s1 >= TP3_S_WRAP ? 1u : 0u);
}

/* v28: the section rebase. Precondition: the last adopted chunk closed its section, no landing runs, the state is numerically at rest and
 * x.s has the BITS of prev_s1 = L. Every stored path position moves by -L (L - L = +0.0 exactly); shifted history is rounded to ulp(L), so reverse run keeps working with negative s.
 * Bounded: nlook <= TP3_MAX_REGIONS (two arrays), npc <= TP3_MAX_PIECES (s0, s1 and the nmid <= TP3_PIECE_MIDS move ends). No heap, lock, syscall or print.
 * static; its only caller is tp3_exec_section_enter below, after the successor preflight. No other file can shift the frame or move sec_ord. */
static int rebase_shift(tp3_exec *ex)
{
    const double L = ex->prev_s1;
    if (!ex->sec_closed || ex->land_active || !exec_at_rest(ex) || __builtin_memcmp(&ex->x.s, &L, sizeof L) != 0) {
        ex_inval(ex, TP3_EX_INV_FAULT);
        ex->fault_pending = 1;
        if (ex->fault_why == TP3_FW_NONE) ex->fault_why = TP3_FW_STREAM;
        return -1;
    }
    if (!ex->sec_pend) ex->stream_x.s -= L;         /* a pending section entry already holds X3's stream position in the next frame (the tick adds prev_s1 to it) */
    ex->sec_pend = 0;
    lower_all(ex, L);
    ex->wire_s1 = 0.0;
    ex->wfr = ex->fr = 0u;
    ex->tk.on = 0;                              /* nothing is made ready across a section entry */
    ex->gate = 0;
    ex->sec_closed = 0;
    ex->rebase_L = L;
    ex->sec_ord++;
    return 0;
}

/* the successor chunk, as a COPY, passes the cheap identity checks before any frame change: checksum, exact epoch, exact sequence, RT's own seal pair. A copy that fails them is never
 * a reason to rebase or to wait: it goes on, unshifted, to the ordinary validation below, which rejects it with the reason of record (retained history, sec_ord and the wait counters stay as they were). */
static int sec_preflight(const tp3_exec *ex, const tp3_chunk *local)
{
    if (local->checksum != tp3_chunk_checksum(local)) return 0;
    if (local->epoch != ex->epoch || local->seq != ex->next_seq) return 0;
    if (ex->seal_check && (local->cfg_id != ex->seal_cfg || local->ldig != ex->seal_L)) return 0;
    return 1;
}

/* v28: 1 = the chunk at the ring head opens a new section and the executor has not been rebased yet. A REFUSED chunk is never held here: it goes on to its own rejection */
static int sec_boundary(const tp3_exec *ex, const tp3_chunk *c)
{
    if (!ex->sec_closed || ex->prev_s1 == 0.0) return 0;
    double s0 = *(const volatile double *)&c->s0;
    return s0 == 0.0 && !__builtin_signbit(s0) && *(const volatile int *)&c->piece.kind != TP3_PIECE_REFUSED;
}

/*  (closes ): the ONE entry into the next section, for adopt (direct mode), adopt (driven mode: granted = 0, it only waits) and the module's X3 grant (granted = 1). The full successor preflight
 * (sec_preflight: checksum, exact epoch, exact seq, the active seal pair, on a COPY, cached per head chunk AND per active seal pair in pf_cn / pf_sck / pf_scfg / pf_sL) runs on the chunk at the ring head BEFORE rebase_shift, the only code that moves the frame or sec_ord.
 * A granted entry whose successor is not there yet WAITs (sec_waits + 1, nothing shifted) and sets sec_pend: X3's words are already in the next frame (its early rearm lets the producer publish and the checker seal
 * the successor), the executor keeps its own frame (the tick adds prev_s1 to X3's stream position) until a later call finds an authenticated successor. The wait never blocks that successor: it reads nothing but the ring head.
 * A head chunk that fails the preflight is REJECT: no shift, no sec_ord change, the caller goes on to tp3_chunk_validate, which rejects it with the reason of record (as the R2 direct path does). A stale-epoch head is
 * WAIT: adopt discards it first. O(1): <= one chunk copy per head chunk, no loop, no lock, no syscall. */
int tp3_exec_section_enter(tp3_exec *ex, tp3_ring *ring, int granted)
{
    if (!ex->sec_closed || ex->prev_s1 == 0.0 || ex->st == TP3_FAULT || ex->fault_pending || ex->reject_latched) return TP3_SEC_REJECT;   /* nothing to enter, or a stop is under way */
    const int pend = granted && ex->sec_ext;
    if (tp3_ring_available(ring, ex->consumer_next) == 0) {
        ex->sec_waits++;
        if (pend) ex->sec_pend = 1;
        return TP3_SEC_WAIT;
    }
    const tp3_chunk *c = tp3_ring_peek(ring, ex->consumer_next);
    if (*(const volatile uint64_t *)&c->epoch < ex->epoch) {
        ex->sec_waits++;
        if (pend) ex->sec_pend = 1;
        return TP3_SEC_WAIT;
    }
    int pf_ok = sec_boundary(ex, c);                /* a head that does not open the next section (s0 not +0.0, a REFUSED piece) is not a successor */
    /*  (closes  ): a cached pass is valid only for the head chunk AND the active seal pair it passed under. The pair can change (a cfg_take) while the same ungranted head waits for X3's grant;
     * then the cache misses and sec_preflight runs again, on a fresh copy, BEFORE rebase_shift (the only code that moves the frame or sec_ord): a head sealed under the old pair is REJECT (no shift, no sec_ord change). */
    if (pf_ok && !(ex->pf_cn == ex->consumer_next + 1u && ex->pf_sck == ex->seal_check && ex->pf_scfg == ex->seal_cfg && ex->pf_sL == ex->seal_L)) {
        tp3_chunk pf = *c;
        pf_ok = sec_preflight(ex, &pf);
        if (pf_ok) {
            ex->pf_cn = ex->consumer_next + 1u;
            ex->pf_sck = ex->seal_check; ex->pf_scfg = ex->seal_cfg; ex->pf_sL = ex->seal_L;
        } else {
            ex->pf_cn = 0u;                         /* a failed preflight drops any earlier pass for this head */
        }
    }
    if (!pf_ok) {
        if (pend) ex->sec_pend = 1;                 /* the frame stays pending: X3 is already in the next one; the executor's validation faults at rest */
        return TP3_SEC_REJECT;
    }
    if (!granted) {                                 /* driven adopt: the successor is good, X3's grant has not come */
        ex->sec_waits++;
        return TP3_SEC_WAIT;
    }
    return rebase_shift(ex) == 0 ? TP3_SEC_DONE : TP3_SEC_FAULT;
}

static int tk_is(const tp3_exec *ex);

/* 1 = c is the first piece of a program, and it is not checked yet. It and the first cell of data both meet a cold cache. The tool stands, so its checks are made in portions, one per cycle, as those of the pieces ahead (take_ahead); the data stage
 * keeps its whole share meanwhile. One that fails a check, or belongs to an old epoch, takes the ordinary way (adopt) */
static int first_open(const tp3_exec *ex, const tp3_chunk *c)
{
    return ex->next_seq == 0 && *(const volatile uint64_t *)&c->epoch == ex->epoch && (!tk_is(ex) || (ex->tk.end == ex->consumer_next && ex->tk.why == TP3_CHUNK_OK));
}

int tp3_exec_chunk_due(const tp3_exec *ex, tp3_ring *ring)
{
    if (ex->st == TP3_FAULT || ex->fault_pending || ex->reject_latched || tp3_ring_available(ring, ex->consumer_next) == 0) return 0;   /* FAULT: tp3_exec_tick does not call adopt */
    const tp3_chunk *c = tp3_ring_peek(ring, ex->consumer_next);
    if (*(const volatile uint64_t *)&c->epoch < ex->epoch) return 1;
    if (room_blocked(ex, c) || first_open(ex, c)) return 0;
    if (head_frame(ex) > ex->fr) return 1;      /* the motion may reach its frame in this very cycle, behind X1 and before the executor: a cycle in which a chunk can come in, for X1's share */
    if (sec_boundary(ex, c)) return !ex->sec_ext && exec_at_rest(ex) && ex->x.s == ex->prev_s1;   /* v28: driven = a wait for X3's transition, not work */
    return !ex->gate || (exec_at_rest(ex) && ex->x.s == ex->prev_s1);
}

_Static_assert(TPN_NSUB % 2 == 0, "the parts of a blend in two halves");
_Static_assert(TP3_TK_N >= 2u && TP3_TK_N < TP3_RING_SLOTS, "a piece made ready and the one before it lie in different places");
static int tk_is(const tp3_exec *ex)            /* do the pieces made ready, and the one in work, still count? What else their checks read is the piece before each, and that one is the last piece taken over or ready itself */
{
    return ex->tk.on && ex->tk.end - ex->consumer_next <= TP3_TK_N && ex->tk.ep == ex->epoch && ex->tk.fr == ex->fr
        && ex->tk.sck == ex->seal_check && ex->tk.cfg == ex->seal_cfg && ex->tk.L == ex->seal_L;
}

static tp3_before tk_before(const tp3_exec *ex)     /* the piece before the one in work: the last one taken over, or the one that is ready before it (never the last of a section, never of kind NONE, and it comes in with the numbers it has: take_ahead) */
{
    tp3_before b;
    if (ex->tk.end == ex->consumer_next) {
        const tp3_xpiece *a = ex->npc > 0 ? pc_at_c(ex, ex->npc - 1) : 0;
        b.seq = ex->next_seq; b.want = tp3_next_s0(ex->sec_closed, ex->wire_s1);
        b.have_iseq = ex->have_iseq; b.iseq = ex->last_iseq; b.seg_end = ex->last_seg_end;
        b.p = a ? &a->p : 0; b.s0 = a ? a->s0 : 0.0; b.s1 = a ? a->s1 : 0.0;
    } else {
        const tp3_chunk *a = &ex->tk.c[(ex->tk.end - 1u) % TP3_TK_N];
        b.seq = a->seq + 1u; b.want = tp3_next_s0(0, a->s1);
        b.have_iseq = 1; b.iseq = a->piece.iseq + (uint64_t)a->piece.nmid; b.seg_end = a->piece.seg_end;
        b.p = &a->piece; b.s0 = a->s0; b.s1 = a->s1;
    }
    return b;
}

/* ONE PORTION of the checks of the piece of index tk.end, on realtime's own copy. The same checks in the same order on the same words as ever; only the cycle in which each is made differs */
static void tk_step(tp3_exec *ex, const tp3_chunk *head)
{
    tp3_chunk *const c = &ex->tk.c[ex->tk.end % TP3_TK_N];
    tp3_chunk_reason why = TP3_CHUNK_OK;
    tp3_before b;
    int next = ex->tk.at + 1;
    switch (ex->tk.at) {
    case TP3_TK_COPY:                           /* copy, then validate the copy */
        *c = *head;
        if (c->checksum != tp3_chunk_checksum(c)) why = TP3_CHUNK_CHECKSUM;
        break;
    case TP3_TK_FORM:
        b = tk_before(ex);
        why = tp3_chunk_words(c, b.seq, ex->epoch, b.want);
        if (why == TP3_CHUNK_OK && ex->seal_check && (c->cfg_id != ex->seal_cfg || c->ldig != ex->seal_L)) why = TP3_CHUNK_SEAL;   /* S0: 2 compares */
        if (why == TP3_CHUNK_OK) why = tp3_piece_validate(c, ex->require_geom);
        break;
    case TP3_TK_LINK:
        b = tk_before(ex);
        why = piece_link(ex, &b, c);
        if (!ex->cert_ax || c->piece.kind == TP3_PIECE_NONE) { next = TP3_TK_READY; break; }
        if (why == TP3_CHUNK_OK && ex->cert_ax(ex->cert_ctx, c->piece.iseq, &ex->tk.ax) != 0) why = TP3_CHUNK_BAD_SEGMENT;     /* C4 (E6-04): the limits of the move it belongs to, as realtime queued it */
        for (int k = 0; k < TPN_NSUB; k++) ex->tk.pt.have[k] = 0;
        if (c->piece.kind != TP3_PIECE_BLEND) next = TP3_TK_CERT;
        break;
    case TP3_TK_PARTS0: case TP3_TK_PARTS1:
        for (int k = 0; k < TPN_NSUB / 2; k++) tp3_blend_part(&c->piece, (ex->tk.at - TP3_TK_PARTS0) * (TPN_NSUB / 2) + k, &ex->tk.pt);
        break;
    case TP3_TK_CERT:
        why = c->piece.kind == TP3_PIECE_BLEND ? tp3_blend_certify(c, &ex->tk.ax, TP3_CERT_TOL, &ex->tk.pt) : tp3_chunk_certify(c, &ex->tk.ax, TP3_CERT_TOL, 0);
        break;
    default:
        return;
    }
    ex->tk.why = why;
    ex->tk.at = next;
    if (why == TP3_CHUNK_OK && next == TP3_TK_READY) {      /* ready: the one behind it is next */
        ex->tk.end++;
        ex->tk.at = TP3_TK_COPY;
        if (c->s1 >= TP3_S_WRAP) ex->tk.wf++;
    }
}

static void tk_begin(tp3_exec *ex)              /* nothing is ready; the piece at the ring's head is the first in work */
{
    ex->tk.on = 1;
    ex->tk.end = ex->consumer_next;
    ex->tk.ep = ex->epoch;
    ex->tk.fr = ex->fr;
    ex->tk.sck = ex->seal_check; ex->tk.cfg = ex->seal_cfg; ex->tk.L = ex->seal_L;
    ex->tk.wf = head_frame(ex);
    ex->tk.at = TP3_TK_COPY;
    ex->tk.why = TP3_CHUNK_OK;
}

/* The window is full and the next pieces of this section wait for room: one portion of the checks of the first that is not ready yet, per cycle. Nothing of the window, the motion or the ring changes. A piece that fails here is left alone:
 * adopt checks it again from the start when it is due, and reports it then */
static void take_ahead(tp3_exec *ex, tp3_ring *ring)
{
    if (!tk_is(ex)) tk_begin(ex);
    const uint64_t i = ex->tk.end;
    if (i - ex->consumer_next >= TP3_TK_N || ex->tk.why != TP3_CHUNK_OK || ex->tk.wf > ex->fr || tp3_ring_available(ring, i) == 0) return;
    if (ex->tk.at == TP3_TK_COPY) {             /* the first piece of the next section waits for that entry; what stands behind a ready piece of kind NONE, or behind one whose numbers change when it comes in (another frame), waits until that one is in */
        const tp3_chunk *a = &ex->tk.c[(i - 1u) % TP3_TK_N];
        if (i == ex->consumer_next ? ex->gate || ex->sec_closed : a->piece.stop_end == 1 || a->piece.kind == TP3_PIECE_NONE || a->s1 >= TP3_S_WRAP || ex->tk.wf != ex->fr) return;
        if (*(const volatile uint64_t *)&tp3_ring_peek(ring, i)->epoch != ex->epoch) return;
    }
    tk_step(ex, tp3_ring_peek(ring, i));
}

static void adopt(tp3_exec *ex, tp3_ring *ring)
{
    uint64_t avail = tp3_ring_available(ring, ex->consumer_next);
    /* 1 chunk per tick up to 1.5 ms, 2 above (both give at least 1000 chunks/s; 1 at 2 ms would give 500/s and the planner
     * puts no minimum duration on a chunk) */
    int cap = ex->T <= 0.00150 ? 1 : 2;
    for (int k = 0; k < cap && k < TP3_ADOPT_PER_TICK && avail > 0; k++, avail--) {
        const tp3_chunk *c = tp3_ring_peek(ring, ex->consumer_next);
        if (room_blocked(ex, c)) {                  /* BEFORE the copy: blocked = return with no copy and no state change (evict / retire stay after validation) */
            ex->room_defer++;
            take_ahead(ex, ring);
            return;
        }
        if (head_frame(ex) > ex->fr && !(*(const volatile uint64_t *)&c->epoch < ex->epoch)) return;     /* it comes in when the motion is in its frame */
        /* the exact-stop gate BEFORE the copy. An old-epoch head goes on to the discard test below, as before. */
        if (ex->gate && !(*(const volatile uint64_t *)&c->epoch < ex->epoch)) {
            if (exec_at_rest(ex) && ex->x.s == ex->prev_s1) ex->gate = 0;
            else return;
        }
        /* v28: a new section is entered only through the rebase, and BEFORE the copy. Driven (sec_ext): X3's job transition does it, this waits (never a reject); else here, at rest on the end.
         * the successor is preflighted (sec_preflight, on a COPY, once per head chunk: pf_cn caches consumer_next + 1 of a pass) BEFORE the rebase or the driven wait; a chunk that fails goes on, unshifted, to the validation below */
        if (!(*(const volatile uint64_t *)&c->epoch < ex->epoch) && sec_boundary(ex, c)) {
            if (!ex->sec_ext && !(exec_at_rest(ex) && ex->x.s == ex->prev_s1)) return;     /* direct, not yet at rest on the end: wait, no copy (as before) */
            /* the single entry (preflight, then the shift). Direct: granted here. Driven: it only waits for X3's grant (the module's call of the same entry). A chunk that fails the preflight (REJECT) goes on, unshifted, to the validation */
            const int rc = tp3_exec_section_enter(ex, ring, !ex->sec_ext);
            if (rc == TP3_SEC_WAIT || rc == TP3_SEC_FAULT) return;
        }
        if (first_open(ex, c)) {                /* one portion */
            take_ahead(ex, ring);
            return;
        }
        if (!tk_is(ex) || (ex->tk.end == ex->consumer_next && ex->tk.why != TP3_CHUNK_OK)) tk_begin(ex);
        const int had = ex->tk.end != ex->consumer_next ? TP3_TK_READY : ex->tk.at;      /* portions made while the window was full; the rest now */
        tp3_chunk *const local = &ex->tk.c[ex->consumer_next % TP3_TK_N];
        const int gone = had > TP3_TK_LINK && ex->cert_ax && local->piece.kind != TP3_PIECE_NONE && ex->cert_ax(ex->cert_ctx, local->piece.iseq, 0) != 0;     /* its limits were read before: is the record still there? */
        while (!gone && ex->tk.end == ex->consumer_next && ex->tk.why == TP3_CHUNK_OK) {
            if (ex->tk.at >= TP3_TK_PARTS0 && ex->tk.at < TP3_TK_CERT) ex->tk.at = TP3_TK_CERT;      /* it computes the parts that are missing, as far as it needs them */
            tk_step(ex, c);
        }
        tp3_chunk_reason why = gone ? TP3_CHUNK_BAD_SEGMENT : ex->tk.end != ex->consumer_next ? TP3_CHUNK_OK : ex->tk.why;
        if (why == TP3_CHUNK_BAD_EPOCH && local->epoch < ex->epoch      /* its checksum was right */
            ) {
            ex->consumer_next++;                    /* old epoch: discard */
            tp3_ring_release_to(ring, ex->consumer_next);
            continue;
        }
        if (ex->gate) {                             /* P3: exact stop ahead: adopt past it only once there, at rest */
            if (exec_at_rest(ex) && ex->x.s == ex->prev_s1) ex->gate = 0;
            else return;
        }
        if (why != TP3_CHUNK_OK) {                  /* §D.2: horizon end, stop adopting, FAULT once it is reached */
            ex->rejects++;
            ex->last_reject = why;
            ex->reject_latched = why;
            ex->rej_iseq = local->piece.iseq; ex->rej_kind = local->piece.kind; ex->rej_nmid = local->piece.nmid;
            ex->rej_seg_end = local->piece.seg_end; ex->rej_s0 = local->s0; ex->rej_s1 = local->s1;
            ex->rej_last_iseq = ex->last_iseq; ex->rej_last_seg_end = ex->last_seg_end;
            ex_inval(ex, TP3_EX_INV_FAULT); ex->fault_pending = 1; ex->fault_why = TP3_FW_CHUNK;
            return;
        }
        if (ex->nlook + local->nreg > TP3_MAX_REGIONS && ex->dir > 0) evict_behind(ex, ex->nlook + local->nreg - TP3_MAX_REGIONS);
        if (ex->nlook + local->nreg > TP3_MAX_REGIONS) return;   /* window full ahead of s (or reversing): next tick */
        if (ex->npc >= TP3_MAX_PIECES && ex->dir > 0) retire_pieces(ex, 1);
        if (ex->npc >= TP3_MAX_PIECES) return;
        const uint32_t wf = head_frame(ex);
        const double wire_s1 = local->s1;
        if (wf != ex->fr) tp3_chunk_lower(local, (double)(ex->fr - wf) * TP3_S_FRAME);     /* checked as it came, kept in the numbers of the motion */
        memcpy(ex->look + ex->nlook, local->reg, (size_t)local->nreg * sizeof local->reg[0]);
        for (int i = 0; i < local->nreg; i++)       /* D1 (B5): band 2, or band 1 again where there is none */
            ex->look2[ex->nlook + i] = local->reg2[i].V > 0.0 ? local->reg2[i] : local->reg[i];
        ex->nlook += local->nreg;
        tp3_xpiece *np = pc_at(ex, ex->npc);
        np->s0 = local->s0;
        np->s1 = local->s1;
        if (local->piece.kind == TP3_PIECE_TAP) {
            np->p = local->piece;    /* piece_link's TAP evaluator also copies the whole piece */
        } else if (local->piece.kind == TP3_PIECE_BLEND) {
            memcpy(&np->p, &local->piece, __builtin_offsetof(tp3_piece, geom));
            memcpy(&np->p.blend, &local->piece.blend, sizeof np->p.blend);
        } else {
            memcpy(&np->p, &local->piece, __builtin_offsetof(tp3_piece, blend));
        }
        /* the rounding of a corner: a blend that opens a new record, with no move end inside it (a curve over short lines starts inside a move) */
        np->corner = local->piece.kind == TP3_PIECE_BLEND && local->piece.nmid == 0 && ex->have_iseq && local->piece.iseq == ex->last_iseq + 1u;
        {   /* the piece before is still here: retire_pieces keeps one */
            const tp3_xpiece *bp = ex->npc > 0 ? pc_at(ex, ex->npc - 1) : 0;
            np->from_rest = !bp || bp->p.stop_end || (bp->p.kind == TP3_PIECE_NONE && bp->from_rest);
        }
        ex->npc++;
        if (local->piece.kind != TP3_PIECE_NONE) {
            ex->have_iseq = 1; ex->last_iseq = local->piece.iseq + (uint64_t)local->piece.nmid;
            ex->last_seg_end = local->piece.seg_end;
            if (local->piece.stop_end == 1) ex->gate = 1;
        }
        ex->sec_closed = local->piece.stop_end == 1;         /* v28: keyed on stop_end alone; 2 stops the motion at s1 and closes nothing */
        ex->prev_s1 = local->s1; ex->wire_s1 = wire_s1; ex->wfr = wf;
        ex->next_seq++;
        ex->consumer_next++;
        tp3_ring_release_to(ring, ex->consumer_next);
        ex->last_reject = TP3_CHUNK_OK;
        if (had == TP3_TK_READY) ex->tk_ready++;
        else if (had > 0) ex->tk_part++;
        else ex->tk_whole++;
    }
}

/* P3 landing: from rest, a rest-to-rest move of exactly gap = s_end - s with jerk +Jl, -Jl, +Jl for tau, 2 tau,
 * tau (distance 2 Jl tau^3, peak speed Jl tau^2, peak acceleration Jl tau). tau is the smallest value that keeps
 * Jl <= J, Jl tau <= A and Jl tau^2 <= V with the smallest limits over [s, s_end]; the end state is set to
 * exactly (s_end, 0, 0). It closes the gap the governor leaves before a horizon end (<= ~1e-4 mm, P2.3c). */
static int start_landing(tp3_exec *ex, double target)
{
    double lo = target < ex->x.s ? target : ex->x.s, hi = target < ex->x.s ? ex->x.s : target;
    double gap = hi - lo, A = 0.0, J = 0.0, V = 0.0;
    int first = 1;
    for (int i = 0; i < ex->nlook; i++) {
        double end = region_end(ex, i);
        if (end <= lo || ex->look[i].s0 >= hi) continue;
        if (first) { A = ex->look[i].A; J = ex->look[i].J; V = ex->look[i].V; first = 0; }
        else {
            if (ex->look[i].A < A) A = ex->look[i].A;
            if (ex->look[i].J < J) J = ex->look[i].J;
            if (ex->look[i].V < V) V = ex->look[i].V;
        }
    }
    if (first || !(gap > 0.0 && A > 0.0 && J > 0.0 && V > 0.0)) return 0;
    double tau = pow(gap / (2.0 * J), 1.0 / 3.0);
    double ta = sqrt(gap / (2.0 * A)), tv = gap / (2.0 * V);
    if (ta > tau) tau = ta;
    if (tv > tau) tau = tv;
    if (!(tau > 0.0 && tp3_isfinite(tau))) return 0;
    double jl = gap / (2.0 * tau * tau * tau);
    ex->land.j[0] = jl; ex->land.j[1] = -jl; ex->land.j[2] = jl;
    ex->land.d[0] = tau; ex->land.d[1] = 2.0 * tau; ex->land.d[2] = tau;
    ex->land_origin = ex->x; ex->land_origin.v = 0.0; ex->land_origin.a = 0.0;
    ex->land_dir = target < ex->x.s ? -1 : 1;       /* P3.7: backwards onto a stop point in a reverse run */
    ex->land_t = 0.0; ex->land_target = target; ex->land_active = 1; ex->landings++;
    return 1;
}

static void continue_landing(tp3_exec *ex)
{
    ex->land_t += ex->T;
    if (ex->land_t >= tp3_profile_duration(&ex->land)) {
        ex->x.s = ex->land_target; ex->x.v = 0.0; ex->x.a = 0.0;
        ex->land_active = 0;
    } else {
        tp3_state o = { 0.0, 0.0, 0.0 }, y = tp3_step(o, &ex->land, ex->land_t);
        ex->x.s = ex->land_origin.s + ex->land_dir * y.s;
        ex->x.v = ex->land_dir * y.v;
        ex->x.a = ex->land_dir * y.a;
    }
}

/* P3: an intake record is complete once s reaches the end of its last piece, or enters a piece of a later
 * record (the blend into the next move belongs to that move) */
static void mark_done(tp3_exec *ex)
{
    uint64_t hold = UINT64_MAX, reach = 0;       /* out_hold, out_reach */
    if (ex->npc == 0) return;                    /* a tick that discards the epoch calls twice: what its last step reached stays */
    for (int i = 0; i < ex->npc; i++) {
        const tp3_xpiece *q = pc_at_c(ex, i);
        if (q->p.kind == TP3_PIECE_NONE) continue;
        uint64_t at = q->p.iseq;                     /* the move at s, if s is in this piece */
        for (int k = 0; k < q->p.nmid && ex->x.s >= q->p.mid_s[k]; k++) at = q->p.iseq + (uint64_t)k + 1;
        if (ex->x.s >= q->s0 && ex->x.s < q->s1 && at > ex->seg_done_next) ex->seg_done_next = at;
        uint64_t last = q->p.iseq + (uint64_t)q->p.nmid;
        if (ex->x.s >= q->s1 && q->p.nmid > 0 && last > ex->seg_done_next) ex->seg_done_next = last;
        if (q->p.seg_end && ex->x.s >= q->s1 && last >= ex->seg_done_next) ex->seg_done_next = last + 1;
        if (q->corner) {                          /* the outputs of the move behind a corner wait for the middle of its rounding, the place nearest to the programmed point */
            if (ex->x.s >= 0.5 * (q->s0 + q->s1)) reach = q->p.iseq + 1u;
            else if (q->p.iseq < hold) hold = q->p.iseq;
        } else if (q->from_rest ? ex->x.s > q->s0 : ex->x.s >= q->s0) {
            reach = at + 1u;                      /* the move at s has been entered; a tool standing on s0 behind a standstill has entered nothing */
        }
    }
    {   /* a move ends at the end of what is here, without a stop: whether a rounding follows is not known yet */
        const tp3_xpiece *z = pc_at_c(ex, ex->npc - 1);
        const uint64_t next = z->p.iseq + (uint64_t)z->p.nmid + 1u;
        if (z->p.kind != TP3_PIECE_NONE && z->p.seg_end && !z->p.stop_end && next < hold) hold = next;
    }
    ex->out_hold = hold;
    ex->out_reach = reach;
}

void tp3_exec_new_epoch(tp3_exec *ex, tp3_ring *ring)
{
    ex_inval(ex, TP3_EX_INV_EPOCH);                    /* v14 R1: the grant is revoked BEFORE the epoch E changes */
    /* flush every published slot: the worker learns the new epoch only from RT status, so all of them
     * belong to the old epoch -- including corrupt ones, which the epoch rule alone cannot discard */
    uint64_t avail = tp3_ring_available(ring, ex->consumer_next);
    ex->consumer_next += avail; ex->flushed += avail;
    tp3_ring_release_to(ring, ex->consumer_next);
    ex->fault_pending = 0; ex->fault_why = TP3_FW_NONE;   /* a still-dead worker re-latches next tick */
    ex->reject_latched = TP3_CHUNK_OK;
    ex->epoch++;
    ex->next_seq = 0;
    ex->nlook = 0;
    ex->gov.brake_active = 0; ex->gov_rev.brake_active = 0; ex->dir = 1;
    ex->gov.ref_valid = 0; ex->gov_rev.ref_valid = 0;
    ex->gov.pend_valid = 0; ex->gov_rev.pend_valid = 0;
    /* C5 (E6-06): every epoch starts its path parameter at 0 again; s only grew before, and the absolute tolerances of the
     * joins and the horizon margin meet its rounding after ~2^24 mm of path in one LinuxCNC session */
    ex->x.s = 0.0;
    ex->prev_s1 = 0.0; ex->wire_s1 = 0.0; ex->wfr = ex->fr = 0u;
    ex->sec_closed = 0; ex->sec_ord = 0;      /* v28: a new program epoch starts in section 0 */
    ex->sec_pend = 0;                         /* a pending section entry does not survive its epoch */
    ex->x.v = 0.0; ex->x.a = 0.0;
    ex->x_ok = ex->x;
    ex->abort_latched = 0;
    tp3_stall_clear(ex);
    ex->st = TP3_IDLE;
    ex->npc = 0; ex->pc_head = 0; ex->gate = 0; ex->have_iseq = 0; ex->land_active = 0;   /* P3 */
}

/* a thread. Where the line of the groove goes over to move q: the middle of the rounding before it, or its start; 0 = the move is not here */
static int line_from(const tp3_exec *ex, uint64_t q, double *m)
{
    const tp3_xpiece *b;
    if (!tp3_exec_move_start(ex, q, m)) return 0;
    b = tp3_exec_piece_at(ex, *m);
    if (b->p.kind == TP3_PIECE_BLEND) *m = 0.5 * (b->s0 + b->s1);
    return 1;
}

/* The line of the groove at s: its turns are (revs - *off), its pitch is *upr, that of move *q. Another pitch counts from the corner between the two moves (the middle of its rounding), or from the start of the move when there is none;
 * both lines meet there, so the groove behind it does not depend on the cycle that sees it (stock: tpCompleteSegment). Move by move, also when one cycle passes several */
static void line_at(const tp3_exec *ex, double s, uint64_t *q, double *off, double *upr)
{
    uint64_t now;
    if (!ex->pitch_of || !tp3_exec_move_at(ex, s, &now)) return;
    if (now < *q || now - *q > TP3_PIECE_MIDS) *q = now;      /* BOUND of the loop; a cycle never passes so many */
    while (*q < now) {
        const double p = ex->pitch_of(ex->cert_ctx, *q + 1u);
        double m = s;
        if (line_from(ex, *q + 1u, &m) && s < m) return;
        if (p > 0.0 && p != *upr) {
            *off += m / *upr - m / p;
            *upr = p;
        }
        ++*q;
    }
}

/* the region at s (0 when there is none) */
static int region_at(const tp3_exec *ex, double s)
{
    int i = 0;
    while (i + 1 < ex->nlook && s >= ex->look[i + 1].s0) i++;
    return i;
}

/* the speed the spindle asks for at s: n turns per second x the pitch upr of move q. The change to another pitch is centred on the place where the two lines meet: a change of speed by dv takes 2 t, so it begins t before that place. The tool is then at most dv t / 6 beside the
 * line, and on it again t behind the place; begun at the place, it would be dv t beside the line and would have to go back to it */
static double line_speed(const tp3_exec *ex, double s, uint64_t q, double upr, double n)
{
    const double p = ex->pitch_of ? ex->pitch_of(ex->cert_ctx, q + 1u) : 0.0, v = n * upr;
    double m;
    if (p > 0.0 && p != upr && ex->nlook > 0 && line_from(ex, q + 1u, &m)) {
        const tp3_region *r = &ex->look[region_at(ex, s)];
        const double dv = fabs(n * (p - upr)), t = dv * r->J >= r->A * r->A ? 0.5 * (dv / r->A + r->A / r->J) : sqrt(dv / r->J);
        if (m - s <= v * t) return n * p;
    }
    return v;
}

/* how many turns the tool is behind the spindle after its start from rest to the speed v, when the start and a stop behind it stay in one region: its way is v t / 2, so it is half of the time behind. -1: they do not (ahead_tick) */
static double ramp_lag(const tp3_exec *ex, double v, double upr)
{
    double t;
    if (!(v > 0.0)) return 0.0;
    if (ex->nlook <= 0) return -1.0;
    const int i = region_at(ex, ex->x.s);
    const tp3_region *r = &ex->look[i];
    t = v * r->J >= r->A * r->A ? v / r->A + r->A / r->J : 2.0 * sqrt(v / r->J);
    return v <= r->V && v * t <= region_end(ex, i) - ex->x.s ? 0.5 * t * v / upr : -1.0;
}

/* 1: the spindle has left the speed for which the start is run ahead; its angle would come from two speeds, so once more from the start. A speed that goes on changing in one direction is a spindle that speeds up or slows down: that
 * has an end and is not counted. A change the other way is, twice at the most: a spindle that never keeps its speed must not hold the tool for ever */
static int ahead_again(tp3_exec *ex, double n)
{
    const double d = n - ex->fore.n;
    if (fabs(d) <= 0.02 * fabs(ex->fore.n)) return 0;
    if (d * ex->fore.dn > 0.0) ex->fore.tries--;
    else if (ex->fore.tries >= 3) return 0;
    ex->fore.dn = d;
    ex->fore.n = n;             /* the new run, one cycle later, is for this speed: a measured speed that jumps to and fro would find the old one again and never come to an end */
    return 1;
}

/* the start of the thread run ahead while the tool still stands: one cycle of it, by the same governor over the same regions (e, e2), n = the speed of the spindle now. It ends where the tool is as fast as the spindle asks and no
 * slower place follows within the next turn: from there on it has to be on the line, and that gives the angle for the start. Where the spindle asks for more than the moves allow, the last place with their speed counts */
static void ahead_tick(tp3_exec *ex, const tp3_env *e, const tp3_env *e2, int more, double n)
{
    tp3_diag d;
    double here = 0.0;
    int slow = 0;
    if (ahead_again(ex, n)) {
        ex->fore.st = 0;
        return;
    }
    const tp3_mode m = tp3_governor_tick2c(&ex->fore.g, &ex->fore.x, n > 0.0 ? line_speed(ex, ex->fore.x.s, ex->fore.q, ex->fore.upr, n) : 0.0, e, e2, more, ex->T, &d, ex->span_on);
    const double s = ex->fore.x.s;
    ex->fore.rev += n * ex->T;
    line_at(ex, s, &ex->fore.q, &ex->fore.off, &ex->fore.upr);
    const double v = line_speed(ex, s, ex->fore.q, ex->fore.upr, n);
    for (int i = 0; i < ex->nlook; i++) {
        if (ex->look[i].s0 <= s) here = ex->look[i].V;
        else if (ex->look[i].s0 < s + ex->fore.upr && ex->look[i].V < v) slow = 1;
    }
    if (v > 0.0 && ex->fore.x.v >= 0.999 * (v < here ? v : here)) {
        ex->fore.at = ex->fore.off + s / ex->fore.upr - ex->fore.rev;
        ex->fore.send = s;
        if (here < v) slow = 1;                     /* a corner that is slower: behind it the tool gets faster and falls back further */
    } else slow = 1;
    if (!slow || m == TP3_NOSTATE || (ex->fore.x.v <= 0.0 && s > ex->x.s)) ex->fore.st = 2;
}

/* 1: fore.at holds for a start from here at the speed n; else 0, and the run ahead begins when it is not under way (ahead_again) */
static int ahead_ready(tp3_exec *ex, double n)
{
    if (ex->fore.st == 2 && ex->fore.from == ex->x.s) {
        if (!ahead_again(ex, n)) return 1;
        ex->fore.st = 0;
    }
    if (ex->fore.st == 1) return 0;
    if (ex->fore.seq != ex->next_seq) {             /* the pieces of the thread are still coming in, one per cycle */
        ex->fore.seq = ex->next_seq;
        return 0;
    }
    memset(&ex->fore.g, 0, sizeof ex->fore.g);
    ex->fore.x = ex->x; ex->fore.rev = 0.0; ex->fore.off = 0.0; ex->fore.upr = ex->sync_upr;
    ex->fore.at = ex->x.s / ex->sync_upr;
    ex->fore.from = ex->fore.send = ex->x.s;
    ex->fore.q = ex->sync_q;
    ex->fore.st = 1; ex->fore.near = 0;
    if (ex->fore.tries++ == 0) {
        ex->fore.dn = 0.0;
        ex->fore.n = n;
    }
    return 0;
}

/* the speed c with which the tool goes back to its line, d beside it, and the way in which it takes c back again */
static double back_speed(double d, double A, double J)
{
    double c = 20.0 * d;
    if (c * c > 0.5 * A * d) c = sqrt(0.5 * A * d);
    if (c * c * c > 0.25 * J * d * d) c = pow(0.25 * J * d * d, 1.0 / 3.0);
    return c;
}

static double back_way(double v, double c, double A, double J)
{
    return c > 0.0 ? (fabs(v) + c) * (2.0 * sqrt(c / J) + c / A) : 0.0;
}

/* the speed a thread asks for in this cycle. The line of the groove is s = (revs - offset) * upr; it goes through the start of the thread at a whole turn of the index, or as far behind it as the start angle says, at any speed. The tool starts from rest at the angle from which it ends on the line */
static double thread_speed(tp3_exec *ex, const tp3_inputs *in)
{
    const double n = in->spindle_speed, revs = in->spindle_revs + n * ex->T;      /* two cycles ahead with the one of the position law, as a tap (TP3_TAP_LEAD): motion's cubic stage gives the joints this point two cycles later, and they shall lie on the line */
    if (ex->sync_phase == 0) {                       /* the index has passed: the count began at it */
        if (!tp3_exec_move_at(ex, ex->x.s, &ex->sync_q)) return 0.0;
        ex->sync_phase = 1; ex->sync_upr = in->upr; ex->offset = in->angle - ex->x.s / in->upr;
        ex->fore.st = ex->fore.tries = ex->fore.near = 0;
    }
    line_at(ex, ex->x.s, &ex->sync_q, &ex->offset, &ex->sync_upr);
    const double upr = ex->sync_upr, v = line_speed(ex, ex->x.s, ex->sync_q, upr, n);
    if (exec_at_rest(ex)) {
        uint64_t q;
        double s;
        if (ex->sync_phase == 2 && tp3_exec_move_at(ex, ex->x.s, &q) && tp3_exec_move_start(ex, q, &s) && s == ex->x.s) {
            ex->sync_phase = 1;                      /* a stop at a corner of the thread: a start again, onto the same line */
            ex->fore.st = ex->fore.tries = ex->fore.near = 0;
        }
        if (ex->sync_phase == 1) {
            const double lag = ramp_lag(ex, v, upr);
            double at = ex->x.s / upr - lag;         /* the count, from offset on, at which the tool has to start */
            if (lag >= 0.0 && ex->fore.tries == 0) ex->fore.send = ex->x.s;      /* once a start is run ahead, it stays with that: the speed of the spindle swings, and the way may lie just at the border */
            else if (ahead_ready(ex, n)) at = ex->fore.at;
            else return 0.0;
            const double late = revs - ex->offset - at, turn = n * ex->T;
            if (!(v > 0.0)) return 0.0;
            if (late < -0.5 * turn) { ex->fore.near = 1; return 0.0; }
            if (ex->fore.near || late <= 1.5 * turn) return v;       /* the angle comes in this cycle, or it came since the last one (an encoder counts in steps) */
            ex->offset += ceil(late);                /* it was over before the tool was ready: the next turn */
            return 0.0;
        }
    }
    if (ex->sync_phase == 1) {
        if (!(v > 0.0 && ex->x.v >= 0.999 * v && ex->x.s >= ex->fore.send)) return v;
        ex->sync_phase = 2;
    }
    /* beside the line by e: a correction c of the speed, as in stock (tpSyncPositionMode: the root of e times the acceleration), but no faster than it can be taken back: a change of speed by c takes 2 sqrt(c / J), or c / A, and e must not fade before that */
    const double e = (revs - ex->offset) * upr - ex->x.s, d = fabs(e);
    int i = region_at(ex, ex->x.s);
    double A = ex->look[i].A, J = ex->look[i].J, c = back_speed(d, A, J), end = ex->x.s + back_way(v, c, A, J);
    while (++i < ex->nlook && ex->look[i].s0 < end) {       /* c is taken back in the regions ahead: a corner has less A and J than the straight before it. BOUND: nlook */
        if (ex->look[i].A >= A && ex->look[i].J >= J) continue;
        if (ex->look[i].A < A) A = ex->look[i].A;
        if (ex->look[i].J < J) J = ex->look[i].J;
        c = back_speed(d, A, J);
        end = ex->x.s + back_way(v, c, A, J);
    }
    ex->sync_err = e;
    if (d > ex->max_track_err) ex->max_track_err = d;
    return e > 0.0 ? v + c : v - c;
}

void tp3_exec_tick(tp3_exec *ex, tp3_ring *ring, const tp3_inputs *in, tp3_trace *out)
{
    ex->last_ok = 0;
    if (in->abort) { ex_inval(ex, TP3_EX_INV_ABORT); ex->abort_latched = 1; }
    {   /* H22: a worker that stops bumping the heartbeat is dead, not slow; armed after the first beat */
        uint64_t hb = ex->hb_src ? atomic_load_explicit(ex->hb_src, memory_order_relaxed) : tp3_ring_heartbeat_read(ring);   /* S0: the counter only */
        if (hb != ex->hb_last) { ex->hb_last = hb; ex->hb_age = 0; ex->hb_seen = 1; }
        else if (ex->hb_seen && ex->hb_timeout > 0) {
            if (ex->hb_age < TP3_U32_MAX) ex->hb_age++;
            if (ex->hb_age > ex->hb_timeout && !ex->fault_pending && ex->st != TP3_FAULT) {
                ex_inval(ex, TP3_EX_INV_FAULT); ex->fault_pending = 1; ex->fault_why = TP3_FW_HEARTBEAT;
            }
        }
    }
    if (!(tp3_isfinite(ex->x.s) && tp3_isfinite(ex->x.v) && tp3_isfinite(ex->x.a))) {
        /* C2 (E6-02): the state was corrupted since the last tick: back to the last finite one, FAULT; the FAULT stop law
         * runs from it this tick (the governor and the landing would only fail closed on it) */
        ex->x = ex->x_ok;
        ex->land_active = 0;
        ex->gov.brake_active = ex->gov_rev.brake_active = 0;
        ex->gov.pend_valid = ex->gov_rev.pend_valid = 0;
        ex->gov.ref_valid = ex->gov_rev.ref_valid = 0;
        if (ex->st != TP3_FAULT) { ex_inval(ex, TP3_EX_INV_FAULT); ex->st = TP3_FAULT; ex->faults++; }
        ex->fault_why = TP3_FW_NONFINITE;
    }
    double s_start = ex->x.s;                        /* C7: for the "stuck" rule at the end of the tick */
    double room0 = 0.0;                              /* room (machine units) to the governor's horizon end at the tick start (0: no governor tick) */
    int rest_start = exec_at_rest(ex);
    const uint32_t ord0 = ex->sec_ord;               /* a rebase in this tick's adoption (one at most: a second one needs prev_s1 == +0.0, which sec_boundary excludes) moves the frame under every tick-local position below */
    if (ex->st != TP3_FAULT && !ex->fault_pending) adopt(ex, ring);
    const double rb_L = ex->sec_ord != ord0 ? ex->rebase_L : 0.0;
    if (rb_L != 0.0) s_start -= rb_L;                /* the "stuck" baseline in the new frame: L - L = +0.0 = the rebased x.s */
    retire_behind(ex);
    retire_pieces(ex, 0);
    /* target: operator/adaptive request, or the §F spindle law */
    double req = in->v_target;
    int pause = in->pause;
    ex->sync_err = 0.0;
    ex->sync_follow = 0;
    int sync_bad = in->sync_mode && !(tp3_isfinite(in->spindle_speed) && tp3_isfinite(in->spindle_revs) &&
                                      tp3_isfinite(in->upr) && in->upr > 0.0);
    if (sync_bad) {                                  /* P2.6 audit: invalid spindle inputs -> stop, counted; never divide */
        ex->sync_input_errors++; req = 0.0;
    } else if (in->sync_mode == 1) {
        req = in->v_target;                          /* the caller has made it of the measured speed, the way per turn, the override and the slider */
    } else if (in->sync_mode == 2) {
        pause = 0;                                   /* stock: pause ignored during position sync */
        req = thread_speed(ex, in);
        if (!(req > 0.0)) req = 0.0;                 /* stock: never backwards */
    } else if (!in->sync_keep) ex->sync_phase = 0;   /* a stop at a corner of a thread ends a section; until the next one starts nothing asks for the spindle, and the line stays (lower_all takes it along) */
    double vt = (ex->abort_latched || pause || ex->stream_hold) ? 0.0 : req;   /* stream_hold (written by tp3mod.c only, 0 with x3_drive = 0) holds the governor at rest while X2 waits to START */
    tp3_mode mode = TP3_GO;
    ex->has_rev_floor = in->has_rev_floor; ex->rev_floor = rb_L != 0.0 ? in->rev_floor - rb_L : in->rev_floor;   /* the caller's floor is in the pre-rebase frame (20 mm - L 100 mm = -80 mm) */
    if (ex->stream_drive) {                          /* a stream-driven tick: the drive's sample is x; neither the landing start nor the governor runs. The block below is NOT re-indented, so that its lines stay byte-equal to the base */
        ex->x = ex->stream_x;
        if (ex->sec_pend) ex->x.s += ex->prev_s1;    /* X3's rest (+0.0) is in the next section's frame, the executor's is not (no authenticated successor yet): L + 0.0 = the bits of prev_s1, the rebase precondition */
    } else {
    if (ex->land_enable && !ex->land_active && ex->nlook > 0 && ex->st != TP3_FAULT &&
        !ex->fault_pending && !ex->abort_latched && exec_at_rest(ex)) {
        int sp;
        if (ex->dir > 0 && vt > 0.0) {               /* onto the horizon end or a stop point ahead. C7 (START gate): with span_on the end e is at most V, so the landing target (and the move, which stays between x.s and e) never passes V */
            double e = tp3_exec_travel_end(ex, 1, &sp), gap = e - ex->x.s;
            int nothing_more = sp || ex->gate || tp3_ring_available(ring, ex->consumer_next) == 0;
            if (gap > 0.0 && gap <= TP3_LAND_MAX && nothing_more) start_landing(ex, e);
        } else if (ex->dir < 0 && vt < 0.0) {        /* P3.7: backwards onto a stop point */
            double e = tp3_exec_travel_end(ex, -1, &sp), gap = ex->x.s - e;
            if (sp && gap > 0.0 && gap <= TP3_LAND_MAX) start_landing(ex, e);
        }
    }
    if (ex->land_active) {                           /* P3: the landing runs to its end (a few ms), pause or not */
        continue_landing(ex);
        mode = TP3_BRAKE;
        ex->last_mode = mode;
    } else if (ex->nlook > 0) {
        tp3_region buf[TP3_MAX_REGIONS];
        tp3_env env = { ex->look, ex->nlook, ex->prev_s1, 0, 0 };
        tp3_diag d;
        int at_rest0 = ex->x.v <= 1e-12 && ex->x.v >= -1e-12 && ex->x.a <= 1e-12 && ex->x.a >= -1e-12;
        if (ex->st != TP3_FAULT) {                   /* direction switches only at rest, never in FAULT */
            if (ex->dir > 0 && vt < 0.0 && at_rest0) { ex->dir = -1; ex->gov_rev.brake_active = 0; ex->gov_rev.pend_valid = 0; }
            else if (ex->dir < 0 && vt > 0.0 && at_rest0) { ex->dir = 1; ex->gov.brake_active = 0; ex->gov.pend_valid = 0; }
        }
        tp3_gov *g = &ex->gov;
        int vbind = 0;                               /* C7: this tick's forward end of travel is V (span_v), not the horizon or a stop point (set by travel_end2; forward only) */
        tp3_state xg = ex->x;
        double vg;
        build_soft(ex, in, ex->dir);
        if (ex->dir > 0) {
            env.s_end = travel_end2(ex, 1, 0, &vbind);   /* P3.7: a stop point inside the path ends travel too. C7 (START gate): and V, with span_on (the governor's env, env2 below and the landing all see this end) */
            ex->travel_end = env.s_end;
            vg = vt > 0.0 ? vt : 0.0;
            double Vhere = ex->look[0].V;
            for (int i = 0; i < ex->nlook; i++) if (ex->x.s >= ex->look[i].s0) Vhere = ex->look[i].V; else break;
            if (vg > Vhere + 1e-9 && in->sync_mode) ex->overrun_ticks++;
        } else {                                     /* mirrored frame over the retained regions */
            build_rev_env(ex, buf, &env);
            g = &ex->gov_rev;
            xg.s = -ex->x.s; xg.v = -ex->x.v; xg.a = -ex->x.a;
            vg = vt < 0.0 ? -vt : 0.0;
        }
        room0 = env.s_end - xg.s;                    /* the same s_end and frame the governor sees (forward or mirrored) */
        env.soft = ex->soft; env.nsoft = ex->nsoft;
        /* D1 (B5): forward, band-2 limits where the planner published them (feed override above 100 % on curves);
         * they are the gentler set, so the fault stop uses them too when present */
        tp3_env env2 = env;
        int band2 = ex->dir > 0 && tp3_exec_band2(ex);
        env2.r = ex->look2;
        const tp3_env *efault = band2 ? &env2 : &env;
        if (ex->st == TP3_FAULT) mode = tp3_governor_fallback_stop(g, &xg, efault, ex->T);
        else {
            unsigned long wr0 = tp3_work.go_refused, wb0 = tp3_work.go_budget_out;
            /* C8 (START gate): forward with span_on, a GO advance is admitted only with its fault stop (efault = env2 where band 2 is published, else env: the governor takes e2 ? e2: e) ending inside V */
            if (in->sync_mode == 2 && !sync_bad && ex->sync_phase == 1 && ex->fore.st == 1 && ex->dir > 0 && at_rest0 && vg == 0.0 && !ex->fault_pending && !ex->abort_latched) {
                ahead_tick(ex, &env, band2 ? &env2 : 0, in->feed_scale > 1.0, in->spindle_speed);      /* the start of the thread, while the tool stands */
                mode = TP3_BRAKE;
                g->brake_active = 0; g->ref_valid = 0; g->pend_valid = 0;
            } else if (ex->stream_hold && ex->dir > 0 && vg == 0.0 && ex->st != TP3_FAULT && !ex->fault_pending && !ex->abort_latched && !ex->land_active
                && tp3_ovr_bits(ex->x.v) == 0u && tp3_ovr_bits(ex->x.a) == 0u && tp3_ovr_bits(ex->x.s) != 0x8000000000000000ull && ex->sync_phase != 2) {
                mode = TP3_BRAKE;                    /* X2 WAIT hold at exact rest: the governor search is not run; x stays bitwise, the hold leaves its memory cold */
                g->brake_active = 0; g->ref_valid = 0; g->pend_valid = 0;
            }
            else if (ex->dir > 0 && vbind && ex->span_on && vg > 0.0 && at_rest0 && env.s_end <= xg.s && ex->T > 0.0
                     && ex->st != TP3_FAULT && !ex->fault_pending && !ex->abort_latched && !ex->land_active && ex->sync_phase != 2) {
                mode = TP3_BRAKE;                    /*  ( Step X;  sec 4.1): V-bound exact-rest skip, the  skip extended to the governed ticks before X2 reaches WAIT.
                                                      * Forward, span_on, V (not the horizon or a stop point) is the end of travel and is at or behind x.s, x at rest (the governor's own at_rest test), a forward target:
                                                      * every candidate of the search fails its exact check at t = 0 (s > s_end - margin), so tp3_governor_tick2c would take its at-rest hold: BRAKE, *x not written,
                                                      * brake_active = ref_valid = pend_valid = 0, only tp3_work counters moved. The same three stores; the span_waits count below still sees (vbind, at_rest0, vg > 0, BRAKE) */
                g->brake_active = 0; g->ref_valid = 0; g->pend_valid = 0;
            }
            else
            mode = tp3_governor_tick2c(g, &xg, vg, &env, band2 ? &env2 : 0, in->feed_scale > 1.0, ex->T, &d, ex->span_on && ex->dir > 0);
            if (ex->span_on) {                       /* K4: the admission's refusals and the budget-outs among them (zero deltas when admit was 0) */
                ex->go_refused += tp3_work.go_refused - wr0;
                ex->go_budget_out += tp3_work.go_budget_out - wb0;
            }
            if (mode == TP3_NOSTATE) {               /* verified continuation lost: FAULT, stop law this tick */
                ex_inval(ex, TP3_EX_INV_FAULT); ex->st = TP3_FAULT; ex->faults++; ex->lost++; ex->fault_why = TP3_FW_NOSTATE;
                mode = tp3_governor_fallback_stop(g, &xg, efault, ex->T);
            }
            /* S3 (T12): locked and the advance went for exactly the spindle law's target (go_commit's record) */
            ex->sync_follow = ex->sync_phase == 2 && ex->dir > 0 && mode == TP3_GO && g->ref_valid && !g->ref_held
                              && g->ref_prev == vg;
        }
        if (!(tp3_isfinite(xg.s) && tp3_isfinite(xg.v) && tp3_isfinite(xg.a))) {
            /* C2 (E6-02): never pass on a non-finite state. Nothing the governor held can be trusted: from this tick's
             * own (finite) start state, one step of the FAULT stop law, which the next ticks continue */
            xg = ex->x;
            if (ex->dir < 0) { xg.s = -xg.s; xg.v = -xg.v; xg.a = -xg.a; }
            g->brake_active = 0; g->pend_valid = 0; g->ref_valid = 0;
            if (ex->st != TP3_FAULT) { ex_inval(ex, TP3_EX_INV_FAULT); ex->st = TP3_FAULT; ex->faults++; }
            ex->fault_why = TP3_FW_NONFINITE;
            mode = tp3_governor_fallback_stop(g, &xg, efault, ex->T);
        }
        if (ex->dir > 0) ex->x = xg;
        else { ex->x.s = -xg.s; ex->x.v = -xg.v; ex->x.a = -xg.a; }
        if (mode == TP3_BRAKE) ex->brake_ticks++;
        if (vbind && !at_rest0 && mode == TP3_BRAKE && ex->st != TP3_FAULT) ex->brake_to_v++;   /* only a tick that BEGAN moving (at_rest0, above, is the state before the governor), so a hold at rest is not counted. C7 / K4: V was the end of travel and the governor braked (a FAULT stop is not counted: ex->st is FAULT after a NOSTATE tick too) */
        if (vbind && at_rest0 && vg > 0.0 && mode == TP3_BRAKE && ex->st != TP3_FAULT) ex->span_waits++;   /* E: at rest with a forward target and V the end of travel: the governor waits at V (no fault, no motion); the pin ex-span-waits */
        if (mode != ex->last_mode) ex->switches++;
        ex->last_mode = mode;
    }
    }                                                /* end of the `else` of `if (ex->stream_drive)` */
    if (!(tp3_isfinite(ex->x.s) && tp3_isfinite(ex->x.v) && tp3_isfinite(ex->x.a))) {
        /* C2: any other way to a non-finite state (the landing): back to the last finite one, FAULT; the FAULT stop
         * law runs from there next tick */
        ex->x = ex->x_ok;
        ex->land_active = 0;
        ex->gov.brake_active = ex->gov_rev.brake_active = 0;
        ex->gov.pend_valid = ex->gov_rev.pend_valid = 0;
        if (ex->st != TP3_FAULT) { ex_inval(ex, TP3_EX_INV_FAULT); ex->st = TP3_FAULT; ex->faults++; }
        ex->fault_why = TP3_FW_NONFINITE;
    }
    ex->x_ok = ex->x;
    int at_rest = ex->stream_drive ? ex->stream_rest : (ex->x.v <= 1e-12 && ex->x.v >= -1e-12 && ex->x.a <= 1e-12 && ex->x.a >= -1e-12);   /* a stream-driven tick rests by X3's flag (1 only in REST / FAULT-with-snap), not by the numeric test */
    if (ex->abort_latched && at_rest) {             /* discard the epoch only at rest */
        /* the axes came to rest in this very cycle: the pieces go below, so the position at x.s is worked out now; the module decides whether it is given out (without it the last step of the stop is missing). Not when
         * the cycle began at rest (nothing is missing, and a join could give another bit pattern), not in a tap (its position comes from the tap) */
        const tp3_xpiece *q = tp3_exec_piece_at(ex, ex->x.s);
        ex->last_ok = !rest_start && q && q->p.kind != TP3_PIECE_NONE && q->p.kind != TP3_PIECE_TAP;
        if (ex->last_ok) tp3_exec_piece_pose(q, ex->x.s, &ex->last, 0);
        mark_done(ex);                               /* the records this last step entered, before the pieces go (tp3_exec_new_epoch clears npc, so the mark_done below sees none); the owner of the queue applies their synced outputs before it forgets them */
        tp3_exec_new_epoch(ex, ring);
    } else if (ex->st != TP3_FAULT) {
        /* C7 (E6-09): "stuck" -- at rest through the tick, motion wanted, no advance and no landing: the governor cannot
         * move. The distance rule alone (within 1e-3 of the horizon end, in machine units) missed a stop further short */
        int stuck = rest_start && at_rest && ex->x.s == s_start && vt != 0.0 && !ex->land_active;
        if (ex->fault_pending && at_rest && (ex->prev_s1 - ex->x.s < 1e-3 || stuck)) { ex_inval(ex, TP3_EX_INV_FAULT); ex->st = TP3_FAULT; ex->faults++; }
        else if (ex->nlook == 0) ex->st = TP3_IDLE;
        else if (ex->abort_latched) ex->st = TP3_STOPPING;
        else if (in->pause || vt == 0.0) ex->st = TP3_HOLDING;
        else if (at_rest && (ex->prev_s1 - ex->x.s < 1e-3 || stuck) && tp3_ring_available(ring, ex->consumer_next) == 0)
            ex->st = TP3_STARVED;   /* waiting for chunks (none published yet: at an exact stop with the next one there it
                                     * is about to go on); the governor stops up to ~1e-4 mm short (it cannot creep further
                                     * and still stop) */
        else ex->st = TP3_RUNNING;
        tp3_stall_count(ex, stuck, room0);           /* after the state chain; counts on the state the tick ends in, never changes ex->st */
    } else tp3_stall_clear(ex);                      /* FAULT */
    mark_done(ex);
    ex->ticks++;
    if (out) { out->x = ex->x; out->st = ex->st; out->mode = mode; out->s_end = ex->prev_s1; out->epoch = ex->epoch; }
}
