/* tp3g_intake.c: M3b W1 pilot: see tp3g_intake.h. nRT only; no allocation, no wait, no I/O except the two row-file functions (called off the planning
 * and publish paths: the check-only writer and the file twin). */
#include <math.h>
#include <string.h>
#include "tp3_ring.h"                   /* P2: the actual tp3_chunk / tp3_region / tp3_piece words and TP3_V_MAX, before tp3g_intake.h */
#include "tp3g_intake.h"
#include "tp3_ovr.h"                    /* the exact helper tp3_ovr_mul  */

static int pos_finite(double x)
{
    return x == x && x - x == 0.0 && x > 0.0;
}

static uint64_t bits_of(double x)
{
    uint64_t u;
    memcpy(&u, &x, sizeof u);
    return u;
}

static const char *const why_text[TP3G_IR_N] = {
    "ok",
    "not a straight line move",
    "synchronized move",
    "term_cond is not EXACT",
    "the chunk does not end the move and the section",
    "not exactly one region",
    "the region carries a band 2",
    "the chunk does not start at +0.0",
    "a move end inside the chunk",
    "the queued feed is not finite and positive",
    "region limits not finite and positive, or the region does not start at the chunk",
    "the chunk is empty or not finite",
    "more than one INTAKE record in the epoch",
    "no limit block is current",
    "the stop period is not 24",
};

const char *tp3g_intake_why(int code)
{
    return code >= 0 && code < TP3G_IR_N ? why_text[code] : "unknown";
}

int tp3g_intake_check(const tp3g_iwords *w, tp3g_icell *cell)
{
    if (!w || !cell) {
        return TP3G_IR_LEN;
    }
    if (!w->is_line) {
        return TP3G_IR_NOTLINE;
    }
    if (w->sync) {
        return TP3G_IR_SYNC;
    }
    if (!w->is_exact) {
        return TP3G_IR_TERM;
    }
    if (!w->seg_end || !w->stop_end) {
        return TP3G_IR_NOTSTOP;
    }
    if (w->nreg != 1) {
        return TP3G_IR_NREG;
    }
    if (w->reg2_V != 0.0 || w->reg2_A != 0.0 || w->reg2_J != 0.0 || w->reg2_s0 != 0.0) {
        return TP3G_IR_BAND2;
    }
    if (bits_of(w->s0) != 0u) {         /* +0.0 as a bit pattern: -0.0 is refused too */
        return TP3G_IR_S0;
    }
    if (w->nmid != 0) {
        return TP3G_IR_MID;
    }
    if (!pos_finite(w->feed)) {
        return TP3G_IR_FEED;
    }
    if (!(w->s1 == w->s1 && w->s1 - w->s1 == 0.0 && w->s1 > w->s0)) {
        return TP3G_IR_LEN;
    }
    if (!pos_finite(w->reg_V) || !pos_finite(w->reg_A) || !pos_finite(w->reg_J) || bits_of(w->reg_s0) != bits_of(w->s0)) {
        return TP3G_IR_LIMITS;
    }
    if (w->nintake != 1u) {
        return TP3G_IR_MULTI;
    }
    if (w->cfg_id == 0u) {
        return TP3G_IR_NOCFG;
    }
    if (w->period != 24) {
        return TP3G_IR_PERIOD;
    }
    cell->row.s0 = w->s0;
    cell->row.s1 = w->s1;
    cell->row.V = w->reg_V;
    cell->row.A = w->reg_A;
    cell->row.J = w->reg_J;
    cell->feed = tp3_ovr_mul(w->feed, 1.0);     /* 100 % override: RD(v * 1.0) = v exactly; the helper is the one place feed x override is formed */
    cell->cfg_id = w->cfg_id;
    cell->epoch = w->epoch;
    cell->iseq = w->iseq;
    cell->cseq = w->cseq;
    cell->w[0] = bits_of(w->s0);
    cell->w[1] = bits_of(w->s1);
    cell->w[2] = bits_of(w->reg_V);
    cell->w[3] = bits_of(w->reg_A);
    cell->w[4] = bits_of(w->reg_J);
    return TP3G_IR_OK;
}

void tp3g_intake_secin(const tp3g_icell *cell, tp3g_row *rows, tp3g_k7row *tab, tp3g_secin *in)
{
    rows[0] = cell->row;
    tab[0].s0 = cell->row.s0;
    tab[0].s1 = cell->row.s1;
    tab[0].V = cell->row.V;
    tab[0].A = cell->row.A;
    tab[0].J = cell->row.J;
    memset(in, 0, sizeof(*in));
    in->rows = rows;
    in->n = 1;
    in->m = 1e-7;                       /* t_win.c mkin: every field as the native case of record, except feed */
    in->feed = cell->feed;              /* the queued feed ( PD-3), not TP3G_FEED 300.0 */
    in->hmax = TP3G_INTAKE_HMAX;    /* s of stop duration; offline headroom, see tp3g_intake.h */
    in->budget = TP3G_INTAKE_BUDGET;  /* 1 ms ticks per walk; see tp3g_intake.h */
    in->maxsteps = TP3G_S7_UNBOUNDED;
    in->use_latch = 1;
    in->smooth = 1;
    in->period = 24;
    in->composed = 1;
}

int tp3g_intake_write_row(FILE *f, const tp3g_icell *cell)
{
    if (!f || fprintf(f, "s0\ts1\tV\tA\tJ\n%a\t%a\t%a\t%a\t%a\nfeed\t%a\n", cell->row.s0, cell->row.s1, cell->row.V, cell->row.A, cell->row.J, cell->feed) < 0) {
        return -1;
    }
    return 0;
}


static int sb_finite(double x)
{
    return x == x && x - x == 0.0;
}

int tp3g_sec_rows(const double *s0, const double *s1, const double *V, const double *A, const double *J, const double *F, int n,
        double origin, double s_end, tp3g_row *rows, double *rowF, int cap, int *nout)
{
    double L;
    int k, kept = 0;
    if (!s0 || !s1 || !V || !A || !J || !rows || !nout || (F && !rowF) || cap < 1) {
        return TP3G_SB_ARG;
    }
    if (n < 1) {
        return TP3G_SB_EMPTY;
    }
    if (n > TP3G_SEC_ROWS) {
        return TP3G_SB_FULL;
    }
    if (!sb_finite(origin) || !sb_finite(s_end) || !(s_end > origin)) {
        return TP3G_SB_ORDER;
    }
    L = s_end - origin;                 /* kept only as the order guard above implies L > 0; rows are absolute */
    (void)L;
    for (k = 0; k < n; k++) {           /* pass 1: validate and count; nothing written */
        double a0, a1;
        if (!sb_finite(s0[k]) || !sb_finite(s1[k]) || !sb_finite(V[k]) || !sb_finite(A[k]) || !sb_finite(J[k]) || (F && !sb_finite(F[k]))
                || (k > 0 && s0[k] < s0[k - 1])) {
            return TP3G_SB_ORDER;
        }
        a0 = fmax(s0[k], origin);       /* absolute words, clipped to [origin, s_end]; at origin +0.0 bit-identical to the old relative rule (s - 0.0 == s, L == s_end) */
        a1 = fmin(s1[k], s_end);
        kept += a1 > a0;
    }
    if (kept == 0) {
        return TP3G_SB_EMPTY;
    }
    if (kept > cap) {
        return TP3G_SB_FULL;
    }
    kept = 0;
    for (k = 0; k < n; k++) {           /* pass 2: the same rule, written */
        double a0 = fmax(s0[k], origin);        /* as pass 1 */
        double a1 = fmin(s1[k], s_end);
        if (!(a1 > a0)) {
            continue;                   /* zero width (or clipped away): dropped, as k4gen section_rows */
        }
        rows[kept].s0 = a0;
        rows[kept].s1 = a1;
        rows[kept].V = V[k];
        rows[kept].A = A[k];
        rows[kept].J = J[k];
        if (F) {
            rowF[kept] = F[k];
        }
        kept++;
    }
    *nout = kept;
    return TP3G_SB_OK;
}

void tp3g_secacc_next_frame(tp3g_secacc *a)
{
    int k;
    for (k = a->n > TP3G_SEC_ROWS ? a->n - TP3G_SEC_ROWS : 0; k < a->n; k++) {     /* the ring: every row that is kept */
        const unsigned q = (unsigned)k & (TP3G_SEC_ROWS - 1u);
        a->s0[q] -= TP3_S_FRAME;
        a->s1[q] -= TP3_S_FRAME;
    }
    a->s_end -= TP3_S_FRAME;
}

int tp3g_secacc_init(tp3g_secacc *a, const tp3g_sec_rest_authority *rest)
{
    int ok;
    if (!a) {
        return TP3G_SB_ARG;
    }
    a->n = 0;
    a->floor = 0;
    a->started = 0; a->own = 0;
    a->closed = 0;
    a->err = TP3G_SB_OK;
    a->why = 0;
    a->seq_first = a->seq_last = 0u;
    a->iseq_last = 0u;
    a->seg_end_last = 0;
    a->origin = a->s_end = 0.0;         /* the staged arrays are read only below n: not cleared (bounded init) */
    /* F1: the authority must be explicit and well formed; it is never inferred from a chunk */
    ok = rest && sb_finite(rest->s) && fabs(rest->s) <= TP3_S_MAX
            && ((rest->kind == TP3G_REST_EPOCH_START && rest->seq == 0u)
                || (rest->kind == TP3G_REST_AFTER_CLOSE && rest->seq != UINT64_MAX && rest->s == 0.0 && !__builtin_signbit(rest->s)));   /* v28 */
    a->epoch = ok ? rest->epoch : 0u;
    a->seq_next = ok ? (rest->kind == TP3G_REST_EPOCH_START ? 0u : rest->seq + 1u) : 0u;
    a->rest_s = ok ? rest->s : 0.0;
    if (!ok) {
        a->err = TP3G_SB_REST;          /* sticky until the next init */
    }
    return a->err;
}

/* X-2b2: the compile-time mutant of the standalone control (ctl_intake_arc_blend.c, -DTP3_MUTANT_INTAKE_OLD_GATE): it puts back the
 * gate (an ARC is KIND, a set band 2 word on any kind is BAND2) so the control can show that its cases have teeth. Never defined in a product build. */
#define SB_OLD_GATE 0

/* X-2b2: words of an arc primitive: finite and inside the |x| <= TP3_S_MAX bound of tp3_piece_validate (all_finite in tp3_ring.c) */
static int sb_words_ok(const double *x, int n)
{
    int k;
    for (k = 0; k < n; k++) {
        if (!sb_finite(x[k]) || !(fabs(x[k]) <= TP3_S_MAX)) {
            return 0;
        }
    }
    return 1;
}

/* X-2b2: the cheap invariants of an ARC piece, as tp3_piece_validate (tp3_ring.c) states them for the same words, no formula and no libm:
 * geom.type TPN_ARC, every word finite, L > 0, radius > 0, angle > 0, and (ARCS-G5-MATH-AND-DESIGN 4.2, real CAM spirals) radius + spiral > 0.
 * There is NO spiral == 0 test and no TP3_ARC_SNAP test ( #2): a spiral of 1e-5 .. 5e-3 mm is a true arc, certified by the checker.
 * The piece lies in its arc: u0 >= 0 and u0 + len <= L with RT's own allowance (1e-12 relative, 1e-12 absolute, 4 eps |s1|), which is tighter
 * than TP3_GEOM_EPS 1e-9, so the builder never takes a piece RT's tp3_piece_validate would refuse. The formula end against p1 (needs tpn_geom.o)
 * stays with tp3_piece_validate and the checker: the live builder calls this core only through tp3g_secacc_add_valid. 1 = ok. */
static int sb_arc_ok(const tp3_chunk *c)
{
    const tp3_piece *q = &c->piece;
    const tpn_geom *g = &q->geom;
    const PmCartesian *cv[4];
    double xyz[3];
    double len = c->s1 - c->s0;
    double ulp_s = 4.0 * DBL_EPSILON * fabs(c->s1);
    int k;
    cv[0] = &g->center;
    cv[1] = &g->rTan;
    cv[2] = &g->rPerp;
    cv[3] = &g->rHelix;
    if (g->type != TPN_ARC) {
        return 0;
    }
    if (!sb_words_ok(g->p0.v, TPN_NAX) || !sb_words_ok(g->p1.v, TPN_NAX) || !sb_words_ok(g->g.v, TPN_NAX)) {
        return 0;
    }
    for (k = 0; k < 4; k++) {
        xyz[0] = cv[k]->x;
        xyz[1] = cv[k]->y;
        xyz[2] = cv[k]->z;
        if (!sb_words_ok(xyz, 3)) {
            return 0;
        }
    }
    if (!sb_words_ok(&g->radius, 1) || !sb_words_ok(&g->spiral, 1) || !sb_words_ok(&g->angle, 1) || !sb_words_ok(&g->L, 1)) {
        return 0;
    }
    if (!(g->radius > 0.0 && g->radius + g->spiral > 0.0 && g->angle > 0.0 && g->L > 0.0)) {
        return 0;
    }
    if (!sb_finite(q->u0) || !(q->u0 >= 0.0) || !sb_finite(len) || !(q->u0 + len <= g->L * (1.0 + 1e-12) + 1e-12 + ulp_s)) {
        return 0;
    }
    return 1;
}

/* X-2b2 ( #1): the band 2 of a BLEND or ARC piece. Band 2 is the planner's second limit set for speeds above band 1 (feed override above
 * 100 %): set_band2 (tp3planner.c) publishes it only as a faster, gentler partner, and tp3_chunk_validate (tp3_ring.c) and the checker
 * (tp3chk.c, CG_FMT) refuse anything else. The same rule here, so a caller that skips the actual validators cannot slip a band 2 through:
 * for each of the nreg regions the four words are all zero (none) or s0 equal to the region's s0 bit for bit, V in [V1, TP3_V_MAX],
 * A in [TP3_A_MIN, A1], J in [TP3_J_MIN, J1]; the slots at and above nreg are all zero. NaN fails every comparison. 1 = ok. */
static int sb_band2_ok(const tp3_chunk *c)
{
    int k;
    for (k = 0; k < TP3_CHUNK_REGIONS; k++) {
        const tp3_region *b = &c->reg2[k];
        const tp3_region *r = &c->reg[k];
        int none = b->s0 == 0.0 && b->V == 0.0 && b->A == 0.0 && b->J == 0.0;
        if (none) {
            continue;
        }
        if (k >= c->nreg) {
            return 0;
        }
        if (!(sb_finite(b->s0) && !memcmp(&b->s0, &r->s0, sizeof b->s0) && sb_finite(b->V) && b->V >= r->V && b->V <= TP3_V_MAX
                && sb_finite(b->A) && b->A >= TP3_A_MIN && b->A <= r->A && sb_finite(b->J) && b->J >= TP3_J_MIN && b->J <= r->J)) {
            return 0;
        }
    }
    return 1;
}

static int sb_check(const tp3g_secacc *a, const tp3_chunk *c)
{
    static const double pz = 0.0;       /* L5a: a whole blend starts at u0 +0.0 bit for bit (-0.0 refused) */
    int k;
    if (a->closed) {
        return TP3G_SB_CLOSED;
    }
    if (c->epoch != a->epoch) {
        return TP3G_SB_EPOCH;
    }
    if (a->started) {
        if (a->seq_last == UINT64_MAX || c->seq != a->seq_last + 1u) {
            return TP3G_SB_SEQ;
        }
    } else if (c->seq != a->seq_next) {
        return TP3G_SB_REST;            /* F1: the first chunk is not the one the rest authority names */
    }
    if (c->piece.kind != TP3_PIECE_LINE
            && !(c->piece.kind == TP3_PIECE_ARC && !SB_OLD_GATE && sb_arc_ok(c)) && !(c->piece.kind == TP3_PIECE_TAP && tp3_piece_own(&c->piece) && !a->started && c->piece.stop_end == 1 && c->piece.seg_end == 1 && c->piece.nmid == 0)
            && !(c->piece.kind == TP3_PIECE_BLEND && a->started && c->piece.stop_end == 0       /* moves may end inside it, a run of short lines (checked below, F8) */
                 && c->piece.seg_end == 0 && !memcmp(&c->piece.u0, &pz, sizeof pz))) {
        return TP3G_SB_KIND;            /* L5a: a whole BLEND as the planner emits it, never the section's first chunk; X-2b2: an ARC
                                         * (circle, helix, true spiral) whose words pass sb_arc_ok, anywhere a LINE may be; TAP, REFUSED, NONE, unknown: KIND */
    }
    if (tp3_piece_own(&c->piece) ? a->started && !a->own : c->piece.sync || (a->started && a->own)) {
        return TP3G_SB_SYNC;            /* a thread is a section of its own; every other synchronized piece as before */
    }
    if (!(c->piece.stop_end >= 0 && c->piece.stop_end <= 2) || !(c->piece.seg_end == 0 || c->piece.seg_end == 1)) {
        return TP3G_SB_FLAG;            /* F4: as tp3_piece_validate */
    }
    if (SB_OLD_GATE || c->piece.kind == TP3_PIECE_LINE || c->piece.kind == TP3_PIECE_TAP) {
        for (k = 0; k < TP3_CHUNK_REGIONS; k++) {     /* a LINE: every band 2 slot, used or not: any set word is an unsupported band 2 (a line's bounds do not depend on speed) */
            if (c->reg2[k].s0 != 0.0 || c->reg2[k].V != 0.0 || c->reg2[k].A != 0.0 || c->reg2[k].J != 0.0) {
                return TP3G_SB_BAND2;
            }
        }
    }                                   /* X-2b2 ( #1): a BLEND / ARC band 2 is not refused for being set: it is validated below (sb_band2_ok) and folded into the row */
    if (((c->piece.kind == TP3_PIECE_LINE || c->piece.kind == TP3_PIECE_TAP) && c->nreg != 1)
            || ((c->piece.kind == TP3_PIECE_BLEND || c->piece.kind == TP3_PIECE_ARC) && (c->nreg < 1 || c->nreg > TP3_CHUNK_REGIONS))) {
        return TP3G_SB_NREG;            /* F2: emit makes nreg = 1 for every LINE piece; L5a: a BLEND has parts.n regions, 1 .. 8; X-2b2: an ARC the same, none dropped */
    }
    if (!sb_finite(c->s0) || !sb_finite(c->s1) || !(fabs(c->s0) <= TP3_S_MAX && fabs(c->s1) <= TP3_S_MAX) || !(c->s1 > c->s0)) {
        return TP3G_SB_CHUNK;           /* F3: |s| bound as tp3_chunk_validate */
    }
    if (a->started) {
        if (memcmp(&c->s0, &a->s_end, sizeof c->s0)) {
            return TP3G_SB_GAP;         /* bit-exact contiguity (no -0.0 / +0.0 alias either) */
        }
    } else if (memcmp(&c->s0, &a->rest_s, sizeof c->s0)) {
        return TP3G_SB_REST;            /* F1: the first chunk does not start at the rest s, bit for bit */
    }
    if (memcmp(&c->reg[0].s0, &c->s0, sizeof c->s0)) {
        return TP3G_SB_REGION;
    }
    for (k = 0; k < c->nreg; k++) {
        const tp3_region *r = &c->reg[k];
        if (!sb_finite(r->s0) || !(r->s0 < c->s1) || (k > 0 && !(r->s0 > c->reg[k - 1].s0))) {
            return TP3G_SB_REGION;
        }
        if (!pos_finite(r->V) || !pos_finite(r->A) || !pos_finite(r->J) || r->V > TP3_V_MAX
                || r->A < TP3_A_MIN || r->A > TP3_A_MAX || r->J < TP3_J_MIN || r->J > TP3_J_MAX) {
            return TP3G_SB_LIMITS;      /* F3: the A / J bounds of tp3_chunk_validate, the checker and the planner */
        }
    }
    if (c->piece.kind != TP3_PIECE_LINE && c->piece.kind != TP3_PIECE_TAP && !sb_band2_ok(c)) {
        return TP3G_SB_BAND2;           /* X-2b2: after the band 1 limits are proved, so the partner test compares against valid words */
    }
    if (!pos_finite(c->piece.feed) || c->piece.feed > TP3_V_MAX) {
        return TP3G_SB_FEED;
    }
    if (c->piece.nmid < 0 || c->piece.nmid > TP3_PIECE_MIDS) {
        return TP3G_SB_MID;
    }
    for (k = 0; k < c->piece.nmid; k++) {         /* F8: move ends of a merged collinear run: inside the piece, increasing (tp3_piece_validate) */
        double lo = k == 0 ? c->s0 : c->piece.mid_s[k - 1];
        if (!sb_finite(c->piece.mid_s[k]) || !(c->piece.mid_s[k] > lo) || !(c->piece.mid_s[k] < c->s1)) {
            return TP3G_SB_MID;
        }
    }
    if (c->piece.iseq > UINT64_MAX - (uint64_t)c->piece.nmid
            || (a->started && (a->seg_end_last ? (a->iseq_last == UINT64_MAX || c->piece.iseq != a->iseq_last + 1u)
                                               : (c->piece.iseq != a->iseq_last
                                                  && !(a->iseq_last != UINT64_MAX && c->piece.iseq == a->iseq_last + 1u
                                                       && c->piece.kind == TP3_PIECE_BLEND))))) {
        return TP3G_SB_ISEQ;            /* F8: RT piece_link's rule (tp3chk.c:1356): the same move, the next one after a seg_end, or a
                                         * BLEND that opens the next move (L5a) */
    }
    if (c->piece.stop_end && !c->piece.seg_end) {
        return TP3G_SB_MIXED;
    }
    if (a->n + c->nreg - a->floor > TP3G_SEC_ROWS) {
        return TP3G_SB_FULL;
    }
    return TP3G_SB_OK;
}

int tp3g_secacc_add(tp3g_secacc *a, const tp3_chunk *c)
{
    int k, rc;
    if (!a) {
        return TP3G_SB_ARG;
    }
    if (a->err != TP3G_SB_OK) {
        return a->err;
    }
    rc = c ? sb_check(a, c) : TP3G_SB_ARG;
    if (rc != TP3G_SB_OK) {
        a->err = rc;                    /* sticky: the section is lost, never repaired */
        return rc;
    }
    for (k = 0; k < c->nreg; k++) {     /* one row per actual region; its s1 is the next region's s0, or the chunk's s1 */
        const tp3_region *b = &c->reg2[k];
        int has2 = c->piece.kind != TP3_PIECE_LINE && c->piece.kind != TP3_PIECE_TAP && b->V > 0.0;     /* sb_check: a LINE has none; a BLEND / ARC band 2 is a validated faster, gentler partner */
        const unsigned q = (unsigned)a->n & (TP3G_SEC_ROWS - 1u);      /* ring slot */
        a->s0[q] = c->reg[k].s0;
        a->s1[q] = k + 1 < c->nreg ? c->reg[k + 1].s0 : c->s1;
        /* X-2b2 ( #1): the row never exceeds the tighter of the two bands, so it is sound at every feed override up to the highest one the
         * band 2 serves. Band 2 is V2 >= V, A2 <= A, J2 <= J (sb_band2_ok), so fmin is V (band 1's speed cap), A2, J2: the same words the planner's
         * remember (tp3planner.c) keeps for the stop distance. With no band 2 (the normal case) the row is reg[k] bit for bit. */
        a->V[q] = has2 ? fmin(c->reg[k].V, b->V) : c->reg[k].V;
        a->A[q] = has2 ? fmin(c->reg[k].A, b->A) : c->reg[k].A;
        a->J[q] = has2 ? fmin(c->reg[k].J, b->J) : c->reg[k].J;
        a->F[q] = c->piece.feed;     /* the chunk's own feed is the authority (blend fmin), not the INTAKE record's */
        a->n++;
    }
    if (!a->started) {
        a->started = 1;
        a->origin = c->s0; a->own = tp3_piece_own(&c->piece);             /* the section origin: the first chunk's s0, exact */
        a->seq_first = c->seq;
    }
    a->seq_last = c->seq;
    a->iseq_last = c->piece.iseq + (uint64_t)c->piece.nmid;     /* F8: no wrap (checked in sb_check) */
    a->seg_end_last = c->piece.seg_end;
    a->s_end = c->s1;
    a->closed = c->piece.stop_end == 1;       /* 2 = a planned stop inside the job: the section goes on */
    return TP3G_SB_OK;
}

int tp3g_secacc_finish(const tp3g_secacc *a, tp3g_row *rows, double *rowF, int cap, int *nout, int *ndrop)
{
    int rc, k = 0;
    if (!a || !rows || !rowF || !nout || cap < 1) {
        return TP3G_SB_ARG;
    }
    if (a->err != TP3G_SB_OK) {
        return a->err;
    }
    if (!a->closed) {
        return TP3G_SB_OPEN;
    }
    if (a->n > TP3G_SEC_ROWS) {
        return TP3G_SB_FULL;            /* the whole-section copy exists only while the ring never wrapped */
    }
    rc = tp3g_sec_rows(a->s0, a->s1, a->V, a->A, a->J, a->F, a->n, a->origin, a->s_end, rows, rowF, cap, &k);
    if (rc == TP3G_SB_OK) {
        *nout = k;
        if (ndrop) {
            *ndrop = a->n - k;          /* F5: regions dropped as zero section-relative width, reported */
        }
    }
    return rc;
}
