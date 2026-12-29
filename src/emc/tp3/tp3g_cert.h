/* tp3g_cert.h (v28 Build 2, predicates P44 + P46): the producer's non-RT fences that ask the CHECKER'S OWN certificate before a chunk or a cell table is published.
 * ONE JUDGE: every number here comes from tp3chk_eval.h (chk_cert_line / chk_cert_arc / chk_cert_blend_fail -> chk_blend_axis_ok, chk_arc_bounds_w, chk_ovl_ok, chk_win_w, chk_win_meets, chk_min2,
 * chk_axis, chk_sigma_slack), the very functions tp3chk.c calls (cert_one, cert_arcb, ovl_ok, chk_arc_bounds, the window loops); nothing of the arithmetic is written again here. The traversal is the
 * producer's own, on the producer's own data (the chunk words about to be published, the section's rows = the cells): it holds no copy of the checker's retained rings.
 *   P46 (chunk arrival)  tp3g_cert_regions: the regions of a chunk, band 1 and the present second band, against the chunk's own geometry (line, arc, blend). Called by tp3planner.c flush_outbox before
 *                        the slot is claimed: a chunk that fails is never published.
 *   P44 (cell arrival)   tp3g_cert_pair: every cell of a staged table against every chunk it overlaps (chk_ovl_ok), and the table-start, internal (componentwise min(V, A, J) of the two cells of the
 *                        edge) and table-end windows against every chunk that meets them. Called by tp3g_secwire.c when a section closes, before the section is offered (admitted).
 * The checker's own exclusions stay the checker's: a chunk that ended in an exact stop at or below the table start is skipped as FIX-C does; the retained-ring coverage, the configuration and the wait for
 * uncovered chunks are the checker's and are not repeated. A refusal is the fail-closed way: nothing is published, nothing is clamped, no limit is derated. Receipts are kept apart: regions, second bands,
 * cell pairs, window start / internal / end. -DTP3_MUTANT_P44P46_OFF (control builds only, never a product build) removes the two call sites (tp3planner.c, tp3g_secwire.c). Header only, static inline, no state
 * except the caller's receipt struct, no allocation, no I/O, no wait. User space only: never included by an RT object (tp3mod.so stays byte for byte). */
#ifndef TP3G_CERT_H
#define TP3G_CERT_H
#include <stdint.h>
#include "tp3_ring.h"
#include "tp3chk_eval.h"

#define TP3G_CERT_LIMW 28               /* the limit block: v[9], a[9], j[9], cycle_time (tp3_seg.h TP3_LIMW) */

/* A validated copy of the limit block for one configuration. A zero ID marks an unavailable copy. */
typedef struct {
    uint64_t cfg_id;
    double lim[TP3G_CERT_LIMW];
} tp3g_cert_limits;

enum {
    TP3G_CERT_OK = 0,
    TP3G_CERT_REGION,                   /* P46: a band 1 region tuple over the chunk's own geometry */
    TP3G_CERT_BAND2,                    /* P46: a present second band (reg2) over the chunk's own geometry */
    TP3G_CERT_CELL,                     /* P44: a cell over the chunk it overlaps (chk_ovl_ok) */
    TP3G_CERT_WIN_START,                /* P44 / P46 covered: the table start window at the first cell's own limits */
    TP3G_CERT_WIN_INT,                  /* the internal edge window at min(V, A, J) of the two cells of the edge */
    TP3G_CERT_WIN_END,                  /* the table end window at the last cell's own limits */
    TP3G_CERT_ROOM,                     /* more chunks meet one unchecked edge than the open certifier retains */
    TP3G_CERT_N
};

/* what a refusal names: the code, the chunk's seq, the cell (CELL) or the edge (WIN_*, -1 = the table start) and the region (REGION / BAND2), the first failing axis, the compared tuple */
typedef struct { int code; uint64_t seq; int cell, edge, region, axis; double V, A, J, lo, hi; } tp3g_cert_why;

/* receipts: the checks made and the refusals, apart per predicate (P46: regions, bands2; P44: cells, win_*) */
typedef struct {
    uint64_t chunks, regions, bands2, sections, cell_pairs, win_start, win_int, win_end, skip_stop_start, skip_nolim, skip_over;
    uint64_t refused[TP3G_CERT_N];
} tp3g_cert_rcpt;

/* one chunk's certificate record: its kind and span, the stop flag (FIX-C) and what the demand needs (a line's rates, an arc's G / G1 / G2, a blend's polynomial) */
typedef struct {
    int kind, ptype, stop_end;
    uint64_t seq;
    double s0, s1;
    union { double g[CHK_BAX]; struct { double G[CHK_BAX], G1[CHK_BAX], G2[CHK_BAX]; } a; chk_poly b; } u;
} tp3g_cert_chunk;

_Static_assert(CHK_BAX == TPN_NAX, "the checker's axis count is the planner's");

/* the chunk's record. 0 = a line, an arc or a blend; -1 = any other kind (not certified here: the checker refuses it by kind) */
static inline int tp3g_cert_chunk_of(const tp3_chunk *c, int ptype, tp3g_cert_chunk *k)
{
    const tp3_piece *q = &c->piece;
    int i, a;
    k->kind = (int)q->kind;
    k->ptype = ptype;
    k->stop_end = q->stop_end != 0;
    k->seq = c->seq;
    k->s0 = c->s0;
    k->s1 = c->s1;
    if (q->kind == TP3_PIECE_LINE || q->kind == TP3_PIECE_TAP) {
        for (i = 0; i < CHK_BAX; i++) k->u.g[i] = q->geom.g.v[i];
    } else if (q->kind == TP3_PIECE_ARC) {
        const tpn_geom *g = &q->geom;
        const double rt[3] = { g->rTan.x, g->rTan.y, g->rTan.z }, rq[3] = { g->rPerp.x, g->rPerp.y, g->rPerp.z }, rh[3] = { g->rHelix.x, g->rHelix.y, g->rHelix.z };
        chk_arc_bounds_w(rt, rq, rh, g->radius, g->spiral, g->angle, g->L, g->g.v, k->u.a.G, k->u.a.G1, k->u.a.G2);
    } else if (q->kind == TP3_PIECE_BLEND) {
        for (i = 0; i < TP3_BLEND_ROWS; i++) for (a = 0; a < CHK_BAX; a++) k->u.b.c[i][a] = q->blend.c[i][a];   /* all eight rows */
        k->u.b.H = q->blend.H; k->u.b.deg = q->bdeg;
    } else {
        return -1;
    }
    return 0;
}

/* the per-axis limits of the move, the checker's rule (chk_axis with the block's cycle time T = lim[27]) */
static inline void tp3g_cert_axes(const double *lim, int ptype, double *av, double *aa, double *aj)
{
    int a;
    for (a = 0; a < CHK_BAX; a++) chk_axis(lim[a], lim[CHK_BAX + a], lim[2 * CHK_BAX + a], ptype, lim[3 * CHK_BAX], &av[a], &aa[a], &aj[a]);
}

/* the tuple (V, A, J) over the chunk's geometry; a blend only over [lo, hi] (absolute s), widened by the checker's own slack as cell_cert / do_chunk do. 1 = holds; *axis = the first failing axis of a blend, else -1 */
static inline int tp3g_cert_geo(const tp3g_cert_chunk *k, double lo, double hi, double V, double A, double J, const double *av, const double *aa, const double *aj, int *axis)
{
    *axis = -1;
    if (k->kind == TP3_PIECE_BLEND) {
        double sl = chk_sigma_slack(k->s0, k->s1);
        *axis = chk_cert_blend_fail(&k->u.b, lo - k->s0 - sl, hi - k->s0 + sl, V, A, J, av, aa, aj, CHK_E6_TOL);
        return *axis < 0;
    }
    if (k->kind == TP3_PIECE_ARC) return chk_cert_arc(V, A, J, k->u.a.G, k->u.a.G1, k->u.a.G2, av, aa, aj, CHK_E6_TOL);
    return chk_cert_line(V, A, J, k->u.g, av, aa, aj, CHK_E6_TOL);
}

static inline int tp3g_cert_fail(tp3g_cert_why *w, tp3g_cert_rcpt *rc, int code, uint64_t seq, int cell, int edge, int region, int axis, double V, double A, double J, double lo, double hi)
{
    if (rc) rc->refused[code]++;
    if (w) { w->code = code; w->seq = seq; w->cell = cell; w->edge = edge; w->region = region; w->axis = axis; w->V = V; w->A = A; w->J = J; w->lo = lo; w->hi = hi; }
    return code;
}

/* P46: the regions of the chunk, both bands, over its own geometry (tp3chk.c do_chunk: the regions block, a blend at sigma = [region s0, next region s0 or s1], widened by the slack). TP3G_CERT_OK or the first refusal */
static inline int tp3g_cert_regions(const tp3_chunk *c, const tp3g_cert_chunk *k, const double *av, const double *aa, const double *aj, tp3g_cert_why *w, tp3g_cert_rcpt *rc)
{
    int i, ax;
    if (rc) rc->chunks++;
    for (i = 0; i < c->nreg; i++) {
        const double lo = c->reg[i].s0, hi = i + 1 < c->nreg ? c->reg[i + 1].s0 : c->s1;
        if (rc) rc->regions++;
        if (!tp3g_cert_geo(k, lo, hi, c->reg[i].V, c->reg[i].A, c->reg[i].J, av, aa, aj, &ax))
            return tp3g_cert_fail(w, rc, TP3G_CERT_REGION, c->seq, -1, -2, i, ax, c->reg[i].V, c->reg[i].A, c->reg[i].J, lo, hi);
        if (c->reg2[i].V > 0.0) {
            if (rc) rc->bands2++;
            if (!tp3g_cert_geo(k, lo, hi, c->reg2[i].V, c->reg2[i].A, c->reg2[i].J, av, aa, aj, &ax))
                return tp3g_cert_fail(w, rc, TP3G_CERT_BAND2, c->seq, -1, -2, i, ax, c->reg2[i].V, c->reg2[i].A, c->reg2[i].J, lo, hi);
        }
    }
    return TP3G_CERT_OK;
}

/* P44 (+ the covered-cell / window part of P46): the staged cell table (cells[0 .. nc - 1], contiguous, ascending) against the section's chunks (ks[0 .. nk - 1], ascending s). For each chunk, every cell that
 * overlaps it (chk_ovl_ok) at the cell's own tuple, then every edge window that meets it (table start e = -1, internal 0 .. nc - 2, table end nc - 1) at the edge's tuple: min(V, A, J) of cells e and e + 1
 * (chk_min2, the checker's win_lim_edge), the one cell alone at the two table ends. A blend is judged over the overlap, or over [se - we, se + we] clipped to the chunk. lim = the limit block (28 words).
 * TP3G_CERT_OK, or the first refusal (why names it). Cost O(chunks + cells + pairs): the cells and the chunks are ascending, a cursor only moves forward. */
static inline int tp3g_cert_pair(const tp3g_cert_chunk *ks, int nk, const chk_cell_t *cells, int nc, const double *lim, tp3g_cert_why *w, tp3g_cert_rcpt *rc)
{
    int ci, jlo = 0, ax;
    if (rc) rc->sections++;
    if (nc < 1) return TP3G_CERT_OK;
    for (ci = 0; ci < nk; ci++) {
        const tp3g_cert_chunk *k = &ks[ci];
        double av[CHK_BAX], aa[CHK_BAX], aj[CHK_BAX];
        int j, e;
        tp3g_cert_axes(lim, k->ptype, av, aa, aj);
        while (jlo < nc - 1 && cells[jlo].s1 < k->s0 - 1.0) jlo++;            /* 1 mm >> any window: the cursor only passes cells that cannot meet the chunk */
        for (j = jlo; j < nc && cells[j].s0 <= k->s1 + 1.0; j++) {
            double lo, hi;
            if (!chk_ovl_ok(cells[j].s0, cells[j].s1, k->s0, k->s1)) continue;
            lo = cells[j].s0 > k->s0 ? cells[j].s0 : k->s0;
            hi = cells[j].s1 < k->s1 ? cells[j].s1 : k->s1;
            if (rc) rc->cell_pairs++;
            if (!tp3g_cert_geo(k, lo, hi, cells[j].V, cells[j].A, cells[j].J, av, aa, aj, &ax))
                return tp3g_cert_fail(w, rc, TP3G_CERT_CELL, k->seq, j, -2, -1, ax, cells[j].V, cells[j].A, cells[j].J, lo, hi);
        }
        for (e = jlo == 0 ? -1 : jlo; e < nc; e++) {
            const double se = e < 0 ? cells[0].s0 : cells[e].s1, we = chk_win_w(se);
            const int a = e < 0 ? 0 : e, b = e + 1 < nc ? e + 1 : nc - 1;
            double Vm, Am, Jm, lo, hi;
            int code;
            if (se - 1.0 > k->s1) break;
            if (!chk_win_meets(se, we, k->s0, k->s1)) continue;
            if (e < 0 && k->stop_end && k->s1 <= se) { if (rc) rc->skip_stop_start++; continue; }   /* FIX-C: a chunk that ended in an exact stop at or below the table start belongs to an earlier job */
            Vm = chk_min2(cells[a].V, cells[b].V);
            Am = chk_min2(cells[a].A, cells[b].A);
            Jm = chk_min2(cells[a].J, cells[b].J);
            lo = se - we > k->s0 ? se - we : k->s0;
            hi = se + we < k->s1 ? se + we : k->s1;
            code = e < 0 ? TP3G_CERT_WIN_START : e == nc - 1 ? TP3G_CERT_WIN_END : TP3G_CERT_WIN_INT;
            if (rc) { if (e < 0) rc->win_start++; else if (e == nc - 1) rc->win_end++; else rc->win_int++; }
            if (!tp3g_cert_geo(k, lo, hi, Vm, Am, Jm, av, aa, aj, &ax))
                return tp3g_cert_fail(w, rc, code, k->seq, -1, e, -1, ax, Vm, Am, Jm, lo, hi);
        }
    }
    return TP3G_CERT_OK;
}

/*  (R-A): P44 for an OPEN section, incrementally: the same predicates as tp3g_cert_pair (tp3g_cert_geo, chk_ovl_ok, chk_win_meets, chk_min2), applied once per pair as the
 * section grows, BEFORE the rows are handed on. A new cell is checked against every retained chunk; an edge window is checked once, when no later chunk can meet it (the chunks end beyond
 * it, or the section closed); the true start once; the table-end window only at the genuine close. Retained: only the chunks that can still meet an unchecked edge. No skip: a record that
 * does not fit is a refusal. */
#define TP3G_CERT_OPEN_K 64
typedef struct {
    int nk;                             /* retained chunk records */
    int ncell;                          /* cells checked against the chunks */
    int nedge;                          /* edges checked: the start edge, then nedge - 1 internal ones, at the close the end edge */
    int closed;
    tp3g_cert_chunk k[TP3G_CERT_OPEN_K];
} tp3g_cert_open;

static inline void tp3g_cert_open_reset(tp3g_cert_open *o)
{
    o->nk = o->ncell = o->nedge = o->closed = 0;
}

/* rows whose cell and both edge windows are certified: the only rows that may be handed on */
static inline int tp3g_cert_open_ready(const tp3g_cert_open *o)
{
    return o->closed ? o->ncell : o->nedge > 0 ? o->nedge - 1 : 0;
}

/* one new chunk (rec NULL: a kind that is not certified here) with its rows: the arrays hold all n rows of the section so far */
#define TP3G_CERT_RM(k) ((unsigned)(k) & 2047u)   /* the accumulator arrays are a ring of 2048 rows */
static inline int tp3g_cert_open_add(tp3g_cert_open *o, const tp3g_cert_chunk *rec, const double *s0, const double *s1, const double *V, const double *A, const double *J, int n, int closed,
                                     const double *lim, tp3g_cert_why *w, tp3g_cert_rcpt *rc)
{
    double av[CHK_BAX], aa[CHK_BAX], aj[CHK_BAX], s_end, se_low;
    int i, j, ax, keep = 0;
    if (n < 1 || n < o->ncell)
        return TP3G_CERT_OK;
    s_end = s1[TP3G_CERT_RM(n - 1)];
    if (rec) {
        if (o->nk >= TP3G_CERT_OPEN_K)
            return tp3g_cert_fail(w, rc, TP3G_CERT_ROOM, rec->seq, -1, -2, -1, -1, 0.0, 0.0, 0.0, rec->s0, rec->s1);
        o->k[o->nk++] = *rec;
        if (rc) rc->sections += o->ncell == 0;
    }
    for (i = 0; i < o->nk; i++) {       /* cells: the new ones against every retained chunk; an older cell only against the new chunk */
        const tp3g_cert_chunk *k = &o->k[i];
        int from = o->ncell;
        if (rec && i == o->nk - 1)
            while (from > 0 && s1[TP3G_CERT_RM(from - 1)] > k->s0) from--;
        tp3g_cert_axes(lim, k->ptype, av, aa, aj);
        for (j = from; j < n; j++) {
            double lo, hi;
            const unsigned q = TP3G_CERT_RM(j);
            if (!chk_ovl_ok(s0[q], s1[q], k->s0, k->s1)) continue;
            lo = s0[q] > k->s0 ? s0[q] : k->s0;
            hi = s1[q] < k->s1 ? s1[q] : k->s1;
            if (rc) rc->cell_pairs++;
            if (!tp3g_cert_geo(k, lo, hi, V[q], A[q], J[q], av, aa, aj, &ax))
                return tp3g_cert_fail(w, rc, TP3G_CERT_CELL, k->seq, j, -2, -1, ax, V[q], A[q], J[q], lo, hi);
        }
    }
    o->ncell = n;
    o->closed = closed;
    for (;;) {                          /* edges e = -1 (start) .. n - 1 (end), in order, each once */
        const int e = o->nedge - 1;
        const double se = e < 0 ? s0[0] : e < n ? s1[TP3G_CERT_RM(e)] : 0.0;
        const double we = chk_win_w(se);
        const int a = e < 0 ? 0 : e, b = e + 1 < n ? e + 1 : n - 1;
        double Vm, Am, Jm;
        if (e >= n || (!closed && (e >= n - 1 || !(s_end > se + we))))
            break;
        Vm = chk_min2(V[TP3G_CERT_RM(a)], V[TP3G_CERT_RM(b)]);
        Am = chk_min2(A[TP3G_CERT_RM(a)], A[TP3G_CERT_RM(b)]);
        Jm = chk_min2(J[TP3G_CERT_RM(a)], J[TP3G_CERT_RM(b)]);
        for (i = 0; i < o->nk; i++) {
            const tp3g_cert_chunk *k = &o->k[i];
            const int code = e < 0 ? TP3G_CERT_WIN_START : e == n - 1 ? TP3G_CERT_WIN_END : TP3G_CERT_WIN_INT;
            double lo, hi;
            if (!chk_win_meets(se, we, k->s0, k->s1)) continue;
            if (e < 0 && k->stop_end && k->s1 <= se) { if (rc) rc->skip_stop_start++; continue; }
            lo = se - we > k->s0 ? se - we : k->s0;
            hi = se + we < k->s1 ? se + we : k->s1;
            tp3g_cert_axes(lim, k->ptype, av, aa, aj);
            if (rc) { if (e < 0) rc->win_start++; else if (e == n - 1) rc->win_end++; else rc->win_int++; }
            if (!tp3g_cert_geo(k, lo, hi, Vm, Am, Jm, av, aa, aj, &ax))
                return tp3g_cert_fail(w, rc, code, k->seq, -1, e, -1, ax, Vm, Am, Jm, lo, hi);
        }
        o->nedge++;
    }
    se_low = o->nedge - 1 < 0 ? s0[0] : o->nedge - 1 < n ? s1[TP3G_CERT_RM(o->nedge - 1)] : s_end;   /* the lowest unchecked edge */
    for (i = 0; i < o->nk; i++)
        if (o->k[i].s1 >= se_low - chk_win_w(se_low)) {
            if (keep != i) o->k[keep] = o->k[i];
            keep++;
        }
    o->nk = keep;
    return TP3G_CERT_OK;
}
#endif
