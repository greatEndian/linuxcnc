/* x1_feed.h: USER-SPACE helpers shared by x1_harness.c and x1_pub.c (never part of the RT module): read the x1c case files and write cells
 * and entries into the rings with the publisher semantics of the notes of the project (header comment there = the
 * file format). The producer discipline is X0-SPEC.r2 s.2.4: never overwrite an unreleased slot; w0 first, then a release fence, then
 * the body, the checksum, w1 last; release-store of the producer index. Host build only (stdio, stdlib). */
#ifndef X1_FEED_H
#define X1_FEED_H
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <float.h>
#include "tp3_x1.h"

#define X1F_CASE_MAGIC 0x5831434153450001ull
#define X1F_NOFLIP 0xFFFFFFFFu
enum { X1F_CTL_NONE = 0, X1F_CTL_RACE = 1, X1F_CTL_EPOCH_MID = 2, X1F_CTL_HB_STALE = 3 };

typedef struct {
    uint32_t kind, tree, sec, inst, ncells, nent, ctl_kind, ctl_entry;
    uint64_t ctl_param;
    const unsigned char *cells;         /* ncells records of 80 B */
    const unsigned char *ents;          /* first entry record */
} x1f_case;

typedef struct { unsigned char *buf; size_t len, pos; } x1f_rd;

static inline uint64_t x1f_u64(const unsigned char *p) { uint64_t v; memcpy(&v, p, 8); return v; }
static inline uint32_t x1f_u32(const unsigned char *p) { uint32_t v; memcpy(&v, p, 4); return v; }

/* the length of one entry record (136 B + 16 per piece) */
static inline size_t x1f_ent_len(const unsigned char *rec)
{
    uint64_t w5 = x1f_u64(rec + 32 + 5 * 8), w6 = x1f_u64(rec + 32 + 6 * 8);
    return 136u + 16u * (size_t)((w5 >> 32) + (w6 & 0xFFFFFFFFull));
}

static int x1f_load(const char *path, x1f_rd *rd)
{
    FILE *f = fopen(path, "rb");
    long n;
    if (!f) return -1;
    if (fseek(f, 0, SEEK_END) != 0) { fclose(f); return -1; }
    n = ftell(f);
    if (n < 0 || fseek(f, 0, SEEK_SET) != 0) { fclose(f); return -1; }
    rd->buf = (unsigned char *)malloc((size_t)n ? (size_t)n : 1u);
    if (!rd->buf || fread(rd->buf, 1, (size_t)n, f) != (size_t)n) { fclose(f); free(rd->buf); rd->buf = 0; return -1; }
    fclose(f);
    rd->len = (size_t)n;
    rd->pos = 0;
    return 0;
}

/* 1 = a case was read, 0 = end of file, -1 = malformed */
static int x1f_next(x1f_rd *rd, x1f_case *c)
{
    const unsigned char *h;
    size_t pos, i;
    if (rd->pos >= rd->len) return 0;
    if (rd->pos + 128u > rd->len) return -1;
    h = rd->buf + rd->pos;
    if (x1f_u64(h) != X1F_CASE_MAGIC || x1f_u64(h + 120) != X1F_CASE_MAGIC) return -1;
    c->kind = x1f_u32(h + 8); c->tree = x1f_u32(h + 12); c->sec = x1f_u32(h + 16); c->inst = x1f_u32(h + 20);
    c->ncells = x1f_u32(h + 24); c->nent = x1f_u32(h + 28);
    c->ctl_kind = x1f_u32(h + 32); c->ctl_entry = x1f_u32(h + 36);
    c->ctl_param = x1f_u64(h + 40);
    pos = rd->pos + 128u;
    c->cells = rd->buf + pos;
    pos += 80u * (size_t)c->ncells;
    if (pos > rd->len) return -1;
    c->ents = rd->buf + pos;
    for (i = 0; i < c->nent; i++) {
        if (pos + 136u > rd->len) return -1;
        pos += x1f_ent_len(rd->buf + pos);
        if (pos > rd->len) return -1;
    }
    rd->pos = pos;
    return 1;
}

/* publish one cell (record rec of the file); 0 = published, -1 = ring full. last != 0 ( fix 1): this is the case's LAST cell: before the
 * release store of cprod the ring header word pad1[0] (tp3_x1_shm.h, unused before) gets the cseq this cell carries (the LAST-CELL MARK; 0 = none; a cseq of
 * an older cell never equals a later one, so a stale mark is harmless). Only the -J feed (x1f_feed_cells) sets it; the checker closes the epoch when it seals
 * that cseq (tp3chk.c cells_online). RT never reads pad1 (the checker copies cell slots only into Seg-V). */
static int x1f_put_cell_m(tp3_x1_cells *ce, const unsigned char *rec, uint64_t epoch, int last);
static int x1f_put_cell(tp3_x1_cells *ce, const unsigned char *rec, uint64_t epoch)
{
    return x1f_put_cell_m(ce, rec, epoch, 0);
}
static int x1f_put_cell_m(tp3_x1_cells *ce, const unsigned char *rec, uint64_t epoch, int last)
{
    uint64_t p = atomic_load_explicit(&ce->cprod, memory_order_relaxed);
    uint64_t cc = atomic_load_explicit(&ce->ccons, memory_order_acquire);
    uint64_t w[8], h = TP3_X1_FNV0;
    uint32_t fw = x1f_u32(rec), fb = x1f_u32(rec + 4);
    int64_t ed;
    volatile uint64_t *s;
    unsigned i;
    if (p - cc >= TP3_X1_CELLS) return -1;
    memcpy(&ed, rec + 8, 8);
    memcpy(w, rec + 16, 64);
    w[0] = p + 1u;
    w[1] = epoch + (uint64_t)ed;
    for (i = 0; i < 7u; i++) h = tp3_x1_hash_word(h, w[i]);
    w[7] = h;
    if (fw != X1F_NOFLIP) w[fw & 7u] ^= 1ull << (fb & 63u);
    s = (volatile uint64_t *)&ce->cell[p % TP3_X1_CELLS][0];
    for (i = 1; i < 8u; i++) s[i] = w[i];
    if (last) ((volatile uint64_t *)ce->pad1)[0] = p + 1u;   /* the last-cell mark = this cell's cseq, published by the release fence / store below */
    atomic_thread_fence(memory_order_release);
    s[0] = w[0];                                        /* cseq last */
    atomic_store_explicit(&ce->cprod, p + 1u, memory_order_release);
    return 0;
}

/* v10 (Line C  option (a)): the carrier keeps the chain EXACTLY as X1 does (tp3_x1.c g2 :360-399, G2 :663, STEP :685, STOPF :697,
 * stop_finish :469): a HEAD sets the chain of its sid from header words 7 .. 9; every other entry starts its step walk from the chain state of its sid (NOT from its
 * declared start, which g2 only checks within 1e-9 mm / 1e-6 mm/s / 1e-3 mm/s^2), walks its n1 pieces to E, stores E back, then walks its n2 stop pieces from a copy of
 * E. The same tp3_piece_eval (tp3_piece.h), in the same piece order, from the same words, and the same FP flags (-ffp-contract=off on s0pub and on the tp3mod objects),
 * so x_end is X1's wk.x at stop_complete bit for bit (BUILD-4.r2 row 4 checks it on a replayed stream). Fail closed (lost: key 0 until the next reset) whenever the
 * producer cannot hold X1's chain: a HEAD with n1 != 0 or a sid not above the last, no free slot of the two, an entry of an unknown sid, a gidx that is not the
 * chain's last + 1, or a non-finite state. A mutant (flip, cksmode 1, w0 / w1 delta or epoch delta; the checker and X1 refuse it, X1 before g2) neither walks nor moves the chain. */
typedef struct { int valid; uint64_t sid, gidx, xe, cfg, job, pub, w4; double x, v, a; } x1f_xchain;

/* the producer's state of the carrier (Seg-C steps xend_key / xend_bits): the running max of x_end since the last reset, and the two chains. The producer is the only
 * writer of the two words; the running max is held HERE, not read back, so a key-0 entry (a mutant, a HEAD) never drops the max of the entries before it.
 * xlast / clast: the last entry's x_end and whether it was walked on a held chain (1) (read by the BUILD-4.r2 row-4 replay check only) */
#define X1F_X4_CHAINS 4u
typedef struct { int have, lost, have_sid, clast; double xmax, xlast; uint64_t last_sid; x1f_xchain ch[X1F_X4_CHAINS]; uint32_t fr; double way; } x1f_xcarry;     /* fr: the frame of the last record, mod 64; way: where its zero lies (tp3_frame.h) */

static inline void x1f_xc_retire(x1f_xcarry *cy, uint64_t xe, uint64_t tail, uint64_t pending)
{
    unsigned i;
    if (!tail) return;
    for (i = 0; i < X1F_X4_CHAINS; i++) {
        x1f_xchain *c = &cy->ch[i];
        if (c->valid && c->job && c->xe == xe && c->sid < tail && c->sid != pending)
            c->valid = 0;
    }
    /* The running maximum covers all published stored stops, including
     * retained old-prefix entries. It is not reduced at a promotion. */
}

/* walk np pieces of the record from (x, v, a) with X1's evaluator, in place */
static inline void x1f_xc_walk(const unsigned char *p, uint32_t np, double *x, double *v, double *a)
{
    uint32_t i;
    for (i = 0; i < np; i++, p += 16) {
        double j, h, x2, v2, a2;
        memcpy(&j, p, 8);
        memcpy(&h, p + 8, 8);
        tp3_piece_eval(*x, *v, *a, j, h, &x2, &v2, &a2);
        *x = x2; *v = v2; *a = a2;
    }
}

/* one entry that is not a mutant: 1 = *xe is X1's wk.x for it (if X1 accepts it), 0 = the carrier is lost (fail closed until the next reset) */
static inline int x1f_xc_entry(x1f_xcarry *cy, const uint64_t *hd, const unsigned char *pc, uint32_t n1, uint32_t n2, double *xe, const uint64_t *idw)
{
    uint64_t sid = hd[2], gidx = hd[3];
    double x, v, a;
    x1f_xchain *c = 0;
    unsigned i, nch = idw[1] ? X1F_X4_CHAINS : 2u;
    if (cy->lost) return 0;
    if ((hd[5] & TP3_X1_F_OPEN) && cy->fr != TP3_X1_FRAME(hd[5])) {     /* the record is in the next frame: the chains go with it */
        for (i = 0; i < X1F_X4_CHAINS; i++) cy->ch[i].x -= TP3_S_FRAME;
        cy->fr = TP3_X1_FRAME(hd[5]);
        cy->way += TP3_S_FRAME;
    }
    if (hd[5] & TP3_X1_F_HEAD) {                        /* g2's HEAD branch: a new sid, the first free slot, the declared state */
        if (n1 != 0u || (cy->have_sid && !(sid > cy->last_sid))) { cy->lost = 1; return 0; }
        for (i = 0; i < nch; i++) if (!cy->ch[i].valid) { c = &cy->ch[i]; break; }
        if (!c) { cy->lost = 1; return 0; }
        c->valid = 1;
        c->sid = sid;
        c->gidx = gidx;
        c->xe = hd[1]; c->w4 = hd[4];
        c->cfg = idw[0]; c->job = idw[1]; c->pub = idw[2];
        memcpy(&c->x, &hd[7], 8);
        memcpy(&c->v, &hd[8], 8);
        memcpy(&c->a, &hd[9], 8);
        cy->last_sid = sid;
        cy->have_sid = 1;
    } else {                                            /* g2's chain branch: the chain of the sid, gidx = last + 1 */
        for (i = 0; i < nch; i++) if (cy->ch[i].valid && cy->ch[i].sid == sid) { c = &cy->ch[i]; break; }
        if (!c || gidx != c->gidx + 1u || (idw[1] &&
            (hd[1] != c->xe || hd[4] != c->w4 || idw[0] != c->cfg ||
             idw[1] != c->job || idw[2] != c->pub))) { cy->lost = 1; return 0; }
        c->gidx = gidx;
    }
    x = c->x; v = c->v; a = c->a;                        /* G2: E from the chain state (tp3_x1.c:663) */
    x1f_xc_walk(pc, n1, &x, &v, &a);                     /* STEP: the n1 step pieces to E (a HEAD has none) */
    c->x = x; c->v = v; c->a = a;                        /* stop_finish: E back into the chain (the stop never changes E) */
    x1f_xc_walk(pc + 16u * (size_t)n1, n2, &x, &v, &a);  /* STOPF / STOP: the n2 stop pieces from a copy of E */
    if (!(x == x && x - x == 0.0 && c->x == c->x && c->x - c->x == 0.0 && c->v == c->v && c->v - c->v == 0.0 && c->a == c->a && c->a - c->a == 0.0)) {
        cy->lost = 1;
        return 0;
    }
    if (hd[5] & TP3_X1_F_INTERNAL_STOP) {
        double s;
        memcpy(&s, &hd[10], sizeof s);
        if (!(!(hd[5] & (TP3_X1_F_HEAD | TP3_X1_F_LAND)) && n1 != 0u && n2 == 0u &&
              fabs(c->x - s) <= TP3_X1_EPS && fabs(c->v) <= TP3_X1_INTERNAL_REST && fabs(c->a) <= TP3_X1_INTERNAL_REST)) {
            cy->lost = 1;
            return 0;
        }
        c->x = s;
        c->v = c->a = 0.0;
    }
    *xe = x + cy->way;
    return 1;
}

/* the stream-epoch handshake (s0pub, every xe = xe_now; X1 flushes both chains at the epoch): key 0, the running max and the chains dropped, so a value of an
 * older xe is never left keyed and the next key holds only new-xe entries */
static inline void x1f_xend_reset(tp3_x1_steps *st, x1f_xcarry *cy)
{
    memset(cy, 0, sizeof *cy);
    atomic_store_explicit(&st->xend_key, 0u, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    atomic_store_explicit(&st->xend_bits, 0u, memory_order_relaxed);
}

/* publish one entry; 0 = published, -1 = ring full. Returns the slot index through *slot_out (may be 0). v10: cy != 0 (s0pub only) also stores the carrier
 * between w1 and the release of prod; cy == 0 (x1f_put_entry) writes exactly what v9 wrote.
 * v15 (tp3_x1_shm.h (1)-(3)): idw = the three identity words W1069 .. W1071, prec = a HEAD's TP3_X1_PRECW record words (read only for a HEAD); NULL = zeros (the
 * legacy replay grammar: the x1c case files carry neither). The record goes to the HEAD's step area, the identity words to the slot's tail, both BEFORE the
 * checksum, which covers them in the v15 body order. A mutant's bit flip index fw keeps the x1c grammar: 11 + b indexes the PIECE words only (below). */
static inline int x1f_put_entry_guarded(tp3_x1_steps *st, const unsigned char *rec, uint64_t epoch, unsigned *slot_out, x1f_xcarry *cy, const uint64_t *idw, const uint64_t *prec,
        int (*admit)(void *, uint64_t), void *ctx)
{
    uint64_t p = atomic_load_explicit(&st->prod, memory_order_relaxed);
    uint64_t c = atomic_load_explicit(&st->cons, memory_order_acquire);
    uint64_t hd[13], h, v, idz[3] = { 0u, 0u, 0u };
    int64_t ed;
    int32_t w0d, w1d;
    uint32_t fw, fb, ckm, n1, n2, i, nb, pi, head;
    const unsigned char *pc;
    volatile uint64_t *s;
    if (p - c >= TP3_X1_RING) return -1;
    memcpy(&ed, rec, 8);
    memcpy(&w0d, rec + 8, 4);
    memcpy(&w1d, rec + 12, 4);
    fw = x1f_u32(rec + 16);
    fb = x1f_u32(rec + 20);
    ckm = x1f_u32(rec + 24);
    memcpy(hd, rec + 32, sizeof hd);
    n1 = (uint32_t)(hd[5] >> 32);
    n2 = (uint32_t)(hd[6] & 0xFFFFFFFFull);
    head = (uint32_t)(hd[5] & TP3_X1_F_HEAD) ? 1u : 0u;
    if (!idw) idw = idz;
    pc = rec + 136;
    hd[0] = (p + 1u) + (uint64_t)(int64_t)w0d;
    hd[1] = epoch + (uint64_t)ed;
    h = TP3_X1_FNV0;
    for (i = 0; i <= 10u; i++) h = tp3_x1_hash_word(h, hd[i]);
    if (head) for (i = 0; i < TP3_X1_PRECW; i++) h = tp3_x1_hash_word(h, prec ? prec[i] : 0u);   /* v15: a HEAD's record first */
    nb = 2u * (n1 + n2);
    for (i = 0; i < nb; i++) h = tp3_x1_hash_word(h, x1f_u64(pc + 8u * (size_t)i));
    for (i = 0; i < 3u; i++) h = tp3_x1_hash_word(h, idw[i]);                                       /* v15: the identity words last */
    hd[11] = (ckm == 1u) ? 0u : h;
    hd[12] = (p + 1u) + (uint64_t)(int64_t)w1d;
    s = (volatile uint64_t *)&st->slot[p % TP3_X1_RING].w[0];
    s[0] = hd[0];                                       /* w0 first, then the release fence (s.2.3) */
    atomic_thread_fence(memory_order_release);
    for (i = 1; i <= 10u; i++) s[i] = hd[i];
    if (head && n1 == 0u) for (i = 0; i < TP3_X1_PRECW; i++) s[TP3_X1_STEPW + i] = prec ? prec[i] : 0u;   /* a HEAD with n1 != 0 is refused by X1 and the checker anyway */
    for (pi = 0; pi < n1 && pi < TP3_X1_CAP1; pi++) {
        s[TP3_X1_STEPW + 2u * pi] = x1f_u64(pc + 16u * (size_t)pi);
        s[TP3_X1_STEPW + 2u * pi + 1u] = x1f_u64(pc + 16u * (size_t)pi + 8u);
    }
    for (pi = 0; pi < n2 && pi < TP3_X1_CAP2; pi++) {
        s[TP3_X1_STOPW + 2u * pi] = x1f_u64(pc + 16u * (size_t)(n1 + pi));
        s[TP3_X1_STOPW + 2u * pi + 1u] = x1f_u64(pc + 16u * (size_t)(n1 + pi) + 8u);
    }
    s[TP3_X1_W_CFG] = idw[0];
    s[TP3_X1_W_JOB] = idw[1];
    s[TP3_X1_W_PUB] = idw[2];
    s[11] = hd[11];
    s[12] = hd[12];                                     /* w1 last */
    if (fw != X1F_NOFLIP) {                             /* one bit flipped after the checksum (mutants); entries within the caps only */
        if (fw < 11u) s[fw] ^= 1ull << (fb & 63u);
        else if (n1 <= TP3_X1_CAP1 && n2 <= TP3_X1_CAP2) {   /* the mutant grammar of the x1c files is unchanged: 11 + b indexes the PIECE words (never a record word) */
            uint32_t b = fw - 11u;
            if (b < nb) s[b < 2u * n1 ? TP3_X1_STEPW + b : TP3_X1_STOPW + (b - 2u * n1)] ^= 1ull << (fb & 63u);
        }
    }
    v = 0;
    (void)v;
    /* Slot bytes are private until prod advances. A failed cut must also
     * leave the published carrier and private generator chain untouched. */
    if (admit && !admit(ctx, p)) return -2;
    if (cy) {                                           /* v10 carrier (CARRIER (3), 's chain): the seqlock, after w1 and before the release of prod */
        double xe1 = 0.0;
        uint64_t key = 0, bits;
        int ok = fw == X1F_NOFLIP && ckm != 1u && w0d == 0 && w1d == 0 && ed == 0;   /* a mutant (flip, cksmode 1, w0 / w1 delta, epoch delta: the checker and X1 refuse it): its chain is neither walked nor moved, not folded */
        ok = ok && x1f_xc_entry(cy, hd, pc, n1, n2, &xe1, idw); /* the identity-bound chain walk */
        cy->clast = ok;
        cy->xlast = xe1;
        if (ok) {                                       /* folded even for the HEAD (n2 0): a larger max only raises the need */
            if (!cy->have || xe1 > cy->xmax) cy->xmax = xe1;
            cy->have = 1;
        }
        if (ok && n2 != 0u && !cy->lost) key = p + 1u; /* fail closed: a mutant, a lost carrier or the HEAD (n2 0, CARRIER (3)) publishes key 0 */
        memcpy(&bits, &cy->xmax, sizeof bits);
        atomic_store_explicit(&st->xend_key, 0u, memory_order_relaxed);
        atomic_thread_fence(memory_order_release);
        atomic_store_explicit(&st->xend_bits, cy->have ? bits : 0u, memory_order_relaxed);
        atomic_store_explicit(&st->xend_key, key, memory_order_release);
    }
    if (slot_out) *slot_out = (unsigned)(p % TP3_X1_RING);
    atomic_store_explicit(&st->prod, p + 1u, memory_order_release);
    return 0;
}




#endif
