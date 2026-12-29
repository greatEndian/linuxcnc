/* tp3g_secwire.c: see tp3g_secwire.h. nRT only; no allocation, no I/O, no wait. HELD CANDIDATE, NOT WIRED. */
#include <string.h>
#include <stddef.h>
#include "tp3g_secwire.h"
#include "tp3g_msg.h"

_Static_assert(sizeof(tp3g_row) == sizeof(chk_cell_t) && offsetof(tp3g_row, s0) == offsetof(chk_cell_t, s0) && offsetof(tp3g_row, s1) == offsetof(chk_cell_t, s1) && offsetof(tp3g_row, V) == offsetof(chk_cell_t, V) &&
               offsetof(tp3g_row, A) == offsetof(chk_cell_t, A) && offsetof(tp3g_row, J) == offsetof(chk_cell_t, J), "the section rows are the checker's cells word for word (tp3g_cert_pair reads them in place)");

static const char *const sw_text[TP3G_SW_N] = {
    "ok",
    "a NULL argument, or nothing ready to release",
    "a chunk before the first epoch",
    "no valid rest authority",
    "a seal word is set: not the planner's unsealed chunk",
    "no current limit block, or it changed inside the section",
    "the previous closed section was not released",
    "the first move after the close is not the next move",
    "the section builder refused",
    "a zero-width region was dropped: never published",
    "a cell or an edge window of the closed section fails the checker's certificate on a chunk of the section (P44): never offered",
    "waiting for a matching limit snapshot",
};

const char *tp3g_sw_why(int code)
{
    return code >= 0 && code < TP3G_SW_N ? sw_text[code] : "unknown";
}

void tp3g_secwire_init(tp3g_secwire *w)
{
    if (w) {
        memset(w, 0, sizeof(*w));
    }
}

/* the sticky refusal of this epoch: a ready section is withdrawn, the chunk is counted */
static int sw_fail(tp3g_secwire *w, int code, uint64_t seq)
{
    w->err = code;
    w->err_seq = seq;
    w->ready = 0;
    w->nlost++;
    return code;
}

int tp3g_secwire_epoch(tp3g_secwire *w, uint64_t epoch, double s_base)
{
    int rc;
    if (!w) {
        return TP3G_SW_ARG;
    }
    if (w->have_epoch && (w->ready || (w->err == TP3G_SW_OK && w->acc.started && !w->acc.closed))) {
        w->nabandon++;                  /* a ready or open section of the old epoch: dropped, counted, never offered */
    }
    w->have_epoch = 1;
    w->epoch = epoch;
    w->err = TP3G_SW_OK;
    w->sb = 0;
    w->why = 0;
    w->ready = 0;
    w->have_iseq_next = 0;
    w->iseq_next = 0u;
    w->err_seq = 0u;
    w->cfg_sec = 0u;
    w->iseq_first = 0u;
    w->sec.n = 0;
    w->rest.kind = TP3G_REST_EPOCH_START;
    w->rest.epoch = epoch;
    w->rest.seq = 0u;
    w->rest.s = s_base;
    rc = tp3g_secacc_init(&w->acc, &w->rest);
    if (rc != TP3G_SB_OK) {
        w->sb = rc;
        w->err = TP3G_SW_REST;          /* sticky until the next epoch; no chunk was refused yet, so nlost is not counted here */
        return TP3G_SW_REST;
    }
    return TP3G_SW_OK;
}

int tp3g_secwire_chunk(tp3g_secwire *w, const tp3_chunk *c, uint64_t cfg_id)
{
    int rc, first, nout = 0, ndrop = 0;
    if (!w) {
        return TP3G_SW_ARG;
    }
    if (w->err != TP3G_SW_OK) {
        w->nlost++;
        return w->err;
    }
    if (!w->have_epoch) {
        return sw_fail(w, TP3G_SW_NOEPOCH, c ? c->seq : 0u);
    }
    if (!c) {
        return sw_fail(w, TP3G_SW_ARG, 0u);
    }
    if (cfg_id == 0u || w->cert_limits.cfg_id != cfg_id) {
        w->rcpt.skip_nolim++;
        return TP3G_SW_DEFER;           /* leave the accumulator untouched so the same chunk can retry */
    }
    if (w->ready) {
        return sw_fail(w, TP3G_SW_UNTAKEN, c->seq);
    }
    if (c->cfg_id != 0u || c->ldig != 0u || c->cserial != 0u) {
        return sw_fail(w, TP3G_SW_SEAL, c->seq);
    }
    first = !w->acc.started;
    if (cfg_id == 0u || (!first && cfg_id != w->cfg_sec)) {
        return sw_fail(w, TP3G_SW_CFG, c->seq);
    }
    if (first && w->have_iseq_next && c->piece.iseq != w->iseq_next) {
        return sw_fail(w, TP3G_SW_ISEQ, c->seq);
    }
    if (!first && !w->acc.closed && w->acc.s_end >= TP3_S_WRAP) {       /* this chunk's numbers start TP3_S_FRAME lower (tp3_next_s0): what is kept goes with them */
        int k;
        if (!w->cert_open_on) return sw_fail(w, TP3G_SW_SB, c->seq);    /* a section handed over closed has one zero point only */
        tp3g_secacc_next_frame(&w->acc);
        for (k = 0; k < w->co.nk; k++) {
            w->co.k[k].s0 -= TP3_S_FRAME;
            w->co.k[k].s1 -= TP3_S_FRAME;
        }
    }
    rc = tp3g_secacc_add_valid(&w->acc, c);
    if (rc != TP3G_SB_OK) {
        w->sb = rc;
        w->why = w->acc.why;
        return sw_fail(w, TP3G_SW_SB, c->seq);
    }
    if (first) {
        w->cfg_sec = cfg_id;
        w->iseq_first = c->piece.iseq;
    }
    if (first) {                        /* the open section's chunks, as the certificate needs them; reset at the section's first chunk */
        w->ncert = 0;
        w->cert_over = 0;
    }
    if (w->cert_open_on) {              /* certify what this chunk adds, before any of its rows is handed on */
        tp3g_cert_chunk one;
        static const double zero = 0.0;
        if (first) tp3g_cert_open_reset(&w->co);
        if (memcmp(&w->acc.origin, &zero, sizeof zero)) return sw_fail(w, TP3G_SW_CERT, c->seq);
        if (tp3g_cert_open_add(&w->co, tp3g_cert_chunk_of(c, w->cert_ptype, &one) == 0 ? &one : NULL, w->acc.s0, w->acc.s1, w->acc.V, w->acc.A, w->acc.J, w->acc.n,
                               w->acc.closed, w->cert_limits.lim, &w->cwhy, &w->rcpt) != TP3G_CERT_OK)
            return sw_fail(w, TP3G_SW_CERT, c->seq);
    } else
    if (w->ncert < TP3_RING_SLOTS) {
        if (tp3g_cert_chunk_of(c, w->cert_ptype, &w->cert[w->ncert]) == 0) {
            w->ncert++;
        }
    } else {
        w->cert_over = 1;
    }
    if (!w->acc.closed) {
        return TP3G_SW_OK;
    }
    /* the closing chunk passed the validators and the core: finish, then (only then) the next authority */
    w->sec.light = w->light && w->cert_open_on;
    if (w->sec.light) {                 /* no copy of the section: the rows stay in the accumulator ring, the caller hands over the rest */
        nout = w->acc.n;
        ndrop = 0;
        rc = TP3G_SB_OK;
    } else
    rc = tp3g_secacc_finish(&w->acc, w->sec.rows, w->sec.rowF, TP3G_SEC_ROWS, &nout, &ndrop);
    if (rc != TP3G_SB_OK) {
        w->sb = rc;
        return sw_fail(w, TP3G_SW_SB, c->seq);
    }
    if (ndrop != 0) {
        w->sec.n = 0;
        return sw_fail(w, TP3G_SW_DROP, c->seq);
    }
    w->sec.epoch = w->epoch;
    w->sec.seq_first = w->acc.seq_first;
    w->sec.seq_last = w->acc.seq_last;
    w->sec.iseq_first = w->iseq_first;
    w->sec.iseq_last = w->acc.iseq_last;
    w->sec.cfg_id = w->cfg_sec;
    w->sec.rest_kind = w->rest.kind;
    w->sec.rest_s = w->rest.s;
    w->sec.origin = w->acc.origin;
    w->sec.s_end = w->acc.s_end; w->sec.own = w->acc.own;
    w->sec.n = nout;
    /* the staged cell table (the rows, word for word the cells that are published) against the chunks of this section, with the checker's own certificate (tp3g_cert.h):
     * cell overlaps, and the table-start, internal and table-end windows. Before the section is offered: a refusal publishes nothing, clamps nothing (the epoch's sticky refusal, as every wire refusal) */
    if (w->cert_open_on) {              /* certified chunk by chunk above, the end edge with the closing chunk */
    } else if (w->cert_over) {
        w->rcpt.skip_over++;
    } else if (tp3g_cert_pair(w->cert, w->ncert, (const chk_cell_t *)w->sec.rows, nout, w->cert_limits.lim, &w->cwhy, &w->rcpt) != TP3G_CERT_OK) {
        w->sec.n = 0;
        return sw_fail(w, TP3G_SW_CERT, c->seq);
    }
    w->ready = 1;
    w->nsec++;
    /* the closing chunk has seg_end 1 (the core refuses stop_end without it), so the next piece is the next move (piece_link) */
    w->have_iseq_next = w->acc.iseq_last != UINT64_MAX;
    w->iseq_next = w->acc.iseq_last + 1u;
    w->rest.kind = TP3G_REST_AFTER_CLOSE;
    w->rest.epoch = w->epoch;
    w->rest.seq = w->acc.seq_last;
    w->rest.s = 0.0;                    /* v28: the section after a close starts at +0.0 */
    rc = tp3g_secacc_init(&w->acc, &w->rest);
    if (rc != TP3G_SB_OK || !w->have_iseq_next) {
        /* seq or move number at 2^64 - 1: no next section can be numbered; this section stays offered, the next chunk is refused */
        w->sb = rc != TP3G_SB_OK ? rc : TP3G_SB_ISEQ;
        w->err = TP3G_SW_REST;
    }
    return TP3G_SW_OK;
}

const tp3g_secwire_sec *tp3g_secwire_ready(const tp3g_secwire *w)
{
    return w && w->ready ? &w->sec : NULL;
}

int tp3g_secwire_release(tp3g_secwire *w)
{
    if (!w || !w->ready) {
        return TP3G_SW_ARG;
    }
    w->ready = 0;
    return TP3G_SW_OK;
}

void tp3g_secwire_cert_lim(tp3g_secwire *w, const tp3g_cert_limits *limits)
{
    if (w) {
        if (limits) {
            w->cert_limits = *limits;
        } else {
            w->cert_limits.cfg_id = 0u;
        }
    }
}

void tp3g_secwire_cert_open(tp3g_secwire *w, int on)
{
    if (w) {
        w->cert_open_on = on != 0;
    }
}

int tp3g_secwire_cert_ready(const tp3g_secwire *w)
{
    return w ? tp3g_cert_open_ready(&w->co) : 0;
}

void tp3g_secwire_cert_ptype(tp3g_secwire *w, int ptype)
{
    if (w) {
        w->cert_ptype = ptype == 1 ? 1 : 0;
    }
}
