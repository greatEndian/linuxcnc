/* tp3g_secwire.h: the planner-side wiring of the P2 section accumulator. HELD CANDIDATE, NOT WIRED: no caller in tp3planner.c, the
 * producer (tp3_prod.c) or RT; the -g pilot (tp3g_intake_check, one INTAKE record, one chunk) is not changed by it.
 *
 * What it does: the planner publishes its chunks one at a time (tp3planner.c flush_outbox: tp3_ring_claim, copy, tp3_ring_publish, in seq
 * order, with nothing published outside that loop). tp3g_secwire takes those exact published chunk words in the same order and cuts them into
 * exact-stop sections with tp3g_secacc_add_valid (the actual tp3_chunk_validate with the checksum and tp3_piece_validate with the LINE
 * geometry, then the P2 core). A section closes on its stop_end chunk; tp3g_secacc_finish then gives the section-relative rows and rowF, and
 * the section is offered once (tp3g_secwire_ready) until the caller releases it.
 *
 * Rest authority (F1 of tp3g_intake.h), never invented:
 *   - at an epoch: EPOCH_START (epoch e, seq 0, s = s_base). The caller passes exactly what reset_epoch(e, shm->s_base) uses: RT writes
 *     s_base before its release store of rt_epoch (tp3mod.c publish_epoch), the planner acquire-loads rt_epoch, then reads s_base.
 *   - after a section: AFTER_CLOSE (seq = the closing chunk's seq, s = its s1), formed ONLY after that closing chunk passed the actual
 *     validators and the core, and the section's finish returned OK with no dropped row. No other source of rest exists here.
 * Move numbering across a boundary (RT tp3_exec.c piece_link: after a seg_end the next piece is the next move): the next section's first chunk
 * must be the closing chunk's last move + 1 (ISEQ). At an epoch start there is no such constraint (RT has no move history there either).
 * Seals: the planner's chunks are unsealed (emit leaves cfg_id, ldig and cserial 0; the checker tp3chk seals its own copy into Seg-V and RT
 * compares the seal at adoption). A chunk with any seal word set is not a planner chunk here (SEAL). The configuration identity is the
 * ID from the caller's validated Seg-I limit snapshot. A change inside a section is refused (CFG).
 * Not checked here (the checker's and RT's, unchanged): the seal against RT's own (cfg_id, ldig), the certificate against the axis limits,
 * position continuity and the corner (kink) test at a join (piece_link, static in tp3_exec.c). The rows are 1-D (s, V, A, J, F); the legacy
 * chunk stays the geometry and move-completion carrier.
 *
 * Fail closed: every refusal is sticky until the next tp3g_secwire_epoch; a ready, unreleased section is withdrawn by it; every chunk
 * refused (the first and each later one) is counted in nlost; an open or ready section dropped by an epoch change is counted in nabandon.
 * Unsupported shapes (arc, tap, synchronized, band 2, a LINE with more than one region, a blend that is not whole or opens the section; L5a
 *  takes whole blends) are the core's refusals, so the epoch's remaining chunks are
 * never cut into sections: a later stop cannot be a rest authority without a verified chain to it.
 * Bounded: caller-owned storage (about 100 KB: the accumulator and one section), no allocation, no I/O, no wait; tp3g_secwire_init clears it
 * once (call it before the loop); the per-chunk cost is the validators plus O(rows) at a close. */
#ifndef TP3G_SECWIRE_H
#define TP3G_SECWIRE_H
#include <stdint.h>
#include "tp3_ring.h"                   /* first: tp3g_intake.h then declares tp3g_secacc_add (and the inline tp3g_secacc_add_valid) */
#include "tp3g_intake.h"
#include "tp3g_cert.h"                  /* the P44 fence (the cell table against the section's chunks) at the section close */

enum {
    TP3G_SW_OK = 0,
    TP3G_SW_ARG,            /* a NULL wire or chunk; tp3g_secwire_release with nothing ready */
    TP3G_SW_NOEPOCH,        /* a chunk before the first tp3g_secwire_epoch */
    TP3G_SW_REST,           /* the epoch start (s_base) or the after-close authority is not a valid rest authority (sb = TP3G_SB_REST) */
    TP3G_SW_SEAL,           /* a seal word (cfg_id, ldig, cserial) of the chunk is not 0: not the planner's unsealed chunk */
    TP3G_SW_CFG,            /* the current limit block is 0, or it differs from the one at the section's first chunk */
    TP3G_SW_UNTAKEN,        /* a chunk while the previous closed section was not released: that section is withdrawn */
    TP3G_SW_ISEQ,           /* the first chunk after a close is not the next move (closing chunk's iseq + nmid + 1) */
    TP3G_SW_SB,             /* the section builder refused: the TP3G_SB_* code in .sb, the tp3_chunk_reason in .why (INVALID only) */
    TP3G_SW_DROP,           /* the closed section dropped a zero-width region (ndrop > 0): never offered */
    TP3G_SW_CERT,           /* a cell of the closed section, or one of its edge windows, fails the checker's certificate on a chunk of the section: never offered (tp3g_cert_pair, .cwhy) */
    TP3G_SW_DEFER,          /* retry this chunk when its matching limit snapshot is available */
    TP3G_SW_N
};

/* one closed, verified section: the rows for tp3g_secin.rows (section-relative s) and rowF for tp3g_secin.rowF, with its identity */
typedef struct {
    uint64_t epoch;                     /* program epoch */
    uint64_t seq_first, seq_last;       /* the chunk seqs of the section (contiguous) */
    uint64_t iseq_first, iseq_last;     /* the first chunk's move and the closing chunk's last move (iseq + nmid) */
    uint64_t cfg_id;                    /* the limit block the whole section was published under */
    int rest_kind;                      /* TP3G_REST_EPOCH_START or TP3G_REST_AFTER_CLOSE */
    double rest_s;                      /* the authority's rest s (= origin, bit for bit) */
    double origin, s_end;               /* absolute s of the first chunk's s0 and the closing chunk's s1 */
    int light;                          /* end words only, rows[] / rowF[] not filled (an open job's close) */
    int own;                            /* realtime plays this section itself */
    int n;                              /* rows (no row dropped: a drop is TP3G_SW_DROP) */
    tp3g_row rows[TP3G_SEC_ROWS];
    double rowF[TP3G_SEC_ROWS];
} tp3g_secwire_sec;

typedef struct {
    int have_epoch;                     /* tp3g_secwire_epoch was called */
    int err;                            /* first refusal of this epoch (sticky); TP3G_SW_OK while healthy */
    int sb, why;                        /* the builder's TP3G_SB_* code and tp3_chunk_reason behind TP3G_SW_SB / TP3G_SW_REST (0 otherwise) */
    int ready;                          /* sec holds a closed section not yet released */
    int light;                          /* set by the caller before the chunk: the open section's rows are already handed on */
    int have_iseq_next;                 /* a section closed in this epoch: the next section's first move is iseq_next */
    uint64_t epoch;                     /* the current epoch */
    uint64_t err_seq;                   /* the seq of the chunk refused first (0 for an epoch-call refusal) */
    uint64_t iseq_next;
    uint64_t cfg_sec;                   /* the limit block at the open section's first chunk */
    uint64_t iseq_first;                /* the open section's first move */
    uint64_t nsec;                      /* sections offered (all epochs) */
    uint64_t nlost;                     /* chunks refused (all epochs) */
    uint64_t nabandon;                  /* open or ready sections dropped by an epoch change (all epochs) */
    tp3g_sec_rest_authority rest;       /* the authority of the open (or next) section */
    tp3g_secacc acc;
    tp3g_secwire_sec sec;
    tp3g_cert_chunk cert[TP3_RING_SLOTS];  /* the open section's chunks as the certificate needs them (one record per chunk, reset at the section's first chunk) */
    int ncert;                          /* records held */
    int cert_over;                      /* more chunks than TP3_RING_SLOTS: the pairing is skipped and counted (the K-RING refusal ends such a section first) */
    int cert_ptype;                     /* the planner_type of the chunk being taken (tp3g_secwire_cert_ptype), 0 or 1 */
    tp3g_cert_limits cert_limits;
    tp3g_cert_rcpt rcpt;                /* the receipts of the fence, all epochs; never cleared by an epoch */
    tp3g_cert_why cwhy;                 /* what the last TP3G_SW_CERT refusal named */
    int cert_open_on;                   /* certify the section incrementally (tp3g_cert_open_add) instead of the whole table at its close */
    tp3g_cert_open co;                  /* its cursor and the chunks an unchecked edge can still meet */
} tp3g_secwire;

const char *tp3g_sw_why(int code);
/* clear everything (counters included); no epoch yet */
void tp3g_secwire_init(tp3g_secwire *w);
/* a new epoch (the planner's reset_epoch): drops an open or ready section (nabandon), clears the refusal, and starts from the EPOCH_START
 * authority (epoch, seq 0, s_base). TP3G_SW_OK, ARG (NULL wire) or REST (s_base not finite or above TP3_S_MAX; sticky until the next epoch) */
int tp3g_secwire_epoch(tp3g_secwire *w, uint64_t epoch, double s_base);
/* One published chunk with its published configuration ID. OK takes the chunk. DEFER leaves it unconsumed.
 * The remaining codes report a refusal. */
int tp3g_secwire_chunk(tp3g_secwire *w, const tp3_chunk *c, uint64_t cfg_id);
/* the closed section, valid until tp3g_secwire_release, the next tp3g_secwire_chunk or tp3g_secwire_epoch; NULL when none */
/* Install the validated snapshot and planner_type for the next chunk. NULL invalidates the snapshot. */
void tp3g_secwire_cert_lim(tp3g_secwire *w, const tp3g_cert_limits *limits);
void tp3g_secwire_cert_ptype(tp3g_secwire *w, int ptype);
/* switch the incremental certificate on for this wire (call before the chunk); rows of the open section certified so far */
void tp3g_secwire_cert_open(tp3g_secwire *w, int on);
int tp3g_secwire_cert_ready(const tp3g_secwire *w);
const tp3g_secwire_sec *tp3g_secwire_ready(const tp3g_secwire *w);
/* the caller has copied or handed over the ready section: TP3G_SW_OK, or ARG when none was ready */
int tp3g_secwire_release(tp3g_secwire *w);
#endif
