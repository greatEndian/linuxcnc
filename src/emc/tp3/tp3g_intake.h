/* tp3g_intake.h: M3b W1 pilot (from the notes PD-1 / PD-3): the actual planner chunk -> ONE native generator cell. Pure and private to the pilot:
 * plain C types only (no shared memory, no HAL, no stdio in the checks), so the planner hook, the producer (tp3_prod.c) and the file twin (tp3gen-file.c)
 * share one definition. The planner (tp3planner.c, which has tp3_chunk and the INTAKE record) copies the chunk words and the INTAKE facts into a
 * tp3g_iwords; tp3g_intake_check either refuses, with a code and never an adjustment, or returns the one cell. Nothing here changes a physical or
 * checker limit: the row words are the words RT already enforces on the chunk (reg[0]), copied bit for bit.
 * Pilot scope: one INTAKE record, one LINE chunk, one region, exact stop at both ends, s0 = +0.0 (first move of the epoch), no band 2.
 * The one-record test is the planner's count of INTAKE records in the epoch (iwords.nintake), checked here. */
#ifndef TP3G_INTAKE_H
#define TP3G_INTAKE_H
#include <stdint.h>
#include <stdio.h>
#include "tp3g_section.h"

/* refusal codes (the pilot refuses, never adjusts; 0 = accepted). Printed by name through tp3g_intake_why. */
enum {
    TP3G_IR_OK = 0,
    TP3G_IR_NOTLINE,        /* the chunk is not a straight line move */
    TP3G_IR_SYNC,           /* a synchronized move (feed from the spindle) */
    TP3G_IR_TERM,           /* term_cond of the INTAKE record is not EXACT: the pilot is the declared exact-stop one-line section */
    TP3G_IR_NOTSTOP,        /* the chunk does not end the move and the section (seg_end and stop_end both 1) */
    TP3G_IR_NREG,           /* more or fewer than one region */
    TP3G_IR_BAND2,          /* the region carries a band 2 */
    TP3G_IR_S0,             /* the chunk does not start at +0.0 */
    TP3G_IR_MID,            /* a move end inside the chunk */
    TP3G_IR_FEED,           /* the queued feed is not finite and positive */
    TP3G_IR_LIMITS,         /* V, A or J of the region is not finite and positive, or the region does not start at the chunk */
    TP3G_IR_LEN,            /* the chunk is empty or not finite */
    TP3G_IR_MULTI,          /* the epoch has more than one INTAKE record (a program the pilot does not cover) */
    TP3G_IR_NOCFG,          /* no limit block is current (cfg_id 0) */
    TP3G_IR_PERIOD,         /* the stop period of the run is not the declared 24 */
    TP3G_IR_N
};

/* what the planner knows at the chunk: the words of the chunk, the queued INTAKE facts, the configuration identity */
typedef struct {
    uint64_t cseq, epoch, iseq;         /* chunk sequence, program epoch, INTAKE sequence (the queue identity) */
    uint64_t cfg_id;                    /* the limit block in force (Seg-I lim_cur) */
    uint64_t nintake;                   /* INTAKE records of this epoch seen by the planner so far */
    double s0, s1;                      /* chunk path interval */
    int nreg, nmid;                     /* regions, move ends inside the chunk */
    double reg_s0, reg_V, reg_A, reg_J; /* region 0 */
    double reg2_V, reg2_A, reg2_J, reg2_s0;   /* band 2 of region 0 (all 0 = none) */
    int is_line, is_exact, sync, seg_end, stop_end;   /* is_line: piece kind LINE; is_exact: term_cond == TC_TERM_COND_EXACT */
    double feed;                        /* the QUEUED feed (prog_feed of the INTAKE record), program units per second */
    int period;                         /* the stop period N of this run (24 only) */
} tp3g_iwords;

/* the cell: the row words, the queued feed and the immutable identity */
typedef struct {
    tp3g_row row;                       /* {s0, s1, V, A, J} word for word from the chunk (reg[0]) */
    double feed;                        /* tp3_ovr_mul(queued feed, 1.0): the exact helper at 100 % override */
    uint64_t cfg_id, epoch, iseq, cseq; /* identity: configuration, program epoch, INTAKE sequence, chunk sequence */
    uint64_t w[5];                      /* the five row words as 64-bit patterns (s0 s1 V A J) */
} tp3g_icell;

/* 0 = accepted (*cell filled), else a TP3G_IR_* code (cell untouched) */
int tp3g_intake_check(const tp3g_iwords *w, tp3g_icell *cell);
const char *tp3g_intake_why(int code);

/* the generator input for the cell: rows[0] / tab[0] = the row, in = the pilot's setting (period 24, composed 1, smooth 1, use_latch 1, m 1e-7, maxsteps TP3G_S7_UNBOUNDED,
 * feed = the queued feed). hmax / budget: values of t_win.c, from offline runs. in->winfn / winctx are
 * left to tp3g_run_windowed. */
#define TP3G_INTAKE_HMAX 1e4            /* s: a stop candidate is accepted iff sum(piece h) <= this */
#define TP3G_INTAKE_BUDGET 10000000L    /* 1 ms ticks per tick_max walk: accepted iff ticks <= this */
void tp3g_intake_secin(const tp3g_icell *cell, tp3g_row *rows, tp3g_k7row *tab, tp3g_secin *in);

/* the row file of the check-only run and of the file twin: header "s0<TAB>s1<TAB>V<TAB>A<TAB>J", then one row of C99 hex floats (exact).
 * tp3g_intake_read_row reads it back (hex or decimal) into rows[0] / tab[0]; 0 = ok, else -1. */
int tp3g_intake_write_row(FILE *f, const tp3g_icell *cell);

/* P2: the pure section-table builder. Not wired to the planner, the producer or RT; nothing above changes (the pilot check and the
 * rowF = NULL path stay as they were). Two parts:
 *  (1) tp3g_sec_rows: the row rule of the saved tables (K4/k4gen.py dump_rows / build_sections / section_rows): region k on
 *      [s0[k], s1[k]) in epoch path coordinates becomes a0 = max(s0[k] - origin, 0), a1 = min(s1[k] - origin, L), L = s_end - origin (binary64
 *      subtractions); the row is kept only if a1 > a0 (zero width dropped); V, A, J and F are copied word for word. Kind-agnostic: it is the
 *      offline oracle of the rule (blend rows included), never a live claim.
 *  (2) tp3g_secacc: the chunk accumulator for the first live multi-move exact-stop section. It takes the actual tp3_chunk words one chunk at a
 *      time, refuses everything outside the source-proven shape (LINE pieces and, L5a, whole BLEND pieces (below), band 1 only, one epoch,
 *      consecutive chunk seq, bit-contiguous
 *      s, a closing chunk with stop_end = seg_end = 1, piece.feed finite in (0, TP3_V_MAX]; from a rest authority, one region per
 *      chunk, valid move ends inside a piece allowed) and stages one row per
 *      region: region s1 = the next region's s0 in the chunk, or the chunk's s1; F = the chunk's piece.feed (the blend fmin feed, not the
 *      INTAKE record's). tp3g_secacc_finish applies (1) with origin = the first chunk's s0 and s_end = the closing chunk's s1, and writes the
 *      caller's rows / rowF only when the whole section is accepted (no partial output). rowF is meant for tp3g_secin.rowF, so the  fold
 *      (tp3g_feed_fold) stays the one place V meets F.
 * Bounded: TP3G_SEC_ROWS rows, caller-owned storage, no allocation, no I/O, no wait. Any refusal is sticky: the accumulator then refuses every
 * call with the first code until tp3g_secacc_init. tp3g_secacc_add names tp3_chunk, so it is declared only where tp3_ring.h is included first.
 *  corrections ( findings; still unwired, no live caller):
 *  F1  a section starts only from a stated rest authority (tp3g_sec_rest_authority): the epoch start (first chunk seq 0, as the planner's reset_epoch and
 *      RT's epoch reset number them, at the epoch's rest s) or the prior VERIFIED closing chunk (first chunk seq = its seq + 1, s0 = its s1).
 *      The first chunk must match that seq and that s0 bit for bit (REST). A seq of 0 alone never implies rest: with no authority, an invalid
 *      one, or an after-close authority, a seq 0 first chunk is refused like any other mismatch. The caller owns the authority's truth: it may
 *      name a closing chunk only after that chunk passed tp3_chunk_validate / tp3_piece_validate and was taken as the closing chunk.
 *  F2  a LINE chunk has exactly one region (nreg == 1; the planner's emit sets nreg = 1 for every LINE piece). The pure rule (1) keeps
 *      general multi-row input (parsed blend sections), unchanged.
 *  F3  the actual RT / checker / planner bounds: A in [TP3_A_MIN, TP3_A_MAX], J in [TP3_J_MIN, TP3_J_MAX], |s0|, |s1| <= TP3_S_MAX.
 *  F4  exact flag and move-end validity here (stop_end / seg_end 0 or 1, nmid 0 .. TP3_PIECE_MIDS, mid_s finite, strictly increasing inside
 *      (s0, s1)); the checksum, the geometry and the rest of the actual RT checks through tp3g_secacc_add_valid (below), which runs the
 *      actual tp3_chunk_validate and tp3_piece_validate (require = 1) before the core. A live builder takes chunks only through it.
 *  F8  move ends inside a LINE piece (the planner's same-feed collinear merges, tp3planner.c "the run grows") are legal: they add no row, no
 *      boundary and no stop. The move numbering is checked as RT's piece_link does for LINE pieces: the next chunk's iseq is the last move
 *      (iseq + nmid), + 1 after a seg_end chunk (ISEQ).
 *  L5a: a whole BLEND piece is accepted as the planner emits one (tp3planner.c blend emit: nreg = parts.n, feed = the fmin
 *      of the two moves' feeds, stop_end = seg_end = 0, u0 0.0): not as a section's first chunk (a blend cannot open an RT epoch, tp3chk.c),
 *      nmid 0 (0 .. TP3_PIECE_MIDS, a run of short lines), stop_end 0, seg_end 0, u0 +0.0 bit for bit, nreg 1 .. TP3_CHUNK_REGIONS; any other blend shape is KIND (no new code). Its
 *      iseq may also be the last move + 1 (the blend opens the next move: tp3chk.c:1356), never across a wrap. Arc, tap, band 2 and
 *      synchronized pieces stay refused. One row per blend region, F = the blend's own piece.feed.
 *  F5  the zero-width drop of (1) is kept (a region narrower than the rounding of s - origin becomes zero width and adds no row; contiguity
 *      holds); tp3g_secacc_finish reports the count of dropped regions in *ndrop, so a drop is never silent. No new feed floor. */
enum {
    TP3G_SB_OK = 0,
    TP3G_SB_ARG,            /* a NULL argument, or an output capacity below 1 */
    TP3G_SB_EPOCH,          /* the chunk's epoch is not the section's current epoch (an epoch change inside a section) */
    TP3G_SB_SEQ,            /* the chunk sequence is not the previous chunk's + 1 */
    TP3G_SB_KIND,           /* not a LINE piece and not a whole BLEND (L5a) that follows a first chunk (arc, tap, refused, none, other
                             * blend shapes): no live support claimed */
    TP3G_SB_SYNC,           /* a spindle-synchronized piece */
    TP3G_SB_BAND2,          /* a band 2 word is set */
    TP3G_SB_NREG,           /* a LINE with nreg not 1 (F2: as the planner's emit), or a BLEND with nreg outside 1 .. TP3_CHUNK_REGIONS */
    TP3G_SB_CHUNK,          /* chunk s0 / s1 not finite, |s0| or |s1| above TP3_S_MAX, or s1 <= s0 */
    TP3G_SB_GAP,            /* the chunk does not start bit-exactly where the previous one ended */
    TP3G_SB_REGION,         /* reg[0].s0 is not the chunk s0, or a region s0 not finite / not strictly increasing / not below the chunk s1 */
    TP3G_SB_LIMITS,         /* V, A or J not finite and positive, V above TP3_V_MAX, A outside [TP3_A_MIN, TP3_A_MAX], J outside [TP3_J_MIN, TP3_J_MAX] */
    TP3G_SB_FEED,           /* piece.feed not finite, <= 0 (the planner's 0 = outside 0 .. TP3_V_MAX) or above TP3_V_MAX */
    TP3G_SB_MID,            /* move ends inside the chunk not valid: nmid outside 0 .. TP3_PIECE_MIDS, or a mid_s not finite / not strictly increasing inside (s0, s1) */
    TP3G_SB_MIXED,          /* stop_end = 1 without seg_end = 1 (a stop that is not at a move end) */
    TP3G_SB_CLOSED,         /* a chunk after the closing stop_end chunk (extra closing chunk) */
    TP3G_SB_OPEN,           /* finish without a closing stop_end chunk (missing closing chunk) */
    TP3G_SB_FULL,           /* more than TP3G_SEC_ROWS regions, or more kept rows than the caller's capacity */
    TP3G_SB_EMPTY,          /* no row kept */
    TP3G_SB_ORDER,          /* tp3g_sec_rows: an s0 / s1 / V / A / J / F word not finite, s0 decreasing, or not s_end > origin (both finite) */
    TP3G_SB_REST,           /* F1: no valid rest authority, or the first chunk's seq / s0 is not the authority's */
    TP3G_SB_FLAG,           /* F4: stop_end or seg_end is not 0 or 1 */
    TP3G_SB_ISEQ,           /* F8: the chunk's iseq does not continue the previous chunk's move numbering (or would wrap) */
    TP3G_SB_INVALID,        /* F4: tp3g_secacc_add_valid: the actual tp3_chunk_validate / tp3_piece_validate refused (reason in .why) */
    TP3G_SB_N
};

/* F1: the rest authority a section starts from (the caller's statement; see above) */
enum { TP3G_REST_NONE = 0, TP3G_REST_EPOCH_START, TP3G_REST_AFTER_CLOSE };
typedef struct {
    int kind;                           /* TP3G_REST_EPOCH_START or TP3G_REST_AFTER_CLOSE; anything else is refused */
    uint64_t epoch;                     /* the epoch of the section */
    uint64_t seq;                       /* EPOCH_START: must be 0 (the epoch's first chunk); AFTER_CLOSE: the verified closing chunk's seq */
    double s;                           /* the rest s: the epoch's start s, or the verified closing chunk's s1 (finite, |s| <= TP3_S_MAX) */
} tp3g_sec_rest_authority;

typedef struct {
    int n;                              /* regions staged */
    int started;                        /* a first chunk has been taken */
    int closed;                         /* the stop_end chunk has been taken */
    int own;                            /* realtime plays this section itself (tp3_piece_own); set by its first chunk */
    int err;                            /* first refusal (sticky); TP3G_SB_OK while healthy */
    uint64_t epoch;                     /* the current epoch, set at init */
    uint64_t seq_first, seq_last;       /* the first and the last chunk seq taken (the section's identity) */
    uint64_t seq_next;                  /* F1: the first chunk's seq required by the rest authority */
    uint64_t iseq_last;                 /* F8: the last move of the last chunk taken (its iseq + nmid) */
    int seg_end_last;                   /* F8: the last chunk taken ended its last move (seg_end) */
    int why;                            /* F4: the tp3_chunk_reason behind TP3G_SB_INVALID (0 otherwise) */
    double rest_s;                      /* F1: the rest s the first chunk must start at (bit for bit) */
    double origin;                      /* the first chunk's s0 (= its reg[0].s0 = rest_s) */
    double s_end;                       /* the last chunk's s1 (the closing chunk's s1 once closed) */
    double s0[TP3G_SEC_ROWS], s1[TP3G_SEC_ROWS], V[TP3G_SEC_ROWS], A[TP3G_SEC_ROWS], J[TP3G_SEC_ROWS], F[TP3G_SEC_ROWS];   /* absolute s */
    int floor;                          /* a ring (slot = row number & (TP3G_SEC_ROWS - 1)); oldest row still needed, 0 unless the caller releases rows */
} tp3g_secacc;

/* (1): n in 1 .. TP3G_SEC_ROWS inputs; rows[0 .. *nout - 1] and rowF[0 .. *nout - 1] are written only on TP3G_SB_OK (validation and the kept
 * count come first); F = NULL: no feed column (rowF is then not written and may be NULL). n - *nout regions were dropped as zero width (F5). */
int tp3g_sec_rows(const double *s0, const double *s1, const double *V, const double *A, const double *J, const double *F, int n,
        double origin, double s_end, tp3g_row *rows, double *rowF, int cap, int *nout);
/* F1: start a section from the rest authority; TP3G_SB_OK, or ARG (a NULL accumulator) / REST (no or an invalid authority), which is then
 * sticky in the accumulator (every add and finish returns it until the next init) */
/* the next chunk starts TP3_S_FRAME lower (tp3_frame.h): the rows and the end go with it */
void tp3g_secacc_next_frame(tp3g_secacc *a);
int tp3g_secacc_init(tp3g_secacc *a, const tp3g_sec_rest_authority *rest);
#ifdef TP3_RING_H
/* the core: the shape and validity checks above, no checksum and no geometry (trusted input only: call it through tp3g_secacc_add_valid) */
int tp3g_secacc_add(tp3g_secacc *a, const tp3_chunk *c);
/* F4: the actual RT validation first, then the core. The expected seq and previous s1 are the accumulator's own (the rest authority for the
 * first chunk, else the last chunk taken + 1 / its s1), so the checksum, epoch, seq, contiguity, limits, band 2, flags, move ends and the
 * LINE geometry are checked by the same functions RT uses at adoption. A refusal there is TP3G_SB_INVALID (sticky, reason in a->why).
 * static inline: a translation unit that does not call it needs no tp3_ring.o at link (the tp3gen-file link has none). */
static inline int tp3g_secacc_add_valid(tp3g_secacc *a, const tp3_chunk *c)
{
    tp3_chunk_reason why;
    if (!a || !c || a->err != TP3G_SB_OK || a->closed || (a->started && a->seq_last == UINT64_MAX)) {
        return tp3g_secacc_add(a, c);   /* the core's own refusal: ARG, the sticky code, CLOSED or SEQ */
    }
    why = tp3_chunk_validate(c, a->started ? a->seq_last + 1u : a->seq_next, a->epoch, a->started ? a->s_end : a->rest_s);
    if (why == TP3_CHUNK_OK) {
        why = tp3_piece_validate(c, 1);
    }
    if (why != TP3_CHUNK_OK) {
        a->why = (int)why;
        a->err = TP3G_SB_INVALID;       /* sticky, as every core refusal */
        return TP3G_SB_INVALID;
    }
    return tp3g_secacc_add(a, c);
}
#endif
/* the section's rows (section-relative) and rowF; *ndrop (if not NULL) = regions dropped as zero section-relative width (F5); nothing is
 * written unless TP3G_SB_OK */
int tp3g_secacc_finish(const tp3g_secacc *a, tp3g_row *rows, double *rowF, int cap, int *nout, int *ndrop);
#endif
