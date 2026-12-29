/* tp3g_cells.h (slice L1 of the notes INTEGRATION-DESIGN.md section 6): the pure nRT builder of the producer's cell carrier records from
 * one accepted hand-off job (tp3g_ho_job, tp3g_handoff.h). HELD CANDIDATE, NOT WIRED: no caller in tp3planner.c, tp3_prod.c, tp3gen-file.c,
 * the checker or RT; no ring, no shared memory, no stream, no stdio, no allocation, no wait. The -g pilot (tp3_prod.c put_cell_once) is not
 * changed by it.
 *
 * The record (TP3G_CELL_BYTES = 80) is the existing carrier format of the x1c case files and of the pilot: tp3_prod.c put_cell_once
 * (lines 519-528) builds it and x1_feed.h x1f_put_cell_m publishes it. Bytes 0-3: the u32 flip word X1F_NOFLIP (0xFFFFFFFF, restated
 * here as TP3G_CELL_NOFLIP: x1_feed.h is a host-only header of static functions); bytes 4-15: flip bit and epoch delta, 0; bytes 16-79:
 * eight words cseq, epoch, s0, s1, V, A, J, checksum, where cseq, epoch and checksum stay 0 here (x1f_put_cell_m writes them at publish:
 * cseq = the ring index + 1, epoch = xe, checksum = the FNV of words 0-6). One record per job row, in row order: s0 s1 V A J copied from
 * the row bit for bit, with NO arithmetic.
 *
 * Why the words are the absolute cell words (K-K): the rows are section-relative (s - origin). Only for the first section
 * of an epoch at origin +0.0 (bits) is s - origin = s for every row word, so only there are the rows the planner's chunk region words bit
 * for bit and the online cell floor (tp3chk.c:1035, s0 >= s_base - CHK_EPS) holds with s_base = the EPOCH_START rest s = origin. Every
 * other section (AFTER_CLOSE, k > 0, an origin that is not +0.0 bits, -0.0 included) is ORIGIN: no accepted rule translates rows or
 * entries by an origin ( K-K; online growth is, held).
 *
 * Checks, in this order; on ANY refusal nothing is written: no record and not *n (no partial publication):
 *   ARG     a NULL job, records or count, or cap < 1
 *   CAP     K-CELL: the job's n outside 1 .. TP3G_CELLS_CAP (= TP3_X1_CELLS 1024 since the notes, was 256: the cell ring;  K-CELL,  ">256 cells"), or n above
 *           the caller's cap. n is bounded before any row word is read.
 *   IDENT   the hand-off's identity rule (tp3g_handoff.c words, restated: it is static there): rest kind EPOCH_START or AFTER_CLOSE,
 *           seq_last >= seq_first, iseq_last >= iseq_first, cfg_id != 0, EPOCH_START with seq_first 0, AFTER_CLOSE with seq_first != 0,
 *           origin / s_end / planned rest s finite with |.| <= TP3_S_MAX, s_end > origin, planned rest s = origin bit for bit; plus the
 *           job's own words: tab[k] = rows[k] bit for bit, k <= TP3G_HO_K_MAX, and sid = epoch * 1024 + 1 + k with epoch below
 *           TP3G_HO_EPOCH_CAP (a posted job, tp3g_ho_post) or k 0 and sid 1 (the OUT.rows file twin, tp3g_ho_read_rows)
 *   ORIGIN  K-K: not (EPOCH_START, k 0, origin +0.0 bit for bit)
 *   ROWS    the hand-off's row rule (restated): rows[0].s0 +0.0 bit for bit (-0.0 refused), the last s1 = s_end - origin bit for bit (= s_end
 *           at origin +0.0: the exact last s1), every s0 / s1 finite, s1 > s0, V / A / J finite and > 0, each s0 = the previous s1 bit for
 *           bit (contiguity)
 *   RANGE   the checker's cell word predicate (tp3chk.c do_cell, lines 1029-1031, restated; RT's load_cell checks the same words) refuses a
 *           row that passed ROWS: |s0|, |s1| <= TP3_S_MAX, V <= TP3_V_MAX, A in [TP3_A_MIN, TP3_A_MAX], J in [TP3_J_MIN, TP3_J_MAX]
 *   FEED    the hand-off's feed rule (restated): a rowF word not finite, not > 0 or above TP3_V_MAX (the cells carry no feed; a job the
 *           hand-off would refuse is refused whole)
 * Not decided here: the last-cell mark (held: x1f_put_cell_m's last argument stays the publisher's), the publication order and
 * the happens-before against the chunk ring (L2), the epoch / xe / cfg words of the publish (alive, L2), the checker's seal and certificate
 * (tp3chk, unchanged). The checker's online-only predicates that need its state (the serial, the hash, xe, the cell count, closure, cfg per
 * epoch, cell_cert) are not restated. */
#ifndef TP3G_CELLS_H
#define TP3G_CELLS_H
#include <stdint.h>
#include "tp3g_handoff.h"               /* tp3g_ho_job; refuses to compile without -DTP3G_WIN_RETRY */
#include "tp3_x1_shm.h"                 /* TP3_X1_CELLS: the cell ring depth (layout only, no code) */

#define TP3G_CELL_BYTES 80              /* one carrier record: 16 control bytes + 8 words */
#define TP3G_CELLS_CAP 2048             /* K-CELL: at most one ring of cells per section (TP3_X1_CELLS = TP3_X1_WIN = 2048; 256 -> 1024; 1024 -> 2048, k77 1467 rows) */
#define TP3G_CELL_NOFLIP 0xFFFFFFFFu    /* = x1_feed.h X1F_NOFLIP: no mutant bit flip */
#define TP3G_CELLS_EPS 1e-9             /* = tp3chk.c CHK_EPS (line 78): the cover tolerance at the table end */

_Static_assert(TP3G_CELLS_CAP == TP3_X1_CELLS, "K-CELL is the cell ring depth");
_Static_assert(TP3G_CELLS_CAP <= TP3G_SEC_ROWS, "a job holds at least TP3G_CELLS_CAP rows");
_Static_assert(TP3G_CELL_BYTES == 16 + 8 * 8 && sizeof(double) == 8, "the carrier record is 16 control bytes and 8 words of 8 bytes");

enum {
    TP3G_CE_OK = 0,
    TP3G_CE_ARG,            /* a NULL argument, or a capacity below 1 */
    TP3G_CE_CAP,            /* n outside 1 .. TP3G_CELLS_CAP, or above the caller's capacity */
    TP3G_CE_IDENT,          /* an identity word of the job (see above) */
    TP3G_CE_ORIGIN,         /* K-K: not the first section of its epoch at origin +0.0 */
    TP3G_CE_ROWS,           /* a row word: -0.0 / non-finite / order / contiguity / the last s1 */
    TP3G_CE_RANGE,          /* a row word outside the checker's cell ranges */
    TP3G_CE_FEED,           /* a rowF word */
    TP3G_CE_N
};

const char *tp3g_ce_why(int code);
/* the n = j->n records of the job into rec[0 .. n - 1] and *n, only when every check passed (TP3G_CE_OK); else the code and nothing written */
int tp3g_cells_of_job(const tp3g_ho_job *j, unsigned char (*rec)[TP3G_CELL_BYTES], int cap, int *n);
/* 1 when n is in 1 .. TP3G_CELLS_CAP and each of the n records at rec (TP3G_CELL_BYTES apart) has the carrier's control words (flip word
 * TP3G_CELL_NOFLIP, bytes 4-31 and the checksum word 0) and passes the checker's word predicate (tp3chk.c:1029-1031: finite, |s| <= TP3_S_MAX,
 * s1 > s0, s0 == the previous record's s1, V >= 0, A > 0, J > 0 and the TP3_V_MAX / A / J ranges); else 0 (NULL, n out of range: nothing read) */
/* tp3chk.c:1365 restated: 1 when n >= 1 and the first record's s0 <= s0 and the last record's s1 >= s1 - TP3G_CELLS_EPS (the checker's
 * `covered` of a chunk [s0, s1) by the cells of the epoch: one section per run, K-ONE); else 0 (NULL, n < 1 or above TP3G_CELLS_CAP, NaN) */
#endif
