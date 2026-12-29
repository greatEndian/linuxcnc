/* tp3g_handoff.h: the nRT multi-row hand-off of one closed P2 section (tp3g_secwire_sec) to the generator, and its file twin
 * OUT.rows (grammar TP3ROWS1). HELD CANDIDATE, NOT WIRED: no caller in tp3planner.c, tp3_prod.c, tp3gen-file.c or RT; the -g pilot path
 * (tp3_prod_post, run_section rows[1] / tab[1], tp3g_intake_secin, OUT.row, tp3g_intake_read_row, tp3_prod_run_file) is not changed by it.
 * It implements  design C1-C6 in their smallest isolated form; the live hook (C0 -G, the CAS / release protocol of tp3_prod_post, the
 * OUT.id keys, the planner loop_msg) waits for the actual binary publog proof ( PUBLOG-CAPTURE-CONTRACT.md) and is not here.
 *
 * O1: tp3g_secin.rowF / .ovr exist only under TP3G_WIN_RETRY. src/emc/tp3/Submakefile (cc10ecd53b) sets it on every producer
 * module, tp3planner.c and tp3gen-file.c; this header refuses to compile without it, so a build without the flag fails at compile time.
 * O2: tab[k] = rows[k] (s0 s1 V A J, section-relative, UNFOLDED), as the native case of record (tests/tp3/gen/t_win.c
 * load_native_table: ROWS[n] = TAB[n], ROWF[n] = F; mkin: rowF = ROWF, ovr = 1.0). The  fold (tp3g_feed_fold) stays inside
 * tp3g_run_section, the one place V meets F; the gate (tp3g_ig_init) sees the original rows (tp3g_win.h).
 *
 * Planned boundary, not observed rest: planned_rest_kind / planned_rest_s are the wire's rest authority (the epoch's s_base or a verified
 * closing chunk's s1). They are PLANNED path coordinates. No word here is an observed RT position, an RT rest, a runtime receipt or a motion
 * result; OUT.rows has no field for one and its reader refuses any other token.
 *
 * Lifetime and ownership (C3): the wire's section is valid only until tp3g_secwire_release / the next chunk / the next epoch. tp3g_ho_post
 * COPIES every identity word, the n rows and the n rowF words into the caller-owned box before it returns; the caller then releases the
 * wire's section (taken or refused: a refused section is LOST and counted, never queued, merged or shortened). No pointer into the wire
 * crosses into the box. Bounded: one slot, TP3G_SEC_ROWS rows, no allocation, no wait; the box is single-threaded here (the live hook adds
 * the producer's CAS / release protocol around the same copy).
 * Capacity (C4, fail closed, nothing changed on a refusal except one counter and .last): n outside 1 .. TP3G_SEC_ROWS, a non-finite or
 * out-of-range word, a slot still posted or taken, a lower epoch than the last accepted one, a section that does not follow the last
 * accepted one of its epoch, an epoch >= 2^22 (the producer's cap, tp3_prod.c run_section) or a section index k > TP3G_HO_K_MAX
 * (sid = tp3_job_encode(epoch, k), epoch * 1024 + 1 + k for k <= 1022). */
#ifndef TP3G_HANDOFF_H
#define TP3G_HANDOFF_H
#include <stdint.h>
#include <stdio.h>
#include "tp3g_secwire.h"
#include "tp3_jobid.h"                   /* the widened job number (non-RT) */

enum {
    TP3G_HO_OK = 0,
    TP3G_HO_ARG,            /* a NULL argument */
    TP3G_HO_BUSY,           /* a section is still posted or taken (one slot, no queue) */
    TP3G_HO_N,              /* n outside 1 .. TP3G_SEC_ROWS */
    TP3G_HO_IDENT,          /* identity words: rest kind, seq / iseq order, EPOCH_START with seq_first != 0, AFTER_CLOSE with seq_first 0,
                             * cfg 0, origin / s_end / planned rest s not finite or |.| > TP3_S_MAX, s_end <= origin, planned rest s != origin
                             * (bit for bit) */
    TP3G_HO_ROWS,           /* row words: not finite, rows[0].s0 not +0.0, a row not starting bit-exactly at the previous s1, s1 <= s0,
                             * V / A / J not > 0, the last s1 not s_end - origin (binary64, bit for bit) */
    TP3G_HO_FEED,           /* a rowF word not finite, not > 0 or above TP3_V_MAX */
    TP3G_HO_EPOCH,          /* the epoch is below the last accepted epoch (epochs only grow) */
    TP3G_HO_ORDER,          /* in the same epoch, seq_first is not above the last accepted section's seq_last */
    TP3G_HO_CAP,            /* epoch >= 2^22, or the section index of this epoch above 1022 (sid would reach the next epoch's range) */
    TP3G_HO_NONE,           /* tp3g_ho_done with nothing taken */
    TP3G_HO_GRAMMAR,        /* OUT.rows: a line that is not exactly the TP3ROWS1 grammar (reader), or an I/O error */
    TP3G_HO_NCODES
};

#define TP3G_HO_EPOCH_CAP (1ull << 22)  /* = tp3_prod.c run_section: cell->epoch >= (1ull << 22) is TP3P_AB_CAP */
#define TP3G_HO_K_MAX 0xFFFFFFFEu       /* = TP3_JOB_KMAX; sid = tp3_job_encode(epoch, k) */

/* one section as the generator takes it; every word copied from the wire's section (or read from OUT.rows) */
typedef struct {
    uint64_t epoch;
    uint64_t seq_first, seq_last;
    uint64_t iseq_first, iseq_last;
    uint64_t cfg_id;
    int planned_rest_kind;              /* TP3G_REST_EPOCH_START or TP3G_REST_AFTER_CLOSE: the PLANNED boundary, never an observed rest */
    double planned_rest_s;              /* = origin, bit for bit */
    double origin, s_end;               /* absolute planned s of the section's start and end */
    int n;                              /* rows; 0 = no section (a cleared job) */
    int own;                            /* realtime plays this section itself: its cells go out, no steps */
    uint32_t k;                         /* the section index in its epoch (live); 0 for the file twin */
    uint64_t sid;                       /* tp3_job_encode(epoch, k) (live); 1 for the file twin, as tp3_prod.c run_section with publish 0 */
    tp3g_row rows[TP3G_SEC_ROWS];       /* section-relative, unfolded */
    tp3g_k7row tab[TP3G_SEC_ROWS];      /* O2: tab[k] = rows[k] */
    double rowF[TP3G_SEC_ROWS];         /* the programmed feed of each row (mm/s), for tp3g_secin.rowF */
} tp3g_ho_job;

typedef struct {
    int state;                          /* 0 empty, 1 posted, 2 taken */
    int have_epoch;                     /* a section was accepted */
    int last;                           /* the code of the last tp3g_ho_post */
    uint64_t epoch;                     /* the epoch of the last accepted section */
    uint64_t seq_last;                  /* its seq_last */
    uint32_t next_k;                    /* the next section index in that epoch */
    uint64_t npost;                     /* sections accepted */
    uint64_t ndone;                     /* sections finished by the consumer */
    uint64_t nbusy;                     /* refused: BUSY */
    uint64_t ncap;                      /* refused: N, CAP */
    uint64_t nbad;                      /* refused: IDENT, ROWS, FEED */
    uint64_t norder;                    /* refused: EPOCH, ORDER */
    tp3g_ho_job job;
} tp3g_ho_box;

const char *tp3g_ho_why(int code);
/* clear everything (counters included) */
void tp3g_ho_init(tp3g_ho_box *b);
/* the words of one section: TP3G_HO_OK, ARG, N, IDENT, ROWS or FEED (in that order of checks) */
int tp3g_ho_check(const tp3g_secwire_sec *sec);
/* post one closed section: ARG, BUSY, the tp3g_ho_check code, EPOCH, ORDER, CAP, in that order; OK = copied (state posted). On a refusal the
 * box keeps every word except .last and one counter (ARG: no counter) */
int tp3g_ho_post(tp3g_ho_box *b, const tp3g_secwire_sec *sec);
/* the consumer: the posted job (state taken), or NULL when nothing is posted; valid until tp3g_ho_done */
const tp3g_ho_job *tp3g_ho_take(tp3g_ho_box *b);
/* the consumer finished the taken job: OK (state empty), ARG, or NONE when nothing was taken */
int tp3g_ho_done(tp3g_ho_box *b);
/* the generator input for the job (C5): rows / n / rowF from the job, ovr 1.0, every other field as tp3g_intake_secin (period 24, composed 1,
 * smooth 1, use_latch 1, m 1e-7, hmax / budget the intake's test bounds, maxsteps TP3G_S7_UNBOUNDED); feed = the largest rowF (not read under
 * rowF). OK, ARG (NULL) or N (n outside 1 .. TP3G_SEC_ROWS); *in is cleared first */
int tp3g_ho_secin(const tp3g_ho_job *j, tp3g_secin *in);
/* OUT.rows (C6), exactly:
 *   TP3ROWS1
 *   epoch <u64> seq <u64> <u64> iseq <u64> <u64> cfg <u64> planned_rest <EPOCH_START|AFTER_CLOSE> <%a> origin <%a> s_end <%a>
 *   n <n>
 *   n lines: s0<TAB>s1<TAB>V<TAB>A<TAB>J<TAB>F, each %a
 *   end
 * single spaces, "\n" endings, nothing after "end". The writer checks the job's words first (nothing is written for a refused job): OK, ARG,
 * the check code, or GRAMMAR (a write error). */
int tp3g_ho_write_rows(FILE *f, const tp3g_ho_job *j);
/* the exact reader: every line must be byte-equal to the writer's own printing of the values it parses (so a decimal or a non-canonical hex
 * word, an extra or missing blank, CRLF, a long or a missing line, an extra line after "end" are GRAMMAR); n is bounded before any row is
 * read; the words then pass the same checks as tp3g_ho_post. OK (k 0, sid 1, tab = rows), ARG, GRAMMAR or the check code; on any refusal
 * *j is cleared (n 0) */
#endif
