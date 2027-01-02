/* tp3_prod.c: M3b W1 pilot: the nRT producer of the first moving section. See tp3_prod.h for the two entry points and the one event order.
 *
 * What it is: the real planner chunk (accepted by tp3g_intake_check) becomes ONE generator row; tp3g_run_windowed (N = 24, composed stops, smooth 1, the
 * native case of record) runs it with online window release; the released stream and branch rows are composed into X1 entries exactly as the offline case
 * writer (tests/tp3/gen/native_case.py compose_case) does, and published into Seg-C with the carrier of x1_feed.h (x1f_put_entry_k, x1f_put_cell_m), the
 * discipline of s0_pub.c. RT, the checker and the generator are unchanged.
 *
 * THE EXISTING CONTRACTS IT UPHOLDS (names, not new ones):
 *   steps_hb  (Seg-I producer-counter block, tp3mod hb_timeout 1 s, tp3mod.c:698-699): the producer thread beats it at least every TP3P_BEAT_NS from its own
 *             loop, in the idle loop, in every capacity wait and in every publish call; it is beaten by this thread ONLY, so a stuck producer is a stopped
 *             heartbeat (RT faults: time lost, never a limit). During LOCAL GENERATION the beat is called per released window (every 24 steps of the stream),
 *             not inside the generator: a window that computes for more than 1 s is a heartbeat fault by design (the test bounds hmax / budget keep it far
 *             below; production bounds are, open).
 *   chunk_hb  (the planning loop, H22): untouched. The generator never runs on the planner thread: tp3_prod_post is a copy and a release store.
 *   epoch change: before every cell, entry and every wait poll the producer re-reads the program epoch (Seg-I rt_epoch), the configuration (lim_cur) and the
 *             stream epoch xe (Seg-S x3_ctl.xe). Any change ends the section (TP3P_AB_EPOCH): nothing more is published into a newer epoch, the entries already
 *             published belong to the old xe that RT / the checker flush. Never an attempt to continue.
 *   abort / quit: SIGTERM sets the planner's quit; tp3_prod_stop raises quit_flag, every wait polls it (TP3P_AB_QUIT).  (corrects ): the
 *             join is NOT bounded by one poll plus one window. : after ANY abort (EPOCH, WAIT, CAP, CHUNK, QUIT, GEN) the sinks set gen_stop and the
 *             windowed run stops at its next window head; the join waits for that window. The generation itself is bounded only by the
 *             generator's own bounds (the  progress guard, hmax, budget). To keep the heartbeat truthful the sink beats steps_hb BEFORE it returns on an
 *             earlier abort (sk_stream, sk_branch), so a lawful abort is not an hb_stale fault by itself; a single window that computes for more than hb_timeout 1 s
 *             still is, by design.  (production) must supply a cancel hook or a production bound on generation time; none is claimed here.
 *   stored stops: the stored stop of every released window travels inside the entries (stops[k + 1] of compose_case); the producer never releases a row that
 *             the window gate did not release (it only reads what the sink is given), and a stopped run publishes its proved prefix without LAND.
 * NO UNCHECKED BUFFER, NO LOCK OVER A WAIT: every array is sized at init and every index is tested before use (TP3P_AB_CAP on any excess); the only shared
 * state is lock-free (atomics, the rings); there is no mutex anywhere in this file; a wait holds nothing but its own stack.
 * BOUNDED WAITS: a capacity wait ends after TP3P_WAIT_NS without consumer progress (cons of the steps ring unchanged) with TP3P_AB_WAIT; all other waits are
 * single polls. The generator itself is bounded by its progress guard, hmax and budget.
 *
 * Nothing here is RT: user space, libc and stdio allowed, but stdio and file writes are kept OFF the publish path (trace in memory, files written at stop),
 * because the heartbeat steps_hb depends on this thread. The RT-log drain (OUT.x1l / .x3p / .spl, what s0pub wrote) runs on a second thread that does not
 * beat. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>
#include <math.h>
#include <pthread.h>
#include <sys/mman.h>
#include <ucontext.h>
#include <time.h>
#include <errno.h>
#include <sys/stat.h>                   /* lstat, the freshness probe of the output prefix */
#include <sys/types.h>                  /* RTFRESH.txt witness (key_t, pid_t) */
#include <sys/ipc.h>
#include <sys/shm.h>                    /* shmget / shmctl IPC_STAT of the Seg-S segment (read only) */
#include <unistd.h>                     /* getpid */
#include "rtapi.h"
#include "hal.h"
#include "tp3_shm.h"
#include "tp3_ovr.h"
#include "tp3_k7rup.h"                  /* the proved non-binding bound keeps the legacy cap (R_use = 1.0) */
#include "x1_feed.h"
#include "tp3g_win.h"
#include "tp3g_stream7.h"             /* tp3g_s7_pump */
#include "tp3_keep.h"                   /* the newer-latch rule shared with tp3_x1.c */
#include "tp3g_cells.h"                 /* the job (tp3g_handoff.h) and its cell records; before tp3_prod.h, which declares tp3_prod_post_job only after it */
#include "tp3_prod.h"
#include "tp3_hrule.h"                  /* the 2^-200 s piece floor */
#include "tp3_live_lead.h"              /* tp3_old_lead_limit, the one definition of the lead cap */
#include "tp3chk_eval.h"                /* chk_win_w, CHK_P2_T: the edge window and lookahead the open coverage words are computed with */
#include "tp3g_msg.h"
#include <stddef.h>                     /* offsetof (run_reset); it takes a blank line, so no line below moves */
/*  O2R + : the step and branch arrays are fixed RINGS, so no section length bounds them; the piece pool holds the LIVE pieces only
 * (pool_compact), sized by the producer-internal Lemma P bound, never by an observed run.
 *   PR_RS:   step rows kept: the live window [next, nstep). A publishable entry has key - k <= TP3_X1_CAP2 + 1 (ntail + bn <= CAP2); the creep writes up to
 *            TP3G_CREEP_MAX + 1 stream rows before their stops (tp3g_section.c). CAP2 + CREEP_MAX + 3.
 *   PR_RB:   branch rows kept [bfloor, nbr): bfloor = the last row with key <= next; PR_RS + 1.
 *   PC_LIVE: Lemma P with PR_RS. After a try_emit at most one branch row has key > next, and then the only live step is nstep - 1. Before the HEAD a parented
 *            X4 run keeps TWO branch rows (keys 0 and k1), so live + n <= TP3_X1_CAP1 * PR_RS + 2 * TP3_X1_CAP2.
 *   PC_POOL: 2 * PC_LIVE, so every compaction leaves >= PC_LIVE free. TP3P_TEST_PLANT_PC_POOL and TP3P_TEST_PR_RS are TEST-ONLY overrides, never set in a
 *            product build. A full ring is refused (TP3P_AB_CAP), never overwritten. */
#define PR_RS ((long)TP3_X1_CAP2 + TP3G_CREEP_MAX + 3)
#define PR_RB (PR_RS + 1)
#define PR_S(c) ((size_t)((c) % PR_RS))
#define PR_B(b) ((size_t)((b) % PR_RB))
#define PC_LIVE ((size_t)TP3_X1_CAP1 * (size_t)PR_RS + 2u * (size_t)TP3_X1_CAP2)
#define PC_POOL (2u * PC_LIVE)
_Static_assert(PR_RS == 2515 && PR_RB == 2516 && PC_LIVE == 41264u && PC_POOL == 82528u, "ring sizes (Lemma P with PR_RS)");
_Static_assert((uint64_t)PC_POOL <= 0xFFFFFFFFull, "physical offsets step_po / bpo exact in uint32");
_Static_assert(TP3G_PG_ROWS == TP3G_CREEP_MAX, "the progress window is the creep bound");
/* high-water marks and publication holds of the process, printed at exit (stderr); read by nothing else */
static long pr_hw_step, pr_hw_br, pr_last_nstep;
static unsigned long long pr_pub_holds;
static void pr_ring_report(void)
{
    fprintf(TP3G_ERR, "tp3_prod: TP3_RING_HW hw_step %ld limit %ld hw_br %ld limit %ld pub_holds %llu last_nstep %ld\n",
            pr_hw_step, (long)PR_RS, pr_hw_br, (long)PR_RB, pr_pub_holds, pr_last_nstep);
}
#define REC_MAX (136u + 16u * (TP3_X1_CAP1 + TP3_X1_CAP2))
/* the generator's capture arrays: the sizes of the native case of record (tests/tp3/gen/t_win.c) */
#define CAP_PC 20000
#define WIN_EV 100000
#define WIN_CS 20000
#define WIN_CC 60000
#define WIN_TOK 300000

typedef struct { double j, h; } pc_t;
_Static_assert((uint64_t)PC_POOL <= (uint64_t)SIZE_MAX / sizeof(pc_t), "pool allocation size in size_t");
typedef struct { uint64_t seq, t_mono, t_raw, tick, kind, a, b, c; } ev_t;
typedef struct { tp3g_icell cell; uint64_t chunk_prod, ev_chunk; } job_t;

typedef struct {
    unsigned char rec[REC_MAX];
    uint64_t g, id[3];
    uint32_t flags;
} batch_entry;

/* The writer keeps the actual encoded incumbent entries across pool
 * compaction and run_reset. A grid alias cannot authenticate a row. */
#define FIFO_ROWS (TP3_X1_RING + TP3_X2_PQ + TP3_X4_FIRST_MAX + TP3_X4_K1)
typedef struct {
    batch_entry entry;
    uint64_t xe, sid, w4, cserial;
    double end[3];
    unsigned charge;
} incumbent_row;
/* A proposed SID can reuse a grid of the playing SID. Retire a bank
 * only when neither the report nor this job needs that owner. */
static struct {
    uint64_t xe, sid;
    incumbent_row rows[FIFO_ROWS];
} fifo_bank[4];

/* Selected before shared-memory attachment and producer thread creation. */
static enum tp3_product_role product_role;
static int exact_period_role;

void tp3_prod_select_role(enum tp3_product_role role, int exact_ns)
{
    product_role = role;
    exact_period_role = exact_ns;
}

static int role_period_ok(uint64_t period)
{
    if (product_role == TP3_ROLE_E3) return period == 125000u;
    return period == 333333u ? exact_period_role : !exact_period_role;
}
static struct {
    uint64_t report[TP3_X4R_END+1], origin[16], history[8];
    uint64_t g, parent_pub, submitted;  /* submitted: the parent's frontier at the claim */
    long long deadline_ns;
    double seam[3], prior, vlim;
    int bridge_row;
    unsigned gap;
    batch_entry catchup[TP3_X4_FIRST_MAX - 1u - TP3_X4_K1];
    /* first = the T7 origin of the claimed latch; seen / last = the newest
     * latch count the claim has been kept past, and its history words. */
    uint64_t first, seen, last[8];
    /* how far the claim got and its last reserve refusal (text only). */
    int batched, pinned, logged;
    unsigned reserve_why;
    uint64_t reserve_a_g, reserve_g, reserve_ticks, reserve_period, reserve_frontier;
} join;
/* private publish queue of the steady parent run; one extra slot takes the batch that overflows or ends the queue */
#define TP3P_Q 5
#define IN_KEEP 256u        /* grids whose row a run remembers: the planner is TP3P_Q queued batches, one block and realtime's lead ahead of the machine, about 110 */
typedef struct {
    int publish;                        /* 1 = Seg-C writes (live); 0 = rows to files only */
    FILE *fs, *fb;                      /* row files or NULL */
    uint64_t xe, sid, epoch, cfg, chunk_prod;
    const tp3g_win *win;
    tp3g_row row;
    int abort_why;
    long nstep, nbr, next, nb, win_seen;
    long bfloor;                        /* the oldest branch row still read (the last with key <= next) */
    int gen_stop;                       /* abort_why || restart_wait as the sinks last saw it: the windowed run stops at its next head */
    size_t npool;                       /* LOGICAL pieces stored in the section (step_off / boff are logical offsets, as before O2R) */
    size_t nphys;                       /* O2R: PHYSICAL fill of pool (live pieces after the last compaction, then appended) */
    pc_t *pool;
    uint64_t *step_off;                 /* 64 bits, a long section passes 2^32 pieces */
    uint16_t *step_n;
    long *bkey;
    double *bx, *bv, *ba;
    uint64_t *boff;
    uint16_t *bn;
    uint32_t *step_po, *bpo;            /* O2R: physical pool offsets of step c / branch row b (valid for live items only) */
    double sx, sv, sa;
    int head_done;
    long entries;
    uint64_t hash, shash;
    uint64_t bhash;                     /* bkey v1: FNV-1a 64 over the accepted branch keys (int64, 8 bytes little-endian each), in call order, both modes */
    long bgap;                          /* bkey v1: largest bkey[b] - bkey[b-1] (b >= 1); the static stop age bound is bgap - 1 */
    int land, zero_end;
    uint64_t submitted_g, gap_refused_latch;
    unsigned first_gap, bank;
    long long gen_start_ns, first_work_ns;
    double composed_end[3]; /* chained from HEAD, ignoring approximate STEP anchors */
    uint64_t batch_head[TP3_X1_PRECW]; /* at most one HEAD in a whole batch */
    unsigned buffered, reserved, published;
    uint64_t cut_prod, cut_upper, cut_ack, cut_period, sent_end;
    int cut_active;
    int head_published, restart_wait;
    uint64_t follow_ns, follow_hash, follow_grid, pending_grid;
    int recover; /* generate at the executed non-LAND frontier of this job */
    uint64_t incumbent_sid;
    /* (the job path only; 0 / NULL on the -g pilot path, set by run_reset's memset): the job's validated cell records, published at the HEAD */
    const unsigned char (*cells)[TP3G_CELL_BYTES];
    int ncells;
    int open;                           /* the open-prefix run (what is known of the job itself: hjob.taken, hjob.cells_out) */
    int stand;                          /* the generator is to stand for one step (open_grow) */
    int at_rest;                        /* the generator asks for rows while at rest on the end of its rows: how many it has */
    int drive, later; int all, block, in_on, view, lo, fgen, hr[IN_KEEP]; uint64_t dry_g; double se[IN_KEEP]; long long in_g; double in_n, in_ms, stop_x; uint64_t in_s; long rs_n, rs_near, rs_rate, cbase; int fr_due; int zc, leg, gclosed, leg_go;       /* next row to look at for a mark; rows up to the next planned stop (0 = none seen); what the generator sees as closed; rows up to the stop just left */ double leg_at;      /* the word of the planned stop on which the last step has to end */ uint32_t comp_fr;    /* tp3_frame.h: cbase = the steps built before the generator went on in the next frame; fr_due = it does so now; comp_fr = the frame (mod 64) of composed_end. : open_drive's count; pairs that waited for more of the path. all = every row of the closed job is handed to the generator; block = steps of a block; in_* = what realtime has taken in (open_reach); hr = the row in which each of the last grids starts; stop_x = the end of the last stored stop; dry_g = the last step that was out when the run waited at rest for more path; view = the generator sees a copy of the rows (view_job: a feed change, a restart), lo = the job row that is its row 0, fgen = the generator's floor, counted from there; se = the end of the stored stop of each of the last grids; rs_* = counts for REACH_SUM */
    long cells_pub;                     /* cells in the cell ring */
    /* v15: the job-start X4 snapshot (live publish only; all 0 on the -n / file-twin path, which keeps the legacy grammar and the 1.0 generation input) */
    int x4on;                           /* the record and identity words below are written with every entry */
    uint64_t x4w4;                      /* header word 4 = latch count << 16 (attempt 0) */
    uint64_t x4id[3];                   /* W1069 cfg, W1070 canonical job sid, W1071 record digest */
    uint64_t x4rec[TP3_X1_PRECW];       /* the HEAD's publication record */
    uint64_t x4g0;                      /* 1 at canonical start, actual attested parent g at a PLAY suffix */
    uint64_t x4seam[3];                 /* exact RT-attested x/v/a words; never reconstructed from a command */
    double parent_scale, parent_vlim;
    double old_to;  /* as far as this they stay the ceiling after a lowering, in the numbers of the rows (tp3g_section.h) */
    int bridge_row; /* one-based index of the above-cap seam */
    double x4s, x4vlim;                 /* the applied scale (the latch's net) and the latch's vLimit (0 = none) */
    int moving;                         /* born as a moving replacement: runs as a coroutine */
    int refilled;                       /* an adopted run has published at least one refill batch */
    uint64_t bridge_end_g;              /* first own grid ending at or below this run's own cap (bridged runs) */
    int x4_site;                        /* the source line of this run's last TP3P_AB_X4 return, for the cancel-release line */
    long long bt_start, bt_end;         /* diagnostic only: this batch's build start / end (monotonic ns) */
    long long bt_cand0, bt_cand_end;    /* diagnostic only: candidate-service total at build start / build end */
    int op_seen;                        /* an operator / stop-progress cause was seen and PLAY has not been seen since */
    uint64_t late_cnt0;                 /* RT FOLLOWS_LATE count at this run's live start */
    uint64_t gen_w;                     /* RT's generation-flux word (even) at the moment this run's xe was taken; alive requires it unchanged (live runs only) */
    /* queued rows are encoded only; hash / entries / fifo_bank / composed_end / bridge_end_g move on commit_rows */
    unsigned q_n[TP3P_Q + 1], q_head, q_count, committed;
    uint64_t q_xe, q_cfg, q_sid, q_w4;
    int q_hold, q_end;                  /* q_hold: the pump saw a refusal, only the blocking path goes on; q_end: drain at run end */
    long long q_bs[TP3P_Q + 1], q_be[TP3P_Q + 1], q_gen[TP3P_Q + 1];
    int bt_q;                           /* B1: the record is of queued slot bt_slot */
    unsigned bt_slot;
    long long pump_last_ns, pump_gap_max_ns, pump_ns, bt_pump, bt_gap, pump_deny_ns;
    unsigned pump_calls, bt_calls, q_calls[TP3P_Q + 1], qm_why; long bt_c6[6], q_c6[TP3P_Q + 1][6], last_c6[6];  /* the per-batch counters of the stream result (blk_try, blk_acc, blk_hb, tgt_calls, bis_calls, pp_calls): this batch, per queued slot, at the last batch */  /* s7_run entries per batch (running / of the last boundary / per queued slot); qm_why = the q_may site that refused this batch (0 = queued) */
    long bt_s1[S1_NVB], q_s1[TP3P_Q + 1][S1_NVB], last_s1[S1_NV];   /* Stage 1 (read-only): the per-batch vector of the stream result's counters (this batch, per queued slot, and the snapshot at the last batch); cleared by run_reset like last_c6 */
    /* applied_latch = the newest latch count this publication's rows were generated for (W4 >> 16 stays the HEAD's); hash_pub / ent_pub =
     * hash / entries before the batch commit_rows is committing (= the published rows only while that batch is still unpublished); refold = this
     * generation appends to the parent's publication (no HEAD, no pin, no cut) */
    uint64_t applied_latch, hash_pub;
    long ent_pub;
    int refold;
    long pub_base;                      /* rows the publication already held when this re-fold started */
    unsigned char rec[REC_MAX];        /* from here to the end NOT cleared by run_reset; each byte is written in this run before it is read (buffered, q_count / q_n, the copy length, len). No other field goes below */
    batch_entry batch[TP3_X4_FIRST_MAX];
    batch_entry q[TP3P_Q + 1][TP3_X4_BATCH], stash[TP3_X4_FIRST_MAX];
} run_t;

/* every TP3P_AB_X4 return of a run goes through here (producer thread only) */
#define X4_AT(r) ((r)->x4_site = __LINE__, TP3P_AB_X4)

static tp3_seg_i *segi;
static tp3_seg_c *segc;
static tp3_seg_s *segs;
static tp3_seg_s_rt *srt;
static int seg_s_id = -1, comp = -1, nofeed_mode, live_mode;
static pthread_t thr, dthr;
static int thr_ok, dthr_ok;
static _Atomic int quit_flag, drain_quit, job_state, finished;     /* job_state: 0 empty, 4 filling, 1 posted, 2 running, 3 done */
static job_t job;
/* the n-row job slot, behind the same job_state protocol (one section per run). job_kind 2 = the slot holds a job (written before the release store
 * of job_state 1, read after its acquire load); 0 = the -g pilot path, which never reads the slot */
/*  ring slice 3 (SCRATCH): the job's row store and cell store are rings (slot = row number & mask). At most TP3P_ROWCAP rows are resident (the RT
 * window of TP3_X1_WIN cells frees 4 at a time). hjob.tail = the producer's floor: written by the producer only (release), read by the planner (acquire) before it
 * writes a slot. avail: written by the planner (release) after the row words; closed: after the last avail. */
#define TP3P_RM(k) ((unsigned)(k) & (TP3G_SEC_ROWS - 1u))
#define TP3P_RH(k, head) TP3P_RM(k)
#define TP3P_WM(k) ((unsigned)(k) & (TP3G_SEC_ROWS - 1u))     /* the slot of a WRITE: no resident window to check */
#define TP3P_ROWCAP ((int)TP3_X1_WIN - 4)
_Static_assert((TP3G_SEC_ROWS & (TP3G_SEC_ROWS - 1)) == 0 && TP3G_CELLS_CAP == TP3G_SEC_ROWS, "ring index mask");
#define TP3P_OG ((unsigned)FIFO_ROWS)   /* the producer's own step list for the machine's row: start x of each published grid */
typedef struct { tp3g_ho_job j; uint64_t chunk_prod, ev_chunk, ev_post; int ncells; unsigned char cells[TP3G_CELLS_CAP][TP3G_CELL_BYTES]; tp3_rp_row rowR[TP3G_SEC_ROWS]; int rowR_on; int open, nfinal; _Atomic int avail, closed; uint64_t rowq[TP3G_SEC_ROWS], rowi[TP3G_SEC_ROWS];
    uint8_t rowz[TP3G_SEC_ROWS];    /* 1 = a planned stop inside the job at this row's end */
    _Atomic int tail, fholder; int mrow, elast, by_rows, taken, cells_out; uint64_t cq0; uint64_t og_g[TP3P_OG]; double og_x[TP3P_OG]; uint32_t og_f[TP3P_OG];   /* og_f = the frame og_x is in. : floor, its holder, machine row, step list; of an open job, whichever run it is: taken = closed and every row taken over, cells_out = cells sent so far (0: the HEAD has not sent them yet) */
    uint64_t bh_open, bh_close, bh_prod, hd[TP3G_SEC_ROWS];                   /* the planner's digest, its value at the close, the producer's; hd = the digest of a start record (TP3_X1_PR_ROWS) over all rows up to this one */
    double ws1; uint32_t wf, fr; uint64_t fq, fc_sid[4], fc_g[4]; unsigned nfc;     /* THE ZERO POINT OF A LONG PATH GOES ALONG (tp3_frame.h). ws1, wf: the end of the last row taken over as it came, and its frame; fr: the frame of all
                                         * positions of this job here (rows, s_end) and of every step built from now on; fq: the chunk of the first row that came in frame fr; fc: the last changes of fr, each behind step fc_g of publication fc_sid */
} hjob_t;   /* rowR = the private |r'| bound and the factor of the slider of each row of the copied job (producer thread reads it only after the job_state release) */
static hjob_t hjob;
#define RR_LO(v) ((void)0)
static int job_kind;
static int job_cell_mark;       /* Last cell of this posted job actually released with the mark. */
static run_t *run;
static tp3p_res result;
static ev_t *trace;
static _Atomic uint64_t ev_next, ev_drop;
static _Atomic uint64_t tr_rel;                  /* trace rows the one consumer wrote and released (index of the last one); slots below tr_rel + 1 - MAX are free */
static char outp[1024];
int tp3_prod_prio;                      /* see tp3_prod.h */
long long tp3_prod_override_ns;         /* see tp3_prod.h */
static long long t_hb;
static x1f_xcarry xcy;
static uint64_t last_credit_report, last_credit_ack, last_credit_xe;
typedef struct {
    tp3g_secws *ws;
    tp3g_win *win;
    tp3g_winres *wres;
    tp3g_seccap capture;
    tp3g_k7pc *gate;
    run_t r;
    tp3p_res outcome;
    void *stack;
    ucontext_t continuation;
    int state; tp3g_ringwin rw;         /* PRIVATE_* of this generation's coroutine; the window of its table (tp3g_tab.h) goes with it */
} generation;

enum { GEN_STACK_BYTES = 8 * 1024 * 1024 };
/* two generation objects with ROLES, swapped at each adoption.
 * parent = the publication that is current for this job (run is always &parent->r);
 * spare = the only one that can host a new candidate. Both have their own guarded
 * stack. All publishing runs on the driver context (the producer thread's own stack);
 * every switch is driver <-> one generation, never generation <-> generation. */
static generation gens[2];
static generation *parent = &gens[0], *spare = &gens[1];
static generation *cur = &gens[0];      /* the generation whose coroutine is executing */
static ucontext_t driver;
static void *driver_stack;
enum { PRIVATE_IDLE, PRIVATE_GENERATING, PRIVATE_BATCH, PRIVATE_ADOPTED, PRIVATE_REFILL, PRIVATE_PUMP,
       PRIVATE_CANCEL, PRIVATE_DONE, PRIVATE_FAILED };
static uint64_t adopted_sid;
/*  (P, period >= 1 ms only): re-fold of the not yet published rest of the playing section inside the SAME publication. refold_cut: the
 * superseded generator of the parent run has not returned yet (its private rows must no longer reach the row bank). */
static int refold_cut;
static const run_t *refold_src;    /* non-NULL only while refold_route builds a re-fold: the run it appends to */
static unsigned long long refold_try;
static struct {
    uint64_t sid, latch, S, x[3];       /* sid / latch / S also name the last attempt: a failed one is not repeated at the same frontier */
    double scale, vcap, head_scale, head_vlim;
    int bridge_row;
    long long t0, cpu0, cpu_us;         /* cpu_us: thread CPU time of the attempt's generation (the live cost; diagnostic only) */
} rf;
static struct { uint64_t sid, latch; int line; } refold_said;   /* one refusal line per (publication, latch, site) */
/* refold_no = a latch this publication can never serve (the ordinary late path takes it, "applies at next job");
 * refold_rest = back-off after a discarded attempt: the same latch is tried again only from grid `next` on */
static struct { uint64_t sid, latch; } refold_no;
static struct { uint64_t sid, latch, next; unsigned n; } refold_rest;
#define REFOLD_REST_G 32u               /* grid ms after the first discard (4 batches); twice that after every further one */
/* A dragged slider brings a new value every few ms. A try to take it over needs about as much time as the motion it brings, and it throws away what is calculated behind the last
 * published row. Values that follow each other fast would use up all prepared motion, and the axes would stop. So, with less than a full stock, a finished batch goes out first and the
 * newest value is taken behind it, and only while the time left pays for the try and for the batch that has to follow. Behind a full stock nothing changes */
#define REFOLD_FULL_NS 26000000LL       /* a full stock: from the played place to the last published row; without a change it is 27 to 35 ms */
#define REFOLD_OUT_NS 3000000LL         /* a batch is out two servo cycles and so long before its first row is due: the checker judges it first */
#define REFOLD_LEAST_NS 12000000LL      /* no try behind a batch with less time than this: a stock as small as that is still being built up */
static long long pace_try, pace_batch;  /* ns: the largest time of the latest tries and of the latest ordinary batches, an eighth less with each one */
static long long put_off_at;            /* since when newer values wait for more stock; 0 = none does */
static long long took_at;               /* the begin of the last take-over */
static void pace_note(long long *most, long long ns)
{
    const long long less = *most - *most / 8;
    *most = ns > less ? ns : less;
}
static int stock_full(const run_t *r, const uint64_t *w)
{
    return (long long)(r->submitted_g * 1000000u) - (long long)w[TP3_X4R_T_NS] >= REFOLD_FULL_NS;
}
/* the newest latch that could not be served because the parent's
 * deceleration bridge is unfinished or a row bank / checker chain is not free.
 * admit_tick = the first report tick at which neither blocks (0 = still blocked):
 * T7 = 32 ms of a held latch counts from it. latch_tick stays RT's raw word and is
 * only logged. first = the oldest latch count this hold superseded from. A latch
 * that was never blocked is not recorded and keeps its own latch tick. */
enum { HOLD_NONE, HOLD_BRIDGE, HOLD_BANK, HOLD_CHAIN, HOLD_OPEN };
static struct {
    uint64_t xe, latch, latch_tick, admit_tick, first;
    int late;                   /* past its T7 window, kept for late takeover */
} held;
/* oldest late / unserved latch, for the raw-latch-to-takeover line. Text only. */
static struct { uint64_t latch, raw_tick; int served; } late_rec;
/* superseded publications whose checker chain (4 slots) may still be live.
 * cend = Seg-C steps prod at the supersession; vbound = checker vprod once it has
 * judged all of those (0 = not yet). */
#define OLD_CHAINS 4u
static struct { uint64_t xe, sid, cend, vbound; } old_chain[OLD_CHAINS];
static void service_candidate(run_t *old, const uint64_t *report);
static int submitted_frontier(const run_t *old);
static int publish_ordinary(run_t *r);
static int on_coroutine;                /* 1 while inside resume */

/* Driver only. */
static int resume(generation *g)
{
    generation *was = cur;
    cur = g;
    int was_co = on_coroutine;
    on_coroutine = 1;
    const tp3g_ringwin rw = tp3g_rw; tp3g_rw = g->rw; RR_LO(g->r.lo); int rc = swapcontext(&driver, &g->continuation); g->rw = tp3g_rw; tp3g_rw = rw;
    on_coroutine = was_co;
    cur = was; RR_LO((was ? was : parent)->r.lo);
    return rc;
}

static int gen_failed(void)
{
    return gens[0].state == PRIVATE_FAILED || gens[1].state == PRIVATE_FAILED;
}

/* RT's raw latch tick, or for the held latch its first admissible tick
 * (0 while still blocked: no T7 clock runs and nothing can be served). */
static uint64_t t7_origin(const uint64_t *w)
{
    if (held.latch && held.xe == w[TP3_X4R_XE] && held.latch == w[TP3_X4R_LATCH])
        return held.admit_tick;
    return w[TP3_X4R_LATCH_TICK];
}

static int bufs_ok;
static int drain_torn;
static int drain_io, drain_on;                  /* a drain write or close failed; the drain files were opened (live mode with output) */
static unsigned long long n_x1l, n_x3p, n_spl;  /* records the drain thread fwrote, per file: the count backstops of OUT.id (the reader checks them against the files) */
static char nonce[72];                          /* TP3_PROD_NONCE, validated at init, echoed in the receipt (OUT.id); the runner owns the pin */
static char build_hex[65];                      /* sha256 of /proc/self/exe at init (the running image), lower-case hex */
static uint64_t drive_word;                     /* the ONE Seg-I rt_drive word drive_ok loaded at admission (the word its verdict rests on, not a later sample) */
static int drive_seen;                          /* 1 once drive_ok has loaded it (written by the producer thread, read after its join) */
static int pilot_io;                            /* the -n files (row / stream / branch) had an open, write (ferror) or close failure; the live mode never sets it */

/* ---- SHA-256 (FIPS 180-4), small and self-contained: the writer hashes its own running image, so the build identity is computed, never typed. Known-answer
 * tested at init (sha_kat); a wrong table or a wrong round makes the init refuse, loudly, before anything runs ---- */
typedef struct { uint32_t h[8]; uint64_t len; unsigned char buf[64]; size_t n; } sha_t;
static const uint32_t sha_k[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
    0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
    0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
    0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
    0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
    0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
    0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u
};

static uint32_t sha_ror(uint32_t x, int k)
{
    return (x >> k) | (x << (32 - k));
}

static void sha_init(sha_t *s)
{
    static const uint32_t h0[8] = { 0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au, 0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u };
    memcpy(s->h, h0, sizeof h0);
    s->len = 0;
    s->n = 0;
}

static void sha_block(sha_t *s, const unsigned char *p)
{
    uint32_t w[64], v[8], t1, t2;
    int i;
    for (i = 0; i < 16; i++) {
        w[i] = ((uint32_t)p[4 * i] << 24) | ((uint32_t)p[4 * i + 1] << 16) | ((uint32_t)p[4 * i + 2] << 8) | (uint32_t)p[4 * i + 3];
    }
    for (i = 16; i < 64; i++) {
        uint32_t s0 = sha_ror(w[i - 15], 7) ^ sha_ror(w[i - 15], 18) ^ (w[i - 15] >> 3);
        uint32_t s1 = sha_ror(w[i - 2], 17) ^ sha_ror(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    for (i = 0; i < 8; i++) {
        v[i] = s->h[i];
    }
    for (i = 0; i < 64; i++) {
        uint32_t S1 = sha_ror(v[4], 6) ^ sha_ror(v[4], 11) ^ sha_ror(v[4], 25);
        uint32_t ch = (v[4] & v[5]) ^ (~v[4] & v[6]);
        uint32_t S0 = sha_ror(v[0], 2) ^ sha_ror(v[0], 13) ^ sha_ror(v[0], 22);
        uint32_t mj = (v[0] & v[1]) ^ (v[0] & v[2]) ^ (v[1] & v[2]);
        t1 = v[7] + S1 + ch + sha_k[i] + w[i];
        t2 = S0 + mj;
        v[7] = v[6];
        v[6] = v[5];
        v[5] = v[4];
        v[4] = v[3] + t1;
        v[3] = v[2];
        v[2] = v[1];
        v[1] = v[0];
        v[0] = t1 + t2;
    }
    for (i = 0; i < 8; i++) {
        s->h[i] += v[i];
    }
}

static void sha_update(sha_t *s, const void *data, size_t len)
{
    const unsigned char *p = data;
    s->len += (uint64_t)len;
    while (len > 0) {
        size_t k = 64u - s->n;
        if (k > len) {
            k = len;
        }
        memcpy(s->buf + s->n, p, k);
        s->n += k;
        p += k;
        len -= k;
        if (s->n == 64u) {
            sha_block(s, s->buf);
            s->n = 0;
        }
    }
}

static void sha_hex(sha_t *s, char *out65)
{
    static const char hx[] = "0123456789abcdef";
    uint64_t bits = s->len * 8u;
    unsigned char pad[72];
    size_t padn = (s->n < 56u) ? 56u - s->n : 120u - s->n;
    int i;
    memset(pad, 0, sizeof pad);
    pad[0] = 0x80u;
    for (i = 0; i < 8; i++) {
        pad[padn + (size_t)i] = (unsigned char)(bits >> (56 - 8 * i));
    }
    sha_update(s, pad, padn + 8u);              /* s->len is now stale, and no longer needed */
    for (i = 0; i < 32; i++) {
        unsigned char b = (unsigned char)(s->h[i / 4] >> (24 - 8 * (i % 4)));
        out65[2 * i] = hx[b >> 4];
        out65[2 * i + 1] = hx[b & 15u];
    }
    out65[64] = 0;
}

static int sha_kat(void)                        /* the FIPS 180-4 vector for "abc" */
{
    sha_t s;
    char hx[65];
    sha_init(&s);
    sha_update(&s, "abc", 3);
    sha_hex(&s, hx);
    return strcmp(hx, "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad") == 0 ? 0 : -1;
}

/* sha256 of the running image: /proc/self/exe names the original inode even if the file was replaced after the start. 0 = ok, else -1 */
static int self_hash(char *out65)
{
    unsigned char buf[8192];
    sha_t s;
    size_t k;
    FILE *f = fopen("/proc/self/exe", "rb");
    if (!f) {
        return -1;
    }
    sha_init(&s);
    while ((k = fread(buf, 1, sizeof buf, f)) > 0) {
        sha_update(&s, buf, k);
    }
    if (ferror(f)) {
        fclose(f);
        return -1;
    }
    fclose(f);
    sha_hex(&s, out65);
    return 0;
}

/* sha256 and byte count of the file `path`, read back from the disk (the receipt's OUT.prod hash is checked against what is really there). 0 = ok, else -1 */
static int path_hash(const char *path, char *out65, uint64_t *bytes)
{
    unsigned char buf[8192];
    sha_t s;
    size_t k;
    uint64_t total = 0;
    FILE *f = fopen(path, "rb");
    if (!f) {
        return -1;
    }
    sha_init(&s);
    while ((k = fread(buf, 1, sizeof buf, f)) > 0) {
        sha_update(&s, buf, k);
        total += (uint64_t)k;
    }
    if (ferror(f)) {
        fclose(f);
        return -1;
    }
    fclose(f);
    sha_hex(&s, out65);
    *bytes = total;
    return 0;
}

/* close a stdio file and report EVERY failure: a sticky write error (ferror: fprintf / fputc / fwrite results are not tested one by one) and a failed
 * flush / close. 0 = the file reached the stdio layer and the close without an error, else 1 */
static int close_chk(FILE *f)
{
    int bad = ferror(f) != 0;
    if (fclose(f) != 0) {
        bad = 1;
    }
    return bad;
}

/* EVERY file this writer creates under the prefix is created EXCLUSIVELY (C11 "wx" / "wbx": O_CREAT | O_EXCL, which also refuses a symbolic link): a file that
 * exists, a stale or an earlier run's evidence, is never truncated and never reused; the open fails and the caller counts it as an I/O failure. NULL on any failure.
 * An exclusive open of ONE file does NOT establish that the prefix is a fresh run: ownership of the whole population is the runner's (see the header) */
static FILE *open_new(const char *ext, int bin)
{
    char p[1100];
    if (!outp[0]) {                     /* no evidence asked for: the raw logs of realtime are read as ever, and nobody keeps them */
        return fopen("/dev/null", bin ? "wb" : "w");
    }
    if (snprintf(p, sizeof p, "%s%s", outp, ext) >= (int)sizeof p) {
        return 0;
    }
    return fopen(p, bin ? "wbx" : "wx");
}

/* every name the writer can create under the prefix, BOTH modes (live: x1l x3p spl prod id stat; -n: row stream branch prod id). A name of the other mode
 * that already exists is stale evidence of another run all the same, so the probe covers all nine; lstat does not follow a link. Checked at init, before any buffer,
 * thread or file exists. This is an EARLY refusal, not the guard: the exclusive create at each open is the guard (a name that appears after the probe still fails there) */
static const char *const out_ext[] = { ".x1l", ".x3p", ".spl", ".row", ".stream", ".branch", ".prod", ".id", ".stat", ".jobs" };

static int prefix_fresh(void)
{
    char p[1100];
    struct stat st;
    size_t i;
    for (i = 0; i < sizeof out_ext / sizeof out_ext[0]; i++) {
        if (snprintf(p, sizeof p, "%s%s", outp, out_ext[i]) >= (int)sizeof p) {
            fprintf(TP3G_ERR, "tp3planner: -g: the output prefix is too long\n");
            return -1;
        }
        if (lstat(p, &st) == 0) {
            fprintf(TP3G_ERR, "tp3planner: -g: %s exists: the output prefix must be a fresh run (the runner gives each run its own empty directory); refused, nothing was written\n", p);
            return -1;
        }
        if (errno != ENOENT) {
            fprintf(TP3G_ERR, "tp3planner: -g: cannot test %s (errno %d); refused, nothing was written\n", p, errno);
            return -1;
        }
    }
    return 0;
}

/* TP3_PROD_NONCE: 1 .. 64 characters of [A-Za-z0-9._-] (one token: the receipt is whitespace-separated). 0 = ok, else -1 */
static int nonce_take(const char *e)
{
    size_t n, i;
    if (!e) {
        return -1;
    }
    n = strlen(e);
    if (n < 1u || n > 64u) {
        return -1;
    }
    for (i = 0; i < n; i++) {
        char c = e[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-')) {
            return -1;
        }
    }
    memcpy(nonce, e, n + 1u);
    return 0;
}

static long long now_clk(clockid_t c)
{
    struct timespec t;
    clock_gettime(c, &t);
    return (long long)t.tv_sec * 1000000000LL + t.tv_nsec;
}
/* TP3P_QLOG_BEGIN */
/*  ( sections (c) and (f)). F1: the producer thread's log lines of an open section are formatted into this fixed memory
 * ring and written out by drain_thread every 0.2 ms, and off the publish path (bt_flush, the producer's pass after a job, process exit). A full ring drops the line and counts it; nothing waits.
 * Stock rule: RTAPI messages are queued in memory and written elsewhere (uspace_rtapi_main.cc). No hold rule reads or writes anything here. The block between
 * the markers is self-contained: controls/ctl_qlog_f1.c cuts it out and compiles exactly these bytes. -DTP3_MUTANT__PRINT_INLINE restores the immediate write. */
#include <stdarg.h>
#include <stdatomic.h>
#include <stdint.h>
#include <sys/resource.h>                /* getrusage; RUSAGE_THREAD needs _GNU_SOURCE (top of this file) */
#define QLOG_CAP 1024u
#define QLOG_LINE 1024u                  /* the longest routed format with every number at full width is below this (RESULT.md) */
static char qlog_slot[QLOG_CAP][QLOG_LINE];
static _Atomic uint64_t qlog_head, qlog_tail;           /* lines queued / lines written */
static _Atomic uint64_t qlog_dropped;
static atomic_flag qlog_busy = ATOMIC_FLAG_INIT;        /* one drain at a time (producer thread, or the exit destructor); never waited on */

static void qlog_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void qlog_printf(const char *fmt, ...)
{
    va_list ap;
    const uint64_t head = atomic_load_explicit(&qlog_head, memory_order_relaxed);
    char *s;
    int n;
    if (head - atomic_load_explicit(&qlog_tail, memory_order_acquire) >= QLOG_CAP) {
        atomic_fetch_add_explicit(&qlog_dropped, 1u, memory_order_relaxed);
        return;
    }
    s = qlog_slot[head % QLOG_CAP];
    va_start(ap, fmt);
    n = vsnprintf(s, QLOG_LINE, fmt, ap);
    va_end(ap);
    if (n < 0) {
        atomic_fetch_add_explicit(&qlog_dropped, 1u, memory_order_relaxed);
        return;
    }
    if ((size_t)n >= QLOG_LINE) s[QLOG_LINE - 2u] = '\n';
    atomic_store_explicit(&qlog_head, head + 1u, memory_order_release);
}

static void qlog_prefault(void)
{
    memset(qlog_slot, 0, sizeof qlog_slot);
}

/* FIFO, one write per line; hb (may be NULL) is called before each line so a slow log file does not stop the heartbeat */
static void qlog_flush(FILE *fp, void (*hb)(void))
{
    const uint64_t head = atomic_load_explicit(&qlog_head, memory_order_acquire);
    uint64_t t, dropped;
    for (t = atomic_load_explicit(&qlog_tail, memory_order_relaxed); t != head; t++) {
        if (hb) hb();
        (void)fputs(qlog_slot[t % QLOG_CAP], fp);
        atomic_store_explicit(&qlog_tail, t + 1u, memory_order_release);
    }
    dropped = atomic_exchange_explicit(&qlog_dropped, 0u, memory_order_relaxed);
    if (dropped) fprintf(fp, "tp3_prod: TP3_QLOG_DROP dropped=%llu\n", (unsigned long long)dropped);
}

/* D1, report only: thread CPU time, context switches and page faults of a publish_queued -> queue-entry window of 2 ms or more. Memory only until flushed.
 * cpu_ms near gap_ms = executing; nvcsw up = blocked in a call; only nivcsw up = switched out. */
#define PGAP_CAP 64u
#define PGAP_MIN_NS 2000000LL
typedef struct { long long cpu_ns; struct rusage ru; } pgap_mark_t;
typedef struct { uint64_t sid, g0, g1; long long gap_ns, cpu_ns; long nvcsw, nivcsw, minflt, majflt; } pgap_rec_t;
static pgap_rec_t pgap_rec[PGAP_CAP];
static unsigned pgap_n;
static uint64_t pgap_dropped;

static void pgap_mark(pgap_mark_t *m)
{
    struct timespec t = { 0, 0 };
    memset(&m->ru, 0, sizeof m->ru);
    (void)clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    (void)getrusage(RUSAGE_THREAD, &m->ru);
    m->cpu_ns = (long long)t.tv_sec * 1000000000LL + t.tv_nsec;
}

static void pgap_note(const pgap_mark_t *m0, uint64_t sid, uint64_t g0, uint64_t g1, long long gap_ns)
{
    pgap_mark_t m1;
    pgap_rec_t *e;
    if (gap_ns < PGAP_MIN_NS) return;                   /* the fast path: no second reading */
    pgap_mark(&m1);
    if (pgap_n >= PGAP_CAP) {
        pgap_dropped++;
        return;
    }
    e = &pgap_rec[pgap_n++];
    e->sid = sid;
    e->g0 = g0;
    e->g1 = g1;
    e->gap_ns = gap_ns;
    e->cpu_ns = m1.cpu_ns - m0->cpu_ns;
    e->nvcsw = m1.ru.ru_nvcsw - m0->ru.ru_nvcsw;
    e->nivcsw = m1.ru.ru_nivcsw - m0->ru.ru_nivcsw;
    e->minflt = m1.ru.ru_minflt - m0->ru.ru_minflt;
    e->majflt = m1.ru.ru_majflt - m0->ru.ru_majflt;
}

/* report only: a gap above 5 ms between two service observations of the producer while batches were queued, with the thread's CPU time and switches
 * since a baseline at most SGAP_BASE_NS older than the gap (base_ms). Memory only until the off-path flush; bounded. */
#define SGAP_CAP 16u
#define SGAP_MIN_NS 5000000LL
#define SGAP_BASE_NS 1000000LL
typedef struct { uint64_t sid; long grid; unsigned q; long long gap_ns, base_ns, cpu_ns; long nvcsw, nivcsw; } sgap_rec_t;
static sgap_rec_t sgap_rec[SGAP_CAP];
static unsigned sgap_n;
static uint64_t sgap_dropped;
static pgap_mark_t sgap_mark;

static void sgap_note(uint64_t sid, long grid, unsigned q, long long now, long long gap_ns)
{
    static long long base_ns;
    if (q && gap_ns > SGAP_MIN_NS) {
        pgap_mark_t m;
        pgap_mark(&m);
        if (sgap_n < SGAP_CAP) {
            sgap_rec_t *e = &sgap_rec[sgap_n++];
            e->sid = sid;
            e->grid = grid;
            e->q = q;
            e->gap_ns = gap_ns;
            e->base_ns = now - base_ns;
            e->cpu_ns = m.cpu_ns - sgap_mark.cpu_ns;
            e->nvcsw = m.ru.ru_nvcsw - sgap_mark.ru.ru_nvcsw;
            e->nivcsw = m.ru.ru_nivcsw - sgap_mark.ru.ru_nivcsw;
        } else {
            sgap_dropped++;
        }
    }
    if (now - base_ns >= SGAP_BASE_NS) {      /* the two syscalls of the baseline at most once per millisecond */
        pgap_mark(&sgap_mark);
        base_ns = now;
    }
}

static void sgap_flush(FILE *fp)
{
    unsigned i;
    for (i = 0; i < sgap_n; i++) {
        const sgap_rec_t *e = &sgap_rec[i];
        fprintf(fp, "tp3_prod: TP3_GAP sid 0x%llx grid %ld q_count %u gap_ms %.3f base_ms %.3f cpu_ms %.3f nvcsw %ld nivcsw %ld\n",
                (unsigned long long)e->sid, e->grid, e->q, (double)e->gap_ns / 1e6, (double)e->base_ns / 1e6, (double)e->cpu_ns / 1e6, e->nvcsw, e->nivcsw);
    }
    sgap_n = 0;
    if (sgap_dropped) fprintf(fp, "tp3_prod: TP3_GAP_DROP dropped=%llu\n", (unsigned long long)sgap_dropped);
    sgap_dropped = 0;
}

static void pgap_flush(FILE *fp)
{
    unsigned i;
    for (i = 0; i < pgap_n; i++) {
        const pgap_rec_t *e = &pgap_rec[i];
        fprintf(fp, "tp3_prod: TP3_PGAP sid 0x%llx grid %ld..%ld gap_ms %.3f cpu_ms %.3f nvcsw %ld nivcsw %ld minflt %ld majflt %ld\n",
                (unsigned long long)e->sid, (long)e->g0, (long)e->g1, (double)e->gap_ns / 1e6, (double)e->cpu_ns / 1e6,
                e->nvcsw, e->nivcsw, e->minflt, e->majflt);
    }
    pgap_n = 0;
    if (pgap_dropped) fprintf(fp, "tp3_prod: TP3_PGAP_DROP dropped=%llu\n", (unsigned long long)pgap_dropped);
    pgap_dropped = 0;
}

/* both queues to stderr; if a drain is already running this returns at once */
static void qlog_flush_all(void (*hb)(void))
{
    if (atomic_flag_test_and_set_explicit(&qlog_busy, memory_order_acquire)) return;
    qlog_flush(stderr, hb);
    pgap_flush(stderr);
    sgap_flush(stderr);
    atomic_flag_clear_explicit(&qlog_busy, memory_order_release);
}

static void qlog_exit_flush(void) __attribute__((destructor));
static void qlog_exit_flush(void)
{
    qlog_flush_all(NULL);
}
/* TP3P_QLOG_END */
/* The stream behind TP3G_ERR (tp3g_msg.h). Line buffered: every line of the producer thread goes into the ring above as a whole; a line longer than a slot takes the next slots. A full ring drops the line and counts it. */
static FILE *msg_fp;                    /* written by the producer thread only, while msg_on is 0 */
static pthread_t msg_owner;
static _Atomic int msg_on;
static ssize_t msg_put(void *cookie, const char *b, size_t n)
{
    size_t at = 0;
    (void)cookie;
    while (at < n) {
        const uint64_t head = atomic_load_explicit(&qlog_head, memory_order_relaxed);
        const size_t m = n - at < QLOG_LINE - 1u ? n - at : QLOG_LINE - 1u;
        char *s = qlog_slot[head % QLOG_CAP];
        if (head - atomic_load_explicit(&qlog_tail, memory_order_acquire) >= QLOG_CAP) {
            atomic_fetch_add_explicit(&qlog_dropped, 1u, memory_order_relaxed);
            break;
        }
        memcpy(s, b + at, m);
        s[m] = '\0';
        atomic_store_explicit(&qlog_head, head + 1u, memory_order_release);
        at += m;
    }
    return (ssize_t)n;
}
static void msg_open(void)              /* the producer thread, at its start: only when drain_thread runs beside it */
{
    static char buf[QLOG_LINE];
    const cookie_io_functions_t io = { .write = msg_put };
    msg_fp = fopencookie(NULL, "w", io);
    if (!msg_fp || setvbuf(msg_fp, buf, _IOLBF, sizeof buf) != 0) {
        return;                         /* no memory for a stream: the log file, as before */
    }
    msg_owner = pthread_self();
    atomic_store_explicit(&msg_on, 1, memory_order_release);
}
static void msg_close(void)             /* the producer thread, at its end */
{
    atomic_store_explicit(&msg_on, 0, memory_order_release);
    if (msg_fp) {
        fclose(msg_fp);
    }
    msg_fp = NULL;
}
FILE *tp3g_msg(void)
{
    return atomic_load_explicit(&msg_on, memory_order_acquire) && pthread_equal(pthread_self(), msg_owner) ? msg_fp : stderr;
}
static void bt_out(void (*hb)(void));   /* the batch report, below */
static void msg_drain(void)             /* drain_thread: writes out what is there, the messages and the batch report. One writer at a time: the process exit holds the same flag */
{
    if (atomic_flag_test_and_set_explicit(&qlog_busy, memory_order_acquire)) {
        return;
    }
    qlog_flush(stderr, NULL); bt_out(NULL);
    atomic_flag_clear_explicit(&qlog_busy, memory_order_release);
}

static void nap_ns(long long ns)
{
    struct timespec t;
    t.tv_sec = (time_t)(ns / 1000000000LL);
    t.tv_nsec = (long)(ns % 1000000000LL);
    nanosleep(&t, 0);
}

static void x1f_keep(void)              /* x1_feed.h has non-inline statics this file does not call: a use, so -Werror=unused-function stays quiet (as s0_pub.c) */
{
    (void)x1f_load;
    (void)x1f_next;
    (void)x1f_put_cell;
}

/* ---- the one event order ----
 *  (loss-free trace contract, capacity unchanged): trace[] is a ring of the SAME TP3P_TRACE_MAX rows. Event n (1, 2, ... from the one atomic counter,
 * unchanged) owns slot (n - 1) % TP3P_TRACE_MAX iff n - tr_rel <= TP3P_TRACE_MAX, where tr_rel is the count of rows the ONE consumer has written and released (release store by
 * the consumer after its copy; acquire load here). Otherwise the row finds the trace full and is counted in ev_drop exactly as before (never lost silently; OUT.id veto 0x080).
 * The writer fills every field but seq, then release-stores seq = n LAST: seq is the commit word. The consumer (drain_trace: the RT-log drain thread in live mode; write_trace
 * after every join in -n mode, where no drain runs and nothing is released during the run, so the old "first 65536 rows, later ones dropped" behaviour is exactly kept) writes
 * row idx only when it acquire-loads seq == idx, copies it, then releases it. A slot is therefore never overwritten before its copy (ownership), never read before its commit
 * (no torn row), each index is written at most once in index order (no duplicate, no reorder), and a dropped index is a hole the consumer never passes (rows != events, veto).
 * Bounded: one ring of TP3P_TRACE_MAX rows, no allocation, no lock, no wait in the writer (the publish and planner threads stay wait-free here). */
uint64_t tp3_prod_event(int kind, uint64_t a, uint64_t b, uint64_t c)
{
    uint64_t n = atomic_fetch_add_explicit(&ev_next, 1u, memory_order_acq_rel) + 1u;
    ev_t *e;
    if (!trace || n - atomic_load_explicit(&tr_rel, memory_order_acquire) > TP3P_TRACE_MAX) {
        atomic_fetch_add_explicit(&ev_drop, 1u, memory_order_relaxed);
        return n;
    }
    e = &trace[(n - 1u) % TP3P_TRACE_MAX];
    e->t_mono = (uint64_t)now_clk(CLOCK_MONOTONIC);
    e->t_raw = (uint64_t)now_clk(CLOCK_MONOTONIC_RAW);
    e->tick = srt ? atomic_load_explicit(&srt->x1_status.w[0], memory_order_relaxed) : 0u;
    e->kind = (uint64_t)kind;
    e->a = a;
    e->b = b;
    e->c = c;
    __atomic_store_n(&e->seq, n, __ATOMIC_RELEASE);     /* the commit word, last */
    return n;
}

/* the single trace consumer. Writes every committed row in index order to the open .prod stream (fpr), hashing and counting exactly the bytes written (put_hash), and
 * releases the slot only after its line reached stdio without an error. Stops at the first uncommitted index (in flight, or a dropped hole) and returns; never waits. A write
 * error sets tr_io (OUT.id prod_io 1, veto 0x002) and releases nothing more. Returns the rows written by this call. */
static void put_hash(FILE *f, sha_t *s, uint64_t *bytes, int *io, const char *b, int n);
static FILE *fpr;
static sha_t tr_sh;
static uint64_t tr_bytes, tr_rows, tr_backlog_max;
static int tr_io;
#define TP3P_TRACE_BATCH (TP3P_TRACE_MAX / 16u)   /* rows one in-run drain pass writes at most, so the RT-log drain on the same thread is never starved by a trace burst; a batch
                                                  * bound only (the ring capacity, the drop veto and every row are unchanged; the final drains after the joins take everything) */
static uint64_t drain_trace(uint64_t maxw)
{
    char ln[320];
    uint64_t r = atomic_load_explicit(&tr_rel, memory_order_relaxed), w = 0, idx, hi;
    ev_t e;
    if (!fpr || !trace || tr_io) {
        return 0;
    }
    hi = atomic_load_explicit(&ev_next, memory_order_acquire);
    if (hi - r > tr_backlog_max) {
        tr_backlog_max = hi - r;        /* receipt only: the largest assigned-but-unwritten span this consumer saw (bounded by the ring, else drops) */
    }
    for (;;) {
        idx = r + 1u;
        if (w >= maxw) {
            break;                      /* the pass bound; the next pass continues at idx */
        }
        if (__atomic_load_n(&trace[(idx - 1u) % TP3P_TRACE_MAX].seq, __ATOMIC_ACQUIRE) != idx) {
            break;
        }
        memcpy(&e, &trace[(idx - 1u) % TP3P_TRACE_MAX], sizeof e);
        if (e.seq != idx) {             /* defensive: cannot change before the release below (the writer of idx + MAX needs tr_rel >= idx) */
            tr_io = 1;
            break;
        }
        /* cppcheck-suppress uninitvar ; false: ln goes in as an address, and snprintf has filled it before put_hash is entered */
        put_hash(fpr, &tr_sh, &tr_bytes, &tr_io, ln, snprintf(ln, sizeof ln, "%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\t%llu\n", (unsigned long long)e.seq,
                 (unsigned long long)e.kind, (unsigned long long)e.tick, (unsigned long long)e.t_mono, (unsigned long long)e.t_raw, (unsigned long long)e.a,
                 (unsigned long long)e.b, (unsigned long long)e.c));
        if (tr_io) {
            break;
        }
        r = idx;
        tr_rows++;
        w++;
        atomic_store_explicit(&tr_rel, r, memory_order_release);    /* the slot is free for event idx + TP3P_TRACE_MAX */
    }
    return w;
}

static void beat(void)
{
    long long t;
    if (!segi) {
        return;
    }
    t = now_clk(CLOCK_MONOTONIC);
    if (t - t_hb >= TP3P_BEAT_NS) {
        atomic_fetch_add_explicit(&segi->steps_hb, 1u, memory_order_relaxed);
        t_hb = t;
    }
}

static uint64_t xe_now(void)
{
    return atomic_load_explicit(&srt->x3_ctl.xe, memory_order_acquire);
}

/* how long realtime has been running, ns: its report tick times its period. A wait for an answer of realtime is measured on this clock: while the machine is off, in
 * E-stop or in manual mode nobody calls tpRunCycle (motion/control.c), nothing can answer and no time passes. Stock has no such wait at all */
static long long rt_ns(void)
{
    return (long long)(atomic_load_explicit(&segs->x4.rep.w[TP3_X4R_TICK], memory_order_relaxed) *
                       atomic_load_explicit(&segs->x4.rep.w[TP3_X4R_PERIOD], memory_order_relaxed));
}

/* ---- v15 ( items 1-3): the X4 job-start snapshot. ONE immutable snapshot per publication, taken before the
 * generator runs: the latch of RT's report (tp3_split.h) and RT's own history entry of it. Never a HAL read, never a motion or task handoff. The scale the job is
 * generated with is the latch's NET (its route is the job's route: RT is at the job's first move, below). ---- */
static uint64_t observed_report, observed_xe;
static long long observed_at;
static void records_observe(const uint64_t *w);        /* text records */
static int x4_rep_read(uint64_t *w) /* caller supplies TP3_X4R_END + 1 words */
{
    _Atomic uint64_t *s = segs->x4.rep.w;
    uint64_t b1, e, b2;
    unsigned k, n;
    /* Realtime writes the report once per tick, in less than a microsecond (BEGIN is odd meanwhile). A read that meets the write is torn: it says nothing about the report and is made again, up to three times, as stock does with its own status (usrmotintf.cc, split_read_count).
     * 1 = no report: none yet (BEGIN 0), switched off (BEGIN 1), or three torn reads. A load takes a nanosecond at least, so 1,000 of them outlast one write */
    for (n = 0; n < 3u; n++) {
        k = 0;
        do {
            b1 = atomic_load_explicit(&s[TP3_X4R_BEGIN], memory_order_acquire);
        } while ((b1 & 1u) && b1 != 1u && ++k < 1000u);
        if (b1 == 0u || (b1 & 1u)) return 1;
        for (k = 1; k < TP3_X4R_END; k++) w[k] = atomic_load_explicit(&s[k], memory_order_relaxed);
        atomic_thread_fence(memory_order_acquire);
        e = atomic_load_explicit(&s[TP3_X4R_END], memory_order_relaxed);
        b2 = atomic_load_explicit(&s[TP3_X4R_BEGIN], memory_order_relaxed);
        if (e == b1 && b2 == b1) break;
    }
    if (n == 3u) return 1;
    if (!role_period_ok(w[TP3_X4R_PERIOD])) return 1;
    w[TP3_X4R_BEGIN] = b1;
    w[TP3_X4R_END] = e;
    if (observed_report != b1 || observed_xe != w[TP3_X4R_XE]) {
        observed_at = now_clk(CLOCK_MONOTONIC);
        observed_report = b1;
        observed_xe = w[TP3_X4R_XE];
        records_observe(w);
    }
    return 0;
}

static int x4_hist_get(uint64_t c, uint64_t *e)        /* 0 = e[0 .. 7] is RT's history entry of latch count c (the checker's x4_hist_read, the same protocol) */
{
    _Atomic uint64_t *h;
    uint64_t s1, s2;
    unsigned k;
    if (c == 0u || c >= TP3_X4_LATCH_MAX) return 1;
    h = segs->x4.hist.e[c % TP3_X4_HIST];
    s1 = atomic_load_explicit(&h[TP3_X4H_SEQ], memory_order_acquire);
    if (s1 != (c << 1)) return 1;
    e[TP3_X4H_SEQ] = s1;
    for (k = 1; k < 8u; k++) e[k] = atomic_load_explicit(&h[k], memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    s2 = atomic_load_explicit(&h[TP3_X4H_SEQ], memory_order_relaxed);
    return (s2 != s1 || e[TP3_X4H_COUNT] != c) ? 1 : 0;
}

/* The active move must still be in the immutable published intake range. */
static int x4_move_matches(uint64_t act, uint64_t epoch, uint64_t cfg, uint64_t er)
{
    uint64_t prod = atomic_load_explicit(&segi->intake.prod, memory_order_acquire);
    uint64_t h = TP3_X1_FNV0;
    tp3_intake r;
    if (act >= prod || prod - act >= TP3_INTAKE_SLOTS) return 0;
    memcpy(&r, &segi->intake.slot[act % TP3_INTAKE_SLOTS], sizeof r);
    atomic_thread_fence(memory_order_acquire);
    prod = atomic_load_explicit(&segi->intake.prod, memory_order_relaxed);
    if (act >= prod || prod - act >= TP3_INTAKE_SLOTS) return 0;
    for (unsigned k = 0; k < TP3_INTAKE_HW; k++) {
        uint64_t u;
        memcpy(&u, (const char *)&r + k * sizeof u, sizeof u);
        h = tp3_x1_hash_word(h, u);
    }
    return r.rhash == h && r.iseq == act && r.epoch == epoch && r.cfg_id == cfg &&
           (r.kind == TP3_IN_LINE || r.kind == TP3_IN_ARC) && r.sync == 0 && r.x4_er == er;   /* an unsynchronized arc is a move of this intake like a line; TP3_IN_TAP and every sync != 0 move stay refused */
}

/* Read only RT's per-tick history, binding it to the exact coherent
 * publication report selected by the producer. */
static int x4_origin_get(const uint64_t *w, uint64_t *a)
{
    const uint64_t tick = w[TP3_X4R_TICK];
    const _Atomic uint64_t *e;
    uint64_t b;
    unsigned k;
    if (!tick || tick >= (UINT64_MAX >> 1)) return 1;
    e = segs->x4.origins.e[tick % TP3_X4_HIST];
    b = atomic_load_explicit(&e[TP3_X4O_SEQ], memory_order_acquire);
    if (b != (tick << 1)) return 1;
    a[0] = b;
    for (k = 1; k < 16u; k++) a[k] = atomic_load_explicit(&e[k], memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    if (b != atomic_load_explicit(&e[TP3_X4O_SEQ], memory_order_relaxed)) return 1;
    return a[TP3_X4O_TICK] != tick || a[TP3_X4O_XE] != w[TP3_X4R_XE] ||
           a[TP3_X4O_CFG] != w[TP3_X4R_CFG] || a[TP3_X4O_LATCH] != w[TP3_X4R_LATCH] ||
           a[TP3_X4O_ACT] != w[TP3_X4R_ACT_ISEQ] || a[TP3_X4O_ST] != w[TP3_X4R_PLAY_ST] ||
           a[TP3_X4O_FLAGS] != w[TP3_X4R_FLAGS];
}

#include "tp3_prod_axes.h"              /* limits axis by axis */
static int alive(const run_t *r);       /* v15: defined below; x4_snapshot checks it on every pass of its wait */

/* a run's own command cap at x (row feed x its scale, its vLimit, the row's V). */
static double own_cap(const run_t *r, double x)
{
    const tp3g_ho_job *j = &hjob.j;
    int i = atomic_load_explicit(&hjob.tail, memory_order_relaxed);
    while (i < j->n - 1 && x >= j->rows[TP3P_RM(i)].s1) i++;
    i = (int)TP3P_RM(i);
    const tp3_rp_row *b = hjob.rowR_on ? hjob.rowR : NULL;
    const double vl = tp3_rp_slider(b, i, r->x4vlim);
    double cap = tp3_k7rup_cap(tp3_ovr_mul(j->rowF[i], r->x4s), tp3_rp_bound(b, i), TP3_K7RUP_M);       /* as the section's fold */
    if (vl > 0 && vl < cap) cap = vl;
    if (!run_axes(r) && j->rows[i].V < cap) cap = j->rows[i].V;
    return cap;
}

/* The row bank a new publication may take: not the parent's, nor one the report
 * still names. 4 = none. */
static unsigned free_bank(uint64_t xe, uint64_t par, const uint64_t *w)
{
    unsigned b;
    for (b = 0; b < 4; b++) {
        uint64_t id = fifo_bank[b].sid;
        if (fifo_bank[b].xe != xe || !id ||
            (id != par && id != w[TP3_X4R_PLAY_SID] &&
             id != w[TP3_X4R_TAIL_SID] && id != w[TP3_X4R_PENDING_SID])) break;
    }
    return b;
}

/* The checker holds 4 chains and refuses a HEAD when all are live (CG_X4ID, a job
 * fault). It retires a superseded one only when the report's VCONS has passed that
 * chain's last seal (x4_chain_retire). One slot is the parent's and one must stay
 * free for the candidate. This mirror is never earlier than the checker's rule. */
static int chains_full(const uint64_t *w)
{
    uint64_t q, xe, cc, vp;
    int seals = 0;
    unsigned i, live = 0;
    q = atomic_load_explicit(&segs->x4.seals.seq, memory_order_acquire);
    if (q && !(q & 1u)) {
        xe = atomic_load_explicit(&segs->x4.seals.xe, memory_order_relaxed);
        cc = atomic_load_explicit(&segs->x4.seals.ccons, memory_order_relaxed);
        vp = atomic_load_explicit(&segs->x4.seals.vprod, memory_order_relaxed);
        atomic_thread_fence(memory_order_acquire);
        seals = atomic_load_explicit(&segs->x4.seals.seq, memory_order_relaxed) == q;
    }
    for (i = 0; i < OLD_CHAINS; i++) {
        if (!old_chain[i].sid) continue;
        if (old_chain[i].xe != w[TP3_X4R_XE]) {
            old_chain[i].sid = 0;
            continue;
        }
        if (seals && !old_chain[i].vbound && xe == old_chain[i].xe && cc >= old_chain[i].cend)
            old_chain[i].vbound = vp;
        if (old_chain[i].vbound && w[TP3_X4R_VCONS] >= old_chain[i].vbound &&
            w[TP3_X4R_TAIL_SID] > old_chain[i].sid && w[TP3_X4R_PENDING_SID] != old_chain[i].sid)
            old_chain[i].sid = 0;
        else
            live++;
    }
    return live >= 4u - 1u;
}

static void chain_remember(const run_t *old)
{
    unsigned i = 0, k;
    for (k = 0; k < OLD_CHAINS; k++) {
        if (!old_chain[k].sid) { i = k; break; }
        if (old_chain[k].sid < old_chain[i].sid) i = k;
    }
    old_chain[i].xe = old->xe;
    old_chain[i].sid = old->sid;
    old_chain[i].cend = atomic_load_explicit(&segc->steps.prod, memory_order_relaxed);
    old_chain[i].vbound = 0;
}

/* one line per (xe, latch, bridge end) while the first legal seam
 * of a bridged parent lies beyond T7. */
static void held_wait_log(const run_t *r, const uint64_t *w, uint64_t until, int site)
{
    static uint64_t xe, latch, end_g;
    if (xe == r->xe && latch == w[TP3_X4R_LATCH] && end_g == r->bridge_end_g) return;
    xe = r->xe;
    latch = w[TP3_X4R_LATCH];
    end_g = r->bridge_end_g;
    qlog_printf("tp3_prod: TP3_LOG held wait site tp3_prod.c:%d latch %llu bridge_end_g "
            "%llu tick %llu T_ns %llu seam_lead_ns %llu need_ns %llu T7_ns %llu\n", site, (unsigned long long)latch,
            (unsigned long long)end_g, (unsigned long long)w[TP3_X4R_TICK], (unsigned long long)w[TP3_X4R_T_NS],
            (unsigned long long)until, (unsigned long long)(until + 2u * w[TP3_X4R_PERIOD]),
            (unsigned long long)TP3_X4_T7_NS);
}

/* The checker's pins need no mirror: a full table answers J_LOST, which cancels
 * the attempt without a fault and leaves the latch to be taken again. */
static unsigned hold_blocker(const run_t *r, const uint64_t *w)
{
    const unsigned maxgap = w[TP3_X4R_PERIOD] > 1000000u ? 7u : 4u;
    if (r->bridge_row && (!r->bridge_end_g || r->bridge_end_g >= r->submitted_g + maxgap))
        return HOLD_BRIDGE;
    /* choose_play's own T7 test at tick == origin, on the first
     * legal seam of a bridged parent. */
    if (r->bridge_row && (w[TP3_X4R_FLAGS] & (TP3_X4F_PLAY_TIME | TP3_X4F_ZERO_PLAY_TIME))) {
        const uint64_t period = w[TP3_X4R_PERIOD], t = w[TP3_X4R_T_NS];
        const uint64_t seam = (r->bridge_end_g + 1u) * 1000000u;
        if (seam > t) {
            const uint64_t until = seam - t;
            if (until > TP3_X4_T7_NS || !TP3_X4_T7_ON_TIME(period + until + period)) {
                held_wait_log(r, w, until, __LINE__);
                return HOLD_BRIDGE;
            }
        }
    }
    if (free_bank(r->xe, r->sid, w) == 4) return HOLD_BANK;
    if (chains_full(w)) return HOLD_CHAIN;
    if (r->moving && !r->refilled) return HOLD_OPEN; /* adopted run not yet replaceable */
    return HOLD_NONE;
}

/* The one claim slot is taken: nothing newer is admissible yet. */
static int claim_open(void)
{
    return spare->state != PRIVATE_IDLE;
}

/* the claim outlives newer latches only while each one goes on in its
 * direction (tp3_keep.h, the rule RT applies in tp3_x1.c). An unreadable entry
 * or more than half a history of newer latches ends it: the checker still reads
 * the claim's own entry from that history. */
static int claim_keeps(uint64_t latch)
{
    const uint64_t c0 = join.history[TP3_X4H_COUNT];
    if (latch < join.seen || latch - c0 > TP3_X4_HIST / 2u) return 0;
    while (join.seen < latch) {
        uint64_t e[8];
        if (x4_hist_get(join.seen + 1u, e) ||
            !tp3_keep_latch(join.history, join.last, e, parent->r.x4rec[TP3_X1_PR_NET])) return 0;
        memcpy(join.last, e, sizeof join.last);
        join.seen++;
    }
    return 1;
}

static void held_log(const char *what, uint64_t latch, uint64_t latch_tick, uint64_t admit_tick,
                     uint64_t served_tick, uint64_t seam_g, uint64_t first, unsigned why)
{
    char line[256];
    int n = snprintf(line, sizeof line,
                     "tp3_prod: TP3_LOG held %s latch %llu latch_tick %llu admit_tick %llu served_tick "
                     "%llu seam_g %llu superseded_from %llu superseded_n %llu blocker %u\n",
                     what, (unsigned long long)latch, (unsigned long long)latch_tick, (unsigned long long)admit_tick,
                     (unsigned long long)served_tick, (unsigned long long)seam_g, (unsigned long long)first,
                     (unsigned long long)(first && latch > first ? latch - first : 0), why);
    if (n > 0) qlog_printf("%s", line);
}

/* the latch can be re-folded into this publication at every period: scale > 0 and the publication's enable/route word, unless the latch was
 * already found unservable; a raise and a changed vLimit included (the publication records the highest value it used, see refold_route).
 * Feed 0 stays with the RT hold. */
static int refold_eligible(const run_t *r, const uint64_t *w)
{
    uint64_t he[8];
    double scale;
    if (x4_hist_get(w[TP3_X4R_LATCH], he)) return 0;
    if (refold_no.sid == r->sid && refold_no.latch == w[TP3_X4R_LATCH]) return 0;
    memcpy(&scale, &he[TP3_X4H_NET], 8);
    return scale > 0.0 && he[TP3_X4H_ER] == r->x4rec[TP3_X1_PR_ER];
}

/* the re-fold will not try this latch at the present frontier: the private queue may run meanwhile */
static int refold_resting(const run_t *r, uint64_t latch)
{
    return (refold_no.sid == r->sid && refold_no.latch == latch) ||
        (refold_rest.sid == r->sid && refold_rest.latch == latch && r->submitted_g < refold_rest.next);
}

/* Every service pass, before the join search and the publication defer. */
static void hold_observe(const run_t *r, const uint64_t *w)
{
    const uint64_t latch = w[TP3_X4R_LATCH];
    if (job_kind != 2 || !r->head_published || r->x4s == 0.0 || !(w[TP3_X4R_FLAGS] & TP3_X4F_VALID) ||
        w[TP3_X4R_XE] != r->xe || w[TP3_X4R_TAIL_SID] != r->sid || latch <= r->applied_latch)
        return;
    if (product_role == TP3_ROLE_D2 && refold_eligible(r, w)) {   /* served by the re-fold, never marked late */
        if (held.latch) {
            held.latch = 0;
            held.late = 0;
        }
        return;
    }
    if (held.latch && held.xe != r->xe) {
        held.latch = 0;
        held.late = 0;
    }
    /* The open claim serves the held value: newer latches do not supersede it
     * here. hold_open records the newest when the claim ends. */
    if (held.latch && claim_open() && held.latch <= join.history[TP3_X4H_COUNT]) return;
    const unsigned why = hold_blocker(r, w);
    /* Part B: an unserved value past its window is never dropped */
    if (why == HOLD_NONE && !claim_open() && latch > r->applied_latch && w[TP3_X4R_XE] == r->xe &&
        tp3_x4_credit_period(w[TP3_X4R_PERIOD])) {
        const uint64_t origin = t7_origin(w), tick = w[TP3_X4R_TICK], period = w[TP3_X4R_PERIOD];
        if (origin && tick >= origin && tick - origin >= TP3_X4_T7_NS / period) {
            const int first_mark = !(held.late && held.latch == latch && held.xe == r->xe);
            if (!held.latch || held.xe != r->xe) held.first = latch;
            held.xe = r->xe;
            held.latch = latch;
            held.latch_tick = w[TP3_X4R_LATCH_TICK];
            held.late = 1;
            held.admit_tick = period < 1000000u ? tick : 0;
            if (first_mark) {
                if (!late_rec.latch) {
                    late_rec.latch = latch;
                    late_rec.raw_tick = held.latch_tick;
                    late_rec.served = 0;
                }
                qlog_printf("tp3_prod: TP3_LOG value late, latch %llu period %llu blocker %u site tp3_prod.c:%d\n",
                        (unsigned long long)latch, (unsigned long long)period, why, __LINE__);
            }
            return;
        }
    }
    if (held.latch == latch) {
        if (!held.admit_tick && !held.late && why == HOLD_NONE && !claim_open()) {
            held.admit_tick = w[TP3_X4R_TICK];
            held_log("admissible", latch, held.latch_tick, held.admit_tick, 0, 0, held.first, why);
        }
        return;
    }
    if (why == HOLD_NONE) {
        if (held.latch) {
            held_log("superseded-by-direct", latch, w[TP3_X4R_LATCH_TICK], 0, 0, 0, held.first, why);
            held.latch = 0;
            held.late = 0;
        }
        return;
    }
    if (!held.latch) {
        held.first = latch;
        held_log("begin", latch, w[TP3_X4R_LATCH_TICK], 0, 0, 0, latch, why);
    }
    held.xe = r->xe;
    held.latch = latch;
    held.latch_tick = w[TP3_X4R_LATCH_TICK];
    held.admit_tick = 0;
    held.late = 0;
}

/* A publication of latch count c took effect (seam g from report tick `tick`). */
static void held_served(const char *how, uint64_t xe, uint64_t c, uint64_t tick, uint64_t g)
{
    if (late_rec.latch && c >= late_rec.latch) late_rec.served = 1;
    if (!held.latch || held.xe != xe || c < held.latch) return;
    if (c == held.latch)
        held_log(how, c, held.latch_tick, held.admit_tick, tick, g, held.first, HOLD_NONE);
    else
        held_log("superseded-by-direct", c, 0, 0, tick, g, held.first, HOLD_NONE);
    held.latch = 0;
    held.late = 0;
}

/* a latch that waited behind a claim which was kept past it, or was
 * adopted, is a held value: T7 counts from its first admissible tick
 * (hold_observe). Its raw latch tick is only logged. first = the oldest latch
 * count this value supersedes. */
static void hold_open(uint64_t first)
{
    uint64_t w[TP3_X4R_END + 1];
    const uint64_t c0 = join.history[TP3_X4H_COUNT];
    if (x4_rep_read(w) || !(w[TP3_X4R_FLAGS] & TP3_X4F_VALID) || w[TP3_X4R_XE] != join.report[TP3_X4R_XE] ||
        w[TP3_X4R_LATCH] <= c0 || (held.latch == w[TP3_X4R_LATCH] && held.xe == w[TP3_X4R_XE])) return;
    if (!held.latch || held.xe != w[TP3_X4R_XE]) {
        held.first = first;
        held_log("begin", w[TP3_X4R_LATCH], w[TP3_X4R_LATCH_TICK], 0, 0, 0, held.first, HOLD_OPEN);
    }
    held.xe = w[TP3_X4R_XE];
    held.latch = w[TP3_X4R_LATCH];
    held.latch_tick = w[TP3_X4R_LATCH_TICK];
    held.admit_tick = 0;
    held.late = 0;
}

/* one line per claim that ends without adoption. batched = 0: the
 * generation ended before a private batch. batched = 1, pinned = 0: a prepared
 * batch was refused before PIN (reserve_why bits of committed_reserve, its
 * operands). pinned = 1: the pin was closed. Text only. */
static void claim_log(const char *how)
{
    char line[640];
    if (join.logged) return;
    join.logged = 1;
    int n = snprintf(line, sizeof line,
                     "tp3_prod: TP3_LOG claim %s latch %llu g %llu batched %d pinned %d seen %llu abort_why %d gen_code %d gen_reason "
                     "%d reserve_why %u a_g %llu reserve_g %llu ticks %llu period %llu frontier %llu claim_frontier %llu\n",
                     how, (unsigned long long)join.history[TP3_X4H_COUNT], (unsigned long long)join.g,
                     join.batched, join.pinned, (unsigned long long)join.seen, spare->outcome.abort_why,
                     spare->outcome.gen_code, spare->outcome.gen_reason, join.reserve_why,
                     (unsigned long long)join.reserve_a_g, (unsigned long long)join.reserve_g,
                     (unsigned long long)join.reserve_ticks, (unsigned long long)join.reserve_period,
                     (unsigned long long)join.reserve_frontier, (unsigned long long)join.submitted);
    if (n > 0) qlog_printf("%s", line);
}

/* the records behind "raw latch to takeover". Text only; no decision
 * reads them. raw_tick: the report tick RT marked NEW for that count (its
 * 256-tick origin ring; 0 = already overwritten). takeover: the first observed
 * report in which play has reached the publication's seam g; tick = that report
 * tick less the whole periods stream time has run past g. gap = 1: a report in
 * between showed no moving play, so tick is not exact. */
#define TAKE_N 4u
static struct { uint64_t xe, c, g, sid; int seen, gap; } take[TAKE_N];
static uint64_t latch_seen;

/* Stage 1 (spec ), READ-ONLY: the two RT print sites below copy the numbers they already print into statics (the print itself is unchanged); the section-start line _START reads them in bt_note. Producer thread only. */
static unsigned long long s1_latch_tick, s1_take_tick, s1_take_t_ns;
static long long s1_latch_ns;
#define S1P_LATCH(tick) (s1_latch_tick = (unsigned long long)(tick), s1_latch_ns = now_clk(CLOCK_MONOTONIC))
#define S1P_TAKE(tick, t_ns) (s1_take_tick = (unsigned long long)(tick), s1_take_t_ns = (unsigned long long)(t_ns))
static void latch_log(uint64_t c, uint64_t tick)
{
    uint64_t e[8];
    double net = -1.0;                                  /* -1 = history entry gone */
    if (!x4_hist_get(c, e)) memcpy(&net, &e[TP3_X4H_NET], sizeof net);
    qlog_printf("tp3_prod: TP3_LOG latch %llu raw_tick %llu net %.17g\n",
            (unsigned long long)c, (unsigned long long)tick, net); S1P_LATCH(tick);
}

static void latch_records(const uint64_t *w)
{
    const uint64_t latch = w[TP3_X4R_LATCH], tick = w[TP3_X4R_TICK];
    if (latch <= latch_seen) return;
    uint64_t next = latch_seen ? latch_seen + 1u : latch;
    if (latch - next >= TP3_X4_HIST) {
        next = latch - (TP3_X4_HIST - 1u);
        qlog_printf("tp3_prod: TP3_LOG latch_skipped through %llu\n", (unsigned long long)(next - 1u));
    }
    for (uint64_t t = tick >= TP3_X4_HIST ? tick - (TP3_X4_HIST - 1u) : 1u; t <= tick && next <= latch; t++) {
        const _Atomic uint64_t *o = segs->x4.origins.e[t % TP3_X4_HIST];
        if (atomic_load_explicit(&o[TP3_X4O_SEQ], memory_order_acquire) != t << 1) continue;
        const uint64_t f = atomic_load_explicit(&o[TP3_X4O_FLAGS], memory_order_relaxed);
        const uint64_t c = atomic_load_explicit(&o[TP3_X4O_LATCH], memory_order_relaxed);
        atomic_thread_fence(memory_order_acquire);
        if (atomic_load_explicit(&o[TP3_X4O_SEQ], memory_order_relaxed) != t << 1 ||
            !(f & TP3_X4F_NEW) || c < next || c > latch) continue;
        while (next < c) latch_log(next++, 0);
        latch_log(next++, t);
    }
    while (next <= latch) {
        latch_log(next, next == latch ? w[TP3_X4R_LATCH_TICK] : 0);
        next++;
    }
    latch_seen = latch;
}

/* ms -1.000 = the report tick did not keep counting (never subtract below 0) */
static void late_log(const char *how, uint64_t take_tick, uint64_t period)
{
    double ms = -1.0;
    if (!late_rec.latch) return;
    if (late_rec.raw_tick && take_tick >= late_rec.raw_tick)
        ms = (double)(take_tick - late_rec.raw_tick) * (double)period / 1e6;
    qlog_printf("tp3_prod: TP3_LOG late takeover latch %llu raw_tick %llu takeover_tick %llu ms %.3f how %s\n",
            (unsigned long long)late_rec.latch, (unsigned long long)late_rec.raw_tick,
            (unsigned long long)take_tick, ms, how);
    late_rec.latch = 0;
}

static void takeover_missed(unsigned i)
{
    qlog_printf("tp3_prod: TP3_LOG takeover latch %llu seam_g %llu not_observed\n",
            (unsigned long long)take[i].c, (unsigned long long)take[i].g);
    take[i].c = 0;
}

static void takeover_watch(uint64_t xe, uint64_t c, uint64_t g, uint64_t sid)
{
    if (product_role != TP3_ROLE_D2 || job_kind != 2 || !c) return;
    unsigned i = 0;
    while (i < TAKE_N - 1u && take[i].c) i++;
    if (take[i].c) takeover_missed(i);
    take[i].xe = xe;
    take[i].c = c;
    take[i].g = g;
    take[i].sid = sid;
    take[i].seen = take[i].gap = 0;
}

static void records_observe(const uint64_t *w)
{
    if (product_role != TP3_ROLE_D2 || job_kind != 2) return;
    latch_records(w);
    for (unsigned i = 0; i < TAKE_N; i++) {
        if (!take[i].c) continue;
        if (w[TP3_X4R_XE] != take[i].xe) {
            takeover_missed(i);
        } else if ((w[TP3_X4R_PLAY_ST] & 0x1ffffu) == (TP3_X2_ST_ACTIVE | TP3_X3_ST_PLAY << 8 | 1u << 16) &&
                   (w[TP3_X4R_FLAGS] & (TP3_X4F_PLAY_TIME | TP3_X4F_ZERO_PLAY_TIME)) &&
                   w[TP3_X4R_TAIL_SID] >= take[i].sid) {
            const uint64_t t = w[TP3_X4R_T_NS], at = take[i].g * 1000000u, p = w[TP3_X4R_PERIOD];
            if (t < at) {
                take[i].seen = 1;
                continue;
            }
            qlog_printf("tp3_prod: TP3_LOG takeover latch %llu seam_g %llu tick "
                            "%llu observed_tick %llu t_ns %llu period %llu gap %d\n",
                    (unsigned long long)take[i].c, (unsigned long long)take[i].g,
                    (unsigned long long)(w[TP3_X4R_TICK] - (t - at) / p), (unsigned long long)w[TP3_X4R_TICK],
                    (unsigned long long)t, (unsigned long long)p, take[i].gap); S1P_TAKE(w[TP3_X4R_TICK] - (t - at) / p, t);
            if (late_rec.latch && take[i].c >= late_rec.latch)
                late_log("in_move", w[TP3_X4R_TICK] - (t - at) / p, p);
            take[i].c = 0;
        } else if (take[i].seen) {
            take[i].gap = 1;
        }
    }
}

static void records_job_end(void)
{
    for (unsigned i = 0; i < TAKE_N; i++)
        if (take[i].c) takeover_missed(i);
}

/* Single producer, one exact-sid abandon outstanding at a time. Never
 * overwrite an unacknowledged abandonment, including across job/epoch
 * boundaries. The checker, not a local timeout, retires the pin. */
static int x4_abandon_drain(run_t *r)
{
    const uint64_t sid = atomic_load_explicit(&segc->steps.x4_abandon, memory_order_relaxed);
    const long long start = now_clk(CLOCK_MONOTONIC);
    while (sid && atomic_load_explicit(&segc->steps.x4_abandon_ack, memory_order_acquire) != sid) {
        int why = alive(r);
        if (why) return why;
        if (now_clk(CLOCK_MONOTONIC) - start > TP3P_WAIT_NS) return X4_AT(r);
        beat();
        nap_ns(TP3P_NAP_NS);
    }
    return 0;
}

static uint64_t x4_pser_ep = ~0ull, x4_pser_next;      /* the publication serial of the program epoch (producer thread only): monotonic, never reused, reset per epoch */
/* the producer's own count of the publication sids the CURRENT job drew (producer thread only, no other writer). job_slot zeroes it before the job's
 * first step; x4_snapshot counts at the one place a publication sid is drawn (publication:), before every shared word that can carry it: the checker claim
 * (x4_claim_sid), every x4_abandon store, the X1 head (build_publish runs only after x4_snapshot returned 0) and the keyed request (pin_private, after the head).
 * 0 at the end of a job = this job issued no publication and opened no checker claim: cancel_release takes that as condition 3 (nothing to retire). */
static uint64_t x4_pub_own;
static uint64_t x4_rest_sid, x4_rest_own;    /* producer thread only: the sid retired at the last restart, and x4_pub_own then */
/* the snapshot for job j into r (r->x4on = 1 on success): 0, or a TP3P_AB_* reason. WAITS (no deadline, beating, alive checked every pass; only these causes) while the report is
 * consistent and advancing but not plannable for a reason the operator owns: HOLD / inhibit / PAUSE, or a valid net of 0 (an override of 0 never publishes motion:
 * it is a normal rest; release needs a fresh valid unheld latch). TP3P_AB_X4 after TP3P_WAIT_NS without a usable report and without an operator-owned cause on an advancing report tick (RT not at the job's first move, exhausted, domain, reverse, abort, torn entry: bounded even while RT ticks), or when RT's report tick does not
 * advance, or at once for a configuration / position mismatch that cannot heal. */
static int open_apply(run_t *r, int m, int closed);
static double rec_way(uint64_t w5)      /* how far the job's numbers lie below those of a record of it */
{
    return w5 & TP3_X1_F_OPEN ? (double)((hjob.fr - TP3_X1_FRAME(w5)) & 63u) * TP3_S_FRAME : 0.0;
}
static uint32_t fr_behind(uint64_t sid, uint64_t g)     /* changes of the job's frame behind step g of publication sid */
{
    uint32_t n = 0u;
    while (n < 4u && n < hjob.nfc) {
        const unsigned k = (hjob.nfc - 1u - n) & 3u;
        if (sid > hjob.fc_sid[k] || (sid == hjob.fc_sid[k] && g > hjob.fc_g[k])) break;
        n++;
    }
    return n;
}
static void job_next_frame(run_t *r, uint64_t sid, uint64_t g)      /* behind step g of publication sid: every position kept for the job goes down by TP3_S_FRAME. What is built already keeps its numbers, its record names them */
{
    tp3g_ho_job *j = &hjob.j;
    int i;
    for (i = atomic_load_explicit(&hjob.tail, memory_order_relaxed); i < j->n; i++) {
        const unsigned q = TP3P_WM(i);
        j->rows[q].s0 -= TP3_S_FRAME;
        j->rows[q].s1 -= TP3_S_FRAME;
        j->tab[q].s0 -= TP3_S_FRAME;
        j->tab[q].s1 -= TP3_S_FRAME;
    }
    j->s_end -= TP3_S_FRAME;
    r->row = j->rows[TP3P_RM(j->n - 1)];
    for (i = 0; i < (int)IN_KEEP; i++) r->se[i] -= TP3_S_FRAME;
    r->stop_x -= TP3_S_FRAME;
    r->old_to -= TP3_S_FRAME;
    hjob.fr++;
    hjob.fq = UINT64_MAX;
    hjob.fc_sid[hjob.nfc & 3u] = sid;
    hjob.fc_g[hjob.nfc++ & 3u] = g;
    fprintf(TP3G_ERR, "tp3_prod: the zero point goes on by %.0f mm behind step %llu of publication %llu: frame %u, rows %d to %.9f\n", TP3_S_FRAME, (unsigned long long)g, (unsigned long long)sid, hjob.fr, j->n, j->s_end);
}
static int open_door(int m, int *closed)        /* how many of the m known rows are in the job's frame or the one before; a row of the next frame waits until the steps are there, and the close with it */
{
    double s1 = hjob.ws1;
    uint32_t wf = hjob.wf;
    int i;
    for (i = hjob.j.n; i < m; i++) {
        const tp3g_row *w = &hjob.j.rows[TP3P_RM(i)];
        if (tp3_s_follows(s1, w->s0) == 2 && ++wf > hjob.fr) break;
        s1 = w->s1;
    }
    if (i < m) *closed = 0;
    return i;
}
static double open_rest(run_t *r, const uint64_t *att)      /* where the machine rests, in the job's numbers; far from the zero point the job goes on in the next frame, with the start record */
{
    double x;
    memcpy(&x, &att[TP3_X4O_X], 8);
    x -= (double)fr_behind(att[TP3_X4O_PARENT], att[TP3_X4O_G]) * TP3_S_FRAME;
    if (x >= TP3_S_MOVE && !hjob.taken) {
        job_next_frame(r, att[TP3_X4O_PARENT], UINT64_MAX);
        x -= TP3_S_FRAME;
    }
    return x;
}
static int open_release(run_t *r, int need);
static int open_row_after(const tp3g_ho_job *j, double x);
static uint64_t row_words(uint64_t h, const tp3g_row *w, double rowF)       /* one row of the digest of a start record; the checker computes the same from its sealed chunks (ktab_add_r) */
{
    const double d[6] = { w->s0, w->s1, w->V, w->A, w->J, rowF };
    int q;
    for (q = 0; q < 6; q++) {
        uint64_t u;
        memcpy(&u, &d[q], sizeof u);
        h = tp3_x1_hash_word(h, u);
    }
    return h;
}
static void head_digest(int i)          /* rows come in order: at the post, then as they are taken over */
{
    hjob.hd[TP3P_WM(i)] = row_words(i ? hjob.hd[TP3P_WM(i - 1)] : TP3_X1_FNV0, &hjob.j.rows[TP3P_WM(i)], hjob.j.rowF[TP3P_WM(i)]);
}
#define OPEN_ROWS ((int)TP3_MAX_REGIONS + 32)      /* rows whose cells are out beyond the one the machine is in: realtime's window, and 32 for what is passed until the next block. At the first start too: a step waits until
 * the checker has taken in every cell that is out, at 0.12 ms per cell and more */
static int open_head_end(void)          /* rows up to the end that a start record of an open job declares: all, or the last chunk the checker can seal with the cells that are out (a cell needs its right neighbour); before the first start: that go out with it */
{
    const int n = hjob.j.n, tail = atomic_load_explicit(&hjob.tail, memory_order_relaxed), all = hjob.taken ? n : n - 1, c = hjob.cells_out > 0 ? hjob.cells_out : all < OPEN_ROWS ? all : OPEN_ROWS;
    int hn = c;
    if (hjob.taken && c >= n) return n;
    if (c <= tail) return 0;
    while (hn > tail && hjob.rowq[TP3P_RM(hn - 1)] >= hjob.rowq[TP3P_RM(c - 1)]) hn--;
    return hn > tail ? hn : 0;
}
int tp3_prod_open_ok(const uint64_t *rowq, int n)       /* tp3_prod.h: what open_head_end finds at the first start of a job with these rows */
{
    const int c = n - 1 < OPEN_ROWS ? n - 1 : OPEN_ROWS;
    return c > 0 && rowq[0] < rowq[c - 1];
}
static _Atomic int open_dry;            /* not 0: the job needs path beyond the rows known (their number), and the machine stands, or was not started on the job yet (tp3_prod_dry). Written by the producer's thread only */
static void dry_say(int n) { atomic_store_explicit(&open_dry, n, memory_order_relaxed); }
static int open_ahead(run_t *r, double x, int *why)     /* a restart needs path beyond the rest x: takes over what has come and sends its cells; 1 = the end it can declare lies beyond */
{
    int closed = atomic_load_explicit(&hjob.closed, memory_order_acquire), m = atomic_load_explicit(&hjob.avail, memory_order_acquire);
    int hn;
    m = open_door(m, &closed);
    *why = !hjob.taken && (closed || m > hjob.j.n) ? open_apply(r, m, closed) : 0;
    if (!*why) *why = open_release(r, open_row_after(&hjob.j, x) + OPEN_ROWS);
    if (*why) return 0;
    hn = open_head_end();
    return hn > 0 && x < hjob.j.rows[TP3P_RM(hn - 1)].s1;
}
static int x4_snapshot(run_t *r, const tp3g_ho_job *j)
{
    uint64_t w[TP3_X4R_END+1] = { 0u }, he[8] = { 0u }, att[16] = { 0u }, lastn = 0u, dig = TP3_X1_FNV0, rd = TP3_X1_FNV0;
    long long last, lost = 0;
    uint64_t zero_latch = 0, zero_origin[8], zero_move = 0;
    int why, k, hn;
again:
    why = x4_abandon_drain(r); dry_say(0);
    if (why) return why;
    dig = rd = TP3_X1_FNV0;
    last = now_clk(CLOCK_MONOTONIC);
    for (;;) {
        beat();
        why = alive(r);
        if (why) {
            return why;
        }
        if (x4_rep_read(w) == 0) {
            uint32_t fl = (uint32_t)(w[TP3_X4R_FLAGS] & 0xFFFFFFFFull);
            double net;
            memcpy(&net, &w[TP3_X4R_NET], sizeof net);
            if (w[TP3_X4R_TICK] > lastn) {
                /* only an OPERATOR-owned cause on an advancing RT tick re-arms the deadline: HOLD / inhibit / PAUSE, or a VALID finite net of
                 * exactly 0, each with RT at the job's first move and none of abort / reverse / domain / exhausted / not-COORD. Any other cause (RT never at the
                 * job's first move, EXHAUSTED, DOMAIN, REVERSE, abort, not COORD, a torn or unreadable latch entry) keeps the deadline of its first pass and ends
                 * with TP3P_AB_X4 after TP3P_WAIT_NS (loud), even while RT ticks. */
                const uint32_t opf = TP3_X4F_HOLD | TP3_X4F_INHIBIT | TP3_X4F_PAUSE;
                const uint32_t badf = TP3_X4F_ABORT | TP3_X4F_REVERSE | TP3_X4F_DOMAIN | TP3_X4F_EXHAUSTED;
                int at_job = r->recover ?
                    w[TP3_X4R_ACT_ISEQ] >= j->iseq_first && w[TP3_X4R_ACT_ISEQ] <= j->iseq_last :
                    w[TP3_X4R_ACT_ISEQ] == j->iseq_first;
                int opw = 0;
                if (at_job && (fl & TP3_X4F_COORD) && !(fl & badf) &&
                    w[TP3_X4R_XE] == r->xe && w[TP3_X4R_CFG] == j->cfg_id &&
                    tp3_x4_credit_period(w[TP3_X4R_PERIOD])) {
                    opw = (fl & opf) != 0;
                    if (!opw && (fl & TP3_X4F_VALID) && net == 0.0 &&
                        x4_move_matches(w[TP3_X4R_ACT_ISEQ], r->epoch, j->cfg_id, w[TP3_X4R_FLAGS] >> 32) &&
                        !x4_origin_get(w, att) && !x4_hist_get(w[TP3_X4R_LATCH], he) &&
                        he[TP3_X4H_NET] == w[TP3_X4R_NET] && he[TP3_X4H_FSF] == w[TP3_X4R_FSF] &&
                        he[TP3_X4H_FSR] == w[TP3_X4R_FSR] && he[TP3_X4H_VLIM] == w[TP3_X4R_VLIM] &&
                        he[TP3_X4H_ER] == w[TP3_X4R_FLAGS] >> 32) {
                        unsigned state = w[TP3_X4R_PLAY_ST] & 255u;
                        if (r->recover) {
                            opw = (fl & TP3_X4F_REST_ZERO) && att[TP3_X4O_JOB] == j->sid &&
                                  att[TP3_X4O_PARENT] && att[TP3_X4O_REST_SEQ];
                        } else {
                            opw = r->incumbent_sid ? state == TP3_X2_ST_WAIT &&
                                att[TP3_X4O_PARENT] == r->incumbent_sid && att[TP3_X4O_JOB] == j->sid :
                                state == TP3_X2_ST_NOSTREAM && !att[TP3_X4O_PARENT];
                        }
                        if (opw) {
                            if (zero_latch && (zero_move != w[TP3_X4R_ACT_ISEQ] ||
                                memcmp(zero_origin, &att[TP3_X4O_PARENT], sizeof zero_origin)))
                                return X4_AT(r);
                            zero_latch = w[TP3_X4R_LATCH];
                            zero_move = w[TP3_X4R_ACT_ISEQ];
                            memcpy(zero_origin, &att[TP3_X4O_PARENT], sizeof zero_origin);
                        }
                    }
                }
                lastn = w[TP3_X4R_TICK];
                if (opw) {
                    last = now_clk(CLOCK_MONOTONIC);            /* RT is alive and the operator holds the wait: no deadline */
                }
            }
            if (w[TP3_X4R_CFG] != j->cfg_id) {
                return X4_AT(r);                              /* the job's limits are no longer RT's: the epoch / cfg fence of the run decides (never planned under another cfg) */
            }
            if ((fl & TP3_X4F_VALID) && !(fl & TP3_X4F_STOP_PROGRESS) && w[TP3_X4R_LATCH] != 0u &&
                w[TP3_X4R_XE] == r->xe && net > 0.0 && tp3_isfinite(net) &&
                ((r->recover && (fl & TP3_X4F_REST_READY) &&
                  w[TP3_X4R_ACT_ISEQ] >= j->iseq_first && w[TP3_X4R_ACT_ISEQ] <= j->iseq_last) ||
                 (!r->recover && (w[TP3_X4R_PLAY_ST] & 0xffu) ==
                    (r->incumbent_sid ? TP3_X2_ST_WAIT : TP3_X2_ST_NOSTREAM) &&
                  w[TP3_X4R_ACT_ISEQ] == j->iseq_first))) {
                if (zero_latch) {
                    if (x4_origin_get(w, att)) goto retry_snapshot;
                    if (w[TP3_X4R_LATCH] <= zero_latch || w[TP3_X4R_ACT_ISEQ] != zero_move ||
                        memcmp(zero_origin, &att[TP3_X4O_PARENT], sizeof zero_origin))
                        return X4_AT(r);
                }
                if (x4_move_matches(w[TP3_X4R_ACT_ISEQ], r->epoch, j->cfg_id, w[TP3_X4R_FLAGS] >> 32) &&
                    x4_hist_get(w[TP3_X4R_LATCH], he) == 0 && he[TP3_X4H_NET] == w[TP3_X4R_NET] && he[TP3_X4H_FSF] == w[TP3_X4R_FSF] &&
                        he[TP3_X4H_FSR] == w[TP3_X4R_FSR] && he[TP3_X4H_VLIM] == w[TP3_X4R_VLIM] && he[TP3_X4H_ER] == (w[TP3_X4R_FLAGS] >> 32)) {
                    if (r->recover) {
                        if (x4_origin_get(w, att)) goto retry_snapshot;
                        uint64_t move = w[TP3_X4R_ACT_ISEQ];
                        uint64_t st = w[TP3_X4R_PLAY_ST];
                        if ((st != (TP3_X2_ST_NOSTREAM | TP3_X3_ST_REST << 8 | 1u << 16) &&
                             st != (TP3_X2_ST_WAIT | TP3_X3_ST_REST << 8 | 1u << 16)) ||
                            !att[TP3_X4O_REST_SEQ] || !att[TP3_X4O_PARENT] ||
                            att[TP3_X4O_JOB] != j->sid || att[TP3_X4O_REST_EFFECTS] < move ||
                            att[TP3_X4O_REST_EFFECTS] - move > 1u ||
                            att[TP3_X4O_W4] >= (w[TP3_X4R_LATCH] << 16)) return X4_AT(r);
                        if (!r->open || open_ahead(r, open_rest(r, att), &why)) { dry_say(0); break; }
                        if (why) return why;
                        last = now_clk(CLOCK_MONOTONIC); dry_say(hjob.j.n); goto retry_snapshot;        /* the machine stands safe, the path is still coming: no deadline */
                    }
                    {
                        if (!r->incumbent_sid) {
                            if (!x4_origin_get(w, att) && !att[TP3_X4O_PARENT]) break;
                            goto retry_snapshot;
                        }
                        uint64_t origin;
                        memcpy(&origin, &j->origin, sizeof origin);
                        if (!x4_origin_get(w, att) && att[TP3_X4O_PARENT] == r->incumbent_sid &&
                            w[TP3_X4R_PLAY_SID] == r->incumbent_sid && att[TP3_X4O_G] == 1u &&
                            att[TP3_X4O_JOB] == j->sid && att[TP3_X4O_X] == origin &&
                            !att[TP3_X4O_V] && !att[TP3_X4O_A] &&
                            att[TP3_X4O_W4] < (w[TP3_X4R_LATCH] << 16)) break;
                        return X4_AT(r);
                    }

                }
            }
        }
retry_snapshot:
        if (now_clk(CLOCK_MONOTONIC) - last > TP3P_WAIT_NS) {
            return X4_AT(r);
        }
        nap_ns(TP3P_NAP_NS);
    }
    if (late_rec.latch && w[TP3_X4R_LATCH] >= late_rec.latch &&
        tp3_x4_credit_period(w[TP3_X4R_PERIOD]))
        late_log("next_job", w[TP3_X4R_TICK], w[TP3_X4R_PERIOD]);
    if (j->epoch != x4_pser_ep) {
        x4_pser_ep = j->epoch;
        x4_pser_next = 0u;
    }
    if (x4_pser_next < (uint64_t)j->k || !tp3_x4_publication_sid(j->epoch, x4_pser_next))
        return X4_AT(r);
    r->sid = tp3_x4_publication_sid(j->epoch, x4_pser_next);
    x4_pub_own++;                                               /* this job drew a publication sid (counted before any word can carry it) */
    hn = j->n;                                                  /* rows the HEAD's end words declare */
    if (r->open) {                      /* the last chunk the checker can seal with the cells that are out; it reads the later ones from its own sealed chunks as they arrive */
        hn = open_head_end();
        if (hn < 1 || (j->n < 2 && !hjob.taken)) return X4_AT(r);
        rd = hjob.hd[TP3P_RM(hn - 1)];
    } else
        for (k = 0; k < hn; k++) rd = row_words(rd, &j->rows[k], j->rowF[k]);     /* the row digest: the producer's own copy of (s0, s1, V, A, J, rowF) */
    const int axes = ax_decide(j, he[TP3_X4H_NET], he[TP3_X4H_VLIM]);
    memset(r->x4rec, 0, sizeof r->x4rec);
    r->x4rec[TP3_X1_PR_TAG] = r->recover ? TP3_X1_REST_TAG : r->open ? TP3_X1_OTAG : TP3_X1_PTAG;
    r->x4rec[TP3_X1_PR_JOB] = j->sid;
    r->x4rec[TP3_X1_PR_PSER] = x4_pser_next++ | (axes ? TP3_X1_AXES : 0u);      /* consume before claiming, even on refusal */
    r->x4rec[TP3_X1_PR_CFG] = j->cfg_id;
    r->x4rec[TP3_X1_PR_LATCH] = w[TP3_X4R_LATCH];
    r->x4rec[TP3_X1_PR_NET] = he[TP3_X4H_NET];
    r->x4rec[TP3_X1_PR_FSF] = he[TP3_X4H_FSF];
    r->x4rec[TP3_X1_PR_FSR] = he[TP3_X4H_FSR];
    r->x4rec[TP3_X1_PR_VLIM] = he[TP3_X4H_VLIM];
    r->x4rec[TP3_X1_PR_ER] = he[TP3_X4H_ER];
    r->x4rec[TP3_X1_PR_LISEQ] = he[TP3_X4H_ISEQ];
    r->x4rec[TP3_X1_PR_ACT] = w[TP3_X4R_ACT_ISEQ];
    r->x4rec[TP3_X1_PR_SCALE] = he[TP3_X4H_NET];
    r->x4rec[TP3_X1_PR_ISEQ0] = j->iseq_first;
    r->x4rec[TP3_X1_PR_ISEQ1] = hn < j->n ? hjob.rowi[TP3P_RM(hn - 1)] : j->iseq_last;
    r->x4rec[TP3_X1_PR_SEQ0] = j->seq_first;
    r->x4rec[TP3_X1_PR_SEQ1] = hn < j->n ? hjob.rowq[TP3P_RM(hn - 1)] : j->seq_last;
    memcpy(&r->x4rec[TP3_X1_PR_ORIGIN], &j->origin, 8);
    if (r->open) memcpy(&r->x4rec[TP3_X1_PR_SEND], hjob.cells[TP3P_WM(hn - 1)] + 16 + 3 * 8, 8); else memcpy(&r->x4rec[TP3_X1_PR_SEND], &j->s_end, 8);     /* as the chunk names it */
    r->x4rec[TP3_X1_PR_ROWS] = rd;
    r->x4rec[TP3_X1_PR_REPORT] = w[TP3_X4R_TICK];
    r->x4g0 = 1u;
    if (r->recover) {
        r->x4rec[TP3_X1_PR_PARENT] = att[TP3_X4O_PARENT];
        r->x4rec[TP3_X1_PR_JOIN] = att[TP3_X4O_REST_SEQ];
        r->x4rec[TP3_X1_PR_PARENT_HASH] = att[TP3_X4O_HASH];
        const double rest = r->open ? open_rest(r, att) : 0.0; r->x4seam[0] = att[TP3_X4O_X]; if (r->open) memcpy(&r->x4seam[0], &rest, 8); /* V/A are the verified positive zeros */
    }
    for (k = 0; k < (int)TP3_X1_PRECW; k++) dig = tp3_x1_hash_word(dig, r->x4rec[k]);
    r->x4id[0] = j->cfg_id;
    r->x4id[1] = j->sid;
    r->x4id[2] = dig;
    r->x4w4 = w[TP3_X4R_LATCH] << 16;
    r->applied_latch = w[TP3_X4R_LATCH];
    memcpy(&r->x4s, &he[TP3_X4H_NET], sizeof r->x4s);
    memcpy(&r->x4vlim, &he[TP3_X4H_VLIM], sizeof r->x4vlim);
    if (!(tp3_isfinite(r->x4vlim) && r->x4vlim >= 0.0)) {
        return X4_AT(r);
    }
    {
        /* The publication-specific pin binds both RT's actual latch and
         * exact report origin. Only this sid's acknowledgement grants
         * publication; a repeated latch alone is not an acknowledgement. */
        const uint64_t c = w[TP3_X4R_LATCH];
        long long t0 = now_clk(CLOCK_MONOTONIC);
        atomic_store_explicit(&segc->steps.x4_claim, c, memory_order_relaxed);
        atomic_store_explicit(&segc->steps.x4_claim_tick, w[TP3_X4R_TICK], memory_order_relaxed);
        atomic_store_explicit(&segc->steps.x4_claim_sid, r->sid, memory_order_release);
        for (;;) {
            uint64_t ack = atomic_load_explicit(&segc->steps.x4_pin, memory_order_acquire);
            if (ack == r->sid) {
                break;
            }
            if (ack == (r->sid | TP3_X1_PIN_LOST)) {
                /* the checker came late: the report it was to keep had been written over. The number goes back, a new report under a new one is asked for, for as long as the other waits last */
                const long long at = now_clk(CLOCK_MONOTONIC);
                atomic_store_explicit(&segc->steps.x4_abandon, r->sid, memory_order_release);
                lost = lost ? lost : at;
                why = alive(r);
                if (why) return why;
                if (at - lost > TP3P_WAIT_NS) return X4_AT(r);
                beat();
                nap_ns(TP3P_NAP_NS);
                goto again;
            }
            beat();
            why = alive(r);
            if (why) {
                atomic_store_explicit(&segc->steps.x4_abandon, r->sid, memory_order_release);
                return why;
            }
            if (now_clk(CLOCK_MONOTONIC) - t0 > TP3P_WAIT_NS) {
                atomic_store_explicit(&segc->steps.x4_abandon, r->sid, memory_order_release);
                return X4_AT(r);
            }
            nap_ns(TP3P_NAP_NS);
        }
    }
    if (product_role == TP3_ROLE_D2) {
        r->bank = free_bank(r->xe, r->incumbent_sid, w);
        if (r->bank == 4) {
            atomic_store_explicit(&segc->steps.x4_abandon, r->sid, memory_order_release);
            return X4_AT(r);
        }
        fifo_bank[r->bank].xe = r->xe;
        fifo_bank[r->bank].sid = r->sid;
    }
    r->x4on = 1;
    held_served("served-from-rest", r->xe, w[TP3_X4R_LATCH], w[TP3_X4R_TICK], 0);       /* a held value taken up by a start from rest */
    takeover_watch(r->xe, r->x4rec[TP3_X1_PR_LATCH], r->x4g0, r->sid);
    return 0;
}

/* RT's generation-flux word (Seg-I reserved_od287[TP3_SEGI_GENW]): odd from before RT's flush of a stream generation until after its ack word x3_ctl.xe AND its new checker snapshot are published (tp3_x3.c gen_close_pub). */
static uint64_t flux_now(void)
{
    return __atomic_load_n(&segi->reserved_od287[TP3_SEGI_GENW], __ATOMIC_ACQUIRE);
}

/* a live run takes its xe only from a CLOSED flux window: the flux word is even, xe is read, the flux word is read again and is the same. The run keeps that word (r->gen_w); alive then fails the moment RT opens
 * the next transition, which includes the flush window in which the old ctl->xe is still readable. Bounded wait (the window closes at the end of RT's tick), beating. 0 or a TP3P_AB_* reason */
static int run_flux_take(run_t *r)
{
    long long t0 = now_clk(CLOCK_MONOTONIC);
    for (;;) {
        const uint64_t g0 = flux_now();
        if (!(g0 & 1u)) {
            r->xe = xe_now();
            atomic_thread_fence(memory_order_acquire);
            if (flux_now() == g0) {
                r->gen_w = g0;
                return 0;
            }
        }
        beat();
        if (atomic_load_explicit(&quit_flag, memory_order_relaxed)) {
            return TP3P_AB_QUIT;
        }
        if (now_clk(CLOCK_MONOTONIC) - t0 > TP3P_WAIT_NS) {
            return TP3P_AB_EPOCH;
        }
        nap_ns(TP3P_NAP_NS);
    }
}

/* 0 = still the section's world; else a TP3P_AB_* reason */
static int alive(const run_t *r)
{
    if (!r->publish) {
        return atomic_load_explicit(&quit_flag, memory_order_relaxed) ? TP3P_AB_QUIT : 0;
    }
    if (atomic_load_explicit(&quit_flag, memory_order_relaxed)) {
        return TP3P_AB_QUIT;
    }
    {   /* ONE coherent generation: RT's epoch and the executor stream epoch xe (= E << 32 | gen) are each sampled once and must agree in their high word (RT stores xe, then rt_epoch: a pair seen apart is a transition under way),
         * and both must still be the run's own saved ones. A saved pair that was never coherent (r->xe taken while RT was between its two stores) fails here at the run's first call */
        const uint64_t ep = atomic_load_explicit(&segi->rt_epoch, memory_order_acquire);
        const uint64_t xn = xe_now();
        if (ep != r->epoch || atomic_load_explicit(&segi->lim_cur, memory_order_acquire) != r->cfg || xn != r->xe || (xn != 0u && (xn >> 32) != ep)) {   /* xn == 0: no X3 stream epoch is published (the stage without it): only the saved-value compares apply */
            return TP3P_AB_EPOCH;
        }
        if (flux_now() != r->gen_w) {                           /* read LAST: RT opens the flux word before it flushes (old ctl->xe still readable) and closes it after ctl->xe and the new snapshot, so an unchanged even word proves no transition began before ep / xn were read */
            return TP3P_AB_EPOCH;
        }
    }
    return 0;
}

/* ---- hashing and rows ---- */
static uint64_t fnv(uint64_t h, const void *p, size_t n)
{
    const unsigned char *q = p;
    size_t i;
    for (i = 0; i < n; i++) {
        h ^= q[i];
        h *= 0x100000001b3ull;
    }
    return h;
}

static uint64_t fnvd(uint64_t h, double d)
{
    return fnv(h, &d, sizeof d);
}

static double tok_h(const tp3g_tok *t)
{
    return t->lng ? t->h : TP3G_T;      /* a short token is the grid piece (the gate reads it the same way, tp3g_cap_pieces) */
}

/* ---- publishing (live only) ---- */
static int issue_cut(void *ctx, uint64_t pos);
static int open_entry_release(run_t *r, const unsigned char *rec);
static int put_wait_entry(run_t *r, const unsigned char *rec, uint64_t gidx, uint32_t flags, int is_head,
                          const uint64_t *id, const uint64_t *head_record)
{
    long long t0 = 0, last = 0;
    uint64_t cons0 = atomic_load_explicit(&segc->steps.cons, memory_order_acquire), prod;
    int waited = 0, why;
    for (;;) {
        beat();
        why = alive(r);
        if (why) {
            if (waited) {
                tp3_prod_event(TP3P_EV_WAIT_END, (uint64_t)(now_clk(CLOCK_MONOTONIC) - t0), 1u, 0u);
            }
            return why;
        }
        if (r->x4on) {
            uint64_t w[TP3_X4R_END+1];
            if (!r->reserved) return X4_AT(r);
            if (!x4_rep_read(w) && w[TP3_X4R_XE] == r->xe &&
                w[TP3_X4R_CFG] == r->cfg && w[TP3_X4R_VCONS] <= w[TP3_X4R_VPROD])
                x1f_xc_retire(&xcy, r->xe, w[TP3_X4R_TAIL_SID], w[TP3_X4R_PENDING_SID]);
        }
        if (r->open && (why = open_entry_release(r, rec)) != 0) return why;    /* the pair's cells first */
        int put = x1f_put_entry_guarded(&segc->steps, rec, r->xe, 0, &xcy, id,
                                       head_record, r->x4on ? issue_cut : NULL, r);
        if (put == 0) {   /* v15: the identity words with every entry, the record with the HEAD */
            break;
        }
        if (!waited) {
            waited = 1; pr_pub_holds++;
            t0 = last = now_clk(CLOCK_MONOTONIC);
            prod = atomic_load_explicit(&segc->steps.prod, memory_order_relaxed);
            tp3_prod_event(TP3P_EV_WAIT_BEGIN, prod, cons0, 0u);
        } else {
            uint64_t c = atomic_load_explicit(&segc->steps.cons, memory_order_acquire);
            long long now = now_clk(CLOCK_MONOTONIC);
            if (c != cons0) {
                cons0 = c;
                last = now;
            } else if (now - last > TP3P_WAIT_NS) {
                tp3_prod_event(TP3P_EV_WAIT_END, (uint64_t)(now - t0), 1u, 0u);
                return TP3P_AB_WAIT;
            }
        }
        nap_ns(TP3P_NAP_NS);
    }
    if (waited) {
        tp3_prod_event(TP3P_EV_WAIT_END, (uint64_t)(now_clk(CLOCK_MONOTONIC) - t0), 0u, 0u);
    }
    prod = atomic_load_explicit(&segc->steps.prod, memory_order_relaxed);
    if (r->x4on) {
        uint64_t owner = x1f_u64(rec + 32u + 16u);
        if (product_role == TP3_ROLE_D2) {
            for (unsigned bank = 0; bank < 4; bank++) {
                if (fifo_bank[bank].xe != r->xe || fifo_bank[bank].sid != owner) continue;
                incumbent_row *saved = &fifo_bank[bank].rows[gidx % FIFO_ROWS];
                if (saved->sid == owner && saved->entry.g == gidx) saved->cserial = prod;
                break;
            }
        }
        if (owner == r->sid) r->submitted_g = gidx;
        r->published++;
        r->reserved--; /* release-store of Seg-C prod transferred this exact slot */
        if (is_head) r->head_published = 1;
    }
    if (is_head) {
        tp3_prod_event(TP3P_EV_HEAD_PUB, prod, gidx, atomic_load_explicit(&segc->chunks.prod, memory_order_acquire));
    } else {
        tp3_prod_event(TP3P_EV_ENT_PUB, prod, gidx, flags);
    }
    return 0;
}

/* the cell, once, before the HEAD: the chunk must already be in the chunk ring (actual happens-before: the ring's own prod index, acquire) */
static int put_cell_once(run_t *r)
{
    unsigned char rec[80];
    long long t0 = now_clk(CLOCK_MONOTONIC), last = t0;
    int why;
    uint64_t seen = atomic_load_explicit(&segc->chunks.prod, memory_order_acquire);
    if (seen < r->chunk_prod) {
        return TP3P_AB_CHUNK;           /* the chunk is not visible: the cell would precede its chunk */
    }
    memset(rec, 0, sizeof rec);
    {
        uint32_t nf = X1F_NOFLIP;
        memcpy(rec, &nf, 4);
    }
    memcpy(rec + 16 + 2 * 8, &r->row.s0, 8);
    memcpy(rec + 16 + 3 * 8, &r->row.s1, 8);
    memcpy(rec + 16 + 4 * 8, &r->row.V, 8);
    memcpy(rec + 16 + 5 * 8, &r->row.A, 8);
    memcpy(rec + 16 + 6 * 8, &r->row.J, 8);
    /* v28: the cell section key, seq0 + 1, BEFORE the first cell; the -g pilot's one section is the epoch's first chunk (seq0 = 0) */
    why = alive(r);                                       /* the descriptor store never precedes the liveness check of the publication loop below (quit, program epoch, cfg, xe, flux) */
    if (why) {
        return why;
    }
    tp3_x1_sec_publish(&segc->cells, 1u, r->xe);          /* key + stream-epoch tag, sole writer */
    for (;;) {
        beat();
        why = alive(r);
        if (why) {
            return why;
        }
        if (x1f_put_cell_m(&segc->cells, rec, r->xe, 1) == 0) {
            break;
        }
        if (now_clk(CLOCK_MONOTONIC) - last > TP3P_WAIT_NS) {
            return TP3P_AB_WAIT;
        }
        nap_ns(TP3P_NAP_NS);
    }
    (void)t0;
    tp3_prod_event(TP3P_EV_CELL_PUB, atomic_load_explicit(&segc->cells.cprod, memory_order_relaxed), r->xe, r->cfg);
    return 0;
}

/* the job's n cells (tp3g_cells_of_job records of the copied job), in row order, once, immediately before the HEAD (put_cell_once's point). The chunk
 * ring must already hold the section's closing chunk (the same happens-before). Every cell: beat, alive (quit, program epoch, lim_cur, xe), then the carrier
 * with the last-cell mark on the closed D2 or standard-role job ( B). A full cell ring waits, and the wait ends with TP3P_AB_WAIT after TP3P_WAIT_NS without consumer
 * progress (ccons unchanged), as put_wait_entry. One TP3P_EV_CELL_PUB per cell. 0 or TP3P_AB_*: what is already in the ring stays (the old xe's, flushed by RT /
 * the checker on an epoch change), nothing more is published */
static int put_cells_range(run_t *r, int from, int to);
static int put_cells_job(run_t *r)
{
    int why;
    uint64_t seen = atomic_load_explicit(&segc->chunks.prod, memory_order_acquire);
    if (!r->cells || r->ncells < 1 || r->ncells > TP3G_CELLS_CAP) {
        return TP3P_AB_CAP;
    }
    if (seen < r->chunk_prod) {
        return TP3P_AB_CHUNK;           /* the cells would precede their chunk */
    }
    /* v28: the cell section key of this stream epoch = the job's first chunk seq + 1, written BEFORE the first cell; that cell's release fence and cprod release store publish it.
     * Not rewritten on a resume or a bridge (no cells, same section); never while an older job's cells are pending (rearm stage 1 drain) */
    why = alive(r);                                       /* the descriptor store never precedes the liveness check of the publication loop below (quit, program epoch, cfg, xe, flux) */
    if (why) {
        return why;
    }
    tp3_x1_sec_publish(&segc->cells, hjob.j.seq_first + 1u, r->xe);   /* key + stream-epoch tag, sole writer */
    { const int all = r->open && !hjob.taken ? r->ncells - 1 : r->ncells; return put_cells_range(r, 0, r->open && all > OPEN_ROWS ? OPEN_ROWS : all); }     /* an open job: the rest goes out with the motion (open_release) */
}
static int put_cells_range(run_t *r, int from, int to)
{
    int i, why;
    for (i = from; i < to; i++) {
        uint64_t cc0 = atomic_load_explicit(&segc->cells.ccons, memory_order_acquire);
        long long last = now_clk(CLOCK_MONOTONIC);
        for (;;) {
            beat();
            why = alive(r);
            if (why) {
                return why;
            }
            /* The initial HEAD owns the whole validated table. A moving or
             * resumed publication shares its parent's cells in this xe.
             *  B ( B): the standard role closes its
             * stream with the same mark on the same final cell, in the same
             * publication order (x1f_put_cell_m: mark word, release fence,
             * cseq last, cprod); checker and X4 credit unchanged.  /
             * E3 closes its 16-cell stream with it too (D2, std same). */
            int mark_last = (product_role == TP3_ROLE_D2 || product_role == TP3_ROLE_STANDARD || product_role == TP3_ROLE_E3) && job_kind == 2 &&
                r->cells == hjob.cells && r->ncells == hjob.ncells &&
                i + 1 == r->ncells;
            if (x1f_put_cell_m(&segc->cells, r->cells[r->cells == hjob.cells ? (int)TP3P_RM(i) : i], r->xe, mark_last) == 0) {
                if (mark_last) job_cell_mark = 1;
                break;
            }
            {
                uint64_t c = atomic_load_explicit(&segc->cells.ccons, memory_order_acquire);
                long long now = now_clk(CLOCK_MONOTONIC);
                if (c != cc0) {
                    cc0 = c;
                    last = now;
                } else if (now - last > TP3P_WAIT_NS) {
                    return TP3P_AB_WAIT;
                }
            }
            nap_ns(TP3P_NAP_NS);
        }
        r->cells_pub++;
        if (r->open) hjob.cells_out = i + 1;
        tp3_prod_event(TP3P_EV_CELL_PUB, atomic_load_explicit(&segc->cells.cprod, memory_order_relaxed), r->xe, r->cfg);
    }
    return 0;
}

/* One publisher thread. An older complete checker checkpoint only overcounts
 * later refusals. Its private deferred slot can seal even after Ccons moved.
 * All slot offsets below are absolute positions in their respective rings. */
enum { BATCH_MORE = 2, BATCH_OPERATOR_WAIT };
#define TP3P_F_REST (1u << 31)          /* only in batch[].flags, never in a record: a short group may go out as at the end of a job: its last step ends at rest on a planned stop, or the generator has to wait for the machine (open_grow) */

/* ---- : per-batch timing, producer thread only. Read-only on product state: no extra report read (x4_rep_read has side effects), the snapshot is the report
 * reserve_batch already took. Records go into a static ring and are printed after the job, so the publish path does no stdio ---- */
/* TP3P_BT_BEGIN */
#define BT_MAX 8192u
#define RESERVE_NONE 0x7fffffffffffffffll
typedef struct {
    long long start, end, pub, gen, cand, lag, margin_ns;
    uint64_t sid, g0, g1;
    int why, private_first, has_lag, has_margin;
    unsigned q_count;
    long long gap_ns;
    long long serial_ns;                /* build start minus the previous publish of the same sid (negative = built ahead of the hand-over) */
    int has_serial;
    unsigned s7_calls, qm_why; int s1i; uint64_t sec; long c6[6];          /* s7_run entries while this batch was built; q_may site that refused queueing it (0 = queued) */
} bt_rec_t;
static bt_rec_t bt_ring[BT_MAX];
static long long bt_last_pub_ns;        /* publish time of the last published record, and its sid (a new sid has no previous publish: serial_ms na) */
static uint64_t bt_last_sid;
static long long bt_follow_ns = -1;     /* late batch only: time already spent on the stored stop (RT FOLLOW_NS), set by late_report */
static _Atomic uint64_t bt_n, bt_done, bt_drop;    /* written by the calculating thread / written out / found the ring full */
static long long bt_cand_total;         /* ns spent in service_candidate / wait_receipts called from publish_ordinary */
static struct { uint64_t flags, t_ns, vcons, upper; int valid; } bt_rep;
/* ----  Stage 1 (spec ): READ-ONLY cost / refusal counters of the generator, printed beside the  batch lines. Nothing here is read by a decision of the producer or the generator.
 * Per batch: bt_c6_take (below) takes the per-batch vector from the stream result; bt_note copies it into the small ring s1_ring ONLY for a gated batch (gen_ms >= 2.0 or s7_calls >= 8), so bt_rec_t does not grow beyond one int that fits
 * its padding; bt_flush prints it as its own line _BATCH right after the  line of the same batch, the section-start line _START, and (after the loop) the heavy head rows _HROW. The run totals are printed once at exit (_SUM). ---- */
#define S1_RING 1024u                                               /* gated batches kept between two flushes ( 3.2(a); lost 147 at 256); more are counted in s1_rdrop and the batch is named in the notes_BATCH_DROPPED */
#define S1_SEC 128u                                                 /* section records (latch / takeover ticks per sid) */
typedef struct { uint64_t sid, g0, g1; long v[S1_NVB]; } s1b_t;
typedef struct { uint64_t sid, latch_tick, take_tick, take_t_ns; long long latch_ns; } s1sec_t;
static s1b_t s1_ring[S1_RING];
static s1sec_t s1_sec[S1_SEC];
static _Atomic uint64_t s1_rdone; static uint64_t s1_rn, s1_rdrop, s1_secn, s1_sec_sid, s1_ngated;
static long s1_tot[S1_NV];
static int s1_started;
_Static_assert(sizeof(s1_ring) <= 1048576u, "the Stage 1 batch ring must stay below 1 MiB");
/* ( 3.2(b)): every line goes to a private stream on a copy of fd 2, fully buffered and flushed at the line's end: one write per line, so another process cannot cut it. Fallback: stderr. */
static FILE *s1_out;
static void s1_open_out(void)
{
    static char buf[65536];
    int fd = dup(2);
    FILE *f = fd >= 0 ? fdopen(fd, "w") : NULL;

    if (f && setvbuf(f, buf, _IOFBF, sizeof(buf))) {
        fclose(f);                                                  /* closes fd too */
        f = NULL;
    } else if (!f && fd >= 0)
        close(fd);
    s1_out = f ? f : stderr;
}
static void s1_bol(void)                                            /* before a line: what stderr holds goes out first (the line of the batch stays before its _BATCH) */
{
    if (!s1_out)
        s1_out = stderr;
    fflush(stderr);
    flockfile(s1_out);
}
static void s1_eol(void)
{
    fputc('\n', s1_out);
    fflush(s1_out);
    funlockfile(s1_out);
}
enum { S1O_HB0 = 1, S1O_HB1 = S1O_HB0 + S1_H_N, S1O_SS0 = S1O_HB1 + S1_H_N, S1O_SS1 = S1O_SS0 + S1_B_N, S1O_CN = S1O_SS1 + S1_B_N, S1O_CNS = S1O_CN + S1_K_N,
       S1O_GR = S1O_CNS + S1_K_N, S1O_RH = S1O_GR + S1_K_N, S1O_CUT = S1O_RH + S1_HIST, S1O_WN = S1O_CUT + S1_C_N, S1O_WNS = S1O_WN + S1_W_N,
       S1O_RMAX = S1O_WNS + S1_W_N };                               /* the offsets of tp3g_s1_flat's per-batch part */
_Static_assert(S1O_RMAX == S1_NVB - 1, "the per-batch vector layout of tp3g_s1_flat");
static void s1_pl(const long *v, int n)                             /* a comma list of longs */
{
    int i;

    for (i = 0; i < n; i++) {
        if (i)
            fputc(',', s1_out);
        fprintf(s1_out, "%ld", v[i]);
    }
}
static void s1_pn(const char *const *nm, int n)                     /* a comma list of names */
{
    int i;

    for (i = 0; i < n; i++) {
        if (i)
            fputc(',', s1_out);
        fputs(nm[i], s1_out);
    }
}
static void s1_start(void)                                          /* once, in the producer's first alloc_bufs: the name tables and the clock pair cost (spec 3b, control C5: pair_ns_min <= 200) */
{
    long long mn = 0, mean = 0;

    if (s1_started || !outp[0])         /* the statistics of the generator only beside evidence files */
        return;
    s1_started = 1;
    s1_open_out();
    tp3g_s1_clk_cal(4096, &mn, &mean);
    s1_bol();
    fprintf(s1_out, "tp3_prod: TP3_NAMES kinds ");
    s1_pn(tp3g_s1_kname, S1_K_N);
    fprintf(s1_out, " work ");
    s1_pn(tp3g_s1_wname, S1_W_N);
    fprintf(s1_out, " bins ");
    s1_pn(tp3g_s1_bname, S1_B_N);
    fprintf(s1_out, " hb ");
    s1_pn(tp3g_s1_hname, S1_H_N);
    fprintf(s1_out, " cut ");
    s1_pn(tp3g_s1_cname, S1_C_N);
    fprintf(s1_out, " hist 0,1,2,3,4,5,6,7,8+ nv %d nvb %d sizeof_bt_rec %lu sizeof_s1b %lu s1_ring %u s1_ring_bytes %lu", S1_NV, S1_NVB,
            (unsigned long)sizeof(bt_rec_t), (unsigned long)sizeof(s1b_t), S1_RING, (unsigned long)sizeof(s1_ring));
    s1_eol();
    tp3g_s1_print_names(s1_out);                                    /* the second _NAMES line (ss_stage, skn) */
    s1_bol();
    fprintf(s1_out, "tp3_prod: TP3_CLK pair_ns_min %lld pair_ns_mean %lld clock CLOCK_MONOTONIC", mn, mean);
    s1_eol();
}
static const s1sec_t *s1_sec_find(uint64_t sec, uint64_t sid)      /* sec = the count of section records when the batch was noted: its own is the last of them */
{
    const s1sec_t *q = sec ? &s1_sec[(sec - 1u) % S1_SEC] : NULL;

    return q && q->sid == sid ? q : NULL;

}
static void s1_take(run_t *r, const generation *g)                  /* in bt_c6_take: this batch's part of the stream result's counters, and the run totals */
{
    long cur[S1_NV];
    int i;

    if (g && g->wres)
        tp3g_s1_flat(&g->wres->r.st, cur);
    else
        for (i = 0; i < S1_NV; i++)
            cur[i] = 0;
    for (i = 0; i < S1_NV; i++) {
        const int mx = i == S1_NVB - 1 || (i >= S1_NVB && i < S1_NVB + S1_K_N);       /* row_calls_max and call_max_ns are running maxima */
        const long d = mx ? cur[i] : (cur[i] >= r->last_s1[i] ? cur[i] - r->last_s1[i] : cur[i]);

        if (i < S1_NVB)
            r->bt_s1[i] = d;
        if (mx) {
            if (d > s1_tot[i])
                s1_tot[i] = d;
        } else
            s1_tot[i] += d;
        r->last_s1[i] = cur[i];
    }
}
static void s1_note(const run_t *r, bt_rec_t *e)                    /* at the end of bt_note: gate, copy into the ring, section record, heavy-row stamp */
{
    const long *src = r->bt_q ? r->q_s1[r->bt_slot] : r->bt_s1;
    int i;

    e->s1i = -1;
    for (i = 0; i < tp3g_s1_hrow_n; i++)
        if (!tp3g_s1_hrow_ring[i].sid)
            tp3g_s1_hrow_ring[i].sid = (unsigned long long)r->sid;       /* the rows closed since the last note belong to this batch's section */
    if (!s1_secn || r->sid != s1_sec_sid) {
        s1sec_t *q = &s1_sec[s1_secn % S1_SEC];

        q->sid = r->sid;
        q->latch_tick = s1_latch_tick;
        q->take_tick = s1_take_tick;
        q->take_t_ns = s1_take_t_ns;
        q->latch_ns = s1_latch_ns;
        s1_secn++;
        s1_sec_sid = r->sid;
    } e->sec = s1_secn;
    if (!((double)e->gen / 1e6 >= 2.0 || e->s7_calls >= 8u))
        return;
    s1_ngated++;
    if (s1_rn - s1_rdone >= (uint64_t)S1_RING) {
        s1_rdrop++;
        e->s1i = -2;
        return;
    }
    s1_ring[s1_rn % (uint64_t)S1_RING].sid = e->sid;
    s1_ring[s1_rn % (uint64_t)S1_RING].g0 = e->g0;
    s1_ring[s1_rn % (uint64_t)S1_RING].g1 = e->g1;
    for (i = 0; i < S1_NVB; i++)
        s1_ring[s1_rn % (uint64_t)S1_RING].v[i] = src[i];
    e->s1i = (int)(s1_rn % (uint64_t)S1_RING);
    s1_rn++;
}
static long s1_sum(const long *v, int n)
{
    long s = 0;
    int i;

    for (i = 0; i < n; i++)
        s += v[i];
    return s;
}
static void s1_print_batch(const bt_rec_t *e)                       /* the own line of a gated batch, spec section 4 */
{
    const long *v;
    long us[S1_K_N], wus[S1_W_N], t0, t1;
    int i;

    if (e->s1i == -2) {
        s1_bol();
        fprintf(s1_out, "tp3_prod: TP3_BATCH_DROPPED sid %#llx grid %llu..%llu s7_calls %u", (unsigned long long)e->sid, (unsigned long long)e->g0,
                (unsigned long long)e->g1, e->s7_calls);
        s1_eol();
        return;
    }
    if (e->s1i < 0)
        return;
    v = s1_ring[e->s1i].v;
    for (i = 0; i < S1_K_N; i++)
        us[i] = v[S1O_CNS + i] / 1000;
    for (i = 0; i < S1_W_N; i++)
        wus[i] = v[S1O_WNS + i] / 1000;
    t0 = s1_sum(v + S1O_HB1, S1_H_N);
    t1 = s1_sum(v + S1O_GR, S1_K_N);
    s1_bol();
    fprintf(s1_out, "tp3_prod: TP3_BATCH sid %#llx grid %llu..%llu rows_gen %ld s7_calls %u pp_hb %ld hb_blk ", (unsigned long long)e->sid,
            (unsigned long long)e->g0, (unsigned long long)e->g1, v[0], e->s7_calls, t0);
    s1_pl(v + S1O_HB0, S1_H_N);
    fprintf(s1_out, " hb_pp ");
    s1_pl(v + S1O_HB1, S1_H_N);
    fprintf(s1_out, " hbss_blk ");
    s1_pl(v + S1O_SS0, S1_B_N);
    fprintf(s1_out, " hbss_pp ");
    s1_pl(v + S1O_SS1, S1_B_N);
    fprintf(s1_out, " call_n ");
    s1_pl(v + S1O_CN, S1_K_N);
    fprintf(s1_out, " call_us ");
    s1_pl(us, S1_K_N);
    fprintf(s1_out, " gate_refused %ld row_hist ", t1);
    s1_pl(v + S1O_RH, S1_HIST);
    fprintf(s1_out, " row_max %ld cut ", v[S1O_RMAX]);
    s1_pl(v + S1O_CUT, S1_C_N);
    fprintf(s1_out, " commit_blk_n %ld commit_blk_us %ld commit_row_n %ld commit_row_us %ld", v[S1O_WN + S1_W_COMMIT_BLK], wus[S1_W_COMMIT_BLK],
            v[S1O_WN + S1_W_COMMIT_ROW], wus[S1_W_COMMIT_ROW]);
    s1_eol();
}
static uint64_t s1_st_sid, s1_st_g0, s1_fl_sid;                     /* _START: the section being collected, and the last published record seen in flush order */
static long long s1_st_prev_pub, s1_st_build, s1_st_first_pub, s1_fl_pub;
static uint64_t s1_st_prev_sid;
static double s1_st_gen_ms, s1_st_run_min;
static long s1_st_calls, s1_st_nb;
static int s1_st_open, s1_st_any, s1_st_has_run, s1_st_late; static uint64_t s1_st_sec;
static void s1_st_print(void)
{
    const s1sec_t *q = s1_sec_find(s1_st_sec, s1_st_sid);

    s1_bol();
    fprintf(s1_out, "tp3_prod: TP3_START sid %#llx prev_sid %#llx prev_last_pub_ns %lld new_build_start_ns %lld first_pub_ns %lld", (unsigned long long)s1_st_sid,
            (unsigned long long)s1_st_prev_sid, s1_st_prev_pub, s1_st_build, s1_st_first_pub);
    if (s1_st_prev_pub > 0)
        fprintf(s1_out, " gap_prev_pub_to_build_ms %.3f", (double)(s1_st_build - s1_st_prev_pub) / 1e6);
    else
        fprintf(s1_out, " gap_prev_pub_to_build_ms na");
    if (q)
        fprintf(s1_out, " rt_latch_tick %llu rt_takeover_tick %llu rt_takeover_t_ns %llu rt_latch_ns %lld rt_latch_ns_clock producer_monotonic", (unsigned long long)q->latch_tick,
                (unsigned long long)q->take_tick, (unsigned long long)q->take_t_ns, q->latch_ns);
    else
        fprintf(s1_out, " rt_latch_tick na rt_takeover_tick na rt_takeover_t_ns na rt_latch_ns na rt_latch_ns_clock producer_monotonic");
    fprintf(s1_out, " rows1_25_gen_ms %.3f rows1_25_calls %ld rows1_25_batches %ld", s1_st_gen_ms, s1_st_calls, s1_st_nb);
    if (s1_st_has_run)
        fprintf(s1_out, " runway_left_ms %.3f", s1_st_run_min);
    else
        fprintf(s1_out, " runway_left_ms na");
    fprintf(s1_out, " late %d", s1_st_late);
    s1_eol();
    s1_st_open = 0;
}
static void s1_flush_one(const bt_rec_t *e)                         /* in bt_flush, right after the line of e */
{
    s1_print_batch(e); if (e->s1i >= 0) s1_rdone++;                 /* its place in s1_ring is free again */
    if (!s1_st_any || e->sid != s1_st_sid) {                        /* a new section: close the previous one's rows 1..25 and open this one */
        if (s1_st_open)
            s1_st_print();
        s1_st_any = 1; s1_st_sec = e->sec;
        s1_st_sid = e->sid;
        s1_st_g0 = e->g0;
        s1_st_prev_sid = s1_fl_sid;
        s1_st_prev_pub = s1_fl_pub;
        s1_st_build = e->start;
        s1_st_first_pub = e->pub;
        s1_st_gen_ms = 0.0;
        s1_st_run_min = 0.0;
        s1_st_calls = s1_st_nb = 0;
        s1_st_has_run = s1_st_late = 0;
        s1_st_open = 1;
    }
    if (!s1_st_g0 && e->g0)
        s1_st_g0 = e->g0;
    if (s1_st_open && e->g0 && (long long)e->g0 - (long long)s1_st_g0 + 1 > 25)
        s1_st_print();                                              /* the first batch beyond row 25 closes rows 1..25 */
    if (s1_st_open) {
        s1_st_gen_ms += (double)e->gen / 1e6;
        s1_st_calls += (long)e->s7_calls;
        s1_st_nb++;
        if (e->has_margin) {
            const double m = (double)e->margin_ns / 1e6;

            if (!s1_st_has_run || m < s1_st_run_min)
                s1_st_run_min = m;
            s1_st_has_run = 1;
            if (m < 0.0)
                s1_st_late = 1;
        }
        if (e->why == TP3P_AB_LATE)
            s1_st_late = 1;
    }
    if (e->pub > 0) {
        s1_fl_pub = e->pub;
        s1_fl_sid = e->sid;
    }
}
static void s1_hrow_print(void)                                     /* the heavy head rows of this flush window (spec section 3e; 3.2(c)), then the window is empty */
{
    long i;

    for (i = 0; i < tp3g_s1_hrow_n; i++) {
        const tp3g_s1_hrow *h = &tp3g_s1_hrow_ring[i];
        int k;

        fprintf(TP3G_ERR, "tp3_prod: TP3_HROW n %ld sid %#llx c %ld x %a v %a a %a V %.9g A %.9g J %.9g cell_len %.9g left %.9g trig %d latch %d calls %d row_us %lld",
                h->seq, h->sid, h->c, h->x, h->v, h->a, h->lim[2], h->lim[1], h->lim[0], h->cell_len, h->left, h->trig, h->latch, h->ncalls,
                h->row_ns / 1000);
        for (k = 0; k < h->nrec; k++)
            fprintf(TP3G_ERR, " call %d line %d kind %s ok %d bin %s us %lld", k, h->call[k].line, tp3g_s1_kname[h->call[k].kind], h->call[k].ok,
                    tp3g_s1_bname[h->call[k].bin], h->call[k].ns / 1000);
        fprintf(TP3G_ERR, " ovfl %d cur_kind %d cur_nt %ld pub %s sk %d nt %ld dead %d", h->ovfl, h->ck_kind, h->nt, h->pub ? h->pub : "none", h->pkind, h->pnt,
                h->dead);
        fputc('\n', TP3G_ERR);
    }
    tp3g_s1_hrow_n = 0;
}
static void s1_sum_list(const char *name, const long *v, int n)     /* one whole "_SUM name list" line */
{
    s1_bol();
    fprintf(s1_out, "tp3_prod: TP3_SUM %s ", name);
    s1_pl(v, n);
    s1_eol();
}
static void s1_sum_report(void) __attribute__((destructor));
static void s1_sum_report(void)                                     /* process exit: the run totals (spec 3f); nothing when the producer never started */
{
    int k;

    if (!s1_started)
        return;
    if (s1_st_open)
        s1_st_print();
    s1_hrow_print();
    s1_bol();
    fprintf(s1_out, "tp3_prod: TP3_SUM rows_gen_total %ld heads %ld win_stop %ld row_calls_max %ld hrow_seen %ld hrow_dropped %ld batches_gated %llu ring_dropped %llu",
            s1_tot[0], s1_tot[S1_NVX - 2], s1_tot[S1_NVX - 1], s1_tot[S1O_RMAX], tp3g_s1_hrow_seen, tp3g_s1_hrow_dropped, (unsigned long long)s1_ngated,
            (unsigned long long)s1_rdrop);
    s1_eol();
    s1_sum_list("call_n", s1_tot + S1O_CN, S1_K_N);
    s1_sum_list("call_ns", s1_tot + S1O_CNS, S1_K_N);
    s1_sum_list("call_max_ns", s1_tot + S1_NVB, S1_K_N);
    s1_sum_list("gate_refused_before_run", s1_tot + S1O_GR, S1_K_N);
    s1_sum_list("work_n", s1_tot + S1O_WN, S1_W_N);
    s1_sum_list("work_ns", s1_tot + S1O_WNS, S1_W_N);
    s1_sum_list("hb_why_blk", s1_tot + S1O_HB0, S1_H_N);
    s1_sum_list("hb_why_pp", s1_tot + S1O_HB1, S1_H_N);
    s1_sum_list("hb_ss_blk", s1_tot + S1O_SS0, S1_B_N);
    s1_sum_list("hb_ss_pp", s1_tot + S1O_SS1, S1_B_N);
    s1_sum_list("cut_why", s1_tot + S1O_CUT, S1_C_N);
    s1_sum_list("row_hist", s1_tot + S1O_RH, S1_HIST);
    for (k = 0; k < S1_K_N; k++) {
        s1_bol();
        fprintf(s1_out, "tp3_prod: TP3_SUM ref_n kind %s ", tp3g_s1_kname[k]);
        s1_pl(s1_tot + S1_NVB + S1_K_N + k * S1_B_N, S1_B_N);
        s1_eol();
    }
    fflush(stderr);
    tp3g_s1_print_ext(s1_out, s1_tot);
}
#define S1P_NOTE(r, e) s1_note((r), (e))
#define S1P_FLUSH(e) s1_flush_one(e)
#define S1P_HROWS() s1_hrow_print()
#define S1P_TAKE_BATCH(r, g) s1_take((r), (g))
#define S1P_START() s1_start()
#define S1P_QCOPY(r, t) memcpy((r)->q_s1[(t)], (r)->bt_s1, sizeof (r)->bt_s1)

static _Atomic long long reserve_ns = RESERVE_NONE;     /* tp3_prod_reserve; a value that comes at the same moment may count for the next call */

/* end_g = last grid of the stream published BEFORE this batch (0 = none). private_first = a candidate's first batch */
static void bt_note(const run_t *r, int why, int private_first, long long pub_ns, long long cand_ns, uint64_t end_g, unsigned n)
{
    if (!why && end_g && bt_rep.valid && (bt_rep.flags & (TP3_X4F_PLAY_TIME | TP3_X4F_ZERO_PLAY_TIME))) {
        const long long left = (long long)(end_g * 1000000u) - (long long)bt_rep.t_ns;
        if (left < atomic_load_explicit(&reserve_ns, memory_order_relaxed)) {
            atomic_store_explicit(&reserve_ns, left, memory_order_relaxed);
        }
    }
    if (!outp[0]) return;               /* a line for every batch only beside evidence files */
    static bt_rec_t none; const int full = bt_n - bt_done >= BT_MAX; bt_rec_t *e = full ? &none : &bt_ring[bt_n % BT_MAX];
    int known = bt_rep.valid && (!why || why == TP3P_AB_LATE);
    e->start = r->bt_start;
    e->end = r->bt_end;
    e->pub = pub_ns;
    e->gen = (r->bt_end - r->bt_start) - (r->bt_cand_end - r->bt_cand0) - r->bt_pump;
    if (r->bt_q) {                      /* the queued slot's own build times */
        e->start = r->q_bs[r->bt_slot];
        e->end = r->q_be[r->bt_slot];
        e->gen = r->q_gen[r->bt_slot];
    }
    e->q_count = r->q_count;
    e->gap_ns = r->bt_gap;
    e->cand = cand_ns;
    e->sid = r->sid;
    e->s7_calls = r->bt_q ? r->q_calls[r->bt_slot] : r->bt_calls;
    e->qm_why = r->bt_q ? 0u : r->qm_why; memcpy(e->c6, r->bt_q ? r->q_c6[r->bt_slot] : r->bt_c6, sizeof e->c6);
    e->has_serial = bt_last_pub_ns > 0 && bt_last_sid == e->sid;
    e->serial_ns = e->has_serial ? e->start - bt_last_pub_ns : 0;
    if (pub_ns > 0) {
        bt_last_pub_ns = pub_ns;
        bt_last_sid = e->sid;
    }
    e->g0 = n ? r->batch[0].g : 0u;
    e->g1 = n ? r->batch[n - 1u].g : 0u;
    e->why = why;
    e->private_first = private_first;
    e->has_lag = known;
    e->lag = (long long)(bt_rep.upper + (why ? 0u : n)) - (long long)bt_rep.vcons;
    e->has_margin = known && end_g && (bt_rep.flags & (TP3_X4F_PLAY_TIME | TP3_X4F_ZERO_PLAY_TIME));
    e->margin_ns = (long long)(end_g * 1000000u) - (long long)bt_rep.t_ns;
    if (why == TP3P_AB_LATE) {          /* the stream has ended: margin = minus the time on the stored stop, na if RT's word is not readable */
        e->has_margin = bt_follow_ns >= 0;
        e->margin_ns = -bt_follow_ns;
    }
    if (full) { bt_drop++; return; } S1P_NOTE(r, e);
    bt_n++;                             /* the record is complete: the reader may take it */
}

static void bt_out(void (*hb)(void))    /* writes out the records that are there: drain_thread with qlog_busy; the producer only when no drain_thread runs beside it */
{
    const uint64_t n = atomic_load_explicit(&bt_n, memory_order_acquire);
    uint64_t k = atomic_load_explicit(&bt_done, memory_order_relaxed);
    for (; k != n; k++) {
        const bt_rec_t *e = &bt_ring[k % BT_MAX];
        char lag[32] = "na", margin[48] = "na", serial[48] = "na";
        if (e->has_lag) snprintf(lag, sizeof lag, "%lld", e->lag);
        if (e->has_margin) snprintf(margin, sizeof margin, "%.3f", (double)e->margin_ns / 1e6);
        if (e->has_serial) snprintf(serial, sizeof serial, "%.3f", (double)e->serial_ns / 1e6);
        if (hb) hb();
        fprintf(stderr, "tp3_prod: TP3_LOG batch %s%s abort %d sid %#llx build_start_ns %lld build_end_ns %lld gen_ms %.3f cand_ms %.3f "
                "publish_ns %lld grid %llu..%llu pub_minus_cons %s margin_ms %s q_count %u pump_gap_max_ms %.3f serial_ms "
                "%s s7_calls %u qm_why %u blk_try %ld blk_acc %ld blk_hb %ld tgt_calls %ld bis_calls %ld pp_calls %ld\n",           /* appended after the existing tokens, which keep their exact format */
                !e->why ? "published" : e->why == TP3P_AB_LATE ? "late" : "aborted", e->private_first ? "-candidate" : "", e->why,
                (unsigned long long)e->sid, e->start, e->end, (double)e->gen / 1e6, (double)e->cand / 1e6, e->pub,
                (unsigned long long)e->g0, (unsigned long long)e->g1, lag, margin,
                e->q_count, (double)e->gap_ns / 1e6, serial, e->s7_calls, e->qm_why, e->c6[0], e->c6[1], e->c6[2], e->c6[3], e->c6[4], e->c6[5]); S1P_FLUSH(e);
        atomic_store_explicit(&bt_done, k + 1u, memory_order_release);
    }
    if (bt_drop) fprintf(stderr, "tp3_prod: TP3_LOG batch records dropped %llu\n", (unsigned long long)atomic_exchange_explicit(&bt_drop, 0u, memory_order_relaxed));
}
static void bt_flush(void)              /* the producer thread, after a job. The log thread does the writing: the thread that calculates the next job never waits for the log file */
{
    S1P_HROWS();
    if (atomic_load_explicit(&msg_on, memory_order_relaxed)) {
        pgap_flush(TP3G_ERR);
        sgap_flush(TP3G_ERR);
        return;
    }
    qlog_flush_all(beat);
    bt_out(beat);
}
/* TP3P_BT_END */

/* ---- : the published stream ran out with no operator cause ---- */
#define LATE_EXCLUDE (TP3_X4F_HOLD | TP3_X4F_INHIBIT | TP3_X4F_PAUSE | TP3_X4F_ABORT | TP3_X4F_REFUSAL_ABORT | TP3_X4F_REST_STOPPED | \
    TP3_X4F_REST_ZERO | TP3_X4F_REST_READY | TP3_X4F_STOP_PROGRESS | TP3_X4F_REVERSE | TP3_X4F_DOMAIN | TP3_X4F_EXHAUSTED)

static int late_data(const run_t *r, const uint64_t *w)
{
    uint32_t f = (uint32_t)w[TP3_X4R_FLAGS];
    return !r->op_seen && !(f & LATE_EXCLUDE) && (f & TP3_X4F_VALID) && (f & TP3_X4F_COORD) &&
        (w[TP3_X4R_PLAY_ST] & 255u) == TP3_X2_ST_ACTIVE;
}

static int x3_rest_read(uint64_t *rs, uint64_t *xb, uint64_t *gw, uint64_t *sw);   /* defined below */
static uint64_t x3_cnt_raw(unsigned id);                                           /* defined below */

/* 1 = status block 3 shows this run's X3 REST with reason LATE. HOLD, PAUSE, END and every other reason, or a torn read, give 0 */
static int late_rest(const run_t *r)
{
    uint64_t rs, xb, gw, sw;
    return x3_rest_read(&rs, &xb, &gw, &sw) && (uint32_t)sw == (uint32_t)TP3_X3_ST_REST && (uint32_t)(sw >> 32) == (uint32_t)r->xe &&
        ((gw >> 48) & 0xFFu) == (uint64_t)TP3_X3_RS_LATE;
}

/* late data: said once per stop; the machine stops on the stored stop, the job goes on from the rest (REST_STOPPED, as after a pause). clause bits: 0x01 X3 FOLLOW without stop progress, 0x02 X3 REST, 0x04 X2 ACTIVE, 0x08 head published, 0x10 no operator cause, 0x20 all published entries consumed */
static void late_report(run_t *r, const uint64_t *w, uint64_t upper, int site, unsigned clause)
{
    uint64_t a[16];
    long long follow_ns = -1;
    clause |= 0x04u | 0x08u | 0x10u | (w[TP3_X4R_VCONS] >= upper ? 0x20u : 0u);
    if (!x4_origin_get(w, a) && a[TP3_X4O_PARENT] == r->sid) follow_ns = (long long)a[TP3_X4O_FOLLOW_NS];
    bt_follow_ns = follow_ns;
    if (r->dry_g && r->dry_g == r->submitted_g) fprintf(TP3G_ERR, "tp3_prod: the path ran out at step %llu: the axes stopped at the end of the known path and go on from there\n", (unsigned long long)r->submitted_g);
    else fprintf(TP3G_ERR, "tp3_prod: motion data came late at step %llu: the axes stop on the path and go on from there\n", (unsigned long long)r->submitted_g);
    fprintf(TP3G_ERR, "tp3_prod: TP3_LOG refused site tp3_prod.c:%d reserve_batch clause 0x%02x sid %#llx play_sid %#llx play_st %#llx flags "
            "%#llx play_g %llu submitted_g %llu vcons %llu published_upper %llu tick %llu follow_ns %lld held %u q_count %u\n",
            site, clause, (unsigned long long)r->sid, (unsigned long long)w[TP3_X4R_PLAY_SID], (unsigned long long)w[TP3_X4R_PLAY_ST],
            (unsigned long long)w[TP3_X4R_FLAGS], (unsigned long long)w[TP3_X4R_PLAY_G], (unsigned long long)r->submitted_g,
            (unsigned long long)w[TP3_X4R_VCONS], (unsigned long long)upper, (unsigned long long)w[TP3_X4R_TICK], follow_ns, r->buffered, r->q_count);
    r->late_cnt0 = x3_cnt_raw(TP3_X3_C_FOLLOWS_LATE);
}
#define WAIT_COMPLETION (TP3_X2_LEAD_DEFAULT - TP3_X4_K1)
_Static_assert(WAIT_COMPLETION == 5 && TP3_X2_HCAP == 1 + TP3_X2_LEAD_DEFAULT,
               "pre-START publication bound");

static int own_wait(const run_t *r, const uint64_t *w)
{
    return r->head_published && (w[TP3_X4R_PLAY_ST] & 255u) == TP3_X2_ST_WAIT &&
        w[TP3_X4R_PLAY_SID] == r->sid;
}

/* THE SPINDLE DECIDES. The first feed move behind M3 or a new S starts only when the spindle is at speed. Realtime holds the job at rest in front of it, however long that takes (LinuxCNC: tpCheckAtSpeed, no limit). Its first steps are there,
 * and the next ones find no room before the start: nobody is lost, so there is no time limit while realtime reports that it stands at this very move. A long wait is said once in the log. Should the start fail for another reason behind it,
 * realtime says so as at every start (tp3_x3.c, drive_step9) */
#define SPINDLE_SAY_NS 5000000000LL
static int spindle_decides(const run_t *r, const uint64_t *w)
{
    static struct { uint64_t sid; long long since; int said; } spin;       /* producer thread only */
    const uint64_t act = w[TP3_X4R_ACT_ISEQ];
    uint64_t prod = atomic_load_explicit(&segi->intake.prod, memory_order_acquire);
    long long now;
    int waits;
    if (!own_wait(r, w) || act != r->x4rec[TP3_X1_PR_ISEQ0] || act >= prod || prod - act >= TP3_INTAKE_SLOTS) return 0;
    waits = segi->intake.slot[act % TP3_INTAKE_SLOTS].atspeed != 0;
    atomic_thread_fence(memory_order_acquire);
    prod = atomic_load_explicit(&segi->intake.prod, memory_order_relaxed);
    if (!waits || prod - act >= TP3_INTAKE_SLOTS) return 0;                 /* the place was written anew meanwhile: the next turn looks again */
    now = now_clk(CLOCK_MONOTONIC);
    if (spin.sid != r->sid) {
        spin.sid = r->sid;
        spin.since = now;
        spin.said = 0;
    } else if (!spin.said && now - spin.since > SPINDLE_SAY_NS) {
        spin.said = 1;
        fprintf(TP3G_ERR, "tp3_prod: the program waits for the spindle: it is not reported at speed (pin spindle.N.at-speed) after %lld s\n", SPINDLE_SAY_NS / 1000000000LL);
    }
    return 1;
}

/* 1 = realtime will never play this run's start entry. A first start is never replaced: realtime starts it itself at the latest 20 ms after a
 * change (tp3_x2.c wait_check) and the re-plan takes the new value over. The entry's own number (x4rec) is compared: applied_latch moves with a re-plan. */
static int start_dead(const run_t *r, const uint64_t *w)
{
    if (!r->head_published || r->x4rec[TP3_X1_PR_TAG] != TP3_X1_REST_TAG) return 0;
    if (own_wait(r, w)) return (w[TP3_X4R_FLAGS] & TP3_X4F_VALID) && w[TP3_X4R_LATCH] > r->x4rec[TP3_X1_PR_LATCH];
    return w[TP3_X4R_VCONS] >= r->sent_end && w[TP3_X4R_PLAY_SID] != r->sid && w[TP3_X4R_STARTED_SID] != r->sid;
}

static uint64_t last_req_rs;            /* the rest_seq the previous request was bound to (producer thread only) */
static int terminal_landed(const run_t *r);

/* A report tick alone can advance throughout a stalled stop. Only a
 * later evaluated sample of the same latched checked entry earns time. */
static int stop_progress(run_t *r, const uint64_t *w)
{
    uint64_t a[16];
    double duration;
    if (!(w[TP3_X4R_FLAGS] & TP3_X4F_STOP_PROGRESS) ||
        w[TP3_X4R_XE] != r->xe || w[TP3_X4R_CFG] != r->cfg ||
        w[TP3_X4R_FLAGS] & TP3_X4F_ABORT || x4_origin_get(w, a) ||
        a[TP3_X4O_PARENT] != r->sid || a[TP3_X4O_JOB] != r->x4id[1] ||
        a[TP3_X4O_W4] != r->x4w4 || !a[TP3_X4O_HASH] ||
        ((a[TP3_X4O_ST] >> 8) & 255u) != TP3_X3_ST_FOLLOW ||
        (r->follow_hash && (r->follow_hash != a[TP3_X4O_HASH] ||
                            r->follow_grid != a[TP3_X4O_G])) ||
        a[TP3_X4O_FOLLOW_NS] <= r->follow_ns) return 0;
    memcpy(&duration, &a[TP3_X4O_STOP_PIECE_END], sizeof duration);
    if (!tp3_isfinite(duration) || (double)a[TP3_X4O_FOLLOW_NS] / 1e9 > duration)
        return 0;
    r->follow_grid = a[TP3_X4O_G];
    r->follow_hash = a[TP3_X4O_HASH];
    r->follow_ns = a[TP3_X4O_FOLLOW_NS];
    return 1;
}

static const incumbent_row *owned_row(const run_t *r, uint64_t g)
{
    const incumbent_row *row = &fifo_bank[r->bank].rows[g % FIFO_ROWS];
    return row->xe == r->xe && row->sid == r->sid && row->w4 == r->x4w4 &&
        row->entry.g == g && !memcmp(row->entry.id, r->x4id, sizeof row->entry.id) &&
        !(row->entry.flags & (TP3_X1_F_HEAD | TP3_X1_F_LAND | TP3_X1_F_ZERO_END | TP3_X1_F_INTERNAL_STOP)) ? row : NULL;
}

static uint64_t div_up(uint64_t a, uint64_t b)
{
    return a / b + (a % b != 0u);
}

static int private_poll(void)
{
    generation *g = cur;                /* the coroutine whose generator is calling */
    if (g->state == PRIVATE_ADOPTED) {
        /* a world that ended under the parent's refill (an operator Stop at rest) is this run's reason, with alive's own code */
        if (!g->r.abort_why) g->r.abort_why = alive(&g->r);
        return !g->r.abort_why;
    }
    if (g->state != PRIVATE_GENERATING) return 0;
    if (swapcontext(&g->continuation, &driver)) return 0;
    uint64_t w[TP3_X4R_END + 1];
    if (g->state != PRIVATE_GENERATING || alive(run) || x4_rep_read(w)) return 0;
    return now_clk(CLOCK_MONOTONIC) < join.deadline_ns &&
        w[TP3_X4R_XE] == run->xe && w[TP3_X4R_CFG] == run->cfg &&
        w[TP3_X4R_TAIL_SID] == run->sid && !w[TP3_X4R_PENDING_SID] &&
        (refold_src || claim_keeps(w[TP3_X4R_LATCH])) &&     /* a re-fold finishes; a newer latch re-folds next */
        w[TP3_X4R_PLAY_ST] == join.report[TP3_X4R_PLAY_ST] &&
        w[TP3_X4R_PERIOD] == join.report[TP3_X4R_PERIOD] &&
        (w[TP3_X4R_FLAGS] & TP3_X4F_VALID) &&
        w[TP3_X4R_T_NS] + w[TP3_X4R_PERIOD] < join.g * 1000000u;
}

extern unsigned long long tp3g_hfloor_refused;   /* defined in tp3g_stream.c; every refusal at the floor, all producer files */

/* TP3P_SLIVER_BEGIN */
/*  ( b.1, c.1): a piece is refused only below the floor; an accepted non-final stored-stop piece below 1 ns is counted.
 * Producer thread (or the file twin's one thread) only */
static unsigned long long subns_count;
static double subns_min_h = HUGE_VAL;

/* 1 = a lawful piece duration (finite, >= TP3_H_FLOOR); else 0, counted as a floor refusal */
static int piece_floor_ok(double h)
{
    if (tp3_h_valid(h)) {
        return 1;
    }
    tp3g_hfloor_refused++;
    return 0;
}

/* piece i of a PUBLISHED stored stop of n pieces (h already accepted) */
static void sliver_note(int n, int i, double h)
{
    if (tp3_h_is_subns(n, i, h)) {
        subns_count++;
        if (h < subns_min_h) {
            subns_min_h = h;
        }
    }
}

static int sliver_line(char *buf, size_t cap)
{
    return snprintf(buf, cap, "tp3_prod: TP3_SLIVER_SUM subns_accepted %llu min_h %.17g hfloor_refused %llu\n",
                    subns_count, subns_count ? subns_min_h : 0.0, tp3g_hfloor_refused);
}

static void sliver_report(void)
{
    char sl[200];
    if (sliver_line(sl, sizeof sl) > 0) {
        fputs(sl, TP3G_ERR);
    }
}
/* TP3P_SLIVER_END */
static void dstop_report(void)                                      /* one line per run: the stops asked for, how many there were not, refused ones; what the landings cost */
{
    fprintf(TP3G_ERR, "tp3_prod: DSTOP_SUM calls %ld none %ld back %ld land aims %ld tries %ld hit %ld most %ld\n", tp3g_ss_ds_calls, tp3g_ss_ds_none, tp3g_ss_ds_back,
            tp3g_s7_land_sum[0], tp3g_s7_land_sum[1], tp3g_s7_land_sum[2], tp3g_s7_land_sum[3]);
}

static int playing_publication(const run_t *r, const uint64_t *w)
{
    return w[TP3_X4R_STARTED_SID] == r->sid ||
        (r->x4rec[TP3_X1_PR_TAG] == TP3_X1_FIFO_TAG && w[TP3_X4R_PLAY_SID] == r->sid);
}

/* the ONE classified operator-ABORT origin of a TP3P_AB_X4 (producer thread only). RT's report flag TP3_X4F_ABORT = RT's tp->aborting, tp3mod.c,
 * read on the run's own playing publication. : written by stop_record at the three returns that can see an operator Stop: wait_terminal_land (not the REST +
 * REFUSAL_ABORT receipt route), reserve_batch and stopped_receipt (both through stop_in_report, never a refusal's abort). Every other TP3P_AB_X4 return leaves it
 * untouched, so job_slot never takes an arbitrary AB_X4 for an operator ABORT. Cleared at the start of every job (job_slot) */
static struct { uint64_t sid, xe, flags, st, tick; } x4_abort_at;

static void stop_record(const run_t *r, const uint64_t *w)
{
    x4_abort_at.sid = r->sid;           /* the classified ABORT origin, with the report words it rests on */
    x4_abort_at.xe = r->xe;
    x4_abort_at.flags = w[TP3_X4R_FLAGS];
    x4_abort_at.st = w[TP3_X4R_PLAY_ST];
    x4_abort_at.tick = w[TP3_X4R_TICK];
}

/* the report shows an abort on r's own playing publication in r's world, with no drive fault and no refusal */
static int stop_in_report(const run_t *r, const uint64_t *w)
{
    return w[TP3_X4R_XE] == r->xe && w[TP3_X4R_CFG] == r->cfg && playing_publication(r, w) &&
        ((w[TP3_X4R_PLAY_ST] >> 8) & 255u) != TP3_X3_ST_FAULT &&
        (w[TP3_X4R_FLAGS] & (TP3_X4F_ABORT | TP3_X4F_REFUSAL_ABORT)) == TP3_X4F_ABORT;
}

/* the report shows a fault of realtime on r's own playing publication: a step the checker refused, a realtime cycle over its limit. The stored stop is played and the job is over; the operator's abort begins a new
 * epoch, and then nothing of this job is left (cancel_release) */
static int fault_in_report(const run_t *r, const uint64_t *w)
{
    return w[TP3_X4R_XE] == r->xe && w[TP3_X4R_CFG] == r->cfg && playing_publication(r, w) &&
        ((w[TP3_X4R_PLAY_ST] >> 8) & 255u) == TP3_X3_ST_FAULT;
}

/* Keep the immutable canonical job until its actual LAND, including a
 * hold that occurs after the last batch was published. */
static int wait_terminal_land(run_t *r)
{
    uint64_t w[TP3_X4R_END + 1], tick = 0, last_g = 0;
    long long t0 = now_clk(CLOCK_MONOTONIC);
    for (;;) {
        int why;
        beat();
        if ((why = alive(r)) != 0) {
            uint64_t target = atomic_load_explicit(&segi->rt_epoch, memory_order_acquire);
            if (why == TP3P_AB_EPOCH && target == r->epoch && (xe_now() >> 32) > target &&
                now_clk(CLOCK_MONOTONIC) - t0 <= TP3P_WAIT_NS) {
                nap_ns(TP3P_NAP_NS); /* RT publishes the executor epoch after the X3 flush */
                continue;
            }
            if (why == TP3P_AB_EPOCH && r->land && r->head_published && target > r->epoch &&
                tp3_refusal_matches_w(segi, target, r->x4id[1], r->cfg,
                    r->x4rec[TP3_X1_PR_ISEQ1] + 1u, r->x4rec[TP3_X1_PR_SEND], r->sid, r->xe))
                return 0;
            return why;
        }
        if (!x4_rep_read(w) && w[TP3_X4R_XE] == r->xe &&
            w[TP3_X4R_CFG] == r->cfg && w[TP3_X4R_BEGIN] >= last_credit_report &&
            tp3_x4_credit_period(w[TP3_X4R_PERIOD]) && w[TP3_X4R_TICK] > tick) {
            uint32_t f = (uint32_t)w[TP3_X4R_FLAGS];
            tick = w[TP3_X4R_TICK];
            if (r->moving && r->zero_end && (f & (TP3_X4F_REST_ZERO | TP3_X4F_REST_READY))) {
                uint64_t origin[16];
                if (!x4_origin_get(w, origin) && origin[TP3_X4O_PARENT] == r->sid &&
                    origin[TP3_X4O_W4] == r->x4w4 && origin[TP3_X4O_JOB] == r->x4id[1] &&
                    origin[TP3_X4O_G] == r->submitted_g && origin[TP3_X4O_REST_SEQ]) {
                    r->restart_wait = 2;
                    return 0;
                }
            }
            if (playing_publication(r, w)) {
                unsigned st = (w[TP3_X4R_PLAY_ST] >> 8) & 255u;
                if (st == TP3_X3_ST_FAULT) {
                    if (fault_in_report(r, w)) stop_record(r, w);
                    return X4_AT(r);
                }
                if (f & TP3_X4F_ABORT) {
                    if (st == TP3_X3_ST_REST && (f & TP3_X4F_REFUSAL_ABORT)) {
                        goto wait_for_epoch;
                    }
                    stop_record(r, w);
                    return X4_AT(r);
                }
                if (st == TP3_X3_ST_REST && w[TP3_X4R_PLAY_SID] == r->sid) {
                    if (r->zero_end && (f & TP3_X4F_REST_STOPPED)) {
                        r->restart_wait = 2;
                        return 0;
                    }
                    int landed = r->zero_end ? 0 : terminal_landed(r);
                    if (landed < 0) return TP3P_AB_REARM;
                    if (landed) return 0;
                    if (f & TP3_X4F_REST_STOPPED) {
                        fprintf(TP3G_ERR, "tp3_prod: the axes stand before the end of the path: the motion goes on from there (step %llu, part %llu)\n", (unsigned long long)r->submitted_g, (unsigned long long)r->sid);
                        r->restart_wait = 2;
                        return 0;
                    }
                    if (f & (TP3_X4F_HOLD | TP3_X4F_INHIBIT | TP3_X4F_PAUSE))
                        t0 = now_clk(CLOCK_MONOTONIC);
                }
                if (stop_progress(r, w) || (st == TP3_X3_ST_PLAY && w[TP3_X4R_PLAY_G] > last_g) ||
                    (st == TP3_X3_ST_PENDING && w[TP3_X4R_PLAY_G] > last_g)) {
                    last_g = w[TP3_X4R_PLAY_G];
                    t0 = now_clk(CLOCK_MONOTONIC);
                }
            }
            if (product_role == TP3_ROLE_D2 && r == &parent->r) {
                hold_observe(r, w);
                service_candidate(r, w);
                if (gen_failed()) return TP3P_AB_GEN;
            }
            if (start_dead(r, w)) {
                r->restart_wait = 1;
                return 0;
            }
            if (own_wait(r, w) && (f & TP3_X4F_COORD) &&
                !(f & (TP3_X4F_ABORT | TP3_X4F_REVERSE | TP3_X4F_DOMAIN | TP3_X4F_EXHAUSTED)) &&
                ((f & (TP3_X4F_HOLD | TP3_X4F_INHIBIT | TP3_X4F_PAUSE)) || spindle_decides(r, w))) t0 = now_clk(CLOCK_MONOTONIC);
        }
wait_for_epoch:
        if (now_clk(CLOCK_MONOTONIC) - t0 > TP3P_WAIT_NS) {
            if (alive(r) != 0) continue;    /* a Stop that has changed the epoch takes the epoch exit at the top */
            return X4_AT(r);
        }
        nap_ns(TP3P_NAP_NS);
    }
}

/* the producer's lead cap (old_lead_limit) moved unchanged to tp3_live_lead.h (tp3_old_lead_limit), its only definition;
 * both reservation sites below call it and the planner's need gate derives its lead from it. */

static int issue_cut(void *ctx, uint64_t pos)
{
    run_t *r = ctx;
    uint64_t w[TP3_X4R_END + 1];
    if (!r->reserved || pos < r->cut_prod ||
        pos - r->cut_prod != r->buffered - r->reserved ||
        x4_rep_read(w) || w[TP3_X4R_XE] != r->xe ||
        w[TP3_X4R_CFG] != r->cfg || w[TP3_X4R_PERIOD] != r->cut_period) return 0;
    if ((w[TP3_X4R_PLAY_ST] & 255u) == TP3_X2_ST_ACTIVE) {
        uint64_t upper = r->cut_upper + r->buffered;
        if (w[TP3_X4R_VCONS] > r->cut_upper + r->buffered ||
            (w[TP3_X4R_VCONS] < upper &&
            upper - w[TP3_X4R_VCONS] > tp3_old_lead_limit(w[TP3_X4R_PERIOD], w[TP3_X4R_RATE]))) return 0;
    } else if (r->cut_active) return 0;
    return 1;
}

static int reserve_batch(run_t *r, uint64_t *held_tick)
{
    uint64_t w[TP3_X4R_END+1], q, xe, cc, vp, extra, cp, upper, depth;
    unsigned b = r->buffered;
    if (!b || b > TP3_X4_BATCH || r->reserved) return -1;
    if (x4_rep_read(w)) return 0;
    if (!tp3_x4_credit_period(w[TP3_X4R_PERIOD])) return -1;
    if (!r->xe || w[TP3_X4R_XE] != r->xe || w[TP3_X4R_SCOUT_XE] != r->xe ||
        w[TP3_X4R_CFG] != r->cfg) return 0;
    q = atomic_load_explicit(&segs->x4.seals.seq, memory_order_acquire);
    if (!q || (q & 1u)) return 0;
    xe = atomic_load_explicit(&segs->x4.seals.xe, memory_order_relaxed);
    cc = atomic_load_explicit(&segs->x4.seals.ccons, memory_order_relaxed);
    vp = atomic_load_explicit(&segs->x4.seals.vprod, memory_order_relaxed);
    extra = atomic_load_explicit(&segs->x4.seals.deferred, memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    if (atomic_load_explicit(&segs->x4.seals.seq, memory_order_relaxed) != q || xe != r->xe) return 0;
    cp = atomic_load_explicit(&segc->steps.prod, memory_order_relaxed);
    if (cc > cp || cp > ~0ull - b || extra > 1u ||
        vp > ~0ull - extra || cp - cc > ~0ull - extra - vp) return -1;
    upper = vp + extra + (cp - cc);
    if (upper > ~0ull - b || w[TP3_X4R_SCOUT_START] > w[TP3_X4R_SCOUT] ||
        w[TP3_X4R_SCOUT] - w[TP3_X4R_SCOUT_START] > TP3_X4_SCOUT_MAX ||
        w[TP3_X4R_SCOUT] > w[TP3_X4R_SCOUT_PROD] ||
        w[TP3_X4R_SCOUT_PROD] > w[TP3_X4R_VPROD] ||
        w[TP3_X4R_VCONS] > w[TP3_X4R_SCOUT] || w[TP3_X4R_VPROD] > upper ||
        w[TP3_X4R_BEGIN] < last_credit_report || r->xe < last_credit_xe ||
        w[TP3_X4R_SCOUT] < last_credit_ack) return -1;
    last_credit_report = w[TP3_X4R_BEGIN];
    last_credit_ack = w[TP3_X4R_SCOUT];
    last_credit_xe = r->xe;
    bt_rep.flags = w[TP3_X4R_FLAGS];    /* diagnostic snapshot only */
    bt_rep.t_ns = w[TP3_X4R_T_NS];
    bt_rep.vcons = w[TP3_X4R_VCONS];
    bt_rep.upper = upper;
    bt_rep.valid = 1;
    unsigned state = w[TP3_X4R_PLAY_ST] & 255u;
    int moving = !r->recover && r->x4rec[TP3_X1_PR_PARENT] != 0;
    int terminal = (r->batch[b - 1u].flags & (TP3_X1_F_LAND | TP3_X1_F_ZERO_END | TP3P_F_REST)) != 0;
    if (r->head_published && playing_publication(r, w)) {
        unsigned st = (w[TP3_X4R_PLAY_ST] >> 8) & 255u;
        uint32_t f = (uint32_t)w[TP3_X4R_FLAGS];
        if (st == TP3_X3_ST_FAULT || (f & TP3_X4F_ABORT)) {
            if (stop_in_report(r, w) || fault_in_report(r, w)) stop_record(r, w);    /* an operator Stop while generating, or a fault */
            return -1;
        }
        if (f & (TP3_X4F_HOLD | TP3_X4F_INHIBIT | TP3_X4F_PAUSE)) r->op_seen = 1;
        else if (st == TP3_X3_ST_PLAY) r->op_seen = 0;
        if (st == TP3_X3_ST_FOLLOW) {
            if (stop_progress(r, w)) {
                r->op_seen = 1;
                return BATCH_OPERATOR_WAIT;
            }
            if (late_data(r, w) && x3_cnt_raw(TP3_X3_C_FOLLOWS_LATE) > r->late_cnt0) { late_report(r, w, upper, __LINE__, 0x01u); }
            if (w[TP3_X4R_TICK] > *held_tick) { *held_tick = w[TP3_X4R_TICK]; return BATCH_OPERATOR_WAIT; }       /* the stored stop is being played: no deadline while realtime runs */
            return 0;
        }
        if (st == TP3_X3_ST_PENDING) {
            if (w[TP3_X4R_PLAY_SID] == r->sid && w[TP3_X4R_PLAY_G] > r->pending_grid) {
                r->pending_grid = w[TP3_X4R_PLAY_G];
                return BATCH_OPERATOR_WAIT;
            }
            return 0;
        }
    }
    if (r->head_published && playing_publication(r, w) &&
        ((w[TP3_X4R_PLAY_ST] >> 8) & 255u) == TP3_X3_ST_REST) {
        if (w[TP3_X4R_PLAY_SID] == r->sid && (w[TP3_X4R_FLAGS] & TP3_X4F_REST_STOPPED)) {
            r->restart_wait = 2;
            return -1;
        }
        if ((w[TP3_X4R_FLAGS] & (TP3_X4F_HOLD | TP3_X4F_INHIBIT | TP3_X4F_PAUSE)) &&
            w[TP3_X4R_TICK] > *held_tick) {
            *held_tick = w[TP3_X4R_TICK];
            return BATCH_OPERATOR_WAIT;
        }
        if (late_data(r, w) && late_rest(r) && x3_cnt_raw(TP3_X3_C_FOLLOWS_LATE) > r->late_cnt0) { late_report(r, w, upper, __LINE__, 0x02u); } return 0;       /* REST_STOPPED comes with the next report, else the wait ends loud */
    }
    if (state == TP3_X2_ST_ACTIVE && !moving &&
        (!r->head_published || w[TP3_X4R_PLAY_SID] != r->sid)) return -1;
    if (state != TP3_X2_ST_ACTIVE && moving) return -1;
    if (start_dead(r, w)) {
        r->restart_wait = 1; /* whole preceding chunk finished, next one still private */
        return -1;
    }
    if (state == TP3_X2_ST_WAIT || state == TP3_X2_ST_NOSTREAM) {
        if (state == TP3_X2_ST_WAIT && w[TP3_X4R_PLAY_SID] != r->sid &&
            w[TP3_X4R_PLAY_SID] != r->incumbent_sid) return -1;
        if (r->published > TP3_X2_HCAP - b) {
            uint32_t fl = (uint32_t)w[TP3_X4R_FLAGS];
            if (state == TP3_X2_ST_WAIT && w[TP3_X4R_PLAY_SID] == r->sid &&
                (fl & TP3_X4F_COORD) &&
                !(fl & (TP3_X4F_ABORT | TP3_X4F_REVERSE | TP3_X4F_DOMAIN | TP3_X4F_EXHAUSTED)) &&
                ((fl & (TP3_X4F_HOLD | TP3_X4F_INHIBIT | TP3_X4F_PAUSE)) || spindle_decides(r, w)) &&
                w[TP3_X4R_TICK] > *held_tick) {
                *held_tick = w[TP3_X4R_TICK];
                return BATCH_OPERATOR_WAIT;
            }
            return 0;
        }
    } else if (state == TP3_X2_ST_ACTIVE && r->head_published && !terminal &&
               b < TP3_X4_BATCH) {
        return BATCH_MORE; /* early START before the five-STEP reservation */
    }
    if (cp - cc > TP3_X1_RING - b ||
        upper - w[TP3_X4R_VCONS] > TP3_X1_RING - b ||
        upper - last_credit_ack > TP3_X4_SCOUT_MAX - b) return 0;
    switch (w[TP3_X4R_PLAY_ST] & 255u) {
    case TP3_X2_ST_NOSTREAM:
    case TP3_X2_ST_WAIT:
        depth = w[TP3_X4R_DEPTH];
        if (depth > TP3_X4_WAIT_MAX - b ||
            upper - w[TP3_X4R_VCONS] > TP3_X4_WAIT_MAX - b - depth) return 0;
        break;
    case TP3_X2_ST_ACTIVE:
        if (upper + b - w[TP3_X4R_VCONS] >
            tp3_old_lead_limit(w[TP3_X4R_PERIOD], w[TP3_X4R_RATE])) return 0;
        if (!r->head_published && !r->x4rec[TP3_X1_PR_PARENT]) return -1;
        if (((w[TP3_X4R_PLAY_ST] >> 8) & 255u) != TP3_X3_ST_PLAY) return 0;
        break;
    default: return 0;
    }
    r->cut_prod = cp;
    r->cut_upper = upper;  r->sent_end = upper + b;  /* after this many steps RT has taken all this run handed over */
    r->cut_ack = last_credit_ack;
    r->cut_period = w[TP3_X4R_PERIOD];
    r->cut_active = state == TP3_X2_ST_ACTIVE;
    r->reserved = b;
    return 1;
}

/* Behind a batch that found room at once, with less than a full stock: a newer feed value is taken here, before the next batch is calculated. 0 = go on */
static int value_behind(run_t *r)
{
    uint64_t w[TP3_X4R_END+1];
    if (product_role != TP3_ROLE_D2 || r != &parent->r || !r->head_published || r->q_count || (r->moving && !r->refilled) || x4_rep_read(w)) return 0;
    const long long c0 = now_clk(CLOCK_MONOTONIC);
    service_candidate(r, w);
    bt_cand_total += now_clk(CLOCK_MONOTONIC) - c0;
    if (refold_cut) {           /* as in the wait of publish_ordinary */
        r->restart_wait = 1;
        return X4_AT(r);
    }
    return gen_failed() ? TP3P_AB_GEN : 0;
}

static int publish_ordinary(run_t *r)
{
    long long t0 = now_clk(CLOCK_MONOTONIC);
    unsigned i;
    if ((product_role == TP3_ROLE_D2) && !r->head_published && !r->first_work_ns)
        r->first_work_ns = t0 - r->gen_start_ns;
    uint64_t held_tick = 0;
    const uint64_t end_g = r->submitted_g;
    int waited = 0;
    r->bt_end = t0;
    r->bt_cand_end = bt_cand_total;
    for (;;) {
        beat();
        int why = alive(r);
        if (why) {
            bt_note(r, why, 0, 0, bt_cand_total - r->bt_cand0, end_g, r->buffered);
            return why;
        }
        if (product_role == TP3_ROLE_D2 && r == &parent->r && r->head_published) {
            uint64_t w[TP3_X4R_END+1];
            if (!x4_rep_read(w)) {
                hold_observe(r, w);
                /* an adopted run publishes its first refill batch before
                 * it can be replaced again (its lead is only the first batch). With less than a full stock the batch goes out first, while
                 * there is room: nothing calculated is thrown away, and a newer value is taken behind it (value_behind) */
                if ((!r->moving || r->refilled) && (waited || stock_full(r, w))) {
                    const long long c0 = now_clk(CLOCK_MONOTONIC);
                    service_candidate(r, w);
                    bt_cand_total += now_clk(CLOCK_MONOTONIC) - c0;
                }
            }
            if (refold_cut) {   /* the rest of this publication was re-folded: unwind, publish nothing more */
                r->restart_wait = 1;
                return X4_AT(r);
            }
            if (gen_failed()) {
                bt_note(r, TP3P_AB_GEN, 0, 0, bt_cand_total - r->bt_cand0, end_g, r->buffered);
                return TP3P_AB_GEN;
            }
        }
        int ready = reserve_batch(r, &held_tick);
        if (ready == BATCH_MORE) return 0; /* keep these private entries */
        if (ready == BATCH_OPERATOR_WAIT) t0 = now_clk(CLOCK_MONOTONIC);
        if (ready == 1) break;
        if (ready < 0) {                                                    /* refused reservation */
            bt_note(r, TP3P_AB_X4, 0, 0, bt_cand_total - r->bt_cand0, end_g, r->buffered);
            return X4_AT(r);
        }
        if (now_clk(CLOCK_MONOTONIC) - t0 > TP3P_WAIT_NS) {                 /* no reservation in time */
            bt_note(r, TP3P_AB_X4, 0, 0, bt_cand_total - r->bt_cand0, end_g, r->buffered);
            return X4_AT(r);
        }
        waited = 1;
        nap_ns(TP3P_NAP_NS);
    }
    for (i = 0; i < r->buffered; i++) {
        uint32_t f = r->batch[i].flags;
        int why = put_wait_entry(r, r->batch[i].rec, r->batch[i].g, f, (f & TP3_X1_F_HEAD) != 0,
                                 r->batch[i].id, (f & TP3_X1_F_HEAD) ? r->batch_head : NULL);
        if (why) {
            r->reserved = 0; /* only the never-written remainder is cancelled */
            bt_note(r, why, 0, 0, bt_cand_total - r->bt_cand0, end_g, r->buffered);
            return why;
        }
    }
    {
        const long long published_at = now_clk(CLOCK_MONOTONIC);
        bt_note(r, 0, 0, published_at, bt_cand_total - r->bt_cand0, end_g, r->buffered);
        r->bt_start = published_at;
        r->bt_cand0 = bt_cand_total;
    }
    r->buffered = 0;
    r->committed = 0;
    return waited ? 0 : value_behind(r);
}

/* the side effects of the not yet committed rows of r->batch[], derived from the encoded entries, in order.
 * Run only for rows that are about to be published (or, at a run end, for the unqueued remainder, as before). */
static void commit_rows(run_t *r)
{
    if (refold_cut && r == &parent->r) return;  /* superseded by a re-fold: these rows are never published and share the new rows' bank */
    if (r->refold && r == &spare->r && !r->reserved) return;     /* an unadopted re-fold never writes the incumbent's bank */
    if (!r->committed) {
        r->hash_pub = r->hash;
        r->ent_pub = r->entries;
    }
    for (; r->committed < r->buffered; r->committed++) {
        const batch_entry *e = &r->batch[r->committed];
        const unsigned char *h = e->rec + 32u;
        uint32_t n1 = (uint32_t)(x1f_u64(h + 5u * 8u) >> 32), n2 = (uint32_t)x1f_u64(h + 6u * 8u);
        size_t len = 136u + 16u * (size_t)(n1 + n2);
        int is_head = (e->flags & TP3_X1_F_HEAD) != 0;
        r->hash = fnv(r->hash, e->rec, len);
        r->entries++;
        if (product_role == TP3_ROLE_D2) {
            incumbent_row *row = &fifo_bank[r->bank].rows[e->g % FIFO_ROWS];
            row->entry.g = e->g;
            row->entry.flags = e->flags;
            memcpy(row->entry.id, e->id, sizeof row->entry.id);
            memcpy(row->entry.rec, e->rec, len);
            row->sid = r->sid;
            row->xe = r->xe;
            row->w4 = r->x4w4;
            row->cserial = 0;
            row->charge = 113u + 52u * (n1 + n2);
            const uint64_t w5 = x1f_u64(h + 5u * 8u);
            if (is_head) memcpy(r->composed_end, h + 7u * 8u, sizeof r->composed_end);
            else if ((w5 & TP3_X1_F_OPEN) && TP3_X1_FRAME(w5) != r->comp_fr) r->composed_end[0] -= TP3_S_FRAME;     /* the first step of the next frame */
            r->comp_fr = w5 & TP3_X1_F_OPEN ? TP3_X1_FRAME(w5) : 0u;
            x1f_xc_walk(e->rec + 136u, n1, &r->composed_end[0], &r->composed_end[1], &r->composed_end[2]);
            memcpy(row->end, r->composed_end, sizeof row->end);
            if (r->bridge_row && !r->bridge_end_g && !is_head &&
                r->composed_end[1] <= own_cap(r, r->composed_end[0] - rec_way(w5)) && r->composed_end[2] <= 0.0)
                r->bridge_end_g = e->g;
        }
    }
}

/* rows encoded and not yet committed (the WIN_REL trace word keeps its meaning) */
static long uncommitted_rows(const run_t *r)
{
    long n = (long)r->buffered - (long)r->committed;
    for (unsigned k = 0; k < r->q_count; k++) n += (long)r->q_n[(r->q_head + k) % (TP3P_Q + 1)];
    return n;
}

static void q_flush(run_t *r)
{
    r->q_count = 0;
}

static int q_live(const run_t *r)
{
    return r->q_xe == r->xe && r->q_cfg == r->cfg && r->q_sid == r->sid && r->q_w4 == r->x4w4;
}

/* TP3P_F4_BEGIN */
/*  (this block is cut by ctl_f2a_prequeue.c). The queue may now take the batch right after the HEAD (published == HCAP) as well, in the
 * RT start-up states NOSTREAM / WAIT too: queueing never publishes, every publication still goes through q_pump -> reserve_batch (the HCAP room rule, T7, the lead
 * limit) unchanged, and in WAIT reserve_batch publishes nothing past HCAP, so the builder keeps building 18..25 / 26..33 / ... while the head waits for RT to start.
 * Until published reaches HCAP (1..4, 5..9) every batch is published directly as before. -DTP3_MUTANT_QMAY_SERIAL restores the  guard (published <= HCAP, only
 * ACTIVE | PLAY): the 33 / 33 serialized start-up. qm_why: the site that refused queueing (0 = queued), printed on the  line. */
#define QM_FIRST_PUB TP3_X2_HCAP
#define QM_NA 255u
#define QM_NO(r, n) ((r)->qm_why = (n), 0)
/* 3.3: all must hold, otherwise the batch is published as before */
static int q_may(run_t *r)
{
    uint64_t w[TP3_X4R_END+1];
    unsigned i;
    if (product_role != TP3_ROLE_D2 || job_kind != 2 || r != &parent->r || !r->publish || !r->x4on) return QM_NO(r, 1);
    if (!r->head_published) return QM_NO(r, 2);
    if (r->moving && !r->refilled) return QM_NO(r, 3);
    if (r->published < QM_FIRST_PUB) return QM_NO(r, 4);
    if (r->buffered != TP3_X4_BATCH || r->committed || r->reserved) return QM_NO(r, 5);
    if (spare->state != PRIVATE_IDLE || adopted_sid) return QM_NO(r, 6);
    if (r->abort_why || r->restart_wait || r->q_hold || r->q_end || gen_failed() || alive(r)) return QM_NO(r, 7);
    for (i = 0; i < r->buffered; i++)
        if (r->batch[i].flags & (TP3_X1_F_LAND | TP3_X1_F_ZERO_END)) return QM_NO(r, 8);
    if (x4_rep_read(w) || w[TP3_X4R_XE] != r->xe || w[TP3_X4R_CFG] != r->cfg) return QM_NO(r, 9);
    /* keep queueing on a newer latch only if gap-refused, or held and blocked (admit_tick == 0) or T7-expired */
    if (w[TP3_X4R_LATCH] > r->applied_latch && w[TP3_X4R_LATCH] != r->gap_refused_latch &&
        !refold_resting(r, w[TP3_X4R_LATCH]) &&
        !(held.latch && held.xe == w[TP3_X4R_XE] && held.latch == w[TP3_X4R_LATCH] && !claim_open() &&
          (held.late || !held.admit_tick || (w[TP3_X4R_PERIOD] && w[TP3_X4R_TICK] >= held.admit_tick &&
                                w[TP3_X4R_TICK] - held.admit_tick >= TP3_X4_T7_NS / w[TP3_X4R_PERIOD])))) return QM_NO(r, 10);
    if (w[TP3_X4R_FLAGS] & (TP3_X4F_HOLD | TP3_X4F_INHIBIT | TP3_X4F_PAUSE | TP3_X4F_ABORT | TP3_X4F_REFUSAL_ABORT)) return QM_NO(r, 11);
    if ((w[TP3_X4R_PLAY_ST] & 0xffffu) != (TP3_X2_ST_ACTIVE | TP3_X3_ST_PLAY << 8)) {
        /* the start-up window only: the head is complete (published == HCAP) and RT has not started playing it */
        const uint64_t lo = w[TP3_X4R_PLAY_ST] & 255u;
        if (!(QM_FIRST_PUB == TP3_X2_HCAP && r->published == TP3_X2_HCAP &&
              (lo == TP3_X2_ST_NOSTREAM || lo == TP3_X2_ST_WAIT))) return QM_NO(r, 12);
    }
    if (r->q_count && !q_live(r)) return QM_NO(r, 13);
    r->qm_why = 0;
    return 1;
}
/* TP3P_F4_END */

static void q_push(run_t *r)
{
    unsigned t = (r->q_head + r->q_count) % (TP3P_Q + 1);
    if (!r->q_count) {
        r->q_xe = r->xe;
        r->q_cfg = r->cfg;
        r->q_sid = r->sid;
        r->q_w4 = r->x4w4;
    }
    memcpy(r->q[t], r->batch, r->buffered * sizeof r->batch[0]);
    r->q_n[t] = r->buffered;
    r->q_bs[t] = r->bt_start;
    r->q_be[t] = r->bt_end;
    r->q_gen[t] = (r->bt_end - r->bt_start) - (r->bt_cand_end - r->bt_cand0) - r->bt_pump;
    r->q_calls[t] = r->bt_calls; memcpy(r->q_c6[t], r->bt_c6, sizeof r->bt_c6); S1P_QCOPY(r, t);
    r->q_count++;
    r->buffered = 0;
    r->bt_start = now_clk(CLOCK_MONOTONIC);
    r->bt_cand0 = bt_cand_total;
}

static void q_load(run_t *r)
{
    r->bt_slot = r->q_head;
    r->buffered = r->q_n[r->q_head];
    r->committed = 0;
    memcpy(r->batch, r->q[r->q_head], r->buffered * sizeof r->batch[0]);
}

static void q_pop(run_t *r)
{
    r->q_head = (r->q_head + 1u) % (TP3P_Q + 1);
    r->q_count--;
}

/* the window of the batch just queued: publish_queued's bt_end (q_be) to q_push's own queue stamp (bt_start) */
static void pgap_push(const run_t *r, const pgap_mark_t *m0)
{
    const unsigned t = (r->q_head + r->q_count - 1u) % (TP3P_Q + 1);
    const unsigned n = r->q_n[t];
    pgap_note(m0, r->sid, n ? r->q[t][0].g : 0u, n ? r->q[t][n - 1u].g : 0u, r->bt_start - r->q_be[t]);
}

/*  3.4: one non-blocking pass for the oldest queued batch; driver stack only. No nap, no wait, no candidate service.
 * r->batch[] may hold the partly built next batch: it is stashed and restored. A refused reservation is not turned into an
 * abort here: restart_wait is put back and publish_ordinary meets the refusal at its own pinned sites. */
static void q_pump(run_t *r)
{
    uint64_t w[TP3_X4R_END+1], held_tick = 0;
    unsigned n0, c0, i;
    int ready, why, wait0;
    long long t0;
    if (!r->q_count || r->q_hold || r->abort_why || r->restart_wait || adopted_sid || r->reserved || r != &parent->r) return;
    if (spare->state != PRIVATE_IDLE) return;
    t0 = now_clk(CLOCK_MONOTONIC);
    beat();
    why = gen_failed() ? TP3P_AB_GEN : alive(r);
    if (!why && !q_live(r)) why = TP3P_AB_EPOCH;
    if (why) {
        r->abort_why = why;
        q_flush(r);
        return;
    }
    if (!x4_rep_read(w)) hold_observe(r, w);
    n0 = r->buffered;
    c0 = r->committed;
    memcpy(r->stash, r->batch, n0 * sizeof r->batch[0]);
    q_load(r);
    wait0 = r->restart_wait;
    ready = reserve_batch(r, &held_tick);
    if (ready == 1) {
        const uint64_t end_g = r->submitted_g;
        commit_rows(r);
        for (i = 0; i < r->buffered; i++) {
            uint32_t f = r->batch[i].flags;
            why = put_wait_entry(r, r->batch[i].rec, r->batch[i].g, f, 0, r->batch[i].id, NULL);
            if (why) break;
        }
        q_pop(r);
        r->bt_q = 1;
        bt_note(r, why, 0, why ? 0 : now_clk(CLOCK_MONOTONIC), 0, end_g, r->buffered);
        r->bt_q = 0;
        if (why) {
            r->reserved = 0;
            r->abort_why = why;
            q_flush(r);
        }
    } else if (ready < 0) {
        r->restart_wait = wait0;
        r->q_hold = 1;
    }
    r->buffered = n0;
    r->committed = c0;
    memcpy(r->batch, r->stash, n0 * sizeof r->batch[0]);
    r->pump_ns += now_clk(CLOCK_MONOTONIC) - t0;
}

/* blocking publish of the oldest queued batch, by the unchanged publish_ordinary loop; r->batch[] must be free */
static int q_drain_one(run_t *r)
{
    int why = alive(r);
    if (!why && !q_live(r)) why = TP3P_AB_EPOCH;
    if (why) {
        q_flush(r);
        return why;
    }
    q_load(r);
    q_pop(r);
    commit_rows(r);
    r->bt_q = 1;
    why = publish_ordinary(r);
    r->bt_q = 0;
    r->bt_start = now_clk(CLOCK_MONOTONIC);
    r->bt_cand0 = bt_cand_total;
    if (why || r->restart_wait || adopted_sid) q_flush(r);
    return why;
}

/* THE WORK FOLLOWS THE SPEED OF THE PC. With limits axis by axis one ms of motion may take a counted amount of work (tp3g_axis.c), so that two runs of a program give the same motion. What one unit of it takes on this
 * PC, and what everything else takes, is measured here all the time, over the last 100 to 200 ms of motion. Allowed is the largest amount that fits into WORK_MOST of the time even when the program asks for all of it
 * in every ms: Linux stops a realtime thread for 50 ms when it has used 95 % of a second, and the other threads on this core need some of it. So on a slow PC the motion is less smooth and takes a little longer, but
 * it does not stand again and again because its data come late. A PC that has the time for all of it gets all of it, always. This thread only */
#define WORK_MOST 0.90
#define WORK_BACK 0.80                  /* more work comes back when it has fitted into this part for 2 s without a break */
int tp3_prod_shared;                    /* see tp3_prod.h */
int (*tp3_prod_stop_every)(void);       /* see tp3_prod.h */
static int stop_steps(void) { return tp3_prod_stop_every && tp3_prod_stop_every() ? 1 : tp3g_stop_n; }  /* a braking track is calculated behind every so many steps */
int (*tp3_prod_calm_motion)(void);      /* see tp3_prod.h */
int (*tp3_prod_axis_limits)(void);      /* see tp3_prod.h */
static int calm_motion(void) { return !tp3_prod_calm_motion || tp3_prod_calm_motion(); }
static struct { double all, axis, units, ms; } work;            /* CPU time of this thread, ns; ns and units of tp3g_axis.c; motion, ms */
static int work_ax[2];                  /* the run of this generator has limits axis by axis */
static int work_less;                   /* the step: 0 all of the work, 1 and 2 less (tp3g_axis_work) */
static double work_fits;                /* motion during which more work would have fitted, without a break, ms */
static long long work_cpu;              /* the CPU time of this thread when it began with the present batch; 0: the first one from rest */

static void work_batch(const run_t *r, long long cpu)
{
    static int said;
    const int v = r == &gens[1].r;      /* as view_of below */
    const double have = tp3_prod_shared ? 0.5e6 : 1e6, all = (double)(cpu - work_cpu);  /* ns of each ms for this thread: the checker needs the other half of a common core */
    double ms, units, ns, rest, unit;
    int less;
    if (!work_ax[v]) return;
    tp3g_axis_spent(tp3g_axis_of(v), &ms, &units, &ns);         /* behind a change of the feed the first batch does not come by here: it is in the second one */
    if (!work_cpu || !(ms > 0)) return; /* the first batch from rest: what prepares the job is in it, and the time before it; or the job goes on by the rows, without this calculation */
    work.all += all;
    work.axis += ns;
    work.units += units;
    work.ms += ms;
    if (work.ms < 20.0) return;
    if (work.units >= 8000.0 * work.ms) {                       /* else it asks for little: nothing to decide, and little is known of what one unit takes */
        rest = fmax(0.0, work.all - work.axis) / work.ms;
        unit = work.axis / work.units;
        for (less = 0; less < TP3G_AXIS_WORKS - 1; less++)
            if (rest + unit * (double)tp3g_axis_work(less, 0) < (less < work_less ? WORK_BACK : WORK_MOST) * have) break;
        work_fits = less < work_less ? work_fits + ms : 0;
        if (less > work_less || work_fits > 2000) {
            fprintf(TP3G_ERR, "tp3_prod: amount of work: step %d of %d (0: all of it); one unit takes %.1f ns, the rest %.0f us for each ms of motion%s\n", less, TP3G_AXIS_WORKS - 1, unit, rest * 1e-3,
                    tp3_prod_shared ? ", half a core" : "");
            if (!said) fputs("tp3: this PC is slow for this program. It is calculated with less work now: the motion is less smooth and takes a little longer.\n", TP3G_ERR);
            said = 1;
            tp3g_axis_work(work_less = less, 1);
            work_fits = 0;
        }
    }
    if (work.ms > 200.0) { work.all /= 2; work.axis /= 2; work.units /= 2; work.ms /= 2; }
}

/* one batch boundary (or the run end, q_end), on the driver stack */
static int publish_queued(run_t *r)
{
    int why = 0;
    if (work_ax[r == &gens[1].r]) tp3g_axis_stops(stop_steps());       /* a changed pin counts from the next block on; without the axis limits from the next run of the generator on */
    if (work_ax[r == &gens[1].r]) tp3g_axis_calm(calm_motion());       /* a changed pin counts from this batch on (tp3g_axis_calm) */
    r->qm_why = QM_NA;                  /* set by q_may when it is asked */
    r->bt_end = now_clk(CLOCK_MONOTONIC);
    pgap_mark_t pm;                     /* thread CPU time and switch counts at the window start */
    pgap_mark(&pm);
    r->bt_cand_end = bt_cand_total;
    if (r->q_end) {                     /* the unpublished remainder of r->batch[] stays unpublished, as before */
        unsigned n0 = r->buffered, c0 = r->committed;
        memcpy(r->stash, r->batch, n0 * sizeof r->batch[0]);
        while (!why && r->q_count && !r->restart_wait && !adopted_sid) why = q_drain_one(r);
        memcpy(r->batch, r->stash, n0 * sizeof r->batch[0]);
        r->buffered = n0;
        r->committed = c0;
        r->reserved = 0;
        return why;
    }
    pace_note(&pace_batch, (r->bt_end - r->bt_start) - (r->bt_cand_end - r->bt_cand0) - r->bt_pump);
    work_batch(r, pm.cpu_ns);
    if (q_may(r)) {
        q_push(r);
        pgap_push(r, &pm);
        if (r->q_count > TP3P_Q) return q_drain_one(r);
        q_pump(r);
        return r->abort_why;
    }
    if (r->q_count) {                   /* terminal or not queueable: everything goes out in order, this batch last */
        q_push(r);
        pgap_push(r, &pm);
        while (!why && r->q_count) why = q_drain_one(r);
        return why;
    }
    commit_rows(r);
    why = publish_ordinary(r);
    if (why) q_flush(r);
    return why;
}

/* the generator's counters since the previous batch of this run, from the live stream result of the generation r belongs to (no RT, no write to the generator): blk_try, blocks accepted, blocks
 * handed back, TARGET probes, BISECT probes, plan-ladder stop calls. r is a member of gens[0] or gens[1] (cur is the executing coroutine, not always the owner of r); anything else prints zeros. The counters only
 * grow within a run and run_reset clears last_c6 with the run, so a smaller value (a new stream result under an older snapshot) is taken as the new count. */
static void bt_c6_take(run_t *r)
{
    const generation *g = r == &gens[0].r ? &gens[0] : r == &gens[1].r ? &gens[1] : NULL;
    long v[6] = { 0, 0, 0, 0, 0, 0 };
    int i;

    if (g && g->wres) {
        const tp3g_s7pn *p = &g->wres->r.st.pn;

        v[0] = p->blk_try;
        v[1] = p->blocks;
        v[2] = p->handed_back;
        v[3] = p->tgt_calls;
        v[4] = p->bis_calls;
        v[5] = 0;   /* pp_calls: the plan blocks are removed; the column keeps the line format */
    }
    for (i = 0; i < 6; i++) {
        r->bt_c6[i] = v[i] >= r->last_c6[i] ? v[i] - r->last_c6[i] : v[i];
        r->last_c6[i] = v[i];
    }
    S1P_TAKE_BATCH(r, g);
}
#define PUMP_DENY_NS 250000LL

/* one service observation: the honest gap maximum, the bounded outlier record, the stamp */
static void pump_note(run_t *r, long long now)
{
    const long long gap = r->pump_last_ns ? now - r->pump_last_ns : 0;
    if (gap > r->pump_gap_max_ns) r->pump_gap_max_ns = gap;
    sgap_note(r->sid, (long)r->nstep, r->q_count, now, gap);
    r->pump_last_ns = now;
}

/* parent generator only; on the adopted run (a coroutine) the driver does the pass */
static void pump_dispatch(generation *g, run_t *r)
{
    const unsigned before = r->q_count;
    if (!on_coroutine) {
        q_pump(r);
    } else {
        g->state = PRIVATE_PUMP;
        if (swapcontext(&g->continuation, &driver)) g->state = PRIVATE_FAILED;
    }
    if (r->q_count == before) r->pump_deny_ns = now_clk(CLOCK_MONOTONIC);   /* nothing left the queue: back off */
}

/* called first in every s7_run of the parent generator. On the adopted run (a coroutine) the driver does the pass */
static void s7_pump_hook(void)
{
    generation *g = cur;
    run_t *r;
    long long now;
    if (on_coroutine && (g != parent || g->state != PRIVATE_ADOPTED)) return;   /* a candidate's generator */
    r = &parent->r;
    now = now_clk(CLOCK_MONOTONIC);
    pump_note(r, now);
    r->pump_calls++;                    /* one s7_run entry */
    if (!r->q_count) return;
    pump_dispatch(g, r);
}

/* between block rows, stop-set phases and creep opportunities. Empty queue: one load, nothing else. A service observation is recorded only for a
 * real attempt (the guards are q_pump's own entry guards), with a back-off after an attempt that published nothing; at most one attempt per checkpoint. */
static void pump_ck(void)
{
    generation *g = cur;
    run_t *r;
    long long now;
    if (!parent->r.q_count) return;
    if (on_coroutine && (g != parent || g->state != PRIVATE_ADOPTED)) return;
    r = &parent->r;
    if (r->q_hold || r->abort_why || r->restart_wait || adopted_sid || r->reserved) return;
    if (spare->state != PRIVATE_IDLE) return;
    now = now_clk(CLOCK_MONOTONIC);
    if (now - r->pump_deny_ns < PUMP_DENY_NS) return;
    pump_note(r, now);
    pump_dispatch(g, r);
}

/* in.opportunity of the live D2 parent's own run: a checkpoint that never expires the opportunity */
static int pump_opportunity(void)
{
    pump_ck();
    return 1;
}

static int publish_batch(run_t *r)
{
    long long now = now_clk(CLOCK_MONOTONIC);
    if (r->pump_last_ns && now - r->pump_last_ns > r->pump_gap_max_ns) r->pump_gap_max_ns = now - r->pump_last_ns;
    if (r->pump_last_ns) sgap_note(r->sid, (long)r->nstep, r->q_count, now, now - r->pump_last_ns);
    r->bt_gap = r->pump_gap_max_ns;
    r->bt_pump = r->pump_ns;
    r->bt_calls = r->pump_calls; bt_c6_take(r);        /* s7_run entries of the batch that ends here */
    r->pump_calls = 0;
    r->pump_gap_max_ns = 0;
    r->pump_ns = 0;
    if (!r->moving) {
        int why = publish_queued(r);
        work_cpu = now_clk(CLOCK_THREAD_CPUTIME_ID);            /* a wait for room in the queue is not work */
        if (r->pump_last_ns) r->pump_last_ns = now_clk(CLOCK_MONOTONIC);
        return why;
    }
    generation *g = cur;                /* r == &g->r */
    int refill = g->state == PRIVATE_ADOPTED;
    if (!refill && g->state != PRIVATE_GENERATING) return TP3P_AB_GEN;
    if (!refill && !r->first_work_ns)   /* moving_join needs it once this run is a parent */
        r->first_work_ns = now_clk(CLOCK_MONOTONIC) - r->gen_start_ns;
    if (!refill && !r->refold) commit_rows(r);  /* a re-fold shares the parent's row bank: committed only when adopted */
    g->state = refill ? PRIVATE_REFILL : PRIVATE_BATCH;
    if (!refill) join.batched = 1;
    if (!refill) r->bt_end = now_clk(CLOCK_MONOTONIC);      /* the candidate's first batch is built */
    if (!refill) r->bt_cand_end = r->bt_cand0;              /* its own generation is not "candidate service" inside its gen time */
    if (swapcontext(&g->continuation, &driver)) return TP3P_AB_GEN;
    if (g->state != PRIVATE_ADOPTED) {
        r->restart_wait = 1;
        return X4_AT(r);
    }
    if (refill) {
        if (r->pump_last_ns) r->pump_last_ns = now_clk(CLOCK_MONOTONIC);
        return r->abort_why;
    }
    if (r->abort_why) {                 /* a failed adoption is never erased: no further row */
        r->buffered = 0;
        r->committed = 0;
        return r->abort_why;
    }
    if (r->reserved || r->published != r->buffered || !r->head_published)
        return TP3P_AB_GEN;
    if (r->refold) r->published += r->pub_base;  /* a re-fold counted its own batch alone for the test above */
    r->buffered = 0; /* the first batch already crossed C.prod */
    r->committed = 0;
    return 0;
}

/*  (R-A): the open-prefix words of one record, from the exact anchored, serialized step and stop.
 * x_req = the highest position of the two walks + the one-tick lookahead Tv T + Ta T^2 / 2 + J T^3 / 6 (the checker's own magnitudes, the J of the row holding that position): the rows and
 * chunks a judge needs reach strictly beyond it. Ownership on both sides: owner(x) = the first row with s1 > x + win(s1) (the successor at an edge); the anchor's row = the first with s1 > x.
 * The last row owns beyond its end only on a closed table. 0 = written; OPEN_LATER = no row is known that far yet: the pair stays private and is asked for again at the next step
 * (open_drive keeps the generator far enough from the known end, so this is the net behind it); TP3P_AB_CAP = it does not fit the fields. */
#define OPEN_LATER (-1)
static int open_row_after(const tp3g_ho_job *j, double x)            /* first row with s1 > x, clamped to the last */
{
    int lo = j == &hjob.j ? atomic_load_explicit(&hjob.tail, memory_order_relaxed) : 0, hi = j->n - 1;
    while (lo < hi) {
        const int mid = lo + (hi - lo) / 2;
        if (j->rows[TP3P_RM(mid)].s1 <= x) lo = mid + 1;
        else hi = mid;
    }
    return lo;
}
static int open_row_owner(const tp3g_ho_job *j, double x)            /* first row with s1 > x + win(s1); j->n when no row */
{
    int lo = j == &hjob.j ? atomic_load_explicit(&hjob.tail, memory_order_relaxed) : 0, hi = j->n;
    while (lo < hi) {
        const int mid = lo + (hi - lo) / 2;
        if (j->rows[TP3P_RM(mid)].s1 > x + chk_win_w(j->rows[TP3P_RM(mid)].s1)) hi = mid;
        else lo = mid + 1;
    }
    return lo;
}
typedef struct { double x, v, a, Tv, Ta, xhi, tv, ta; } open_walk_t;
static void open_walk_start(open_walk_t *w)      /* a walk starts from the state: its magnitudes restart there (walk_start of the checker) */
{
    w->Tv = fabs(w->v);
    w->Ta = fabs(w->a);
}
static void open_walk(open_walk_t *w, const pc_t *p, uint32_t n)
{
    uint32_t q;
    for (q = 0; q < n; q++) {
        const double j = p[q].j, h = p[q].h;
        w->Tv += fabs(w->a) * h + fabs(j) * h * h / 2.0;
        w->Ta += fabs(j) * h;
        tp3_piece_eval(w->x, w->v, w->a, j, h, &w->x, &w->v, &w->a);
        if (w->x > w->xhi) w->xhi = w->x;
    }
}
static int open_words(double x, double v, double a, const pc_t *p1, uint32_t n1, const pc_t *p2a, uint32_t n2a, const pc_t *p2b, uint32_t n2b, int final, uint64_t *cov, uint64_t *upper, int *row, double *stop_x)
{
    const tp3g_ho_job *j = &hjob.j;
    open_walk_t w = { x, v, a, 0.0, 0.0, x, 0.0, 0.0 };
    int c0, cj, c1;
    uint64_t ch, ce;
    double x_req;
    open_walk_start(&w);
    open_walk(&w, p1, n1);              /* the step */
    w.tv = w.Tv;
    w.ta = w.Ta;
    open_walk_start(&w);
    open_walk(&w, p2a, n2a);            /* the stop, from the step's end */
    open_walk(&w, p2b, n2b);
    if (w.Tv > w.tv) w.tv = w.Tv;
    if (w.Ta > w.ta) w.ta = w.Ta;
    c0 = open_row_after(j, x);
    cj = open_row_owner(j, w.xhi);
    if (cj >= j->n) cj = j->n - 1;
    x_req = w.xhi + (w.tv * CHK_P2_T + w.ta * CHK_P2_T * CHK_P2_T * 0.5 + j->rows[TP3P_RM(cj)].J * CHK_P2_T * CHK_P2_T * CHK_P2_T / 6.0);
    c1 = open_row_owner(j, x_req);
    if (c1 > hjob.elast) {              /* the row must have its whole chunk and its successor's cell on the way, not only be known */
        if (!final) return OPEN_LATER;
        c1 = j->n - 1;
    }
    ch = c1 >= c0 && hjob.rowq[TP3P_RM(c1)] >= hjob.rowq[TP3P_RM(c0)] ? hjob.rowq[TP3P_RM(c1)] - hjob.rowq[TP3P_RM(c0)] + 1u : 1u;
    ce = c1 >= c0 ? (uint64_t)(c1 - c0) + 1u : 1u;
    if (ch > 512u || ce > 2048u) return TP3P_AB_CAP;
    *cov = (uint64_t)TP3_X1_F_OPEN | TP3_X1_COV(ch, ce) | TP3_X1_FRAME_BITS(hjob.fr);
    *upper = 1u + (hjob.rowq[TP3P_RM(c0)] - j->seq_first); *row = c0; *stop_x = w.x;
    return 0;
}
/* THE RELEASE RULE of the grown rows' cells: exactly what the step/stop pair about to be published needs (its advertised cells, to the end of their last chunk, so that chunk can seal,
 * plus one successor), nothing ahead of it. Publication is batched (up to 8 entries at one instant) and RT loads pending cells before the next entry, so any extra portion per entry lands as one
 * burst and holds the entries back. The need advances with motion itself. The slot credit is the cell ring's own (put_cells_range
 * waits). The last row of an open table is held until the close. */
static int open_release(run_t *r, int need)
{
    const int lim = hjob.taken ? r->ncells : r->ncells - 1;
    const int to = need < lim ? need : lim;
    if (hjob.cells_out <= 0 || to <= hjob.cells_out)         /* the HEAD has not published its cells yet, or the need is out already */
        return 0;
    return put_cells_range(r, hjob.cells_out, to);
}
static int open_entry_release(run_t *r, const unsigned char *rec)    /* the cells of the entry about to be released */
{
    const tp3g_ho_job *j = &hjob.j;
    const unsigned char *h = rec + 32u;
    const uint64_t w5 = x1f_u64(h + 5u * 8u);
    double x;
    int c1;
    {   /* the producer's own step list: the start x of this grid, for the machine's row */
        const uint64_t g = x1f_u64(h + 3u * 8u);
        hjob.og_g[g % TP3P_OG] = g + 1u;
        memcpy(&x, h + 7u * 8u, 8); hjob.og_x[g % TP3P_OG] = x -= rec_way(w5); hjob.og_f[g % TP3P_OG] = hjob.fr;
    }
    if (!(w5 & TP3_X1_F_OPEN))
        return 0;
    if (hjob.cells_out >= (hjob.taken ? r->ncells : r->ncells - 1))
        return 0;
    /* x: the start of the step, in the job's numbers (above) */
    c1 = open_row_after(j, x) + (int)TP3_X1_COV_CE(w5);
    if (c1 > j->n - 1) c1 = j->n - 1;
    while (c1 + 1 < j->n && hjob.rowq[TP3P_RM(c1 + 1)] == hjob.rowq[TP3P_RM(c1)]) c1++;
    return open_release(r, c1 + 2);
}
/* ---- composition: compose_case of native_case.py, entry by entry ---- */
static int build_publish(run_t *r, uint64_t gidx, uint32_t flags, int is_head, double x, double v, double a, double s_x,
                         const pc_t *p1, uint32_t n1, const pc_t *p2a, uint32_t n2a, const pc_t *p2b, uint32_t n2b)
{
    unsigned char *rec = r->rec;
    uint64_t hd[13];
    uint32_t n2 = n2a + n2b, i, nf = X1F_NOFLIP;
    size_t len = 136u + 16u * (size_t)(n1 + n2), off = 136u;
    if (n1 > TP3_X1_CAP1 || n2 > TP3_X1_CAP2) {
        return TP3P_AB_CAP;
    }
    memset(hd, 0, sizeof hd);
    memset(rec, 0, 32);
    memcpy(rec + 16, &nf, 4);           /* fw = no flip; ed, w0d, w1d, fb, ckm all 0 */
    hd[2] = r->sid;                     /* publication sid; canonical job remains in W_JOB */
    hd[4] = r->x4w4;                    /* v15: latch count << 16 | attempt 0 (EX11); 0 on the -n / file-twin path (the legacy grammar, its hash unchanged) */
    hd[3] = gidx;
    hd[5] = (uint64_t)flags | ((uint64_t)n1 << 32);
    hd[6] = n2;                         /* the high half stays 0 (tp3_x1.c:608) */
    if (r->open && r->x4on && r->publish) {        /* coverage and successor words; W10 = the applied scale on an ordinary step */
        uint64_t cov = 0u, up = 0u;
        const int why = open_words(x, v, a, p1, n1, p2a, n2a, p2b, n2b, hjob.taken, &cov, &up, &r->hr[gidx % IN_KEEP], &r->stop_x); r->se[gidx % IN_KEEP] = r->stop_x;
        if (why) return why;            /* a pair that cannot be named stays private; the last released stored stop holds */
        hd[5] |= cov;
        if (!is_head) hd[6] |= up << 32;
    }
    memcpy(&hd[7], &x, 8);
    memcpy(&hd[8], &v, 8);
    memcpy(&hd[9], &a, 8);
    if (r->open && r->x4on && r->publish && !is_head && !(flags & (TP3_X1_F_LAND | TP3_X1_F_INTERNAL_STOP))) hd[10] = r->x4rec[TP3_X1_PR_NET];       /* the HEAD's scale, also after a feed change: the checker compares it with the chain's */
    else memcpy(&hd[10], &s_x, 8);
    memcpy(rec + 32, hd, sizeof hd);
    for (i = 0; i < n1; i++, off += 16) {
        memcpy(rec + off, &p1[i].j, 8);
        memcpy(rec + off + 8, &p1[i].h, 8);
    }
    for (i = 0; i < n2a; i++, off += 16) {
        memcpy(rec + off, &p2a[i].j, 8);
        memcpy(rec + off + 8, &p2a[i].h, 8);
    }
    for (i = 0; i < n2b; i++, off += 16) {
        memcpy(rec + off, &p2b[i].j, 8);
        memcpy(rec + off + 8, &p2b[i].h, 8);
    }
    if (!r->publish || !r->x4on) {      /* the live X4 path does this in commit_rows */
        r->hash = fnv(r->hash, rec, len);
        r->entries++;
    }
    if (!r->publish) {
        return 0;
    }
    if (is_head && !r->incumbent_sid && !(r->x4on && r->x4rec[TP3_X1_PR_PARENT])) {
        int why = r->cells ? put_cells_job(r) : put_cell_once(r);      /* the job's n cells; the -g pilot (cells NULL) is unchanged */
        if (why) {
            return why;
        }
        {
            uint64_t seen = atomic_load_explicit(&segc->chunks.prod, memory_order_acquire);
            if (seen < r->chunk_prod) {
                return TP3P_AB_CHUNK;   /* the HEAD never precedes its chunk */
            }
        }
    }
    if (r->x4on) {
        unsigned i = r->buffered;
        if (i >= TP3_X4_FIRST_MAX || len > sizeof r->batch[i].rec) return TP3P_AB_CAP;
        memcpy(r->batch[i].rec, rec, len);
        memcpy(r->batch[i].id, r->x4id, sizeof r->batch[i].id);
        if (is_head) memcpy(r->batch_head, r->x4rec, sizeof r->batch_head);
        r->batch[i].g = gidx;
        r->batch[i].flags = flags;
        r->buffered++;
        if ((!r->refold && (r->recover || !r->x4rec[TP3_X1_PR_PARENT]) && r->published == 1u + TP3_X4_K1 &&
             r->buffered == WAIT_COMPLETION) ||
            r->buffered == (r->head_published ? TP3_X4_BATCH : r->first_gap + 1u + TP3_X4_K1) ||
            (flags & (TP3_X1_F_LAND | TP3_X1_F_ZERO_END))) return publish_batch(r);
        return 0;
    }
    return put_wait_entry(r, rec, gidx, flags, is_head, NULL, NULL);
}

static void walk(const pc_t *p, uint32_t n, double *x, double *v, double *a)
{
    uint32_t i;
    for (i = 0; i < n; i++) {
        double x2, v2, a2;
        tp3_piece_eval(*x, *v, *a, p[i].j, p[i].h, &x2, &v2, &a2);      /* the evaluator X1's chain uses, bit for bit */
        *x = x2;
        *v = v2;
        *a = a2;
    }
}

/*  O2R: the pool address of n pieces at physical offset po, or NULL (the caller refuses TP3P_AB_CAP) unless [po, po + n) lies inside the physical fill.
 * Never NULL while the O2R invariants hold (only live items are read, PO2/PO3): tested, never assumed. n = 0 at po = nphys is the valid one-past address */
static const pc_t *pool_at(const run_t *r, uint32_t po, uint32_t n)
{
    if ((size_t)po > r->nphys || (size_t)n > r->nphys - (size_t)po) {
        return 0;
    }
    return &r->pool[po];
}

/* advance to the last branch row with key <= next (both only grow); rows [bfloor, nbr) are the only ones read again */
static void br_floor(run_t *r)
{
    while (r->bfloor + 1 < r->nbr && r->bkey[PR_B(r->bfloor + 1)] <= r->next) r->bfloor++;
}

static void pr_ring_full(run_t *r, const char *ring, long limit, int line)
{
    fprintf(TP3G_ERR, "tp3_prod: TP3_RING_FULL site tp3_prod.c:%d ring %s nstep %ld next %ld nbr %ld floor %ld limit %ld\n",
            line, ring, r->nstep, r->next, r->nbr, r->bfloor, limit);
    r->abort_why = TP3P_AB_CAP;
}

static int open_later(run_t *r, double x)       /* one line per run */
{
    if (!r->later++)
        fprintf(TP3G_ERR, "tp3_prod.c:%d TP3_NAME_LATER a step at x %.9f waits for more of the path: rows known %d to %.9f, driven on %d\n", __LINE__, x, hjob.j.n,
                hjob.j.rows[TP3P_RM(hjob.j.n - 1)].s1, r->drive);
    return 0;
}
/* build every entry that can be built now. final = 1 after the run: the last step entry may be built (and carries LAND when land_ok); 2 = it has to end on the planned stop r->leg_at. 0 or TP3P_AB_* */
static int try_emit(run_t *r, int final, int land_ok)
{
    int why;
    if (!r->head_done) {
        const pc_t *ph;
        if (r->nbr < 1 || r->bkey[0] != 0) {
            return 0;
        }
        ph = pool_at(r, r->bpo[0], r->bn[0]);  /* O2R: physical (no compaction before the HEAD: bpo[0] is where branch row 0 was stored) */
        if (!ph) {
            return TP3P_AB_CAP;
        }
        if (r->x4on && r->x4rec[TP3_X1_PR_PARENT] &&
            (r->nbr < 2 || r->nstep < r->bkey[1] || (!final && r->nstep < 2)))
            return 0;                    /* have a complete first STEP's source before proposing HEAD */
        if (r->x4on && (r->x4rec[TP3_X1_PR_PARENT] || r->refold) &&
            (memcmp(&r->bx[0], &r->x4seam[0], 8) ||
             memcmp(&r->bv[0], &r->x4seam[1], 8) ||
             memcmp(&r->ba[0], &r->x4seam[2], 8)))
            return X4_AT(r);             /* do not publish a reconstructed seam */
        why = r->refold ? 0 :      /* the publication already has its HEAD */
            build_publish(r, r->x4on ? r->x4g0 : 1u, TP3_X1_F_HEAD, 1, r->bx[0], r->bv[0], r->ba[0], 0.0, 0, 0, ph, r->bn[0], 0, 0);
        if (why) {
            return why == OPEN_LATER ? open_later(r, r->bx[0]) : why;
        }
        r->sx = r->bx[0];
        r->sv = r->bv[0];
        r->sa = r->ba[0];
        r->head_done = 1;
        r->next = 0;
        r->nb = 0;
    }
    for (;;) {
        long k = r->next, b, key, m;
        uint32_t flags = 0, n2a = 0, n1, ntail = 0;
        double x, v, a, s_x = 0.0;
        const pc_t *p2a = 0, *p1, *p2b;
        if (k >= r->nstep) {
            return 0;
        }
        br_floor(r);
        while (r->nb < r->nbr && r->bkey[PR_B(r->nb)] <= k) {
            r->nb++;
        }
        if (r->nb >= r->nbr) {
            return 0;
        }
        b = r->nb;
        key = r->bkey[PR_B(b)];
        if (r->nstep < key) {
            return 0;                   /* the steps k .. key - 1 are not all here yet */
        }
        if (!final && k == r->nstep - 1) {
            return 0;                   /* the possible last step: held until another row or the end of the run decides LAND */
        }
        x = r->sx;
        v = r->sv;
        a = r->sa;
        {   /* the declared state of key k: a branch row of key k when there is one (compose_case states[key]), else the running state */
            long q;
            for (q = b - 1; q >= r->bfloor && r->bkey[PR_B(q)] >= k; q--) {
                if (r->bkey[PR_B(q)] == k) {
                    x = r->bx[PR_B(q)];
                    v = r->bv[PR_B(q)];
                    a = r->ba[PR_B(q)];
                    break;
                }
            }
        }
        n1 = r->step_n[PR_S(k)];
        if (k == 0 && !r->refold) {
            flags |= TP3_X1_F_FIRST;
        }
        if (final && land_ok && k == r->nstep - 1) {
            if (r->x4on && r->x4s == 0.0) {
                return TP3P_AB_GEN;     /* a section never ends at feed 0: that is realtime's hold */
            } else {
                flags |= TP3_X1_F_LAND;
                s_x = r->row.s1;
            }            /* cells[-1].s1: the one cell's end */
        }
        /* stops[k + 1] = steps[k + 1 .. key - 1] then the branch row of key `key` (the branch pieces themselves when key = k + 1) */
        for (m = k + 1; m < key; m++) {
            ntail += r->step_n[PR_S(m)];
        }
        if (ntail + r->bn[PR_B(b)] > TP3_X1_CAP2) {
            return TP3P_AB_CAP;
        }
        if (key > k + 1) {
            /* the steps k + 1 .. key - 1 must be contiguous in the pool (stored in row order, no branch row between them): tested, never assumed */
            for (m = k + 1; m < key - 1; m++) {
                if (r->step_off[PR_S(m + 1)] != r->step_off[PR_S(m)] + r->step_n[PR_S(m)]) {
                    return TP3P_AB_CAP;
                }
            }
            /*  O2R: the predicate above stays on the LOGICAL offsets (it accepts and refuses exactly as before); the span is read at the PHYSICAL offsets,
             * which logical contiguity plus order-preserving compaction make contiguous too (PO3). Defensive, fail-closed: tested, never assumed */
            for (m = k + 1; m < key - 1; m++) {
                if (r->step_po[PR_S(m + 1)] != r->step_po[PR_S(m)] + r->step_n[PR_S(m)]) {
                    return TP3P_AB_CAP;
                }
            }
            p2a = pool_at(r, r->step_po[PR_S(k + 1)], ntail);
            if (!p2a) {
                return TP3P_AB_CAP;
            }
            n2a = ntail;
        }
        p1 = pool_at(r, r->step_po[PR_S(k)], n1);     /* O2R: physical reads of step k and branch row b (both live: k = next, bkey[b] > k) */
        p2b = pool_at(r, r->bpo[PR_B(b)], r->bn[PR_B(b)]);
        if (!p1 || !p2b) {
            return TP3P_AB_CAP;
        }
        if ((flags & TP3_X1_F_LAND) || (final == 2 && k == r->nstep - 1)) {
            double lx = x, lv = v, la = a;
            const double zero = 0.0, lend = flags & TP3_X1_F_LAND ? s_x : r->leg_at;

            walk(p1, n1, &lx, &lv, &la);
            if (flags & TP3_X1_F_LAND) {    /* on a planned stop inside the job the step itself ends, not only its stop */
                walk(p2a, n2a, &lx, &lv, &la);
                walk(p2b, r->bn[PR_B(b)], &lx, &lv, &la);
            }
            if (memcmp(&lx, &lend, sizeof(lx)) || memcmp(&lv, &zero, sizeof(lv)) ||
                memcmp(&la, &zero, sizeof(la)))
                return TP3P_AB_GEN;
        }
        why = build_publish(r, (r->x4on ? r->x4g0 : 1u) + (uint64_t)k + 1u, flags, 0, x, v, a, s_x, p1, n1, p2a, n2a, p2b, r->bn[PR_B(b)]);
        if (why) {
            return why == OPEN_LATER ? open_later(r, x) : why;
        }
        walk(p1, n1, &x, &v, &a);
        r->sx = x;
        r->sv = v;
        r->sa = a;
        if (flags & TP3_X1_F_ZERO_END) r->zero_end = 1;
        if (flags & TP3_X1_F_LAND) {
            r->land = 1;
        }
        r->next = k + 1;
    }
}

/* ---- the generator's real sink ---- */
static void win_mark(run_t *r)
{
    long w = r->win ? r->win->windows : 0;
    if (!r->moving && w != r->win_seen) {
        r->win_seen = w;
        tp3_prod_event(TP3P_EV_WIN_REL, (uint64_t)w, (uint64_t)r->nstep, (uint64_t)(r->entries + uncommitted_rows(r)));
    }
}

/*  O2R ( §5 O2): order-preserving compaction of the live pieces. After the HEAD try_emit reads only the steps [next, nstep) and the branch
 * rows whose key exceeds next (Lemma P: entry k >= next reads step k, the steps k + 1 .. key - 1 and the first branch row of key > k); nothing else in the pool
 * is read again. The first live branch row is found from next by bisection on the strictly increasing keys (sk_branch), never taken from the stale nb (PO9).
 * ONLY the pool moves (PO10): npool, the logical offsets step_off / boff and every metadata array (step_n, bkey, bx, bv, ba, bn) keep their values, so every
 * predicate and every published byte is the old one. The live items are visited in ascending logical order (a merge of the steps and the branch rows by
 * logical offset; on a tie the branch row, which then has 0 pieces and was stored first) and moved down with memmove: physical order = logical order (append
 * plus this compaction), so the destination never exceeds the source, tested (fail-closed TP3P_AB_CAP). A row of 0 pieces gets the in-order offset dst. Called
 * only from the sinks before a store, never inside try_emit, so no address try_emit holds is moved. Before the HEAD everything is live: nothing to do. */
static int pool_compact(run_t *r)
{
    long s = r->next, b, lo = r->bfloor, hi = r->nbr;
    size_t dst = 0;
    if (!r->head_done) {
        return 0;
    }
    while (lo < hi) {                   /* the first b with bkey[b] > next */
        long mid = lo + (hi - lo) / 2;
        if (r->bkey[PR_B(mid)] > r->next) {
            hi = mid;
        } else {
            lo = mid + 1;
        }
    }
    b = lo;
    while (s < r->nstep || b < r->nbr) {
        int take_b = b < r->nbr && (s >= r->nstep || r->boff[PR_B(b)] <= r->step_off[PR_S(s)]);
        uint32_t *po = take_b ? &r->bpo[PR_B(b)] : &r->step_po[PR_S(s)];
        size_t n = take_b ? (size_t)r->bn[PR_B(b)] : (size_t)r->step_n[PR_S(s)];
        if ((size_t)*po < dst || (size_t)*po > r->nphys || n > r->nphys - (size_t)*po) {
            return TP3P_AB_CAP;         /* the physical-order invariant is broken: refuse, never move */
        }
        if (n > 0 && (size_t)*po != dst) {
            memmove(&r->pool[dst], &r->pool[*po], n * sizeof(pc_t));
        }
        *po = (uint32_t)dst;
        dst += n;
        if (take_b) {
            b++;
        } else {
            s++;
        }
    }
    r->nphys = dst;
    return 0;
}

/*  O2R: room for n more pieces: compact only when the physical fill needs it, then test again; still short is TP3P_AB_CAP (fail-closed, the unchanged
 * reason; unreachable with the product PC_POOL >= PC_LIVE by Lemma P, reachable with a planted test pool below the live peak) */
static int pool_fit(run_t *r, size_t n)
{
    if (r->nphys + n <= PC_POOL) {
        return 0;
    }
    if (pool_compact(r)) {
        return TP3P_AB_CAP;
    }
    return r->nphys + n > PC_POOL ? TP3P_AB_CAP : 0;
}

static void sk_stream_row(void *ctx, long c, const tp3g_tok *t, int n)
{
    run_t *r = ctx;
    int i;
    beat();                             /* before the abort return, the generator keeps calling the sink after an abort */
    if (r->abort_why) {
        return;
    }
    if (r->moving && !private_poll()) {
        if (!r->abort_why) r->abort_why = X4_AT(r);
        return;
    }
    win_mark(r);
    if (r->nstep - r->next >= PR_RS) {  /* the step ring is full: refuse before writing, never overwrite */
        pr_ring_full(r, "step", PR_RS, __LINE__);
        return;
    }
    if (c != r->nstep || n <= 0 || n > (int)TP3_X1_CAP1 || pool_fit(r, (size_t)n)) {
        r->abort_why = TP3P_AB_CAP;
        return;
    }
    r->step_off[PR_S(c)] = (uint64_t)r->npool;
    r->step_po[PR_S(c)] = (uint32_t)r->nphys;
    r->step_n[PR_S(c)] = (uint16_t)n;
    if (r->fs) {
        fprintf(r->fs, "%ld\t%d", c, n);
    }
    for (i = 0; i < n; i++) {
        double h = tok_h(&t[i]);
        if (!(t[i].j == t[i].j && t[i].j - t[i].j == 0.0 && piece_floor_ok(h))) {
            r->abort_why = TP3P_AB_GEN;
            return;
        }
        r->pool[r->nphys].j = t[i].j;
        r->pool[r->nphys].h = h;
        r->nphys++;
        r->npool++;
        r->shash = fnvd(fnvd(r->shash, t[i].j), h);
        if (r->fs) {
            fprintf(r->fs, "\t%a:%a", t[i].j, h);
        }
    }
    if (r->fs) {
        fputc('\n', r->fs);
    }
    r->shash = fnv(r->shash, &c, sizeof c);
    r->nstep++;
    pr_last_nstep = r->nstep;
    if (r->nstep - r->next > pr_hw_step) pr_hw_step = r->nstep - r->next;
    beat();
    r->abort_why = try_emit(r, 0, 0);
}

static void sk_stream(void *ctx, long c, const tp3g_tok *t, int n)
{
    run_t *r = ctx;
    if (r->fr_due) return;              /* behind the head for the next frame: this run of the generator ends, the step is made again there (sk_branch) */
    sk_stream_row(ctx, c + r->cbase, t, n);
    r->gen_stop = r->abort_why || r->restart_wait;
}

static void sk_branch_row(void *ctx, long c, double x, double v, double a, const tp3g_tok *t, int n)
{
    run_t *r = ctx;
    int i;
    beat();                             /* as sk_stream */
    if (r->abort_why) {
        return;
    }
    if (r->moving && !private_poll()) {
        if (!r->abort_why) r->abort_why = X4_AT(r);
        return;
    }
    win_mark(r);
    br_floor(r);
    if (r->nbr - r->bfloor >= PR_RB) {  /* the branch ring is full: refuse before writing, never overwrite */
        pr_ring_full(r, "branch", PR_RB, __LINE__);
        return;
    }
    if ((r->nbr == 0 ? c != 0 : c <= r->bkey[PR_B(r->nbr - 1)]) || n < 0 || n > (int)TP3_X1_CAP2 ||
            c > r->nstep || !(x == x && x - x == 0.0 && v == v && v - v == 0.0 && a == a && a - a == 0.0) || pool_fit(r, (size_t)n)) {
        r->abort_why = TP3P_AB_CAP;     /* O2R: the pool test is last (every term refuses with the same TP3P_AB_CAP; a compaction moves nothing observable) */
        return;
    }
    r->bkey[PR_B(r->nbr)] = c;
    r->bx[PR_B(r->nbr)] = x;
    r->bv[PR_B(r->nbr)] = v;
    r->ba[PR_B(r->nbr)] = a;
    r->boff[PR_B(r->nbr)] = (uint64_t)r->npool;
    r->bpo[PR_B(r->nbr)] = (uint32_t)r->nphys;
    r->bn[PR_B(r->nbr)] = (uint16_t)n;
    if (r->fb) {
        fprintf(r->fb, "%ld\t%a\t%a\t%a\t%d", c, x, v, a, n);
    }
    r->shash = fnvd(fnvd(fnvd(fnv(r->shash, &c, sizeof c), x), v), a);
    for (i = 0; i < n; i++) {
        double h = tok_h(&t[i]);
        if (!(t[i].j == t[i].j && t[i].j - t[i].j == 0.0 && piece_floor_ok(h))) {
            r->abort_why = TP3P_AB_GEN;
            return;
        }
        r->pool[r->nphys].j = t[i].j;
        r->pool[r->nphys].h = h;
        sliver_note(n, i, h);
        r->nphys++;
        r->npool++;
        r->shash = fnvd(fnvd(r->shash, t[i].j), h);
        if (r->fb) {
            fprintf(r->fb, "\t%a:%a", t[i].j, h);
        }
    }
    if (r->fb) {
        fputc('\n', r->fb);
    }
    {
        /*  bkey v1: the row is fully accepted here (keys, state and tokens validated), so bhash / bgap cover exactly the nbr rows that OUT.id branch_rows counts.
         * The raw argument c is hashed as int64, 8 bytes little-endian whatever the host: the reader hashes the OUT.branch column 1 the same way */
        unsigned char kb[8];
        uint64_t ku = (uint64_t)(int64_t)c;
        int bi;
        for (bi = 0; bi < 8; bi++) {
            kb[bi] = (unsigned char)((ku >> (8 * bi)) & 0xFFu);
        }
        r->bhash = fnv(r->bhash, kb, sizeof kb);
        if (r->nbr > 0 && c - r->bkey[PR_B(r->nbr - 1)] > r->bgap) {
            r->bgap = c - r->bkey[PR_B(r->nbr - 1)];
        }
    }
    r->nbr++;
    br_floor(r);
    if (r->nbr - r->bfloor > pr_hw_br) pr_hw_br = r->nbr - r->bfloor;
    beat();
    r->abort_why = try_emit(r, 0, 0);
}

/* THE ZERO POINT OF A LONG PATH GOES ALONG (tp3_frame.h): at the first block head at or beyond TP3_S_MOVE the generator ends (the steps before that head are out) and goes on from the same state in the next
 * frame (run_section_job). Not when the job is known to its end: it ends in this frame. The generator needs known rows in front of it to start */
static int frame_due(const run_t *r, long c, double x)
{
    return c > 0 && r->open && r->x4on && r != &spare->r && !adopted_sid && !hjob.taken && x >= TP3_S_MOVE && open_row_after(&hjob.j, x) + 2 < r->drive;
}
static void sk_branch(void *ctx, long c, double x, double v, double a, const tp3g_tok *t, int n)
{
    run_t *r = ctx;
    if (r->fr_due) return;
    if (c == 0 && r->cbase) {           /* the generator goes on in the next frame: this state and a stop from it are known from the block before */
        if (!r->abort_why && (memcmp(&x, &r->x4seam[0], 8) || memcmp(&v, &r->x4seam[1], 8) || memcmp(&a, &r->x4seam[2], 8))) r->abort_why = X4_AT(r);
        r->gen_stop = r->abort_why || r->restart_wait;
        return;
    }
    const int due = frame_due(r, c, x);
    sk_branch_row(ctx, c + r->cbase, x, v, a, t, n);
    /* The order of the calls: tp3g_section.c sw_branch holds a stop row back until the next one comes, so step c is here before the stop row of head c, and behind this row the same replay brings the steps and stop rows
     * up to the window head, where the generator sees gen_stop and ends. Nobody has step c yet: it waits for the stop row of the next head. From here on everything of this run is left out; the generator makes it again
     * in the next frame, from this state. Not when a feed change took over just now, or a step before this head waits for more of the path: at a later head */
    r->fr_due = due && !adopted_sid && !r->abort_why && !r->restart_wait && r->next == c + r->cbase;
    if (r->fr_due) r->nstep = r->next;
    r->gen_stop = r->abort_why || r->restart_wait || r->fr_due;
}

static void sk_ck(void *ctx, long c, double x, double v, double a, double dist, long nt, const char *pub, long runs, long ticks, int latch, const char *kind)
{
    (void)ctx; (void)c; (void)x; (void)v; (void)a; (void)dist; (void)nt; (void)pub; (void)runs; (void)ticks; (void)latch; (void)kind;
}

static void sk_ceil(void *ctx, const tp3g_ceilrow *row)
{
    (void)ctx; (void)row;
}

/* ---- buffers ---- */
static int make_cap(tp3g_seccap *c, int ev, int cs, int cc, int tok)
{
    memset(c, 0, sizeof(*c));
    c->ev = malloc((size_t)ev * sizeof(tp3g_capev));
    c->s = malloc((size_t)cs * sizeof(tp3g_caps));
    c->b = malloc((size_t)cs * sizeof(tp3g_capb));
    c->k = malloc((size_t)cs * sizeof(tp3g_capk));
    c->cl = malloc((size_t)cc * sizeof(tp3g_ceilrow));
    c->tok = malloc((size_t)tok * sizeof(tp3g_tok));
    c->cap_ev = ev;
    c->cap_s = c->cap_b = c->cap_k = cs;
    c->cap_c = cc;
    c->cap_tok = tok;
    return c->ev && c->s && c->b && c->k && c->cl && c->tok;
}

/* One guarded stack (a PROT_NONE page below and above). NULL = refused. */
static void *alloc_stack(void)
{
    long page = sysconf(_SC_PAGESIZE);
    if (page <= 0 || GEN_STACK_BYTES % page ||
        (size_t)page > (SIZE_MAX - GEN_STACK_BYTES) / 2u) return NULL;
    size_t bytes = GEN_STACK_BYTES + 2u*(size_t)page;
    char *base = mmap(NULL, bytes, PROT_NONE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (base == MAP_FAILED || mprotect(base+page, GEN_STACK_BYTES, PROT_READ | PROT_WRITE))
        return NULL;
    return base+page;
}

static int alloc_generation(generation *g, int own_stack)
{
    run_t *r = &g->r;
    g->ws = calloc(1, sizeof(*g->ws));
    g->win = calloc(1, sizeof(*g->win));
    g->wres = calloc(1, sizeof(*g->wres));
    g->gate = calloc(CAP_PC, sizeof(*g->gate));
    if (!g->ws || !g->win || !g->wres || !g->gate ||
        !make_cap(&g->capture, WIN_EV, WIN_CS, WIN_CC, WIN_TOK)) return -1;
    if (own_stack && !(g->stack = alloc_stack())) return -1;
    r->pool = malloc(PC_POOL * sizeof(pc_t));
    r->step_off = malloc((size_t)PR_RS * sizeof(uint64_t));
    r->step_n = malloc((size_t)PR_RS * sizeof(uint16_t));
    r->step_po = malloc((size_t)PR_RS * sizeof(uint32_t));     /* O2R */
    r->bkey = malloc((size_t)PR_RB * sizeof(long));
    r->bx = malloc((size_t)PR_RB * sizeof(double));
    r->bv = malloc((size_t)PR_RB * sizeof(double));
    r->ba = malloc((size_t)PR_RB * sizeof(double));
    r->boff = malloc((size_t)PR_RB * sizeof(uint64_t));
    r->bn = malloc((size_t)PR_RB * sizeof(uint16_t));
    r->bpo = malloc((size_t)PR_RB * sizeof(uint32_t));                         /* O2R */
    if (!r->pool || !r->step_off || !r->step_n || !r->step_po || !r->bkey || !r->bx || !r->bv || !r->ba || !r->boff || !r->bn || !r->bpo) {
        return -1;
    }
    return 0;
}

static int alloc_bufs(void)
{
    int two = product_role == TP3_ROLE_D2;
    if (bufs_ok) { return 0; } S1P_START();
    if (alloc_generation(parent, two) ||
        (two && (alloc_generation(spare, 1) || !(driver_stack = alloc_stack())))) return -1;
    run = &parent->r;
    trace = calloc(TP3P_TRACE_MAX, sizeof(*trace));
    if (!trace) return -1;
    bufs_ok = 1;
    atexit(pr_ring_report);
    return 0;
}

/* ---- one section, live or file ---- */
static void run_reset(run_t *r)
{
    pc_t *pool = r->pool;
    uint64_t *so = r->step_off, *bo = r->boff;
    uint32_t *spo = r->step_po, *bpo = r->bpo;  /* O2R (PO11): the physical offset arrays are kept across sections and jobs; nphys = 0 by the memset */
    uint16_t *sn = r->step_n, *bn = r->bn;
    long *bk = r->bkey;
    double *bx = r->bx, *bv = r->bv, *ba = r->ba;
    memset(r, 0, offsetof(run_t, rec));     /* rec / batch / q / stash lie past this offset and are write-before-read */
    r->pool = pool; r->step_off = so; r->step_n = sn; r->bkey = bk; r->bx = bx; r->bv = bv; r->ba = ba; r->boff = bo; r->bn = bn;
    r->step_po = spo; r->bpo = bpo;
    r->win_seen = -1;
    r->old_to = HUGE_VAL;
    r->hash = r->shash = 0xcbf29ce484222325ull;
    r->bhash = 0xcbf29ce484222325ull;   /* its own domain (keys only); bgap = 0 by the memset */
    r->bt_start = now_clk(CLOCK_MONOTONIC);
    r->bt_cand0 = bt_cand_total;
    r->late_cnt0 = srt ? x3_cnt_raw(TP3_X3_C_FOLLOWS_LATE) : 0u;
}

static void run_section(const tp3g_icell *cell, int publish, FILE *fs, FILE *fb, tp3p_res *res)
{
    static tp3g_row rows[1];
    static tp3g_k7row tab[1];
    tp3g_secin in;
    tp3g_sink sink;
    run_t *r = run;
    int rc;
    run_reset(r);
    r->publish = publish;
    r->fs = fs;
    r->fb = fb;
    r->epoch = cell->epoch;
    r->cfg = cell->cfg_id;
    r->row = cell->row;
    r->win = parent->win;
    r->win_seen = -1;
    memset(res, 0, sizeof(*res));
    if (!tp3_s_span_ok(cell->row.s0, cell->row.s1)) {      /* the -g single-cell pilot takes the same strict section-local admission predicate as run_section_job, before any authorization, descriptor or cell publication */
        fprintf(TP3G_ERR, "tp3_prod: section admission REFUSED (|s| < 35149.0 mm required, finite and ordered): pilot cseq %llu local s0 %.17g s1 %.17g bound 35149.0\n",
                (unsigned long long)cell->cseq, cell->row.s0, cell->row.s1);
        res->abort_why = TP3P_AB_CAP;
        if (publish) tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, 0u, 0u);
        return;
    }
    if (publish) {
        job_t *j = &job;
        r->chunk_prod = j->chunk_prod;
        {   /* xe is taken only from a closed flux window (and kept with it for alive) */
            const int fw = run_flux_take(r);
            if (fw) {
                res->abort_why = fw;
                tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, 0u, 0u);
                return;
            }
        }
        r->sid = cell->epoch * 1024u + 1u;      /* above every earlier stream's sid: the epoch counter only grows (tp3_x1.c g2: sid > last_sid) */
        if (cell->epoch >= (1ull << 22)) {
            res->abort_why = TP3P_AB_CAP;
            return;
        }
        if (alive(r)) {
            res->abort_why = TP3P_AB_EPOCH;
            tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, 0u, 0u);
            return;
        }
        x1f_xend_reset(&segc->steps, &xcy);     /* the stream-epoch handshake of s0pub: key 0, running max and chains dropped */
    } else {
        r->sid = 1u;
    }
    if (product_role == TP3_ROLE_D2) r->gen_start_ns = now_clk(CLOCK_MONOTONIC);
    tp3_prod_event(TP3P_EV_GEN_START, r->xe, r->epoch, r->sid);
    tp3g_intake_secin(cell, rows, tab, &in);
    sink.ctx = r;
    sink.stream = sk_stream;
    sink.branch = sk_branch;
    sink.ck = sk_ck;
    sink.ceil = sk_ceil;
    tp3g_rest_sid = r->sid; rc = tp3g_run_windowed_wait(&in, tab, 1, parent->ws, &parent->capture, parent->gate, CAP_PC, parent->win, &sink, parent->wres, &r->gen_stop);
    tp3_prod_event(TP3P_EV_GEN_END, (uint64_t)(unsigned)parent->wres->code, (uint64_t)parent->wres->rows, (uint64_t)(unsigned)parent->wres->reason);
    res->gen_code = parent->wres->code;
    res->gen_reason = parent->wres->reason;
    res->rows = parent->wres->rows;
    res->windows = parent->wres->windows;
    if (!r->abort_why) {
        if (rc != 0 || parent->wres->rows != r->nstep || (parent->wres->rows > 0 && (r->nbr < 1 || r->bkey[PR_B(r->nbr - 1)] != parent->wres->rows))) {
            r->abort_why = TP3P_AB_GEN;     /* invalid run, or the rows delivered do not match the counts: nothing is completed */
        } else {
            int land_ok = parent->wres->code == 0 && parent->wres->completed && !parent->wres->stopped && parent->wres->rows > 0;
            r->abort_why = try_emit(r, 1, land_ok);
            if (!r->abort_why && !land_ok) {
                r->abort_why = TP3P_AB_GEN; /* the generator stopped: its released prefix is published (proved stops), without LAND */
            }
        }
    }
    res->abort_why = r->abort_why;
    res->entries = r->entries;
    res->land = r->land;
    res->hash = r->hash;
    res->stream_hash = r->shash;
    if (res->abort_why) {
        tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, (uint64_t)r->entries, (uint64_t)parent->wres->rows);
    } else {
        tp3_prod_event(TP3P_EV_END, (uint64_t)r->entries, (uint64_t)parent->wres->windows, (uint64_t)r->land);
    }
}

/* one n-row job (a validated copy: tp3g_cells_of_job passed on exactly these words, cells = its records), live or file. The same body as run_section
 * with three differences only: the generator input is tp3g_ho_secin of the job (rows / n / rowF, ovr 1.0) with tab = the job's tab and n rows; the identity is
 * the job's (epoch, cfg_id, sid = epoch * 1024 + 1 + k when it publishes, 1 otherwise); at the HEAD the n cells go out instead of the pilot's one (put_cells_job).
 * r->row = the LAST row, so LAND's s_x (try_emit: r->row.s1) is cells[-1].s1, the section's s_end at origin +0.0 (compose_case). Everything else (sink, beat,
 * alive, bounded waits, the HEAD's chunk check, the LAND rule, the hashes) is run_section's, unchanged */
static uint64_t run_want_xe;            /* the acked xe a job k > 0 must run in (producer thread only; set by job_slot after rearm, cleared after the job) */
static int run_want_set;

/*  (R-A): growth of the OPEN job, called by the generator at its window heads (tp3g_section.c). The planner appends certified rows beyond j->n and publishes
 * the count with a release store (hjob.avail), and hjob.nfinal + hjob.closed after its last rows. All rows that are there are taken at every head; how many of them the generator may
 * drive on says open_drive; at rest on their end it waits for more (the published steps and their stored stops stay authoritative meanwhile). Which CELLS go out is the release rule
 * above (open_release), as each entry is published. The last cell is held back until the close, so it alone carries the last-cell mark. */
int tp3g_win_grow(void *win, int n);
/* one digest per thread. The planner's bh_open (copied to bh_close before the release store of closed), the producer's bh_prod (the posted prefix, then every row it takes over):
 * the same six words of a row, so at the same row count both show the same word */
static uint64_t row_digest(uint64_t h, const tp3g_row *w, double rowF)
{
    return fnvd(fnvd(fnvd(fnvd(fnvd(fnvd(h, w->s0), w->s1), w->V), w->A), w->J), rowF);
}
/* a run that does not grow with its job needs the WHOLE job: not an open job, or closed (acquire) AND THEN every row taken over and none released */
static int job_whole(void)
{
    if (!hjob.open) return 1;
    if (!atomic_load_explicit(&hjob.closed, memory_order_acquire)) return 0;
    return hjob.j.n == hjob.nfinal && atomic_load_explicit(&hjob.tail, memory_order_relaxed) == 0;
}
static int open_apply(run_t *r, int m, int closed)
{
    tp3g_ho_job *j = &hjob.j;
    int i;
    uint64_t bh = hjob.bh_prod;
    if (closed && m != hjob.nfinal)         /* a closed table is applied whole or not at all */
        return TP3P_AB_GEN;
    for (i = j->n; i < m; i++) {
        tp3g_row *w = &j->rows[TP3P_WM(i)]; const int follows = tp3_s_follows(hjob.ws1, w->s0);
        unsigned char *p = hjob.cells[TP3P_WM(i)];
        const uint32_t nf = TP3G_CELL_NOFLIP;
        const int tl = atomic_load_explicit(&hjob.tail, memory_order_relaxed);
        if (i - tl >= TP3P_ROWCAP || !tp3_s_span_ok(w->s0, w->s1) || !follows) {
            fprintf(TP3G_ERR, "tp3_prod.c:%d TP3_REFUSE apply: tail %d head %d asked %d floor %d holder %d\n", __LINE__, tl, i, m, tl, atomic_load_explicit(&hjob.fholder, memory_order_relaxed));
            return TP3P_AB_CAP;
        }
        memset(p, 0, TP3G_CELL_BYTES);
        memcpy(p, &nf, 4);
        memcpy(p + 16 + 2 * 8, &w->s0, 8);
        memcpy(p + 16 + 3 * 8, &w->s1, 8);
        memcpy(p + 16 + 4 * 8, &w->V, 8);
        memcpy(p + 16 + 5 * 8, &w->A, 8);
        memcpy(p + 16 + 6 * 8, &w->J, 8);
        bh = row_digest(bh, w, hjob.j.rowF[TP3P_RM(i)]); head_digest(i);        /* the producer's own digest, row by row as it takes them over */
        if (follows == 2) hjob.wf++;    /* tp3_frame.h: cell and digests carry the numbers as they came, the job's row those of its steps */
        hjob.ws1 = w->s1;
        if (hjob.wf == hjob.fr) {
            if (hjob.fq == UINT64_MAX) hjob.fq = hjob.rowq[TP3P_RM(i)];
        } else {
            const double off = (double)(hjob.fr - hjob.wf) * TP3_S_FRAME;
            w->s0 -= off;
            w->s1 -= off;
            j->tab[TP3P_WM(i)].s0 -= off;
            j->tab[TP3P_WM(i)].s1 -= off;
        }
    }
    hjob.bh_prod = bh;
    if (closed && bh != hjob.bh_close) {    /* every one of the nfinal rows is taken over and the digests differ: rows lost, doubled or changed */
        fprintf(TP3G_ERR, "tp3_prod.c:%d TP3_DIGEST_MISMATCH rows taken over differ from the closed job: producer %016llx planner %016llx rows %d\n", __LINE__, (unsigned long long)bh, (unsigned long long)hjob.bh_close, m);
        return TP3P_AB_GEN;
    }
    j->n = m;
    j->s_end = j->rows[TP3P_RM(m - 1)].s1;
    j->seq_last = hjob.rowq[TP3P_RM(m - 1)];
    j->iseq_last = hjob.rowi[TP3P_RM(m - 1)];
    hjob.ncells = r->ncells = m;
    r->row = j->rows[TP3P_RM(m - 1)];
    hjob.taken = closed;
    return 0;                                               /* the new cells go out by the release rule */
}
/* the producer's floor = the lowest row any reader still holds: the generator's (F_gen), the first cell not yet sent, the row the machine is playing - 2
 * (never past an unpublished entry), never above head - 1, never backward; row 0 stays until the HEAD is out. The machine's grid is read from the report without
 * side effects and looked up in the producer's own step list. */
static int open_row_after(const tp3g_ho_job *j, double x);
void tp3g_win_ring(void *win, int tail);
static void win_floor(const run_t *r)  /* the observers of this generator see its rows, counted from r->lo */
{
    const int tail = atomic_load_explicit(&hjob.tail, memory_order_relaxed);
    tp3g_win_ring((void *)r->win, tail > r->lo ? tail - r->lo : 0);
}
static void open_floor(run_t *r)
{
    int f, who = 1, k;
    if (!r->open)
        return;
    win_floor(r);
    if (hjob.cells_out <= 0)
        return;
    if (!r->x4on) {
        hjob.mrow = 0x7fffffff;
    } else {
        _Atomic uint64_t *s = segs->x4.rep.w;
        const uint64_t b1 = atomic_load_explicit(&s[TP3_X4R_BEGIN], memory_order_acquire);
        if (b1 != 0u && !(b1 & 1u)) {
            const uint64_t sid = atomic_load_explicit(&s[TP3_X4R_PLAY_SID], memory_order_relaxed), g = atomic_load_explicit(&s[TP3_X4R_PLAY_G], memory_order_relaxed);
            atomic_thread_fence(memory_order_acquire);
            if (atomic_load_explicit(&s[TP3_X4R_BEGIN], memory_order_relaxed) == b1 && sid == r->sid && hjob.og_g[g % TP3P_OG] == g + 1u) {
                const double x = hjob.og_x[g % TP3P_OG] - (double)(hjob.fr - hjob.og_f[g % TP3P_OG]) * TP3_S_FRAME;
                k = open_row_after(&hjob.j, x - 2.0 * chk_win_w(x)) - 2;        /* a way and a count: rows thinner than the window */
                if (k > hjob.mrow) hjob.mrow = k;
            }
        }
    }
    f = r->lo + r->fgen;
    if (hjob.cells_out < f) { f = hjob.cells_out; who = 2; }
    if (hjob.mrow < f) { f = hjob.mrow; who = 3; }
    if (hjob.j.n - 1 < f) { f = hjob.j.n - 1; who = 4; }
    atomic_store_explicit(&hjob.fholder, who, memory_order_relaxed);
    if (f > atomic_load_explicit(&hjob.tail, memory_order_relaxed))
        atomic_store_explicit(&hjob.tail, f, memory_order_release);
    win_floor(r);
}
int tp3_prod_tail(int *holder)
{
    if (holder) *holder = atomic_load_explicit(&hjob.fholder, memory_order_relaxed);
    return atomic_load_explicit(&hjob.tail, memory_order_acquire);
}
/* A FEED CHANGE OR A RESTART IN AN OPEN JOB. The second generator goes on from the last published state, as in a closed job; after a hold, a pause or feed 0 the job goes on from the rest. Either way the generator
 * gets a copy of the job's rows from two rows before that state on, counted from 0 there: so it is for the generator an open job like every other one, only that it does not start at its row 0; r->lo = the job row that is its row 0. Copied are the rows it may drive on (open_reach: about as many as realtime holds). */
static tp3g_ho_job view_job[2];
static tp3_rp_row view_R[2][TP3G_SEC_ROWS];
static int view_of(const run_t *r)
{
    return r == &gens[1].r;
}
static void view_put(const run_t *r, int from, int to)
{
    tp3g_ho_job *v = &view_job[view_of(r)];
    int i;
    for (i = from; i < to; i++) {
        const unsigned s = TP3P_RM(i), q = TP3P_WM(i - r->lo);
        v->rows[q] = hjob.j.rows[s];
        v->tab[q] = hjob.j.tab[s];
        v->rowF[q] = hjob.j.rowF[s];
        view_R[view_of(r)][q] = hjob.rowR[s];
    }
}
/* HOW FAR THE GENERATOR MAY DRIVE ON, BY WHAT REALTIME HOLDS. Realtime keeps at most TP3_MAX_REGIONS rows, from the one the machine is in on, and takes in one chunk
 * per cycle up to 1.5 ms, two above that (tp3_exec.c: room_blocked, adopt); the checker must have sealed the chunk, and for that its cells must be out. A step is let in only when its stored stop ends
 * inside the rows that are in (tp3_x3.c: tp3_x3_cover_wait); a step that is not in when it is due ends the program (motion data late).
 * So the generator's end is the last row that is in IN_LEAD ms before its next step is due: a planned stop there, like the one at the end of the known path below. Stock has both limits as well: it plans to stop at the
 * end of a queue of limited depth (tp.c, tpRunOptimization), and no segment is shorter than TP_MIN_SEGMENT_CYCLES = 1.02 cycles (tp_types.h).
 * What is in is followed along the published grids (one step = 1 ms), from facts: the grid the machine plays and realtime's clock (its report), the row every grid starts in (own list), the chunks the checker has
 * sealed (its count in the chunk ring). While the machine stands (feed hold, the end of the known path) realtime takes in all the same: then its clock counts.
 * The start waits until the stop of the first block is covered: at the start at least the chunk that stop ends in is in, so the first block may use one chunk and what comes in until IN_LEAD ms before the second. */
#define IN_LEAD 10                      /* ms = steps: realtime keeps 8 steps ready beside the one it plays; a cycle in which it takes in nothing costs a part of it */
static double in_per_ms(double *cyc)    /* chunks realtime takes in per ms, with stock's 2 %; *cyc = one servo cycle in ms, 1 at least */
{
    const uint64_t p = atomic_load_explicit(&segs->x4.rep.w[TP3_X4R_PERIOD], memory_order_relaxed);      /* one word, the same during the whole session */
    *cyc = p > 1000000u ? (double)p * 1e-6 : 1.0; return (p > 1500000u ? 2.0e6 : 1.0e6) / (1.02 * (double)(p ? p : 1000000u));
}
static uint64_t in_room(int row, uint32_t behind)       /* behind = 1: the machine is still in the frame before the job's (tp3_frame.h): no chunk of this frame then. Chunks (counted from the epoch's first) that realtime can have with the machine in this row: all whose last row is one of the TP3_MAX_REGIONS rows from it on */
{
    const tp3g_ho_job *j = &hjob.j;
    const int tail = atomic_load_explicit(&hjob.tail, memory_order_relaxed);
    int e = row + (int)TP3_MAX_REGIONS;
    if (e < tail) e = tail;             /* passed and released long ago: realtime had it */
    const uint64_t q = e < j->n ? hjob.rowq[TP3P_RM(e)] : hjob.rowq[TP3P_RM(j->n - 1)] + 1u; return behind && q > hjob.fq ? hjob.fq : q;
}
static double in_step(const run_t *r, long long g, double n, uint64_t sealed, double per_ms)      /* chunks in when the step of grid g ends */
{
    const uint64_t room = in_room(r->hr[(uint64_t)g % IN_KEEP], fr_behind(r->sid, (uint64_t)g)), top = room < sealed ? room : sealed;
    n += per_ms;
    return n < (double)top ? n : (double)top;
}
static int open_unstarted(const run_t *r);
static int open_rests(const run_t *r)       /* 1 = the first block rests on the end of the rows it may use, before anything of it is out: the machine stands where this publication starts, and realtime takes in all the same */
{
    return r->at_rest && !r->moving && open_unstarted(r);
}
static uint64_t in_rest_room(const run_t *r)        /* the chunks realtime can have while the machine stands there */
{
    double x;
    memcpy(&x, &r->x4seam[0], 8);
    return in_room(open_row_after(&hjob.j, x), 0u);
}
static int in_report(const run_t *r, long long *g, double *ms)    /* 1 = this publication waits for START, runs, or has run dry and stands: the first grid that is not played to its end, and realtime's clock. Read without side effects, as in open_floor */
{
    _Atomic uint64_t *s = segs->x4.rep.w;
    const uint64_t b = atomic_load_explicit(&s[TP3_X4R_BEGIN], memory_order_acquire);
    const uint64_t sid = atomic_load_explicit(&s[TP3_X4R_PLAY_SID], memory_order_relaxed), pg = atomic_load_explicit(&s[TP3_X4R_PLAY_G], memory_order_relaxed);
    const uint64_t st = atomic_load_explicit(&s[TP3_X4R_PLAY_ST], memory_order_relaxed), tick = atomic_load_explicit(&s[TP3_X4R_TICK], memory_order_relaxed);
    const uint64_t p = atomic_load_explicit(&s[TP3_X4R_PERIOD], memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    if (b == 0u || (b & 1u) || atomic_load_explicit(&s[TP3_X4R_BEGIN], memory_order_relaxed) != b) return 0;
    *ms = (double)tick * (double)p * 1e-6;
    if (sid != r->sid && open_rests(r)) {   /* nothing of it is played, the clock counts */
        *g = 0;
        return 1;
    }
    if (sid != r->sid || ((st & 255u) != TP3_X2_ST_ACTIVE && (st & 255u) != TP3_X2_ST_NOSTREAM && (st & 255u) != TP3_X2_ST_WAIT)) return 0;
    *g = (long long)(pg || (st & 255u) == TP3_X2_ST_WAIT ? pg : r->submitted_g + 1u);     /* 0: nothing more to play (tp3mod.c, TP3_X4R_PLAY_G): all that is published is played; while it waits for START, nothing is */
    return 1;
}
static int open_unstarted(const run_t *r)      /* 1 = a start record of an open job and steps behind it are built, and the machine has not started on it */
{
    return r->x4on && !r->refold && r->next > 0 && hjob.cells_out > 0 && atomic_load_explicit(&segs->x4.rep.w[TP3_X4R_STARTED_SID], memory_order_acquire) != r->sid;
}
static int open_early(const run_t *r)   /* 1 = the machine has not started, and open_reach has just counted fewer sealed chunks than realtime can have at the start: the checker still seals what went out with the start record. A block planned
 * now would take those few chunks for the end of the path. The seals need nothing but the chunks and cells that are out, and START needs them too. Reads the count open_reach used, so no block is planned on an older one */
{
    uint64_t out, room;
    if (!open_unstarted(r)) return 0;
    out = hjob.rowq[TP3P_RM(hjob.cells_out - 1)] + (hjob.taken && hjob.cells_out >= hjob.j.n ? 1u : 0u);    /* whole chunks whose cells are out: a chunk seals with the cell behind it */
    room = in_room(r->hr[(r->x4g0 + 1u) % IN_KEEP], 0u);
    if (r->in_s < (out < room ? out : room)) return 1;
    if (!open_rests(r) || r->all) return 0;
    room = in_rest_room(r);         /* at rest on the end of the rows it may use: first all that realtime can have, not a step for every chunk */
    return r->in_n < (double)(r->in_s < room ? r->in_s : room);
}
static int open_reach(run_t *r, long c, double stop_x)       /* rows the generator may drive on from step c on, stop_x = the end of its last stored stop */
{
    const tp3g_ho_job *j = &hjob.j;
    double cyc; const double per_ms = in_per_ms(&cyc);
    const long long next = (long long)r->x4g0 + r->next + 1;            /* the first grid that is not built yet */
    const long long due = (long long)r->x4g0 + c + 1 - IN_LEAD, to = due < next ? due : next;       /* the grid played IN_LEAD ms before step c */
    uint64_t cc, sealed, room;
    double n, ms, still;
    long long g;
    int m = r->drive;
    if (r->next <= 0 && !r->refold) {
        room = in_room(open_row_after(j, stop_x), 0u);
        n = (double)(hjob.rowq[TP3P_RM(open_row_after(j, stop_x))] + 1u) + per_ms * (r->block - IN_LEAD);
        if (n > (double)room) n = (double)room;
    } else {
        cc = atomic_load_explicit(&segc->chunks.cons, memory_order_acquire);
        sealed = cc > hjob.cq0 ? cc - hjob.cq0 : 0u;
        if (!r->in_on) {
            r->in_on = 1;
            r->in_n = (double)(hjob.rowq[TP3P_RM(open_row_after(j, r->stop_x))] + 1u);
            r->in_s = sealed;
        }
        if (r->in_g < next - (long long)IN_KEEP + 1) r->in_g = next - (long long)IN_KEEP + 1;
        if (in_report(r, &g, &ms)) {
            const long long from = r->in_g;
            if (r->in_ms == 0.0) r->in_ms = ms - (g > from ? (double)(g - from) : 0.0);      /* the time up to which the intake is counted */
            for (; r->in_g < g && r->in_g < next; r->in_g++)
                r->in_n = in_step(r, r->in_g, r->in_n, r->in_s, per_ms);
            r->in_ms += (double)(r->in_g - from);
            still = ms - r->in_ms - cyc;
            if (still > 0.0) {          /* the machine stands */
                room = open_rests(r) ? in_rest_room(r) : in_room(r->hr[(uint64_t)(r->in_g < next ? r->in_g : next - 1) % IN_KEEP], fr_behind(r->sid, (uint64_t)(r->in_g < next ? r->in_g : next - 1)));
                if (r->in_s < room) room = r->in_s;
                if (r->in_n < (double)room) r->in_n = fmin(r->in_n + per_ms * still, (double)room);
                r->in_ms += still;
            }
        }
        r->in_s = sealed;
        for (n = r->in_n, g = r->in_g; g < to; g++)
            n = in_step(r, g, n, sealed, per_ms);
        r->rs_n++;
        if (n < (double)in_room(r->hr[(uint64_t)(g - 1) % IN_KEEP], fr_behind(r->sid, (uint64_t)(g - 1)))) r->rs_rate++;
        if (open_row_after(j, stop_x) >= m - 2) r->rs_near++;
    }
    while (m < j->n && (double)(hjob.rowq[TP3P_RM(m)] + 1u) <= n)       /* the row's chunk is one of the first n */
        m++;
    return m;
}
/*  rule K: how many of the known rows of the open job the generator may drive on. The end of these rows is its own end: it plans to stop there, as stock plans to stop at the end of its
 * queue until the next move is known (tp.c, tpRunOptimization: the last segment ends at speed 0). The rows end early enough that every step with its stored stop can be named: open_words asks for the row at
 * x_req = xhi + Tv T + Ta T^2 / 2 + J T^3 / 6, its chunk must be complete and the cell behind it must be able to go out (row e, the same rule as the HEAD's in x4_snapshot).
 * D = the way from the generator's floor to the end of the rows. A stop inside D comes from at most v = min(V, sqrt(2 A D), cbrt(4.5 D^2 J)) with at most a = min(A, cbrt(6 D J^2)).
 * Tv <= 2 (2 + sqrt 5) v < 8.5 v while the speed rises once and falls once (a piece adds at most 2 + sqrt 5 times its change of speed); Ta <= 8 a is measured, not derived. What a pair needs beyond
 * that is caught by OPEN_LATER. V, A, J = the largest of the rows from the floor on, V at the scale of this run. The count never goes back. */
static int open_drive(run_t *r, long c, double stop_x)
{
    const tp3g_ho_job *j = &hjob.j;
    const double T = CHK_P2_T, scale = r->x4on ? r->parent_scale > r->x4s ? r->parent_scale : r->x4s : 1.0; const int had = r->drive;      /* after a lowered feed the old one is still the physical limit */
    double V = 0.0, A = 0.0, J = 0.0, x0, end;
    const int reach = r->x4on ? open_reach(r, c, stop_x) : j->n; int lo = r->lo + r->fgen, e = j->n - 3, hi, i;
    if (hjob.taken) { hjob.elast = j->n - 1; r->all = reach >= j->n; hjob.by_rows = 0; if (r->view) { view_put(r, had, reach); } return r->drive = reach; }
    while (e >= r->drive && hjob.rowq[TP3P_RM(e)] == hjob.rowq[TP3P_RM(e + 1)])
        e--;
    hjob.by_rows = reach > e;           /* 1 = the rows known end the way, 0 = the room of realtime does: that grows with the motion */
    if (e < r->drive) return r->drive;
    hjob.elast = e;                     /* the last row a step may be named with (open_words) */
    for (i = lo; i <= e; i++) {
        const tp3g_row *w = &j->rows[TP3P_RM(i)];
        const double f = j->rowF[TP3P_RM(i)] * scale, v = f < w->V ? f : w->V;
        if (v > V) V = v;
        if (w->A > A) A = w->A;
        if (w->J > J) J = w->J;
    }
    x0 = j->rows[TP3P_RM(lo)].s0;
    end = j->rows[TP3P_RM(e)].s1;
    end -= 2.0 * chk_win_w(end);
    for (lo = r->drive, hi = reach < e + 1 ? reach : e + 1; lo < hi;) {
        const int mid = lo + (hi - lo + 1) / 2;
        const double s1 = j->rows[TP3P_RM(mid - 1)].s1, D = s1 - x0;
        const double v = fmin(V, fmin(sqrt(2.0 * A * D), cbrt(4.5 * D * D * J))), a = fmin(A, cbrt(6.0 * D * J * J));
        if (s1 + (8.5 * v * T + 4.0 * a * T * T + J * T * T * T / 6.0) <= end) lo = mid;
        else hi = mid - 1;
    }
    if (r->view) { view_put(r, had, lo); }
    return r->drive = lo;
}
/* THE GENERATOR WAITS AND THE MACHINE RESTS: on a stored stop of this publication it cannot go on by itself, so the job goes on from the rest, with the path that is there or when it comes (x4_snapshot) */
/* THE WAY OUT OF THE LAST ROWS OF A FRAME. The rows of the next frame wait at the door until the job is there (open_door). It gets there in motion (frame_due); should no head have allowed it, the machine stops at the end of the known
 * rows: then nothing new would ever come, neither rows nor steps. So the job goes on from the rest, as after a path that ran out, and the restart takes it to the next frame (open_rest) */
static int on_from_rest(run_t *r, int door)     /* 1 = the machine rests on a stored stop of this publication: the run ends, the job goes on from there. door: rows of the next frame wait */
{
    uint64_t w[TP3_X4R_END + 1];
    if (!r->x4on || !r->head_published || x4_rep_read(w) || !playing_publication(r, w) || ((w[TP3_X4R_PLAY_ST] >> 8) & 255u) != TP3_X3_ST_REST ||
        w[TP3_X4R_PLAY_SID] != r->sid || !(w[TP3_X4R_FLAGS] & TP3_X4F_REST_STOPPED)) return 0;
    if (door) fprintf(TP3G_ERR, "tp3_prod: the axes stand until the next part of a long path is taken over: the motion goes on from there (step %llu, part %llu)\n", (unsigned long long)r->submitted_g, (unsigned long long)r->sid);
    else fprintf(TP3G_ERR, "tp3_prod: the path ran out at step %llu: the axes stand at the end of the known path, the job goes on from there\n", (unsigned long long)r->submitted_g);
    r->restart_wait = 2;
    r->gen_stop = 1;
    return 1;
}
/* the place up to which the rows go out at a block head (+ OPEN_ROWS): the end of the steps built so far. Before START also what one more block can add (and one step: the last one built is held back): START lets two batches leave at once, so the next block is built in
 * the same moment, and its rows would stand before those steps at the checker while realtime has only TP3_X2_HCAP steps in hand. BOUND: OPEN_ROWS rows, at the two or three heads before START */
static double open_rows_to(const run_t *r, double stop_x)
{
    const tp3g_ho_job *j = &hjob.j;
    const double x = r->next > 0 ? r->sx : stop_x;
    double t, scale, V = 0.0, J = 0.0;
    int i, e;
    if (!open_unstarted(r)) return x;
    t = 1e-3 * (double)(r->block + 1);
    scale = r->parent_scale > r->x4s ? r->parent_scale : r->x4s;
    i = open_row_after(j, x);
    e = i + OPEN_ROWS < j->n ? i + OPEN_ROWS : j->n;
    for (; i < e; i++) {
        const tp3g_row *w = &j->rows[TP3P_RM(i)];
        const double v = fmin(w->V, j->rowF[TP3P_RM(i)] * scale);
        if (v > V) V = v;
        if (w->J > J) J = w->J;
    }
    return x + fmin(V * t, r->sv * t + 0.5 * r->sa * t * t + J * t * t * t / 6.0);
}
/* A PLANNED STOP INSIDE THE JOB. The generator's view ends at the next row that carries the mark: it plans to stop there and lands on that word exactly as at the end of a job. run_section_job then takes the rows
 * behind it and goes on from rest in the same publication. Each row is looked at once. */
static void leg_begin(run_t *r, double x)       /* a run starts at x: the next mark is the first one that lies beyond */
{
    const tp3g_ho_job *j = &hjob.j;
    int i = r->view ? r->lo : 0;
    while (i < j->n && j->rows[TP3P_RM(i)].s1 <= x) i++;
    r->zc = r->x4on ? i : INT_MAX;
    r->leg = r->gclosed = 0;
}
static int leg_cap(run_t *r, int upto)          /* of the rows [0, upto) the generator may drive on, those up to the next planned stop; sets gclosed */
{
    while (!r->leg && r->zc < upto) {
        if (hjob.rowz[TP3P_RM(r->zc)]) r->leg = r->zc + 1;
        r->zc++;
    }
    r->gclosed = r->all || (r->leg && upto >= r->leg);
    return r->leg && upto > r->leg ? r->leg : upto;
}
#define OPEN_BLOCK 24                   /* the steps of one block (in.period): only a whole one leaves the generator */
static long stands;                     /* steps that stood for that, for the summary */
static int open_grow(void *ctx, long c, double stop_x)
{
    run_t *r = ctx;
    tp3g_ho_job *j = &hjob.j;
    int waited = 0, k = 0; if (r == &spare->r) return leg_cap(r, r->drive) - r->lo;     /* a feed change that is still private: the job belongs to the run that publishes */
    for (;;) {
        open_floor(r);                  /* release first, also while waiting here */
        int closed = atomic_load_explicit(&hjob.closed, memory_order_acquire);
        const int all = atomic_load_explicit(&hjob.avail, memory_order_acquire), n0 = j->n, m = hjob.taken ? n0 : open_door(all, &closed);
        if (r->abort_why || r->restart_wait || (r->at_rest && waited && on_from_rest(r, m < all)))
            return leg_cap(r, r->drive) - r->lo;
        if (!hjob.taken && (closed || m > n0)) {     /* take ALL rows that are there, at every window head; no distance */
            const double end = j->rows[TP3P_RM(n0 - 1)].s1;
            const int why = open_apply(r, m, closed);
            if (why) {
                r->abort_why = why;
                r->gen_stop = 1;
                return r->drive - r->lo;
            }
            k = open_drive(r, c + r->cbase, stop_x) - r->lo;
            if (outp[0] && (closed || waited || n0 / 256 != j->n / 256))
            fprintf(TP3G_ERR, "tp3_prod: TP3_GROW row %ld stop_x %.9f end %.9f -> %.9f n %d -> %d closed %d cells %d seq_last %llu waited %d playable_to_grid %ld xe %llu drive %d\n", c, stop_x,
                    end, j->rows[TP3P_RM(j->n - 1)].s1, n0, j->n, closed, hjob.cells_out, (unsigned long long)j->seq_last, waited, r->next, (unsigned long long)r->xe, r->drive);
        } else {
            k = open_drive(r, c + r->cbase, stop_x) - r->lo;
        }
        k = leg_cap(r, k + r->lo) - r->lo;
        if (!r->abort_why && (r->abort_why = open_release(r, open_row_after(j, open_rows_to(r, stop_x)) + OPEN_ROWS)) != 0) { r->gen_stop = 1; return k; }    /* the cells of realtime's window at the next block, + 32 rows for what is passed until then */
        if (open_rests(r) && !open_early(r) && !r->gclosed && !hjob.by_rows && k <= r->at_rest && c % OPEN_BLOCK) {
            r->stand = 1;       /* realtime holds all the rows it can, and they last less than the first block: it is filled up with steps that stand, or it would never go out and realtime never get more rows */
            stands++;
            return k;
        }
        if (!open_early(r) && (r->gclosed || !r->at_rest || k > r->at_rest))     /* wait only at rest on the end of the driven rows, and before START until the checker has sealed what is out */
            return k;
        beat();
        if ((r->abort_why = alive(r)) != 0) {       /* a Stop while it waits here: the reason is kept. Without one the end counts as a failure of the generator, and no later program would start */
            r->gen_stop = 1;
            return k;
        }
        pump_ck(); if (r->at_rest && !hjob.taken) r->dry_g = r->submitted_g;
        /* The generator stands at the end of what realtime can hold and waits for the machine, until IN_LEAD ms before its next step is due. What is finished must not wait with it in a group that is not full: up to seven steps, and
         * the first of them would be due before the wait ends. They go out as soon as nothing is queued in front of them. Not where the known path ends (by_rows): there the job goes on from the rest of the machine */
        if (r->at_rest && !hjob.by_rows && !r->q_count && r->buffered && r->head_published && !open_unstarted(r)) {
            r->batch[r->buffered - 1u].flags |= TP3P_F_REST;
            r->abort_why = publish_batch(r);
            if (r->abort_why) r->gen_stop = 1;
            continue;
        }
        waited++;
        dry_say(r->at_rest && !hjob.taken && hjob.by_rows && !open_early(r) && open_unstarted(r) ? j->n : 0);
        nap_ns(TP3P_NAP_NS);
    }
}

/* in place of x4_snapshot: the parent's publication identity (no new sid, record, pin or claim), its published row count and hash, the
 * newest latch's scale, and the parent's last published row end (rf.x) as the generator's start state. Rows are numbered S + 1 + k. */
static int refold_copy(run_t *r, const run_t *o)
{
    if (!o->x4on || o->xe != r->xe || o->x4id[1] != r->sid || o->cfg != r->cfg || o->epoch != r->epoch) return X4_AT(r);  /* r->sid: still the job's */
    r->sid = o->sid;
    r->x4w4 = o->x4w4;
    memcpy(r->x4id, o->x4id, sizeof r->x4id);
    memcpy(r->x4rec, o->x4rec, sizeof r->x4rec);
    r->x4g0 = rf.S;
    memcpy(r->x4seam, rf.x, sizeof r->x4seam);
    memcpy(r->composed_end, rf.x, sizeof r->composed_end);
    r->x4s = rf.scale;
    r->x4vlim = rf.vcap;
    r->applied_latch = rf.latch;
    r->parent_scale = rf.head_scale;    /* the cap every published row was certified under */
    r->parent_vlim = rf.head_vlim;
    r->bridge_row = rf.bridge_row;
    r->bank = o->bank;
    r->head_published = 1;
    r->published = o->published;
    r->pub_base = o->published;
    r->submitted_g = rf.S;
    r->pending_grid = o->pending_grid;
    r->op_seen = o->op_seen;
    r->late_cnt0 = o->late_cnt0;
    r->hash = o->buffered && o->committed ? o->hash_pub : o->hash;
    r->entries = o->buffered && o->committed ? o->ent_pub : o->entries;
    r->refold = 1; r->comp_fr = r->open ? hjob.fr & 63u : 0u;
    r->x4on = 1; if (r->open) {         /* the open job goes on: what is out, what realtime has taken in, how far the rows are driven on */
        r->later = o->later; r->block = o->block; memcpy(r->se, o->se, sizeof r->se); r->old_to = r->stop_x = o->se[rf.S % IN_KEEP];
        r->in_on = o->in_on; r->in_g = o->in_g; r->in_n = o->in_n; r->in_s = o->in_s; r->in_ms = o->in_ms; memcpy(r->hr, o->hr, sizeof r->hr);
        r->drive = open_row_after(&hjob.j, r->stop_x - chk_win_w(r->stop_x)) + 1;       /* not the old run's: it is about 70 steps further on, and a raised feed gets there before realtime has those rows */
    }
    return 0;
}
static void run_section_job(generation *gen, const tp3g_ho_job *j, const unsigned char (*cells)[TP3G_CELL_BYTES], int ncells, uint64_t chunk_prod, int publish, int moving, int recover, uint64_t incumbent_sid, FILE *fs,
                            FILE *fb, tp3p_res *res)
{
    tp3g_secin in;
    tp3g_sink sink;
    run_t *r = &gen->r;
    tp3g_winres *wres = gen->wres;
    int rc;
    run_reset(r);
    memset(res, 0, sizeof(*res));
    const int grows = publish && j == &hjob.j && hjob.open && (refold_src ? refold_src->open : !moving), later = refold_src || recover;   /* this run's table grows with its job; a feed change and a restart go on with it (later) */
    if (j == &hjob.j) {     /* FIRST, before any row or cell is read: a run that does not grow needs the whole job; a growing run starts with no row released */
        const int short_job = grows ? !later && atomic_load_explicit(&hjob.tail, memory_order_relaxed) != 0 : !job_whole();
        if (short_job) {
            fprintf(TP3G_ERR, "tp3_prod.c:%d TP3_W8 run on an open job refused: grows %d moving %d recover %d refold %d closed %d rows %d nfinal %d tail %d head %d holder %d\n", __LINE__, grows, moving, recover, refold_src != 0,
                    atomic_load_explicit(&hjob.closed, memory_order_acquire), j->n, atomic_load_explicit(&hjob.closed, memory_order_acquire) ? hjob.nfinal : -1, atomic_load_explicit(&hjob.tail, memory_order_relaxed), atomic_load_explicit(&hjob.avail, memory_order_relaxed),
                    atomic_load_explicit(&hjob.fholder, memory_order_relaxed));
            res->abort_why = TP3P_AB_OPEN_RESTART;
            if (!moving) tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, 0u, 0u);
            return;
        }
        if (hjob.open && !refold_src) {    /* the floor's inputs start from nothing at every start of a run; a feed change goes on with them */
            if (!recover) hjob.mrow = hjob.elast = 0;        /* a restart: the machine stands where it stands, only the grids count from 1 again */
            memset(hjob.og_g, 0, sizeof hjob.og_g);
        }
    }
    if (j->n < 1 || (j->n > TP3G_CELLS_CAP && !(grows && later)) || ncells != j->n || !cells) {
        res->abort_why = TP3P_AB_CAP;   /* not a validated job (tp3_prod_post_job / tp3_prod_run_rows never pass one): nothing runs */
        if (!moving) tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, 0u, 0u);
        return;
    }
    {   /* fail-closed section-local span guard, before x1f_xend_reset / x4_snapshot / refold_copy and before any publication */
        int gi;
        for (gi = grows && later ? ncells : 0; gi < ncells; gi++) {       /* the rows of an open job were checked when they were taken over (open_apply) */
            double ga, gb;
            memcpy(&ga, cells[gi] + 16 + 2 * 8, 8);
            memcpy(&gb, cells[gi] + 16 + 3 * 8, 8);
            if (!tp3_s_span_ok(ga, gb)) {
                fprintf(TP3G_ERR, "tp3_prod: section admission REFUSED (|s| < 35149.0 mm required, finite and ordered): job seq0 %llu cell %d local s0 %.17g s1 %.17g bound 35149.0\n",
                        (unsigned long long)j->seq_first, gi, ga, gb);
                res->abort_why = TP3P_AB_CAP;
                if (!moving) tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, 0u, 0u);
                return;
            }
        }
    }
    r->publish = publish;
    r->fs = fs;
    r->fb = fb;
    r->incumbent_sid = incumbent_sid;
    r->moving = moving;
    r->recover = recover;
    r->open = grows; r->view = grows && later;
    r->epoch = j->epoch;
    r->cfg = j->cfg_id;
    r->row = j->rows[TP3P_RM(j->n - 1)];
    r->cells = cells;
    r->ncells = ncells;
    r->win = gen->win;
    r->win_seen = -1;
    if (publish) {
        r->chunk_prod = chunk_prod;
        {   /* xe is taken only from a closed flux window (and kept with it for alive) */
            const int fw = run_flux_take(r);
            if (fw) {
                res->abort_why = fw;
                if (!moving) tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, 0u, 0u);
                return;
            }
        }
        r->sid = j->sid;
        if (run_want_set && r->xe != run_want_xe) {      /* never a fresh xe other than the exact accepted ack */
            res->abort_why = TP3P_AB_EPOCH;
            if (!moving) tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, r->xe, run_want_xe);
            return;
        }
        if (j->epoch >= TP3G_HO_EPOCH_CAP || j->k > TP3G_HO_K_MAX || j->sid != tp3_job_encode((uint32_t)j->epoch, j->k)) {
            res->abort_why = TP3P_AB_CAP;       /* tp3_prod_post_job refused these already (TP3P_JR_SID): kept as the run's own guard */
            return;
        }
        if (alive(r)) {
            res->abort_why = TP3P_AB_EPOCH;
            if (!moving) tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, 0u, 0u);
            return;
        }
        if (!moving && !incumbent_sid) x1f_xend_reset(&segc->steps, &xcy);
        {
            int xw = refold_src ? refold_copy(r, refold_src) : x4_snapshot(r, j);         /* v15: the job-start X4 snapshot, before the generator runs (nothing is published without it) */
            if (xw) {
                res->abort_why = xw;
                if (!moving)
                    tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, 0u, 0u);
                return;
            }
        }
        if (!moving) {                  /* the pre-generation wait in x4_snapshot is not in batch 1 gen_ms */
            r->bt_start = now_clk(CLOCK_MONOTONIC);
            r->bt_cand0 = bt_cand_total;
        }
        if (srt) r->late_cnt0 = x3_cnt_raw(TP3_X3_C_FOLLOWS_LATE);    /* live run start */
    } else {
        r->sid = 1u;                    /* -n and the file twin: sid 1, so their hashes compare (as run_section) */
    }
    if (product_role == TP3_ROLE_D2) r->gen_start_ns = now_clk(CLOCK_MONOTONIC);
    if (!moving) tp3_prod_event(TP3P_EV_GEN_START, r->xe, r->epoch, r->sid);
    const tp3g_ho_job *gj = j;          /* the job as the generator sees it */
    double start = 0.0;                 /* where the machine stands at a restart */
    int go_on = r->refold;              /* it starts from a state of this publication, not from a start record */
next_frame:
    if (r->view) {                      /* a feed change, a restart or the next frame in an open job: view_job */
        tp3g_ho_job *v = &view_job[view_of(r)];
        const int tail = atomic_load_explicit(&hjob.tail, memory_order_relaxed);
        double x;
        memcpy(&x, &r->x4seam[0], 8);
        r->lo = open_row_after(j, x) - 2;
        if (r->lo < tail) r->lo = tail;
        if (!go_on) { start = r->stop_x = x; r->drive = open_row_after(j, x) + 1; }
        leg_begin(r, x);
        view_put(r, r->lo, r->drive);
        v->n = leg_cap(r, go_on ? open_drive(r, r->cbase, r->stop_x) : r->drive) - r->lo;
        if (r->leg_go) {            /* behind a planned stop inside the job: the generator needs a row beyond the place where it stands */
            r->at_rest = r->leg_go - r->lo;
            v->n = open_grow(r, 0, r->stop_x);
            r->at_rest = 0; r->leg_go = 0;
            if (!r->abort_why && !r->restart_wait) r->abort_why = alive(r);
            if (r->restart_wait || r->abort_why) {
                q_flush(r);
                if (!moving && !adopted_sid) atomic_store_explicit(&segc->steps.x4_abandon, r->sid, memory_order_release);      /* after a Stop as well: cancel_release waits until the checker has retired this publication */
                if (!r->restart_wait) { res->abort_why = r->abort_why; if (!moving) tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, 0u, 0u); }
                return;
            }
        }
        v->origin = 0.0;
        gj = v;
    }
    RR_LO(r->lo); if (tp3g_ho_secin(gj, &in) != TP3G_HO_OK || (in.rowR = (j == &hjob.j && hjob.rowR_on) ? gj == j ? hjob.rowR : view_R[view_of(r)] : NULL, 0)) {     /* the private bound beside the job, when the job is the producer's own copy */
        if (!moving && r->x4on) atomic_store_explicit(&segc->steps.x4_abandon, r->sid, memory_order_release);
        res->abort_why = TP3P_AB_CAP;
        if (!moving) tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, 0u, 0u);
        return;
    }
    in.ax = NULL;
    in.period = stop_steps();
    work_ax[view_of(r)] = 0;
    if (publish && run_axes(r) && ax_drives(r)) {        /* limits axis by axis: a stop of its own behind every step */
        in.ax = tp3g_axis_of(view_of(r));
        in.period = 1;
        in.composed = in.smooth = 0;
        work_ax[view_of(r)] = 1;
        tp3g_axis_stops(stop_steps());
        tp3g_axis_calm(calm_motion());
        tp3g_axis_begin(in.ax, &ax_lim, ax_row, r, tp3g_axis_words(tp3g_p17_period_ns));
        if (!moving) work_cpu = 0;
    }
    if (r->open) {                      /* the table of this run grows with the planner */
        in.grow = open_grow;            /* with limits axis by axis the generator has blocks of one step; how far the rows are asked for ahead stays */
        in.growctx = r; in.growclosed = &r->gclosed; r->block = OPEN_BLOCK; if (!go_on) { r->in_g = (long long)r->x4g0 + 1; }
        if (!r->view) leg_begin(r, j->origin);
        in.wingrow = tp3g_win_grow;
        if (!go_on) { r->at_rest = r->view ? r->drive - r->lo : 1; in.n = open_grow(r, 0, r->view ? start : in.x0); r->at_rest = 0; }    /* the first rows to drive on: one beyond the row where it stands, or the whole closed job */
        if (!go_on && in.n < 2 && !r->gclosed) {
            if (r->x4on && !adopted_sid) atomic_store_explicit(&segc->steps.x4_abandon, r->sid, memory_order_release);
            if (!r->restart_wait) {             /* else superseded while it waited: the same way out as after the generator's call below */
                const int gone = alive(r); res->abort_why = r->abort_why ? r->abort_why : gone ? gone : TP3P_AB_EPOCH;     /* quit stays quit */
                tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, 0u, 0u);
            }
            return;
        }
        in.growfull = r->gclosed;
        in.src_ring = 1; in.floor_out = &r->fgen; in.at_rest = &r->at_rest; in.stand = &r->stand;
    }
    if (r->x4on) {                      /* v15: the exact latched scale, ONCE, into the one fold (tp3g_feed_fold: V := min(V, RD(F x s))), never a second
                                         * scaling and never an RT recompute; the latch's vLimit as the row ceiling's upper bound (0 = none). A, J, the margin 1e-7 and the rows unchanged */
        in.ovr = r->x4s;
        in.vcap = r->x4vlim;
        if (r->x4rec[TP3_X1_PR_PARENT] || go_on) {
            in.opportunity = moving ? private_poll : NULL;
            in.moving_suffix = 1;
            in.bridge_row = r->bridge_row ? r->bridge_row - r->lo : 0;
            in.parent_scale = r->parent_scale;
            in.parent_vlim = r->parent_vlim;
            in.old_to = r->old_to;
            memcpy(&in.x0, &r->x4seam[0], 8);
            memcpy(&in.v0, &r->x4seam[1], 8);
            memcpy(&in.a0, &r->x4seam[2], 8);
        }
    }
    sink.ctx = r;
    sink.stream = sk_stream;
    sink.branch = sk_branch;
    sink.ck = sk_ck;
    sink.ceil = sk_ceil;
    if (!moving && publish) {           /* the parent's own generator call, on the driver stack */
        r->pump_last_ns = now_clk(CLOCK_MONOTONIC);
        tp3g_s7_pump = s7_pump_hook; tp3g_s7_ck = pump_ck; in.opportunity = pump_opportunity;
    }
    tp3g_rest_sid = r->sid; rc = tp3g_run_windowed_wait(&in, gj->tab, in.n, gen->ws, &gen->capture, gen->gate, CAP_PC, gen->win, &sink, wres,
                                &r->gen_stop);   /* an aborted or superseded run stops at its next window head */
    if (r->x4on && r->restart_wait) rc = 1;      /* the superseded outcome as before, also when the latch came after the last sink call */
    if (rc == 1 && r->fr_due && !r->abort_why && !r->restart_wait && !adopted_sid) {     /* tp3_frame.h: it ended at a block head for the next frame. All steps up to here are built; it goes on from the same state, seen from the new zero point */
        const unsigned b = PR_B(r->nbr - 1);
        job_next_frame(r, r->sid, r->x4g0 + (uint64_t)r->nstep);
        r->cbase = r->nstep;
        r->bx[b] -= TP3_S_FRAME;
        r->sx = r->bx[b];
        memcpy(&r->x4seam[0], &r->bx[b], 8);
        memcpy(&r->x4seam[1], &r->bv[b], 8);
        memcpy(&r->x4seam[2], &r->ba[b], 8);
        /* after a lowered feed the limits of before stay the ceiling, as at a feed change (refold_route), where the row it goes on in still has them */
        const int on = open_row_after(j, r->bx[b]);
        r->bridge_row = r->parent_scale > 0.0 && (r->parent_scale > r->x4s || (r->x4vlim > 0.0 && (r->parent_vlim == 0.0 || r->x4vlim < r->parent_vlim))) && j->rows[TP3P_RM(on)].s0 < r->old_to ? on + 1 : 0;
        r->fr_due = r->gen_stop = r->fgen = 0;
        r->view = go_on = 1;
        goto next_frame;
    }
    if (in.ax) {
        tp3g_axis_counts k;
        tp3g_axis_counters(in.ax, &k);
        fprintf(TP3G_ERR, "tp3_prod: AXIS_SUM sid %llu pairs %ld steps %ld held %ld shorter %ld refused %ld none %ld; simple %ld brake %ld along %ld less %ld land %ld; tries %ld solves %ld judged %ld refused by the judge %ld\n",
                (unsigned long long)r->sid, k.found, k.steps, k.held, k.shorter, k.refused, k.none, k.simple, k.brake, k.along, k.less, k.land, k.tries, k.solves, k.judged, k.judge_refused);
    }
    if (r->open && r != &spare->r) fprintf(TP3G_ERR, "tp3_prod: REACH_SUM sid %llu blocks %ld stops_near_the_end %ld intake_slower %ld rows %d driven %d stands %ld\n", (unsigned long long)r->sid, r->rs_n, r->rs_near, r->rs_rate, j->n, r->drive, stands);
    if (!moving) { tp3g_s7_pump = NULL; tp3g_s7_ck = NULL; }
    if (r->leg && r->drive >= r->leg && !(r->all && r->leg >= j->n) && rc == 0 && !r->abort_why && !r->restart_wait && wres->code == 0 && wres->completed && !wres->stopped &&
        wres->rows > 0 && wres->rows + r->cbase == r->nstep && r->nbr > 0 && r->bkey[PR_B(r->nbr - 1)] == r->nstep) {   /* landed on a planned stop inside the job */
        const double at = j->rows[TP3P_RM(r->leg - 1)].s1, zero = 0.0;
        r->leg_at = at;
        r->abort_why = try_emit(r, 2, 0);       /* every step of this leg, without LAND */
        if (!r->abort_why && r->next == r->nstep && !r->restart_wait) {
            const unsigned b = PR_B(r->nbr - 1);
            if (memcmp(&r->sx, &at, 8) || memcmp(&r->sv, &zero, 8) || memcmp(&r->sa, &zero, 8) || memcmp(&r->bx[b], &at, 8) || memcmp(&r->bv[b], &zero, 8) || memcmp(&r->ba[b], &zero, 8)) {
                fprintf(TP3G_ERR, "tp3_prod.c:%d planned stop not exact: word %.17g x %.17g v %.17g a %.17g row %d\n", __LINE__, at, r->sx, r->sv, r->sa, r->leg - 1);
                r->abort_why = TP3P_AB_GEN;
            } else if (r->buffered && (r->moving || r->head_published)) {     /* also of a feed change: it is handed over here, and what comes behind the stop may have to wait for its rows */
                r->batch[r->buffered - 1u].flags |= TP3P_F_REST;
                r->abort_why = publish_batch(r);
            }
            if (!r->abort_why && !r->restart_wait) {
                memcpy(&r->x4seam[0], &at, 8);
                memcpy(&r->x4seam[1], &zero, 8);
                memcpy(&r->x4seam[2], &zero, 8);
                r->cbase = r->nstep;
                r->stop_x = at;
                r->leg_go = r->leg;
                r->bridge_row = r->gen_stop = r->fgen = r->stand = 0;
                r->view = go_on = 1;
                goto next_frame;
            }
        } else if (!r->abort_why && !r->restart_wait) {
            r->abort_why = TP3P_AB_GEN;
        }
    }
    if (run_axes(r))
        ax_say(r, tp3g_axis_of(view_of(r)));
    if (rc == 1 && r->restart_wait) {
        q_flush(r);
        if (!moving && !adopted_sid)
            atomic_store_explicit(&segc->steps.x4_abandon, r->sid, memory_order_release);
        return;
    }
    if (!moving) tp3_prod_event(TP3P_EV_GEN_END, (uint64_t)(unsigned)wres->code, (uint64_t)wres->rows, (uint64_t)(unsigned)wres->reason);
    res->gen_code = wres->code;
    res->gen_reason = wres->reason;
    wres->rows += r->cbase; res->rows = wres->rows;
    res->windows = wres->windows;
    if (!r->abort_why) {
        if (rc != 0 || wres->rows != r->nstep || (wres->rows > 0 && (r->nbr < 1 || r->bkey[PR_B(r->nbr - 1)] != wres->rows))) {
            r->abort_why = TP3P_AB_GEN;
        } else {
            int land_ok = wres->code == 0 && wres->completed && !wres->stopped && wres->rows > 0;
            /* 2: an open LAND needs the close to have been TAKEN by the generator (so its exact end scan ran) with every certified row applied, never a promotion here; else no LAND */
            if (land_ok && r->open && !r->all) land_ok = 0;
            r->abort_why = try_emit(r, 1, land_ok);
            if (!r->abort_why && r->q_count && !r->restart_wait) {      /* no queued row outlives its run */
                r->q_end = 1;
                r->abort_why = publish_batch(r);
                r->q_end = 0;
            }
            if (!r->abort_why && !land_ok) {
                r->abort_why = TP3P_AB_GEN; /* the generator stopped: its released prefix is published (proved stops), without LAND */
            }
        }
    }
    q_flush(r);                         /* empty here unless the run failed or was superseded */
    if (!(r->refold && r == &spare->r))     /* a discarded re-fold leaves the shared bank alone */
    commit_rows(r);                     /* the unqueued remainder counts in entries / hash, as before */
    res->abort_why = r->abort_why;
    res->entries = r->entries;
    res->land = r->land;
    res->hash = r->hash;
    res->stream_hash = r->shash;
    if (!moving && adopted_sid) return;
    if (!moving && r->x4on && !res->abort_why && (r->land || r->zero_end)) {
        res->abort_why = wait_terminal_land(r);
        if (adopted_sid) return;
    }
    if (!moving && r->x4on && (res->abort_why || r->restart_wait || !r->head_published))
        atomic_store_explicit(&segc->steps.x4_abandon, r->sid, memory_order_release);
    if (r->restart_wait) return; /* checked incumbent, no section completion */
    if (res->abort_why) {
        if (!moving)
            tp3_prod_event(TP3P_EV_ABORT, (uint64_t)res->abort_why, (uint64_t)r->entries, (uint64_t)wres->rows);
    } else {
        if (!moving) tp3_prod_event(TP3P_EV_END, (uint64_t)r->entries, (uint64_t)wres->windows, (uint64_t)r->land);
    }
}

/* ---- RT log drain (what s0pub's drain wrote), second thread, no heartbeat ---- */
/* A tentative generator owns no publication cursor. The only possible
 * switch back into this stack is made by the driver context. */
static void generate_private(void)
{
    generation *g = cur;
    memset(&g->outcome, 0, sizeof g->outcome); memset(&tp3g_rw, 0, sizeof tp3g_rw);          /* claim_log reads this claim's codes only; no window of an earlier run */
    g->wres->r.st.dead_why[0] = 0;                      /* read this claim's refusal only */
    run_section_job(g, &hjob.j, (const unsigned char (*)[TP3G_CELL_BYTES])hjob.cells,
                    hjob.ncells, hjob.chunk_prod, 1, 1, refold_src->recover, refold_src->incumbent_sid, NULL, NULL, &g->outcome);
    g->state = PRIVATE_DONE;
}

/* Bind the last transferred row. The next encoded batch still belongs
 * to the incumbent until it reserves and releases its own C slots. */
static int submitted_frontier(const run_t *old)
{
    if (!old->head_published || old->reserved || old->bank >= 4) return 0;
    const incumbent_row *last = &fifo_bank[old->bank].rows[old->submitted_g % FIFO_ROWS];
    return last->xe == old->xe && last->sid == old->sid && last->w4 == old->x4w4 &&
        last->entry.g == old->submitted_g && last->cserial &&
        !memcmp(last->entry.id, old->x4id, sizeof old->x4id);
}

/* Called on the driver. Only the first batch travels on the cut. A promotion
 * only records it: the superseded run first leaves through its own returns, then
 * job_slot swaps the roles and drive_parent refills. A cancelled candidate is
 * resumed once so it unwinds through uc_link. */
static void finish_private(int promoted)
{
    if (promoted) {
        adopted_sid = spare->r.sid;
        spare->state = PRIVATE_ADOPTED;
        q_flush(&parent->r);            /* queued old-stream rows are dropped, never published */
        chain_remember(&parent->r);
        held_served("served", spare->r.xe, spare->r.x4w4 >> 16,
                    join.report[TP3_X4R_TICK] +
                        div_up(join.g * 1000000u - join.report[TP3_X4R_T_NS], join.report[TP3_X4R_PERIOD]),
                    join.g);
        takeover_watch(spare->r.xe, spare->r.x4w4 >> 16, join.g, spare->r.sid);
        hold_open(join.history[TP3_X4H_COUNT] + 1u);
        return;
    }
    hold_open(join.seen > join.history[TP3_X4H_COUNT] ? join.history[TP3_X4H_COUNT] :
              join.history[TP3_X4H_COUNT] + 1u);
    claim_log("discarded");
    spare->state = PRIVATE_CANCEL;
    if (resume(spare) || spare->state != PRIVATE_DONE) {
        spare->outcome.abort_why = TP3P_AB_GEN;
        spare->state = PRIVATE_FAILED;
        return;
    }
    spare->state = PRIVATE_IDLE;
}

/* the promoted run is now the parent. Resume it until its generator
 * returns, publishing its refill batches here, at top level, so the spare slot
 * can host the next candidate meanwhile. A newer promotion sets abort_why through
 * publish_ordinary, and the next resume unwinds this one. */
static void drive_parent(void)
{
    generation *g = parent;
    g->r.bt_start = now_clk(CLOCK_MONOTONIC);   /* the adopted run's first refill starts here, after wait_receipts added its time to bt_cand_total */
    g->r.bt_cand0 = bt_cand_total;
    g->r.pump_last_ns = now_clk(CLOCK_MONOTONIC);
    tp3g_s7_pump = s7_pump_hook; tp3g_s7_ck = pump_ck;   /* set here, after the superseded run has returned and cleared it */
    for (;;) {
        g->state = PRIVATE_ADOPTED;
        if (resume(g) || (g->state != PRIVATE_DONE && g->state != PRIVATE_REFILL && g->state != PRIVATE_PUMP)) {
            tp3g_s7_pump = NULL; tp3g_s7_ck = NULL;
            q_flush(&g->r);
            g->outcome.abort_why = TP3P_AB_GEN;
            g->state = PRIVATE_FAILED;
            return;
        }
        if (g->state == PRIVATE_DONE) break;
        if (g->state == PRIVATE_PUMP) {
            q_pump(&g->r);
            continue;
        }
        const unsigned before = g->r.published;
        g->r.abort_why = publish_queued(&g->r);
        work_cpu = now_clk(CLOCK_THREAD_CPUTIME_ID);
        if (!g->r.abort_why && !g->r.buffered && g->r.published > before) g->r.refilled = 1;
    }
    tp3g_s7_pump = NULL; tp3g_s7_ck = NULL;
    g->state = PRIVATE_IDLE;
}

/* ----  (P): a newer value acts on the rows of the playing section that are not published yet, at every servo period: the spare generator runs from
 * the end state of the last published row S and its rows are appended as S + 1, S + 2, ... under the parent's sid, W4, record and job. No HEAD, no
 * Q_PIN, no cut, nothing published is withdrawn; a refused or late attempt leaves the parent's own batch to go out. One line per attempt ---- */
static void refold_say(const char *what, int line, const run_t *r, const uint64_t *w, double v, double cap, long long gen_us, long long slack_us)
{
    const uint64_t P = w[TP3_X4R_PERIOD], latch = w[TP3_X4R_LATCH], S = r->submitted_g;
    double net, applied;
    const int ran = !strcmp(what, "adopt") || !strcmp(what, "discard");  /* only an attempt has spare results */
    const long long since = w[TP3_X4R_TICK] >= w[TP3_X4R_LATCH_TICK] ? (long long)(w[TP3_X4R_TICK] - w[TP3_X4R_LATCH_TICK]) : 0;
    memcpy(&net, &w[TP3_X4R_NET], 8);
    applied = r->x4s;
    if (strcmp(what, "adopt")) {
        if (refold_said.sid == r->sid && refold_said.latch == latch && refold_said.line == line) return;
        refold_said.sid = r->sid;
        refold_said.latch = latch;
        refold_said.line = line;
    }
    /* latch_to_row_us: stream time of the first new row's start minus the stream time at which RT latched the value */
    qlog_printf("tp3_prod: TP3_REFOLD %s site tp3_prod.c:%d try %llu sid %llu latch %llu latch_tick %llu S %llu scale %.6f applied %.6f v %.6f cap "
                "%.6f bridge %d gen_us %lld cpu_us %lld slack_us %lld latch_to_row_us %lld period %llu abort %d gen_code %d gen_why \"%s\"\n",
            what, line, refold_try, (unsigned long long)r->sid, (unsigned long long)latch, (unsigned long long)w[TP3_X4R_LATCH_TICK],
            (unsigned long long)S, net, applied, v, cap, rf.bridge_row, gen_us, ran ? rf.cpu_us : 0, slack_us,
            (long long)(S * 1000000u) / 1000 - ((long long)w[TP3_X4R_T_NS] - since * (long long)P) / 1000,
            (unsigned long long)P, ran ? spare->outcome.abort_why : 0, ran ? spare->outcome.gen_code : 0, ran ? spare->wres->r.st.dead_why : "");
}

static int refold_world(const run_t *r, const uint64_t *w)
{
    return (w[TP3_X4R_FLAGS] & TP3_X4F_VALID) && (w[TP3_X4R_FLAGS] & TP3_X4F_PLAY_TIME) &&
        !(w[TP3_X4R_FLAGS] & (TP3_X4F_HOLD | TP3_X4F_INHIBIT | TP3_X4F_PAUSE | TP3_X4F_ABORT | TP3_X4F_REFUSAL_ABORT)) &&
        w[TP3_X4R_XE] == r->xe && w[TP3_X4R_CFG] == r->cfg && w[TP3_X4R_TAIL_SID] == r->sid && !w[TP3_X4R_PENDING_SID] &&
        w[TP3_X4R_PLAY_ST] == (TP3_X2_ST_ACTIVE | TP3_X3_ST_PLAY << 8 | 1u << 16) &&
        atomic_load_explicit(&job_state, memory_order_relaxed) == 2;
}

/* publish the spare's first batch behind row S, then hand the publication to it. 0 = adopted, else the refusing line */
static int refold_adopt(run_t *r)
{
    run_t *n = &spare->r;
    static incumbent_row kept[TP3_X4_BATCH];    /* the bank slots the batch is committed into */
    uint64_t w[TP3_X4R_END + 1], held_tick = 0;
    unsigned i;
    if (alive(r) || gen_failed() || adopted_sid) return __LINE__;
    if (n->abort_why || n->restart_wait || !n->buffered || n->reserved || spare->outcome.gen_code) return __LINE__;
    if (r->submitted_g != rf.S || !submitted_frontier(r) || n->buffered > TP3_X4_BATCH) return __LINE__;
    for (;;) {
        int ready;
        beat();
        if (alive(r)) return __LINE__;
        if (now_clk(CLOCK_MONOTONIC) >= join.deadline_ns) return __LINE__;
        if (!x4_rep_read(w)) {
            if (!refold_world(r, w) || w[TP3_X4R_T_NS] + w[TP3_X4R_PERIOD] >= rf.S * 1000000u) return __LINE__;
            ready = reserve_batch(n, &held_tick);
            if (ready == 1) break;
            if (ready) return __LINE__;
        }
        nap_ns(TP3P_NAP_NS);
    }
    for (i = 0; i < n->buffered; i++) kept[i] = fifo_bank[n->bank].rows[n->batch[i].g % FIFO_ROWS];
    commit_rows(n);
    n->published = 0;           /* counts this batch alone; publish_batch requires all of it */
    for (i = 0; i < n->buffered; i++) {
        int why;
        why = put_wait_entry(n, n->batch[i].rec, n->batch[i].g, n->batch[i].flags, 0, n->batch[i].id, NULL);
        if (why) {
            n->reserved = 0;    /* only the never-written remainder is cancelled */
            if (!i) {           /* nothing of n crossed: not adopted, the bank is the incumbent's again; it meets the world change itself */
                for (i = 0; i < n->buffered; i++) fifo_bank[n->bank].rows[n->batch[i].g % FIFO_ROWS] = kept[i];
                return __LINE__;
            }
            n->abort_why = why; /* rows S + 1 .. S + i are out: adopt, and publish_batch returns why before another row */
            break;
        }
    }
    n->refilled = 1;
    put_off_at = 0;
    took_at = rf.t0;            /* when this value was the newest one */
    refold_cut = 1;
    adopted_sid = n->sid;
    spare->state = PRIVATE_ADOPTED;
    q_flush(r);                 /* the parent's queued rows are dropped, never published */
    held_served("refold", n->xe, rf.latch, join.report[TP3_X4R_TICK], rf.S + 1u);
    return 0;
}

/* a function of its own: getcontext may come back twice, so it stands beside no variables */
static int __attribute__((noinline)) stack_ready(generation *g)
{
    if (getcontext(&g->continuation)) return 1;
    g->continuation.uc_stack.ss_sp = g->stack;
    g->continuation.uc_stack.ss_size = GEN_STACK_BYTES;
    g->continuation.uc_stack.ss_flags = 0;
    g->continuation.uc_link = &driver;
    makecontext(&g->continuation, generate_private, 0);
    return 0;
}

/* 1 = this latch belongs to the re-fold (every period; feed 0 = the RT hold, nothing to plan); 0 = not the product role (the existing path) */
static int refold_route(run_t *r, const uint64_t *w)
{
    const tp3g_ho_job *j = &hjob.j;
    const uint64_t latch = w[TP3_X4R_LATCH], S = r->submitted_g;
    uint64_t he[8];
    double scale, vl, head, head_vl, vcap;
    if (product_role != TP3_ROLE_D2) return 0;
    if (!(w[TP3_X4R_FLAGS] & TP3_X4F_VALID) || w[TP3_X4R_XE] != r->xe || x4_hist_get(latch, he)) return 1;
    memcpy(&scale, &he[TP3_X4H_NET], 8);
    memcpy(&vl, &he[TP3_X4H_VLIM], 8);
    if (scale == 0.0) return 1;
    if (latch <= r->applied_latch || r->x4s == 0.0) {
        put_off_at = 0;         /* no newer value waits */
        return 1;
    }
    memcpy(&head, &r->x4rec[TP3_X1_PR_NET], 8);
    memcpy(&head_vl, &r->x4rec[TP3_X1_PR_VLIM], 8);
    if (r->parent_scale > head) head = r->parent_scale;          /* the highest value this publication has used so far */
    if (r->x4s > head) head = r->x4s;
    if (r->refold && head_vl > 0.0 && (r->parent_vlim == 0.0 || r->parent_vlim > head_vl)) head_vl = r->parent_vlim;   /* 0 = no limit: above every other */
    if (head_vl > 0.0 && (r->x4vlim == 0.0 || r->x4vlim > head_vl)) head_vl = r->x4vlim;
    rf.bridge_row = 0;
    if (refold_no.sid == r->sid && refold_no.latch == latch) return 1;
    if (!(tp3_isfinite(vl) && vl >= 0.0) || he[TP3_X4H_ER] != r->x4rec[TP3_X1_PR_ER]) {  /* never servable here */
        refold_no.sid = r->sid;
        refold_no.latch = latch;
        refold_say("defer", __LINE__, r, w, 0.0, head, 0, 0);
        return 1;
    }
    if (!refold_world(r, w) || r->restart_wait || w[TP3_X4R_ACT_ISEQ] < j->iseq_first || w[TP3_X4R_ACT_ISEQ] > j->iseq_last ||
        he[TP3_X4H_NET] != w[TP3_X4R_NET] || he[TP3_X4H_FSF] != w[TP3_X4R_FSF] || he[TP3_X4H_FSR] != w[TP3_X4R_FSR] ||
        he[TP3_X4H_VLIM] != w[TP3_X4R_VLIM] || he[TP3_X4H_ER] != w[TP3_X4R_FLAGS] >> 32 ||
        !x4_move_matches(w[TP3_X4R_ACT_ISEQ], r->epoch, r->cfg, he[TP3_X4H_ER])) return 1;
    vcap = vl;
    if (scale == r->x4s && vcap == r->x4vlim) {         /* the rows already carry this value */
        r->applied_latch = latch;
        held_served("refold-same", r->xe, latch, w[TP3_X4R_TICK], S);
        refold_say("same", __LINE__, r, w, 0.0, 0.0, 0, 0);
        return 1;
    }
    if (refold_rest.sid == r->sid && refold_rest.latch == latch && S < refold_rest.next) return 1;  /* back-off */
    /* a dragged slider: every take-over throws calculated motion away, and nobody can use one every few ms. The first value acts at once, then the newest one when the period is over. 0 never comes here, a Pause and a Stop neither */
    long long least = tp3_prod_override_ns;
    const tp3_intake *act = &segi->intake.slot[w[TP3_X4R_ACT_ISEQ] % TP3_INTAKE_SLOTS];
    if (least > TP3_X4_BATCH * 1000000LL && act->iseq == w[TP3_X4R_ACT_ISEQ] && (act->canon_type & TP3_CT_PER_REV))
        least = TP3_X4_BATCH * 1000000LL;               /* feed per revolution: no hand moves this factor, it is that of the spindle */
    if (now_clk(CLOCK_MONOTONIC) - took_at < least) return 1;
    const incumbent_row *row = owned_row(r, S);        /* NULL on HEAD / LAND: a finished section takes the value at the next one */
    if (!row) {
        refold_say("refuse", __LINE__, r, w, 0.0, 0.0, 0, 0);
        return 1;
    }
    const double x = row->end[0] - rec_way(x1f_u64(row->entry.rec + 32u + 5u * 8u)), v = row->end[1], a = row->end[2];
    int i = j == &hjob.j && hjob.open ? atomic_load_explicit(&hjob.tail, memory_order_relaxed) : 0;
    if (!tp3_isfinite(x) || !tp3_isfinite(v) || !tp3_isfinite(a) || v < 0.0) return 1;
    while (i < j->n && x >= j->rows[TP3P_RM(i)].s1) i++;
    if (i == j->n || x < j->rows[TP3P_RM(i)].s0) {
        refold_say("refuse", __LINE__, r, w, v, 0.0, 0, 0);
        return 1;
    }
    const int at = i; i = (int)TP3P_RM(i);
    const tp3_rp_row *b = hjob.rowR_on ? hjob.rowR : NULL;
    const double vl1 = tp3_rp_slider(b, i, vcap), vl0 = tp3_rp_slider(b, i, head_vl);
    double cap = tp3_k7rup_cap(tp3_ovr_mul(j->rowF[i], scale), tp3_rp_bound(b, i), TP3_K7RUP_M), prior = tp3_rp_cap(tp3_ovr_mul(j->rowF[i], head), tp3_rp_bound(b, i));
    if (vl1 > 0.0 && vl1 < cap) cap = vl1;
    if (vl0 > 0.0 && vl0 < prior) prior = vl0;
    const int axes = run_axes(r);
    const double V = axes ? HUGE_VAL : j->rows[i].V;
    if (V < cap) cap = V;
    if (V < prior) prior = V;
    const double J = j->rows[i].J * (1.0 - 1e-7), peak = a > 0.0 && !axes ? v + (a / J) * (a * 0.5) : v;       /* axes: the stop stored behind this state has its own peak, within what was allowed before */
    const int vlow = vcap > 0.0 && (head_vl == 0.0 || vcap < head_vl);
    if (v > prior || !(peak <= (peak <= cap ? V : prior)) || (peak > cap && !(head > scale || vlow))) {
        refold_say("refuse", __LINE__, r, w, v, prior, 0, 0);
        return 1;
    }
    const long long now = now_clk(CLOCK_MONOTONIC);
    const long long slack = (long long)(S * 1000000u) - (long long)w[TP3_X4R_T_NS] - 2 * (long long)w[TP3_X4R_PERIOD] - REFOLD_OUT_NS;
    if (observed_at <= 0 || slack <= 0 || now >= observed_at + slack) {
        refold_say("refuse", __LINE__, r, w, v, cap, 0, slack / 1000);
        return 1;
    }
    /* With a finished batch in hand a try costs nothing: when it takes too long that batch goes out. Without one the time left has to pay for the try and, with the 8 ms it brings, for the
     * batch behind it. When this has put off the values for 32 ms, the time of the try alone is enough: a try brings as much motion as an ordinary batch and costs about as much */
    if (!r->buffered) {
        const long long both = pace_try + pace_batch + pace_batch / 4 - (long long)TP3_X4_BATCH * 1000000;
        long long need = pace_try + pace_try / 4;
        if (both > need) need = both;
        if (need < REFOLD_LEAST_NS) need = REFOLD_LEAST_NS;
        if (put_off_at && now - put_off_at >= (long long)TP3_X4_T7_NS) need = pace_try;
        if (observed_at + slack - now < need) {
            if (!put_off_at) put_off_at = now;
            refold_say("later", __LINE__, r, w, v, cap, 0, slack / 1000);
            return 1;
        }
    }
    if (rf.sid == r->sid && rf.latch == latch && rf.S == S) return 1;
    rf.sid = r->sid;
    rf.latch = latch;
    rf.S = S;
    rf.scale = scale;
    rf.vcap = vcap;
    rf.head_scale = head > scale ? head : scale;       /* the publication's highest values, this latch included */
    rf.head_vlim = (vl == 0.0 || head_vl == 0.0) ? 0.0 : (head_vl > vl ? head_vl : vl);
    rf.bridge_row = (head > scale || vlow) ? at + 1 : 0;   /* a bridge row at every lowering: the old limits stay the physical limits */
    memcpy(rf.x, row->end, sizeof rf.x); memcpy(rf.x, &x, sizeof x);
    rf.t0 = now;
    join.deadline_ns = observed_at + slack;     /* a try that lasts longer than expected is given up while a batch in hand can still go out in time */
    join.g = S;
    memcpy(join.report, w, sizeof join.report);
    memcpy(join.history, he, sizeof he);
    memcpy(join.last, he, sizeof join.last);
    join.seen = he[TP3_X4H_COUNT];
    join.batched = join.pinned = join.logged = 0;
    if (stack_ready(spare)) return 1;
    refold_try++;
    rf.cpu0 = now_clk(CLOCK_THREAD_CPUTIME_ID);
    refold_src = r;
    spare->state = PRIVATE_GENERATING;
    do {
        beat();
        if (resume(spare)) {
            spare->state = PRIVATE_FAILED;
            refold_src = NULL;
            return 1;
        }
    } while (spare->state == PRIVATE_GENERATING);
    refold_src = NULL;          /* the generator has its copy (refold_copy ran before its first row) */
    rf.cpu_us = (now_clk(CLOCK_THREAD_CPUTIME_ID) - rf.cpu0) / 1000;
    const long long gen_us = (now_clk(CLOCK_MONOTONIC) - rf.t0) / 1000;
    pace_note(&pace_try, gen_us * 1000);
    const int why = spare->state == PRIVATE_BATCH ? refold_adopt(r) : __LINE__;
    if (!why) {
        refold_say("adopt", __LINE__, r, w, v, cap, gen_us, slack / 1000);
        return 1;
    }
    refold_say("discard", why, r, w, v, cap, gen_us, slack / 1000);
    if (spare->state == PRIVATE_BATCH) {                /* resumed once so that it unwinds through uc_link */
        spare->state = PRIVATE_CANCEL;
        if (resume(spare) || spare->state != PRIVATE_DONE) {
            spare->outcome.abort_why = TP3P_AB_GEN;
            spare->state = PRIVATE_FAILED;
            return 1;
        }
    }
    if (spare->state == PRIVATE_DONE) spare->state = PRIVATE_IDLE;
    if (vlow && spare->outcome.gen_code == TP3G_GATE_INVALID) {     /* the section refused these inputs: the same next time */
        refold_no.sid = r->sid;
        refold_no.latch = latch;
        return 1;
    }
    if (refold_rest.sid != r->sid || refold_rest.latch != latch) {  /* back-off */
        refold_rest.sid = r->sid;
        refold_rest.latch = latch;
        refold_rest.n = 0;
    }
    refold_rest.next = S + (refold_rest.n++ ? 2u * REFOLD_REST_G : REFOLD_REST_G);
    return 1;
}

/* a feed change while the job is not whole: no refold, no candidate, one line per latch; the change stays latched and the next job starts with it */
static void open_latch_say(const run_t *r, const uint64_t *w)
{
    static uint64_t said_sid, said_latch;
    const uint64_t latch = w[TP3_X4R_LATCH];
    uint64_t he[8];
    double scale = -1.0;
    if (!(w[TP3_X4R_FLAGS] & TP3_X4F_VALID) || w[TP3_X4R_XE] != r->xe || latch <= r->applied_latch || (latch == said_latch && r->sid == said_sid))
        return;
    said_sid = r->sid;
    said_latch = latch;
    if (!x4_hist_get(latch, he)) memcpy(&scale, &he[TP3_X4H_NET], 8);
    qlog_printf("tp3_prod: TP3_LATCH_DEFER open job not whole: latch %llu scale %.17g sid %llu tick %llu closed %d rows %d tail %d; not served in this job\n", (unsigned long long)latch, scale,
            (unsigned long long)r->sid, (unsigned long long)w[TP3_X4R_TICK], atomic_load_explicit(&hjob.closed, memory_order_relaxed), hjob.j.n, atomic_load_explicit(&hjob.tail, memory_order_relaxed));
}

static void service_candidate(run_t *old, const uint64_t *report)
{
    if (old == run && old == &parent->r && job_kind == 2 && spare->state != PRIVATE_BATCH && !job_whole()) {   /* the whole-job test first; an open job: only the re-fold, not for feed 0 */
        if (!old->open || !refold_eligible(old, report)) open_latch_say(old, report); else if (spare->state == PRIVATE_IDLE && !adopted_sid && old->head_published && !old->reserved && submitted_frontier(old)) (void)refold_route(old, report);
        return;
    }
    if (old == run && old == &parent->r && job_kind == 2 && spare->state == PRIVATE_IDLE && !adopted_sid &&
        old->head_published && !old->reserved && submitted_frontier(old)) (void)refold_route(old, report);
}

static FILE *fo, *fpl, *fsp;
static void drain_once(void)
{
    tp3_x1_log *lg = &srt->x1_log;
    tp3_x2_plog *pl = &srt->x2_plog;
    tp3_spl_log *sl = &segs->slog;
    uint64_t lp = atomic_load_explicit(&lg->lprod, memory_order_acquire), lc = atomic_load_explicit(&lg->lcons, memory_order_relaxed);
    uint64_t pp_ = atomic_load_explicit(&pl->pprod, memory_order_acquire), pc = atomic_load_explicit(&pl->pcons, memory_order_relaxed);
    uint64_t sp_ = atomic_load_explicit(&sl->prod, memory_order_acquire), sc_ = atomic_load_explicit(&sl->cons, memory_order_relaxed);
    while (lc < lp) {
        const uint64_t *rr = &lg->rec[lc % TP3_X1_LOG][0];
        if (rr[0] != rr[15]) { drain_torn = 1; return; }
        if (fwrite(rr, 128, 1, fo) != 1) { drain_io = 1; return; }      /* a failed write is loud (drain_io), the record is not released and not counted */
        n_x1l++;
        lc++;
        atomic_store_explicit(&lg->lcons, lc, memory_order_release);
    }
    while (pc < pp_) {
        const uint64_t *rr = &pl->rec[pc % TP3_X2_PLOG][0];
        if (rr[0] != rr[7]) { drain_torn = 1; return; }
        if (fwrite(rr, 64, 1, fpl) != 1) { drain_io = 1; return; }
        n_x3p++;
        pc++;
        atomic_store_explicit(&pl->pcons, pc, memory_order_release);
    }
    while (sc_ < sp_) {
        const uint64_t *rr = &sl->rec[sc_ % TP3_SPL_LOG][0];
        if (rr[0] != rr[7]) { drain_torn = 1; return; }
        if (fwrite(rr, 64, 1, fsp) != 1) { drain_io = 1; return; }
        n_spl++;
        sc_++;
        atomic_store_explicit(&sl->cons, sc_, memory_order_release);
    }
}

/* TP3P_JRING_BEGIN */
/* the job receipts. jobrec[] is a fixed ring; receipt q is at q % TP3P_JOBREC_RING. The producer writes slot njob and
 * release-publishes njob in jr_in; the drain thread retires q < jr_in - 1 (a successor exists: q is never read again) into OUT.jobs and
 * release-publishes jr_out. A receipt is never changed after jr_publish. One slot stays spare for the job that ends on a failed OUT.jobs */
typedef struct {
    uint64_t k, sid, epoch, cfg, seq_first, seq_last, iseq_first, iseq_last, xe, xreq, ev_post;
    uint64_t ev_chunk, rt_rs, ack_xe, prior_xe;   /* the closing chunk event; the RT rest_seq the request was bound to; the acked xe; the previous job's xe (0 for k 0) */
    int rearm_stage;                    /* 0 = no request needed (k 0) or the ack and its post-check passed; 1 .. 4 = the stage that ended loud */
    double origin, s_end, rest_x;       /* tp3_frame.h: s_end = the end as the chunks name it; rest_x = the same place in the numbers of the last step, in which realtime reports the rest there */
    int n, ncells, kind, abort_why, gen_code, gen_reason, land;
    long cells_pub, rows, windows, entries;
    uint64_t hash, shash;
    uint64_t land_rs, land_x, land_w2, land_w3, land_sxm;   /* job k > 0: the coherent status block 3 snapshot of job k-1's LAND rest that authorized the +1 (0 for k 0) */
    uint64_t publication;               /* final checked publication of this canonical job */
    uint64_t body;                      /* FNV-1a 64 over the immutable copy's rows[0 .. n-1] (s0 s1 V A J) then rowF[0 .. n-1], little-endian doubles */
} jobrec_t;
_Static_assert(TP3P_JOBREC_RING >= 4u, "TP3P_JOBREC_RING: newest, one retiring, one spare");
static jobrec_t jobrec[TP3P_JOBREC_RING];
static int njob;
static _Atomic int jr_in, jr_out, jr_io;
static unsigned long long jobrec_ring_holds;
static FILE *fjr;                       /* OUT.jobs: opened on the first retirement (drain thread), closed by jr_emit after the join */

static jobrec_t *jr_at(int q)
{
    return &jobrec[(unsigned)q % TP3P_JOBREC_RING];
}

/* the one formatter of a job line, used by the retirement and by jr_emit */
static int jobrec_line(char *jl, size_t cap, const jobrec_t *p)
{
    return snprintf(jl, cap, "job %llu sid %llu epoch %llu cfg %llu seq %llu %llu iseq %llu %llu kind %d origin %a s_end %a n %d cells %d cells_pub %ld xe %llu xreq %llu "
        "abort %d gen %d %d rows %ld windows %ld entries %ld land %d entry_hash %016llx stream_hash %016llx ev_post %llu ev_chunk %llu rt_rs %llu ack_xe %llu prior_xe %llu rearm_stage %d "
        "land_rs %llu land_x %016llx land_w2 %016llx land_w3 %016llx land_sxm %llu body_fnv %016llx sec %llu\n",
        (unsigned long long)p->k, (unsigned long long)p->sid, (unsigned long long)p->epoch, (unsigned long long)p->cfg,
        (unsigned long long)p->seq_first, (unsigned long long)p->seq_last, (unsigned long long)p->iseq_first, (unsigned long long)p->iseq_last,
        p->kind, p->origin, p->s_end, p->n, p->ncells, p->cells_pub, (unsigned long long)p->xe, (unsigned long long)p->xreq,
        p->abort_why, p->gen_code, p->gen_reason, p->rows, p->windows, p->entries, p->land, (unsigned long long)p->hash,
        (unsigned long long)p->shash, (unsigned long long)p->ev_post,
        (unsigned long long)p->ev_chunk, (unsigned long long)p->rt_rs, (unsigned long long)p->ack_xe, (unsigned long long)p->prior_xe, p->rearm_stage,
        (unsigned long long)p->land_rs, (unsigned long long)p->land_x, (unsigned long long)p->land_w2, (unsigned long long)p->land_w3, (unsigned long long)p->land_sxm, (unsigned long long)p->body,
        (unsigned long long)p->seq_first);  /* v28: the section of the job's s words */
}

static void jr_publish(void)
{
    njob++;
    atomic_store_explicit(&jr_in, njob, memory_order_release);
}

static void jr_retire(void)             /* drain thread only */
{
    char jl[2048];
    int q = atomic_load_explicit(&jr_out, memory_order_relaxed);
    int in = atomic_load_explicit(&jr_in, memory_order_acquire);
    while (q < in - 1) {
        if (!atomic_load_explicit(&jr_io, memory_order_relaxed)) {
            int m;
            if (!fjr) {
                fjr = open_new(".jobs", 0);
            }
            m = fjr ? jobrec_line(jl, sizeof jl, jr_at(q)) : 0;
            if (m <= 0 || (size_t)m >= sizeof jl || fwrite(jl, 1, (size_t)m, fjr) != (size_t)m || fflush(fjr) != 0) {
                atomic_store_explicit(&jr_io, 1, memory_order_release);        /* said once, the receipts are marked as cut (jobs_trunc 1), the program goes on */
                fprintf(stderr, "tp3_prod: the receipts of the jobs cannot be written any more (%s.jobs: %s); the motion goes on without them\n", outp, strerror(errno));
            }
        }
        q++;
        atomic_store_explicit(&jr_out, q, memory_order_release);
    }
}

/* producer, before a job starts: 0 = a slot is free, else the abort reason. A full ring holds here (RT is at rest or plays its stop) */
static int jr_room(void)
{
    int held = 0;
    while (njob - atomic_load_explicit(&jr_out, memory_order_acquire) > (int)TP3P_JOBREC_RING - 2) {
        if (atomic_load_explicit(&quit_flag, memory_order_acquire)) {
            return TP3P_AB_QUIT;
        }
        if (!held) {
            held = 1;
            jobrec_ring_holds++;
        }
        beat();
        nap_ns(1000000LL);
    }
    return 0;
}

/* after both joins: "jobs_v 3", the retired lines copied from OUT.jobs, the lines still in the ring, jobs_fnv over all job bytes */
static void jr_emit(FILE *f)
{
    char jl[2048], p[1100];
    uint64_t jfnv = 1469598103934665603ull;
    int q, jtrunc = 0, nl = 0, out = atomic_load_explicit(&jr_out, memory_order_acquire);
    if (fjr) {
        if (fclose(fjr) != 0) {
            atomic_store_explicit(&jr_io, 1, memory_order_release);
        }
        fjr = 0;
    }
    fprintf(f, "jobs_v 3\njobs %d\n", njob);   /* v2 = v1 fields + ev_chunk rt_rs ack_xe prior_xe rearm_stage, ev_post = the SEC_POST event. : v3 = v2 + land_rs land_x land_w2 land_w3 land_sxm body_fnv */
    if (out > 0) {
        FILE *r = 0;
        if (snprintf(p, sizeof p, "%s.jobs", outp) < (int)sizeof p) {
            r = fopen(p, "r");
        }
        while (r && nl < out && fgets(jl, (int)sizeof jl, r)) {
            size_t b, m = strlen(jl);
            if (!m || jl[m - 1] != '\n') {
                jtrunc = 1;
                break;
            }
            fputs(jl, f);
            for (b = 0; b < m; b++) {
                jfnv = (jfnv ^ (unsigned char)jl[b]) * 1099511628211ull;
            }
            nl++;
        }
        if (r) {
            fclose(r);
        }
        if (nl != out) {
            jtrunc = 1;
        }
    }
    for (q = out; q < njob; q++) {
        int m = jobrec_line(jl, sizeof jl, jr_at(q));
        if (m > 0 && (size_t)m < sizeof jl) {
            size_t b;
            fputs(jl, f);
            for (b = 0; b < (size_t)m; b++) {
                jfnv = (jfnv ^ (unsigned char)jl[b]) * 1099511628211ull;   /* FNV-1a 64 over the exact bytes of every job line, in order */
            }
        } else {
            jtrunc = 1;
        }
    }
    if (atomic_load_explicit(&jr_io, memory_order_acquire)) {
        jtrunc = 1;
    }
    fprintf(f, "jobs_fnv %016llx jobs_trunc %d\n", (unsigned long long)jfnv, jtrunc);   /* a reader recomputes it over the job lines (and refuses jobs_trunc 1) */
}

static void jr_report(void)
{
    fprintf(TP3G_ERR, "tp3_prod: TP3_LOG jobrec_ring slots %u jobs %u retired %u jobrec_ring_holds %llu io %d\n", (unsigned)TP3P_JOBREC_RING,
            (unsigned)njob, (unsigned)atomic_load_explicit(&jr_out, memory_order_acquire), jobrec_ring_holds,
            atomic_load_explicit(&jr_io, memory_order_acquire));
}
/* TP3P_JRING_END */

static void *drain_thread(void *arg)
{
    (void)arg;
    while (!atomic_load_explicit(&drain_quit, memory_order_acquire)) {     /* the loop runs while either duty can progress; the RT-log part stops at its own torn / io flags as before */
        if (!drain_torn && !drain_io) {
            drain_once();
        }
        jr_retire();                    /* retired job receipts to OUT.jobs */
        (void)drain_trace(TP3P_TRACE_BATCH);   /* the trace consumer, on THIS thread only during the run (never the publish or planner thread, never RT) */
        msg_drain();                    /* the messages of the calculating thread */
        nap_ns(200000);
    }
    msg_drain(); if (!drain_torn && !drain_io) {     /* the producer is joined: its last lines */
        drain_once();
    }
    (void)drain_trace(UINT64_MAX);      /* the writers are joined or quiet (tp3_prod_stop joins the producer first); write_trace drains once more after this join */
    return 0;
}

/* ---- the producer thread ---- */
/* reworded by the notes: the pilot needs the RT tree with x3_drive = 1 (with 0 the legacy executor plays the chunk). Bit 0 of Seg-I
 * rt_drive is the load-time module parameter x3_drive (tp3mod.c: RT writes the word inside tpRunCycle, only behind `if (x3_drive)`, `rd = 1u | ...`; tpRunCycle runs
 * in coordinated mode), and the word is 0 until the first coordinated cycle. At admission the chunk comes from a coordinated move, so RT has written it: a 0 here is
 * the configuration, not a start-up race (the first native run, control DRV2, settles it by the raw word in OUT.id).
 *
 * THIS IS A POST-CHUNK CLASSIFICATION OF THE PRODUCER, NOT A MOTION GATE: the planner publishes the legacy chunk into the chunk ring BEFORE the section reaches this
 * thread (tp3planner.c flush_outbox), so with x3_drive = 0 the legacy executor plays the chunk whatever the producer does. A 0 only stops the producer's own generation
 * and writes (abort_why 9, nothing generated). The ONLY fail-closed precondition of a pilot run is the runner's check of the ACTUAL x3_drive = 1 (HAL / module parameter
 * of record), made BEFORE either Task action; a misconfigured tree is a desk or offline fixture (DRV1), never a run.
 *
 * the word is loaded ONCE; the verdict and the receipt value (OUT.id rt_drive_at_admit) are that one load, not a repeated sample. */
static int drive_ok(void)
{
    uint64_t w = segi ? atomic_load_explicit(&segi->rt_drive, memory_order_acquire) : 0u;
    drive_word = w;
    drive_seen = 1;
    return (w & 1u) != 0u;
}

/* ---- : the multi-job route (live -G only; -n and the -g pilot stay one section per run) ----
 * jobrec[]: one immutable receipt per job the producer ran, written by the producer thread right after the job and never changed; read only by write_trace after the join.
 * The slot returns to empty (job_state 0, finished stays 0) on two producer-owned edges only, each AFTER the job's immutable receipt is stored (jobrec_put):
 *  (a) a COMPLETE job (abort_why 0, LAND), as before;
 *  (b)  (gate 3): a job ended by an operator cancel, released by cancel_release only when all five conditions hold together within a
 *      bounded wait: the terminal reason is TP3P_AB_X4 at the classified ABORT origin (x4_abort_at) or TP3P_AB_EPOCH; rt_epoch > the job's epoch; the checker retired
 *      the job's own publication (x4_abandon == x4_abandon_ack == its sid), or the producer's own count shows the job drew no publication sid
 *      (x4_pub_own 0: no publication issued, no checker claim opened, nothing to retire); RT's flush of the old xe is seen (xe_now >> 32 == rt_epoch, the X4 report
 *      of that xe shows X2 NOSTREAM); the receipt is stored. A timeout or shutdown closes the slot as (c), with one compared-word line on stderr. : on release
 *      the run status is clean (result.abort_why 0); the receipt keeps the cancel reason and land 0.
 *  (c) every other end (generation, I/O, chain, checker, drive, capacity, rearm, quit, an AB_X4 of any other origin, a configuration change without a newer epoch)
 *      leaves the slot done (3) and finished = 1 for ever, so no later job can run after a real failure. */
/* jobrec_t, the ring jobrec[TP3P_JOBREC_RING] and njob are in the TP3P_JRING block before drain_thread */
static int rel_njob;                    /* njob at the last cancel release (edge (b)); rel_njob == njob > 0 = jobrec[njob - 1] ended by a released operator cancel */
static int chain_match = -1;            /* the matcher's result at the last chain_ok decision (-1 = not evaluated); read only by chain_diag */

static uint64_t dbits64(double d)
{
    uint64_t u;
    memcpy(&u, &d, sizeof u);
    return u;
}

/* F3: job k > 0 must be the exact successor of the previous clean job (the planner checks the same at its copy, this is the producer's own fail-closed guard).
 *  ( fresh start): a job of a NEWER epoch takes, in this order, the existing  receipt route when its matcher accepts (unchanged), else the fresh start:
 * k 0, EPOCH_START, seq 0, origin +0.0, after a previous job that either LANDed complete or was released by the operator-cancel edge (b). A later epoch alone is never
 * taken as the previous job's retirement: edge (b) is what proves it. Same-epoch succession is unchanged (exact successor of a clean LAND only). */
static int chain_ok(const tp3g_ho_job *j)
{
    const jobrec_t *p;
    chain_match = -1;
    if (njob == 0) {
        return j->k == 0u && j->planned_rest_kind == TP3G_REST_EPOCH_START;       /* K-K: tp3g_cells_of_job also requires seq 0 and origin +0.0 for it */
    }
    if (njob >= (int)TP3P_JOBREC_MAX) {
        return 0;
    }
    p = jr_at(njob - 1);
    if (!nofeed_mode && j->epoch > p->epoch && !j->k &&
        j->planned_rest_kind == TP3G_REST_EPOCH_START && !j->seq_first &&
        p->iseq_last != UINT64_MAX && j->iseq_first == p->iseq_last + 1u &&
        p->cfg == j->cfg_id && p->land && !p->abort_why && p->publication) {
        uint64_t end_bits;
        memcpy(&end_bits, &p->s_end, sizeof end_bits);
        chain_match = tp3_refusal_matches_w(segi, j->epoch, p->sid, p->cfg, j->iseq_first,
                                          end_bits, p->publication, p->xe);
        if (chain_match) {
            return 1;                   /* the receipt route, as before */
        }
    }
    if (!nofeed_mode && j->epoch > p->epoch) {
        uint64_t ob;
        memcpy(&ob, &j->origin, sizeof ob);
        return !j->k && j->planned_rest_kind == TP3G_REST_EPOCH_START && !j->seq_first && ob == 0u &&
            ((p->abort_why == 0 && p->land == 1) || rel_njob == njob);
    }
    return p->abort_why == 0 && p->land == 1 && j->k == p->k + 1u && j->epoch == p->epoch && j->cfg_id == p->cfg && j->planned_rest_kind == TP3G_REST_AFTER_CLOSE
        && p->seq_last != UINT64_MAX && j->seq_first == p->seq_last + 1u && p->iseq_last != UINT64_MAX && j->iseq_first == p->iseq_last + 1u
        && dbits64(j->origin) == 0ull && dbits64(j->planned_rest_s) == 0ull;      /* v28: section-local s, both +0.0 bit for bit */
}

/* the permanent non-realtime line of a TP3P_AB_CHAIN refusal (producer thread, after the decision; it reads, it never decides). Mask, one bit per part of
 * chain_ok in source order: 0 k != 0 (first job) 1 kind != EPOCH_START (first job) 2 no receipt room;  route: 3 -n 4 epoch not newer 5 k != 0 6 kind != EPOCH_START
 * 7 seq_first != 0 8 previous iseq_last unset 9 iseq_first != previous iseq_last + 1 10 cfg differs 11 previous not LAND 12 previous aborted 13 previous has no publication
 * 14 matcher refused 15 matcher not reached; fresh start: 16 origin bits != +0.0 17 previous neither complete LAND nor a released cancel; same-epoch successor: 18 previous
 * aborted 19 previous land != 1 20 k != previous k + 1 21 epoch differs 22 cfg differs 23 kind != AFTER_CLOSE 24 previous seq_last unset 25 seq_first != previous seq_last + 1
 * 26 previous iseq_last unset 27 iseq_first != previous iseq_last + 1 28 origin bits != +0.0 29 planned_rest_s bits != +0.0 (v28); 30 -n with a later job.
 * Words: the job's and the previous receipt's identity and position bits; RT epoch, xe and the X4 report tick (one relaxed load, unlatched); monotonic ns */
static void chain_diag(const tp3g_ho_job *j)
{
    const jobrec_t *p = njob > 0 ? jr_at(njob - 1) : NULL;
    jobrec_t z;
    uint32_t m = 0u;
    uint64_t ob = dbits64(j->origin), rb = dbits64(j->planned_rest_s), eb;
    if (!p) {
        memset(&z, 0, sizeof z);
        p = &z;
    }
    eb = dbits64(p->s_end);
    if (njob == 0) {
        m |= (j->k != 0u) << 0 | (j->planned_rest_kind != TP3G_REST_EPOCH_START) << 1;
    } else {
        m |= (uint32_t)(njob >= (int)TP3P_JOBREC_MAX) << 2;
        m |= (uint32_t)(nofeed_mode != 0) << 3 | (uint32_t)!(j->epoch > p->epoch) << 4 | (uint32_t)(j->k != 0u) << 5 |
             (uint32_t)(j->planned_rest_kind != TP3G_REST_EPOCH_START) << 6 | (uint32_t)(j->seq_first != 0u) << 7 |
             (uint32_t)(p->iseq_last == UINT64_MAX) << 8 | (uint32_t)(j->iseq_first != p->iseq_last + 1u) << 9 | (uint32_t)(p->cfg != j->cfg_id) << 10 |
             (uint32_t)!p->land << 11 | (uint32_t)(p->abort_why != 0) << 12 | (uint32_t)!p->publication << 13;
        m |= chain_match == 0 ? 1u << 14 : chain_match < 0 ? 1u << 15 : 0u;
        m |= (uint32_t)(ob != 0u) << 16 | (uint32_t)!((p->abort_why == 0 && p->land == 1) || rel_njob == njob) << 17;
        m |= (uint32_t)(p->abort_why != 0) << 18 | (uint32_t)(p->land != 1) << 19 | (uint32_t)(j->k != p->k + 1u) << 20 | (uint32_t)(j->epoch != p->epoch) << 21 |
             (uint32_t)(j->cfg_id != p->cfg) << 22 | (uint32_t)(j->planned_rest_kind != TP3G_REST_AFTER_CLOSE) << 23 | (uint32_t)(p->seq_last == UINT64_MAX) << 24 |
             (uint32_t)(j->seq_first != p->seq_last + 1u) << 25 | (uint32_t)(p->iseq_last == UINT64_MAX) << 26 | (uint32_t)(j->iseq_first != p->iseq_last + 1u) << 27 |
             (uint32_t)(ob != 0u) << 28 | (uint32_t)(rb != 0u) << 29;
    }
    m |= (uint32_t)(nofeed_mode && njob > 0) << 30;
    qlog_printf("tp3_prod: TP3_LOG refusal site tp3_prod.c:job_slot TP3P_AB_CHAIN mask 0x%08x job k %llu sid %#llx epoch %llu cfg %llu kind %d "
            "seq %llu iseq %llu origin %016llx rest_s %016llx prev k %llu sid %#llx epoch %llu cfg %llu kind %d land %d abort %d seq_last "
            "%llu iseq_last %llu s_end %016llx pub %#llx xe %#llx njob %d rel_njob %d rt_epoch %llu xe_now %#llx x4_tick %llu t_ns %lld\n",
            (unsigned)m, (unsigned long long)j->k, (unsigned long long)j->sid, (unsigned long long)j->epoch, (unsigned long long)j->cfg_id, j->planned_rest_kind,
            (unsigned long long)j->seq_first, (unsigned long long)j->iseq_first, (unsigned long long)ob, (unsigned long long)rb,
            (unsigned long long)p->k, (unsigned long long)p->sid, (unsigned long long)p->epoch, (unsigned long long)p->cfg, p->kind, p->land, p->abort_why,
            (unsigned long long)p->seq_last, (unsigned long long)p->iseq_last, (unsigned long long)eb, (unsigned long long)p->publication, (unsigned long long)p->xe,
            njob, rel_njob, (unsigned long long)atomic_load_explicit(&segi->rt_epoch, memory_order_acquire), (unsigned long long)xe_now(),
            (unsigned long long)atomic_load_explicit(&segs->x4.rep.w[TP3_X4R_TICK], memory_order_relaxed), (long long)now_clk(CLOCK_MONOTONIC));
}

/* one consistent read of RT status block 3 (word 0 rest_seq is RT's release store, written last at every snap; words 1 / 2 / 3 relaxed): word 0 acquire,
 * then 1, 2, 3, then an acquire fence and word 0 again; 0 = torn (a snap landed in between), the caller simply reads again. */
static int x3_rest_read(uint64_t *rs, uint64_t *xb, uint64_t *gw, uint64_t *sw)
{
    uint64_t a = atomic_load_explicit(&srt->x3_stat.w[0], memory_order_acquire), b;
    *xb = atomic_load_explicit(&srt->x3_stat.w[1], memory_order_relaxed);
    *gw = atomic_load_explicit(&srt->x3_stat.w[2], memory_order_relaxed);
    *sw = atomic_load_explicit(&srt->x3_stat.w[3], memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    b = atomic_load_explicit(&srt->x3_stat.w[0], memory_order_relaxed);
    *rs = a;
    return a == b;
}

/* the previous job's ACTUAL normal LAND rest as RT reports it: X3 at REST in the previous job's stream epoch (gen == low32 of its xe), a snap newer than the rest the
 * previous request was bound to (rest_seq > last_rs), reason END, rest_x bit-identical to the previous job's planned end s_end (= the next job's origin, chain_ok). */
/* the raw SX_MISMATCH counter of status block 3 (counter id TP3_X3_C_SX_MISMATCH: word CNTW + id / 2, the high half for an odd id) */
static uint64_t x3_cnt_raw(unsigned id)
{
    uint64_t w = atomic_load_explicit(&srt->x3_stat.w[TP3_X3_CNTW + id / 2u], memory_order_relaxed);
    return (id & 1u) ? (w >> 32) : (w & 0xFFFFFFFFull);
}

/* Word 0 identifies the physical snap and word 1 its position. Word 2
 * initially describes that snap. A verified held final LAND may change
 * word 2 to END/LAND/LANDX at the same sequence. Recheck that word as
 * well as the sequence and state/generation around the counter read. */
typedef struct { uint64_t rs, xb, gw, sw, sxm; } x3land_t;
static int x3_land_snap(x3land_t *o)
{
    uint64_t a = atomic_load_explicit(&srt->x3_stat.w[0], memory_order_acquire), b, s2;
    o->xb = atomic_load_explicit(&srt->x3_stat.w[1], memory_order_acquire);   /* acquire: pairs with RT's release stores of words 1 / 2 (a newer snap's word makes the re-checks below see its preceding state / rest_seq) */
    o->gw = atomic_load_explicit(&srt->x3_stat.w[2], memory_order_acquire);
    o->sw = atomic_load_explicit(&srt->x3_stat.w[3], memory_order_acquire);
    o->sxm = x3_cnt_raw(TP3_X3_C_SX_MISMATCH);
    atomic_thread_fence(memory_order_acquire);
    b = atomic_load_explicit(&srt->x3_stat.w[0], memory_order_relaxed);
    s2 = atomic_load_explicit(&srt->x3_stat.w[3], memory_order_relaxed);
    o->rs = a;
    return a == b && o->sw == s2 &&
        o->gw == atomic_load_explicit(&srt->x3_stat.w[2], memory_order_relaxed);
}

/* returns 1 = the exact LAND rest, proved POSITIVELY from one coherent snapshot (*o = that receipt); 0 = not yet / torn (read again, nothing requested); -1 = refused at once
 * (TP3P_AB_REARM stage 2, never the timeout): a nonzero SX_MISMATCH in a coherent read, an X3 FAULT in the previous gen, or a newer REST / END rest of the previous gen that is not
 * LAND + LANDX (RT's raw prev_s1 == s_x proof) with reserved bits 0 and rest_x bits == the planned s_end bits (prev_s1 == s_x == s_end, positive receipt) */
static int x3_land_rest(const jobrec_t *p, uint64_t last_rs, x3land_t *o)
{
    uint64_t eb;
    memcpy(&eb, &p->rest_x, sizeof eb);
    if (!x3_land_snap(o)) {
        return 0;
    }
    if (o->sxm != 0u) {
        return -1;
    }
    if ((uint32_t)(o->sw >> 32) == (uint32_t)p->xe && (uint32_t)o->sw == (uint32_t)TP3_X3_ST_FAULT) {
        return -1;
    }
    if ((uint32_t)o->sw != (uint32_t)TP3_X3_ST_REST || (uint32_t)(o->sw >> 32) != (uint32_t)p->xe || o->rs == 0u || o->rs <= last_rs
            || ((o->gw >> 48) & 0xFFu) != (uint64_t)TP3_X3_RS_END) {
        return 0;
    }
    if ((o->gw & TP3_X3_W2_LAND) == 0u || (o->gw & TP3_X3_W2_LANDX) == 0u || (o->gw & TP3_X3_W2_RSV) != 0u || o->xb != eb) {
        return -1;
    }
    return 1;
}

static int terminal_landed(const run_t *r)
{
    jobrec_t previous = { .xe = r->xe, .rest_x = r->row.s1 };
    x3land_t observed;
    const int there = x3_land_rest(&previous, last_req_rs, &observed);
    /* END without LAND is no wrong end but a planned stop on the way: what comes behind it was not out in time to be driven into without standing. The job goes on from there as from every other such stop:
     * REST_STOPPED comes with this report or the next one (wait_terminal_land, reserve_batch), else the wait ends loud */
    return there < 0 && observed.sxm == 0u && (uint32_t)observed.sw == (uint32_t)TP3_X3_ST_REST && !(observed.gw & TP3_X3_W2_LAND) ? 0 : there;
}

/* v14 replaces stage 3 below: x3_req is the two-writer grant / commit word; this thread acquires RT's GRANT(G) BEFORE its stage-2 reads and publishes the request ONLY by one CAS GRANT(G) -> COMMIT(G)
 * (no count, no store, no retry); x3_req_rs keeps this thread as its only writer (the bound rest, no request meaning). Lineage (v13 text):
 * F2: the producer thread (the steps_hb thread, the only writer of x3_req and x3_req_rs) asks RT for exactly one stream-epoch transition and waits, beating, for the ack:
 * x3_ctl.xe == same E with gen + 1 (RT release-stores it only AFTER its full X1 / X2 / X3 flush, tp3_x3.c). Any other new xe, a program epoch or configuration change, a quit,
 * or TP3P_WAIT_NS without RT progress (the RT position word and X1's completion word both unchanged) ends the route loud; never a retry, never a second request.
 * Called only with the previous job complete (its LAND published) and the next job's immutable copy in the slot, so no request ever follows the program's final job.
 *  order, each stage bounded by TP3P_WAIT_NS of no progress and each failure loud (TP3P_AB_REARM with stage 1 .. 4 in the receipt, or EPOCH / QUIT):
 *   1. the two Seg-C job-local drains (checker cons == prod for steps and cells);
 *   2. RT's ACTUAL LAND / END rest of the previous job (x3_land_rest; progress = RT position / X1 completion / status block 3 rest_seq or state);
 *   3. x3_req_rs := that rest_seq (relaxed), THEN x3_req := x3_req + 1 (release): the request is bound to that exact rest; RT acts only at it (tp3_x3.c);
 *   4. the ack xe == want, then status block 3 again: still REST, the SAME rest_seq, gen == low32(want) (the accepted transition kept that rest; keep_state).
 * The acked xe is returned; run_section_job uses exactly it (no fresh resample). */
static uint64_t last_tok;               /* v14: the grant token of the previous commit (producer thread only); tokens are strictly increasing, a used token is never accepted again */
static int rearm_stages(const jobrec_t *p, uint64_t *req_out, uint64_t *rs_out, uint64_t *ack_out, int *stage, x3land_t *lr_out)
{
    uint64_t want, xe, sb, xd, sb0, xd0, rs = 0u, rs2, xb, gw, sw, ss0, ss, gtok = 0u;
    long long last;
    *stage = 0;
    if ((uint32_t)p->xe == 0xFFFFFFFFu) {
        return TP3P_AB_REARM;           /* gen 2^32 - 1: RT would refuse the bump (K-4) */
    }
    if (xe_now() != p->xe) {
        return TP3P_AB_EPOCH;           /* the old stream epoch already moved: stale, nothing is requested */
    }
    want = (p->xe & 0xFFFFFFFF00000000ull) | (uint64_t)((uint32_t)p->xe + 1u);
    /* stage 1: the two Seg-C job-local drains (this thread is their only producer): the checker has consumed every step and every cell of the previous job before the request; RT checks
     * the two Seg-V drains itself before it acts (tp3_x3.c). Bounded: TP3P_WAIT_NS without checker progress ends the route loud */
    *stage = 1;
    {
        uint64_t sc0 = atomic_load_explicit(&segc->steps.cons, memory_order_acquire), cc0 = atomic_load_explicit(&segc->cells.ccons, memory_order_acquire), sc, cc;
        last = now_clk(CLOCK_MONOTONIC);
        for (;;) {
            beat();
            if (atomic_load_explicit(&quit_flag, memory_order_relaxed)) {
                return TP3P_AB_QUIT;
            }
            if (xe_now() != p->xe || atomic_load_explicit(&segi->rt_epoch, memory_order_acquire) != p->epoch
                    || atomic_load_explicit(&segi->lim_cur, memory_order_acquire) != p->cfg) {
                return TP3P_AB_EPOCH;
            }
            sc = atomic_load_explicit(&segc->steps.cons, memory_order_acquire);
            cc = atomic_load_explicit(&segc->cells.ccons, memory_order_acquire);
            if (sc == atomic_load_explicit(&segc->steps.prod, memory_order_relaxed) && cc == atomic_load_explicit(&segc->cells.cprod, memory_order_relaxed)) {
                break;
            }
            if (sc != sc0 || cc != cc0) {
                sc0 = sc;
                cc0 = cc;
                last = now_clk(CLOCK_MONOTONIC);
            } else if (now_clk(CLOCK_MONOTONIC) - last > TP3P_WAIT_NS) {
                return TP3P_AB_REARM;
            }
            nap_ns(TP3P_NAP_NS);
        }
    }
    /* stage 2: RT's actual LAND / END rest of the previous job, BEFORE any request */
    *stage = 2;
    sb0 = atomic_load_explicit(&segi->rt_s_bits, memory_order_relaxed);
    xd0 = atomic_load_explicit(&segi->x1_done, memory_order_relaxed);
    ss0 = atomic_load_explicit(&srt->x3_stat.w[0], memory_order_relaxed) ^ atomic_load_explicit(&srt->x3_stat.w[3], memory_order_relaxed);
    last = now_clk(CLOCK_MONOTONIC);
    for (;;) {
        beat();
        if (atomic_load_explicit(&quit_flag, memory_order_relaxed)) {
            return TP3P_AB_QUIT;
        }
        /* v14: the grant word FIRST (acquire): RT release-stores GRANT(G) after this rest's status, so every read below sees G's tuple or a newer state; a newer state was preceded by
         * RT's revoke of G, which then defeats the CAS of stage 3. G must be a token this thread never used (RT never re-issues one); an older token is loud */
        {
            uint64_t gw0 = atomic_load_explicit(&segi->x3_req, memory_order_acquire);
            gtok = (TP3_XW_TAGOF(gw0) == TP3_XW_GRANT) ? TP3_XW_TOKOF(gw0) : 0u;
            if (gtok != 0u && gtok <= last_tok) {
                return TP3P_AB_REARM;
            }
        }
        if (xe_now() != p->xe || atomic_load_explicit(&segi->rt_epoch, memory_order_acquire) != p->epoch
                || atomic_load_explicit(&segi->lim_cur, memory_order_acquire) != p->cfg) {
            return TP3P_AB_EPOCH;
        }
        {
            x3land_t lo;
            int lr = x3_land_rest(p, last_req_rs, &lo);
            if (lr < 0) {
                *lr_out = lo;           /* the refused snapshot is kept in the receipt too (diagnostic; the job ends loud) */
                return TP3P_AB_REARM;   /* the exact boundary chain failed: loud now, stage 2, nothing requested */
            }
            if (lr > 0 && gtok != 0u) {
                rs = lo.rs;             /* the request below is bound to exactly the rest of this positive coherent receipt */
                *lr_out = lo;
                break;                  /* v14: and to the grant G acquired before it (no grant yet: keep waiting, bounded as before) */
            }
        }
        sb = atomic_load_explicit(&segi->rt_s_bits, memory_order_relaxed);
        xd = atomic_load_explicit(&segi->x1_done, memory_order_relaxed);
        ss = atomic_load_explicit(&srt->x3_stat.w[0], memory_order_relaxed) ^ atomic_load_explicit(&srt->x3_stat.w[3], memory_order_relaxed);
        if (sb != sb0 || xd != xd0 || ss != ss0) {
            sb0 = sb;
            xd0 = xd;
            ss0 = ss;
            last = now_clk(CLOCK_MONOTONIC);
        } else if (now_clk(CLOCK_MONOTONIC) - last > TP3P_WAIT_NS) {
            return TP3P_AB_REARM;
        }
        nap_ns(TP3P_NAP_NS);
    }
    /* stage 3: the bound request (one writer: this thread) */
    *stage = 3;
    *rs_out = rs;
    atomic_store_explicit(&segi->x3_req_rs, rs, memory_order_relaxed);   /* v14: the bound rest (no request meaning); published by the successful CAS below (release) */
    {   /* v14: the ONE commit. The logical +1 request IS this compare-exchange GRANT(G) -> COMMIT(G) on the same word RT revokes: it succeeds only while RT has not revoked G (I1),
         * i.e. only while G's tuple (the rest this thread just proved) is RT's live state. Failure: nothing was published; loud now (stage 3), never retried, never a second CAS, never a store */
        uint64_t exp = TP3_XW(TP3_XW_GRANT, gtok), cw = TP3_XW(TP3_XW_COMMIT, gtok);
        if (!atomic_compare_exchange_strong_explicit(&segi->x3_req, &exp, cw, memory_order_acq_rel, memory_order_acquire)) {
            *req_out = exp;             /* the word that defeated the CAS (receipt) */
            return TP3P_AB_REARM;
        }
        *req_out = cw;
    }
    last_tok = gtok;
    last_req_rs = rs;
    sb0 = atomic_load_explicit(&segi->rt_s_bits, memory_order_relaxed);
    xd0 = atomic_load_explicit(&segi->x1_done, memory_order_relaxed);
    last = now_clk(CLOCK_MONOTONIC);
    for (;;) {
        beat();
        if (atomic_load_explicit(&quit_flag, memory_order_relaxed)) {
            return TP3P_AB_QUIT;
        }
        if (atomic_load_explicit(&segi->rt_epoch, memory_order_acquire) != p->epoch || atomic_load_explicit(&segi->lim_cur, memory_order_acquire) != p->cfg) {
            return TP3P_AB_EPOCH;
        }
        xe = xe_now();
        if (xe != p->xe) {
            if (xe != want) {
                /* an xe of a newer epoch than the job is RT's epoch flush (tp3mod.c publish_epoch shows the flushed xe before rt_epoch): EPOCH.
                 * hjob.j.epoch is the producer's copy of this job (state 2, no other writer); chain_ok's same-epoch rule made it equal to p->epoch. Any other xe: REARM */
                return (xe >> 32) > hjob.j.epoch ? TP3P_AB_EPOCH : TP3P_AB_REARM;
            }
            break;
        }
        if ((uint32_t)atomic_load_explicit(&srt->x3_stat.w[3], memory_order_relaxed) == (uint32_t)TP3_X3_ST_FAULT) {
            return TP3P_AB_REARM;       /* RT answered the request with a FAULT (FW_XDRAIN, or FW_XREQ): loud now, stage 3, never the no-progress timeout */
        }
        sb = atomic_load_explicit(&segi->rt_s_bits, memory_order_relaxed);
        xd = atomic_load_explicit(&segi->x1_done, memory_order_relaxed);
        if (sb != sb0 || xd != xd0) {
            sb0 = sb;
            xd0 = xd;
            last = now_clk(CLOCK_MONOTONIC);
        } else if (now_clk(CLOCK_MONOTONIC) - last > TP3P_WAIT_NS) {
            return TP3P_AB_REARM;
        }
        nap_ns(TP3P_NAP_NS);
    }
    /* stage 4: the ack came from that rest: still REST, the same rest_seq, the new gen. RT publishes status block 3 word 3 once per tick (status_out), so a
     * bounded wait for the gen to show is allowed; any other rest_seq / state is loud */
    *stage = 4;
    last = now_clk(CLOCK_MONOTONIC);
    for (;;) {
        beat();
        if (atomic_load_explicit(&quit_flag, memory_order_relaxed)) {
            return TP3P_AB_QUIT;
        }
        if (xe_now() != want || atomic_load_explicit(&segi->rt_epoch, memory_order_acquire) != p->epoch
                || atomic_load_explicit(&segi->lim_cur, memory_order_acquire) != p->cfg) {
            return TP3P_AB_EPOCH;
        }
        if (x3_rest_read(&rs2, &xb, &gw, &sw)) {
            if (rs2 != rs || (uint32_t)sw != (uint32_t)TP3_X3_ST_REST) {
                return TP3P_AB_REARM;
            }
            if ((uint32_t)(sw >> 32) == (uint32_t)want) {
                break;
            }
        }
        if (now_clk(CLOCK_MONOTONIC) - last > TP3P_WAIT_NS) {
            return TP3P_AB_REARM;
        }
        nap_ns(TP3P_NAP_NS);
    }
    *ack_out = want;
    *stage = 0;
    return 0;
}

/* RT takes the grant back, or leaves the rest, a moment BEFORE it shows the new epoch (tp3_x3.c gr_revoke first; the flush, xe and rt_epoch follow in the same tick, or in tpClear). A hand-over that fails in that
 * moment is Machine Off, E-stop or Stop, not a fault. The epoch decides: it has moved on, or RT goes on for a whole tick without one (then the failure stays loud, as before) */
static int rearm(const jobrec_t *p, uint64_t *req_out, uint64_t *rs_out, uint64_t *ack_out, int *stage, x3land_t *lr_out)
{
    const int why = rearm_stages(p, req_out, rs_out, ack_out, stage, lr_out);
    _Atomic uint64_t *w = segs->x4.rep.w;
    long long t0;
    uint64_t tick, seen;
    unsigned st;
    int n = 0;
    if (why != TP3P_AB_REARM) {
        return why;
    }
    st = (unsigned)(uint32_t)atomic_load_explicit(&srt->x3_stat.w[3], memory_order_relaxed);
    t0 = now_clk(CLOCK_MONOTONIC);
    seen = atomic_load_explicit(&w[TP3_X4R_TICK], memory_order_relaxed);
    while ((xe_now() >> 32) <= p->epoch) {
        beat();
        tick = atomic_load_explicit(&w[TP3_X4R_TICK], memory_order_relaxed);
        n += tick != seen;
        seen = tick;
        if (n > 1 || now_clk(CLOCK_MONOTONIC) - t0 > TP3P_WAIT_NS) {
            double x;
            memcpy(&x, &lr_out->xb, sizeof x);
            fprintf(TP3G_ERR, "tp3_prod: the next part of the path does not start. For a report: stage %d, realtime state %u, standstill at %.17g (word 2 %016llx, 0 = not read), the part before ends at %.17g\n", *stage, st, x, (unsigned long long)lr_out->gw, p->rest_x);
            return TP3P_AB_REARM;
        }
        nap_ns(TP3P_NAP_NS);
    }
    fprintf(TP3G_ERR, "tp3_prod: TP3_LOG hand-over ended at stage %d, realtime state %u (%d = FAULT), then the program epoch moved on: taken as Machine Off or Stop\n", *stage, st, TP3_X3_ST_FAULT);
    return TP3P_AB_EPOCH;
}

/* the operator-cancel class of cancel_release condition 1, one definition for the receipt and the release: TP3P_AB_EPOCH, or TP3P_AB_X4 at the
 * classified ABORT origin of this job's own publication, or a fault of realtime on it. Every other reason is a failure of this side: not a cancel, its words kept */
static int cancel_class(int why)
{
    const uint64_t pub = (run && run->x4id[1] == hjob.j.sid) ? run->sid : 0u;
    return why == TP3P_AB_EPOCH || (why == TP3P_AB_X4 && x4_abort_at.sid != 0u && x4_abort_at.sid == pub);
}

/* a job that has failed on this side, whatever the reason: its program ends, its receipt says land 0, and behind a newer program epoch (Stop, Machine Off, the next program) cancel_release
 * makes room for the next one with the same proofs as behind a cancel: nothing of the old motion is left in the checker and in realtime, and a program always starts from where the axes stand.
 * Not when this process itself cannot go on: no drive word, a ring missing, a file, the order to quit (and release_vetoes) */
static int job_failed(int why)
{
    return why != TP3P_AB_NONE && !cancel_class(why) && why != TP3P_AB_QUIT && why != TP3P_AB_RING && why != TP3P_AB_IO && why != TP3P_AB_DRIVE;
}

/* the eligibility vetoes of a release, as miss bits 1..4 of cancel_release; job_slot asks the same before it publishes the epoch-scoped closing word */
static uint32_t release_vetoes(int io)
{
    return (uint32_t)(nofeed_mode != 0) << 1 | (uint32_t)(io != 0) << 2 | (uint32_t)(gen_failed() != 0) << 3 |
           (uint32_t)(njob >= (int)TP3P_JOBREC_MAX) << 4;
}

static void jobrec_put(const tp3g_ho_job *j, uint64_t xreq, uint64_t rt_rs, uint64_t ack_xe, int stage, const x3land_t *lr)
{
    jobrec_t *p;
    int r, nr = j->n < 0 ? 0 : (j->n > (int)TP3G_SEC_ROWS ? (int)TP3G_SEC_ROWS : j->n);
    uint64_t bh = 0xcbf29ce484222325ull;
    if (j == &hjob.j && hjob.open) { bh = hjob.bh_prod; nr = 0; }   /* an open job: the producer's digest of the rows it took over (own tag); released rows are not read */
    for (r = 0; r < nr; r++) {          /* the job body identity from the immutable copy (nRT, O(n), no buffer) */
        bh = fnvd(bh, j->rows[r].s0); bh = fnvd(bh, j->rows[r].s1); bh = fnvd(bh, j->rows[r].V); bh = fnvd(bh, j->rows[r].A); bh = fnvd(bh, j->rows[r].J);
    }
    for (r = 0; r < nr; r++) {
        bh = fnvd(bh, j->rowF[r]);
    }
    if (njob >= (int)TP3P_JOBREC_MAX) {
        return;                         /* unreachable: chain_ok refused it first; kept fail-closed (no write past the array) */
    }
    p = jr_at(njob);
    memset(p, 0, sizeof *p);
    p->k = j->k; p->sid = j->sid; p->epoch = j->epoch; p->cfg = j->cfg_id;
    p->seq_first = j->seq_first; p->seq_last = j->seq_last; p->iseq_first = j->iseq_first; p->iseq_last = j->iseq_last;
    p->origin = j->origin; p->s_end = j->s_end + (j == &hjob.j && hjob.open ? (double)(hjob.fr - hjob.wf) * TP3_S_FRAME : 0.0); p->rest_x = j->s_end; p->n = j->n; p->ncells = hjob.ncells; p->kind = j->planned_rest_kind;
    p->xe = run ? run->xe : 0u; p->xreq = xreq; p->ev_post = hjob.ev_post; p->ev_chunk = hjob.ev_chunk;
    p->rt_rs = rt_rs; p->ack_xe = ack_xe; p->rearm_stage = stage; p->prior_xe = j->k && njob > 0 ? jr_at(njob - 1)->xe : 0u;
    p->abort_why = result.abort_why; p->gen_code = result.gen_code; p->gen_reason = result.gen_reason;
    p->land = cancel_class(result.abort_why) || job_failed(result.abort_why) ? 0 : result.land;      /* a cancelled job never reached LAND, even with a LAND entry submitted; nor did one that has failed */
    p->cells_pub = run ? run->cells_pub : 0L; p->rows = result.rows; p->windows = result.windows; p->entries = result.entries;
    p->hash = result.hash; p->shash = result.stream_hash;
    p->land_rs = lr->rs; p->land_x = lr->xb; p->land_w2 = lr->gw; p->land_w3 = lr->sw; p->land_sxm = lr->sxm;   /* zero for k 0 (no request) */
    p->publication = run ? run->sid : 0u;
    p->body = bh;
    jr_publish();
}

/*  C ( C): the producer's terminal word for RT. Called ONLY on the two edges where the -G slot closes for ever (job_state 3, finished 1: no later job runs in this
 * process), just before the close: job_slot's end (a real-fault abort, a refused cancel release, or an end without LAND) and the receipt failure of prod_thread. A released
 * operator cancel (cancel_release returned 1) and a re-armed job (LAND, abort 0) return before it, so a clean release never writes it; the -n check-only mode never does.
 * Word = (the last job's epoch << 32) | (TP3P_AB_* << 8) | 1, release-stored into Seg-I reserved_od287[0] (layout v27 unchanged; this thread is its one writer after tp3_prod_init
 * cleared it). RT acquire-loads it in x3_drive_glue and acts at rest with moves still queued, in that epoch or a later one (with TP3_SEGI_PWORD_SCOPED, in that epoch only): the existing drive FAULT route (one ERR line,
 * FAULT at rest, plannerFault), so the program ends with a named error instead of waiting silently.
 *  B ( B): the word is written only for an unlanded job with a nonzero abort reason. A reason-0 close writes nothing, and so does a job whose LAND entry was
 * published (result.land == 1) unless its reason is of the operator-cancel class (a cancelled job never reached LAND: the same rule as jobrec_put's p->land). */
/* TP3P_HOOK_BEGIN (the one text ctl_prod_refuse.c compiles; keep the two markers) */
/* The one release store into Seg-I reserved_od287[0] (the producer thread is its one writer). */
static void word_store(uint64_t w)
{
    __atomic_store_n(&segi->reserved_od287[0], w, __ATOMIC_RELEASE);
}

static void terminal_word(int why)
{
    if (nofeed_mode || !segi) return;
    if (why == 0) return;   /* every nonzero abort on this close writes the word */
    word_store(((uint64_t)hjob.j.epoch << 32) | ((uint64_t)((unsigned)why & 0xffu) << 8) | 1u);
}

/*  (Class 3, stock rung 2): a planner hook refusal ends the program with RT's existing named abort instead of a silent hang. The planner thread (tp3planner.c gw_refuse) calls
 * tp3_prod_hook_closed ONCE per refusal; it only stores the packed word into hook_req (one compare-exchange, no lock, no allocation). The producer thread, once per 1 ms pass, copies it into
 * reserved_od287[0] when job_state == 0 (no job posted or running: a running job first reaches its stored stop and re-arms), so this thread stays the ONLY writer of that word.
 * Word (layout v27 unchanged; tp3mod.c x3_drive_glue):
 *   (epoch << 32) | ((iseq & 0xFFFF) << 16) | ((why & 0xFF) << 8) | ((site & 0xF) << 4) | TP3_SEGI_PWORD_SCOPED | 1,  why = TP3P_AB_HOOK (15). For epoch 5, move 3, site 1: 0x0000000500030F13.
 * The word counts in its own program epoch only. tp3_prod_hook_clear (the planner thread, a higher epoch reopens the hook for the next program) drops hook_req; this thread compares the pending word
 * with the hook word it stored last and clears or replaces only that one, again only when job_state == 0. */
static _Atomic uint64_t hook_req;       /* 0 = none; planner thread CAS 0 -> word (first refusal only) or store 0 (reopen); producer thread loads */
static uint64_t hook_pub;               /* producer thread only: the hook word this thread stored last (0 = none) */

void tp3_prod_hook_closed(uint64_t epoch, unsigned site, uint64_t iseq)
{
    uint64_t none = 0u;
    uint64_t w = (epoch << 32) | ((iseq & 0xFFFFu) << 16) | ((uint64_t)((unsigned)TP3P_AB_HOOK & 0xFFu) << 8) | ((uint64_t)(site & 0xFu) << 4) | TP3_SEGI_PWORD_SCOPED | 1u;
    atomic_compare_exchange_strong_explicit(&hook_req, &none, w, memory_order_release, memory_order_relaxed);
}

void tp3_prod_hook_clear(uint64_t new_epoch)
{
    uint64_t w = atomic_load_explicit(&hook_req, memory_order_acquire);
    if (w == 0u || (w >> 32) >= (new_epoch & 0xFFFFFFFFu)) return;     /* nothing closed, or not a higher epoch: fail closed, keep the refusal */
    atomic_store_explicit(&hook_req, 0u, memory_order_release);
}

/* the producer thread, once per pass (prod_thread, next to nap_ns). Nothing happens while a job is posted, filling, running or done (job_state != 0). A request that arrives behind this sample
 * differs from hook_pub on a later pass */
static void hook_pass(void)
{
    uint64_t w;
    if (nofeed_mode || !segi) return;
    if (atomic_load_explicit(&job_state, memory_order_acquire) != 0) return;
    w = atomic_load_explicit(&hook_req, memory_order_acquire);
    if (w == hook_pub) return;
    if (w == 0u) {
        if (__atomic_load_n(&segi->reserved_od287[0], __ATOMIC_RELAXED) == hook_pub) word_store(0u);
        fprintf(TP3G_ERR, "tp3_prod: TP3_LOG hook reopened: Seg-I reserved_od287[0] cleared to 0\n");
    } else {
        word_store(w);
        fprintf(TP3G_ERR, "tp3_prod: TP3_LOG hook refused: site tp3_prod.c:%d planner site %u epoch %llu iseq %llu why %u (TP3P_AB_HOOK) word 0x%016llx stored in Seg-I reserved_od287[0]\n",
                __LINE__, (unsigned)((w >> 4) & 0xFu), (unsigned long long)(w >> 32), (unsigned long long)((w >> 16) & 0xFFFFu), (unsigned)((w >> 8) & 0xFFu), (unsigned long long)w);
    }
    hook_pub = w;
}

/* the job-record cap. A clean, landed job that finds njob at TP3P_JOBREC_MAX cannot re-arm (job_slot), so the slot closes for ever with abort_why 0; terminal_word(0) would
 * write nothing and RT would wait silently. Returns TP3P_AB_CAP then (one log line), else 0. */
static int job_cap_why(void)
{
    if (nofeed_mode || result.abort_why != 0 || result.land != 1 || njob < (int)TP3P_JOBREC_MAX) return 0;
    fprintf(TP3G_ERR, "tp3_prod: TP3_LOG job record cap reached: site tp3_prod.c:%d jobs %d cap %u why %d (TP3P_AB_CAP), the slot closes and the terminal word is written\n",
            __LINE__, njob, (unsigned)TP3P_JOBREC_MAX, (int)TP3P_AB_CAP);
    return TP3P_AB_CAP;
}

/* the close-for-ever word of job_slot: the job's own abort reason, or TP3P_AB_CAP when only the cap closes the slot */
static void job_close_word(void)
{
    terminal_word(result.abort_why != 0 ? result.abort_why : job_cap_why());
}
/* TP3P_HOOK_END */

/* edge (b) of the slot life cycle (see the comment above jobrec_t). Called by job_slot on the producer thread after jobrec_put, with job_state still 2
 * (running), so tp3_prod_ready is 0 and the planner's CAS 0 -> 4 cannot write the slot while this waits. Returns 1 after the release store of job_state 0
 * (finished stays 0); 0 = the caller closes the slot as before (3, finished 1).
 * Not eligible at once (0, no wait; one sample and the same line): a reason behind which this process cannot go on (job_failed), the -n mode, an I/O failure,
 * a failed tentative generation, or no receipt room. Eligible: a bounded wait (beat; TP3P_NAP_NS polls; TP3P_WAIT_NS without progress of RT position, X1 completion,
 * checker consumption, rt_epoch or xe; quit ends it at once) for all five conditions together, after the old keyed receipt handshake drained (wait_receipts, its own
 * PIN-anchored bound). Every read of the old job (hjob, run, result, jobrec) happens before the release store; the one success line is formatted before it and written
 * after it from a local buffer. Miss mask, one bit per part in source order: 0 reason not EPOCH / classified ABORT 1 -n mode 2 I/O 3 tentative generation failed
 * 4 no receipt room; 5 rt_epoch <= job epoch; 6 no publication of this job owed (ret 0: no sid to retire) 7 x4_abandon != ret 8 x4_abandon_ack != ret;
 * 9 xe_now >> 32 != rt_epoch (or the old xe still live) 10 no coherent X4 report of the current xe 11 that report's X2 state is not NOSTREAM; 12 the receipt of this
 * job is not jobrec[njob - 1]; 13 keyed receipts still outstanding; 14 quit
 * bit 9 = xe_now >> 32 != rt_epoch or <= the JOB's epoch (a run->xe that already names the newer epoch no longer blocks); bit 12 also when the
 * stored receipt's land is not 0 (jobrec_put stores land 0 for the cancel class); the line keeps every  word in its order and appends own (x4_pub_own),
 * rec_land, rec_abort (the stored receipt) and limit_ns (TP3P_CANCEL_TOTAL_NS); a gate miss (bits 0-4) prints it after one sample, with no wait.
 * then x4_site, the tp3_prod.c line of the TP3P_AB_X4 return that produced the reason (X4_AT; 0 for any other reason).
 * condition 3 by producer ownership: bits 6, 7 and 8 apply only to a job that drew a publication sid (x4_pub_own != 0).
 * the sid owed is ret: the sid the run names (pub); when it names none (a recovery run waiting for release after a restart), the sid retired at the last
 * restart (x4_rest_sid), only while no sid was drawn since (x4_pub_own == x4_rest_own). Bit 6 means ret 0; 7 / 8 ask ret's exact retirement (a late ack is waited
 * for). The line appends ret last. A job with x4_pub_own 0 (cancelled in rearm, in x4_snapshot before
 * publication:, or at the run_section_job entry) issued no publication and opened no checker claim: nothing to retire, bits 6 / 7 / 8 stay 0 and pub prints 0. The
 * count is the producer thread's own, zeroed per job by job_slot, so it is not a missing observation of a shared word and not the word of another job's run (in rearm,
 * run is still the previous job's run). A count of 0 with a run that names this job's sid is a contradiction: bit 6. Absolute total bound: TP3P_CANCEL_TOTAL_NS
 * from entry, wait_receipts included (its own bound ends TP3P_WAIT_NS after a PIN taken before entry), on top of the TP3P_WAIT_NS no-progress rule; a test bound, no
 * production claim. Slot ownership until the release store: job_state stays 2 (job_slot's entry store), tp3_prod_ready is 0 and the planner's CAS 0 -> 4 cannot
 * run; the producer thread is the only writer of hjob, run, result, jobrec, x4_abort_at, x4_pub_own, x4_rest_sid and x4_rest_own. Release: result.abort_why is set to 0 BEFORE
 * the release store, so a run that ends here writes P.stat rc 0 and P.id abort_why 0 without the 0x040 veto; jobrec[njob - 1] keeps the cancel reason and land 0;
 * result.land and every other word, pilot_io (0 here, bit 2) and the other veto causes are unchanged.
 * A job that has failed on this side (job_failed) is eligible too. It waits for a newer program epoch without a time bound (heartbeat and quit as ever), then the same proofs under the same
 * bounds; released, its epoch-scoped closing word is cleared first; refused, the slot closes with the permanent word */
#define TP3P_CANCEL_TOTAL_NS (2 * TP3P_WAIT_NS)    /* the receipt bound plus one no-progress window; a TEST bound derived from TP3P_WAIT_NS, no production claim */
static int cancel_release(int io)
{
    const run_t *r = run;
    const uint64_t jsid = hjob.j.sid, jep = hjob.j.epoch, oxe = r ? r->xe : 0u;
    const uint64_t pub = (r && r->x4id[1] == jsid) ? r->sid : 0u;      /* this job's own publication (x4_snapshot sets x4id[1] = j->sid with r->sid); none otherwise */
    const uint64_t own = x4_pub_own;    /* the publication sids this job drew (producer-owned; 0 = none issued, no checker claim) */
    const uint64_t ret = pub ? pub : (own == x4_rest_own ? x4_rest_sid : 0u);   /* the publication whose retirement is owed */
    const unsigned jk = hjob.j.k;
    const int why = result.abort_why;
    const int lost = job_failed(why);
    uint64_t w[TP3_X4R_END + 1] = { 0u }, rte = 0u, xn = 0u, ab = 0u, ack = 0u, rxe = 0u, rst = 0u, rtick = 0u, sb0, xd0, cs0, e0, x0;
    uint32_t miss = 0u, gate;
    const long long w0 = now_clk(CLOCK_MONOTONIC);      /* the printed times; the bounds below run on realtime's clock */
    long long t0 = rt_ns(), last = t0, now = t0;
    char line[1024];                    /* room for the four appended fields */
    int n;
    miss |= (uint32_t)!(cancel_class(why) || lost) << 0;     /* the class the receipt used for its land (same predicate as the notes), or a job that has failed */
    miss |= release_vetoes(io);
    gate = miss;                        /* a gate miss still closes at once (no wait), after ONE sample of the compared words and the same line */
    sb0 = atomic_load_explicit(&segi->rt_s_bits, memory_order_relaxed);
    xd0 = atomic_load_explicit(&segi->x1_done, memory_order_relaxed);
    cs0 = atomic_load_explicit(&segc->steps.cons, memory_order_relaxed);
    e0 = atomic_load_explicit(&segi->rt_epoch, memory_order_acquire);
    x0 = xe_now();
    for (;;) {
        uint64_t sb, xd, cs;
        int rep;
        beat();
        miss &= 1u << 3 | gate;
        if (atomic_load_explicit(&quit_flag, memory_order_relaxed)) {
            miss |= 1u << 14;
        }
        rte = atomic_load_explicit(&segi->rt_epoch, memory_order_acquire);
        xn = xe_now();
        ab = atomic_load_explicit(&segc->steps.x4_abandon, memory_order_acquire);
        ack = atomic_load_explicit(&segc->steps.x4_abandon_ack, memory_order_acquire);
        rep = x4_rep_read(w);
        rxe = rep == 0 ? w[TP3_X4R_XE] : 0u;
        rst = rep == 0 ? w[TP3_X4R_PLAY_ST] : 0u;
        rtick = rep == 0 ? w[TP3_X4R_TICK] : 0u;
        miss |= (uint32_t)!(rte > jep) << 5;
        if (own != 0u) {                /* a real publication of this job: its exact retirement, as the notes */
            miss |= (uint32_t)(ret == 0u) << 6 | (uint32_t)(ab != ret || ret == 0u) << 7 | (uint32_t)(ack != ret || ret == 0u) << 8;
        } else {                        /* none drawn: condition 3 holds by producer ownership; a run naming this job's sid contradicts it */
            miss |= (uint32_t)(pub != 0u) << 6;
        }
        miss |= (uint32_t)((xn >> 32) != rte || (xn >> 32) <= jep) << 9;     /* an xe of an epoch newer than the JOB, not "differs from run->xe" */
        miss |= (uint32_t)(rep != 0 || rxe != xn) << 10;
        miss |= (uint32_t)(rep != 0 || rxe != xn || (rst & 0xFFu) != (uint64_t)TP3_X2_ST_NOSTREAM) << 11;
        miss |= (uint32_t)!(njob > 0 && jr_at(njob - 1)->sid == jsid && jr_at(njob - 1)->epoch == jep && jr_at(njob - 1)->abort_why == why &&
                            jr_at(njob - 1)->land == 0) << 12;      /* and the stored receipt says land 0 */
        if (!miss) {
            break;
        }
        now = rt_ns();
        if ((((x4_abort_at.st >> 8) & 255u) == TP3_X3_ST_FAULT || lost) && !(rte > jep)) {   /* nor has the Stop behind a job that has failed; quit still ends it */
            t0 = last = now;            /* a fault: the operator's abort has no time limit */
        }
        if (gate || (miss & (1u << 3 | 1u << 6 | 1u << 13 | 1u << 14)) != 0u) {
            break;                      /* cannot heal by waiting: a gate miss (one sample), a failed tentative generation, no publication sid, keyed receipts
                                         * timed out, or quit */
        }
        if (now - t0 > TP3P_CANCEL_TOTAL_NS) {
            break;                      /* the absolute total bound from entry (receipt handling included), whatever progress RT shows */
        }
        sb = atomic_load_explicit(&segi->rt_s_bits, memory_order_relaxed);
        xd = atomic_load_explicit(&segi->x1_done, memory_order_relaxed);
        cs = atomic_load_explicit(&segc->steps.cons, memory_order_relaxed);
        if (sb != sb0 || xd != xd0 || cs != cs0 || rte != e0 || xn != x0) {
            sb0 = sb;
            xd0 = xd;
            cs0 = cs;
            e0 = rte;
            x0 = xn;
            last = now;
        } else if (now - last > TP3P_WAIT_NS) {
            break;
        }
        nap_ns(TP3P_NAP_NS);
    }
    now = rt_ns();
    n = snprintf(line, sizeof line,
                 "tp3_prod: TP3_LOG cancel release %s site tp3_prod.c:cancel_release miss 0x%04x abort %d x4_abort sid %#llx flags %#llx st %#llx tick %llu job "
                 "k %u sid %#llx epoch %llu pub %#llx abandon %#llx ack %#llx rt_epoch %llu xe_old %#llx xe_now %#llx rep_xe %#llx rep_st %#llx rep_tick %llu "
                 "njob %d rec_sid %#llx t_ns %lld waited_ns %lld own %llu rec_land %d rec_abort %d limit_ns %lld x4_site %d ret %#llx rt_waited_ns %lld\n",
                 miss ? "REFUSED, slot closed" : "done, slot empty", (unsigned)miss, why, (unsigned long long)x4_abort_at.sid,
                 (unsigned long long)x4_abort_at.flags, (unsigned long long)x4_abort_at.st, (unsigned long long)x4_abort_at.tick,
                 jk, (unsigned long long)jsid, (unsigned long long)jep, (unsigned long long)pub, (unsigned long long)ab, (unsigned long long)ack,
                 (unsigned long long)rte, (unsigned long long)oxe, (unsigned long long)xn, (unsigned long long)rxe, (unsigned long long)rst, (unsigned long long)rtick,
                 njob, (unsigned long long)(njob > 0 ? jr_at(njob - 1)->sid : 0u), now_clk(CLOCK_MONOTONIC), now_clk(CLOCK_MONOTONIC) - w0,
                 (unsigned long long)own, njob > 0 ? jr_at(njob - 1)->land : -1, njob > 0 ? jr_at(njob - 1)->abort_why : -1, (long long)TP3P_CANCEL_TOTAL_NS,
                 why == TP3P_AB_X4 && r ? r->x4_site : 0,    /* the source line of the return that produced the reason */
                 (unsigned long long)ret, now - t0);
    if (miss) {
        fputs(line, TP3G_ERR);
        return 0;                       /* gate miss / timeout / shutdown / cannot heal: closed as (c) by the caller, with this line */
    }
    if (lost) word_store(0u);           /* proved: this job's own scoped closing word goes before the slot is free (realtime ignores it in the new epoch already) */
    rel_njob = njob;                    /* the stored receipt jobrec[njob - 1] ended by a released operator cancel (chain_ok's fresh start may follow it) */
    result.abort_why = 0;               /* a released operator cancel is a clean run status (P.stat rc 0, no P.id 0x040); the receipt above keeps the reason */
    atomic_store_explicit(&job_state, 0, memory_order_release);          /* edge (b): the planner may copy the next closed job (CAS 0 -> 4); finished stays 0 */
    if (n > 0) {
        fputs(line, TP3G_ERR);            /* local buffer only: no old-job word is read after the release */
    }
    return 1;
}

/* the posted n-row job, on the producer thread (job_state 1 seen with job_kind 2). The -g branch of prod_thread, step for step: the one drive load
 * (TP3P_AB_DRIVE, nothing generated or written), in -n OUT.rows (the copied job, tp3g_ho_write_rows) in place of OUT.row and the exclusive stream / branch
 * files, then run_section_job, the close checks, pilot_io, done */
/* a section realtime plays itself (a thread: its place follows the spindle). Its cells go out, so that realtime can compare its table (the thread starts only behind that: C12); no step is calculated. Then this thread
 * waits, beating, for the rest realtime reports where the section ends (tp3_x3_take_back). No time limit: the spindle decides. 0 = there; else a TP3P_AB_* reason */
static int own_job(run_t *r, const tp3g_ho_job *j)
{
    jobrec_t me;
    x3land_t at;
    int why;
    run_reset(r);
    r->publish = 1;
    r->epoch = j->epoch;
    r->cfg = j->cfg_id;
    r->sid = j->sid;
    r->row = j->rows[j->n - 1];
    r->cells = (const unsigned char (*)[TP3G_CELL_BYTES])hjob.cells;
    r->ncells = hjob.ncells;
    r->chunk_prod = hjob.chunk_prod;
    if (j->epoch != x4_pser_ep) {
        x4_pser_ep = j->epoch;
        x4_pser_next = 0u;
    }
    x4_pser_next++;                     /* this job sends no publication, its number is used up all the same: those of the jobs behind it stay at or above their place in the epoch (x4_snapshot; the checker: p < k) */
    why = run_flux_take(r);
    if (!why && run_want_set && r->xe != run_want_xe) why = TP3P_AB_EPOCH;     /* only in the stream epoch realtime opened for this job */
    if (!why) why = put_cells_job(r);
    memset(&me, 0, sizeof me);
    me.xe = r->xe;
    me.rest_x = j->s_end;
    fprintf(TP3G_ERR, "tp3_prod: section sid %llu iseq %llu..%llu is played by realtime itself (a thread): %d cells out, end %.9f, why %d\n", (unsigned long long)r->sid, (unsigned long long)j->iseq_first,
            (unsigned long long)j->iseq_last, r->ncells, j->s_end, why);
    while (!why) {
        int there;
        beat();
        why = alive(r);
        if (why) break;
        there = x3_land_rest(&me, last_req_rs, &at);
        if (there > 0) {
            fprintf(TP3G_ERR, "tp3_prod: section sid %llu: realtime stands at its end\n", (unsigned long long)r->sid);
            return 0;
        }
        if (there < 0) why = TP3P_AB_REARM;     /* realtime is in FAULT, or stands at an end that is not this one */
        else nap_ns(TP3P_NAP_NS);
    }
    fprintf(TP3G_ERR, "tp3_prod: section sid %llu ended without realtime at its end, why %d\n", (unsigned long long)r->sid, why);
    return why;
}

static void job_slot(void)
{
    FILE *fs = 0, *fb = 0;
    int io = 0, go = 1, stage = 0;
    uint64_t xreq = 0u, rt_rs = 0u, ack_xe = 0u;
    x3land_t lr = { 0u, 0u, 0u, 0u, 0u };   /* the coherent LAND receipt that authorized this job's +1 (zero for job 0) */
    const int jr_why = jr_room();       /* hold while the receipt ring is full; TP3P_AB_IO / _QUIT ends this job, its receipt takes the spare slot */
    dry_say(0); atomic_store_explicit(&job_state, 2, memory_order_release);        /* in this order (tp3_prod_dry): the sign of the job before is down when this one runs */
    memset(&result, 0, sizeof result);
    memset(&x4_abort_at, 0, sizeof x4_abort_at);   /* the classified ABORT origin is per job */
    x4_pub_own = 0u; x4_rest_sid = 0u; x4_rest_own = 0u;    /* per job, before rearm and run_section_job can draw a publication sid for it */
    if (jr_why) {
        result.abort_why = jr_why;
        tp3_prod_event(TP3P_EV_ABORT, (uint64_t)jr_why, 0u, 0u);
        go = 0;
    } else if (njob == 0 ? !drive_ok() : !(drive_seen && (drive_word & 1u) != 0u)) {     /* the ONE admission load also covers later jobs; never a second sample */
        result.abort_why = TP3P_AB_DRIVE;
        tp3_prod_event(TP3P_EV_ABORT, (uint64_t)TP3P_AB_DRIVE, 0u, 0u);
        go = 0;
    } else if (!chain_ok(&hjob.j) || (nofeed_mode && njob > 0)) {      /* exact successor only; -n stays one section per run */
        result.abort_why = TP3P_AB_CHAIN;
        tp3_prod_event(TP3P_EV_ABORT, (uint64_t)TP3P_AB_CHAIN, 0u, 0u);
        chain_diag(&hjob.j);            /* the permanent compared-word line (after the decision) */
        go = 0;
    } else if (hjob.j.k > 0) {          /* job k > 0 runs only in the stream epoch RT opened for it after the previous job's LAND rest and full drain */
        int why = rearm(jr_at(njob - 1), &xreq, &rt_rs, &ack_xe, &stage, &lr);
        if (why) {
            result.abort_why = why;
            tp3_prod_event(TP3P_EV_ABORT, (uint64_t)why, (uint64_t)stage, rt_rs);   /* the stage (1 .. 4) and the bound rest_seq in the event */
            go = 0;
        } else {
            run_want_xe = ack_xe;       /* run_section_job publishes only in exactly this acked stream epoch */
            run_want_set = 1;
        }
    } else if (nofeed_mode) {
        FILE *fr;
        fr = open_new(".rows", 0);      /* the exact TP3ROWS1 file of the copied job, BEFORE the twin can run; exclusive, never truncated */
        if (!fr || tp3g_ho_write_rows(fr, &hjob.j) != TP3G_HO_OK) {
            io = 1;
        }
        if (fr && close_chk(fr)) {
            io = 1;
        }
        fs = open_new(".stream", 0);
        fb = open_new(".branch", 0);
        if (!fs || !fb) {
            io = 1;
        }
        if (io) {
            result.abort_why = TP3P_AB_IO;
            tp3_prod_event(TP3P_EV_ABORT, (uint64_t)TP3P_AB_IO, 0u, 0u);
            go = 0;
        }
    }
    if (go && hjob.j.own) {             /* realtime plays this one itself */
        run = &parent->r;
        result.abort_why = own_job(run, &hjob.j);
        result.land = !result.abort_why;
        if (result.abort_why) tp3_prod_event(TP3P_EV_ABORT, (uint64_t)result.abort_why, 0u, 0u);
        else tp3_prod_event(TP3P_EV_END, 0u, 0u, 1u);
        go = 0;
    }
    if (go) {
        uint64_t prior_sid = 0;
        long cells_sent = 0;
        int recover = 0;
        held.latch = 0;
        held.late = 0;
        if (late_rec.served) late_rec.latch = 0;    /* served, its takeover just not observed */
        do {
            run = &parent->r;
            adopted_sid = 0;
            refold_cut = 0;
            run_section_job(parent, &hjob.j, (const unsigned char (*)[TP3G_CELL_BYTES])hjob.cells,
                            hjob.ncells, hjob.chunk_prod, !nofeed_mode, 0, recover, prior_sid, fs, fb, &result);
            /* An unpinned held batch never outlives its parent's run. */
            if (spare->state == PRIVATE_BATCH) finish_private(0);
            cells_sent += run->cells_pub;
            /* one pass per promotion. The superseded run has returned
             * (its generation is idle), so the roles swap; a superseded run is
             * never abandoned and its outcome is not the job's. */
            while (adopted_sid && !gen_failed()) {
                const uint64_t sid = adopted_sid;
                generation *old = parent;
                parent = spare;
                spare = old;
                run = &parent->r;
                adopted_sid = 0;
                refold_cut = 0;
                drive_parent();
                if (adopted_sid) continue;
                if (spare->state == PRIVATE_BATCH) finish_private(0);
                result = parent->outcome;
                if (!result.abort_why && (run->sid != sid ||
                    (!run->restart_wait && !run->land && !run->zero_end)))
                    result.abort_why = TP3P_AB_GEN;
                if (!result.abort_why && !run->restart_wait) {
                    run->refilled = 1;          /* everything is published */
                    result.abort_why = wait_terminal_land(run);
                    if (adopted_sid) continue;
                }
                if (spare->state == PRIVATE_BATCH) finish_private(0);
                if (run->restart_wait || result.abort_why)
                    atomic_store_explicit(&segc->steps.x4_abandon, run->sid, memory_order_release);
                if (!run->restart_wait) {
                    if (result.abort_why)
                        tp3_prod_event(TP3P_EV_ABORT, result.abort_why, run->entries, result.rows);
                    else
                        tp3_prod_event(TP3P_EV_END, run->entries, result.windows, run->land);
                }
            }
            if (gen_failed()) {
                if (!result.abort_why) result.abort_why = TP3P_AB_GEN;
                break;
            }
            if (run->restart_wait) {
                recover = run->restart_wait == 2 || run->recover;
                prior_sid = run->sid;
                run_want_xe = run->xe;
                run_want_set = 1;
                if (run->sid != 0u) {   /* the sid this restart retired, owed by cancel_release until the next draw */
                    x4_rest_sid = run->sid;
                    x4_rest_own = x4_pub_own;
                }
            }
        } while (run->restart_wait);
        run->cells_pub = cells_sent;
        records_job_end();
        if (held.latch) {       /* the job ended before this value could be served */
            held_log("not-served-job-ended", held.latch, held.latch_tick, held.admit_tick, 0, 0, held.first, HOLD_NONE);
            if (!late_rec.latch) {                  /* carried to the next job */
                late_rec.latch = held.latch;
                late_rec.raw_tick = held.latch_tick;
                late_rec.served = 0;
            }
            held.latch = 0;
            held.late = 0;
        }
    }
    if (fs && close_chk(fs)) io = 1;
    if (fb && close_chk(fb)) io = 1;
    pilot_io = io;
    if (go && io && !result.abort_why) {
        result.abort_why = TP3P_AB_IO;
        tp3_prod_event(TP3P_EV_ABORT, (uint64_t)TP3P_AB_IO, 0u, 0u);
    }
    run_want_set = 0;
    jobrec_put(&hjob.j, xreq, rt_rs, ack_xe, stage, &lr);   /* the immutable per-job receipt, BEFORE the slot can be refilled */
    if (!nofeed_mode && !result.abort_why && result.land == 1 && njob < (int)TP3P_JOBREC_MAX) {
        atomic_store_explicit(&job_state, 0, memory_order_release);      /* re-armed: the planner may copy the next closed job (CAS 0 -> 4); finished stays 0 */
        return;
    }
    if (job_failed(result.abort_why) && !release_vetoes(io)) {
        /* said and published now, not only when the slot closes: realtime ends the program at once if moves are queued. The slot stays taken until cancel_release has its proofs; a refused
         * release closes it with the permanent word as before */
        const uint64_t pub = run && run->x4id[1] == hjob.j.sid ? run->sid : 0u;    /* run can still be that of the job before */
        if (pub) atomic_store_explicit(&segc->steps.x4_abandon, pub, memory_order_release);     /* withdrawn here for every failed job, whatever place has found it: cancel_release waits for the answer (asked twice is asked once) */
        fprintf(TP3G_ERR, "tp3_prod: TP3_LOG the motion of move %llu..%llu ended short (reason %d, tp3_prod.c:%d, publication %#llx, epoch %llu); Stop ends the program, then the next one runs\n",
                (unsigned long long)hjob.j.iseq_first, (unsigned long long)hjob.j.iseq_last, result.abort_why, pub && result.abort_why == TP3P_AB_X4 ? run->x4_site : 0, (unsigned long long)pub, (unsigned long long)hjob.j.epoch);
        word_store(((uint64_t)hjob.j.epoch << 32) | ((uint64_t)((unsigned)result.abort_why & 0xffu) << 8) | TP3_SEGI_PWORD_SCOPED | 1u);
    }
    if (cancel_release(io)) {
        return;                         /* edge (b): an operator cancel, released after all five conditions; finished stays 0 */
    }
    job_close_word();                   /* C: the slot closes for ever below: tell RT before the close (TP3P_AB_CAP when the job cap alone closes it) */
    atomic_store_explicit(&job_state, 3, memory_order_release);
    atomic_store_explicit(&finished, 1, memory_order_release);
}

static void *prod_thread(void *arg)
{
    (void)arg;
#ifdef __linux__
    (void)pthread_setname_np(pthread_self(), "tp3_prod");   /* point 3: the launcher selects the producer by this name */
#endif
    if (tp3_prod_prio) {                /* the planner has asked for its priority itself: this thread one above the others */
        struct sched_param sp = { .sched_priority = tp3_prod_prio };
        const int e = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
        if (e != 0) fprintf(stderr, "tp3_prod: realtime priority %d refused (%s): the calculating thread keeps that of the others\n", tp3_prod_prio, strerror(e));
    }
    if (!nofeed_mode) msg_open();       /* from here on this thread writes no log file; without a feed there is no log thread */
    while (!atomic_load_explicit(&quit_flag, memory_order_acquire)) {
        beat();
        if (atomic_load_explicit(&job_state, memory_order_acquire) == 1 && job_kind == 2) {
            job_slot();                         /* the n-row job; job_kind is 0 on the -g path, which takes the branch below unchanged */
        } else if (atomic_load_explicit(&job_state, memory_order_acquire) == 1) {
            FILE *fs = 0, *fb = 0;
            int io = 0, go = 1;
            atomic_store_explicit(&job_state, 2, memory_order_relaxed);
            memset(&result, 0, sizeof result);
            if (!drive_ok()) {                  /* post-chunk CLASSIFICATION from the one rt_drive load (bit 0 = x3_drive), not a motion gate; nothing is written or generated */
                result.abort_why = TP3P_AB_DRIVE;
                tp3_prod_event(TP3P_EV_ABORT, (uint64_t)TP3P_AB_DRIVE, 0u, 0u);
                go = 0;
            } else if (nofeed_mode) {
                FILE *fr;
                fr = open_new(".row", 0);       /* the exact row file, by the existing writer, BEFORE the twin can run. : exclusive, an existing file is never truncated */
                if (!fr || tp3g_intake_write_row(fr, &job.cell) != 0) {
                    io = 1;
                }
                if (fr && close_chk(fr)) {      /* ferror counts, not only the close */
                    io = 1;
                }
                fs = open_new(".stream", 0);
                fb = open_new(".branch", 0);
                if (!fs || !fb) {               /* sk_* writes only when the stream is open: a missing file would be silent otherwise */
                    io = 1;
                }
                if (io) {
                    result.abort_why = TP3P_AB_IO;
                    tp3_prod_event(TP3P_EV_ABORT, (uint64_t)TP3P_AB_IO, 0u, 0u);
                    go = 0;
                }
            }
            if (go) {
                run_section(&job.cell, nofeed_mode ? 0 : 1, fs, fb, &result);
            }
            if (fs && close_chk(fs)) io = 1;    /* a sticky write error (ferror) counts as well as a failed close */
            if (fb && close_chk(fb)) io = 1;
            pilot_io = io;                      /* kept apart from abort_why, an earlier abort reason must not hide a file that failed (OUT.id pilot_io, id_complete veto) */
            if (go && io && !result.abort_why) {
                result.abort_why = TP3P_AB_IO;  /* a stream or branch file that did not reach the disk: the check-only output is not evidence */
                tp3_prod_event(TP3P_EV_ABORT, (uint64_t)TP3P_AB_IO, 0u, 0u);
            }
            atomic_store_explicit(&job_state, 3, memory_order_release);
            atomic_store_explicit(&finished, 1, memory_order_release);
        }
        bt_flush();                         /* after the job, off the publish path (a job without batches too) */
        hook_pass();                        /* the planner's hook-refusal word and its reopen, once per pass, only with job_state 0 */
        nap_ns(1000000);
    }
    bt_flush(); msg_close();
    return 0;
}

/* ---- : RTFRESH.txt, the live-only fresh-RT witness (evidence only; read by pilot-reader.py load_rt_fresh,  FRESH_SEQ).
 * What it states, all read from the system and none of it set by a caller: the identity of the SysV segment that holds the MAPPED Seg-S (shmid from shmget on the exact
 * key TP3_SEG_S_KEY, which rtapi_shmem_new passes unchanged to shmget, uspace_common.h; checked against the inode of this process's own /proc/self/maps entry of the mapping
 * address, which the kernel sets to the shmid; size equal), its creator pid and its ctime from IPC_STAT, the start time (/proc field 22, clock ticks since boot) of that creator
 * and of this process, the sha256 of the installed tp3mod.so file named by TP3_PROD_RTMOD, and one relaxed load of each of the split words splw3 (TP3_SP_MISS) and splw11
 * (TP3_SP_LOGDROP) of Seg-S, taken last. tp3mod zeroes Seg-S at every load (tp3mod.c seg_new), so splw3 / splw11 equal to 0 here mean "none since the load that created this
 * segment" ONLY IF that load is the creator found here; the module-to-process link (maps dev:inode) and the pins stay with the external runner (root, outside this file).
 * rt_load_before_start is 1 only when the creator pid is a live process whose /proc/<pid>/comm is rtapi_app, is not this process, and whose start time is EARLIER than this
 * process's start time (same clock, same unit; the wall-clock ctime is NEVER compared with a start time, it is provenance in the token only). rt_fresh_complete is 1 only when every
 * step succeeded; any failure leaves 0 and the reader refuses the file (INVALID), it never becomes a PASS. NOTHING here refuses the start of the product, writes to Seg-S, or runs in
 * RT: it runs once at the end of a successful live init, before any section is posted (tp3_prod_post), so before the first moving stream work. The file is created exclusively (an
 * existing RTFRESH.txt is never overwritten); -n (check-only / private row mode) writes none. */
_Static_assert(TP3_SP_MISS == 3 && TP3_SP_LOGDROP == 11, "RTFRESH.txt names splw3 / splw11");

/* field 22 (starttime) of a /proc/<pid>/stat file: the comm field may hold spaces and ')', so the parse starts after the LAST ')'. 0 = ok, else -1 */
static int proc_start(const char *path, unsigned long long *out)
{
    char b[1024];
    char *q, *e;
    FILE *f = fopen(path, "r");
    size_t n;
    int k;
    unsigned long long v;
    if (!f) {
        return -1;
    }
    n = fread(b, 1, sizeof b - 1u, f);
    if (ferror(f)) {
        fclose(f);
        return -1;
    }
    fclose(f);
    b[n] = 0;
    q = strrchr(b, ')');
    if (!q) {
        return -1;
    }
    q++;                                /* field 3 (state) is the first field after the ')' */
    for (k = 3; k <= 22; k++) {
        while (*q == ' ') {
            q++;
        }
        if (!*q) {
            return -1;
        }
        if (k == 22) {
            break;
        }
        while (*q && *q != ' ') {
            q++;
        }
    }
    errno = 0;
    v = strtoull(q, &e, 10);
    if (e == q || errno != 0 || v == 0ull || (*e != ' ' && *e != '\n' && *e != 0)) {
        return -1;
    }
    *out = v;
    return 0;
}

/* 1 if /proc/<pid>/comm is exactly `want` (the kernel's 15-character name), else 0 */
static int proc_comm_is(long pid, const char *want)
{
    char p[64], b[64];
    size_t n;
    FILE *f;
    if (snprintf(p, sizeof p, "/proc/%ld/comm", pid) >= (int)sizeof p) {
        return 0;
    }
    f = fopen(p, "r");
    if (!f) {
        return 0;
    }
    if (!fgets(b, sizeof b, f)) {
        fclose(f);
        return 0;
    }
    fclose(f);
    n = strlen(b);
    if (n > 0u && b[n - 1u] == '\n') {
        b[n - 1u] = 0;
    }
    return strcmp(b, want) == 0;
}

/* the inode of the /SYSV<key> mapping that starts at `mp` in THIS process (the kernel sets it to the shmid of the segment: the link from the mapped address to the shmid). 0 = found, else -1 */
static int maps_shmid(const void *mp, unsigned long long *shmid)
{
    char line[512], path[300], want[32], perm[8];
    unsigned long long a, b, off, ino;
    unsigned dh, dl;
    int rc = -1;
    FILE *f = fopen("/proc/self/maps", "r");
    if (!f) {
        return -1;
    }
    snprintf(want, sizeof want, "/SYSV%08x", (unsigned)TP3_SEG_S_KEY);
    while (fgets(line, sizeof line, f)) {
        path[0] = 0;
        if (sscanf(line, "%llx-%llx %7s %llx %x:%x %llu %299s", &a, &b, perm, &off, &dh, &dl, &ino, path) < 8) {
            continue;
        }
        if (a == (unsigned long long)(uintptr_t)mp && strncmp(path, want, strlen(want)) == 0) {
            *shmid = ino;
            rc = 0;
            break;
        }
    }
    fclose(f);
    return rc;
}

static void rtfresh_write(void)
{
    const char *mod = getenv("TP3_PROD_RTMOD");     /* the absolute path of the installed tp3mod.so; the runner names it, the producer only hashes it */
    char tok[96], mh[65], p[1100], body[640], why[96], sp[64];
    struct shmid_ds ds;
    struct stat st;
    unsigned long long mid = 0ull, cs = 0ull, ps = 0ull, w3, w11;
    uint64_t mb = 0;
    const char *slash;
    FILE *f;
    long cpid;
    int sid, before = 0, ok = 1, n;
    memset(&ds, 0, sizeof ds);
    snprintf(tok, sizeof tok, "unresolved");        /* never a made-up token: a failed identity stays this word and the reader refuses it against the pin */
    memset(mh, '0', 64);
    mh[64] = 0;
    snprintf(why, sizeof why, "ok");
    /* 1. the segment identity, from the exact key, tied to the mapped address */
    sid = shmget((key_t)TP3_SEG_S_KEY, 0, 0);
    if (sid < 0 || shmctl(sid, IPC_STAT, &ds) != 0) {
        ok = 0;
        snprintf(why, sizeof why, "shmget or IPC_STAT of the Seg-S key failed (errno %d)", errno);
    } else if (ds.shm_segsz != sizeof(tp3_seg_s) || ds.shm_nattch < 1u) {
        ok = 0;
        snprintf(why, sizeof why, "the segment of the key is not this mapping (size or nattch)");
    } else if (maps_shmid(segs, &mid) != 0 || mid != (unsigned long long)sid) {
        ok = 0;
        snprintf(why, sizeof why, "/proc/self/maps does not tie the Seg-S mapping to that shmid");
    } else {
        /* 2. the creator: a live rtapi_app that is not this process and started earlier (clock ticks vs clock ticks) */
        cpid = (long)ds.shm_cpid;
        if (cpid <= 1 || cpid == (long)getpid() || snprintf(sp, sizeof sp, "/proc/%ld/stat", cpid) >= (int)sizeof sp
            || proc_start(sp, &cs) != 0 || proc_start("/proc/self/stat", &ps) != 0) {
            ok = 0;
            snprintf(why, sizeof why, "creator pid or start times not readable");
        } else {
            n = snprintf(tok, sizeof tok, "s%d.p%ld.b%llu.c%lld", sid, cpid, cs, (long long)ds.shm_ctime);
            if (n < 1 || n > 64) {
                ok = 0;
                snprintf(tok, sizeof tok, "unresolved");
                snprintf(why, sizeof why, "load token longer than 64");
            } else if (!proc_comm_is(cpid, "rtapi_app")) {
                ok = 0;
                snprintf(why, sizeof why, "creator is not rtapi_app");
            } else if (cs < ps) {
                before = 1;
            } else {
                ok = 0;
                snprintf(why, sizeof why, "creator started after this process");
            }
        }
    }
    /* 3. the installed module bytes */
    if (!mod || mod[0] != '/' || stat(mod, &st) != 0 || !S_ISREG(st.st_mode) || path_hash(mod, mh, &mb) != 0) {
        if (ok) {
            snprintf(why, sizeof why, "TP3_PROD_RTMOD missing, not absolute, not a regular file or not readable");
        }
        ok = 0;
        memset(mh, '0', 64);
        mh[64] = 0;
    }
    if (!before) {
        ok = 0;
    }
    /* 4. the two split words, last: the closest the nRT side gets to START (RT is their only writer; relaxed loads, as the END dump) */
    w3 = atomic_load_explicit(&segs->sst.w[TP3_SP_MISS], memory_order_relaxed);
    w11 = atomic_load_explicit(&segs->sst.w[TP3_SP_LOGDROP], memory_order_relaxed);
    n = snprintf(body, sizeof body,
                 "# tp3 rt fresh proof v1\nnonce %s\nrt_load_id %s\nrt_module_sha256 %s\nrt_load_before_start %d\nsplw3_at_start 0x%016llx\nsplw11_at_start 0x%016llx\nrt_fresh_complete %d\n",
                 nonce, tok, mh, before, w3, w11, ok);
    slash = strrchr(outp, '/');
    if (n < 1 || n >= (int)sizeof body || snprintf(p, sizeof p, "%.*sRTFRESH.txt", slash ? (int)(slash - outp + 1) : 0, outp) >= (int)sizeof p) {
        fprintf(TP3G_ERR, "tp3planner: -g: RTFRESH.txt not written (text or path too long); the fresh-RT proof is absent, the run goes on\n");
        return;
    }
    f = fopen(p, "wx");                 /* exclusive: an existing file is never overwritten or reused */
    if (!f) {
        fprintf(TP3G_ERR, "tp3planner: -g: RTFRESH.txt not created at %s (errno %d); the fresh-RT proof is absent, the run goes on\n", p, errno);
        return;
    }
    if (fwrite(body, 1, (size_t)n, f) != (size_t)n) {
        fclose(f);
        fprintf(TP3G_ERR, "tp3planner: -g: RTFRESH.txt write failed; the fresh-RT proof is invalid, the run goes on\n");
        return;
    }
    if (close_chk(f)) {
        fprintf(TP3G_ERR, "tp3planner: -g: RTFRESH.txt close failed; the fresh-RT proof is invalid, the run goes on\n");
        return;
    }
    fprintf(TP3G_ERR, "tp3planner: -g: RTFRESH.txt written, rt_fresh_complete %d (%s)\n", ok, why);
}

int tp3_prod_init(int comp_id, void *shm, void *segcp, const char *out, int nofeed)
{
    const tp3_seg_hdr *h;
    void *mp;
    x1f_keep();
    comp = comp_id;
    nofeed_mode = nofeed;
    live_mode = 1;
    ax_pin_prev = tp3_prod_axis_limits ? (tp3_prod_axis_limits() != 0) : -1;
    segi = shm;
    segc = segcp;
    outp[0] = 0;
    if (out && snprintf(outp, sizeof outp, "%s", out) >= (int)sizeof outp) {
        fprintf(TP3G_ERR, "tp3planner: -g: the output prefix is too long\n");
        return -1;
    }
    /* in pilot mode the writer's files and the run nonce are mandatory, live and -n alike; everything below is checked BEFORE a buffer, thread or file exists,
     * so a refused start leaves nothing behind (tp3_prod_stop writes nothing without the trace buffer) */
    if (!outp[0] && nofeed) {
        fprintf(TP3G_ERR, "tp3planner: -n needs TP3_PROD_OUT (the row files are its only output)\n");
        return -1;
    }
    if (outp[0] && nonce_take(getenv("TP3_PROD_NONCE")) != 0) {
        fprintf(TP3G_ERR, "tp3planner: -g needs TP3_PROD_NONCE: 1 to 64 characters of A-Z a-z 0-9 . _ - (the run nonce the runner pinned); refused\n");
        return -1;
    }
    if (sha_kat() != 0 || self_hash(build_hex) != 0) {
        fprintf(TP3G_ERR, "tp3planner: -g: cannot hash the running executable (/proc/self/exe) or the hash self-test failed; refused (no build identity, no evidence)\n");
        return -1;
    }
    if (outp[0] && prefix_fresh() != 0) {          /* a prefix that already holds any file of either mode is refused here, before any buffer, thread or file of this run exists */
        return -1;
    }
    if (!segi || !segc || alloc_bufs() != 0) {
        fprintf(TP3G_ERR, "tp3planner: -g: no segments or no memory for the producer\n");
        return -1;
    }
    seg_s_id = rtapi_shmem_new(TP3_SEG_S_KEY, comp_id, sizeof(tp3_seg_s));
    if (seg_s_id < 0 || rtapi_shmem_getptr(seg_s_id, &mp) < 0) {
        fprintf(TP3G_ERR, "tp3planner: -g: cannot map Seg-S (the stream epoch xe)\n");
        return -1;
    }
    h = mp;
    if (h->magic != TP3_SHM_MAGIC || h->version != TP3_SHM_VERSION || h->size != sizeof(tp3_seg_s) || h->which != TP3_SEG_S ||
        h->checked_writer != segi->h.checked_writer || h->checked_writer != segc->h.checked_writer) {
        fprintf(TP3G_ERR, "tp3planner: -g: Seg-S has another layout (magic %x version %u size %u)\n", h->magic, h->version, h->size);
        return -1;
    }
    segs = mp;
    srt = tp3_seg_s_rt_of(segs);
    t_hb = 0;
    if (!nofeed) {              /* the drain of the RT logs, files named as s0pub's OUT, OUT.x3p, OUT.spl (here OUT.x1l; outp is non-empty, tested above) */
        fo = open_new(".x1l", 1);       /* exclusive; an existing file fails here, never truncated */
        fpl = open_new(".x3p", 1);
        fsp = open_new(".spl", 1);
        if (!fo || !fpl || !fsp) {
            /* the files this call did create stay (own, new, empty, partial); the ones that exist were not touched. They are closed here, nothing was written to them */
            if (fo) { fclose(fo); fo = 0; }
            if (fpl) { fclose(fpl); fpl = 0; }
            if (fsp) { fclose(fsp); fsp = 0; }
            fprintf(TP3G_ERR, "tp3planner: -g: cannot create the drain files %s.x1l / .x3p / .spl (one of them exists or the directory is not writable); refused\n", outp);
            return -1;
        }
        fpr = open_new(".prod", 0);     /* the live trace stream, exclusive, opened before the drain thread exists; header = the unchanged V2 schema line, hashed */
        if (!fpr) {
            fclose(fo); fo = 0;
            fclose(fpl); fpl = 0;
            fclose(fsp); fsp = 0;
            fprintf(TP3G_ERR, "tp3planner: -g: cannot create the trace stream %s.prod (it exists or the directory is not writable); refused\n", outp);
            return -1;
        }
        {
            char hl[320];
            sha_init(&tr_sh);
            /* cppcheck-suppress uninitvar ; false: hl goes in as an address, and snprintf has filled it before put_hash is entered */
            put_hash(fpr, &tr_sh, &tr_bytes, &tr_io, hl, snprintf(hl, sizeof hl, "seq\tkind\ttick\tmono_ns\traw_ns\ta\tb\tc\n"));
        }
        if (pthread_create(&dthr, 0, drain_thread, 0) != 0) {
            fprintf(TP3G_ERR, "tp3planner: -g: cannot start the drain thread\n");
            return -1;
        }
        dthr_ok = 1;
        drain_on = 1;
    }
    if (!nofeed)                        /* C: a producer that attaches starts with no terminal word (a word of an earlier producer process is not this one's); before the producer thread exists, so its later store is ordered after this one (pthread_create) */
        __atomic_store_n(&segi->reserved_od287[0], 0u, __ATOMIC_RELEASE);
    qlog_prefault();                    /* ring pages are touched here, not on the publish path */
    pthread_attr_t attr;
    int custom_stack = product_role == TP3_ROLE_D2;
    if (custom_stack && pthread_attr_init(&attr)) return -1;
    int thread_error = custom_stack && pthread_attr_setstack(&attr, driver_stack, GEN_STACK_BYTES);
    if (!thread_error) thread_error = pthread_create(&thr, custom_stack ? &attr : NULL, prod_thread, NULL);
    if (custom_stack) pthread_attr_destroy(&attr);
    if (thread_error) {
        fprintf(TP3G_ERR, "tp3planner: -g: cannot start the producer thread\n");
        return -1;
    }
    thr_ok = 1;
    if (!tp3_prod_prio) {               /* no realtime priority (tp3planner.c): the same order in another way. The thread that is here prepares the way far ahead: it gets a tenth of the share of the calculating one and of the checker while they want the processor (on Linux the value belongs to the thread) */
        (void)setpriority(PRIO_PROCESS, 0, 10);
    }
    if (!nofeed && outp[0]) {
        rtfresh_write();                /* live only, evidence only, never a refusal; before any section is posted */
    }
    return 0;
}

int tp3_prod_post(const tp3g_icell *cell, uint64_t chunk_prod, uint64_t ev_chunk)
{
    int expect = 0;
    if (!thr_ok || !atomic_compare_exchange_strong_explicit(&job_state, &expect, 4, memory_order_acq_rel, memory_order_relaxed)) {
        return -1;
    }
    job.cell = *cell;
    job.chunk_prod = chunk_prod;
    job.ev_chunk = ev_chunk;
    tp3_prod_event(TP3P_EV_SEC_POST, chunk_prod, cell->cfg_id, cell->epoch);
    atomic_store_explicit(&job_state, 1, memory_order_release);          /* the copy above is visible to the producer's acquire load */
    return 0;
}

static void open_digest(int k)          /* one row of an open job into its running digest (planner thread, before the avail release) */
{
    const tp3g_row *w = &hjob.j.rows[TP3P_RH(k, k + 1)];
    hjob.bh_open = row_digest(hjob.bh_open, w, hjob.j.rowF[TP3P_RH(k, k + 1)]);
}
static uint64_t post_next; static int post_whole; static const uint64_t *post_rowq, *post_rowi; static const uint8_t *post_rowz;   /* its row metadata, copied inside the slot reservation */
/* see tp3_prod.h. Order: ARG, the live identity (SID), the slot (as tp3_prod_post: CAS 0 -> 4, else -1), the COPY, then tp3g_cells_of_job on the
 * copy (the whole validation of exactly the words the producer will use); a refusal empties the slot again and nothing is published or recorded. No allocation,
 * no wait, no stdio (the planner thread) */
int tp3_prod_post_job(const tp3g_ho_job *j, const tp3_rp_row *rowR, uint64_t chunk_prod, uint64_t ev_chunk)
{
    int expect = 0, rc, n = 0;
    if (!j) {
        return TP3P_JR_ARG;
    }
    if (j->epoch >= TP3G_HO_EPOCH_CAP || j->k > TP3G_HO_K_MAX || j->sid != tp3_job_encode((uint32_t)j->epoch, j->k)) {
        return TP3P_JR_SID;             /* not a posted job's identity (e.g. the file twin's sid 1 with epoch > 0): mixed identity, refused before use */
    }
    if (!thr_ok || !atomic_compare_exchange_strong_explicit(&job_state, &expect, 4, memory_order_acq_rel, memory_order_relaxed)) {
        return -1;
    }
    hjob.j = *j;
    hjob.rowR_on = 0;
    if (rowR) {                         /* the private bound, validated whole before anything is published: n finite words, each >= 1 */
        int q;
        for (q = 0; q < j->n && q < TP3G_SEC_ROWS; q++) {
            if (!(rowR[q].R >= 1.0) || !(rowR[q].R <= 1.7976931348623157e308)) {
                atomic_store_explicit(&job_state, 0, memory_order_release);      /* refused: the slot is empty again */
                return TP3P_JR_ARG;
            }
            hjob.rowR[q] = rowR[q];
        }
        hjob.rowR_on = j->n >= 1 && j->n <= TP3G_SEC_ROWS;
    }
    hjob.chunk_prod = chunk_prod;
    hjob.ev_chunk = ev_chunk;
    hjob.ncells = 0;
    rc = tp3g_cells_of_job(&hjob.j, hjob.cells, TP3G_CELLS_CAP, &n);
    if (rc != TP3G_CE_OK || n != hjob.j.n) {
        hjob.ncells = 0;
        atomic_store_explicit(&job_state, 0, memory_order_release);      /* refused: the slot is empty again, the producer never saw it */
        return TP3P_JR_CE_BASE + (rc != TP3G_CE_OK ? rc : TP3G_CE_CAP);
    }
    hjob.ncells = n;
    job_cell_mark = 0;
    job_kind = 2;
    hjob.open = post_rowq != NULL;
    hjob.nfinal = post_whole ? hjob.j.n : 0;
    if (hjob.open) { hjob.cq0 = chunk_prod - post_next;     /* the row metadata, inside the reservation, before the release; cq0 = the ring count of the epoch's first chunk */
        memcpy(hjob.rowq, post_rowq, (size_t)hjob.j.n * sizeof hjob.rowq[0]);
        memcpy(hjob.rowi, post_rowi, (size_t)hjob.j.n * sizeof hjob.rowi[0]);
        memcpy(hjob.rowz, post_rowz, (size_t)hjob.j.n * sizeof hjob.rowz[0]);
    } else {
        memset(hjob.rowz, 0, sizeof hjob.rowz);
    }
    atomic_store_explicit(&hjob.tail, 0, memory_order_relaxed);
    atomic_store_explicit(&hjob.fholder, 0, memory_order_relaxed);
    hjob.mrow = hjob.elast = hjob.cells_out = 0; hjob.taken = post_whole; hjob.ws1 = hjob.j.rows[hjob.j.n - 1].s1; hjob.wf = hjob.fr = hjob.nfc = 0u; hjob.fq = 0u;

    hjob.bh_open = 0xcbf29ce484222325ull ^ 0x4f50454eull;
    memset(hjob.og_g, 0, sizeof hjob.og_g);
    if (hjob.open)
        for (int q = 0; q < hjob.j.n; q++) { open_digest(q); head_digest(q); }
    hjob.bh_prod = hjob.bh_close = hjob.bh_open;        /* the producer starts from the posted prefix (handed over by the job_state release) */
    atomic_store_explicit(&hjob.avail, hjob.j.n, memory_order_relaxed);
    atomic_store_explicit(&hjob.closed, !hjob.open || post_whole, memory_order_relaxed);
    hjob.ev_post = tp3_prod_event(TP3P_EV_SEC_POST, chunk_prod, hjob.j.cfg_id, hjob.j.epoch);   /* the job receipt binds THIS SEC_POST event number */
    atomic_store_explicit(&job_state, 1, memory_order_release);          /* the copy, its cells and job_kind are visible to the producer's acquire load */
    return 0;
}

/*  (R-A): the open-prefix job. tp3_prod_post_open posts the rows the planner has so far (rowq / rowi = the chunk seq and the last move of each row, copied inside
 * the slot reservation); tp3_prod_append copies further rows beside them and then publishes the count (release); tp3_prod_close publishes the close after the last rows.
 * All three are the planner thread only, and the last two accept only the posted job, the exact contiguous frontier and a job not yet closed. The producer reads rows
 * below the published count only. 0 = accepted. */
int tp3_prod_post_open(const tp3g_ho_job *j, const tp3_rp_row *rowR, const uint64_t *rowq, const uint64_t *rowi, const uint8_t *rowz, uint64_t chunk_prod, uint64_t chunk_next, uint64_t ev_chunk, int whole)
{
    int rc;
    if (!j || !rowR || !rowq || !rowi || !rowz || j->n < 1 || j->n > TP3G_SEC_ROWS)
        return TP3P_JR_ARG;
    post_rowq = rowq; post_next = chunk_next; post_whole = whole;     /* whole: these are all rows, taken over and closed with the post; no append, no close follows */
    post_rowi = rowi;
    post_rowz = rowz;
    rc = tp3_prod_post_job(j, rowR, chunk_prod, ev_chunk);
    post_rowq = post_rowi = NULL; post_rowz = NULL; post_whole = 0;
    return rc;
}
static int open_job_is(uint64_t sid)
{
    return hjob.open && hjob.j.sid == sid && !atomic_load_explicit(&hjob.closed, memory_order_relaxed);
}
int tp3_prod_append(uint64_t sid, int from, int n, const tp3g_row *rows, const double *rowF, const tp3_rp_row *rowR, const uint64_t *rowq, const uint64_t *rowi, const uint8_t *rowz)
{
    int k;
    if (!open_job_is(sid))
        return 1;
    if (from != atomic_load_explicit(&hjob.avail, memory_order_relaxed))
        return 2;
    if (from < 1 || n < 1)
        return 3;
    if (from + n - atomic_load_explicit(&hjob.tail, memory_order_acquire) > TP3P_ROWCAP)
        return TP3P_APPEND_NOROOM;      /* its own value, not a refusal; all rows or none */
    for (k = from; k < from + n; k++) { /* rows / rowF / rowR / rowq / rowi are the planner's rings, the same mask */
        const unsigned q = TP3P_WM(k);
        hjob.j.rows[q] = rows[q];
        hjob.j.tab[q].s0 = rows[q].s0;
        hjob.j.tab[q].s1 = rows[q].s1;
        hjob.j.tab[q].V = rows[q].V;
        hjob.j.tab[q].A = rows[q].A;
        hjob.j.tab[q].J = rows[q].J;
        hjob.j.rowF[q] = rowF[q];
        hjob.rowR[q] = rowR[q];
        hjob.rowq[q] = rowq[q];
        hjob.rowi[q] = rowi[q];
        hjob.rowz[q] = rowz[q];
        open_digest(k);
    }
    atomic_store_explicit(&hjob.avail, from + n, memory_order_release);
    return 0;
}
int tp3_prod_close(uint64_t sid, int n)
{
    if (!open_job_is(sid))
        return 1;
    if (n != atomic_load_explicit(&hjob.avail, memory_order_relaxed))
        return 2;
    hjob.nfinal = n;
    hjob.bh_close = hjob.bh_open;       /* before the release store of closed */
    atomic_store_explicit(&hjob.closed, 1, memory_order_release);
    return 0;
}

/* (route_v 1): the planner's route counts at exit; written once by the planner's main thread before tp3_prod_stop, read by write_trace after the joins */
static uint64_t rt_closed, rt_posted, rt_queued, rt_nterm, rt_term_e, rt_last_iseq;
static int rt_reason, rt_set;
void tp3_prod_route(uint64_t closed, uint64_t posted, uint64_t queued, uint64_t nterm, uint64_t term_e, uint64_t last_iseq, int reason)
{
    rt_closed = closed; rt_posted = posted; rt_queued = queued; rt_nterm = nterm; rt_term_e = term_e; rt_last_iseq = last_iseq; rt_reason = reason;
    rt_set = 1;
}

double tp3_prod_reserve(void)
{
    const long long ns = atomic_exchange_explicit(&reserve_ns, RESERVE_NONE, memory_order_relaxed);
    return ns == RESERVE_NONE ? HUGE_VAL : 1e-6 * (double)ns;
}

uint64_t tp3_prod_act(double *ms, double *feed)
{
    _Atomic uint64_t *w;
    uint64_t net;
    if (!segs) {
        return 0u;
    }
    w = segs->x4.rep.w;
    *ms = 1e-6 * (double)atomic_load_explicit(&w[TP3_X4R_TICK], memory_order_relaxed) * (double)atomic_load_explicit(&w[TP3_X4R_PERIOD], memory_order_relaxed);
    net = atomic_load_explicit(&w[TP3_X4R_FLAGS], memory_order_relaxed) & TP3_X4F_VALID ? atomic_load_explicit(&w[TP3_X4R_NET], memory_order_relaxed) : 0u;
    memcpy(feed, &net, sizeof *feed);
    return atomic_load_explicit(&w[TP3_X4R_ACT_ISEQ], memory_order_relaxed);
}

int tp3_prod_clock(clockid_t *id) { return thr_ok ? pthread_getcpuclockid(thr, id) : -1; }
int tp3_prod_dry(void)              /* tp3_prod.h; the caller is the thread that appends and closes */
{
    const int n = atomic_load_explicit(&job_state, memory_order_acquire) == 2 ? atomic_load_explicit(&open_dry, memory_order_relaxed) : 0;
    return n > 0 && n == atomic_load_explicit(&hjob.avail, memory_order_relaxed) && !atomic_load_explicit(&hjob.closed, memory_order_relaxed);
}

/* 1 when the producer thread runs and its job slot is empty (the planner may post the next closed job); a plain acquire load, never a wait */
int tp3_prod_ready(void)
{
    return thr_ok && atomic_load_explicit(&job_state, memory_order_acquire) == 0;
}

int tp3_prod_poll(tp3p_res *res)
{
    if (!atomic_load_explicit(&finished, memory_order_acquire)) {
        return 0;
    }
    *res = result;
    return 1;
}

/* one formatted piece of a file: written, hashed and counted, the same bytes (OUT.id carries the hash and the byte count of OUT.prod as written) */
static void put_hash(FILE *f, sha_t *s, uint64_t *bytes, int *io, const char *b, int n)
{
    /* cppcheck-suppress uninitvar ; false: every caller has filled the line with snprintf before it comes here */
    if (n < 0 || n >= 320 || fwrite(b, 1, (size_t)n, f) != (size_t)n) {       /* 320 = the caller's line buffer; a longer line was truncated by snprintf and is not written */
        *io = 1;
        return;
    }
    sha_update(s, b, (size_t)n);
    *bytes += (uint64_t)n;
}

static void write_trace(void)
{
    char p[1100], ln[320];
    FILE *f;
    sha_t psh;
    char phex[65], rhex[65], bhex[65];
    uint64_t n = atomic_load_explicit(&ev_next, memory_order_relaxed), i = 0, rows = 0, pbytes = 0, rbytes = 0, bbytes = 0, holes = 0;
    int pio = 0, sio = 0, rb_ok = 0, bd_ok = 0;
    int ran = atomic_load_explicit(&job_state, memory_order_acquire) == 3 || njob > 0;   /* a re-armed slot (0) after complete jobs is a run too */
    unsigned veto = 0;
    if (!outp[0] || !trace) {
        return;
    }
    /* OUT.prod is the ONE trace stream. Live: opened at init, written by the drain thread during the run; -n: opened here (no drain ran, nothing was released, so
     * the ring holds exactly the old first-TP3P_TRACE_MAX rows). Both: this call is the only consumer now (every writer is joined: the producer thread and the drain thread,
     * and the planner thread is the caller), so one more drain_trace writes every committed row; rows = all rows written, in index order. The file bytes for a run of
     * <= TP3P_TRACE_MAX events equal the old writer's (same header, same lines, same order). */
    if (!fpr) {
        fpr = open_new(".prod", 0);     /* exclusive; a file that exists is never truncated */
        if (fpr) {
            sha_init(&tr_sh);
            /* cppcheck-suppress uninitvar ; false: ln goes in as an address, and snprintf has filled it before put_hash is entered */
            put_hash(fpr, &tr_sh, &tr_bytes, &tr_io, ln, snprintf(ln, sizeof ln, "seq\tkind\ttick\tmono_ns\traw_ns\ta\tb\tc\n"));
        }
    }
    if (!fpr) {
        pio = 1;                        /* the receipt below still says so (prod_io 1, no id_complete): the .id is the one place that carries the failure */
        fprintf(TP3G_ERR, "tp3planner: -g pilot: cannot create %s.prod (it exists or the directory is not writable); nothing of it was written\n", outp);
    } else {
        (void)drain_trace(UINT64_MAX);
        if (close_chk(fpr)) {           /* ferror as well as the close */
            tr_io = 1;
        }
        fpr = 0;
        pio = tr_io;
    }
    psh = tr_sh;
    pbytes = tr_bytes;
    rows = tr_rows;
    holes = n - rows;                   /* assigned events never written (dropped, or a hole that stopped the consumer); 0 exactly when complete */
    (void)i;
    sha_hex(&psh, phex);
    if (pio) {
        fprintf(TP3G_ERR, "tp3planner: -g pilot: a write error on %s.prod; its receipt says prod_io 1\n", outp);
    }
    /* the hashes are CHECKED, not only printed. rb_ok: OUT.prod read back from the disk has the byte count and the sha256 of what was written; bd_ok: the running
     * image (/proc/self/exe, the original inode) hashes again to the build_sha256 taken at init. A mismatch vetoes id_complete below */
    if (!pio && snprintf(p, sizeof p, "%s.prod", outp) < (int)sizeof p) {
        rb_ok = path_hash(p, rhex, &rbytes) == 0 && rbytes == pbytes && strcmp(rhex, phex) == 0;
    }
    bd_ok = path_hash("/proc/self/exe", bhex, &bbytes) == 0 && strcmp(bhex, build_hex) == 0;
    f = open_new(".id", 0);             /* exclusive */
    if (!f) {
        fprintf(TP3G_ERR, "tp3planner: -g pilot: cannot create %s.id (it exists or the directory is not writable); no receipt, the run is not evidence\n", outp);
        return;
    }
    fprintf(f, "# tp3_prod id v2 nonce %s build_sha256 %s\n", nonce, build_hex);   /* the writer header: the V2 reader skips '#' lines; the keys below are what it reads */
    if (product_role != TP3_ROLE_STANDARD || exact_period_role)
        fprintf(f, "product_role %s exact_ns %d\n",
                product_role == TP3_ROLE_D2 ? "D2" : product_role == TP3_ROLE_E3 ? "E3" : "standard",
                exact_period_role);
    fprintf(f, "nonce %s\nbuild_sha256 %s\n", nonce, build_hex);
    if (ran) {
        const tp3g_icell *c = &job.cell;
        if (job_kind == 2) {
            /* the job's identity in place of the pilot's icell lines (additive keys; every key below is unchanged). cells = the records the
             * producer put into the cell ring; cell_mark records a successful final marked put */
            const tp3g_ho_job *hj = &hjob.j;
            fprintf(f, "job_v 1\njob_n %d\ncfg_id %llu\nepoch %llu\nseq %llu %llu\niseq %llu %llu\nplanned_rest %d %a\norigin %a\ns_end %a\njob_k %u\n"
                    "cells_valid %d\ncells_pub %ld\ncell_mark %d\nxe %llu\nsid %llu\n",
                    hj->n, (unsigned long long)hj->cfg_id, (unsigned long long)hj->epoch, (unsigned long long)hj->seq_first, (unsigned long long)hj->seq_last,
                    (unsigned long long)hj->iseq_first, (unsigned long long)hj->iseq_last, hj->planned_rest_kind, hj->planned_rest_s, hj->origin, hj->s_end,
                    (unsigned)hj->k, hjob.ncells, run ? run->cells_pub : 0L, job_cell_mark, run ? (unsigned long long)run->xe : 0ull,
                    run ? (unsigned long long)run->sid : 0ull);
        } else {
            fprintf(f, "cfg_id %llu\nepoch %llu\niseq %llu\ncseq %llu\nrow_words %016llx %016llx %016llx %016llx %016llx\nfeed %a\nxe %llu\nsid %llu\n",
                    (unsigned long long)c->cfg_id, (unsigned long long)c->epoch, (unsigned long long)c->iseq, (unsigned long long)c->cseq,
                    (unsigned long long)c->w[0], (unsigned long long)c->w[1], (unsigned long long)c->w[2], (unsigned long long)c->w[3],
                    (unsigned long long)c->w[4], c->feed, run ? (unsigned long long)run->xe : 0ull, run ? (unsigned long long)run->sid : 0ull);
        }
        fprintf(f, "abort_why %d\ngen_code %d\ngen_reason %d\nrows %ld\nwindows %ld\nentries %ld\nland %d\nentry_hash %016llx\nstream_hash %016llx\n",
                result.abort_why, result.gen_code, result.gen_reason, result.rows, result.windows, result.entries, result.land,
                (unsigned long long)result.hash, (unsigned long long)result.stream_hash);
        /* the raw Seg-I rt_drive word that drive_ok loaded at admission, the ONE load its verdict rests on (never a second sample); bit 0 = x3_drive. This line
         * is the observable of DRV2 (a coordinated move had RT write it). pilot_io: 1 = the -n row / stream / branch files failed (open, write or close) */
        if (drive_seen) {
            fprintf(f, "rt_drive_at_admit 0x%016llx\n", (unsigned long long)drive_word);
        }
        fprintf(f, "pilot_io %d\n", pilot_io);
        /*  bkey v1 (additive, both modes, after pilot_io): the accepted branch keys of THIS run. With abort_why 0 they are exactly the keys its published stops use
         * (key 0 for the HEAD, key b for the entries bkey[b-1] .. bkey[b]-1), so the static stop age bound is bkey_gap_max - 1 (WANTED bkey_gap_max <= N = 24). bkey_hash is
         * FNV-1a 64 over the keys as int64 little-endian, in call order, seed cbf29ce484222325; a reader recomputes it from the check-only OUT.branch column 1 */
        fprintf(f, "bkey_v 1\nbranch_rows %ld\nbkey_gap_max %ld\nbkey_hash %016llx\n", run ? run->nbr : 0L, run ? run->bgap : 0L,
                run ? (unsigned long long)run->bhash : 0ull);
        /*  (versioned, additive): the immutable per-job receipts in run order, one line each, written by the producer thread right after each job (jobrec_put) and
         * read here after the join. jobs = their count; a reader of jobs_v 1 checks k = 0, 1, .. in order, seq / iseq adjacency, origin = previous s_end (hex words), one gen step
         * per transition in xe (same E, low 32 + 1), xreq = the committed word COMMIT(G_k) = 2 << 62 | G_k with strictly increasing tokens for k >= 1 (v14; 0 for k 0), land 1 and abort 0 on every job but possibly the last, and that the last line equals
         * the single-job keys above (the last job) */
        jr_emit(f);                     /* OUT.jobs + the ring, the same jobs_v 3 bytes */
        jr_report();
    } else {
        fprintf(f, "no section ran\n");
    }
    /*  (route_v 1, additive): the planner's route counts (tp3_prod_route) and RT's final rest as status block 3 shows it after the joins (one consistent read;
     * final_ok 0 = torn or no Seg-S view). A reader of route_v 1 requires set 1, reason 0, closed == posted == jobs, queued 0, terminal >= 1, term_e == last_iseq + 1 == the last
     * job's iseq_last + 1, and the final rest REST / END with rest_x bits == the last job's s_end and gen == low32 of its xe (the actual last LAND) */
    {
        x3land_t fx3 = { 0u, 0u, 0u, 0u, 0u };
        int fok = srt ? x3_land_snap(&fx3) : 0;  /* (route_v 3): the final rest from the same coherent snapshot as the per-job decision (rest, word 2 bits, word 3, SX_MISMATCH) */
        uint64_t frs = fx3.rs, fxb = fx3.xb, fgw = fx3.gw, fsw = fx3.sw;
        /* (route_v 2): + the raw status block 3 counters SX_MISMATCH (F1), DEAD_ENTRIES (F2) and FAULTS_RAISED, read after the joins (0 without a Seg-S view, then final_ok is 0 too) */
        uint64_t fsxm = fx3.sxm, fdead = srt ? x3_cnt_raw(TP3_X3_C_DEAD_ENTRIES) : 0u, ffr = srt ? x3_cnt_raw(TP3_X3_C_FAULTS_RAISED) : 0u;
        fprintf(f, "route_v 3 set %d reason %d closed %llu posted %llu queued %llu terminal %llu term_e %llu last_iseq %llu njob %d final_ok %d final_rs %llu final_x %016llx final_reason %llu final_state %u final_gen %u final_sxm %llu final_dead %llu final_faults %llu final_w2 %016llx final_coh %d\n",
                rt_set, rt_reason, (unsigned long long)rt_closed, (unsigned long long)rt_posted, (unsigned long long)rt_queued, (unsigned long long)rt_nterm,
                (unsigned long long)rt_term_e, (unsigned long long)rt_last_iseq, njob, fok, (unsigned long long)frs, (unsigned long long)fxb,
                (unsigned long long)((fgw >> 48) & 0xFFu), (unsigned)(uint32_t)fsw, (unsigned)(uint32_t)(fsw >> 32),
                (unsigned long long)fsxm, (unsigned long long)fdead, (unsigned long long)ffr, (unsigned long long)fgw, fok);   /* final_coh = the coherence result of the one snapshot (was presence: srt ? 1: 0) */
    }
    fprintf(f, "test_bounds hmax %g budget %ld wait_ns %lld (TEST bounds, no production claim)\ntrace_events %llu trace_dropped %llu drain_torn %d\n",
            TP3G_INTAKE_HMAX, (long)TP3G_INTAKE_BUDGET, (long long)TP3P_WAIT_NS, (unsigned long long)n, (unsigned long long)atomic_load_explicit(&ev_drop, memory_order_relaxed),
            drain_torn);
    /* the terminal receipt of OUT.prod. trace_events (above) is the number of events the one atomic counter assigned; prod_rows is the number of rows this
     * call wrote: they are equal exactly when no event was dropped; prod_bytes / prod_sha256 bind the file as written; prod_io 1 = a write or close failed */
    fprintf(f, "prod_rows %llu\nprod_bytes %llu\nprod_sha256 %s\nprod_io %d\n", (unsigned long long)rows, (unsigned long long)pbytes, phex, pio);
    /*  (additive keys, versioned): the stream custody of OUT.prod. trace_stream 1 = live drain-thread consumer, 0 = -n (written at the stop); trace_ring = the unchanged
     * capacity TP3P_TRACE_MAX; trace_holes = trace_events - prod_rows (0 exactly when complete; any other value is veto 0x080 below, as before); trace_backlog_max = the largest
     * assigned-but-unwritten span the consumer saw (<= trace_ring + in-flight writers when nothing dropped). A reader of trace_v 2 also checks that OUT.prod has exactly prod_rows
     * rows with seq 1 .. prod_rows consecutive (no gap, no duplicate, no reorder) */
    fprintf(f, "trace_v 2\ntrace_stream %d\ntrace_ring %u\ntrace_holes %llu\ntrace_backlog_max %llu\n", drain_on, (unsigned)TP3P_TRACE_MAX, (unsigned long long)holes,
            (unsigned long long)tr_backlog_max);
    /* the RT-log drain: the records the drain thread wrote to OUT.x1l (128 B), OUT.x3p (X2 play log, 64 B) and OUT.spl (split log, 64 B); the reader checks each
     * against its file. Absent (drain_on 0) in the -n mode, which has no drain. Raw words of status block 2 (what s0pub's stat TSV wrote with -2) are read once, at
     * the stop, relaxed; the three derived counters use the established packing (counter k is word k / 2, odd k in the high half): START_TIMEOUTS = x2w0 >> 32,
     * ENDED_EMPTY = x2w1 >> 32, PLAY_LOG_DROPPED = x2w11 >> 32. */
    fprintf(f, "drain_on %d\n", drain_on);
    if (drain_on && srt) {
        uint64_t xw[16];
        int k;
        for (k = 0; k < 16; k++) {
            xw[k] = atomic_load_explicit(&srt->x2_stat.w[k], memory_order_relaxed);
        }
        fprintf(f, "spl_records %llu\nx1l_records %llu\nx3p_records %llu\ndrain_io %d\n", n_spl, n_x1l, n_x3p, drain_io);
        for (k = 0; k < 16; k++) {
            fprintf(f, "x2w%d 0x%016llx\n", k, (unsigned long long)xw[k]);
        }
        fprintf(f, "x2_start_timeouts %llu\nx2_ended_empty %llu\nx2_play_log_dropped %llu\n", (unsigned long long)((xw[0] >> 32) & 0xFFFFFFFFu),
                (unsigned long long)((xw[1] >> 32) & 0xFFFFFFFFu), (unsigned long long)((xw[11] >> 32) & 0xFFFFFFFFu));
        /*  F-W: the split status block of Seg-S (tp3_split.h, RT-owned, written relaxed every X3 tick), read once at the stop, relaxed, after the drain join:
         * splw0 .. splw15 are the words TP3_SP_OK .. TP3_SP_LC_LAST; splw3 low 32 = missed-refresh episodes, splw11 = TP3_SP_LOGDROP (split-log records dropped, log full).
         * A read only: RT does no new work and nothing is written to Seg-S */
        if (segs) {
            for (k = 0; k < 16; k++) {
                fprintf(f, "splw%d 0x%016llx\n", k, (unsigned long long)atomic_load_explicit(&segs->sst.w[k], memory_order_relaxed));
            }
        }
        /* OUT.stat: the same raw words in the stat.tsv shape the reader V2 parses (a header with x2w0 .. x2w15, one row, and a "play-records" comment); the runner
         * renames it to stat.tsv and lists it in MANIFEST.sha256 (delta) */
        {
            FILE *g = open_new(".stat", 0);     /* exclusive */
            if (!g) {
                sio = 1;
            } else {
                fprintf(g, "src\tnonce");
                for (k = 0; k < 16; k++) {
                    fprintf(g, "\tx2w%d", k);
                }
                fprintf(g, "\tx2pld\tlayout\ntp3_prod\t%s", nonce);
                for (k = 0; k < 16; k++) {
                    fprintf(g, "\t0x%016llx", (unsigned long long)xw[k]);
                }
                fprintf(g, "\t%llu\tL2\n# tp3_prod: records %llu play-records %llu spl-records %llu rc %d\n", (unsigned long long)(xw[11] >> 32), n_x1l, n_x3p, n_spl,
                        result.abort_why);
                if (close_chk(g)) {
                    sio = 1;
                }
            }
            fprintf(f, "stat_io %d\n", sio);
        }
    }
    /* id_complete is the LAST line and means "this run's evidence is whole and clean". It is written only when every cause below is absent, so it can never
     * stand in for a failed writer, a close error, an aborted generation or a hash that does not match. The mask is printed (id_veto, additive) whatever it is, so a
     * missing id_complete says why. A reader needs: id_complete present as the last line, ending in a newline, and id_veto 0x0 (the key exactly once).
     *   0x001 the .id stream already had a write error      0x002 prod_io (open, write, ferror or close of .prod)   0x004 drain_io (a drain write or close failed)
     *   0x008 drain_torn                                    0x010 stat_io (.stat open, write or close)               0x020 no section ran (not a run; includes a failed init)
     *   0x040 the section ended with abort_why != 0         0x080 trace events dropped, or prod_rows != trace_events  0x100 .prod read back from the disk differs
     *   0x200 the running image no longer hashes to build_sha256   0x400 pilot_io (the -n files failed) */
    veto |= ferror(f) ? 0x001u : 0u;
    veto |= pio ? 0x002u : 0u;
    veto |= drain_io ? 0x004u : 0u;
    veto |= drain_torn ? 0x008u : 0u;
    veto |= sio ? 0x010u : 0u;
    veto |= !ran ? 0x020u : 0u;
    veto |= (ran && result.abort_why) ? 0x040u : 0u;
    veto |= (atomic_load_explicit(&ev_drop, memory_order_relaxed) != 0u || rows != n) ? 0x080u : 0u;
    veto |= !rb_ok ? 0x100u : 0u;
    veto |= !bd_ok ? 0x200u : 0u;
    veto |= (ran && pilot_io) ? 0x400u : 0u;
    fprintf(f, "id_veto 0x%03x\n", veto);
    if (veto == 0u && fflush(f) == 0 && ferror(f) == 0) {   /* everything above reached the OS before the marker is written: only the marker itself can still fail */
        fputs("id_complete 1\n", f);
    }
    if (close_chk(f)) {
        fprintf(TP3G_ERR, "tp3planner: -g pilot: a write error on %s.id: the receipt is not evidence (a reader must see the last line id_complete 1 with its newline)\n", outp);
    }
}

uint64_t tp3_prod_stop(void)
{
    uint64_t dropped;
    atomic_store_explicit(&quit_flag, 1, memory_order_release);
    if (thr_ok) {
        pthread_join(thr, 0);
        thr_ok = 0;
    }
    atomic_store_explicit(&drain_quit, 1, memory_order_release);
    if (dthr_ok) {
        pthread_join(dthr, 0);
        dthr_ok = 0;
    }
    if (fo) { if (close_chk(fo)) drain_io = 1; fo = 0; }       /* a close that fails is a lost tail: drain_io, loud in OUT.id; and a sticky ferror */
    if (fpl) { if (close_chk(fpl)) drain_io = 1; fpl = 0; }
    if (fsp) { if (close_chk(fsp)) drain_io = 1; fsp = 0; }
    write_trace();
    sliver_report(); dstop_report();    /* one line per run */
    dropped = atomic_load_explicit(&ev_drop, memory_order_relaxed);
    if (seg_s_id >= 0) {
        rtapi_shmem_delete(seg_s_id, comp);
        seg_s_id = -1;
        segs = 0;
        srt = 0;
    }
    return dropped;
}


