/* tp3_prod.h: M3b W1 pilot: the nRT producer that turns the ONE cell of tp3g_intake into native generator rows (tp3g_run_windowed, N = 24, online
 * window release) and publishes them as Seg-C cells and steps for the unchanged checker tp3chk and the unchanged RT. Private to the pilot: no merge, no
 * production claim; every finite bound it uses is a TEST bound ( stays open).
 *
 * Two entry points share one body (tp3p_run):
 *   live: tp3_prod_init / tp3_prod_post / tp3_prod_stop, called by tp3planner -g from the planner process. One producer thread (the ONLY writer of the
 *           steps ring, the cell ring, steps_hb and the carrier words). Needs Seg-I, Seg-C and Seg-S (the stream epoch xe; the RT logs it drains).
 *   file: tp3_prod_run_file, called by tp3gen-file (the private writer control); tp3planner -g -n (no Seg-C write, no wait) runs the same body and writes
 *           OUT.row (the exact row file, tp3g_intake_write_row) BEFORE it generates, then the released stream rows, the branch rows and the
 *           entry-record hash, so the twin tp3gen-file OUT.row can be compared bit for bit (S4').
 *
 * ONE authoritative monotonic producer event order (tp3_prod_event): one atomic counter that is both the event number and the slot of the in-memory trace, so
 * the planner thread's chunk publication and the producer thread's generation / publication events join in one total order. The trace is memory only on the
 * publish path (no stdio, no file write while the heartbeat steps_hb depends on the thread); it is written at stop. */
#ifndef TP3_PROD_H
#define TP3_PROD_H
#include <stdint.h>
#include <time.h>
#include "tp3g_intake.h"
#include "tp3_rprime.h"

/* event kinds of the producer trace (column kind of OUT.prod) */
enum {
    TP3P_EV_CHUNK_PUB = 1,      /* planner thread: the chunk is published into the chunk ring (a = chunk ring prod after, b = cseq, c = iseq) */
    TP3P_EV_SEC_POST,           /* planner thread: the section is handed to the producer (a = chunk ring prod index, b = cfg_id, c = epoch) */
    TP3P_EV_GEN_START,          /* producer: the generator starts (a = xe, b = rt_epoch, c = sid) */
    TP3P_EV_WIN_REL,            /* producer: the first row of a released window reaches the sink (a = window index, b = stream rows so far, c = entries published) */
    TP3P_EV_CELL_PUB,           /* producer: the cell is in the cell ring (a = cell ring prod after, b = xe, c = cfg_id) */
    TP3P_EV_HEAD_PUB,           /* producer: the HEAD entry is in the steps ring (a = steps ring prod after, b = gidx, c = chunk ring prod seen at the check) */
    TP3P_EV_ENT_PUB,            /* producer: an entry is in the steps ring (a = steps ring prod after, b = gidx, c = flags) */
    TP3P_EV_WAIT_BEGIN,         /* producer: capacity wait starts (a = steps ring prod, b = cons seen) */
    TP3P_EV_WAIT_END,           /* producer: capacity wait ends (a = waited ns, b = 0 ok / 1 aborted) */
    TP3P_EV_GEN_END,            /* producer: the generator returned (a = code, b = rows, c = reason) */
    TP3P_EV_ABORT,              /* producer: the section ended without completing publication (a = TP3P_AB_* reason) */
    TP3P_EV_END,                /* producer: the section is complete (a = entries published, b = windows, c = 1 when the last entry carries LAND) */
    TP3P_EV_REFUSE,             /* planner thread: the chunk was refused by the pilot check (a = TP3G_IR_* code, b = iseq) */
    TP3P_EV_CHUNK_ID,           /* ( planner provenance receipt): planner thread, right after each CHUNK_PUB: a = cseq, b = tp3_chunk member FNV (tp3planner.c chunk_id_fnv), c = nmid */
    TP3P_EV_ZERO_PLAY,          /* producer: reserved historical v23 moving-zero observation */
    TP3P_EV_JOIN_GAP,           /* EX16 wait expired: latch, join, submitted parent grid */
    TP3P_EV_N
};
/* why a section did not complete publication (TP3P_EV_ABORT.a, and the first field of the result) */
enum {
    TP3P_AB_NONE = 0,
    TP3P_AB_EPOCH,              /* the program epoch or the stream epoch xe or the configuration changed */
    TP3P_AB_QUIT,               /* the planner was told to stop */
    TP3P_AB_WAIT,               /* a capacity wait made no progress for TP3P_WAIT_NS */
    TP3P_AB_CHUNK,              /* the chunk was not visible in the chunk ring at the HEAD check (no happens-before) */
    TP3P_AB_GEN,                /* the generator refused or stopped (code TP3G_SEC_STOPPED or an invalid run): what it released stays a proved prefix */
    TP3P_AB_CAP,                /* a stored buffer or a record cap of the producer would be exceeded (fail closed) */
    TP3P_AB_RING,               /* a ring or a pointer the producer needs is missing */
    TP3P_AB_IO,                 /* a pilot file (OUT.row / .stream / .branch) could not be created exclusively, written (ferror) or closed (check-only mode; the number is unchanged) */
    TP3P_AB_DRIVE,              /* the Seg-I rt_drive word the producer loaded at admission has bit 0 = 0 (RT runs with x3_drive = 0). A POST-CHUNK CLASSIFICATION
                                 * of the producer, NOT a motion gate: the legacy chunk is already in the chunk ring and the legacy executor plays it. The producer generates and writes nothing.
                                 * The only fail-closed precondition is the runner's check of the ACTUAL x3_drive = 1 before either Task action */
    TP3P_AB_CHAIN,              /* a job k > 0 is not the exact successor of the producer's previous clean job (k + 1, same epoch / cfg, seq / iseq adjacent, AFTER_CLOSE, origin bits = previous s_end bits); nothing published */
    TP3P_AB_REARM,              /* the +1 job-transition request was not acknowledged as exactly (same E, gen + 1) within TP3P_WAIT_NS of no RT progress, or the previous gen is 2^32 - 1; nothing published */
    TP3P_AB_X4,                 /* v15: no usable X4 command report for the job within TP3P_WAIT_NS (counted from the last operator-owned wait tick, so a non-operator cause is bounded even while RT ticks) (torn, absent, another configuration, RT not at the job's first move, exhausted, domain, reverse, or the latch history entry not readable), or the publication serial is not the job's k (one publication per job in this source), or the checker acknowledged the claimed latch as LOST or did not acknowledge it within TP3P_WAIT_NS; loud, nothing published. A VALID report at net 0, held, paused or inhibited is a wait, not this */
    TP3P_AB_ZERO_JOIN,          /* reserved v23 reason */
    TP3P_AB_LATE,               /* the published stream of this job ran out with no operator cause (X3 FOLLOW or REST): motion data arrived late. Ends at the producer's next reservation attempt, no TP3P_WAIT_NS wait */
    TP3P_AB_HOOK,               /* the planner hook closed (a refusal in tp3planner.c gw_refuse); only the hook word of tp3_prod_hook_closed carries it. TP3P_AB_CAP (6, above) is also the job-record cap close */
    TP3P_AB_OPEN_RESTART,       /* a restart of a job that is still open: ends loudly, never a landing at a provisional end */
    TP3P_AB_N
};

#define TP3P_WAIT_NS 2000000000LL       /* a capacity wait that sees no consumer progress for 2 s ends the section (loud). TEST bound, no production claim. */
#define TP3P_BEAT_NS 5000000LL          /* steps_hb is beaten at least every 5 ms of the producer's own loop, as s0pub's beat */
#define TP3P_NAP_NS 100000LL            /* the poll interval of every wait */
#define TP3P_TRACE_MAX 65536u           /* trace rows (64 B), a ring since the notes (loss-free stream on the drain thread, capacity unchanged): a row that finds the ring full (n - written > MAX) is counted in tp3_prod_dropped, never lost silently */
#define TP3P_JOBREC_MAX 0x7FFFFFFFu     /* the job COUNT bound only (njob is an int); the receipts live in a ring */
#ifndef TP3P_JOBREC_RING
#define TP3P_JOBREC_RING 256u           /* live job receipts; retired ones are in OUT.jobs */
#endif

typedef struct {
    int abort_why;              /* TP3P_AB_*; 0 = complete */
    int gen_code, gen_reason;   /* tp3g_winres.code / .reason */
    long rows, windows;         /* stream rows released, windows released */
    long entries;               /* x1 entries built (and published in live mode) */
    int land;                   /* the last entry carries LAND (the section completed) */
    uint64_t hash;              /* FNV-1a over the entry records in order. NOT epoch independent in live mode: header word 2 is sid = epoch * 1024 + 1. -n and the file twin
                                 * use sid 1, so their hashes compare (S4' / C-02); a live-versus-offline comparison must mask word 2 */
    uint64_t stream_hash;       /* FNV-1a over the stream and branch rows' words in order */
} tp3p_res;

/* ---- live ---- */
/* shm = Seg-I (tp3_seg_i *), segc = Seg-C (tp3_seg_c *), both mapped and checked by the planner (void * here: the segment types are anonymous typedefs of
 * tp3_seg.h, which this header does not include); comp_id for the Seg-S mapping, out = file prefix of OUT.x1l / .x3p / .spl / .prod / .id / .stat (live) and
 * OUT.row / .stream / .branch (-n), nofeed 1 = the -n mode (no Seg-C write, no wait, the rows go to the files only).
 * in pilot mode (this call) BOTH `out` (TP3_PROD_OUT) and the environment variable TP3_PROD_NONCE are REQUIRED, live and -n alike.  (C4, corrects the
 * earlier "no file is left behind"): these refusals leave NO file, because they happen before any buffer, segment, file or thread exists: `out` missing or too long,
 * a nonce that is empty / longer than 64 / not made of [A-Za-z0-9._-], an executable that cannot be hashed (/proc/self/exe), and a prefix that is not
 * fresh (any of OUT.x1l .x3p .spl .row .stream .branch .prod .id .stat, of EITHER mode, already exists: lstat probe). Every failure AFTER that point (segments or
 * memory, the Seg-S map, the drain files, a thread start) returns -1 with what this call already created: the files it created exclusively stay (its own, new,
 * empty or partial; the files that already existed were never opened for writing), and the planner then calls tp3_prod_stop, which writes OUT.prod and OUT.id
 * with `no section ran`, id_veto 0x020 and NO id_complete. The nonce is only echoed into the writer's receipt (OUT.id); the runner pins it outside the run folder.
 * The writer hashes its own running image: OUT.id build_sha256 is sha256 of /proc/self/exe computed at this init (and checked again at the stop, id_veto 0x200).
 * 0 = started, else -1 (a message is printed here, off the planning loop, before the planner loop starts). Call before mlockall: the buffers are allocated here.
 *
 * OUTPUT OWNERSHIP: every OUT.* file of this writer is created EXCLUSIVELY (C11 "wx" / "wbx"): an existing file is never truncated, appended to or reused;
 * the create fails and is an I/O failure (init: -1; -n files: abort_why 8 and OUT.id pilot_io 1; OUT.prod / .id / .stat: prod_io / stat_io 1 or no receipt). An exclusive
 * open of ONE file does NOT establish that the prefix is a fresh run, nor that the directory holds only this run's files: the RUNNER owns a unique, fresh, empty
 * directory per run (one nonce, one process) and the EXACT per-mode population of the manifest. Live: x1l x3p spl prod id stat (and nothing else of this writer);
 * -n: row stream branch prod id. Anything else in the directory, and any name of the other mode, is a runner failure, not a writer verdict. tp3_prod_run_file (the twin
 * tp3gen-file, a separate control with its own prefix) is NOT changed by the notes and still opens its files with "w".
 *
 * COMPLETION MARKER: OUT.id ends with `id_veto 0x...` and, only when that mask is 0x000, the last line `id_complete 1`. It is NOT written after a writer error
 * (ferror or a failed flush / close of any file), a drain I/O error or torn record, a section that did not run or ended with abort_why != 0 (including 9 DRIVE and 8 IO),
 * dropped trace events, an OUT.prod read back from the disk that differs from prod_bytes / prod_sha256, or a build hash that no longer matches. The mask bits are listed at
 * write_trace in tp3_prod.c. A reader must also require that the last line is `id_complete 1` followed by a newline. abort_why, gen_code and every other earlier key and
 * trace field keep their meaning and numbers; the new keys (id_veto, rt_drive_at_admit, pilot_io) are additive.
 *
 * DRIVE ADMISSION: the pilot needs the RT tree with x3_drive = 1, and ONLY THE RUNNER can establish that before motion: it must read the actual x3_drive
 * (module parameter / HAL of record) and require 1 before EITHER Task action (the chunk and the move). abort_why 9 is the producer's own classification AFTER the chunk was
 * published (post-chunk), it does not stop the legacy executor and is not a safeguard. OUT.id rt_drive_at_admit is the raw 64-bit Seg-I rt_drive word the producer loaded
 * once at admission (the word its verdict rests on); bit 0 = x3_drive. */
enum tp3_product_role { TP3_ROLE_STANDARD, TP3_ROLE_D2, TP3_ROLE_E3 };
void tp3_prod_select_role(enum tp3_product_role role, int exact_ns);
extern int tp3_prod_shared;            /* 1: planner and checker have one processor for both of them (tp3_nrt_affinity.h), set before tp3_prod_init */
extern int (*tp3_prod_stop_every)(void); /* 1: a braking track behind every step of 1 ms; 0, or NULL: one for every stop period of the machine (tp3g_stop_n). The calculating thread asks at every batch */
extern int (*tp3_prod_calm_motion)(void); /* 1, or NULL: calm motion in long bends (tp3g_axis_calm); 0: no room kept for a prompt stop there. The calculating thread asks at every batch */
extern int (*tp3_prod_axis_limits)(void); /* 1, or NULL: limits axis by axis where allowed; 0: one common limit along the path. Read once for each job: a change counts from the next start out of standstill that is not prepared yet */
extern int tp3_prod_prio;              /* realtime priority of the calculating thread, set before tp3_prod_init; 0 = a start script gives it */
extern long long tp3_prod_override_ns; /* a changed override (feed, rapid, adaptive feed, velocity slider) is taken over at most this often, always the newest value; 0 = every one at once. Set before tp3_prod_init */
int tp3_prod_init(int comp_id, void *shm, void *segc, const char *out, int nofeed);
/* the planner thread hands over one accepted cell. chunk_prod = the chunk ring prod index AFTER the chunk was published (the happens-before the producer
 * checks before HEAD), ev_chunk = the event number of TP3P_EV_CHUNK_PUB. 0 = taken, -1 = a section is already in flight or done (the pilot is one section per run) */
int tp3_prod_post(const tp3g_icell *cell, uint64_t chunk_prod, uint64_t ev_chunk);
/* the planner thread: record an event in the single order; returns the event number (0 = dropped). Safe from either thread. */
uint64_t tp3_prod_event(int kind, uint64_t a, uint64_t b, uint64_t c);
/* ask the thread to end, join it, join the drain, write OUT.prod / .id / .stat (each created exclusively), free. Returns the number of dropped trace rows. The join waits for the REST OF THE
 * GENERATION, not for one poll plus one window ( corrected ): tp3g_run_windowed has no cancel hook, so a section that ended early still
 * computes its remaining windows, bounded only by the generator's own TEST bounds (maxsteps, hmax, budget;  open). A capacity wait ends at once on quit. */
uint64_t tp3_prod_stop(void);
/*  (route_v 1): the planner's multi-job route counts at exit (jobs closed, posted, still queued, terminal fences met, the last met end_iseq, the last closed iseq_last,
 * the refusal reason, 0 = none), stored for OUT.id; called by the planner's main thread once, before tp3_prod_stop (whose join orders it before the write) */
void tp3_prod_route(uint64_t closed, uint64_t posted, uint64_t queued, uint64_t nterm, uint64_t term_e, uint64_t last_iseq, int reason);
/* 1 once the section ran to the end (complete or aborted), with the result copied to *res; 0 while it has not. The planner's loop polls it (a plain acquire
 * load) and reports an aborted section once through its logger ring; it never blocks on the producer. */
int tp3_prod_poll(tp3p_res *res);
/* 1 = the producer thread runs and its job slot is empty (re-armed after a complete job, or never used); the planner thread posts the next closed job only then */
int tp3_prod_ready(void);
/*  (Class 3): the planner thread (tp3planner.c gw_refuse, once per refusal; only the first call of an open hook counts) tells RT that no more stream will come. epoch = the program epoch of the
 * refusal, site = the gw_refuse reason (4 bits), iseq = the move at the refusal (low 16 bits). Stores one packed word into a static atomic; the producer thread copies it into Seg-I reserved_od287[0]
 * once job_state == 0: (epoch << 32) | ((iseq & 0xFFFF) << 16) | (TP3P_AB_HOOK << 8) | ((site & 0xF) << 4) | 1. No lock, no allocation, no RT change. */
void tp3_prod_hook_closed(uint64_t epoch, unsigned site, uint64_t iseq);
/* the planner thread (gw_epoch), a HIGHER epoch than the refusal reopens the hook for the next program: drops the pending word and asks the producer thread to store 0 into
 * reserved_od287[0] (again only at job_state == 0). A call with new_epoch <= the refusal epoch, or with no refusal, does nothing. */
void tp3_prod_hook_clear(uint64_t new_epoch);

/* ---- file ---- */

/* ----  (slice L2 of the notes INTEGRATION-DESIGN.md section 6): the n-row job of ONE closed exact-stop section. NOT WIRED: no caller in tp3planner.c
 * (the -G hook is L3); the -g pilot above (tp3_prod_post, OUT.row, tp3_prod_run_file) is unchanged by it.
 * The job is a tp3g_ho_job (tp3g_handoff.h) the caller owns; tp3_prod_post_job COPIES it into the producer's own slot and validates the COPY whole with
 * tp3g_cells_of_job (tp3g_cells.h: K-CELL n <= 256, K-K first section of its epoch at origin +0.0, the hand-off's identity / row / feed rules, the checker's
 * cell word ranges) before anything is published; a refusal publishes nothing. The producer thread stays the ONLY writer of the cells, the steps, steps_hb and the
 * carrier words; it publishes all n cells, in order, immediately before the HEAD (the pilot's point: after the generator released the HEAD), then the entries of
 * tp3g_run_windowed on tp3g_ho_secin of the copy, with the same beat, alive (program epoch, lim_cur, xe), drive admission, bounded waits and LAND rule as the
 * pilot.  HELD: no cell carries the last-cell mark (x1f_put_cell_m(..., 0));  HELD: one section per run (the slot never returns to empty after a run).
 * -n (check-only) writes OUT.rows (tp3g_ho_write_rows, the TP3ROWS1 twin input) instead of OUT.row, then OUT.stream / OUT.branch, all exclusive; the -n
 * population of a job run is rows stream branch prod id. sid 1 in -n and in the file twin (hashes compare), tp3_job_encode(epoch, k) when it publishes. */
enum {
    TP3P_JR_OK = 0,
    TP3P_JR_ARG,                /* a NULL job */
    TP3P_JR_SID                 /* the live identity: epoch >= TP3G_HO_EPOCH_CAP, k > TP3G_HO_K_MAX or sid != tp3_job_encode(epoch, k) (a file-twin job, sid 1) */
};
#define TP3P_JR_CE_BASE 100     /* + TP3G_CE_* : tp3g_cells_of_job refused the copied job (the slot is empty again, nothing published) */
#ifdef TP3G_HANDOFF_H
/* the planner thread (L3): 0 = taken; TP3P_JR_ARG / TP3P_JR_SID (checked first, nothing copied); -1 = no producer thread or a section already posted, running
 * or done (as tp3_prod_post; nothing copied); TP3P_JR_CE_BASE + code = the copy was refused. chunk_prod / ev_chunk as tp3_prod_post (the section's closing chunk) */
int tp3_prod_post_job(const tp3g_ho_job *j, const tp3_rp_row *rowR, uint64_t chunk_prod, uint64_t ev_chunk);   /* rowR = the private |r'| bound of each of the job's n rows (>= 1, finite) and its factor of the slider, copied beside the job; NULL = off, bit for bit as before */
/* limits axis by axis (tp3_prod_axes.h): the piece of every chunk, before its rows come; and for a configuration whether they are wanted, with its limits */
void tp3_prod_piece(uint64_t epoch, uint64_t seq, double s0, const tp3_piece *q);
void tp3_prod_axes(uint64_t cfg_id, int on, const double *lim);
int tp3g_axis_able(void);                   /* tp3g_axis.c: the processor has AVX2 and FMA */
void tp3g_axis_unit(double mm);             /* tp3g_axis.c: the machine's unit of length, once at the start */
int tp3_prod_open_ok(const uint64_t *rowq, int n);     /* 1 = an open job can start with these n rows (row k lies in chunk rowq[k]): its start record can name an end */
double tp3_prod_reserve(void);                          /* the least time in ms that was left of the calculated motion when the next came, since the last call; HUGE_VAL: none came */
uint64_t tp3_prod_act(double *ms, double *feed);        /* the move realtime is in, 0 = none yet; its clock, and the feed factor in effect, 0 in a pause: from its report (at most 2 ms old), for estimates only */
int tp3_prod_clock(clockid_t *id);
int tp3_prod_dry(void);         /* 1 = the running open job needs path beyond all rows handed over so far, and the machine stands (or has not been started on it): only new rows change that */
/* (R-A): the open-prefix job (tp3_prod.c) */
int tp3_prod_post_open(const tp3g_ho_job *j, const tp3_rp_row *rowR, const uint64_t *rowq, const uint64_t *rowi, const uint8_t *rowz, uint64_t chunk_prod, uint64_t chunk_next, uint64_t ev_chunk, int whole);     /* rowz = 1: the row ends at a planned stop inside the job */     /* chunk_next = the seq of the chunk that comes after the ring count chunk_prod; whole = 1: these are all rows of the job, it is closed with the post */
int tp3_prod_append(uint64_t sid, int from, int n, const tp3g_row *rows, const double *rowF, const tp3_rp_row *rowR, const uint64_t *rowq, const uint64_t *rowi, const uint8_t *rowz);   /* 0 = accepted */
int tp3_prod_close(uint64_t sid, int n);      /* 0 = accepted */
#define TP3P_APPEND_NOROOM 4
int tp3_prod_tail(int *holder);              /* the producer's floor of the open job (acquire) */
#endif
#endif
