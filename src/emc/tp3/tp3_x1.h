/* tp3_x1.h: X1 = the RT check of step and stop entries in SHADOW mode (X0-SPEC.r2 .. ).
 * RT receives entries from a steps ring and the table cells they are checked against from a cell ring, copies each into a private
 * buffer, checks the copy within a work budget per servo tick, writes (entry id, verdict mask) into a shared-memory log and counts.
 * It never plays an entry, never touches look[], the path chunk ring or ex->x. Header shared by tp3mod.c (RT), x1_harness.c and
 * x1_pub.c (user space). Nothing here allocates, prints, blocks or calls libm; RT headers only (tp3_port.h). Layout numbers: s.2, s.6.1. */
#ifndef TP3_X1_H_INCLUDED
#define TP3_X1_H_INCLUDED
#include "tp3_port.h"
#include "tp3_piece.h"
#include "tp3_split.h"
#include "tp3_x1_shm.h"                 /* S0 (2b B1): the ring layouts, flags, gate bits and FNV constants, moved there unchanged */
#ifdef TP3_RTAPI                        /* + 4d: private policy fields, RT objects (-DTP3_RTAPI) only; the user-space objects see the Base v15 struct */
#define TP3_S4CD_X1 1
#define TP3_X1_SKIP_STOP(x) ((x)->skip_stop_limits)
#else
#define TP3_X1_SKIP_STOP(x) 0
#endif

#define TP3_X1_WAIT_HISTORY 128u        /* EX12 A, distinct from the checker pin history */
#define TP3_X1_WIN 2048u                /* check window, cells (D 7; design A, 64 -> 256; 256 -> 1024; 1024 -> 2048, = TP3_X1_CELLS) */
#define TP3_X1_LOCATE_IT 12u            /* HEAD locate bound: a search over n live cells ends after floor(log2 n) + 1 iterations, so n <= WIN needs WIN < 2^IT (9 -> 11; 11 -> 12, 2048 < 4096) */
_Static_assert((TP3_X1_WIN & (TP3_X1_WIN - 1u)) == 0u, "X1 window must be a power of two (cells are indexed by number & (WIN - 1))");
_Static_assert(TP3_X1_WIN < (1u << TP3_X1_LOCATE_IT), "X1 HEAD locate bound must converge for every fill up to TP3_X1_WIN cells");
_Static_assert(TP3_X1_WIN == TP3_X1_CELLS, "X1 window and cell ring have one uniform depth");
#define TP3_X1_BLOCKW 64u               /* body copy block, words */
#define TP3_X1_STEP_ADOPT_PER_TICK 4u   /* A-4: completed entries per tick (own allowance, beside TP3_ADOPT_PER_TICK) */
#define TP3_X1_STEP_ADOPT_CHUNK 2u      /* completed entries on a tick with a chunk due, period below 2 ms */
#define TP3_X1_STEP_ADOPT_CHUNK_2MS 3u  /* the same at a 2 ms period and longer */
/* tp3mod's per-tick unit allowance limit by servo period (tp3_x1_period_budget). A heavy step entry costs 222 + 52 x (n1 + n2)
 * units, so the allowance from 1 ms up must hold at least one whole entry per tick with room. */
#define TP3_X1_FLAT_CAP 6666u             /* up to 500 us (the 333.333 us value at 20000/ms) */
#define TP3_X1_FLAT_CAP_UP_TO_NS 500000L  /* TP3_X1_FLAT_CAP applies up to and including this period */
#define TP3_X1_CAP_1MS 13333u             /* above 500 us up to and including 1 ms */
#define TP3_X1_CAP_1MS_UP_TO_NS 1000000L
#define TP3_X1_CAP_2MS 21600u             /* above 1 ms; bounds the catch-up tick */
#define TP3_X1_KEEP_PER_TICK 32u        /* latch history entries examined per tick */
#define TP3_X1_C_KEEP 8u                /* one history entry: 8 loads */
#ifndef TP3_X1_MAX_UNITS                /* X3Kh (V-039 s.5): only the harness builds define it (-DTP3_X1_MAX_UNITS=32768u, README X3Kh.1); the module build never does, so its value stays 8192 */
#define TP3_X1_MAX_UNITS 8192u          /* unit loop bound; every unit charges >= 6 (s.3.8) */
#endif
#define TP3_X1_MAX_BUDGET (6u * TP3_X1_MAX_UNITS)
#define TP3_X1_RATE_DEFAULT 20000u      /* R, charged operations per ms (DEC-2) */
#define TP3_X1_TOL 1e-12
#define TP3_X1_EPS 1e-9
#define TP3_X1_VNEG (-1e-9)
#define TP3_X1_REST_V 1e-9
#define TP3_X1_REST_A 1e-6

/* charges (operations), s.4 */
#define TP3_X1_C_H 35u
#define TP3_X1_C_G1 8u
#define TP3_X1_C_TAIL 17u              /* v15: 8 + 9 for the three identity words W1069 .. W1071 (load, store, hash: 3 each, as a BLOCK word) */
#define TP3_X1_C_G2 40u
#define TP3_X1_C_STOPF 13u
#define TP3_X1_C_PIECE 46u
#define TP3_X1_C_CELL 48u
#define TP3_X1_C_RETIRE 10u

/* RT mask bits (per entry) */
enum { TP3_R_CAP_STEP = 1 << 0, TP3_R_CAP_STOP = 1 << 1, TP3_R_FORMAT = 1 << 2, TP3_R_TORN = 1 << 3, TP3_R_CKSUM = 1 << 4,
       TP3_R_EPOCH = 1 << 5, TP3_R_GAP = 1 << 6, TP3_R_STATE = 1 << 7, TP3_R_NOTABLE = 1 << 8, TP3_R_ORPHAN = 1 << 9,
       TP3_R_ABANDON = 1 << 10, TP3_R_CHAINS = 1 << 11, TP3_R_WIN_EDGE = 1 << 12, TP3_R_FLUSHED = 1 << 13 };
/* the phase of the entry in flight (status block word 3) */
enum { TP3_X1_IDLE = 0, TP3_X1_TOPUP, TP3_X1_H, TP3_X1_G1, TP3_X1_BLOCK, TP3_X1_TAIL, TP3_X1_G2, TP3_X1_STEP, TP3_X1_STOPF, TP3_X1_STOP,
       TP3_X1_COVER, TP3_X1_COMMIT };                  /* (X3Ki): value 10 >= TP3_X1_H, so tp3_x1_new_epoch abandons an entry that waits here; an entry waits in COVER only while X2 is ACTIVE (tp3_x3_cover_wait) */
#define TP3_X1_C_COVER 8u               /* one budget charge per retry of a COVER wait (operations; r3 M-2 row) */

typedef struct { double s0, s1, V, A, J, Vt, At, Jt, S0m, S1m, S1e; uint32_t wf, fr; } tp3_x1_cw;   /* 96 B per window cell; s0, s1 as they came, numbers of frame wf; the three edges in those of frame fr */
typedef struct { int valid, broken; uint64_t sid, seq, last_gidx; double x, v, a; uint64_t k; int axes; } tp3_x1_chain;     /* axes: its HEAD has the mark TP3_X1_AXES */
typedef struct { uint64_t sid, seq, join, head; } tp3_x4_fd;
typedef struct { uint64_t sid, seq, g, flags, epoch, first, last; } tp3_x4_header;
typedef struct {                        /* one record's walk */
    double x, v, a;
    uint64_t k, k0;
    uint32_t mask, n, jnz, ins, band, bandlast;
    uint32_t ff;
    int edge;
} tp3_x1_walk;

typedef struct {                        /* counters for the pins (s.6.2) */
    uint32_t checked, legal, refused, r_cap, r_torn, r_format, r_epoch, r_gap, r_state, r_gate, r_orphan, r_abandon, r_chains;
    uint32_t log_drop, win_edge, win_max, completed_max, cell_refused, hb_stale;
} tp3_x1_cnt;

struct tp3_x2;                          /* X2 (tp3_x2.h): reached only through the pointer x2p below; no include of tp3_x2.h from here */

typedef struct {
    /* wiring (set by tp3_x1_init) */
    tp3_x1_steps *st;
    tp3_x1_cells *ce;
    tp3_x1_log *lg;
    tp3_x1_status *ss;
    long long (*clock)(void);           /* NULL = no timing (harness) */
    uint32_t hb_timeout;                /* ticks; 0 = off */
    _Atomic uint64_t *hb_src;           /* S0 (errata s.2): the producer's beat in the Seg-I producer-counter block; NULL = st->hb (the harness and the K layout) */
    /* epoch */
    uint64_t epoch;
    int epoch_valid;
    /* window, cells */
    tp3_x1_cw cw[TP3_X1_WIN];
    uint64_t base, top, ccons, cells_total;
    double last_s1; uint32_t wfr, fr;   /* the last cell's end as it came and its frame; the frame of the step judged last (tp3_frame.h) */
    int cbroken, waiting;
    /* chains */
    tp3_x1_chain ch[3];                 /* legacy two + one transient checked superseding HEAD */
    uint64_t last_sid;
    int scout_enabled, head_chain_allocated, step_chain_advanced, carry_end;
    uint64_t scout, scout_start, scout_prod, scout_xe, scout_heads, fd_overflow;
    unsigned scout_head_mask;
    tp3_x4_fd fd[4];
    uint64_t latch, latch_tick, command_tick;
    const tp3_attempt_j *disposition;
    tp3_attempt_d *decision;
    uint64_t judged[40], decided[32], disposition_vprod, attempt_flushed_xe;
    int body_verified, attempt_integrity_failure;
    unsigned attempt_stop_cause;
    int fd_clear, ordered_fifo, sparse_wait, full_report;
    unsigned report_ops;   /* one unit per shared report/history store; reserved before X1 */
    int command_valid, moving_zero_valid;
    uint32_t latch_ticks[TP3_X1_WAIT_HISTORY];
    /* private value supply of the newer-latch test. hist is RT's own
     * latch history (x4_report, this thread); NULL = every newer latch ends an
     * issued attempt. keep_*: the attempt examined so far. */
    const tp3_x4_hist *hist;
    uint64_t keep_sid, keep_seen, keep_base, keep_issued[8], keep_prev[8];
    int need_topup;
    /* entry in flight */
    int ph;
    uint64_t idx;
    uint64_t *W;                        /* X2 r3 s.2.2: points at the queue slot of the entry in flight, pq[qt % PQ].W (tp3_x1_init aims it at the
                                         * slot given; the player re-aims it after each commit and at a new epoch). Header copy 0..12, body copy
                                         * from 13 in logical order (step pieces, then stop pieces); TP3_X1_SLOTW words. */
    uint32_t max_adopt_per_tick;        /* module-private entry cap of this tick; 0 = TP3_X1_STEP_ADOPT_PER_TICK (the harnesses) */
    struct tp3_x2 *x2p;                 /* NULL = X1 alone (x2_enable = 0): the commit hook, the room test and the flush call are skipped */
    double sumh;                        /* X2 r3 s.3.3 (1): sum of h of the STEP pieces of the entry in flight, 0.0 at the start, piece order */
    double anc[3];                      /* X2 r3 s.2.5 [V27-7]: the carried state E at the START of the entry's step, saved at G2 (x, v, a) */
    uint64_t hash;
    uint32_t n1, n2, flags, nw, bw_done, pi, rtm, sgm, pgm, ops_real, ops_chg;
    uint32_t sff, pff, scells, pcells;
    uint32_t sc[4], pc[4];
    uint64_t gap_sx, gap_send, end_v, end_a;
    unsigned cidx;                      /* chain slot of the entry */
    tp3_x1_walk wk;
    double ex, ev, ea;
    uint64_t ek;
    int stop_started;
    uint32_t ns_acc;
    long long t0;                       /* clock at the start of this tick */
    /* heartbeat */
    uint64_t hb_last;
    uint32_t hb_age, hb_age_max, hb_stale_ticks;
    int hb_seen, hb_stale;
    int hb_rw;                          /* DP-3 (flag): 1 = a decrease of the producer's beat was refused in this real epoch E, every later value of E is no beat; cleared only when E changes (tp3_x1_new_epoch) */
    uint64_t hb_rewinds;                /* DP-3 (counter, cumulative, never cleared): refused decreases, at most one per real epoch E */
    /* time and status */
    uint64_t tick, completed, flushed, seen;
    uint32_t arr[TP3_X1_RING];          /* arrival tick (low 32 bits) of the entry with ring slot i */
    uint32_t last_tick_chg, max_tick_chg, max_wait;
    uint64_t cells_loaded, cells_refused, cells_retired, win_edge, log_dropped, hb_stale_events, nlook_max;
    uint32_t win_max;
    uint64_t win_max_case;
    double xs_max;
    tp3_x1_cnt cnt;
    /* every member from here on stays at the END of the struct (after the test block), so no older offset moves.
     * Permanent intake diagnostics. Private to RT (no shared block), never reset by an epoch. Read-only to all motion code. */
    const int *x3_st;                   /* X3's state word (TP3_X3_ST_*), wired by tp3mod; NULL = no X3 */
    const uint64_t *x3_internal_stop_n; /* X3's internal-stop hold (nonzero = parked on purpose), wired with x3_st; NULL = no X3 */
    uint32_t stall_units, stall_cover, stall_commit, stall_empty;   /* steady ticks with queue room, by cause */
    uint32_t n1n2_hw;                   /* largest n1 + n2 of any body-verified step entry */
    uint32_t units_max;                 /* largest charged operations of one tick (report reservation included) */
    int32_t intake_lead_min;            /* smallest queue depth qt - qh after playback, before intake, on steady ticks; -1 = none seen */
    uint64_t steady_sid, steady_from;   /* the tail stream being watched and the X2 tick it appeared on */
    int steady;                         /* 1 = that stream has reached steady play */
    int steady_draining;                /* 1 = its LAND / ZERO_END is committed: the queue drains on purpose (kept until a new tail sid) */
    int axes;                           /* the entry in flight belongs to a publication with the mark TP3_X1_AXES */
    int axes_on;                        /* one publication of this epoch had the mark: out_watch looks at every position the stream gives out. An epoch starts and ends at rest */
#ifdef TP3_S4CD_X1
    /* Series 4c / 4d private policy, appended at the END (no older offset moves); never in shared memory; zero = the Base v15 behaviour (a zero-initialized fixture walks in full and has no count cap) */
    int skip_stop_limits;               /* Series 4d: 1 = x1_rewalk 0, the STOP pieces skip the cell J / A / V limit compares; 0 = the full walk (x1_rewalk 1, default) */
#endif
} tp3_x1;

/* per-tick timing sums (ns) of the module's own instance; tpRunCycle zeroes them before the tick. All stay 0 with clock == NULL (harness), commit_n still counts. */
/* tick_ns, commit_ns and commit_n are defined in every build (diagnostic-only pins tp3mod.x1-ns / tp3mod.commit-ns); keep_ns only with TP3_CYCLE_DIAG. This block keeps the line count of the Base v7 block (the -g line numbers of the inline functions below, in the planner objects). */
#define TP3_X1_DIAG_COMMIT_TIMED 8u     /* commit passes timed per tick */
extern long long tp3_x1_diag_tick_ns, tp3_x1_diag_commit_ns, tp3_x1_diag_keep_ns;
extern uint32_t tp3_x1_diag_commit_n;
/* (tp3_x1_diag_keep_ns is declared everywhere, defined and read only under TP3_CYCLE_DIAG) */

/* setup (not RT): wires the blocks, zeroes the state; w = the first word of the working slot (X2 r3 s.2.2: pq[0].W), TP3_X1_SLOTW words */
void tp3_x1_init(tp3_x1 *x, tp3_x1_steps *st, tp3_x1_cells *ce, tp3_x1_log *lg, tp3_x1_status *ss, uint64_t *w);
/* a new program epoch (called by the module BEFORE it publishes the epoch to the planner / publisher): flushes the rings, the window,
 * the chains; an entry in flight is abandoned and logged ABANDON (s.2.4). */
void tp3_x1_new_epoch(tp3_x1 *x, uint64_t epoch);
/* release the chain slot of the stream sid (the ended stream), called by X3 when it enters REST; clears the slot (valid = 0). */
int tp3_x1_mapped(const tp3_x1 *x);
int tp3_x1_own_cells(tp3_x1 *x);        /* loads the table of a section realtime plays itself; 1 = a row was refused */
void tp3_x1_chain_release(tp3_x1 *x, uint64_t sid);
/* one servo tick: budget = charged operations of this tick (tp3_x1_budget). Does everything of s.3 inside it. */
void tp3_x1_tick(tp3_x1 *x, uint64_t epoch, uint32_t budget, double ex_x_s, int ex_nlook);

/* B = floor(R x P / 1 ms), P in ns (s.4): 20,000 / 6,666 / 2,500 at 1 ms / 333.3 us / 125 us */
static inline uint32_t tp3_x1_budget(uint32_t rate, long period_ns)
{
    uint64_t b;
    if (period_ns <= 0) return 0;
    b = ((uint64_t)rate * (uint64_t)period_ns) / 1000000u;
    return b > TP3_X1_MAX_BUDGET ? TP3_X1_MAX_BUDGET : (uint32_t)b;
}

/* the allowance tp3mod passes to the X1 tick. TP3_MUTANT__BUDGET (control build only) is the rule before the notes. */
static inline uint32_t tp3_x1_period_budget(uint32_t rate, long period_ns)
{
    uint32_t b = tp3_x1_budget(rate, period_ns);
    uint32_t cap = period_ns <= TP3_X1_FLAT_CAP_UP_TO_NS ? TP3_X1_FLAT_CAP
                 : period_ns <= TP3_X1_CAP_1MS_UP_TO_NS ? TP3_X1_CAP_1MS : TP3_X1_CAP_2MS;
    if (b > cap) b = cap;
    return b;
}

/* why the intake of a tick ended (the stall counters); NONE = a count cap or a full queue, which is no stall */
enum { TP3_X1_WHY_NONE = 0, TP3_X1_WHY_UNITS, TP3_X1_WHY_COVER, TP3_X1_WHY_COMMIT, TP3_X1_WHY_EMPTY };
#define TP3_X1_X3_PLAY 1                 /* = TP3_X3_ST_PLAY (asserted in tp3mod.c; tp3_x1.c does not include tp3_x3.h) */
#define TP3_X1_STEADY_NS 42000000LL      /* a stream counts as steady 42 ms after it appears, or once its queue has been full */

/* the word hash of s.2.3 (producer and RT use this one function) */
static inline uint64_t tp3_x1_hash_word(uint64_t h, uint64_t w)
{
    return (h ^ w) * TP3_X1_FNVP;
}
#endif
