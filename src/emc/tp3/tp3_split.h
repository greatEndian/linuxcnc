/* tp3_split.h: S0 (SPLIT-DESIGN part 2a s.4, part2-errata s.2, s.3, s.9): the split blocks of Seg-S that RT's X3 writes (the snapshot for the
 * checker, the split counters, the split log) and their word numbers. Layout only, RT headers only (tp3_port.h), no posemath: tp3_x3.h includes it, and
 * so do tp3_seg.h and the checker. */
#ifndef TP3_SPLIT_H
#define TP3_SPLIT_H
#include "tp3_port.h"

/* RT's snapshot for the checker, written at the end of every X3 tick; w0 = w15 = seq (= the X2 tick n), written first and last as a packet's W0 / W12:
 * 1 tick n | 2 xe | 3 sid | 4 g_old (gidx at qh) | 5 g_new (gidx at qt - 1) | 6 x2 state | x3 state << 8 | have_old << 16 | have_new << 17 | 7 qt - qh |
 * 8 reserved (0) | 9 .. 14 three (first grid, sid) suffix boundaries; unused pairs zero.
 * sid in word 3 belongs to g_old, not the newest publication. */
typedef struct { _Atomic uint64_t w[16]; } __attribute__((aligned(64))) tp3_snap;
enum { TP3_SN_SEQ = 0, TP3_SN_TICK, TP3_SN_XE, TP3_SN_SID, TP3_SN_GOLD, TP3_SN_GNEW, TP3_SN_ST, TP3_SN_DEPTH, TP3_SN_NS, TP3_SN_JOIN0 = 9, TP3_SN_SEQ2 = 15 };
#define TP3_SN_JOINS 3u

/* the split counters (RT, relaxed, every tick) */
typedef struct { _Atomic uint64_t w[16]; } __attribute__((aligned(64))) tp3_split_status;
enum { TP3_SP_OK = 0,                   /* stamps verified and adopted (age reset) */
       TP3_SP_BAD,                      /* REF_BAD: a complete stamp that failed a check (no reset); F3: also one count per torn run that reaches N_trip + 1 ticks (reason TORN) */
       TP3_SP_STALE,                    /* complete stamps that cover nothing still unplayed, or came while no stream runs (no reset, no REF_BAD) */
       TP3_SP_MISS,                     /* missed-refresh EPISODES (B7 latch), low 32 | those that began in X2 WAIT (MISSED_REF_WAIT) << 32 */
       TP3_SP_MISS_TICKS,               /* ticks with age > N_trip */
       TP3_SP_SERIAL,                   /* serial of the last adopted stamp */
       TP3_SP_AGE,                      /* age (low 32) | N_trip << 32 */
       TP3_SP_LC_MAX,                   /* largest L_c = t_adopt - W9, ns */
       TP3_SP_LC_SUM,                   /* sum of L_c over the adopted stamps, ns (saturating) */
       TP3_SP_GAP_MAX,                  /* largest gap between two adoptions, ticks  */
       TP3_SP_DEFER,                    /* X2 H_cap deferrals (low 32) | executor room pre-check deferrals << 32 */
       TP3_SP_LOGDROP,                  /* split-log records dropped (log full) */
       TP3_SP_TORN,                     /* stamp reads retried because W0 / W15 differed (REF_BAD only for a run of more than N_trip, F3) */
       TP3_SP_CLOCK,                    /* adopted stamps with W10 < W9 or t_adopt < W10 (the same-clock check, errata s.3) */
       TP3_SP_SEEN,                     /* complete stamps read (OK + BAD + STALE) */
       TP3_SP_LC_LAST };                /* L_c of the last adopted stamp, ns */

/* the split log (RT -> a reader): 8 words, w0 = w7 = tick n; 1 kind | reason << 8 | 2 serial | 3 g_first | 4 g_last | 5 L_c ns |
 * 6 (W10 - W9) low 32 | (t_adopt - W10) << 32 (saturating u32, ns) | MISS: 2 last serial, 3 age, 4 N_trip, 5 episodes, 6 x2 state | x3 state << 8 */
#define TP3_SPL_LOG 4096u
typedef struct tp3_spl_log {
    _Atomic uint64_t prod;
    uint64_t pad1[7];
    _Atomic uint64_t cons;
    uint64_t pad2[7];
    uint64_t rec[TP3_SPL_LOG][8];
} __attribute__((aligned(64))) tp3_spl_log;
enum { TP3_SPL_K_OK = 1, TP3_SPL_K_BAD = 2, TP3_SPL_K_STALE = 3, TP3_SPL_K_MISS = 4 };
/* REF_BAD reasons (bits) */
enum { TP3_SPL_R_HASH = 1, TP3_SPL_R_EPOCH = 2, TP3_SPL_R_CFG = 4, TP3_SPL_R_SERIAL = 8, TP3_SPL_R_COVER = 16, TP3_SPL_R_RANGE = 32,
       TP3_SPL_R_RESIDENT = 64, TP3_SPL_R_DIGEST = 128,
       TP3_SPL_R_TORN = 256,            /* F3: a torn stamp (W0 != W15) on more than N_trip consecutive ticks; one record per run */
       TP3_SPL_R_SNAPKEY = 512 };       /* the snapshot tick of word 11 has no matching entry of RT's own tick history (tick, xe, sid, gold), is in the future, moves backwards, or is older than the window; drive = 1 only; no adoption, the known age is not refreshed */

/* the age observation block of Seg-S, 128 B, written by RT at the end of every X3 tick while drive = 1 and a stamp block is present; one writer, relaxed words, no sequence word.
 * a = n - S in X3 ticks, S = the adopted snapshot tick (stamp word 11), B = floor(24 ms / P). Observation only: nothing reads these words in RT. */
typedef struct { _Atomic uint64_t w[16]; } __attribute__((aligned(64))) tp3_split_age;
enum { TP3_AG_AGE = 0,                  /* a (low 32, saturating) | B << 32; a is 0 until a snapshot tick is adopted in the run */
       TP3_AG_SNAP,                     /* S of the last adoption (0 = none yet) */
       TP3_AG_AMAX,                     /* the largest a seen at a tick check or at an adoption */
       TP3_AG_N_OVER,                   /* miss edges: one per E latch set (reasons below) */
       TP3_AG_N_KEYBAD,                 /* stamps refused for provenance (R_SNAPKEY); the known age is not refreshed */
       TP3_AG_N_STOP,                   /* latch calls whose class mask held STALE (the stored stop requested by the age miss, alone or with other classes) */
       TP3_AG_LAT,                      /* bit 63 latched | reason of the last miss << 32 (1 AGE, 2 FIRST_LATE, 3 PERIOD) | E of the latch (low 32) */
       TP3_AG_MISS_TICK,                /* tick n of the last miss edge */
       TP3_AG_MISS_A,                   /* a at the last miss edge (0 for a period miss with no adoption) */
       TP3_AG_N_FIRST_LATE,             /* miss edges whose reason is FIRST_LATE (the first adoption of a run came with a > B) */
       TP3_AG_N_PERIOD,                 /* miss edges whose reason is PERIOD (a valid period change inside a run) */
       TP3_AG_N_NOACT,                  /* pending age misses evaluated at EVENTS in a state that cannot select a new stop (PENDING, FOLLOW, IDLE, REST, FAULT, X2 not ACTIVE): E latch set, no latch */
       TP3_AG_N_WAKE,                   /* age stops (or no-act evaluations) that waited at least one tick for an EVENTS step (front = 0 on the miss tick) */
       TP3_AG_N_HOLD,                   /* ticks in X2 WAIT with START withheld by the age rules (no snapshot tick adopted in the run, or the E latch) */
       TP3_AG_STOP_TICK,                /* tick n of the last STALE stop request */
       TP3_AG_STOP_S };                 /* S of that request (the measured true snapshot tick of the stop) */
_Static_assert(sizeof(tp3_split_age) == 128u && TP3_AG_STOP_S == 15, "the age block is 16 words");
enum { TP3_AG_R_AGE = 1, TP3_AG_R_FIRST_LATE = 2, TP3_AG_R_PERIOD = 3 };

/* the stamp words (Seg-V, tp3_segv.h) RT reads */
enum { TP3_ST_SEQ = 0, TP3_ST_EPOCH, TP3_ST_CFG, TP3_ST_L, TP3_ST_GFIRST, TP3_ST_GLAST, TP3_ST_SERIAL, TP3_ST_D, TP3_ST_HASH, TP3_ST_SNAP_NS, TP3_ST_PUB_NS,
       TP3_ST_SNAP_TICK = 11,           /* ( of the notes): sn[TP3_SN_TICK] of the very snapshot the checker judged; in the stamp hash; traceability only */
       TP3_ST_SID = 12,                 /* exact sid of the snapshot's first checkpoint, sealed in the stamp */
       TP3_ST_SEQ2 = 15 };
_Static_assert(TP3_ST_PUB_NS == 10 && TP3_ST_SNAP_TICK == TP3_ST_PUB_NS + 1 && TP3_SN_TICK == 1, "stamp word 11 follows pub_ns; the snapshot tick is snapshot word 1");

_Static_assert(sizeof(tp3_snap) == 128u && sizeof(tp3_split_status) == 128u, "S0 split blocks: 128 B each");

/* ---- v15 ( binding latch reading): the X4 COMMAND REPORT, RT -> nRT, appended to Seg-S after the
 * age block. ONE writer (tp3mod.c x4_report, once per tpRunCycle, at the end of the X3 tick: no second clock read, no HAL read of its own); readers: the producer
 * (tp3_prod.c, the job-start snapshot) and the checker (tp3chk.c, the latch history). Nothing in RT reads these words back.
 * Not a reinterpretation of any older word: the checker's snapshot, the split counters, the stamp, the age block and the v14 grant word are untouched.
 *
 * The v18 report block occupies four cache lines. Words 23..29 carry the scout and queue receipt. Seqlock: the writer stores w[BEGIN] = v + 1 (odd: writing), release fence, every body word (relaxed atomic
 * stores), then w[END] = v + 2 (release) and w[BEGIN] = v + 2 (release). A reader loads w[BEGIN] (acquire), the body, an acquire fence, w[END] and w[BEGIN] again:
 * usable only when all three are the same EVEN nonzero value. Any other read (odd, changed, torn, zero) is unusable; the reader may retry within its own bounded wait,
 * RT never spins and never substitutes a value. Versions only grow while the segment is mapped (v15 starts at 0 = never written; 2 is the first usable version).
 *
 * THE LATCH: one read per cycle, in tpRunCycle, of motion's net_feed_scale, feed_hold_flags, the active iseq / route (motionType) / queued enables
 * (COORD: enables_queued, as control.c:396-401), feed_scale, rapid_scale and tp->vLimit. VALID = COORD, no feed_hold_flags bit (hold 1, inhibit 2), not pausing, not
 * aborting, the run direction forward, net finite and >= 0 and not above max_feed_scale squared (motion's own clamps: feed_scale <= max, |adaptive| <= max).
 * Held, inhibited, paused, aborting or reverse: INVALID (w[FLAGS] VALID bit 0, the numeric words keep the LAST VALID latch for the record only: a reader never
 * plans from an invalid report). The latch count (w[LATCH]) increments on: the first valid cycle, every invalid -> valid edge (a FRESH unheld value, never a
 * value carried across a hold), and every valid cycle whose tuple (net bits, feed component bits, rapid component bits, vLimit bits, enables, route) differs from the
 * latched one, the value OR the route / enables ( items 1, 5). A repeated value after a different one is a new count. The count is never reused and never
 * wraps: at TP3_X4_LATCH_MAX the report stays INVALID for the rest of the mapping (fail closed, counted in w[FLAGS] EXHAUSTED). An AF value is only ever seen inside
 * net_feed_scale of the cycle that selected it (control.c reads the adaptive pin only when the active move has AF_ENABLED): no future row is predicted, no pin is
 * read here. The component words are motion's own feed_scale / rapid_scale when FS_ENABLED is in the enables (else 1.0); they are recorded, the authority for a
 * publication is the latched NET of the latch's own route. */
/* integer nanoseconds of the six qualified configurations. */
#define TP3_X4_CREDIT_REV 286u
#define TP3_X4_SCOUT_MAX 16u
#define TP3_X4_WAIT_MAX 13u
#define TP3_X4_K1 3u
#define TP3_X4_BATCH 8u
#define TP3_X4_FIRST_MAX (7u + 1u + TP3_X4_K1)
_Static_assert(TP3_X4_FIRST_MAX == 11u && TP3_X4_FIRST_MAX <= TP3_X4_SCOUT_MAX, "first ACTIVE catch-up fits scout");
/* the servo periods: every whole number of microseconds from 100 us to 2 ms, 62.5 us, and a third of a millisecond */
static inline int tp3_x4_credit_period(uint64_t ns)
{
    return ns == 333333u || ns == 62500u || (ns >= 100000u && ns <= 2000000u && ns % 1000u == 0u);
}

typedef struct { _Atomic uint64_t w[40]; } __attribute__((aligned(64))) tp3_x4_rep;
enum { TP3_X4R_BEGIN = 0,               /* seqlock version, odd while writing */
       TP3_X4R_TICK,                    /* observation tick of the published image (sparse WAIT is flagged) */
       TP3_X4R_VCONS,                   /* Seg-V steps cons (RT's own) at this tick: actual X1-consumed frontier */
       TP3_X4R_VPROD,                   /* Seg-V steps prod RT saw at this tick (acquire); vcons <= vprod */
       TP3_X4R_PLAY_SID,                /* X2's stream sid (0 = no stream) */
       TP3_X4R_PLAY_ST,                 /* X2 state | X3 state << 8 | x3_drive << 16 */
       TP3_X4R_LATCH,                   /* the accepted latch count (0 = no valid latch yet in this mapping) */
       TP3_X4R_LATCH_TICK,              /* the report tick of that latch */
       TP3_X4R_NET,                     /* the latched net_feed_scale, binary64 bits */
       TP3_X4R_FSF,                     /* the latched feed component (feed_scale with FS_ENABLED, else 1.0), bits */
       TP3_X4R_FSR,                     /* the latched rapid component (rapid_scale with FS_ENABLED, else 1.0), bits */
       TP3_X4R_VLIM,                    /* the latched tp->vLimit, bits (0 = no slider limit) */
       TP3_X4R_FLAGS,                   /* TP3_X4F_* of THIS tick (validity is this tick's) | latched enables << 32 | latched route << 40 */
       TP3_X4R_ACT_ISEQ,                /* the active move (current_iseq) at this tick; the latch's own source iseq is in the history entry */
       TP3_X4R_XE,                      /* RT's stream epoch key (X1 epoch: E << 32 | gen) at this tick */
       TP3_X4R_CFG,                     /* RT's configuration epoch (lim_cur) at this tick */
       TP3_X4R_PLAY_G,                  /* X2's playing gidx (the entry at qh; 0 = none) */
       TP3_X4R_PERIOD,                  /* the period argument of this tick, ns */
       TP3_X4R_MAXFS,                   /* [DISPLAY]MAX_FEED_OVERRIDE as motion holds it (maxFeedScale), bits */
       TP3_X4R_TAIL_SID,                /* authorized extension chain, not the played sid */
       TP3_X4R_PENDING_SID,             /* proposal only, or 0 */
       TP3_X4R_PENDING_G,               /* proposal join, or 0 */
       TP3_X4R_HCNT,                    /* latch history entries written (= the latch count; the history below holds the last TP3_X4_HIST) */
       TP3_X4R_SCOUT, TP3_X4R_SCOUT_PROD, TP3_X4R_DEPTH, TP3_X4R_SCOUT_XE,
       TP3_X4R_SCOUT_START, TP3_X4R_SCOUT_HEAD_MASK, TP3_X4R_FD_OVERFLOW,
       TP3_X4R_STARTED_SID,           /* checked WAIT-to-ACTIVE transition in this xe */
       TP3_X4R_PARENT_SERIAL, TP3_X4R_CPROD, TP3_X4R_FLIGHT, TP3_X4R_RATE,
       TP3_X4R_END };              /* the closing copy of the even version */
#define TP3_X4_T7_NS 32000000u
#define TP3_X4_T7_ON_TIME(ns) ((ns) <= TP3_X4_T7_NS)
_Static_assert(TP3_X4_T7_ON_TIME(31999999u) && TP3_X4_T7_ON_TIME(32000000u) &&
               !TP3_X4_T7_ON_TIME(32000001u), "inclusive T7 response boundary");
/* Only under PLAY_TIME or ZERO_PLAY_TIME, word 22 carries the actual sampled T(n)
 * in ns. LATCH still contains the history count for this report. */
#define TP3_X4R_T_NS TP3_X4R_HCNT
#define TP3_X4R_ZERO_T_NS TP3_X4R_HCNT
/* w[FLAGS] low 32 bits */
enum { TP3_X4F_VALID = 1u << 0, TP3_X4F_COORD = 1u << 1, TP3_X4F_HOLD = 1u << 2, TP3_X4F_INHIBIT = 1u << 3, TP3_X4F_PAUSE = 1u << 4, TP3_X4F_ABORT = 1u << 5,
       TP3_X4F_REVERSE = 1u << 6, TP3_X4F_DOMAIN = 1u << 7,   /* DOMAIN: net not finite, negative or above max_feed_scale squared (invalid) */
       TP3_X4F_SPARSE_WAIT = 1u << 18, TP3_X4F_EXHAUSTED = 1u << 8, TP3_X4F_NEW = 1u << 9, TP3_X4F_REST_READY = 1u << 11,
       TP3_X4F_REST_STOPPED = 1u << 12, TP3_X4F_STOP_PROGRESS = 1u << 13, TP3_X4F_REFUSAL_ABORT = 1u << 14,
       TP3_X4F_ZERO_PLAY_TIME = 1u << 15, TP3_X4F_PLAY_TIME = 1u << 17, TP3_X4F_REST_ZERO = 1u << 16 };  /* NEW: the latch count changed on this tick */
#define TP3_X4_LATCH_MAX (1ull << 47)    /* the count is packed as W4 = count << 16 | attempt (EX11): count < 2^48; the report stops latching at 2^47 */
#define TP3_X4_ROUTE_FEED 0u             /* the latched route: motionType != EMC_MOTION_TYPE_TRAVERSE */
#define TP3_X4_ROUTE_RAPID 1u            /* motionType == EMC_MOTION_TYPE_TRAVERSE */

/* the LATCH HISTORY (256 entries x 8 words, 16,384 B; 256 so that an adaptive feed that changes every servo tick still keeps >= 256 ticks of latches for the checker): RT writes entry (count % TP3_X4_HIST) at each new latch, a seqlock per entry: e[0] = count << 1 | 1 (writing),
 * release fence, e[1 .. 7], release store e[0] = count << 1. e: 0 seq | 1 net | 2 feed component | 3 rapid component | 4 vLimit | 5 enables | route << 8 |
 * 6 the source iseq (the active move of the latch tick) | 7 count. A reader that wants count c loads e[0] (acquire) == c << 1, the body, an acquire fence, e[0]
 * again: unchanged and e[7] == c, else the entry is gone (overwritten) or torn: unusable. The checker binds a publication to the latch RT actually recorded. */
#define TP3_X4_HIST 256u
typedef struct { _Atomic uint64_t e[TP3_X4_HIST][8]; } __attribute__((aligned(64))) tp3_x4_hist;
enum { TP3_X4H_SEQ = 0, TP3_X4H_NET, TP3_X4H_FSF, TP3_X4H_FSR, TP3_X4H_VLIM, TP3_X4H_ER, TP3_X4H_ISEQ, TP3_X4H_COUNT };

/* RT report-origin attestations, retained independently of latch changes.
 * A nonzero parent names one actual checked future resident checkpoint. */
typedef struct { _Atomic uint64_t e[TP3_X4_HIST][16]; } __attribute__((aligned(64))) tp3_x4_origins;
#include "tp3_attempt.h"

enum { TP3_X4O_SEQ, TP3_X4O_TICK, TP3_X4O_XE, TP3_X4O_CFG, TP3_X4O_LATCH,
       TP3_X4O_ACT, TP3_X4O_FLAGS, TP3_X4O_ST, TP3_X4O_PARENT, TP3_X4O_G,
       TP3_X4O_HASH, TP3_X4O_X, TP3_X4O_V, TP3_X4O_A, TP3_X4O_JOB, TP3_X4O_W4 };

/* REST_ZERO carries the same stopped frontier for a wait only. REST_READY selects the non-LAND receipt in this origin. X is the
 * executed stop position. At this tagged rest V and A carry integers
 * instead of derivatives (the physical derivatives are both exactly +0). */
/* STOP_PROGRESS: V is the follower time in ns, A the checked current stop piece end time in seconds. */
#define TP3_X4O_FOLLOW_NS TP3_X4O_V
#define TP3_X4O_STOP_PIECE_END TP3_X4O_A
#define TP3_X4O_REST_EFFECTS TP3_X4O_V
#define TP3_X4O_REST_SEQ TP3_X4O_A

/* v18 Seg-S tail. RT owns the report and both histories. The checker owns seals. */
typedef struct {
    tp3_x4_rep rep;
    tp3_x4_hist hist;
    tp3_x4_origins origins;
    /* Checker checkpoint. drained_sid is separately release-published after
     * the abandoned publication's entire candidate prefix and deferred seal. */
    struct { _Atomic uint64_t seq, xe, ccons, vprod, deferred, drained_sid; } __attribute__((aligned(64))) seals;
} __attribute__((aligned(64))) tp3_x4_blk;
_Static_assert(sizeof(tp3_x4_rep) == 320u && TP3_X4R_END == 35 && TP3_X4R_HCNT == 22, "scout and START receipt");
_Static_assert(sizeof(tp3_x4_hist) == 16384u && TP3_X4H_COUNT == 7 && (TP3_X4_HIST & (TP3_X4_HIST - 1u)) == 0u, "v15: the latch history is 256 entries of 8 words");
_Static_assert(sizeof(tp3_x4_origins) == 32768u && TP3_X4O_W4 == 15, "X4 report-origin history");
_Static_assert(sizeof(tp3_x4_blk) == 49536u && __builtin_offsetof(tp3_x4_blk, hist) == 320u &&
               __builtin_offsetof(tp3_x4_blk, origins) == 16704u, "v18 report, latch history and origin history");
#endif
