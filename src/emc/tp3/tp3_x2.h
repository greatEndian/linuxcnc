/* tp3_x2.h: X2 = the RT player of the checked 1 ms stream in SHADOW mode (X2-SPEC.r3, sha16 88dc30eb9621ea0f, errata E3-1 .. E3-3).
 * Each servo tick RT takes the entry whose 1 ms step holds the tick time out of a private queue of checked copies, evaluates the pieces of
 * that step with the SAME piece function the check uses (tp3_piece.h) from the anchor the check carried, writes the played (x, v, a) to the
 * play log (shared memory) and counts. It drives no motion. Header shared by tp3mod.c (RT), tp3_x2.c and the user-space readers through
 * tp3_shm.h (which includes this file and tp3_x1.h; this file includes tp3_x1.h only, so there is no include cycle, r3 s.2.8 [E-14]).
 * Names: every macro and enumerator is TP3_X2_*; the include guard TP3_X2_H has no enumerator of that spelling (r3 s.2.8 [E-16]).
 * Nothing here allocates, prints, blocks or calls libm; RT headers only (tp3_port.h through tp3_x1.h). */
#ifndef TP3_X2_H
#define TP3_X2_H
#include "tp3_x1.h"
struct tp3_x3;                          /* X3 (tp3_x3.h): reached only through the pointer x3p below */

#define TP3_X2_K_WAIT_SUPERSEDE 24u /* 19..23 belong to X3 transition and grant records */
#define TP3_X2_K_WAIT_SHORT 27u
#define TP3_X2_K_STALE_START 28u
#define TP3_X2_PQ 128u                  /* queue slots (r3 s.2.2, a power of two: the index is qh & (PQ - 1)) */
#define TP3_X2_METAW 13u                /* meta words per slot */
#define TP3_X2_PLOG 8192u               /* play log records (r3 s.2.7, a power of two) */
#define TP3_X2_RECW 8u                  /* words per play record */
#define TP3_X2_NCNT 28u                 /* counters (r3 s.2.7), packed two per word in words 0 .. 13 of status block 2 */
#define TP3_X2_LEAD_DEFAULT 8u          /* x2_lead default (r3 s.2.4) */
#define TP3_X2_STEP_NS 1000000u         /* the grid step: 1 ms in ns (r3 s.2.3) */
#define TP3_X2_P_MAX 100000000          /* largest valid period, ns (r3 s.2.3 [V27-4]); the smallest is 1 */
#define TP3_X2_G0_MAX (1ull << 40)      /* largest HEAD gidx accepted for play (r3 s.2.3 [C-11], s.3.2 gate 3) */
#define TP3_X2_RANGE_TICKS (1ull << 32) /* the play ends when n - n0 exceeds this (r3 s.2.3) */
#define TP3_X2_TIMEOUT_NS 20000000u     /* start timeout, 20 ms (r3 s.2.4) */
_Static_assert(TP3_X2_TIMEOUT_NS == 160u * 125000u, "E3 START window");
#define TP3_X2_STEPLEN_TOL 1e-12        /* STEPLEN tolerance, s (r3 s.3.3) */
#define TP3_X2_STEPLEN_NOM 1e-3         /* the nominal step length, s (the C literal 1e-3, r3 s.3.3) */
#define TP3_X2_GMASK 0xFFFFFFFFFFFFull  /* gidx is 48 bits in a play record (r3 s.2.7 [E-4][V27-8]) */
#define TP3_X2_OPS_PIECE 21u            /* counted play work: floating-point operations per piece (r3 s.2.5: 19 + 1 + 1) */
#define TP3_X2_OPS_DT 1u                /* .. and the one division for dt */

/* state of the stream */
enum { TP3_X2_ST_NOSTREAM = 0, TP3_X2_ST_WAIT = 1, TP3_X2_ST_ACTIVE = 2, TP3_X2_ST_ENDED = 3 };
/* play record kinds (r3 s.2.7) */
enum { TP3_X2_K_SAMPLE_ANCHOR = 1, TP3_X2_K_SAMPLE_PARTIAL = 2, TP3_X2_K_HOLD = 3, TP3_X2_K_START = 4, TP3_X2_K_END = 5, TP3_X2_K_COMMIT = 6,
       TP3_X2_K_REFUSE = 7, TP3_X2_K_RESUME = 8, TP3_X2_K_START_P = 9 };
/* refusal reasons (word 6 of a REFUSE record, one bit each; r3 s.2.8 lists the names, not the values: the values follow the order of that list) */
enum { TP3_X2_R_PENDING = 1, TP3_X2_R_ORPHAN = 2, TP3_X2_R_ILLEGAL = 4, TP3_X2_R_FORMAT = 8, TP3_X2_R_STEPLEN = 16, TP3_X2_R_ROOM = 32 };
/* end reasons (word 6 of an END record; same remark on the values) */
enum { TP3_X2_E_REFUSED = 1, TP3_X2_E_EPOCH = 2, TP3_X2_E_PERIOD = 3, TP3_X2_E_RANGE = 4, TP3_X2_E_EMPTY = 5 };
/* flags of a play record (bits 56-63 of word 2) */
enum { TP3_X2_F_NOSTART = 1, TP3_X2_F_TRUNC = 2 };   /* NOSTART: bit 0 of an END record; TRUNC: bit 1 of a REFUSE record (r3 s.2.7) */
/* counter numbers, in the order of the list of r3 s.2.7 ([V27-15]): counter k is word k / 2, low half for even k, high half for odd k */
enum { TP3_X2_C_STARTED = 0, TP3_X2_C_START_TIMEOUTS, TP3_X2_C_ENDED_REFUSED, TP3_X2_C_ENDED_EMPTY, TP3_X2_C_ENDED_EPOCH, TP3_X2_C_ENDED_PERIOD,
       TP3_X2_C_ENDED_RANGE, TP3_X2_C_ENDED_HOLD_TICKS, TP3_X2_C_SAMPLES_ANCHOR, TP3_X2_C_SAMPLES_PARTIAL, TP3_X2_C_HOLD_TICKS,
       TP3_X2_C_LATE_EVENTS, TP3_X2_C_LATE_RESUMES, TP3_X2_C_STALE, TP3_X2_C_SKIPPED, TP3_X2_C_COMMITS, TP3_X2_C_REFUSE_ILLEGAL,
       TP3_X2_C_REFUSE_STEPLEN, TP3_X2_C_REFUSE_ORPHAN, TP3_X2_C_REFUSE_PENDING, TP3_X2_C_REFUSE_FORMAT, TP3_X2_C_PQ_FULL_TICKS,
       TP3_X2_C_PQ_MAX, TP3_X2_C_PLAY_LOG_DROPPED, TP3_X2_C_ANCHOR_BAD, TP3_X2_C_TICK_SKEW, TP3_X2_C_PAST, TP3_X2_C_PERIOD_CHG };

/* ---- shared memory blocks (r3 s.2.7); two cache lines of control for the log, 64-byte aligned ---- */
typedef struct {
    _Atomic uint64_t pprod;             /* RT: next record it writes */
    uint64_t pad1[7];
    _Atomic uint64_t pcons;             /* reader: next record it releases */
    uint64_t pad2[7];
    uint64_t rec[TP3_X2_PLOG][TP3_X2_RECW];   /* word 0 tick n | 1 sid | 2 G (bits 0-47) kind (48-55) flags (56-63) | 3 x | 4 v | 5 a | 6 kind-dependent | 7 n */
} __attribute__((aligned(64))) tp3_x2_plog;           /* 128 + 8,192 x 64 = 524,416 B */
typedef struct {                        /* 128 B, RT writes (relaxed): words 0 .. 13 counters (two per word), 14 work / ns, 15 smallest slack */
    _Atomic uint64_t w[16];
} __attribute__((aligned(64))) tp3_x2_status;

/* ---- the private queue (r3 s.2.2) ---- */
typedef struct {                        /* meta block: 13 words */
    double anc[3];                      /* the carried state E at the start of the step (the HEAD: its declared state) */
    double end[3];                      /* E after the step */
    double sumh;                        /* sum of h of the step pieces, piece order */
    uint64_t commit_tick;
    uint64_t flags;                     /* the entry's header flags */
    uint64_t epoch;                     /* [V27-5] the epoch key X1 held when the entry committed */
    uint64_t msum;                      /* X3: anc, end, sumh, sid, stop end, epoch, flags, checked W11 */
    uint64_t spare;
    uint64_t sid;                       /* checked publication identity, not the queue's newest sid */
} tp3_x2_meta;
typedef struct {
    uint64_t W[TP3_X1_SLOTW];           /* the check's working buffer IS the slot: 13 header words, then step pieces (j, h), then stop pieces */
    tp3_x2_meta m;
} tp3_x2_slot;                          /* 8,576 + 104 = 8,680 B */

/* ---- the player state (static in tp3mod.c, never named x2: r3 s.2.8 [E-16] (3)) ---- */
#if !defined(TP3_MUTANT_S4G_OFF) && defined(TP3_RTAPI)
#define TP3_S4G_X2 1                    /* the two private counters of tp3_x2 exist in the RT objects (-DTP3_RTAPI) only; -DTP3_MUTANT_S4G_OFF removes them (the Base v14 struct) */
#endif
typedef struct tp3_x2 {
    tp3_x2_slot pq[TP3_X2_PQ];          /* 1,111,040 B; the first member */
    /* wiring (set by tp3_x2_init) */
    tp3_x1 *chk;                        /* the X1 check this player plays after */
    tp3_x2_plog *pl;
    tp3_x2_status *ss;
    uint32_t lead;                      /* x2_lead: steps queued behind the HEAD that start the play */
    /* time and stream */
    uint64_t n;                         /* tick counter: calls of tp3_x2_tick (r3 s.2.1 [E-11]) */
    int st;                             /* TP3_X2_ST_* */
    int closed;                         /* a step of the stream was refused (s.3.2) */
    int held;
    uint64_t started_sid;               /* actual START, retained to the epoch flush */
    int started_flag;                   /* 1 once the START record was logged for the stream [E-3] */
    uint64_t sid;
    uint64_t tail_sid;                  /* publication authorized to extend the checked queue */
    uint64_t oldest_change_tick, superseded_sid, wait_stamp_sid;
    uint32_t latch_ring_short, wait_stale_start;
    uint64_t takeover_next;             /* next tick's grid index, valid only if takeover_ok */
    int takeover_ok;
    unsigned char slot_id[TP3_X2_PQ]; /* permutation of private physical slots */
    /* At most four successive publications are representable on the wire.
     * Slots belong to X2. Positions are logical, independent of slot_id. */
    struct { uint64_t pos, g, sid; } joins[4];
    unsigned join_head, join_count;
    uint64_t queue_revision;  /* advances before any checked-slot replacement */
    struct {
        uint64_t revision, pos, sid, xe, cfg, w11, msum, tick, entry, hash;
        unsigned cursor, physical;
        int verified, corrupt;
    } check_parent;
    struct {
        uint64_t sid, parent_sid, parent_hash, parent_serial, parent_pub, g, xe, cfg, job, pub, w4;
        uint64_t parent_revision, parent_pos, parent_tick;
        unsigned parent_physical;
        int zero, fifo;
        double send;
        uint64_t seam[3];
    } proposal;                         /* a HEAD proposal is never itself a queue entry */
    int tail_zero;
    double zero_origin, zero_send;
    uint64_t g0;                        /* the HEAD's gidx */
    uint64_t n0;                        /* origin tick */
    long long off_ns;                   /* n0 * P - 1,000,000 * g0 (64-bit signed) */
    long long P;                        /* the period at the origin, ns */
    long long P_now;                    /* the period argument of this tick */
    uint64_t epoch;                     /* [V27-5] the epoch key of the stream, set at START */
    uint64_t epoch_arg;                 /* the epoch argument of this tick */
    uint64_t qh, qt;                    /* queue head and tail (counts; the slot is index & (PQ - 1)) */
    uint64_t nstep_q;                   /* resident steps; WAIT lead and v14 drain accounting */
    uint32_t wait_ticks;                /* [V27-4] the start timeout in ticks, computed once at WAIT entry */
    uint64_t wait_n0;                   /* the tick on which the HEAD was committed */
    uint64_t hG;                        /* the gidx waited for at the latest HOLD tick [E-13] */
    int sampled;                        /* the entry at qh has been sampled at least once: it is then popped without a skipped / stale count (r3 s.3.5 "never sampled") */
    double out_x, out_v, out_a;         /* the last output */
    double e0[3]; uint32_t e0_fr;       /* the HEAD's declared state E0 and the frame of its numbers (tp3_frame.h) */
    /* anchor chain test */
    int have_last;
    uint64_t last_gidx;
    uint64_t last_end[3]; uint32_t last_fr;     /* bits of the end state of the last committed entry, and the frame of its numbers (tp3_frame.h) */
    /* reported-only measures (status block 2 words 14, 15) */
    uint64_t need_tick;                 /* the tick of the first HOLD that waited for hG */
    uint64_t slack_G;                   /* the gidx whose slack was last taken */
    int slack_min;                      /* smallest commit-to-need margin, ticks (32-bit signed) */
    uint32_t work_max;                  /* largest counted play work of any tick, operations */
    uint32_t ns_max;                    /* largest ns of the play part of a tick */
    uint32_t cnt[TP3_X2_NCNT];          /* the counters (saturating u32) */
    /* X3: all four are 0 / NULL with x3_enable = 0, and then no code of tp3_x2.c behaves differently (W3-14) */
    struct tp3_x3 *x3p;                 /* NULL = X3 off: the X3 commit gates, the msum and the flush hook are skipped */
    uint32_t room_m;                    /* M-1 / D-5: popped entries kept addressable; the room test is qt - qh < PQ - room_m (set by X3 every tick) */
    int start_hold;                     /* D-9 / R5: 1 = a due START is withheld (a stop level is true) */
    int start_blocked;                  /* set by wait_check when a due START was withheld; X3 reads and clears it */
    uint32_t hcap_defer;                /* S0 (errata s.9): ticks the room rule deferred a new entry because qt - qh >= TP3_X2_HCAP + 1; a split counter (Seg-S), not one of the 28 */
#ifdef TP3_S4G_X2
    /* private to this module instance (never in a shared-memory struct, never in the 28 counters). Both are zeroed by tp3_x2_init (memset) and by nothing else: module-load lifetime,
     * monotone (the count saturates at TP3_U32_MAX in wait_check; the reason mask is the LATEST value). They exist in the RT objects only (TP3_S4G_X2, defined above the struct): the one tp3_x2
     * instance (x2s) lives in tp3mod.so, and the user-space objects (tp3planner, tp3_prod, ... include this header through tp3_shm.h) keep the Base v14 declaration, so their debug info and their bytes do not change */
    uint32_t ovr_start_blocked;         /* cumulative ticks on which a DUE START was withheld while an override-scout reason (TP3_X2_OVR_HOLD_*) was active; a subset of the ticks start_blocked covers */
    uint32_t ovr_start_reason;          /* TP3_X2_OVR_HOLD_* bit mask of the scout reasons active on the LATEST such withholding (latest value, not an OR over time) */
#endif
} tp3_x2;
/* the override-scout hold reasons of wait_check (the conditions that set start_hold in its scout block), one bit each */
#define TP3_X2_OVR_HOLD_NO_STAMP     0x01u  /* !count: the head step carries no override count */
#define TP3_X2_OVR_HOLD_AHEAD_LATCH  0x02u  /* count > x->latch: the head step is ahead of the latched command */
#define TP3_X2_OVR_HOLD_CMD_INVALID  0x04u  /* !x->command_valid */
#define TP3_X2_OVR_HOLD_SID_MISMATCH 0x08u  /* p->wait_stamp_sid != p->sid */
#define TP3_X2_OVR_HOLD_CHANGE_WAIT  0x10u  /* count < x->latch and the change has not been stable for wait_ticks */

#define TP3_X2_HCAP 9u                  /* S0: committed unplayed entries without the playing one (HEAD + lead 8), the deferral bound of the room rule */

/* compile-time layout checks (r3 s.2.2 [E-9]). No literal sizeof(tp3_shm) is asserted (erratum E3-4: r3's 4,227,936 is not a multiple of 64); the
 * checks of the whole segment (sizeof % 64, the offsets of x2_plog and x2_stat) are in tp3_shm.h after the struct, and tp3mod.c prints the total. */
_Static_assert(sizeof(tp3_x2_meta) == 8u * TP3_X2_METAW, "X2 meta block must be 13 words");
_Static_assert(sizeof(tp3_x2_slot) == 8680u, "X2 queue slot must be 8,680 B");
_Static_assert(sizeof(tp3_x2_slot) * TP3_X2_PQ == 1111040u, "X2 queue must be 128 x 8,680");
_Static_assert(sizeof(((tp3_x2 *)0)->pq) == 1111040u, "X2 queue member pq must be 1,111,040 B");
_Static_assert(sizeof(((tp3_x2_plog *)0)->rec[0]) == 64u, "X2 play record must be 64 B");
_Static_assert(sizeof(tp3_x2_plog) == 524416u, "X2 play-log block must be 128 + 8,192 x 64 = 524,416 B");
_Static_assert(sizeof(tp3_x2_status) == 128u, "X2 status block 2 must be 128 B");
_Static_assert(TP3_X2_NCNT == 28u, "X2 has 28 counters, packed two per word in words 0 .. 13");
_Static_assert((TP3_X2_PQ & (TP3_X2_PQ - 1u)) == 0u && (TP3_X2_PLOG & (TP3_X2_PLOG - 1u)) == 0u, "PQ and the log depth are powers of two");

/* setup (not RT; module load or harness start): zeroes the state, wires x1 / the two blocks, sets x1->x2p, aims x1->W at pq[0].W and touches
 * every page of *p so that no first-touch fault falls into the servo thread (r3 s.2.8 [V27-16]). Returns 0, or -1 when lead is outside
 * 1 .. TP3_X2_PQ - 1 (r3 s.1 [E-9]; nothing is changed then). Call it after tp3_x1_init. */
int tp3_x2_init(tp3_x2 *p, tp3_x1 *chk, tp3_x2_plog *pl, tp3_x2_status *ss, uint32_t lead);
/* one servo tick (r3 s.2.1): n + 1; play; X1's tp3_x1_tick (the check and the commits); the start rule; the status block.
 * period_ns is the period argument of tpRunCycle. */
void tp3_x2_tick(tp3_x2 *p, uint64_t epoch, uint32_t budget, double ex_x_s, int ex_nlook, long period_ns);
/* the three hooks X1 calls when x1.x2p != NULL (tp3_x1.c): the commit hook (last statement of entry_done; 0 = committed, else the refusal
 * reason TP3_X2_R_*), the room test before X1 starts an entry (1 = room, 0 = the queue is full: counted), the flush at the end of tp3_x1_new_epoch */
int tp3_x2_commit(tp3_x2 *p, tp3_x1 *x);
int tp3_x2_prepare_commit(tp3_x2 *p, tp3_x1 *x, unsigned *left, int *attempted);
static inline void tp3_x2_queue_changed(tp3_x2 *p)
{
    if (p->queue_revision != ~0ull) p->queue_revision++;
    p->check_parent.cursor = 0;
    p->check_parent.verified = 0;
}
int tp3_x2_room(tp3_x2 *p, const tp3_x4_header *h);
void tp3_x2_new_epoch(tp3_x2 *p);
void tp3_x2_cancel_proposal(tp3_x2 *p);

/* ---- the interface X3 uses ( rows D-4 .. , M-1 .. M-10; tp3_x3.c is the only caller) ---- */
static inline tp3_x2_slot *tp3_x2_slot_of(tp3_x2 *p, uint64_t q) { return &p->pq[p->slot_id[q & (TP3_X2_PQ - 1u)]]; }   /* D-3 */
static inline void tp3_x2_cnt_inc(tp3_x2 *p, unsigned k) { if (p->cnt[k] != TP3_U32_MAX) p->cnt[k]++; }
/* one play-log record (M-9: kinds 10 .. 16 use it too): the same writer as the X2 records */
void tp3_x2_log(tp3_x2 *p, uint32_t kind, uint32_t flags, uint64_t sid, uint64_t gidx, uint64_t w3, uint64_t w4, uint64_t w5, uint64_t w6);
/* the state at dt seconds into the step of entry e (D-7); returns the counted work */
uint32_t tp3_x2_sample(tp3_x2 *p, const tp3_x2_slot *e, uint32_t r, double dt, double *ox, double *ov, double *oa);
/* X2's end_stream, used for the guards of the X3 play (epoch key, period, range) */
void tp3_x2_end(tp3_x2 *p, uint32_t reason);
/* the START rule at the end of a tick (D-9); withheld while p->start_hold */
void tp3_x2_wait(tp3_x2 *p);
/* the status block 2 write of the end of a tick */
void tp3_x2_status_write(tp3_x2 *p);
/* the four hooks X2 calls into X3 when p->x3p != NULL (tp3_x3.c): HEAD gates NOTREST / RESUMESTATE (0 = go on, else the refusal reason,
 * already counted and logged by X3), the STOPPING gate for a step (same), a refused step of the active stream (sets the REFUSE flag), the flush */
int tp3_x3_gate_head(struct tp3_x3 *q, tp3_x2 *p, tp3_x1 *x);
int tp3_x3_gate_step(struct tp3_x3 *q, tp3_x2 *p, tp3_x1 *x);
int tp3_x3_parent_meta_ok(const struct tp3_x3 *q, const tp3_x2_slot *s);
void tp3_x3_refused(struct tp3_x3 *q);
void tp3_x3_flush(struct tp3_x3 *q);
/*  (X3Ki): the COVER wait X1 asks before it completes a step entry (1 = wait; 0 whenever X3 does not drive or X2 is not ACTIVE: tp3_x2_cover_wait is the wrapper X1 calls,
 * tp3_x3_cover_wait the X3 predicate behind it), and the pre-START cap of the room rule (1 = X2 is WAIT with `lead` steps queued and X3 drives: X1 starts no new entry) */
int tp3_x2_cover_wait(tp3_x2 *p, double s_from, double x_end);
int tp3_x3_cover_wait(struct tp3_x3 *q, double s_from, double x_end);
int tp3_x3_wait_cap(struct tp3_x3 *q);
int tp3_x2_internal_stop(tp3_x2 *p, double s);
int tp3_x3_internal_stop(struct tp3_x3 *q, double s);
#endif
