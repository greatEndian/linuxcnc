/* TP3-R11 model: executor state machine (architecture §A.4, §D.1). */
#ifndef TP3_EXEC_H
#define TP3_EXEC_H
#include "tp3_governor.h"
#include "tp3_ring.h"

#ifndef TP3_ADOPT_PER_TICK                    /* overridable for small-scope exploration (P2.4) */
#define TP3_ADOPT_PER_TICK 4
#endif

#ifndef TP3_MAX_PIECES
#define TP3_MAX_PIECES TP3_MAX_REGIONS
#endif
#define TP3_TK_N 4u             /* pieces made ready ahead of their take-over: two curves, each with the straight piece behind it */
#define TP3_LAND_MAX 0.01            /* P3: largest gap to an exact stop closed by a landing move (mm) */
#define TP3_S_REBASE 65536.0         /* C5: at idle above this |s| (mm, 2^16: ulp 1.5e-11) the path parameter restarts at 0 */

#ifndef TP3_STALL_ROOM
#define TP3_STALL_ROOM 1e-3          /* machine units of room ahead (to the governor's horizon end) above which a stuck tick is a stall, not a wait at the end */
#endif
#ifndef TP3_STALL_TIME_S
#define TP3_STALL_TIME_S 0.1         /* s of consecutive stuck ticks (counted x the executor's period ex->T) before a stall is shown; [UNK] a proposal until a pilot measures it */
#endif
/* STALLED (6) is appended: it exists only as the value of the exec-state PIN (tp3_exec_shown_state). ex->st never holds it,
 * so nothing that reads ex->st (the motion decisions, waiting_planner, starved-ticks) can see it; the others keep their values */
typedef enum { TP3_IDLE, TP3_RUNNING, TP3_HOLDING, TP3_STARVED, TP3_STOPPING, TP3_FAULT, TP3_STALLED } tp3_xstate;
typedef struct { double s0, s1; tp3_piece p; int corner, from_rest; } tp3_xpiece;   /* P3: adopted path piece; corner = it is the rounding of a corner into move p.iseq; from_rest = the tool stands on s0 before it (first piece, or behind an exact stop) */
typedef enum { TP3_FW_NONE, TP3_FW_CHUNK, TP3_FW_HEARTBEAT, TP3_FW_NOSTATE,
               TP3_FW_NONFINITE,              /* C2: the path state became non-finite: stopping from the last finite one */
               TP3_FW_NONFINITE_POSE,         /* C2: the pose at a finite s is non-finite: output held (tp3mod) */
               TP3_FW_STREAM,                 /* (X3Ki): a fault of the X3 stream (tp3mod.c x3_drive_glue only); no behaviour, no field */
               TP3_FW_CYCLE                   /* a realtime cycle over its limit while the machine moved (tp3mod.c, cycle_limit) */
} tp3_fault_why;

typedef struct {
    double T;                      /* servo period */
    uint64_t epoch, next_seq, consumer_next;
    double prev_s1;                /* end of the last adopted chunk (horizon end) */
    tp3_region look[TP3_MAX_REGIONS]; int nlook;   /* adopted regions ahead of (and at) s */
    tp3_region look2[TP3_MAX_REGIONS];             /* D1 (B5): their band-2 limits (= look where there is none) */
    tp3_state x;
    tp3_gov gov, gov_rev;            /* forward and mirrored-frame governor memory */
    int dir;                         /* +1 forward, -1 reverse (switches only at rest) */
    double R_ret;                    /* retention distance behind s for reverse run */
    int sync_phase; double offset, max_track_err, sync_upr; uint64_t sync_q;        /* §F position sync state: 1 wait and start, 2 on the line s = (revs - offset) * upr, upr = the pitch of move sync_q */
    double sync_err;                 /* P3.10 (T12): this tick's position-sync error (0 when not tracking) */
    int sync_follow;                 /* S3 (T12): this tick executed the spindle law's own target (locked, GO, the
                                      * direct profile, no cap below it); 0 while acquiring, limited or braking */
    uint64_t overrun_ticks;
    tp3_xstate st;
    uint32_t stall_ticks;            /* consecutive stuck ticks with room ahead (the stall time is stall_ticks x T, T = ex->T) */
    int stalled;                     /* stall_ticks x T has reached TP3_STALL_TIME_S; a flag beside st, never st itself */
    uint64_t stalls;                 /* rising edges of `stalled` */
    double stall_room;               /* room ahead (machine units) at the latest counted tick; not cleared when the count resets */
    int abort_latched;
    int fault_pending;               /* invalid chunk or lost heartbeat: finish committed motion, FAULT at the horizon end (§D.2) */
    tp3_fault_why fault_why;
    uint64_t hb_last; uint32_t hb_age, hb_timeout; int hb_seen;   /* worker heartbeat; timeout in ticks, 0 = off (H22) */
    _Atomic uint64_t *hb_src;        /* S0 (errata s.2): the planner's beat in the Seg-I producer-counter block; NULL = the ring's own word */
    uint64_t room_defer;             /* S0 (errata s.9): ticks a chunk waited at the room pre-check (no copy, no state change) */
    int seal_check; uint64_t seal_cfg, seal_L;   /* S0 (errata s.2): 1 = every adopted chunk must carry RT's own (cfg_id, L) pair, set by tp3mod.c at each cfg_take; 0 = no check (the harness) */
    tp3_chunk_reason last_reject;
    uint64_t ticks, brake_ticks, switches, rejects, faults, flushed, evicted, sync_input_errors;
    uint64_t lost;                   /* T13: faults because the verified continuation was lost (R9 I6) */
    tp3_mode last_mode;
    /* P3 (sim build): path pieces, exact stops, segment completion. Off (zero) in the protocol-model tests. */
    int require_geom;                /* reject chunks without a path piece */
    int land_enable;                 /* close the last gap to an exact stop with a landing move */
    tp3_xpiece pc[TP3_MAX_PIECES]; int pc_head, npc;   /* ring: piece i is pc[(pc_head + i) % TP3_MAX_PIECES] */
    int gate;                        /* the last adopted chunk ends with an exact stop not reached yet */
    double travel_end;               /* P3.10 (T11): where forward travel must end this tick (stop point or horizon end) */
    int have_iseq, last_seg_end; uint64_t last_iseq;
    uint64_t seg_done_next;          /* every intake record below this one has been run to its end */
    int land_active, land_dir; tp3_state land_origin; tp3_profile land; double land_t, land_target;
    uint64_t landings;
    int have_anchor; tpn_vec anchor;  /* pose the first piece after a reset must start at (set by RT) */
    /* P3.7: target-only feed caps handed to the governor (rebuilt every tick), reverse floor from RT */
    tp3_region soft[TP3_MAX_PIECES]; int nsoft;
    int has_rev_floor; double rev_floor;
    /* the chunk that was rejected last (fault report) */
    uint64_t rej_iseq, rej_last_iseq; int rej_kind, rej_nmid, rej_seg_end, rej_last_seg_end; double rej_s0, rej_s1;
    /* C4 (E6-04): the axis limits intake record iseq was queued with, from RT's own copy (0 = no such record); 0 =
     * no certificate (the protocol-model tests). Every adopted chunk's regions are certified against them. */
    int (*cert_ax)(void *ctx, uint64_t iseq, tpn_axlim *ax); void *cert_ctx;
    tp3_state x_ok;                  /* C2: the last finite end-of-tick state */
    tp3_chunk_reason reject_latched; /* C6: the last rejected chunk's reason in this epoch (last_reject is cleared by every
                                      * adopted chunk) */
    /* (X3Ki; 3.0): the drive's inputs, written only by tp3mod.c (x3_drive_glue), zero for ever with x3_drive = 0 */
    int stream_drive, stream_rest, stream_hold;   /* this tick is stream-driven; X3's rest flag; the governor is held at rest while X2 waits to START */
    tp3_state stream_x;              /* the sample the drive hands in */
    /* C7 / C8 (START gate): the compared span. span_on / span_v are written only by tp3mod.c (x3_drive_glue's neighbour, before tp3_exec_tick), zero for ever with x3_drive = 0 (and then
     * every line below is byte-for-byte the code without them). span_on = 1: forward travel ends at most at span_v (V, the end of the compared span; tp3_exec_travel_end) and the
     * governor's GO advances are admitted only with their fault stop inside it (tp3_governor_tick2c admit). The four counters are cumulative like brake_ticks (not reset by an epoch):
     * brake_to_v = governed forward ticks on which V, not the horizon or a stop point, was the end of travel (span_v < the uncapped end) and the governor's mode was BRAKE (not in FAULT);
     * go_refused / go_budget_out (K4) = the governor's admission refusals, and of them those whose stop-profile build ran out of the tick's budget (tp3_work.go_refused / go_budget_out deltas)
     * brake_to_v counts only a tick that BEGAN moving (a hold at rest is not a brake); span_waits ( E) = governed forward ticks at rest with a forward target that V holds (span_v < the uncapped end, BRAKE, not in FAULT): the wait at V, e.g. before the first TABLE-EQ pass of an epoch (V = 0) */
    int span_on; double span_v;
    uint64_t brake_to_v, go_refused, go_budget_out, span_waits;
    /* v14: the invalidation hook, called BEFORE the epoch E changes (first statement of tp3_exec_new_epoch: the module's new_epoch_now and the abort-at-rest discard inside
     * tp3_exec_tick), BEFORE every executor FAULT / fault_pending latch and BEFORE the abort latch (site = TP3_EX_INV_*); the module wires X3's grant revoke here (tp3_x3_revoke: O(1), at most one atomic
     * exchange and only while a grant is live). NULL = none (harness). Appended at the END: no earlier member moves */
    void (*inval_fn)(void *ctx, uint32_t site); void *inval_ctx;
    /* v28: section-local s. A stop_end chunk closes a section; the next section's chunks start at +0.0, after tp3_exec_section_enter has moved every stored s word by -prev_s1 */
    int sec_closed;                  /* the last adopted chunk had piece.stop_end (whatever its piece kind) and no rebase has happened since */
    int sec_ext;                     /* set once by the module: 1 = x3_drive, X3's job transition grants tp3_exec_section_enter (adopt only waits); 0 = adopt enters at the exact-stop gate */
    uint32_t sec_ord;                /* rebases in this program epoch: the section number published in Seg-I rt_sec_w */
    uint64_t sec_waits;              /* adopt passes that waited at a section boundary for the job transition */
    double wire_s1; uint32_t wfr, fr;   /* tp3_frame.h: the end of the last adopted chunk as it came and its frame; the frame of every position in here: that of the step being played */
    double rebase_L;                 /* the L of the latest rebase (sec_ord moved with it): the tick translates its pre-adoption position baselines (s_start, the reverse floor of the inputs) by it */
    uint64_t pf_cn;                  /* consumer_next + 1 of the head chunk whose successor preflight passed (0 = none; consumer_next only grows, so a stale value never matches) */
    int pf_sck; uint64_t pf_scfg, pf_sL;   /* the ACTIVE seal pair (seal_check, seal_cfg, seal_L) under which the cached preflight (pf_cn) passed; a cache hit needs consumer_next + 1 AND this pair equal to the live pair, else sec_preflight runs again before any shift (RT-private, not shared) */
    int sec_pend;                    /* driven only. X3 granted the section entry (its words are already in the next section's frame, so the producer can publish and the checker seal the successor) but the successor is not authenticated yet: the executor keeps its own frame and adds prev_s1 to X3's stream position until tp3_exec_section_enter commits. Cleared by the commit and by a new epoch */
    /* The next pieces, made ready while the window is full (tp3_exec.c take_ahead): realtime's own copies and the checks of adopt on them, one portion per cycle. Those of ring index consumer_next to end - 1 have passed every check; the one
     * of index end is in work: at = its next portion, why = the first check that failed, wf = the frame of its numbers. The piece of index i lies in c[i % TP3_TK_N]. All of it counts only for the state it was begun in: on, the epoch, the frame
     * of the positions, the seal. Pieces taken over with all, some or none of their checks made before: ready, part, whole */
    struct { uint64_t end, ep, cfg, L; uint32_t fr, wf; int on, sck, at; tp3_chunk_reason why; tpn_axlim ax; tp3_cert_parts pt; tp3_chunk c[TP3_TK_N]; } tk;
    uint64_t tk_ready, tk_part, tk_whole;
    /* the start of a thread run ahead while the tool stands (ahead_tick). st: 0 not begun, 1 under way, 2 done; tries: how often begun (ahead_again); dn: the change of speed it was begun again for; near: the tool has waited in front of the angle; q: the move whose pitch upr is; x, g: the tool and its governor there; rev: turns of the spindle since its start; off, upr: the line of the groove
     * there, off from offset on; at: the count, from offset on, at which the tool has to start; from: where it starts; send: from this place on it is on the line; n: the speed of the spindle it was made for; seq: next_seq of the cycle before */
    struct { int st, tries, near; uint64_t seq, q; tp3_state x; tp3_gov g; double rev, off, upr, at, from, send, n, dn; } fore;
    double (*pitch_of)(void *ctx, uint64_t iseq);    /* the pitch of intake record iseq, 0 = not a move of a thread; ctx = cert_ctx; NULL = the pitch of the inputs (harness) */
    /* synchronized outputs (M62, M63, M67), counted in intake records. out_due: records below it have begun, the module applies their outputs (only grows within an epoch).
     * out_hold, out_reach: from the pieces at the end of the last tick: the lowest record whose start is still ahead (the middle of its corner's rounding), UINT64_MAX = none;
     * one past the last record the motion has entered (at a join or mark: on it or behind it; corner: from the middle of its rounding on; behind a standstill: a step past it), 0 = none.
     * It is taken from where the step ended, whatever the speed is there, and before a discard of the epoch */
    uint64_t out_due, out_hold, out_reach;
    /* a position to be given out, if the module allows it: the last one of a stop that came to rest in this very cycle, worked out while its piece is still there (the epoch is discarded in the same cycle); 1 in last_ok = there is one */
    int last_ok; tpn_vec last;
} tp3_exec;
enum { TP3_TK_COPY = 0, TP3_TK_FORM, TP3_TK_LINK, TP3_TK_PARTS0, TP3_TK_PARTS1, TP3_TK_CERT, TP3_TK_READY };      /* the portions, in the order of the checks */
enum { TP3_EX_INV_EPOCH = 1, TP3_EX_INV_FAULT = 2, TP3_EX_INV_ABORT = 3 };   /* v14: the inval_fn sites */

/*  stall alarm, O(1) each, no libm; tp3_exec_tick calls them (and the unit tests call the same code). The stall TIME is counted,
 * not a tick number: every stuck tick compares stall_ticks x ex->T (the period the executor really ticks with; tpSetCycleTime
 * updates it) with TP3_STALL_TIME_S, so a period change cannot leave a stale tick count behind.
 * clear: counter and flag to 0 (new epoch, FAULT, any tick that is not counted).
 * count: called at the END of the tick, after ex->st is final and not changed here: a stuck tick (see C7) that ends in RUNNING or
 * STARVED, with work pending (nlook > 0) and room ahead (> TP3_STALL_ROOM), adds 1 and sets `stalled` (stalls counts the rising edge)
 * once stall_ticks x T >= TP3_STALL_TIME_S; every other tick clears. A NaN T never reaches the time (the comparison is false: no stall).
 * The RUNNING / STARVED test in shown_state is not dead code: pose_fault (tp3mod.c) writes ex->st (FAULT) outside the executor tick.
 * shown_state: the state for the exec-state pin and the one ERR line: 6 (STALLED) while `stalled` and ex->st is RUNNING or STARVED,
 * else ex->st itself. Nothing else may use it. */
static inline void tp3_stall_clear(tp3_exec *ex)
{
    ex->stall_ticks = 0;
    ex->stalled = 0;
}
static inline void tp3_stall_count(tp3_exec *ex, int stuck, double room0)
{
    if (stuck && ex->nlook > 0 && room0 > TP3_STALL_ROOM && (ex->st == TP3_RUNNING || ex->st == TP3_STARVED)) {
        if (ex->stall_ticks < 0x7fffffffu) ex->stall_ticks++;
        ex->stall_room = room0;
        if (!ex->stalled && (double)ex->stall_ticks * ex->T >= TP3_STALL_TIME_S) { ex->stalled = 1; ex->stalls++; }
    } else tp3_stall_clear(ex);
}
static inline tp3_xstate tp3_exec_shown_state(const tp3_exec *ex)
{
    return ex->stalled && (ex->st == TP3_RUNNING || ex->st == TP3_STARVED) ? TP3_STALLED : ex->st;
}

typedef struct {
    double v_target;                 /* path speed request; negative = reverse run (adaptive feed < 0) */
    int pause, abort;
    int sync_mode, sync_keep;        /* 0 none, 1 velocity sync (a cut in feed per revolution that stands alone: v_target follows the spindle), 2 position sync (G33); sync_keep: the thread is under way since its index, also while sync_mode is 0 */
    double spindle_revs, spindle_speed, upr;   /* measured phase (rev), speed (rev/s), gear ratio */
    double angle;                              /* a thread: how far behind the index it starts, in turns (D word of G33 and G76) */
    /* P3.7 (zero = off): the pieces' programmed feed x feed_scale as look-ahead caps (target only); a reverse
     * run goes no further back than rev_floor (the oldest move RT still knows). D1: feed_scale above 1 (the net
     * feed scale asks for more than the programmed feed) lets the governor search band 2 beside band 1 */
    int feed_caps; double feed_scale;
    int has_rev_floor; double rev_floor;
} tp3_inputs;
typedef struct { tp3_state x; tp3_xstate st; tp3_mode mode; double s_end; uint64_t epoch; } tp3_trace;

/*  (closes ): the ONE entry into the next section; the physical shift (s -= prev_s1 in every stored word, sec_ord++) is static in tp3_exec.c and runs only from here, only after the full successor
 * preflight (checksum, exact epoch, exact seq, the active seal pair, a section-opening head chunk present) on the chunk at the ring head. granted = 1: the caller owns the transition (the X3 grant of the driven module;
 * adopt itself in the direct mode); granted = 0: adopt in the driven mode, which may only wait for the grant. Callable every tick until it stops returning WAIT. O(1): one head copy at most once per head chunk. */
enum { TP3_SEC_DONE = 0, TP3_SEC_WAIT = 1, TP3_SEC_REJECT = 2, TP3_SEC_FAULT = -1 };
int tp3_exec_section_enter(tp3_exec *ex, tp3_ring *ring, int granted);
/* DONE: shifted, sec_ord + 1. WAIT: nothing changed (successor absent or stale head, or not granted yet; sec_waits + 1). REJECT: nothing changed, the head chunk (or the state) is not a valid successor: the executor tick's
 * validation rejects it with the reason of record. FAULT: the rest precondition is broken at the commit, FAULT latched, nothing shifted */
int tp3_exec_init(tp3_exec *ex, double T);        /* setup only (not RT); -1 if T is not in (0, 0.1] s */
void tp3_exec_tick(tp3_exec *ex, tp3_ring *ring, const tp3_inputs *in, tp3_trace *out);
/* the step played now has the numbers of the next frame of a long path (tp3_frame.h): every position kept here follows */
void tp3_exec_frame_next(tp3_exec *ex);
/* 1 = the head chunk is adopted or discarded by the next tp3_exec_tick (read only, O(1)) */
int tp3_exec_chunk_due(const tp3_exec *ex, tp3_ring *ring);
/* 1 if a verified continuation exists in the current direction (committed stop or viable state) */
int tp3_exec_band2(const tp3_exec *ex);   /* D1 (B5): some adopted region has distinct band-2 limits */
/* C2: all nine components of a pose are finite */
int tp3_exec_pose_ok(const tpn_vec *p);
/* P3: the adopted piece that holds s (the last one whose s0 <= s), or 0 */
const tp3_xpiece *tp3_exec_piece_at(const tp3_exec *ex, double s);
/* P3.8c: the pose (and its direction along s) of piece q at s; a tap piece goes down its line and back */
void tp3_exec_piece_pose(const tp3_xpiece *q, double s, tpn_vec *p, tpn_vec *d1);
/* P3.8c: at rest on the start of a tap piece: the tap ran (RT's tap mode), continue at its end; 1 if done */
int tp3_exec_skip_tap(tp3_exec *ex);
/* P3.7: the piece being traversed in direction dir: backwards from a junction, the one behind it */
const tp3_xpiece *tp3_exec_piece_dir(const tp3_exec *ex, double s, int dir);
/* P3.7: the intake record at s (a blend belongs to the move after it); 0 if no piece holds s */
int tp3_exec_move_at(const tp3_exec *ex, double s, uint64_t *iseq);
/* P3.7: where record iseq starts among the retained pieces; 0 if it is not retained */
int tp3_exec_move_start(const tp3_exec *ex, uint64_t iseq, double *s);
/* P3.7: the end of travel in the current direction: forward the horizon or the first stop point ahead (a
 * junction the planner published as a stop, inside the adopted path after a reverse run), backward the start
 * of retention, the reverse floor or the first stop point behind; *stop_point: that end is a stop point.
 * C7 (START gate): forward with ex->span_on the end is min(that, span_v) (V, the compared span; *stop_point is left as it was); reverse unchanged */
double tp3_exec_travel_end(const tp3_exec *ex, int dir, int *stop_point);
/* discard the epoch at rest (abort completion, tpClear, tpSetPos): flush the ring, epoch += 1, empty windows */
void tp3_exec_new_epoch(tp3_exec *ex, tp3_ring *ring);
#endif
