/* tp3_x3.h: X3 = the RT stored-stop follower (sha16 6b9ddf1f294bc369, + erratum  AMENDMENT 1).
 * RT latches a stop trigger, keeps the stop of the last adopted step (X2's queue slot, re-verified once at the latch tick) and follows it to rest
 * with the same piece function as the check and the play; it snaps to (x_r, +0, +0), waits at rest and resumes from a replanned stream.
 * It computes no braking law. Kit X3Ki adds the DRIVE stage (sha16 993cb138cf87ffc1; x3_drive = 1: tp3mod.c hands X3's one drive output to the executor every tick); with x3_drive = 0 every drive member and
 * branch of this file is inert (q->drive = 0) and nothing is commanded.
 * Header shared by tp3mod.c (RT), tp3_x3.c, the harness and the readers through tp3_shm.h. Includes tp3_x2.h and tp3_governor.h (the type tp3_region; tp3_governor.h includes tp3_port.h only, so no posemath path is needed) (no cycle).
 * Names: every macro and enumerator is TP3_X3_*; the include guard TP3_X3_H has no enumerator of that spelling (r2 s.6.3,  E-16).
 * Nothing here allocates, prints, blocks or calls libm; RT headers only. */
#ifndef TP3_X3_H
#define TP3_X3_H
#include "tp3_x2.h"
#include "tp3_governor.h"
#include "tp3_split.h"                  /* S0: the snapshot, split counters and split log blocks (layout only, no posemath) */

#ifndef TP3_MAX_PIECES                  /* the executor's piece ring size, EXH:11-12 (tp3_exec.h): the same definition, restated because tp3_exec.h cannot be included here (it needs posemath) */
#define TP3_MAX_PIECES TP3_MAX_REGIONS
#endif

#define X3_PIECE_NONE 0                 /* A2: TP3_PIECE_NONE of tp3_ring.h (value 0), restated: tp3_ring.h cannot be included here (posemath); tp3mod.c asserts it equals TP3_PIECE_NONE (moved here from tp3_x3.c, same value) */

#define TP3_X3_AGE_NS 24000000u         /* the age bound of record, ns: B = floor(24 ms / P) ticks (192 / 96 / 72 / 48 / 24 / 12 at 125 us / 250 us / 333,333 ns / 500 us / 1 ms / 2 ms) */
#define TP3_X3_AGE_H 385u               /* the tick history length: 24 ms of the shortest period and one more; the key window goes by the period and is 193 from 125 us up (age_key_ok) */
#define TP3_X3_NCNT 49u                 /* counters (r2 s.6.1), packed two per word in words 4 .. 28 of status block 3 */
#define TP3_X3_NCNT_D 6u                /* the six drive counters, ids 50 .. 55 of cnt[]: words 29 .. 31 by the same packing rule (counter k is word 4 + k / 2, low half for even k); id 49 = FOLLOW_CONTINUES (C10), the high half of word 28 */
#define TP3_X3_NCNT_ALL 56u             /* the EXPORTED counters: ids 0 .. 55 = 49 + id 49 (FOLLOW_CONTINUES, C10) + 6; they fill words 4 .. 31 of status block 3 (256 B): no word is free */
#define TP3_X3_NCNT_X 32u               /* the extension counters, ids 56 .. 87 of cnt[] (C9 r2 / A1, ids 56 .. 74; C1-C16 START gate: ids 75 .. 79; ids 80 .. 87): NOT exported (status block 3 has no room and its layout is not changed); read through x3s.cnt (harness) and a debugger only; see tp3_x3.c a1_fault */
#define TP3_X3_K_T 16u                  /* C16 (START gate): the bound of teq_step, compares per tick; adoption of more regions in one tick makes V lag (a wait), never run ahead */
#define TP3_X3_SW 32u                   /* words of status block 3: 256 B (r2 s.6.1) */
#define TP3_X3_CNTW 4u                  /* first counter word */
#define TP3_X3_GRID 1000000u            /* one checkpoint per ms of stream time, ns */
#define TP3_X3_CAP_N1 TP3_X1_CAP1
#define TP3_X3_CAP_N2 TP3_X1_CAP2
#define TP3_X3_NANBITS 0x7FF8000000000000ull   /* the canonical quiet NaN */

/* states (r2 s.1.1; the values follow the order of that list) */
enum { TP3_X3_ST_IDLE = 0, TP3_X3_ST_PLAY = 1, TP3_X3_ST_PENDING = 2, TP3_X3_ST_FOLLOW = 3, TP3_X3_ST_REST = 4, TP3_X3_ST_FAULT = 5 };
/* play-log record kinds 10 .. 16 (r2 s.6.2) */
enum { TP3_X3_K_TRIG = 10, TP3_X3_K_SWITCH = 11, TP3_X3_K_FOLLOW = 12, TP3_X3_K_SNAP = 13, TP3_X3_K_GATE = 14, TP3_X3_K_ADISC = 15, TP3_X3_K_FAULT = 16,
       TP3_X3_K_INTERNAL_REST = 17, TP3_X3_K_INTERNAL_RESUME = 18,
       TP3_X3_K_XACT = 19,              /* one record per ACCEPTED job transition: sid = the ending job's sid, g = rest_g, w3 = the new xe, w4 = the bound rest_seq, w5 = X1 flushed delta, w6 = X3 DEAD_ENTRIES delta (both 0 nominally) */
       TP3_X3_K_STAMP = 20,             /* one record at the START tick of a drive stream: sid, g = age a (24 bits sat) | B (24 bits sat) << 24, w3 = the adopted serial in force, w4 = its snapshot tick, w5 = its xe, w6 = its hash.
                                           a = n - snap_tick at the START tick (the exact age from the source tick), B = ag_b */
       TP3_X3_K_LANDX = 21 };           /* one record per LAND snap, right after its SNAP record: flags = 1 iff the exact chain was proved (status word 2 bit LANDX), sid, g = the SNAP g,
                                           w3 = dbits(executor prev_s1) (NANBITS without the drive / executor view), w4 = dbits(s_x), w5 = dbits(the published rest_x), w6 = the new rest_seq */
/* v14: the encoding of the grant / commit word Seg-I x3_req (tp3_seg.h): tag bits 63..62, token bits 61..0 (G != 0) */
#define TP3_XW_TAG_SHIFT 62u
#define TP3_XW_NONE 0ull
#define TP3_XW_GRANT 1ull
#define TP3_XW_COMMIT 2ull
#define TP3_XW_TOK_MASK 0x3FFFFFFFFFFFFFFFull
#define TP3_XW_TOK_MAX 0x3FFFFFFFFFFFFFFEull      /* the last token RT may issue; beyond it RT grants nothing (exhausted, loud through the producer's bounded wait): never a wrap, never a reuse */
#define TP3_XW(tag, tok) (((uint64_t)(tag) << TP3_XW_TAG_SHIFT) | ((uint64_t)(tok) & TP3_XW_TOK_MASK))
#define TP3_XW_TAGOF(w) ((uint64_t)(w) >> TP3_XW_TAG_SHIFT)
#define TP3_XW_TOKOF(w) ((uint64_t)(w) & TP3_XW_TOK_MASK)
/* Retirement in the standing STOPPED rest. w3..6: xe, rest_seq, W11, discarded slots. */
#define TP3_X3_K_RETIRE 26u
#define TP3_X3_K_LAND_WORDS 31u /* word 0, word 2 before and after the eligibility store */
#define TP3_X3_K_LAND_RELEASE 30u /* held LAND disposition: former reason, W11, move, effects, same rest_seq */
#define TP3_X3_K_REFUSAL_DONE 29u /* flags = intake kind; 27/28 belong to X2 WAIT */

enum { TP3_X3_K_GRANT = 22,           /* v14: one record per issued grant (gr_grant, after the word store): flags 0, sid, g = rest_g, w3 = the word GRANT(G), w4 = the granted rest_seq, w5 = xe, w6 = cfg_id */
       TP3_X3_K_REVOKE = 23 };          /* v14: one record per atomic exchange of the grant word (revoke, consume, foreign): flags = TP3_X3_RVC_* class, sid, g = the grant's rest_g, w3 = the OLD word, w4 = the grant's rest_seq, w5 = TP3_X3_RV_* site, w6 = the grant's xe */
/* v14: REVOKE classes (record flags) */
enum { TP3_X3_RVC_UNUSED = 1,          /* GRANT(G) was still unused: revoked */
       TP3_X3_RVC_CANCELLED = 2,       /* COMMIT(G) was there: the producer committed BEFORE this revoke (a valid publication); RT never acts on it */
       TP3_X3_RVC_CONSUMED = 3,        /* COMMIT(G) taken by the act site (the one logical +1) */
       TP3_X3_RVC_FOREIGN = 4 };       /* neither RT's grant nor its commit (tag 3, another token, a word without a live grant): never acted; the request block takes the FW_XREQ FAULT */
/* v14: revoke sites (REVOKE record w5); each runs at most ONE atomic exchange per invocation and only while a grant is live */
enum { TP3_X3_RV_EPOCH = 1, TP3_X3_RV_SETEP = 2, TP3_X3_RV_FLUSH = 3, TP3_X3_RV_CFG = 4, TP3_X3_RV_ST = 5, TP3_X3_RV_FAULT = 6, TP3_X3_RV_ABORT = 7, TP3_X3_RV_OUT = 8,
       TP3_X3_RV_BUMP = 9, TP3_X3_RV_HEAD = 10, TP3_X3_RV_SPLITCFG = 11, TP3_X3_RV_ACT = 12, TP3_X3_RV_WORD = 13 };
/* status block 3 word 2 = g (48 bits) | reason << 48 | these bits of the previously-zero high byte, written by the snap BEFORE its rest_seq release store (one coherent rest) */
#define TP3_X3_W2_LAND (1ull << 56)     /* the snapped entry is the LAND entry */
#define TP3_X3_W2_LANDX (1ull << 57)    /* the exact chain prev_s1 == s_x (raw 64-bit) at a LAND / END drive snap: the latch is set (the only rest at which a +1 can act) */
#define TP3_X3_W2_RSV 0xFC00000000000000ull   /* bits 58 .. 63: always 0 */
/* refusal reasons (X2's six, plus these three) */
enum { TP3_X3_R_STOPPING = 64, TP3_X3_R_NOTREST = 128, TP3_X3_R_RESUMESTATE = 256 };
/* TRIG class mask bits (r2 s.6.2 kind 10 word 4) */
enum { TP3_X3_C_HOLD = 1, TP3_X3_C_PAUSE = 2, TP3_X3_C_ABORT = 4, TP3_X3_C_OV0 = 8, TP3_X3_C_LATE = 16, TP3_X3_C_REFUSE = 32, TP3_X3_C_FAULT = 64,
       TP3_X3_C_HB = 128, TP3_X3_C_STOPSUM = 256,
       TP3_X3_C_STALE = 512 };          /* the snapshot age passed B = floor(24 ms / P) ticks; primary order FAULT > REFUSE > HB > STALE > ABORT > HOLD > PAUSE; a fault-class stop like HB; no drive request is raised for it */
/* TRIG decision (word 6) */
enum { TP3_X3_D_SCHED = 0, TP3_X3_D_DUP = 1, TP3_X3_D_IDLE = 2, TP3_X3_D_OV0 = 3, TP3_X3_D_NOSTOP = 4, TP3_X3_D_END = 5 };
/* SNAP reason (word 6 of kind 13; also the reason byte of status word 2) */
enum { TP3_X3_RS_HOLD = 1, TP3_X3_RS_PAUSE = 2, TP3_X3_RS_ABORT = 3, TP3_X3_RS_LATE = 4, TP3_X3_RS_END = 5, TP3_X3_RS_REFUSE = 6, TP3_X3_RS_FAULT = 7, TP3_X3_RS_HB = 8, TP3_X3_RS_STALE = 9 };
/* FAULT why (word 6 of kind 16) */
enum { TP3_X3_FW_REFUSED = 1, TP3_X3_FW_FORCED = 2, TP3_X3_FW_HB = 3, TP3_X3_FW_STOPSUM = 4, TP3_X3_FW_END = 5, TP3_X3_FW_NONFINITE = 6, TP3_X3_FW_XE = 7,
       TP3_X3_FW_PIECE = 8, TP3_X3_FW_PERIOD = 9,
       TP3_X3_FW_RANGE = 10,            /* 10: (X3Rf x3fmt.py FW_RANGE = 10): the stream's range end (END_RANGE) while a stop is latched in PENDING; r2:350 lists 1 .. 9 only, 9 = period (in PENDING as in FOLLOW) */
       TP3_X3_FW_EXIT = 11,             /* the stream was left at speed (call gap, period or range end in PLAY, epoch key, live tick): no stored stop, the executor's fallback stop runs; drive only */
       TP3_X3_FW_NOSAMPLE = 12,         /* a PLAY / PENDING / FOLLOW tick after the START tick has no sample (drive_final); drive only */
       TP3_X3_FW_STALE = 13,            /* the FAULT at rest that ends a stored stop of class STALE (the snapshot age bound), as FW_HB does for HB */
       TP3_X3_FW_XREQ = 14,             /* ( literal): an invalid NONZERO job-transition request (xreq - acted != 1 mod 2^64: duplicate, skip, corrupt word): FAULT with this why, counted (BUMP_REFUSED + xreq_faults); never acted */
       TP3_X3_FW_XDRAIN = 15,           /* ( literal): an exact +1 at an eligible LAND / END rest while a job-local precondition is invalid (X2 queue / WAIT / closed, X1 not IDLE, Seg-V steps or cells not drained): FAULT, no flush; w5 = the raw drain mask */
       TP3_X3_FW_XFLUSH = 16 };         /* the accepted transition's flush found a nonzero X1 flushed delta or X3 DEAD_ENTRIES delta: FAULT (w3 / w4 = the two deltas) */
enum { TP3_X3_XD_X2Q = 1, TP3_X3_XD_X2WAIT = 2, TP3_X3_XD_X2CLOSED = 4, TP3_X3_XD_X1 = 8, TP3_X3_XD_VSTEPS = 16, TP3_X3_XD_VCELLS = 32 };   /* the FW_XDRAIN record's raw drain mask (w5) */
/* the drive kinds (r3 s.2), the drive requests X3 hands the module ( b), the gate bits of step 9 */
enum { TP3_X3_DK_NONE = 0, TP3_X3_DK_STREAM = 1, TP3_X3_DK_HOLD = 2, TP3_X3_DK_FALLBACK = 3 };
enum { TP3_X3_DQ_NONE = 0, TP3_X3_DQ_SUPERVISOR = 1, TP3_X3_DQ_REFUSED = 2, TP3_X3_DQ_ENDED = 3,
       TP3_X3_DQ_TEQ = 4,               /* C13 (START gate): the TABLE-EQ mismatch latch after START (a cell that differs from its region, or a lost cursor) in PENDING / FOLLOW / REST / NOSTREAM / ENDED */
       TP3_X3_DQ_LIVENESS = 5,          /* C14 (START gate): after START, more than 10 x wait_ticks consecutive COVER waits */
       TP3_X3_DQ_JUDGE = 6,             /* the judge (tp3chk) refused a cell, step or chunk of the live epoch: the refusal word of Seg-V steps.hb */
       TP3_X3_DQ_AXES = 8,              /* set by the module only (out_watch): an axis was told more than its limit allows */
       TP3_X3_DQ_PRODUCER = 7 };        /* C: set by the module's drive glue only (never by X3): the producer ended a job of the live epoch short with a real-fault reason (Seg-I reserved_od287[0]) and moves stay queued at rest */
/* A: where the TABLE-EQ walk of teq_eval that produced the recorded result ended (dg_at; the drive ERR line prints it) */
enum { TP3_X3_DG_NONE = 0,              /* no walk since the flush */
       TP3_X3_DG_EMPTY = 1,             /* nlook = 0 or an empty window: no cell examined */
       TP3_X3_DG_OPEN = 2,              /* the first covered cell is not adopted yet (s0 >= prev_s1): no comparison reached, wait */
       TP3_X3_DG_NOREG = 3,             /* a covered cell with no region left: no comparison reached, bad */
       TP3_X3_DG_NEQ = 4,               /* the start / limit comparison failed: bad (dg_ws0 / dg_rs0 are its operands) */
       TP3_X3_DG_SPAN = 5,              /* teq_span bad */
       TP3_X3_DG_PART = 6,              /* teq_span: only partly adopted, the walk ends */
       TP3_X3_DG_LONG = 7,              /* the window is longer than its bound: bad */
       TP3_X3_DG_NOCMP = 8,             /* the walk reached the top with nothing compared: wait */
       TP3_X3_DG_PASS = 9,              /* at least one cell compared equal: pass (dg_ws0 / dg_rs0 are the FIRST compared pair) */
       TP3_X3_DG_LATCH = 10 };          /* teq_latch set the cache entry to bad (teq_step's mismatch in IDLE with X2 WAIT) */
enum { TP3_X3_G_TEQ = 1, TP3_X3_G_STATE = 2, TP3_X3_G_GOV = 4, TP3_X3_G_STOP = 8, TP3_X3_G_AGE = 16, TP3_X3_G_DATA = 1 | 2 | 8 | 16 };   /* G_TEQ, G_STATE, G_STOP are DATA gates (the supervisor counts them); G_GOV is a wait type (never counted) */
/* the level sources, in the order of the X3R reference (LEVEL_SRC) */
enum { TP3_X3_L_HOLD = 0, TP3_X3_L_PAUSE, TP3_X3_L_ABORT, TP3_X3_L_OV0, TP3_X3_L_FAULT, TP3_X3_NL };
/* the 49 counters, in the order of r2 s.6.1 (triggers 12, follows 9, end and rest 7, refusals 6, self-checks 10, work and timing 5); counter k is word
 * 4 + k / 2, low half for even k, high half for odd k */
enum { TP3_X3_C_TRIG_HOLD = 0, TP3_X3_C_TRIG_PAUSE, TP3_X3_C_TRIG_ABORT, TP3_X3_C_TRIG_OV0, TP3_X3_C_TRIG_LATE, TP3_X3_C_TRIG_REFUSE, TP3_X3_C_TRIG_FAULT,
       TP3_X3_C_TRIG_HB, TP3_X3_C_HB_STALE_REST, TP3_X3_C_TRIG_DUP, TP3_X3_C_TRIG_IDLE, TP3_X3_C_LIVE_TICKS,
       TP3_X3_C_FOLLOW_STARTS, TP3_X3_C_FOLLOWS_HOLD, TP3_X3_C_FOLLOWS_ABORT, TP3_X3_C_FOLLOWS_LATE, TP3_X3_C_FOLLOWS_END, TP3_X3_C_FOLLOWS_REFUSE,
       TP3_X3_C_FOLLOWS_FAULT, TP3_X3_C_FOLLOW_TICKS, TP3_X3_C_PENDING_TICKS,
       TP3_X3_C_SNAPS, TP3_X3_C_SNAP_LAND, TP3_X3_C_REST_ENTRIES, TP3_X3_C_REST_TICKS, TP3_X3_C_ABORT_DISCARDS, TP3_X3_C_ABORT_MOVING, TP3_X3_C_FAULTS_RAISED,
       TP3_X3_C_REFUSE_STOPPING, TP3_X3_C_REFUSE_NOTREST, TP3_X3_C_REFUSE_RESUMESTATE, TP3_X3_C_START_BLOCKED_TICKS, TP3_X3_C_DEAD_ENTRIES,
       TP3_X3_C_BUMP_REFUSED,
       TP3_X3_C_STOPSUM_BAD, TP3_X3_C_NOSTOP, TP3_X3_C_FALLBACK_CALLS, TP3_X3_C_END_BAD, TP3_X3_C_SWITCH_GAP_BAD, TP3_X3_C_JUMP_BAD, TP3_X3_C_LASTPOP_LOST,
       TP3_X3_C_NONFINITE, TP3_X3_C_CALL_GAP, TP3_X3_C_PERIOD_BAD,
       TP3_X3_C_WAIT_MAX_NS, TP3_X3_C_MFIRST_MAX_NS, TP3_X3_C_ADV_MAX, TP3_X3_C_PERIOD_IN_FOLLOW, TP3_X3_C_RESUMES,
       TP3_X3_C_FOLLOW_CONTINUES,       /* C10 / : id 49 = FOLLOW_CONTINUES = the high half of word 28 (it was unused before C10): a second fault in FOLLOW that continued the stored stop instead of the executor's fallback; no layout change */
       /* (X3Ki): the six drive counters, a closed list, words 29 .. 31 (id 49 = FOLLOW_CONTINUES, the high half of word 28); saturating; all 0 with x3_drive = 0 */
       TP3_X3_C_TABLE_EQ_BAD = 50,      /* word 29 low: TABLE-EQ passes that found a covered cell that differs */
       TP3_X3_C_START_STATE_BAD,        /* word 29 high: rising edges of a failing START-STATE */
       TP3_X3_C_COVER_WAIT_TICKS,       /* word 30 low: EVALUATIONS of the COVER wait that said wait (V52-5): the first evaluation of an entry and each retry, so the first tick of a wait counts 2 and later ticks 1; X2 is ACTIVE */
       TP3_X3_C_SX_MISMATCH,            /* word 30 high: a LAND snap whose stop is more than 1e-9 from prev_s1 */
       TP3_X3_C_DRIVE_EXIT_BAD,         /* word 31 low: FAULT why 11 and 12 (the record's why tells them apart) */
       TP3_X3_C_START_DATA_WAIT_TICKS,  /* word 31 high: ticks a DATA gate withheld START while nlook > 0 (counting stops at the raise) */
       /* C9 r2 (A1): ids 56 .. 74 (ids 75 .. 79: C1-C16, below), extension counters, saturating, all 0 with x3_drive = 0; NOT in status block 3. Latched: a fault at speed in PLAY / PENDING continued the committed stream to g* and then g*'s stored stop
        * (from the copy); one counter per site. */
       TP3_X3_C_A1_LIVE = 56,           /* site 1: a live tick at speed */
       TP3_X3_C_A1_GAP,                 /* site 2: a call gap at speed */
       TP3_X3_C_A1_EPOCH,               /* site 3 (step 1): the stream's epoch key differs, the executor epoch did not move */
       TP3_X3_C_A1_EPOCH_HEAD,          /* site 3 (step 7): the head entry's epoch key differs, the executor epoch did not move */
       TP3_X3_C_A1_PERIOD,              /* site 4: a valid period change (the stream clock is re-based) */
       TP3_X3_C_A1_RANGE,               /* site 4: the stream's range end */
       TP3_X3_C_A1_NONFINITE,           /* site 5: a non-finite played state of the head entry, latched on the entry before it */
       TP3_X3_C_A1_NOSAMPLE,            /* site 6: no entry for this tick (a hole in the committed run), latched on the entry before it */
       /* the residual exits that keep to_fault_nostop (A1 table): one counter each, counted in the drive stage (R_PIECE and R_NOSAMPLE at any speed, the others at speed only) */
       TP3_X3_C_A1_R_NOENTRY,           /* no resident committed entry (qt = 0) */
       TP3_X3_C_A1_R_LOST,              /* the latch found no resident slot for g* (its own LASTPOP_LOST path) */
       TP3_X3_C_A1_R_REVERIFY,          /* the re-verification of the copy failed (STOPSUM), at an A1 latch */
       TP3_X3_C_A1_R_PEND,              /* a second fault in PENDING, the earlier latch has no verified copy */
       TP3_X3_C_A1_R_PERIOD,            /* an invalid new period */
       TP3_X3_C_A1_R_EPOCH_MOVED,       /* the executor epoch moved under the stream (a real flush) */
       TP3_X3_C_A1_R_HEAD_PHASE,        /* a head entry that cannot be played and r > P: no checkpoint within one period before this tick */
       TP3_X3_C_A1_R_HEAD_PEND,         /* a head entry that cannot be played in PENDING: the stop needs it */
       TP3_X3_C_A1_R_PIECE,             /* a non-finite stored-stop piece or follower state (FOLLOW; drive stage) */
       TP3_X3_C_A1_R_NOSAMPLE,          /* a PLAY / PENDING / FOLLOW tick left without a sample that step 7 did not latch (drive_final: the base FW_NOSAMPLE nostop), any speed; drive stage */
       TP3_X3_C_STEP_END_MAX,           /* the step test: max over the steps that passed of (end of the stored stop - V), V = min(prev_s1, verified_s1), in 1e-12 mm (1,000 = the 1e-9 slack); 0 = every end <= V. Id 74 */
       /* C1-C16 (START gate): ids 75 .. 79, extension counters, saturating, all 0 with x3_drive = 0; NOT in status block 3 */
       TP3_X3_C_TEQ_EQUAL,              /* 75: C4: regions compared equal (cumulative, each cell counted once: by teq_eval's pass or by teq_step); the per-epoch figure is tp3_x3_teq_equal_ep */
       TP3_X3_C_TEQ_LATCH,              /* 76: C13: mismatch latches (a cell that differs, or a lost cursor), once per latch */
       TP3_X3_C_TEQ_CURSOR,             /* 77: C4: the cursor cell is no longer in X1's window (cv < x1.base, or beyond its top): fail closed (the C13 latch) */
       TP3_X3_C_TEQ_KT_CAP,             /* 78: C16: ticks on which teq_step used all K_T compares and an adopted cell was left (V lags) */
       TP3_X3_C_LIVENESS,               /* 79: C14: raises of TP3_X3_DQ_LIVENESS (once per epoch) */
       /*  (START gate): ids 80 .. 86 name the no-stop exits (kind FALLBACK) that had no id of their own; with 64 .. 73 every FALLBACK exit of the drive stage counts exactly ONE id, inside the exit
        * (to_fault_nostop / exit_idle take it as a required argument; the lost slot of latch and the END gate of complete count theirs in their drive block). Drive stage only. Id 87: P3. */
       TP3_X3_C_R_DEFENSIVE,            /* 80: an exit the code cannot reach in the drive stage (a live tick or a call gap at speed that A1 / C10 did not take; FW_XE without a verified copy; an epoch site at speed with the epoch unmoved) */
       TP3_X3_C_R_FOL_PERIOD,           /* 81: an invalid new period in FOLLOW */
       TP3_X3_C_R_SWITCH_BAD,           /* 82: a failed re-verification acted on at the switch (a latch that is not A1's: A1's own is R_REVERIFY at the latch) */
       TP3_X3_C_R_LATCH_LOST,           /* 83: the lost slot of a latch that is not A1's (A1's own is R_LOST) */
       TP3_X3_C_R_END_GATE,             /* 84: complete's END gate failed (the stop did not reach rest): FAULT(END), kind FALLBACK */
       TP3_X3_C_R_PEND_END,             /* 85: a stream end (valid period or range) in PENDING while not at speed: the base nostop. (closures): in the drive stage that end now goes to a1_fault, which continues the stop from its verified copy at any speed in PENDING (a lost copy counts A1_R_PEND, 67), so 85 stays 0 there; the id is kept (drive = 0 takes the base branch, which counts no residual id) */
       TP3_X3_C_R_HEAD_SLOW,            /* 86: a non-finite played state of the head entry while not at speed (A1 site 5 applies at speed only) */
       TP3_X3_C_HEAD_STOP };            /* 87: : start_check failed on a HEAD with a stored stop (n2 != 0, W[6] low half) whose end is outside the step bound: START withheld (fail closed), counted per failing evaluation */

/* ---- shared memory blocks (r2 s.6.1): status block 3 (256 B, RT writes relaxed except word 0) and x3_ctl (64 B, own cache line) ---- */
typedef struct {
    _Atomic uint64_t w[TP3_X3_SW];      /* 0 rest_seq (release) | 1 rest_x bits | 2 rest_g (u48) + reason << 48 + flags << 56 | 3 state (low) + gen (high) |
                                         * 4 .. 28 counters | 29 .. 31 the six drive counters of X3Ki (0 with x3_drive = 0) */
} __attribute__((aligned(64))) tp3_x3_status;
typedef struct {
    _Atomic uint64_t xe;                /* the stream epoch (ex.epoch << 32) | gen: RT release-stores it AFTER the X1 / X2 flush */
    uint64_t pad[7];
} __attribute__((aligned(64))) tp3_x3_ctl;

/* the levels and hooks the module reads (r2 s.1.3, s.6.3) and hands in once per tick */
typedef struct {
    int hold, pause, abort_, ov0, fault;    /* levels: the real signal OR the test hook bit (x3-trig: 1 HOLD-SIM, 2 PAUSE-SIM, 4 ABORT-SIM, 8 OV0-SIM, 16 FAULT) */
    int live;                           /* AF_ENABLED set in enables_queued (r2 K-5 note, s.1.5) */
    int gen_bump;                       /* level of x3-gen-bump; X3 takes the rising edge */
    int32_t corrupt;                    /* x3-corrupt: bits 0-15 = k (0 = off), bits 16-21 = bit index; the module writes 0 back after the tick */
    int32_t overwrite;                  /* C10 / , Ki-T only: x3-overwrite, 1 = overwrite the RING slot of a latched stop keeping its key words W[1..3], 2 = change them; read ONLY under TP3_X3_TEST_HOOKS with x3_test = 1; the module writes 0 back after the tick */
    uint64_t heartbeat;                 /* mot_status->heartbeat (call-gap test, C-16) */
    uint64_t ex_epoch;                  /* ex.epoch of this tick */
    uint64_t xreq;                      /* v14: NOT read any more (X3 acquire-loads the grant word itself in its request block, through wreq); kept so that no caller changes; v13 role: the request count */
    uint64_t xreq_rs;                   /* v14: NOT read any more (X3 reads x3_req_rs through wreq_rs after an acquired COMMIT); kept so that no caller changes */
    double cover_shrink, start_shrink;  /* (Ki-T only): the pins x3-cover-shrink / x3-start-shrink, mm; written by the module and read by tp3_x3.c ONLY under TP3_X3_TEST_HOOKS (0 and never read in Ki-A) */
} tp3_x3_in;

/*  (X3Ki): the executor's state as X3 may read it, a const view. The module builds it in MODULE STATIC storage before tp3_x3_tick (N-11 a: the pointer survives the call; tp3_x3_set_epoch and the flush run outside the
 * tick, never a stack variable) and passes its address; NULL in the harness (every drive gate is skipped there). tp3_x3.c holds no pointer to the executor and no write access to it (scan S-3): only this view.
 * The piece ring is read through pc / pc_head / npc / pc_cap / pc_stride: tp3_x3_xp is the head of the executor's tp3_xpiece (s0, s1, then tp3_piece's kind and stop_end), the stride is sizeof(tp3_xpiece); tp3mod.c asserts the layout. */
typedef struct { double s0, s1; int32_t kind, stop_end; } tp3_x3_xp;
typedef struct tp3_x3_exv {
    const tp3_region *look;             /* ex.look[0 .. nlook) */
    int nlook;
    double prev_s1, x_s, x_v, x_a;
    int land_active, tap_active, faulted, fault_pending, pose_held, dir;
    uint64_t move, effects, drained_sid;
    int queued;
    uint64_t zero_pose_rs, zero_pose[9];
    uint64_t final_pose_rs; /* held LAND whose executed pose and effect frontier the glue verified */
    unsigned gov_wait;                  /* 1 the governor's own hold, 2 sync_mode != 0, 4 tap not idle, 8 reverse run: START waits (G_GOV) */
    const tp3_x3_xp *pc;                /* ex.pc ring, ascending in s */
    int pc_head, npc, pc_cap;           /* ring head, pieces in it, ring size (TP3_MAX_PIECES) */
    unsigned pc_stride;                 /* sizeof(tp3_xpiece), bytes */
    const tp3_region *look2;            /* (TEQ-M): ex.look2[0 .. nlook), the band-2 twin of look (= look where a region has no band 2); read ONLY by teq_span, to require the band-2 sets of a merged run bit-equal; NULL = not provided (a merge is refused) */
    uint32_t fr;                        /* ex.fr: the frame of all these positions (tp3_frame.h) */
} tp3_x3_exv;

/* S0 (B7; 2a s.4, errata s.3 / s.9): the refresh stamp, SHADOW ONLY: read, validated, counted and logged; nothing acts on it (2a s.6 row 1).
 * Every member is written only by split_stamp / split_out in tp3_x3.c; with stamp = NULL (the harness, a K build) both return at once. */
typedef struct {
    const _Atomic uint64_t *stamp;      /* Seg-V stamp words (tp3_segv.h), NULL = off */
    tp3_snap *snap;                     /* Seg-S: RT's snapshot for the checker */
    tp3_split_status *sst;              /* Seg-S: the split counters */
    tp3_spl_log *slog;                  /* Seg-S: the split log */
    uint64_t cfg_id, L;                 /* RT's own configuration epoch and limit digest (tp3mod.c cfg_take) */
    uint64_t last_seq, last_serial;     /* the last stamp read whole (memoized: a stamp is checked once), the serial of the last adopted one */
    uint64_t cp[16];                    /* the copy of the stamp being checked */
    uint64_t n_ok, n_bad, n_stale, n_miss, n_miss_wait, n_torn, n_clock, n_seen, logdrop;   /* n_miss_wait: the episodes that began with X2 in WAIT (MISSED_REF_WAIT) */
    uint64_t lc_sum;
    uint64_t resident_key[8], snapshot_key[8];
    int resident_valid, snapshot_valid;
    uint64_t sp_published[16], age_published[16];
    uint64_t room_defer;                /* the executor's room pre-check count, handed in by tp3mod.c before the tick (reported only) */
    long long lc_max, lc_last, P;       /* L_c in ns; the period N_trip was computed for */
    uint64_t last_adopt;                /* tick n of the last adoption */
    uint32_t age, ntrip, miss_ticks, gap_max;
    uint32_t torn_run;                  /* F3: consecutive torn stamp reads in this run (saturating); REF_BAD / TORN once when it reaches ntrip + 1 */
    int run, miss_latched, have_adopt;  /* the age clock runs (a stream is committed); the episode latch; an adoption in this run */
    /* the acting snapshot age, drive = 1 only. a = n - snap_tick in X3 ticks; B = floor(24 ms / P), computed once per run and at a period change (the K division helper). */
    uint64_t snap_tick, snap_xe;        /* S of the last adoption in this run, and the xe it was adopted under (an adoption under another xe is no adoption: the generation or the epoch moved) */
    uint64_t ag_e;                      /* E = xe >> 32 of the miss latch (TRUE E, never the generation); the latch is read as ag_lat && ag_e == E now, so only a new E clears it and no flush, adoption, run start or resume does */
    uint32_t ag_b, ag_a;                /* B for P (0 and ag_bok = 0 for an invalid P); the last a (saturating) */
    uint32_t snh_w;                     /* index of the newest entry of snh[] */
    uint64_t snh_n;                     /* tick of the newest entry of snh[] (0 = none written) */
    uint64_t ag_amax, ag_n_over, ag_n_keybad, ag_n_stop, ag_miss_tick, ag_miss_a, ag_n_first_late, ag_n_period, ag_n_noact, ag_n_wake, ag_n_hold, ag_stop_tick, ag_stop_s, ag_pend_n;
    uint32_t ag_reason;                 /* the reason of the last miss edge (TP3_AG_R_*) */
    int snap_have, ag_lat, ag_bok, ag_pend;   /* S adopted in this run; the E latch is set; B is valid for P; a miss waits for the EVENTS step (acts only in PLAY, X2 ACTIVE) */
    /* (candidate): the private age-run bookkeeping, split_stamp only. ag_run: the age rules run (sp.run, the observer, is NOT this flag: it excludes REST); ag_sid: the stream the age run began on; ag_P: the period ag_b was computed for. 8 + 8 + 4 B of private RT state, not a Seg-S / Seg-V / status member. */
    long long ag_P;
    uint64_t ag_sid;
    int ag_run;
    tp3_split_age *age_blk;             /* Seg-S age block (NULL = not written, the harness) */
    struct { uint64_t tick, xe, sid, gold; } snh[TP3_X3_AGE_H];   /* RT's own history of the snapshots it published: 385 x 32 B = 12,320 B of static state (never on the stack), written once per tick, looked up by tick distance (no division, no modulo) */
} tp3_x3_sp;

/* X3's ONE drive output of a call of tp3_x3_tick (rewritten unconditionally by drive_final) */
typedef struct { int kind; double x, v, a; } tp3_x3_drv;

typedef struct tp3_x3 {
    tp3_x2 *x2;
    tp3_x1 *x1;
    tp3_x3_status *ss;
    tp3_x3_ctl *ctl;
    uint32_t test;                      /* x3_test */
    int st;                             /* TP3_X3_ST_* */
    uint32_t gen;
    uint64_t xe;                        /* the stream epoch the module hands to X1 and X2 */
    uint64_t ex_epoch;
    int keep_state;                     /* 1 inside the gen-bump flush: the flush hook keeps REST / FAULT */
    uint64_t *gen_w;                    /* RT's generation-flux word (Seg-I reserved_od287[TP3_SEGI_GENW]); set once by the module, NULL in the harnesses (no store then) */
    uint64_t gen_n;                     /* its last value (odd = a flush is under way); RT is the only writer */
    int lv[TP3_X3_NL], lvp[TP3_X3_NL];  /* levels of this tick and of the tick before (edges = events) */
    int refuse_flag;
    uint64_t refuse_n;                  /* the tick of the verdict */
    int abort_pending, fault_pending3;
    int abort_flush;                    /* set by abort_discard; the next flush is the abort-caused epoch change, and the flush hook asserts abort_moving on the old state (r2:240 item 3) */
    uint32_t fault_why;
    uint64_t range_max;                 /* (X3Rf ochk_x3.py Player3.range_max :167): the END_RANGE limit of step 1, ticks after the stream origin; set to TP3_X2_RANGE_TICKS by tp3_x3_init; only the harness lowers it (test side: a range end is unreachable offline otherwise) */
    void (*discard_fn)(void *ctx);      /* (X3Kd): called by abort_discard INSIDE the tick, before the check and the commits of step 8 (ochk_x3.py abort_discard :785-793: the flush is its last statement); the module / harness set it to the epoch change (new_epoch_now / tp3_x3_set_epoch). 0 = no epoch change (the discard is only counted and logged) */
    void *discard_ctx;                  /* the argument of discard_fn */
    int32_t corrupt_arm;                /* armed x3-corrupt value, consumed at the next latch */
    int corrupt_meta;                   /* test only (harness): 0 off, else bit + 1 of end(g*) x flipped at the next latch (STOP-CORRUPT-META) */
    uint64_t hb_prev, hb_last;          /* X1 hb_stale event count seen / heartbeat of the previous call */
    int hb_seen;
    /* the latch */
    int lat_valid;
    uint32_t lat_cls;                   /* the primary class (one TRIG_C_ bit) */
    uint32_t lat_mask;                  /* every class bit of the latch tick */
    uint64_t lat_g, lat_gc, lat_L, lat_n;   /* g*, gc, L, the latch tick */
    uint64_t lat_sid;                    /* publication of the actual latched stop */
    long long lat_T, lat_Tn, lat_tg;    /* latch time (REFUSE: the verdict tick's), time of the latch tick, time of checkpoint g* (ns) */
    int lat_via_r, lat_r0, lat_bad, lat_end;
    long long lat_tau_s, lat_n_s;
    tp3_x2_slot *lat_slot;              /* C10 / (A): the PRIVATE COPY lat_copy (0 = none). Every read of the stop's data after the latch goes through this name */
    tp3_x2_slot *lat_ring;              /* C10 / : the ring slot the copy was taken from. Read ONLY by the FW_XE key test (W[1], W[2], W[3]), as detection; never a source of samples (0 = none) */
    tp3_x2_slot lat_copy;               /* C10: the whole slot, sizeof = 8,672 B, copied at the latch before the re-verification */
    uint32_t ffault;                    /* C10: the why of the first second fault that continued the stored stop (0 = none); cleared at the latch and at the flush; the stop then ends as FAULT at rest (complete) */
    int ffxe;                           /* C10: the FW_XE detection fired in this latch (counted and latched once; the key stays different) */
    uint32_t a1_why;                    /* C9 r2 (A1): the why of the FAULT-class stop that an A1 site latched in PLAY (0 = none); `complete` writes it in the FAULT record instead of FW_FORCED; cleared at every latch and at the flush */
    long long t_off;                    /* C9 r2 (A1): the stream-clock offset, ns: T = (n - n0) P + 1e6 g0 + t_off (stream_T). 0 from START to the first re-base (a valid period change) or the first repeat call (a second call in one servo cycle) under an A1 stop; cleared at START and at the flush */
    uint32_t fcmask;                    /* C10 r2 (P3): one bit (1 << why) per why that follow_continue already counted and recorded in this stop (FW_EXIT and FW_XE can both occur); cleared with ffault at the latch and at the flush */
    uint32_t lat_n2;                    /* cached at the latch, never re-read (rt-safety-audit class 8) */
    uint32_t lat_n1;                    /* the step-record piece count, cached at the latch (the stop pieces start at W[13 + 2 n1]) */
    int bump_last;                      /* level of x3-gen-bump at the previous tick (edge detection) */
    uint64_t acted, xreq_ep;            /* v14: acted = the count of acted logical requests (consumed commits that passed the act predicate); xreq_ep / xreq_ep_ok / xreq_pend are no longer written (0). v13: the last request count acted on or consumed, and the executor epoch it belongs to (acted := xreq at every executor epoch change) */
    uint64_t land_rest_seq, land_xe;    /* the rest_seq and xe of the last snap that was a LAND with reason END (the rest_land latch: valid only while rest_seq and xe are unchanged and st == REST) */
    int xreq_ep_ok;                     /* 0 until the first tick has bound acted to the current executor epoch */
    uint64_t land_xbits;                /* the rest_x bits of the snap that set the LAND latch (the request acts only while rest_x still has exactly these bits) */
    uint32_t xreq_faults, xreq_refused, xreq_pend;   /* private counts (status block 3 has no free word): C3 FAULTs, consumed refusals of an exact +1 at an ineligible rest, ticks an exact +1 stayed pending */
    /* the follower (r2 s.2.4) */
    uint32_t fk;                        /* pieces crossed */
    double facc, fsx, fsv, fsa;
    long long ftau, fprev, fP;
    int ffirst;
    /* rest */
    double rest_x;
    uint32_t out_fr; int frame_req;     /* the frame (mod 64) of the position that goes out; 1 = the next one: the module lets the executor follow after this tick (tp3_exec_frame_next) and clears it */
    int rebase_req;                     /* v28: a job transition was accepted (X3's words are in the next frame). Harness / shadow: this tick only. , drive stage: stays 1 until the module's tp3_exec_section_enter call (after tp3_x3_tick, every tick) returns DONE or REJECT and clears it */
    uint64_t rest_g, rest_seq;
    uint32_t rest_reason;
    double out_v, out_a;                /* the last output of X3 beyond the stream (for ABORT-DISCARD bits) */
    uint32_t cnt[TP3_X3_NCNT_ALL + TP3_X3_NCNT_X];   /* the 49 counters of r2 s.6.1 (ids 0 .. 48), id 49 = FOLLOW_CONTINUES (C10), the six drive counters (ids 50 .. 55), and the extension counters (ids 56 .. 74 C9 r2, 75 .. 79 C1-C16; not exported) */
    /* ---- (X3Ki): the drive stage. Every member below is written only by code guarded by `drive` (tp3_x3_init sets it from x3_drive); with drive = 0 they stay 0 ---- */
    int drive;                          /* a copy of x3_drive */
    const tp3_x3_exv *exv;              /* set at the top of every tick (NULL in the harness); the COVER gate called from X1 reads it */
    tp3_x3_drv drv;                     /* the one drive output */
    double smp_x, smp_v, smp_a;         /* the sample candidate of step 7 */
    int smp_valid;                      /* cleared at the top of the tick, set at the two sample sites of step 7 (A10) */
    int started_now;                    /* X2 reached ACTIVE in step 9 of this call (the START tick) */
    uint64_t internal_stop_n, internal_stop_g;  /* first held tick and checkpoint; zero n means no hold */
    double internal_stop_s;
    uint64_t play_sample_ns; /* the evaluated PLAY time when X2 takeover_ok is set */
    uint64_t held_land_rs;
    uint32_t held_land_hb;
    int held_land_pause;
    int pause_resumed; /* explicit resume during this non-LAND stopping episode */
    struct {
        uint64_t rs, xe, cfg, job, sid, proof, pos, move, effects, latch;
        uint64_t pose[9];
        int ready, permitted;
    } stopped;
    int rest_valid;                     /* a completed snap stands (set in `complete`, and when X3 goes REST -> FAULT by a level; cleared at START, at every no-stop FAULT and at a non-keep flush) */
    int fb_from_stream;                 /* a no-stop FAULT of a stream that was driving (set by to_fault_nostop, the lost slot and the failed END gate; cleared at START and at a non-keep flush) */
    int refuse_wait;                    /* a step was refused while X2 was WAIT; cleared at the flush */
    int drv_req;                        /* b / : the first request code of this tick (TP3_X3_DQ_*), read and cleared by tp3_x3_drive_req */
    uint32_t wait_ep;                   /* the episode counter of the supervisor bound (N-11 b: not the reported total cnt[START_DATA_WAIT_TICKS]) */
    int wait_raised;                    /* counting stops at the raise; cleared at WAIT entry and at the flush */
    int vfrozen;                        /* C3 (START gate): no longer read or written (N-6 froze verified_s1 / verified_ok at START; V now grows after START); the member is kept, always 0, only so that xdrive_base.c (outside this build) still compiles: remove it with that harness's update */
    double verified_s1;                 /* M-3, C2 (START gate): V = the compared span's end: the largest s1 of an executor region that a TABLE-EQ compare matched in this epoch (teq_eval pass, teq_step), 0.0 before the first pass; monotone, zeroed at the flush (C6) */
    int verified_ok;                    /* M-3, C2: 1 after a TABLE-EQ pass (a pass over an empty window is not a pass), 0 at the flush and ONLY on a BAD (a cell that differs, or a lost cursor), never on a later wait */
    uint64_t teq_equal_ep;              /* C4 (START gate): regions compared equal this epoch (accessor tp3_x3_teq_equal_ep; zeroed at the flush, C6) */
    int tcur_ok;                        /* C4: the TABLE-EQ cursor is defined (set by the first pass of an epoch; zeroed at the flush) */
    uint64_t tcur_cv;                   /* C4: the cursor: the number of the first window cell not compared yet; below x1.base it fails closed (TEQ_CURSOR) */
    double tcur_sv;                     /* C4: the s0 of that cell (the end of the last compared region when the cell is not in the window yet): the key by which teq_step re-locates its region in look[] every tick */
    int teq_dead;                       /* C13: a mismatch is latched in this epoch: teq_step stops (counted once); zeroed at the flush */
    uint64_t teq_cv;                    /* C4: the cursor as of the teq_eval cache entry (restored on a cache hit when the cursor is undefined) */
    double teq_sv;
    uint32_t live_waits;                /* C14: consecutive TICKS with a COVER wait since START or the last passed cover test (saturating); zeroed at the flush */
    uint64_t live_n;                    /* C14 (lead): the X2 tick (x2->n) of the last counted wait; a gap of one tick or more starts a new run */
    int live_raised;                    /* C14: TP3_X3_DQ_LIVENESS was raised in this epoch (once); zeroed at the flush */
    int a1_latching;                    /* 1 only while a1_fault / a1_head_bad call latch, so that latch's lost slot counts R_LOST (A1) or R_LATCH_LOST (any other latch) */
    int abort_ex_rest;                  /* the executor was at rest before its tick when the abort epoch was marked (tp3_x3_mark_abort_epoch) */
    int ss_bad_prev;                    /* b: START-STATE failed on the tick before (rising-edge count) */
    int teq_valid, teq_res;             /* the TABLE-EQ cache: key below, result 0 pass / 1 wait / 2 bad (cleared at the flush and at WAIT entry) */
    uint64_t teq_base, teq_top, teq_prev_bits;
    int teq_nlook;
    int sc_valid, sc_res;               /* the START-check cache: key below, result 1 pass / 0 fail (cleared at the flush and at WAIT entry) */
    uint64_t sc_qt, sc_qh, sc_prev_bits, sc_vs_bits, sc_shrink_bits;
    int sc_npc, sc_pch, sc_vok;
    double cover_shrink, start_shrink;  /* Ki-T only (TP3_X3_TEST_HOOKS): copies of the two pins of this tick; 0 and never read in Ki-A */
    tp3_x3_sp sp;                       /* S0 (B7): the shadow refresh stamp; inert while sp.stamp is NULL */
    /* the judge refusal word state, appended at the END of the struct so that no earlier member moves (only sizeof grows) */
    const _Atomic uint64_t *jr;         /* the judge refusal word (Seg-V steps.hb), NULL = inert (harness); read once per tick by judge_word */
    uint32_t jr_cnt;                    /* the count of the word last acted on under jr_xe; zeroed when the epoch counter E changes (a generation change does not touch it) */
    uint64_t jr_xe;                     /* the epoch counter E (q->xe >> 32) that jr_cnt belongs to */
    uint64_t jr_n, jr_unk;              /* refusals acted on (all kinds), of them with a kind outside 1..3 (acted on all the same); never reset */
    /* (-F3): private RT state, appended at the END so that no earlier member moves (only sizeof grows; not a shared-memory member) */
    uint64_t sp_auth_hash;              /* F3: the hash word (TP3_ST_HASH) of the stamp adopted last (set only at an adoption, next to sp.last_serial / sp.snap_tick / sp.snap_xe); the START record carries it */
    uint32_t xland_refused;             /* F1: LAND / END snaps whose latch was refused (SX_MISMATCH branch, prev_s1 bits != s_x bits, or no executor view): no request can act at that rest */
    uint32_t xdrain_faults, xflush_faults;   /* F2: FW_XDRAIN and FW_XFLUSH FAULTs (private counts; the records and FAULTS_RAISED are the exported evidence) */
    /* v14: the grant / commit word and its RT-private state, appended at the END (no earlier member moves; not a shared-memory member). wreq / wreq_rs are NULL in the harness and with
     * x3_test = 1 (then nothing is granted and nothing can act, as v13 forced the request input to 0). gr_live = 1 exactly while RT's last write of the word was GRANT(gr_tok): with gr_live = 0 the word is NONE
     * (or foreign) and the producer cannot change it, so a revoke needs no atomic then. The grant tuple is the identity the one commit is bound to. */
    _Atomic uint64_t *wreq;             /* Seg-I x3_req (tp3_x3_gr_wire) */
    const _Atomic uint64_t *wreq_rs;    /* Seg-I x3_req_rs (producer-owned, read only after an acquired COMMIT of the live grant) */
    int gr_live;
    uint64_t gr_next;                   /* the last token issued (seeded once at load, +1 per grant, never reset or wrapped) */
    uint64_t gr_tok, gr_E, gr_xe, gr_cfg, gr_L, gr_sid, gr_rs, gr_xbits, gr_g;   /* the live grant and its exact tuple */
    uint64_t gr_rs_last;                /* the rest_seq granted last: one grant per rest lifetime, never re-granted after a revoke */
    uint32_t gr_issued, gr_revoked, gr_cancelled, gr_consumed, gr_bad, gr_exhausted;   /* private counts (status block 3 has no free word; the GRANT / REVOKE records are the exported evidence) */
    /*  A ( A): the START decision record of the last step 9 with X2 WAIT, drive stage only. Private RT state, appended at the END (no earlier member moves, only sizeof grows; not a
     * shared-memory member). Written by drive_step9, teq_eval and teq_latch (constant stores, no loop of their own), read only by the module's one drive ERR line (tp3mod.c x3_drive_glue,
     * once per epoch). The flush zeroes it (dg_at = NONE, dg_teq = -1, dg_k = -1). */
    uint64_t dg_n;                      /* x2->n of the step 9 that wrote dg_mask */
    uint64_t dg_ws0, dg_rs0;            /* the exact bits of the cell s0 and of the region s0 of the recorded comparison; meaningful only with dg_cmp = 1 */
    uint32_t dg_mask;                   /* the final gate mask of that step 9: after the START check, before the supervisor */
    int dg_teq;                         /* the TABLE-EQ result of that step 9: 0 pass, 1 wait, 2 bad; -1 not evaluated (no view) */
    int dg_hit;                         /* 1: dg_teq came from the TABLE-EQ cache; dg_at .. dg_rs0 are then the walk that made the entry (same key) */
    int dg_at;                          /* TP3_X3_DG_*: where that walk ended */
    int dg_k, dg_nlook, dg_skip;        /* the region index of the recorded comparison (-1: none), nlook of the walk, the retained regions the alignment skipped */
    int dg_cmp;                         /* 1: the start / limit comparison was evaluated and dg_ws0 / dg_rs0 are its operands; 0: no comparison was reached */
    uint64_t dg_ns0;                    /*  A ( A): the exact bits of look[dg_k + 1].s0, the next region's start (the alignment operand); 0 when there is none; meaningful only with dg_cmp = 1;
                                         * zeroed by the flush, every new walk and the latch with dg_cmp, dg_k, dg_ws0, dg_rs0 (appended at the END: no earlier member moves) */
} tp3_x3;

_Static_assert(sizeof(tp3_x3_status) == 256u, "X3 status block 3 must be 256 B");
_Static_assert(sizeof(tp3_x3_ctl) == 64u, "X3 x3_ctl must be 64 B (own cache line)");
_Static_assert(TP3_X3_CAP_N1 <= 16u && TP3_X3_CAP_N2 <= 512u, "X3 caps: n1 <= 16, n2 <= 512");
_Static_assert((TP3_X3_NCNT + 1u) / 2u + TP3_X3_CNTW <= 29u, "X3 counters must fit words 4 .. 28");
_Static_assert(TP3_X3_C_FOLLOW_CONTINUES == TP3_X3_NCNT, "C10: FOLLOW_CONTINUES is id 49, the unused half of word 28");
_Static_assert(TP3_X3_NCNT_ALL / 2u + TP3_X3_CNTW == TP3_X3_SW && TP3_X3_C_TABLE_EQ_BAD == TP3_X3_NCNT + 1u && TP3_X3_C_START_DATA_WAIT_TICKS == TP3_X3_NCNT_ALL - 1u,
               "X3-D: the six drive counters are ids 50 .. 55 = words 29 .. 31 of block 3");
_Static_assert(TP3_X3_C_A1_LIVE == TP3_X3_NCNT_ALL && TP3_X3_C_STEP_END_MAX == TP3_X3_NCNT_ALL + 18u && TP3_X3_C_TEQ_EQUAL == TP3_X3_NCNT_ALL + 19u &&
               TP3_X3_C_LIVENESS == TP3_X3_NCNT_ALL + 23u && TP3_X3_C_R_DEFENSIVE == TP3_X3_NCNT_ALL + 24u && TP3_X3_C_HEAD_STOP == TP3_X3_NCNT_ALL + TP3_X3_NCNT_X - 1u,
               "C9 r2 / C1-C16 / D-915: the extension counters are ids 56 .. 87 (74 = STEP_END_MAX, 75 = TEQ_EQUAL, 79 = LIVENESS, 80 = R_DEFENSIVE, 87 = HEAD_STOP), after the exported ones; status_out writes ids 0 .. 55 only");
_Static_assert(TP3_X3_K_T == 16u, "C16: K_T = 16 compares a tick");

/* setup (not RT): wires x1 / x2 and the blocks, sets x2->x3p. Returns 0, or -1 when x2->lead is outside 1 .. PQ - m - 2 (M-1). Call after tp3_x2_init. drive = x3_drive (X3Ki): 0 in the harness and in the shadow stages. */
int tp3_x3_init(tp3_x3 *q, tp3_x1 *x1, tp3_x2 *x2, tp3_x3_status *ss, tp3_x3_ctl *ctl, uint32_t test, uint32_t drive);
/* one servo tick (r2 s.2.1): replaces tp3_x2_tick when x3_enable = 1; calls tp3_x1_tick (step 8) itself. exv (X3Ki ): the executor's view in static storage, NULL in the harness (every drive gate is skipped then) */
void tp3_x3_tick(tp3_x3 *q, const tp3_x3_in *in, uint32_t budget, double ex_x_s, int ex_nlook, long period_ns, const tp3_x3_exv *exv);
/*  (X3Ki): the accessors the module's x3_drive_glue uses after tp3_x3_tick. drive_out: the one drive output of this call; drive_req: 0 or a TP3_X3_DQ_* code, read AND cleared;
 * fault_latched: 1 while a fault-class stop (REFUSE, FAULT, HB, or fault_pending3) is latched and not yet at rest (the valid-stop fault of r3 s.3.5) */
const tp3_x3_drv *tp3_x3_drive_out(const tp3_x3 *q);
int tp3_x3_drive_req(tp3_x3 *q);
int tp3_x3_fault_latched(const tp3_x3 *q);
/* C1-C16 (START gate): the compared span, for the module's span gate (constant time, no side effect). span: V = verified_s1 (0.0 before the first pass of an epoch). span_on: 1 iff the drive stage runs (in every
 * X2 / X3 state, so that a governed forward tick outside a stream is capped at V and admitted by C8 as well), else 0. teq_equal_ep: regions compared equal in this epoch. */
double tp3_x3_span(const tp3_x3 *q);
int tp3_x3_span_on(const tp3_x3 *q);
uint64_t tp3_x3_teq_equal_ep(const tp3_x3 *q);
/* a new executor epoch (abort at rest, test hook, rebase): gen := 0, flush X1 / X2 / X3, then release-store xe (r2 s.4.1). Replaces
 * tp3_x1_new_epoch(&x1, ex.epoch) in the module's publish_epoch when x3_enable = 1. */
void tp3_x3_set_epoch(tp3_x3 *q, uint64_t ex_epoch);
/* (E8r2 s.2.2): the real abort epoch of the executor is an abort epoch for X3: the module calls this once, before forget_queue(tp), when ex.epoch != epoch_published (see tp3_x3.c) */
/* a section realtime plays itself (a thread), see tp3_x3.c; the module calls them after the tick, at rest and without a stream */
int tp3_x3_own_table(tp3_x3 *q);        /* 1 = its table is compared (V has begun) */
int tp3_x3_let_go(tp3_x3 *q);           /* REST at its start -> IDLE; 1 = done */
int tp3_x3_take_back(tp3_x3 *q, double s);      /* IDLE at its end s -> REST as after a landing; 1 = done */
void tp3_x3_mark_abort_epoch(tp3_x3 *q, int ex_rest_pre);   /* (X3Ki): ex_rest_pre = the executor's rest before its tick (see tp3_x3.c); the harness passes 0 */
/* S0 (B7), setup (not RT): wires the stamp (Seg-V words) and the three Seg-S blocks; call after tp3_x3_init. split_cfg: RT's current (cfg_id, L), from cfg_take (servo thread, O(1)) */
void tp3_x3_split_init(tp3_x3 *q, const _Atomic uint64_t *stamp, tp3_snap *snap, tp3_split_status *sst, tp3_spl_log *slog);
void tp3_x3_judge_init(tp3_x3 *q, const _Atomic uint64_t *word);   /* the judge refusal word of Seg-V (steps.hb); without this call the word is not read */
void tp3_x3_split_cfg(tp3_x3 *q, uint64_t cfg_id, uint64_t L);
void tp3_x3_split_age_init(tp3_x3 *q, tp3_split_age *age);   /* the age observation block of Seg-S (optional; without it the age rules still act, nothing is published) */
/* v14, setup (not RT): wires the grant / commit word (Seg-I x3_req) and the bound-rest word (x3_req_rs) and seeds the token counter (tok0 = the module's monotonic load time in ns, see tp3mod.c);
 * without this call nothing is granted and no request can act. revoke: the module's revoke sites (executor epoch hook, cfg_take); servo thread, O(1), at most one atomic exchange, only while a grant is live. */
void tp3_x3_gr_wire(tp3_x3 *q, _Atomic uint64_t *word, const _Atomic uint64_t *rs_word, uint64_t tok0);
uint64_t tp3_x3_revoke(tp3_x3 *q, uint32_t site);
#endif
