/********************************************************************
* Description: tp3_seg.h
*   S0, the split slice (SPLIT-DESIGN part 2a fix 1, part 2b B1 / B2, part2-errata s.2): three of the four shared-memory segments
*   between the tp3mod RT module, the planner process (tp3planner), the replay producer (s0pub) and the checker (tp3chk). Each
*   segment is its own rtapi_shmem key; tp3mod creates and maps all four at load (uspace: shmget + shmat, every attach is read-write
*   for the same uid, 2a fix 1), so which process may write where is a property of which segments it attaches, not a kernel mapping.
*     Seg-I  intake: RT writes (epoch, live path state, intake records with their hash, the limit block); the planner writes its cons
*            and wk_epoch lines; the planner and the replay producer each beat one counter line (the producer-counter block). RT reads
*            the planner's cons and the two counters only, never content.
*     Seg-C  candidates: the planner writes the candidate chunk ring, the replay producer the candidate step and cell rings; the checker
*            reads them and writes only their cons lines. RT reads NOTHING here (proved by source: tp3mod's objects hold no accessor).
*     Seg-S  status and logs: RT writes the snapshot, the split counters, the split log and the K blocks (x1 log / status, x2 play log /
*            status, x3 status / ctl); the checker writes its verdict log; readers write their cons lines.
*   The fourth segment, Seg-V (sealed), is in tp3_segv.h, which only RT and the checker include: the producers have no definition of it.
*   Unkeyed FNV hashes guard tear and corruption only; serials and ids identify, they do not authenticate (2a fix 1 fault domain:
*   accidental producer or checker faults, not a hostile same-uid process).
*   Every header here is layout only: no code that runs, no libc in the RT build (tp3_port.h rule).
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TP3_SEG_H
#define TP3_SEG_H

#include "tp3_ring.h"                    /* the chunk ring (tp3_ring.h includes tpn_geom.h: EmcPose, PmCartesian) */
#include "tp3_x1_shm.h"                  /* the step / cell ring layouts, without tp3_x1.h and tp3_piece.h (2b s.2 proof (c)) */
#include "tp3_split.h"                   /* the snapshot, the split counters and the split log of Seg-S */

#define TP3_SEG_I_KEY 0x54503249         /* "TP3I" */
#define TP3_SEG_C_KEY 0x54503243         /* "TP3C" */
#define TP3_SEG_S_KEY 0x5450324C         /* "TP3L"; the K single-segment key 0x54503253 ("TP3S") is not used by S0, so a K binary finds no segment */
#define TP3_SHM_MAGIC 0x54503253u
#define TP3_SHM_VERSION 30u /* 30: the intake ring has 4096 slots, not 1024 (Seg-I + 3072 records; every other offset inside it and every other segment unchanged). 29: in the record of a move that is not synchronized the pitch is the F of the program (fword), same place, same size. 28: section-local path coordinate s (rt_sec_w, cell section key). 27: single-writer takeover receipts. */
/* Version 16: Private revision of the v15 checked-X4 format: keyed pin, distinct publication sid, mixed-sid snapshot suffix boundaries; same shared sizes. 15 (private, mutually refusing with v14): Seg-S + 16,576 B at its end, the X4 tail block (tp3_split.h tp3_x4_blk: the RT command report and the latch history; one
                              * writer RT); the step slot's three unused trailing words W1069 / W1070 / W1071 become the entry identity (tp3_x1_shm.h TP3_X1_W_CFG / _JOB / _PUB) and a HEAD's empty body carries the
                              * TP3_X1_PRECW-word publication record (tp3_x1_shm.h), all under the entry hash W11; slot size, ring depths, cell format, Seg-I and Seg-C / Seg-V sizes and every older offset unchanged
                              * (Seg-S 1,836,480 -> 1,853,056 B); fixed capacities 512 / 2048 / LOCATE12 / 65536 unchanged; 14 (one-word semantic ABI exception): Seg-I x3_req (offset, size, alignment unchanged) is the ONE two-writer word: RT writes NONE / GRANT(G), the producer thread only COMMIT(G) by one compare-exchange from GRANT(G); the
                              * logical +1 request is that successful CAS (no request count is stored any more); x3_req_rs keeps one writer (the producer: the bound rest_seq, stored before the CAS) and no request meaning; every other word, owner, offset, size and capacity unchanged;
                              * a v13 process refuses this segment by the header version (and a v14 process a v13 one); 13 (one combined version): A1 chunk ring 256 -> 512 slots (864,448 B), cell ring 1024 -> 2048 cells (131,200 B); Seg-C steps at 864,512, cells at 3,060,096, Seg-C 3,191,296 B; Seg-V stamp at 3,191,296, Seg-V 3,191,424 B (source-derived); F2: Seg-I steps_hb line word 1 named x3_req (producer thread writes, RT reads; size unchanged); no record word, checksum, steps-ring format, Seg-I / Seg-S size change; 12: the cell ring of Seg-C and Seg-V 256 -> 1024 cells (TP3_X1_CELLS), the cell block 16,512 -> 65,664 B; Seg-C 2,644,480 -> 2,693,632 B, the Seg-V stamp 2,644,480 -> 2,693,632 and Seg-V 2,644,608 -> 2,693,760 B (source-derived); no record word, checksum, other ring or other offset changes; 11 (one combined internal version): Seg-V stamp word 11 = the snapshot tick, folded into the stamp hash after pub_ns; Seg-S + 128 B at its end: the age observation block (tp3_split_age); no other offset moves; 10 ( STEP 4): Seg-C steps xend_key / xend_bits (producer line) and vmap_seq / vmap_c / vmap_v (checker line), Seg-I rt_drive / x1_done (the old pad_rt[2]); sizes unchanged; 9 (S0): four segments, chunk seal words, limit block, intake hash; 8 (TEST tree only, X3): + status block 3 (256 B), x3_ctl (64 B); 7 (X2): + play log, status block 2; 6 (X1): + steps ring, cell ring, verdict log, status block; 5: band-2 limits in the chunk (D1, B5) */
#define TP3_INTAKE_SLOTS 4096           /* lines that are handed over and not done: on lines of 0.005 mm 1024 were 5 mm of way, too little to look ahead on at speed */
#define TP3_SEG_I_MORE ((TP3_INTAKE_SLOTS - 1024u) * sizeof(tp3_intake))  /* what Seg-I has grown by since its 1024 slots, for the sizes below */

enum { TP3_SEG_I = 1, TP3_SEG_C = 2, TP3_SEG_V = 3, TP3_SEG_S = 4 };

/* every segment starts with this line; tp3mod fills it at load and stores magic LAST (release); a process of another version or size refuses */
typedef struct {
    uint32_t magic, version;
    uint32_t size, which;                /* sizeof the segment, TP3_SEG_* */
    uint64_t checked_writer;            /* immutable at mapping creation, before magic */
    uint64_t pad[5];
} __attribute__((aligned(64))) tp3_seg_hdr;

#define TP3_TERM_DISTANCE 4             /* term_cond, beside TC_TERM_COND_* 0 .. 3 (emc.hh: EMC_TRAJ_TERM_COND_DISTANCE): tolerance is a distance, the rounding begins at most this far before the corner */
#define TP3_CT_PER_REV 0x40000000       /* in canon_type of a move, beside EMC_MOTION_TYPE_*: feed per revolution. Never on a rapid, and everybody compares canon_type with the rapid only */
enum { TP3_IN_LINE = 1, TP3_IN_ARC = 2, TP3_IN_TAP = 3 };   /* TAP: G33.1 rigid tap (P3.8c) */

/* raw segment, as tpAdd* received it, plus the limits in force at that
 * moment (the planner never reads the INI) */
typedef struct {
    uint64_t iseq;                      /* intake sequence number, never reused */
    uint64_t epoch;                     /* program epoch it belongs to */
    int32_t kind;                       /* TP3_IN_* */
    int32_t canon_type;                 /* EMC_MOTION_TYPE_* */
    int32_t term_cond;                  /* TC_TERM_COND_* in force at the add */
    int32_t turn;                       /* arcs */
    double tolerance;                   /* G64 P; with TP3_TERM_DISTANCE: G64.1 P, Q */
    EmcPose start, end;
    PmCartesian center, normal;         /* arcs */
    double vel;                         /* programmed feed, but no more than ini_maxvel (canon) */
    double ini_maxvel;                  /* path speed limit of the move (canon, axis limits) */
    double acc;                         /* path acceleration limit of the move (canon, axis limits) */
    double ini_maxjerk;                 /* path jerk limit of the move (canon, axis limits), 0 = none */
    double ax_vel[TPN_NAX], ax_acc[TPN_NAX], ax_jerk[TPN_NAX];   /* axis limits at the add (motion getters) */
    double cycle_time;                  /* trajectory period */
    double max_feed_scale;              /* [DISPLAY]MAX_FEED_OVERRIDE */
    int32_t planner_type;
    int32_t atspeed;                    /* the move waits for the spindle at its start */
    int32_t sync;                       /* P3.8: TC_SYNC_NONE / _VELOCITY (G95) / _POSITION (G33) */
    int32_t spindle;                    /* P3.8: the spindle it follows */
    union {
        double uu_per_rev;              /* P3.8, a synchronized move: path units per spindle revolution */
        double fword;                   /* every other one: the F of the program in mm/s (tp3_rprime_feed). 0 = nothing moves but what F counts, vel says it all; -1 = this move has none, or none is known */
    };
    union {
        double tap_scale;               /* P3.8c, a tap: spindle speed ratio out of the hole */
        double ang_tolerance;           /* every other move: G64 E, degrees; 0 = not given */
    };
    uint64_t cfg_id;                    /* S0 (2a fix 11): the configuration epoch the record was queued in */
    uint64_t x4_er;                     /* exact queued enables and route from canon_type */
    uint64_t rhash;                     /* S0 (2a fix 11): RT's word hash over every word above (TP3_INTAKE_HW words), written before prod */
} tp3_intake;
#define TP3_INTAKE_HW (__builtin_offsetof(tp3_intake, rhash) / 8u)
_Static_assert(__builtin_offsetof(tp3_intake, rhash) % 8u == 0u && sizeof(tp3_intake) == __builtin_offsetof(tp3_intake, rhash) + 8u,
               "the intake hash covers whole 64-bit words and is the last word");

typedef struct {
    _Atomic uint64_t prod;              /* next slot RT fills */
    uint64_t pad1[7];
    _Atomic uint64_t cons;              /* next slot the planner releases */
    uint64_t pad2[7];
    tp3_intake slot[TP3_INTAKE_SLOTS];
} __attribute__((aligned(64))) tp3_intake_ring;

/* the limit block (2a fix 10 / 11): the effective limits of configuration epoch cfg_id, as cfg_take captured them, and the
 * trajectory period; planner_type is per move (the intake record). Two copies, by cfg_id parity; RT writes seq0, the body, seq1 (release
 * fences between), then lim_cur = cfg_id (release). A reader takes lim_cur, reads seq1 (acquire), the body, then seq0: equal to cfg_id
 * and to each other, or the read is discarded (torn). L = word hash over the 28 limit words. */
#define TP3_LIMW 28u                     /* v[9], a[9], j[9], cycle_time */
typedef struct {
    _Atomic uint64_t seq0;
    uint64_t cfg_id;
    double lim[TP3_LIMW];
    uint64_t L;
    _Atomic uint64_t seq1;
} __attribute__((aligned(64))) tp3_limblk;               /* 32 words, 256 B */

/* RT alone records the exact completed stock refusal abort.
 * Original LAND evidence survives repeated checked refusals at the same
 * pose. target is the discriminator; only the real executor epoch acts. */
typedef struct {
    _Atomic uint64_t target, job, sid, xe, rs, x, cfg, iseq;
} tp3_refusal_receipt;

typedef struct {
    tp3_seg_hdr h;
    /* RT line. s_base is written before rt_epoch is release-stored; the planner acquire-loads rt_epoch, then reads s_base. rt_s_bits /
     * rt_v_bits: live path position and speed (bit patterns of doubles) every cycle; the pair may be one cycle apart, which the
     * planner's publishing deadline allows for */
    double s_base;
    _Atomic uint64_t rt_epoch;
    _Atomic uint64_t rt_s_bits;
    _Atomic uint64_t rt_v_bits;
    _Atomic uint64_t lim_cur;            /* cfg_id of the current limit block; 0 = none yet */
    _Atomic uint64_t end_iseq;           /* RT -> planner, iseq_next when Task sent the end-of-path fence; 0 = none; reset per epoch */
    /* v10 ( STEP 4): RT -> planner, written every tick ONLY behind `if (x3_drive)` (0 for ever with x3_drive = 0), relaxed:
     * rt_drive = x3_drive | ex.stream_drive << 1 | ex.stream_hold << 2 | (the published rt_epoch & (2^48 - 1)) << 16;
     * x1_done = Seg-V steps cons + 1 = the next Seg-V eseq X1 completes (map M5; X1's flush sets cons = prod, so a flush re-bases it) */
    _Atomic uint64_t rt_drive;
    _Atomic uint64_t x1_done;
    _Atomic uint64_t wk_epoch;           /* planner -> RT: epoch the planner works in (status only) */
    uint64_t pad_wk[7];
    /* the producer-counter block (errata s.2): one line each, RT reads the counter only */
    _Atomic uint64_t chunk_hb;           /* tp3planner's planning loop (H22) */
    uint64_t pad_hb1[7];
    _Atomic uint64_t steps_hb;           /* the replay producer (DEC-1) */
    _Atomic uint64_t x3_req;             /* v14: the grant / commit word, TWO writers (the only two-writer word of Seg-I; encoding TP3_XW_* in tp3_x3.h): RT release-stores GRANT(G) at the one grant site (a live, exact
                                          * LAND / END rest; a fresh token G per rest lifetime) and atomically exchanges it to NONE BEFORE every authority-invalidating change (revoke) and when it consumes a commit;
                                          * the producer thread writes ONLY by ONE compare-exchange GRANT(G) -> COMMIT(G) (acq_rel; no retry, no other store). That CAS is the logical +1 request; it fails once RT revoked G.
                                          * Superseded v13 text, kept for the lineage: v13 (the producer thread's job-transition request count (the same thread that beats steps_hb, never the
                                          * log-drain thread); release-stored by the producer, acquire-loaded by RT; RT acts only on an exact +1 and acknowledges through x3_ctl.xe.
                                          * 0 for ever in a single-job run. The RT and producer logic that use it are NOT part of this ABI step */
    _Atomic uint64_t x3_req_rs;          /* v14: unchanged one writer (the producer thread): the rest_seq the commit is bound to, stored relaxed BEFORE the CAS of x3_req, read by RT only after it acquired COMMIT(G)
                                          * of its own live grant; it publishes nothing by itself (no +1 meaning, no staging). Lineage: v13: the RT rest_seq (status block 3 word 0) of the exact actual LAND / END rest the producer observed before its request; stored relaxed
                                          * by the same producer thread BEFORE the release store of x3_req, read by RT after its acquire load of x3_req; RT acts only if it equals its own rest_seq and LAND latch.
                                          * 0 for ever in a single-job run. One writer (the producer thread); v13 is the unreleased private version, never built before this definition */
    _Atomic uint64_t rt_sec_w;        /* v28: RT's one-word seqlock for (section, rt_s): 2 x (rebases in this program epoch), odd while rt_s_bits changes section. Writer RT only */
    uint64_t reserved_od287[4];       /* reserved v20 offsets; word 0 = the producer's terminal word; word 3 = RT's generation-flux word (TP3_SEGI_GENW): odd while RT flushes its stream generation, strictly increasing, writer RT only (layout and size unchanged) */
    tp3_limblk lim[2];
    tp3_intake_ring intake;
    tp3_refusal_receipt refusal;
} tp3_seg_i;

/* the index of RT's generation-flux word in Seg-I reserved_od287[]. RT (tp3_x3.c, at every flush of its stream generation: a new executor epoch, a generation bump) stores an odd value BEFORE the flush and the next even
 * value AFTER the ack word x3_ctl.xe, release; it only grows. The checker samples it with the snapshot of its cycle and revalidates it immediately before every Seg-V release (an odd or changed value: the release waits) */
#define TP3_SEGI_GENW 3u
/* word 0 is (program epoch << 32) | (TP3P_AB_* << 8) | 1. Bit 1 marks a close that counts only in its own program epoch (a hook refusal, a missing report of a section's end); without it the word counts in
 * that epoch and every later one (tp3mod.c x3_drive_glue) */
#define TP3_SEGI_PWORD_SCOPED 2u
/*  (closes  as a class): the index of RT's FRAME sequence word in Seg-I reserved_od287[] (layout and size unchanged). It is the stock head/tail seqlock: even = the frame (rt_epoch, rt_sec_w section, rt_s_bits, rt_v_bits) is stable,
 * odd = RT is writing it. RT increments it to odd BEFORE it stores any field of the frame (the reset in publish_epoch, a section change and every ordinary cyclic position / speed update), and to the next even value AFTER the last store (release).
 * It is strictly monotonic and NEVER reset (not at an epoch change, not at a module reload: RT continues from the stored value), so the planner's two reads of it around a sample cannot match across a reset: a frame mixing two published states is structurally impossible. Writer RT only */
#define TP3_SEGI_FRAMESEQ 2u


typedef struct {
    tp3_seg_hdr h;
    tp3_ring chunks;                     /* candidate chunks: tp3planner -> checker */
    tp3_x1_steps steps;                  /* candidate steps: replay producer -> checker */
    tp3_x1_cells cells;                  /* candidate cells: replay producer -> checker */
    tp3_attempt_q request;
} tp3_seg_c;

/* ---- Seg-S: the part the checker reads or writes comes first (the snapshot, the split counters and the split log are tp3_split.h's);
 * the K blocks follow as bytes whose layout tp3_shm.h defines ---- */
/* the checker's verdict log (errata s.2): checker writes, overwrite ring (no consumer; the checker's own file is the record);
 * record word 0 = word 15 = the record number + 1; words in tp3chk.c */
#define TP3_CHK_LOG 4096u
typedef struct {
    _Atomic uint64_t prod;
    uint64_t pad1[7];
    uint64_t rec[TP3_CHK_LOG][16];
} __attribute__((aligned(64))) tp3_chk_log;
/* x1_log 524,416 + x1_status 128 + x2_plog 524,416 + x2_stat 128 + x3_stat 256 + x3_ctl 64; tp3_shm.h asserts it */
#define TP3_SEG_S_RT_BYTES 1049408u
typedef struct {
    tp3_seg_hdr h;
    tp3_snap snap;
    tp3_split_status sst;
    tp3_chk_log clog;
    tp3_spl_log slog;
    unsigned char rt[TP3_SEG_S_RT_BYTES] __attribute__((aligned(64)));
    tp3_split_age age;                  /* (format version 11): the age observation block, appended after the K blocks so that every earlier offset stays */
    tp3_x4_blk x4;                      /* v15: the X4 command report and latch history (tp3_split.h), appended after the age block so that every earlier offset stays */
    tp3_attempt_j disposition;
    tp3_attempt_d decision;
    _Atomic uint64_t vector[TP3_X4_HIST][8]; /* RT latch history, indexed by absolute count */
} tp3_seg_s;

_Static_assert(sizeof(tp3_seg_hdr) == 64u && sizeof(tp3_limblk) == 256u, "S0 segment blocks: 64 / 256 B");
_Static_assert(__builtin_offsetof(tp3_seg_i, wk_epoch) % 64u == 0u && __builtin_offsetof(tp3_seg_i, chunk_hb) % 64u == 0u &&
               __builtin_offsetof(tp3_seg_i, steps_hb) % 64u == 0u && __builtin_offsetof(tp3_seg_i, lim) % 64u == 0u,
               "Seg-I: one writer per cache line");
/* end_iseq takes the first word of the old 3-word pad_rt; v10 ( STEP 4, Line C N5): rt_drive / x1_done take the last two
 * words (offsets 112 / 120, RT's own line 64 .. 127); every offset after them and the size stay as before */
_Static_assert(__builtin_offsetof(tp3_seg_i, s_base) == 64u &&
               __builtin_offsetof(tp3_seg_i, end_iseq) == __builtin_offsetof(tp3_seg_i, lim_cur) + 8u &&
               __builtin_offsetof(tp3_seg_i, end_iseq) == 104u &&
               __builtin_offsetof(tp3_seg_i, rt_drive) == 112u && __builtin_offsetof(tp3_seg_i, x1_done) == 120u &&
               __builtin_offsetof(tp3_seg_i, wk_epoch) == 128u,
               "Seg-I v10: end_iseq, rt_drive, x1_done are named words of the old pad_rt[3]; layout unchanged");
/* v10 ( STEP 4, CARRIER (5)): Seg-C's steps ring on a cache line and the cell ring right after it, as in v9 */
_Static_assert(__builtin_offsetof(tp3_seg_c, steps) % 64u == 0u &&
               __builtin_offsetof(tp3_seg_c, cells) == __builtin_offsetof(tp3_seg_c, steps) + 2195584u &&
               __builtin_offsetof(tp3_seg_c, request) == __builtin_offsetof(tp3_seg_c, cells) + 131200u &&
               __builtin_offsetof(tp3_seg_c, steps) == 938240u &&
               __builtin_offsetof(tp3_seg_c, cells) == 3133824u && sizeof(tp3_seg_c) == 3265216u,
               "Seg-C v13: chunk ring 938,176 B (512 slots x 1,832 B), the steps ring (format unchanged) moves to 938,240, the cell ring is 131,200 B at 3,133,824, request at 3,265,024, Seg-C is 3,265,216 B (was 864,448 / 864,512 / 3,060,096 / 3,191,296 / 3,191,488)");
/* v13: x3_req is word 1 of the producer's steps_hb line; the line keeps one writer (the producer thread) and every later offset and the size stay */
_Static_assert(sizeof(tp3_ring) == 938176u && __builtin_offsetof(tp3_seg_i, x3_req) == __builtin_offsetof(tp3_seg_i, steps_hb) + 8u &&
               __builtin_offsetof(tp3_seg_i, x3_req_rs) == __builtin_offsetof(tp3_seg_i, steps_hb) + 16u &&
               __builtin_offsetof(tp3_seg_i, reserved_od287) == __builtin_offsetof(tp3_seg_i, steps_hb) + 32u &&
               __builtin_offsetof(tp3_seg_i, lim) == __builtin_offsetof(tp3_seg_i, steps_hb) + 64u && __builtin_offsetof(tp3_seg_i, refusal) == 566208u + TP3_SEG_I_MORE && sizeof(tp3_seg_i) == 566272u + TP3_SEG_I_MORE,
               "Seg-I v22: the 64-byte RT refusal receipt follows the v21 intake");
_Static_assert(__builtin_offsetof(tp3_seg_i, rt_sec_w) == __builtin_offsetof(tp3_seg_i, steps_hb) + 24u &&
               __builtin_offsetof(tp3_seg_i, reserved_od287) == __builtin_offsetof(tp3_seg_i, steps_hb) + 32u &&
               __builtin_offsetof(tp3_seg_i, rt_sec_w) == 280u && __builtin_offsetof(tp3_seg_i, lim) == 320u &&
               __builtin_offsetof(tp3_seg_i, refusal) == 566208u + TP3_SEG_I_MORE && sizeof(tp3_seg_i) == 566272u + TP3_SEG_I_MORE, "v28 Seg-I");
_Static_assert(__builtin_offsetof(tp3_seg_c, cells) == 3133824u && sizeof(tp3_seg_c) == 3265216u &&
               sizeof(tp3_seg_s) == 1902976u, "v28 sizes: Seg-C 3,265,216 B, Seg-S unchanged");
/* v14: the grant / commit word x3_req. Tag in bits 63..62, token G in bits 61..0 (G != 0; RT's never-reused per-load counter seeded from the monotonic clock, see tp3_x3.c gr_grant).
 * NONE = 0 (no live grant); GRANT(G) = RT's live authority for exactly one LAND / END rest lifetime; COMMIT(G) = the producer's one successful CAS on GRANT(G); tag 3 is never written by a valid writer.
 * The steps_hb line now has two writers ( / the v13 one-writer rule is replaced for THIS word only; steps_hb and x3_req_rs keep the producer as their only writer). */
/* the encoding macros TP3_XW_* are in tp3_x3.h (RT / X3 includes it without this header; the producer includes both) */
_Static_assert(__builtin_offsetof(tp3_seg_i, x3_req) % 8u == 0u && sizeof(((tp3_seg_i *)0)->x3_req) == 8u && __alignof__(_Atomic uint64_t) == 8u,
               "Seg-I v14: the grant / commit word is one naturally aligned 8-byte word (one cache line, never split)");
_Static_assert(__atomic_always_lock_free(8, 0), "Seg-I v14: 8-byte atomics are native lock-free on the target (x86-64 lock xchg / lock cmpxchg): no libatomic helper, no hidden lock, no fallback");
_Static_assert(__builtin_offsetof(tp3_seg_s, rt) % 64u == 0u && sizeof(tp3_seg_s) % 64u == 0u, "Seg-S: the K blocks start on a cache line");
_Static_assert(__builtin_offsetof(tp3_seg_s, age) == __builtin_offsetof(tp3_seg_s, rt) + TP3_SEG_S_RT_BYTES && __builtin_offsetof(tp3_seg_s, age) % 64u == 0u, "the age block follows the K blocks directly, on a cache line");
/* v15: the X4 tail block follows the age block directly; v14 Seg-S 64 + 128 + 128 + 524,352 + 262,272 + 1,049,408 + 128 = 1,836,480 B, + 16,576 = 1,853,056 B */
_Static_assert(__builtin_offsetof(tp3_seg_s, x4) == __builtin_offsetof(tp3_seg_s, age) + 128u && __builtin_offsetof(tp3_seg_s, x4) == 1836480u &&
               __builtin_offsetof(tp3_seg_s, disposition) == 1886016u &&
               __builtin_offsetof(tp3_seg_s, decision) == 1886336u &&
               __builtin_offsetof(tp3_seg_s, vector) == 1886592u && sizeof(tp3_seg_s) == 1902976u && sizeof(tp3_seg_s) % 64u == 0u, "Seg-S v16: X4 block at 1,836,480, report-origin history appended");
#endif
