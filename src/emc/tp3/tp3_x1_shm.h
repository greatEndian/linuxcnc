/* tp3_x1_shm.h: the shared-memory LAYOUT of X1's blocks (steps ring, cell ring, verdict log, status block) and the constants that define it, with no code
 * (S0, SPLIT-DESIGN part 2b B1 / B2, errata s.2). Moved unchanged out of tp3_x1.h, which includes this file, so that the checker tp3chk can map the candidate
 * (Seg-C) and sealed (Seg-V) rings without including tp3_x1.h or tp3_piece.h (2b s.2 proof (c)). Layout numbers: X0-SPEC.r2 s.2, s.6.1. RT headers only. */
#ifndef TP3_X1_SHM_H_INCLUDED
#define TP3_X1_SHM_H_INCLUDED
#include "tp3_port.h"
#include "tp3_frame.h"

#define TP3_X1_RING 256u                /* steps ring depth (s.2.4) */
#define TP3_X1_CELLS 2048u              /* cell ring depth (s.2.5; 256 -> 1024; 1024 -> 2048, = TP3_X1_WIN = TP3G_CELLS_CAP = TP3G_SEC_ROWS; ring indices are modulo, not masks) */
#define TP3_X1_LOG 4096u                /* verdict log depth (s.6.1) */
#define TP3_X1_CAP1 16u                 /* pieces per step (A-9) */
#define TP3_X1_CAP2 512u                /* pieces per stop (A-9) */
#define TP3_X3_NLEAD 78u                /*  (Line C ): STEP 3b's N_lead = ceil(W / 1 ms) 68 + TP3_X2_HCAP 9 + 1 (PLAN.r5 (1) F1), a COUNT of Seg-V entries;
                                         * read by tp3planner's need gate, asserted against TP3_X2_HCAP in s0_pub.c (which sees tp3_x2.h) */
#define TP3_X1_HDRW 13u                 /* header words (F-7) */
#define TP3_X1_STEPW 13u                /* first word of the STEP record: byte 104 */
#define TP3_X1_STOPW 45u                /* first word of the STOP record: byte 360 */
#define TP3_X1_SLOTW 1072u              /* slot = 8,576 B = 134 cache lines; 1,069 words used */
#define TP3_X1_BODYW 1056u              /* 2 x (16 + 512) body words at most */
#define TP3_X1_FNV0 0xcbf29ce484222325ull
#define TP3_X1_FNVP 0x100000001b3ull

/* ---- v15 ( scoped wire): THE ENTRY IDENTITY AND THE PUBLICATION RECORD.
 * (1) Every entry (HEAD and step) carries three identity words in the slot's unused tail (largest body index 1068, TP3_X1_STOPW + 2 x TP3_X1_CAP2 - 1):
 *       W1069 TP3_X1_W_CFG  the configuration epoch (lim_cur) the publication was generated under
 *       W1070 TP3_X1_W_JOB  the CANONICAL job sid E * 1024 + 1 + k of the logical job (tp3g_handoff.h): unchanged across publications of one job
 *       W1071 TP3_X1_W_PUB  the publication digest: the FNV word hash (tp3_x1_hash_word from TP3_X1_FNV0) over the TP3_X1_PRECW words of its HEAD's record
 *     W2 is the publication sid (E << 32 | (p + 1), monotonic within the epoch and not reusable); W4 = latch count << 16 | attempt (EX11; attempt 0 here).
 * (2) A HEAD has n1 = 0 (X1 / the checker refuse anything else), so its step area (slot words TP3_X1_STEPW .. TP3_X1_STOPW - 1, 32 words) was unused up to v14; it
 *     carries the publication record in slot words TP3_X1_STEPW .. TP3_X1_STEPW + TP3_X1_PRECW - 1. Its stop pieces stay at TP3_X1_STOPW as before.
 *     RT's COMPACT copy (the X2 slot W, tp3_x1.c BLOCK) keeps the stop pieces at TP3_X1_HDRW + b exactly as before (every evaluator reads them there) and puts the
 *     record at TP3_X1_PRECOPY .. + TP3_X1_PRECW - 1 (compact pieces end at most at 1036, record occupies 1037 .. 1060).
 * (3) THE ENTRY HASH W11 (v15): FNV over W0 .. W10, then the tp3_x1_bodyw(...) body words in BODY ORDER (a HEAD: the TP3_X1_PRECW record words, then its 2 n2 stop
 *     words; a step: the 2 n1 step then the 2 n2 stop words, as up to v14), then W1069, W1070, W1071. Every writer (x1_feed.h), the checker (tp3chk.c) and RT
 *     (tp3_x1.c, tp3_x3.c reverify) use it.
 *     An entry whose identity words or record are all 0 is a LEGACY-GRAMMAR entry (the x1c replay files carry none): it hashes the zero words; X1 copies them; the
 *     checker gives such a stream CG_X4ID online (it never carries an X4 command authority) and judges it as before offline. */
#define TP3_X1_W_CFG 1069u
#define TP3_X1_W_JOB 1070u
#define TP3_X1_W_PUB 1071u
#define TP3_X1_PRECW 24u                /* publication record words in a HEAD body */
#define TP3_X1_PTAG 0x5450325834501001ull   /* "TP3X4P" | format 16 | record rev 1 */
/* Non-LAND continuation. PARENT is the verified stopped sid, JOIN its
 * rest_seq, and PARENT_HASH its sealed W11. All other words keep their
 * normal meanings, including the canonical job range and source report. */
#define TP3_X1_REST_TAG 0x5450325834521501ull
/* PR_PARENT_HASH names the incumbent publication digest in a FIFO join.
 * RT supplies the true resident W11 at commit. PR_JOIN is the final grid. */
#define TP3_X1_FIFO_TAG 0x5450325834461501ull
#define TP3_X1_PIN_LOST (1ull << 63)     /* acknowledgement of a lost or refused publication pin */
#define TP3_X4_PSER_MAX 0xffffffffull
/* LIMITS AXIS BY AXIS: the mark of a publication whose motion the checker has judged for every axis on its own, not against V, A and J of the cells. It is
 * bit 63 of PR_PSER in the record of the HEAD (a serial has 32 bits). The digest of the record (W1071) is in every entry of the publication, so no step can
 * leave the mark of its HEAD, and no other word of the layout changes */
#define TP3_X1_AXES (1ull << 63)
/* Publication serials have their own namespace. The canonical job remains
 * E * 1024 + 1 + k in W_JOB, and is not advanced by a publication. */
static inline uint64_t tp3_x4_publication_sid(uint64_t E, uint64_t p)
{
    return (E < (1ull << 22) && p < TP3_X4_PSER_MAX) ? (E << 32) | (p + 1u) : 0u;
}
enum { TP3_X1_PR_TAG = 0,               /* TP3_X1_PTAG */
       TP3_X1_PR_JOB,                   /* the canonical job sid (= W1070) */
       TP3_X1_PR_PSER,                  /* publication serial p: W2 = (E << 32) | (p + 1); bit 63 = TP3_X1_AXES */
       TP3_X1_PR_CFG,                   /* the configuration epoch (= W1069) */
       TP3_X1_PR_LATCH,                 /* the RT latch count the publication was planned under (= W4 >> 16); the checker reads RT's history entry of this count */
       TP3_X1_PR_NET,                   /* the latch's net_feed_scale bits (history TP3_X4H_NET) */
       TP3_X1_PR_FSF,                   /* the latch's feed component bits */
       TP3_X1_PR_FSR,                   /* the latch's rapid component bits */
       TP3_X1_PR_VLIM,                  /* the latch's vLimit bits */
       TP3_X1_PR_ER,                    /* the latch's enables | route << 8 (history TP3_X4H_ER) */
       TP3_X1_PR_LISEQ,                 /* the latch's source iseq (history TP3_X4H_ISEQ) */
       TP3_X1_PR_ACT,                   /* the active move the producer observed when it took the snapshot (report TP3_X4R_ACT_ISEQ); = PR_ISEQ0 for a job planned at its own rest */
       TP3_X1_PR_SCALE,                 /* the applied scale s_job, bits: = PR_NET (the latch's own route is the job's route); > 0 */
       TP3_X1_PR_ISEQ0,                 /* the job's iseq_first */
       TP3_X1_PR_ISEQ1,                 /* the job's iseq_last */
       TP3_X1_PR_SEQ0,                  /* the job's chunk seq_first */
       TP3_X1_PR_SEQ1,                  /* the job's chunk seq_last */
       TP3_X1_PR_ORIGIN,                /* the job's planned origin bits (absolute s) */
       TP3_X1_PR_SEND,                  /* the job's planned s_end bits */
       TP3_X1_PR_ROWS,                  /* canonical job row digest */
       TP3_X1_PR_REPORT,                /* actual RT report tick pinned with this publication */
       TP3_X1_PR_PARENT,                /* actual prior publication sid, 0 for canonical job start */
       TP3_X1_PR_JOIN,                  /* c1, 0 for canonical job start */
       TP3_X1_PR_PARENT_HASH };         /* exact checked Seg-V W11 of c1, 0 for job start */
_Static_assert(TP3_X1_PR_PARENT_HASH == TP3_X1_PRECW - 1u, "X4 publication record size");

#define TP3_X1_PRECOPY 1037u            /* the record in RT's compact copy: TP3_X1_HDRW + 2 x TP3_X1_CAP2 */
_Static_assert(TP3_X1_HDRW == 13u && TP3_X1_STEPW == 13u && TP3_X1_STOPW == 45u && TP3_X1_STEPW + TP3_X1_PRECW <= TP3_X1_STOPW &&
               TP3_X1_PRECOPY == TP3_X1_HDRW + 2u * TP3_X1_CAP2 && TP3_X1_PRECOPY + TP3_X1_PRECW <= TP3_X1_W_CFG &&
               TP3_X1_STOPW + 2u * TP3_X1_CAP2 == TP3_X1_W_CFG && TP3_X1_W_PUB < TP3_X1_SLOTW,
               "v15: the record fits a HEAD's step area and RT's compact copy; the identity words are the slot's unused tail");

/* the v15 body: header word 5 (flags low, bit 0 = HEAD; n1 high) and word 6 (n2 low). A HEAD's body is the record then its stop words. These helpers do not
 * bound n1 / n2: every caller checks n1 <= TP3_X1_CAP1, n2 <= TP3_X1_CAP2 and (for a HEAD) n1 == 0 before it reads a body word. */
static inline uint32_t tp3_x1_bodyw(uint64_t w5, uint64_t w6)
{
    uint32_t n2 = (uint32_t)(w6 & 0xFFFFFFFFull);
    return (w5 & 1u) ? TP3_X1_PRECW + 2u * n2 : 2u * ((uint32_t)(w5 >> 32) + n2);
}
/* the RING slot word of body word b (0 .. bodyw - 1) */
static inline uint32_t tp3_x1_bodyslot(uint64_t w5, uint32_t b)
{
    uint32_t n1 = (uint32_t)(w5 >> 32);
    if (w5 & 1u) return b < TP3_X1_PRECW ? TP3_X1_STEPW + b : TP3_X1_STOPW + (b - TP3_X1_PRECW);
    return b < 2u * n1 ? TP3_X1_STEPW + b : TP3_X1_STOPW + (b - 2u * n1);
}
/* the COMPACT copy word of body word b (RT's X2 slot W and the X3 reverify): pieces at TP3_X1_HDRW + piece word as up to v14, a HEAD's record at TP3_X1_PRECOPY */
static inline uint32_t tp3_x1_bodycopy(uint64_t w5, uint32_t b)
{
    if (w5 & 1u) return b < TP3_X1_PRECW ? TP3_X1_PRECOPY + b : TP3_X1_HDRW + (b - TP3_X1_PRECW);
    return TP3_X1_HDRW + b;
}

/* entry flags (header word 5, low half) */
#define TP3_X1_F_HEAD 1u
#define TP3_X1_F_FIRST 2u
#define TP3_X1_F_ZERO_END 16u  /* checked interior terminal of a FIFO zero-scale stream */
#define TP3_X1_F_LAND 4u
#define TP3_X1_F_INTERNAL_STOP 8u       /* W10 is the exact published stop, same stream continues */
_Static_assert(TP3_X1_F_HEAD == 1u, "v15: tp3_x1_bodyw / _bodyslot / _bodycopy test the HEAD flag as bit 0 of header word 5");
#define TP3_X1_INTERNAL_REST 1e-12      /* the executor's rest bound for v and a */

/*  (R-A, SCRATCH): the OPEN-PREFIX grammar. One job whose chunks, rows and steps are still being appended while it plays. Same record sizes and
 * offsets as v28. Used only by a HEAD whose PR_TAG is TP3_X1_OTAG and by every step of that publication:
 *   W5 bit 5 = TP3_X1_F_OPEN; W5 bits 6..14 = required chunk count - 1 (from the anchor's chunk to the stored stop's end); bits 15..25 = required cell
 *   count - 1; bits 26..31 = the frame of its numbers, mod 64 (tp3_frame.h), on the HEAD as well; n1 stays in bits 32..63.
 *   W6 bits 32..63 = 1 + (chunk seq at the step's anchor - HEAD PR_SEQ0), the successor at an exact chunk edge; 0 on the HEAD. W6 bits 0..31 stay n2.
 *   W10 on an ordinary step (not LAND, not INTERNAL_STOP) = the applied feed scale's bits (R-A: = the HEAD's PR_SCALE). W4 is unchanged (the RT latch).
 *   PR_ISEQ1 / PR_SEQ1 / PR_SEND / PR_ROWS of the HEAD bind the INITIAL prefix; LAND binds the actual terminal chunk. */
#define TP3_X1_F_OPEN 32u
#define TP3_X1_F_MASK 63u
#define TP3_X1_FRAME(w5) (((uint32_t)(w5) >> 26) & 63u)
#define TP3_X1_FRAME_BITS(n) ((uint64_t)((n) & 63u) << 26)
#define TP3_X1_COV_CH(w5) (((uint32_t)(w5) >> 6) & 511u)
#define TP3_X1_COV_CE(w5) (((uint32_t)(w5) >> 15) & 2047u)
#define TP3_X1_COV(ch, ce) (((uint64_t)(((ch) - 1u) & 511u) << 6) | ((uint64_t)(((ce) - 1u) & 2047u) << 15))
_Static_assert(TP3_X1_CELLS == 2048u && TP3_X1_CAP1 == 16u, "R-A coverage fields: 11 bits for cells");
#define TP3_X1_OTAG 0x5450325834523901ull   /* open-prefix start of a job */
/* the FLAG bits of header word 5: an open record's coverage fields are not flags. A legacy record keeps all 32 low bits, so an unknown bit is still refused */
static inline uint32_t tp3_x1_flags(uint64_t w5)
{
    return (w5 & TP3_X1_F_OPEN) ? ((uint32_t)w5 & TP3_X1_F_MASK) : (uint32_t)w5;
}
/* a HEAD that starts a job (no parent): the v15 tag or the open-prefix tag */
static inline int tp3_x1_tag_start(uint64_t tag) { return tag == TP3_X1_PTAG || tag == TP3_X1_OTAG; }

/* gate mask bits (per record, 16 bits, s.3.4) */
enum { TP3_G_GH = 1 << 0, TP3_G_GJ = 1 << 1, TP3_G_GV = 1 << 2, TP3_G_GA = 1 << 3, TP3_G_GP = 1 << 4, TP3_G_GN = 1 << 5,
       TP3_G_GE = 1 << 6, TP3_G_GB = 1 << 7, TP3_G_ST_V = 1 << 8, TP3_G_ST_A = 1 << 9, TP3_G_ST_N = 1 << 10, TP3_G_ST_CUR = 1 << 11,
       TP3_G_END_V = 1 << 12, TP3_G_END_A = 1 << 13, TP3_G_END_S = 1 << 14, TP3_G_END_L = 1 << 15 };

/* ---- shared memory blocks (s.2.4, s.2.5, s.6.1); two cache lines of control each, 64-byte aligned ---- */
typedef struct { uint64_t w[TP3_X1_SLOTW]; } tp3_x1_slot;
typedef struct {
    _Atomic uint64_t prod;              /* publisher: next slot it fills */
    _Atomic uint64_t hb;                /* publisher heartbeat (DEC-1); S0: unused in Seg-C and Seg-V, the beat is in the Seg-I producer-counter block (errata s.2) */
    /* v10 ( STEP 4, CARRIER (2)): the stored-stop carrier, Seg-C only, written by the producer (s0pub -> x1f_put_entry_k, carry = 1) on its own line before the
     * release of prod. A seqlock: xend_key = 0, release fence, xend_bits, xend_key = p + 1 (release). xend_bits = the bits of the RUNNING MAX of x_end over the stream's
     * entries up to key p + 1; key 0 = none / invalid. Reset (key 0, max dropped) at each stream-epoch handshake. Seg-V (same type): 0, never read */
    _Atomic uint64_t xend_key;
    _Atomic uint64_t xend_bits;
    /* Seg-C only. The producer writes c, then release-stores the unique
     * claim sid. The checker retains RT's latch-history entry under that
     * sid until HEAD verdict or explicit pre-HEAD abandon. ACK is sid, or
     * sid | LOST. No acknowledgement of an earlier sid authorizes a HEAD.
     * The named words fit the old pads, preserving ring sizes and offsets. */
    _Atomic uint64_t x4_claim;
    _Atomic uint64_t x4_claim_sid;       /* release commit of the latch claim; non-reused publication identity */
    _Atomic uint64_t x4_abandon;         /* owner abandons this publication before publishing its HEAD */
    _Atomic uint64_t x4_claim_tick;      /* exact report-origin tick, before release of claim sid */
    _Atomic uint64_t cons;              /* RT: next slot it releases */
    /* v10 ( STEP 4, map M5): Seg-C only, written by the checker (tp3chk) on its own consumer line after each seal, a seqlock (vmap_seq odd while written):
     * vmap_c = the Seg-C eseq (idx + 1) of the last entry it sealed, vmap_v = Seg-V prod after that seal. nRT only; Seg-V (same type, RT owns cons there): 0, never read */
    _Atomic uint64_t vmap_seq;
    _Atomic uint64_t vmap_c;
    _Atomic uint64_t vmap_v;
    _Atomic uint64_t x4_pin;            /* checker's acknowledgement: publication sid, or sid | LOST */
    _Atomic uint64_t x4_abandon_ack;    /* Seg-C checker: exact pre-HEAD retirement complete */
    uint64_t pad2[2];
    tp3_x1_slot slot[TP3_X1_RING];
} __attribute__((aligned(64))) tp3_x1_steps;          /* 128 + 256 x 8,576 = 2,195,584 B */
typedef struct {
    _Atomic uint64_t cprod;
    uint64_t pad1[7];
    _Atomic uint64_t ccons;
    uint64_t pad2[7];
    uint64_t cell[TP3_X1_CELLS][8];     /* cseq, epoch, s0, s1, V, A, J, checksum */
} __attribute__((aligned(64))) tp3_x1_cells;          /* 128 + 65,536 = 65,664 B (v12; 128 + 16,384 = 16,512 B up to v11) */
typedef struct {
    _Atomic uint64_t lprod;             /* RT */
    uint64_t pad1[7];
    _Atomic uint64_t lcons;             /* reader */
    uint64_t pad2[7];
    uint64_t rec[TP3_X1_LOG][16];
} __attribute__((aligned(64))) tp3_x1_log;            /* 128 + 524,288 = 524,416 B */
typedef struct {                        /* 128 B, RT writes (relaxed) */
    _Atomic uint64_t w[16];
} __attribute__((aligned(64))) tp3_x1_status;
/* status words: 0 tick | 1 entries completed | 2 in-flight eseq | 3 phase | 4 charged ops of the last tick | 5 max charged in any tick
 * 6 max wait ticks | 7 log_dropped | 8 cells loaded | 9 cells refused | 10 cells retired | 11 window fill max | 12 win_edge
 * 13 hb_stale_events (low) + hb_age_max (high) | 14 max nlook (low) + hb_stale_ticks (high) | 15 max |ex->x.s| (double bits) */

/* THE JUDGE REFUSAL WORD. In SEG-V ONLY, tp3_x1_steps.hb (the "unused" word above) is the one word by which the judge (tp3chk, its only writer) tells RT that it REFUSED a cell, step or
 * chunk of the live epoch. Layout: bits 63..32 E = the executor epoch counter (the stream epoch xe >> 32; the same counter for every kind: cell and step records carry xe = E << 32 | gen, chunk records carry E),
 * bits 31..24 G = the low 8 bits of the stream generation (xe & 0xFF; information only, never compared), bits 23..20 kind (1 step, 2 cell, 3 chunk, as the judge's RK_STEP / RK_CELL / RK_CHUNK; any other value is an
 * unknown kind), bits 19..0 count (1 .. 0xFFFFF, wraps to 1, never 0; one count per REFUSE verdict of the live E, restarting only when E changes; the word is stored BEFORE the verdict's log record).
 * Reader: tp3_x3.c judge_word, one acquire load per tick: a refusal is E equal to RT's live xe >> 32, a count different from the last one acted on, and a nonzero kind, whatever G (an unknown kind still faults);
 * another E, or an unchanged count, is ignored. Readers of this word elsewhere: tp3_x1.c:529 reads st->hb ONLY when hb_src is NULL, i.e. in the test harnesses (x1_harness.c, x3_harness.c, xdrive_base.c); in the
 * product tp3mod.c sets hb_src = &segi->steps_hb right after tp3_x1_init (tp3mod.c:2558-2559), before any tick. In Seg-C the word stays unused, as at :35 (S0: the beat is the Seg-I counter steps_hb, s0_pub.c:88). */
_Static_assert(sizeof(tp3_x1_steps) == 2195584u, "X1 steps ring must be 128 + 256 x 8,576 B");
/* v10 ( STEP 4, CARRIER (5) + M5): the named pad words; every other offset and the size as in v9 */
_Static_assert(__builtin_offsetof(tp3_x1_steps, prod) == 0u && __builtin_offsetof(tp3_x1_steps, hb) == 8u &&
               __builtin_offsetof(tp3_x1_steps, xend_key) == 16u && __builtin_offsetof(tp3_x1_steps, xend_bits) == 24u &&
               __builtin_offsetof(tp3_x1_steps, x4_claim) == 32u && __builtin_offsetof(tp3_x1_steps, x4_claim_sid) == 40u &&
               __builtin_offsetof(tp3_x1_steps, x4_abandon) == 48u && __builtin_offsetof(tp3_x1_steps, x4_claim_tick) == 56u && __builtin_offsetof(tp3_x1_steps, cons) == 64u &&
               __builtin_offsetof(tp3_x1_steps, vmap_seq) == 72u && __builtin_offsetof(tp3_x1_steps, vmap_c) == 80u &&
               __builtin_offsetof(tp3_x1_steps, vmap_v) == 88u && __builtin_offsetof(tp3_x1_steps, x4_pin) == 96u && __builtin_offsetof(tp3_x1_steps, x4_abandon_ack) == 104u && __builtin_offsetof(tp3_x1_steps, pad2) == 112u &&
               __builtin_offsetof(tp3_x1_steps, slot) == 128u,
               "X1 steps ring v10: xend_key / xend_bits on the producer line, vmap_seq / vmap_c / vmap_v on the consumer line; layout otherwise v9");
_Static_assert(__atomic_always_lock_free(8, 0), "v10: the 8-byte shared words must be lock-free");
_Static_assert(sizeof(tp3_x1_cells) == 131200u, "X1 cell ring must be 131,200 B (v13: 128 + 2048 x 64; v12 was 65,664)");
/* v28: the named pad1[] words of the cell ring header. LAST: the -J feed's last-cell mark (x1_feed.h). SECKEY: the section key of the cells of the live stream epoch = the job's first
 * chunk seq + 1 (0 = never written); volatile store by the cell producer BEFORE its first cell of the job, published by that cell's release fence and cprod release store */
#define TP3_X1_CPAD_LAST 0u
#define TP3_X1_CPAD_SECKEY 1u
/* EPTAG = the stream-epoch tag of the section descriptor = the full 64-bit stream epoch xe the key SECKEY belongs to; 0 = invalid (never a committed xe).
 * pad1[2] is a spare aligned word of the same producer line inside the v28 layout (sizeof unchanged). The producer is the sole writer: invalidate the tag, store the key (release), commit the tag (release).
 * The checker acquire-loads tag, key, tag and uses the key only for equal tags that equal the cell's stream epoch. */
#define TP3_X1_CPAD_EPTAG 2u
/* strict section-local span bound, mm; |s| >= this, nonfinite or unordered is refused by the producer (run_section_job) and independently by tp3chk (do_cell, do_chunk) */
#define TP3_S_LOCAL_BOUND 35149.0
_Static_assert(33 * (long)TP3_S_FRAME < 16 * (long)TP3_S_LOCAL_BOUND, "no number of a chunk or a cell may reach the bound: WRAP + PIECE = 33 / 16 FRAME (tp3_frame.h)");
_Static_assert(__builtin_offsetof(tp3_x1_cells, pad1) == 8u && TP3_X1_CPAD_SECKEY == 1u &&
               __builtin_offsetof(tp3_x1_cells, ccons) == 64u && __builtin_offsetof(tp3_x1_cells, cell) == 128u &&
               sizeof(tp3_x1_cells) == 131200u, "v28 Seg-C cell ring");
_Static_assert(TP3_X1_CPAD_EPTAG > TP3_X1_CPAD_SECKEY && TP3_X1_CPAD_EPTAG < 7u && __atomic_always_lock_free(8, 0), "v28 descriptor tag: a spare pad1 word, lock-free");
/* the producer's admission predicate of one cell's local span (pure; the checker keeps its own independent expression in do_cell / do_chunk) */
static inline int tp3_s_span_ok(double a, double b)
{
    return __builtin_isfinite(a) && __builtin_isfinite(b) && __builtin_fabs(a) < TP3_S_LOCAL_BOUND && __builtin_fabs(b) < TP3_S_LOCAL_BOUND && b > a;
}
static inline void tp3_x1_sec_publish(tp3_x1_cells *c, uint64_t key, uint64_t tag)
{
    __atomic_store_n(&c->pad1[TP3_X1_CPAD_EPTAG], 0u, __ATOMIC_RELEASE);        /* invalid while the key changes */
    __atomic_store_n(&c->pad1[TP3_X1_CPAD_SECKEY], key, __ATOMIC_RELEASE);
    __atomic_store_n(&c->pad1[TP3_X1_CPAD_EPTAG], tag, __ATOMIC_RELEASE);       /* commit */
}
_Static_assert(sizeof(tp3_x1_cells) % 64u == 0u, "X1 cell ring must stay a multiple of 64 B so the next block starts on a cache line");
#endif
