/* TP3-R11 model: append-only chunk ring (architecture §A.2, §A.3). Single producer (worker),
 * single consumer (RT). 64-bit monotonic indices; release/acquire publication. */
#ifndef TP3_RING_H
#define TP3_RING_H
#include "tp3_port.h"
#include "tp3_frame.h"
#include "tp3_governor.h"
#include "tpn_geom.h"

#ifndef TP3_CHUNK_REGIONS                    /* overridable for small-scope exploration (P2.4) */
#define TP3_CHUNK_REGIONS 8
#endif
#ifndef TP3_RING_SLOTS                    /* overridable for small-scope exploration (P2.4) */
#define TP3_RING_SLOTS 512              /* 256 -> 512 (the largest qualified section k77 has 493 chunks; the K-RING refusal keeps nopen >= SLOTS) */
#endif

/* P3 payload: the path piece RT evaluates on [s0, s1) (architecture E.2). Segment metadata (id, tag, canon
 * type, enables, synced IO) never leaves RT: the chunk names its intake record by iseq only, so worker output
 * cannot alter what task and motion see. TP3_PIECE_NONE exists only for the protocol-model tests. */
enum { TP3_PIECE_NONE = 0, TP3_PIECE_LINE = 1, TP3_PIECE_ARC = 2, TP3_PIECE_BLEND = 3,
       TP3_PIECE_TAP = 4,                   /* P3.8c: rigid tap, the line down and back: s in [0, 2L), pose p(min(u, 2L - u)) */
       TP3_PIECE_REFUSED = 5 };             /* C7: the planner could not plan move iseq: never adopted, RT faults on it */
#define TP3_PIECE_MIDS 32                 /* moves that may end inside one piece (coalesced collinear lines) */
#define TP3_BDEG_QUINTIC 5               /* the blend h5 (bdeg = 5 or 7 on a BLEND, 0 elsewhere; h5 carries literal +0.0 in c[6..7]) */
#define TP3_BDEG_SEPTIC 7                /* the blend h7 between two lines (v28 Build 3, [TP3]BLEND_SHAPE) */
#define TP3_BLEND_ROWS 8                 /* coefficient rows of a blend record (c[8][TPN_NAX]) */
typedef struct {
    int32_t kind;                         /* TP3_PIECE_* */
    int32_t stop_end;                     /* exact stop at s1: the next chunk is adopted only at rest on s1 */
    int32_t seg_end;                      /* the last move in the piece (iseq + nmid) ends at s1 */
    int32_t nmid;                         /* moves iseq .. iseq + nmid - 1 end inside the piece, at mid_s */
    int32_t sync;                         /* P3.8: spindle-synchronized (TC_SYNC_*): never entered in reverse */
    int32_t bdeg;                         /* (v28 Series 5): the blend's polynomial degree, byte 20 (the former padding before iseq): 5 or 7 on a BLEND, 0 on every other kind */
    uint64_t iseq;                        /* intake record at s0 */
    double mid_s[TP3_PIECE_MIDS];         /* where move iseq + k ends (absolute s, s0 < mid_s < s1, increasing) */
    double u0;                            /* parameter of the primitive at s0 (u = u0 + s - s0) */
    double feed;                          /* programmed feed on [s0, s1): soft ceiling (A.6), 0 = none */
    tpn_geom geom;                        /* LINE, ARC */
    tpn_blend blend;                      /* BLEND */
} tp3_piece;
#define TP3_SYNC_POSITION 2            /* TC_SYNC_POSITION (../tp/tc_types.h), asserted in tp3mod.c */
#define TP3_SYNC_VELOCITY 1            /* TC_SYNC_VELOCITY, the same */
/* a piece that realtime plays itself, no steps are calculated for it: its place follows the spindle (a thread, G33), or its speed does (a straight cut in feed per revolution that stands alone, tp3planner.c rev_alone). An exact stop stands on both
 * sides (tp3_must_stop) */
static inline int tp3_piece_own(const tp3_piece *p)
{
    return ((p->kind == TP3_PIECE_LINE || p->kind == TP3_PIECE_BLEND || p->kind == TP3_PIECE_TAP) && p->sync == TP3_SYNC_POSITION) || (p->kind == TP3_PIECE_LINE && p->sync == TP3_SYNC_VELOCITY);
}

typedef struct {
    uint64_t seq, epoch;
    double s0, s1;
    int nreg;
    tp3_region reg[TP3_CHUNK_REGIONS];   /* regions inside [s0, s1); reg[0].s0 == s0 */
    /* D1 (B5): a second limit set per region for speeds above band 1 (feed override above 100 % on curves):
     * same s0, V2 >= V, A2 <= A, J2 <= J, valid for every speed up to V2. All zero = no band 2 there. */
    tp3_region reg2[TP3_CHUNK_REGIONS];
    tp3_piece piece;
    /* S0 (errata s.2, B2b): the seal. The producer writes all three 0; the checker sets the configuration epoch and limit digest it
     * sealed under and its own serial, then recomputes the checksum. RT compares (cfg_id, ldig) with its own pair at adoption. */
    uint64_t cfg_id, ldig, cserial;
    uint32_t checksum;                    /* over all fields above */
} tp3_chunk;

typedef struct {                          /* S0 (errata s.2): one writer per cache line (Seg-C: producer / checker; Seg-V: checker / RT) */
    _Atomic uint64_t prod;                /* next slot the producer will fill */
    uint64_t pad1[7];
    _Atomic uint64_t cons;                /* next slot the consumer will release */
    uint64_t pad2[7];
    _Atomic uint64_t heartbeat;           /* incremented by the worker's planning loop (H22); S0: unused, the beat is in the Seg-I producer-counter block */
    uint64_t pad3[7];
    tp3_chunk slot[TP3_RING_SLOTS];
} __attribute__((aligned(64))) tp3_ring;

typedef enum {
    TP3_CHUNK_OK = 0, TP3_CHUNK_BAD_SEQ, TP3_CHUNK_BAD_EPOCH, TP3_CHUNK_GAP, TP3_CHUNK_EMPTY_RANGE,
    TP3_CHUNK_NONFINITE, TP3_CHUNK_BAD_LIMITS, TP3_CHUNK_BAD_REGIONS, TP3_CHUNK_CHECKSUM,
    TP3_CHUNK_BAD_GEOM,                   /* P3: payload kind, parameter range or non-finite geometry */
    TP3_CHUNK_BAD_SEGMENT,                /* P3: iseq out of order */
    TP3_CHUNK_DISCONTINUOUS,              /* P3: p(s0) differs from the previous piece's p(s1) */
    TP3_CHUNK_OVER_LIMITS,                /* C4: a region's limits let an axis exceed the limits its move was queued with */
    TP3_CHUNK_KINK,                       /* C4: the path direction jumps at a join published without a stop */
    TP3_CHUNK_REFUSED,                    /* C7: the planner refused a move (limits out of range, zero length, unsupported) */
    TP3_CHUNK_SEAL                        /* S0: the seal (cfg_id, ldig) differs from RT's own configuration epoch and limit digest */
} tp3_chunk_reason;

/* C4 (E6-04, E6-05): RT's own check of what the worker publishes. Rounding allowances, frozen after the replay of
 * every published chunk of the E5 and 3D_Chips runs (PREREG-S14 P0-C4: at least 100 times the largest seen) */
#define TP3_CERT_TOL 1e-9                 /* relative: the RT and planner builds round the same formulas differently */
#define TP3_KINK_EPS 1e-9                 /* |P'| difference per axis at a join without a stop, plus a blend's own rounding */
#define TP3_GEOM_EPS 1e-9                 /* a line's or arc's formula at its end against its end pose, plus 1e-12 |p| */
#define TP3_ARC_ANGLE_EPS 6e-8            /* rad: an arc's angle is acos(dot) (pmCircleInit), off by up to about
                                           * sqrt(2 dot rounding) near 0 and 180 degrees; its end moves by R times that */

/* C4: the per axis limits a move is planned with, from the limits in force when it was queued: an axis limit <= 0
 * means no limit (TPN_BIG); the jerk is the axis jerk under the S-curve planner (planner_type 1) where that is below
 * acc / (2 T), else acc / (2 T). The planner and RT both use this rule, each with its own inputs. */
void tp3_axis_limits(const double *vel, const double *acc, const double *jerk, int planner_type, double T,
        tpn_axlim *ax);
typedef struct { double worst; int region, axis, what, band; } tp3_cert_info;   /* largest lhs / rhs seen */
/* C4: every region of c (both bands) keeps every axis within ax on the piece's own derivative bounds,
 *   V G <= vel,   A G + V^2 G1 <= acc,   J G + 3 V A G1 + V^3 G2 <= jerk   (each x (1 + tol)),
 * a line or tap with the bounds of its line, an arc with those of the whole arc, a blend region with those of each
 * of the blend's parts it covers. OK or TP3_CHUNK_OVER_LIMITS; info (if not 0) gets the largest ratio. */
tp3_chunk_reason tp3_chunk_certify(const tp3_chunk *c, const tpn_axlim *ax, double tol, tp3_cert_info *info);
/* the derivative bounds of the parts of a blend, as far as they are there (have) */
typedef struct { tpn_vec G[TPN_NSUB], G1[TPN_NSUB], G2[TPN_NSUB]; int have[TPN_NSUB]; } tp3_cert_parts;
void tp3_blend_part(const tp3_piece *q, int k, tp3_cert_parts *pt);     /* those of part k */
tp3_chunk_reason tp3_blend_certify(const tp3_chunk *c, const tpn_axlim *ax, double tol, tp3_cert_parts *pt);     /* tp3_chunk_certify of a blend with the bounds in *pt; missing ones are computed */
/* C4: direction (dP/ds) of piece q at s, the piece starting at s0; for a blend end also the rounding its
 * coefficients carry into it, per axis (0 elsewhere) */
void tp3_piece_tangent(const tp3_piece *q, double s0, double s, tpn_vec *d1, tpn_vec *err);

uint32_t tp3_chunk_checksum(const tp3_chunk *c);
/* validate against the consumer's expectations (previous seq, epoch, previous s1) */
/* v28: section-local s (tp3_next_s0, tp3_frame.h). A chunk whose piece.stop_end != 0 closes a section; the next chunk of the epoch starts at +0.0 bit for bit */
/* a chunk in the numbers of a later frame (tp3_frame.h): every position it carries goes down by off */
static inline void tp3_chunk_lower(tp3_chunk *c, double off)
{
    int i;
    c->s0 -= off;
    c->s1 -= off;
    for (i = 0; i < c->nreg && i < TP3_CHUNK_REGIONS; i++) {
        c->reg[i].s0 -= off;
        c->reg2[i].s0 -= off;
    }
    for (i = 0; i < c->piece.nmid && i < TP3_PIECE_MIDS; i++) c->piece.mid_s[i] -= off;
}
/* prev_s1: the s0 the chunk must have, BIT FOR BIT (-0.0 is not +0.0). Callers pass tp3_next_s0(previous stop_end, previous s1) */
tp3_chunk_reason tp3_chunk_validate(const tp3_chunk *c, uint64_t exp_seq, uint64_t epoch, double prev_s1);
tp3_chunk_reason tp3_chunk_words(const tp3_chunk *c, uint64_t exp_seq, uint64_t epoch, double prev_s1);     /* the same without the checksum */
/* P3: payload checks that need no history (kind, finiteness, parameter range); require = reject NONE */
tp3_chunk_reason tp3_piece_validate(const tp3_chunk *c, int require);
/* producer side: returns a writable slot or NULL if full; publish makes it visible */
tp3_chunk *tp3_ring_claim(tp3_ring *r);
void tp3_ring_publish(tp3_ring *r);
/* consumer side: number of published, unconsumed chunks; peek i-th; release n */
uint64_t tp3_ring_available(tp3_ring *r, uint64_t consumer_next);
const tp3_chunk *tp3_ring_peek(tp3_ring *r, uint64_t index);
void tp3_ring_release_to(tp3_ring *r, uint64_t index);
/* liveness: the worker's planning loop bumps it each iteration; RT reads it each tick */
void tp3_ring_heartbeat(tp3_ring *r);
uint64_t tp3_ring_heartbeat_read(tp3_ring *r);
#endif
