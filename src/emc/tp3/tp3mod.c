/********************************************************************
* Description: tp3mod.c
*   TP3 trajectory planner module, selected with [TRAJ]TPMOD = tp3mod
*   and run with its planner process (loadusr -W tp3planner).
*
*   It provides the 30 symbols motmod resolves from a planner module
*   (the 29 tp* functions of tp.h and tcqFull) and keeps the stock
*   TP_STRUCT layout, so motmod is unchanged (the notes of the project, P3).
*
*   The work is split (architecture A.1): tpAdd* only copies the move
*   into the INTAKE ring; tp3planner turns moves into immutable path
*   pieces with their limits (CHUNK ring); every trajectory cycle the
*   executor adopts pieces, the governor advances the path parameter s
*   so that a verified stop inside the published pieces always exists,
*   and the pose is evaluated at s. Segment metadata (id, tag, enables,
*   synced IO) stays here and is never trusted from the planner.
*
*   Lines, arcs and helices with G2 blends inside G64 P (exact stops are
*   landed exactly), identity kinematics; operator inputs (P3.7): feed
*   and rapid override, adaptive feed and feed hold / inhibit through the
*   net feed scale, pause / resume / step, abort, and reverse run over the
*   retained path (stopping on every junction published as a stop).
*   Spindle-synchronized motion (P3.8): G95 feed per revolution follows
*   the measured spindle speed; G33 threads start on the index and the
*   executor's position law follows the spindle (architecture §F.3).
*   G33.1 rigid taps run as one piece down and back: RT's tap mode
*   follows the spindle both ways and places the tap on its start again
*   (P3.8c, tp3_tap.c). Locking indexers are refused with a message.
*
* License: GPL Version 2
********************************************************************/

#define TP3_WHO own_
#include "tp3_names.h"
#include <rtapi.h>
#include <rtapi_app.h>
#include <rtapi_string.h>
#include <rtapi_math.h>
#include <hal.h>
#include <posemath.h>
#include <emcpose.h>
#include <motion_types.h>
#include "../motion/motion.h"
#include "../tp/tp.h"
#include "tp3_cold.h"
#include "tp3_period.h"
#include "tp3_exec.h"
#include "tp3_ovr.h"                     /* the exact downward cap of feed x override */
#include "tp3_shm.h"
#include "tp3_segv.h"                    /* S0: Seg-V, the sealed segment (RT and the checker only) */
#include "tp3_tap.h"

MODULE_LICENSE("GPL");
static int budget = 500;                /* P3.10 (H25): governor search work units per tick; 0 = built-in value */
RTAPI_MP_INT(budget, "work units per tick for the governor search (default 500; 0 = built-in value)");
static int budget_cold = 250;             /* T10: search budget for a cold tick (its code and data are cache-cold
                                         * then: up to ~1.5x the cost per unit; tp3_cold.h says which); 0 = off */
RTAPI_MP_INT(budget_cold, "work units for a cold tick: the first, or after cold_after light ticks or periods without a call (default 250; 0 = off: always budget)");
static int cold_after = 100;            /* light ticks (fewer units than budget_cold) that make the next tick cold */
RTAPI_MP_INT(cold_after, "light ticks before a tick counts as cold");
static tp3_cold cold;

/* X1 (X0-SPEC.r2, TEST tree): the shadow check of step and stop entries. Off by default: with x1_enable = 0 nothing below runs, no pin exists
 * and the module behaves as before (W-10). */
static int x1_enable = 1;
RTAPI_MP_INT(x1_enable, "X1 shadow check of step and stop entries: 1 = on (default), 0 = off (tests)");
static int x1_rate = TP3_X1_RATE_DEFAULT;
RTAPI_MP_INT(x1_rate, "X1 work budget: charged operations per ms (default 20000; 6000 and 12000 are the swept values)");
static int x1_rewalk = 1;               /* 1 = the stored STOP is walked against the cell J / A / V limits in full (default, the Base v15 checks); 0 = those per-piece compares are skipped */
RTAPI_MP_INT(x1_rewalk, "X1 stored-stop cell limit re-walk: 1 = on (default), 0 = off (skips only the STOP per-piece cell J / A / V compares); any other value is refused at load");
static tp3_x1 x1;
static int x1_bump_last;
typedef struct { hal_sint_t checked, legal, refused, r_cap, r_torn, r_format, r_epoch, r_gap, r_state, r_gate, r_orphan, r_abandon, r_chains,
                 log_drop, win_edge, win_max, completed_max, cell_refused, hb_stale;
                 hal_uint_t stall_units, stall_cover, stall_commit, stall_empty, n1n2_hw, units_max;
                 hal_sint_t lead_min;
                 hal_bool_t bump;               /* test hook: a rising edge starts a new epoch (the publisher requests it after every entry completed) */
               } x1_pins_t;
static x1_pins_t *x1p;

/* X2 (X2-SPEC.r3, TEST tree): the player of the checked stream in shadow. Off by default; 1 needs x1_enable = 1 (the module load refuses
 * otherwise). With x2_enable = 0 nothing of tp3_x2.c runs, the queue slot pq[0] is X1's working buffer and the added cost is one compare. The
 * module parameters are plain ints set by RTAPI_MP_INT (X2 adds no HAL parameter). The player state is x2s (never named x2: tp3_x1.c has locals of
 * that name); every HAL pin of X2 keeps its storage in the hal_malloc'd struct x2_pins_t, the module holds only the pointer x2pins. */
static int x2_enable = 1;
RTAPI_MP_INT(x2_enable, "X2 shadow player of the checked stream: 1 = on (default; needs x1_enable = 1), 0 = off (tests)");
static int x2_lead = (int)TP3_X2_LEAD_DEFAULT;
RTAPI_MP_INT(x2_lead, "X2 start lead: steps queued behind the HEAD that start the play (default 8, range 1 .. 9 = H_cap in S0)");
static tp3_x2 x2s;
typedef struct { hal_sint_t started, ended, samples, hold_ticks, late_events, late_resumes, stale, skipped, commits, refused, r_steplen, pq_max,
                 anchor_bad, ended_hold_ticks;      /* ended_hold_ticks: the ticks X2 spent in ENDED (TP3_X2_C_ENDED_HOLD_TICKS), read-only like the others */
               } x2_pins_t;
static x2_pins_t *x2pins;

/* X3 (TEST tree): the stored-stop follower. Off by default; 1 needs x1_enable = 1 and x2_enable = 1 (the load refuses otherwise). x3_drive (X3Ki,
 * ): 0 = shadow (the module is X3Kh's plus ), 1 = the drive point: X3 hands the executor its one drive output every tick (x3_drive_glue); 1 needs x3_enable = 1,
 * every other value is refused at load. x3_test = 1 creates the IN hook pins: seven in Ki-T (x3-trig, x3-gen-bump, x3-corrupt, x3-cover-shrink, x3-start-shrink, x3-nohold, x3-overwrite (C10 / )), the first three in Ki-A (A9). With x3_enable = 0 nothing of tp3_x3.c runs, no pin exists and the module is X2's (W3-14).
 * The state is x3s (never named x3); every HAL pin of X3 keeps its storage in the hal_malloc'd struct x3_pins_t, the module holds only the pointer x3pp. */
static int x3_enable = 1;
RTAPI_MP_INT(x3_enable, "X3 stored-stop follower: 1 = on (default; needs x1_enable = 1 and x2_enable = 1), 0 = off (tests)");
static int x3_drive = 1;
RTAPI_MP_INT(x3_drive, "X3 drive point: 1 = X3 drives the executor from the published stream (default; needs x3_enable = 1), 0 = shadow (tests); every other value is refused at load");
static int x3_test = 0;
RTAPI_MP_INT(x3_test, "X3 test hook pins x3-trig, x3-gen-bump, x3-corrupt: 1 = created, 0 = none (default)");
static int x3_pretick = 1;              /* S0 (2a fix 6): the same-cycle fault predicate before the X3 tick; 0 = off, only for the TRIG control (2b s.4 TRIG) */
RTAPI_MP_INT(x3_pretick, "S0 same-cycle executor-fault predicate before the X3 tick (x3_drive = 1): 1 = on (default), 0 = off (the TRIG control only)");
/* HAL pins. Without diag only those a user needs are made and written (and joint-rows, joint-type, joint.N.*, which the planner reads):
 *   cycle-ns exec-ns cycle-longest-ns cycles-over-limit cycle-limit-ns cycle-limit-stops   realtime
 *   state          0 idle, 1 running, 2 holding, 3 waiting for the planner, 4 stopping, 5 fault, 6 standing although the path ahead is known
 *   waiting-planner late-stops aborts faults fault-why sync-err
 * diag=1 adds every diagnostic pin (test benches); nothing in realtime reads one back */
static int diag;
RTAPI_MP_INT(diag, "1 = every diagnostic pin, 0 = only the pins a user needs (default)");
static tp3_x3 x3s;
_Static_assert(TP3_X3_ST_PLAY == TP3_X1_X3_PLAY, "the X1 intake diagnostics read X3's PLAY state");
/* the motion flag sits INSIDE the head / tail split-read markers of emcmot_status_t and in the padding behind enables_queued (no offset moves) */
_Static_assert(__builtin_offsetof(emcmot_status_t, feed_hold_flags) == __builtin_offsetof(emcmot_status_t, enables_queued) + 1u, "feed_hold_flags must follow enables_queued");
_Static_assert(__builtin_offsetof(emcmot_status_t, feed_hold_flags) > __builtin_offsetof(emcmot_status_t, head) &&
               __builtin_offsetof(emcmot_status_t, feed_hold_flags) < __builtin_offsetof(emcmot_status_t, tail), "feed_hold_flags must lie between head and tail");
_Static_assert(__builtin_offsetof(emcmot_status_t, feed_hold_flags) < __builtin_offsetof(emcmot_status_t, motion_state), "feed_hold_flags must lie in the padding before motion_state");
typedef struct { hal_sint_t state, follow_starts, follows_hold, follows_abort, follows_late, follows_end, follows_refuse, follows_fault, trig_ov0, trig_dup,
                 snaps, rest_entries, abort_discards, abort_moving, faults_raised, stopsum_bad, nostop, refuse_stopping, resumes, start_blocked, adv_max,
                 discards_skipped_busy;         /* X3Kh (V-038 F1): abort discards not run because the executor was busy; a module counter, not one of the 49 of block 3 */
                 hal_sint_t trig, corrupt;      /* IN hooks (x3_test = 1): x3-trig bit mask, x3-corrupt k | bit << 16 */
                 hal_bool_t gen_bump;           /* IN hook (x3_test = 1): x3-gen-bump, the rising edge is the gen bump of R2 */
                 /* X3Ki: the instrument pins, all OUT (ruling 4 of the notes): the join key of the play log, the heartbeat, three trigger counters, the live ticks, X3 idle */
                 hal_sint_t tick, hb, trig_hold, trig_pause, trig_abort, live_ticks;
                 hal_bool_t idle;
                 hal_sint_t sp_ok, sp_bad, sp_stale, sp_miss, sp_hcap, sp_room;   /* S0 (B7, B6, B5): the split counters, OUT (the same values as Seg-S) */
#ifdef TP3_S4G_X2
                 hal_sint_t ovr_start_blocked, ovr_start_reason, stop_age_max;   /* all OUT: (x3-ovr-start-blocked, x3-ovr-start-reason), stop-age high water (x3-stop-age-max = sp.ag_amax, Seg-S TP3_AG_AMAX) */
#endif
                 hal_sint_t jr_seen, jr_unk;    /* x3-judge-refusals, x3-judge-unknown, OUT: refusal words acted on (all kinds) / of them with an unknown kind; never reset */
                 /* C15 / K4 (START gate), all OUT, written once per servo cycle: x3-xv-max (max(X - V) this epoch, wanted <= 1e-9), x3-span-v (V), x3-teq-equal (regions compared equal this epoch, low 31 bits),
                  * ex-brake-to-v / ex-go-refused / ex-go-budget-out (tp3_exec's three counters), tap-span-waits / thread-span-waits (C11 / C12 ticks), x3-follow-cont (cnt[49]) and x3-cnt-56 .. x3-cnt-87, x3-fallback-edges
                  * (the extension counters of X3, one pin per id). The "u32" pins are hal_s32_t masked to 31 bits, as x3-tick and every other counter pin of this module */
                 hal_real_t xv_max, span_v;
                 hal_sint_t teq_equal, brake_to_v, go_refused, go_budget_out, tap_span_waits, thread_span_waits, follow_cont, fb_edges, span_waits;   /* span_waits: E */   /* fb_edges: */
                 hal_sint_t cnt_x[TP3_X3_NCNT_X];
               } x3_pins_t;
static x3_pins_t *x3pp;
/* X3Ki: the module statics of the drive stage. All of them stay 0 for ever with x3_drive = 0 (the glue and every writer are behind `if (x3_drive)`). */
static int drv_fault_level;             /* the drive FAULT level, handed to X3 as in3.fault; cleared by publish_epoch */
static int drv_fault_reported;          /* the one ERR line of a drive request; reset by publish_epoch */
static int x3_drv_kind;                 /* the kind of the last drive output (TP3_X3_DK_*) */
static int ex_rest_pre;                 /* the executor's rest before its tick (the rest of its abort rule); the one store is in tpRunCycle, before tp3_exec_tick */
static uint32_t x3_bump_ignored;        /* x1-epoch-bump edges ignored with x3_drive = 1 (no pin, no print in the servo thread) */
static tp3_x3_exv x3_exv;               /* the view X3 reads, in MODULE STATIC storage (N-11 a): the pointer q->exv survives the call */
/* C11 / C12 / C15 (START gate), x3_drive = 1 only (0 for ever otherwise): the ticks the tap and the thread waited for the compared span V (counters, cumulative, no epoch reset), and the per-epoch
 * maximum of X - V (xv_max, reset to 0 by publish_epoch, written after the executor tick; DBL_MAX stands for a NaN, "counts as +inf") */
static uint32_t tap_span_waits, thread_span_waits;
static uint32_t x3_fb_edges;            /* (START gate), x3_drive = 1 only: edges into the drive kind FALLBACK (cumulative, no epoch reset), pin x3-fallback-edges */
static double xv_max;
static uint64_t sec_w_published;        /* v28: the last even word RT stored in Seg-I rt_sec_w */
static double xv_prev_s;                /* B: the previous tick's ex.x.s for the monitor's "advanced" test; xv_prev_ok = it is set (0 at module start and at every epoch start) */
static int xv_prev_ok;

#define TP3_SYNC_OVERRUN_MARGIN 1.002    /* tp_types.h has stock's 1.02; a pinned thread loses at most this share silently */

#define TP3_QMARGIN 20                  /* tcqFull reports full this many records early */

static int tp3mod_id = -1;
/* S0 (2a fix 1, 2b B2 / B3, errata s.2): four segments, four rtapi_shmem keys, all created and mapped here. Seg-C is held only as memory to create, zero and
 * label: no object of tp3mod has an accessor of its content (RT reads nothing from Seg-C; errata E4's source proof). */
static int seg_id[5] = { -1, -1, -1, -1, -1 };  /* by TP3_SEG_* */
static tp3_seg_i *segi;
static void *segc_mem;
static tp3_seg_v *segv;
static tp3_seg_s *segs;
static tp3_seg_s_rt *segsrt;
static uint64_t lim_L;                  /* S0 (2a fix 11): the digest of the limit block of configuration epoch cfg_epoch, RT's own (cfg_id, L) pair */
static tp3_exec ex;

static void seg_delete_all(void)
{
    int k;
    for (k = TP3_SEG_I; k <= TP3_SEG_S; k++) {
        if (seg_id[k] >= 0) {
            rtapi_shmem_delete(seg_id[k], tp3mod_id);
            seg_id[k] = -1;
        }
    }
}

/* one segment: created, mapped, zeroed (a stale segment from an earlier run is never trusted), its header filled but for magic (stored last, at the end of the load) */
static void *seg_new(int which, int key, unsigned long size)
{
    void *base = 0;
    seg_id[which] = rtapi_shmem_new(key, tp3mod_id, size);
    if (seg_id[which] < 0 || rtapi_shmem_getptr(seg_id[which], &base) < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: cannot create or map shared-memory segment %d (key 0x%08x, %lu B)\n", which, key, size);
        return 0;
    }
    memset(base, 0, size);
    ((tp3_seg_hdr *)base)->version = TP3_SHM_VERSION;
    ((tp3_seg_hdr *)base)->size = (uint32_t)size;
    ((tp3_seg_hdr *)base)->which = (uint32_t)which;
    ((tp3_seg_hdr *)base)->checked_writer = x1_enable && x2_enable && x3_enable && x3_drive;
    return base;
}

/* motion's callbacks and data, handed over at motmod load */
static void (*dio_write)(int, char);
static void (*aio_write)(int, double);
static double (*axis_vel)(int);
static double (*axis_acc)(int);
static double (*axis_jerk)(int);
static emcmot_status_t *mot_status;
static emcmot_config_t *mot_config;

/* S4: TP3 plans with the axis limits. Before any coordinated move realtime
 * looks, on the kinematics in force, whether they are the joints' limits too: the declared type (the switchkins type's
 * flags, else kinType); the actual map (two probe poses through inverse and forward: every joint equals exactly one
 * world coordinate, and the round trip is exact); and that no axis limit it plans with is above the limit of a joint
 * on that axis. Where one of the three does not hold  it says so on the pin joint-rows (how many joints), with the
 * kinematics type and the limits of the joints on pins beside it, and the planner process lowers the limits of every
 * piece to what the joints allow (tp3_kins.c), or refuses the move when it cannot. A kinematics change while moving
 * stops with the verified stop law, as an abort (tpRunCycle). The functions come from motion (tpMotKinematics). */
enum { KINS_UNCHECKED = -1, KINS_OK = 0, KINS_NO_API, KINS_INVERSE, KINS_MAP, KINS_FORWARD };
static int (*kins_inv)(const EmcPose *, double *, const unsigned long *, unsigned long *);
static int (*kins_fwd)(const double *, EmcPose *, const unsigned long *, unsigned long *);
static double (*joint_vel)(int), (*joint_acc)(int), (*joint_jerk)(int);
static int kins_state = KINS_UNCHECKED, kins_type = -2, kins_joint = -1, kins_axis = -1, kins_stopping;
static int kins_map[EMCMOT_MAX_JOINTS], kins_n;   /* joint -> world coordinate, from the last passed probe */
static int kins_rows;                              /* so many joints the planner has to look at, because they are not simply the axes; 0 = none */
static double row_lim[3][EMCMOT_MAX_JOINTS];       /* with these limits: speed, acceleration, jerk (0 = none given) */
#define KINS_SHOWN 9                               /* LinuxCNC's library looks at nine joints at most: so many have pins */
static double eff_v[TPN_NAX], eff_a[TPN_NAX], eff_j[TPN_NAX];   /* effective limits (section 3, below) */
static struct {                         /* what the axes were told last (out_watch) */
    tpn_vec p[3];                       /* the positions of the last three cycles; h = the newest one */
    unsigned h, n;                      /* n = how many of them follow each other without a jump */
    unsigned m;                         /* so many cycles still have a position of the stream in their four */
    long period;
    int cfg, type;                      /* b belongs to this set of limits, this planner type and this period */
    double b[3][TPN_NAX];               /* the largest first, second and third difference of the positions */
} out_w;

void tpMotKinematics(int (*pinverse)(const EmcPose *, double *, const unsigned long *, unsigned long *),
        int (*pforward)(const double *, EmcPose *, const unsigned long *, unsigned long *),
        double (*pjoint_vel_limit)(int), double (*pjoint_acc_limit)(int), double (*pjoint_jerk_limit)(int),
        double (*paxis_jerk_limit)(int))
{
    axis_jerk = paxis_jerk_limit;
    kins_inv = pinverse;
    kins_fwd = pforward;
    joint_vel = pjoint_vel_limit;
    joint_acc = pjoint_acc_limit;
    joint_jerk = pjoint_jerk_limit;
    kins_state = KINS_UNCHECKED;
}

static const char *kins_text(int r)
{
    switch (r) {
    case KINS_NO_API: return "LinuxCNC did not hand over the kinematics, or the limits of joints and axes";
    case KINS_INVERSE: return "the kinematics have no joint positions for a test position";
    case KINS_MAP: return "the kinematics do not lead back to a test position, or the number of joints is wrong";
    case KINS_FORWARD: return "the kinematics have no position for test joints";
    default: return "unknown";
    }
}

/* the joints are not simply the axes; the planner looks at them along every move, with the limits they have now */
static int kins_look(int n)
{
    int i;
    for (i = 0; i < n; i++) {
        row_lim[0][i] = joint_vel(i);
        row_lim[1][i] = joint_acc(i);
        row_lim[2][i] = joint_jerk(i);
    }
    kins_rows = n;
    return KINS_OK;
}

static int jerk_step(double now, double was);           /* below: 0 is none, and that is higher than any */

static int kins_check(void)
{
    static const double pose[2][TPN_NAX] = { { 1.5, 2.5, 3.5, 4.5, 5.5, 6.5, 7.5, 8.5, 9.5 },
                                             { -1037.25, 2051.5, -333.75, 271.125, -91.5, 187.25, -12.5, 640.625, -77.0 } };     /* all different, exact in binary */
    double j[EMCMOT_MAX_JOINTS], back[TPN_NAX];
    int map[EMCMOT_MAX_JOINTS] = { 0 };
    unsigned long ifl = 0, ffl = 0;
    int i, k, n, t, flags, r, uses;
    EmcPose w, b;
    kins_joint = kins_axis = -1;
    kins_n = 0;
    kins_rows = 0;
    if (!mot_status || !mot_config || !kins_inv || !kins_fwd || !joint_vel || !joint_acc || !joint_jerk || !axis_vel
        || !axis_acc || !axis_jerk) {
        return KINS_NO_API;
    }
    uses = mot_status->planner_type == 1;       /* as in cfg_compare */
    t = mot_status->switchkins_type;
    flags = t >= 0 && t < SWITCHKINS_MAX_TYPES ? mot_status->switchkins_flags[t] : -1;
    n = mot_config->numJoints - mot_config->numExtraJoints;
    if (n < 1 || n > EMCMOT_MAX_JOINTS) {
        return KINS_MAP;
    }
    /* BOTH is what trivkins says for a gantry (two joints on one axis); the two poses below are the judge */
    if (flags >= 0 ? !(flags & KINSTYPE_IDENTITY) : mot_config->kinType != KINEMATICS_IDENTITY && mot_config->kinType != KINEMATICS_BOTH) {
        return kins_look(n);            /* a trunnion, a head */
    }
    for (r = 0; r < 2; r++) {
        const double *const probe = pose[r];
        w.tran.x = probe[0]; w.tran.y = probe[1]; w.tran.z = probe[2];
        w.a = probe[3]; w.b = probe[4]; w.c = probe[5]; w.u = probe[6]; w.v = probe[7]; w.w = probe[8];
        if (kins_inv(&w, j, &ifl, &ffl) != 0) {
            return flags < 0 && mot_config->kinType == KINEMATICS_BOTH ? kins_look(n) : KINS_INVERSE;       /* a robot that does not reach the pose is no trivkins */
        }
        for (i = 0; i < n; i++) {
            for (k = 0; k < TPN_NAX && j[i] != probe[k]; k++) {
            }
            if (k == TPN_NAX || (r && k != map[i])) {
                kins_joint = i;
                return kins_look(n);    /* CoreXY: a joint carries two axes; a robot */
            }
            map[i] = k;
        }
        if (kins_fwd(j, &b, &ffl, &ifl) != 0) {
            return KINS_FORWARD;
        }
        back[0] = b.tran.x; back[1] = b.tran.y; back[2] = b.tran.z;
        back[3] = b.a; back[4] = b.b; back[5] = b.c; back[6] = b.u; back[7] = b.v; back[8] = b.w;
        for (i = 0; i < n; i++) {
            if (back[map[i]] != probe[map[i]]) {
                kins_joint = i;
                return KINS_MAP;
            }
        }
    }
    for (i = 0; i < n; i++) {
        k = map[i];
        /* a jerk limit of 0 means none configured, at a joint and at an axis: with one at the joint alone the joint is the slower one, where a jerk limit counts (planner_type 1) */
        /* the effective limits TP3 plans with (section 3; taken before this check in queue_move) */
        if (eff_v[k] > joint_vel(i) || eff_a[k] > joint_acc(i) || ((uses || eff_j[k] > 0.0) && jerk_step(joint_jerk(i), eff_j[k]) < 0)) {
            kins_joint = i;
            kins_axis = k;
            return kins_look(n);        /* a joint slower than its axis */
        }
    }
    for (i = 0; i < n; i++) {
        kins_map[i] = map[i];
    }
    kins_n = n;
    return KINS_OK;
}

/* S4: limit activation. The axis and joint limits motion reports are the
 * REQUESTED ones (task changes them at any time from the ini.* HAL pins); TP3 plans every move with the EFFECTIVE set
 * of its configuration epoch, and a new epoch starts only at a rest boundary: nothing queued, at rest. A change while
 * motion is queued: an increase keeps the queued motion valid and takes effect at the next rest boundary; a decrease
 * (an axis limit, or a joint limit below the effective limit of its axis) makes the queued motion -- planned with
 * higher limits -- invalid: reported as a lost guarantee, and the motion stops on the verified stop law with the
 * previous limits (the only verified stop; the abort path), never by an instantaneous stop and never with a claim
 * that the new limits are met. It also covers a derating that lowers the reported limits; a braking loss that does
 * not show in the limits cannot be seen here. Pins tp3mod.cfg-epoch and tp3mod.cfg-pending (0 none, 1 increase
 * waiting for rest, 2 decrease: stopping). */
static int eff_valid, cfg_pending, cfg_reported;
static int cfg_path;                    /* the set of limits (cfg_epoch) of the last move that was taken */
static int told;                        /* a fault has gone to motion, the program is over (tp3_program_over) */
static int cfg_epoch;

static double traj_secs = 0.001;        /* S0: the trajectory period of the limit block (tpSetCycleTime) */

/* S0 (2a fix 11, errata s.2): the limit block of configuration epoch cfg_epoch in Seg-I, buffer cfg_epoch & 1: seq0, the 27 effective limits and the
 * trajectory period, L = word hash over those 28 words, seq1, then lim_cur (release). ~120 operations, once per cfg_take (at rest or the first move). */
static void lim_publish(void)
{
    tp3_limblk *b = &segi->lim[(uint64_t)cfg_epoch & 1u];
    uint64_t id = (uint64_t)cfg_epoch, h = TP3_X1_FNV0, u;
    int i;
    atomic_store_explicit(&b->seq0, id, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    b->cfg_id = id;
    for (i = 0; i < TPN_NAX; i++) {
        b->lim[i] = eff_v[i];
        b->lim[TPN_NAX + i] = eff_a[i];
        b->lim[2 * TPN_NAX + i] = eff_j[i];
    }
    b->lim[3 * TPN_NAX] = traj_secs;
    for (i = 0; i < (int)TP3_LIMW; i++) {
        memcpy(&u, &b->lim[i], sizeof u);
        h = tp3_x1_hash_word(h, u);
    }
    b->L = h;
    atomic_thread_fence(memory_order_release);
    atomic_store_explicit(&b->seq1, id, memory_order_relaxed);
    atomic_store_explicit(&segi->lim_cur, id, memory_order_release);
    lim_L = h;
    ex.seal_check = 1;                          /* S0: the executor adopts only chunks sealed under this pair */
    ex.seal_cfg = id;
    ex.seal_L = h;
    if (x3_enable) {
        tp3_x3_split_cfg(&x3s, id, h);          /* RT's own (cfg_id, L), compared with every stamp (B7) */
    }
}

static void invalidate_refusal(void);

static double eff_path_j;               /* section 3: the jerk limit of the whole path, [TRAJ]MAX_LINEAR_JERK; 0 = not given (LinuxCNC says 1e9 then) */

static double path_jerk(void)
{
    return mot_status && mot_status->jerk > 0.0 && mot_status->jerk < 1e9 ? mot_status->jerk : 0.0;
}

/* the lower one of two jerk limits; 0 = none */
static double lower_jerk(double a, double b)
{
    return b > 0.0 && (b < a || !(a > 0.0)) ? b : a;
}

/* the jerk limit of axis i; the one of the path is in mm or inch: X Y Z U V W */
static double jerk_of(int i)
{
    return i < 3 || i > 5 ? lower_jerk(axis_jerk(i), path_jerk()) : axis_jerk(i);
}

/* a jerk limit against the one in force: -1 lower, 1 higher; none is higher than any */
static int jerk_step(double now, double was)
{
    const double a = now > 0.0 ? now : HUGE_VAL, b = was > 0.0 ? was : HUGE_VAL;
    return a < b ? -1 : a > b;
}

static void cfg_take(void)
{
    int i;
    invalidate_refusal();
    if (x3_enable) tp3_x3_revoke(&x3s, TP3_X3_RV_CFG);   /* v14 R4: the grant is revoked BEFORE the effective limits, cfg_epoch or lim_cur change */
    for (i = 0; i < TPN_NAX; i++) {
        eff_v[i] = axis_vel(i);
        eff_a[i] = axis_acc(i);
        eff_j[i] = jerk_of(i);
    }
    eff_path_j = path_jerk();
    eff_valid = 1;
    cfg_epoch++;
    cfg_pending = 0;
    cfg_reported = 0;
    kins_state = KINS_UNCHECKED;           /* the joint limits are checked against the new set */
    lim_publish();
}

static int cfg_compare(void)           /* 0 unchanged, 1 increase only, 2 some decrease */
{
    const int uses = mot_status && mot_status->planner_type == 1;       /* without PLANNER_TYPE 1 no jerk limit counts (tp3_axis_limits) */
    int i, r = uses ? jerk_step(path_jerk(), eff_path_j) : 0;
    if (r < 0) {
        return 2;
    }
    for (i = 0; i < TPN_NAX; i++) {
        const double v = axis_vel(i), a = axis_acc(i);
        const int j = uses ? jerk_step(jerk_of(i), eff_j[i]) : 0;
        if (v < eff_v[i] || a < eff_a[i] || j < 0) {
            return 2;
        }
        if (v > eff_v[i] || a > eff_a[i] || j > 0) {
            r = 1;
        }
    }
    if (kins_state == KINS_OK && joint_vel && joint_acc && joint_jerk) {
        for (i = 0; i < kins_n; i++) {
            int k = kins_map[i];
            if (eff_v[k] > joint_vel(i) || eff_a[k] > joint_acc(i) || (uses && jerk_step(joint_jerk(i), eff_j[k]) < 0)) {
                return 2;
            }
        }
        for (i = 0; i < kins_rows; i++) {       /* the joints the planner looks at, against the limits it was given */
            const double v = joint_vel(i), a = joint_acc(i), j = joint_jerk(i);
            if (v < row_lim[0][i] || a < row_lim[1][i] || (j > 0.0 && !(row_lim[2][i] > 0.0 && j >= row_lim[2][i]))) {
                return 2;
            }
            if (v > row_lim[0][i] || a > row_lim[1][i] || j != row_lim[2][i]) {
                r = 1;
            }
        }
    }
    return r;
}

/* what motion and task know about each queued move; indexed by iseq */
typedef struct {
    int id;
    struct state_tag_t tag;
    int canon_type;
    unsigned char enables;
    unsigned char grp;                  /* what its feed counts (feed_group) */
    char atspeed;
    double vel;                         /* programmed feed */
    double fprog;                       /* its own F of the program (program_feed). The tag can be that of the move behind the corner (again_stand) */
    double vplan;                       /* the same along the way of the planner, over all axes: is it too slow to be planned? (feed0_rt_hold) */
    EmcPose end;
    syncdio_t syncdio;                  /* synced IO to apply when the move starts */
    int sync;                           /* P3.8: TC_SYNC_* */
    int spindle;                        /* the spindle it follows */
    double upr;                         /* path units per revolution */
    double angle;                       /* a thread: its start angle behind the index, in turns */
    double per;                         /* a move in feed per revolution, played as a feed move: 1 / the spindle speed it is planned with (s/rev); 0 = any other move */
    int kind;                           /* TP3_IN_*: a rigid tap runs in the tap mode */
    double tap_scale;                   /* rigid tap: spindle speed ratio out of the hole */
    double vmax;                        /* a move of a thread or a tap: the top speed it allows */
    tpn_axlim ax;                       /* C4: the axis limits it is planned with, from RT's values at the add */
} tp3_seg;
static tp3_seg seg[TP3_INTAKE_SLOTS];
static uint64_t iseq_next;              /* next intake record */
static uint64_t iseq_done;              /* every record below this one has run to its end */
static uint64_t iseq_started;           /* records below this one had their synced IO applied */
static uint64_t iseq_epoch0;            /* iseq_next when the queue was last forgotten: moves queued since are this epoch's */
static double rev_ref;                  /* the spindle speed (rev/s) the moves in feed per revolution are planned with, one for all between two spindle words; 0 = the last queued move was another kind */
static double rev_ratio = -1.0;         /* measured / planned spindle speed of the running move, once per cycle; below 0 = it is not in feed per revolution */
/* what is known of the spindle of the last move in feed per revolution (rev_watch): its measured speed, one value per ms, the X beside it, and the speed it will have when the steps of now are driven */
static struct { double v[32], x[32], soon; uint64_t beat; unsigned n; int spindle, c; } spin;
static uint64_t own_rev = ~0ull;        /* the straight cut in feed per revolution that realtime plays itself (own_section): its speed follows the spindle in every cycle, it needs no forecast and no factor. A number is never used again (tp3_seg.h) */
#define REV_ROOM 2.0                    /* the factor of a move in feed per revolution goes up to REV_ROOM x the largest feed override: room for the spindle's own override (AXIS: at most that of the feed, if the INI names no other) and its swings */
#define REV_TOP 1000.0                  /* rev/s (60000 rpm), above every spindle: the reference where the speed is not known (no S word; G96 without D and without a limit in the INI) */
static uint64_t epoch_published = ~0ull;
/* RT's local copy of the monotonic frame sequence word (Seg-I reserved_od287[TP3_SEGI_FRAMESEQ]); even whenever no frame store is in progress. frame_open / frame_close bracket EVERY store of the RT -> planner frame
 * (rt_epoch, rt_sec_w section, rt_s_bits, rt_v_bits): one relaxed store + one release fence to open, one release store to close; no loop, no lock, no syscall, no read-modify-write */
static uint64_t frame_seq;
static inline void frame_open(void)
{
    frame_seq += 1u;                    /* odd */
    __atomic_store_n(&segi->reserved_od287[TP3_SEGI_FRAMESEQ], frame_seq, __ATOMIC_RELAXED);
    atomic_thread_fence(memory_order_release);
}
static inline void frame_close(void)
{
    frame_seq += 1u;                    /* even, the next value: never a value the planner has seen before */
    __atomic_store_n(&segi->reserved_od287[TP3_SEGI_FRAMESEQ], frame_seq, __ATOMIC_RELEASE);
}
static uint64_t rev_floor_iseq;         /* oldest record a reverse run may enter (latched at its start) */
static int reverse_active;              /* tp->reverse_run, for tcqFull (which gets only the queue) */
static int pos_synced;                  /* P3.8: the index was seen, the position law runs (motion's spindleSync) */
static double overrun_revs, overrun_way;   /* the count of the cycle before; the way by which the moves are too slow for the spindle */
static int pos_spindle;                 /* the spindle whose index was seen (pos_synced) */
static int overrun_spindle = -1;           /* -1: no count yet */
static uint32_t overrun_cycles;         /* P3.8: consecutive cycles a thread's spindle outruns the path */
static uint64_t overrun_iseq = ~0ull;   /* the move the last overrun report was for (one per move) */
static tp3_tap tap;                     /* P3.8c: the rigid tap under way (state IDLE otherwise) */
static tpn_geom tap_line;               /* its line, from the tap piece */
static int tap_spindle;
static double tap_scale;
static int tap_reported;

/* observability (T10): this cycle's tpRunCycle and executor tick times, and the window fill; (T13) the
 * executor's running counts of faults (of them, lost verified continuations), rejected chunks, cut ticks without
 * a continuation at hand, spindle input errors and synchronized ticks whose spindle-driven target exceeded the
 * path's speed limit; the rigid tap's state this tick (tp3_tap_state, 0 idle; DONE on the tick it hands back) and
 * the executor's position-sync phase (0 none, 1 acquiring, 2 locked) and whether this tick executed the spindle
 * law's own target (tp3_exec.h sync_follow), so a test can tell the phases apart from RT's own state; (T8) the
 * stop inputs this tick's executor saw: bit 0 pause, bit 1 abort, bit 2 the queue was discarded this tick */
typedef struct { hal_sint_t joint_rows, joint_type, cycle_ns, exec_ns, pre_ns, xblock_ns, x1_ns, commit_ns, post_ns, nlook, npieces, checks, events, fixed, cands, bridges, roots, units,
                 budget_out, hb_age, gate, faults, lost, rejects, reserve_miss, sync_input_errors, sync_overruns,
                 tap_state, sync_phase, sync_follow, stop_inputs, cfg_epoch, cfg_pending,
                 exec_state, waiting_planner, starved_ticks, last_reject, fault_why, epoch, chunk_seq,
                 stall_ticks, stalls,     /* the executor's stall counter and its rising edges */
                 sync_overflow, sync_lost; /* synced-output dispatch invariant breaks: passes that hit the per-tick record cap with records left; records skipped because their slot was reused */
                 hal_sint_t hold_flags, end_iseq, readout_seq;   /* (readout only): motion's feed_hold_flags as read here, Seg-I end_iseq (31 bits), the count of this block (31 bits) */
                 hal_uint_t s_base_hi, s_base_lo;                 /* (readout only): the raw IEEE-754 bits of Seg-I s_base, high and low word */
                 hal_real_t joint_lim[3][KINS_SHOWN];             /* speed, acceleration, jerk of the joints the planner looks at */
                 hal_sint_t cycle_limit, cycles_over, cycle_longest;      /* cycle_limit */
                 hal_bool_t cycle_stops;
                 hal_sint_t state, late_stops, aborts, again;   /* made with and without diag */
                 hal_real_t horizon, sync_err, stop_dist, travel_end,
                 stall_room,              /* room ahead (machine units) at the latest counted tick */
                 fb_hits; } tp3_pins;   /* fb_hits: tp3_work.fb_hits, the cumulative count */
/* Integer HAL_OUT readouts have one writer. Sample the source even when the value is unchanged. */
static inline void pin_set_si(hal_sint_t p, rtapi_s32 v) { if (hal_get_si32(p) != v) hal_set_si32(p, v); }
static inline void pin_set_ui(hal_uint_t p, rtapi_u32 v) { if (hal_get_ui32(p) != v) hal_set_ui32(p, v); }
static inline void pin_set_re(hal_real_t p, rtapi_real v) { if (hal_get_real(p) != v) hal_set_real(p, v); }
static inline void pin_set_bo(hal_bool_t p, rtapi_bool v) { if (hal_get_bool(p) != v) hal_set_bool(p, v); }
#define TP3_PIN_SET(p, v) _Generic((p), hal_sint_t: pin_set_si, hal_uint_t: pin_set_ui, hal_real_t: pin_set_re, hal_bool_t: pin_set_bo)((p), (v))

/* (diagnostic only): the value of a cycle-split timing pin, a ns delta clamped to [0, INT32_MAX]; no clock read, no state */
static inline rtapi_s32 diag_ns32(long long v)
{
    return v < 0 ? 0 : (v > 2147483647LL ? 2147483647 : (rtapi_s32)v);
}

static tp3_pins *pins;

/* what the planner needs to look at the joints (kins_check): how many, the kinematics type, their limits */
static int kins_pins(int id)
{
    static const char *const word[3] = { "vel", "acc", "jerk" };
    int i, j, rc = hal_pin_new_si32(id, HAL_OUT, &pins->joint_rows, 0, "tp3mod.joint-rows");
    if (rc == 0) {
        rc = hal_pin_new_si32(id, HAL_OUT, &pins->joint_type, 0, "tp3mod.joint-type");
    }
    for (j = 0; j < KINS_SHOWN; j++) {
        for (i = 0; i < 3 && rc == 0; i++) {
            rc = hal_pin_new_real(id, HAL_OUT, &pins->joint_lim[i][j], 0.0, "tp3mod.joint.%d.%s", j, word[i]);
        }
    }
    return rc;
}

static void kins_show(void)
{
    int i, j;
    for (j = 0; j < kins_rows && j < KINS_SHOWN; j++) {
        for (i = 0; i < 3; i++) {
            TP3_PIN_SET(pins->joint_lim[i][j], row_lim[i][j]);
        }
    }
    TP3_PIN_SET(pins->joint_type, kins_type > 0 ? kins_type : 0);
    TP3_PIN_SET(pins->joint_rows, kins_rows);
}
static uint32_t readout_seq;            /* (readout only): pin blocks run since load, 31 bits; read by no logic */
static uint32_t starved_ticks;           /* C6: ticks at rest waiting for the planner with moves queued */
static int pending_warned;              /* C7: the WARN when a fault becomes pending was printed (one per pending fault) */
static int stall_warned;                /* the stall ERR line was printed (latched until the stall counter is 0) */
static int pose_held;                   /* C2: a non-finite pose was found: the output stays where it was until the abort */
static int fault_reported;
static int pose_reported;                /* R-1: the hold was announced (also after a FAULT of another reason) */
static double last_a;

static tp3_seg *seg_of(uint64_t iseq)
{
    return &seg[iseq % TP3_INTAKE_SLOTS];
}

/* the pitch of record iseq when it is a move of a thread that RT still holds, else 0 */
static double pitch_of(void *ctx, uint64_t iseq)
{
    (void)ctx;
    return iseq < iseq_next && iseq_next - iseq < TP3_INTAKE_SLOTS && seg_of(iseq)->sync == TC_SYNC_POSITION ? seg_of(iseq)->upr : 0.0;
}

/* C4 (E6-04): the executor certifies every chunk against the axis limits of the move it belongs to, as RT queued
 * it; a record RT no longer holds (or never queued) has none. ax = 0: only that question */
static int cert_ax(void *ctx, uint64_t iseq, tpn_axlim *ax)
{
    (void)ctx;
    if (!(iseq < iseq_next && iseq_next - iseq < TP3_INTAKE_SLOTS)) {
        return -1;
    }
    if (ax) *ax = seg_of(iseq)->ax;
    return 0;
}

static const char *fault_text(tp3_fault_why w)
{
    switch (w) {
    case TP3_FW_CHUNK: return "a piece of the path was refused";
    case TP3_FW_HEARTBEAT: return "the planner does not answer: perhaps it has ended, or this PC is overloaded";
    case TP3_FW_NOSTATE: return "no checked motion to go on with";
    case TP3_FW_NONFINITE: return "a value on the path is not a number: the axes stop from the last good one";
    case TP3_FW_NONFINITE_POSE: return "a position is not a number: the last good one is kept";
    case TP3_FW_STREAM: return "checked motion was refused or did not come in time: the axes stop on the path";
    case TP3_FW_CYCLE: return "a realtime cycle took longer than its limit while the machine moved (pins cycle-limit-stops, cycle-limit-ns)";
    default: return "unknown";
    }
}

/* C2 (E6-02): a pose motion would receive that is not a number: it is not written (motion keeps the last finite one, its
 * own NaN check never fires and the drives stay enabled), FAULT. The output stays held while the stop runs out along s,
 * even where the pose is finite again (it would jump by the distance travelled), and the FAULT waits for the operator's
 * abort like every other one */
static void pose_fault(void)
{
    if (ex.st != TP3_FAULT) {
        if (x3_enable) tp3_x3_revoke(&x3s, TP3_X3_RV_FAULT);   /* v14: before the executor FAULT */
        ex.st = TP3_FAULT;
        ex.faults++;
    }
    ex.fault_why = TP3_FW_NONFINITE_POSE;
    pose_held = 1;
}

static const char *reject_text(tp3_chunk_reason r)
{
    switch (r) {
    case TP3_CHUNK_OVER_LIMITS: return "its limits are above the axis limits of its move";
    case TP3_CHUNK_KINK: return "a corner without a stop";
    case TP3_CHUNK_REFUSED: return "the planner refused this move (limits out of range, zero length or an unsupported kind)";
    case TP3_CHUNK_DISCONTINUOUS: return "a gap in the path";
    case TP3_CHUNK_BAD_GEOM: return "invalid geometry";
    case TP3_CHUNK_BAD_SEGMENT: return "moves out of order";
    case TP3_CHUNK_BAD_LIMITS: return "limits out of range";
    case TP3_CHUNK_CHECKSUM: return "its checksum does not fit its data";
    case TP3_CHUNK_SEAL: return "it was checked for another setup or other limits";
    default: return "invalid data";
    }
}

static int tp3_refuse(const char *what)
{
    rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: %s is not implemented yet\n", what);
    return TP_ERR_FAIL;
}

/* Servo-thread receipt. Only the synchronous negative Add -> tpAbort call
 * may arm it. IDLE is inherited from that particular completed abort. */
enum refusal_state { REF_NONE, REF_RETURNED, REF_ABORTING, REF_COMPLETED, REF_IDLE };
static struct {
    enum refusal_state state;
    TP_STRUCT *owner;
    uint64_t epoch, xe, cfg, limits, iseq, tick;
    uint64_t land_job, land_sid, land_xe, land_rs, land_x;
    tpn_vec pose;
    int kind, motion_id, command_num, receipt_eligible;
} refusal;

static void invalidate_refusal(void)
{
    if (refusal.owner && segi)
        atomic_store_explicit(&segi->refusal.target, 0, memory_order_release);
    refusal.state = REF_NONE;
}

static void publish_epoch(void)
{
    if (ex.epoch == epoch_published) {
        return;
    }
    /* the generation window opens BEFORE the flush below: while Seg-I rt_sec_w is odd, RT's generation (executor epoch, stream xe, the Seg-V rings) is in flux. The checker defers every Seg-V release while it is odd or has
     * changed (revalidation immediately before the release), the planner samples nothing in it. Closed by the even section-0 word at the end of this function, after the rt_epoch release */
    atomic_store_explicit(&segi->rt_sec_w, sec_w_published | 1u, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    int completed = refusal.state == REF_COMPLETED && refusal.epoch + 1u == ex.epoch &&
        ex.have_anchor && !memcmp(&ex.anchor, &refusal.pose, sizeof ex.anchor);
    atomic_store_explicit(&segi->refusal.target, 0, memory_order_release);
    atomic_thread_fence(memory_order_release);
    refusal.state = REF_NONE;
    if (x3_enable) {
        tp3_x3_set_epoch(&x3s, ex.epoch);       /* X3 (r2 s.4.1): gen := 0, X1 / X2 / X3 flushed, THEN x3_ctl.xe release-stored; the entries carry xe = ex.epoch << 32 | gen */
    } else if (x1_enable) {
        tp3_x1_new_epoch(&x1, ex.epoch);        /* X1: flush its rings and window BEFORE the publisher can see the new epoch (X0-SPEC.r2 s.2.4) */
    }
    if (x3_drive) {                             /* every epoch ends the drive FAULT level and re-arms its one ERR line; C15 (START gate): and restarts the epoch maximum of X - V */
        drv_fault_level = 0;
        drv_fault_reported = 0;
        xv_max = 0.0;                           /* C15: x3-xv-max is per epoch */
        xv_prev_ok = 0;                         /* B: the previous x.s is reset with the epoch maximum */
    }
    atomic_store_explicit(&segi->end_iseq, 0, memory_order_relaxed);   /* no fence in the new epoch; ordered before the rt_epoch release */
    segi->s_base = ex.prev_s1;
    /* ONE seqlock window for the epoch change: odd while (reset position, rt_epoch) change, closed by the even section-0 word. The reset position (the executor was just reset: s = v = +0.0) and the new rt_epoch are
     * both stored inside it, so a planner sample is either wholly the old (epoch, section, s, v) or wholly the new one; the planner also reads rt_epoch inside its sample and refuses another epoch than its own (the ABA 0 -> 1 -> 0 of
     * the section word across a reset is closed by that epoch compare). Fixed stores, no loop, no lock.
     * the window is now the monotonic frame sequence (frame_open .. frame_close): the planner accepts a frame only when that word is even and unchanged around its sample, and the word never repeats across a reset, so
     * (E, section 0, old s, new v) cannot be accepted whatever order the planner's loads see the stores in */
    frame_open();
    {
        uint64_t rbs, rbv;
        memcpy(&rbs, &ex.x.s, sizeof rbs);
        memcpy(&rbv, &ex.x.v, sizeof rbv);
        atomic_store_explicit(&segi->rt_s_bits, rbs, memory_order_relaxed);
        atomic_store_explicit(&segi->rt_v_bits, rbv, memory_order_relaxed);
    }
    if (completed && x3s.st == TP3_X3_ST_IDLE) {
        tp3_refusal_receipt *r = &segi->refusal;
        atomic_store_explicit(&r->job, refusal.land_job, memory_order_relaxed);
        atomic_store_explicit(&r->sid, refusal.land_sid, memory_order_relaxed);
        atomic_store_explicit(&r->xe, refusal.land_xe, memory_order_relaxed);
        atomic_store_explicit(&r->rs, refusal.land_rs, memory_order_relaxed);
        atomic_store_explicit(&r->x, refusal.land_x, memory_order_relaxed);
        atomic_store_explicit(&r->cfg, refusal.cfg, memory_order_relaxed);
        atomic_store_explicit(&r->iseq, refusal.iseq, memory_order_relaxed);
        atomic_store_explicit(&r->target, ex.epoch, memory_order_release);
        tp3_x2_log(&x2s, TP3_X3_K_REFUSAL_DONE, refusal.kind, refusal.land_sid, 0,
                   ex.epoch, refusal.land_rs, refusal.iseq, (uint64_t)(int64_t)refusal.motion_id);
        refusal.epoch = ex.epoch;
        refusal.xe = x3s.xe;
        refusal.state = REF_IDLE;
    }
    atomic_store_explicit(&segi->rt_epoch, ex.epoch, memory_order_release);
    atomic_store_explicit(&segi->rt_sec_w, 0, memory_order_release);   /* v28 + : section 0 of the new program epoch closes the window, AFTER the rt_epoch release */
    sec_w_published = 0;
    epoch_published = ex.epoch;
    frame_close();                              /* after the last store of the frame (rt_epoch, section word, reset s, v) */
}

/* THE REST OF A PROGRAM IS CALCULATED AGAIN. A limit is lowered while moves run or wait: what is calculated for them rests on the higher one. The axes stop on the path, by the stop that is stored, as at a Stop; from
 * there a new path begins under the limits of now, and the moves that are left go to the planner once more. LinuxCNC sends nothing again: both tables still have every one of them. Each move stays in its slot and only
 * gets a number one round higher (+ TP3_INTAKE_SLOTS). What LinuxCNC sends meanwhile waits (tp3_two.c) */
static struct {
    int on;                             /* 1 the axes stop, 2 they stand, and the moves go over */
    int last;                           /* LinuxCNC had said that no more moves come for now (tpEndOfPath) */
    int told;                           /* the message for this standstill is out */
    int fresh;                          /* the next one is the first of all: it begins where the axes stand */
    int pending;                        /* a fault was on its way in the cycle before the standstill */
    uint64_t more;                      /* so many moves lie behind iseq_next in both tables and still have to go over */
    uint64_t front;                     /* the axes are in the rounding in front of this move, before its middle; 0 = they are not */
    uint32_t faults;                    /* ex.faults when it began */
    uint32_t stops, less;               /* the stops of X3 counted before it, and those that were no Stop of the operator */
    rtapi_u32 n;                        /* so often */
    EmcPose goal;                       /* where the last one ends */
    tp3_intake first;                   /* the first one, from where the axes stand */
    double vplan;
    int grp;
} again;
static uint64_t run_of;                 /* the move that runs, and its way so far: how many turns of an arc are behind it */
static double run_way;
static void again_stand(TP_STRUCT * const tp);
static void again_hand(TP_STRUCT * const tp);
static void again_ends(TP_STRUCT * const tp, const char *why);
static int limit_gone(void);
static void again_drop(void) { again.on = 0; again.more = 0; }
int tp3_again(void) { return again.on; }

/* everything queued so far is gone (abort at rest, clear, set position) */
static void forget_queue(TP_STRUCT * const tp)
{
    iseq_done = iseq_next;
    iseq_started = iseq_next;           /* what was not released goes with the queue: both output cursors start at the next record */
    ex.out_due = iseq_next;
    ex.out_hold = UINT64_MAX;
    ex.out_reach = 0;
    iseq_epoch0 = iseq_next;
    ex.seg_done_next = iseq_next;
    tp->goalPos = tp->currentPos;
    tpnVecFromPose(&ex.anchor, &tp->currentPos);
    ex.have_anchor = 1;
    tp->depth = 0;
    tp->activeDepth = 0;
    tp->done = 1;
    tp->aborting = 0;
    tp->pausing = 0;
    tp->reverse_run = TC_DIR_FORWARD;
    reverse_active = 0;
    pos_synced = 0;
    overrun_cycles = 0;
    memset(&tap, 0, sizeof(tap));
    tap_reported = 0;
    tp->spindle.waiting_for_index = MOTION_INVALID_ID;
    tp->spindle.waiting_for_atspeed = MOTION_INVALID_ID;
    fault_reported = 0;
    pose_reported = 0;
    pose_held = 0;
    publish_epoch();
}

static void new_epoch_now(TP_STRUCT * const tp)
{
    ex.x.v = 0.0;
    ex.x.a = 0.0;
    ex.land_active = 0;
    tp3_exec_new_epoch(&ex, &segv->chunks);
    forget_queue(tp);
}

/* X3's abort discard (r2 s.3.3) runs new_epoch_now INSIDE the X3 tick, before the check and the commits of step 8 (tp3_x3.c abort_discard); ctx = the tp of this tick */
/* X3Kh (V-038 F1): the epoch change writes executor, planner and shm state, so it runs only while the executor is idle, by the terms of the idle test of the C5 rebase
 * in tpRunCycle: seven of its nine terms (iseq_next == iseq_done, v == 0, a == 0, no landing, tap idle, not FAULT, no fault_pending). A pending FAULT is kept, because new_epoch_now
 * clears fault_pending (tp3_exec_new_epoch, tp3_exec.c:432). Two terms are left out: !tp->aborting, which is true on the abort path itself, and the rebase distance, which is the trigger of C5 and not
 * an idleness test. A skipped call is counted (x3_discards_skipped_busy, the pin tp3mod.x3-discards-skipped-busy); X3 has logged and counted the discard already. */
static void x3_inval_cb(void *ctx, uint32_t site)   /* v14: the executor's invalidation hook (before E changes, before every executor FAULT / fault_pending / abort latch); servo thread, O(1), at most one atomic exchange */
{
    if (site == TP3_EX_INV_FAULT) invalidate_refusal();
    tp3_x3_revoke((tp3_x3 *)ctx, site == TP3_EX_INV_EPOCH ? TP3_X3_RV_EPOCH : (site == TP3_EX_INV_ABORT ? TP3_X3_RV_ABORT : TP3_X3_RV_FAULT));
}

static uint32_t x3_discards_skipped_busy;
static void x3_discard_cb(void *ctx)
{
    if (iseq_next == iseq_done && ex.x.v == 0.0 && ex.x.a == 0.0 && !ex.land_active && tap.state == TP3_TAP_IDLE && ex.st != TP3_FAULT && !ex.fault_pending)
        new_epoch_now((TP_STRUCT *)ctx);
    else
        x3_discards_skipped_busy++;
}

int tpCreate(TP_STRUCT * const tp, int _queueSize, int id)
{
    if (!tp) {
        return -1;
    }
    if (refusal.owner == tp) invalidate_refusal();
    memset(tp, 0, sizeof(*tp));
    tp->queueSize = _queueSize;
    tp->nextId = id;
    tp->spindle.waiting_for_index = MOTION_INVALID_ID;
    tp->spindle.waiting_for_atspeed = MOTION_INVALID_ID;
    tp->reverse_run = TC_DIR_FORWARD;
    tp->termCond = TC_TERM_COND_PARABOLIC;
    tp->done = 1;
    return 0;
}

int tpClear(TP_STRUCT * const tp)
{
    if (!tp) {
        return -1;
    }
    /* motion clears when it is disabled, possibly in motion: drop
     * everything now, the drives are off */
    again_drop();
    if (segi) {
        new_epoch_now(tp);
    }
    tp->goalPos = tp->currentPos;
    tp->nextId = 0;
    tp->execId = 0;
    memset(&tp->execTag, 0, sizeof(tp->execTag));
    tp->motionType = 0;         /* the corner mode and its tolerances stay, as in stock: nobody sends them again when the machine is switched on */
    tp->done = 1;
    tp->depth = 0;
    tp->activeDepth = 0;
    tp->aborting = 0;
    tp->pausing = 0;
    tp->synchronized = 0;
    tp->velocity_mode = 0;
    tp->uu_per_rev = 0.0;
    tp->reverse_run = TC_DIR_FORWARD;
    tp->spindle.waiting_for_index = MOTION_INVALID_ID;
    tp->spindle.waiting_for_atspeed = MOTION_INVALID_ID;
    tp->syncdio.anychanged = 0;
    tp->syncdio.dio_mask = 0;
    tp->syncdio.aio_mask = 0;
    if (mot_status) {           /* as in stock: while the machine is off nobody else writes them */
        mot_status->current_vel = 0.0;
        mot_status->current_acc = 0.0;
        mot_status->current_jerk = 0.0;
        mot_status->requested_vel = 0.0;
        mot_status->distance_to_go = 0.0;
        ZERO_EMC_POSE(mot_status->dtg);
        mot_status->css_ahead = 0.0;
        mot_status->motionFlag |= EMCMOT_MOTION_INPOS_BIT;
        mot_status->plannerFault = 0;   /* one that motion has not seen yet goes with the queue */
    }
    return 0;
}

/* C1 (E6-01): the trajectory period motion was configured with (its first tpSetCycleTime, from init_threads, while
 * mot_config->servoCycleTime already holds the servo period) against the servo period; checked again against the
 * real period on the first cycle. Latched: a refused configuration stays refused until the module is reloaded. */
static int period_state = TP3_PERIOD_OK;
static long long period_traj, period_servo, period_rem, period_n;
static long period_seen;
static int period_run_seen;             /* (closures): 0 until the first tpRunCycle; the first real period is judged whatever its value (period_seen starts at 0, so a period of 0 was never "a change") */
_Static_assert(TP3_PERIOD_SERVO_MAX == (long long)TP3_X2_P_MAX, "D-950 (closures): the servo period bound of tp3_period_check must equal X2's TP3_X2_P_MAX");

static void period_judge(long long servo)
{
    period_state = tp3_period_check(period_traj, servo, &period_rem, &period_n);
    period_servo = servo;
}

static void period_report(void)
{
    const long long d = period_servo > period_traj ? period_servo - period_traj : period_traj - period_servo;
    if (period_traj > 0 && period_servo > 0 && period_servo <= TP3_PERIOD_SERVO_MAX && 2 * d < period_servo) {     /* motion.c, init_threads: whole base periods */
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: the servo thread runs every %lld ns, not every %lld ns as [EMCMOT]SERVO_PERIOD says, because BASE_PERIOD does not divide it without a rest. "
                        "Take a BASE_PERIOD that does, for 1000000 for example 20000, 25000, 40000, 50000 or 100000. Coordinated moves are refused\n", period_servo, period_traj);
        return;
    }
    /* (closures): the wording names the servo period too: it is refused when it is 0 or above 100 ms (TP3_PERIOD_SERVO_MAX), as well as for the TRAJ_PERIOD rule */
    rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: SERVO_PERIOD %lld ns with TRAJ_PERIOD %lld ns does not work (rest %lld ns, ratio %lld): "
                    "the planner runs once in every servo cycle, which may take 100 ms at most. Leave [EMCMOT]TRAJ_PERIOD "
                    "out of the machine file, or give it the same value. Coordinated moves are refused\n",
                    period_servo, period_traj, period_rem, period_n);
}

int tpSetCycleTime(TP_STRUCT * tp, double secs)
{
    if (!tp) {
        return -1;
    }
    /*  (closures): the first call is judged also when secs is above 0.1 (a servo = traj above 100 ms was never judged); up to 9 s keeps the ns conversion in range.
     * A servo period still unset (servoCycleTime <= 0) is judged by the first tpRunCycle against the real period, whatever it is. */
    if (!period_traj && secs > 0.0 && secs <= 9.0) {
        period_traj = (long long)(secs * 1e9 + 0.5);
        if (mot_config && mot_config->servoCycleTime > 0.0) {
            period_judge(mot_config->servoCycleTime > 9.0 ? 9000000000LL : (long long)(mot_config->servoCycleTime * 1e9 + 0.5));
            if (period_state != TP3_PERIOD_OK) {
                period_report();
            }
        }
    }
    if (!(secs > 0.0 && secs <= 0.1)) {
        return -1;
    }
    tp->cycleTime = secs;
    traj_secs = secs;                           /* S0: the period of the next limit block */
    ex.hb_timeout = (uint32_t)(1.0 / secs);     /* planner silent for 1 s = dead (H22) */
    x1.hb_timeout = ex.hb_timeout;              /* X1: the steps-ring heartbeat is counted against the same 1 s (DEC-1) */
    if (ex.npc == 0 && !ex.land_active) {
        ex.T = secs;
    } else if (secs != ex.T) {
        /* the governor's pieces were verified for the old period */
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: cycle time change ignored while motion is queued\n");
        return -1;
    }
    return 0;
}

int tpSetVmax(TP_STRUCT * tp, double vmax, double ini_maxvel)
{
    if (!tp || !(vmax > 0.0) || !(ini_maxvel > 0.0)) {
        return -1;
    }
    tp->vMax = vmax;
    tp->ini_maxvel = ini_maxvel;
    return 0;
}

int tpSetVlimit(TP_STRUCT * tp, double limit)
{
    if (!tp) {
        return -1;
    }
    tp->vLimit = limit < 0.0 ? 0.0 : limit;
    return 0;
}

int tpSetAmax(TP_STRUCT * tp, double amax)
{
    if (!tp || !(amax > 0.0)) {
        return -1;
    }
    tp->aMax = amax;
    return 0;
}

int tpSetId(TP_STRUCT * tp, int id)
{
    if (!MOTION_ID_VALID(id)) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: invalid motion id %d\n", id);
        return -1;
    }
    if (!tp) {
        return -1;
    }
    if (refusal.owner == tp && refusal.state == REF_RETURNED) refusal.state = REF_NONE;
    tp->nextId = id;
    return 0;
}

int tpGetExecId(TP_STRUCT * tp)
{
    return tp ? tp->execId : -1;
}

struct state_tag_t tpGetExecTag(TP_STRUCT * const tp)
{
    if (!tp) {
        struct state_tag_t empty;
        memset(&empty, 0, sizeof(empty));
        return empty;
    }
    return tp->execTag;
}

int tpSetTermCond(TP_STRUCT * tp, int cond, double tolerance, double angular_tolerance)
{
    if (!tp) {
        return -1;
    }
    switch (cond) {
    case TC_TERM_COND_STOP:
    case TC_TERM_COND_EXACT:
    case TC_TERM_COND_PARABOLIC:
    case TC_TERM_COND_TANGENT:
        break;
    case TP3_TERM_DISTANCE:
        if (tolerance > 0.0 && tp3_isfinite(tolerance)) {
            break;
        }
        return -1;
    default:
        return -1;
    }
    tp->termCond = cond;
    tp->tolerance = tolerance;
    tp->angular_tolerance = angular_tolerance;     /* G64 E */
    return 0;
}

int tpSetPos(TP_STRUCT * tp, EmcPose const * const pos)
{
    if (!tp || !pos) {
        return -1;
    }
    if (refusal.owner == tp) invalidate_refusal();
    x3s.held_land_rs = 0;
    /* motion sets the position at rest and with nothing queued (enable, mode switch, kinematics switch): the path starts over from here. Moves that wait all the same, in a Pause for
     * example, would be lost without a word: the program ends */
    if (iseq_done < iseq_next || again.more > 0) {
        again_drop();
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: the position was set anew while moves were running or waiting (a kinematics switch?): the axes stop and the program ends\n");
        mot_status->plannerFault = 1;
    }
    if (segi && (ex.x.v != 0.0 || ex.x.a != 0.0 || ex.land_active || tap.state != TP3_TAP_IDLE)) {
        tp->aborting = 1;
        kins_stopping = 1;              /* said already */
        return 0;
    }
    tp->currentPos = *pos;
    tp->goalPos = *pos;
    out_w.n = 0u;                       /* the axes may jump here: no differences over this place */
    if (segi) {
        kins_state = KINS_UNCHECKED;
        kins_stopping = 0;
        new_epoch_now(tp);
    }
    return 0;
}

static int spindles_at_speed(void)
{
    int s;
    for (s = 0; s < mot_config->numSpindles; s++) {
        if (!mot_status->spindle_status[s].at_speed) {
            return 0;
        }
    }
    return 1;
}

/* the commanded speed of a spindle in rev/s, without its sign, for the tool at x: step for step as control.c writes it to the pin (constant surface speed, the largest speed of G96, both limits of the spindle) */
static double rev_commanded(const spindle_status_t *sp, double x)
{
    const double most = fabs(sp->speed), d = fabs(sp->xoffset - x);
    double c = sp->speed;

    if (sp->css_factor != 0.0) {
        if (d > 0.0) c = sp->css_factor / d;
        c = fmax(-most, fmin(most, c * sp->net_scale));
    } else {
        c *= sp->net_scale;
    }
    if (c > 0.0) c = c > sp->max_pos_speed ? sp->max_pos_speed : fmax(c, sp->min_pos_speed);
    else if (c < 0.0) c = c < sp->min_neg_speed ? sp->min_neg_speed : fmin(c, sp->max_neg_speed);
    return fabs(c) / 60.0;
}

/* cycles that make 1 ms: the least that do (3 of 400 us are 1.2 ms) */
static int cycles_of_ms(long p) { return p < 999000 ? (int)((999000 + p - 1) / p) : 1; }

/* The measured speed of a spindle in rev/s, without its sign: the mean of the last ms. At a short servo period one reading jumps by a whole count of the encoder (4 % at 125 us, 3000 rpm and 4096 counts), and a tool with
 * limited jerk then follows the value that comes most often, not the mean. A spindle that turns does not stand within a ms: 0 or no number for at most that long (whole servo cycles fitting in 1 ms, none above 1 ms)
 * is a gap in the signal (a count that came late, a lost frame), and the mean of before goes on over it. From then on 0 and no number count at once, as they do for a spindle that stood before.
 * A gap is still a reading without a turn: an encoder with less than one count per cycle shows 0 again and again, and the readings between them are that much too high. So the speed is the mean of the good
 * readings times the share of good readings among the last REV_SEEN, kept running over pauses too: one lost reading costs 1.6 % for that long, and for a signal made of counts of a spindle that turns evenly,
 * zeros that come again and again cannot make the tool too fast. Once per cycle. BOUND: REV_MS readings */
enum { REV_MS = 16, REV_SEEN = 64 };
static double rev_measured(int spindle, long period)
{
    static struct rev_ms { double v[REV_MS], good, mean; uint64_t beat, was; unsigned n, gap, seen; } of[EMCMOT_MAX_SPINDLES];        /* was: bit k = the reading k cycles ago was a good one */
    _Static_assert(REV_SEEN == 64, "one bit of was per reading");
    struct rev_ms *m = &of[spindle];
    const double now = fabs(mot_status->spindle_status[spindle].spindleSpeedIn);
    const unsigned hold = (unsigned)(1000000L / (period > 0 ? period : 1000000L));      /* whole servo cycles that fit into 1 ms, rounded down; 0 above 1 ms */
    const unsigned most = (unsigned)cycles_of_ms(period > 0 ? period : 1000000);
    unsigned i, k;

    if (m->seen && mot_status->heartbeat == m->beat) return m->mean;    /* asked once more in the same servo cycle */
    if (mot_status->heartbeat - m->beat != 1u) { m->n = m->seen = 0; m->was = 0; }      /* not asked for a while: what was then says nothing */
    m->beat = mot_status->heartbeat;
    if (!(now > 0.0) || !tp3_isfinite(now)) {
        m->was <<= 1;
        if (m->seen < REV_SEEN) m->seen++;
        if (m->n && m->gap < hold) {            /* a gap of at most 1 ms behind a speed: the spindle still turns */
            m->gap++;
            return m->mean = m->good * __builtin_popcountll(m->was) / m->seen;
        }
        m->n = 0;
        return m->mean = now;
    }
    m->gap = 0;
    m->was = m->was << 1 | 1u;
    if (m->seen < REV_SEEN) m->seen++;
    m->v[m->n++ % REV_MS] = now;
    if (m->n == 2 * REV_MS) m->n = REV_MS;      /* full: it does not count on (a spindle may turn for weeks), the places in v stay the same */
    k = m->n < most ? m->n : most;
    if (k > REV_MS) k = REV_MS;
    for (i = 2, m->good = now; i <= k; i++) m->good += m->v[(m->n - i) % REV_MS];
    m->good /= k;
    return m->mean = m->good * __builtin_popcountll(m->was) / m->seen;
}

/* FEED PER REVOLUTION. A step is driven REV_AHEAD ms behind the measurement it is made with: a changed factor acts within T7 (32 ms), stands for a batch of steps (8 ms, 4 on the average), and LinuxCNC interpolates the position (2.5 ms). So these moves go with the speed the
 * spindle will have then: the mean of REV_MEAN ms (an encoder counts in steps), carried on by its change over REV_BASE ms. Always between the measured and the commanded speed: a spindle goes to its
 * command and stays there. In constant surface speed the commanded speed belongs to X, and X goes on as it moves now. Once per cycle; it calculates once per ms */
enum { REV_AHEAD = 39, REV_MEAN = 5, REV_BASE = 20 };
static void rev_watch(int spindle, long period)
{
    const spindle_status_t *sp = &mot_status->spindle_status[spindle];
    const long p = period > 0 ? period : 1000000;           /* a bad period is reported elsewhere and must not divide here */
    const int every = cycles_of_ms(p);          /* so many cycles from value to value */
    const double now = rev_measured(spindle, period), x = mot_status->carte_pos_cmd.tran.x, dt = 1e-6 * p * every;      /* dt: ms from value to value */
    double a = 0.0, b = 0.0, c;
    int i;

    if (spindle == spin.spindle && mot_status->heartbeat == spin.beat) return;      /* called once more in the same servo cycle (motion fills its interpolator) */
    if (spindle != spin.spindle || mot_status->heartbeat - spin.beat != 1u) spin.n = 0;       /* another spindle; or not called for a while (jogging, machine off): what was then says nothing */
    spin.spindle = spindle;
    spin.beat = mot_status->heartbeat;
    if (!(now > 0.0) || !tp3_isfinite(now)) {       /* the spindle stands, or the measured speed is no number: the tool stands at once, and what was before says nothing */
        spin.n = 0;
        spin.soon = 0.0;
        return;
    }
    if (spin.n && ++spin.c < every) return;
    spin.c = 0;
    spin.v[spin.n % 32u] = now;
    spin.x[spin.n % 32u] = x;
    if (++spin.n == 64u) spin.n = 32u;          /* as above */
    spin.soon = spin.v[(spin.n - 1u) % 32u];
    if (spin.n < REV_BASE + REV_MEAN) return;
    for (i = 1; i <= REV_MEAN; i++) {
        a += spin.v[(spin.n - i) % 32u];
        b += spin.v[(spin.n - i - REV_BASE) % 32u];
    }
    a /= REV_MEAN;
    b /= REV_MEAN;
    c = rev_commanded(sp, x + (x - spin.x[(spin.n - 2u) % 32u]) * (REV_AHEAD / dt));
    spin.soon = a + (a - b) / REV_BASE * (REV_AHEAD / dt + 0.5 * (REV_MEAN - 1));
    spin.soon = fmax(fmin(a, c), fmin(fmax(a, c), spin.soon));
}

static void toggle_dios(syncdio_t *io)
{
    int i;
    if (!io->anychanged) {
        return;
    }
    for (i = 0; i < mot_config->numDIO; i++) {
        if (!(io->dio_mask & (1ULL << i))) {
            continue;
        }
        if (io->dios[i] > 0) {
            dio_write(i, 1);
        } else if (io->dios[i] < 0) {
            dio_write(i, 0);
        }
    }
    for (i = 0; i < mot_config->numAIO; i++) {
        if (io->aio_mask & (1ULL << i)) {
            aio_write(i, io->aios[i]);
        }
    }
    io->anychanged = 0;
}

/* the most records whose synced outputs one tick applies (head and tail pass together). BOUND per tick (units, no time claimed): at most TP3_SYNC_PER_TICK = 64 records;
 * a record without events costs one load of `anychanged`; a record with events costs numDIO + numAIO mask tests (each count at most EMCMOT_MAX_DIO / EMCMOT_MAX_AIO = 64) and one pin
 * store per set bit; so at most 64 x (1 + 128) = 8256 loop steps and 8192 pin stores per tick, no allocation, no blocking, no logging; plus three s32 pin stores for the
 * counters. A remainder means the invariant broke: counted in sync_overflow and applied from the next tick, in order, or discarded with the queue if an epoch change comes first */
#define TP3_SYNC_PER_TICK 64

static uint64_t faults_top;             /* ex.faults at the top of this tick, before the X3 tick and the drive glue: a FAULT entered anywhere in the tick (glue, exec tick, pose check) differs from it */
static int sync_fault_seen;             /* this tick was a FAULT tick (sync_tick_ok saw ex.st FAULT or a new FAULT entry; FALLBACK is one); cleared at the top of each tick */
static int sync_left;                   /* records the rest of this tick may still apply */
static uint32_t sync_overflow;          /* writer passes that the cap stopped with records left unapplied (invariant break, never silent) */
static uint32_t sync_lost;              /* records skipped because queue_move had reused their slot (invariant break, never silent) */

/* the synced outputs of the records iseq_started .. upto - 1, ascending (queue order), then iseq_started = the first record
 * not applied. A tick can pass several records (mark_done moves iseq_done past every one whose end s crossed). A record whose slot
 * queue_move has reused (iseq_next - r >= TP3_INTAKE_SLOTS, as cert_ax tests) is skipped and counted, never applied from the wrong
 * slot. Nothing happens when upto <= iseq_started (a reverse run: iseq_done is below it). At most sync_left records per tick */
static void sync_outputs(uint64_t upto)
{
    uint64_t r, lo;
    if (iseq_started >= upto) {
        return;
    }
    r = iseq_started;
    lo = iseq_next >= TP3_INTAKE_SLOTS ? iseq_next - TP3_INTAKE_SLOTS + 1 : 0;
    if (r < lo) {
        sync_lost += (uint32_t)(lo - r);
        r = lo;
    }
    for (; r < upto && sync_left > 0; r++, sync_left--) {
        toggle_dios(&seg_of(r)->syncdio);
    }
    if (r < upto) {
        sync_overflow++;
    }
    iseq_started = r;
}

/* the move now executing: the first one not yet run to its end, or the
 * last one once everything has run */
static uint64_t current_iseq(void)
{
    if (iseq_done < iseq_next) {
        return iseq_done;
    }
    return iseq_next > 0 ? iseq_next - 1 : 0;
}

static int exec_at_rest(void)
{
    return fabs(ex.x.v) <= 1e-12 && fabs(ex.x.a) <= 1e-12 && !ex.land_active;
}

/* P3.7: a reverse run may only go back into moves whose segment data is still here: seg[] keeps the last
 * TP3_INTAKE_SLOTS - 1 records (queue_move reuses the slot of the record TP3_INTAKE_SLOTS before). The floor
 * is latched when the run starts (tpSetRunDir), with room for TP3_QMARGIN records already on their way:
 * a floor that moved while reversing would shorten the governor's horizon under a committed stop. tcqFull
 * reports full while reversing, so no more arrive. */
static uint64_t reverse_floor_record(void)
{
    return iseq_next + TP3_QMARGIN > TP3_INTAKE_SLOTS - 1 ? iseq_next + TP3_QMARGIN - (TP3_INTAKE_SLOTS - 1) : 0;
}

static void reverse_floor(tp3_inputs *in)
{
    uint64_t f = rev_floor_iseq, oldest;
    double s;
    if (f == 0) {
        return;
    }
    if (tp3_exec_move_start(&ex, f, &s)) {
        in->has_rev_floor = 1;
        in->rev_floor = s;
    } else if (tp3_exec_move_at(&ex, -DBL_MAX, &oldest) && oldest < f) {
        in->has_rev_floor = 1;          /* everything retained is older than that: no reverse run */
        in->rev_floor = ex.x.s;
    }
}

/* Identity published with the queued enables and TP motion type for the
 * next process_inputs call. Several TP calls can share one motion heartbeat. */
static struct {
    uint64_t iseq, epoch;
    uint64_t heartbeat;
    int queued;
} x4_status_source;

/* Where more than X Y Z moves, the length that the feed of a move counts (grp, feed_group) is only a part of the way (tp3planner.c, whole_way). LinuxCNC shows the speed and the distance along that length */
static double shown_share(tpn_vec const *d, int grp)
{
    double const q[3] = { d->v[0] * d->v[0] + d->v[1] * d->v[1] + d->v[2] * d->v[2], d->v[6] * d->v[6] + d->v[7] * d->v[7] + d->v[8] * d->v[8],
        d->v[3] * d->v[3] + d->v[4] * d->v[4] + d->v[5] * d->v[5] };
    return grp == 0 && q[1] + q[2] == 0.0 ? 1.0 : sqrt(q[grp]);
}

/* CONSTANT SURFACE SPEED. Motion works out the speed of the spindle from where X is. On a rapid move that is late: the spindle gets its last value only when the tool arrives, and the cut waits for it. So motion is told where the
 * rapid moves lead that follow one another from move i on: how far X still is from there, 0 when move i is another one. At most RAPIDS_SEEN moves are looked at in a cycle; what is not queued yet counts as soon as it is there.
 * Without G96 nobody asks for it */
enum { RAPIDS_SEEN = 8 };
static double rapids_lead(uint64_t i, double x)
{
    double to = x;
    int n;

    for (n = 0; mot_status->spindle_status[n].css_factor == 0.0; )
        if (++n >= mot_config->numSpindles) return 0.0;
    for (n = 0; n < RAPIDS_SEEN && i < iseq_next && seg_of(i)->canon_type == EMC_MOTION_TYPE_TRAVERSE; n++, i++)
        to = seg_of(i)->end.tran.x;
    return to - x;
}

static void update_status(TP_STRUCT * const tp, tpn_vec const *d1, int have_piece, double s1)
{
    uint64_t depth = iseq_next - iseq_done + again.more;
    double const share = have_piece && depth > 0 ? shown_share(d1, seg_of(current_iseq())->grp) : 1.0;
    int at_rest = ex.x.v == 0.0 && ex.x.a == 0.0 && !ex.land_active;
    tp->depth = (int)depth;
    tp->activeDepth = depth > 0 ? 1 : 0;
    tp->done = depth == 0 && at_rest && ex.st != TP3_FAULT && !x3s.held_land_rs && !ex.last_ok;   /* R-1: a FAULT never ends a program as done; not in the cycle that gives out the last position of a stop: in-position comes one cycle later */
    mot_status->tcqlen = (int)depth;
    /* a speed, also in a reverse run (as stock); R-1: none while the output is held (the tool stands) */
    mot_status->current_vel = pose_held ? 0.0 : fabs(ex.x.v) * share;
    mot_status->current_acc = pose_held ? 0.0 : ex.x.a;
    mot_status->current_jerk = (ex.x.a - last_a) / ex.T;
    last_a = ex.x.a;
    if (x1_enable) {
        x4_status_source.queued = depth != 0;
        x4_status_source.iseq = current_iseq();
        x4_status_source.epoch = ex.epoch;
        x4_status_source.heartbeat = mot_status->heartbeat;
    }
    if (iseq_next == 0 || (depth == 0 && at_rest)) {
        pos_synced = 0;
        /* nothing queued, as stock's empty-queue reset: no executing
         * move, a pause or abort given now ends here (task single-steps
         * by queueing one line at a time into a paused motion), and the
         * next move takes the enables task sets now */
        tp->execId = 0;
        tp->pausing = 0;
        x3s.held_land_pause = 0;                /* and in realtime's stop: a landing with nothing behind it waits for no Resume. A Pause can meet it, the axes stand on the target some cycles before the last row has run out */
        tp->aborting = 0;
        tp->motionType = 0;
        mot_status->enables_queued = mot_status->enables_new;
        mot_status->requested_vel = 0.0;
        mot_status->distance_to_go = 0.0;
        ZERO_EMC_POSE(mot_status->dtg);
        mot_status->css_ahead = 0.0;
        mot_status->current_dir.x = mot_status->current_dir.y = mot_status->current_dir.z = 0.0;
        mot_status->spindleSync = 0;
        return;
    }
    mot_status->spindleSync = pos_synced;
    tp3_seg *sg = seg_of(current_iseq());
    tp->execId = sg->id;
    tp->execTag = sg->tag;
    tp->motionType = depth > 0 ? sg->canon_type : 0;
    mot_status->enables_queued = sg->enables;
    mot_status->requested_vel = depth > 0 ? sg->vel : 0.0;
    mot_status->distance_to_go = have_piece && depth > 0 ? fmax(0.0, s1 - ex.x.s) : 0.0;
    if (tp->reverse_run == TC_DIR_REVERSE && have_piece && depth > 0) {
        double s0;                                   /* backwards: what is left down to the move's start */
        mot_status->distance_to_go = tp3_exec_move_start(&ex, current_iseq(), &s0) ? fmax(0.0, ex.x.s - s0) : 0.0;
    }
    mot_status->distance_to_go *= share;
    emcPoseSub(&sg->end, &tp->currentPos, &mot_status->dtg);
    mot_status->css_ahead = tp->reverse_run == TC_DIR_REVERSE ? 0.0 : rapids_lead(current_iseq(), tp->currentPos.tran.x);
    double m = sqrt(d1->v[0] * d1->v[0] + d1->v[1] * d1->v[1] + d1->v[2] * d1->v[2]);
    if (tp->reverse_run == TC_DIR_REVERSE) {
        m = -m;
    }
    if (have_piece && fabs(m) > 1e-12 && depth > 0) {
        mot_status->current_dir.x = d1->v[0] / m;
        mot_status->current_dir.y = d1->v[1] / m;
        mot_status->current_dir.z = d1->v[2] / m;
    } else {
        mot_status->current_dir.x = mot_status->current_dir.y = mot_status->current_dir.z = 0.0;
    }
}

/* P3.8: spindle k's position and speed, signed so that they grow in the programmed direction (as stock) */
static double spindle_signed(int k, double v)
{
    return mot_status->spindle_status[k].direction < 0 ? -v : v;
}

/* P3.8, §F.3 and stock: a thread waits for every spindle at speed, then
 * for the index of its own; returns 1 once the index has been seen */
static int thread_start(TP_STRUCT * const tp, tp3_seg const *sg)
{
    spindle_status_t *sp = &mot_status->spindle_status[sg->spindle];
    if (tp->spindle.waiting_for_index != sg->id) {
        if (!spindles_at_speed()) {
            tp->spindle.waiting_for_atspeed = sg->id;
            return 0;
        }
        tp->spindle.waiting_for_atspeed = MOTION_INVALID_ID;
        tp->spindle.waiting_for_index = sg->id;
        sp->spindle_index_enable = 1;   /* the encoder counts from the index */
        return 0;
    }
    if (sp->spindle_index_enable) {
        return 0;
    }
    tp->spindle.waiting_for_index = MOTION_INVALID_ID;
    return 1;
}

/* C11 / C12 (START gate): the span gate of a synchronized run that RT does not govern (the rigid tap's own mode; a thread's executor law follows the spindle). x3_drive = 1 only; with 0
 * both gates are open and this file's behaviour is as before. V = tp3_x3_span(&x3s), the end of the compared span as of the LAST X3 tick (the gates run before this cycle's tp3_x3_tick; V
 * only grows between X3 flushes, and a flush, the resume gen-bump one included, sets it to 0, which only shuts the gates: so the older value is a safe lower bound). Span gating is on in every
 * cycle of an x3_drive tree (tp3_x3_span_on is 1 whenever the drive stage runs, the same scope as C7 / C8): a tap or a thread may begin at rest between streams. V advances in
 * every X2 state only once the epoch's first TABLE-EQ pass has defined the cursor (C4 / C5,  E); before that pass V = 0 and every gate waits (counted). A NaN V
 * or end fails the compare: the run waits. A gate that stays shut is a wait at rest with the counters moving, never a fault. */
static int span_gate_covers(double end)
{
    return tp3_x3_span(&x3s) >= end;
}

/* Shapes outside the checked stream admission.  (X-2a): an unsynchronized G2/G3 arc or helix (ARC, sync NONE) is inside it now; a spindle-synchronized arc (G95 / G33
 * state), a G33 line and every G33.1 tap stay refused at rest (a tap is always POSITION: tpAddRigidTap) */
static int x4_nonstream_row(int kind, int sync)
{
    return (kind == TP3_IN_LINE && sync == TC_SYNC_POSITION) ||
           (kind == TP3_IN_ARC && sync != TC_SYNC_NONE) ||
           kind == TP3_IN_TAP;
}

/* C11: the tap starts only when V >= the end of its whole piece (qt->s1 = s0 + 2L: s in [0, 2L), tp3_ring.h; the piece's own end, the same double the region ends and V carry, so a
 * V that covers the last region passes bit for bit). Counted per waiting cycle (tap_span_waits) */
static int tap_gate_open(const tp3_xpiece *qt)
{
    if (!x3_drive || span_gate_covers(qt->s1)) {
        return 1;
    }
    if (tap_span_waits < 0xffffffffu) {
        tap_span_waits++;
    }
    return 0;
}

/* C12: end of the synced span of the thread that is about to start: from the adopted piece that holds s (the planner stops before a thread, so s is on its first piece) over the
 * following pieces that are spindle-position synchronized, up to and including a piece that ends in a stop. Returns 0 if the piece at s is not such a piece (nothing of the thread
 * adopted yet): the thread waits. The span is what is adopted: a thread whose later moves are not adopted yet is gated on the part RT has (residual: V at the horizon end, as for
 * any lagging planner). BOUND: ex.npc <= TP3_MAX_PIECES iterations, no division beyond the ring index. Returns the first piece */
static const tp3_xpiece *thread_span_end(double *end)
{
    const tp3_xpiece *first = NULL;
    int i, closed = 0;
    double e = 0.0;
    for (i = 0; i < ex.npc; i++) {
        const tp3_xpiece *q = &ex.pc[(ex.pc_head + i) % TP3_MAX_PIECES];
        if (!first) {
            if (!(q->s1 > ex.x.s)) {
                continue;                       /* behind s */
            }
            if (!tp3_piece_own(&q->p)) {
                return NULL;
            }
            first = q;
        } else if (!tp3_piece_own(&q->p)) {
            closed = 1;
            break;
        }
        e = q->s1;
        if (q->p.stop_end) {
            closed = 1;
            break;
        }
    }
    /* a thread starts when its last piece is here, or when the executor has no room for more of it; while its rest is still coming it waits */
    if (!first || (!closed && (tp3_ring_available(&segv->chunks, ex.consumer_next) == 0u || tp3_exec_chunk_due(&ex, &segv->chunks)))) {
        return NULL;
    }
    *end = e;
    return first;
}

/* C12: the thread's synced run starts (its at-speed wait, its index, the position law) only when V >= the end of its synced span; the gate runs BEFORE thread_start so that a wait
 * consumes nothing (no index armed). Else it waits at rest, counted per cycle (thread_span_waits). No mid-thread brake for a lagging cell: once started, V >= the span's end */
static int thread_gate_open(void)
{
    double te;
    if (!x3_drive || (thread_span_end(&te) && span_gate_covers(te))) {
        return 1;
    }
    if (thread_span_waits < 0xffffffffu) {
        thread_span_waits++;
    }
    return 0;
}

/* a thread (G33) is a section of its own between two exact stops and its place follows the spindle: no steps come for it, the executor plays it with its own law (the dispatch block of tpRunCycle: its gates, its index,
 * sync_mode 2). Here, once per cycle, only at rest and without a stream: its table is compared, X3 lets the axes go at its start and takes them back at its end. Called BEFORE a pending section entry of the same cycle, so
 * that X3's view and the executor show the same section. 1 = a cut in feed per revolution was let go in this cycle */
_Static_assert(TP3_SYNC_POSITION == (int)TC_SYNC_POSITION && TP3_SYNC_VELOCITY == (int)TC_SYNC_VELOCITY, "tp3_piece_own names stock's values");
static int own_row(int kind, int sync)
{
    return (kind == TP3_IN_LINE || kind == TP3_IN_TAP) && sync == TC_SYNC_POSITION;
}

static int own_section(void)
{
    if (x3s.rebase_req || !exec_at_rest() || pose_held || x2s.st == TP3_X2_ST_WAIT || x2s.st == TP3_X2_ST_ACTIVE) {
        return 0;
    }
    if (ex.x.s == 0.0) {
        const tp3_seg *sg = iseq_done < iseq_next ? seg_of(iseq_done) : NULL;
        double end = 0.0;
        const tp3_xpiece *one = sg && (own_row(sg->kind, sg->sync) || sg->per > 0.0) ? thread_span_end(&end) : NULL;
        /* a cut in feed per revolution: the planner has said with its pieces that it stands alone (rev_alone). It is the move of this piece that follows the spindle from the next cycle on */
        if (one && tp3_x3_own_table(&x3s) && span_gate_covers(end) && tp3_x3_let_go(&x3s) && one->p.sync == TP3_SYNC_VELOCITY) {
            own_rev = one->p.iseq;
            return 1;
        }
    } else if (ex.npc > 0) {
        const tp3_xpiece *q = &ex.pc[(ex.pc_head + ex.npc - 1) % TP3_MAX_PIECES];
        if (tp3_piece_own(&q->p) && q->p.stop_end && q->s1 == ex.x.s) {
            (void)tp3_x3_take_back(&x3s, ex.x.s);
        }
    }
    return 0;
}

/* ---- X3Ki: the drive stage ( and s.3.2). Everything from here to tpRunCycle runs only with x3_drive = 1: tpRunCycle calls x3_view_build and x3_drive_glue behind `if (x3_drive)`. ---- */

/* tp3_x3.c reads the executor's piece ring through the mirror tp3_x3_xp (tp3_x3.h) and a byte stride, because tp3_x3.h cannot include tp3_exec.h (it needs posemath and the
 * harness build line has no path to it). The layout is asserted HERE, at compile time, against the real tp3_xpiece: the stride the view carries, the offset, size and type of s0, s1, p.kind and
 * p.stop_end in tp3_xpiece against s0, s1, kind and stop_end of tp3_x3_xp, and the ring's own size. A change of tp3_xpiece or tp3_piece that moves one of them stops the build. */
#define X3_PC_STRIDE ((unsigned)sizeof(tp3_xpiece))
_Static_assert((unsigned long)X3_PC_STRIDE == (unsigned long)sizeof(tp3_xpiece), "x3 view: the stride (unsigned) must be sizeof(tp3_xpiece)");
_Static_assert(sizeof(tp3_x3_xp) <= sizeof(tp3_xpiece) && sizeof(tp3_xpiece) % __alignof__(tp3_x3_xp) == 0u, "x3 view: the mirror must fit in a tp3_xpiece and the stride must keep its alignment");
_Static_assert(__builtin_offsetof(tp3_xpiece, s0) == __builtin_offsetof(tp3_x3_xp, s0) && sizeof(((tp3_xpiece *)0)->s0) == sizeof(((tp3_x3_xp *)0)->s0) &&
               __builtin_types_compatible_p(__typeof__(((tp3_xpiece *)0)->s0), __typeof__(((tp3_x3_xp *)0)->s0)), "x3 view: s0 of tp3_xpiece must be s0 of tp3_x3_xp");
_Static_assert(__builtin_offsetof(tp3_xpiece, s1) == __builtin_offsetof(tp3_x3_xp, s1) && sizeof(((tp3_xpiece *)0)->s1) == sizeof(((tp3_x3_xp *)0)->s1) &&
               __builtin_types_compatible_p(__typeof__(((tp3_xpiece *)0)->s1), __typeof__(((tp3_x3_xp *)0)->s1)), "x3 view: s1 of tp3_xpiece must be s1 of tp3_x3_xp");
_Static_assert(__builtin_offsetof(tp3_xpiece, p.kind) == __builtin_offsetof(tp3_x3_xp, kind) && sizeof(((tp3_xpiece *)0)->p.kind) == sizeof(((tp3_x3_xp *)0)->kind) &&
               __builtin_types_compatible_p(__typeof__(((tp3_xpiece *)0)->p.kind), __typeof__(((tp3_x3_xp *)0)->kind)), "x3 view: p.kind of tp3_xpiece must be kind of tp3_x3_xp");
_Static_assert(__builtin_offsetof(tp3_xpiece, p.stop_end) == __builtin_offsetof(tp3_x3_xp, stop_end) && sizeof(((tp3_xpiece *)0)->p.stop_end) == sizeof(((tp3_x3_xp *)0)->stop_end) &&
               __builtin_types_compatible_p(__typeof__(((tp3_xpiece *)0)->p.stop_end), __typeof__(((tp3_x3_xp *)0)->stop_end)), "x3 view: p.stop_end of tp3_xpiece must be stop_end of tp3_x3_xp");
_Static_assert(sizeof(((tp3_exec *)0)->pc) == (unsigned long)TP3_MAX_PIECES * sizeof(tp3_xpiece), "x3 view: ex.pc must be a ring of TP3_MAX_PIECES tp3_xpiece (pc_cap, pc_stride)");
/* A2: the two restated constants of tp3_x3.h against the executor's. X3_PIECE_NONE (tp3_x3.h) is the kind value tp3_x3.c tests for an empty slot. The ring size tp3_x3.c bounds pc_cap and npc by is
 * tp3_x3.h's TP3_MAX_PIECES, which is defined there as TP3_MAX_REGIONS; in this file tp3_exec.h is included first, so its TP3_MAX_PIECES wins and tp3_x3.h's definition is skipped: the assert compares the executor's
 * TP3_MAX_PIECES with TP3_MAX_REGIONS, the expansion tp3_x3.h gives. (A literal that replaced the expansion in tp3_x3.h alone would not be seen here.) */
_Static_assert((long)X3_PIECE_NONE == (long)TP3_PIECE_NONE, "x3 view: X3_PIECE_NONE (tp3_x3.h) must equal TP3_PIECE_NONE");
_Static_assert((unsigned long)TP3_MAX_PIECES == (unsigned long)TP3_MAX_REGIONS, "x3 view: the ring size tp3_x3.h restates (TP3_MAX_REGIONS) must equal tp3_exec.h's TP3_MAX_PIECES");

/*  (ii) / : the const view X3 reads, rebuilt before every X3 tick into MODULE STATIC storage (x3_exv; N-11 a). gov_wait ( c, M-10): 1 the governor's own hold (the hoisted `hold` of tpRunCycle),
 * 2 a synchronized move, 4 a tap not idle, 8 a reverse run (`rev` is tp->reverse_run == TC_DIR_REVERSE, read at the top of the same call). Reads only; no store outside x3_exv. */
static void x3_view_build(int gov_hold, int sync_mode, int rev)
{
    tp3_x3_exv *v = &x3_exv;

    v->look = ex.look;
    v->look2 = ex.look2;                        /* (TEQ-M): the band-2 twin, for the bit-equality of a merged run */
    v->nlook = ex.nlook;
    v->prev_s1 = ex.prev_s1;
    v->move = iseq_done;
    v->effects = iseq_started;
    v->drained_sid = x1.scout_enabled && x3s.st == TP3_X3_ST_REST && x3s.stopped.ready ?
        atomic_load_explicit(&segs->x4.seals.drained_sid, memory_order_acquire) : 0u;
    v->queued = iseq_done < iseq_next;
    v->x_s = ex.x.s;
    v->x_v = ex.x.v;
    v->x_a = ex.x.a;
    v->land_active = ex.land_active;
    v->tap_active = tap.state != TP3_TAP_IDLE;
    v->faulted = ex.st == TP3_FAULT;
    v->fault_pending = ex.fault_pending;
    v->pose_held = pose_held;
    v->dir = ex.dir;
    v->gov_wait = (gov_hold ? 1u : 0u) | (sync_mode != 0 ? 2u : 0u) | (tap.state != TP3_TAP_IDLE ? 4u : 0u) | (rev ? 8u : 0u);
    v->pc = (const tp3_x3_xp *)ex.pc;
    v->pc_head = ex.pc_head;
    v->npc = ex.npc;
    v->pc_cap = (int)TP3_MAX_PIECES;
    v->pc_stride = X3_PC_STRIDE; v->fr = ex.fr;
}

/* the text of X3's drive request (tp3_x3_drive_req); one ERR line per epoch */
static const char *x3_req_text(int req)
{
    switch (req) {
    case TP3_X3_DQ_SUPERVISOR: return "the data for the start of the motion did not come in time";
    case TP3_X3_DQ_REFUSED: return "a step was refused before the start";
    case TP3_X3_DQ_ENDED: return "the motion data ended before the start";
    case TP3_X3_DQ_TEQ: return "realtime and checker do not have the same path";
    case TP3_X3_DQ_LIVENESS: return "no checked path to go on with came in time";
    case TP3_X3_DQ_JUDGE: return "the checker refused a piece of the path or a step";
    case TP3_X3_DQ_AXES: return "the positions of an axis went over a limit of the axis";
    case TP3_X3_DQ_PRODUCER: return "the planner gives out no more motion; the axes stand";
    default: return "unknown request";
    }
}

/* (r1): the six governor-memory stores of tp3_exec_new_epoch (tp3_exec.c:437-439), so a stale brake_active of an earlier governed run can never continue from another origin */
static void x3_gov_forget(void)
{
    ex.gov.brake_active = 0; ex.gov_rev.brake_active = 0;
    ex.gov.pend_valid = 0; ex.gov_rev.pend_valid = 0;
    ex.gov.ref_valid = 0; ex.gov_rev.ref_valid = 0;
}

/* LIMITS AXIS BY AXIS: a second look behind the checker, on the positions that go out. X1 compares no step of a publication with the mark TP3_X1_AXES with V, A and J of a cell. Here speed,
 * acceleration and jerk of every axis come from its last four positions, for every position the stream gives out, also on the way to a stop that is asked for and during it. More than 2 % over a limit
 * raises the FAULT level: the next cycle takes the stored stop, a stop that runs goes on, and the program ends with a message. Fixed work: 27 compares in a cycle of such an epoch; in every other cycle
 * the position is only kept. The limits in force change at rest only (cfg_take) */
#ifndef TP3_OUT_OVER
#define TP3_OUT_OVER 1.02
#endif
static void out_watch(TP_STRUCT *tp, const tpn_vec *d1, long period)
{
    const double T = tp->cycleTime;
    tpn_vec p;
    int i;
    tpnVecFromPose(&p, &tp->currentPos);
    if (out_w.period != period) out_w.n = 0u;
    if (out_w.period != period || out_w.cfg != cfg_epoch || out_w.type != mot_status->planner_type) {
        tpn_axlim ax;
        tp3_axis_limits(eff_v, eff_a, eff_j, mot_status->planner_type, T, &ax);
        for (i = 0; i < TPN_NAX; i++) {
            out_w.b[0][i] = TP3_OUT_OVER * ax.vel[i] * T;
            out_w.b[1][i] = TP3_OUT_OVER * ax.acc[i] * T * T;
            out_w.b[2][i] = TP3_OUT_OVER * ax.jerk[i] * T * T * T;
        }
        out_w.period = period;
        out_w.cfg = cfg_epoch;
        out_w.type = mot_status->planner_type;
    }
    if (x3_drive && x3_drv_kind == TP3_X3_DK_STREAM) out_w.m = 3u;
    else if (out_w.m) out_w.m--;                /* the end of a stop is a HOLD: the last step onto it counts too */
    if (x1.axes_on && out_w.m && out_w.n == 3u) {
        const double *q0 = out_w.p[out_w.h].v, *q1 = out_w.p[(out_w.h + 1u) % 3u].v, *q2 = out_w.p[(out_w.h + 2u) % 3u].v;
        for (i = 0; i < TPN_NAX; i++) {
            const double v = p.v[i] - q0[i], v1 = q0[i] - q1[i], a = v - v1, j = a - (v1 - (q1[i] - q2[i]));
            const double e = 1e-15 * (fabs(ex.x.s * d1->v[i]) + fabs(p.v[i]));      /* each of the four positions is off by up to 1.1e-16 of its size (and of the way), weights 1 3 3 1 */
            if (!(fabs(v) <= out_w.b[0][i] + e && fabs(a) <= out_w.b[1][i] + e && fabs(j) <= out_w.b[2][i] + e)) {
                drv_fault_level = 1;
                if (!x3s.drv_req) x3s.drv_req = TP3_X3_DQ_AXES;     /* the message */
                break;
            }
        }
    }
    out_w.h = (out_w.h + 2u) % 3u;
    out_w.p[out_w.h] = p;
    if (out_w.n < 3u) out_w.n++;
}

/*  (iv): the drive glue. Called once per servo tick after tp3_x3_tick and before tp3_exec_tick, only with x3_drive = 1. It reads X3's ONE drive output (tp3_x3_drive_out), its drive request
 * (tp3_x3_drive_req, read and cleared) and the latch accessor, and it is the ONLY place outside the executor that writes `ex` for the drive (proof P3, scan S-1; C7 (START gate): x3_span_glue, called right after it, adds the two stores ex.span_on and ex.span_v): ex.stream_drive / stream_rest /
 * stream_hold / stream_x, ex.st / faults / fault_why / fault_pending (R-FA) and the six governor-memory stores. Order: the raise, the valid-stop latch, R-FA,
 * the FALLBACK action, the executor inputs, the WAIT hold. The rest used by R-FA is the numeric rest of ex.x as the last tick left it (the glue does not move ex.x). */
static void x3_drive_glue(void)
{
    const tp3_x3_drv *d = tp3_x3_drive_out(&x3s);
    int req = tp3_x3_drive_req(&x3s);
    int stream = d->kind == TP3_X3_DK_STREAM || d->kind == TP3_X3_DK_HOLD;
    int rest = exec_at_rest();                  /* numeric rest and not landing (R-FA) */
    int num_rest = fabs(ex.x.v) <= 1e-12 && fabs(ex.x.a) <= 1e-12;   /* the numeric rest alone (stream_hold, r3 3.1) */

    /* raise the drive FAULT level. (a) an executor-originated fault with a reason of its own (R-26, O-X68-4: never one the glue itself set, TP3_FW_STREAM); (b) X3's request: 1 the
     * supervisor bound, 2 a step refused in WAIT, 3 the stream ended in WAIT without START, 4 the compared table differs after START (C13), 5 the cover wait liveness (C14); one ERR line per epoch, whatever the code. The level is cleared by publish_epoch. */
    if ((ex.fault_pending || ex.st == TP3_FAULT || pose_held) && ex.fault_why != TP3_FW_NONE && ex.fault_why != TP3_FW_STREAM) {
        drv_fault_level = 1;
    }
    /*  C ( C): the producer's terminal word, Seg-I reserved_od287[0] (layout v27 unchanged: a writerless reserved word; ONE writer, the producer, cleared when it attaches,
     * then set only where its -G slot closes for ever: (last job epoch << 32) | (TP3P_AB_* << 8) | 1, tp3_prod.c terminal_word). It is read only when X3 asks nothing this tick,
     * no FAULT level stands, the executor is at rest (exec_at_rest: numeric rest, not landing) and moves stay queued (iseq_done < iseq_next, so S15's iseq_next > iseq_epoch0 holds
     * and plannerFault follows). A permanent word's epoch must be the executor's current one or an earlier one (the high word of X3's xe): an earlier epoch still means no job can run,
     * so a later program is named too, never left waiting. A word with TP3_SEGI_PWORD_SCOPED (a hook refusal, a missing report of a section's end that a Stop may release) counts in its own
     * epoch only: realtime can be in the next one before the producer has cleared it. A released operator cancel never writes the word. Then request 7 takes the existing
     * drive FAULT route below: one ERR line per epoch, FAULT at rest (R-FA), plannerFault (motion aborts, task ends the program). An at-speed executor is never interrupted here: it
     * reaches its rest (the starved stream's stored stop) first. Constant time: one acquire load and six compares a tick, no loop, no print outside the latch. */
    uint64_t pab = 0u;
    if (req == TP3_X3_DQ_NONE && !drv_fault_level && segi && rest && iseq_done < iseq_next) {
        uint64_t w = __atomic_load_n(&segi->reserved_od287[0], __ATOMIC_ACQUIRE);
        if ((w & 1u) != 0u && ((w & TP3_SEGI_PWORD_SCOPED) != 0u ? (w >> 32) == (x3s.xe >> 32) : (w >> 32) <= (x3s.xe >> 32))) {
            pab = w;
            req = TP3_X3_DQ_PRODUCER;
        }
    }
    if (req != TP3_X3_DQ_NONE) {
        drv_fault_level = 1;
        if (!drv_fault_reported) {
            drv_fault_reported = 1;
            /*  A: the same one line per epoch, with the last X2-WAIT step-9 START decision appended: n, the final gate mask, the TABLE-EQ result (-1 not evaluated) and whether
             * it was a cache hit, where the walk ended (TP3_X3_DG_*), the region index, nlook, the regions skipped by the alignment, cmp (1: the two start words below were compared;
             * 0: no comparison was reached and both print 0) and the exact bits of the cell start and the region start;  A: next_s0 = the start word of the region after the
             * compared one (the alignment operand), 0 when there is none or no comparison was reached;  C: pab = the producer word (0 unless request 7) */
            rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: the motion cannot go on: %s (%d). The log of the program, or the terminal, says why. Stop (Esc) clears it. If it comes back at once, start LinuxCNC again\n", x3_req_text(req), req);
            rtapi_print("tp3mod: for a report: cycle %llu gates 0x%x teq %d hit %d at %d k %d nlook %d skip %d cmp %d cell_s0 0x%016llx region_s0 0x%016llx next_s0 0x%016llx pab 0x%llx\n",
                    (unsigned long long)x3s.dg_n, (unsigned)x3s.dg_mask, x3s.dg_teq, x3s.dg_hit, x3s.dg_at, x3s.dg_k, x3s.dg_nlook, x3s.dg_skip, x3s.dg_cmp,
                    (unsigned long long)(x3s.dg_cmp ? x3s.dg_ws0 : 0u), (unsigned long long)(x3s.dg_cmp ? x3s.dg_rs0 : 0u), (unsigned long long)(x3s.dg_cmp ? x3s.dg_ns0 : 0u),
                    (unsigned long long)pab);
        }
    }
    /* a fault-class stop (REFUSE, FAULT, HB, or fault_pending3) is latched and not yet at rest: the executor stops adopting (EX:483) and the stop is played; the WARN is the existing one
     * (the once-latch pending_warned after the exec tick).  / m-6: the reason is set only when there is none, an executor reason is never overwritten. */
    if (tp3_x3_fault_latched(&x3s)) {
        if (x3_enable) tp3_x3_revoke(&x3s, TP3_X3_RV_FAULT);   /* v14: before the executor fault latch */
        ex.fault_pending = 1;
        if (ex.fault_why == TP3_FW_NONE) {
            ex.fault_why = TP3_FW_STREAM;
        }
    }
    /*  / R-FA: X3 is FAULT, or the drive FAULT level is raised, and the executor stands (numerically at rest, not landing): FAULT, once. A FAULT level while the executor moves (a governed
     * live segment) waits for its rest (E8 O-8-2). Never loops: the executor's report is the existing one (plannerFault only for an epoch with moves, S15). */
    if ((x3s.st == TP3_X3_ST_FAULT || drv_fault_level) && rest && ex.st != TP3_FAULT) {
        if (x3_enable) tp3_x3_revoke(&x3s, TP3_X3_RV_FAULT);   /* v14: before the executor FAULT */
        ex.st = TP3_FAULT;
        ex.faults++;
        if (ex.fault_why == TP3_FW_NONE) {
            ex.fault_why = TP3_FW_STREAM;
        }
    }
    /* kind FALLBACK (a no-stop fault, SPEC s.3.5): FAULT at once, at rest or not; the governor's fallback stop runs from ex.x (EX:574). : its edge clears the governor memory. */
    if (d->kind == TP3_X3_DK_FALLBACK) {
        if (x3_drv_kind != TP3_X3_DK_FALLBACK) {
            x3_gov_forget();
            if (x3_fb_edges < 0xffffffffu) {
                x3_fb_edges++;                  /* one FALLBACK edge (the drive kind becomes FALLBACK); X3 counts the residual id of the same exit */
            }
        }
        if (ex.st != TP3_FAULT) {
            if (x3_enable) tp3_x3_revoke(&x3s, TP3_X3_RV_FAULT);   /* v14: before the executor FAULT */
            ex.st = TP3_FAULT;
            ex.faults++;
        }
        if (ex.fault_why == TP3_FW_NONE) {
            ex.fault_why = TP3_FW_STREAM;
        }
    }
    /* the executor's inputs (section 2): STREAM and HOLD are stream-driven (x, v, a from X3's one output; HOLD carries v = a = +0.0 and stream_rest = 1), NONE and FALLBACK are not */
    if (stream) {
        if (!ex.stream_drive) {
            x3_gov_forget();                    /* the edge NONE (or FALLBACK) -> stream-driven */
        }
        ex.stream_drive = 1;
        ex.stream_rest = d->kind == TP3_X3_DK_HOLD;
        ex.stream_x.s = d->x;
        ex.stream_x.v = d->v < 0.0 && d->v >= TP3_X1_VNEG ? 0.0 : d->v;   /* X1 accepts a sample with v in [-1e-9, 0); the executor's tick leaves it in ex.x.v, and tpRunCycle's `ex.x.v < 0.0` branch (backwards into an earlier move) would lower iseq_done at a boundary. In this band the sample is 0: the glue only, so the live path and the executor are unchanged; a NaN or a v below the band passes as before */
        ex.stream_x.a = d->a;
    } else {
        ex.stream_drive = 0;
        ex.stream_rest = 0;
    }
    /* / r3 3.1: the governor is held at rest while X2 waits to START; not released by the governor-side holds of M-10 (they withhold START, the executor stays held) */
    ex.stream_hold = x2s.st == TP3_X2_ST_WAIT && num_rest;
    x3_drv_kind = d->kind;
}

/* C7 / C8 (START gate): the compared span for this tick's executor, the last two writes of the drive before tp3_exec_tick (called right after x3_drive_glue, only with x3_drive = 1): span_on = 1
 * whenever the drive stage runs (in every X2 / X3 state, so a governed forward tick outside a stream is capped and admitted too), span_v = V. With span_on forward travel ends at most at V and the governor admits only advances whose
 * fault stop ends inside it (tp3_exec.c). Both are plain accessors of X3 (constant time, no side effect); the executor never writes them. */
static void x3_span_glue(void)
{
    ex.span_on = tp3_x3_span_on(&x3s);
    ex.span_v = tp3_x3_span(&x3s);
}

/* C15 (START gate): after tp3_exec_tick, x3_drive = 1 only: X - V of this tick, forward with the span on, folded into the epoch's maximum (x3-xv-max, wanted <= 1e-9). Not a number counts
 * as +infinity (DBL_MAX); a negative or zero X - V leaves the maximum as it is (it starts each epoch at 0, publish_epoch).  B: folded only on a tick on which x.s ADVANCED against the
 * previous tick (the invariant is about moving beyond V): an X3 flush (the resume gen-bump flush included) sets V = 0 while the executor rests at x.s, which is not a move. xv_prev_s / xv_prev_ok
 * hold the previous tick's x.s and are reset with the epoch maximum; a NaN x.s or V still counts as +infinity. O(1) */
static void x3_xv_monitor(void)
{
    double s = ex.x.s;
    if (ex.span_on && ex.dir > 0) {
        double xv = s - ex.span_v;
        if (xv != xv) {
            xv_max = DBL_MAX;
        } else if (xv_prev_ok && s > xv_prev_s && xv > xv_max) {
            xv_max = xv;
        }
    }
    xv_prev_s = s;
    xv_prev_ok = s == s;
}

/* C15 / K4 (START gate): the 43 new OUT pins of x3_pins_t (eleven named ones incl. x3-fallback-edges and ex-span-waits ( E) and 32 x3-cnt-NN, ids 56 .. 87), created in the x3_enable block of rtapi_app_main; 0 or the first failing call's code. Setup, not RT */
static int x3_gate_pins_new(void)
{
    _Static_assert(TP3_X3_NCNT_X == 32u, "x3_gate_pins_new: one x3-cnt-NN pin per extension counter id 56 .. 87 (x3_pins_t.cnt_x; D-915: 80 .. 87)");
    int rc;
    rc = hal_pin_new_real(tp3mod_id, HAL_OUT, &x3pp->xv_max, 0.0, "tp3mod.x3-xv-max");
    if (!rc) rc = hal_pin_new_real(tp3mod_id, HAL_OUT, &x3pp->span_v, 0.0, "tp3mod.x3-span-v");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->teq_equal, 0, "tp3mod.x3-teq-equal");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->brake_to_v, 0, "tp3mod.ex-brake-to-v");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->go_refused, 0, "tp3mod.ex-go-refused");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->go_budget_out, 0, "tp3mod.ex-go-budget-out");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->tap_span_waits, 0, "tp3mod.tap-span-waits");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->thread_span_waits, 0, "tp3mod.thread-span-waits");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->follow_cont, 0, "tp3mod.x3-follow-cont");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[0], 0, "tp3mod.x3-cnt-56");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[1], 0, "tp3mod.x3-cnt-57");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[2], 0, "tp3mod.x3-cnt-58");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[3], 0, "tp3mod.x3-cnt-59");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[4], 0, "tp3mod.x3-cnt-60");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[5], 0, "tp3mod.x3-cnt-61");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[6], 0, "tp3mod.x3-cnt-62");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[7], 0, "tp3mod.x3-cnt-63");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[8], 0, "tp3mod.x3-cnt-64");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[9], 0, "tp3mod.x3-cnt-65");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[10], 0, "tp3mod.x3-cnt-66");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[11], 0, "tp3mod.x3-cnt-67");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[12], 0, "tp3mod.x3-cnt-68");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[13], 0, "tp3mod.x3-cnt-69");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[14], 0, "tp3mod.x3-cnt-70");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[15], 0, "tp3mod.x3-cnt-71");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[16], 0, "tp3mod.x3-cnt-72");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[17], 0, "tp3mod.x3-cnt-73");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[18], 0, "tp3mod.x3-cnt-74");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[19], 0, "tp3mod.x3-cnt-75");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[20], 0, "tp3mod.x3-cnt-76");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[21], 0, "tp3mod.x3-cnt-77");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[22], 0, "tp3mod.x3-cnt-78");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[23], 0, "tp3mod.x3-cnt-79");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[24], 0, "tp3mod.x3-cnt-80");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[25], 0, "tp3mod.x3-cnt-81");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[26], 0, "tp3mod.x3-cnt-82");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[27], 0, "tp3mod.x3-cnt-83");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[28], 0, "tp3mod.x3-cnt-84");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[29], 0, "tp3mod.x3-cnt-85");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[30], 0, "tp3mod.x3-cnt-86");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->cnt_x[31], 0, "tp3mod.x3-cnt-87");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->fb_edges, 0, "tp3mod.x3-fallback-edges");
    if (!rc) rc = hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->span_waits, 0, "tp3mod.ex-span-waits");   /* E */
    return rc;
}

/* the feed factor as this module uses it. Stock's rule (tp.c tpCalculateSCurveAccel): a factor <= TP_VEL_EPSILON is feed 0. A pendant that takes 10 % off ten times ends at 1.4e-16, not at 0 */
#define FEED_STAND 1e-6 /* mm/s: the slowest feed a move may be programmed with (tp3planner.c LIM_V_MIN); slower than this no section can end (landing tolerance 5e-10 mm, closing step 1 ms) */
static double net_feed(void)
{
    double s = mot_status->net_feed_scale, most = mot_config->maxFeedScale;
    if (rev_ratio >= 0.0) {                 /* feed per revolution */
        s *= rev_ratio;
        most *= REV_ROOM;
    }
    s = s > most ? most : s;                /* never above the factor the moves are planned for (r->max_feed_scale), as stock (tpGetMaxTargetVel): a script may ask for more than the slider of a window offers */
    return s > 0.0 && s <= TP_VEL_EPSILON ? 0.0 : s;
}
/* may this tick release synced outputs at all? No on a FAULT tick: the executor is in FAULT (carried from an earlier tick, or entered in this one by the drive glue, the executor's own fault paths or
 * the pose check: ex.faults moved since the top of the tick). The raised drive FAULT LEVEL (drv_fault_level) that waits for the rest while a stored stop plays is not a FAULT tick until ex.st is FAULT:
 * only ex.st and the fault counter are read. Stock fires no synced output after a fault (control.c: joint fault -> enabling = 0 -> set_operating_mode -> tpClear): what was not released is discarded
 * with the epoch. Nothing else bars a tick: governed ticks and a stored stop (abort, hold) are motion like any other. Which record has begun is decided behind the executor's step (tpRunCycle) */
static int sync_tick_ok(void)
{
    if (ex.st == TP3_FAULT || ex.faults != faults_top) {
        sync_fault_seen = 1;            /* sticky for the rest of the tick: an abort that reaches rest resets ex.st to IDLE (tp3_exec_new_epoch), the FAULT tick stays a FAULT tick */
    }
    return !sync_fault_seen;
}

/* 1 = a record the motion runs into: it has no start of its own to wait for (at speed, a tap, the index of a thread not yet under way, a checked unsupported row). One that has one is
 * released as the current record, when the motion code lets it start */
static int runs_into(uint64_t r)
{
    tp3_seg const *sn = seg_of(r);
    if (x3_drive && x4_nonstream_row(sn->kind, sn->sync) &&
        (x3s.st != TP3_X3_ST_IDLE || x2s.st == TP3_X2_ST_WAIT || x2s.st == TP3_X2_ST_ACTIVE || x3s.gr_live)) {
        return 0;
    }
    return !sn->atspeed && sn->kind != TP3_IN_TAP && (sn->sync != TC_SYNC_POSITION || (pos_synced && pos_spindle == sn->spindle));
}

/* the release: the outputs-due cursor only moves on, and never on a reverse run; the writer applies what is due (and what an earlier tick's cap left) */
static void outputs_commit(uint64_t due)
{
    if (due > ex.out_due && !(ex.x.v < 0.0)) {
        ex.out_due = due;
    }
    sync_outputs(ex.out_due);
}

/* ---- v15: THE X4 COMMAND REPORT (layout and reader protocol: tp3_split.h tp3_x4_rep /
 * tp3_x4_hist). Written ONCE per tpRunCycle, at its end (after the X3 tick, the exec tick and the counter pins), from motion values of THIS cycle: control.c has already
 * stored net_feed_scale and feed_hold_flags for it before tpRunCycle ( source facts). No HAL pin, no extra clock read, no division, no loop but the bounded
 * stores; the only RT state is the latch below. Nothing in RT reads the block back: it plans nothing and scales nothing (X4 r5.1: RT computes no override scaling). ---- */
static uint64_t x4_ver;                         /* the seqlock version of the report (even when stable) */
static uint64_t x4_n;                           /* report ticks */
static uint64_t x4_count;                       /* the latch count (0 = no valid latch yet); never reused, never wraps */
static uint64_t x4_ltick;                       /* the report tick of the latest latch */
static uint64_t x4_l_net, x4_l_fsf, x4_l_fsr, x4_l_vlim, x4_l_er;   /* the latched tuple (bits; er = enables | route << 8) */
static uint64_t x4_raw_feed, x4_raw_rapid, x4_avail;
static int x4_prev_valid;                       /* the previous cycle was VALID (an invalid -> valid edge is a FRESH latch) */
static int x4_exhausted;                        /* the count reached TP3_X4_LATCH_MAX: invalid for the rest of the mapping (fail closed) */
static uint64_t x4_act_in;                      /* the active move at the TOP of this tpRunCycle: the move whose enables_queued / motionType motion used for this cycle's net_feed_scale
                                                 * (update_status of the previous cycle set them from seg_of(current_iseq)); the exec tick of this cycle may advance iseq_done before the report */

static uint64_t x4_bits(double d)
{
    uint64_t u;
    memcpy(&u, &d, sizeof u);
    return u;
}

static uint32_t x4_cycle_flags;
static uint64_t x4_last_id[9], x4_last_publication;
static int x4_report_due;
enum { X4_REPORT_COST = TP3_X4R_END + 2u + 17u + 10u,
       X4_SPLIT_FLUSH = 21u + 30u };

static int x4_sparse_regime(void)
{
    return x1.scout_enabled && x3_drive && !x3_test && x2s.st == TP3_X2_ST_WAIT &&
        x3s.st == TP3_X3_ST_IDLE && !x3s.held_land_rs;
}
static double x4_cycle_maxfs;
static uint64_t x4_cycle_xe, x4_cycle_cfg;
static int x4_cycle_observed;
static int x4_check_land_parent; /* permission to inspect at most one extra slot in this report */

/*  ( Route 4): at a servo period >= 1 ms the combined feed scale 0 is a realtime hold, as motion's feed hold: X3 latches the certified stored stop in that tick and the X4
 * report reads HOLD, so the first unheld sample is a fresh latch count (the recovery permit). "0" is read as the executor block reads the scale: not > 0. Never while the current record
 * is a spindle-position synchronized move or a rigid tap (stock tp.c: override does not act on them). Below 1 ms nothing changes. O(1), reads only, no state. */
/* the same for every move that may only go slower than the planner can plan (FEED_STAND), whether the factor, the programmed feed times the factor or the speed limit makes it so; a speed limit of 0 stands
 * still as in stock (tp.c tpGetMaxTargetVel: the limit does not act on spindle-position synchronized moves) */
static int feed0_rt_hold(const TP_STRUCT *tp)
{
    const double net = net_feed();
    const int still = !(net > 0.0) || tp->vLimit < FEED_STAND;      /* the hold at every servo period */
    const tp3_seg *sg;
    if (iseq_done >= iseq_next) {
        return still;                               /* nothing queued: a program start with a slider at 0 is held */
    }
    sg = seg_of(iseq_done);
    if (sg->sync == TC_SYNC_POSITION || sg->kind == TP3_IN_TAP || iseq_done == own_rev) {
        return 0;
    }
    return still || (sg->sync == TC_SYNC_NONE && net * sg->vplan < FEED_STAND);
}

static void x4_observe(TP_STRUCT *tp, long period, int feed0_hold)
{
    tp3_x4_blk *b;
    _Atomic uint64_t *w;
    unsigned char en;
    int coord, valid, isnew = 0;
    uint32_t fl = 0u;
    double net, fsf, fsr, maxfs, top;
    uint64_t route, er, nb, fb, rb, vb, act;
    int deferred = x4_report_due;
    x4_report_due = 0;
    x1.sparse_wait = 0;
    x1.full_report = 1;
    x1.ordered_fifo = x3_drive && !x3_test;
    x1.disposition = x1.ordered_fifo && x2_enable && x3_enable && segs ? &segs->disposition : NULL;
    x1.decision = x1.disposition ? &segs->decision : NULL;
    x1.hist = x1.disposition ? &segs->x4.hist : NULL;   /* the value supply of tp3_x1.c's newer-latch test */
    x1.report_ops = deferred ? X4_REPORT_COST + X4_SPLIT_FLUSH : 0u;
    x4_cycle_observed = 0;
    x4_check_land_parent = 0;
    x1.command_valid = x1.moving_zero_valid = 0;
    x1.attempt_stop_cause = 0;
    x1.scout_enabled = x1_enable && x2_enable && x3_enable && x3_drive && segs && segv;
    if (!x1.scout_enabled || !mot_status || !mot_config) {
        if ((x4_last_publication || deferred) && segs) {
            x1.report_ops += 1u;
            atomic_store_explicit(&segs->x4.rep.w[TP3_X4R_BEGIN], 1u, memory_order_release);
        }
        x4_last_publication = 0;
        x4_prev_valid = 0;
        return;
    }
    b = &segs->x4;
    w = b->rep.w;
    if (x4_n >= (1ull << 63) - 1u) {
        x4_exhausted = 1;
        x4_last_publication = 0;
        x1.report_ops += 1u;
        atomic_store_explicit(&w[TP3_X4R_BEGIN], 1u, memory_order_release);
        return;
    }
    coord = mot_status->motion_state == EMCMOT_MOTION_COORD;
    en = coord ? mot_status->enables_queued : mot_status->enables_new;   /* control.c:396-401 */
    route = mot_status->motionType == EMC_MOTION_TYPE_TRAVERSE ? TP3_X4_ROUTE_RAPID : TP3_X4_ROUTE_FEED;
    net = net_feed();
    fsf = (en & FS_ENABLED) ? mot_status->feed_scale : 1.0;              /* control.c:404-411 (recorded components; the authority is net) */
    fsr = (en & FS_ENABLED) ? mot_status->rapid_scale : 1.0;
    maxfs = mot_config->maxFeedScale;
    top = (tp3_isfinite(maxfs) && maxfs >= 1.0) ? maxfs * maxfs : 1.0;  /* feed_scale <= max (command.c) and |adaptive| <= max (control.c:415-420): net <= max^2 */
    if (rev_ratio >= 0.0) top *= REV_ROOM;
    act = x4_act_in;                            /* one move for the whole tuple (see x4_act_in) */
    if (coord) fl |= TP3_X4F_COORD;
    if ((mot_status->feed_hold_flags & 1u) || feed0_hold) fl |= TP3_X4F_HOLD;   /* valid excludes HOLD */
    if (mot_status->feed_hold_flags & 2u) fl |= TP3_X4F_INHIBIT;
    if (tp->pausing) fl |= TP3_X4F_PAUSE;
    if (tp->aborting) fl |= TP3_X4F_ABORT;
    if (tp->reverse_run == TC_DIR_REVERSE) fl |= TP3_X4F_REVERSE;
    if (!(tp3_isfinite(net) && net >= 0.0 && net <= top && tp3_isfinite(top) &&
          tp3_isfinite(maxfs) && maxfs >= 0.0 && tp3_isfinite(fsf) && fsf >= 0.0 &&
          tp3_isfinite(fsr) && fsr >= 0.0 && tp3_isfinite(tp->vLimit) && tp->vLimit >= 0.0))
        fl |= TP3_X4F_DOMAIN;
    const tp3_seg *sg = iseq_done < iseq_next ? seg_of(act) : NULL;
    if (x3s.st == TP3_X3_ST_FAULT || x3s.fault_pending3 || tp3_x3_fault_latched(&x3s) || ex.fault_pending || ex.st == TP3_FAULT)
        x1.attempt_stop_cause = 6;
    else if (x3s.abort_pending || (fl & (TP3_X4F_HOLD | TP3_X4F_INHIBIT | TP3_X4F_PAUSE | TP3_X4F_ABORT)))
        x1.attempt_stop_cause = 5;
    int matched = sg && x4_status_source.queued && x4_status_source.iseq == act &&
        x4_status_source.epoch == ex.epoch && mot_status->heartbeat - x4_status_source.heartbeat == 1u &&
        sg->canon_type == mot_status->motionType && sg->enables == en;
    valid = matched && !ex.fault_pending && ex.st != TP3_FAULT && !x3s.fault_pending3 &&
            !x3s.abort_pending && tp3_x4_credit_period(period) && coord && !(fl & (TP3_X4F_HOLD | TP3_X4F_INHIBIT | TP3_X4F_PAUSE | TP3_X4F_ABORT | TP3_X4F_REVERSE | TP3_X4F_DOMAIN)) &&
            (mot_status->feed_hold_flags == 0u);
    if (valid && x4_count + 1u >= TP3_X4_LATCH_MAX) {
        x4_exhausted = 1;
    }
    if (x4_exhausted) {
        fl |= TP3_X4F_EXHAUSTED;
        valid = 0;
    }
    x4_n++;
    if (valid) {
        nb = x4_bits(net);
        fb = x4_bits(fsf);
        rb = x4_bits(fsr);
        vb = x4_bits(tp->vLimit);       /* 0 = none. It limits what LinuxCNC counts, and no turn of A B C alone (tp3_rprime.h, slide) */
        er = (uint64_t)sg->enables | (route << 8);
        double raw_feed = mot_status->feed_scale, raw_rapid = mot_status->rapid_scale;
        unsigned available = (tp3_isfinite(raw_feed) && raw_feed >= 0.0 && raw_feed <= maxfs) |
            ((tp3_isfinite(raw_rapid) && raw_rapid >= 0.0 && raw_rapid <= maxfs) << 1);
        uint64_t feed = (available & 1u) ? x4_bits(raw_feed) : 0;
        uint64_t rapid = (available & 2u) ? x4_bits(raw_rapid) : 0;
        /* a factor that only goes on changing is taken over once per step of the planner's grid (1 ms), the newest value wins: more of them nobody can use, and the history has to last until the checker has read it. At once: 0, from 0, and
         * everything that is no factor. At 1 ms and slower nothing changes */
        const int step = nb == 0u || x4_l_net == 0u || (x4_n - x4_ltick) * (uint64_t)period + 1000u >= 1000000u;
        /* the tool stands and may go on: that start is made and accepted for the newest command only (recoverable_rest), and a measured factor never stands still. So the value of this command stays until the tool moves; the newest one
         * then acts behind the start, as in motion. It is always one the planner can use: 0 and what is too slow are a hold (feed0_rt_hold), and a hold ends with a new command */
        const int stay = x4_prev_valid && x3s.st == TP3_X3_ST_REST && x3s.stopped.ready && x4_count > x3s.stopped.latch && nb != 0u && x4_l_net != 0u;
        const int skip = period < 125000 && x4_n - x4_ltick < 2u;    /* below 125 us a new velocity limit is taken at most every second cycle, so that 256 of them last at least as long as at 125 us. The factors come once per ms anyway */
        if (!x4_prev_valid || x4_count == 0u || (net > 0.0 && x3s.st == TP3_X3_ST_REST && x3s.stopped.ready && x4_count <= x3s.stopped.latch) || (!stay && !skip && vb != x4_l_vlim) || er != x4_l_er || available != x4_avail ||
            (!stay && step && (nb != x4_l_net || fb != x4_l_fsf || rb != x4_l_fsr || feed != x4_raw_feed || rapid != x4_raw_rapid))) {
            _Atomic uint64_t *e;
            x4_count++;                         /* a fresh latch: the first, after an invalid cycle, at a rest that is restarted (one), or a changed tuple (the value OR the route / enables) */
            x4_ltick = x4_n;
            x4_l_net = nb; x4_l_fsf = fb; x4_l_fsr = rb; x4_l_vlim = vb; x4_l_er = er;
            e = b->hist.e[x4_count % TP3_X4_HIST];   /* the history entry first: a reader never sees a report latch whose entry is not written */
            atomic_store_explicit(&e[TP3_X4H_SEQ], (x4_count << 1) | 1u, memory_order_relaxed);
            atomic_thread_fence(memory_order_release);
            atomic_store_explicit(&e[TP3_X4H_NET], nb, memory_order_relaxed);
            atomic_store_explicit(&e[TP3_X4H_FSF], fb, memory_order_relaxed);
            atomic_store_explicit(&e[TP3_X4H_FSR], rb, memory_order_relaxed);
            atomic_store_explicit(&e[TP3_X4H_VLIM], vb, memory_order_relaxed);
            atomic_store_explicit(&e[TP3_X4H_ER], er, memory_order_relaxed);
            atomic_store_explicit(&e[TP3_X4H_ISEQ], act, memory_order_relaxed);
            atomic_store_explicit(&e[TP3_X4H_COUNT], x4_count, memory_order_relaxed);
            atomic_store_explicit(&e[TP3_X4H_SEQ], x4_count << 1, memory_order_release);
            x4_raw_feed = feed;
            x4_raw_rapid = rapid;
            x4_avail = available;
            e = segs->vector[x4_count % TP3_X4_HIST];
            atomic_store_explicit(e, (x4_count << 1) | 1u, memory_order_relaxed);
            atomic_thread_fence(memory_order_release);
            atomic_store_explicit(e+1, feed, memory_order_relaxed);
            atomic_store_explicit(e+2, rapid, memory_order_relaxed);
            atomic_store_explicit(e+3, 0, memory_order_relaxed); /* stock exports no independent AF sample */
            atomic_store_explicit(e+4, available, memory_order_relaxed);
            atomic_store_explicit(e+5, mot_status->heartbeat, memory_order_relaxed);
            atomic_store_explicit(e+6, act, memory_order_relaxed);
            atomic_store_explicit(e+7, x4_count, memory_order_relaxed);
            atomic_store_explicit(e, x4_count << 1, memory_order_release);
            isnew = 1;
        }
        fl |= TP3_X4F_VALID;
    }
    x4_prev_valid = valid;
    if (isnew) {
        fl |= TP3_X4F_NEW;
        x1.latch_ticks[x4_count % TP3_X1_WAIT_HISTORY] = (uint32_t)x4_n;
    }
    x1.latch = x4_count;
    x1.latch_tick = x4_ltick;
    x1.command_tick = x4_n;
    x1.moving_zero_valid = valid && net == 0.0;
    x1.command_valid = valid && net > 0.0;
    x4_cycle_xe = x1.epoch;
    x4_cycle_cfg = atomic_load_explicit(&segi->lim_cur, memory_order_relaxed);
    x4_cycle_flags = fl;
    x4_cycle_maxfs = maxfs;
    /* 37 report stores, 17 origin stores, nine history stores and a tick
     * store on a new latch. The fixed allowance covers the extra scalar
     * predicates, serial/cursor sources and pose-view validity words. */
    x1.sparse_wait = x4_sparse_regime() && tp3_x4_credit_period(period);
    uint64_t flags = (uint64_t)fl | (x4_l_er << 32);
    if (x1.sparse_wait) flags |= TP3_X4F_SPARSE_WAIT;
    x1.full_report = !x1.sparse_wait || deferred || isnew || !x4_last_publication ||
        x4_last_id[0] != flags || x4_last_id[2] != x4_cycle_xe ||
        x4_last_id[3] != x4_cycle_cfg || x4_last_id[4] != x2s.sid ||
        x4_last_id[5] != x2s.tail_sid || x4_last_id[6] != x2s.proposal.sid ||
        x4_last_id[7] != x2s.started_sid || x4_last_id[8] != (uint64_t)period ||
        (x4_n - x4_last_publication) * (uint64_t)period >= 2000000u;
    /* Front tests, both identity comparisons, deferred flag and history.
     * Full reports pay for their body, shadow and heartbeat here. */
    x1.report_ops += 24u + 45u + 22u + 16u + (isnew ? 23u : 0u);
    if (x1.full_report && !deferred) x1.report_ops += X4_REPORT_COST;
    /* On an observed tick split_out has its own full reservation. */
    if (deferred) x1.report_ops -= X4_SPLIT_FLUSH;
    if (valid && x3s.st == TP3_X3_ST_PLAY && x2s.st == TP3_X2_ST_ACTIVE) {
        x1.report_ops += 8u; /* tail position, physical slot and W4 comparison */
        x4_check_land_parent = x2s.qh == x2s.qt ||
            x4_count > (tp3_x2_slot_of(&x2s, x2s.qt - 1u)->W[4] >> 16);
        if (x4_check_land_parent) x1.report_ops += 32u;
    }
    x4_cycle_observed = 1;
}

/* where piece pc has the axes in this standstill. Worked out once: nothing moves. In every cycle again it took most of what a cycle can do at 62.5 us, and nothing was left for reading the steps that end the standstill */
static const tpn_vec *rest_pose(const tp3_xpiece *pc)
{
    static struct { uint64_t rs, epoch, s, s0, iseq; tpn_vec pose; } was;
    x1.report_ops += 24u; /* the comparison of the key, and what the caller does with nine words */
    if (was.rs != x3s.rest_seq || was.epoch != ex.epoch || was.s != x4_bits(ex.x.s) || was.s0 != x4_bits(pc->s0) || was.iseq != pc->p.iseq) {
        x1.report_ops += 928u; /* one piece evaluation */
        tp3_exec_piece_pose(pc, ex.x.s, &was.pose, NULL);
        was.rs = x3s.rest_seq;
        was.epoch = ex.epoch;
        was.s = x4_bits(ex.x.s);
        was.s0 = x4_bits(pc->s0);
        was.iseq = pc->p.iseq;
    }
    return &was.pose;
}

/* Called after the previous tick wrote the pose and dispatched sync IO.
 * This permission can finish the held job at the saved LAND. It never
 * supplies a command latch for subsequent motion when the queue is empty. */
static uint64_t held_land_pose(TP_STRUCT *tp, long period)
{
    x1.report_ops += 96u; /* identity, heartbeat, executor, effect and final-piece guards */
    if (!tp3_x4_credit_period(period) ||
        !(x4_cycle_flags & TP3_X4F_COORD) || (x4_cycle_flags & (TP3_X4F_ABORT |
        TP3_X4F_REVERSE | TP3_X4F_EXHAUSTED | TP3_X4F_DOMAIN | TP3_X4F_PAUSE |
        TP3_X4F_INHIBIT | TP3_X4F_HOLD)) || mot_status->feed_hold_flags ||
        segi->h.checked_writer != 1u || x3s.ex_epoch != ex.epoch || x4_cycle_xe != x3s.xe || x4_cycle_cfg != x3s.sp.cfg_id ||
        lim_L != x3s.sp.L || cfg_pending || x4_status_source.epoch != ex.epoch ||
        mot_status->heartbeat - x4_status_source.heartbeat != 1u ||
        (iseq_done < iseq_next && !(x4_cycle_flags & TP3_X4F_VALID)) ||
        ex.abort_latched || drv_fault_level || !ex.stream_drive || !ex.stream_rest ||
        x4_bits(ex.x.v) || x4_bits(ex.x.a) || x4_bits(ex.x.s) != x4_bits(x3s.rest_x) ||
        x4_bits(ex.prev_s1) != x4_bits(ex.x.s) || !ex.npc || !iseq_done || sync_lost ||
        ex.seg_done_next != iseq_done || iseq_started < iseq_done ||
        iseq_started - iseq_done > 1u || iseq_started > iseq_next) return 0;
    const tp3_xpiece *last = &ex.pc[(ex.pc_head + ex.npc - 1) % TP3_MAX_PIECES];
    if (last->p.kind == TP3_PIECE_NONE || !last->p.seg_end || last->p.stop_end != 1 ||
        last->s1 != ex.x.s || last->p.iseq > iseq_done - 1u ||
        iseq_done - 1u - last->p.iseq != (uint64_t)last->p.nmid) return 0;
    const tpn_vec *evaluated = rest_pose(last);
    tpn_vec pose;
    tpnVecFromPose(&pose, &tp->currentPos);
    return tp3_exec_pose_ok(evaluated) && !memcmp(&pose, evaluated, sizeof pose) ?
        x3s.held_land_rs : 0;
}

/* Use the executor's rightmost piece with s0 <= x, including its
 * half-open edge convention. The ordered ring permits bounded bisection. */
static void zero_rest_pose(const TP_STRUCT *tp, tp3_x3_exv *view)
{
    int lo = 0, hi = ex.npc;
    x1.report_ops += 64u; /* scalar guards and final slot lookup */
    if (!ex.stream_rest || !ex.stream_drive || ex.epoch != x3s.ex_epoch ||
        x4_bits(ex.x.s) != x4_bits(x3s.rest_x) || x4_bits(ex.x.v) || x4_bits(ex.x.a) ||
        pose_held || sync_lost || ex.seg_done_next != iseq_done ||
        hi < 1 || hi > TP3_MAX_PIECES) return;
    while (lo < hi) {
        x1.report_ops += 12u; /* one bisection and physical piece lookup */
        int mid = lo + (hi - lo) / 2;
        if (ex.pc[(ex.pc_head + mid) % TP3_MAX_PIECES].s0 <= ex.x.s) lo = mid + 1;
        else hi = mid;
    }
    if (!lo) return;
    const tp3_xpiece *pc = &ex.pc[(ex.pc_head + lo - 1) % TP3_MAX_PIECES];
    if (pc->p.kind == TP3_PIECE_NONE || ex.x.s > pc->s1) return;
    const tpn_vec *evaluated = rest_pose(pc);
    tpn_vec actual;
    tpnVecFromPose(&actual, &tp->currentPos);
    _Static_assert(sizeof actual == sizeof view->zero_pose, "nine-axis rest pose");
    if (!tp3_exec_pose_ok(&actual) || memcmp(&actual, evaluated, sizeof actual)) return;
    memcpy(view->zero_pose, &actual, sizeof actual);
    view->zero_pose_rs = x3s.rest_seq;
}

static void x4_report(long period)
{
    if (!x1_enable || !x4_cycle_observed) return;
    tp3_x4_blk *b = &segs->x4;
    _Atomic uint64_t *w = b->rep.w;
    uint32_t fl = x4_cycle_flags;
    double maxfs = x4_cycle_maxfs;
    int valid;
    uint64_t act = x4_act_in, cfg, st;
    uint64_t xe = x1_enable ? x1.epoch : 0u;
    cfg = atomic_load_explicit(&segi->lim_cur, memory_order_relaxed);
    if (xe != x4_cycle_xe || cfg != x4_cycle_cfg || ex.fault_pending || ex.st == TP3_FAULT ||
        x3s.fault_pending3 || x3s.abort_pending) {
        fl &= ~(TP3_X4F_VALID | TP3_X4F_NEW);
        x4_prev_valid = 0;
        x1.command_valid = x1.moving_zero_valid = 0;
    x1.attempt_stop_cause = 0;
    }
    if ((fl & TP3_X4F_ABORT) && refusal.state == REF_ABORTING && refusal.receipt_eligible && refusal.xe == xe)
        fl |= TP3_X4F_REFUSAL_ABORT;
    valid = (fl & TP3_X4F_VALID) != 0;
    uint64_t parent_serial = 0;
    if (valid && x2s.takeover_ok && x3s.st == TP3_X3_ST_PLAY && x2s.st == TP3_X2_ST_ACTIVE)
        fl |= (x4_l_net << 1) == 0 ? TP3_X4F_ZERO_PLAY_TIME : TP3_X4F_PLAY_TIME;
    st = (x2_enable ? (uint64_t)(unsigned)x2s.st : 0u) |
        ((x3_enable ? (uint64_t)(unsigned)x3s.st : 0u) << 8) |
        ((uint64_t)(x3_drive != 0) << 16);
    {
        _Atomic uint64_t *o = b->origins.e[x4_n % TP3_X4_HIST];
        const tp3_x2_slot *parent = 0;
        if (valid && x3_drive && x3_enable && x2_enable && x2s.takeover_ok &&
            x2s.st == TP3_X2_ST_ACTIVE && x3s.st == TP3_X3_ST_PLAY &&
            !x2s.closed && x2s.qt != x2s.qh) {
            const tp3_x2_slot *s = tp3_x2_slot_of(&x2s, x2s.qt - 1u);
            /* A submitted terminal is immutable. Its immediately preceding
             * resident STEP can still be the authority of a future seam. */
            if (x4_check_land_parent && (s->m.flags & TP3_X1_F_LAND) &&
                x4_count > (s->W[4] >> 16) && x2s.qt - x2s.qh > 1u &&
                s->m.sid == x2s.tail_sid && s->W[1] == xe) {
                const tp3_x2_slot *prev = tp3_x2_slot_of(&x2s, x2s.qt - 2u);
                if (prev->W[0] + 1u == s->W[0] && prev->W[3] + 1u == s->W[3] &&
                    prev->W[2] == s->W[2] && prev->W[4] == s->W[4] &&
                    prev->W[TP3_X1_W_PUB] == s->W[TP3_X1_W_PUB]) s = prev;
            }
            if (s->W[3] > x2s.takeover_next && s->m.sid == x2s.tail_sid &&
                s->m.sid == s->W[2] && s->W[1] == xe && s->m.epoch == xe &&
                s->W[TP3_X1_W_CFG] == cfg && s->W[TP3_X1_W_JOB] &&
                !(s->m.flags & (TP3_X1_F_HEAD | TP3_X1_F_LAND | TP3_X1_F_ZERO_END | TP3_X1_F_INTERNAL_STOP)))
                parent = s;
        }
        if (valid && x3_drive && x2_enable && x2s.st == TP3_X2_ST_WAIT && x2s.qh != x2s.qt) {
            const tp3_x2_slot *h = tp3_x2_slot_of(&x2s, x2s.qh);
            if ((h->m.flags & TP3_X1_F_HEAD) && h->m.epoch == xe &&
                h->W[1] == xe && h->m.sid == x2s.sid && h->W[2] == x2s.sid &&
                h->W[TP3_X1_W_CFG] == cfg && h->W[TP3_X1_W_JOB]) parent = h;
        }
        if (x3s.st == TP3_X3_ST_REST && x3s.stopped.ready && x2s.st == TP3_X2_ST_ACTIVE &&
            x2s.sid == x3s.stopped.sid && x2s.tail_sid == x3s.stopped.sid &&
            x3s.stopped.xe == xe && x3s.stopped.cfg == cfg && !x3s.abort_pending &&
            !x3s.fault_pending3 && !x3s.drv_req && !ex.fault_pending && ex.st != TP3_FAULT)
            fl |= TP3_X4F_REST_STOPPED;
        int rest_origin = valid && x3s.st == TP3_X3_ST_REST && x3s.stopped.ready &&
            x3s.lat_slot &&
            x3s.stopped.xe == xe && x3s.stopped.cfg == cfg && x3s.stopped.rs == x3s.rest_seq &&
            x3s.stopped.pos == x4_bits(ex.x.s) && !x4_bits(ex.x.v) && !x4_bits(ex.x.a) &&
            x3s.stopped.move == act && iseq_done == act && x3s.stopped.effects == iseq_started &&
            (x2s.st == TP3_X2_ST_NOSTREAM || x2s.st == TP3_X2_ST_WAIT);
        int following = x3s.st == TP3_X3_ST_FOLLOW && x3s.lat_valid &&
            !x3s.lat_bad && x3s.lat_slot && x3s.smp_valid && x3s.ftau >= 0 &&
            x3s.lat_slot == &x3s.lat_copy && x3s.fk < x3s.lat_n2 &&
            (x3s.lat_cls == TP3_X3_C_HOLD || x3s.lat_cls == TP3_X3_C_PAUSE) &&
            x3s.lat_slot->m.epoch == xe && x3s.lat_slot->W[TP3_X1_W_CFG] == cfg &&
            x3s.lat_sid == x3s.lat_slot->m.sid && !tp3_x3_fault_latched(&x3s) &&
            !x3s.abort_pending && !x3s.ffault && !drv_fault_level &&
            !ex.fault_pending && ex.st != TP3_FAULT && !(fl & TP3_X4F_ABORT);
        double piece_end = 0.0;
        if (following) {
            fl |= TP3_X4F_STOP_PROGRESS;
            parent = x3s.lat_slot;
            unsigned hword = TP3_X1_HDRW + 2u * (x3s.lat_n1 + x3s.fk) + 1u;
            double h;
            memcpy(&h, &parent->W[hword], sizeof h);
            piece_end = x3s.facc + h;
        }
        int recovery = rest_origin && x3s.stopped.permitted && x1.command_valid;
        int stopped_sample = recovery || (rest_origin && (x4_l_net << 1) == 0);
        if (stopped_sample) {
            fl |= recovery ? TP3_X4F_REST_READY : TP3_X4F_REST_ZERO;
            parent = x3s.lat_slot;
        }
        if (x4_sparse_regime() && tp3_x4_credit_period(period)) fl |= TP3_X4F_SPARSE_WAIT;
        uint64_t id[9] = {(uint64_t)fl | (x4_l_er << 32), st, xe, cfg,
                          x2s.sid, x2s.tail_sid, x2s.proposal.sid,
                          x2s.started_sid, (uint64_t)period};
        if (!x1.full_report) {
            /* Expire the original claim slot on the same 256-tick clock
             * even when this tick supplies no new claimable origin. */
            atomic_store_explicit(&o[TP3_X4O_SEQ], 1u, memory_order_release);
            x4_report_due = memcmp(id, x4_last_id, sizeof id) != 0;
            return;
        }
        memcpy(x4_last_id, id, sizeof id);
        x4_last_publication = x4_n;
        if (parent) parent_serial = parent->W[0];
        atomic_store_explicit(&o[TP3_X4O_SEQ], (x4_n << 1) | 1u, memory_order_relaxed);
        atomic_thread_fence(memory_order_release);
        atomic_store_explicit(&o[TP3_X4O_TICK], x4_n, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_XE], xe, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_CFG], cfg, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_LATCH], x4_count, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_ACT], act, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_FLAGS], (uint64_t)fl | (x4_l_er << 32), memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_ST], st, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_PARENT], parent ? parent->m.sid : 0u, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_G], parent ? parent->W[3] : 0u, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_HASH], parent ? parent->W[11] : 0u, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_X], stopped_sample ? x3s.stopped.pos : parent ? x4_bits(parent->m.end[0]) : 0u, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_V], following ? (uint64_t)x3s.ftau : stopped_sample ? x3s.stopped.effects : parent ? x4_bits(parent->m.end[1]) : 0u, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_A], following ? x4_bits(piece_end) : stopped_sample ? x3s.stopped.rs : parent ? x4_bits(parent->m.end[2]) : 0u, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_JOB], parent ? parent->W[TP3_X1_W_JOB] : 0u, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_W4], parent ? parent->W[4] : 0u, memory_order_relaxed);
        atomic_store_explicit(&o[TP3_X4O_SEQ], x4_n << 1, memory_order_release);
    }
    atomic_store_explicit(&w[TP3_X4R_BEGIN], x4_ver + 1u, memory_order_relaxed);   /* odd: writing */
    atomic_thread_fence(memory_order_release);
    atomic_store_explicit(&w[TP3_X4R_TICK], x4_n, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_VCONS], atomic_load_explicit(&segv->steps.cons, memory_order_relaxed), memory_order_relaxed);   /* RT's own word */
    atomic_store_explicit(&w[TP3_X4R_VPROD], atomic_load_explicit(&segv->steps.prod, memory_order_acquire), memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_PLAY_SID], x2_enable ? x2s.sid : 0u, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_PLAY_ST], st, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_LATCH], x4_count, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_LATCH_TICK], x4_ltick, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_NET], x4_l_net, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_FSF], x4_l_fsf, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_FSR], x4_l_fsr, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_VLIM], x4_l_vlim, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_FLAGS], (uint64_t)fl | (x4_l_er << 32), memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_ACT_ISEQ], act, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_XE], xe, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_CFG], cfg, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_PLAY_G], (x2_enable && x2s.qt != x2s.qh) ? tp3_x2_slot_of(&x2s, x2s.qh)->W[3] : 0u, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_PERIOD], (uint64_t)period, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_MAXFS], x4_bits(maxfs), memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_TAIL_SID], x2_enable ? x2s.tail_sid : 0u, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_PENDING_SID], x2_enable ? x2s.proposal.sid : 0u, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_PENDING_G], x2_enable && x2s.proposal.sid ? x2s.proposal.g : 0u, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_PARENT_SERIAL], parent_serial, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_CPROD], atomic_load_explicit(&((tp3_seg_c *)segc_mem)->steps.prod,
        memory_order_acquire), memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_FLIGHT], x1.ph != TP3_X1_IDLE ? x1.idx + 1u : 0u, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_RATE], (uint32_t)x1_rate, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_HCNT], (fl & (TP3_X4F_PLAY_TIME | TP3_X4F_ZERO_PLAY_TIME)) ?
                          x3s.play_sample_ns : x4_count, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_SCOUT], x1.scout, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_SCOUT_PROD], x1.scout_prod, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_SCOUT_XE], x1.scout_enabled ? x1.scout_xe : 0u, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_DEPTH], x2_enable ? x2s.qt - x2s.qh : 0u, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_SCOUT_START], x1.scout_start, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_SCOUT_HEAD_MASK], x1.scout_head_mask, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_STARTED_SID], x2s.started_sid, memory_order_relaxed);
    atomic_store_explicit(&w[TP3_X4R_FD_OVERFLOW], x1.fd_overflow, memory_order_relaxed);
    x4_ver += 2u;
    atomic_store_explicit(&w[TP3_X4R_END], x4_ver, memory_order_release);
    atomic_store_explicit(&w[TP3_X4R_BEGIN], x4_ver, memory_order_release);
}

/* adaptive feed is admitted forward only, and only with checked steps: feed changes, feed 0 and Pause act inside a running section */
static int x4_af_admitted(void)
{
    return x3_drive && segs != 0;
}

/* A REALTIME CYCLE OVER ITS LIMIT counts only while the machine moves: at the start, switched off or at rest a long cycle hurts nobody. When the machine stands again one line says how many there were. With
 * cycle-limit-stops the next cycle raises a fault: the stored stop is played and the program ends. cycle-limit-ns 0: no cycle is judged */
static rtapi_s32 over_n, over_said;     /* so many so far, and at the last line */
static long long over_max, over_limit;  /* the longest since that line, and the limit it was over */
static long long longest;               /* the longest of all while the machine moved */
static int over_now;                    /* the last cycle was one */
static int over_moves;                  /* the machine moved before this cycle's step */
static void cycle_limit(long long ns)
{
    const int limit = hal_get_si32(pins->cycle_limit);
    if (over_moves || !exec_at_rest() || tap.state != TP3_TAP_IDLE) {
        if (ns > longest) {
            longest = ns;
            TP3_PIN_SET(pins->cycle_longest, (rtapi_s32)ns);
        }
        if (limit > 0 && ns > limit && over_n < 0x7fffffff) {
            over_n++;
            over_now = 1;
            if (ns > over_max) {
                over_max = ns;
                over_limit = limit;
            }
            TP3_PIN_SET(pins->cycles_over, over_n);
        }
    } else if (over_n != over_said && iseq_done == iseq_next) {
        rtapi_print_msg(RTAPI_MSG_WARN, "tp3mod: %d realtime cycles took longer than %lld ns while the machine moved, the longest %lld ns\n", (int)(over_n - over_said), over_limit, over_max);
        over_said = over_n;
        over_max = 0;
    }
}

int tpRunCycle(TP_STRUCT * tp, long period)
{
    if (!tp || !segi) {
        return -1;
    }
    if (refusal.state == REF_RETURNED || (refusal.state == REF_ABORTING &&
        (refusal.owner != tp || refusal.tick != x2s.n)))
        refusal.state = REF_NONE;  /* caller did not take the stock abort */
    if (!period_run_seen || period != period_seen) {   /* C1: the configured trajectory period against the real one; (closures): the first call is always judged */
        period_run_seen = 1;
        period_seen = period;
        /* (closures): a real period of 0 or above TP3_PERIOD_SERVO_MAX is judged (BAD) whatever the configured one; a valid period is judged only when it differs from the configured one, as before */
        if (period_state == TP3_PERIOD_OK && (period < 1 || period > (long)TP3_PERIOD_SERVO_MAX || (period_traj > 0 && period_traj != (long long)period))) {
            period_judge((long long)period);
            if (period_state != TP3_PERIOD_OK) {
                period_report();
            }
        }
    }
    long long t_cycle0 = rtapi_get_time();
    long long t_xb0 = t_cycle0, t_xb1 = t_cycle0;   /* the X block's clock window; both stay t_cycle0 on a tick without the X block (pre-ns and xblock-ns then read 0) */
    tp3_x1_diag_tick_ns = tp3_x1_diag_commit_ns = 0;   /* zeroed every tick, so a tick without X1 work reports 0 on tp3mod.x1-ns / tp3mod.commit-ns, never a stale value */
    tp3_x1_diag_commit_n = 0u;
    publish_epoch();
    rev_ratio = -1.0;
    if (mot_status) {
        const tp3_seg *rs = iseq_done < iseq_next && seg_of(iseq_done)->per > 0.0 && iseq_done != own_rev ? seg_of(iseq_done) : NULL;     /* the move whose factor motion has stored for this cycle (x4_act_in) */
        rev_watch(rs ? rs->spindle : spin.spindle, period);
        if (rs) {       /* the tool that waits for "at speed" begins with the commanded speed */
            const int waits = rs->atspeed && iseq_done >= iseq_started && !spindles_at_speed();
            rev_ratio = (waits ? rev_commanded(&mot_status->spindle_status[rs->spindle], mot_status->carte_pos_cmd.tran.x) : spin.soon) * rs->per;
            if (!tp3_isfinite(rev_ratio)) rev_ratio = 0.0;
        }
    }
    if (x1_enable && diag) {                    /* X1 test hook: a rising edge of x1-epoch-bump starts a new epoch at the next tick */
        int bump = hal_get_bool(x1p->bump) ? 1 : 0;
        if (bump && !x1_bump_last) {
            if (x3_drive) {                     /* with the drive the executor is never reset from a hook; the edge is only counted (no pin, no print) */
                x3_bump_ignored++;
            } else {
                new_epoch_now(tp);
            }
        }
        x1_bump_last = bump;
    }

    /* target of the governor: the executing move's feed times the net
     * feed scale (feed or rapid override, |adaptive feed|, feed hold and
     * inhibit), capped by the max velocity slider, negative in a reverse
     * run; pause and abort stop it. The feed of the pieces ahead lowers
     * the target in time (P3.7, target only) */
    tp3_inputs in;
    memset(&in, 0, sizeof(in));
    /* C5 (E6-06): at idle -- every record run to its end, at rest, no landing, no tap, not aborting, no FAULT to keep --
     * a path parameter far from 0 restarts there: a new epoch (the worker holds nothing; it resets on the epoch) */
    if (iseq_next == iseq_done && ex.x.v == 0.0 && ex.x.a == 0.0 && !ex.land_active && tap.state == TP3_TAP_IDLE
            && !tp->aborting && ex.st != TP3_FAULT && !ex.fault_pending && fabs(ex.x.s) > TP3_S_REBASE) {
        new_epoch_now(tp);
    }
    if (!eff_valid && axis_vel && axis_acc && axis_jerk && iseq_next == iseq_done) {
        cfg_take();                             /* S0: the first configuration epoch at the first cycle, at rest, so that the checker has a limit block before the first move (the stream's HEAD and cells are sealed before any move is queued) */
    }
    if (eff_valid) {
        int c = cfg_compare();
        int idle = iseq_next == iseq_done && ex.x.v == 0.0 && ex.x.a == 0.0 && !ex.land_active;
        if (c == 0) {
            cfg_pending = 0;
            cfg_reported = 0;
        } else if (idle) {
            if (again.more > 0 && limit_gone()) {
                again_ends(tp, "a limit is 0 now");
            }
            cfg_take();
            rtapi_print_msg(RTAPI_MSG_INFO, "tp3mod: configuration epoch %d: the requested limits are in effect\n",
                            cfg_epoch);
        } else if (c == 1) {
            cfg_pending = 1;
            if (!cfg_reported) {
                cfg_reported = 1;
                rtapi_print_msg(RTAPI_MSG_WARN, "tp3mod: higher limits count as soon as the machine stands and no move "
                                "waits; until then the motion keeps the limits it was planned with\n");
            }
        } else if (cfg_pending != 2 && !(x3_drive && (pos_synced || tap.state != TP3_TAP_IDLE))) {      /* also when a raised limit still waits. A thread and a tap run to their end first */
            cfg_pending = 2;
            cfg_reported = 1;
            if (again.on == 1) {
                /* the axes stop already: the lowest one counts, it is read when they stand */
            } else if (x3_drive && iseq_done < iseq_next && !tp->aborting && tp->reverse_run != TC_DIR_REVERSE && ex.st != TP3_FAULT && !ex.fault_pending && !drv_fault_level && !pose_held) {
                if (!again.on) {                /* else the moves of the last change are still going over: it begins anew, with all that are left */
                    again.last = atomic_load_explicit(&segi->end_iseq, memory_order_relaxed) == iseq_next;
                }
                again.on = 1;
                again.faults = ex.faults;
                again.stops = x3s.cnt[TP3_X3_C_TRIG_ABORT];
                tp->aborting = 1;
                if (!again.told) {
                    again.told = 1;
                    rtapi_print_msg(RTAPI_MSG_WARN, "tp3mod: a limit was lowered while moves were running or waiting. The axes stop on the path; "
                                    "what is left is calculated again with the new limit, then the program goes on\n");
                }
            } else {
                tp->aborting = 1;
                mot_status->plannerFault = 1;   /* the queue goes with this stop: the program ends too, else its next line would start from here */
                rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: a limit was lowered while moves were running or waiting. "
                                "They were planned with the higher one, so the axes stop now "
                                "and the program ends; the new limit counts from there\n");
            }
        }
    }
    if (kins_state == KINS_OK && mot_status && kins_type != mot_status->switchkins_type && !kins_stopping) {
        kins_stopping = 1;
        tp->aborting = 1;
        if (iseq_done < iseq_next || again.more > 0) mot_status->plannerFault = 1;      /* what is left means another path now */
        again_drop();
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: the kinematics type changed (%d to %d) while moves were "
                        "running or waiting: the axes stop and the program ends\n", kins_type,
                        mot_status->switchkins_type);
    }
    if (ex.st == TP3_FAULT && ex.fault_why == TP3_FW_HEARTBEAT && iseq_next == iseq_epoch0 && ex.hb_age == 0) {
        tp->aborting = 1;       /* the planner beats again and nothing was queued: the fault has no cause left and ends as by Stop, else the next program would stand (tpIsDone) */
    }
    if (again.on == 2) {
        again_hand(tp);                         /* behind the look at the limits: a move never goes over with one that is out of date */
    }
    again.pending = ex.fault_pending;
    if (again.on == 1) {                        /* where the axes come to stand: when they do, the pieces of the path are gone. The executor counts a rounding to the move behind the corner, from its first point on */
        const tp3_xpiece *rq = tp3_exec_piece_at(&ex, ex.x.s);
        again.front = rq && rq->corner && ex.x.s < 0.5 * (rq->s0 + rq->s1) ? rq->p.iseq : 0u;
    }
    in.pause = tp->pausing;
    in.abort = tp->aborting;
    int rev = tp->reverse_run == TC_DIR_REVERSE;
    double vt = 0.0;
    uint64_t cur = current_iseq();
    int gov_hold = 0;                           /* X3Ki: the block-local `hold` below, hoisted for the view's gov_wait; read only behind `if (x3_drive)` */
    int sync_cur = 0;                           /* the block below ran: the current record is iseq_done, and sync_hold says whether its own start conditions are unmet */
    int sync_hold = 0;
    int tap_began = 0;                          /* the tap left IDLE this tick: its outputs are due now, whatever `hold` says for the rest of its life */
    /* R-1: while the output is held the tool stands: no move starts (synced outputs, spindle waits, the index, a tap or a
     * thread), whatever the stop law does with s */
    if (iseq_done < iseq_next && !pose_held) {
        tp3_seg *sg = seg_of(cur);
        double scale = net_feed();
        if (!(scale > 0.0)) {
            scale = 0.0;
        }
        /* the piece's feed: a blend takes the lower feed of its two moves */
        const tp3_xpiece *qf = tp3_exec_piece_dir(&ex, ex.x.s, rev ? -1 : 1);
        double feed = qf && qf->p.kind != TP3_PIECE_NONE && qf->p.feed > 0.0 && (rev || ex.x.s < qf->s1)
            ? qf->p.feed : sg->vel;
        spindle_status_t *sp = &mot_status->spindle_status[sg->spindle];
        if (pos_synced && pos_spindle != sg->spindle) pos_synced = 0;           /* a thread behind one on another spindle waits for the index of its own */
        const int follows = cur == own_rev;
        if (sg->sync == TC_SYNC_VELOCITY || follows) {
            feed = rev_measured(sg->spindle, period) * (follows ? sg->vel * sg->per : sg->upr);   /* G95: per revolution of the measured spindle */
        }
        vt = tp3_ovr_mul(feed, scale);          /* never above the exact feed x override */
        if (vt > tp->vLimit && (tp->vLimit > 0.0 || (sg->sync != TC_SYNC_POSITION && sg->kind != TP3_IN_TAP))) {
            vt = tp->vLimit;                    /* 0 stands still */
        }
        in.feed_caps = !follows;                /* its feed word is that of the commanded speed, the spindle can be faster */
        in.feed_scale = scale;
        int hold = 0;
        /* Even before X3 runs, a checked unsupported row cannot arm
         * a spindle index, dispatch tap motion, or consume its IO. */
        if (x3_drive && (follows || x4_nonstream_row(sg->kind, sg->sync)) &&
            (x3s.st != TP3_X3_ST_IDLE || x2s.st == TP3_X2_ST_WAIT ||
             x2s.st == TP3_X2_ST_ACTIVE || x3s.gr_live)) {
            hold = 1;
        } else if (sg->kind == TP3_IN_TAP) {
            /* rigid tap: s stays on the tap piece's start while the tap
             * mode moves the tool; it starts from rest there on the index */
            hold = 1;
            in.feed_caps = 0;
            if (tap.state == TP3_TAP_IDLE && !rev && exec_at_rest() && !in.abort && !ex.fault_pending && ex.st != TP3_FAULT) {    /* no new tap under a Stop or a fault: its outputs and spindle would go out for a queue that is being dropped */
                const tp3_xpiece *qt = tp3_exec_piece_at(&ex, ex.x.s);
                if (qt && qt->p.kind == TP3_PIECE_TAP && ex.x.s == qt->s0 && tap_gate_open(qt) && thread_start(tp, sg)) {   /* C11 (START gate): the tap waits at rest, counted, until V covers its whole piece; the gate is before thread_start so a wait arms no index */
                    int i;
                    double V = 0.0, A = 0.0, J = 0.0;
                    for (i = 0; i < ex.nlook && ex.look[i].s0 <= ex.x.s; i++) {
                        V = ex.look[i].V;
                        A = ex.look[i].A;
                        J = ex.look[i].J;
                    }
                    tap_line = qt->p.geom;
                    tap_spindle = sg->spindle;
                    tap_scale = sg->tap_scale;
                    tap_reported = 0;
                    tp3_tap_start(&tap, qt->p.geom.L, sg->upr, sp->direction < 0 ? -1.0 : 1.0, V, A, J,
                            sp->spindleRevs, sp->spindleSpeedIn);
                    pos_synced = 1;
                    tap_began = 1;
                }
            }
        } else if (sg->sync == TC_SYNC_POSITION && !rev) {
            /* a thread starts from rest (the planner stops before it) on
             * the index; then the executor's law follows the spindle.
             * Pause and override do not apply (stock); feed hold and
             * inhibit act on the move after it: never mid-thread */
            if (!pos_synced) {
                pos_synced = thread_gate_open() && thread_start(tp, sg);   /* C12 (START gate): thread_gate_open is 1 with x3_drive = 0 (thread_start as before); else the thread starts only once V covers its synced span, a wait consumes nothing */
            }
            if (pos_synced) {
                in.feed_caps = 0;       /* the feed of the moves after it must not slow the thread */
                in.sync_mode = 2;
                in.spindle_revs = spindle_signed(sg->spindle, sp->spindleRevs);
                in.spindle_speed = spindle_signed(sg->spindle, sp->spindleSpeedIn);
                in.upr = sg->upr;
                in.angle = sg->angle;
            } else {
                hold = 1;
            }
        } else if (sg->atspeed && cur >= iseq_started && !spindles_at_speed()) {
            /* a move that needs the spindle at speed starts only then */
            tp->spindle.waiting_for_atspeed = sg->id;
            hold = 1;
        } else {
            tp->spindle.waiting_for_atspeed = MOTION_INVALID_ID;
            if (follows) {
                in.sync_mode = 1;
                in.spindle_revs = sp->spindleRevs;
                in.spindle_speed = sp->spindleSpeedIn;
                in.upr = sg->vel * sg->per;
            }
        }
        if (sg->sync != TC_SYNC_POSITION) {
            pos_synced = 0;             /* stock: a move that is not a thread ends the sync */
        }
        if (pos_synced) pos_spindle = sg->spindle;
        in.sync_keep = pos_synced && sg->kind != TP3_IN_TAP;     /* M6; a tap counts from an index of its own */
        if (x3_drive) {
            gov_hold = hold;
        }
        if (hold) {
            vt = 0.0;
        }
        sync_cur = 1;                           /* the dispatch is below, after the stream-hold glue and before the exec tick (it needs the tick's execution decision) */
        sync_hold = hold && !tap_began;
        /* a thread or tap whose spindle needs more speed than its
         * moves allow. The way the spindle asks for (from its count, as stock)
         * less the way this move allows (its own top speed, with
         * TP3_SYNC_OVERRUN_MARGIN), added up cycle by cycle, never below 0: a
         * fast move does not pay for a slow one, a slow corner in a thread is
         * no overrun. Above 0 for TP_SYNC_OVERRUN_WINDOW: report once per move
         * (motion aborts).  While an index is pending the encoder may reset
         * the count: no balance */
        if (pos_synced && !sp->spindle_index_enable) {
            const double turn = sp->spindleRevs - overrun_revs, dir = sg->kind == TP3_IN_TAP ? tap.ev : sp->direction;
            const double way = overrun_way + (dir < 0.0 ? -turn : turn) * sg->upr - sg->vmax * TP3_SYNC_OVERRUN_MARGIN * tp->cycleTime;
            if (overrun_spindle == sg->spindle && way > 0.0 && tp3_isfinite(way)) {
                overrun_way = way;
                overrun_cycles++;
                if (overrun_cycles * tp->cycleTime >= TP_SYNC_OVERRUN_WINDOW && overrun_iseq != cur) {
                    mot_status->syncOverrunSpindle = sg->spindle + 1;
                    mot_status->syncOverrunError = way / (overrun_cycles * tp->cycleTime);
                    overrun_iseq = cur;
                }
            } else {
                overrun_way = 0.0;
                overrun_cycles = 0;
            }
            overrun_spindle = sg->spindle;
            overrun_revs = sp->spindleRevs;
        } else {
            overrun_spindle = -1;
        }
    }
    in.v_target = rev ? -vt : vt;
    reverse_floor(&in);
    if (tap.state != TP3_TAP_IDLE) {
        /* P3.8c: the tap follows its spindle; it commands the spindle's
         * reversals (as stock), and an abort waits until it stands */
        spindle_status_t *spt = &mot_status->spindle_status[tap_spindle];
        int cmd = tp3_tap_cycle(&tap, spt->spindleRevs, tp->aborting, tp->cycleTime);
        if (cmd == TP3_TAP_REVERSE && !pose_held) {         /* R-1: no spindle command for a tap that stands */
            spt->speed *= -tap_scale;
        } else if (cmd == TP3_TAP_FORWARD && !pose_held) {
            spt->speed *= -1.0 / tap_scale;
        }
        if (tap.state != TP3_TAP_DONE && tap.state != TP3_TAP_HALTED) {
            in.abort = 0;
        }
        if (tap.state == TP3_TAP_HALTED && tap.halt_why >= 2 && tap.halt_why <= 3 && !tap_reported) {   /* 4: the pose FAULT says it */
            if (tap.halt_why == 2) {
                rtapi_print_msg(RTAPI_MSG_ERR,
                        "tp3mod: rigid tapping stopped: the spindle would take the tool more than %g past an end of the move. Stop (Esc) clears it\n",
                        tap.over);
            } else {
                rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: rigid tapping stopped: the spindle position is not a number. Stop (Esc) clears it\n");
            }
            mot_status->plannerFault = 1;   /* S15: only an abort recovers: motion aborts, task aborts the program */
            tap_reported = 1;
        }
    }

    const int feed0_hold = feed0_rt_hold(tp);   /* one value per tick for the report and for X3 */
    if (x1_enable) {
        x4_act_in = current_iseq();
        x4_observe(tp, period, feed0_hold);
    }
    uint64_t epoch_before = ex.epoch;
    faults_top = ex.faults;             /* the FAULT entries of this tick are the ones counted after this line (sync_tick_ok) */
    sync_fault_seen = 0;
    tp3_work_t w0 = tp3_work;
    if (budget_cold > 0)
        tp3_governor_set_budget(tp3_cold_enter(&cold, t_cycle0, (long long)(tp->cycleTime * 1e9 + 0.5), cold_after)
                                ? (unsigned long)budget_cold : (budget > 0 ? (unsigned long)budget : 0));
    if (x1_enable) {                            /* X1 in shadow: one call per servo tick, a work budget of its own, plays nothing (s.4) */
        uint32_t x1_b = tp3_x1_period_budget((uint32_t)x1_rate, period);    /* capped by period */
        x1.x3_st = x3_enable ? &x3s.st : NULL;                              /* read by the intake diagnostics only */
        x1.x3_internal_stop_n = x3_enable ? &x3s.internal_stop_n : NULL;
        x1.max_adopt_per_tick = !tp3_exec_chunk_due(&ex, &segv->chunks) ? TP3_X1_STEP_ADOPT_PER_TICK
                                : period >= 2000000 ? TP3_X1_STEP_ADOPT_CHUNK_2MS : TP3_X1_STEP_ADOPT_CHUNK;   /* before the X call */
        t_xb0 = rtapi_get_time();               /* start of the X block (the TP3_CYCLE_DIAG build reuses this read as its dg_b0) */
        if (x3_enable) {                        /* X3 (r2 s.2.1): the X2 call and its order with the latch, the switch and the follower; before tp3_exec_tick */
            tp3_x3_in in3;
            int32_t trig = x3_test ? (int32_t)hal_get_si32(x3pp->trig) : 0;
            int en3 = (mot_status->motion_state == EMCMOT_MOTION_COORD) ? mot_status->enables_queued : mot_status->enables_new;   /* control.c:421-428 */
            double ov = (en3 & FS_ENABLED) ? (mot_status->motionType == EMC_MOTION_TYPE_TRAVERSE ? mot_status->rapid_scale : mot_status->feed_scale) : 1.0;   /* control.c:439-448 */
            memset(&in3, 0, sizeof in3);
            in3.hold = (mot_status->feed_hold_flags != 0) || feed0_hold || (trig & 1);   /* the motion flag (hold 1, inhibit 2); feed scale 0 at >= 1 ms */
            in3.pause = tp->pausing || (trig & 2);
            in3.abort_ = tp->aborting || (trig & 4);
            in3.ov0 = !(ov > 0.0) || (trig & 8);                        /* includes NaN; a counter of the value only, never a stop */
            in3.fault = (trig & 16) != 0;
            if (x3_drive) {                     /* (closures) / : in the drive stage live is the AF bit of the CURRENT segment's enables, only while a move is queued (depth > 0); never the idle copy enables_queued = enables_new, never the non-COORD branch. en3 above (the override's FS_ENABLED) is not touched */
                in3.live = !x4_af_admitted() && iseq_done < iseq_next && (seg_of(iseq_done)->enables & AF_ENABLED) != 0;   /* v15: under the complete X4 contract AF no longer selects the live branch (an AF change is a checked publication, T7) */
            } else {
                in3.live = (en3 & AF_ENABLED) != 0;
            }
            if (x3_drive) {
                x3_view_build(gov_hold, in.sync_mode, rev);   /* (ii): the view, in static storage, before the tick; X3 reads the executor only through it */
                x3_exv.zero_pose_rs = 0;
                if (x1.scout_enabled && x3s.st == TP3_X3_ST_REST && x3s.rest_reason == TP3_X3_RS_END &&
                    x3s.lat_valid && !(x3s.lat_copy.m.flags & TP3_X1_F_LAND)) {
                    zero_rest_pose(tp, &x3_exv);
                }
                x3_exv.final_pose_rs = 0;
                if (x3s.held_land_rs && x4_cycle_observed) {
                    x1.report_ops += 24u; /* release opportunity on this front tick */
                    if (!in3.live && !in3.hold && !in3.pause && !in3.abort_ && !in3.fault &&
                        !drv_fault_level && x3s.st == TP3_X3_ST_REST &&
                        x3s.rest_seq == x3s.held_land_rs &&
                        (!x3s.held_land_pause || x3s.pause_resumed) &&
                        x2s.qh == x2s.qt && !x2s.nstep_q)
                        x3_exv.final_pose_rs = held_land_pose(tp, period);
                }
                in3.fault |= drv_fault_level;   /* (iii) / : the drive FAULT level; X3 takes its edge */
                if (x3_pretick) {               /* S0 (2a fix 6): the read-only same-cycle predicate, the glue's own raise condition copied exactly (x3_drive_glue); the glue is not moved and still raises
                                                 * drv_fault_level after the tick, so the level stays set with no second edge. <= 5 compares, O(1) */
                    in3.fault |= (ex.fault_pending || ex.st == TP3_FAULT || pose_held) && ex.fault_why != TP3_FW_NONE && ex.fault_why != TP3_FW_STREAM;
                }
            }
            x3s.sp.room_defer = ex.room_defer;  /* S0: reported in the split counters (one store) */
            in3.gen_bump = x3_test ? (hal_get_bool(x3pp->gen_bump) ? 1 : 0) : 0;
            in3.corrupt = x3_test ? (int32_t)hal_get_si32(x3pp->corrupt) : 0;
            in3.heartbeat = mot_status->heartbeat;
            in3.ex_epoch = ex.epoch;
            /* v14: the module no longer loads x3_req / x3_req_rs; X3 acquire-loads the grant word itself in its request block (one load per tick, as before). With x3_test = 1 the word is not wired
             * (tp3_x3_gr_wire below): nothing is granted and no request can act (the v13 rule "request input 0 with x3_test" kept) */
            x3s.discard_ctx = tp;               /* r2 s.3.3: X3 models the abort discard at REST through the existing new_epoch_now (shadow stage); it calls x3_discard_cb inside the tick */
            tp3_x3_tick(&x3s, &in3, x1_b, ex.x.s, ex.nlook, period, x3_drive ? &x3_exv : NULL);   /* X3Ki: the view in the drive stage, NULL in the shadow stage (every drive gate is skipped) */
            if (x3s.frame_req) {                /* the motion is in the next frame of a long path (tp3_frame.h): the executor's numbers follow BEFORE the drive glue hands it the new ones */
                tp3_exec_frame_next(&ex);
                xv_prev_s -= TP3_S_FRAME;
                if (in.has_rev_floor) in.rev_floor -= TP3_S_FRAME;
                x3s.frame_req = 0;
            }
            if (x3_drive && own_section()) in.v_target = 0.0;      /* the target above was made before the cut was let go: it begins with the next cycle, after its spindle (a thread is held in this cycle, too) */
            if (x3s.rebase_req && x3_drive) {   /* v28: a job transition closed the section: the executor moves to the next one here, BEFORE the drive glue hands it X3's rest (+0.0).
                                                 * through the ONE entry tp3_exec_section_enter (full successor preflight, then the shift); called every tick while the request is pending. WAIT (successor not
                                                 * published / sealed yet): the request stays 1, nothing shifts, X3's early rearm keeps the producer and the checker running. DONE / REJECT / FAULT end the request; a REJECT
                                                 * leaves the unshifted head chunk to the executor tick's validation (reason of record, FAULT at rest) */
                const double sec_L = ex.prev_s1;
                const int sec_rc = tp3_exec_section_enter(&ex, &segv->chunks, 1);
                if (sec_rc == TP3_SEC_DONE) {
                    xv_prev_s -= sec_L;         /* the X - V monitor's previous s, same frame */
                    if (in.has_rev_floor) in.rev_floor -= sec_L;   /* reverse_floor(&in) above read the floor in the pre-rebase frame (20 mm - 100 mm = -80 mm) */
                }
                if (sec_rc != TP3_SEC_WAIT) x3s.rebase_req = 0;
            }
            if (x3_test && in3.corrupt != 0) hal_set_si32(x3pp->corrupt, 0);   /* x3-corrupt reads back 0 afterwards (r2 s.6.3) */
        } else if (x2_enable) {                 /* X2 (r3 s.2.1): n + 1, the play, X1's check and commits, the start rule; before tp3_exec_tick */
            tp3_x2_tick(&x2s, ex.epoch, x1_b, ex.x.s, ex.nlook, period);
        } else {
            tp3_x1_tick(&x1, ex.epoch, x1_b, ex.x.s, ex.nlook);
        }
        t_xb1 = rtapi_get_time();               /* end of the X block */
        if (diag) {
        TP3_PIN_SET(x1p->checked, (rtapi_s32)x1.cnt.checked);
        TP3_PIN_SET(x1p->legal, (rtapi_s32)x1.cnt.legal);
        TP3_PIN_SET(x1p->refused, (rtapi_s32)x1.cnt.refused);
        TP3_PIN_SET(x1p->r_cap, (rtapi_s32)x1.cnt.r_cap);
        TP3_PIN_SET(x1p->r_torn, (rtapi_s32)x1.cnt.r_torn);
        TP3_PIN_SET(x1p->r_format, (rtapi_s32)x1.cnt.r_format);
        TP3_PIN_SET(x1p->r_epoch, (rtapi_s32)x1.cnt.r_epoch);
        TP3_PIN_SET(x1p->r_gap, (rtapi_s32)x1.cnt.r_gap);
        TP3_PIN_SET(x1p->r_state, (rtapi_s32)x1.cnt.r_state);
        TP3_PIN_SET(x1p->r_gate, (rtapi_s32)x1.cnt.r_gate);
        TP3_PIN_SET(x1p->r_orphan, (rtapi_s32)x1.cnt.r_orphan);
        TP3_PIN_SET(x1p->r_abandon, (rtapi_s32)x1.cnt.r_abandon);
        TP3_PIN_SET(x1p->r_chains, (rtapi_s32)x1.cnt.r_chains);
        TP3_PIN_SET(x1p->log_drop, (rtapi_s32)x1.log_dropped);
        TP3_PIN_SET(x1p->win_edge, (rtapi_s32)x1.cnt.win_edge);
        TP3_PIN_SET(x1p->win_max, (rtapi_s32)x1.cnt.win_max);
        TP3_PIN_SET(x1p->completed_max, (rtapi_s32)x1.cnt.completed_max);
        TP3_PIN_SET(x1p->cell_refused, (rtapi_s32)x1.cnt.cell_refused);
        TP3_PIN_SET(x1p->hb_stale, (rtapi_s32)x1.cnt.hb_stale);
        TP3_PIN_SET(x1p->stall_units, x1.stall_units);
        TP3_PIN_SET(x1p->stall_cover, x1.stall_cover);
        TP3_PIN_SET(x1p->stall_commit, x1.stall_commit);
        TP3_PIN_SET(x1p->stall_empty, x1.stall_empty);
        TP3_PIN_SET(x1p->n1n2_hw, x1.n1n2_hw);
        TP3_PIN_SET(x1p->units_max, x1.units_max);
        TP3_PIN_SET(x1p->lead_min, x1.intake_lead_min);
        if (x2_enable) {                        /* X2's 14 counter pins (13 and ended-hold-ticks); the source of each is the sum fixed in r3 s.2.10 [V27-15] */
            TP3_PIN_SET(x2pins->started, (rtapi_s32)x2s.cnt[TP3_X2_C_STARTED]);
            TP3_PIN_SET(x2pins->ended, (rtapi_s32)(x2s.cnt[TP3_X2_C_ENDED_REFUSED] + x2s.cnt[TP3_X2_C_ENDED_EMPTY] + x2s.cnt[TP3_X2_C_ENDED_EPOCH] +
                                                    x2s.cnt[TP3_X2_C_ENDED_PERIOD] + x2s.cnt[TP3_X2_C_ENDED_RANGE]));
            TP3_PIN_SET(x2pins->samples, (rtapi_s32)(x2s.cnt[TP3_X2_C_SAMPLES_ANCHOR] + x2s.cnt[TP3_X2_C_SAMPLES_PARTIAL]));
            TP3_PIN_SET(x2pins->hold_ticks, (rtapi_s32)x2s.cnt[TP3_X2_C_HOLD_TICKS]);
            TP3_PIN_SET(x2pins->late_events, (rtapi_s32)x2s.cnt[TP3_X2_C_LATE_EVENTS]);
            TP3_PIN_SET(x2pins->late_resumes, (rtapi_s32)x2s.cnt[TP3_X2_C_LATE_RESUMES]);
            TP3_PIN_SET(x2pins->stale, (rtapi_s32)x2s.cnt[TP3_X2_C_STALE]);
            TP3_PIN_SET(x2pins->skipped, (rtapi_s32)x2s.cnt[TP3_X2_C_SKIPPED]);
            TP3_PIN_SET(x2pins->commits, (rtapi_s32)x2s.cnt[TP3_X2_C_COMMITS]);
            TP3_PIN_SET(x2pins->refused, (rtapi_s32)(x2s.cnt[TP3_X2_C_REFUSE_ILLEGAL] + x2s.cnt[TP3_X2_C_REFUSE_STEPLEN] +
                                                      x2s.cnt[TP3_X2_C_REFUSE_ORPHAN] + x2s.cnt[TP3_X2_C_REFUSE_PENDING] + x2s.cnt[TP3_X2_C_REFUSE_FORMAT]));
            TP3_PIN_SET(x2pins->r_steplen, (rtapi_s32)x2s.cnt[TP3_X2_C_REFUSE_STEPLEN]);
            TP3_PIN_SET(x2pins->pq_max, (rtapi_s32)x2s.cnt[TP3_X2_C_PQ_MAX]);
            TP3_PIN_SET(x2pins->anchor_bad, (rtapi_s32)x2s.cnt[TP3_X2_C_ANCHOR_BAD]);
            TP3_PIN_SET(x2pins->ended_hold_ticks, (rtapi_s32)x2s.cnt[TP3_X2_C_ENDED_HOLD_TICKS]);
        }
        if (x3_enable) {                        /* X3's 21 counter pins (r2 s.6.3) and the module counter pin x3-discards-skipped-busy (X3Kh) */
            TP3_PIN_SET(x3pp->state, (rtapi_s32)x3s.st);
            TP3_PIN_SET(x3pp->follow_starts, (rtapi_s32)x3s.cnt[TP3_X3_C_FOLLOW_STARTS]);
            TP3_PIN_SET(x3pp->follows_hold, (rtapi_s32)x3s.cnt[TP3_X3_C_FOLLOWS_HOLD]);
            TP3_PIN_SET(x3pp->follows_abort, (rtapi_s32)x3s.cnt[TP3_X3_C_FOLLOWS_ABORT]);
            TP3_PIN_SET(x3pp->follows_late, (rtapi_s32)x3s.cnt[TP3_X3_C_FOLLOWS_LATE]);
            TP3_PIN_SET(x3pp->follows_end, (rtapi_s32)x3s.cnt[TP3_X3_C_FOLLOWS_END]);
            TP3_PIN_SET(x3pp->follows_refuse, (rtapi_s32)x3s.cnt[TP3_X3_C_FOLLOWS_REFUSE]);
            TP3_PIN_SET(x3pp->follows_fault, (rtapi_s32)x3s.cnt[TP3_X3_C_FOLLOWS_FAULT]);
            TP3_PIN_SET(x3pp->trig_ov0, (rtapi_s32)x3s.cnt[TP3_X3_C_TRIG_OV0]);
            TP3_PIN_SET(x3pp->trig_dup, (rtapi_s32)x3s.cnt[TP3_X3_C_TRIG_DUP]);
            TP3_PIN_SET(x3pp->snaps, (rtapi_s32)x3s.cnt[TP3_X3_C_SNAPS]);
            TP3_PIN_SET(x3pp->rest_entries, (rtapi_s32)x3s.cnt[TP3_X3_C_REST_ENTRIES]);
            TP3_PIN_SET(x3pp->abort_discards, (rtapi_s32)x3s.cnt[TP3_X3_C_ABORT_DISCARDS]);
            TP3_PIN_SET(x3pp->abort_moving, (rtapi_s32)x3s.cnt[TP3_X3_C_ABORT_MOVING]);
            TP3_PIN_SET(x3pp->faults_raised, (rtapi_s32)x3s.cnt[TP3_X3_C_FAULTS_RAISED]);
            TP3_PIN_SET(x3pp->stopsum_bad, (rtapi_s32)x3s.cnt[TP3_X3_C_STOPSUM_BAD]);
            TP3_PIN_SET(x3pp->nostop, (rtapi_s32)x3s.cnt[TP3_X3_C_NOSTOP]);
            TP3_PIN_SET(x3pp->refuse_stopping, (rtapi_s32)x3s.cnt[TP3_X3_C_REFUSE_STOPPING]);
            TP3_PIN_SET(x3pp->resumes, (rtapi_s32)x3s.cnt[TP3_X3_C_RESUMES]);
            TP3_PIN_SET(x3pp->start_blocked, (rtapi_s32)x3s.cnt[TP3_X3_C_START_BLOCKED_TICKS]);
            TP3_PIN_SET(x3pp->adv_max, (rtapi_s32)x3s.cnt[TP3_X3_C_ADV_MAX]);
            TP3_PIN_SET(x3pp->discards_skipped_busy, (rtapi_s32)x3_discards_skipped_busy);   /* X3Kh (V-038 F1) */
            /* X3Ki: six OUT pins and one OUT bool, one store each, from values that exist (x3-tick is the join key of the play log; x3-hb = in3.heartbeat, the same value) */
            TP3_PIN_SET(x3pp->tick, (rtapi_s32)(x1.tick & 0x7fffffffu));
            TP3_PIN_SET(x3pp->hb, (rtapi_s32)(mot_status->heartbeat & 0x7fffffffu));
            TP3_PIN_SET(x3pp->trig_hold, (rtapi_s32)x3s.cnt[TP3_X3_C_TRIG_HOLD]);
            TP3_PIN_SET(x3pp->trig_pause, (rtapi_s32)x3s.cnt[TP3_X3_C_TRIG_PAUSE]);
            TP3_PIN_SET(x3pp->trig_abort, (rtapi_s32)x3s.cnt[TP3_X3_C_TRIG_ABORT]);
            TP3_PIN_SET(x3pp->live_ticks, (rtapi_s32)x3s.cnt[TP3_X3_C_LIVE_TICKS]);
            TP3_PIN_SET(x3pp->idle, x3s.st == TP3_X3_ST_IDLE);
            TP3_PIN_SET(x3pp->sp_ok, (rtapi_s32)(x3s.sp.n_ok & 0x7fffffffu));   /* S0: six stores, the split counters (also in Seg-S) */
            TP3_PIN_SET(x3pp->sp_bad, (rtapi_s32)(x3s.sp.n_bad & 0x7fffffffu));
            TP3_PIN_SET(x3pp->sp_stale, (rtapi_s32)(x3s.sp.n_stale & 0x7fffffffu));
            TP3_PIN_SET(x3pp->sp_miss, (rtapi_s32)(x3s.sp.n_miss & 0x7fffffffu));
            TP3_PIN_SET(x3pp->sp_hcap, (rtapi_s32)(x2s.hcap_defer & 0x7fffffffu));
            TP3_PIN_SET(x3pp->sp_room, (rtapi_s32)(ex.room_defer & 0x7fffffffu));
#ifdef TP3_S4G_X2
            TP3_PIN_SET(x3pp->ovr_start_blocked, (rtapi_s32)(x2s.ovr_start_blocked & 0x7fffffffu));   /* three stores of values that exist; no read-modify-write, no loop */
            TP3_PIN_SET(x3pp->ovr_start_reason, (rtapi_s32)(x2s.ovr_start_reason & 0x7fffffffu));
            TP3_PIN_SET(x3pp->stop_age_max, (rtapi_s32)(x3s.sp.ag_amax & 0x7fffffffu));
#endif
            TP3_PIN_SET(x3pp->jr_seen, (rtapi_s32)(x3s.jr_n & 0x7fffffffu));   /* the judge refusal counters */
            TP3_PIN_SET(x3pp->jr_unk, (rtapi_s32)(x3s.jr_unk & 0x7fffffffu));
        }
        }
    }
    if (x3_drive) {                             /* X3Ki (iv): the glue is the ONLY writer of `ex` for the drive (scan S-1); x3_drive = 1 needs x3_enable, so X1, X2 and X3 ticked above */
        x3_drive_glue();
        x3_span_glue();                         /* C7 / C8: ex.span_on, ex.span_v from X3's accessors (after tp3_x3_tick, before tp3_exec_tick) */
        ex_rest_pre = ex.stream_drive ? (ex.stream_rest != 0) : (fabs(ex.x.v) <= 1e-12 && fabs(ex.x.a) <= 1e-12);   /* (V52-2): the last statement before the exec tick; a stream-driven tick judges by X3's rest flag, the others by the numeric pre-tick rest */
    }
    /* synchronized outputs: the rule is applied once, behind the executor's step (below); here what is read before the step: is this a FAULT cycle already, did the executor stand */
    sync_left = TP3_SYNC_PER_TICK;
    const int sync_prog = sync_tick_ok();
    const int rest_before = x3_drive ? ex_rest_pre : exec_at_rest();
    over_moves = !exec_at_rest();
    if (over_now) {
        over_now = 0;
        if (over_moves && hal_get_bool(pins->cycle_stops) && !ex.fault_pending && ex.st != TP3_FAULT) {     /* at rest there is nothing to stop */
            if (x3_enable) tp3_x3_revoke(&x3s, TP3_X3_RV_FAULT);        /* before the executor's fault latch, as everywhere */
            ex.fault_pending = 1;
            ex.fault_why = TP3_FW_CYCLE;
        }
    }
    long long t_exec0 = rtapi_get_time();
    tp3_exec_tick(&ex, &segv->chunks, &in, 0);
    long long t_exec1 = rtapi_get_time();
    if (x3_drive) {
        x3_xv_monitor();                        /* C15: X - V of this tick into x3-xv-max's epoch maximum */
    }
    if (x3_enable && diag) {                    /* C15 / K4 (START gate): the 43 new pins, once per cycle, after the executor tick (they carry its counters), O(1) + 32 stores; 0 / V = 0 in the shadow stage */
        int k;
        hal_set_real(x3pp->xv_max, xv_max);
        hal_set_real(x3pp->span_v, tp3_x3_span(&x3s));
        TP3_PIN_SET(x3pp->teq_equal, (rtapi_s32)(tp3_x3_teq_equal_ep(&x3s) & 0x7fffffffu));
        TP3_PIN_SET(x3pp->brake_to_v, (rtapi_s32)(ex.brake_to_v & 0x7fffffffu));
        TP3_PIN_SET(x3pp->go_refused, (rtapi_s32)(ex.go_refused & 0x7fffffffu));
        TP3_PIN_SET(x3pp->go_budget_out, (rtapi_s32)(ex.go_budget_out & 0x7fffffffu));
        TP3_PIN_SET(x3pp->tap_span_waits, (rtapi_s32)(tap_span_waits & 0x7fffffffu));
        TP3_PIN_SET(x3pp->thread_span_waits, (rtapi_s32)(thread_span_waits & 0x7fffffffu));
        TP3_PIN_SET(x3pp->follow_cont, (rtapi_s32)(x3s.cnt[TP3_X3_C_FOLLOW_CONTINUES] & 0x7fffffffu));
        TP3_PIN_SET(x3pp->fb_edges, (rtapi_s32)(x3_fb_edges & 0x7fffffffu));   /* FALLBACK edges; WANTED: equal to the sum of the residual ids 64 .. 73 and 80 .. 86 in every run */
        TP3_PIN_SET(x3pp->span_waits, (rtapi_s32)(ex.span_waits & 0x7fffffffu));   /* E: governed forward ticks waiting at V */
        for (k = 0; k < (int)TP3_X3_NCNT_X; k++) {   /* BOUND: TP3_X3_NCNT_X = 32 */
            TP3_PIN_SET(x3pp->cnt_x[k], (rtapi_s32)(x3s.cnt[TP3_X3_NCNT_ALL + (unsigned)k] & 0x7fffffffu));
        }
    }
    x4_report(period);
    if (budget_cold > 0)
        tp3_cold_leave(&cold, tp3_work.units - w0.units, (unsigned long)budget_cold, cold_after);
    {   /* live position and speed for the planner's publishing deadline */
        uint64_t bs, bv;
        const double way = ex.x.s + (double)ex.fr * TP3_S_FRAME; memcpy(&bs, &way, sizeof bs);     /* the way since the last stop, in every frame */
        memcpy(&bv, &ex.x.v, sizeof bv);
        const uint64_t sec_w = 2u * (uint64_t)ex.sec_ord;   /* v28: (section, rt_s) under the one-word seqlock rt_sec_w (even = stable) */
        if (ex.epoch != epoch_published) {
            /* the executor changed its epoch in this tick (abort at rest): its reset position belongs to the epoch publish_epoch is about to publish (forget_queue below, or the next tick's first call), together with it. Until then the last
             * coherent (old epoch, section, s, v) sample stays: nothing of the new frame is shown under the old epoch */
        } else if (sec_w != sec_w_published) {     /* a rebase tick (a new program epoch is published by publish_epoch) */
            frame_open();                       /* the section change is inside the frame sequence window too */
            atomic_store_explicit(&segi->rt_sec_w, sec_w_published | 1u, memory_order_relaxed);
            atomic_thread_fence(memory_order_release);
            atomic_store_explicit(&segi->rt_s_bits, bs, memory_order_relaxed);
            atomic_store_explicit(&segi->rt_v_bits, bv, memory_order_relaxed);
            atomic_store_explicit(&segi->rt_sec_w, sec_w, memory_order_release);
            sec_w_published = sec_w;
            frame_close();
        } else {
            frame_open();                       /* an ordinary tick too, so (epoch, section, s, v) is always ONE tick's snapshot */
            atomic_store_explicit(&segi->rt_s_bits, bs, memory_order_relaxed);
            atomic_store_explicit(&segi->rt_v_bits, bv, memory_order_relaxed);
            frame_close();
        }
        if (x3_drive) {                         /* v10 ( STEP 4): the planner's need gate inputs, RT's own line 64 .. 127; O(1), 1 relaxed load + 2 relaxed stores, never written with x3_drive = 0 */
            uint64_t rd = 1u | ((uint64_t)(ex.stream_drive != 0) << 1) | ((uint64_t)(ex.stream_hold != 0) << 2) | ((epoch_published & 0xFFFFFFFFFFFFull) << 16);
            atomic_store_explicit(&segi->x1_done, atomic_load_explicit(&segv->steps.cons, memory_order_relaxed) + 1u, memory_order_relaxed);   /* map M5: the next Seg-V eseq X1 completes */
            atomic_store_explicit(&segi->rt_drive, rd, memory_order_relaxed);
        }
    }
    /* SYNCHRONIZED OUTPUTS (M62, M63, M67): a move's outputs switch once, in the servo cycle in which the move begins, as in LinuxCNC's own planner: behind a corner at the middle of its rounding, inside a curve
     * over short lines at the move's mark, behind an exact stop when the next move starts, at a rigid tap when the tap starts. due = the records below it have begun: those the motion has passed
     * (ex.seg_done_next, copied into iseq_done below); those the step has entered (ex.out_reach: from its end position, also when it ends at rest) that have no start of their own to wait for; the
     * current one if the motion code lets it start; never one whose corner is still ahead */
    uint64_t due = ex.seg_done_next < iseq_next ? ex.seg_done_next : iseq_next;
    if (due < ex.out_due) due = ex.out_due;              /* released already: not asked again */
    {
        const uint64_t top = ex.out_reach < iseq_next ? ex.out_reach : iseq_next;
        while (due < top && runs_into(due)) due++;       /* BOUND: top - due <= the records that are queued, TP3_INTAKE_SLOTS - 1 */
    }
    if (sync_cur && !sync_hold && due <= iseq_done) {
        /* a tap: at its start, the path position standing. A move that had a start of its own to wait for: with its first step forward, in the checked stream also with its accepted START; not by
         * the speed or by what the tool did before. Unchecked drive (test only): as it was, also at rest, as stock; not behind a Stop. Never for a reverse request */
        const int go = tap_began || (!rev && (ex.out_reach > iseq_done || (!x3_drive ? !rest_before || !in.abort : ex.stream_drive && x3s.started_now)));
        if (go) due = iseq_done + 1u;
    }
    if (due > ex.out_hold) due = ex.out_hold;
    if (ex.epoch != epoch_before) {
        /* an abort came to rest: the queue is gone. The outputs pass runs here, before the queue is forgotten: the pieces are gone too (tp3_exec_new_epoch), so no pose of the path is worked out here;
         * only the last position of the stop (ex.last, below) is checked and given out, and there is no later point for the outputs pass */
        /* the stop came to rest in this cycle: its last position goes to the axes before the queue is forgotten, and before the refusal test reads tp->currentPos */
        if (ex.last_ok && !pose_held && tap.state == TP3_TAP_IDLE && tp3_exec_pose_ok(&ex.last)) tpnPoseFromVec(&tp->currentPos, &ex.last);
        if (!pose_held && sync_prog && sync_tick_ok()) {
            outputs_commit(due);
        }
        if (x3_enable && ex.epoch != epoch_published) tp3_x3_mark_abort_epoch(&x3s, ex_rest_pre);   /* R-4 (E8r2 s.2.7): the real abort epoch is an abort epoch for X3; the guard is load-bearing (X3's own discard also changed ex.epoch, after publish_epoch ran). X3Ki: the second argument is the rest before the exec tick (0 for ever with x3_drive = 0, where the flush does not read it) */
        int refused = refusal.state == REF_ABORTING && refusal.owner == tp &&
            tp->aborting && tp->nextId == refusal.motion_id && in.abort && ex_rest_pre && !pose_held &&
            epoch_before == refusal.epoch && ex.epoch == epoch_before + 1u &&
            x3s.xe == refusal.xe && x3s.sp.cfg_id == refusal.cfg &&
            lim_L == refusal.limits && iseq_next == refusal.iseq &&
            iseq_done == iseq_next && ex.faults == faults_top &&
            !drv_fault_level && !x3s.ffault && !x3s.fault_pending3;
        if (refused) {
            tpn_vec pose;
            tpnVecFromPose(&pose, &tp->currentPos);
            refused = !memcmp(&pose, &refusal.pose, sizeof pose);
        }
        if (again.on == 1) {
            refusal.state = REF_NONE;
            again_stand(tp);                    /* the path is gone, the program is not */
        } else {
            if (iseq_done < iseq_next || tp->synchronized == TC_SYNC_POSITION) {
                tp->synchronized = TC_SYNC_NONE;        /* as in stock: a stop with moves in the queue ends every synchronization, canon sends G95 again with the next F. A thread ends in any case: the mark for its end went with the queue */
            }
            refusal.state = refused && refusal.receipt_eligible ? REF_COMPLETED : REF_NONE;
            forget_queue(tp);
        }
    }
    int tap_st = tap.state;             /* for the pins: this tick's tap state, before it is handed back */
    if (tap.state == TP3_TAP_DONE && tp3_exec_skip_tap(&ex)) {
        memset(&tap, 0, sizeof(tap));   /* back on its start: the path goes on after the tap piece */
    }
    if (ex.seg_done_next > iseq_done && !pose_held) {   /* R-1: held: no move completes, the line stays */
        iseq_done = ex.seg_done_next < iseq_next ? ex.seg_done_next : iseq_next;
    }
    if (ex.x.v < 0.0) {
        /* backwards into an earlier move: it is the executing one again
         * (exec id, depth); its synced IO does not repeat (as stock) */
        uint64_t at;
        if (tp3_exec_move_at(&ex, ex.x.s, &at) && at < iseq_done) {
            iseq_done = at;
            ex.seg_done_next = at;
        }
    }
    if (iseq_done != run_of) {
        run_of = iseq_done;
        run_way = 0.0;
    }
    if (ex.x.v != 0.0) {
        run_way += ex.x.v * ex.T;
        if (!again.on) again.told = 0;
    }
    if (ex.fault_pending && !pending_warned && ex.st != TP3_FAULT) {
        /* C7 (E6-09): never silent while the committed motion is finished (an operator may pause before the FAULT) */
        rtapi_print_msg(RTAPI_MSG_WARN, "tp3mod: %s (reason %d). The axes are being stopped\n",
                        fault_text(ex.fault_why), (int)ex.fault_why);
        pending_warned = 1;
    } else if (!ex.fault_pending && ex.st != TP3_FAULT) {
        pending_warned = 0;
    }
    if (tp3_exec_shown_state(&ex) == TP3_STALLED && !stall_warned) {
        /* shown only, no fault: the governor has no admissible first move from rest although there is room */
        rtapi_print_msg(RTAPI_MSG_ERR,
                "tp3mod: the axes stand although the path ahead is known: %g machine units, since %u cycles (%g s)\n",
                ex.stall_room, (unsigned)ex.stall_ticks, (double)ex.stall_ticks * ex.T);
        stall_warned = 1;
    } else if (ex.stall_ticks == 0) {
        stall_warned = 0;
    }
    if (pose_held && !pose_reported) {
        if (fault_reported) {           /* R-1: a hold after a FAULT of another reason, reported already */
            rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: a position is not a number, %g along the path: the last good position stays commanded. Stop (Esc) clears it\n",
                    ex.x.s);
        }
        pose_reported = 1;
    }
    if (ex.st == TP3_FAULT && !fault_reported) {
        rtapi_print_msg(RTAPI_MSG_ERR,
                "tp3mod: planner fault (reason %d, refused piece %d), %g along the path: the axes stop, a running program ends. If the next one does not start: Stop (Esc) first\n",
                (int)ex.fault_why, (int)ex.last_reject, ex.x.s);
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: planner fault, reason %d: %s\n", (int)ex.fault_why, fault_text(ex.fault_why));
        if (ex.last_reject != TP3_CHUNK_OK) {
            rtapi_print_msg(RTAPI_MSG_ERR,
                    "tp3mod: the piece of the path from %.9g to %.9g was refused: %s. For a report: kind %d move %llu (+%d inside, end %d); last one taken over: move %llu (end %d)\n",
                    ex.rej_s0, ex.rej_s1, reject_text(ex.last_reject), ex.rej_kind, (unsigned long long)ex.rej_iseq,
                    ex.rej_nmid, ex.rej_seg_end, (unsigned long long)ex.rej_last_iseq, ex.rej_last_seg_end);
        }
        /* S15: motion aborts, task aborts the program -- only for an epoch that had moves: after that abort a worker that
         * is still dead faults again at once, and with nothing queued that must not abort again (an endless loop) */
        if (iseq_next > iseq_epoch0 || again.more > 0) {
            mot_status->plannerFault = (int)ex.fault_why > 0 ? (int)ex.fault_why : 1;
        }
        fault_reported = 1;
    }

    /* pose at s */
    tpn_vec p, d1;
    int have_piece = 0;
    double s1 = 0.0;
    memset(&d1, 0, sizeof(d1));
    const tp3_xpiece *q = tp3_exec_piece_at(&ex, ex.x.s);
    if (tap.state != TP3_TAP_IDLE) {
        int i;
        for (i = 0; i < TPN_NAX; i++) {
            p.v[i] = tap_line.p0.v[i] + tap_line.g.v[i] * tap.u;
            d1.v[i] = (tap.v < 0.0 ? -1.0 : 1.0) * tap_line.g.v[i];
        }
        if (!tp3_exec_pose_ok(&p)) {
            pose_fault();
        } else if (!pose_held) {
            tpnPoseFromVec(&tp->currentPos, &p);
        }
        if (pose_held && tap.state != TP3_TAP_HALTED && tap.state != TP3_TAP_DONE) {
            /* a tap that stands in the hole under a held output: the spindle command goes to 0 in this very cycle (its drive
             * ramps it down), and the tap is latched HALTED, so no reversal is commanded after it; the pose FAULT is the
             * operator's message, and the abort follows it  */
            mot_status->spindle_status[tap_spindle].speed = 0.0;
            tap.state = TP3_TAP_HALTED;
            tap.halt_why = 4;
        }
        have_piece = 1;
        s1 = ex.x.s;
    } else if (q && q->p.kind != TP3_PIECE_NONE) {
        uint64_t curm = current_iseq();
        tp3_exec_piece_pose(q, ex.x.s, &p, &d1);
        if (!tp3_exec_pose_ok(&p)) {
            pose_fault();
        } else if (!pose_held) {
            tpnPoseFromVec(&tp->currentPos, &p);
        }
        have_piece = 1;
        s1 = q->s1;
        /* a piece may hold several moves: the end of the one executing */
        if (curm >= q->p.iseq && curm < q->p.iseq + (uint64_t)q->p.nmid) {
            s1 = q->p.mid_s[curm - q->p.iseq];
        }
    }
    if (ex.epoch == epoch_before && !pose_held && sync_prog && sync_tick_ok()) {
        outputs_commit(due);            /* the one commit, behind the pose check: a step that is not written to motion (pose_fault: FAULT, pose_held) releases nothing. A discarded epoch committed above, before forget_queue */
    }
    if (x1_enable) out_watch(tp, &d1, period);
    update_status(tp, &d1, have_piece, s1);
    if (pins) {
        /* what a user needs; written with and without diag */
        const int left = iseq_done < iseq_next, waiting = ex.st == TP3_STARVED && left;
        TP3_PIN_SET(pins->exec_ns, (rtapi_s32)(t_exec1 - t_exec0));
        /* no move is left: idle, though the last piece of the path is still kept. By this the log sees that LinuxCNC's own planner drives (tp3_two.c) */
        TP3_PIN_SET(pins->state, (rtapi_s32)(left || ex.st != TP3_HOLDING ? tp3_exec_shown_state(&ex) : TP3_IDLE));
        TP3_PIN_SET(pins->waiting_planner, (rtapi_s32)waiting);
        TP3_PIN_SET(pins->late_stops, (rtapi_s32)x2s.cnt[TP3_X2_C_LATE_EVENTS]);
        TP3_PIN_SET(pins->aborts, (rtapi_s32)((again.on == 1 ? again.stops : x3s.cnt[TP3_X3_C_TRIG_ABORT]) - again.less));    /* those of the operator and of LinuxCNC only */
        TP3_PIN_SET(pins->again, (rtapi_s32)again.n);
        TP3_PIN_SET(pins->faults, (rtapi_s32)ex.faults);
        TP3_PIN_SET(pins->fault_why, (rtapi_s32)ex.fault_why);
        TP3_PIN_SET(pins->sync_err, ex.sync_err);                               /* T12: RT's own sync error */
        if (diag) {
            TP3_PIN_SET(pins->pre_ns, diag_ns32(t_xb0 - t_cycle0));
            TP3_PIN_SET(pins->xblock_ns, diag_ns32(t_xb1 - t_xb0));
            TP3_PIN_SET(pins->x1_ns, diag_ns32(tp3_x1_diag_tick_ns));
            TP3_PIN_SET(pins->commit_ns, diag_ns32(tp3_x1_diag_commit_ns));
            TP3_PIN_SET(pins->nlook, ex.nlook);
            TP3_PIN_SET(pins->npieces, ex.npc);
            TP3_PIN_SET(pins->checks, (rtapi_s32)(tp3_work.checks - w0.checks));
            TP3_PIN_SET(pins->events, (rtapi_s32)(tp3_work.events - w0.events));
            TP3_PIN_SET(pins->fixed, (rtapi_s32)(tp3_work.fixed - w0.fixed));
            TP3_PIN_SET(pins->cands, (rtapi_s32)(tp3_work.cands - w0.cands));
            TP3_PIN_SET(pins->bridges, (rtapi_s32)(tp3_work.bridges - w0.bridges));
            TP3_PIN_SET(pins->roots, (rtapi_s32)(tp3_work.roots - w0.roots));
            TP3_PIN_SET(pins->units, (rtapi_s32)(tp3_work.units - w0.units));
            TP3_PIN_SET(pins->budget_out, (rtapi_s32)(tp3_work.budget_out - w0.budget_out));
            TP3_PIN_SET(pins->hb_age, (rtapi_s32)(ex.hb_age < 0x7fffffffu ? ex.hb_age : 0x7fffffffu));   /* T11 */
            hal_set_real(pins->horizon, ex.nlook > 0 ? ex.prev_s1 - ex.x.s : 0.0);   /* T11: room to the horizon end */
            {   /* T11: room the verified stop needs and where travel must end, forward run (-1: not available).
                 * Not while a tap runs: the executor waits at rest on the tap's start and the governor holds no
                 * continuation for the tap, whose own bound is tp3_tap.c's (a stop within its allowed overrun) */
                double se;
                int fwd = ex.dir > 0 && ex.nlook > 0 && tap_st == TP3_TAP_IDLE;
                hal_set_real(pins->stop_dist, fwd && tp3_gov_stop_end(&ex.gov, ex.x, &se) ? se - ex.x.s : -1.0);
                hal_set_real(pins->travel_end, fwd ? ex.travel_end - ex.x.s : -1.0);
                TP3_PIN_SET(pins->gate, ex.gate);
            }
            TP3_PIN_SET(pins->tap_state, (rtapi_s32)tap_st);
            TP3_PIN_SET(pins->sync_phase, (rtapi_s32)ex.sync_phase);
            TP3_PIN_SET(pins->sync_follow, (rtapi_s32)ex.sync_follow);
            TP3_PIN_SET(pins->cfg_epoch, (rtapi_s32)cfg_epoch);
            TP3_PIN_SET(pins->cfg_pending, (rtapi_s32)cfg_pending);
            TP3_PIN_SET(pins->stop_inputs, (rtapi_s32)((in.pause ? 1 : 0) | (in.abort ? 2 : 0)
                                                        | (ex.epoch != epoch_before ? 4 : 0)));
            TP3_PIN_SET(pins->lost, (rtapi_s32)ex.lost);
            TP3_PIN_SET(pins->rejects, (rtapi_s32)ex.rejects);
            TP3_PIN_SET(pins->reserve_miss, (rtapi_s32)tp3_work.reserve_miss);
            hal_set_real(pins->fb_hits, (double)tp3_work.fb_hits);
            TP3_PIN_SET(pins->sync_input_errors, (rtapi_s32)ex.sync_input_errors);
            TP3_PIN_SET(pins->sync_overruns, (rtapi_s32)ex.overrun_ticks);
            {   /* C6 (E6-07): what the executor is doing, and why it stopped */
                /* at the start of an epoch the executor stands at s = 0 while X3 has verified no cover yet (V = 0.0: the START gate, not missing chunks). At 125 us the chunk
                 * adoption empties the ring on such a tick and was counted as starved. Not counted. Once V > 0 or the path has moved (s > 0), a STARVED tick counts as before */
                /* the same at the exact stop between two sections of a program (a G0 then a G1). The stream stands in X3 REST with reason END: the axes are at rest on the planned end of
                 * the section just played and no stored stop is due; the next section's stream has not started. Either that rest still holds its exact-LAND latch (the next stream epoch is not open yet) or the
                 * next stream epoch is open and has no verified cover (V = 0.0; the resume flush keeps REST). Not counted. Every other REST reason, a moving or governed tick, and REST / END with V > 0 and no
                 * latch count as before */
                /* the START tick of a stream is not counted. X3 hands the executor HOLD at the stream's declared start (v = a = +0.0) while the WAIT hold is already off, so the executor's at-rest rule reads
                 * STARVED when the chunk ring is already empty. The play begins on the next tick. started_now is set for exactly one tick; every other HOLD (internal stop, REST) counts as before */
                /* one REST case named above no longer counts, the operator stop. X3 REST with reason HOLD or PAUSE is the planned stop the operator ordered: the axes are at rest at rest_x and no stored stop is due. The reason
                 * stands after the release until the fresh stream starts, while V still covers the old stream, so V is not tested. Every other reason (ABORT, LATE, REFUSE, FAULT, HB, STALE) still counts */
                /* the third rest of the same family (tp3_x3.c recoverable_rest): reason END of a verified stop without LAND (feed scale 0, or the end of what is known of an open job), where V > 0. The clause below is its END part;
                 * any other END with V > 0 and no LAND latch still counts */
                if (waiting && !(ex.span_on && ex.span_v == 0.0 && ex.x.s == 0.0)
                        && !(ex.stream_drive && x3s.st == TP3_X3_ST_REST && x3s.rest_reason == TP3_X3_RS_END
                             && (ex.span_v == 0.0 || (x3s.rest_seq != 0u && x3s.land_rest_seq == x3s.rest_seq && x3s.land_xe == x3s.xe)))
                        && !(ex.stream_drive && ex.stream_rest && x3s.st == TP3_X3_ST_REST
                             && (x3s.rest_reason == TP3_X3_RS_HOLD || x3s.rest_reason == TP3_X3_RS_PAUSE
                                 || (x3s.rest_reason == TP3_X3_RS_END && x3s.lat_end && x3s.lat_valid && !x3s.lat_bad
                                     && x3s.lat_slot == &x3s.lat_copy && !(x3s.lat_copy.m.flags & TP3_X1_F_LAND))))
                        && !(ex.stream_drive && ex.stream_rest && x3s.st == TP3_X3_ST_PLAY && x3s.started_now)
                        && starved_ticks < 0x7fffffffu) starved_ticks++;
                TP3_PIN_SET(pins->exec_state, (rtapi_s32)tp3_exec_shown_state(&ex));   /* the only place state 6 exists; waiting and starved_ticks above use ex.st */
                TP3_PIN_SET(pins->stall_ticks, (rtapi_s32)ex.stall_ticks);
                TP3_PIN_SET(pins->stalls, (rtapi_s32)(ex.stalls & 0x7fffffffu));
                TP3_PIN_SET(pins->sync_overflow, (rtapi_s32)(sync_overflow & 0x7fffffffu));   /* invariant breaks of the synced-output dispatch, both 0 in a healthy run */
                TP3_PIN_SET(pins->sync_lost, (rtapi_s32)(sync_lost & 0x7fffffffu));
                hal_set_real(pins->stall_room, ex.stall_room);
                TP3_PIN_SET(pins->starved_ticks, (rtapi_s32)starved_ticks);
                TP3_PIN_SET(pins->last_reject, (rtapi_s32)ex.reject_latched);
                TP3_PIN_SET(pins->epoch, (rtapi_s32)(ex.epoch & 0x7fffffffu));
                TP3_PIN_SET(pins->chunk_seq, (rtapi_s32)(ex.next_seq & 0x7fffffffu));
            }
            {   /* (readout only): Seg-I words of the epoch shown on tp3mod.epoch (every epoch change is published before this block) and motion's flag word; nothing reads these pins back */
                uint64_t sb;
                memcpy(&sb, &segi->s_base, sizeof sb);
                TP3_PIN_SET(pins->s_base_hi, (rtapi_u32)(sb >> 32));
                TP3_PIN_SET(pins->s_base_lo, (rtapi_u32)(sb & 0xffffffffu));
                TP3_PIN_SET(pins->end_iseq, (rtapi_s32)(atomic_load_explicit(&segi->end_iseq, memory_order_relaxed) & 0x7fffffffu));
                TP3_PIN_SET(pins->hold_flags, mot_status ? (rtapi_s32)mot_status->feed_hold_flags : -1);
                readout_seq = (readout_seq + 1u) & 0x7fffffffu;
                hal_set_si32(pins->readout_seq, (rtapi_s32)readout_seq);
            }
                }
    }
    if (tap.state != TP3_TAP_IDLE) {
        mot_status->current_vel = fabs(tap.v);
        mot_status->current_acc = tap.a;
        mot_status->distance_to_go = tap.state == TP3_TAP_IN ? fmax(0.0, tap.L - tap.u)
            : tap.state == TP3_TAP_OUT ? fmax(0.0, tap.u) : 0.0;
    }
    if (pins) {                                 /* LAST in the cycle: cycle-ns holds everything tp3 did in it, the pins too */
        const long long t_cycle1 = rtapi_get_time();
        cycle_limit(t_cycle1 - t_cycle0);
        TP3_PIN_SET(pins->cycle_ns, (rtapi_s32)(t_cycle1 - t_cycle0));
        if (diag) TP3_PIN_SET(pins->post_ns, diag_ns32(t_cycle1 - t_exec1));
    }
    return 0;
}

int tpPause(TP_STRUCT * tp)
{
    if (!tp) {
        return -1;
    }
    if (x3_drive) {
        if (x3s.st == TP3_X3_ST_PENDING || x3s.st == TP3_X3_ST_FOLLOW || x3s.held_land_rs)
            x3s.held_land_pause = 1;
        x3s.pause_resumed = 0;
        x3s.stopped.permitted = 0;
    }
    tp->pausing = 1;
    return 0;
}

int tpResume(TP_STRUCT * tp)
{
    if (!tp) {
        return -1;
    }
    if (x3_drive && tp->pausing && !tp->aborting &&
        (x3s.st == TP3_X3_ST_PENDING || x3s.st == TP3_X3_ST_FOLLOW ||
         x3s.st == TP3_X3_ST_REST))
        x3s.pause_resumed = 1;
    tp->pausing = 0;
    return 0;
}

int tpAbort(TP_STRUCT * tp)
{
    if (!tp) {
        return -1;
    }
    again_drop();                       /* a Stop: what was to go on ends here */
    /* the executor brakes with the verified stop law and discards the
     * queue once at rest (tpRunCycle) */
    if (refusal.state == REF_RETURNED && refusal.owner == tp &&
        refusal.epoch == ex.epoch && refusal.tick == x2s.n && refusal.iseq == iseq_next &&
        refusal.motion_id == tp->nextId && mot_status &&
        mot_status->commandNumEcho == refusal.command_num &&
        mot_status->commandEcho == (refusal.kind == TP3_IN_LINE ? EMCMOT_SET_LINE :
                                    refusal.kind == TP3_IN_ARC ? EMCMOT_SET_CIRCLE : EMCMOT_RIGID_TAP) &&
        mot_status->commandStatus == (refusal.kind == TP3_IN_TAP ?
                                      EMCMOT_COMMAND_OK : EMCMOT_COMMAND_BAD_EXEC)) {
        uint64_t expected = x3s.gr_live ? TP3_XW(TP3_XW_GRANT, x3s.gr_tok) : TP3_XW_NONE;
        uint64_t old = tp3_x3_revoke(&x3s, TP3_X3_RV_ABORT);
        /* A competing COMMIT voids retirement of this LAND. The matching
         * stock move refusal still needs its POSITION cleanup at rest. */
        refusal.receipt_eligible = old == expected;
        refusal.state = REF_ABORTING;
    } else {
        /* Both an operator abort and the refusal's task-error handler call
         * this entry with the same TP. Neither the error flag nor REF_IDLE
         * identifies which command task was answering. */
        refusal.state = REF_NONE;
    }
    if (segi && refusal.owner) /* Retire any published target before arming this abort. */
        atomic_store_explicit(&segi->refusal.target, 0, memory_order_release);
    if (mot_status && (mot_status->plannerFault || mot_status->syncOverrunSpindle)) {
        told = 1;                       /* motion ends the program */
    }
    tp->aborting = 1;
    tp->syncdio.anychanged = 0;
    tp->syncdio.dio_mask = 0;
    tp->syncdio.aio_mask = 0;
    return 0;
}

/* Task ends the queued path.  Called from the command handler in the
 * servo thread, after the last move's prod release (queue_move); stores iseq_next as the fence, so
 * end_iseq == prod at this time.  Idempotent; monotone in an epoch (iseq_next only grows).  Nothing of this
 * epoch to end, an abort under way or a FAULT: the word is left alone.  O(1), no loop, no print. */
int tpEndOfPath(TP_STRUCT * const tp)
{
    if (!tp) {
        return -1;
    }
    if (!segi || tp->aborting || ex.st == TP3_FAULT || iseq_next == iseq_epoch0) {
        return 0;
    }
    atomic_store_explicit(&segi->end_iseq, iseq_next, memory_order_release);
    return 0;
}

static int queue_move(TP_STRUCT * const tp, int kind, EmcPose const *end, PmCartesian const *center,
        PmCartesian const *normal, int turn, int canon_motion_type, double vel, double ini_maxvel,
        double acc, double ini_maxjerk, unsigned char enables, char atspeed, struct state_tag_t tag,
        double tscale);

int tpAddRigidTap(TP_STRUCT * const tp, EmcPose end, double vel, double ini_maxvel,
        double acc, double ini_maxjerk, unsigned char enables, double scale,
        struct state_tag_t tag)
{
    if (!tp || !segi) {
        return TP_ERR_FAIL;
    }
    if (tp->synchronized != TC_SYNC_POSITION) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: a rigid tap needs spindle position synchronization\n");
        told = 1;                       /* motion's answer to Task does not say that a tap was refused, only its error flag does */
        return TP_ERR_FAIL;
    }
    if (!(scale > 0.0 && scale < 1e6)) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: rigid tapping refused: the spindle scale %g for the way back has to be above 0 and below 1000000\n", scale);
        told = 1;
        return TP_ERR_FAIL;
    }
    /* the tap comes back to where it starts: canon's position stays
     * there, and so does the goal of the next move (stock: no canonical
     * motion type) */
    EmcPose start = tp->goalPos;
    int r = queue_move(tp, TP3_IN_TAP, &end, 0, 0, 0, 0, vel, ini_maxvel, acc, ini_maxjerk, enables, 1, tag,
            scale);
    if (r == TP_ERR_OK) {
        tp->goalPos = start;
    } else if (r < 0) {
        told = 1;
    }
    return r;
}

static int intake_full(void)
{
    uint64_t p = atomic_load_explicit(&segi->intake.prod, memory_order_relaxed);
    uint64_t c = atomic_load_explicit(&segi->intake.cons, memory_order_acquire);
    return p - c >= TP3_INTAKE_SLOTS || iseq_next - iseq_done >= TP3_INTAKE_SLOTS - 1;
}

static int checked_refusal_rest(TP_STRUCT *tp, int kind)
{
    tpn_vec pose;
    uint64_t cfg = atomic_load_explicit(&segi->lim_cur, memory_order_relaxed);
    if (segi->h.checked_writer != 1u || !x1.scout_enabled || !x3_drive || x3_test ||
        !mot_status || mot_status->motion_state != EMCMOT_MOTION_COORD ||
        x3s.ex_epoch != ex.epoch || x1.epoch != x3s.xe || x3s.sp.cfg_id != cfg ||
        lim_L != x3s.sp.L || tp->reverse_run != TC_DIR_FORWARD ||
        tp->aborting || ex.abort_latched || ex.st == TP3_FAULT || ex.fault_pending ||
        x3s.drv_req || drv_fault_level || x3s.ffault || x3s.fault_pending3 ||
        x3s.abort_pending || pose_held || ex.land_active || tap.state != TP3_TAP_IDLE ||
        x4_bits(ex.x.v) || x4_bits(ex.x.a) || iseq_next != iseq_done ||
        x2s.qh != x2s.qt || x2s.nstep_q || x2s.closed || x2s.proposal.sid || x2s.takeover_ok ||
        x2s.st == TP3_X2_ST_WAIT || x1.ph != TP3_X1_IDLE ||
        atomic_load_explicit(&segv->chunks.prod, memory_order_acquire) != ex.consumer_next ||
        atomic_load_explicit(&segv->steps.prod, memory_order_acquire) !=
        atomic_load_explicit(&segv->steps.cons, memory_order_relaxed) ||
        atomic_load_explicit(&segv->cells.cprod, memory_order_acquire) != x1.ccons ||
        atomic_load_explicit(&segi->intake.cons, memory_order_acquire) !=
        atomic_load_explicit(&segi->intake.prod, memory_order_relaxed)) return 0;

    tpnVecFromPose(&pose, &tp->currentPos);
    if (!tp3_exec_pose_ok(&pose)) return 0;
    if (x3s.st == TP3_X3_ST_REST) {
        const tp3_x2_slot *e = x3s.lat_slot;
        uint64_t word = atomic_load_explicit(&segi->x3_req, memory_order_acquire);
        if (!x3s.rest_valid || !x3s.lat_valid || x3s.lat_bad || !x3s.rest_seq ||
            x3s.rest_reason != TP3_X3_RS_END || x3s.land_rest_seq != x3s.rest_seq ||
            x3s.land_xe != x3s.xe || x3s.land_xbits != x4_bits(ex.x.s) ||
            x4_bits(x3s.rest_x) != x3s.land_xbits || !ex.stream_drive || !ex.stream_rest ||
            (word != (x3s.gr_live ? TP3_XW(TP3_XW_GRANT, x3s.gr_tok) : TP3_XW_NONE)) ||
            !e || e != &x3s.lat_copy || !(e->m.flags & TP3_X1_F_LAND) ||
            e->m.epoch != x3s.xe || e->m.sid != x3s.lat_sid || e->W[3] != x3s.rest_g ||
            e->W[TP3_X1_W_CFG] != cfg || !e->W[TP3_X1_W_JOB] || !e->W[TP3_X1_W_PUB])
            return 0;
        /* The glue last evaluated this same piece at the LAND coordinate. */
        const tp3_xpiece *piece = ex.npc > 0 ?
            &ex.pc[(ex.pc_head + ex.npc - 1) % TP3_MAX_PIECES] : NULL;
        tpn_vec executed;
        if (!piece || piece->p.kind == TP3_PIECE_NONE || piece->s1 != ex.x.s) return 0;
        tp3_exec_piece_pose(piece, ex.x.s, &executed, NULL);
        if (memcmp(&executed, &pose, sizeof pose)) return 0;
        refusal.land_job = e->W[TP3_X1_W_JOB];
        refusal.land_sid = e->m.sid;
        refusal.land_xe = x3s.xe;
        refusal.land_rs = x3s.land_rest_seq;
        refusal.land_x = x4_bits(ex.wire_s1);   /* the end as the planner and the start record name it (tp3_frame.h) */
    } else if (refusal.state != REF_IDLE || refusal.owner != tp ||
               refusal.epoch != ex.epoch || refusal.xe != x3s.xe || refusal.cfg != cfg ||
               refusal.limits != lim_L || refusal.iseq != iseq_next ||
               x3s.st != TP3_X3_ST_IDLE || x2s.st != TP3_X2_ST_NOSTREAM ||
               x3s.gr_live || atomic_load_explicit(&segi->x3_req, memory_order_acquire) != TP3_XW_NONE ||
               x3s.lat_valid || x3s.land_rest_seq || x2s.tail_sid ||
               (ex.stream_drive && (!ex.stream_rest || x3_drv_kind != TP3_X3_DK_HOLD)) ||
               ex.st != TP3_IDLE || ex.npc || ex.nlook || x4_bits(ex.x.s) ||
               !ex.have_anchor || memcmp(&pose, &ex.anchor, sizeof pose) ||
               memcmp(&pose, &refusal.pose, sizeof pose)) {
        return 0;
    }
    refusal.owner = tp;
    refusal.epoch = ex.epoch;
    refusal.xe = x3s.xe;
    refusal.cfg = cfg;
    refusal.limits = lim_L;
    refusal.tick = x2s.n;
    refusal.iseq = iseq_next;
    refusal.pose = pose;
    refusal.kind = kind;
    refusal.motion_id = tp->nextId;
    refusal.command_num = mot_status->commandNumEcho;
    refusal.state = REF_RETURNED;
    return 1;
}

/* the spindle speed (rev/s) a move that follows the spindle is planned with: the commanded speed (S word; the largest speed of G96); the move itself has no part in it */
static double ref_speed(const TP_STRUCT *tp)
{
    const double n = fabs(mot_status->spindle_status[tp->spindle.spindle_num].speed) / 60.0;
    return n < REV_TOP && tp3_isfinite(1.0 / n) ? n : REV_TOP;       /* also for no speed, or one whose inverse is no number */
}

/* the feed of such a move at n rev/s; at TP3_V_MAX and above the limits of the machine decide anyway */
static double ref_feed(const TP_STRUCT *tp, double n)
{
    const double v = n * tp->uu_per_rev;
    return v < TP3_V_MAX ? v : TP3_V_MAX;
}

/* A fault has ended the program: motion has stopped it (tpAbort) and set its error flag; Task looks at that flag once in a cycle of its own. A line it has sent in between is not
 * taken: the queue is gone, the line would start from here, past all the moves that went with it, and motion would clear the flag. Until Task's Stop has cleared it */
int tp3_program_over(void)
{
    if (told && !(mot_status->motionFlag & EMCMOT_MOTION_ERROR_BIT)) {
        told = 0;
    }
    return told;
}

/* What the feed of a move counts: 0 X Y Z, else 1 U V W, else 2 A B C (tp3_rprime_leg_group). more: something else moves beside it. way: how many times as long a line is over all axes (tp3_rprime_way), the measure of the
 * planner */
static int feed_group(int kind, EmcPose const *p, EmcPose const *q, int *more, double *way)
{
    double const x = q->tran.x - p->tran.x, y = q->tran.y - p->tran.y, z = q->tran.z - p->tran.z;
    double const a = q->a - p->a, b = q->b - p->b, c = q->c - p->c, u = q->u - p->u, v = q->v - p->v, w = q->w - p->w;
    double const xyz = x * x + y * y + z * z, uvw = u * u + v * v + w * w, abc = a * a + b * b + c * c;
    int const grp = kind == TP3_IN_ARC || xyz > 1e-18 ? 0 : uvw > 1e-18 ? 1 : 2;
    *more = grp == 0 ? uvw + abc > 0.0 : grp == 1 ? xyz + abc > 0.0 : 0;        /* beside A B C there is only a hair, or one of the first two */
    *way = kind == TP3_IN_ARC ? 1.0 : sqrt((xyz + uvw + abc) / (grp == 0 ? xyz : grp == 1 ? uvw : abc));    /* none of them is 0: a move without length was refused */
    return grp;
}

/* The F of the program in mm/s, for a move on which more goes on than F counts: what LinuxCNC hands over is cut down to the limits of the axes, and beside this move that number is wrong (tp3_rprime_feed).
 * -1 = the move has no such F: a rapid, G93, G95 */
static double program_feed(int canon_motion_type, struct state_tag_t const *tag)
{
    double const f = tag->fields_float[GM_FIELD_FLOAT_FEED] * (tag->packed_flags & (1UL << GM_FLAG_UNITS) ? 25.4 : 1.0) / 60.0;
    return canon_motion_type != EMC_MOTION_TYPE_TRAVERSE && (tag->packed_flags & (1UL << GM_FLAG_FEED_UPM)) && f > 0.0 && f < 1e9 ? f : -1.0;
}

/* the hash of a record: every word in front of it */
static uint64_t intake_hash(tp3_intake const *r)
{
    uint64_t h = TP3_X1_FNV0, u;
    unsigned k;
    for (k = 0; k < TP3_INTAKE_HW; k++) {
        memcpy(&u, (const char *)r + 8u * k, sizeof u);
        h = tp3_x1_hash_word(h, u);
    }
    return h;
}

/* the kinematics and the joints under the limits in force, looked at once for each set of limits; 0 = nobody can drive here (kins_state says why) */
static int kins_fit(void)
{
    if (kins_state == KINS_UNCHECKED || (mot_status && kins_type != mot_status->switchkins_type)) {
        kins_state = kins_check();
        kins_type = mot_status ? mot_status->switchkins_type : -2;
        kins_stopping = 0;
        kins_show();                    /* before the move goes to the planner */
    }
    return kins_state == KINS_OK;
}

/* the top speed of a move of a thread, as the planner forms it (move_limits): the limit of the path from canon and that of every axis */
static double thread_top(tpn_geom const *g, double ini_maxvel, tpn_axlim const *ax)
{
    double top = ini_maxvel > 0.0 ? ini_maxvel : TPN_BIG;
    int i;
    for (i = 0; i < TPN_NAX && g->type == TPN_LINE; i++) {
        if (fabs(g->g.v[i]) * top > ax->vel[i]) top = ax->vel[i] / fabs(g->g.v[i]);
    }
    return top;
}

/* ---- the rest of a program is calculated again (struct again) ---- */

/* how far a and b are apart in the three axes from k on */
static double apart(tpn_vec const *a, tpn_vec const *b, int k)
{
    double const x = a->v[k] - b->v[k], y = a->v[k + 1] - b->v[k + 1], z = a->v[k + 2] - b->v[k + 2];
    return sqrt(x * x + y * y + z * z);
}

/* the program lets the axes round the end of this move, within a distance (G64 P) */
static int rounds(tp3_intake const *r)
{
    return r->kind != TP3_IN_TAP && !r->sync && (r->term_cond == TC_TERM_COND_PARABOLIC || r->term_cond == TC_TERM_COND_TANGENT) && r->tolerance > 0.0;
}

/* The place on an arc beside which c lies: the angle from the start on. One turn more or less is the same place, on a circle exactly, on a spiral nearly: only the way that was driven (within half a turn) tells which one it is */
static double arc_angle(tpn_geom const *g, tpn_vec const *c, double way)
{
    double const x = c->v[0] - g->center.x, y = c->v[1] - g->center.y, z = c->v[2] - g->center.z;
    double const a = atan2(x * g->rPerp.x + y * g->rPerp.y + z * g->rPerp.z, x * g->rTan.x + y * g->rTan.y + z * g->rTan.z);     /* both are as long as the radius */
    return a + PM_2_PI * floor((g->angle * fmin(way / g->L, 1.0) - a) / PM_2_PI + 0.5);
}

/* The move with the number i from the place at. There the axes stand: on it, or beside it inside its tolerance (in a rounding, in a curve over short lines). Its rest goes into again.first. Returns the way that is left; 0 = none,
 * below 0 = it cannot be told */
static double again_start(uint64_t i, EmcPose const *at)
{
    tp3_intake *r = &again.first;
    tp3_seg const *sg = seg_of(i);
    tpn_geom g, n;
    tpn_vec c, p;
    double off, way;
    int more;
    *r = segi->intake.slot[i % TP3_INTAKE_SLOTS];
    if (r->iseq > i || (i - r->iseq) % TP3_INTAKE_SLOTS != 0u || r->rhash != intake_hash(r)) {
        return -1.0;                    /* one that did not go over at the last change still has its older number */
    }
    again.grp = sg->grp;
    again.vplan = sg->vplan;
    if (r->kind == TP3_IN_TAP) {
        r->start = *at;
        return tpnLineInit(&n, at, &r->end) ? -1.0 : n.L;       /* a tap that has not begun yet */
    }
    tpnVecFromPose(&c, at);
    if (r->kind == TP3_IN_ARC) {
        double angle, left, turns;
        if (tpnArcInit(&g, &r->start, &r->end, &r->center, &r->normal, r->turn)) return -1.0;
        angle = arc_angle(&g, &c, i == run_of ? run_way : i < run_of ? g.L : 0.0);     /* one in front of the move that runs has all of its way behind it */
        left = g.angle - angle;
        tpnGeomEval(&g, fmin(fmax(angle, 0.0), g.angle) / g.angle * g.L, &p, 0, 0);
        if (left <= 0.0 && g.radius * left * left > fmax(rounds(r) ? r->tolerance : 0.0, 1e-6)) return -1.0;
        if (left > 0.0 && g.radius * (1.0 - cos(0.5 * fmin(left, PM_PI))) > 1e-7) {
            int const back = r->turn < 0;                       /* the sign of turn is the direction */
            r->turn = back ? -1 : 0;
            if (tpnArcInit(&n, at, &r->end, &r->center, &r->normal, r->turn)) return -1.0;
            turns = floor((left - n.angle) / PM_2_PI + 0.5);
            if (!(turns >= 0.0 && turns < 1e6 && fabs(n.angle + turns * PM_2_PI - left) < 1e-3)) return -1.0;
            r->turn = back ? -1 - (int)turns : (int)turns;
            if (tpnArcInit(&n, at, &r->end, &r->center, &r->normal, r->turn)) return -1.0;
        } else {                        /* as good as straight; or the axes stand beside its end, in the rounding there: onto the end, never once round */
            r->kind = TP3_IN_LINE;
            r->turn = 0;
            memset(&r->center, 0, sizeof r->center);
            memset(&r->normal, 0, sizeof r->normal);
        }
    } else {
        double u = 0.0;
        int k;
        if (tpnLineInit(&g, &r->start, &r->end)) return -1.0;
        for (k = 0; k < 3; k++) {       /* along the axes whose way is the length of the move: X Y Z, else U V W, else A B C */
            int const j = k == 0 ? 0 : k == 1 ? 6 : 3;
            if (g.g.v[j] * g.g.v[j] + g.g.v[j + 1] * g.g.v[j + 1] + g.g.v[j + 2] * g.g.v[j + 2] > 0.5) {
                u = (c.v[j] - g.p0.v[j]) * g.g.v[j] + (c.v[j + 1] - g.p0.v[j + 1]) * g.g.v[j + 1] + (c.v[j + 2] - g.p0.v[j + 2]) * g.g.v[j + 2];
                break;
            }
        }
        tpnGeomEval(&g, fmin(fmax(u, 0.0), g.L), &p, 0, 0);
    }
    r->start = *at;
    off = fmax(apart(&c, &p, 0), apart(&c, &p, 6));
    if (r->kind == TP3_IN_LINE && tpnLineInit(&n, at, &r->end)) {
        return 0.0;
    }
    if (rounds(r) && off > 2.0 * r->tolerance + 1e-6) {
        return -1.0;                    /* far beside its way: from here it would be another path */
    }
    /* So far the axes stand beside the programmed way. Up to the end of this move that goes down to 0, and a rounding there takes half of the move at most: with what is left of the tolerance it stays inside. Nothing left: an exact stop */
    if (rounds(r) && off > 1e-9) {
        if (off < 0.9 * r->tolerance) r->tolerance -= off;
        else r->term_cond = TC_TERM_COND_STOP;
    }
    off = apart(&c, &p, 3);
    if (r->ang_tolerance > 0.0 && off > 1e-9) {
        if (off < 0.9 * r->ang_tolerance) r->ang_tolerance -= off;
        else r->term_cond = TC_TERM_COND_STOP;
    }
    again.grp = feed_group(r->kind, &r->start, &r->end, &more, &way);
    again.vplan = sg->vel * way;
    if (!r->sync) r->fword = more ? sg->fprog : 0.0;
    return n.L;
}

/* does a move still have to wait for the spindle or to switch outputs before it begins? */
static int again_owes(uint64_t i) { return i >= iseq_started && (seg_of(i)->atspeed || seg_of(i)->syncdio.anychanged); }

/* May the first move be left out? Its end, and all of the way that is left to it, lie inside its own tolerance: a way there and round a sharp corner would be a hop beside the path. Never one that still owes something: it is driven, however short it is */
static int again_near(uint64_t i, uint64_t end, double left, EmcPose const *at)
{
    tp3_intake const *r = &segi->intake.slot[i % TP3_INTAKE_SLOTS], *next = &segi->intake.slot[(i + 1u) % TP3_INTAKE_SLOTS];
    tpn_vec c, e;
    if (i + 1u >= end || again_owes(i) || !rounds(r) || next->kind == TP3_IN_TAP || next->sync || next->atspeed ||
        (r->canon_type == EMC_MOTION_TYPE_TRAVERSE) != (next->canon_type == EMC_MOTION_TYPE_TRAVERSE)) return 0;      /* there the axes stop at the corner itself */
    if (r->kind == TP3_IN_ARC && left > r->tolerance) return 0;                 /* the end of a full circle is where it began */
    tpnVecFromPose(&c, at);
    tpnVecFromPose(&e, &r->end);
    return apart(&c, &e, 0) <= r->tolerance && apart(&c, &e, 6) <= r->tolerance && apart(&c, &e, 3) <= (r->ang_tolerance > 0.0 ? r->ang_tolerance : 1e-9);
}

/* A limit of 0 counts as none (tp3_axis_limits). An axis or a joint that had one must not lose it this way */
static int limit_gone(void)
{
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        if ((eff_v[i] > 0.0 && !(axis_vel(i) > 0.0)) || (eff_a[i] > 0.0 && !(axis_acc(i) > 0.0))) return 1;
    }
    for (i = 0; i < kins_n; i++) {
        int const k = kins_map[i];
        if ((eff_v[k] > 0.0 && !(joint_vel(i) > 0.0)) || (eff_a[k] > 0.0 && !(joint_acc(i) > 0.0))) return 1;
    }
    for (i = 0; i < kins_rows; i++) {
        if ((row_lim[0][i] > 0.0 && !(joint_vel(i) > 0.0)) || (row_lim[1][i] > 0.0 && !(joint_acc(i) > 0.0))) return 1;
    }
    return 0;
}

/* it cannot go on: the program ends, as it always did before */
static void again_ends(TP_STRUCT * const tp, const char *why)
{
    again_drop();
    tp->aborting = 1;                   /* what is over there already is not driven */
    mot_status->plannerFault = 1;
    rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: a limit was lowered, and the program cannot go on from here (%s): it ends; the new limit counts from now on\n", why);
}

/* the axes stand, the executor has thrown the old path away: a new one begins here, under the limits of now */
static void again_stand(TP_STRUCT * const tp)
{
    int const pausing = tp->pausing;
    uint64_t const end = iseq_next + again.more;
    uint64_t from = ex.seg_done_next < iseq_next ? ex.seg_done_next : iseq_next, i;
    const char *why = 0;
    if (from < iseq_done) from = iseq_done;
    again.less += x3s.cnt[TP3_X3_C_TRIG_ABORT] - again.stops;
    if (ex.faults != again.faults || again.pending || pose_held) {
        why = "a fault on the way to the standstill";
    } else if (iseq_started < from) {
        why = "outputs of moves that are over have not switched yet";
    } else if (limit_gone()) {
        why = "a limit is 0 now";
    } else if (from < end) {
        uint64_t const behind = again.front == from && end - from < TP3_INTAKE_SLOTS - 1u ? from : 0u;
        double left;
        if (behind) from--;             /* in a rounding, before its middle: the move in front of the corner is the first one, up to the corner */
        left = again_start(from, &tp->currentPos);
        if (left == 0.0 && again_owes(from)) left = -1.0;       /* no way is left to it and nothing to begin with */
        if (left == 0.0 || (left > 0.0 && again_near(from, end, left, &tp->currentPos))) {
            double const next = from + 1u < end ? again_start(from + 1u, &tp->currentPos) : left == 0.0 ? 1.0 : 0.0;     /* the last one of all may be over */
            if (next > 0.0) {
                from++;
                left = next;
            } else {
                left = left == 0.0 ? -1.0 : again_start(from, &tp->currentPos);
            }
        }
        if (!(left > 0.0)) why = "what is left of a move cannot be told";
        if (behind && from + 1u == behind) {
            seg_of(from)->id = seg_of(behind)->id;              /* shown is the move behind the corner already, and so it stays: no line comes back */
            seg_of(from)->tag = seg_of(behind)->tag;
        }
        for (i = from; i < iseq_started && i < end; i++) {      /* their outputs have switched. BOUND: the moves the axes have entered, two of them */
            seg_of(i)->syncdio.anychanged = 0;
        }
    }
    if (!again.more) again.goal = tp->goalPos;
    again_drop();
    if (!why && from < end) {
        again.on = 2;
        again.fresh = 1;
        again.more = end - from;
        iseq_next = from + TP3_INTAKE_SLOTS;
    }
    forget_queue(tp);                   /* the new path is known to planner and checker from here on */
    if (why) {
        again_ends(tp, why);
        return;
    }
    tp->pausing = pausing;
    if (again.on == 2) {
        /* behind the new path, never before it: whoever sees this number sees the new path, too. From here on the old numbers are out of the range that may be read, so their slots may be written */
        atomic_store_explicit(&segi->intake.prod, iseq_next, memory_order_release);
        cfg_take();
        again_hand(tp);
    }
}

/* the next move goes over: the same slot in both tables, a new number, the limits of now */
static int again_one(TP_STRUCT * const tp)
{
    uint64_t const old = iseq_next - TP3_INTAKE_SLOTS;
    tp3_intake *slot = &segi->intake.slot[iseq_next % TP3_INTAKE_SLOTS];
    tp3_seg *sg = seg_of(iseq_next);
    tp3_intake r;
    int i;
    if (again.fresh) {
        again.fresh = 0;
        r = again.first;
        sg->kind = r.kind;
        sg->grp = again.grp;
        sg->vplan = again.vplan;
    } else {
        r = *slot;
        if (r.iseq > old || (old - r.iseq) % TP3_INTAKE_SLOTS != 0u || r.rhash != intake_hash(&r)) return -1;
    }
    if (memcmp(&r.start, &tp->goalPos, sizeof r.start) != 0) return -1;         /* every move begins where the one before it ends */
    r.iseq = iseq_next;
    r.epoch = ex.epoch;
    r.cfg_id = (uint64_t)cfg_epoch;
    r.ini_maxjerk = lower_jerk(r.ini_maxjerk, eff_path_j);
    for (i = 0; i < TPN_NAX; i++) {
        r.ax_vel[i] = eff_v[i];
        r.ax_acc[i] = eff_a[i];
        r.ax_jerk[i] = eff_j[i];
    }
    r.rhash = intake_hash(&r);
    *slot = r;
    atomic_store_explicit(&segi->intake.prod, iseq_next + 1u, memory_order_release);
    tp3_axis_limits(eff_v, eff_a, eff_j, r.planner_type, tp->cycleTime, &sg->ax);
    if (sg->sync == TC_SYNC_POSITION) {
        tpn_geom g;
        if (tpnLineInit(&g, &r.start, &r.end) == 0) sg->vmax = thread_top(&g, r.ini_maxvel, &sg->ax);
    }
    if (r.kind != TP3_IN_TAP) tp->goalPos = r.end;          /* behind a rigid tap the tool stands where it began (tpAddRigidTap) */
    tp->done = 0;
    cfg_path = cfg_epoch;
    iseq_next++;
    again.more--;
    return 0;
}

/* a small portion in every cycle: one move in 125 us, four at most. BOUND: 4 records of 69 words, and what kins_fit looks at once for a set of limits */
static void again_hand(TP_STRUCT * const tp)
{
    int n = tp->cycleTime < 0.2e-3 ? 1 : tp->cycleTime < 0.4e-3 ? 2 : 4;
    if (kins_type != mot_status->switchkins_type) {
        again_ends(tp, "the kinematics were switched");
        return;
    }
    if (!kins_fit()) {
        again_ends(tp, kins_text(kins_state));
        return;
    }
    for (; n > 0 && again.more > 0; n--) {
        if (iseq_next - atomic_load_explicit(&segi->intake.cons, memory_order_acquire) >= TP3_INTAKE_SLOTS) {
            return;                     /* the planner still has the old one of this slot; it lets go of it when it sees the new path */
        }
        if (again_one(tp) != 0) {
            again_ends(tp, "a move that waits is damaged");
            return;
        }
    }
    if (!again.more) {
        again.on = 0;
        again.n++;
        if (again.last) {
            atomic_store_explicit(&segi->end_iseq, iseq_next, memory_order_release);
        }
    }
}

/* one move into the intake ring and the segment table (O(1), no planning) */
static int queue_move(TP_STRUCT * const tp, int kind, EmcPose const *end, PmCartesian const *center,
        PmCartesian const *normal, int turn, int canon_motion_type, double vel, double ini_maxvel,
        double acc, double ini_maxjerk, unsigned char enables, char atspeed, struct state_tag_t tag,
        double tscale)
{
    int i;
    if (tp3_program_over()) {
        return TP_ERR_FAIL;
    }
    if (ex.st == TP3_FAULT) {
        /* S15: a FAULT recovers only by an abort; motion reports the refused move and aborts (task aborts the program) */
        return TP_ERR_FAIL;
    }
    if (tp->aborting) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: move refused: a Stop is still under way\n");
        return TP_ERR_FAIL;
    }
    if (cfg_path != cfg_epoch && iseq_next > iseq_epoch0 && iseq_next == iseq_done && ex.x.v == 0.0 && ex.x.a == 0.0 && !ex.land_active && tap.state == TP3_TAP_IDLE && !ex.fault_pending) {
        const int pausing = tp->pausing;
        new_epoch_now(tp);              /* the limits have changed at the standstill before this move: no part of a path follows one with others, so a new path begins */
        tp->pausing = pausing;
    }
    if (x3_drive && (enables & AF_ENABLED) && !x4_af_admitted()) {  /* adaptive feed: only under the complete checked X4 contract */
        return tp3_refuse("adaptive feed (M52 P1) in this mode of the planner (M52 P0 switches it off)");
    }
    if (!eff_valid && axis_vel && axis_acc && axis_jerk) {
        cfg_take();                            /* the first move: the limits reported now are the first epoch */
    }
    if (!eff_valid) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: move refused: LinuxCNC did not hand over the limits of the axes\n");
        return TP_ERR_FAIL;
    }
    if (period_state != TP3_PERIOD_OK) {        /* C1 */
        period_report();
        return TP_ERR_FAIL;
    }
    if (!kins_fit()) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: move refused: %s (joint %d, axis %d)\n", kins_text(kins_state), kins_joint, kins_axis);
        return TP_ERR_FAIL;
    }
    /* the planner must have started (H22); tpRunCycle may not have run yet
     * outside coordinated mode, so read its counter here; the executor's
     * timeout covers a planner that dies later */
    if (atomic_load_explicit(&segi->chunk_hb, memory_order_relaxed) == 0) {   /* S0: the planner's beat in the Seg-I producer-counter block */
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: move refused: nothing heard from the program tp3planner yet (lib/hallib/tp3.hal starts it)\n");
        return TP_ERR_FAIL;
    }
    if (tp->synchronized && (tp->spindle.spindle_num < 0 || tp->spindle.spindle_num >= mot_config->numSpindles
            || !(tp->uu_per_rev > 0.0 && tp->uu_per_rev < 1e9))) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: move refused: it follows spindle %d with %g per revolution. The spindle has to exist, the distance to be above 0\n",
                tp->spindle.spindle_num, tp->uu_per_rev);
        return TP_ERR_FAIL;
    }
    if (!emcPoseValid(end)) {
        return TP_ERR_INVALID;
    }
    /* the same zero-length test the planner applies, so every record the
     * planner receives is one it can plan */
    tpn_geom g;
    if (kind != TP3_IN_ARC ? tpnLineInit(&g, &tp->goalPos, end)
            : tpnArcInit(&g, &tp->goalPos, end, center, normal, turn)) {
        return TP_ERR_ZERO_LENGTH;
    }
    /* feed per revolution under the stream drive is played as a feed move, also in an arc */
    const int per_rev = x3_drive && tp->synchronized == TC_SYNC_VELOCITY && mot_config->limitVel > 0.0;
    const int row_sync = per_rev ? TC_SYNC_NONE : tp->synchronized;
    /* The checked intake cannot supply synchronized LINE cells or seal
     * ARC/TAP geometry. Report that ordinary admission failure here when
     * the caller submits the next move at a verified checked rest. Sending
     * an unsupported shape to the online judge would raise DQ_JUDGE. */
    if (x4_nonstream_row(kind, row_sync) && !own_row(kind, row_sync) && checked_refusal_rest(tp, kind)) {
        rtapi_print_msg(RTAPI_MSG_WARN,
            "tp3mod: move refused: this planner cannot run it here. For a report: kind %d sync %d move %llu xe %llu sid %llu rest_seq %llu\n",
            kind, tp->synchronized, (unsigned long long)iseq_next,
            (unsigned long long)x3s.xe, (unsigned long long)refusal.land_sid,
            (unsigned long long)refusal.land_rs);
        return TP_ERR_FAIL;
    }
    if (intake_full()) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: move refused: too many moves wait\n");
        return TP_ERR_FAIL;
    }

    refusal.state = REF_NONE;
    /* one reference speed for all moves in feed per revolution between two spindle words (a new S word waits for the motion): the factor does not jump from one move to the next */
    const int rev_edge = per_rev != (rev_ref > 0.0);
    if (!per_rev) {
        rev_ref = 0.0;
    } else if (rev_edge || iseq_done == iseq_next) {
        rev_ref = ref_speed(tp);
    }
    if (per_rev) {
        vel = ref_feed(tp, rev_ref);
    } else if (own_row(kind, tp->synchronized)) {
        vel = ref_feed(tp, ref_speed(tp));      /* a thread's real feed: pitch x commanded speed. canon sends 0 or the F word; the follower does not read it */
    }
    uint64_t p = atomic_load_explicit(&segi->intake.prod, memory_order_relaxed);
    tp3_intake *r = &segi->intake.slot[p % TP3_INTAKE_SLOTS];
    memset(r, 0, sizeof(*r));
    r->iseq = iseq_next;
    r->epoch = ex.epoch;
    r->kind = kind;
    r->canon_type = canon_motion_type | (per_rev && canon_motion_type != EMC_MOTION_TYPE_TRAVERSE ? TP3_CT_PER_REV : 0);
    r->x4_er = (uint64_t)(unsigned char)enables |
        ((uint64_t)(canon_motion_type == EMC_MOTION_TYPE_TRAVERSE ? TP3_X4_ROUTE_RAPID : TP3_X4_ROUTE_FEED) << 8);
    r->term_cond = tp->termCond;
    r->tolerance = tp->tolerance;
    r->start = tp->goalPos;
    r->end = *end;
    if (kind == TP3_IN_ARC) {
        r->center = *center;
        r->normal = *normal;
        r->turn = turn;
    }
    r->vel = vel;
    r->ini_maxvel = ini_maxvel;
    r->acc = acc;
    r->ini_maxjerk = lower_jerk(ini_maxjerk, eff_path_j);       /* as LinuxCNC's planner */
    for (i = 0; i < TPN_NAX; i++) {             /* the effective limits of this configuration epoch (section 3) */
        r->ax_vel[i] = eff_v[i];
        r->ax_acc[i] = eff_a[i];
        r->ax_jerk[i] = eff_j[i];
    }
    r->cycle_time = tp->cycleTime;
    r->max_feed_scale = (per_rev ? REV_ROOM : 1.0) * mot_config->maxFeedScale;
    r->planner_type = mot_status->planner_type;
    r->atspeed = atspeed || rev_edge;           /* outside realtime this word only means: an exact stop before the move (tp3_must_stop); also where feed per revolution begins or ends */
    int more;
    double way;
    int const grp = feed_group(kind, &r->start, end, &more, &way);
    r->sync = row_sync;
    r->spindle = tp->spindle.spindle_num;
    if (r->sync) {
        r->uu_per_rev = tp->uu_per_rev;
    } else if (more) {
        r->fword = program_feed(canon_motion_type, &tag);
    }
    if (kind == TP3_IN_TAP) {
        r->tap_scale = tscale;
    } else {
        r->ang_tolerance = tp->angular_tolerance;
    }
    r->cfg_id = (uint64_t)cfg_epoch;            /* S0 (2a fix 11): the record names its configuration epoch and carries RT's hash (~75 words, once per move) */
    r->rhash = intake_hash(r);
    atomic_store_explicit(&segi->intake.prod, p + 1, memory_order_release);

    tp3_seg *sg = seg_of(iseq_next);
    sg->id = tp->nextId;
    sg->tag = tag;
    sg->fprog = program_feed(canon_motion_type, &tag);
    sg->canon_type = canon_motion_type;
    sg->enables = enables;
    sg->grp = grp;
    sg->atspeed = atspeed;
    sg->vel = vel;
    sg->vplan = vel * way;
    sg->end = *end;
    sg->sync = row_sync;
    sg->spindle = tp->synchronized ? tp->spindle.spindle_num : 0;
    sg->upr = tp->synchronized && !per_rev ? tp->uu_per_rev : 0.0;
    sg->angle = tp->synchronized == TC_SYNC_POSITION ? tp->spindle.pending_offset : 0.0;
    sg->per = per_rev ? 1.0 / rev_ref : 0.0;
    sg->kind = kind;
    sg->tap_scale = tscale;
    tp3_axis_limits(eff_v, eff_a, eff_j, mot_status->planner_type, tp->cycleTime, &sg->ax);   /* C4 */
    if (row_sync == TC_SYNC_POSITION) {
        sg->vmax = thread_top(&g, ini_maxvel, &sg->ax);
    }
    if (tp->syncdio.anychanged) {
        sg->syncdio = tp->syncdio;
        tp->syncdio.anychanged = 0;
        tp->syncdio.dio_mask = 0;
        tp->syncdio.aio_mask = 0;
    } else {
        sg->syncdio.anychanged = 0;
    }
    iseq_next++;
    cfg_path = cfg_epoch;

    tp->goalPos = *end;
    tp->depth = (int)(iseq_next - iseq_done);
    tp->done = 0;
    return TP_ERR_OK;
}

int tpAddLine(TP_STRUCT * const tp, EmcPose end, int canon_motion_type,
        double vel, double ini_maxvel, double acc, double ini_maxjerk, double vlimit_scale,
        unsigned char enables, char atspeed, int indexrotary, struct state_tag_t tag)
{
    if (!tp || !segi) {
        return TP_ERR_FAIL;
    }
    (void)vlimit_scale;                 /* what the velocity slider counts follows from the axes that move (tp3_rprime.h, slide) */
    if (indexrotary != -1) {
        return tp3_refuse("motion of a locking rotary indexer");
    }
    return queue_move(tp, TP3_IN_LINE, &end, 0, 0, 0, canon_motion_type, vel, ini_maxvel, acc,
            ini_maxjerk, enables, atspeed, tag, 0.0);
}

int tpAddCircle(TP_STRUCT * const tp, EmcPose end, PmCartesian center,
        PmCartesian normal, int turn, int canon_motion_type, double vel,
        double ini_maxvel, double acc, double ini_maxjerk, double vlimit_scale,
        unsigned char enables, char atspeed, struct state_tag_t tag)
{
    (void)vlimit_scale;                 /* as in tpAddLine */
    if (!tp || !segi) {
        return TP_ERR_FAIL;
    }
    return queue_move(tp, TP3_IN_ARC, &end, &center, &normal, turn, canon_motion_type, vel, ini_maxvel,
            acc, ini_maxjerk, enables, atspeed, tag, 0.0);
}

int tpGetPos(TP_STRUCT const * const tp, EmcPose * const pos)
{
    if (!tp || !pos) {
        return -1;
    }
    *pos = tp->currentPos;
    return 0;
}

int tpGetGoalPos(TP_STRUCT const * const tp, EmcPose * const pos)
{
    if (!tp || !pos) {
        return TP_ERR_FAIL;
    }
    *pos = again.more > 0 ? again.goal : tp->goalPos;
    return TP_ERR_OK;
}

/* moves in joint space (G53.4 to G53.7): none is ever queued here */
int tpAddJointLine(TP_STRUCT * const tp, const double *start, const double *end, int num_joints, EmcPose world_end,
        int canon_motion_type, double vel, double ini_maxvel, double acc, double ini_maxjerk, unsigned char enables,
        struct state_tag_t tag)
{
    (void)tp; (void)start; (void)end; (void)num_joints; (void)world_end; (void)canon_motion_type; (void)vel; (void)ini_maxvel;
    (void)acc; (void)ini_maxjerk; (void)enables; (void)tag;
    return tp3_refuse("a move in joint space (G53.4 to G53.7)");
}

int tpGetJointPos(TP_STRUCT const * const tp, double * const joints)
{
    (void)tp; (void)joints;
    return 0;
}

int tpTakeJointEnd(TP_STRUCT * const tp, double * const joints)
{
    (void)tp; (void)joints;
    return 0;
}

int tpJointSegmentsQueued(TP_STRUCT const * const tp)
{
    (void)tp;
    return 0;
}

int tpGetQueueEndJoints(TP_STRUCT const * const tp, double * const joints)
{
    (void)tp; (void)joints;
    return 0;
}

int tpIsDone(TP_STRUCT * const tp)
{
    return tp ? tp->done : 1;
}

int tpQueueDepth(TP_STRUCT * const tp)
{
    return tp ? tp->depth : 0;
}

int tpActiveDepth(TP_STRUCT * const tp)
{
    return tp ? tp->activeDepth : 0;
}

int tpGetMotionType(TP_STRUCT * const tp)
{
    return tp ? tp->motionType : 0;
}

int tpSetSpindleSync(TP_STRUCT * const tp, int spindle, double sync, int wait, double angular_offset_degrees)
{
    if (!tp) {
        return -1;
    }
    if (refusal.state == REF_ABORTING || refusal.state == REF_RETURNED)
        refusal.state = REF_NONE;
    /* as stock: wait = velocity mode (G95), otherwise position (G33) */
    if (sync != 0.0) {
        tp->synchronized = wait ? TC_SYNC_VELOCITY : TC_SYNC_POSITION;
        tp->uu_per_rev = sync;
        tp->velocity_mode = wait;
        tp->spindle.spindle_num = spindle;
    } else {
        tp->synchronized = 0;
    }
    tp->spindle.pending_offset = fabs(angular_offset_degrees) / 360.0;      /* its size counts, as in the main stream */
    return 0;
}

int tpSetAout(TP_STRUCT * const tp, unsigned char index, double start, double end)
{
    (void)end;
    if (!tp) {
        return -1;
    }
    if (!mot_config || index >= mot_config->numAIO || index >= EMCMOT_MAX_AIO) {   /* an index outside the configured channels is refused before it touches the pending set (a shift past 63 and a store past aios[]); the text is the immediate path's (emcmotAioWrite). Command context, never per tick */
        rtapi_print_msg(RTAPI_MSG_ERR, "ERROR: index out of range, %d not in [0..%d] (increase num_aio/EMCMOT_MAX_AIO=%d)\n", (int)index,
                        mot_config ? mot_config->numAIO : 0, EMCMOT_MAX_AIO);
        return -1;
    }
    tp->syncdio.anychanged = 1;
    tp->syncdio.aio_mask |= (1ULL << index);
    tp->syncdio.aios[index] = start;
    return 0;
}

int tpSetDout(TP_STRUCT * const tp, int index, unsigned char start, unsigned char end)
{
    (void)end;
    if (!tp) {
        return -1;
    }
    if (!mot_config || index < 0 || index >= mot_config->numDIO || index >= EMCMOT_MAX_DIO) {   /* as tpSetAout; the text is emcmotDioWrite's */
        rtapi_print_msg(RTAPI_MSG_ERR, "ERROR: index out of range, %d not in [0..%d] (increase num_dio/EMCMOT_MAX_DIO=%d)\n", index,
                        mot_config ? mot_config->numDIO : 0, EMCMOT_MAX_DIO);
        return -1;
    }
    tp->syncdio.anychanged = 1;
    tp->syncdio.dio_mask |= (1ULL << index);
    tp->syncdio.dios[index] = start > 0 ? 1 : -1;
    return 0;
}

int tpSetRunDir(TP_STRUCT * const tp, tc_direction_t dir)
{
    if (!tp) {
        return -1;
    }
    if (dir != TC_DIR_FORWARD && dir != TC_DIR_REVERSE) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: invalid run direction %d\n", (int)dir);
        return TP_ERR_FAIL;
    }
    /* as stock, the direction changes only at rest; meanwhile motion
     * holds the feed at 0, and the executor turns its governor at rest.
     * A reverse run goes back over the retained path and stops on every
     * junction the planner published as a stop */
    if ((int)dir != (int)tp->reverse_run && (!exec_at_rest() || tap.state != TP3_TAP_IDLE
            || MOTION_ID_VALID(tp->spindle.waiting_for_atspeed)
            || MOTION_ID_VALID(tp->spindle.waiting_for_index)
            || (x3_drive && x3_drv_kind != TP3_X3_DK_NONE))) {    /* X3Ki (R-23): no direction change while a stream drives the executor */
        return TP_ERR_FAIL;
    }
    if (dir == TC_DIR_REVERSE && x4_af_admitted()) {   /* v15: forward only under the X4 contract. motion's only caller (control.c:421-428, a negative
                                                         * adaptive feed) then sets its adaptive factor to 0: an UNHELD effective zero, which X4 turns into a normal published END / rest, never a
                                                         * reverse speed, an epsilon or a hidden fault. 0 in this source: the original behaviour is kept bit for bit */
        return TP_ERR_FAIL;
    }
    if (dir == TC_DIR_REVERSE && tp->reverse_run != TC_DIR_REVERSE) {
        if (refusal.owner == tp) invalidate_refusal();
        rev_floor_iseq = reverse_floor_record();
    }
    tp->reverse_run = dir;
    reverse_active = dir == TC_DIR_REVERSE;
    return TP_ERR_OK;
}

int tcqFull(TC_QUEUE_STRUCT const * const tcq)
{
    (void)tcq;
    if (!segi) {
        return 1;
    }
    if (reverse_active || again.on) {
        return 1;                       /* no new moves while reversing (reverse_floor), and none while the rest goes over once more */
    }
    uint64_t p = atomic_load_explicit(&segi->intake.prod, memory_order_relaxed);
    uint64_t c = atomic_load_explicit(&segi->intake.cons, memory_order_acquire);
    return p - c >= TP3_INTAKE_SLOTS - TP3_QMARGIN
        || iseq_next - iseq_done >= TP3_INTAKE_SLOTS - TP3_QMARGIN;
}

void tpMotFunctions(void (*pDioWrite)(int, char),
        void (*pAioWrite)(int, double),
        void (*pSetRotaryUnlock)(int, int),
        int (*pGetRotaryUnlock)(int),
        double (*paxis_get_vel_limit)(int),
        double (*paxis_get_acc_limit)(int))
{
    (void)pSetRotaryUnlock; (void)pGetRotaryUnlock;
    dio_write = pDioWrite;
    aio_write = pAioWrite;
    axis_vel = paxis_get_vel_limit;
    axis_acc = paxis_get_acc_limit;
}

void tpMotData(emcmot_status_t *pstatus, emcmot_config_t *pconfig)
{
    mot_status = pstatus;
    mot_config = pconfig;
}

/* Touch only these module-owned static objects, before publishing any segment or pin.
 * The last byte covers an unaligned trailing page. Preserve every byte, including pointer representations. */
static void prefault_object(volatile unsigned char *p, size_t n)
{
    unsigned char b;
    for (size_t i = 0; i < n; i += 4096) {
        b = p[i];
        p[i] = b;
    }
    b = p[n - 1];
    p[n - 1] = b;
}

/*  (X-2a, rt-safety-audit Tm point of the notes): the arc evaluation (tpnGeomEval, tpnGeomEnd) is the first RT use of libm cos / sin; run both once at load, over the
 * argument ranges of glibc's sin / cos (|x| < 0.126, < 0.855, < 2.43, < 1e8), so the lazy PLT binding and the text and table pages are resident before the first arc tick. Load time
 * only, never per tick. The volatile argument and sink keep the compiler from folding or dropping the calls. */
static void libm_warm(void)
{
    volatile double arg[5] = {0.1, 0.5, 1.5, 3.0, 100.0};
    volatile double sink = 0.0;
    int i;
    for (i = 0; i < 5; i++) {
        double x = arg[i];
        sink = cos(x) + sin(x);
    }
    (void)sink;
}

int rtapi_app_main(void)
{
    prefault_object((volatile unsigned char *)&ex, sizeof ex);
    prefault_object((volatile unsigned char *)&seg, sizeof seg);
    prefault_object((volatile unsigned char *)&x1, sizeof x1);
    prefault_object((volatile unsigned char *)&x2s, sizeof x2s);
    prefault_object((volatile unsigned char *)&x3s, sizeof x3s);
    libm_warm();
    tp3mod_id = hal_init("tp3mod");
    if (tp3mod_id < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: hal_init() failed\n");
        return -1;
    }
    /* S0 (2b B3): the four segments; each is zeroed and labelled, magic stays 0 until the end of the load */
    segi = seg_new(TP3_SEG_I, TP3_SEG_I_KEY, sizeof(tp3_seg_i));
    segc_mem = segi ? seg_new(TP3_SEG_C, TP3_SEG_C_KEY, sizeof(tp3_seg_c)) : 0;
    segv = segc_mem ? seg_new(TP3_SEG_V, TP3_SEG_V_KEY, sizeof(tp3_seg_v)) : 0;
    segs = segv ? seg_new(TP3_SEG_S, TP3_SEG_S_KEY, sizeof(tp3_seg_s)) : 0;
    if (!segs) {
        segi = 0;
        seg_delete_all();
        hal_exit(tp3mod_id);
        return -1;
    }
    segsrt = tp3_seg_s_rt_of(segs);
    pins = hal_malloc(sizeof(*pins));
    if (!pins || kins_pins(tp3mod_id)
            || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->cycle_ns, 0, "tp3mod.cycle-ns")
            || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->exec_ns, 0, "tp3mod.exec-ns")
            || hal_pin_new_si32(tp3mod_id, HAL_IN, &pins->cycle_limit, 0, "tp3mod.cycle-limit-ns")
            || hal_pin_new_bool(tp3mod_id, HAL_IN, &pins->cycle_stops, 0, "tp3mod.cycle-limit-stops")
            || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->cycles_over, 0, "tp3mod.cycles-over-limit")
            || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->cycle_longest, 0, "tp3mod.cycle-longest-ns")
            || hal_pin_new_real(tp3mod_id, HAL_OUT, &pins->sync_err, 0.0, "tp3mod.sync-err")
            || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->faults, 0, "tp3mod.faults")
            || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->waiting_planner, 0, "tp3mod.waiting-planner")
            || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->fault_why, 0, "tp3mod.fault-why")
            || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->state, 0, "tp3mod.state")
            || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->late_stops, 0, "tp3mod.late-stops")
            || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->aborts, 0, "tp3mod.aborts")
            || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->again, 0, "tp3mod.calculated-again")
            || (diag && (hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->pre_ns, 0, "tp3mod.pre-ns")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->xblock_ns, 0, "tp3mod.xblock-ns")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->x1_ns, 0, "tp3mod.x1-ns")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->commit_ns, 0, "tp3mod.commit-ns")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->post_ns, 0, "tp3mod.post-ns")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->nlook, 0, "tp3mod.nlook")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->npieces, 0, "tp3mod.npieces")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->checks, 0, "tp3mod.checks")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->events, 0, "tp3mod.events")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->fixed, 0, "tp3mod.fixed")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->cands, 0, "tp3mod.cands")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->bridges, 0, "tp3mod.bridges")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->roots, 0, "tp3mod.roots")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->units, 0, "tp3mod.units")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->budget_out, 0, "tp3mod.budget-out")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->hb_age, 0, "tp3mod.hb-age")
                    || hal_pin_new_real(tp3mod_id, HAL_OUT, &pins->horizon, 0.0, "tp3mod.horizon")
                    || hal_pin_new_real(tp3mod_id, HAL_OUT, &pins->stop_dist, 0.0, "tp3mod.stop-dist")
                    || hal_pin_new_real(tp3mod_id, HAL_OUT, &pins->travel_end, 0.0, "tp3mod.travel-end")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->gate, 0, "tp3mod.gate")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->lost, 0, "tp3mod.lost-continuation")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->exec_state, 0, "tp3mod.exec-state")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->starved_ticks, 0, "tp3mod.starved-ticks")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->last_reject, 0, "tp3mod.last-reject")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->epoch, 0, "tp3mod.epoch")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->chunk_seq, 0, "tp3mod.chunk-seq")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->rejects, 0, "tp3mod.rejects")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->reserve_miss, 0, "tp3mod.reserve-miss")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->sync_input_errors, 0, "tp3mod.sync-input-errors")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->sync_overruns, 0, "tp3mod.sync-overruns")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->tap_state, 0, "tp3mod.tap-state")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->sync_phase, 0, "tp3mod.sync-phase")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->sync_follow, 0, "tp3mod.sync-follow")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->stop_inputs, 0, "tp3mod.stop-inputs")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->cfg_epoch, 0, "tp3mod.cfg-epoch")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->cfg_pending, 0, "tp3mod.cfg-pending")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->stall_ticks, 0, "tp3mod.stall-ticks")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->stalls, 0, "tp3mod.stalls")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->sync_overflow, 0, "tp3mod.sync-overflow")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->sync_lost, 0, "tp3mod.sync-lost")
                    || hal_pin_new_real(tp3mod_id, HAL_OUT, &pins->stall_room, 0.0, "tp3mod.stall-room")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->hold_flags, 0, "tp3mod.feed-hold-flags")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->end_iseq, 0, "tp3mod.end-iseq")
                    || hal_pin_new_ui32(tp3mod_id, HAL_OUT, &pins->s_base_hi, 0, "tp3mod.s-base-hi")
                    || hal_pin_new_ui32(tp3mod_id, HAL_OUT, &pins->s_base_lo, 0, "tp3mod.s-base-lo")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &pins->readout_seq, 0, "tp3mod.readout-seq")
                    || hal_pin_new_real(tp3mod_id, HAL_OUT, &pins->fb_hits, 0.0, "tp3mod.fb-hits")))) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: cannot create its HAL pins\n");
        seg_delete_all();
        hal_exit(tp3mod_id);
        return -1;
    }
    if (x1_rewalk != 0 && x1_rewalk != 1) {     /* the load-time switch is 0 or 1, checked here (setup, not the servo path), whether or not x1_enable is set */
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: x1_rewalk must be 0 or 1 (x1_rewalk = %d)\n", x1_rewalk);
        seg_delete_all();
        hal_exit(tp3mod_id);
        return -1;
    }
    if (x2_enable && (!x1_enable || x2_lead < 1 || x2_lead > (int)TP3_X2_HCAP)) {   /* X2 r3 s.1 [E-9]: x1_enable = 1 and x2_lead in 1 .. PQ - 1, else no load; S0 r2 ( RT MINOR-5): at most H_cap = 9, or START (HEAD + lead committed) is never reached */
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: x2_enable = 1 needs x1_enable = 1 and x2_lead in 1 .. %d (S0: H_cap) (x1_enable = %d, x2_lead = %d)\n",
                        (int)TP3_X2_HCAP, x1_enable, x2_lead);
        seg_delete_all();
        hal_exit(tp3mod_id);
        return -1;
    }
    if ((x3_drive != 0 && x3_drive != 1) || (x3_drive && !x3_enable) || (x3_enable && (!x1_enable || !x2_enable)) || (x3_enable != 0 && x3_enable != 1) || x3_test < 0 || x3_test > 1 ||
            (x3_test && !x3_enable)) {          /* X3 r2 s.6.3: x3_enable = 1 needs x1_enable = 1 and x2_enable = 1; X3Ki: x3_drive is 0 or 1 and 1 needs x3_enable (hence X1, X2, X3); x3_test needs x3_enable */
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: x3_enable = 1 needs x1_enable = 1 and x2_enable = 1; x3_drive must be 0 or 1, and 1 needs x3_enable = 1; x3_test needs x3_enable "
                        "(x1_enable = %d, x2_enable = %d, x3_enable = %d, x3_drive = %d, x3_test = %d)\n", x1_enable, x2_enable, x3_enable, x3_drive, x3_test);
        seg_delete_all();
        hal_exit(tp3mod_id);
        return -1;
    }
    if (x1_enable) {                            /* X1 (test tree): its 19 counter pins, the bump hook, the check itself */
        x1p = hal_malloc(sizeof(*x1p));
        if (x1_rate < 1) {
            x1_rate = TP3_X1_RATE_DEFAULT;
        }
        if (!x1p || (diag && (hal_pin_new_bool(tp3mod_id, HAL_IN, &x1p->bump, 0, "tp3mod.x1-epoch-bump")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->checked, 0, "tp3mod.x1-checked")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->legal, 0, "tp3mod.x1-legal")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->refused, 0, "tp3mod.x1-refused")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->r_cap, 0, "tp3mod.x1-r-cap")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->r_torn, 0, "tp3mod.x1-r-torn")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->r_format, 0, "tp3mod.x1-r-format")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->r_epoch, 0, "tp3mod.x1-r-epoch")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->r_gap, 0, "tp3mod.x1-r-gap")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->r_state, 0, "tp3mod.x1-r-state")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->r_gate, 0, "tp3mod.x1-r-gate")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->r_orphan, 0, "tp3mod.x1-r-orphan")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->r_abandon, 0, "tp3mod.x1-r-abandon")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->r_chains, 0, "tp3mod.x1-r-chains")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->log_drop, 0, "tp3mod.x1-log-drop")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->win_edge, 0, "tp3mod.x1-win-edge")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->win_max, 0, "tp3mod.x1-win-max")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->completed_max, 0, "tp3mod.x1-completed-max")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->cell_refused, 0, "tp3mod.x1-cell-refused")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->hb_stale, 0, "tp3mod.x1-hb-stale")
                || hal_pin_new_ui32(tp3mod_id, HAL_OUT, &x1p->stall_units, 0, "tp3mod.x1-stall-units")
                || hal_pin_new_ui32(tp3mod_id, HAL_OUT, &x1p->stall_cover, 0, "tp3mod.x1-stall-cover")
                || hal_pin_new_ui32(tp3mod_id, HAL_OUT, &x1p->stall_commit, 0, "tp3mod.x1-stall-commit")
                || hal_pin_new_ui32(tp3mod_id, HAL_OUT, &x1p->stall_empty, 0, "tp3mod.x1-stall-empty")
                || hal_pin_new_ui32(tp3mod_id, HAL_OUT, &x1p->n1n2_hw, 0, "tp3mod.x1-n1n2-hw")
                || hal_pin_new_ui32(tp3mod_id, HAL_OUT, &x1p->units_max, 0, "tp3mod.x1-units-max")
                || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x1p->lead_min, 0, "tp3mod.x1-intake-lead-min")))) {
            rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: cannot create the X1 HAL pins\n");
            seg_delete_all();
            hal_exit(tp3mod_id);
            return -1;
        }
        tp3_x1_init(&x1, &segv->steps, &segv->cells, &segsrt->x1_log, &segsrt->x1_status, x2s.pq[0].W);   /* the working buffer is slot pq[0] with or without X2; S0: the SEALED rings of Seg-V (B4) */
        x1.hb_src = &segi->steps_hb;           /* S0: the producer's beat, the Seg-I counter */
#ifdef TP3_S4CD_X1
        x1.skip_stop_limits = (x1_rewalk == 0);  /* private, once at setup; a new motion epoch leaves it as it is */
#endif
        x1.clock = rtapi_get_time;
        if (diag) hal_set_si32(x1p->lead_min, -1);         /* no steady tick seen yet */
        rtapi_print_msg(RTAPI_MSG_INFO, "tp3mod: X1 shadow check ON, %d charged operations per ms, stored-stop re-walk %s\n", x1_rate, x1_rewalk ? "ON (x1_rewalk = 1)" : "OFF (x1_rewalk = 0)");
        if (x2_enable) {                        /* X2 (test tree): its 14 counter pins (one hal_malloc'd struct), then the player */
            x2pins = hal_malloc(sizeof(*x2pins));
            if (!x2pins || (diag && (hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->started, 0, "tp3mod.x2-started")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->ended, 0, "tp3mod.x2-ended")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->samples, 0, "tp3mod.x2-samples")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->hold_ticks, 0, "tp3mod.x2-hold-ticks")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->late_events, 0, "tp3mod.x2-late-events")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->late_resumes, 0, "tp3mod.x2-late-resumes")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->stale, 0, "tp3mod.x2-stale")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->skipped, 0, "tp3mod.x2-skipped")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->commits, 0, "tp3mod.x2-commits")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->refused, 0, "tp3mod.x2-refused")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->r_steplen, 0, "tp3mod.x2-r-steplen")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->pq_max, 0, "tp3mod.x2-pq-max")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->anchor_bad, 0, "tp3mod.x2-anchor-bad")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x2pins->ended_hold_ticks, 0, "tp3mod.x2-ended-hold-ticks")))) {
                rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: cannot create the X2 HAL pins\n");
                seg_delete_all();
                hal_exit(tp3mod_id);
                return -1;
            }
            if (tp3_x2_init(&x2s, &x1, &segsrt->x2_plog, &segsrt->x2_stat, (uint32_t)x2_lead) != 0) {
                rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: cannot start the X2 player (x2_lead = %d)\n", x2_lead);
                seg_delete_all();
                hal_exit(tp3mod_id);
                return -1;
            }
            rtapi_print_msg(RTAPI_MSG_INFO, "tp3mod: X2 shadow player ON, start lead %d steps, Seg-I %lu B, Seg-C %lu B, Seg-V %lu B, Seg-S %lu B\n", x2_lead, (unsigned long)sizeof(tp3_seg_i), (unsigned long)sizeof(tp3_seg_c), (unsigned long)sizeof(tp3_seg_v), (unsigned long)sizeof(tp3_seg_s));
        }
        if (x3_enable) {                        /* X3 (test tree): its 21 counter pins + 1 module counter pin (X3Kh), the 43 START-gate pins (C15 / K4, x3_gate_pins_new) and, with x3_test, the 3 hook pins (one hal_malloc'd struct), then the follower */
            x3pp = hal_malloc(sizeof(*x3pp));
            if (!x3pp || (diag && (hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->state, 0, "tp3mod.x3-state")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->follow_starts, 0, "tp3mod.x3-follow-starts")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->follows_hold, 0, "tp3mod.x3-follows-hold")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->follows_abort, 0, "tp3mod.x3-follows-abort")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->follows_late, 0, "tp3mod.x3-follows-late")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->follows_end, 0, "tp3mod.x3-follows-end")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->follows_refuse, 0, "tp3mod.x3-follows-refuse")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->follows_fault, 0, "tp3mod.x3-follows-fault")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->trig_ov0, 0, "tp3mod.x3-trig-ov0")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->trig_dup, 0, "tp3mod.x3-trig-dup")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->snaps, 0, "tp3mod.x3-snaps")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->rest_entries, 0, "tp3mod.x3-rest-entries")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->abort_discards, 0, "tp3mod.x3-abort-discards")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->abort_moving, 0, "tp3mod.x3-abort-moving")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->faults_raised, 0, "tp3mod.x3-faults-raised")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->stopsum_bad, 0, "tp3mod.x3-stopsum-bad")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->nostop, 0, "tp3mod.x3-nostop")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->refuse_stopping, 0, "tp3mod.x3-refuse-stopping")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->resumes, 0, "tp3mod.x3-resumes")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->start_blocked, 0, "tp3mod.x3-start-blocked")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->adv_max, 0, "tp3mod.x3-adv-max")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->discards_skipped_busy, 0, "tp3mod.x3-discards-skipped-busy")   /* X3Kh (V-038 F1) */
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->tick, 0, "tp3mod.x3-tick")   /* X3Ki: seven OUT pins, never IN (ruling 4 of the notes) */
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->hb, 0, "tp3mod.x3-hb")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->trig_hold, 0, "tp3mod.x3-trig-hold")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->trig_pause, 0, "tp3mod.x3-trig-pause")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->trig_abort, 0, "tp3mod.x3-trig-abort")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->live_ticks, 0, "tp3mod.x3-live-ticks")
                    || hal_pin_new_bool(tp3mod_id, HAL_OUT, &x3pp->idle, 1, "tp3mod.x3-idle")   /* the one default that is not 0 */
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->sp_ok, 0, "tp3mod.split-ref-ok")   /* S0: the split counters (B7, B6, B5), OUT */
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->sp_bad, 0, "tp3mod.split-ref-bad")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->sp_stale, 0, "tp3mod.split-ref-stale")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->sp_miss, 0, "tp3mod.split-missed-ref")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->sp_hcap, 0, "tp3mod.split-hcap-defer")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->sp_room, 0, "tp3mod.split-room-defer")
#ifdef TP3_S4G_X2
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->ovr_start_blocked, 0, "tp3mod.x3-ovr-start-blocked")   /* and the stop-age high water, OUT */
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->ovr_start_reason, 0, "tp3mod.x3-ovr-start-reason")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->stop_age_max, 0, "tp3mod.x3-stop-age-max")
#endif
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->jr_seen, 0, "tp3mod.x3-judge-refusals")
                    || hal_pin_new_si32(tp3mod_id, HAL_OUT, &x3pp->jr_unk, 0, "tp3mod.x3-judge-unknown")
                    || x3_gate_pins_new()))   /* C15 / K4 (START gate): the 43 new OUT pins */
                    || (x3_test && (hal_pin_new_si32(tp3mod_id, HAL_IN, &x3pp->trig, 0, "tp3mod.x3-trig")
                                    || hal_pin_new_bool(tp3mod_id, HAL_IN, &x3pp->gen_bump, 0, "tp3mod.x3-gen-bump")
                                    || hal_pin_new_si32(tp3mod_id, HAL_IN, &x3pp->corrupt, 0, "tp3mod.x3-corrupt")))
                    ) {
                rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: cannot create the X3 HAL pins\n");
                seg_delete_all();
                hal_exit(tp3mod_id);
                return -1;
            }
            if (tp3_x3_init(&x3s, &x1, &x2s, &segsrt->x3_stat, &segsrt->x3_ctl, (uint32_t)x3_test, (uint32_t)x3_drive) != 0) {   /* X3Ki: the last argument is x3_drive (0 or 1) */
                rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: cannot start the X3 follower (x2_lead = %d, the limit is PQ - 4 = %d)\n", x2_lead, (int)TP3_X2_PQ - 4);
                seg_delete_all();
                hal_exit(tp3mod_id);
                return -1;
            }
            tp3_x3_split_init(&x3s, segv->stamp.w, &segs->snap, &segs->sst, &segs->slog);   /* S0 (B7): the stamp of Seg-V, the snapshot / counters / log of Seg-S */
            tp3_x3_split_age_init(&x3s, &segs->age);              /* the age observation block of Seg-S (format version 11); the age rules themselves run only with x3_drive = 1 */
            x3s.gen_w = &segi->reserved_od287[TP3_SEGI_GENW];   /* RT's generation-flux word, odd while X3 flushes its stream generation (the producer's word 0 is a different word) */
            tp3_x3_judge_init(&x3s, &segv->steps.hb);   /* the judge refusal word of Seg-V (steps.hb), read once per tick by X3 */
            tp3_x3_gr_wire(&x3s, x3_test ? 0 : &segi->x3_req, &segi->x3_req_rs, (uint64_t)rtapi_get_time());   /* v14: the grant / commit word; the token seed = the monotonic load time in ns (> every token of an earlier load) */
            if (x3_drive) {
                x3s.discard_fn = 0;             /* X3Ki (O-9-3): in the drive stage X3 never calls new_epoch_now; the executor discards on a real abort at REST (the site after the exec tick) */
            } else {
                x3s.discard_fn = x3_discard_cb; /* the epoch change of X3's abort discard (the argument is set every tick) */
            }
            rtapi_print_msg(RTAPI_MSG_INFO, "tp3mod: X3 stored-stop follower ON (%s), x3_test = %d, x3_pretick = %d\n", x3_drive ? "DRIVE: X3 drives the executor" : "shadow", x3_test, x3_pretick);
        }
    }
    tp3_exec_init(&ex, 0.001);
    ex.sec_ext = x3_drive != 0;                 /* v28: with the drive, only X3's job transition rebases the executor */
    if (x3_enable) {                            /* v14 R1: every executor epoch change (new_epoch_now, the abort-at-rest discard in tp3_exec_tick), every executor FAULT / fault_pending / abort latch revokes the grant first */
        ex.inval_fn = x3_inval_cb;
        ex.inval_ctx = &x3s;
    }
    ex.hb_src = &segi->chunk_hb;                /* S0: the planner's beat, the Seg-I counter (RT reads the counter only) */
    ex.require_geom = 1;
    ex.cert_ax = cert_ax;                       /* C4 */
    ex.pitch_of = pitch_of;
    rtapi_print_msg(RTAPI_MSG_INFO, "tp3mod: governor search budget %d work units per tick\n",
                    (int)tp3_governor_set_budget(budget > 0 ? (unsigned long)budget : 0));
    ex.land_enable = 1;
    ex.hb_timeout = 1000;
    epoch_published = ~0ull;
    /* continue the monotonic frame sequence from the stored word (never reset, also across a module reload); start on an even value */
    frame_seq = (__atomic_load_n(&segi->reserved_od287[TP3_SEGI_FRAMESEQ], __ATOMIC_ACQUIRE) + 1u) & ~(uint64_t)1u;
    publish_epoch();
    /* the magic last, in every segment: the processes wait for it before they trust the layout */
    atomic_thread_fence(memory_order_release);
    segi->h.magic = TP3_SHM_MAGIC;
    ((tp3_seg_hdr *)segc_mem)->magic = TP3_SHM_MAGIC;
    segv->h.magic = TP3_SHM_MAGIC;
    segs->h.magic = TP3_SHM_MAGIC;
    hal_ready(tp3mod_id);
    return 0;
}

void rtapi_app_exit(void)
{
    rtapi_print_msg(RTAPI_MSG_INFO, "tp3mod: path pieces taken over: %llu made ready while the window was full, %llu in part, %llu in one cycle\n",
            (unsigned long long)ex.tk_ready, (unsigned long long)ex.tk_part, (unsigned long long)ex.tk_whole);
    seg_delete_all();
    hal_exit(tp3mod_id);
}
