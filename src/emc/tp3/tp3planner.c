/********************************************************************
* Description: tp3planner.c
*   Planner process of TP3 (the notes of the project architecture A.1), loaded
*   with loadusr -W tp3planner after the tp3mod RT module.
*
*   It turns the moves tp3mod receives (INTAKE ring) into immutable path
*   pieces with their limits (CHUNK ring). Nothing it publishes is
*   trusted blindly: tp3mod validates every chunk, and the governor only
*   ever moves where a verified stop inside the published pieces exists,
*   so a slow, stuck or dead planner costs time, never limits.
*
*   Publishing (architecture A.4, "the prefix only; the last blend region
*   stays open until its successor is known"): the rest of the latest move
*   is held back until the next move arrives, then the junction is decided
*   (a quintic G2 blend inside G64 P, or a stop; tp3_blend.c, from Luca
*   Toniolo's tpnext) and published. When RT gets close to the end of what
*   is published and the next move has not arrived, half of the held rest
*   is released, and at the last the whole rest with a stop at its end, so
*   a late task or the end of a program costs no more than that stop.
*
*   Path limits are the chain-rule projection of the axis limits over the
*   whole primitive (tpn_geom). Identity kinematics.
*
* License: GPL Version 2
* System: Linux
********************************************************************/

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <pthread.h>
#include <unistd.h>
#include <time.h>
#include <dirent.h>
#include <errno.h>
#include <sys/mman.h>
#include <sys/prctl.h>
#include <sys/stat.h>                   /* lstat of the -G .rows name, at start-up only */
#include "rtapi.h"
#include "hal.h"
#include "motion_types.h"
#include "../tp/tc_types.h"
#include "tp3_seg.h"                     /* S0: Seg-I and Seg-C only; the planner has no definition of Seg-V (tp3_segv.h). Under -g ONLY tp3_prod.c also maps Seg-S: it reads x3_ctl.xe, and drains x1_log / x2_plog / slog (writes only their cons words), exactly s0pub's role; the Seg-V boundary of the notes is unchanged */
#include <math.h>
#include <float.h>
#include "tp3_blend.h"
#include "tp3_run.h"
#include "tp3_live_lead.h"              /* the need gate's lead, from the producer's own cap */
#include "tp3_ovr.h"                    /* the exact downward cap of feed x override */
#include "tp3_rprime.h"                 /* the shared pure arithmetic of the arc-blend |r'| feed cap (outward bound R_up, exact product, downward quotient) */
#include "tp3_k7rup.h"                  /* the proved non-binding bound keeps the legacy cap (R_use = 1.0) */
#define TP3CHK_EVAL_JOIN 1              /* the checker's own chunk endpoint evaluator and join judge (chk_chunk_state, chk_join_check): the producer calls the SAME code, no copy */
#include "tp3chk_eval.h"
#include "tp3g_cert.h"                  /* the checker's own certificate arithmetic (tp3chk_eval.h) asked before a chunk is published */
#include <inifile.h>
#include "emcmotcfg.h"                  /* EMCMOT_MAX_JOINTS */
#include "tp3_kins.h"
#include <nml_intf/emccfg.h>          /* the stock [AXIS_n] defaults of iniaxis.cc */
#include "tp3_period.h"                  /* the supported trajectory / servo period relation, as tp3mod */
#include "tp3_nrt_affinity.h"
#include "tp3_ini_period.h"
#include "tp3_log.h"
#include "tp3g_axis.h"
#include "tp3g_intake.h"                /* the chunk -> one native generator cell, behind -g only */
#include "tp3g_cells.h"                 /* behind -G only: the section wire (tp3g_secwire.h), the hand-off (tp3g_handoff.h) and the cell codes;
                                         * before tp3_prod.h, which declares tp3_prod_post_job only after tp3g_handoff.h */
#include "tp3_prod.h"
#include "tp3_x1.h"                     /* the Seg-I limit block's word hash */

/* publishing deadline: RT's stopping distance plus this many seconds of
 * travel (three times a generous planner latency) plus a floor, in
 * machine units, below which the held rest is released */
#define TP3_PUB_LATENCY 0.06
#define TP3_PUB_FLOOR 0.01
/* while RT waits at rest, the task gets this long to send the next move
 * before the held one is released: moves arrive in bursts, and releasing
 * the first one of a program at once turns its end into a stop (s) */
#define TP3_PUB_GRACE 0.02

static volatile sig_atomic_t quit;
/* H6: [TP3]ANGULAR_TOLERANCE in degrees, for the moves that bring none of their own (G64 E, M7); 0 = no intentional angular corner rounding (see TP3_ANG_EPS) */
static double ang_tol_deg;
static double ang_tol(const tp3_intake *r)      /* not for a tap */
{
    return r->ang_tolerance > 0.0 ? r->ang_tolerance : ang_tol_deg;
}
/* S3 (T2/T3 instrument): with TP3_PUBLOG set, every published chunk is also written to that file, exactly as
 * published: a header ("TP3PUB1", sizeof(tp3_chunk), TP3_SHM_VERSION) then per chunk the monotonic time in ns and the
 * chunk. For the offline checks of the published limits and seams; fully buffered, off unless asked for. */
static FILE *publog;
/* F3 (with the notes): the log is written by a thread of its own. The planning loop only copies a record into a ring
 * (plq) and goes on: a log target that stalls (dirty-page writeback, a slow disk) or reaches its size limit (SIGXFSZ is ignored: the write
 * fails with EFBIG) delays nothing in the loop, so the beat of chunk_hb goes on and tp3mod's 1 s test (H22) never fires. A record that
 * finds the ring full, or a failed write, stops the log (the file keeps the records before it, no gap) with one message; the planner
 * runs on. The ring and the 1 MiB stdio buffer exist only with TP3_PUBLOG set (they were static and locked by mlockall in every run) */
#define PUBLOG_RECS 1024                /* ring entries: about a second of publishing at one chunk per loop pass */
typedef struct { uint64_t ns; tp3_chunk c; } publog_rec;
static publog_rec *plq;
static _Atomic uint64_t plq_prod, plq_cons;          /* planner thread writes prod, the writer cons */
static _Atomic int plq_stop;                /* 1: no record is queued any more (overflow, write failure, end); the writer drains and closes */
static _Atomic int plq_done;                /* the writer has closed the file and ended */
static pthread_t plq_thr;
static int plq_thr_ok;                  /* the writer thread runs */
static char *publog_buf;                /* the stdio buffer of the log; freed with the ring once the writer has closed the file */
/* F3: a stopped or cut log is visible. The first reason a log stops for is kept in plq_why (0 = running, or never on) and in the read-only
 * pin tp3planner.publog-stopped, a plain store from the loop or the writer; a stopped log is never a complete one. Reason codes: */
#define PLOG_FULL 1                     /* the writer was PUBLOG_RECS records behind: the loop stopped queueing (chunk plq_at was the first not logged) */
#define PLOG_WRITE 2                    /* a write failed (plq_errno): the log ends before chunk plq_at, with at most one torn record */
#define PLOG_CLOSE 3                    /* the final flush / close failed (plq_errno): the end of the log may be lost, a torn record is possible */
#define PLOG_ABANDON 4                  /* at exit the writer did not finish in time: the planner left without it, the end of the log is lost */
#define PLOG_START 5                    /* TP3_PUBLOG was set but the log could not start (open, ring or writer thread): no log, or a header only */
static _Atomic int plq_why;             /* the first reason, by compare-exchange; the details below are stored after it wins and before plq_why_set */
static _Atomic int plq_why_set, plq_reported;           /* the details are complete; the reason has been printed (by the logger thread or at exit, once) */
static _Atomic uint64_t plq_at;
static _Atomic int plq_errno;
static _Atomic int plq_pin_off;         /* hal_exit has run: no more pin stores (an abandoned writer may still wake up) */
/* the planner's pins ( tp3planner.fallbacks, tp3planner.publog-stopped), read-only like tp3mod's counters */
static struct { hal_sint_t fallbacks; hal_sint_t publog_stopped; hal_real_t reserve; hal_bool_t stop_every; hal_bool_t calm_motion; hal_bool_t axis_limits; } *plpins;
static int stop_every_ini;              /* [TP3]STOP_EVERY, the value the pin starts with */
static int pin_stop_every(void) { return hal_get_bool(plpins->stop_every); }
static int calm_motion_ini;             /* [TP3]BEND_MOTION, the value the pin starts with */
static int pin_calm_motion(void) { return hal_get_bool(plpins->calm_motion); }
static int ax_on = 1;                   /* [TP3]AXIS_LIMITS: 0 = no job runs with limits axis by axis, 1 = those that gain by it, 2 = every one that can (for tests) */
/* the pin tp3planner.axis-limits: a change counts from the next start out of standstill that is not prepared yet */
static int pin_axis_limits(void) { return hal_get_bool(plpins->axis_limits); }
static int sec_ax_on, sec_ax_pin;       /* pin value latched at section start so an already-planned stop closes the section on change */
static int cur_ax_pin(void) { return plpins ? (pin_axis_limits() != 0) : (ax_on != 0); }
/* F3: NO stdio call and no formatting in the planning, publish or heartbeat path. What that path has to say is a record in the logger's ring
 * (code + numbers), printed by the logger thread; a full ring drops the record and counts it */
enum { LM_EMPTY = 1, LM_TURNS, LM_UNSUP, LM_ZERO, LM_LIMITS };
#define LM_PILOT 66                     /* the pilot refused a chunk: rs = TP3G_IR_* code, rv = cseq */
#define LM_PRODAB 67                    /* the producer ended a section short: rs = TP3P_AB_*, rv = entries built, s = stream rows, need = generator code */
#define LM_X3AJ 72                      /* the A / J operands of a legacy starvation release: n, rs = A, rv = J */
#define LM_P46 73                       /* a staged chunk failed the checker's certificate and was not published: iseq = its move, rs = TP3G_CERT_* code, rv = region, s = axis (blend), need = its seq */
#define LM_X3M 65                      /* the same snapshot's raw words: n, iseq = x1_done, rs = vmap_c, rv = vmap_v, s = K1, half = 1 if the map was read for the log only */
#define LM_X3G 64                       /* STEP 3b: the need gate's columns at a fallback (x3_drive = 1 only); n, iseq, rs = xmax - rs, rv = the lead, s = K1 - vmap_c, need = the old need, rest = the need used, len = the gate code, half = 1 if need_X3 was used */
#define LM_GWIRE 68                     /* (-G): the section hook refused: rs = GW_R_* reason, rv = its code, s = a detail, need = the chunk seq */
#define LM_GPRODAB 69                   /* (-G): the producer ended the section job short: rs = TP3P_AB_*, rv = entries built, s = stream rows, need = generator code */
#define LM_GEPOCH 70                    /* (-G): one gw_epoch decision after the startup epoch: iseq = the serial of its gwd record (the compared words) */
#define LM_RUN 77                       /* a run of short lines has no piece: rs = where, rv = its way, s = its distance in tolerances, need = the code */
#define LM_P45 74                       /* was 73 in the notes, which collides with LM_P46 73 of the notes; (P45): the join fence refused a chunk before its publication: rs = the judge mask (1 blend ends, 2 position, 4 tangent, 8 curvature, 16 iseq), rv = the chunk s0 */
#define LM_KINS 75                      /* the joints of the machine: rs = 0 the move is refused (kins_why), 1 they are looked at from now on, 2 the kinematics have no answer on the move, 3 they allow only the speed rv of s on it */
#define LM_LINE 78                      /* a whole line, already formatted (loop_line) */
#define LM_ANGLE 76                     /* the first corner that is a stop because a turning axis changes its speed there and has no tolerance */
static void loop_msg(int code, uint64_t iseq, double a, double b, double c, double d);
static void loop_line(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

/* a machine whose joints are not simply its axes (tp3_kins.h). Realtime says so for the kinematics that run, on its pin joint-rows (how many joints; 0 = nothing to look at). Neither the kinematics nor a
 * limit changes within one epoch and one configuration, both begin at rest: it is looked up once for each. The pins of the module are looked at before every move */
static int hal_id = -1;
static double stop_jout;                 /* a planned stop inside the job: the jerk limit of the line behind the place */
static int kins_on, kins_none, kins_told;       /* 1: every piece of this configuration is asked for; 1: the last move had no answer; 1: a move close past a pole has been named */
static const char *kins_why;
static unsigned ang_axes = 0070;        /* bit i set: axis i (X Y Z A B C U V W) is angular, [AXIS_<letter>]TYPE */
static int pole_refuse;                 /* [TP3]POLE: 1 = refuse: a move close past a pole is refused, 0 = creep: it runs slowly */
static double kins_want;                /* the speed such a move would have */
static tpn_lim kins_axes;                       /* the set of the move looked at last, before the joints (a line's two bands are the same there) */
#define TP3_KPARTS 16                           /* the most parts of one line with a set of their own */
typedef struct {
    int np;                                     /* 1: one set for the whole move, that of the held or arriving move */
    double u[TP3_KPARTS + 1];                   /* else part k goes from u[k] to u[k + 1] */
    tpn_lim lim[TP3_KPARTS], lim2[TP3_KPARTS];
} tp3_kparts;

static void kins_bye(void)
{
    tp3_kins_report(stderr);
}

/* 0, or -1: the joints have to be looked at and nobody here can (kins_why, said) */
static int kins_ready(const tp3_intake *r)
{
    static hal_query_t rows;
    static uint64_t epoch0 = ~0ull, cfg0 = ~0ull;
    static int open, rc;                /* open: 1 = the library is, -1 = it cannot be */
    int n;
    if (r->epoch == epoch0 && r->cfg_id == cfg0 && !(kins_on && tp3_kins_changed())) {
        return rc;
    }
    epoch0 = r->epoch;
    cfg0 = r->cfg_id;
    kins_on = kins_told = rc = 0;
    if (!rows.name) {
        rows.name = "tp3mod.joint-rows";
        rows.qtype = HAL_QTYPE_PIN;
        rows.pp.type = HAL_SINT;
        if (hal_getref_p(&rows) != 0) {
            rows.name = 0;
            kins_why = "tp3mod does not say whether they are (it is of another build)";
            loop_msg(LM_KINS, r->iseq, 0.0, 0.0, 0.0, 0.0);
            return rc = -1;
        }
    }
    n = hal_get_si32(rows.pp.ref.s);
    if (n == 0) {
        return 0;
    }
    if (open == 0) {
        open = tp3_kins_open(getenv("INI_FILE_NAME"), n, hal_id, "tp3planner", &kins_why, loop_line) == 0 ? 1 : -1;
        if (open > 0) {
            atexit(kins_bye);
            loop_msg(LM_KINS, r->iseq, 1.0, 0.0, 0.0, 0.0);
        }
    }
    if (open > 0 && tp3_kins_take(r->cycle_time, &kins_why) == 0) {
        kins_on = 1;
        return 0;
    }
    loop_msg(LM_KINS, r->iseq, 0.0, 0.0, 0.0, 0.0);
    return rc = -1;
}

/* stop the log for reason why (the first reason wins): a few atomic stores and a pin store, no write. quiet: the caller prints the message itself */
static void plog_stop(int why, uint64_t at, int err, int quiet)
{
    int z = 0;
    if (atomic_compare_exchange_strong(&plq_why, &z, why)) {
        atomic_store_explicit(&plq_at, at, memory_order_relaxed);
        atomic_store_explicit(&plq_errno, err, memory_order_relaxed);
        if (quiet) {
            atomic_store_explicit(&plq_reported, 1, memory_order_relaxed);
        }
        atomic_store_explicit(&plq_why_set, 1, memory_order_release);
        if (plpins && !atomic_load_explicit(&plq_pin_off, memory_order_relaxed)) {
            hal_set_si32(plpins->publog_stopped, (rtapi_s32)why);
        }
    }
    atomic_store_explicit(&plq_stop, 1, memory_order_release);
}

static void on_signal(int sig)
{
    (void)sig;
    quit = 1;
}

static void sleep_ms(long ms)
{
    struct timespec ts = { 0, ms * 1000000L };
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR && !quit) {
    }
}

/* ------------------------------------------------------------ state */

static tp3_seg_i *shm;                  /* S0: Seg-I (intake, epoch, live state, the producer-counter block) */
static tp3_seg_c *segc;                 /* S0: Seg-C (the candidate chunk ring the checker reads) */
static uint64_t epoch = ~0ull;
static uint64_t seq;                    /* next chunk sequence number */
static uint64_t pilot_nintake;          /* M3b W1 pilot (-g only): INTAKE records of this epoch (reset_epoch, pilot_note_intake) */
static double s;                        /* path parameter where the next chunk starts; v28: local to its section (+0.0 after every stop_end chunk) */
static double v_end;                    /* the speed the last piece sent allows at its end: V of its last region, 0 behind a stop */
static double emit_vn = -1.0;           /* for the next emit_interior: V of the piece behind the held move; below 0 = only a part of the move goes out */

/* chunks built but not yet in the ring (a junction makes up to two; the held line and the arriving one each up to TP3_KPARTS, one per part) */
#define OUTBOX_CUTS 8                   /* content_cuts and carry_over stop at OUTBOX_CUTS - 3, as before */
#define OUTBOX (OUTBOX_CUTS + 2 * TP3_KPARTS)
static tp3_chunk outbox[OUTBOX];
static int nout;
static int outbox_pt[OUTBOX];           /* the planner_type that certifies each staged chunk (the checker takes the stricter of the records the piece spans) */
static int emit_pt, emit_deg = TP3_BDEG_QUINTIC, blend_shape; static double tan_tol; static long h7_n, h7_back, kap_n[2];     /* emit_pt, emit_deg (the degree of a blend): set by the caller of emit just before the call; blend_shape: [TP3]BLEND_SHAPE; h7_n, h7_back: corners with h7, corners where h5 took its place */
static struct { int n; tp3_bmove m[TP3_MAX_REGIONS / 2 + 1]; } thr;     /* the moves of a thread from the one that arrives on, as far as they are known (thread_ahead); moves that simply go on count as one */
static int p46_dead;                    /* a staged chunk failed the checker's certificate: nothing more is published until the next epoch (RT stops at the end of what is published, as for a refused move) */

/* the producer's join fence. The checker's join judge (tp3chk_eval.h chk_join_check: position, tangent, curvature with the planned-stop derivative
 * exemption, the iseq rule, the blend's own end curvatures) is called on the FINAL words of two adjoining chunks before the later one is published (flush_outbox), and on the
 * blend about to be built while the held piece and the blend are both still writable (arrive: the stock blend, else the existing planned stop). Nothing is repaired once published:
 * a failing chunk is never published, the planner refuses cleanly (one REFUSED chunk, as C7). -DTP3_MUTANT_P45_OFF turns only this check off (fix-off controls). */
static chk_jend p45_prev;               /* the end record of the last chunk published in this epoch (what the checker keeps as its predecessor) */
static int p45_have;                    /* p45_prev is valid */
static int p45_cur_arc;                 /* the move being planned (the successor of a blend emitted now) is an ARC: the blend's end curvature is the arc's */
static unsigned char outbox_arc[OUTBOX];/* per outbox chunk: p45_cur_arc at its construction */
static unsigned long p45_n_fallback __attribute__((unused)), p45_n_refuse;   /* blends turned into a planned stop; chunks refused before publication */
static unsigned p45_last_mask;          /* the judge's mask of the last failure (controls) */

/* the judge on chunk c against the end record pk (0 = none): the mask of failed parts, 0 = the join holds */
static inline unsigned p45_judge(const chk_jend *pk, const tp3_chunk *c, int succ_arc)
{
    double sp[TPN_NAX], st[TPN_NAX], sk[TPN_NAX], ep[TPN_NAX], et[TPN_NAX], ek[TPN_NAX];
    chk_jres jr;
    if (c->piece.kind == TP3_PIECE_REFUSED) {
        return 0u;                      /* a refusal chunk carries no path: the checker does not join it either */
    }
    chk_chunk_state(c, 0, sp, st, sk);
    chk_chunk_state(c, 1, ep, et, ek);
    return chk_join_check(pk, c, sp, st, sk, ep, ek, succ_arc, &jr);
}

/* admission of chunk c behind the predecessor record pk: 1 = it may be published, 0 = it would trip CG_GEOM or CG_GAP */
static int p45_admit(const chk_jend *pk, const tp3_chunk *c, int succ_arc)
{
    if (!pk && c->piece.kind != TP3_PIECE_BLEND) {
        return 1;                       /* the first chunk of an epoch: the checker joins it against its intake record, not a kept chunk */
    }
    p45_last_mask = p45_judge(pk, c, succ_arc);
    return p45_last_mask == 0u;
}

/* limits of what is published but maybe not yet passed, for the deadline */
#define NRECENT 256
static struct { double s1, A, J; } recent[NRECENT];
static int recent_head, nrecent;
/* v28: the planner's private continuous frame for the deadline, never on the wire. sec_ord = stop_end chunks PUBLISHED in this epoch; sec_off[k % NRECENT] = the summed length of
 * sections 0 .. k - 1; recent[].s1 is kept in this frame */
static uint64_t sec_ord;
static double sec_off[NRECENT], pub_way, pub_s1;      /* tp3_frame.h: where the zero point of the last published chunk lies in its section, and that chunk's end; both 0 behind a stop */

/* the latest move, whose rest (from u = pub_u to its end) is held back;
 * collinear lines with the same limits and feed grow it into a run of
 * moves published as one piece (the window of RT holds pieces, not moves) */
static struct {
    int active;
    tp3_intake r;               /* the latest move of the run */
    tp3_bmove bm;               /* the run: geometry from its first move's start */
    double pub_u;
    uint64_t iseq0;             /* its first move */
    int nmid, stop;             /* moves iseq0 .. iseq0 + nmid - 1 end at mid_u; stop = it goes out to its end, with a stop there (long_cuts) */
    double mid_u[TP3_PIECE_MIDS];
    int mid_pt[TP3_PIECE_MIDS];  /* planner_type of the move ending at each mid_u */
    struct timespec since;      /* when the latest move arrived */
    tp3_kparts kp;              /* np > 1 = a line with a set for every part; it is not part of a run, and bm.lim, bm.lim2 are those of its last part */
} pend;

/* short lines as one curve (tp3_run.c). While a run is open pend is its last line, and nothing of that line is out; what lies before it goes out piece by piece from the run (run_pump).
 * [TP3]SHORT_LINES = 0 switches it off */
static tp3_run rn;
#define TP3_RUN_WAIT 64         /* pieces of a run that wait for the way behind them at most, */
/* and lines from the start of the oldest one on: the queue takes no line any more when TP3_INTAKE_SLOTS - 20 are not done (tp3mod.c, tcqFull). With all of them in pieces that wait, the machine would
 * wait for a piece and the pieces for a line. So half of the queue waits at most, the other half is the way the machine can drive on */
#define TP3_RUN_HELD (TP3_INTAKE_SLOTS / 2)
_Static_assert(TP3_RUN_HELD >= 2 * TP3_RUN_LINES && TP3_RUN_HELD + 8 * TP3_PIECE_MIDS < TP3_INTAKE_SLOTS - 20, "the queue has room for the lines that wait and for the pieces before them");
#define RUN_PLACES (4 * TP3_RUN_WAIT * TPN_NSUB)
typedef struct {
    tp3_rpiece o;
    tp3_run_six six;
    double F[3], ask, step, top;        /* F: the lowest programmed feed of its lines by the group they count (tp3_rprime_feed); ask: the lowest speed one of them asks for along its own way; step: way per program line around it; top: the highest speed it gets for that (pace_top) */
    int pt, place;              /* place: that of its first sixth in rnx.at, rnx.cap */
} run_wait;
static struct {
    int on;                     /* a run is open */
    int last;                   /* no line comes after the held one: the run goes out to its end, on that line */
    int ahead;                  /* run_ahead: a run begins with the held line and the move at the head of the intake */
    int still;                  /* a stop follows at the end of the held line */
    int closed;                 /* the run is known to its end */
    unsigned wa, wb;            /* the pieces that wait: wait[wa .. wb - 1], a ring */
    int np;                     /* the places so far: the middles of the sixths of its pieces along the run, and the highest speed there */
    uint64_t iseq0;             /* the record of its first line */
    double ends;                /* where it ends on the held line */
    double vreq[TP3_RUN_LINES], prog[TP3_RUN_LINES];
    int grp[TP3_RUN_LINES], pt[TP3_RUN_LINES];
    double at[RUN_PLACES], cap[RUN_PLACES];
    run_wait wait[TP3_RUN_WAIT];
} rnx;
static int short_lines = 1;

/* AN EVEN SPEED WHERE THE LINES COME SLOWER THAN THE MACHINE COULD GO. LinuxCNC hands over one program line per cycle. On very short lines the speed that lasts is the way per line over the time per line; with
 * more the machine reaches the end of the known path, brakes, waits and goes on, many times a second. So a piece of a run gets this speed, less while the machine is close behind the end of what it may drive
 * on, more while it is farther behind. Three times as far as wanted there is no limit: a short fine stretch in an ordinary program runs off the queue, and where the lines come fast enough nothing changes */
#define PACE_LINES 32           /* the time per line is the mean over so many, */
#define PACE_SPAN 30.0          /* and over so many ms at least: realtime's clock is up to 2 ms old here */
#define PACE_KEPT 3             /* the last chunks that are out are not driven on before others follow: a stop has to end before them (tp3_prod.c, open_drive) */
#define PACE_LEAD 0.17          /* s the machine is to be behind the end of the others: the steps are calculated 75 ms before they are played, the longest wait for lines seen was 67 ms, and 28 ms for what is not
                                 * exact here. The time the lines of the next piece take to come is added */
#define PACE_GAIN 0.5           /* right at that end 2/3 of the speed that lasts */
#define PACE_OUT 1024           /* chunks that are out, at most: with more the oldest count as passed */
static struct {
    double now;                 /* realtime's clock, ms */
    uint64_t n, n0;             /* lines so far; where the measurement began, */
    double t0, last, gap;       /* the clock then, at the last line, and the longest wait between two lines since then, ms */
    double seen;                /* the clock when it last looked and found no new line: only so far a wait is known to be one. Lines that came while the planner was busy came at their pace */
    int first;                  /* the next line is the first one of a program */
    double line;                /* s per line, 0 = not known yet */
    double sent, done;          /* s for all chunks so far, at the programmed feed or the lower limit: up to the last one that is out, and up to the one the machine is in */
    double gone;                /* s of that chunk the machine has behind it */
    struct { uint64_t last; double sent; } out[PACE_OUT];       /* the move at its end, and sent there */
    unsigned a, b;              /* out[a .. b - 1], a ring: the machine has not left them yet */
    unsigned long slowed;       /* pieces that went out slower for it */
} pace;

/*  ( to 3): the private |r'| bound of every blend chunk the planner emits, for the section hand-off (-G only). Keyed by the chunk's own identity
 * (move iseq, kind BLEND, checksum): the chunk is published later than it is made, in order, and the hand-off finds its bound here. NOT on the wire, NOT in any digest: the
 * checker derives its own R from the published words. Under -DTP3_MUTANT_E_PRODUCER_OFF every R stored here is 1.0 (the producer caps are off, the checker is not) */
#define RP_QN 64u
typedef struct { uint64_t iseq; uint32_t sum; double F[3], R; int used; } rp_ent;     /* F: the programmed feeds under it by the group they count, as tp3_rprime_caps */
static rp_ent rp_q[RP_QN];
static unsigned rp_qn;
static void rp_put(uint64_t iseq, uint32_t sum, const double *F, double R)
{
    rp_ent *e = &rp_q[rp_qn++ % RP_QN];
    e->iseq = iseq; e->sum = sum; e->R = R; e->used = 1;
    memcpy(e->F, F, sizeof e->F);
}
static const rp_ent *rp_find(const tp3_chunk *c)
{
    unsigned i;
    for (i = 0; i < RP_QN; i++)
        if (rp_q[i].used && rp_q[i].iseq == c->piece.iseq && rp_q[i].sum == c->checksum) return &rp_q[i];
    return NULL;
}
/* the feed group of one intake record's PROGRAMMED displacement (end - start, nine words X Y Z A B C U V W): an arc is XYZ, a line / tap the first of XYZ, UVW, ABC with a norm > 1e-9 */
static int rp_leg_group(int kind, const EmcPose *st, const EmcPose *en, double turn, double *way)        /* way: of a line, tp3_rprime_way */
{
    int g;
    double d[9];
    d[0] = en->tran.x - st->tran.x; d[1] = en->tran.y - st->tran.y; d[2] = en->tran.z - st->tran.z;
    d[3] = en->a - st->a; d[4] = en->b - st->b; d[5] = en->c - st->c;
    d[6] = en->u - st->u; d[7] = en->v - st->v; d[8] = en->w - st->w;
    g = tp3_rprime_leg_group(kind == TP3_IN_ARC, d);
    *way = kind == TP3_IN_ARC ? 1.0 : tp3_rprime_way(d, g, turn);
    return g;
}

/* THE WAY OF A MOVE IS ITS LENGTH OVER ALL AXES, one degree of A B C as long as one millimetre (the measure of the controls that count turning axes into the way, unless a program gives another radius). LinuxCNC's length
 * is X Y Z, else U V W, else A B C: with that one an axis can go thousands of degrees on next to no way, the path turns back where X does although A goes on, and the unit changes from millimetres to degrees and back at a line that turns A
 * alone. The feed goes on counting what LinuxCNC counts (tp3_rprime_caps). A thread keeps LinuxCNC's length: its pitch is along that one */
static void whole_way(tpn_geom *g)      /* where LinuxCNC's length is that one already nothing is touched */
{
    tpn_vec d;
    double xyz = 0.0, others = 0.0, all;
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        const double w = d.v[i] = g->p1.v[i] - g->p0.v[i];
        if (i < 3) {
            xyz += w * w;
        } else {
            others += (i < 6 ? tp3_way_turn * tp3_way_turn : 1.0) * w * w;
        }
    }
    all = sqrt((g->type == TPN_ARC ? g->L * g->L : xyz) + others);
    if (others == 0.0 || all == g->L) {
        return;
    }
    g->L = all;
    for (i = g->type == TPN_ARC ? 3 : 0; i < TPN_NAX; i++) {
        g->g.v[i] = d.v[i] / all;
    }
}

/* the rates of a line or an arc for tp3_rprime_caps. The words of an arc have none for X Y Z: what these go together stands for them */
static void way_rates(const tpn_geom *g, double *a)
{
    memcpy(a, g->g.v, sizeof g->g.v);
    if (g->type == TPN_ARC) {
        a[0] = tp3_rprime_arc_rate(g->angle, g->radius, g->spiral, g->rHelix.x, g->rHelix.y, g->rHelix.z, g->L);
    }
}

static double elapsed(const struct timespec *t0)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)(t.tv_sec - t0->tv_sec) + 1e-9 * (double)(t.tv_nsec - t0->tv_nsec);
}

/* C7 (E6-08): a move the planner could not plan stops planning in this epoch: RT receives a refusal chunk and faults */
static int refused;

/* the numbers of a G-code arc are printed rounded, so its end is off its circle by that rounding and pmCircleInit
 * makes it a spiral (about 1e-7 with six decimals), whose tangent is tilted by spiral / (angle radius): RT's join check
 * (TP3_KINK_EPS) then rejects any blend-free join of two such arcs, and a held run, whose published part must keep its
 * formula, can only grow as an exact circle. So an arc that is a circle but for at most TP3_ARC_SNAP of spiral is
 * planned as the circle of its centre and start radius, its end moved onto it; an arc on the held run's circle within
 * TP3_ARC_SNAP is planned on that circle from the run's end; and a move starts exactly where the planned path before it
 * ends. Every planned end stays within TP3_ARC_SNAP (machine units) of its programmed end. */
#define TP3_ARC_SNAP 1e-5
static int have_end;            /* the last move's planned end differs from the next move's programmed start */
static tpn_vec prog_end, plan_end;
#define K9C(n) ((void)0)

/*  STEP 3b (PLAN.r5 (2)): the need gate's epoch bases, sampled at each rt_epoch change and read only by x3_gate_read.
 * P0 = Seg-C steps.prod: a carrier key <= P0 is from before the planner's epoch (CARRIER (4)); V0 = vmap_v + 1: an x1_done below it is from before the epoch (F2(d)) */
static uint64_t x3_p0, x3_v0;

/* the -G section hook (gw_chunk, after loop_msg); 0 unless -G, so without -G none of it runs */
static int gw_on;
static void gw_epoch(uint64_t e, double s_base);
static void gw_chunk(const tp3_chunk *c, tp3_ring *out, const tp3g_cert_limits *limits, int ptype);
static int gw_open_mode(void), gw_room(tp3_ring *out, int nreg);

/* once per pass of the loop, by realtime's clock: how far the machine is, and how fast the lines come (n: the ring's counter). A wait for the machine does not count (a dwell, an M code, a tap), and of
 * the others not the longest one: a hiccup of LinuxCNC is not its pace. While the queue is full the lines wait for the machine: then the last value stays */
/* pin reserve-ms: the least time of calculated motion that was left when the next came, over the last 250 to 500 passes (0.25 to 0.5 s); -1: none came, the machine stands */
static void reserve_pin(void)
{
    static double now = HUGE_VAL, before = HUGE_VAL, shown = -1.0;
    static int pass;
    double v;
    now = fmin(now, tp3_prod_reserve());
    v = fmin(now, before);
    v = v < HUGE_VAL ? v : -1.0;
    if (v != shown) {
        shown = v;
        hal_set_real(plpins->reserve, v);
    }
    if (++pass == 250) {
        pass = 0;
        before = now;
        now = HUGE_VAL;
    }
}

static uint64_t end_iseq_load(void);
static void pace_pass(uint64_t n)
{
    double now = pace.now, feed = 0.0;
    const uint64_t act = tp3_prod_act(&now, &feed);
    while (pace.a != pace.b && pace.out[pace.a % PACE_OUT].last < act) {
        pace.done = pace.out[pace.a++ % PACE_OUT].sent;
        pace.gone = 0.0;
    }
    pace.gone += 1e-3 * fmax(0.0, now - pace.now) * feed;
    pace.now = now;
    if (n == pace.n) {
        pace.seen = now;
        return;
    }
    if (pace.first || end_iseq_load() == pace.n) {      /* the first line of a program, or LinuxCNC waited for the machine: that time is not the pace of its lines */
        pace.first = 0;
        pace.t0 += now - pace.last;
        pace.n0 += n - pace.n;                          /* nor the lines that came together behind it: how far apart is not known */
    } else {
        pace.gap = fmax(pace.gap, pace.seen - pace.last);
    }
    pace.n = n;
    pace.last = pace.seen = now;
    if (n - act < TP3_INTAKE_SLOTS - 100) {
        if (n - pace.n0 < PACE_LINES || now - pace.t0 < PACE_SPAN) {
            return;
        }
        if (now - pace.t0 > pace.gap) {
            pace.line = 1e-3 * (now - pace.t0 - pace.gap) / (double)(n - pace.n0 - 1);
        }
    }
    pace.n0 = n;
    pace.t0 = now;
    pace.gap = 0.0;
}

static double pace_time(const tp3_chunk *c)     /* what the machine takes for it at the programmed feed or the lower limit, s */
{
    const double f = c->piece.feed > 0.0 ? c->piece.feed : TP3_V_MAX;
    double t = 0.0;
    int k;
    for (k = 0; k < c->nreg; k++) {
        t += ((k + 1 < c->nreg ? c->reg[k + 1].s0 : c->s1) - c->reg[k].s0) / fmin(c->reg[k].V, f);
    }
    return t;
}

static void pace_sent(const tp3_chunk *c)       /* it is out */
{
    pace.sent += pace_time(c);
    if (pace.a == pace.b) {
        pace.gone = 0.0;
    }
    if (pace.b - pace.a == PACE_OUT) {
        pace.done = pace.out[pace.a++ % PACE_OUT].sent;
    }
    pace.out[pace.b % PACE_OUT].last = c->piece.iseq + (uint64_t)c->piece.nmid;
    pace.out[pace.b++ % PACE_OUT].sent = pace.sent;
}

static void reset_epoch(uint64_t e, double s_base)
{
    x3_p0 = segc ? atomic_load_explicit(&segc->steps.prod, memory_order_acquire) : 0u;
    x3_v0 = segc ? atomic_load_explicit(&segc->steps.vmap_v, memory_order_acquire) + 1u : 0u;
    refused = 0;
    have_end = 0;
    epoch = e;
    seq = 0;
    s = s_base; v_end = 0.0;
    nout = 0;
    p46_dead = 0;                       /* a new epoch keeps no chunk of the old one, nor its P46 refusal */
    p45_have = 0;                       /* a new epoch has no predecessor to join: the checker's first chunk is judged against its intake record */
    nrecent = 0;
    recent_head = 0;
    sec_ord = 0; pub_way = 0.0; pub_s1 = s_base;
    sec_ax_on = 0;
    sec_off[0] = 0.0;
    pend.active = 0;
    rnx.on = rnx.last = 0;
    pace.line = pace.gap = 0.0; pace.n0 = pace.n; pace.t0 = pace.last = pace.now; pace.first = 1; pace.a = pace.b; pace.done = pace.sent;       /* a new program: its lines may come at another pace */
    pilot_nintake = 0;                  /* the INTAKE records of THIS epoch (the declaration is one) */
    if (gw_on) {
        gw_epoch(e, s_base);            /* (-G): the wire's EPOCH_START authority from the same (e, s_base) words, no second read */
    }
}

/* ------------------------------------------------------------ limits */
#define LIM_V_MIN 1e-6 /* mm/s: the floor the blends already have (TP3_PROVE_VMIN); at 1 % override it is 1e-8 mm/s, below which stock counts the machine as standing (TP_VEL_EPSILON) */
static int lim_ok(const tpn_lim *lim)
{
    if (!(lim->V >= LIM_V_MIN && lim->V <= TP3_V_MAX) || !(lim->A >= TP3_A_MIN && lim->A <= TP3_A_MAX) ||
        !(lim->J >= TP3_J_MIN && lim->J <= TP3_J_MAX)) {
        return -1;
    }
    return 0;
}

/* per axis limits in force when the move was queued; an axis without
 * limits is not part of the machine and can only appear with zero
 * displacement; the jerk is never above what the cycle can shape
 * (acceleration from 0 to its limit in two cycles) */
static void axis_limits(const tp3_intake *r, tpn_axlim *ax)
{
    /* the rule RT certifies every chunk with (C4) */
    tp3_axis_limits(r->ax_vel, r->ax_acc, r->ax_jerk, r->planner_type, r->cycle_time, ax);
}

/* Path limits of the move: the chain-rule projection of the axis limits
 * over the whole primitive (tpn_geom, from Luca Toniolo's tpnext). With
 * the path speed within V, its acceleration within A and its jerk within
 * J, every axis stays within its velocity, acceleration and jerk limit.
 * The speed is also capped by canon's path limit of the move and by the
 * feed at the highest override. Lines also take canon's acceleration and
 * jerk, which for a line under identity kinematics are the same numbers
 * computed independently. */
static int move_limits(const tp3_intake *r, const tpn_geom *g, tpn_lim *lim, tpn_lim *lim2)
{
    tpn_axlim ax;
    tpn_vec G, G1, G2;
    axis_limits(r, &ax);
    tpnGeomBounds(g, &G, &G1, &G2);
    double vcap = TPN_BIG;
    if (r->ini_maxvel > 0.0) {
        vcap = r->ini_maxvel;
    }
    /* a synchronized move's speed comes from the spindle, not from vel
     * (canon passes the feed per revolution there): its cap is the move's
     * own limit (P3.8) */
    if (!r->sync && r->vel > 0.0 && r->max_feed_scale > 0.0) {
        double vtop = tp3_ovr_mul(r->vel, r->max_feed_scale);   /* never above the exact feed x override */
        if (vtop < vcap) {
            vcap = vtop;
        }
    }
    tpnLimits(&ax, &G, &G1, &G2, vcap, !r->sync && r->vel > 0.0 ? r->vel : vcap, lim);
    /* D1 (B5): band 2, the same bounds for the highest feed override: on curves a higher speed ceiling with the
     * acceleration and jerk left at it (valid for every lower speed too); the RT governor uses it only where the
     * operator asks for more than band 1 allows. Synchronized moves take no override. */
    double fs = !r->sync && r->vel > 0.0 && r->max_feed_scale > 1.0 ? r->max_feed_scale : 1.0;
    if (fs > 1.0) {
        tpnLimits(&ax, &G, &G1, &G2, vcap, tp3_ovr_mul(r->vel, fs), lim2);
    } else {
        *lim2 = *lim;
    }
    if (r->kind == TP3_IN_LINE || r->kind == TP3_IN_TAP) {
        double T = fmax(r->cycle_time, 0.001);          /* as tp3_axis_limits */
        double jc = r->planner_type == 1 && r->ini_maxjerk > 0.0 ? r->ini_maxjerk : r->acc / (2.0 * T);
        if (r->acc > 0.0 && r->acc < lim->A) {
            lim->A = r->acc;
        }
        if (jc > 0.0 && jc < lim->J) {
            lim->J = jc;
        }
        *lim2 = *lim;                          /* a line's bounds do not depend on its speed */
    }
    if (kins_on) {                              /* and what the joints allow on it */
        const double was = fmax(lim->V, lim2->V);
        tpn_jb jb; kins_axes = *lim;            /* the axes' set, the parts of a line are lowered from it */
        if (tp3_kins_bounds_move(g, was, &jb) != 0) {
            kins_none = 1;
            return -1;
        }
        tp3_kins_lower(&jb, !r->sync && r->vel > 0.0 ? r->vel : vcap, lim);
        tp3_kins_lower(&jb, fs > 1.0 ? tp3_ovr_mul(r->vel, fs) : !r->sync && r->vel > 0.0 ? r->vel : vcap, lim2);
        if (fmax(lim->V, lim2->V) < 0.01 * was) {
            if (pole_refuse) {
                kins_none = 2;
                kins_want = was;
                return -1;
            }
            if (!kins_told) {
                kins_told = 1;
                loop_msg(LM_KINS, r->iseq, 3.0, fmax(lim->V, lim2->V), was, 0.0);
            }
        }
    }
    if (!(lim2->V >= lim->V && lim2->A <= lim->A && lim2->J <= lim->J)) {
        *lim2 = *lim;                          /* only a faster, gentler set is a band 2 */
    }
    return !r->sync && r->vel > 0.0 && r->vel < LIM_V_MIN ? -1 : lim_ok(lim);
}

/* a curved move's region carries one (A, J) for every speed up to its cap V, so the cross term 3 v a g1 of the
 * jerk budget is charged at V although an arc is mostly run far below it (a circle: A 52.7 where it could take 82 at
 * 0.9 V). Two speed bands over the same region: band 1 = the limits at TP3_BAND_SPLIT * V (more A and J, valid for
 * every speed up to that), band 2 = the move's own limits (D1, the gentler set up to V). Each is tpnLimitsAt at its own
 * top speed, which is what RT's certificate (tp3_chunk_certify) checks, so each holds for every speed inside it.
 * Not for a synchronized move (RT compares the spindle's demand with the region's V), not with a feed override band
 * (the slot is taken), and only where band 1 gains TP3_BAND_GAIN in acceleration: where it gains less, the second
 * search RT makes near the ceiling costs more than it returns. Returns 1 with *b1, else 0 (the move's own limits). */
#ifndef TP3_BAND_SPLIT                     /* band 1's top speed as a fraction of the move's cap V */
#define TP3_BAND_SPLIT 0.9
#endif
#ifndef TP3_BAND_GAIN                      /* the least acceleration gain (band 1 A / the move's own A) that is published */
#define TP3_BAND_GAIN 1.4
#endif
static int curve_band1(const tp3_intake *r, const tpn_geom *g, const tpn_lim *lim, const tpn_lim *lim2, tpn_lim *b1)
{
    if (kins_on || r->sync || r->kind != TP3_IN_ARC || g->type != TPN_ARC || !(lim->V > 0.0 && lim->V < TPN_BIG)       /* with joints the move's own set */
            || lim2->V != lim->V || lim2->A != lim->A || lim2->J != lim->J) {
        return 0;
    }
    tpn_axlim ax;
    tpn_vec G, G1, G2;
    tpn_caps caps;
    axis_limits(r, &ax);
    tpnGeomBounds(g, &G, &G1, &G2);
    tpnLimitCaps(&ax, &G, &G1, &G2, &caps);
    if (!caps.curved) {
        return 0;
    }
    tpnLimitsAt(&ax, &G, &G1, &G2, 1.0, TP3_BAND_SPLIT * lim->V, caps.curved, b1);
    /* fail closed: a set that is not a faster, gentler partner of the move's own limits is not published.
     * lim_ok returns 0 when the limits are fine and -1 when they are not (not a predicate), hence == 0. */
    return b1->V < lim->V && b1->A >= TP3_BAND_GAIN * lim->A && b1->J >= lim->J && lim_ok(b1) == 0;
}

/* TP3X2B3_BAND_BEGIN ( X-2b3, cut by ctl_planner_refuse.c)
 *  #1 (stock Rung 1, plan G64 blends for the highest feed override on band 1): the set one blend region publishes as its ONLY band in the
 * checked -G route. lim2 is the region's set for the highest override (tp3_join: its speed cap for that feed, the acceleration and jerk left at it; proved by
 * tp3_blend_prove with band 2 on, and by the  oracle, policy B2: 0 violations over 19,671 regions and 242,838 discrete windows at 100 % and 200 %).
 * It is taken only where it is a real band 2 of lim (faster and gentler: the rule of set_band2) and valid; else lim itself (a region with no band 2, an
 * unset lim2 with V = 0, NaN, or out of range). Returns 1 if lim2 was taken, else 0. The caller then publishes it as band 1 and leaves reg2 all zero. */
static int blend_band1(const tpn_lim *lim, const tpn_lim *lim2, tpn_lim *out)
{
    if (lim2 && lim2->V >= lim->V && lim2->A <= lim->A && lim2->J <= lim->J && lim_ok(lim2) == 0) {
        *out = *lim2;
        return 1;
    }
    *out = *lim;
    return 0;
}
/*  #1, arcs: the bands a piece of the held move is published with. In the checked -G route (g_on) an arc is ONE band at the move's own limits (the geometry cap V):
 * no curve_band1 split, no band 2 (*l2 = 0, so reg2 stays all zero and the section builder never meets BAND2 on an arc); a feed override above 100 % rides the cap V.
 * A LINE has lim2 == lim already (move_limits), so this changes no line. Without -G the earlier rule (curve_band1 split, lim2 as band 2) is unchanged. Returns band 1 */
static const tpn_lim *arc_band_select(int g_on, const tp3_intake *r, const tpn_geom *g, const tpn_lim *lim, const tpn_lim *lim2, tpn_lim *b1, const tpn_lim **l2)
{
    if (g_on) {
        *l2 = 0;
        return lim;
    }
    *l2 = lim2;
    return curve_band1(r, g, lim, lim2, b1) ? b1 : lim;
}
/* TP3X2B3_BAND_END */

/* ------------------------------------------------------------ publishing */

static void remember(const tp3_chunk *c)
{
    int i;
    if (pub_s1 >= TP3_S_WRAP) pub_way += TP3_S_FRAME;   /* tp3_next_s0 */
    pub_s1 = c->s1;
    for (i = 0; i < c->nreg; i++) {
        int k = (recent_head + nrecent) % NRECENT;
        if (nrecent == NRECENT) {
            recent_head = (recent_head + 1) % NRECENT;
            k = (recent_head + nrecent - 1) % NRECENT;
        } else {
            nrecent++;
        }
        recent[k].s1 = sec_off[sec_ord % NRECENT] + pub_way + (i + 1 < c->nreg ? c->reg[i + 1].s0 : c->s1);
        /* above band 1's ceiling RT is in band 2, the gentler set: the stop it needs is the lower of the two.
         * This is not gated on curve_band1 having made the split: it holds for every region that carries a band 2,
         * so it also lowers the stop-distance memory for a band 2 that the feed override publishes (move_limits with
         * the feed scale above 1, and blend parts), which uses the same slot. That is deliberate: RT is in band 2
         * there only while the feed scale is above 1 (or the speed is above band 1's V), so at 100 % this
         * over-estimates the stop distance (the safe side) and above 100 % it is the set RT runs in, where the
         * memory used to hold band 1's harder A and J. The test programs published no override band, and none ran
         * with the live override above 100 %: an arc or blend under a feed override above 100 % with a binding
         * curve cap is not covered by any test row. */
        recent[k].A = c->reg2[i].V > 0.0 ? fmin(c->reg[i].A, c->reg2[i].A) : c->reg[i].A;
        recent[k].J = c->reg2[i].V > 0.0 ? fmin(c->reg[i].J, c->reg2[i].J) : c->reg[i].J;
    }
    if (c->piece.stop_end == 1) {       /* v28: the section ends here (2 = at rest there, the section goes on) */
        double off = sec_off[sec_ord % NRECENT] + pub_way + c->s1; pub_way = pub_s1 = 0.0;
        sec_ord++;
        sec_off[sec_ord % NRECENT] = off;
    }
}

/* the programmed feed of a move; of a thread : pitch x commanded spindle speed, set by realtime; the same of a cut in feed per revolution; none for
 * any other synchronized one (RT takes its speed from the spindle) */
static double prog_feed(const tp3_intake *r)
{
    return r->sync && r->sync != TP3_SYNC_POSITION && !(r->canon_type & TP3_CT_PER_REV) ? 0.0 : r->vel;
}

/* queue one chunk starting in move iseq on [s, s + len) */
/* D1 (B5): a region's band 2, published only where it differs from band 1 (all zero = none) */
static void set_band2(tp3_region *r2, const tp3_region *r1, const tpn_lim *lim2)
{
    /* only a faster, gentler set is a band 2 (RT rejects anything else as bad limits) */
    if (lim2 && (lim2->V != r1->V || lim2->A != r1->A || lim2->J != r1->J)
            && lim2->V >= r1->V && lim2->A <= r1->A && lim2->J <= r1->J) {
        r2->s0 = r1->s0;
        r2->V = lim2->V;
        r2->A = lim2->A;
        r2->J = lim2->J;
    } else {
        memset(r2, 0, sizeof(*r2));
    }
}

static void emit(uint64_t iseq, int kind, const tpn_geom *g, const tpn_blend *b, double u0,
        double len, const tpn_lim *lim, const tpn_lim *lim2, double feed, int seg_end, int stop_end, int sync)
{
    tp3_chunk *c = &outbox[nout++];
    if (!sec_ax_on) { sec_ax_pin = cur_ax_pin(); sec_ax_on = 1; }
    outbox_pt[nout - 1] = emit_pt;
    outbox_arc[nout - 1] = (unsigned char)p45_cur_arc;      /* what the blend's successor is, for the admission judge */
    memset(c, 0, sizeof(*c));
    c->seq = seq++;
    c->epoch = epoch;
    c->s0 = s;
    c->s1 = s + len;
    c->nreg = 1;
    c->reg[0].s0 = c->s0;
    c->reg[0].V = lim->V;
    c->reg[0].A = lim->A;
    c->reg[0].J = lim->J;
    set_band2(&c->reg2[0], &c->reg[0], lim2);
    c->piece.kind = kind;
    c->piece.stop_end = stop_end;
    c->piece.seg_end = seg_end;
    c->piece.iseq = iseq;
    c->piece.u0 = u0;
    c->piece.feed = feed >= 0.0 && feed <= TP3_V_MAX ? feed : 0.0;
    c->piece.sync = sync;
    if (g) {
        c->piece.geom = *g;
    }
    if (b) {
        c->piece.blend = *b;
        if (kind == TP3_PIECE_BLEND) {          /* rows 6 and 7 of a degree-5 blend are literal +0.0 */
            c->piece.bdeg = emit_deg;
            if (emit_deg == TP3_BDEG_QUINTIC) memset(c->piece.blend.c[6], 0, 2 * sizeof c->piece.blend.c[6]);
        }
    }
    c->checksum = tp3_chunk_checksum(c);
    s = tp3_next_s0(c->piece.stop_end, c->s1); v_end = stop_end ? 0.0 : lim->V;      /* v28: a new section starts at +0.0 */
    if (c->piece.stop_end == 1) sec_ax_on = 0;
}

/* outbox chunk i would trip CG_GEOM or CG_GAP behind its predecessor (position, tangent, curvature or iseq of the checker's join judge) and the predecessor is
 * published or cannot be changed: nothing is repaired. This chunk and every later one are dropped unpublished and one REFUSED chunk (C7, as refuse) takes their place in the
 * chain (same seq, same s0): RT faults on it, the planner plans nothing more in this epoch. */
static void p45_refuse_chunk(int i)
{
    static const tpn_lim rl = { 1.0, 1.0, 1.0 };
    const uint64_t iseq = outbox[i].piece.iseq, sq = outbox[i].seq;
    const double s0 = outbox[i].s0;
    p45_n_refuse++;
    loop_msg(LM_P45, iseq, (double)p45_last_mask, s0, 0.0, 0.0);
    nout = i;
    seq = sq;
    s = s0;
    pend.active = 0;
    emit_pt = 0;                        /* 's rule for every refusal chunk: not certified (the checker refuses the kind) */
    emit(iseq, TP3_PIECE_REFUSED, 0, 0, 0.0, 1e-6, &rl, 0, 0.0, 1, 1, 0);
    refused = 1;
}

/* the one set of limits of an arc. For every axis  V^3 G2 + 3 V A G1 + J G <= jerk  and  V^2 G1 + A G <= acceleration (tpnGeomBounds; the checker's certificate has the same sums). What turning at V leaves of the jerk, c = jerk - V^3 G2,
 * is shared by A and J: J = (c - 3 V A G1) / G. A is the one with the shortest change of speed by dv: the least of dv / A + A / J, that is A = c / (3 V G1 + sqrt(c G / dv)). 1 = l is a valid set */
static int arc_set(const tpn_axlim *ax, const tpn_vec *G, const tpn_vec *G1, const tpn_vec *G2, const tpn_jb *jb, double V, double dv, tpn_lim *l)
{
    return (jb ? tp3_kins_split(ax, G, G1, G2, jb, V, dv, l) : tp3_lim_split(ax, G, G1, G2, V, dv, l)) && lim_ok(l) == 0;     /* jb = and the joints */
}

/* one change of speed by dv */
static double arc_ramp(double dv, const tpn_lim *l)
{
    return dv * l->J >= l->A * l->A ? dv / l->A + l->A / l->J : 2.0 * sqrt(dv / l->J);
}

/* both changes of speed, from v0 up to q and down to v1: their time, and their way in *way */
static double arc_ramps(double v0, double v1, double q, const tpn_lim *l, double *way)
{
    const double t0 = arc_ramp(q - v0, l), t1 = arc_ramp(q - v1, l);
    *way = 0.5 * (q + v0) * t0 + 0.5 * (q + v1) * t1;
    return t0 + t1;
}

/* the time for a way len from v0 to v1 (above V: V) with the highest speed V. When V is not reached on it: HUGE_VAL with whole = 1, else the time with the speed that is. HUGE_VAL too when the change from v0 to v1 does not fit into len */
static double arc_time(double len, double v0, double v1, double V, const tpn_lim *l, int whole)
{
    double way, t;
    v0 = fmin(v0, V);
    v1 = fmin(v1, V);
    t = arc_ramps(v0, v1, V, l, &way);
    if (way > len) {
        double lo = fmax(v0, v1), hi = V;
        int k;
        if (whole) {
            return HUGE_VAL;
        }
        (void)arc_ramps(v0, v1, lo, l, &way);
        if (way > len) {
            return HUGE_VAL;
        }
        for (k = 0; k < 30; k++) {
            const double q = 0.5 * (lo + hi);
            (void)arc_ramps(v0, v1, q, l, &way);
            if (way <= len) {
                lo = q;
            } else {
                hi = q;
            }
        }
        if (!(lo > 0.0)) {
            return HUGE_VAL;
        }
        V = lo;
        t = arc_ramps(v0, v1, V, l, &way);
    }
    return t + (len - way) / V;
}

/* the set for len of an arc between pieces with the speeds v0 and v1 (0 = a stop; below 0 = the arc itself goes on). lim: the set of tpnLimitsAt, its V stays the highest speed. 1 = out is the set, 0 = lim stays. Another set is taken only when
 * nothing takes longer with it: not the arc at its feed, not the arc at its highest speed, not a stop from its feed (Pause, feed 0); of several the one with the least sum of the first and the last */
static int arc_lim(const tp3_intake *r, const tpn_geom *g, double len, double v0, double v1, const tpn_lim *lim, tpn_lim *out)
{
    tpn_axlim ax;
    tpn_vec G, G1, G2;
    tpn_lim l;
    double V = lim->V, run = fmin(r->vel, V), best = HUGE_VAL, t;
    int k, found = 0;
    if (r->kind != TP3_IN_ARC || g->type != TPN_ARC || r->sync || !(run > 0.0)) {
        return 0;
    }
    axis_limits(r, &ax);
    tpnGeomBounds(g, &G, &G1, &G2);
    tpn_jb rows, *jb = 0;
    if (kins_on) {
        if (tp3_kins_bounds_move(g, V, &rows) != 0) {
            return 0;
        }
        jb = &rows;
    }
    if (v1 < 0.0) {                     /* only a part of the arc goes out: the arc itself goes on behind it */
        v0 = v1 = HUGE_VAL;
    }
    const double e0 = v0, e1 = v1, t_top = arc_time(len, e0, e1, V, lim, 0), t_stop = arc_ramp(run, lim);
    v0 = v0 < run ? v0 : HUGE_VAL;      /* an end that is not slower than the arc runs changes nothing */
    v1 = v1 < run ? v1 : HUGE_VAL;
    const double t_run = arc_time(len, v0, v1, run, lim, 0);
    if (fmin(v0, v1) < run) {           /* a slower end: above the speed with the least time of its own the arc is not faster at any feed */
        const double slow = fmin(v0, v1), low = fmax(v0 < run ? v0 : 0.0, v1 < run ? v1 : 0.0);
        double W = lim->V;
        for (k = 0; k < 30 && W >= low && W > slow; k++, W *= 0.9) {
            if (arc_set(&ax, &G, &G1, &G2, jb, W, W - slow, &l) && (t = arc_time(len, v0, v1, W, &l, 1)) < best) {
                best = t;
                V = W;
            }
        }
        run = fmin(r->vel, V);
    }
    const double dv[3] = { run, run - v0, run - v1 };   /* at this V: the shortest stop, or the shortest change to one of the ends */
    best = t_run + t_stop;
    for (k = 0; k < 3; k++) {
        if (dv[k] > 0.0 && (k == 0 || dv[k] < run) && arc_set(&ax, &G, &G1, &G2, jb, V, dv[k], &l)) {
            const double a = arc_time(len, v0, v1, run, &l, 0), b = arc_ramp(run, &l);
            if (a <= t_run && b <= t_stop && a + b < best && arc_time(len, e0, e1, V, &l, 0) <= t_top) {
                best = a + b;
                *out = l;
                found = 1;
            }
        }
    }
    return found;
}

/* the held move from pub_u to u_to, one piece with the sets lim, lim2 */
static void emit_piece(double u_to, int seg_end, int stop_end, const tpn_lim *lim, const tpn_lim *lim2)
{
    /* a cut within rounding of the end of one of the run's moves is that end. The piece then ends
     * there exactly and reports it (seg_end), and the next piece starts after it; otherwise the end lands
     * on a piece's own s0 or s1, where RT rejects it, or between two pieces, where nobody reports it */
    double tol = 8.0 * DBL_EPSILON * (fabs(s) + pend.bm.geom.L);
    int k; const double vn = stop_end ? 0.0 : emit_vn; emit_vn = -1.0;
    for (k = 0; k < pend.nmid; k++) {
        if (pend.mid_u[k] > pend.pub_u && fabs(pend.mid_u[k] - u_to) <= tol) {
            u_to = pend.mid_u[k];
            break;
        }
    }
    double len = u_to - pend.pub_u;
    if (!(len > 1e-9)) {
        if (stop_end || seg_end) {
            /* the rules keep a positive rest wherever a stop or an end must
             * be published; if that ever fails, RT stops at the published
             * end and the move is never reported done: visible, not silent */
            loop_msg(LM_EMPTY, pend.r.iseq, 0.0, 0.0, 0.0, 0.0);      /* through the logger's ring, never a write in the loop */
        }
        return;
    }
    /* the move at pub_u, and the ends of the run's moves inside the piece */
    uint64_t first = pend.iseq0;
    int n = 0;
    double s0 = s, mids[TP3_PIECE_MIDS];
    for (k = 0; k < pend.nmid; k++) {
        if (pend.mid_u[k] <= pend.pub_u) {
            first = pend.iseq0 + (uint64_t)k + 1;
        } else if (pend.mid_u[k] < u_to) {
            mids[n++] = s0 + (pend.mid_u[k] - pend.pub_u);
        } else if (pend.mid_u[k] == u_to) {
            seg_end = 1;        /* a move of the run ends exactly here */
        }
    }
    tpn_lim b1;
    const tpn_lim *l2 = 0;
    const tpn_lim *l1 = arc_band_select(gw_on, &pend.r, &pend.bm.geom, lim, lim2, &b1, &l2); if (gw_on && arc_lim(&pend.r, &pend.bm.geom, len, v_end, vn, lim, &b1)) l1 = &b1;
    if (stop_end == 2 && !(stop_jout >= (l2 && l2->V > 0.0 ? fmax(l1->J, l2->J) : l1->J) * (1.0 - 1e-13))) stop_end = 1;       /* 1e-13: rounding of the direction, inside the 1e-12 of the checker */
    /* Match tp3chk's inclusive [iseq, iseq + nmid], including cuts inside a run. */
    emit_pt = 0;
    for (k = (int)(first - pend.iseq0); k <= (int)(first - pend.iseq0) + n; k++) {
        int pt = k == pend.nmid ? pend.r.planner_type : pend.mid_pt[k];
        emit_pt |= pt == 1;
    }
    emit(first, pend.r.kind == TP3_IN_LINE ? TP3_PIECE_LINE : TP3_PIECE_ARC, &pend.bm.geom, 0,
            pend.pub_u, len, l1, l2, prog_feed(&pend.r), seg_end, stop_end, pend.r.sync);
    if (n > 0) {
        tp3_chunk *c = &outbox[nout - 1];
        c->piece.nmid = n;
        for (k = 0; k < n; k++) {
            c->piece.mid_s[k] = mids[k];
        }
        c->checksum = tp3_chunk_checksum(c);
    }
    pend.pub_u = u_to;
}

static void emit_parts(double u_to, int seg_end, int stop_end);         /* before long_cuts */
/* the held move from pub_u to u_to; a line cut into parts goes out part by part */
static void emit_interior(double u_to, int seg_end, int stop_end)
{
    if (pend.kp.np > 1) {
        emit_parts(u_to, seg_end, stop_end);
    } else {
        emit_piece(u_to, seg_end, stop_end, &pend.bm.lim, &pend.bm.lim2);
    }
}

static int same_lim(const tpn_lim *a, const tpn_lim *b)
{
    return fabs(a->V - b->V) <= 1e-12 * a->V && fabs(a->A - b->A) <= 1e-12 * a->A
        && fabs(a->J - b->J) <= 1e-12 * a->J;
}

/* canon caps each arc's speed by sqrt(a_n R) from that arc's own radius, which printed G-code rounds, so the arcs of
 * one circle get caps that differ in the eighth digit. Within TP3_CAP_JOIN they are the same caps for a run of one circle,
 * which then takes the lower of each, so no move of it runs above its own */
#define TP3_CAP_JOIN 1e-6
static int near_cap(double a, double b)
{
    return fabs(a - b) <= TP3_CAP_JOIN * fmax(fabs(a), fabs(b));
}

static int near_lim(const tpn_lim *a, const tpn_lim *b)
{
    return near_cap(a->V, b->V) && near_cap(a->A, b->A) && near_cap(a->J, b->J);
}

static void min_lim(tpn_lim *a, const tpn_lim *b)
{
    a->V = fmin(a->V, b->V);
    a->A = fmin(a->A, b->A);
    a->J = fmin(a->J, b->J);
}

/* behind -g only; without -g none of this runs and the planner is the C1 planner. The pilot takes the declared exact-stop one-line
 * section: ONE INTAKE record of the epoch, the ONE chunk it makes (published whole on arrival with seg_end = stop_end = 1, because its term_cond is EXACT: no
 * fence, no held tail), and hands the chunk's own words to the producer (tp3_prod.c). The chunk is still published on the legacy path, unchanged, and stays the
 * geometry and move-completion carrier. The hook sits AFTER tp3_ring_publish, so "the chunk is in the ring" is an actual fact before the section is
 * posted: the producer re-checks the ring's own prod index before the cell and before the HEAD (happens-before, not an assumption). The hook does no I/O, no
 * allocation and no wait: it fills a struct, runs the pure check and does one compare-exchange and a release store (tp3_prod_post). A refusal is a record in the
 * logger ring (LM_PILOT) and an event of the producer's order; no limit, no chunk and no checker input is changed by it. */
static int pilot_g, pilot_n, pilot_period;
static tp3_intake pilot_r;             /* the latest INTAKE record of the epoch (the pilot needs its term_cond and queued feed) */
static int pilot_posted, pilot_reported;

static void pilot_note_intake(const tp3_intake *r)
{
    pilot_nintake++;
    pilot_r = *r;
}

/*  ( planner provenance receipt, nRT, inside the unchanged 65536 trace): the exact identity of one published chunk.
 * FNV-1a 64 (seed 0xcbf29ce484222325, prime 1099511628211) over the little-endian 8-byte image of every scalar member of tp3_chunk in
 * declaration order: int32 sign-extended, uint32 zero-extended, double as its IEEE bits, full arrays, never a padding byte. Bounded
 * (fixed member count), no allocation, no I/O; logged as TP3P_EV_CHUNK_ID right after the chunk's TP3P_EV_CHUNK_PUB. */
static uint64_t cid_w(uint64_t h, uint64_t w)
{
    int b;
    for (b = 0; b < 8; b++) {
        h = (h ^ (w & 0xFFu)) * 1099511628211ull;
        w >>= 8;
    }
    return h;
}
static uint64_t cid_d(uint64_t h, double d)
{
    uint64_t w;
    memcpy(&w, &d, sizeof w);
    return cid_w(h, w);
}
static uint64_t cid_i(uint64_t h, int32_t v)
{
    return cid_w(h, (uint64_t)(int64_t)v);
}
static uint64_t cid_v(uint64_t h, const tpn_vec *v)
{
    int a;
    for (a = 0; a < TPN_NAX; a++) h = cid_d(h, v->v[a]);
    return h;
}
static uint64_t cid_c(uint64_t h, const PmCartesian *c)
{
    return cid_d(cid_d(cid_d(h, c->x), c->y), c->z);
}
static uint64_t chunk_id_fnv(const tp3_chunk *c)
{
    uint64_t h = 0xcbf29ce484222325ull;
    const tp3_piece *p = &c->piece;
    int i, a;
    h = cid_w(h, c->seq); h = cid_w(h, c->epoch); h = cid_d(h, c->s0); h = cid_d(h, c->s1); h = cid_i(h, c->nreg);
    for (i = 0; i < TP3_CHUNK_REGIONS; i++) { h = cid_d(h, c->reg[i].s0); h = cid_d(h, c->reg[i].V); h = cid_d(h, c->reg[i].A); h = cid_d(h, c->reg[i].J); }
    for (i = 0; i < TP3_CHUNK_REGIONS; i++) { h = cid_d(h, c->reg2[i].s0); h = cid_d(h, c->reg2[i].V); h = cid_d(h, c->reg2[i].A); h = cid_d(h, c->reg2[i].J); }
    h = cid_i(h, p->kind); h = cid_i(h, p->stop_end); h = cid_i(h, p->seg_end); h = cid_i(h, p->nmid); h = cid_i(h, p->sync); h = cid_i(h, p->bdeg); h = cid_w(h, p->iseq);   /* bdeg folded after sync */
    for (i = 0; i < TP3_PIECE_MIDS; i++) h = cid_d(h, p->mid_s[i]);
    h = cid_d(h, p->u0); h = cid_d(h, p->feed);
    h = cid_i(h, p->geom.type); h = cid_v(h, &p->geom.p0); h = cid_v(h, &p->geom.p1); h = cid_d(h, p->geom.L); h = cid_v(h, &p->geom.g);
    h = cid_c(h, &p->geom.center); h = cid_c(h, &p->geom.rTan); h = cid_c(h, &p->geom.rPerp); h = cid_c(h, &p->geom.rHelix);
    h = cid_d(h, p->geom.radius); h = cid_d(h, p->geom.spiral); h = cid_d(h, p->geom.angle); h = cid_i(h, p->geom.flat);
    for (i = 0; i < TP3_BLEND_ROWS; i++) for (a = 0; a < TPN_NAX; a++) h = cid_d(h, p->blend.c[i][a]);   /* all eight rows */
    h = cid_d(h, p->blend.H);
    h = cid_w(h, c->cfg_id); h = cid_w(h, c->ldig); h = cid_w(h, c->cserial); h = cid_w(h, (uint64_t)c->checksum);
    return h;
}

static void pilot_chunk(const tp3_chunk *c, tp3_ring *out)
{
    tp3g_iwords w;
    tp3g_icell cell;
    int rc;
    uint64_t pub = atomic_load_explicit(&out->prod, memory_order_acquire);      /* the ring's own count, after this chunk's release store */
    uint64_t ev = tp3_prod_event(TP3P_EV_CHUNK_PUB, pub, c->seq, c->piece.iseq);
    (void)tp3_prod_event(TP3P_EV_CHUNK_ID, c->seq, chunk_id_fnv(c), (uint64_t)(int64_t)c->piece.nmid);   /* the planner provenance receipt of this chunk */
    memset(&w, 0, sizeof w);
    w.cseq = c->seq;
    w.epoch = c->epoch;
    w.iseq = c->piece.iseq;
    w.cfg_id = atomic_load_explicit(&shm->lim_cur, memory_order_acquire);
    w.nintake = pilot_nintake;
    w.s0 = c->s0;
    w.s1 = c->s1;
    w.nreg = c->nreg;
    w.nmid = c->piece.nmid;
    w.reg_s0 = c->reg[0].s0;
    w.reg_V = c->reg[0].V;
    w.reg_A = c->reg[0].A;
    w.reg_J = c->reg[0].J;
    w.reg2_s0 = c->reg2[0].s0;
    w.reg2_V = c->reg2[0].V;
    w.reg2_A = c->reg2[0].A;
    w.reg2_J = c->reg2[0].J;
    w.is_line = c->piece.kind == TP3_PIECE_LINE;
    w.is_exact = pilot_r.iseq == c->piece.iseq && pilot_r.term_cond == TC_TERM_COND_EXACT;     /* the INTAKE record this chunk came from */
    w.sync = c->piece.sync != 0 || pilot_r.sync != 0;
    w.seg_end = c->piece.seg_end != 0;
    w.stop_end = c->piece.stop_end == 1;
    w.feed = pilot_r.iseq == c->piece.iseq ? prog_feed(&pilot_r) : 0.0;     /* the QUEUED value; a chunk that is not the record's is refused as feed 0 */
    w.period = pilot_period;
    rc = pilot_posted ? TP3G_IR_MULTI : tp3g_intake_check(&w, &cell);       /* one section per run: a later chunk is another program shape */
    if (rc == TP3G_IR_OK && tp3_prod_post(&cell, pub, ev) != 0) {
        rc = TP3G_IR_MULTI;
    }
    if (rc == TP3G_IR_OK) {
        pilot_posted = 1;
        return;
    }
    tp3_prod_event(TP3P_EV_REFUSE, (uint64_t)rc, c->piece.iseq, c->seq);
    loop_msg(LM_PILOT, c->piece.iseq, (double)rc, (double)c->seq, 0.0, 0.0);
}

static uint64_t p46_seq, p46_ep, p46_cfg;      /* A cached pass is valid for this chunk and configuration only. */
static int p46_have;
static tp3g_cert_rcpt p46_rc;           /* P46 receipts: chunks, regions, bands2, refusals by code, skips */
static tp3g_cert_why p46_why;           /* what the last refusal named */
/* Take the same seqlock snapshot as tp3chk, including the block hash. */
static int p46_lim_read(tp3g_cert_limits *limits)
{
    uint64_t cur = atomic_load_explicit(&shm->lim_cur, memory_order_acquire), s0, s1, id, digest;
    uint64_t hash = TP3_X1_FNV0;
    const tp3_limblk *b;
    double *lim = limits->lim;
    unsigned i;
    limits->cfg_id = 0;
    if (cur == 0) {
        return 0;
    }
    b = &shm->lim[cur & 1u];
    s1 = atomic_load_explicit(&b->seq1, memory_order_acquire);
    id = b->cfg_id;
    memcpy(lim, (const void *)b->lim, sizeof limits->lim);
    digest = b->L;
    atomic_thread_fence(memory_order_acquire);
    s0 = atomic_load_explicit(&b->seq0, memory_order_relaxed);
    if (s0 != cur || s1 != cur || id != cur) {
        return 0;
    }
    for (i = 0; i < TP3G_CERT_LIMW; i++) {
        uint64_t word;
        if (!isfinite(lim[i])) {
            return 0;
        }
        memcpy(&word, &lim[i], sizeof word);
        hash = tp3_x1_hash_word(hash, word);
    }
    if (hash != digest || !(lim[3u * CHK_BAX] > 0.0)) {
        return 0;
    }
    limits->cfg_id = cur;
    return 1;
}

/* P46: the staged chunk's regions, band 1 and the present second band, over its own geometry, with the checker's own certificate (tp3g_cert_regions). 0 = publish, -1 = defer on a configuration change, 1 = refused: the chunk is not published,
 * nor any later chunk of this epoch (the chain would have a gap), one loop message names the code, the region, the axis and the seq; RT stops at the end of what is published, as for a refused move (C7) */
static int p46_fence(const tp3_chunk *c, int ptype, const tp3g_cert_limits *limits)
{
    tp3g_cert_chunk k;
    double av[CHK_BAX], aa[CHK_BAX], aj[CHK_BAX];
    int rc;
    if (p46_dead) {
        return 1;
    }
    if (p46_have && c->seq == p46_seq && c->epoch == p46_ep && limits->cfg_id == p46_cfg) {
        return 0;                       /* this chunk passed already (it waited for a ring slot) */
    }
    if (tp3g_cert_chunk_of(c, ptype, &k) != 0) {
        return 0;                       /* a tap or a refused piece: the checker refuses the kind, nothing to certify */
    }
    tp3g_cert_axes(limits->lim, ptype, av, aa, aj);
    rc = tp3g_cert_regions(c, &k, av, aa, aj, &p46_why, &p46_rc);
    if (rc != TP3G_CERT_OK) {
        if (limits->cfg_id != atomic_load_explicit(&shm->lim_cur, memory_order_acquire)) {
            return -1;                 /* retry before latching a refusal under an obsolete configuration */
        }
        p46_dead = 1;
        loop_msg(LM_P46, c->piece.iseq, (double)rc, (double)p46_why.region, (double)p46_why.axis, (double)c->seq);
        return 1;
    }
    p46_have = 1;
    p46_seq = c->seq;
    p46_ep = c->epoch;
    p46_cfg = limits->cfg_id;
    return 0;
}

static int flush_outbox(tp3_ring *out)
{
    int i = 0;
    while (i < nout) {
        tp3g_cert_limits limits;
        /* never publish into a newer epoch what belongs to the old one */
        if (atomic_load_explicit(&shm->rt_epoch, memory_order_acquire) != epoch) {
            nout = 0;
            return -1;
        }
        {                       /* the final adjoining words, judged by the checker's own join judge BEFORE the chunk is published */
            chk_jend pj;
            const chk_jend *pkp = 0;
            if (i > 0) {
                chk_join_end_of(&outbox[i - 1], &pj);
                pkp = &pj;
            } else if (p45_have) {
                pkp = &p45_prev;
            }
            if (!p45_admit(pkp, &outbox[i], outbox_arc[i])) {
                p45_refuse_chunk(i);    /* this chunk and the ones behind it are dropped unpublished; one REFUSED chunk takes their place (the loop publishes it next) */
            }
        }
        if (!p46_lim_read(&limits)) {
            p46_rc.skip_nolim++;
            break;
        }
        int rc = p46_fence(&outbox[i], outbox_pt[i], &limits);
        if (rc > 0) {
            nout = 0;                   /* a chunk that fails the checker's certificate is never published (nor is any chunk planned after it in this epoch) */
            return -1;
        }
        if (rc < 0 || limits.cfg_id != atomic_load_explicit(&shm->lim_cur, memory_order_acquire)) {
            break;                     /* changed during certification: keep the chunk staged */
        }
        if (gw_on && gw_open_mode() && outbox[i].piece.kind != TP3_PIECE_REFUSED && !gw_room(out, outbox[i].nreg)) {
            break;              /* no room for all its rows: the chunk stays in the outbox, nothing is claimed */
        }
        tp3_chunk *slot = tp3_ring_claim(out);
        if (!slot) {
            break;              /* RT is behind; it has enough published */
        }
        *slot = outbox[i];
        tp3_ring_publish(out);
        atomic_fetch_add_explicit(&shm->chunk_hb, 1, memory_order_relaxed);   /* the sign of life: a piece is out. A pass that publishes nothing gives none here */
        if (outbox[i].piece.kind != TP3_PIECE_REFUSED) {
            chk_join_end_of(&outbox[i], &p45_prev);     /* the checker keeps this chunk as the predecessor of the next one */
            p45_have = 1;
        }
        if (pilot_g) {
            pilot_chunk(&outbox[i], out);       /* after the publish, so the chunk is in the ring before its section is posted */
        }
        if (gw_on) {
            gw_chunk(&outbox[i], out, &limits, outbox_pt[i]); /* P44 uses the same snapshot as the ring publication. */
        }
        if (plq && !atomic_load_explicit(&plq_stop, memory_order_relaxed)) {   /* a copy into the ring, never a write */
            uint64_t p = atomic_load_explicit(&plq_prod, memory_order_relaxed);
            if (p - atomic_load_explicit(&plq_cons, memory_order_acquire) >= PUBLOG_RECS) {
                /* a one-shot flag and the pin, no message here: the logger thread prints it (or the exit path) */
                plog_stop(PLOG_FULL, outbox[i].seq, 0, 0);
            } else {
                struct timespec t;
                publog_rec *q = &plq[p % PUBLOG_RECS];
                clock_gettime(CLOCK_MONOTONIC, &t);
                q->ns = (uint64_t)t.tv_sec * 1000000000u + (uint64_t)t.tv_nsec;
                q->c = outbox[i];
                atomic_store_explicit(&plq_prod, p + 1, memory_order_release);
            }
        }
        remember(&outbox[i]);
        pace_sent(&outbox[i]);
        i++;
    }
    if (i > 0) {
        memmove(outbox, outbox + i, (size_t)(nout - i) * sizeof(outbox[0]));
        memmove(outbox_pt, outbox_pt + i, (size_t)(nout - i) * sizeof(outbox_pt[0]));
        nout -= i;
    }
    return nout;
}

/* ------------------------------------------------------------ planning */

static int gw_open_mode(void);
/* the planned stop between the held move and the arriving one. 2 = at rest there, the job goes on; 1 = the section and its job end there, as before */
static int rotates(const tpn_vec *a, const tpn_vec *b)     /* a rotary or extra axis (A B C U V W) moves from a to b */
{
    int i;
    for (i = 3; i < TPN_NAX; i++) if (a->v[i] != b->v[i]) return 1;
    return 0;
}
static int stops_inside(void) { return gw_on && !pilot_n && gw_open_mode(); }
static int stop_in_job(const tp3_intake *held, const tp3_intake *r, int atspeed, const tpn_lim *lim, const tpn_lim *lim2, int turns)     /* lim, lim2: the limits of the arriving move */
{                                   /* the checker judges a piece that meets a row border by the stricter row, and the landing does not see the row behind: that one must not be stricter (emit_piece). Only a line
                                     * behind the place: the limits of an arc can still change after the mark is out (another split of them, an arc of the same circle that joins it) */
    stop_jout = lim2->V > 0.0 ? fmin(lim->J, lim2->J) : lim->J;
    return stops_inside() && !kins_on && !turns && !atspeed && !held->sync && !r->sync && held->x4_er == r->x4_er &&
           (!sec_ax_on || cur_ax_pin() == sec_ax_pin) &&
           (held->kind == TP3_IN_LINE || held->kind == TP3_IN_ARC) && r->kind == TP3_IN_LINE &&
           (held->canon_type == EMC_MOTION_TYPE_TRAVERSE) == (r->canon_type == EMC_MOTION_TYPE_TRAVERSE) ? 2 : 1;
}

static int is_stop_cond(int term_cond)
{
    return term_cond == TC_TERM_COND_STOP;     /* a move in G61 waits for the next one, as in G64: the path may go straight on */
}

/* C7 (E6-08): the planner cannot plan move r: the held move is finished with a stop, then one refusal chunk -- a valid
 * frame of tiny length whose piece says REFUSED -- tells RT, which rejects it with that reason (FAULT and a message once
 * the motion before it is at rest) instead of waiting silently for a move that never comes. Nothing more is planned in
 * this epoch. */
static void refuse(const tp3_intake *r)
{
    static const tpn_lim rl = { 1.0, 1.0, 1.0 };
    if (pend.active) {
        emit_interior(pend.bm.geom.L, 1, 1);
        pend.active = 0;
    }
    emit_pt = 0;                        /* not certified (the checker refuses the kind) */
    emit(r->iseq, TP3_PIECE_REFUSED, 0, 0, 0.0, 1e-6, &rl, 0, 0.0, 1, 1, 0);
    refused = 1;
}

static double dist3(tpn_vec const *a, tpn_vec const *b)
{
    double dx = a->v[0] - b->v[0], dy = a->v[1] - b->v[1], dz = a->v[2] - b->v[2];
    return sqrt(dx * dx + dy * dy + dz * dz);
}

/* F3: the distance of two points over every axis a translation moves (a norm, as TP3_ARC_SNAP is used in arc_exact,
 * helix_exact and arc_onto_run); NaN gives a false <= */
static double dist_all(tpn_vec const *a, tpn_vec const *b)
{
    double d = 0.0;
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        d += (a->v[i] - b->v[i]) * (a->v[i] - b->v[i]);
    }
    return sqrt(d);
}

/* TP3X2B3_SPIRAL_BEGIN ( X-2b3, cut by ctl_planner_refuse.c)
 *  #2 (follow the input CAM spiral exactly, as stock does): the input's spiral is NEVER snapped to 0. Only a spiral that is binary64 rounding of an
 * exact circle (the radius at the end differs from the radius at the start by less than TP3_SPIRAL_ROUND, the same 1e-12 mm as tpnArcInit's flat flag) is an exact circle;
 * every other arc keeps its own spiral, centre, radius, angle, L and flat = 0, and plays as the stock spiral (tc.c:276, :354; stock accepts such an arc, interp_internal.hh:79).
 * (Before  the snap was TP3_ARC_SNAP 1e-5 mm: a spiral of 5e-6 mm became a circle and its end moved.) NaN gives 0 (not rounding). */
#define TP3_SPIRAL_ROUND 1e-12
static int spiral_is_rounding(double spiral)
{
    return fabs(spiral) < TP3_SPIRAL_ROUND;
}

/* the formula's end e against the arc's end p1, per axis, as RT's ring check does it (tp3_ring.c:171-177: TP3_GEOM_EPS + 1e-12 |p1| on every axis, plus
 * TP3_ARC_ANGLE_EPS (radius + |spiral|) on x y z: the angle is acos(dot), off by up to about sqrt(2 eps), so the end moves by R times that). 1 if every axis is inside */
static int end_in_ring_bound(tpn_geom const *g, tpn_vec const *e)
{
    double arc = g->type == TPN_ARC ? TP3_ARC_ANGLE_EPS * (g->radius + fabs(g->spiral)) : 0.0;
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        if (!(fabs(e->v[i] - g->p1.v[i]) <= TP3_GEOM_EPS + 1e-12 * fabs(g->p1.v[i]) + (i < 3 ? arc : 0.0))) {
            return 0;
        }
    }
    return 1;
}
/* TP3X2B3_SPIRAL_END */

/* g as the exact circle of its centre and start radius, if it is one (a spiral of rounding size only,  #2: spiral_is_rounding) and its
 * end moves by no more than TP3_ARC_SNAP from pe, the programmed end; 1 if so, else g is left as it is */
static int arc_exact(tpn_geom *g, tpn_vec const *pe)
{
    tpn_geom c = *g;
    tpn_vec e;
    double h;
    int i;
    pmCartMag(&g->rHelix, &h);
    if (g->type != TPN_ARC || !spiral_is_rounding(g->spiral) || !(h < 1e-12)) {
        return 0;
    }
    for (i = 3; i < TPN_NAX; i++) {
        if (g->g.v[i] != 0.0) {
            return 0;
        }
    }
    c.spiral = 0.0;
    c.L = c.angle * c.radius;
    c.flat = 1;
    tpnGeomEnd(&c, &e);
    if (!(c.L > 1e-9) || !(dist3(&e, pe) <= TP3_ARC_SNAP)) {
        return 0;
    }
    for (i = 0; i < 3; i++) {
        c.p1.v[i] = e.v[i];
    }
    *g = c;
    K9C(k9c_exact);
    return 1;
}

/* a helical arc's formula ends up to about R x 2.5e-8 from its programmed end p1: the angle of a turn near 0 or 180 degrees
 * comes from acos and is off by up to about sqrt(2 eps). RT evaluates a piece end through tpnGeomEval, which gives p1 only when
 * u0 + (s1 - s0) reaches L; where the rounding of s1 - s0 falls short, it gives the formula's end, and the stop link to the next
 * move (which starts at p1) is off by the miss. So p1 := the formula's end, if that is within TP3_ARC_SNAP of the programmed end
 * pe, and the next move starts there (note_end), as for an exact circle (arc_exact). 1 if so, else g is left as it is.
 *  #2: a planar spiral arc (spiral above rounding) has the same landing miss, so it takes this too, but only where the miss is the acos
 * rounding RT's ring check allows (end_in_ring_bound, and within TP3_ARC_SNAP of pe): a real spiral mismatch is never moved, p1 stays the programmed end and RT's ring
 * check refuses the chunk loudly. A true helix keeps its earlier rule (within TP3_ARC_SNAP of pe) */
static int helix_exact(tpn_geom *g, tpn_vec const *pe)
{
    tpn_vec e;
    double h;
    int i, spir;
    pmCartMag(&g->rHelix, &h);
    spir = g->type == TPN_ARC && !spiral_is_rounding(g->spiral);
    if (g->type != TPN_ARC || !(h >= 1e-12 || spir)) {
        return 0;
    }
    tpnGeomEnd(g, &e);
    if (!(dist3(&e, pe) <= TP3_ARC_SNAP) || (spir && !end_in_ring_bound(g, &e))) {
        return 0;
    }
    for (i = 0; i < 3; i++) {
        g->p1.v[i] = e.v[i];
    }
    return 1;
}

/* the exact arc g, starting where the held exact arc run ends and on its circle within TP3_ARC_SNAP (centre,
 * radius, plane and sense), planned on the run's circle itself, so that it joins the run exactly (tp3_circle_join); its
 * end may move by no more than TP3_ARC_SNAP from pe, the programmed end. 1 if so, else g is left as it is */
static int arc_onto_run(tpn_geom *g, tpn_vec const *pe, int turn)
{
    tpn_geom const *a = &pend.bm.geom;
    tpn_geom c;
    PmCartesian dc, na, nb, n, v, e;
    EmcPose ps, pf;
    tpn_vec pc;
    double m, ma, mb, d;
    int i;
    if (!pend.active || a->type != TPN_ARC || !a->flat || g->type != TPN_ARC || !g->flat) {
        return 0;
    }
    for (i = 0; i < TPN_NAX; i++) {
        if (!(g->p0.v[i] == a->p1.v[i])) {
            return 0;
        }
    }
    pmCartCartSub(&g->center, &a->center, &dc);
    pmCartMag(&dc, &m);
    if (!(m <= TP3_ARC_SNAP) || !(fabs(g->radius - a->radius) <= TP3_ARC_SNAP)) {
        return 0;
    }
    pmCartCartCross(&a->rTan, &a->rPerp, &na);
    pmCartCartCross(&g->rTan, &g->rPerp, &nb);
    pmCartMag(&na, &ma);
    pmCartMag(&nb, &mb);
    pmCartCartDot(&na, &nb, &d);
    if (!(ma > 0.0 && mb > 0.0) || !(d / (ma * mb) >= 1.0 - 1e-12)) {
        return 0;
    }
    pmCartScalMult(&na, 1.0 / ma, &n);
    /* the end: the run's end turned by g's own angle about the run's centre (not the programmed end projected onto the
     * circle: for a full circle that point lies within rounding of the start, where pmCircleInit's angle flips between
     * a sliver and the whole circle) */
    v.x = g->p0.v[0] - a->center.x;
    v.y = g->p0.v[1] - a->center.y;
    v.z = g->p0.v[2] - a->center.z;
    pmCartCartDot(&v, &n, &d);
    v.x -= d * n.x;
    v.y -= d * n.y;
    v.z -= d * n.z;
    pmCartCartCross(&n, &v, &e);
    e.x = a->center.x + v.x * cos(g->angle) + e.x * sin(g->angle);
    e.y = a->center.y + v.y * cos(g->angle) + e.y * sin(g->angle);
    e.z = a->center.z + v.z * cos(g->angle) + e.z * sin(g->angle);
    tpnPoseFromVec(&ps, &g->p0);
    tpnPoseFromVec(&pf, pe);
    pf.tran = e;
    if (tpnArcInit(&c, &ps, &pf, &a->center, &n, turn < 0 ? -1 - turn : turn)) {
        return 0;
    }
    /* it starts on the run's circle (the run's formula end): the radius is the run's, the spiral only rounding */
    c.spiral = 0.0;
    c.L = c.angle * c.radius;
    c.flat = 1;
    tpnGeomEnd(&c, &pc);
    if (!(fabs(c.angle - g->angle) <= 1e-3) || !(c.L > 1e-9) || !(dist3(&pc, pe) <= TP3_ARC_SNAP)) {
        return 0;
    }
    for (i = 0; i < 3; i++) {
        c.p1.v[i] = pc.v[i];
    }
    *g = c;
    K9C(k9c_onto);
    return 1;
}

/*  (r4): the arc's own formula ends on its p1 within RT's continuity tolerance at a stop (1e-9, tp3_exec.c piece_link): after a
 * stop RT evaluates the formula where s ends, which rounding can leave an ulp short of L, and the next move starts at p1. A moved start
 * can leave a closed helix whose angle pmCircleInit makes exactly 2 pi through acos(dot) == 0 without its closed-circle patch, so its
 * formula ends at the start, not at the programmed end */
static int end_on_formula(tpn_geom const *g)
{
    tpn_vec fe;
    tpnGeomEnd(g, &fe);
    return dist3(&fe, &g->p1) <= 1e-9;
}

/* what the next move needs to start where this one's plan ends; next = its programmed start */
static void note_end(EmcPose const *next, tpn_vec const *planned)
{
    int i;
    tpnVecFromPose(&prog_end, next);
    plan_end = *planned;
    have_end = 0;
    for (i = 0; i < TPN_NAX; i++) {
        have_end |= !(prog_end.v[i] == plan_end.v[i]);
    }
}

/*  (rule (c)): the planner cuts a chunk only at points the path content decides: the end of a stop (stop_end), the end of
 * one of a run's moves (mid_s), the edge of a region (a blend's), and every L_max of s (pub_lmax). Nothing in RT's timing moves a cut. The one
 * thing that does, the deadline's half release (deadline), stays only as the starvation fallback: RT is within its stopping need of
 * the end of what is published and nothing the content decides is left to release. Every firing of it is one stderr message and one
 * count, kept in the HAL pin tp3planner.fallbacks (read it after the run; a run with a count above 0 has chunks that depend on timing).
 * L_max is max(TP3_PUB_LMAX, need(Vmax, A, J) / TP3_PUB_WINDOW), computed once at start-up from the configured limits
 * (pub_lmax_calc, main) and printed in the publog header; it is in machine units like TP3_PUB_FLOOR. TP3_PUB_WINDOW is below RT's window
 * of 64 pieces (TP3_MAX_PIECES), so a stopping need of cuts of L_max fits in it */
#ifndef TP3_PUB_LMAX
#define TP3_PUB_LMAX 10.0
#endif
#ifndef TP3_PUB_WINDOW
#define TP3_PUB_WINDOW 60.0
#endif
static double pub_lmax = TP3_PUB_LMAX;  /* L_max: set once at start-up (pub_lmax_calc, main), the floor until then */
static int x3_period_exact;             /* 1 = the servo period x3_period_ns came from --period-ns */
static const char *x3_period_src = "--period-ns";       /* or, without options, from the machine file */
static uint64_t fallbacks;
/* each firing is queued as a small record in a ring of its own (the same single-producer pattern as plq) and a logger thread prints it: the
 * planning loop does a few stores and no system call for a firing (stderr is the session log file: a write there can block like any
 * other). : the messages of the planning path (loop_msg, LM_*) go through the same ring as records with a code.
 * Full ring: the record is dropped and counted (fbq_dropped for a fallback, lmq_dropped for a message). The thread runs in every run,
 * whatever TP3_PUBLOG says; it also prints the reason a log stopped (plq_why) */
#define FBQ_RECS 256
typedef struct { uint64_t n, iseq; double rs, rv, s, need, rest, len; int half; int code; } fb_rec;   /* code 0: a fallback; else an LM_* message (rs rv s need = its numbers) */
static fb_rec fbq[FBQ_RECS];
#define FBQ_LINE 400
static char fbq_text[FBQ_RECS][FBQ_LINE];       /* the text of an LM_LINE record lies in the slot of the same number */
static _Atomic uint64_t fbq_prod, fbq_cons, fbq_dropped, fbq_logged, lmq_dropped, lmq_logged;
static _Atomic int fbq_stop, fbq_done;
static pthread_t fbq_thr;
static int fbq_on;                      /* the logger thread runs */

/* the planning thread's one producer into the ring: a record, or a counted drop (ring full, or no logger thread) */
static void logq_put(const fb_rec *rec)
{
    uint64_t p = atomic_load_explicit(&fbq_prod, memory_order_relaxed);
    if (!fbq_on || p - atomic_load_explicit(&fbq_cons, memory_order_acquire) >= FBQ_RECS) {
        atomic_fetch_add_explicit(rec->code ? &lmq_dropped : &fbq_dropped, 1, memory_order_relaxed);
        return;
    }
    fbq[p % FBQ_RECS] = *rec;
    atomic_store_explicit(&fbq_prod, p + 1, memory_order_release);
}

static void loop_msg(int code, uint64_t iseq, double a, double b, double c, double d)
{
    fb_rec q = { 0 };
    q.code = code;
    q.iseq = iseq;
    q.rs = a;
    q.rv = b;
    q.s = c;
    q.need = d;
    logq_put(&q);
}

/* a line for the log out of the planning loop: formatted here, written by the logger thread. The log is a file: when the disk is busy a write waits, for a second or more, and
 * the machine would wait for this thread */
static void loop_line(const char *fmt, ...)
{
    const uint64_t p = atomic_load_explicit(&fbq_prod, memory_order_relaxed);
    char *s = fbq_text[p % FBQ_RECS];
    va_list ap;
    if (!fbq_on || p - atomic_load_explicit(&fbq_cons, memory_order_acquire) >= FBQ_RECS) {
        atomic_fetch_add_explicit(&lmq_dropped, 1, memory_order_relaxed);
        return;
    }
    va_start(ap, fmt);
    if (vsnprintf(s, FBQ_LINE, fmt, ap) >= FBQ_LINE) {
        s[FBQ_LINE - 2] = '\n';
    }
    va_end(ap);
    fbq[p % FBQ_RECS] = (fb_rec){ .code = LM_LINE };
    atomic_store_explicit(&fbq_prod, p + 1, memory_order_release);
}

/*  X-2b3 (A5): THE TEXT BELOW IS THE  ORIGINAL AND IS PARTLY STALE. What the checked -G route is today: LINE + BLEND + ARC pieces (the builder admits a whole BLEND, tp3g_intake.c
 * L5a; ARC with the  orders; the planner publishes each blend region and each arc as ONE band, reg2 all zero:  #1); MANY closed exact-stop sections per epoch (the multi-job FIFO of the notes, k up to
 * TP3G_HO_K_MAX); K-ONE and "one section per run" are gone; a section is cut by a planned stop at its corner before it reaches the chunk or row cap (precut_due);
 * a refusal closes the hook for its program only, posts the jobs that closed before it (A3), tells RT to stop at the last proved stop (tp3_prod_hook_closed) and reopens on a
 * higher epoch (gw_reopen). Only a synchronized move, a tap and a refused move still make a chunk the builder refuses (KIND / SYNC).
 *
 *  ( INTEGRATION-DESIGN sections 3 / 6, slice L3): the -G section hook, behind -G only (exclusive with -g). Every chunk the planner has
 * published (flush_outbox, after tp3_ring_publish: the chunk is in the ring) goes to the accepted section wire tp3g_secwire in publish order with the current
 * Seg-I lim_cur, read as the -g pilot reads it. The wire cuts the epoch's chunks into closed exact-stop sections; its builder refuses every shape but a one-region
 * LINE piece (the LINE-only guard: blend, arc, tap, sync, band 2). On the close of the FIRST section the hook checks the slice L1-L4 predicates, copies the
 * section into the hand-off box (tp3g_ho_post: identity words, rows, rowF; no pointer into the wire is kept), releases the wire, and hands the box's job to the
 * producer (tp3_prod_post_job copies it and validates the copy whole with tp3g_cells_of_job before anything is published). The producer thread stays the only
 * writer of the cells, the steps, steps_hb, the carrier words and the log drain. The chunk stays the legacy geometry and move-completion carrier, unchanged.
 * Terminal authority: the closing chunk's PLANNED stop_end word (the wire's close) and nothing else; no observed rest, joint or RT position is read here. LAND is
 * the producer's unchanged rule (only when the generator completed); P.id records whether the producer released a final-cell mark; one section per run (K-ONE;  growth and the L5
 * blend held). Refusals fail closed before the producer has a job: the first one is one LM_GWIRE record (no stdio here) and closes the hook for the run (no
 * retry, no replay, no stream of its own); every later chunk is only counted. Bounded: a static wire and box (cleared before mlockall), no allocation, no file
 * I/O, no wait, no lock; per chunk the wire's validators, at the close O(rows) and two copies of at most TP3G_SEC_ROWS rows. */
enum {
    GW_R_NONE = 0,
    GW_R_WIRE,          /* the wire refused a chunk (rv = TP3G_SW_*, s = the TP3G_SB_* behind SB / REST): seal, cfg 0 or changed, iseq, a non-LINE or other builder refusal, a drop */
    GW_R_ABANDON,       /* an epoch change dropped the open section of the old epoch (nothing of it was posted) */
    GW_R_RING,          /* K-RING: the open section holds TP3_RING_SLOTS chunks and is not closed: its closing chunk could never be published (rv = chunks) */
    GW_R_FALLBACK,      /* a starvation fallback fired in the section's epoch before its close: that stop depends on timing, it is not a planned terminal (rv = firings) */
    GW_R_ORIGIN,        /* K-K: the section is not EPOCH_START at seq 0 with origin +0.0 (rv = rest kind, s = seq_first) */
    GW_R_HANDOFF,       /* tp3g_ho_post refused the section (rv = TP3G_HO_*) */
    GW_R_POST,          /* tp3_prod_post_job refused the job (rv = TP3P_JR_*, -1 = no producer thread or slot taken, TP3P_JR_CE_BASE + TP3G_CE_*: CE_CAP is K-CELL) */
    GW_R_ONE,           /* K-ONE: a chunk after the posted job (another section, or a later epoch) */
    GW_R_LATER,         /* K-END: a chunk after the held closed section before its terminal fence (rv = the section's seq_last, s = its iseq_last) */
    GW_R_TERM,          /* the queued path ended (end_iseq, intake drained) but not at the held section's last move + 1 (rv = end_iseq, s = iseq_last + 1) */
    GW_R_FENCE,         /* the held section changed before its fence (rv = 1 epoch (s = rt_epoch), 2 limit block (s = lim_cur), 3 wire, identity, ring or rows) */
    GW_R_FIFO,          /* the closed-job FIFO is full (GW_FIFO_CAP = min(2 x TP3_RING_SLOTS + 1, TP3_JOB_KSPAN), the conservative two-ring envelope): refused loud, nothing dropped (rv = queued jobs) */
    GW_R_COPY,          /* the copy-time identity: the closed section and its hand-off copy differ (digest), or the copy is not the section (rv = 1 digest, 2 identity) */
    GW_R_N
};
static const char *const gw_text[GW_R_N] = {
    "none",
    "this piece of the path failed a check",
    "a new start dropped the path",
    "a part of the path without a stop has too many pieces",
    "the path ahead ran short",
    "the beginning of the path failed its check (place, order or setup)",
    "the path could not be handed over",
    "the path could not be taken over",
    "a piece came behind the end of the path",
    "a piece came before the stop at the end of the path was confirmed",
    "the end of the queue does not fit the end of the path",
    "the path or its setup changed before it was handed over",
    "too many paths wait",
    "the path could not be copied, or the copy differs",
};
static tp3g_secwire gw_wire;            /* the accumulator and one section, caller-owned (tp3g_secwire.h) */
static tp3g_ho_box gw_box;              /* one slot; the producer copies the job out of it at once */
static int gw_posted, gw_reason, gw_reported;
static double gw_code, gw_detail;       /* the first refusal's code and detail (for the exit line) */
static uint64_t gw_fb0;                 /* the fallback count at the current epoch's start */
static uint64_t gw_after;               /* chunks after the hook closed (job posted or refused) */
static uint64_t gw_iseq;                /* the posted job's first move (the LM_GPRODAB record) */

/*  (-G and -G -n alike): the terminal fence. A planned stop_end closes a SECTION, not the program (a corner stop, a G61 move, a TAP, refuse), so the
 * closed section is no longer posted at its close. It is HELD in the wire (ready, not released; the wire's data stays as it closed, because the hook feeds the
 * wire nothing more while it holds), with the identity below recorded at the close. gw_poll posts it, once per main-loop pass and with plain loads only, when
 * the queued path's terminal holds: RT's end_iseq (tpEndOfPath: Task's end-of-path fence, iseq_next after the last move's intake prod) is the section's last
 * move + 1, the intake is drained to it (cons == prod == end_iseq), nothing waits in the outbox and no move is held (end_of_path's predicate), in the same
 * epoch, with the same limit block, the same section identity, ring count and rows, and no fallback. A chunk before that fence is K-END; a different fence is
 * TERM; an epoch, limit block or identity change is FENCE (an epoch change through reset_epoch stays ABANDON). Each refuses before any job, cell or step, and
 * closes the hook as every other refusal. end_iseq is the QUEUED path's end: a Task wait on motion inside a program sends it too, so a section that ends at
 * such a wait is posted and the program's next chunk is K-ONE (unchanged); no Seg-I word separates the program's end from a drained queue. */
typedef struct {
    int on;                             /* a closed section is held in the wire */
    int n, rest_kind;
    uint64_t epoch, seq_first, seq_last, iseq_first, iseq_last, cfg_id;
    uint64_t pub, ev;                   /* the closing chunk's ring count and trace event (tp3_prod_post_job's arguments, as at the close) */
    uint64_t dig;                       /* FNV-1a 64 of rows[0..n) and rowF[0..n) at the close */
    double origin, s_end;
} gw_hold_rec;
static gw_hold_rec gw_hold;
static uint64_t end_iseq_load(void);

/* TP3X2B3_REFUSE_BEGIN ( X-2b3, cut by ctl_planner_refuse.c; needs fb_rec, logq_put, LM_GWIRE, gw_reason / gw_code / gw_detail, pilot_n, epoch, tp3_prod_hook_*)
 *  (Class 3): ONE choke point for every refusal of the -G hook (the 18 call sites that run outside -n, GW_R_ABANDON's two run only with -n). Besides the record it
 * tells the producer, once per refusal and without a lock or a wait, that no more stream will come (tp3_prod_hook_closed: the producer thread copies the word into Seg-I
 * reserved_od287[0] when its job slot is empty, RT then raises the stock plannerFault -> tpAbort + operator error in about 15 to 25 ms). It is never silent.
 * A5: the record also names the kind of the chunk that was refused and its set band 2 regions (gw_dkind / gw_dmask, set by gw_chunk; -1 / 0 at every other site).
 * Only the FIRST refusal of an open hook sets the reason, code and detail (A3: later refusals while the closed jobs are drained are logged, never overwrite them) */
static unsigned gw_reg2_mask(const tp3_chunk *c)       /* A5: bit k = region k of the chunk carries a band 2 (reg2[k].V > 0) */
{
    unsigned m = 0u;
    int k;
    for (k = 0; k < c->nreg && k < TP3_CHUNK_REGIONS; k++) {
        if (c->reg2[k].V > 0.0) {
            m |= 1u << k;
        }
    }
    return m;
}
static int gw_dkind = -1;               /* A5: piece kind of the chunk being refused (TP3_PIECE_*), -1 = no chunk (gw_poll, gw_epoch) */
static unsigned gw_dmask;               /* A5: bit k = region k of that chunk carries a band 2 (reg2[k].V > 0) */
static uint64_t gw_refuse_epoch;        /* F1: the program epoch of the refusal that closed the hook (gw_epoch reopens on a higher one) */
static uint64_t gw_nrefuse, gw_nreopen, gw_nprecut;     /* all refusals (also those later reopened), reopens, forced pre-cuts */
static int gw_drain_dead;               /* the drain of closed jobs after a refusal ended (a check failed or a post was refused); cleared by the reopen */
static void gw_refuse(int reason, double code, double detail, uint64_t iseq, uint64_t cseq)
{
    fb_rec q = { 0 };
    if (!gw_reason) {
        gw_reason = reason;
        gw_code = code;
        gw_detail = detail;
        gw_refuse_epoch = epoch;
    }
    gw_nrefuse++;
    q.code = LM_GWIRE;
    q.iseq = iseq;
    q.rs = (double)reason;
    q.rv = code;
    q.s = detail;
    q.need = (double)cseq;
    q.rest = (double)(gw_dkind + 1);    /* A5: 0 = no chunk, else the piece kind + 1 */
    q.len = (double)gw_dmask;           /* A5: the band-2 region mask */
    logq_put(&q);
    if (!pilot_n) {
        tp3_prod_hook_closed(epoch, (unsigned)reason, iseq);
    }
}
/* TP3X2B3_REFUSE_END */

/* the held section's rows and rowF, byte by byte (at most TP3G_SEC_ROWS rows; at the close and once at the post) */
static uint64_t gw_digest(const tp3g_secwire_sec *s)
{
    uint64_t h = 1469598103934665603ull;
    size_t k, nb;
    const unsigned char *p;
    int n = s->n >= 0 && s->n <= TP3G_SEC_ROWS && !s->light ? s->n : 0;   /* a light close carries no rows */
    p = (const unsigned char *)s->rows;
    nb = (size_t)n * sizeof(s->rows[0]);
    for (k = 0; k < nb; k++) {
        h = (h ^ p[k]) * 1099511628211ull;
    }
    p = (const unsigned char *)s->rowF;
    nb = (size_t)n * sizeof(s->rowF[0]);
    for (k = 0; k < nb; k++) {
        h = (h ^ p[k]) * 1099511628211ull;
    }
    return h;
}

static void gw_hold_set(const tp3g_secwire_sec *s, uint64_t pub, uint64_t ev)
{
    gw_hold.n = s->n;
    gw_hold.rest_kind = s->rest_kind;
    gw_hold.epoch = s->epoch;
    gw_hold.seq_first = s->seq_first;
    gw_hold.seq_last = s->seq_last;
    gw_hold.iseq_first = s->iseq_first;
    gw_hold.iseq_last = s->iseq_last;
    gw_hold.cfg_id = s->cfg_id;
    gw_hold.pub = pub;
    gw_hold.ev = ev;
    gw_hold.dig = gw_digest(s);
    gw_hold.origin = s->origin;
    gw_hold.s_end = s->s_end;
    gw_hold.on = 1;
}

/* gw_hold_same, gw_unhold and gw_fence_refuse (the K-END hold) are removed with the hold; the copy-time checks of gw_chunk and the post checks of gw_poll replace them */

/* ----  ( / s.6): the multi-job route. Every closed section of the epoch becomes, AT ITS CLOSE, an immutable copied job in
 * the FIFO (the copy-time identity checks of G1: the wire's ready section, its hand-off copy, the digest of rows and rowF of both, the epoch and limit block, the whole-epoch
 * fallback count); gw_poll posts the FIFO head to the producer whenever the producer's slot is empty again (the producer re-arms only after a COMPLETE job, tp3_prod.c), re-checking
 * the copy's digest, epoch, limit block and fallbacks at the post. The first job is K-K exactly as before (EPOCH_START, seq 0, origin +0.0); every later job must be the exact
 * successor of the previous closed one (AFTER_CLOSE, seq_first = seq_last + 1, iseq_first = iseq_last + 1, origin bits = previous s_end bits, same epoch and cfg); no artificial
 * stop, cut or remap: the sections are the planner's own. K-ONE and the K-END hold are gone; K-RING, WIRE, FALLBACK, HANDOFF and POST are unchanged.
 * Capacity: GW_FIFO_CAP closed jobs (the conservative two-ring envelope 2 x SLOTS + 1, capped at TP3_JOB_KSPAN = 1023); a full FIFO refuses loud (GW_R_FIFO), nothing is dropped.
 * Storage: one calloc at the hook's start (before mlockall), never freed during the run; slot reuse only after its job was copied by the producer (tp3_prod_post_job copies the
 * whole job before it returns 0), so no slot is overwritten while it is still to be read.
 * The terminal fence (end_of_path's predicate: end_iseq e, intake drained to e, nothing in the outbox, no held move) is checked whenever it holds: no open section may remain and
 * e must be the last closed section's iseq_last + 1, else GW_R_TERM (as before). It is not latched: a drained queue inside a program (a Task wait) that meets it exactly is a
 * lawful pause; one that does not is TERM, as before. */
#define GW_FIFO_CAP ((2u * TP3_RING_SLOTS + 1u) < TP3_JOB_KSPAN ? (2u * TP3_RING_SLOTS + 1u) : TP3_JOB_KSPAN)   /* 1023 */
typedef struct { tp3g_ho_job j; uint64_t pub, ev, dig, mdig; tp3_rp_row rowR[TP3G_SEC_ROWS]; uint64_t rdig; uint32_t q[TP3G_SEC_ROWS], m[TP3G_SEC_ROWS]; uint8_t z[TP3G_SEC_ROWS]; } gw_fent;   /* q, m: chunk and last move of each row, counted from the section's first */   /* mdig = gw_mdigest of the identity words at copy time, re-checked at post. : rowR = the private |r'| bound of each row (1.0 for a non-blend row), rdig its own FNV, beside the job, never inside it */
static gw_fent *gw_fifo;                /* GW_FIFO_CAP entries, calloc at the hook's start */
static struct { int on, rows; uint64_t seq0, ev, sid; } gw_open;   /* the posted open job being appended */
static uint64_t gw_fhead, gw_ftail;     /* monotonic counts; slot = count % GW_FIFO_CAP; tail - head <= GW_FIFO_CAP */
static uint64_t gw_nclosed, gw_npost, gw_nterm, gw_term_e;
static gw_hold_rec gw_last;             /* the identity of the last closed (copied) section */

static uint64_t gw_epoch_first;
static uint64_t gw_ndrop;               /* closed, never-posted jobs of an older epoch dropped at a fresh start (cumulative; the old receipts and counts stay as they were) */
static uint64_t gw_nstale;              /* sections that closed in the planner's old epoch after RT had already opened a newer one (dropped at gw_chunk, never posted) */
static int gw_have_epoch;               /* gw_epoch ran once (the startup epoch) */

/* the permanent non-realtime line of every gw_epoch decision after the startup epoch (the planning loop does no stdio: the words go into this small
 * record ring and one LM_GEPOCH record carries its serial; the logger prints it and says so if the record was overwritten before it printed). branch: 1 = the
 * receipt route, 2 = fresh start, 3 = refused (-n). Mask, one bit per part of the receipt-route condition in source order: 0 -n 1 no closed section 2 FIFO not empty
 * 3 posted != closed 4 a held section 5 a ready section 6 an open section 7 a wire error 8 the box not empty 9 last iseq unset 10 s_base != 0.0 11 s_base sign bit
 * 12 a fallback in the old epoch 13 matcher refused 14 matcher not reached (an earlier part failed); 15 an open or ready old section abandoned by the wire.
 * Words: the epoch, s_base bits, the last job sid, cfg, iseq_last + 1, s_end bits, the Seg-I receipt target, closed / posted / dropped / stale counts, RT position
 * bits (no RT tick word is mapped in the planner), monotonic ns */
#define GWD_RECS 16u
typedef struct { uint64_t serial, e, sbase, sid, cfg, iseq, end_bits, target, nclosed, npost, drop, ndrop, nstale, rt_s, t_ns; uint32_t mask; int branch; } gwd_rec;
static gwd_rec gwd[GWD_RECS];
static uint64_t gwd_serial;

/* reset_epoch, -G only: the wire's EPOCH_START authority (epoch e, seq 0, s_base). A REST refusal of the wire is sticky and is reported at the next chunk.
 *  ( fresh start): outside -n, a new epoch takes the existing  receipt route when it matches (unchanged); every other epoch advance, which closed the
 * hook before (ABANDON), now starts the route afresh like the startup epoch: the next closed section must be EPOCH_START, seq 0, origin +0.0 and becomes job k 0
 * (gw_epoch_first; the box restarts k at a new epoch), the old epoch's closed jobs not yet posted are dropped (never posted), an open old section dropped by the wire
 * is expected. The old receipts and counters stay; the same-epoch successor rule of gw_chunk is unchanged. -n keeps the earlier behaviour exactly */
/* TP3X2B3_REOPEN_BEGIN ( X-2b3, cut by ctl_planner_refuse.c)
 *  reopen: 1 = the hook stays closed, 0 = it is open (it was, or this call opened it). Outside -n a refusal closes the hook only for the program that
 * made it: a HIGHER epoch (the operator's abort, or the next program, bumps it) is a fresh program, so the reason is cleared and the producer is told to drop the
 * word that tells RT to abort (tp3_prod_hook_clear: it ignores an epoch that is not above the refusal's). The caller then runs its fresh-start branch (wire reset by
 * tp3g_secwire_epoch, the old epoch's unposted jobs dropped, k restarts at 0). -n keeps the earlier behaviour exactly (closed for the run) */
static int gw_reopen(uint64_t e)
{
    if (!gw_reason) {
        return 0;
    }
    if (pilot_n || !(e > gw_refuse_epoch)) {
        return 1;
    }
    gw_reason = 0;
    gw_nreopen++;
    gw_drain_dead = 0;
    tp3_prod_hook_clear(e);
    return 0;
}
/* TP3X2B3_REOPEN_END */

static void gw_epoch(uint64_t e, double s_base)
{
    uint64_t nab = gw_wire.nabandon, drop = 0u;
    int branch = 0, matched = -1;
    gw_dkind = -1;                      /* A5: no chunk is being refused here */
    gw_dmask = 0u;
    gw_open.on = 0;                     /* a new epoch: the old open job is never appended to */
    gw_open.rows = 0;
    if (gw_reopen(e)) {
        return;                         /* the hook is closed: the wire is not fed any more */
    }
    uint64_t end_bits;
    memcpy(&end_bits, &gw_last.s_end, sizeof end_bits);
    if (!pilot_n && gw_nclosed && gw_ftail == gw_fhead && gw_npost == gw_nclosed &&
        !gw_hold.on && !gw_wire.ready && !gw_wire.acc.started && !gw_wire.err &&
        gw_box.state == 0 && gw_last.iseq_last != UINT64_MAX && s_base == 0.0 && !signbit(s_base) &&
        fallbacks == gw_fb0 && (matched = tp3_refusal_matches_w(shm, e, gw_box.job.sid, gw_last.cfg_id,
            gw_last.iseq_last + 1u, end_bits, 0, 0))) {
        gw_epoch_first = gw_nclosed; /* keep cumulative receipts, start at k = 0 */
        branch = 1;
    } else if (!pilot_n) {
        drop = gw_ftail - gw_fhead;     /* closed jobs of the old epoch that were never posted: dropped, never posted */
        gw_fhead = gw_ftail;
        gw_ndrop += drop;
        gw_epoch_first = gw_nclosed;    /* the startup rule: the next closed section is job k 0 at EPOCH_START, seq 0, origin +0.0 (gw_chunk) */
        branch = 2;
    } else if (gw_posted || gw_wire.nsec != 0u) {
        branch = 3;
    }
    if (gw_have_epoch) {                /* the compared words, read only (the decision above is made) */
        gwd_rec *g = &gwd[gwd_serial % GWD_RECS];
        struct timespec ts;
        uint32_t m = 0u;
        m |= (uint32_t)(pilot_n != 0) << 0 | (uint32_t)(gw_nclosed == 0u) << 1 | (uint32_t)(gw_ftail != gw_fhead || drop != 0u) << 2 |
             (uint32_t)(gw_npost != gw_nclosed) << 3 | (uint32_t)(gw_hold.on != 0) << 4 | (uint32_t)(gw_wire.ready != 0) << 5 |
             (uint32_t)(gw_wire.acc.started != 0) << 6 | (uint32_t)(gw_wire.err != 0) << 7 | (uint32_t)(gw_box.state != 0) << 8 |
             (uint32_t)(gw_last.iseq_last == UINT64_MAX) << 9 | (uint32_t)(s_base != 0.0) << 10 | (uint32_t)(signbit(s_base) != 0) << 11 |
             (uint32_t)(fallbacks != gw_fb0) << 12;
        m |= matched == 0 ? 1u << 13 : matched < 0 ? 1u << 14 : 0u;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        g->serial = gwd_serial;
        g->e = e;
        memcpy(&g->sbase, &s_base, sizeof g->sbase);
        g->sid = gw_box.job.sid;
        g->cfg = gw_last.cfg_id;
        g->iseq = gw_last.iseq_last + 1u;
        g->end_bits = end_bits;
        g->target = atomic_load_explicit(&shm->refusal.target, memory_order_relaxed);
        g->nclosed = gw_nclosed;
        g->npost = gw_npost;
        g->drop = drop;
        g->ndrop = gw_ndrop;
        g->nstale = gw_nstale;
        g->rt_s = atomic_load_explicit(&shm->rt_s_bits, memory_order_relaxed);
        g->t_ns = (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
        g->mask = m;
        g->branch = branch;
    }
    if (branch == 3) {
        if (gw_have_epoch) {
            loop_msg(LM_GEPOCH, gwd_serial++, 0.0, 0.0, 0.0, 0.0);
        }
        gw_refuse(GW_R_ABANDON, 1.0, 0.0, 0u, 0u);
        return;
    }
    (void)tp3g_secwire_epoch(&gw_wire, e, s_base);
    gw_hold.on = 0;                     /* a held section was dropped by the wire itself (nabandon): ABANDON below (-n only since the notes) */
    gw_fb0 = fallbacks;
    if (gw_have_epoch) {
        gwd[gwd_serial % GWD_RECS].mask |= (uint32_t)(gw_wire.nabandon != nab) << 15;
        loop_msg(LM_GEPOCH, gwd_serial++, 0.0, 0.0, 0.0, 0.0);
    }
    gw_have_epoch = 1;
    if (gw_wire.nabandon != nab && pilot_n) {
        gw_refuse(GW_R_ABANDON, 0.0, 0.0, 0u, 0u);
    }
}

static uint64_t gw_jdigest(const tp3g_ho_job *j)        /* the same FNV-1a 64 as gw_digest, over the job's rows and rowF */
{
    uint64_t h = 1469598103934665603ull;
    size_t k, nb;
    const unsigned char *p;
    int n = j->n >= 0 && j->n <= TP3G_SEC_ROWS ? j->n : 0;
    p = (const unsigned char *)j->rows;
    nb = (size_t)n * sizeof(j->rows[0]);
    for (k = 0; k < nb; k++) {
        h = (h ^ p[k]) * 1099511628211ull;
    }
    p = (const unsigned char *)j->rowF;
    nb = (size_t)n * sizeof(j->rowF[0]);
    for (k = 0; k < nb; k++) {
        h = (h ^ p[k]) * 1099511628211ull;
    }
    return h;
}

/*  (the row digest covers rows and F only): FNV-1a 64 over the identity words of the copied job, field by field (no padding bytes): epoch, seq, iseq, cfg,
 * rest kind, planned rest s, origin, s_end (bit words), n, k, sid. Taken at copy time after the identity compare, re-checked at post with the row digest */
static uint64_t gw_mword(uint64_t h, uint64_t w)
{
    int b;
    for (b = 0; b < 8; b++) {
        h = (h ^ (w & 0xFFu)) * 1099511628211ull;
        w >>= 8;
    }
    return h;
}
static uint64_t gw_mdigest(const tp3g_ho_job *j)
{
    uint64_t h = 1469598103934665603ull, w;
    h = gw_mword(h, j->epoch); h = gw_mword(h, j->seq_first); h = gw_mword(h, j->seq_last); h = gw_mword(h, j->iseq_first); h = gw_mword(h, j->iseq_last);
    h = gw_mword(h, j->cfg_id); h = gw_mword(h, (uint64_t)(int64_t)j->planned_rest_kind);
    memcpy(&w, &j->planned_rest_s, sizeof w); h = gw_mword(h, w);
    memcpy(&w, &j->origin, sizeof w); h = gw_mword(h, w);
    memcpy(&w, &j->s_end, sizeof w); h = gw_mword(h, w);
    h = gw_mword(h, (uint64_t)(int64_t)j->n); h = gw_mword(h, (uint64_t)j->k); h = gw_mword(h, j->sid);
    return h;
}

/* flush_outbox, -G only: one chunk, already published */
/* the per-row |r'| bound of the OPEN section with the factor of the slider, in the order of the wire accumulator's regions (one entry per actual region, the chunk's R for every region of it) */
static tp3_rp_row gw_rr[TP3G_SEC_ROWS];
static double gw_rs0[TP3G_SEC_ROWS], gw_rs1[TP3G_SEC_ROWS], gw_rF[TP3G_SEC_ROWS];
static int gw_rn;
static uint64_t gw_rdigest(const tp3_rp_row *R, int n)       /* FNV-1a 64 over the bit words of R[0 .. n) */
{
    uint64_t h = 14695981039346656037ull;
    int i, b;
    for (i = 0; i < 2 * n; i++) {
        uint64_t u;
        memcpy(&u, i % 2 ? &R[i / 2].slide : &R[i / 2].R, sizeof u);
        for (b = 0; b < 8; b++) {
            h ^= (u >> (8 * b)) & 0xFFu;
            h *= 1099511628211ull;
        }
    }
    return h;
}
/* the private attachment of the CLOSED section: the same clip and zero-width rule as tp3g_sec_rows, each kept row matched to its region by the bits of s0, s1 and F. The wire's own accumulator is re-initialised when a section closes, so the spans come from the planner's copy made as each chunk was added (gw_rs0 / gw_rs1 / gw_rF); 0 = ok, else a code */
static int gw_make_rowR(const tp3g_secwire_sec *sec, tp3_rp_row *out)
{
    int i;
    if (gw_rn != sec->n || sec->n < 1 || sec->n > TP3G_SEC_ROWS) return 1;
    for (i = 0; i < sec->n; i++) {
        const double a0 = fmax(gw_rs0[i], sec->origin), a1 = fmin(gw_rs1[i], sec->s_end);
        if (!(a1 > a0)) return 2;
        if (memcmp(&sec->rows[i].s0, &a0, sizeof a0) || memcmp(&sec->rows[i].s1, &a1, sizeof a1) || memcmp(&sec->rowF[i], &gw_rF[i], sizeof(double))) return 3;
        if (!(gw_rr[i].R >= 1.0) || !isfinite(gw_rr[i].R)) return 4;
        out[i] = gw_rr[i];
    }
    return 0;
}
static tp3_rp_row gw_rowR_tmp[TP3G_SEC_ROWS];

/* (R-A), the ring (TP3_OPEN=0 switches it off): the OPEN job. Once the open section holds OPEN_AT chunks (before the old chunk precut) and the producer's slot is
 * empty with nothing queued, its rows so far are posted as an open prefix (same identity checks as a closed job), and every further chunk's rows are appended
 * beside it; the section closes at its real planned stop. The chunk ring cap no longer cuts the section: its chunks leave the ring as they are checked and
 * played. The 2048-row table stays, so the row precut stays. or once more than half as many program lines are in it as OPEN_AT, as many as make OPEN_AT chunks with a rounding at every corner: a piece of a run
 * of short lines holds up to 33 of them, and LinuxCNC hands over about one line per servo cycle. */
#define GW_OPEN_AT 440
static int gw_open_env = -1;
static uint64_t gw_rowq[TP3G_SEC_ROWS], gw_rowi[TP3G_SEC_ROWS];
static uint8_t gw_rowz[TP3G_SEC_ROWS];  /* 1 = the row ends at a planned stop inside the job (stop_end 2) */
static tp3g_secwire_sec gw_osec;
#define GW_RM(k) ((unsigned)(k) & (TP3G_SEC_ROWS - 1u))     /* the planner's row stores are rings */
#define GW_WM(k) ((unsigned)(k) & (TP3G_SEC_ROWS - 1u))     /* the slot of a WRITE */
#define GW_ROWCAP ((int)TP3_X1_WIN - 4)
static int gw_force_open;               /* the next waiting chunk no longer fits */
static int gw_open_mode(void)
{
    if (gw_open_env < 0) {
        const char *s = getenv("TP3_OPEN");
        gw_open_env = !s || strcmp(s, "0") != 0;     /* the ring is on; TP3_OPEN=0 = closed sections, for comparisons */
    }
    return gw_open_env;
}
static int gw_open_rows(int n)          /* hand the rows [gw_open.rows, n) of the accumulator to the open job: 0 = done or nothing, TP3P_APPEND_NOROOM = later, -1 = refused */
{
    static tp3g_row r[TP3G_SEC_ROWS];
    const tp3g_secacc *a = &gw_wire.acc;
    int k, rc;
    if (n <= gw_open.rows)
        return 0;
    for (k = gw_open.rows; k < n; k++) {
        const unsigned q = GW_RM(k);
        if (!(gw_rs1[q] > gw_rs0[q]) || !(gw_rr[q].R >= 1.0) || !isfinite(gw_rr[q].R)) {     /* the s1 > s0 check is on each append */
            gw_refuse(GW_R_COPY, 7.0, (double)k, gw_rowi[q], gw_rowq[q]);
            return -1;
        }
        r[q].s0 = gw_rs0[q];            /* as it came; the collector's rows (a->s0, a->s1) go down with every frame (tp3_frame.h) */
        r[q].s1 = gw_rs1[q];
        r[q].V = a->V[q];
        r[q].A = a->A[q];
        r[q].J = a->J[q];
    }
    rc = tp3_prod_append(gw_open.sid, gw_open.rows, n - gw_open.rows, r, a->F, gw_rr, gw_rowq, gw_rowi, gw_rowz);
    if (rc == TP3P_APPEND_NOROOM)
        return rc;
    if (rc != 0) {                      /* not accepted: the count stays, loud */
        gw_refuse(GW_R_COPY, 9.0, (double)rc, gw_rowi[GW_RM(n - 1)], gw_rowq[GW_RM(n - 1)]);
        return -1;
    }
    gw_open.rows = n;
    return 0;
}
static void gw_open_append(void)        /* the certified rows [gw_open.rows, ready) of the open section (never a row P44 has not certified) */
{
    const int n = tp3g_secwire_cert_ready(&gw_wire);
    if (n <= gw_wire.acc.n)
        (void)gw_open_rows(n);
}
static void gw_open_try(tp3_ring *out)
{
    const tp3g_secacc *a = &gw_wire.acc;
    const tp3g_ho_job *j;
    uint64_t pub, rte, lc, sid, iseq0;
    int k, first, rc, n0;
    if (!gw_open_mode() || gw_open.on || gw_reason || gw_drain_dead || pilot_n || !gw_fifo || gw_ftail != gw_fhead || gw_hold.on || gw_wire.err ||
        gw_wire.ready || !a->started || a->own || a->closed || !tp3_prod_ready() || (!gw_force_open && a->seq_last - a->seq_first + 1u < (uint64_t)GW_OPEN_AT && a->iseq_last - gw_wire.iseq_first < (uint64_t)GW_OPEN_AT / 2u && a->s_end < TP3_S_FRAME))
        return;
    rte = atomic_load_explicit(&shm->rt_epoch, memory_order_acquire);
    lc = atomic_load_explicit(&shm->lim_cur, memory_order_acquire);
    if (rte != gw_wire.epoch || epoch != gw_wire.epoch || lc != gw_wire.cfg_sec)
        return;
    first = gw_nclosed == gw_epoch_first;
    if (first ? (gw_wire.rest.kind != TP3G_REST_EPOCH_START || a->seq_first != 0u)
              : (gw_wire.rest.kind != TP3G_REST_AFTER_CLOSE || gw_wire.epoch != gw_last.epoch || gw_wire.cfg_sec != gw_last.cfg_id ||
                 a->seq_first != gw_last.seq_last + 1u || gw_wire.iseq_first != gw_last.iseq_last + 1u))
        return;
    if (!(a->origin == 0.0 && !signbit(a->origin)))
        return;
    /* the HEAD waits for every chunk of the prefix: keep it well inside the 512-slot ring; certified rows only */
    for (n0 = tp3g_secwire_cert_ready(&gw_wire); n0 > 1 && gw_rowq[n0 - 1] - a->seq_first >= (uint64_t)GW_OPEN_AT; n0--) { }
    if (n0 < 2 || !tp3_prod_open_ok(gw_rowq, n0))
        return;
    memset(&gw_osec, 0, offsetof(tp3g_secwire_sec, rows));
    gw_osec.epoch = gw_wire.epoch;
    gw_osec.seq_first = a->seq_first;
    gw_osec.seq_last = gw_rowq[n0 - 1];
    gw_osec.iseq_first = gw_wire.iseq_first;
    gw_osec.iseq_last = gw_rowi[n0 - 1];
    gw_osec.cfg_id = gw_wire.cfg_sec;
    gw_osec.rest_kind = gw_wire.rest.kind;
    gw_osec.rest_s = gw_wire.rest.s;
    gw_osec.origin = a->origin;
    gw_osec.s_end = a->s1[n0 - 1];
    gw_osec.n = n0;
    for (k = 0; k < n0; k++) {
        gw_osec.rows[k].s0 = a->s0[k];
        gw_osec.rows[k].s1 = a->s1[k];
        gw_osec.rows[k].V = a->V[k];
        gw_osec.rows[k].A = a->A[k];
        gw_osec.rows[k].J = a->J[k];
        gw_osec.rowF[k] = a->F[k];
    }
    rc = tp3g_ho_post(&gw_box, &gw_osec);
    if (rc != TP3G_HO_OK) {
        gw_refuse(GW_R_HANDOFF, (double)rc, 1.0, a->iseq_last, a->seq_last);
        return;
    }
    j = tp3g_ho_take(&gw_box);
    if (!j) {
        (void)tp3g_ho_done(&gw_box);
        gw_refuse(GW_R_COPY, 2.0, 1.0, a->iseq_last, a->seq_last);
        return;
    }
    sid = j->sid;                       /* the handoff stays borrowed across the producer's own copy: no second job copy here */
    iseq0 = j->iseq_first;
    pub = atomic_load_explicit(&out->prod, memory_order_acquire);     /* every chunk of the prefix is published (this thread is the ring's only producer) */
    gw_iseq = iseq0;
    rc = tp3_prod_post_open(j, gw_rr, gw_rowq, gw_rowi, gw_rowz, pub, a->seq_last + 1u, gw_open.ev, 0);
    (void)tp3g_ho_done(&gw_box);
    if (rc != 0) {
        gw_refuse(GW_R_POST, (double)rc, 1.0, a->iseq_last, a->seq_last);
        gw_drain_dead = 1;
        return;
    }
    gw_open.on = 1;
    gw_open.rows = n0;
    gw_open.seq0 = a->seq_first;
    gw_open.sid = sid;
    gw_posted = 1;
    loop_line("tp3planner: TP3_OPEN_POST sid %llu seq0 %llu chunks %llu rows %d s_end %.9f iseq %llu..%llu pub %llu certified %d of %d\n", (unsigned long long)sid,
            (unsigned long long)a->seq_first, (unsigned long long)(gw_osec.seq_last - a->seq_first + 1u), n0, gw_osec.s_end, (unsigned long long)gw_wire.iseq_first,
            (unsigned long long)gw_osec.iseq_last, (unsigned long long)pub, tp3g_secwire_cert_ready(&gw_wire), a->n);
    gw_open_append();                   /* certified rows past the initial prefix, if there are any */
}

/* may this waiting chunk be claimed now? All its rows or none: the open section's rows not yet released by the producer, plus this chunk's, stay
 * within GW_ROWCAP. Not open yet and no room: open now (W1); the producer's slot busy: the chunk stays in the outbox, the job before always ends. */
static int gw_room(tp3_ring *out, int nreg)
{
    static uint64_t since_tail = UINT64_MAX;
    static double since;
    static int said;
    const tp3g_secacc *a = &gw_wire.acc;
    const int held = a->started && !a->closed ? a->n : 0, far = !gw_open.on && held > 0 && a->s_end >= TP3_S_WRAP;     /* tp3_frame.h: the next chunk is in the second frame, so the job must be open first */
    int holder = 0, tail = gw_open.on ? tp3_prod_tail(&holder) : 0;
    if (gw_reason || gw_drain_dead || (!far && held + nreg - tail <= GW_ROWCAP)) {
        since_tail = UINT64_MAX;
        return 1;
    }
    if (!gw_open.on) {
        gw_force_open = 1;
        gw_open_try(out);
        gw_force_open = 0;
    } else {
        gw_open_append();
    }
    tail = gw_open.on ? tp3_prod_tail(&holder) : 0;
    if ((!far || gw_open.on) && held + nreg - tail <= GW_ROWCAP)
        return 1;
    if (since_tail != (uint64_t)tail || !said) {        /* the clock is read only while the watch line is still to come */
        struct timespec ts;
        clock_gettime(CLOCK_MONOTONIC, &ts);
        const double now = (double)ts.tv_sec + 1e-9 * (double)ts.tv_nsec;
        if (since_tail != (uint64_t)tail) {
            since_tail = (uint64_t)tail;
            since = now;
            said = 0;
        } else if (now - since > 5.0) {
            said = 1;
            loop_line("tp3planner.c:%d TP3_HOLD 5 s mutual wait or long stand: tail %d head %d asked %d floor %d holder %d open %d known_rows %d\n", __LINE__, tail, held, held + nreg, tail,
                    holder, gw_open.on, gw_open.on ? gw_open.rows : 0);
        }
    }
    return 0;
}

static int ax_told;                     /* the lines about it are written once: 1 = kinematics, 2 = PLANNER_TYPE 0 */
static unsigned char ax_rev[TP3_INTAKE_SLOTS];      /* by iseq: the move has a feed per revolution */

/* may every axis change its acceleration as fast as the rows of this path ask for? The calculation axis by axis and its judge (tp3chk_ax.h) take the jerk limits of the machine file in any case. PLANNER_TYPE 0 asks for
 * none, and the rows are made for none (tp3_axis_limits): where the file gives a lower one, a stop would have to brake harder than its axes may, and only a speed was left whose stop is over in 23 ms */
static int can_follow(const double *lim, int ptype)
{
    double v[TPN_NAX], a[TPN_NAX], own[TPN_NAX];
    tpn_axlim way;
    int i;

    if (ptype == 1)
        return 1;
    tp3_axis_limits(lim, lim + TPN_NAX, lim + 2 * TPN_NAX, ptype, lim[3 * TPN_NAX], &way);
    tp3g_cert_axes(lim, 1, v, a, own);
    for (i = 0; i < TPN_NAX; i++)
        if (!(way.jerk[i] <= own[i] * (1.0 + 1e-9)))
            return 0;
    return 1;
}

static void gw_chunk(const tp3_chunk *c, tp3_ring *out, const tp3g_cert_limits *limits, int ptype)
{
    {                                   /* first of all: the producer sees the rows of this chunk only behind this */
        static tp3_piece q;
        q = c->piece;
        if (ax_rev[q.iseq % TP3_INTAKE_SLOTS])
            q.sync = TC_SYNC_VELOCITY;  /* in the copy for the producer only: such a job keeps the limits of its rows */
        tp3_prod_piece(c->epoch, c->seq, c->s0, &q);
        const int off = kins_on ? 1 : can_follow(limits->lim, ptype) ? 0 : 2;
        tp3_prod_axes(limits->cfg_id, off ? 0 : (ax_on == 2 ? 2 : 1), limits->lim);
        if ((off & ~ax_told) && cur_ax_pin()) {
            ax_told |= off;
            loop_line(off == 1 ? "tp3planner: [TP3]AXIS_LIMITS is not used where the limits of the joints are kept along the path: one common limit along it. A machine without kinematics gets faster when its axes have the same limits as their joints\n" :
                    "tp3planner: PLANNER_TYPE 0: the jerk limits of the machine file do not count, and there is one common limit along the path. With 1 they count, and each axis can go up to its own limits\n");
        }
    }
    const tp3g_secwire_sec *sec;
    const tp3g_ho_job *j;
    gw_fent *f;
    uint64_t pub, ev, nopen, dig, lc, rte;
    int rc, first;
    if (gw_reason) {
        gw_after++;
        return;
    }
    gw_dkind = (int)c->piece.kind;      /* A5: what a refusal below names: the piece kind and the regions that carry a band 2 */
    gw_dmask = gw_reg2_mask(c);
    pub = atomic_load_explicit(&out->prod, memory_order_acquire);      /* the ring's own count, after this chunk's release store (as pilot_chunk) */
    ev = tp3_prod_event(TP3P_EV_CHUNK_PUB, pub, c->seq, c->piece.iseq);
    (void)tp3_prod_event(TP3P_EV_CHUNK_ID, c->seq, chunk_id_fnv(c), (uint64_t)(int64_t)c->piece.nmid);   /* the planner provenance receipt of this chunk */
    {   /* the bound of this chunk and its factor of the slider. A blend must have its private bound, and it must be the one its PUBLISHED words give (same feeds, same arithmetic): else the existing refusal */
        const unsigned rbase = (unsigned)gw_wire.acc.n;
        static const double none[3] = { HUGE_VAL, HUGE_VAL, HUGE_VAL };
        double a[TPN_NAX];
        tp3_rp_caps k;
        int kk;
        if (c->piece.kind == TP3_PIECE_BLEND) {
            const rp_ent *e = rp_find(c);
            if (!e) {
                gw_refuse(GW_R_COPY, 3.0, 0.0, c->piece.iseq, c->seq);
                return;
            }
            if (tp3_rprime_caps(c->piece.blend.c, c->piece.bdeg, c->piece.blend.H, 0, e->F, c->piece.sync ? 1.0 : tp3_way_turn, c->piece.feed, &k) != TP3_RP_OK || k.R != e->R) {
                gw_refuse(GW_R_COPY, 4.0, 0.0, c->piece.iseq, c->seq);
                return;
            }
        } else {
            way_rates(&c->piece.geom, a);
            if (tp3_rprime_caps(0, 0, 0.0, a, none, c->piece.sync ? 1.0 : tp3_way_turn, TP3_V_MAX, &k) != TP3_RP_OK) {
                gw_refuse(GW_R_COPY, 4.0, 0.0, c->piece.iseq, c->seq);
                return;
            }
        }
        {
            int holder = 0;
            const int tail = gw_open.on ? tp3_prod_tail(&holder) : 0;
            gw_wire.acc.floor = tail;   /* the accumulator ring's oldest row still needed */
            gw_wire.light = gw_open.on; /* an open job closes with its end words only */
            if (c->nreg < 0 || (long)rbase + c->nreg - tail > (long)TP3G_SEC_ROWS) {
                loop_line("tp3planner.c:%d TP3_REFUSE chunk rows: tail %d head %u asked %u floor %d holder %d open %d\n", __LINE__, tail, rbase, rbase + (unsigned)c->nreg, tail, holder, gw_open.on);
                gw_refuse(GW_R_COPY, 5.0, 0.0, c->piece.iseq, c->seq);
                return;
            }
        }
        for (kk = 0; kk < c->nreg; kk++) {
            gw_rr[GW_WM(rbase + (unsigned)kk)] = (tp3_rp_row){ k.R, k.slide };
            gw_rowq[GW_WM(rbase + (unsigned)kk)] = c->seq;
            gw_rowz[GW_WM(rbase + (unsigned)kk)] = c->piece.stop_end == 2 && kk + 1 == c->nreg;
            gw_rowi[GW_WM(rbase + (unsigned)kk)] = c->piece.iseq + (uint64_t)c->piece.nmid;
            gw_rs0[GW_WM(rbase + (unsigned)kk)] = c->reg[kk].s0;
            gw_rs1[GW_WM(rbase + (unsigned)kk)] = kk + 1 < c->nreg ? c->reg[kk + 1].s0 : c->s1;
            gw_rF[GW_WM(rbase + (unsigned)kk)] = c->piece.feed;
        }
        gw_rn = (int)rbase + c->nreg;
    }
    tp3g_secwire_cert_lim(&gw_wire, limits);
    tp3g_secwire_cert_ptype(&gw_wire, ptype);
    tp3g_secwire_cert_open(&gw_wire, gw_open_mode());
    rc = tp3g_secwire_chunk(&gw_wire, c, limits->cfg_id);
    if (rc != TP3G_SW_OK) {
        if (rc == TP3G_SW_CERT)
            loop_line("tp3planner: TP3_P44_REFUSE code %d chunk %llu cell %d edge %d axis %d V %.17g A %.17g J %.17g lo %.17g hi %.17g open %d certified %d\n", gw_wire.cwhy.code,
                    (unsigned long long)gw_wire.cwhy.seq, gw_wire.cwhy.cell, gw_wire.cwhy.edge, gw_wire.cwhy.axis, gw_wire.cwhy.V, gw_wire.cwhy.A, gw_wire.cwhy.J, gw_wire.cwhy.lo, gw_wire.cwhy.hi,
                    gw_open.on, tp3g_secwire_cert_ready(&gw_wire));
        gw_refuse(GW_R_WIRE, (double)rc, (double)gw_wire.sb, c->piece.iseq, c->seq);
        return;
    }
    sec = tp3g_secwire_ready(&gw_wire);
    if (!sec) {
        nopen = c->seq - gw_wire.acc.seq_first + 1u;    /* the open section's chunks, all waiting in Seg-C until its close */
        if (gw_open_mode()) {
            gw_open.ev = ev;
            if (gw_open.on)
                gw_open_append();
            else
                gw_open_try(out);
            if (gw_wire.acc.own && nopen >= (uint64_t)TP3_RING_SLOTS)      /* a thread is handed over closed, and its end would never fit into the ring */
                gw_refuse(GW_R_RING, (double)nopen, 0.0, c->piece.iseq, c->seq);
            return;
        }
        if (nopen >= (uint64_t)TP3_RING_SLOTS) {
            gw_refuse(GW_R_RING, (double)nopen, 0.0, c->piece.iseq, c->seq);
        }
        return;
    }
    /* closed on this chunk's planned stop_end */
    if (!pilot_n && sec->epoch == epoch && atomic_load_explicit(&shm->rt_epoch, memory_order_acquire) > sec->epoch) {
        (void)tp3g_secwire_release(&gw_wire);   /* RT already opened a newer epoch the planner has not reset to yet: this old-epoch section is dropped, never
                                                 * posted, before any of its checks; the next pass's reset_epoch starts the route afresh (gw_epoch). The later FENCE
                                                 * check below still refuses every other epoch or limit-block difference */
        gw_nstale++;
        return;
    }
    if (!gw_open_mode() && fallbacks != gw_fb0) {       /* the ring: a stop at the end of the last known move is a planned one (ring_dry) */
        (void)tp3g_secwire_release(&gw_wire);
        gw_refuse(GW_R_FALLBACK, (double)(fallbacks - gw_fb0), 0.0, c->piece.iseq, c->seq);
        return;
    }
    first = gw_nclosed == gw_epoch_first;
    if (first ? (sec->rest_kind != TP3G_REST_EPOCH_START || sec->seq_first != 0u || !(sec->origin == 0.0 && !signbit(sec->origin)))
              : (sec->rest_kind != TP3G_REST_AFTER_CLOSE || sec->epoch != gw_last.epoch || sec->cfg_id != gw_last.cfg_id || gw_last.seq_last == UINT64_MAX
                 || sec->seq_first != gw_last.seq_last + 1u || gw_last.iseq_last == UINT64_MAX || sec->iseq_first != gw_last.iseq_last + 1u
                 || !(sec->origin == 0.0 && !signbit(sec->origin)))) {        /* v28: every section starts at +0.0 */
        double kind = (double)sec->rest_kind, sf = (double)sec->seq_first;
        (void)tp3g_secwire_release(&gw_wire);
        gw_refuse(GW_R_ORIGIN, kind, sf, c->piece.iseq, c->seq);
        return;
    }
    rte = atomic_load_explicit(&shm->rt_epoch, memory_order_acquire);
    lc = atomic_load_explicit(&shm->lim_cur, memory_order_acquire);
    if (!pilot_n && sec->epoch == epoch && rte > sec->epoch) {
        (void)tp3g_secwire_release(&gw_wire);   /* RT opened a newer epoch between the first read above and this one: the same stale drop */
        gw_nstale++;
        return;
    }
    if (rte != sec->epoch || epoch != sec->epoch || lc != sec->cfg_id) {
        double code = (rte != sec->epoch || epoch != sec->epoch) ? 1.0 : 2.0;
        (void)tp3g_secwire_release(&gw_wire);
        gw_refuse(GW_R_FENCE, code, code == 1.0 ? (double)rte : (double)lc, c->piece.iseq, c->seq);
        return;
    }
    if (gw_open.on) {                   /* the open job closes on its real planned stop: its last rows, then the close; nothing is queued */
        if (sec->seq_first != gw_open.seq0 || sec->n < gw_open.rows) {
            (void)tp3g_secwire_release(&gw_wire);
            gw_refuse(GW_R_COPY, 8.0, (double)sec->n, c->piece.iseq, c->seq);
            return;
        }
        {
            int orc = 0;
            if (gw_open_mode() && tp3g_secwire_cert_ready(&gw_wire) != sec->n)
                orc = 1;                /* the certified count must be the whole closed section */
            if (!orc)
                orc = gw_open_rows(sec->n);      /* the last rows come from the accumulator ring, all of them before the next section's first chunk */
            if (!orc)
                orc = tp3_prod_close(gw_open.sid, sec->n);
            if (orc) {
                (void)tp3g_secwire_release(&gw_wire);
                gw_refuse(GW_R_COPY, 10.0, (double)orc, c->piece.iseq, c->seq);
                return;
            }
        }
        loop_line("tp3planner: TP3_OPEN_CLOSE sid %llu seq0 %llu seq_last %llu chunks %llu rows %d s_end %.9f iseq_last %llu pub %llu\n",
                (unsigned long long)gw_open.sid, (unsigned long long)sec->seq_first, (unsigned long long)sec->seq_last,
                (unsigned long long)(sec->seq_last - sec->seq_first + 1u), sec->n, sec->s_end, (unsigned long long)sec->iseq_last, (unsigned long long)pub);
        gw_hold_set(sec, pub, ev);
        (void)tp3g_secwire_release(&gw_wire);
        gw_hold.on = 0;
        gw_last = gw_hold;
        gw_open.on = 0;
        gw_nclosed++;
        gw_npost++;
        return;
    }
    if (!gw_fifo || gw_ftail - gw_fhead >= (uint64_t)GW_FIFO_CAP) {
        (void)tp3g_secwire_release(&gw_wire);
        gw_refuse(GW_R_FIFO, (double)(gw_ftail - gw_fhead), 0.0, c->piece.iseq, c->seq);
        return;
    }
    dig = gw_digest(sec);
    {
        const int rrc = gw_make_rowR(sec, gw_rowR_tmp);      /* before the wire is released (its accumulator is the only holder of the region spans) */
        if (rrc) {
            (void)tp3g_secwire_release(&gw_wire);
            gw_refuse(GW_R_COPY, 6.0, (double)rrc, c->piece.iseq, c->seq);
            return;
        }
    }
    rc = tp3g_ho_post(&gw_box, sec);
    gw_hold_set(sec, pub, ev);          /* the closed section's identity, recorded at its close (reused record type; gw_hold.on is cleared below, nothing is held) */
    (void)tp3g_secwire_release(&gw_wire);
    gw_hold.on = 0;
    if (rc != TP3G_HO_OK) {
        gw_refuse(GW_R_HANDOFF, (double)rc, 0.0, c->piece.iseq, c->seq);
        return;
    }
    j = tp3g_ho_take(&gw_box);
    if (!j) {
        (void)tp3g_ho_done(&gw_box);
        gw_refuse(GW_R_COPY, 2.0, 0.0, c->piece.iseq, c->seq);
        return;
    }
    f = &gw_fifo[gw_ftail % (uint64_t)GW_FIFO_CAP];
    f->j = *j;                          /* the immutable copy; the box is empty again below */
    (void)tp3g_ho_done(&gw_box);
    f->pub = pub;
    f->ev = ev;
    memcpy(f->rowR, gw_rowR_tmp, (size_t)f->j.n * sizeof f->rowR[0]);   /* the private bound beside the job (the job's rows came from the same section: gw_make_rowR matched them) */
    f->rdig = gw_rdigest(f->rowR, f->j.n); for (int k = 0; gw_open_mode() && k < f->j.n; k++) { f->q[k] = (uint32_t)(gw_rowq[k] - f->j.seq_first); f->m[k] = (uint32_t)(gw_rowi[k] - f->j.iseq_first); f->z[k] = gw_rowz[k]; }     /* this section's rows begin at slot 0 */
    f->dig = gw_jdigest(&f->j);
    if (f->dig != dig) {
        gw_refuse(GW_R_COPY, 1.0, 0.0, c->piece.iseq, c->seq);
        return;
    }
    if (f->j.n != gw_hold.n || f->j.epoch != gw_hold.epoch || f->j.seq_first != gw_hold.seq_first || f->j.seq_last != gw_hold.seq_last
            || f->j.iseq_first != gw_hold.iseq_first || f->j.iseq_last != gw_hold.iseq_last || f->j.cfg_id != gw_hold.cfg_id || f->j.planned_rest_kind != gw_hold.rest_kind
            || memcmp(&f->j.origin, &gw_hold.origin, sizeof(double)) != 0 || memcmp(&f->j.s_end, &gw_hold.s_end, sizeof(double)) != 0
            || f->j.k != (uint32_t)(gw_nclosed - gw_epoch_first)) {
        gw_refuse(GW_R_COPY, 2.0, 0.0, c->piece.iseq, c->seq);
        return;
    }
    f->mdig = gw_mdigest(&f->j);     /* after the identity compare above */
    gw_last = gw_hold;
    gw_ftail++;
    gw_nclosed++;
}

/* the ring is on: a section that closed before its ring job was opened goes out as a ring job whose rows are all there: one way for every section (the start sends what it needs, the generator drives as far as realtime can take in) */
static int gw_post_whole(const gw_fent *f)
{
    static uint64_t q[TP3G_SEC_ROWS], m[TP3G_SEC_ROWS];
    int k, rc;
    for (k = 0; k < f->j.n; k++) {
        q[k] = f->j.seq_first + f->q[k];
        m[k] = f->j.iseq_first + f->m[k];
    }
    rc = tp3_prod_post_open(&f->j, f->rowR, q, m, f->z, f->pub, f->j.seq_last + 1u, f->ev, 1);
    if (rc == 0)
        loop_line("tp3planner: TP3_OPEN_POST sid %llu seq0 %llu chunks %llu rows %d s_end %.9f iseq %llu..%llu pub %llu whole\n", (unsigned long long)f->j.sid, (unsigned long long)f->j.seq_first,
                (unsigned long long)(f->j.seq_last - f->j.seq_first + 1u), f->j.n, f->j.s_end, (unsigned long long)f->j.iseq_first, (unsigned long long)f->j.iseq_last, (unsigned long long)f->pub);
    return rc;
}

/* THE QUEUE HAS RUN DRY (the ring): 1 = the held move goes out now, whole, with a stop at its end. Stock starts with what is in its queue, plays it to its end and stops at the end of the last known move. Here, when no move has come for TP3_PUB_GRACE:
 * an open job runs: when it needs path beyond all rows it was given, and the machine stands (before that the next move may still come, and then no stop is added); a job before it runs or waits: not yet, it always ends;
 * an open section without a job: its job starts with the rows that are there (a full motion queue whose moves make few pieces would wait for ever); where it cannot, or where there is no section, the held move goes out */
static int ring_dry(void)
{
    if (elapsed(&pend.since) < TP3_PUB_GRACE)
        return 0;
    if (gw_open.on)
        return tp3_prod_dry();
    if (!tp3_prod_ready() || gw_ftail != gw_fhead || gw_wire.ready)
        return 0;
    gw_force_open = 1;
    gw_open_try(&segc->chunks);
    gw_force_open = 0;
    return !gw_open.on;
}

/* the main loop, -G only, once per pass: post the FIFO head when the producer's slot is empty; check the terminal fence when it holds. Plain loads, no wait, no stdio */
static void gw_poll(tp3_ring *out)
{
    gw_fent *f;
    uint64_t e, cons, prod, rte, lc;
    int rc;
    if (!gw_fifo || !out || gw_drain_dead) {
        return;
    }
    gw_dkind = -1;                      /* A5: a refusal here names no chunk */
    gw_dmask = 0u;
    if (gw_open.on && tp3_prod_ready())
        gw_open.on = 0;                 /* the producer released the open job early (its own abort): nothing more is appended */
    else if (!gw_open.on)
        gw_open_try(out);
    else
        gw_open_append();               /* every planner pass, chunk or not */
    /* after a refusal the jobs that closed BEFORE it are still posted, in order, so RT plays them to their stored stops and then lands at the last proved
     * stop, the F1 word then ends the program. Only NEW chunks stay refused (gw_chunk). Every check below is unchanged, so a job that no longer passes
     * is not posted; the first failure while draining (or the first refusal in this block) ends the drain for the run, loud once (gw_refuse logs it) and never repeated */
    if (gw_ftail != gw_fhead && tp3_prod_ready()) {
        f = &gw_fifo[gw_fhead % (uint64_t)GW_FIFO_CAP];
        rte = atomic_load_explicit(&shm->rt_epoch, memory_order_acquire);
        lc = atomic_load_explicit(&shm->lim_cur, memory_order_acquire);
        if (!pilot_n && rte > epoch && epoch == f->j.epoch) {
            return;                     /* RT opened a newer epoch the planner has not reset to yet: nothing is posted now; the next pass's reset_epoch drops this
                                         * old-epoch job (gw_epoch). The producer may already have released its slot (cancel_release needs rt_epoch > the old job's epoch) */
        }
        if (rte != f->j.epoch || epoch != f->j.epoch) {
            gw_refuse(GW_R_FENCE, 1.0, (double)rte, f->j.iseq_last, f->j.seq_last);
            gw_drain_dead = 1;               /* A3: the drain ends */
            return;
        }
        if (lc != f->j.cfg_id) {
            gw_refuse(GW_R_FENCE, 2.0, (double)lc, f->j.iseq_last, f->j.seq_last);
            gw_drain_dead = 1;               /* A3: the drain ends */
            return;
        }
        if (!gw_open_mode() && fallbacks != gw_fb0) {
            gw_refuse(GW_R_FALLBACK, (double)(fallbacks - gw_fb0), 0.0, f->j.iseq_last, f->j.seq_last);
            gw_drain_dead = 1;               /* A3: the drain ends */
            return;
        }
        if (gw_jdigest(&f->j) != f->dig) {
            gw_refuse(GW_R_FENCE, 3.0, 1.0, f->j.iseq_last, f->j.seq_last);
            gw_drain_dead = 1;               /* A3: the drain ends */
            return;
        }
        if (gw_mdigest(&f->j) != f->mdig) {   /* the identity words unchanged since the copy */
            gw_refuse(GW_R_FENCE, 3.0, 2.0, f->j.iseq_last, f->j.seq_last);
            gw_drain_dead = 1;               /* A3: the drain ends */
            return;
        }
        if (f->pub == 0u || atomic_load_explicit(&out->prod, memory_order_relaxed) < f->pub) {   /* the copy-time publication fence: the job's closing chunk is published (this thread is the ring's only producer) */
            gw_refuse(GW_R_FENCE, 4.0, (double)f->pub, f->j.iseq_last, f->j.seq_last);
            gw_drain_dead = 1;               /* A3: the drain ends */
            return;
        }
        if (gw_rdigest(f->rowR, f->j.n) != f->rdig) {            /* the private bound unchanged since the copy */
            gw_refuse(GW_R_FENCE, 3.0, 3.0, f->j.iseq_last, f->j.seq_last);
            gw_drain_dead = 1;               /* A3: the drain ends */
            return;
        }
        gw_iseq = f->j.iseq_first;
        rc = gw_open_mode() && !f->j.own ? gw_post_whole(f) : tp3_prod_post_job(&f->j, f->rowR, f->pub, f->ev);
        if (rc != 0) {
            gw_refuse(GW_R_POST, (double)rc, 0.0, f->j.iseq_last, f->j.seq_last);
            gw_drain_dead = 1;               /* A3: the drain ends */
            return;
        }
        gw_fhead++;                     /* the producer holds its own validated copy: the slot may be reused */
        gw_npost++;
        gw_posted = 1;
        gw_reported = 0;                /* a later short job is said once again */
    }
    if (gw_reason) {
        return;                         /* the hook is closed: no terminal-fence check (it would refuse again), only the drain above ran */
    }
    e = end_iseq_load();                /* RT's fence first (acquire), then the intake words (end_of_path's order) */
    cons = atomic_load_explicit(&shm->intake.cons, memory_order_relaxed);
    prod = atomic_load_explicit(&shm->intake.prod, memory_order_acquire);
    if (e == 0u || nout > 0 || pend.active || cons != prod || prod != e) {
        return;
    }
    if (gw_nclosed == gw_epoch_first || tp3g_secwire_ready(&gw_wire) != NULL || gw_wire.acc.n != 0 || gw_last.iseq_last == UINT64_MAX || e != gw_last.iseq_last + 1u) {
        if (gw_nclosed != gw_epoch_first || gw_wire.acc.n != 0) {   /* "no section closed yet" is counted in the current epoch (the startup rule at every fresh start;
                                                                     * gw_epoch_first is 0 in the startup epoch, so the first program is unchanged) */
            gw_refuse(GW_R_TERM, (double)e, gw_last.iseq_last == UINT64_MAX ? -1.0 : (double)(gw_last.iseq_last + 1u), gw_last.iseq_last, gw_last.seq_last);
        }
        return;
    }
    if (e != gw_term_e) {               /* the fence met exactly: counted once per distinct end_iseq (a program end, or a lawful drained pause that closed exactly) */
        gw_term_e = e;
        gw_nterm++;
    }
}

/* the logger thread only: the name of a refusal's code */
static const char *gw_code_text(int reason, int code)
{
    switch (reason) {
    case GW_R_WIRE:
        return tp3g_sw_why(code);
    case GW_R_HANDOFF:
        return tp3g_ho_why(code);
    case GW_R_POST:
        if (code >= TP3P_JR_CE_BASE) {
            return tp3g_ce_why(code - TP3P_JR_CE_BASE);
        }
        return code == TP3P_JR_ARG ? "no job" : code == TP3P_JR_SID ? "not a posted job's identity" : code == -1 ? "no producer thread, or its slot is taken" : "?";
    default:
        return "";
    }
}

/* P2 chunk 2b ( = A): a blend may take its reach from the WHOLE unpublished straight run behind the corner.
 * TP3_REACH [fitted] mm: R, the largest reach any blend may take, and the reserve content_cuts keeps unpublished behind the run's end; with a cap
 *     the reach is the same for every split of one line (a reach is unknown before the corner arrives and unbounded at small turns, so "never truncated
 *     below the corner's reach" holds only if the reserve is also the largest reach). Settable: -DTP3_REACH=... in the harness; the value of record is set by the project.
 * TP3_ROOM_MIN [reasoned] mm: the room the marks need whatever the split: 32 marks at the floor need 32 x 2 x TP3_MERGE_DMIN = 6.4e-6 mm, rounded up to 1e-5; also the guard g: a move end
 *     within TP3_ROOM_MIN below the cut is packed like a swallowed one, so room is measured from an end that is at least that far from the cut and "the marks do not fit" cannot fire because an end lies next to the cut.
 *     The cut rule and the carry-over keep L - pub_u >= TP3_REACH + TP3_ROOM_MIN, so the hold is exactly TP3_REACH on every run longer than that.
 * TP3_MERGE_DMIN [reasoned] mm: the smallest spacing of reported marks: the strict test s0 < mid_s < s1 needs d above the rounding of s (at |s| 5930 mm an ulp is 9.1e-13, the snap 1.1e-11; at 1e6 mm 1.2e-10 and 1.8e-9). */
#ifndef TP3_REACH
#define TP3_REACH 5.0
#endif
#define TP3_ROOM_MIN 1e-5
#define TP3_MERGE_DMIN 1e-7

/* counters the host harness prints (WANTED: re-joins 0 on the test set); the largest early report of a move end, and the ends reported more than h early (expected 0) */
static long p2c_rejoin, p2c_carry, p2c_forced, p2c_early_over, p2c_packed_ends; static const char *const shape_name[TP3_SHAPES] = { "h5", "h7", "q5f", "q7f" }; static void shape_report(void) { if (blend_shape == TP3_SHAPE_H7) fprintf(stderr, "tp3planner: blends between two lines: h7 %ld, others with h5 %ld\n", h7_n, h7_back); else fprintf(stderr, "tp3planner: blends between two lines: %s, length 2.5: %ld, 2.25: %ld, 2: %ld, others with h5 %ld\n", shape_name[blend_shape], kap_n[1], kap_n[0], h7_n, h7_back); }
static double p2c_early_max;

/* the sets of the parts of the held line that lie between a and b; where more than one does, the smaller values */
static void part_set(double a, double b, tpn_lim *l, tpn_lim *l2)
{
    const tp3_kparts *p = &pend.kp;
    int k = 0;
    while (k < p->np - 1 && p->u[k + 1] <= a) {
        k++;
    }
    *l = p->lim[k];
    *l2 = p->lim2[k];
    for (k++; k < p->np && p->u[k] < b; k++) {
        min_lim(l, &p->lim[k]);
        min_lim(l2, &p->lim2[k]);
    }
}

/* the way from pub_u to u_to of a line cut into parts: a piece for every part's stretch of it, with that part's set. The cuts between are plain ones (seg_end 0, stop_end 0), as content_cuts makes them. A cut closer than TP3_ROOM_MIN
 * to an end of the way is not made: the piece there takes the smaller set of both */
static void emit_parts(double u_to, int seg_end, int stop_end)
{
    tpn_lim l, l2;
    int k;
    for (k = 1; k < pend.kp.np; k++) {
        const double u = pend.kp.u[k];
        if (u > pend.pub_u + TP3_ROOM_MIN && u < u_to - TP3_ROOM_MIN) {
            part_set(pend.pub_u, u, &l, &l2);
            emit_piece(u, 0, 0, &l, &l2);
        }
    }
    part_set(pend.pub_u, u_to, &l, &l2);
    emit_piece(u_to, seg_end, stop_end, &l, &l2);
}

/* NO CHUNK OF A LINE OR AN ARC IS LONGER THAN TP3_S_PIECE (tp3_frame.h), however long the move. The rest of the held move that is longer goes out in halves of that as the outbox takes them; what stays is held as before and is
 * long enough for a blend at its end. A move that ends in a stop goes out to its end. 1 = not done yet: no further record is taken before */
static int long_cuts(tp3_ring *out)
{
    while (pend.active && !rnx.on && (pend.stop || pend.bm.geom.L - pend.pub_u > TP3_S_PIECE)) {
        if (pend.bm.geom.L - pend.pub_u > TP3_S_PIECE) {
            emit_interior(pend.pub_u + 0.5 * TP3_S_PIECE, 0, 0);
        } else {
            emit_interior(pend.bm.geom.L, 1, 1);
            pend.active = 0;
        }
        if (flush_outbox(out) != 0) {
            return 1;
        }
    }
    return 0;
}
static void close_held(void)            /* the held move ends in a stop: it goes out now, a long one with long_cuts */
{
    if (pend.bm.geom.L - pend.pub_u > TP3_S_PIECE) {
        pend.stop = 1;
        return;
    }
    emit_interior(pend.bm.geom.L, 1, 1);
    pend.active = 0;
}

/* how much of the held run the rounding at its end may take: TP3_REACH, or the distance of G64.1 where that is more */
static double run_reach(void)
{
    return pend.bm.reach < HUGE_VAL ? fmax(TP3_REACH, pend.bm.reach) : TP3_REACH;
}

/* a run that has grown holds moves ahead of its last: publish from pub_u in pieces of L_max (pub_lmax) while the run leaves run_reach + TP3_ROOM_MIN unpublished
 * behind its end, whatever the split (2b); an ARC run keeps the rule of 05c4448ece (the cut never inside the last move, no reserve). The loop leaves room
 * in the outbox for the next junction's chunks */
static void content_cuts(void)
{
    while (pend.active && !pend.stop && pend.nmid > 0 && nout < OUTBOX_CUTS - 3) {
        if (pend.bm.geom.type == TPN_LINE && pend.r.kind == TP3_IN_LINE) {
            if (!(pend.bm.geom.L - (pend.pub_u + pub_lmax) >= run_reach() + TP3_ROOM_MIN)) {
                break;
            }
        } else if (!(pend.mid_u[pend.nmid - 1] - pend.pub_u >= pub_lmax)) {
            break;
        }
        emit_interior(pend.pub_u + pub_lmax, 0, 0);
    }
}

/* 2b (c): a straight run at its 32 marks and a collinear move arriving: publish the prefix up to the last move end that leaves run_reach + TP3_ROOM_MIN unpublished, drop the
 * marks it reported (iseq0 moves up by their number: the move at pub_u is the same), and let the new move GROW the same run: its geometry, h_in and back stay as they are.
 * 0 = no such end (the run's moves are all within the reserve): today's closure follows (forced, counted) */
static int carry_over(void)
{
    double lim = pend.bm.geom.L - run_reach() - TP3_ROOM_MIN;
    int k, kf = -1, nrem;
    /* the marks content_cuts already published (<= pub_u) still sit in the array: drop them first, nothing is emitted for that; if slots are free the run simply grows */
    for (nrem = 0; nrem < pend.nmid && pend.mid_u[nrem] <= pend.pub_u; nrem++) {
    }
    if (nrem > 0) {
        memmove(pend.mid_u, pend.mid_u + nrem, (size_t)(pend.nmid - nrem) * sizeof(pend.mid_u[0]));
        memmove(pend.mid_pt, pend.mid_pt + nrem, (size_t)(pend.nmid - nrem) * sizeof(pend.mid_pt[0]));
        pend.nmid -= nrem;
        pend.iseq0 += (uint64_t)nrem;
        if (pend.nmid < TP3_PIECE_MIDS) {
            p2c_carry++;
            return 1;
        }
    }
    for (k = pend.nmid - 1; k >= 0; k--) {
        if (pend.mid_u[k] <= lim && pend.mid_u[k] > pend.pub_u) {
            kf = k;
            break;
        }
    }
    if (kf < 0 && nout < OUTBOX_CUTS - 3) {
        /* all its moves lie within the reserve (lines much shorter than run_reach): the older half goes out, the newer half stays for the rounding or the curve at its end. Closing it here would
         * leave a corner that comes next no room at all */
        int first = 0;
        while (first < pend.nmid && pend.mid_u[first] <= pend.pub_u) {
            first++;
        }
        if (pend.nmid - first >= 2) {
            kf = first + (pend.nmid - first) / 2 - 1;
        }
    }
    if (kf < 0 || nout >= OUTBOX_CUTS - 3) {
        p2c_forced++;
        return 0;
    }
    emit_interior(pend.mid_u[kf], 1, 0);
    for (nrem = 0; nrem < pend.nmid && pend.mid_u[nrem] <= pend.pub_u; nrem++) {
    }
    memmove(pend.mid_u, pend.mid_u + nrem, (size_t)(pend.nmid - nrem) * sizeof(pend.mid_u[0]));
    memmove(pend.mid_pt, pend.mid_pt + nrem, (size_t)(pend.nmid - nrem) * sizeof(pend.mid_pt[0]));
    pend.nmid -= nrem;
    pend.iseq0 += (uint64_t)nrem;
    p2c_carry++;
    return 1;
}

/* TP3X2B3_PRECUT_BEGIN ( X-2b3, cut by ctl_planner_refuse.c)
 *  (pre-cut): a G64 run closes a section only at a stop, so a long run of blends would reach the section builder's caps (TP3_RING_SLOTS chunks: GW_R_RING;
 * TP3G_SEC_ROWS rows: SB_FULL) and be refused. Before the planner joins the held move to the arriving one, in -G, it asks precut_due: the section already open (the wire's
 * chunks and rows, plus the chunks still in the outbox) is within a margin of a cap, so the join becomes a planned stop at this corner (the section closes cleanly, the next
 * one opens at rest). Margin: one join step adds the held move's interior chunk and one blend (up to TP3_CHUNK_REGIONS = 8 regions): at most 2 chunks and 9 rows;
 * the stop's closing chunk adds 1 chunk and 1 row. So 8 chunks and 9 x 8 = 72 rows leave room for the steps already in the outbox ( oracle: m = 8 keeps adaptive
 * at 79 sections, max 511 chunks, max 1,546 rows). 1 = cut here */
#define TP3_PRECUT_CHUNK_MARGIN 8       /* chunks below TP3_RING_SLOTS */
#define TP3_PRECUT_ROW_MARGIN 72        /* rows below TP3G_SEC_ROWS (9 x the chunk margin) */
static int precut_due(int chunks, int rows)
{
    return chunks >= (int)TP3_RING_SLOTS - TP3_PRECUT_CHUNK_MARGIN || rows >= (int)TP3G_SEC_ROWS - TP3_PRECUT_ROW_MARGIN;
}
/* TP3X2B3_PRECUT_END */

/* rule P (ring mode only). The producer drives an open job as far as a complete stop still fits before the end of the rows it knows (tp3_prod.c open_drive: to a row at the way D from its floor it needs
 * 8.5 v T + 4 a T^2 + J T^3 / 6 behind that row, v and a = the most that a stop inside D allows). Room comes back only when it gets on: rows are released behind the machine, a chunk leaves the ring when its cells
 * are out, and they go out as far as the published steps need them. So the row that has to be reached to make room is known here, and the way behind it too. When that way is too short the producer would wait for
 * more path and this planner for room, for ever: the section ends at this corner with a planned stop, as it does at a full table. Asked while the closing rows still fit. */
#define GW_SHORT_ROWS (GW_ROWCAP - 2 * TP3_PRECUT_ROW_MARGIN)
#define GW_SHORT_CHUNKS ((int)TP3_RING_SLOTS - 2 * TP3_PRECUT_CHUNK_MARGIN)
#define GW_SHORT_LATE 32                /* the newest rows are not certified, handed on or complete to the chunk yet (13 at most); the floor follows the machine by about 8 rows */
static int gw_ring_short(double scale)
{
    static uint64_t ep = UINT64_MAX, first;
    static int seen;
    static double V, A, J;              /* the largest of the open section so far, V = the feed at the largest override */
    const tp3g_secacc *a = &gw_wire.acc;
    const double T = CHK_P2_T;
    const int n = a->started && !a->closed ? a->n : 0, tail = gw_open.on ? tp3_prod_tail(NULL) : 0;
    const int waiting = (int)(atomic_load_explicit(&segc->chunks.prod, memory_order_relaxed) - atomic_load_explicit(&segc->chunks.cons, memory_order_acquire)) + nout;
    int q = -1, mine;
    double end, D, v, acc, need;
    if (ep != gw_wire.epoch || first != a->seq_first || seen > n) {
        ep = gw_wire.epoch;
        first = a->seq_first;
        seen = 0;
        V = A = J = 0.0;
    }
    for (seen = seen > tail ? seen : tail; seen < n; seen++) {
        const unsigned k = GW_RM(seen);
        V = fmax(V, fmin(a->V[k], a->F[k] * fmax(1.0, scale)));
        A = fmax(A, a->A[k]);
        J = fmax(J, a->J[k]);
    }
    if (n - tail <= 2 * GW_SHORT_LATE) {
        return 0;
    }
    mine = (int)(gw_rowq[GW_RM(n - 1)] - a->seq_first) + 1 + nout;
    if (n - tail >= GW_SHORT_ROWS) {
        q = n - GW_SHORT_ROWS + GW_SHORT_LATE;
    }
    if (waiting >= GW_SHORT_CHUNKS && mine >= GW_SHORT_CHUNKS) {    /* all of this section: the chunks of the job before drain by themselves */
        const uint64_t want = a->seq_first + (uint64_t)(mine - (waiting < mine ? waiting : mine)) + 8u * TP3_PRECUT_CHUNK_MARGIN;
        int lo = tail, hi = n - 1;
        while (lo < hi) {               /* the first row 64 chunks behind the oldest waiting one */
            const int mid = lo + (hi - lo) / 2;
            if (gw_rowq[GW_RM(mid)] < want) {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        q = lo > q ? lo : q;
    }
    if (q < 0) {
        return 0;
    }
    end = a->s1[GW_RM(n - 1 - GW_SHORT_LATE)];
    D = a->s1[GW_RM(q)] - a->s0[GW_RM(tail)];
    v = fmin(V, fmin(sqrt(2.0 * A * D), cbrt(4.5 * D * D * J)));
    acc = fmin(A, cbrt(6.0 * D * J * J));
    need = 8.5 * v * T + 4.0 * acc * T * T + J * T * T * T / 6.0 + 4.0 * chk_win_w(end);
    if (end - a->s1[GW_RM(q)] >= need) {
        return 0;
    }
    loop_line("tp3planner: F067_SHORT planned stop: rows %d tail %d chunks waiting %d row to reach %d way to it %.9f mm behind it %.9f mm need %.9f mm\n", n, tail, waiting, q, D, end - a->s1[GW_RM(q)], need);
    return 1;
}

/* the open section's chunks and rows as the wire holds them, plus the chunks the outbox still holds (built, not yet published): what the next chunks add to */
static int gw_precut(double scale, double to)       /* to: how long the path since the last stop would be with the held and the arriving move */
{
    int chunks = 0, rows = 0, i;
    if (!gw_on || gw_reason) {
        return 0;
    }
    if (!gw_open_mode() && to > TP3_S_WRAP - 1.0) {     /* only a section that is handed over closed: it has one zero point (tp3_frame.h), so the corner before becomes a stop */
        loop_line("tp3planner: planned stop: without it the path since the last stop would be %.3f mm long (limit %.0f mm with TP3_OPEN off)\n", to, TP3_S_WRAP);
        return 1;
    }
    if (gw_open_mode()) {               /* no planned stop at the row ring, and none at a number of rows: the checker's table grows with the job */
        return gw_ring_short(scale);
    }
    if (gw_wire.acc.started && !gw_wire.acc.closed) {
        chunks = (int)(gw_wire.acc.seq_last - gw_wire.acc.seq_first + 1u);
        rows = gw_wire.acc.n;
    }
    for (i = 0; i < nout; i++) {
        chunks++;
        rows += outbox[i].nreg;
    }
    return precut_due(gw_open_mode() ? 0 : chunks, rows);
}

/* The junction of the held run and the arriving move. A LINE run: the hold is min(run_reach, L - pub_u - TP3_ROOM_MIN): the blend may take that much of the unpublished run, across
 * move ends. The ends in [cut - TP3_ROOM_MIN, L) (cut = L - h) are the m swallowed ones; they are reported as marks inside the LINE piece before the cut, at cut - (m - j + 1) d, j = 1..m,
 * d = 0.5 min(tail length, room / m), room = cut - the last end below cut - TP3_ROOM_MIN (or pub_u); the piece ends with seg_end 1 (the tail), the blend keeps the successor's number
 * and seg_end 0 (the caller does it). For m = 1 this is the rule of 1b. If d < TP3_MERGE_DMIN the marks do not fit: the hold is cut to exclude the earliest swallowed end and the join
 * runs again (counted, at most one round per end). *nsw = m, *d_out = d (m = 0: nothing swallowed). An ARC run, or no unpublished room: the hold the caller computed (05c4448ece) */
static int join_whole(tp3_bctx const *cx, tpn_axlim const *ax, double hold_tail, tp3_bmove const *sg, double *h, tpn_blend *bl,
        int *bdeg, tp3_bparts *parts, int *nsw, double *d_out)
{
    int n = pend.nmid, it;
    double L = pend.bm.geom.L, hold;
    *nsw = 0;
    *d_out = 0.0;
    if (!(pend.bm.geom.type == TPN_LINE && pend.r.kind == TP3_IN_LINE)) {
        return tp3_join(cx, ax, &pend.bm, hold_tail, sg, h, bl, bdeg, parts, s - pend.pub_u);
    }
    hold = fmin(run_reach(), L - pend.pub_u - TP3_ROOM_MIN);
    for (it = 0; hold > 0.0 && it <= TP3_PIECE_MIDS + 1; it++) {
        double cut, lastreal = pend.pub_u, room, tl, d;
        int i0 = n, m;
        if (!tp3_join(cx, ax, &pend.bm, hold, sg, h, bl, bdeg, parts, s - pend.pub_u)) {
            return 0;
        }
        cut = L - *h;
        while (i0 > 0 && pend.mid_u[i0 - 1] > pend.pub_u && pend.mid_u[i0 - 1] >= cut - TP3_ROOM_MIN) {
            i0--;
        }
        m = n - i0;
        if (m == 0) {
            return 1;
        }
        if (i0 > 0 && pend.mid_u[i0 - 1] > lastreal) {
            lastreal = pend.mid_u[i0 - 1];
        }
        room = cut - lastreal;
        tl = L - pend.mid_u[n - 1];
        d = 0.5 * fmin(tl, room / (double)m);
        if (d >= TP3_MERGE_DMIN) {
            *nsw = m;
            *d_out = d;
            return 1;
        }
        p2c_rejoin++;
        hold = L - pend.mid_u[i0] - 2.0 * TP3_ROOM_MIN;
    }
    return tp3_join(cx, ax, &pend.bm, hold_tail, sg, h, bl, bdeg, parts, s - pend.pub_u);
}

#define THREAD_EARLY 8.0        /* cycles: realtime begins to slow down that much before it has to (TP3_LOOK_MARGIN, tp3_governor.c) */

/* the most a corner of a thread may have, at most `most`, when the tool has to come down to V on the straight of length L behind it: at the end of it, for as long as a stop from V, it has V already (arrive) */
static double thread_fit(double V, double L, const tpn_lim *l, double T, double most)
{
    const double room = L - V * T - 0.5 * V * tpnRampTime(V, l->A, l->J);
    double lo = V, hi = most;
    int k;
    for (k = 0; k <= 40 && most > V; k++) {
        const double v = k ? 0.5 * (lo + hi) : most;
        if (tpnRampDist(v, V, l->A, l->J) + THREAD_EARLY * v * T > room) {
            hi = v;
        } else if (k) {
            lo = v;
        } else {
            return most;
        }
    }
    return fmin(lo, most);
}

/* join_whole for a corner inside a thread. The spindle does not wait, so the tool must not have to stop between two corners because the second one is slower than the first and too near. First this corner and those behind it (thr) are laid out: size and highest speed of
 * each. Then their speeds are taken from behind: a corner is at most as fast as the straight behind it lets the tool come down to the next one (thread_fit), and slow enough for a stop from every place of it (tp3_thread_stops). BOUND: two joins for each of the TP3_MAX_REGIONS / 2 moves */
static int thread_join(const tp3_bctx *cx, const tpn_axlim *ax, double hold, tp3_bmove *bm, double *h, tpn_blend *bl, int *bdeg, tp3_bparts *parts, int *nsw, double *d_out)
{
    enum { THR_M = TP3_MAX_REGIONS / 2 + 1, THR_S = 2 * THR_M + 1 };
    static struct { double h, free; tp3_bparts p; } q[THR_M];              /* corner i, between the moves i - 1 and i: half length, the straight in front of it, its regions */
    static tp3_stretch whole[THR_M][2], st[THR_S];
    tpn_blend b;
    double V, A = TPN_BIG, J = TPN_BIG, way = 0.0;
    int i, j, deg, k = THR_S, n = thr.n;
    if (n == 0 || pend.bm.sync != TC_SYNC_POSITION || bm->sync != TC_SYNC_POSITION) {
        return join_whole(cx, ax, hold, bm, h, bl, bdeg, parts, nsw, d_out);
    }
    for (i = n - 1; i >= 0; i--) {              /* the whole way behind corner i: its move, and all the next ones */
        const tp3_bmove *m = &thr.m[i];
        whole[i][0] = (tp3_stretch){ m->geom.L, TPN_BIG, m->lim.A, m->lim.J };
        whole[i][1] = (tp3_stretch){ way, TPN_BIG, A, J };
        way += m->geom.L;
        A = fmin(A, m->lim.A);
        J = fmin(J, m->lim.J);
    }
    bm->beh = whole[0];
    bm->nbeh = 2;
    pend.bm.vcorner = 0.0;
    if (!join_whole(cx, ax, hold, bm, h, bl, bdeg, parts, nsw, d_out)) {
        return 0;
    }
    if (n == 1) {
        return 1;
    }
    thr.m[0].h_in = *h;
    for (i = 1; i < n; i++) {
        tp3_bmove *a = &thr.m[i - 1], *c = &thr.m[i];
        a->vcorner = 0.0;
        c->beh = whole[i];
        c->nbeh = 2;
        if (!tp3_join(cx, ax, a, fmin(TP3_REACH, a->geom.L), c, &q[i].h, &b, &deg, &q[i].p, s)) {
            q[i].h = 0.0;                       /* a stop: what is behind it does not count */
            q[i].p.n = 0;
            n = i + 1;
        }
        q[i].free = a->geom.L - a->h_in - q[i].h;
        c->h_in = q[i].h;
    }
    st[--k] = whole[n - 1][0];
    V = TPN_BIG;
    for (i = n - 1; i >= 1; i--) {
        tp3_bmove *a = &thr.m[i - 1], *c = &thr.m[i];
        double v = q[i].p.n ? q[i].p.lim[0].V : 0.0;
        if (v > 0.0) {
            const double most = i < n - 1 ? thread_fit(V, q[i + 1].free, &c->lim, cx->T, v) : v;
            c->beh = &st[k];
            c->nbeh = THR_S - k;
            if (most < v || !tp3_thread_stops(&q[i].p, q[i].h, v, cx->T, c)) {
                a->vcorner = most;
                v = most > 0.0 && tp3_join(cx, ax, a, fmin(TP3_REACH, a->geom.L), c, &q[i].h, &b, &deg, &q[i].p, s) ? q[i].p.lim[0].V : 0.0;
            }
        }
        if (v > 0.0) {
            A = J = TPN_BIG;
            for (j = 0; j < q[i].p.n; j++) {
                A = fmin(A, q[i].p.lim[j].A);
                J = fmin(J, q[i].p.lim[j].J);
            }
            st[k].way -= q[i].h;
            st[--k] = (tp3_stretch){ 2.0 * q[i].h, v, A, J };
        } else {                                /* a stop at this corner */
            q[i].h = 0.0;
            q[i].free = a->geom.L - a->h_in;
            k = THR_S;
        }
        st[--k] = (tp3_stretch){ a->geom.L - q[i].h, TPN_BIG, a->lim.A, a->lim.J };
        V = v;
    }
    bm->beh = &st[k];
    bm->nbeh = THR_S - k;
    V = thread_fit(V, q[1].free, &thr.m[0].lim, cx->T, parts->lim[0].V);
    if (V >= parts->lim[0].V && tp3_thread_stops(parts, *h, V, cx->T, bm)) {
        return 1;
    }
    pend.bm.vcorner = V;
    i = V > 0.0 && join_whole(cx, ax, hold, bm, h, bl, bdeg, parts, nsw, d_out);
    pend.bm.vcorner = 0.0;
    return i;
}

/* two sets are alike when each of V, A, J of the smaller is within TP3_BLEND_MERGE of the larger (as mergeParts, tp3_blend.c); lo: the smaller values, hi: the larger */
static void max_lim(tpn_lim *a, const tpn_lim *b)
{
    a->V = fmax(a->V, b->V);
    a->A = fmax(a->A, b->A);
    a->J = fmax(a->J, b->J);
}

static int alike(const tpn_lim *lo, const tpn_lim *hi)
{
    return lo->V >= TP3_BLEND_MERGE * hi->V && lo->A >= TP3_BLEND_MERGE * hi->A && lo->J >= TP3_BLEND_MERGE * hi->J;
}

typedef struct {
    double u0, u1;
    tpn_lim lim, lim2;
    int done;                   /* its halves are alike, or it is too short to cut */
} tp3_leaf;

/* the two sets of the part u0 .. u1 of the line g: lowered from the axes' set as move_limits does it for the whole line. 0, or -1: no answer, or no set to run with */
static int part_limits(const tp3_intake *r, const tpn_geom *g, double u0, double u1, tp3_leaf *p)
{
    const double fs = r->max_feed_scale > 1.0 ? r->max_feed_scale : 1.0;
    tpn_jb jb;
    if (tp3_kins_bounds_part(g, u0, u1, kins_axes.V, &jb) != 0) {
        return -1;
    }
    p->u0 = u0;
    p->u1 = u1;
    p->done = 0;
    p->lim = p->lim2 = kins_axes;
    tp3_kins_lower(&jb, r->vel, &p->lim);
    tp3_kins_lower(&jb, fs > 1.0 ? tp3_ovr_mul(r->vel, fs) : r->vel, &p->lim2);
    if (!(p->lim2.V >= p->lim.V && p->lim2.A <= p->lim.A && p->lim2.J <= p->lim.J)) {
        p->lim2 = p->lim;
    }
    return lim_ok(&p->lim);
}

/* : a long line on a machine with joint limits, cut into parts with sets of their own; lim, lim2: the sets of the whole line (move_limits), not synchronized, at a feed. The line is cut into halves, those into halves and so on,
 * level by level, as long as the two halves are not alike, a half stays longer than TP3_ROOM_MIN and there are fewer than TP3_KPARTS parts; then neighbours that are alike become one part with the smaller values. One part (np = 1): the whole line keeps
 * its sets. So it does where the joints lower nothing on it (no part of it can then be lower: not asked), and where a part has no answer */
static void line_parts(const tp3_intake *r, const tpn_geom *g, const tpn_lim *lim, const tpn_lim *lim2, tp3_kparts *kp)
{
    tp3_leaf leaf[TP3_KPARTS], a, b;
    tpn_lim hi, hi2;
    int i, n = 1, cut = 1;
    kp->np = 1;
    if (lim->V == kins_axes.V && lim->A == kins_axes.A && lim->J == kins_axes.J && lim2->V == kins_axes.V && lim2->A == kins_axes.A && lim2->J == kins_axes.J) {
        return;
    }
    leaf[0] = (tp3_leaf){ 0.0, g->L, *lim, *lim2, 0 };
    while (cut) {                               /* one level of halves a pass, each pass at least one part more: TP3_KPARTS passes at the most */
        cut = 0;
        for (i = 0; i < n && n < TP3_KPARTS; i++) {
            const double u0 = leaf[i].u0, u1 = leaf[i].u1, um = 0.5 * (u0 + u1);
            tpn_lim lo, lo2;
            if (leaf[i].done) {
                continue;
            }
            if (!(um - u0 > TP3_ROOM_MIN && u1 - um > TP3_ROOM_MIN)) {
                leaf[i].done = 1;
                continue;
            }
            if (part_limits(r, g, u0, um, &a) != 0 || part_limits(r, g, um, u1, &b) != 0) {
                return;
            }
            lo = hi = a.lim;
            lo2 = hi2 = a.lim2;
            min_lim(&lo, &b.lim);
            max_lim(&hi, &b.lim);
            min_lim(&lo2, &b.lim2);
            max_lim(&hi2, &b.lim2);
            if (alike(&lo, &hi) && alike(&lo2, &hi2)) {
                leaf[i].lim = lo;               /* the halves were looked at more closely than the whole */
                leaf[i].lim2 = lo2;
                leaf[i].done = 1;
                continue;
            }
            memmove(&leaf[i + 2], &leaf[i + 1], (size_t)(n - i - 1) * sizeof leaf[0]);
            leaf[i] = a;
            leaf[i + 1] = b;
            n++;
            i++;
            cut = 1;
        }
    }
    kp->np = 0;
    for (i = 0; i < n; i++) {
        if (kp->np > 0) {
            tpn_lim lo = kp->lim[kp->np - 1], lo2 = kp->lim2[kp->np - 1], up = hi, up2 = hi2;
            min_lim(&lo, &leaf[i].lim);
            min_lim(&lo2, &leaf[i].lim2);
            max_lim(&up, &leaf[i].lim);
            max_lim(&up2, &leaf[i].lim2);
            if (alike(&lo, &up) && alike(&lo2, &up2)) {
                kp->lim[kp->np - 1] = lo;
                kp->lim2[kp->np - 1] = lo2;
                hi = up;
                hi2 = up2;
                kp->u[kp->np] = leaf[i].u1;
                continue;
            }
        }
        kp->u[kp->np] = leaf[i].u0;
        kp->lim[kp->np] = hi = leaf[i].lim;
        kp->lim2[kp->np] = hi2 = leaf[i].lim2;
        kp->u[++kp->np] = leaf[i].u1;
    }
    if (kp->np > 1) {
        tp3_kins_cut(kp->np);
    }
}

#define TP3_RUN_LEAST 5         /* a run has at least so many lines: for fewer the single roundings are as fast */
#define TP3_RUN_STAGED 5        /* pieces of a run in the outbox at most: behind them there is room for the rest of the held line */

/* the highest speed a line may be wanted for */
static double run_want(const tp3_bmove *m, const tp3_intake *r)
{
    return fmin(tp3_ovr_mul(m->vreq, fmax(1.0, r->max_feed_scale)), m->lim.V);
}

/* how fast it may go, as the curve wants to know it */
static tp3_rfeed run_feeds(const tp3_bmove *m, const tp3_intake *r)
{
    const int all = m->prog == m->vreq;
    const double more = fmax(1.0, r->max_feed_scale);
    const tp3_rfeed f = { fmin(m->vreq, m->lim.V), run_want(m, r), all ? HUGE_VAL : m->prog, all || !(m->prog < HUGE_VAL) ? HUGE_VAL : tp3_ovr_mul(m->prog, more), m->grp, all };
    return f;
}

static void run_weights(const tp3_bmove *m, tpn_vec *w)
{
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        const double t = i >= 3 && i < 6 ? m->ang_tolerance : m->tolerance;
        w->v[i] = 1.0 / (t > 0.0 ? t : 1e-9);           /* without an E: the numerical allowance */
    }
}

/* the jerk that the axes allow along a line */
static double line_jerk(const tp3_intake *r, const tpn_geom *g)
{
    tpn_axlim ax;
    double j = TPN_BIG;
    int i;
    axis_limits(r, &ax);
    for (i = 0; i < TPN_NAX; i++) {
        if (g->g.v[i] != 0.0) {
            j = fmin(j, ax.jerk[i] / fabs(g->g.v[i]));
        }
    }
    return j;
}

/* Is the jerk along the way on one of two lines less than a TP3_SPOT-th of its neighbour's? Every axis has at most the way itself to go (a turning axis a degree for each millimetre of it), so this takes a machine with an axis whose jerk limit is thousands of times lower than another one's.
 * In one motion the numbers of both would be too far apart to prove the stops in it: the allowance of the checker for rounding grows with their ratio (tp3chk_eval.h, chk_p2_eps; it ends at a ratio of about 35000, and a corner has
 * another 0.267 of the smaller one). Such a line gets a stop in front and one behind it */
#ifndef TP3_SPOT
#define TP3_SPOT 2500.0
#endif
static int on_the_spot(const tp3_intake *ra, const tpn_geom *a, const tp3_intake *rb, const tpn_geom *b)
{
    if (a->type != TPN_LINE || b->type != TPN_LINE || ra->sync || rb->sync) {
        return 0;
    }
    const double ja = line_jerk(ra, a), jb = line_jerk(rb, b);
    return fmin(ja, jb) * TP3_SPOT < fmax(ja, jb);
}

/* can line b follow line a in one curve? Feed lines with the same tolerance and configuration, no stop between them (tp3_must_stop knows G61, spindle, rapid and the way back), and nothing smaller than the least room of a rounding; the turning axes only with a tolerance of theirs */
static int run_fits(const tp3_bmove *a, const tp3_intake *ra, const tp3_bmove *b, const tp3_intake *rb)
{
    int i;
    if (ra->kind != TP3_IN_LINE || rb->kind != TP3_IN_LINE || ra->canon_type == EMC_MOTION_TYPE_TRAVERSE || rb->canon_type == EMC_MOTION_TYPE_TRAVERSE || ra->sync || rb->sync
            || ra->x4_er != rb->x4_er || ra->cfg_id != rb->cfg_id || !(fmin(b->tolerance, fmin(a->geom.L, b->geom.L)) >= TP3_ROOM_MIN) || a->tolerance != b->tolerance || a->reach < HUGE_VAL || b->reach < HUGE_VAL
            || a->ang_tolerance != b->ang_tolerance || (b->ang_tolerance > 0.0 && b->ang_tolerance < TP3_ROOM_MIN) || !(prog_feed(ra) > 0.0) || !(prog_feed(rb) > 0.0) || tp3_must_stop(a, b)) {
        return 0;
    }
    for (i = 3; i < 6 && !(b->ang_tolerance > 0.0); i++) {
        if (fabs(a->geom.g.v[i] - b->geom.g.v[i]) > 1e-12) {
            return 0;
        }
    }
    return !on_the_spot(ra, &a->geom, rb, &b->geom);
}

/* would the corner of a and b, rounded on its own (degree 5, la left of a), be cut short by its lines, not by the tolerance, and be slower than the feed that may be wanted? The shares are those of tpnLimitCaps */
static int run_worth(const tp3_bmove *a, double la, const tp3_bmove *b, const tpn_axlim *ax, double want)
{
    const double h = 0.5 * fmin(la, b->geom.L);
    double off = 0.0;
    tpn_vec w;
    int i, slow = 0;
    if (!(h > 0.0)) {
        return 0;
    }
    run_weights(b, &w);
    for (i = 0; i < TPN_NAX; i++) {
        const double d = fabs(b->geom.g.v[i] - a->geom.g.v[i]);
        off += w.v[i] * d * w.v[i] * d;
        slow |= want * want * 0.75 * d / h > 0.5 * ax->acc[i] || want * want * want * 1.5 * d / (h * h) > 0.25 * ax->jerk[i];
    }
    return slow && 0.1875 * h * sqrt(off) < 1.0;
}

/* where the open rest of the held line begins: behind its rounding or what is out, and behind the last move that ends inside it */
static double held_from(void)
{
    return pend.nmid > 0 && pend.mid_u[pend.nmid - 1] > pend.pub_u ? pend.mid_u[pend.nmid - 1] : pend.pub_u;
}

/* does a run end on this line? There is a stop behind it, or it is so long that nothing in front of its middle depends on what follows */
static int run_ends(const tp3_bmove *m, const tp3_intake *r)
{
    return is_stop_cond(r->term_cond) || m->geom.L > 2.0 * TP3_REACH;
}

/* what the run keeps of its line i */
static void run_note(unsigned i, const tp3_bmove *m, const tp3_intake *r)
{
    rnx.vreq[i] = m->vreq;
    rnx.prog[i] = m->prog;
    rnx.grp[i] = m->grp;
    rnx.pt[i] = r->planner_type;
}

/* the arriving line goes into the run */
static void run_line(const tp3_bmove *bm, const tp3_intake *r)
{
    const tp3_rfeed f = run_feeds(bm, r);
    run_note(rn.n % TP3_RUN_LINES, bm, r);
    (void)tp3_run_add(&rn, &bm->geom.p0, &bm->geom.g, bm->geom.L, &f);
    rnx.last = run_ends(bm, r) || rn.n - rn.lo >= TP3_RUN_LINES || rn.n >= 1u << 31;        /* or no room for another one, or the count of the lines would run full (24 days) */
    rnx.still = is_stop_cond(r->term_cond);
}

static void run_place(double at, double cap);

/* a run begins with the held line; what lies before it goes out as ever. 1 = it is open, the arriving line can go in */
/* the next piece of the run begins at the end of the piece before it, exactly: at, d1, d2 = position, direction and bend there, in the words the join test reads (chk_join_check: "blend ends"). The bend at the end of a short and strongly bent piece
 * carries a rounding rest that grows with its rate over its length; above the 1e-9 that test leaves, the next piece may not start from the calculated place. Below it nothing changes, to the last bit */
static void run_from(const double *at, const double *d1, const double *d2)
{
    int i, far = 0;
    for (i = 0; i < TPN_NAX; i++) {
        far |= !(fabs(d2[i] - rn.at.k.v[i]) <= 1e-9);
    }
    for (i = 0; far && i < TPN_NAX; i++) {
        rn.at.p.v[i] = at[i];
        rn.at.t.v[i] = d1[i];
        rn.at.k.v[i] = d2[i];
    }
}

static int run_open(const tp3_bmove *bm)
{
    const double L = pend.bm.geom.L, from = held_from();
    const int ended = nout > 0 ? outbox[nout - 1].piece.seg_end : p45_prev.seg_end;
    double u = from > 0.0 && from == pend.pub_u && !ended ? from : 0.5 * (from + L);    /* behind a stop, or where the chunk before reports the end of a move, first a straight piece: the curve begins inside its move (chk_run_piece) */
    /* so far before the end of the held line the curve begins at most: the widest average there is, and no more than the lines to come can fill. The average is as wide as TP3_RUN_SIDE lines at most,
     * and what it needs to know lies twice as far ahead: from 5 mm back, lines of 0.005 mm would fill the ring of the run before its first piece is out, and the run would have to end there */
    const double back = fmin(TP3_REACH, TP3_RUN_SIDE * bm->geom.L);
    double mid[TP3_PIECE_MIDS];
    int mpt[TP3_PIECE_MIDS], nm = 0, k;
    tpn_axlim ax;
    tpn_vec p, d1, d2, w;
    if (from > pend.pub_u) {
        /* the held line is a straight one of several moves, and content_cuts has left run_reach of it unpublished for the rounding at its end. The curve begins there, not in the last of its moves:
         * on lines of 0.005 mm that left 0.0025 mm before the first corner, and the tool all but stood there. The moves behind the start go into the run as its first lines */
        const double t = fmax(pend.pub_u, L - back);
        double lo = pend.pub_u, hi = L;
        for (k = 0; k < pend.nmid; k++) {
            if (pend.mid_u[k] > pend.pub_u && pend.mid_u[k] <= t) {
                lo = fmax(lo, pend.mid_u[k]);
            } else if (pend.mid_u[k] > t) {
                hi = fmin(hi, pend.mid_u[k]);
            }
        }
        if (t == pend.pub_u) {
            u = t > 0.0 && !ended ? t : 0.5 * (t + hi);
        } else {
            u = t - lo > 2.0 * TP3_ROOM_MIN && hi - t > 2.0 * TP3_ROOM_MIN ? t : 0.5 * (lo + hi);        /* inside a move */
        }
        for (k = 0; k < pend.nmid; k++) {
            if (pend.mid_u[k] > u) {
                mid[nm] = pend.mid_u[k];
                mpt[nm++] = pend.mid_pt[k];
            }
        }
    }
    u = fmax(u, L - back);
    if (!(L - u > 2.0 * TP3_ROOM_MIN)) {
        return 0;
    }
    rnx.np = 0;
    rnx.wa = rnx.wb = 0;
    rnx.closed = 0;
    run_place(pend.pub_u - u, v_end);           /* the speed at the end of what is out, 0 = a stop */
    emit_interior(u, 0, 0);
    tpnGeomEval(&pend.bm.geom, u, &p, &d1, &d2);
    axis_limits(&pend.r, &ax);
    run_weights(bm, &w);
    const tp3_rfeed f = run_feeds(&pend.bm, &pend.r);
    tp3_run_begin(&rn, &p, &pend.bm.geom.g, (nm > 0 ? mid[0] : L) - u, &f, &w, &ax, TP3_REACH);
    if (nout > 0 || p45_have) {                 /* directly behind a rounding or another run, without a straight piece between them */
        chk_jend e = p45_prev;
        if (nout > 0) {
            chk_join_end_of(&outbox[nout - 1], &e);
        }
        if (e.kind == TP3_PIECE_BLEND && !e.stop_end) {
            run_from(e.endp, e.endt, e.endk);
        }
    }
    rnx.iseq0 = pend.r.iseq - (uint64_t)nm;
    run_note(0, &pend.bm, &pend.r);
    for (k = 0; k < nm; k++) {          /* the moves of the straight line behind the start: the same line, feed and limits (they were joined for that), each with its own planner type */
        tpn_vec q, e1, e2;
        rnx.pt[k] = mpt[k];
        tpnGeomEval(&pend.bm.geom, mid[k], &q, &e1, &e2);
        run_note((unsigned)k + 1u, &pend.bm, &pend.r);
        (void)tp3_run_add(&rn, &q, &pend.bm.geom.g, (k + 1 < nm ? mid[k + 1] : L) - mid[k], &f);
    }
    rnx.on = 1;
    rnx.last = 0;
    return 1;
}

/* a place of the run for the limits of the pieces around it: its middle along the run, and the highest speed there */
static void run_place(double at, double cap)
{
    if (rnx.np == RUN_PLACES) {         /* the older half is behind every piece that waits */
        unsigned i;
        rnx.np -= RUN_PLACES / 2;
        memmove(rnx.at, rnx.at + RUN_PLACES / 2, (size_t)rnx.np * sizeof rnx.at[0]);
        memmove(rnx.cap, rnx.cap + RUN_PLACES / 2, (size_t)rnx.np * sizeof rnx.cap[0]);
        for (i = rnx.wa; i != rnx.wb; i++) {
            rnx.wait[i % TP3_RUN_WAIT].place -= RUN_PLACES / 2;
        }
    }
    rnx.at[rnx.np] = at;
    rnx.cap[rnx.np++] = cap;
}

/* behind a piece of the run: its end as the join test works it out */
static void run_settle(const tpn_blend *b)
{
    double at[TPN_NAX], d1[TPN_NAX], d2[TPN_NAX];
    chk_poly p;
    _Static_assert(sizeof p.c == sizeof b->c, "the same coefficients");
    memcpy(p.c, b->c, sizeof p.c);
    p.H = b->H;
    p.deg = TP3_BDEG_QUINTIC;
    chk_blend_eval(&p, b->H, at, d1, d2);
    run_from(at, d1, d2);
}

/* a new piece waits until so much of the run is known as decides about its limits */
static void run_take(const tp3_rpiece *o)
{
    run_wait *w = &rnx.wait[rnx.wb++ % TP3_RUN_WAIT];
    tpn_axlim ax;
    unsigned i;
    int k;
    w->o = *o;
    w->F[0] = w->F[1] = w->F[2] = w->ask = HUGE_VAL;
    w->pt = 0;
    for (i = o->first; i <= o->first + (unsigned)o->nend; i++) {
        double *f = &w->F[rnx.grp[i % TP3_RUN_LINES]];
        *f = fmin(*f, rnx.prog[i % TP3_RUN_LINES]);
        w->ask = fmin(w->ask, rnx.vreq[i % TP3_RUN_LINES]);
        w->pt |= rnx.pt[i % TP3_RUN_LINES] == 1;
    }
    {   /* the way per line, over 32 lines more on both sides */
        const unsigned lo = o->first > rn.lo + 32u ? o->first - 32u : rn.lo, hi = o->first + (unsigned)o->nend + 32u < rn.n ? o->first + (unsigned)o->nend + 32u : rn.n - 1u;
        w->step = hi > lo ? (rn.q[hi % TP3_RUN_LINES].s - rn.q[lo % TP3_RUN_LINES].s) / (hi - lo) : 0.0;
    }
    axis_limits(&pend.r, &ax);
    tp3_run_caps(&ax, &o->b, tp3_ovr_mul(w->ask, fmax(1.0, pend.r.max_feed_scale)), TP3_REACH, &w->six);
    w->place = rnx.np;
    for (k = 0; k < TPN_NSUB; k++) {
        run_place(o->s0 + (k + 0.5) / TPN_NSUB * o->b.H, w->six.cap[k]);
    }
}

/* s from the machine to the end of what it may drive on: all chunks that are out or staged, but the last PACE_KEPT */
static double pace_behind(void)
{
    double t;
    int i;
    if (nout >= PACE_KEPT) {
        for (t = pace.sent, i = 0; i < nout - PACE_KEPT; i++) {
            t += pace_time(&outbox[i]);
        }
    } else if (pace.b - pace.a > (unsigned)(PACE_KEPT - nout)) {
        t = pace.out[(pace.b - 1u - (unsigned)(PACE_KEPT - nout)) % PACE_OUT].sent;
    } else {
        return 0.0;
    }
    if (pace.a != pace.b) {     /* of the chunk the machine is in only the rest */
        t -= fmin(pace.gone, pace.out[pace.a % PACE_OUT].sent - pace.done);
    }
    return fmax(0.0, t - pace.done);
}

/* the highest speed that lasts around the piece that is the next to go out; HUGE_VAL = no limit */
static double pace_top(const run_wait *w)
{
    double d;
    if (!(pace.line > 0.0) || !(w->step > 0.0)) {
        return HUGE_VAL;
    }
    d = 1.0 + PACE_GAIN * (1.0 - pace_behind() / (PACE_LEAD + w->o.nend * pace.line));
    return d > 0.0 ? fmax(LIM_V_MIN, w->step / (pace.line * d)) : HUGE_VAL;
}

/* does the oldest waiting piece know all it needs for the speed it gets, or as much as there is room for? */
static unsigned long run_early;         /* pieces that went out for the lines of the queue alone (TP3_RUN_HELD) */
static int run_ready(void)
{
    run_wait *w = &rnx.wait[rnx.wa % TP3_RUN_WAIT];
    if (rnx.wa == rnx.wb) {
        return 0;
    }
    w->top = pace_top(w);
    if (rnx.closed || rnx.wb - rnx.wa == TP3_RUN_WAIT || rn.at.s >= w->o.s0 + w->six.need) {
        return 1;
    }
    if (w->top < HUGE_VAL) {
        tpn_axlim ax;
        axis_limits(&pend.r, &ax);
        if (rn.at.s >= w->o.s0 + tp3_run_need(&ax, &w->six, w->o.b.H, w->top, TP3_REACH)) {
            return 1;
        }
    }
    if (rn.n - w->o.first < TP3_RUN_HELD) {
        return 0;
    }
    run_early++;
    return 1;
}

/* one piece of the run into the outbox: limits, proof, feed and joints as for a rounding (arrive). 0 = it is there */
static int run_piece(const run_wait *w)
{
    const tp3_intake *r = &pend.r;
    const tp3_rpiece *o = &w->o;
    const int arc = p45_cur_arc;
    double rpC, rpQ, v[TPN_NSUB];
    tp3_rp_caps f;
    tp3_bparts parts;
    tpn_axlim ax;
    tp3_chunk *c;
    int k, slow = 0;
    axis_limits(r, &ax);
    for (k = 0; k < TPN_NSUB; k++) {
        v[k] = tp3_run_speed(&ax, &w->six, k, rnx.at, rnx.cap, rnx.np, w->place + k, TP3_REACH);
        slow |= v[k] > w->top;
        v[k] = fmin(v[k], w->top);
    }
    pace.slowed += slow;
    if (!tp3_run_sets(&ax, &o->b, &w->six, v, s, &parts) || tp3_rprime_caps(o->b.c, TP3_BDEG_QUINTIC, o->b.H, 0, w->F, tp3_way_turn, w->ask, &f) != TP3_RP_OK) {
        return -1;
    }
    rpC = tp3_ovr_mul(f.word, fmax(1.0, r->max_feed_scale));
    rpQ = tp3_rd_div(rpC, tp3_k7rup_preserve(rpC, f.R, TP3_K7RUP_M) ? 1.0 : f.R);       /* what the feed counts is never faster on the curve than the feed */
    for (k = 0; k < parts.n; k++) {
        parts.lim[k].V = fmin(parts.lim[k].V, rpQ);
        if (kins_on) {
            tpn_jb jb;
            if (tp3_kins_bounds_blend(&o->b, TP3_BDEG_QUINTIC, parts.f0[k], k + 1 < parts.n ? parts.f0[k + 1] : 1.0, parts.lim[k].V, &jb) != 0) {
                return -1;
            }
            tp3_kins_lower(&jb, rpC, &parts.lim[k]);
        }
        if (lim_ok(&parts.lim[k]) != 0) {
            return -1;
        }
    }
    emit_pt = w->pt;
    emit_deg = TP3_BDEG_QUINTIC;
    p45_cur_arc = 0;            /* the end of a piece of a run is judged at the next join (chk_run_piece) */
    emit(rnx.iseq0 + o->first, TP3_PIECE_BLEND, 0, &o->b, 0.0, o->b.H, &parts.lim[0], 0, f.word, 0, 0, 0);
    p45_cur_arc = arc;
    c = &outbox[nout - 1];
    c->nreg = parts.n;
    for (k = 0; k < parts.n; k++) {
        c->reg[k].s0 = k == 0 ? c->s0 : c->s0 + o->b.H * parts.f0[k];
        c->reg[k].V = parts.lim[k].V;
        c->reg[k].A = parts.lim[k].A;
        c->reg[k].J = parts.lim[k].J;
    }
    c->piece.nmid = o->nend;    /* the programmed lines that end on it, each at its place: line numbers and outputs change there */
    for (k = 0; k < o->nend; k++) {
        c->piece.mid_s[k] = c->s0 + o->end[k];
    }
    c->checksum = tp3_chunk_checksum(c);
    v_end = parts.lim[parts.n - 1].V;
    rp_put(c->piece.iseq, c->checksum, w->F, f.R);
    return 0;
}

/* the pieces of the run that are ready go out; a run that takes no more lines goes out to its end, and the held line is one like any other then, its start is out. 1 = not done: no further record is taken before */
static int run_pump(tp3_ring *out)
{
    tp3_rpiece o = { 0 };
    int rc = 0;
    if (rnx.on && rnx.last && !(rn.end < HUGE_VAL)) {
        rnx.ends = fmin(0.5 * pend.bm.geom.L, TP3_REACH);
        tp3_run_end(&rn, rnx.ends);
    }
    for (;;) {
        if (nout >= TP3_RUN_STAGED && flush_outbox(out) != 0) {
            return 1;
        }
        if (!rnx.on || !pend.active || refused) {               /* no run, or the outbox was refused (P45, P46): nothing more is planned */
            rnx.on = 0;
            return 0;
        }
        if (run_ready()) {
            o = rnx.wait[rnx.wa % TP3_RUN_WAIT].o;
            rc = run_piece(&rnx.wait[rnx.wa++ % TP3_RUN_WAIT]);
        } else if (rnx.closed) {
            break;              /* all of it is out */
        } else if ((rc = tp3_run_next(&rn, &o)) == 1) {
            run_settle(&o.b);
            run_take(&o);
        } else if (rc == 0 && !tp3_run_out(&rn)) {
            break;              /* it goes on with the lines to come */
        } else if (rc == 0) {
            if (rnx.still) {
                run_place(rn.end + pend.bm.geom.L - rnx.ends, 0.0);     /* the stop behind it */
            }
            rnx.closed = 1;
        }
        if (rc < 0) {           /* what is out ends here, on the curve: no held line can follow it (as p45_refuse_chunk) */
            loop_msg(LM_RUN, rnx.iseq0 + o.first, o.s0, o.s1 - o.s0, o.off, (double)rc);
            rnx.on = 0;
            pend.active = 0;
            refuse(&pend.r);
            return 0;
        }
    }
    if (rnx.closed) {
        rnx.on = 0;
        pend.pub_u = pend.bm.h_in = rnx.ends;
        if (is_stop_cond(pend.r.term_cond)) {
            close_held();
        }
    }
    return flush_outbox(out) != 0;
}

static void run_report(void)
{
    const tp3_run_stats_t *q = &tp3_run_stats;
    fprintf(stderr, "tp3planner: short lines: %lu runs, %lu lines on %lu pieces, farthest %.3f of the tolerance; narrower %lu, halved %lu, attempts %lu, failed %lu, for the queue %lu, slowed to the lines %lu, made faster %lu of %lu parts\n", q->runs, q->lines, q->pieces, q->off,
            q->narrowed, q->halved, q->tries, q->failed, run_early, pace.slowed, q->faster, q->windows);
}

/* 1 = a run is open: it goes out first (run_pump) and the arriving record comes again, so nothing of it is kept; still: the held line ends in a stop. Whatever sends out the held line asks this before: that line's start is still in the run */
static int run_first(int had_end, int still)
{
    if (!rnx.on) {
        return 0;
    }
    if (!rnx.last) {
        rnx.still = still;
    }
    rnx.last = 1;
    have_end = had_end;
    return 1;
}

/* a new move arrives: decide the junction with the held move, publish
 * that one's rest and the blend, and hold the new one. 1 = not taken: a run of short lines before it goes out first , the same record comes again */
static int arrive(const tp3_intake *r)
{
    ax_rev[r->iseq % TP3_INTAKE_SLOTS] = (r->canon_type & TP3_CT_PER_REV) != 0;
    const int had_end = have_end;
    tp3_bmove bm;
    tp3_intake rs;
    tpn_vec pe;
    EmcPose const start0 = r->start, end0 = r->end;     /* programmed */
    tpn_vec s0;
    int bad, i;
    if (refused) {
        return -1;                      /* RT faults on the refusal; an abort starts the next epoch */
    }
    p45_cur_arc = r->kind == TP3_IN_ARC;        /* every blend made while this move arrives has it as its successor */
    tpnVecFromPose(&s0, &start0);
    /* the move before ends where its plan put it, within TP3_ARC_SNAP of its programmed end: start there */
    if (have_end) {
        tpnVecFromPose(&pe, &r->start);
        int same = 1;
        for (i = 0; i < TPN_NAX; i++) {
            same &= pe.v[i] == prog_end.v[i];
        }
        if (same) {
            rs = *r;
            tpnPoseFromVec(&rs.start, &plan_end);
            r = &rs;
        }
        have_end = 0;
    }
    memset(&bm, 0, sizeof(bm));
    if (r->kind == TP3_IN_LINE || r->kind == TP3_IN_TAP) {
        bad = tpnLineInit(&bm.geom, &r->start, &r->end);
        tpn_geom g0;
        if (bad && r == &rs && tpnLineInit(&g0, &start0, &end0) == 0 && dist_all(&plan_end, &s0) <= TP3_ARC_SNAP) {
            /*  (translate adopted, capped): tp3mod's intake tested the programmed line (start0 to end0) and passed
             * it; from the moved start it is zero length. As an arc's end moves with its start (below), the line is translated by
             * the start's move, so it keeps its programmed length and direction and starts where the plan before it ended; its
             * end is then off its programmed end by that move, at most TP3_ARC_SNAP (note_end hands it on as it does any end). The
             * cap is in the condition: a start moved by more than TP3_ARC_SNAP stays refused */
            tpn_vec e0;
            tpnVecFromPose(&e0, &end0);
            for (i = 0; i < TPN_NAX; i++) {
                e0.v[i] += plan_end.v[i] - s0.v[i];
            }
            tpnPoseFromVec(&rs.end, &e0);
            bad = tpnLineInit(&bm.geom, &rs.start, &rs.end);
        }
    } else if (r->kind == TP3_IN_ARC) {
        bad = tpnArcInit(&bm.geom, &r->start, &r->end, &r->center, &r->normal, r->turn);
        tpn_geom g0;
        int endfix = r == &rs && !bad && !end_on_formula(&bm.geom);
        if (r == &rs && tpnArcInit(&g0, &start0, &end0, &r->center, &r->normal, r->turn) == 0
                && (bad || !(fabs(bm.geom.angle - g0.angle) <= 1e-3) || endfix)) {
            /* a moved start must not change what the arc is. A full circle's angle is decided by a start and
             * end within CART_FUZZ of each other (pmCircleInit), which the moved start loses: the circle would turn
             * into a sliver (or a sliver into a circle), or keep its angle with its formula ending off its end (r4).
             * Then the end moves with the start */
            tpn_vec e0;
            if (endfix) {
                K9C(k9c_endfix);
            }
            tpnVecFromPose(&e0, &end0);
            for (i = 0; i < TPN_NAX; i++) {
                e0.v[i] += plan_end.v[i] - s0.v[i];
            }
            tpnPoseFromVec(&rs.end, &e0);
            K9C(k9c_shift);
            bad = tpnArcInit(&bm.geom, &rs.start, &rs.end, &r->center, &r->normal, r->turn);
            if ((bad || !(fabs(bm.geom.angle - g0.angle) <= 1e-3)) && dist_all(&plan_end, &s0) <= TP3_ARC_SNAP) {
                /*  (translate adopted, capped): an arc whose radius is of the order of the start's move (a few micrometres)
                 * is not the same arc from a start moved with only its end: the centre stays where it was. Moved with them, it is the
                 * programmed arc translated, which has its programmed radius and angle. Only the arcs refused before get here, and only
                 * when the start's move is at most TP3_ARC_SNAP (else the refusal below stands) */
                rs.center.x += plan_end.v[0] - s0.v[0];
                rs.center.y += plan_end.v[1] - s0.v[1];
                rs.center.z += plan_end.v[2] - s0.v[2];
                bad = tpnArcInit(&bm.geom, &rs.start, &rs.end, &rs.center, &r->normal, r->turn);
            }
            if (!bad && !(fabs(bm.geom.angle - g0.angle) <= 1e-3)) {
                loop_msg(LM_TURNS, r->iseq, g0.angle, bm.geom.angle, 0.0, 0.0);
                bad = 1;
            }
            if (!bad && !end_on_formula(&bm.geom)) {
                K9C(k9c_residual);          /* still off (not a closed arc): as the programmed arc itself would be */
            }
        }
    } else {
        if (run_first(had_end, 1)) {
            return 1;
        }
        loop_msg(LM_UNSUP, r->iseq, (double)r->kind, 0.0, 0.0, 0.0);
        refuse(r);
        return -1;
    }
    if (bad) {
        if (run_first(had_end, 1)) {
            return 1;
        }
        loop_msg(LM_ZERO, r->iseq, 0.0, 0.0, 0.0, 0.0);
        refuse(r);
        return -1;
    }
    if (r->kind == TP3_IN_ARC) {
        tpnVecFromPose(&pe, &end0);      /* every planned end within TP3_ARC_SNAP of the programmed one */
        if (arc_exact(&bm.geom, &pe)) {
            arc_onto_run(&bm.geom, &pe, r->turn);
        } else {
            helix_exact(&bm.geom, &pe);
        }
    }
    double way;                         /* its length over all axes for each unit of the length LinuxCNC counts */
    bm.grp = rp_leg_group(r->kind, &start0, &end0, tp3_way_turn, &way);
    bm.prog = r->sync ? prog_feed(r) : tp3_rprime_feed(r->vel, r->fword * tp3_way_turn);
    if (r->sync == 0) {
        const double L = bm.geom.L;
        whole_way(&bm.geom);
        way = r->kind == TP3_IN_ARC ? bm.geom.L / L : way;
        if (way != 1.0) {               /* what LinuxCNC gives along its length, along ours */
            if (r != &rs) {
                rs = *r;
                r = &rs;
            }
            rs.vel = fmin(rs.vel * way, TP3_V_MAX);
            rs.ini_maxvel *= way;
            rs.acc *= way;
            rs.ini_maxjerk *= way;
        }
    }
    kins_none = 0;
    const int looked = kins_ready(r);           /* -1: it has said why */
    const int none = looked != 0 || move_limits(r, &bm.geom, &bm.lim, &bm.lim2);
    if (none) {
        if (run_first(had_end, 1)) {
            return 1;
        }
        if (kins_none) {
            loop_msg(LM_KINS, r->iseq, kins_none == 2 ? 4.0 : 2.0, fmax(bm.lim.V, bm.lim2.V), kins_want, 0.0);
        } else if (looked == 0) {
            loop_msg(LM_LIMITS, r->iseq, bm.lim.V, bm.lim.A, bm.lim.J, 0.0);
        }
        refuse(r);
        return -1;
    }
    if (r->kind == TP3_IN_TAP) {
        if (run_first(had_end, 1)) {
            return 1;
        }
        /* G33.1: a stop before it; one piece down the line and back (RT's tap mode follows the spindle
         * on it and places the tap on its start again); nothing is held, the next move starts from rest */
        if (pend.active) {
            emit_interior(pend.bm.geom.L, 1, 1);
            pend.active = 0;
        }
        emit_pt = r->planner_type == 1; /* certified as the line it is */
        emit(r->iseq, TP3_PIECE_TAP, &bm.geom, 0, 0.0, 2.0 * bm.geom.L, &bm.lim, 0, prog_feed(r), 1, 1, TC_SYNC_POSITION);
        note_end(&start0, &bm.geom.p0);     /* the tap comes back to its start, and so does the next move's */
        return 0;
    }
    static tp3_kparts kp;               /* the parts of the arriving move */
    kp.np = 1;
    if (kins_on && r->kind == TP3_IN_LINE && !r->sync && r->vel > 0.0) {
        line_parts(r, &bm.geom, &bm.lim, &bm.lim2, &kp);
        if (kp.np > 1) {                /* the junction in front of the line: its first part */
            bm.lim = kp.lim[0];
            bm.lim2 = kp.lim2[0];
        }
    }
    bm.vreq =r->sync ? bm.lim.V : r->vel; bm.vthread = r->sync ? r->vel : 0.0;       /* synchronized: limits for the cap; the size for what the thread needs */
    bm.sync = r->sync;
    bm.canon_type = r->canon_type;
    bm.term_cond = r->term_cond; bm.spindle = r->spindle;
    bm.tolerance = r->term_cond == TP3_TERM_DISTANCE ? 0.0 : r->tolerance; bm.reach = r->term_cond == TP3_TERM_DISTANCE && r->sync != TC_SYNC_POSITION ? r->tolerance : HUGE_VAL;      /* a corner in a thread is as round as its speed needs: neither P nor D */
    bm.ang_tolerance = ang_tol(r);
    bm.atspeed = r->atspeed || (pend.active && on_the_spot(&pend.r, &pend.bm.geom, r, &bm.geom));        /* a stop in front of the move (tp3_must_stop) */

    /* short lines as one curve */
    if (rnx.on && (rnx.last || !run_fits(&pend.bm, &pend.r, &bm, r) || gw_precut(r->max_feed_scale, s))) {
        return run_first(had_end, tp3_must_stop(&pend.bm, &bm) || pend.r.x4_er != r->x4_er);
    }
    if (rnx.on || (rnx.ahead && !(pend.active && tp3_must_stop(&pend.bm, &bm)) && run_open(&bm))) {
        run_line(&bm, r);
        pend.active = 0;        /* the held line is in the run: the arriving one takes its place (below) */
    }

    /* one chunk carries one er word (intake x4_er = enables | route << 8; the checker compares it exactly). A change closes the held move with
     * its planned stop before any carry-over, run growth or blend: no chunk spans it, and the section (and its job) ends here */
    if (pend.active && pend.r.x4_er != r->x4_er) {
        emit_interior(pend.bm.geom.L, 1, 1);
        pend.active = 0;
    }

    /* P2 2b (c): a straight run at its 32 marks and a collinear move arriving, the growth conditions but the capacity met: carry the run over instead of closing it */
    if (pend.active && pend.nmid >= TP3_PIECE_MIDS && pend.bm.geom.type == TPN_LINE && pend.r.kind == TP3_IN_LINE && !tp3_must_stop(&pend.bm, &bm) && pend.kp.np == 1 && kp.np == 1
            && tp3_straight_join(&pend.bm, &bm) && same_lim(&pend.bm.lim, &bm.lim) && same_lim(&pend.bm.lim2, &bm.lim2) && pend.r.vel == r->vel
            && pend.r.sync == r->sync && pend.r.uu_per_rev == r->uu_per_rev && pend.bm.tolerance == bm.tolerance && pend.bm.reach == bm.reach && pend.bm.ang_tolerance == bm.ang_tolerance) {
        carry_over();
    }
    int circ = pend.active && !tp3_must_stop(&pend.bm, &bm) && tp3_circle_join(&pend.bm, &bm);
    if (pend.active && !tp3_must_stop(&pend.bm, &bm) && (tp3_straight_join(&pend.bm, &bm) || circ) && pend.kp.np == 1 && kp.np == 1         /* a line with parts is no part of a run */
            && (circ ? near_lim(&pend.bm.lim, &bm.lim) && near_lim(&pend.bm.lim2, &bm.lim2) && near_cap(pend.r.vel, r->vel)
                     : same_lim(&pend.bm.lim, &bm.lim) && same_lim(&pend.bm.lim2, &bm.lim2) && pend.r.vel == r->vel)
            && pend.r.sync == r->sync
            && pend.r.uu_per_rev == r->uu_per_rev && pend.nmid < TP3_PIECE_MIDS
            && pend.bm.tolerance == bm.tolerance && pend.bm.reach == bm.reach && pend.bm.ang_tolerance == bm.ang_tolerance) {     /* a new G64 P (E; G64.1 P) ends the run, as in stock (emccanon.cc, SET_MOTION_CONTROL_MODE): a blend may take the ends inside a run */
        /* the run grows: the same direction (lines), or the same circle (arcs), so the piece keeps its start and
         * rate per unit s, and only gets longer; the moves' ends inside it are reported as mids */
        double vel = fmin(pend.r.vel, r->vel);
        if (circ) {
            /* the run's caps become the lower of each (its published part keeps those it was published with) */
            if (!(same_lim(&pend.bm.lim, &bm.lim) && same_lim(&pend.bm.lim2, &bm.lim2) && pend.r.vel == r->vel)) {
                K9C(k9c_capjoin);
            }
            K9C(k9c_grow_arc);
            min_lim(&pend.bm.lim, &bm.lim);
            min_lim(&pend.bm.lim2, &bm.lim2);
            pend.bm.vreq = fmin(pend.bm.vreq, bm.vreq);
        }
        pend.mid_pt[pend.nmid] = pend.r.planner_type;
        pend.mid_u[pend.nmid++] = pend.bm.geom.L;
        pend.bm.geom.L += bm.geom.L;
        if (pend.bm.geom.type == TPN_ARC) {
            pend.bm.geom.angle += bm.geom.angle;
        }
        pend.bm.geom.p1 = bm.geom.p1;
        pend.bm.term_cond = bm.term_cond;
        pend.r = *r;
        pend.r.vel = vel;
        pend.bm.prog = fmin(pend.bm.prog, bm.prog);
        pend.bm.grp = bm.grp;           /* the held record advances to the new leg, so what it counts does too (the checker's predecessor is the last intake record) */
        clock_gettime(CLOCK_MONOTONIC, &pend.since);
        note_end(&end0, &pend.bm.geom.p1);
        if (is_stop_cond(r->term_cond)) {
            close_held();
        }
        content_cuts();                 /* the cuts the content decides, whatever RT is doing */
        return 0;
    }
    double pub_u = 0.0;
    if (pend.active) {
        tpn_axlim ax;
        tp3_bctx cx;
        double h = 0.0;
        tpn_blend bl;
        tp3_bparts parts;
        axis_limits(r, &ax);
        cx.max_feed_scale = r->max_feed_scale;
        cx.planner_type = r->planner_type;
        cx.T = (double)tp3g_p17_period_ns * 1e-9; cx.ang_mask = ang_axes; cx.shape = blend_shape; cx.tan_tol = tan_tol; int bdeg = TP3_BDEG_QUINTIC;
        /* the blend may take only from the run's last move. The start of a blend reports the end of
         * the move before it; an earlier move of the run ending inside the blend would be reported by no
         * chunk, and RT would reject the blend's move as out of order */
        double from = pend.pub_u;
        if (pend.nmid > 0 && pend.mid_u[pend.nmid - 1] > from) {
            from = pend.mid_u[pend.nmid - 1];
        }
        double hold = pend.bm.geom.L - from, dmerge = 0.0;
        int nsw = 0;
        if (gw_precut(r->max_feed_scale, s + (pend.bm.geom.L - pend.pub_u) + bm.geom.L)) {
            /*  (-G): the open section is within a margin of the chunk or row cap: a planned stop at this corner, the existing refuse branch below
             * (emit_interior(L, 1, 1)), closes it cleanly and the arriving move opens the next section at rest */
            gw_nprecut++;
            emit_interior(pend.bm.geom.L, 1, 1);
        } else if (!tp3_must_stop(&pend.bm, &bm) && (tp3_straight_join(&pend.bm, &bm) || tp3_circle_join(&pend.bm, &bm))) {
            /* collinear lines, or arcs of one circle: the new one continues the held one, whose last move ends
             * here (report it) */
            emit_vn = bm.lim.V; emit_interior(pend.bm.geom.L, 1, 0);
            if (pend.bm.geom.type == TPN_LINE && bm.geom.type == TPN_LINE) {
                /* P2 c2: the straight line goes on in a new run (the marker capacity closed the old one): the horizon of cornerTime sees it; the part of the old
                 * run inside its entry blend is not straight */
                bm.back = (pend.bm.geom.L - pend.bm.h_in) + pend.bm.back;
            }
        } else if (thread_join(&cx, &ax, hold, &bm, &h, &bl, &bdeg, &parts, &nsw, &dmerge)) {
            int k, ok = 1;
            tpn_lim sel[TPN_NSUB];      /* #1: the set each region publishes as band 1 */
            const int nob2 = gw_on || pend.r.sync || r->sync;   /* -G: one band only (reg2 stays 0); a synchronized join never had one */
            memset(sel, 0, sizeof sel);
            for (k = 0; k < parts.n; k++) {
                ok = ok && lim_ok(&parts.lim[k]) == 0;
                if (gw_on && !(pend.r.sync || r->sync)) {
                    (void)blend_band1(&parts.lim[k], &parts.lim2[k], &sel[k]);
                } else {
                    sel[k] = parts.lim[k];
                }
            }
            /* the feed word of the blend and its bound, from the PUBLISHED words (bl) and the feeds of the two moves by what they count, and the static
             * ceiling RD(tp3_ovr_mul(word, max(1, S_max)) / R) on every final band: V only ever goes down. An unusable enclosure is a planned stop. */
            double F[3] = { HUGE_VAL, HUGE_VAL, HUGE_VAL }, rpQ = INFINITY;
            tp3_rp_caps f;
            F[pend.bm.grp] = pend.bm.prog;
            F[bm.grp] = fmin(F[bm.grp], bm.prog);
            if (tp3_rprime_caps(bl.c, bdeg, bl.H, 0, F, r->sync ? 1.0 : tp3_way_turn, r->sync ? TP3_V_MAX : fmin(pend.bm.vreq, bm.vreq), &f) != TP3_RP_OK) {
                f = (tp3_rp_caps){ 0.0, 1.0, 1.0 };
                ok = 0;
            } else if (f.word > 0.0) {              /* a synchronized blend has no feed word: nothing to cap */
                const double rpC = tp3_ovr_mul(f.word, fmax(1.0, r->max_feed_scale));
                rpQ = tp3_rd_div(rpC, tp3_k7rup_preserve(rpC, f.R, TP3_K7RUP_M) ? 1.0 : f.R);    /* the bound 1.0 where the legacy cap is proved; rp_put below keeps the real one */
                ok = ok && rpQ > 0.0;
            }
            for (k = 0; k < parts.n; k++) {
                if (sel[k].V > rpQ) sel[k].V = rpQ;
                if (parts.lim2[k].V > rpQ) parts.lim2[k].V = rpQ;
            }
            for (k = 0; kins_on && ok && k < parts.n; k++) {            /* what the joints allow on it; no answer = a stop at the corner */
                const double top = f.word > 0.0 ? tp3_ovr_mul(f.word, fmax(1.0, r->max_feed_scale)) : sel[k].V;
                tpn_jb jb;
                ok = tp3_kins_bounds_blend(&bl, bdeg, parts.f0[k], k + 1 < parts.n ? parts.f0[k + 1] : 1.0, nob2 ? sel[k].V : fmax(sel[k].V, parts.lim2[k].V), &jb) == 0;
                if (ok) {
                    tp3_kins_lower(&jb, gw_on || !(f.word > 0.0) ? top : f.word, &sel[k]);
                    ok = lim_ok(&sel[k]) == 0;
                }
                if (ok && !nob2) {
                    tp3_kins_lower(&jb, top, &parts.lim2[k]);
                    ok = lim_ok(&parts.lim2[k]) == 0;
                }
            }
            /* a corner inside a thread. Realtime goes on only from a state from which ONE braking leads to standstill, in front of the corner or through it (go_admit). On the way down to the speed of the corner the tool brakes harder than the corner
             * lets it, and with too little way left there is neither: it stops in front of the corner (Turn8 at 125 us). So the last way before the corner, as long as a stop from the speed of the corner, has that speed already. Also when the thread is not
             * faster than the corner: the tool is, while it catches up behind a slow one, or with the spindle turned up */
            if (ok && pend.r.sync == TC_SYNC_POSITION && r->sync == TC_SYNC_POSITION) {
                const double V = sel[0].V, u = pend.bm.geom.L - h - V * cx.T - 0.5 * V * tpnRampTime(V, pend.bm.lim.A, pend.bm.lim.J);
                if (u > pend.pub_u + TP3_ROOM_MIN) {
                    emit_interior(u, 0, 0);
                }
                pend.bm.lim.V = fmin(pend.bm.lim.V, V);
                pend.bm.lim2.V = fmin(pend.bm.lim2.V, V);
            }
            const int p45_nout0 = nout;                         /* the state the construction below changes, kept while the held piece and the blend are still writable */
            const uint64_t p45_seq0 = seq;
            const double p45_s0 = s;
            const long p45_eo0 = p2c_early_over, p45_pe0 = p2c_packed_ends;
            const double p45_em0 = p2c_early_max, p45_ve0 = v_end;
            const __typeof__(pend) p45_pend0 = pend;
            if (ok) {
                emit_vn = sel[0].V; if (nsw > 0) {
                    /* 2b: the m swallowed move ends are reported as marks inside the piece before the cut, strictly increasing, the tail ends at the piece end (seg_end 1) */
                    double cut = pend.bm.geom.L - h;
                    int jj;
                    for (jj = 0; jj < nsw; jj++) {
                        int idx = pend.nmid - nsw + jj;
                        double pos = cut - (double)(nsw - jj) * dmerge, early = pend.mid_u[idx] - pos;
                        p2c_early_max = fmax(p2c_early_max, early);
                        if (early > h) {
                            p2c_early_over++;
                        }
                        p2c_packed_ends++;
                        pend.mid_u[idx] = pos;
                    }
                    emit_interior(cut, 1, 0);
                } else {
                    emit_interior(pend.bm.geom.L - h, 0, 0);
                }
                /* synchronized if either side is: a reverse run never enters it */
                emit_pt = pend.r.planner_type == 1 || r->planner_type == 1;   /* the checker takes iseq and iseq - 1 of a blend, the stricter wins */
                emit_deg = bdeg; emit(r->iseq, TP3_PIECE_BLEND, 0, &bl, 0.0, bl.H, &sel[0],
                        nob2 ? 0 : &parts.lim2[0],
                        f.word, 0, 0, pend.r.sync ? pend.r.sync : r->sync); if (bl.H != 2.0 * h) kap_n[bl.H == 2.5 * h]++; else if (bdeg == TP3_BDEG_SEPTIC) h7_n++; else h7_back++;
                /* the blend's regions: emit gave it one, add the rest */
                tp3_chunk *c = &outbox[nout - 1];
                c->nreg = parts.n;
                for (k = 0; k < parts.n; k++) {
                    c->reg[k].s0 = k == 0 ? c->s0 : c->s0 + bl.H * parts.f0[k];
                    c->reg[k].V = sel[k].V;
                    c->reg[k].A = sel[k].A;
                    c->reg[k].J = sel[k].J;
                    set_band2(&c->reg2[k], &c->reg[k], nob2 ? 0 : &parts.lim2[k]);
                }
                c->checksum = tp3_chunk_checksum(c); v_end = sel[parts.n - 1].V;
                {               /* construction fence: the checker's own join judge on the final words of the held piece, the blend and the arriving move's start (u0 = h) */
                    chk_jend pj, bj;
                    const chk_jend *pkp = 0;
                    tp3_chunk vs;
                    const int pred_new = nout - p45_nout0 >= 2;      /* the held piece was cut in this branch: its end is still ours to turn into a planned stop */
                    unsigned p45m;
                    if (nout >= 2) {
                        chk_join_end_of(&outbox[nout - 2], &pj);
                        pkp = &pj;
                    } else if (p45_have) {
                        pkp = &p45_prev;
                    }
                    p45m = p45_judge(pkp, c, p45_cur_arc);
                    memset(&vs, 0, sizeof vs);
                    vs.s0 = c->s1;
                    vs.s1 = c->s1 + (bm.geom.L - h);
                    vs.piece.kind = r->kind == TP3_IN_ARC ? TP3_PIECE_ARC : TP3_PIECE_LINE;
                    vs.piece.geom = bm.geom;
                    vs.piece.u0 = h;
                    vs.piece.iseq = r->iseq;
                    chk_join_end_of(c, &bj);
                    p45m |= p45_judge(&bj, &vs, 0);
                    if (p45m != 0u) {
                        nout = p45_nout0; seq = p45_seq0; s = p45_s0;
                        p2c_early_over = p45_eo0; p2c_packed_ends = p45_pe0; p2c_early_max = p45_em0; v_end = p45_ve0;
                        pend = p45_pend0;
                        p45_last_mask = p45m;
                        if ((p45m & (CHK_J_POS | CHK_J_GAP)) || !pred_new) {
                            p45_n_refuse++;     /* position or move identity fails, or the predecessor is already out of reach: refuse before anything is published */
                            loop_msg(LM_P45, r->iseq, (double)p45m, s, 0.0, 0.0);
                            refuse(r);
                            return -1;
                        }
                        p45_n_fallback++;       /* a derivative join only: the stock planned stop at this corner (the existing branch below) */
                        ok = 0;
                    }
                }
                if (ok) {
                if (gw_on) rp_put(c->piece.iseq, c->checksum, F, f.R);       /* the private bound of this blend chunk, found again by gw_chunk */
                bm.h_in = h;
                pub_u = h;
                }
            }
            if (!ok) {
                emit_interior(pend.bm.geom.L, 1, stop_in_job(&pend.r, r, r->atspeed, &bm.lim, &bm.lim2, rotates(&pend.bm.geom.p0, &pend.bm.geom.p1) || rotates(&bm.geom.p0, &bm.geom.p1)));
            }
        } else {
            static int said;
            for (int i = 0; i < TPN_NAX && !said && !(pend.bm.ang_tolerance > 0.0) && !tp3_must_stop(&pend.bm, &bm); i++) {
                if ((ang_axes >> i & 1u) && fabs(pend.bm.geom.g.v[i] - bm.geom.g.v[i]) > 1e-12) {
                    said = 1;
                    loop_msg(LM_ANGLE, r->iseq, 0.0, 0.0, 0.0, 0.0);
                }
            }
            emit_interior(pend.bm.geom.L, 1, stop_in_job(&pend.r, r, r->atspeed, &bm.lim, &bm.lim2, rotates(&pend.bm.geom.p0, &pend.bm.geom.p1) || rotates(&bm.geom.p0, &bm.geom.p1)));
        }
        pend.active = 0;
    }
    pend.r = *r;
    pend.bm = bm;
    pend.kp.np = kp.np;
    if (kp.np > 1) {                    /* the junction behind the line: its last part */
        pend.kp = kp;
        pend.bm.lim = kp.lim[kp.np - 1];
        pend.bm.lim2 = kp.lim2[kp.np - 1];
    }
    pend.pub_u = pub_u;
    pend.iseq0 = r->iseq;
    pend.nmid = pend.stop = 0;
    pend.active = 1;
    clock_gettime(CLOCK_MONOTONIC, &pend.since);
    note_end(&end0, &bm.geom.p1);
    if (is_stop_cond(r->term_cond) && !rnx.on && !stops_inside()) {
        /* G61.1: the junction after it is a stop whatever comes (behind a run run_pump does it). In the ring mode the move is held: the next one says whether the program goes on behind the stop */
        close_held();
    }
    return 0;
}

/* distance RT needs to stop from speed v (at no acceleration) */
static double stop_dist(double v, double A, double J)
{
    if (!(v > 0.0)) {
        return 0.0;
    }
    if (v * J < A * A) {
        return v * sqrt(v / J);
    }
    return 0.5 * v * v / A + 0.5 * v * A / J;
}

/* the distance of travel the deadline wants published ahead of RT at speed v: its stopping distance, the travel in the latency, the floor.
 * One formula for the deadline and for L_max */
static double stop_need(double v, double A, double J)
{
    return stop_dist(v, A, J) + v * TP3_PUB_LATENCY + TP3_PUB_FLOOR;
}

/* L_max = max(TP3_PUB_LMAX, need(V, A, J) / TP3_PUB_WINDOW), once at start-up. The planner gets its limits per move
 * from RT (the intake records), and RT's first limit block exists only once the servo thread runs, after loadusr -W has returned: so
 * at start-up the configured limits come from the INI of the run (INI_FILE_NAME, as [TP3]ANGULAR_TOLERANCE does).
 *  (rung 2): the INI words are read as task reads them (initraj.cc, iniaxis.cc) and each enabled axis goes through RT's own
 * limit rule (tp3_axis_limits). V = [TRAJ]MAX_LINEAR_VELOCITY (else the largest enabled axis velocity); A = the smallest of
 * [TRAJ]MAX_LINEAR_ACCELERATION and the enabled axis accelerations (a path's acceleration limit is never below an axis's, so the smallest is
 * the largest need); axis V and A are the coordinated shares (1 - OFFSET_AV_RATIO). J = A / (2 T); under planner_type 1 also no higher than
 * any enabled axis jerk (0 = no axis limit) and [TRAJ]MAX_LINEAR_JERK. T is the servo period motmod is loaded with, integer ns.
 * This is a sizing scalar for the content cuts only: a move's limits are still its own, from intake. An explicit word that cannot be used,
 * an unsupported planner type or period relation, or a required V / A / T that is missing or not positive refuses the start */
#define LMAX_WORD 1024                  /* one INI value with its trailing comment; a longer one is refused */
#define LMAX_TRAJ_JERK 1e9              /* initraj.cc default of [TRAJ]MAX_LINEAR_JERK, also emcTrajSetMaxJerk's upper clamp */
#define LMAX_AV_RATIO_MAX 0.9           /* iniaxis.cc MAX_AV_RATIO */
#define LMAX_AV_RATIO_REPLACE 0.1       /* iniaxis.cc REPLACE_AV_RATIO */

typedef struct {
    double V, A, J, need, L_max;
    int planner_type;
    uint64_t T_ns;
    const char *type_src, *T_src;
    char V_src[96], A_src[96], J_src[64];
    char field[48], value[96];          /* a refusal: the offending word */
    const char *reason;
} pub_lmax_res;

static int lmax_refuse(pub_lmax_res *r, const char *sec, const char *tag, const char *value, const char *reason)
{
    snprintf(r->field, sizeof r->field, "%.20s%s%.24s", sec, *tag ? "." : "", tag);
    snprintf(r->value, sizeof r->value, "%.80s", value);
    r->reason = reason;
    return -1;
}

/* one INI word: 1 read, 0 absent, -1 refused (the INI cannot be read, or the word is too long) */
static int lmax_word(const char *ini, const char *sec, const char *tag, char *txt, pub_lmax_res *r)
{
    int e = iniFindString(ini, tag, sec, txt, LMAX_WORD);
    if (e == 0) {
        return 1;
    }
    if (e == -ENOENT) {
        return 0;
    }
    return lmax_refuse(r, sec, tag, "?", e == -ENOSPC ? "word-too-long" : "unreadable-ini");
}

/* what may follow a number: the stock reader's blanks (inifile.hh STR_WS), then the end of the word or a blank-separated # / ; comment,
 * which stock leaves inside the value */
static int lmax_end(const char *p)
{
    const char *q = p;
    while (*q && strchr(" \t\v\f\r\n", *q)) {
        q++;
    }
    return !*q || (q > p && (*q == '#' || *q == ';'));
}

/* an integer word as stock findIntV reads it (inifile.cc radixAndPrefix + strtoll): [+-], then 0x / 0o / 0b digits or decimal digits
 * (a bare leading 0 is decimal); 1 = the whole word is one such integer, 0 = it is not */
static int lmax_int(const char *p, long long *v)
{
    int base = 10, neg = 0;
    size_t n;
    if (*p == '+' || *p == '-') {
        neg = *p++ == '-';
    }
    if (p[0] == '0' && p[1] && p[2]) {
        if (p[1] == 'x' || p[1] == 'X') {
            base = 16;
        } else if (p[1] == 'o' || p[1] == 'O') {
            base = 8;
        } else if (p[1] == 'b' || p[1] == 'B') {
            base = 2;
        }
        if (base != 10) {
            p += 2;
        }
    }
    n = strspn(p, base == 16 ? "0123456789abcdefABCDEF" : base == 10 ? "0123456789" : base == 8 ? "01234567" : "01");
    if (!n || !lmax_end(p + n)) {
        return 0;
    }
    errno = 0;
    *v = strtoll(p, NULL, base);        /* p[0..n) are digits of base and no prefix or digit follows them */
    if (errno) {
        return 0;
    }
    if (neg) {
        *v = -*v;
    }
    return 1;
}

/* a real word, converted as the stock reader does (strtod, C locale), but refused where stock would fall back to its default or cut the word */
static int lmax_real(const char *ini, const char *sec, const char *tag, double *v, pub_lmax_res *r)
{
    char txt[LMAX_WORD], *end;
    int st = lmax_word(ini, sec, tag, txt, r);
    if (st <= 0) {
        return st;
    }
    errno = 0;
    *v = strtod(txt, &end);
    if (end == txt || !lmax_end(end)) {
        return lmax_refuse(r, sec, tag, txt, "malformed-limit");
    }
    if (!isfinite(*v)) {
        return lmax_refuse(r, sec, tag, txt, "nonfinite-limit");
    }
    if (errno) {
        return lmax_refuse(r, sec, tag, txt, "out-of-range");
    }
    return 1;
}

/* a required positive limit: 1 read, 0 absent, -1 refused */
static int lmax_positive(const char *ini, const char *sec, const char *tag, double *v, pub_lmax_res *r)
{
    char txt[32];
    int st = lmax_real(ini, sec, tag, v, r);
    if (st > 0 && !(*v > 0.0)) {
        snprintf(txt, sizeof txt, "%.17g", *v);
        return lmax_refuse(r, sec, tag, txt, "nonpositive-limit");
    }
    return st;
}

/* Does the machine file give a jerk limit anywhere: [TRAJ], an axis or
 * a joint? A word that is no number above 0 is none. */
static int ini_has_jerk(const char *ini)
{
    char sec[16];
    double x;
    int i;

    if ((iniFindDouble(ini, "MAX_LINEAR_JERK", "TRAJ", &x) == 0 && x > 0.0) ||
            (iniFindDouble(ini, "MAX_ANGULAR_JERK", "TRAJ", &x) == 0 && x > 0.0)) {
        return 1;
    }
    for (i = 0; i < TPN_NAX + EMCMOT_MAX_JOINTS; i++) {
        if (i < TPN_NAX) {
            snprintf(sec, sizeof sec, "AXIS_%c", "XYZABCUVW"[i]);
        } else {
            snprintf(sec, sizeof sec, "JOINT_%d", i - TPN_NAX);
        }
        if (iniFindDouble(ini, "MAX_JERK", sec, &x) == 0 && x > 0.0) {
            return 1;
        }
    }
    return 0;
}

/* What the user has to know about the jerk limits, said once at the
 * start, or 0. ptype: [TRAJ]PLANNER_TYPE of the machine file. Which of
 * the lines go into the window of LinuxCNC too: tp3log */
static const char *jerk_message(const char *ini, int ptype)
{
    if (!ini_has_jerk(ini)) {
        return "tp3: this machine file has no jerk limit: the axes start and stop hard. Write MAX_JERK at every axis and every joint.\n";
    }
    if (ptype != 1) {
        return "tp3: the jerk limits of this machine file do not count, because PLANNER_TYPE is not 1. Write PLANNER_TYPE = 1 in [TRAJ] to use them.\n";
    }
    return 0;
}

/* the whole text as a positive integer, ASCII blanks around it allowed; a sign, point, suffix or overflow is refused (0) */
static int parse_u64_strict(const char *s, uint64_t *out)
{
    char *end;
    while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') s++;
    if (*s < '0' || *s > '9') return 0;
    errno = 0;
    *out = strtoull(s, &end, 10);
    if (end == s || errno != 0) return 0;
    while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') end++;
    return *end == '\0' && *out > 0u;
}

/* 0: r holds the values and where each came from; -1: r holds the refused word. period_ns: the servo period as main read it (0 = none);
 * period_exact: it came from --period-ns */
static int pub_lmax_calc(const char *ini, uint64_t period_ns, int period_exact, pub_lmax_res *r)
{
    static const char axn[] = "XYZABCUVW";
    double vel[TPN_NAX] = {0}, acc[TPN_NAX] = {0}, jerk[TPN_NAX] = {0};
    double v = 0.0, a = 0.0, jt = LMAX_TRAJ_JERK, x = 0.0, T;
    char txt[LMAX_WORD], sec[16], num[32];
    tpn_axlim ax;
    unsigned mask = 0;
    int i, st, have_v, have_a, have_jt;

    memset(r, 0, sizeof *r);
    r->L_max = TP3_PUB_LMAX;
    if (!ini || !*ini) {
        return lmax_refuse(r, "INI_FILE_NAME", "", "unset", "no-ini");
    }

    /* the servo period, and a trajectory period equal to it (tp3_period.h) */
    r->T_ns = period_ns;
    r->T_src = period_exact ? x3_period_src : "EMCMOT.SERVO_PERIOD";
    if (!period_ns) {
        st = lmax_word(ini, "EMCMOT", "SERVO_PERIOD", txt, r);
        if (st < 0) {
            return -1;
        }
        return lmax_refuse(r, "EMCMOT", "SERVO_PERIOD", st ? txt : "absent", st ? "invalid-servo-period" : "missing-servo-period");
    }
    if (period_ns > (uint64_t)TP3_PERIOD_SERVO_MAX) {
        snprintf(num, sizeof num, "%llu", (unsigned long long)period_ns);
        return lmax_refuse(r, "EMCMOT", "SERVO_PERIOD", num, "unsupported-servo-period");
    }
    T = (double)period_ns * 1e-9;
    /* [EMCMOT]TRAJ_PERIOD (ns): the HAL files of LinuxCNC do not hand it to motmod; where one does, realtime judges the period (tp3mod.c, period_judge) */
    if (iniFindDouble(ini, "TRAJ_PERIOD", "EMCMOT", &x) == 0 && x != 0.0 && x != (double)period_ns) {
        fprintf(stderr, "tp3planner: note: [EMCMOT]TRAJ_PERIOD = %.17g ns is not the servo period %llu ns: not used\n", x, (unsigned long long)period_ns);
    }
    /* [TRAJ]CYCLE_TIME (s): nothing loads it (stock sim INIs carry 0.010 beside a 1 ms servo period), so a different value is said, not refused */
    if (iniFindDouble(ini, "CYCLE_TIME", "TRAJ", &x) == 0 && !(fabs(x * 1e9 - (double)period_ns) < 0.5)) {
        fprintf(stderr, "tp3planner: L_max note: [TRAJ]CYCLE_TIME = %.17g s is not the servo period %llu ns: not used\n",
                x, (unsigned long long)period_ns);
    }

    /* [TRAJ]PLANNER_TYPE and jerk, as initraj.cc */
    st = lmax_word(ini, "TRAJ", "PLANNER_TYPE", txt, r);
    if (st < 0) {
        return -1;
    }
    r->type_src = st ? "TRAJ.PLANNER_TYPE" : "stock-default(absent)";
    if (st) {
        long long type;
        if (!lmax_int(txt, &type)) {
            return lmax_refuse(r, "TRAJ", "PLANNER_TYPE", txt, "malformed-planner-type");
        }
        if (type != 0 && type != 1) {
            return lmax_refuse(r, "TRAJ", "PLANNER_TYPE", txt, "unsupported-planner-type");
        }
        r->planner_type = (int)type;
    }
    have_jt = lmax_real(ini, "TRAJ", "MAX_LINEAR_JERK", &jt, r);
    if (have_jt < 0) {
        return -1;
    }
    if (jt > LMAX_TRAJ_JERK) {
        jt = LMAX_TRAJ_JERK;
    }
    if (r->planner_type == 1 && jt < 1.0) {
        fprintf(stderr, "tp3planner: L_max note: [TRAJ]MAX_LINEAR_JERK = %.17g is below 1: planner_type 1 demoted to 0 (as task does)\n", jt);
        r->planner_type = 0;
        r->type_src = "demoted-from-1(TRAJ.MAX_LINEAR_JERK<1)";
    }

    /* [TRAJ]COORDINATES: the enabled axes (absent = X Y Z, as initraj.cc) */
    st = lmax_word(ini, "TRAJ", "COORDINATES", txt, r);
    if (st < 0) {
        return -1;
    }
    for (const char *p = st ? txt : "XYZ"; *p; p++) {
        const char *q = strchr(axn, *p >= 'a' && *p <= 'z' ? *p - 'a' + 'A' : *p);
        if (q) {
            mask |= 1u << (q - axn);
        }
    }
    if (!mask) {
        return lmax_refuse(r, "TRAJ", "COORDINATES", txt, "no-enabled-axis");
    }

    have_v = lmax_positive(ini, "TRAJ", "MAX_LINEAR_VELOCITY", &v, r);
    if (have_v < 0) {
        return -1;
    }
    if (have_v) {
        snprintf(r->V_src, sizeof r->V_src, "TRAJ.MAX_LINEAR_VELOCITY");
    }
    have_a = lmax_positive(ini, "TRAJ", "MAX_LINEAR_ACCELERATION", &a, r);
    if (have_a < 0) {
        return -1;
    }
    if (have_a) {
        snprintf(r->A_src, sizeof r->A_src, "TRAJ.MAX_LINEAR_ACCELERATION");
    }

    for (i = 0; i < TPN_NAX; i++) {
        double ratio = 0.0, axv = DEFAULT_AXIS_MAX_VELOCITY, axa = DEFAULT_AXIS_MAX_ACCELERATION, axj = DEFAULT_AXIS_MAX_JERK;
        int sv, sa;
        if (!(mask & (1u << i))) {
            continue;
        }
        snprintf(sec, sizeof sec, "AXIS_%c", axn[i]);
        if (lmax_real(ini, sec, "OFFSET_AV_RATIO", &ratio, r) < 0) {
            return -1;
        }
        if (ratio < 0.0 || ratio > LMAX_AV_RATIO_MAX) {
            fprintf(stderr, "tp3planner: L_max note: [%s]OFFSET_AV_RATIO = %.17g is outside [0, %g]: using %g (as task does)\n",
                    sec, ratio, LMAX_AV_RATIO_MAX, LMAX_AV_RATIO_REPLACE);
            ratio = LMAX_AV_RATIO_REPLACE;
        }
        sv = lmax_positive(ini, sec, "MAX_VELOCITY", &axv, r);
        if (sv < 0) {
            return -1;
        }
        sa = lmax_positive(ini, sec, "MAX_ACCELERATION", &axa, r);
        if (sa < 0 || lmax_real(ini, sec, "MAX_JERK", &axj, r) < 0) {
            return -1;
        }
        vel[i] = (1 - ratio) * axv;
        acc[i] = (1 - ratio) * axa;
        jerk[i] = axj;
        if (!have_v && vel[i] > v) {
            v = vel[i];
            snprintf(r->V_src, sizeof r->V_src, "max-axis:%s.MAX_VELOCITY%s,OFFSET_AV_RATIO=%.9g", sec, sv ? "" : "(stock-default)", ratio);
        }
        if (a == 0.0 || acc[i] < a) {
            a = acc[i];
            snprintf(r->A_src, sizeof r->A_src, "%s.MAX_ACCELERATION%s,OFFSET_AV_RATIO=%.9g", sec, sa ? "" : "(stock-default)", ratio);
        }
    }
    r->V = v;
    r->A = a;

    tp3_axis_limits(vel, acc, jerk, r->planner_type, T, &ax);
    r->J = a / (2.0 * fmax(T, 0.001));
    snprintf(r->J_src, sizeof r->J_src, "A/(2T)");
    for (i = 0; i < TPN_NAX; i++) {
        if ((mask & (1u << i)) && ax.jerk[i] < r->J) {
            r->J = ax.jerk[i];
            snprintf(r->J_src, sizeof r->J_src, "AXIS_%c.MAX_JERK", axn[i]);
        }
    }
    if (r->planner_type == 1 && jt > 0.0 && jt < r->J) {
        r->J = jt;
        snprintf(r->J_src, sizeof r->J_src, "%s", have_jt ? "TRAJ.MAX_LINEAR_JERK" : "stock-default(TRAJ.MAX_LINEAR_JERK=1e9)");
    }
    if (!(isfinite(r->J) && r->J > 0.0)) {
        snprintf(num, sizeof num, "%.17g", r->J);
        return lmax_refuse(r, "J", "", num, "unusable-result");
    }
    r->need = stop_need(r->V, r->A, r->J);
    if (!isfinite(r->need)) {
        snprintf(num, sizeof num, "%.17g", r->need);
        return lmax_refuse(r, "need", "", num, "unusable-result");
    }
    if (r->need / TP3_PUB_WINDOW > r->L_max) {
        r->L_max = r->need / TP3_PUB_WINDOW;
    }
    return 0;
}

/*  STEP 3b: the X3-mode need (PLAN.r5 (1) form (b): pub_end >= xmax + G), used only while the gate (2) (i)-(iv') holds (map M5).
 * The gate reads shared words and writes only *g: no side effect, so with the gate closed deadline is the v9 deadline byte for byte.
 * Read order (2)(iv)(c): rt_drive, K1 (acquire) -> the bits -> K2, prod, then the map pair (seqlock), then x1_done last; K1, vmap_c and x1_done
 * only grow inside an epoch, so each later read makes the lead smaller (the safe side). Any failed clause: the old need (fail closed) */
/* N_lead = tp3_x3_live_nlead(servo period, TP3_X1_RATE_DEFAULT) (tp3_live_lead.h): the sealed, not consumed entries must outlast one planner
 * wake and one servo period. The historical 78 was never reached under the producer's cap. The period is the planner's own, read once at start-up */
enum { X3G_PASS = 0, X3G_OFF, X3G_DRIVE, X3G_EPOCH, X3G_CARRIER, X3G_MAP, X3G_BASE, X3G_LEAD, X3G_N };   /* the clause that failed: OFF / DRIVE (i), EPOCH (ii), CARRIER (iii), MAP / BASE / LEAD (iv') */
static const char *const x3g_name[X3G_N] = { "pass", "i-off", "i-drive", "ii-epoch", "iii-carrier", "iv-map", "iv-base", "iv-lead" };
typedef struct { int code; int mlog; uint64_t rd, k1, vc, vv, xd; double xmax; } x3_gate;   /* mlog 1: vc / vv / xd read after the decision, for the log only */
/*  (Line C ): the gate's per-clause counts over every deadline call that reached it, need_X3 used, and the lead vmap_v - x1_done + 1 on pass
 * (min / max); written only by deadline (the main thread), printed once at exit by the main thread after the loop */
static uint64_t x3c_n[X3G_N], x3c_used, x3c_lmin, x3c_lmax;
static uint64_t x3_period_ns;           /* servo period, written once before the loop; 0 = unknown, the lead clause stays closed */

static uint64_t x3_nlead(void)
{
    return tp3_x3_live_nlead(x3_period_ns, TP3_X1_RATE_DEFAULT);
}

/* the decision (b530dc24f7's x3_gate_read, unchanged but its name) */
static void x3_gate_decide(double rs, x3_gate *g)
{
    memset(g, 0, sizeof *g);
    g->xmax = NAN;
    g->code = X3G_OFF;
    if (!shm || !segc) {
        return;
    }
    uint64_t rd = atomic_load_explicit(&shm->rt_drive, memory_order_acquire);
    g->rd = rd;
    if (!(rd & 1u)) {
        return;                         /* (i) x3_drive = 0: RT never writes the word */
    }
    g->code = X3G_DRIVE;
    if (!(rd & 2u) || (rd & 4u)) {
        return;                         /* (i) not stream-driven, or stream_hold */
    }
    g->code = X3G_EPOCH;
    if ((rd >> 16) != (epoch & 0xFFFFFFFFFFFFull)) {
        return;                         /* (ii) */
    }
    uint64_t k1 = atomic_load_explicit(&segc->steps.xend_key, memory_order_acquire);
    uint64_t xb = atomic_load_explicit(&segc->steps.xend_bits, memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    uint64_t k2 = atomic_load_explicit(&segc->steps.xend_key, memory_order_relaxed);
    uint64_t prod = atomic_load_explicit(&segc->steps.prod, memory_order_acquire);
    double x;
    memcpy(&x, &xb, sizeof x);
    g->k1 = k1;
    g->xmax = x;
    g->code = X3G_CARRIER;
    if (k1 != k2 || k1 == 0u || k1 <= x3_p0 || k1 > prod || !isfinite(x) || !(x > rs)) {
        return;                         /* (iii) CARRIER (4); the xe clause is deleted (F2(e), the gen-bump argument of PLAN.r5 (2)(iii)) */
    }
    uint64_t q1 = atomic_load_explicit(&segc->steps.vmap_seq, memory_order_acquire);
    uint64_t vc = atomic_load_explicit(&segc->steps.vmap_c, memory_order_relaxed);
    uint64_t vv = atomic_load_explicit(&segc->steps.vmap_v, memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    uint64_t q2 = atomic_load_explicit(&segc->steps.vmap_seq, memory_order_relaxed);
    uint64_t xd = atomic_load_explicit(&shm->x1_done, memory_order_acquire);
    g->vc = vc;
    g->vv = vv;
    g->xd = xd;
    g->code = X3G_MAP;
    if (q1 != q2 || (q1 & 1u) || vc > k1) {
        return;                         /* (iv') a torn or odd map, or a sealed entry beyond K1 */
    }
    g->code = X3G_BASE;
    if (xd == 0u || xd < x3_v0) {
        return;                         /* (iv') F2(d): x1_done from before the epoch */
    }
    g->code = X3G_LEAD;
    const uint64_t n_lead = x3_nlead();
    if (n_lead == 0u || vv < xd - 1u || vv - (xd - 1u) < n_lead) {      /* xd >= 1 (iv-base): ordered subtractions, no wrap */
        return;                         /* (iv') sealed, not completed: vmap_v - x1_done + 1 < N_lead */
    }
    g->code = X3G_PASS;
}

/*  (Line C ): the snapshot always carries vmap_c / vmap_v / x1_done. If (i), (ii) or (iii) failed, the decision returned before the map:
 * the three words are then read here, AFTER the decision and for the log only (mlog = 1); no clause reads them, so the decision is x3_gate_decide's.
 * Loads only, no store but *g: no side effect */
static void x3_gate_read(double rs, x3_gate *g)
{
    x3_gate_decide(rs, g);
    if (shm && segc && (g->code == X3G_OFF || g->code == X3G_DRIVE || g->code == X3G_EPOCH || g->code == X3G_CARRIER)) {
        g->vc = atomic_load_explicit(&segc->steps.vmap_c, memory_order_acquire);
        g->vv = atomic_load_explicit(&segc->steps.vmap_v, memory_order_acquire);
        g->xd = atomic_load_explicit(&shm->x1_done, memory_order_acquire);
        g->mlog = 1;
    }
}

/* 1 and *nx = xmax - rs + G if the gate passes; else 0 and *nx = NaN. G = TP3_PUB_FLOOR [design, ruled ]: the old need's floor term; the travel in the latency
 * is in the lead (W), the stop growth in xmax. : *g is the snapshot that decided, the one the log prints (no second read) */
static int x3_need_ok(double rs, double *nx, x3_gate *g)
{
    x3_gate_read(rs, g);
    *nx = NAN;
    if (g->code != X3G_PASS) {
        return 0;
    }
    double v = g->xmax - rs + TP3_PUB_FLOOR;
    if (!(isfinite(v) && v > 0.0)) {
        return 0;
    }
    *nx = v;
    return 1;
}

/* RT close to the end of what is published and no successor yet: release
 * half of the held rest, and at the last all of it with a stop */
static void deadline(void)
{
    if (!pend.active || nout > 0) {
        return;
    }
    if (gw_on && gw_open_mode()) {
        if (ring_dry()) {
            if (rnx.on) {               /* first the rest of the run (run_pump), then the held line like any other */
                rnx.last = rnx.still = 1;
                return;
            }
            fb_rec g = { 0 };
            fallbacks++;
            if (plpins) {
                hal_set_si32(plpins->fallbacks, (rtapi_s32)fallbacks);
            }
            g.n = fallbacks;
            g.iseq = pend.r.iseq;
            g.s = s;
            g.rest = pend.bm.geom.L - pend.pub_u;
            g.len = pend.bm.geom.L;
            logq_put(&g);
            emit_interior(pend.bm.geom.L, 1, 1);
            pend.active = 0;
        }
        return;
    }
    uint64_t bs, bv, w1, e1, q1, q2;
    int n;
    for (n = 0; n < 4; n++) {           /* (epoch, section, s, v) under RT's MONOTONIC frame sequence word (stock head / tail seqlock): even = stable, odd = RT is writing; RT brackets every frame store (reset, section change, every ordinary tick) with it and never resets it, so a frame is accepted only when ONE published state is read: (E, 0, old s, new v) cannot pass */
        q1 = __atomic_load_n(&shm->reserved_od287[TP3_SEGI_FRAMESEQ], __ATOMIC_ACQUIRE);
        if (q1 & 1u) {
            continue;
        }
        e1 = atomic_load_explicit(&shm->rt_epoch, memory_order_relaxed);
        w1 = atomic_load_explicit(&shm->rt_sec_w, memory_order_relaxed);
        bs = atomic_load_explicit(&shm->rt_s_bits, memory_order_relaxed);
        bv = atomic_load_explicit(&shm->rt_v_bits, memory_order_relaxed);
        atomic_thread_fence(memory_order_acquire);
        q2 = __atomic_load_n(&shm->reserved_od287[TP3_SEGI_FRAMESEQ], __ATOMIC_RELAXED);
        if (q2 == q1 && !(w1 & 1u)) {   /* the odd section word is RT's generation window: the planner samples nothing in it */
            break;
        }
    }
    if (n == 4) {
        return;                         /* torn four times: skip this pass */
    }
    if (e1 != epoch) {
        return;                         /* the sample is of another RT epoch than the planner's offset table (a reset is under way, or the planner has not seen it yet): never apply this table to it */
    }
    uint64_t rsec = w1 >> 1;
    if (rsec > sec_ord || sec_ord - rsec >= NRECENT) {
        return;                         /* older than the offset ring (or not ours) */
    }
    double rs, rv;                      /* rs: local to RT's section */
    memcpy(&rs, &bs, sizeof(rs));
    memcpy(&rv, &bv, sizeof(rv));
    const double rs_f = sec_off[rsec % NRECENT] + rs;
    const double end = pub_way + pub_s1, ahead = rsec == sec_ord ? end - rs : (sec_off[sec_ord % NRECENT] + end) - rs_f;     /* nothing waits in the outbox here: end = the end of what is published */
    double A = pend.bm.lim.A, J = pend.bm.lim.J;
    int i;
    for (i = 0; i < nrecent; i++) {
        int k = (recent_head + i) % NRECENT;
        if (recent[k].s1 > rs_f) {
            A = fmin(A, recent[k].A);
            J = fmin(J, recent[k].J);
        }
    }
    double need = stop_need(rv, A, J);
    double nx;
    x3_gate g3;                         /* the snapshot that decided; the log below prints it */
    int x3ok = x3_need_ok(rs, &nx, &g3);
    if (x3ok) {
        need = nx;                      /* STEP 3b: need_X3 only while the gate holds; else the old need, unchanged */
    }
    if (g3.code >= 0 && g3.code < X3G_N) {      /* counts only (static, read at exit); nothing below reads them */
        x3c_n[g3.code]++;
    }
    if (x3ok) {
        x3c_used++;
    }
    if (g3.code == X3G_PASS) {
        uint64_t ld = g3.vv - (g3.xd - 1u);     /* >= N_lead >= 1 on pass: no wrap */
        if (x3c_n[X3G_PASS] == 1u || ld < x3c_lmin) {
            x3c_lmin = ld;
        }
        if (x3c_n[X3G_PASS] == 1u || ld > x3c_lmax) {
            x3c_lmax = ld;
        }
    }
    if (ahead > need) {
        return;
    }
    if (rv == 0.0 && elapsed(&pend.since) < TP3_PUB_GRACE) {
        return;                 /* at rest anyway: wait a moment for the next move */
    }
    /* release half of the rest while it is not tiny, so the next move can
     * still blend with the other half; then the rest with a stop */
    double rest = pend.bm.geom.L - pend.pub_u;
    /* from here on the cut depends on RT's timing: the starvation fallback. One message and one count per firing
     * [proposed definition: a firing is each call that reaches this point, i.e. each release the old deadline made] */
    fallbacks++;
    if (plpins) {
        hal_set_si32(plpins->fallbacks, (rtapi_s32)fallbacks);
    }
    int half = rest > 1e-6 * (1.0 + pend.bm.geom.L) && rest > 1e-9 * 64.0;
    {                                   /* a record into the ring, printed by the logger thread */
        fb_rec q;
        q.n = fallbacks;
        q.iseq = pend.r.iseq;
        q.rs = rs;
        q.rv = rv;
        q.s = s;
        q.need = need;
        q.rest = rest;
        q.len = pend.bm.geom.L;
        q.half = half;
        q.code = 0;
        logq_put(&q);
        if (!x3ok) {                    /* the exact operands of a legacy release */
            fb_rec y = { 0 };
            y.n = fallbacks;
            y.rs = A;
            y.rv = J;
            y.code = LM_X3AJ;
            logq_put(&y);
        }
        if (g3.code != X3G_OFF) {       /* x3_drive = 1 only: with x3_drive = 0 the log is the v9 log. : g3 is the deciding snapshot */
            fb_rec x;
            x.n = fallbacks;
            x.iseq = pend.r.iseq;
            x.rs = g3.xmax - rs;
            x.rv = (double)(int64_t)(g3.vv + 1u - g3.xd);
            x.s = (double)(int64_t)(g3.k1 - g3.vc);
            x.need = stop_need(rv, A, J);
            x.rest = need;
            x.len = (double)g3.code;
            x.half = x3ok;
            x.code = LM_X3G;
            logq_put(&x);
            fb_rec m;                   /* the raw map words of the same snapshot (counts < 2^53: exact as doubles), whatever the clause */
            m.n = fallbacks;
            m.iseq = g3.xd;
            m.rs = (double)g3.vc;
            m.rv = (double)g3.vv;
            m.s = (double)g3.k1;
            m.need = 0.0;
            m.rest = 0.0;
            m.len = 0.0;
            m.half = g3.mlog;
            m.code = LM_X3M;
            logq_put(&m);
        }
    }
    if (half) {
        emit_interior(pend.pub_u + 0.5 * rest, 0, 0);
    } else {
        emit_interior(pend.bm.geom.L, 1, 1);
        pend.active = 0;
    }
}

/* the need gate's counts and the legacy selections of the run, printed at every healthy exit, also with 0 calls */
static void x3_exit_report(void)
{
    uint64_t n = 0;
    int k;
    for (k = 0; k < X3G_N; k++) {
        n += x3c_n[k];
    }
    fprintf(stderr, "tp3planner: need gate in this run: calls %llu, pass %llu, i-off %llu, i-drive %llu, ii-epoch %llu, iii-carrier %llu, iv-map %llu, iv-base %llu,"
            " iv-lead %llu; need_X3 used %llu; lead vmap_v - x1_done + 1 on pass min %llu max %llu (live_horizon; both 0 if pass 0)\n",
            (unsigned long long)n, (unsigned long long)x3c_n[X3G_PASS], (unsigned long long)x3c_n[X3G_OFF], (unsigned long long)x3c_n[X3G_DRIVE],
            (unsigned long long)x3c_n[X3G_EPOCH], (unsigned long long)x3c_n[X3G_CARRIER], (unsigned long long)x3c_n[X3G_MAP],
            (unsigned long long)x3c_n[X3G_BASE], (unsigned long long)x3c_n[X3G_LEAD], (unsigned long long)x3c_used,
            (unsigned long long)x3c_lmin, (unsigned long long)x3c_lmax);
    fprintf(stderr, "tp3planner: legacy stop_need selections in this run: %llu\n", (unsigned long long)(n - x3c_used));
}

/* the end-of-path fence.  e is RT's end_iseq word, loaded by the
 * caller with acquire right before this call; cons / prod are loaded here, after e.  When the planner holds
 * the last move of the epoch (iseq + 1 == e == prod == cons) and nothing waits in the outbox, the rest of
 * the held move is published with the stop deadline's last release makes, without a fallback count. */
static void end_of_path(uint64_t e)
{
    if (!pend.active || nout > 0 || e == 0) {
        return;
    }
    uint64_t cons = atomic_load_explicit(&shm->intake.cons, memory_order_relaxed);
    uint64_t prod = atomic_load_explicit(&shm->intake.prod, memory_order_acquire);
    if (cons == prod && prod == e && pend.r.iseq + 1 == e && pend.r.epoch == epoch
        && atomic_load_explicit(&shm->rt_epoch, memory_order_acquire) == epoch) {
        if (rnx.on) {                   /* as above */
            rnx.last = rnx.still = 1;
            return;
        }
        emit_interior(pend.bm.geom.L, 1, 1);
        pend.active = 0;
    }
}

/* the end_iseq word in Seg-I's RT line (DESIGN r3 section 2.2): RT release-stores it after the last move's prod;
 * acquire here, so that a seen fence k implies prod >= k for the loads in end_of_path */
static uint64_t end_iseq_load(void)
{
    return atomic_load_explicit(&shm->end_iseq, memory_order_acquire);
}

/* a record of the intake as tp3_must_stop wants it; 0 = it is not a move of a thread */
static int thread_move(const tp3_intake *r, tp3_bmove *m)
{
    memset(m, 0, sizeof *m);
    m->canon_type = r->canon_type;
    m->term_cond = r->term_cond;
    m->atspeed = r->atspeed;
    m->sync = r->sync;
    m->spindle = r->spindle;
    m->reach = HUGE_VAL;
    m->ang_tolerance = ang_tol(r);
    m->vthread = r->vel;
    if (r->epoch != epoch || r->kind != TP3_IN_LINE || r->sync != TC_SYNC_POSITION || tpnLineInit(&m->geom, &r->start, &r->end) != 0 || move_limits(r, &m->geom, &m->lim, &m->lim2) != 0) {
        return 0;
    }
    m->vreq = m->lim.V;
    return 1;
}

/* can the move at the head of the intake (record cons) be planned? The corners of a thread depend on those behind them (thread_join): thr = this move and the next ones, up to the end of the thread or its next stop, at most as many as
 * realtime looks ahead (a move and its corner are two regions at least). 1 = yes; 0 = those moves have not come yet. The tool stands until the whole thread is here, so this move can wait for them, but not when
 * the end of the path is said, nor longer than TP3_PUB_GRACE (as deadline) */
static int thread_ahead(const tp3_intake_ring *in, uint64_t cons, uint64_t prod)
{
    static struct timespec since;
    static uint64_t seen;
    const tp3_intake *was = &in->slot[cons % TP3_INTAKE_SLOTS];
    tp3_bmove a, b;
    int n;
    thr.n = 0;
    if (!pend.active || pend.r.kind != TP3_IN_LINE || pend.r.sync != TC_SYNC_POSITION || !thread_move(was, &a)) {
        return 1;
    }
    thr.m[thr.n++] = a;
    for (n = 1; n <= TP3_MAX_REGIONS / 2 && cons + (uint64_t)n < prod; n++) {
        const tp3_intake *q = &in->slot[(cons + (uint64_t)n) % TP3_INTAKE_SLOTS];
        tp3_bmove *l = &thr.m[thr.n - 1];
        if (!thread_move(q, &b) || tp3_must_stop(&a, &b)) {
            return 1;
        }
        if (tp3_straight_join(&a, &b) && same_lim(&a.lim, &b.lim) && q->vel == was->vel && q->uu_per_rev == was->uu_per_rev) {      /* the run will grow (arrive) */
            l->geom.L += b.geom.L;
            l->geom.p1 = b.geom.p1;
        } else {
            thr.m[thr.n++] = b;
        }
        was = q;
        a = b;
    }
    if (n > TP3_MAX_REGIONS / 2 || end_iseq_load() == prod) {
        return 1;
    }
    if (prod != seen) {
        seen = prod;
        clock_gettime(CLOCK_MONOTONIC, &since);
    }
    return elapsed(&since) >= TP3_PUB_GRACE;
}

/* a record of the intake as tp3_must_stop wants it, a line or an arc; 0 = it has no length */
static int stop_move(const tp3_intake *r, tp3_bmove *m)
{
    memset(m, 0, sizeof *m);
    m->canon_type = r->canon_type;
    m->term_cond = r->term_cond;
    m->atspeed = r->atspeed;
    m->sync = r->sync;
    m->spindle = r->spindle;
    return (r->kind == TP3_IN_ARC ? tpnArcInit(&m->geom, &r->start, &r->end, &r->center, &r->normal, r->turn) : tpnLineInit(&m->geom, &r->start, &r->end)) == 0;
}

/* FEED PER REVOLUTION IN REALTIME. A straight cut that stands alone between two exact stops (roughing, facing, a groove) follows the spindle in every servo cycle: realtime plays it itself, as it does a thread (tp3_piece_own), and what follows the
 * spindle is its speed, not its place. Steps made ahead would need the speed the spindle has 40 ms from now. A cut that runs into its neighbour (a contour) stays steps. 1 = it is such a cut, 0 = it is not, -1 = the move behind it has not come yet:
 * the tool stands in front of the cut, so it can wait for that, but not when the end of the path is said, nor longer than TP3_PUB_GRACE (as thread_ahead) */
static int rev_alone(const tp3_intake_ring *in, uint64_t cons, uint64_t prod, const tp3_intake *r)
{
    static struct timespec since;
    static uint64_t seen = ~0ull;
    const tp3_intake *q = &in->slot[(cons + 1u) % TP3_INTAKE_SLOTS];
    tp3_bmove a, b;

    if (!(r->canon_type & TP3_CT_PER_REV) || r->kind != TP3_IN_LINE || r->sync || kins_on || r->start.a != r->end.a || r->start.b != r->end.b || r->start.c != r->end.c
            || r->start.u != r->end.u || r->start.v != r->end.v || r->start.w != r->end.w || !stop_move(r, &a)) {
        return 0;
    }
    a.sync = pend.active && pend.bm.sync == TP3_SYNC_VELOCITY ? TP3_SYNC_VELOCITY : 0;      /* such a cut in front of it: what counts is the corner or the word between them, as at the end of that one, not the mark */
    if (pend.active ? !tp3_must_stop(&pend.bm, &a) : rnx.on) {
        return 0;
    }
    a.sync = 0;
    if (cons + 1u != prod) {
        return q->epoch != r->epoch || (stop_move(q, &b) && tp3_must_stop(&a, &b));
    }
    if (end_iseq_load() == prod) {
        return 1;
    }
    if (seen != cons) {
        seen = cons;
        clock_gettime(CLOCK_MONOTONIC, &since);
    }
    return elapsed(&since) >= TP3_PUB_GRACE ? 0 : -1;
}

/* a feed line of the intake as run_fits wants it; 0 = it has no length */
static int run_move(const tp3_intake *r, tp3_bmove *m)
{
    memset(m, 0, sizeof *m);
    m->canon_type = r->canon_type;
    m->term_cond = r->term_cond;
    m->atspeed = r->atspeed;
    m->sync = r->sync;
    m->spindle = r->spindle;
    m->tolerance = r->term_cond == TP3_TERM_DISTANCE ? 0.0 : r->tolerance;
    m->reach = r->term_cond == TP3_TERM_DISTANCE ? r->tolerance : HUGE_VAL;
    m->ang_tolerance = ang_tol(r);
    m->vreq = r->vel;
    if (tpnLineInit(&m->geom, &r->start, &r->end) != 0) {
        return 0;
    }
    if (r->sync == 0) {
        double way;
        (void)rp_leg_group(r->kind, &r->start, &r->end, tp3_way_turn, &way);
        whole_way(&m->geom);
        m->vreq = fmin(r->vel * way, TP3_V_MAX);
    }
    return 1;
}

/* does a run of short lines begin with the held line and the move at the head of the intake (record cons)? Only when TP3_RUN_LEAST lines follow each other, and only the lines decide it.
 * 1 = known, rnx.ahead says it; 0 = those moves have not come yet. The move waits for them, but not when the end of the path is said, nor longer than TP3_PUB_GRACE after the held line came */
static int run_ahead(const tp3_intake_ring *in, uint64_t cons, uint64_t prod)
{
    const tp3_intake *was = &pend.r;
    tp3_bmove a, b;
    int n, late = 0;
    rnx.ahead = 0;
    if (!short_lines || !gw_on || !gw_open_mode() || rnx.on || !pend.active || pend.stop || pend.r.kind != TP3_IN_LINE || pend.bm.geom.type != TPN_LINE) {
        return 1;
    }
    a = pend.bm;
    for (n = 0; n < TP3_RUN_LEAST - 1 && cons + (uint64_t)n < prod; n++) {
        const tp3_intake *q = &in->slot[(cons + (uint64_t)n) % TP3_INTAKE_SLOTS];
        if (q->epoch != epoch || q->kind != TP3_IN_LINE || !run_move(q, &b) || !run_fits(&a, was, &b, q)) {
            return 1;
        }
        if (n == 0) {
            tpn_axlim ax;
            axis_limits(q, &ax);
            late = !run_worth(&a, a.geom.L - held_from(), &b, &ax, fmin(run_want(&a, was), tp3_ovr_mul(b.vreq, fmax(1.0, q->max_feed_scale))));
        } else if (n == 1 && late) {
            /* the first corner is easy, the one behind it is not (a long line that runs straight into short ones): the run begins with the held line all the same, which has room for the start of
             * the curve; one line later it would begin in the middle of a short line */
            tpn_axlim ax;
            axis_limits(q, &ax);
            if (!run_worth(&a, a.geom.L, &b, &ax, fmin(run_want(&a, was), tp3_ovr_mul(b.vreq, fmax(1.0, q->max_feed_scale))))) {
                return 1;
            }
        }
        if (n < TP3_RUN_LEAST - 2 && run_ends(&b, q)) {
            return 1;           /* the run would end on this line: too few */
        }
        a = b;
        was = q;
    }
    if (n == TP3_RUN_LEAST - 1) {
        rnx.ahead = 1;
        return 1;
    }
    if (end_iseq_load() == prod) {
        return 1;
    }
    return elapsed(&pend.since) >= TP3_PUB_GRACE || (gw_open.on && tp3_prod_dry());    /* the held line waits no longer than before a stop (ring_dry), the machine never */
}

/* print the reason the log stopped, once (whoever gets here first): the logger thread while it runs, else the exit path; never the loop */
static void plog_report(void)
{
    if (!atomic_load_explicit(&plq_why_set, memory_order_acquire) || atomic_exchange_explicit(&plq_reported, 1, memory_order_acq_rel)) {
        return;
    }
    int why = atomic_load_explicit(&plq_why, memory_order_relaxed), err = atomic_load_explicit(&plq_errno, memory_order_relaxed);
    unsigned long long at = (unsigned long long)atomic_load_explicit(&plq_at, memory_order_relaxed);
    switch (why) {
    case PLOG_FULL:
        fprintf(stderr, "tp3planner: TP3_PUBLOG writer is %d records behind (stalled target?); log stopped before chunk %llu, the planner goes on\n",
                PUBLOG_RECS, at);
        break;
    case PLOG_WRITE:
        fprintf(stderr, "tp3planner: TP3_PUBLOG write failed (%s); log stopped at chunk %llu, the planner goes on\n", strerror(err), at);
        break;
    case PLOG_CLOSE:
        fprintf(stderr, "tp3planner: TP3_PUBLOG close failed (%s); the end of the log may be lost\n", strerror(err));
        break;
    default:
        fprintf(stderr, "tp3planner: TP3_PUBLOG stopped (reason %d)\n", why);
        break;
    }
}

/* the logger of the starvation fallbacks; and of the messages of the planning path and the reason a log stopped. It alone prints them
 * while it runs. Ends when the ring is empty and fbq_stop is set */
static void *fallback_logger(void *arg)
{
    (void)arg;
    for (;;) {
        uint64_t c = atomic_load_explicit(&fbq_cons, memory_order_relaxed);
        uint64_t p = atomic_load_explicit(&fbq_prod, memory_order_acquire);
        plog_report();
        if (c == p) {
            if (atomic_load_explicit(&fbq_stop, memory_order_acquire) && c == atomic_load_explicit(&fbq_prod, memory_order_acquire)) {
                break;
            }
            struct timespec ts = { 0, 1000000L };
            nanosleep(&ts, 0);
            continue;
        }
        const fb_rec *q = &fbq[c % FBQ_RECS];
        unsigned long long iseq = (unsigned long long)q->iseq;
        switch (q->code) {
        case 0:
            fprintf(stderr, "tp3planner: the known path runs out (%llu), so the last move is given out before the next line is there. For a report: at %.9g with %.9g, given out to %.9g (needed %.9g), move %llu, %.9g of %.9g left: %s\n",
                    (unsigned long long)q->n, q->rs, q->rv, q->s, q->need, iseq, q->rest, q->len,
                    q->half ? "half of the rest given out" : "the rest given out with a stop");
            break;
        case LM_EMPTY:
            fprintf(stderr, "tp3planner: the last piece of move %llu is too short, the path cannot go on behind it\n", iseq);
            break;
        case LM_TURNS:
            fprintf(stderr, "tp3planner: move %llu: its arc of %g rad would become %g rad from the point where it begins\n", iseq, q->rs, q->rv);
            break;
        case LM_UNSUP:
            fprintf(stderr, "tp3planner: move %llu refused: this planner cannot run kind %d\n", iseq, (int)q->rs);
            break;
        case LM_P45:
            fprintf(stderr, "tp3planner: move %llu refused: the path does not join up there (%.0f: 1 blend ends, 2 position, 4 direction, 8 curvature, 16 order), %.17g along the path\n", iseq, q->rs, q->rv);
            break;
        case LM_ZERO:
            fprintf(stderr, "tp3planner: move %llu refused: no line or arc of the programmed form can be made of it\n", iseq);
            break;
        case LM_RUN:
            fprintf(stderr, "tp3planner: move %llu refused: no curve over the short lines from %.6g mm of the group on (length %.6g mm, %.3g of the tolerance, code %.0f)\n", iseq, q->rs, q->rv, q->s, q->need);
            break;
        case LM_ANGLE:
            fprintf(stderr, "tp3planner: before move %llu the machine stops: a turning axis changes its speed at this corner and no tolerance is given for it. G64 E (degrees), or [RS274NGC]G64_DEFAULT_ANGULAR_TOLERANCE in the machine file, lets it run through (said once)\n", iseq);
            break;
        case LM_KINS:
            if (q->rs == 1.0) {
                fprintf(stderr, "tp3planner: the joints of this machine are not simply its axes, or one has a lower limit than its axis: the planner keeps the limits of the joints along the path too\n");
            } else if (q->rs == 3.0) {
                fprintf(stderr, "tp3planner: move %llu: the joints allow only %.3g of %.3g units/s on it: the path leads close past a pole of the kinematics (said once)\n", iseq, q->rv, q->s);
            } else if (q->rs == 4.0) {
                fprintf(stderr, "tp3planner: move %llu refused: the joints allow only %.3g of %.3g units/s on it: the path leads close past a pole of the kinematics, or a joint has a very low limit; [TP3]POLE = refuse does not let it creep\n", iseq, q->rv, q->s);
            } else if (q->rs == 2.0) {
                fprintf(stderr, "tp3planner: move %llu refused: the kinematics have no answer somewhere on it, or a joint would have to jump (the path leads through a pole of the kinematics, or an axis turns more than a thousand times on it)\n", iseq);
            } else {
                fprintf(stderr, "tp3planner: move %llu refused: on this machine the joints are not simply the axes, and their limits cannot be kept: %s\n", iseq, kins_why);
            }
            break;
        case LM_PILOT:
            fprintf(stderr, "tp3planner: -g pilot: move %llu (chunk %.0f) refused: %s; no cell is published, the limits are unchanged\n", iseq, q->rv,
                    tp3g_intake_why((int)q->rs));
            break;
        case LM_PRODAB:
            fprintf(stderr, "tp3planner: -g pilot: the section of move %llu ended short (reason %d, entries built %.0f, stream rows %.0f, generator code %d)\n", iseq,
                    (int)q->rs, q->rv, q->s, (int)q->need);
            break;
        case LM_GWIRE: {                /* (-G) */
            int k = (int)q->rs, pk = (int)q->rest;      /* q->rest = piece kind + 1 of the refused chunk (0 = no chunk), q->len = its band-2 region mask */
            static const char *const pk_name[] = { "NONE", "LINE", "ARC", "BLEND", "TAP", "REFUSED" };   /* by TP3_PIECE_* */
            fprintf(stderr, "tp3planner: move %llu refused (piece %.0f): %s. The axes stop on the path. "
                    "For a report: code %.0f %s, detail %.0f, kind %s, regions 0x%02x\n",
                    iseq, q->need, k > 0 && k < GW_R_N ? gw_text[k] : "?", q->rv, gw_code_text(k, (int)q->rv), q->s,
                    pk <= 0 ? "no chunk" : pk <= 6 ? pk_name[pk - 1] : "?", (unsigned)q->len);
            break;
        }
        case LM_GEPOCH: {               /* (-G): the gw_epoch line; the record is copied, then its serial re-read: a changed serial is said, never hidden */
            gwd_rec g = gwd[q->iseq % GWD_RECS];
            atomic_thread_fence(memory_order_acquire);
            int stable = g.serial == q->iseq && gwd[q->iseq % GWD_RECS].serial == q->iseq;
            fprintf(stderr, "tp3planner: -G: TP3_LOG epoch site tp3planner.c:gw_epoch %s branch %s mask 0x%04x epoch %llu s_base %016llx last_job %#llx cfg %llu iseq %llu "
                    "end_bits %016llx receipt_target %llu closed %llu posted %llu dropped %llu dropped_total %llu stale_total %llu rt_s %016llx t_ns %llu\n",
                    stable ? "stable" : "UNSTABLE (record overwritten before print)",
                    g.branch == 1 ? "receipt" : g.branch == 2 ? "fresh start" : g.branch == 3 ? "refused (-n), hook closed" : g.branch == 0 ? "-n, no section posted yet" : "?",
                    (unsigned)g.mask, (unsigned long long)g.e, (unsigned long long)g.sbase, (unsigned long long)g.sid, (unsigned long long)g.cfg,
                    (unsigned long long)g.iseq, (unsigned long long)g.end_bits, (unsigned long long)g.target, (unsigned long long)g.nclosed,
                    (unsigned long long)g.npost, (unsigned long long)g.drop, (unsigned long long)g.ndrop, (unsigned long long)g.nstale,
                    (unsigned long long)g.rt_s, (unsigned long long)g.t_ns);
            break;
        }
        case LM_GPRODAB: {              /* (-G) */
            const long long packed = (long long)q->need, why = (packed + 2048) / 4096;
            fprintf(stderr, "tp3planner: -G: the section job of move %llu ended short (reason %d, entries built %.0f, stream rows %.0f, generator code %lld, stop sub-reason %lld)\n", iseq,
                    (int)q->rs, q->rv, q->s, packed - 4096 * why, why);
            break;
        }
        case LM_LIMITS:
            fprintf(stderr, "tp3planner: move %llu refused: its feed or its limits are out of range (speed %g, acceleration %g, jerk %g)\n", iseq, q->rs, q->rv, q->s);
            break;
        case LM_X3G: {                  /* STEP 3b; the columns after the failed clause are 0 / nan (not read) */
            int k = (int)q->len;
            fprintf(stderr, "tp3planner: need gate %llu: move %llu gate %s, need used %s %.9g (old %.9g), xmax - rs %.9g, lead vmap_v - x1_done + 1 %.0f (N_lead %u), K1 - vmap_c %.0f\n",
                    (unsigned long long)q->n, iseq, k >= 0 && k < X3G_N ? x3g_name[k] : "?", q->half ? "X3" : "old", q->rest, q->need, q->rs, q->rv,
                    (unsigned)x3_nlead(), q->s);
            break;
        }
        case LM_P46:                    /* the staged chunk failed the checker's certificate and was not published */
            fprintf(stderr, "tp3planner: piece %.0f of move %llu refused: its limits could not be confirmed (%s %.0f, axis %.0f). The axes stop before it\n", q->need, iseq,
                    q->rs == (double)TP3G_CERT_BAND2 ? "second band" : "region", q->rv, q->s);
            break;
        case LM_X3AJ:
            fprintf(stderr, "tp3planner: legacy release %llu operands: stop_need A=%.17g J=%.17g\n", (unsigned long long)q->n, q->rs, q->rv);
            break;
        case LM_LINE:
            fputs(fbq_text[c % FBQ_RECS], stderr);
            break;
        case LM_X3M:                    /* printed whatever the clause; K1 is 0 when (i) / (ii) failed (not read) */
            fprintf(stderr, "tp3planner: need gate %llu map: vmap_c %.0f vmap_v %.0f x1_done %llu K1 %.0f (%s)\n", (unsigned long long)q->n, q->rs, q->rv, iseq, q->s,
                    q->half ? "map read after the decision, log only" : "map read by the gate");
            break;
        default:
            fprintf(stderr, "tp3planner: loop message %d, move %llu\n", q->code, iseq);
            break;
        }
        atomic_fetch_add_explicit(q->code ? &lmq_logged : &fbq_logged, 1, memory_order_relaxed);
        atomic_store_explicit(&fbq_cons, c + 1, memory_order_release);
    }
    atomic_store_explicit(&fbq_done, 1, memory_order_release);
    return 0;
}

/* the writer of the TP3_PUBLOG ring; after the header it alone touches the file. It ends when the ring is empty and plq_stop is set */
static void *publog_writer(void *arg)
{
    (void)arg;
    for (;;) {
        uint64_t c = atomic_load_explicit(&plq_cons, memory_order_relaxed);
        uint64_t p = atomic_load_explicit(&plq_prod, memory_order_acquire);
        if (c == p) {
            /* the planner stores plq_prod before it sets plq_stop and queues nothing after: seeing the stop, a second load of prod is final */
            if (atomic_load_explicit(&plq_stop, memory_order_acquire) && c == atomic_load_explicit(&plq_prod, memory_order_acquire)) {
                break;
            }
            struct timespec ts = { 0, 1000000L };
            nanosleep(&ts, 0);
            continue;
        }
        publog_rec *q = &plq[c % PUBLOG_RECS];
        if (fwrite(&q->ns, sizeof q->ns, 1, publog) != 1 || fwrite(&q->c, sizeof q->c, 1, publog) != 1) {
            /* a size limit gives a short write: the file may end in a torn record; the reason is the pin and the logger's line */
            plog_stop(PLOG_WRITE, q->c.seq, errno, 0);
            break;
        }
        atomic_store_explicit(&plq_cons, c + 1, memory_order_release);
    }
    if (fclose(publog) != 0) {
        plog_stop(PLOG_CLOSE, 0, errno, 0);
    }
    publog = 0;
    atomic_store_explicit(&plq_done, 1, memory_order_release);
    return 0;
}

/* THE THREAD THAT PREPARES THE WAY ALWAYS GETS ITS TURN. It (19) shares its processor with the thread that calculates the steps (21, tp3_prod.c) and, on a PC with few cores, with the checker (20). Both go first, for
 * what they do is played next. While they work without a pause, on a PC that is hardly fast enough for the program, it would never run, and realtime, which asks for a sign of life of it within 1 s (chunk_hb), would take
 * the planner for dead and end the program. So one more thread stands above all of them, from its first moment on, and looks every TURN_LOOK_MS, a tenth of that second, whether the sign has changed. If not, the waiting
 * thread goes first until it has answered, whatever the others calculate: realtime waits in vain only for a thread that gives no sign although it has the processor. It is what stalld does for the threads of a whole Linux */
#define TURN_LOOK_MS 100
static pthread_t prep_thr, keeper_thr;
static int keeper_on;
static void *turn_keeper(void *arg)
{
    const struct sched_param first = { .sched_priority = 22 }, usual = { .sched_priority = 19 };
    uint64_t hb = 0, now;
    (void)arg;
    while (!quit) {
        sleep_ms(TURN_LOOK_MS);
        now = atomic_load_explicit(&shm->chunk_hb, memory_order_relaxed);
        if (now == hb) {
            pthread_setschedparam(prep_thr, SCHED_FIFO, &first);
            do {
                sleep_ms(1);
            } while ((now = atomic_load_explicit(&shm->chunk_hb, memory_order_relaxed)) == hb && !quit);
            pthread_setschedparam(prep_thr, SCHED_FIFO, &usual);
        }
        hb = now;
    }
    return 0;
}

/* born with its rank: created without it, it would wait behind the threads it stands above */
static void keep_turns(void)
{
    const struct sched_param keeper = { .sched_priority = 23 };
    pthread_attr_t kt;
    prep_thr = pthread_self();
    pthread_attr_init(&kt);
    pthread_attr_setstacksize(&kt, 1 << 16);
    pthread_attr_setinheritsched(&kt, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&kt, SCHED_FIFO);
    pthread_attr_setschedparam(&kt, &keeper);
    keeper_on = pthread_create(&keeper_thr, &kt, turn_keeper, 0) == 0;
    pthread_attr_destroy(&kt);
    if (!keeper_on) fprintf(stderr, "tp3planner: no thread that keeps the turns: a program that is too much for this PC can end with reason 2\n");
}


/* ACCOUNT OF PROCESSOR TIME. This thread (SCHED_FIFO 19, up to 22 while boosted by keep_turns) shares its processor with the step producer (21)
 * and, on three cores, with the checker (20). Linux stops all realtime threads of a processor when together they reach sched_rt_runtime_us of
 * sched_rt_period_us (default 950 of 1000 ms). One tank (at most 10 ms, floor -20 ms) is filled once at planner start and runs on across epochs:
 * it fills at runtime/period - 0.05 (0.90) of real time and drains by what these threads use; when at or below zero this thread sleeps in 1 ms steps
 * until 1 ms is back (at most 10 steps per call), beating chunk_hb after each step and breaking out when rt_epoch changes or quit is set. When the
 * producer alone uses more than allowed, this thread cannot cap it: work_batch (tp3_prod.c) is the answer there, and the -20 ms floor limits debt. */
static double time_allowed, time_tank;
static long long time_last_wall, time_last_cpu;
static clockid_t prod_clk, chk_clk;
static int prod_clk_ok, chk_clk_ok;

static long long clk_ns(clockid_t id)
{
    struct timespec ts;
    return clock_gettime(id, &ts) == 0 ? (long long)ts.tv_sec * 1000000000LL + ts.tv_nsec : 0;
}

static long long cpu_used_ns(void)
{
    return clk_ns(CLOCK_THREAD_CPUTIME_ID) + (prod_clk_ok ? clk_ns(prod_clk) : 0) + (chk_clk_ok ? clk_ns(chk_clk) : 0);
}

static void time_charge(void)
{
    long long w = clk_ns(CLOCK_MONOTONIC), c = cpu_used_ns();
    double dw = (double)(w - time_last_wall), dc = (double)(c - time_last_cpu);
    time_last_wall = w; time_last_cpu = c;
    time_tank = fmin(10e6, fmax(-20e6, time_tank + time_allowed * fmax(0.0, dw) - fmax(0.0, dc)));
}

static int leave_time(void)
{
    if (time_allowed <= 0.0) return 0;
    time_charge();
    if (time_tank > 0.0) return 0;
    for (int ms = 0; ms < 10 && time_tank < 1e6 && !quit; ms++) {
        if (atomic_load_explicit(&shm->rt_epoch, memory_order_acquire) != epoch) break;
        sleep_ms(1);
        atomic_fetch_add_explicit(&shm->chunk_hb, 1, memory_order_relaxed);
        time_charge();
    }
    return 1;
}

static void time_init(int ranked)
{
    long rt = -1, per = 0;
    FILE *f;
    if (!ranked) return;
    if ((f = fopen("/proc/sys/kernel/sched_rt_runtime_us", "r"))) { if (fscanf(f, "%ld", &rt) != 1) rt = -1; fclose(f); }
    if ((f = fopen("/proc/sys/kernel/sched_rt_period_us", "r"))) { if (fscanf(f, "%ld", &per) != 1) per = 0; fclose(f); }
    if (rt < 0 || per <= 0 || (double)rt / (double)per <= 0.05) return;
    time_allowed = (double)rt / (double)per - 0.05;
    prod_clk_ok = tp3_prod_clock(&prod_clk) == 0;
    if (tp3_prod_shared) {
        DIR *d = opendir("/proc");
        if (d) {
            for (struct dirent *e; (e = readdir(d)); ) {
                char *end, p[64], nm[32];
                long pid = strtol(e->d_name, &end, 10);
                if (*end || pid <= 0) continue;
                snprintf(p, sizeof p, "/proc/%ld/comm", pid);
                if ((f = fopen(p, "r"))) {
                    int ok = fgets(nm, sizeof nm, f) && strcmp(nm, "tp3chk\n") == 0;
                    fclose(f);
                    if (ok && clock_getcpuclockid((pid_t)pid, &chk_clk) == 0) { chk_clk_ok = 1; break; }
                }
            }
            closedir(d);
        }
    }
    time_tank = 10e6;
    time_last_wall = clk_ns(CLOCK_MONOTONIC);
    time_last_cpu = cpu_used_ns();
}

int main(int argc, char **argv)
{
#ifndef TP3G_PLAIN
    /* first of all, before HAL and shared memory: a processor without AVX2 and FMA goes on in tp3planner-sse2 beside this file, with the
     * same arguments and the same process number (loadusr -W waits on). Where that file cannot be started (not there, no right to run it), this is said in one line and it goes on as before */
    const char *test = getenv("TP3_TEST_SSE2");
    if (!tp3g_axis_able() || (test && !strcmp(test, "1"))) {
        char self[4096];
        const ssize_t n = readlink("/proc/self/exe", self, sizeof self - sizeof "-sse2");
        if (n > 0 && n < (ssize_t)(sizeof self - sizeof "-sse2")) {
            strcpy(self + n, "-sse2");
            execv(self, argv);
        } else if (n >= 0)
            errno = ENAMETOOLONG;
        dprintf(2, "tp3planner: tp3planner-sse2 not started: %s\n", strerror(errno));      /* not through stderr: setvbuf follows */
    }
#endif
    if (argc == 1) tp3_log_start(0);    /* the plain run: the figures of the start go into the session's log */
    setvbuf(stderr, NULL, _IOLBF, 4096);        /* whole lines: planner and checker write into one file */
#ifdef TP3G_PLAIN
    (void)prctl(PR_SET_NAME, "tp3planner");     /* tp3log and others find the planner by this name */
    tp3_log_note("tp3planner: calculation for processors without AVX2\n");
#endif
    {   /* -g = the private task-path producer for the declared exact-stop one-line section; -n (with -g) = the check-only mode: the row
         * files, no Seg-C write and no wait. Anything else is refused: no silent default. Without -g this planner is the C1 planner. */
        int ai, exact_ns = 0;
        enum tp3_product_role role = TP3_ROLE_STANDARD;
        for (ai = 1; ai < argc; ai++) {
            if (!strcmp(argv[ai], "-g")) {
                pilot_g = 1;
            } else if (!strcmp(argv[ai], "-G")) {
                gw_on = 1;              /* the section hook (-n with it = the check-only mode of the job: OUT.rows, no Seg-C write) */
            } else if (!strcmp(argv[ai], "--period-ns")) {
                if (exact_ns || ++ai == argc || strcmp(argv[ai], "333333")) return 2;
                exact_ns = 1;
            } else if (!strcmp(argv[ai], "--fenced-e3") || !strcmp(argv[ai], "--live-d2")) {
                if (role != TP3_ROLE_STANDARD) return 2;
                role = !strcmp(argv[ai], "--fenced-e3") ? TP3_ROLE_E3 : TP3_ROLE_D2;
            } else if (!strcmp(argv[ai], "-n")) {
                pilot_n = 1;
            } else {
                fprintf(stderr, "usage: tp3planner [-g [-n] | -G [-n] | -G [--live-d2 | --fenced-e3] [--period-ns 333333]]\n");
                return 2;
            }
        }
        if (argc == 1) {        /* without options: the normal run, a third of a millisecond with its own route as --period-ns asks for it */
            gw_on = 1;
            role = TP3_ROLE_D2;
            (void)tp3_ini_period_ns(&exact_ns);
            x3_period_src = "EMCMOT.SERVO_PERIOD";
        }
        if ((exact_ns || role != TP3_ROLE_STANDARD) && (!gw_on || pilot_n || pilot_g))
            return 2;
        {   /* the servo period of the need gate's lead, once, from the setting motmod is loaded with */
            const char *pini = getenv("INI_FILE_NAME");
            char txt[64];
            uint64_t pns;
            x3_period_exact = exact_ns;         /* the L_max line names the source */
            x3_period_ns = exact_ns ? 333333u : pini && *pini && iniFindString(pini, "SERVO_PERIOD", "EMCMOT", txt, sizeof txt) == 0
                    && parse_u64_strict(txt, &pns) && pns < 1000000000u ? pns : 0u; tp3g_p17_period_ns = x3_period_ns;       /* whole value, integer ns; the same pinned servo period feeds the producer density check */
            tp3_log_note("tp3planner: need gate lead: N_lead %llu entries (servo period %llu ns, lead cap %u; 0 = gate closed)\n",
                    (unsigned long long)x3_nlead(), (unsigned long long)x3_period_ns, tp3_old_lead_limit(x3_period_ns, TP3_X1_RATE_DEFAULT));
            if (argc == 1 && !tp3_x4_credit_period(x3_period_ns)) {     /* the normal run */
                fprintf(stderr, "tp3planner: [EMCMOT]SERVO_PERIOD = %s cannot be used: whole microseconds from 100000 to 2000000 ns, 62500 or 333333\n", pini && *pini && iniFindString(pini, "SERVO_PERIOD", "EMCMOT", txt, sizeof txt) == 0 ? txt : "(missing)");
                return 1;
            }
        }
        if (exact_ns && role == TP3_ROLE_E3) return 2;
        tp3_prod_select_role(role, exact_ns);
        if (pilot_g && gw_on) {
            fprintf(stderr, "tp3planner: -g and -G are exclusive (the -g pilot and the -G section hook never run together)\n");
            return 2;
        }
        if (pilot_n && !pilot_g && !gw_on) {
            fprintf(stderr, "tp3planner: -n needs -g or -G\n");
            return 2;
        }
    }
    if (gw_on) {        /* (-G): the refusals that need only the environment, before anything can write or map */
        const char *pn = getenv("TP3_NRT_STOP_PERIOD_MS");
        const char *po = getenv("TP3_PROD_OUT");
        if (pn ? strcmp(pn, "24") != 0 : argc > 1) {
            fprintf(stderr, "tp3planner: -G: TP3_NRT_STOP_PERIOD_MS must be 24 (the hook declares N = 24); refused, nothing was written\n");
            return 1;
        }
        if (po && *po) {    /* the .rows freshness gate of the -G path only (the producer's own early probe has no .rows; its fence is not extended) */
            char p[1100];
            struct stat st;
            if (snprintf(p, sizeof p, "%s.rows", po) >= (int)sizeof p) {
                fprintf(stderr, "tp3planner: -G: the output prefix is too long; refused, nothing was written\n");
                return 1;
            }
            if (lstat(p, &st) == 0) {
                fprintf(stderr, "tp3planner: -G: %s exists: the output prefix must be a fresh run; refused, nothing was written\n", p);
                return 1;
            }
            if (errno != ENOENT) {
                fprintf(stderr, "tp3planner: -G: cannot test %s (errno %d); refused, nothing was written\n", p, errno);
                return 1;
            }
        }
    }
    /* first, before anything that can write: a file-size limit must fail the write (EFBIG, reason PLOG_WRITE), not end the
     * planner with SIGXFSZ, and a log target whose reader has gone (a FIFO) must give EPIPE, not SIGPIPE; the default action of both is to kill the
     * planner, which starts tp3mod's 1 s heartbeat fault. Process-wide: the threads below inherit it */
    signal(SIGPIPE, SIG_IGN);
    signal(SIGXFSZ, SIG_IGN);
    {
        const char *ini = getenv("INI_FILE_NAME");
        char txt[64];

        if (ini && *ini && iniFindString(ini, "AXIS_LIMITS", "TP3", txt, sizeof txt) == 0) {
            char *e;
            const long n = strtol(txt, &e, 10);
            e += strspn(e, " \t\r");
            if (e == txt || *e || n < 0 || n > 2) {
                fprintf(stderr, "tp3planner: [TP3]AXIS_LIMITS = \"%s\" must be 0, 1 or 2\n", txt);
                return 1;
            }
            ax_on = (int)n;
        }
#ifdef TP3G_PLAIN  /* two processors, no word in the file: one limit */
        if (sysconf(_SC_NPROCESSORS_ONLN) <= 2 && (!ini || !*ini ||
          iniFindString(ini, "AXIS_LIMITS", "TP3", txt, sizeof txt))) {
            ax_on = 0; tp3_log_note("tp3planner: one common limit "
      "along the path, because this PC has two processors without "
      "AVX2. [TP3]AXIS_LIMITS = 1 in the machine file changes that\n");
        } else
#endif
        if (ax_on && !tp3g_axis_able()) {
            fprintf(stderr, "tp3planner: [TP3]AXIS_LIMITS %d: not used, this processor has no AVX2 and FMA: one common limit along the path\n", ax_on);
        } else {
            tp3_log_note("tp3planner: [TP3]AXIS_LIMITS %d: %s\n", ax_on, !ax_on ? "one common limit along the path" :
                    ax_on == 1 ? "where curves and corners set the speed, the limits of every single axis" : "the limits of every single axis wherever that is possible (for tests)");
        }
        const double mm = tp3_ini_unit_mm();
        tp3g_axis_unit(mm);
        tp3_way_turn = 1.0 / mm;
    }
    {   /* H6: [TP3]ANGULAR_TOLERANCE from the INI of this run; absent: the one of G64 without E , which the interpreter only applies from the first G64 on; both absent = 0. Refuse a negative or non-finite one. */
        const char *ini = getenv("INI_FILE_NAME"), *sec = "TP3", *key = "ANGULAR_TOLERANCE";
        double e = 0.0;
        char txt[64];
        if (ini && *ini && iniFindString(ini, key, sec, txt, sizeof txt) != 0) {
            sec = "RS274NGC"; key = "G64_DEFAULT_ANGULAR_TOLERANCE";
        }
        if (ini && *ini && iniFindString(ini, key, sec, txt, sizeof txt) == 0
                && iniFindDouble(ini, key, sec, &e) != 0) {
            fprintf(stderr, "tp3planner: [%s]%s = \"%s\" is not a number\n", sec, key, txt);
            return 1;           /* present but malformed: never silently the default */
        }
        if (!isfinite(e) || e < 0.0) {
            fprintf(stderr, "tp3planner: [%s]%s must be a finite value >= 0 degrees (got %g)\n", sec, key, e);
            return 1;
        }
        ang_tol_deg = e;
        tp3_log_note("tp3planner: angular tolerance %g deg%s\n", e,
                e > 0.0 ? "" : " (no intentional angular rounding, numerical allowance 1e-9 deg)");
    }
    {   /* [TP3]BLEND_MAX_PARTS, at most this many regions per blend; absent or 0 = no cap. Refuse anything
         * that is not a whole number from 0 to TPN_NSUB */
        const char *ini = getenv("INI_FILE_NAME");
        char txt[64];
        if (ini && *ini && iniFindString(ini, "BLEND_MAX_PARTS", "TP3", txt, sizeof txt) == 0) {
            char *end;
            long n = strtol(txt, &end, 10);
            while (*end == ' ' || *end == '\t') end++;
            if (end == txt || *end != '\0' || n < 0 || n > TPN_NSUB) {
                fprintf(stderr, "tp3planner: [TP3]BLEND_MAX_PARTS = \"%s\" must be a whole number from 0 to %d\n", txt, TPN_NSUB);
                return 1;
            }
            tp3_blend_max_parts = (int)n;
            fprintf(stderr, "tp3planner: at most %ld regions per blend\n", n);
        }
    }
    {   /* v28 Build 3: [TP3]TANGENT_TOLERANCE in machine units, for joins without a corner where only the curvature jumps (a line into an arc); absent or 0 = G64 P there too */
        const char *ini = getenv("INI_FILE_NAME");
        double e = 0.0;
        char txt[64];
        if (ini && *ini && iniFindString(ini, "TANGENT_TOLERANCE", "TP3", txt, sizeof txt) == 0
                && (iniFindDouble(ini, "TANGENT_TOLERANCE", "TP3", &e) != 0 || !isfinite(e) || e < 0.0)) {
            fprintf(stderr, "tp3planner: [TP3]TANGENT_TOLERANCE = \"%s\" must be a number >= 0 (machine units)\n", txt);
            return 1;
        }
        tan_tol = e;
        if (e > 0.0) {
            fprintf(stderr, "tp3planner: joins without a corner may leave the path by up to %g machine units (or by G64 P where that is more)\n", e);
        }
    }
    {   /* [TP3]SHORT_LINES: 1 (default) = many short lines in a row become one curve inside the tolerance (tp3_run.c), 0 = every corner is rounded on its own */
        const char *ini = getenv("INI_FILE_NAME");
        char txt[64];
        if (ini && *ini && iniFindString(ini, "SHORT_LINES", "TP3", txt, sizeof txt) == 0) {
            if (strcmp(txt, "0") != 0 && strcmp(txt, "1") != 0) {
                fprintf(stderr, "tp3planner: [TP3]SHORT_LINES = \"%s\" must be 0 or 1\n", txt);
                return 1;
            }
            short_lines = txt[0] == '1';
        }
        for (int i = 0; ini && *ini && i < TPN_NAX; i++) {
            char sec[8];
            snprintf(sec, sizeof sec, "AXIS_%c", "XYZABCUVW"[i]);
            if (iniFindString(ini, "TYPE", sec, txt, sizeof txt) == 0) {
                ang_axes = strcasecmp(txt, "ANGULAR") == 0 ? ang_axes | 1u << i : strcasecmp(txt, "LINEAR") == 0 ? ang_axes & ~(1u << i) : ang_axes;
            }
        }
        if (short_lines && ang_axes != 0070) {
            short_lines = 0;
            fprintf(stderr, "tp3planner: the type of an axis ([AXIS_<letter>]TYPE) is not that of its letter: short lines are rounded one by one\n");
        }
        if (short_lines) {
            atexit(run_report);
        }
    }
    {   /* [TP3]OVERRIDE_PERIOD, in ms: a dragged slider gives the motion a new value at most this often, always the newest one; 0 = every value at once. Without the word: half of the cycle of the
         * window, [DISPLAY]CYCLE_TIME (below 1 it is in seconds, from 1 on in ms; missing or no such value: 150 ms, as in the manual of LinuxCNC) */
        const char *ini = getenv("INI_FILE_NAME");
        char txt[64];
        double p = 0.0, c;
        if (ini && *ini && iniFindString(ini, "OVERRIDE_PERIOD", "TP3", txt, sizeof txt) == 0) {
            if (iniFindDouble(ini, "OVERRIDE_PERIOD", "TP3", &p) != 0 || !(p >= 0.0 && p <= 1000.0)) {
                fprintf(stderr, "tp3planner: [TP3]OVERRIDE_PERIOD = \"%s\" must be a time in ms, 0 to 1000\n", txt);
                return 1;
            }
        } else if (ini && *ini) {
            if (iniFindDouble(ini, "CYCLE_TIME", "DISPLAY", &c) != 0 || !(c >= 0.001)) c = 150.0;
            p = fmin(0.5 * (c < 1.0 ? c * 1000.0 : c), 1000.0);
        }
        tp3_prod_override_ns = (long long)(p * 1e6);
        tp3_log_note("tp3planner: [TP3]OVERRIDE_PERIOD: a changed override is taken over at most every %g ms\n", p);
    }
    {   /* [TP3]POLE: creep (default) or refuse */
        const char *ini = getenv("INI_FILE_NAME");
        char txt[64];
        if (ini && *ini && iniFindString(ini, "POLE", "TP3", txt, sizeof txt) == 0) {
            if (strcmp(txt, "creep") != 0 && strcmp(txt, "refuse") != 0) {
                fprintf(stderr, "tp3planner: [TP3]POLE = \"%s\" must be creep or refuse\n", txt);
                return 1;
            }
            pole_refuse = txt[0] == 'r';
        }
    }
    {   /* THE STOP PERIOD, from [TP3]DISCREPANCY_TIME: how long the safety system waits before it acts by itself. And [TP3]STOP_EVERY: one braking track behind every step (not given, or PERIOD), or one for every such period (DISCREPANCY) (tp3_ini_period.h) */
        const char *ini = getenv("INI_FILE_NAME");
        double least;
        char txt[64] = "";
        tp3g_stop_n = tp3_ini_stop_steps(x3_period_ns, &least);
        stop_every_ini = tp3_ini_stop_every();
        calm_motion_ini = tp3_ini_bend_motion();
        if (tp3g_stop_n < 1) {
            if (ini && *ini) (void)iniFindString(ini, "DISCREPANCY_TIME", "TP3", txt, sizeof txt);
            fprintf(stderr, "tp3planner: [TP3]DISCREPANCY_TIME = %s cannot be kept: a time in ms, at least %g with this SERVO_PERIOD\n", txt, least);
            return 1;
        }
        if (stop_every_ini < 0) {
            if (ini && *ini) (void)iniFindString(ini, "STOP_EVERY", "TP3", txt, sizeof txt);
            fprintf(stderr, "tp3planner: [TP3]STOP_EVERY = %s must be DISCREPANCY or PERIOD\n", txt);
            return 1;
        }
        if (calm_motion_ini < 0) {
            if (ini && *ini) (void)iniFindString(ini, "BEND_MOTION", "TP3", txt, sizeof txt);
            fprintf(stderr, "tp3planner: [TP3]BEND_MOTION = %s must be CALM or FAST\n", txt);
            return 1;
        }
        tp3_log_note("tp3planner: braking begins at most %d ms after a Stop or a Pause ([TP3]DISCREPANCY_TIME); a braking track is calculated %s ([TP3]STOP_EVERY, pin tp3planner.stop-every-period)\n",
                tp3g_stop_n + (x3_period_ns > 1000000u && (tp3g_stop_n < TP3_STOP_STEPS || x3_period_ns > 1500000u) ? 3 : 2),
                stop_every_ini ? "behind every step of 1 ms" : "once for every such period");
        tp3_log_note("tp3planner: motion in long bends is %s ([TP3]BEND_MOTION, pin tp3planner.calm-motion)\n",
                calm_motion_ini ? "CALM: with a small reserve of speed, so that it stays even" : "FAST: without that reserve, it can shake at a high feed");
    }
    {   /* v28 Build 3: [TP3]BLEND_SHAPE, the blend between two lines: h5 (degree 5), h7 (degree 7: the curvature and its rate begin and end at 0, so the jerk has no step at the ends of a blend), q5f and q7f (the same two with the length along the blend chosen per corner); absent = q7f */
        const char *ini = getenv("INI_FILE_NAME");
        char txt[64];
        blend_shape = TP3_SHAPE_Q7F;
        if (ini && *ini && iniFindString(ini, "BLEND_SHAPE", "TP3", txt, sizeof txt) == 0) {
            blend_shape = TP3_SHAPE_H5;
            while (blend_shape < TP3_SHAPES && strcmp(txt, shape_name[blend_shape]) != 0) blend_shape++;
            if (blend_shape == TP3_SHAPES) {
                fprintf(stderr, "tp3planner: [TP3]BLEND_SHAPE = \"%s\" must be h5, h7, q5f or q7f\n", txt);
                return 1;
            }
        }
        if (blend_shape != TP3_SHAPE_H5) {
            atexit(shape_report);
            tp3_log_note("tp3planner: blends between two lines: %s (degree %s%s)\n", shape_name[blend_shape], blend_shape == TP3_SHAPE_Q5F ? "5" : "7, no jerk step at their ends",
                    blend_shape == TP3_SHAPE_H7 ? "" : ", length along the blend 2, 2.25 or 2.5 half lengths, chosen per corner");
        }
    }
    const char *jerk_say = 0;
    {   /* L_max, once, here (off the loop); the publog header carries it. : a refusal ends the start before hal_ready */
        const char *ini = getenv("INI_FILE_NAME");
        pub_lmax_res lm;
        if (pub_lmax_calc(ini, x3_period_ns, x3_period_exact, &lm) != 0) {
            fprintf(stderr, "tp3planner: L_max refused source=INI ini=%s field=%s value=%s reason=%s\n",
                    ini && *ini ? ini : "(unset)", lm.field, lm.value, lm.reason);
            return 1;
        }
        pub_lmax = fmin(lm.L_max, 0.5 * TP3_S_PIECE);
        /* PLANNER_TYPE 1 taken back for a TRAJ jerk below 1 is still 1
         * in the file */
        jerk_say = jerk_message(ini, strncmp(lm.type_src, "demoted", 7) ? lm.planner_type : 1);
        tp3_log_note("tp3planner: L_max source=INI+tp3_axis_limits ini=%s planner_type=%d type_source=%s T_ns=%llu T_source=%s"
                " V=%.17g V_source=%s A=%.17g A_source=%s J=%.17g J_source=%s need=%.17g L_max=%.17g\n",
                ini, lm.planner_type, lm.type_src, (unsigned long long)lm.T_ns, lm.T_src, lm.V, lm.V_src, lm.A, lm.A_src,
                lm.J, lm.J_src, lm.need, lm.L_max);
    }
    /* The live stop-period declaration comes from the same startup setting as the checker. */
    const char *startup_n = getenv("TP3_NRT_STOP_PERIOD_MS");
    int best_effort = 0, ranked = 0;
    if (!startup_n && argc == 1) {
        startup_n = "24";
    }
    if (tp3_nrt_start("tp3planner", TP3_NRT_GENERATOR,
                      startup_n && strcmp(startup_n, "24") == 0 ? 24 : 0, 0, &best_effort))
        return 1;
    tp3_prod_shared = tp3_nrt_shared;
    if (argc == 1 && !best_effort) {    /* what is played next comes first, also on one processor: the thread that calculates the steps (21, tp3_prod.c), the checker (20, tp3chk.c), then this one, which prepares the way far ahead. With options a start script sets it */
        struct sched_param sp = { .sched_priority = 19 };
        if (sched_setscheduler(0, SCHED_FIFO, &sp) == 0) {
            tp3_prod_prio = 21;
            ranked = 1;
        } else {
            fprintf(stderr, "tp3planner: no right to realtime priority (%s): enough for a simulation, not for a machine\n", strerror(errno));
        }
    }
    int comp_id = hal_init("tp3planner");
    if (comp_id < 0) {
        fprintf(stderr, "tp3planner: hal_init failed\n");
        return 1;
    }
    hal_id = comp_id;
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    /* S0 (2a fix 1, errata s.2): Seg-I and Seg-C, nothing else (without -g; with -g tp3_prod_init maps Seg-S too, see the include above); each is waited for (magic) and checked (version, size, which) */
    int shm_id = rtapi_shmem_new(TP3_SEG_I_KEY, comp_id, sizeof(tp3_seg_i));
    int segc_id = shm_id < 0 ? -1 : rtapi_shmem_new(TP3_SEG_C_KEY, comp_id, sizeof(tp3_seg_c));
    void *base = 0, *basec = 0;
    if (shm_id < 0 || segc_id < 0 || rtapi_shmem_getptr(shm_id, &base) < 0 || rtapi_shmem_getptr(segc_id, &basec) < 0) {
        fprintf(stderr, "tp3planner: cannot map the tp3mod shared memory (is tp3mod loaded?)\n");
        hal_exit(comp_id);
        return 1;
    }
    shm = base;
    segc = basec;
    int waited;
    for (waited = 0; waited < 5000 && (shm->h.magic != TP3_SHM_MAGIC || segc->h.magic != TP3_SHM_MAGIC) && !quit; waited++) {
        sleep_ms(1);
    }
    atomic_thread_fence(memory_order_acquire);
    if (shm->h.magic != TP3_SHM_MAGIC || shm->h.version != TP3_SHM_VERSION || shm->h.size != sizeof(tp3_seg_i) || shm->h.which != TP3_SEG_I ||
            segc->h.magic != TP3_SHM_MAGIC || segc->h.version != TP3_SHM_VERSION || segc->h.size != sizeof(tp3_seg_c) || segc->h.which != TP3_SEG_C) {
        const int never = !shm->h.magic || !segc->h.magic;
        if (!never) {
            fprintf(stderr, "tp3planner: tp3mod shared memory has another layout (Seg-I magic %x version %u size %u, Seg-C magic %x version %u size %u; want version %u, sizes %u %u)\n",
                    shm->h.magic, shm->h.version, shm->h.size, segc->h.magic, segc->h.version, segc->h.size, TP3_SHM_VERSION,
                    (unsigned)sizeof(tp3_seg_i), (unsigned)sizeof(tp3_seg_c));
        }
        tp3_shm_say("tp3planner", never, TP3_SHM_VERSION);
        rtapi_shmem_delete(segc_id, comp_id);
        rtapi_shmem_delete(shm_id, comp_id);
        hal_exit(comp_id);
        return 1;
    }
    if (shm->h.checked_writer != segc->h.checked_writer || shm->h.checked_writer > 1u ||
        (pilot_g && !pilot_n && shm->h.checked_writer) || (gw_on && !pilot_n && !shm->h.checked_writer)) {
        fprintf(stderr, "tp3planner: publisher mode incompatible with the mapping owner\n");
        rtapi_shmem_delete(segc_id, comp_id);
        rtapi_shmem_delete(shm_id, comp_id);
        hal_exit(comp_id);
        return 1;
    }
    {   /* the fallback count as a read-only pin, like tp3mod's counters; and why the log stopped (0 = running, or never on) */
        plpins = hal_malloc(sizeof(*plpins));
        if (!plpins || hal_pin_new_si32(comp_id, HAL_OUT, &plpins->fallbacks, 0, "tp3planner.fallbacks")
                || hal_pin_new_si32(comp_id, HAL_OUT, &plpins->publog_stopped, 0, "tp3planner.publog-stopped")
                || hal_pin_new_real(comp_id, HAL_OUT, &plpins->reserve, -1.0, "tp3planner.reserve-ms")
                || hal_pin_new_bool(comp_id, HAL_IN, &plpins->stop_every, stop_every_ini, "tp3planner.stop-every-period")
                || hal_pin_new_bool(comp_id, HAL_IN, &plpins->calm_motion, calm_motion_ini, "tp3planner.calm-motion")
                || hal_pin_new_bool(comp_id, HAL_IN, &plpins->axis_limits, ax_on && tp3g_axis_able(), "tp3planner.axis-limits")) {   /* starts with what the planner has taken */
            fprintf(stderr, "tp3planner: cannot create its pin\n");
            rtapi_shmem_delete(segc_id, comp_id);
            rtapi_shmem_delete(shm_id, comp_id);
            hal_exit(comp_id);
            return 1;
        }
        tp3_prod_stop_every = pin_stop_every;
        tp3_prod_calm_motion = pin_calm_motion;
        tp3_prod_axis_limits = pin_axis_limits;
    }
    {   /* the fallback logger, always (the fallback must be logged in every run), before mlockall so its stack is locked */
        pthread_attr_t fat;
        pthread_attr_init(&fat);
        pthread_attr_setstacksize(&fat, 1 << 18);
        if (pthread_create(&fbq_thr, &fat, fallback_logger, 0) != 0) {
            fprintf(stderr, "tp3planner: cannot start the fallback logger; firings are counted (pin tp3planner.fallbacks) but not logged\n");
        } else {
            fbq_on = 1;
        }
        pthread_attr_destroy(&fat);
    }
    {   /* the log, its ring and its writer, before mlockall (so the ring and the stdio buffer are locked and touched), and only with the log on */
        const char *pl = getenv("TP3_PUBLOG");
        if (pl && *pl) {
            publog = fopen(pl, "wb");
            if (publog) {
                uint32_t hdr[2] = { (uint32_t)sizeof(tp3_chunk), (uint32_t)TP3_SHM_VERSION };
                pthread_attr_t at;
                publog_buf = malloc(1 << 20);
                plq = calloc(PUBLOG_RECS, sizeof(*plq));
                if (publog_buf) {
                    setvbuf(publog, publog_buf, _IOFBF, 1 << 20);
                }
                /* TP3PUB2: the 16 bytes of TP3PUB1 (magic, sizeof(tp3_chunk), TP3_SHM_VERSION), then L_max (a double); the records follow
                 * from offset 24 (a reader takes the offset from the magic: TP3PUB1 16, TP3PUB2 24) */
                fwrite("TP3PUB3", 8, 1, publog);      /* v28: chunk s is section-local (not monotone); header as TP3PUB2 */
                fwrite(hdr, sizeof hdr, 1, publog);
                fwrite(&pub_lmax, sizeof pub_lmax, 1, publog);
                pthread_attr_init(&at);
                pthread_attr_setstacksize(&at, 1 << 18);
                if (!plq || pthread_create(&plq_thr, &at, publog_writer, 0) != 0) {
                    fprintf(stderr, "tp3planner: cannot start the TP3_PUBLOG writer; no log\n");
                    plog_stop(PLOG_START, 0, errno, 1);
                    free(plq);
                    plq = 0;
                    fclose(publog);
                    publog = 0;
                    free(publog_buf);       /* the stream is closed, its buffer may go (it leaked here) */
                    publog_buf = 0;
                } else {
                    plq_thr_ok = 1;
                }
                pthread_attr_destroy(&at);
            } else {
                fprintf(stderr, "tp3planner: cannot open TP3_PUBLOG %s\n", pl);
                plog_stop(PLOG_START, 0, errno, 1);
            }
        }
    }
    if (pilot_g) {      /* the producer, before mlockall (its buffers are allocated here and locked with the rest) */
        pilot_period = startup_n && strcmp(startup_n, "24") == 0 ? 24 : 0;     /* the declared stop period of this run, from the same startup setting as the checker */
        if (pilot_period != 24) {
            fprintf(stderr, "tp3planner: -g: %s (TP3_NRT_STOP_PERIOD_MS must be 24: the pilot declares N = 24)\n", tp3g_intake_why(TP3G_IR_PERIOD));
            rtapi_shmem_delete(segc_id, comp_id);
            rtapi_shmem_delete(shm_id, comp_id);
            hal_exit(comp_id);
            return 1;
        }
        if (tp3_prod_init(comp_id, shm, segc, getenv("TP3_PROD_OUT"), pilot_n) != 0) {
            fprintf(stderr, "tp3planner: -g: the producer did not start; refused\n");
            (void)tp3_prod_stop();
            rtapi_shmem_delete(segc_id, comp_id);
            rtapi_shmem_delete(shm_id, comp_id);
            hal_exit(comp_id);
            return 1;
        }
        fprintf(stderr, "tp3planner: -g pilot on%s: one exact-stop line section, N = 24, TEST bounds (open), output prefix %s, run nonce set (TP3_PROD_NONCE)\n",
                pilot_n ? " (-n: no Seg-C write)" : "", getenv("TP3_PROD_OUT") ? getenv("TP3_PROD_OUT") : "(none)");
    }
    if (gw_on) {        /*  (-G): the wire, the box and the producer, before mlockall (the static wire and box are cleared here and locked with the rest).
                         * The period (24) and the .rows name were refused at the start; TP3_PROD_OUT, the nonce and the other names are the producer's admission, as -g */
        tp3g_secwire_init(&gw_wire);
        tp3g_ho_init(&gw_box);
        gw_fifo = calloc(GW_FIFO_CAP, sizeof(*gw_fifo));     /* the closed-job FIFO, once, before mlockall; never freed during the run */
        if (!gw_fifo) {
            fprintf(stderr, "tp3planner: -G: no memory for the closed-job FIFO (%u jobs); refused\n", (unsigned)GW_FIFO_CAP);
            rtapi_shmem_delete(segc_id, comp_id);
            rtapi_shmem_delete(shm_id, comp_id);
            hal_exit(comp_id);
            return 1;
        }
        if (tp3_prod_init(comp_id, shm, segc, getenv("TP3_PROD_OUT"), pilot_n) != 0) {
            fprintf(stderr, "tp3planner: -G: the producer did not start; refused\n");
            (void)tp3_prod_stop();
            rtapi_shmem_delete(segc_id, comp_id);
            rtapi_shmem_delete(shm_id, comp_id);
            hal_exit(comp_id);
            return 1;
        }
        if (argc > 1) fprintf(stderr, "tp3planner: -G section hook on%s: the checked route, LINE + BLEND + ARC pieces in closed exact-stop sections (multi-section, section index k up to %u per "
                "epoch) at origin +0.0 (K-K) for the first, one band per region (no band 2), a planned stop at %d chunks (K-RING cap %d) or %d rows (cap %d) of an open "
                "section, at most %d cells (K-CELL), last-cell mark reported in P.id, N = 24, TEST bounds (open), output prefix %s, run nonce set (TP3_PROD_NONCE)\n",
                pilot_n ? " (-n: no Seg-C write)" : "", (unsigned)TP3G_HO_K_MAX, (int)TP3_RING_SLOTS - TP3_PRECUT_CHUNK_MARGIN, (int)TP3_RING_SLOTS,
                (int)TP3G_SEC_ROWS - TP3_PRECUT_ROW_MARGIN, (int)TP3G_SEC_ROWS, (int)TP3G_CELLS_CAP, getenv("TP3_PROD_OUT") ? getenv("TP3_PROD_OUT") : "(none)");
    }
    /* no page faults in the planning loop (deployment D.6); without the privilege this is only slower, never wrong: but it is said */
    if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) {
        fprintf(stderr, "tp3planner: mlockall failed (%s): the planning loop may take page faults (RLIMIT_MEMLOCK or no privilege)\n", strerror(errno));
        if (gw_on && argc > 1) {    /* the multi-job route holds the closed-job FIFO (GW_FIFO_CAP x sizeof(gw_fent), allocated above) and the producer's buffers; it starts
                         * only with every page locked and resident (MCL_CURRENT populates and locks the calloc'd FIFO), never with page faults possible: refused, loud */
            fprintf(stderr, "tp3planner: -G: the multi-job route needs its memory locked (FIFO %u jobs x %zu B); refused\n", (unsigned)GW_FIFO_CAP, sizeof(*gw_fifo));
            (void)tp3_prod_stop();
            rtapi_shmem_delete(segc_id, comp_id);
            rtapi_shmem_delete(shm_id, comp_id);
            hal_exit(comp_id);
            return 1;
        }
    }
    tp3_log_switch();
    /* into session.txt, where tp3log reads it */
    if (jerk_say) {
        fputs(jerk_say, stderr);
    }
    if (ranked) keep_turns();
    time_init(ranked);
    hal_ready(comp_id);

    tp3_intake_ring *in = &shm->intake;
    tp3_ring *out = &segc->chunks;              /* S0: candidates; the checker seals them into Seg-V */
    while (!quit) {
        atomic_fetch_add_explicit(&shm->chunk_hb, 1, memory_order_relaxed);   /* S0: the beat in the Seg-I producer-counter block (H22); orders nothing */
        uint64_t e = atomic_load_explicit(&shm->rt_epoch, memory_order_acquire);
        if (e != epoch) {
            /* a new epoch: everything planned before is gone; RT has
             * flushed the chunk ring and says where the path starts */
            reset_epoch(e, shm->s_base);
            atomic_store_explicit(&shm->wk_epoch, e, memory_order_relaxed);
        }
        if (leave_time() && (quit || atomic_load_explicit(&shm->rt_epoch, memory_order_acquire) != epoch)) {
            continue;
        }
        pace_pass(atomic_load_explicit(&in->prod, memory_order_relaxed));
        reserve_pin();
        if (flush_outbox(out) == 0 && !run_pump(out) && !long_cuts(out)) {
            int waits = 0;              /* a move of a thread waits for the next ones */
            for (;;) {
                uint64_t cons = atomic_load_explicit(&in->cons, memory_order_relaxed);
                uint64_t prod = atomic_load_explicit(&in->prod, memory_order_acquire);
                if (cons == prod) {
                    break;
                }
                /* With a thousand lines waiting this takes a while, and what cannot wait for the last of them comes between two of them: the sign of life for realtime, a Stop,
                 * and a job that is finished: the machine may stand and wait for it */
                atomic_fetch_add_explicit(&shm->chunk_hb, 1, memory_order_relaxed);
                if (atomic_load_explicit(&shm->rt_epoch, memory_order_acquire) != epoch) {
                    waits = 1;
                    break;
                }
                if (leave_time()) {
                    if (quit || atomic_load_explicit(&shm->rt_epoch, memory_order_acquire) != epoch) {
                        waits = 1;
                        break;
                    }
                    cons = atomic_load_explicit(&in->cons, memory_order_relaxed);
                    prod = atomic_load_explicit(&in->prod, memory_order_acquire);
                    if (cons == prod) {
                        break;
                    }
                }
                pace_pass(prod);                /* with thousands of lines waiting the planner stays in this loop for seconds: the clock, the place of the machine and the pace of the lines are followed here as well */
                if (gw_on) {
                    gw_poll(out);
                }
                tp3_intake r = in->slot[cons % TP3_INTAKE_SLOTS];
                if (r.epoch < epoch) {
                    atomic_store_explicit(&in->cons, cons + 1, memory_order_release);
                    continue;           /* aborted program */
                }
                if (r.epoch > epoch) {
                    break;              /* read the new epoch first */
                }
                const int alone = rev_alone(in, cons, prod, &r);
                if (alone < 0 || !thread_ahead(in, cons, prod) || !run_ahead(in, cons, prod)) {
                    waits = 1;
                    break;
                }
                if (alone) {
                    r.sync = TC_SYNC_VELOCITY;      /* in this copy only: its speed follows the spindle, realtime plays it itself */
                }
                /* a move that cannot be planned is refused (C7): RT stops at the end of what is published, nothing is
                 * improvised, and it faults on the refusal chunk with a message; the program waits for an abort */
                if (pilot_g) {
                    pilot_note_intake(&r);      /* counted before the move is planned, so the chunk it makes sees its own record */
                }
                if (arrive(&r) == 1) {          /* a run of short lines before it goes out first, the record comes again */
                    if (run_pump(out) || long_cuts(out)) {
                        break;
                    }
                    continue;
                }
                atomic_store_explicit(&in->cons, cons + 1, memory_order_release);
                if (flush_outbox(out) != 0 || run_pump(out) || long_cuts(out)) {
                    break;
                }
            }
            if (!waits) end_of_path(end_iseq_load());
            if (!waits) deadline();
            flush_outbox(out);
        }
        if (gw_on) {
            gw_poll(out);               /* (-G): the held section's terminal fence, plain loads, once per pass */
        }
        if (pilot_g && !pilot_reported) {   /* a section the producer ended short is said once, through the logger ring (a plain load, never a wait) */
            tp3p_res pr;
            if (tp3_prod_poll(&pr)) {
                pilot_reported = 1;
                if (pr.abort_why) {
                    loop_msg(LM_PRODAB, pilot_r.iseq, (double)pr.abort_why, (double)pr.entries, (double)pr.rows, (double)pr.gen_code);
                }
            }
        }
        if (gw_on && gw_posted && !gw_reported) {   /* (-G): a job the producer ended short is said once, through the logger ring (a plain load, never a wait) */
            tp3p_res pr;
            if (tp3_prod_poll(&pr)) {
                gw_reported = 1;
                if (pr.abort_why) {
                    loop_msg(LM_GPRODAB, gw_iseq, (double)pr.abort_why, (double)pr.entries, (double)pr.rows,
                             (double)pr.gen_code + 4096.0 * (double)pr.gen_reason);    /* code and sub-reason */
                }
            }
        }
        sleep_ms(1);
    }
    if (keeper_on) pthread_join(keeper_thr, 0);     /* it looks at quit every TURN_LOOK_MS at least */
    int stalled = 0, abandoned = 0;
    /* at exit the logger drains first (it needs only stderr) and the fallback summary is printed BEFORE the wait for the log
     * writer: a stalled log target can no longer cost the summary. The wait for the logger is at most 1 s, the one for the writer at most 2 s, and a
     * writer that has not finished then is abandoned: the planner leaves without it and with exit code 2 (the end of the log is lost; the pin says
     * PLOG_ABANDON until hal_exit, the message on stderr after the summary) */
    if (getenv("TP3_P44P46_STATS")) {   /* the receipts of the P46 fence (here) and of the P44 fence (the section wire), kept apart; evidence only, off unless asked */
        const tp3g_cert_rcpt *wr = &gw_wire.rcpt;
        fprintf(stderr, "TP3_FENCES p46 chunks %llu regions %llu bands2 %llu refused_region %llu refused_band2 %llu skip_nolim %llu dead %d | p44 sections %llu cell_pairs %llu win_start %llu "
                "win_int %llu win_end %llu skip_stop_start %llu refused_cell %llu refused_win_start %llu refused_win_int %llu refused_win_end %llu skip_nolim %llu skip_over %llu\n",
                (unsigned long long)p46_rc.chunks, (unsigned long long)p46_rc.regions, (unsigned long long)p46_rc.bands2, (unsigned long long)p46_rc.refused[TP3G_CERT_REGION],
                (unsigned long long)p46_rc.refused[TP3G_CERT_BAND2], (unsigned long long)p46_rc.skip_nolim, p46_dead, (unsigned long long)wr->sections, (unsigned long long)wr->cell_pairs,
                (unsigned long long)wr->win_start, (unsigned long long)wr->win_int, (unsigned long long)wr->win_end, (unsigned long long)wr->skip_stop_start,
                (unsigned long long)wr->refused[TP3G_CERT_CELL], (unsigned long long)wr->refused[TP3G_CERT_WIN_START], (unsigned long long)wr->refused[TP3G_CERT_WIN_INT],
                (unsigned long long)wr->refused[TP3G_CERT_WIN_END], (unsigned long long)wr->skip_nolim, (unsigned long long)wr->skip_over);
    }
    atomic_store_explicit(&plq_stop, 1, memory_order_release);
    atomic_store_explicit(&fbq_stop, 1, memory_order_release);
    {
        int w;
        for (w = 0; w < 1000 && fbq_on && !atomic_load_explicit(&fbq_done, memory_order_acquire); w++) {
            struct timespec ts = { 0, 1000000L };
            nanosleep(&ts, 0);
        }
        if (fbq_on) {
            if (atomic_load_explicit(&fbq_done, memory_order_acquire)) {
                pthread_join(fbq_thr, 0);
            } else {
                stalled = 1;            /* stderr itself is stalled: nothing more is printed */
            }
        }
    }
    if (!stalled) {
        fprintf(stderr, "tp3planner: starvation fallbacks in this run: %llu (logged %llu, dropped %llu)\n", (unsigned long long)fallbacks,
                (unsigned long long)atomic_load_explicit(&fbq_logged, memory_order_relaxed),
                (unsigned long long)atomic_load_explicit(&fbq_dropped, memory_order_relaxed));
        if (atomic_load_explicit(&lmq_logged, memory_order_relaxed) || atomic_load_explicit(&lmq_dropped, memory_order_relaxed)) {
            fprintf(stderr, "tp3planner: messages of the planning path: logged %llu, dropped %llu\n",
                    (unsigned long long)atomic_load_explicit(&lmq_logged, memory_order_relaxed),
                    (unsigned long long)atomic_load_explicit(&lmq_dropped, memory_order_relaxed));
        }
        x3_exit_report();               /* the need gate's counts, once at exit (always) */
    }
    {
        int w;
        for (w = 0; w < 2000 && plq_thr_ok && !atomic_load_explicit(&plq_done, memory_order_acquire); w++) {
            struct timespec ts = { 0, 1000000L };
            nanosleep(&ts, 0);
        }
        if (plq_thr_ok) {
            if (atomic_load_explicit(&plq_done, memory_order_acquire)) {
                pthread_join(plq_thr, 0);
                free(plq);                      /* the file is closed: its ring and its stdio buffer may go */
                plq = 0;
                free(publog_buf);
                publog_buf = 0;
            } else {
                abandoned = 1;
                plog_stop(PLOG_ABANDON, 0, 0, 1);
                if (!stalled) {
                    fprintf(stderr, "tp3planner: TP3_PUBLOG writer did not finish in 2 s (stalled target?); the end of the log is lost\n");
                }
            }
        }
        if (!stalled && !abandoned) {
            plog_report();              /* a reason the logger thread did not print (it had ended): a close error at the end */
        }
    }
    atomic_store_explicit(&plq_pin_off, 1, memory_order_release);
    if (pilot_g) {      /* the producer thread and the drain end, the trace is written, before the segments go */
        uint64_t dropped = tp3_prod_stop();
        if (!stalled && dropped) {
            fprintf(stderr, "tp3planner: -g pilot: %llu producer trace events dropped\n", (unsigned long long)dropped);
        }
    }
    if (gw_on) {        /* (-G): the producer thread and the drain end, the trace is written, before the segments go; then the hook's line (off the loop) */
        tp3_prod_route(gw_nclosed, gw_npost, gw_ftail - gw_fhead, gw_nterm, gw_term_e, gw_last.iseq_last, gw_reason);   /* the route receipt for OUT.id, before the join and the write */
        uint64_t dropped = tp3_prod_stop();
        if (!stalled) {
            if (dropped) {
                fprintf(stderr, "tp3planner: -G: %llu producer trace events dropped\n", (unsigned long long)dropped);
            }
            fprintf(stderr, "tp3planner: -G: sections offered %llu, job posted %d, refusal %s (code %.0f, detail %.0f), chunks refused by the wire %llu,"
                    " sections abandoned %llu, chunks after the hook closed %llu, closed section held for its terminal fence at exit %d\n",
                    (unsigned long long)gw_wire.nsec, gw_posted, gw_reason > 0 && gw_reason < GW_R_N ? gw_text[gw_reason] : "none", gw_code, gw_detail,
                    (unsigned long long)gw_wire.nlost, (unsigned long long)gw_wire.nabandon, (unsigned long long)gw_after, gw_hold.on);
            fprintf(stderr, "tp3planner: -G: TP3_LOG multi-job route: jobs closed %llu, jobs posted %llu, queued at exit %llu, terminal fence met %llu (last iseq %llu)\n",
                    (unsigned long long)gw_nclosed, (unsigned long long)gw_npost, (unsigned long long)(gw_ftail - gw_fhead), (unsigned long long)gw_nterm,
                    (unsigned long long)gw_last.iseq_last);
            fprintf(stderr, "tp3planner: -G: refusals %llu (reopened by a higher epoch %llu), drain of closed jobs ended early %d, forced pre-cut stops (A2) %llu\n",
                    (unsigned long long)gw_nrefuse, (unsigned long long)gw_nreopen, gw_drain_dead, (unsigned long long)gw_nprecut);
        }
    }
    rtapi_shmem_delete(segc_id, comp_id);
    rtapi_shmem_delete(shm_id, comp_id);
    hal_exit(comp_id);
    if (abandoned) {
        _exit(2);                       /* an abandoned writer: nonzero; exit would flush the log's stdio buffer and wait for the stalled writer */
    }
    if (stalled) {
        _exit(0);
    }
    return 0;
}
