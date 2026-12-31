/********************************************************************
* Description: tp3_two.c
*   Two planners in one module.
*
*   The split planner (tp3mod.c) drives every move but those it cannot
*   drive: the turn of a locking rotary axis, and moves in joint space
*   (G53.4 to G53.7). These go to LinuxCNC's own planner, which is built
*   in here unchanged (src/emc/tp, under other names: tp3_names.h). It
*   also drives probe moves (G38.2 to G38.5), because it begins to brake
*   at once after the contact, and what the program gives it, up to the
*   next G64 R3: with limited jerk behind a G64 R above 0, without behind a
*   G64 R0, there only on a machine whose file asks for limited jerk.
*
*   Both have a queue and a state of their own. One of the two drives,
*   and only that one gets moves. When a move comes for the other one, it
*   waits here with all that comes behind it, and the queue is reported
*   full. The one that drives finishes what it has and stands. Then the
*   other one takes over at that place and gets what waited, one move in
*   a servo cycle. So every change is a stop, and every part of a program
*   runs as it would alone.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#include <rtapi.h>
#include <rtapi_math.h>
#include <posemath.h>
#include <emcpose.h>
#include <motion_types.h>
#include "../motion/motion.h"
#include "../tp/tp.h"
#include "tp3_seg.h"                     /* TP3_TERM_DISTANCE */

#define TWO(f) extern __typeof__(f) own_##f, stk_##f
TWO(tcqFull); TWO(tpAbort); TWO(tpActiveDepth); TWO(tpAddCircle); TWO(tpAddLine); TWO(tpAddRigidTap); TWO(tpClear); TWO(tpCreate);
TWO(tpGetExecId); TWO(tpGetExecTag); TWO(tpGetGoalPos); TWO(tpGetMotionType); TWO(tpGetPos); TWO(tpIsDone); TWO(tpMotData);
TWO(tpMotFunctions); TWO(tpPause); TWO(tpQueueDepth); TWO(tpResume); TWO(tpRunCycle); TWO(tpSetAmax); TWO(tpSetAout);
TWO(tpSetCycleTime); TWO(tpSetDout); TWO(tpSetId); TWO(tpSetPos); TWO(tpSetRunDir); TWO(tpSetSpindleSync); TWO(tpSetTermCond);
TWO(tpSetVlimit); TWO(tpSetVmax);
extern __typeof__(tpMotKinematics) own_tpMotKinematics;
extern __typeof__(tpEndOfPath) own_tpEndOfPath;
int tp3_program_over(void);             /* tp3mod.c: a fault has ended the program, Task has not heard of it yet */
int tp3_again(void);                    /* tp3mod.c: a limit was lowered, the axes stop and what is left is calculated again: until then everything new waits here */
extern __typeof__(tpAddJointLine) stk_tpAddJointLine;
extern __typeof__(tpGetJointPos) stk_tpGetJointPos;
extern __typeof__(tpTakeJointEnd) stk_tpTakeJointEnd;
extern __typeof__(tpJointSegmentsQueued) stk_tpJointSegmentsQueued;
extern __typeof__(tpGetQueueEndJoints) stk_tpGetQueueEndJoints;

enum { OWN, STK };                      /* the split planner, LinuxCNC's own */
enum { C_LINE, C_ARC, C_TAP, C_JOINTS, C_SETTING, C_TERM = C_SETTING, C_SYNC, C_AOUT, C_DOUT, C_END };  /* below C_SETTING: moves */

typedef struct {                        /* one call from motion, as it came */
    int what, who, id;                  /* who: the planner that is to drive it */
    int type;                           /* the trapezoidal (0) or the jerk-limited way (1), as it was programmed; -1 = nobody has said it */
    EmcPose end;
    PmCartesian center, normal;
    int turn, canon, rotary, joints, n[3];
    double vel, maxvel, acc, jerk, vlim, scale, d[2];
    unsigned char enables;
    char atspeed;
    struct state_tag_t tag;
    double from[EMCMOT_MAX_JOINTS], to[EMCMOT_MAX_JOINTS];
} call_t;

#define WAIT_N 64u                      /* LinuxCNC may send up to 20 moves after it was told that the queue is full (tcqFull), and settings between them */
static call_t later[WAIT_N];            /* what waits */
static unsigned wa, wb;                 /* later[wa .. wb - 1], a ring */
static TP_STRUCT stk;                   /* the state of LinuxCNC's planner; motion hands over that of the split planner */
static emcmot_status_t *status;
static int who;                         /* the one that drives */
static int asked = -1, start = -1;      /* the way asked for now (machine file, then G64 R): 0, 1 or SPLIT, and the one of the machine file */
static int next_id;
static int paused;                      /* the operator's Pause, until Resume or until nothing is queued any more */

#define SPLIT 3                         /* G64 R3: the split planner, with limited jerk */

#define DO(f, ...) (who ? stk_##f(&stk, ##__VA_ARGS__) : own_##f(tp, ##__VA_ARGS__))

static int waits(void) { return wa != wb; }
static int is_move(const call_t *c) { return c->what < C_SETTING; }

/* the planner for an ordinary move: LinuxCNC's own where the program asks for it (its jerk-limited way, or none where the machine file limits the jerk), and where the velocity slider measures the move in another way than the split planner
 * (scale not 0 and not 1: only on a machine whose [AXIS_x]TYPE is not that of the letter) */
static int by_type(double scale) { return asked == 1 || (asked == 0 && start == 1) || (scale != 0.0 && fabs(scale - 1.0) > 1e-9) ? STK : OWN; }

/* the way for planner_type, which knows only 0 and 1 */
static int way(void) { return asked == SPLIT ? 1 : asked; }

/* can the planner that drives take it now? Both look at the way (planner_type) while they drive: another way is a change, too */
static int fits(const call_t *c) { return c->who == who && (c->type < 0 || status->planner_type == c->type); }

/* one call for the planner that drives; settings for both, so that they are there at a change */
static int give(TP_STRUCT * const tp, const call_t *c)
{
    int rc = 0;
    if (is_move(c)) {
        if (c->type >= 0) {
            status->planner_type = c->type;     /* the split planner notes it with every move */
        }
        DO(tpSetId, c->id);
    }
    switch (c->what) {
    case C_LINE:
        rc = DO(tpAddLine, c->end, c->canon, c->vel, c->maxvel, c->acc, c->jerk, c->vlim, c->enables, c->atspeed, c->rotary, c->tag);
        break;
    case C_ARC:
        rc = DO(tpAddCircle, c->end, c->center, c->normal, c->turn, c->canon, c->vel, c->maxvel, c->acc, c->jerk, c->vlim, c->enables, c->atspeed, c->tag);
        break;
    case C_TAP:
        rc = DO(tpAddRigidTap, c->end, c->vel, c->maxvel, c->acc, c->jerk, c->enables, c->scale, c->tag);
        break;
    case C_JOINTS:
        rc = stk_tpAddJointLine(&stk, c->from, c->to, c->joints, c->end, c->canon, c->vel, c->maxvel, c->acc, c->jerk, c->enables, c->tag);
        break;
    case C_TERM: {
        const int far = c->n[0] == TP3_TERM_DISTANCE;           /* G64.1, a distance: only the split planner knows it, the other one stops at the corners then */
        const int o = own_tpSetTermCond(tp, c->n[0], c->d[0], c->d[1]);
        const int s = stk_tpSetTermCond(&stk, far ? TC_TERM_COND_STOP : c->n[0], far ? 0.0 : c->d[0], c->d[1]);
        rc = who ? s : o;
        break;
    }
    case C_SYNC: {
        const int o = own_tpSetSpindleSync(tp, c->n[0], c->d[0], c->n[1], c->d[1]), s = stk_tpSetSpindleSync(&stk, c->n[0], c->d[0], c->n[1], c->d[1]);
        rc = who ? s : o;
        break;
    }
    case C_AOUT:
        rc = DO(tpSetAout, (unsigned char)c->n[0], c->d[0], c->d[1]);
        break;
    case C_DOUT:
        rc = DO(tpSetDout, c->n[0], (unsigned char)c->n[1], (unsigned char)c->n[2]);
        break;
    case C_END:
        rc = who ? 0 : own_tpEndOfPath(tp);
        break;
    }
    return rc;
}

/* every call from motion comes here: on to the planner that drives, or to the others that wait (for a change of the planner, or while the rest of the program is calculated again). The first one that waits says that nothing more comes for the one that drives: it may finish its last move */
static int take(TP_STRUCT * const tp, const call_t *c)
{
    if (is_move(c) && tp3_program_over()) {
        return -1;
    }
    if (!waits() && !tp3_again() && (!is_move(c) || fits(c))) {
        return give(tp, c);
    }
    if (wb - wa == WAIT_N) {
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: too many moves came while the planner changes\n");
        status->plannerFault = 1;       /* motion ends the program: a setting that is lost must not go unseen */
        return -1;
    }
    later[wb % WAIT_N] = *c;
    if (wb++ == wa && who == OWN && !tp3_again()) {
        own_tpEndOfPath(tp);
    }
    return 0;
}

/* the other planner goes on where this one stands */
static void change(TP_STRUCT * const tp, int to)
{
    TP_STRUCT * const from = who ? &stk : tp, * const into = to ? &stk : tp;
    EmcPose at;
    if (from == into) {
        return;                         /* the same one with another way */
    }
    DO(tpGetPos, &at);
    who = to;
    if (who == OWN) {
        tp->spindle.waiting_for_atspeed = MOTION_INVALID_ID;    /* so far those of the other one, for motion */
    }
    into->reverse_run = TC_DIR_FORWARD; /* what it had before is long over: new moves run forward */
    into->execTag = from->execTag;      /* until it runs a move itself: at a Stop LinuxCNC gives the interpreter its words back from this tag */
    DO(tpSetPos, &at);
    into->syncdio = from->syncdio;      /* the outputs that wait for the next move (M62 to M65) */
    from->syncdio.anychanged = 0;
    from->syncdio.dio_mask = 0;
    from->syncdio.aio_mask = 0;
}

/* what waits is not driven any more. The corner mode counts all the same: the interpreter shows it, and nobody sends it again */
static void drop(TP_STRUCT * const tp)
{
    for (; waits(); wa++) {
        if (later[wa % WAIT_N].what == C_TERM) {
            give(tp, &later[wa % WAIT_N]);
        }
    }
    paused = 0;
}

/* a cut without a way was to wait for the spindle: the next one does, as motion has it (is_feed_type) */
static void next_at_speed(void)
{
    unsigned k;
    for (k = wa + 1u; k != wb; k++) {
        call_t *c = &later[k % WAIT_N];
        if (c->what <= C_ARC && (c->canon == EMC_MOTION_TYPE_FEED || c->canon == EMC_MOTION_TYPE_ARC || c->canon == EMC_MOTION_TYPE_PROBING)) {
            c->atspeed = 1;
            return;
        }
    }
    status->atspeed_next_feed = 1;
}

/* once in a servo cycle: what waits goes on, one move at most */
static void go_on(TP_STRUCT * const tp)
{
    const call_t *c = &later[wa % WAIT_N];
    int moves = 0, rc;
    if (is_move(c) && !fits(c)) {
        if (!DO(tpIsDone) || DO(tpQueueDepth) != 0) {
            if (who == OWN) {
                own_tpEndOfPath(tp);    /* again: what was said before the rest was calculated anew went with the old path */
            }
            return;
        }
        change(tp, c->who);
        if (c->type >= 0) {
            status->planner_type = c->type;
        }
        return;                         /* it stands there for one cycle */
    }
    while (waits()) {
        c = &later[wa % WAIT_N];
        if (is_move(c) && (!fits(c) || moves++)) {
            break;
        }
        rc = give(tp, c);
        if (rc < 0 && is_move(c)) {
            rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: the move at line %d is refused\n", c->id);
            drop(tp);
            status->plannerFault = 1;   /* motion ends the program, as for every other move that is refused */
            return;
        }
        if (rc > 0 && c->atspeed) {     /* a move without a way, no fault */
            next_at_speed();
        }
        wa++;
    }
    if (paused) {
        DO(tpPause);                    /* a planner without moves forgets it */
    }
    if (who == OWN && waits() && !fits(c)) {
        own_tpEndOfPath(tp);            /* the last one for a while */
    }
}

/* ------------------------------------------------- what motion calls */

void tpMotFunctions(void (*pDioWrite)(int, char), void (*pAioWrite)(int, double), void (*pSetRotaryUnlock)(int, int), int (*pGetRotaryUnlock)(int),
                    double (*paxis_get_vel_limit)(int), double (*paxis_get_acc_limit)(int))
{
    own_tpMotFunctions(pDioWrite, pAioWrite, pSetRotaryUnlock, pGetRotaryUnlock, paxis_get_vel_limit, paxis_get_acc_limit);
    stk_tpMotFunctions(pDioWrite, pAioWrite, pSetRotaryUnlock, pGetRotaryUnlock, paxis_get_vel_limit, paxis_get_acc_limit);
}

void tpMotData(emcmot_status_t *pstatus, emcmot_config_t *pconfig)
{
    status = pstatus;
    own_tpMotData(pstatus, pconfig);
    stk_tpMotData(pstatus, pconfig);
}

void tpMotKinematics(int (*pinverse)(const EmcPose *, double *, const unsigned long *, unsigned long *),
                     int (*pforward)(const double *, EmcPose *, const unsigned long *, unsigned long *),
                     double (*pjoint_vel_limit)(int), double (*pjoint_acc_limit)(int), double (*pjoint_jerk_limit)(int), double (*paxis_jerk_limit)(int))
{
    own_tpMotKinematics(pinverse, pforward, pjoint_vel_limit, pjoint_acc_limit, pjoint_jerk_limit, paxis_jerk_limit);
}

int tpCreate(TP_STRUCT * const tp, int size, int id)
{
    const int rc = own_tpCreate(tp, size, id);
    return stk_tpCreate(&stk, size, id) != 0 ? -1 : rc;
}

int tpClear(TP_STRUCT * const tp)
{
    drop(tp);
    who = OWN;
    stk_tpClear(&stk);
    stk.spindle.waiting_for_index = MOTION_INVALID_ID;          /* it waits for nothing any more */
    stk.spindle.waiting_for_atspeed = MOTION_INVALID_ID;
    return own_tpClear(tp);
}

int tpSetPos(TP_STRUCT *tp, EmcPose const * const pos)
{
    if (who && !stk_tpIsDone(&stk)) {   /* while its moves run or wait (a kinematics switch by its pin): as LinuxCNC's planner does it alone, they go on from the new place */
        own_tpSetPos(tp, pos);
        return stk_tpSetPos(&stk, pos);
    }
    if (waits()) {                      /* moves that would be lost: own_tpSetPos looks after those of its own queue */
        rtapi_print_msg(RTAPI_MSG_ERR, "tp3mod: the position was set anew while moves were waiting (a kinematics switch?): the program ends\n");
        status->plannerFault = 1;
    }
    drop(tp);
    change(tp, OWN);
    return own_tpSetPos(tp, pos);
}

int tpAbort(TP_STRUCT *tp)
{
    const int moves = tpQueueDepth(tp) != 0;                    /* with those that wait */
    drop(tp);
    /* a stop with moves in the queue ends every synchronization, as in LinuxCNC; without moves only a thread: the call that ends it went with the rest. Each planner knows only its own queue: here for both */
    if (moves || tp->synchronized == TC_SYNC_POSITION) {
        tp->synchronized = TC_SYNC_NONE;
        stk.synchronized = TC_SYNC_NONE;
    }
    if (who) {
        stk_tpAbort(&stk);
    }
    return own_tpAbort(tp);
}

int tpRunCycle(TP_STRUCT *tp, long period)
{
    int rc;
    if (who == OWN) {
        rc = own_tpRunCycle(tp, period);
    } else {
        /* the split planner runs on without moves: its planner and checker want to see that realtime is there. What it writes into motion's status then must leave no trace: the other one counts on what it wrote there before */
        const emcmot_status_t *s = status;
        const int len = s->tcqlen, sync = s->spindleSync;
        const unsigned char enables = s->enables_queued;
        const double v = s->current_vel, a = s->current_acc, j = s->current_jerk, req = s->requested_vel, dist = s->distance_to_go;
        const EmcPose dtg = s->dtg;
        const PmCartesian dir = s->current_dir;
        tp->reverse_run = TC_DIR_FORWARD;
        own_tpRunCycle(tp, period);
        status->tcqlen = len;
        status->spindleSync = sync;
        status->enables_queued = enables;
        status->current_vel = v;
        status->current_acc = a;
        status->current_jerk = j;
        status->requested_vel = req;
        status->distance_to_go = dist;
        status->dtg = dtg;
        status->css_ahead = 0.0;                /* LinuxCNC's own planner drives: the spindle follows X, as in LinuxCNC */
        status->current_dir = dir;
        rc = stk_tpRunCycle(&stk, period);
        tp->reverse_run = stk.reverse_run;      /* motion looks at these two itself */
        tp->spindle.waiting_for_atspeed = stk.spindle.waiting_for_atspeed;
    }
    if (waits()) {
        if (!status->plannerFault && !status->syncOverrunSpindle && !tp3_again()) {    /* a fault of this very cycle: motion calls tpAbort now, which drops what waits */
            go_on(tp);
        }
    } else if (DO(tpQueueDepth) == 0) {
        paused = 0;
    }
    return rc;
}

/* the way for the moves to come: LinuxCNC's own planner, 0 = trapezoidal, 1 = with limited jerk, or the split planner. The first call comes from the machine file, where 1 is the split planner; the others from G64 R. A machine without jerk limits has only the first, and the split planner drives it as well */
int tpSetPlanner(TP_STRUCT * const tp, int type)
{
    if (start < 0) {
        start = type;
        if (type == 1) {
            type = SPLIT;
        }
    }
    asked = type;
    if (tpIsDone(tp) && tpQueueDepth(tp) == 0) {
        status->planner_type = way();
    }
    return 0;
}

int tpSetCycleTime(TP_STRUCT *tp, double secs) { stk_tpSetCycleTime(&stk, secs); return own_tpSetCycleTime(tp, secs); }
int tpSetVmax(TP_STRUCT *tp, double vmax, double ini_maxvel) { stk_tpSetVmax(&stk, vmax, ini_maxvel); return own_tpSetVmax(tp, vmax, ini_maxvel); }
int tpSetVlimit(TP_STRUCT *tp, double limit) { stk_tpSetVlimit(&stk, limit); return own_tpSetVlimit(tp, limit); }
int tpSetAmax(TP_STRUCT *tp, double amax) { stk_tpSetAmax(&stk, amax); return own_tpSetAmax(tp, amax); }
struct state_tag_t tpGetExecTag(TP_STRUCT * const tp) { return DO(tpGetExecTag); }
int tpGetMotionType(TP_STRUCT * const tp) { return DO(tpGetMotionType); }
int tpGetPos(TP_STRUCT const * const tp, EmcPose * const pos) { return DO(tpGetPos, pos); }
int tpActiveDepth(TP_STRUCT * const tp) { return DO(tpActiveDepth); }
int tpIsDone(TP_STRUCT * const tp) { return !waits() && DO(tpIsDone); }
int tcqFull(TC_QUEUE_STRUCT const * const tcq) { return waits() || (who ? stk_tcqFull(&stk.queue) : own_tcqFull(tcq)); }

int tpSetId(TP_STRUCT *tp, int id)
{
    (void)tp;
    next_id = id;                       /* goes with the move */
    return 0;
}

/* the line that runs; during a change the one that comes next, so that a single step does not end there */
int tpGetExecId(TP_STRUCT *tp)
{
    const int id = DO(tpGetExecId);
    return id == 0 && waits() ? later[wa % WAIT_N].id : id;
}

int tpPause(TP_STRUCT *tp)
{
    paused = 1;
    return DO(tpPause);
}

int tpResume(TP_STRUCT *tp)
{
    paused = 0;
    return DO(tpResume);
}

/* the last move that waits, or 0 */
static const call_t *last_move(void)
{
    unsigned k;
    for (k = wb; k != wa; k--) {
        if (is_move(&later[(k - 1u) % WAIT_N])) {
            return &later[(k - 1u) % WAIT_N];
        }
    }
    return 0;
}

int tpGetGoalPos(TP_STRUCT const * const tp, EmcPose * const pos)
{
    const call_t *c = last_move();
    if (c) {
        *pos = c->end;
        return 0;
    }
    return DO(tpGetGoalPos, pos);
}

int tpQueueDepth(TP_STRUCT * const tp)
{
    int n = DO(tpQueueDepth);
    unsigned k;
    for (k = wa; k != wb; k++) {
        n += is_move(&later[k % WAIT_N]);
    }
    return n;
}

int tpSetRunDir(TP_STRUCT * const tp, tc_direction_t dir)
{
    const int rc = DO(tpSetRunDir, dir);
    if (rc == 0 && who) {
        tp->reverse_run = stk.reverse_run;
    }
    return rc;
}

int tpEndOfPath(TP_STRUCT * const tp)
{
    const call_t c = { .what = C_END };
    return take(tp, &c);
}

int tpSetTermCond(TP_STRUCT *tp, int cond, double tolerance, double angular_tolerance)
{
    const call_t c = { .what = C_TERM, .n = { cond }, .d = { tolerance, angular_tolerance } };
    return take(tp, &c);
}

int tpSetSpindleSync(TP_STRUCT * const tp, int spindle, double ratio, int mode, double angular_offset_degrees)
{
    const call_t c = { .what = C_SYNC, .n = { spindle, mode }, .d = { ratio, angular_offset_degrees } };
    return take(tp, &c);
}

int tpSetAout(TP_STRUCT * const tp, unsigned char index, double first, double last)
{
    const call_t c = { .what = C_AOUT, .n = { index }, .d = { first, last } };
    return take(tp, &c);
}

int tpSetDout(TP_STRUCT * const tp, int index, unsigned char first, unsigned char last)
{
    const call_t c = { .what = C_DOUT, .n = { index, first, last } };
    return take(tp, &c);
}

int tpAddLine(TP_STRUCT * const tp, EmcPose end, int canon_motion_type, double vel, double ini_maxvel, double acc, double ini_maxjerk, double vlimit_scale,
              unsigned char enables, char atspeed, int indexrotary, struct state_tag_t tag)
{
    const call_t c = { .what = C_LINE, .who = indexrotary >= 0 || canon_motion_type == EMC_MOTION_TYPE_PROBING ? STK : by_type(vlimit_scale), .id = next_id, .type = way(), .end = end, .canon = canon_motion_type, .vel = vel, .maxvel = ini_maxvel,
                       .acc = acc, .jerk = ini_maxjerk, .vlim = vlimit_scale, .enables = enables, .atspeed = atspeed, .rotary = indexrotary, .tag = tag };
    return take(tp, &c);
}

int tpAddCircle(TP_STRUCT * const tp, EmcPose end, PmCartesian center, PmCartesian normal, int turn, int canon_motion_type, double vel, double ini_maxvel, double acc,
                double ini_maxjerk, double vlimit_scale, unsigned char enables, char atspeed, struct state_tag_t tag)
{
    const call_t c = { .what = C_ARC, .who = by_type(vlimit_scale), .id = next_id, .type = way(), .end = end, .center = center, .normal = normal, .turn = turn, .canon = canon_motion_type, .vel = vel,
                       .maxvel = ini_maxvel, .acc = acc, .jerk = ini_maxjerk, .vlim = vlimit_scale, .enables = enables, .atspeed = atspeed, .tag = tag };
    return take(tp, &c);
}

int tpAddRigidTap(TP_STRUCT * const tp, EmcPose end, double vel, double ini_maxvel, double acc, double ini_maxjerk, unsigned char enables, double scale, struct state_tag_t tag)
{
    const call_t c = { .what = C_TAP, .who = by_type(1.0), .id = next_id, .type = way(), .end = end, .vel = vel, .maxvel = ini_maxvel, .acc = acc, .jerk = ini_maxjerk, .enables = enables,
                       .scale = scale, .tag = tag };
    return take(tp, &c);
}

int tpAddJointLine(TP_STRUCT * const tp, const double *from, const double *to, int num_joints, EmcPose world_end, int canon_motion_type, double vel, double ini_maxvel, double acc,
                   double ini_maxjerk, unsigned char enables, struct state_tag_t tag)
{
    call_t c = { .what = C_JOINTS, .who = STK, .id = next_id, .type = way(), .end = world_end, .canon = canon_motion_type, .joints = num_joints, .vel = vel, .maxvel = ini_maxvel,
                 .acc = acc, .jerk = ini_maxjerk, .enables = enables, .tag = tag };
    int i;
    if (num_joints < 1 || num_joints > EMCMOT_MAX_JOINTS) {
        return -1;
    }
    for (i = 0; i < num_joints; i++) {
        c.from[i] = from[i];
        c.to[i] = to[i];
    }
    return take(tp, &c);
}

int tpGetJointPos(TP_STRUCT const * const tp, double * const joints)
{
    (void)tp;
    return who ? stk_tpGetJointPos(&stk, joints) : 0;
}

int tpTakeJointEnd(TP_STRUCT * const tp, double * const joints)
{
    (void)tp;
    return stk_tpTakeJointEnd(&stk, joints);    /* also in the cycle of the change */
}

int tpJointSegmentsQueued(TP_STRUCT const * const tp)
{
    int n = stk_tpJointSegmentsQueued(&stk);
    unsigned k;
    (void)tp;
    for (k = wa; k != wb; k++) {
        n += later[k % WAIT_N].what == C_JOINTS;
    }
    return n;
}

/* the joints at the end of the queue; known when its last move is one in joint space */
int tpGetQueueEndJoints(TP_STRUCT const * const tp, double * const joints)
{
    const call_t *c = last_move();
    int i;
    (void)tp;
    if (!c) {
        return who ? stk_tpGetQueueEndJoints(&stk, joints) : 0;
    }
    for (i = 0; c->what == C_JOINTS && i < EMCMOT_MAX_JOINTS; i++) {
        joints[i] = c->to[i];
    }
    return c->what == C_JOINTS;
}

EXPORT_SYMBOL(tpMotFunctions);
EXPORT_SYMBOL(tpMotData);
EXPORT_SYMBOL(tpMotKinematics);
EXPORT_SYMBOL(tpAbort);
EXPORT_SYMBOL(tpActiveDepth);
EXPORT_SYMBOL(tpAddCircle);
EXPORT_SYMBOL(tpAddJointLine);
EXPORT_SYMBOL(tpAddLine);
EXPORT_SYMBOL(tpAddRigidTap);
EXPORT_SYMBOL(tpClear);
EXPORT_SYMBOL(tpCreate);
EXPORT_SYMBOL(tpEndOfPath);
EXPORT_SYMBOL(tpGetExecId);
EXPORT_SYMBOL(tpGetExecTag);
EXPORT_SYMBOL(tpGetGoalPos);
EXPORT_SYMBOL(tpGetJointPos);
EXPORT_SYMBOL(tpGetMotionType);
EXPORT_SYMBOL(tpGetPos);
EXPORT_SYMBOL(tpGetQueueEndJoints);
EXPORT_SYMBOL(tpIsDone);
EXPORT_SYMBOL(tpJointSegmentsQueued);
EXPORT_SYMBOL(tpPause);
EXPORT_SYMBOL(tpQueueDepth);
EXPORT_SYMBOL(tpResume);
EXPORT_SYMBOL(tpRunCycle);
EXPORT_SYMBOL(tpSetAmax);
EXPORT_SYMBOL(tpSetAout);
EXPORT_SYMBOL(tpSetCycleTime);
EXPORT_SYMBOL(tpSetDout);
EXPORT_SYMBOL(tpSetId);
EXPORT_SYMBOL(tpSetPlanner);
EXPORT_SYMBOL(tpSetPos);
EXPORT_SYMBOL(tpSetRunDir);
EXPORT_SYMBOL(tpSetSpindleSync);
EXPORT_SYMBOL(tpSetTermCond);
EXPORT_SYMBOL(tpSetVlimit);
EXPORT_SYMBOL(tpSetVmax);
EXPORT_SYMBOL(tpTakeJointEnd);
EXPORT_SYMBOL(tcqFull);
