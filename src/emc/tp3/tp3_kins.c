/********************************************************************
* Description: tp3_kins.c
*   What the joints of a machine allow along a piece of path, see
*   tp3_kins.h.
*
*   With P(s) the pose along the piece and J the module's Jacobian there
*   (how fast each joint moves per axis), a joint q moves with
*       q'   = J P'
*       q''  = J P'' + J' P'
*       q''' = J P''' + 2 J' P'' + J'' P'
*   P and its derivatives are the geometry's own formulas; J' and J''
*   are differences of J between points of the piece. The largest value
*   of each, over the points and with what a parabola can bulge between
*   two of them (the rule of LinuxCNC's segment_cap.cc), goes into the
*   joint rows of the limit functions of Luca Toniolo's tpnext, which
*   tpn_geom.c has had from the start (tpnLimitCapsJ, tpnJointLimitsAt):
*   the same sums as for an axis.
*   Do the points show enough? The way a joint really makes from one to
*   the next is known, and its rates there say how long it should be; the
*   same holds for its rates and their rates. Where the two differ,
*   something happens in between (a line close past the middle of a rotary
*   table: the table turns half round on a few hundredths of a
*   millimetre), and the piece is cut in halves until they agree, whatever
*   the feed is. models/kins_look.py of the order has the same steps
*   against exact derivatives.
*   LinuxCNC's library loads the module and reads the machine (the pins of
*   the module, the tool) into its parameter block. It would do so again,
*   pin by pin by name, at every pose it is asked for. Here the block is
*   read once for each configuration, and again when one of those pins has
*   changed (a pivot point set by the program), and the module's own
*   functions are called with it (kins_module.h).
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#include <dlfcn.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"             /* EMC2_RTLIB_DIR, MODULE_EXT */
#include <hal.h>
#include <inifile.h>
#include <kinematics_user.h>

#include "tp3_blend.h"
#include "tp3_kins.h"

#define KN_MAX 128              /* the most intervals a piece is looked at in at once */
#define KN_HALVES 30            /* how often it is halved at the most, and */
#define KN_LOOKS 1000           /* how often it is looked at: beside a pole about 100 are needed (models/kins_look.py), */
#define KN_TURN_LOOKS 32        /* and this often more for every turn of an axis: 17 are needed (models/kins_turns.py), */
#define KN_TURNS 1000           /* for this many turns in one move at the most: beyond them it would take the planner too long */
#define KN_STEP 45.0            /* the most degrees an axis A B C or an arc turns from point to point. Up to four such angles meet in one product of the kinematics: half a turn together, so the points never show the same picture twice */
#define KN_SEE 0.002            /* what the points do not show is less than this share of what they show, or of what the joint may do in one servo cycle */
#define KN_HAIR 1e-6            /* mm or degrees: two places of a joint that are the same (canon's kins_same) */
#define KN_NOISE 1e-14          /* what the differences of J may be off by, per size of J: a hundred times the rounding of a number */
#define KN_NJ KINEMATICS_USER_MAX_JOINTS
#define KN_ENDS 64              /* the ends of the parts of one line where the inverse has stood: two for every part the planner looks at, and it looks at 31 at the most (tp3planner.c, TP3_KPARTS) */

typedef struct {
    double p[TPN_NAX], d1[TPN_NAX], d2[TPN_NAX], d3[TPN_NAX];   /* the pose and its derivatives by s */
} kn_point;
typedef void (*kn_curve)(const void *g, double f, kn_point *k);

typedef struct {
    const tpn_blend *b;
    int deg;
    double t0, t1;
} kn_part;
typedef struct {
    const tpn_geom *g;
    double u0, u1;
} kn_sub;                                       /* the part u0 .. u1 of a line */

static KinematicsUserContext *ctx;             /* the module, loaded by LinuxCNC's library */
static kins_module_info info;                   /* as it describes itself */
static const kins_ops *ops;                     /* the functions of the kinematics type in force */
static const kins_params *machine;              /* the block they are called with */
static tpn_jlim jl;
static double period;                           /* of the servo thread, s */
static hal_query_t pin_type, pin_lim[3][KN_NJ], pin_at[KN_NJ];
static struct {
    hal_query_t q;
    int i;
} geo[KINS_MAX_PARAMS];                         /* the pins of the module, but its tool: pin q is number i of the block */
static int n_geo;
typedef struct {
    double j[EMCMOT_MAX_JOINTS];                /* the joints */
    kins_scratch s;                             /* what the module keeps from call to call */
} kn_seat;
static kn_seat seat;                            /* where the last inverse ended: the next one starts there (one solution, the machine's) */
static int n_looks, looks_may;                  /* on this piece, and how often it may be looked at */
static unsigned long n_asked, n_lowered, n_halved, n_failed, n_by[KN_NJ];
static unsigned long n_cut, n_parts;            /* lines cut into parts, and the parts */
static struct {
    double u;
    kn_seat seat;
} ends[KN_ENDS];                                /* where the inverse stood at u of the line asked for last: its parts start there */
static int n_ends;

static int pin(hal_query_t *q, hal_type_t type, const char *name)
{
    memset(q, 0, sizeof *q);
    q->name = name;
    q->qtype = HAL_QTYPE_PIN;
    q->pp.type = type;
    if (hal_getref_p(q) != 0) {
        q->name = 0;
        return -1;
    }
    return 0;
}

static double value(const hal_query_t *q)
{
    switch (q->pp.type) {
    case HAL_BOOL: return hal_get_bool(q->pp.ref.b) ? 1.0 : 0.0;
    case HAL_SINT: return (double)hal_get_sint(q->pp.ref.s);
    case HAL_UINT: return (double)hal_get_uint(q->pp.ref.u);
    default: return hal_get_real(q->pp.ref.r);
    }
}

/* the value of the word key (it ends with =) among the arguments of the module, or NULL */
static const char *argument(const char *args, const char *key, char *buf, size_t size)
{
    const char *a = strstr(args, key);
    if (!a) {
        return NULL;
    }
    a += strlen(key);
    snprintf(buf, size, "%.*s", (int)strcspn(a, " \t"), a);
    return buf;
}

static int given[2][KN_NJ];                     /* the machine file has a MAX_VELOCITY, a MAX_ACCELERATION for this joint */
static double see[2][KN_NJ];                    /* what LinuxCNC has for it, given or not */

int tp3_kins_open(const char *ini, int n, int comp_id, const char *name, const char **why, void (*line)(const char *, ...))
{
    static const char *const word[3] = { "vel", "acc", "jerk" };
    static const char *const key[2] = { "MAX_VELOCITY", "MAX_ACCELERATION" };
    static const hal_type_t type[4] = { [KINS_PARAM_REAL] = HAL_REAL, [KINS_PARAM_BOOL] = HAL_BOOL, [KINS_PARAM_SINT] = HAL_SINT, [KINS_PARAM_UINT] = HAL_UINT };
    static char nm[4][KN_NJ][HAL_NAME_LEN + 1], gn[KINS_MAX_PARAMS][HAL_NAME_LEN + 1];
    char mod[256], text[512], path[640], coords[64], sparm[64];
    int (*describe)(const char *, const char *, kins_module_info *);
    hal_query_t q;
    void *so, *sym;
    size_t len;
    int i, j;
    *why = 0;
    if (n < 1 || n > KN_NJ) {
        *why = "LinuxCNC's library looks at nine joints at most";
        return -1;
    }
    if (!ini || !*ini || iniFindString(ini, "KINEMATICS", "KINS", mod, sizeof mod) != 0) {
        *why = "the machine file does not name the kinematics module ([KINS]KINEMATICS)";
        return -1;
    }
    len = strcspn(mod, " \t");
    snprintf(text, sizeof text, "%.*s", (int)len, mod);
    memset(&q, 0, sizeof q);
    if (hal_comp_by_name(text, &q) != 0) {
        *why = "the kinematics module named in the machine file ([KINS]KINEMATICS) is not the one that is loaded";
        return -1;
    }
    /* its arguments, as halcmd wrote them down when it loaded the module; never those of the machine file */
    if (!q.comp.insmod) {
        *why = "HAL does not know with which arguments the kinematics module was loaded (halcmd notes them)";
        return -1;
    }
    snprintf(text + len, sizeof text - len, " %s%s", q.comp.insmod,
             strcmp(text, "trivkins") == 0 && !strstr(q.comp.insmod, "coordinates=") ? " coordinates=XYZABCUVW" : "");     /* what trivkins.c takes when it gets none; the library does not know it */
    if (pin(&pin_type, HAL_SINT, "tp3mod.joint-type") != 0) {
        *why = "tp3mod does not show the kinematics type";
        return -1;
    }
    for (j = 0; j < n; j++) {
        for (i = 0; i < 3; i++) {
            snprintf(nm[i][j], sizeof nm[i][j], "tp3mod.joint.%d.%s", j, word[i]);
            if (pin(&pin_lim[i][j], HAL_REAL, nm[i][j]) != 0) {
                *why = "tp3mod does not show the limits of the joints";
                return -1;
            }
        }
        snprintf(sparm, sizeof sparm, "JOINT_%d", j);
        for (i = 0; i < 2; i++) {
            given[i][j] = iniFindString(ini, key[i], sparm, coords, sizeof coords) == 0;
            if (!given[i][j]) {
                line("tp3planner: the machine file gives no %s for joint %d: on a path it counts as without a limit\n", key[i], j);
            }
        }
        snprintf(nm[3][j], sizeof nm[3][j], "joint.%d.pos-cmd", j);
        pin(&pin_at[j], HAL_REAL, nm[3][j]);
    }
    ctx = kinematicsUserInitString(text, n, comp_id, name);
    if (!ctx) {
        *why = "LinuxCNC's library cannot open the kinematics module outside realtime";
        return -1;
    }
    snprintf(path, sizeof path, "%s/%.*s%s", EMC2_RTLIB_DIR, (int)len, mod, MODULE_EXT);
    so = kinematicsUserIsRtOnly(ctx) ? NULL : dlopen(path, RTLD_LAZY | RTLD_LOCAL);         /* the library has loaded it: this is the same one */
    sym = so ? dlsym(so, "kinsDescribe") : NULL;
    memcpy(&describe, &sym, sizeof describe);
    if (!sym || describe(argument(text, "coordinates=", coords, sizeof coords), argument(text, "sparm=", sparm, sizeof sparm), &info) != 0) {
        *why = "the kinematics module runs in realtime only, so nobody can say what its joints do on a path";
        return -1;
    }
    for (i = 0; i < info.nparams && i < KINS_MAX_PARAMS; i++) {
        const kins_param_desc *d = &info.params[i];
        if (d->dir == KINS_OUT || d->tool) {    /* a change of the tool is a new configuration: motion calls tpSetPos */
            continue;
        }
        snprintf(gn[n_geo], sizeof gn[n_geo], "%s.%s", info.halprefix, d->name);
        if (pin(&geo[n_geo].q, type[d->type], gn[n_geo]) != 0) {
            *why = "a pin of the kinematics module is missing";
            return -1;
        }
        geo[n_geo++].i = i;
    }
    jl.n = n;
    return 0;
}

int tp3_kins_changed(void)
{
    int i;
    for (i = 0; i < n_geo; i++) {
        if (value(&geo[i].q) != machine->geometry[geo[i].i]) {
            return 1;
        }
    }
    return 0;
}

int tp3_kins_take(double cycle_time, const char **why)
{
    const int t = (int)hal_get_si32(pin_type.pp.ref.s);
    int j;
    machine = kinematicsUserSetType(ctx, t) == 0 ? kinematicsUserParams(ctx) : NULL;        /* read from HAL now */
    if (!machine) {
        *why = "LinuxCNC's library does not know the kinematics type the machine is in";
        return -1;
    }
    ops = info.ops[t];
    period = cycle_time > 0.0 ? cycle_time : 0.001;
    kinsScratchInit(&seat.s);
    for (j = 0; j < jl.n; j++) {
        const double v = hal_get_real(pin_lim[0][j].pp.ref.r), a = hal_get_real(pin_lim[1][j].pp.ref.r), k = hal_get_real(pin_lim[2][j].pp.ref.r);
        if (!(v > 0.0 && a > 0.0)) {
            *why = "a joint has no speed or no acceleration";
            return -1;
        }
        jl.vel[j] = given[0][j] ? v : TPN_BIG;  /* LinuxCNC puts 1.0 there, for jogging */
        jl.acc[j] = given[1][j] ? a : TPN_BIG;
        see[0][j] = v;                          /* whether a joint would have to jump is still judged with it */
        see[1][j] = a;
        jl.jerk[j] = k > 0.0 ? k : TPN_BIG;     /* 0 = none given, as in realtime */
        seat.j[j] = pin_at[j].name ? hal_get_real(pin_at[j].pp.ref.r) : 0.0;
    }
    return 0;
}

static void line_at(const void *g_, double f, kn_point *k)
{
    const tpn_geom *g = g_;
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        k->p[i] = g->p0.v[i] + g->g.v[i] * f * g->L;
        k->d1[i] = g->g.v[i];
        k->d2[i] = k->d3[i] = 0.0;
    }
}

/* x y z of an arc as in tpnGeomEval: center + r(w) e(w) + helix w / angle, w = angle f, r = radius + spiral f, e the unit vector from the center */
static void arc_at(const void *g_, double f, kn_point *k)
{
    const tpn_geom *g = g_;
    const double rt[3] = { g->rTan.x, g->rTan.y, g->rTan.z }, rq[3] = { g->rPerp.x, g->rPerp.y, g->rPerp.z };
    const double rh[3] = { g->rHelix.x, g->rHelix.y, g->rHelix.z }, c0[3] = { g->center.x, g->center.y, g->center.z };
    const double w = g->angle * f, u = g->angle / g->L, r = g->radius + g->spiral * f, c = g->spiral / g->angle, co = cos(w), si = sin(w);
    int i;
    line_at(g, f, k);
    for (i = 0; i < 3; i++) {
        const double e = (co * rt[i] + si * rq[i]) / g->radius, e1 = (co * rq[i] - si * rt[i]) / g->radius;
        k->p[i] = c0[i] + r * e + rh[i] * f;
        k->d1[i] = u * (c * e + r * e1 + rh[i] / g->angle);
        k->d2[i] = u * u * (2.0 * c * e1 - r * e);
        k->d3[i] = u * u * u * (-3.0 * c * e - r * e1);
    }
}

static void blend_at(const void *p_, double f, kn_point *k)
{
    const kn_part *p = p_;
    const double t = p->t0 + f * (p->t1 - p->t0), H = p->b->H;
    int i, m;
    for (i = 0; i < TPN_NAX; i++) {
        double x = 0.0, x1 = 0.0, x2 = 0.0, x3 = 0.0;
        for (m = p->deg; m >= 0; m--) {         /* Horner, with the derivatives of the same polynomial */
            x3 = x3 * t + 3.0 * x2;
            x2 = x2 * t + 2.0 * x1;
            x1 = x1 * t + x;
            x = x * t + p->b->c[m][i];
        }
        k->p[i] = x;
        k->d1[i] = x1 / H;
        k->d2[i] = x2 / (H * H);
        k->d3[i] = x3 / (H * H * H);
    }
}

/* how much an axis A B C turns from p to q, in degrees, and the way of X Y Z in mm or inches */
static void extent(const double *p, const double *q, double *turn, double *way)
{
    int i;
    *turn = *way = 0.0;
    for (i = 0; i < 3; i++) {
        *way += (q[i] - p[i]) * (q[i] - p[i]);
        *turn = fmax(*turn, fabs(q[3 + i] - p[3 + i]));
    }
    *way = sqrt(*way);
}

/* the joint rows of the part f0 .. f1 of a piece of length len, looked at in n intervals, 4 at least; turn: how far an axis or the arc itself turns on the whole piece; *top: the speed the piece may have so far, lowered to what these rows leave;
 * *mid: where the inverse stands in the middle. 0; 1 or 2 = the points do not show enough, the largest error is in the first or in the second half; -1 = no answer */
static int look(kn_curve at, const void *g, double len, double f0, double f1, int n, double turn, double *top, kn_seat *mid, tpn_jb *b)
{
    static double J[KN_MAX + 1][EMCMOT_MAX_JOINTS][EMCMOT_MAX_AXIS];
    static kn_point k[KN_MAX + 1];
    static double q[4][KN_MAX + 1][EMCMOT_MAX_JOINTS];          /* the joints, and their first three derivatives by s */
    /* 12 h times the first, 12 h^2 times the second difference of J from five points: at an edge, beside it, elsewhere. All of the same high order: were the edges coarser, their errors would not fall faster than what is allowed, and where a turning
     * joint turns back no number of points would do */
    static const double D1[3][5] = {{-25, 48, -36, 16, -3}, {-3, -10, 18, -6, 1}, {1, -8, 0, 8, -1}};
    static const double D2[3][5] = {{35, -104, 114, -56, 11}, {11, -20, 6, 4, -1}, {-1, 16, -30, 16, -1}};
    const double h = len * (f1 - f0) / n, w = turn * (f1 - f0) / n * (M_PI / 180.0);
    double size[KN_NJ], m[3][KN_NJ], v = *top, worst = 1.0;
    int i, j, a, o, at_i = -1;
    n_looks++;
    memset(b, 0, sizeof *b);
    memset(size, 0, sizeof size);
    for (i = 0; i <= n; i++) {
        KINEMATICS_INVERSE_FLAGS inv = 0;
        KINEMATICS_FORWARD_FLAGS fwd = 0;
        EmcPose p;
        at(g, i == n ? f1 : f0 + (f1 - f0) * i / n, &k[i]);
        p.tran.x = k[i].p[0]; p.tran.y = k[i].p[1]; p.tran.z = k[i].p[2];
        p.a = k[i].p[3]; p.b = k[i].p[4]; p.c = k[i].p[5];
        p.u = k[i].p[6]; p.v = k[i].p[7]; p.w = k[i].p[8];
        if (kinsOpsInverse(ops, machine, &seat.s, &p, seat.j, &inv, &fwd) != 0 || kinsOpsJacobian(ops, machine, &seat.s, seat.j, &p, J[i], &inv) != 0) {
            return -1;
        }
        memcpy(q[0][i], seat.j, sizeof seat.j);
        if (i == n / 2) {
            *mid = seat;
        }
    }
    for (i = 0; i <= n; i++) {
        const int side = n - i < 2 ? -1 : 1, at5 = i < 2 ? i : n - i < 2 ? n - i : 2, i0 = at5 < 2 ? (side < 0 ? n : 0) : i - 2;
        for (j = 0; j < jl.n; j++) {
            double r = 0.0, r1 = 0.0, r2 = 0.0, big = 0.0;
            for (a = 0; a < TPN_NAX; a++) {
                double J1 = 0.0, J2 = 0.0;
                for (o = 0; o < 5; o++) {
                    J1 += D1[at5][o] * J[i0 + side * o][j][a];
                    J2 += D2[at5][o] * J[i0 + side * o][j][a];
                }
                J1 *= side / (12.0 * h);
                J2 /= 12.0 * h * h;
                r += J[i][j][a] * k[i].d1[a];
                r1 += J[i][j][a] * k[i].d2[a] + J1 * k[i].d1[a];
                r2 += J[i][j][a] * k[i].d3[a] + 2.0 * J1 * k[i].d2[a] + J2 * k[i].d1[a];
                big += fabs(J[i][j][a] * k[i].d1[a]);
            }
            q[1][i][j] = r;
            q[2][i][j] = r1;
            q[3][i][j] = r2;
            size[j] = fmax(size[j], KN_NOISE * big);
            if (!isfinite(q[0][i][j]) || !isfinite(r) || !isfinite(r1) || !isfinite(r2)) {
                return -1;
            }
        }
    }
    for (j = 0; j < jl.n; j++) {
        for (o = 0; o < 3; o++) {
            double most = 0.0, bulge = 0.0;
            for (i = 0; i <= n; i++) {
                most = fmax(most, fabs(q[o + 1][i][j]));
                if (i > 0 && i < n) {
                    bulge = fmax(bulge, fabs(q[o + 1][i + 1][j] - 2.0 * q[o + 1][i][j] + q[o + 1][i - 1][j]) / 8.0);
                }
            }
            m[o][j] = most + bulge;
        }
        /* the differences of J over an interval that turns by w are off by less than w^3 of their size (sin and cos of the angle; the second one at an edge: 5/6 w^3) */
        b->G[j] = m[0][j];
        b->G1u[j] = m[1][j] * (1.0 + w * w * w);
        b->G2u[j] = m[2][j] * (1.0 + w * w * w);
        v = m[0][j] * v > jl.vel[j] ? jl.vel[j] / m[0][j] : v;
        v = m[1][j] * v * v > jl.acc[j] ? sqrt(jl.acc[j] / m[1][j]) : v;
        v = m[2][j] * v * v * v > jl.jerk[j] ? cbrt(jl.jerk[j] / m[2][j]) : v;
    }
    /* each of the three derivatives must bring the one below it from point to point (the trapezoid, for the first two with its end correction). What is left over is a way, a rate or a change of rate the points do not show, on a
     * length nobody knows: it may be KN_SEE of what they show, or so little that even as a sudden step it is KN_SEE of what the joint may do in one servo cycle at the speed v. No other yardstick: at a creeping feed a table that
     * jumps by half a turn is still a jump */
    for (j = 0; j < jl.n; j++) {
        const double lim[3] = { see[0][j], see[1][j], jl.jerk[j] }, hair[3] = { KN_HAIR, size[j], 6.0 * size[j] / h };
        double u = 1.0;                 /* v to the power of o */
        for (o = 0; o < 3; o++, u *= v) {
            const double may = KN_SEE * fmax(h * m[o][j], period * lim[o] / u);
            for (i = 0; i < n; i++) {
                const double end = o < 2 ? h * h / 12.0 * (q[o + 2][i + 1][j] - q[o + 2][i][j]) : 0.0;
                const double off = fabs(q[o][i + 1][j] - q[o][i][j] - 0.5 * h * (q[o + 1][i][j] + q[o + 1][i + 1][j]) + end) - hair[o];
                if (off > worst * may) {
                    worst = off / may;
                    at_i = i;
                }
            }
        }
    }
    if (at_i >= 0) {
        return at_i < n / 2 ? 1 : 2;
    }
    *top = v;
    return 0;
}

static int rows(kn_curve at, const void *g, double len, double f0, double f1, int n, double turn, int halves, double *top, tpn_jb *b)
{
    const double fm = 0.5 * (f0 + f1);
    const int coarse = turn * (f1 - f0) > KN_STEP * n;          /* the points would be too far apart to show a turning axis: not looked at, halved */
    const kn_seat from = seat;
    kn_seat mid = from, to;
    tpn_jb c;
    int j;
    const int rc = coarse ? 1 : look(at, g, len, f0, f1, n, turn, top, &mid, b);
    if (rc <= 0) {
        return rc;
    }
    if (halves == 0 || n_looks > looks_may) {
        return -1;                      /* a joint jumps here: the path leads through a pole of the kinematics (or an axis turns more than KN_TURNS times) */
    }
    to = seat;
    n_halved++;
    n = n > 16 ? (n + 1) / 2 : 8;
    /* the half with the largest error first: the speed it leaves holds for the whole piece */
    seat = rc == 1 ? from : mid;
    if (rows(at, g, len, rc == 1 ? f0 : fm, rc == 1 ? fm : f1, n, turn, halves - 1, top, b) != 0) {
        return -1;
    }
    if (!coarse) {                      /* else the inverse stands there already */
        seat = rc == 1 ? mid : from;
    }
    if (rows(at, g, len, rc == 1 ? fm : f0, rc == 1 ? f1 : fm, n, turn, halves - 1, top, &c) != 0) {
        return -1;
    }
    if (!coarse) {
        seat = to;                      /* and on from the end of the piece */
    }
    for (j = 0; j < jl.n; j++) {
        b->G[j] = fmax(b->G[j], c.G[j]);
        b->G1u[j] = fmax(b->G1u[j], c.G1u[j]);
        b->G2u[j] = fmax(b->G2u[j], c.G2u[j]);
    }
    return 0;
}

static int piece(kn_curve at, const void *g, double len, double n, double turn, double top, tpn_jb *b)
{
    const kn_seat was = seat;
    double v = top;
    int rc;
    n_asked++;
    n_looks = 0;
    looks_may = KN_LOOKS + KN_TURN_LOOKS * (int)fmin(turn / 360.0, KN_TURNS);
    if (!(len > 0.0)) {
        memset(b, 0, sizeof *b);
        return 0;
    }
    rc = rows(at, g, len, 0.0, 1.0, (int)fmin(KN_MAX, n), turn, KN_HALVES, &v, b);
    if (tp3_kins_changed()) {           /* a pin of the module was written since the last look at them: once more, with the machine as it is now */
        const kins_params *now = kinematicsUserParams(ctx);
        if (!now) {
            rc = -1;
        } else {
            machine = now;
            seat = was;
            n_looks = 0;
            v = top;
            rc = rows(at, g, len, 0.0, 1.0, (int)fmin(KN_MAX, n), turn, KN_HALVES, &v, b);
        }
    }
    if (rc != 0) {
        seat = was;
        n_failed++;
        return -1;
    }
    return 0;
}

int tp3_kins_bounds_move(const tpn_geom *g, double top, tpn_jb *b)
{
    double turn, way, n;
    extent(g->p0.v, g->p1.v, &turn, &way);
    /* canon looks every 10 degrees or 50 units (emccanon.cc, kins_samples); for the jerk twice as often */
    n = 6.0 + ceil(turn / 5.0) + ceil(way / 25.0);
    if (g->type == TPN_ARC) {
        const double own = fabs(g->angle) * (180.0 / M_PI);
        return piece(arc_at, g, g->L, n + ceil(own / 5.0), fmax(turn, own), top, b);
    }
    ends[0].u = 0.0;                            /* the line starts where the inverse stands now: its parts too */
    ends[0].seat = seat;
    n_ends = 1;
    return piece(line_at, g, g->L, n, turn, top, b);
}

static void part_at(const void *p_, double f, kn_point *k)
{
    const kn_sub *p = p_;
    line_at(p->g, (p->u0 + f * (p->u1 - p->u0)) / p->g->L, k);
}

int tp3_kins_bounds_part(const tpn_geom *g, double u0, double u1, double top, tpn_jb *b)
{
    const kn_sub p = { g, u0, u1 };
    const kn_seat keep = seat;                  /* the next piece starts where it would without the parts */
    kn_point k0, k1;
    double turn, way;
    int i, rc;
    if (g->type != TPN_LINE) {
        return -1;
    }
    for (i = 0; i < n_ends && ends[i].u != u0; i++) {
    }
    if (i < n_ends) {
        seat = ends[i].seat;
    }
    part_at(&p, 0.0, &k0);
    part_at(&p, 1.0, &k1);
    extent(k0.p, k1.p, &turn, &way);
    rc = piece(part_at, &p, u1 - u0, 6.0 + ceil(turn / 5.0) + ceil(way / 25.0), turn, top, b);      /* as for the whole line, from the turn and the way of the part */
    for (i = 0; i < n_ends && ends[i].u != u1; i++) {
    }
    if (rc == 0 && i < KN_ENDS) {
        ends[i].u = u1;
        ends[i].seat = seat;
        n_ends += i == n_ends;
    }
    seat = keep;
    return rc;
}

void tp3_kins_cut(int np)
{
    n_cut++;
    n_parts += (unsigned long)np;
}

/* cppcheck-suppress funcArgOrderDifferent ; harmless: the header names the blend b and the output jb, here they are bl and b; the types differ */
int tp3_kins_bounds_blend(const tpn_blend *bl, int deg, double t0, double t1, double top, tpn_jb *b)
{
    const kn_part p = { bl, deg, t0, t1 };
    kn_point k0, k1;
    double turn, way;
    blend_at(&p, 0.0, &k0);
    blend_at(&p, 1.0, &k1);
    extent(k0.p, k1.p, &turn, &way);
    return piece(blend_at, &p, bl->H * (t1 - t0), 8.0 + ceil(turn / 5.0) + ceil(way / 25.0), turn, top, b);
}

void tp3_kins_lower(const tpn_jb *b, double vwant, tpn_lim *lim)
{
    static const tpn_caps none = { TPN_BIG, TPN_BIG, TPN_BIG, TPN_BIG, TPN_BIG, 1.0, 0 };
    const tpn_lim was = *lim;
    tpn_caps caps;
    double v;
    int j;
    tpnLimitCapsJ(&none, 1.0, &jl, b, &caps);
    v = fmin(caps.Vg, tpnCurveCap(&caps, 1.0, vwant));
    if (v < lim->V) {
        lim->V = v;
    }
    tpnJointLimitsAt(&jl, b, 1.0, lim->V, caps.curved, lim);
    if (lim->V < was.V || lim->A < was.A || lim->J < was.J) {
        int most = 0;
        double top = -1.0;
        for (j = 0; j < jl.n; j++) {            /* the joint with the largest share of its speed: for the report only */
            const double x = b->G[j] / jl.vel[j];
            if (x > top) {
                top = x;
                most = j;
            }
        }
        n_lowered++;
        n_by[most]++;
    }
}

int tp3_kins_split(const tpn_axlim *ax, const tpn_vec *G, const tpn_vec *G1, const tpn_vec *G2, const tpn_jb *b, double V, double dv, tpn_lim *l)
{
    double A = TPN_BIG, J = TPN_BIG;
    tp3_split_a(TPN_NAX, ax->acc, ax->jerk, G->v, G1->v, G2->v, V, dv, &A);
    tp3_split_a(jl.n, jl.acc, jl.jerk, b->G, b->G1u, b->G2u, V, dv, &A);
    if (!(A > 0.0 && A < TPN_BIG)) {
        return 0;
    }
    tp3_split_j(TPN_NAX, ax->jerk, G->v, G1->v, G2->v, V, A, &J);
    tp3_split_j(jl.n, jl.jerk, b->G, b->G1u, b->G2u, V, A, &J);
    l->V = V;
    l->A = A;
    l->J = J;
    return J > 0.0 && J < TPN_BIG;
}

void tp3_kins_report(FILE *f)
{
    int j;
    fprintf(f, "tp3planner: joints of %s: asked for %lu pieces, cut in halves %lu times, limits lowered %lu times, no answer on %lu; most often by joint", kinematicsUserGetModuleName(ctx), n_asked, n_halved,
            n_lowered, n_failed);
    for (j = 0; j < jl.n; j++) {
        fprintf(f, " %d:%lu", j, n_by[j]);
    }
    fprintf(f, "; lines cut into parts %lu, parts of them %lu\n", n_cut, n_parts);
}
