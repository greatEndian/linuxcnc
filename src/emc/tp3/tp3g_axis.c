/* tp3g_axis.c: LIMITS AXIS BY AXIS, see tp3g_axis.h. Every 1 ms: a plan to drive through (one linearisation), its first
 * jerk is the wish; behind that step a simple stop, else a forward braking stop, else the solver's stop along the way, else a smaller step, else none. A pair goes out only when the quick check
 * here and then axj_walk (the judge, asked by tp3g_axis_ok) accept step and stop. Every stop is made of pieces of constant jerk that last a whole number of 1 ms steps, at most TP3G_AXIS_STOP_CAP of them; every landing ends
 * with one full-jerk step to rest.
 * nRT only. No heap, no file, no thread; the CPU time is read only to tell what it took (tp3g_axis_spent), nothing of the calculation uses it. Global state: the shared scratch SH (one call at a time, see tp3g_axis.h) and the ring of the last states with their stops. Every array has a fixed size
 * (reason at its declaration), every loop a largest count. Build: -std=gnu11 -ffp-contract=off (the judge needs it). */
#include <math.h>
#include <stdint.h>
#include <string.h>
#include <time.h>
#include <immintrin.h>
#include "tp3g_axis.h"
#include "tp3g_path.h"
#include "axjudge.h"

#ifdef TP3G_PLAIN                  /* tp3planner-sse2: the same calculation for every 64 bit processor */
#define TP3G_TARGET
#else
#define TP3G_TARGET target("avx2,fma")
#endif
#ifdef __clang__                   /* it has no optimize(): the level of the build counts */
#define HOT __attribute__((TP3G_TARGET))
#else
#define HOT __attribute__((TP3G_TARGET, optimize("O3")))
#endif
#define VEC __attribute__((always_inline, TP3G_TARGET))

#define TICK 1e-3
#define NAX TPN_NAX
#define NROW 2048                 /* rows known at once: as many as the table of a job holds */
#define NSEG 1024                 /* stretches of one piece at one feed: 1,024 pieces of 0.05 mm are 51 mm of way, more than the horizon needs */
#define NNOD 512                  /* nodes of the way, one set: a solve takes at most NSMAX in front, the rest is room behind */
#define NSMAX 192                 /* stages of one solve: the largest of the model was 63; beyond it the horizon is shorter (safe: the end cap holds) */
#define NPT 10                    /* points inside one stage: the vertex of r''' of the first axes that have one, in both halves, and two quarters */
#define RSTAGE (2 * NAX * (2 + NPT) + 2 * NAX + 5)      /* rows of one stage at most: jerk at the two ends and NPT points, acceleration, cap, floor, floor in the middle */
#define MAXR (((NSMAX + 1) * RSTAGE + 3) & ~3)
#define NRING 1024                /* states with their stored stops: a feed change is at most 75 steps behind the newest, and every new try of a dragged slider writes here too */
/* THE BOUND: counted work, never a clock, so two runs of a program give the same motion. One unit is about 10 ns on a desktop PC of 2017.
 * The store of an object fills by bound_r for every ms of motion up to bound_f and is full at begin. When less is left than the last plan and solver's stop took, this ms goes without both (and without
 * the smaller steps): the wish follows the last plan, the simple and the forward braking stop are tried. When nothing is left, find gives 0 at once and the stored stop goes on by one step. Never at rest:
 * there is no stop to go on with, the main loop would drive the whole rest of the job by the rows, and a start from rest costs little. */
#define U_STAGE 34                /* one stage-iteration of the solver */
#define U_SAMPLE 20               /* one sample of the quick check, the four rules walked beside it included */
#define U_SHORT 100               /* one shortest stop looked for (short_end) */
#define U_SURE 120                /* one word judged by the filter (sure_walk), as much as the dearest program takes */
#define U_WORD 450                /* and one that the exact walk is asked about, on top */
#define WORK 36000L               /* all of the work: what one ms brings, */
#define WORK_STORE 135000L        /* and the full store */
static const long BOUND[TP3G_AXIS_WORKS][2] = { { WORK, WORK_STORE }, { 15000L, 56000L }, { 10000L, 38000L } };      /* all of it, and less of it for a slow PC (tp3g_axis_work) */
static long bound_r = WORK, bound_f = WORK_STORE;               /* the one that counts now */
#define WEND 3                    /* the writer may put three pieces more into the last four of a stop (s7_fin_fit) */
#define WSTOP 500                 /* words of one stop: the writer takes 512 (TP3G_CAP2) */
#define SCAP TP3G_AXIS_STOP_CAP
#define SBUF (SCAP + 16)          /* a stop while it is built */
#define NBLK 24                   /* the longest stop period in steps of 1 ms: as many steps may lie in front of the braking in one stored track */
#define WROOM 64                  /* of the words of a stop: left for its own pieces when a speed for very short rows is chosen; floor_broken counts the real ones */
#define NPROF (3 * NSMAX)         /* pieces of the exact profile of a stop: at most three for each stage */
#define NSPAN 192                 /* path stretches under one judged pair: the horizon is below 192 nodes, each stretch has at least one */
#define NWALK 512                 /* words of one judged step or stop (the caller's words are cut at cell ends, more than the pieces) */
#define PULL_MAX 100000           /* rows asked for in one call */
#define KAPPA_PTS 9               /* places of one stretch where curvature and r' are looked at, once */

typedef struct { double s, v, a; } st3;

typedef struct {
    double s0, s1, vf, vp, send;      /* vf, vp: the top speed now and with the feed before a change: the feed, or on a straight line what its axes allow where that is lower. send: where the piece itself ends (= s1 when the piece has no length of its own) */
    double wf, wp;                    /* the two feeds as the caller gave them */
    double us0, us1, uvp;             /* s0, s1 and vp as the caller gave them, for the judge */
    double kap, js, as;           /* largest |r''|; smallest J / |r'| and A / |r'| over the moving axes */
    double vs;                    /* smallest V / |r'| over them */
    double jm;                    /* smallest J of the moving axes, r' not counted */
    double Jp, Ap;                /* the largest jerk and acceleration along the path of a simple stop here: js and as, by the largest share of an axis in the way when that is below one (with equal limits: the one of an axis) */
    unsigned mask;                /* the axes that move */
    int straight;
    const tp3_piece *src;         /* the caller's piece and its parameter at s0: rows that go on are one stretch */
    double src_u0;
    tp3_piece p;                  /* a copy, p.u0 = the parameter at s0 */
} seg_t;

typedef struct { double s1, J, A; } rowl_t;                    /* the end of a row and its limits */

typedef struct {
    double X, CB, own;            /* own: the speed (squared) that curvature and its change allow here by themselves */
    double est, lo;               /* est: what can be reached here from the slow places beside it, a guess; lo: the lowest speed the solver gives this node. Both squared */
    tp3g_der L, R;                /* derivatives left and right of the node */
    int np, straight, fed;        /* straight: on both sides; fed: here the feed is the limit of the speed, not the speed of an axis or very short rows */
    double f[NPT];                /* inner points of the stage that ends here: fraction of its length, half (0 / 1), quarter */
    unsigned char half[NPT], quarter[NPT];
    tp3g_der d[NPT];
} node_t;

typedef struct {
    long lo, hi;                  /* nodes [lo, hi) are there */
    long sid;                     /* the stretch whose split is being made */
    double z0, z1, dm, sc;        /* it goes from z0 to z1; stages of dm on ways without slow places; sc: the factor that fits its stages into it */
    double s0, s1;                /* the ways spread from its two ends */
    double w0, w1, in;            /* the speeds that the places at its two ends allow, and what it allows itself (squared) */
    double J, tau, top;           /* its jerk; the time of one stage near a slow place; the longest stage */
    int r, n0, nm, i;             /* r stages: n0 spread from its start, nm equal ones, the rest spread from its end; i of them are made */
    double pos;                   /* the way is split up to here: at the last node, or behind it when short pieces share a stage */
    int turns;                    /* pieces that turn since the last node */
    int open;                     /* 1: the last node lies where the known way ended when it was laid */
    node_t n[NNOD];
} nodes_t;

struct tp3g_axis {
    tpn_axlim lim, jlim;          /* the machine, and the machine x (1 - 7e-8) for the judge */
    tp3g_axis_row row;
    void *ctx;
    int begun;
    long rk;                      /* next row to ask for */
    long slo, shi;                /* stretches [slo, shi) */
    long rlo, rhi;                /* rows [rlo, rhi) by their number in the view */
    double keep;                  /* the lowest position still looked at: stretches behind it may be dropped */
    double cend;                  /* the true end of the way; far away as long as more rows may come */
    double vfmax, J, A;           /* largest feed of the rows so far; the smallest Jp and Ap of the stretches in view (1e30: none yet) */
    unsigned axes;
    double dm, dmp, D, hz0, vmin, bl, vg, tau;
    int closed;                   /* the end is the true one: at rest there */
    double v2;                    /* the present speed, squared */
    int words;                    /* of one step, played or not, at most: every border of a row cuts */
    nodes_t nds, ndp;             /* nodes of the stop, nodes of the plan */
    double BG[NNOD], PG[NNOD], CG[NNOD];    /* the plan of the millisecond before, at the plan nodes */
    long pend;                    /* its last node: as good as at rest there, and behind it nothing is planned */
    long now, asked;              /* the calls of find so far, one for each ms; the one in which a plan was asked for last */
    seg_t seg[NSEG];
    rowl_t rl[NROW];
    tp3g_axis_counts cnt;
    long store;                   /* the bound: work units left */
    long fed;                     /* what was put into the store since the last tp3g_axis_spent and what was in it then: less the store, the units used */
    double ns;                    /* the CPU time that they took */
    long calls;                   /* of find since then: one for each ms of motion */
    long cost_plan, cost_stop;    /* what the last plan and the last solver's stop took */
    /* ONE BRAKING TRACK FOR EACH STOP PERIOD. The steps of a block follow the wish; a stop is looked for behind the last one only. The first step goes out with the track "the other steps, then the stop";
     * they are played from it, and nothing is calculated until the last of them is out. bx[i], bu[i]: the state in front of step i and its jerk */
    int next;                     /* steps the next block may have: twice as many as the last one, or as many when that had to be made shorter */
    int miss, rest;               /* no block at all had a stop behind it: so many ms go one by one before the next try, twice as many each time; how many of them are left */
    int hold, at;                 /* steps that still lie in the stored track; the next of them */
    int left;                     /* wished steps behind the end of the last block, from bx[at] on: the next block begins with them, they are not calculated again */
    int pre;                      /* while a stop is looked for: steps of the block that lie in front of it in the track */
    st3 bx[NBLK + 1];
    double bu[NBLK + 1];
    tp3g_pc in[NWALK];            /* inch machines: the stored stop in mm */
};

typedef struct { double aim, ur, ulo, uhi, vr, ar, xr, ta, jp; long k0; int led, held; } want_t;      /* held: the step is held near its wish */
typedef struct { int tk; } rule_t;                             /* the ms of a stop so far */

/* ---- the shared scratch and the ring ---- */
static struct {
    double gB[MAXR], gP[MAXR], gC[MAXR], hh[MAXR], rx[MAXR], S[MAXR], L[MAXR], rp[MAXR], rc[MAXR], dS[MAXR], dL[MAXR], T[MAXR], dT[MAXR], rt[MAXR], WW[MAXR], IS[MAXR], IN[MAXR], IT[MAXR], ISS[MAXR];
    int rs[NSMAX + 2];
    int nr, NS, itlim, nit;
    double D[NSMAX], wb[NSMAX + 1], b[NSMAX + 1], p[NSMAX + 1], c[NSMAX + 1];
    double u, aim, ulo, uhi, wu, b0bar, p0bar, ur, e1, e2, rho;
    double Pa[NSMAX + 1], Pb[NSMAX + 1], Pc[NSMAX + 1], pa[NSMAX + 1], pb[NSMAX + 1], K1[NSMAX], K2[NSMAX], kk[NSMAX], imcc[NSMAX], M1c[NSMAX], M2c[NSMAX];
    double H6[NSMAX + 1][6], q3[NSMAX + 1][3];
    double dbb[NSMAX + 1], dpp[NSMAX + 1], dcc[NSMAX], defb[NSMAX], defp[NSMAX];
    double BR[NNOD], PQ[NNOD], CR[NNOD];        /* the stored stop as a profile at the stop nodes */
    double bo[NSMAX + 2];
    node_t p0;                                  /* the stage from the state to the first node */
    tp3g_pc st[SBUF];                           /* the stop of the pair being tried */
    int ns;
    st3 x1;                                     /* the state it begins with */
    struct { double t, j; st3 x; } pr[NPROF];   /* the exact profile it follows: from the state x at the time t on the jerk j */
    int npr;
    double restJ[NROW], restA[NROW];            /* the smallest J and A of the rows from this one to the end of the stop */
    axj_span span[NSPAN];
    axj_mp mp[NWALK];
    int able;                                   /* 0 = not asked yet, 1 = yes, -1 = no */
    double xref, xadd;                          /* where the last track was refused; the place that gets rows of its own in the solver's second turn; below 0 = none */
} SH __attribute__((aligned(32)));

static struct { double x, v, a; int n; tp3g_pc pc[SCAP + NBLK]; } RING[NRING];
static unsigned long ring_n;

/* ---- the unit: every length in this file is in mm but in the judge (words_ok), in RING, in u0 and in the pieces of the path ---- */
static double MM = 1.0;
void tp3g_axis_unit(double mm) { MM = mm >= 1e-6 && mm <= 1e6 ? mm : 1.0; }
static inline int linear(int i) { return i < 3 || i > 5; }    /* X Y Z U V W; A B C are in degrees on every machine */

/* the derivatives of the stretch at the way z (mm) behind its start, by mm. 0 = none */
static inline int der_off(const seg_t *g, double z, tp3g_der *d)
{
    int i;

    if (MM == 1.0)
        return tp3g_path_der(&g->p, g->p.u0 + z, d);
    if (!tp3g_path_der(&g->p, g->p.u0 + z / MM, d))
        return 0;
    for (i = 0; i < NAX; i++) {
        const double x = linear(i) ? MM : 1.0;
        d->r1[i] *= x / MM;
        d->r2[i] *= x / (MM * MM);
        d->r3[i] *= x / (MM * MM * MM);
    }
    return 1;
}

/* ---- small things ---- */
static inline double adv_s(const st3 *x, double j, double t) { return x->s + t * (x->v + t * (x->a / 2 + t * j / 6)); }
static inline st3 adv(st3 x, double j, double t)
{
    st3 r = { adv_s(&x, j, t), x.v + t * (x.a + t * j / 2), x.a + j * t };
    return r;
}
static inline seg_t *seg_i(tp3g_axis *a, long i) { return &a->seg[i % NSEG]; }
static inline node_t *nd(nodes_t *n, long k) { return &n->n[k % NNOD]; }

int tp3g_axis_able(void)
{
#ifdef TP3G_PLAIN
    SH.able = 1;
#else
    if (!SH.able)
        SH.able = __builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma") ? 1 : -1;
#endif
    return SH.able > 0;
}

tp3g_axis *tp3g_axis_of(int gen)
{
    static tp3g_axis two[2] __attribute__((aligned(32)));

    return &two[gen != 0];
}

void tp3g_axis_counters(tp3g_axis *a, tp3g_axis_counts *c)
{
    *c = a->cnt;
    memset(&a->cnt, 0, sizeof a->cnt);
}

long tp3g_axis_work(int less, int set)
{
    if (set) {
        bound_r = BOUND[less][0];
        bound_f = BOUND[less][1];
    }
    return BOUND[less][0];
}

void tp3g_axis_spent(tp3g_axis *a, double *ms, double *units, double *ns)
{
    *ms = (double)a->calls;
    *units = (double)(a->fed - a->store);
    *ns = a->ns;
    a->fed = a->store;
    a->ns = 0;
    a->calls = 0;
}

/* the stop period: a braking track is calculated behind every so many steps of 1 ms; 1 = behind every one */
int tp3g_stop_n = NBLK;             /* the stop period of the machine: the rule for prompt braking counts from its last ms on */
static int stop_steps = 1;
void tp3g_axis_stops(int steps) { stop_steps = steps < 1 ? 1 : steps > NBLK ? NBLK : steps; }
static int calm = 1;                /* calm motion in long bends (turn_cap) */
void tp3g_axis_calm(int on) { calm = on != 0; }

static double now_ns(void)
{
    struct timespec t;

    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);             /* not the time in which Linux gives the processor to somebody else */
    return (double)t.tv_sec * 1e9 + (double)t.tv_nsec;
}

void tp3g_axis_begin(tp3g_axis *a, const tpn_axlim *lim, tp3g_axis_row row, void *ctx, int words)
{
    int i;

    a->words = words;
    a->lim = *lim;
    for (i = 0; i < NAX; i++) {
        a->jlim.vel[i] = lim->vel[i] * (1 - 7e-8);
        a->jlim.acc[i] = lim->acc[i] * (1 - 7e-8);
        a->jlim.jerk[i] = lim->jerk[i] * (1 - 7e-8);
        if (linear(i)) {
            a->lim.vel[i] *= MM;
            a->lim.acc[i] *= MM;
            a->lim.jerk[i] *= MM;
        }
    }
    a->row = row;
    a->ctx = ctx;
    a->begun = 0;
    a->slo = a->shi = 0;
    a->rlo = a->rhi = 0;
    a->keep = -1e300;
    a->rk = 0;
    a->vfmax = 0;
    a->J = a->A = 1e30;
    a->axes = 0;
    a->nds.lo = a->nds.hi = a->ndp.lo = a->ndp.hi = 0;
    a->pend = 0;
    a->now = a->asked = 0;
    a->store = a->fed = bound_f;
    a->ns = 0;
    a->calls = 0;
    a->cost_plan = a->cost_stop = 0;
    a->next = 2;
    a->miss = a->rest = a->hold = a->at = a->left = a->pre = 0;
}

#define NEAR 5.0                   /* from rest the way dm is covered in about so many stages of the same time tau */
#define GROW 1.25                  /* behind them each stage is this much longer than the one before */

/* ---- the settings, by one rule from the limits and the feed ---- */
static void settings(tp3g_axis *a)
{
    const double J = a->J, A = a->A, vf = a->vfmax;
    const double way = vf <= A * A / J ? vf * sqrt(vf / J) : 0.5 * vf * (vf / A + A / J);
    const double third = fmin(1.0, cbrt(J / 1e4));

    a->dm = fmin(0.8, fmax(0.4, way / 18));
    a->dmp = fmax(a->dm, fmin(2 * a->dm, way / 18));
    a->D = fmax(25 * a->dm, 3 * way);                        /* the view: three ways, so that the longest stop in a bend ends inside it */
    a->hz0 = 15 * a->dm;
    a->vmin = fmin(1.5 * third, 10 * J * TICK * TICK);       /* below it the plan is not asked: from rest the full jerk is right anyway */
    a->tau = cbrt(6 * a->dm / J) / NEAR;
    a->bl = 16 * third * third;
    a->vg = cbrt(J * a->dm * a->dm);
}

/* ---- the rows ---- */
HOT static void look_at(tp3g_axis *a, seg_t *g)
{
    const double e = fmax(g->send, g->s1);
    double rm[NAX] = { 0 }, kap = 0.0, share = 0.0;
    tp3g_der d;
    int i, m;

    g->straight = 1;
    for (m = 0; m < KAPPA_PTS; m++) {
        if (!der_off(g, (e - g->s0) * m / (KAPPA_PTS - 1), &d))
            break;
        for (i = 0; i < NAX; i++) {
            rm[i] = fmax(rm[i], fabs(d.r1[i]));
            kap = fmax(kap, fabs(d.r2[i]));
            if (fabs(d.r2[i]) > 1e-9 || fabs(d.r3[i]) > 1e-9)
                g->straight = 0;
        }
        if (g->p.kind == TP3_PIECE_LINE)
            break;
    }
    g->kap = kap;
    g->vs = 1e30;
    g->js = g->as = g->jm = g->Jp = g->Ap = 1e30;
    for (i = 0; i < NAX; i++) {
        if (g->mask >> i & 1u)
            g->jm = fmin(g->jm, a->lim.jerk[i]);
        if (!(g->mask >> i & 1u) || !(rm[i] > 1e-12))
            continue;
        g->vs = fmin(g->vs, a->lim.vel[i] / rm[i]);
        g->js = fmin(g->js, a->lim.jerk[i] / rm[i]);
        g->as = fmin(g->as, a->lim.acc[i] / rm[i]);
        share = fmax(share, rm[i]);
        a->axes |= 1u << i;
    }
    share = fmin(1.0, share);
    for (i = 0; i < NAX; i++) {
        if (!(g->mask >> i & 1u) || !(rm[i] > 1e-6))          /* an axis that only rounding moves does not count */
            continue;
        g->Jp = fmin(g->Jp, a->lim.jerk[i] * (share / rm[i]));
        g->Ap = fmin(g->Ap, a->lim.acc[i] * (share / rm[i]));
    }
}

static void row_keep(tp3g_axis *a, const tp3g_axis_way *w)
{
    rowl_t *r = &a->rl[a->rk % NROW];

    if (a->rhi == a->rlo)
        a->rlo = a->rk;
    r->s1 = w->s1;
    r->J = w->J;
    r->A = w->A;
    a->rhi = a->rk + 1;
    if (a->rhi - a->rlo > NROW)
        a->rlo = a->rhi - NROW;
}

/* one more row. 0 = the caller has no more, or the ring of stretches is full */
static int pull(tp3g_axis *a)
{
    tp3g_axis_way w;
    double us0, us1, uvp;
    seg_t *g;

    if (!a->row(a->ctx, (int)a->rk, &w) || !w.q || !(w.s1 >= w.s0))
        return 0;
    us0 = w.s0;
    us1 = w.s1;
    uvp = w.vp;
    w.s0 *= MM;
    w.s1 *= MM;
    w.vf *= MM;
    w.vp *= MM;
    w.J *= MM;
    w.A *= MM;
    if (a->shi > a->slo) {
        g = seg_i(a, a->shi - 1);
        if (w.q == g->src && w.q->kind == g->p.kind && w.vf == g->wf && w.vp == g->wp && fabs(w.u0 - (g->src_u0 + (w.s0 - g->s0) / MM)) < 1e-9) {
            g->s1 = w.s1;
            g->us1 = us1;
            row_keep(a, &w);
            a->rk++;
            return 1;
        }
    }
    while (a->shi - a->slo >= NSEG && seg_i(a, a->slo + 2)->s0 < a->keep)       /* at most NSEG */
        a->slo++;
    if (a->shi - a->slo >= NSEG)
        return 0;
    g = seg_i(a, a->shi);
    g->s0 = w.s0;
    g->s1 = w.s1;
    g->vf = g->wf = w.vf;
    g->vp = g->wp = w.vp;
    g->us0 = us0;
    g->us1 = us1;
    g->uvp = uvp;
    g->src = w.q;
    g->src_u0 = w.u0;
    g->p = *w.q;
    g->p.u0 = w.u0;
    g->send = w.s1;
    if (w.q->kind == TP3_PIECE_BLEND)
        g->send = w.s0 + (w.q->blend.H - w.u0) * MM;
    else if (w.q->geom.L > 0.0)
        g->send = w.s0 + (w.q->geom.L - w.u0) * MM;
    g->mask = tp3g_path_axes(&g->p);
    look_at(a, g);
    if (g->straight) {            /* the speed at which its first axis is at its limit; in a curve that changes from place to place, there the plan has it at its nodes */
        g->vf = fmin(g->vf, g->vs);
        g->vp = fmin(g->vp, g->vs);
    }
    a->begun = 1;    /* the row cursor is in use: find does not set it again */
    a->shi++;
    row_keep(a, &w);
    a->rk++;
    if (w.vp > a->vfmax)
        a->vfmax = w.vp;
    if (a->J > 1e29) {
        a->J = g->Jp;
        a->A = g->Ap;
    }
    if (a->J < 1e29 && a->vfmax > 0.0)
        settings(a);
    return 1;
}

static void pull_upto(tp3g_axis *a, double s)
{
    int n;

    for (n = 0; n < PULL_MAX; n++) {
        if (a->shi > a->slo && seg_i(a, a->shi - 1)->s1 >= s)
            return;
        if (!pull(a))
            return;
    }
}

/* the number of the stretch that holds s: the last one with s0 <= s (the first one in front of it) */
HOT static long seg_at(tp3g_axis *a, double s)
{
    long lo = a->slo, hi = a->shi;

    while (hi - lo > 1) {                                  /* at most 11 halvings */
        const long m = (lo + hi) / 2;
        if (seg_i(a, m)->s0 <= s)
            lo = m;
        else
            hi = m;
    }
    return lo;
}

static inline void der_at(const seg_t *g, double s, tp3g_der *d) { der_off(g, s - g->s0, d); }

static double feed_at(tp3g_axis *a, double s) { return seg_i(a, seg_at(a, s))->vf; }

/* Jp at one place */
HOT static double jerk_here(const tp3g_axis *a, const seg_t *g, double s)
{
    double J = 1e30, share = 0.0;
    tp3g_der d;
    int i;

    der_at(g, s, &d);
    for (i = 0; i < NAX; i++)
        if (g->mask >> i & 1u)
            share = fmax(share, fabs(d.r1[i]));
    share = fmin(1.0, share);
    for (i = 0; i < NAX; i++)
        if ((g->mask >> i & 1u) && fabs(d.r1[i]) > 1e-6)
            J = fmin(J, a->lim.jerk[i] * (share / fabs(d.r1[i])));
    return J;
}

/* where r' changes much inside a segment (a turning axis coming in or going out), its smallest J is far below what the place allows, and a stop built with it lingers with too little
 * braking for that place: there the stop is built with J of the place itself. check_piece still judges every piece against the axes. */
static inline double jp_seg(const tp3g_axis *a, const seg_t *g, double s)
{
    return 0.97 * (g->jm > 1.25 * g->js ? jerk_here(a, g, s) : g->Jp);
}

/* path jerk and acceleration of a simple stop at s: of the axes, their r' counted */
static inline double jp_at(tp3g_axis *a, double s) { return jp_seg(a, seg_i(a, seg_at(a, s)), s); }

/* ---- the smallest braking of the rule for prompt stops, with the numbers the checker takes: J and A of the rows ---- */
/* the row under s as the checker takes it (chk_cs in tp3chk_eval.h): the first one with s < s1 - 1e-9, else the last */
HOT static const rowl_t *row_at(const tp3g_axis *a, double s, long *k)
{
    long lo = a->rlo, hi = a->rhi - 1;

    while (lo < hi) {                                      /* at most 11 halvings */
        const long m = (lo + hi) / 2;
        if (s < a->rl[m % NROW].s1 - 1e-9 * MM)
            hi = m;
        else
            lo = m + 1;
    }
    if (k)
        *k = lo;
    return &a->rl[lo % NROW];
}

/* a stop that brakes with this keeps the rule as long as the row under it is the one at s or one with less */
static double hold_at(const tp3g_axis *a, double s)
{
    const rowl_t *r = row_at(a, s, NULL);

    return fmin(r->J * TICK, r->A);
}

#define FULL (1 - 1e-7)           /* on a straight way a stop may take all that the direction has: as much as an ordinary job plans with */
#define LOW(h) (FULL * (h) - 5e-7)        /* the checker's own bound (chk_p2_floor) is another 5e-7 mm/s2 lower */
#define MG 0.97                   /* solver rows and stops with 0.97 of the machine limits; the plan on a straight way with FULL */

/* the jerk with which a stop takes the acceleration back at s, and the braking it holds from there on */
static double take_back(tp3g_axis *a, double s, double *hold)
{
    const seg_t *g = seg_i(a, seg_at(a, s));
    const double j = g->straight ? FULL * g->js : jp_seg(a, g, s);

    *hold = fmax(j * TICK, hold_at(a, s));
    return j;
}

/* ---- the nodes of the way ---- */
/* the points inside a stage where the limits are asked too: for the piece it lies on, the places where its third derivative turns, its middle and (for the stop) its quarters; for each of several short pieces that
 * share the stage and turn, its start, middle and end */
HOT static void inner_points(tp3g_axis *a, double xa, double xb, node_t *n, int quarters)
{
    const double D = xb - xa, mid = 0.5 * (xa + xb);
    const long ia = seg_at(a, xa + 1e-9), ib = seg_at(a, xb - 1e-9);
    const seg_t *g = seg_i(a, seg_at(a, mid));
    int i, np = 0, got_mid = 0, nv = 0;

#define PUT(g, fr, hf, qu) \
    if (np < NPT) { n->f[np] = (fr); n->half[np] = (hf); n->quarter[np] = (qu); der_at(g, xa + (fr) * D, &n->d[np]); np++; }
    if (ia < ib) {
        long id;
        for (id = ia; id <= ib; id++) {                    /* nodes_upto lets at most three of them turn */
            const seg_t *q = seg_i(a, id);
            const double s0 = fmax(q->s0, xa), s1 = fmin(q->s1, xb);
            for (i = 0; i < 3 && !q->straight; i++) {
                const double fr = (s0 + 0.5 * i * (s1 - s0) - xa) / D;
                if (i == 1 || (fr > 1e-6 && fr < 1 - 1e-6))        /* the ends of the stage have their own rows; the middle of each piece always */
                    PUT(q, fr, fr > 0.5, 0);
            }
        }
        n->np = np;
        return;
    }
    if (g->straight) {                                     /* b is a parabola with constant third word on a straight stage: its two ends say it */
        n->np = 0;
        return;
    }
    for (i = 0; i < NAX && nv < 3; i++) {
        double x = mid, fr;
        if (!(g->mask >> i & 1u))
            continue;
        if (g->p.kind == TP3_PIECE_BLEND) {
            const double c4 = g->p.blend.c[4][i], c5 = g->p.blend.c[5][i];
            if (fabs(c5) * (linear(i) ? MM : 1.0) > 1e-12) {
                const double u = g->s0 + (g->p.blend.H * (-c4 / (5 * c5)) - g->p.u0) * MM;
                if (u > xa + 0.05 * D && u < xb - 0.05 * D)
                    x = u;
            }
        }
        fr = (x - xa) / D;
        if (x == mid) {
            if (got_mid)
                continue;
            got_mid = 1;
        } else {
            nv++;
        }
        if (fr < 0.58)
            PUT(g, fr, 0, 0);
        if (fr > 0.42)
            PUT(g, fr, 1, 0);
    }
    if (D > 0.03 && quarters) {
        PUT(g, 0.25, 0, 1);
        PUT(g, 0.75, 1, 1);
    }
#undef PUT
    n->np = np;
}

/* CALM MOTION: on an arc or helix at least as long as the view (a->D) a prompt stop has to find room whatever way the turn stands, so the jerk of the even motion leaves J x 1 ms over tau = N - 1 ms free for its braking:
 * v^3 rho_q <= (MG - 1 / (N - 1)) J_q, rho_q = the largest |r3_q| over a whole turn. Only the length of the piece is asked: near its end, and on a turn that never stands worst for an axis, this is more room than needed.
 * That distance to the edge is a working value (about 1 % of the speed), not a limit. HUGE_VAL = no cap: calm motion is off, no such piece, or no room left by MG */
static double turn_cap(const tp3g_axis *a, const seg_t *g, const tp3g_der *d)
{
    double keep, s2 = 0, s3 = 0, v = HUGE_VAL;
    int q;

    if (!calm || g->p.kind != TP3_PIECE_ARC || !(g->p.geom.L * MM >= a->D))
        return v;
    for (q = 0; q < 3; q++) {                                 /* the lengths of r'' and r''' over X Y Z: their ratio is what the turn adds per mm */
        s2 += d->r2[q] * d->r2[q];
        s3 += d->r3[q] * d->r3[q];
    }
    if (!(s2 > 0))
        return v;
    keep = 1.0 / fmax(1, tp3g_stop_n - 1);
    for (q = 0; q < NAX; q++)
        if (d->r3[q] != 0 || d->r2[q] != 0) {
            const double room = (MG - keep) * a->lim.jerk[q];
            if (room > 0)                                     /* nothing left: no cap */
                v = fmin(v, cbrt(room / sqrt(d->r3[q] * d->r3[q] + s3 / s2 * (d->r2[q] * d->r2[q]))));
        }
    return v;
}

/* derivatives and speed cap of the node at n->X */
HOT static void node_sides(tp3g_axis *a, node_t *n)
{
    const seg_t *r = seg_i(a, seg_at(a, n->X + 1e-9)), *l = seg_i(a, seg_at(a, n->X - 1e-9));
    const double f = fmin(l->vp, r->vp);
    int i;

    der_at(r, n->X, &n->R);
    der_at(l, n->X, &n->L);
    n->CB = f * f;
    n->straight = r->straight && l->straight;
    {                                                         /* very short rows: no faster than words - 1 of them in one ms, and WSTOP - WROOM of them are enough for a stop */
        long k;
        row_at(a, n->X, &k);
        if (k + a->words - 2 < a->rhi) {
            const double w = (a->rl[(k + a->words - 2) % NROW].s1 - n->X) / TICK;
            n->CB = fmin(n->CB, fmax(a->bl, w * w));
        }
        if (k + WSTOP - WROOM < a->rhi) {
            const double w = a->rl[(k + WSTOP - WROOM) % NROW].s1 - n->X, c = cbrt(w * w * fmin(l->Jp, r->Jp));
            n->CB = fmin(n->CB, fmax(a->bl, c * c));
        }
    }
    for (i = 0; i < NAX; i++) {
        if (fabs(n->R.r1[i]) > 1e-9)
            n->CB = fmin(n->CB, (a->lim.vel[i] / n->R.r1[i]) * (a->lim.vel[i] / n->R.r1[i]));
        if (fabs(n->L.r1[i]) > 1e-9)
            n->CB = fmin(n->CB, (a->lim.vel[i] / n->L.r1[i]) * (a->lim.vel[i] / n->L.r1[i]));
    }
    {                                                         /* a long turn: not faster than a prompt stop can begin from (turn_cap), on both sides */
        const double w = fmin(turn_cap(a, r, &n->R), turn_cap(a, l, &n->L));
        n->CB = fmin(n->CB, w * w);
    }
    n->fed = f == fmin(l->wp, r->wp) && n->CB >= f * f && f <= fmin(l->vs, r->vs);
}

static void own_speed(const tp3g_axis *a, const tp3g_der *d, double *own)
{
    int i;

    for (i = 0; i < NAX; i++) {
        const double r2 = fabs(d->r2[i]), r3 = fabs(d->r3[i]);
        if (r2 > 1e-9)
            *own = fmin(*own, 0.8 * a->lim.acc[i] / r2);
        if (r3 > 1e-9) {
            const double c = cbrt(0.7 * a->lim.jerk[i] / r3);
            *own = fmin(*own, c * c);
        }
    }
}

/* the node where the known way ended, now that it goes on: what the way behind it allows was not known when it was laid */
static void node_again(tp3g_axis *a, node_t *n)
{
    node_sides(a, n);
    own_speed(a, &n->R, &n->own);
    n->est = fmin(n->est, fmin(n->CB, n->own));
    n->lo = fmin(a->bl, 0.1 * fmin(fmax(n->est, 1e-4), fmin(n->CB, n->own)));      /* lowest() */
}

/* where the plan of a new node begins: the speed of the place itself, at most the present one (at least 20 mm/s) */
static double guess(const tp3g_axis *a, const node_t *n) { return fmax(n->lo, fmin(n->est, fmin(fmin(n->CB, n->own), fmax(400.0, a->v2)))); }

/* the lowest speed (squared) of a node in the solver: a tenth of what the place allows and what can be reached there, never above bl */
static double lowest(const tp3g_axis *a, const node_t *n) { return fmin(a->bl, 0.1 * fmin(fmax(n->est, 1e-4), fmin(n->CB, n->own))); }

HOT static void node_add(tp3g_axis *a, nodes_t *ns, double X, double est, int quarters, int plan)
{
    node_t *n = nd(ns, ns->hi);
    const double prev = ns->hi > ns->lo ? nd(ns, ns->hi - 1)->X : X;
    int i;

    n->X = X;
    n->est = est;
    node_sides(a, n);
    n->np = 0;
    if (ns->hi > ns->lo)
        inner_points(a, prev, X, n, quarters);
    n->own = 1e30;
    own_speed(a, &n->L, &n->own);
    own_speed(a, &n->R, &n->own);
    for (i = 0; i < n->np; i++)
        own_speed(a, &n->d[i], &n->own);
    n->lo = lowest(a, n);
    if (plan) {
        const long k = ns->hi % NNOD;
        a->BG[k] = guess(a, n);
        a->PG[k] = a->CG[k] = 0.0;
    }
    ns->hi++;
    if (ns->hi - ns->lo > NNOD - 1)
        ns->lo = ns->hi - (NNOD - 1);
}

/* first node with X > s; hi when there is none */
HOT static long node_after(nodes_t *ns, double s)
{
    long lo = ns->lo, hi = ns->hi;

    while (lo < hi) {                                      /* at most 10 halvings */
        const long m = (lo + hi) / 2;
        if (nd(ns, m)->X <= s)
            lo = m + 1;
        else
            hi = m;
    }
    return lo;
}

/* ---- where the nodes lie: in equal times near rests and slow places, not in equal lengths ---- */
/* twice the way to stop from the speed v: v sqrt(v / J) while the acceleration A is not reached (v <= A^2 / J), above it v (v / A + A / J) / 2 */
static double twice_way(double v, double A, double J) { return v <= A * A / J ? 2 * v * sqrt(v / J) : v * (v / A + A / J); }

/* the way from a place of the speed w to the node m stages in: stages of the same time tau, driven with the jerk J, as long as they are shorter than dm; then each GROW times the one before; none longer than top */
static double spread(const nodes_t *ns, double w, int m)
{
    const double tau = ns->tau;
    double sum = 0, l = 0;
    int i;

    for (i = 1; i <= m; i++) {                              /* at most RAMPS */
        const double t = i * tau;
        l = l < ns->dm ? fmin(ns->dm, w * tau + 0.5 * ns->J * tau * (t * (t - tau) + tau * tau / 3)) : l * GROW;
        sum += fmin(l, ns->top);
    }
    return sum;
}

/* the speed that can be reached at the distance d from a place of the speed w */
static double reached(double w, double J, double d) { return cbrt(w * w * w + 4.5 * J * d * d); }

/* the speed a place allows by itself: feed, curvature and its change, on both sides */
static double place_speed(tp3g_axis *a, double X)
{
    const seg_t *l = seg_i(a, seg_at(a, X - 1e-9)), *r = seg_i(a, seg_at(a, X + 1e-9));
    double b = fmin(l->vp, r->vp) * fmin(l->vp, r->vp);
    tp3g_der d;

    der_at(l, X, &d);
    own_speed(a, &d, &b);
    der_at(r, X, &d);
    own_speed(a, &d, &b);
    return sqrt(b);
}

#define RAMPS 200                  /* stages spread from both ends of one stretch, at most */
/* split the stretch g from z0 on: n0 stages spread from its start, nm equal ones as long as top, the rest spread from its end */
static void split(tp3g_axis *a, nodes_t *ns, const seg_t *g, double z0, double z1, double dm)
{
    const node_t *n = nd(ns, ns->hi - 1);                  /* the last node, at z0 or some short pieces in front of it */
    const double D = z1 - z0;
    int m, n1 = 0;

    ns->z0 = z0;
    ns->z1 = z1;
    ns->dm = dm;
    ns->J = g->js;
    ns->tau = a->tau;
    ns->w0 = sqrt(fmin(n->est, fmin(n->CB, n->own)));
    if (z0 > n->X)
        ns->w0 = fmin(place_speed(a, z0), reached(ns->w0, ns->J, z0 - n->X));
    ns->w1 = place_speed(a, z1);
    if (a->closed && z1 >= a->cend - 1e-9)                  /* at rest there; with this speed the plan may pass it, the last stop ends on it */
        ns->w1 = fmin(ns->w1, sqrt(a->bl));
    ns->in = g->vp * g->vp;
    ns->top = fmax(dm, (a->hz0 + twice_way(g->vp, g->Ap, g->Jp)) / 12);       /* also on a long straight line about a dozen stages lie in the view of the plan, at the feed of this line */
    if (!g->straight) {
        for (m = 0; m <= 8; m++) {
            tp3g_der d;
            der_at(g, z0 + D * m / 8, &d);
            own_speed(a, &d, &ns->in);
        }
        ns->top = fmin(dm, fmax(D / 24, ns->tau * sqrt(ns->in)));      /* a slow piece has as many stages as it takes time, up to 24 */
    }
    ns->n0 = ns->nm = 0;
    ns->s0 = ns->s1 = 0;
    while (ns->s0 + ns->s1 < D - 1e-9 && ns->n0 + n1 < RAMPS) {
        const double t0 = spread(ns, ns->w0, ns->n0 + 1), t1 = spread(ns, ns->w1, n1 + 1);
        if (fmin(t0 - ns->s0, t1 - ns->s1) >= ns->top * (1 - 1e-9))
            break;
        if (t0 - ns->s0 <= t1 - ns->s1) {
            ns->s0 = t0;
            ns->n0++;
        } else {
            ns->s1 = t1;
            n1++;
        }
    }
    ns->sc = 1;
    if (D - ns->s0 - ns->s1 > 1e-9)
        ns->nm = 1 + (int)fmin(1e6, (D - ns->s0 - ns->s1) / ns->top - 1e-9);
    else
        ns->sc = D / (ns->s0 + ns->s1);
    ns->r = ns->n0 + ns->nm + n1;
    ns->i = 0;
}

/* the place of the node i of the stretch */
static double node_place(const nodes_t *ns, int i)
{
    if (i >= ns->r)
        return ns->z1;
    if (i <= ns->n0)
        return ns->z0 + ns->sc * spread(ns, ns->w0, i);
    if (i <= ns->n0 + ns->nm)
        return ns->z0 + ns->s0 + (ns->z1 - ns->z0 - ns->s0 - ns->s1) * (i - ns->n0) / ns->nm;
    return ns->z1 - ns->sc * spread(ns, ns->w1, ns->r - i);
}

#define SHORT (2 * TICK)            /* pieces of the path that are passed in less time share a stage: a step of 1 ms cannot tell them apart, and the solver sees as far as it has to */
/* make nodes up to upto, spacing at most dm in curves: every stretch is split once, its whole length taken, so a node does not move when more rows come */
HOT static void nodes_upto(tp3g_axis *a, nodes_t *ns, double from, double upto, double dm, int quarters, int plan)
{
    int n, m;

    if (ns->hi == ns->lo) {
        node_add(a, ns, from, a->v2, quarters, plan);
        ns->sid = -1;
        ns->pos = from;
        ns->turns = 0;
        ns->open = 0;
    }
    for (n = 0; n < 8 * NNOD; n++) {
        const double last = ns->pos;
        double z1, X, v;
        long id;
        seg_t *g;

        if (last >= upto - 1e-9 || ns->hi - node_after(ns, from) >= NSMAX + 16)
            break;
        pull_upto(a, last + 2e-9);
        id = seg_at(a, last + 1e-9);
        g = seg_i(a, id);
        if (g->s1 <= last + 1e-9)
            break;                                          /* the known way ends here */
        if (ns->open) {
            node_again(a, nd(ns, ns->hi - 1));
            ns->open = 0;
        }
        for (m = 0; m < PULL_MAX && id == a->shi - 1; m++)
            if (!pull(a))
                break;
        z1 = id < a->shi - 1 ? g->s1 : fmax(g->send, g->s1);
        if (ns->sid != id || ns->z1 != z1) {
            ns->sid = id;
            split(a, ns, g, last, z1, dm);
        }
        ns->i++;
        X = node_place(ns, ns->i);
        if (X <= last + 1e-9)
            continue;
        if (X > g->s1 + 1e-9) {                              /* the known way ends inside the stretch: a node at its end when that is far enough */
            if (g->s1 - last > 0.5 * dm || (g->s1 >= a->cend - 1e-9 && g->s1 - last > 1e-6)) {    /* a closed end has its node */
                v = reached(ns->w0, ns->J, g->s1 - ns->z0);
                node_add(a, ns, g->s1, fmin(ns->in, v * v), quarters, plan);
                ns->sid = -1;
                ns->pos = g->s1;
                ns->turns = 0;
                ns->open = g->s1 < a->cend - 1e-9;
            } else {
                ns->i--;                                    /* this node is asked for again when more of the way is known */
            }
            break;
        }
        v = fmin(reached(ns->w0, ns->J, X - ns->z0), reached(ns->w1, ns->J, ns->z1 - X));
        v = fmin(v, sqrt(ns->in));
        ns->pos = X;
        if (ns->i >= ns->r && id < a->shi - 1 && X < a->cend - 1e-9 && X - nd(ns, ns->hi - 1)->X < SHORT * v) {
            const seg_t *next = seg_i(a, id + 1);
            if (next->wp == g->wp && ns->turns + !g->straight + !next->straight <= 3) {      /* no node at this border; the feed is asked at nodes only, so it has to be the same */
                ns->turns += !g->straight;
                continue;
            }
        }
        node_add(a, ns, X, v * v, quarters, plan);
        ns->turns = 0;
        ns->open = id == a->shi - 1 && X >= g->s1 - 1e-9 && X < a->cend - 1e-9;
    }
}

/* ---- the quick check: the same quantities as the judge, at chosen samples; ends at the first value over a limit ---- */
HOT static inline double share_at(tp3g_axis *a, const seg_t *g, const st3 *x, double j)
{
    tp3g_der d;
    double m = x->v / g->vp;
    const double v = x->v, ac = x->a;
    unsigned mask = g->mask;

    a->cnt.samples++;
    a->store -= U_SAMPLE;
    der_at(g, x->s, &d);
    while (mask) {                                           /* at most 9 */
        const int i = __builtin_ctz(mask);
        const double r1 = d.r1[i], r2 = d.r2[i], r3 = d.r3[i];
        const double e1 = fabs(v * r1) / a->lim.vel[i], e2 = fabs(ac * r1 + v * v * r2) / a->lim.acc[i], e3 = fabs(j * r1 + 3 * v * ac * r2 + v * v * v * r3) / a->lim.jerk[i];
        mask &= mask - 1;
        m = m > e1 ? m : e1;
        m = m > e2 ? m : e2;
        m = m > e3 ? m : e3;
    }
    return m;
}

#define QMAX (1 - 8.5e-8)         /* the quick check: a share above this, or speed backwards, is refused */

/* the time at which the piece passes se (inside its way): Newton with a bracket */
HOT static double crossing(const st3 *x0, double j, double T, double se, double s1)
{
    double a = 0, b = T, t = T * (se - x0->s) / (s1 - x0->s);
    int it;

    for (it = 0; it < 30; it++) {
        const st3 x = adv(*x0, j, t);
        double tn;
        if (x.s < se)
            a = t;
        else
            b = t;
        tn = x.v != 0 ? t - (x.s - se) / x.v : 0.5 * (a + b);
        if (!(tn > a && tn < b))
            tn = 0.5 * (a + b);
        if (fabs(tn - t) < 1e-13)
            return tn;
        t = tn;
    }
    return t;
}

/* one constant-jerk motion piece of length T from x0: 1 = kept; 0 = *place says where the first over value is */
HOT static int check_piece(tp3g_axis *a, const st3 *x0, double j, double T, double *place)
{
    const double s1 = adv_s(x0, j, T);
    long id = seg_at(a, x0->s + 1e-12);
    double t0 = 0;
    int guard;

    if (!(fabs(j) < 1e12)) {                                 /* no number, or none that means anything: every comparison below would let it pass */
        *place = x0->s;
        return 0;
    }
    for (guard = 0; guard < NSEG; guard++) {
        const seg_t *g = seg_i(a, id);
        const int more = id + 1 < a->shi && g->s1 < s1;
        const double t1 = more ? crossing(x0, j, T, g->s1, s1) : T;

        if (t1 - t0 > 1e-12) {
            const st3 xa = adv(*x0, j, t0), xb = adv(*x0, j, t1);
            const double tv = j != 0 ? -x0->a / j : -1;
            double p0 = 0, p1 = 0, h;
            int n = 1, m;

            if (!g->straight) {
                const double ds = xb.s - xa.s, len = g->send - g->s0;
                const double want = 2 + ds * g->kap * 8 + (t1 - t0) * 200 + (len > 0 ? 6 * ds / len : 0);
                n = want < 48 ? (int)want : 48;
            }
            h = (t1 - t0) / n;
            for (m = 0; m <= n; m++) {
                const double t = m == n ? t1 : t0 + h * m;
                const st3 x = adv(*x0, j, t);
                const double s = share_at(a, g, &x, j);
                if (s > QMAX || x.v < -1e-7) {
                    *place = x.s;
                    return 0;
                }
                if (m >= 2 && p1 >= p0 && p1 >= s && p1 > 0.98) {      /* a peak between the samples */
                    const double den = p0 - 2 * p1 + s;
                    if (den < 0) {
                        const st3 y = adv(*x0, j, t0 + h * (m - 1) + h * 0.5 * (p0 - s) / den);
                        if (share_at(a, g, &y, j) > QMAX) {
                            *place = y.s;
                            return 0;
                        }
                    }
                }
                p0 = p1;
                p1 = s;
            }
            if (tv > t0 && tv < t1) {                        /* the vertex of the speed */
                const st3 x = adv(*x0, j, tv);
                if (share_at(a, g, &x, j) > QMAX || x.v < -1e-7) {
                    *place = x.s;
                    return 0;
                }
            }
        }
        if (!more)
            return 1;
        t0 = t1;
        id++;
    }
    return 0;
}

/* ---- whole steps: the landing and the four rules for a prompt stop ---- */
static inline void piece_set(tp3g_pc *o, double j, int n)
{
    o->j = j;
    o->h = n * TICK;
    TP3G_PO(*o);
}

/* the whole steps of the shortest stop from speed v > 0 and acceleration a: c[0] to the largest braking, c[1] there, c[2] back to the last braking F. 0 = none (longer than 100 s) */
HOT static int land_steps(double v, double a, double jl, double jp, double amax, double F, int *c)
{
    const double rest = v - (F > 0 ? F * F / (2 * jp) : 0);
    double pk2 = jl * rest + (a * a + F * F) / 2, pk, t1, t2 = 0, t3;

    if (rest > 0 && pk2 > F * F && (a >= 0 || pk2 > a * a)) {    /* braking below the last one or above the present one; a positive acceleration asks nothing of the peak */
        pk = sqrt(pk2);
        if (pk > amax) {
            const double am = fmax(amax, -a);
            t2 = fmax(0.0, (pk * pk - am * am) / (jl * am));
            pk = am;
        }
        t1 = (a + pk) / jl;
        t3 = (pk - F) / jl;
    } else {                                                  /* let go at once */
        if (!(a < 0))
            return 0;
        t1 = 0;
        t3 = 2 * v / -a;
    }
    if (!(t1 < 100 && t2 < 100 && t3 < 100))
        return 0;
    c[0] = t1 > 0 ? (int)ceil(t1 / TICK - 1e-9) : 1;
    c[1] = (int)ceil(t2 / TICK - 1e-9);
    c[2] = (int)ceil(t3 / TICK - 1e-9);
    return 1;
}

/* from speed v > 0 and acceleration a to rest in whole steps: n1 steps to braking -P, n2 steps there, n3 steps back to the last braking F and one step of the full jerk jp to rest
 * (F = 0: no last step). Jerk of n1 and n3 at most jl, P at most amax. Of the step numbers around the continuous solution the shortest is taken in which no two judged ms in a row begin below
 * the smallest braking hold (tk = the ms of the stop in front of this). Returns the number of pieces, 0 = none */
HOT static int land_f(double v, double a, double jl, double jp, double amax, double F, int tk, double hold, tp3g_pc *o)
{
    const double e = F > 0 ? 1 : 0;
    int c[3], n1, n2, n3, best = 1 << 30, b1 = 0, b2 = 0, b3 = 0;
    double bP = 0;

    if (!land_steps(v, a, jl, jp, amax, F, c))
        return 0;
    for (n1 = c[0] - 2 > 1 ? c[0] - 2 : 1; n1 <= c[0] + 3; n1++) {          /* at most 6 x 7 x 4 */
        for (n3 = c[2] - 3 > 1 ? c[2] - 3 : 1; n3 <= c[2] + 3; n3++) {
            for (n2 = c[1] - 1 > 0 ? c[1] - 1 : 0; n2 <= c[1] + 2; n2++) {
                const double P = (v / TICK + 0.5 * n1 * a - 0.5 * (n3 + e) * F) / (0.5 * n1 + n2 + 0.5 * n3);
                const int total = n1 + n2 + n3;
                if (total >= best || !(P >= F * (1 - 1e-9)) || !(P <= fmax(amax, -a) * (1 + 1e-9)))
                    continue;
                if (!(fabs(-P - a) <= jl * n1 * TICK * (1 + 1e-9)) || !((P - F) <= jl * n3 * TICK * (1 + 1e-9)))
                    continue;
                if (a > 1e-6) {
                    const double d = (P + a) / n1;            /* the acceleration taken back in each ms */
                    const int k = (int)ceil((a - 1e-6) / d);  /* the first ms that begins at or below zero; the next one has to begin with enough braking */
                    if (tk + k >= tp3g_stop_n - 1 && k < n1 && !((k + 1) * d - a >= LOW(hold)))
                        continue;
                }
                best = total;
                b1 = n1;
                b2 = n2;
                b3 = n3;
                bP = P;
            }
        }
    }
    if (!b1)
        return 0;
    {
        int n = 0;
        piece_set(&o[n++], (-bP - a) / (b1 * TICK), b1);
        if (b2)
            piece_set(&o[n++], 0.0, b2);
        piece_set(&o[n++], (bP - F) / (b3 * TICK), b3);
        if (F > 0)
            piece_set(&o[n++], F / TICK, 1);
        return n;
    }
}

/* speed and way behind n[0] steps from acceleration a to -P1, n[1] steps to -P2, n[2] steps to -F and one step to 0 (F = 0: without it) */
HOT static void land_sum(double v, double a, const int *n, double P1, double P2, double F, double *ve, double *se)
{
    const double lv[4] = { a, -P1, -P2, -F };
    double s = 0;
    int i;

    for (i = 0; i < 3; i++) {
        const double h = n[i] * TICK;
        s += h * (v + h * (2 * lv[i] + lv[i + 1]) / 6);
        v += h * (lv[i] + lv[i + 1]) / 2;
    }
    if (F > 0) {
        s += TICK * (v - TICK * F / 3);
        v -= TICK * F / 2;
    }
    *ve = v;
    *se = s;
}

/* a stop from x that ends at rest ON the place to: braking P1 and P2 at the two inner borders of the steps. Speed and way behind the last step are linear in P1 and P2, two equations give both. Of the step
 * numbers around the shortest stop and up to 6 ms more the smallest sum is taken, and there the softest. Returns the number of pieces, 0 = none */
HOT static int land_on(const st3 *x, double to, double jl, double amax, double F, tp3g_pc *o)
{
    const double v = x->v, a = x->a, d = to - x->s;
    int c[3], n[3], N, b[3] = { 0 }, i;
    double top = 1e300, B1 = 0, B2 = 0;

    if (!(v > 0) || !land_steps(v, a, jl, jl, amax, F, c))
        return 0;
    for (N = c[0] + c[1] + c[2] - 2; N <= c[0] + c[1] + c[2] + 6 && !b[0]; N++) {       /* at most 9 x 7 x 7 */
        for (n[0] = c[0] - 3 > 1 ? c[0] - 3 : 1; n[0] <= c[0] + 3; n[0]++) {
            for (n[2] = c[2] - 3 > 1 ? c[2] - 3 : 1; n[2] <= c[2] + 3; n[2]++) {
                double v0, s0, v1, s1, v2, s2, det, P1 = 0, P2 = 0;
                n[1] = N - n[0] - n[2];
                if (n[1] < 1)
                    continue;
                land_sum(v, a, n, 0, 0, F, &v0, &s0);
                land_sum(v, a, n, 1, 0, F, &v1, &s1);
                land_sum(v, a, n, 0, 1, F, &v2, &s2);
                v1 -= v0;
                s1 -= s0;
                v2 -= v0;
                s2 -= s0;
                det = v1 * s2 - v2 * s1;
                if (!(fabs(det) > 0))
                    continue;
                for (i = 0; i < 2; i++) {                     /* the second time what rounding has left */
                    double ve, se;
                    land_sum(v, a, n, P1, P2, F, &ve, &se);
                    P1 += (-ve * s2 - (d - se) * v2) / det;
                    P2 += (v1 * (d - se) + s1 * ve) / det;
                }
                if (!(P1 >= 0 && P2 >= 0 && fmax(P1, P2) <= amax && fmax(P1, P2) < top))
                    continue;
                if (!(fabs(P1 + a) <= jl * n[0] * TICK) || !(fabs(P2 - P1) <= jl * n[1] * TICK) || !(fabs(P2 - F) <= jl * n[2] * TICK))
                    continue;
                top = fmax(P1, P2);
                B1 = P1;
                B2 = P2;
                for (i = 0; i < 3; i++)
                    b[i] = n[i];
            }
        }
    }
    if (!b[0])
        return 0;
    piece_set(&o[0], (-B1 - a) / (b[0] * TICK), b[0]);
    piece_set(&o[1], (B1 - B2) / (b[1] * TICK), b[1]);
    piece_set(&o[2], (B2 - F) / (b[2] * TICK), b[2]);
    if (F > 0)
        piece_set(&o[3], F / TICK, 1);
    return F > 0 ? 4 : 3;
}

/* the simple stop: full jerk, with the last step from jp x 1 ms; very slow: without that step. o has room for 5 */
HOT static int closing(double v, double a, double jp, double amax, int tk, double hold, tp3g_pc *o)
{
    int n;

    if (!(v > 0))
        return 0;
    n = land_f(v, a, jp, jp, amax, jp * TICK, tk, hold, o);
    return n ? n : land_f(v, a, jp, jp, amax, 0.0, tk, hold, o);
}

/* the gentler last stop: take back to the smallest braking with the full jerk, brake and let go with frac of it, the last step full. o has room for 6 */
HOT static int closing_g(double v, double a, double jp, double frac, double amax, int tk, double hold, tp3g_pc *o)
{
    const double F = jp * TICK, H = fmax(F, hold);
    int n = 0, k;

    if (!(v > 0))
        return 0;
    if (a > -H) {
        const int m = (int)ceil((a + H) / (jp * TICK) - 1e-9);
        const double j0 = m > 0 ? (-H - a) / (m * TICK) : 0, t = m * TICK;
        if (m > 0) {
            v += a * t + j0 * t * t / 2;
            if (!(v > 0))
                return 0;
            piece_set(&o[n++], j0, m);
            a = -H;
            tk += m;
        }
    }
    k = land_f(v, a, jp * frac, jp, amax, F, tk, hold, o + n);
    return k ? n + k : 0;
}

/* three parts of the rule for prompt stops on the 1 ms grid of the stop (ms from tp3g_stop_n - 1 on are judged): 1 = held or raised while the acceleration is still to be taken back, or a cruise, or speeding up
 * again. The fourth part, the smallest braking, needs the whole stop: floor_broken */
HOT static int rules_run(rule_t *r, st3 *x, const tp3g_pc *p, int np)
{
    const double e = 1e-6 * MM;                               /* the checker's, in its unit */
    int i, m, bad = 0;

    for (i = 0; i < np; i++) {
        const int n = (int)(p[i].h / TICK + 0.5);
        const double j = p[i].j;
        for (m = 0; m < n; m++) {                             /* at most the length of the stop in ms */
            const st3 y = adv(*x, j, TICK);
            if (r->tk++ >= tp3g_stop_n - 1) {
                if (x->a > e)
                    bad |= !(x->a - y.a > 2 * e || y.a <= e);           /* the checker asks for e */
                else if (x->a >= -e)
                    bad |= x->v > 1e-9 * MM && !(y.a < -e || y.v <= 1e-9 * MM);
                else
                    bad |= y.a > e;
            }
            *x = y;
        }
    }
    return bad;
}

/* the fourth part, as chk_p2_floor_sample in tp3chk_eval.h judges it: from tau = tp3g_stop_n - 1 ms on no two ms in a row begin with less braking than one ms of the smallest jerk of the rows under the stop, or than their
 * smallest acceleration; the last ramp to rest is free. While the stop is played, what is left of it is judged as a stop of its own: so for each ms the rows count from the place tau before it on.
 * Beside it the words: each ms of the stop is a step when it is played.
 * The stop is SH.st from SH.x1 on and cl behind it, it ends at the place send. In a block the track begins with the steps in front of the stop, and the ms count from there. 1 = broken */
HOT static int floor_broken(const tp3g_axis *a, const tp3g_pc *cl, int n, double send)
{
    double back[NBLK] = { 0 }, J = 1e300, A = 1e300;          /* back: the places of the last tau ms */
    const int tau = tp3g_stop_n - 1, ring = tau > 0 ? tau : 1, pre = a->pre, np = pre + SH.ns + n;
    st3 x = pre ? a->bx[1] : SH.x1;
    long k, q, first, last;
    int i, m, tk = 0, before = 0, all = pre;

    for (i = 0; i < SH.ns + n; i++)
        all += (int)((i < SH.ns ? SH.st[i].h : cl[i - SH.ns].h) / TICK + 0.5);
    row_at(a, x.s, &first);
    row_at(a, send, &last);
    if (last - first + np > WSTOP)
        return 1;
    for (k = last; k >= first; k--) {                         /* at most NROW */
        J = SH.restJ[k % NROW] = fmin(J, a->rl[k % NROW].J);
        A = SH.restA[k % NROW] = fmin(A, a->rl[k % NROW].A);
    }
    for (k = q = first, i = 0; i < np; i++) {                 /* at most NBLK + SCAP */
        const int o = i - pre;
        const tp3g_pc *p = o < 0 ? NULL : o < SH.ns ? &SH.st[o] : &cl[o - SH.ns];
        const int steps = p ? (int)(p->h / TICK + 0.5) : 1;
        const double jk = p ? p->j : a->bu[i + 1];
        for (m = 0; m < steps; m++, tk++) {                   /* at most the length of the stop in ms */
            int now = 0;
            if (tk >= tau && x.a <= 1e-6 * MM && x.v > 1e-9 * MM) {     /* the tolerances of the checker, in its unit */
                const double b = tau > 0 ? back[tk % ring] : x.s;
                while (k < last && b >= a->rl[k % NROW].s1 - 1e-9 * MM)      /* at most NROW in the whole call */
                    k++;
                J = SH.restJ[k % NROW];
                now = -x.a < LOW(fmin(J * TICK, SH.restA[k % NROW])) && x.v > x.a * x.a / J;
                if (now && before)
                    return 1;
            }
            before = now;
            back[tk % ring] = x.s;
            x = adv(x, jk, TICK);
            {
                const long q0 = q;
                while (q < last && x.s >= a->rl[q % NROW].s1 - 1e-9 * MM)                /* as k */
                    q++;
                if (q - q0 + 1 > (all - tk > 4 ? a->words : a->words - WEND))
                    return 1;
            }
        }
    }
    return 0;
}

/* ---- the judge ---- */
/* seg_at for a place in machine units: next to a border the product with MM can fall on the other side */
static long seg_at_unit(const tp3g_axis *a, double s)
{
    long lo = a->slo, hi = a->shi;

    while (hi - lo > 1) {                                  /* at most 11 halvings */
        const long m = (lo + hi) / 2;
        if (a->seg[m % NSEG].us0 <= s)
            lo = m;
        else
            hi = m;
    }
    return lo;
}

/* ---- a filter in front of the judge's walk: the same walk, the state in intervals that contain it in place of exact sums. The exact sums take more than half
 * of the time of a walk, and only a value right at a limit needs them. 1: every limit is kept, shown by the same nodes (axj_judge); 0: not sure, and then the
 * exact walk is asked. It never says no. jlim lies 7e-8 below the machine and the intervals are wider by about 1e-12 of a value: what is sure here is taken by
 * the checker, whose limits are the machine's. ---- */
static inline axj_iv minus(double x, double y) { return axj_sub(axj_pt(x), axj_pt(y)); }

HOT static int sure_walk(const tpn_axlim *lim, const axj_span *path, int np, const double st[3], const axj_mp *mo, int nm, int rest)
{
    const double base = path[0].s0;
    axj_iv s = minus(st[0], base), v = axj_pt(st[1]), a = axj_pt(st[2]);
    axj_geo g;
    axj_why why;
    int i, k = 0, have = -1;

    if (np < 1 || !axj_limits_ok(lim) || !(st[0] >= base) || !(fabs(st[0]) <= 1e9) || !(fabs(st[1]) <= 1e9) || !(fabs(st[2]) <= 1e12))
        return 0;
    for (i = 1; i < np; i++)
        if (path[i].s0 != path[i - 1].s1)
            return 0;
    axj_why_clear(&why);
    for (i = 0; i < nm; i++) {                                /* at most the words of a stop */
        const double j = mo[i].j, h = mo[i].h;
        double tc = 0;
        axj_mot m0, m;
        axj_iv end;
        int n;
        if (!(h >= 0 && h <= 1e3) || !(fabs(j) <= 1e12) || (j != 0 && !(fabs(j) * h * h * h > 1e-250)))     /* the last: the exact sums refuse it */
            return 0;
        if (h == 0)
            continue;
        while (k + 1 < np && s.lo >= minus(path[k].s1, base).hi)     /* certainly at the border or behind it */
            k++;
        if (i && !(s.lo >= minus(path[k].s0, base).hi))        /* a hair back over a border */
            return 0;
        m0.d0 = s; m0.v0 = v; m0.a0 = a; m0.j = j; m0.j6 = axj_quot(j, 6.0); m0.t0 = 0;
        end = axj_dat(&m0, h);
        if (!(axj_vrange(&m0, 0, h).lo >= -AXJ_REV * (1 + fabs(v.lo))))
            return 0;
        for (n = k;; n++) {                                   /* at most np pieces */
            double th = h, tlo = 0;
            int beyond;
            while (n + 1 < np && path[n].s1 == path[n].s0)
                n++;
            beyond = !(end.hi <= minus(path[n].s1, base).lo);  /* may be behind this piece */
            if (beyond && n + 1 >= np)
                return 0;
            if (have != n && axj_prep(&g, path[n].q, path[n].s0, path[n].s1))
                return 0;
            have = n;
            m = m0;
            m.d0 = axj_sub(s, minus(path[n].s0, base));
            if (beyond)
                axj_bracket(&m, minus(path[n].s1, path[n].s0), tc, h, &tlo, &th);
            if (th >= tc && axj_judge(lim, &g, &m, tc, th, &why))
                return 0;
            if (!beyond)
                break;
            tc = tlo > 0 ? tlo : 0;
        }
        v = axj_vat(&m0, h);
        a = axj_aat(&m0, h);
        s = end;
    }
    return !rest || (v.lo >= -AXJ_REST_V && v.hi <= AXJ_REST_V && a.lo >= -AXJ_REST_A && a.hi <= AXJ_REST_A);
}

/* step (from s0) and stop (from s1) as words; the walk of the judge and the feed of every stretch met. All of it in machine units: us0, us1, uvp, not s0, s1, vp */
HOT static int words_ok(tp3g_axis *a, const double s0[3], const axj_mp *step, int m1, const double s1[3], const axj_mp *stop, int m2)
{
    st3 x = { s0[0], s0[1], s0[2] };
    double far = s1[0], lo = fmin(s0[0], s1[0]);
    long first, id, last;
    int i, k, np = 0;
    axj_state w;
    axj_why why;

    a->cnt.judged++;
    a->store -= (long)U_SURE * (m1 + m2);
    a->keep = fmin(s0[0], s1[0]) * MM;
    {
        st3 y = { s1[0], s1[1], s1[2] };
        for (i = 0; i < m2; i++)                              /* at most NWALK */
            y = adv(y, stop[i].j, stop[i].h);
        far = fmax(far, y.s);
    }
    pull_upto(a, (far + 1e-6) * MM);
    if (a->shi <= a->slo || lo < seg_i(a, a->slo)->us0 - 1e-9)
        return 0;
    first = seg_at_unit(a, lo + 1e-12);
    last = seg_at_unit(a, far);
    if (first > a->slo && seg_i(a, first)->us0 >= lo - 1e-9)
        first--;
    if (last + 1 < a->shi)
        last++;
    for (id = first; id <= last; id++) {
        const seg_t *g = seg_i(a, id);
        if (np >= NSPAN)
            return 0;
        SH.span[np].q = &g->p;
        SH.span[np].s0 = g->us0;
        SH.span[np].s1 = g->us1;
        if (np && SH.span[np - 1].s1 != g->us0) {
            if (fabs(SH.span[np - 1].s1 - g->us0) > 1e-9)
                return 0;
            SH.span[np - 1].s1 = g->us0;
        }
        np++;
    }
    if (m1 && !sure_walk(&a->jlim, SH.span, np, s0, step, m1, 0)) {
        a->store -= (long)U_WORD * m1;
        if (axj_state_init(&w, s0[0], s0[1], s0[2]) || axj_walk(&a->jlim, SH.span, np, &w, step, m1, 0, &why))
            goto no;
    }
    if (!sure_walk(&a->jlim, SH.span, np, s1, stop, m2, 1)) {
        a->store -= (long)U_WORD * m2;
        if (axj_state_init(&w, s1[0], s1[1], s1[2]) || axj_walk(&a->jlim, SH.span, np, &w, stop, m2, 1, &why))
            goto no;
    }
    for (k = 0; k < 2; k++) {                                 /* v <= vp of every row met, exactly */
        const axj_mp *p = k ? stop : step;
        const int n = k ? m2 : m1;
        if (k)
            x = (st3){ s1[0], s1[1], s1[2] };
        for (i = 0; i < n; i++) {
            const st3 y = adv(x, p[i].j, p[i].h);
            const double tv = p[i].j != 0 ? -x.a / p[i].j : -1;
            double vm = fmax(x.v, y.v), vf = 1e30;
            if (tv > 0 && tv < p[i].h)
                vm = fmax(vm, adv(x, p[i].j, tv).v);
            for (id = seg_at_unit(a, x.s); id < a->shi; id++) {
                const seg_t *g = seg_i(a, id);
                vf = fmin(vf, g->uvp);
                if (g->us1 >= y.s)
                    break;
            }
            if (vm > vf) {                                    /* the lowest feed under the piece is below its top speed: look at each part */
                for (id = seg_at_unit(a, x.s); id < a->shi; id++) {
                    const seg_t *g = seg_i(a, id);
                    const double ta = g->us0 > x.s ? crossing(&x, p[i].j, p[i].h, g->us0, y.s) : 0;
                    const double tb = g->us1 < y.s ? crossing(&x, p[i].j, p[i].h, g->us1, y.s) : p[i].h;
                    double top = fmax(adv(x, p[i].j, ta).v, adv(x, p[i].j, tb).v);
                    if (tv > ta && tv < tb)
                        top = fmax(top, adv(x, p[i].j, tv).v);
                    if (top > g->uvp)
                        goto no;
                    if (g->us1 >= y.s)
                        break;
                }
            }
            x = y;
        }
    }
    return 1;
no:
    a->cnt.judge_refused++;
    return 0;
}

void tp3g_axis_keep(const double s[3], const tp3g_pc *pc, int n)
{
    typeof(RING[0]) *r = &RING[ring_n % NRING];

    if (n < 0 || n > SCAP + NBLK)
        return;
    r->x = s[0];
    r->v = s[1];
    r->a = s[2];
    r->n = n;
    memcpy(r->pc, pc, (size_t)n * sizeof *pc);
    ring_n++;
}

int tp3g_axis_ok(tp3g_axis *a, const double s0[3], const tp3g_pc *step, int m1, const double s1[3], const tp3g_pc *stop, int m2)
{
    const double t = now_ns();
    axj_mp s[8];
    int i;

    if (m1 < 0 || m1 > 8 || m2 < 0 || m2 > NWALK)
        return 0;
    for (i = 0; i < m1; i++)
        s[i] = (axj_mp){ step[i].j, step[i].h };
    for (i = 0; i < m2; i++)
        SH.mp[i] = (axj_mp){ stop[i].j, stop[i].h };
    i = words_ok(a, s0, s, m1, s1, SH.mp, m2);
    a->ns += now_ns() - t;
    return i;
}

int tp3g_axis_start(tp3g_axis *a, const double st[3], tp3g_pc *pc, int cap, int *n)
{
    unsigned long k;
    const unsigned long have = ring_n < NRING ? ring_n : NRING;

    (void)a;
    for (k = 0; k < have; k++) {                              /* at most NRING, newest first */
        const typeof(RING[0]) *r = &RING[(ring_n - 1 - k) % NRING];
        if ((r->x == st[0] || r->x - TP3_S_FRAME == st[0]) && r->v == st[1] && r->a == st[2] && r->n <= cap) {
            memcpy(pc, r->pc, (size_t)r->n * sizeof *pc);
            *n = r->n;
            return 1;
        }
    }
    return 0;
}

/* ---- the solver: primal-dual interior point, multiple shooting over the nodes, Riccati recursion ---- */
typedef double v4 __attribute__((vector_size(32), may_alias));
VEC static inline v4 set4(double x) { return (v4){ x, x, x, x }; }
#ifdef TP3G_PLAIN
typedef union { v4 v; __m128d h[2]; } v4h;      /* two halves: the same operations in the same order */
VEC static inline v4 vmin4(v4 a, v4 b) { v4h x = { a }, y = { b }; x.h[0] = _mm_min_pd(x.h[0], y.h[0]); x.h[1] = _mm_min_pd(x.h[1], y.h[1]); return x.v; }
VEC static inline v4 vmax4(v4 a, v4 b) { v4h x = { a }, y = { b }; x.h[0] = _mm_max_pd(x.h[0], y.h[0]); x.h[1] = _mm_max_pd(x.h[1], y.h[1]); return x.v; }
#else
VEC static inline v4 vmin4(v4 a, v4 b) { return (v4)_mm256_min_pd((__m256d)a, (__m256d)b); }
VEC static inline v4 vmax4(v4 a, v4 b) { return (v4)_mm256_max_pd((__m256d)a, (__m256d)b); }
#endif
VEC static inline double hsum(v4 a) { return a[0] + a[1] + a[2] + a[3]; }
#define V(x) (*(v4 *)&SH.x[r])

VEC static inline void row(double b_, double p_, double c_, double h, double relax)
{
    const int r = SH.nr;

    if (r >= MAXR - 3)
        return;
    SH.gB[r] = b_;
    SH.gP[r] = p_;
    SH.gC[r] = c_;
    SH.hh[r] = h;
    SH.rx[r] = relax;
    SH.nr++;
}

VEC static inline void end_stage(int i)                       /* padded to four with copies of the last row */
{
    if (SH.nr == SH.rs[i])
        row(0, 0, 0, 1, 0);
    while ((SH.nr - SH.rs[i]) & 3) {                          /* at most 3 */
        const int r = SH.nr;
        SH.gB[r] = SH.gB[r - 1];
        SH.gP[r] = SH.gP[r - 1];
        SH.gC[r] = SH.gC[r - 1];
        SH.hh[r] = SH.hh[r - 1];
        SH.rx[r] = SH.rx[r - 1];
        SH.nr++;
    }
    SH.rs[i + 1] = SH.nr;
}

HOT static int solve(double mutol)
{
    const int NS = SH.NS, nr = SH.nr;
    const double e1u = SH.e1 * 1e4, e2u = SH.e2 * 1e4;
    const double ulo_ = SH.ulo / 1e4, uhi_ = SH.uhi / 1e4, aim_ = SH.aim / 1e4, ur_ = SH.ur / 1e4;
    double uu = fmin(fmax(SH.u, SH.ulo + 1), SH.uhi - 1) / 1e4;
    double su = fmax(uu - ulo_, 1e-4), sv = fmax(uhi_ - uu, 1e-4), lu = 1e-2 / su, lv = 1e-2 / sv;
    const double RG = 1e-10, rho = SH.rho;
    const v4 smin = set4(0.3), mu0 = set4(0.2), R = set4(rho), tmin = set4(0.2 / rho), one = set4(1), zero = set4(0);
    v4 mus = zero, mp = zero;
    double mu = 0, maxp = 0;
    int i, r, its, conv = 0;
    const int nc = 2 * nr + 2;

    SH.b[0] = SH.b0bar + e1u * (uu - ur_);
    SH.p[0] = SH.p0bar + e2u * (uu - ur_);
    for (i = 0; i <= NS; i++) {
        const v4 bi = set4(SH.b[i]), pi = set4(SH.p[i]), ci = set4(i < NS ? SH.c[i] : 0);
        for (r = SH.rs[i]; r < SH.rs[i + 1]; r += 4) {
            v4 gz = V(gB) * bi + V(gP) * pi + V(gC) * ci, room = V(hh) - gz, t = vmax4(smin - room, tmin), s = room + t, l = vmin4(mu0 / s, set4(0.5 * rho));
            V(S) = s;
            V(T) = t;
            V(L) = l;
            V(rp) = zero;
            mus += s * l + t * (R - l);
        }
    }
    for (its = 0; its < SH.itlim; its++) {                    /* itlim is 40 for the plan, 12 for the stop */
        double maxd = 0, rl, rh, du = 0, dsl = 0, dll = 0, dsh = 0, dlh = 0, al = 1, ad = 1, sgm = 0;
        int pc;

        maxp = fmax(fmax(mp[0], mp[1]), fmax(mp[2], mp[3]));
        for (i = 0; i < NS; i++) {
            const double Di = SH.D[i];
            SH.defb[i] = SH.b[i] + SH.p[i] * Di + SH.c[i] * Di * Di / 2 - SH.b[i + 1];
            SH.defp[i] = SH.p[i] + SH.c[i] * Di - SH.p[i + 1];
            maxd = fmax(maxd, fmax(fabs(SH.defb[i]) / (fabs(SH.b[i + 1]) + 100), fabs(SH.defp[i]) / (fabs(SH.p[i + 1]) + 1000)));
        }
        rl = ulo_ - uu + su;
        rh = uu - uhi_ + sv;
        mu = (hsum(mus) + su * lu + sv * lv) / nc;
        if (mu < mutol && maxp < 1e-5 && maxd < 1e-6) {
            conv = 1;
            break;
        }
        if (!isfinite(mu) || mu > 1e10)
            break;
        for (i = 0; i <= NS; i++) {
            v4 hbb = zero, hbp = zero, hpp = zero, hbc = zero, hpc = zero, hcc = zero, qb = zero, qp = zero, qc = zero;
            for (r = SH.rs[i]; r < SH.rs[i + 1]; r += 4) {
                const v4 x = V(gB), y = V(gP), z = V(gC), s = V(S), l = V(L), t = V(T);
                const v4 il = one / l, in = one / (R - l), w = one / (s * il + t * in);
                const v4 wx = w * x, wy = w * y, wz = w * z;
                v4 rhs;
                V(WW) = w;
                V(IS) = il;
                V(IN) = in;
                hbb += wx * x;
                hbp += wx * y;
                hpp += wy * y;
                hbc += wx * z;
                hpc += wy * z;
                hcc += wz * z;
                rhs = l + w * (V(rp) + t - s);
                qb += rhs * x;
                qp += rhs * y;
                qc += rhs * z;
            }
            SH.H6[i][0] = hsum(hbb);
            SH.H6[i][1] = hsum(hbp);
            SH.H6[i][2] = hsum(hpp);
            SH.H6[i][3] = hsum(hbc);
            SH.H6[i][4] = hsum(hpc);
            SH.H6[i][5] = hsum(hcc);
            SH.q3[i][0] = hsum(qb) + SH.wb[i];
            SH.q3[i][1] = hsum(qp);
            SH.q3[i][2] = hsum(qc) + (i < NS ? RG * SH.c[i] : 0);
        }
        SH.Pa[NS] = SH.H6[NS][0] + 1e-12;
        SH.Pb[NS] = SH.H6[NS][1];
        SH.Pc[NS] = SH.H6[NS][2] + 1e-12;
        SH.pa[NS] = SH.q3[NS][0];
        SH.pb[NS] = SH.q3[NS][1];
        for (i = NS - 1; i >= 0; i--) {
            const double Di = SH.D[i], t1 = Di * Di / 2;
            const double A = SH.Pa[i + 1], B = SH.Pb[i + 1], C = SH.Pc[i + 1];
            const double m11 = SH.H6[i][0] + A, m12 = SH.H6[i][1] + A * Di + B, m22 = SH.H6[i][2] + A * Di * Di + 2 * B * Di + C;
            const double m1c = SH.H6[i][3] + A * t1 + B * Di, m2c = SH.H6[i][4] + Di * (A * t1 + B * Di) + B * t1 + C * Di, mcc = SH.H6[i][5] + RG + A * t1 * t1 + 2 * B * t1 * Di + C * Di * Di;
            const double inv = 1.0 / mcc;
            SH.imcc[i] = inv;
            SH.M1c[i] = m1c;
            SH.M2c[i] = m2c;
            SH.K1[i] = -m1c * inv;
            SH.K2[i] = -m2c * inv;
            SH.Pa[i] = m11 + m1c * SH.K1[i];
            SH.Pb[i] = m12 + m1c * SH.K2[i];
            SH.Pc[i] = m22 + m2c * SH.K2[i];
        }
        for (pc = 0; pc < 2; pc++) {
            const double rcl = pc ? su * lu + dsl * dll - sgm * mu : su * lu;
            const double rch = pc ? sv * lv + dsh * dlh - sgm * mu : sv * lv;
            double defb0, defp0, ab, ap, x, y, am, dm;
            v4 alv = zero, adv_ = zero, m0 = zero, m1 = zero, m2 = zero, m3 = zero;

            if (pc) {
                const v4 sm = set4(sgm * mu);
                for (i = 0; i <= NS; i++) {
                    v4 qb = zero, qp = zero, qc = zero;
                    for (r = SH.rs[i]; r < SH.rs[i + 1]; r += 4) {
                        const v4 s = V(S), l = V(L), t = V(T), ds = V(dS), dl = V(dL), dt = V(dT);
                        const v4 rcv = s * l + ds * dl - sm, rtv = t * (R - l) - dt * dl - sm;
                        v4 rhs;
                        V(rc) = rcv;
                        V(rt) = rtv;
                        rhs = l + V(WW) * (V(rp) + rtv * V(IN) - rcv * V(IS));
                        qb += rhs * V(gB);
                        qp += rhs * V(gP);
                        qc += rhs * V(gC);
                    }
                    SH.q3[i][0] = hsum(qb) + SH.wb[i];
                    SH.q3[i][1] = hsum(qp);
                    SH.q3[i][2] = hsum(qc) + (i < NS ? RG * SH.c[i] : 0);
                }
                SH.pa[NS] = SH.q3[NS][0];
                SH.pb[NS] = SH.q3[NS][1];
            }
            for (i = NS - 1; i >= 0; i--) {
                const double Di = SH.D[i], t1 = Di * Di / 2;
                const double vb = SH.pa[i + 1] + SH.Pa[i + 1] * SH.defb[i] + SH.Pb[i + 1] * SH.defp[i], vp = SH.pb[i + 1] + SH.Pb[i + 1] * SH.defb[i] + SH.Pc[i + 1] * SH.defp[i];
                const double n1 = SH.q3[i][0] + vb, n2 = SH.q3[i][1] + vb * Di + vp, ncc = SH.q3[i][2] + vb * t1 + vp * Di;
                SH.kk[i] = -ncc * SH.imcc[i];
                SH.pa[i] = n1 + SH.M1c[i] * SH.kk[i];
                SH.pb[i] = n2 + SH.M2c[i] * SH.kk[i];
            }
            defb0 = SH.b0bar + e1u * (uu - ur_) - SH.b[0];
            defp0 = SH.p0bar + e2u * (uu - ur_) - SH.p[0];
            ab = SH.pa[0] + SH.Pa[0] * defb0 + SH.Pb[0] * defp0;
            ap = SH.pb[0] + SH.Pb[0] * defb0 + SH.Pc[0] * defp0;
            x = SH.wu + lu / su + lv / sv + SH.Pa[0] * e1u * e1u + 2 * SH.Pb[0] * e1u * e2u + SH.Pc[0] * e2u * e2u;
            y = SH.wu * (uu - aim_) + ab * e1u + ap * e2u - (lu + (lu * rl - rcl) / su) + (lv + (lv * rh - rch) / sv);
            du = -y / x;
            SH.dbb[0] = e1u * du + defb0;
            SH.dpp[0] = e2u * du + defp0;
            for (i = 0; i < NS; i++) {
                const double Di = SH.D[i];
                SH.dcc[i] = SH.K1[i] * SH.dbb[i] + SH.K2[i] * SH.dpp[i] + SH.kk[i];
                SH.dbb[i + 1] = SH.dbb[i] + SH.dpp[i] * Di + SH.dcc[i] * Di * Di / 2 + SH.defb[i];
                SH.dpp[i + 1] = SH.dpp[i] + SH.dcc[i] * Di + SH.defp[i];
            }
            for (i = 0; i <= NS; i++) {
                const v4 bi = set4(SH.dbb[i]), pi = set4(SH.dpp[i]), ci = set4(i < NS ? SH.dcc[i] : 0);
                for (r = SH.rs[i]; r < SH.rs[i + 1]; r += 4) {
                    const v4 gz = V(gB) * bi + V(gP) * pi + V(gC) * ci;
                    const v4 s = V(S), l = V(L), t = V(T), il = V(IS), in = V(IN);
                    v4 rcv = s * l, rtv = t * (R - l);
                    if (pc) {
                        rcv = V(rc);
                        rtv = V(rt);
                    }
                    const v4 dl = V(WW) * (gz + V(rp) + rtv * in - rcv * il);
                    const v4 ds = -(rcv + s * dl) * il, dt = (t * dl - rtv) * in;
                    V(dS) = ds;
                    V(dL) = dl;
                    V(dT) = dt;
                    if (!pc) {
                        V(IT) = one / t;
                        V(ISS) = one / s;
                        m1 += ds * l + dt * (R - l);
                        m2 += (s - t) * dl;
                        m3 += (ds - dt) * dl;
                    }
                    alv = vmax4(alv, vmax4(-ds * V(ISS), -dt * V(IT)));
                    adv_ = vmax4(adv_, vmax4(-dl * il, dl * in));
                }
            }
            (void)m0;
            am = fmax(fmax(alv[0], alv[1]), fmax(alv[2], alv[3]));
            dm = fmax(fmax(adv_[0], adv_[1]), fmax(adv_[2], adv_[3]));
            al = am > 0.995 ? 1.0 / am : 1.0 / 0.995;
            ad = dm > 0.995 ? 1.0 / dm : 1.0 / 0.995;
            dsl = -rl + du;
            dll = -(rcl + lu * dsl) / su;
            dsh = -rh - du;
            dlh = -(rch + lv * dsh) / sv;
            if (dsl < 0)
                al = fmin(al, -su / dsl);
            if (dll < 0)
                ad = fmin(ad, -lu / dll);
            if (dsh < 0)
                al = fmin(al, -sv / dsh);
            if (dlh < 0)
                ad = fmin(ad, -lv / dlh);
            al = fmin(1.0, 0.995 * al);
            ad = fmin(1.0, 0.995 * ad);
            if (!pc) {
                double mua = (su + al * dsl) * (lu + ad * dll) + (sv + al * dsh) * (lv + ad * dlh), q;
                mua = (mua + hsum(mus) + al * hsum(m1) + ad * hsum(m2) + al * ad * hsum(m3)) / nc;
                q = fmax(0.0, mua / mu);
                sgm = fmin(1.0, q * q * q);
            }
        }
        uu += al * du;
        SH.b[0] += al * SH.dbb[0];
        SH.p[0] += al * SH.dpp[0];
        for (i = 0; i < NS; i++) {
            SH.c[i] += al * SH.dcc[i];
            SH.b[i + 1] += al * SH.dbb[i + 1];
            SH.p[i + 1] += al * SH.dpp[i + 1];
        }
        {
            const v4 av = set4(al), dv = set4(ad), tiny = set4(1e-12), top = set4(rho * (1 - 1e-12));
            mus = zero;
            mp = zero;
            for (i = 0; i <= NS; i++) {
                const v4 bi = set4(SH.b[i]), pi = set4(SH.p[i]), ci = set4(i < NS ? SH.c[i] : 0);
                for (r = SH.rs[i]; r < SH.rs[i + 1]; r += 4) {
                    const v4 s = vmax4(V(S) + av * V(dS), tiny), t = vmax4(V(T) + av * V(dT), tiny);
                    const v4 l = vmin4(vmax4(V(L) + dv * V(dL), tiny), top);
                    v4 res;
                    V(S) = s;
                    V(T) = t;
                    V(L) = l;
                    res = V(gB) * bi + V(gP) * pi + V(gC) * ci - t + s - V(hh);
                    V(rp) = res;
                    mp = vmax4(mp, vmax4(res, -res));
                    mus += s * l + t * (R - l);
                }
            }
        }
        su = fmax(su + al * dsl, 1e-13);
        lu += ad * dll;
        sv = fmax(sv + al * dsh, 1e-13);
        lv += ad * dlh;
    }
    SH.nit = its < SH.itlim ? its + 1 : its;
    SH.u = uu * 1e4;
    if (conv || (maxp < 1e-4 && mu < 100 * mutol))
        return 1;
    return isfinite(mu) && isfinite(uu) && mu < 1e3 ? -1 : 0;  /* -1: not ended; no answer for a plan, but a guide for the words of a stop, which are judged one by one */
}

/* ---- the rows of one stage ---- */
#define RELAX (0.6 * (1 - MG))    /* how far the stored stop may relax a row it uses (not one with FULL) */
#define RX(M) ((M) > MG ? 0.0 : RELAX)

/* at a straight place (second and third derivative 0 on every axis) the axis with the largest first derivative over its limit; -1 = the path turns here, or nothing moves */
HOT static inline int tightest(const tp3g_der *d, const double *lim)
{
    double best = 0;
    int q, only = -1;

    for (q = 0; q < NAX; q++) {
        if (fabs(d->r2[q]) > 1e-9 || fabs(d->r3[q]) > 1e-9)
            return -1;
        if (fabs(d->r1[q]) > best * lim[q] && fabs(d->r1[q]) >= 1e-9) {
            best = fabs(d->r1[q]) / lim[q];
            only = q;
        }
    }
    return only;
}

/* M: the part of the limits these rows may use */
HOT static inline void jerk_rows(tp3g_axis *a, const tp3g_der *d, double t, double bo, double ro, double M)
{
    const double sq = sqrt(bo), t2 = t * t * 0.5;
    const int only = tightest(d, a->lim.jerk);                 /* a straight place: the other axes give the same row with a smaller third word */
    int q, any = 0;

    for (q = 0; q < NAX; q++) {
        const double r1 = d->r1[q], r2 = d->r2[q], r3 = d->r3[q];
        double k, x3, y, z, b3;
        int sg;
        if (fabs(r1) + fabs(r2) + fabs(r3) < 1e-9 || (only >= 0 && q != only))
            continue;
        any = 1;
        k = sq / (M * a->lim.jerk[q]);
        x3 = r3 * k / 1.5;
        y = r2 * k;
        z = ro * r1 * k / 3;
        b3 = 1 / (3 * bo);
        for (sg = 0; sg < 2; sg++) {
            const double x = (sg ? -x3 : x3) + b3, yy = sg ? -y : y, zz = sg ? -z : z;
            row(x, x * t + yy, x * t2 + yy * t + zz, 1.0, RX(M));
        }
    }
    if (!any) {
        const double x = 1 / (3 * bo);
        row(x, x * t, x * t2, 1.0, RX(M));
    }
}

HOT static inline void acc_rows(tp3g_axis *a, const tp3g_der *d, double t, double M)
{
    const double t2 = t * t * 0.5;
    const int only = tightest(d, a->lim.acc);                  /* a straight place: the rows of the axes differ by a factor, only the tightest counts */
    int q;

    for (q = 0; q < NAX; q++) {
        const double r1 = d->r1[q], r2 = d->r2[q];
        double k, x, y;
        if (fabs(r1) + fabs(r2) < 1e-9 || (only >= 0 && q != only))
            continue;
        k = 1 / (M * a->lim.acc[q]);
        x = r2 * k;
        y = 0.5 * r1 * k;
        row(x, x * t + y, x * t2 + y * t, 1.0, RX(M));
        row(-x, -(x * t + y), -(x * t2 + y * t), 1.0, RX(M));
    }
}

/* the problem from the state after the step (xr, vr, ar): NS stages from node k0 of the set, reference profile bo[0 .. NS], end cap term. quarters: the plan leaves the quarter points out, and it has all of the limits on straight ways */
HOT static void build_rows(tp3g_axis *a, nodes_t *set, int relax, const want_t *w, long k0, int NS, const double *bo, double term, int quarters)
{
    node_t *p0 = &SH.p0;
    int i, m, r;

    SH.nr = 0;
    SH.NS = NS;
    SH.rs[0] = 0;
    inner_points(a, w->xr, nd(set, k0)->X, p0, quarters);
    for (i = 0; i < NS; i++) {
        const long k = k0 + i;
        const node_t *n = nd(set, k), *prev = i ? nd(set, k - 1) : NULL;
        const double Xa = i ? prev->X : w->xr, Di = n->X - Xa;
        const double Bb = bo[i], Bn = bo[i + 1];
        const double bq1 = Bb + 0.25 * (Bn - Bb), bq3 = Bb + 0.75 * (Bn - Bb);
        const node_t *pt = i ? n : p0;
        const seg_t *g0 = i ? NULL : seg_i(a, seg_at(a, w->xr + 1e-12));
        const double Ms = !quarters && (i ? prev->straight : g0->straight) ? FULL : MG, Me = !quarters && n->straight ? FULL : MG;      /* at the start and at the end of the stage */
        tp3g_der d0;

        SH.D[i] = Di;
        if (!i)
            der_at(g0, w->xr, &d0);
        jerk_rows(a, i ? &prev->R : &d0, 0, Bb, sqrt(bq1 / Bb), Ms);
        jerk_rows(a, &n->L, Di, Bn, sqrt(bq3 / Bn), Me);
        acc_rows(a, &n->L, Di, Me);
        for (m = 0; m < pt->np; m++) {
            const double f = pt->f[m], wv = fmax(0.01, Bb + (Bn - Bb) * f);
            if (pt->quarter[m] && !quarters)
                continue;
            jerk_rows(a, &pt->d[m], f * Di, wv, sqrt((pt->half[m] ? bq3 : bq1) / wv), MG);       /* a straight stage has none */
        }
        if (quarters && SH.xadd > Xa && SH.xadd < n->X) {      /* the place where a track was refused: the rows at the nodes and between them may not have seen it */
            const double f = (SH.xadd - Xa) / Di, wv = fmax(0.01, Bb + (Bn - Bb) * f);
            tp3g_der dx;
            der_at(seg_i(a, seg_at(a, SH.xadd)), SH.xadd, &dx);
            jerk_rows(a, &dx, f * Di, wv, sqrt((f > 0.5 ? bq3 : bq1) / wv), MG - 0.03);
            acc_rows(a, &dx, f * Di, MG);
        }
        if (i) {
            const double vc = prev->straight || prev->fed ? 1 - 1e-8 : 0.997;     /* the feed is reached to 1e-8; between two places of a curve an axis may be faster than at both */
            row(1 / prev->CB, 0, 0, fmax(vc, fmin(0.99999, Bb / prev->CB)), vc > 0.997 ? 0 : RELAX);
            row(-1 / prev->lo, 0, 0, -1, RELAX);
        }
        if (!quarters && fmin(Bb, Bn) < a->A * Di) {
            /* the speed squared is a parabola in the stage, and with the acceleration A at both ends it sags by A D / 2 at most: at a slow corner it could go below zero between two places, which no motion can do. Where the
             * stored stop, seen through the same parabola, dips as well (hard braking in front of a long stage), the row asks for no more than it has: 1e9 = no bound for that */
            const double lm = fmin(i ? prev->lo : Bb, n->lo);
            row(-1 / lm, -0.5 * Di / lm, -0.125 * Di * Di / lm, -1, 1e9);
        }
        {   /* a row that the stored stop itself uses between M and 1 may keep that value */
            const double sb = i && relax ? SH.BR[(k - 1) % NNOD] : w->vr * w->vr, sp = i && relax ? SH.PQ[(k - 1) % NNOD] : 2 * w->ar, sc = relax ? SH.CR[k % NNOD] : 0;
            for (r = SH.rs[i]; relax && r < SH.nr; r++) {
                const double gz = SH.gB[r] * sb + SH.gP[r] * sp + SH.gC[r] * sc;
                if (gz > SH.hh[r] - 1e-3)
                    SH.hh[r] = fmin(gz + 1e-3, SH.hh[r] + SH.rx[r]);
            }
        }
        end_stage(i);
    }
    row(-1 / nd(set, k0 + NS - 1)->lo, 0, 0, -1, 0);
    row(1 / term, 0, 0, 1, 0);
    if (relax) {
        /* the last stop begins there: the braking p / 2 is let go down to rest only where (p / 2)^2 <= 2 J v. Between the lowest and the highest speed of the end a chord of that curve, on its safe side; a tenth of the jerk is
         * left for the whole steps. Without this the solver ended at 4 mm/s with 364 mm/s2: no standstill from there */
        const node_t *n = nd(set, k0 + NS - 1);
        const double jl = 0.9 * jp_at(a, n->X), b1 = n->lo, b2 = fmax(term, 2 * b1);
        const double P1 = 2 * sqrt(2 * jl * sqrt(b1)), P2 = 2 * sqrt(2 * jl * sqrt(b2)), sl = (P2 - P1) / (b2 - b1), h = P1 - sl * b1;
        row(-sl / h, -1 / h, 0, 1, 0);
    }
    end_stage(NS);
}

/* the stored stop as a profile at the nodes of a set (b, b', b''); k0 = the first one, numbered as in that set */
HOT static void prof(nodes_t *set, const st3 *x0, const tp3g_pc *st, int ns, long k0, double upto)
{
    st3 x = *x0;
    double p0 = 2 * x.a, xprev = x.s;
    long kk;
    int i = 0;

    for (kk = k0; kk < set->hi; kk++) {                        /* at most NNOD */
        const double X = nd(set, kk)->X;
        const long k = kk % NNOD;
        double lo = 0, hi, t, e;
        st3 m;
        int it;

        while (i < ns) {                                      /* at most the pieces of the stored stop */
            const st3 en = adv(x, st[i].j, st[i].h);
            if (en.s >= X)
                break;
            x = en;
            i++;
        }
        if (i >= ns) {
            SH.BR[k] = nd(set, kk)->lo;
            SH.PQ[k] = 0;
            SH.CR[k] = 0;
            if (X > upto)
                break;
            continue;
        }
        hi = st[i].h;
        t = x.v > 1e-9 ? fmin(hi, (X - x.s) / x.v) : 0.5 * hi;
        for (it = 0; it < 30; it++) {
            const st3 mm = adv(x, st[i].j, t);
            const double f = mm.s - X;
            double tn;
            if (f < 0)
                lo = t;
            else
                hi = t;
            if (fabs(f) < 1e-10)
                break;
            tn = mm.v > 1e-9 ? t - f / mm.v : 0.5 * (lo + hi);
            t = tn > lo && tn < hi ? tn : 0.5 * (lo + hi);
        }
        m = adv(x, st[i].j, t);
        e = 2 * m.a;
        SH.BR[k] = fmax(nd(set, kk)->lo, m.v * m.v);
        SH.PQ[k] = e;
        SH.CR[k] = (e - p0) / fmax(1e-9, X - xprev);
        p0 = e;
        xprev = X;
        if (X > upto)
            break;
    }
}

/* ---- the pair: step jerk uu from x, then the stop ---- */
/* may a step from s0 to s1 be written? */
static int step_fits(const tp3g_axis *a, double s0, double s1)
{
    long k0, k1;

    row_at(a, s0, &k0);
    row_at(a, s1, &k1);
    return k1 - k0 + 1 <= a->words;
}

/* a candidate last stop from y: the quick check, then the four rules on it behind what is in the stop already; taken: it is appended */
HOT static int take(tp3g_axis *a, const st3 *y, const rule_t *r, const tp3g_pc *cl, int n, double E, double *from)
{
    st3 z = *y, rz = *y;
    rule_t rr = *r;
    double place = y->s;
    int i;

    if (!n || SH.ns + n > SCAP)
        return 0;
    for (i = 0; i < n; i++) {
        if (!check_piece(a, &z, cl[i].j, cl[i].h, &place)) {
            a->cnt.refusals++;
            if (from)
                *from = place;
            return 0;
        }
        z = adv(z, cl[i].j, cl[i].h);
    }
    if (!(fabs(z.v) <= 1e-6 && fabs(z.a) <= 1e-4 && z.s <= E + 1e-9)) {
        if (from)
            *from = y->s;
        return 0;
    }
    if (rules_run(&rr, &rz, cl, n))
        return 0;
    if (floor_broken(a, cl, n, z.s)) {
        a->cnt.low++;
        return 0;
    }
    memcpy(&SH.st[SH.ns], cl, (size_t)n * sizeof *cl);
    SH.ns += n;
    return 1;
}

/* one more piece of the stop being built: checked, the rules, appended (equal jerks are one piece) */
HOT static int extend(tp3g_axis *a, st3 *y, rule_t *r, double j, int n, double *place)
{
    const double h = n * TICK;
    tp3g_pc p;
    st3 z = *y;
    rule_t rn = *r;                                           /* a refused piece leaves the rules as they were */

    if (!check_piece(a, y, j, h, place)) {
        a->cnt.refusals++;
        return 0;
    }
    piece_set(&p, j, n);
    if (!(adv(*y, j, h).v > 0) || rules_run(&rn, &z, &p, 1))
        return -1;                                            /* the rest of this stop would be refused too */
    if (SH.ns && SH.st[SH.ns - 1].j == j) {
        SH.st[SH.ns - 1].h += h;
    } else {
        if (SH.ns >= SCAP - 5)
            return -1;
        SH.st[SH.ns++] = p;
    }
    *r = rn;
    *y = z;
    return 1;
}

/* limits of the jerk of one step from x at its time t, near the jerk ur, with the part M of the machine's (on a straight way FULL). own: ur is the stored stop's own jerk, and what it takes may stay */
HOT static void range_at(tp3g_axis *a, const st3 *x, double ur, double t, long id, double M, int own, double *ulo, double *uhi)
{
    const st3 y = adv(*x, ur, t);
    tp3g_der d;
    int q;

    if (seg_i(a, id)->straight)
        M = FULL;
    der_at(seg_i(a, id), y.s, &d);
    for (q = 0; q < NAX; q++) {
        const double r1 = d.r1[q], r2 = d.r2[q], r3 = d.r3[q], J = a->lim.jerk[q];
        const double c1 = r1 + 3 * t * (y.v * r2 + 0.5 * t * (y.a * r2 + y.v * y.v * r3));     /* what one more unit of ur changes, by way of acceleration and speed too */
        double wv, lim, now, y1, z1;
        if (fabs(c1) <= 1e-6)
            continue;
        wv = 3 * y.v * y.a * r2 + y.v * y.v * y.v * r3;
        lim = M * J;
        now = fabs(wv + ur * r1);                              /* wv holds what ur has added to the acceleration by then */
        if (own && now > lim)
            lim = fmin(0.9999 * J, now);
        y1 = ur + (lim - wv - ur * r1) / c1;
        z1 = ur + (-lim - wv - ur * r1) / c1;
        *ulo = fmax(*ulo, fmin(y1, z1));
        *uhi = fmin(*uhi, fmax(y1, z1));
    }
}

/* the jerk with which the acceleration can be taken back at x: that of the simple stop, but no more than every axis has left there: on an arc at speed a part of it is in use. 0 = none */
static double back_jerk(tp3g_axis *a, const st3 *x, double jp)
{
    double lo = -1e30, hi = 1e30;

    range_at(a, x, 0.0, 0.0, seg_at(a, x->s + 1e-12), MG, 0, &lo, &hi);
    return -lo < 0.05 * jp ? 0.0 : fmin(jp, -lo);
}

/* the same over the whole step: at its start, on both sides of every joint it crosses, at its end. Gives the stretch in which it ends */
HOT static long range_step(tp3g_axis *a, const st3 *x, double ur, double M, int own, double *ulo, double *uhi)
{
    const double s1 = adv(*x, ur, TICK).s;
    long id = seg_at(a, x->s + 1e-12), last;
    int guard;

    range_at(a, x, ur, 0, id, M, own, ulo, uhi);
    for (guard = 0; guard < 16 && id + 1 < a->shi && seg_i(a, id)->s1 < s1; guard++, id++) {     /* a step crosses few joints */
        const double t = fmin(TICK, x->v > 1e-9 ? (seg_i(a, id)->s1 - x->s) / x->v : TICK);
        range_at(a, x, ur, t, id, M, own, ulo, uhi);
        range_at(a, x, ur, t, id + 1, M, own, ulo, uhi);
    }
    last = seg_at(a, s1 - 1e-12);
    range_at(a, x, ur, TICK, last, M, own, ulo, uhi);
    return last;
}

/* one step of 1 ms of the stop being built, with the jerk nearest to j that every axis lets pass there. As extend */
HOT static int one_step(tp3g_axis *a, st3 *y, rule_t *r, double j)
{
    double M = MG + RELAX, place;
    int m = 0;

    while (m < 2) {                                           /* the second time about what the first one gave; without a common jerk of all axes once more, with all of the limits: at most 4 turns */
        double lo = -1e30, hi = 1e30;
        range_step(a, y, j, M, 0, &lo, &hi);
        range_at(a, y, j, 0.5 * TICK, seg_at(a, adv_s(y, j, 0.5 * TICK)), M, 0, &lo, &hi);
        if (lo <= hi) {
            j = fmax(lo, fmin(hi, j));
            m++;
        } else if (M < 0.999) {
            M = 0.9995;
            m = 0;
        } else {
            return 0;
        }
    }
    return extend(a, y, r, j, 1, &place);
}

/* one more piece of the exact profile: from *x at the time *t on the jerk j for h */
static void prof_add(st3 *x, double *t, double j, double h)
{
    SH.pr[SH.npr].t = *t;
    SH.pr[SH.npr].j = j;
    SH.pr[SH.npr++].x = *x;                                   /* at most three for each stage: NPROF */
    *x = adv(*x, j, h);
    *t += h;
}

/* Words of whole steps behind the exact profile SH.pr, which is known up to the time upto. The words written so far end in *y at the time *te, in the piece *q of the profile. Whole steps are written up to
 * the last one in front of upto: the acceleration follows the profile's and takes what is missing in the speed back over 8 ms. No piece of the profile is rounded by itself. The profile is the guide,
 * not the judge: where a word is refused, the words go on in steps of 1 ms with the jerk nearest to the wished one that the path allows there, and the next words take the difference back */
HOT static int follow(tp3g_axis *a, st3 *y, rule_t *r, double upto, double *te, int *q)
{
    for (;;) {                                                /* each turn writes at least one step; extend ends at the cap of the pieces */
        const int k = SH.ns < 16 ? 2 : SH.ns < 32 ? 4 : 8;    /* the pieces hold longer the longer the stop is */
        const double left = (upto - *te) / TICK + 1e-9;       /* steps up to there */
        int n = left < 32 ? (int)left : 32, m, e = 0;
        double jp, hold, place, T = 0;

        if (n < k)
            return 1;
        jp = jp_at(a, y->s);
        hold = fmax(jp * TICK, hold_at(a, y->s));
        while (*q + 1 < SH.npr && SH.pr[*q + 1].t <= *te)     /* at most NPROF in the whole stop */
            ++*q;
        for (m = 0; m < 3 && e != 1; m++) {                       /* refused: once more, shorter and with the profile's own jerk; then one step of 1 ms */
            double tau, a1, jc, jw;
            int i = *q;
            st3 ex;

            if (m)
                n = m == 1 ? k : 1;
            T = n * TICK;
            while (i + 1 < SH.npr && SH.pr[i + 1].t <= *te + T)
                i++;
            ex = adv(SH.pr[i].x, SH.pr[i].j, *te + T - SH.pr[i].t);
            tau = fmax(T, 8e-3);
            a1 = (ex.a + (ex.v - y->v - y->a * T / 2) / tau) / (1 + T / (2 * tau));
            if (ex.a <= -hold * (1 - 1e-9) && a1 > -hold)     /* the smallest braking is kept */
                a1 = -hold;
            jc = fmax(jp, fabs(SH.pr[i].j));                  /* the profile's own jerk may be above the simple stop's where an axis takes a part of it */
            jw = fmax(-jc, fmin(jc, m == 1 ? SH.pr[i].j : (a1 - y->a) / T));
            if (m < 2) {                                      /* what the axes have left, at the start and at the end of the piece (as one_step and brake_on) */
                double lo = -1e30, hi = 1e30;
                range_step(a, y, jw, MG + RELAX, 0, &lo, &hi);
                range_at(a, y, jw, T, seg_at(a, adv_s(y, jw, T) - 1e-12), MG + RELAX, 0, &lo, &hi);
                if (lo <= hi)
                    jw = fmax(lo, fmin(hi, jw));
            }
            e = m < 2 ? extend(a, y, r, jw, n, &place) : one_step(a, y, r, jw);
        }
        if (e != 1) {
            SH.xref = y->s;                                   /* for the solver's second turn */
            return 0;
        }
        *te += T;
    }
}

static double end_of(st3 x, const tp3g_pc *p, int n)
{
    int i;

    for (i = 0; i < n; i++)
        x = adv(x, p[i].j, p[i].h);
    return x.s;
}

/* the simple stop from y: on a straight way that holds all of it with the full jerk and acceleration of the direction, else with 0.97 of the smallest on the way. 1 = taken; from: see take */
HOT static int stop_simple(tp3g_axis *a, const st3 *y, const rule_t *r, double E, double *from)
{
    const seg_t *g = seg_i(a, seg_at(a, y->s));
    const double hold = hold_at(a, y->s);
    tp3g_pc cl[8];

    if (g->straight) {
        const int n = closing(y->v, y->a, FULL * g->js, FULL * g->as, r->tk, hold, cl);
        if (n && end_of(*y, cl, n) <= g->s1 && take(a, y, r, cl, n, E, NULL))
            return 1;
    }
    return take(a, y, r, cl, closing(y->v, y->a, jp_seg(a, g, y->s), 0.97 * g->Ap, r->tk, hold, cl), E, from);
}

/* the gentler last stop from y, with frac of the jerk */
HOT static int stop_gentle(tp3g_axis *a, const st3 *y, const rule_t *r, double frac, double E, double *from)
{
    const seg_t *g = seg_i(a, seg_at(a, y->s));
    const double hold = hold_at(a, y->s), amax = 0.97 * g->Ap;
    tp3g_pc cl[8];

    if (g->straight) {
        const int n = closing_g(y->v, y->a, FULL * g->js, frac, amax, r->tk, hold, cl);
        if (n && end_of(*y, cl, n) <= g->s1)
            return take(a, y, r, cl, n, E, from);
    }
    return take(a, y, r, cl, closing_g(y->v, y->a, jp_seg(a, g, y->s), frac, amax, r->tk, hold, cl), E, from);
}

/* the last stops from the words' end: the simple one, then below vg the gentle ones. from[0 .. 3]: where each of the four jerks was refused, no new try in front of it */
HOT static int closings(tp3g_axis *a, const st3 *y, const rule_t *r, double E, double *from)
{
    static const double frac[3] = { 0.5, 0.25, 0.125 };
    int k;

    if (y->s >= from[0] && stop_simple(a, y, r, E, &from[0]))
        return 1;
    if (y->v < a->vg)
        for (k = 0; k < 3; k++)
            if (y->s >= from[k + 1] && stop_gentle(a, y, r, frac[k], E, &from[k + 1]))
                return 1;
    return 0;
}

/* a bend at the speed v: R = n1 / n2 of the derivatives weighted by the axes' jerks (0 = straight), N = what one unit of jerk along the way takes of the tightest axis in any direction of the bend, Jp = MG / N the
 * jerk along the way that the bend leaves (0 = nothing moves), w = v^3 n3 / n1 the jerk that the change of the bend takes, NA = as N for one unit of acceleration */
typedef struct { double R, N, Jp, w, NA; } bend_t;

static bend_t bend_at(const tp3g_axis *a, const tp3g_der *d, double v)
{
    bend_t b = { 0, 0, 0, 0, 0 };
    double s1 = 0, s2 = 0, s3 = 0, n1, n2;
    int q;

    for (q = 0; q < NAX; q++) {                               /* an axis that does not move may have no jerk limit */
        if (d->r1[q] != 0) { const double u = d->r1[q] / a->lim.jerk[q]; s1 += u * u; }
        if (d->r2[q] != 0) { const double u = d->r2[q] / a->lim.jerk[q]; s2 += u * u; }
        if (d->r3[q] != 0) { const double u = d->r3[q] / a->lim.jerk[q]; s3 += u * u; }
    }
    n1 = sqrt(s1);
    n2 = sqrt(s2);
    if (n1 > 0 && n2 * v > 1e-12) {
        b.R = n1 / n2;
        b.w = v * v * v * sqrt(s3) / n1;
    }
    for (q = 0; q < NAX; q++) {
        const double p = d->r1[q], o = b.R * d->r2[q];
        if (p != 0 || o != 0) {
            const double m = sqrt(p * p + o * o);
            b.N = fmax(b.N, m / a->lim.jerk[q]);
            b.NA = fmax(b.NA, m / a->lim.acc[q]);
        }
    }
    b.Jp = b.N > 0 ? MG / b.N : 0;
    return b;
}

/* the braking that a bend can hold: the larger of the share 0.3 of every axis' jerk and what the jerk Jp leaves beside the change of the bend, at most amax and at most what v^2 / R leaves of the acceleration */
static double bend_hold(const tp3g_axis *a, const tp3g_der *d, const bend_t *b, double v, double amax)
{
    double h = amax;
    int q;

    for (q = 0; q < NAX; q++)
        if (fabs(d->r2[q]) * v > 1e-9)
            h = fmin(h, 0.3 * a->lim.jerk[q] / (3 * v * fabs(d->r2[q])));
    if (b->R > 0 && v > 0)
        h = fmax(h, b->R / (3 * v) * sqrt(fmax(0.0, b->Jp * b->Jp - b->w * b->w)));
    h = fmin(h, amax);
    if (b->R > 0) {                                           /* the last word: v^2 / R takes its part of the acceleration that a bend has, and a stop cannot brake with that */
        const double all = (MG + RELAX) / b->NA, side = v * v / b->R;
        h = fmin(h, sqrt(fmax(0.0, all * all - side * side)));
    }
    return h;
}

/* the most braking from which the jerk Jp can still let go before rest: a_go = sqrt(2 x 0.82 x Jp x v) */
static inline double let_go(double Jp, double v) { return sqrt(2 * 0.82 * Jp * fmax(0.0, v)); }

/* the last stop from y with the jerk Jp that the bend leaves */
HOT static int stop_bend(tp3g_axis *a, const st3 *y, const rule_t *r, double Jp, double E)
{
    const seg_t *g = seg_i(a, seg_at(a, y->s));
    tp3g_pc cl[8];

    return take(a, y, r, cl, closing(y->v, y->a, Jp, 0.97 * g->Ap, r->tk, hold_at(a, y->s), cl), E, NULL);
}

/* brake forward in time as hard as jerk, acceleration and curvature allow, then a simple stop: from *y0 on, behind what SH.st holds already. No solver */
HOT static int brake_on(tp3g_axis *a, const st3 *y0, const rule_t *r, double E)
{
    st3 y = *y0;
    rule_t ru = *r;
    int n;

    for (n = 0; n < 200; n++) {                               /* each turn adds a piece or ends; the stop has at most SCAP */
        const seg_t *g = seg_i(a, seg_at(a, y.s));
        const double amax = 0.97 * g->Ap;
        double hold, am = amax, go = HUGE_VAL, lo = -1e30, hi = 1e30, j = 0, target = 0, place, h0;
        const double jp = take_back(a, y.s, &hold);
        int pass, k, q, e, tried = 0;
        tp3g_der d0;
        bend_t b0;

        /* the bend at the start of the piece, once: for the last stop, for the length of the piece and for the first pass */
        der_at(seg_i(a, seg_at(a, y.s + 1e-12)), y.s, &d0);
        b0 = bend_at(a, &d0, y.v);
        /* the last stop: on the first turn the simple one, then with the jerk of the bend where the axes leave it (on a straight way always) */
        if (n == 0) {
            if (stop_simple(a, &y, &ru, E, NULL))
                return 1;
        } else if (b0.Jp > 0) {
            const double p = MG + b0.w * b0.N, o = b0.R > 0 ? 3 * y.v * fabs(y.a) * b0.N / b0.R : 0;
            if (!(b0.R > 0) || p * p + o * o <= 1) {
                tried = 1;
                if (stop_bend(a, &y, &ru, b0.Jp, E))
                    return 1;
            }
        }
        if (y.v <= 0.2 || y.s >= E || SH.ns >= SCAP - 6)
            break;
        h0 = bend_hold(a, &d0, &b0, y.v, amax);
        k = SH.ns < 16 ? 2 : SH.ns < 32 ? 4 : SH.ns < 48 ? 8 : 16;     /* the pieces hold longer the longer the stop is */
        if (b0.Jp > 0 && let_go(b0.Jp, y.v + y.a * 8 * TICK) < 0.999 * fmax(1.5 * hold, h0))
            k = 2;                                            /* short ones where the letting go counts within the next 8 ms */
        for (pass = 0; pass < 2; pass++) {
            const st3 at = pass ? adv(y, j, k * TICK) : y;
            tp3g_der d1;
            const tp3g_der *d = &d0;
            bend_t b = b0;
            double h = h0;
            if (pass) {                                       /* the end of the piece has a bend of its own */
                der_at(seg_i(a, seg_at(a, at.s + 1e-12)), at.s, &d1);
                d = &d1;
                b = bend_at(a, d, at.v);
                h = bend_hold(a, d, &b, at.v, amax);
            }
            for (q = 0; q < NAX; q++) {
                if (fabs(d->r1[q]) > 1e-6) {
                    const double wv = 3 * at.v * at.a * d->r2[q] + at.v * at.v * at.v * d->r3[q], lim = (g->straight ? FULL : MG) * a->lim.jerk[q];
                    const double p = (lim - wv) / d->r1[q], m = (-lim - wv) / d->r1[q];
                    lo = fmax(lo, fmin(p, m));
                    hi = fmin(hi, fmax(p, m));
                }
            }
            am = fmin(am, h);
            if (b.Jp > 0) {                                   /* not more braking than can be let go again from the speed at the end of the piece */
                double ve = at.v;
                int m;
                if (!pass)                                    /* that speed is not yet known: the one that the wished braking itself leaves */
                    for (m = 0, ve = y.v; m < 3; m++)
                        ve = y.v + 0.5 * (y.a - fmin(fmax(1.5 * hold, am), let_go(b.Jp, ve))) * (k * TICK);
                go = fmin(go, let_go(b.Jp, ve));
            }
            target = -fmin(fmax(1.5 * hold, am), go);         /* 1.5 x hold also where bend_hold() allows less: the check of the piece decides */
            if (y.a - target > 2 * jp * TICK) {               /* far above the wished braking: full jerk for whole steps */
                const double m = (y.a - target) / (jp * TICK);
                k = m < 16 ? (int)m : 16;
                j = -jp;
            } else {
                j = fmax(-jp, fmin(jp, (target - y.a) / (k * TICK)));
            }
            j = lo <= hi ? fmax(lo, fmin(hi, j)) : 0.5 * (lo + hi);
        }
        e = extend(a, &y, &ru, j, k, &place);
        if (!e) {                                             /* refused: one step of 1 ms */
            k = 1;
            e = one_step(a, &y, &ru, fmax(-jp, fmin(jp, (target - y.a) * (1 / TICK))));
        }
        if (e != 1) {
            if (!tried && b0.Jp > 0 && stop_bend(a, &y, &ru, b0.Jp, E))       /* once more from the state before the refused piece */
                return 1;
            break;
        }
    }
    return 0;
}

/* the stop along the solver's profile: c[i] on the stages from node k0. Where the profile ends or the words cannot go on, the rest is braked forward */
HOT static int stop_along(tp3g_axis *a, const st3 *x1, double E, long k0, int NS)
{
    st3 y = *x1, yx = *x1;                                    /* y: behind the words; yx: the exact profile */
    rule_t ru = { a->pre };
    double bi = y.v * y.v, pi_ = 2 * y.a, from[4] = { -1, -1, -1, -1 }, tx = 0.0, te = 0.0, place;
    int i, q = 0;

    SH.ns = SH.npr = 0;
    SH.xref = -1;
    for (i = 0; i <= NS; i++) {                               /* at most NSMAX + 1 */
        double Ft;
        const double jx = back_jerk(a, &yx, take_back(a, yx.s, &Ft));
        double Dd, D0, bn, pn, v1, a1, B, disc, h, PP, Qa;
        int brake, npc;

        if (closings(a, &y, &ru, E, from))
            return 1;
        if (tx - te > 5e-5) {                                 /* and from the words brought to the profile's own time, where the node is */
            const int m = (int)ceil((tx - te) / TICK - 1e-6);
            const double T = m * TICK, over = te + T - tx, tau = fmax(T, 8e-3), jq = jp_at(a, y.s), jlast = SH.pr[SH.npr - 1].j;
            const st3 ex = adv(yx, jlast, over);
            const double aw = (ex.a + (ex.v - y.v - y.a * T / 2) / tau) / (1 + T / (2 * tau));
            const int ns0 = SH.ns;
            const double h0 = ns0 ? SH.st[ns0 - 1].h : 0.0;
            st3 z = y;
            rule_t rz = ru;
            const double jc = fmax(jq, fabs(jlast));
            if (extend(a, &z, &rz, fmax(-jc, fmin(jc, (aw - y.a) / T)), m, &place) == 1 && closings(a, &z, &rz, E, from))
                return 1;
            SH.ns = ns0;
            if (ns0)
                SH.st[ns0 - 1].h = h0;
        }
        if (i == NS)
            break;
        if (jx > 0 && yx.a <= Ft && yx.a > -Ft + 1e-9) {                /* first the acceleration is taken back with the full jerk, down to the smallest braking */
            prof_add(&yx, &tx, -jx, (yx.a + Ft) / jx);
            if (!i) {                                         /* the solver has started where this piece ends (find_pair), so its stages count from there */
                bi = yx.v * yx.v;
                pi_ = 2 * yx.a;
            }
            if (!follow(a, &y, &ru, tx, &te, &q))
                break;
        }
        Dd = nd(&a->nds, k0 + i)->X - yx.s;
        D0 = i ? nd(&a->nds, k0 + i)->X - nd(&a->nds, k0 + i - 1)->X : nd(&a->nds, k0)->X - yx.s;
        bn = bi + pi_ * D0 + SH.c[i] * D0 * D0 / 2;
        pn = pi_ + SH.c[i] * D0;
        if (Dd <= 1e-9) {
            bi = bn;
            pi_ = pn;
            continue;
        }
        if (bn <= 0.04)
            break;
        v1 = sqrt(bn);
        a1 = pn / 2;
        brake = yx.a <= -Ft + 0.02 && bn > 4 * a->bl;         /* above this speed the profile keeps at least the smallest braking */
        if (brake)
            a1 = fmin(a1, -Ft);
        B = 0.5 * (yx.v + v1);
        disc = B * B - (a1 - yx.a) * Dd / 3;
        if (!(disc >= 0))
            break;
        h = 2 * Dd / (B + sqrt(disc));
        if (!(h > 0 && h < 10))
            break;
        PP = 4 * (v1 - yx.v - yx.a * h) / (h * h);
        Qa = (a1 - yx.a) / h;
        npc = 2;
        if (yx.a + (PP - Qa) * h / 2 > (brake ? -Ft + 1e-9 : fmax(1e-9, fmax(yx.a, a1) + 1e-9))) {    /* two pieces would brake less half way: one, which at the node has the acceleration, not quite the speed */
            const double qa = (2 * yx.a + a1) / 6, di = yx.v * yx.v + 4 * qa * Dd;
            npc = 1;
            if (!(di >= 0))
                break;
            h = 2 * Dd / (yx.v + sqrt(di));
            if (!(h > 0 && h < 10))
                break;
        }
        prof_add(&yx, &tx, npc == 2 ? PP - Qa : (a1 - yx.a) / h, npc == 2 ? h / 2 : h);
        if (!follow(a, &y, &ru, tx, &te, &q))
            break;
        if (npc == 2) {
            prof_add(&yx, &tx, 3 * Qa - PP, h / 2);
            if (!follow(a, &y, &ru, tx, &te, &q))
                break;
        }
        if (!(yx.v > 0))
            break;
        bi = bn;
        pi_ = pn;
    }
    return brake_on(a, &y, &ru, E);
}

enum { M_SIMPLE, M_BRAKE, M_ALONG, M_BRAKE_ONLY };       /* _ONLY: the simple stops behind this very step have just been refused */

/* a pair: the step and its check, a stop by the given way. 1 = SH.st holds the stop */
HOT static int try_pair(tp3g_axis *a, const st3 *x, double uu, double E, int how, long k0, int NS)
{
    const st3 x1 = adv(*x, uu, TICK);
    double place;
    int ok = 0;

    a->cnt.tries++;
    a->bu[a->pre] = uu;
    if (!check_piece(a, x, uu, TICK, &place)) {
        a->cnt.refusals++;
        return 0;
    }
    if (x1.v <= 0 || !step_fits(a, x->s, x1.s))
        return 0;
    SH.ns = 0;
    SH.x1 = x1;
    if (how == M_ALONG) {
        ok = stop_along(a, &x1, E, k0, NS);
    } else {                                                  /* the simple stop right behind the step, then (M_BRAKE) the forward braking stop */
        const rule_t ru = { a->pre };
        double from[4] = { -1, -1, -1, -1 };
        ok = how != M_BRAKE_ONLY && closings(a, &x1, &ru, E, from);
        if (!ok && how != M_SIMPLE)
            ok = brake_on(a, &x1, &ru, E);
    }
    return ok;
}

/* the largest acceleration ae at the end of a step that leaves room under the feed. It is taken back in whole steps: m of them with m j TICK >= ae, over which the speed rises by ae m TICK / 2, so
 * ae (m + 1) TICK / 2 <= room. m: the smallest one with m (m + 1) j TICK^2 >= 2 room. Over the feed: back to it in this step */
static double under_feed(double room, double j)
{
    if (!(room > 0))
        return 2 * room / TICK;
    const double m = ceil(sqrt(0.25 + 2 * room / (j * TICK * TICK)) - 0.5);
    return fmax(2 * room / (TICK * (m + 1)), (m - 1) * j * TICK);
}

/* the bounds of the step: jerk and acceleration of every axis, and the feed, or cap where that is lower */
HOT static void step_range(tp3g_axis *a, const st3 *x, double ur, double cap, double *ulo, double *uhi)
{
    const double s1 = adv(*x, ur, TICK).s;
    double jmax = 0, F, room, top, jr;
    long last;
    int q, low;

    for (q = 0; q < NAX; q++)
        if (a->axes >> q & 1u)
            jmax = fmax(jmax, a->lim.jerk[q]);
    *ulo = -3 * jmax;
    *uhi = 3 * jmax;
    last = range_step(a, x, ur, MG + RELAX, 1, ulo, uhi);
    low = seg_i(a, last)->vp > seg_i(a, last)->vf || cap < feed_at(a, x->s);
    /* the simple stop behind the step first raises the speed by a^2 / (2 J): keep that under the feed */
    F = FULL * fmin(cap, fmin(feed_at(a, x->s), feed_at(a, s1)));
    room = F - x->v - x->a * TICK / 2;
    jr = last == seg_at(a, x->s) && seg_i(a, last)->straight ? FULL * seg_i(a, last)->js : jp_seg(a, seg_i(a, last), s1);
    top = (under_feed(room, jr) - x->a) / TICK;
    if (room <= 0 && x->a > 0) {  /* the speed turns inside the step; the check leaves 1.5e-8 of the feed above F, a residue of rounding does not brake */
        const double r = F * (1 + 1e-8) - x->v;
        top = fmin(top, r > 0 ? -x->a * x->a / (2 * r) : -1e30);
    }
    if (low && room <= 0) {       /* the feed was lowered: brake to it at once and land on it with acceleration 0, not below it; the rule of nextSpeed in sp_scurve.c of LinuxCNC */
        const double Jl = seg_i(a, last)->Jp, jt = 0.8 * Jl * TICK;
        top = (fmax(0.5 * (jt - sqrt(jt * jt - 6.4 * Jl * room)), -0.97 * seg_i(a, last)->Ap) - x->a) / TICK;
    }
    *uhi = fmin(*uhi, fmax(top, *ulo));
    {   /* the acceleration of every axis at the end of the step; what the stored stop does itself stays allowed */
        const seg_t *g = seg_i(a, last);
        const st3 y = adv(*x, ur, TICK);
        const double M = g->straight ? FULL : MG + RELAX;
        tp3g_der d;

        top = 1e300;
        der_at(g, y.s, &d);
        for (q = 0; q < NAX; q++) {
            const double r1 = d.r1[q], c = r1 > 0 ? y.v * y.v * d.r2[q] : -y.v * y.v * d.r2[q];
            if (fabs(r1) > 1e-6)
                top = fmin(top, (M * a->lim.acc[q] - c) / fabs(r1));
        }
        *uhi = fmin(*uhi, fmax((top - x->a) / TICK, ur));
    }
}

#define NSEE 96                    /* stages one solve looks ahead; more of them only while the way to stop is not covered (many short pieces) */
/* the highest speed (squared) at the end of what a solve sees: nearly at rest, as the place allows it */
static double final_speed(const tp3g_axis *a, const node_t *n) { return fmin(1.6 * a->bl, fmax(1.6 * n->lo, 0.5 * fmin(n->est, fmin(n->CB, n->own)))); }

#define PLAN_MU 1e-2               /* a plan is good when each of its rows costs at most so many ms of time */
/* plan to drive through: one linearisation about the plan of the millisecond before, rest at the end of the known way */
HOT static int plan(tp3g_axis *a, const st3 *x, want_t *w, double E)
{
    nodes_t *set = &a->ndp;
    const long k0 = node_after(set, w->xr + 1e-7);
    const double vh = fmax(0.0, x->v) + fmax(0.0, x->a) * fmax(0.0, x->a) / (2 * a->J);      /* the speed once the acceleration is taken back */
    const double hzw = fmin(a->D, a->hz0 + twice_way(vh, a->A, a->J));
    const double far = fmin(x->s + hzw, E);
    double *bo = SH.bo, Xend;
    int NS = 0, i, ok;

    if (k0 >= set->hi)
        return 0;
    while (k0 + NS < set->hi && nd(set, k0 + NS)->X <= far + 1e-9 && NS < NSMAX - 1 && (NS < NSEE || nd(set, k0 + NS - 1)->X - w->xr < 0.6 * (hzw - a->hz0)))
        NS++;
    if (NS < 1)
        NS = 1;
    bo[0] = w->vr * w->vr;
    Xend = nd(set, k0 + NS - 1)->X;
    for (i = 0; i < NS; i++) {
        const double d = Xend - nd(set, k0 + i)->X, r = 1e-9 + d * d * 0.8 * a->J;
        bo[i + 1] = fmax(nd(set, k0 + i)->lo, fmin(a->BG[(k0 + i) % NNOD], cbrt(r * r)));
    }
    build_rows(a, set, 1, w, k0, NS, bo, final_speed(a, nd(set, k0 + NS - 1)), 0);
    for (i = 0; i <= NS; i++) {
        const double bw = fmax(0.25, bo[i]);
        SH.wb[i] = i ? -1e3 * SH.D[i - 1] / (2 * bw * sqrt(bw)) : 0;
    }
    for (i = 0; i < NS; i++) {
        SH.c[i] = a->CG[(k0 + i) % NNOD];
        SH.b[i + 1] = bo[i + 1];
        SH.p[i + 1] = a->PG[(k0 + i) % NNOD];
    }
    SH.b0bar = w->vr * w->vr;
    SH.p0bar = 2 * w->ar;
    SH.ur = w->ur;
    SH.e1 = 2 * w->vr * 5e-7;
    SH.e2 = 2e-3;
    {   /* where the speed is as high as it can be, it is all the same to the plan what the next ms does, its first stage makes up for it: the wish goes on with the jerk that the last plan has here (j = v c / 2), not with
         * the one of the stored stop, which brakes at once. As firm as twenty times the pull of the bounds of the step at the end of a solve: 0.1 ms for half of their range */
        const double h = 0.5e-4 * (w->uhi - w->ulo);
        SH.u = SH.aim = fmax(w->ulo, fmin(w->uhi, 0.5 * w->vr * a->CG[k0 % NNOD]));
        SH.wu = 20 * PLAN_MU / (h * h);
    }
    SH.ulo = w->ulo;
    SH.uhi = w->uhi;
    SH.rho = 1e3;
    SH.itlim = 40;
    a->cnt.solves++;
    ok = solve(PLAN_MU) > 0;
    a->pend = ok ? k0 + NS - 1 : 0;
    a->cost_plan = (long)U_STAGE * NS * SH.nit;
    a->store -= a->cost_plan;
    if (!ok) {
        for (i = 0; i < NS; i++) {
            const long k = (k0 + i) % NNOD;
            a->BG[k] = guess(a, nd(set, k0 + i));
            a->CG[k] = 0;
            a->PG[k] = 0;
        }
        return 0;
    }
    w->aim = SH.u;
    for (i = 0; i < NS; i++) {
        const long k = (k0 + i) % NNOD;
        a->BG[k] = fmax(nd(set, k0 + i)->lo, SH.b[i + 1]);
        a->PG[k] = SH.p[i + 1];
        a->CG[k] = SH.c[i];
    }
    {   /* the end of this plan is on the way of the next ones */
        const node_t *n = nd(set, k0 + NS - 1);
        a->BG[(k0 + NS - 1) % NNOD] = fmax(a->BG[(k0 + NS - 1) % NNOD], fmin(100.0, fmin(n->est, fmin(n->CB, n->own))));
    }
    return 1;
}

/* stop along the way: the step jerk free with the wish, the reference profile = the stored stop moved on */
HOT static int stop_nodes(tp3g_axis *a, const st3 *x, const want_t *w, double E)
{
    const double s = w->vr / a->J;
    double way = 1.5 * (1.7 * w->vr * sqrt(s) + 0.8), far;
    int NS = 1;

    if (x->a > 0)
        way += 3 * x->a * x->a / a->J * sqrt(s);
    far = fmin(w->xr + way, E);
    while (w->k0 + NS < a->nds.hi && nd(&a->nds, w->k0 + NS - 1)->X < far && nd(&a->nds, w->k0 + NS)->X <= E + 1e-9 && NS < NSMAX - 1 && (NS < NSEE || nd(&a->nds, w->k0 + NS - 1)->X - w->xr < way / 1.5))
        NS++;
    return NS;
}

HOT static int stop_solve(tp3g_axis *a, const st3 *x, const want_t *w, int NS)
{
    const long k0 = w->k0;
    nodes_t *set = &a->nds;
    double *bo = SH.bo;
    int i;

    bo[0] = w->vr * w->vr;
    for (i = 0; i < NS; i++) {
        const long k = k0 + i, kk = k % NNOD, kkm = (k - 1) % NNOD;
        const double d = nd(set, k)->X - (k > set->lo ? nd(set, k - 1)->X : 0);
        const double m = fmin(1.0, 3 * x->v * TICK / fmax(1e-9, d));
        const int first = !(i || k > set->lo);
        const double prev = first ? SH.BR[kk] : fmax(SH.BR[kkm], SH.BR[kk]);
        double r = SH.BR[kk] + (first ? 0 : (prev - SH.BR[kk]) * m);
        long kp = node_after(&a->ndp, nd(set, k)->X - 1e-9);
        if (kp >= a->ndp.hi)
            kp = a->ndp.hi - 1;
        r = fmax(r, fmin(w->vr * w->vr, fmin(a->BG[kp % NNOD], nd(set, k)->CB)));
        bo[i + 1] = fmax(nd(set, k)->lo, r);
    }
    build_rows(a, set, 1, w, k0, NS, bo, final_speed(a, nd(set, k0 + NS - 1)), 1);
    for (i = 0; i <= NS; i++)
        SH.wb[i] = i ? 2e-6 : 0;
    for (i = 0; i < NS; i++) {
        SH.c[i] = SH.CR[(k0 + i) % NNOD];
        SH.b[i + 1] = bo[i + 1];
        SH.p[i + 1] = SH.PQ[(k0 + i) % NNOD];
    }
    SH.b0bar = w->vr * w->vr;
    SH.p0bar = 2 * w->ar;
    SH.ur = w->ur;
    SH.e1 = 2 * w->vr * 5e-7;
    SH.e2 = 2e-3;
    if (w->led) {
        SH.e1 = 2 * w->vr * (5e-7 + fmax(0.0, w->ta) * TICK / w->jp);
        SH.e2 = 0;
    }
    SH.u = w->held ? w->aim : w->ur;
    SH.aim = w->aim;
    SH.wu = 1;
    SH.ulo = w->ulo;
    SH.uhi = w->uhi;
    SH.rho = 1e3;
    SH.itlim = 12;
    a->cnt.solves++;
    i = solve(1e-3);
    a->cost_stop = (long)U_STAGE * NS * SH.nit;
    a->store -= a->cost_stop;
    return i;
}

/* the wish of a ms without a plan: the acceleration that the last plan wants where this step ends */
HOT static double last_wish(tp3g_axis *a, const st3 *x, const want_t *w)
{
    const long k = node_after(&a->ndp, w->xr + 1e-7);
    double acc;

    if (k >= a->ndp.hi)
        return w->uhi;
    acc = (a->PG[k % NNOD] - a->CG[k % NNOD] * fmax(0.0, nd(&a->ndp, k)->X - w->xr)) / 2;
    return fmax(w->ulo, fmin(w->uhi, (acc - x->a) / TICK));
}

/* ---- the end of the way ---- */
#define LAND_W (2.5e-10 * MM)     /* a stop ON the end rests this much in front of it, like every landing of the planner (half of TP3G_LAND_TOL); the last step of the job closes it */

/* jerk and largest braking of the last stop at s */
static double last_jerk(tp3g_axis *a, double s, double *amax)
{
    const seg_t *g = seg_i(a, seg_at(a, s));

    *amax = g->straight ? FULL * g->as : 0.97 * g->Ap;
    return g->straight ? FULL * g->js : jp_seg(a, g, s);
}

/* the place where the shortest stop behind a step with the jerk u ends. A step backwards: in front of everything; no stop: behind everything */
HOT static double short_end(tp3g_axis *a, const st3 *x, double u)
{
    const st3 x1 = adv(*x, u, TICK);
    tp3g_pc cl[8];
    double jp, amax;
    int n;

    if (!(x1.v > 0))
        return -1e300;
    jp = last_jerk(a, x1.s, &amax);
    n = closing(x1.v, x1.a, jp, amax, 0, 0.0, cl);
    return n ? end_of(x1, cl, n) : 1e300;
}

/* The stop behind the wished step would pass the end of the way: the largest step is taken whose shortest stop still ends in front of it, and that stop is made longer so that it ends ON the end. From there
 * on the main loop plays the stop, and nothing is calculated any more. Works from rest too, however short the way that is left. 1 = SH.st holds the stop, *uu the jerk of the step */
HOT static int pair_on_end(tp3g_axis *a, const st3 *x, double ulo, double aim, double E, int longer, double *uu)
{
    static const double back[6] = { 0.0, 0.01, 0.03, 0.1, 0.3, 0.6 };
    const double to = E - LAND_W;
    double lo = ulo, hi = aim;
    int i, k;

    if (!(hi > lo) || (!longer && !(short_end(a, x, hi) > to)) || !(short_end(a, x, lo) <= to))
        return 0;
    if (longer && !(short_end(a, x, hi) > to))                /* even behind the largest step the shortest stop ends short: that step itself, its stop made longer */
        lo = hi;
    a->store -= 50 * U_SHORT;
    for (i = 0; i < 48 && lo < hi; i++) {
        const double m = 0.5 * (lo + hi);
        if (short_end(a, x, m) <= to)
            lo = m;
        else
            hi = m;
    }
    for (i = 0; i < 6; i++) {                                 /* the place where a stop ends jumps with its step numbers: some smaller steps too */
        const double u = lo - back[i] * (lo - ulo);
        const st3 x1 = adv(*x, u, TICK);
        const rule_t ru = { a->pre };
        double jp, amax, place;
        tp3g_pc cl[8];

        a->cnt.tries++;
        a->bu[a->pre] = u;
        if (!(x1.v > 0) || !check_piece(a, x, u, TICK, &place) || !step_fits(a, x->s, x1.s))
            continue;
        SH.ns = 0;
        SH.x1 = x1;
        jp = last_jerk(a, x1.s, &amax);
        for (k = 0; k < 2; k++)
            if (take(a, &x1, &ru, cl, land_on(&x1, to, jp, amax, k ? 0.0 : jp * TICK, cl), E, NULL)) {
                *uu = u;
                return 1;
            }
    }
    return 0;
}

#define HELD 0.01                  /* the wished step is held: without that the search for a stop moved the last step of a block, and the circle of short lines at 200 % swung by 10.2 in place of 6.4 um at 25 Hz */
#define PLAN_STEPS 2               /* inside a block a plan serves for so many steps: the next one looks at the same way, and what it wishes is what this one wishes there (last_wish) */
#define HAND 8                     /* the plan is one linearisation for each step: so many of them from a first guess to a good plan */
/* a difference of speed that HAND steps take: half of them with full jerk and half of them to take the acceleration back, or less where the acceleration is the limit */
static double little(const tp3g_axis *a) { return fmin(a->J * (HAND * TICK / 2), a->A) * (HAND * TICK / 2); }

/* What lies ahead, as far as a stop from the feed reaches (its way twice: in a curve an axis has less left to brake with). 1 = there is a slower place or a bend that takes much of the acceleration: the plan has to say
 * when to brake; the end of the known way counts as a stop. The true end (last) is no slower place: the landing takes the largest step whose stop still ends on it, as on a straight line. 0 = there is nothing to decide,
 * the step takes its bound. *cap: the feed, or the speed of a near place that is slower by so little that HAND steps take it: no plan for that, it is taken like a feed that was lowered */
HOT static int slower_ahead(tp3g_axis *a, const st3 *x, double E, int last, double *cap)
{
    const double F = feed_at(a, x->s), v = fmax(x->v, F), hand = HAND * TICK * v, stop = x->s + hand + twice_way(v, a->A, a->J);
    double from = x->s;                                       /* where the stage behind the node begins: its bends (own) can lie there */
    int plan = !last && stop > E;
    long k;

    *cap = F;
    for (k = node_after(&a->ndp, x->s); k < a->ndp.hi; k++) {      /* at most NNOD */
        const node_t *n = nd(&a->ndp, k);
        const int bend = n->own < F * F;
        const double at = bend ? from : n->X, c = sqrt(n->CB);
        if (at > stop)
            return plan;
        if (bend || F - c > little(a))
            plan = 1;
        else if (c < F * (1 - 1e-9) && at < x->s + 2 * hand)
            *cap = fmin(*cap, c);
        from = n->X;
    }
    return last && a->ndp.hi > a->ndp.lo && nd(&a->ndp, a->ndp.hi - 1)->X > E - 2e-6 ? plan : 1;      /* 1: no places that far */
}

/* As long as the plan holds the feed of here at every place that the next HAND steps reach, and does not begin to brake there, there is nothing to decide either: the step takes its bound. What the plan says about the
 * next ms alone is no wish then: the jerk of its first stage makes up for any of it, and an interior-point solver ends in the middle of what is all the same to it, half way to full braking.
 * A cap row of the plan is off by PLAN_MU ms of time at most, and a stage lasts SHORT at least: b0. p is twice the acceleration: from the present one to p0 the full
 * jerk takes half of HAND steps (and p0 is at most half of the braking that every axis allows), the place is HAND steps away: there is time for one step more at the bound, whatever the plan does behind it */
static int plan_holds(tp3g_axis *a, const st3 *x, double xr)
{
    const double F = feed_at(a, x->s), far = x->s + HAND * TICK * x->v, b0 = 1 - PLAN_MU / (0.5e3 * SHORT), p0 = 2 * fmax(0.0, x->a) - fmin(HAND * TICK * a->J, a->A);
    long k;

    for (k = node_after(&a->ndp, xr + 1e-7); k < a->ndp.hi; k++) {      /* at most NNOD */
        const node_t *n = nd(&a->ndp, k);
        const double top = fmin(n->CB, F * F);
        if (k >= a->pend || F - sqrt(top) > little(a) || a->BG[k % NNOD] < b0 * top || a->PG[k % NNOD] < p0)
            return 0;
        if (n->X >= far)
            return 1;
    }
    return 0;
}

/* ---- where the axes reach their limit below the feed: the top speed changes from place to place in a curve ---- */
#define KEEP 1.5e-3                /* so much below what the axes allow a curve is driven, as in the plan (0.997 of the square): between two ms an axis may be faster than at both */

/* the top speed at s: the feed, or what the axes allow there (in a curve the part 1 - keep of it) where that is lower. A straight stretch has it already */
static double top_at(tp3g_axis *a, double s, double keep)
{
    const seg_t *g = seg_i(a, seg_at(a, s));
    double v = g->vf;
    unsigned m = g->mask;
    tp3g_der d;

    if (g->straight)
        return v;
    der_at(g, s, &d);
    for (; m; m &= m - 1) {                                   /* at most 9 */
        const int i = __builtin_ctz(m);
        const double lim = (1 - keep) * a->lim.vel[i];
        if (fabs(d.r1[i]) * v > lim)
            v = lim / fabs(d.r1[i]);
    }
    return fmin(v, (1 - keep) * turn_cap(a, g, &d));       /* the room for a prompt stop on a long turn, as at the nodes */
}

/* The motion that follows a goal for the time lead and brakes behind it: from the speed top and the acceleration as on with the jerk -J down to the braking A (after y1), then with A. Its speed at the way d ahead, never too low: *t is the
 * time until then with the acceleration as all the way, the earliest one. Where the speed only falls it is lower when the motion is really there; while it still rises behind lead (as > 0) its highest value counts */
typedef struct { double top, as, lead, y1, A, J; } fore_t;
static double speed_ahead(const fore_t *f, double d, double *t)
{
    double y, z;

    *t = 2 * d / (f->top + sqrt(f->top * f->top + 2 * fmax(0.0, f->as) * d));
    y = *t > f->lead ? fmax(*t - f->lead, f->as / f->J) : 0;
    z = fmin(y, f->y1);
    return f->top + f->as * (fmin(*t, f->lead) + z) - 0.5 * f->J * z * z - f->A * (y - z);
}

#define SEE 5                      /* a place that is slower by little is reached over so many HAND steps, */
#define SOFT 2                     /* and a small difference is made up with the time of so many */
#define MILD 0.01                  /* small, little: this share of the speed at most. What it costs is a part of that share, for as long as such a place takes */

/* the jerk of the next ms on the way with the smallest jerk that gains the speed e in the time q and has taken the acceleration a0 back then (the speed is a cubic in time) */
static double least_jerk(double e, double a0, double q)
{
    const double u0 = (6 * e / q - 4 * a0) / q, u1 = (2 * a0 - 6 * e / q) / q;

    return u0 + (u1 - u0) * TICK / (2 * q);
}

/* the jerk to a goal that is e above the speed and moves with the acceleration as. Much is missing: the quickest way, with the jerk j in a curve, on a line (j = 0) the bound of the step is that way. Little: softly, critically damped
 * with the time of SOFT HAND steps, from above the goal with that of one. An acceleration that would pass the goal on that way is taken back in whole steps that end on it, in the last one so that the goal is not passed inside it */
static double to_goal(const tp3g_axis *a, const st3 *x, double e, double as, double j)
{
    const double S = (e < 0 ? 1 : SOFT) * HAND * TICK, r = x->a - as;

    if (e > fmin(0.25 * a->J * S * S, MILD * (x->v + e)))
        return j > 0 ? (as + under_feed(e - (x->a + as) * TICK / 2, j) - x->a) / TICK : HUGE_VAL;
    if (e < 0 ? r * S < e : r * S > e) {
        const double n = floor(2 * e / (r * TICK));           /* e and r have the same sign here */
        return -r / TICK * (n >= 1 ? 1 / n : fmin(2, fabs(r) * TICK / (2 * fabs(e))));
    }
    return e / (S * S) - 2 * r / S;
}

/* The step follows the top speed of the way while no braking has to begin. The goal is the top speed here, and it moves with the acceleration as: what that speed gains or loses over the next 3 HAND steps, not from ms to ms. A place that
 * is slower by little (MILD of the speed, and a quarter of the jerk is enough to reach its speed over SEE HAND steps) is no reason to brake: from the moment it is that near its speed is reached with the smallest jerk that arrives there in time, and until it
 * is passed the speed goes up no higher than that. So the goal does not jump, and the jerk is no larger than the difference needs. When a place would take more than twice that jerk (something stood in the way), and
 * when braking has to begin, the plan decides: braking has to begin when a motion that takes its acceleration back, follows the goal for 2 HAND steps and then brakes with eight tenths of the limits is too fast at a place as far as a stop
 * reaches; a bend is slow enough for it when it can be driven through at that speed with MG of the limits (own leaves a fifth of them to brake in it). What the plan wishes at the top speed is no wish, it is all the same to it what the
 * next ms does. 1 = *u is the jerk of the step, 0 = the plan decides */
HOT static int along_top(tp3g_axis *a, const st3 *x, double E, double *u)
{
    const double T = HAND * TICK, W = SEE * T, A = 0.8 * a->A, J = 0.8 * a->J, s1 = x->s + x->v * TICK, d = fmin(3 * T * x->v, E - s1);
    const double top = top_at(a, x->s, 0), v = fmax(x->v, top), here = FULL * top_at(a, s1, KEEP), as = d > 0 ? x->v * (top_at(a, s1 + d, 0) - top_at(a, s1, 0)) / d : 0, r = x->a - as;
    const fore_t f = { top, as, 2 * T + fmax(0.0, r) / J, (A + as) / J, A, J };      /* followed for 2 HAND steps, behind the time in which an acceleration above that of the goal is taken back */
    const double peak = v + fmax(0.0, as) * (f.lead + 0.5 * as / J), stop = x->s + (f.lead + fmax(0.0, as) / J) * peak + 0.5 * twice_way(peak, A, J);
    const seg_t *g = seg_i(a, seg_at(a, x->s)), *g1 = seg_i(a, seg_at(a, s1));
    const double mild = fmin(a->J * W * W / 24, MILD * top);
    double low = here, goal = here, down = HUGE_VAL, from = x->s;
    long k;

    if (!(top > 0) || !(stop <= E) || !(fabs(as) <= 0.5 * a->A) || !(x->v - here <= 2 * KEEP * top))
        return 0;
    for (k = node_after(&a->ndp, x->s); ; k++) {              /* at most NNOD */
        const node_t *n;
        int i;

        if (from > stop)
            break;
        if (k >= a->ndp.hi)
            return 0;                                         /* no places that far */
        n = nd(&a->ndp, k);
        for (i = 0; i < 2; i++) {                             /* its bend begins in the stage in front of it, its cap stands at the place itself */
            const double at = i ? n->X : from, c = sqrt(i ? n->CB : MG / 0.8 * n->own);
            double t, w, e;

            if (at > stop)
                break;
            w = speed_ahead(&f, at - x->s, &t);
            if (!(w <= c + (t <= W ? mild : 0)))
                return 0;
            e = FULL * (i == 0 || n->straight || n->fed ? 1 : 1 - KEEP) * c - as * t - x->v;
            if (t <= W) {
                low = fmin(low, x->v + e);
                if (x->v + e >= here - mild)
                    goal = fmin(goal, x->v + e);
                if (e < 0)
                    down = fmin(down, least_jerk(e, r, fmax(t - 2 * TICK, 3 * TICK)));
            }
        }
        from = n->X;
    }
    if (down < -0.5 * a->J)
        return 0;
    if (here < x->v)
        down = fmin(down, to_goal(a, x, here - x->v, as, 0));
    *u = low < x->v ? down : to_goal(a, x, goal - x->v, as, g->straight && g1->straight ? 0 : jp_seg(a, g1, s1));
    return !isnan(*u);
}

/* A guess of the plan is for the moment in which it is made: a place laid while the motion stood has a far too slow one, and so has a place where an old view ended. Every jerk row holds the speed below 1.7 times the
 * guess, so a plan that begins with them cannot be met and brakes. Behind a pause all places in front get new ones */
static void guess_anew(tp3g_axis *a, double xr)
{
    long k;

    for (k = node_after(&a->ndp, xr + 1e-7); k < a->ndp.hi; k++) {      /* at most NNOD */
        a->BG[k % NNOD] = guess(a, nd(&a->ndp, k));
        a->PG[k % NNOD] = a->CG[k % NNOD] = 0.0;
    }
}

/* the shortest stop from a state inside a block: no stop is stored there. 0 = none */
HOT static int shortest(tp3g_axis *a, const st3 *x, tp3g_pc *cl)
{
    double amax;
    const double jp = last_jerk(a, x->s, &amax);

    return closing(x->v, x->a, jp, amax, 0, 0.0, cl);
}

/* a step inside a block: every axis inside its limits, it can be written, and the way that is known is long enough to stop behind it */
HOT static int alone(tp3g_axis *a, const st3 *x, double u, double E)
{
    const st3 x1 = adv(*x, u, TICK);
    double place;

    return x1.v > a->vmin && check_piece(a, x, u, TICK, &place) && step_fits(a, x->s, x1.s) && short_end(a, x, u) <= E;
}

/* only: a step inside a block, it is taken without a stop */
HOT static int find_pair(tp3g_axis *a, const st3 *x, const tp3g_pc *kept, int nk, double E, int last, double *uu, int only)
{
    want_t w = { 0 };
    st3 k = *x;
    double rest = TICK, full = 0, room = -1, cap;
    int i, low = 0, line = 0, slower;
    const seg_t *g = seg_i(a, seg_at(a, x->s + 1e-12));

    for (i = 0; i < nk && rest > 0; i++) {                    /* the stored stop's own next ms */
        const double t = fmin(rest, kept[i].h);
        k = adv(k, kept[i].j, t);
        rest -= t;
    }
    w.ur = (k.a - x->a) / TICK;
    slower = slower_ahead(a, x, E, last, &cap);
    step_range(a, x, w.ur, cap, &w.ulo, &w.uhi);
    w.aim = w.uhi;
    w.vr = x->v + x->a * TICK + w.ur * TICK * TICK / 2;
    w.ar = x->a + w.ur * TICK;
    w.xr = x->s + x->v * TICK + x->a * TICK * TICK / 2 + w.ur * TICK * TICK * TICK / 6;
    w.k0 = node_after(&a->nds, w.xr + 1e-7);
    /* Braking, with a stored stop that ends on the end: only another landing replaces it, never a stop that ends short. The ways that N and N + 1 whole steps can reach do not always meet, so from some states no step
     * lands; a short stop taken there would stay short, and the motion had to start again. Without a new landing the stored one goes on: it is exact. A feed that was lowered goes first */
    if (last && nk && x->a < 0 && !(g->vp > g->vf) && E - end_of(*x, kept, nk) <= 2 * LAND_W)
        return pair_on_end(a, x, w.ulo, w.uhi, E, 0, uu) && ++a->cnt.land;
    if (x->v > a->vmin && w.uhi > w.ulo && along_top(a, x, E, uu)) {      /* no braking has to begin yet: the top speed is followed, the plan is not asked */
        *uu = fmax(w.ulo, fmin(w.uhi, *uu));
        if (only && alone(a, x, *uu, E))
            return 1;
        if (!only && try_pair(a, x, *uu, E, M_SIMPLE, 0, 0) && ++a->cnt.simple)
            return 1;
        if (!only && try_pair(a, x, *uu, E, M_BRAKE_ONLY, 0, 0) && ++a->cnt.brake)
            return 1;
    }
    if (g->straight && w.uhi > w.ulo) {
        /* A straight line that still holds a whole stop: nothing has to be planned. The full jerk, as far as acceleration and feed let it, is the quickest, and to brake for what comes behind the line takes less way than
         * to stop. room: how far in front of the end of the line the stop behind the step ends. The plan takes over so early that the
         * acceleration can be taken back first, and it has HAND steps more to find its way behind the line: a stop whose end moves on by some tenths of a millimetre with every step cannot be led round a corner */
        const double up = fmax(0.0, x->a), tb = up / g->js;   /* the time in which the acceleration is taken back */
        full = fmin(w.uhi, (FULL * g->as - x->a) / TICK);
        line = last && E <= g->s1 + 1e-9;                     /* the true end lies on this line: no plan at all */
        if (full >= w.ulo && (line || 0.2 * twice_way(x->v, g->as, g->js) < g->s1 - x->s) && (only ? alone(a, x, full, E) : try_pair(a, x, full, E, M_SIMPLE, 0, 0)))      /* on a line that is clearly too short the question is not asked */
            room = g->s1 - (only ? short_end(a, x, full) : end_of(SH.x1, SH.st, SH.ns));
        if (room >= (line ? 0 : x->v * tb + up * tb * tb / 3 + HAND * TICK * (x->v + up * tb / 2))) {
            *uu = full;
            a->cnt.simple += !only;
            return 1;
        }
        if (line)
            w.aim = full;
    }
    if (!line && slower && w.uhi > w.ulo + 1 && w.k0 < a->nds.hi && x->v > a->vmin && w.vr > 0) {
        /* stage 1 of the bound; a full store always serves, so an estimate above it cannot switch the plan off for good */
        low = a->store < (a->cost_plan + a->cost_stop < bound_f ? a->cost_plan + a->cost_stop : bound_f);
        if (low || (only && a->now - a->asked < PLAN_STEPS)) {
            a->cnt.bound_plan += low;
            w.aim = last_wish(a, x, &w);
        } else {
            if (a->now - a->asked > HAND)
                guess_anew(a, w.xr);
            a->asked = a->now;
            prof(&a->ndp, x, kept, nk, node_after(&a->ndp, x->s), fmin(E, x->s + a->D) + 0.5);
            plan(a, x, &w, E);
        }
        if (plan_holds(a, x, w.xr)) {
            const double s1 = x->s + x->v * TICK;
            const seg_t *g1 = seg_i(a, seg_at(a, s1));
            w.aim = fmax(w.ulo, fmin(w.uhi, to_goal(a, x, FULL * top_at(a, s1, KEEP) - x->v, 0, g->straight && g1->straight ? 0 : jp_seg(a, g1, s1))));
        }
    }
    if (only) {                                               /* the wish, or a little less of it */
        static const double f[5] = { 1, 0.7, 0.4, 0.2, 0.05 };
        for (i = 0; i < 5; i++) {
            *uu = w.ur + (w.aim - w.ur) * f[i];
            if (alone(a, x, *uu, E))
                return 1;
        }
        return 0;
    }
    if (last && pair_on_end(a, x, w.ulo, w.aim, E, 0, uu) && ++a->cnt.land)
        return 1;
    *uu = w.aim;
    if (try_pair(a, x, w.aim, E, M_SIMPLE, 0, 0) && ++a->cnt.simple)
        return 1;
    if (x->v > a->vmin && try_pair(a, x, w.aim, E, M_BRAKE_ONLY, 0, 0) && ++a->cnt.brake)     /* the forward braking stop before the solver */
        return 1;
    if (!low && x->v > a->vmin && w.uhi > w.ulo + 1 && w.k0 < a->nds.hi && w.vr > 0) {
        double Ft;
        const st3 xr = { w.xr, w.vr, w.ar };
        const double jp = back_jerk(a, &xr, take_back(a, w.xr, &Ft));
        int NS;
        if (jp > 0 && w.ar > -Ft + 1e-9 && w.ar <= Ft) {                /* the stop begins with the take-back: the solver starts where it ends */
            const st3 r0 = { w.xr, w.vr, w.ar };
            const st3 e = adv(r0, -jp, (w.ar + Ft) / jp);
            if (e.v > 0) {
                w.ta = w.ar;
                w.jp = jp;
                w.xr = e.s;
                w.vr = e.v;
                w.ar = e.a;
                w.k0 = node_after(&a->nds, w.xr + 1e-7);
                w.led = 1;
            }
        }
        if (w.k0 >= a->nds.hi)
            w.k0 = a->nds.hi - 1;
        NS = stop_nodes(a, x, &w, E);
        prof(&a->nds, x, kept, nk, node_after(&a->nds, x->s), fmin(E, x->s + a->D) + 0.5);
        if (a->pre) {                                         /* behind a block: first a stop behind the wished step itself (it may move by HELD of its range); only where there is none the step gives way */
            want_t held = w;
            const double r = HELD * (w.uhi - w.ulo);
            held.ulo = fmax(w.ulo, w.aim - r);
            held.uhi = fmin(w.uhi, w.aim + r);
            held.held = 1;
            if (held.uhi > held.ulo && stop_solve(a, x, &held, NS)) {
                *uu = SH.u;
                if (try_pair(a, x, SH.u, E, M_ALONG, w.k0, NS) && ++a->cnt.along)
                    return 1;
            }
            prof(&a->nds, x, kept, nk, node_after(&a->nds, x->s), fmin(E, x->s + a->D) + 0.5);
        }
        for (i = 0, SH.xadd = -1; i < 2 && stop_solve(a, x, &w, NS); i++) {   /* a track refused at a place: that place gets rows and the solver runs once more */
            *uu = SH.u;
            SH.xref = -1;                                     /* set by the track (follow) */
            if (try_pair(a, x, SH.u, E, M_ALONG, w.k0, NS) && ++a->cnt.along) {
                SH.xadd = -1;
                return 1;
            }
            if (!(SH.xref > w.xr))
                break;
            SH.xadd = SH.xref;
        }
        SH.xadd = -1;
    }
    {   /* a smaller step with a simple stop */
        static const double f[4] = { 0.7, 0.4, 0.2, 0.05 };
        for (i = 0; !low && i < 4; i++) {
            *uu = w.ur + (w.aim - w.ur) * f[i];
            if (try_pair(a, x, *uu, E, i == 1 && x->v > a->vmin ? M_BRAKE : M_SIMPLE, 0, 0) && ++a->cnt.less)
                return 1;
        }
    }
    return 0;
}

/* One ms: the pair, and behind it the end of the way. A stop that ends in front of the end by less than one more step of this speed is the last one or nearly so, and from the next state a landing does not always exist:
 * the motion came to rest there and started again for some thousandths of a millimetre. So its stop is made longer until it ends ON the end; when that cannot be done, the pair stays as it was found */
HOT static int find_1ms(tp3g_axis *a, const st3 *x, const tp3g_pc *kept, int nk, double E, int last, double *uu)
{
    static tp3g_pc st[SCAP];
    double rest;
    st3 x1;
    int ns;

    if (!find_pair(a, x, kept, nk, E, last, uu, 0))
        return 0;
    x1 = SH.x1;
    ns = SH.ns;
    rest = last ? E - end_of(x1, SH.st, ns) : 0;
    if (!(rest > 2 * LAND_W && rest < x1.v * TICK) || ns > SCAP)
        return 1;
    memcpy(st, SH.st, (size_t)ns * sizeof *st);
    if (pair_on_end(a, x, *uu - 2 * a->J, *uu, E, 1, uu)) {
        a->cnt.land++;
        return 1;
    }
    memcpy(SH.st, st, (size_t)ns * sizeof *st);
    SH.x1 = x1;
    SH.ns = ns;
    return 1;
}

/* a->J and a->A: the smallest Jp and Ap of the stretches from s on that are known, up to the end of the view and a little further. A weak axis counts as long as it moves there, not for the rest of the job */
static void view_limits(tp3g_axis *a, double s)
{
    double J = 1e30, A = 1e30;
    long i;

    for (i = seg_at(a, s + 1e-12); i < a->shi; i++) {         /* at most NSEG */
        J = fmin(J, seg_i(a, i)->Jp);
        A = fmin(A, seg_i(a, i)->Ap);
    }
    if (J < 1e29) {
        a->J = J;
        a->A = A;
    }
}

/* what lies ahead of the place s: rows, limits, nodes. *E: as far as a stop may reach. 0 = not known */
static int look_ahead(tp3g_axis *a, double s, double end, int closed, int rest, double *E)
{
    double known;

    pull_upto(a, s + 1.0);
    if (a->shi <= a->slo || a->J > 1e29 || !(a->vfmax > 0))
        return 0;
    view_limits(a, s);
    settings(a);
    pull_upto(a, fmin(s + a->D + 1.0, end));
    while (a->shi - a->slo > 2 && seg_i(a, a->slo + 2)->s0 < a->keep)      /* stretches behind are dropped; a block may have to go back to its first step */
        a->slo++;
    if (s < seg_i(a, a->slo)->s0 - 1e-9)
        return 0;
    known = seg_i(a, a->shi - 1)->s1;
    *E = fmin(fmin(s + a->D, end), known);
    a->cend = closed ? end : 1e30;                             /* an open job goes on behind the rows known so far: their end is no end */
    a->closed = closed;
    if (rest) {                                               /* from rest the nodes are laid anew: close together where it starts */
        a->nds.lo = a->nds.hi;
        a->ndp.lo = a->ndp.hi;
    }
    nodes_upto(a, &a->ndp, s, fmin(s + a->D + 1.0, fmin(end, known)), a->dmp, 0, 1);
    nodes_upto(a, &a->nds, s, fmin(s + a->D + 1.0, fmin(end, known)), a->dm, 1, 0);
    return 1;
}

static void more_work(tp3g_axis *a)                           /* what one ms of motion brings */
{
    a->fed -= a->store;
    a->store = a->store + bound_r < bound_f ? a->store + bound_r : bound_f;
    a->fed += a->store;
}

extern void (*tp3g_s7_ck)(void);                              /* finished batches go out in time, also while a long block is calculated. The other generator may calculate meanwhile: nothing of the shared scratch is held here */
/* the steps of a block in front of its last one, at most most: each takes its wish. Returns how many; a->bx[0 .. that] and a->bu[] are filled. from: so many are there from the last block */
static int ahead(tp3g_axis *a, const st3 *x, const tp3g_pc *kept, int nk, double E, double end, int closed, int from, int most)
{
    int m;

    a->bx[0] = *x;
    for (m = from; m < most; m++) {
        const st3 *y = &a->bx[m];
        tp3g_pc ref[8];
        int nr = nk;

        if (m) {
            if (tp3g_s7_ck)
                tp3g_s7_ck();
            more_work(a);
            a->now++;
            a->v2 = y->v * y->v;
            if (a->store <= 0 || !look_ahead(a, y->s, end, closed, 0, &E) || (closed && E >= end) || !(nr = shortest(a, y, ref)))
                break;
        }
        if (!find_pair(a, y, m ? ref : kept, nr, E, 0, &a->bu[m], 1))
            break;
        a->bx[m + 1] = adv(*y, a->bu[m], TICK);
    }
    return m;
}

/* a place where no block goes (a tight bend, very short rows): it is not asked again in every ms */
static void no_block(tp3g_axis *a)
{
    a->next = 2;
    a->miss = a->miss ? 2 * a->miss < NBLK ? 2 * a->miss : NBLK : 1;
    a->rest = a->miss;
}

/* is the motion where the block said it would be? */
static int same_state(const st3 *x, const st3 *b) { return fabs(x->s - b->s) < 1e-6 && fabs(x->v - b->v) < 1e-5 && fabs(x->a - b->a) < 1e-3; }

static int find_now(tp3g_axis *a, long c, const double st[3], const tp3g_pc *stop, int ns, double end, int closed, double *j, tp3g_pc *pc, int cap, int *n)
{
    const st3 x = { st[0] * MM, st[1] * MM, st[2] * MM };
    double E, uu = 0;
    int i, k, m = 0, from = 0, went, most, cut = 0, found = 0;
    long now;

    if (!a->row || !tp3g_axis_able())
        return 0;
    end *= MM;
    if (MM != 1.0) {
        tp3g_pc *in = a->in;                                  /* of this generator: the other one may come in between the steps of a block */
        if (ns > NWALK)
            return 0;
        for (i = 0; i < ns; i++) {
            in[i] = stop[i];
            in[i].j *= MM;
        }
        stop = in;
    }
    if (a->hold) {                                            /* the step of this ms lies in the stored track: nothing to calculate */
        if (same_state(&x, &a->bx[a->at])) {
            a->at++;
            a->hold--;
            a->cnt.held++;
            return 0;
        }
        a->hold = a->left = 0;                                /* the block was not taken */
    }
    most = stop_steps < a->next ? stop_steps : a->next;
    if (a->rest > 0) {
        a->rest--;
        most = 1;
    }
    more_work(a);
    if (a->store <= 0 && ns) {                                /* stage 2 of the bound */
        a->cnt.bound_all++;
        a->cnt.none++;
        return 0;
    }
    if (!a->begun) {
        a->rk = c > 0 ? c - 1 : 0;
        a->begun = 1;
    }
    now = ++a->now;
    a->keep = x.s;
    a->v2 = x.v * x.v;
    if (!look_ahead(a, x.s, end, closed, !ns, &E))
        return 0;
    if (most > 1 && ns && x.v > a->vmin && !(closed && E >= end)) {
        if (a->left && same_state(&x, &a->bx[a->at])) {
            from = a->left < most - 1 ? a->left : most - 1;
            memmove(a->bx, a->bx + a->at, (size_t)(from + 1) * sizeof *a->bx);
            memmove(a->bu, a->bu + a->at, (size_t)from * sizeof *a->bu);
            a->now += from;
        }
        m = ahead(a, &x, stop, ns, E, end, closed, from, most - 1);
    }
    a->left = 0;
    went = m;
    for (k = m - 1; k > 0 && !found; k--) {                   /* the block ends behind the last wished step that has a stop without the solver: a simple one, or one that only brakes */
        const st3 *y = &a->bx[k];
        double Ey;

        if (!look_ahead(a, y->s, end, closed, 0, &Ey))
            break;
        a->pre = k;
        found = (try_pair(a, y, a->bu[k], Ey, M_SIMPLE, 0, 0) && ++a->cnt.simple) || (try_pair(a, y, a->bu[k], Ey, M_BRAKE_ONLY, 0, 0) && ++a->cnt.brake);
        if (found) {
            m = k;
            a->left = went - (m + 1);
        }
    }
    while (m > 0 && !found) {                                 /* none in the whole block: the solver behind its last step; is there none either, the block gets half the steps */
        const st3 *y = &a->bx[m];
        tp3g_pc ref[8];
        double Ey;
        int nr;

        nr = shortest(a, y, ref);
        a->pre = m;
        if (nr && look_ahead(a, y->s, end, closed, 0, &Ey) && find_1ms(a, y, ref, nr, Ey, closed && Ey >= end, &uu)) {
            a->bu[m] = uu;                                    /* what was tried last need not be what was taken */
            found = 1;
            break;
        }
        a->cnt.shorter++;
        cut = 1;
        m = (m + 1) / 2 - 1;
    }
    a->pre = 0;
    a->now = now + m;
    if (a->asked > a->now) a->asked = a->now - PLAN_STEPS;    /* the block was made shorter: a plan asked for behind its end is not fresh */
    if (!found) {                                             /* one step, as without blocks */
        if (went)                                             /* back to where it stands */
            look_ahead(a, x.s, end, closed, 0, &E);
        found = find_1ms(a, &x, stop, ns, E, closed && E >= end, &uu);
        if (went)
            no_block(a);
    } else {
        uu = a->bu[0];
        a->miss = 0;
        a->next = cut ? m + 1 : 2 * (m + 1);
    }
    if (!found || m + SH.ns > cap) {
        a->cnt.none++;
        return 0;
    }
    a->cnt.found++;
    a->cnt.steps += m + 1;
    a->hold = m;
    a->at = 1;
    *j = uu / MM;
    for (k = 0, i = 1; i <= m; k++) {                         /* the other steps of the block, equal jerks as one piece, */
        int same = 1;
        while (i + same <= m && a->bu[i + same] == a->bu[i])
            same++;
        piece_set(&pc[k], a->bu[i] / MM, same);
        i += same;
    }
    for (i = 0; i < SH.ns; i++, k++) {                        /* then the stop */
        pc[k] = SH.st[i];
        pc[k].j /= MM;
    }
    *n = k;
    return 1;
}

/* the words of the last answer were refused: 1 = it was a block, the next call makes one with half its steps from the same state */
int tp3g_axis_less(tp3g_axis *a)
{
    if (!a->hold)
        return 0;
    a->left = 0;
    a->next = (a->hold + 1) / 2;
    if (a->next < 2)
        no_block(a);
    a->hold = 0;
    a->cnt.refused++;
    return 1;
}

int tp3g_axis_find(tp3g_axis *a, long c, const double st[3], const tp3g_pc *stop, int ns, double end, int closed, double *j, tp3g_pc *pc, int cap, int *n)
{
    const double t = now_ns();
    const int found = find_now(a, c, st, stop, ns, end, closed, j, pc, cap, n);

    a->ns += now_ns() - t;
    a->calls++;
    return found;
}
