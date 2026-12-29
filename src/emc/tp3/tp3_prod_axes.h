/* tp3_prod_axes.h: LIMITS AXIS BY AXIS in the producer. The pieces of the path on their way to the calculation (tp3g_axis.h), the question whether a job is driven that way, and the rows as the
 * calculation asks for them. Included once by tp3_prod.c. */
#include "tp3g_axis.h"
#include "tp3g_path.h"
#include "tp3g_curve.h"
#include "tp3_frame.h"

/* ---- the piece of every chunk. The planner thread puts it here before the producer can see a row of the chunk. key = epoch and chunk number, cleared first, written last, read once more after the copy ---- */
#define AX_NPIECE 4096u
typedef struct { _Atomic uint64_t key; double s0; tp3_piece q; } ax_slot;
static ax_slot ax_ring[AX_NPIECE];

static inline uint64_t ax_key(uint64_t epoch, uint64_t seq) { return (epoch << 40) | (seq + 1u); }       /* 0 = none */

void tp3_prod_piece(uint64_t epoch, uint64_t seq, double s0, const tp3_piece *q)
{
    ax_slot *s = &ax_ring[seq % AX_NPIECE];

    atomic_store_explicit(&s->key, 0u, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    s->s0 = s0;
    s->q = *q;
    atomic_store_explicit(&s->key, ax_key(epoch, seq), memory_order_release);
}

static int ax_piece_get(uint64_t epoch, uint64_t seq, double *s0, tp3_piece *q)
{
    const ax_slot *s = &ax_ring[seq % AX_NPIECE];
    const uint64_t k = ax_key(epoch, seq);

    if (atomic_load_explicit(&s->key, memory_order_acquire) != k)
        return 0;
    *s0 = s->s0;
    *q = s->q;
    atomic_thread_fence(memory_order_acquire);
    return atomic_load_explicit(&s->key, memory_order_relaxed) == k;
}

/* ---- what the planner says for a configuration: its thread writes, the producer reads. on: 0 = never, 1 = where it pays, 2 = wherever it can be (for tests) ---- */
static struct { _Atomic uint64_t cfg; int on; double lim[TP3_LIMW]; } ax_cfg;
static tpn_axlim ax_lim;                /* the limits of the job, read as the checker reads them (producer thread only, as the next one) */
static struct { uint64_t sid, epoch, cfg; int mark; long parts, driven; } ax_job;       /* what was decided for the job; its starts from rest, and those of them that drive axis by axis */

void tp3_prod_axes(uint64_t cfg_id, int on, const double *lim)
{
    if (atomic_load_explicit(&ax_cfg.cfg, memory_order_relaxed) == cfg_id && ax_cfg.on == on)
        return;
    atomic_store_explicit(&ax_cfg.cfg, 0u, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    ax_cfg.on = on;
    memcpy(ax_cfg.lim, lim, sizeof ax_cfg.lim);
    atomic_store_explicit(&ax_cfg.cfg, cfg_id, memory_order_release);
}

/* the mark in the record of the publication. V, A and J of the rows are not the limits of such a run */
static int run_axes(const run_t *r)
{
    return (r->x4rec[TP3_X1_PR_PSER] & TP3_X1_AXES) != 0u;
}

/* the speed asked for on the row in slot s: the programmed feed by the scale, in a rounding what is left of it (R), the velocity limit */
static double ax_feed(unsigned s, double scale, double vlim)
{
    const double v = tp3_rp_cap(tp3_ovr_mul(hjob.j.rowF[s], scale), hjob.rowR_on ? hjob.rowR[s] : 1.0);

    return vlim > 0.0 && vlim < v ? vlim : v;
}

/* ---- is there anything to gain? ---- */
/* the time of a row of length len that begins with v0 and ends with v1, at most cap in between */
static double ax_row_time(double len, double v0, double v1, double cap, double A, double J)
{
    const double low = fmin(v0, v1), high = fmax(v0, v1);
    double lo, hi, d0, d1;
    int k;

    if (!(len > 0.0))
        return 0.0;
    if (tp3g_curve_D(high, low, A, J) >= len)
        return 2.0 * len / (v0 + v1);                       /* one ramp over several rows */
    lo = fmax(high, tp3g_curve_U(0.5 * len, low, A, J, cap));       /* the highest speed in between lies between these two */
    hi = tp3g_curve_U(0.5 * len, high, A, J, cap);
    if (!(lo > 0.0))
        return 0.0;
    for (k = 0; k < 8; k++) {
        const double p = 0.5 * (lo + hi);

        if (tp3g_curve_D(p, v0, A, J) + tp3g_curve_D(p, v1, A, J) <= len)
            lo = p;
        else
            hi = p;
    }
    d0 = tp3g_curve_D(lo, v0, A, J);
    d1 = tp3g_curve_D(lo, v1, A, J);
    return (d0 > 0.0 ? 2.0 * d0 / (lo + v0) : 0.0) + (d1 > 0.0 ? 2.0 * d1 / (lo + v1) : 0.0) + (len - d0 - d1) / lo;
}

/* the highest speed after one more row: up from the last slow place with limited jerk (w its speed, d the way from it, A and J: way times limit on that way, the ramp takes their means), on the row itself
 * with its acceleration, at most top. prev = the speed in front of the row */
typedef struct { double w, d, A, J; } ax_ramp;
static double ax_up(ax_ramp *p, double len, double A, double J, double prev, double top)
{
    double v;

    if (!(len > 0.0))
        return fmin(prev, top);
    p->A += len * A;
    p->J += len * J;
    p->d += len;
    v = fmin(tp3g_curve_U(p->d, p->w, p->A / p->d, p->J / p->d, top), sqrt(prev * prev + 2.0 * A * len));
    if (v >= top && top <= prev)
        *p = (ax_ramp){ top, 0.0, 0.0, 0.0 };               /* the next slow place; along a rising limit the ramp goes on */
    return v;
}

/* is the piece of a chunk something else than a straight line? (gone from the ring: yes) */
static int ax_bent(uint64_t epoch, uint64_t seq)
{
    const ax_slot *s = &ax_ring[seq % AX_NPIECE];
    const int kind = s->q.kind;

    atomic_thread_fence(memory_order_acquire);
    return kind != TP3_PIECE_LINE || atomic_load_explicit(&s->key, memory_order_relaxed) != ax_key(epoch, seq);
}

/* the time of the rows lo .. hi - 1 from rest, up from every slow place and down to the next one, as V, A and J of the rows let them be driven. least: the curves at the speed asked for, with the largest A and J of
 * all these rows. On a straight line the limits of the rows ARE those of the axes: what a part takes longer than this least time is what limits axis by axis can win at most. ends = at rest behind the last row */
static double ax_time(const tp3g_ho_job *j, int lo, int hi, double scale, double vlim, int least, int ends)
{
    static double c[TP3G_SEC_ROWS], u[TP3G_SEC_ROWS + 1];   /* the highest speed on a row; at its start, so that every slow place behind it can still be braked for */
    static double a[TP3G_SEC_ROWS], k[TP3G_SEC_ROWS];       /* A and J on a row */
    const int m = hi - lo;
    double v = 0.0, sum = 0.0, A = 0.0, J = 0.0;
    ax_ramp p;
    int i;

    if (m < 1 || m > TP3G_SEC_ROWS)
        return 0.0;
    for (i = 0; i < m; i++) {
        A = fmax(A, j->rows[TP3P_RM(lo + i)].A);
        J = fmax(J, j->rows[TP3P_RM(lo + i)].J);
    }
    for (i = 0; i < m; i++) {
        const unsigned s = TP3P_RM(lo + i);
        const int bent = least && ax_bent(j->epoch, hjob.rowq[s]);
        const double f = ax_feed(s, scale, vlim);

        if (!(f > 0.0))
            return 0.0;
        c[i] = bent ? f : fmin(f, j->rows[s].V);
        a[i] = bent ? A : j->rows[s].A;
        k[i] = bent ? J : j->rows[s].J;
    }
#define LEN(i) (j->rows[TP3P_RM(lo + (i))].s1 - j->rows[TP3P_RM(lo + (i))].s0)
    u[m] = ends ? 0.0 : c[m - 1];
    for (p = (ax_ramp){ u[m], 0.0, 0.0, 0.0 }, i = m - 1; i > 0; i--)
        u[i] = ax_up(&p, LEN(i), a[i], k[i], u[i + 1], fmin(c[i], c[i - 1]));
    for (p = (ax_ramp){ 0.0, 0.0, 0.0, 0.0 }, i = 0; i < m; i++) {
        const double e = ax_up(&p, LEN(i), a[i], k[i], v, u[i + 1]);

        sum += ax_row_time(LEN(i), v, e, c[i], a[i], k[i]);
        v = e;
    }
#undef LEN
    return sum;
}

/* the part that begins with row lo: the row behind its last one, at the next planned stop or as far as it is known. *ends = it ends there at rest */
static int ax_part(const tp3g_ho_job *j, int lo, int *ends)
{
    int i;

    *ends = 1;
    for (i = lo; i < j->n; i++)
        if (hjob.rowz[TP3P_RM(i)])
            return i + 1;
    *ends = !hjob.open || (atomic_load_explicit(&hjob.closed, memory_order_acquire) && j->n == hjob.nfinal);
    return j->n;
}

/* is the way a measure for every axis on the rows lo .. hi - 1 (tp3g_path_plain)? A line that turns an axis by degrees on a thousandth of a millimetre has quite other measures than the lines beside it, and the
 * calculation knows only millimetres of the path: it creeps there. A piece that is gone from the ring: no */
static int ax_plain(const tp3g_ho_job *j, int lo, int hi)
{
    static tp3_piece q;
    uint64_t last = UINT64_MAX;
    double s0;
    int i;

    for (i = lo; i < hi; i++) {                             /* at most the rows of a job */
        const uint64_t seq = hjob.rowq[TP3P_RM(i)];

        if (seq == last)
            continue;
        last = seq;
        if (!ax_piece_get(j->epoch, seq, &s0, &q) || !tp3g_path_plain(&q))
            return 0;
    }
    return 1;
}

#define AX_GAIN 0.99                    /* only when its least time is less than this part of its time by the rows: straight lines alone have nothing to gain */
/* does the part from row lo on gain by limits axis by axis? While it is not known to its end, and less than 2 s of it or only straight lines are known: yes. A wrong yes costs next to nothing, a wrong no the gain of the
 * whole part, and what comes behind the approach of a program is not seen from its start */
static int ax_pays(const tp3g_ho_job *j, int lo, double scale, double vlim, double *rows, double *least)
{
    int ends;
    const int hi = ax_part(j, lo, &ends);

    *rows = *least = 0.0;
    if (!ax_plain(j, lo, hi))
        return 0;
    *rows = ax_time(j, lo, hi, scale, vlim, 0, ends);
    *least = ax_time(j, lo, hi, scale, vlim, 1, ends);
    if (!ends && (*rows < 2.0 || *least == *rows))
        return 1;
    return *least < AX_GAIN * *rows;
}

/* does a run with the mark drive axis by axis from where it starts now? In motion: when the stop behind this state was found that way. At rest: when the part up to the next planned stop gains by it.
 * What obeys the rows obeys every axis, so a part driven by the rows, as in an ordinary job, keeps the mark */
static int ax_drives(const run_t *r)
{
    const tp3g_ho_job *j = &hjob.j;
    tp3g_pc pc[TP3G_AXIS_STOP_CAP];
    double st[3], rows, least;
    int i = r->view ? r->lo : atomic_load_explicit(&hjob.tail, memory_order_relaxed), n;

    memcpy(st, r->x4seam, sizeof st);
    if (st[1] != 0.0 || st[2] != 0.0)
        return tp3g_axis_start(NULL, st, pc, TP3G_AXIS_STOP_CAP, &n);
    ax_job.parts++;
    if (ax_cfg.on != 2) {
        if (!r->view)
            st[0] = j->origin;
        while (i < j->n && j->rows[TP3P_RM(i)].s1 <= st[0])     /* the first row it drives on, as leg_begin finds it */
            i++;
        if (!ax_pays(j, i, r->x4s, r->x4vlim, &rows, &least))
            return 0;
    }
    ax_job.driven++;
    return 1;
}

/* may this job drive with limits axis by axis? Decided once, before the record of its first publication is hashed: yes when it can be done and a part of it gains by it, or more of it is still to come. Which part
 * does drive that way: ax_drives */
static int ax_decide(const tp3g_ho_job *j, uint64_t scale_bits, uint64_t vlim_bits)
{
    enum { YES, CPU, SYNC, LOST, SHORT, NOTHING, OTHER };
    static const char *const say[] = { "yes", "no, this processor has no AVX2 and FMA", "no, it follows the spindle", "no, the pieces of its path are not there any more", "no, a jerk limit is too high for it", "no, there is little to gain", "no, A, B or C moves in it, or U, V or W farther than the path" };
    const uint64_t cfg = atomic_load_explicit(&ax_cfg.cfg, memory_order_acquire);
    static tp3_piece q;
    double lim[TP3_LIMW], s0, rows = 0.0, least = 0.0, scale, vlim;
    uint64_t last = UINT64_MAX;
    unsigned axes = 0u;
    int on = ax_cfg.on, why = YES, other = 0, lo, i;

    memcpy(lim, ax_cfg.lim, sizeof lim);
    atomic_thread_fence(memory_order_acquire);
    if (!cfg || atomic_load_explicit(&ax_cfg.cfg, memory_order_relaxed) != cfg || !on || cfg != j->cfg_id || j != &hjob.j)
        return 0;
    if (ax_job.sid == j->sid && ax_job.epoch == j->epoch && ax_job.cfg == cfg)
        return ax_job.mark;                                 /* a restart inside the job */
    if (!tp3g_axis_able())
        why = CPU;
    lo = atomic_load_explicit(&hjob.tail, memory_order_relaxed);
    for (i = lo; i < j->n && why == YES; i++) {
        const unsigned s = TP3P_RM(i);

        if (hjob.rowq[s] == last)
            continue;
        last = hjob.rowq[s];
        if (!ax_piece_get(j->epoch, last, &s0, &q))
            why = LOST;
        else if (q.sync != 0 || q.kind == TP3_PIECE_TAP)
            why = SYNC;
        else {
            axes |= tp3g_path_axes(&q);
            other |= !tp3g_path_plain(&q);
        }
    }
    for (i = 0; i < TPN_NAX; i++) {
        chk_axis(lim[i], lim[TPN_NAX + i], lim[2 * TPN_NAX + i], 1, lim[3 * TPN_NAX], &ax_lim.vel[i], &ax_lim.acc[i], &ax_lim.jerk[i]);
        ax_lim.vel[i] = fmin(ax_lim.vel[i], 1e31);          /* an axis the machine does not have: as in tp3chk_ax.h */
        ax_lim.acc[i] = fmin(ax_lim.acc[i], 1e31);
        ax_lim.jerk[i] = fmin(ax_lim.jerk[i], 1e31);
        if (why == YES && (axes >> i & 1u) && !(ax_lim.acc[i] >= 0.002 * (1.0 - 1e-9) * ax_lim.jerk[i]))
            why = SHORT;                                    /* the acceleration is there in less than two steps of 1 ms */
    }
    if (why == YES) {
        memcpy(&scale, &scale_bits, sizeof scale);
        memcpy(&vlim, &vlim_bits, sizeof vlim);
        int ends = 1, pays = on == 2;
        for (i = lo; !pays && i < j->n; i = ax_part(j, i, &ends))        /* at most once for each planned stop */
            pays = ax_pays(j, i, scale, vlim, &rows, &least);
        ax_part(j, j->n, &ends);                            /* is all of the job known? */
        if (!pays && (ends || other))                       /* with such a piece in the way that is known, and nothing in it that gains: an ordinary job */
            why = other ? OTHER : NOTHING;
    }
    ax_job.sid = j->sid;
    ax_job.epoch = j->epoch;
    ax_job.cfg = cfg;
    ax_job.mark = why == YES;
    ax_job.parts = ax_job.driven = 0;
    fprintf(TP3G_ERR, "tp3_prod: job %llu: limits axis by axis: %s; %d rows known, the last part looked at takes about %.3f s by the limits of the rows and %.3f s at least\n", (unsigned long long)j->sid, say[why], j->n - lo, rows, least);
    return why == YES;
}

/* ---- the rows as the calculation asks for them (tp3g_axis_row): row k of the view is row lo + k of the job, with the piece of its chunk and the parameter at its start ---- */
#define AX_NEAR 512u                    /* pieces at hand, a set for each of the two generators: the calculation knows a piece by its place */
typedef struct { uint64_t key; double s0; tp3_piece q; } ax_piece;
static ax_piece ax_near[2][AX_NEAR];
static int view_of(const run_t *r);

static int ax_row(void *ctx, int k, tp3g_axis_way *o)
{
    const run_t *r = ctx;
    const int i = r->lo + k;
    const unsigned s = TP3P_RM(i);
    ax_piece *p;
    uint64_t seq, key;
    double d;

    if (k < 0 || i >= hjob.j.n)
        return 0;
    seq = hjob.rowq[s];
    key = ax_key(hjob.j.epoch, seq);
    p = &ax_near[view_of(r)][seq % AX_NEAR];
    if (p->key != key) {
        p->key = 0;
        if (!ax_piece_get(hjob.j.epoch, seq, &p->s0, &p->q))
            return 0;
        p->key = key;
    }
    o->s0 = hjob.j.rows[s].s0;
    o->s1 = hjob.j.rows[s].s1;
    o->q = &p->q;
    d = o->s0 - p->s0;
    o->u0 = p->q.u0 + (d - TP3_S_FRAME * nearbyint(d / TP3_S_FRAME));       /* a row may be some frames further back than its piece as it came (tp3_frame.h); a piece is far shorter than half a frame */
    o->J = hjob.j.rows[s].J;
    o->A = hjob.j.rows[s].A;
    o->vf = ax_feed(s, r->x4s, r->x4vlim);
    o->vp = r->bridge_row ? fmax(o->vf, ax_feed(s, r->parent_scale, r->parent_vlim)) : o->vf;
    return 1;
}

/* how the steps of a run were found, one line when its generator has ended */
static void ax_say(const run_t *r, tp3g_axis *a)
{
    tp3g_axis_counts c;

    tp3g_axis_counters(a, &c);
    if (c.found + c.none > 0)
        fprintf(TP3G_ERR, "tp3_prod: job %llu: limits axis by axis: %ld of %ld parts, %ld steps, the stop behind them simple %ld, braking %ld, along the way %ld, with a smaller step %ld, on the end %ld; the stored stop went on %ld times; %ld refused by the judge; %ld ms without a plan and %ld without a search, for the time\n",
                (unsigned long long)r->sid, ax_job.driven, ax_job.parts, c.found, c.simple, c.brake, c.along, c.less, c.land, c.none, c.judge_refused, c.bound_plan, c.bound_all);
}
