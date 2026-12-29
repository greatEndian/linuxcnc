/* TP3-R11 model: 1-D governor along the path (architecture §B.2, Lemmas 2 and 3).
 * Mirrors math/o2_local_limits.py (exact event checks, local-limit stop fixed point) with one
 * deliberate tightening: a closed-form profile is only built when |a| <= A for the limits it
 * uses (tp3_vel_profile returns -2 otherwise), so no profile formula is evaluated outside its
 * domain. Bounded loops, no allocation, NaN-safe comparisons. */
#include "tp3_governor.h"

tp3_work_t tp3_work;

#define PROF(x) ((void)0)
#define TP3_BISECT_ITERS 80
#define TP3_HORIZON_MARGIN 1e-9     /* mm; stops end at least this far before the horizon end */
/* C5: and at least a few ulp of the horizon end's s (one never-idle program far along the path) */
#define TP3_HMARGIN(send) (dmax(TP3_HORIZON_MARGIN, 4.0 * DBL_EPSILON * fabs(send)))
#ifndef TP3_WARM_CELLS                     /* P2.5b warm-started refine: the bracket's grid (9 bisection steps) */
#define TP3_WARM_CELLS 512             /* P2.5b: a +-2-tick bracket in 512 cells (resolution 4 Ac T / 512) */
#endif
#ifndef TP3_WARM_DELTA_TICKS               /* bracket half-width around the previous target, in ticks of Ac * T */
#define TP3_WARM_DELTA_TICKS 2.0
#endif
#ifndef TP3_REFINE_ITERS                   /* bisection steps for the highest viable target (cost: 2 exact checks each) */
#define TP3_REFINE_ITERS 12    /* P2.5: fewer steps quantize the target (V/2^N) and made random-workload hunting worse than no refine (H23) */
#endif
#ifndef TP3_TICK_BUDGET                    /* P3.10 (H25): work units per tick for the target and the search (checks, */
#define TP3_TICK_BUDGET 1250           /* events, roots, fixed-point steps, regions read). */
#endif                                 /* 1250: the shortest with no late stop on the chips rows; 500 stops long. The model matrix preferred 4000 for hunting. */
#ifndef TP3_WARM_GALLOP                    /* doubling steps away from the previous result before the bisection */
#define TP3_WARM_GALLOP 2
#endif
#define TP3_REACH_ITERS 3              /* look-ahead refinements of a braking candidate's limits per band per tick (hard bound) */
#define TP3_RAMP_ITERS 3               /* ramp-out continuation: lowerings of the |a| its ramp ends at, per attempt (hard bound) */
#define TP3_REACH_KAPPA 2.0            /* .. taken only if the bounded plan lasts at most this many times the window's plan */
#define TP3_LOOK_MARGIN 8.0            /* ticks of travel a cap binds early for the look-ahead target (2 otherwise) */
#ifndef TP3_REFINE_BUDGET                  /* P3.10 (H25): refine candidates per tick, a hard bound. 17 = the search's */
#define TP3_REFINE_BUDGET 17           /* own worst case (5 failed bracket cells, then 12 cold steps); a smaller one cut */
#endif                                 /* the cold steps (H23 again) */

/* P3.10 (H25): the search's work budget. bud_end is armed only while tick2 searches; a primitive that does
 * budgeted work starts only if its smallest cost still fits, else it fails closed (reports "not verified") and
 * marks the tick cut. A cut candidate is a failed candidate and never becomes motion; a started primitive runs
 * to its own bound (one root solve, one fixed-point step), so the overshoot is at most that. Outside the search
 * the budget is disarmed (stops, fallbacks, API checks). Exception, bounded: the ramp-out continuation runs some work
 * with no gate of its own, at most 195 units in a row (ramp_cont, Overshoot). */
#define TP3_BUD_OFF ((unsigned long)-1)
static unsigned long bud_end = TP3_BUD_OFF, bud_units = TP3_TICK_BUDGET;
static int bud_cut;                  /* file scope: one governor tick at a time (one servo thread, one executor) */
#define BUD_REFUSE(k) (tp3_work.units + (k) > bud_end ? (bud_cut = 1) : 0)

unsigned long tp3_governor_set_budget(unsigned long units)
{
    bud_units = units ? units : TP3_TICK_BUDGET;
    return bud_units;
}

static double dmax(double a, double b) { return a > b ? a : b; }
static double dmin(double a, double b) { return a < b ? a : b; }

int tp3_vel_profile(double v, double a, double vt, double A, double J, tp3_profile *out)
{
    if (!out) return -1;
    if (!(tp3_isfinite(v) && tp3_isfinite(a) && tp3_isfinite(vt) && tp3_isfinite(A) && tp3_isfinite(J))) return -1;
    if (!(A > 0.0 && J > 0.0)) return -1;
    if (fabs(a) > A * (1.0 + 1e-12) + 1e-12) return -2;
    double v_a0 = v + a * fabs(a) / (2.0 * J);      /* velocity if a is released to 0 now */
    double scale = dmax(1.0, dmax(fabs(v), fabs(vt)));
    if (fabs(v_a0 - vt) <= 1e-12 * scale) {          /* on the landing curve (Lemma 2 rule) */
        double sa = a > 0.0 ? 1.0 : (a < 0.0 ? -1.0 : 0.0);
        out->j[0] = -sa * J; out->d[0] = fabs(a) / J;
        out->j[1] = 0.0; out->d[1] = 0.0; out->j[2] = 0.0; out->d[2] = 0.0;
        return 0;
    }
    double d = (vt >= v_a0) ? 1.0 : -1.0;
    double vp = d * v, ap = d * a, vtp = d * vt;
    double D = vtp - vp;
    double rhs = D - (2.0 * A * A - ap * ap) / (2.0 * J);
    double apk, t2;
    if (rhs >= 0.0) { apk = A; t2 = rhs / A; }
    else { apk = sqrt(dmax(J * D + ap * ap / 2.0, 0.0)); t2 = 0.0; }
    double t1 = dmax((apk - ap) / J, 0.0), t3 = apk / J;
    out->j[0] = d * J; out->d[0] = t1;
    out->j[1] = 0.0;   out->d[1] = t2;
    out->j[2] = -d * J; out->d[2] = t3;
    return 0;
}

double tp3_profile_duration(const tp3_profile *p)
{
    return p->d[0] + p->d[1] + p->d[2];
}

tp3_state tp3_step(tp3_state x, const tp3_profile *p, double h)
{
    double t = 0.0;
    for (int k = 0; k < 3 && t < h; k++) {
        double dt = dmin(p->d[k], h - t);
        if (dt <= 0.0) continue;
        double j = p->j[k];
        x.s += x.v * dt + x.a * dt * dt / 2.0 + j * dt * dt * dt / 6.0;
        x.v += x.a * dt + j * dt * dt / 2.0;
        x.a += j * dt;
        t += dt;
    }
    if (t < h) {                                     /* hold after the last phase */
        double dt = h - t;
        x.s += x.v * dt + x.a * dt * dt / 2.0;
        x.v += x.a * dt;
    }
    return x;
}

static int region_index(const tp3_env *e, double s)   /* last region with s0 <= s (0 if none); binary search */
{
    if (e->n <= 0 || !(s >= e->r[0].s0)) return 0;
    int lo = 0, hi = e->n - 1;                          /* invariant: r[lo].s0 <= s */
    while (lo < hi) {
        int mid = lo + (hi - lo + 1) / 2;
        if (s >= e->r[mid].s0) lo = mid; else hi = mid - 1;
    }
    return lo;
}

static void min_over(const tp3_env *e, double s0, double s1, double *A, double *J)
{
    int i0 = region_index(e, s0);
    const tp3_region *r = &e->r[i0];
    double mA = r->A, mJ = r->J;
    /* the regions are sorted: those starting inside (s0, s1) follow i0 (P3.10, H25: was a scan of all n per
     * fixed-point step). Strict upper bound: a region starting exactly where a profile ends (v = 0, a = 0 there
     * for a stop) cannot constrain it; including it let an append at the horizon end poison the stop profile's
     * limits (P2.3a FAULT, seed 3 episode 39) */
    for (int i = i0 + 1; i < e->n && e->r[i].s0 < s1; i++) {
        if (e->r[i].s0 > s0) {
            mA = dmin(mA, e->r[i].A);
            mJ = dmin(mJ, e->r[i].J);
        }
        tp3_work.units++;
    }
    *A = mA; *J = mJ;
}

/* sorted, de-duplicated event times in [0, h]; returns count */
/* first time in [0, h] with s(t) >= sb, by bisection over the whole profile (reference method) */
static double cross_bisect(tp3_state x, const tp3_profile *p, double h, double sb)
{
    PROF(tp3_prof_bisect++);
    double lo = 0.0, hi = h;
    for (int it = 0; it < TP3_BISECT_ITERS; it++) {
        tp3_work.roots++; tp3_work.units++;
        double mid = 0.5 * (lo + hi);
        if (tp3_step(x, p, mid).s < sb) lo = mid; else hi = mid;
    }
    return hi;
}

/* P2.5: same result as cross_bisect for a monotone phase, at a fraction of the cost (the bisection was 90 % of
 * the tick). Bracketed Newton on the phase cubic s(tau) = s + v tau + a tau^2/2 + j tau^3/6 over [0, d], then the
 * answer is verified with the reference evaluation tp3_step from x (so s(t) >= sb holds exactly as before) and
 * nudged up by at most a few ulps; anything else falls back to cross_bisect. Bounded: <= 60 + 8 iterations. */
static double cross_phase(tp3_state x, const tp3_profile *p, double h, double sb, double t0, tp3_state q, double j, double d)
{
    double lo = 0.0, hi = d, tau = 0.5 * d;
    double flo = q.s - sb, fhi = q.s + q.v * d + q.a * d * d / 2.0 + j * d * d * d / 6.0 - sb;
    if (fhi > flo) tau = dmin(dmax(-flo / (fhi - flo) * d, 0.0), d);   /* secant start */
    double tol_s = 4.0 * DBL_EPSILON * dmax(fabs(sb), 1.0);   /* s resolution at the boundary */
    for (int it = 0; it < 60; it++) {
        tp3_work.roots++; tp3_work.units++;
        double f = q.s + q.v * tau + q.a * tau * tau / 2.0 + j * tau * tau * tau / 6.0 - sb;
        if (f < 0.0) lo = tau; else hi = tau;
        /* P3.10 (H25): on the boundary to its s resolution. Near the flat end of a stop the time converges only
         * linearly (up to ~55 steps) long after s has; the reference check below still makes s(t) >= sb exact */
        if (f >= 0.0 && f <= tol_s) break;
        double fp = q.v + q.a * tau + j * tau * tau / 2.0;
        double nt = fp > 0.0 ? tau - f / fp : 0.5 * (lo + hi);
        if (!(nt > lo && nt < hi)) nt = 0.5 * (lo + hi);
        if (nt == tau || hi - lo <= 4.0 * DBL_EPSILON * dmax(d, 1e-300)) break;
        tau = nt;
    }
    double t = dmin(t0 + hi, h);
    for (int k = 0; k < 8 && t < h; k++) {          /* close the evaluation discrepancy with the reference */
        tp3_work.roots++; tp3_work.units++;
        tp3_state r = tp3_step(x, p, t);
        if (r.s >= sb) return t;
        double dt = 1.5 * (sb - r.s) / dmax(r.v, 1e-12);
        t = dmin(dmax(t + dt, t + dmax(fabs(t) * DBL_EPSILON, DBL_MIN)), h);   /* >= next double; no libm nextafter in RT */
    }
    if (tp3_step(x, p, t).s >= sb) return t;       /* late by ~ the discrepancy (~1e-13 s): v changes by |a| * that << tol */
    return -1.0;                                     /* the caller falls back to cross_bisect (budgeted there) */
}

/* the highest speed and the largest |a| of a whole profile from x (phase ends, and where a crosses 0) */
static void profile_top(tp3_state x, const tp3_profile *p, double *vtop, double *atop)
{
    double vm = x.v, am = fabs(x.a);
    for (int k = 0; k < 3; k++) {
        double j = p->j[k], d = p->d[k];
        if (j != 0.0) {
            double tau = -x.a / j;
            if (tau > 0.0 && tau < d) vm = dmax(vm, x.v + x.a * tau + 0.5 * j * tau * tau);
        }
        x.v += x.a * d + 0.5 * j * d * d;
        x.a += j * d;
        vm = dmax(vm, x.v);
        am = dmax(am, fabs(x.a));
    }
    *vtop = vm; *atop = am;
}

static int event_times(tp3_state x, const tp3_profile *p, double h, const tp3_env *e, double *ts, double tol)
{
    int n = 0;
    ts[n++] = 0.0; ts[n++] = h;
    double t = 0.0; tp3_state st = x;
    double pt[4], pj[4], pd[4]; tp3_state ps[4]; int np = 0, mono = x.v >= -1e-9;
    for (int k = 0; k < 3 && t < h; k++) {
        double d = dmin(p->d[k], h - t);
        if (d <= 0.0) continue;
        pt[np] = t; ps[np] = st; pj[np] = p->j[k]; pd[np] = d; np++;
        if (p->j[k] != 0.0) {
            double tau = -st.a / p->j[k];
            if (tau > 0.0 && tau < d && n < TP3_MAX_EVENTS) ts[n++] = t + tau;
            if (tau > 0.0 && tau < d && st.v + st.a * tau + p->j[k] * tau * tau / 2.0 < -1e-9) mono = 0;
        }
        tp3_profile one = { { p->j[k], 0.0, 0.0 }, { d, 0.0, 0.0 } };
        st = tp3_step(st, &one, d);
        if (st.v < -1e-9) mono = 0;          /* stop profiles end at v = -1e-15-ish: float noise, not reversal */
        t += d;
        if (n < TP3_MAX_EVENTS) ts[n++] = t;
    }
    if (t < h) {                                     /* hold after the last phase (as tp3_step does) */
        pt[np] = t; ps[np] = st; pj[np] = 0.0; pd[np] = h - t; np++;
        if (st.v + st.a * (h - t) < -1e-9) mono = 0;
    }
    if (!mono) {                                     /* P2.6: early reject, same evaluation and times as the full check */
        for (int i = 0; i < n; i++) if (tp3_step(x, p, dmin(dmax(ts[i], 0.0), h)).v < -tol) return -2;
    }
    double s_lo = x.s, s_hi = tp3_step(x, p, h).s;
    /* P3.10 (H25): a boundary between two regions no part of the profile can violate (V above its top speed, A
     * above its largest |a|) needs no event: every interval around it lies in slack regions, so no check is lost
     * and none becomes stricter. Cuts the events of stops over long runs of alike regions. */
    double vtop, atop;
    profile_top(x, p, &vtop, &atop);
    for (int i = region_index(e, s_lo); i < e->n && n < TP3_MAX_EVENTS; i++) {
        double sb = e->r[i].s0;
        if (sb > s_hi) break;                        /* regions are sorted */
        if (sb > s_lo && i > 0 && vtop <= e->r[i].V + tol && vtop <= e->r[i - 1].V + tol &&
            atop <= e->r[i].A * (1.0 + 1e-12) + 1e-9 && atop <= e->r[i - 1].A * (1.0 + 1e-12) + 1e-9)
            continue;                                /* the complement of the checks' failure tests at the extremes */
        if (BUD_REFUSE(1)) return -1;                /* H25: out of budget, fail closed like a truncated list */
        if (sb > s_lo) {
            double tc = -1.0;
            if (mono) {
                for (int k = 0; k < np; k++) {
                    tp3_state q = ps[k]; double d = pd[k], jj = pj[k];
                    double s_end = q.s + q.v * d + q.a * d * d / 2.0 + jj * d * d * d / 6.0;
                    if (sb <= s_end || k == np - 1) { tc = cross_phase(x, p, h, sb, pt[k], q, jj, d); break; }
                }
            }
            if (tc < 0.0) {                          /* reference bisection: H25 budgets its full cost first */
                if (BUD_REFUSE(TP3_BISECT_ITERS)) return -1;
                tc = cross_bisect(x, p, h, sb);
            }
            ts[n++] = tc;
        }
        if (n >= TP3_MAX_EVENTS && i + 1 < e->n && e->r[i + 1].s0 > s_lo && e->r[i + 1].s0 <= s_hi)
            return -1;                               /* fail closed: an unchecked boundary would skip a V check */
    }
    /* insertion sort (n <= TP3_MAX_EVENTS), clamp, de-duplicate */
    for (int i = 1; i < n; i++) {
        double v = ts[i]; int j = i - 1;
        while (j >= 0 && ts[j] > v) { ts[j + 1] = ts[j]; j--; }
        ts[j + 1] = v;
    }
    int m = 0;
    for (int i = 0; i < n; i++) {
        double v = dmin(dmax(ts[i], 0.0), h);
        if (m == 0 || v != ts[m - 1]) ts[m++] = v;
    }
    return m;
}

int tp3_check_exact(tp3_state x, const tp3_profile *p, double h, const tp3_env *e, double tol)
{
    double ts[TP3_MAX_EVENTS];
    if (BUD_REFUSE(4)) return 0;                     /* H25: out of budget: not verified */
    int n = event_times(x, p, h, e, ts, tol);
    if (n < 0) return 0;                             /* truncated event list (-1) or an event with v < -tol (-2) */
    tp3_work.units += 4 + 3 * (unsigned long)n;
    PROF((tp3_prof_check++, tp3_prof_events += n));
    tp3_work.checks++;
    tp3_work.events += (unsigned long)n;
    for (int i = 0; i < n; i++) {
        tp3_state q = tp3_step(x, p, ts[i]);
        if (!(tp3_isfinite(q.s) && tp3_isfinite(q.v) && tp3_isfinite(q.a))) return 0;
        /* horizon margin errs towards braking (premise P2): a stop must end strictly before s_end so a
         * chunk appended at s_end can never fall inside it. The earlier "+1e-9" slack let a stop end
         * 9e-10 mm past s_end; the next append then poisoned it (P2.3a FAULT, seed 3 episode 39). */
        if (q.v < -tol || q.s > e->s_end - TP3_HMARGIN(e->s_end)) return 0;
        double nb[3]; int m = 0;
        nb[m++] = q.s;
        if (i + 1 < n) nb[m++] = tp3_step(x, p, 0.5 * (ts[i] + ts[i + 1])).s;
        if (i > 0) nb[m++] = tp3_step(x, p, 0.5 * (ts[i - 1] + ts[i])).s;
        for (int k = 0; k < m; k++) {
            const tp3_region *r = &e->r[region_index(e, nb[k])];
            if (q.v > r->V + tol) return 0;
            if (fabs(q.a) > r->A * (1.0 + 1e-12) + 1e-9) return 0;
        }
    }
    return 1;
}

/* highest speed along a profile from x (at a phase end or where a crosses zero inside a phase) */
static double profile_vmax(tp3_state x, const tp3_profile *p)
{
    double vm = x.v;
    for (int i = 0; i < 3; i++) {
        if (p->j[i] != 0.0) {
            double t = -x.a / p->j[i];
            if (t > 0.0 && t < p->d[i]) vm = dmax(vm, x.v + x.a * t + 0.5 * p->j[i] * t * t);
        }
        x.v += x.a * p->d[i] + 0.5 * p->j[i] * p->d[i] * p->d[i];
        x.a += p->j[i] * p->d[i];
        vm = dmax(vm, x.v);
    }
    return vm;
}

/* velocity change to vt ending at a = 0, with the smallest limits over the range it covers (the Lemma 3
 * fixed point; vt = 0 is the local-limit stop). P3: the range starts lo before x.s and ends one tick (Text) of
 * its top speed past its end, for the two ends of a bridge; lo = Text = 0 is the stop as before. */
static int fixed_profile(tp3_state x, const tp3_env *e, double vt, double lo, double Text,
        tp3_profile *out, double *A_used, double *J_used)
{
    const tp3_region *r = &e->r[region_index(e, x.s)];
    double A = r->A, J = r->J;
    for (int it = 0; it < e->n + 2; it++) {
        if (BUD_REFUSE(1)) return -1;                /* H25: out of budget, fail closed */
        PROF(tp3_prof_stop_it++);
        tp3_work.fixed++;
        tp3_work.units += 2;                         /* the profile; min_over counts the regions it reads */
        if (tp3_vel_profile(x.v, x.a, vt, A, J, out) != 0) return -1;
        double s1 = tp3_step(x, out, tp3_profile_duration(out)).s;
        if (Text > 0.0) s1 += profile_vmax(x, out) * Text;
        double mA, mJ;
        min_over(e, x.s - lo, s1, &mA, &mJ);
        double A2 = dmin(A, mA), J2 = dmin(J, mJ);
        if (A2 == A && J2 == J) { if (A_used) *A_used = A; if (J_used) *J_used = J; return 0; }
        A = A2; J = J2;
    }
    /* unreachable: each non-converging iteration admits >= 1 new region, so <= n + 1 iterations suffice;
     * fail closed rather than return limits that may not cover the whole stop (P2.6 audit) */
    (void)A_used; (void)J_used;
    return -1;
}

int tp3_stop_profile(tp3_state x, const tp3_env *e, tp3_profile *out, double *A_used, double *J_used)
{
    return fixed_profile(x, e, 0.0, 0.0, 0.0, out, A_used, J_used);
}

static int at_rest(tp3_state x) { return fabs(x.v) <= 1e-12 && fabs(x.a) <= 1e-12; }

/* the local-limit stop (Lemma 3) from x is a verified continuation; its profile in *p. lo: its limits also
 * cover lo before x.s (P3: the end of a bridge) */
static int viable_single(tp3_state x, const tp3_env *e, double tol, double lo, tp3_profile *p)
{
    if (e->n <= 0) return 0;
    if (!(tp3_isfinite(x.s) && tp3_isfinite(x.v) && tp3_isfinite(x.a))) return 0;
    if (at_rest(x)) {                                 /* rest is trivially safe: holding needs no room */
        p->j[0] = p->j[1] = p->j[2] = 0.0; p->d[0] = p->d[1] = p->d[2] = 0.0;
        return x.s <= e->s_end;
    }
    const tp3_region *r = &e->r[region_index(e, x.s)];
    if (x.v < -tol || fabs(x.a) > r->A * (1.0 + 1e-12) + 1e-9) return 0;
    double A, J;
    if (fixed_profile(x, e, 0.0, lo, 0.0, p, &A, &J) != 0) return 0;
    if (x.a < 0.0 && x.v < x.a * x.a / (2.0 * J) - tol) return 0;
    return tp3_check_exact(x, p, tp3_profile_duration(p), e, tol);
}

/* one cap at s0 binds now if the local-limit profile from x to V needs about the room left before s0 */
static void bind_one(tp3_state x, double A, double J, double s0, double V, double margin, double *cap)
{
    tp3_work.units++;                                /* H25: a region read */
    if (!(V < x.v) || !(V < *cap)) return;
    tp3_profile q;
    tp3_work.units += 2;                             /* a profile and its end */
    if (tp3_vel_profile(x.v, x.a, V, A, J, &q) != 0) return;
    double d = tp3_step(x, &q, tp3_profile_duration(&q)).s - x.s;
    if (s0 - x.s <= d + margin) *cap = V;
}

/* The lowest speed cap ahead that must be met now: a region i ahead with V_i < v whose start is within the
 * distance the local-limit profile from x to V_i needs (plus a margin of two ticks of travel). Braking to a
 * cap at a = 0 can need more room than stopping (jerk-limited, from 50 to 13 takes 3.8 mm, to 0 3.5 mm), so
 * a look-ahead over the stop distance alone starts too late and leaves only the stop to rest. DBL_MAX: none.
 * Regions beyond a generous bound on any such profile's reach are not examined (performance only).
 * soft: also the target-only caps of e (P3.7), for the look-ahead target; never for a continuation. The
 * look-ahead target binds with a margin of TP3_LOOK_MARGIN ticks: while the machine accelerates hard, the room
 * a brake to the cap needs grows by more than two ticks of travel per tick, so with two a cap binds about a tick
 * late and the first plan aimed at it reaches it too fast to enter it moving: a rest at the blend. */
static double binding_cap(tp3_state x, const tp3_env *e, double T, int soft)
{
    const tp3_region *r = &e->r[region_index(e, x.s)];
    double A = r->A, J = r->J, cap = DBL_MAX;
    if (!(A > 0.0 && J > 0.0) || !(x.v > 0.0)) return cap;
    double vmax = x.v + (x.a > 0.0 ? x.a * x.a / (2.0 * J) : 0.0);
    double reach = vmax * ((fabs(x.a) + 2.0 * A) / J + vmax / A) + 2.0 * vmax * T;
    double mg = (soft ? TP3_LOOK_MARGIN : 2.0) * vmax * T;
    for (int i = region_index(e, x.s) + 1; i < e->n && e->r[i].s0 <= x.s + reach; i++)
        bind_one(x, A, J, e->r[i].s0, e->r[i].V, mg, &cap);
    if (soft)
        for (int i = 0; i < e->nsoft && e->soft[i].s0 <= x.s + reach; i++)
            if (e->soft[i].s0 > x.s) bind_one(x, A, J, e->soft[i].s0, e->soft[i].V, mg, &cap);
    return cap;
}

/* P3 (the notes of the project OPEN-POINTS B1). The local-limit stop uses one set of limits, the smallest over
 * everything it covers, so a state braking hard just before a region with a much lower A or J has no such stop
 * although the machine can still brake hard now and ease off before that region. The bridge is that:
 * a velocity change from x to vb ending at a = 0, built with the smallest limits over what it covers (fixed
 * point, as the stop is), then the local-limit stop from its end. Both are checked exactly over their whole
 * duration and each keeps its jerk within the smallest J over what it covers, so the pair is a verified
 * continuation to rest, the tail of which is again one. Targets tried: releasing the acceleration (entering
 * gentler limits while speeding up), the binding cap ahead (the one the governor targets, so the bridge
 * continues its braking), the lowest cap within a local stop's reach, and half of that. */
/* hint: the speed the search that is asking is braking towards (its target), tried as one more bridge target: the
 * ramp-out to the requested speed, then the local-limit stop. Below 0: none (every caller that is not that search). */
/* The smallest A over the reach of the stop from x, found as fixed_profile finds its limits (the reach recomputed with
 * the lowered limits until they settle), except that the profile that measures the reach brakes at no less than |x.a|,
 * so that it exists while |x.a| is above the limit being found. -1: out of budget or no profile. */
static double stop_reach_A(tp3_state x, const tp3_env *e)
{
    const tp3_region *r = &e->r[region_index(e, x.s)];
    double A = r->A, J = r->J;
    for (int it = 0; it < e->n + 2; it++) {
        tp3_profile q;
        double mA, mJ;
        if (BUD_REFUSE(1)) return -1.0;
        tp3_work.units += 2;                         /* a profile and its end; min_over counts the regions it reads */
        if (tp3_vel_profile(x.v, x.a, 0.0, dmax(A, fabs(x.a)), J, &q) != 0) return -1.0;
        min_over(e, x.s, tp3_step(x, &q, tp3_profile_duration(&q)).s, &mA, &mJ);
        if (dmin(A, mA) == A && dmin(J, mJ) == J) return A;
        A = dmin(A, mA); J = dmin(J, mJ);
    }
    return -1.0;
}

/* The ramp-out continuation (the notes of the project, S8). A state braking at |a| above the smallest A of the regions its stop
 * reaches has no stop and no bridge: each is built with one (A, J), the smallest over what it covers, and
 * tp3_vel_profile refuses |a| > A. Yet the machine can go on braking under the limits of where it is and ease |a| down to
 * what those regions allow before it gets there. The continuation is that: one constant-jerk phase (the ramp) from a to
 * -At, then the local-limit stop from its end, kept as a bridge of one phase (two), so every consumer of a continuation
 * is the existing one. The ramp's jerk is the smallest J over what it covers plus one tick of travel past it (the exact
 * check does not look at J: it holds by construction, as in fixed_profile). At starts as the smallest A over the reach
 * of the stop (stop_reach_A) and is lowered to the smallest A over the reach of the stop from the ramp's end, at most
 * TP3_RAMP_ITERS times. The ramp is checked exactly (V, |a| per region, v >= 0, the horizon) and the stop is
 * viable_single's, unchanged. Braking states only: from an accelerating state it would change which speed-ups are taken
 * (the speed-up class, a separate question). Work: gated like any construction (a cut: no continuation), except the
 * ramp's fixed-point loop and the At lowering after the stop from y, which run on after a gate (ramp_cont, Overshoot).
 * S18X root: this single-jerk ramp is ramp_single, ramp_cont's fallback after the split ramp (ramp_split, below); At and
 * the braking-state checks come from ramp_cont. */
static int ramp_single(tp3_state x, const tp3_env *e, double T, double tol, double At, tp3_cont *c)
{
    const tp3_region *r = &e->r[region_index(e, x.s)];
    tp3_profile q;
    for (int it = 0; it < TP3_RAMP_ITERS; it++) {
        if (BUD_REFUSE(4)) return 0;
        double a1 = -At, Jr = r->J, lo = 0.0;
        tp3_profile ramp = { { 0.0, 0.0, 0.0 }, { 0.0, 0.0, 0.0 } };
        tp3_state y = x;
        int fixed = 0;
        for (int k = 0; k < 3 && !fixed; k++) {      /* Jr: the smallest J over the ramp and one tick of travel past it */
            double mA, mJ;
            ramp.j[0] = a1 > x.a ? Jr : -Jr;
            ramp.d[0] = fabs(a1 - x.a) / Jr;
            tp3_work.units += 2;
            y = tp3_step(x, &ramp, ramp.d[0]);
            lo = profile_vmax(x, &ramp) * T;
            min_over(e, x.s, y.s + lo, &mA, &mJ);
            if (mJ >= Jr) fixed = 1;
            else Jr = mJ;
        }
        if (!fixed || !(ramp.d[0] > 0.0) || !(y.v > 0.0)) return 0;
        y.a = a1;                                    /* exact at the end of the ramp */
        if (!tp3_check_exact(x, &ramp, ramp.d[0], e, tol)) return 0;
        if (viable_single(y, e, tol, lo, &c->stop)) {
            c->two = 1; c->bridge = ramp; c->bdur = ramp.d[0]; c->y = y;
            return 1;
        }
        /* the stop from y reaches a region with a lower A: end the ramp there instead */
        double Ay, Jy;
        tp3_work.units += 2;
        if (tp3_vel_profile(y.v, y.a, 0.0, At, Jr, &q) != 0) return 0;
        min_over(e, y.s - lo, tp3_step(y, &q, tp3_profile_duration(&q)).s, &Ay, &Jy);
        if (!(Ay < At)) return 0;                    /* not an A limit: V, J, the horizon or the landing rule */
        At = Ay;
    }
    return 0;
}

/* S18X root (stop-absent): the ramp, from x.a (< -At) to -At, in at most three constant-jerk phases. One jerk for the whole
 * ramp (the smallest J over it and one tick of travel past it) slowed the whole ease whenever its end came within a tick
 * of a region with a lower J, typically the blend it eases for, so the ramp entered that region with |a| above its A
 * although easing at the J of where the machine is would have met it (.01 #0: |a| 194.8 > A 152.5 at the blend
 * start, the notes of the project). Here each phase runs at the smallest J over [its start, its start + lo)
 * (lo: one tick of travel at the ramp's top speed, which is x.v while braking) and is cut where its motion comes within lo
 * of the first region ahead with a lower J that starts before the phase's end + lo (strict, as min_over); the next phase
 * takes that J. So no tick that runs a phase's jerk touches a region with a lower J: the tick rule of fixed_profile's lo
 * and Text, kept per phase. No look-back after a cut: the ticks start at x.s, and every region from x.s to a cut has a J
 * at least the cut phase's, above the next phase's. Without a lower J within a tick of the ramp this is the single phase.
 * Returns the ramp's duration (> 0), its end in *y (a = -At exactly) and its last phase's J in *Jl; -1: a fourth phase
 * would be needed, no cut point, v <= 0, or out of budget. Work: 2 units per phase, 1 per region read, a cut's root solve
 * (cross_phase, else the budgeted reference bisection, as event_times). Gated: each phase, each region read of the cut
 * scan, the bisection. Not gated here: the first min_over (ramp_split's gate precedes it) and, after a cut, cross_phase
 * and the next min_over (ramp_cont, Overshoot). */
static double split_ramp(tp3_state x, const tp3_env *e, double T, double At, tp3_profile *ramp, tp3_state *y, double *Jl)
{
    double lo = x.v * T, dur = 0.0, mA, J;
    tp3_state q = x;
    for (int k = 0; k < 3; k++) { ramp->j[k] = 0.0; ramp->d[k] = 0.0; }
    min_over(e, q.s, q.s + lo, &mA, &J);
    for (int ph = 0; ph < 3; ph++) {
        if (BUD_REFUSE(2)) return -1.0;
        tp3_work.units += 2;                         /* the phase and its end */
        double d = (-q.a - At) / J;
        if (!(d > 0.0)) return -1.0;
        tp3_profile one = { { J, 0.0, 0.0 }, { d, 0.0, 0.0 } };
        tp3_state ye = tp3_step(q, &one, d);
        if (!(ye.v > 0.0)) return -1.0;              /* v would reach 0 before the ramp ends */
        int cut = -1;
        for (int i = region_index(e, q.s) + 1; i < e->n && e->r[i].s0 < ye.s + lo; i++) {
            if (BUD_REFUSE(1)) return -1.0;
            tp3_work.units++;                        /* a region read */
            if (e->r[i].s0 > q.s && e->r[i].J < J) { cut = i; break; }
        }
        if (cut < 0) {                               /* the last phase: no lower J within a tick of its motion */
            ramp->j[ph] = J; ramp->d[ph] = d; dur += d;
            *y = tp3_step(x, ramp, dur);
            if (!(y->v > 0.0)) return -1.0;
            y->a = -At;                              /* exact at the end of the ramp */
            *Jl = J;
            return dur;
        }
        double sb = e->r[cut].s0 - lo, tc = cross_phase(q, &one, d, sb, 0.0, q, J, d);
        if (tc < 0.0) {                              /* as event_times: the reference bisection, budgeted first */
            if (BUD_REFUSE(TP3_BISECT_ITERS)) return -1.0;
            tc = cross_bisect(q, &one, d, sb);
        }
        if (!(tc > 0.0 && tc < d)) return -1.0;
        ramp->j[ph] = J; ramp->d[ph] = tc; dur += tc;
        q = tp3_step(x, ramp, dur);
        double J2;
        min_over(e, q.s, q.s + lo, &mA, &J2);
        J = dmin(J2, e->r[cut].J);
    }
    return -1.0;                                     /* a fourth phase would be needed */
}

/* ramp_cont's first try: the ramp-out continuation with the split ramp, At lowered as in ramp_single */
static int ramp_split(tp3_state x, const tp3_env *e, double T, double tol, double At, tp3_cont *c)
{
    tp3_profile q;
    double lo = x.v * T;                             /* lo: one tick of travel at the ramp's top speed (x.v, braking) */
    for (int it = 0; it < TP3_RAMP_ITERS; it++) {
        if (BUD_REFUSE(4)) return 0;
        tp3_profile ramp = { { 0.0, 0.0, 0.0 }, { 0.0, 0.0, 0.0 } };
        tp3_state y = x;
        double Jr = 0.0, dur = split_ramp(x, e, T, At, &ramp, &y, &Jr);
        if (!(dur > 0.0)) return 0;
        if (!tp3_check_exact(x, &ramp, dur, e, tol)) return 0;
        if (viable_single(y, e, tol, lo, &c->stop)) {
            c->two = 1; c->bridge = ramp; c->bdur = dur; c->y = y;
            return 1;
        }
        /* the stop from y reaches a region with a lower A: end the ramp there instead */
        double Ay, Jy;
        tp3_work.units += 2;
        if (tp3_vel_profile(y.v, y.a, 0.0, At, Jr, &q) != 0) return 0;
        min_over(e, y.s - lo, tp3_step(y, &q, tp3_profile_duration(&q)).s, &Ay, &Jy);
        if (!(Ay < At)) return 0;                    /* not an A limit: V, J, the horizon or the landing rule */
        At = Ay;
    }
    return 0;
}

/* The ramp-out continuation (S18X root): the split ramp first and, when it certifies nothing, the single-jerk ramp
 * (ramp_single, the base's code, unchanged) from the same At. So every state the single ramp alone certified is still
 * certified, by the split ramp or by the single ramp's own continuation (the split alone lost some),
 * budget permitting: the split's work is spent first. At: the smallest A over the reach of the stop, computed once.
 * Overshoot: the budget header lets a started primitive run to its own bound; these stretches run with
 * no gate of their own (counted in tp3_work.units, not stopped). ramp_single: its fixed-point loop, 3 rounds of 2 units
 * and one min_over (at most TP3_MAX_REGIONS - 1 = 63 regions read), 195 units after its BUD_REFUSE(4), as in the base.
 * split_ramp: the first min_over (63) after ramp_split's BUD_REFUSE(4); after a cut, cross_phase (60 + 8 = 68 units)
 * and the next min_over (63), 131 units after the cut scan's last region-read gate. Both loops: the At lowering after
 * the stop from y fails, 2 units and one min_over (65). The longest is 195 units, the base's own. Every loop is
 * bounded, and a gate follows each stretch before any success, so a candidate that ran past the budget fails closed. */
static int ramp_cont(tp3_state x, const tp3_env *e, double T, double tol, tp3_cont *c)
{
    if (!(x.a < 0.0)) return 0;
    double At = stop_reach_A(x, e);
    if (!(At > 0.0) || !(fabs(x.a) > At)) return 0; /* a stop or bridge can be built: not the case this is for */
    return ramp_split(x, e, T, tol, At, c) || ramp_single(x, e, T, tol, At, c);
}

/* ramp: also try the ramp-out continuation when no bridge target works (the budgeted search only; the unbudgeted
 * stop path and the public checks do not) */
static int bridge_h(tp3_state x, const tp3_env *e, double T, double tol, double hint, int ramp, tp3_cont *c)
{
    if (e->n <= 0 || !(tp3_isfinite(x.s) && tp3_isfinite(x.v) && tp3_isfinite(x.a)) || at_rest(x)) return 0;
    const tp3_region *r = &e->r[region_index(e, x.s)];
    if (x.v < -tol || fabs(x.a) > r->A * (1.0 + 1e-12) + 1e-9) return 0;
    double cand[5]; int nc = 0;
    double vrel = x.v + x.a * fabs(x.a) / (2.0 * r->J);  /* release the acceleration with the local jerk */
    if (vrel >= 0.0) cand[nc++] = vrel;
    double vb = binding_cap(x, e, T, 0);
    if (vb < x.v) cand[nc++] = vb;
    tp3_profile q;
    if (tp3_vel_profile(x.v, x.a, 0.0, r->A, r->J, &q) == 0) {
        double reach = tp3_step(x, &q, tp3_profile_duration(&q)).s, vl = DBL_MAX;
        for (int i = 0; i < e->n; i++)
            if (e->r[i].s0 > x.s && e->r[i].s0 <= reach) vl = dmin(vl, e->r[i].V);
        if (vl < x.v && vl != vb) cand[nc++] = vl;
        if (vl < x.v) cand[nc++] = 0.5 * vl;
    }
    if (hint >= 0.0 && hint < x.v - 1e-9) cand[nc++] = hint;
    for (int k = 0; k < nc; k++) {
        double A, J;
        tp3_work.bridges++;
        if (fixed_profile(x, e, cand[k], 0.0, T, &c->bridge, &A, &J) != 0) continue;
        double d = tp3_profile_duration(&c->bridge);
        if (!(d > 0.0)) continue;                      /* no bridge: the local-limit stop was already tried */
        if (!tp3_check_exact(x, &c->bridge, d, e, tol)) continue;
        tp3_state yy = tp3_step(x, &c->bridge, d);
        yy.a = 0.0;                                    /* exact at the end of a velocity change */
        if (!viable_single(yy, e, tol, profile_vmax(x, &c->bridge) * T, &c->stop)) continue;
        c->two = 1; c->bdur = d; c->y = yy;
        return 1;
    }
    if (ramp) {
        tp3_work.bridges++;
        return ramp_cont(x, e, T, tol, c);
    }
    return 0;
}

int tp3_bridge(tp3_state x, const tp3_env *e, double T, double tol, tp3_cont *c)
{
    return bridge_h(x, e, T, tol, -1.0, 0, c);
}

/* P3.10 (H25): no continuation can stop before the horizon end. Every continuation decelerates within the limits
 * of where it is, all at most the largest A and J from x.s to the end; the time-optimal stop under those largest
 * limits is also the shortest stop, so if even it ends past the horizon, no bridge can help either. */
static int surely_unviable(tp3_state x, const tp3_env *e)
{
    if (at_rest(x) || !(x.v >= 0.0)) return 0;
    double Amax = 0.0, Jmax = 0.0;
    for (int i = region_index(e, x.s); i < e->n && e->r[i].s0 < e->s_end; i++) {
        Amax = dmax(Amax, e->r[i].A);
        Jmax = dmax(Jmax, e->r[i].J);
        tp3_work.units++;                            /* H25: a region read */
    }
    tp3_profile q;
    if (!(Amax > 0.0 && Jmax > 0.0) || tp3_vel_profile(x.v, x.a, 0.0, Amax, Jmax, &q) != 0) return 0;
    return tp3_step(x, &q, tp3_profile_duration(&q)).s > e->s_end - TP3_HMARGIN(e->s_end);
}

static int viable_cont(tp3_state x, const tp3_env *e, double T, double tol, double hint, int ramp, tp3_cont *c)
{
    if (viable_single(x, e, tol, 0.0, &c->stop)) { c->two = 0; return 1; }
    if (surely_unviable(x, e)) return 0;             /* only after the single stop failed: off the common path */
    return bridge_h(x, e, T, tol, hint, ramp, c);
}


static int same_state(tp3_state a, tp3_state b) { return a.s == b.s && a.v == b.v && a.a == b.a; }

int tp3_gov_has_pending(const tp3_gov *g, tp3_state x) { return g && g->pend_valid && same_state(g->pend_x, x); }

int tp3_gov_stop_end(const tp3_gov *g, tp3_state x, double *s_end)
{
    if (!g || !s_end) return 0;
    if (at_rest(x)) { *s_end = x.s; return 1; }
    if (g->brake_active) {
        *s_end = tp3_step(g->two ? g->y : g->origin, &g->stop, tp3_profile_duration(&g->stop)).s;
        return 1;
    }
    if (tp3_gov_has_pending(g, x)) {
        *s_end = tp3_step(g->pend.two ? g->pend.y : x, &g->pend.stop, tp3_profile_duration(&g->pend.stop)).s;
        return 1;
    }
    return 0;
}

static void set_pending(tp3_gov *g, tp3_state x, const tp3_cont *c)
{
    if (!g) return;
    g->pend_valid = 1;                               /* P3.10 (H25): single stops too, for the O(1) exhaustion path */
    g->pend_x = x; g->pend = *c;
    if (!c->two) {                                   /* a single stop (viable_cont) leaves bridge, bdur and y unwritten: the copy above carries stack garbage into the persistent state. Never read while two = 0; defined here so a state dump does not depend on the build */
        g->pend.bdur = 0.0;
        g->pend.y.s = 0.0; g->pend.y.v = 0.0; g->pend.y.a = 0.0;
        for (int i = 0; i < 3; i++) { g->pend.bridge.j[i] = 0.0; g->pend.bridge.d[i] = 0.0; }
    }
}

/* one refine candidate: jerk-limited change towards target mid over one tick, fully verified */
static int try_target(tp3_state s0, double mid, double Ac, double Jc, double guess, const tp3_env *e, double T, double hint,
        tp3_profile *c, tp3_cont *cc)
{
    tp3_work.cands++;
    if (tp3_vel_profile(s0.v, s0.a, mid, Ac, Jc, c) != 0) return 0;
    tp3_state nx = tp3_step(s0, c, T);
    return nx.s <= guess && tp3_check_exact(s0, c, T, e, 1e-9) && viable_cont(nx, e, T, 1e-9, hint, 1, cc);
}

/* the refine's search: every candidate fully verified by try_target; best is the highest one verified (-1: none) */
typedef struct { tp3_state s0; double Ac, Jc, guess, T, hint, h0, l0, w; const tp3_env *e; int left; double best;
                 tp3_profile bestp; tp3_cont bestc; } tp3_search;

static int try_cand(tp3_search *S, double mid)
{
    tp3_profile c; tp3_cont cc;
    S->left--;
    if (!try_target(S->s0, mid, S->Ac, S->Jc, S->guess, S->e, S->T, S->hint, &c, &cc)) return 0;
    if (mid > S->best) { S->best = mid; S->bestp = c; S->bestc = cc; }
    return 1;
}

/* grid point k of the bracket, tried within the budget (an untried point counts as failed: the result is then
 * a lower verified point) */
static int cell(tp3_search *S, int k)
{
    if (S->left <= 0 || BUD_REFUSE(4)) return 0;
    return try_cand(S, k == TP3_WARM_CELLS ? S->h0 : S->l0 + k * S->w);
}

/* P2.5b warm search, P3.10 (H25) order. The result is the highest verified point of P2.5b's grid over the bracket
 * [l0, h0] = p -+ 2 Ac T around the previous tick's result p, else a cold bisection over [0, l0] as before.
 * P2.5b found it by bisection from the bracket's ends (h0, l0, then 9 steps: 11 candidates every tick where the
 * verified-stop horizon binds, as in dense CAM code). There the result moves smoothly, by a few cells per tick,
 * so the cells at the extrapolated result e = p + (p - the result before) are tried first: e + 1 cell, then e
 * (two candidates when the result keeps its pace), then up to two doubling steps away from e, then the
 * bisection; when rising, the bracket's top after e + 1 (a released constraint). For a verdict monotone in the
 * target (a higher target never viable where a lower one is not) the result is the same grid point; every
 * candidate is verified either way, so where it is not monotone the result differs only in which verified
 * target is taken. At most 14 candidates in the bracket, 17 with the cold steps (TP3_REFINE_BUDGET). tried: the
 * full target was tried this tick and failed. */
static void refine_search(tp3_search *S, const tp3_gov *g, double target, int tried)
{
    double hi = target;
    if (g && g->ref_valid) {
        double p = dmin(g->ref_prev, target), d = TP3_WARM_DELTA_TICKS * S->Ac * S->T;
        const int N = TP3_WARM_CELLS;
        S->h0 = dmin(target, p + d); S->l0 = dmax(0.0, p - d); S->w = (S->h0 - S->l0) / N;
        hi = S->l0;                                   /* nothing verified in the bracket: cold below it */
        if (S->w > 0.0) {
            double ek = (p + g->ref_rate - S->l0) / S->w + 0.5;
            int kp = !(ek > 0.0) ? 0 : ek >= N ? N : (int)ek, klo = -1, khi = N + 1;   /* khi: lowest failed */
            if (tried && S->h0 == target) khi = N;    /* the bracket's top is the target, which failed */
            if (kp + 1 < khi) {                       /* one cell up; then, rising, the top (a released constraint) */
                if (cell(S, kp + 1)) {
                    klo = kp + 1;
                    if (g->ref_rate >= 0.0 && klo < N && N < khi) { if (cell(S, N)) klo = N; else khi = N; }
                } else khi = kp + 1;
            }
            if (klo < 0 && kp < khi) { if (cell(S, kp)) klo = kp; else khi = kp; }
            for (int n = 0, st = 1; klo < 0 && n < TP3_WARM_GALLOP && khi - st > 0; n++, st *= 2) {
                if (cell(S, khi - st)) klo = khi - st; else khi -= st;
            }
            if (klo < 0 && khi > 0) { if (cell(S, 0)) klo = 0; else khi = 0; }
            if (klo > kp)
                for (int n = 0, st = 2; n < TP3_WARM_GALLOP && klo + st < khi; n++, st *= 2) {
                    if (cell(S, klo + st)) klo += st; else { khi = klo + st; break; }
                }
            if (klo >= 0) {
                while (khi - klo > 1 && S->left > 0 && !bud_cut) {
                    int k = klo + (khi - klo) / 2;
                    if (cell(S, k)) klo = k; else khi = k;
                }
                return;
            }
        }
        if (!(hi > 0.0)) return;                      /* nothing verified down to 0 */
    }
    double lo = 0.0;                                  /* cold: P2.5 bisection over [0, hi] */
    for (int it = 0; it < TP3_REFINE_ITERS && S->left > 0 && !BUD_REFUSE(4); it++) {
        double mid = 0.5 * (lo + hi);
            if (try_cand(S, mid)) lo = mid; else hi = mid;
    }
}

#ifndef TP3_FLOOR_SAFE
#define TP3_FLOOR_SAFE 0.5          /* fraction of every closed-form bound the rest floor probe uses */
#endif
/* F6: FLOOR-CHECK.md F4 (travel <= L / 2, "inside the prefix") needs 0 < SAFE <= 1; a -D override outside it does not build */
_Static_assert(TP3_FLOOR_SAFE > 0.0 && TP3_FLOOR_SAFE <= 1.0, "TP3_FLOOR_SAFE must be in (0, 1]");
#define TP3_FLOOR_VMAX 2.0          /* machine units/s: nx.s <= guess = s0 + 3 T + 1e-6 at rest allows 3 */
#define TP3_FLOOR_MIN_STEP 1e-9     /* machine units: smallest tick travel the probe may command (plus 16 ulp of s0) */

/* the speed of the floor probe, 0 if there is none. A first move from rest in the class "one tick candidate, then the
 * single local-limit stop": over the prefixes of the remaining horizon (regions from the one holding s0 up to, not including,
 * region k; length L_k) with the prefix minima Am, Jm, Vm, v_k = SAFE * min(VMAX, target, Vm, Ac^2/Jc, Jc T^2/4, Am^2/Jm,
 * Jm T^2/4, L_k / (1.5 T)); the result is the largest v_k. Each v_k keeps ramp + cruise + stop (<= 1.5 v_k T) inside
 * [s0, s0 + L_k / 2] under the prefix's limits (FLOOR-CHECK.md). It decides liveness only: the candidate still goes through
 * try_target. At most TP3_MAX_REGIONS + 1 passes, no sqrt, no libm; the divisors T, Jc, Jm are guarded > 0. */
static double rest_floor_speed(const tp3_search *S, double target)
{
    const tp3_env *e = S->e;
    const double T = S->T, s0 = S->s0.s;
    if (!(S->Ac > 0.0 && S->Jc > 0.0 && T > 0.0 && e->n > 0)) return 0.0;
    int k = region_index(e, s0);
    double Am = e->r[k].A, Jm = e->r[k].J, Vm = e->r[k].V;
    const double se = e->s_end - TP3_HMARGIN(e->s_end);
    const double vc = dmin(dmin(TP3_FLOOR_VMAX, target), dmin(S->Ac * S->Ac / S->Jc, S->Jc * T * T * 0.25));
    double best = 0.0;
    tp3_work.units++;
    for (k++;; k++) {                                   /* k reaches e->n (or the horizon end) and then `last` ends it */
        int last = !(k < e->n && e->r[k].s0 < se);
        double L = (last ? se : e->r[k].s0) - s0;
        if (L > 0.0 && Am > 0.0 && Jm > 0.0 && Vm > 0.0) {
            double v = dmin(dmin(vc, Vm), dmin(dmin(Am * Am / Jm, Jm * T * T * 0.25), L / (1.5 * T)));
            v *= TP3_FLOOR_SAFE;
            if (v > best) best = v;                     /* a NaN v is not taken (the comparison is false). dmin is NOT NaN-propagating: it drops a NaN
                                                         * in its FIRST argument, so a NaN input is not caught here: the inputs are validated (finite,
                                                         * > 0) before this loop and try_target re-verifies the candidate */
        }
        if (last) break;
        Am = dmin(Am, e->r[k].A); Jm = dmin(Jm, e->r[k].J); Vm = dmin(Vm, e->r[k].V);
        tp3_work.units++;
    }
    return best * T >= TP3_FLOOR_MIN_STEP + 16.0 * DBL_EPSILON * fabs(s0) ? best : 0.0;
}

/* last resort at rest: one more candidate, verified like every other (try_target). Not counted in S->left (budget 17 stays
 * the search's own worst case); under the tick budget: refused when it does not fit, then the tick holds as before (visible via
 * budget_out). */
static void rest_floor(tp3_search *S, double target)
{
    if (BUD_REFUSE(S->e->n + 1 + 40)) return;           /* the scan (n + 1 units) and one candidate (~35 units in the model) */
    double v = rest_floor_speed(S, target);
    if (!(v > 0.0)) return;
    tp3_profile c; tp3_cont cc;
    if (try_target(S->s0, v, S->Ac, S->Jc, S->guess, S->e, S->T, S->hint, &c, &cc) && v > S->best) {
        S->best = v; S->bestp = c; S->bestc = cc;
    }
}

/* sample a committed stop one tick further; at its end, the exact analytic end state (v = a = 0). A committed
 * two-segment continuation (P3) runs its bridge from origin, then its stop from y. */
static void sample_committed(tp3_gov *g, tp3_state *x)
{
    if (g->two && g->t < g->bdur) { *x = tp3_step(g->origin, &g->bridge, g->t); return; }
    double t = g->two ? g->t - g->bdur : g->t;
    *x = tp3_step(g->two ? g->y : g->origin, &g->stop, t);
    if (t >= tp3_profile_duration(&g->stop)) { x->v = 0.0; x->a = 0.0; g->brake_active = 0; }
}

static void continue_stop(tp3_gov *g, tp3_state *x, double T)
{
    g->t += T;
    sample_committed(g, x);
}

/* Bounded-authority candidate. The one-tick candidate takes (A, J) from a ~3-tick window, so
 * near a region with a lower A or J the profile it builds cannot be followed: its |a| grows past the lower A (or its ramp-out
 * needs more J than the region has) while that region is still outside the window; from such a state no continuation built
 * with one set of limits exists (tp3_vel_profile's |a| <= A domain, the exact check at the region) and the governor brakes
 * hard, a dip below the target. Here a braking candidate's limits are the smallest over the reach of the profile they build
 * (the profile to the target, plus one tick of travel at the target speed): recomputed with the lowered limits, at most
 * TP3_REACH_ITERS times, each region read once (the reach only grows as the limits fall). A is never below the present |a|
 * (the profile stays buildable; that can exceed the window's A, which the exact check then refuses), J never above the
 * window's. Only which candidate is proposed
 * changes: every exact check is as before. Returns 1 and lowers *pA, *pJ, or 0 and leaves them (not braking, no lower
 * limit, out of budget, or ehi: see below). Speed-ups are not bounded: bounding them costs time and adds stops on the W18
 * fixtures (w28/ROUND3.md).
 * ehi is band 2's limits when this is a band-1 search, else 0. A lower requested target alone does not permit changing
 * bands: if the profile's top speed is above a band-1 region's V in the reach, the state needs band 2 there, band-1 limits
 * are not the ones that hold, and nothing is changed (the window's candidate).
 * Work: at most 2 units per iteration (a profile and its end) and 1 per region read, all budget-gated (BUD_REFUSE), so
 * at most 3 * 2 + e->n units per search and never past the tick's budget. */
static int reach_limits(tp3_state s0, const tp3_env *e, const tp3_env *ehi, double target, double T, double *pA, double *pJ)
{
    double A = *pA, J = *pJ, a0 = fabs(s0.a), mA = A, mJ = J;
    if (!(target < s0.v - 1e-9)) return 0;           /* braking only: the trap is a brake that comes too late */
    int i = region_index(e, s0.s) + 1, changed = 0;
    for (int it = 0; it < TP3_REACH_ITERS; it++) {
        tp3_profile p;
        if (BUD_REFUSE(2)) break;
        tp3_work.units += 2;                         /* a profile and its end */
        if (tp3_vel_profile(s0.v, s0.a, target, A, J, &p) != 0) break;
        double vtop = profile_vmax(s0, &p);
        /* a region counts when the profile is still changing speed a full tick of travel (at the target speed) inside it: a
         * profile that ends (a = 0) at a region's start, the late brake to its cap, needs none of its authority */
        double s1 = tp3_step(s0, &p, tp3_profile_duration(&p)).s - dmax(target, 0.0) * T;
        for (; i < e->n && e->r[i].s0 < s1; i++) {   /* regions are sorted; each is read once */
            if (BUD_REFUSE(1)) return 0;             /* out of budget: nothing more can be verified this tick */
            tp3_work.units++;
            if (!(e->r[i].s0 > s0.s)) continue;
            if (ehi && vtop > e->r[i].V + 1e-9) return 0;   /* the state needs band 2 there */
            mA = dmin(mA, e->r[i].A); mJ = dmin(mJ, e->r[i].J);
        }
        double A2 = dmax(dmin(A, mA), a0), J2 = dmin(J, mJ);
        if (!(A2 < A || J2 < J)) break;
        A = A2; J = J2; changed = 1;
    }
    if (changed) { *pA = A; *pJ = J; }
    return changed;
}

/* D1 (B5): the result of one band's search: the highest verified advance, not yet committed */
typedef struct { int found, refined; double target, best, Ac, Jc; tp3_state nx; tp3_cont cc; } tp3_go;

/* the target and the search in one band (limits e): the full target, else the refine. Reads g, commits nothing. */
static int go_search(const tp3_gov *g, tp3_state s0, double vt, const tp3_env *e, const tp3_env *ehi, double T,
                     tp3_go *out)
{
    double guess = s0.s + dmax(s0.v, 1.0) * T * 3.0 + 1e-6;
    double Ac, Jc;
    min_over(e, s0.s, guess, &Ac, &Jc);
    double Vhere = e->r[region_index(e, s0.s)].V;
    /* P2.3a: target the lowest ceiling within the current stopping distance (plus one tick of travel)
     * instead of the ceiling at s, so small dips ahead do not cause accelerate-then-brake cycles.
     * A target change only; every check below is unchanged, so the invariant is unaffected. */
    {
        tp3_profile sp; double As, Js;
        double dl = dmax(s0.v, 0.0) * T;
        if (tp3_stop_profile(s0, e, &sp, &As, &Js) == 0) dl += tp3_step(s0, &sp, tp3_profile_duration(&sp)).s - s0.s;
        for (int i = 0; i < e->n; i++)
            if (e->r[i].s0 > s0.s && e->r[i].s0 <= s0.s + dl) Vhere = dmin(Vhere, e->r[i].V);
        for (int i = 0; i < e->nsoft; i++)       /* P3.7: the programmed feed ahead (target only) */
            if (e->soft[i].s0 > s0.s && e->soft[i].s0 <= s0.s + dl) Vhere = dmin(Vhere, e->soft[i].V);
        tp3_work.units += (unsigned long)(e->n + e->nsoft) / 4;   /* H25: two plain scans */
        Vhere = dmin(Vhere, binding_cap(s0, e, T, 1));  /* P3: caps whose braking distance is running out */
    }
    double target = dmin(vt, Vhere);
    if (!(target >= 0.0)) target = 0.0;              /* also guards a NaN ceiling (rejected upstream) */
    /* bounded authority (see reach_limits): the candidate is built with the limits the profile's own reach allows, unless that
     * plan takes more than TP3_REACH_KAPPA times the window's (a collapse, like a cusp blend's tiny A, is not taken) */
    const double Ac_win = Ac, Jc_win = Jc;
    int bounded = 0;
    /* C8: an operator stop (target 0: pause, feed hold, abort, override 0) brakes with the limits of where the
     * machine is -- the window's acceleration and jerk -- and the verified continuations (the single stop, a bridge, the
     * ramp-out) ease it before a region with lower limits, so the stop follows the limits along the path instead of the
     * smallest over its whole reach (Lemma 3's single law, up to 1.33 x the shortest stop on alternating limits). The
     * bounded candidate is the second try. Braking to a cap above 0 keeps bounded authority first (the dip it prevents). */
    int opstop = target == 0.0;
    if (!opstop) {
        double A2 = Ac, J2 = Jc;
        tp3_profile pw, pb;
        if (reach_limits(s0, e, ehi, target, T, &A2, &J2) && tp3_vel_profile(s0.v, s0.a, target, Ac, Jc, &pw) == 0 &&
            tp3_vel_profile(s0.v, s0.a, target, A2, J2, &pb) == 0 &&
            tp3_profile_duration(&pb) <= TP3_REACH_KAPPA * tp3_profile_duration(&pw) + 1e-12) {
            Ac = A2; Jc = J2; bounded = 1;
        }
    }
    /* a window A below the present |a| (a lower-A region within three ticks of travel) makes tp3_vel_profile refuse
     * every candidate (|a| > A, rc -2), and the tick fell to the stop: an unplanned rest, although the ramp-out continuation
     * could ease |a| down before that region. While braking, build the candidates with A = |a|: no such profile exceeds the
     * present |a|, and the checks below are unchanged (check_exact refuses |a| above the A of any region it reaches,
     * viable_cont certifies the end state), so only ticks on which every candidate was rc -2 can differ. */
    if (!opstop && s0.a < 0.0 && fabs(s0.a) > Ac * (1.0 + 1e-12) + 1e-12) {
        Ac = fabs(s0.a);
        tp3_work.fb_hits++;                          /* published as tp3mod.fb-hits */
    }
    out->found = 0; out->target = target; out->Ac = Ac; out->Jc = Jc;
    tp3_profile cand;
    int tried = 0;
    if (tp3_vel_profile(s0.v, s0.a, target, Ac, Jc, &cand) == 0) {
        tp3_state nx = tp3_step(s0, &cand, T);
        tried = 1;
        if (nx.s <= guess && tp3_check_exact(s0, &cand, T, e, 1e-9) && viable_cont(nx, e, T, 1e-9, target, 1, &out->cc)) {
            out->found = 1; out->refined = 0; out->best = target; out->nx = nx;
            return 1;
        }
    }
    if (bounded) {
        /* the bounded candidate was not verified: the window's candidate, exactly the one without bounding, before any refine
         * (a bounded candidate must never make a tick worse than that), and the refine runs with the window's limits */
        tp3_profile cw;
        if (tp3_vel_profile(s0.v, s0.a, target, Ac_win, Jc_win, &cw) == 0) {
            tp3_state nx = tp3_step(s0, &cw, T);
            if (nx.s <= guess && tp3_check_exact(s0, &cw, T, e, 1e-9) && viable_cont(nx, e, T, 1e-9, target, 1, &out->cc)) {
                out->found = 1; out->refined = 0; out->best = target; out->nx = nx; out->Ac = Ac_win; out->Jc = Jc_win;
                return 1;
            }
        }
        Ac = Ac_win; Jc = Jc_win;
    } else if (opstop) {
        /* C8: the window's stop was not verified: the bounded one (the smallest limits over its reach), as before C8 */
        double A2 = Ac_win, J2 = Jc_win;
        tp3_profile pb;
        if (reach_limits(s0, e, ehi, target, T, &A2, &J2) && tp3_vel_profile(s0.v, s0.a, target, A2, J2, &pb) == 0) {
            tp3_state nx = tp3_step(s0, &pb, T);
            if (nx.s <= guess && tp3_check_exact(s0, &pb, T, e, 1e-9) && viable_cont(nx, e, T, 1e-9, target, 1, &out->cc)) {
                out->found = 1; out->refined = 0; out->best = target; out->nx = nx; out->Ac = A2; out->Jc = J2;
                return 1;
            }
        }
    }
    /* P2.3a: the highest viable target below the target (refine_search); smooth approach to the binding
     * constraint instead of alternating go / full stop */
    {
        tp3_search S;
        S.s0 = s0; S.Ac = Ac; S.Jc = Jc; S.guess = guess; S.T = T; S.hint = target; S.h0 = target; S.l0 = S.w = 0.0; S.e = e;
        S.left = TP3_REFINE_BUDGET; S.best = -1.0;
        PROF(tp3_prof_refine++);
        refine_search(&S, g, target, tried);
        if (S.best <= 0.0 && target > 0.0 && at_rest(s0)) rest_floor(&S, target);
        if (S.best >= 0.0) {
            out->found = 1; out->refined = 1; out->best = S.best; out->nx = tp3_step(s0, &S.bestp, T);
            out->cc = S.bestc;
            return 1;
        }
    }
    return 0;
}

/* C8 (START gate): the admission test of a GO advance, before go_commit. The FAULT stop law (tp3_governor_fallback_stop) brakes from the state
 * the advance makes with tp3_stop_profile(nx, efault); the advance is admitted only if that profile is built and its end s is at or before
 * efault->s_end - TP3_HMARGIN(s_end), the horizon check_exact applies to every committed stop (so, with s_end = V, a fault stop never ends beyond
 * V). A non-finite s_end or end fails (the compare is false). A state at rest passes if it is within s_end (viable_single's rule at rest; its
 * stop has zero length and the state does not move: K1). The build runs inside the tick's budget (bud_end still armed here; go_commit disarms
 * it): its own cut is told apart from a failed build by *cut (bud_cut is saved, cleared for the build and restored with the build's cut or-ed in,
 * so the caller's later `out` test sees it too). BOUND: one fixed_profile (<= n + 2 iterations, each budget-gated). Returns 1 admitted, 0 refused. */
static int go_admit(tp3_state nx, const tp3_env *ef, int *cut)
{
    tp3_profile stop; double Au, Ju;
    int c0 = bud_cut;
    bud_cut = 0;
    int rc = tp3_stop_profile(nx, ef, &stop, &Au, &Ju);
    *cut = bud_cut;
    bud_cut = c0 || *cut;
    if (rc != 0) return 0;
    double end = tp3_step(nx, &stop, tp3_profile_duration(&stop)).s;
    if (end <= ef->s_end - TP3_HMARGIN(ef->s_end)) return 1;
    return at_rest(nx) && nx.s <= ef->s_end;
}

/* commit a verified advance: the state, the warm-start memory, the continuation that made it viable */
static tp3_mode go_commit(tp3_gov *g, tp3_state *x, const tp3_go *r, tp3_diag *diag)
{
    bud_end = TP3_BUD_OFF;
    if (bud_cut) tp3_work.budget_out++;              /* a lower verified target than the full search's */
    if (g) {
        if (!r->refined) { g->ref_prev = r->target; g->ref_held = 0; g->ref_rate = 0.0; }
        else {
            g->ref_rate = g->ref_valid && g->ref_held ? r->best - g->ref_prev : 0.0;
            g->ref_prev = r->best; g->ref_held = r->best < r->target;
        }
        g->brake_active = 0; g->ref_valid = 1;
    }
    set_pending(g, r->nx, &r->cc);
    *x = r->nx;
    if (diag) { diag->mode = TP3_GO; diag->A_used = r->Ac; diag->J_used = r->Jc; diag->fixpoint_steps = r->refined; }
    return TP3_GO;
}

/* the verified stop from s0 in one band (limits e): the local-limit stop, else the stored two-segment continuation
 * re-checked, else a bridge; commits it. TP3_NOSTATE if none is verified in this band. */
static tp3_mode stop_commit(tp3_gov *g, tp3_state s0, tp3_state *x, const tp3_env *e, double T, int pend,
                            tp3_diag *diag)
{
    tp3_profile stop; double Ab = 0.0, Jb = 0.0;
    int single = tp3_stop_profile(s0, e, &stop, &Ab, &Jb) == 0;
    double Ts = single ? tp3_profile_duration(&stop) : 0.0;
    if (single && !tp3_check_exact(s0, &stop, Ts > 0.0 ? dmin(T, Ts) : T, e, 1e-7)) single = 0;
    if (single && g && !tp3_check_exact(s0, &stop, Ts, e, 1e-7)) single = 0;
    if (!single) {                                   /* P3: commit a bridge then its stop, if one is verified */
        tp3_cont c; int have = 0;
        if (pend && g->pend.two) {                   /* what made s0 viable last tick, re-checked against now */
            c = g->pend;
            have = tp3_check_exact(s0, &c.bridge, c.bdur, e, 1e-7) &&
                   tp3_check_exact(c.y, &c.stop, tp3_profile_duration(&c.stop), e, 1e-7);
        }
        if (!have) have = tp3_bridge(s0, e, T, 1e-7, &c);
        if (have) {
            if (g) {
                g->brake_active = 1; g->two = 1; g->origin = s0; g->bridge = c.bridge; g->bdur = c.bdur; g->y = c.y;
                g->stop = c.stop; g->t = T; g->A = Ab; g->J = Jb;
                sample_committed(g, x);
            } else {                                 /* stateless: one tick of it; only tick2 keeps it committed */
                *x = c.bdur >= T ? tp3_step(s0, &c.bridge, T) : tp3_step(c.y, &c.stop, T - c.bdur);
            }
            if (diag) { diag->mode = TP3_BRAKE; diag->A_used = Ab; diag->J_used = Jb; diag->fixpoint_steps = 2; }
            return TP3_BRAKE;
        }
        if (diag) diag->mode = TP3_NOSTATE;
        return TP3_NOSTATE;
    }
    if (g) {                                         /* the whole stop was verified above: commit to it */
        g->brake_active = 1; g->two = 0; g->origin = s0; g->stop = stop; g->t = T; g->A = Ab; g->J = Jb;
    }
    *x = tp3_step(s0, &stop, T);
    if (Ts <= T) {                                   /* stop completes inside this tick */
        x->v = 0.0; x->a = 0.0;
        if (g) g->brake_active = 0;
    }
    if (diag) { diag->mode = TP3_BRAKE; diag->A_used = Ab; diag->J_used = Jb; diag->fixpoint_steps = 0; }
    return TP3_BRAKE;
}


/* D1 (B5): e2 = the band-2 limits over the same regions (a faster, gentler set valid for every speed up to its V,
 * published for feed override above 100 % on curves), or 0. Band 1 first; band 2 only while the operator asks
 * for more than the programmed feed (more) or the speed is above band 1's ceiling here (after the override came
 * down), and then when band 1 has no verified advance or the request is above its ceiling; band 2 is taken when
 * its verified advance is faster this tick. At 100 % a second search would cost RT time for little: the planner
 * sized band 1 for this feed. Every candidate is verified in its own band, whose limits hold at every speed the candidate and its
 * continuation reach, so switching bands between ticks keeps every joint limit; a band-2 candidate from a state
 * outside band 2 (|a| above its A) simply fails its check.
 * C8 (START gate): admit = 1 adds the governed admission at go_commit (go_admit, with efault = e2 if given, else e: the env the executor's
 * FAULT stop law uses); a refused GO takes the braking path below; admit = 0 is tick2b as it was (tick2b below calls this with 0). */
tp3_mode tp3_governor_tick2c(tp3_gov *g, tp3_state *x, double vt, const tp3_env *e, const tp3_env *e2, int more,
                             double T, tp3_diag *diag, int admit)
{
    tp3_state s0 = *x;
    if (!e || e->n <= 0 || !(T > 0.0)) { if (diag) diag->mode = TP3_NOSTATE; return TP3_NOSTATE; }   /* public API: fail closed */
    if (e2 && e2->n != e->n) e2 = 0;                 /* the same regions or no band 2 */
    if (!(vt >= 0.0 && vt <= DBL_MAX)) vt = 0.0;    /* NaN, inf or negative target means stop (fail-safe; P2.3) */
    bud_end = tp3_work.units + bud_units; bud_cut = 0;   /* H25: the target and the search are budgeted */
    tp3_go r1, r2;
    const tp3_go *r = go_search(g, s0, vt, e, e2, T, &r1) ? &r1 : 0;
    /* band 2 only where it makes more progress this tick than band 1: below band 1's ceiling band 1's harder
     * acceleration gets there sooner (a higher band-2 target alone slowed the speed-up, sim b6long) */
    int above1 = s0.v > e->r[region_index(e, s0.s)].V + 1e-9;   /* only band 2 can hold this speed here */
    if (e2 && (more || above1) && (!r || vt > r1.target + 1e-9) && go_search(g, s0, vt, e2, 0, T, &r2)
        && (!r || r2.nx.v > r->nx.v))
        r = &r2;
    if (r && admit) {                                /* C8: the only exit for GO is go_commit; no GO without its fault stop ending inside the horizon */
        int cut;
        if (!go_admit(r->nx, e2 ? e2 : e, &cut)) {
            tp3_work.go_refused++;
            if (cut) tp3_work.go_budget_out++;       /* K4: the build ran out of the budget (cost), as distinct from a failed build */
            r = 0;                                   /* refused: the braking path below (bud_cut now holds the build's cut too) */
        }
    }
    if (r) return go_commit(g, x, r, diag);
    int out = bud_cut;
    bud_end = TP3_BUD_OFF;                           /* the stop below is the reserve, never budgeted */
    if (out) tp3_work.budget_out++;
    int pend = tp3_gov_has_pending(g, s0);
    if (g) { g->ref_valid = 0; g->pend_valid = 0; }  /* braking or holding: next refine starts cold */
    if (at_rest(s0)) {                               /* no admissible move from rest: hold (not a fault) */
        if (g) g->brake_active = 0;
        if (diag) { diag->mode = TP3_BRAKE; diag->A_used = r1.Ac; diag->J_used = r1.Jc; diag->fixpoint_steps = 0; }
        return TP3_BRAKE;
    }
    if (g && g->brake_active) {                     /* continue the committed, verified stop */
        continue_stop(g, x, T);
        if (diag) { diag->mode = TP3_BRAKE; diag->A_used = g->A; diag->J_used = g->J; diag->fixpoint_steps = 0; }
        return TP3_BRAKE;
    }
    if (out && pend) {                               /* H25: out of budget: run the continuation verified last tick
                                                      * from this very state (same epoch and direction: the regions
                                                      * from s0 on are unchanged, only appended to), O(1) */
        const tp3_cont *c = &g->pend;
        g->brake_active = 1; g->two = c->two; g->origin = s0; g->stop = c->stop; g->t = T; g->A = r1.Ac; g->J = r1.Jc;
        if (c->two) { g->bridge = c->bridge; g->bdur = c->bdur; g->y = c->y; }
        sample_committed(g, x);
        if (diag) { diag->mode = TP3_BRAKE; diag->A_used = r1.Ac; diag->J_used = r1.Jc; diag->fixpoint_steps = 3; }
        return TP3_BRAKE;
    }
    if (out) tp3_work.reserve_miss++;                /* no verified continuation at hand: the stop below, unbudgeted */
    tp3_mode m = stop_commit(g, s0, x, e, T, pend, diag);
    if (m == TP3_NOSTATE && e2) m = stop_commit(g, s0, x, e2, T, pend, diag);   /* above band 1: band 2's stop */
    return m;
}


/* FAULT stop law (§A.4): used only once the verified continuation is lost (TP3_NOSTATE) or while FAULT
 * is latched. Brakes to rest with the local limits and does NOT check the horizon: reaching this function
 * is itself the reported fault. A committed (verified) stop is continued unchanged. If even the local
 * stop cannot be built (|a| > A), the acceleration limit is widened to |a| so that a jerk-bounded ramp
 * to rest always exists for a finite state. Returns TP3_NOSTATE only for a non-finite state. */
tp3_mode tp3_governor_fallback_stop(tp3_gov *g, tp3_state *x, const tp3_env *e, double T)
{
    if (at_rest(*x)) { x->v = 0.0; x->a = 0.0; if (g) g->brake_active = 0; return TP3_BRAKE; }
    if (g && g->brake_active) { continue_stop(g, x, T); return TP3_BRAKE; }
    tp3_profile stop; double Ab, Jb;
    if (tp3_stop_profile(*x, e, &stop, &Ab, &Jb) != 0) {
        const tp3_region *r = &e->r[region_index(e, x->s)];
        Ab = dmax(r->A, fabs(x->a)); Jb = r->J;
        if (tp3_vel_profile(x->v, x->a, 0.0, Ab, Jb, &stop) != 0) return TP3_NOSTATE;
    }
    tp3_state s0 = *x;
    if (g) { g->brake_active = 1; g->two = 0; g->origin = s0; g->stop = stop; g->t = 0.0; g->A = Ab; g->J = Jb; continue_stop(g, x, T); }
    else {
        *x = tp3_step(s0, &stop, T);
        if (tp3_profile_duration(&stop) <= T) { x->v = 0.0; x->a = 0.0; }
    }
    return TP3_BRAKE;
}
