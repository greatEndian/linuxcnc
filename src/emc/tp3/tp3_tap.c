/********************************************************************
* Description: tp3_tap.c
*   Rigid tapping (G33.1) for TP3; see tp3_tap.h. The spindle estimate
*   and the follower are ported from Luca Toniolo's tpnext
*   (grandixximo/linuxcnc tpnext-ma @ 7e141aae4d).
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#include "tp3_tap.h"
#include "tpn_geom.h"

#define TP3_TAP_W 250.0         /* rad/s: estimate and follower poles (tpnext TPN_TAP_W) */
#define TP3_TAP_LEAD 2.0        /* cycles the joints see a point later (motion's cubic stage; TPN_SYNC_LEAD) */
#define TP3_TAP_LAND 0.02       /* error beyond which the follower keeps the landing reachable (TPN_SYNC_LAND) */
#define TP3_TAP_AMARGIN 0.9     /* share of A and J the start ramp uses, the rest is left for following */
#define TP3_TAP_JMARGIN 0.8

typedef struct { double s, v, a; } tstate;

static tstate step_from(double s, double v, double a, double j, double T)
{
    tstate n;
    n.s = s + v * T + 0.5 * a * T * T + j * T * T * T / 6.0;
    n.v = v + a * T + 0.5 * j * T * T;
    n.a = a + j * T;
    return n;
}

/* the spindle's position, speed, acceleration and jerk from its raw count: a critically damped third order
 * tracking filter (tpnSpindleEstimate) */
static void estimate(tp3_tap *t, double raw, double T)
{
    double lam = exp(-TP3_TAP_W * T);
    double ka = 1.0 - lam * lam * lam;
    double kv = 1.5 * (1.0 - lam) * (1.0 - lam) * (1.0 + lam) / T;
    double kc = 2.0 * (1.0 - lam) * (1.0 - lam) * (1.0 - lam) / (T * T);
    double pp = t->ep + t->ev * T + 0.5 * t->ea * T * T;
    double r = raw - pp;
    t->ep = pp + ka * r;
    t->ev += t->ea * T + kv * r;
    t->ea += kc * r;
    t->ej = kc * r / T;
}

/* the jerk that follows the reference (sr, vr, ar, jr): feedforward plus state feedback with three poles at
 * -w, within J and A; far from the reference, kept where it can still land on it (followJerk) */
static double follow_jerk(const tp3_tap *t, double sr, double vr, double ar, double jr, double T)
{
    double s = t->u, v = t->v, a = t->a, A = t->A, J = t->J, w = TP3_TAP_W;
    double es = sr - (s + v * T + 0.5 * a * T * T + jr * T * T * T / 6.0);
    double ev = vr - (v + a * T + 0.5 * jr * T * T);
    double ea = ar - (a + jr * T);
    double j = jr + w * w * w * es + 3.0 * w * w * ev + 3.0 * w * ea;
    double jlo = fmax(-J, (-A - a) / T), jhi = fmin(J, (A - a) / T);
    j = fmax(jlo, fmin(jhi, j));
    if (fabs(es) > TP3_TAP_LAND && jlo < jhi) {
        double side = es > 0.0 ? 1.0 : -1.0;
        double Al = fmax(TP3_TAP_AMARGIN * A - fabs(ar), 0.1 * A), Jl = TP3_TAP_JMARGIN * J;
        double lo = jlo, hi = jhi;
        for (int k = 0; k < 40; k++) {
            double mid = 0.5 * (lo + hi);
            tstate n = step_from(s, v, a, mid, T);
            double gap = side * (sr - n.s), ur = side * (n.v - vr), arl = side * (n.a - ar);
            int ok = tpnBrakeDist(ur, arl, 0.0, Al, Jl) <= gap;
            if (ok == (side > 0.0)) lo = mid; else hi = mid;
        }
        j = side > 0.0 ? fmin(j, lo) : fmax(j, hi);
    }
    return j;
}

/* where the speed ends once the acceleration is ramped out at J */
static double speed_ahead(tstate n, double J)
{
    return n.v + 0.5 * n.a * fabs(n.a) / J;
}

/* TP3: the speed at the end of the step and where it ends up, the larger in direction side (tpnTapAdvance
 * held only the second, so the speed could pass V inside a cycle and come back) */
static double speed_reach(tstate n, double J, double side)
{
    double sa = speed_ahead(n, J);
    return side > 0.0 ? fmax(sa, n.v) : fmin(sa, n.v);
}

/* the lowest and highest u a profile from (u, v, a) reaches (at its phase ends or where v crosses zero) */
static void profile_extent(double u, double v, double a, const tp3_profile *p, double *lo, double *hi)
{
    *lo = *hi = u;
    for (int i = 0; i < 3; i++) {
        double j = p->j[i], d = p->d[i];
        /* v(t) = v + a t + j t^2 / 2 = 0 */
        double r[2]; int nr = 0;
        if (j != 0.0) {
            double disc = a * a - 2.0 * j * v;
            if (disc >= 0.0) { double q = sqrt(disc); r[nr++] = (-a + q) / j; r[nr++] = (-a - q) / j; }
        } else if (a != 0.0) {
            r[nr++] = -v / a;
        }
        for (int k = 0; k < nr; k++)
            if (r[k] > 0.0 && r[k] < d) {
                double s = u + v * r[k] + 0.5 * a * r[k] * r[k] + j * r[k] * r[k] * r[k] / 6.0;
                *lo = fmin(*lo, s); *hi = fmax(*hi, s);
            }
        tstate n = step_from(u, v, a, j, d);
        u = n.s; v = n.v; a = n.a;
        *lo = fmin(*lo, u); *hi = fmax(*hi, u);
    }
}

/* the stop from (u, v, a) with the line's limits, and whether it stays within [-over, L + over] */
static int stop_from(const tp3_tap *t, double u, double v, double a, tp3_profile *p)
{
    double lo, hi;
    if (v >= 0.0) {
        if (tp3_vel_profile(v, a, 0.0, t->A, t->J, p) != 0) return 0;
    } else {
        if (tp3_vel_profile(-v, -a, 0.0, t->A, t->J, p) != 0) return 0;
        for (int i = 0; i < 3; i++) p->j[i] = -p->j[i];   /* the mirrored profile, back in the tap's frame */
    }
    profile_extent(u, v, a, p, &lo, &hi);
    return lo >= -t->over && hi <= t->L + t->over;
}

static void begin_stop(tp3_tap *t, int why, int then_place)
{
    tp3_profile p;
    if (!stop_from(t, t->u, t->v, t->a, &p) && tp3_vel_profile(fabs(t->v), t->v >= 0.0 ? t->a : -t->a, 0.0,
            fmax(t->A, fabs(t->a)), t->J, &p) == 0 && t->v < 0.0) {
        for (int i = 0; i < 3; i++) p.j[i] = -p.j[i];
    }
    t->prof = p;
    t->org.s = t->u; t->org.v = t->v; t->org.a = t->a;
    t->t = 0.0;
    t->halt_why = why;
    t->next_place = then_place;
    t->state = TP3_TAP_STOP;
}

/* rest to rest back onto u = 0: jerk +Jl, -Jl, +Jl for tau, 2 tau, tau (the executor's landing shape) */
static void begin_place(tp3_tap *t)
{
    double gap = fabs(t->u), sgn = t->u > 0.0 ? -1.0 : 1.0;
    t->org.s = t->u; t->org.v = 0.0; t->org.a = 0.0;
    t->t = 0.0;
    if (!(gap > 0.0)) { t->u = 0.0; t->state = TP3_TAP_DONE; return; }
    double tau = pow(gap / (2.0 * t->J), 1.0 / 3.0), ta = sqrt(gap / (2.0 * t->A)), tv = gap / (2.0 * t->V);
    if (ta > tau) tau = ta;
    if (tv > tau) tau = tv;
    double jl = gap / (2.0 * tau * tau * tau);
    t->prof.j[0] = sgn * jl; t->prof.j[1] = -sgn * jl; t->prof.j[2] = sgn * jl;
    t->prof.d[0] = tau; t->prof.d[1] = 2.0 * tau; t->prof.d[2] = tau;
    t->state = TP3_TAP_PLACE;
}

/* follow a profile from org; returns 1 when it has ended. At its end the acceleration is exactly 0, and the
 * speed exactly 0 for a stop (rest) -- a ramp ends at its speed */
static int run_profile(tp3_tap *t, double T, int rest)
{
    t->t += T;
    tp3_state o = { 0.0, t->org.v, t->org.a }, x = tp3_step(o, &t->prof, t->t);
    int end = t->t >= tp3_profile_duration(&t->prof);
    t->u = t->org.s + x.s;
    t->v = end && rest ? 0.0 : x.v;
    t->a = end ? 0.0 : x.a;
    return end;
}

void tp3_tap_start(tp3_tap *t, double L, double p, double sgn, double V, double A, double J, double revs,
        double speed)
{
    memset(t, 0, sizeof *t);
    t->L = L; t->p = p; t->sgn = sgn >= 0.0 ? 1.0 : -1.0;
    t->over = 10.0 * p;                 /* stock pmRigidTapTarget: ten turns to stop, each way */
    t->V = V; t->A = A; t->J = J;
    t->ep = t->sgn * revs;
    t->ev = t->sgn * speed;
    t->state = TP3_TAP_RAMP;
}

/* the ramp from rest to the speed the spindle has now (stock sync_accel; tpnext tapStart), with a share of A and J left for following; returns the turn, counted from the index, in which it ends when it begins now (the spindle
 * TP3_TAP_LEAD cycles ahead, as in the following) */
static double ramp_turn(tp3_tap *t, double T)
{
    if (tp3_vel_profile(0.0, 0.0, fmin(fabs(t->ev) * t->p, t->V), TP3_TAP_AMARGIN * t->A, TP3_TAP_JMARGIN * t->J, &t->prof) != 0) memset(&t->prof, 0, sizeof t->prof);
    double d = tp3_profile_duration(&t->prof);
    return t->ep + t->ev * (d + TP3_TAP_LEAD * T) - tp3_step(t->org, &t->prof, d).s / t->p;
}

int tp3_tap_cycle(tp3_tap *t, double revs, int abort, double T)
{
    int cmd = TP3_TAP_KEEP;
    int bad = !tp3_isfinite(revs);
    if (!bad) estimate(t, t->sgn * revs, T);     /* a non-finite count never reaches the estimate */
    if (t->state == TP3_TAP_DONE || t->state == TP3_TAP_HALTED || t->state == TP3_TAP_IDLE) return cmd;
    if (bad && t->state != TP3_TAP_STOP && t->state != TP3_TAP_PLACE) begin_stop(t, 3, 0);
    if (abort && t->state != TP3_TAP_STOP && t->state != TP3_TAP_PLACE) begin_stop(t, 1, 0);
    if (t->state == TP3_TAP_STOP) {
        if (run_profile(t, T, 1)) {
            if (t->next_place) begin_place(t);
            else t->state = TP3_TAP_HALTED;
        }
        return cmd;
    }
    if (t->state == TP3_TAP_PLACE) {
        if (abort) { begin_stop(t, 1, 0); return cmd; }
        if (run_profile(t, T, 1)) { t->u = 0.0; t->state = TP3_TAP_DONE; }
        return cmd;
    }
    if (t->state == TP3_TAP_RAMP) {
        if (t->t == 0.0) {              /* at rest: until the angle from which the ramp ends a whole number of turns behind the index: the same groove at any speed, also in a hole tapped in several steps */
            const double on = ramp_turn(t, T);
            if (!(t->r0 > 0.0)) t->r0 = ceil(on);
            if (on < t->r0) return cmd;
        }
        tp3_tap save = *t;
        int end = run_profile(t, T, 0);
        tp3_profile p;
        if (!stop_from(t, t->u, t->v, t->a, &p)) {          /* a hole shorter than the ramp's stop */
            *t = save;
            begin_stop(t, 2, 0);
            run_profile(t, T, 1);
            return cmd;
        }
        if (end || t->u >= t->L) {
            t->state = TP3_TAP_IN;
            if (t->u >= t->L) { cmd = TP3_TAP_REVERSE; t->state = TP3_TAP_OUT; }
        }
        return cmd;
    }
    /* follow the spindle, TP3_TAP_LEAD cycles ahead (the joints get this point that much later) */
    double tl = TP3_TAP_LEAD * T;
    double sr = (t->ep + t->ev * tl + 0.5 * t->ea * tl * tl - t->r0) * t->p;
    double vr = (t->ev + t->ea * tl) * t->p, ar = t->ea * t->p, jr = t->ej * t->p;
    double j = follow_jerk(t, sr, vr, ar, jr, T);
    tstate n = step_from(t->u, t->v, t->a, j, T);
    /* keep the speed within V either way, now and once the acceleration is ramped out (tpnTapAdvance) */
    double side = speed_reach(n, t->J, 1.0) > t->V ? 1.0 : speed_reach(n, t->J, -1.0) < -t->V ? -1.0 : 0.0;
    if (side != 0.0) {
        double lo = side > 0.0 ? fmax(-t->J, (-t->A - t->a) / T) : j;
        double hi = side > 0.0 ? j : fmin(t->J, (t->A - t->a) / T);
        for (int k = 0; k < 40; k++) {
            double mid = 0.5 * (lo + hi);
            n = step_from(t->u, t->v, t->a, mid, T);
            if (side * speed_reach(n, t->J, side) > t->V) { if (side > 0.0) hi = mid; else lo = mid; }
            else if (side > 0.0) lo = mid; else hi = mid;
        }
        n = step_from(t->u, t->v, t->a, side > 0.0 ? lo : hi, T);
    }
    /* TP3: only a step from which a stop stays within the allowed overrun; else brake from here (the current
     * state passed this check a cycle ago) */
    tp3_profile p;
    if (!stop_from(t, n.s, n.v, n.a, &p)) {
        begin_stop(t, 2, 0);
        run_profile(t, T, 1);
        return cmd;
    }
    t->u = n.s; t->v = n.v; t->a = n.a;
    switch (t->state) {
    case TP3_TAP_IN:
        if (t->u >= t->L) { cmd = TP3_TAP_REVERSE; t->state = TP3_TAP_OUT; }
        break;
    case TP3_TAP_OUT:
        if (t->u <= 0.0 && t->v < 0.0) { cmd = TP3_TAP_FORWARD; t->state = TP3_TAP_TOP; }
        break;
    case TP3_TAP_TOP:
        if (t->v >= 0.0) begin_stop(t, 0, 1);   /* the spindle turns forward again: stop, then place */
        break;
    default:
        break;
    }
    return cmd;
}
