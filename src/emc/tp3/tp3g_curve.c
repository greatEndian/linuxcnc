/* tp3g_curve.c:  (Order S, step S-B1), corrected by the notes (review items B1, B2, B3) and  (ADDENDUM-C9-2), see tp3g_curve.h. The recurrence and the query of SOLUTION.md version 3, section 2.
 * TP3G_CURVE_MUT 1..5 (test builds only) switches one rule off for the negative controls: 1 A fold, 2 J fold, 3 V fold, 4 retired row's target,
 * 5 the reset test of the partial early stop, 6 (badA) the C9 acceleration check at crossed row starts, 7 (badJ) the C9 shrinking of Jr to the smallest row J,
 * 8 (badE) the C9 check of the ramp at the end of the release. */
#include <math.h>
#include <float.h>
#include <string.h>
#include "tp3g_curve.h"
#include "tp3chk_eval.h"                 /* chk_win_w: the checker's own cell-edge window width (C7) */

#ifndef TP3G_CURVE_MUT
#define TP3G_CURVE_MUT 0
#endif
#define SLOT(id) ((size_t)((id) & (uint64_t)(TP3G_CURVE_ROWS - 1)))
#define U_DOWN_MAX 48                    /* bounded step-down of U: 1, 2, 4 ... ULP of u */

double tp3g_curve_D(double u, double w, double A, double J)
{
    const double d = u - w;

    if (!(d > 0.0))
        return 0.0;
    return (u + w) * (d <= A * A / J ? sqrt(d / J) : (d / A + A / J) * 0.5);
}

double tp3g_curve_U(double L, double w, double A, double J, double cap)
{
    const double q0 = A * A / J;
    double d, u, step;
    int i;

    if (tp3g_curve_D(cap, w, A, J) <= L)                   /* the cap fits: no cubic or quadratic solve */
        return cap;
    if (!(L > 0.0))
        return w;
    if (L <= (2.0 * w + q0) * (A / J)) {                   /* triangular: z^3 + 2 w z = L sqrt(J), z = sqrt(u - w) */
        const double rhs = L * sqrt(J), p = 2.0 * w / 3.0, h = 0.5 * rhs;
        const double q = cbrt(h + sqrt(h * h + p * p * p));
        double s, z;

        if (!(q > 0.0))
            return w;
        s = p / q;
        z = rhs / (q * q + p + s * s);                     /* == q - p / q without the cancellation */
        d = z * z;
    } else {                                               /* acceleration limited: (d + 2w)(d + A^2/J) = 2 A L, rationalized root */
        const double b = 2.0 * w + q0, m = L - w * A / J;

        d = 4.0 * A * m / (b + sqrt(b * b + 8.0 * A * m));
    }
    u = w + d;
    if (!(u <= DBL_MAX) || !(u >= w))
        return w;
    if (u > cap)
        u = cap;                                           /* D(cap) > L: the step-down below starts at the cap */
    step = nextafter(u, INFINITY) - u;
    for (i = 0; i < U_DOWN_MAX && u > w && !(tp3g_curve_D(u, w, A, J) <= L); i++) {
        const double un = u - step;

        u = un < u ? un : nextafter(u, 0.0);
        step += step;
    }
    if (!(u > w) || !(tp3g_curve_D(u, w, A, J) <= L))
        return w;
    return u;
}

static inline double row_T(const tp3g_curve_rows *r, size_t s)
{
    const double t = r->T ? r->T[s] : r->feed, V = r->V[s];

    if (t < V)                                             /* always the smaller of the target and the construction V */
        return t;
    if (V <= t)
        return V;
    return NAN;                                            /* either word is NaN: the update refuses the row */
}

/* reserve (ADDENDUM-C9-2 change 3): a speed limit as the curve takes it (NaN stays NaN) and half the reserve, which a state may use */
static inline double cur_V(double t)
{
    const double r = t - fmin(S7_CAP_DV, 0.125 * t);   /* 5: a positive limit below 8 S7_CAP_DV keeps 7 / 8 of itself; above, word for word */

    return r < 0.0 ? 0.0 : r;
}

#define HALF_DV (0.5 * S7_CAP_DV)
#define HALF_DA (0.5 * S7_CAP_DA)

/* ADDENDUM-C9-3 section 1: the speed a STATE may have against a reduced limit vp; a limit cut to 0 admits standstill only (no half reserve above the true limit) */
static inline double cur_allow(double vp)
{
    return vp > 0.0 ? vp + fmin(HALF_DV, vp / 14.0) : 0.0;   /* 5: the same share of a very low limit (half of 1 / 8 of it) */
}

static inline int reset_get(const tp3g_curve *c, size_t s)
{
    return (int)((c->reset_bits[s >> 6] >> (s & 63u)) & 1u);
}

static inline void reset_put(tp3g_curve *c, size_t s, int on)
{
    const uint64_t bit = (uint64_t)1 << (s & 63u);

    c->reset_bits[s >> 6] = on ? (c->reset_bits[s >> 6] | bit) : (c->reset_bits[s >> 6] & ~bit);
}

static inline int same_word(double a, double b)
{
    return memcmp(&a, &b, sizeof a) == 0;
}

static inline double x_of(const tp3g_curve *c, uint64_t k)
{
    return k == c->end ? c->end_x : c->x[SLOT(k)];
}

typedef struct { tp3g_curve_ramp r; double u; } act_t;

static void anchor(act_t *a, double x_end, double v_end)
{
    a->r.x_end = x_end;
    a->r.v_end = v_end;
    a->r.V = a->r.A = a->r.J = INFINITY;                   /* folded over the covered rows only (C7: never the neighbour row's) */
    a->u = 0.0;
}

int tp3g_curve_update(tp3g_curve *c, const tp3g_curve_rows *rows, uint64_t first_changed_row, uint64_t new_end)
{
    act_t act[4];
    uint64_t first, old_first, old_end, fcr, i, evals = 0, walked = 0, stops = 0;
    double x_next;
    int na = 1, old_ok, keep_carried;

    if (!c)
        return -1;
    c->last_evals = c->last_rows_walked = c->last_early_stops = 0;
    if (!rows || !rows->x || !rows->V || !rows->A || !rows->J || new_end <= rows->first || new_end - rows->first > TP3G_CURVE_ROWS ||
        !isfinite(rows->end_x) || !(rows->end_v >= 0.0) || !isfinite(rows->end_v) || (!rows->T && !(rows->feed >= 0.0)) ||
        (rows->has_retired && !(rows->retired_T >= 0.0 && isfinite(rows->retired_T)))) {
        c->valid = 0;
        c->carried.end_row_id = TP3G_CURVE_NO_ROW;
        c->carried.c9_active = 0;
        return -1;
    }
    first = rows->first;
    old_first = c->first;
    old_end = c->end;
    old_ok = c->valid && c->input_epoch == rows->input_epoch && first >= old_first && first < old_end;
    fcr = first_changed_row;
    if (old_ok) {
        if (new_end != old_end || !same_word(rows->end_x, c->end_x) || !same_word(rows->end_v, c->end_v)) {
            const uint64_t last = (new_end < old_end ? new_end : old_end) - 1;      /* a moved end changes the seed: walk past it */

            if (fcr > last)
                fcr = last;
        }
        if (first == old_first && (c->has_retired != (uint32_t)rows->has_retired ||
                                   (rows->has_retired && !same_word(c->retired_T, rows->retired_T))) && fcr > first)
            fcr = first;
    }
    anchor(&act[0], rows->end_x, rows->end_v);
    x_next = rows->end_x;
    for (i = new_end; i > first;) {
        const size_t s = SLOT(--i);
        const double x = rows->x[s], T0 = row_T(rows, s), T = cur_V(T0), A = rows->A[s] - S7_CAP_DA, J = rows->J[s];   /* reserve */
        double C = T, entry, w0;
        int k, best = 0, reset, stop;

        if (!(x <= x_next && x > -DBL_MAX && A > 0.0 && A <= DBL_MAX && J > 0.0 && J <= DBL_MAX && T0 >= 0.0 && T0 <= DBL_MAX)) {
            c->valid = 0;
            c->carried.end_row_id = TP3G_CURVE_NO_ROW;
            c->carried.c9_active = 0;
            return -1;
        }
        x_next = x;
        if (i > first) {
            const double Tp = cur_V(row_T(rows, SLOT(i - 1)));

            if (Tp < C)
                C = Tp;
        }
        else if (rows->has_retired && cur_V(rows->retired_T) < C)
            C = cur_V(rows->retired_T);                    /* C6 */
        w0 = chk_win_w(x);
        for (k = 0; k < na; k++) {
            tp3g_curve_ramp *r = &act[k].r;
            double u;

            if (A < r->A) r->A = A;
            if (J < r->J) r->J = J;
            if (T < r->V) r->V = T;                        /* C2 */
            if (r->v_end >= r->V)
                u = r->V;
            else
                u = tp3g_curve_U(r->x_end - x - 3.0 * (w0 + chk_win_w(r->x_end)), r->v_end, r->A, r->J, r->V);      /* C7; braking lies strictly between the inclusive windows of its two end edges. : 3 W built, 2 W queried */
            act[k].u = u;
            if (u > act[best].u || (u == act[best].u && r->x_end > act[best].r.x_end))
                best = k;                                  /* C1: compared before the cut by the row before */
        }
        evals += (uint64_t)na;
        walked++;
        entry = act[best].u < C ? act[best].u : C;
        reset = entry == C;
        stop = old_ok && i <= fcr && i >= old_first && i < old_end && x == c->x[s] && reset && same_word(c->row[s].entry_v, entry);
        stop = stop && reset_get(c, s);
        c->row[s].entry_v = entry;
        c->row[s].ramp = act[best].r;                      /* C3: all five words in every row */
        c->x[s] = x;
        reset_put(c, s, reset);
        if (stop) {
            stops = 1;
            break;
        }
        if (reset) {
            anchor(&act[0], x, C);
            na = 1;
        } else {
            if (na == 4) {                                 /* keep the three fastest (equal: farther), then add this row's */
                int worst = 0;

                for (k = 1; k < 4; k++)
                    if (act[k].u < act[worst].u || (act[k].u == act[worst].u && act[k].r.x_end < act[worst].r.x_end))
                        worst = k;
                act[worst] = act[3];
                na = 3;
            }
            anchor(&act[na++], x, entry);
        }
    }
    c->first = first;
    c->end = new_end;
    c->end_x = rows->end_x;
    c->end_v = rows->end_v;
    c->input_epoch = rows->input_epoch;
    c->has_retired = rows->has_retired;
    c->retired_T = rows->has_retired ? rows->retired_T : 0.0;
    c->generation++;
    c->valid = 1;
    /* C8: the carried ramp stays only when no changed row lies before its end point and the new entry speed there is not below its end speed */
    keep_carried = old_ok && c->carried.end_row_id != TP3G_CURVE_NO_ROW && c->carried.end_row_id > first && c->carried.end_row_id <= new_end &&
                   first_changed_row >= c->carried.end_row_id && x_of(c, c->carried.end_row_id) == c->carried.ramp.x_end &&
                   (c->carried.end_row_id == new_end ? rows->end_v : c->row[SLOT(c->carried.end_row_id)].entry_v) >= c->carried.ramp.v_end;
    if (c->carried.c9_active && first_changed_row <= c->carried.c9_last_row)          /* C8 + C9, a row up to the last one folded into Jr changed */
        keep_carried = 0;
    if (!keep_carried) {
        c->carried.end_row_id = TP3G_CURVE_NO_ROW;
        c->carried.c9_active = 0;
    }
    c->last_evals = evals;
    c->last_rows_walked = walked;
    c->last_early_stops = stops;
    return 0;
}

int tp3g_curve_query_ramp(const tp3g_curve_ramp *r, double x, double v, double a, double zone_w)
{
    const double J = r->J, A = r->A, w = r->v_end, x_end = r->x_end - 2.0 * zone_w;     /* B2: strictly before the anchor window (the checker counts contact) */
    double rel;

    if (fabs(a) <= HALF_DA)                                /* the rounding residue of an arrival is zero acceleration */
        a = 0.0;
    if (!(fabs(a) <= A + HALF_DA) || !(v >= 0.0 && v <= cur_allow(r->V)))
        return 0;
    if (a > 0.0 && !(v + a * a / (2.0 * J) <= cur_allow(r->V)))
        return 0;
    if (a == 0.0 && v <= w + HALF_DV)                      /* a coast at zero acceleration and jerk, up to the anchor itself */
        return x <= r->x_end;
    rel = v + a * fabs(a) / (2.0 * J);                     /* C5 */
    if (a < 0.0 && !(rel >= 0.0))
        return 0;
    if (rel <= w + HALF_DV) {
        const double t = fabs(a) / J, j = a > 0.0 ? -J : J;

        return x + v * t + 0.5 * a * t * t + (a != 0.0 ? j * t * t * t / 6.0 : 0.0) <= x_end;
    } else {
        const double p2 = J * (v - w) + 0.5 * a * a;
        double jj[3], tt[3], p, xx = x, vv = v, aa = a;
        int n, k;

        if (!(p2 >= 0.0))
            return 0;
        p = sqrt(p2);
        if (p <= A) {
            jj[0] = -J; tt[0] = (a + p) / J;
            jj[1] = J;  tt[1] = p / J;
            n = 2;
        } else {
            jj[0] = -J;  tt[0] = fmax(0.0, (a + A) / J);      /* a may lie half the reserve below -A */
            jj[1] = 0.0; tt[1] = (v - w + (a * a - 2.0 * A * A) / (2.0 * J)) / A;
            jj[2] = J;   tt[2] = A / J;
            n = 3;
        }
        for (k = 0; k < n; k++) {
            const double t = tt[k], j = jj[k];

            if (!(t >= 0.0))
                return 0;
            xx += t * (vv + t * (0.5 * aa + t * j / 6.0));
            vv += t * (aa + 0.5 * t * j);
            aa += t * j;
        }
        return xx <= x_end;
    }
}

/* the row whose start is r->x_end (rows after row_id, or the end) */
static uint64_t end_row_of(const tp3g_curve *c, uint64_t row_id, double x_end)
{
    uint64_t lo = row_id + 1, hi = c->end;

    while (lo < hi) {
        const uint64_t mid = lo + (hi - lo) / 2;

        if (c->x[SLOT(mid)] < x_end)
            lo = mid + 1;
        else
            hi = mid;
    }
    return x_of(c, lo) == x_end ? lo : TP3G_CURVE_NO_ROW;
}

static inline int within(const tp3g_curve_ramp *r, const tp3g_curve_lim *l)
{
    return r->V <= l->V && r->A <= l->A && r->J <= l->J;
}

int tp3g_curve_admit(tp3g_curve *c, uint64_t row_id, double x, double v, double a, const tp3g_curve_lim *left)
{
    const tp3g_curve_ramp *r;
    const tp3g_curve_lim *occ = NULL;
    tp3g_curve_lim red;
    double xi;

    if (!c || !c->valid || row_id < c->first || row_id >= c->end)
        return 0;
    r = &c->row[SLOT(row_id)].ramp;
    xi = c->x[SLOT(row_id)];
    if (left && x <= xi + chk_win_w(xi)) {                 /* inside the row's inclusive opening window the left row's limits hold too */
        red.V = cur_V(left->V);                            /* reserve */
        red.A = left->A - S7_CAP_DA;
        red.J = left->J;
        if (!(red.A > 0.0))
            return 0;
        occ = &red;
    }
    if (occ && !within(r, occ) && fabs(a) <= HALF_DA && v <= cur_allow(occ->V) && tp3g_curve_query_ramp(r, fmax(x, xi + 2.0 * chk_win_w(xi)), v, a, chk_win_w(r->x_end)))
        occ = NULL;                                        /* coast through the window (a = 0, j = 0: inside any limit); the braking starts only past it */
    if ((!occ || within(r, occ)) && tp3g_curve_query_ramp(r, x, v, a, chk_win_w(r->x_end))) {          /* C4: the row's ramp first */
        c->carried.ramp = *r;
        c->carried.end_row_id = end_row_of(c, row_id, r->x_end);
        c->carried.c9_active = 0;
        return 1;
    }
    if (c->carried.end_row_id != TP3G_CURVE_NO_ROW && !(c->carried.c9_active && row_id < c->carried.c9_target_row) &&    /* C9: row m's ramp counts from row m on */
        x < c->carried.ramp.x_end && (!occ || within(&c->carried.ramp, occ)) &&          /* an ended ramp is not handed over again */
        tp3g_curve_query_ramp(&c->carried.ramp, x, v, a, chk_win_w(c->carried.ramp.x_end))) {
        c->carried.c9_active = 0;
        return 2;
    }
    if (occ && !within(r, occ)) {                          /* the row's ramp under the occupied limits (same end point and end speed, tighter V, A, J) */
        const tp3g_curve_ramp t = { r->x_end, r->v_end, fmin(r->V, occ->V), fmin(r->A, occ->A), fmin(r->J, occ->J) };

        if (tp3g_curve_query_ramp(&t, x, v, a, chk_win_w(t.x_end))) {
            c->carried.ramp = t;
            c->carried.end_row_id = end_row_of(c, row_id, t.x_end);
            c->carried.c9_active = 0;
            return 1;
        }
    }
    return 0;
}

/* ---- rule C9 (ADDENDUM-C9.md section 2): acceleration across a row end ---- */

/* the release (x, v, a) with jerk j = -Jr: narrows [*lo, *hi] around the time where x(t) = xe, to a width of 2^-38 of *hi. x(t) rises on the release (v >= 0, a - Jr t >= 0).
 * Newton steps, pushed across the root once they have converged (x(t) is flat below one ULP of x), pure bisection from the 24th evaluation on: at most 64 evaluations.
 * Any bracket is safe for the caller: a(*lo) and v(*hi) are upper bounds */
static void release_reach(double x, double v, double a, double j, double xe, double *lo, double *hi)
{
    double s = v > 0.0 ? (xe - x) / v : 0.5 * (*lo + *hi);
    int i;

    if (!(x < xe)) {
        *lo = *hi = 0.0;
        return;
    }
    if (!(s < *hi)) {                                      /* the edge may lie past the piece: one look at its end */
        double xs, vs, as;

        chk_eval(x, v, a, j, *hi, &xs, &vs, &as);
        if (!(xs > xe)) {
            *lo = *hi;
            return;
        }
    }
    for (i = 0; i < 64 && *hi - *lo > *hi * 0x1p-38; i++) {
        double xs, vs, as, d, gap;

        if (i >= 24 || !(s > *lo && s < *hi))
            s = 0.5 * (*lo + *hi);
        chk_eval(x, v, a, j, s, &xs, &vs, &as);
        if (xs < xe)
            *lo = s;
        else
            *hi = s;
        gap = s * 0x1p-41;
        d = (xs - xe) / vs;
        s = fabs(d) < gap ? (xs < xe ? s + 2.0 * gap : s - 2.0 * gap) : s - d;
    }
}

/* every row start k = q+1 .. last whose inclusive window [x_k - W, x_k + W] the release over [0, tr] touches: speed up to x_k + W and acceleration from x_k - W on
 * within both rows' limits (speed rises and acceleration falls along the release, so these are the largest values of each side). : the start begins at k = q while x
 * is still in row q's opening window and there is a row before it (resident q - 1, or the retired row in `left`) */
static int release_rows_ok(const tp3g_curve *c, const tp3g_curve_rows *rows, uint64_t q, uint64_t last, double x, double v, double a, double j, double tr,
                           const tp3g_curve_lim *left)
{
    double from = 0.0;
    uint64_t k = q + 1;

    if ((q > c->first || left) && x <= c->x[SLOT(q)] + chk_win_w(c->x[SLOT(q)]))
        k = q;
    for (; k <= last; k++) {
        const size_t s = SLOT(k);
        const double xk = c->x[s], W = chk_win_w(xk);
        const double pV = cur_V(k > c->first ? row_T(rows, SLOT(k - 1)) : left->V);
        double lo = from, hi = tr, xx, vv, aa;

        release_reach(x, v, a, j, xk - W, &lo, &hi);
        chk_eval(x, v, a, j, lo, &xx, &vv, &aa);
        if (!(aa <= fmin(k > c->first ? rows->A[SLOT(k - 1)] : left->A, rows->A[s]) - S7_CAP_DA + HALF_DA))
            return 0;
        from = lo;
        hi = tr;
        release_reach(x, v, a, j, xk + W, &lo, &hi);
        chk_eval(x, v, a, j, hi, &xx, &vv, &aa);
        if (!(vv <= cur_allow(fmin(pV, cur_V(row_T(rows, s))))))
            return 0;
    }
    return 1;
}

/* the last row >= from whose inclusive opening window starts at or before xx */
static inline uint64_t touched_row(const tp3g_curve *c, uint64_t from, double xx)
{
    while (from + 1 < c->end) {
        const double xk = c->x[SLOT(from + 1)];

        if (!(xk - chk_win_w(xk) <= xx))
            break;
        from++;
    }
    return from;
}

static int c9_admit(tp3g_curve *c, const tp3g_curve_rows *rows, uint64_t q, double x, double v, double a, const tp3g_curve_lim *left)
{
    const size_t sq = SLOT(q);
    const double xq = c->x[sq];
    double Jr = rows->J[sq], t, xr, vr, ar;
    const tp3g_curve_ramp *r;
    uint64_t last = q, m;
    int in_window = x <= xq + chk_win_w(xq);

    if (!(a <= rows->A[sq] - S7_CAP_DA + HALF_DA && v >= 0.0 && v <= cur_allow(cur_V(row_T(rows, sq)))))
        return 0;
    if (in_window && (q > c->first || left)) {             /* the opening window of row q: the left row's limits hold too */
        const double lV = cur_allow(cur_V(q > c->first ? row_T(rows, SLOT(q - 1)) : left->V));
        const double lA = (q > c->first ? rows->A[SLOT(q - 1)] : left->A) - S7_CAP_DA + HALF_DA;
        const double lJ = q > c->first ? rows->J[SLOT(q - 1)] : left->J;

        if (!(a <= lA && v <= lV))
            return 0;
        Jr = fmin(Jr, lJ);
    }
    for (;;) {                                             /* Jr only falls, each repeat to the J of another row: at most end - q repeats */
        double Jmin = Jr;

        t = a / Jr;
        if (!(t > 0.0 && t <= DBL_MAX))
            return 0;
        chk_eval(x, v, a, -Jr, t, &xr, &vr, &ar);
        if (!(xr <= c->end_x && vr >= 0.0 && isfinite(xr) && isfinite(vr)))
            return 0;
        for (;;) {                                         /* rows newly touched by the (longer) release; Jr is already <= J of the earlier ones */
            const uint64_t next = touched_row(c, last, xr);

            if (next == last)
                break;
            while (last < next) {
                last++;
                Jmin = fmin(Jmin, rows->J[SLOT(last)]);
            }
        }
        if (Jmin < Jr) {
            Jr = Jmin;
            continue;
        }
        break;
    }
    for (m = last; m > q && c->x[SLOT(m)] > xr; m--)       /* the row of xr (row m + 1 may only be touched by its window) */
        ;
    if (!(vr <= cur_allow(cur_V(row_T(rows, SLOT(m))))))
        return 0;
    if (!release_rows_ok(c, rows, q, last, x, v, a, -Jr, t, left))
        return 0;
    r = &c->row[SLOT(m)].ramp;
    {
        const double xm = c->x[SLOT(m)];
        double xs = xr;                                    /* (xr, vr, 0) on row m's ramp, its opening window as in tp3g_curve_admit */

        if ((m > c->first || left) && xr <= xm + chk_win_w(xm)) {    /* ADDENDUM-C9-3 section 2: the retired left row too */
            const tp3g_curve_lim l = { cur_V(m > c->first ? row_T(rows, SLOT(m - 1)) : left->V), (m > c->first ? rows->A[SLOT(m - 1)] : left->A) - S7_CAP_DA,
                                       m > c->first ? rows->J[SLOT(m - 1)] : left->J };

            if (!within(r, &l)) {
                if (!(vr <= cur_allow(l.V)))
                    return 0;
                xs = fmax(xr, xm + 2.0 * chk_win_w(xm));   /* coast through the window; braking only past it */
            }
        }
        if (!tp3g_curve_query_ramp(r, xs, vr, 0.0, chk_win_w(r->x_end)))
            return 0;
    }
    c->carried.ramp = *r;
    c->carried.end_row_id = end_row_of(c, m, r->x_end);
    c->carried.c9_Jr = Jr;
    c->carried.c9_target_row = m;
    c->carried.c9_last_row = last;                         /* every row whose J is in Jr */
    c->carried.c9_active = 1;
    return 1;
}

int tp3g_curve_admit_c9(tp3g_curve *c, const tp3g_curve_rows *rows, uint64_t row_id, double x, double v, double a, const tp3g_curve_lim *left)
{
    const int rc = tp3g_curve_admit(c, row_id, x, v, a, left);

    if (rc || !(a > HALF_DA))                              /* braking (a <= 0) follows the ramp; a residue needs no release */
        return rc;
    if (!c || !c->valid || !rows || row_id < c->first || row_id >= c->end || rows->input_epoch != c->input_epoch || !same_word(rows->end_x, c->end_x))
        return 0;
    return c9_admit(c, rows, row_id, x, v, a, left) ? 3 : 0;
}

/* append one constant-jerk piece and advance the state with the checker's own evaluator (tp3chk_eval.h chk_eval: the words RT plays). Where the rounded
 * duration would leave |a| above A or v above V, the duration is stepped down (1, 2, 4 ... ULP, bounded) so that the emitted word itself stays inside. -1 = no lawful piece */
static inline int put_piece(tp3g_curve_piece *out, int cap, int *m, double *s, double V, double A, double j, double h, double *left)
{
    double x2, v2, a2, down;
    int i;

    if (!(h >= 0.0))
        return -1;
    if (h > *left)
        h = *left;
    if (!(h > 0.0))
        return 0;
    V = cur_allow(V);                                      /* a state may use half the reserve; ADDENDUM-C9-3: none above a limit of 0 */
    A += HALF_DA;
    chk_eval(s[0], s[1], s[2], j, h, &x2, &v2, &a2);
    down = h - nextafter(h, 0.0);
    for (i = 0; i < U_DOWN_MAX && !(fabs(a2) <= A && v2 <= V); i++) {
        h -= down;
        down += down;
        if (!(h > 0.0))
            return -1;
        chk_eval(s[0], s[1], s[2], j, h, &x2, &v2, &a2);
    }
    if (!(fabs(a2) <= A && v2 <= V) || !(isfinite(x2) && isfinite(v2)))
        return -1;
    if (!(*left - h < *left))                              /* C9: no word for a duration that vanishes against the step time; the FINAL duration */
        return 0;
    if (*m >= cap)
        return -1;
    out[*m].j = j;
    out[*m].h = h;
    (*m)++;
    s[0] = x2;
    s[1] = v2;
    s[2] = a2;
    *left -= h;
    return 0;
}

int tp3g_curve_step_pieces(const tp3g_curve_ramp *r, double zone_w, double x, double v, double a, double T,
                           tp3g_curve_piece *out, int cap, int *n, double end_state[3], double *T_left)
{
    const double J = r->J, A = r->A, w = r->v_end;
    double s[3] = { x, v, a }, left = T, v0, a0, p;
    const int za = fabs(a) <= HALF_DA;                     /* such an acceleration gets no release word of its own; the hold carries it */
    int m = 0, brake;

    *n = 0;
    if (!(T > 0.0 && T <= DBL_MAX) || !(v >= 0.0 && v <= cur_allow(r->V) && fabs(a) <= A + HALF_DA) || !(x <= r->x_end))
        return -1;                                         /* a state the caller admitted or walked on r; no second admission here */
    brake = !(v + a * fabs(a) / (2.0 * J) <= w + HALF_DV);
    if (!brake) {                                          /* release the acceleration, then hold up to the end point */
        if (!za && put_piece(out, cap, &m, s, r->V, A, a > 0.0 ? -J : J, fabs(a) / J, &left))
            return -1;
    } else if (a < 0.0 && !za && sqrt(fmax(J * (v - w) + 0.5 * a * a, 0.0)) <= -a) {   /* known phase: the final release */
        if (put_piece(out, cap, &m, s, r->V, A, J, -a / J, &left))
            return -1;
    } else {
        /* cruise: if releasing the present acceleration first (no time where a == 0) still leaves room before the braking point */
        double xr = x, vr = v, ar = a, slack;

        if (!za)
            chk_eval(x, v, a, a > 0.0 ? -J : J, fabs(a) / J, &xr, &vr, &ar);
        slack = (r->x_end - 2.0 * zone_w) - xr - tp3g_curve_D(vr, w, A, J);    /* B2: the braking ends clear of the anchor window */
        v0 = v;
        a0 = a;
        if (slack > 0.0 && vr > w) {
            if (!za && put_piece(out, cap, &m, s, r->V, A, a > 0.0 ? -J : J, fabs(a) / J, &left))
                return -1;
            if (put_piece(out, cap, &m, s, r->V, A, 0.0, slack / vr, &left))
                return -1;
            v0 = vr;                                       /* planning values of the braking that follows: from a = 0 */
            a0 = 0.0;
        }
        if ((v0 - w + (a0 * a0 - 2.0 * A * A) / (2.0 * J)) / A > 0.0) {            /* with a constant-deceleration section */
            if (put_piece(out, cap, &m, s, r->V, A, -J, fmax(0.0, (a0 + A) / J), &left) ||
                put_piece(out, cap, &m, s, r->V, A, 0.0, (v0 - w + (a0 * a0 - 2.0 * A * A) / (2.0 * J)) / A, &left) ||
                put_piece(out, cap, &m, s, r->V, A, J, A / J, &left))
                return -1;
        } else {
            p = sqrt(fmax(J * (v0 - w) + 0.5 * a0 * a0, 0.0));
            if (put_piece(out, cap, &m, s, r->V, A, -J, (a0 + p) / J, &left) || put_piece(out, cap, &m, s, r->V, A, J, p / J, &left))
                return -1;
        }
    }
    if (left > 0.0) {                                      /* the hold to the end point: j = 0 from the evaluated state, nothing overwritten */
        const double h = s[1] > 0.0 ? (r->x_end - s[0]) / s[1] : left;

        if (h > 0.0 && put_piece(out, cap, &m, s, r->V, A, 0.0, h, &left))
            return -1;
    }
    if (m == 0 && left > 0.0 && s[0] < r->x_end)           /* never "end point reached" with no word while x is short of it (no progress): refused */
        return -1;
    *n = m;
    end_state[0] = s[0];
    end_state[1] = s[1];
    end_state[2] = s[2];
    *T_left = left > 0.0 ? left : 0.0;
    return left > 0.0 ? 1 : 0;
}

int tp3g_curve_step_way(const tp3g_curve *c, const tp3g_curve_rows *rows, uint64_t row_id, double x, double v, double a, double T, const tp3g_curve_lim *left_row,
                        tp3g_curve_piece *out, int cap, int *n, double end_state[3], double *T_left)
{
    const tp3g_curve_ramp *r = &c->carried.ramp;
    double s[3] = { x, v, a }, left = T, tr, es[3], rest;
    int m = 0, m2, rc;

    *n = 0;
    if (!c->valid || c->carried.end_row_id == TP3G_CURVE_NO_ROW || row_id < c->first || row_id >= c->end)
        return -1;
    if (!(c->carried.c9_active && a > HALF_DA && row_id <= c->carried.c9_target_row))   /* past row m only a word residue of a is left: the hold carries it */
        return tp3g_curve_step_pieces(r, chk_win_w(r->x_end), x, v, a, T, out, cap, n, end_state, T_left);
    if (!(T > 0.0 && T <= DBL_MAX) || !rows || !(v >= 0.0))
        return -1;
    tr = a / c->carried.c9_Jr;
    if (put_piece(out, cap, &m, s, r->V, a, -c->carried.c9_Jr, tr, &left))
        return -1;
    if (m && !release_rows_ok(c, rows, row_id, touched_row(c, row_id, s[0]), x, v, a, out[0].j, out[0].h, left_row))
        return -1;
    if (left > 0.0) {                                      /* the release is done inside this step: the ramp's own phases follow */
        rc = tp3g_curve_step_pieces(r, chk_win_w(r->x_end), s[0], s[1], s[2], left, out + m, cap - m, &m2, es, &rest);
        if (rc < 0)
            return -1;
        *n = m + m2;
        end_state[0] = es[0];
        end_state[1] = es[1];
        end_state[2] = es[2];
        *T_left = rest;
        return rc;
    }
    *n = m;
    end_state[0] = s[0];
    end_state[1] = s[1];
    end_state[2] = s[2];
    *T_left = 0.0;
    return 0;
}
