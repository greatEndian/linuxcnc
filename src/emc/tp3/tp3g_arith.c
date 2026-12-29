/* tp3g_arith.c: stage 2, S1.1a (see tp3g_arith.h). Each expression keeps the Python source's association, left to right. */
#include <math.h>
#include <string.h>
#include "tp3g_arith.h"
#include "tp3g_msg.h"
#include "tp3g_tab.h"


void tp3g_integ(double x, double v, double a, const tp3g_pc *p, int n, double out[3])
{
    int k;

    for (k = 0; k < n; k++) {
        double j = p[k].j, h = p[k].h;
        if (h > 0.0) {
            /* x, v, a = x + v*h + a*h*h/2.0 + j*h**3/6.0, v + a*h + j*h*h/2.0, a + j*h (all from the old x, v, a) */
            double x2 = x + v * h + a * h * h / 2.0 + j * pow(h, 3.0) / 6.0;
            double v2 = v + a * h + j * h * h / 2.0;
            double a2 = a + j * h;
            x = x2;
            v = v2;
            a = a2;
        }
    }
    out[0] = x;
    out[1] = v;
    out[2] = a;
}

int tp3g_step_state(double x, double v, double a, double ap, double out[4])
{
    const double T = TP3G_T;
    double j = (ap - a) / T;
    double ds = v * T + a * T * T / 2.0 + j * pow(T, 3.0) / 6.0;
    double v2 = v + a * T + j * T * T / 2.0;
    int c0 = 0;

    if (-TP3G_VNEG < v2 && v2 < 0.0) {
        v2 = 0.0;
        c0 = 1;
    }
    out[0] = x + ds;
    out[1] = v2;
    out[2] = ap;
    out[3] = j;
    return c0;
}

double tp3g_d_stop(double v, double a, double A, double J)
{
    double w = v + a * a / (2.0 * J);
    double D0;

    if (w < 0.0)
        w = 0.0;
    if (w <= A * A / J)
        D0 = w * sqrt(w / J);
    else
        D0 = w * w / (2.0 * A) + w * A / (2.0 * J);
    return D0 + w * a / J - a * a * a / (6.0 * J * J);
}

static void sp_raw(double v, double a, double A, double J, tp3g_pc ph[3])
{
    double w = tp3g_pymax(v + a * a / (2.0 * J), 0.0);
    double q = tp3g_pymin(sqrt(J * w), A);
    double t1 = tp3g_pymax((a + q) / J, 0.0);
    double t2 = (q >= A) ? tp3g_pymax((w - q * q / J) / A, 0.0) : 0.0;
    double t3 = (a + q >= 0.0) ? tp3g_pymax(q / J, 0.0) : tp3g_pymax(-a / J, 0.0);

    ph[0].j = -J;
    ph[0].h = t1, TP3G_PO(ph[0]);
    ph[1].j = 0.0;
    ph[1].h = t2, TP3G_PO(ph[1]);
    ph[2].j = J;
    ph[2].h = t3, TP3G_PO(ph[2]);
}

/* a first braking phase 0 < t1 < TP3G_H_MIN is rounding noise. Stretch it exactly to TP3G_H_MIN at the lower
 * jerk J' = (a + q) / TP3G_H_MIN (same acceleration change, 0 < J' <= J, |a| <= q <= A), then stop from the reached state with
 * the same phases (their t1 is 0 there:  OPTA.tsv, 0 re-dust in 20,000 states). The stretched phase and the rest fit the
 * three slots. If the rest's t1 is not exactly 0 the original phases are kept and tp3g_od66_left counts it (reported). */
long tp3g_od66_stretch, tp3g_od66_left, tp3g_i757_land;

void tp3g_stop_phases(double v, double a, double A, double J, tp3g_pc ph[3])
{
    const double H = TP3G_H_MIN;
    tp3g_pc r[3];
    double q, jp, v1, a1;

    sp_raw(v, a, A, J, ph);
    if (!(ph[0].h > 0.0 && ph[0].h < H))
        return;
    q = tp3g_pymin(sqrt(J * tp3g_pymax(v + a * a / (2.0 * J), 0.0)), A);
    jp = (a + q) / H;
    v1 = v + (a * H - jp * H * H / 2.0);
    a1 = a - jp * H;
    sp_raw(v1, a1, A, J, r);
    if (r[0].h != 0.0 || !(jp > 0.0 && jp <= J)) {
        tp3g_od66_left++;
        return;
    }
    /* with no coast the stretch reaches a1 = -q at a v1 below a1 * a1 / (2 J) by (H - t1) (2 q - J t1) / 2 (sympy), so
     * r's t1 is clamped to 0 and its ph[2] (t3 = -a1 / J, :90) ends a at 0 but v below 0 (k8b_059 N6 row 1596: -1.00015e-9 mm/s). Land
     * exactly instead: (j0, H) then (+J, -a2 / J), j0 the root of v + a H + j0 H^2 / 2 = (a + j0 H)^2 / (2 J) with a + j0 H < 0, clamped
     * to [-J, J]: end a = 0 and end v = 0 in real arithmetic. A coasting stop (r[1].h > 0) or a1 + q1 >= 0 keeps its bytes. */
    q = tp3g_pymin(sqrt(J * tp3g_pymax(v1 + a1 * a1 / (2.0 * J), 0.0)), A);
    if (r[1].h == 0.0 && a1 + q < 0.0) {
        double d = J * J * H * H + 8.0 * J * v + 4.0 * J * a * H, a2;

        if (d >= 0.0) {
            double j0 = tp3g_pymin(tp3g_pymax(((J * H - sqrt(d)) / 2.0 - a) / H, -J), J);

            a2 = a + j0 * H;
            if (a2 < 0.0 && -a2 / J >= H) {
                ph[0].j = j0;
                ph[0].h = H, TP3G_PO(ph[0]);
                ph[1] = r[1];
                ph[2].j = J;
                ph[2].h = -a2 / J, TP3G_PO(ph[2]);
                tp3g_i757_land++;
                return;
            }
        }
    }
    ph[0].j = -jp;
    ph[0].h = H, TP3G_PO(ph[0]);
    ph[1] = r[1];
    ph[2] = r[2];
    tp3g_od66_stretch++;
}

int tp3g_h6_integrate(double v, double a, const tp3g_pc *ph, int n, double left, double out[3])
{
    double ds = 0.0;
    int k;

    for (k = 0; k < n; k++) {
        double j = ph[k].j, dur = ph[k].h, h;
        if (dur <= 0.0 || left <= 0.0)
            continue;
        h = tp3g_pymin(dur, left);
        ds = ds + (v * h + a * h * h / 2.0 + j * h * h * h / 6.0);
        v = v + (a * h + j * h * h / 2.0);
        a = a + j * h;
        left = left - h;
    }
    out[0] = ds;
    out[1] = v;
    out[2] = a;
    return left > 0.0;
}


int tp3g_pad_rest(const tp3g_pc *in, int n, tp3g_pc *out, int cap, double *tot)
{
    const double T = TP3G_T;
    double s = 0.0;
    int k;

    for (k = 0; k < n; k++)            /* sum(h for (j, h) in pcs): tp3g_sum's order */
        s = s + in[k].h;
    *tot = s;
    if (n + 1 > cap)
        return -1;
    for (k = 0; k < n; k++)
        out[k] = in[k];
    if (s < T - 1e-12) {
        out[n].j = 0.0;
        out[n].h = T - s, TP3G_PO(out[n]);
        return n + 1;
    }
    return n;
}

/* S1.4b (P41) gen2.py:185-214 arme_T: the deadbeat speed law toward vt (capped at V - J Tg^2 / 2), clamped to a +- J Tg and +- A, the hard
 * landing and the cap arc. math.sqrt's argument is hT^2 + 2 J xx with xx >= 0 and J > 0 (the table guard): never negative (C1, C2). */
static double arme_arc(double hT, double J, double xx)
{
    return -hT + sqrt(hT * hT + 2.0 * J * xx);
}

/*  (B, C ): the V-cap landing from above. Per arme_T call with a table: [0] landed by the 2-step law,
 * [1] xc < -J Tg^2 (out of range), then one count per failed guard clause: [2] |j1| > J (alpha + s > 1 or alpha < -(1 + s)), [3] the
 * step-1 interior peak above V, [4] s J Tg > A, [5] the step-2 limits at the predicted state (V2 < v1 or J2 < s J; C B1),
 * [6] calls in range that kept today's law (any clause failed), [7] landings entered with a <= 0 (the ladder proxy, C B2). */
long tp3g_vcap_cnt[TP3G_VCAP_NC];

/* -J Tg^2 <= xc < 0: 1 if the 2-step landing ap = xc / Tg is inside the guard (it then lands on (Vcap, 0) in 2 steps, v <= V at every
 * point, |j| <= J, |a| <= A, and step 2's limits allow it), else 0 (today's 2 xc / Tg bound is kept). */
static int vcap_guard(const tp3g_tab *t, double x, double v, double a, double J, double A, double Tg, double xc)
{
    double s = -xc / (J * Tg * Tg), al = a / (J * Tg), j1, x1, v1, l2[3];
    int ok = 1;

    if (al + s > 1.0 || al < -(1.0 + s))
        ok = 0, tp3g_vcap_cnt[2]++;
    if (a > 0.0 && al * (1.0 - s) < s * (2.0 * s - 1.0))
        ok = 0, tp3g_vcap_cnt[3]++;
    if (s * J * Tg > A)
        ok = 0, tp3g_vcap_cnt[4]++;
    j1 = (xc / Tg - a) / Tg;
    x1 = x + v * Tg + a * Tg * Tg / 2.0 + j1 * Tg * Tg * Tg / 6.0;
    v1 = v + a * Tg + j1 * Tg * Tg / 2.0;
    tp3g_limits(t, x1, v1, xc / Tg, l2);
    if (l2[2] < v1 || l2[0] < s * J)
        ok = 0, tp3g_vcap_cnt[5]++;
    if (ok) {
        tp3g_vcap_cnt[0]++;
        if (a <= 0.0)
            tp3g_vcap_cnt[7]++;
    } else
        tp3g_vcap_cnt[6]++;
    return ok;
}

#define UDG_CAP(t, x0, v, a, vt, J, A, V, Tg, ap, lo, hi, xc, r)


/* t == NULL: today's law exactly (no landing from above, nothing counted) */
double tp3g_arme_Tl(const tp3g_tab *t, double x0, double v, double a, double vt, double J, double A, double V, double Tg)
{
    double Vcap = V - J * Tg * Tg / 2.0, hT, x, ax, m, ap, lo, hi, xl, r, xc;

    vt = tp3g_pymin(vt, Vcap);
    hT = J * Tg / 2.0;
    x = (vt - v) - a * Tg / 2.0;
    ax = fabs(x);
    m = tp3g_pymin(ax / Tg, arme_arc(hT, J, ax));
    ap = x >= 0 ? m : -m;
    lo = a - J * Tg;
    hi = a + J * Tg;
    if (-A > lo)
        lo = -A;
    if (A < hi)
        hi = A;
    xl = v + a * Tg / 2.0;
    r = xl >= 0 ? -arme_arc(hT, J, xl) : -2.0 * xl / Tg;
    if (r > lo)
        lo = r;
    xc = (Vcap - v) - a * Tg / 2.0;
    if (xc >= 0)
        r = arme_arc(hT, J, xc);
    else if (t && xc >= -J * Tg * Tg && vcap_guard(t, x0, v, a, J, A, Tg, xc))
        r = xc / Tg;                                              /* the 2-step landing, the deadbeat's own bound */
    else {
        if (t && xc < -J * Tg * Tg)
            tp3g_vcap_cnt[1]++;
        r = 2.0 * xc / Tg;
    }
    if (r < hi)
        hi = r;
    if (lo > hi)
        hi = lo;
    UDG_CAP(t, x0, v, a, vt, J, A, V, Tg, ap, lo, hi, xc, r) return ap < lo ? lo : ap > hi ? hi : ap;
}
