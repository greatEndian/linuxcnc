/********************************************************************
* Description: tp3_run.c
*   Short lines as one curve: see tp3_run.h. Planner process only.
*
*   The way s runs along the programmed lines; the curve is a function of
*   it, point, direction and bend fit at every border of its pieces.
*
*   1. The line i between two points can be the chord of a smooth curve:
*      then a flat arc of the bend k_i, the mean of the bends at its two
*      points, stands for it. B is the lines with these arcs on them. Its
*      second derivative is k_i along line i, and what is left of the
*      corner, r_j, at the point j.
*   2. C(s) = sum of B(s + h z) w(z) over z = -1 .. 1,
*      w = 105/64 (1 - z^2)^2 (1 - 3 z^2). All its sums are polynomials.
*   3. h, the half width: at every point as wide as the wanted feed needs,
*      no wider than the tolerance allows; between the points it changes by
*      RUN_SLOPE of the way at most. At its first and last line the run is
*      on the line itself.
*   4. Places every RUN_STEP h, degree 5 between them; the distance of a
*      piece from the lines is bounded, too far = narrower or shorter.
*   5. This average is the start of a faster curve through as many places:
*      see fast().
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#include <math.h>
#include <string.h>

#include "tp3_blend.h"
#include "tp3_run.h"

#define RUN_MOST 1.0            /* the curve stays within the tolerance */
#define RUN_USE (0.95 * RUN_MOST)       /* so much of it an average may use, the rest is for the pieces between its places */
#define RUN_STEP 1.0            /* from place to place, in half widths */
#define RUN_SLOPE 0.5           /* the half width changes by this much of the way at most */
#define RUN_DOWN 0.85           /* the next narrower width that is tried, */
#define RUN_UP 1.7              /* and the next wider one; where that is too wide its square root, and so on down to RUN_FINE */
#define RUN_FINE 1.1
#define RUN_FA 0.5              /* a bend is easy when it takes no more than this share of the acceleration, */
#define RUN_FJ 0.25             /* and its change no more than this of the jerk: the shares of tpnLimitCaps */
#define RUN_TRIES 16            /* attempts for one piece; every second one halves it */
#define RUN_OFF 1e-6            /* mm: no border of a piece this close to a programmed point, so a line always ends inside a piece */
#define RUN_ENDS ((int)(sizeof ((tp3_rpiece *)0)->end / sizeof (double)))
#define RUN_LAID (RUN_MOST - 1e-6)      /* so far out a piece may be when it is laid: its start can still move by a rest of rounding, to where the piece before it ends */

tp3_run_stats_t tp3_run_stats;

/* w(z) and its sums, all for q = |z| in 0 .. 1 */
#define WC (105.0 / 64.0)
#define WM (WC / 24.0)          /* from 0 to 1 of q w, and of 1/2 - w0 */

static double wt(double q)      /* w */
{
    const double x = q * q;
    return WC * (1.0 + x * (-5.0 + x * (7.0 - 3.0 * x)));
}

static double w0(double q)      /* from 0 to q of w */
{
    const double x = q * q;
    return WC * q * (1.0 + x * (-5.0 / 3.0 + x * (7.0 / 5.0 - 3.0 / 7.0 * x)));
}

static double w1(double q)      /* of q w */
{
    const double x = q * q;
    return WC * x * (0.5 + x * (-1.25 + x * (7.0 / 6.0 - 0.375 * x)));
}

static double w2(double q)      /* of q^2 w */
{
    const double x = q * q;
    return WC * q * x * (1.0 / 3.0 + x * (-1.0 + x * (1.0 - x / 3.0)));
}

static double ws(double q)      /* of 1/2 - w0 */
{
    const double x = q * q;
    return 0.5 * q - WC * x * (0.5 + x * (-5.0 / 12.0 + x * (7.0 / 30.0 - 3.0 / 56.0 * x)));
}

static double wg(double q)      /* of WM - ws */
{
    const double x = q * q;
    return WM * q - 0.25 * x + WC * q * x * (1.0 / 6.0 + x * (-1.0 / 12.0 + x * (1.0 / 30.0 - x / 168.0)));
}

static double wh(double q)      /* of WM - w1 */
{
    const double x = q * q;
    return WM * q - WC * q * x * (1.0 / 6.0 + x * (-0.25 + x * (1.0 / 6.0 - x / 24.0)));
}

static const tp3_rline *line(const tp3_run *r, unsigned i)
{
    return &r->q[i % TP3_RUN_LINES];
}

static int open_end(const tp3_run *r)
{
    return !(r->end < HUGE_VAL);
}

/* up to here everything about the lines is known. The bend of a line needs the next line, what is left of a corner the one behind that */
static double known(const tp3_run *r)
{
    return open_end(r) ? line(r, r->n - 1)->s : HUGE_VAL;
}

/* the line at s: the last one that begins at or before it */
static unsigned at(const tp3_run *r, double s)
{
    unsigned a = r->lo, b = r->n - 1;
    while (a < b) {
        const unsigned m = a + (b - a + 1) / 2;
        if (line(r, m)->s <= s) {
            a = m;
        } else {
            b = m - 1;
        }
    }
    return a;
}

static double part(double x)    /* z, cut at the window */
{
    return x < -1.0 ? -1.0 : x > 1.0 ? 1.0 : x;
}

static double odd(double (*f)(double), double z)
{
    return z < 0.0 ? -f(-z) : f(z);
}

static double norm(const tp3_run *r, const tpn_vec *d)  /* in tolerances */
{
    double x = 0.0;
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        const double y = r->w.v[i] * d->v[i];
        x += y * y;
    }
    return sqrt(x);
}

static void add(tpn_vec *d, double c, const tpn_vec *a)
{
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        d->v[i] += c * a->v[i];
    }
}

/* where the average over s - h .. s + h lies beside the line at s; its length in tolerances */
static double beside(const tp3_run *r, double s, double h, tpn_vec *d)
{
    const tp3_rline *l = line(r, at(r, s));
    const double x = s - l->s;
    unsigned i;
    memset(d, 0, sizeof *d);
    add(d, -0.5 * x * (l->L - x), &l->k);
    for (i = at(r, s - h); i < r->n; i++) {
        double za, zb;
        l = line(r, i);
        if (l->s >= s + h) {
            break;
        }
        za = part((l->s - s) / h);
        zb = part((l->s + l->L - s) / h);
        add(d, h * h * (odd(wg, zb) - odd(wg, za)), &l->k);
        if (i + 1 < r->n && fabs(zb) < 1.0) {
            add(d, h * (WM - ws(fabs(zb))), &l->r);
        }
    }
    return norm(r, d);
}

/* the bend of the average there, for a width that does not change */
static void bend(const tp3_run *r, double s, double h, tpn_vec *k)
{
    unsigned i;
    memset(k, 0, sizeof *k);
    for (i = at(r, s - h); i < r->n; i++) {
        const tp3_rline *l = line(r, i);
        double za, zb;
        if (l->s >= s + h) {
            break;
        }
        za = part((l->s - s) / h);
        zb = part((l->s + l->L - s) / h);
        add(k, odd(w0, zb) - odd(w0, za), &l->k);
        if (i + 1 < r->n && fabs(zb) < 1.0) {
            add(k, wt(fabs(zb)) / h, &l->r);
        }
    }
}

/* is the average of this width easy enough around s for the speed v? */
static int calm(const tp3_run *r, double s, double h, double v)
{
    tpn_vec a, b, c;
    int i;
    bend(r, s - 0.5 * h, h, &a);
    bend(r, s, h, &b);
    bend(r, s + 0.5 * h, h, &c);
    for (i = 0; i < TPN_NAX; i++) {
        const double most = fmax(fabs(a.v[i]), fmax(fabs(b.v[i]), fabs(c.v[i])));
        const double rate = fmax(fabs(b.v[i] - a.v[i]), fabs(c.v[i] - b.v[i])) / (0.5 * h);
        if (v * v * most > RUN_FA * r->ax.acc[i] || v * v * v * rate > RUN_FJ * r->ax.jerk[i]) {
            return 0;
        }
    }
    return 1;
}

/* is the average of this width inside the tolerance at s? */
static int within(const tp3_run *r, double s, double h)
{
    tpn_vec d;
    return beside(r, s, h, &d) <= RUN_USE;
}

/* is the width *h enough at the point at the end of line j? 1 = yes: the average is easy with it and with every wider one that the points and the tolerance allow, and *h becomes the widest of them. A wider
 * average reaches farther: where it is not easy there are corners near the point that need a wide average, and by RUN_SLOPE a narrow width here would take it from them (three points in a row on a path
 * of rounded coordinates). Where all of them are easy the path is as good as straight, the wide average lies on it, and the pieces, which are as long as the average is wide, are not one line each.
 * 0 = no, -1 = more lines are needed to say */
static int enough(const tp3_run *r, unsigned j, double s, double *h, double v)
{
    double x, best = *h;
    if (!calm(r, s, best, v)) {
        return 0;
    }
    for (x = RUN_UP * best; x <= r->reach && at(r, s + 1.5 * x) - j <= TP3_RUN_SIDE && j - at(r, s - 1.5 * x) <= TP3_RUN_SIDE; x *= RUN_UP) {
        if (s + 1.5 * x > known(r)) {
            return -1;
        }
        if (!within(r, s, x)) {
            break;
        }
        if (!calm(r, s, x, v)) {
            return 0;
        }
        best = x;
    }
    *h = best;
    return 1;
}

/* the widest half width that the reach and the points behind allow at the point at the end of line j, at s */
static double widest_back(const tp3_run *r, unsigned j, double s)
{
    return j >= r->lo + TP3_RUN_SIDE ? fmin(r->reach, (s - line(r, j - TP3_RUN_SIDE)->s) / 1.5) : r->reach;
}

/* the half width at the point at the end of line j. 0: more lines are needed for it */
static int width_at(tp3_run *r, unsigned j)
{
    tp3_rline *l = &r->q[j % TP3_RUN_LINES];
    const tp3_rline *m;
    double s, h, v, f = RUN_UP;
    int i;
    if (l->a >= 0.0) {
        return 1;
    }
    if (j + 1 >= r->n) {
        return 0;
    }
    m = line(r, j + 1);
    s = m->s;
    v = fmin(l->f.want, m->f.want);
    h = fmin(0.5 * (l->L + m->L), r->reach);
    if (s + 1.5 * h > known(r)) {
        return 0;
    }
    /* The search below ends at the widest width that the points and the tolerance allow, whether the average is easy or not, and it looks at some ten widths for that, twice: once in vain, one line
     * too early. On a dense path that width is the same from point to point. So where the point before has it, or nearly: the search's own steps up are taken at once, each width tested one time, and calm()
     * is asked only where a finer step can still follow; where a step needs lines that are not known yet, this point waits for them. Everywhere else the search decides as before */
    if (j > r->lo && line(r, j - 1)->a > 0.0) {
        double x = widest_back(r, j, s);
        if (RUN_UP * line(r, j - 1)->a >= x) {
            const int there = j + TP3_RUN_SIDE + 1 < r->n;
            if (there) {
                x = fmin(x, (line(r, j + TP3_RUN_SIDE + 1)->s - s) / 1.5 * (1.0 - 1e-12));
            }
            if (x >= h && (there ? at(r, s + 1.5 * x) - j <= TP3_RUN_SIDE && j - at(r, s - 1.5 * x) <= TP3_RUN_SIDE : open_end(r)) && (l->inside > 0.0 || within(r, s, h))) {
                double w = fmax(h, l->inside), g = l->step, asked = g > 0.0 ? w : 0.0;
                for (; g == 0.0 && RUN_UP * w <= x; w = RUN_UP * w) {
                    if (s + 1.5 * (RUN_UP * w) > known(r)) {
                        l->inside = w;
                        return 0;
                    }
                    if (!within(r, s, RUN_UP * w)) {
                        break;
                    }
                }
                for (g = g > 0.0 ? g : sqrt(RUN_UP); g > RUN_FINE; g = sqrt(g)) {
                    if (g * w <= x) {
                        if (w != asked && calm(r, s, w, v)) {
                            break;
                        }
                        asked = w;
                        if (s + 1.5 * (g * w) > known(r)) {
                            l->inside = w;
                            l->step = g;
                            return 0;
                        }
                        if (within(r, s, g * w)) {
                            w = g * w;
                        }
                    }
                }
                l->a = w;
                return 1;
            }
        }
    }
    if (!within(r, s, h)) {
        i = 0;
        do {
            h *= RUN_DOWN;
            tp3_run_stats.tries++;
        } while (++i < 100 && !within(r, s, h));
    } else {
        int e;
        while ((e = enough(r, j, s, &h, v)) == 0) {
            double x = h;
            for (; f > RUN_FINE; f = sqrt(f)) {
                x = f * h;
                tp3_run_stats.tries++;
                if (x > r->reach || at(r, s + 1.5 * x) - j > TP3_RUN_SIDE || j - at(r, s - 1.5 * x) > TP3_RUN_SIDE) {
                    continue;
                }
                if (s + 1.5 * x > known(r)) {
                    return 0;
                }
                if (within(r, s, x)) {
                    break;
                }
            }
            if (!(f > RUN_FINE)) {
                break;
            }
            h = x;
        }
        if (e < 0) {
            return 0;
        }
    }
    l->a = h;
    return 1;
}

/* the half width at s. 0: more lines are needed for it */
static int width(tp3_run *r, double s, double *h)
{
    const unsigned i = at(r, s);
    const double seen = known(r);
    double x = fmin(r->reach, s + r->first), d;
    unsigned j;
    int k;
    if (r->lo > 0) {
        x = fmin(x, s - line(r, r->lo)->s);     /* the lines before it are gone */
    }
    if (!open_end(r)) {
        x = fmin(x, r->end - s + line(r, r->n - 1)->L);
    }
    for (k = 0; k < r->nnar; k++) {
        x = fmin(x, r->nar[k].a + RUN_SLOPE * fabs(r->nar[k].s - s));
    }
    for (j = i; j + 1 < r->n; j++) {            /* the points behind it */
        d = line(r, j + 1)->s - s;
        if (RUN_SLOPE * d >= x) {
            break;
        }
        if (!width_at(r, j)) {
            return 0;
        }
        x = fmin(x, line(r, j)->a + RUN_SLOPE * d);
    }
    for (j = i; j > r->lo; j--) {               /* and before it */
        d = s - line(r, j)->s;
        if (RUN_SLOPE * d >= x) {
            break;
        }
        if (!width_at(r, j - 1)) {
            return 0;
        }
        x = fmin(x, line(r, j - 1)->a + RUN_SLOPE * d);
    }
    if (open_end(r) && s + x / RUN_SLOPE > seen) {
        return 0;                               /* a line to come, or the end of the run, could still make it narrower */
    }
    *h = x;
    return 1;
}

static void narrow(tp3_run *r, double s, double a)
{
    if (r->nnar == TP3_RUN_NARROW) {            /* the oldest one lies farthest back */
        memmove(&r->nar[0], &r->nar[1], (TP3_RUN_NARROW - 1) * sizeof r->nar[0]);
        r->nnar--;
    }
    r->nar[r->nnar].s = s;
    r->nar[r->nnar++].a = a;
    tp3_run_stats.narrowed++;
}

/* point, direction and bend of the curve at s. 0: more lines are needed for it */
static int place(tp3_run *r, double s, tp3_rknot *k)
{
    const tp3_rline *l;
    double h, a, b, e, x, h1;
    tpn_vec d;
    unsigned i;
    if (!width(r, s, &h)) {
        return 0;
    }
    x = h;
    while (beside(r, s, h, &d) > RUN_USE && h > 1e-9) {         /* between two points as well */
        h *= RUN_DOWN;
    }
    if (h < x) {
        narrow(r, s, h);
    }
    e = 1e-3 * h;
    a = fmax(s - e, 0.0);
    b = open_end(r) ? s + e : fmin(s + e, r->end);
    if (!width(r, a, &x) || !width(r, b, &h1)) {
        return 0;
    }
    h1 = (h1 - x) / (2.0 * e);                  /* how fast the width changes here */
    l = line(r, at(r, s));
    x = s - l->s;
    k->s = s;
    k->h = h;
    k->p = l->p;
    add(&k->p, x, &l->t);
    add(&k->p, 1.0, &d);
    k->t = l->t;
    add(&k->t, x - 0.5 * l->L, &l->k);
    memset(&k->k, 0, sizeof k->k);
    for (i = at(r, s - h); i < r->n; i++) {
        double za, zb, qa, qb, sa, sb;
        l = line(r, i);
        if (l->s >= s + h) {
            break;
        }
        za = part((l->s - s) / h);
        zb = part((l->s + l->L - s) / h);
        qa = fabs(za);
        qb = fabs(zb);
        sa = za < 0.0 ? -1.0 : 1.0;
        sb = zb < 0.0 ? -1.0 : 1.0;
        add(&k->t, h * (ws(qb) - ws(qa) + h1 * (sb * wh(qb) - sa * wh(qa))), &l->k);
        add(&k->k, sb * w0(qb) - sa * w0(qa) + 2.0 * h1 * (w1(qb) - w1(qa)) + h1 * h1 * (sb * w2(qb) - sa * w2(qa)), &l->k);
        if (i + 1 < r->n && qb < 1.0) {
            add(&k->t, sb * (0.5 - w0(qb)) + h1 * (WM - w1(qb)), &l->r);
            add(&k->k, (1.0 + h1 * zb) * (1.0 + h1 * zb) * wt(qb) / h, &l->r);
        }
    }
    return 1;
}

/* the largest distance between the piece b (from s0 on) and the line at the same way, on its part from x0 to x1 (within line l): a polynomial, bounded by its Bernstein form; in tolerances */
static double part_off(const tp3_run *r, const tpn_blend *b, double s0, const tp3_rline *l, double x0, double x1)
{
    static const double c5[6] = { 1.0, 5.0, 10.0, 10.0, 5.0, 1.0 };
    const double u = x0 / b->H, w = (x1 - x0) / b->H;
    double e[6][TPN_NAX], most = 0.0;
    int i, j, n;
    for (i = 0; i < TPN_NAX; i++) {
        double c[6], y = 1.0;
        for (n = 0; n < 6; n++) {
            c[n] = b->c[n][i];
        }
        for (n = 0; n < 5; n++) {               /* the polynomial from u on (Horner, step by step) */
            for (j = 4; j >= n; j--) {
                c[j] += u * c[j + 1];
            }
        }
        for (n = 0; n < 6; n++) {
            e[n][i] = c[n] * y;                 /* and over a way of w as 1 */
            y *= w;
        }
        e[0][i] -= l->p.v[i] + (s0 + x0 - l->s) * l->t.v[i];
        e[1][i] -= (x1 - x0) * l->t.v[i];
    }
    for (n = 0; n < 6; n++) {
        tpn_vec d;
        double y;
        for (i = 0; i < TPN_NAX; i++) {
            double binom = 1.0;
            d.v[i] = 0.0;
            for (j = 0; j <= n; j++) {          /* b_n = sum of C(n, j) / C(5, j) e_j */
                d.v[i] += binom / c5[j] * e[j][i];
                binom = binom * (n - j) / (j + 1);
            }
        }
        y = norm(r, &d);
        if (!(y <= 1e30)) {
            return HUGE_VAL;
        }
        most = fmax(most, y);
    }
    return most;
}

/* the lines that end inside the piece, and its largest distance from the lines. HUGE_VAL: more lines end in it than a piece can carry */
static double piece_off(const tp3_run *r, tp3_rpiece *o)
{
    const double H = o->b.H;
    double x = 0.0, most = 0.0;
    unsigned i = at(r, o->s0);
    o->first = i;
    o->nend = 0;
    for (;; i++) {
        const tp3_rline *l = line(r, i);
        const int last = i + 1 >= r->n || l->s + l->L - o->s0 >= H;
        const double to = last ? H : l->s + l->L - o->s0;
        const int n = (int)fmax(1.0, ceil(4.0 * (to - x) / H));
        int m;
        for (m = 0; m < n; m++) {
            most = fmax(most, part_off(r, &o->b, o->s0, l, x + (to - x) * m / n, x + (to - x) * (m + 1) / n));
        }
        if (last) {
            return most;
        }
        if (o->nend == RUN_ENDS) {
            return HUGE_VAL;
        }
        o->end[o->nend++] = to;
        x = to;
    }
}

void tp3_run_begin(tp3_run *r, const tpn_vec *p, const tpn_vec *t, double L, const tp3_rfeed *f, const tpn_vec *w, const tpn_axlim *ax, double reach)
{
    tp3_rline *l = &r->q[0];
    r->lo = 0;
    r->n = 1;
    r->end = HUGE_VAL;
    r->first = L;
    r->w = *w;
    r->ax = *ax;
    r->reach = reach;
    r->nnar = 0;
    r->npl = -1;
    r->give = 0;
    memset(l, 0, sizeof *l);
    l->L = L;
    l->f = *f;
    l->p = *p;
    l->t = *t;
    l->a = -1.0;
    memset(&r->at, 0, sizeof r->at);
    r->at.p = *p;
    r->at.t = *t;
    r->at.h = -1.0;             /* known with the lines that follow */
    tp3_run_stats.runs++;
    tp3_run_stats.lines++;
}

/* what is left of the corner between the lines i and i + 1 */
static void rest(tp3_run *r, unsigned i)
{
    tp3_rline *l = &r->q[i % TP3_RUN_LINES];
    const tp3_rline *m = line(r, i + 1);
    l->r = m->t;
    add(&l->r, -1.0, &l->t);
    add(&l->r, -0.5 * l->L, &l->k);
    add(&l->r, -0.5 * m->L, &m->k);
}

int tp3_run_add(tp3_run *r, const tpn_vec *p, const tpn_vec *t, double L, const tp3_rfeed *f)
{
    const unsigned i = r->n;
    tp3_rline *l = &r->q[i % TP3_RUN_LINES], *b;
    if (i - r->lo >= TP3_RUN_LINES || !open_end(r)) {
        return -1;
    }
    b = &r->q[(i - 1) % TP3_RUN_LINES];
    memset(l, 0, sizeof *l);
    l->s = b->s + b->L;
    l->L = L;
    l->f = *f;
    l->p = *p;
    l->t = *t;
    l->a = -1.0;
    r->n++;
    if (i >= 2) {               /* now the line before it has both its points: the arc that stands for it, as far as it can be a chord within the tolerance */
        const tp3_rline *a = line(r, i - 2);
        double high;
        int k;
        for (k = 0; k < TPN_NAX; k++) {
            b->k.v[k] = (b->t.v[k] - a->t.v[k]) / (a->L + b->L) + (t->v[k] - b->t.v[k]) / (b->L + L);
        }
        high = norm(r, &b->k) * b->L * b->L / 8.0;
        high = 2.0 - 2.0 * high;                /* all of it up to half the tolerance, none from the whole on */
        high = high < 0.0 ? 0.0 : high > 1.0 ? 1.0 : high;
        for (k = 0; k < TPN_NAX; k++) {
            b->k.v[k] *= high;
        }
        rest(r, i - 2);
    }
    tp3_run_stats.lines++;
    return 0;
}

void tp3_run_end(tp3_run *r, double on)
{
    tp3_rline *l = &r->q[(r->n - 1) % TP3_RUN_LINES];
    l->L = on;                  /* the run is on this line itself at its end */
    r->end = l->s + on;
    if (r->n > 1) {
        rest(r, r->n - 2);
    } else {
        r->first = on;
    }
}

int tp3_run_out(const tp3_run *r)
{
    return r->at.s >= r->end;
}

/* the piece from the place a to the place b, and its largest distance from the lines */
static double piece_between(const tp3_run *r, const tp3_rknot *a, const tp3_rknot *b, tp3_rpiece *o)
{
    o->s0 = a->s;
    o->s1 = b->s;
    tpnBlendInit(&o->b, b->s - a->s, &a->p, &a->t, &a->k, &b->p, &b->t, &b->k);
    return o->off = piece_off(r, o);
}

/* the next place of the average, behind r->raw: 1 = there it is, 0 = more lines are needed for it, -1 = there is none (counted; a fault of this file) */
static int lay(tp3_run *r)
{
    const tp3_rknot *a = &r->raw;
    __typeof__(r->nar) nar;
    const int nnar = r->nnar;
    tp3_rpiece o;
    tp3_rknot b;
    double d, x;
    int n;
    memcpy(nar, r->nar, sizeof nar);
    if (a->h < 0.0) {
        if (!width(r, a->s, &x)) {
            return 0;
        }
        r->raw.h = x;
    }
    d = RUN_STEP * a->h;
    if (!width(r, fmin(a->s + d, r->end), &x)) {
        return 0;
    }
    d = RUN_STEP * fmin(a->h, x);
    n = (int)at(r, a->s) + RUN_ENDS;            /* a piece holds the ends of so many lines: where the average is wider than that, the piece is shorter, not the average narrower */
    if ((unsigned)n < r->n) {
        d = fmin(d, line(r, (unsigned)n)->s + 0.5 * line(r, (unsigned)n)->L - a->s);
    }
    for (n = 0; n < RUN_TRIES; n++) {
        double e = a->s + d;
        const tp3_rline *l;
        if (open_end(r) && e + d > known(r)) {
            break;
        }
        if (e > r->end - 0.4 * d) {
            e = r->end;
        } else {
            l = line(r, at(r, e));
            if (e - l->s < RUN_OFF) {
                e = l->s + RUN_OFF;
            } else if (l->s + l->L - e < RUN_OFF) {
                e = l->s + l->L + RUN_OFF;
            }
        }
        if (!place(r, e, &b)) {
            break;
        }
        if (piece_between(r, a, &b, &o) <= RUN_LAID) {
            r->raw = b;
            while (at(r, b.s) - r->lo > TP3_RUN_SIDE + 1 && r->lo < at(r, r->at.s)) {
                r->lo++;                        /* nothing looks back farther, and nothing waits on it */
            }
            return 1;
        }
        if (n % 2 == 0 && e < r->end) {
            narrow(r, e, 0.8 * b.h);
        } else {
            d = 0.5 * (e - a->s);
            tp3_run_stats.halved++;
        }
    }
    if (n < RUN_TRIES) {        /* more lines are needed: as if nothing had been tried */
        memcpy(r->nar, nar, sizeof nar);
        r->nnar = nnar;
        return 0;
    }
    tp3_run_stats.failed++;
    return -1;
}

/* ---- the average made faster ----
 * Up to TP3_RUN_VIEW pieces at a time (new ones of the average, and those that the window before has left), between two places that stay: the one that is out and the last one. Every round: the speed profile of the curve as it is, with the programmed feed; its second and third derivative on every axis, weighted by
 * the share of the limit that they take at that speed (so what holds the speed counts, the rest hardly); springs to the lines, stiffer where the curve is outside the tolerance and softer where it is inside; the same for an even length along the way where the speed is at its top, and for its size beside a straight part; the places with the
 * smallest sum of all that, one small system of equations per axis. A straight piece at top speed stays as it is. A curve is taken when it is not less calm and its profile is faster, or as fast and calmer, with the highest feed not slower, and every piece of it is inside, else the average stays */
#define FAST_ROUNDS 9
#define FAST_HOLD 5             /* so many rounds the weights follow the speed, then only the springs move */
#define FAST_AT 7               /* samples of a piece for its bends, both ends with them */
#define FAST_ON 4               /* and for its distance from the lines: the ends of so many equal parts, */
#define FAST_PTS 8              /* and the programmed points in it, so many at most */
#define FAST_A 0.8              /* a bend may take these shares of the limits in the profile: the rest is for speeding up and braking */
#define FAST_J 0.6
#define FAST_USE 0.95           /* the springs aim at so much of the tolerance, */
#define FAST_IN 0.985           /* and so much a sample may have: between the samples the curve can be a little farther out */
#define FAST_MIN 1e-3           /* a curve is faster when it saves this share of the time */
#define FAST_CALM 0.05          /* where a piece runs at its top speed, the tool shall keep its speed: a curve laid unevenly along its length may take this share of the jerk limit there */
#define FAST_PAY 0.3            /* between two curves: a second above that counts as much as this share of a second of motion */
#define FAST_LESS 0.7           /* a curve that is only as fast has to have at most so much of it */
#define FAST_NEAR 1e-3          /* beside a straight part: where the start allows its speed but for so much, */
#define FAST_DROP 2e-4          /* the curve allows no less than the start but for so much. A speed that is a little lower there would be braked for first, and then for the bend */
#define FAST_SIZE 1e-3          /* so much too long a direction there weighs as much as a bend at its limit */

typedef double fast_row[6];                     /* a value of a piece = row . (point, direction, bend at its start; the same at its end) */
typedef double fast_place[3][TPN_NAX];          /* point, seen from the first place; direction; bend: of the axes that bend */

typedef struct {                                /* a curve over the window */
    fast_place z[TP3_RUN_VIEW + 1];
    double d1[TP3_RUN_VIEW][FAST_AT][TPN_NAX], d2[TP3_RUN_VIEW][FAST_AT][TPN_NAX], d3[TP3_RUN_VIEW][FAST_AT][TPN_NAX];
    double off[TP3_RUN_VIEW][FAST_ON + FAST_PTS][TPN_NAX];      /* beside the lines, in tolerances */
    double top[TP3_RUN_VIEW][FAST_AT], v[TP3_RUN_VIEW][FAST_AT], T;     /* the highest speed by feed and axes, the speed profile and the time of that */
    int less;                                   /* 1 = beside a straight part it allows less speed than the start */
    double rough;                               /* seconds at the top speed with more than FAST_CALM, those with more of it count up to three times */
    double sum, acc;                            /* all changes of the speed in the profile added up, and all changes of the acceleration */
    int turns;                                  /* changes from more than FAST_CALM in one direction to more than it in the other, at the top speed */
} fast_curve;

static struct {
    int n, na, ax[TPN_NAX], grp[TPN_NAX];       /* pieces; the axes that bend, and which group of the feed each is in (tp3_rline) */
    double len[TPN_NAX];                        /* so much its part of the direction counts in the length of the way, squared: 1, of a turning axis tp3_way_turn^2 */
    double even, flat[3];                       /* the square of the direction in the axes that do not bend, the same everywhere: of the way, and of each group of the feed */
    double a1[TPN_NAX], j1[TPN_NAX], w[TPN_NAX];        /* 1 / what a bend may take, 1 / tolerance */
    double vel[TPN_NAX], still;                 /* the highest speed of these axes; the speed along the way that the others allow */
    double H[TP3_RUN_VIEW], da[TP3_RUN_VIEW], dj[TP3_RUN_VIEW]; /* a piece: its length, and what the speed can change from sample to sample (fast_rise) */
    double ask[2][TP3_RUN_VIEW], feed[2][TP3_RUN_VIEW][3];      /* [0] with the feed as programmed, [1] with the highest one it may be wanted for: the lowest speed one of its lines asks for along its own way; and the lowest feed of
                                                 * the program for what its F counts (HUGE_VAL = none) */
    double floor[TP3_RUN_VIEW], J[TP3_RUN_VIEW];        /* 1 where its lines go in one group of the feed only: the curve is never faster than on them; the jerk limit along the way */
    fast_row f1[TP3_RUN_VIEW][FAST_AT], f2[TP3_RUN_VIEW][FAST_AT], f3[TP3_RUN_VIEW][FAST_AT], fp[TP3_RUN_VIEW][FAST_ON + FAST_PTS];
    int np[TP3_RUN_VIEW], near[TP3_RUN_VIEW][FAST_ON + FAST_PTS];       /* samples for the distance, the sample of the profile next to each */
    double on[TP3_RUN_VIEW][FAST_ON + FAST_PTS][TPN_NAX];       /* the lines there */
    double o2[TP3_RUN_VIEW][FAST_AT][TPN_NAX], o3[TP3_RUN_VIEW][FAST_AT][TPN_NAX], spring[TP3_RUN_VIEW][FAST_ON + FAST_PTS];
    double calm[TP3_RUN_VIEW][FAST_AT], o4[TP3_RUN_VIEW][FAST_AT][TPN_NAX], goal[TP3_RUN_VIEW][FAST_AT][TPN_NAX];       /* the wish for an even length: how strong, its weights, and the third derivative it asks for */
    int keep[TP3_RUN_VIEW][FAST_AT];            /* samples beside a straight part where the start allows the speed of it: old, the wish to keep it: how strong, its weight, and the direction it asks for */
    double old[TP3_RUN_VIEW][FAST_AT], level[TP3_RUN_VIEW][FAST_AT], o5[TP3_RUN_VIEW][FAST_AT], dir[TP3_RUN_VIEW][FAST_AT][TPN_NAX];
    double sum, acc;                            /* of the start: a curve that is taken has no more of any of the three */
    int turns;
    fast_curve was, now, mix;
    fast_place best[TP3_RUN_VIEW + 1];
} fw;

/* the rows of a piece of length H at u = 0 .. 1: of its value (n = 0) or of its n-th derivative */
static void fast_rows(double u, double H, int n, fast_row f)
{
    const double h = n == 0 ? 1.0 : n == 1 ? 1.0 / H : n == 2 ? 1.0 / (H * H) : 1.0 / (H * H * H);
    double a, b, g, l, q;                       /* the shares of point, direction and bend at the end; u and u^2 / 2 with their derivatives */
    if (n == 0) {
        a = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
        b = u * u * u * (-4.0 + u * (7.0 - 3.0 * u));
        g = u * u * u * (0.5 + u * (-1.0 + 0.5 * u));
        l = u;
        q = 0.5 * u * u;
    } else if (n == 1) {
        a = u * u * (30.0 + u * (-60.0 + 30.0 * u));
        b = u * u * (-12.0 + u * (28.0 - 15.0 * u));
        g = u * u * (1.5 + u * (-4.0 + 2.5 * u));
        l = 1.0;
        q = u;
    } else if (n == 2) {
        a = u * (60.0 + u * (-180.0 + 120.0 * u));
        b = u * (-24.0 + u * (84.0 - 60.0 * u));
        g = u * (3.0 + u * (-12.0 + 10.0 * u));
        l = 0.0;
        q = 1.0;
    } else {
        a = 60.0 + u * (-360.0 + 360.0 * u);
        b = -24.0 + u * (168.0 - 180.0 * u);
        g = 3.0 + u * (-24.0 + 30.0 * u);
        l = 0.0;
        q = 0.0;
    }
    f[0] = h * ((n == 0 ? 1.0 : 0.0) - a);
    f[1] = h * H * (l - a - b);
    f[2] = h * H * H * (q - 0.5 * a - b - g);
    f[3] = h * a;
    f[4] = h * H * b;
    f[5] = h * H * H * g;
}

static double fast_dot(const double *f, fast_place *z, int k)
{
    return f[0] * z[0][0][k] + f[1] * z[0][1][k] + f[2] * z[0][2][k] + f[3] * z[1][0][k] + f[4] * z[1][1][k] + f[5] * z[1][2][k];
}

/* the speed one sample behind (or before) the speed v at most: with the acceleration, and with the jerk, which gives about 0.9 sqrt(J v) of it */
static double fast_rise(double v, int i)
{
    const double x = v * sqrt(v) + fw.dj[i];
    return fmin(sqrt(v * v + fw.da[i]), cbrt(x * x));
}

/* the speed profile of the curve with this feed, and its time; the speed at both ends is free. The rules of the planner: a piece in which the curve is longer than the programmed way gets less feed from end to end, so that the tool keeps to the feed (run_piece);
 * an axis keeps to its speed at every place, by the direction of the curve there (top_at in tp3g_axis.c) */
static void fast_time(fast_curve *c, int set)
{
    double u = 0.0;
    int i, j, k, g;
    for (i = 0; i < fw.n; i++) {
        double lim = fmin(fw.still, fw.ask[set][i]);
        for (g = 0; g < 3; g++) {
            const double feed = fw.feed[set][i][g];
            double most = fw.floor[i];
            for (j = 0; j < FAST_AT && feed < HUGE_VAL; j++) {
                double d = fw.flat[g];
                for (k = 0; k < fw.na; k++) {
                    d += fw.grp[k] == g ? c->d1[i][j][k] * c->d1[i][j][k] : 0.0;
                }
                most = fmax(most, d);
            }
            lim = fmin(lim, feed / sqrt(most));
        }
        for (j = 0; j < FAST_AT; j++) {
            double m2 = 0.0, m3 = 0.0, v = lim;
            for (k = 0; k < fw.na; k++) {
                const double d = fabs(c->d1[i][j][k]);
                v = d * v > fw.vel[k] ? fw.vel[k] / d : v;
                m2 = fmax(m2, fabs(c->d2[i][j][k]) * fw.a1[k]);
                m3 = fmax(m3, fabs(c->d3[i][j][k]) * fw.j1[k]);
            }
            c->top[i][j] = v;
            v = m2 * v * v > 1.0 ? 1.0 / sqrt(m2) : v;
            v = m3 * v * v * v > 1.0 ? 1.0 / cbrt(m3) : v;
            if (i + j > 0 && v > u) {
                v = j > 0 ? fmin(v, fast_rise(u, i)) : u;
            }
            c->v[i][j] = u = v;
        }
    }
    c->T = 0.0;
    for (i = fw.n - 1; i >= 0; i--) {
        for (j = FAST_AT - 1; j >= 0; j--) {
            double v = c->v[i][j];
            if (v > u) {
                v = j < FAST_AT - 1 ? fmin(v, fast_rise(u, i)) : u;
            }
            if (j < FAST_AT - 1) {
                c->T += fw.H[i] / (FAST_AT - 1) * 2.0 / (u + v);
            }
            c->v[i][j] = u = v;
        }
    }
}

/* how unevenly the curve is laid at a sample: the second derivative of the length of its direction (times v^3 = the jerk of a tool that is moved along at the speed v). e: that direction with the length 1, 0 for the axes the way is not measured in */
static double fast_uneven(const fast_curve *c, int i, int j, double *e)
{
    double l = fw.even, a = 0.0, b = 0.0;
    int k;
    for (k = 0; k < fw.na; k++) {
        const double d1 = c->d1[i][j][k], d2 = c->d2[i][j][k], w = fw.len[k];
        e[k] = d1;
        l += w * d1 * d1;
        a += w * d1 * d2;
        b += w * (d2 * d2 + d1 * c->d3[i][j][k]);
    }
    l = sqrt(fmax(l, 1e-6));
    for (k = 0; k < fw.na; k++) {
        e[k] /= l;
    }
    a /= l;
    return (b - a * a) / l;
}

/* its share of what it may take, with its sign, where the profile is at the top speed; 0 elsewhere */
static double fast_share(const fast_curve *c, int i, int j, double uneven)
{
    const double v = c->v[i][j];
    return v >= 0.99 * c->top[i][j] ? uneven * v * v * v / (FAST_CALM * fw.J[i]) : 0.0;
}

/* the profile with the programmed feed, and what in it is not calm */
static void fast_judge(fast_curve *c)
{
    double e[TPN_NAX], old = 0.0;
    int i, j, last = 0;
    fast_time(c, 0);
    c->rough = c->sum = c->acc = 0.0;
    c->less = c->turns = 0;
    for (i = 0; i < fw.n; i++) {
        const double h = fw.H[i] / (FAST_AT - 1);
        for (j = 0; j < FAST_AT; j++) {
            const double v = c->v[i][j], q = fast_share(c, i, j, fast_uneven(c, i, j, e));
            if (fabs(q) > 1.0) {
                c->rough += h / v * fmin(fabs(q), 3.0);
                c->turns += last * q < 0.0;
                last = q > 0.0 ? 1 : -1;
            }
            if (j < FAST_AT - 1) {
                const double w = c->v[i][j + 1], a = (w * w - v * v) / (2.0 * h);
                c->sum += fabs(w - v);
                c->acc += i + j > 0 ? fabs(a - old) : 0.0;
                old = a;
            }
            c->less |= fw.keep[i][j] && c->top[i][j] < fw.old[i][j] * (1.0 - FAST_DROP);
        }
    }
}

/* the curve through its places at the samples */
static void fast_see(fast_curve *c)
{
    int i, j, k;
    for (i = 0; i < fw.n; i++) {
        for (k = 0; k < fw.na; k++) {
            for (j = 0; j < FAST_AT; j++) {
                c->d1[i][j][k] = fast_dot(fw.f1[i][j], &c->z[i], k);
                c->d2[i][j][k] = fast_dot(fw.f2[i][j], &c->z[i], k);
                c->d3[i][j][k] = fast_dot(fw.f3[i][j], &c->z[i], k);
            }
            for (j = 0; j < fw.np[i]; j++) {
                c->off[i][j][k] = fw.w[k] * (fast_dot(fw.fp[i][j], &c->z[i], k) - fw.on[i][j][k]);
            }
        }
    }
    fast_judge(c);
}

/* n pieces of the window in r->pl from the piece `first` on: axes, samples, and the curve as it is. 0 = nothing bends there */
static int fast_begin(const tp3_run *r, int first, int n)
{
    const tp3_rknot *p = r->pl + first;
    int a, i, j, k;
    fw.n = n;
    fw.still = HUGE_VAL;
    memset(fw.keep, 0, sizeof fw.keep);
    fw.na = 0;
    fw.even = 0.0;
    memset(fw.flat, 0, sizeof fw.flat);
    for (a = 0; a < TPN_NAX; a++) {             /* an axis without a tolerance of its own goes evenly with the way: it has nothing to round */
        const int grp = a < 3 ? 0 : a < 6 ? 2 : 1;
        const double len = grp == 2 ? tp3_way_turn * tp3_way_turn : 1.0;
        double most = 0.0;
        for (i = 0; i <= fw.n && r->w.v[a] < 1e8; i++) {
            most = fmax(most, fmax(fabs(p[i].t.v[a] - p[0].t.v[a]), fabs(p[i].k.v[a])));
        }
        if (most > 1e-12) {
            k = fw.na++;
            fw.ax[k] = a;
            fw.grp[k] = grp;
            fw.len[k] = len;
            fw.w[k] = r->w.v[a];
            fw.vel[k] = r->ax.vel[a];
            fw.a1[k] = 1.0 / (FAST_A * r->ax.acc[a]);
            fw.j1[k] = 1.0 / (FAST_J * r->ax.jerk[a]);
            for (i = 0; i <= fw.n; i++) {
                fw.now.z[i][0][k] = p[i].p.v[a] - p[0].p.v[a];
                fw.now.z[i][1][k] = p[i].t.v[a];
                fw.now.z[i][2][k] = p[i].k.v[a];
            }
        } else {
            fw.even += len * p[0].t.v[a] * p[0].t.v[a];
            fw.flat[grp] += p[0].t.v[a] * p[0].t.v[a];
            fw.still = fabs(p[0].t.v[a]) > 1e-12 ? fmin(fw.still, r->ax.vel[a] / fabs(p[0].t.v[a])) : fw.still;
        }
    }
    for (i = 0; i < fw.n && fw.na > 0; i++) {
        const double s = p[i].s, H = p[i + 1].s - s;
        const unsigned from = at(r, s), to = at(r, p[i + 1].s), step = (to - from + FAST_PTS - 1) / FAST_PTS;     /* a piece never ends on a point (RUN_OFF) */
        double A = HUGE_VAL, J = HUGE_VAL;
        unsigned l;
        for (j = 0; j < 3; j++) {
            fw.feed[0][i][j] = fw.feed[1][i][j] = HUGE_VAL;
        }
        fw.floor[i] = 1.0;
        fw.ask[0][i] = fw.ask[1][i] = HUGE_VAL;
        for (l = from; l <= to; l++) {
            const tp3_rline *q = line(r, l);
            const tp3_rfeed *f = &q->f;
            fw.feed[0][i][f->grp] = fmin(fw.feed[0][i][f->grp], f->all ? f->feed : f->prog);
            fw.feed[1][i][f->grp] = fmin(fw.feed[1][i][f->grp], f->all ? f->want : f->top);
            fw.ask[0][i] = fmin(fw.ask[0][i], f->feed);
            fw.ask[1][i] = fmin(fw.ask[1][i], f->want);
            if (!f->all) fw.floor[i] = 1e-12;
            for (a = 0; a < TPN_NAX; a++) {
                const double t = fabs(q->t.v[a]);
                if (t > 1e-12) {
                    A = fmin(A, r->ax.acc[a] / t);
                    J = fmin(J, r->ax.jerk[a] / t);
                }
            }
        }
        fw.H[i] = H;
        fw.J[i] = J;
        fw.da[i] = 2.0 * A * H / (FAST_AT - 1);
        fw.dj[i] = 1.35 * sqrt(J) * H / (FAST_AT - 1);
        for (j = 0; j < FAST_AT; j++) {
            fast_rows((double)j / (FAST_AT - 1), H, 1, fw.f1[i][j]);
            fast_rows((double)j / (FAST_AT - 1), H, 2, fw.f2[i][j]);
            fast_rows((double)j / (FAST_AT - 1), H, 3, fw.f3[i][j]);
        }
        l = from;
        for (j = 0; j < FAST_ON || l < to; j++) {
            const double e = j < FAST_ON ? s + (j + 1) * H / FAST_ON : line(r, l + 1)->s;
            const tp3_rline *q = line(r, j < FAST_ON ? at(r, e) : l + 1);
            fast_rows((e - s) / H, H, 0, fw.fp[i][j]);
            fw.near[i][j] = (int)((e - s) / H * (FAST_AT - 1) + 0.5);
            for (k = 0; k < fw.na; k++) {
                fw.on[i][j][k] = q->p.v[fw.ax[k]] - p[0].p.v[fw.ax[k]] + (e - q->s) * q->t.v[fw.ax[k]];
            }
            l += j < FAST_ON ? 0 : step;
        }
        fw.np[i] = j;
    }
    return fw.na > 0;
}

/* the weights of the round from the curve as it is */
static void fast_weigh(int round)
{
    const fast_curve *c = &fw.now;
    int i, j, k;
    for (i = 0; i < fw.n; i++) {
        for (j = 0; j < FAST_AT && round < FAST_HOLD; j++) {
            const double v = c->v[i][j], h = fw.H[i] / (FAST_AT - 1) * (j == 0 || j == FAST_AT - 1 ? 0.5 : 1.0) / v;
            for (k = 0; k < fw.na; k++) {
                const double g2 = v * v * fw.a1[k], g3 = v * v * v * fw.j1[k];
                const double n2 = h * g2 * g2 * (fmin(fabs(c->d2[i][j][k]) * g2, 1.5) + 1e-3), n3 = h * g3 * g3 * (fmin(fabs(c->d3[i][j][k]) * g3, 1.5) + 1e-3);
                fw.o2[i][j][k] = round > 0 ? sqrt(fw.o2[i][j][k] * n2) : n2;
                fw.o3[i][j][k] = round > 0 ? sqrt(fw.o3[i][j][k] * n3) : n3;
            }
        }
        for (j = 0; j < FAST_AT; j++) {
            double e[TPN_NAX];
            const double q = fast_uneven(c, i, j, e), share = fabs(fast_share(c, i, j, q)), v = c->v[i][j], h = fw.H[i] / (FAST_AT - 1) * (j == 0 || j == FAST_AT - 1 ? 0.5 : 1.0) / v;
            const int top = v >= 0.99 * c->top[i][j];
            fw.calm[i][j] = round == 0 ? top : top ? fmax(fw.calm[i][j], 0.1) * fmin(3.0, fmax(1.0 / 3.0, share)) : fw.calm[i][j] / 3.0;
            for (k = 0; k < fw.na; k++) {
                const double g3 = v * v * v * fw.j1[k];
                fw.o4[i][j][k] = fw.calm[i][j] * h * g3 * g3;
                fw.goal[i][j][k] = c->d3[i][j][k] - q * e[k];
            }
        }
        for (j = 0; j < FAST_AT; j++) {
            const double s = fw.keep[i][j] ? fmin(1.0, c->top[i][j] / fw.old[i][j]) : 1.0;
            fw.level[i][j] = !fw.keep[i][j] ? 0.0 : round == 0 ? 1.0 : fmax(fw.level[i][j], 0.1) * (s < 1.0 - 0.5 * FAST_DROP ? 3.0 : 1.0 / 3.0);
            fw.o5[i][j] = fw.level[i][j] * fw.H[i] / (FAST_AT - 1) * (j == 0 || j == FAST_AT - 1 ? 0.5 : 1.0) / c->v[i][j] / (FAST_SIZE * FAST_SIZE);
            for (k = 0; k < fw.na; k++) {
                fw.dir[i][j][k] = c->d1[i][j][k] * s;
            }
        }
        for (j = 0; j < fw.np[i]; j++) {
            const double h = fw.H[i] / fw.np[i] / c->v[i][fw.near[i][j]];
            double d = 0.0;
            for (k = 0; k < fw.na; k++) {
                d += c->off[i][j][k] * c->off[i][j][k];
            }
            d = fmin(3.0, fmax(0.3, sqrt(d) / FAST_USE));
            fw.spring[i][j] = round > 0 ? fmax(fw.spring[i][j] * d, 1e-6 * h) : 3.0 * h;
        }
    }
}

/* a x = b, a symmetric and positive definite with five diagonals below the main one: a[i][j] = element (i, i - j). b becomes x; 0 = it is not positive definite */
static int band_solve(int n, double a[][6], double *b)
{
    int i, j, k;
    for (i = 0; i < n; i++) {
        for (j = i < 5 ? i : 5; j >= 0; j--) {
            double x = a[i][j];
            for (k = j + 1; k <= 5 && k <= i; k++) {
                x -= a[i][k] * a[i - j][k - j];
            }
            if (j > 0) {
                a[i][j] = x / a[i - j][0];
            } else if (x > 0.0) {
                a[i][0] = sqrt(x);
            } else {
                return 0;
            }
        }
        for (k = 1; k <= 5 && k <= i; k++) {
            b[i] -= a[i][k] * b[i - k];
        }
        b[i] /= a[i][0];
    }
    for (i = n - 1; i >= 0; i--) {
        for (k = 1; k <= 5 && i + k < n; k++) {
            b[i] -= a[i + k][k] * b[i + k];
        }
        b[i] /= a[i][0];
    }
    return 1;
}

/* the places of fw.now between the first and the last one, from the weights. 0 = they do not say where */
static int fast_solve(void)
{
    const int N = 3 * (fw.n - 1);
    double tube[TP3_RUN_VIEW][6][6];
    int i, j, k, m, q;
    memset(tube, 0, sizeof tube);
    for (i = 0; i < fw.n; i++) {
        for (j = 0; j < fw.np[i]; j++) {
            for (m = 0; m < 6; m++) {
                for (q = 0; q <= m; q++) {
                    tube[i][m][q] += fw.spring[i][j] * fw.fp[i][j][m] * fw.fp[i][j][q];
                }
            }
        }
    }
    for (k = 0; k < fw.na; k++) {
        const double ww = fw.w[k] * fw.w[k];
        double a[3 * (TP3_RUN_VIEW - 1)][6], b[3 * (TP3_RUN_VIEW - 1)];
        memset(a, 0, sizeof a);
        memset(b, 0, sizeof b);
        for (i = 0; i < fw.n; i++) {            /* from place i to place i + 1; place i has the rows 3 (i - 1) .. */
            double M[6][6];
            for (m = 0; m < 6; m++) {
                for (q = 0; q <= m; q++) {
                    double x = ww * tube[i][m][q];
                    for (j = 0; j < FAST_AT; j++) {
                        x += fw.o2[i][j][k] * fw.f2[i][j][m] * fw.f2[i][j][q] + (fw.o3[i][j][k] + fw.o4[i][j][k]) * fw.f3[i][j][m] * fw.f3[i][j][q]
                            + fw.o5[i][j] * fw.f1[i][j][m] * fw.f1[i][j][q];
                    }
                    M[m][q] = M[q][m] = x;
                }
            }
            for (m = 0; m < 6; m++) {
                const int row = 3 * (i - 1) + m;
                if (row < 0 || row >= N) {
                    continue;                   /* a place that stays */
                }
                for (j = 0; j < fw.np[i]; j++) {
                    b[row] += ww * fw.spring[i][j] * fw.fp[i][j][m] * fw.on[i][j][k];
                }
                for (j = 0; j < FAST_AT; j++) {
                    b[row] += fw.o4[i][j][k] * fw.f3[i][j][m] * fw.goal[i][j][k] + fw.o5[i][j] * fw.f1[i][j][m] * fw.dir[i][j][k];
                }
                for (q = 0; q < 6; q++) {
                    const int col = 3 * (i - 1) + q;
                    if (col < 0 || col >= N) {
                        b[row] -= M[m][q] * fw.was.z[i + q / 3][q % 3][k];
                    } else if (col <= row) {
                        a[row][row - col] += M[m][q];
                    }
                }
            }
        }
        if (!band_solve(N, a, b)) {
            return 0;
        }
        for (i = 0; i < N; i++) {
            fw.now.z[1 + i / 3][i % 3][k] = b[i];
        }
    }
    return 1;
}

/* c = fw.now with the share x of the start in it; samples and all */
static void fast_mix(double x, fast_curve *c)
{
    const double y = 1.0 - x;
    int i, j, k;
    for (k = 0; k < fw.na; k++) {
        for (i = 0; i <= fw.n; i++) {
            for (j = 0; j < 3; j++) {
                c->z[i][j][k] = y * fw.now.z[i][j][k] + x * fw.was.z[i][j][k];
            }
        }
        for (i = 0; i < fw.n; i++) {
            for (j = 0; j < FAST_AT; j++) {
                c->d1[i][j][k] = y * fw.now.d1[i][j][k] + x * fw.was.d1[i][j][k];
                c->d2[i][j][k] = y * fw.now.d2[i][j][k] + x * fw.was.d2[i][j][k];
                c->d3[i][j][k] = y * fw.now.d3[i][j][k] + x * fw.was.d3[i][j][k];
            }
        }
    }
    fast_judge(c);
}

/* are all samples of fw.now inside with the share x of the start? */
static int fast_inside(double x)
{
    int i, j, k;
    for (i = 0; i < fw.n; i++) {
        for (j = 0; j < fw.np[i]; j++) {
            double d = 0.0;
            for (k = 0; k < fw.na; k++) {
                const double e = (1.0 - x) * fw.now.off[i][j][k] + x * fw.was.off[i][j][k];
                d += e * e;
            }
            if (!(d <= FAST_IN * FAST_IN)) {
                return 0;
            }
        }
    }
    return 1;
}

/* what a curve costs when it is better than the start with T and rough: with the speed of the start beside a straight part, never less calm in any measure (time with too much jerk at the top speed, changes of its direction, all changes of the speed, all changes of the acceleration), and faster, or as fast and calmer; HUGE_VAL when it is not. Between two that are better, what is left of rough counts beside the time */
static double fast_cost(const fast_curve *c, double T, double rough)
{
    const int faster = c->T < T * (1.0 - FAST_MIN), calmer = c->T <= T * (1.0 + 1e-9) && c->rough < FAST_LESS * rough;
    const int calm = !c->less && c->rough <= rough && c->turns <= fw.turns && c->sum <= fw.sum * (1.0 + 1e-9) + 1e-9 && c->acc <= fw.acc * (1.0 + 1e-9) + 1e-6;
    return calm && (faster || calmer) ? c->T + FAST_PAY * c->rough : HUGE_VAL;
}

/* the samples beside a straight part on which the start (fw.now) allows the speed of the straight part: from the first place on when there is no bend there, and from the last one back */
static void fast_beside(void)
{
    const fast_curve *c = &fw.now;
    const int N = fw.n * FAST_AT;
    int side, k, m;
    memcpy(fw.old, c->top, sizeof fw.old);
    for (side = 0; side < 2; side++) {
        const int from = side ? N - 1 : 0, place = side ? fw.n : 0;
        const double v = c->top[from / FAST_AT][from % FAST_AT];
        int bent = 0;
        for (k = 0; k < fw.na; k++) {
            bent |= fabs(c->z[place][2][k]) * fw.a1[k] * v * v > 1e-6;
        }
        for (m = from; !bent && m >= 0 && m < N && fw.old[m / FAST_AT][m % FAST_AT] >= v * (1.0 - FAST_NEAR); m += side ? -1 : 1) {
            fw.keep[m / FAST_AT][m % FAST_AT] = 1;
        }
    }
}

/* a piece without a bend on which the motion can run at its top speed: nothing is won there, and whatever is changed on it is a change of the speed on a straight line */
static int fast_plain(const fast_curve *c, int i)
{
    int j, k, top = 0;
    for (j = 0; j < FAST_AT; j++) {
        const double v = c->top[i][j];
        for (k = 0; k < fw.na; k++) {
            if (fabs(c->d2[i][j][k]) * fw.a1[k] * v * v > 1e-6 || fabs(c->d3[i][j][k]) * fw.j1[k] * v * v * v > 1e-6) {
                return 0;
            }
        }
        top |= c->v[i][j] >= 0.99 * v;
    }
    return top;
}

/* the places in r->pl for a better curve; the first and the last one stay, and so does everything when there is none */
static void fast(tp3_run *r)
{
    static const double share[] = { 0.0, 0.05, 0.1, 0.2, 0.35, 0.55, 0.8 }, back[] = { 0.0, 0.15, 0.4 };
    double least = 0.0, best = HUGE_VAL, T, rough;
    int i, j, round, first = 0, n = r->npl;
    for (;;) {                                  /* the window begins behind such a piece and ends in front of one; at most n rounds */
        int a = 0, b = n;
        if (n < 2 || !fast_begin(r, first, n)) {
            return;
        }
        fast_see(&fw.now);
        while (a < b && fast_plain(&fw.now, a)) {
            a++;
        }
        while (b > a && fast_plain(&fw.now, b - 1)) {
            b--;
        }
        if (b - a == n) {
            break;
        }
        first += a;
        n = b - a;
    }
    fast_beside();
    for (i = 0; i < fw.n; i++) {
        for (j = 0; j < FAST_AT; j++) {
            least += fw.H[i] / (FAST_AT - 1) * (j == 0 || j == FAST_AT - 1 ? 0.5 : 1.0) / fw.now.top[i][j];
        }
    }
    tp3_run_stats.windows++;
    T = fw.now.T;
    rough = fw.now.rough;
    fw.sum = fw.now.sum;
    fw.acc = fw.now.acc;
    fw.turns = fw.now.turns;
    if (!(T * (1.0 - FAST_MIN) > least) && !(rough > 0.0)) {
        return;                                 /* no bend holds the speed, and it is calm */
    }
    fw.was = fw.now;
    for (round = 0; round < FAST_ROUNDS; round++) {
        fast_weigh(round);
        if (!fast_solve()) {
            break;
        }
        fast_see(&fw.now);
        for (i = 0; i < (int)(sizeof share / sizeof share[0]); i++) {
            if (fast_inside(share[i])) {
                const fast_curve *c = &fw.now;
                double x;
                if (i > 0) {
                    fast_mix(share[i], &fw.mix);
                    c = &fw.mix;
                }
                x = fast_cost(c, T, rough);
                if (x < best) {
                    memcpy(fw.best, c->z, sizeof fw.best);
                    best = x;
                }
                if (x < HUGE_VAL) {
                    break;                      /* else more of the start: a curve that is inside, but not calm enough */
                }
            }
        }
    }
    if (!(best < HUGE_VAL)) {
        return;
    }
    memcpy(fw.now.z, fw.best, sizeof fw.best);
    fast_see(&fw.now);
    fast_time(&fw.was, 1);
    for (round = 0; round < (int)(sizeof back / sizeof back[0]); round++) {     /* not slower with the highest feed, and every piece of it inside? If not, with more of the start in it, as long as that is better too */
        tp3_rknot p[TP3_RUN_VIEW + 1];
        memcpy(p, r->pl + first, (size_t)(fw.n + 1) * sizeof p[0]);
        fast_mix(back[round], &fw.mix);
        if (!(fast_cost(&fw.mix, T, rough) < HUGE_VAL)) {
            return;
        }
        fast_time(&fw.mix, 1);
        if (!(fw.mix.T <= fw.was.T * (1.0 + 1e-9))) {
            continue;
        }
        for (i = 1; i < fw.n; i++) {
            for (j = 0; j < fw.na; j++) {
                const int a = fw.ax[j];
                p[i].p.v[a] = p[0].p.v[a] + fw.mix.z[i][0][j];
                p[i].t.v[a] = fw.mix.z[i][1][j];
                p[i].k.v[a] = fw.mix.z[i][2][j];
            }
        }
        for (i = 0; i < fw.n; i++) {
            tp3_rpiece o;
            if (!(piece_between(r, &p[i], &p[i + 1], &o) <= RUN_LAID)) {
                break;
            }
        }
        if (i == fw.n) {
            memcpy(r->pl + first, p, (size_t)(fw.n + 1) * sizeof p[0]);
            tp3_run_stats.faster++;
            return;
        }
    }
}

/* may one more piece wait in the window? The lines under all that waits stay in the ring, beside those that the average looks at: on very dense lines there is no room for a window */
static int more(const tp3_run *r)
{
    const unsigned here = at(r, r->raw.s), side = at(r, r->raw.s + r->raw.h) - here;
    return r->raw.s < r->end && (r->npl == 0 || (r->npl < TP3_RUN_VIEW && here - at(r, r->at.s) + 4 * side + TP3_RUN_SIDE + RUN_ENDS + 18 < TP3_RUN_LINES));
}

int tp3_run_next(tp3_run *r, tp3_rpiece *o)
{
    if (tp3_run_out(r)) {
        return 0;
    }
    if (r->npl < 0) {                           /* now it is known where the run begins */
        r->raw = r->at;
        r->npl = 0;
    }
    if (r->give == 0) {
        while (more(r)) {
            const int rc = lay(r);
            if (rc == 0 || (rc < 0 && r->npl == 0)) {
                return rc;
            }
            if (rc < 0) {
                break;                          /* what is laid goes out first */
            }
            r->pl[++r->npl] = r->raw;
        }
        r->pl[0] = r->at;
        fast(r);
        r->give = r->raw.s < r->end ? (r->npl + 2) / 3 : r->npl;        /* a third goes out, the rest is the start of the next window */
    }
    if (!(piece_between(r, &r->at, &r->pl[1], o) <= RUN_MOST)) {
        tp3_run_stats.failed++;
        return -1;
    }
    r->at = r->pl[1];
    memmove(&r->pl[1], &r->pl[2], (size_t)(r->npl - 1) * sizeof r->pl[0]);
    r->npl--;
    r->give--;
    tp3_run_stats.pieces++;
    tp3_run_stats.off = fmax(tp3_run_stats.off, o->off);
    return 1;
}
