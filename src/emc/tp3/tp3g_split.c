/* tp3g_split.c: stage 2, S1.1b1 the exact root and S1.1b2 the cell split (see tp3g_split.h). Float expressions keep the Python source's association, left to right. */
#include <math.h>
#include <string.h>
#include <limits.h>
#include <stdint.h>
#include "tp3g_split.h"
#include "tp3g_msg.h"
#include "tp3g_tab.h"
#include "tp3g_io.h"

/* the guard of s.3.2 */
static int gq(double q)
{
    double m = fabs(q);

    return q == 0.0 || (isfinite(q) && m >= 0x1p-300 && m < 0x1p100);
}

/* Horner on exact dyadics: r = cf[0] + t (cf[1] + t (...)) */
static void hor(tp3g_qc *c, tp3g_dy *r, const tp3g_dy *cf, int deg, const tp3g_dy *t)
{
    int i;

    *r = cf[deg];
    for (i = deg - 1; i >= 0; i--) {
        tp3g_dy_mul(c, r, r, t);
        tp3g_dy_add(c, r, r, &cf[i]);
    }
}

static int root_calc(double x, double v, double a, double j, double T, double b, double *tc, tp3g_rpath *p)
{
    tp3g_qc c = { 0, 0 };
    tp3g_rpath lp;
    tp3g_dy q[6], F[4], D[3], TT, t, f, d, l, h, m;
    tp3g_z P, Q, R, z;
    double lo = 0.0, hi = T, dm, fv;
    int i, r = 0, s, tie, bis;

    if (p == NULL)
        p = &lp;
    memset(p, 0, sizeof(*p));
    if (!gq(x) || !gq(v) || !gq(a) || !gq(j) || !gq(b) || !(isfinite(T) && T >= 0x1p-300 && T <= 1.0))
        return TP3G_Q_INVALID;
    tp3g_dy_of(&c, &q[0], x);
    tp3g_dy_of(&c, &q[1], v);
    tp3g_dy_of(&c, &q[2], a);
    tp3g_dy_of(&c, &q[3], j);
    tp3g_dy_of(&c, &q[5], b);
    tp3g_dy_of(&c, &TT, T);
    /* D01 SP:32-40, exact: 6 f(t) = (6x - 6b) + 6v t + 3a t^2 + j t^3; 2 df(t) = 2v + 2a t + j t^2 */
    tp3g_dy_mulu(&c, &F[0], &q[0], 6);
    tp3g_dy_mulu(&c, &q[4], &q[5], 6);
    tp3g_dy_sub(&c, &F[0], &F[0], &q[4]);
    tp3g_dy_mulu(&c, &F[1], &q[1], 6);
    tp3g_dy_mulu(&c, &F[2], &q[2], 3);
    F[3] = q[3];
    tp3g_dy_mulu(&c, &D[0], &q[1], 2);
    tp3g_dy_mulu(&c, &D[1], &q[2], 2);
    D[2] = q[3];
    /* D02 SP:46-48: not (f(T) > 0) */
    hor(&c, &f, F, 3, &TT);
    p->fts = tp3g_z_sign(&f.m);
    if (!(p->fts > 0)) {
        r = TP3G_ROOT_NOROOT;
        goto out;
    }
    /* D03 SP:50-58: the double bisection, 200 steps */
    for (i = 0; i < 200; i++) {
        dm = 0.5 * (lo + hi);
        p->dbi++;
        if (dm == lo || dm == hi) {
            p->dbb = 1;
            p->dbside = dm == lo ? 1 : 2;
            break;
        }
        fv = (x + (v * dm + a * dm * dm / 2.0 + j * dm * dm * dm / 6.0)) - b;
        if (fv < 0.0) {
            lo = dm;
        } else {
            p->dbtie += fv == 0.0;
            hi = dm;
        }
    }
    /* D04 SP:59-61 */
    tp3g_dy_of(&c, &t, 0.5 * (lo + hi));
    /* D05-D08 SP:62-71: Newton, 4 steps */
    for (i = 0; i < 4; i++) {
        hor(&c, &d, D, 2, &t);
        /* d < 1/10^6 <=> (2d) 10^6 < 2: m 10^6 < 2^(k + 1) */
        tp3g_z_mulu(&c, &P, &d.m, 1000000);
        tp3g_z_u64(&z, 1, 0);
        tp3g_z_shl(&c, &z, &z, d.k + 1);
        if (tp3g_z_cmp(&P, &z) < 0) {
            p->nb = 'd';
            p->dsign = d.m.neg ? 1 : 2;
            break;
        }
        /* D06 SP:66-67: t2 2^120 = t 2^120 - (6f) 2^120 / (3 (2d)) = P / Q, Q = 3 D 2^s > 0, then round half-even */
        hor(&c, &f, F, 3, &t);
        {
            int e1 = TP3G_SHIFT_BITS - t.k, e2 = TP3G_SHIFT_BITS - f.k + d.k;
            s = 0;
            if (-e1 > s)
                s = -e1;
            if (-e2 > s)
                s = -e2;
            tp3g_z_mulu(&c, &Q, &d.m, 3);
            tp3g_z_mul(&c, &P, &t.m, &Q);
            tp3g_z_shl(&c, &P, &P, e1 + s);
            tp3g_z_shl(&c, &R, &f.m, e2 + s);
            tp3g_z_sub(&c, &P, &P, &R);
            tp3g_z_shl(&c, &Q, &Q, s);
        }
        r = tp3g_z_round_he(&c, &m.m, &P, &Q, &tie);
        m.k = TP3G_SHIFT_BITS;
        p->rtie += tie;
        p->rtup += tie && r;
        /* D07 SP:68-69: t2 <= 0 or t2 >= T */
        s = tp3g_z_sign(&m.m) <= 0 ? 0 : tp3g_dy_cmp(&c, &m, &TT);
        if (tp3g_z_sign(&m.m) <= 0 || s >= 0) {
            p->nb = 't';
            p->t2side = tp3g_z_sign(&m.m) < 0 ? 1 : tp3g_z_sign(&m.m) == 0 ? 2 : s == 0 ? 3 : 4;
            break;
        }
        /* D08 SP:70-71 */
        t = m;
        p->na++;
        p->ok = 1;
    }
    /* D09 SP:72: not ok, or |f(t)| > 1/10^18 <=> |6f| 10^18 > 6: |m| 10^18 > 6 2^k */
    bis = !p->ok;
    if (!bis) {
        hor(&c, &f, F, 3, &t);
        f.m.neg = 0;
        tp3g_z_mulu(&c, &P, &f.m, 1000000000000000000ULL);
        tp3g_z_u64(&z, 6, 0);
        tp3g_z_shl(&c, &z, &z, f.k);
        bis = tp3g_z_cmp(&P, &z) > 0;
    }
    if (bis) {
        /* D10 SP:73-82: exact bisection on [0, T], 100 steps; m = (l + h) / 2; f(m) < 0 -> l = m, else h = m */
        p->bis = 1;
        memset(&l, 0, sizeof(l));
        h = TT;
        for (i = 0; i < 100; i++) {
            tp3g_dy_add(&c, &m, &l, &h);
            m.k++;
            hor(&c, &f, F, 3, &m);
            s = tp3g_z_sign(&f.m);
            if (s < 0) {
                l = m;
            } else {
                p->bxtie += s == 0;
                h = m;
            }
        }
        tp3g_dy_add(&c, &t, &l, &h);
        t.k++;
    }
    p->t = t;
    /* D11 SP:83: tc = float(t); D12 SP:84-85: not (0.0 < tc < T) */
    if (c.ovf || tp3g_dy_to_double(&t, tc) != 0) {
        c.ovf = 1;
        goto out;
    }
    r = !(0.0 < *tc && *tc < T) ? TP3G_ROOT_END : bis ? TP3G_ROOT_BISECT : TP3G_ROOT_NEWTON;
out:
    p->qbits = c.maxbits;
    return c.ovf ? TP3G_Q_INVALID : r;
}

/* tp3g_root with p == NULL is a pure function of its six operands: root_calc reads no global, writes only its locals (the path record goes to a local copy
 * when p == NULL) and *tc. A memo of finished results, keyed on the bit patterns of the six operands (a different bit pattern, -0.0 or a NaN included, is another key;
 * a guard refusal is never stored), returns the same result and the same *tc as the recomputation; it needs no invalidation. *tc is written exactly where root_calc writes
 * it (every result but TP3G_ROOT_NOROOT); a refusal TP3G_Q_INVALID is always recomputed. Static, no allocation.
 *  Lever 2A-3: 2-way set associative, 8192 sets (16384 entries, 1 MiB), newest entry first; every hit still compares all six 64-bit
 * patterns (never the hash alone), so a hit is the recomputation and the size and the replacement order change no result. */
#define ROOT_MEMO_SETS 8192
typedef struct { uint64_t k[6]; double tc; int r, used; } root_memo;
static root_memo root_cache[ROOT_MEMO_SETS][2];

static int root_said(int r, const double in[6])                 /* a refused root says what it was asked */
{
    if (r == TP3G_Q_INVALID)
        fprintf(TP3G_ERR, "tp3g_split.c:%d ROOT_REFUSED x %a v %a a %a j %a T %a b %a\n", __LINE__, in[0], in[1], in[2], in[3], in[4], in[5]);
    return r;
}
/* ---- the same root, faster ----
 * root_calc takes about 20 us, nearly all of it with whole numbers of some hundred bits. What it gives is the double nearest to the root of F(t) = 6 (x - b) + 6 v t + 3 a t^2 + j t^3 in (0, T): four exact Newton steps
 * from a start that is right to about 1e-10 s leave an error far below 1e-33 s. root_fast looks for the same double with numbers of two doubles (106 bits) and knows how wrong it can be. It answers only when no other
 * double can be the nearest one, and when root_calc is sure to go its usual way: F below 0 at 0 and above 0 at T, no motion backwards in between (one root), D = 2 F' / 6 at least 1e-4 mm/s at the root, and a start and
 * all four steps close to it inside (0, T). Else it gives 0 and root_calc does the work. So every result is the one of root_calc, bit for bit. Needs -ffp-contract=off like the whole file. */
typedef struct { double h, l; } dd;                             /* the number h + l, |l| at most half a unit in the last place of h */

static inline dd dd_two(double a, double b)                     /* a + b, exact */
{
    const double s = a + b, t = s - a;

    return (dd){ s, (a - (s - t)) + (b - t) };
}

static inline dd dd_norm(double a, double b)                    /* the same for |a| >= |b| */
{
    const double s = a + b;

    return (dd){ s, b - (s - a) };
}

static inline dd dd_prod(double a, double b)                    /* a b, exact: Dekker's product, each factor split in halves of 26 bits */
{
    const double p = a * b, ca = 134217729.0 * a, cb = 134217729.0 * b;
    const double ah = ca - (ca - a), al = a - ah, bh = cb - (cb - b), bl = b - bh;

    return (dd){ p, ((ah * bh - p) + ah * bl + al * bh) + al * bl };
}

static inline dd dd_add(dd a, dd b)                             /* error at most 2^-104 of |a| + |b| */
{
    const dd s = dd_two(a.h, b.h), t = dd_two(a.l, b.l), u = dd_norm(s.h, s.l + t.h);

    return dd_norm(u.h, u.l + t.l);
}

static inline dd dd_mul(dd a, dd b)                             /* error at most 2^-102 of |a b| */
{
    const dd p = dd_prod(a.h, b.h);

    return dd_norm(p.h, p.l + (a.h * b.l + a.l * b.h));
}

static inline int plain(double q) { return q == 0.0 || (fabs(q) > 1e-20 && fabs(q) < 1e12); }       /* no product of these overflows or loses bits below the smallest number */

static int root_fast(double x, double v, double a, double j, double T, double b, double *tc)
{
    const dd c = dd_two(x, -b);                                 /* exact, below 0 when the border is ahead */
    const double L = 2.0 * fabs(a) + 2.0 * fabs(j) * T;         /* no change of D in [0, T] is faster */
    dd F0, F1, F2, F3 = { j, 0.0 }, F, t;
    double lo = 0.0, hi = T, m, w, d, s, size, err, rho, back;
    int i;

    if (!(T >= 1e-7 && T <= 1.0) || !plain(x) || !plain(v) || !plain(a) || !plain(j) || !plain(b) || !(fabs(x) + fabs(b) < 1e6) || !(c.h < -1e-14))
        return 0;
    m = fmin(2.0 * v, 2.0 * v + T * (2.0 * a + T * j));         /* the smallest D: at an end, for j > 0 perhaps in between */
    if (j > 0.0 && a < 0.0 && -a < j * T)
        m = fmin(m, 2.0 * v - a * (a / j));
    back = m < 0.0 ? -m : 0.0;                                  /* a piece that ends at rest may end with -1e-13 mm/s */
    if (!(back <= 1e-9))
        return 0;
#define SIZE(u) (6.0 * fabs(c.h) + (u) * (6.0 * fabs(v) + (u) * (3.0 * fabs(a) + (u) * fabs(j))))
#define EVAL(u) dd_add(F0, dd_mul(u, dd_add(F1, dd_mul(u, dd_add(F2, dd_mul(u, F3))))))
    F0 = dd_mul(c, (dd){ 6.0, 0.0 });
    F1 = dd_prod(6.0, v);
    F2 = dd_prod(3.0, a);
    F = EVAL(((dd){ T, 0.0 }));
    size = SIZE(T);
    err = 0x1p-48 * (6.0 * (fabs(x) + fabs(b)) + size);         /* the double value of F / 6 in root_calc is wrong by less than a sixth of this */
    if (!(F.h > 0x1p-90 * size + 6.0 * back * T) || !(6.0 * back * T <= err))       /* the end lies behind the border; what is driven backwards is lost in the rounding of root_calc: one root */
        return 0;
    rho = 4.0 * err / 3.0;
    m = T * (F0.h / (F0.h - F.h));                              /* a start in double, between lo and hi all the time */
    for (i = 0; i < 80; i++) {
        const double f = F0.h + m * (F1.h + m * (F2.h + m * j)), g = 3.0 * (2.0 * v + m * (2.0 * a + m * j));

        if (f < 0.0)
            lo = m;
        else
            hi = m;
        w = g > 0.0 ? m - f / g : -1.0;
        if (!(w > lo && w < hi))
            w = 0.5 * (lo + hi);
        s = fabs(w - m);
        m = w;
        if (s <= 1e-15 * T)
            break;
    }
    t = (dd){ m, 0.0 };
    for (i = 0; ; i++) {                                        /* the correction has 53 good bits, so each round adds as many to t */
        d = 2.0 * v + t.h * (2.0 * a + t.h * j);
        if (!(d >= 1e-4))
            return 0;
        F = EVAL(t);
        s = F.h / (3.0 * d);
        if (i >= 2 && (fabs(s) <= 0x1p-90 * T || fabs(F.h) <= 0x1p-95 * size))
            break;
        if (i == 6)
            return 0;
        t = dd_add(t, (dd){ -s, 0.0 });
        if (!(t.h > 0.0 && t.h < T))
            return 0;
    }
    /* where root_calc starts: the sign of its double value of F / 6 changes there. So the start is within rho of the root, and with it every step (their errors: 2^-12, 2^-36, 2^-84, 2^-180 of rho) */
    rho /= d;
    if (!(L * rho <= 0x1p-11 * d) || !(t.h - 4.0 * rho > 0.0) || !(t.h + 4.0 * rho < T))
        return 0;
    err = 2.0 * (fabs(F.h) + 0x1p-98 * size) / (3.0 * d) + 0x1p-118;      /* of t, and of the t of root_calc, which is cut to 120 bits behind the point */
    if (!(t.l + err < 0.5 * (nextafter(t.h, INFINITY) - t.h)) || !(err - t.l < 0.5 * (t.h - nextafter(t.h, 0.0))))
        return 0;
#undef SIZE
#undef EVAL
    *tc = t.h;
    return 1;
}

int tp3g_root(double x, double v, double a, double j, double T, double b, double *tc, tp3g_rpath *p)
{
    uint64_t k[6], hs = 1469598103934665603ULL;
    root_memo *s, *e, t;
    double in[6] = { x, v, a, j, T, b };
    int i, r, nk = 6;

    if (p)
        return root_said(root_calc(x, v, a, j, T, b, tc, p), in);
    for (i = 0; i < 6; i++)
        memcpy(&k[i], &in[i], sizeof(uint64_t));
    for (i = 0; i < nk; i++) {
        hs = (hs ^ k[i]) * 1099511628211ULL;
        hs ^= hs >> 29;
    }
    s = root_cache[(hs >> 7) & (ROOT_MEMO_SETS - 1)];
    for (i = 0; i < 2; i++)
        if (s[i].used && memcmp(s[i].k, k, (size_t)nk * sizeof(uint64_t)) == 0) {
            if (i == 1) {                                       /* the entry just used becomes the newest */
                t = s[1];
                s[1] = s[0];
                s[0] = t;
            }
            if (s[0].r != TP3G_ROOT_NOROOT)
                *tc = s[0].tc;
            return s[0].r;
        }
    r = root_fast(x, v, a, j, T, b, tc) ? TP3G_ROOT_NEWTON : root_calc(x, v, a, j, T, b, tc, NULL);
    if (r == TP3G_ROOT_NEWTON || r == TP3G_ROOT_BISECT || r == TP3G_ROOT_END || r == TP3G_ROOT_NOROOT) {
        s[1] = s[0];
        e = &s[0];
        memcpy(e->k, k, sizeof(k));
        e->tc = r == TP3G_ROOT_NOROOT ? 0.0 : *tc;
        e->r = r;
        e->used = 1;
    }
    return root_said(r, in);
}

int tp3g_bisect_left(const double *a, int n, double x)
{
    int lo = 0, hi = n;

    while (lo < hi) {
        int mid = (lo + hi) / 2;
        if (a[mid] < x)
            lo = mid + 1;
        else
            hi = mid;
    }
    return lo;
}

/* mm. NEAR = half of the border window of the checker (CHK_EPS) and of realtime (TP3_X1_EPS), both 1e-9. A piece that ends inside that window has reached the next cell for them. So a
 * border this close to a joint of two pieces needs no cut, neither at the end of the one nor at the start of the other: the cut would leave a rest of less than 1 ns there, and each of
 * those goes through the repairs of tp3g_stream.c. The other half of the window is for rounding. The two step on by ONE cell at the end of a piece: with a second border within ALONE of
 * the joint (rows thinner than their window) every border is cut */
#define TP3G_SL_NEAR 0.5e-9
#define TP3G_SL_ALONE 2.5e-9

static int sl_pass(const double *S1, int ns1, int k, double u)      /* may the cut at the end of row k be left out beside the joint u? Never at the end of the table */
{
    return k < ns1 - 1 && fabs(S1[k] - u) <= TP3G_SL_NEAR && S1[k + 1] - u > TP3G_SL_ALONE && !(k > 0 && u - S1[k - 1] <= TP3G_SL_ALONE);
}

int tp3g_split_list(const double *S1, int ns1, double x, double v, double a, const tp3g_tok *in, int n, tp3g_tok *out, int cap,
                    double u[3], tp3g_slst *st)
{
    double ux = x, uv = v, ua = a;
    int k, no = 0, went = 0;                    /* went: a piece of this list ends at ux. Before that nothing has stepped on, the cut stays */

    for (k = 0; k < n; k++) {
        double j = in[k].j, T = in[k].h, x2, v2, a2, prev = 0.0, tc = 0.0;   /* SP:127 parse_tok (D14): the token's j and h */
        int ncut = 0, bi, ia, ib, r;
        if (T <= 0.0) {                         /* D15 SP:128-131: verbatim, the walk not advanced */
            st->fl |= TP3G_SL_NP;
            if (no >= cap)
                return -1;
            out[no++] = in[k];
            continue;
        }
        tp3_piece_eval(ux, uv, ua, j, T, &x2, &v2, &a2);       /* D17 SP:134 step (E1) */
        if (x2 > ux) {                          /* D18 SP:136 */
            st->fl |= TP3G_SL_ADV;
            ia = tp3g_bisect_right(S1, ns1, ux);    /* D19 SP:137-139 */
            ib = tp3g_bisect_left(S1, ns1, x2);
            if (went && ib > ia && sl_pass(S1, ns1, ia, ux))
                ia++;
            if (ib > ia && sl_pass(S1, ns1, ib - 1, x2))
                ib--;
            if (ib > ia) {
                st->fl |= TP3G_SL_CROSS;
                for (bi = ia; bi < ib; bi++) {  /* D20-D22 SP:141-153, from the unsplit state */
                    r = tp3g_root(ux, uv, ua, j, T, S1[bi], &tc, NULL);
                    if (r == TP3G_Q_INVALID)
                        return r;
                    if (r == TP3G_ROOT_NOROOT || r == TP3G_ROOT_END) {
                        st->skip[r - TP3G_ROOT_NOROOT]++;
                        st->fl |= TP3G_SL_SKIPR;
                        continue;
                    }
                    if (ncut && !(tc > prev)) {
                        st->skip[2]++;
                        st->fl |= TP3G_SL_SKIPI;
                        continue;
                    }
                    if (no >= cap)              /* D23, D25 SP:154-169: the cut tokens "%s:%r" % (jtxt, tc - prev) (LONG) */
                        return -1;
                    out[no].j = j;
                    out[no].h = tc - prev, TP3G_TOC(out[no], in[k]);
                    out[no++].lng = 1;
                    prev = tc;
                    ncut++;
                }
                if (ncut) {
                    if (no >= cap)
                        return -1;
                    out[no].j = j;
                    out[no].h = T - prev, TP3G_TOC(out[no], in[k]);
                    out[no++].lng = 1;
                }
            }
        }
        if (ncut) {                             /* D24 SP:160-161: S.cuts += len(cutd) - 1 */
            st->cuts += ncut;
            st->fl |= TP3G_SL_CUT;
        } else {                                /* D27 SP:171-172 */
            if (no >= cap)
                return -1;
            out[no++] = in[k];
        }
        ux = x2;                                /* D28 SP:174 */
        uv = v2;
        ua = a2;
        went = 1;
    }
    u[0] = ux;
    u[1] = uv;
    u[2] = ua;
    return no;
}

/* the cell ends a way from lo to hi can be cut at, the margin on both sides included */
static int borders(const double *S1, int ns1, double lo, double hi)
{
    return hi > lo ? tp3g_bisect_right(S1, ns1, hi + TP3G_KD_MARG) - tp3g_bisect_right(S1, ns1, lo - TP3G_KD_MARG) : 0;
}

/* the cell end beside the joint u of two pieces that the writer does not cut, or -1: the rule of sl_pass with half its window, because the writer starts from other last digits */
static int uncut(const double *S1, int ns1, double u)
{
    const double w = 0.5 * TP3G_SL_NEAR;
    const int k = tp3g_bisect_left(S1, ns1, u - w);

    return k < ns1 - 1 && S1[k] <= u + w && S1[k + 1] - u > TP3G_SL_ALONE + w && !(k > 0 && u - S1[k - 1] <= TP3G_SL_ALONE + w) ? k : -1;
}

/* an upper bound of the pieces the writer can make of the list: its pieces and one cut per cell end on its way, counted in runs that only go forward. A cell end at which two pieces
 * meet is not cut and does not count: a stop whose pieces end at the cell ends (tp3g_dstop) counts as many pieces as it has, not twice as many */
int tp3g_nsplit(const double *S1, int ns1, double x, double v, double a, const tp3g_pc *p, int n, int *adv)
{
    double lo = x;                              /* where the present run starts */
    int c = n, last = -1, k, b;                 /* last: the cell end taken off last, each one once in a run */

    for (k = 0; k < n; k++) {
        double x2, v2, a2;
        tp3_piece_eval(x, v, a, p[k].j, p[k].h, &x2, &v2, &a2);
        if (x2 < x) {                           /* back, by rounding: what lies there can be cut again */
            c += borders(S1, ns1, lo, x);
            lo = x2;
            last = -1;
        } else if (x2 > x && adv)
            *adv = 1;
        if (k + 1 < n && x2 > lo && (b = uncut(S1, ns1, x2)) > last) {
            c--;
            last = b;
        }
        x = x2;
        v = v2;
        a = a2;
    }
    return c + borders(S1, ns1, lo, x);
}

int tp3g_kd_split(tp3g_kdsk *kd, const double *S1, int ns1, double x, double v, double a, const tp3g_pc *p, int n, tp3g_tok *out,
                  tp3g_tok *scr, int cap, int *early)
{
    tp3g_slst st;
    double u[3];
    int k, r;

    for (k = 0; k < n; k++) {                   /* D30 M:98: G.tok(j, h) */
        if (k >= cap)
            return -1;
        scr[k].j = p[k].j;
        scr[k].h = p[k].h, TP3G_TOP(scr[k], p[k]);
        scr[k].lng = !tp3g_tok_is_short(p[k].j, p[k].h);
    }
    *early = n == 0;
    if (n == 0)                                 /* D31 M:99-100 */
        return 0;
    memset(&st, 0, sizeof(st));
    r = tp3g_split_list(S1, ns1, x, v, a, scr, n, out, cap, u, &st);
    if (r < 0)
        return r;
    kd->cuts += st.cuts;                        /* D32 M:101-105 */
    for (k = 0; k < 3; k++)
        kd->skip[k] += st.skip[k];
    return r;                                   /* D33 M:106 */
}

/* 1 when the byte ranges [a, a + na) and [b, b + nb) share a byte (empty ranges share none) */
static int ov(const void *a, size_t na, const void *b, size_t nb)
{
    uintptr_t x = (uintptr_t)a, y = (uintptr_t)b;

    return na > 0 && nb > 0 && x < y + nb && y < x + na;
}

/* every piece has a finite j and a finite h >= 0 (n >= 0, p readable); *tot = sum(h) left to right. 0 or TP3G_Q_INVALID */
static int pcs_ok(const tp3g_pc *p, int n, double *tot)
{
    int k;

    *tot = 0.0;
    for (k = 0; k < n; k++) {
        if (!isfinite(p[k].j) || !isfinite(p[k].h) || !(p[k].h >= 0.0))
            return TP3G_Q_INVALID;
        *tot = *tot + p[k].h;
    }
    return 0;
}

int tp3g_cut_first(const tp3g_pc *flat, int n, tp3g_pc *first, int capf, int *nf, tp3g_pc *rest, int capr, int *nr)
{
    double room = TP3G_T, tot = 0.0;            /* D34 M:197-200 */
    int i = 0, kind = 0;
    const size_t z = sizeof(tp3g_pc);

    if (nf)                                     /* the output counts are cleared first; every refusal leaves them 0 */
        *nf = 0;
    if (nr)
        *nr = 0;
    if (!nf || !nr || n < 0 || capf < n || capr < n || (n > 0 && (!flat || !first || !rest)))
        return TP3G_Q_INVALID;
    if (ov(flat, (size_t)n * z, first, (size_t)capf * z) || ov(flat, (size_t)n * z, rest, (size_t)capr * z) ||
        ov(first, (size_t)capf * z, rest, (size_t)capr * z))
        return TP3G_Q_INVALID;                  /* the copies need disjoint storage */
    if (pcs_ok(flat, n, &tot))
        return TP3G_Q_INVALID;
    while (i < n) {
        if (room <= TP3G_EPS12) {               /* D35 M:201-202 */
            kind = 1;
            break;
        }
        if (flat[i].h <= room + TP3G_EPS12) {   /* D36 M:204-207 */
            first[(*nf)++] = flat[i];
            room -= flat[i].h;
            i++;
        } else {                                /* D37 M:208-210 */
            first[*nf].j = flat[i].j;
            first[(*nf)++].h = room, TP3G_PO(first[*nf - 1]);
            rest[0].j = flat[i].j;
            rest[0].h = flat[i].h - room, TP3G_PO(rest[0]);
            memcpy(rest + 1, flat + i + 1, sizeof(tp3g_pc) * (n - i - 1));
            *nr = n - i;
            return 2;
        }
    }
    memmove(rest, flat + i, sizeof(tp3g_pc) * (n - i));     /* D38 M:211 */
    *nr = n - i;
    return kind;
}

/* tick_max's walk. above: once mx > above, the rest of the walk keeps only its piece-time steps (cut_first, the rest sum, the pad, the
 * budget test: every refusal they can give) and drops the counts (nsplit) and the state advance (D42, read only by nsplit): mx can only
 * grow, so the result stays "a count above `above`" or the same refusal. Only when nsplit cannot overflow (c <= (n + 2) (ns1 + 1) <=
 * INT_MAX: a tick has at most n + 2 pieces and one more run than times it goes back, each adding at most ns1), so a skipped count could never have been a refusal (c < 0). */
static int tick_max_k(const double *S1, int ns1, double x, double v, double a, const tp3g_pc *flat, int n, tp3g_pc *w, int capw,
                      double hmax, long budget, tp3g_tmpath *p, int above)
{
    tp3g_pc *f1 = NULL, *f2 = NULL;
    const tp3g_pc *first = NULL;
    tp3g_pc head = { 0 };                   /* #5 B: the first piece of the rest (a split remainder), rest = head, flat[pos + 1 ..] */
    int pos = 0;
    int mx = 0, nr = n, nf = 0, nr2 = 0, k = 0, c = 0;
    long ticks = 0;
    double s = 0.0, tot = 0.0, tot0 = 0.0;
    const int no_ovf = ((long long)(n < 0 ? 0 : n) + 2) * ((long long)(ns1 < 0 ? 0 : ns1) + 1) <= (long long)INT_MAX;

    if (p)
        p->ticks = p->raises = p->tiny = p->eq = p->npad = p->nL = 0;
    /* every check before the scratch is partitioned or written */
    if (n < 0 || n > (INT_MAX - 6) / 4 || !w || (n > 0 && !flat) || capw < 4 * n + 6 ||
        ov(flat, (size_t)n * sizeof(tp3g_pc), w, (size_t)capw * sizeof(tp3g_pc)) || !isfinite(hmax) || !(hmax > 0.0) || budget < 1 ||
        budget > INT_MAX)
        return TP3G_Q_INVALID;
    if (pcs_ok(flat, n, &tot0) || !(tot0 <= hmax))
        return TP3G_Q_INVALID;                  /* a non-finite or negative piece, or the list longer than the caller's Hmax */
    f1 = w;
    f2 = w + n + 2;
    if (n > 0)
        head = flat[0];
    for (; nr > 0; nr = nr2) {                                  /* D39 M:217-218 */
        double room = TP3G_T;
        if (ticks >= budget)                    /* the tick budget is spent and a rest remains: refused, no partial maximum */
            return TP3G_Q_INVALID;
        for (nf = 0; pos < n && !(room <= TP3G_EPS12); ) {      /* D40: tp3g_cut_first's walk and operations, on a cursor */
            if (head.h <= room + TP3G_EPS12) {
                f1[nf++] = head;
                room -= head.h;
                if (++pos < n)
                    head = flat[pos];
            } else {
                f1[nf].j = head.j;
                f1[nf++].h = room, TP3G_PO(f1[nf - 1]);
                head.h = head.h - room, TP3G_PO(head);
                break;
            }
        }
        nr2 = n - pos;
        ticks++;
        first = f1;
        s = 0.0;                                /* the same left-to-right sum (P71), cut off once it is above 1e-12: h >= 0, never falls */
        if (nr2 > 0)
            s = s + head.h;
        for (k = pos + 1; k < n && !(s > TP3G_EPS12); k++)
            s = s + flat[k].h;
        if (p)
            p->ticks++;
        if (s <= TP3G_EPS12) {
            if (p && nr2 > 0) {
                p->tiny++;
                p->eq += s == TP3G_EPS12;
            }
            nr2 = 0;
            k = tp3g_pad_rest(f1, nf, f2, n + 2, &tot);
            if (k < 0)
                return -1;
            if (p)
                p->npad += k > nf;
            first = f2;
            nf = k;
        }
        if (p && p->L) {
            if (p->nL >= p->capL)
                return -1;
            p->L[p->nL++] = nf;
        }
        if (mx > above && no_ovf)               /* P3: the caller's answer is fixed; the refusals above still run */
            continue;
        c = tp3g_nsplit(S1, ns1, x, v, a, first, nf, NULL);    /* D41 M:223-225 */
        if (c < 0)
            return TP3G_Q_INVALID;              /* a refused count is never read as a smaller one */
        if (c > mx) {
            mx = c;
            if (p)
                p->raises++;
        }
        for (k = 0; k < nf; k++) {              /* D42 M:226-227 */
            double x2, v2, a2;
            tp3_piece_eval(x, v, a, first[k].j, first[k].h, &x2, &v2, &a2);
            x = x2;
            v = v2;
            a = a2;
        }
    }
    return mx;
}


int tp3g_tick_max_above(const double *S1, int ns1, double x, double v, double a, const tp3g_pc *flat, int n, tp3g_pc *w, int capw,
                        double hmax, long budget, int above)
{
    return tick_max_k(S1, ns1, x, v, a, flat, n, w, capw, hmax, budget, NULL, above);
}
