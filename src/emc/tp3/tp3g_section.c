/* tp3g_section.c: , chunk S1.4c (see tp3g_section.h). */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "tp3g_section.h"
#include "tp3g_msg.h"
#include <stddef.h>
#include <stdlib.h>
#include "tp3_hrule.h"                  /* the 2^-200 s piece floor */
extern unsigned long long tp3g_hfloor_refused;   /* tp3g_stream.c */
static int creep_land_grid(const tp3g_crin *in, tp3g_crws *w, const tp3g_sink *sk, tp3g_kd *kd, long *co_cap1, long *kd_cap1s,
                           tp3g_admitlog *log, tp3g_creep *o, int *site);
#include "tp3_ovr.h"                   /* tp3_ovr_mul for p33_vmax (guarded; the later include is a no-op) */
/* BY CONSTRUCTION (proof: PROOF-P33-ROUNDING.md). The checker's closed-interval peak chk_x4_vmax (v + a t + j t^2 / 2 at both ends and at the rounded
 * t* = -a / j) is judged "<= cap" with NO tolerance. In binary64 (u = 2^-53, no FMA) it is within 3 u / (1 - 3 u) x (|v| + |a| t + |j| t^2 / 2) of the real value, the real
 * evaluation at a rounded t* is never above the real maximum, and for a piece whose real speed stays in [0, Vm] (Vm = the largest authority of the section, a prior authority
 * included) the sum of the three absolute terms is <= 12 Vm (|a| h <= 5 Vm, |j| h^2 / 2 <= 6 Vm). So a piece whose REAL peak in a window is <= cap - 37 u Vm is accepted there.
 * p33_vc(cap, d) = fl(cap - d), d = fl(Vm x 40 u) (20 to 40 ulp of Vm; a relative 4.4e-15, never a feed haircut), is <= cap - 39 u Vm: the construction target, used ONLY below the
 * construction table V (min with the margin of m), the scalar feed and the bridge's CURRENT target. The published env, vLimit, F x scale and the bridge's prior authority stay exact. */
static double p33_vmax(const tp3g_secin *in)
{
    double vm = 0.0;
    int k;

    for (k = 0; k < in->n; k++) {
        double v = in->rows[k].V;
        if (in->rowF) {
            const double sc = in->parent_scale > in->ovr ? in->parent_scale : in->ovr;      /* a bridge's prior authority is the larger scale */
            const double c = tp3_rp_cap(tp3_ovr_mul(in->rowF[k], sc), tp3_rp_bound(in->rowR, k)), vl = tp3_rp_slider(in->rowR, k, in->vcap);

            if (c < v)
                v = c;
            if (vl > 0.0 && vl < v)
                v = vl;
        }
        if (v > vm)
            vm = v;
    }
    return vm;
}
static inline double p33_res(double vm)
{
    return (vm > 0x1p-900 && vm < 0x1p+900) ? vm * 0x1.4p-48 : 0.0;     /* 40 u = 5 x 2^-50 = 0x1.4p-48, exact; no reserve outside the normal range */
}
static inline double p33_vc(double cap, double d)
{
    return cap - d > 0.0 ? cap - d : cap;
}
static int fin(double z) { return isfinite(z) != 0; }

static int cr_inv(int *site, int s)
{
    *site = s;
    return TP3G_GATE_INVALID;
}

/* M:1662-1665 fail */
static int cr_fail(tp3g_creep *o, const char *why)
{
    o->ok = 0;
    snprintf(o->why, sizeof(o->why), "%.399s", why);
    return 0;
}

/* sum(h for (j, h) in pcs), left to right as Python's sum */
static double hsum(const tp3g_pc *p, int n)
{
    double s = 0.0;
    int k = 0;

    for (k = 0; k < n; k++)
        s += p[k].h;
    return s;
}

/* the landing bound of tp3chk.c END_L and tp3_x3.c END_L: max(1e-9 mm, k x ulp(max(1 mm, |word|))).
 * k = 532 = 4 n + 324, the  formal bound (FORMAL-MARGIN-PROOF.md: a walk of n 1 ms ticks plus the landing rounding), with
 * n = 50 + 2 = the creep's own ticks over a gap of k ulp at J = TP3_J_MIN 1e-3 mm/s3 and |word| in [32768, 65536) mm: so for
 * |word| < 65536 mm every gap above this bound is above creep_margin and the creep starts. Exactly 1e-9 mm below |word| = 16384 mm. */
#define TP3G_END_L_ULP 532.0
/* the  margin M = (4 n + 324) ulp(max(1 mm, |x0|, |end|)) for the creep, n = its own 1 ms ticks + 2 (as
 * s7_end_ticks). The two constants are tp3g_stream7.c's S7_END_M_ULP_TICK and S7_END_M_ULP_BASE. */
static double creep_margin(double x0, double end, double t)
{
    double p = fmax(1.0, fmax(fabs(x0), fabs(end)));

    return (4.0 * (ceil(4.0 * t / TP3G_T) + 2.0) + 2.0 * (TP3G_CAP1 * 9.0 + 18.0)) * (nextafter(p, INFINITY) - p);
}

/* one piece of the creep from s (advanced to its end): 0 when it starts at or beyond the word, ends beyond it or turns at or
 * beyond it; else 2 when it has positive speed on a span whose computed position goes backwards; else 1. Only 1 qualifies. */
static int creep_piece_below(double s[3], double j, double h, double word)
{
    double x = 0.0, v = 0.0, a = 0.0, xa = s[0], t0 = 0.0, cut[4] = { 0.0, 0.0, 0.0, 0.0 };
    long double r[2] = { -1.0L, -1.0L }, q = 0.0L, disc = 0.0L;
    int k, nc = 0, past = !(s[0] < word), bstep = 0;

    tp3_piece_eval(s[0], s[1], s[2], j, h, &x, &v, &a);
    if (j == 0.0) {
        if (s[2] != 0.0)
            r[0] = -(long double)s[1] / (long double)s[2];
    } else {
        disc = (long double)s[2] * s[2] - 2.0L * j * s[1];
        if (disc > 0.0L) {
            q = -(long double)s[2] - copysignl(sqrtl(disc), (long double)s[2]);
            r[0] = q / j;
            r[1] = 2.0L * s[1] / q;
        }
    }
    for (k = 0; k < 2; k++)
        if ((double)r[k] > 0.0 && (double)r[k] < h)
            cut[nc++] = (double)r[k];
    if (nc == 2 && cut[1] < cut[0]) {
        double y = cut[0];
        cut[0] = cut[1];
        cut[1] = y;
    }
    cut[nc] = h;
    for (k = 0; k <= nc; k++) {
        double t1 = cut[k], xm = 0.0, vm = 0.0, am = 0.0, vmax = 0.0;

        tp3_piece_eval(s[0], s[1], s[2], j, t1, &xm, &vm, &am);
        vmax = fmax(s[1] + s[2] * t0 + j * t0 * t0 / 2.0, vm);
        if (j < 0.0 && t0 < -s[2] / j && -s[2] / j < t1)
            vmax = fmax(vmax, tp3_piece_vpeak(s[1], s[2], j, -s[2] / j));
        if (k < nc && !(xm < word))
            past = 1;
        if (vmax > 0.0 && xm < xa)
            bstep = 1;
        xa = xm;
        t0 = t1;
    }
    s[0] = x;
    s[1] = v;
    s[2] = a;
    return (past || !(x <= word)) ? 0 : bstep ? 2 : 1;
}

/* two walk results (1 / 2 / 0 as above) as one: a passed word outranks a back-step */
static int creep_join(int a, int b)
{
    return (a == 0 || b == 0) ? 0 : (a == 2 || b == 2) ? 2 : 1;
}

/* 1 = v, the computed end speed of the piece (v0, a0, j, h), is within its own rounding bound of zero: |v| <= gamma6 x
 * (|v0| + |a0 h| + |j h^2 / 2|), gamma6 = 6u / (1 - 6u), u = 2^-53. A bound that is not finite gives 0. */
static int creep_v_is_residue(double v0, double a0, double j, double h, double v)
{
    const double g6 = 6.0 * 0x1p-53 / (1.0 - 6.0 * 0x1p-53);
    const double scale = fabs(v0) + fabs(a0 * h) + fabs(j * h * h / 2.0);

    return isfinite(scale) && fabs(v) <= g6 * scale;
}

/*  (point 4): the checker's single-window cap path, mirrored for the stored stop (tp3chk.c
 * x4_cap_piece / x4_cap_interval). A part of a piece between its velocity roots whose computed end lies below its computed start
 * is enclosed as [lo, hi] = xa -/+ (ex + reach), ex = 2^-46 (|x| + |v| t0 + |a| t0^2 / 2 + |j| t0^3 / 6), and the checker asks
 * for hi < the end of the chunk and of the cell holding lo. A stop that turns within that enclosure of a cell end (the section
 * end most of all) is refused although it never passes the word. Here a part whose computed end lies below its start, or whose
 * whole motion (reach) is inside ex, so that rounding decides which end is computed higher (the checker's state may differ from
 * this one by rounding), must keep its highest point below the cell end by twice ex + reach. Otherwise the turning piece's
 * release jerk is raised by 1, 2, 4 ... ulp, h
 * unchanged, until the list passes (the  close): without the turn the words take the checker's ordinary exact test.
 * No comparison is widened. A list that cannot be closed is passed on unchanged, and the checker judges it as before (the
 * limits, the section end and the final rest are checked on the complete list before any word is written).
 * Called for every stored stop: the stream loop's (sw_branch) and the creep's, which goes to the real sink directly. */
#include <float.h>
#include "tp3chk_eval.h"                /* chk_x4_*, the checker's own enclosure arithmetic; the #line below the block restores the numbering */
#define X4S_CLOSE_ULP 1024.0

static int x4s_part_ok(const tp3g_env *e, double x, double v, double a, double j, double t0, double end)
{
    double xa = chk_x4_position(x, v, a, j, t0);
    double xmax = chk_x4_position(x, v, a, j, end);
    int c1 = TP3G_ROW_LO(e), ch = TP3G_ROW_HI(e);

    if (!(xa <= e->end && xmax <= e->end)) return 0;                /* no success past the section end, on any path */

    if (chk_x4_vmax(v, a, j, t0, end) <= 0.0) return 1;                                        /* no positive speed: the checker skips the part */
    {
        double reach, ex, guard, lo, hi;

        chk_x4_margin(x, v, a, j, t0, end, &reach, &ex);
        guard = 2.0 * (ex + reach);

        if (xmax >= xa && reach > ex) return 1;     /* real motion (beyond the rounding margin), computed forward: ordinary test */
        lo = (xmax < xa ? xmax : xa) - guard;
        hi = (xmax < xa ? xa : xmax) + guard;
        while (c1 < ch) {                                           /* the cell holding lo; chunk ends are cell ends */
            int mid = c1 + (ch - c1) / 2;
            if (e->s1[RR_IDX(mid, e->slot_mask)] <= lo) c1 = mid + 1;
            else ch = mid;
        }
        return c1 < TP3G_ROW_HI(e) && e->s0[RR_IDX(c1, e->slot_mask)] <= lo && hi < e->s1[RR_IDX(c1, e->slot_mask)];
    }
}

/* 1 = every part passes, 0 = a part does not, -1 = the velocity roots are not finite (the stop is then not changed) */
static int x4s_piece_ok(const tp3g_env *e, double x, double v, double a, double j, double h)
{
    double r[2], from = 0.0;
    int nr = chk_x4_roots(v, a, j, r);

    if (nr < 0) return -1;
    for (int i = 0; i < nr; i++) {
        if (r[i] > from && r[i] < h) {
            if (!x4s_part_ok(e, x, v, a, j, from, r[i])) return 0;
            from = r[i];
        }
    }
    return x4s_part_ok(e, x, v, a, j, from, h);
}

static void x4s_step(double s[3], double j, double h)     /* the checker's own state grouping */
{
    double x = s[0] + (s[1] * h + s[2] * h * h / 2.0 + j * h * h * h / 6.0);
    double v = s[1] + s[2] * h + j * h * h / 2.0;

    s[2] = s[2] + j * h;
    s[1] = v;
    s[0] = x;
}

/* one piece's end and highest position, highest speed and |a|, and the smallest J, A, V of every cell from the one holding its
 * lowest position to the last one it reaches or touches. : and of both cells of every cell edge whose checker window
 * (tp3chk.c win_piece: [s_e - w, s_e + w], w = chk_win_w(s_e)) meets the piece, the neighbour that the position alone does not reach too */
typedef struct { double xe, xhi, vmax, amax, J, A, V; int c0, c1; } x4s_ext;     /* c0 .. c1: the cells J, A, V were taken over */

static x4s_ext x4s_extent(const tp3g_env *e, const double s[3], double j, double h)
{
    double r[2], end[3] = { s[0], s[1], s[2] }, lo, ts = j < 0.0 ? -s[2] / j : 0.0;
    int nr = chk_x4_roots(s[1], s[2], j, r), c = TP3G_ROW_LO(e), ch = TP3G_ROW_HI(e);
    x4s_ext q;

    x4s_step(end, j, h);
    q.xe = end[0];
    lo = q.xe < s[0] ? q.xe : s[0];
    q.xhi = q.xe < s[0] ? s[0] : q.xe;
    for (int i = 0; i < nr; i++) {
        double turn[3] = { s[0], s[1], s[2] };

        if (!(r[i] > 0.0 && r[i] < h)) continue;
        x4s_step(turn, j, r[i]);
        if (turn[0] < lo) lo = turn[0];
        if (turn[0] > q.xhi) q.xhi = turn[0];
    }
    q.vmax = end[1] > s[1] ? end[1] : s[1];
    if (ts > 0.0 && ts < h && s[1] + s[2] * ts + j * ts * ts / 2.0 > q.vmax) q.vmax = s[1] + s[2] * ts + j * ts * ts / 2.0;
    q.amax = fabs(end[2]) > fabs(s[2]) ? fabs(end[2]) : fabs(s[2]);
    while (c < ch) {
        int mid = c + (ch - c) / 2;
        if (e->s1[RR_IDX(mid, e->slot_mask)] <= lo) c = mid + 1;
        else ch = mid;
    }
    if (c >= TP3G_ROW_HI(e)) c = TP3G_ROW_HI(e) - 1;
    q.J = e->J[RR_IDX(c, e->slot_mask)]; q.A = e->A[RR_IDX(c, e->slot_mask)]; q.V = e->V[RR_IDX(c, e->slot_mask)];
    q.c0 = q.c1 = c;
    for (c++; c < TP3G_ROW_HI(e) && e->s0[RR_IDX(c, e->slot_mask)] <= q.xhi; c++) {
        q.c1 = c;
        if (e->J[RR_IDX(c, e->slot_mask)] < q.J) q.J = e->J[RR_IDX(c, e->slot_mask)];
        if (e->A[RR_IDX(c, e->slot_mask)] < q.A) q.A = e->A[RR_IDX(c, e->slot_mask)];
        if (e->V[RR_IDX(c, e->slot_mask)] < q.V) q.V = e->V[RR_IDX(c, e->slot_mask)];
    }
    {                                                               /* edge windows as win_piece; the search bound uses only chk_win_w, widened past the far end */
        const double smax = fabs(lo) > fabs(q.xhi) ? fabs(lo) : fabs(q.xhi), w0 = chk_win_w(smax), wb = chk_win_w(smax + w0) + w0;
        int g = TP3G_ROW_LO(e), gh = TP3G_ROW_HI(e) - 1;

        while (g < gh) {                                            /* the first edge g (cells g, g + 1) with s1[g] >= lo - wb */
            int mid = g + (gh - g) / 2;
            if (e->s1[RR_IDX(mid, e->slot_mask)] >= lo - wb) gh = mid;
            else g = mid + 1;
        }
        for (; g + 1 < TP3G_ROW_HI(e) && e->s1[RR_IDX(g, e->slot_mask)] <= q.xhi + wb; g++) {
            const double se = e->s1[RR_IDX(g, e->slot_mask)], we = chk_win_w(se);

            if (!(q.xhi >= se - we && lo <= se + we)) continue;
            for (int z = g; z <= g + 1; z++) {
                if (z < q.c0) q.c0 = z;
                if (z > q.c1) q.c1 = z;
                if (e->J[RR_IDX(z, e->slot_mask)] < q.J) q.J = e->J[RR_IDX(z, e->slot_mask)];
                if (e->A[RR_IDX(z, e->slot_mask)] < q.A) q.A = e->A[RR_IDX(z, e->slot_mask)];
                if (e->V[RR_IDX(z, e->slot_mask)] < q.V) q.V = e->V[RR_IDX(z, e->slot_mask)];
            }
        }
    }
    if (nr < 0) q.c0 = -1;                                          /* not finite: x4s_lim refuses */
    return q;
}

/* the limits of one piece of the candidate list (state s, jerk j) against the same piece of the stop as built (state o, jerk
 * j0). The end stays at or below the section end and the s1 of the cell where the piece ended as built. A changed jerk word never
 * exceeds a covered cell's J. A change never creates an excess of J (unchanged words), V or A that the stop as built did not have. */
static int x4s_lim(const tp3g_env *e, const double s[3], double j, const double o[3], double j0, double h)
{
    const x4s_ext q = x4s_extent(e, s, j, h), p = x4s_extent(e, o, j0, h);
    int c = TP3G_ROW_LO(e), ch = TP3G_ROW_HI(e);

    while (c < ch) {
        int mid = c + (ch - c) / 2;
        if (e->s1[RR_IDX(mid, e->slot_mask)] < p.xe) c = mid + 1;
        else ch = mid;
    }
    if (c >= TP3G_ROW_HI(e)) c = TP3G_ROW_HI(e) - 1;
    if (!(q.xe <= e->s1[RR_IDX(c, e->slot_mask)] && q.xe <= e->end && q.xhi <= e->end)) return 0;
    if (q.c0 < 0 || p.c0 < 0) return 0;
    /* "no worse than as built" compares piece-wide maxima, which equal per-cell maxima only when both pieces sit in the same
     * single cell */
    const int one = q.c0 == q.c1 && p.c0 == p.c1 && q.c0 == p.c0;
    if (!(fabs(j) <= q.J || (one && j == j0 && !(fabs(j0) <= p.J)))) return 0;
    if (!(q.vmax <= q.V || (one && q.vmax <= p.vmax))) return 0;
    return q.amax <= q.A || (one && q.amax <= p.amax);
}

/* the complete candidate list c, against the stop as built t: every piece passes the mirror and the limits, and it ends at
 * rest (the  bounds) at or below the section end */
static int x4s_list_ok(const tp3g_env *e, double x, double v, double a, const tp3g_tok *t, const tp3g_tok *c, int n)
{
    double s[3] = { x, v, a }, o[3] = { x, v, a };

    for (int k = 0; k < n; k++) {
        double h = c[k].lng ? c[k].h : TP3G_T;

        if (h > 0.0 && !(x4s_piece_ok(e, s[0], s[1], s[2], c[k].j, h) == 1 && x4s_lim(e, s, c[k].j, o, t[k].j, h))) return 0;
        x4s_step(s, c[k].j, h);
        x4s_step(o, t[k].j, h);
    }
    return s[0] <= e->end && fabs(s[1]) <= TP3G_RCL_V && fabs(s[2]) <= TP3G_RCL_A;
}

/* the stored stop t[0 .. n-1] from (x, v, a); changes release jerk words only. The changes are made on a scratch copy and written to t
 * only after the complete list passes x4s_list_ok; otherwise t stays as built, byte for byte.
 * the scratch copy is a fixed buffer on the stack, no allocation: the result is a pure function of (e, x, v, a, t, n),
 * so the creep's dry pass and its emit pass, which call this on equal inputs, get equal words by construction; a list longer than the
 * buffer (the creep's own cap is TP3G_CAP2 = 512 pieces, refused before this call) stays as built, in both passes alike. */
#define X4S_NCAND 512
static void x4s_close(const tp3g_env *e, long row, double x, double v, double a, tp3g_tok *t, int n, const char *site)
{
    double s[3] = { x, v, a }, o[3] = { x, v, a };
    tp3g_tok cand[X4S_NCAND];
    int changed = 0;

    if (n <= 0 || n > X4S_NCAND) return;
    memcpy(cand, t, (size_t)n * sizeof(*cand));
    for (int k = 0; k < n; k++) {
        double h = t[k].lng ? t[k].h : TP3G_T, j = t[k].j;

        const int as_built = h > 0.0 && j > 0.0 && s[2] < 0.0 ? x4s_piece_ok(e, s[0], s[1], s[2], j, h) : 1;

        if (as_built < 0)                                       /* roots not finite: the stop stays as built */
            return;
        if (!as_built) {
            double u = nextafter(j, INFINITY) - j, jn = j;
            int found = 0;

            for (double m = 1.0; !found && m <= X4S_CLOSE_ULP; m *= 2.0) {
                double q[3] = { s[0], s[1], s[2] };

                jn = j + m * u;
                x4s_step(q, jn, h);
                found = x4s_piece_ok(e, s[0], s[1], s[2], jn, h) == 1 && x4s_lim(e, s, jn, o, j, h) &&
                        (k + 1 < n || (q[0] <= e->end && fabs(q[1]) <= TP3G_RCL_V && fabs(q[2]) <= TP3G_RCL_A));
            }
            if (!found)                                         /* 1024 ulp exhausted: the whole stop stays as built */
                return;
            cand[k].j = j = jn;
            changed = 1;
        }
        x4s_step(s, j, h);
        x4s_step(o, t[k].j, h);
    }
    if (changed && x4s_list_ok(e, x, v, a, t, cand, n))
        memcpy(t, cand, (size_t)n * sizeof(*t));
    (void)row; (void)site;
}
#define X4S_CLOSE(e, row, x, v, a, t, n, site) x4s_close(e, row, x, v, a, t, n, site)
/* the first velocity turn of the piece inside (0, h), h = none. The roots as creep_piece_below and tp3chk.c x4_cap_piece
 * compute them (at j = 0 the checker divides in binary64, the walk above in long double: the smaller of the two). */
static double creep_first_turn(double v, double a, double j, double h)
{
    long double r[2] = { -1.0L, -1.0L }, q = 0.0L, disc = 0.0L;
    double t = h;
    int k;

    if (j == 0.0) {
        if (a != 0.0) {
            r[0] = -(long double)v / (long double)a;
            r[1] = (long double)(-v / a);
        }
    } else {
        disc = (long double)a * a - 2.0L * j * v;
        if (disc > 0.0L) {
            q = -(long double)a - copysignl(sqrtl(disc), (long double)a);
            r[0] = q / j;
            r[1] = 2.0L * v / q;
        }
    }
    for (k = 0; k < 2; k++)
        if ((double)r[k] > 0.0 && (double)r[k] < t)
            t = (double)r[k];
    return t;
}

/* a creep stored stop whose LAST piece the strict rule above refuses only by rounding (it starts below the word, ends at
 * or below it, its end speed is the rounding residue of zero) dips below zero speed by that residue and so turns on the word just
 * before its end. Its release jerk is raised by 1, 2, 4 ... ulp, h unchanged, until the speed no longer reaches zero inside it: no
 * interior turn, so tp3chk.c x4_cap_interval never starts a window on the word. (Cutting h back to the turn instead leaves
 * sqrt(2 |j| |residue|) of acceleration, which the admission gate's rest test refuses.) The new piece must pass the UNCHANGED strict
 * rule with 1, end at a speed >= 0 inside the  bounds and pass the admission gate again. Returns 1 when t[m - 1] changed;
 * anything else stays for Gate 5 to refuse. */
#define CREEP_CLOSE_ULP 1024.0
static int creep_close_rest(const tp3g_env *env, const double xd[3], tp3g_tok *t, int m, double word)
{
    tp3g_pc pc[TP3G_CREEP_PC];
    tp3g_admitlog al;
    char why[256] = "";
    double s[3] = { xd[0], xd[1], xd[2] }, c[3] = { 0.0, 0.0, 0.0 }, j = 0.0, h = 0.0, jn = 0.0, u = 0.0, n = 0.0;
    int k, found = 0;

    if (m < 1 || m > TP3G_CREEP_PC)
        return 0;
    for (k = 0; k + 1 < m; k++)
        tp3_piece_eval(s[0], s[1], s[2], t[k].j, t[k].h, &s[0], &s[1], &s[2]);
    j = t[m - 1].j;
    h = t[m - 1].h;
    memcpy(c, s, sizeof(c));
    if (creep_piece_below(c, j, h, word) != 0)
        return 0;                                                   /* the strict rule accepts it: no word changes */
    if (!(s[0] < word && c[0] <= word && creep_v_is_residue(s[1], s[2], j, h, c[1])))
        return 0;                                                   /* a real pass of the word or a real reversal */
    if (!(j > 0.0 && s[2] < 0.0))
        return 0;                                                   /* only a release of a deceleration */
    u = nextafter(j, INFINITY) - j;
    for (n = 1.0; !found && n <= CREEP_CLOSE_ULP; n *= 2.0) {
        jn = j + n * u;
        memcpy(c, s, sizeof(c));
        found = creep_piece_below(c, jn, h, word) == 1 && c[1] >= 0.0 && creep_first_turn(s[1], s[2], jn, h) == h;
    }
    if (!(found && fabs(c[1]) <= TP3G_RCL_V && fabs(c[2]) <= TP3G_RCL_A))
        return 0;
    memset(pc, 0, sizeof(pc));
    for (k = 0; k < m; k++) {
        pc[k].j = t[k].j;
        pc[k].h = t[k].h;
    }
    pc[m - 1].j = jn;
    memset(&al, 0, sizeof(al));
    if (tp3g_admit(env, xd[0], xd[1], xd[2], pc, m, why, sizeof(why), &al) <= 0)
        return 0;
    t[m - 1].j = jn;
    return 1;
}

/* one list from s, cut at the cells as it will be published (tp3g_kd_split on scratch counters). 1 = qualifies, 0 = something
 * passes the word, 2 = a back-step only, -1 = the split fails. */
static int creep_exact_rest(const double s[3], double word)
{
    const double target[3] = { word, 0.0, 0.0 };

    return memcmp(s, target, sizeof(target)) == 0;
}

/* Walk the actual cell-split piece. Positive-duration padding at the
 * endpoint is legal only from exact rest. */
static int creep_exact_piece(const tp3g_crin *in, tp3g_crws *w,
                             const tp3g_pc *p, double s[3])
{
    tp3g_kdsk z = { 0 };
    int e, m, ok = 1;

    m = tp3g_kd_split(&z, in->S1, in->ns1, s[0], s[1], s[2],
                      p, 1, w->tok, w->scr, TP3G_S7_TOK, &e);
    if (m < 1)
        return 0;
    for (int k = 0; k < m; k++) {
        const double j = w->tok[k].j, h = w->tok[k].h;

        if (!tp3_h_valid(h))
            return 0;
        if (!(j == 0.0 && creep_exact_rest(s, in->tab->s1end)))
            ok = creep_join(ok, creep_piece_below(s, j, h, in->tab->s1end));
    }
    return ok == 1;
}

/* At the midpoint close acceleration from the walked first piece. With
 * zero midpoint acceleration, the last two pieces have a closed-form
 * brake. The final release is derived from the actual third-piece words. */
static int creep_exact_trial(const tp3g_crin *in, tp3g_crws *w,
                             const double h[4], double j, double J, int land,    /* land: the end word itself, else any rest before it */
                             tp3g_pc p[4], double *end)
{
    double s[3], r[3], release;
    int legal = 1;

    memcpy(s, in->xd, sizeof(s));
    for (int k = 0; k < 4; k++) {
        if (k == 1)
            j = -s[2] / h[1];
        else if (k == 2)
            j = -(2.0 * s[1] / (h[2] + h[3]) + s[2]) / h[2];
        else if (k == 3)
            j = -s[2] / h[3];
        p[k].j = j;
        p[k].h = h[k];
        TP3G_PO(p[k]);
        legal &= fabs(j) <= J;
        if (k < 3)
            legal &= creep_exact_piece(in, w, &p[k], s);
    }
    release = p[3].j;
    for (int k = 0; k < 3; k++) {
        p[3].j = k == 0 ? release : nextafter(release, k == 1 ? INFINITY : -INFINITY);
        TP3G_PO(p[3]);
        memcpy(r, s, sizeof(r));
        int ok = creep_exact_piece(in, w, &p[3], r);
        *end = r[0];
        if (legal && ok && fabs(p[3].j) <= J && creep_exact_rest(r, land ? in->tab->s1end : r[0]))
            return 1;
    }
    return 0;
}

/* The four durations of split k of the landing. 0 to 23: parts of 2^-13 s, they reach g = J x 4.85e-12 s^3. Behind them, only when none of those meets the end word with speed and acceleration exactly 0: every split of
 * 1 to 4 times 2^-14 s each, the longest first; they reach R = J x 2^-35 s^3 (4 x 0.244 ms), and up to 0.6 R one was found in 1,500 of 1,500 cases (mean 15 tries, most 225) */
#define CREEP_SPLITS (24 + 256)
static void creep_split(int k, double h[4])
{
    const int m = k - 24;
    const double t = m < 0 ? ldexp(1.0, -13 - k / 8) : 0x1p-14;

    h[0] = m < 0 ? t : t * (4 - (m & 3));
    h[1] = m < 0 ? (k & 1 ? t / 2.0 : t) : t * (4 - (m >> 2 & 3));
    h[2] = m < 0 ? t : t * (4 - (m >> 4 & 3));
    h[3] = m < 0 ? t * ((1 << (1 + (k / 2) % 4)) - 1) : t * (4 - (m >> 6 & 3));
}

/* THE LAST STEPS. Where the way g that is left is longer than LAST_STEP_PART of the reach R (the margin of the aim after many metres, a small jerk along the path, a low feed), a step comes nearer first, again and again from rest to rest,
 * until one can land. This step: four equal pieces of 2^-12 s, peak speed j x 2^-24 s^2, peak acceleration j x 2^-12 s (J keeps both within the limits), way j x 2^-35 s^3; it leaves a quarter of R, or half the way where no landing was
 * found. A jerk of 24 bits ends it exactly at rest; where it starts a hair off rest or a cell edge cuts it, one of the shorter ones does. 1 = p, *end (its rest) */
#define LAST_STEP_PART 0.5
static int creep_near(const tp3g_crin *in, tp3g_crws *w, double J, double g, tp3g_pc p[4], double *end)
{
    static const double h[4] = { 0x1p-12, 0x1p-12, 0x1p-12, 0x1p-12 };
    const double j = g * 0x1p35 > J * LAST_STEP_PART ? fmin(J, g * 0x1p35 - J / 4.0) : g * 0x1p34;

    for (int k = 0; k < 64; k++)
        if (creep_exact_trial(in, w, h, (float)(j * (1.0 - k / 64.0) * (1.0 - 1e-7)), J, 0, p, end) && *end > in->xd[0])
            return 1;
    return 0;
}

/* Correct the nominal distance using the walked endpoint and bound the
 * search on overshoot. Different dyadic durations change the distribution
 * of position roundoff, especially when the gap is one representable word. */
static int creep_aim(const tp3g_crin *in, tp3g_crws *w, double J, double g,
                     tp3g_pc p[4])
{
    const double word = in->tab->s1end;
    const double ulp = word - nextafter(word, -INFINITY);

    for (int shape = 0; shape < CREEP_SPLITS; shape++) {
        double h[4];
        creep_split(shape, h);
        const double full = h[0] + h[1] + h[2] + h[3];
        const double gain = h[0] * (h[0] * h[0] / 6.0 + h[0] * h[1] / 2.0 + h[1] * h[1] / 3.0
                            + (h[0] + h[1]) * (2.0 * h[2] + h[3]) / 6.0);
        double lo = 0.0, hi = J, j = fmin(J, g / gain);

        if (full > TP3G_T || !(j > 0.0) || g > J * gain + 4.0 * ulp)
            continue;
        for (int i = 0; i < 24; i++) {
            double end = in->xd[0], next;

            if (tp3g_s7_ck)
                tp3g_s7_ck();
            if (in->opportunity && !in->opportunity())
                return -1;
            if (creep_exact_trial(in, w, h, j, J, 1, p, &end))
                return 1;
            if (end > word)
                hi = j;
            else if (end < word)
                lo = j;
            next = j + (word - end) / gain;
            if (end == word) {
                for (int q = 0; q < 8; q++) {
                    double probe = j + (q / 2 + 1) * (q & 1 ? 1.0 : -1.0) * (ulp / (8.0 * gain));

                    if (probe > 0.0 && probe <= J &&
                        creep_exact_trial(in, w, h, probe, J, 1, p, &end))
                        return 1;
                }
                next = nextafter(j, i & 1 ? INFINITY : -INFINITY);
            }
            if (!(next > lo && next < hi) || next == j)
                next = lo + (hi - lo) / 2.0;
            if (next == j)
                break;
            j = next;
        }
    }
    return 0;
}

/* M:1678-1680 the gate's text "{..} rev %d worst " (the counters as tp3g_stream7's s7_gate prints them; worst's repr is not produced) */
static void gate_txt(const tp3g_sgres *g, char *txt, size_t tn)
{
    const char *nm[4] = { "over_V_inst", "over_A_inst", "over_J_inst", "vneg" };
    long val[4] = { 0, 0, 0, 0 };
    int k, first = 1;
    size_t o = 0;

    val[0] = g->cap1 ? 0 : g->ct.oV;
    val[1] = g->cap1 ? 0 : g->ct.oA;
    val[2] = g->cap1 ? 0 : g->ct.oJ;
    val[3] = g->cap1 ? 0 : g->ct.vneg;
    o += (size_t)snprintf(txt + o, tn - o, "{");
    for (k = 0; k < 4 && o < tn; k++)
        if (val[k]) {
            o += (size_t)snprintf(txt + o, tn - o, "%s'%s': %ld", first ? "" : ", ", nm[k], val[k]);
            first = 0;
        }
    if (g->cap1 && o < tn)
        o += (size_t)snprintf(txt + o, tn - o, "'cap1': 1");
    if (o < tn)
        snprintf(txt + o, tn - o, "} rev %ld worst ", g->cap1 ? 0L : g->rev);
} static double d8889_creep_j(const tp3g_tab *t, int ic, int ie, double g, double J);

/* one published constant-jerk piece (j, h) from its declared start s: 1 = the speed is <= cap at the start, at the end and
 * at an interior velocity extremum (exact, no tolerance; a NaN does not pass). Else 0 and *vbad = the speed above cap. */
static int creep_piece_vcap(const double s[3], double j, double h, double cap, double *vbad)
{
    double v[3] = { s[1], 0.0, s[1] }, x2 = 0.0, a2 = 0.0;
    int k;

    tp3_piece_eval(s[0], s[1], s[2], j, h, &x2, &v[1], &a2);
    if (j != 0.0 && -s[2] / j > 0.0 && -s[2] / j < h)
        v[2] = tp3_piece_vpeak(s[1], s[2], j, -s[2] / j);
    for (k = 0; k < 3; k++)
        if (!(v[k] <= cap)) {
            *vbad = v[k];
            return 0;
        }
    return 1;
}

/* the limits of the gap [x, x + g] in creep_body's order of operations, shared with way_left of tp3g_stream7.c. ic / ie: the rows
 * touched; J, A: their smallest; vcap: their smallest target vt (table V without one); jc = 4 ve^3 / g^2, ve = vcap (1 - 1e-7). 1 = a target
 * that is not finite and positive (vcap and jc are then not set), else 0 */
int tp3g_creep_limits(const tp3g_tab *t, const double *vt, double x, double g, int *ic, int *ie, double *J, double *A, double *vcap, double *jc)
{
    const double *v = vt ? vt : t->V;
    double ve = 0.0;
    int k = 0;

    *ic = tp3g_bisect_right(t->s0, t->n, x - TP3G_EPSC) - 1;     /* M:1655-1657 ci: max(bisect_right - 1, 0) */
    if (*ic < 0)
        *ic = 0;
    *ie = tp3g_bisect_right(t->s0, t->n, x + g + TP3G_EPSC) - 1;
    if (*ie < 0)
        *ie = 0;
    *J = t->J[*ic];                                              /* min(tab.J[ic:ie + 1]): ie >= ic (x + g + EPSC > x - EPSC) */
    *A = t->A[*ic];
    for (k = *ic + 1; k <= *ie; k++) {
        *J = tp3g_pymin(*J, t->J[k]);
        *A = tp3g_pymin(*A, t->A[k]);
    }
    *vcap = v[*ic];
    for (k = *ic; k <= *ie; k++) {                               /* every cell: pymin would drop a NaN */
        if (!(fin(v[k]) && v[k] > 0.0))
            return 1;
        *vcap = tp3g_pymin(*vcap, v[k]);
    }
    ve = *vcap * (1.0 - 1e-7);
    *jc = 4.0 * ve * ve * ve / (g * g);
    return 0;
}

static int creep_body(const tp3g_crin *in, tp3g_crws *w, const tp3g_sink *sk, tp3g_kd *kd, long *co_cap1, long *kd_cap1s,
                      tp3g_admitlog *log, tp3g_creep *o, int *site, int capped, int *gate_ref, int vsh, int *vover)
{
    double x = 0.0, v = 0.0, a = 0.0, g = 0.0, J = 0.0, c[3] = { 0.0, 0.0, 0.0 }, xend = 0.0;
    tp3g_pc pcs[4] = { { 0.0, 0.0 }, { 0.0, 0.0 }, { 0.0, 0.0 }, { 0.0, 0.0 } }, *flat = NULL, *rest = NULL;
    int nflat = 0, nf = 0, nr = 0, np = 0, i = 0, k = 0, ic = 0, ie = 0, cur = 0;
    long n = 0, N = 0;
    char why[320] = "", txt[200] = "";
    double rsum = 0.0;                                               /* the creep's own chain, sum of |v| + |a h| + |j h^2 / 2| */
    int rnp = 0;                                                     /* _REST_FIT lines of the creep rows */
    double vcap = 0.0, vbad = 0.0; tp3g_crin at;                     /* the reduced target over the creep cells (in->vt only); at: in, from where the next step starts */

    if (!site)
        return TP3G_GATE_INVALID;
    *site = TP3G_SECI_NONE;
    if (!o)
        return cr_inv(site, TP3G_SECI_ENTRY);
    memset(o, 0, sizeof(*o));
    if (!in || !w || !sk || !sk->stream || !sk->branch || !sk->ck || !kd || !co_cap1 || !kd_cap1s || !log || !in->tab || !in->env ||
        !in->S1 || in->ns1 < 1 || !tp3g_gate_tab_ok(in->tab) || !tp3g_gate_env_ok(in->env) || !fin(in->x) || !fin(in->v) || !fin(in->a) ||
        !fin(in->xd[0]) || !fin(in->xd[1]) || !fin(in->xd[2]) || in->N < 0)
        return cr_inv(site, TP3G_SECI_ENTRY);
    x = in->xd[0];                                                  /* from where the published chain rests, as the rows declare it */
    v = in->v;
    a = in->a;
    N = in->N;
    g = in->tab->s1end - x;                                         /* M:1650-1652 */
    o->g = g;
    o->ok = 1;
    if (creep_exact_rest(in->xd, in->tab->s1end))
        return 0;
    if (!(g > 0.0))
        return cr_fail(o, "terminal LAND leaves no room to reach exact rest");
    if (fabs(in->xd[1]) > TP3G_RCL_V || fabs(in->xd[2]) > TP3G_RCL_A) {      /* never a non-rest state into the 4-piece creep */
        tp3g_rcl ro = { in->xd[1], in->xd[2], TP3G_RCL_V, 0.0, 0.0, in->env->end - in->xd[0], 1 };

        tp3g_rest_diag(NULL, "creep_entry", in->N, -1, &ro, -1);
        return cr_fail(o, "rest refused at the creep entry: the published chain is not at rest (TP3_REST_FIT line)");
    }
    at = *in;
    w->st[0][0] = x;                                                /* M:1667-1669 */
    w->st[0][1] = v;
    w->st[0][2] = a;
    c[0] = x;
    c[1] = v;
    c[2] = a;
    do {                                                            /* THE LAST STEPS (creep_near): one step of 1 ms from rest to rest each time, until one lands */
        double gA = 0.0, gv = 0.0, gjc = 0.0, end = in->tab->s1end, Jn;
        const int gbad = tp3g_creep_limits(in->tab, in->vt, at.xd[0], g, &ic, &ie, &J, &gA, &gv, &gjc);

        Jn = tp3g_pymin(J, gA * 0x1p12);
        /* the creep is a stop of this run too and may not pass the end word (tp3chk.c x4_cap_interval): walk it exactly as it
         * will be published and correct the aim, instead of staying a whole margin short. */
        if (capped)
            J = d8889_creep_j(in->tab, ic, ie, g, J);
        if (in->vt) {                                               /* UNK (a): the ideal peak J^(1/3) (g/2)^(2/3) <= F x scale */
            double jc = gjc;

            if (gbad)
                return cr_fail(o, "creep target or jerk non-positive");
            if (!n)                                                 /* the first way touches every row of the later ones */
                vcap = gv;
            if (!(fin(jc) && jc > 0.0 && fin(J) && J > 0.0))       /* jc underflows to 0 for a tiny target: refused before the division */
                return cr_fail(o, "creep target or jerk non-positive");
            J = ldexp(tp3g_pymin(J, jc), -vsh);                     /* vsh = the halvings of a re-aim (creep_once) */
            if (!(J > 0.0))
                return cr_fail(o, "creep peak exceeds reduced feed target");
        }
        Jn = tp3g_pymin(Jn, (in->vt ? vcap : gv) * 0x1p24);         /* the jerk with which creep_near keeps the acceleration (above) and the lowest speed limit of the whole way */
        i = g <= J * LAST_STEP_PART * 0x1p-35 ? creep_aim(&at, w, J, g, pcs) : 0;
        if (!i)
            i = creep_near(&at, w, Jn, g, pcs, &end);
        if (i < 0)
            return cr_fail(o, "candidate opportunity expired");
        if (!i && vsh)
            return cr_fail(o, "creep peak exceeds reduced feed target");
        if (!i) {
            fprintf(TP3G_ERR, "TP3G_CREEP_REFUSE tp3g_section.c:tp3g_creep_land_grid line %d gap %.17g mm M %.17g mm x %.17g mm word %.17g mm J %.17g step %ld\n",
                    __LINE__, g, creep_margin(at.xd[0], in->tab->s1end, pow(g / (2.0 * J), 1.0 / 3.0)), at.xd[0], in->tab->s1end, J, n);
            return cr_inv(site, TP3G_SECI_DEF);
        }
        o->t = pcs[0].h;
        o->J = J;
        o->ncell = ie - ic + 1;
        o->creep = 1;                                               /* M:1660 */
        o->has_bad = 1;
        flat = w->fb[cur];
        memcpy(flat, pcs, sizeof(pcs));
        nflat = 4;
        while (nflat > 0) {                                             /* M:1671 */ if (tp3g_s7_ck) tp3g_s7_ck();
            if (in->opportunity && !in->opportunity()) return cr_fail(o, "candidate opportunity expired");
            tp3g_sgres gr = { 0 };
            int nsp = 0, l[3] = { 0, 0, 0 }, ck = 0;
            double tot = 0.0, e[3] = { 0.0, 0.0, 0.0 };

            if (n > TP3G_CREEP_MAX)                                     /* M:1672-1673 */
                return cr_fail(o, "creep grid: more than 2000 steps");
            rest = w->fb[1 - cur];
            ck = tp3g_cut_first(flat, nflat, w->first, TP3G_CREEP_PC, &nf, rest, TP3G_CREEP_PC, &nr);       /* M:1674 */
            if (ck < 0)
                return cr_inv(site, TP3G_SECI_CUT);
            if (hsum(rest, nr) <= 1e-12)                                /* M:1675-1676 */
                nr = 0;
            np = tp3g_pad_rest(w->first, nf, w->step[n], TP3G_CREEP_PC, &tot);     /* M:1677 */
            if (np < 0)
                return cr_inv(site, TP3G_SECI_PAD);
            memset(&gr, 0, sizeof(gr));
            if (tp3g_step_gate_n(in->tab, in->S1, in->ns1, c[0], c[1], c[2], w->step[n], np, co_cap1, kd_cap1s, &gr, &nsp, l))
                return cr_inv(site, TP3G_SECI_GATE);                    /* M:1678 */
            if (gr.bad) {                                               /* M:1679-1681 */
                o->bad = gr.cap1 ? 1 : gr.bad;
                if (!gr.cap1) {
                    o->has_worst = 1;
                    o->worst[0] = gr.w.a_ratio;
                    o->worst[1] = gr.w.v_ratio;
                    o->worst[2] = gr.w.ji_ratio;
                    o->worst[3] = gr.w.vmin;
                    o->worst[4] = gr.w.vend;
                }
                gate_txt(&gr, txt, sizeof(txt));
                snprintf(why, sizeof(why), "creep step %ld refused by rule G's gate: %.199s", n, txt);
                *gate_ref = 1; return cr_fail(o, why);
            }
            tp3g_integ(c[0], c[1], c[2], w->step[n], np, e);           /* M:1682 */
            c[0] = e[0];
            c[1] = e[1];
            c[2] = e[2];
            w->nstep[n] = np;                                           /* M:1683-1686 */
            n++;
            w->st[n][0] = c[0];
            w->st[n][1] = c[1];
            w->st[n][2] = c[2];
            flat = rest;
            nflat = nr;
            cur = 1 - cur;
        }
        at.xd[0] = c[0] = end;                                      /* where this step ends, exactly at rest */
        at.xd[1] = at.xd[2] = c[1] = c[2] = 0.0;
        g = in->tab->s1end - end;
    } while (g > 0.0);
    if (n > 1)
        fprintf(TP3G_ERR, "TP3G_LAST_STEPS tp3g_section.c:%d row %ld steps %ld way %.17g mm J %.17g end %.17g mm\n", __LINE__, N, n, o->g, J, in->tab->s1end);
    {                                                               /* M:1693-1696 */
        double ex = w->st[n][0], ev = w->st[n][1], ea = w->st[n][2], s1 = in->tab->s1end;

        (void)s1;
        o->has_land = 1;                                            /* M:1697-1699 */
        o->x_land = ex;
        o->v_land = ev;
        o->a_land = ea;
        o->n_steps = n;
        o->time = (double)n * TP3G_T;
    }
    w->xd[0][0] = in->xd[0];                                        /* M:1701 xds = [xd_end] */
    w->xd[0][1] = in->xd[1];
    w->xd[0][2] = in->xd[2];
    for (i = 0; i < n; i++) {
        int e2, m = tp3g_kd_split(&kd->sk, in->S1, in->ns1, w->xd[i][0], w->xd[i][1], w->xd[i][2], w->step[i], w->nstep[i], w->tok,
                                  w->scr, TP3G_S7_TOK, &e2);
        double s[3] = { 0.0, 0.0, 0.0 };

        if (m < 0)
            return cr_inv(site, m == -1 ? TP3G_SECI_DEF : TP3G_SECI_SPLIT);
        if (m > TP3G_CAP1) {
            kd->pub_cap1++;
            snprintf(why, sizeof(why), "KD cap1 at publication: creep step of %d pieces", m);
            return cr_fail(o, why);
        }
        if (m > kd->n1_max)
            kd->n1_max = m;
        s[0] = w->xd[i][0];
        s[1] = w->xd[i][1];
        s[2] = w->xd[i][2];
        for (k = 0; k < m; k++) {                                   /* xds.append(pev_list(xds[-1], sp_)) */
            double x2 = 0.0, v2 = 0.0, a2 = 0.0;
            rsum += fabs(s[1]) + fabs(s[2] * w->tok[k].h) + fabs(w->tok[k].j * w->tok[k].h * w->tok[k].h * 0.5);   /* the creep chain's rounding scale */
            if (in->vt && !creep_piece_vcap(s, w->tok[k].j, w->tok[k].h, vcap, &vbad)) {      /* nothing emitted yet */
                fprintf(TP3G_ERR, "TP3_VCAP motion step %d piece %d of %d try %d J %a v %.17g cap %.17g\n", i, k, m, vsh, o->J, vbad, vcap);
                *vover = 1;
                return cr_fail(o, "creep peak exceeds reduced feed target");
            }
            tp3_piece_eval(s[0], s[1], s[2], w->tok[k].j, w->tok[k].h, &x2, &v2, &a2);
            s[0] = x2;
            s[1] = v2;
            s[2] = a2;
        }
        w->xd[i + 1][0] = s[0];
        w->xd[i + 1][1] = s[1];
        w->xd[i + 1][2] = s[2];
    }
    if (!creep_exact_rest(w->xd[n], in->tab->s1end))
        return cr_fail(o, "terminal LAND split words do not reach exact rest");
    w->st[n][0] = o->x_land = w->xd[n][0];
    o->v_land = w->xd[n][1];
    o->a_land = w->xd[n][2];
    for (i = 0; i <= n; i++) {                                      /* Option 1: 6-gate dry pass on real stored stops */
        const tp3g_pc *sp_pc = NULL;
        int sp_n = 0, e2 = 0, m = 0;
        if (i > 0 && !creep_exact_rest(w->xd[i], w->xd[i][0]))      /* every one of the last steps ends exactly at rest: its stored stop is empty */
            return cr_fail(o, "a last step does not end at rest: no stored stop for its row");
        if (sp_n > 0) {                                             /* Gate 1: admission */
            char wy[256] = "";
            int ok = tp3g_admit(in->env, w->xd[i][0], w->xd[i][1], w->xd[i][2], sp_pc, sp_n, wy, sizeof(wy), log);

            if (ok < 0)
                return cr_inv(site, TP3G_SECI_ADMIT);
            if (!ok) {
                snprintf(why, sizeof(why), "creep stored stop at step %d fails the admission gate: %.255s", i, wy);
                *gate_ref = 1;
                return cr_fail(o, why);
            }
        }
        m = tp3g_kd_split(&kd->sk, in->S1, in->ns1, w->xd[i][0], w->xd[i][1], w->xd[i][2], sp_pc, sp_n, w->tok,
                          w->scr, TP3G_S7_TOK, &e2);                /* Gate 2: split + TP3G_CAP2 */
        if (m < 0)
            return cr_inv(site, m == -1 ? TP3G_SECI_DEF : TP3G_SECI_SPLIT);
        if (m > TP3G_CAP2) {
            kd->pub_cap2++;
            snprintf(why, sizeof(why), "KD cap2 at publication: creep stop of %d pieces", m);
            return cr_fail(o, why);
        }
        {                                                           /* Gate 3: rest close dry */
            tp3g_rcl ro = { 0 };

            if (tp3g_rest_site(in->env, w->xd[i], w->tok, m, rsum, fabs(in->xd[1]), &ro) < 0) {
                tp3g_rest_diag(NULL, "creep_dry", N + i, -1, &ro, -1);
                return cr_fail(o, "rest close refused: a creep stop or the creep end is not at rest (TP3_REST_FIT line)");
            }
            (void)creep_close_rest(in->env, w->xd[i], w->tok, m, in->tab->s1end);      X4S_CLOSE(in->env, N + i, w->xd[i][0], w->xd[i][1], w->xd[i][2], w->tok, m, "creep-dry");
        }
        for (k = 0; k < m; k++)                                     /* Gate 4: piece floor >= 2^-200 s */
            if (!tp3_h_valid(w->tok[k].h)) {
                tp3g_hfloor_refused++;
                snprintf(why, sizeof(why), "creep dust: stored stop at step %d, piece %d of %d, h %a %.17g s", i, k, m,
                         w->tok[k].h, w->tok[k].h);
                return cr_fail(o, why);
            }
        {                                                           /* Gate 5: stored stop stays <= in->tab->s1end */
            double sp[3] = { w->xd[i][0], w->xd[i][1], w->xd[i][2] };

            if (m == 0 && !(sp[0] <= in->tab->s1end)) {
                snprintf(why, sizeof(why), "creep stop at step %d starts past s1end", i);
                *gate_ref = 1;
                return cr_fail(o, why);
            }
            for (k = 0; k < m; k++)
                if (creep_piece_below(sp, w->tok[k].j, w->tok[k].h, in->tab->s1end) == 0) {
                    snprintf(why, sizeof(why), "creep stored stop at step %d passes s1end at piece %d of %d", i, k, m);
                    *gate_ref = 1;
                    return cr_fail(o, why);
                }
        }
        if (in->vt) {                                               /* Gate 7: every stored-stop piece <= the reduced target */
            double sv[3] = { w->xd[i][0], w->xd[i][1], w->xd[i][2] };

            for (k = 0; k < m; k++) {
                if (!creep_piece_vcap(sv, w->tok[k].j, w->tok[k].h, vcap, &vbad)) {
                    fprintf(TP3G_ERR, "TP3_VCAP stop step %d piece %d of %d try %d J %a v %.17g cap %.17g\n", i, k, m, vsh, o->J, vbad, vcap);
                    *vover = 1;
                    return cr_fail(o, "creep peak exceeds reduced feed target");
                }
                tp3_piece_eval(sv[0], sv[1], sv[2], w->tok[k].j, w->tok[k].h, &sv[0], &sv[1], &sv[2]);
            }
        }
        {                                                           /* Gate 8: the checker's stored-stop density predicate on these final words */
            uint32_t p17mx, p17b;

            if (!tp3g_p17_dense_ok(TP3G_P17_S_CREEP_DRY, w->tok, m, &p17mx, &p17b)) {
                snprintf(why, sizeof(why), "P17 creep_dry: stored stop at step %d has %u piece ends in the worst window (first 1 ms or P) of %d pieces, bound min(489, %u), P_ns %llu", i, p17mx, m, p17b,
                         (unsigned long long)tp3g_p17_period_ns);
                return cr_fail(o, why);
            }
        }
        if (m > kd->n2_max)                                         /* Gate 6: KD drift and piece-count accounting */
            kd->n2_max = m;
        kd->xd_dx = tp3g_pymax(kd->xd_dx, fabs(w->xd[i][0] - w->st[i][0]));
        kd->xd_dv = tp3g_pymax(kd->xd_dv, fabs(w->xd[i][1] - w->st[i][1]));
        kd->xd_da = tp3g_pymax(kd->xd_da, fabs(w->xd[i][2] - w->st[i][2]));
        kd->xd_rows++;
    }
    o->has_xd = 1;                                                  /* M:1719 */
    o->xd_end[0] = w->xd[n][0];
    o->xd_end[1] = w->xd[n][1];
    o->xd_end[2] = w->xd[n][2];
    if (!in->last_ok)                                               /* M:1727, 1732: M asserts the last branch / ck row is row N */
        return cr_inv(site, TP3G_SECI_ASSERT);
    for (i = 0; i < n; i++) {                                       /* M:1721-1723 the stream rows; the splits again on scratch counters */
        tp3g_kdsk z = { 0 };                                              /* (the same inputs give the same tokens; KD's counters were raised above) */
        int e2 = 0, m = 0;

        memset(&z, 0, sizeof(z));
        m = tp3g_kd_split(&z, in->S1, in->ns1, w->xd[i][0], w->xd[i][1], w->xd[i][2], w->step[i], w->nstep[i], w->tok, w->scr, TP3G_S7_TOK,
                          &e2);
        if (m < 0)
            return cr_inv(site, m == -1 ? TP3G_SECI_DEF : TP3G_SECI_SPLIT);
        sk->stream(sk->ctx, N + i, w->tok, m);
        o->bytes_stream += tp3g_bytes_of(w->step[i], w->nstep[i]);
    }
    xend = w->st[n][0];                                             /* M:1734 */
    for (i = 0; i <= n; i++) {                                      /* M:1735-1739 the rows N .. N + n (KD_XD: the declared words) */
        tp3g_kdsk z = { 0 };
        const tp3g_pc *sp_pc = NULL;
        int sp_n = 0, e2 = 0, m = 0;

        memset(&z, 0, sizeof(z));
        m = tp3g_kd_split(&z, in->S1, in->ns1, w->xd[i][0], w->xd[i][1], w->xd[i][2], sp_pc, sp_n, w->tok, w->scr, TP3G_S7_TOK,
                          &e2);
        if (m < 0)
            return cr_inv(site, m == -1 ? TP3G_SECI_DEF : TP3G_SECI_SPLIT);
        {                                                           /* the same close as the dry pass (same inputs, same words) */
            tp3g_rcl ro = { 0 };
            const int rc = tp3g_rest_site(in->env, w->xd[i], w->tok, m, rsum, fabs(in->xd[1]), &ro);

            if (ro.hit)
                tp3g_rest_diag(rc < 0 ? NULL : &rnp, "creep_row", N + i, -1, &ro, rc);
            if (rc < 0)                                             /* not reachable after the dry pass */
                return cr_fail(o, "rest close refused at the creep row (TP3_REST_FIT line)");
        }
        (void)creep_close_rest(in->env, w->xd[i], w->tok, m, in->tab->s1end);          X4S_CLOSE(in->env, N + i, w->xd[i][0], w->xd[i][1], w->xd[i][2], w->tok, m, "creep");   /* as the dry pass */
        {                                                           /* the same predicate as Gate 8 (same inputs, same words); not reachable after the dry pass */
            uint32_t p17mx, p17b;

            if (!tp3g_p17_dense_ok(TP3G_P17_S_CREEP_ROW, w->tok, m, &p17mx, &p17b))
                return cr_fail(o, "P17 creep_row: stored stop density above the checker bound at the creep row (not reachable after the dry pass)");
        }
        sk->branch(sk->ctx, N + i, w->xd[i][0], w->xd[i][1], w->xd[i][2], w->tok, m);
        sk->ck(sk->ctx, N + i, w->xd[i][0], w->xd[i][1], w->xd[i][2], xend - w->xd[i][0], 0, "creep", 0, 0, 1, "-");
        o->bytes_branch += tp3g_bytes_of(sp_pc, sp_n);
    }
    return 0;
}

/* creep_body checks the exact split words against the reduced target in its dry passes, before any row reaches the sink.
 * A candidate above it is aimed again from scratch at J / 2, with the counters as before the first try; after CREEP_VCAP_TRIES
 * halvings the refusal stands. Without a target (in->vt == NULL) this is one plain run of the body. */
#define CREEP_VCAP_TRIES 8
static int creep_once(const tp3g_crin *in, tp3g_crws *w, const tp3g_sink *sk, tp3g_kd *kd, long *co_cap1, long *kd_cap1s,
                      tp3g_admitlog *log, tp3g_creep *o, int *site, int capped, int *gate_ref)
{
    tp3g_kd kd0;
    tp3g_admitlog log0;
    long co0 = 0, cs0 = 0;
    int rc = 0, vsh = 0, vover = 0;

    if (!in || !in->vt || !kd || !co_cap1 || !kd_cap1s || !log)
        return creep_body(in, w, sk, kd, co_cap1, kd_cap1s, log, o, site, capped, gate_ref, 0, &vover);
    kd0 = *kd;
    log0 = *log;
    co0 = *co_cap1;
    cs0 = *kd_cap1s;
    for (vsh = 0;; vsh++) {
        vover = 0;
        rc = creep_body(in, w, sk, kd, co_cap1, kd_cap1s, log, o, site, capped, gate_ref, vsh, &vover);
        if (!vover || vsh >= CREEP_VCAP_TRIES)
            return rc;
        *kd = kd0;
        *log = log0;
        *co_cap1 = co0;
        *kd_cap1s = cs0;
    }
}

/* ---- the driver: a sink that holds the loop's last branch / ck row (M rewrites row N when the creep lands) */
static void sw_stream(void *ctx, long c, const tp3g_tok *t, int n)
{
    tp3g_secws *w = ctx;

    w->real->stream(w->real->ctx, c, t, n);
}

static void flush_b(tp3g_secws *w)
{
    if (w->bh)
        w->real->branch(w->real->ctx, w->bc, w->bw[0], w->bw[1], w->bw[2], w->btok, w->bn);
    w->bh = 0;
}

static void flush_c(tp3g_secws *w)
{
    if (w->ch)
        w->real->ck(w->real->ctx, w->cc, w->cw[0], w->cw[1], w->cw[2], w->cdist, w->cnt, w->cpub, w->cruns, w->cticks, w->clatch, w->ckind);
    w->ch = 0;
}

static void sw_branch(void *ctx, long c, double x, double v, double a, const tp3g_tok *t, int n)
{
    tp3g_secws *w = ctx;

    flush_b(w);
    if (n < 0 || n > TP3G_S7_TOK || (n > 0 && !t)) {                /* DEFENSIVE (the loop writes at most TP3G_S7_TOK): passed on, not held */
        w->real->branch(w->real->ctx, c, x, v, a, t, n);
        return;
    }
    w->bh = 1;
    w->bc = c;
    w->bw[0] = x;
    w->bw[1] = v;
    w->bw[2] = a;
    if (n > 0)
        memcpy(w->btok, t, sizeof(tp3g_tok) * (size_t)n);
    w->bn = n; X4S_CLOSE(&w->env, c, x, v, a, w->btok, n, "stream");
}

/* S1.5a: the ceiling rows go straight to the real sink (they are no stream rows; the held row N does not concern them) */
static void sw_ceil(void *ctx, const tp3g_ceilrow *row)
{
    tp3g_secws *w = ctx;

    if (w->real && w->real->ceil)
        w->real->ceil(w->real->ctx, row);
}

static void sw_ck(void *ctx, long c, double x, double v, double a, double dist, long nt, const char *pub, long runs, long ticks, int latch,
                  const char *kind)
{
    tp3g_secws *w = ctx;

    flush_c(w);
    w->ch = 1;
    w->cc = c;
    w->cw[0] = x;
    w->cw[1] = v;
    w->cw[2] = a;
    w->cdist = dist;
    w->cnt = nt;
    snprintf(w->cpub, sizeof(w->cpub), "%.15s", pub ? pub : "");
    w->cruns = runs;
    w->cticks = ticks;
    w->clatch = latch;
    snprintf(w->ckind, sizeof(w->ckind), "%.15s", kind ? kind : "");
}

_Static_assert(TP3G_DECL_N_MAX <= TP3G_PERIOD_BUILT, "the declared N cap is above the periods this build runs");
_Static_assert(offsetof(tp3g_secres, cr) == sizeof(tp3g_s7res), "st heads secres, no padding before cr");
int tp3g_decl_n(int period)
{
    if (period < 0 || period > TP3G_DECL_N_MAX)
        return 0;
    return period == 0 ? 1 : period;
}


#include "tp3_ovr.h"
#include "tp3_k7rup.h"                                          /* the proved non-binding bound keeps the legacy cap (R_use = 1.0) */
/*  (R-A): the table of an OPEN job grows while it is generated. At a window head (after the released window is out) the producer may hand more rows; the
 * section's tables are rebuilt from the longer row list exactly as the run built them, the stop set and approach caches are cleared, the pending plan is
 * dropped. Every published step and its stored stop were proved on the shorter table and stay as they are (the checker judges them on its own). */
typedef struct {
    const tp3g_secin *in;
    tp3g_secws *w;
    tp3g_s7in *si;
    int (*winfn)(void *ctx, long c);
    void *winctx;
    double stop_x; struct tp3g_s7open open; double fmax, at_x;     /* x at the growth point */
} sec_grow_t;
/*  ring. FLOOR F_gen, at a growth point after the window is out: min(row of x, row of the oldest K7 sample, row of the rest observer) - 2, never above
 * head - 1, never backward. The resident window [ring_tail, head) is one dense run of the mirrored ring (index = row number - ring_tail), so every reader sees an
 * ordinary table. It moves at any window head; the stored row numbers (bans, pending plan, block record, end-margin rows) follow it, the caches are keyed on
 * (job, tail, head). Nothing is dropped by a move itself; a GROWTH still drops the pending plan, as the notes does (the end moved).
 * [0, h0) is already in the ring; only the appended rows [h0, m) are computed (V2: the target's maximum runs along; V6: checked before any reader). */
#ifndef TP3G_LOOKBACK
#define TP3G_LOOKBACK 2                                 /* negative controls: 1 = floor + 1 (N1), 0 = no look-back (N2) */
#endif
#define TP3G_SRC_ROW(id) (id)
static int sec_floor_step(const sec_grow_t *g, int *holder)        /* rows the floor may move up, >= 0 */
{
    const tp3g_secin *in = g->in;
    const tp3g_env *e = &g->w->env;
    const int cnt = e->n;
    double fx = g->at_x;
    int who = 0, d;

    if (in->ceil_off_row > 0)                                       /* stream7 then runs on its own frozen copy of the views: nothing moves */
        return 0;
    if (in->winfloor) {
        const double ox = in->winfloor(g->winctx, &who);

        if (ox < fx)
            fx = ox;
        else
            who = 0;
    }
    d = tp3g_ring_floor_step(e->s0, cnt, fx - 2.0 * chk_win_w(fx), TP3G_LOOKBACK);     /* a way and a count: rows thinner than the window */
    *holder = who;
    return d;
}
static void sec_views(tp3g_secws *w, int off, int cnt)
{
    w->env.s0 = w->es0 + off; w->env.s1 = w->es1 + off; w->env.V = w->eV + off; w->env.A = w->eA + off; w->env.J = w->eJ + off;
    w->tab.s0 = w->ts0 + off; w->tab.V = w->tV + off; w->tab.A = w->tA + off; w->tab.J = w->tJ + off;
    w->tab.cc_off = off;
    w->tab.n = cnt; w->tab.head_row = (uint64_t)cnt; w->env.n = cnt; w->env.head_row = (uint64_t)cnt;
}
/* 2 C3: the window starts d rows later and holds cnt rows: views, guard and every stored row number follow; nothing is dropped */
static void sec_release(sec_grow_t *g, int d, int cnt)
{
    tp3g_secws *w = g->w;

    if (d > 0) {
        g->open.n = g->open.n > d ? g->open.n - d : 0;
        g->open.moved += d;
        w->ring_tail += (uint64_t)d;
    }
    if (g->in->floor_out) *g->in->floor_out = (int)w->ring_tail;    /* F_gen to the producer */
    sec_views(w, (int)(w->ring_tail & TP3G_RR_MASK), cnt);
    w->tab.rtail = w->ring_tail;
    w->tab.released = w->ring_tail != 0u; if (g->in->bridge_row) g->si->row_target = w->target + (int)(w->ring_tail & TP3G_RR_MASK);     /* the targets of a lowered feed: the same window */
    tp3g_rw.s0t = w->tab.s0; tp3g_rw.s0e = w->env.s0; tp3g_rw.s1 = w->env.s1;
    tp3g_rw.tail = w->ring_tail; tp3g_rw.head = w->ring_tail + (uint64_t)cnt; tp3g_rw.who = w->ring_holder;
    g->si->S1 = w->env.s1;
    g->si->ns1 = cnt;
    if (g->si->ceil) {
        w->ceil.n = cnt;                                            /* the ceiling keys its envelope on the window */
        w->ceil.s1 = w->env.s1;
    }
}
/* Does a row that begins at s0 keep the ceiling of before a lowered feed? As far as the stored stop reaches the speed may still be on its way down; behind its end a motion that keeps the new one always exists, that stop is one.
 * With the feed 0 everywhere: there is no motion behind the stop */
static int old_ceiling(const tp3g_secin *in, double s0) { return in->ovr == 0.0 || s0 < in->old_to; }
/* After a lowered feed an appended row is like the start rows of such a run (tp3g_run_section): what the publication was allowed before is its ceiling where old_ceiling says so, the new feed is its target */
static void sec_row_bridge(const tp3g_secin *in, tp3g_secws *w, int k, int src, tp3g_row *fr)
{
    const double R = tp3_rp_bound(in->rowR, src), vl = tp3_rp_slider(in->rowR, src, in->vcap), vl0 = tp3_rp_slider(in->rowR, src, in->parent_vlim);
    double next = tp3_rp_cap(tp3_ovr_mul(in->rowF[src], in->ovr), R), upper = tp3_rp_cap(tp3_ovr_mul(in->rowF[src], in->parent_scale), R);
    if (vl > 0.0 && next > vl) next = vl;
    if (next > in->rows[src].V) next = in->rows[src].V;
    if (in->rows[src].V < upper) upper = in->rows[src].V;
    if (vl0 > 0.0 && vl0 < upper) upper = vl0;
    next = p33_vc(next, p33_res(TP3_V_MAX));
    w->target[(uint64_t)k & TP3G_RR_MASK] = w->target[((uint64_t)k & TP3G_RR_MASK) + TP3G_ROWRING_N] = next;
    if (old_ceiling(in, in->rows[src].s0)) fr->V = upper;
}
static int sec_grow_rebuild(sec_grow_t *g, int m, int d)
{
    const tp3g_secin *in = g->in;
    tp3g_secws *w = g->w;
    const int h0 = in->n;
    const uint64_t tail = w->ring_tail + (uint64_t)d;
    const int cnt = (int)((uint64_t)m - tail);
    double s1end = 0.0, end = 0.0;
    int k;
    ((tp3g_secin *)in)->n = m;                                      /* the run's own copy of the inputs (win_run in2): the HEAD row number */
    const double p33_d = p33_res(TP3_V_MAX); /* an OPEN job: once, from the limit; never from the rows known so far */
    sec_views(w, 0, 0);                                             /* base views for the writes */
    for (k = h0; k < m; k++) {
        const int src = in->src_ring ? (int)((unsigned)TP3G_SRC_ROW(k) & (TP3G_SEC_ROWS - 1u)) : TP3G_SRC_ROW(k);
        tp3g_row fr, mr;
        double fmax = 0.0;

        if (tp3g_feed_fold(in->rows + src, in->rowF + src, 1, in->ovr, in->vcap, &fr, &fmax, in->rowR ? in->rowR + src : NULL, in->bridge_row ? 0.0 : in->m)) {
            fprintf(TP3G_ERR, "tp3g_section.c:%d TP3_STOP fold refused appended row %d slot %d tail %llu head %d asked %d\n", __LINE__, k, src, (unsigned long long)tail, h0, m);
            return 1;
        }
        if (fmax > g->fmax)
            g->fmax = fmax;                                         /* V2: the running maximum over all rows appended so far */
        if (in->bridge_row) sec_row_bridge(in, w, k, src, &fr);
        tp3g_margined(&fr, 1, in->m, &mr);
        {
            const double vq = p33_vc(fr.V, p33_d);

            if (vq < mr.V)
                mr.V = vq;
        }
        tp3g_tab_put(&w->tab, &w->env, &fr, &mr, (uint64_t)k);
    }
    sec_release(g, d, cnt);
    s1end = w->env.s1[cnt - 1];
    end = s1end;
    w->tab.s1end = s1end;                                           /* the unaimed word: tp3g_stream7_reaim follows */
    w->env.end = end;
    if (!tp3g_gate_append_ok(&w->tab, &w->env, (int)((uint64_t)h0 - tail), cnt)) {   /* V6: before any reader sees them */
        fprintf(TP3G_ERR, "tp3g_section.c:%d sec_grow_rebuild REFUSED appended rows: column check; tail %llu head %d asked %d floor %llu\n", __LINE__,
                (unsigned long long)tail, h0, m, (unsigned long long)tail);
        return 1;
    }
    if (tp3g_rw.n) {
        fprintf(TP3G_ERR, "tp3g_section.c:%d sec_grow_rebuild REFUSED: %ld reads below the floor; tail %llu head %d asked %d\n", __LINE__, tp3g_rw.n, (unsigned long long)tail, h0, m);
        return 1;
    }
    /* 2 C2: the stop set and the approach keep their state over an append: no clear */
    g->si->feed = p33_vc(g->fmax, p33_d);
    tp3g_stream7_reaim(g->si);
    return in->wingrow(g->winctx, m);
}
/* 2: the one grow / close step, shared by the window head and by the generator's poll before it rests on an open end: 0 = no change, 1 = rebuild error, 2 = the table grew or the close changed the aim */
static int sec_grow_poll1(void *ctx, long c)
{
    sec_grow_t *g = ctx;
    int m, shut;
    m = g->in->grow(g->in->growctx, c, g->stop_x);
    shut = !g->open.closed && *g->in->growclosed; int d = 0, who = 0; if (m >= g->in->n) { d = sec_floor_step(g, &who); const uint64_t cap = g->w->ring_tail + (uint64_t)d + TP3G_SEC_ROWS; if ((uint64_t)m > cap) { m = (int)cap; shut = 0; } } if (m < g->in->n)   /* shut = this head learned of the close (one line); a full ring takes what fits, the writer keeps the rest */
        return 0;
    if (d > 0) g->w->ring_holder = who;
    if (shut) {                                                     /* 2 NEW V3: nothing is reset and nothing is scanned at the close */
        g->open.closed = 1; g->w->tab.open = 0;                  /* from here the end is the true end */
    }
    if (m == g->in->n) {                                            /* no new row: the released rows leave the window at this head */
        if (d > 0)
            sec_release(g, d, (int)((uint64_t)m - g->w->ring_tail) - d);
        if (tp3g_rw.n) { fprintf(TP3G_ERR, "tp3g_section.c:%d TP3_STOP reads below the floor %ld tail %llu head %d asked %d floor %llu holder %d\n", __LINE__, (long)tp3g_rw.n, (unsigned long long)g->w->ring_tail, g->in->n, m, (unsigned long long)g->w->ring_tail, g->w->ring_holder); return 1; }
        if (!shut)
            return 0;
        const double was = g->w->tab.s1end;

        g->w->tab.s1end = g->w->env.end;
        tp3g_stream7_reaim(g->si);
        if (g->w->tab.s1end == was)                                 /* the same word: nothing derived from it changes */
            return 0;
        d = 0;
    }
    return sec_grow_rebuild(g, m, d) ? 1 : 2;
}
static int sec_grow_poll(void *ctx, long c)
{
    return sec_grow_poll1(ctx, c);
}
static int sec_grow_rest_poll(void *ctx, long c)   /* the generator stands at the known end: the producer may wait for rows now */
{
    const sec_grow_t *g = ctx;
    if (g->in->at_rest) *g->in->at_rest = g->in->n;      /* the rows the generator has taken */
    const int rc = sec_grow_poll(ctx, c);
    if (g->in->at_rest) *g->in->at_rest = 0;
    if (g->in->stand && *g->in->stand) {        /* no rows, and none to wait for before the block is full */
        *g->in->stand = 0;
        return rc ? rc : 3;
    }
    return rc;
}
static int sec_grow_win(void *ctx, long c)
{
    sec_grow_t *g = ctx;
    const int rc = g->winfn(g->winctx, c);
    return rc ? rc : sec_grow_poll(ctx, c);
}
int tp3g_run_section(const tp3g_secin *in, tp3g_secws *w, const tp3g_sink *sk, tp3g_secres *r)
{
    tp3g_s7in si = { 0 };
    tp3g_crin ci = { 0 };
    int rc = 0, site = TP3G_SECI_NONE;
    const tp3g_row *rows;
    double feed;

    if (!r)
        return TP3G_GATE_INVALID;
    memset((char *)r + offsetof(tp3g_secres, cr), 0, sizeof(*r) - offsetof(tp3g_secres, cr));   /* r->st: tp3g_stream7 zeroes it first; each return before it does it here */
    r->landing_miss = -1;
    if (!in || !w || !sk || !sk->stream || !sk->branch || !sk->ck || !in->rows || in->n < 1 || in->n > TP3G_SEC_ROWS) {
        r->inv = TP3G_SECI_ENTRY; memset(&r->st, 0, sizeof(r->st));
        return TP3G_GATE_INVALID;
    }
    rows = in->rows;
    feed = in->feed;
    const double p33_d = p33_res(in->grow ? TP3_V_MAX : p33_vmax(in));                     /* the section's reserve, 40 u x its largest authority (see p33_vc) */
    if (in->rowF) {                                                 /* the ceilings (env, margined table, stop set) AND the scalar target come from the regions' own feed */
        double fmax = 0.0;

        int zero = in->ovr == 0.0 && in->moving_suffix && in->bridge_row;
        if (tp3g_feed_fold(in->rows, in->rowF, in->n, zero ? in->parent_scale : in->ovr, in->vcap,
                           w->frows, &fmax, in->rowR, in->bridge_row ? 0.0 : in->m)) {     /* a bridge section keeps the strict RD(C / R) caps (m = 0) */
            r->inv = TP3G_SECI_FEED;                                /* refused before the first row can reach the sink; declared_n stays 0 */
            memset(&r->st, 0, sizeof(r->st)); return TP3G_GATE_INVALID;
        }
        rows = w->frows;
        feed = fmax;
        if (in->bridge_row) {
            if (in->moving_suffix != 1 || in->bridge_row < 1 || in->bridge_row > in->n ||
                !fin(in->parent_scale) || in->parent_scale < in->ovr ||
                !fin(in->parent_vlim) || in->parent_vlim < 0.0) { memset(&r->st, 0, sizeof(r->st)); return TP3G_GATE_INVALID; }
            int k = in->bridge_row - 1;
            double target = tp3_rp_cap(tp3_ovr_mul(in->rowF[k], in->ovr), tp3_rp_bound(in->rowR, k)), vl = tp3_rp_slider(in->rowR, k, in->vcap);
            double prior = tp3_rp_cap(tp3_ovr_mul(in->rowF[k], in->parent_scale), tp3_rp_bound(in->rowR, k)), vl0 = tp3_rp_slider(in->rowR, k, in->parent_vlim);
            if (vl > 0.0 && target > vl) target = vl;
            if (!in->ax && prior > in->rows[k].V) prior = in->rows[k].V;      /* axis by axis V and J of the row are not the limits */
            if (vl0 > 0.0 && prior > vl0) prior = vl0;
            double J = in->rows[k].J * (1.0 - 1e-7), a = in->a0, v = in->v0;
            double peak = a > 0.0 && !in->ax ? v + (a / J) * (a * 0.5) : v;
            if (!(in->x0 >= rows[RR_IDX(k, TP3G_DENSE_MASK)].s0 && in->x0 < rows[RR_IDX(k, TP3G_DENSE_MASK)].s1 &&
                  peak <= prior)) { memset(&r->st, 0, sizeof(r->st)); return TP3G_GATE_INVALID; }
            for (int i = 0; i < in->n; i++) {
                double next = tp3_rp_cap(tp3_ovr_mul(in->rowF[i], in->ovr), tp3_rp_bound(in->rowR, i));
                vl = tp3_rp_slider(in->rowR, i, in->vcap);
                if (vl > 0.0 && next > vl) next = vl;
                if (next > in->rows[i].V) next = in->rows[i].V;
                w->target[RR_IDX(i, TP3G_RR_MASK)] = p33_vc(next, p33_d);                        /* the bridge's CURRENT authority is the construction target a few ulp below; the prior authority (table V below) is unchanged */
                if (i < k || !old_ceiling(in, in->rows[i].s0)) continue;
                /* The checked walk can only use room above this target
                 * until first contact. The physics table never exceeds the
                 * authoritative parent, either vLimit, or this row's V. */
                double upper = tp3_rp_cap(tp3_ovr_mul(in->rowF[i], in->parent_scale), tp3_rp_bound(in->rowR, i));
                if (in->rows[i].V < upper) upper = in->rows[i].V;
                vl0 = tp3_rp_slider(in->rowR, i, in->parent_vlim);
                if (vl0 > 0.0 && vl0 < upper) upper = vl0;
                w->frows[RR_IDX(i, TP3G_RR_MASK)].V = upper;
            }
            feed = target;
        }
    }
    const int period = in->ax ? 1 : in->period, composed = in->ax ? 0 : in->composed;               /* a job judged axis by axis has a stop of its own behind every step */
    r->declared_n = (composed >= 0 && composed <= 1) ? tp3g_decl_n(period) : 0;     /* port item 6: before the first row can reach the sink */
    r->declared_composed = r->declared_n ? composed : 0;
    /* M:1749-1764: KD_S1 = the original s1 column (env's s1); tab_o feeds cliff_cross only (not ported); the margined table, the stop set
     * on (tab, rows), the approach on tab */
    tp3g_env_make(&w->env, rows, in->n, w->es0, w->es1, w->eV, w->eA, w->eJ); w->env.slot_mask = TP3G_RR_MASK;
    tp3g_margined(rows, in->n, in->m, w->mrows);
    {   /* the construction table V is at most p33_vc(V); the margin of m (1e-7, far above 40 u) already decides every row in production, a smaller m is brought to the derived reserve */
        int kq;

        for (kq = 0; kq < in->n; kq++) {
            const double vq = p33_vc(rows[RR_IDX(kq, TP3G_DENSE_MASK)].V, p33_d);

            if (vq < w->mrows[RR_IDX(kq, TP3G_RR_MASK)].V)
                w->mrows[RR_IDX(kq, TP3G_RR_MASK)].V = vq;
        }
    }
    /* w->tcc is not cleared (6.3 MB): tp3g_tab_make sets done = 0 on rows 0 .. n - 1, the only rows tp3g_tab_cell is asked for */
    tp3g_tab_make(&w->tab, w->mrows, in->n, w->ts0, w->tV, w->tA, w->tJ, w->tcc); w->tab.slot_mask = TP3G_RR_MASK; w->tab.open = in->grow && !in->growfull; w->ring_tail = 0u; w->ring_holder = 0; memset(&tp3g_rw, 0, sizeof(tp3g_rw)); if (in->grow) { static __thread unsigned long long sec_job; w->tab.job = ++sec_job; }
    if (in->grow) {                                                 /* the mirror slots of the start rows */
        double *const col[9] = { w->es0, w->es1, w->eV, w->eA, w->eJ, w->ts0, w->tV, w->tA, w->tJ };
        for (int c = 0; c < 9; c++)
            memcpy(col[c] + TP3G_ROWRING_N, col[c], sizeof(double) * (size_t)in->n);
        if (in->bridge_row) memcpy(w->target + TP3G_ROWRING_N, w->target, sizeof(double) * (size_t)in->n);
    }
    memset(&w->ss, 0, sizeof(w->ss));
    w->ss.tab = &w->tab;
    w->ss.env = &w->env;
    w->ss.tm_hmax = in->hmax;
    w->ss.tm_budget = in->budget;
    w->curve.valid = 0;             /* the generator updates the curve from this section's tables at its start */
    memset(&si, 0, sizeof(si));
    si.tab = &w->tab;
    si.env = &w->env;
    si.S1 = w->es1;
    si.ns1 = in->n;
    si.ss = &w->ss;
    si.curve = &w->curve;
    si.x0 = si.v0 = si.a0 = 0.0;                                    /* M:1765 run_stream7(tab, 0.0, 0.0, 0.0, lambda c: FEED, .., "s0", 1, ..) */
    if (in->rowF && in->bridge_row) {
        si.row_target = w->target;
        si.normal_zero = in->ovr == 0.0;
    }
    si.opportunity = in->opportunity;
    si.x0 = in->x0;
    if (in->moving_suffix) {
        if (in->moving_suffix != 1 ||
            !(fin(in->x0) && fin(in->v0) && fin(in->a0) && in->v0 >= 0.0 &&
              in->x0 >= rows[RR_IDX(0, TP3G_DENSE_MASK)].s0 && in->x0 < rows[RR_IDX(in->n - 1, TP3G_DENSE_MASK)].s1)) {
            r->inv = TP3G_SECI_ENTRY;
            memset(&r->st, 0, sizeof(r->st)); return TP3G_GATE_INVALID;
        }
        si.v0 = in->v0;
        si.a0 = in->a0;                                             /* stream7's own start-state stop and physical gates still run */
    }
    si.feed = p33_vc(feed, p33_d);                                         /* the scalar construction target, a few ulp below the latched feed x scale / vLimit */
    si.ax = in->ax;
    si.period = period;                                         /* port step 1: the stop period; 0 / 1 = today's generator */
    si.composed = composed;                                     /* port item 4 */
    si.winfn = in->winfn;                                           /* port item 5c-1 */
    si.winctx = in->winctx;
    si.winrows = in->winrows;
    sec_grow_t sg = { in, w, &si, in->winfn, in->winctx, 0.0, { 0.0, 0, 0, NULL, NULL, 0, 0, 0, 0, 0.0, 0, 0, 0.0, 0.0 }, feed, in->x0 };
    if (in->grow) {                                                 /* an open job: a feed-table run, from rest or (a feed change) from a state in motion */
        if (!in->rowF || !in->wingrow || !in->winfn || !in->growclosed) { r->inv = TP3G_SECI_ENTRY; memset(&r->st, 0, sizeof(r->st)); return TP3G_GATE_INVALID; }
        si.winfn = sec_grow_win;
        si.winctx = &sg;
        si.stop_x = &sg.stop_x; si.at_x = &sg.at_x; sg.open.closed = in->growfull; sg.open.nod = !in->growfull; sg.open.poll = sec_grow_rest_poll; sg.open.ctx = &sg; si.open = &sg.open;
    }
    si.ceil_off_row = in->ceil_off_row;
    si.use_latch = in->use_latch;
    if (si.normal_zero) si.use_latch = 0;
    si.maxsteps = in->maxsteps;
    w->real = sk;
    w->hold.ctx = w;
    w->hold.stream = sw_stream;
    w->hold.branch = sw_branch;
    w->hold.ck = sw_ck;
    w->hold.ceil = sw_ceil;
    si.ceil = in->smooth && !in->ax ? &w->ceil : NULL;                         /* M:1080 SMOOTH_ON */
    w->bh = w->ch = 0;
    rc = tp3g_stream7(&si, &w->s7, &w->hold, &r->st);
    if (tp3g_rw.n) {                                                /* 2 C4: a read below the floor after the last growth point */
        fprintf(TP3G_ERR, "tp3g_section.c:%d REFUSED section: %ld reads below the floor; tail %llu head %llu\n", __LINE__, tp3g_rw.n, tp3g_rw.tail, tp3g_rw.head);
        r->inv = TP3G_SECI_ENTRY; memset(&tp3g_rw, 0, sizeof(tp3g_rw)); return TP3G_GATE_INVALID;
    }
    if (rc) {
        r->inv = TP3G_SECI_STREAM;
        r->inv_stream = r->st.inv;
        return rc;
    }
    if (r->st.stopped) {                                            /* port item 5c-1: no landing, no flush: the caller's driver owns the held stop */
        r->stopped = 1;
        r->stopped_c = r->st.stopped_c;
        r->T_stream = (double)r->st.steps * TP3G_T;
        r->nsnap = r->st.snaps;
        r->N_total_steps = r->st.steps;
        r->code = TP3G_SEC_STOPPED;
        return 0;
    }
    r->dead = r->st.dead != 0;
    r->cr.ok = 1;
    if (r->dead) {                                                  /* M:1793-1800: landing (g None, creep False, ok True, time 0), code 3 */
        flush_b(w);
        flush_c(w);
        r->T_stream = (double)r->st.steps * TP3G_T;
        r->nsnap = r->st.snaps;
        r->code = 3;
        return 0;
    }
    if (si.normal_zero) {
        /* Only the actual published-word chain may close in the interior.
         * Do not creep to the program end or round the last derivative. */
        flush_b(w);
        flush_c(w);
        r->N_total_steps = r->st.steps;
        r->T_stream = (double)r->st.steps * TP3G_T;
        r->code = !(r->st.rest && r->st.steps > 0 && r->st.xd_end[0] > in->x0 &&
                    r->st.xd_end[0] < in->rows[in->src_ring ? (int)((unsigned)(in->n - 1) & (TP3G_SEC_ROWS - 1u)) : in->n - 1].s1 &&
                    r->st.xd_end[1] == 0.0 && r->st.xd_end[2] == 0.0);
        return 0;
    }
    memset(&ci, 0, sizeof(ci));                                     /* M:1801 creep_land_grid(tab, outdir, st, stopper) */
    ci.opportunity = in->opportunity; ci.vt = si.row_target;   /* UNK (a) */
    ci.tab = &w->tab;
    ci.env = &w->env;
    ci.S1 = w->env.s1;
    ci.ns1 = w->env.n;                                              /* the resident rows */
    ci.x = r->st.x_end;
    ci.v = r->st.v_end;
    ci.a = r->st.a_end;
    ci.xd[0] = r->st.xd_end[0];
    ci.xd[1] = r->st.xd_end[1];
    ci.xd[2] = r->st.xd_end[2];
    ci.N = r->st.steps;
    ci.last_ok = w->bh && w->ch && w->bc == r->st.steps && w->cc == r->st.steps;
    rc = creep_land_grid(&ci, &w->cr, sk, &r->st.kd, &r->st.co_cap1, &r->st.kd_cap1s, &r->st.alog, &r->cr, &site);
    if (tp3g_rw.n) {
        fprintf(TP3G_ERR, "tp3g_section.c:%d REFUSED landing: %ld reads below the floor; tail %llu head %llu\n", __LINE__, tp3g_rw.n, tp3g_rw.tail, tp3g_rw.head);
        r->inv = TP3G_SECI_ENTRY; memset(&tp3g_rw, 0, sizeof(tp3g_rw)); return TP3G_GATE_INVALID;
    }
    if (rc) {
        r->inv = site;
        return rc;
    }
    if (r->cr.creep && r->cr.ok)                                    /* row N rewritten: the creep wrote rows N .. N + n */
        w->bh = w->ch = 0;
    else {
        flush_b(w);
        flush_c(w);
    }
    r->nsnap = r->st.snaps + ((r->cr.has_snap && r->cr.ok) ? 1 : 0);        /* M:1802-1803 */
    r->landing_miss = r->cr.ok ? 0 : 1;                             /* M:1811 */
    r->T_stream = (double)r->st.steps * TP3G_T + r->cr.time;        /* M:1813 */
    r->N_total_steps = r->st.steps + ((r->cr.creep && r->cr.ok) ? r->cr.n_steps : 0);     /* M:1814 */
    r->bytes_stream_total = r->st.bytes_stream + r->cr.bytes_stream;        /* M:1837-1838 */
    r->bytes_branch_total = r->st.bytes_branch_all + r->cr.bytes_branch;
    r->code = (r->cr.ok && !r->dead) ? 0 : 3;                       /* M:1872 */
    return 0;
}

int tp3g_feed_fold(const tp3g_row *rows, const double *F, int n, double ovr, double vl, tp3g_row *out, double *vmax, const tp3_rp_row *R, double m)
{
    double top = 0.0;
    int k;

    if (!rows || !F || !out || !vmax || n < 1 || n > TP3G_SEC_ROWS || !fin(ovr) || !(ovr > 0.0) || !fin(vl) || vl < 0.0)
        return TP3G_GATE_INVALID;
    for (k = 0; k < n; k++) {
        const double slider = tp3_rp_slider(R, k, vl);
        double cap;

        if (!fin(F[k]) || !(F[k] > 0.0) || F[k] > TP3_V_MAX || (R && !(fin(R[k].R) && R[k].R >= 1.0)))        /* the product's own range (tp3planner.c: feed <= TP3_V_MAX); a bound below 1 or not finite is refused */
            return TP3G_GATE_INVALID;
        cap = tp3_k7rup_cap(tp3_ovr_mul(F[k], ovr), tp3_rp_bound(R, k), m);      /* fold first, then RD(C / R); C itself where the legacy cap is proved (m = 0: never) */
        if (slider > 0.0 && slider < cap)
            cap = slider;
        out[RR_IDX(k, TP3G_DENSE_MASK)] = rows[RR_IDX(k, TP3G_DENSE_MASK)];
        if (cap < out[RR_IDX(k, TP3G_DENSE_MASK)].V)                                         /* only ever down: a V already below the feed stays bit for bit */
            out[RR_IDX(k, TP3G_DENSE_MASK)].V = cap;
        if (cap > top)
            top = cap;
    }
    *vmax = top;
    return 0;
}

/* ---- Fix A (chipsP001Q0 job 4: a slow dip of V and A inside the creep gap). Appended at the end so no line above moves. */

/* The creep +J, -J, -J, +J of length d has t^3 = d / (2 J), peak |a| = J t and peak v = J t^2. Over d <= g these stay within the
 * smallest A and V of the gap's cells when J <= sqrt(2 A^3 / g) and J <= 4 V^3 / g^2. A hair below both (1e-6 relative). */
static double d8889_creep_j(const tp3g_tab *t, int ic, int ie, double g, double J)
{
    double A = t->A[RR_IDX(ic, t->slot_mask)], V = t->V[RR_IDX(ic, t->slot_mask)], ja = 0.0, jv = 0.0;
    int k;

    for (k = ic + 1; k <= ie; k++) {
        A = tp3g_pymin(A, t->A[RR_IDX(k, t->slot_mask)]);
        V = tp3g_pymin(V, t->V[RR_IDX(k, t->slot_mask)]);
    }
    ja = sqrt(2.0 * A * A * A / g);
    jv = 4.0 * V * V * V / (g * g);
    return tp3g_pymin(J, tp3g_pymin(ja, jv) * (1.0 - 1e-6));
}

/* The creep as before (J of the cells only). ONLY when rule G's step gate or the admission gate refuses it, and before anything was
 * written to the sink, it is built once more with J also bounded by the cells' A and V; the same gates judge it. If the second
 * creep does not pass either, the first refusal (verdict, text, counters) is what the caller gets. */
static int creep_land_grid(const tp3g_crin *in, tp3g_crws *w, const tp3g_sink *sk, tp3g_kd *kd, long *co_cap1, long *kd_cap1s,
                           tp3g_admitlog *log, tp3g_creep *o, int *site)
{
    int gate_ref = 0;
    tp3g_kd kd0, kd1;
    tp3g_admitlog log0, log1;
    tp3g_creep first;
    long co0 = 0, co1 = 0, cs0 = 0, cs1 = 0;
    int rc = 0, site1 = 0, gate2 = 0;

    if (!kd || !co_cap1 || !kd_cap1s || !log)                       /* creep_once refuses these arguments itself */
        return creep_once(in, w, sk, kd, co_cap1, kd_cap1s, log, o, site, 0, &gate_ref);
    kd0 = *kd;
    log0 = *log;
    co0 = *co_cap1;
    cs0 = *kd_cap1s;
    rc = creep_once(in, w, sk, kd, co_cap1, kd_cap1s, log, o, site, 0, &gate_ref);
    if (rc || !gate_ref)
        return rc;
    first = *o;
    site1 = *site;
    kd1 = *kd;
    log1 = *log;
    co1 = *co_cap1;
    cs1 = *kd_cap1s;
    *kd = kd0;
    *log = log0;
    *co_cap1 = co0;
    *kd_cap1s = cs0;
    rc = creep_once(in, w, sk, kd, co_cap1, kd_cap1s, log, o, site, 1, &gate2);
    fprintf(TP3G_ERR, "TP3_CREEP_RETRY gap %a J %a ok %d first: %s\n", first.g, o->J, !rc && o->ok, first.why);
    if (!rc && o->ok)
        return 0;
    *o = first;
    *site = site1;
    *kd = kd1;
    *log = log1;
    *co_cap1 = co1;
    *kd_cap1s = cs1;
    return 0;
}

