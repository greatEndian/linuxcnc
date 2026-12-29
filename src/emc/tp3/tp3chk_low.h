/*  checker-only candidate for exact received low-jerk words.
 * The normal  branch does not use this arithmetic or its thresholds. */
#ifndef TP3CHK_LOW_H
#define TP3CHK_LOW_H

#include <math.h>
#include <stdlib.h>
#include "tp3_port.h"
#include "tp3chk_low_dyad.h"

enum { OD62_NORMAL = -1, OD62_CLASSIFY_PARTS = 128000u + 512u };
typedef struct {
    od62_dyad x6, v2, a;                     /* 6x, 2v, a, exact dyadics */
} od62_state;

typedef struct {
    od62_dyad t, tmax, ce6, g0, a0, d0, ea, vr2, neg_vr2, seed2g0;
    od62_dyad one_minus_floor_slack, f;
} od62_rule;

typedef struct {
    chk_p2_bounds *nodes;
    const chk_cell_t *cells;
    unsigned capacity;
    int nc, from, to;                   /* the tree covers the cells from .. to */
} od62_cells;

static inline int od62_scale(od62_dyad *out, const od62_dyad *x, double factor)
{
    const od62_dyad df = od62_word(factor);
    return od62_product(out, x, &df);
}

static inline int od62_init(od62_rule *k, od62_state *s, double x, double v, double a)
{
    const od62_dyad xx = od62_word(x), vv = od62_word(v), ce = od62_word(CHK_P2_CE);
    od62_dyad first, square, second;
    k->t = od62_word(CHK_P2_T);
    k->tmax = od62_word(CHK_P2_TMAX);
    k->ea = od62_word(CHK_P2_EA);
    k->f = od62_word(1.0 - CHK_P2_MARGIN);
    k->one_minus_floor_slack = od62_word(1.0 - 1e-12);
    k->vr2 = od62_word(2.0 * CHK_P2_VR);
    k->neg_vr2 = od62_word(-2.0 * CHK_P2_VR);
    s->a = od62_word(a);
    return od62_scale(&s->x6, &xx, 6.0) && od62_scale(&s->v2, &vv, 2.0)
        && od62_scale(&k->ce6, &ce, 6.0)
        && od62_scale(&k->g0, &k->f, TP3_J_MIN) && od62_scale(&k->a0, &k->f, TP3_A_MIN)
        && od62_product(&first, &k->g0, &k->t) && od62_scale(&second, &k->ea, 2.0)
        && od62_sum(&k->d0, &first, &second, 0)
        && od62_product(&square, &k->d0, &k->d0)
        && od62_product(&second, &first, &k->d0) && od62_scale(&second, &second, 2.0)
        && od62_sum(&k->seed2g0, &square, &second, 0);
}

static inline int od62_move(od62_state *x, const od62_dyad *j, const od62_dyad *h)
{
    od62_dyad ah, jh, jhh, dv, da, dx, t;
    return od62_product(&ah, &x->a, h) && od62_product(&jh, j, h) && od62_product(&jhh, &jh, h)
        && od62_scale(&dv, &ah, 2.0) && od62_sum(&dv, &dv, &jhh, 0)
        && od62_sum(&da, &x->a, &jh, 0)
        && od62_sum(&dx, &x->v2, &ah, 0) && od62_scale(&dx, &dx, 3.0)
        && od62_sum(&t, &dx, &jhh, 0) && od62_product(&dx, &t, h)
        && od62_sum(&x->x6, &x->x6, &dx, 0) && od62_sum(&x->v2, &x->v2, &dv, 0)
        && (od62_copy(&x->a, &da), 1);
}

static inline chk_p2_bounds od62_bounds_join(chk_p2_bounds a, chk_p2_bounds b)
{
    const chk_p2_bounds r = { a.jmin < b.jmin ? a.jmin : b.jmin,
                              a.jmax > b.jmax ? a.jmax : b.jmax,
                              a.amin < b.amin ? a.amin : b.amin };
    return r;
}

static inline chk_p2_bounds od62_cell(const chk_cell_t *c)
{
    const chk_p2_bounds b = { c->J, c->J, c->A };
    return b;
}

static inline int od62_tree(od62_cells *tree, int from, int to)     /* over the cells from .. to only: those the stop runs over */
{
    tree->from = from > 0 ? from : 0;
    tree->to = to < tree->nc - 1 ? to : tree->nc - 1;
    tree->nodes = NULL;
    tree->capacity = 1;
    const chk_cell_t *cells = tree->cells + tree->from;
    const int nc = tree->to - tree->from + 1;
    if (nc <= 1) return 1;                              /* first and last are cells of the table: never empty */
    while (tree->capacity < (unsigned)nc) tree->capacity *= 2;
    tree->nodes = malloc(2u * tree->capacity * sizeof(tree->nodes[0]));
    if (!tree->nodes) return 0;
    for (unsigned i = 0; i < tree->capacity; ++i) {
        tree->nodes[tree->capacity + i] = i < (unsigned)nc
            ? od62_cell(&cells[i]) : (chk_p2_bounds){ DBL_MAX, 0.0, DBL_MAX };
    }
    for (unsigned i = tree->capacity - 1; i; --i) {
        tree->nodes[i] = od62_bounds_join(tree->nodes[2u*i], tree->nodes[2u*i+1]);
    }
    return 1;
}

static inline chk_p2_bounds od62_range(const od62_cells *tree, int first, int last)
{
    chk_p2_bounds b = { DBL_MAX, 0.0, DBL_MAX };
    if (first == last) return od62_cell(&tree->cells[first]);
    if (first < tree->from || last > tree->to) {        /* a cell outside the tree: the cells themselves */
        for (int i = first; i <= last; ++i) b = od62_bounds_join(b, od62_cell(&tree->cells[i]));
        return b;
    }
    unsigned l = tree->capacity + (unsigned)(first - tree->from), r = tree->capacity + (unsigned)(last - tree->from) + 1u;
    while (l < r) {
        if (l & 1u) b = od62_bounds_join(b, tree->nodes[l++]);
        if (r & 1u) b = od62_bounds_join(b, tree->nodes[--r]);
        l /= 2;
        r /= 2;
    }
    return b;
}

/* B2 cell lookup at the exact x. For the consuming index the existing cell
 * epsilon is subtracted from the upper bound before the comparison. */
static inline int od62_cell_index(const od62_rule *k, const od62_cells *tree,
                                  const od62_dyad *x6, int consumption, int *out)
{
    int lo = 0, hi = consumption ? tree->nc - 1 : tree->nc;
    while (lo < hi) {
        const int mid = lo + (hi - lo) / 2;
        od62_dyad pos = od62_word(consumption ? tree->cells[mid].s1 : tree->cells[mid].s0);
        if (!od62_scale(&pos, &pos, 6.0)
                || (consumption && !od62_sum(&pos, &pos, &k->ce6, 1))) return 0;
        if (od62_compare(x6, &pos) < 0) hi = mid;
        else lo = mid + 1;
    }
    *out = consumption ? lo : lo > 0 ? lo - 1 : 0;
    return 1;
}

static inline int od62_tick_bounds(const od62_rule *k, const od62_cells *tree,
                                   int first, int last, const od62_state *s, chk_p2_bounds *out)
{
    if (tree->nc == 1) {
        *out = od62_cell(tree->cells);
        return 1;
    }
    int ci, at, left, right;
    od62_dyad lo, hi;
    od62_state predicted;
    if (!od62_cell_index(k, tree, &s->x6, 0, &ci) || !od62_cell_index(k, tree, &s->x6, 1, &at)) return 0;
    predicted = *s;
    const od62_dyad jerk = od62_word(tree->cells[ci].J);
    if (!od62_move(&predicted, &jerk, &k->t)
            || !od62_sum(&lo, &s->x6, &k->ce6, 1)
            || !od62_sum(&hi, od62_compare(&predicted.x6, &s->x6) < 0 ? &s->x6 : &predicted.x6, &k->ce6, 0)
            || !od62_cell_index(k, tree, &lo, 0, &left) || !od62_cell_index(k, tree, &hi, 0, &right)) return 0;
    if (at > last) last = at;
    *out = od62_range(tree, first < last ? first : last, last);
    const double jw = od62_range(tree, left, right).jmin;          /* preserve B2 lookahead: only its minimum */
    if (jw < out->jmin) out->jmin = jw;
    if (jw > out->jmax) out->jmax = jw;
    return 1;
}

typedef struct {
    const uint64_t *words;
    uint32_t n, word, parts;
    unsigned tick;
    od62_dyad remaining, time, boundary;
    od62_state state;
    int low_invalid;
} od62_cursor;

typedef struct {
    unsigned pieces;
    int full, zero_jerk, nonnegative;
} od62_tick;

/* Check the lower speed bound across the word, including an interior minimum. */
static inline int od62_speed_ok(const od62_dyad *lower2, const od62_state *s,
                                const od62_state *end, const od62_dyad *j, int *ok)
{
    *ok = 0;
    if (od62_compare(&s->v2, lower2) < 0 || od62_compare(&end->v2, lower2) < 0) return 1;
    if (j->sign > 0 && s->a.sign < 0 && end->a.sign > 0) {
        od62_dyad gap, sq;
        if (!od62_sum(&gap, &s->v2, lower2, 1) || !od62_product(&gap, &gap, j)
                || !od62_product(&sq, &s->a, &s->a)) return 0;
        if (od62_compare(&gap, &sq) < 0) return 1;
    }
    *ok = 1;
    return 1;
}

static inline void od62_cursor_init(od62_cursor *it, const uint64_t *w, uint32_t n,
                                    const od62_state *initial, const od62_rule *k)
{
    it->words = w;
    it->n = n;
    it->word = 0;
    it->parts = 0;
    it->tick = 0;
    it->low_invalid = 0;
    it->time = od62_word(0.0);
    od62_copy(&it->boundary, &k->t);
    it->state = *initial;
    it->remaining = od62_word(n ? chk_bitsd(w[1]) : 0.0);
}

static inline int od62_next_tick(od62_cursor *it, const od62_rule *k, od62_tick *sample)
{
    const od62_dyad zero = od62_word(0.0);
    *sample = (od62_tick){ .zero_jerk = 1, .nonnegative = 1 };
    while (it->word < it->n) {
        od62_dyad room;
        if (++it->parts > OD62_CLASSIFY_PARTS
                || !od62_sum(&room, &it->boundary, &it->time, 1)) return 0;
        if (it->parts > CHK_P2_PARTS || od62_compare(&it->time, &k->tmax) >= 0)
            it->low_invalid = 1;
        const od62_dyad *width = od62_compare(&it->remaining, &room) < 0 ? &it->remaining : &room;
        const od62_dyad j = od62_word(chk_bitsd(it->words[2u * it->word]));
        const od62_state before = it->state;
        ++sample->pieces;
        if (j.sign) sample->zero_jerk = 0;
        if (!od62_move(&it->state, &j, width) || !od62_sum(&it->time, &it->time, width, 0)
                || !od62_sum(&it->remaining, &it->remaining, width, 1)) return 0;
        if (sample->nonnegative
                && !od62_speed_ok(&zero, &before, &it->state, &j, &sample->nonnegative)) return 0;
        if (!it->remaining.sign) {
            ++it->word;
            if (it->word < it->n) it->remaining = od62_word(chk_bitsd(it->words[2u * it->word + 1u]));
        }
        if (od62_compare(&it->time, &it->boundary) == 0) {
            sample->full = 1;
            if (!od62_sum(&it->boundary, &it->boundary, &k->t, 0)) return 0;
            break;
        }
    }
    ++it->tick;
    return 1;
}

static inline int od62_below_crossover(const od62_rule *k, chk_p2_bounds b, int *low)
{
    od62_dyad f;
    const od62_dyad a = od62_word(b.amin);
    if (!od62_scale(&f, &k->t, b.jmin)) return 0;
    if (od62_compare(&a, &f) < 0) od62_copy(&f, &a);
    if (!od62_product(&f, &f, &k->f) || !od62_product(&f, &f, &k->one_minus_floor_slack)
            || !od62_sum(&f, &f, &k->ea, 1)) return 0;
    *low = od62_compare(&f, &k->d0) < 0;
    return 1;
}

/* A(v) = min(A0, max(D0, sqrt(G0 v))). No rounded root is used. */
static inline int od62_at_floor(const od62_rule *k, const od62_dyad *v2, const od62_dyad *a, int *met)
{
    *met = 0;
    if (a->sign >= 0) return 1;
    if (od62_compare_magnitude(a, &k->a0) >= 0) {
        *met = 1;
        return 1;
    }
    if (od62_compare_magnitude(a, &k->d0) < 0) return 1;
    od62_dyad threshold, sq;
    if (!od62_product(&threshold, &k->g0, v2) || !od62_product(&sq, a, a)) return 0;
    ++sq.shift;
    *met = od62_compare(&sq, &threshold) >= 0;
    return 1;
}

static inline int od62_in_band(const od62_rule *k, const od62_state *s, int *met)
{
    *met = 0;
    if (s->a.sign >= 0) return 1;
    od62_dyad threshold, sq;
    if (!od62_product(&threshold, &k->g0, &s->v2) || !od62_product(&sq, &s->a, &s->a)) return 0;
    ++sq.shift;
    *met = od62_compare(&sq, &threshold) >= 0;
    return 1;
}

static inline void od62_abs_bounds(const od62_dyad *a, double *lo, double *hi)
{
    if (!a->n) {
        *lo = *hi = 0.0;
        return;
    }
    const unsigned nbits = od62_bits(a);
    const unsigned drop = nbits > 53 ? nbits - 53 : 0;
    const unsigned i = drop / 64u, off = drop % 64u;
    uint64_t significand = a->limb[i] >> off;
    if (off && i + 1u < a->n) significand |= a->limb[i+1u] << (64u - off);
    const double v = ldexp((double)significand, a->shift + (int)drop);
    *lo = nextafter(v, 0.0);
    *hi = nextafter(v, INFINITY);
}

/* The unrelaxed comparison uses exact F×Jh×T. The optional and distinct
 * legacy allowance uses a lower allowance for rate credit and an upper
 * allowance for the unchanged cap. */
static inline int od62_rate(const od62_dyad *impulse, const od62_dyad *q,
                            const od62_dyad *a, chk_p2_bounds b, unsigned pieces,
                            unsigned consumed, unsigned tick, int *met)
{
    *met = od62_compare(impulse, q) >= 0;
    if (*met) return 1;
    double pa_lo, pa_hi;
    od62_abs_bounds(a, &pa_lo, &pa_hi);
    const double R = b.jmax / b.jmin;
    const int equal = b.jmax == b.jmin;
    const double Rlo = equal || R <= 1.0 ? 1.0 : nextafter(R, 0.0);
    const double Rhi = equal ? 1.0 : nextafter(R, INFINITY);
    const double eps_hi = chk_p2_eps(pa_hi, b.jmin, pieces, consumed, (int)tick, Rhi);
    if (!(eps_hi <= CHK_P2_EPSCAP)) return 1;
    const double eps = chk_p2_eps(pa_lo, b.jmin, pieces, consumed, (int)tick, Rlo);
    const od62_dyad scale = od62_word(nextafter(1.0 - eps, INFINITY));
    od62_dyad bound;
    if (!od62_product(&bound, q, &scale)) return 0;
    *met = od62_compare(impulse, &bound) >= 0;
    return 1;
}

static inline int od62_bridge(const od62_rule *k, const od62_state *s, const od62_state *end,
                              const od62_dyad *q, int *eligible)
{
    od62_dyad shifted_a, square, shifted_v, t, seed_speed;
    *eligible = 0;
    if (end->a.sign >= 0 || od62_compare_magnitude(&end->a, &k->d0) > 0) return 1;
    if (!od62_product(&seed_speed, &s->v2, &k->g0)) return 0;
    if (od62_compare(&seed_speed, &k->seed2g0) > 0) return 1;
    if (!od62_sum(&shifted_a, &s->a, q, 1)) return 0;
    if (shifted_a.sign > 0) return 1;
    if (!od62_product(&square, &shifted_a, &shifted_a)
            || !od62_scale(&t, &s->a, 2.0) || !od62_sum(&t, &t, q, 1)
            || !od62_product(&t, &t, &k->t) || !od62_sum(&shifted_v, &s->v2, &t, 0)
            || !od62_product(&shifted_v, &shifted_v, &k->g0)) return 0;
    if (od62_compare(&shifted_v, &square) > 0) return 1;
    return od62_in_band(k, end, eligible);
}

typedef struct {
    od62_state end;
    uint32_t release_word;
    int witnessed;
} od62_stop;

/* Copy the proof from the actual final encoded, non-padding word. Compare
 * against both h and its immediate binary64 predecessor, never a hidden H9
 * duration or a rounded integration of the release. */
static inline int od62_prepare(const od62_rule *k, const od62_state *initial,
                              const uint64_t *w, uint32_t n, od62_stop *stop)
{
    od62_state s = *initial;
    od62_dyad time = od62_word(0.0);
    /* The legacy rounded clock ends below 101 s. With at most 100,000
     * parts, rounded clock additions and word remainders can only inflate
     * the bound on the exact raw sum by (1 - 2^-53)^-200000. The 128 s
     * outer domain therefore covers every legacy pass. It is not a low
     * acceptance limit. Its exact grid plus the raw seams fits the cursor. */
    const od62_dyad classify_time = od62_word(128.0);
    stop->release_word = n;
    stop->witnessed = 0;
    for (uint32_t i = 0; i < n; ++i) {
        const double j = chk_bitsd(w[2u*i]);
        const double h = chk_bitsd(w[2u*i+1u]);
        if (!chk_p2_finite(j) || !chk_p2_finite(h) || !(h > 0.0)) return 0;
        if (j != 0.0) stop->release_word = i;
    }
    for (uint32_t i = 0; i < n; ++i) {
        const double width = chk_bitsd(w[2u*i+1u]);
        const od62_dyad h = od62_word(width);
        const od62_dyad j = od62_word(chk_bitsd(w[2u*i]));
        if (!od62_sum(&time, &time, &h, 0) || od62_compare(&time, &classify_time) >= 0) return 0;
        if (i == stop->release_word && s.a.sign < 0 && od62_compare(&j, &k->g0) >= 0) {
            const od62_dyad previous = od62_word(nextafter(width, 0.0));
            od62_dyad before, done;
            if (!od62_product(&before, &j, &previous) || !od62_product(&done, &j, &h)) return 0;
            stop->witnessed = od62_compare_magnitude(&before, &s.a) < 0
                && od62_compare_magnitude(&done, &s.a) >= 0;
        }
        if (!od62_move(&s, &j, &h)) return 0;
    }
    stop->end = s;
    return 1;
}

static inline int od62_release_path(const od62_rule *k, const od62_state *s,
                                    const od62_dyad *j, int *met)
{
    od62_dyad step, sq, rhs;
    *met = 0;
    if (s->a.sign >= 0 || od62_compare(j, &k->g0) < 0) return 1;
    if (od62_compare(&s->v2, &k->vr2) <= 0) {
        *met = 1;
        return 1;
    }
    /* At v = VR during this release, a^2 equals a_start^2 +
     * j (2VR - 2v_start). This must still be in the signed band. The
     * acceleration stays negative until the verified release, and
     * a^2 - G0*v decreases throughout this positive-jerk word. */
    if (!od62_sum(&step, &k->vr2, &s->v2, 1) || !od62_product(&step, &step, j)
            || !od62_product(&sq, &s->a, &s->a) || !od62_sum(&sq, &sq, &step, 0)
            || !od62_product(&rhs, &k->g0, &k->vr2)) return 0;
    --rhs.shift;
    *met = od62_compare(&sq, &rhs) >= 0;
    return 1;
}

/* This verifier consumes the exact remaining raw words at most once. Direct
 * partials are called only from the final partial nominal tick. A bridge
 * calls from the already judged child, with the child's band proved. */
static inline int od62_suffix(const od62_rule *k, const od62_cursor *it, const od62_stop *stop,
                             int direct, int *met)
{
    *met = 0;
    if (!stop->witnessed || it->word > stop->release_word
            || od62_compare_magnitude(&stop->end.a, &k->ea) > 0
            || od62_compare_magnitude(&stop->end.v2, &k->vr2) > 0) return 1;

    od62_state s = it->state;
    int releasing = 0;
    for (uint32_t i = it->word; i < it->n; ++i) {
        const od62_dyad j = od62_word(chk_bitsd(it->words[2u*i]));
        const od62_dyad h = i == it->word ? it->remaining : od62_word(chk_bitsd(it->words[2u*i+1u]));
        od62_state next = s;
        int ok, at_floor, in_band, next_band;
        if (!od62_move(&next, &j, &h) || !od62_speed_ok(&k->neg_vr2, &s, &next, &j, &ok)) return 0;
        if (!ok) return 1;
        if (i < stop->release_word && j.sign <= 0
                && (s.v2.sign <= 0 || next.v2.sign < 0)) return 1;
        if (i > stop->release_word) {
            if (j.sign || s.a.sign || s.v2.sign) return 1;
        } else if (i == stop->release_word) {
            if (s.a.sign >= 0 || next.a.sign < 0 || od62_compare(&j, &k->g0) < 0) return 1;
            if (!direct && !releasing) {
                if (!od62_in_band(k, &s, &in_band) || !od62_release_path(k, &s, &j, &ok)) return 0;
                if (!in_band || !ok) return 1;
            }
        } else if (releasing) {
            if (s.a.sign >= 0 || next.a.sign >= 0 || od62_compare(&j, &k->g0) < 0) return 1;
        } else if (direct) {
            if (j.sign > 0) {
                if (s.a.sign >= 0 || next.a.sign >= 0 || od62_compare(&j, &k->g0) < 0) return 1;
                releasing = 1;
            } else if (j.sign < 0) {
                if (s.v2.sign <= 0 || od62_compare_magnitude(&j, &k->g0) < 0) return 1;
            } else {
                if (!od62_at_floor(k, &s.v2, &s.a, &at_floor)) return 0;
                if (!at_floor || s.v2.sign <= 0) return 1;
            }
        } else {
            if (!od62_in_band(k, &s, &in_band) || !od62_in_band(k, &next, &next_band)) return 0;
            if (s.a.sign >= 0 || next.a.sign >= 0) return 1;
            if (od62_compare(&s.v2, &k->vr2) <= 0 || !next_band) {
                if (!od62_release_path(k, &s, &j, &ok)) return 0;
                if (!ok || (!in_band && od62_compare(&s.v2, &k->vr2) > 0)
                        || od62_compare(&next.v2, &k->vr2) > 0) return 1;
                releasing = 1;
            } else if (!in_band) {
                return 1;
            }
        }
        s = next;
    }
    *met = 1;
    return 1;
}

static inline int od62_refusal(const od62_rule *k, const od62_state *start, const od62_state *end,
                              const od62_dyad *impulse)
{
    const int above_ea = od62_compare(&end->a, &k->ea) > 0;
    if (od62_compare(&start->a, &k->ea) > 0 && above_ea) {
        return impulse->sign < 0 ? CHK_P2_REACC : impulse->sign == 0 ? CHK_P2_HOLD : CHK_P2_SLOW;
    }
    if (above_ea) return CHK_P2_REACC;
    if (od62_compare(&start->v2, &k->vr2) > 0
            && (start->a.sign >= 0 || od62_compare_magnitude(&start->a, &k->ea) <= 0)
            && (end->a.sign >= 0 || od62_compare_magnitude(&end->a, &k->ea) <= 0)
            && od62_compare(&end->v2, &k->vr2) > 0) return CHK_P2_CRUISE;
    return CHK_P2_FLOOR;
}

static inline int od62_judge(const od62_rule *k, const od62_cells *tree, int first, int last,
                            const od62_stop *stop, const od62_state *initial, const uint64_t *w,
                            uint32_t n, unsigned tau, chk_p2_trace *trace)
{
    od62_cursor it;
    od62_cursor_init(&it, w, n, initial, k);
    int selected = 0;
    while (it.word < it.n) {
        chk_p2_bounds b;
        od62_tick sample;
        if (!selected && it.tick >= tau) {
            if (!od62_tick_bounds(k, tree, first, last, &it.state, &b)
                    || !od62_below_crossover(k, b, &selected)) return CHK_P2_FAIL;
        }
        if (!od62_next_tick(&it, k, &sample) || (selected && it.low_invalid)) return CHK_P2_FAIL;
    }
    if (!selected) return OD62_NORMAL;

    od62_cursor_init(&it, w, n, initial, k);
    while (it.word < it.n) {
        const od62_cursor from = it;
        od62_tick sample;
        if (!od62_next_tick(&it, k, &sample) || it.low_invalid) return CHK_P2_FAIL;
        if (from.tick < tau) continue;
        if (trace) {
            trace->tick = (int)from.tick;
            trace->ticks++;
            trace->parts = sample.pieces;
        }

        if (sample.zero_jerk && !from.state.v2.sign && !from.state.a.sign) continue;

        int at_floor, eligible, met;
        if (!od62_at_floor(k, &from.state.v2, &from.state.a, &at_floor)) return CHK_P2_FAIL;
        /* Even a full tick at its start floor needs the terminal witness
         * when it consumes the last motion word, before any rest padding. */
        const int terminal = it.word == it.n
            || (from.word <= stop->release_word && it.word > stop->release_word);
        if (sample.nonnegative && at_floor && !terminal) {
            if (od62_compare(&it.state.a, &k->ea) > 0) return CHK_P2_REACC;
            continue;
        }

        chk_p2_bounds b;
        od62_dyad pulse, q;
        if (!od62_tick_bounds(k, tree, first, last, &from.state, &b)
                || !od62_sum(&pulse, &from.state.a, &it.state.a, 1)
                || !od62_scale(&q, &k->f, b.jmin)) return CHK_P2_FAIL;
        od62_dyad width;
        if (!od62_sum(&width, &it.time, &from.time, 1) || !od62_product(&q, &q, &width))
            return CHK_P2_FAIL;
        if (sample.full && sample.nonnegative && !at_floor) {
            if (!od62_rate(&pulse, &q, &from.state.a, b, sample.pieces, it.parts, from.tick, &met))
                return CHK_P2_FAIL;
            if (met) continue;
            if (!od62_at_floor(k, &from.state.v2, &it.state.a, &met)) return CHK_P2_FAIL;
            if (met) continue;
        }

        if (!sample.full) {
            if (!od62_suffix(k, &from, stop, 1, &met)) return CHK_P2_FAIL;
            if (met) return CHK_P2_OK;
        } else {
            if (!od62_in_band(k, &from.state, &eligible)) return CHK_P2_FAIL;
            if (eligible) {
                if (!od62_suffix(k, &from, stop, 0, &met)) return CHK_P2_FAIL;
                if (met) return CHK_P2_OK;
            } else if (sample.nonnegative) {
                if (!od62_bridge(k, &from.state, &it.state, &q, &eligible)) return CHK_P2_FAIL;
                if (eligible) {
                    if (!od62_suffix(k, &it, stop, 0, &met)) return CHK_P2_FAIL;
                    if (met) return CHK_P2_OK;
                }
            }
        }
        if (trace) trace->rate_failure = 1;
        return od62_refusal(k, &from.state, &it.state, &pulse);
    }
    return CHK_P2_OK;
}

static inline int chk_p2_try_low(const chk_cell_t *c, int nc, double x, double v, double a,
                                const uint64_t *w, uint32_t n, double tau, chk_p2_trace *trace)
{
    if (!n) return OD62_NORMAL;
    /* Cheap sufficient normal guard. At A >= 5EA and J*T >= 5EA, the
     *  floor exceeds D0 even after its small multiplicative terms.
     * Every possible low/mixed population still takes the exact selector. */
#ifdef OD62_LOW_COUNT                   /* the checker counts such cells when it keeps them (tp3chk.c cell_store) */
    const int possible = OD62_LOW_COUNT != 0u;
#else
    int possible = 0;
    for (int i = 0; i < nc; ++i) {
        if (c[i].A <= 5.0 * CHK_P2_EA || c[i].J <= 5.0 * CHK_P2_EA / CHK_P2_T) {
            possible = 1;
            break;
        }
    }
#endif
    if (!possible) return OD62_NORMAL;
    if (!chk_p2_finite(x) || !chk_p2_finite(v) || !chk_p2_finite(a)
            || !chk_p2_finite(tau) || tau < 0 || tau > CHK_P2_TMAX) return CHK_P2_FAIL;
    od62_rule k;
    od62_state initial;
    od62_stop stop;
    od62_cells tree;
    int first, last;
    tree.cells = c;
    tree.nc = nc;
    if (nc < 1 || !od62_init(&k, &initial, x, v, a) || !od62_prepare(&k, &initial, w, n, &stop)
            || !od62_cell_index(&k, &tree, &initial.x6, 1, &first) || !od62_cell_index(&k, &tree, &stop.end.x6, 1, &last)
            || !od62_tree(&tree, (first < last ? first : last) - 2, (first < last ? last : first) + 2)) return CHK_P2_FAIL;
    int result;
    {
        result = od62_judge(&k, &tree, first, last, &stop, &initial, w, n,
                            (unsigned)((tau + 1e-12) / CHK_P2_T), trace);
    }
    free(tree.nodes);
    return result;
}

#endif
