/* tp3g_win.c: port item 5c-1, the window-release driver (see tp3g_win.h). */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "tp3g_win.h"
#include "tp3g_msg.h"
#include <stddef.h>
/* every refusal records the source line that set it, so a printed reason can never be mistaken for another site */
#define WIN_REFUSE(d, why) ((d)->reason = (why), (d)->site = __LINE__)
typedef struct tp3g_winretry_run {
    tp3g_winretry *ws;
    const tp3g_win *first;
    long cut;
    int replay, event, joined, published, problem;
} winretry_run;

static int same_double(double a, double b)
{
    return memcmp(&a, &b, sizeof(a)) == 0;
}

static int same_tokens(const tp3g_tok *a, const tp3g_tok *b, int n)
{
    int i;

    for (i = 0; i < n; i++)
        if (a[i].lng != b[i].lng || !same_double(a[i].j, b[i].j) ||
            !same_double(a[i].h, b[i].h))
            return 0;
    return 1;
}

static void remember_prefix(tp3g_seccap *prefix, const tp3g_seccap *window)
{
    tp3g_sink keep;
    int i;

    tp3g_cap_sink(&keep, prefix);
    for (i = 0; i < window->nev && !prefix->full; i++) {
        const tp3g_capev *e = &window->ev[i];

        if (e->kind == 0) {
            const tp3g_caps *s = &window->s[e->i];

            keep.stream(keep.ctx, s->c, window->tok + s->off, s->n);
        } else if (e->kind == 1) {
            const tp3g_capb *b = &window->b[e->i];

            keep.branch(keep.ctx, b->c, b->x, b->v, b->a, window->tok + b->off, b->n);
        } else if (e->kind == 2) {                                  /* the ck rows are released motion records too */
            const tp3g_capk *k = &window->k[e->i];

            keep.ck(keep.ctx, k->c, k->x, k->v, k->a, k->dist, k->nt, k->pub, k->runs, k->ticks, k->latch, k->kind);
        }
    }
}

static int same_ck(const tp3g_capk *a, const tp3g_capk *b)
{
    return a->c == b->c &&
           a->nt == b->nt &&
           a->runs == b->runs &&
           a->ticks == b->ticks &&
           same_double(a->x, b->x) &&
           same_double(a->v, b->v) &&
           same_double(a->a, b->a) &&
           same_double(a->dist, b->dist) &&
           a->latch == b->latch &&
           strncmp(a->pub, b->pub, sizeof(a->pub)) == 0 &&
           strncmp(a->kind, b->kind, sizeof(a->kind)) == 0;
}

static int match_prefix(winretry_run *retry, const tp3g_seccap *window)
{
    const tp3g_seccap *prefix = retry->ws->prefix;
    int i;

    for (i = 0; i < window->nev; i++) {
        const tp3g_capev *e = &window->ev[i], *old;

        if (e->kind != 0 && e->kind != 1 && e->kind != 2)           /* the ceiling rows (kind 3) differ by design and are not kept */
            continue;
        if (retry->event >= prefix->nev)
            return 0;
        old = &prefix->ev[retry->event++];
        if (e->kind != old->kind)
            return 0;
        if (e->kind == 0) {
            const tp3g_caps *a = &prefix->s[old->i], *b = &window->s[e->i];

            if (a->c != b->c || a->n != b->n || !same_tokens(prefix->tok + a->off, window->tok + b->off, a->n))
                return 0;
        } else if (e->kind == 1) {
            const tp3g_capb *a = &prefix->b[old->i], *b = &window->b[e->i];

            if (a->c != b->c ||
                a->n != b->n ||
                !same_double(a->x, b->x) ||
                !same_double(a->v, b->v) ||
                !same_double(a->a, b->a) ||
                !same_tokens(prefix->tok + a->off, window->tok + b->off, a->n))
                return 0;
        } else if (!same_ck(&prefix->k[old->i], &window->k[e->i])) {
            return 0;
        }
    }
    return 1;
}

/* 0 = the second pass holds the very stop the first pass remembered; else the cause: PREFIX (the held branch row differs) or CKSTATE (the held ck row differs) */
static int match_held(const tp3g_win *first, const tp3g_secws *w)
{
    if (!(first->have_stop &&
          w->bh &&
          first->stop_c == w->bc &&
          first->stop_bn == w->bn &&
          same_double(first->stop_bw[0], w->bw[0]) &&
          same_double(first->stop_bw[1], w->bw[1]) &&
          same_double(first->stop_bw[2], w->bw[2]) &&
          same_tokens(first->stop_tok, w->btok, first->stop_bn)))
        return TP3G_RETRY_PREFIX;
    if (!(w->ch &&
          first->stop_cc == w->cc &&
          same_double(first->stop_cw[0], w->cw[0]) &&
          same_double(first->stop_cw[1], w->cw[1]) &&
          same_double(first->stop_cw[2], w->cw[2]) &&
          same_double(first->stop_cdist, w->cdist) &&
          first->stop_cnt == w->cnt &&
          strncmp(first->stop_cpub, w->cpub, sizeof(first->stop_cpub)) == 0 &&
          first->stop_cruns == w->cruns &&
          first->stop_cticks == w->cticks &&
          first->stop_clatch == w->clatch &&
          strncmp(first->stop_ckind, w->ckind, sizeof(first->stop_ckind)) == 0))
        return TP3G_RETRY_CKSTATE;
    return 0;
}

/* Compare before calling the sink so a bad prefix cannot forward any new row. */
static int win_publish(tp3g_win *d, long end, int at_head)
{
    winretry_run *r = d->retry;

    if (r && r->replay) {
        if (r->ws->reserve(r->ws->ctx, d->rows > r->cut ? d->rows : r->cut) != 1) {
            r->problem = TP3G_RETRY_RESERVE;
            return 1;
        }
        if (!r->joined) {
            int held = 0;

            if (!at_head ||
                end > r->cut ||
                !match_prefix(r, d->cap) ||
                (end == r->cut && r->event != r->ws->prefix->nev)) {
                r->problem = TP3G_RETRY_PREFIX;
                return 1;
            }
            if (end == r->cut && (held = match_held(r->first, d->w)) != 0) {
                r->problem = held;                                  /* PREFIX (branch row) or CKSTATE (ck row): its own cause */
                return 1;
            }
            r->joined = end == r->cut;
            return 0;                                               /* matched motion is already released */
        }
        r->published = 1;
    } else if (r) {
        remember_prefix(r->ws->prefix, d->cap);
    }
    tp3g_cap_replay(d->cap, d->real);
    return d->superseded && *d->superseded;
}

/* the production (WIN_RETRY) window set-up in the absolute domain: tp3g_win_init's fields with the gate initialized by tp3g_ig_init_x0 at the job's exact
 * origin x0 (x0 = +0.0 requires tab[0].s0 = +0.0; otherwise x0 == tab[0].s0 bit for bit). tp3g_win_init itself stays the relative-domain set-up (tp3g_ig_init refuses a
 * nonzero first edge), so the two domains cannot be mixed by any caller */
int tp3g_win_init_x0(tp3g_win *d, const tp3g_k7row *tab, int ntab, const tp3g_secws *w, tp3g_seccap *cap, tp3g_k7pc *pc, int cap_pc, const tp3g_sink *real, double x0)
{
    if (!d || !tab || ntab < 1 || !w || !cap || !pc || cap_pc < 1 || !real || !real->stream || !real->branch || !real->ck)
        return TP3G_GATE_INVALID;
    memset(d, 0, offsetof(tp3g_win, stop_tok));     /* stop_tok[0 .. stop_bn - 1] is written by win_save_stop before have_stop lets it be read */
    d->retry = NULL;                                /* every field declared after stop_tok */
    d->superseded = NULL;
    d->w = w;
    d->cap = cap;
    d->real = real;
    d->pc = pc;
    d->cap_pc = cap_pc;
    d->stop_c = -1;
    if (tp3g_ig_init_x0(&d->ig, tab, ntab, x0))
        return TP3G_GATE_INVALID;
    return 0;
}
#define WIN_INIT(d, t, n, w, c, p, cp, r, x0) tp3g_win_init_x0(d, t, n, w, c, p, cp, r, x0)

static void win_save_stop(tp3g_win *d, long c)
{
    const tp3g_secws *w = d->w;

    d->have_stop = 1;
    d->stop_c = c;
    d->stop_bn = w->bn;
    d->stop_bw[0] = w->bw[0];
    d->stop_bw[1] = w->bw[1];
    d->stop_bw[2] = w->bw[2];
    if (w->bn > 0)
        memcpy(d->stop_tok, w->btok, sizeof(tp3g_tok) * (size_t)w->bn);
    d->stop_cc = w->cc;
    d->stop_cw[0] = w->cw[0];
    d->stop_cw[1] = w->cw[1];
    d->stop_cw[2] = w->cw[2];
    d->stop_cdist = w->cdist;
    d->stop_cnt = w->cnt;
    memcpy(d->stop_cpub, w->cpub, sizeof(d->stop_cpub));
    d->stop_cruns = w->cruns;
    d->stop_cticks = w->cticks;
    d->stop_clatch = w->clatch;
    memcpy(d->stop_ckind, w->ckind, sizeof(d->stop_ckind));
}

/*  ( Option C): a K7 episode is REPORTED, never refused. The capture lives in tp3g_k7s (tp3g_k7.h: ring + episode arrays, written by k7s_sample); here it is printed, with fprintf (no fixed buffer, no truncation)
 * from the sample q0 - 2 (q0 = the onset, the sample before the first flip of the run) on: the header line, one line per captured sample, and a second header line with the rest of the episode's words.
 * f is stderr in production; a control passes a tmpfile. Reads d only. */
static void win_k7_ep_print(const tp3g_win *d, long head_c, FILE *f)
{
    const tp3g_k7s *k = &d->ig.k7;
    int i;

    fprintf(f, "tp3g_win: TP3_K7_EP win_start %ld head_c %ld nep %ld first_q0 %ld runq %ld ep_q0 %ld ep_n %d peak_js %.3f peak_j %.3f peak_pct_J %.2f\n",
            (long)d->next_row, (long)head_c, (long)k->nep, (long)k->first_q0, (long)k->runq, (long)k->ep_q0, (int)k->ep_n, k->ep_peak_js, k->ep_peak_j, k->ep_peak_pct);
    fprintf(f, "tp3g_win: TP3_K7_EP2 ep_q1 %ld ep_flips %ld ep_seen %ld ep_reported %ld ep_more %ld ep_runq %ld cap %d\n",
            (long)k->ep_q1, (long)k->ep_flips, (long)k->ep_seen, (long)k->ep_reported, (long)k->ep_more, (long)k->ep_runq, (int)TP3G_K7_EP_CAP);
    for (i = 0; f != TP3G_ERR && i < k->ep_n; i++)         /* the samples: only for a control with its own file */
        fprintf(f, "tp3g_win: TP3_K7_S i %d q %ld js %.3f Jq %.3f thr_Jq %.3f row_j %.3f sg %d x %.9f\n",
                i, (long)k->ep_q[i], k->ep_js[i], k->ep_Jq[i], TP3G_K7_THR * k->ep_Jq[i], k->ep_j[i], (int)k->ep_sg[i], k->ep_x[i]);
}

/* print the held episode capture and clear it, when it is full (ep_n == TP3G_K7_EP_CAP) or when fin = 1 (the section's end: whatever is held); 1 = printed. At a window head (fin = 0) a capture that is not full yet waits for
 * the next head, so it keeps taking samples; tp3g_win_diag prints a capture that is still held when a window refuses for another term */
static int win_k7_report(tp3g_win *d, long head_c, int fin, FILE *f)
{
    tp3g_k7s *k = &d->ig.k7;

    if (!k->ep_locked || k->ep_n < 1 || (!fin && k->ep_n < TP3G_K7_EP_CAP))
        return 0;
    win_k7_ep_print(d, head_c, f);
    tp3g_k7s_ep_clear(k);
    return 1;
}

/*  ( Part B, option 0): every counted rest is printed ONCE, at the first head (or the section's end) after the piece that counted it, with fprintf (no fixed buffer). Records that overlap in time (one dwell
 * seen at several periods) are one block: the _JUDGE_EP line, one _JUDGE_P line per period record, then for ONE record of the block (period index 1, 1000 us, when it is there, else the first counted) the table
 * rows around it (_JUDGE_TAB), its pieces (_JUDGE_PC) and its samples (_JUDGE_S), from two samples before the dwell to the second one after it. Periods that count the same dwell on different sides of a
 * head give one block at each. Print only: of d it writes rs.ep_n and rs.ep_lost (the printed records are cleared). */
#define WIN_EP_S 32                                                 /* sample lines of one block at most: the first and the last half */
#define WIN_EP_PC 16                                                /* piece lines of one block at most: the first and the last half */
#define WIN_EP_SPAN 8                                               /* table rows from the first to the last sample's row printed as one range up to this distance */

static double win_ep_begin(const tp3g_rsep *e)
{
    return (double)e->k * tp3g_rest_P[e->i];
}

static double win_ep_end(const tp3g_rsep *e)                        /* the time of the sample that follows the dwell */
{
    return (double)(e->k + e->n) * tp3g_rest_P[e->i];
}

/* the words of one record, the line's tail */
static void win_ep_words(const tp3g_win *d, const tp3g_rsep *e, FILE *f)
{
    const double P = tp3g_rest_P[e->i], span = (double)(e->n - 1) * P, dx = e->xq - e->x0;

    fprintf(f, " P_us %.6f nr %ld first_row %ld lowk %ld lown %ld dur_ms %.6f dur_n_ms %.6f t_s %.9f lowx0 %.17g lowxq %.17g dx_mm %.17g v_mean %.17g v_min %.17g n_slow %ld n_env %ld n_cnt %ld first_pc %ld npc %ld\n",
            P * 1e6, (long)e->nr, (long)d->ig.judge_first_row[e->i], (long)e->k, (long)e->n, span * 1e3, (double)e->n * P * 1e3, win_ep_begin(e), e->x0, e->xq, dx,
            span > 0.0 ? dx / span : 0.0, e->vmin, (long)e->n_slow, (long)e->n_env, (long)e->n_cnt, (long)e->first_pc, (long)e->npc);
}

/* the last row that starts at or before x (0 when none does); the rows are sorted by s0 */
static int win_row_of(const tp3g_k7row *tab, int first, int ntab, double x, uint64_t slot_mask)
{
    int r = first;

    while (r + 1 < ntab && tab[RR_IDX(r + 1, slot_mask)].s0 <= x)
        r++;
    return r;
}

static void win_row_range(const tp3g_k7row *tab, int first, int ntab, int from, int to, int r0, int rq, FILE *f, uint64_t slot_mask)
{
    int r;

    for (r = from < first ? first : from; r <= to && r < ntab; r++)
        fprintf(f, "tp3g_win: TP3_JUDGE_TAB idx %d s0 %.17g s1 %.17g len %.17g V %.17g A %.17g J %.17g%s%s\n", r, tab[RR_IDX(r, slot_mask)].s0, tab[RR_IDX(r, slot_mask)].s1, tab[RR_IDX(r, slot_mask)].s1 - tab[RR_IDX(r, slot_mask)].s0, tab[RR_IDX(r, slot_mask)].V,
                tab[RR_IDX(r, slot_mask)].A, tab[RR_IDX(r, slot_mask)].J, r == r0 ? " x0" : "", r == rq ? " xq" : "");
}

/* rows r - 3 .. r + 3 around the dwell, from the gate's own table (the K7 state keeps the pointer to the original rows) */
static void win_ep_tab(const tp3g_win *d, const tp3g_rsep *e, FILE *f)
{
    const tp3g_k7row *tab = d->ig.k7.tab;
    const int ntab = d->ig.k7.ntab, first = (int)d->ig.k7.tail_row;
    int r0, rq;

    if (!tab || ntab - first < 1)
        return;
    r0 = win_row_of(tab, first, ntab, e->x0, d->ig.k7.slot_mask);
    rq = win_row_of(tab, first, ntab, e->xq, d->ig.k7.slot_mask);
    fprintf(f, "tp3g_win: TP3_JUDGE_TAB ntab %d row_x0 %d row_xq %d\n", ntab - first, r0, rq);
    if (rq - r0 <= WIN_EP_SPAN) {
        win_row_range(tab, first, ntab, (r0 < rq ? r0 : rq) - 3, (r0 < rq ? rq : r0) + 3, r0, rq, f, d->ig.k7.slot_mask);
    } else {
        win_row_range(tab, first, ntab, r0 - 3, r0 + 3, r0, rq, f, d->ig.k7.slot_mask);
        win_row_range(tab, first, ntab, rq - 3, rq + 3, r0, rq, f, d->ig.k7.slot_mask);
    }
}

/* the held pieces that reach into [ta, tb] */
static void win_ep_pieces(const tp3g_win *d, double ta, double tb, FILE *f)
{
    const tp3g_rs *s = &d->ig.rs;
    const long lo = s->npc > TP3G_REST_HPC ? s->npc - TP3G_REST_HPC : 0;
    long n, cnt = 0, at = 0;

    for (n = lo; n < s->npc; n++) {
        const tp3g_rspc *h = &s->hpc[n % TP3G_REST_HPC];

        cnt += h->t0 <= tb && h->t0 + h->h > ta;
    }
    fprintf(f, "tp3g_win: TP3_JUDGE_PC pieces %ld held_from %ld fed %ld lost_start %d\n", cnt, lo, (long)s->npc, lo > 0 && s->hpc[lo % TP3G_REST_HPC].t0 > ta);
    for (n = lo; n < s->npc; n++) {
        const tp3g_rspc *h = &s->hpc[n % TP3G_REST_HPC];

        if (!(h->t0 <= tb && h->t0 + h->h > ta))
            continue;
        if (at < WIN_EP_PC / 2 || at >= cnt - WIN_EP_PC / 2)
            fprintf(f, "tp3g_win: TP3_JUDGE_PC pc %ld t0 %.9f j %.17g h %.17g tg %d x0 %.17g v0 %.17g a0 %.17g\n", (long)h->idx, h->t0, h->j, h->h, (int)h->tg, h->x0, h->v0, h->a0);
        else if (at == WIN_EP_PC / 2)
            fprintf(f, "tp3g_win: TP3_JUDGE_PC omitted %ld\n", cnt - (long)WIN_EP_PC);
        at++;
    }
}

/* the samples of the record's period, two before the dwell to the second after it; kd is the table's exemption at the sample (0 counted, 1 slow row, 2 forced approach / exit) */
static void win_ep_samples(const tp3g_win *d, const tp3g_rsep *e, FILE *f)
{
    const double P = tp3g_rest_P[e->i];
    const long ka = e->k > 2 ? e->k - 2 : 0, kb = e->k + e->n + 1, cnt = kb - ka + 1;
    long k;

    for (k = ka; k <= kb; k++) {
        const long at = k - ka;
        const double t = (double)k * P;
        const tp3g_rspc *h;
        double x = 0.0, v = 0.0, a = 0.0;
        int kd;

        if (cnt > WIN_EP_S && at >= WIN_EP_S / 2 && at < cnt - WIN_EP_S / 2) {
            if (at == WIN_EP_S / 2)
                fprintf(f, "tp3g_win: TP3_JUDGE_S omitted %ld\n", cnt - (long)WIN_EP_S);
            continue;
        }
        h = tp3g_rs_held(&d->ig.rs, t, &x, &v, &a);
        if (!h) {
            fprintf(f, "tp3g_win: TP3_JUDGE_S k %ld t %.9f not_held\n", k, t);
            continue;
        }
        kd = tp3g_renv_kind(d->ig.rs.env, x);
        fprintf(f, "tp3g_win: TP3_JUDGE_S k %ld t %.9f x %.17g v %.17g a %.17g pc %ld at %s kd %d\n", k, t, x, v, a, (long)h->idx,
                k < e->k ? "pre" : (k < e->k + e->n ? "low" : "post"), kd);
    }
}

/* every record not yet printed, then the records are cleared; the number of blocks printed */
static int win_judge_report(tp3g_win *d, long head_c, int fin, FILE *f)
{
    tp3g_rs *s = &d->ig.rs;
    const long nh = d->nheads > 0 ? d->nheads : 0;          /* the head records are a ring */
    long hd[4];
    int done[TP3G_REST_EPQ], in[TP3G_REST_EPQ];
    int n = s->ep_n, blocks = 0, a, b, i, rep, members, more;

    if (n < 1 && s->ep_lost == 0)
        return 0;
    for (i = 0; i < 4; i++)
        hd[i] = nh - 4 + i >= 0 ? d->head_c[(nh - 4 + i) % TP3G_WIN_HEADS] : -1L;
    memset(done, 0, sizeof(done));
    for (a = 0; a < n; a++) {
        double lo, hi;

        if (done[a])
            continue;
        memset(in, 0, sizeof(in));
        in[a] = 1;
        lo = win_ep_begin(&s->ep[a]);
        hi = win_ep_end(&s->ep[a]);
        do {
            more = 0;
            for (b = a + 1; b < n; b++)
                if (!done[b] && !in[b] && win_ep_begin(&s->ep[b]) <= hi && win_ep_end(&s->ep[b]) >= lo) {
                    in[b] = 1;
                    more = 1;
                    if (win_ep_begin(&s->ep[b]) < lo)
                        lo = win_ep_begin(&s->ep[b]);
                    if (win_ep_end(&s->ep[b]) > hi)
                        hi = win_ep_end(&s->ep[b]);
                }
        } while (more);
        rep = a;
        members = 0;
        for (b = a; b < n; b++)
            if (in[b]) {
                done[b] = 1;
                members++;
                if (s->ep[b].i == 1 && s->ep[rep].i != 1)
                    rep = b;
            }
        fprintf(f, "tp3g_win: TP3_JUDGE_EP win_start %ld head_c %ld is_final %d nheads %ld heads %ld %ld %ld %ld nr_all %ld %ld %ld %ld %ld %ld periods %d rep_i %d",
                (long)d->next_row, head_c, fin, (long)d->nheads, hd[0], hd[1], hd[2], hd[3], (long)s->p[0].nr, (long)s->p[1].nr, (long)s->p[2].nr, (long)s->p[3].nr,
                (long)s->p[4].nr, (long)s->p[5].nr, members, s->ep[rep].i);
        win_ep_words(d, &s->ep[rep], f);
        for (b = a; b < n; b++)
            if (in[b]) {
                fprintf(f, "tp3g_win: TP3_JUDGE_P i %d", s->ep[b].i);
                win_ep_words(d, &s->ep[b], f);
            }
        win_ep_tab(d, &s->ep[rep], f);
        win_ep_pieces(d, win_ep_begin(&s->ep[rep]) - 2.0 * tp3g_rest_P[s->ep[rep].i], win_ep_end(&s->ep[rep]) + tp3g_rest_P[s->ep[rep].i], f);
        win_ep_samples(d, &s->ep[rep], f);
        blocks++;
    }
    if (s->ep_lost)
        fprintf(f, "tp3g_win: TP3_JUDGE_LOST %ld records beyond %d between two reports (the counts nr_all are complete)\n", (long)s->ep_lost, (int)TP3G_REST_EPQ);
    s->ep_n = 0;
    s->ep_lost = 0;
    return blocks;
}

int tp3g_win_verdict(const tp3g_win *d, int k7, const int judge[TP3G_REST_NP])
{

    (void)k7;                                           /* ( Option C): K7 is counted and reported (d->pk7, the _K7_EP lines), never a refusal here */
    (void)judge;                                        /* ( Part B): the rests are counted and reported (d->pjudge, the _JUDGE lines), never a refusal here */
    if (d->live && (d->live->admit_fail || d->live->dead))       /* an interior rest is reported at its window head, not refused */
        return 1;
    return 0;
}

int tp3g_win_head(void *ctx, long c)
{
    tp3g_win *d = ctx;
    const tp3g_secws *w = NULL;
    int k7 = 0, judge[TP3G_REST_NP], npc = 0, i;

    if (!d)
        return 1;
    w = d->w;
    /* ring of the last TP3G_WIN_HEADS heads */
    d->head_c[d->nheads % TP3G_WIN_HEADS] = c;
    if (d->clk)
        d->head_t[d->nheads % TP3G_WIN_HEADS] = d->clk();
    d->live_checks++;                                               /* at EVERY call, before any early return */
    if (d->own && d->live != d->own)
        d->live_bad++;
    d->nheads++;
    if (d->reason)
        return 1;
    if (d->cap->full) {
        WIN_REFUSE(d, TP3G_WR_FULL);
        return 1;
    }
    if (!(w->bh && w->ch && w->bc == c && w->cc == c && w->bn >= 0 && w->bn <= TP3G_S7_TOK)) {   /* fail closed: the head's stored stop is not held */
        WIN_REFUSE(d, TP3G_WR_NOSTOP);
        return 1;
    }
    if (c <= d->next_row || (long)d->cap->ns != c - d->next_row || tp3g_cap_pieces(d->cap, d->next_row, d->pc, d->cap_pc, &npc) || npc < 1 ||
        tp3g_ig_feed(&d->ig, d->pc, npc, c - 1)) {
        WIN_REFUSE(d, TP3G_WR_PIECES);
        return 1;
    }
    d->pieces += npc;
    memset(judge, 0, sizeof(judge));
    tp3g_ig_peek(&d->ig, &k7, judge);
    d->pk7 = k7;
    for (i = 0; i < TP3G_REST_NP; i++)
        d->pjudge[i] = judge[i];
    d->plive = d->live && (d->live->admit_fail || d->live->ninterior || d->live->dead); if (d->live && d->live->ninterior && d->live->ni_c >= d->next_row) fprintf(TP3G_ERR, "tp3g_win.c:%d INTERIOR_REST_REPORT sid %#llx c %ld x %.17g v %.17g a %.17g s_end-x %.17g ninterior %d window_head %ld: reported, not refused\n", __LINE__, tp3g_rest_sid, d->live->ni_c, d->live->interior, d->live->ni_v, d->live->ni_a, d->live->ni_gap, d->live->ninterior, c);
    win_k7_report(d, c, 0, TP3G_ERR);                                 /* a full episode capture is printed and cleared at this head (every K7 episode of the section, never a refusal) */
    win_judge_report(d, c, 0, TP3G_ERR);                              /* every rest counted since the last head is printed and cleared (never a refusal) */
    if (tp3g_win_verdict(d, k7, judge)) {
        WIN_REFUSE(d, TP3G_WR_WINDOW);
        return 1;
    }
    if (win_publish(d, c, 1)) {
        WIN_REFUSE(d, TP3G_WR_WINDOW);
        return 1;
    }
    tp3g_cap_reset(d->cap);
    d->rows += c - d->next_row;
    d->next_row = c;
    d->windows++;
    win_save_stop(d, c);
    return 0;
}

static void win_deliver_stop(tp3g_win *d)
{
    if (!d->have_stop)
        return;
    d->real->branch(d->real->ctx, d->stop_c, d->stop_bw[0], d->stop_bw[1], d->stop_bw[2], d->stop_tok, d->stop_bn);
    d->real->ck(d->real->ctx, d->stop_cc, d->stop_cw[0], d->stop_cw[1], d->stop_cw[2], d->stop_cdist, d->stop_cnt, d->stop_cpub, d->stop_cruns, d->stop_cticks, d->stop_clatch, d->stop_ckind);
}

int tp3g_win_rows_ok(const tp3g_win *d, long n_total)
{
    return d->next_row + (long)d->cap->ns == n_total;
}

int tp3g_win_final(tp3g_win *d, tp3g_secres *r, tp3g_gterm *g)
{
    tp3g_seccap *cap = d->cap;
    int npc = 0;

    if (cap->full) {
        WIN_REFUSE(d, TP3G_WR_FULL);
        return 1;
    }
    if (tp3g_cap_pieces(cap, d->next_row, d->pc, d->cap_pc, &npc)) {
        WIN_REFUSE(d, TP3G_WR_PIECES);
        return 1;
    }
    if (npc < 1)
        d->empty_last = 1;                                          /* the last head fell on the rest row: the gate already has every piece, finish needs none */
    else if (tp3g_ig_feed(&d->ig, d->pc, npc, d->next_row + (long)cap->ns - 1)) {
        WIN_REFUSE(d, TP3G_WR_PIECES);
        return 1;
    }
    if (tp3g_ig_finish(&d->ig, r, g)) {
        WIN_REFUSE(d, TP3G_WR_PIECES);
        return 1;
    }
    d->pieces += npc;
    win_k7_report(d, d->next_row + (long)cap->ns, 1, TP3G_ERR);       /* the section is judged: whatever episode capture is held (a run closed by the end included) is printed and cleared */
    win_judge_report(d, d->next_row + (long)cap->ns, 1, TP3G_ERR);    /* the rests of the last window and of the closing samples */
    if (!g->pass) {
        WIN_REFUSE(d, TP3G_WR_FINAL);
        return 1;
    }
    if (!tp3g_win_rows_ok(d, (long)r->N_total_steps)) {             /* the completed path claims every row up to the total: they must all have been captured */
        WIN_REFUSE(d, TP3G_WR_PIECES);
        return 1;
    }
    if (win_publish(d, r->N_total_steps, 0)) {
        WIN_REFUSE(d, TP3G_WR_FINAL);
        return 1;
    }
    tp3g_cap_reset(cap);
    d->rows += (long)r->N_total_steps - d->next_row;
    d->windows++;
    return 0;
}

_Static_assert(offsetof(tp3g_winres, g) == sizeof(tp3g_secres), "r heads winres, no padding before g");

/* a return before tp3g_run_section: out->r is zeroed here (on the run path tp3g_run_section zeroes it whole) */
static int win_invalid(tp3g_winres *out)
{
    if (out)
        memset(&out->r, 0, sizeof(out->r));
    return TP3G_GATE_INVALID;
}

/* the line of a stopped run, to f (stderr in production; a file in the control). reason and the SITE (the tp3g_win.c line that set it, WIN_REFUSE),
 * dead_why up to 384 bytes (the buffer is 400; it was cut at 200 before), the window's head row and size, the partial terms pk7 / pjudge[0..5] / plive and the live
 * counters, the final verdict's words g_*, the retry words (0 in production: no retry is wired) and the superseded flag; then tp3g_win_diag's lines. Reads only */
static void win_d8202(const tp3g_win *d, int rc, const tp3g_winres *out, const int *superseded, FILE *f)
{
    fprintf(f, "tp3g_win: TP3_LOG sec stopped reason %d site tp3g_win.c:%d rc %d inv %d dead_why %.384s row %ld rows %ld head_c %ld cap_ns %ld nheads "
               "%ld windows %ld pieces %ld pk7 %d pjudge %d %d %d %d %d %d plive %d live_admit_fail %ld live_ninterior %d live_dead %ld g_reason %d "
               "g_code %d g_dead %d g_miss %d g_admit %d g_interior %d g_k7 %d first_reason %d retry_attempts %d retry_result %d superseded %d\n",
            (int)d->reason, (int)d->site, rc, (int)out->r.st.inv, out->r.st.dead_why[0] ? out->r.st.dead_why : "-",
            (long)d->next_row, (long)d->rows,
            d->nheads > 0 ? (long)d->head_c[(d->nheads - 1) % TP3G_WIN_HEADS] : -1L,
            (long)d->cap->ns, (long)d->nheads, (long)d->windows, (long)d->pieces,
            (int)d->pk7, (int)d->pjudge[0], (int)d->pjudge[1], (int)d->pjudge[2], (int)d->pjudge[3], (int)d->pjudge[4], (int)d->pjudge[5], (int)d->plive,
            d->live ? (long)d->live->admit_fail : -1L, d->live ? (int)d->live->ninterior : -1, d->live ? (long)d->live->dead : -1L,
            (int)out->g.reason, (int)out->g.code, (int)out->g.dead, (int)out->g.miss, (int)out->g.admit_fail, (int)out->g.interior, (int)out->g.k7,
            (int)out->first_reason, (int)out->retry_attempts, (int)out->retry_result,
            (superseded && *superseded) ? 1 : 0);                   /* always 0 in production: a superseded run returned before the print */
    tp3g_win_diag(d, f);
}

double tp3g_win_floor_x(void *vd, int *holder);
static int win_run(const tp3g_secin *in, const tp3g_k7row *tab, int ntab, tp3g_secws *w,
                   tp3g_seccap *cap, tp3g_k7pc *pc, int cap_pc, tp3g_win *d, const tp3g_sink *real,
                   tp3g_winres *out, winretry_run *retry, const int *superseded)
{
    tp3g_secin in2;
    tp3g_sink cs;
    int rc = 0, stop = 0;
    double (*clk)(void) = d ? d->clk : NULL;

    if (out) { memset((char *)out + offsetof(tp3g_winres, g), 0, sizeof(*out) - offsetof(tp3g_winres, g)); out->stop_c = -1; }    /* port 6b r2 + : zeroed; out->r by win_invalid / tp3g_run_section */
    if (!in || !out || !w || !cap || !d)
        return win_invalid(out);
    if (!tab || ntab < 1) return win_invalid(out);
    if (in->moving_suffix) {
        if (in->moving_suffix != 1) return win_invalid(out);
        if (WIN_INIT(d, tab, ntab, w, cap, pc, cap_pc, real, tab[RR_IDX(0, TP3G_DENSE_MASK)].s0) ||
            tp3g_ig_init_xva(&d->ig, tab, ntab, in->x0, in->v0, in->a0))
            return win_invalid(out);
    } else {
        if (WIN_INIT(d, tab, ntab, w, cap, pc, cap_pc, real, in->x0) ||
            tp3g_ig_init_x0(&d->ig, tab, ntab, in->x0))
            return win_invalid(out);
    }
    d->retry = retry;
    d->superseded = superseded;
    d->clk = clk;                                                   /* tp3g_win_init zeroed d: the caller's clock is put back */
    if (clk)
        d->t_start = clk();
    in2 = *in;
    in2.winfn = tp3g_win_head; in2.winfloor = tp3g_win_floor_x;
    in2.winctx = d;
    in2.winrows = tp3g_decl_n(in->period);                          /* W is the stream's declared N (item 6), not a literal */
    tp3g_cap_sink(&cs, cap);
    tp3g_cap_reset(cap);
    d->own = &out->r.st;
    d->live = &out->r.st;
    rc = tp3g_run_section(&in2, w, &cs, &out->r);
    if (rc != 0) {                                                  /* the section refused: whatever was released ends at its last stop */
        WIN_REFUSE(d, TP3G_WR_SECTION);
        stop = 1;
    } else if (out->r.stopped) {
        stop = 1;                                                   /* d->reason is the hook's */
    } else if (tp3g_win_final(d, &out->r, &out->g)) {
        stop = 1;                                                   /* d->reason is the final stage's */
    }
    if (superseded && *superseded) {
        /* No END or stop publication. The owner retains the checked incumbent. */
        d->superseded = NULL;
        out->rows = d->rows;
        out->windows = d->windows;
        return 1;
    }
    d->superseded = NULL;
    if (!stop) {
        out->completed = 1;
        out->code = out->r.code;
    } else {
        if (!retry)
            win_deliver_stop(d);
        out->stopped = 1;
        win_d8202(d, rc, out, superseded, TP3G_ERR);                  /* every word of the stop, then the terms of tp3g_win_diag; reads only */
        out->code = TP3G_SEC_STOPPED;
        out->r.code = TP3G_SEC_STOPPED;                             /* a stop is never 0 or 3 in the result either */
    }
    if (clk)
        d->t_end = clk();
    out->reason = d->reason;
    out->have_stop = d->have_stop;
    out->stop_c = d->have_stop ? d->stop_c : -1;
    out->windows = d->windows;
    out->rows = d->rows;
    out->pieces = d->pieces;
    out->nheads = d->nheads;
    out->pk7 = d->pk7;
    out->plive = d->plive;
    out->empty_last = d->empty_last;
    out->live_checks = d->live_checks;
    out->live_bad = d->live_bad;
    out->declared_n = (out->completed || d->have_stop) ? out->r.declared_n : 0;     /* a run that delivered nothing declares nothing */
    memcpy(out->pjudge, d->pjudge, sizeof(out->pjudge));
    d->retry = NULL;
    return 0;
}


int tp3g_run_windowed_wait(const tp3g_secin *in, const tp3g_k7row *tab, int ntab, tp3g_secws *w,
                           tp3g_seccap *cap, tp3g_k7pc *pc, int cap_pc, tp3g_win *d,
                           const tp3g_sink *real, tp3g_winres *out, const int *superseded)
{
    return win_run(in, tab, ntab, w, cap, pc, cap_pc, d, real, out, NULL, superseded);
}


/* un-gated by the notes: always compiled, so a refusal prints its terms without a build flag; nothing above this block depends on it.
 * After a run, the writer may call tp3g_win_diag to append the terms of the refusing window partial verdict to its END-DIAG.txt:
 * which term refused first in tp3g_win_verdict's order (live; K7 is no longer a refusing term, it is reported, so dw_term names k7 only in the TP3_MUTANT_K7_REFUSE_ON build; neither is the judge, so dw_term names judge only in the TP3_MUTANT_JUDGE_REFUSE_ON build; dw_judge_i stays the first period with a rest), every term's value, and the gate state the
 * terms were read from (the K7 scan state and, per rest period, the first counted run: its first sample index, its length in samples, its x).
 * It reads d only (the state is the refusing head's: the run stops there and the gate is fed no more). */
void tp3g_win_diag(const tp3g_win *d, FILE *f)
{
    const tp3g_ig *g;
    const char *term = "none";
    int i, fj = -1, live = 0;

    if (!d || !f)
        return;
    g = &d->ig;
    if (d->live)
        live = d->live->admit_fail || d->live->dead;
    {
        for (i = 0; i < TP3G_REST_NP; i++)
            if (d->pjudge[i]) {
                fj = i;
                break;
            }
        if (d->plive)
            term = "live";
    }
    fprintf(f, "dw_reason %d\ndw_term %s\ndw_judge_i %d\ndw_judge_P_us %.17g\ndw_win_start %ld\ndw_head %ld\ndw_nheads %ld\ndw_windows %ld\n",
            d->reason, term, fj, fj >= 0 ? tp3g_rest_P[fj] * 1e6 : 0.0, d->next_row, g->rows, d->nheads, d->windows);
    fprintf(f, "dw_pk7 %d\ndw_pjudge %d %d %d %d %d %d\ndw_plive %d\ndw_live_now %d\n", d->pk7, d->pjudge[0], d->pjudge[1], d->pjudge[2], d->pjudge[3],
            d->pjudge[4], d->pjudge[5], d->plive, live);
    if (d->live)
        fprintf(f, "dw_live_admit_fail %ld\ndw_live_ninterior %d\ndw_live_dead %ld\n", d->live->admit_fail, d->live->ninterior, d->live->dead);
    if (d->own)                                                     /* the pT tail steps of the run, probe-decided and blind (blind is 0: every tail row is probed) */
        fprintf(f, "dw_tail_probed %ld\ndw_tail_blind %ld\n", d->own->pn.tail_periods, d->own->pn.tail_blind);
    fprintf(f, "dw_ig_rows %ld\ndw_ig_fed_pieces %ld\ndw_ig_fin %d\ndw_k7_first_row %ld\n", g->rows, g->fed_pieces, g->fin, g->k7_first_row);
    fprintf(f, "dw_k7 seen %d nep %ld run %d runq %ld first_q0 %ld nk %ld ns %ld npc %ld sg %d prev %d x %.17g\n", g->k7.seen, g->k7.nep, g->k7.run,
            g->k7.runq, g->k7.first_q0, g->k7.nk, g->k7.ns, g->k7.npc, g->k7.sg, g->k7.prev, g->k7.x);
    fprintf(f, "dw_rs t %.17g x %.17g v %.17g a %.17g npc %ld L %.17g rest_v %.17g minticks %d excl %.17g\n", g->rs.t, g->rs.x, g->rs.v, g->rs.a, g->rs.npc,
            g->rs.L, (double)TP3G_REST_V, TP3G_REST_MINTICKS, (double)TP3G_REST_EXCL);
    for (i = 0; i < TP3G_REST_NP; i++) {
        const tp3g_rsp *p = &g->rs.p[i];

        fprintf(f, "dw_judge %d P_us %.17g nr %ld first_row %ld first_k %ld first_n %ld first_t %.17g first_x %.17g n_cnt %ld n_slow %ld n_env %ld "
                   "k %ld seen %d low %d lown %ld lowk %ld lowx0 %.17g lowxq %.17g first_pc %ld\n",
                i, tp3g_rest_P[i] * 1e6, p->nr, g->judge_first_row[i], p->first_k, p->first_n, (double)p->first_k * tp3g_rest_P[i], p->first_x, p->n_cnt,
                p->n_slow, p->n_env, p->k, p->seen, p->low, p->lown, p->lowk, p->lowx0, p->lowxq, g->rs.first[i]);
    }
    if (g->k7.ep_locked && g->k7.ep_n > 0)                          /* ( #4): an episode capture still held at the stop (a judge / live refusal, K7 is not one) prints from its onset q0 - 2; read only, not cleared */
        win_k7_ep_print(d, d->nheads > 0 ? (long)d->head_c[(d->nheads - 1) % TP3G_WIN_HEADS] : -1L, f);
}

/* the observers read the producer's job table, a ring of TP3G_ROWRING_N rows from now on; tail = the producer's floor (never backward) */
void tp3g_win_ring(void *vd, int tail)
{
    tp3g_win *d = vd;
    if (!d || !d->ig.k7.tab || tail < 0 || (uint64_t)tail < d->ig.k7.tail_row)
        return;
    d->ig.k7.tail_row = (uint64_t)tail;
    d->ig.k7.slot_mask = TP3G_RR_RING_MASK;
}
/* (R-A): the window gate's table grew in place to m rows (an open job): the observers keep their state and see the new rows */
int tp3g_win_grow(void *vd, int m)
{
    tp3g_win *d = vd;
    if (!d || !d->ig.k7.tab || m < d->ig.k7.ntab) {
        fprintf(TP3G_ERR, "tp3g_win.c:%d TP3_STOP win_grow rows %d below the observer's count %d\n", __LINE__, m, d && d->ig.k7.tab ? d->ig.k7.ntab : -1);
        return 1;
    }
    d->ig.k7.ntab = m;
    {
        const double k7x = fmin(d->ig.k7.xr[0], fmin(d->ig.k7.xr[1], d->ig.k7.xr[2]));

        const int rrc = tp3g_renv_append(d->ig.k7.tab, (int)d->ig.k7.tail_row, m, &d->ig.env, d->ig.k7.slot_mask, fmin(k7x, d->ig.rs.x));   /* 2 V5 */
        if (rrc) {
            fprintf(TP3G_ERR, "tp3g_win.c:%d TP3_STOP slow-row intervals rc %d tail %d head %d held %d built_to %d x %.9f\n", __LINE__, rrc, (int)d->ig.k7.tail_row, m, d->ig.env.n, d->ig.env.nt, fmin(k7x, d->ig.rs.x));
            return 1;
        }
    }
    d->ig.rs.L = d->ig.k7.tab[RR_IDX(m - 1, d->ig.k7.slot_mask)].s1;
    return 0;
}

/* the lowest position an observer of this window still holds: the three K7 samples (0 until taken: conservative) and the rest observer's sample */
double tp3g_win_floor_x(void *vd, int *holder)
{
    const tp3g_win *d = vd;
    double k7, rs;

    if (!d) { *holder = 0; return 0.0; }
    k7 = fmin(d->ig.k7.xr[0], fmin(d->ig.k7.xr[1], d->ig.k7.xr[2]));
    rs = d->ig.rs.x;
    *holder = k7 <= rs ? 1 : 2;
    return fmin(k7, rs);
}
