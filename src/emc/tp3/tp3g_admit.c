/* tp3g_admit.c: , chunk S1.5b (PORT-MAP.r3 P51 the rest gate, P53 / P53r the bounded retry.5b.md r2 s.1).
 * tp3g_section_gate = q0_rest_guard.py:19-34 on one finished section (every term computed, no short cut). tp3g_section_admit = pass 1
 * (as the driver runs it), the gate, and on FAIL with the ceiling on one more pass with the ceiling off and the same input
 * (IMPLEMENTATION.md:30-40); only the admitted pass's rows reach the caller's sink. nRT only; nothing allocates. */
#include <math.h>
#include <string.h>
#include "tp3g_section.h"

#define H_GRID 0.001                   /* TG = 1/1000: a short token's h (s1lib.py:13) */


/* ---- the capture sink: every row of one pass, in order; a row that does not fit sets cap->full and nothing more is kept */
static void cap_reset(tp3g_seccap *c)
{
    c->nev = c->ns = c->nb = c->nk = c->ncl = c->ntok = 0;
    c->full = 0;
}

static int cap_room(tp3g_seccap *c, int kind, int ntok)
{
    int ok = 0;

    if (c->full || ntok < 0 || c->nev >= c->cap_ev || ntok > c->cap_tok - c->ntok) {
        c->full = 1;
        return 0;
    }
    switch (kind) {
    case 0: ok = c->ns < c->cap_s; break;
    case 1: ok = c->nb < c->cap_b; break;
    case 2: ok = c->nk < c->cap_k; break;
    default: ok = c->ncl < c->cap_c; break;
    }
    if (!ok)
        c->full = 1;
    return ok;
}

static void cap_str(char *d, const char *s)
{
    int i = 0;

    if (s)
        for (; i < 15 && s[i]; i++)
            d[i] = s[i];
    for (; i < 16; i++)
        d[i] = '\0';
}

static void cp_stream(void *ctx, long c, const tp3g_tok *t, int n)
{
    tp3g_seccap *cp = ctx;

    if (!cap_room(cp, 0, n))
        return;
    if (n > 0)
        memcpy(cp->tok + cp->ntok, t, (size_t)n * sizeof(tp3g_tok));
    cp->s[cp->ns].c = c;
    cp->s[cp->ns].off = cp->ntok;
    cp->s[cp->ns].n = n;
    cp->ev[cp->nev].kind = 0;
    cp->ev[cp->nev].i = cp->ns;
    cp->nev++;
    cp->ns++;
    cp->ntok += n;
}

static void cp_branch(void *ctx, long c, double x, double v, double a, const tp3g_tok *t, int n)
{
    tp3g_seccap *cp = ctx;

    if (!cap_room(cp, 1, n))
        return;
    if (n > 0)
        memcpy(cp->tok + cp->ntok, t, (size_t)n * sizeof(tp3g_tok));
    cp->b[cp->nb].c = c;
    cp->b[cp->nb].x = x;
    cp->b[cp->nb].v = v;
    cp->b[cp->nb].a = a;
    cp->b[cp->nb].off = cp->ntok;
    cp->b[cp->nb].n = n;
    cp->ev[cp->nev].kind = 1;
    cp->ev[cp->nev].i = cp->nb;
    cp->nev++;
    cp->nb++;
    cp->ntok += n;
}

static void cp_ck(void *ctx, long c, double x, double v, double a, double dist, long nt, const char *pub, long runs, long ticks, int latch,
                  const char *kind)
{
    tp3g_seccap *cp = ctx;
    tp3g_capk *k = NULL;

    if (!cap_room(cp, 2, 0))
        return;
    k = &cp->k[cp->nk];
    k->c = c;
    k->x = x;
    k->v = v;
    k->a = a;
    k->dist = dist;
    k->nt = nt;
    k->runs = runs;
    k->ticks = ticks;
    k->latch = latch;
    cap_str(k->pub, pub);
    cap_str(k->kind, kind);
    cp->ev[cp->nev].kind = 2;
    cp->ev[cp->nev].i = cp->nk;
    cp->nev++;
    cp->nk++;
}

static void cp_ceil(void *ctx, const tp3g_ceilrow *row)
{
    tp3g_seccap *cp = ctx;

    if (!cap_room(cp, 3, 0))
        return;
    cp->cl[cp->ncl] = *row;
    cp->ev[cp->nev].kind = 3;
    cp->ev[cp->nev].i = cp->ncl;
    cp->nev++;
    cp->ncl++;
}


static void replay(const tp3g_seccap *c, const tp3g_sink *sk)
{
    int e = 0;
    const tp3g_caps *s = NULL;
    const tp3g_capb *b = NULL;
    const tp3g_capk *k = NULL;

    for (e = 0; e < c->nev; e++) {
        switch (c->ev[e].kind) {
        case 0:
            s = &c->s[c->ev[e].i];
            sk->stream(sk->ctx, s->c, c->tok + s->off, s->n);
            break;
        case 1:
            b = &c->b[c->ev[e].i];
            sk->branch(sk->ctx, b->c, b->x, b->v, b->a, c->tok + b->off, b->n);
            break;
        case 2:
            k = &c->k[c->ev[e].i];
            sk->ck(sk->ctx, k->c, k->x, k->v, k->a, k->dist, k->nt, k->pub, k->runs, k->ticks, k->latch, k->kind);
            break;
        default:
            if (sk->ceil)
                sk->ceil(sk->ctx, &c->cl[c->ev[e].i]);
            break;
        }
    }
}


/* ---- port item 5c-1: the capture helpers the window driver (tp3g_win.c) shares with the admission driver above; the admission code itself is unchanged */
void tp3g_cap_reset(tp3g_seccap *c)
{
    cap_reset(c);
}

void tp3g_cap_sink(tp3g_sink *cs, tp3g_seccap *cap)
{
    memset(cs, 0, sizeof(*cs));
    cs->ctx = cap;
    cs->stream = cp_stream;
    cs->branch = cp_branch;
    cs->ck = cp_ck;
    cs->ceil = cp_ceil;
}

void tp3g_cap_replay(const tp3g_seccap *c, const tp3g_sink *sk)
{
    replay(c, sk);
}

/* build_pieces for the stream rows first_row .. first_row + ns - 1 of a window's capture (ns may be 0: no pieces). 0, or -1 (the rows are not first_row ... in order, an empty step, a bad piece, an off-grid step, cap_pc too small) */
int tp3g_cap_pieces(const tp3g_seccap *c, long first_row, tp3g_k7pc *pc, int cap_pc, int *npc)
{
    double sum = 0.0;
    int i = 0, k = 0, np = 0;
    const tp3g_tok *t = NULL;

    *npc = 0;
    for (i = 0; i < c->ns; i++) {
        if (c->s[i].c != first_row + (long)i || c->s[i].n < 1 || c->s[i].n > cap_pc - np)
            return -1;
        sum = 0.0;
        for (k = 0; k < c->s[i].n; k++) {
            t = &c->tok[c->s[i].off + k];
            pc[np].j = t->j;
            pc[np].h = t->lng ? t->h : H_GRID;
            pc[np].tg = t->lng ? 0 : 1;
            if (!isfinite(pc[np].j) || !isfinite(pc[np].h) || !(pc[np].h > 0.0))
                return -1;
            sum += pc[np].h;
            np++;
        }
        if (fabs(sum - .001) > 1e-12)
            return -1;
    }
    *npc = np;
    return 0;
}
