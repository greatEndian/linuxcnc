/* tp3g_k7.h:  chunk S1.5c (P53k), line B. The native K7 episode term: the count of jerk-sign episodes that
 * q0_rest_guard.py:34 and admit_rest_safe_k2.py:41 read as len(m['ep']) from feasibility/audit.py instrument (29-35) -> K7/k7jerk.py
 * analyse (130-144). Only the chain to `eps` is ported: s1lib.py stream_ticks_time (E8, :269-300), jerk3 (156-158), jerk_local
 * (161-162, Tab.jmin :34-44), k7jerk.py episodes (29-54). rev / measures / ep_detail / piece_alt / fb feed reports, not the term:
 * NOT ported (none of them can raise on an input that passes the checks below; S1.5c NOTICE, C2).
 * Inputs and their refusal sites: audit.py stream (16-28) with s1lib.py parse_piece (107-111), k7jerk.py load_sec_table (117-127),
 * audit.py instrument's table checks (31-34). Every refusal names one site (C7 / C11). Exact arithmetic: tp3g_q (dyadic, 4,096 bits);
 * E8's values scaled to dyadics: V = 10^6 v, A = 10^3 a, T0 = 10^3 t0, H = 10^3 h (TG: 1), D = nk - T0. Nothing allocates. */
#ifndef TP3G_K7_H
#define TP3G_K7_H
#include <stddef.h>
#include <stdint.h>
#include "tp3g_q.h"
#include "tp3g_rowring.h"
#define TP3G_K7_THR 3e-3                /* k7jerk.py:22 THR */
#define TP3G_K7_RUN 3                   /* k7jerk.py:49 r - q + 1 >= 3 */
#define TP3G_K7_EPS 1e-9                /* s1lib.py:13 EPS */
#define TP3G_K7_REFUSED (-3)
#define TP3G_K7_PRE 6                   /* ( Option C): the pre-onset ring, in samples. The run is known to be an episode only at its 3rd flip, sample q0 + 3 (q0 = runq - 1); the report starts at q0 - 2, so q0 - 2 .. q0 + 3 = 6 samples (the brief's 4 cannot hold q0 - 2) */
#define TP3G_K7_EP_CAP 24               /* samples kept of one episode, q0 - 2 .. q0 + 21: the onset, the flip run and the recovery, never overwritten by later rows */

enum {
    TP3G_K7S_NONE = 0,
    TP3G_K7S_TEXT,          /* C only: a byte the reader does not take (NUL, non-ASCII): stricter than Python's text decoding */
    TP3G_K7S_TRUNC,         /* audit.py:20 len(fields) < 3 */
    TP3G_K7S_INT,           /* audit.py:21 int */
    TP3G_K7S_POP_IDX,       /* audit.py:22 idx != len(steps) */
    TP3G_K7S_POP_N,         /* audit.py:22 n < 1 */
    TP3G_K7S_POP_LEN,       /* audit.py:22 len(fields) != 2 + n */
    TP3G_K7S_PIECE_SPLIT,   /* s1lib.py:109 a, b = tok.split(":") (not exactly two parts) */
    TP3G_K7S_PIECE_FLOAT,   /* s1lib.py:110 / :111 float */
    TP3G_K7S_PIECE_FRAC,    /* s1lib.py:110 / :111 Fraction(nan / inf) */
    TP3G_K7S_PIECE_H,       /* audit.py:24 h <= 0 (its isfinite clauses are unreachable after Fraction: NOT SHOWN) */
    TP3G_K7S_OFFGRID,       /* audit.py:25 abs(sum(float(h)) - .001) > 1e-12 */
    TP3G_K7S_EMPTY,         /* audit.py:27 empty stream */
    TP3G_K7S_TAB_FLOAT,     /* k7jerk.py:125 float */
    TP3G_K7S_TAB_EMPTY,     /* audit.py:31 empty table */
    TP3G_K7S_TAB_NF,        /* audit.py:33 not all finite */
    TP3G_K7S_TAB_ORDER,     /* audit.py:33 s1 <= s0 */
    TP3G_K7S_TAB_POS,       /* audit.py:33 min(V, A, J) <= 0 */
    TP3G_K7S_CAP            /* C only: a caller's buffer is too small */
};

typedef struct { int site; long line; } tp3g_k7err;              /* line: 1-based input line (0: none) */
typedef struct { double j, h; int tg; } tp3g_k7pc;                /* h: the token's double, or 0.001 with tg = 1 (TG = 1/1000 exact) */
typedef struct { double s0, s1, V, A, J; } tp3g_k7row;

/* the caller's buffers: samples nv / xs (cap_s), jerk samples js / Js / ks (cap_s too), episodes (cap_ep pairs) */
typedef struct {
    int64_t *nv;
    double *xs, *js, *Js;
    int *ks, *ep;           /* ep: 2 ints per episode (q0, q1) */
    int cap_s, cap_ep;
} tp3g_k7ws;
typedef struct { int ns, nj, ties, nep; double tend; } tp3g_k7res;

/* audit.stream's text: pieces in pc[0..*npc-1], step k's pieces from off[k] to off[k + 1] (off has *nsteps + 1 entries) */
/* load_sec_table's text + instrument's table checks; rows sorted by s0, stable (scr: cap rows of scratch) */
/* E8 -> jerk3 -> jerk_local -> episodes on parsed inputs (the table from tp3g_k7_parse_table). 0, TP3G_K7_REFUSED (CAP) or
 * TP3G_Q_INVALID (an exact value beyond 4,095 bits, a double outside the normal range, |nv| >= 2^60) */

/* parts, visible to the test: q = V + A D + j D^2 / 2 (E8's 10^6 vt); Tab.jmin; episodes (into ws->ks / ws->ep) */
int tp3g_k7_qval(tp3g_qc *c, tp3g_dy *q, const tp3g_dy *V, const tp3g_dy *A, const tp3g_dy *j, const tp3g_dy *D);
int tp3g_k7_jmin(const tp3g_k7row *tab, int first, int n, double xa, double xb, double *m, uint64_t slot_mask);   /* 1: found, 0: None */

/* port item 5a: the incremental K7 term. State: the exact end state of the pieces fed (V, A in E8's scaled dyadics, T0), the position x, the next tick nk, the last three samples, the sticky jerk sign (sg) and the one before it (prev),
 * the current flip run, the episodes closed (nep) and seen (an episode exists: a run reached TP3G_K7_RUN flips; it is counted in nep when the run ends or the list ends). */
typedef struct {
    tp3g_dy V, A, T0;
    double x, xr[3];
    int64_t nvr[3];
    long nk, ns, nep, npc;
    int sg, prev, run, seen, ntab; uint64_t tail_row, slot_mask;   /* the borrowed table is the view [tail_row, ntab), read through slot_mask */
    long runq, first_q0;       /* the jerk index where the current flip run began; the first episode's first sample index (-1 before it exists) */
    /*  ( Option C, order ): K7 is REPORTED, not refused; the onset-preserving capture. Written by k7s_sample (scalar stores, no allocation, zeroed by tp3g_k7s_init's memset), read by tp3g_win.c only.
     * cur_j = the jerk of the piece in effect at the newest tick (tp3g_k7s_feed stores it before each sample; 0 for the closing sample at rest). pre ring: the last TP3G_K7_PRE samples (always written,
     * so a later episode finds its own q0 - 2 too); pn = samples written, ph = the slot the next one goes to. Episode capture ep_*: set when a flip run reaches TP3G_K7_RUN (ep_locked 1), filled with the
     * ring samples from q0 - 2 (from q 0 when q0 < 2) and then with every following sample until ep_n == TP3G_K7_EP_CAP; the peaks go on to the end of the episode. ep_seen = episodes captured (locked), ep_reported =
     * episodes reported and cleared by tp3g_k7s_ep_clear, ep_more = episodes whose onset fell inside a capture still held (their samples are in it when within TP3G_K7_EP_CAP, else counted only) */
    double cur_j;
    long pn, ph;
    long pq[TP3G_K7_PRE];
    double pjs[TP3G_K7_PRE], pJq[TP3G_K7_PRE], pj[TP3G_K7_PRE], px[TP3G_K7_PRE];
    int psg[TP3G_K7_PRE];
    int ep_locked, ep_n;
    long ep_q0, ep_q1, ep_runq, ep_flips, ep_seen, ep_reported, ep_more;
    long ep_q[TP3G_K7_EP_CAP];
    double ep_js[TP3G_K7_EP_CAP], ep_Jq[TP3G_K7_EP_CAP], ep_j[TP3G_K7_EP_CAP], ep_x[TP3G_K7_EP_CAP];
    int ep_sg[TP3G_K7_EP_CAP];
    double ep_peak_js, ep_peak_j, ep_peak_pct;
    const tp3g_k7row *tab;
} tp3g_k7s;
int tp3g_k7s_init(tp3g_k7s *g, const tp3g_k7row *tab, int ntab);
int tp3g_k7s_init_x0(tp3g_k7s *g, const tp3g_k7row *tab, int ntab, double x0);  /* the same, the reconstructed position starts at the absolute origin x0 (finite); x0 = +0.0 is tp3g_k7s_init */
int tp3g_k7s_init_xva(tp3g_k7s *g, const tp3g_k7row *tab, int ntab, double x0, double v0, double a0);
int tp3g_k7s_feed(tp3g_k7s *g, const tp3g_k7pc *pc, int npc);     /* 0, or TP3G_Q_INVALID (an exact value beyond 4,095 bits, a double outside the normal range) */
int tp3g_k7s_finish(tp3g_k7s *g, int *term);                       /* the term of the whole list (len(eps)); after it the state is spent */
/* the episode capture was reported (printed) by the caller: clear it, so the next distinct episode of the section is captured from its own q0 - 2; the ring and every other state stay */
void tp3g_k7s_ep_clear(tp3g_k7s *g);
#endif
