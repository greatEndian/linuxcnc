/* tp3g_win.h: port item 5c-1, line B: the window-release driver. A section runs with tp3g_secin.winfn = tp3g_win_head; at the head of the first loop iteration at or after every
 * W-th row (W = the stream's declared N, tp3g_decl_n(period)) the driver feeds the rows written since the last head to the 5a incremental gate (ONE feed per window, no copy) and takes the
 * partial verdict (tp3g_ig_peek: a counted refusal is final; OK is provisional). OK: the window's rows are released (replayed in write order to the real sink) and the head's stored stop (the
 * section wrapper's held branch / ck row) is remembered. A refusal (or a capture that is full, a head without its held stop, a window that is not rows next_row .. c - 1, a gate refusal) ends the
 * run: the rows of the refused window are never released and the stream ends with the remembered stored stop of the LAST released head (res.code TP3G_SEC_STOPPED): a stop the generator proved,
 * not a landing. At the section's end the last partial window and the landing rows are fed and the whole verdict (tp3g_ig_finish, equal to tp3g_section_gate by the 5a test) is taken BEFORE they
 * are released; a refusal there stops at the last released head's stop as well. The gate judges the stream pieces only (as the admission gate does): the stored stops are the generator's proved
 * stops and the checker's G-STOP / G-END reading, not a term of this gate. nRT only; nothing allocates (the caller owns every array). */
#ifndef TP3G_WIN_H
#define TP3G_WIN_H
#include "tp3g_igate.h"
#include <stdio.h>

enum { TP3G_WIN_NONE, TP3G_WR_WINDOW, TP3G_WR_FINAL, TP3G_WR_FULL, TP3G_WR_NOSTOP, TP3G_WR_PIECES, TP3G_WR_SECTION };   /* why a run stopped: a window's partial verdict, the final verdict, the capture full, no held stop at the head, rows that are not the window or an unusable piece, the section itself refused */
enum { TP3G_RETRY_NONE, TP3G_RETRY_MATCHED, TP3G_RETRY_HISTORY,
       TP3G_RETRY_PREFIX, TP3G_RETRY_RESERVE, TP3G_RETRY_REFUSED,
       TP3G_RETRY_CKSTATE };                                        /* the second pass holds a different ck row at the cut */
struct tp3g_winretry_run;
#define TP3G_WIN_HEADS 8192                                         /* window heads recorded (the count goes on beyond it) */

typedef struct {
    const tp3g_secws *w;                                            /* the section's work space: the wrapper's held branch / ck row */
    tp3g_seccap *cap;                                               /* the window's capture (the caller's arrays) */
    const tp3g_sink *real;                                          /* where released rows go */
    tp3g_k7pc *pc;                                                  /* the gate's pieces of one window (the caller's array of cap_pc) */
    int cap_pc;
    tp3g_ig ig;                                                     /* the real gate: fed once per window, never copied */
    const tp3g_s7res *own;                                          /* the run's own stream result (&out->r.st), set by tp3g_run_windowed apart from live: every head checks live == own */
    long live_checks, live_bad;                                     /* heads that checked it, heads that found live != own (own set) */
    const tp3g_s7res *live;                                         /* the running section's stream result (r->st): its admit_fail, ninterior and dead counters only grow, so a nonzero one at a head refuses the window (the whole gate refuses on them at the end); NULL = not read (unit tests) */
    long next_row;                                                  /* the first stream row of the window being captured */
    int reason;                                                     /* TP3G_WR_*: nonzero after the first refusal */
    int site;                                                       /* the source line of tp3g_win.c that set reason (WIN_REFUSE); 0 = none yet; zeroed by the memset to stop_tok */
    int empty_last;                                                 /* 1 = the final stage had no stream row left to feed (the last head fell on the rest row, no creep landing) */
    int pk7, pjudge[TP3G_REST_NP], plive;                           /* the partial terms of the refusing window (plive: a live counter admit_fail / ninterior / dead was nonzero at its head) */
    long windows, rows, pieces;                                     /* windows released, stream rows released, pieces fed to the gate */
    long nheads, head_c[TP3G_WIN_HEADS];                            /* the head rows the hook was called at */
    double (*clk)(void);                                            /* optional (tests): a clock in seconds; when set, head_t[i] is its reading at head i and t_start / t_end at the run's start / end (the time of a window includes the generator, the gate feed and the release) */
    double head_t[TP3G_WIN_HEADS], t_start, t_end;
    int have_stop;                                                  /* the stored stop of the last released head, as the wrapper held it */
    long stop_c, stop_cc, stop_cnt, stop_cruns, stop_cticks;
    int stop_bn, stop_clatch;
    double stop_bw[3], stop_cw[3], stop_cdist;
    char stop_cpub[16], stop_ckind[16];
    tp3g_tok stop_tok[TP3G_S7_TOK];
    struct tp3g_winretry_run *retry;
    const int *superseded; /* producer sets this from its sink after a whole batch */
} tp3g_win;

typedef struct {
    tp3g_secres r;                                                  /* the section's result; r.code is TP3G_SEC_STOPPED whenever the run stopped (every cause), so no consumer reads a stop as 0 or 3 */
    tp3g_gterm g;                                                   /* the final verdict when it was taken (completed or reason FINAL), else all 0 */
    int code, reason, completed, stopped, have_stop;                /* code: r.code, or TP3G_SEC_STOPPED; completed 1 = every window and the final verdict OK and the whole run released */
    long stop_c, windows, rows, pieces, nheads;                     /* the row of the stop delivered (-1: none: nothing released, nothing delivered) */
    int pk7, pjudge[TP3G_REST_NP], plive, empty_last;
    long live_checks, live_bad;                                     /* every head's check of live == the run's own stream result */
    int declared_n;                                                 /* port item 6b: the stream's declared N (r.declared_n) when rows were delivered (completed, or stopped after a release), else 0 */
    int retry_attempts, retry_result, first_reason;
} tp3g_winres;

typedef struct {
    tp3g_win *second;                                                /* separate from the first: retains the first held stop until new motion is released */
    tp3g_winres *result;                                             /* separate from the caller's final result */
    tp3g_seccap *prefix;                                             /* caller-owned committed stream / branch / ck storage (ev, s, b, k, tok; cap_k >= 1) */
    int (*reserve)(void *ctx, long released_rows);                   /* live nRT reserve may cover the retry's next validation/release */
    void *ctx;
} tp3g_winretry;

/* d zeroed and the gate set up on the ORIGINAL table rows (as tp3g_ig_init). 0, or TP3G_GATE_INVALID */
/* the same set-up with the gate in the absolute domain at the exact origin x0 (tp3g_ig_init_x0); defined in the WIN_RETRY build only (the production flags) */
int tp3g_win_init_x0(tp3g_win *d, const tp3g_k7row *tab, int ntab, const tp3g_secws *w, tp3g_seccap *cap, tp3g_k7pc *pc, int cap_pc, const tp3g_sink *real, double x0);
/* the partial verdict of a window: 1 = refuse. The K7 episodes seen, a rest counted in any of the six periods, and the live counters admit_fail / ninterior / dead (the terms of tp3g_section_gate that are knowable before the section ends; code and landing_miss exist only at the end and are judged there). Exported so that every arm has a unit row */
int tp3g_win_verdict(const tp3g_win *d, int k7, const int judge[TP3G_REST_NP]);
/* the section's last window and the landing: feed (nothing to feed is fine), the whole verdict, release. 0 = completed (rows released), 1 = stopped (d->reason: FULL / PIECES / FINAL; nothing of the last window released). Exported for its unit rows */
int tp3g_win_final(tp3g_win *d, tp3g_secres *r, tp3g_gterm *g);
/* the rows the capture holds (next_row .. next_row + ns - 1) are exactly the rows up to the section's total: 1 = yes. Checked on the completed path only (a dead section has no total) */
int tp3g_win_rows_ok(const tp3g_win *d, long n_total);
/* the winfn: 0 = continue, 1 = stop (d->reason says why). Exported for the unit tests of its fail-closed branches */
int tp3g_win_head(void *ctx, long c);

/* the refusing window's partial terms and the gate state they were read from, as text lines on f; reads d only (always compiled; no TP3G_DIAG_WIN flag) */
void tp3g_win_diag(const tp3g_win *d, FILE *f);

/* Return 1 when the publisher has replaced this WAIT generation. No stop is delivered. */
int tp3g_run_windowed_wait(const tp3g_secin *in, const tp3g_k7row *tab, int ntab, tp3g_secws *w,
                           tp3g_seccap *cap, tp3g_k7pc *pc, int cap_pc, tp3g_win *d,
                           const tp3g_sink *real, tp3g_winres *out, const int *superseded);


#endif
