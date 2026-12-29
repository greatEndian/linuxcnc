/* tp3g_igate.h: port item 5a, line B. The rest gate as a left-to-right scan: tp3g_section_gate's stream terms (K7 and the judge at the six periods) computed from the pieces as the generator
 * publishes them, so a window's verdict is available when the window is released and no whole-section array is held. The event terms (code, dead, miss, admit_fail, interior) come from the generator's
 * own result as in tp3g_section_gate. The verdict after tp3g_ig_finish equals tp3g_section_gate's on the same pieces (the 5a test: 145 sections, windows of 1, 24 and uneven sizes). nRT only; nothing allocates. */
#ifndef TP3G_IGATE_H
#define TP3G_IGATE_H
#include "tp3g_section.h"

typedef struct {
    tp3g_k7s k7;
    tp3g_renv env;                                                  /* the table's forced intervals (tp3g_rest.h); rs.env points here: a copy of the struct must re-point it */
    tp3g_rs rs;
    long rows, fed_pieces, k7_first_row, judge_first_row[TP3G_REST_NP];     /* rows fed; the row (of the feed call) in which each term first became nonzero (-1: not yet) */
    int fin;
} tp3g_ig;

/* the table: the ORIGINAL rows as tp3g_section_gate takes them (sorted by s0; each finite, s1 > s0, V / A / J > 0). 0, or TP3G_GATE_INVALID */
int tp3g_ig_init_x0(tp3g_ig *g, const tp3g_k7row *tab, int ntab, double x0);   /* the same gate with its K7 and rest observers started at the absolute origin x0; x0 = +0.0 is tp3g_ig_init */
/* the pieces of the steps published since the last call (pieces of one or more rows), `row` = the index of the last row they belong to. 0, or TP3G_GATE_INVALID */
/* Canonical table retained; reconstruction starts at the exact moving state. */
int tp3g_ig_init_xva(tp3g_ig *g, const tp3g_k7row *tab, int ntab, double x0, double v0, double a0);
int tp3g_ig_feed(tp3g_ig *g, const tp3g_k7pc *pc, int npc, long row);
/* the stream terms so far, before the end of the section: *k7 the episodes seen (an episode exists), judge[i] the rests of period i counted so far (a run still open is not counted; it may count later). Never lower later. */
void tp3g_ig_peek(const tp3g_ig *g, int *k7, int judge[TP3G_REST_NP]);
/* the end of the section's pieces: the closing samples; then the verdict with the generator's result r (the same reason order as tp3g_section_gate). 0, or TP3G_GATE_INVALID */
int tp3g_ig_finish(tp3g_ig *g, const tp3g_secres *r, tp3g_gterm *t);

#endif
