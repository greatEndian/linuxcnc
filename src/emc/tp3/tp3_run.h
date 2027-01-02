/********************************************************************
* Description: tp3_run.h
*   Short lines as one curve (planner process only, never realtime).
*
*   A CAM system writes a smooth path as many short lines. Rounded one by
*   one, a corner can be no larger than half of the shorter line, and the
*   tool slows down at every point. A run of such lines is replaced by one
*   curve inside the tolerance (G64 P, for the turning axes E), as the
*   controls for mould making do it: every point of the curve is an average
*   of the path around it, with weights that leave every parabola as it is,
*   so a bend is not pulled inwards. What is averaged is the smooth curve
*   through the programmed points where the lines can be its chords, and the
*   lines themselves elsewhere. The average is as wide as the feed needs and
*   no wider than the tolerance allows. Between its places the curve is then
*   made faster inside the tolerance, where its bends hold the speed.
*
*   Only the lines decide, never the time at which they arrive: a piece is
*   handed out when every line it depends on is known.
*
*   Idea of one curve over short lines: Luca Toniolo's tpnext-chain; the
*   average over many points: the surface functions of industrial controls.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TP3_RUN_H
#define TP3_RUN_H

#include <stdint.h>
#include "tpn_geom.h"

#define TP3_RUN_LINES 1024      /* lines held at most */
#define TP3_RUN_SIDE 96         /* points the average looks at to one side at most */
#define TP3_RUN_NARROW 16       /* places between the points where it had to be narrower */
#define TP3_RUN_VIEW 4          /* pieces that are made faster together. More of them bring next to nothing (desk model: 3 to 8 within 3 % of the time), and the start of the curve waits for them */

typedef struct {                /* how fast a line may go */
    double feed;                /* along its way: its feed as programmed, */
    double want;                /* and the highest speed it may be wanted for, its feed with the highest feed override; both no faster than its own limit */
    double prog, top;           /* the two for what the program's F counts, across lines (tp3_rprime_feed); HUGE_VAL = no such rule, or all is 1 */
    int grp;                    /* F counts 0 X Y Z, 1 U V W, 2 A B C; */
    int all;                    /* 1 = that is all of the way */
} tp3_rfeed;

typedef struct {
    double s, L;                /* where the line begins along the run, its length */
    tp3_rfeed f;
    tpn_vec p, t;               /* its start, its direction per unit of way */
    tpn_vec k;                  /* bend of the flat arc that stands for it, 0 = the line itself */
    tpn_vec r;                  /* what is left of the corner at its end */
    double a;                   /* half width of the average at the point at its end; below 0: not known yet */
    /* a point that waits for lines goes on where it stopped: widest
       width found inside (0 = none), finer step (0 = full steps) */
    double inside, step;
} tp3_rline;

typedef struct {                /* a place of the curve: point, direction and bend, half width of the average there */
    double s, h;
    tpn_vec p, t, k;
} tp3_rknot;

typedef struct {
    tp3_rline q[TP3_RUN_LINES]; /* a ring; lines are counted from 0 = the first of the run */
    unsigned lo, n;             /* the oldest line still held, the number of lines so far */
    double end;                 /* where the run ends; HUGE_VAL: not known yet */
    double first;               /* the length of its first line */
    tpn_vec w;                  /* 1 / tolerance of every axis */
    tpn_axlim ax;
    double reach;               /* the widest average there is */
    tp3_rknot at;               /* the place up to which the curve is out */
    tp3_rknot raw;              /* the place up to which the average is laid */
    tp3_rknot pl[TP3_RUN_VIEW + 1];     /* the places between them, both with them: pl[0] = at, pl[npl] = raw */
    int npl, give;              /* npl below 0: nothing is laid yet; so many pieces can go out as they are */
    struct { double s, a; } nar[TP3_RUN_NARROW];
    int nnar;
} tp3_run;

typedef struct {                /* one piece: from s0 to s1 along the run */
    double s0, s1;
    tpn_blend b;                /* degree 5, sigma = s - s0 */
    unsigned first;             /* the line at s0 */
    int nend;                   /* lines first .. first + nend - 1 end inside the piece, at end[] (from s0) */
    double off;                 /* its largest distance from the lines, in tolerances (bound) */
    double end[32];             /* TP3_PIECE_MIDS */
} tp3_rpiece;

typedef struct { unsigned long runs, lines, pieces, halved, narrowed, tries, failed, windows, faster; double off; } tp3_run_stats_t;
extern tp3_run_stats_t tp3_run_stats;

/* begin a run at the point p, along t (per unit of way), L to the first programmed point; w: 1 / tolerance per axis; reach: mm */
void tp3_run_begin(tp3_run *r, const tpn_vec *p, const tpn_vec *t, double L, const tp3_rfeed *f, const tpn_vec *w, const tpn_axlim *ax, double reach);
/* the next line. 0, or -1: no room, the run has to be ended first */
int tp3_run_add(tp3_run *r, const tpn_vec *p, const tpn_vec *t, double L, const tp3_rfeed *f);
/* nothing follows: the run ends on its last line, `on` behind its start */
void tp3_run_end(tp3_run *r, double on);
/* the next piece: 1 = *o is one, 0 = more lines are needed (or the run is out to its end), -1 = there is none (counted; a fault of this file) */
int tp3_run_next(tp3_run *r, tp3_rpiece *o);
/* 1 = the curve is out to the end of the run */
int tp3_run_out(const tp3_run *r);

#endif
