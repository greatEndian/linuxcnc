/********************************************************************
* Description: tp3_kins.h
*   What the joints of a machine allow along a piece of path (planner
*   process only, never realtime).
*
*   Where every joint is one axis, the axis limits say it all. On any
*   other machine (CoreXY, a trunnion, a head, a rotary table with one
*   slide) a joint moves as the kinematics make it move. LinuxCNC's own
*   userspace library is asked (include/kinematics_user.h, since
*   September 2026): the joints and their rates per axis at a pose, on
*   the module the machine runs, with its pins and its tool.
*   Realtime decides whether there is anything to look at (kins_check in
*   tp3mod.c); how many joints, their limits and the kinematics type
*   come from there, on pins of tp3mod.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TP3_KINS_H
#define TP3_KINS_H

#include <stdio.h>
#include "tpn_geom.h"

/* open the library on the module that runs: its name from [KINS]KINEMATICS in the machine file ini, and only if HAL has it loaded; its arguments as it was loaded with. line: takes a line for the log.
 * n: how many joints it has. 0, or -1: not possible, *why says it */
int tp3_kins_open(const char *ini, int n, int comp_id, const char *name, const char **why, void (*line)(const char *, ...));
/* for a new configuration, the machine stands: the kinematics type, the limits of the joints, where they are, the pins of the module. 0, or -1 with *why. cycle_time: of the servo thread, s */
int tp3_kins_take(double cycle_time, const char **why);
/* 1 = a pin of the module has another value than the one taken (a pivot point set by the program): take again before the next move */
int tp3_kins_changed(void);
/* how fast every joint moves per unit of path, and how that changes, on the whole move g, or on the part of the blend b between tau = t0 and t1; top: the highest speed it may get.
 * 0, or -1: the kinematics have no answer somewhere on it, or a joint would have to jump */
int tp3_kins_bounds_move(const tpn_geom *g, double top, tpn_jb *jb);
/* the same on the part of a LINE between u0 and u1. Asked after tp3_kins_bounds_move on the whole line; u0 = 0 or the end u1 of a part asked before on it, where the inverse then starts. It stands afterwards where it stood before the call */
int tp3_kins_bounds_part(const tpn_geom *g, double u0, double u1, double top, tpn_jb *jb);
/* for the report: a line was cut into np parts with sets of their own */
void tp3_kins_cut(int np);
int tp3_kins_bounds_blend(const tpn_blend *b, int deg, double t0, double t1, double top, tpn_jb *jb);
/* lower *lim to what the joints allow on it; vwant: the feed it is wanted for */
void tp3_kins_lower(const tpn_jb *jb, double vwant, tpn_lim *lim);
/* as tp3_lim_split, for the axes (G, G1, G2) and the joints together */
int tp3_kins_split(const tpn_axlim *ax, const tpn_vec *G, const tpn_vec *G1, const tpn_vec *G2, const tpn_jb *jb, double V, double dv, tpn_lim *l);
void tp3_kins_report(FILE *f);

#endif
