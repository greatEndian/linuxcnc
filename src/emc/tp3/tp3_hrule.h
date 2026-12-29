/********************************************************************
* Description: tp3_hrule.h
*    section b.1 ( floor): the rule for the duration h of a stored-stop piece. Non-RT only: no file compiled into
*   tp3mod includes this header.
*   TP3_H_FLOOR keeps tp3_piece_eval clear of underflow (arithmetic safety, not a precision rule); CHK_HMIN is a report
*   threshold only (pieces below it are counted, never refused).
*   TP3_MUTANT_HFLOOR_1NS (control build only, NEVER in a product build): the former 1 ns refusal.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TP3_HRULE_H
#define TP3_HRULE_H

#include <math.h>

#define TP3_H_FLOOR 0x1p-200             /* s */
#define CHK_HMIN    1.0e-9               /* s: report threshold only */

static inline int tp3_h_valid(double h)
{
    return isfinite(h) && h >= TP3_H_FLOOR;
}

static inline int tp3_h_is_subns(int n, int k, double h)
{
    return n > 1 && k + 1 < n && h < CHK_HMIN;
}

#endif
