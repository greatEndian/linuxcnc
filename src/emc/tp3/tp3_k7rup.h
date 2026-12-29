/*  (K7 Step 3, by construction, producer only): when the UNCHANGED legacy cap C (R_use = 1.0) already satisfies the unchanged checker predicate R |v| <= C.
 *
 * Derivation: the notes of the project
 *   f  = the binary64 word 1.0 - m (tp3g_tab.c:100-106 tp3g_margined: V_table = RN(V f), m = 1e-7 at tp3g_handoff.c:225)
 *   V <= C as words (the fold clamps V to C), so V_table = RN(V f) <= RN(C f) = W (RN is monotone)
 *   the stream speed is at most V_table (1 + eps), eps = 2^-40 the allowance of the walk's own arithmetic (invariant I1, PROOF section 4)
 *   B = the first word at or above RN(W (1 + eps)) is an upper bound of that peak as a real number
 *   tp3_exact_product_le(R, B, C) = the EXACT real product R B <= C: then R |v| <= C for every real speed |v| <= B, which is the checker's tp3_rp_speed_le(R, C, ...) == 1
 * Anything not proved keeps the strict  cap RD(C / R) (tp3_rp_cap): m == 0, an R above the derived bound, an invalid word. The sites that run a bridge (in->bridge_row) pass m = 0.
 * Header-only, producer files only (tp3planner.c, tp3g_section.c, tp3_prod.c); the checker and the RT module never include it. */
#ifndef TP3_K7RUP_H
#define TP3_K7RUP_H

#include <math.h>
#include <float.h>
#include "tp3_ovr.h"
#include "tp3_rprime.h"

#define TP3_K7RUP_M 1e-7                /* the active table margin: tp3g_handoff.c:225, tp3g_intake.c:120 (tp3_prod.c asserts it equals TP3G_MARGIN_M) */
#define TP3_K7RUP_EPS 0x1p-40           /* the walk's arithmetic allowance over the margined table speed (PROOF section 4, invariant I1) */

/* 1 iff the legacy cap C is proved to hold R |v| <= C exactly for a stream that stays within the margined table of margin m; 0 keeps the strict cap */
static inline int tp3_k7rup_preserve(double C, double R, double m)
{
    double W, B;
    if (!(m > 0.0 && m < 1.0) || !isfinite(C) || !(C >= 0x1p-900) || !isfinite(R) || !(R > 1.0)) return 0;
    W = C * (1.0 - m);
    B = nextafter(W * (1.0 + TP3_K7RUP_EPS), INFINITY);
    return tp3_exact_product_le(R, B, C);
}

/* the cap of a folded feed C with the row's bound R: C itself (bit for bit the legacy word) when proved, else RD(C / R) as before */
static inline double tp3_k7rup_cap(double C, double R, double m)
{
    if (tp3_k7rup_preserve(C, R, m)) return C;
    return tp3_rp_cap(C, R);
}

#endif /* TP3_K7RUP_H */
