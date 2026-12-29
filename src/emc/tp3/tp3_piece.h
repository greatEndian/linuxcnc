/* tp3_piece.h: the ONE function that evaluates a constant-jerk piece (X0-SPEC.r2 s.5,  [D 3],  A-1).
 * Used by the X1 check (tp3_x1.c) and, in X2, by the play. Header only, static inline, no libm, no state, no allocation.
 * The association is ochk.py's (C3 float model): x + (v h + ((a h) h) / 2 + (((j h) h) h) / 6), left to right. It is exact only
 * when no operation is contracted: build with -ffp-contract=off (src/Makefile, harness build). */
#ifndef TP3_PIECE_H
#define TP3_PIECE_H

static inline void tp3_piece_eval(double x, double v, double a, double j, double h, double *x2, double *v2, double *a2)
{
    *x2 = x + (v * h + a * h * h / 2.0 + j * h * h * h / 6.0);
    *v2 = v + a * h + j * h * h / 2.0;
    *a2 = a + j * h;
}

/* the peak value the GP gate tests: speed at the time ts where the acceleration is zero */
static inline double tp3_piece_vpeak(double v, double a, double j, double ts)
{
    return v + a * ts + j * ts * ts / 2.0;
}

#endif
