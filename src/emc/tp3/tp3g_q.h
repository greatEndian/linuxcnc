/* tp3g_q.h:  stage 2, S1.1b. The exact arithmetic of split.root (C3/split.py bc6c603c36f32f6b, SP:32-88: Fractions) as a
 * fixed 4,096-bit signed integer (sign and 128 x 32-bit limbs, portable C99, no allocation, no GMP) and dyadic numbers m 2^-k (k >= 0).
 * Every value of split.root is dyadic except the Newton quotient, which is rounded half-even to 2^-120 (.1b.r2.md s.3.1).
 * Overflow rule (s.3.2): every add, multiply and shift checks its result; above 4,095 bits the sticky flag c->ovf is set and the result
 * is 0, never a truncated value; the caller then returns TP3G_Q_INVALID. c->maxbits keeps the largest bit length seen (QBITS). */
#ifndef TP3G_Q_H
#define TP3G_Q_H
#include <stdint.h>

#define TP3G_Q_LIMBS 128
#define TP3G_Q_MAXBITS 4095
#define TP3G_Q_INVALID (-2)

typedef struct { int neg, n; uint32_t d[TP3G_Q_LIMBS]; } tp3g_z;    /* |value| = d[0..n-1], least significant first; 0: n == 0 */
typedef struct { tp3g_z m; int k; } tp3g_dy;                          /* m 2^-k */
typedef struct { int ovf, maxbits; } tp3g_qc;                          /* sticky overflow flag; largest bit length */

void tp3g_z_u64(tp3g_z *r, uint64_t u, int neg);
int tp3g_z_bits(const tp3g_z *a);
int tp3g_z_sign(const tp3g_z *a);
int tp3g_z_cmp(const tp3g_z *a, const tp3g_z *b);
void tp3g_z_add(tp3g_qc *c, tp3g_z *r, const tp3g_z *a, const tp3g_z *b);
void tp3g_z_sub(tp3g_qc *c, tp3g_z *r, const tp3g_z *a, const tp3g_z *b);
void tp3g_z_mul(tp3g_qc *c, tp3g_z *r, const tp3g_z *a, const tp3g_z *b);
void tp3g_z_mulu(tp3g_qc *c, tp3g_z *r, const tp3g_z *a, uint64_t u);
void tp3g_z_shl(tp3g_qc *c, tp3g_z *r, const tp3g_z *a, int s);
/* Python round(Fraction(p, d)), d > 0 (SP:67, D06): q, r = floor-divmod(p, d); 2r < d -> q; 2r > d -> q + 1; 2r == d (*tie = 1) -> the even
 * one of q, q + 1. Returns 1 when q + 1 was taken. */
int tp3g_z_round_he(tp3g_qc *c, tp3g_z *q, const tp3g_z *p, const tp3g_z *d, int *tie);

/* a finite double as an exact dyadic (frexp: 53 bits) */
void tp3g_dy_of(tp3g_qc *c, tp3g_dy *r, double x);
void tp3g_dy_add(tp3g_qc *c, tp3g_dy *r, const tp3g_dy *a, const tp3g_dy *b);
void tp3g_dy_sub(tp3g_qc *c, tp3g_dy *r, const tp3g_dy *a, const tp3g_dy *b);
void tp3g_dy_mul(tp3g_qc *c, tp3g_dy *r, const tp3g_dy *a, const tp3g_dy *b);
void tp3g_dy_mulu(tp3g_qc *c, tp3g_dy *r, const tp3g_dy *a, uint64_t u);
int tp3g_dy_cmp(tp3g_qc *c, const tp3g_dy *a, const tp3g_dy *b);
/* SP:83 float(t), D11: correctly rounded, half-even. A result outside the normal range (zero, below 2^-1022, or 2^1024 and above) is
 * TP3G_Q_INVALID (s.3.1: t >= 2^-401 on every path); 0 otherwise. */
int tp3g_dy_to_double(const tp3g_dy *a, double *x);
/* S1.5c: float(m 2^-k / 5^n), n 0..27, correctly rounded half-even; zero -> +0.0; outside the normal range TP3G_Q_INVALID */
int tp3g_dy_to_double5(const tp3g_dy *a, int n5, double *x);

#endif
