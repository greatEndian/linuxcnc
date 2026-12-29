/* tp3g_curve.h:  (Order S, step S-B1),  (ADDENDUM-C9-2): the stored backward braking curve (SOLUTION.md version 3 of 2026-12-22, rules C1..C8 and section 2; plan
 * section 2.2 step 4 for U). nRT only; no heap; the caller owns the storage.  (S-B2): the generator drives its motion on this curve. */
#ifndef TP3G_CURVE_H
#define TP3G_CURVE_H

#include <stddef.h>
#include <stdint.h>

#define TP3G_CURVE_ROWS 2048                              /* ring: slot = id & (TP3G_CURVE_ROWS - 1) */
#define TP3G_CURVE_NO_ROW UINT64_MAX
/*  (ADDENDUM-C9-2 change 3): the reserve. The same two words as tp3g_stream7.c (S7_CAP_DV mm/s, S7_CAP_DA mm/s^2); an unequal redefinition is a compiler warning.
 * The rows enter the curve as T' = max(0, min(T, V) - DV) and A' = A - DA; a STATE may lie up to half the reserve above the curve; the true limits are compared exactly */
#define S7_CAP_DV 0x1p-30
#define S7_CAP_DA 0x1p-30

typedef struct { double x_end, v_end, V, A, J; } tp3g_curve_ramp;
typedef struct { double entry_v; tp3g_curve_ramp ramp; } tp3g_curve_row;
/* C4 carried ramp; end_row_id == TP3G_CURVE_NO_ROW: none held. Rule C9 (ADDENDUM-C9.md section 2): while c9_active the ramp is the one stored in row c9_target_row and
 * the way out from a state with a > 0 is the release with jerk -c9_Jr; the ramp answers a query only from that row on */
typedef struct {
    tp3g_curve_ramp ramp;
    uint64_t end_row_id;
    double c9_Jr;
    uint64_t c9_target_row;
    uint32_t c9_active, follow;                           /* follow: the generator's word, the curve never reads it: 1 = the last step was not the target law's own, the way out runs (s7_curve_step) */
    uint64_t c9_last_row;                                 /* the highest row whose J was folded into c9_Jr */
} tp3g_curve_carried;

/* the input view: columns indexed by slot; x = the row's start position (the row ends where the next one starts, the last one at end_x);
 * T = the row's target speed (NULL: feed); the row's speed limit is always the smaller of V and T; first = the first resident row id; retired_T / has_retired: rule C6 */
typedef struct {
    const double *x, *V, *A, *J, *T;
    double feed;
    uint64_t first, input_epoch;
    double end_x, end_v;
    double retired_T;
    uint8_t has_retired;
} tp3g_curve_rows;

typedef struct tp3g_curve {
    tp3g_curve_row row[TP3G_CURVE_ROWS];
    double x[TP3G_CURVE_ROWS];                            /* the row starts of the stored records (partial stop, row of a ramp's end point) */
    uint64_t reset_bits[TP3G_CURVE_ROWS / 64];            /* C3: entry == C, one bit per row */
    tp3g_curve_carried carried;
    uint64_t first, end, input_epoch, generation;
    double end_x, end_v, retired_T;
    uint32_t valid, has_retired;
    uint64_t last_evals, last_rows_walked, last_early_stops;
} tp3g_curve;

_Static_assert(sizeof(tp3g_curve_ramp) == 40, "curve ramp is 40 B");
_Static_assert(sizeof(tp3g_curve_row) == 48, "curve row is 48 B");
_Static_assert(sizeof(tp3g_curve_carried) == 80, "carried ramp with its C9 words is 80 B");
_Static_assert(sizeof(((tp3g_curve *)0)->reset_bits) == 256, "one reset bit per row");
_Static_assert((TP3G_CURVE_ROWS & (TP3G_CURVE_ROWS - 1)) == 0, "ring capacity is a power of two");

typedef struct { double j, h; } tp3g_curve_piece;
typedef struct { double V, A, J; } tp3g_curve_lim;   /* the limits of the row before (its target folded into V), for the opening window */

/* distance of the zero-acceleration to zero-acceleration brake u -> w */
double tp3g_curve_D(double u, double w, double A, double J);
/* a CONSERVATIVE speed: cap when tp3g_curve_D(cap, w, A, J) <= L; else a speed u in [w, cap) with tp3g_curve_D(u, w, A, J) <= L in binary64, not necessarily the
 * greatest such word (the step-down doubles its stride); w where L <= 0 or the result is not finite */
double tp3g_curve_U(double L, double w, double A, double J, double cap);
/* full or partial pass over [rows->first, new_end); first_changed_row = the earliest row whose inputs changed (new_end: none).
 * 0, or -1 on invalid input (the curve is then invalid: fail closed) */
int tp3g_curve_update(tp3g_curve *c, const tp3g_curve_rows *rows, uint64_t first_changed_row, uint64_t new_end);
/* 1 = the state (x, v, a) is admitted by ramp r (with half the reserve; |a| <= S7_CAP_DA / 2 counts as zero): a coast (a == 0, v <= v_end) up to r->x_end; any other state ends 2 zone_w before r->x_end (zone_w = the window width W of the
 * anchor: braking stays strictly outside the checker's inclusive window [x_end - W, x_end + W]) */
int tp3g_curve_query_ramp(const tp3g_curve_ramp *r, double x, double v, double a, double zone_w);
/* C4: the ramp of the row first, only on refusal the carried one. left = the limits of the row before row_id (NULL: none): inside row_id's inclusive opening window
 * [x_i - W, x_i + W] no ramp with a looser V, A or J is used to brake there: a state at a = 0 that can brake from past the window on the row's ramp coasts through it; else the
 * carried ramp (only while x < its x_end), else the row's ramp cut to left's limits. left holds the row's true limits (the reserve is taken off here). 0 refused, 1 the row's ramp (possibly cut),
 * 2 the carried ramp. The ramp to step with is c->carried.ramp in both admitted cases */
int tp3g_curve_admit(tp3g_curve *c, uint64_t row_id, double x, double v, double a, const tp3g_curve_lim *left);
/* one step of duration T from a state on ramp r (admitted before, or walked on r). The end state is the replay of the returned (j, h) words with tp3chk_eval.h chk_eval,
 * in that order, bit for bit; the phase times are planning values only. 0 = the whole step lies on r; 1 = r's end point is reached with *T_left > 0 (ask
 * tp3g_curve_admit for the row that starts there: it applies that row's opening window); -1 = refused (state outside V or A or past the end, no lawful piece, or cap
 * too small): *n = 0, end_state and T_left are not written and out[] holds nothing usable */
int tp3g_curve_step_pieces(const tp3g_curve_ramp *r, double zone_w, double x, double v, double a, double T,
                           tp3g_curve_piece *out, int cap, int *n, double end_state[3], double *T_left);
/* rule C9 (ADDENDUM-C9.md section 2): tp3g_curve_admit, and only when it refused and a > 0 the release check across row ends. rows = the view used for the last update
 * (columns by slot). Returns tp3g_curve_admit's code, or 3 = admitted by C9: c->carried holds row m's ramp, c9_Jr, c9_target_row = m and c9_last_row */
int tp3g_curve_admit_c9(tp3g_curve *c, const tp3g_curve_rows *rows, uint64_t row_id, double x, double v, double a, const tp3g_curve_lim *left);
/* one step of duration T along the way the curve holds for the state (x, v, a) in row row_id: with an active C9 release and a > 0 the release with -c9_Jr (row starts
 * checked again with the emitted word, with left = the limits of the row before row_id as for tp3g_curve_admit), then the carried ramp's own phases; otherwise tp3g_curve_step_pieces on the carried ramp. This is also the next candidate when a
 * faster proposal is refused (ADDENDUM-C9.md section 5): never asked again, never harder braking. Return values as tp3g_curve_step_pieces; the caller keeps c->carried */
int tp3g_curve_step_way(const tp3g_curve *c, const tp3g_curve_rows *rows, uint64_t row_id, double x, double v, double a, double T, const tp3g_curve_lim *left,
                        tp3g_curve_piece *out, int cap, int *n, double end_state[3], double *T_left);

#endif
