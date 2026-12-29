/* TP3-R11 model: 1-D governor along the path (architecture §B.2, Lemmas 2 and 3).
 * All functions are bounded, allocation-free and NaN-safe. */
#ifndef TP3_GOVERNOR_H
#define TP3_GOVERNOR_H
#include "tp3_port.h"

#ifndef TP3_MAX_REGIONS                    /* overridable for small-scope exploration (P2.4) */
#define TP3_MAX_REGIONS 64      /* regions visible to the governor (look-ahead window), fixed at build */
#endif
#define TP3_MAX_EVENTS (8 + TP3_MAX_REGIONS)

typedef struct { double s, v, a; } tp3_state;
typedef struct { double j[3], d[3]; } tp3_profile;          /* <= 3 constant-jerk phases */
typedef struct { double s0, V, A, J; } tp3_region;          /* limits hold for s in [s0, next s0) */
typedef struct { const tp3_region *r; int n; double s_end;           /* validated regions, sorted */
                 const tp3_region *soft; int nsoft; } tp3_env;        /* P3.7: target-only speed caps ahead (the
                                                                       * programmed feed x scale), sorted; s0, V */
typedef enum { TP3_GO = 0, TP3_BRAKE = 1, TP3_NOSTATE = 2 } tp3_mode;
typedef struct { tp3_mode mode; double A_used, J_used; int fixpoint_steps; } tp3_diag;
/* a verified continuation to rest from one state: the local-limit stop, or (two) a bridge for bdur, then the
 * local-limit stop from y (P3, OPEN-POINTS B1) */
typedef struct { int two; tp3_profile bridge, stop; double bdur; tp3_state y; } tp3_cont;
/* persistent governor memory: a committed, fully verified stop profile evaluated from its origin */
typedef struct { int brake_active; tp3_state origin; tp3_profile stop; double t, A, J;
                 double ref_prev; int ref_valid;   /* ref_*: last GO target (warm-started refine, P2.5b) */
                 int ref_held;                     /* P3.10: that GO was the refine's, below its target (H25) */
                 double ref_rate;                  /* P3.10: its change from the GO before, when both refined */
                 int two; tp3_profile bridge; double bdur; tp3_state y;   /* P3: committed two-segment form */
                 /* P3: the continuation (single stop, or bridge + stop) that made the last GO state (pend_x)
                  * viable; committed as is if the next tick has to brake, or at once when the budget cuts the
                  * search (H25), so what was verified is what runs */
                 int pend_valid; tp3_state pend_x; tp3_cont pend; } tp3_gov;

/* work done (T10 observability, always counted; RT publishes per-tick deltas): exact checks, their events,
 * fixed-point iterations, refine candidates, bridge attempts */
/* per-tick work (monotonic counters). P3.10 (H25): roots = Newton/bisection iterations inside event location;
 * units = the budgeted work (checks, events, roots, fixed-point iterations, regions read); budget_out = ticks
 * whose search the budget cut (the result is then a lower verified target, or the stored continuation);
 * reserve_miss = cut ticks with no verified continuation at hand (should stay 0); fb_hits = go_search calls that
 * built their candidates with the present |a| because the window's A was below it (tp3mod.fb-hits) */
/* C8 / K4 (START gate): go_refused = GO advances the admission test refused (tp3_governor_tick2c with admit = 1 only; 0 for ever otherwise);
 * go_budget_out = the refusals whose stop-profile build ran out of the tick's H25 budget (a subset of go_refused: cost, not a failed build) */
typedef struct { unsigned long checks, events, fixed, cands, bridges, roots, units, budget_out, reserve_miss, fb_hits,
                 go_refused, go_budget_out; } tp3_work_t;
extern tp3_work_t tp3_work;

/* time-optimal jerk-limited change (v, a) -> (vt, 0) under constant (A, J); returns 0, or -1 if inputs are not finite/positive */
int tp3_vel_profile(double v, double a, double vt, double A, double J, tp3_profile *out);
double tp3_profile_duration(const tp3_profile *p);
tp3_state tp3_step(tp3_state x, const tp3_profile *p, double h);
/* exact check of [0, h] of a profile from x against V, A (region-local), s_end and v >= 0 */
int tp3_check_exact(tp3_state x, const tp3_profile *p, double h, const tp3_env *e, double tol);
/* stop profile with limits = minimum over the range it traverses (Lemma 3 fixed point) */
int tp3_stop_profile(tp3_state x, const tp3_env *e, tp3_profile *out, double *A_used, double *J_used);
/* a verified continuation to rest exists: the local-limit stop (Lemma 3), or a bridge then that stop (P3).
 * T is the servo period: a bridge's limits cover one tick of travel past its end and the stop's one tick before
 * its start, so the tick spanning the junction keeps |da| <= J T with the smallest J it sweeps. */
/* the two-segment continuation (P3, OPEN-POINTS B1): a velocity change to a speed with a = 0 at its end, with
 * the smallest limits over what it covers, then the local-limit stop from there; both checked exactly over
 * their whole duration. 1 if one exists (in *c, two = 1). */
int tp3_bridge(tp3_state x, const tp3_env *e, double T, double tol, tp3_cont *c);
/* g holds the verified continuation of state x (committed if the next tick brakes or the budget cuts) */
int tp3_gov_has_pending(const tp3_gov *g, tp3_state x);
/* P3.10 (T11): *s_end = s where the verified continuation held for state x ends (committed brake, or the one stored
 * on the last GO); x.s at rest. Returns 0 if none is held. O(1), no checks. */
int tp3_gov_stop_end(const tp3_gov *g, tp3_state x, double *s_end);
/* one governor tick of length T towards target vt; advances *x; returns the mode taken */
/* with committed braking (P2.3a): once braking starts, follow the verified stop profile exactly */
/* D1 (B5): as tick2, with e2 = band-2 limits over the same regions (feed override above 100 % on curves), or 0;
 * more: the operator asks for more than the programmed feed, so band 2 may be searched beside band 1 (else only
 * while the speed is above band 1's ceiling) */
/* C8 (START gate): tick2b with the governed admission. admit = 0 is tick2b exactly (tick2b calls this with 0). admit = 1: a GO advance (go_commit,
 * the only exit for GO) is committed only if the FAULT stop law's own stop from its end state, tp3_stop_profile(nx, efault), is built (inside the
 * tick's H25 budget) and ends at or before efault->s_end - TP3_HMARGIN(s_end); efault = band 2's env (e2) where published, else e. Else the advance is
 * refused and the tick takes the braking path below it (continue the committed stop, the stored continuation, stop_commit; at rest: hold), counted in
 * tp3_work.go_refused (and go_budget_out when the build was cut by the budget). A candidate at rest passes when its position is within s_end (the
 * rule of viable_single at rest: it does not move, K1). */
tp3_mode tp3_governor_tick2c(tp3_gov *g, tp3_state *x, double vt, const tp3_env *e, const tp3_env *e2, int more,
                             double T, tp3_diag *diag, int admit);
/* FAULT stop law: brake to rest with local limits, horizon not checked (reaching it is the fault) */
tp3_mode tp3_governor_fallback_stop(tp3_gov *g, tp3_state *x, const tp3_env *e, double T);
/* P3.10 (H25): work units the search of one tick may use (0 = the built-in default); returns the value in force */
unsigned long tp3_governor_set_budget(unsigned long units);
#endif
