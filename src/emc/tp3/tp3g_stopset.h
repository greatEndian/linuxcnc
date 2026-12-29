/* tp3g_stopset.h: the stored stop of a state. One stop is calculated (the direct stop, tp3g_dstop.h) and judged whole, in this order:
 *   finish    the planner's own check on its margined table (tp3g_finish_s), with the rounding allowance the direct stop is written for
 *   gate_T0   the independent check on the original rows (tp3g_gate_t0_s), without any allowance
 *   cap2      its pieces, and an upper bound of the pieces the cell split makes of it
 *   pubchk    the caller's check of the row as it would be written
 *   cap1t     the pieces of each servo ms of it
 *   capN      the pieces it may have in front of the steps still to play
 * Nothing is searched: a state whose direct stop is refused has no stored stop. nRT only; the caller owns the work space (tp3g_ssws). */
#ifndef TP3G_STOPSET_H
#define TP3G_STOPSET_H
#include "tp3g_walk.h"
#include "tp3g_split.h"
#include "tp3g_dstop.h"

#if defined(TP3G_OD62_LOW_PICK) || defined(TP3G_C4_DUSTFREE) || defined(TP3G_SS_NO_C5) || defined(TP3G_SS_DIAG) || defined(TP3G_FOLD_DIAG) || defined(TP3G_W10T) || \
    defined(TP3G_U_DIAG) || defined(TP3G_S7_SSR_AUDIT) || defined(CTL_SS_LEVERS_AUDIT) || defined(TP3G_SS_RHO_AUDIT) || defined(TP3G_SS_RAW_AUDIT)
#error "this test build needs the searching stop builders, which are gone"
#endif

/* a publish-service checkpoint between units of generation; NULL except around the producer's own generator run */
extern void (*tp3g_s7_ck)(void);

/*  (Family 2b, 2B): the  CO-1a GE pre-check (s7_gepre in tp3g_stream7.c, pubchk return 2, TP3G_SK_GEPRE below) is ON by default in every
 * build. It adds a refusal EARLIER, never relaxes one: a stop whose published row publication GE (s7_ge) would refuse is no stored stop, instead of the
 * stream dying at publication. -DTP3_MUTANT_GEPRE_OFF = the old product (compile-time mutant tooth of a control), -DTP3G_NO_GE = no GE stage at
 * all. Defined here so every translation unit that sees the TP3G_SK_ kinds agrees. */
#define TP3G_GE_PRECHECK 1

#define TP3G_SS_CAP1 16               /* M:133 CAP1 */
#define TP3G_SS_CAP2 512              /* M:134 CAP2 */
#define TP3G_SS_KDN 240               /* KD_N */
#define TP3G_SS_RECP 30000            /* the pieces a record of the generator has room for (tp3g_stream7.h) */
#define TP3G_SS_WL 160                /* the reason's length (a gate_T0 reason list fits) */
#define TP3G_H6_REST 1e-12            /* h6.py:41 REST: mm/s, mm/s^2; at rest */
#define TP3G_CS_NTMAX 0x1p63          /* R-1: ceil(total / T - 1e-9) must be below 2^63 to be a long (2.9e8 years of 1 ms ticks) */
/* the kinds of a cap refusal; NONE is M's "?"; DUST after it, so the M kinds keep their index */
enum { TP3G_SK_CAP2, TP3G_SK_CAP2S, TP3G_SK_CAP1T, TP3G_SK_CAPN, TP3G_SK_NONE, TP3G_SK_DUST,
#ifdef TP3G_GE_PRECHECK
       TP3G_SK_GEPRE,                                               /* (CO-1a): pubchk's GE pre-check refused the stop */
#endif
       TP3G_SK_N };
/* where an invalid call came from: the entry guard (one site per clause: a NULL pointer, the table, the env, the state), a gate (finish or
 * gate_T0), pubchk or a buffer (DEFENSIVE), R-1's bound, the tick maximum */
enum { TP3G_SI_NONE, TP3G_SI_NULLP, TP3G_SI_TAB, TP3G_SI_ENV, TP3G_SI_STATE, TP3G_SI_GATE, TP3G_SI_DEF, TP3G_SI_NT, TP3G_SI_TMAX };
/*  ( STAGE 1): the outcome bin of one call (tp3g_stopset.s1_refbin below; tp3g_stream7.c counts it), READ-ONLY diagnostics: the stage that
 * refused the stop. The numbers and names of the reports stay: RHO, K7_WOULD and UNBINNED cannot happen any more, TICK_MAX is an invalid return */
enum { S1_B_OK, S1_B_NO_BUILDER, S1_B_FINISH, S1_B_GATE_T0, S1_B_CAP2_NSPLIT, S1_B_PUBCHK_DUST, S1_B_PUBCHK_GEPRE, S1_B_PUBCHK_CAP1, S1_B_CAP_N, S1_B_RHO,
       S1_B_TICK_MAX, S1_B_K7_WOULD, S1_B_UNBINNED, S1_B_N };
/* 3.1: the stages of one call that tp3g_stopset.s1_ns times (CLOCK_MONOTONIC). PASS2 includes the caps; COAL and RAW stay 0 */
enum { TP3G_S1S_BUILD = 0, TP3G_S1S_COAL = 1, TP3G_S1S_FIN = 2, TP3G_S1S_GATE = 3, TP3G_S1S_PASS2 = 4, TP3G_S1S_RAW = 5, TP3G_S1S_N = 6 };

/* the columns runs / ticks of the ck rows counted the searching builder's runs: always 0 */
typedef struct { long runs, ticks; } tp3g_srstat;
/* the tables of a run (tab margined, env the original rows, its s1 column = the cell ends) and the caller's hooks */
typedef struct {
    tp3g_tab *tab;
    const tp3g_env *env;
    double tm_hmax;             /* tick_max's Hmax (s) and tick budget, set by the creator from the job's supported domain: no default */
    long tm_budget;
    int (*pubchk)(void *ctx, const tp3g_pc *p, int n);    /* NULL = off. 0 = its row can be written; 1 = a piece of the row is below the floor; 2 = the
                                 * no-crossing rule or the admission refuses the row; < 0 = invalid. Set by tp3g_stream7 around each call only */
    void *pubctx;
    int s1_refbin;              /* the bin of the last call (S1_B_*); no decision reads it */
    long long s1_ns[TP3G_S1S_N];    /* ns per stage, added to; the caller clears them; no decision reads them */
} tp3g_stopset;
/* the caller's work space */
typedef struct {
    tp3g_pc tw[4 * TP3G_SS_CAP2 + 6];   /* tick_max's scratch: a stop that comes to it has at most TP3G_SS_CAP2 pieces */
    tp3g_gshare gsh;            /* shared records (tp3g_gate.h): opened by tp3g_gsh_begin at the finish of a list, read again by its gate_T0 */
    tp3g_dsres ds;              /* the direct stop; the landing (tp3g_stream7.c) works in it too */
    tp3g_pc lead;               /* lead.h > 0: this piece first, the direct stop from its end (the landing's lengthened stop); set and cleared by the caller */
} tp3g_ssws;
/* the call's result: ok, the pieces (in ws->ds, valid until the next call), dist, total, nt; why = the reason of a refusal */
typedef struct {
    int ok, npc, inv;
    long nt;
    double dist, total;
    const tp3g_pc *pc;
    char why[TP3G_SS_WL];
} tp3g_ssres;

/* the stored stop from (x, v, a). 0 (r->ok 1 with the stop, or 0 with r->why) or TP3G_GATE_INVALID (r->inv the site) */
int tp3g_stopset_run(tp3g_stopset *s, tp3g_ssws *ws, double x, double v, double a, tp3g_ssres *r);
/* FlatRec's tick count (M:191) with R-1's bound: 0 with *nt = max(1, ceil(total / T - 1e-9)), or TP3G_GATE_INVALID when that is not below
 * 2^63, or when the total is not finite or negative */
int tp3g_cs_ticks(double total, long *nt);
/* of the run: calls; no stop by the calculation itself (RANGE, LATE, FAST); refused in another way (every one is looked at: the first ones are printed) */
extern long tp3g_ss_ds_calls, tp3g_ss_ds_none, tp3g_ss_ds_back;

#endif
