/* tp3chk.c: the S0 CHECKER (SPLIT-DESIGN part 2a fixes 1, 2, 3 (b), 7, 10, 11; part 2b B8; part2-errata E1, E6, E8, s.2-s.4, s.6, s.9; ,
 * ). A separate user process (loadusr -W tp3chk): it reads the candidates of Seg-C (chunks from tp3planner, cells and steps from the replay
 * producer), the limit block and the intake records of Seg-I and RT's snapshot in Seg-S, checks every candidate with its OWN arithmetic (tp3chk_eval.h,
 * never tp3_piece.h), writes what passes into the sealed rings of Seg-V, writes a refresh stamp every cycle, and logs one verdict record per candidate
 * (Seg-S verdict log and the -o file). It never maps anything RT plays from without checking it, and RT checks the sealed copies again (TRANSITION, 2a s.6).
 *
 *   tp3chk [-o OUT.chk] [-s STAT.txt] [-c CYCLE_US] [-p FIFO_PRIO] [--stall CYCLE MS] [--flip WHAT:N:WORD:BIT] ...      online (HAL component "tp3chk")
 *   tp3chk -O CASE.x1c [-i IDX] -l LIMITS.txt [-e EPOCH] [-H HORIZON] [-C PUBLOG] -o OUT.chk                            offline (MUT (i)), no HAL
 *
 * Gates (2b B8 names; errata s.6): the 16 gate bits of the X1 walk (tp3_x1_shm.h TP3_G_*, evaluated in the same order as tp3_x1.c with the checker's evaluator)
 * for the step walk (G-STEP), the stop walk (G-STOP) and the end gates (G-END), plus the checker bits CG_* below (G-FMT, G-SEQ, G-CELL, G-JOIN, G-COVER).
 * EVERY gate is evaluated on every packet whose body can be read (no short-circuit); the verdict record logs the full masks.
 * Refuse iff value > limit x (1 + 1e-12) in this arithmetic (E6). Join: |declared anchor(G+1) - own end(G)| <= 1e-12 max(1, T) for x, v, a (errata s.5 r2).
 * Cells (-(c)): sealed = (cand s0, s1, min(cand, derived)) with the geometry-free bound |g_i| <= 1: V_d = min eff_v, A_d = min eff_a, J_d = min of the
 * jerk rule with planner_type 1; every line chunk is certified, before it is sealed, against the sealed cells covering its range with its true |g_i|.
 * COVER: online a clean entry whose stop ends beyond the sealed chunk horizon WAITS (it and the entries after it), offline it is refused.
 * Mutants (errata s.6, MUT-LIST r2): build with -DTP3CHK_MUT=n: 1 .. 16 the gate bit n - 1 removed (L1-a .. p), 20 derivation x (1 + 1e-9) (L2), 30 tolerance
 * 1e-9 (L4-tol), 31 refuse iff value >= limit (L4-ge), 40 G-COVER removed (L5-cover), 41 G-JOIN tolerance 1e-9 (L5-join), 50 / 51 / 52 G-SEQ epoch / serial /
 * cfg removed (L6), 60 G-STEP removed (the integrated mutant (ii)), 201 do_cell lets cell index 1 through, 140 / 141 / 142 / 143 / 144 / 145 the bit CG_P2CRUISE / CG_P2HOLD / CG_P2REACC / CG_P2SLOW / CG_P2DENSE / CG_NDECL removed ( carried onto r8; the P2''g rule itself: -DCHK_P2_MUT=1 .. 9, tp3chk_eval.h; r8's own 70 .. 133 are listed at their sites). : 152 the boundary wait dropped, 153 contiguity dropped, 154 the loud end ignored, 155 the late cell_cert dropped (no reachable row: a late cell meets a sealed chunk only in the edge window, where its limits are min-ed with the last cell's), 156 closure advisory (a cell after the close accepted), 117 rule F restored (the old refusal). : 157 the last-cell mark closure dropped (cells_online).  FIX-C: 158 the old unconditional window cover at a table start restored (the id 157 named in the notes is taken: the line above). Hook options: --feed-close C (the producer closes after C cells), --needs FILE (the producer's own cell counts from x1f_need_probe); a case without a LAND entry never closes on its last cell. Test hooks (--stall, --flip, --feed jit[:K] / contract) exist only with -DTP3CHK_TEST_HOOKS (tp3chk_t.c).
 * Build: Submakefile, -ffp-contract=off; its link line has no tp3_ring.o, tpn_geom.o, tp3_blend.o and no tp3_piece.h user (errata E8 proof c2).
 * exit: 0 ok, 1 error, 2 usage, 6 offline: not a certified pass, 7 a record could not carry P and N
 *  ( stage R2; line A): -R CAPREC (online only, with -o) = A6 in the checker, behind the new option only (a run without -R writes the
 *   same bytes as before). The PLAY WINDOW is the whole online cycle loop. Before it: the verdict log gets a RAM buffer of CAPREC records of 128 B (s0_cell.sh
 *   sizes it from the case) and the probe gets its table (4096 rows), both touched before mlockall(MCL_CURRENT | MCL_FUTURE); then 256 KiB of stack touched and
 *   every call of the probe called once. Inside the window the verdict log goes to the RAM buffer only (a full buffer drops the record and counts it: the record
 *   makes that session INVALID); it is written to OUT.chk after the loop. The record OUT.chk.bnd (written after the loop, END line last): the lock's rc, the buffer's
 *   cap / used / lost, the count of file writes asked for inside the window (wanted 0), /proc/self/status VmLck VmRSS VmSize VmData, the mapping count,
 *   getrusage(RUSAGE_SELF) minor / major faults, /proc/self/io syscw and smaps_rollup Rss / Locked at the window's start and end; then the probe: each cycle takes
 *   getrusage(RUSAGE_THREAD), CLOCK_THREAD_CPUTIME_ID and the schedstat run_delay at its start (after the wait) and at its end; a cycle whose work (t1 - t0) or whose
 *   start-to-start interval is 2.5 ms or more goes into the table with t0, t1, the work, the thread CPU in the work, the interval, the previous cycle's work, the
 *   deltas of voluntary / involuntary switches, minor / major faults and run_delay across the work and across the wait before it, the cycle's record count and its
 *   late flag; plus the cycle count and the cycle with the largest work. malloc never trims or maps under -R. -R is refused (rc 2) offline (-O) and without -o.
 *  ( stage R3; line A): the bounded snapshot-read retry (always on; the RT writer is unchanged). A failed read of RT's snapshot (SEQ2,
 *   SEQ and the body's SEQ not all equal, or all 0 after a consistent read was seen) is read again in the same cycle, CHK_SNAP_PAUSE_NS after the failed read's
 *   start (a spin on CLOCK_MONOTONIC), while now - t0 < CHK_SNAP_LIM_NS; the read protocol itself is unchanged. An all-0 read before the first consistent read
 *   (RT has not written yet) is no torn read: no retry, counted as empty. Every retry is counted; a cycle that reaches the limit with no consistent read is an
 *   EXHAUSTED skip: counted, and under -R one marked row of the retry table (t0, elapsed, retries, planted, exh). Under -R every cycle with a retry or an
 *   exhaustion gets a row (4096 rows; a full table counts the row as lost). The record is TP3CHK-BUNDLE 2: + the snap line and the retry table. The summary gets
 *   the snap line. The hook build adds --flip snaptorn:AC:COUNT:0 (the first cycle at active cycle >= AC fails COUNT consistent reads, 0 = every read). */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE                      /* sched_setaffinity, CPU_SET */
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stddef.h>                      /* offsetof: the cell layout assert */
#include <math.h>                        /* r2: isfinite, fabs, sqrt of its own */
#include <float.h>                       /* DBL_EPSILON */
#include <signal.h>
#include <time.h>
#include <errno.h>
#include <sched.h>
#include <unistd.h>
#include <sys/mman.h>
#include <fcntl.h>
#include <malloc.h>                      /* mallopt */
#include <sys/resource.h>                /* getrusage */
#include "rtapi.h"
#include "hal.h"
#include "tp3_ini_period.h"
#include "tp3_log.h"
#include "tp3_segv.h"                    /* Seg-V (and through it tp3_seg.h: Seg-I, Seg-C, Seg-S) */
static uint32_t cells_low;               /* how many cells of the job have a limit so low that a stop needs the exact judge (tp3chk_low.h): asked for every stop, so it is counted when a cell is kept */
#define OD62_LOW_COUNT cells_low
#define TP3CHK_EVAL_JOIN 1               /* the shared chunk endpoint evaluator and join judge of tp3chk_eval.h (also called by tp3planner.c) */
#include "tp3chk_eval.h"
#define TP3_AFFINITY_SAY(...) tp3_log_note(__VA_ARGS__)   /* one line of the cores on the terminal: the planner's */
#include "tp3_nrt_affinity.h"
#include "tp3_ovr.h"                     /* v15: tp3_ovr_mul, the exact downward product RD(F x s): the row cap, independently of the producer (nRT path: C11 fma) */
#include "tp3_rprime.h"                  /* the shared pure arithmetic of the arc-blend |r'| feed cap: outward bound, exact product, downward quotient, exact speed decision */

#ifndef TP3CHK_MUT
#define TP3CHK_MUT 0
#endif
/*  (Order X-1): the ARC piece. Two teeth switches, NEVER defined in a product build (control build only): TP3_MUTANT_ARC_CERT_OFF = the arc certificate accepts everything;
 * TP3_MUTANT_ARC_CURV_ZERO = chunk_state reports P'' = 0 for an arc (the old "non-blend neighbours have no curvature" assumption). */
#define CHK_TOL CHK_E6_TOL
#define CHK_JTOL 1e-12
/* CHK_EPS (cell edges, as X1): tp3chk_eval.h, shared with the producer */
#define CHK_VNEG (-1e-9)
#define CHK_REST_V 1e-9
#define CHK_REST_A 1e-6
#define CHK_NCELL 16384u
#define CHK_NREC 1024u                   /* sealed-step records kept for the stamp digest, by gidx */
#define CHK_NFLIP 8

/* the checker's own gate bits (verdict word 5, high 32) */
enum { CG_FMT = 1 << 0, CG_HASH = 1 << 1, CG_EPOCH = 1 << 2, CG_SERIAL = 1 << 3, CG_CFG = 1 << 4, CG_CELL = 1 << 5, CG_JOIN = 1 << 6, CG_COVER = 1 << 7,
       CG_STATE = 1 << 8, CG_NOTABLE = 1 << 9, CG_KIND = 1 << 10, CG_CERT = 1 << 11, CG_INTAKE = 1 << 12, CG_GAP = 1 << 13, CG_GEOM = 1 << 14,
       CG_STEPLEN = 1 << 15, CG_ORPHAN = 1 << 16, CG_CAP = 1 << 17, CG_WIN = 1 << 18,   /* CG_WIN = a state inside a cell-edge window beyond the stricter of the two cells (r2b R2) */
       CG_P2CRUISE = 1 << 19, CG_P2HOLD = 1 << 20, CG_P2REACC = 1 << 21, CG_P2SLOW = 1 << 22, CG_P2DENSE = 1 << 23,
       CG_NDECL = 1 << 24, CG_DUST = 1 << 25, CG_XING = 1 << 26,
       CG_X4ID = 1 << 27,                /* v15: online, the publication identity: a HEAD without a valid X4 record (tag, digest W1071, cfg, canonical / publication sid, latch W4, RT's own latch-history entry, scale) or a step whose W1069 .. W1071 / W4 differ from its HEAD's; a legacy (zero-record) stream online */
       CG_X4CAP = 1 << 28,
       CG_SECKEY = 1 << 29, CG_AXIS = 1 << 30 };   /* CG_AXIS: limits axis by axis (tp3chk_ax.h), not proved, or on a machine whose joints have to be asked */            /* v28: the cell section key is missing, stale, changed or names no section start, or a HEAD is not of the cells' section */
/* v15: online, the command cap: a speed of the step or stop walk above RD(F_row x s_latch) (or the latch's vLimit) of the sealed chunk it lies in, a chunk of another route, or a position with no sealed chunk */   /* carried onto r8: P2''g (tp3chk_eval.h chk_p2_tick), CG_P2DENSE (chk_p2_dense), CG_NDECL (the declared stop period N: undeclared, malformed or different from -N) */
/*  (development): THE REFUSAL TEXT. A comparison that refuses records its source line, the failed part of its condition (the part's own
 * text) and the two words it compared: binary64 words as hex and decimal, integer words as hex and decimal. A part with one operand or none says so
 * ("pair one" / "pair none": the evidence gap is named; no pair is made up). In a compound condition the part recorded is the one that decided it (the
 * first true part of an ||, the first false part of an &&, in source order: C's own evaluation order). vlog writes the recorded lines of a REFUSE
 * verdict (one line per site; repeats at the same site in one judgment are counted on that line) and drops them for every other verdict (a pass that
 * ends WAIT, SEAL or DISCARD is no refusal). A refusal handed up by a caller (a return code, or a chain broken by an earlier refusal: CG_ORPHAN) records
 * no line of its own. Text only: the v27 record, the verdict words and every gate are unchanged; the recording reads operands that the predicate
 * already read and writes no state any gate reads. Under -R (the play window) the lines wait in RAM until the window closes (od_close). */
#define TP3CHK_WHY 1
#define CHK_WHY_N 48u
typedef struct { const char *part; uint64_t l, r, c0, c1; uint32_t rep; int line, kind, pc, ctx; } chk_why_t;   /* kind 'd' two binary64 words, 'u' two integer words, 'D' / 'U' one word, '0' none */
static chk_why_t why_tab[CHK_WHY_N];
/* the one refusal-only record of the blend feed check; rendered by why_emit, cleared by why_reset. Text only: no gate reads it */
typedef struct { int set, unprov, grp, prior, stop, piece, region; uint64_t seq; double rs0, rs1, R, v, C; } rp_diag_t;
static rp_diag_t rp_diag;
static unsigned why_n, why_lost;
static uint32_t why_prop;                /* the gate bits of this judgment that only carry an earlier refusal (a broken chain of entries, cells or chunks): no line of their own */
static int why_pc = -1;                  /* the piece being judged (text only): 0x10000 | k = STEP[k], 0x20000 | k = STOP[k], -1 none */
/* v28 ( 4): s is section-local and sections reuse the same ranges, so every lookup by position is keyed (section, s). A section is named by its
 * first chunk seq (kchunk_t.job_seq0). cell_sec is the section of the cells of this stream epoch: online latched from the cell ring's key word, offline the case's section in the
 * publog (-S). Not set = no kept chunk answers any lookup. */
static int cell_sec_set, cell_sec_last_set;
static uint64_t cell_sec, cell_sec_key, cell_sec_last;   /* the latched section, its key word (seq0 + 1), the newest section latched in this RT epoch */
static void why_reset(void) { why_n = 0u; why_lost = 0u; why_prop = 0u; why_pc = -1; rp_diag.set = 0; }   /* at the start of every judgment (a pass that ends without a record leaves nothing behind) */
/* The rules are those of the notes. Strict (default): every one of them refuses. --dev: only an incomplete safe stop (and damaged or foreign data) refuses, the other rules report.
 * --old-rules: the slider rule and the border of two path pieces as before the notes, refusing (comparison only). */
static int dev_mode = 1;                               /* the rules of the notes; 0 = --old-rules */
static int dev_report_only;                            /* --dev */
static int plain_start;                                /* no evidence files asked for: the messages of the session go to tp3log */
#define DEV_CG    ((uint32_t)(CG_X4CAP | CG_P2CRUISE | CG_P2HOLD | CG_P2REACC | CG_P2SLOW | CG_CERT))
#define DEV_WALK  ((uint32_t)(TP3_G_GJ | TP3_G_GV | TP3_G_GA | TP3_G_GP | TP3_G_GB | TP3_G_ST_V | TP3_G_ST_A))
#define DEV_P2    ((uint32_t)(CG_P2CRUISE | CG_P2HOLD | CG_P2REACC | CG_P2SLOW))
#define DEV_STRIP() do { if (dev_mode && dev_report_only) { rep_cg |= cg & DEV_CG; cg &= ~DEV_CG; rep_sm |= sm & DEV_WALK; sm &= ~DEV_WALK; rep_pm |= pm & DEV_WALK; pm &= ~DEV_WALK; } } while (0)
enum { DEV_NONE = 0, DEV_LIMIT = 1, DEV_SLIDER = 2, DEV_STOPQ = 3 };   /* report class of a recorded site */
static int why_cls;                                    /* the rule family being judged (report only) */
static double why_pos;                                 /* the path position being judged (report only) */
static uint8_t why_c[CHK_WHY_N];
static double why_s[CHK_WHY_N], why_ex[CHK_WHY_N];     /* position and largest excess of each recorded site */
static uint64_t why_wl[CHK_WHY_N];                     /* the value found at the largest excess */
static double dev_cur_s;                               /* the slider value of the entry being judged */
static void dev_report(uint64_t g, uint32_t sm, uint32_t pm, uint32_t cg, uint64_t fl);
static void dev_why_again(unsigned i, uint64_t l, uint64_t r)   /* a site met again in one judgment keeps its largest excess */
{
    const double ex = fabs(chk_bitsd(l) - chk_bitsd(r));
    if (why_tab[i].kind == 'd' && ex > why_ex[i]) { why_ex[i] = ex; why_wl[i] = l; }
}
static char why_text[1u << 16];          /* under -R: the lines written inside the play window, held until od_close (static: mapped and locked with the rest) */
static size_t why_tn;
static unsigned long long why_tlost;
static void why_add(int line, int kind, const char *part, uint64_t l, uint64_t r, int ctx, uint64_t c0, uint64_t c1)
{
    unsigned i;
    for (i = 0; i < why_n; i++)
        if (why_tab[i].line == line && why_tab[i].part == part) { why_tab[i].rep++; if (dev_mode) dev_why_again(i, l, r); return; }
    if (why_n == CHK_WHY_N) { why_lost++; return; }
    why_tab[why_n].part = part; why_tab[why_n].l = l; why_tab[why_n].r = r; why_tab[why_n].c0 = c0; why_tab[why_n].c1 = c1;
    why_tab[why_n].rep = 0u; why_tab[why_n].line = line; why_tab[why_n].kind = kind; why_tab[why_n].pc = why_pc; why_tab[why_n].ctx = ctx;
    why_c[why_n] = (uint8_t)why_cls; why_s[why_n] = why_pos; why_ex[why_n] = kind == 'd' ? fabs(chk_bitsd(l) - chk_bitsd(r)) : 0.0; why_wl[why_n] = l; why_n++;
}
static int why_d(int line, const char *part, double l, double r) { why_add(line, 'd', part, chk_dbits(l), chk_dbits(r), 0, 0u, 0u); return 1; }
static int why_dx(int line, const char *part, double l, double r, uint64_t c0, uint64_t c1) { why_add(line, 'd', part, chk_dbits(l), chk_dbits(r), 1, c0, c1); return 1; }
static int why_u(int line, const char *part, uint64_t l, uint64_t r) { why_add(line, 'u', part, l, r, 0, 0u, 0u); return 1; }
static int why_d1(int line, const char *part, double l) { why_add(line, 'D', part, chk_dbits(l), 0u, 0, 0u, 0u); return 1; }
static int why_u1(int line, const char *part, uint64_t l) { why_add(line, 'U', part, l, 0u, 0, 0u, 0u); return 1; }
static int why_0(int line, const char *part) { why_add(line, '0', part, 0u, 0u, 0, 0u, 0u); return 1; }
/* a part that REFUSES when it is true (one evaluation of c; the operands are read only when it refuses) */
#define WD(c, l, r) ((c) ? why_d(__LINE__, #c, (l), (r)) : 0)
#define WDX(c, l, r, c0, c1) ((c) ? why_dx(__LINE__, #c, (l), (r), (uint64_t)(c0), (uint64_t)(c1)) : 0)
#define WU(c, l, r) ((c) ? why_u(__LINE__, #c, (uint64_t)(l), (uint64_t)(r)) : 0)
#define WD1(c, l) ((c) ? why_d1(__LINE__, #c, (l)) : 0)
#define WU1(c, l) ((c) ? why_u1(__LINE__, #c, (uint64_t)(l)) : 0)
#define W0(c) ((c) ? why_0(__LINE__, #c) : 0)
#define WUT(c, text, l, r) ((c) ? why_u(__LINE__, text, (uint64_t)(l), (uint64_t)(r)) : 0)   /* as WU, with the part named in words (a lookup that found nothing: its keys) */
#define WDT(c, text, l, r) ((c) ? why_d(__LINE__, text, (l), (r)) : 0)
#define PUT(c, text, l, r) ((c) ? 1 : (why_u(__LINE__, text, (uint64_t)(l), (uint64_t)(r)), 0))   /* as PU, with the part named in words (a kind set: the words are kind bits) */
/* the intake kind words in a refusal are KIND BITS (1 << kind, 0 for a kind of 32 or more), so a set of wanted kinds is one word: LINE 0x2, ARC 0x4, LINE | ARC 0x6 */
#define CHK_KBIT(k) ((uint64_t)((uint64_t)(k) < 32u ? 1u << (uint32_t)(k) : 0u))
/* a part that refuses when it is FALSE (inside !( .. && .. )) */
#define PD(c, l, r) ((c) ? 1 : (why_d(__LINE__, "not " #c, (l), (r)), 0))
#define PU(c, l, r) ((c) ? 1 : (why_u(__LINE__, "not " #c, (uint64_t)(l), (uint64_t)(r)), 0))
#define PD1(c, l) ((c) ? 1 : (why_d1(__LINE__, "not " #c, (l)), 0))
#define PU1(c, l) ((c) ? 1 : (why_u1(__LINE__, "not " #c, (uint64_t)(l)), 0))
#define P0(c) ((c) ? 1 : (why_0(__LINE__, "not " #c), 0))
#define PDX(c, l, r, c0, c1) ((c) ? 1 : (why_dx(__LINE__, "not " #c, (l), (r), (uint64_t)(c0), (uint64_t)(c1)), 0))   /* as PD, with the window (chunk seq, cell index) */
static int ndecl_bad;                    /* the stream's declared-N word is refused: every record carries CG_NDECL (set by run_offline) */
static uint32_t ndecl_n;                 /* the N the case header declares (0 when undeclared) */
static const char *ndecl_state = "not read (online: the per-stream channel is port item 6b)";
static uint32_t cg_keep(uint32_t b)      /* the mutants that remove a checker gate */
{
    if (ndecl_bad) { b |= CG_NDECL; why_u1(__LINE__, "ndecl_bad (the case header's declared N, compared with -N in run_offline)", ndecl_n); }
    return b;
}
/* record kinds and verdicts (word 1) */
enum { RK_STEP = 1, RK_CELL = 2, RK_CHUNK = 3, RK_STAMP = 4, RK_HOOK = 5 };
enum { RV_SEAL = 1, RV_REFUSE = 2, RV_DISCARD = 3, RV_WAIT = 4, RV_INFO = 5 };

typedef chk_cell_t cell_t;               /* tp3chk_eval.h: the cells chk_p2_tick reads are these (r8's own struct {s0, s1, V, A, J}, now the one definition) */
/* C4: the checker's cell and the evaluator's cell are ONE layout, proved at compile time (size and offsets), not by a comment */
_Static_assert(sizeof(cell_t) == 5 * sizeof(double) && offsetof(cell_t, s0) == 0 && offsetof(cell_t, s1) == 8 && offsetof(cell_t, V) == 16 && offsetof(cell_t, A) == 24 && offsetof(cell_t, J) == 32,
               "cell_t is not the evaluator's chk_cell_t {s0, s1, V, A, J}");
typedef struct { double x, v, a, Tx, Tv, Ta, xhi; uint32_t mask, n, win; int k, step, ax; } walk_t;    /* ax = 1: limits axis by axis, V, A and J of the cells are not compared */   /* xhi: the highest position a state of the walk reached (the boundary wait) */   /* win = 1 when a state in a cell-edge window exceeded the stricter cell */
#define CHK_X4_SPANS 4u
typedef struct { int valid, broken, internal_stop; uint64_t sid, last_gidx, last_seal; double x, v, a, Tx, Tv, Ta; int k;
                 int bridge, zero_end, keyed_fifo, bb;
                 uint64_t seam_seq, x4er;
                 double prior_scale, prior_vlim, moving_x; uint64_t bb_seam; double bb_scale, bb_vlim;   /* bb_* = the blend-feed phase's OWN prior authority; prior_scale / prior_vlim / seam_seq belong to the legacy phase alone */
                 int x4; uint64_t x4cfg, x4job, x4pub, x4w4; double x4s, x4vlim; int open; double ov, oa, ox;
                 uint64_t x4q0, x4q1, x4i0, x4i1, x4send; int axes; } chain_t;    /* axes: its HEAD has the mark TP3_X1_AXES */   /* v15: x4 = the HEAD carried a verified X4 record; the identity every entry of the chain must repeat, the applied scale and the vLimit of its latch; the record's sealed chunk seq range and move (iseq) range every walked chunk must lie in */
typedef struct {
    int valid, bridge, stop_walked, bb;
    uint64_t xe, sid, gidx, w11, cfg, L, job, pub, w4, er;
    uint64_t end[3], stop_x, flags, cserial, vserial; uint32_t fr;     /* fr: the frame end[0] and stop_x are in (tp3_frame.h) */
    double scale, vlim;
} srec_t;

static volatile int quit;
static void on_signal(int sig) { (void)sig; quit = 1; }
static long long now_ns(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (long long)t.tv_sec * 1000000000LL + t.tv_nsec; }

/* ---- state ---- */
static tp3_seg_i *si;
static tp3_seg_c *sc;
static tp3_seg_v *sv;
static tp3_seg_s *ss;
static FILE *fo;
static uint64_t nrec;
static int online;
static int have_n;                       /* -N seen (a second one is refused) */
static int have_p;                       /* -P seen (a second one is refused) */
static int exact_period;
static uint32_t decl_p_ns;
static double period_seconds;
static size_t record_bytes = 128u;
static uint32_t decl_p_us;               /* the declared servo period P in us (-P, 1 .. 65535), NO default: 0 = not given = INVALID, the run is refused (rc 2) */
static uint32_t dense_max; static uint64_t n_subns; static double subns_min_h = HUGE_VAL;   /* stop pieces under 1 ns (subns_pieces line) */               /* the largest stop-piece-end count of any window seen, and the g of its entry (summary) */
static uint64_t dense_g;
static uint64_t n_p2_judged, n_p2_nostop;  /* C5: stops judged by the P2 rule (an entry whose stop walk ran with n2 > 0 on the pass that sealed or refused it) and entries whose stop walk ran with NO stop pieces (judged by nothing: the twin skips them too, 293 rows at N = 1) */
#define CHK_NMAX 24u                     /* the contract's declared stop period range is 1 .. 24 (a wider range waits for values of the notes and is never a checker default) */
static uint32_t decl_n = 1;              /* the declared stop period N (-N, REQUIRED, no default: an absent -N is refused): P2''g judges the stop law from tau = (N - 1) ms; at N = 1 tau = 0 */
static int pack_fail;                    /* C4: a record whose cfg id does not fit 32 bits was not written (word 14 cannot take P and N): the run ends with rc 7 */
/* limits */
static int have_lim;
static uint64_t lim_cfg, lim_L;
static double lim[TP3_LIMW];
static int off_ptype;                    /* offline: planner_type for the chunk certificate */
/* cells, chains, records of the current stream epoch xe */
static uint64_t xe_cur;
static int xe_valid;
static cell_t *cells;                    /* every cell of the job, at its place until the job ends; mapped at the start, CHK_NGROW cells more each time it is full (cells_room) */
static uint32_t ncell;
static uint32_t cells_cap, cells_grown, cells_loose; /* how often it grew, and from how many rows on it is not locked in memory: said at the end. A line in the log now would wait for the disk, and realtime for this thread */
#define CHK_NGROW 8192u                  /* 8,192 cells of 40 bytes = 80 pages */
_Static_assert(sizeof(cell_t) == 40u && CHK_NCELL * 40u % 4096u == 0u && CHK_NGROW * 40u % 4096u == 0u, "the cell table is whole pages");
static int cells_map(void)
{
    void *p = mmap(NULL, CHK_NCELL * sizeof(cell_t), PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (p == MAP_FAILED) return 0;
    cells = p;
    cells_cap = CHK_NCELL;
    return 1;
}
static int cells_room(void)              /* 1 = one more cell fits. The table may move here and only here; nobody keeps a pointer into it from one judged record to the next */
{
    if (ncell >= cells_cap) {
        const size_t had = (size_t)cells_cap * sizeof(cell_t), want = had + CHK_NGROW * sizeof(cell_t);
        void *p = mremap(cells, had, want, MREMAP_MAYMOVE);
        if (p == MAP_FAILED && munlock(cells, had) == 0) {      /* the user may not lock more: the table goes on unlocked, a program never ends for that */
            p = mremap(cells, had, want, MREMAP_MAYMOVE);
            if (p != MAP_FAILED && !cells_loose) cells_loose = cells_cap;
        }
        if (p == MAP_FAILED) return 0;
        cells = p;
        cells_cap += CHK_NGROW;
        cells_grown++;
    }
    return 1;
}
/* THE ZERO POINT OF A LONG PATH GOES ALONG (tp3_frame.h). fr_n = the frame of the cells' section in which every position is kept here: that of the last step. The chain of the cells is followed in the numbers they came in:
 * cell_wf, cell_s1 = the frame and the end of the last one kept, cell_nf = the frame of the one judged now; cell_door = the serial of a cell of the next frame: it waits until a step is there; ncell_gone = cells let go */
static uint32_t fr_n, cell_wf, cell_nf;
static double cell_s1;
static uint64_t cell_door, ncell_gone;
static double fr_way(uint32_t from) { return (double)(int32_t)(fr_n - from) * TP3_S_FRAME; }      /* how far the numbers kept lie below those of a frame of the same section */
static uint32_t cell_frame(double s0) { return ncell > 0u ? cell_wf + (tp3_s_follows(cell_s1, s0) == 2 ? 1u : 0u) : 0u; }      /* the frame a cell that starts at s0 is in */
static void cell_store(const cell_t *c)
{
    cell_wf = cell_nf;
    cell_s1 = c->s1 + fr_way(cell_wf);
    cells[ncell++] = *c;
    if (c->A <= 5.0 * CHK_P2_EA || c->J <= 5.0 * CHK_P2_EA / CHK_P2_T) cells_low++;     /* the question of chk_p2_try_low, word for word */
}
static int cells_broken;
static int ent_seen;                     /* rule (F): an entry of this stream epoch was judged (sealed or refused): a further cell is refused */
static chain_t ch[CHK_X4_SPANS];
static uint64_t last_sid;
/* one online SEAL is STAGED by do_entry (its chain, last_sid, seal record and counters are not touched) and committed by ent_commit only after seal_step has released it to Seg-V under a revalidated
 * (RT epoch, stream xe, flux) tuple. A failed revalidation therefore leaves no chain move, no SEAL record and no consumed entry: the entry is judged again. gen_still / gen_defer_note are defined with the seal below */
static int gen_still(int need_xe);
static void gen_defer_note(void);
static struct { int valid; chain_t *slot; chain_t tmp; uint64_t sid, took; int head, land, covj; uint32_t sm, pm, cg; double dx, dv, da; } ent_stg;
static srec_t rtab[CHK_NREC][CHK_X4_SPANS];

/* Preserve each sealed variant of a checkpoint: a newer HEAD at the
 * same grid must not overwrite the still-authorized old prefix's digest. */
static const srec_t *sealed_record(uint64_t xe, uint64_t sid, uint64_t g)
{
    unsigned i;
    for (i = 0; i < CHK_X4_SPANS; i++) {
        const srec_t *r = &rtab[g % CHK_NREC][i];
        if (r->valid == 1 && r->xe == xe && r->sid == sid && r->gidx == g) return r;
    }
    return 0;
}

/* The checker uses one RT snapshot for this pass including stamp_write.
 * Older sids than its first resident sid cannot regain authority. Within that
 * first sid only PLAY can have permanently passed a checkpoint. Preserve every
 * newer variant and every deferred seal until a subsequent retirement. */
static srec_t rest_copy;      /* the step on whose stored stop the axes stand, once a restart from it was accepted. Restarts can be let go before they start (the feed is 0 again), the next one names the same step, and record_room may have
                               * given its record away by then: to it a restart that never played is a newer stream like any other */
static uint64_t room_sn[4];   /* XE, SID, ST, GOLD of the snapshot of the last record_room that found no slot (diagnostic text only) */

/* when no slot is free or retirable by the snapshot, two records still cannot be read again:
 * (1) one whose own sid holds a newer record at this grid: it is >= CHK_NREC (1024) entries behind, more than
 *     the Seg-V ring plus RT's queue can hold unplayed;
 * (2) with RT's queue empty (a stop for Pause), one of a sid older than SN_SID (RT's current stream).
 * A missing record only refuses or skips a stamp; it never accepts anything. */
static srec_t *record_room(const uint64_t *w, const uint64_t *sn)
{
    srec_t *retired = NULL;
    int resident = sn[TP3_SN_XE] == w[1] && sn[TP3_SN_SID] &&
        (sn[TP3_SN_ST] & (3ull << 16)) == (3ull << 16);
    int rest = sn[TP3_SN_XE] == w[1] && sn[TP3_SN_SID] && !(sn[TP3_SN_ST] & (1ull << 16));
    for (unsigned i = 0; i < CHK_X4_SPANS; i++) {
        srec_t *r = &rtab[w[3] % CHK_NREC][i];
        if (!r->valid) return r;
        if (r->valid == 1 && resident && (r->sid < sn[TP3_SN_SID] ||
            (r->sid == sn[TP3_SN_SID] && (sn[TP3_SN_ST] & 255u) == 2u &&
             r->gidx < sn[TP3_SN_GOLD]))) retired = r;
    }
    if (retired) return retired;
    for (unsigned i = 0; i < CHK_X4_SPANS; i++) {
        srec_t *r = &rtab[w[3] % CHK_NREC][i];
        if (r->valid != 1) continue;
        if (rest && r->sid < sn[TP3_SN_SID]) return r;
        for (unsigned k = 0; k < CHK_X4_SPANS; k++) {
            const srec_t *n = &rtab[w[3] % CHK_NREC][k];
            if (n->valid == 1 && n->sid == r->sid && n->gidx >= r->gidx + CHK_NREC) return r;
        }
    }
    room_sn[0] = sn[TP3_SN_XE]; room_sn[1] = sn[TP3_SN_SID]; room_sn[2] = sn[TP3_SN_ST]; room_sn[3] = sn[TP3_SN_GOLD];
    return NULL;
}

/* ( text): the operands of a !seal_room refusal */
static void why_room(const uint64_t *w)
{
    static const char *const slot[CHK_X4_SPANS] = { "!seal_room: slot 0 (sid, gidx)", "!seal_room: slot 1 (sid, gidx)",
                                                    "!seal_room: slot 2 (sid, gidx)", "!seal_room: slot 3 (sid, gidx)" };
    uint64_t used = 0u;
    for (unsigned i = 0; i < CHK_X4_SPANS; i++) used += rtab[w[3] % CHK_NREC][i].valid != 0;
    why_u(__LINE__, "!seal_room: no record slot for the entry (sid, gidx)", w[2], w[3]);
    why_u(__LINE__, "!seal_room: epochs (sn_xe, entry xe)", room_sn[0], w[1]);
    why_u(__LINE__, "!seal_room: snapshot (sn_sid, sn_st)", room_sn[1], room_sn[2]);
    why_u(__LINE__, "!seal_room: snapshot and slots (sn_gold, slots in use)", room_sn[3], used);
    for (unsigned i = 0; i < CHK_X4_SPANS; i++) {
        const srec_t *r = &rtab[w[3] % CHK_NREC][i];
        why_u(__LINE__, slot[i], r->sid, r->gidx);
    }
}

static srec_t *seal_room;

static void remember_seal(srec_t *r, const uint64_t *w, uint64_t w11, uint64_t cfg, uint64_t L)
{
    r->valid = 1; r->xe = w[1]; r->sid = w[2]; r->gidx = w[3];
    r->w11 = w11; r->cfg = cfg; r->L = L;
    r->cserial = w[0];
    r->vserial = atomic_load_explicit(&sv->steps.prod, memory_order_relaxed);
}
/* chunks of the current RT epoch */
static uint64_t ck_epoch = ~0ull, ck_seq, ck_flush_below, ck_serial;
static double ck_prev_s1, ck_horizon, ck_low; static uint32_t ck_wf;     /* tp3_frame.h: ck_prev_s1, ck_wf = the end of the newest sealed chunk as it came and its frame; ck_low = how far below that its numbers are kept */
static double ck_base;                   /* / (a): the path position the sealed-chunk chain starts at (online: s_base at the RT epoch; offline: the first chunk's own s0); a step below it has no geometry */
static int ck_base_set;
static int ck_broken, ck_have;
/* r2: every chunk sealed in this RT epoch, kept for the cells: a cell is sealed only when certified against EVERY sealed chunk it overlaps,
 * the chunks retained from an earlier stream epoch included (re-certify at seal time). A ring of CHK_NCHUNK; when it wraps, a cell that reaches below
 * the end of the newest dropped chunk is refused (CG_CERT): never sealed uncertified. Cleared only at an RT epoch change (RT flushed its chunks). */
#define CHK_NCHUNK 4096u
/*  ( + r2a): a kept chunk also keeps what a later cell and the next chunk's joins need: its kind, its end pose / tangent / curvature, stop_end,
 * seg_end, nmid, iseq, and for a BLEND the index of its polynomial in kblend[] (the blend's g is 0: the cells over it are certified against the polynomial's enclosure, not against g). */
typedef struct { double s0, s1, g[TPN_NAX]; int ptype; uint64_t cfg; int kind, stop_end, seg_end, nmid; uint64_t iseq; uint64_t bid; double endp[TPN_NAX], endt[TPN_NAX], endk[TPN_NAX]; double g1[TPN_NAX], g2[TPN_NAX], kscale;   /* an ARC keeps its per-axis bounds G (= g[]), G1, G2; kscale = the curvature rounding scale of a blend (cmax / H^2), else 0 */
                 double feed; int route; uint64_t seq, er; double Rchk, slide; int rgrp, nrg; double rgs0[TP3_CHUNK_REGIONS];   /* the checker's own |r'| bound of a blend (0 = unknown), its factor of the velocity slider (tp3_rprime.h), the first group its feed counts, the region starts */
                 uint64_t job_seq0, job_iseq0, rows_digest, job_origin; double s1w;       /* s1w: its end as it came (tp3_frame.h) */
                 } kchunk_t;   /* Canonical job range and row digest accumulated only from sealed chunks. */
#define CHK_NBLEND 512u
_Static_assert(CHK_BAX == TPN_NAX, "the checker's blend polynomial has the planner's nine axes");
typedef struct { chk_poly poly; double s0; } kblend_t;
static kblend_t kblend[CHK_NBLEND];
static uint64_t nkb;                     /* blends kept in this RT epoch: kblend[bid % CHK_NBLEND]; a blend older than CHK_NBLEND is lost: a cell over it is refused (never sealed uncertified) */
static uint64_t n_x4_win1, n_x4_win1_ref;   /* the line 1731 single-window path (x4_cap_interval): intervals admitted to one window, intervals refused there; text summary only, zero at start, never reset, never read by a gate */
static uint64_t kb_age_max;              /* the largest nkb - bid any blend certificate used (the retention actually needed; <= CHK_NBLEND whenever it was certified) */
static double first_start[TPN_NAX];      /* r2a B3: the start pose of the intake record of the first chunk of an RT epoch (online); have_first_start = 0 offline */
static int have_first_start;
static kchunk_t ktab[CHK_NCHUNK];
#define CHK_MT_TRAVERSE 1                /* v15: EMC_MOTION_TYPE_TRAVERSE (src/emc/motion/motion_types.h); the intake record's canon_type */
static int io_succ_arc;                  /* (X-1): the intake record of a BLEND's own iseq (its successor move) is an ARC (set by the chunk loop before do_chunk, 0 otherwise; the offline path has no intake records: 0) */
static double io_own[3], io_F[3];        /* of the moves under the piece, by what their feed counts (TP3_RP_GRP_*), HUGE_VAL = none counts that: the lowest feed as LinuxCNC hands it over, true along the move itself; and the lowest F of the program, for a piece across moves (tp3_rprime_feed) */
static double io_ask;                    /* the lowest speed that a line among them asks for along its own way */
static double chk_turn = 1.0;            /* one degree of A B C is so long in the way of a move: a millimetre, in units of the machine */
static double io_end[TPN_NAX], io_tol, io_etol;      /* of the last intake record read: its programmed end, G64 P, G64 E (0 = not given) */
static double chk_rcur, chk_slide = 1.0; /* the checker's own |r'| bound of the blend do_chunk just judged and the factor of the slider on the piece (ktab_add stores them); 0 = none */
static int chk_rgrp_cur = -1;
static uint64_t n_rp_win, n_rp_ref, n_rp_unprov;   /* blend windows judged by the exact check, refused, unprovable (text summary only) */
/* the feed group of one intake record from its programmed words (the same arithmetic as the planner's rp_leg_group) */
static int rp_leg_group(int kind, const EmcPose *st, const EmcPose *en, double turn, double *way)        /* way: of a line, tp3_rprime_way */
{
    int g;
    double d[9];
    d[0] = en->tran.x - st->tran.x; d[1] = en->tran.y - st->tran.y; d[2] = en->tran.z - st->tran.z;
    d[3] = en->a - st->a; d[4] = en->b - st->b; d[5] = en->c - st->c;
    d[6] = en->u - st->u; d[7] = en->v - st->v; d[8] = en->w - st->w;
    g = tp3_rprime_leg_group(kind == TP3_IN_ARC, d);
    *way = kind == TP3_IN_ARC ? 1.0 : tp3_rprime_way(d, g, turn);
    return g;
}
/* contact of the blend-feed phase with the current authority: the speed v is nonpositive, or R v <= C EXACTLY (real product), and v is within a positive vLimit and the cell's V */
static inline int rp_contact(double R, double C, double vl, const cell_t *cell, double v)
{
    return (v <= 0.0 || tp3_exact_product_le(R, v, C)) && !(vl > 0.0 && v > vl) && !(cell && v > cell->V);
}
static int io_kind_last;                 /* (X-1): the kind word of the last intake record intake_of read */
static int io_route = -2;                /* v15: the route folded by intake_of over one chunk's moves: -2 none read yet, -1 bad or mixed, else TP3_X4_ROUTE_* */
static uint64_t io_er;             /* common queued ER of all contributing moves, UINT64_MAX when mixed */
static uint64_t nk;                      /* chunks kept in this RT epoch (ktab[i % CHK_NCHUNK]) */
static int k_lost;
static double k_lost_s1;
static uint64_t k_lost_sec;              /* v28: the section of the newest dropped chunk end k_lost_s1 (ktab is monotone in (job_seq0, s1)) */
static uint64_t off_sec, n_ch_other;     /* v28 offline: -S SEQ0; the chunks of other publog sections, chain checked and not cell certified */
static int off_sec_given;
static unsigned off_nsec;
/* the offline TRAILING predecessor (a chunk of a section after the selected one) lives in this single slot, never in ktab / kblend: after the selected section closed, no trailing chunk or blend
 * can overwrite a selected entry, advance the loss watermark (k_lost*) or move nkb. It carries the endpoint state the successor's join needs (endp / endt / endk / kscale / iseq / nmid / stop_end / seg_end / kind / digest). */
static kchunk_t ktrail;
static int have_trail;
static uint64_t kb_sel0;                 /* the bid of the first blend kept for the selected section; the selected blends are the bids [kb_sel0, nkb) */
static int kb_sel0_set;
/* the newest sealed chunk, the predecessor of the next candidate: the trailing record when one exists, else the newest ktab entry (0 = none) */
static const kchunk_t *k_newest(void)
{
    return have_trail ? &ktrail : (nk > 0u ? &ktab[(nk - 1u) % CHK_NCHUNK] : 0);
}
static int k_newest_stop(void) { const kchunk_t *nw = k_newest(); return nw && nw->stop_end == 1; }
/* does this blend belong to a run of short lines? Asked of its own words and the newest kept chunk (tp3chk_eval.h chk_run_piece) */
static int run_here(const tp3_piece *q)
{
    const kchunk_t *k = k_newest();
    chk_jend e;
    if (!k) return 0;
    e.iseq = k->iseq; e.nmid = k->nmid; e.stop_end = k->stop_end; e.seg_end = k->seg_end;
    return chk_run_piece(&e, q);
}
static double mark_s1;                   /* below: the end of the marked last cell */
/* the kept chunks of section sec are the running indices [*lo, *hi) */
static void sec_range(uint64_t sec, uint64_t *lo, uint64_t *hi)
{
    static uint64_t s_sec, s_nk, s_ser, s_lo, s_hi; static int s_on;        /* the answer stands until the next chunk is kept (ck_serial counts them over all epochs) */
    uint64_t a = nk > CHK_NCHUNK ? nk - CHK_NCHUNK : 0u, b = nk, m;
    if (s_on && s_sec == sec && s_nk == nk && s_ser == ck_serial) { *lo = s_lo; *hi = s_hi; return; }
    while (a < b) { m = a + (b - a) / 2u; if (ktab[m % CHK_NCHUNK].job_seq0 < sec) a = m + 1u; else b = m; }
    *lo = a;
    b = nk;
    while (a < b) { m = a + (b - a) / 2u; if (ktab[m % CHK_NCHUNK].job_seq0 <= sec) a = m + 1u; else b = m; }
    *hi = a; s_sec = sec; s_nk = nk; s_ser = ck_serial; s_lo = *lo; s_hi = a; s_on = 1;
}
/* A planned stop inside the job (stop_end 2). At the end S of every sealed chunk with stop_end 2 an accepted step and its stored stop stay wholly on one side: motion goes beyond S only from an end point at S with
 * speed and acceleration zero. A step may end within the rounding of S while it still moves by a hair, because a stop does not end on a whole step: the next one then ends there, since nothing goes past S from motion. One call judges one step or one stored stop (state 0 to state 1); the path word never decreases inside it (v >= 0 is gated).
 * "At S": the tolerance of a LAND (walk_end, END_L). "Beyond S": past the rounding of the word alone (532 ulp, that END_L allows above its floor). Rest: the rest bounds of every stored stop (walk_end, END_V / END_A). */
static double planned_stop_tol(double x) { const double p = fmax(1.0, fabs(x)); return fmax(1e-9, 532.0 * (nextafter(p, INFINITY) - p)); }      /* the tolerance of a LAND at x */
static int planned_stop_broken(double x0, double v0, double a0, double x1)
{
    uint64_t a, b, hi, i, m;
    const double e = 2.0 * planned_stop_tol(x1);       /* the search is wider than the tests: the tolerance doubles at a power of two */
    if (!cell_sec_set) return 0;
    sec_range(cell_sec, &a, &hi);
    b = hi;
    while (a < b) { m = a + (b - a) / 2u; if (ktab[m % CHK_NCHUNK].s1 < x0 - e) a = m + 1u; else b = m; }
    for (i = a; ; i++) {
        const kchunk_t *k = i < hi ? &ktab[i % CHK_NCHUNK] : (i == hi && have_trail && ktrail.job_seq0 == cell_sec ? &ktrail : 0);
        if (!k || k->s1 > x1 + e) return 0;
        if (k->stop_end != 2) continue;
        const double S = k->s1, p = fmax(1.0, fabs(S)), u = 532.0 * (nextafter(p, INFINITY) - p);
        const int rest = fabs(v0) <= CHK_REST_V && fabs(a0) <= CHK_REST_A && fabs(x0 - S) <= (v0 == 0.0 && a0 == 0.0 ? planned_stop_tol(S) : u);       /* on S but for rounding; a head stands where a stop has put the axes */
        if (x1 > S + u && x0 <= S + u && !rest) {
            why_d(__LINE__, "planned stop inside the job: a step or stored stop goes past the place and has not started at rest there (place, end of the piece run)", S, x1);
            return 1;
        }
    }
}
/* the section a candidate chunk of seq belongs to (the rule of ktab_add): the kept predecessor's unless that one closed its section */
static uint64_t chunk_sec(uint64_t seq)
{
    const kchunk_t *nw = k_newest();                            /* the newest sealed chunk, the trailing record included */
    return nw && nw->stop_end != 1 ? nw->job_seq0 : seq;
}
static int sec_lost(uint64_t sec, double s)                       /* (sec, s) lies at or below the newest dropped chunk end */
{
    return k_lost && (sec < k_lost_sec || (sec == k_lost_sec && s <= k_lost_s1));
}
/* the COVER bound of section sec: the end of its newest sealed chunk. A chunk of another section never covers a position of this one */
static double sec_horizon(uint64_t sec)
{
    uint64_t lo, hi;
    sec_range(sec, &lo, &hi);
    return hi > lo ? ktab[(hi - 1u) % CHK_NCHUNK].s1 : -CHK_BIG;
}
static double cur_horizon(void) { return cell_sec_set ? sec_horizon(cell_sec) : -CHK_BIG; }
/* (sec, s) below the sealed horizon (incl: or at it): no chunk still to come holds it */
static int sec_below(uint64_t sec, double s, int incl)
{
    const kchunk_t *nw = k_newest();                            /* the newest sealed chunk, the trailing record included */
    if (nw && sec != nw->job_seq0) return sec < nw->job_seq0;
    return incl ? s <= ck_horizon : s < ck_horizon;
}
/* the next chunk: the frame of its numbers, and how far they lie above those kept for its section (TP3_S_FRAME below 0: it is ahead) */
static uint32_t chunk_frame(void) { return k_newest_stop() ? 0u : ck_wf + (ck_prev_s1 >= TP3_S_WRAP ? 1u : 0u); }
static double chunk_way(uint64_t seq) { return (double)(int32_t)((cell_sec_set && chunk_sec(seq) == cell_sec ? fr_n : 0u) - chunk_frame()) * TP3_S_FRAME; }
static const kchunk_t *k_by_seq(uint64_t sec, uint64_t seq)
{
    const uint64_t back = nk > 0u ? ktab[(nk - 1u) % CHK_NCHUNK].seq - seq : 0u;
    const kchunk_t *k = nk > 0u && back < nk && back < CHK_NCHUNK ? &ktab[(nk - 1u - back) % CHK_NCHUNK] : 0;
    return k && k->seq == seq && k->job_seq0 == sec ? k : 0;
}
static void frame_next(void)            /* a step of the next frame is here: every position of the section goes down by TP3_S_FRAME; cells that end more than half a frame below the new zero point are let go */
{
    uint64_t lo, hi, i;
    uint32_t gone = 0u, k;
    int r;
    while (gone + 1u < ncell && cells[gone].s1 < 0.5 * TP3_S_FRAME) gone++;
    for (k = 0u; k < gone; k++)
        if (cells[k].A <= 5.0 * CHK_P2_EA || cells[k].J <= 5.0 * CHK_P2_EA / CHK_P2_T) cells_low--;    /* cell_store */
    ncell -= gone;
    ncell_gone += gone;
    memmove(cells, cells + gone, (size_t)ncell * sizeof cells[0]);
    for (k = 0u; k < ncell; k++) { cells[k].s0 -= TP3_S_FRAME; cells[k].s1 -= TP3_S_FRAME; }
    sec_range(cell_sec, &lo, &hi);
    for (i = lo; i < hi; i++) {
        kchunk_t *q = &ktab[i % CHK_NCHUNK];
        q->s0 -= TP3_S_FRAME;
        q->s1 -= TP3_S_FRAME;
        for (r = 0; r < q->nrg; r++) q->rgs0[r] -= TP3_S_FRAME;
        if (q->kind == TP3_PIECE_BLEND && nkb - q->bid <= CHK_NBLEND) kblend[q->bid % CHK_NBLEND].s0 -= TP3_S_FRAME;
    }
    if (hi > lo && hi == nk) ck_horizon -= TP3_S_FRAME;         /* the newest chunk is one of them */
    if (k_lost && k_lost_sec == cell_sec) k_lost_s1 -= TP3_S_FRAME;
    mark_s1 -= TP3_S_FRAME;
    for (k = 0u; k < CHK_X4_SPANS; k++) {
        ch[k].x -= TP3_S_FRAME;
        ch[k].ox -= TP3_S_FRAME;
        ch[k].moving_x -= TP3_S_FRAME;
        ch[k].k = (uint32_t)ch[k].k > gone ? ch[k].k - (int)gone : 0;
    }
    fr_n++;
    cell_door = 0u;
}
/* The cell section key (spec 4.2; word = the job's first chunk seq + 1, 0 = never written). 0 = accepted (latched), CHK_SEC_WAIT = leave the cell in the ring, CG_SECKEY = refused.
 * A chunk is sealed only when cells cover it, so the cells of a new section arrive BEFORE its first chunk is sealed: a key naming exactly the next chunk to seal, at a section
 * boundary, is accepted. A later chunk waits only while the previous section is still being sealed; at a boundary it names no section start and is refused. */
#define CHK_SEC_WAIT 0xFFFFFFFFu
static uint32_t sec_key_gate(uint64_t key)
{
    uint64_t x, lo, hi;
    if (cell_sec_set) return WU(key != cell_sec_key, key, cell_sec_key) ? CG_SECKEY : 0u;
    if (WUT(key == 0u, "key == 0: the cell section key was never written (key, first lawful key)", key, 1u)) return CG_SECKEY;
    if (cell_sec_last_set && WUT(key <= cell_sec_last + 1u, "key <= cell_sec_last + 1: a stale key, sections only advance (key, last latched key)", key, cell_sec_last + 1u)) return CG_SECKEY;
    x = key - 1u;
    if (x >= ck_seq) {                                          /* the named chunk is not sealed yet */
        const kchunk_t *nw = k_newest();                        /* the newest sealed chunk, the trailing record included */
        const int boundary = !nw || nw->stop_end == 1;
        if (x == ck_seq) {
            if (WUT(!boundary, "key names a chunk that continues the open section (named seq, next seq to seal)", x, ck_seq)) return CG_SECKEY;
        } else {
            if (!boundary) return CHK_SEC_WAIT;
            why_u(__LINE__, "key names a chunk beyond the next section start (named seq, next seq to seal)", x, ck_seq);
            return CG_SECKEY;
        }
    } else {
        sec_range(x, &lo, &hi);
        if (WUT(sec_lost(x, -CHK_BIG) || !(hi > lo) || ktab[lo % CHK_NCHUNK].seq != x, "no kept chunk with seq = job_seq0 = key - 1 (named seq, next seq to seal)", x, ck_seq)) return CG_SECKEY;
    }
    cell_sec = x;
    cell_sec_key = key;
    cell_sec_set = 1;
    cell_sec_last = x;
    cell_sec_last_set = 1;
    return 0u;
}
/* r2: the configuration epoch the cells of this stream epoch were derived under; every later cell and every step must match it */
static uint64_t cells_cfg;
/* stamp */
static uint64_t st_seq, st_serial;
static uint64_t active_cycles;           /* cycles since X2 ACTIVE was first seen in this xe (the --stall origin) */
static int seen_active;
/* counters */
static uint64_t n_ch_seal, n_ch_ref, n_ch_disc, n_ch_wait, n_ce_seal, n_ce_ref, n_ce_disc, n_cell_clamp, n_st_seal, n_st_ref, n_st_disc, n_st_wait, n_cover_wait, n_st_cov;
static uint64_t n_ts_skip;               /* FIX-C: kept chunks the window cover skipped at a table start (an exact stop at or below it: an earlier job); information, not a gate; counters are never reset (as n_cell_clamp) */
static uint64_t n_stamp, n_stamp_skip, n_lim_bad, n_snap_torn, n_cycles, n_late;
static long long work_max_ns;
/* a BOUNDED PORTION per online pass. The chunk, cell and step drains stop before a further item once the pass is CHK_PASS_BUDGET_NS past its t0; the item stays in
 * its ring (cons not advanced) and the next pass takes it. Each drain judges at least one item when it has one (no starvation). A later drain never runs behind an earlier drain that
 * was cut: a step entry is judged only in a pass whose chunk and cell drains both ran to their own end. No judgment, gate or verdict is changed. Offline passes do not use these drains. */
#define CHK_PASS_BUDGET_NS 400000LL      /* a constant: it does not grow with the servo period or with the checker cycle */
static long long pass_deadline = INT64_MAX;
static int pass_cut;                     /* the last drain sequence stopped on the portion */
static int cells_behind;                 /* the cell drain was cut: the cells finish before another chunk is judged */
static unsigned long long n_pass_cut;
static int pass_over(void) { return now_ns() >= pass_deadline; }
static char off_inputs[512];            /* the offline run's input hashes and verdict line, printed by summary */
/* the entry being held (a WAIT): it is logged once */
static uint64_t wait_idx = ~0ull;
static int stream_closed;                    /* the stream epoch is CLOSED: no further cell can come (offline: all cells loaded; the hook feed: the last cell delivered; online: a LAND entry judged or published ahead in the ring, or the producer's last-cell mark sealed (cells_online), which under -J also closes a code-4 section (no LAND) once its last cell is sealed (Line C N-1); without -J a code-4 section never closes it). An entry whose walk reaches the table end H of the DELIVERED cells waits until then (the boundary wait), a LAND entry never does */
static int closed_mark;                      /* ( fix 1): online, the epoch was closed by the producer's last-cell mark (Seg-C cells.pad1[0]); a cell consumed after it is a stream FAULT */
static int mark_pend, open_seen;     /* the last-cell mark of this stream epoch (mark_s1: its cell's end); an entry of an open job was seen */
static int st_closed(void);                  /* tp3chk_open.h */
static uint64_t n_mark_fault;                /* cells consumed after a mark-closure (any epoch): > 0 = the run can never end CERTIFIED (the summary's stream epoch reads FAULT) */
static uint64_t n_internal_incomplete;       /* lost chains with a marked stop still waiting for its exact successor */
static uint64_t n_xe_closed, n_xe_open, xe_open_first;   /* per stream epoch closure receipt: earlier stream epochs (before the current one) that ended closed / with data but NOT closed, and the first such xe */
#include "tp3chk_ax.h"
#include "tp3chk_eprec.h"                /* CHK_NEPREC, chk_eprec, eprec[]: the per stream epoch closure receipts, a fixed ring with a spill file */
/* a receipt is written out when its ring slot is reused and is printed at the end like the ring's; only a receipt that cannot be
 * written or read back is lost (n_eprec_over; a reader refuses it). */
static uint64_t n_eprec, n_eprec_over, n_xe_empty;   /* receipts stored (the total), receipts lost (refused by the reader), earlier epochs that ended with no data and not closed */
static uint64_t ep_st_n, ep_st_first, ep_st_last, ep_st_fh, ep_st_lh, n_st_foreign;   /* ( sealed): the stamps of the CURRENT stream epoch (checker thread only; stamp_write adds, epoch_reset stores and clears); stamps whose snapshot xe != xe_cur */
static uint64_t n_rec_wfail;            /* record-file writes that did not complete (fwrite != 1); with od_lost the reclog_v 1 loss receipt (checker thread only) */
static int st_raw;                          /* set only around the RK_STAMP vlog: the FILE record (not the Seg-S log) carries the stamp hash inputs */
static uint64_t st_raw_w8, st_raw_w9, st_raw_w10;   /* snap_ns, pub_ns, digest d of that stamp (record words 8, 9, 10; were the 0.0 dx / dv / da) */
static int cells_loading;                    /* the offline initial cell load (all cells first): the closed table may still be LOADED; after it a cell is refused */
static uint64_t n_bnd_wait, wait_g, n_still_wait, still_wait_g;   /* entries that waited at the table end (once each); the g of the entry now waiting; entries still waiting at the end of the run (loud) and the first one's g */
static int sched_fifo;

/* ---- (-R): the RAM verdict log, the play-window flag, the record's readings and the probe ---- */
typedef struct { long long t0, t1, work, cpu, ival, pw, wrq, srq; long wnv, wni, wmn, wmj, snv, sni, smn, smj; uint64_t recs; int late; } od_row;
typedef struct { long vmlck, vmrss, vmsize, vmdata, maps, mn, mj, srss, slck; long long syscw; } od_snap;
#define OD_PRB 4096u
static int od_r, od_play, od_lock_rc, od_lock_errno, od_fdss = -1;
static unsigned char *od_buf;                                    /* the verdict log during the loop: od_cap bytes, od_n used */
static size_t od_cap, od_n;
static unsigned long long od_lost, od_wplay;                     /* bytes dropped (buffer full); file writes asked for inside the window (wanted 0) */
static od_row *od_tab, od_max;
static unsigned od_rows, od_tlost;
static unsigned long long od_cyc;
static od_snap od_s0, od_s1;
static FILE *od_fb;                                              /* the record OUT.chk.bnd */
static struct rusage od_ru0, od_ru1;                             /* at this cycle's start / at the previous cycle's end */
static long long od_c0, od_q0, od_q1, od_pt0, od_pwork;
static uint64_t od_rec0;
/* ---- : the snapshot-read retry's constants, counters and table ---- */
#define CHK_SNAP_LIM_NS 250000LL                                 /* the retry's limit, from the cycle's t0 */
#define CHK_SNAP_PAUSE_NS 5000LL                                 /* from a failed read's start to the next read's start (a spin) */
#define OD_YPRB 4096u
typedef struct { long long t0, el; uint32_t tries, plant; int exh; } od_yrow;
static uint64_t n_snap_retry, n_snap_rcyc, n_snap_exh, n_snap_empty, snap_rmax;
static long long snap_rmax_ns;
static int snap_seen;                                            /* a consistent snapshot was read once */
static od_yrow *od_ytab;
static unsigned od_yrows, od_ylost;
static void snap_note(long long t0, long long el, uint32_t tries, uint32_t plant, int exh)   /* one cycle with a retry or an exhaustion: counted; a row under -R */
{
    od_yrow y;
    n_snap_retry += tries;
    if (tries) n_snap_rcyc++;
    if (exh) n_snap_exh++;
    if (tries > snap_rmax) snap_rmax = tries;
    if (el > snap_rmax_ns) snap_rmax_ns = el;
    if (!od_ytab) return;
    y.t0 = t0; y.el = el; y.tries = tries; y.plant = plant; y.exh = exh;
    if (od_yrows < OD_YPRB) od_ytab[od_yrows++] = y; else od_ylost++;
}

static long long od_tcpu(void) { struct timespec t; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t); return (long long)t.tv_sec * 1000000000LL + t.tv_nsec; }
static long long od_rq(void)                                     /* the thread's run_delay ns (schedstat field 2), -1 unread */
{
    char b[128], *p;
    ssize_t n;
    if (od_fdss < 0) return -1;
    n = pread(od_fdss, b, sizeof b - 1, 0);
    if (n <= 0) return -1;
    b[n] = 0;
    p = strchr(b, ' ');
    return p ? strtoll(p + 1, 0, 10) : -1;
}
static long long od_d(long long a, long long b) { return a >= 0 && b >= 0 ? a - b : -1; }
static void od_put(const void *r, size_t n)                      /* one verdict record to the RAM log */
{
    if (od_n + n > od_cap) { od_lost += n; return; }
    memcpy(od_buf + od_n, r, n);
    od_n += n;
}
static void od_begin(void)                                       /* the cycle's start, just after its wait: the wait's deltas end here */
{
    getrusage(RUSAGE_THREAD, &od_ru0);
    od_c0 = od_tcpu();
    od_q0 = od_rq();
    od_rec0 = nrec;
}
static void od_end(long long t0, long long t1, int late)          /* the cycle's end: one probe row if its work or its start-to-start interval is >= 2.5 ms */
{
    struct rusage r;
    long long c = od_tcpu(), q;
    od_row w;
    getrusage(RUSAGE_THREAD, &r);
    q = od_rq();
    w.t0 = t0; w.t1 = t1; w.work = t1 - t0; w.cpu = c - od_c0; w.ival = t0 - od_pt0; w.pw = od_pwork;
    w.wnv = r.ru_nvcsw - od_ru0.ru_nvcsw; w.wni = r.ru_nivcsw - od_ru0.ru_nivcsw; w.wmn = r.ru_minflt - od_ru0.ru_minflt; w.wmj = r.ru_majflt - od_ru0.ru_majflt;
    w.snv = od_ru0.ru_nvcsw - od_ru1.ru_nvcsw; w.sni = od_ru0.ru_nivcsw - od_ru1.ru_nivcsw; w.smn = od_ru0.ru_minflt - od_ru1.ru_minflt; w.smj = od_ru0.ru_majflt - od_ru1.ru_majflt;
    w.wrq = od_d(q, od_q0); w.srq = od_d(od_q0, od_q1);
    w.recs = nrec - od_rec0; w.late = late;
    od_cyc++;
    if (w.work >= 2500000LL || w.ival >= 2500000LL) { if (od_rows < OD_PRB) od_tab[od_rows++] = w; else od_tlost++; }
    if (w.work > od_max.work) od_max = w;
    od_pt0 = t0; od_pwork = w.work; od_ru1 = r; od_q1 = q;
}
static int od_file(const char *path, char *buf, size_t cap)      /* open / read / close into the caller's buffer (no stdio, no heap); -1 = not readable */
{
    int fd = open(path, O_RDONLY);
    size_t t = 0;
    ssize_t n;
    if (fd < 0) return -1;
    while (t + 1 < cap && (n = read(fd, buf + t, cap - 1 - t)) > 0) t += (size_t)n;
    close(fd);
    buf[t] = 0;
    return (int)t;
}
static long od_kv(const char *buf, const char *key) { const char *p = strstr(buf, key); return p ? atol(p + strlen(key)) : -1; }
static long od_maps(void)
{
    char b[4096];
    int fd = open("/proc/self/maps", O_RDONLY);
    long c = 0;
    ssize_t n, j;
    if (fd < 0) return -1;
    while ((n = read(fd, b, sizeof b)) > 0) for (j = 0; j < n; j++) c += b[j] == '\n';
    close(fd);
    return c;
}
static void od_snapf(od_snap *s)                                 /* the record's boundary reading: never inside the window */
{
    char b[8192];
    struct rusage ru;
    s->vmlck = s->vmrss = s->vmsize = s->vmdata = s->mn = s->mj = s->srss = s->slck = -1;
    s->syscw = -1;
    if (od_file("/proc/self/status", b, sizeof b) > 0) { s->vmlck = od_kv(b, "\nVmLck:"); s->vmrss = od_kv(b, "\nVmRSS:"); s->vmsize = od_kv(b, "\nVmSize:"); s->vmdata = od_kv(b, "\nVmData:"); }
    s->maps = od_maps();
    if (getrusage(RUSAGE_SELF, &ru) == 0) { s->mn = ru.ru_minflt; s->mj = ru.ru_majflt; }
    if (od_file("/proc/self/io", b, sizeof b) > 0) { long v = od_kv(b, "\nsyscw:"); s->syscw = v; }
    if (od_file("/proc/self/smaps_rollup", b, sizeof b) > 0) { s->srss = od_kv(b, "\nRss:"); s->slck = od_kv(b, "\nLocked:"); }
}
static void __attribute__((noinline)) od_stack(void) { volatile unsigned char s[256 * 1024]; size_t k; for (k = 0; k < sizeof s; k += 1024) s[k] = 0; }
static int od_setup(void)                                        /* before mlockall: the RAM log and the probe table, allocated and touched */
{
    od_buf = (unsigned char *)malloc(od_cap);
    od_tab = (od_row *)calloc(OD_PRB, sizeof *od_tab);
    od_ytab = (od_yrow *)calloc(OD_YPRB, sizeof *od_ytab);
    if (!od_buf || !od_tab || !od_ytab) return -1;
    memset(od_buf, 0, od_cap);
    memset(od_tab, 0, OD_PRB * sizeof *od_tab);
    memset(od_ytab, 0, OD_YPRB * sizeof *od_ytab);
    od_fdss = open("/proc/thread-self/schedstat", O_RDONLY);
    return 0;
}
static void od_warm(void)                                        /* after mlockall: the stack and every call of the probe and the loop, once */
{
    struct timespec z = { 0, 0 };
    unsigned char t[64];
    od_stack();
    od_begin();
    (void)od_tcpu();
    (void)od_rq();
    memset(t, 0, sizeof t);
    od_put(t, 0);
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &z, 0);       /* an absolute time in the past: returns at once */
    (void)now_ns();
}
static void od_open(void)                                        /* the window opens: the start reading, then the probe's base (od_pt0 is set by the caller) */
{
    od_snapf(&od_s0);
    od_play = 1;
    getrusage(RUSAGE_THREAD, &od_ru1);
    od_q1 = od_rq();
    od_pwork = 0;
}
static void od_close(void)                                       /* the window closes: the end reading; then (outside it) the log to OUT.chk and the record */
{
    unsigned k;
    const od_snap *s[2] = { &od_s0, &od_s1 };
    od_play = 0;
    od_snapf(&od_s1);
    if (fo && od_n && fwrite(od_buf, od_n, 1, fo) != 1) n_rec_wfail += od_n / record_bytes;   /* the buffered records that did not reach the file are counted (reclog_v 1 wfail), never silent */
    if (why_tn) fwrite(why_text, 1, why_tn, stderr);            /* the refusal text held during the window, written after it */
    if (why_tlost) fprintf(stderr, "tp3chk: why text lost %llu bytes (RAM buffer of %zu full during the play window)\n", why_tlost, sizeof why_text);
    why_tn = 0u;
    if (!od_fb) return;
    fprintf(od_fb, "TP3CHK-BUNDLE 2 cap %zu\n", od_cap / record_bytes);   /* 2 = + the snap line and the retry table */
    fprintf(od_fb, "lock rc %d errno %d\n", od_lock_rc, od_lock_errno);
    fprintf(od_fb, "log cap %zu used %zu lost %llu\n", od_cap, od_n, od_lost);
    fprintf(od_fb, "wplay %llu\n", od_wplay);
    for (k = 0; k < 2; k++)
        fprintf(od_fb, "%s vmlck %ld vmrss %ld vmsize %ld vmdata %ld maps %ld minflt %ld majflt %ld syscw %lld srss %ld slck %ld\n", k ? "end" : "start", s[k]->vmlck,
                s[k]->vmrss, s[k]->vmsize, s[k]->vmdata, s[k]->maps, s[k]->mn, s[k]->mj, s[k]->syscw, s[k]->srss, s[k]->slck);
    fprintf(od_fb, "probe cap %u rows %u lost %u cycles %llu\n", OD_PRB, od_rows, od_tlost, od_cyc);
    for (k = 0; k <= od_rows; k++) {
        const od_row *w = k < od_rows ? &od_tab[k] : &od_max;
        fprintf(od_fb, "%s %lld %lld %lld %lld %lld %lld %ld %ld %ld %ld %lld %ld %ld %ld %ld %lld %llu %d\n", k < od_rows ? "C" : "max", w->t0, w->t1, w->work, w->cpu, w->ival,
                w->pw, w->wnv, w->wni, w->wmn, w->wmj, w->wrq, w->snv, w->sni, w->smn, w->smj, w->srq, (unsigned long long)w->recs, w->late);
    }
    fprintf(od_fb, "snap lim_ns %lld pause_ns %lld retries %llu rcycles %llu rmax %llu rmax_ns %lld exhausted %llu empty %llu skipped %llu\n", CHK_SNAP_LIM_NS,
            CHK_SNAP_PAUSE_NS, (unsigned long long)n_snap_retry, (unsigned long long)n_snap_rcyc, (unsigned long long)snap_rmax, snap_rmax_ns,
            (unsigned long long)n_snap_exh, (unsigned long long)n_snap_empty, (unsigned long long)n_snap_torn);
    fprintf(od_fb, "retry cap %u rows %u lost %u\n", OD_YPRB, od_yrows, od_ylost);
    for (k = 0; k < od_yrows; k++)
        fprintf(od_fb, "Y %lld %lld %u %u %s\n", od_ytab[k].t0, od_ytab[k].el, od_ytab[k].tries, od_ytab[k].plant, od_ytab[k].exh ? "exh" : "ok");
    fprintf(od_fb, "TP3CHK-BUNDLE-END\n");
    fflush(od_fb);
}

static int wait_force;                                          /* test hook only sets it (--waitpass): the COVER wait applies to an offline pass too; always 0 in the product */

/* ---- the verdict log: Seg-S (overwrite ring) and the -o file; 16 words, w0 = w15 = record number + 1
 * 1 kind | verdict << 8 | 2 epoch (xe; chunks: RT epoch) | 3 sid (chunk: seq, cell: cand cseq) | 4 gidx (chunk: iseq) | 5 step mask | stop mask << 16 | checker gates << 32 |
 * 6 checker serial (step / cell: Seg-V position + 1; chunk: cserial; stamp: serial) | 7 Seg-C index | 8 .. 10 join |dx|, |dv|, |da| (bits) | 11 sealed W11 / checksum |
 * 12 flags | n1 << 16 | n2 << 32 (cell: clamp bits) | 13 CLOCK_MONOTONIC ns | 14 cfg_id ---- */
/* the JUDGE REFUSAL WORD. Every REFUSE verdict of the online judge (a step, a cell or a chunk of the live epoch; DISCARD and WAIT never) stores ONE 64-bit word in Seg-V steps.hb BEFORE
 * its log record is written (vlog is the one sink of all verdicts, so no judging function is touched and the signal never waits for the log): bits 63..32 E = the executor epoch counter (cell, step: xe_cur >> 32; chunk: ck_epoch = RT's rt_epoch), bits 31..24
 * G = the generation (xe_cur & 0xFF when it belongs to the same E, else 0), bits 23..20 kind (RK_STEP 1, RK_CELL 2, RK_CHUNK 3), bits 19..0 count (1 .. 0xFFFFF, wraps to 1; restarts at 1 only when E changes, a generation change does not restart it; G is information only). Layout and reader: tp3_x1_shm.h, tp3_x3.c judge_word.
 * Worst delay from the verdict to the store: none beyond the judge's own cycle (the store is the first statement of the verdict's log call). Offline (no Seg-S) nothing is stored. */
static uint64_t jr_cnt, jr_epoch;
static int jr_have;
static void jr_signal(uint32_t kind)
{
    uint64_t E, G, w;
    if (!sv) return;
    if (kind != RK_CHUNK && !xe_valid) return;
    E = (kind == RK_CHUNK) ? (ck_epoch & 0xFFFFFFFFull) : (xe_cur >> 32);   /* a chunk: ck_epoch = RT's rt_epoch, the live epoch chunks_online compares (never the chunk's own field: a corrupt chunk has none to trust); a cell or step: xe_cur, a REFUSE only when the record equals it */
    G = (xe_valid && (xe_cur >> 32) == E) ? (xe_cur & 0xFFull) : 0u;      /* the generation of the live stream epoch: INFORMATION ONLY (RT never compares it); a fresh epoch is generation 0 (tp3_x3_set_epoch) */
    if (!jr_have || jr_epoch != E) { jr_have = 1; jr_epoch = E; jr_cnt = 0u; }   /* the count restarts ONLY when the epoch counter E changes, as RT's does */
    jr_cnt = (jr_cnt % 0xFFFFFull) + 1u;
    w = (E << 32) | (G << 24) | ((uint64_t)(kind & 0xFu) << 20) | jr_cnt;
    atomic_store_explicit(&sv->steps.hb, w, memory_order_release);
}

/* one text line per recorded refusal site of a REFUSE verdict (stderr; under -R held in RAM until od_close) */
static void why_put(const char *s, size_t n)
{
    if (od_play) {
        if (why_tn + n <= sizeof why_text) { memcpy(why_text + why_tn, s, n); why_tn += n; }
        else why_tlost += n;
    } else if (n) {
        fwrite(s, 1, n, stderr);
    }
}
#define WHY_CAT(...) do { int m_ = snprintf(b + n, sizeof b - 1u - n, __VA_ARGS__); if (m_ > 0) n = n + (size_t)m_ < sizeof b - 1u ? n + (size_t)m_ : sizeof b - 2u; } while (0)
static void why_emit(uint64_t rec, uint32_t kind, uint64_t ep, uint64_t sid, uint64_t g, uint32_t sm, uint32_t pm, uint32_t cg)
{
    char b[1024];
    size_t n;
    unsigned i;
    for (i = 0; i < why_n; i++) {
        const chk_why_t *e = &why_tab[i];
        n = 0u;
        WHY_CAT("tp3chk: why rec %llu kind %u ep %llu sid %llu g %llu at tp3chk.c:%d part \"%s\"", (unsigned long long)rec, kind, (unsigned long long)ep,
                (unsigned long long)sid, (unsigned long long)g, e->line, e->part);
        if (e->kind == 'd') WHY_CAT(" L 0x%016llx (%.17g) R 0x%016llx (%.17g)", (unsigned long long)e->l, chk_bitsd(e->l), (unsigned long long)e->r, chk_bitsd(e->r));
        else if (e->kind == 'u') WHY_CAT(" L 0x%llx (%llu) R 0x%llx (%llu)", (unsigned long long)e->l, (unsigned long long)e->l, (unsigned long long)e->r, (unsigned long long)e->r);
        else if (e->kind == 'D') WHY_CAT(" L 0x%016llx (%.17g) pair one", (unsigned long long)e->l, chk_bitsd(e->l));
        else if (e->kind == 'U') WHY_CAT(" L 0x%llx (%llu) pair one", (unsigned long long)e->l, (unsigned long long)e->l);
        else WHY_CAT(" pair none (evidence gap: no operand words at this part)");
        if (e->pc >= 0) WHY_CAT(" piece %s[%d]", (e->pc & 0x20000) ? "STOP" : "STEP", e->pc & 0xffff);
        if (e->ctx) WHY_CAT(" chunk seq %llu cell %lld", (unsigned long long)e->c0, e->c1 == UINT64_MAX ? -1LL : (long long)e->c1);
        if (e->rep) WHY_CAT(" repeats %u", e->rep);
        if (cell_sec_set) WHY_CAT(" sec %llu", (unsigned long long)cell_sec);
        b[n++] = '\n';
        why_put(b, n);
    }
    if (!why_n && ((cg & ~why_prop) || sm || pm)) {          /* a refusal that only carries an earlier one (why_prop) has its line at the record that broke the chain */
        n = 0u;
        WHY_CAT("tp3chk: why rec %llu kind %u ep %llu sid %llu g %llu no refusal site recorded (evidence gap) step 0x%04x stop 0x%04x cg 0x%08x",
                (unsigned long long)rec, kind, (unsigned long long)ep, (unsigned long long)sid, (unsigned long long)g, sm & 0xFFFFu, pm & 0xFFFFu, cg);
        b[n++] = '\n';
        why_put(b, n);
    }
    if (rp_diag.set) {                                            /* the line, 17 significant digits */
        static const char *const gn[3] = { "XYZ", "UVW", "ABC" };
        n = 0u;
        WHY_CAT("tp3chk: why rec %llu kind %u ep %llu sid %llu g %llu blend feed cap %s: chunk %llu region %d [%.17g, %.17g] group %s |r'| bound %.17g stream speed %.17g published feed cap %.17g authority %s walk %s piece %d",
                (unsigned long long)rec, kind, (unsigned long long)ep, (unsigned long long)sid, (unsigned long long)g, rp_diag.unprov ? "unprovable" : "exceeded", (unsigned long long)rp_diag.seq,
                rp_diag.region, rp_diag.rs0, rp_diag.rs1, rp_diag.grp >= 0 && rp_diag.grp < 3 ? gn[rp_diag.grp] : "none", rp_diag.R, rp_diag.v, rp_diag.C, rp_diag.prior ? "prior" : "current", rp_diag.stop ? "stop" : "step", rp_diag.piece);
        b[n++] = '\n';
        why_put(b, n);
    }
    if (why_lost) {
        n = 0u;
        WHY_CAT("tp3chk: why rec %llu lost %u further sites (table of %u full)", (unsigned long long)rec, why_lost, CHK_WHY_N);
        b[n++] = '\n';
        why_put(b, n);
    }
}
#undef WHY_CAT

static void vlog(uint32_t kind, uint32_t verdict, uint64_t ep, uint64_t sid, uint64_t g, uint32_t sm, uint32_t pm, uint32_t cg, uint64_t serial, uint64_t cidx,
                 double dx, double dv, double da, uint64_t w11, uint64_t fl)
{
    uint64_t r[16];
    if (ss && verdict == RV_REFUSE && (kind == RK_STEP || kind == RK_CELL || kind == RK_CHUNK)) jr_signal(kind);   /* the signal first, the record after */
    r[0] = nrec + 1u;
    r[1] = (uint64_t)kind | ((uint64_t)verdict << 8);
    r[2] = ep;
    r[3] = sid;
    r[4] = g;
    r[5] = (uint64_t)(sm & 0xFFFFu) | ((uint64_t)(pm & 0xFFFFu) << 16) | ((uint64_t)cg << 32);
    r[6] = serial;
    r[7] = cidx;
    r[8] = chk_dbits(dx);
    r[9] = chk_dbits(dv);
    r[10] = chk_dbits(da);
    r[11] = w11;
    r[12] = fl;
    r[13] = (uint64_t)now_ns();
    r[14] = lim_cfg;
    r[15] = r[0];
    if (ss) {
        volatile uint64_t *d = (volatile uint64_t *)&ss->clog.rec[nrec % TP3_CHK_LOG][0];
        unsigned k;
        d[0] = 0;
        atomic_thread_fence(memory_order_release);
        for (k = 1; k < 15u; k++) d[k] = r[k];
        atomic_thread_fence(memory_order_release);
        d[15] = r[15];
        d[0] = r[0];
        atomic_store_explicit(&ss->clog.prod, nrec + 1u, memory_order_release);
    }
    if (fo) {                                                   /* under -R the RAM log; a file write inside the window is counted */
        uint64_t rf[17];                                        /* F4: the declared stop period N is written into EVERY record of the file, N = 1 included: word 14 bits 48 .. 63 (cfg_id is a small counter); the Seg-S log keeps word 14 as it was */
        memcpy(rf, r, sizeof r);
        rf[16] = decl_p_ns;
        if (st_raw && kind == RK_STAMP) { rf[8] = st_raw_w8; rf[9] = st_raw_w9; rf[10] = st_raw_w10; }   /* file only, same 128 B record */
        if (TP3CHK_MUT != 150 && (rf[14] >> 32) != 0u) {                           /* C4: fail closed: the cfg id must fit 32 bits before word 14 takes P and N; the record is NOT written and the run ends with rc 7 */
            if (!pack_fail) fprintf(stderr, "tp3chk: the cfg id 0x%llx does not fit 32 bits: word 14 cannot take P and N: refused\n", (unsigned long long)rf[14]);
            pack_fail = 1;
        } else {
            rf[14] |= (uint64_t)decl_n << 48 | (uint64_t)decl_p_us << 32;   /* word 14: bits 48 .. 63 N, bits 32 .. 47 P in us; the cfg id is word 14 & 0xFFFFFFFF */
            if (od_buf) od_put(rf, record_bytes);
            else { if (od_play) od_wplay++; if (fwrite(rf, record_bytes, 1, fo) != 1) n_rec_wfail++; }   /* a short write is counted (reclog_v 1), never silent */
        }
    }
    if (!online)
        printf("V %llu kind %u verdict %u ep %llu sid %llu g %llu step 0x%04x stop 0x%04x cg 0x%08x serial %llu\n", (unsigned long long)r[0], kind, verdict,
               (unsigned long long)ep, (unsigned long long)sid, (unsigned long long)g, sm & 0xFFFFu, pm & 0xFFFFu, cg, (unsigned long long)serial);
    if (verdict == RV_REFUSE) why_emit(r[0], kind, ep, sid, g, sm, pm, cg); else if (dev_mode && kind == RK_STEP && verdict == RV_SEAL) dev_report(g, sm, pm, cg, fl);   /* after the signal and the record; text only */
    why_reset();                                                /* every verdict ends the judgment: lines of a pass that did not refuse are dropped */
    nrec++;
}

/* ---- limits ---- */
static uint64_t lim_hash(const double *l)
{
    uint64_t h = CHK_FNV0;
    unsigned i;
    for (i = 0; i < TP3_LIMW; i++) h = chk_hw(h, chk_dbits(l[i]));
    return h;
}

/* the current limit block of Seg-I (2a fix 11): lim_cur, seq1, body, seq0; a torn or wrongly hashed block is not taken (counted) */
static void lim_read(void)
{
    uint64_t cur = atomic_load_explicit(&si->lim_cur, memory_order_acquire), s0, s1, id, L;
    double l[TP3_LIMW];
    const tp3_limblk *b;
    if (cur == 0 || (have_lim && cur == lim_cfg)) return;
    b = &si->lim[cur & 1u];
    s1 = atomic_load_explicit(&b->seq1, memory_order_acquire);
    id = b->cfg_id;
    memcpy(l, (const void *)b->lim, sizeof l);
    L = b->L;
    atomic_thread_fence(memory_order_acquire);
    s0 = atomic_load_explicit(&b->seq0, memory_order_relaxed);
    if (s0 != cur || s1 != cur || id != cur) return;            /* torn: next cycle */
    if (lim_hash(l) != L) { n_lim_bad++; return; }
    {   /* r2: a non-finite limit block is refused (a NaN would read as "no limit") */
        unsigned i;
        for (i = 0; i < TP3_LIMW; i++) if (!isfinite(l[i])) { n_lim_bad++; return; }
        if (!(l[3u * TPN_NAX] > 0.0)) { n_lim_bad++; return; }
    }
    memcpy(lim, l, sizeof lim);
    lim_cfg = id;
    lim_L = L;
    have_lim = 1;
}

/* the cell bound ((b)): |g_i| <= 1 for every axis, so V_d = min_i v_i, A_d = min_i a_i, J_d = min_i of the jerk rule with planner_type 1 */
static void derived(double *V, double *A, double *J)
{
    double T = lim[3u * TPN_NAX], v, a, j;
    unsigned i;
    *V = *A = *J = CHK_BIG;
    for (i = 0; i < TPN_NAX; i++) {
        chk_axis(lim[i], lim[TPN_NAX + i], lim[2u * TPN_NAX + i], 1, T, &v, &a, &j);
        if (v < *V) *V = v;
        if (a < *A) *A = a;
        if (j < *J) *J = j;
    }
}

/* ---- the gate walk (tp3_x1.c's walk, gate by gate, with the checker's arithmetic) ---- */
static int over(double val, double limv)                       /* 1 = refuse (NaN refuses) */
{
    return !(val <= limv * (1.0 + CHK_TOL));
}
/* over as a recorded part: L = the value, R = the bound over compares it with, limv (1 + CHK_TOL) (mutant 31 compares with limv itself) */
#define WOV(val, limv) (over((val), (limv)) ? why_d(__LINE__, "over(" #val ", " #limv ")", (val), (limv) * (1.0 + CHK_TOL)) : 0)

static void gflag(walk_t *w, uint32_t bit)
{
    w->mask |= bit;
}

/* ----  ( + r2b-A1): the cell-edge window rule R2 of the checker's own walk. X1 judges a piece against the cell of the cursor and, past s1 - EPS, also the next cell
 * (tp3_x1.c:298-304); a start located in (s_e, s_e + EPS] belongs to the LOWER cell (381). The checker judges more, never less: at every edge s_e between cells q and q + 1 (window w = EPS + sl, sl = chk_sigma_slack(s_e, s_e)),
 * against the STRICTER cell, per quantity (V, A, J = the minimum of the two, over with the tolerance of the walk):
 *  (c) the start state of a walk and every piece's end state when |x - s_e| <= w; j of every piece whose span meets the window; vpeak when its position lies in the window;
 *  (a) the state where a piece CROSSES s_e (v, a; both ends of the bisection bracket, so the judged span contains the true crossing): a piece part past the edge from the cell that judges it;
 *  (b) the crossing of every chunk junction s_k with |s_k - s_e| <= w and s_k != s_e (the rounding sliver: between s_k and s_e only the window cover, min V, A, J, is certified on the geometry);
 *      s_k comes from the kept chunks (ktab, sorted by s1): the END of the last kept chunk counts too ( 19b: its position is final); an edge without a junction in its window has (a) alone.
 * The demand at s_e -/+ w is NOT made (ruling). A violation sets w->win (CG_WIN of the entry).Mutant ids, ONE place each: 100 no crossing at s_e (a), 101 no sliver (b), 105 no start judge, 131 no piece judge, 111 no j judge, 112 no vpeak judge, 108 cap 4 (ovf stays), 130 ovf refusal off, 120 old junction count (equal to s_e), 118 old successor-kept test (see ROWS-WANTED-.md). */
static int end_cert(void);                                      /* R-1: defined with the certificates below, used by do_entry */
static double win_w(double se)                                   /* R-3: the ONE width of a cell-edge window: ovl_ok, every window cover, the k_lost test and the walk use it */
{
    return chk_win_w(se);
}

static uint32_t win_first(double target)                         /* the first edge q (between cells q and q + 1) with cells[q].s1 >= target; ncell >= 2 */
{
    uint32_t lo = 0, hi = ncell - 1u, mid;
    while (lo < hi) { mid = (lo + hi) / 2u; if (cells[mid].s1 >= target) hi = mid; else lo = mid + 1u; }
    return lo;
}

static void win_lim(uint32_t q, double *V, double *A, double *J)  /* the stricter of cells q and q + 1, per quantity */
{
    *V = chk_min2(cells[q].V, cells[q + 1u].V);
    *A = chk_min2(cells[q].A, cells[q + 1u].A);
    *J = chk_min2(cells[q].J, cells[q + 1u].J);
}

static void win_lim_edge(int i, double *V, double *A, double *J)   /* R-1: edge i between cells i and i + 1; i = -1: the table start, i = ncell - 1: the table end (then the one cell alone) */
{
    uint32_t a = i < 0 ? 0u : (uint32_t)i, b = (uint32_t)(i + 1) < ncell ? (uint32_t)(i + 1) : ncell - 1u;
    *V = chk_min2(cells[a].V, cells[b].V);
    *A = chk_min2(cells[a].A, cells[b].A);
    *J = chk_min2(cells[a].J, cells[b].J);
}

#define WIN_MAXJ (TP3CHK_MUT == 108 ? 4 : 8)                    /* R-2: junctions held per window; more than that is a REFUSAL (ovf), never a silent drop (mutant 108: the cap of 4 with the refusal on; mutant 130: the refusal off) */
static int win_junctions(double se, double we, double *sk, int max, int *ovf)   /* the kept-chunk junctions within we of s_e (a chunk end whose successor is kept, and the last kept chunk's end too: its position is final, 19b; mutant 118 counts the first kind only) */
{
    uint64_t lo, hi, end, mid;
    int n = 0;
    if (!cell_sec_set) return 0;
    sec_range(cell_sec, &lo, &hi);
    end = hi;
    while (lo < hi) { mid = (lo + hi) / 2u; if (ktab[mid % CHK_NCHUNK].s1 >= se - we) hi = mid; else lo = mid + 1u; }
    for (; (TP3CHK_MUT == 118 ? lo + 1u < end : lo < end); lo++) {   /* 19b: the last kept chunk's end counts (mutant 118: a junction needs its successor) */
        double s1 = ktab[lo % CHK_NCHUNK].s1;
        if (s1 > se + we) break;
        if (s1 == se && TP3CHK_MUT != 120) continue;                  /* 6c: a junction equal to s_e takes no slot (mutant 120: the old count) */
        if (n == max) { *ovf = 1; break; }
        sk[n++] = s1;
    }
    return n;
}

static void win_start(walk_t *w)                                 /* (c): the start state of a walk inside a window (R3: a HEAD, a continuation, a stop walk) */
{
    uint32_t q;
    double wb;
    if (w->ax || TP3CHK_MUT == 105 || ncell < 2u || !isfinite(w->x)) return;   /* mutant 105 = no start judge (105a) */
    wb = CHK_EPS + chk_sigma_slack(w->x - 2.0, w->x + 2.0);       /* >= every window width within reach: a superset of edges; the exact test follows */
    for (q = win_first(w->x - wb); q + 1u < ncell && cells[q].s1 <= w->x + wb; q++) {
        double se = cells[q].s1, Vm, Am, Jm;
        if (fabs(w->x - se) > win_w(se)) continue;
        win_lim(q, &Vm, &Am, &Jm);
        if (WOV(w->v, Vm) || WOV(fabs(w->a), Am)) w->win = 1;
    }
}

/* 1 = v and |a| stay inside the stricter cell over the WHOLE piece: where exactly it crosses the edge decides nothing. The margins hold the roundings of chk_eval at any time inside the piece (at most 8 u of the terms) 32 times over */
static int win_below(const walk_t *w, double j, double h, double Vm, double Am)
{
    const double a2 = w->a + j * h, am = fabs(a2) > fabs(w->a) ? fabs(a2) : fabs(w->a);
    return am + 0x1p-44 * (fabs(w->a) + fabs(j) * h) <= Am && chk_x4_vmax(w->v, w->a, j, 0.0, h) + 0x1p-44 * (fabs(w->v) + fabs(w->a) * h + fabs(j) * h * h * 0.5) <= Vm;
}
static void win_cross(walk_t *w, double j, double h, double xe, double Vm, double Am)   /* v, a where the piece crosses x = xe: both bracket ends (the safe side) */
{
    double lo, hi, xt, vt, at; if (win_below(w, j, h, Vm, Am)) return;
    chk_cross_bracket(w->x, w->v, w->a, j, h, xe, &lo, &hi);
    chk_eval(w->x, w->v, w->a, j, lo, &xt, &vt, &at);
    if (WOV(vt, Vm) || WOV(fabs(at), Am)) w->win = 1;
    chk_eval(w->x, w->v, w->a, j, hi, &xt, &vt, &at);
    if (WOV(vt, Vm) || WOV(fabs(at), Am)) w->win = 1;
}

static void win_piece(walk_t *w, double j, double h, double x2, double v2, double a2)   /* called with w->x, w->v, w->a = the piece's START state */
{
    double x = w->x, xl = x < x2 ? x : x2, xh = x < x2 ? x2 : x, wb;
    uint32_t q;
    if (w->ax || TP3CHK_MUT == 131 || ncell < 2u || !(isfinite(x2) && isfinite(x))) return;   /* mutant 131 = no piece judge (105b) */
    wb = CHK_EPS + chk_sigma_slack(xl - 2.0, xh + 2.0);
    for (q = win_first(xl - wb); q + 1u < ncell && cells[q].s1 <= xh + wb; q++) {
        double se = cells[q].s1, we = win_w(se), Vm, Am, Jm;
        win_lim(q, &Vm, &Am, &Jm);
        if (fabs(x2 - se) <= we && (WOV(v2, Vm) || WOV(fabs(a2), Am))) w->win = 1;                 /* (c) the end state */
        if (xh >= se - we && xl <= se + we) {
            if (TP3CHK_MUT != 111 && WOV(fabs(j), Jm)) w->win = 1;                                                        /* (c) j of a piece that meets the window */
            if (j != 0.0) {
                double ts = -w->a / j;
                if (0.0 < ts && ts < h) {
                    double xp, vp, ap;
                    chk_eval(x, w->v, w->a, j, ts, &xp, &vp, &ap);
                    if (TP3CHK_MUT != 112 && fabs(xp - se) <= we && WOV(chk_vpeak(w->v, w->a, j, ts), Vm)) w->win = 1;     /* (c) vpeak in the window */
                }
            }
        }
        if (TP3CHK_MUT != 100 && x < se && se <= x2) win_cross(w, j, h, se, Vm, Am);                  /* (a) the crossing of s_e */
        if (TP3CHK_MUT != 101) {                                                                      /* (b) the junctions of the rounding sliver */
            double sk[8];
            int ovf = 0, nsk = win_junctions(se, we, sk, WIN_MAXJ, &ovf), i;
            if (ovf && TP3CHK_MUT != 130) { w->win = 1; why_u(__LINE__, "ovf: more chunk junctions in the edge window than the list holds (junctions held, list size)", (uint64_t)nsk, (uint64_t)WIN_MAXJ); }   /* R-2: more junctions than the list holds: refused, never dropped */
            for (i = 0; i < nsk; i++)
                if (sk[i] != se && x < sk[i] && sk[i] <= x2) win_cross(w, j, h, sk[i], Vm, Am);
        }
    }
}

static void walk_start(walk_t *w, double x, double v, double a, int k, int step, int ax)
{
    memset(w, 0, sizeof *w);
    w->x = x; w->v = v; w->a = a; w->xhi = x;
    w->Tx = fabs(x); w->Tv = fabs(v); w->Ta = fabs(a);
    w->k = k;
    w->step = step;
    w->ax = ax;
    if (dev_mode) { why_cls = DEV_NONE; } win_start(w);                                               /* the start state against the stricter cell inside a window */
}

static void walk_gates(walk_t *w)                               /* ST_V, ST_A, ST_N, ST_CUR against the cell of the cursor */
{
    const cell_t *c = &cells[w->k]; if (dev_mode) { why_cls = DEV_LIMIT; why_pos = w->x; }
    if (!w->ax && WOV(w->v, c->V)) gflag(w, TP3_G_ST_V);
    if (!w->ax && WOV(fabs(w->a), c->A)) gflag(w, TP3_G_ST_A);
    if (!PD(w->v >= CHK_VNEG, w->v, CHK_VNEG)) gflag(w, TP3_G_ST_N);
    if (!(PD(c->s0 - CHK_EPS <= w->x, c->s0 - CHK_EPS, w->x) && PD(w->x <= c->s1 + CHK_EPS, w->x, c->s1 + CHK_EPS))) gflag(w, TP3_G_ST_CUR);
}

/* one piece ( clause 22: no `pending`, no `edge`: the wait lives in steps_online) */
static void walk_piece(walk_t *w, double j, double h)
{
    const cell_t *c = &cells[w->k]; if (dev_mode) { why_cls = DEV_LIMIT; why_pos = w->x; }
    double x2, v2, a2;
    if (!(PD(h > 0.0, h, 0.0) && PD1(isfinite(h), h))) gflag(w, TP3_G_GH);
    if (!w->ax && WOV(fabs(j), c->J)) gflag(w, TP3_G_GJ);
    chk_eval(w->x, w->v, w->a, j, h, &x2, &v2, &a2);
    if (dev_mode) { why_cls = DEV_NONE; } win_piece(w, j, h, x2, v2, a2); if (dev_mode) { why_cls = DEV_LIMIT; }                             /* (b), (c): the window judge, from the piece's START state */
    if (!w->ax && WOV(v2, c->V)) gflag(w, TP3_G_GV);
    if (!w->ax && WOV(fabs(a2), c->A)) gflag(w, TP3_G_GA);
    if (j != 0.0) {
        double ts = -w->a / j;
        if (0.0 < ts && ts < h) {
            double vp = chk_vpeak(w->v, w->a, j, ts);           /* r4: the contract's peak at X1's ts */
            if (!w->ax && WOV(vp, c->V)) gflag(w, TP3_G_GP);
            if (!PD(vp >= CHK_VNEG, vp, CHK_VNEG)) gflag(w, dev_mode ? TP3_G_GN : TP3_G_GP);
        }
    }
    if (!PD(v2 >= CHK_VNEG, v2, CHK_VNEG)) gflag(w, TP3_G_GN);
    if (!PD(x2 <= c->s1 + CHK_EPS, x2, c->s1 + CHK_EPS)) gflag(w, TP3_G_GE);
    if (x2 >= c->s1 - CHK_EPS) {
        if ((uint32_t)w->k + 1u < ncell) {                      /* closed cells: the end state must meet the next cell */
            const cell_t *c1 = &cells[w->k + 1];
            if (!w->ax && WOV(v2, c1->V)) gflag(w, TP3_G_GB);
            if (!w->ax && WOV(fabs(a2), c1->A)) gflag(w, TP3_G_GB);
            w->k++;
        }
    }
    w->Tx += fabs(w->v) * h + fabs(w->a) * h * h / 2.0 + fabs(j) * h * h * h / 6.0;
    w->Tv += fabs(w->a) * h + fabs(j) * h * h / 2.0;
    w->Ta += fabs(j) * h;
    w->x = x2; w->v = v2; w->a = a2; if (x2 > w->xhi) w->xhi = x2;
    w->n++;
}

static void walk_end(walk_t *w, int land, double s_x)           /* END_V, END_A, END_S (the newest cell), END_L */
{
    const cell_t *c = &cells[ncell - 1u];
    if (!PD(fabs(w->v) <= CHK_REST_V, fabs(w->v), CHK_REST_V)) gflag(w, TP3_G_END_V);
    if (!PD(fabs(w->a) <= CHK_REST_A, fabs(w->a), CHK_REST_A)) gflag(w, TP3_G_END_A);
    if (!PD(w->x <= c->s1 + CHK_EPS, w->x, c->s1 + CHK_EPS)) gflag(w, TP3_G_END_S);
    if (land) { const double p = fmax(1.0, fabs(s_x)), el = fmax(1e-9, 532.0 * (nextafter(p, INFINITY) - p)); if (!PD(fabs(w->x - s_x) <= el, fabs(w->x - s_x), el)) gflag(w, TP3_G_END_L); }   /* END_L = max(1e-9 mm, k x ulp(max(1 mm, |s_end|))), k = 532 = 4 n + 324 of the formal bound (FORMAL-MARGIN-PROOF.md: the creep's own ticks plus the landing rounding), n = 52 at J = TP3_J_MIN and |s_end| < 65536 mm; exactly 1e-9 mm below |s_end| = 16384 mm */
}

static chain_t *chain_of(uint64_t sid)
{
    unsigned i;
    for (i = 0; i < CHK_X4_SPANS; i++)
        if (ch[i].valid && ch[i].sid == sid) return &ch[i];
    return 0;
}

static int locate(double x)                                     /* the lowest cell whose s1 + eps >= x (ties to the lower cell), as X1's locate; ncell > 0 */
{
    uint32_t lo = 0, hi = ncell, mid;
    while (lo < hi) { mid = (lo + hi) / 2u; if (cells[mid].s1 + CHK_EPS >= x) hi = mid; else lo = mid + 1u; }
    return (int)(lo < ncell ? lo : ncell - 1u);
}

static uint64_t incomplete_internal_stops(void)
{
    uint64_t n = n_internal_incomplete;
    for (unsigned i = 0; i < CHK_X4_SPANS; i++) n += (uint64_t)ch[i].internal_stop;
    return n;
}

/*  ( b, same-cycle exact method): the checker's own copy of chk_p2_tick_trace (tp3chk_eval.h) with trace = 0, the same result for every input.
 * The header copy stays unchanged (the producer's prefilter tp3g_rf.c and the TP3CHK_P2_OBSERVE build call it). Two recomputations are not repeated:
 * (1) pass 2 replays pass 1's parts (chk_p2_next is a pure function of the iterator, the words are const): parts 1 .. CHK_P2_REPLAY from p2_rep, the rest
 *     from p2_rest, the iterator as pass 1 left it after part CHK_P2_REPLAY; the CHK_P2_PARTS refusal stays where it was;
 * (2) the tick end state (ve, ae) is the next part's start state (pv, pa), and after the last part the iterator's state (it.v, it.a): the very chk_eval
 *     the original repeats, with the same operands. */
#define CHK_P2_REPLAY 1024u
typedef struct { double j, h, x, v, a, t, te; } chk_p2_part;
static chk_p2_part p2_rep[CHK_P2_REPLAY];
static inline int chk_p2_tick_once(const chk_cell_t *c, int nc, double x0, double v0, double a0, const uint64_t *w, uint32_t n, double tau)
{
    chk_p2_it it, p2_rest;
    chk_p2_path path;
    double j, h, px, pv, pa, pt, te, tpx = 0.0, tpv = 0.0, tpa = 0.0, tpt = 0.0, sjh = 0.0, sh = 0.0, lj = 0.0;
    uint32_t parts = 0, m = 0, q = 0, mprev = 0, i;
    int cur = -1, have = 0, ti, previous_subfloor = 0, floor_refusal = -1;
    int floor_tick = (int)((tau + 1e-12) / CHK_P2_T);
    double floor_time = tau;
    if (nc < 1 || n > 512u) return CHK_P2_FAIL;                 /* r4 finding 5: never OK when it cannot judge */
    const int low = chk_p2_axes ? OD62_NORMAL : chk_p2_try_low(c, nc, x0, v0, a0, w, n, tau, 0);      /* limits axis by axis: no rate is asked for */
    if (low != OD62_NORMAL) return low;
    chk_p2_it_init(&it, w, n, x0, v0, a0, tau);
    p2_rest = it;
    while (chk_p2_next(&it, &j, &h, &px, &pv, &pa, &pt)) {
        if (++parts > CHK_P2_PARTS) return CHK_P2_FAIL;
        if (parts <= CHK_P2_REPLAY) {
            chk_p2_part *r = &p2_rep[parts - 1u];
            r->j = j; r->h = h; r->x = px; r->v = pv; r->a = pa; r->t = pt; r->te = it.t;
            if (parts == CHK_P2_REPLAY) p2_rest = it;
        }
    }
    if (it.fail) return CHK_P2_FAIL;
    path.start = chk_cs(c, nc, x0);
    path.end = chk_cs(c, nc, it.x);
    path.bounds = chk_p2_cell_bounds(c, path.start < path.end ? path.start : path.end, path.end);
    path.floor_upper = chk_p2_floor(path.bounds);
    for (i = 0; i < parts; i++) {
        if (i < CHK_P2_REPLAY) {
            const chk_p2_part *r = &p2_rep[i];
            j = r->j; h = r->h; px = r->x; pv = r->v; pa = r->a; pt = r->t; te = r->te;
        } else {
            if (!chk_p2_next(&p2_rest, &j, &h, &px, &pv, &pa, &pt)) break;
            te = p2_rest.t;
        }
        ti = (int)((pt + 1e-9) / CHK_P2_T);
        if (!have || ti != cur) {
            if (have) {
                int r = chk_p2_judge(c, nc, &path, tpx, tpv, tpa, tpt, pa, pv, q, sjh, sh, mprev, cur, tau, lj, 0);
                if (floor_refusal >= 0 && (floor_refusal < cur || (floor_refusal == cur && r == CHK_P2_OK)))
                    return chk_p2_floor_result(floor_refusal, 0);
                if (r != CHK_P2_OK) return r;
            }
            cur = ti; have = 1; q = 0; sjh = 0.0; sh = 0.0; tpx = px; tpv = pv; tpa = pa; tpt = pt;
        }
        m++; mprev = m; q++; sjh += j * h; sh += h; lj = j;
        /* The legacy +1 ns index only groups the rate check. Consume the exact
         *  grid independently in [pt, te), including a sample inside a
         * part with an early index. An endpoint belongs to the next part. */
        while (floor_refusal < 0 && floor_time < te) {
            double x = px, v = pv, a = pa;
            if (floor_time > pt) chk_eval(px, pv, pa, j, floor_time - pt, &x, &v, &a);
            if (chk_p2_floor_sample(c, nc, &path, x, v, a, &previous_subfloor, 0)) floor_refusal = floor_tick;
            floor_time = (double)++floor_tick * CHK_P2_T;
        }
    }
    if (have) {
        int r = chk_p2_judge(c, nc, &path, tpx, tpv, tpa, tpt, it.a, it.v, q, sjh, sh, mprev, cur, tau, lj, 0);
        if (floor_refusal >= 0 && (floor_refusal < cur || r == CHK_P2_OK))
            return chk_p2_floor_result(floor_refusal, 0);
        return r;
    }
    return CHK_P2_OK;
}

static void epoch_reset(uint64_t xe)                            /* a new stream epoch: cells, chains and records restart (RT flushed its Seg-V rings) */
{
    if (xe_valid) {                                             /* the closure of the stream epoch that ends here is counted BEFORE its state is cleared (a per-job route has one per job) */
        if (st_closed()) {
            n_xe_closed++;
        } else if (ncell > 0u || ent_seen) {
            if (n_xe_open == 0u) xe_open_first = xe_cur;
            n_xe_open++;
        } else {
            n_xe_empty++;                                       /* an empty epoch that ended not closed is counted too */
        }
        {                                                       /* the immutable per-epoch closure receipt (xe, the stream sid, cells, entries judged, closed, cumulative incomplete marked stops) */
            chk_eprec er = { 0 };
            er.xe = xe_cur; er.sid = last_sid; er.ncell = ncell + ncell_gone; er.inc = incomplete_internal_stops(); er.closed = st_closed() ? 1 : 0; er.ent = ent_seen ? 1 : 0;
            er.st_n = ep_st_n; er.st_first = ep_st_first; er.st_last = ep_st_last; er.st_fh = ep_st_fh; er.st_lh = ep_st_lh;
            chk_eprec_store(&er, &n_eprec, &n_eprec_over);      /* into the ring; the record it displaces goes to the spill file */
            /* n_eprec counts every receipt, n_eprec_over only a receipt that is lost */
        }
    }
    ep_st_n = ep_st_first = ep_st_last = ep_st_fh = ep_st_lh = 0u;   /* the new stream epoch starts with no stamp (an old stamp never counts for a new xe) */
    n_internal_incomplete = incomplete_internal_stops();
    xe_cur = xe;
    xe_valid = 1;
    ncell = 0; cells_low = 0u; fr_n = cell_wf = cell_nf = 0u; cell_s1 = 0.0; cell_door = ncell_gone = 0u;
    cells_broken = 0;
    cell_sec_set = 0;                                           /* v28: the next cell latches its section; cell_sec_last stays (RT epoch state) */
    if (TP3CHK_MUT != 121) ent_seen = 0;                        /* a new stream epoch opens a new table (mutant 121: never cleared) */
    cells_cfg = 0;                                              /* the sealed chunks (ktab) are RT-epoch state and stay: the new cells are certified against them (F1) */
    memset(ch, 0, sizeof ch);
    last_sid = 0;
    memset(rtab, 0, sizeof rtab);
    memset(&rest_copy, 0, sizeof rest_copy);
    seen_active = 0;
    active_cycles = 0;
    wait_idx = ~0ull;
    cells_behind = 0;                                           /* a new stream epoch starts with the chunks again */
    stream_closed = 0;                                          /* a new stream epoch opens a new, not yet closed table */
    closed_mark = 0;                                            /* and no mark-closure yet (n_mark_fault is a run count and stays) */
    mark_pend = 0; open_seen = 0;
}

/* ---- one step entry. W = the copied slot (header words 0 .. 12, step pieces from 13, stop pieces from 45). Returns RV_*; on RV_SEAL the chain is advanced.
 * idx = its Seg-C position (online) or its index in the case (offline); horizon = the COVER bound ---- */
/* P2''g and  ( / r4, carried onto r8): the cg bits of one entry's stop; tmp is the stop's start state (the step end E), the cells are the checker's own sealed cells.
 * Called once per entry on the pass that seals or refuses it (C3), never on a pass that ends in RV_WAIT. */
static uint32_t p2_bits(const uint64_t *W, uint32_t n2, int bodyok, int stopwalked, const chain_t *tmp, uint64_t gidx)
{
    uint32_t cg = 0;
    if (stopwalked && n2 == 0u) n_p2_nostop++;
    if (stopwalked && n2 > 0u) {                                /* the stop law has begun by tau = (N - 1) ms; n2 <= CAP2 (bodyok); ncell > 0 here */
        const double tau = (double)(decl_n - 1u) * 1e-3;
        int p2;
        n_p2_judged++; { uint32_t q; for (q = 0u; q < n2; q++) { const double hh = chk_bitsd(W[TP3_X1_STOPW + 2u * q + 1u]); if (tp3_h_valid(hh) && tp3_h_is_subns((int)n2, (int)q, hh)) { n_subns++; if (hh < subns_min_h) subns_min_h = hh; } } }   /* accepted non-final stop pieces under 1 ns, counted here = once per entry (the pass that seals or refuses), never on a RV_WAIT walk */
        chk_p2_axes = tmp->axes;
        p2 = chk_p2_tick_once(cells, (int)ncell, tmp->x, tmp->v, tmp->a, &W[TP3_X1_STOPW], n2, tau);   /* r4: per tick on the builder's 1 ms grid; chk_p2_tick's result, without its two repeated computations */
        if (p2 != CHK_P2_OK)                                    /* the P2''g comparisons sit in tp3chk_eval.h (chk_p2_judge, chk_p2_try_low, the floor sample): their operands do not reach this file */
            why_u(__LINE__, "P2''g result code (1 CRUISE, 2 HOLD, 3 REACC, 4 SLOW, 5 FAIL, 6 FLOOR) against CHK_P2_OK; the deciding comparison is inside tp3chk_eval.h (evidence gap: operands not exported)", (uint64_t)(unsigned)p2, (uint64_t)CHK_P2_OK);
        if (p2 == CHK_P2_CRUISE) cg |= CG_P2CRUISE;
        else if (p2 == CHK_P2_HOLD) cg |= CG_P2HOLD;
        else if (p2 == CHK_P2_REACC) cg |= CG_P2REACC;
        else if (p2 == CHK_P2_SLOW || p2 == CHK_P2_FLOOR) cg |= CG_P2SLOW;
        else if (p2 == CHK_P2_FAIL) cg |= CG_CAP;               /* it could not judge (no cells, too many parts, a stop above 100 s): refused, never OK */
    }
    if (bodyok && n2 > 0u) {                                    /* at most 489 stop-piece ends in any P-window and in [0, 1 ms] (bodyok: n2 <= CAP2) */
        uint32_t cfirst = 0u, mx = chk_p2_dense(&W[TP3_X1_STOPW], n2, period_seconds, &cfirst);
        if (cfirst > mx) mx = cfirst;
        if (mx > dense_max) { dense_max = mx; dense_g = gidx; }
        if (WU(mx > CHK_P2_DENSE_MAX, mx, CHK_P2_DENSE_MAX)) cg |= CG_P2DENSE;
        if (WU(mx > decl_p_ns / 10000u + 2u, mx, decl_p_ns / 10000u + 2u)) cg |= CG_XING;      /* <= 14 per 125 us tick, <= 102 per 1 ms tick */
    }
    return cg;
}

/* v15 (tp3_x1_shm.h (3)): the entry hash over a RING-layout copy W (the checker's own copy of the slot: header, a HEAD's record at TP3_X1_STEPW, pieces at
 * TP3_X1_STEPW / TP3_X1_STOPW, identity words at TP3_X1_W_CFG .. TP3_X1_W_PUB), with w0 for word 0; the caller has bounded n1 <= CAP1, n2 <= CAP2 (and n1 = 0 for a HEAD) */
static uint64_t chk_ent_hash(const uint64_t *W, uint64_t w0)
{
    uint64_t h = chk_hw(CHK_FNV0, w0);
    uint32_t k, nw = tp3_x1_bodyw(W[5], W[6]);
    for (k = 1; k <= 10u; k++) h = chk_hw(h, W[k]);
    for (k = 0; k < nw; k++) h = chk_hw(h, W[tp3_x1_bodyslot(W[5], k)]);
    h = chk_hw(h, W[TP3_X1_W_CFG]);
    h = chk_hw(h, W[TP3_X1_W_JOB]);
    return chk_hw(h, W[TP3_X1_W_PUB]);
}

/* ---- v15 ( items 2-4): THE X4 PUBLICATION GATES, online only (offline -O reads the x1c grammar: no RT, no latch history,
 * no intake routes; it judges as before). The checker obtains the command authority of a publication independently: the latch VALUE it claims must be the
 * entry RT itself wrote into its latch history for that count (tp3_split.h), and the speed bound of every row is formed here, RD(F x s) with the checker's own
 * tp3_ovr_mul, from F = the sealed chunk's own piece.feed (never a producer label) and s = that latch's net scale; the route of the chunk's moves (their intake
 * records) must be the latch's route. A row whose queued enables differ from the latch's is legal: only F, the route and the latch enter. ---- */
static int x4_hist_read(uint64_t c, uint64_t *e)        /* 0 = e[0 .. 7] is RT's entry of latch count c, 1 = gone (overwritten), torn or never written */
{
    _Atomic uint64_t *h;
    uint64_t s1, s2;
    unsigned k;
    if (c == 0u || c >= TP3_X4_LATCH_MAX) return 1;
    h = ss->x4.hist.e[c % TP3_X4_HIST];
    s1 = atomic_load_explicit(&h[TP3_X4H_SEQ], memory_order_acquire);
    if (s1 != (c << 1)) return 1;
    e[TP3_X4H_SEQ] = s1;
    for (k = 1; k < 8u; k++) e[k] = atomic_load_explicit(&h[k], memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    s2 = atomic_load_explicit(&h[TP3_X4H_SEQ], memory_order_relaxed);
    return (s2 != s1 || e[TP3_X4H_COUNT] != c) ? 1 : 0;
}
/* the highest slider value and velocity limit RT has shown since the first start entry of this program and route */
static struct { uint64_t prog, er, seen; double s, vl; int on, novl, lost; } dev_hi;
static uint64_t dev_ms;                                /* steps sealed since the first start entry of this program (1 step = 1 ms) */
static unsigned long long dev_lost_n;                  /* times the latch history was overwritten before it was read */
static void dev_hi_take(const uint64_t *e)
{
    const double s = chk_bitsd(e[TP3_X4H_NET]), vl = chk_bitsd(e[TP3_X4H_VLIM]);
    if (e[TP3_X4H_ER] != dev_hi.er) return;            /* another route or enable word: not this section's value */
    if (s > dev_hi.s) dev_hi.s = s;
    if (!(vl > 0.0)) dev_hi.novl = 1; else if (vl > dev_hi.vl) dev_hi.vl = vl;
}
static void dev_hi_start(uint64_t prog, uint64_t latch, const uint64_t *e)   /* a start entry that passed: new record on a new program or route word */
{
    if (dev_hi.on && dev_hi.prog == prog && dev_hi.er == e[TP3_X4H_ER]) return;
    if (!dev_hi.on || dev_hi.prog != prog) dev_ms = 0u;
    memset(&dev_hi, 0, sizeof dev_hi);
    dev_hi.on = 1; dev_hi.prog = prog; dev_hi.er = e[TP3_X4H_ER]; dev_hi.seen = latch;
    dev_hi_take(e);
}
static void dev_hi_read(void)                          /* every latch number once, at most TP3_X4_HIST per call */
{
    uint64_t e[8];
    unsigned k;
    for (k = 0; k < TP3_X4_HIST; k++) {
        const uint64_t c = dev_hi.seen + 1u;
        if (x4_hist_read(c, e) == 0) { dev_hi_take(e); dev_hi.seen = c; continue; }
        const uint64_t q = atomic_load_explicit(&ss->x4.hist.e[c % TP3_X4_HIST][TP3_X4H_SEQ], memory_order_acquire) >> 1;
        if (q > c) { if (!dev_hi.lost) dev_lost_n++; dev_hi.lost = 1; dev_hi.seen = q - 1u; continue; }   /* overwritten: more than TP3_X4_HIST changes behind */
        return;                                        /* not written yet */
    }
}
static const chain_t *dev_cap(const chain_t *t, chain_t *dv, double *s, double *vl)   /* E4: what the slider rule is judged against */
{
    dev_hi_read();
    *dv = *t;
    dv->prior_scale = dv->bb_scale = 0.0;
    if (dev_hi.on && dev_hi.er == t->x4er) { *s = dev_hi.s; *vl = dev_hi.novl ? 0.0 : dev_hi.vl; }
    return dv;
}

/* Read an actual RT-origin report entry. Both the latch and exact report
 * entry must survive until copied into the checker pin. The 256-tick
 * service requirement is native evidence, not a scheduler guarantee. */
static int x4_origin_read(uint64_t tick, uint64_t *o)
{
    const _Atomic uint64_t *s;
    uint64_t b;
    unsigned k;
    if (!tick || tick >= (1ull << 63)) return 1;
    s = ss->x4.origins.e[tick % TP3_X4_HIST];
    b = atomic_load_explicit(&s[TP3_X4O_SEQ], memory_order_acquire);
    if (b != (tick << 1)) return 1;
    o[0] = b;
    for (k = 1; k < 16u; k++) o[k] = atomic_load_explicit(&s[k], memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    return b != atomic_load_explicit(&s[TP3_X4O_SEQ], memory_order_relaxed) ||
           o[TP3_X4O_TICK] != tick;
}
typedef struct { uint64_t sid, latch, e[8], origin[16], vector[8]; } x4pin_t;
static x4pin_t x4pins[CHK_X4_SPANS];
static uint64_t x4p_seen;               /* monotonic claim high-water mark, not reset on gen */
static x4pin_t *x4_pin_of(uint64_t sid)
{
    unsigned i;
    if (!sid) return 0;
    for (i = 0; i < CHK_X4_SPANS; i++)
        if (x4pins[i].sid == sid) return &x4pins[i];
    return 0;
}
static void x4_pin_release(uint64_t sid)
{
    x4pin_t *pin = x4_pin_of(sid);
    if (pin) pin->sid = 0u;
}
static uint64_t abandon_seen, abandon_end;
static struct { uint64_t sid, xe, cfg, job, pub, w4, next_g, next_idx; } cancelled;
static void x4_pin_poll(void)
{
    uint64_t abandoned = atomic_load_explicit(&sc->steps.x4_abandon, memory_order_acquire);
    uint64_t sid = atomic_load_explicit(&sc->steps.x4_claim_sid, memory_order_acquire);
    uint64_t c, tick;
    unsigned i;
    x4pin_t *pin = 0;
    /* The producer posts its last entry before releasing abandon. Pin the
     * boundary once. A HEAD still waiting for coverage must keep its pin
     * until its final verdict. A pre-HEAD abandon with an empty FIFO can
     * be acknowledged on this pass. */
    if (abandoned && abandoned != abandon_seen) {
        abandon_end = atomic_load_explicit(&sc->steps.prod, memory_order_acquire);
        abandon_seen = abandoned;
        cancelled.sid = 0;
    }
    if (abandoned && atomic_load_explicit(&sc->steps.x4_abandon_ack, memory_order_relaxed) != abandoned &&
        atomic_load_explicit(&sc->steps.cons, memory_order_relaxed) >= abandon_end) {
        x4_pin_release(abandoned);
        atomic_store_explicit(&sc->steps.x4_abandon_ack, abandoned, memory_order_release);
    }
    for (i = 0; i < CHK_X4_SPANS; i++)
        if (x4pins[i].sid && (x4pins[i].sid >> 32) < (xe_cur >> 32)) x4pins[i].sid = 0;
    if (!sid || sid <= x4p_seen) return;
    c = atomic_load_explicit(&sc->steps.x4_claim, memory_order_relaxed);
    tick = atomic_load_explicit(&sc->steps.x4_claim_tick, memory_order_relaxed);
    if (sid != atomic_load_explicit(&sc->steps.x4_claim_sid, memory_order_acquire)) return;
    x4p_seen = sid;
    for (i = 0; i < CHK_X4_SPANS; i++) {
        if (!x4pins[i].sid) { pin = &x4pins[i]; break; }
    }
    if (sid == abandoned || !pin || (sid & TP3_X1_PIN_LOST) ||
        c >= TP3_X4_LATCH_MAX || x4_hist_read(c, pin->e) ||
        x4_origin_read(tick, pin->origin) || pin->origin[TP3_X4O_LATCH] != c ||
        !(pin->origin[TP3_X4O_FLAGS] & TP3_X4F_VALID) ||
        (pin->origin[TP3_X4O_FLAGS] & (TP3_X4F_STOP_PROGRESS | TP3_X4F_REST_ZERO)) ||
        (pin->origin[TP3_X4O_XE] >> 32) != (sid >> 32)) {
        atomic_store_explicit(&sc->steps.x4_pin, sid | TP3_X1_PIN_LOST, memory_order_release);
        return;
    }
    pin->sid = sid;
    pin->latch = c;
    atomic_store_explicit(&sc->steps.x4_pin, sid, memory_order_release);
}

/* Checker-private copy of the one request admitted against a real pin.
 * A nonmatching request cannot release or overwrite an outstanding key. */
static uint64_t disposition[40], issue_old_g, full_freeze_seq, released_decision_seq;
static uint64_t pin_step_refusals, pin_cell_refusals, pin_chunk_refusals;
static int clean_cancel;

#include "tp3_jobid.h"                    /* the widened job number (tp3_job_decode): for k <= 1022 the job word is E x 1024 + 1 + k as before */
/* A flushed cut still has a real prefix, including entries never judged.
 * Keep the judge masks as observed. The difference is explained by J_FLUSHED. */
static int attempt_epoch_drained(const uint64_t *j)
{
    return xe_valid && xe_cur > j[A_XE] &&
        atomic_load_explicit(&sc->steps.prod, memory_order_acquire) == j[A_END] &&
        atomic_load_explicit(&sc->steps.cons, memory_order_acquire) ==
        atomic_load_explicit(&sc->steps.prod, memory_order_acquire) &&
        atomic_load_explicit(&sc->cells.ccons, memory_order_acquire) ==
        atomic_load_explicit(&sc->cells.cprod, memory_order_acquire) &&
        atomic_load_explicit(&sv->steps.cons, memory_order_acquire) ==
        atomic_load_explicit(&sv->steps.prod, memory_order_relaxed) &&
        atomic_load_explicit(&sv->cells.ccons, memory_order_acquire) ==
        atomic_load_explicit(&sv->cells.cprod, memory_order_relaxed);
}

static void disposition_poll(void)
{
    uint64_t q[24], d[32], *j = disposition;
    if (atomic_load_explicit(sc->request.w, memory_order_acquire) == j[J_REQUEST]) {
        /* Once this writer sees the veto it can never release another
         * FIRST for the freeze. Let the producer withdraw it now. */
        if (j[A_PHASE] == J_TRACKING && j[J_DECISION] == D_OPEN &&
            tp3_attempt_read(ss->decision.w, d, 32) == 1 &&
            tp3_attempt_same(j, d) && (d[A_PHASE] == D_CANCELLED ||
            d[A_PHASE] == D_STOPPED || d[A_PHASE] == D_INVALIDATED)) {
            j[J_DECISION] = d[A_PHASE];
            tp3_attempt_write(ss->disposition.w, j, 40);
        }
        return;
    }
    if (tp3_attempt_read(sc->request.w, q, 24) != 1 || q[0] <= j[J_REQUEST] || q[23])
        return;
    if (q[A_PHASE] == Q_PIN) {
        x4pin_t *pin = NULL;
        const srec_t *parent = sealed_record(q[A_XE], q[A_PARENT], q[A_JOIN]);
        int repeat = j[0] && j[A_XE] == q[A_XE] && j[A_COUNT] == q[A_COUNT];
        int retry_ok = repeat && clean_cancel && j[A_PHASE] == J_RELEASED &&
            j[J_DECISION] == D_CANCELLED && j[A_JOB] == q[A_JOB] &&
            j[A_CFG] == q[A_CFG] && j[A_PARENT] == q[A_PARENT] &&
            j[A_PARENT_W4] == q[A_PARENT_W4] && j[A_PARENT_PUB] == q[A_PARENT_PUB] &&
            (j[A_W4] & 0xffffu) != 0xffffu && q[A_W4] == j[A_W4] + 1u &&
            n_st_ref == pin_step_refusals && n_ce_ref == pin_cell_refusals &&
            n_ch_ref == pin_chunk_refusals; uint32_t pe = 0u, pk = 0u;   /* the job word's epoch and index */
        if ((j[0] && j[A_PHASE] != J_RELEASED) || q[A_SID] <= x4p_seen ||
            !q[A_JOB] || !q[A_COUNT] || q[A_COUNT] >= TP3_X4_LATCH_MAX ||
            (q[A_W4] >> 16) != q[A_COUNT] || (!repeat && (q[A_W4] & 0xffffu)) ||
            (repeat && q[A_W4] != j[A_W4] + 1u) || q[A_XE] > xe_cur ||
            !q[A_XE] || !q[A_PARENT] || !q[A_TICK] ||
            !tp3_job_decode(q[A_JOB], &pe, &pk) || pe != q[A_XE] >> 32 ||
            q[A_PSER] < pk || !q[A_PUB] ||
            q[A_SID] != tp3_x4_publication_sid(q[A_XE] >> 32, q[A_PSER]))
            return;
        x4p_seen = q[A_SID];
        for (unsigned i = 0; i < CHK_X4_SPANS; ++i)
            if (!x4pins[i].sid) { pin = &x4pins[i]; break; }
        int pinned = (!repeat || retry_ok) && q[A_XE] == xe_cur && q[A_CFG] == lim_cfg && pin && parent && parent->cfg == q[A_CFG] && parent->job == q[A_JOB] &&
            parent->pub == q[A_PARENT_PUB] && parent->w4 == q[A_PARENT_W4] &&
            !x4_hist_read(q[A_COUNT], pin->e) &&
            tp3_attempt_read(ss->vector[q[A_COUNT] % TP3_X4_HIST], pin->vector, 8) == 1 &&
            pin->vector[0] == q[A_COUNT] << 1 && pin->vector[7] == q[A_COUNT] &&
            pin->vector[6] == pin->e[TP3_X4H_ISEQ] && !x4_origin_read(q[A_TICK], pin->origin) &&
            (pin->origin[TP3_X4O_FLAGS] & TP3_X4F_VALID) &&
            (pin->origin[TP3_X4O_FLAGS] & (TP3_X4F_PLAY_TIME | TP3_X4F_ZERO_PLAY_TIME)) &&
            pin->origin[TP3_X4O_XE] == q[A_XE] && pin->origin[TP3_X4O_CFG] == q[A_CFG] &&
            pin->origin[TP3_X4O_JOB] == q[A_JOB] && pin->origin[TP3_X4O_LATCH] == q[A_COUNT] &&
            pin->origin[TP3_X4O_PARENT] == q[A_PARENT] && pin->origin[TP3_X4O_W4] == q[A_PARENT_W4];
        if (pinned) {
            pin->sid = q[A_SID];
            pin->latch = q[A_COUNT];
        }
        /* Preserve refusal evidence across a denied retry for this latch. */
        clean_cancel = !repeat || retry_ok;
        pin_step_refusals = n_st_ref;
        pin_cell_refusals = n_ce_ref;
        pin_chunk_refusals = n_ch_ref;
        memset(j, 0, sizeof disposition);
        memcpy(j+1, q+1, A_COUNT * sizeof(*q));
        j[A_PHASE] = pinned ? J_PINNED : J_LOST;
        j[J_PIN] = pinned ? 1 : 2;
    } else {
        if (!tp3_attempt_same(q, j)) return;
        if (q[A_PHASE] == Q_ISSUE && j[A_PHASE] == J_PINNED) {
            if (q[A_GAP] > 4 || q[A_PLANNED] < 2 || q[A_PLANNED] > 4 ||
                q[A_BASE] > UINT64_MAX - q[A_GAP] - q[A_PLANNED] ||
                (q[A_JOIN] > q[19] ? q[A_JOIN] - q[19] : 0) != q[A_GAP] ||
                q[20] || q[21] || q[22] || q[A_END] != q[A_BASE] ||
                q[A_BASE] != atomic_load_explicit(&sc->steps.prod, memory_order_acquire))
                return;
            issue_old_g = q[19];
            memcpy(j+A_BASE, q+A_BASE, 4*sizeof(*q));
            j[A_PHASE] = J_TRACKING;
        } else if ((q[A_PHASE] == Q_CANCEL || q[A_PHASE] == Q_FREEZE) &&
                   (j[A_PHASE] == J_TRACKING || j[A_PHASE] == J_CANCEL ||
                    ((j[A_PHASE] == J_PINNED || j[A_PHASE] == J_LOST) && q[A_PHASE] == Q_CANCEL))) {
            int unissued = j[A_PHASE] == J_PINNED || j[A_PHASE] == J_LOST;
            uint64_t base = unissued ? q[A_BASE] : j[A_BASE];
            uint64_t old_g = unissued ? q[19] : issue_old_g;
            uint64_t gap = unissued ? q[A_GAP] : j[A_GAP];
            uint64_t planned = unissued ? q[A_PLANNED] : j[A_PLANNED];
            if (unissued && (q[A_END] != base || gap > 4 || planned > 4 ||
                (planned ? (j[A_PHASE] != J_PINNED || planned < 2 ||
                    gap != (q[A_JOIN] > old_g ? q[A_JOIN] - old_g : 0)) : gap != 0) ||
                base > UINT64_MAX - gap - planned)) return;
            if ((j[A_PHASE] == J_CANCEL && q[A_END] != j[A_END]) ||
                q[A_BASE] != base || q[A_GAP] != gap ||
                q[A_PLANNED] != planned || q[A_END] < base ||
                q[A_END] < j[A_END] ||
                q[A_END] - base > gap + planned ||
                (q[A_PHASE] == Q_FREEZE && (j[A_PHASE] != J_TRACKING ||
                    j[J_PIN] != 1 || j[A_END] != base || q[0] - j[J_REQUEST] != 2u ||
                    q[20] || q[21] || q[22] ||
                    q[A_END] - base != gap + planned)) ||
                (q[A_PHASE] == Q_CANCEL && (!q[20] || q[20] > 9 || q[21] || q[22])) ||
                q[A_END] != atomic_load_explicit(&sc->steps.prod, memory_order_acquire))
                return;
            uint64_t n = q[A_END] - q[A_BASE];
            uint64_t old = n < gap ? n : gap;
            if (q[19] < old_g || q[19] - old_g != old) return;
            uint64_t mask = (1u << (n - old)) - 1u;
            if (j[J_ISSUED] & ~mask) return;
            j[A_BASE] = base;
            j[A_GAP] = gap;
            j[A_PLANNED] = planned;
            issue_old_g = old_g;
            j[J_ISSUED] = mask;
            j[A_END] = q[A_END];
            if (q[A_PHASE] == Q_CANCEL) j[A_PHASE] = J_CANCEL;
            j[J_REASON] = q[20];
        } else if (q[A_PHASE] == Q_CONSUMED &&
                   (j[A_PHASE] == J_CLOSED || j[A_PHASE] == J_FLUSHED) &&
                   q[21] == j[0] && tp3_attempt_read(ss->decision.w, d, 32) == 1 &&
                   tp3_attempt_same(j, d) && q[22] == d[0] && d[D_FINAL_J] == j[0] &&
                   d[D_DRAIN] == (j[A_PHASE] == J_FLUSHED ? 2u : 1u)) {
            clean_cancel = clean_cancel && d[D_DRAIN] == 1 && d[A_PHASE] == D_CANCELLED &&
                !j[J_REFUSE] && !j[J_DEFERRED] && n_st_ref == pin_step_refusals &&
                n_ce_ref == pin_cell_refusals && n_ch_ref == pin_chunk_refusals;
            j[J_DECISION] = d[A_PHASE];
            j[A_PHASE] = J_RELEASED;
        } else return;
    }
    j[J_REQUEST] = q[0];
    if (tp3_attempt_write(ss->disposition.w, j, 40)) {
        if (q[A_PHASE] == Q_FREEZE) full_freeze_seq = q[0];
        if (q[A_PHASE] == Q_CONSUMED) released_decision_seq = q[22];
    }
}

/* Index by the absolute C cut, then require the actual judged identity. */
static unsigned cut_ordinal(uint64_t idx)
{
    const uint64_t *j = disposition;
    if ((j[A_PHASE] != J_TRACKING && j[A_PHASE] != J_CANCEL) ||
        idx < j[A_BASE] + j[A_GAP] || (j[A_PHASE] == J_CANCEL && idx >= j[A_END]))
        return 4;
    uint64_t i = idx - j[A_BASE] - j[A_GAP];
    return i < j[A_PLANNED] ? (unsigned)i : 4;
}

static unsigned issued_ordinal(uint64_t idx, const uint64_t *w)
{
    const uint64_t *j = disposition;
    unsigned i = cut_ordinal(idx);
    if (i == 4 || w[0] != idx + 1u || w[12] != w[0] ||
        w[1] != j[A_XE] || w[2] != j[A_SID] || w[3] != j[A_JOIN]+i ||
        w[4] != j[A_W4] || w[TP3_X1_W_CFG] != j[A_CFG] ||
        w[TP3_X1_W_JOB] != j[A_JOB] || w[TP3_X1_W_PUB] != j[A_PUB] ||
        !!(w[5] & TP3_X1_F_HEAD) != (i == 0) || !!(w[5] & TP3_X1_F_FIRST) != (i == 1))
        return 4;
    return (unsigned)i;
}

static int first_vetoed(void)
{
    return disposition[A_PHASE] == J_CANCEL || disposition[J_DECISION] == D_CANCELLED ||
        disposition[J_DECISION] == D_STOPPED;
}

static int abandoned_entry(const uint64_t *w, uint64_t idx)
{
    uint64_t d[32];
    if (disposition[A_SID] && w[2] == disposition[A_SID]) {
        return disposition[A_PHASE] == J_CANCEL && idx < disposition[A_END] &&
            issued_ordinal(idx, w) < 4 &&
            tp3_attempt_read(ss->decision.w, d, 32) == 1 &&
            tp3_attempt_same(d, disposition) && d[A_PHASE] == D_CANCELLED;
    }
    return w[2] && w[2] == abandon_seen && idx < abandon_end;
}

static void disposition_verdict(unsigned i, unsigned kind, uint64_t serial, uint64_t hash)
{
    if (i >= 4) return;
    uint64_t bit = 1u << i;
    disposition[J_ISSUED] |= bit;
    if (kind != J_DEFERRED) disposition[J_DEFERRED] &= ~bit;
    disposition[kind] |= bit;
    if (kind == J_SEALED) {
        disposition[J_SERIAL+i] = serial;
        disposition[J_HASH+i] = hash;
    }
    tp3_attempt_write(ss->disposition.w, disposition, 40);
}

static void disposition_close(void)
{
    uint64_t *j = disposition, q[24], d[32];
    if ((j[A_PHASE] != J_CANCEL && j[A_PHASE] != J_TRACKING &&
         !(j[A_PHASE] == J_CLOSED && j[A_XE] < xe_cur)) ||
        tp3_attempt_read(sc->request.w, q, 24) != 1 || q[0] != j[J_REQUEST] ||
        !tp3_attempt_same(j, q) || (q[A_PHASE] != Q_FREEZE && q[A_PHASE] != Q_CANCEL) ||
        atomic_load_explicit(&sc->steps.cons, memory_order_relaxed) < j[A_END]) return;
    uint64_t n = j[A_END] - j[A_BASE];
    n = n > j[A_GAP] ? n - j[A_GAP] : 0;
    if (n > j[A_PLANNED] || n > 4) return;
    uint64_t issued = (1u << n) - 1u;
    if (tp3_attempt_read(ss->decision.w, d, 32) != 1 || !tp3_attempt_same(j, d)) return;
    if (d[A_PHASE] == D_PROMOTED && (q[A_PHASE] != Q_FREEZE || q[0] != full_freeze_seq ||
        n != j[A_PLANNED] || n < 2 || (j[J_SEALED] & 3u) != 3u ||
        d[D_FIRST] != j[J_SERIAL+1])) return;
    if (attempt_epoch_drained(j)) {
        if (j[J_ISSUED] & ~issued) return;
        if (d[A_PHASE] == D_OPEN || (d[D_DRAIN] && d[D_FINAL_J] == j[0])) return;
        j[J_DECISION] = d[A_PHASE];
        j[J_ISSUED] = issued;
        /* seal_checkpoint has already dropped private old-epoch swaps. */
        j[J_DEFERRED] = 0;
        x4_pin_release(j[A_SID]);
        j[J_PIN] = 3;
        j[A_PHASE] = J_FLUSHED;
        tp3_attempt_write(ss->disposition.w, j, 40);
        return;
    }
    if (j[A_XE] != xe_cur || j[J_DEFERRED] ||
        (d[A_PHASE] != D_PROMOTED && (q[A_PHASE] != Q_CANCEL ||
         (d[A_PHASE] != D_CANCELLED && d[A_PHASE] != D_STOPPED))) ||
        j[J_ISSUED] != issued ||
        (j[J_SEALED] | j[J_DISCARD] | j[J_REFUSE]) != issued ||
        (j[J_SEALED] & (j[J_DISCARD] | j[J_REFUSE])) || (j[J_DISCARD] & j[J_REFUSE]))
        return;
    if (d[A_PHASE] != D_PROMOTED) {
        chain_t *c = chain_of(j[A_SID]);
        if (c && c->x4job == j[A_JOB] && c->x4pub == j[A_PUB] && c->x4w4 == j[A_W4]) {
            n_internal_incomplete += (uint64_t)c->internal_stop;
            memset(c, 0, sizeof *c);
        }
        for (unsigned i = 0; i < n; ++i) {
            uint64_t g = j[A_JOIN] + i;
            for (unsigned k = 0; k < CHK_X4_SPANS; ++k) {
                srec_t *r = &rtab[g % CHK_NREC][k];
                if (r->valid == 1 && r->xe == j[A_XE] && r->sid == j[A_SID] &&
                    r->gidx == g && r->job == j[A_JOB] && r->pub == j[A_PUB] &&
                    r->w4 == j[A_W4] && r->vserial == j[J_SERIAL+i]) r->valid = 0;
            }
        }
    }
    x4_pin_release(j[A_SID]);
    j[J_PIN] = 3;
    j[J_DECISION] = d[A_PHASE];
    j[A_PHASE] = J_CLOSED;
    tp3_attempt_write(ss->disposition.w, j, 40);
}

/* Only a coherent RT receipt of extension promotion and consumption, not
 * a new producer HEAD, can retire an older checker's extension chain.
 * Its independently sealed checkpoint records remain in rtab for stamps. */
static void x4_chain_retire(void)
{
    const _Atomic uint64_t *w = ss->x4.rep.w;
    uint64_t b = atomic_load_explicit(&w[TP3_X4R_BEGIN], memory_order_acquire);
    uint64_t xe, a, prod, tail, pending, e;
    unsigned i;
    if (!b || (b & 1u)) return;
    xe = atomic_load_explicit(&w[TP3_X4R_XE], memory_order_relaxed);
    a = atomic_load_explicit(&w[TP3_X4R_VCONS], memory_order_relaxed);
    prod = atomic_load_explicit(&w[TP3_X4R_VPROD], memory_order_relaxed);
    tail = atomic_load_explicit(&w[TP3_X4R_TAIL_SID], memory_order_relaxed);
    pending = atomic_load_explicit(&w[TP3_X4R_PENDING_SID], memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    e = atomic_load_explicit(&w[TP3_X4R_END], memory_order_relaxed);
    if (b != e || b != atomic_load_explicit(&w[TP3_X4R_BEGIN], memory_order_relaxed) ||
        xe != xe_cur || a > prod || !tail) return;
    for (i = 0; i < CHK_X4_SPANS; i++) {
        if (ch[i].valid && ch[i].x4 && ch[i].sid < tail &&
            ch[i].sid != pending && ch[i].last_seal && ch[i].last_seal <= a) {
            n_internal_incomplete += (uint64_t)ch[i].internal_stop;
            memset(&ch[i], 0, sizeof ch[i]);
        }
    }
}

static uint64_t rec_low(uint64_t x, const srec_t *r) { return chk_dbits(chk_bitsd(x) - fr_way(r->fr)); }       /* a position named with sealed record r, in the numbers kept now (tp3_frame.h) */
static const kchunk_t *x4_chunk_at(uint64_t sec, double x);   /* defined below; the HEAD binds its record to the sealed chunk at its origin */
static const kchunk_t *x4_origin_chunk(uint64_t sec, double x)
{
    uint64_t lo, hi, end;
    sec_range(sec, &lo, &hi);
    end = hi;
    while (lo < hi) {
        uint64_t mid = lo + (hi - lo) / 2u;
        if (ktab[mid % CHK_NCHUNK].s0 < x) lo = mid + 1u;
        else hi = mid;
    }
    return lo < end && ktab[lo % CHK_NCHUNK].s0 == x ? &ktab[lo % CHK_NCHUNK] : 0;
}
static const kchunk_t *x4_end_chunk(uint64_t sec, double x)
{
    uint64_t lo, hi, end;
    sec_range(sec, &lo, &hi);
    end = hi;
    while (lo < hi) {
        uint64_t mid = lo + (hi - lo) / 2u;
        if (ktab[mid % CHK_NCHUNK].s1 < x) lo = mid + 1u;
        else hi = mid;
    }
    return lo < end && ktab[lo % CHK_NCHUNK].s1 == x ? &ktab[lo % CHK_NCHUNK] : 0;
}
#include "tp3chk_open.h"
/* the identity gates of one entry (before its walks). A HEAD that passes sets tmp->x4 (= 1 + route) and the identity its chain's entries must repeat. */
static int x4_checked_move(uint64_t act, uint64_t ep, uint64_t cfg, uint64_t er)
{
    tp3_intake r;
    uint64_t prod = atomic_load_explicit(&si->intake.prod, memory_order_acquire);
    uint64_t h = CHK_FNV0;
    if (WU(act >= prod, act, prod) || WU(prod - act >= TP3_INTAKE_SLOTS, prod - act, TP3_INTAKE_SLOTS)) return 0;
    memcpy(&r, &si->intake.slot[act % TP3_INTAKE_SLOTS], sizeof r);
    atomic_thread_fence(memory_order_acquire);
    prod = atomic_load_explicit(&si->intake.prod, memory_order_relaxed);
    if (WU(act >= prod, act, prod) || WU(prod - act >= TP3_INTAKE_SLOTS, prod - act, TP3_INTAKE_SLOTS)) return 0;
    for (unsigned k = 0; k < TP3_INTAKE_HW; k++) {
        uint64_t u;
        memcpy(&u, (const char *)&r + k * sizeof u, sizeof u);
        h = chk_hw(h, u);
    }
    return PU(r.rhash == h, r.rhash, h) && PU(r.iseq == act, r.iseq, act) && PU(r.epoch == ep, r.epoch, ep) && PU(r.cfg_id == cfg, r.cfg_id, cfg) &&
        PUT(r.kind == TP3_IN_LINE || r.kind == TP3_IN_ARC, "not (r.kind == TP3_IN_LINE || r.kind == TP3_IN_ARC) (words: kind bits, found | wanted LINE 0x2 | ARC 0x4)", CHK_KBIT(r.kind), CHK_KBIT(TP3_IN_LINE) | CHK_KBIT(TP3_IN_ARC)) &&   /* an unsynchronized ARC move may head a chain; TAP and any sync != 0 move stay refused */
        PU(r.sync == 0, r.sync, 0) && PU(r.x4_er == er, r.x4_er, er) &&
        PU((er >> 8) == (r.canon_type == CHK_MT_TRAVERSE ? TP3_X4_ROUTE_RAPID : TP3_X4_ROUTE_FEED), er >> 8, (r.canon_type == CHK_MT_TRAVERSE ? TP3_X4_ROUTE_RAPID : TP3_X4_ROUTE_FEED));
}

static uint32_t x4_entry_gates(const uint64_t *W, int head, uint64_t sid, chain_t *tmp, int *origin_wait)
{
    const uint64_t *P = &W[TP3_X1_STEPW];
    uint64_t he[8], att[16], dig = CHK_FNV0, E, k, p;
    unsigned i, route;
    double s, vl, o, se;
    if (!online) return 0;
    if (!head) {
        const chain_t *c = chain_of(sid);
        if (!c || c->broken) return 0;                          /* CG_ORPHAN refuses it already */
        /* The HEAD bound SEND to the final sealed canonical chunk. */
        if (c->open) { const uint32_t og = x4_open_step(W, c, origin_wait); if (og) return og; } else if ((W[5] & TP3_X1_F_LAND) && WU(W[10] != c->x4send, W[10], c->x4send)) return CG_X4ID;
        if (WU1(c->zero_end, c->zero_end) || ((W[5] & TP3_X1_F_ZERO_END) && WD(c->x4s != 0.0, c->x4s, 0.0)) ||
            ((W[5] & TP3_X1_F_LAND) && WD(c->x4s == 0.0, c->x4s, 0.0))) return CG_X4ID;
        if (WU1(!c->x4, c->x4)) return CG_X4ID;                 /* a legacy chain online carries no command authority */
        if (WU(W[TP3_X1_W_CFG] != c->x4cfg, W[TP3_X1_W_CFG], c->x4cfg) || WU(W[TP3_X1_W_JOB] != c->x4job, W[TP3_X1_W_JOB], c->x4job) ||
            WU(W[TP3_X1_W_PUB] != c->x4pub, W[TP3_X1_W_PUB], c->x4pub) || WU(W[4] != c->x4w4, W[4], c->x4w4)) return CG_X4ID;
        return 0;
    }
    int recovery = P[TP3_X1_PR_TAG] == TP3_X1_REST_TAG;
    int fifo = P[TP3_X1_PR_TAG] == TP3_X1_FIFO_TAG;
    if ((fifo && WU(!P[TP3_X1_PR_PARENT], P[TP3_X1_PR_PARENT], 0u)) || WU((W[5] >> 32) != 0u, W[5] >> 32, 0u) ||
        (!recovery && !fifo && P[TP3_X1_PR_TAG] != TP3_X1_OTAG && WU(P[TP3_X1_PR_TAG] != TP3_X1_PTAG, P[TP3_X1_PR_TAG], TP3_X1_PTAG)) || WUT((P[TP3_X1_PR_TAG] == TP3_X1_OTAG || (recovery && (W[5] & TP3_X1_F_OPEN))) != !!(W[5] & TP3_X1_F_OPEN) || (P[TP3_X1_PR_TAG] == TP3_X1_OTAG && P[TP3_X1_PR_PARENT]), "open HEAD: OPEN goes with the open tag (no parent) or the rest tag (W5, tag)", W[5], P[TP3_X1_PR_TAG])) return CG_X4ID;   /* n1 != 0 (CG_FMT too) or no record: legacy or corrupt */
    for (i = 0; i < TP3_X1_PRECW; i++) dig = chk_hw(dig, P[i]);
    if (WU(dig != W[TP3_X1_W_PUB], dig, W[TP3_X1_W_PUB])) return CG_X4ID;
    if (WU(P[TP3_X1_PR_JOB] != W[TP3_X1_W_JOB], P[TP3_X1_PR_JOB], W[TP3_X1_W_JOB]) || WU(P[TP3_X1_PR_CFG] != W[TP3_X1_W_CFG], P[TP3_X1_PR_CFG], W[TP3_X1_W_CFG]) ||
        WU(W[TP3_X1_W_CFG] != lim_cfg, W[TP3_X1_W_CFG], lim_cfg)) return CG_X4ID;
    if (WU(P[TP3_X1_PR_JOB] == 0u, P[TP3_X1_PR_JOB], 0u) || WU(W[2] == 0u, W[2], 0u)) return CG_X4ID;
    uint32_t je = 0u, jk = 0u; const int jv = tp3_job_decode(P[TP3_X1_PR_JOB], &je, &jk);   /* jv 0 = not a job word */
    E = je; k = jk;
    p = P[TP3_X1_PR_PSER] & ~TP3_X1_AXES;
    if (WU(!jv, P[TP3_X1_PR_JOB], 0u) || WU(E != ck_epoch, E, ck_epoch) || WU(p < k, p, k) ||
        WU(W[2] != tp3_x4_publication_sid(E, p), W[2], tp3_x4_publication_sid(E, p))) return CG_X4ID;
    /* v28 (spec 4.2 item 6): the HEAD's job is the section of the cells of this stream epoch */
    if (WUT(!cell_sec_set || P[TP3_X1_PR_SEQ0] != cell_sec, "!cell_sec_set || P[PR_SEQ0] != cell_sec: the HEAD's job is not the section of this stream epoch's cells (SEQ0, cell section)",
            P[TP3_X1_PR_SEQ0], cell_sec)) return CG_SECKEY;
    if (WU(!P[TP3_X1_PR_LATCH], P[TP3_X1_PR_LATCH], 0u) || WU(P[TP3_X1_PR_LATCH] >= TP3_X4_LATCH_MAX, P[TP3_X1_PR_LATCH], TP3_X4_LATCH_MAX) ||
        WU(W[4] >> 16 != P[TP3_X1_PR_LATCH], W[4] >> 16, P[TP3_X1_PR_LATCH]) ||
        ((W[4] & 0xffffu) && (WU1(!fifo, fifo) || WU(disposition[A_SID] != sid, disposition[A_SID], sid) ||
         WU(disposition[A_W4] != W[4], disposition[A_W4], W[4]) || WU(issued_ordinal(W[0]-1u, W) != 0, issued_ordinal(W[0]-1u, W), 0u)))) return CG_X4ID;
    {
        const x4pin_t *pin = x4_pin_of(sid);
        if (WUT(!pin, "!pin: no checker pin holds this sid (sid, highest claim pinned)", sid, x4p_seen) ||
            WU(pin->latch != P[TP3_X1_PR_LATCH], pin->latch, P[TP3_X1_PR_LATCH])) return CG_X4ID;
        memcpy(he, pin->e, sizeof he);
        memcpy(att, pin->origin, sizeof att);
    }
    if (WU(he[TP3_X4H_NET] != P[TP3_X1_PR_NET], he[TP3_X4H_NET], P[TP3_X1_PR_NET]) || WU(he[TP3_X4H_FSF] != P[TP3_X1_PR_FSF], he[TP3_X4H_FSF], P[TP3_X1_PR_FSF]) ||
        WU(he[TP3_X4H_FSR] != P[TP3_X1_PR_FSR], he[TP3_X4H_FSR], P[TP3_X1_PR_FSR]) || WU(he[TP3_X4H_VLIM] != P[TP3_X1_PR_VLIM], he[TP3_X4H_VLIM], P[TP3_X1_PR_VLIM]) ||
        WU(he[TP3_X4H_ER] != P[TP3_X1_PR_ER], he[TP3_X4H_ER], P[TP3_X1_PR_ER]) || WU(he[TP3_X4H_ISEQ] != P[TP3_X1_PR_LISEQ], he[TP3_X4H_ISEQ], P[TP3_X1_PR_LISEQ])) return CG_X4ID;
    if (!x4_checked_move(P[TP3_X1_PR_ACT], W[1] >> 32, W[TP3_X1_W_CFG], P[TP3_X1_PR_ER]) ||   /* its failing part is recorded inside x4_checked_move */
        WU(att[TP3_X4O_TICK] != P[TP3_X1_PR_REPORT], att[TP3_X4O_TICK], P[TP3_X1_PR_REPORT]) || WU(att[TP3_X4O_XE] != W[1], att[TP3_X4O_XE], W[1]) ||
        WU(att[TP3_X4O_CFG] != W[TP3_X1_W_CFG], att[TP3_X4O_CFG], W[TP3_X1_W_CFG]) || WU(att[TP3_X4O_LATCH] != P[TP3_X1_PR_LATCH], att[TP3_X4O_LATCH], P[TP3_X1_PR_LATCH]) ||
        WU((att[TP3_X4O_FLAGS] >> 32) != P[TP3_X1_PR_ER], att[TP3_X4O_FLAGS] >> 32, P[TP3_X1_PR_ER]) ||
        WU((att[TP3_X4O_FLAGS] & (TP3_X4F_STOP_PROGRESS | TP3_X4F_REST_ZERO)), att[TP3_X4O_FLAGS], (TP3_X4F_STOP_PROGRESS | TP3_X4F_REST_ZERO)) ||
        WU(att[TP3_X4O_ACT] != P[TP3_X1_PR_ACT], att[TP3_X4O_ACT], P[TP3_X1_PR_ACT]) || WU(!(att[TP3_X4O_FLAGS] & TP3_X4F_VALID), att[TP3_X4O_FLAGS], TP3_X4F_VALID)) return CG_X4ID;
    s = chk_bitsd(P[TP3_X1_PR_SCALE]);
    vl = chk_bitsd(P[TP3_X1_PR_VLIM]);
    o = chk_bitsd(P[TP3_X1_PR_ORIGIN]);
    se = chk_bitsd(P[TP3_X1_PR_SEND]);
    const int later = P[TP3_X1_PR_TAG] == TP3_X1_REST_TAG && (W[5] & TP3_X1_F_OPEN);      /* tp3_frame.h: the record names the job's origin and the end it declares as the chunks do; here they are compared with positions kept */
    const kchunk_t *const kend = later ? k_by_seq(P[TP3_X1_PR_SEQ0], P[TP3_X1_PR_SEQ1]) : 0;
    if (later) {
        o -= fr_way(0u);
        if (isfinite(se)) se = kend ? kend->s1 : CHK_BIG;
    }
    route = (unsigned)((P[TP3_X1_PR_ER] >> 8) & 0xFFu);
    if (WU(P[TP3_X1_PR_SCALE] != P[TP3_X1_PR_NET], P[TP3_X1_PR_SCALE], P[TP3_X1_PR_NET]) || !(PD1(isfinite(s), s) && PD(s >= 0.0, s, 0.0)) ||
        !(PD1(isfinite(vl), vl) && PD(vl >= 0.0, vl, 0.0)) || WU(route > TP3_X4_ROUTE_RAPID, route, TP3_X4_ROUTE_RAPID) ||
        WU((P[TP3_X1_PR_ER] >> 16) != 0u, P[TP3_X1_PR_ER] >> 16, 0u)) return CG_X4ID;      /* one effective vector for the whole publication. */
    if (WU((s == 0.0) != !!(att[TP3_X4O_FLAGS] & TP3_X4F_ZERO_PLAY_TIME), s == 0.0, !!(att[TP3_X4O_FLAGS] & TP3_X4F_ZERO_PLAY_TIME)) ||
        (s == 0.0 && (WU1(!fifo, fifo) || !PD(chk_bitsd(W[8]) > 0.0, chk_bitsd(W[8]), 0.0)))) return CG_X4ID;
    if (fifo && WU(!(att[TP3_X4O_FLAGS] & (TP3_X4F_PLAY_TIME | TP3_X4F_ZERO_PLAY_TIME)), att[TP3_X4O_FLAGS], (TP3_X4F_PLAY_TIME | TP3_X4F_ZERO_PLAY_TIME)))
        return CG_X4ID;
    if (WU(P[TP3_X1_PR_ACT] < P[TP3_X1_PR_ISEQ0], P[TP3_X1_PR_ACT], P[TP3_X1_PR_ISEQ0]) || WU(P[TP3_X1_PR_ACT] > P[TP3_X1_PR_ISEQ1], P[TP3_X1_PR_ACT], P[TP3_X1_PR_ISEQ1]) ||
        WU(P[TP3_X1_PR_ISEQ1] < P[TP3_X1_PR_ISEQ0], P[TP3_X1_PR_ISEQ1], P[TP3_X1_PR_ISEQ0]) || WU(P[TP3_X1_PR_SEQ1] < P[TP3_X1_PR_SEQ0], P[TP3_X1_PR_SEQ1], P[TP3_X1_PR_SEQ0]) ||
        !(PD1(isfinite(o), o) && PD1(isfinite(se), se) && PD(se > o, se, o))) return CG_X4ID;
    if (WU(recovery != ((att[TP3_X4O_FLAGS] & TP3_X4F_REST_READY) != 0), recovery, att[TP3_X4O_FLAGS])) return CG_X4ID;
    if (recovery) {
        const srec_t *old = sealed_record(W[1], P[TP3_X1_PR_PARENT], att[TP3_X4O_G]);
        uint64_t st = att[TP3_X4O_ST], move = P[TP3_X1_PR_ACT];
        if (!old && rest_copy.valid == 1 && rest_copy.xe == W[1] && rest_copy.sid == P[TP3_X1_PR_PARENT] && rest_copy.gidx == att[TP3_X4O_G]) old = &rest_copy;
        if (WUT(!old, "!old: no sealed record for (parent sid, attested g)", P[TP3_X1_PR_PARENT], att[TP3_X4O_G]) || WU(old->cfg != lim_cfg, old->cfg, lim_cfg) ||
            WU(old->L != lim_L, old->L, lim_L) || WU(!old->pub, old->pub, 0u) || WU1(!old->stop_walked, old->stop_walked) ||
            WU(old->job != P[TP3_X1_PR_JOB], old->job, P[TP3_X1_PR_JOB]) || WU(old->job != att[TP3_X4O_JOB], old->job, att[TP3_X4O_JOB]) ||
            WU(old->w11 != P[TP3_X1_PR_PARENT_HASH], old->w11, P[TP3_X1_PR_PARENT_HASH]) || WU(old->w11 != att[TP3_X4O_HASH], old->w11, att[TP3_X4O_HASH]) ||
            WU(old->w4 != att[TP3_X4O_W4], old->w4, att[TP3_X4O_W4]) || WU(W[4] <= old->w4, W[4], old->w4) || WU(sid <= old->sid, sid, old->sid) ||
            WU((old->flags & TP3_X1_F_LAND), old->flags, TP3_X1_F_LAND) || WUT((old->flags ^ W[5]) & TP3_X1_F_OPEN, "a restart is OPEN exactly when the step it goes on from was (flags of that step, W5)", old->flags, W[5]) || WU(att[TP3_X4O_PARENT] != old->sid, att[TP3_X4O_PARENT], old->sid) ||
            WU(!P[TP3_X1_PR_JOIN], P[TP3_X1_PR_JOIN], 0u) || WU(P[TP3_X1_PR_JOIN] != att[TP3_X4O_REST_SEQ], P[TP3_X1_PR_JOIN], att[TP3_X4O_REST_SEQ]) ||
            WU(att[TP3_X4O_REST_EFFECTS] < move, att[TP3_X4O_REST_EFFECTS], move) || WU(att[TP3_X4O_REST_EFFECTS] - move > 1u, att[TP3_X4O_REST_EFFECTS] - move, 1u) ||
            WU((st != (4u << 8 | 1u << 16) && st != (1u | 4u << 8 | 1u << 16)), st, (4u << 8 | 1u << 16)) ||
            WU(W[3] != 1u, W[3], 1u) || WU(W[7] != rec_low(old->stop_x, old), W[7], rec_low(old->stop_x, old)) || WU(W[7] != rec_low(att[TP3_X4O_X], old), W[7], rec_low(att[TP3_X4O_X], old)) || WU(W[8], W[8], 0u) || WU(W[9], W[9], 0u) ||
            !(PD(chk_bitsd(W[7]) >= o, chk_bitsd(W[7]), o) && PD(chk_bitsd(W[7]) < se, chk_bitsd(W[7]), se))) return CG_X4ID;
        if (old != &rest_copy) rest_copy = *old;
    } else if (P[TP3_X1_PR_PARENT]) {
        const srec_t *parent = sealed_record(W[1], P[TP3_X1_PR_PARENT], P[TP3_X1_PR_JOIN]);
        double x = chk_bitsd(W[7]);
        const srec_t *anchor = sealed_record(W[1], P[TP3_X1_PR_PARENT], att[TP3_X4O_G]);
        if (WUT(!parent, "!parent: no sealed record for (parent sid, join g)", P[TP3_X1_PR_PARENT], P[TP3_X1_PR_JOIN]) ||
            WUT(!anchor, "!anchor: no sealed record for (parent sid, attested g)", P[TP3_X1_PR_PARENT], att[TP3_X4O_G]) || WU(!anchor->pub, anchor->pub, 0u) ||
            WU(anchor->cfg != lim_cfg, anchor->cfg, lim_cfg) || WU(anchor->L != lim_L, anchor->L, lim_L) ||
            WU(anchor->job != P[TP3_X1_PR_JOB], anchor->job, P[TP3_X1_PR_JOB]) || WU(anchor->w4 != att[TP3_X4O_W4], anchor->w4, att[TP3_X4O_W4]) ||
            WU(att[TP3_X4O_PARENT] != P[TP3_X1_PR_PARENT], att[TP3_X4O_PARENT], P[TP3_X1_PR_PARENT]) || WU(att[TP3_X4O_HASH] != anchor->w11, att[TP3_X4O_HASH], anchor->w11) ||
            WU(att[TP3_X4O_JOB] != anchor->job, att[TP3_X4O_JOB], anchor->job) || WU(sid <= anchor->sid, sid, anchor->sid) || WU(W[4] <= anchor->w4, W[4], anchor->w4) ||
            WU(att[TP3_X4O_X] != anchor->end[0], att[TP3_X4O_X], anchor->end[0]) || WU(att[TP3_X4O_V] != anchor->end[1], att[TP3_X4O_V], anchor->end[1]) ||
            WU(att[TP3_X4O_A] != anchor->end[2], att[TP3_X4O_A], anchor->end[2]) || WU(W[3] != P[TP3_X1_PR_JOIN], W[3], P[TP3_X1_PR_JOIN]) ||
            WU(W[7] != parent->end[0], W[7], parent->end[0]) || WU(W[8] != parent->end[1], W[8], parent->end[1]) || WU(W[9] != parent->end[2], W[9], parent->end[2]) ||
            WU((att[TP3_X4O_ST] & 0x1ffffu) != (2u | 1u << 8 | 1u << 16), att[TP3_X4O_ST] & 0x1ffffu, (2u | 1u << 8 | 1u << 16)) ||
            !(PD(x >= o, x, o) && PD(x < se, x, se))) return CG_X4ID;
        if (fifo) {
            if (WU(P[TP3_X1_PR_PARENT_HASH] != anchor->pub, P[TP3_X1_PR_PARENT_HASH], anchor->pub) || WU(parent->cfg != anchor->cfg, parent->cfg, anchor->cfg) ||
                WU(parent->L != anchor->L, parent->L, anchor->L) || WU(parent->job != anchor->job, parent->job, anchor->job) || WU(parent->w4 != anchor->w4, parent->w4, anchor->w4) ||
                WU(parent->pub != anchor->pub, parent->pub, anchor->pub) || WU1(!parent->stop_walked, parent->stop_walked) ||
                WU((parent->flags & (TP3_X1_F_HEAD | TP3_X1_F_INTERNAL_STOP | TP3_X1_F_ZERO_END | TP3_X1_F_LAND)), parent->flags, (TP3_X1_F_HEAD | TP3_X1_F_INTERNAL_STOP | TP3_X1_F_ZERO_END | TP3_X1_F_LAND)))
                return CG_X4ID;
            /* The attested tail may precede the producer's already submitted
             * horizon. Count that interval separately from the private gap.
             * Every intervening STEP must already have sealed in FIFO order. */
            const srec_t *lower = parent->gidx < anchor->gidx ? parent : anchor;
            const srec_t *upper = lower == parent ? anchor : parent;
            uint64_t span = upper->gidx - lower->gidx;
            if (WU(span > TP3_X1_RING, span, TP3_X1_RING)) return CG_X4ID;
            for (uint64_t delta = 1u; delta <= span; delta++) {
                const srec_t *step = sealed_record(W[1], lower->sid, lower->gidx + delta);
                if (WUT(!step, "!step: no sealed record for (lower sid, g)", lower->sid, lower->gidx + delta) || WU(step->cfg != lim_cfg, step->cfg, lim_cfg) ||
                    WU(step->L != lim_L, step->L, lim_L) || WU1(!step->stop_walked, step->stop_walked) ||
                    WU(step->pub != lower->pub, step->pub, lower->pub) || WU(step->job != lower->job, step->job, lower->job) || WU(step->w4 != lower->w4, step->w4, lower->w4) ||
                    WU(step->cserial != lower->cserial + delta, step->cserial, lower->cserial + delta) || WU(step->vserial != lower->vserial + delta, step->vserial, lower->vserial + delta) ||
                    WU((step->flags & (TP3_X1_F_HEAD | TP3_X1_F_INTERNAL_STOP | TP3_X1_F_ZERO_END | TP3_X1_F_LAND)), step->flags, (TP3_X1_F_HEAD | TP3_X1_F_INTERNAL_STOP | TP3_X1_F_ZERO_END | TP3_X1_F_LAND)))
                    return CG_X4ID;
            }
        } else if (WUT(parent != anchor, "parent != anchor: the join record is not the attested record (join g, attested g)", parent->gidx, anchor->gidx) ||
                   WU(P[TP3_X1_PR_PARENT_HASH] != parent->w11, P[TP3_X1_PR_PARENT_HASH], parent->w11)) return CG_X4ID;
        const kchunk_t *seam = x4_chunk_at(P[TP3_X1_PR_SEQ0], x);
        if (WDT(!seam, "!seam: no sealed chunk at the HEAD's position (x, horizon)", x, ck_horizon) || WU(seam->cfg != lim_cfg, seam->cfg, lim_cfg) ||
            WU(seam->route != (int)route, (int64_t)seam->route, route) || WU(seam->er != P[TP3_X1_PR_ER], seam->er, P[TP3_X1_PR_ER]) ||
            !(PD1(isfinite(seam->feed), seam->feed) && PD(seam->feed > 0.0, seam->feed, 0.0))) return CG_X4ID;
        double target = tp3_ovr_mul(seam->feed, s); const double Ccur = target, Rseam = (seam->kind == TP3_PIECE_BLEND && seam->Rchk >= 1.0) ? seam->Rchk : 1.0;   /* the UNCHANGED Base v6 target C_cur alone starts and ends the legacy bridge */
        const double vs = vl * seam->slide;                     /* the slider along the way of this piece; 0 = none */
        if (vs > 0.0 && vs < target) target = vs;
        tmp->moving_x = x;
        if (!dev_mode && (WU1(parent->bridge, parent->bridge) || WU1(parent->bb, parent->bb))) return CG_X4ID; /* no new command can restart an uncompleted bridge */
        double pk = chk_bitsd(W[8]);                            /* the unavoidable peak, same expression as producer and section */
        {
            unsigned lo = 0, hi = ncell;
            while (lo < hi) {
                unsigned mid = lo + (hi - lo) / 2u;
                if (cells[mid].s1 <= x) lo = mid + 1u;
                else hi = mid;
            }
            if (lo < ncell && cells[lo].s0 <= x) {              /* no cell: the speed itself, as before */
                double v = chk_bitsd(W[8]), a = chk_bitsd(W[9]);
                double J = cells[lo].J * (1.0 - 1e-7);
                pk = (a > 0.0) ? (v + (a / J) * (a * 0.5)) : v;
            }
        }
        /* TWO independent triggers, both then judged on every step and stored-stop window (conjunctively). The legacy trigger is the Base v6 comparison on C_cur (and a positive vLimit),
         * word for word; the blend-feed trigger is the exact real product R * pk > C_cur (or pk above a positive vLimit). Each phase keeps its own prior authority. Since R >= 1,
         * pk > C_cur implies R * pk > C_cur: the blend-feed phase never ends before the legacy one, and each one can start without the other. */
        const int trig_legacy = pk > target;
        const int trig_bb = !(pk <= 0.0) && (!tp3_exact_product_le(Rseam, pk, Ccur) || (vs > 0.0 && pk > vs));
        if (!dev_mode && (trig_legacy || trig_bb)) {
            if (WU(route != TP3_X4_ROUTE_FEED, route, TP3_X4_ROUTE_FEED) || WU(parent->er != P[TP3_X1_PR_ER], parent->er, P[TP3_X1_PR_ER]) || !PD(parent->scale > s, parent->scale, s) ||
                (vs > 0.0 && WD(chk_bitsd(W[8]) > vs, chk_bitsd(W[8]), vs))) return CG_X4CAP;
            if (trig_legacy) { tmp->bridge = 1;                 /* the legacy phase and its authority: exactly Base v6 */
            tmp->seam_seq = seam->seq;
            tmp->prior_scale = parent->scale;
            tmp->prior_vlim = parent->vlim; }
            if (trig_bb) { tmp->bb = 1; tmp->bb_seam = seam->seq; tmp->bb_scale = parent->scale; tmp->bb_vlim = parent->vlim; } /* the blend-feed phase, its own prior authority */
        }
    } else if ((att[TP3_X4O_ST] & 0xffu) == 1u) {
        const srec_t *old = sealed_record(W[1], att[TP3_X4O_PARENT], W[3]);
        if (WUT(!old, "!old: no sealed record for (attested parent sid, g)", att[TP3_X4O_PARENT], W[3]) || WU(old->cfg != lim_cfg, old->cfg, lim_cfg) || WU(old->L != lim_L, old->L, lim_L) ||
            WU(old->w11 != att[TP3_X4O_HASH], old->w11, att[TP3_X4O_HASH]) || WU(sid <= old->sid, sid, old->sid) ||
            WU(W[4] <= att[TP3_X4O_W4], W[4], att[TP3_X4O_W4]) || WU(W[3] != att[TP3_X4O_G], W[3], att[TP3_X4O_G]) ||
            WU(W[TP3_X1_W_JOB] != att[TP3_X4O_JOB], W[TP3_X1_W_JOB], att[TP3_X4O_JOB]) || WU(W[7] != att[TP3_X4O_X], W[7], att[TP3_X4O_X]) ||
            WU(W[8] != att[TP3_X4O_V], W[8], att[TP3_X4O_V]) || WU(W[9] != att[TP3_X4O_A], W[9], att[TP3_X4O_A]) ||
            WU(W[7] != P[TP3_X1_PR_ORIGIN], W[7], P[TP3_X1_PR_ORIGIN]) || WU(W[8], W[8], 0u) || WU(W[9], W[9], 0u) ||
            WU(P[TP3_X1_PR_JOIN], P[TP3_X1_PR_JOIN], 0u) || WU(P[TP3_X1_PR_PARENT_HASH], P[TP3_X1_PR_PARENT_HASH], 0u) ||
            WU(P[TP3_X1_PR_ACT] != P[TP3_X1_PR_ISEQ0], P[TP3_X1_PR_ACT], P[TP3_X1_PR_ISEQ0])) return CG_X4ID;
    } else if (WU(P[TP3_X1_PR_JOIN], P[TP3_X1_PR_JOIN], 0u) || WU(P[TP3_X1_PR_PARENT_HASH], P[TP3_X1_PR_PARENT_HASH], 0u) ||
               WU(att[TP3_X4O_PARENT], att[TP3_X4O_PARENT], 0u) || WU((att[TP3_X4O_ST] & 0xffu) != 0u, att[TP3_X4O_ST] & 0xffu, 0u) ||
               WU(P[TP3_X1_PR_ACT] != P[TP3_X1_PR_ISEQ0], P[TP3_X1_PR_ACT], P[TP3_X1_PR_ISEQ0]) ||
               WU(W[7] != P[TP3_X1_PR_ORIGIN], W[7], P[TP3_X1_PR_ORIGIN]) || WU(W[8], W[8], 0u) || WU(W[9], W[9], 0u)) return CG_X4ID;
    /* the record bound to what the checker itself sealed and to the latch's source, not only to itself. (1) Source origin: RT made the latch
     * while a move at or before the job's first move was active (a latch can never come from a move after the one RT stood at when the producer read it).
     * (2) The job's first sealed chunk: the sealed chunk holding the record's origin is the job's first chunk, seq SEQ0 and iseq ISEQ0 (integers, exact).
     * (3) Every chunk a walk of this chain looks up lies in [SEQ0, SEQ1] and its moves in [ISEQ0, ISEQ1] (x4_cap_piece). */
    {
        const uint64_t sq = P[TP3_X1_PR_SEQ0];
        const kchunk_t *k0 = x4_origin_chunk(sq, o);
        const kchunk_t *ke = later ? kend : x4_end_chunk(sq, se);
        if (WU(he[TP3_X4H_ISEQ] > P[TP3_X1_PR_ACT], he[TP3_X4H_ISEQ], P[TP3_X1_PR_ACT])) return CG_X4ID;
        /* The previous chunk's inclusive endpoint is not the next job's origin
         * chunk. Its cells can arrive before chunks_online seals that successor. */
        if (!k0 && WUT(P[TP3_X1_PR_PARENT] && !(recovery && (W[5] & TP3_X1_F_OPEN)), "no sealed chunk starts at the record's origin and the HEAD has a parent (origin word, parent sid)", P[TP3_X1_PR_ORIGIN], P[TP3_X1_PR_PARENT])) return CG_X4ID;
        if (!k0 && P[TP3_X1_PR_PARENT]) {       /* a restart in an open job: its first chunk may be gone from the table; the end chunk below carries the job's first seq, iseq and origin, sealed, and all three are compared */
        } else if (!k0) {
            if (WU1(!ck_base_set, ck_base_set) || WU1(ck_broken, ck_broken) || WD(sec_below(sq, o, 0), o, ck_horizon) ||
                (k_lost && WD(sq < k_lost_sec || (sq == k_lost_sec && o < k_lost_s1), o, k_lost_s1))) return CG_X4ID;
            *origin_wait = 1;
        } else if (WU(k0->seq != P[TP3_X1_PR_SEQ0], k0->seq, P[TP3_X1_PR_SEQ0]) || WU(k0->iseq != P[TP3_X1_PR_ISEQ0], k0->iseq, P[TP3_X1_PR_ISEQ0])) return CG_X4ID;
        /* The declared final range and row digest must come from the
         * complete sealed canonical job, not only the producer's record. */
        if (!ke) {
            if (WU1(!ck_base_set, ck_base_set) || WU1(ck_broken, ck_broken) || WD(sec_below(sq, se, 1), se, ck_horizon) || (later && WU(P[TP3_X1_PR_SEQ1] < ck_seq, P[TP3_X1_PR_SEQ1], ck_seq))) return CG_X4ID;
            *origin_wait = 1;
        } else if ((!(W[5] & TP3_X1_F_OPEN) && (WU1(ke->stop_end != 1, ke->stop_end) || WU1(!ke->seg_end, ke->seg_end))) || WU(ke->seq != P[TP3_X1_PR_SEQ1], ke->seq, P[TP3_X1_PR_SEQ1]) ||
            WU(ke->iseq + (uint64_t)ke->nmid != P[TP3_X1_PR_ISEQ1], ke->iseq + (uint64_t)ke->nmid, P[TP3_X1_PR_ISEQ1]) ||
            WU(ke->job_seq0 != P[TP3_X1_PR_SEQ0], ke->job_seq0, P[TP3_X1_PR_SEQ0]) || WU(ke->job_iseq0 != P[TP3_X1_PR_ISEQ0], ke->job_iseq0, P[TP3_X1_PR_ISEQ0]) ||
            WU(ke->job_origin != P[TP3_X1_PR_ORIGIN], ke->job_origin, P[TP3_X1_PR_ORIGIN]) ||
            WU(ke->rows_digest != P[TP3_X1_PR_ROWS], ke->rows_digest, P[TP3_X1_PR_ROWS]) || WU(chk_dbits(ke->s1w) != P[TP3_X1_PR_SEND], chk_dbits(ke->s1w), P[TP3_X1_PR_SEND])) return CG_X4ID;
    }
    tmp->x4q0 = P[TP3_X1_PR_SEQ0];
    tmp->x4q1 = P[TP3_X1_PR_SEQ1];
    tmp->x4send = P[TP3_X1_PR_SEND];
    tmp->x4i0 = P[TP3_X1_PR_ISEQ0];
    tmp->x4i1 = P[TP3_X1_PR_ISEQ1];
    tmp->x4 = 1 + (int)route;
    tmp->keyed_fifo = fifo && issued_ordinal(W[0] - 1u, W) == 0;
    tmp->x4cfg = W[TP3_X1_W_CFG];
    tmp->x4job = W[TP3_X1_W_JOB];
    tmp->x4pub = W[TP3_X1_W_PUB];
    tmp->x4w4 = W[4];
    tmp->x4er = P[TP3_X1_PR_ER];
    tmp->x4s = s;
    tmp->x4vlim = vl; if (dev_mode) dev_hi_start(W[1] >> 32, P[TP3_X1_PR_LATCH], he);
    return 0;
}

/* the sealed chunk holding position x (s0 <= x < s1; the last kept chunk also holds its own s1), or NULL: below ck_base, overwritten, or beyond what is sealed */
static uint64_t at_last;                 /* running index of the chunk x4_chunk_at found last */
static const kchunk_t *x4_chunk_at(uint64_t sec, double x)
{
    uint64_t lo, hi, first, end;
    const kchunk_t *kc;
    if (sec_lost(sec, x)) return 0;
    for (lo = at_last; lo < nk && lo <= at_last + 1u && nk - lo <= CHK_NCHUNK; lo++) {       /* the chunk found last or the next one: s0 <= x < s1 is true for one chunk of a section only, the one the search below finds */
        kc = &ktab[lo % CHK_NCHUNK];
        if (kc->job_seq0 == sec && kc->s0 <= x && x < kc->s1) { at_last = lo; return kc; }
    }
    sec_range(sec, &lo, &hi);
    first = lo;
    end = hi;
    while (lo < hi) {
        uint64_t mid = lo + (hi - lo) / 2u;
        if (ktab[mid % CHK_NCHUNK].s1 <= x) lo = mid + 1u;
        else hi = mid;
    }
    if (lo == end) {                                            /* the section's last chunk also holds its own s1 */
        if (end > first && ktab[(end - 1u) % CHK_NCHUNK].s1 == x) return &ktab[(end - 1u) % CHK_NCHUNK];
        return 0;
    }
    kc = &ktab[lo % CHK_NCHUNK]; if (kc->s0 <= x) at_last = lo;
    return kc->s0 <= x ? kc : 0;
}

/* the report table of the development mode, key = (rule line, section, path chunk). Judging only fills it; its text is formed in summary, after the play window. */
#define DEV_ROWS 256u
typedef struct { uint64_t sec, seq, move, g, ms, wms, count, l, r, wl; const char *part; double path, slider, ex; int line, cls, pc; } dev_row_t;
static dev_row_t dev_rows[DEV_ROWS];
static unsigned dev_nrows;
static unsigned long long dev_n[4], dev_rest;          /* occurrences per class; occurrences not held (table full) */

static void dev_row(int cls, int line, const char *part, int pc, double path, uint64_t l, uint64_t r, uint64_t wl, double ex, uint64_t count, uint64_t g)
{
    const kchunk_t *kc = (line && cell_sec_set && isfinite(path)) ? x4_chunk_at(cell_sec, path) : 0;
    const uint64_t sec = cell_sec_set ? cell_sec : 0u, seq = kc ? kc->seq : UINT64_MAX;
    dev_row_t *w = 0;
    unsigned i;
    dev_n[cls] += count;
    for (i = 0; i < dev_nrows; i++)
        if (dev_rows[i].line == line && dev_rows[i].cls == cls && dev_rows[i].sec == sec && dev_rows[i].seq == seq) { w = &dev_rows[i]; break; }
    if (!w) {
        if (dev_nrows == DEV_ROWS) { dev_rest += count; return; }
        w = &dev_rows[dev_nrows++];
        w->line = line; w->cls = cls; w->sec = sec; w->seq = seq; w->move = kc ? kc->iseq : UINT64_MAX;
        w->part = part; w->pc = pc; w->path = path + (line ? fr_way(0u) : 0.0); w->l = l; w->r = r; w->g = g; w->ms = dev_ms; w->slider = dev_cur_s;
        w->count = 0u; w->ex = -1.0;
    }
    w->count += count;
    if (ex > w->ex) { w->ex = ex; w->wl = wl; w->wms = dev_ms; }
}

static void dev_report(uint64_t g, uint32_t sm, uint32_t pm, uint32_t cg, uint64_t fl)   /* one sealed step or start entry */
{
    const int has[4] = { 0, ((sm | pm) & DEV_WALK) != 0u || (cg & CG_CERT) != 0u, (cg & CG_X4CAP) != 0u, (cg & DEV_P2) != 0u };
    int seen[4] = { 0, 0, 0, 0 }, c;
    unsigned i;
    if (!(fl & TP3_X1_F_HEAD)) dev_ms++;
    if (!(has[1] || has[2] || has[3])) return;
    for (i = 0; i < why_n; i++) {
        const chk_why_t *e = &why_tab[i];
        uint64_t l = e->l, r = e->r, wl = why_wl[i];
        c = why_c[i];
        if (!has[c]) continue;
        seen[c] = 1;
        if (rp_diag.set && strstr(e->part, "published feed cap")) { l = wl = chk_dbits(rp_diag.R * rp_diag.v); r = chk_dbits(rp_diag.C); }   /* the blend rule records (R, C): report R * v against C */
        dev_row(c, e->line, e->part, e->pc, why_s[i], l, r, wl, why_ex[i], 1u + (uint64_t)e->rep, g);
    }
    for (c = 1; c < 4; c++)
        if (has[c] && !seen[c]) dev_row(c, 0, "report bit without a recorded site", -1, 0.0, cg, (uint64_t)sm | ((uint64_t)pm << 32), cg, 0.0, 1u, g);
}

static const char *dev_words(const char *part, const char **unit, int *isint)
{
    static const struct { const char *key, *words, *unit; int isint; } tab[] = {
        { "over(fabs(j), c->J)", "jerk above the limit of the path piece", "mm/s^3", 0 },
        { "over(v2, c->V)", "speed at the end of a piece above the limit of the path piece", "mm/s", 0 },
        { "over(fabs(a2), c->A)", "acceleration above the limit of the path piece", "mm/s^2", 0 },
        { "over(vp, c->V)", "peak speed inside a piece above the limit of the path piece", "mm/s", 0 },
        { "over(v2, c1->V)", "speed above the limit of the next path piece at its border", "mm/s", 0 },
        { "over(fabs(a2), c1->A)", "acceleration above the limit of the next path piece at its border", "mm/s^2", 0 },
        { "over(w->v, c->V)", "start speed above the limit of the path piece", "mm/s", 0 },
        { "over(fabs(w->a), c->A)", "start acceleration above the limit of the path piece", "mm/s^2", 0 },
        { "P2''g result code", "stored stop does not brake promptly (1 cruise, 2 hold, 3 re-acceleration, 4 slow, 6 floor)", "code", 1 },
        { "published feed cap", "blend speed times R above the published feed cap", "mm/s", 0 },
        { "x4_vmax(v, a, j, t0, t1) <= cap", "speed above the slider / velocity-limit cap", "mm/s", 0 },
        { "start_v == cap", "speed at the cap and still rising", "mm/s", 0 },
        { "report bit without", "report bit without a recorded site (cg, step | stop mask)", "bits", 1 } };
    unsigned i;
    for (i = 0; i < sizeof tab / sizeof tab[0]; i++)
        if (strstr(part, tab[i].key)) { *unit = tab[i].unit; *isint = tab[i].isint; return tab[i].words; }
    *unit = "-"; *isint = 0;
    return part;
}

static void dev_summary(FILE *f)
{
    static const char *const cn[4] = { "-", "machine-limit", "slider", "stop-promptness" };
    unsigned i;
    for (i = 0; i < dev_nrows; i++) {
        const dev_row_t *w = &dev_rows[i];
        const char *unit;
        int isint;
        const char *words = dev_words(w->part, &unit, &isint);
        fprintf(f, "tp3chk: REPORT %s %s found %.17g allowed %.17g %s | from tp3chk.c:%d | where path %.6f move %lld section %llu piece %s %d | when %llu ms step %llu slider %.6g | count %llu worst %.17g at %llu ms\n",
                cn[w->cls], words, isint ? (double)w->l : chk_bitsd(w->l), isint ? (double)w->r : chk_bitsd(w->r), unit, w->line, w->path,
                w->move == UINT64_MAX ? -1LL : (long long)w->move, (unsigned long long)w->sec, w->pc < 0 ? "-" : (w->pc & 0x20000) ? "STOP" : "STEP", w->pc < 0 ? -1 : (w->pc & 0xffff),
                (unsigned long long)w->ms, (unsigned long long)w->g, w->slider, (unsigned long long)w->count, isint ? (double)w->wl : chk_bitsd(w->wl), (unsigned long long)w->wms);
    }
    if (dev_rest) fprintf(f, "tp3chk: REPORT table full (%u rows): %llu further occurrences not listed\n", DEV_ROWS, dev_rest);
    if (dev_lost_n) fprintf(f, "tp3chk: REPORT slider rule not judged after a lost latch record (%llu time(s)): off until the next program\n", dev_lost_n);
    fprintf(f, "# tp3chk: mode %s reports machine-limit %llu slider %llu stop-promptness %llu rows %u lost %llu\n", dev_report_only ? "development" : "strict", dev_n[1], dev_n[2], dev_n[3], dev_nrows, dev_rest);
}

/* an outward bound of |x4_position(x, v, a, j, t) - x(t)| for the exact cubic of the binary64 words x, v, a, j at the binary64 time t >= 0: x4_position is at most 10 roundings of the terms
 * |x|, |v| t, |a| t^2 / 2, |j| t^3 / 6 (10 u < 2^-49 of their sum), so 2^-46 holds a factor 8 to spare, which also covers the rounding of this bound and of the sum and difference it enters; DBL_MIN covers underflow
 * (the same bound as the single-window enclosure in x4_cap_interval). */
static double x4_pos_err(double x, double v, double a, double j, double t)
{
    return 0x1p-46 * (fabs(x) + fabs(v) * fabs(t) + fabs(a) * t * t / 2.0 + fabs(j) * fabs(t) * t * t / 6.0) + DBL_MIN;
}
/* the time in [tl, th] at which the piece's position reaches xt (64 halvings of the checker's own grouping); an OUTWARD bracket of the exact crossing (the rounded position moved by x4_pos_err): side 0 = the low end (exact x(tl) <= xt, or tl the start), 1 = the high end (exact x(th) >= xt, or th the end) */
static double x4_time_at(double x, double v, double a, double j, double tl, double th, double xt, int side)
{
    int it;
    for (it = 0; it < 64 && th > tl; it++) {
        double tm = tl + (th - tl) * 0.5;
        double xm = x + (v * tm + a * tm * tm / 2.0 + j * tm * tm * tm / 6.0), ex = x4_pos_err(x, v, a, j, tm);
        if (tm <= tl || tm >= th) break;
        if (side ? xm - ex < xt : xm + ex < xt) tl = tm;
        else th = tm;
    }
    return side ? th : tl;
}

#define CHK_X4_PIECE_CHUNKS 64u          /* chunks one piece may cross before the gate refuses (bounded work; a 1 ms piece crossing more is not a product shape) */
#define x4_vmax chk_x4_vmax                /* the shared kernels (tp3chk_eval.h); the why texts keep these names (# does not expand) */
#define x4_position chk_x4_position

/* 1 = R |v(t)| <= C on [t0, t1] for certain, from plain doubles; 0 = not decided here: tp3_rp_speed_le decides in exact integers. S bounds every term of v(t) on [0, t1]. Each value below is at most 8 roundings of terms inside S
 * away from the real one (8 u S = 2^-50 S), the vertex value is taken at the rounded vertex, d <= 2^-51 t1 beside the real one, where v differs by j d^2 / 2 only; 2^-44 S holds all of it 32 times over, the two products carry
 * 2^-50 each. The words must be mild (0, or 2^-250 .. 2^250): there tp3_rp_speed_le is never "unprovable", so it would say 1 as well. */
#define RP_MILD(q) ((q) == 0.0 || (fabs(q) > 0x1p-250 && fabs(q) < 0x1p250))
static int rp_sure(double R, double C, double v, double a, double j, double t0, double t1)
{
    double S, b, q;
    if (!(t0 >= 0.0 && t1 >= t0 && RP_MILD(R) && RP_MILD(C) && RP_MILD(v) && RP_MILD(a) && RP_MILD(j) && RP_MILD(t0) && RP_MILD(t1))) return 0;
    S = fabs(v) + fabs(a) * t1 + fabs(j) * t1 * t1 * 0.5;
    b = fabs(v + a * t0 + j * t0 * t0 * 0.5);
    q = fabs(v + a * t1 + j * t1 * t1 * 0.5);
    if (q > b) b = q;
    if (j != 0.0) {
        const double ts = -a / j;
        if (ts > t0 && ts < t1) { q = fabs(v + a * ts + j * ts * ts * 0.5); if (q > b) b = q; }
    }
    return R * (b + 0x1p-44 * S) * (1.0 + 0x1p-50) <= C * (1.0 - 0x1p-50);
}
/* an interval whose speed never rises above 0 consumes no command cap (the legacy early return in x4_cap_interval), but a blend chunk bounds the ABSOLUTE speed: R |v(t)| <= C exactly. An interval with a
 * negative speed is therefore judged, BEFORE that return, against every sealed chunk its outward position enclosure [lo, hi] (the enclosure of the single-window path) can touch: each blend chunk takes the exact
 * product over the whole interval (stricter than the part of it inside that chunk, never looser), on the authority the walk would give the window (the bridge's prior scale while the blend phase bb runs). An
 * interval whose enclosure no sealed chunk holds is refused. Returns 0 (admitted, as the legacy return) or CG_X4CAP. */
static uint32_t x4_rp_nonpos(double x, double v, double a, double j, double t0, double end, double s, const chain_t *t, int bb)
{
    const double tt = end - t0, xa = x4_position(x, v, a, j, t0);
    double lo, hi, ex, reach, vb, ab;
    const kchunk_t *k1;
    unsigned n;
    if (!(-x4_vmax(-v, -a, -j, t0, end) < 0.0)) return 0;      /* the speed is 0 throughout: |v| = 0 <= C */
    vb = fabs(v + a * t0 + j * t0 * t0 / 2.0) + 0x1p-46 * (fabs(v) + fabs(a) * t0 + fabs(j) * t0 * t0 / 2.0);
    ab = fabs(a + j * t0) + 0x1p-46 * (fabs(a) + fabs(j) * t0);
    reach = (vb * tt + ab * tt * tt / 2.0 + fabs(j) * tt * tt * tt / 6.0) * (1.0 + 0x1p-40) + DBL_MIN;
    ex = 0x1p-46 * (fabs(x) + fabs(v) * t0 + fabs(a) * t0 * t0 / 2.0 + fabs(j) * t0 * t0 * t0 / 6.0) + DBL_MIN;
    lo = xa - (ex + reach); hi = xa + (ex + reach);
    if (WD(!(isfinite(lo) && isfinite(hi)), lo, hi)) return CG_X4CAP;
    k1 = x4_chunk_at(t->x4q0, lo);
    for (n = 0; n < CHK_X4_PIECE_CHUNKS; n++) {
        const kchunk_t *nx;
        if (WDT(!k1, "!k1: no sealed chunk holds the position enclosure of a part with a negative speed (lo, hi)", lo, hi)) return CG_X4CAP;
        if (k1->kind == TP3_PIECE_BLEND) {
            const double R = k1->Rchk, C = tp3_ovr_mul(k1->feed, bb ? t->bb_scale : s);
            int dec = -1;
            if (isfinite(R) && R >= 1.0 && isfinite(C)) dec = rp_sure(R, C, v, a, j, t0 > 0.0 ? t0 : 0.0, end) ? 1 : tp3_rp_speed_le(R, C, v, a, j, t0 > 0.0 ? t0 : 0.0, end);
            if (dec != 1) {
                n_rp_ref++; if (dec < 0) n_rp_unprov++;
                why_dx(__LINE__, dec < 0 ? "the exact blend feed decision is unprovable on a part with a negative speed (R, C)" : "not (R * |v| <= published feed cap) exactly on a part with a negative speed (R, C)", R, C, k1->seq, UINT64_MAX);
                return CG_X4CAP;
            }
        }
        if (hi < k1->s1) return 0;
        nx = x4_chunk_at(t->x4q0, k1->s1);
        if (!nx || nx == k1) return 0;                          /* the sealed horizon: the speed never rises above 0 here, so the position never exceeds x(t0) <= xa + ex; the slack of hi above the last sealed chunk is no real position, and the chunks below it are judged above */
        k1 = nx;
    }
    why_u(__LINE__, "chunks of the enclosure of a part with a negative speed reached CHK_X4_PIECE_CHUNKS (the bound)", n, CHK_X4_PIECE_CHUNKS);
    return CG_X4CAP;
}
/* Check one monotone part of the cubic. Its closed-interval maximum is at
 * an endpoint. Only an interval with positive speed consumes a command cap. */
static uint32_t x4_cap_interval(double x, double v, double a, double j,
                                double t0, double end, double s, double slider,
                                int route, const chain_t *t, unsigned *visits, int *bridge, int *bb)
{
    double xa = x4_position(x, v, a, j, t0);
    double xmax = x4_position(x, v, a, j, end), xo = x4_pos_err(x, v, a, j, end);   /* xo = the outward error of xmax (0 once the single-window enclosure replaces xmax) */
    if (WD1(!isfinite(xa), xa) || WD1(!isfinite(xmax), xmax)) return CG_X4CAP;
    if (x4_vmax(v, a, j, t0, end) <= 0.0) {
        *bridge = 0;
        return x4_rp_nonpos(x, v, a, j, t0, end, s, t, *bb);   /* the exact |v| product before the legacy nonpositive return */
    }
    if (xmax < xa) {
        /*  (-C3): the computed end lies below the computed start, so this part of the split is not shown to be
         * monotone (the split point is a rounded root: a sliver of the other sign stays on one side of it). It is admitted only as ONE window,
         * when an outward enclosure [lo, hi] of every real position x(t), t in [t0, end], lies inside one sealed chunk and one cell; the walk
         * below then judges the whole interval [t0, end] there with its existing exact checks (the full-interval top speed x4_vmax, interior
         * peak included, against that window's cap or, on the bridge, the prior authority and the shape tests). A range that reaches or
         * crosses a chunk or cell edge keeps the refusal. No tolerance enters a comparison and no part of the interval is skipped.
         * The enclosure, for the exact cubic of the binary64 words x, v, a, j over [t0, end] (t0, end binary64, 0 <= t0 <= end):
         *   |x(t) - x(t0)| <= |v(t0)| T + |a(t0)| T^2 / 2 + |j| T^3 / 6, T = end - t0 (Taylor at t0; it bounds every interior extremum);
         *   |v(t0)| <= |fl(v(t0))| + 2^-46 (|v| + |a| t0 + |j| t0^2 / 2), |a(t0)| <= |fl(a + j t0)| + 2^-46 (|a| + |j| t0): each is at most
         *   5 binary64 roundings of these terms (5 u <= 2^-50 of their sum), so 2^-46 holds a factor 16 to spare;
         *   |xa - x(t0)| <= 2^-46 (|x| + |v| t0 + |a| t0^2 / 2 + |j| t0^3 / 6): x4_position is at most 7 roundings of these terms (7 u < 2^-49);
         *   the rounding of these bounds and of lo, hi themselves (a few u relative, about 2^-51 of |xa|) is covered by the spare factor of
         *   ex, and that of reach by (1 + 2^-40); DBL_MIN covers underflow (at most about 20 roundings of 2^-1075 each). */
        double reach, ex;
        chk_x4_margin(x, v, a, j, t0, end, &reach, &ex);
        double lo = xa - (ex + reach), hi = xa + (ex + reach);
        const kchunk_t *k1 = x4_chunk_at(t->x4q0, lo);          /* the sealed chunk holding lo (s0 <= lo), as the walk below looks it up */
        unsigned c1 = 0, ch = ncell;
        while (c1 < ch) {                                       /* the cell holding lo, as the walk below looks it up */
            unsigned mid = c1 + (ch - c1) / 2u;
            if (cells[mid].s1 <= lo) c1 = mid + 1u;
            else ch = mid;
        }
        if (WD(!(isfinite(lo) && isfinite(hi)), lo, hi) ||
            WDT(!k1, "!k1: no sealed chunk holds the low end of the enclosure (lo, the 1731 xmax)", lo, xmax) ||
            WDX(!(hi < k1->s1), hi, k1->s1, k1->seq, c1) ||
            WDT(c1 == ncell, "no cell above the low end of the enclosure (lo, the 1731 xa)", lo, xa) ||
            WDX(!(cells[c1].s0 <= lo), cells[c1].s0, lo, k1->seq, c1) ||
            WDX(!(hi < cells[c1].s1), hi, cells[c1].s1, k1->seq, c1)) {
            n_x4_win1_ref++;                                    /* text count only */
            return CG_X4CAP;
        }
        xa = lo;                                                /* the walk's window starts in k1 and cell c1 ... */
        xmax = hi; xo = 0.0;                                    /* .. and its edge lies above hi: one window, t1 = end (hi is already outward) */
        n_x4_win1++;                                            /* text count only (admitted; the window's cap and bridge checks below still judge it) */
    }
    while (*visits < CHK_X4_PIECE_CHUNKS) {
        (*visits)++; if (dev_mode) { why_pos = xa; }
        const kchunk_t *kc = x4_chunk_at(t->x4q0, xa);
        double cap, t1;
        const cell_t *cell = NULL, *cellb = NULL;               /* cell = the legacy phase's cell (set only when the legacy prior authority is), cellb = the blend-feed phase's */
        if (t->prior_scale > 0.0 || t->bb_scale > 0.0) {
            unsigned lo = 0, hi = ncell;
            while (lo < hi) {
                unsigned mid = lo + (hi - lo) / 2u;
                if (cells[mid].s1 <= xa) lo = mid + 1u;
                else hi = mid;
            }
            if (WDT(lo == ncell, "no cell above the window start (xa, the last cell's s1)", xa, ncell ? cells[ncell - 1u].s1 : 0.0) || WD(xa < cells[lo].s0, xa, cells[lo].s0)) return CG_X4CAP;
            cellb = &cells[lo]; if (t->prior_scale > 0.0) cell = cellb;
        }
        const uint64_t why_ci = cell ? (uint64_t)(cell - cells) : UINT64_MAX;   /* text only (the window's cell index, -1 none) */
        if (WDT(!kc, "!kc: no sealed chunk holds the window start (xa, chunk horizon)", xa, ck_horizon) || WU(kc->route != route, (int64_t)kc->route, (int64_t)route) ||
            WU(kc->er != t->x4er, kc->er, t->x4er) || !(PD1(isfinite(kc->feed), kc->feed) && PD(kc->feed > 0.0, kc->feed, 0.0))) return CG_X4CAP;
        if (WU(kc->seq < t->x4q0, kc->seq, t->x4q0) || WU(kc->seq > t->x4q1, kc->seq, t->x4q1) || WU(kc->iseq < t->x4i0, kc->iseq, t->x4i0) ||
            WU(kc->iseq > t->x4i1, kc->iseq, t->x4i1) || WU((uint64_t)kc->nmid > t->x4i1 - kc->iseq, (uint64_t)kc->nmid, t->x4i1 - kc->iseq))
            return CG_X4ID;                                     /* a chunk outside the HEAD record's sealed seq / move range: not this publication's */
        const double vl = slider * kc->slide, vl0 = t->prior_vlim * kc->slide;      /* along the way of this piece; 0 = none */
        cap = tp3_ovr_mul(kc->feed, s);
        if (vl > 0.0 && vl < cap) cap = vl;
        if (cell && cell->V < cap) cap = cell->V;
        double edge = cell && cell->s1 < kc->s1 ? cell->s1 : kc->s1; if (!cell && cellb && *bb && cellb->s1 < edge) edge = cellb->s1; const int toend = edge >= xmax && (edge != kc->s1 || edge >= xmax + xo || x4_chunk_at(t->x4q0, edge) == kc);   /* the blend bridge's own windows split at its cell's s1 (cell is NULL when only bb runs); B2: at a CHUNK edge the exact end must lie below the edge by the outward error (or the chunk is the last sealed one); a cell edge keeps the legacy compare */
        t1 = toend ? end : x4_time_at(x, v, a, j, t0, end, edge, 1);   /* the high bracket end (outward, B2): the window never misses the end of the chunk */
        double start_v = v + a * t0 + j * t0 * t0 / 2.0;
        double end_v = v + a * t1 + j * t1 * t1 / 2.0;
        if (!*bridge && start_v == cap && t1 > t0 &&
            (a + j * t0 > 0.0 || (a + j * t0 == 0.0 && j > 0.0)) &&
            why_dx(__LINE__, "start_v == cap and the speed still rises (a + j t0 > 0, or = 0 with j > 0) (start_v, cap)", start_v, cap, kc->seq, why_ci)) return CG_X4CAP;
        if (start_v <= cap && a + j * t0 <= 0.0) *bridge = 0;
        if (*bridge) {
            /* Carry the decreasing phase across equal-target chunks. The
             * prior authority and physical gates apply in every chunk. */
            double prior = tp3_ovr_mul(kc->feed, t->prior_scale);
            double a0 = a + j * t0, a1 = a + j * t1;
            if (vl0 > 0.0 && vl0 < prior) prior = vl0;
            if (vl > 0.0 && vl < prior) prior = vl;
            if (WDT(!cell, "!cell: the bridge has no cell (prior scale not above 0) (prior scale, 0)", t->prior_scale, 0.0)) return CG_X4CAP;
            if (cell->V < prior) prior = cell->V;
            if (WU(kc->seq < t->seam_seq, kc->seq, t->seam_seq) || !PDX(x4_vmax(v, a, j, t0, t1) <= prior, x4_vmax(v, a, j, t0, t1), prior, kc->seq, why_ci))
                return CG_X4CAP;
            if (a0 > 0.0) {
                if (WDX(j != -(cell->J * (1.0 - 1e-7)), j, -(cell->J * (1.0 - 1e-7)), kc->seq, why_ci)) return CG_X4CAP;
            } else if (!PDX(a1 <= 0.0, a1, 0.0, kc->seq, why_ci) ||
                       (a0 == 0.0 && j >= 0.0 && t1 > t0 && why_dx(__LINE__, "a0 == 0.0 && j >= 0.0 && t1 > t0 (the bridge window would turn to rising speed) (j, 0)", j, 0.0, kc->seq, why_ci))) {
                return CG_X4CAP;
            }
            if (end_v <= cap && a1 <= 0.0) *bridge = 0;
        } else if (!PDX(x4_vmax(v, a, j, t0, t1) <= cap, x4_vmax(v, a, j, t0, t1), cap, kc->seq, why_ci)) return CG_X4CAP;
        {   /*  (closes ): the conjunctive blend feed check with its OWN phase *bb and its OWN prior authority (bb_scale, bb_vlim, bb_seam). Every legacy check above is the
             * unchanged Base v6 walk on the unchanged Base v6 target and phase; this block can only add refusals. The phase starts at the HEAD on the exact product R * pk > C_cur, runs on prior authority
             * (exact product against tp3_ovr_mul(feed, prior scale), prior and current vLimit, the cell's V, the braking structure) and ends at the first nonrising contact with the current authority
             * (R v <= C_cur exactly, v within the current vLimit and the cell's V). */
            const double Cc = tp3_ovr_mul(kc->feed, s);
            const double Rk = (kc->kind == TP3_PIECE_BLEND && kc->Rchk >= 1.0) ? kc->Rchk : 1.0;
            const double a0b = a + j * t0, a1b = a + j * t1;
            if (*bb && a0b <= 0.0 && rp_contact(Rk, Cc, vl, cellb, start_v)) *bb = 0;
            if (*bb) {
                double pcap = INFINITY;
                if (WDT(!cellb, "!cell: the blend bridge has no cell (prior scale not above 0) (prior scale, 0)", t->bb_scale, 0.0) ||
                    WU(kc->seq < t->bb_seam, kc->seq, t->bb_seam)) return CG_X4CAP;
                if (t->bb_vlim > 0.0) pcap = t->bb_vlim * kc->slide;
                if (vl > 0.0 && vl < pcap) pcap = vl;
                if (cellb->V < pcap) pcap = cellb->V;
                if (!PDX(x4_vmax(v, a, j, t0, t1) <= pcap, x4_vmax(v, a, j, t0, t1), pcap, kc->seq, why_ci)) return CG_X4CAP;
                if (a0b > 0.0) {
                    if (WDX(j != -(cellb->J * (1.0 - 1e-7)), j, -(cellb->J * (1.0 - 1e-7)), kc->seq, why_ci)) return CG_X4CAP;
                } else if (!PDX(a1b <= 0.0, a1b, 0.0, kc->seq, why_ci) ||
                           (a0b == 0.0 && j >= 0.0 && t1 > t0 && why_dx(__LINE__, "a0 == 0.0 && j >= 0.0 && t1 > t0 (the blend bridge window would turn to rising speed) (j, 0)", j, 0.0, kc->seq, why_ci))) {
                    return CG_X4CAP;
                }
            }
            if (kc->kind == TP3_PIECE_BLEND) {
                const double sa = *bb ? t->bb_scale : s, C = tp3_ovr_mul(kc->feed, sa), R = kc->Rchk;
                int dec = -1;
                n_rp_win++;
                if (isfinite(R) && R >= 1.0 && isfinite(C)) dec = rp_sure(R, C, v, a, j, t0 > 0.0 ? t0 : 0.0, t1) ? 1 : tp3_rp_speed_le(R, C, v, a, j, t0 > 0.0 ? t0 : 0.0, t1);   /* the exact real product R |v(t)| <= C, C / R never rounded */
                if (dec != 1) {
                    double xp = x + (v * t0 + a * t0 * t0 / 2.0 + j * t0 * t0 * t0 / 6.0);
                    int rg = 0, q;
                    for (q = 0; q < kc->nrg; q++) if (kc->rgs0[q] <= xp) rg = q;
                    rp_diag.set = 1; rp_diag.unprov = dec < 0; rp_diag.seq = kc->seq; rp_diag.region = rg;
                    rp_diag.rs0 = kc->nrg > 0 ? kc->rgs0[rg] : kc->s0; rp_diag.rs1 = rg + 1 < kc->nrg ? kc->rgs0[rg + 1] : kc->s1;
                    rp_diag.grp = kc->rgrp; rp_diag.R = R; rp_diag.v = x4_vmax(v, a, j, t0, t1); rp_diag.C = C; rp_diag.prior = *bb;
                    rp_diag.stop = (why_pc & 0x20000) != 0; rp_diag.piece = why_pc & 0xffff;
                    n_rp_ref++; if (dec < 0) n_rp_unprov++;
                    why_dx(__LINE__, dec < 0 ? "the exact blend feed decision is unprovable (R, C)" : "not (R * v_stream <= published feed cap) exactly on the blend window (R, C)", R, C, kc->seq, why_ci);
                    return CG_X4CAP;
                }
            }
            if (*bb && a1b <= 0.0 && rp_contact(Rk, Cc, vl, cellb, end_v)) *bb = 0;
        }
        if (toend) return 0;
        if (WDX(edge <= xa, edge, xa, kc->seq, why_ci)) return CG_X4CAP;
        xa = edge;
        t0 = x4_time_at(x, v, a, j, t0, end, edge, 0);          /* the next chunk's window starts at the low bracket end (overlap, never a gap) */
    }
    why_u(__LINE__, "visits reached CHK_X4_PIECE_CHUNKS (windows of this piece, the bound)", *visits, CHK_X4_PIECE_CHUNKS);
    return CG_X4CAP;
}

/* The stationary points solve v + a*t + j*t*t/2 = 0. Split at both
 * interior roots before bracketing any chunk edge. An excursion across an
 * edge and back is still checked in that chunk. Use the conjugate root to
 * avoid cancellation when the two terms in the numerator nearly agree. */
static uint32_t x4_cap_piece(double x, double v, double a, double j, double h,
                             double s, double vl, int route, const chain_t *t, int *bridge, int *bb)
{
    double roots[2], from = 0.0;
    unsigned nr = 0, visits = 0;
    if (!(PD1(isfinite(x), x) && PD1(isfinite(v), v) && PD1(isfinite(a), a) && PD1(isfinite(j), j) &&
          PD1(isfinite(h), h) && PD(h >= 0.0, h, 0.0))) return CG_X4CAP;
    const int rn = chk_x4_roots(v, a, j, roots);                /* -1: the discriminant is not finite */
    if (rn < 0) return CG_X4CAP;
    nr = (unsigned)rn;
    for (unsigned i = 0; i < nr; i++) {
        if (roots[i] > from && roots[i] < h) {
            uint32_t cg = x4_cap_interval(x, v, a, j, from, roots[i], s, vl, route, t, &visits, bridge, bb);
            if (cg) return cg;
            from = roots[i];
        }
    }
    return x4_cap_interval(x, v, a, j, from, h, s, vl, route, t, &visits, bridge, bb);
}

/*  ( 1): --dev only. A report ends the command-cap walk of a piece early, so the chunks behind it were not identified; and that walk does not identify
 * the chunks of a part without positive speed (x4_rp_nonpos). This walk takes the same piece from the same anchor over the same parts and chunks as x4_cap_interval and judges the identity words
 * only: coverage, seq and move range, route, enable word, feed. A span that cannot be shown is this publication's is CG_X4ID. */
static uint32_t x4_id_chunk(const kchunk_t *kc, double xa, int route, const chain_t *t)
{
    if (WDT(!kc, "--dev identity walk: no sealed chunk holds the position (xa, chunk horizon)", xa, ck_horizon) || WU(kc->route != route, (int64_t)kc->route, (int64_t)route) ||
        WU(kc->er != t->x4er, kc->er, t->x4er) || !(PD1(isfinite(kc->feed), kc->feed) && PD(kc->feed > 0.0, kc->feed, 0.0)) ||
        WU(kc->seq < t->x4q0, kc->seq, t->x4q0) || WU(kc->seq > t->x4q1, kc->seq, t->x4q1) || WU(kc->iseq < t->x4i0, kc->iseq, t->x4i0) ||
        WU(kc->iseq > t->x4i1, kc->iseq, t->x4i1) || WU((uint64_t)kc->nmid > t->x4i1 - kc->iseq, (uint64_t)kc->nmid, t->x4i1 - kc->iseq)) return CG_X4ID;
    return 0;
}

static uint32_t x4_id_part(double x, double v, double a, double j, double t0, double end, int route, const chain_t *t, unsigned *visits)
{
    double xa = x4_position(x, v, a, j, t0), xmax = x4_position(x, v, a, j, end), xo = x4_pos_err(x, v, a, j, end);
    double reach, ex;
    if (WD(!(isfinite(xa) && isfinite(xmax)), xa, xmax)) return CG_X4ID;
    chk_x4_margin(x, v, a, j, t0, end, &reach, &ex);
    if (x4_vmax(v, a, j, t0, end) <= 0.0) {                     /* the speed never rises above 0: from the chunk the part starts in down to the lowest place it can reach (standing: where it stands) */
        const double lo = -x4_vmax(-v, -a, -j, t0, end) < 0.0 ? xa - (ex + reach) : xa;
        if (WD1(!isfinite(lo), lo)) return CG_X4ID;
        while (*visits < CHK_X4_PIECE_CHUNKS) {
            (*visits)++;
            const kchunk_t *kc = x4_chunk_at(t->x4q0, xa);
            if (x4_id_chunk(kc, xa, route, t)) return CG_X4ID;
            if (kc->s0 <= lo || kc->seq == t->x4q0) return 0;   /* x4q0: the section's first chunk, nothing is published below it */
            xa = nextafter(kc->s0, -INFINITY);
        }
        why_u(__LINE__, "--dev identity walk: visits reached CHK_X4_PIECE_CHUNKS", *visits, CHK_X4_PIECE_CHUNKS);
        return CG_X4ID;
    }
    if (xmax < xa) {                                            /* the rounded-root sliver: the outward enclosure, as x4_cap_interval */
        const double lo = xa - (ex + reach), hi = xa + (ex + reach);
        if (WD(!(isfinite(lo) && isfinite(hi)), lo, hi)) return CG_X4ID;
        xa = lo; xmax = hi; xo = 0.0;
    }
    while (*visits < CHK_X4_PIECE_CHUNKS) {
        (*visits)++;
        const kchunk_t *kc = x4_chunk_at(t->x4q0, xa);
        if (x4_id_chunk(kc, xa, route, t)) return CG_X4ID;
        if (kc->s1 >= xmax && (kc->s1 >= xmax + xo || x4_chunk_at(t->x4q0, kc->s1) == kc)) return 0;
        if (WD(kc->s1 <= xa, kc->s1, xa)) return CG_X4ID;
        xa = kc->s1;
    }
    why_u(__LINE__, "--dev identity walk: visits reached CHK_X4_PIECE_CHUNKS", *visits, CHK_X4_PIECE_CHUNKS);
    return CG_X4ID;
}

static uint32_t x4_id_piece(double x, double v, double a, double j, double h, int route, const chain_t *t)
{
    double roots[2], from = 0.0;
    unsigned visits = 0;
    if (WU1(!(isfinite(x) && isfinite(v) && isfinite(a) && isfinite(j) && isfinite(h) && h >= 0.0), 0u)) return CG_X4ID;
    const int rn = chk_x4_roots(v, a, j, roots);
    if (WU1(rn < 0, rn)) return CG_X4ID;
    for (int i = 0; i < rn; i++) {
        if (roots[i] > from && roots[i] < h) {
            const uint32_t cg = x4_id_part(x, v, a, j, from, roots[i], route, t, &visits);
            if (cg) return cg;
            from = roots[i];
        }
    }
    return x4_id_part(x, v, a, j, from, h, route, t, &visits);
}

/* every step and stop piece of an entry whose chain carries a verified record, from the walks' own start states: (x0, v0, a0) the anchor, the stop from the step end */
static uint32_t x4_cap_bits(const uint64_t *W, chain_t *t, uint32_t n1, uint32_t n2, int head, double x0, double v0, double a0)
{
    double x = x0, v = v0, a = a0;
    uint32_t k, cg = 0;
    int route;
    if (!online || !t->x4) return 0;
    route = t->x4 - 1; chain_t dv; const chain_t *tc = t; double cs = t->x4s, cvl = t->x4vlim; if (dev_mode) tc = dev_cap(t, &dv, &cs, &cvl);
    int phase = dev_mode ? 0 : t->bridge, bbp = dev_mode ? 0 : t->bb;
    if (!head) {
        for (k = 0; k < n1; k++) {
            double j = chk_bitsd(W[TP3_X1_STEPW + 2u * k]), hh = chk_bitsd(W[TP3_X1_STEPW + 2u * k + 1u]), x2, v2, a2;
            why_pc = 0x10000 | (int)k;                          /* text only */
            const uint32_t pc = x4_cap_piece(x, v, a, j, hh, cs, cvl, route, tc, &phase, &bbp);
            cg |= pc; if (dev_mode && !(pc & CG_X4ID) && (pc || !(-x4_vmax(-v, -a, -j, 0.0, hh) > 0.0))) cg |= x4_id_piece(x, v, a, j, hh, route, tc);   /* no report and forward throughout: the cap walk has identified every chunk */
            x2 = x + (v * hh + a * hh * hh / 2.0 + j * hh * hh * hh / 6.0); v2 = v + a * hh + j * hh * hh / 2.0; a2 = a + j * hh;
            x = x2; v = v2; a = a2;
        }
    }
    t->bridge = phase; t->bb = bbp; /* a stored stop forks at this endpoint */
    for (k = 0; k < n2; k++) {                                  /* the stored stop starts from the step end (a copy), as the stop walk */
        double j = chk_bitsd(W[TP3_X1_STOPW + 2u * k]), hh = chk_bitsd(W[TP3_X1_STOPW + 2u * k + 1u]), x2, v2, a2;
        why_pc = 0x20000 | (int)k;                              /* text only */
        const uint32_t pc = x4_cap_piece(x, v, a, j, hh, cs, cvl, route, tc, &phase, &bbp);
        cg |= pc; if (dev_mode && !(pc & CG_X4ID) && (pc || !(-x4_vmax(-v, -a, -j, 0.0, hh) > 0.0))) cg |= x4_id_piece(x, v, a, j, hh, route, tc);
        x2 = x + (v * hh + a * hh * hh / 2.0 + j * hh * hh * hh / 6.0); v2 = v + a * hh + j * hh * hh / 2.0; a2 = a + j * hh;
        x = x2; v = v2; a = a2;
    }
    why_pc = -1;
    return dev_mode && dev_hi.lost ? cg & ~(uint32_t)CG_X4CAP : cg;
}

static int internal_stop_known(uint64_t sec, double s)
{
    uint64_t lo, hi, end;
    sec_range(sec, &lo, &hi);
    end = hi;
    while (lo < hi) {
        uint64_t mid = lo + (hi - lo) / 2u;
        if (ktab[mid % CHK_NCHUNK].s1 < s) lo = mid + 1u;
        else hi = mid;
    }
    if (lo == end) return 0;
    const kchunk_t *k = &ktab[lo % CHK_NCHUNK];
    return k->s1 == s && k->stop_end == 1 && k->seg_end && k->cfg == lim_cfg;
}

/* an entry whose raw epoch word looks OLD (W[1] below the stream snapshot, or its executor epoch below this RT epoch) is retired silently only when its OWN identity corroborates it: the entry hash over the words
 * the producer wrote (header incl. W[1], body, identity words), both serial words and, for a HEAD, its publication record (digest, job epoch = W[1]'s epoch, publication sid). 0 = corroborated, else the bits that
 * failed: the entry is then judged on, with CG_EPOCH in its refusal, like any record that cannot be retired (never a silent loss of a live-generation integrity refusal) */
static uint32_t old_entry_bad(const uint64_t *W, uint64_t idx, int bodyok)
{
    uint32_t b = 0u;
    if (!bodyok) return CG_FMT;                                 /* the body words were not copied (counts beyond the caps): nothing to corroborate */
    if (chk_ent_hash(W, W[0]) != W[11]) b |= CG_HASH;
    if (W[0] != W[12] || W[0] != idx + 1u) b |= CG_SERIAL;
    if (W[5] & TP3_X1_F_HEAD) {
        const uint64_t *P = &W[TP3_X1_STEPW];
        uint64_t dig = CHK_FNV0;
        uint32_t je = 0u, jk = 0u;
        unsigned i;
        for (i = 0; i < TP3_X1_PRECW; i++) dig = chk_hw(dig, P[i]);
        if (dig != W[TP3_X1_W_PUB] || !tp3_job_decode(P[TP3_X1_PR_JOB], &je, &jk) || (uint64_t)je != (W[1] >> 32) ||
            W[2] != tp3_x4_publication_sid((uint64_t)je, P[TP3_X1_PR_PSER] & ~TP3_X1_AXES)) b |= CG_X4ID;
        /* every immutable HEAD identity copy must agree before a silent retirement: the same two duplicate-word equalities as the live gate (x4_entry_gates: P[PR_JOB] vs W[W_JOB], P[PR_CFG] vs W[W_CFG]); a mismatch is refused (bits in the
         * judgment below, the failed part and both words in the why record), never discarded. W[W_CFG] vs lim_cfg is a live-configuration test, not a copy agreement: an old generation may carry an older configuration epoch, so it is not used here */
        if (WU(P[TP3_X1_PR_JOB] != W[TP3_X1_W_JOB], P[TP3_X1_PR_JOB], W[TP3_X1_W_JOB]) | WU(P[TP3_X1_PR_CFG] != W[TP3_X1_W_CFG], P[TP3_X1_PR_CFG], W[TP3_X1_W_CFG])) b |= CG_X4ID;   /* '|': both parts are evaluated, so both are named when both differ */
    }
    return b;
}

static int do_entry(const uint64_t *W, uint64_t idx, double horizon, int bodyok)
{
    uint64_t sid = W[2], gidx = W[3], h = CHK_FNV0;
    const uint32_t fop = online ? (uint32_t)W[5] & TP3_X1_F_OPEN : 0u; uint32_t flags = online ? tp3_x1_flags(W[5]) & ~TP3_X1_F_OPEN : (uint32_t)W[5] /* offline .x1c has no open authority: the OPEN bit is an unknown flag there */, n1 = (uint32_t)(W[5] >> 32), n2 = (uint32_t)(W[6] & 0xFFFFFFFFull), rsv = (fop && !(W[5] & TP3_X1_F_HEAD)) ? 0u : (uint32_t)(W[6] >> 32);
    uint32_t cg = 0, sm = 0, pm = 0, k;
    int internal_stop = (flags & TP3_X1_F_INTERNAL_STOP) != 0;
    int head = (flags & TP3_X1_F_HEAD) != 0, land = (flags & TP3_X1_F_LAND) != 0, first = (flags & TP3_X1_F_FIRST) != 0, verdict, orphan = 0, covj = 0, stopwalked = 0, bnd = 0;   /* bnd: the boundary wait; stopwalked: the stop walk ran, tmp is the stop's start state (C3: P2 judges only the pass that seals or refuses) */
    double dx = 0.0, dv = 0.0, da = 0.0, sumh = 0.0, sx = chk_bitsd(W[10]), xb = -CHK_BIG, tvb = 0.0, tab = 0.0;   /* xb: the highest position any state of the entry's walks reached; tvb / tab: the largest |v| and |a| (the P2 lookahead of a tick) */
    const double hx0 = chk_bitsd(W[7]);                          /* the anchor of the entry (the HEAD's declared x) */
    chain_t *c = chain_of(sid), tmp;
    walk_t w;
    why_reset();                                                /* text only */
    if (!(PU(n1 <= TP3_X1_CAP1, n1, TP3_X1_CAP1) && PU(n2 <= TP3_X1_CAP2, n2, TP3_X1_CAP2))) { cg |= CG_CAP; bodyok = 0; }
    if (WU((flags & ~(TP3_X1_F_HEAD | TP3_X1_F_FIRST | TP3_X1_F_LAND | TP3_X1_F_ZERO_END | TP3_X1_F_INTERNAL_STOP)) != 0u, flags,
           TP3_X1_F_HEAD | TP3_X1_F_FIRST | TP3_X1_F_LAND | TP3_X1_F_ZERO_END | TP3_X1_F_INTERNAL_STOP) ||
        ((flags & TP3_X1_F_ZERO_END) && (WU1(!online, online) || WU1(head, flags) || WU1(land, flags) || WU1(internal_stop, flags) || WU1(!n1, n1) || WU1(n2, n2))) ||
        WU(rsv != 0u, rsv, 0u) || WU(head && n1 != 0u, n1, 0u) || WU(head && first, flags, TP3_X1_F_HEAD | TP3_X1_F_FIRST) ||
        (internal_stop && (WU1(head, flags) || WU1(land, flags) || WU(n1 == 0u, n1, 0u) || WU(n2 != 0u, n2, 0u) || WU(decl_p_ns != 1000000u, decl_p_ns, 1000000u))) ||
        ((land || internal_stop || (fop && !head)) ? WD1(!isfinite(sx), sx) : WU(W[10] != 0u, W[10], 0u)) || (fop && WUT(((TP3_X1_FRAME(W[5]) - fr_n) & 63u) > 1u, "open record: its frame is neither that of the last step nor the next one (W5, frame of the last step)", W[5], fr_n))) cg |= CG_FMT;
    if (WU(W[0] != W[12], W[0], W[12]) || WU(W[0] != idx + 1u, W[0], idx + 1u)) cg |= CG_SERIAL;
    if (WU(W[1] != xe_cur, W[1], xe_cur)) cg |= CG_EPOCH;
    if (online && (W[5] & TP3_X1_F_OPEN) && W[1] == xe_cur) open_seen = 1;   /* before this entry's own wait decision */
    if (online && xe_valid && (W[1] < xe_cur || (W[1] >> 32) < (ck_epoch & 0xFFFFFFFFull))) {   /* an older stream epoch (the bit stays in the record), or a record whose own executor epoch E is older than this RT epoch: an old-generation record */
        const uint32_t ob = old_entry_bad(W, idx, bodyok);       /* retired by its OWN corroborated identity only; a damaged or contradictory record is judged on (and refused), never discarded silently on its raw epoch word */
        if (ob == 0u) {
            vlog(RK_STEP, RV_DISCARD, W[1], sid, gidx, 0, 0, cg_keep(cg | CG_EPOCH), 0, idx, 0, 0, 0, W[11], flags | ((uint64_t)n1 << 16) | ((uint64_t)n2 << 32));
            n_st_disc++;
            return RV_DISCARD;
        }
        cg |= CG_EPOCH | ob;
    }
    if (online && W[1] > xe_cur) return RV_WAIT;                /* RT's snapshot has not shown that epoch yet */
    if (fop && bodyok && TP3_X1_FRAME(W[5]) == ((fr_n + 1u) & 63u) && W[1] == xe_cur && !(cg & (CG_CAP | CG_SERIAL)) && chk_ent_hash(W, W[0]) == W[11]) {      /* the first step of the next frame, whole: what is kept goes there */
        frame_next();
        horizon = cur_horizon();
    }
    if (online && disposition[A_XE] == xe_cur && cut_ordinal(idx) < 4 &&
        WUT(issued_ordinal(idx, W) >= 4, "cut_ordinal(idx) < 4 && issued_ordinal(idx, W) >= 4 (issued ordinal, cut ordinal)", issued_ordinal(idx, W), cut_ordinal(idx))) cg |= CG_X4ID;
    if (online && first && c && c->keyed_fifo && WU(issued_ordinal(idx, W) != 1, issued_ordinal(idx, W), 1u))
        cg |= CG_X4ID;
    if (ncell > 0u && WU(cells_cfg != lim_cfg, cells_cfg, lim_cfg)) cg |= CG_CFG;      /* r2: the step is judged under the configuration epoch of its cells, or refused */
    if (TP3CHK_MUT != 92 && ((online && TP3CHK_MUT != 132) ? !(PU1(ck_base_set, ck_base_set) && PD(hx0 >= ck_base - CHK_EPS, hx0, ck_base - CHK_EPS)) : (ck_base_set && WD(hx0 < ck_base - CHK_EPS, hx0, ck_base - CHK_EPS)))) cg |= CG_NOTABLE;   /* / (a): an entry anchored below the sealed-chunk chain has no geometry: refused (not a WAIT: it never becomes covered) */
    if (bodyok) {
        h = chk_ent_hash(W, W[0]);                              /* v15: header, a HEAD's record, the pieces, the identity words */
        if (WU(h != W[11], h, W[11])) cg |= CG_HASH;
    }
    /* The coverage-waiting entry of this abandoned prefix received a
     * final DISCARD. Its following STEPs cannot continue a sealed chain.
     * Check the immutable envelope and consecutive grid before disposal. */
    if (online && !cg && bodyok && !head && abandoned_entry(W, idx) &&
        sid == cancelled.sid && W[1] == cancelled.xe &&
        W[TP3_X1_W_CFG] == cancelled.cfg && W[TP3_X1_W_JOB] == cancelled.job &&
        W[TP3_X1_W_PUB] == cancelled.pub && W[4] == cancelled.w4 &&
        idx == cancelled.next_idx && gidx == cancelled.next_g) {
        ++cancelled.next_idx;
        ++cancelled.next_g;
        vlog(RK_STEP, RV_DISCARD, W[1], sid, gidx, 0, 0, 0, 0, idx, 0, 0, 0, W[11], flags | ((uint64_t)n1 << 16) | ((uint64_t)n2 << 32));
        n_st_disc++;
        return RV_DISCARD;
    }
    /* the chain (g2): the HEAD opens it at its declared state; a step continues it, joined within the s.5 tolerance */
    memset(&tmp, 0, sizeof tmp);
    if (head) {
        double x0 = chk_bitsd(W[7]), v0 = chk_bitsd(W[8]), a0 = chk_bitsd(W[9]);
        if (!PU(sid > last_sid, sid, last_sid)) cg |= CG_SERIAL;
        if (!(PD1(isfinite(x0), x0) && PD1(isfinite(v0), v0) && PD1(isfinite(a0), a0))) cg |= CG_STATE;
        tmp.valid = 1; tmp.sid = sid; tmp.last_gidx = gidx; tmp.x = x0; tmp.v = v0; tmp.a = a0; tmp.open = fop != 0u; tmp.ov = v0; tmp.oa = a0; tmp.ox = x0;
        if (online && bodyok && (W[TP3_X1_STEPW + TP3_X1_PR_PSER] & TP3_X1_AXES)) {
            const int joints = ax_joints();
            tmp.axes = 1;
            if (WUT(joints != 0, "limits axis by axis on a machine whose joints have to be asked (joints, 0)", (int64_t)joints, 0)) cg |= CG_AXIS;
        }
        tmp.Tx = fabs(x0); tmp.Tv = fabs(v0); tmp.Ta = fabs(a0);
        if (WU1(ncell == 0u, ncell)) cg |= CG_NOTABLE;
        else {
            tmp.k = locate(x0);
            /* a head at rest on a planned stop goes on in the row behind it (locate takes a tie to the row in front; only a step that ARRIVES moves the cursor on) */
            if (v0 == 0.0 && a0 == 0.0 && (uint32_t)tmp.k + 1u < ncell && x0 >= cells[tmp.k].s1 - CHK_EPS) tmp.k++;
        }
    } else {
        if (!c || c->broken) {                                  /* r2: an orphan is refused, but its walks still run (from its declared anchor) and log the full masks */
            double x0 = chk_bitsd(W[7]), v0 = chk_bitsd(W[8]), a0 = chk_bitsd(W[9]);
            cg |= CG_ORPHAN;
            if (!c) why_u1(__LINE__, "!c: no chain holds the entry's sid (sid)", sid);   /* a broken chain only carries the refusal that broke it */
            else why_prop |= CG_ORPHAN;
            if (!(PD1(isfinite(x0), x0) && PD1(isfinite(v0), v0) && PD1(isfinite(a0), a0))) cg |= CG_STATE;
            tmp.x = x0; tmp.v = v0; tmp.a = a0;
            tmp.Tx = fabs(x0); tmp.Tv = fabs(v0); tmp.Ta = fabs(a0);
            if (ncell > 0u) tmp.k = locate(x0);
            orphan = 1;
        } else {
            double ax = chk_bitsd(W[7]), av = chk_bitsd(W[8]), aa = chk_bitsd(W[9]);
            tmp = *c;
            if (WU(gidx != c->last_gidx + 1u, gidx, c->last_gidx + 1u)) cg |= CG_SERIAL;
            dx = fabs(ax - c->x); dv = fabs(av - c->v); da = fabs(aa - c->a);
            if (!PD(dx <= CHK_JTOL * (c->Tx > 1.0 ? c->Tx : 1.0), dx, CHK_JTOL * (c->Tx > 1.0 ? c->Tx : 1.0)) ||
                !PD(dv <= CHK_JTOL * (c->Tv > 1.0 ? c->Tv : 1.0), dv, CHK_JTOL * (c->Tv > 1.0 ? c->Tv : 1.0)) ||
                !PD(da <= CHK_JTOL * (c->Ta > 1.0 ? c->Ta : 1.0), da, CHK_JTOL * (c->Ta > 1.0 ? c->Ta : 1.0))) cg |= CG_JOIN;
            if (c->internal_stop && (WU(W[7] != chk_dbits(c->x), W[7], chk_dbits(c->x)) || WU(W[8] != 0u, W[8], 0u) || WU(W[9] != 0u, W[9], 0u))) cg |= CG_JOIN;
            tmp.last_gidx = gidx; if (c->open) cg |= x4_open_join(W, c); else if (WUT(fop != 0u, "legacy chain: a step with the OPEN flag", W[5], 0u)) cg |= CG_FMT;
        }
        if (WU1(ncell == 0u, ncell)) cg |= CG_NOTABLE;
    }
    int origin_wait = 0; uint32_t rep_cg = 0u, rep_sm = 0u, rep_pm = 0u; if (dev_mode) { why_cls = DEV_NONE; }
    if (bodyok) cg |= x4_entry_gates(W, head, sid, &tmp, &origin_wait); /* A HEAD that passes carries the checked identity into its chain. */
    const double x4a0 = tmp.x, x4v0 = tmp.v, x4aa0 = tmp.a;    dev_cur_s = tmp.x4 ? tmp.x4s : -1.0;   /* v15: the walks' start state, for the command cap below */
    if (bodyok && ncell > 0u && (head || orphan || (c && !c->broken))) {   /* the walks: every gate, every piece */
        walk_start(&w, tmp.x, tmp.v, tmp.a, tmp.k, 1, tmp.axes);
        if (!head) {
            if (first) walk_gates(&w);
            for (k = 0; k < n1; k++) {
                double j = chk_bitsd(W[TP3_X1_STEPW + 2u * k]), hh = chk_bitsd(W[TP3_X1_STEPW + 2u * k + 1u]);
                sumh = sumh + hh;
                why_pc = 0x10000 | (int)k;                      /* text only */
                walk_piece(&w, j, hh);
            }
            why_pc = -1;
            if (!PD(fabs(sumh - 1e-3) <= 1e-12, fabs(sumh - 1e-3), 1e-12)) cg |= CG_STEPLEN;
            if (tmp.open) x4_open_decl(W, &tmp, n1);
        }
        if (w.win && !dev_mode) cg |= CG_WIN;                                /* a state in a cell-edge window beyond the stricter cell */
        sm = w.mask;
        tmp.x = w.x; tmp.v = w.v; tmp.a = w.a; tmp.k = w.k;
        if (flags & TP3_X1_F_ZERO_END) {
            if (!(PD(tmp.x > tmp.moving_x, tmp.x, tmp.moving_x) && PD(tmp.x < chk_bitsd(tmp.x4send), tmp.x, chk_bitsd(tmp.x4send))) ||
                WU(chk_dbits(tmp.v), chk_dbits(tmp.v), 0u) || WU(chk_dbits(tmp.a), chk_dbits(tmp.a), 0u)) cg |= dev_mode ? CG_STATE : CG_X4CAP;
            tmp.zero_end = 1;
        }
        if (!head) { tmp.Tx = w.Tx; tmp.Tv = w.Tv; tmp.Ta = w.Ta; }
        xb = w.xhi; tvb = w.Tv; tab = w.Ta;
        walk_start(&w, tmp.x, tmp.v, tmp.a, tmp.k, 0, tmp.axes);          /* the stop starts from a copy of the step end */
        walk_gates(&w);
        for (k = 0; k < n2; k++) {
            double j = chk_bitsd(W[TP3_X1_STOPW + 2u * k]), hh = chk_bitsd(W[TP3_X1_STOPW + 2u * k + 1u]);
            why_pc = 0x20000 | (int)k;                          /* text only */
            if (WDT(chk_dust_piece(n2, k, hh), "chk_dust_piece(n2, k, hh): a non-final stop piece with !tp3_h_valid(h) (h, TP3_H_FLOOR)", hh, TP3_H_FLOOR)) cg |= CG_DUST;          /* DUST_PIECE@k, a non-final h not finite or below 2^-200 s (the final piece only needs h > 0); accepted pieces under 1 ns are counted in p2_bits */
            walk_piece(&w, j, hh);
        }
        why_pc = -1;
        stopwalked = 1;
        if (w.xhi > xb) xb = w.xhi;
        if (w.Tv > tvb) tvb = w.Tv;
        if (w.Ta > tab) tab = w.Ta;
        if (tmp.open && tmp.x4) { x4_open_refresh(&tmp); if (!orphan) cg |= x4_open_cover(W, &tmp, hx0, xb, tvb, tab, land || st_closed(), &origin_wait); }   /* after the walks' extents are known */
        /* THE BOUNDARY WAIT. The table is no longer frozen at the first entry: a cell may come later. An entry whose walk reaches the table end H of the DELIVERED cells (within the edge window plus the P2 lookahead of one tick: v T + a T^2 / 2 + J T^3 / 6) cannot be judged yet: it WAITS until a further cell arrives or the stream epoch is closed; a LAND entry (the stream end) never waits. Mutant 152 drops this wait. */
        if (TP3CHK_MUT != 152 && !st_closed() && !land && ncell > 0u) {
            const double hh = cells[ncell - 1u].s1, lk = tvb * CHK_P2_T + tab * CHK_P2_T * CHK_P2_T * 0.5 + cells[ncell - 1u].J * CHK_P2_T * CHK_P2_T * CHK_P2_T / 6.0;
            if (xb + win_w(hh) + lk >= hh) bnd = 1;
        }
        {
            if (dev_mode) { why_cls = DEV_NONE; } walk_end(&w, land || internal_stop, sx);
            { int exm = head && tmp.v == 0.0 && tmp.a == 0.0 && (TP3CHK_MUT == 119 || n2 == 0u) && (TP3CHK_MUT == 79 || w.x <= hx0 + CHK_EPS); if (!exm && !PD(w.x <= horizon + CHK_EPS, w.x, horizon + CHK_EPS)) cg |= CG_COVER; if (!exm) covj = 1; }   /* 4: covj = this entry went through the cover test, not the at-rest HEAD exemption */   /* G-COVER; r2: the HEAD is exempt only at rest AND only while its stop walk stays at the anchor (a stop that moves beyond the horizon is CG_COVER) */
            if (dev_mode) { why_cls = DEV_LIMIT; } if (TP3CHK_MUT != 128 && ncell > 0u && w.x >= cells[ncell - 1u].s1 - win_w(cells[ncell - 1u].s1) && !end_cert()) cg |= CG_CERT;   /* R-1: a stop that ends in the last cell's table-end window (no candidate cell waits) needs the window cover at that cell's own limits; mutant 106: the present behaviour */
        }
        if (w.win && !dev_mode) cg |= CG_WIN;
        pm = w.mask;
    }
    cg = cg_keep(cg); DEV_STRIP();
    int coverage_only = (!cg || cg == CG_COVER) && !sm && !pm;
    if ((online || wait_force) && !(cg & CG_X4ID) &&
        ((bnd && (!head || coverage_only)) ||
         (coverage_only && (origin_wait || cg == CG_COVER)))) { /* N1: actual sealed identity mismatch is a refusal, not coverage wait. */
        if (online && abandoned_entry(W, idx) &&
            coverage_only && tmp.x4 && bodyok && !orphan) {
            cancelled.sid = sid;
            cancelled.xe = W[1];
            cancelled.cfg = W[TP3_X1_W_CFG];
            cancelled.job = W[TP3_X1_W_JOB];
            cancelled.pub = W[TP3_X1_W_PUB];
            cancelled.w4 = W[4];
            cancelled.next_idx = idx + 1u;
            cancelled.next_g = gidx + 1u;
            vlog(RK_STEP, RV_DISCARD, W[1], sid, gidx, sm, pm, cg, 0, idx,
                 dx, dv, da, W[11], flags | ((uint64_t)n1 << 16) | ((uint64_t)n2 << 32));
            n_st_disc++;
            wait_idx = ~0ull;
            return RV_DISCARD;
        }
        if (wait_idx != idx) {
            wait_idx = idx;
            wait_g = gidx;
            n_cover_wait++;
            if (bnd) n_bnd_wait++;
            vlog(RK_STEP, RV_WAIT, W[1], sid, gidx, sm, pm, cg, 0, idx, dx, dv, da, W[11], flags | ((uint64_t)n1 << 16) | ((uint64_t)n2 << 32));
        }
        n_st_wait++;
        return RV_WAIT;
    }
    /* C3: P2''g and the bound judge an entry ONLY on the pass that seals or refuses it: a pass that ends in RV_WAIT above wrote no P2 bit, no count, no dense maximum (this is r8's form of the old stop_known = !edge; it also ends the per-cycle P2 re-run while an entry waits for COVER). Mutant 146 restores the old placement (before the wait decision) */
    if (dev_mode) { why_cls = DEV_STOPQ; why_pos = tmp.x; } cg |= p2_bits(W, n2, bodyok, stopwalked, &tmp, gidx);
    if (dev_mode) { why_cls = DEV_NONE; } if (stopwalked && !orphan && (planned_stop_broken(x4a0, x4v0, x4aa0, tmp.x) || planned_stop_broken(tmp.x, tmp.v, tmp.a, w.x))) cg |= CG_STATE;
    if (dev_mode) { why_cls = DEV_SLIDER; } if (stopwalked && !orphan) cg |= x4_cap_bits(W, &tmp, n1, n2, head, x4a0, x4v0, x4aa0);   /* v15: the command cap, judged only on the pass that seals or refuses (as P2: never on a RV_WAIT pass) */
    if (dev_mode) { why_cls = DEV_NONE; }
    if (tmp.axes && !orphan) cg |= stopwalked ? ax_gate(W, n1, n2, x4a0, x4v0, x4aa0, xb) : (uint32_t)CG_AXIS;   /* sealed only when it was judged */
    if (internal_stop && !(PU1(stopwalked, stopwalked) && PD(fabs(tmp.v) <= TP3_X1_INTERNAL_REST, fabs(tmp.v), TP3_X1_INTERNAL_REST) &&
                           PD(fabs(tmp.a) <= TP3_X1_INTERNAL_REST, fabs(tmp.a), TP3_X1_INTERNAL_REST) &&
                           PD1(cell_sec_set && internal_stop_known(cell_sec, sx), sx) && PU(tmp.k > 0, (int64_t)tmp.k, 0u) && PU((unsigned)tmp.k < ncell, (unsigned)tmp.k, ncell) &&
                           PD(cells[tmp.k].s0 == sx, cells[tmp.k].s0, sx))) cg |= CG_STATE;
    cg = cg_keep(cg); DEV_STRIP();                                           /* the mutants that remove a P2 bit act on the bits just added */
    if (online && head && tmp.x4) {
        unsigned i;
        for (i = 0; i < CHK_X4_SPANS && ch[i].valid; i++) { }
        if (WUT(i == CHK_X4_SPANS, "i == CHK_X4_SPANS: every chain span is live or pending (spans in use, CHK_X4_SPANS)", i, CHK_X4_SPANS)) cg |= CG_X4ID; /* no eviction of a live/pending chain */
    }
    if (online && !seal_room) { why_room(W); cg |= CG_X4ID; }
    verdict = (cg || sm || pm) ? RV_REFUSE : RV_SEAL; cg |= rep_cg; sm |= rep_sm; pm |= rep_pm;
    ent_stg.valid = 0;
    if (online && !gen_still(1)) {                              /* the judged tuple (RT epoch, stream xe, flux) must still stand BEFORE the chain, the freeze, a seal record or an RT refusal signal is written: an unproven transition is a RETRY (RV_WAIT: the entry stays in Seg-C, nothing consumed, nothing logged) */
        gen_defer_note();
        return RV_WAIT;
    }
    if (!(online && verdict == RV_SEAL) && (verdict == RV_SEAL || TP3CHK_MUT != 122)) ent_seen = 1;   /* online SEAL: frozen by ent_commit, after the final revalidation */   /* rule (F): the table is frozen at the first judged entry (sealed or refused) of a stream epoch; mutant 122: only a seal freezes it */
    if (verdict == RV_SEAL) {
        chain_t *slot = c;
        const unsigned ordinal = online ? issued_ordinal(idx, W) : 4;
        const int vetoed = online && first_vetoed() && ordinal < 4 &&
            (ordinal == 1 || (ordinal > 1 && ((disposition[J_DISCARD] | disposition[J_DEFERRED]) & 2u)));
        uint64_t took = 0u;
        const int stage = online && !vetoed;                    /* an online seal that RT may see is staged; the chain, last_sid, the seal record and the counters are committed by ent_commit only after seal_step has released it */
        if (head) {
            unsigned i;
            slot = 0;
            unsigned nch = online && tmp.x4 ? CHK_X4_SPANS : 2u;
            for (i = 0; i < nch; i++) if (!ch[i].valid) { slot = &ch[i]; break; }
            if (!slot) {
                slot = &ch[sid & 1u];                          /* both in use: X1 independently refuses another chain */
                if (stage) took = (uint64_t)slot->internal_stop;   /* a staged seal counts it in ent_commit */
                else n_internal_incomplete += (uint64_t)slot->internal_stop;
            }
            if (!stage) last_sid = sid;                         /* a staged seal moves last_sid in ent_commit */
        }
        tmp.internal_stop = internal_stop; if (internal_stop) { tmp.ov = tmp.oa = 0.0; tmp.ox = sx; }
        if (internal_stop) {
            tmp.x = sx;
            tmp.v = tmp.a = 0.0;
        }
        if (!stage) *slot = tmp;                                /* offline, or a vetoed row: committed here as before; a staged chain is committed by ent_commit after the release */
        /* A cancelled FIRST and its suffix still need the complete judge
         * and its private endpoint for the next row. Only a passing row
         * can be discarded here. It has no V serial or sealed record. */
        if (vetoed) {
            ent_seen = 1;                                       /* the freeze of a judged entry, as the unstaged line above gave a vetoed row */
            verdict = RV_DISCARD;
        }
        else if (online && seal_room) {
            /* Save the independently walked STEP endpoint before FL_SWAP
             * can defer its transfer. valid=2 remains ineligible until seal. */
            seal_room->stop_walked = stopwalked; seal_room->fr = fr_n;
            seal_room->stop_x = stopwalked ? chk_dbits(w.x) : 0u;
            seal_room->flags = flags | fop;                     /* with OPEN: a restart is judged by it */
            seal_room->end[0] = chk_dbits(tmp.x);
            seal_room->end[1] = chk_dbits(tmp.v);
            seal_room->end[2] = chk_dbits(tmp.a);
            seal_room->job = tmp.x4job;
            seal_room->pub = tmp.x4pub;
            seal_room->w4 = tmp.x4w4;
            seal_room->er = tmp.x4er;
            seal_room->scale = tmp.x4s;
            seal_room->vlim = tmp.x4vlim;
            seal_room->bridge = tmp.bridge; seal_room->bb = tmp.bb;
        }
        if (stage) {                                            /* staged: the caller releases the seal under a revalidated tuple and then calls ent_commit; nothing of the chain / log / counters has moved yet */
            ent_stg.valid = 1;
            ent_stg.slot = slot;
            ent_stg.tmp = tmp;
            ent_stg.sid = sid;
            ent_stg.took = took;
            ent_stg.head = head;
            ent_stg.land = land;
            ent_stg.covj = covj;
            ent_stg.sm = sm;
            ent_stg.pm = pm;
            ent_stg.cg = cg;
            ent_stg.dx = dx;
            ent_stg.dv = dv;
            ent_stg.da = da;
            return RV_SEAL;
        }
    } else {
        if (head) last_sid = sid > last_sid ? sid : last_sid;
        if (c) c->broken = 1;                                   /* a refused entry breaks its chain: the later ones are orphans */
    }
    vlog(RK_STEP, (uint32_t)verdict, W[1], sid, gidx, sm, pm, cg, 0, idx, dx, dv, da, W[11], flags | ((uint64_t)n1 << 16) | ((uint64_t)n2 << 32));
    if (verdict == RV_SEAL) { n_st_seal++; if (covj) n_st_cov++; }
    else if (verdict == RV_DISCARD) n_st_disc++;
    else n_st_ref++;
    if (wait_idx == idx) wait_idx = ~0ull;
    if (land && verdict != RV_DISCARD && (!fop || verdict == RV_SEAL)) stream_closed = 1;   /* an open LAND closes only once sealed */       /* until the table's end is flagged by the producer, the LAND entry (the stream's end) closes the epoch; a code-4 section never carries one: under -J it closes by the last-cell mark instead (cells_online, N-1), without -J its waiting entries stay waiting and the run ends loud */
    return verdict;
}

/* ---- one cell (G-CELL = load_cell's checks; sealed = min(cand, derived), counter cell_clamp) ---- */
static int cell_cert(const cell_t *c);
static int cert_one(double V, double A, double J, const double *g, const double *av, const double *aa, const double *aj);
static int cert_arcb(double V, double A, double J, const double *G, const double *G1, const double *G2, const double *av, const double *aa, const double *aj);   /* (X-1) */

static int do_cell(const uint64_t *c, uint64_t idx, cell_t *out, uint32_t *clamp)
{
    uint64_t h = CHK_FNV0;
    double s0 = chk_bitsd(c[2]), s1 = chk_bitsd(c[3]), V = chk_bitsd(c[4]), A = chk_bitsd(c[5]), J = chk_bitsd(c[6]), Vd, Ad, Jd;
    uint32_t cg = 0;
    unsigned i;
    why_reset();                                                /* text only */
    for (i = 0; i < 7u; i++) h = chk_hw(h, c[i]);
    if (WU(c[0] != idx + 1u, c[0], idx + 1u)) cg |= CG_SERIAL;
    if (WU(h != c[7], h, c[7])) cg |= CG_HASH;
    if (WU(c[1] != xe_cur, c[1], xe_cur)) cg |= CG_EPOCH;
    if (!(isfinite(s0) && isfinite(s1) && fabs(s0) < TP3_S_LOCAL_BOUND && fabs(s1) < TP3_S_LOCAL_BOUND && s1 > s0)) {   /* strict section-local span, fail closed */
        why_d(__LINE__, "cell section-local span: nonfinite, unordered or |s| >= 35149.0 mm (offending s0, bound 35149.0 mm)", fabs(s0) >= TP3_S_LOCAL_BOUND || !isfinite(s0) ? s0 : s1, TP3_S_LOCAL_BOUND);
        why_u(__LINE__, "cell section-local span refused: the cell serial (cseq, 35149 mm bound)", c[0], 35149u);
        cg |= CG_CELL;
    }
    if (!(PD1(isfinite(s0), s0) && PD1(isfinite(s1), s1) && PD1(isfinite(V), V) && PD1(isfinite(A), A) && PD1(isfinite(J), J) &&
          PD(fabs(s0) <= TP3_S_MAX, fabs(s0), TP3_S_MAX) && PD(fabs(s1) <= TP3_S_MAX, fabs(s1), TP3_S_MAX) && PD(s1 > s0, s1, s0) &&
          (TP3CHK_MUT == 153 || ncell == 0u || PD(tp3_s_follows(cell_s1, s0) != 0, s0, cell_s1)) && PD(V >= 0.0, V, 0.0) && PD(A > 0.0, A, 0.0) &&
          PD(J > 0.0, J, 0.0) && PD(V <= TP3_V_MAX, V, TP3_V_MAX) && PD(A >= TP3_A_MIN, A, TP3_A_MIN) && PD(A <= TP3_A_MAX, A, TP3_A_MAX) &&
          PD(J >= TP3_J_MIN, J, TP3_J_MIN) && PD(J <= TP3_J_MAX, J, TP3_J_MAX))) cg |= CG_CELL;
    if ((cells_broken && (why_prop |= CG_CELL)) || WUT(!cells_room(), "no memory for one more cell of this job (cells, room)", ncell, cells_cap)) cg |= CG_CELL;   /* a broken cell chain only carries the refusal that broke it */
    if (TP3CHK_MUT != 156 && (stream_closed || closed_mark) && WUT(!cells_loading, "stream_closed && !cells_loading: a cell after the stream epoch was closed (stream_closed, cells_loading)", stream_closed, cells_loading)) cg |= CG_CELL;   /* closure is FINAL: after "no further cell can come" (a LAND judged or published ahead, the producer's last cell, an early or second LAND) a further cell is refused, because entries near the table end were sealed without it; mutant 156: advisory closure */
    if (TP3CHK_MUT == 117 && WU1(ent_seen, ent_seen)) cg |= CG_CELL;           /* rule (F) is DELETED: a cell after the first judged entry is lawful when it passes every other cell gate; mutant 117 restores the old refusal */
    if (TP3CHK_MUT != 107 && online && ncell == 0u && (TP3CHK_MUT == 113 ? (ck_base_set && isfinite(s0) && WD(s0 < ck_base - CHK_EPS, s0, ck_base - CHK_EPS)) : !(PU1(ck_base_set, ck_base_set) && PD1(isfinite(s0), s0) && PD(s0 >= ck_base - CHK_EPS, s0, ck_base - CHK_EPS)))) cg |= CG_CELL;   /* R-6: online, the first cell may not start below s_base - EPS (the floor of x in the stream-driven path, NOTE-X3-FLOOR.md); mutant 107 */
    if (ncell > 0u && WU(cells_cfg != lim_cfg, cells_cfg, lim_cfg)) cg |= CG_CFG;      /* F6: one configuration epoch per stream epoch's cells */
    derived(&Vd, &Ad, &Jd);
    *clamp = (V > Vd ? 1u : 0u) | (A > Ad ? 2u : 0u) | (J > Jd ? 4u : 0u);
    cell_nf = cell_frame(s0); out->s0 = s0 - fr_way(cell_nf); out->s1 = s1 - fr_way(cell_nf);      /* kept in the numbers of the last step */
    /*  route C, "certify, do not clamp" ( cost 2): the sealed cell is the candidate itself. derived above stays an information counter (the cells over the geometry-free bound, `clamp`).
     * The geometry-free min(cell, derived) held every cell to the slowest axis whatever the move's direction; the cell is now certified, per axis, against the geometry of EVERY sealed chunk over it
     * (cell_cert here, the covered loop of do_chunk for a chunk that arrives later), and a step is sealed only inside the sealed-chunk horizon (CG_COVER, do_entry). */
    out->V = V;
    out->A = A;
    out->J = J;
    if (TP3CHK_MUT != 155 && !(cg & CG_CELL) && !cell_cert(out)) cg |= CG_CERT;     /* F1: against every sealed chunk it overlaps (a blend: against its enclosure) */
    return (int)cg_keep(cg);
}

/*  (F1, F2, F5): the three demands of a blend, per axis, for one limit set (V, A, J) over sigma in [sa, sb] (widened by the safe-side slack by the caller):
 * V Gp <= v_i; A Gp + V^2 Gpp <= a_i; J Gp + 3 V A Gpp + V^3 Gppp <= j_i, at the E6 tolerance (over: 1 + 1e-12). Returns 1 if every axis holds. */
static int blend_dem(const chk_poly *p, double sa, double sb, double V, double A, double J, const double *av, const double *aa, const double *aj)
{
    int ax;
    for (ax = 0; ax < TPN_NAX; ax++)
        if (!chk_blend_axis_ok(p, ax, sa, sb, V, A, J, av[ax], aa[ax], aj[ax], CHK_TOL)) {
            why_u1(__LINE__, "!chk_blend_axis_ok(p, ax, ...): the blend enclosure demand on axis ax (axis; evidence gap: the compared words are inside tp3chk_eval.h)", (uint64_t)ax);
            return 0;
        }   /* the very function the test rows call (chk_enclosure_test.c) */
    return 1;
}

/* F1: the sealed cell against every kept chunk it overlaps, with that chunk's true |g_i|, its move's planner_type and the current limits (E6);
 * a chunk sealed under another configuration epoch, or a range below the end of a dropped chunk, fails. : a BLEND chunk carries g = 0, so the cell is certified against the blend's
 * own enclosure over the overlap in sigma (kept in kblend[]); a blend that has left the ring refuses the cell. */
/*  R-3: a cell is certified on a chunk only over a real overlap. The overlap [lo, hi] of the cell's own closed range [cs0, cs1] with the chunk [s0, s1] is NOT certified by the
 * cell when it lies inside the window(s) of the cell edge(s) that bound it, because the window cover (min V, A, J of the two cells, or the one cell at a table end) certifies the geometry there and the walk judges the
 * states there by the stricter cell: bounded by cs1 only: hi - lo <= w(cs1); by cs0 only: hi - lo <= w(cs0); by both (a cell inside the chunk): cs1 - cs0 <= w(cs0) + w(cs1). A cell that covers the whole chunk
 * always certifies it (a chunk shorter than the window inside one cell has no edge to be covered from). w is win_w, the ONE width of the walk and of every window cover. Mutant 104: the r2 rule (inclusive within EPS). */
static int ovl_ok(double cs0, double cs1, double s0, double s1)
{
    double w0 = win_w(cs0), w1 = win_w(cs1);
    if (TP3CHK_MUT == 110) w0 = w1 = CHK_EPS + chk_sigma_slack(s0, s1);   /* mutant 110: the r5 width (the chunk's slack) */
    if (TP3CHK_MUT == 104) return cs0 <= s1 + CHK_EPS && cs1 + CHK_EPS >= s0;
    return chk_ovl_decide(cs0, cs1, s0, s1, w0, w1);            /* the decision is tp3chk_eval.h's, the producer's P44 / P46 fence calls it too */
}

/* What can touch [a, b]. The cells of a job and the kept chunks of its section lie in the order of s, end to start; so everything that ends below a - cw or starts above b + cw lies at one side of the table. cw = twice the widest
 * edge window of any position a section can have: ovl_ok and chk_win_meets reach one window, so what is left out answers "no" to both, whatever its limits are. The judgments below then see the same cells, edges and chunks
 * as before, in the same order, without asking the whole table (which grows with the job). */
static double near_reach(void) { return 2.0 * win_w(TP3_S_LOCAL_BOUND); }
static int near_cell(double a)           /* the first cell that ends at or above a - cw; ncell when none */
{
    const double lo_s = a - near_reach();
    uint32_t lo = 0, hi = ncell;
    while (lo < hi) { const uint32_t m = lo + (hi - lo) / 2u; if (cells[m].s1 < lo_s) lo = m + 1u; else hi = m; }
    return (int)lo;
}
static void near_chunks(double a, double b, uint64_t *first, uint64_t *end)          /* running indices [first, end) of the cells' section; empty without a section */
{
    const double cw = near_reach();
    uint64_t lo = 0, hi = 0, last = 0;
    if (cell_sec_set) sec_range(cell_sec, &lo, &last);
    hi = last;
    while (lo < hi) { const uint64_t m = lo + (hi - lo) / 2u; if (ktab[m % CHK_NCHUNK].s1 < a - cw) lo = m + 1u; else hi = m; }
    *first = lo;
    hi = last;
    while (lo < hi) { const uint64_t m = lo + (hi - lo) / 2u; if (ktab[m % CHK_NCHUNK].s0 <= b + cw) lo = m + 1u; else hi = m; }
    *end = lo;
}
/*  R-1: the window cover against the KEPT chunks (cell_cert, end_cert): the geometry of every kept chunk meeting [se - w, se + w] at the given limits V, A, J (the minimum of the two cells meeting at the edge, or the one
 * cell at a table end), per axis (blend_dem / cert_one). 1 = certified. */
static int win_cover_kept(double se, double Vm, double Am, double Jm, int table_start)
{
    double av[TPN_NAX], aa[TPN_NAX], aj[TPN_NAX], T = lim[3u * TPN_NAX], we = win_w(se);
    uint64_t i, n0, n;
    unsigned a;
    near_chunks(se - we, se + we, &n0, &n);
    for (i = n; i > n0; i--) {
        const kchunk_t *k = &ktab[(i - 1u) % CHK_NCHUNK];
        double lo, hi, sl;
        if (!cell_sec_set || k->job_seq0 != cell_sec) continue;   /* v28: the cells' section only */
        if (!chk_win_meets(se, we, k->s0, k->s1)) continue;
        /*  FIX-C (order ): a chunk that ended in an exact stop at or below this table's start belongs to an earlier job. The test is exact (no epsilon): the previous job's last chunk
         * ends bit for bit at the next job's origin, RT adopts the next chunk only at rest on that end (tp3_ring.h:25), so the old geometry is never traversed under the new cell.
         * `<=` keeps an overlapping chunk (s1 above the table start) demanded, and a continuing chunk (stop_end 0) is demanded. Only cell_cert at the table start (ncell == 0) passes table_start 1.
         * Mutant 158 restores the old unconditional cover (TP3CHK_MUT == 157 is the  last-cell mark closure, not this). */
        if (TP3CHK_MUT != 158 && table_start && k->stop_end && k->s1 <= se) { n_ts_skip++; continue; }
        if (WU(k->cfg != lim_cfg, k->cfg, lim_cfg)) return 0;
        for (a = 0; a < TPN_NAX; a++) chk_axis(lim[a], lim[TPN_NAX + a], lim[2u * TPN_NAX + a], k->ptype, T, &av[a], &aa[a], &aj[a]);
        lo = se - we > k->s0 ? se - we : k->s0;
        hi = se + we < k->s1 ? se + we : k->s1;
        sl = chk_sigma_slack(k->s0, k->s1);
        if (k->kind == TP3_PIECE_BLEND) {
            const kblend_t *kb = &kblend[k->bid % CHK_NBLEND];
            if (WU(nkb - k->bid > CHK_NBLEND, nkb - k->bid, CHK_NBLEND)) return 0;
            if (nkb - k->bid > kb_age_max) kb_age_max = nkb - k->bid;   /* the oldest blend age a certificate actually needed (receipt; the refusal above is unchanged) */
            if (!blend_dem(&kb->poly, lo - kb->s0 - sl, hi - kb->s0 + sl, Vm, Am, Jm, av, aa, aj)) return 0;
        } else if (k->kind == TP3_PIECE_ARC ? !cert_arcb(Vm, Am, Jm, k->g, k->g1, k->g2, av, aa, aj) : !cert_one(Vm, Am, Jm, k->g, av, aa, aj)) return 0;
    }
    return 1;
}

/*  R-1: the table end. The last cell's upper window is certified at the last cell's own limits against the kept chunks (a micro chunk that meets the last cell only inside the window has no edge above it);
 * called when a walk reaches that window with no candidate cell waiting (do_entry) */
static int end_cert(void)
{
    if (ncell == 0u) return 1;
    return win_cover_kept(cells[ncell - 1u].s1, cells[ncell - 1u].V, cells[ncell - 1u].A, cells[ncell - 1u].J, 0);
}

static int cell_cert(const cell_t *c)
{
    double av[TPN_NAX], aa[TPN_NAX], aj[TPN_NAX], T = lim[3u * TPN_NAX];
    uint64_t i, n0, n;
    unsigned a;
    if (cell_sec_set && k_lost && (WUT(k_lost_sec > cell_sec, "k_lost_sec > cell_sec: every chunk of the cells' section was dropped (dropped section, cell section)", k_lost_sec, cell_sec) ||
        (k_lost_sec == cell_sec && WD(c->s0 <= k_lost_s1 + win_w(k_lost_s1), c->s0, k_lost_s1 + win_w(k_lost_s1))))) return 0;   /* R-3: the one window width (was EPS) */
    near_chunks(c->s0, c->s1, &n0, &n);
    for (i = n; i > n0; i--) {
        const kchunk_t *k = &ktab[(i - 1u) % CHK_NCHUNK];
        if (!cell_sec_set || k->job_seq0 != cell_sec) continue;   /* v28: the cells' section only */
        if (!ovl_ok(c->s0, c->s1, k->s0, k->s1)) continue;   /* (r3 4 was: inclusive within X1's lookup tolerance, both sides) */
        if (WU(k->cfg != lim_cfg, k->cfg, lim_cfg)) return 0;
        for (a = 0; a < TPN_NAX; a++) chk_axis(lim[a], lim[TPN_NAX + a], lim[2u * TPN_NAX + a], k->ptype, T, &av[a], &aa[a], &aj[a]);
        if (k->kind == TP3_PIECE_BLEND) {
            const kblend_t *kb = &kblend[k->bid % CHK_NBLEND];
            double lo = c->s0 > k->s0 ? c->s0 : k->s0, hi = c->s1 < k->s1 ? c->s1 : k->s1, sl = chk_sigma_slack(k->s0, k->s1);
            if (WU(nkb - k->bid > CHK_NBLEND, nkb - k->bid, CHK_NBLEND)) return 0;   /* the blend left the ring: never sealed uncertified */
            if (nkb - k->bid > kb_age_max) kb_age_max = nkb - k->bid;   /* receipt */
            if (!blend_dem(&kb->poly, lo - kb->s0 - sl, hi - kb->s0 + sl, c->V, c->A, c->J, av, aa, aj)) return 0;
        } else if (k->kind == TP3_PIECE_ARC ? !cert_arcb(c->V, c->A, c->J, k->g, k->g1, k->g2, av, aa, aj) : !cert_one(c->V, c->A, c->J, k->g, av, aa, aj)) return 0;
    }
    if (TP3CHK_MUT != 102 && !(TP3CHK_MUT == 109 && ncell == 0u)) {   /* window cover (102 = off; 109 = off at the table start): the edge below this cell (the last sealed cell, or the table start: this cell alone), at the MINIMUM V, A, J of the two */
        double Vm = c->V, Am = c->A, Jm = c->J, se = c->s0;
        if (ncell > 0u) {
            const cell_t *lw = &cells[ncell - 1u];
            se = lw->s1;
            Vm = c->V < lw->V ? c->V : lw->V; Am = c->A < lw->A ? c->A : lw->A; Jm = c->J < lw->J ? c->J : lw->J;
        }
        if (!win_cover_kept(se, Vm, Am, Jm, ncell == 0u)) return 0;   /* FIX-C: the table start (ncell == 0) skips a chunk that stopped exactly at or below it */
    }
    return 1;
}

/* ---------------------------------------------------------------------------------------------------------------------------------------------
 *  (Order X-1; ARCS-G5-MATH-AND-DESIGN.md 1.1, 1.4, 4.2): the ARC piece. The checker's OWN copy (no tpn_geom.o, build note above): the arc formula of tpn_geom.c
 * tpnGeomEval / tpnGeomEnd / tpnGeomBounds written out from the piece words, for a circle, a helix and a spiral alike (spiral != 0 with radius + spiral > 0).
 * Path parameter u in [0, L], phi = k u, k = angle / L, r(phi) = radius + spiral phi / angle, dir = (rTan cos phi + rPerp sin phi) / radius:
 *   P = center + r dir + rHelix phi / angle,  P' = k (rp dir + r dirp + rHelix / angle),  P'' = k^2 (2 rp dirp - r dir),  rp = spiral / angle.
 * Bounds per axis (any arc, sound by the triangle inequality, section 1.4): m = |(rTan_i, rPerp_i)| / radius, rmax = radius + max(0, spiral), rp = |spiral / angle|,
 *   G = k (rp m + rmax m + |rHelix_i| / angle),  G1 = k^2 (2 rp m + rmax m),  G2 = k^3 (3 rp m + rmax m);  a non-XYZ axis: G = |g_i|, G1 = G2 = 0.
 * Certificate (E6, tolerance 1e-12 as for a line; nothing added, nothing removed):  V G <= v,  A G + V^2 G1 <= a,  J G + 3 V A G1 + V^3 G2 <= j.
 * The piece words carry no normal: it is the unit vector rTan x rPerp / (|rTan| |rPerp|) (rPerp = normal x rTan in tpnArcInit / pmCircleInit). */
static int fin(double x);

static void chk_arc_end(const tpn_geom *g, double *p)             /* the formula at u = L, without the snap to p1 (tpnGeomEnd) */
{
    const double rt[3] = { g->rTan.x, g->rTan.y, g->rTan.z }, rq[3] = { g->rPerp.x, g->rPerp.y, g->rPerp.z };
    const double rh[3] = { g->rHelix.x, g->rHelix.y, g->rHelix.z }, ce[3] = { g->center.x, g->center.y, g->center.z };
    double cs = cos(g->angle), sn = sin(g->angle), r = g->radius + g->spiral;
    int i;
    for (i = 0; i < 3; i++) p[i] = ce[i] + r * (rt[i] * cs + rq[i] * sn) / g->radius + rh[i];
    for (i = 3; i < TPN_NAX; i++) p[i] = g->p0.v[i] + g->g.v[i] * g->L;
}

static void chk_arc_bounds(const tpn_geom *g, double *G, double *G1, double *G2)   /* tpnGeomBounds, section 1.4 */
{
    const double rt[3] = { g->rTan.x, g->rTan.y, g->rTan.z }, rq[3] = { g->rPerp.x, g->rPerp.y, g->rPerp.z }, rh[3] = { g->rHelix.x, g->rHelix.y, g->rHelix.z };
    chk_arc_bounds_w(rt, rq, rh, g->radius, g->spiral, g->angle, g->L, g->g.v, G, G1, G2);   /* the arithmetic is tp3chk_eval.h's, the producer's P44 / P46 fence calls it too */
}

/* the certificate of one limit set (V, A, J) on an arc with the per-axis bounds G, G1, G2 against the axis limits of the move: E6, as cert_one */
static int cert_arcb(double V, double A, double J, const double *G, const double *G1, const double *G2, const double *av, const double *aa, const double *aj)
{
    unsigned i;
    for (i = 0; i < TPN_NAX; i++) {
        if (G[i] == 0.0 && G1[i] == 0.0 && G2[i] == 0.0) continue;
        if (!chk_cert_arc_axis(V, A, J, G[i], G1[i], G2[i], av[i], aa[i], aj[i], CHK_TOL)) { (void)(WOV(V * G[i], av[i]) || WOV(A * G[i] + V * V * G1[i], aa[i]) || WOV(J * G[i] + 3.0 * V * A * G1[i] + V * V * V * G2[i], aj[i])); return 0; }   /* the verdict is tp3chk_eval.h chk_cert_arc_axis, the producer calls it too; the WOVs only record the first failing part */
    }
    return 1;
}

/* the geometry block of an ARC piece (section 4.2): every refusal names its site (the line of the part), the failed part and the two words. 1 = the piece is a well formed arc. */
static int chk_arc_geom_ok(const tp3_chunk *c, double len)
{
    const tp3_piece *q = &c->piece;
    const tpn_geom *g = &q->geom;
    const double rt[3] = { g->rTan.x, g->rTan.y, g->rTan.z }, rq[3] = { g->rPerp.x, g->rPerp.y, g->rPerp.z };
    const double rh[3] = { g->rHelix.x, g->rHelix.y, g->rHelix.z }, ce[3] = { g->center.x, g->center.y, g->center.z };
    double nv[3], nxt[3], pe[TPN_NAX], cx[3], mt, mq, mh, cm, hn, scl, tolg, tn, arc, hel, Lc, pl = 0.0;
    int i, ok;
    ok = PU(g->type == TPN_ARC, (int64_t)g->type, TPN_ARC) && PD1(fin(g->L), g->L) && PD1(fin(g->radius), g->radius) && PD1(fin(g->spiral), g->spiral) && PD1(fin(g->angle), g->angle) &&
         PD1(isfinite(q->u0), q->u0) && PD1(isfinite(q->feed), q->feed) && PD(q->feed >= 0.0, q->feed, 0.0) && PU(q->nmid >= 0, (int64_t)q->nmid, 0u) &&
         PU(q->nmid <= TP3_PIECE_MIDS, (int64_t)q->nmid, TP3_PIECE_MIDS) && PU(q->stop_end >= 0 && q->stop_end <= 1 + (q->seg_end == 1), (int64_t)q->stop_end, 2u) &&      /* 2 only at the end of a move, as in realtime */
         PU(q->seg_end == 0 || q->seg_end == 1, (int64_t)q->seg_end, 1u);
    for (i = 0; ok && i < TPN_NAX; i++) ok = PD1(fin(g->p0.v[i]), g->p0.v[i]) && PD1(fin(g->p1.v[i]), g->p1.v[i]) && PD1(fin(g->g.v[i]), g->g.v[i]);
    for (i = 0; ok && i < 3; i++)
        ok = PD1(fin(ce[i]), ce[i]) && PD1(fin(rt[i]), rt[i]) && PD1(fin(rq[i]), rq[i]) && PD1(fin(rh[i]), rh[i]);
    if (ok) ok = PD(g->radius > 0.0, g->radius, 0.0) && PD(g->radius + g->spiral > 0.0, g->radius + g->spiral, 0.0) && PD(g->angle > 0.0, g->angle, 0.0) &&
                 PD(g->L > 0.0, g->L, 0.0) && PD(q->u0 >= 0.0, q->u0, 0.0);
    if (ok) ok = PD(q->u0 + len <= g->L * (1.0 + 1e-12) + 1e-12 + 4.0 * DBL_EPSILON * fabs(c->s1), q->u0 + len, g->L * (1.0 + 1e-12) + 1e-12 + 4.0 * DBL_EPSILON * fabs(c->s1));   /* the piece lies in its arc: the line rule */
    if (!ok) return 0;
    mt = sqrt(rt[0] * rt[0] + rt[1] * rt[1] + rt[2] * rt[2]);
    mq = sqrt(rq[0] * rq[0] + rq[1] * rq[1] + rq[2] * rq[2]);
    mh = sqrt(rh[0] * rh[0] + rh[1] * rh[1] + rh[2] * rh[2]);
    scl = g->radius + fabs(g->spiral) + mh;
    for (i = 0; i < 3; i++) { double m = fmax(fabs(ce[i]), fmax(fabs(g->p0.v[i]), fabs(g->p1.v[i]))); if (m > pl) pl = m; }
    scl += pl;
    tolg = TP3_GEOM_EPS + 1e-12 * scl;                          /* a length: the ring's absolute floor plus 1e-12 of the largest word that built it (pmCircleInit projects with coordinate-sized rounding) */
    tn = tolg / g->radius;                                     /* the same allowance as a pure number */
    cx[0] = rt[1] * rq[2] - rt[2] * rq[1]; cx[1] = rt[2] * rq[0] - rt[0] * rq[2]; cx[2] = rt[0] * rq[1] - rt[1] * rq[0];
    cm = sqrt(cx[0] * cx[0] + cx[1] * cx[1] + cx[2] * cx[2]);
    ok = PD(fabs(mt - g->radius) <= tolg, fabs(mt - g->radius), tolg) && PD(fabs(mq - g->radius) <= tolg, fabs(mq - g->radius), tolg) &&
         PD(fabs(rt[0] * rq[0] + rt[1] * rq[1] + rt[2] * rq[2]) <= tolg * g->radius, fabs(rt[0] * rq[0] + rt[1] * rq[1] + rt[2] * rq[2]), tolg * g->radius) &&
         PD(mt * mq > 0.0, mt * mq, 0.0) && PD(cm > 0.0, cm, 0.0);
    if (!ok) return 0;
    for (i = 0; i < 3; i++) nv[i] = cx[i] / cm;
    ok = PD(fabs(cm / (mt * mq) - 1.0) <= 0.5 * tn * tn + 1e-12, fabs(cm / (mt * mq) - 1.0), 0.5 * tn * tn + 1e-12);   /* |normal| = 1: the derived normal rTan x rPerp / (|rTan| |rPerp|) has length sin(angle between them) = 1 - 0.5 tn^2 at the allowed tilt tn */
    nxt[0] = nv[1] * rt[2] - nv[2] * rt[1]; nxt[1] = nv[2] * rt[0] - nv[0] * rt[2]; nxt[2] = nv[0] * rt[1] - nv[1] * rt[0];
    for (i = 0; ok && i < 3; i++) ok = PD(fabs(nxt[i] - rq[i]) <= tolg, fabs(nxt[i] - rq[i]), tolg);     /* right handed: normal x rTan == rPerp */
    hn = rh[0] * nv[0] + rh[1] * nv[1] + rh[2] * nv[2];
    for (i = 0; ok && i < 3; i++) ok = PD(fabs(rh[i] - hn * nv[i]) <= tolg, fabs(rh[i] - hn * nv[i]), tolg);   /* rHelix parallel to the normal */
    if (!ok) return 0;
    arc = g->angle * (g->radius + 0.5 * g->spiral);
    hel = mh;
    Lc = sqrt(arc * arc + hel * hel);
    for (i = 3; q->sync == 0 && i < TPN_NAX; i++) {            /* its way over all axes, as that of a line */
        const double d = (i < 6 ? chk_turn : 1.0) * (g->p1.v[i] - g->p0.v[i]);
        Lc = sqrt(Lc * Lc + d * d);
    }
    ok = PD(fabs(Lc - g->L) <= 1e-12 * g->L + 1e-12, fabs(Lc - g->L), 1e-12 * g->L + 1e-12);         /* L recomputed from the words, the line's L rule (1e-12 relative plus 1e-12 absolute) */
    chk_arc_end(g, pe);
    for (i = 0; ok && i < TPN_NAX; i++) {                      /* the RT ring rule of tp3_ring.c (C4): GEOM_EPS + 1e-12 |p1| + the angle term on XYZ, exact linear on the other axes */
        double lim_i = TP3_GEOM_EPS + 1e-12 * fabs(g->p1.v[i]) + (i < 3 ? TP3_ARC_ANGLE_EPS * (g->radius + fabs(g->spiral)) : 0.0);
        ok = PD(fabs(pe[i] - g->p1.v[i]) <= lim_i, fabs(pe[i] - g->p1.v[i]), lim_i);
    }
    return ok;
}

/* F1: a sealed chunk enters the table (with its kind, end state and, for a blend, its polynomial) */
/*  (was  rep = 1, which still appended the FIRST trailing chunk into ktab and so could overwrite slot 0 of a full selected section, and counted every trailing blend in nkb):
 * trail = 1 (the offline chunk of a section AFTER the selected one) builds the entry from the newest sealed chunk as its predecessor (continuing digest and job fields as an append would have) and stores it
 * ONLY in the single record ktrail: ktab, nk, kblend, nkb, kb_sel0 and the loss watermark (k_lost*) are not touched, so a trailing chunk or blend can never evict or age a selected entry */
static void ktab_add_r(const tp3_chunk *c, int ptype, int route, int trail)
{
    kchunk_t *k = trail ? &ktrail : &ktab[nk % CHK_NCHUNK];   /* a trailing entry is built in place in ktrail (its predecessor may be ktrail itself: every field of prev is read before the same field of k is written; continuing and rd are taken first) */
    unsigned a, nr = c->nreg > 0 && c->nreg <= TP3_CHUNK_REGIONS ? (unsigned)c->nreg : 0u;
    const kchunk_t *prev = k_newest();
    int continuing = prev && prev->stop_end != 1;
    uint64_t rd = continuing ? prev->rows_digest : CHK_FNV0;
    if (!trail && nk >= CHK_NCHUNK) {                           /* the oldest is overwritten: remember where it ended */
        if (!k_lost || k->job_seq0 > k_lost_sec) { k_lost_sec = k->job_seq0; k_lost_s1 = k->s1; }
        else if (k->job_seq0 == k_lost_sec && k->s1 > k_lost_s1) k_lost_s1 = k->s1;
        k_lost = 1;
    }
    k->s0 = c->s0 - ck_low;             /* tp3_frame.h: kept in the numbers of the last step; the digest below runs over the words as they came */
    k->s1 = c->s1 - ck_low; k->s1w = c->s1;
    k->job_seq0 = continuing ? prev->job_seq0 : c->seq;
    k->job_iseq0 = continuing ? prev->job_iseq0 : c->piece.iseq;
    k->job_origin = continuing ? prev->job_origin : chk_dbits(c->s0);
    /* Mirror tp3g_sec_rows: absolute clip and zero-width drop before
     * hashing. Sealed, contiguous chunks partition the canonical job;
     * every actual region is inside its own chunk, including its end. */
    for (a = 0; a < nr; a++) {
        const double a0 = fmax(c->reg[a].s0, chk_bitsd(k->job_origin));
        const double a1 = fmin(a + 1u < nr ? c->reg[a+1u].s0 : c->s1, c->s1);
        if (!(a1 > a0)) continue;
        rd = chk_hw(rd, chk_dbits(a0));
        rd = chk_hw(rd, chk_dbits(a1));
        rd = chk_hw(rd, chk_dbits(c->reg[a].V));
        rd = chk_hw(rd, chk_dbits(c->reg[a].A));
        rd = chk_hw(rd, chk_dbits(c->reg[a].J));
        rd = chk_hw(rd, chk_dbits(c->piece.feed));
    }
    k->rows_digest = rd;
    for (a = 0; a < TPN_NAX; a++) { k->g[a] = c->piece.geom.g.v[a]; k->g1[a] = 0.0; k->g2[a] = 0.0; }
    if (c->piece.kind == TP3_PIECE_ARC) chk_arc_bounds(&c->piece.geom, k->g, k->g1, k->g2);   /* an arc keeps its G, G1, G2 for the cells certified later against it */
    k->kscale = chk_join_kscale(&c->piece);                     /* the shared scale of tp3chk_eval.h (a blend's cmax / H^2, else 0), as the join judge reads it */
    k->ptype = ptype;
    k->cfg = lim_cfg;
    k->kind = c->piece.kind;
    k->stop_end = c->piece.stop_end;
    k->seg_end = c->piece.seg_end;
    k->nmid = c->piece.nmid;
    k->iseq = c->piece.iseq;
    k->seq = c->seq;                                            /* v15: the chunk's own seq, bound to a HEAD record's [SEQ0, SEQ1] */
    k->bid = 0; k->Rchk = c->piece.kind == TP3_PIECE_BLEND ? chk_rcur : 1.0; k->slide = chk_slide; k->rgrp = c->piece.kind == TP3_PIECE_BLEND ? chk_rgrp_cur : -1; k->nrg = (int)nr; for (a = 0; a < nr; a++) k->rgs0[a] = c->reg[a].s0 - ck_low;
    k->feed = c->piece.feed;                                    /* v15: the row F of the chunk's regions (tp3g_secacc: F = the chunk's piece.feed) */
    k->route = route;
    k->er = route < 0 ? UINT64_MAX : io_er;
    chk_chunk_state(c, 1, k->endp, k->endt, k->endk);
    if (c->piece.kind == TP3_PIECE_BLEND && !trail) {           /* a trailing blend takes no kblend slot and no nkb count (its successor join needs only the end state kept above) */
        kblend_t *kb = &kblend[nkb % CHK_NBLEND];
        chk_poly_of(&c->piece, &kb->poly);
        kb->s0 = k->s0 - c->piece.u0;                            /* sigma = s - kb->s0 (u0 = 0 for a whole blend) */
        k->bid = nkb++;
        if (cell_sec_set && k->job_seq0 == cell_sec && !kb_sel0_set) { kb_sel0 = k->bid; kb_sel0_set = 1; }   /* the first selected blend */
    }
    if (trail) have_trail = 1;
    else { kpiece[nk % CHK_NCHUNK] = c->piece; nk++; }
}
static void ktab_add(const tp3_chunk *c, int ptype, int route) { ktab_add_r(c, ptype, route, 0); }

/* ---- the chunk checksum, field by field as tp3_ring.c's tp3_chunk_checksum (the checker's own copy, errata E8) ---- */
static uint32_t chunk_sum(const tp3_chunk *c)
{
    uint32_t h = 2166136261u;
    int i, n = c->nreg < 0 ? 0 : (c->nreg > TP3_CHUNK_REGIONS ? TP3_CHUNK_REGIONS : c->nreg), nm;
    const tp3_piece *q = &c->piece;
    h = chk_fnv32(h, &c->seq, sizeof c->seq);
    h = chk_fnv32(h, &c->epoch, sizeof c->epoch);
    h = chk_fnv32(h, &c->cfg_id, sizeof c->cfg_id);
    h = chk_fnv32(h, &c->ldig, sizeof c->ldig);
    h = chk_fnv32(h, &c->cserial, sizeof c->cserial);
    h = chk_fnv32(h, &c->s0, sizeof c->s0);
    h = chk_fnv32(h, &c->s1, sizeof c->s1);
    h = chk_fnv32(h, &c->nreg, sizeof c->nreg);
    for (i = 0; i < n; i++) {
        h = chk_fnv32(h, &c->reg[i].s0, sizeof(double)); h = chk_fnv32(h, &c->reg[i].V, sizeof(double));
        h = chk_fnv32(h, &c->reg[i].A, sizeof(double)); h = chk_fnv32(h, &c->reg[i].J, sizeof(double));
    }
    for (i = 0; i < n; i++) {
        h = chk_fnv32(h, &c->reg2[i].s0, sizeof(double)); h = chk_fnv32(h, &c->reg2[i].V, sizeof(double));
        h = chk_fnv32(h, &c->reg2[i].A, sizeof(double)); h = chk_fnv32(h, &c->reg2[i].J, sizeof(double));
    }
    h = chk_fnv32(h, &q->kind, sizeof q->kind);
    h = chk_fnv32(h, &q->stop_end, sizeof q->stop_end);
    h = chk_fnv32(h, &q->seg_end, sizeof q->seg_end);
    h = chk_fnv32(h, &q->nmid, sizeof q->nmid);
    h = chk_fnv32(h, &q->sync, sizeof q->sync); h = chk_fnv32(h, &q->bdeg, sizeof q->bdeg);   /* bdeg right after sync */
    nm = q->nmid < 0 ? 0 : (q->nmid > TP3_PIECE_MIDS ? TP3_PIECE_MIDS : q->nmid);
    h = chk_fnv32(h, q->mid_s, (unsigned)nm * sizeof q->mid_s[0]);
    h = chk_fnv32(h, &q->iseq, sizeof q->iseq);
    h = chk_fnv32(h, &q->u0, sizeof q->u0);
    h = chk_fnv32(h, &q->feed, sizeof q->feed);
    h = chk_fnv32(h, &q->geom.type, sizeof q->geom.type);
    h = chk_fnv32(h, q->geom.p0.v, sizeof q->geom.p0.v);
    h = chk_fnv32(h, q->geom.p1.v, sizeof q->geom.p1.v);
    h = chk_fnv32(h, &q->geom.L, sizeof q->geom.L);
    h = chk_fnv32(h, q->geom.g.v, sizeof q->geom.g.v);
    h = chk_fnv32(h, &q->geom.center, sizeof q->geom.center);
    h = chk_fnv32(h, &q->geom.rTan, sizeof q->geom.rTan);
    h = chk_fnv32(h, &q->geom.rPerp, sizeof q->geom.rPerp);
    h = chk_fnv32(h, &q->geom.rHelix, sizeof q->geom.rHelix);
    h = chk_fnv32(h, &q->geom.radius, sizeof q->geom.radius);
    h = chk_fnv32(h, &q->geom.spiral, sizeof q->geom.spiral);
    h = chk_fnv32(h, &q->geom.angle, sizeof q->geom.angle);
    h = chk_fnv32(h, &q->geom.flat, sizeof q->geom.flat);
    h = chk_fnv32(h, q->blend.c, sizeof q->blend.c);
    h = chk_fnv32(h, &q->blend.H, sizeof q->blend.H);
    return h;
}

static int fin(double x) { return isfinite(x) && fabs(x) <= TP3_S_MAX; }

/* the certificate of one limit set (V, A, J) on a line with per-axis rates g (G1 = G2 = 0) against the axis limits of the move: E6 */
static int cert_one(double V, double A, double J, const double *g, const double *av, const double *aa, const double *aj)
{
    unsigned i;
    for (i = 0; i < TPN_NAX; i++) {
        double G = fabs(g[i]);
        if (G == 0.0) continue;
        if (!chk_cert_line_axis(V, A, J, g[i], av[i], aa[i], aj[i], CHK_TOL)) { (void)(WOV(V * G, av[i]) || WOV(A * G, aa[i]) || WOV(J * G, aj[i])); return 0; }   /* the verdict is tp3chk_eval.h chk_cert_line_axis, the producer calls it too */
    }
    return 1;
}

/* ---- one candidate chunk (2a fix 2): returns RV_*; on RV_SEAL *out is the sealed copy. ptype: the move's planner_type (intake record) ---- */
static int do_chunk(const tp3_chunk *c, tp3_chunk *out, uint32_t *cgo, int ptype, uint32_t intake_bad)
{
    uint32_t cg = intake_bad; const tp3_chunk *const came = c; static tp3_chunk low;
    const tp3_piece *q = &c->piece;
    double len = c->s1 - c->s0, av[TPN_NAX], aa[TPN_NAX], aj[TPN_NAX], T = lim[3u * TPN_NAX];
    double gG[TPN_NAX], gG1[TPN_NAX], gG2[TPN_NAX];             /* (X-1): the arc's own bounds G, G1, G2 (section 1.4); filled by the ARC geometry block, read only for an ARC piece */
    int i, covered = 0;
    for (i = 0; i < TPN_NAX; i++) { gG[i] = 0.0; gG1[i] = 0.0; gG2[i] = 0.0; }
    if (WU(chunk_sum(c) != c->checksum, chunk_sum(c), c->checksum)) cg |= CG_HASH;
    if (WU(c->cfg_id != 0u, c->cfg_id, 0u) || WU(c->ldig != 0u, c->ldig, 0u) || WU(c->cserial != 0u, c->cserial, 0u)) cg |= CG_CFG;
    if (WU(c->epoch != ck_epoch, c->epoch, ck_epoch)) cg |= CG_EPOCH;
    if ((ck_broken && (why_prop |= CG_GAP)) || WU(c->seq != ck_seq, c->seq, ck_seq) || WD(chk_dbits(c->s0) != chk_dbits(tp3_next_s0(k_newest_stop(), ck_prev_s1)), c->s0, tp3_next_s0(k_newest_stop(), ck_prev_s1)) ||
        WD1(c->s0 == 0.0 && signbit(c->s0), c->s0)) cg |= CG_GAP;   /* v28: bit exact; +0.0 after a stop_end chunk, else the predecessor's s1; -0.0 never */   /* a broken chunk chain only carries the refusal that broke it */
    if (!(fin(c->s0) && fin(c->s1) && fabs(c->s0) < TP3_S_LOCAL_BOUND && fabs(c->s1) < TP3_S_LOCAL_BOUND && c->s1 > c->s0)) {   /* strict section-local span, fail closed, before coverage and seal */
        why_d(__LINE__, "chunk section-local span: nonfinite, unordered or |s| >= 35149.0 mm (offending s, bound 35149.0 mm)", (fabs(c->s0) >= TP3_S_LOCAL_BOUND || !fin(c->s0)) ? c->s0 : c->s1, TP3_S_LOCAL_BOUND);
        why_u(__LINE__, "chunk section-local span refused: the chunk seq (seq, 35149 mm bound)", c->seq, 35149u);
        cg |= CG_FMT;
    }
    if (!(PD1(fin(c->s0), c->s0) && PD1(fin(c->s1), c->s1) && PD(c->s1 > c->s0, c->s1, c->s0) && PU(c->nreg >= 1, (int64_t)c->nreg, 1u) &&
          PU(c->nreg <= TP3_CHUNK_REGIONS, (int64_t)c->nreg, TP3_CHUNK_REGIONS) && PD(c->reg[0].s0 == c->s0, c->reg[0].s0, c->s0))) cg |= CG_FMT;
    else {
        for (i = 0; i < c->nreg; i++) {
            const tp3_region *r = &c->reg[i], *b = &c->reg2[i];
            if (!(PD1(isfinite(r->s0), r->s0) && PD1(isfinite(r->V), r->V) && PD1(isfinite(r->A), r->A) && PD1(isfinite(r->J), r->J) && PD(r->V >= 0.0, r->V, 0.0) &&
                  PD(r->A > 0.0, r->A, 0.0) && PD(r->J > 0.0, r->J, 0.0) && PD(r->V <= TP3_V_MAX, r->V, TP3_V_MAX) && PD(r->A >= TP3_A_MIN, r->A, TP3_A_MIN) &&
                  PD(r->A <= TP3_A_MAX, r->A, TP3_A_MAX) && PD(r->J >= TP3_J_MIN, r->J, TP3_J_MIN) && PD(r->J <= TP3_J_MAX, r->J, TP3_J_MAX) && PD(r->s0 < c->s1, r->s0, c->s1) &&
                  (i == 0 || PD(r->s0 > c->reg[i - 1].s0, r->s0, c->reg[i - 1].s0))))
                cg |= CG_FMT;
            if (!(PD1(isfinite(b->s0), b->s0) && PD1(isfinite(b->V), b->V) && PD1(isfinite(b->A), b->A) && PD1(isfinite(b->J), b->J))) cg |= CG_FMT;
            else if (!(b->V == 0.0 && b->A == 0.0 && b->J == 0.0 && b->s0 == 0.0) &&
                     !(PD(b->s0 == r->s0, b->s0, r->s0) && PD(b->V >= r->V, b->V, r->V) && PD(b->V <= TP3_V_MAX, b->V, TP3_V_MAX) && PD(b->A >= TP3_A_MIN, b->A, TP3_A_MIN) &&
                       PD(b->A <= r->A, b->A, r->A) && PD(b->J >= TP3_J_MIN, b->J, TP3_J_MIN) && PD(b->J <= r->J, b->J, r->J)))
                cg |= CG_FMT;
        }
    }
    if (WUT(!chk_bdeg_ok(q), "tp3_piece.bdeg: not (5 on a BLEND, 7 on a BLEND in the form of h7 or q7f, 0 on any other kind) (bdeg, kind)", (int64_t)q->bdeg, (int64_t)q->kind)) cg |= CG_FMT;   /* every kind, before the kind dispatch */
    if (WUT(q->kind != TP3_PIECE_LINE && q->kind != TP3_PIECE_BLEND && q->kind != TP3_PIECE_ARC && q->kind != TP3_PIECE_TAP, "q->kind is not LINE, BLEND, ARC or TAP (kind, TP3_PIECE_LINE)", (int64_t)q->kind, TP3_PIECE_LINE)) cg |= CG_KIND;   /* CHANGED line; (X-1): + ARC. TAP, REFUSED and any unknown kind stay refused; kind BLEND and kind ARC go to the certificates below */
    else if (q->kind == TP3_PIECE_LINE || q->kind == TP3_PIECE_TAP) {
        const tpn_geom *g = &q->geom; const double way = q->kind == TP3_PIECE_TAP ? 2.0 * g->L : g->L;     /* a tap is the line down and back */
        int ok = PU(g->type == TPN_LINE, (int64_t)g->type, TPN_LINE) && PD1(fin(g->L), g->L) && PD(g->L > 0.0, g->L, 0.0) && PD1(isfinite(q->u0), q->u0) &&
                 PD(q->u0 >= 0.0, q->u0, 0.0) && PD1(isfinite(q->feed), q->feed) && PD(q->feed >= 0.0, q->feed, 0.0) &&
                 PU(q->nmid >= 0, (int64_t)q->nmid, 0u) && PU(q->nmid <= TP3_PIECE_MIDS, (int64_t)q->nmid, TP3_PIECE_MIDS) &&
                 PU(q->stop_end >= 0 && q->stop_end <= 1 + (q->seg_end == 1), (int64_t)q->stop_end, 2u) && PU(q->seg_end == 0 || q->seg_end == 1, (int64_t)q->seg_end, 1u);
        for (i = 0; ok && i < TPN_NAX; i++) ok = PD1(fin(g->p0.v[i]), g->p0.v[i]) && PD1(fin(g->p1.v[i]), g->p1.v[i]) && PD1(fin(g->g.v[i]), g->g.v[i]);
        if (ok) ok = PD(q->u0 + len <= way * (1.0 + 1e-12) + 1e-12 + 4.0 * DBL_EPSILON * fabs(c->s1), q->u0 + len, way * (1.0 + 1e-12) + 1e-12 + 4.0 * DBL_EPSILON * fabs(c->s1));   /* the piece lies in its line */
        for (i = 0; ok && i < TPN_NAX; i++)                     /* r2: the rates reach the end pose, |p0 + g L - p1| (RT's GEOM_EPS form) */
            ok = PD(fabs(g->p0.v[i] + g->g.v[i] * g->L - g->p1.v[i]) <= 1e-9 + 1e-12 * fabs(g->p1.v[i]), fabs(g->p0.v[i] + g->g.v[i] * g->L - g->p1.v[i]), 1e-9 + 1e-12 * fabs(g->p1.v[i]));
        if (ok) {                                               /* F2: |g| = 1 over all axes, one degree as long as one millimetre: the way of a move (tp3planner.c, whole_way). On a thread and a tap in the group LinuxCNC's length counts (xyz, else uvw, else abc) */
            double nx = sqrt(g->g.v[0] * g->g.v[0] + g->g.v[1] * g->g.v[1] + g->g.v[2] * g->g.v[2]);
            double nu = sqrt(g->g.v[6] * g->g.v[6] + g->g.v[7] * g->g.v[7] + g->g.v[8] * g->g.v[8]);
            double na = sqrt(g->g.v[3] * g->g.v[3] + g->g.v[4] * g->g.v[4] + g->g.v[5] * g->g.v[5]);
            double n = nx * g->L > 1e-9 ? nx : (nu * g->L > 1e-9 ? nu : na);   /* LinuxCNC's own thresholds, on d = g L */
            if (q->kind == TP3_PIECE_LINE && q->sync == 0) n = sqrt(nx * nx + nu * nu + chk_turn * na * chk_turn * na);
            ok = PD(fabs(n - 1.0) <= 1e-9, fabs(n - 1.0), 1e-9);
        }
        if (ok && q->kind == TP3_PIECE_TAP) ok = PD(q->u0 == 0.0, q->u0, 0.0) && PD(len >= way * (1.0 - 1e-12) - 1e-12 - 4.0 * DBL_EPSILON * fabs(c->s1), len, way) && PU(q->sync == TP3_SYNC_POSITION, (int64_t)q->sync, TP3_SYNC_POSITION) && PU(q->stop_end == 1 && q->seg_end == 1, (int64_t)q->stop_end, 1u) && PU(q->nmid == 0, (int64_t)q->nmid, 0u) && PU(c->nreg == 1, (int64_t)c->nreg, 1u) && PD(q->feed > 0.0, q->feed, 0.0);
        if (!ok) cg |= CG_GEOM;     /* whole, down and back, a stop at both ends */
    } else if (q->kind == TP3_PIECE_ARC) {                      /* (X-1): the arc's geometry block (section 4.2), then its bounds for the certificates below */
        if (!chk_arc_geom_ok(c, len)) cg |= CG_GEOM;
        else chk_arc_bounds(&q->geom, gG, gG1, gG2);
    } else {                                                    /* / r2a B3: a BLEND is WHOLE only (tp3planner.c:958 emits no other): u0 == 0 and len = H */
        const tpn_blend *bl = &q->blend;
        const int mids = run_here(q) ? TP3_PIECE_MIDS : 0;      /* moves may end inside a piece of a run of short lines, at their marks (as tp3_piece_validate) */
        int ok = PD1(fin(bl->H), bl->H) && PD(bl->H > 0.0, bl->H, 0.0) && (TP3CHK_MUT == 81 || (PD(q->u0 == 0.0, q->u0, 0.0) &&
                 PD(fabs(len - bl->H) <= 1e-12 * bl->H + 1e-12 + 4.0 * DBL_EPSILON * fabs(c->s1), fabs(len - bl->H), 1e-12 * bl->H + 1e-12 + 4.0 * DBL_EPSILON * fabs(c->s1)))) &&
                 PU(q->nmid >= 0 && q->nmid <= mids, (int64_t)q->nmid, mids) && PU(q->stop_end >= 0 && q->stop_end <= 1 + (q->seg_end == 1), (int64_t)q->stop_end, 2u) &&
                 PU(q->seg_end == 0 || q->seg_end == 1, (int64_t)q->seg_end, 1u) && PD1(isfinite(q->feed), q->feed) && PD(q->feed >= 0.0, q->feed, 0.0);
        for (i = 0; ok && i < q->nmid; i++) { const double lo = i ? q->mid_s[i - 1] : c->s0; ok = PD(q->mid_s[i] > lo && q->mid_s[i] < c->s1, q->mid_s[i], lo); }
        for (i = 0; ok && i < TP3_BLEND_ROWS; i++) { int a; for (a = 0; ok && a < TPN_NAX; a++) ok = PD1(fin(bl->c[i][a]) && (i < 6 || q->bdeg != TP3_BDEG_QUINTIC || (bl->c[i][a] == 0.0 && !signbit(bl->c[i][a]))), bl->c[i][a]); }   /* rows 6, 7 of a quintic: literal +0.0 */
        if (!ok) cg |= CG_GEOM;
    }
    if (WU1(!have_lim, have_lim)) cg |= CG_CFG;
    if (!(cg & (CG_KIND | CG_GEOM | CG_FMT)) && have_lim) {
        double sp[TPN_NAX], st[TPN_NAX], sk[TPN_NAX], ep[TPN_NAX], et[TPN_NAX], ek[TPN_NAX], sl = chk_sigma_slack(c->s0, c->s1);
        double ulp_s = 4.0 * DBL_EPSILON * fabs(c->s0);
        /* the blend's own curvature scale (cmax / H^2) is computed in the shared judge (tp3chk_eval.h) */
        chk_chunk_state(c, 0, sp, st, sk);
        chk_chunk_state(c, 1, ep, et, ek);
        /*  (the checker had no chunk join): the pose, the tangent and the end curvature of a blend at its own two ends, the pose / tangent / iseq join to the kept predecessor of this RT epoch,
         * the first chunk of an epoch against the start of its intake record (r2a B3; online only) */
        chk_jend jpk; chk_jres jr; unsigned jm;                 /* the ONE judge (tp3chk_eval.h chk_join_check), the same code the producer's fence calls; the diagnostics below replay its first failing words at their own sites */
        const kchunk_t *pk = k_newest();                        /* the newest sealed chunk, the trailing record included */
        if (pk) {
            memcpy(jpk.endp, pk->endp, sizeof jpk.endp); memcpy(jpk.endt, pk->endt, sizeof jpk.endt); memcpy(jpk.endk, pk->endk, sizeof jpk.endk);
            jpk.kscale = pk->kscale; jpk.iseq = pk->iseq; jpk.kind = pk->kind; jpk.stop_end = pk->stop_end; jpk.seg_end = pk->seg_end; jpk.nmid = pk->nmid;
        }
        jm = chk_join_check(pk ? &jpk : 0, c, sp, st, sk, ep, ek, io_succ_arc, &jr);
        if (jm & CHK_J_BLEND) cg |= CG_GEOM;
        for (i = 0; TP3CHK_MUT != 95 && q->kind == TP3_PIECE_BLEND && i < TPN_NAX; i++) {
            if (jr.bcode[i] == 1) why_d1(__LINE__, "not isfinite(tolk)", jr.bl_l[i]); else if (jr.bcode[i] == 2) why_d(__LINE__, "not fabs(sk[i] - want) <= tolk", jr.bl_l[i], jr.bl_r[i]); else if (jr.bcode[i] == 3) why_d(__LINE__, "not fabs(ek[i]) <= tolk", jr.bl_l[i], jr.bl_r[i]);
        }
        if (pk) {
            if (jr.pos_i >= 0) { cg |= CG_GEOM; why_d(__LINE__, "not fabs(pk->endp[i] - sp[i]) <= 1e-9 + 1e-12 * fabs(pk->endp[i]) + ulp_s", jr.pos_l, jr.pos_r); }
            if (jr.tan_i >= 0) { cg |= CG_GEOM; why_d(__LINE__, "not fabs(pk->endt[i] - st[i]) <= 1e-9 + ulp_s * (fabs(pk->endk[i]) + fabs(sk[i]))", jr.tan_l, jr.tan_r); }
            if (jr.curv_i >= 0) { cg |= CG_GEOM; why_d(__LINE__, "not fabs(pk->endk[i] - sk[i]) <= tolj", jr.curv_l, jr.curv_r); }
            if (jm & CHK_J_GAP) { cg |= CG_GAP; (void)WUT(1, "!iok: the iseq join to the kept chunk, RT's rule (iseq, RT's last_iseq)", q->iseq, jr.last); }
        } else if (q->kind == TP3_PIECE_BLEND) {
            cg |= CG_GEOM;                                      /* a blend joins two moves: it cannot open an RT epoch */
            why_0(__LINE__, "kind BLEND with no kept chunk (nk == 0): a blend cannot open an RT epoch");
        } else if (have_first_start) {
            for (i = 0; i < TPN_NAX; i++)
                if (!PD(fabs(first_start[i] - sp[i]) <= 1e-9 + 1e-12 * fabs(first_start[i]) + ulp_s, fabs(first_start[i] - sp[i]), 1e-9 + 1e-12 * fabs(first_start[i]) + ulp_s)) { cg |= CG_GEOM; break; }
        }
        for (i = 0; i < TPN_NAX; i++) chk_axis(lim[i], lim[TPN_NAX + i], lim[2 * TPN_NAX + i], ptype, T, &av[i], &aa[i], &aj[i]);
        if (chunk_way(c->seq) != 0.0) {                         /* tp3_frame.h: up to here as it came; against the cells in the numbers kept */
            if (WUT(!online, "a path that goes on beyond the first frame is judged online only (seq, frame)", c->seq, chunk_frame())) cg |= CG_FMT;
            low = *c;
            tp3_chunk_lower(&low, chunk_way(c->seq));
            c = &low;
        }
        if (cell_sec_set && chunk_sec(c->seq) == cell_sec && ncell > 0u && chk_cells_cover(cells[0].s0, cells[ncell - 1u].s1, c->s0, c->s1)) covered = 1;   /* v28: never against another section's cells */
        chk_rcur = 0.0; chk_slide = 1.0; chk_rgrp_cur = -1;
        if (online) {                                           /* the feed word against the PROGRAM'S (the authenticated intake records of the moves under the piece), and R from the PUBLISHED words; no bound, no seal */
            const tpn_geom *g = &q->geom;
            const double turn = q->sync ? 1.0 : chk_turn;       /* a thread, a tap and a move with a feed per revolution keep the length LinuxCNC counts */
            static const double none[3] = { HUGE_VAL, HUGE_VAL, HUGE_VAL };
            tp3_rp_caps k = { 0.0, 0.0, 1.0 };
            double r[TPN_NAX];
            chk_poly pl;
            int rrc;
            for (i = TP3_RP_GRP_ABC; i >= TP3_RP_GRP_XYZ; i--) if (io_own[i] < HUGE_VAL) chk_rgrp_cur = i;
            if (q->kind == TP3_PIECE_BLEND) {
                chk_poly_of(q, &pl);
                rrc = tp3_rprime_caps(pl.c, pl.deg, pl.H, 0, io_F, turn, q->feed, &k);
            } else {
                memcpy(r, g->g.v, sizeof r);
                if (q->kind == TP3_PIECE_ARC) r[0] = tp3_rprime_arc_rate(g->angle, g->radius, g->spiral, g->rHelix.x, g->rHelix.y, g->rHelix.z, g->L);
                rrc = tp3_rprime_caps(0, 0, 0.0, r, q->kind == TP3_PIECE_ARC ? io_own : none, turn, q->feed, &k);        /* a line: io_ask says it */
            }
            if (chk_rgrp_cur < 0) rrc = TP3_RP_BAD_INPUT;
            if (WUT(rrc != TP3_RP_OK, "the piece's |r'| enclosure is unusable (words: feed group, bound code; group 9 = no authenticated intake record): it cannot seal without it", (uint64_t)(chk_rgrp_cur < 0 ? 9 : chk_rgrp_cur), (uint64_t)rrc)) cg |= CG_GEOM;
            else {
                if (WDT(!(q->feed <= fmin(k.word, io_ask) * (1.0 + 1e-6)), "the feed word of the piece is above the program's feed (feed word, highest allowed)", q->feed, fmin(k.word, io_ask))) cg |= CG_GEOM;     /* a millionth: moves of one circle whose feeds the planner takes as one (TP3_CAP_JOIN) */
                chk_rcur = k.R; chk_slide = k.slide;
            }
        }
        const int nc0 = covered ? near_cell(c->s0) : 0; const double nc_s = c->s1 + near_reach();      /* the cells and edges below run from nc0 to the last one that starts at or below nc_s */
        if (q->kind == TP3_PIECE_LINE || q->kind == TP3_PIECE_ARC || q->kind == TP3_PIECE_TAP) {   /* + TAP; an ARC is certified like a line, with its own bounds G, G1, G2 (CERT_GEO) */
#define CERT_GEO(Vv, Av, Jv) (q->kind == TP3_PIECE_ARC ? cert_arcb((Vv), (Av), (Jv), gG, gG1, gG2, av, aa, aj) : cert_one((Vv), (Av), (Jv), q->geom.g.v, av, aa, aj))
            for (i = 0; i < c->nreg; i++) {                      /* the regions, both bands */
                if (!CERT_GEO(c->reg[i].V, c->reg[i].A, c->reg[i].J)) cg |= CG_CERT;
                if (c->reg2[i].V > 0.0 && !CERT_GEO(c->reg2[i].V, c->reg2[i].A, c->reg2[i].J)) cg |= CG_CERT;
            }
            for (i = nc0; covered && i < (int)ncell && cells[i].s0 <= nc_s; i++)         /* the sealed cells covering the chunk, with its true |g_i|; r3 ( 4): overlap within X1's lookup tolerance, inclusive */
                if (ovl_ok(cells[i].s0, cells[i].s1, c->s0, c->s1) && !CERT_GEO(cells[i].V, cells[i].A, cells[i].J)) cg |= CG_CERT;
            for (i = nc0 > 0 ? nc0 : (TP3CHK_MUT == 126 ? 0 : -1); TP3CHK_MUT != 125 && covered && i < (TP3CHK_MUT == 106 ? (int)ncell - 1 : (int)ncell) && (i < 0 || cells[i].s0 <= nc_s); i++) {   /* window cover (125 = off); R-1: edge i between cells i and i + 1, i = -1 the table start (126: not), i = ncell - 1 the table end (106: not), one cell alone */
                double se = i < 0 ? cells[0].s0 : cells[i].s1, we = win_w(se), Vm, Am, Jm;
                if (!chk_win_meets(se, we, c->s0, c->s1)) continue;
                win_lim_edge(i, &Vm, &Am, &Jm);
                if (!CERT_GEO(Vm, Am, Jm)) cg |= CG_CERT;
            }
#undef CERT_GEO
        } else {                                                /* the blend's regions (both bands) and every cell over it, against the checker's own enclosure; sigma = s - s0 (u0 = 0) */
            chk_poly pl;
            chk_poly_of(q, &pl);
            for (i = 0; i < c->nreg; i++) {
                double sa = c->reg[i].s0 - c->s0 - sl, sb = (i + 1 < c->nreg ? c->reg[i + 1].s0 : c->s1) - c->s0 + sl;
                if (!blend_dem(&pl, sa, sb, c->reg[i].V, c->reg[i].A, c->reg[i].J, av, aa, aj)) cg |= CG_CERT;
                if (TP3CHK_MUT != 73 && c->reg2[i].V > 0.0 && !blend_dem(&pl, sa, sb, c->reg2[i].V, c->reg2[i].A, c->reg2[i].J, av, aa, aj)) cg |= CG_CERT;
            }
            for (i = nc0; covered && i < (int)ncell && cells[i].s0 <= nc_s; i++)
                if (ovl_ok(cells[i].s0, cells[i].s1, c->s0, c->s1)) {
                    double lo = cells[i].s0 > c->s0 ? cells[i].s0 : c->s0, hi = cells[i].s1 < c->s1 ? cells[i].s1 : c->s1;
                    if (!blend_dem(&pl, lo - c->s0 - sl, hi - c->s0 + sl, cells[i].V, cells[i].A, cells[i].J, av, aa, aj)) cg |= CG_CERT;
                }
            for (i = nc0 > 0 ? nc0 : (TP3CHK_MUT == 127 ? 0 : -1); TP3CHK_MUT != 129 && covered && i < (TP3CHK_MUT == 124 ? (int)ncell - 1 : (int)ncell) && (i < 0 || cells[i].s0 <= nc_s); i++) {   /* window cover (blend; 129 = off, 127 = no table start, 124 = no table end) */
                double se = i < 0 ? cells[0].s0 : cells[i].s1, we = win_w(se), Vm, Am, Jm, lo, hi;
                if (!chk_win_meets(se, we, c->s0, c->s1)) continue;
                win_lim_edge(i, &Vm, &Am, &Jm);
                lo = se - we > c->s0 ? se - we : c->s0;
                hi = se + we < c->s1 ? se + we : c->s1;
                if (!blend_dem(&pl, lo - c->s0 - sl, hi - c->s0 + sl, Vm, Am, Jm, av, aa, aj)) cg |= CG_CERT;
            }
        }
    }
    cg = cg_keep(cg);
    *cgo = cg;
    if (!cg && !covered) return RV_WAIT;                         /* no step can play on an uncertified chunk: it waits for its cells */
    if (cg) return RV_REFUSE;
    *out = *came;
    out->cfg_id = lim_cfg;
    out->ldig = lim_L;
    out->cserial = ++ck_serial;
    out->checksum = chunk_sum(out);
    return RV_SEAL;
}

/* ================================================================================================ online */
static int map_seg(int comp, int key, unsigned long size, int which, void **p, int *id)
{
    *id = rtapi_shmem_new(key, comp, size);
    if (*id < 0 || rtapi_shmem_getptr(*id, p) < 0) return -1;
    (void)which;
    return 0;
}

static int hdr_ok(const void *p, unsigned long size, int which)
{
    const tp3_seg_hdr *h = (const tp3_seg_hdr *)p;
    return h->magic == TP3_SHM_MAGIC && h->version == TP3_SHM_VERSION && h->size == size && h->which == (uint32_t)which;
}

static int snap_read(uint64_t *w)                               /* RT's snapshot, a seqlock read: w15 (acquire), the body, a fence, w0 */
{
    uint64_t e, s0;
    unsigned k;
    e = atomic_load_explicit(&ss->snap.w[TP3_SN_SEQ2], memory_order_acquire);
    for (k = 0; k < 15u; k++) w[k] = atomic_load_explicit(&ss->snap.w[k], memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    s0 = atomic_load_explicit(&ss->snap.w[TP3_SN_SEQ], memory_order_relaxed);
    w[15] = e;
    if (e == 0u && s0 == 0u && w[0] == 0u) return -1;           /* all 0 (empty before RT's first write, or a failed read after it) */
    return s0 == e && w[0] == e;
}

static int snap_get(uint64_t *w, long long t0, long long *sns)   /* 1 = a consistent read (*sns = its start); 0 = the cycle is skipped (empty or exhausted) */
{
    uint32_t tries = 0, plant = 0;
    long long a, now;
    int r;
    for (;;) {
        a = now_ns();
        r = snap_read(w);
        if (r == 1) break;
        if (r < 0 && !snap_seen) { n_snap_empty++; return 0; }   /* RT has not written yet: no torn read, no retry */
        do now = now_ns(); while (now - a < CHK_SNAP_PAUSE_NS && now - t0 < CHK_SNAP_LIM_NS);
        if (now - t0 >= CHK_SNAP_LIM_NS) { snap_note(t0, now - t0, tries, plant, 1); return 0; }   /* EXHAUSTED: a counted, visible skip */
        tries++;
    }
    *sns = a;
    snap_seen = 1;
    if (tries) snap_note(t0, now_ns() - t0, tries, plant, 0);
    return 1;
}

/* v10 ( STEP 4, map M5): the checker's map pair on its own Seg-C consumer line, a seqlock (vmap_seq odd while written; the checker is its only writer):
 * vmap_c = the Seg-C eseq c (idx + 1) of the entry just sealed, vmap_v = Seg-V prod after its seal. Every sealed entry has a Seg-C eseq <= vmap_c; a refused or discarded
 * entry is never sealed, so it never advances vmap_v. Not called for a refusal, a discard, a WAIT or a failed seal; the verdicts are unchanged. O(1): 2 relaxed loads of its own words, 4 stores (the last a release), 1 release fence */
static void vmap_put(uint64_t c)
{
    uint64_t q = atomic_load_explicit(&sc->steps.vmap_seq, memory_order_relaxed) & ~1ull, v = atomic_load_explicit(&sv->steps.prod, memory_order_relaxed);   /* even: a left-over odd value never inverts the parity */
    atomic_store_explicit(&sc->steps.vmap_seq, q + 1u, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    atomic_store_explicit(&sc->steps.vmap_c, c, memory_order_relaxed);
    atomic_store_explicit(&sc->steps.vmap_v, v, memory_order_relaxed);
    atomic_store_explicit(&sc->steps.vmap_seq, q + 2u, memory_order_release);
}

/* write one sealed step into Seg-V at prod: W0 = W12 = position + 1, W11 recomputed (the checker's FNV), w0 first, the release fence, the body, W11, W12, prod */
/* ONE coherent generation for every Seg-V seal. RT stores its generation-flux word (Seg-I, odd while it flushes its stream generation, even after the ack) and rt_sec_w (odd while an epoch change or a section change is under
 * way); the checker samples the flux word around the snapshot of each cycle (gen_seen) and, IMMEDIATELY BEFORE a release store into Seg-V (chunk prod, cell cprod, step prod), requires: the flux word still equals the sampled even value, rt_sec_w
 * is even, RT's epoch is still the one the record was judged under (ck_epoch) and, for a cell or a step, RT's stream epoch xe is still xe_cur. Otherwise nothing is released and the item is judged again in the next pass (counted, never a refusal:
 * a refusal of an old generation would be ignored by RT anyway, tp3_x3.c judge word). RT consumers keep their own generation checks (executor chunk epoch discard, X1 cell / entry epoch gate): a flush that starts after the revalidation can
 * only leave a record they reject */
static uint64_t gen_seen, n_gen_wait, n_gen_defer;
static void gen_defer_note(void) { n_gen_defer++; }              /* do_entry's retry count (it is defined before this counter) */
static inline uint64_t gen_w_now(void) { return __atomic_load_n(&si->reserved_od287[TP3_SEGI_GENW], __ATOMIC_ACQUIRE); }
static int gen_still(int need_xe)
{
    if ((gen_seen & 1u) || gen_w_now() != gen_seen) return 0;
    if (atomic_load_explicit(&si->rt_sec_w, memory_order_acquire) & 1u) return 0;
    if (atomic_load_explicit(&si->rt_epoch, memory_order_acquire) != ck_epoch) return 0;
    if (need_xe && atomic_load_explicit(&ss->snap.w[TP3_SN_XE], memory_order_acquire) != xe_cur) return 0;
    return 1;
}

static int seal_step(const uint64_t *W, uint64_t *w11_out, unsigned ordinal)
{
    uint64_t p = atomic_load_explicit(&sv->steps.prod, memory_order_relaxed), cns = atomic_load_explicit(&sv->steps.cons, memory_order_acquire), h = CHK_FNV0, w0;
    uint32_t n1 = (uint32_t)(W[5] >> 32), n2 = (uint32_t)(W[6] & 0xFFFFFFFFull), k;
    volatile uint64_t *s;
    if (p - cns >= TP3_X1_RING) return -1;
    s = (volatile uint64_t *)&sv->steps.slot[p % TP3_X1_RING].w[0];
    w0 = p + 1u;
    h = chk_ent_hash(W, w0);                                    /* v15: the sealed copy's hash over header, record (HEAD), pieces and identity words */
    const uint64_t expected_hash = h;
    s[0] = w0;
    atomic_thread_fence(memory_order_release);
    for (k = 1; k <= 10u; k++) s[k] = W[k];
    if (W[5] & TP3_X1_F_HEAD) for (k = 0; k < TP3_X1_PRECW; k++) s[TP3_X1_STEPW + k] = W[TP3_X1_STEPW + k];   /* v15: the record (do_entry refused a HEAD with n1 != 0) */
    else for (k = 0; k < 2u * n1; k++) s[TP3_X1_STEPW + k] = W[TP3_X1_STEPW + k];
    for (k = 0; k < 2u * n2; k++) s[TP3_X1_STOPW + k] = W[TP3_X1_STOPW + k];
    s[TP3_X1_W_CFG] = W[TP3_X1_W_CFG];
    s[TP3_X1_W_JOB] = W[TP3_X1_W_JOB];
    s[TP3_X1_W_PUB] = W[TP3_X1_W_PUB];
    s[11] = h;
    s[12] = w0;
    if (!gen_still(1)) { n_gen_defer++; return -2; }           /* the generation moved since the entry was judged: nothing is released (-2: the caller retires the entry as an old-generation record; do_entry already committed its chain state and the HEAD pin, so it is never judged again) */
    disposition_verdict(ordinal, J_SEALED, w0, expected_hash);
    atomic_store_explicit(&sv->steps.prod, p + 1u, memory_order_release);
    *w11_out = s[11];
    return (int)(p & 0x7fffffff);
}

static void stamp_write(uint64_t snap_ns, const uint64_t *sn)
{
    uint64_t w[16], g0 = sn[TP3_SN_GOLD], g1 = sn[TP3_SN_GNEW], g, d = CHK_FNV0, h = CHK_FNV0;
    uint64_t sid = sn[TP3_SN_SID], prev = g0, prev_sid = sid;
    unsigned k, j = 0u, nj = 0u;
    _Atomic uint64_t *s = sv->stamp.w;
    if (g1 < g0 || g1 - g0 >= 128u) { n_stamp_skip++; return; }
    for (k = 0; k < TP3_SN_JOINS; k++) {
        uint64_t gg = sn[TP3_SN_JOIN0 + 2u*k], ssid = sn[TP3_SN_JOIN0 + 2u*k + 1u];
        if (!gg && !ssid) continue;
        if (k != nj || gg <= prev || gg > g1 || ssid <= prev_sid) { n_stamp_skip++; return; }
        prev = gg; prev_sid = ssid; nj++;
    }
    for (g = g0; g <= g1; g++) {                                /* every resident checkpoint: sealed by this checker, under the current limit block (re-validation) */
        if (j < nj && g == sn[TP3_SN_JOIN0 + 2u*j]) {
            sid = sn[TP3_SN_JOIN0 + 2u*j + 1u];
            j++;
        }
        const srec_t *r = sealed_record(sn[TP3_SN_XE], sid, g);
        if (!r || r->cfg != lim_cfg || r->L != lim_L) { n_stamp_skip++; return; }
        d = chk_hw(d, r->w11);
    }
    memset(w, 0, sizeof w);
    w[TP3_ST_SEQ] = ++st_seq;
    w[TP3_ST_EPOCH] = sn[TP3_SN_XE];
    w[TP3_ST_CFG] = lim_cfg;
    w[TP3_ST_L] = lim_L;
    w[TP3_ST_GFIRST] = g0;
    w[TP3_ST_GLAST] = g1;
    w[TP3_ST_SERIAL] = ++st_serial;
    w[TP3_ST_D] = d;
    w[TP3_ST_SNAP_NS] = snap_ns;
    w[TP3_ST_PUB_NS] = (uint64_t)now_ns();
    w[TP3_ST_SNAP_TICK] = sn[TP3_SN_TICK];                      /* the tick of the very snapshot judged above (a consistent seqlock read), echoed as is; no judge rule reads it */
    w[TP3_ST_SID] = sn[TP3_SN_SID];
    for (k = 1; k <= 7u; k++) h = chk_hw(h, w[k]);
    h = chk_hw(h, w[TP3_ST_SNAP_NS]);
    h = chk_hw(h, w[TP3_ST_PUB_NS]);
    h = chk_hw(h, w[TP3_ST_SNAP_TICK]);                         /* last in the hash, so the earlier words hash as before */
    h = chk_hw(h, w[TP3_ST_SID]);
    w[TP3_ST_HASH] = h;
    w[TP3_ST_SEQ2] = w[TP3_ST_SEQ];
    atomic_store_explicit(&s[TP3_ST_SEQ], w[TP3_ST_SEQ], memory_order_relaxed);   /* the seqlock write: W0, fence, W1 .. W14, fence, W15 */
    atomic_thread_fence(memory_order_release);
    for (k = 1; k < 15u; k++) atomic_store_explicit(&s[k], w[k], memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    atomic_store_explicit(&s[TP3_ST_SEQ2], w[TP3_ST_SEQ2], memory_order_relaxed);
    n_stamp++;
    if (xe_valid && w[TP3_ST_EPOCH] == xe_cur) {                /* the per-epoch stamp receipt (the words as written, after any test hook) */
        if (ep_st_n == 0u) { ep_st_first = w[TP3_ST_SERIAL]; ep_st_fh = w[TP3_ST_HASH]; }
        ep_st_last = w[TP3_ST_SERIAL];
        ep_st_lh = w[TP3_ST_HASH];
        ep_st_n++;
    } else {
        n_st_foreign++;
    }
    st_raw = 1; st_raw_w8 = w[TP3_ST_SNAP_NS]; st_raw_w9 = w[TP3_ST_PUB_NS]; st_raw_w10 = w[TP3_ST_D];   /* the words hashed into h (tp3chk.c stamp hash), exported for an independent recomputation */
    vlog(RK_STAMP, RV_SEAL, w[1], sn[TP3_SN_SID], g1, 0, 0, 0, w[TP3_ST_SERIAL], g0, 0, 0, 0, h, w[TP3_ST_SNAP_TICK]);   /* word 12 = the stamp's snapshot tick (was 0): with word 2 xe, 3 sid, 6 serial, 11 hash, 14 cfg the exact per-stamp receipt, retained for every serial */
    st_raw = 0;
}

/* Only disposition_poll can acknowledge the complete, acquired C extent.
 * The Q_ISSUE receipt and an equal-looking cursor alone grant nothing. */
static int first_frozen(void)
{
    const uint64_t *j = disposition;
    if (!xe_valid || j[A_XE] != xe_cur || j[A_PHASE] != J_TRACKING ||
        j[J_PIN] != 1 || j[J_DECISION] != D_OPEN || !full_freeze_seq ||
        full_freeze_seq != j[J_REQUEST] || j[0] >= UINT64_MAX - 1u ||
        atomic_load_explicit(ss->disposition.w, memory_order_acquire) != j[0] ||
        atomic_load_explicit(sc->request.w, memory_order_acquire) != full_freeze_seq ||
        atomic_load_explicit(&sc->steps.prod, memory_order_acquire) != j[A_END]) return 0;
    /* RT need not publish OPEN. Its previous, already drained receipt
     * can still occupy D when this key first becomes transferable. */
    uint64_t sn[16], d[32];
    if (snap_read(sn) != 1 || sn[TP3_SN_XE] != j[A_XE]) return 0;
    int ds = tp3_attempt_read(ss->decision.w, d, 32);
    if (ds != 1) return ds == 0 && !released_decision_seq;
    if (tp3_attempt_same(j, d)) return d[A_PHASE] == D_OPEN && !d[D_DRAIN];
    return d[0] == released_decision_seq;
}

static uint64_t W[TP3_X1_SLOTW];        /* the copy of the candidate step in hand */

static int cells_pending(void)                                  /* candidate cells published and not yet consumed (read AFTER the step ring's prod load for an entry: C-1) */
{
    const uint64_t p = atomic_load_explicit(&sc->cells.cprod, memory_order_acquire), n = atomic_load_explicit(&sc->cells.ccons, memory_order_relaxed); return p != n && cell_door != n + 1u;
}

/* A historical checkpoint remains conservative while the checker transfers
 * candidates. Every candidate after ccons can still seal once. A private
 * swap has already left ccons and is counted separately until transferred. */
static void seal_checkpoint(void)
{
    uint64_t q = atomic_load_explicit(&ss->x4.seals.seq, memory_order_relaxed);
    unsigned deferred = 0;
    if ((q & 1u) || q >= ~0ull - 1u) {
        atomic_store_explicit(&ss->x4.seals.seq, ~0ull, memory_order_release);
        return;
    }
    atomic_store_explicit(&ss->x4.seals.seq, q + 1u, memory_order_relaxed);
    atomic_thread_fence(memory_order_release);
    atomic_store_explicit(&ss->x4.seals.xe, xe_cur, memory_order_relaxed);
    atomic_store_explicit(&ss->x4.seals.ccons, atomic_load_explicit(&sc->steps.cons, memory_order_relaxed), memory_order_relaxed);
    atomic_store_explicit(&ss->x4.seals.vprod, atomic_load_explicit(&sv->steps.prod, memory_order_relaxed), memory_order_relaxed);
    atomic_store_explicit(&ss->x4.seals.deferred, deferred, memory_order_relaxed);
    if (abandon_seen && !deferred &&
        atomic_load_explicit(&sc->steps.cons, memory_order_relaxed) >= abandon_end)
        atomic_store_explicit(&ss->x4.seals.drained_sid, abandon_seen, memory_order_release);
    atomic_store_explicit(&ss->x4.seals.seq, q + 2u, memory_order_release);
}

/* the commit of a staged online SEAL (see ent_stg): called by steps_online only after seal_step released the entry */
static void ent_commit(const uint64_t *W, uint64_t idx)
{
    const uint32_t flags = tp3_x1_flags(W[5]), n1 = (uint32_t)(W[5] >> 32), n2 = (uint32_t)(W[6] & 0xFFFFFFFFull);
    if (!ent_stg.valid) return;
    ent_stg.valid = 0;
    ent_seen = 1;                                               /* rule (F): the freeze at the first judged entry, now that it is sealed */
    if (ent_stg.head) {
        n_internal_incomplete += ent_stg.took;                  /* both chain slots were in use: the one taken over was counted at staging, added now, as before */
        last_sid = ent_stg.sid;
    }
    *ent_stg.slot = ent_stg.tmp;
    vlog(RK_STEP, RV_SEAL, W[1], ent_stg.sid, W[3], ent_stg.sm, ent_stg.pm, ent_stg.cg, 0, idx, ent_stg.dx, ent_stg.dv, ent_stg.da, W[11], flags | ((uint64_t)n1 << 16) | ((uint64_t)n2 << 32));
    n_st_seal++;
    if (ent_stg.covj) n_st_cov++;
    if (wait_idx == idx) wait_idx = ~0ull;
    if (ent_stg.land) stream_closed = 1;
}

static int steps_online(const uint64_t *sn)                   /* 1 = cut by the portion (an entry is left), 0 = ran to its own end */
{
    unsigned n;
    double hor = cur_horizon();                                 /* v28: a sealed chunk of an earlier section never covers this section's s */
    if (!st_closed() && wait_idx != ~0ull) {                          /* an entry waits at the table end and the producer has not flagged the last cell: a LAND entry already PUBLISHED ahead in the ring (same stream epoch) is the stream's end, no further cell can come */
        uint64_t q, i0 = atomic_load_explicit(&sc->steps.cons, memory_order_relaxed), p0 = atomic_load_explicit(&sc->steps.prod, memory_order_acquire);
        for (q = i0; q < p0 && q < i0 + TP3_X1_RING; q++) {
            const volatile uint64_t *s2 = (const volatile uint64_t *)&sc->steps.slot[q % TP3_X1_RING].w[0];
            if (!open_seen && s2[1] == xe_cur && ((s2[5] & 0xFFFFFFFFull) & (TP3_X1_F_LAND | TP3_X1_F_OPEN)) == TP3_X1_F_LAND) {   /* raw LAND ahead gives an open job no closure */ if (!cells_pending()) stream_closed = 1; break; }   /* closed only when no cell published before the LAND is still unconsumed (the producer puts every cell before the LAND; cells_pending is read after the step ring's acquire load); a cell consumed after the close is refused */
        }
    }
    if (cells_pending()) return 0;                                      /* the producer publishes the cells of a stream before its entries: the entries wait for every cell (a HEAD without its cells would be refused NOTABLE) */
    for (n = 0; n < TP3_X1_RING; n++) {
        uint64_t idx = atomic_load_explicit(&sc->steps.cons, memory_order_relaxed), p = atomic_load_explicit(&sc->steps.prod, memory_order_acquire), w11 = 0;
        const volatile uint64_t *s;
        uint32_t n1, n2, k;
        int v, pos, bodyok = 1;
        if (idx == p) break;
        if (n > 0u && pass_over()) return 1;
        if (TP3CHK_MUT != 123 && cells_pending()) break;         /* C-1 clause 24: an entry is judged only when every cell published before it was consumed (mutant 123: the single read at the top only) */
        if (atomic_load_explicit(&sv->steps.prod, memory_order_relaxed) - atomic_load_explicit(&sv->steps.cons, memory_order_acquire) >= TP3_X1_RING) break;
        s = (const volatile uint64_t *)&sc->steps.slot[idx % TP3_X1_RING].w[0];
        W[0] = s[0];
        atomic_thread_fence(memory_order_acquire);
        for (k = 1; k < TP3_X1_HDRW; k++) W[k] = s[k];
        n1 = (uint32_t)(W[5] >> 32);
        n2 = (uint32_t)(W[6] & 0xFFFFFFFFull);
        if (n1 <= TP3_X1_CAP1 && n2 <= TP3_X1_CAP2) {
            if (W[5] & TP3_X1_F_HEAD) for (k = 0; k < TP3_X1_PRECW; k++) W[TP3_X1_STEPW + k] = s[TP3_X1_STEPW + k];   /* v15: a HEAD's record (a HEAD with n1 != 0 is CG_FMT) */
            else for (k = 0; k < 2u * n1; k++) W[TP3_X1_STEPW + k] = s[TP3_X1_STEPW + k];
            for (k = 0; k < 2u * n2; k++) W[TP3_X1_STOPW + k] = s[TP3_X1_STOPW + k];
            W[TP3_X1_W_CFG] = s[TP3_X1_W_CFG];                  /* v15: the identity words */
            W[TP3_X1_W_JOB] = s[TP3_X1_W_JOB];
            W[TP3_X1_W_PUB] = s[TP3_X1_W_PUB];
        } else {
            bodyok = 0;
        }
        atomic_thread_fence(memory_order_acquire);
        if (s[0] != W[0] || s[12] != W[12]) break;               /* the producer is still writing (it never rewrites a published slot): retry */
        unsigned ordinal = issued_ordinal(idx, W);
        if (bodyok && ordinal == 1 && W[1] == xe_cur &&
            !first_vetoed() && !first_frozen()) break;
        if (!gen_still(1)) { n_gen_defer++; break; }            /* the tuple (RT epoch, stream xe, flux) is validated BEFORE the slot is taken or any judgment state moves; an unproven transition retries (nothing consumed) */
        seal_room = record_room(W, sn);
        const uint32_t f0 = fr_n;
        v = do_entry(W, idx, hor, bodyok);
        if (fr_n != f0) hor = cur_horizon();                    /* tp3_frame.h: the entries behind it in this pass are judged in the new frame, with its horizon */
        if (v == RV_WAIT) break;                                /* it and the entries after it are held */
        if (v == RV_REFUSE || v == RV_DISCARD)
            disposition_verdict(v == RV_REFUSE && W[1] == disposition[A_XE] ?
                                cut_ordinal(idx) : ordinal,
                                v == RV_REFUSE ? J_REFUSE : J_DISCARD, 0, 0);
        if ((W[5] & TP3_X1_F_HEAD) && W[2] != disposition[A_SID] && v != RV_SEAL) x4_pin_release(W[2]);           /* final verdict only; WAIT retains the publication pin; a staged seal releases it after its release below */
        if (v == RV_SEAL) {
            pos = seal_step(W, &w11, ordinal);
            if (pos == -2) {                                    /* (was: , a RV_DISCARD after the chain had been committed and RV_SEAL logged): the tuple moved between the judgment and the release; the staged seal is dropped (chain, last_sid, log, counters, pin untouched) and the entry stays in Seg-C: the next pass judges it again (a record of the old generation is then retired by the identity-corroborated path in do_entry) */
                ent_stg.valid = 0;
                break;
            }
            if (pos < 0) { ent_stg.valid = 0; break; }
            ent_commit(W, idx);                                 /* released under the revalidated tuple; NOW the chain, last_sid, the SEAL record and the counters move */
            if ((W[5] & TP3_X1_F_HEAD) && W[2] != disposition[A_SID]) x4_pin_release(W[2]);
            remember_seal(seal_room, W, w11, lim_cfg, lim_L);
            {
                chain_t *c = chain_of(W[2]);
                if (c) c->last_seal = atomic_load_explicit(&sv->steps.prod, memory_order_relaxed);
            }
            vmap_put(idx + 1u);                                 /* v10 ( STEP 4, M5): the map pair after the seal(s), before Seg-C cons */
        }
        atomic_store_explicit(&sc->steps.cons, idx + 1u, memory_order_release);
    }
    return 0;
}

static int cells_online(void)                                   /* 1 = cut by the portion, 0 = ran to its own end */
{
    unsigned n;
    for (n = 0; n < TP3_X1_CELLS && have_lim; n++) {
        uint64_t idx = atomic_load_explicit(&sc->cells.ccons, memory_order_relaxed), p = atomic_load_explicit(&sc->cells.cprod, memory_order_acquire), c[8];
        uint64_t vp = atomic_load_explicit(&sv->cells.cprod, memory_order_relaxed), h = CHK_FNV0;
        const volatile uint64_t *src;
        volatile uint64_t *dst;
        cell_t out;
        uint32_t clamp = 0, cg;
        unsigned k;
        if (idx == p) break;
        if (n > 0u && pass_over()) return 1;
        src = (const volatile uint64_t *)&sc->cells.cell[idx % TP3_X1_CELLS][0];
        for (k = 0; k < 8u; k++) c[k] = src[k];
        atomic_thread_fence(memory_order_acquire);
        if (src[0] != c[0] || src[7] != c[7]) break;
        if (c[1] < xe_cur || (xe_valid && (c[1] >> 32) < (ck_epoch & 0xFFFFFFFFull))) {   /* an older stream epoch, or a cell of an executor epoch older than this RT epoch: an old-generation record, before any descriptor is read */
            uint32_t ob = 0u;                                    /* retired by its OWN corroborated identity (serial and cell hash, the words the producer wrote); a damaged or contradictory cell is a refusal, never a silent discard on its raw epoch word */
            { uint64_t ch = CHK_FNV0; unsigned q; for (q = 0; q < 7u; q++) ch = chk_hw(ch, c[q]); if (ch != c[7]) ob |= CG_HASH; if (c[0] != idx + 1u) ob |= CG_SERIAL; }
            if (ob == 0u) {
                vlog(RK_CELL, RV_DISCARD, c[1], c[0], 0, 0, 0, cg_keep(CG_EPOCH), 0, idx, 0, 0, 0, c[7], 0);
                n_ce_disc++;
            } else {
                if (!gen_still(1)) { n_gen_defer++; break; }     /* the refusal signal carries the validated xe; an unproven transition retries (nothing consumed) */
                cells_broken = 1;                                /* refused whole, as every refused cell of this stream epoch */
                n_ce_ref++;
                vlog(RK_CELL, RV_REFUSE, c[1], c[0], 0, 0, 0, CG_EPOCH | ob, 0, idx, 0, 0, 0, c[7], 0);
            }
            atomic_store_explicit(&sc->cells.ccons, idx + 1u, memory_order_release);
            continue;
        }
        if (c[1] > xe_cur) break;
        if (!gen_still(1)) { n_gen_defer++; break; }            /* the tuple (RT epoch, stream xe, flux) is validated BEFORE the descriptor gate, cells_broken, a refusal signal or a seal; an unproven transition retries (nothing consumed) */
        if (vp - atomic_load_explicit(&sv->cells.ccons, memory_order_acquire) >= TP3_X1_CELLS) break;
        if (!cells_broken) {                                    /* v28: the cell ring's section key, read after the cprod acquire above */
            uint32_t kg;
            if (atomic_load_explicit(&si->rt_epoch, memory_order_acquire) != ck_epoch) break;   /* the chunk state is not this RT epoch's yet */
            why_reset();
            {   /* (F2 / P39 / P47): acquire tag, key, tag; the descriptor is valid only for equal tags that equal this cell's stream epoch */
                const volatile uint64_t *dp = (const volatile uint64_t *)sc->cells.pad1;
                uint64_t t1 = __atomic_load_n(&dp[TP3_X1_CPAD_EPTAG], __ATOMIC_ACQUIRE);
                uint64_t dk = __atomic_load_n(&dp[TP3_X1_CPAD_SECKEY], __ATOMIC_ACQUIRE);
                uint64_t t2 = __atomic_load_n(&dp[TP3_X1_CPAD_EPTAG], __ATOMIC_ACQUIRE);
                if (t1 != t2) break;                                 /* the producer is republishing the descriptor: wait */
                if (WUT(t1 == 0u || t1 != c[1], "section descriptor tag invalid (0), stale or of another stream epoch (descriptor tag, cell stream epoch)", t1, c[1])) kg = CG_SECKEY;
                else kg = sec_key_gate(dk);
            }
            if (kg == CHK_SEC_WAIT) break;                       /* cells_pending holds the step drain meanwhile */
            if (kg) {
                cells_broken = 1;
                n_ce_ref++;
                vlog(RK_CELL, RV_REFUSE, c[1], c[0], 0, 0, 0, kg, 0, idx, 0, 0, 0, c[7], 0);
                atomic_store_explicit(&sc->cells.ccons, idx + 1u, memory_order_release);
                continue;
            }
        }
        if (cell_frame(chk_bitsd(c[2])) > fr_n) { cell_door = idx + 1u; break; }      /* tp3_frame.h: a cell of the next frame waits until a step is there; the steps do not wait for it (cells_pending) */
        cg = (uint32_t)do_cell(c, idx, &out, &clamp);
        if (!gen_still(1)) { n_gen_defer++; break; }            /* revalidated against the same tuple BEFORE the clamp count, cells_broken, the refusal signal or the seal (not only before the seal as in R2) */
        if (closed_mark) n_mark_fault++;                         /* a cell of this epoch consumed after the producer's last-cell mark closed it: a stream FAULT (it is also refused by the final closure in do_cell, except mutant 156); counted after the revalidation, not before it */
        if (clamp) n_cell_clamp++;
        if (cg) {
            cells_broken = 1;                                   /* refused whole, as load_cell: nothing more is sealed in this epoch */
            n_ce_ref++;
            vlog(RK_CELL, RV_REFUSE, c[1], c[0], 0, 0, 0, cg, 0, idx, 0, 0, 0, c[7], clamp);
        } else {
            uint64_t o[8];
            if (!gen_still(1)) { n_gen_defer++; break; }        /* revalidated immediately before the seal's release: the generation moved, the cell stays unconsumed and is judged again next pass */
            o[0] = vp + 1u; o[1] = c[1]; o[2] = c[2]; o[3] = c[3]; o[4] = chk_dbits(out.V); o[5] = chk_dbits(out.A); o[6] = chk_dbits(out.J);
            for (k = 0; k < 7u; k++) h = chk_hw(h, o[k]);
            o[7] = h;
            dst = (volatile uint64_t *)&sv->cells.cell[vp % TP3_X1_CELLS][0];
            for (k = 1; k < 8u; k++) dst[k] = o[k];
            atomic_thread_fence(memory_order_release);
            dst[0] = o[0];                                      /* cseq last, as x1_feed.h */
            atomic_store_explicit(&sv->cells.cprod, vp + 1u, memory_order_release);
            cell_store(&out);
            cells_cfg = lim_cfg;                                /* F6 */
            n_ce_seal++;
            vlog(RK_CELL, RV_SEAL, c[1], c[0], 0, 0, 0, 0, vp + 1u, idx, 0, 0, 0, h, clamp);
            /*  ( fix 1): THE LAST-CELL MARK. The producer writes the cseq of the case's last cell into cells.pad1[0] before it releases that cell
             * (x1f_put_cell_m, x1_feed.h); sealing that cseq closes the stream epoch, so the entries at the true table end are judged now instead of waiting for a
             * LAND the ring cannot hold (P0-002: g 192 .. g 586, 395 entries > TP3_X1_RING). TRUST: the checker cannot verify that no cell follows; it takes the
             * producer's word, the SAME trust as the LAND-ahead closure in steps_online ("the producer puts every cell before the LAND"). A cell that still
             * comes is refused by the final closure (do_cell) AND counted as a stream FAULT (n_mark_fault): fail-LOUD, the run can never end CERTIFIED.
             * Valid for the REPLAY of offline-certified cases (their table is complete and fixed); M3b re-decides this trust for online table growth.
             * Mutant 157 drops this closure (the d3207 stall comes back). The mark is read after the cprod acquire above; a stale mark (an older cseq) never matches. */
            if (TP3CHK_MUT != 157 && c[0] != 0u && c[0] == ((const volatile uint64_t *)sc->cells.pad1)[0]) { mark_pend = 1; mark_s1 = out.s1; closed_mark = 1; }   /* st_closed decides what the mark closes */
        }
        atomic_store_explicit(&sc->cells.ccons, idx + 1u, memory_order_release);
    }
    return 0;
}

/* the intake record of move iseq: copied, its hash and keys checked; returns 0 or CG_INTAKE / CG_CFG bits, *ptype its planner_type */
static uint32_t intake_of(uint64_t iseq, uint64_t ep, int *ptype, double *start, int want)   /* + the record's start pose (nullable) for the first chunk of an epoch */
{
    tp3_intake r;
    uint64_t h = CHK_FNV0, u;
    unsigned k;
    uint32_t cg = 0;
    memcpy(&r, (const void *)&si->intake.slot[iseq % TP3_INTAKE_SLOTS], sizeof r);
    for (k = 0; k < TP3_INTAKE_HW; k++) {
        memcpy(&u, (const char *)&r + 8u * k, sizeof u);
        h = chk_hw(h, u);
    }
    /* (X-1): want 0 = a LINE record (as before), 1 = a LINE or an ARC (a blend's neighbours), 2 = an ARC (an arc piece's own moves). (N-2): the words are kind bits, found and wanted (the wanted set of want 1 is 0x6, LINE | ARC) */
    const uint64_t wkind = want == 3 ? CHK_KBIT(TP3_IN_TAP) : want == 2 ? CHK_KBIT(TP3_IN_ARC) : (want == 1 ? (CHK_KBIT(TP3_IN_LINE) | CHK_KBIT(TP3_IN_ARC)) : CHK_KBIT(TP3_IN_LINE));
    if (WU(h != r.rhash, h, r.rhash) || WU(r.iseq != iseq, r.iseq, iseq) || WU(r.epoch != ep, r.epoch, ep) ||
        WUT((CHK_KBIT(r.kind) & wkind) == 0u, "the intake kind is not a wanted kind: (1 << r.kind) & wanted == 0 (words: kind bits, found | wanted; LINE 0x2, ARC 0x4, want 1 = 0x6)", CHK_KBIT(r.kind), wkind)) cg |= CG_INTAKE;
    if (WU(r.cfg_id != lim_cfg, r.cfg_id, lim_cfg)) cg |= CG_CFG;
    {   /* v15: the route of this move, folded into io_route (TRAVERSE = EMC_MOTION_TYPE_TRAVERSE 1, motion_types.h); a bad record or a mix of routes gives -1 */
        int rt = cg ? -1 : (r.canon_type == CHK_MT_TRAVERSE ? (int)TP3_X4_ROUTE_RAPID : (int)TP3_X4_ROUTE_FEED);
        uint64_t er = cg || r.sync || (r.x4_er >> 8) != (uint64_t)rt ? UINT64_MAX : r.x4_er;
        if (io_route == -2) io_er = er;
        else if (io_er != er) io_er = UINT64_MAX;
        io_route = io_route == -2 ? rt : (io_route == rt ? rt : -1);
    }
    *ptype = r.planner_type;
    io_kind_last = r.kind;
    if (!cg) {
        double way;
        const int g = rp_leg_group(r.kind, &r.start, &r.end, chk_turn, &way);
        const double own = r.sync && r.sync != TP3_SYNC_POSITION ? 0.0 : r.vel;         /* a move that follows the measured spindle speed has no feed word */
        io_own[g] = fmin(io_own[g], own);
        if (r.kind != TP3_IN_ARC) io_ask = fmin(io_ask, r.sync ? own : own * way);
        io_F[g] = fmin(io_F[g], r.sync ? own : tp3_rprime_feed(r.vel, r.fword * chk_turn));
    }
    io_tol = r.tolerance; io_etol = r.ang_tolerance;
    io_end[0] = r.end.tran.x; io_end[1] = r.end.tran.y; io_end[2] = r.end.tran.z; io_end[3] = r.end.a; io_end[4] = r.end.b; io_end[5] = r.end.c; io_end[6] = r.end.u; io_end[7] = r.end.v; io_end[8] = r.end.w;
    if (start) { start[0] = r.start.tran.x; start[1] = r.start.tran.y; start[2] = r.start.tran.z; start[3] = r.start.a; start[4] = r.start.b; start[5] = r.start.c; start[6] = r.start.u; start[7] = r.start.v; start[8] = r.start.w; }
    return cg;
}

/* how far such a piece passes a programmed point, the end of the move whose record was read last, in tolerances (G64 P; the turning axes only where the program gave an E). Not above 1, or it is a report */
static double run_beside(const chk_poly *p, double sigma)
{
    double at[TPN_NAX], d1[TPN_NAX], d2[TPN_NAX], sum = 0.0;
    int a;
    chk_blend_eval(p, sigma, at, d1, d2);
    for (a = 0; a < TPN_NAX; a++) {
        const double tol = a >= 3 && a < 6 ? io_etol : io_tol;
        if (tol > 0.0) sum += (at[a] - io_end[a]) / tol * ((at[a] - io_end[a]) / tol);
    }
    return io_tol > 0.0 ? sqrt(sum) : HUGE_VAL;
}

/* no existing shared word records the Seg-C chunk producer index AT RT's reset (RT flushes only its Seg-V ring, tp3_exec_new_epoch; Seg-C is the planner's), so the discard boundary of an unreadable chunk is the checker's own
 * capture: ck_pre_prod = Seg-C chunks.prod read while RT's epoch (before and after), generation-flux word and rt_sec_w (the odd window of publish_epoch) were all equal and even / old, i.e. BEFORE any reset began. A chunk below it was
 * written before the reset. The capture is refreshed every pass of an unchanged epoch and read ONCE, at the pass that first sees the new epoch (never the prod of that late pass). No capture (first pass, torn sample): 0, nothing is provable */
static uint64_t ck_pre_prod;
/* The next chunk waits for its cells most of the time: the cells are published only as far as the run needs them. It is judged in full when it is first seen (a wrong one is refused at once, as before) and in full again when its cells
 * are there; in between only that is asked. The judgment depends on nothing else that can change meanwhile: the chunk (its checksum), the epoch, the limits, and the newest sealed chunk, which is the one before it. */
static struct { uint64_t idx, sum, ep, cfg; int on, lim; } ck_waits;
static int chunk_cells_here(const tp3_chunk *c)          /* the question of do_chunk (covered) */
{
    return cell_sec_set && chunk_sec(c->seq) == cell_sec && ncell > 0u && chk_cells_cover(cells[0].s0, cells[ncell - 1u].s1, c->s0 - chunk_way(c->seq), c->s1 - chunk_way(c->seq));
}
static int chunks_online(void)                                  /* 1 = cut by the portion, 0 = ran to its own end */
{
    const uint64_t ep0 = atomic_load_explicit(&si->rt_epoch, memory_order_acquire), g0 = gen_w_now(), w0 = atomic_load_explicit(&si->rt_sec_w, memory_order_acquire);
    const uint64_t pcap = atomic_load_explicit(&sc->chunks.prod, memory_order_acquire);
    uint64_t ep = atomic_load_explicit(&si->rt_epoch, memory_order_acquire);
    const uint64_t g1 = gen_w_now(), w1 = atomic_load_explicit(&si->rt_sec_w, memory_order_acquire);
    unsigned n;
    if (ep == ck_epoch && ep0 == ep && !(g0 & 1u) && g1 == g0 && !(w0 & 1u) && w1 == w0) ck_pre_prod = pcap;   /* the old epoch, no flush in flight, nothing moved around the read */
    if (ep != ck_epoch) {                                       /* a new RT epoch: RT flushed its Seg-V chunk ring; everything published before is old */
        if ((gen_seen & 1u) || gen_w_now() != gen_seen) { n_gen_defer++; return 0; }   /* the walk / chain state below is reset only for an RT epoch whose flux window is closed and unchanged since this cycle's sample; a transition still in flight retries next cycle with nothing reset */
        ck_epoch = ep;
        ck_seq = 0;
        ck_prev_s1 = si->s_base; ck_wf = 0u; ck_low = 0.0;
        ck_base = ck_prev_s1; ck_base_set = (TP3CHK_MUT == 133 || isfinite(ck_prev_s1)) ? 1 : 0;                  /* the online chain starts at s_base: cells below it carry no geometry; mutant 133: the finite test off */
        ck_horizon = ck_prev_s1;
        ck_have = 0;
        ck_broken = 0;
        ck_flush_below = ck_pre_prod;                           /* the index captured BEFORE the reset (above), never the prod of this late pass: a bad-checksum chunk written after the reset is at or above it and is refused */
        nk = 0;                                                 /* F1: RT flushed its sealed chunks with the epoch */
        nkb = 0;                                                /* and its blends */
        kb_sel0_set = 0;                                        /* and the first selected blend; a trailing record is offline only (never set here), cleared with the epoch's chunks */
        have_trail = 0;
        k_lost = 0;
        k_lost_s1 = 0.0;
        k_lost_sec = 0u;
        cell_sec_set = 0;                                       /* v28: seqs restart with the RT epoch */
        cell_sec_last_set = 0;
    }
    for (n = 0; n < TP3_RING_SLOTS; n++) {
        uint64_t idx = atomic_load_explicit(&sc->chunks.cons, memory_order_relaxed), p = atomic_load_explicit(&sc->chunks.prod, memory_order_acquire);
        uint64_t vp = atomic_load_explicit(&sv->chunks.prod, memory_order_relaxed);
        static tp3_chunk c, out;
        uint32_t cg = 0, ib = 0;
        int v, ptype = 0, sumok;
        if (idx == p) break;
        if (n > 0u && pass_over()) return 1;
        memcpy(&c, (const void *)&sc->chunks.slot[idx % TP3_RING_SLOTS], sizeof c);
        sumok = chunk_sum(&c) == c.checksum;
        if ((sumok && c.epoch < ep) || (!sumok && idx < ck_flush_below)) {
            vlog(RK_CHUNK, RV_DISCARD, c.epoch, c.seq, c.piece.iseq, 0, 0, sumok ? (uint32_t)CG_EPOCH : (uint32_t)CG_HASH, 0, idx, 0, 0, 0, c.checksum, 0);
            n_ch_disc++;
            atomic_store_explicit(&sc->chunks.cons, idx + 1u, memory_order_release);
            continue;
        }
        if (sumok && c.epoch > ep) break;
        if (vp - atomic_load_explicit(&sv->chunks.cons, memory_order_acquire) >= TP3_RING_SLOTS) break;
        if (!gen_still(1)) { n_gen_defer++; break; }            /* the tuple (RT epoch, stream xe, flux) is validated BEFORE the intake / coverage state of this judgment is built; an unproven transition retries (nothing consumed) */
        if (sumok && chunk_way(c.seq) < 0.0) { n_ch_wait++; break; }      /* tp3_frame.h: a chunk of the next frame waits until a step is there */
        if (ck_waits.on && sumok && idx == ck_waits.idx && c.checksum == ck_waits.sum && ep == ck_waits.ep && lim_cfg == ck_waits.cfg && have_lim == ck_waits.lim && !chunk_cells_here(&c)) { n_ch_wait++; break; }
        have_first_start = 0;
        why_reset();                                            /* text only (the intake records below belong to this chunk's judgment) */
        (void)WUT(!sumok, "chunks_online: unreadable chunk (bad checksum) with idx >= ck_flush_below: not proven written before RT's reset, refused (words: idx, ck_flush_below = Seg-C prod captured before RT's epoch was first seen to change; 0 = none)", idx, ck_flush_below);   /* reached only when the discard above did not hold: the checksum failure refuses in do_chunk, this names the provenance part */
        io_route = -2;                                          /* v15: the route of THIS chunk's moves, folded by intake_of below */
        io_succ_arc = 0; io_ask = io_own[0] = io_own[1] = io_own[2] = io_F[0] = io_F[1] = io_F[2] = HUGE_VAL;
        if (c.piece.kind == TP3_PIECE_LINE || c.piece.kind == TP3_PIECE_ARC || c.piece.kind == TP3_PIECE_TAP) {   /* + TAP, its record is a TAP record (want 3); (X-1): + ARC: every record of the piece is an ARC record (want 2), a line's are LINE records (want 0) */
            const int wk = c.piece.kind == TP3_PIECE_ARC ? 2 : c.piece.kind == TP3_PIECE_TAP ? 3 : 0;                  /* every iseq the piece spans (iseq .. iseq + nmid), the stricter planner_type wins (1 over 0), a missing record refuses */
            double st[TPN_NAX];
            int pt = 0, kk, nm = c.piece.nmid < 0 ? 0 : (c.piece.nmid > TP3_PIECE_MIDS ? TP3_PIECE_MIDS : c.piece.nmid);
            ib = intake_of(c.piece.iseq, ep, &ptype, st, wk);
            if (nk == 0u && !ib) { for (kk = 0; kk < TPN_NAX; kk++) first_start[kk] = st[kk]; have_first_start = 1; }   /* r2a B3: the first chunk of an RT epoch starts at its intake record's start (= RT's anchor) */
            for (kk = 1; kk <= nm; kk++) { ib |= intake_of(c.piece.iseq + (uint64_t)kk, ep, &pt, 0, wk); if (pt == 1) ptype = 1; }
        } else if (c.piece.kind == TP3_PIECE_BLEND && run_here(&c.piece)) {
            /* it lies on the moves iseq .. iseq + nmid as a straight run does: each has a LINE record. And it passes the end of every one of them within the tolerance */
            int pt = 0, kk, nm = c.piece.nmid < 0 ? 0 : (c.piece.nmid > TP3_PIECE_MIDS ? TP3_PIECE_MIDS : c.piece.nmid);
            chk_poly bp;
            double off;
            chk_poly_of(&c.piece, &bp);
            for (kk = 0; kk <= nm; kk++) {
                ib |= intake_of(c.piece.iseq + (uint64_t)kk, ep, &pt, 0, 0);
                ptype = kk == 0 ? pt : (pt == 1 ? 1 : ptype);
                if (kk == nm) break;
                off = run_beside(&bp, c.piece.mid_s[kk] - c.s0);
                if (WDT(!(off <= 1.0 + 1e-6 + 1e-9 / io_tol), "a piece of a run passes the end of a programmed line farther away than the tolerance (distance in tolerances, 1)", off, 1.0)) ib |= CG_GEOM;
            }
        } else if (c.piece.kind == TP3_PIECE_BLEND) {            /* the blend's planner_type: its own record (the successor, tp3planner emit(r->iseq, BLEND)) and iseq - 1 (the predecessor); a missing one refuses */
            int pt = 0;
            ib = intake_of(c.piece.iseq, ep, &ptype, 0, 1);
            io_succ_arc = io_kind_last == TP3_IN_ARC;               /* the successor move is an arc: the blend ends on its curvature */
            if (c.piece.iseq > 0u) { ib |= intake_of(c.piece.iseq - 1u, ep, &pt, 0, 1); if (pt == 1) ptype = 1; }
            else { ib |= CG_INTAKE; why_u1(__LINE__, "a blend at iseq 0 has no predecessor intake record (iseq)", c.piece.iseq); }   /* text in the braces only */
        }
        v = do_chunk(&c, &out, &cg, ptype, ib);
        ck_waits.on = v == RV_WAIT; if (v == RV_WAIT) { ck_waits.idx = idx; ck_waits.sum = c.checksum; ck_waits.ep = ep; ck_waits.cfg = lim_cfg; ck_waits.lim = have_lim; n_ch_wait++; break; }
        if (!gen_still(1)) { n_gen_defer++; break; }            /* revalidated BEFORE ck_broken, the refusal signal or the seal record (R2 revalidated only the seal branch, and used the coverage of an unvalidated pass for the refusal branch) */
        if (v == RV_REFUSE) {
            ck_broken = 1;                                      /* the chain of chunks ends: RT stops at the end of what is sealed */
            n_ch_ref++;
            vlog(RK_CHUNK, RV_REFUSE, c.epoch, c.seq, c.piece.iseq, 0, 0, cg, 0, idx, 0, 0, 0, c.checksum, (uint64_t)c.piece.kind);
        } else {
            if (!gen_still(0)) { n_gen_defer++; break; }        /* revalidated immediately before the seal's release: RT's epoch moved (or is moving), the chunk stays unconsumed and is judged again next pass */
            memcpy((void *)&sv->chunks.slot[vp % TP3_RING_SLOTS], &out, sizeof out);
            atomic_store_explicit(&sv->chunks.prod, vp + 1u, memory_order_release);
            ck_low = chunk_way(out.seq);
            ck_wf = chunk_frame();
            ck_seq++;
            ck_prev_s1 = out.s1;
            ck_horizon = out.s1 - ck_low;
            ktab_add(&out, ptype, io_route < 0 ? -1 : io_route);  /* F1; v15: + the route of its moves (-1 bad or mixed) */
            ck_have = 1;
            n_ch_seal++;
            vlog(RK_CHUNK, RV_SEAL, c.epoch, c.seq, c.piece.iseq, 0, 0, 0, out.cserial, idx, 0, 0, 0, out.checksum, (uint64_t)c.piece.kind);
        }
        atomic_store_explicit(&sc->chunks.cons, idx + 1u, memory_order_release);
    }
    return 0;
}

/* the drains in their order (chunks, cells, steps), resumed where the portion cut them. A cell backlog is finished first, so that a chunk is judged against the table
 * it would have had in one unbounded pass; a new RT epoch drops that resume point (chunks_online resets the chunk state first). */
static void drain_rings(const uint64_t *sn)
{
    pass_cut = 1;
    if (cells_behind && atomic_load_explicit(&si->rt_epoch, memory_order_acquire) == ck_epoch && cells_online()) return;
    cells_behind = 0;
    if (chunks_online()) return;
    if (cells_online()) { cells_behind = 1; return; }
    if (steps_online(sn)) return;
    pass_cut = 0;
}

static void judge_pass(const uint64_t *sn)
{
    x4_pin_poll();                                              /* v15: the producer's latch claim, pinned before any entry of its job can be judged */
    disposition_poll();
    x4_chain_retire();
    drain_rings(sn);
    seal_checkpoint();
    disposition_close();
}

static int sched_setup(int prio)
{
    struct sched_param sp;
    int allow0 = 0, best_effort;
    const char *a0 = getenv("TP3CHK_CPU0_OK");
    if (a0 && strcmp(a0, "1") == 0) {                           /* CPU 0 only for a test kit (TP3CHK_CPU0_OK=1) and only with the RT throttle on */
        char tb[64];
        FILE *ft = fopen("/proc/sys/kernel/sched_rt_runtime_us", "r");
        if (!ft || !fgets(tb, sizeof tb, ft) || !chk_rt_throttle_ok(tb)) {
            if (ft) fclose(ft);
            fprintf(stderr, "tp3chk: TP3CHK_CPU0_OK=1 needs kernel.sched_rt_runtime_us readable and not -1 (the RT throttle on): refused\n");
            return 1;
        }
        fclose(ft);
        allow0 = 1;
    }
    if (tp3_nrt_start("tp3chk", TP3_NRT_CHECKER, (int)decl_n, allow0, &best_effort)) return 1;
    if (best_effort) {
        fprintf(stderr, "tp3chk: runs without realtime priority: enough for a simulation, its timing figures do not count\n");
        return 0;
    }
    memset(&sp, 0, sizeof sp);
    sp.sched_priority = prio;
    if (sched_setscheduler(0, SCHED_FIFO, &sp) == 0) {
        sched_fifo = 1;
        tp3_log_note("tp3chk: SCHED_FIFO %d on verified nRT CPU\n", prio);
    } else {
        fprintf(stderr, "tp3chk: realtime priority %d refused (%s): enough for a simulation, its timing figures do not count\n", prio, strerror(errno));
    }
    return 0;
}

static void summary(FILE *f)
{
    uint64_t incomplete = incomplete_internal_stops();
    fprintf(f, "# tp3chk: mut %d hooks %d sched %s cycles %llu late %llu work_max_ns %lld\n", TP3CHK_MUT,
            0,
            sched_fifo ? "FIFO" : "OTHER", (unsigned long long)n_cycles, (unsigned long long)n_late, work_max_ns);
    if (exact_period)
        fprintf(f, "# tp3chk: declared servo period P %u ns; N %u crossing bound %u dense_max %u bound %u grid %llu\n",
                decl_p_ns, decl_n, decl_p_ns / 10000u + 2u, dense_max, CHK_P2_DENSE_MAX, (unsigned long long)dense_g);
    else fprintf(f, "# tp3chk: declared servo period P %u%s us; max stop piece ends per window %u (the bound %u; g %llu of that entry)\n", decl_p_us, decl_p_ns == 62500u ? ".5" : "", dense_max, CHK_P2_DENSE_MAX, (unsigned long long)dense_g);
    fprintf(f, "# tp3chk: N declaration: declared %u, launcher %u: %s\n", ndecl_n, decl_n, ndecl_state);
    fprintf(f, "# tp3chk: P2 judged stops %llu, entries with no stop pieces %llu\n", (unsigned long long)n_p2_judged, (unsigned long long)n_p2_nostop);   /* C5 */ fprintf(f, "# tp3chk: subns_pieces count %llu min_h %.17g\n", (unsigned long long)n_subns, n_subns ? subns_min_h : 0.0);   /* b.3 */
    {   /* the boundary waits and the loud end: entries still waiting when the run ends (online: those the ring still holds behind the waiting one) */
        uint64_t sw = n_still_wait, swg = still_wait_g;
        if (online && sc && wait_idx != ~0ull) { sw = atomic_load_explicit(&sc->steps.prod, memory_order_relaxed) - atomic_load_explicit(&sc->steps.cons, memory_order_relaxed); swg = wait_g; }
        fprintf(f, "# tp3chk: boundary waits %llu (entries that waited at the table end), entries still waiting at the end %llu (first g %llu), stream epoch %s\n", (unsigned long long)n_bnd_wait, (unsigned long long)sw, (unsigned long long)swg,
                n_mark_fault ? "FAULT (a cell after the producer's last-cell mark)" : incomplete ? "FAULT (marked stop without a sealed successor)" : st_closed() ? "closed" : "NOT closed");
    }
    fprintf(f, "# tp3chk: earlier stream epochs closed %llu, not closed %llu (first xe %llu) (per-job closure; the final stream epoch is the line above)\n",
            (unsigned long long)n_xe_closed, (unsigned long long)n_xe_open, (unsigned long long)xe_open_first);
    {   /* (epochs_v 1, additive lines after the summary; the summary line itself is unchanged): one receipt per earlier stream epoch in order, then the counts */
        chk_eprec_rewind(n_eprec, &n_eprec_over);   /* read the spill back first, so the next line's over is the count of lost receipts */
        fprintf(f, "# tp3chk: epochs_v 2 receipts %llu over %llu empty_not_closed %llu stamps_foreign %llu\n", (unsigned long long)n_eprec, (unsigned long long)n_eprec_over, (unsigned long long)n_xe_empty,
                (unsigned long long)n_st_foreign);   /* epochs_v 2 = + the per-epoch stamp fields and the epoch_final line */
        fprintf(f, "# tp3chk: history_v 1 blend_age_max %llu blend_cap %u blends %llu chunks_kept %llu chunk_cap %u chunk_lost %d\n", (unsigned long long)kb_age_max, (unsigned)CHK_NBLEND,
                (unsigned long long)nkb, (unsigned long long)nk, (unsigned)CHK_NCHUNK, k_lost ? 1 : 0);   /* the retention receipt (no cap or refusal change) */
        chk_eprec_print(f, n_eprec);   /* the spilled receipts, then the ring, one format (tp3chk_eprec.h); + the epochs_spill line above CHK_NEPREC */
        /* the epoch line format is unchanged: epoch q, xe, sid, cells, entries, closed, incomplete, stamps, first, last, fh, lh
         * q counts all receipts, so a lost one leaves a gap in the numbers. The report may be written more than once (-s file,
         * stderr) with the same bytes each time. */
        /* the receipt of the FINAL (current) stream epoch, the same fields (its closure is also the 'stream epoch closed' line above) */
        fprintf(f, "# tp3chk: epoch_final xe %llu sid %llu cells %llu entries %d closed %d incomplete %llu stamps %llu first %llu last %llu fh %016llx lh %016llx\n",
                (unsigned long long)(xe_valid ? xe_cur : 0u), (unsigned long long)last_sid, (unsigned long long)(ncell + ncell_gone), ent_seen ? 1 : 0, st_closed() ? 1 : 0,
                (unsigned long long)incomplete_internal_stops(), (unsigned long long)ep_st_n, (unsigned long long)ep_st_first, (unsigned long long)ep_st_last,
                (unsigned long long)ep_st_fh, (unsigned long long)ep_st_lh);
        /*  (reclog_v 1, additive): the record file is the per-stamp receipt (every RK_STAMP record: xe, sid, serial, hash, snapshot tick, cfg); a reader requires file 1, lost 0,
         * wfail 0, a file of exactly 128 x records bytes with words 0 == 15 == 1 .. records, and exactly `stamps` RK_STAMP records */
        if (fo && fflush(fo) != 0) n_rec_wfail++;               /* the buffered record file is flushed before its receipt is printed; a failed flush is a counted write failure */
        if (exact_period)
            fprintf(f, "# tp3chk: reclog_v 2 period_ns %u N %u stride %zu records %llu stamps %llu lost %llu wfail %llu file %d\n",
                    decl_p_ns, decl_n, record_bytes, (unsigned long long)nrec, (unsigned long long)n_stamp, od_lost,
                    (unsigned long long)n_rec_wfail, fo ? 1 : 0);
        else fprintf(f, "# tp3chk: reclog_v 1 records %llu stamps %llu lost %llu wfail %llu file %d\n", (unsigned long long)nrec, (unsigned long long)n_stamp, od_lost,
                (unsigned long long)n_rec_wfail, fo ? 1 : 0);
    }
    if (n_ax) fprintf(f, "# tp3chk: limits axis by axis: entries judged %llu, refused %llu\n", (unsigned long long)n_ax, (unsigned long long)n_ax_ref);
    if (incomplete) fprintf(f, "# tp3chk: marked stops without a sealed successor %llu\n", (unsigned long long)incomplete);
    fprintf(f, "# tp3chk: declared stop period N %u (P2''g from tau %u ms)\n", decl_n, decl_n - 1u);   /* printed at every N; N is also in word 14 of every .chk record */
    fprintf(f, "# tp3chk: x4win_v 1 single_window admitted %llu refused %llu (intervals of the line 1731 path, orig tp3chk.c:1731)\n", (unsigned long long)n_x4_win1, (unsigned long long)n_x4_win1_ref); fprintf(f, "# tp3chk: rprime_v 1 blend_windows %llu refused %llu unprovable %llu (the exact blend feed check)\n", (unsigned long long)n_rp_win, (unsigned long long)n_rp_ref, (unsigned long long)n_rp_unprov);   /* additive text line; no record word */
    fprintf(f, "# chunks seal %llu refuse %llu discard %llu wait %llu; cells seal %llu refuse %llu discard %llu clamp %llu; steps seal %llu refuse %llu discard %llu wait %llu cover_wait %llu\n",
            (unsigned long long)n_ch_seal, (unsigned long long)n_ch_ref, (unsigned long long)n_ch_disc, (unsigned long long)n_ch_wait, (unsigned long long)n_ce_seal,
            (unsigned long long)n_ce_ref, (unsigned long long)n_ce_disc, (unsigned long long)n_cell_clamp, (unsigned long long)n_st_seal, (unsigned long long)n_st_ref,
            (unsigned long long)n_st_disc, (unsigned long long)n_st_wait, (unsigned long long)n_cover_wait);
    fprintf(f, "# tp3chk: table-start skips %llu (kept chunks at an exact stop at or below a table start, not demanded at the next job's limits)\n", (unsigned long long)n_ts_skip); if (dev_mode) dev_summary(f);   /* its own line: the "# chunks seal ..." line above keeps its exact shape for the readers */
    if (off_inputs[0]) fprintf(f, "%s", off_inputs);
    fprintf(f, "# stamps %llu skipped %llu lim_bad %llu snap_torn %llu records %llu cfg %llu L 0x%016llx\n", (unsigned long long)n_stamp, (unsigned long long)n_stamp_skip,
            (unsigned long long)n_lim_bad, (unsigned long long)n_snap_torn, (unsigned long long)nrec, (unsigned long long)lim_cfg, (unsigned long long)lim_L);
    fprintf(f, "# snap lim_ns %lld pause_ns %lld retries %llu rcycles %llu rmax %llu rmax_ns %lld exhausted %llu empty %llu skipped %llu\n", CHK_SNAP_LIM_NS,
            CHK_SNAP_PAUSE_NS, (unsigned long long)n_snap_retry, (unsigned long long)n_snap_rcyc, (unsigned long long)snap_rmax, snap_rmax_ns,
            (unsigned long long)n_snap_exh, (unsigned long long)n_snap_empty, (unsigned long long)n_snap_torn);
    fprintf(f, "# gen_revalidation cycles_waited %llu releases_deferred_or_retired %llu\n", (unsigned long long)n_gen_wait, (unsigned long long)n_gen_defer);
}

/* The exact-ns checker may judge online only under a coherent RT
 * declaration. A torn or different epoch/configuration supplies no work. */
static int exact_rt_period(void)
{
    const _Atomic uint64_t *w = ss->x4.rep.w;
    uint64_t b = atomic_load_explicit(&w[TP3_X4R_BEGIN], memory_order_acquire);
    if (!b || (b & 1u)) return 0;
    uint64_t xe = atomic_load_explicit(&w[TP3_X4R_XE], memory_order_relaxed);
    uint64_t cfg = atomic_load_explicit(&w[TP3_X4R_CFG], memory_order_relaxed);
    uint64_t ns = atomic_load_explicit(&w[TP3_X4R_PERIOD], memory_order_relaxed);
    atomic_thread_fence(memory_order_acquire);
    if (b != atomic_load_explicit(&w[TP3_X4R_END], memory_order_relaxed) ||
        b != atomic_load_explicit(&w[TP3_X4R_BEGIN], memory_order_relaxed) ||
        xe != xe_cur || !have_lim || cfg != lim_cfg) return 0;
    return ns == decl_p_ns ? 1 : -1;
}

/* at a planned stop the next job waits for this thread three times in a row: for its cells, for its entries, for the stamp of the START. While RT stands (X2 not ACTIVE) after a change of its state or of the stream
 * epoch, the passes follow each other after CHK_NEXT_NS, the step in which the producer looks for RT's answers (TP3P_NAP_NS), instead of -c. The judgments are the same. CHK_NEXT_PASSES ends it when no job follows. */
#define CHK_NEXT_NS 100000LL
#define CHK_NEXT_PASSES 200u

static int run_online(const char *statp, long cycle_us, int prio)
{
    int comp, idi, idc, idv, ids, waited, exact_bound = 0;
    void *p;
    long long next, t0;
    unsigned soon = 0u, was = ~0u;                              /* passes left at the short step; X2's state in the pass before */
    uint64_t stamped = 0u;                                      /* the snapshot of the last stamp */
    static uint64_t cut_sn[16];                                 /* the snapshot of the last pass the portion cut */
    comp = hal_init("tp3chk");
    if (comp < 0) { fprintf(stderr, "tp3chk: hal_init failed\n"); return 1; }
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    if (map_seg(comp, TP3_SEG_I_KEY, sizeof(tp3_seg_i), TP3_SEG_I, &p, &idi) != 0) goto nomap;
    si = p;
    if (map_seg(comp, TP3_SEG_C_KEY, sizeof(tp3_seg_c), TP3_SEG_C, &p, &idc) != 0) goto nomap;
    sc = p;
    if (map_seg(comp, TP3_SEG_V_KEY, sizeof(tp3_seg_v), TP3_SEG_V, &p, &idv) != 0) goto nomap;
    sv = p;
    if (map_seg(comp, TP3_SEG_S_KEY, sizeof(tp3_seg_s), TP3_SEG_S, &p, &ids) != 0) goto nomap;
    ss = p;
    for (waited = 0; waited < 5000 && !quit && !(si->h.magic == TP3_SHM_MAGIC && sc->h.magic == TP3_SHM_MAGIC && sv->h.magic == TP3_SHM_MAGIC && ss->h.magic == TP3_SHM_MAGIC); waited++) {
        struct timespec t = { 0, 1000000 };
        nanosleep(&t, 0);
    }
    atomic_thread_fence(memory_order_acquire);
    if (!hdr_ok(si, sizeof(tp3_seg_i), TP3_SEG_I) || !hdr_ok(sc, sizeof(tp3_seg_c), TP3_SEG_C) || !hdr_ok(sv, sizeof(tp3_seg_v), TP3_SEG_V) || !hdr_ok(ss, sizeof(tp3_seg_s), TP3_SEG_S) ||
        si->h.checked_writer > 1u || si->h.checked_writer != sc->h.checked_writer ||
        si->h.checked_writer != sv->h.checked_writer || si->h.checked_writer != ss->h.checked_writer) {
        tp3_shm_say("tp3chk", !si->h.magic || !sc->h.magic || !sv->h.magic || !ss->h.magic, TP3_SHM_VERSION);
        hal_exit(comp);
        return 1;
    }
    if (od_r && od_setup() != 0) { fprintf(stderr, "tp3chk: -R: the RAM log or the probe table could not be allocated\n"); hal_exit(comp); return 1; }
    od_lock_rc = mlockall(MCL_CURRENT | MCL_FUTURE);
    od_lock_errno = od_lock_rc ? errno : 0;
    if (plain_start && od_lock_rc == 0) {
        struct rlimit rl;
        if (getrlimit(RLIMIT_MEMLOCK, &rl) == 0 && rl.rlim_cur != RLIM_INFINITY && geteuid() != 0)
            fprintf(stderr, "tp3chk: the user may lock %lu MB of memory; a program part without a stop needs 40 MB for a million path rows. Enough for a simulation; for a machine set memlock to unlimited\n",
                    (unsigned long)(rl.rlim_cur >> 20));
    }
    if (sched_setup(prio) != 0) {                               /* a malformed online list refuses */
        hal_exit(comp);
        return 1;
    }
    tp3_log_switch();
    hal_ready(comp);
    fprintf(stderr, "tp3chk: cycle %ld us, mutant %d\n", cycle_us, TP3CHK_MUT);
    if (od_r) od_warm();
    if (od_r) od_open();                                        /* the play window opens (its /proc reading before the first deadline is set) */
    next = now_ns();
    od_pt0 = next;                                              /* the probe's base (unused without -R) */
    while (!quit) {
        uint64_t sn[16];
        long long snap_ns, t1;
        struct timespec ts;
        int late = 0;                                           /* this cycle was late (the probe's flag) */
        if (soon) { soon--; next = now_ns() + CHK_NEXT_NS; }
        else next += cycle_us * 1000LL;
        ts.tv_sec = (time_t)(next / 1000000000LL);
        ts.tv_nsec = (long)(next % 1000000000LL);
        while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, 0) == EINTR && !quit) {
        }
        t0 = now_ns();
        if (t0 - next > cycle_us * 1000LL) { n_late++; next = t0; late = 1; }  /* no burst after a late cycle */
        n_cycles++;
        if (od_r) od_begin();
        /* W9: just before the snapshot read (S_k); the start of the consistent read, after any retry */
        const uint64_t gen0 = gen_w_now();                      /* RT's generation-flux word, sampled before the snapshot and checked again after it */
        if (!snap_get(sn, t0, &snap_ns)) { n_snap_torn++; if (od_r) od_end(t0, now_ns(), late); continue; }   /* + the probe's cycle end; the bounded retry */
        atomic_thread_fence(memory_order_acquire);              /* the snapshot loads are complete before the flux word is read again (an acquire LOAD alone does not order the earlier loads); with RT's order (ctl->xe, snapshot, flux even) an even flux read before the snapshot proves the snapshot is the new generation's */
        if ((gen0 & 1u) || gen_w_now() != gen0) { n_gen_wait++; if (od_r) od_end(t0, now_ns(), late); continue; }   /* a flush of RT's stream generation is under way or ran during the snapshot: wait for the next cycle */
        gen_seen = gen0;
        if (!xe_valid || sn[TP3_SN_XE] != xe_cur) { epoch_reset(sn[TP3_SN_XE]); was = ~0u; }
        if ((sn[TP3_SN_ST] & 0xFFu) == 2u) { seen_active = 1; soon = 0u; }     /* X2 ACTIVE */
        else if ((unsigned)(sn[TP3_SN_ST] & 0xFFu) != was) soon = CHK_NEXT_PASSES;
        was = (unsigned)(sn[TP3_SN_ST] & 0xFFu);
        if (seen_active) active_cycles++;
        if (dev_mode && dev_hi.on) dev_hi_read();               /* also while no step is judged: with G96 the value changes in every cycle */
        lim_read();
        if (exact_period || si->h.checked_writer == 1u) {
            int bound = exact_rt_period();
            if (bound < 0 || (!bound && exact_period)) {
                if (od_r) od_end(t0, now_ns(), late);
                if (bound < 0) {
                    fprintf(stderr, "tp3chk: the servo period of realtime is not the one the checker was started with: the checker ends\n");
                    exact_bound = -1;
                    break;
                }
                continue;
            }
            if (bound) exact_bound = 1;
        }
        pass_deadline = t0 + CHK_PASS_BUDGET_NS;                /* from t0, so the snapshot retry counts */
        judge_pass(sn);
        if (pass_cut) { n_pass_cut++; memcpy(cut_sn, sn, sizeof cut_sn); }
        if (have_lim && ((sn[TP3_SN_ST] & 0xFFu) == 1u || (sn[TP3_SN_ST] & 0xFFu) == 2u) && (sn[TP3_SN_ST] & (3ull << 16)) == (3ull << 16) &&
            sn[TP3_SN_SEQ] != stamped) {                        /* once per snapshot: a second stamp of the same one says nothing new to RT */
            const uint64_t serial = st_serial;
            stamp_write((uint64_t)snap_ns, sn);
            if (st_serial != serial) stamped = sn[TP3_SN_SEQ];
        }
        t1 = now_ns();
        if (t1 - t0 > work_max_ns) work_max_ns = t1 - t0;
        if (od_r) od_end(t0, t1, late);
    }
    if (pass_cut && exact_bound >= 0) {                         /* stopped with a backlog: finish it without a portion (two rounds: the second takes chunks that waited for the first one's cells); no stamp, outside work_max_ns */
        pass_deadline = INT64_MAX;
        judge_pass(cut_sn);
        judge_pass(cut_sn);
        fprintf(stderr, "tp3chk: exit drain ran; left in the rings: chunks %llu cells %llu steps %llu\n",
                (unsigned long long)(atomic_load_explicit(&sc->chunks.prod, memory_order_acquire) - atomic_load_explicit(&sc->chunks.cons, memory_order_relaxed)),
                (unsigned long long)(atomic_load_explicit(&sc->cells.cprod, memory_order_acquire) - atomic_load_explicit(&sc->cells.ccons, memory_order_relaxed)),
                (unsigned long long)(atomic_load_explicit(&sc->steps.prod, memory_order_acquire) - atomic_load_explicit(&sc->steps.cons, memory_order_relaxed)));
    }
    if (cells_grown) fprintf(stderr, "tp3chk: the table of the path has grown %u times, to %u rows\n", cells_grown, cells_cap);
    if (cells_loose) fprintf(stderr, "tp3chk: with more than %u rows the table of the path was not locked in memory any more (memlock). Enough for a simulation; for a machine set memlock to unlimited\n", cells_loose);
    if (n_pass_cut) fprintf(stderr, "tp3chk: portion %lld ns: %llu passes cut\n", CHK_PASS_BUDGET_NS, n_pass_cut);
    if (od_r) od_close();                                       /* the play window closes; the log and the record are written */
    if (statp) {
        FILE *f = fopen(statp, "w");
        if (f) { summary(f); fclose(f); }
    }
    summary(stderr);
    rtapi_shmem_delete(ids, comp);
    rtapi_shmem_delete(idv, comp);
    rtapi_shmem_delete(idc, comp);
    rtapi_shmem_delete(idi, comp);
    hal_exit(comp);
    return exact_bound < 0 || (exact_period && exact_bound != 1) ? 2 : 0;
nomap:
    fprintf(stderr, "tp3chk: cannot map the tp3mod segments (is tp3mod loaded?)\n");
    hal_exit(comp);
    return 1;
}

/* ================================================================================================ offline (MUT (i)) */
static uint64_t u64at(const unsigned char *p) { uint64_t v; memcpy(&v, p, 8); return v; }
static uint32_t u32at(const unsigned char *p) { uint32_t v; memcpy(&v, p, 4); return v; }

static unsigned char *load_file(const char *path, size_t *len)
{
    FILE *f = fopen(path, "rb");
    long n;
    unsigned char *b;
    if (!f) return 0;
    if (fseek(f, 0, SEEK_END) != 0 || (n = ftell(f)) < 0 || fseek(f, 0, SEEK_SET) != 0) { fclose(f); return 0; }
    b = (unsigned char *)malloc((size_t)n + 1u);
    if (!b || fread(b, 1, (size_t)n, f) != (size_t)n) { fclose(f); free(b); return 0; }
    fclose(f);
    *len = (size_t)n;
    return b;
}

/* the x1c case format (x1_feed.h / X4 x1fmt.py): case header 128 B (magic at 0 and 120; ncells at 24, nent at 28), cells of 80 B (fw, fb, ed, w[8]),
 * entries of 136 B + 16 per piece (ed, w0d, w1d, fw, fb, ckm, pad, hd[13], pieces); the publisher's rules are rebuilt here: W0 = W12 = idx + 1 (+ deltas),
 * W1 = epoch + ed, W11 = the hash unless ckm == 1, one bit flipped after the hash when fw is set. */
#define X1C_MAGIC 0x5831434153450001ull

/* F8: the bytes of one case (header at pos, ncells cells, nent entries) lie inside the file; *end = the byte after the case. 0 = bounded, -1 = not */
static int x1c_span(const unsigned char *b, size_t len, size_t pos, uint32_t ncells, uint32_t nent, size_t *end)
{
    uint32_t k;
    if (pos + 128u > len || (len - pos - 128u) / 80u < (size_t)ncells) return -1;
    pos += 128u + 80u * (size_t)ncells;
    for (k = 0; k < nent; k++) {
        uint64_t w5, w6, np;
        if (pos + 136u > len) return -1;
        w5 = u64at(b + pos + 32 + 40);
        w6 = u64at(b + pos + 32 + 48);
        np = (w5 >> 32) + (w6 & 0xFFFFFFFFull);
        if (np > (uint64_t)(len - pos - 136u) / 16u) return -1;
        pos += 136u + 16u * (size_t)np;
    }
    *end = pos;
    return 0;
}

/* one offline cell record, as x1f_put_cell: the serial / epoch / flip of the case file, then do_cell (every cell gate); the same code feeds all the cells first (the default) and, with the test hook --feed, one cell at a time */
static void feed_cell(const unsigned char *r, unsigned k, uint64_t epoch)
{
    uint64_t c[8], h = CHK_FNV0;
    uint32_t fw = u32at(r), fb = u32at(r + 4), clamp = 0, cg;
    int64_t ed;
    cell_t out;
    unsigned i;
    memcpy(&ed, r + 8, 8);
    memcpy(c, r + 16, 64);
    c[0] = k + 1u;
    c[1] = epoch + (uint64_t)ed;
    for (i = 0; i < 7u; i++) h = chk_hw(h, c[i]);
    c[7] = h;
    if (fw != 0xFFFFFFFFu) c[fw & 7u] ^= 1ull << (fb & 63u);
    cg = (uint32_t)do_cell(c, k, &out, &clamp);
    if (clamp) n_cell_clamp++;
    if (cg) { cells_broken = 1; n_ce_ref++; vlog(RK_CELL, RV_REFUSE, c[1], c[0], 0, 0, 0, cg, 0, k, 0, 0, 0, c[7], clamp); }
    else { cell_store(&out); cells_cfg = lim_cfg; n_ce_seal++; vlog(RK_CELL, RV_SEAL, c[1], c[0], 0, 0, 0, 0, k + 1u, k, 0, 0, 0, c[7], clamp); }
}

/* one chunk of the publog, judged (the body of the former loop of run_offline): 1 = a chunk was judged, 0 = none left or, with only_covered, the next one is not covered by the delivered cells yet (hook feed) */
static const unsigned char *pk_b;
static size_t pk_len, pk_pp, pk_hl;
/* 1 = sealing chunk *o into the selected section would overwrite a selected entry of ktab (CHK_NCHUNK) or of kblend (CHK_NBLEND): refused with the site, the failed part and the two numbers compared.
 * Only chunks of the selected section reach it (RV_SEAL needs the selected section's cells); a preceding section's older entries may still be overwritten as before */
static int sel_cap_refuse(const tp3_chunk *o)
{
    uint64_t lo, hi;
    sec_range(cell_sec, &lo, &hi);
    if (WUT(hi - lo >= CHK_NCHUNK, "pub_step K4 chunk table: the selected section needs more chunks than ktab holds: kept selected chunks >= CHK_NCHUNK (kept selected chunks, CHK_NCHUNK)", hi - lo, CHK_NCHUNK)) return 1;
    if (o->piece.kind == TP3_PIECE_BLEND && WUT(kb_sel0_set && nkb - kb_sel0 >= CHK_NBLEND, "pub_step K4 blend table: the selected section needs more blends than kblend holds: kept selected blends >= CHK_NBLEND (kept selected blends, CHK_NBLEND)", nkb - kb_sel0, CHK_NBLEND)) return 1;
    return 0;
}
static int pub_step(int only_covered)
{
    static tp3_chunk c, out;
    uint32_t cg = 0;
    int v;
    if (pk_pp + 8u + sizeof(tp3_chunk) > pk_len) return 0;
    memcpy(&c, pk_b + pk_pp + 8, sizeof c);
    if (only_covered) {                                         /* the incremental feed waits only for the cells of the SELECTED section; a chunk of any other section is judged as in the whole-log replay (it has no cell here), so the feed advances through the preceding sections */
        if (!cell_sec_set) return 0;
        if (chunk_sec(c.seq) == cell_sec && !(ncell > 0u && cells[0].s0 <= c.s0 && cells[ncell - 1u].s1 >= c.s1 - CHK_EPS)) return 0;
    }
    if (ck_epoch == ~0ull) { ck_epoch = c.epoch; ck_prev_s1 = c.s0; ck_seq = c.seq; ck_base = c.s0; ck_base_set = 1; }   /* the chain starts at the first chunk's own s0: recorded, and required at or below the first cell's s0 for rc 0 */
    why_reset();                                                /* text only */
    const uint64_t csec = chunk_sec(c.seq);                     /* v28: before ktab_add */
    v = do_chunk(&c, &out, &cg, off_ptype, 0);
    if (v == RV_WAIT && cell_sec_set && csec != cell_sec) {     /* another section: every chunk gate and the chain rule passed; no cells of this case apply to it */
        ck_seq++; ck_prev_s1 = c.s1; ck_horizon = c.s1; ck_have = 1; n_ch_other++;
        /* after the case's section only the newest chunk is needed (the next one's predecessor): a chunk of a LATER section replaces the single trailing record ktrail, never ktab / kblend ( appended the
         * first one into ktab: with 4,096 selected chunks that overwrote slot 0 and booked the selected section lost). A chunk of an EARLIER section is kept in ktab as before (it is older than the selected one) */
        ktab_add_r(&c, off_ptype, -1, csec > cell_sec);
        v = RV_INFO;
    }
    else if (v == RV_SEAL && cell_sec_set && sel_cap_refuse(&out)) {   /* the selected section itself fills ktab or kblend: refuse (fail closed), never evict a selected entry; the chain ends here as after any chunk refusal */
        ck_broken = 1; n_ch_ref++; v = RV_REFUSE; cg |= CG_CERT;
    }
    else if (v == RV_SEAL) { ck_seq++; ck_prev_s1 = c.s1; ck_horizon = c.s1; ck_have = 1; n_ch_seal++; ktab_add(&out, off_ptype, -1); }   /* v15: offline, no intake records: route unknown (the X4 gates are online only) */
    else { ck_broken = v == RV_REFUSE; if (v == RV_REFUSE) n_ch_ref++; else n_ch_wait++; }
    vlog(RK_CHUNK, (uint32_t)v, c.epoch, c.seq, c.piece.iseq, 0, 0, cg, v == RV_SEAL ? out.cserial : 0u, (pk_pp - pk_hl) / (8u + sizeof c), 0, 0, 0, c.checksum, (uint64_t)c.piece.kind);
    pk_pp += 8u + sizeof c;
    return 1;
}

static int run_offline(const char *casep, unsigned cidx, const char *limp, uint64_t epoch, double horizon, int have_h, const char *pubp)
{
    size_t len, pos = 0, plen = 0, cell0 = 0;
    unsigned char *b = load_file(casep, &len), *pb = 0;
    FILE *fl = fopen(limp, "r");
    unsigned i, k, ncells = 0, nent = 0, ci, cdel = 0, cinit = 0;   /* cdel: cells delivered so far (the hook feed) */
    int stuck = 0;                                              /* the hook feed: an entry waits for a cell that never comes */
    (void)cdel; (void)stuck;                                    /* used only by the test-hook feed */
    double hor;
    uint64_t hcase = 0, hlim = 0, hpub = 0;                     /* FNV-1a 64 of the three input files */
    if (!b || !fl) { fprintf(stderr, "tp3chk: cannot read %s or %s\n", casep, limp); if (fl) fclose(fl); return 1; }
    if (have_h && pubp) { fprintf(stderr, "tp3chk: -H together with -C is refused (the certified horizon comes from the chunks)\n"); fclose(fl); return 2; }
    hcase = chk_fnv64(b, len);
    for (i = 0; i < TP3_LIMW; i++) if (fscanf(fl, "%lf", &lim[i]) != 1) { fprintf(stderr, "tp3chk: %s: 28 limit values wanted (v[9] a[9] j[9] T)\n", limp); fclose(fl); return 1; }
    if (fscanf(fl, "%d", &off_ptype) != 1 && TP3CHK_MUT != 87) { fprintf(stderr, "tp3chk: %s: the planner_type word after the 28 values is required (refused, never type 0)\n", limp); fclose(fl); return 1; }
    if (TP3CHK_MUT != 90 && off_ptype != 0 && off_ptype != 1) { fprintf(stderr, "tp3chk: %s: the planner_type word must be 0 or 1 (got %d): refused\n", limp, off_ptype); fclose(fl); return 1; }
    { int ch = fgetc(fl); if (TP3CHK_MUT != 97 && ch != EOF && ch != 32 && !(ch >= 9 && ch <= 13)) { fprintf(stderr, "tp3chk: %s: the planner_type word must be followed by white space or the end of the file (refused)\n", limp); fclose(fl); return 1; } }   /* 3 */
    fclose(fl);
    { size_t ll = 0; unsigned char *lb = load_file(limp, &ll); hlim = lb ? chk_fnv64(lb, ll) : 0; free(lb); }
    for (i = 0; i < TP3_LIMW; i++)                              /* r3 ( 3): F3's rule, as lim_read: a non-finite word or T <= 0 is refused */
        if (!isfinite(lim[i])) { fprintf(stderr, "tp3chk: %s: limit value %u is not finite: refused\n", limp, i + 1u); return 1; }
    if (!(lim[3u * TPN_NAX] > 0.0)) { fprintf(stderr, "tp3chk: %s: T <= 0: refused\n", limp); return 1; }
    lim_cfg = 1;
    lim_L = lim_hash(lim);
    have_lim = 1;
    epoch_reset(epoch);
    for (ci = 0;; ci++) {                                       /* find case cidx; r2: every record of the case is bounded by the file before it is read */
        size_t end;
        if (pos + 128u > len || u64at(b + pos) != X1C_MAGIC || u64at(b + pos + 120) != X1C_MAGIC) { fprintf(stderr, "tp3chk: no case %u in %s\n", cidx, casep); return 1; }
        ncells = u32at(b + pos + 24);
        nent = u32at(b + pos + 28);
        if (x1c_span(b, len, pos, ncells, nent, &end) != 0) { fprintf(stderr, "tp3chk: %s: case %u is truncated or malformed\n", casep, ci); return 1; }
        if (ci == cidx) break;
        pos = end;
    }
    {                                                         /* the declared stop period at BYTE 48 of the case header: W_N = N << 32 | (~N & 0xFFFFFFFF); 0 = undeclared; N must equal the launcher's -N (REQUIRED, 1 .. 24) */
        uint64_t wn = u64at(b + pos + 48);
        uint32_t nn = (uint32_t)(wn >> 32), ck = (uint32_t)wn;
        ndecl_n = nn;
        if (wn == 0u) { ndecl_bad = 1; ndecl_state = "UNDECLARED"; }
        else if (nn < 1u || nn > CHK_NMAX || ck != (uint32_t)~nn) { ndecl_bad = 1; ndecl_state = "MALFORMED"; }
        else if (nn != decl_n) { ndecl_bad = 1; ndecl_state = "MISMATCH"; }
        else ndecl_state = "OK";
    }
    pos += 128u;
    cell0 = pos;
    stream_closed = 1;                                          /* offline, all cells first: the table is complete when the first entry is judged (no boundary wait, the verdicts of r8 stand) */
    cinit = ncells;
    cells_loading = 1;
    for (k = 0; k < cinit; k++) feed_cell(b + cell0 + 80u * (size_t)k, k, epoch);
    cells_loading = 0;
    cdel = cinit;
    pos += 80u * (size_t)ncells;
    hor = have_h ? horizon : (ncell ? cells[ncell - 1u].s1 : 0.0);
    if (pubp) {                                                 /* chunks of a publog (TP3PUB1 / TP3PUB2, sizeof(tp3_chunk), version [, L_max]; then ns + chunk each): sealed or refused first */
        size_t hl = 0;                                          /* F3: the header is 16 bytes (TP3PUB1) or 24 (TP3PUB2: + the double L_max); the records follow it */
        pb = load_file(pubp, &plen);
        hpub = pb ? chk_fnv64(pb, plen) : 0;
        if (pb && plen >= 16u && memcmp(pb, "TP3PUB1", 8) == 0) hl = 16;
        else if (pb && plen >= 24u && (memcmp(pb, "TP3PUB2", 8) == 0 || memcmp(pb, "TP3PUB3", 8) == 0)) hl = 24;   /* v28: TP3PUB3 = the TP3PUB2 layout with section-local s */
        if (!hl || u32at(pb + 8) != sizeof(tp3_chunk)) {
            fprintf(stderr, "tp3chk: %s is not a publog of this layout (chunk %zu B)\n", pubp, sizeof(tp3_chunk));
            return 1;
        }
        if (u32at(pb + 12) != TP3_SHM_VERSION) {                /* the writer's version word (byte 12) must be THIS version; v11 / v12 have the same 1688 B chunk but
                                                                 * another ring / relative-coordinate domain: no normalization, no silent replay of a stale or mixed version (fail closed) */
            fprintf(stderr, "tp3chk: %s is publog version %u, this checker reads version %u only\n", pubp, (unsigned)u32at(pb + 12), (unsigned)TP3_SHM_VERSION);
            return 1;
        }
        ck_epoch = ~0ull;
        {   /* v28: the publog's sections (a stop_end chunk closes one); this case is one of them */
            static tp3_chunk h;
            size_t q;
            int open = 0, found = 0;
            uint64_t first = 0u;
            off_nsec = 0u;
            for (q = hl; q + 8u + sizeof h <= plen; q += 8u + sizeof h) {
                memcpy(&h, pb + q + 8, sizeof h);
                if (!open) {
                    if (!off_nsec) first = h.seq;
                    off_nsec++;
                    if (off_sec_given && h.seq == off_sec) found = 1;
                }
                open = h.piece.stop_end != 1;
            }
            if (off_sec_given && !found) { fprintf(stderr, "tp3chk: %s: no section starts at chunk seq %llu (-S)\n", pubp, (unsigned long long)off_sec); return 1; }
            if (!off_sec_given && off_nsec > 1u) { fprintf(stderr, "tp3chk: %s holds %u sections: name the case's section with -S SEQ0 (its first chunk seq)\n", pubp, off_nsec); return 1; }
            cell_sec = off_sec_given ? off_sec : first;
            cell_sec_set = off_nsec > 0u;
        }
        pk_b = pb; pk_len = plen; pk_hl = hl; pk_pp = hl;
            while (pub_step(0)) { }
        {
            if (TP3CHK_MUT != 96 && pk_pp != plen) { fprintf(stderr, "tp3chk: %s: a damaged tail: %zu of %zu bytes consumed, the whole file is required (refused)\n", pubp, pk_pp, plen); return 1; }   /* 2 */
            if (!have_h) hor = cur_horizon();
        }
    }
    for (k = 0; k < nent; k++) {                                /* the entries, as x1f_put_entry */
        const unsigned char *r = b + pos, *pc = r + 136;
        uint64_t hd[13], h = CHK_FNV0;
        int64_t ed;
        int32_t w0d, w1d;
        uint32_t fw = u32at(r + 16), fb = u32at(r + 20), ckm = u32at(r + 24), n1, n2, nb, pi;
        memcpy(&ed, r, 8);
        memcpy(&w0d, r + 8, 4);
        memcpy(&w1d, r + 12, 4);
        memcpy(hd, r + 32, sizeof hd);
        n1 = (uint32_t)(hd[5] >> 32);
        n2 = (uint32_t)(hd[6] & 0xFFFFFFFFull);
        nb = 2u * (n1 + n2);
        memset(W, 0, sizeof W);
        hd[0] = (k + 1u) + (uint64_t)(int64_t)w0d;
        hd[1] = epoch + (uint64_t)ed;
        for (i = 0; i <= 10u; i++) h = chk_hw(h, hd[i]);
        if (hd[5] & TP3_X1_F_HEAD) for (i = 0; i < TP3_X1_PRECW; i++) h = chk_hw(h, 0u);   /* v15: the x1c grammar carries no record (zero words, as x1f_put_entry_k writes them) */
        for (i = 0; i < nb; i++) h = chk_hw(h, u64at(pc + 8u * i));
        for (i = 0; i < 3u; i++) h = chk_hw(h, 0u);                                          /* v15: and no identity words */
        hd[11] = ckm == 1u ? 0u : h;
        hd[12] = (k + 1u) + (uint64_t)(int64_t)w1d;
        for (i = 0; i < 13u; i++) W[i] = hd[i];
        for (pi = 0; pi < n1 && pi < TP3_X1_CAP1; pi++) { W[TP3_X1_STEPW + 2u * pi] = u64at(pc + 16u * pi); W[TP3_X1_STEPW + 2u * pi + 1u] = u64at(pc + 16u * pi + 8u); }
        for (pi = 0; pi < n2 && pi < TP3_X1_CAP2; pi++) { W[TP3_X1_STOPW + 2u * pi] = u64at(pc + 16u * (n1 + pi)); W[TP3_X1_STOPW + 2u * pi + 1u] = u64at(pc + 16u * (n1 + pi) + 8u); }
        if (fw != 0xFFFFFFFFu) {
            if (fw < 11u) W[fw] ^= 1ull << (fb & 63u);
            else if (n1 <= TP3_X1_CAP1 && n2 <= TP3_X1_CAP2 && fw - 11u < nb) { uint32_t q = fw - 11u; W[q < 2u * n1 ? TP3_X1_STEPW + q : TP3_X1_STOPW + (q - 2u * n1)] ^= 1ull << (fb & 63u); }
        }
        (void)do_entry(W, k, hor, 1);
        pos += 136u + 16u * (size_t)(n1 + n2);
    }
    {   /* the honest offline verdict: a certified PASS needs chunks (-C PUBLOG), seal > 0 and no refuse / discard / wait in chunks, cells or steps (a step beyond the certified horizon is a refuse) */
        uint64_t incomplete = incomplete_internal_stops();
        int okp = pubp && !pack_fail && incomplete == 0u && n_ch_seal > 0 && n_ch_ref == 0 && n_ch_disc == 0 && n_ch_wait == 0 && n_ce_ref == 0 && n_ce_disc == 0 && n_st_ref == 0 && n_st_disc == 0 && (TP3CHK_MUT == 154 || n_still_wait == 0)   /* a wait that ended is lawful; one that never ended is the loud end (mutant 154: ignored) */
                 && (TP3CHK_MUT == 91 || (nent > 0 && ncells > 0 && (n_st_seal + (TP3CHK_MUT == 154 ? n_still_wait : 0u)) == (uint64_t)nent && (n_ce_seal + (TP3CHK_MUT == 154 ? (uint64_t)(ncells - cdel) : 0u)) == (uint64_t)ncells))   /* not vacuous: entries and cells exist and every one is sealed */
                 && (TP3CHK_MUT == 98 || n_st_cov > 0)                                                                             /* 4: at least one sealed entry went through the cover test (HEADs at rest alone are not a certificate) */
                 && (TP3CHK_MUT == 92 || (ck_base_set && ncell > 0u && ck_base <= cells[0].s0 + CHK_EPS));   /* the chunks start at or below the first cell */
        snprintf(off_inputs, sizeof off_inputs, "# inputs case FNV %016llx publog FNV %016llx limits FNV %016llx\n# offline verdict: %s\n", (unsigned long long)hcase, (unsigned long long)hpub, (unsigned long long)hlim,
                 okp ? "CERTIFIED PASS" : pack_fail ? "NOT A PASS (a record could not carry P and N: the cfg id does not fit 32 bits)" :
                 incomplete ? "NOT A PASS (marked stop without a sealed successor)" : !pubp ? "UNCERTIFIED (no chunks: -C PUBLOG not given)" :
                 "NOT A PASS (chunks sealed 0, or a refuse / discard / wait, or no sealed entry went through the cover test)");
        if (pubp) printf("# tp3chk: offline section seq0 %llu of %u sections; chunks of other sections chain checked, not cell certified: %llu\n",
                         (unsigned long long)cell_sec, off_nsec, (unsigned long long)n_ch_other);
        summary(stdout);
        free(b);
        free(pb);
        if (pack_fail) return 7;                                /* C4: a record that could not carry P and N was not written: refused, never a pass */
        return (TP3CHK_MUT == 80 || okp) ? 0 : 6;
    }
}

int main(int argc, char **argv)
{
    setvbuf(stderr, NULL, _IOLBF, 4096);        /* whole lines: planner and checker write into one file */
    const char *outp = 0, *statp = 0, *casep = 0, *limp = 0, *pubp = 0;
    long cycle_us = 1000;
    int prio = 20, i, have_h = 0, rc;
    unsigned cidx = 0;
    uint64_t epoch = 0;
    double horizon = 0.0;
    /* the plain run (no -o, -O, -R) begins session.txt first of all, before anything can refuse the start: nothing of the run before stays */
    for (i = 1; i < argc && strcmp(argv[i], "-o") && strcmp(argv[i], "-O") && strcmp(argv[i], "-R"); i++) {}
    if (i >= argc) tp3_log_start(1);
    if (!cells_map()) { fprintf(stderr, "tp3chk: no memory for the cell table\n"); return 1; }
    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-o") && i + 1 < argc) outp = argv[++i];
        else if (!strcmp(argv[i], "-s") && i + 1 < argc) statp = argv[++i];
        else if (!strcmp(argv[i], "-c") && i + 1 < argc) cycle_us = atol(argv[++i]);
        else if (!strcmp(argv[i], "-p") && i + 1 < argc) prio = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-O") && i + 1 < argc) casep = argv[++i];
        else if (!strcmp(argv[i], "-i") && i + 1 < argc) cidx = (unsigned)atoi(argv[++i]);
        else if (!strcmp(argv[i], "-l") && i + 1 < argc) limp = argv[++i];
        else if (!strcmp(argv[i], "-e") && i + 1 < argc) epoch = strtoull(argv[++i], 0, 0);
        else if (!strcmp(argv[i], "-H") && i + 1 < argc) { horizon = atof(argv[++i]); have_h = 1; }
        else if (!strcmp(argv[i], "-C") && i + 1 < argc) pubp = argv[++i];
        else if (!strcmp(argv[i], "-S") && i + 1 < argc) { char *e; off_sec = strtoull(argv[++i], &e, 0); if (e == argv[i] || *e) { fprintf(stderr, "tp3chk: -S takes a chunk seq\n"); return 2; } off_sec_given = 1; }
        else if (!strcmp(argv[i], "-R") && i + 1 < argc) { char *e; unsigned long long v = strtoull(argv[++i], &e, 10); od_r = 1; od_cap = (*e == '\0' && v >= 1u && v <= 1000000u) ? (size_t)v : 0; }
        else if (!strcmp(argv[i], "-N") && i + 1 < argc) {      /* the declared stop period N (1 .. 24); the offline case header declares it too (port item 6); the launcher's -N is REQUIRED and is cross-checked. F4: strict */
            char *ne;
            long nn;
            const char *ns = argv[++i];
            if (have_n) { fprintf(stderr, "tp3chk: -N given twice\n"); return 2; }
            nn = strtol(ns, &ne, 10);
            if (*ns < '0' || *ns > '9' || *ne != '\0' || nn < 1 || nn > (long)CHK_NMAX) { fprintf(stderr, "tp3chk: -N '%s': a plain integer 1 .. 24 wanted\n", ns); return 2; }
            decl_n = (uint32_t)nn;
            have_n = 1;
        }
        else if (!strcmp(argv[i], "--period-ns") && i + 1 < argc) {
            if (have_p || strcmp(argv[++i], "333333")) return 2;
            have_p = exact_period = 1;
            decl_p_ns = 333333u;
            period_seconds = 333333.0 / 1000000000.0;
            record_bytes = 136u;
        }
        else if (!strcmp(argv[i], "-P") && i + 1 < argc) {      /* the declared servo period P in us (1 .. 65535); NO default, strict like -N */
            char *pe;
            long pp;
            const char *ps = argv[++i];
            if (have_p) { fprintf(stderr, "tp3chk: -P given twice\n"); return 2; }
            pp = strtol(ps, &pe, 10);
            if (*ps < '0' || *ps > '9' || *pe != '\0' || pp < 1 || pp > 65535) { fprintf(stderr, "tp3chk: -P '%s': a plain integer 1 .. 65535 (us) wanted\n", ps); return 2; }
            decl_p_us = (uint32_t)pp;
            decl_p_ns = decl_p_us * 1000u;
            period_seconds = (double)decl_p_us * 1e-6;
            have_p = 1;
        } else if (!strcmp(argv[i], "--dev")) dev_report_only = 1;
        else if (!strcmp(argv[i], "--old-rules")) dev_mode = 0;
        else { fprintf(stderr, "usage: tp3chk -N n -P us [-o OUT.chk] [-s STAT] [-c CYCLE_US] [-p PRIO] [-R CAPREC] [--dev]%s | tp3chk -N n -P us -O CASE.x1c [-i IDX] -l LIMITS [-e EPOCH] [-H HORIZON] [-C PUBLOG] -o OUT.chk\n",
                       ""
                       ); return 2; }
    }
    if (!casep && !have_p) {                                    /* online: the servo period of the machine file, by the reader of the planner */
        int exact;
        const uint32_t ns = tp3_ini_period_ns(&exact);
        if (exact) {
            exact_period = 1;
            decl_p_ns = 333333u;
            period_seconds = 333333.0 / 1000000000.0;
            record_bytes = 136u;
        } else if (ns % 1000u == 0u) {
            decl_p_us = ns / 1000u;
            decl_p_ns = ns;
            period_seconds = (double)decl_p_us * 1e-6;
        } else if (ns == 62500u) {
            decl_p_us = 62u;            /* for the record only, which holds whole microseconds */
            decl_p_ns = ns;
            period_seconds = 62500.0 / 1000000000.0;
        }
        have_p = decl_p_ns != 0u;
        if (!have_p) {
            const char *ini = getenv("INI_FILE_NAME");
            char txt[64];
            fprintf(stderr, "tp3chk: [EMCMOT]SERVO_PERIOD = %s cannot be used: whole microseconds from 100000 to 2000000 ns, 62500 or 333333\n",
                    ini && *ini && iniFindString(ini, "SERVO_PERIOD", "EMCMOT", txt, sizeof txt) == 0 ? txt : "(missing)");
            return 2;
        }
    }
    if (!casep && !have_n) {                                    /* online: the stop period of the machine file, by the reader of the planner; a shorter one is the stricter rule */
        double least;
        const int n = tp3_ini_stop_steps(decl_p_ns, &least);
        if (n < 1) {
            fprintf(stderr, "tp3chk: [TP3]DISCREPANCY_TIME cannot be kept: %g ms is the lowest value with this SERVO_PERIOD\n", least);
            return 2;
        }
        decl_n = (uint32_t)n;
        have_n = 1;
    }
    chk_turn = 1.0 / tp3_ini_unit_mm();
    if (!have_n) { fprintf(stderr, "tp3chk: -N n is required (the declared stop period 1 .. 24, no default): INVALID\n"); return 2; }
    if (!have_p) { fprintf(stderr, "tp3chk: -P us or --period-ns 333333 is required (the servo period of the run, no default): INVALID\n"); return 2; }
    if (cycle_us < 100 || cycle_us > 100000 || prio < 1 || prio > 98) { fprintf(stderr, "tp3chk: -c 100 .. 100000 us, -p 1 .. 98\n"); return 2; }
    if (od_cap > SIZE_MAX / record_bytes) return 2;
    od_cap *= record_bytes;
    plain_start = !casep && !outp && !od_r;
    tp3_log_note("tp3chk: mode %s\n", dev_report_only ? "DEVELOPMENT (only an incomplete safe stop refuses)" : dev_mode ? "STRICT" : "STRICT, OLD RULES");
    if (exact_period && (casep || outp || od_r) && (!outp || (!casep && !od_r))) {      /* online without -o and -R: the plain run, it writes nothing */
        fprintf(stderr, "tp3chk: exact-ns needs -o and an online -R capture\n");
        return 2;
    }
    if (od_r && (casep || !outp || od_cap == 0)) { fprintf(stderr, "tp3chk: -R CAPREC (1 .. 1000000 records) is online only and needs -o\n"); return 2; }
    if (casep && tp3_nrt_offline_enabled() &&
        tp3_nrt_start("tp3chk", TP3_NRT_CHECKER, (int)decl_n, 0, NULL)) return 1;
    if (od_r) { mallopt(M_TRIM_THRESHOLD, -1); mallopt(M_MMAP_MAX, 0); }   /* the heap never shrinks and malloc never maps */
    chk_eprec_setpath(outp); if (outp) {   /* the spill path is OUT.epr, opened only at the first spill */
        fo = fopen(outp, "wb");
        if (!fo) { perror(outp); return 1; }
        if (exact_period) {
            const uint32_t meta[2] = {1u, 136u};
            const uint64_t role[2] = {decl_p_ns, decl_n};
            if (*(const unsigned char *)meta != 1u ||
                fwrite("TP3CHKNS", 8, 1, fo) != 1 ||
                fwrite(meta, sizeof meta, 1, fo) != 1 ||
                fwrite(role, sizeof role, 1, fo) != 1 || fflush(fo)) return 8;
        }
    }
    if (od_r) {                                                 /* the record */
        char bp[4352];
        if (snprintf(bp, sizeof bp, "%s.bnd", outp) >= (int)sizeof bp || !(od_fb = fopen(bp, "w"))) { fprintf(stderr, "tp3chk: cannot open %s.bnd\n", outp); return 1; }
    }
    if (casep) {
        if (!limp || !outp) { fprintf(stderr, "tp3chk: offline needs -l LIMITS and -o OUT\n"); return 2; }
        rc = run_offline(casep, cidx, limp, epoch, horizon, have_h, pubp);
    } else {
        online = 1;
        rc = run_online(statp, cycle_us, prio);
    }
    if (fo && fclose(fo) != 0 && rc == 0) rc = 8;            /* a record file whose close failed is never rc 0 (the report was written before; its wfail covers fflush) */
    chk_eprec_close(); if (od_fb) fclose(od_fb);
    if (pack_fail && rc == 0) rc = 7;
    if (rc == 0 && dev_mode && dev_n[1] + dev_n[2] + dev_n[3] != 0u && n_ch_ref + n_ce_ref + n_st_ref == 0u) rc = 9;                           /* C4: never rc 0 after a record that could not carry P and N */
    return rc;
}
