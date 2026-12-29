/********************************************************************
* Description: tp3_segv.h
*   S0 (SPLIT-DESIGN part 2a fix 1 / fix 7, part 2b B1, part2-errata s.2): Seg-V, the SEALED segment. The checker (tp3chk) is its
*   only writer of content (the sealed chunk, step and cell rings and the stamp); RT reads content only through validated copies and
*   writes only the three cons lines. INCLUDED BY tp3mod's objects AND tp3chk ONLY: neither producer (tp3planner, s0pub) includes this
*   file, so neither holds the key (2b s.3; checked by the .d files and objdump, errata E4).
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TP3_SEGV_H
#define TP3_SEGV_H

#include "tp3_seg.h"

#define TP3_SEG_V_KEY 0x54503256         /* "TP3V" */

/* the refresh stamp (2a s.4 as the errata s.2 replace it), 16 words, written by the checker: W0 seq first, then a release fence, W1 .. W14,
 * a release fence, W15 = seq last. W1 epoch (xe) | W2 cfg_id | W3 L | W4 g_first | W5 g_last | W6 serial (strictly increasing) |
 * W7 digest D = word hash over the W11 (hash) word of each packet g_first .. g_last as the checker sealed it | W8 stamp hash over
 * W1 .. W7, W9, W10, W11 (in that order; format version 11) | W9 snap_ns: the checker's CLOCK_MONOTONIC just before it read RT's snapshot |
 * W10 pub_ns: just before the release of W0 | W11 snap_tick: sn[TP3_SN_TICK] of the snapshot judged (0 up to format version 10) |
 * W12 .. W14 0 | W15 seq */
typedef struct { _Atomic uint64_t w[16]; } __attribute__((aligned(64))) tp3_stamp;

typedef struct {
    tp3_seg_hdr h;
    tp3_ring chunks;                     /* sealed line chunks: checker -> RT executor */
    tp3_x1_steps steps;                  /* sealed steps: checker -> RT X1; its hb word is the JUDGE REFUSAL WORD of the notes (see tp3_x1_shm.h), no layout change */
    tp3_x1_cells cells;                  /* sealed cells: checker -> RT X1 (load_cell) */
    tp3_stamp stamp;                     /* checker -> RT X3 (B7, shadow) */
} tp3_seg_v;

_Static_assert(sizeof(tp3_stamp) == 128u && __builtin_offsetof(tp3_seg_v, stamp) % 64u == 0u, "Seg-V: the stamp is two cache lines of its own");
/* v13: chunk ring 864,448 B (512 slots), steps at 864,512, the cell ring is 2048 cells at 3,060,096; the stamp follows it at 3,060,096 + 131,200 = 3,191,296 and Seg-V ends at 3,191,424 B (source-derived, 64-byte aligned both; v12: 2,627,968 / 2,693,632 / 2,693,760) */
_Static_assert(__builtin_offsetof(tp3_seg_v, steps) == 938240u && __builtin_offsetof(tp3_seg_v, cells) == 3133824u && __builtin_offsetof(tp3_seg_v, stamp) == 3265024u && sizeof(tp3_seg_v) == 3265152u, "Seg-V v13: steps at 938,240, cells at 3,133,824, stamp at 3,265,024, 3,265,152 B (was 864,512 / 3,060,096 / 3,191,296 / 3,191,424)");
#endif
