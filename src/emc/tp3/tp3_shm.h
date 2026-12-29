/********************************************************************
* Description: tp3_shm.h
*   Shared memory between the tp3mod RT module and its user processes (the notes of the project architecture A.2), S0 layout: four
*   rtapi_shmem segments (tp3_seg.h: Seg-I, Seg-C, Seg-S; tp3_segv.h: Seg-V). This file adds the K blocks of Seg-S (X1 verdict
*   log and status, X2 play log and status, X3 status and x3_ctl) that RT, the replay producer and the readers use; the checker
*   never includes this file (2b s.2 proof (c)): it reads only the part of Seg-S that tp3_seg.h defines.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TP3_SHM_H
#define TP3_SHM_H

#include "tp3_seg.h"
#include "tp3_x1.h"                      /* X1: steps ring, cell ring, verdict log, status block (version 6) */
#include "tp3_x2.h"                      /* X2: play log, status block 2 (version 7); tp3_x2.h includes tp3_x1.h only (no cycle, X2-SPEC.r3 s.2.8) */
#include "tp3_x3.h"                      /* X3: status block 3, x3_ctl (version 8); tp3_x3.h includes tp3_x2.h only (no cycle) */

/* the K blocks at the end of Seg-S (tp3_seg_s.rt), in the order and alignment of the K segment's tail */
typedef struct {
    tp3_x1_log x1_log;
    tp3_x1_status x1_status;
    /* X2 (X2-SPEC.r3 s.2.7; test tree): RT -> reader play log (524,416 B) and status block 2 (128 B), after the X1 blocks */
    tp3_x2_plog x2_plog;
    tp3_x2_status x2_stat;
    /* X3 (test tree): RT -> reader status block 3 (256 B) and x3_ctl (64 B, the stream epoch xe), after X2's blocks */
    tp3_x3_status x3_stat;
    tp3_x3_ctl x3_ctl;
} tp3_seg_s_rt;

static inline tp3_seg_s_rt *tp3_seg_s_rt_of(tp3_seg_s *s)
{
    return (tp3_seg_s_rt *)(void *)s->rt;
}

/* layout checks (X2-SPEC.r3 s.2.2 [E-9] as replaced by erratum E3-4, V-029 FIX-1), now on the K blocks of Seg-S. __builtin_offsetof, so that no
 * libc header enters the RT build (tp3_port.h rule). */
_Static_assert(sizeof(tp3_seg_s_rt) == TP3_SEG_S_RT_BYTES, "TP3_SEG_S_RT_BYTES must equal the K blocks of Seg-S");
_Static_assert(__builtin_offsetof(tp3_seg_s_rt, x2_plog) % 64u == 0u, "x2_plog must start on a 64-byte boundary");
_Static_assert(__builtin_offsetof(tp3_seg_s_rt, x2_stat) == __builtin_offsetof(tp3_seg_s_rt, x2_plog) + 524416u, "x2_stat must follow the 524,416 B play-log block directly");
_Static_assert(__builtin_offsetof(tp3_seg_s_rt, x3_stat) == __builtin_offsetof(tp3_seg_s_rt, x2_stat) + 128u, "x3_stat must follow the 128 B status block 2 directly");
_Static_assert(__builtin_offsetof(tp3_seg_s_rt, x3_ctl) == __builtin_offsetof(tp3_seg_s_rt, x3_stat) + 256u, "x3_ctl must follow the 256 B status block 3 directly");
_Static_assert(sizeof(tp3_seg_s_rt) == __builtin_offsetof(tp3_seg_s_rt, x3_ctl) + 64u, "the K blocks end with the 64 B x3_ctl (no tail padding)");

#endif
