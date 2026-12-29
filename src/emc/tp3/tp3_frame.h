/* tp3_frame.h: THE ZERO POINT OF A LONG PATH GOES ALONG (ring step R-D).
 * A position s is the way since the last stop. A double carries it exactly enough up to TP3_S_LOCAL_BOUND (35,149 mm or degrees), but a path without a stop may be longer.
 * Stock has no such limit: every segment of tp.c counts its own way from 0. Here the zero follows in steps of TP3_S_FRAME, and never goes back:
 *   chunks   the first chunk behind one that ends at or beyond TP3_S_WRAP starts TP3_S_FRAME lower (tp3_next_s0). Its rows and cells carry the same numbers.
 *   steps    the producer goes on TP3_S_FRAME lower at the first block head at or beyond TP3_S_MOVE. Every record of an open job names the frame of its numbers (TP3_X1_FRAME, mod 64).
 *   readers  keep everything in the numbers of the step they are at. A step with the next frame: all they keep goes down by TP3_S_FRAME. A chunk or cell of the frame before goes down when it comes in;
 *            one of a frame ahead waits until the steps are there.
 * Lowering a number of TP3_S_FRAME / 2 or more by TP3_S_FRAME is exact, so an end between two frames is the same double on both sides, TP3_S_FRAME apart. No number exceeds TP3_S_WRAP + TP3_S_PIECE. */
#ifndef TP3_FRAME_H
#define TP3_FRAME_H
#ifndef TP3_S_FRAME                             /* a test build makes it short */
#define TP3_S_FRAME 16384.0
#endif
#define TP3_S_WRAP (2.0 * TP3_S_FRAME)
#define TP3_S_PIECE (0.0625 * TP3_S_FRAME)      /* no chunk of a line or an arc is longer */
#define TP3_S_MOVE (TP3_S_FRAME + 3.0 * TP3_S_PIECE)    /* so the two rows behind the step keep numbers above 0; a rest at the end of the known rows of a frame lies at WRAP - 5 PIECE at least, far beyond it */
/* the start of a chunk behind one that ends at prev_s1, bit for bit */
static inline double tp3_next_s0(int prev_stop_end, double prev_s1)
{
    return prev_stop_end == 1 ? 0.0 : prev_s1 >= TP3_S_WRAP ? prev_s1 - TP3_S_FRAME : prev_s1;
}
/* a cell starts where the one before it ends (1), or TP3_S_FRAME below that when its chunk is the first of the next frame (2); 0 = neither */
static inline int tp3_s_follows(double prev_s1, double s0)
{
    return s0 == prev_s1 ? 1 : prev_s1 >= TP3_S_WRAP && s0 == prev_s1 - TP3_S_FRAME ? 2 : 0;
}
#endif
