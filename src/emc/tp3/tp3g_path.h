/* tp3g_path.h: THE PATH AS THE CALCULATION AXIS BY AXIS READS IT. The first, second and third derivative of the nine axes by the way, at a place of one piece of the path; the piece is the one that
 * goes to realtime and to the checker, so all three see the same curve. Behind and in front of a border the pieces on both sides have values of their own: the caller asks each side. nRT only */
#ifndef TP3G_PATH_H
#define TP3G_PATH_H
#include "tpn_geom.h"
#include "tp3_ring.h"

typedef struct { double r1[TPN_NAX], r2[TPN_NAX], r3[TPN_NAX]; } tp3g_der;

/* u = the parameter of the piece (q->u0 + way from its start). 0 = the piece has no such curve (a tap, no piece): the job is not one for limits axis by axis */
int tp3g_path_der(const tp3_piece *q, double u, tp3g_der *o);
/* the axes that move on the piece, one bit each */
unsigned tp3g_path_axes(const tp3_piece *q);
/* 1 = the way is a measure for every axis that moves on the piece: no turning axis (A, B, C), and U, V and W nowhere farther than the path is long (a gantry whose W goes with Z, a wire whose U and V go with X and Y).
 * A thousandth of a millimetre of X on which another axis makes a whole move of its own is none: limits axis by axis are not made for such a piece */
int tp3g_path_plain(const tp3_piece *q);

#endif
