/********************************************************************
* Description: tpn_geom.h
*   Geometry, blend and limit-projection types of the tpnext planner,
*   for the vendored tpn_geom.c.
*
*   Vendored from grandixximo/linuxcnc branch tpnext-ma @ 7e141aae4d
*   (src/emc/tpnext/tpn.h, author Luca Toniolo): only the declarations
*   tpn_geom.c defines and uses are kept here; the tpnext queue and
*   controller state are not part of TP3. TPN_NJ is fixed locally
*   because upstream tp.h has no TP_KINS_MAX_JOINTS.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TPN_GEOM_H
#define TPN_GEOM_H

#include <posemath.h>
#include <emcpose.h>

#define TPN_NAX 9
#define TPN_NJ 16
#define TPN_BIG 1e30
#define TPN_TINY 1e-12

typedef struct {
    double v[TPN_NAX];
} tpn_vec;

/* hard limits of one piece, in path units: velocity cap, tangential
 * acceleration and tangential jerk */
typedef struct {
    double V, A, J;
} tpn_lim;

/* per axis limits */
typedef struct {
    double vel[TPN_NAX];
    double acc[TPN_NAX];
    double jerk[TPN_NAX];
} tpn_axlim;

/* per joint limits, for kinematics other than the identity */
typedef struct {
    int n;
    double vel[TPN_NJ];
    double acc[TPN_NJ];
    double jerk[TPN_NJ];
} tpn_jlim;

/* bounds of the joint derivatives per unit s over a piece: q' by G,
 * q'' by r G1s + G1u and q''' by r^2 G2s + r G2m + G2u, for a blend
 * part scaled by r (1 elsewhere) */
typedef struct {
    double G[TPN_NJ];
    double G1s[TPN_NJ], G1u[TPN_NJ];
    double G2s[TPN_NJ], G2m[TPN_NJ], G2u[TPN_NJ];
} tpn_jb;

enum { TPN_LINE = 1, TPN_ARC = 2 };

typedef struct {
    int type;
    tpn_vec p0, p1;         /* start and end pose */
    double L;               /* length of the path parameter */
    tpn_vec g;              /* rate of the linearly moving axes per unit s */
    /* arc, xyz part */
    PmCartesian center, rTan, rPerp, rHelix;
    double radius, spiral, angle;
    int flat;               /* a circle, no spiral, helix or other axes */
} tpn_geom;

/* a blend is followed in TPN_NSUB parts of equal length, each with its
 * own limits, so that only the sharpest part runs at the lowest speed */
#define TPN_NSUB 6

/*  (v28 Series 5): blend record, power basis in tau = sigma / H, sigma in [0, H]. Rows 0..5 are the quintic; rows 6 and 7 are the degree-7 widening (bdeg in tp3_piece names the degree).
 * A quintic carries literal +0.0 in rows 6 and 7. */
typedef struct {
    double c[8][TPN_NAX];
    double H;
} tpn_blend;

/* geometry */
void tpnVecFromPose(tpn_vec *v, EmcPose const *p);
void tpnPoseFromVec(EmcPose *p, tpn_vec const *v);
int tpnLineInit(tpn_geom *g, EmcPose const *start, EmcPose const *end);
/* the chord between the world ends of a point-to-point move whose joint
 * space distance is L */
void tpnChordInit(tpn_geom *g, EmcPose const *start, EmcPose const *end, double L);
int tpnArcInit(tpn_geom *g, EmcPose const *start, EmcPose const *end,
        PmCartesian const *center, PmCartesian const *normal, int turn);
void tpnGeomEval(tpn_geom const *g, double u, tpn_vec *p, tpn_vec *d1, tpn_vec *d2);
void tpnGeomBounds(tpn_geom const *g, tpn_vec *G, tpn_vec *G1, tpn_vec *G2);
/* the move's own formula at u = L, without tpnGeomEval's snap to p1 (TP3 C4: RT checks the two agree) */
void tpnGeomEnd(tpn_geom const *g, tpn_vec *p);
/* distance from q to the move, each axis scaled by its weight in w */
double tpnGeomDist(tpn_geom const *g, tpn_vec const *q, tpn_vec const *w);

void tpnBlendInit(tpn_blend *b, double H, tpn_vec const *p0, tpn_vec const *d0,
        tpn_vec const *dd0, tpn_vec const *p1, tpn_vec const *d1, tpn_vec const *dd1);
/* the degree-7 blend h7 between two lines: from p0, h before their corner, along the first line's rate t0, to h behind it along t1 (H = 2h) */
void tpnBlendInit7(tpn_blend *b, double h, tpn_vec const *p0, tpn_vec const *t0, tpn_vec const *t1);
void tpnBlendEval(tpn_blend const *b, double sigma, tpn_vec *p, tpn_vec *d1);
void tpnBlendBounds(tpn_blend const *b, tpn_vec *G, tpn_vec *G1, tpn_vec *G2);
/* the part of b between tau = t0 and t1 as a blend of its own */
void tpnBlendPart(tpn_blend const *b, double t0, double t1, tpn_blend *part);
void tpnBlendEval7(tpn_blend const *b, double sigma, tpn_vec *p, tpn_vec *d1);
void tpnBlendBounds7(tpn_blend const *b, tpn_vec *G, tpn_vec *G1, tpn_vec *G2);
void tpnBlendPart7(tpn_blend const *b, double t0, double t1, tpn_blend *part);

/* limits */
/* limits of a piece whose speed is also capped at vcap, for the
 * programmed feed vwant */
void tpnLimits(tpn_axlim const *ax, tpn_vec const *G, tpn_vec const *G1,
        tpn_vec const *G2, double vcap, double vwant, tpn_lim *lim);
/* the same in two steps, for pieces whose G1 and G2 scale by r and r^2:
 * the speed caps from the unscaled bounds, which scale by 1 / sqrt(r)
 * (V2) and r^(-2/3) (V3), then the limits at a speed V. V2 and V3 leave
 * the rest of the limits for speed changes along the path; V2max and
 * V3max leave less, taken only as far as the programmed feed needs. */
typedef struct {
    double Vg, V2, V3, V2max, V3max;
    double scale;           /* share of the curvature caps taken, 1 but at corners */
    int curved;
} tpn_caps;
void tpnLimitCaps(tpn_axlim const *ax, tpn_vec const *G, tpn_vec const *G1,
        tpn_vec const *G2, tpn_caps *caps);
/* speed cap of the curvature of a piece scaled by r, for the feed vwant */
double tpnCurveCap(tpn_caps const *caps, double r, double vwant);
void tpnLimitsAt(tpn_axlim const *ax, tpn_vec const *G, tpn_vec const *G1,
        tpn_vec const *G2, double r, double V, int curved, tpn_lim *lim);

/* the caps of the axes at r merged with those of the joints at r, as
 * caps of scale 1 */
void tpnLimitCapsJ(tpn_caps const *axcaps, double r, tpn_jlim const *jl, tpn_jb const *jb,
        tpn_caps *caps);
/* lower lim->A and lim->J to what the joints leave at V */
void tpnJointLimitsAt(tpn_jlim const *jl, tpn_jb const *jb, double r, double V, int curved,
        tpn_lim *lim);

/* one dimensional jerk limited profile helpers */
double tpnBrakeDist(double v0, double a0, double vt, double A, double J);
/* duration of the speed change dv with zero acceleration at both ends */
double tpnRampTime(double dv, double A, double J);
/* distance of that change from v0 to v1 */
double tpnRampDist(double v0, double v1, double A, double J);

#endif
