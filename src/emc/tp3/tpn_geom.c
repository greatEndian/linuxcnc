/********************************************************************
* Description: tpn_geom.c
*   Geometry, blends and limit projection for the tpnext planner.
*
*   Vendored from grandixximo/linuxcnc branch tpnext-ma @ 7e141aae4d,
*   src/emc/tpnext/tpn_geom.c, author Luca Toniolo. Changed here: the
*   header name; PmCartesian components are copied into double[3]
*   before they are indexed (indexing past &c.x is out of bounds in C;
*   cppcheck objectIndex, which the tree's CI treats as an error); and in
*   tpnLimitsAt / tpnJointLimitsAt a piece that is not curved at r = 1
*   gets its cross term 3 V A g1 charged to the jerk (with the fj < 1
*   guard alone, rounding noise in g1 scaled by r went unbudgeted: 3e-5
*   of the jerk limit on a collinear blend, TP3 test_blend).
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#include <rtapi_math.h>
#include "tpn_geom.h"

#define TPN_BIG 1e30

void tpnVecFromPose(tpn_vec *v, EmcPose const *p)
{
    v->v[0] = p->tran.x;
    v->v[1] = p->tran.y;
    v->v[2] = p->tran.z;
    v->v[3] = p->a;
    v->v[4] = p->b;
    v->v[5] = p->c;
    v->v[6] = p->u;
    v->v[7] = p->v;
    v->v[8] = p->w;
}

void tpnPoseFromVec(EmcPose *p, tpn_vec const *v)
{
    p->tran.x = v->v[0];
    p->tran.y = v->v[1];
    p->tran.z = v->v[2];
    p->a = v->v[3];
    p->b = v->v[4];
    p->c = v->v[5];
    p->u = v->v[6];
    p->v = v->v[7];
    p->w = v->v[8];
}

static double norm3(double const *x)
{
    return sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
}

/* feed length the way RS274NGC defines it: XYZ if XYZ moves, else UVW,
 * else ABC */
static double feedLength(tpn_vec const *d)
{
    double l = norm3(&d->v[0]);
    if (l > 1e-9) {
        return l;
    }
    l = norm3(&d->v[6]);
    if (l > 1e-9) {
        return l;
    }
    return norm3(&d->v[3]);
}

int tpnLineInit(tpn_geom *g, EmcPose const *start, EmcPose const *end)
{
    tpn_vec d;
    int i;
    g->type = TPN_LINE;
    g->flat = 0;
    tpnVecFromPose(&g->p0, start);
    tpnVecFromPose(&g->p1, end);
    for (i = 0; i < TPN_NAX; i++) {
        d.v[i] = g->p1.v[i] - g->p0.v[i];
    }
    g->L = feedLength(&d);
    if (g->L <= 1e-9) {
        return -1;
    }
    for (i = 0; i < TPN_NAX; i++) {
        g->g.v[i] = d.v[i] / g->L;
    }
    return 0;
}

void tpnChordInit(tpn_geom *g, EmcPose const *start, EmcPose const *end, double L)
{
    int i;
    g->type = TPN_LINE;
    g->flat = 0;
    tpnVecFromPose(&g->p0, start);
    tpnVecFromPose(&g->p1, end);
    g->L = L;
    for (i = 0; i < TPN_NAX; i++) {
        g->g.v[i] = (g->p1.v[i] - g->p0.v[i]) / L;
    }
}

int tpnArcInit(tpn_geom *g, EmcPose const *start, EmcPose const *end,
        PmCartesian const *center, PmCartesian const *normal, int turn)
{
    PmCircle c;
    double helix;
    int i;
    g->type = TPN_ARC;
    tpnVecFromPose(&g->p0, start);
    tpnVecFromPose(&g->p1, end);
    if (pmCircleInit(&c, &start->tran, &end->tran, center, normal, turn)) {
        return -1;
    }
    if (c.radius <= 1e-9 || c.angle <= 1e-9) {
        return -1;
    }
    g->center = c.center;
    g->rTan = c.rTan;
    g->rPerp = c.rPerp;
    g->rHelix = c.rHelix;
    g->radius = c.radius;
    g->spiral = c.spiral;
    g->angle = c.angle;
    pmCartMag(&c.rHelix, &helix);
    double arc = c.angle * (c.radius + 0.5 * c.spiral);
    g->L = sqrt(arc * arc + helix * helix);
    if (g->L <= 1e-9) {
        return -1;
    }
    for (i = 0; i < 3; i++) {
        g->g.v[i] = 0.0;
    }
    g->flat = fabs(c.spiral) < 1e-12 && helix < 1e-12;
    for (i = 3; i < TPN_NAX; i++) {
        g->g.v[i] = (g->p1.v[i] - g->p0.v[i]) / g->L;
        if (g->g.v[i] != 0.0) {
            g->flat = 0;
        }
    }
    return 0;
}

void tpnGeomEval(tpn_geom const *g, double u, tpn_vec *p, tpn_vec *d1, tpn_vec *d2)
{
    int i;
    if (u >= g->L && p) {
        *p = g->p1;
        p = 0;
    }
    if (g->type == TPN_LINE) {
        for (i = 0; i < TPN_NAX; i++) {
            if (p) {
                p->v[i] = g->p0.v[i] + g->g.v[i] * u;
            }
            if (d1) {
                d1->v[i] = g->g.v[i];
            }
            if (d2) {
                d2->v[i] = 0.0;
            }
        }
        return;
    }
    double k = g->angle / g->L;
    double phi = k * u;
    double cs = cos(phi), sn = sin(phi);
    double R = g->radius;
    double r = R + g->spiral * phi / g->angle;
    double rp = g->spiral / g->angle;
    double const rt[3] = {g->rTan.x, g->rTan.y, g->rTan.z};
    double const rq[3] = {g->rPerp.x, g->rPerp.y, g->rPerp.z};
    double const rh[3] = {g->rHelix.x, g->rHelix.y, g->rHelix.z};
    double const ce[3] = {g->center.x, g->center.y, g->center.z};
    for (i = 0; i < 3; i++) {
        double dir = (rt[i] * cs + rq[i] * sn) / R;
        double dirp = (-rt[i] * sn + rq[i] * cs) / R;
        if (p) {
            p->v[i] = ce[i] + r * dir + rh[i] * phi / g->angle;
        }
        if (d1) {
            d1->v[i] = k * (rp * dir + r * dirp + rh[i] / g->angle);
        }
        if (d2) {
            d2->v[i] = k * k * (2.0 * rp * dirp - r * dir);
        }
    }
    for (i = 3; i < TPN_NAX; i++) {
        if (p) {
            p->v[i] = g->p0.v[i] + g->g.v[i] * u;
        }
        if (d1) {
            d1->v[i] = g->g.v[i];
        }
        if (d2) {
            d2->v[i] = 0.0;
        }
    }
}

void tpnGeomEnd(tpn_geom const *g, tpn_vec *p)
{
    int i;
    if (g->type == TPN_LINE) {
        for (i = 0; i < TPN_NAX; i++) {
            p->v[i] = g->p0.v[i] + g->g.v[i] * g->L;
        }
        return;
    }
    double phi = g->angle;
    double cs = cos(phi), sn = sin(phi);
    double R = g->radius;
    double r = R + g->spiral;
    double const rt[3] = {g->rTan.x, g->rTan.y, g->rTan.z};
    double const rq[3] = {g->rPerp.x, g->rPerp.y, g->rPerp.z};
    double const rh[3] = {g->rHelix.x, g->rHelix.y, g->rHelix.z};
    double const ce[3] = {g->center.x, g->center.y, g->center.z};
    for (i = 0; i < 3; i++) {
        p->v[i] = ce[i] + r * (rt[i] * cs + rq[i] * sn) / R + rh[i];
    }
    for (i = 3; i < TPN_NAX; i++) {
        p->v[i] = g->p0.v[i] + g->g.v[i] * g->L;
    }
}

/* per axis bounds of |dP/ds|, |d2P/ds2|, |d3P/ds3| over the whole move */
void tpnGeomBounds(tpn_geom const *g, tpn_vec *G, tpn_vec *G1, tpn_vec *G2)
{
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        G->v[i] = fabs(g->g.v[i]);
        G1->v[i] = 0.0;
        G2->v[i] = 0.0;
    }
    if (g->type != TPN_ARC) {
        return;
    }
    double k = g->angle / g->L;
    double R = g->radius;
    double rmax = R + fmax(0.0, g->spiral);
    double rp = fabs(g->spiral / g->angle);
    double const rt[3] = {g->rTan.x, g->rTan.y, g->rTan.z};
    double const rq[3] = {g->rPerp.x, g->rPerp.y, g->rPerp.z};
    double const rh[3] = {g->rHelix.x, g->rHelix.y, g->rHelix.z};
    for (i = 0; i < 3; i++) {
        double m = sqrt(rt[i] * rt[i] + rq[i] * rq[i]) / R;
        G->v[i] = k * (rp * m + rmax * m + fabs(rh[i]) / g->angle);
        G1->v[i] = k * k * (2.0 * rp * m + rmax * m);
        G2->v[i] = k * k * k * (3.0 * rp * m + rmax * m);
    }
}

static double weightedDist2(tpn_vec const *p, tpn_vec const *q, tpn_vec const *w)
{
    double s = 0.0;
    int i;
    for (i = 0; i < TPN_NAX; i++) {
        double e = (q->v[i] - p->v[i]) * w->v[i];
        s += e * e;
    }
    return s;
}

/* Newton steps on the squared distance from u, kept inside [0, L] */
static double refineDist2(tpn_geom const *g, tpn_vec const *q, tpn_vec const *w, double u)
{
    tpn_vec p, d1, d2;
    int k, i;
    for (k = 0; k < 6; k++) {
        double f1 = 0.0, f2 = 0.0;
        tpnGeomEval(g, u, &p, &d1, &d2);
        for (i = 0; i < TPN_NAX; i++) {
            double w2 = w->v[i] * w->v[i];
            double e = p.v[i] - q->v[i];
            f1 += w2 * e * d1.v[i];
            f2 += w2 * (d1.v[i] * d1.v[i] + e * d2.v[i]);
        }
        if (f2 <= TPN_TINY) {
            break;
        }
        double un = fmin(g->L, fmax(0.0, u - f1 / f2));
        if (fabs(un - u) < 1e-12 * g->L) {
            u = un;
            break;
        }
        u = un;
    }
    tpnGeomEval(g, u, &p, 0, 0);
    return weightedDist2(&p, q, w);
}

double tpnGeomDist(tpn_geom const *g, tpn_vec const *q, tpn_vec const *w)
{
    double best = fmin(weightedDist2(&g->p0, q, w), weightedDist2(&g->p1, q, w));
    int i;
    if (g->type == TPN_LINE) {
        /* the line is linear in every axis, so is its weighted projection */
        double t = 0.0, L2 = 0.0;
        for (i = 0; i < TPN_NAX; i++) {
            double w2 = w->v[i] * w->v[i];
            t += w2 * (q->v[i] - g->p0.v[i]) * g->g.v[i];
            L2 += w2 * g->g.v[i] * g->g.v[i];
        }
        if (L2 > TPN_TINY) {
            tpn_vec p;
            tpnGeomEval(g, fmin(g->L, fmax(0.0, t / L2)), &p, 0, 0);
            best = fmin(best, weightedDist2(&p, q, w));
        }
        return sqrt(best);
    }
    /* start from the angle of q around the arc axis on every turn, then
     * refine on the weighted distance */
    double const rt[3] = {g->rTan.x, g->rTan.y, g->rTan.z};
    double const rq[3] = {g->rPerp.x, g->rPerp.y, g->rPerp.z};
    double const ce[3] = {g->center.x, g->center.y, g->center.z};
    double x = 0.0, y = 0.0, d2 = 0.0;
    for (i = 0; i < 3; i++) {
        double d = q->v[i] - ce[i];
        x += d * rt[i];
        y += d * rq[i];
        d2 += d * d;
    }
    double phi = atan2(y, x);
    if (phi < 0.0) {
        phi += 2.0 * M_PI;
    }
    if (g->flat && w->v[0] == w->v[1] && w->v[1] == w->v[2]) {
        /* a circle in XYZ weighted alike, the other axes fixed: the
         * nearest point is at the angle of q if the arc reaches it */
        if (phi <= g->angle) {
            double R = g->radius;
            double rho2 = (x * x + y * y) / (R * R);
            double rho = sqrt(rho2);
            double e = (rho - R) * (rho - R) + fmax(d2 - rho2, 0.0);
            double s = e * w->v[0] * w->v[0];
            for (i = 3; i < TPN_NAX; i++) {
                double f = (q->v[i] - g->p0.v[i]) * w->v[i];
                s += f * f;
            }
            best = fmin(best, s);
        }
        return sqrt(best);
    }
    for (; phi <= g->angle + M_PI; phi += 2.0 * M_PI) {
        best = fmin(best, refineDist2(g, q, w, fmin(g->L, phi * g->L / g->angle)));
    }
    /* H6: with the angular axes moving along the arc and a very large weight on them (angular tolerance 0), the
     * nearest point is where the angles match, wherever that lies on the arc, not near the angle of q around the arc
     * axis (a q just behind the start of the arc is never tried above). The squared distance is then nearly
     * quadratic in u, so Newton finds it from any start: try a few spread along the arc. The value is always the
     * distance of a point of the arc, so more starts can only find a smaller (truer) one. */
    for (i = 3; i < TPN_NAX; i++) {
        if (g->g.v[i] != 0.0) {
            int k;
            for (k = 0; k <= 8; k++) {
                best = fmin(best, refineDist2(g, q, w, g->L * k / 8.0));
            }
            break;
        }
    }
    return sqrt(best);
}

/* Quintic Hermite from (p0, d0, dd0) to (p1, d1, dd1), derivatives taken
 * with respect to sigma, sigma in [0, H]. The large terms are cancelled first,
 * once for all three coefficients (e, f, g): what rounding leaves in them drops
 * out of place, direction and bend at the end. Written out one by one, the bend
 * at the end was off by more than a join allows where an axis turns by many
 * degrees on very little way. */
void tpnBlendInit(tpn_blend *b, double H, tpn_vec const *p0, tpn_vec const *d0,
        tpn_vec const *dd0, tpn_vec const *p1, tpn_vec const *d1, tpn_vec const *dd1)
{
    int i;
    b->H = H;
    for (i = 0; i < TPN_NAX; i++) {
        double D = p1->v[i] - p0->v[i];
        double v0 = H * d0->v[i], v1 = H * d1->v[i];
        double a0 = H * H * dd0->v[i], a1 = H * H * dd1->v[i];
        double e = D - v0 - 0.5 * a0, f = v1 - v0 - a0, g = a1 - a0;
        b->c[0][i] = p0->v[i];
        b->c[1][i] = v0;
        b->c[2][i] = 0.5 * a0;
        b->c[3][i] = 10.0 * e - 4.0 * f + 0.5 * g;
        b->c[4][i] = -15.0 * e + 7.0 * f - g;
        b->c[5][i] = 6.0 * e - 3.0 * f + 0.5 * g;
        b->c[6][i] = 0.0;                       /* a quintic carries literal +0.0 in the two widened rows */
        b->c[7][i] = 0.0;
    }
}

void tpnBlendEval(tpn_blend const *b, double sigma, tpn_vec *p, tpn_vec *d1)
{
    double t = sigma / b->H;
    int i;
    if (t < 0.0) {
        t = 0.0;
    } else if (t > 1.0) {
        t = 1.0;
    }
    for (i = 0; i < TPN_NAX; i++) {
        double const *c[6] = {&b->c[0][i], &b->c[1][i], &b->c[2][i],
                              &b->c[3][i], &b->c[4][i], &b->c[5][i]};
        if (p) {
            p->v[i] = *c[0] + t * (*c[1] + t * (*c[2] + t * (*c[3] + t * (*c[4] + t * *c[5]))));
        }
        if (d1) {
            d1->v[i] = (*c[1] + t * (2.0 * *c[2] + t * (3.0 * *c[3] + t * (4.0 * *c[4] + t * 5.0 * *c[5])))) / b->H;
        }
    }
}

/* Bounds from the Bernstein coefficients of the derivatives: a polynomial
 * on [0, 1] stays inside the hull of its Bernstein coefficients. */
void tpnBlendBounds(tpn_blend const *b, tpn_vec *G, tpn_vec *G1, tpn_vec *G2)
{
    int i, k;
    double H = b->H;
    for (i = 0; i < TPN_NAX; i++) {
        double c1 = b->c[1][i], c2 = b->c[2][i], c3 = b->c[3][i], c4 = b->c[4][i], c5 = b->c[5][i];
        if (c1 == 0.0 && c2 == 0.0 && c3 == 0.0 && c4 == 0.0 && c5 == 0.0) {
            G->v[i] = G1->v[i] = G2->v[i] = 0.0;
            continue;
        }
        /* the Bernstein coefficients of each derivative straight from its own power coefficients (TP3): taking
         * differences of the position's coefficients cancels the pose itself, about 1e-16 |p| per coefficient,
         * which a micron blend's H^3 turns into a bound up to ~2e-8 short of the derivative it bounds */
        double a0 = c1, a1 = 2.0 * c2, a2 = 3.0 * c3, a3 = 4.0 * c4, a4 = 5.0 * c5;       /* first, degree 4 */
        double d1[5] = { a0, a0 + a1 / 4.0, a0 + a1 / 2.0 + a2 / 6.0, a0 + 3.0 * a1 / 4.0 + a2 / 2.0 + a3 / 4.0,
                         a0 + a1 + a2 + a3 + a4 };
        double e0 = 2.0 * c2, e1 = 6.0 * c3, e2 = 12.0 * c4, e3 = 20.0 * c5;              /* second, degree 3 */
        double d2[4] = { e0, e0 + e1 / 3.0, e0 + 2.0 * e1 / 3.0 + e2 / 3.0, e0 + e1 + e2 + e3 };
        double f0 = 6.0 * c3, f1 = 24.0 * c4, f2 = 60.0 * c5;                           /* third, degree 2 */
        double d3[3] = { f0, f0 + f1 / 2.0, f0 + f1 + f2 };
        double m1 = 0.0, m2 = 0.0, m3 = 0.0;
        /* d1[0] alone is a raw input. A signaling NaN here is quieted by
         * the original fmax; all following first-derivative terms then contain NaN. */
        if (__builtin_isnan(c1)) {
            union ieee754_double first = { .d = c1 };
            if (!first.ieee_nan.quiet_nan) m1 = fabs(c1) + fabs(c1);
        }
        for (k = 0; k < 5; k++) {
            double v = fabs(d1[k]);
            if (__builtin_isgreater(v, m1)) m1 = v;
        }
        for (k = 0; k < 4; k++) {
            double v = fabs(d2[k]);
            if (__builtin_isgreater(v, m2)) m2 = v;
        }
        for (k = 0; k < 3; k++) {
            double v = fabs(d3[k]);
            if (__builtin_isgreater(v, m3)) m3 = v;
        }
        G->v[i] = m1 / H;
        G1->v[i] = m2 / (H * H);
        G2->v[i] = m3 / (H * H * H);
    }
}

void tpnBlendPart(tpn_blend const *b, double t0, double t1, tpn_blend *part)
{
    static const double binom[6][6] = {
        {1, 0, 0, 0, 0, 0}, {1, 1, 0, 0, 0, 0}, {1, 2, 1, 0, 0, 0},
        {1, 3, 3, 1, 0, 0}, {1, 4, 6, 4, 1, 0}, {1, 5, 10, 10, 5, 1}};
    double d = t1 - t0;
    int i, k, m;
    part->H = b->H * d;
    for (i = 0; i < TPN_NAX; i++) {
        double dk = 1.0;
        if (b->c[1][i] == 0.0 && b->c[2][i] == 0.0 && b->c[3][i] == 0.0
                && b->c[4][i] == 0.0 && b->c[5][i] == 0.0) {
            /* an axis the blend does not move */
            part->c[0][i] = b->c[0][i];
            for (k = 1; k < 6; k++) {
                part->c[k][i] = 0.0;
            }
            part->c[6][i] = 0.0;                /* a quintic's part carries literal +0.0 in the widened rows */
            part->c[7][i] = 0.0;
            continue;
        }
        for (k = 0; k < 6; k++) {
            double c = 0.0, tp = 1.0;
            for (m = k; m < 6; m++) {
                c += binom[m][k] * b->c[m][i] * tp;
                tp *= t0;
            }
            part->c[k][i] = c * dk;
            dk *= d;
        }
        part->c[6][i] = 0.0;
        part->c[7][i] = 0.0;
    }
}

/* degree-7 (septic) siblings of the three quintic entry points above (the blend h7). */
/* h7: r(u) = p0 + h [2u t0 + phi(u) (t1 - t0)], phi = 5u^4 - 6u^5 + 2u^6, u = sigma / 2h: place, tangent, curvature (0) and its rate (0) fit both lines */
void tpnBlendInit7(tpn_blend *b, double h, tpn_vec const *p0, tpn_vec const *t0, tpn_vec const *t1)
{
    int i;
    b->H = 2.0 * h;
    for (i = 0; i < TPN_NAX; i++) {
        double const d = h * (t1->v[i] - t0->v[i]);
        b->c[0][i] = p0->v[i];
        b->c[1][i] = 2.0 * h * t0->v[i];
        b->c[2][i] = b->c[3][i] = b->c[7][i] = 0.0;
        b->c[4][i] = 5.0 * d;
        b->c[5][i] = d != 0.0 ? -6.0 * d : 0.0;
        b->c[6][i] = 2.0 * d;
    }
}

void tpnBlendEval7(tpn_blend const *b, double sigma, tpn_vec *p, tpn_vec *d1)
{
    double t = sigma / b->H;
    int i;
    if (t < 0.0) {
        t = 0.0;
    } else if (t > 1.0) {
        t = 1.0;
    }
    for (i = 0; i < TPN_NAX; i++) {
        double const c0 = b->c[0][i], c1 = b->c[1][i], c2 = b->c[2][i], c3 = b->c[3][i], c4 = b->c[4][i],
                c5 = b->c[5][i], c6 = b->c[6][i], c7 = b->c[7][i];
        if (p) {
            p->v[i] = c0 + t * (c1 + t * (c2 + t * (c3 + t * (c4 + t * (c5 + t * (c6 + t * c7))))));
        }
        if (d1) {
            d1->v[i] = (c1 + t * (2.0 * c2 + t * (3.0 * c3 + t * (4.0 * c4 + t * (5.0 * c5 + t * (6.0 * c6 + t * 7.0 * c7)))))) / b->H;
        }
    }
}

/* the largest |Bernstein coefficient| of sum_{k=0..n} a[k] t^k on [0, 1] (n = 4, 5 or 6), b_j = sum_{k<=j} C(j,k) / C(n,k) a[k]; the ratios as a table; a NaN raises it (fail closed) */
static double bern_maxabs(double const *a, int n)
{
    static const double r[3][7][7] = {
        { {1.0},
          {1.0, 0x1.0000000000000p-2},
          {1.0, 0x1.0000000000000p-1, 0x1.5555555555555p-3},
          {1.0, 0x1.8000000000000p-1, 0x1.0000000000000p-1, 0x1.0000000000000p-2},
          {1.0, 1.0, 1.0, 1.0, 1.0} },
        { {1.0},
          {1.0, 0x1.999999999999ap-3},
          {1.0, 0x1.999999999999ap-2, 0x1.999999999999ap-4},
          {1.0, 0x1.3333333333333p-1, 0x1.3333333333333p-2, 0x1.999999999999ap-4},
          {1.0, 0x1.999999999999ap-1, 0x1.3333333333333p-1, 0x1.999999999999ap-2, 0x1.999999999999ap-3},
          {1.0, 1.0, 1.0, 1.0, 1.0, 1.0} },
        { {1.0},
          {1.0, 0x1.5555555555555p-3},
          {1.0, 0x1.5555555555555p-2, 0x1.1111111111111p-4},
          {1.0, 0x1.0000000000000p-1, 0x1.999999999999ap-3, 0x1.999999999999ap-5},
          {1.0, 0x1.5555555555555p-1, 0x1.999999999999ap-2, 0x1.999999999999ap-3, 0x1.1111111111111p-4},
          {1.0, 0x1.aaaaaaaaaaaabp-1, 0x1.5555555555555p-1, 0x1.0000000000000p-1, 0x1.5555555555555p-2, 0x1.5555555555555p-3},
          {1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0} } };
    double mx = 0.0;
    int j, k;
    for (j = 0; j <= n; j++) {
        double s = 0.0, v;
        for (k = 0; k <= j; k++) {
            s += r[n - 4][j][k] * a[k];
        }
        v = fabs(s);
        if (!(v <= mx)) {
            mx = v;
        }
    }
    return mx;
}

void tpnBlendBounds7(tpn_blend const *b, tpn_vec *G, tpn_vec *G1, tpn_vec *G2)
{
    int i;
    double H = b->H;
    for (i = 0; i < TPN_NAX; i++) {
        double c1 = b->c[1][i], c2 = b->c[2][i], c3 = b->c[3][i], c4 = b->c[4][i], c5 = b->c[5][i], c6 = b->c[6][i], c7 = b->c[7][i];
        if (c1 == 0.0 && c2 == 0.0 && c3 == 0.0 && c4 == 0.0 && c5 == 0.0 && c6 == 0.0 && c7 == 0.0) {
            G->v[i] = G1->v[i] = G2->v[i] = 0.0;
            continue;
        }
        /* the Bernstein coefficients of each derivative from its own power coefficients, as the quintic path does */
        double a1[7] = { c1, 2.0 * c2, 3.0 * c3, 4.0 * c4, 5.0 * c5, 6.0 * c6, 7.0 * c7 };     /* first, degree 6 */
        double a2[6] = { 2.0 * c2, 6.0 * c3, 12.0 * c4, 20.0 * c5, 30.0 * c6, 42.0 * c7 };     /* second, degree 5 */
        double a3[5] = { 6.0 * c3, 24.0 * c4, 60.0 * c5, 120.0 * c6, 210.0 * c7 };             /* third, degree 4 */
        G->v[i] = bern_maxabs(a1, 6) / H;
        G1->v[i] = bern_maxabs(a2, 5) / (H * H);
        G2->v[i] = bern_maxabs(a3, 4) / (H * H * H);
    }
}

void tpnBlendPart7(tpn_blend const *b, double t0, double t1, tpn_blend *part)
{
    static const double binom[8][8] = {
        {1, 0, 0, 0, 0, 0, 0, 0}, {1, 1, 0, 0, 0, 0, 0, 0}, {1, 2, 1, 0, 0, 0, 0, 0}, {1, 3, 3, 1, 0, 0, 0, 0},
        {1, 4, 6, 4, 1, 0, 0, 0}, {1, 5, 10, 10, 5, 1, 0, 0}, {1, 6, 15, 20, 15, 6, 1, 0}, {1, 7, 21, 35, 35, 21, 7, 1}};
    double d = t1 - t0;
    int i, k, m;
    part->H = b->H * d;
    for (i = 0; i < TPN_NAX; i++) {
        double dk = 1.0;
        if (b->c[1][i] == 0.0 && b->c[2][i] == 0.0 && b->c[3][i] == 0.0 && b->c[4][i] == 0.0 && b->c[5][i] == 0.0 && b->c[6][i] == 0.0 && b->c[7][i] == 0.0) {
            part->c[0][i] = 0.0 + b->c[0][i];   /* an axis the blend does not move; 0.0 + as the sums below begin: -0.0 becomes +0.0 */
            for (k = 1; k < 8; k++) {
                part->c[k][i] = 0.0;
            }
            continue;
        }
        for (k = 0; k < 8; k++) {
            double c = 0.0, tp = 1.0;
            for (m = k; m < 8; m++) {
                c += binom[m][k] * b->c[m][i] * tp;
                tp *= t0;
            }
            part->c[k][i] = c * dk;
            dk *= d;
        }
    }
}

static double cbrt_pos(double x)
{
    return x > 0.0 ? pow(x, 1.0 / 3.0) : 0.0;
}

/*
 * Tangential limits of a piece from per axis limits. With s the path
 * parameter and P(s) the pose, axis j moves with
 *   x'   = s' P'
 *   x''  = s'' P' + s'^2 P''
 *   x''' = s''' P' + 3 s' s'' P'' + s'^3 P'''
 * On curved pieces the speed cap takes half of the acceleration for
 * s'^2 P'' and a quarter of the jerk for s'^3 P''', or up to
 * TPN_CURVE_AMAX and TPN_CURVE_JMAX of them where the programmed feed
 * needs more: a cap just under the feed would have the controller speed
 * up and slow down at every piece of a chain of arcs. Only what the cap
 * takes is reserved; of the rest of the jerk two thirds go to s''' P' and
 * one third to the cross term.
 */
#define TPN_CURVE_AMAX 0.8
#define TPN_CURVE_JMAX 0.6
/* the joints bend harder than the axes along most moves and their jerk
 * binds first: a cap under the feed may take more of it */
#define TPN_JCURVE_JMAX 0.8

void tpnLimitCaps(tpn_axlim const *ax, tpn_vec const *G, tpn_vec const *G1,
        tpn_vec const *G2, tpn_caps *caps)
{
    int i;
    caps->curved = 0;
    for (i = 0; i < TPN_NAX; i++) {
        if (G1->v[i] > TPN_TINY || G2->v[i] > TPN_TINY) {
            caps->curved = 1;
        }
    }
    double fa = caps->curved ? 0.5 : 0.0;
    double fj2 = caps->curved ? 0.25 : 0.0;
    double V2 = TPN_BIG, V3 = TPN_BIG;
    caps->scale = 1.0;
    caps->Vg = TPN_BIG;
    for (i = 0; i < TPN_NAX; i++) {
        if (G->v[i] > TPN_TINY) {
            caps->Vg = fmin(caps->Vg, ax->vel[i] / G->v[i]);
        }
        if (G1->v[i] > TPN_TINY) {
            V2 = fmin(V2, fa * ax->acc[i] / G1->v[i]);
        }
        if (G2->v[i] > TPN_TINY) {
            V3 = fmin(V3, fj2 * ax->jerk[i] / G2->v[i]);
        }
    }
    caps->V2 = V2 < TPN_BIG ? sqrt(V2) : TPN_BIG;
    caps->V3 = V3 < TPN_BIG ? cbrt_pos(V3) : TPN_BIG;
    caps->V2max = V2 < TPN_BIG ? sqrt(V2 * TPN_CURVE_AMAX / fa) : TPN_BIG;
    caps->V3max = V3 < TPN_BIG ? cbrt_pos(V3 * TPN_CURVE_JMAX / fj2) : TPN_BIG;
}

double tpnCurveCap(tpn_caps const *caps, double r, double vwant)
{
    double s2 = r == 1.0 ? 1.0 : sqrt(r);
    double s3 = r == 1.0 ? 1.0 : pow(r, 2.0 / 3.0);
    double V2 = caps->V2 / s2, V3 = caps->V3 / s3;
    if (vwant > V2) {
        V2 = fmin(vwant, caps->V2max / s2);
    }
    if (vwant > V3) {
        V3 = fmin(vwant, caps->V3max / s3);
    }
    return fmin(V2, V3) * caps->scale;
}

void tpnLimitsAt(tpn_axlim const *ax, tpn_vec const *G, tpn_vec const *G1,
        tpn_vec const *G2, double r, double V, int curved, tpn_lim *lim)
{
    int i;
    double fj = curved ? 2.0 / 3.0 : 1.0;
    double A = TPN_BIG, J = TPN_BIG;
    for (i = 0; i < TPN_NAX; i++) {
        double g1 = G1->v[i] * r, g2 = G2->v[i] * r * r;
        double ra = ax->acc[i] - V * V * g1;
        double rj = ax->jerk[i] - V * V * V * g2;
        if (G->v[i] > TPN_TINY) {
            A = fmin(A, ra / G->v[i]);
            J = fmin(J, fj * rj / G->v[i]);
        }
        if (fj < 1.0 && g1 > TPN_TINY && V > TPN_TINY) {
            A = fmin(A, (1.0 - fj) * rj / (3.0 * V * g1));
        }
    }
    if (fj == 1.0 && V > 0.0) {
        /* not curved at r = 1, yet g1 may be rounding noise scaled by r:
         * charge the cross term 3 V A g1 to the jerk, so that
         * J G + 3 V A g1 + V^3 g2 <= jerk holds exactly (TP3) */
        for (i = 0; i < TPN_NAX; i++) {
            double g1 = G1->v[i] * r, g2 = G2->v[i] * r * r;
            if (G->v[i] > TPN_TINY && g1 > 0.0) {
                J = fmin(J, (ax->jerk[i] - V * V * V * g2 - 3.0 * V * A * g1) / G->v[i]);
            }
        }
    }
    lim->V = V;
    lim->A = A;
    lim->J = J;
}

void tpnLimits(tpn_axlim const *ax, tpn_vec const *G, tpn_vec const *G1,
        tpn_vec const *G2, double vcap, double vwant, tpn_lim *lim)
{
    tpn_caps caps;
    tpnLimitCaps(ax, G, G1, G2, &caps);
    double V = fmin(fmin(vcap, caps.Vg), tpnCurveCap(&caps, 1.0, vwant));
    tpnLimitsAt(ax, G, G1, G2, 1.0, V, caps.curved, lim);
}

static void jointAt(tpn_jb const *jb, int j, double r, double *G, double *G1, double *G2)
{
    *G = jb->G[j];
    *G1 = r * jb->G1s[j] + jb->G1u[j];
    *G2 = r * r * jb->G2s[j] + r * jb->G2m[j] + jb->G2u[j];
}

void tpnLimitCapsJ(tpn_caps const *axcaps, double r, tpn_jlim const *jl, tpn_jb const *jb,
        tpn_caps *caps)
{
    double s2 = r == 1.0 ? 1.0 : sqrt(r);
    double s3 = r == 1.0 ? 1.0 : pow(r, 2.0 / 3.0);
    double G, G1, G2;
    int j, curved = axcaps->curved;
    for (j = 0; j < jl->n; j++) {
        jointAt(jb, j, r, &G, &G1, &G2);
        if (G1 > TPN_TINY || G2 > TPN_TINY) {
            curved = 1;
        }
    }
    double fa = curved ? 0.5 : 0.0;
    double fj2 = curved ? 0.25 : 0.0;
    double V2 = TPN_BIG, V3 = TPN_BIG;
    caps->curved = curved;
    caps->scale = axcaps->scale;
    caps->Vg = axcaps->Vg;
    for (j = 0; j < jl->n; j++) {
        jointAt(jb, j, r, &G, &G1, &G2);
        if (G > TPN_TINY) {
            caps->Vg = fmin(caps->Vg, jl->vel[j] / G);
        }
        if (G1 > TPN_TINY) {
            V2 = fmin(V2, fa * jl->acc[j] / G1);
        }
        if (G2 > TPN_TINY) {
            V3 = fmin(V3, fj2 * jl->jerk[j] / G2);
        }
    }
    caps->V2 = fmin(axcaps->V2 / s2, V2 < TPN_BIG ? sqrt(V2) : TPN_BIG);
    caps->V3 = fmin(axcaps->V3 / s3, V3 < TPN_BIG ? cbrt_pos(V3) : TPN_BIG);
    caps->V2max = fmin(axcaps->V2max / s2, V2 < TPN_BIG ? sqrt(V2 * TPN_CURVE_AMAX / fa) : TPN_BIG);
    caps->V3max = fmin(axcaps->V3max / s3, V3 < TPN_BIG ? cbrt_pos(V3 * TPN_JCURVE_JMAX / fj2) : TPN_BIG);
}

void tpnJointLimitsAt(tpn_jlim const *jl, tpn_jb const *jb, double r, double V, int curved,
        tpn_lim *lim)
{
    double fj = curved ? 2.0 / 3.0 : 1.0;
    double G, G1, G2;
    int j;
    for (j = 0; j < jl->n; j++) {
        jointAt(jb, j, r, &G, &G1, &G2);
        double ra = jl->acc[j] - V * V * G1;
        double rj = jl->jerk[j] - V * V * V * G2;
        if (G > TPN_TINY) {
            lim->A = fmin(lim->A, ra / G);
            lim->J = fmin(lim->J, fj * rj / G);
        }
        if (fj < 1.0 && G1 > TPN_TINY && V > TPN_TINY) {
            lim->A = fmin(lim->A, (1.0 - fj) * rj / (3.0 * V * G1));
        }
    }
    if (fj == 1.0 && V > 0.0) {
        /* as in tpnLimitsAt: charge the unreserved cross term (TP3) */
        for (j = 0; j < jl->n; j++) {
            jointAt(jb, j, r, &G, &G1, &G2);
            if (G > TPN_TINY && G1 > 0.0) {
                lim->J = fmin(lim->J, (jl->jerk[j] - V * V * V * G2 - 3.0 * V * lim->A * G1) / G);
            }
        }
    }
}


/* distance of the symmetric velocity change from (v1, 0) down to (vt, 0) */
static double symDist(double v1, double vt, double A, double J)
{
    double dv = v1 - vt;
    double T;
    if (dv <= 0.0) {
        return 0.0;
    }
    if (dv * J <= A * A) {
        T = 2.0 * sqrt(dv / J);
    } else {
        T = dv / A + A / J;
    }
    return 0.5 * (v1 + vt) * T;
}

/* duration of the velocity change dv with zero acceleration at both ends */
double tpnRampTime(double dv, double A, double J)
{
    if (dv <= 0.0) {
        return 0.0;
    }
    if (dv * J <= A * A) {
        return 2.0 * sqrt(dv / J);
    }
    return dv / A + A / J;
}

double tpnRampDist(double v0, double v1, double A, double J)
{
    return 0.5 * (v0 + v1) * tpnRampTime(fabs(v1 - v0), A, J);
}


/*
 * Shortest distance in which the state (v0, a0) can be brought to a
 * velocity no higher than vt with zero acceleration, under tangential
 * limits A and J. Zero if the state never exceeds vt anyway.
 */
double tpnBrakeDist(double v0, double a0, double vt, double A, double J)
{
    if (vt < 0.0) {
        vt = 0.0;
    }
    if (a0 >= 0.0) {
        double t1 = a0 / J;
        double v1 = v0 + 0.5 * a0 * t1;
        if (v1 <= vt) {
            return 0.0;
        }
        double d1 = v0 * t1 + 0.5 * a0 * t1 * t1 - J * t1 * t1 * t1 / 6.0;
        return d1 + symDist(v1, vt, A, J);
    }
    if (v0 <= vt) {
        return 0.0;
    }
    double vz = v0 - 0.5 * a0 * a0 / J;
    if (vz <= vt) {
        /* ramping the deceleration out right away already reaches vt */
        double disc = a0 * a0 - 2.0 * J * (v0 - vt);
        double t = (-a0 - sqrt(fmax(disc, 0.0))) / J;
        return v0 * t + 0.5 * a0 * t * t + J * t * t * t / 6.0;
    }
    /* continue a profile that started at (vv, 0) and ramped down to a0 */
    double Aeff = fmax(A, -a0);
    double t0 = -a0 / J;
    double vv = v0 + 0.5 * a0 * a0 / J;
    double dpre = vv * t0 - J * t0 * t0 * t0 / 6.0;
    return fmax(0.0, symDist(vv, vt, Aeff, J) - dpre);
}
