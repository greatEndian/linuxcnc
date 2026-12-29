/* tp3g_path.c: see tp3g_path.h. Lines and arcs by the formulas of tpnGeomEval, roundings by their polynomial in tau = u / H (tpnBlendEval, tpnBlendEval7), each one derivative further */
#include <math.h>
#include <string.h>
#include "tp3g_path.h"

static void arc_der(const tpn_geom *g, double u, tp3g_der *o)
{
    const double k = g->angle / g->L, phi = k * u, cs = cos(phi), sn = sin(phi), R = g->radius, rp = g->spiral / g->angle, r = R + rp * phi;
    const double rt[3] = {g->rTan.x, g->rTan.y, g->rTan.z}, rq[3] = {g->rPerp.x, g->rPerp.y, g->rPerp.z}, rh[3] = {g->rHelix.x, g->rHelix.y, g->rHelix.z};
    int i;
    for (i = 0; i < 3; i++) {
        const double dir = (rt[i] * cs + rq[i] * sn) / R, dirp = (-rt[i] * sn + rq[i] * cs) / R;     /* dirp = d dir / d phi, d dirp / d phi = -dir */
        o->r1[i] = k * (rp * dir + r * dirp + rh[i] / g->angle);
        o->r2[i] = k * k * (2.0 * rp * dirp - r * dir);
        o->r3[i] = -k * k * k * (3.0 * rp * dir + r * dirp);
    }
    for (i = 3; i < TPN_NAX; i++) o->r1[i] = g->g.v[i];
}

static void blend_der(const tpn_blend *b, int deg, double u, tp3g_der *o)
{
    const double h = 1.0 / b->H, t = fmin(fmax(u * h, 0.0), 1.0);
    int i, k;
    for (i = 0; i < TPN_NAX; i++) {
        double a = 0.0, a1 = 0.0, a2 = 0.0, a3 = 0.0;           /* Horner with three derivatives: a2 is half the second one, a3 a sixth of the third one */
        for (k = deg; k >= 0; k--) {
            a3 = a3 * t + a2;
            a2 = a2 * t + a1;
            a1 = a1 * t + a;
            a = a * t + b->c[k][i];
        }
        o->r1[i] = a1 * h;
        o->r2[i] = 2.0 * a2 * h * h;
        o->r3[i] = 6.0 * a3 * h * h * h;
    }
}

int tp3g_path_der(const tp3_piece *q, double u, tp3g_der *o)
{
    memset(o, 0, sizeof *o);
    if (q->kind == TP3_PIECE_LINE) {
        memcpy(o->r1, q->geom.g.v, sizeof o->r1);
        return 1;
    }
    if (q->kind == TP3_PIECE_ARC) {
        arc_der(&q->geom, u, o);
        return 1;
    }
    if (q->kind == TP3_PIECE_BLEND && (q->bdeg == TP3_BDEG_QUINTIC || q->bdeg == TP3_BDEG_SEPTIC)) {
        blend_der(&q->blend, q->bdeg, u, o);
        return 1;
    }
    return 0;
}

int tp3g_path_plain(const tp3_piece *q)
{
    const unsigned axes = tp3g_path_axes(q);
    const double end = q->kind == TP3_PIECE_BLEND ? q->blend.H : q->geom.L;
    int i, k;

    if (axes & 0x38u)                                           /* A B C */
        return 0;
    for (k = 0; (axes & 0x1c0u) && k <= 4; k++) {               /* U V W: at both ends, in the middle and at the quarters */
        tp3g_der d;
        double way;

        if (!tp3g_path_der(q, end * k / 4, &d))
            return 0;
        way = fmax(1.0, sqrt(d.r1[0] * d.r1[0] + d.r1[1] * d.r1[1] + d.r1[2] * d.r1[2])) * (1.0 + 1e-6);
        for (i = 6; i < TPN_NAX; i++)
            if (fabs(d.r1[i]) > way)
                return 0;
    }
    return 1;
}

unsigned tp3g_path_axes(const tp3_piece *q)
{
    unsigned m = 0u;
    int i, k;
    for (i = 0; i < TPN_NAX; i++) {
        if (q->kind == TP3_PIECE_BLEND) {
            for (k = 1; k <= q->bdeg && k < TP3_BLEND_ROWS; k++) if (q->blend.c[k][i] != 0.0) m |= 1u << i;
        } else if (q->kind == TP3_PIECE_ARC && i < 3) {
            m |= 1u << i;
        } else if (q->geom.g.v[i] != 0.0) {
            m |= 1u << i;
        }
    }
    return m;
}
