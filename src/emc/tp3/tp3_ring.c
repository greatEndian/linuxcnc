/* TP3-R11 model: append-only chunk ring (architecture §A.2, §A.3). */
#include "tp3_ring.h"

#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
#define TP3_FNV_LE 1
#define OFF(t, m) __builtin_offsetof(t, m)
_Static_assert(__CHAR_BIT__ == 8 && sizeof(int) == 4 && sizeof(double) == 8, "checksum word sizes");
_Static_assert(sizeof(tp3_region) == 32 && OFF(tp3_region, s0) == 0 && OFF(tp3_region, V) == 8 &&
               OFF(tp3_region, A) == 16 && OFF(tp3_region, J) == 24, "contiguous region");
_Static_assert(sizeof(tpn_vec) == 72 && sizeof(((tpn_vec *)0)->v) == 72, "nine-axis vector");
_Static_assert(sizeof(PmCartesian) == 24 && OFF(tpn_geom, rTan) == OFF(tpn_geom, center) + 24 &&
               OFF(tpn_geom, rPerp) == OFF(tpn_geom, center) + 48 && OFF(tpn_geom, rHelix) == OFF(tpn_geom, center) + 72 &&
               OFF(tpn_geom, radius) == OFF(tpn_geom, center) + 96 && OFF(tpn_geom, spiral) == OFF(tpn_geom, center) + 104 &&
               OFF(tpn_geom, angle) == OFF(tpn_geom, center) + 112, "120 covered arc bytes");
_Static_assert(OFF(tpn_blend, c) == 0 && OFF(tpn_blend, H) == 576 && sizeof(tpn_blend) == 584, "covered blend bytes (c[8][9], H at 576)");
#undef OFF

static inline uint32_t fnv_word(uint32_t h, uint64_t word, unsigned n, uint32_t power)
{
    if (!word) return h * power;
    for (unsigned i = 0; i < n; i++, word >>= 8) h = (h ^ (unsigned char)word) * 16777619u;
    return h;
}

static inline uint32_t fnv(uint32_t h, const void *p, unsigned n)
{
    const unsigned char *b = p;
    if (n == 4) {
        uint32_t word;
        memcpy(&word, b, sizeof word);
        return fnv_word(h, word, 4, 0x502c3f11u);
    }
    for (unsigned i = 0; i < n; i += 8) {  /* every other caller supplies whole eight-byte words */
        uint64_t word;
        memcpy(&word, b + i, sizeof word);
        h = fnv_word(h, word, 8, 0x5d615f21u);
    }
    return h;
}

static inline uint32_t fnv_block(uint32_t h, const void *p, unsigned n, uint32_t power)
{
    const unsigned char *b = p;
    for (unsigned i = 0; i < n; i += 8) {
        uint64_t word;
        memcpy(&word, b + i, sizeof word);
        if (word) return fnv(h, b, n);
    }
    return h * power;
}
#else
#define TP3_FNV_LE 0
#define fnv_block(h, p, n, power) fnv(h, p, n)
static uint32_t fnv(uint32_t h, const void *p, unsigned n)
{
    const unsigned char *b = (const unsigned char *)p;
    for (unsigned i = 0; i < n; i++) { h ^= b[i]; h *= 16777619u; }
    return h;
}
#endif

/* (v28 Series 5): the exact widened layout. bdeg sits in the former padding at byte 20; every later piece offset is unchanged, the piece grows by the 144 B of rows 6 and 7. */
_Static_assert(__builtin_offsetof(tp3_piece, sync) == 16 && __builtin_offsetof(tp3_piece, bdeg) == 20 && sizeof(((tp3_piece *)0)->bdeg) == 4 &&
               __builtin_offsetof(tp3_piece, iseq) == 24 && __builtin_offsetof(tp3_piece, blend) == 664 && sizeof(tp3_piece) == 1248 && _Alignof(tp3_piece) == 8,
               "tp3_piece: bdeg at 20, iseq 24, blend 664, 1,248 B");
_Static_assert(__builtin_offsetof(tp3_chunk, reg) == 40 && __builtin_offsetof(tp3_chunk, reg2) == 296 && __builtin_offsetof(tp3_chunk, piece) == 552 &&
               __builtin_offsetof(tp3_chunk, cfg_id) == 1800 && __builtin_offsetof(tp3_chunk, ldig) == 1808 && __builtin_offsetof(tp3_chunk, cserial) == 1816 &&
               __builtin_offsetof(tp3_chunk, checksum) == 1824 && sizeof(tp3_chunk) == 1832 && _Alignof(tp3_chunk) == 8,
               "tp3_chunk: piece 552, seal 1800/1808/1816, checksum 1824, 1,832 B");
_Static_assert(__builtin_offsetof(tp3_ring, slot) == 192 && sizeof(tp3_ring) == 938176 && _Alignof(tp3_ring) == 64 && TP3_RING_SLOTS * sizeof(tp3_chunk) + 192 == 938176,
               "tp3_ring: 192 + 512 x 1,832 = 938,176 B");

/*  ingress: the blend degree is validated for EVERY kind, before the NONE / REFUSED early returns. bdeg = 5 or 7 on a BLEND (v28 Build 3: h7) and 0 on everything else.
 * Every other value (1, 4, 6, 8, -1, ...) is refused. */
static int bdeg_ok(const tp3_piece *q)
{
    if (q->kind != TP3_PIECE_BLEND) return q->bdeg == 0;
    if (q->bdeg == TP3_BDEG_QUINTIC) return 1;
    if (q->bdeg == TP3_BDEG_SEPTIC) return 1;
    return 0;
}

uint32_t tp3_chunk_checksum(const tp3_chunk *c)
{
    uint32_t h = 2166136261u;
    h = fnv(h, &c->seq, sizeof c->seq);
    h = fnv(h, &c->epoch, sizeof c->epoch);
    h = fnv(h, &c->cfg_id, sizeof c->cfg_id);     /* S0 (errata s.2): the seal, right after epoch */
    h = fnv(h, &c->ldig, sizeof c->ldig);
    h = fnv(h, &c->cserial, sizeof c->cserial);
    h = fnv(h, &c->s0, sizeof c->s0);
    h = fnv(h, &c->s1, sizeof c->s1);
    h = fnv(h, &c->nreg, sizeof c->nreg);
    int n = c->nreg < 0 ? 0 : (c->nreg > TP3_CHUNK_REGIONS ? TP3_CHUNK_REGIONS : c->nreg);
#if TP3_FNV_LE
    for (int i = 0; i < n; i++) h = fnv_block(h, &c->reg[i], 32, 0x447c1481u);
    for (int i = 0; i < n; i++) h = fnv_block(h, &c->reg2[i], 32, 0x447c1481u);
#else
    for (int i = 0; i < n; i++) {
        h = fnv(h, &c->reg[i].s0, sizeof(double));
        h = fnv(h, &c->reg[i].V, sizeof(double));
        h = fnv(h, &c->reg[i].A, sizeof(double));
        h = fnv(h, &c->reg[i].J, sizeof(double));
    }
    for (int i = 0; i < n; i++) {                 /* D1 (B5): band 2 */
        h = fnv(h, &c->reg2[i].s0, sizeof(double));
        h = fnv(h, &c->reg2[i].V, sizeof(double));
        h = fnv(h, &c->reg2[i].A, sizeof(double));
        h = fnv(h, &c->reg2[i].J, sizeof(double));
    }
#endif
    const tp3_piece *q = &c->piece;               /* field by field: padding never enters the sum */
    h = fnv(h, &q->kind, sizeof q->kind);
    h = fnv(h, &q->stop_end, sizeof q->stop_end);
    h = fnv(h, &q->seg_end, sizeof q->seg_end);
    h = fnv(h, &q->nmid, sizeof q->nmid);
    h = fnv(h, &q->sync, sizeof q->sync);
    h = fnv(h, &q->bdeg, sizeof q->bdeg);        /* the blend degree, folded right after sync (bytes 16..23 of the piece) */
    int nm = q->nmid < 0 ? 0 : (q->nmid > TP3_PIECE_MIDS ? TP3_PIECE_MIDS : q->nmid);
    h = fnv(h, q->mid_s, (unsigned)nm * sizeof q->mid_s[0]);
    h = fnv(h, &q->iseq, sizeof q->iseq);
    h = fnv(h, &q->u0, sizeof q->u0);
    h = fnv(h, &q->feed, sizeof q->feed);
    h = fnv(h, &q->geom.type, sizeof q->geom.type);
    h = fnv_block(h, q->geom.p0.v, sizeof q->geom.p0.v, 0x6b81e821u);
    h = fnv_block(h, q->geom.p1.v, sizeof q->geom.p1.v, 0x6b81e821u);
    h = fnv(h, &q->geom.L, sizeof q->geom.L);
    h = fnv_block(h, q->geom.g.v, sizeof q->geom.g.v, 0x6b81e821u);
#if TP3_FNV_LE
    h = fnv_block(h, (const unsigned char *)&q->geom + __builtin_offsetof(tpn_geom, center), 120, 0x4c5c76e1u);
#else
    h = fnv(h, &q->geom.center, sizeof q->geom.center);   /* PmCartesian: three doubles, no padding */
    h = fnv(h, &q->geom.rTan, sizeof q->geom.rTan);
    h = fnv(h, &q->geom.rPerp, sizeof q->geom.rPerp);
    h = fnv(h, &q->geom.rHelix, sizeof q->geom.rHelix);
    h = fnv(h, &q->geom.radius, sizeof q->geom.radius);
    h = fnv(h, &q->geom.spiral, sizeof q->geom.spiral);
    h = fnv(h, &q->geom.angle, sizeof q->geom.angle);
#endif
    h = fnv(h, &q->geom.flat, sizeof q->geom.flat);
#if TP3_FNV_LE
    h = fnv_block(h, &q->blend, 584, 0xe76a3021u);   /* all eight rows plus H; 16777619^584 mod 2^32 (was 440 / 0x691de3e1) */
#else
    h = fnv(h, q->blend.c, sizeof q->blend.c);
    h = fnv(h, &q->blend.H, sizeof q->blend.H);
#endif
    return h;
}

static int all_finite(const double *x, int n)
{
    for (int i = 0; i < n; i++) if (!tp3_isfinite(x[i]) || !(fabs(x[i]) <= TP3_S_MAX)) return 0;
    return 1;
}

/* the blend's coefficient words. Rows 0..5 finite. A quintic (bdeg 5) must carry the BIT PATTERN of +0.0 in rows 6 and 7: a nonzero value, -0.0 and a NaN all fail (x == 0.0 is false for NaN).
 * A degree-7 blend (scratch builds only) needs rows 6 and 7 finite as well. */
static int blend_rows_ok(const tp3_piece *q)
{
    if (!all_finite(&q->blend.c[0][0], 6 * TPN_NAX)) return 0;
    if (q->bdeg == TP3_BDEG_QUINTIC) {
        for (int k = 6; k < TP3_BLEND_ROWS; k++)
            for (int a = 0; a < TPN_NAX; a++)
                if (!(q->blend.c[k][a] == 0.0) || __builtin_signbit(q->blend.c[k][a])) return 0;
        return 1;
    }
    return all_finite(&q->blend.c[6][0], (TP3_BLEND_ROWS - 6) * TPN_NAX);
}

tp3_chunk_reason tp3_piece_validate(const tp3_chunk *c, int require)
{
    const tp3_piece *q = &c->piece;
    double len = c->s1 - c->s0, plen;
    double ulp_s = 4.0 * DBL_EPSILON * fabs(c->s1);  /* C5: far along the path, len carries the rounding of s1 */
    if (!bdeg_ok(q)) return TP3_CHUNK_BAD_GEOM;   /* before the NONE and REFUSED early returns, for every kind */
    if (q->kind == TP3_PIECE_NONE) return require ? TP3_CHUNK_BAD_GEOM : TP3_CHUNK_OK;
    if (q->kind == TP3_PIECE_REFUSED) return TP3_CHUNK_REFUSED;     /* C7: a valid frame that says "no path here" */
    if (!(q->stop_end >= 0 && q->stop_end <= 2) || (q->stop_end == 2 && q->seg_end != 1) || !(q->seg_end == 0 || q->seg_end == 1)) return TP3_CHUNK_BAD_GEOM;
    if (q->sync < 0 || q->sync > 2) return TP3_CHUNK_BAD_GEOM;
    if (!(tp3_isfinite(q->u0) && q->u0 >= 0.0) || !(tp3_isfinite(q->feed) && q->feed >= 0.0 && q->feed <= TP3_V_MAX))
        return TP3_CHUNK_BAD_GEOM;
    if (q->nmid < 0 || q->nmid > TP3_PIECE_MIDS) return TP3_CHUNK_BAD_SEGMENT;
    for (int k = 0; k < q->nmid; k++) {           /* inner move ends: inside the piece, increasing */
        double lo = k == 0 ? c->s0 : q->mid_s[k - 1];
        if (!(tp3_isfinite(q->mid_s[k]) && q->mid_s[k] > lo && q->mid_s[k] < c->s1)) return TP3_CHUNK_BAD_SEGMENT;
    }
    if (q->kind == TP3_PIECE_TAP && !(q->u0 == 0.0 && q->sync == 2 && q->stop_end == 1 && q->seg_end == 1 &&
            q->nmid == 0))
        return TP3_CHUNK_BAD_GEOM;                /* a tap: whole, synchronized, a stop at each end */
    if (q->kind == TP3_PIECE_LINE || q->kind == TP3_PIECE_ARC || q->kind == TP3_PIECE_TAP) {
        const tpn_geom *g = &q->geom;
        if (g->type != (q->kind == TP3_PIECE_ARC ? TPN_ARC : TPN_LINE)) return TP3_CHUNK_BAD_GEOM;
        if (!all_finite(g->p0.v, TPN_NAX) || !all_finite(g->p1.v, TPN_NAX) || !all_finite(g->g.v, TPN_NAX))
            return TP3_CHUNK_BAD_GEOM;
        const PmCartesian *cv[4] = { &g->center, &g->rTan, &g->rPerp, &g->rHelix };
        for (int k = 0; k < 4; k++) {
            double xyz[3] = { cv[k]->x, cv[k]->y, cv[k]->z };
            if (!all_finite(xyz, 3)) return TP3_CHUNK_BAD_GEOM;
        }
        if (!all_finite(&g->radius, 1) || !all_finite(&g->spiral, 1) || !all_finite(&g->angle, 1) ||
            !all_finite(&g->L, 1))
            return TP3_CHUNK_BAD_GEOM;
        if (!(g->L > 0.0)) return TP3_CHUNK_BAD_GEOM;
        if (q->kind == TP3_PIECE_ARC && !(g->radius > 0.0 && g->angle > 0.0)) return TP3_CHUNK_BAD_GEOM;
        plen = q->kind == TP3_PIECE_TAP ? 2.0 * g->L : g->L;
        if (q->kind == TP3_PIECE_TAP && !(len >= plen * (1.0 - 1e-12) - 1e-12 - ulp_s)) return TP3_CHUNK_BAD_GEOM;
        {   /* C4 (E6-05): the formula reaches the end pose; tpnGeomEval snaps to p1 at u >= L, so a primitive whose
             * p1 is not on its own path would step there */
            tpn_vec pe;
            double arc = g->type == TPN_ARC ? TP3_ARC_ANGLE_EPS * (g->radius + fabs(g->spiral)) : 0.0;
            tpnGeomEnd(g, &pe);
            for (int i = 0; i < TPN_NAX; i++)
                if (!(fabs(pe.v[i] - g->p1.v[i]) <= TP3_GEOM_EPS + 1e-12 * fabs(g->p1.v[i]) + (i < 3 ? arc : 0.0)))
                    return TP3_CHUNK_BAD_GEOM;
        }
    } else if (q->kind == TP3_PIECE_BLEND) {
        if (!blend_rows_ok(q) || !(tp3_isfinite(q->blend.H) && q->blend.H > 0.0))
            return TP3_CHUNK_BAD_GEOM;
        plen = q->blend.H;
    } else {
        return TP3_CHUNK_BAD_GEOM;
    }
    /* the piece must lie inside its primitive; relative tolerance plus an absolute floor (P-16) */
    if (!(q->u0 + len <= plen * (1.0 + 1e-12) + 1e-12 + ulp_s)) return TP3_CHUNK_BAD_GEOM;
    return TP3_CHUNK_OK;
}

void tp3_axis_limits(const double *vel, const double *acc, const double *jerk, int planner_type, double T,
        tpn_axlim *ax)
{
    if (!(T > 0.001)) T = 0.001;        /* no jerk limit: the full acceleration after two servo cycles, but not faster than after two steps of the planner, 1 ms each: a step holds 16 changes at most (TP3G_CAP1) */
    for (int i = 0; i < TPN_NAX; i++) {
        ax->vel[i] = vel[i] > 0.0 ? vel[i] : TPN_BIG;
        ax->acc[i] = acc[i] > 0.0 ? acc[i] : TPN_BIG;
        double jtrap = ax->acc[i] / (2.0 * T);
        ax->jerk[i] = planner_type == 1 && jerk[i] > 0.0 && jerk[i] < jtrap ? jerk[i] : jtrap;
    }
}

/* one region's limits against one set of derivative bounds; 0 if an axis is beyond (NaN counts as beyond) */
static int cert_bounds(const tp3_region *r, const tpn_vec *G, const tpn_vec *G1, const tpn_vec *G2,
        const tpn_axlim *ax, double tol, tp3_cert_info *info, int ireg, int band)
{
    double V = r->V, A = r->A, J = r->J;
    /* These magnitudes keep V^3 and 3 V A finite even for direct callers. */
    int idle_ok = !info && fabs(V) <= TP3_V_MAX && fabs(A) <= TP3_A_MAX && fabs(J) <= TP3_J_MAX;
    for (int i = 0; i < TPN_NAX; i++) {
        if (idle_ok && G->v[i] == 0.0 && G1->v[i] == 0.0 && G2->v[i] == 0.0) {
            if (!(0.0 <= ax->vel[i] * (1.0 + tol) && 0.0 <= ax->acc[i] * (1.0 + tol) &&
                  0.0 <= ax->jerk[i] * (1.0 + tol))) return 0;
            continue;
        }
        double lhs[3] = { V * G->v[i], A * G->v[i] + V * V * G1->v[i],
                          J * G->v[i] + 3.0 * V * A * G1->v[i] + V * V * V * G2->v[i] };
        double rhs[3] = { ax->vel[i], ax->acc[i], ax->jerk[i] };
        for (int k = 0; k < 3; k++) {
            if (info && rhs[k] > 0.0 && rhs[k] < TPN_BIG && lhs[k] / rhs[k] > info->worst) {
                info->worst = lhs[k] / rhs[k]; info->region = ireg; info->axis = i; info->what = k; info->band = band;
            }
            if (!(lhs[k] <= rhs[k] * (1.0 + tol))) return 0;
        }
    }
    return 1;
}

void tp3_blend_part(const tp3_piece *q, int k, tp3_cert_parts *pt)
{
    tpn_blend part;
    if (q->bdeg == TP3_BDEG_SEPTIC) {
        tpnBlendPart7(&q->blend, (double)k / TPN_NSUB, (double)(k + 1) / TPN_NSUB, &part);
        tpnBlendBounds7(&part, &pt->G[k], &pt->G1[k], &pt->G2[k]);
    } else {
        tpnBlendPart(&q->blend, (double)k / TPN_NSUB, (double)(k + 1) / TPN_NSUB, &part);
        tpnBlendBounds(&part, &pt->G[k], &pt->G1[k], &pt->G2[k]);
    }
    pt->have[k] = 1;
}

static __attribute__((noinline)) tp3_chunk_reason certify_blend(const tp3_chunk *c, const tpn_axlim *ax, double tol, tp3_cert_info *info, tp3_cert_parts *pt)
{
    const tp3_piece *q = &c->piece;
    for (int i = 0; i < c->nreg; i++) {
        int k0 = 0, k1 = 0;
        {                               /* the blend's parts this region covers (sigma = u0 + s - s0) */
            double H = q->blend.H, e = i + 1 < c->nreg ? c->reg[i + 1].s0 : c->s1;
            double t0 = (q->u0 + (c->reg[i].s0 - c->s0)) / H * TPN_NSUB, t1 = (q->u0 + (e - c->s0)) / H * TPN_NSUB;
            /* the planner starts regions on part boundaries, s0 + H f0; that sum and the difference above carry the
             * rounding of s (a micron blend thousands of mm along the path: several 1e-9 of a part) */
            double slack = TPN_NSUB * (64.0 * DBL_EPSILON * (fabs(c->s0) + fabs(c->s1)) + 1e-12) / H;
            if (!(tp3_isfinite(t0) && tp3_isfinite(t1) && tp3_isfinite(slack))) return TP3_CHUNK_OVER_LIMITS;
            double x1 = t1 - slack;             /* the last part starting before the region's end */
            k0 = t0 > 0.0 ? (int)(t0 + slack) : 0;
            k1 = x1 > 0.0 ? (int)x1 : 0;
            if (x1 > 0.0 && (double)k1 >= x1) k1--;
            if (k0 < 0) k0 = 0;
            if (k1 > TPN_NSUB - 1) k1 = TPN_NSUB - 1;
            if (k1 < k0) k1 = k0;
        }
        for (int k = k0; k <= k1; k++) {
            if (!pt->have[k]) tp3_blend_part(q, k, pt);
            if (!cert_bounds(&c->reg[i], &pt->G[k], &pt->G1[k], &pt->G2[k], ax, tol, info, i, 1)) return TP3_CHUNK_OVER_LIMITS;
            const tp3_region *b = &c->reg2[i];  /* band 2 where present (tp3_chunk_validate: faster, gentler) */
            if (b->V > 0.0 && !cert_bounds(b, &pt->G[k], &pt->G1[k], &pt->G2[k], ax, tol, info, i, 2)) return TP3_CHUNK_OVER_LIMITS;
        }
    }
    return TP3_CHUNK_OK;
}

tp3_chunk_reason tp3_blend_certify(const tp3_chunk *c, const tpn_axlim *ax, double tol, tp3_cert_parts *pt)
{
    return certify_blend(c, ax, tol, 0, pt);
}

tp3_chunk_reason tp3_chunk_certify(const tp3_chunk *c, const tpn_axlim *ax, double tol, tp3_cert_info *info)
{
    if (info) { info->worst = 0.0; info->region = info->axis = info->what = info->band = -1; }
    if (c->piece.kind == TP3_PIECE_NONE) return TP3_CHUNK_OK;
    if (c->piece.kind == TP3_PIECE_BLEND) {
        tp3_cert_parts pt;
        for (int k = 0; k < TPN_NSUB; k++) pt.have[k] = 0;
        return certify_blend(c, ax, tol, info, &pt);
    }
    tpn_vec G, G1, G2;
    tpnGeomBounds(&c->piece.geom, &G, &G1, &G2);
    for (int i = 0; i < c->nreg; i++) {
        if (!cert_bounds(&c->reg[i], &G, &G1, &G2, ax, tol, info, i, 1)) return TP3_CHUNK_OVER_LIMITS;
        if (c->reg2[i].V > 0.0 && !cert_bounds(&c->reg2[i], &G, &G1, &G2, ax, tol, info, i, 2)) return TP3_CHUNK_OVER_LIMITS;
    }
    return TP3_CHUNK_OK;
}

void tp3_piece_tangent(const tp3_piece *q, double s0, double s, tpn_vec *d1, tpn_vec *err)
{
    double u = q->u0 + (s - s0);
    if (q->kind == TP3_PIECE_BLEND && q->u0 == 0.0 && s > s0 && fabs(u - q->blend.H) <= 4.0 * DBL_EPSILON * (fabs(s0) + fabs(s) + 2.0 * TP3_S_FRAME)) {
        u = q->blend.H;         /* the end of a whole blend is at H, as the checker reads it (chk_chunk_state): s - s0 differs from it by the rounding of s, and a strong bend makes a change of direction of that */
    }
    for (int i = 0; i < TPN_NAX; i++) { d1->v[i] = 0.0; err->v[i] = 0.0; }
    if (q->kind == TP3_PIECE_LINE || q->kind == TP3_PIECE_ARC || q->kind == TP3_PIECE_TAP) {
        tpnGeomEval(&q->geom, u, 0, d1, 0);
    } else if (q->kind == TP3_PIECE_BLEND) {
        if (q->bdeg == TP3_BDEG_SEPTIC) tpnBlendEval7(&q->blend, u, 0, d1); else
        tpnBlendEval(&q->blend, u, 0, d1);
        /* the rounding of the coefficients (about 1e-16 |p|) divided by H: a small blend far from the origin
         * carries it into its end directions */
        for (int i = 0; i < TPN_NAX; i++) {
            double m = 0.0;
            int nk = 6;                 /* the quintic sums rows 0..5 exactly as before; a degree-7 blend (scratch) sums all eight */
            if (q->bdeg == TP3_BDEG_SEPTIC) nk = TP3_BLEND_ROWS;
            for (int k = 0; k < nk; k++) m += (k + 1) * fabs(q->blend.c[k][i]);
            err->v[i] = 16.0 * DBL_EPSILON * m / q->blend.H;
        }
    }
}

tp3_chunk_reason tp3_chunk_validate(const tp3_chunk *c, uint64_t exp_seq, uint64_t epoch, double prev_s1)
{
    if (c->checksum != tp3_chunk_checksum(c)) return TP3_CHUNK_CHECKSUM;
    return tp3_chunk_words(c, exp_seq, epoch, prev_s1);
}

tp3_chunk_reason tp3_chunk_words(const tp3_chunk *c, uint64_t exp_seq, uint64_t epoch, double prev_s1)
{
    if (c->epoch != epoch) return TP3_CHUNK_BAD_EPOCH;
    if (c->seq != exp_seq) return TP3_CHUNK_BAD_SEQ;
    if (!(tp3_isfinite(c->s0) && tp3_isfinite(c->s1))) return TP3_CHUNK_NONFINITE;
    if (!(fabs(c->s0) <= TP3_S_MAX && fabs(c->s1) <= TP3_S_MAX)) return TP3_CHUNK_BAD_LIMITS;
    if (!(c->s1 > c->s0)) return TP3_CHUNK_EMPTY_RANGE;
    if (c->s0 != prev_s1 || !__builtin_signbit(c->s0) != !__builtin_signbit(prev_s1)) return TP3_CHUNK_GAP;   /* exact bits: the worker reuses the double; v28: -0.0 is refused at a section start */
    if (c->nreg < 1 || c->nreg > TP3_CHUNK_REGIONS) return TP3_CHUNK_BAD_REGIONS;
    if (c->reg[0].s0 != c->s0) return TP3_CHUNK_BAD_REGIONS;
    for (int i = 0; i < c->nreg; i++) {
        const tp3_region *r = &c->reg[i];
        if (!(tp3_isfinite(r->s0) && tp3_isfinite(r->V) && tp3_isfinite(r->A) && tp3_isfinite(r->J)))
            return TP3_CHUNK_NONFINITE;
        if (!(r->V >= 0.0 && r->A > 0.0 && r->J > 0.0)) return TP3_CHUNK_BAD_LIMITS;
        if (!(r->V <= TP3_V_MAX && r->A >= TP3_A_MIN && r->A <= TP3_A_MAX && r->J >= TP3_J_MIN && r->J <= TP3_J_MAX))
            return TP3_CHUNK_BAD_LIMITS;
        if (!(r->s0 < c->s1)) return TP3_CHUNK_BAD_REGIONS;
        if (i > 0 && !(r->s0 > c->reg[i - 1].s0)) return TP3_CHUNK_BAD_REGIONS;
        const tp3_region *b = &c->reg2[i];         /* D1 (B5): band 2 absent (all zero) or a faster, gentler set */
        if (!(tp3_isfinite(b->s0) && tp3_isfinite(b->V) && tp3_isfinite(b->A) && tp3_isfinite(b->J)))
            return TP3_CHUNK_NONFINITE;
        if (b->V == 0.0 && b->A == 0.0 && b->J == 0.0 && b->s0 == 0.0) continue;
        if (b->s0 != r->s0) return TP3_CHUNK_BAD_REGIONS;
        if (!(b->V >= r->V && b->V <= TP3_V_MAX && b->A >= TP3_A_MIN && b->A <= r->A && b->J >= TP3_J_MIN &&
              b->J <= r->J))
            return TP3_CHUNK_BAD_LIMITS;
    }
    return TP3_CHUNK_OK;
}

tp3_chunk *tp3_ring_claim(tp3_ring *r)
{
    uint64_t p = atomic_load_explicit(&r->prod, memory_order_relaxed);
    uint64_t c = atomic_load_explicit(&r->cons, memory_order_acquire);
    if (p - c >= TP3_RING_SLOTS) return 0;
    return &r->slot[p % TP3_RING_SLOTS];
}

void tp3_ring_publish(tp3_ring *r)
{
    uint64_t p = atomic_load_explicit(&r->prod, memory_order_relaxed);
    atomic_store_explicit(&r->prod, p + 1, memory_order_release);
}

uint64_t tp3_ring_available(tp3_ring *r, uint64_t consumer_next)
{
    return atomic_load_explicit(&r->prod, memory_order_acquire) - consumer_next;
}

const tp3_chunk *tp3_ring_peek(tp3_ring *r, uint64_t index)
{
    return &r->slot[index % TP3_RING_SLOTS];
}

void tp3_ring_release_to(tp3_ring *r, uint64_t index)
{
    atomic_store_explicit(&r->cons, index, memory_order_release);
}

void tp3_ring_heartbeat(tp3_ring *r)
{
    atomic_fetch_add_explicit(&r->heartbeat, 1, memory_order_relaxed);   /* orders nothing; liveness only */
}

uint64_t tp3_ring_heartbeat_read(tp3_ring *r)
{
    return atomic_load_explicit(&r->heartbeat, memory_order_relaxed);
}
