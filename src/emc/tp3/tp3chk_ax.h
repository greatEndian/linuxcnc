/* tp3chk_ax.h: LIMITS AXIS BY AXIS in the checker. A publication whose HEAD's record has the mark TP3_X1_AXES keeps the limits of every axis, with their signs, along the real path, and not V, A and J of
 * the cells. axjudge.h has to prove that for the step and for the whole stop behind it, on the checker's own copies of the pieces: an entry with the mark is sealed only with that proof. The walks keep every
 * other rule (position, order, rest, cover, crawl backwards), and so do the feed and the rule for prompt stops, whose rate test asks no more than a falling acceleration there (chk_p2_rate). Offline the mark
 * is not read. */
#include "axjudge.h"
static tp3_piece kpiece[CHK_NCHUNK];        /* beside ktab, same place: the piece of every kept chunk, as it passed the gates of the chunk */
static uint64_t n_ax, n_ax_ref;             /* entries judged, entries refused */

/* the limits of the nine axes as every other gate reads them, once for each configuration */
static const tpn_axlim *ax_limits(void)
{
    static tpn_axlim l;
    static uint64_t cfg = ~0ull;
    unsigned i;
    if (cfg != lim_cfg) {
        for (i = 0; i < TPN_NAX; i++) {
            chk_axis(lim[i], lim[TPN_NAX + i], lim[2u * TPN_NAX + i], 1, lim[3u * TPN_NAX], &l.vel[i], &l.acc[i], &l.jerk[i]);
            l.vel[i] = fmin(l.vel[i], 1e31);        /* an axis the machine does not have has a number no axis can reach: as large as the judge takes it */
            l.acc[i] = fmin(l.acc[i], 1e31);
            l.jerk[i] = fmin(l.jerk[i], 1e31);
        }
        cfg = lim_cfg;
    }
    return &l;
}

/* the kept pieces of the section, from the one that holds s to the first that begins behind xb, the furthest place of the walks */
static int ax_pieces(axj_span *p, double s, double xb)
{
    uint64_t a, b, hi, m;
    int n = 0;
    if (!cell_sec_set) return 0;
    sec_range(cell_sec, &a, &hi);
    b = hi;
    while (a < b) { m = a + (b - a) / 2u; if (ktab[m % CHK_NCHUNK].s1 < s) a = m + 1u; else b = m; }
    for (; a < hi; a++) {
        const kchunk_t *k = &ktab[a % CHK_NCHUNK];
        p[n].q = &kpiece[a % CHK_NCHUNK];
        p[n].s0 = k->s0;
        p[n++].s1 = k->s1;
        if (k->s0 > xb) break;
    }
    if (n > 0) p[n - 1].s1 += CHK_EPS;      /* the slack of a cell edge: the last end is passed by less than one unit in the last place */
    return n;
}

/* the motion in the words of a step or a stop: the border of a row cuts a word, not the motion, so neighbours with the same jerk are one piece again. The walks of the checker look at every word */
static int ax_motion(axj_mp *mo, const uint64_t *w, uint32_t n)
{
    uint32_t k;
    int m = 0;
    for (k = 0; k < n; k++) {
        const double j = chk_bitsd(w[2u * k]), h = chk_bitsd(w[2u * k + 1u]);
        if (m > 0 && mo[m - 1].j == j) mo[m - 1].h += h;
        else { mo[m].j = j; mo[m++].h = h; }
    }
    return m;
}

/* the step (n1 words, 0 at a HEAD) from s, v, a and the stop behind it (n2, 0 at rest). 0 = proved, CG_AXIS = refused */
static uint32_t ax_gate(const uint64_t *W, uint32_t n1, uint32_t n2, double s, double v, double a, double xb)
{
    static const char *const what[7] = { "", "over its limit of", "not proved below its limit of", "the way leaves the kept pieces", "the stop does not end at rest", "the motion goes backwards", "a number out of range" };
    static const char *const kind[3] = { "speed", "acceleration", "jerk" };
    static axj_span path[CHK_NCHUNK];
    static axj_mp mo[TP3_X1_CAP1 > TP3_X1_CAP2 ? TP3_X1_CAP1 : TP3_X1_CAP2];
    static char text[96];
    const int np = ax_pieces(path, s, xb);
    axj_state st;
    axj_why y;
    int r;
    n_ax++;
    axj_why_clear(&y);
    r = np == 0 ? AXJ_COVERAGE : axj_state_init(&st, s, v, a) ? AXJ_BAD_INPUT : AXJ_OK;
    if (r == AXJ_OK) r = axj_walk(ax_limits(), path, np, &st, mo, ax_motion(mo, W + TP3_X1_STEPW, n1), 0, &y);
    if (r == AXJ_OK && n2 > 0u) r = axj_walk(ax_limits(), path, np, &st, mo, ax_motion(mo, W + TP3_X1_STOPW, n2), 1, &y);
    if (r == AXJ_OK) return 0;
    n_ax_ref++;
    if (y.axis >= 0 && y.quantity >= 0) snprintf(text, sizeof text, "axis %c, %s %s (value, limit)", "XYZABCUVW"[y.axis], kind[y.quantity], what[r]);
    else snprintf(text, sizeof text, "axis by axis: %s (value, limit)", what[r]);
    why_d(__LINE__, text, y.value, y.limit);
    return CG_AXIS;
}

/* only on a machine whose joints are its axes. Realtime says so on the pin the planner reads, too, before the first move goes out */
static int ax_joints(void)
{
    static hal_query_t q;
    if (!q.name) {
        q.name = "tp3mod.joint-rows";
        q.qtype = HAL_QTYPE_PIN;
        q.pp.type = HAL_SINT;
        if (hal_getref_p(&q) != 0) { q.name = 0; return -1; }
    }
    return hal_get_si32(q.pp.ref.s);
}
