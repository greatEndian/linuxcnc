/* tp3chk_open.h -  / ra2 (R-A, SCRATCH): the checker's judge of the OPEN-PREFIX grammar (tp3_x1_shm.h). Included once by tp3chk.c, after x4_chunk_at is declared.
 * The checker derives every value itself from its own walks, sealed chunks and cells; the producer's words are only compared:
 *   wrong_x: W7 is not the bits of the previous step's declared end position (its declared anchor over its own pieces; an internal stop: that stop)
 *   wrong_previous_piece: W6 upper is not 1 + (seq of the sealed chunk at that same anchor - SEQ0), the successor at an edge
 *   wrong_v / wrong_a: W8 / W9 are not the bits of the state at the end of the previous step
 *   wrong_scale: W10 of an ordinary step is not the applied scale of the chain
 *   open_land_end: a LAND does not end at the stop_end + seg_end chunk of the chain's job
 *   coverage_understated: the advertised chunk or cell count is smaller than the walks need
 *   coverage_beyond_end: an advertised count reaches past the end of a closed job (it can never arrive)
 * A needed chunk or cell that is not sealed yet is a WAIT, never a pass: the accepted frontier does not move. */
/* IS THE STREAM CLOSED (no further cell, no successor of the job's last chunk)? A LAND judged sealed says so (stream_closed). The producer's last-cell mark alone says so only for a
 * stream that carries no open job (the behaviour before). On an open job the mark stays PENDING until the independently sealed stop_end + seg_end chunk of this job ends exactly on the
 * marked cell's end: until then the boundary wait stays. */
static int st_closed(void)
{
    uint64_t lo, hi;
    if (stream_closed) return 1;
    if (!mark_pend) return 0;
    if (!open_seen) return 1;
    if (!cell_sec_set) return 0;
    sec_range(cell_sec, &lo, &hi);
    if (lo < hi) {
        const kchunk_t *k = &ktab[(hi - 1u) % CHK_NCHUNK];
        if (k->job_seq0 == cell_sec && k->stop_end == 1 && k->seg_end && chk_dbits(k->s1) == chk_dbits(mark_s1)) stream_closed = 1;
    }
    return stream_closed;
}

static uint32_t x4_open_step(const uint64_t *W, const chain_t *c, int *origin_wait)
{
    const double ax = chk_bitsd(W[7]), sx = chk_bitsd(W[10]);
    const kchunk_t *ka;
    uint64_t lo, hi;
    if (WUT(!(W[5] & TP3_X1_F_OPEN), "open chain: a step without the OPEN flag", W[5], TP3_X1_F_OPEN)) return CG_X4ID;
    if (WUT(W[7] != chk_dbits(c->ox), "wrong_x: W7 is not the declared end position of the previous step (found, wanted)", W[7], chk_dbits(c->ox))) return CG_X4ID;
    ka = x4_chunk_at(c->x4q0, ax);
    sec_range(c->x4q0, &lo, &hi);
    if (!ka || (ka->s1 == ax && ka->stop_end != 1 && lo < hi && ka == &ktab[(hi - 1u) % CHK_NCHUNK])) {
        if (WUT(ck_broken, "open step: no sealed chunk at the anchor and the chunk chain is broken (x, horizon)", W[7], chk_dbits(ck_horizon))) return CG_X4ID;
        *origin_wait = 1;                                       /* the successor chunk is not sealed yet */
    } else if (WUT((W[6] >> 32) != 1u + (ka->seq - c->x4q0), "wrong_previous_piece: W6 upper is not 1 + (chunk seq at the anchor - SEQ0) (found, wanted)",
                   W[6] >> 32, 1u + (ka->seq - c->x4q0))) return CG_X4ID;
    if (W[5] & TP3_X1_F_LAND) {
        const kchunk_t *ke = x4_end_chunk(c->x4q0, sx);
        if (!ke) {
            if (WUT(ck_broken || sec_below(c->x4q0, sx, 1), "open_land_end: the LAND endpoint is not a chunk end of this job (W10, horizon)", W[10], chk_dbits(ck_horizon))) return CG_X4ID;
            *origin_wait = 1;
        } else if (WUT(ke->stop_end != 1 || !ke->seg_end || ke->job_seq0 != c->x4q0, "open_land_end: the LAND endpoint chunk does not end the job (seq, stop_end)", ke->seq, ke->stop_end)) return CG_X4ID;
    } else if (!(W[5] & TP3_X1_F_INTERNAL_STOP)) {
        if (WUT(W[10] != chk_dbits(c->x4s), "wrong_scale: W10 is not the chain's applied scale (found, wanted)", W[10], chk_dbits(c->x4s))) return CG_X4ID;
    }
    return 0;
}
static uint32_t x4_open_join(const uint64_t *W, const chain_t *c)
{
    uint32_t cg = 0;
    if (WUT(W[8] != chk_dbits(c->ov), "wrong_v: W8 is not the declared end speed of the previous step (found, wanted)", W[8], chk_dbits(c->ov))) cg |= CG_JOIN;
    if (WUT(W[9] != chk_dbits(c->oa), "wrong_a: W9 is not the declared end acceleration of the previous step (found, wanted)", W[9], chk_dbits(c->oa))) cg |= CG_JOIN;
    return cg;
}
/* the state at the step's end, from its own declared anchor over its own pieces (the producer's own recurrence, evaluated here) */
static void x4_open_decl(const uint64_t *W, chain_t *t, uint32_t n1)
{
    double x = chk_bitsd(W[7]), v = chk_bitsd(W[8]), a = chk_bitsd(W[9]);
    uint32_t k;
    for (k = 0; k < n1; k++) chk_eval(x, v, a, chk_bitsd(W[TP3_X1_STEPW + 2u * k]), chk_bitsd(W[TP3_X1_STEPW + 2u * k + 1u]), &x, &v, &a);
    t->ox = x;
    t->ov = v;
    t->oa = a;
}
/* the job's sealed prefix as it stands now: the walks of an open chain may use every chunk of the job sealed so far */
static void x4_open_refresh(chain_t *t)
{
    uint64_t lo, hi;
    sec_range(t->x4q0, &lo, &hi);
    if (lo < hi) {
        const kchunk_t *k = &ktab[(hi - 1u) % CHK_NCHUNK];
        t->x4q1 = k->seq;
        t->x4i1 = k->iseq + (uint64_t)k->nmid;
        t->x4send = chk_dbits(k->s1);
    }
}
/* the first sealed cell with s1 > x + win(s1) (the successor at an edge); ncell when none */
static unsigned x4_cell_owner(double x)
{
    unsigned lo = 0, hi = ncell;
    while (lo < hi) { const unsigned m = lo + (hi - lo) / 2u; if (cells[m].s1 > x + win_w(cells[m].s1)) hi = m; else lo = m + 1u; }
    return lo;
}
/* the advertised counts against what the walks of THIS entry need: from the anchor x0 to strictly beyond x_req = the highest position walked (xb) + the one-tick lookahead with the walks' own
 * magnitudes (tv, ta) and the J of the cell at xb. closed: no further chunk or cell of the job can come, so the last one owns beyond its end and a count past it is refused. */
static uint32_t x4_open_cover(const uint64_t *W, const chain_t *t, double x0, double xb, double tv, double ta, int closed, int *origin_wait)
{
    const kchunk_t *k0 = x4_chunk_at(t->x4q0, x0);
    uint64_t lo, hi, a, b, need, adv = (uint64_t)TP3_X1_COV_CH(W[5]) + 1u;
    unsigned c0, cj, c1;
    double x_req;
    sec_range(t->x4q0, &lo, &hi);
    if (!k0 || lo >= hi || ncell == 0u) { *origin_wait = 1; return 0; }
    cj = x4_cell_owner(xb);
    if (cj >= ncell) { if (!closed) { *origin_wait = 1; return 0; } cj = ncell - 1u; }
    x_req = xb + (tv * CHK_P2_T + ta * CHK_P2_T * CHK_P2_T * 0.5 + cells[cj].J * CHK_P2_T * CHK_P2_T * CHK_P2_T / 6.0);
    {   /* the anchor's cell: the first with s1 > x0 */
        unsigned l = 0, h = ncell;
        while (l < h) { const unsigned m = l + (h - l) / 2u; if (cells[m].s1 > x0) h = m; else l = m + 1u; }
        c0 = l < ncell ? l : ncell - 1u;
    }
    c1 = x4_cell_owner(x_req);
    if (c1 >= ncell) { if (!closed) { *origin_wait = 1; return 0; } c1 = ncell - 1u; }
    a = lo;
    b = hi;
    while (a < b) {
        const uint64_t m = a + (b - a) / 2u;
        if (ktab[m % CHK_NCHUNK].s1 > x_req + win_w(ktab[m % CHK_NCHUNK].s1)) b = m;
        else a = m + 1u;
    }
    if (a == hi) { if (!closed) { *origin_wait = 1; return 0; } a = hi - 1u; }
    need = ktab[a % CHK_NCHUNK].seq >= k0->seq ? ktab[a % CHK_NCHUNK].seq - k0->seq + 1u : 1u;
    if (WUT(adv < need, "coverage_understated: advertised chunk count below the count the walks need (advertised, needed)", adv, need)) return CG_X4ID;
    if (k0->seq + adv - 1u > ktab[(hi - 1u) % CHK_NCHUNK].seq) {
        if (WUT(closed, "coverage_beyond_end: advertised chunk count reaches past the closed job (advertised, needed)", adv, need)) return CG_X4ID;
        *origin_wait = 1;
    }
    adv = (uint64_t)TP3_X1_COV_CE(W[5]) + 1u;
    need = c1 >= c0 ? (uint64_t)(c1 - c0) + 1u : 1u;
    if (WUT(adv < need, "coverage_understated: advertised cell count below the count the walks need (advertised, needed)", adv, need)) return CG_X4ID;
    if ((uint64_t)c0 + adv > ncell) {
        if (WUT(closed, "coverage_beyond_end: advertised cell count reaches past the closed job (advertised, needed)", adv, need)) return CG_X4ID;
        *origin_wait = 1;
    }
    return 0;
}
