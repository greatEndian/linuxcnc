/* tp3g_cells.c: see tp3g_cells.h. nRT only, pure: no allocation, no I/O, no wait, no shared memory. HELD CANDIDATE, NOT WIRED. */
#include <string.h>
#include <math.h>
#include "tp3g_cells.h"

static const char *const ce_text[TP3G_CE_N] = {
    "ok",
    "a NULL argument or a capacity below 1",
    "the row count is outside 1 .. TP3G_CELLS_CAP or above the caller's capacity",
    "an identity word of the job is not valid",
    "not the first section at origin +0.0 (K-K: EPOCH_START, k 0, origin +0.0)",
    "a row word is not valid",
    "a row word is outside the checker's cell ranges",
    "a row feed is not finite, not above 0 or above TP3_V_MAX",
};

const char *tp3g_ce_why(int code)
{
    return code >= 0 && code < TP3G_CE_N ? ce_text[code] : "unknown";
}

static int bits_eq(double a, double b)
{
    return memcmp(&a, &b, sizeof a) == 0;
}

static int s_ok(double s)
{
    return isfinite(s) && fabs(s) <= TP3_S_MAX;
}

static int pos(double x)
{
    return isfinite(x) && x > 0.0;
}

/* tp3chk.c do_cell (blob 0c0b7a63b040, lines 1029-1031): the CG_CELL word predicate, restated word for word; first = no previous cell
 * (the checker's ncell == 0). Fail closed: one positive conjunction, so a NaN fails every compare. */
static int chk_word(double s0, double s1, double V, double A, double J, int first, double prev_s1)
{
    return isfinite(s0) && isfinite(s1) && isfinite(V) && isfinite(A) && isfinite(J) && fabs(s0) <= TP3_S_MAX && fabs(s1) <= TP3_S_MAX
        && s1 > s0 && (first || s0 == prev_s1) && V >= 0.0 && A > 0.0 && J > 0.0 && V <= TP3_V_MAX && A >= TP3_A_MIN && A <= TP3_A_MAX
        && J >= TP3_J_MIN && J <= TP3_J_MAX;
}

/* IDENT: tp3g_handoff.c words identity rule (restated), then the job's k / sid / tab words; 1 = valid. n is already in 1 .. TP3G_CELLS_CAP */
static int ident_ok(const tp3g_ho_job *j)
{
    int k, kind = j->planned_rest_kind;
    if (!(kind == TP3G_REST_EPOCH_START || kind == TP3G_REST_AFTER_CLOSE) || j->seq_last < j->seq_first || j->iseq_last < j->iseq_first
            || j->cfg_id == 0u || (kind == TP3G_REST_EPOCH_START && j->seq_first != 0u) || (kind == TP3G_REST_AFTER_CLOSE && j->seq_first == 0u)
            || !s_ok(j->origin) || !s_ok(j->s_end) || !s_ok(j->planned_rest_s) || !(j->s_end > j->origin)
            || !bits_eq(j->planned_rest_s, j->origin)) {
        return 0;
    }
    if (j->k > TP3G_HO_K_MAX) {
        return 0;
    }
    /* a posted job: sid = tp3_job_encode(epoch, k), computed only for epoch < 2^22 and k <= TP3G_HO_K_MAX; the file twin: k 0, sid 1 */
    if (!((j->k == 0u && j->sid == 1u) || (j->epoch < TP3G_HO_EPOCH_CAP && j->sid == tp3_job_encode((uint32_t)j->epoch, j->k)))) {
        return 0;
    }
    for (k = 0; k < j->n; k++) {
        if (!bits_eq(j->tab[k].s0, j->rows[k].s0) || !bits_eq(j->tab[k].s1, j->rows[k].s1) || !bits_eq(j->tab[k].V, j->rows[k].V)
                || !bits_eq(j->tab[k].A, j->rows[k].A) || !bits_eq(j->tab[k].J, j->rows[k].J)) {
            return 0;
        }
    }
    return 1;
}

/* ROWS: tp3g_handoff.c words row rule (restated, absolute rows); 1 = valid */
static int rows_ok(const tp3g_ho_job *j)
{
    const tp3g_row *r = j->rows;
    int k, n = j->n;
    if (!bits_eq(r[0].s0, j->origin) || !bits_eq(r[n - 1].s1, j->s_end)) {      /* absolute rows (first s0 = origin, last s1 = s_end, bit for bit); at origin +0.0 the old rule */
        return 0;
    }
    for (k = 0; k < n; k++) {
        if (!isfinite(r[k].s0) || !isfinite(r[k].s1) || !(r[k].s1 > r[k].s0) || !pos(r[k].V) || !pos(r[k].A) || !pos(r[k].J)
                || (k > 0 && !bits_eq(r[k].s0, r[k - 1].s1))) {
            return 0;
        }
    }
    return 1;
}

int tp3g_cells_of_job(const tp3g_ho_job *j, unsigned char (*rec)[TP3G_CELL_BYTES], int cap, int *n)
{
    int k, nr;
    uint32_t nf = TP3G_CELL_NOFLIP;
    if (!j || !rec || !n || cap < 1) {
        return TP3G_CE_ARG;
    }
    nr = j->n;
    if (nr < 1 || nr > TP3G_CELLS_CAP || nr > cap) {
        return TP3G_CE_CAP;
    }
    if (!ident_ok(j)) {
        return TP3G_CE_IDENT;
    }
    /*  K: K-K initial exactly as before (EPOCH_START, k 0, origin +0.0 bit for bit); a later job of the epoch only as AFTER_CLOSE with k >= 1 (its origin is the
     * previous planned s_end: the planner and the producer bind it to the previous job, bit for bit; here the job alone is judged). Anything else is ORIGIN, as before */
    if (j->planned_rest_kind == TP3G_REST_EPOCH_START ? (j->k != 0u || !bits_eq(j->origin, 0.0)) : (j->planned_rest_kind != TP3G_REST_AFTER_CLOSE || j->k == 0u || !bits_eq(j->origin, 0.0))) {        /* v28: AFTER_CLOSE origin is +0.0 too */
        return TP3G_CE_ORIGIN;
    }
    if (!rows_ok(j)) {
        return TP3G_CE_ROWS;
    }
    for (k = 0; k < nr; k++) {
        const tp3g_row *r = &j->rows[k];
        if (!chk_word(r->s0, r->s1, r->V, r->A, r->J, k == 0, k > 0 ? j->rows[k - 1].s1 : 0.0)) {
            return TP3G_CE_RANGE;
        }
    }
    for (k = 0; k < nr; k++) {
        if (!pos(j->rowF[k]) || j->rowF[k] > TP3_V_MAX) {
            return TP3G_CE_FEED;
        }
    }
    /* accepted: every record, then the count (k < nr <= cap: every write is inside the caller's records) */
    for (k = 0; k < nr; k++) {
        unsigned char *p = rec[k];
        memset(p, 0, TP3G_CELL_BYTES);
        memcpy(p, &nf, 4);
        memcpy(p + 16 + 2 * 8, &j->rows[k].s0, 8);
        memcpy(p + 16 + 3 * 8, &j->rows[k].s1, 8);
        memcpy(p + 16 + 4 * 8, &j->rows[k].V, 8);
        memcpy(p + 16 + 5 * 8, &j->rows[k].A, 8);
        memcpy(p + 16 + 6 * 8, &j->rows[k].J, 8);
    }
    *n = nr;
    return TP3G_CE_OK;
}


