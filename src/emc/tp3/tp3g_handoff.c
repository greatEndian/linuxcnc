/* tp3g_handoff.c: see tp3g_handoff.h. nRT only; no allocation, no wait. HELD CANDIDATE, NOT WIRED. */
#include <string.h>
#include <math.h>
#include "tp3g_handoff.h"
#include "tp3g_axis.h"

static const char *const ho_text[TP3G_HO_NCODES] = {
    "ok",
    "a NULL argument",
    "a section is still posted or taken",
    "the row count is outside 1 .. TP3G_SEC_ROWS",
    "an identity word is not valid",
    "a row word is not valid",
    "a row feed is not finite, not above 0 or above TP3_V_MAX",
    "the epoch is below the last accepted epoch",
    "the section does not follow the last accepted one of its epoch",
    "the epoch or the section index is beyond the sid range",
    "nothing taken",
    "not the exact TP3ROWS1 grammar, or an I/O error",
};

const char *tp3g_ho_why(int code)
{
    return code >= 0 && code < TP3G_HO_NCODES ? ho_text[code] : "unknown";
}

static int bits_eq(double a, double b)
{
    return memcmp(&a, &b, sizeof a) == 0;
}

static uint64_t ho_bits(double a)     /* the raw word (+0.0 is 0, -0.0 is not) */
{
    uint64_t w;
    memcpy(&w, &a, sizeof w);
    return w;
}

static int s_ok(double s)
{
    return isfinite(s) && fabs(s) <= TP3_S_MAX;
}

static int pos(double x)
{
    return isfinite(x) && x > 0.0;
}

static int kind_ok(int kind)
{
    return kind == TP3G_REST_EPOCH_START || kind == TP3G_REST_AFTER_CLOSE;
}

/* never NULL (a %s argument); "INVALID" is never printed for a checked job and never accepted by the reader */
static const char *kind_name(int kind)
{
    return kind == TP3G_REST_EPOCH_START ? "EPOCH_START" : kind == TP3G_REST_AFTER_CLOSE ? "AFTER_CLOSE" : "INVALID";
}

/* the words of one section, wherever they are held (the wire's section, a job, a parsed file): N, IDENT, ROWS, FEED in that order */
static int words(uint64_t seq_first, uint64_t seq_last, uint64_t iseq_first, uint64_t iseq_last, uint64_t cfg_id, int kind,
        double rest_s, double origin, double s_end, int n, const tp3g_row *rows, const double *F)
{
    int k;
    if (n < 1 || n > TP3G_SEC_ROWS) {
        return TP3G_HO_N;
    }
    if (!kind_ok(kind) || seq_last < seq_first || iseq_last < iseq_first || cfg_id == 0u
            || (kind == TP3G_REST_EPOCH_START && seq_first != 0u) || (kind == TP3G_REST_AFTER_CLOSE && seq_first == 0u)
            || !s_ok(origin) || !s_ok(s_end) || !s_ok(rest_s) || !(s_end > origin) || !bits_eq(rest_s, origin)) {
        return TP3G_HO_IDENT;
    }
    if (!bits_eq(rows[0].s0, origin) || !bits_eq(rows[n - 1].s1, s_end)) {     /* absolute rows: first s0 = origin, last s1 = s_end, bit for bit (at origin +0.0 the old rule) */
        return TP3G_HO_ROWS;
    }
    for (k = 0; k < n; k++) {
        const tp3g_row *r = &rows[k];
        if (!isfinite(r->s0) || !isfinite(r->s1) || !(r->s1 > r->s0) || !pos(r->V) || !pos(r->A) || !pos(r->J)
                || (k > 0 && !bits_eq(r->s0, rows[k - 1].s1))) {
            return TP3G_HO_ROWS;
        }
    }
    for (k = 0; k < n; k++) {
        if (!pos(F[k]) || F[k] > TP3_V_MAX) {
            return TP3G_HO_FEED;
        }
    }
    return TP3G_HO_OK;
}

static int job_words(const tp3g_ho_job *j)
{
    return words(j->seq_first, j->seq_last, j->iseq_first, j->iseq_last, j->cfg_id, j->planned_rest_kind, j->planned_rest_s, j->origin,
            j->s_end, j->n, j->rows, j->rowF);
}

void tp3g_ho_init(tp3g_ho_box *b)
{
    if (b) {
        memset(b, 0, sizeof(*b));
    }
}

int tp3g_ho_check(const tp3g_secwire_sec *s)
{
    if (!s) {
        return TP3G_HO_ARG;
    }
    return words(s->seq_first, s->seq_last, s->iseq_first, s->iseq_last, s->cfg_id, s->rest_kind, s->rest_s, s->origin, s->s_end, s->n,
            s->rows, s->rowF);
}

/* a refusal: .last and one counter, nothing else */
static int refuse(tp3g_ho_box *b, int code, uint64_t *count)
{
    b->last = code;
    (*count)++;
    return code;
}

int tp3g_ho_post(tp3g_ho_box *b, const tp3g_secwire_sec *s)
{
    int rc, k;
    uint32_t idx;
    if (!b || !s) {
        if (b) {
            b->last = TP3G_HO_ARG;
        }
        return TP3G_HO_ARG;
    }
    if (b->state != 0) {
        return refuse(b, TP3G_HO_BUSY, &b->nbusy);
    }
    rc = tp3g_ho_check(s);
    if (rc == TP3G_HO_N) {
        return refuse(b, rc, &b->ncap);
    }
    if (rc != TP3G_HO_OK) {
        return refuse(b, rc, &b->nbad);
    }
    if (b->have_epoch && s->epoch < b->epoch) {
        return refuse(b, TP3G_HO_EPOCH, &b->norder);
    }
    if (b->have_epoch && s->epoch == b->epoch && s->seq_first <= b->seq_last) {
        return refuse(b, TP3G_HO_ORDER, &b->norder);
    }
    idx = (b->have_epoch && s->epoch == b->epoch) ? b->next_k : 0u;
    if (s->epoch >= TP3G_HO_EPOCH_CAP || idx > TP3G_HO_K_MAX) {
        return refuse(b, TP3G_HO_CAP, &b->ncap);
    }
    /* accepted: the whole section is copied (no pointer into the wire is kept), then the slot is posted */
    memset(&b->job, 0, sizeof(b->job));
    b->job.epoch = s->epoch;
    b->job.seq_first = s->seq_first;
    b->job.seq_last = s->seq_last;
    b->job.iseq_first = s->iseq_first;
    b->job.iseq_last = s->iseq_last;
    b->job.cfg_id = s->cfg_id;
    b->job.planned_rest_kind = s->rest_kind;
    b->job.planned_rest_s = s->rest_s;
    b->job.origin = s->origin;
    b->job.s_end = s->s_end; b->job.own = s->own;
    b->job.n = s->n;
    b->job.k = idx;
    b->job.sid = tp3_job_encode((uint32_t)s->epoch, idx);             /* epoch < TP3G_HO_EPOCH_CAP, idx <= TP3G_HO_K_MAX: refused above */
    memcpy(b->job.rows, s->rows, (size_t)s->n * sizeof(tp3g_row));
    memcpy(b->job.rowF, s->rowF, (size_t)s->n * sizeof(double));
    for (k = 0; k < s->n; k++) {
        b->job.tab[k].s0 = s->rows[k].s0;
        b->job.tab[k].s1 = s->rows[k].s1;
        b->job.tab[k].V = s->rows[k].V;
        b->job.tab[k].A = s->rows[k].A;
        b->job.tab[k].J = s->rows[k].J;
    }
    b->have_epoch = 1;
    b->epoch = s->epoch;
    b->seq_last = s->seq_last;
    b->next_k = idx + 1u;
    b->npost++;
    b->last = TP3G_HO_OK;
    b->state = 1;
    return TP3G_HO_OK;
}

const tp3g_ho_job *tp3g_ho_take(tp3g_ho_box *b)
{
    if (!b || b->state != 1) {
        return NULL;
    }
    b->state = 2;
    return &b->job;
}

int tp3g_ho_done(tp3g_ho_box *b)
{
    if (!b) {
        return TP3G_HO_ARG;
    }
    if (b->state != 2) {
        return TP3G_HO_NONE;
    }
    b->state = 0;
    b->ndone++;
    return TP3G_HO_OK;
}

int tp3g_ho_secin(const tp3g_ho_job *j, tp3g_secin *in)
{
    double fmax = 0.0;
    int k;
    if (!j || !in) {
        return TP3G_HO_ARG;
    }
    memset(in, 0, sizeof(*in));
    if (j->n < 1 || j->n > TP3G_SEC_ROWS) {
        return TP3G_HO_N;
    }
    for (k = 0; k < j->n; k++) {
        if (j->rowF[k] > fmax) {
            fmax = j->rowF[k];
        }
    }
    in->rows = j->rows;
    in->x0 = j->origin;                 /* the generator and its K7 / rest observers start at the planned origin (absolute domain); +0.0 for k 0 */
    in->n = j->n;
    in->m = 1e-7;                       /* as tp3g_intake_secin, field by field */
    in->feed = fmax;                    /* not read under rowF (tp3g_run_section takes the fold maximum) */
    in->hmax = TP3G_INTAKE_HMAX;    /* as tp3g_intake_secin: s of stop duration */
    in->budget = TP3G_INTAKE_BUDGET;  /* 1 ms ticks per tick_max walk */
    in->maxsteps = TP3G_S7_UNBOUNDED;
    in->use_latch = 1;
    in->smooth = 1;
    in->period = tp3g_stop_n;
    in->composed = 1;
    in->rowF = j->rowF;                 /* the fold happens in tp3g_run_section only */
    in->ovr = 1.0;                      /* the pilot's 100 % */
    return TP3G_HO_OK;
}

#define HO_LINE 512

static int head_line(char *buf, size_t cap, const tp3g_ho_job *j, const char *kind)
{
    int len = snprintf(buf, cap, "epoch %llu seq %llu %llu iseq %llu %llu cfg %llu planned_rest %s %a origin %a s_end %a\n",
            (unsigned long long)j->epoch, (unsigned long long)j->seq_first, (unsigned long long)j->seq_last,
            (unsigned long long)j->iseq_first, (unsigned long long)j->iseq_last, (unsigned long long)j->cfg_id, kind, j->planned_rest_s,
            j->origin, j->s_end);
    return len > 0 && (size_t)len < cap;
}

static int row_line(char *buf, size_t cap, const tp3g_row *r, double F)
{
    int len = snprintf(buf, cap, "%a\t%a\t%a\t%a\t%a\t%a\n", r->s0, r->s1, r->V, r->A, r->J, F);
    return len > 0 && (size_t)len < cap;
}

int tp3g_ho_write_rows(FILE *f, const tp3g_ho_job *j)
{
    char line[HO_LINE];
    int rc, k;
    if (!f || !j) {
        return TP3G_HO_ARG;
    }
    rc = job_words(j);
    if (rc != TP3G_HO_OK) {
        return rc;                      /* nothing is written for a refused job */
    }
    if (j->k != 0u || j->planned_rest_kind != TP3G_REST_EPOCH_START || ho_bits(j->origin) != 0ull || ho_bits(j->rows[0].s0) != 0ull) {
        return TP3G_HO_GRAMMAR;         /* TP3ROWS1 is the legacy k 0 / EPOCH_START / origin +0.0 domain ONLY (there absolute == relative, bit for bit); a later or
                                         * nonzero-origin job is never written in this grammar (no version would tell the reader its domain): refused, nothing written */
    }
    if (!head_line(line, sizeof line, j, kind_name(j->planned_rest_kind)) || fputs("TP3ROWS1\n", f) == EOF || fputs(line, f) == EOF
            || fprintf(f, "n %d\n", j->n) < 0) {
        return TP3G_HO_GRAMMAR;
    }
    for (k = 0; k < j->n; k++) {
        if (!row_line(line, sizeof line, &j->rows[k], j->rowF[k]) || fputs(line, f) == EOF) {
            return TP3G_HO_GRAMMAR;
        }
    }
    if (fputs("end\n", f) == EOF || fflush(f) != 0 || ferror(f)) {
        return TP3G_HO_GRAMMAR;
    }
    return TP3G_HO_OK;
}


