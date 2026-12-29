/********************************************************************
* Description: tp3chk_eprec.h
*   the per stream epoch closure receipts of tp3chk in a fixed ring with a spill file. Non-RT only, included by
*   tp3chk.c (and its control); static storage, one instance per process, checker thread only.
*     ring    eprec[CHK_NEPREC]; record q lives in slot q % CHK_NEPREC
*     spill   when a slot is reused, its record is written first (binary chk_eprec) to "<-o path>.epr", or to tmpfile without
*             -o; opened at the first spill only, so a run with at most CHK_NEPREC epochs opens no file and does no I/O
*     print   chk_eprec_rewind, then chk_eprec_print: the spilled records, then the ring, through one format; may run any
*             number of times with the same bytes
*     loss    a record that cannot be written or read back counts in *over (the caller's n_eprec_over). A failed write or flush
*             ends the spill for good: nothing in the file is trusted after it.
*
* License: GPL Version 2
* System: Linux
********************************************************************/
#ifndef TP3CHK_EPREC_H
#define TP3CHK_EPREC_H

#include <stdio.h>
#include <stdint.h>

#ifndef CHK_NEPREC
#define CHK_NEPREC 1024u                 /* per stream epoch closure receipts kept in RAM; overridable for the control */
#endif

/* + the stamps written under this xe: count, first / last serial, first / last hash */
typedef struct { uint64_t xe, sid, ncell, inc; int closed, ent; uint64_t st_n, st_first, st_last, st_fh, st_lh; } chk_eprec;

static chk_eprec eprec[CHK_NEPREC];
static FILE *eprec_f;                    /* the spill file, 0 until the first spill */
static int eprec_tried;                  /* the open was tried (once) */
static int eprec_ioerr;                  /* a write, flush or seek failed: sticky */
static uint64_t eprec_spilled;           /* records accepted by fwrite: the file holds records 0 .. eprec_spilled - 1 */
static uint64_t eprec_readable;          /* of those, the number the last chk_eprec_rewind could read back */
static char eprec_path[4352];            /* empty: tmpfile */
static char eprec_iobuf[65536];          /* static: no heap buffer, locked with the rest under mlockall */

static inline void chk_eprec_setpath(const char *outp)
{
    if (!outp) return;
    if (snprintf(eprec_path, sizeof eprec_path, "%s.epr", outp) >= (int)sizeof eprec_path) eprec_path[0] = '\0';
}

static inline void chk_eprec_open(void)
{
    if (eprec_tried) return;
    eprec_tried = 1;
    eprec_f = eprec_path[0] ? fopen(eprec_path, "w+b") : tmpfile();
    if (eprec_f) (void)setvbuf(eprec_f, eprec_iobuf, _IOFBF, sizeof eprec_iobuf);
}

/* store record number *n; the record it displaces from the ring goes to the spill file first */
static inline void chk_eprec_store(const chk_eprec *er, uint64_t *n, uint64_t *over)
{
    chk_eprec *slot = &eprec[*n % CHK_NEPREC];
    if (*n >= CHK_NEPREC) {
        chk_eprec_open();
        if (eprec_f && !eprec_ioerr && fwrite(slot, sizeof *slot, 1, eprec_f) == 1) eprec_spilled++;
        else {
            eprec_ioerr = 1;
            ++*over;
        }
    }
    *slot = *er;
    ++*n;
}

/* before the report header: read the spill back once and set *over to the records of 0 .. n - 1 that cannot be printed (an
 * assignment, so a second report has the same figure); leaves the file at its start for chk_eprec_print */
static inline void chk_eprec_rewind(uint64_t n, uint64_t *over)
{
    chk_eprec t;
    eprec_readable = 0u;
    if (eprec_f) {
        if (fflush(eprec_f) != 0 || ferror(eprec_f)) eprec_ioerr = 1;
        clearerr(eprec_f);
        if (!eprec_ioerr && fseek(eprec_f, 0L, SEEK_SET) != 0) eprec_ioerr = 1;
        if (!eprec_ioerr) {
            while (eprec_readable < eprec_spilled && fread(&t, sizeof t, 1, eprec_f) == 1) eprec_readable++;
            clearerr(eprec_f);
            if (fseek(eprec_f, 0L, SEEK_SET) != 0) {
                eprec_ioerr = 1;
                eprec_readable = 0u;
            }
        }
    }
    if (n > CHK_NEPREC) *over = (n - CHK_NEPREC) - eprec_readable;
}

/* record q of n, asked in the order 0, 1, 2, .. after chk_eprec_rewind: 1 = *out written, 0 = lost */
static inline int chk_eprec_get(uint64_t q, uint64_t n, chk_eprec *out)
{
    uint64_t first = n > CHK_NEPREC ? n - CHK_NEPREC : 0u;
    if (q >= first) {
        *out = eprec[q % CHK_NEPREC];
        return 1;
    }
    return q < eprec_readable && fread(out, sizeof *out, 1, eprec_f) == 1;
}

/* the epoch lines (the format of epochs_v 2, unchanged), then the spill line only when records left the ring */
static inline void chk_eprec_print(FILE *f, uint64_t n)
{
    uint64_t q;
    chk_eprec er;
    for (q = 0; q < n; q++) {
        if (!chk_eprec_get(q, n, &er)) continue;
        fprintf(f, "# tp3chk: epoch %llu xe %llu sid %llu cells %llu entries %d closed %d incomplete %llu stamps %llu first %llu last %llu fh %016llx lh %016llx\n", (unsigned long long)q, (unsigned long long)er.xe,
                (unsigned long long)er.sid, (unsigned long long)er.ncell, er.ent, er.closed, (unsigned long long)er.inc,
                (unsigned long long)er.st_n, (unsigned long long)er.st_first, (unsigned long long)er.st_last, (unsigned long long)er.st_fh, (unsigned long long)er.st_lh);
    }
    if (n > CHK_NEPREC) {
        if (eprec_f) (void)fseek(eprec_f, 0L, SEEK_END);     /* back to the append position (a read is followed by a write) */
        fprintf(f, "# tp3chk: epochs_spill records %llu write_fail %llu\n", (unsigned long long)eprec_readable,
                (unsigned long long)((n - CHK_NEPREC) - eprec_readable));
    }
}

static inline void chk_eprec_close(void)
{
    if (eprec_f) (void)fclose(eprec_f);
    eprec_f = 0;
}

#endif
