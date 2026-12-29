#ifndef TP3_CPU_LIST_H
#define TP3_CPU_LIST_H
#include <stdint.h>

static inline int chk_cpulist(const char *s, uint64_t *mask)
{
    uint64_t m = 0;
    const char *p = s;
    if (!p || !*p) return -1;
    for (;;) {
        unsigned lo = 0, hi, nd = 0, c;
        if (*p < '0' || *p > '9') return -1;
        while (*p >= '0' && *p <= '9') { lo = lo * 10u + (unsigned)(*p - '0'); if (++nd > 2u) return -1; p++; }
        hi = lo;
        if (*p == '-') {
            unsigned nd2 = 0;
            hi = 0;
            p++;
            if (*p < '0' || *p > '9') return -1;
            while (*p >= '0' && *p <= '9') { hi = hi * 10u + (unsigned)(*p - '0'); if (++nd2 > 2u) return -1; p++; }
        }
        if (lo > hi || hi > 63u) return -1;
        for (c = lo; c <= hi; c++) m |= 1ull << c;
        if (*p == ',') { p++; continue; }
        if (*p == '\n') p++;
        if (*p != '\0') return -1;
        break;
    }
    *mask = m;
    return 0;
}
#endif
