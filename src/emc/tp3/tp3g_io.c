/* tp3g_io.c: stage 2, S1.1a (see tp3g_io.h). */
#include <errno.h>
#include <stdlib.h>
#include "tp3g_io.h"

long tp3g_bytes_of(const tp3g_pc *p, int n)
{
    long b = 0;
    int k;

    for (k = 0; k < n; k++)
        b += (p[k].h == TP3G_T) ? 8 : 16;
    return b;
}


