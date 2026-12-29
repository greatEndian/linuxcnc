/* tp3g_io.h:  stage 2, S1.1a. The generator's token decisions and number I/O (gen2.py:230-239). Native files write every
 * double as a C99 hex float (exact round trip); reading accepts hex or decimal (strtod, correctly rounded, as Python's float). */
#ifndef TP3G_IO_H
#define TP3G_IO_H
#include <stdio.h>
#include "tp3g_arith.h"

/* gen2.py:231 tok: the token is "j" alone when h == T, else "j:h" (D23); this is the decision, the text form is the caller's */
static inline int tp3g_tok_is_short(double j, double h) { (void)j; return h == TP3G_T; }
/* gen2.py:239 bytes_of: 8 per piece with h == T, else 16 (D25) */
long tp3g_bytes_of(const tp3g_pc *p, int n);
/* gen2.py:235 pieces_of: the ticks flattened in order, pieces with h > 0.0 only (D24); returns the count, or -1 above cap */
/* one double as a C99 hex float */

#endif
