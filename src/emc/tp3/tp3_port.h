/* TP3-R11 model: portability shim. Host tests use libc; the RT module (P3) maps these to rtapi. */
#ifndef TP3_PORT_H
#define TP3_PORT_H
/* every NaN/inf guard in TP3 uses isfinite; -ffast-math / -ffinite-math-only let the compiler fold it to 1 and
 * silently disable all fail-closed checks (P2.6 adversarial). LinuxCNC's RT flags already use -fno-fast-math
 * (src/Makefile, Makefile.modinc); this makes the dependency explicit for any other build. */
#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__)
#error "TP3 relies on NaN/inf checks: do not build with -ffast-math or -ffinite-math-only"
#endif
#if defined(RTAPI) && !defined(TP3_RTAPI)
#error "the RT build of TP3 needs -DTP3_RTAPI (rtapi headers only)"
#endif
#ifdef TP3_RTAPI                             /* RT module: rtapi headers only (RTAI kernel builds reject libc) */
#include "rtapi_math.h"                       /* fabs, sqrt, isfinite; includes <float.h> (DBL_MAX, DBL_EPSILON) */
#include "rtapi_atomic.h"
#include "rtapi_stdint.h"
#include "rtapi_string.h"                     /* memcpy, memmove, memset */
#define tp3_isfinite(x) (isfinite(x))
#define TP3_U32_MAX RTAPI_UINT32_MAX
#else
#include <math.h>
#include <float.h>
#include <string.h>
#include <stdatomic.h>
#include <stdint.h>
#define tp3_isfinite(x) (isfinite(x))
#define TP3_U32_MAX UINT32_MAX
#endif
/* sane physical ranges for published limits (P2.6 audit): finite-but-huge or tiny values overflow the profile
 * algebra (2 A^2, J D, dt^3); a chunk outside them is invalid (BAD_LIMITS), never clamped */
#define TP3_V_MAX 1e6        /* mm/s or deg/s */
#define TP3_A_MIN 1e-3
#define TP3_A_MAX 1e9
#define TP3_J_MIN 1e-3
#define TP3_J_MAX 1e12
#define TP3_S_MAX 1e9        /* |s| (1000 km of path; ulp ~1e-7 mm; at 1e12 the ulp is ~1e-4 mm) */
#endif
