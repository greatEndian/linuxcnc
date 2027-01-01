/* The servo period and the unit of length of the machine file, read in one way by planner and checker (Linux nRT process startup only) */
#ifndef TP3_INI_PERIOD_H
#define TP3_INI_PERIOD_H

#include <errno.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <strings.h>
#include <inifile.h>

/* [EMCMOT]SERVO_PERIOD in ns: a whole number and nothing else. 0 = missing or not usable. *exact = 1: a third of a millisecond, which has its own route */
static inline uint32_t tp3_ini_period_ns(int *exact)
{
    const char *ini = getenv("INI_FILE_NAME");
    char txt[64], *s = txt, *end;
    unsigned long long ns;
    *exact = 0;
    if (!ini || !*ini || iniFindString(ini, "SERVO_PERIOD", "EMCMOT", txt, sizeof txt) != 0) return 0;
    while (*s == ' ' || *s == '\t') s++;
    if (*s < '0' || *s > '9') return 0;
    errno = 0;
    ns = strtoull(s, &end, 10);
    while (*end == ' ' || *end == '\t') end++;
    if (errno != 0 || *end != '\0' || ns < 1000u || ns > 65535000u) return 0;
    *exact = ns == 333333u;
    return (uint32_t)ns;
}

/* THE STOP PERIOD: one braking track is calculated behind every so many steps of 1 ms. It comes from [TP3]DISCREPANCY_TIME, the time in ms that the safety system waits before it acts by itself. A stop begins at most N - 1 ms
 * behind the step it is taken from; with the servo cycle that reads the request and the one whose output changes first that is N + 2 ms, and one more with a servo period above 1 ms (with 24 steps only above 1.5 ms).
 * Not given: 26 ms, 24 steps; a stored stop has no room for more, so a longer time changes nothing. 0 = the value cannot be used; *least = the shortest time that can be kept */
#define TP3_STOP_STEPS 24
static inline int tp3_ini_stop_steps(uint32_t period_ns, double *least)
{
    const char *ini = getenv("INI_FILE_NAME");
    char txt[64];
    double d = 0.0;
    int n;
    *least = period_ns > 1000000u ? 4.0 : 3.0;
    if (!ini || !*ini || iniFindString(ini, "DISCREPANCY_TIME", "TP3", txt, sizeof txt) != 0) return TP3_STOP_STEPS;
    if (iniFindDouble(ini, "DISCREPANCY_TIME", "TP3", &d) != 0 || !isfinite(d) || d < *least - 1e-9) return 0;
    if (d >= (period_ns > 1500000u ? 27.0 : 26.0) - 1e-9) return TP3_STOP_STEPS;
    n = (int)(d + 1e-9) - (period_ns > 1000000u ? 3 : 2);
    return n < TP3_STOP_STEPS ? n : TP3_STOP_STEPS - 1;
}

/* [TP3]STOP_EVERY: PERIOD, or not given = a braking track behind every step of 1 ms: 1; DISCREPANCY = one for every stop period: 0; another word: -1 */
static inline int tp3_ini_stop_every(void)
{
    const char *ini = getenv("INI_FILE_NAME");
    char txt[64];
    if (!ini || !*ini || iniFindString(ini, "STOP_EVERY", "TP3", txt, sizeof txt) != 0 || strcasecmp(txt, "PERIOD") == 0) return 1;
    return strcasecmp(txt, "DISCREPANCY") == 0 ? 0 : -1;
}

/* [TP3]BEND_MOTION: CALM, or not given = calm motion in long bends: 1; FAST = up to the limit of the axes: 0; another word: -1 */
static inline int tp3_ini_bend_motion(void)
{
    const char *ini = getenv("INI_FILE_NAME");
    char txt[64];
    if (!ini || !*ini || iniFindString(ini, "BEND_MOTION", "TP3", txt, sizeof txt) != 0 || strcasecmp(txt, "CALM") == 0) return 1;
    return strcasecmp(txt, "FAST") == 0 ? 0 : -1;
}

/* [TRAJ]LINEAR_UNITS as initraj.cc reads it, a name or units for each mm. Here: how many mm the unit of the machine is; 1 = mm, missing or not usable */
static inline double tp3_ini_unit_mm(void)
{
    const char *ini = getenv("INI_FILE_NAME");
    char txt[64];
    double per_mm = 0.0;
    if (!ini || !*ini || iniFindString(ini, "LINEAR_UNITS", "TRAJ", txt, sizeof txt) != 0 || strcasecmp(txt, "mm") == 0 || strcasecmp(txt, "metric") == 0) return 1.0;
    if (strcasecmp(txt, "in") == 0 || strcasecmp(txt, "inch") == 0 || strcasecmp(txt, "imperial") == 0) return 25.4;
    return iniFindDouble(ini, "LINEAR_UNITS", "TRAJ", &per_mm) == 0 && per_mm >= 1e-6 && per_mm <= 1e6 ? 1.0 / per_mm : 1.0;
}

#endif
