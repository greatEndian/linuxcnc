/* The servo period of the machine file, read in one way by planner and checker (Linux nRT process startup only) */
#ifndef TP3_INI_PERIOD_H
#define TP3_INI_PERIOD_H

#include <errno.h>
#include <stdint.h>
#include <stdlib.h>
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

#endif
