/* Linux nRT process startup only. The caller must define _GNU_SOURCE. */
#ifndef TP3_NRT_AFFINITY_H
#define TP3_NRT_AFFINITY_H

#ifndef TP3_AFFINITY_SAY                 /* who includes this may send the line elsewhere than the terminal */
#define TP3_AFFINITY_SAY(...) fprintf(stderr, __VA_ARGS__)
#endif
#include <errno.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "tp3_cpu_list.h"

#define TP3_CPU_SYSFS "/sys/devices/system/cpu"

enum tp3_nrt_role { TP3_NRT_GENERATOR, TP3_NRT_CHECKER };

typedef struct {
    int rt, generator, checker, best_effort, no_free_isolated;
} tp3_nrt_placement;

static inline int tp3_nrt_read_list(const char *root, const char *name,
                                   int empty_ok, uint64_t *mask)
{
    char path[512], text[256];
    size_t len;
    int bad;
    FILE *f;
    if (snprintf(path, sizeof path, "%s/%s", root, name) >= (int)sizeof path)
        return -1;
    f = fopen(path, "r");
    if (!f) return -1;
    len = fread(text, 1, sizeof text, f);
    bad = ferror(f);
    fclose(f);
    if (bad || !len || len == sizeof text || memchr(text, '\0', len)) return -1;
    text[len] = '\0';
    if (empty_ok && strcmp(text, "\n") == 0) {
        *mask = 0;
        return 0;
    }
    return chk_cpulist(text, mask);
}

static inline int tp3_nrt_first(uint64_t mask)
{
    return mask ? __builtin_ctzll(mask) : -1;
}

static inline const char *tp3_nrt_discover(const char *root, const char *rt_env,
                                           uint64_t allowed, uint64_t refused, int allow_cpu0,
                                           tp3_nrt_placement *out)
{
    uint64_t online, isolated, rt_mask, cores[64] = {0};
    uint64_t available, preferred, other;
    int rt, ncores = 0, g, c, best_effort;

    if (tp3_nrt_read_list(root, "online", 0, &online))
        return "online processor list unavailable or malformed";
    if (tp3_nrt_read_list(root, "isolated", 1, &isolated))
        return "isolated processor list unavailable or malformed";
    if (rt_env) {
        if (strspn(rt_env, "0123456789") != strlen(rt_env) || chk_cpulist(rt_env, &rt_mask))
            return "RTAPI_CPU_NUMBER must name one online processor";
        rt = tp3_nrt_first(rt_mask);
    } else {
        /* Match RTAPI startup: highest isolated CPU if no override is present. */
        rt = isolated ? 63 - __builtin_clzll(isolated) : -1;
    }
    if (rt < 0 || !(online & (1ull << rt)))
        return "RT processor unknown or offline; check RTAPI_CPU_NUMBER at RT startup";

    for (uint64_t pending = online; pending; pending &= pending - 1) {
        char name[64];
        int cpu = tp3_nrt_first(pending);
        snprintf(name, sizeof name, "cpu%d/topology/thread_siblings_list", cpu);
        if (tp3_nrt_read_list(root, name, 0, &cores[cpu]) ||
            !(cores[cpu] & (1ull << cpu)))
            return "processor sibling list unavailable or malformed";
        cores[cpu] &= online;
        ncores += tp3_nrt_first(cores[cpu]) == cpu;
    }
    for (uint64_t pending = online; pending; pending &= pending - 1) {
        int cpu = tp3_nrt_first(pending);
        for (uint64_t peers = cores[cpu]; peers; peers &= peers - 1)
            if (cores[tp3_nrt_first(peers)] != cores[cpu])
                return "inconsistent online processor sibling lists";
    }

    uint64_t cpu0_core = cores[0] ? cores[0] : 1ull;

    /* isolcpus keeps isolated CPUs out of the launch affinity: the free ones
       are taken from sysfs, as RTAPI does for the servo thread. tp3_nrt_pin
       still verifies the result. */
    available = online & (allowed | isolated) & ~cores[rt] & ~refused;
    preferred = available & ~cpu0_core;
    best_effort = ncores == 2 && (available & allowed & 1ull) && !(available & allowed & isolated);
    if (best_effort) {
        g = c = 0;
    } else {
        if (!preferred && allow_cpu0) preferred = available & 1ull;
        if (!preferred) {
            static char refusal[512];
            int n = snprintf(refusal, sizeof refusal,
                     "no permitted nRT processor (online=0x%llx isolated=0x%llx "
                     "allowed=0x%llx rt=0x%llx allow_cpu0=%d)",
                     (unsigned long long)online, (unsigned long long)isolated,
                     (unsigned long long)allowed, 1ull << rt, allow_cpu0);
            for (uint64_t lost = refused; lost; lost &= lost - 1)
                n += snprintf(refusal + n, sizeof refusal - n, "%s %d",
                              lost == refused ? "; refused by the system: CPU" : ",", tp3_nrt_first(lost));
            return refusal;
        }
        g = tp3_nrt_first(preferred & isolated);
        if (g < 0) g = tp3_nrt_first(preferred);
        other = preferred & ~cores[g];
        c = tp3_nrt_first(other & isolated);
        if (c < 0) c = tp3_nrt_first(other);
        if (c < 0) c = g;
    }
    *out = (tp3_nrt_placement){rt, g, c, best_effort, !(preferred & isolated)};
    return NULL;
}

/* The bit of a chosen processor that the system does not give us (a cpuset), else 0. tp3_nrt_pin then takes us to our own one. */
static inline uint64_t tp3_nrt_refused(const char *name, int cpu)
{
    cpu_set_t one;
    CPU_ZERO(&one);
    CPU_SET(cpu, &one);
    if (!sched_setaffinity(0, sizeof one, &one)) return 0;
    fprintf(stderr, "%s: the system refuses CPU %d (%s): left out\n", name, cpu, strerror(errno));
    return 1ull << cpu;
}

static inline int tp3_nrt_pin(const char *name, int cpu)
{
    cpu_set_t requested, actual;
    CPU_ZERO(&requested);
    CPU_SET(cpu, &requested);
    if (sched_setaffinity(0, sizeof requested, &requested) ||
        sched_getaffinity(0, sizeof actual, &actual)) {
        fprintf(stderr, "%s: processor affinity refused: %s\n", name, strerror(errno));
        return 1;
    }
    if (!CPU_EQUAL(&requested, &actual)) {
        fprintf(stderr, "%s: processor affinity readback differs: refused\n", name);
        return 1;
    }
    return 0;
}

/* An offline run opts in so frozen review runs keep their existing launch contract. */
static inline int tp3_nrt_offline_enabled(void)
{
    const char *value = getenv("TP3_NRT_PLACE");
    return value && strcmp(value, "1") == 0;
}

/* 1 = no processor is isolated. A list that is not there counts as empty, as LinuxCNC takes it (uspace_rtapi_app.cc, parse_cpu_list) */
static inline int tp3_nrt_none_isolated(const char *root)
{
    char path[512], text[8] = "";
    FILE *f;
    snprintf(path, sizeof path, "%s/isolated", root);
    f = fopen(path, "r");
    if (!f) return 1;
    if (!fgets(text, sizeof text, f)) text[0] = '\0';
    fclose(f);
    return text[0] < '0' || text[0] > '9';
}

/* No processor is isolated and none is named: a simulation, or a machine that is not set up yet. LinuxCNC then runs realtime on the highest processor of its own mask (find_rt_cpu_number), and
 * planner and checker get the same mask from the same start script. Nobody is pinned: both leave the core of realtime free where there are others, the scheduler does the rest.
 * Returns how many processors they have, 0 = their mask is unchanged */
static inline int tp3_nrt_spread(const char *root, const char *name)
{
    cpu_set_t set;
    char path[512], text[1024] = "", *p = text;
    int rt = -1, left;
    FILE *f;
    if (sched_getaffinity(0, sizeof set, &set) != 0) return 0;
    for (int i = 0; i < CPU_SETSIZE; i++)
        if (CPU_ISSET(i, &set)) rt = i;
    if (rt < 0) return 0;
    CPU_CLR(rt, &set);
    snprintf(path, sizeof path, "%s/cpu%d/topology/thread_siblings_list", root, rt);
    f = fopen(path, "r");
    if (f) {
        if (!fgets(text, sizeof text, f)) text[0] = '\0';
        fclose(f);
    }
    while (*p >= '0' && *p <= '9') {        /* "3", "3,7" or "6-7": the other thread of that core */
        long a = strtol(p, &p, 10), b = a;
        if (*p == '-') b = strtol(p + 1, &p, 10);
        for (; a <= b && a < CPU_SETSIZE; a++) CPU_CLR((int)a, &set);
        if (*p == ',') p++;
    }
    left = CPU_COUNT(&set);
    if (left > 0 && sched_setaffinity(0, sizeof set, &set) != 0) left = 0;
    fprintf(stderr, "%s: no isolated processor: realtime on CPU %d, %s on %d others. Enough for a simulation\n", name, rt, name, left);
    return left;
}

/* "runtests -j" sets RTAPI_CPU_NUMBER=-1: the realtime thread gets no processor of its own. The same as not set */
static inline const char *tp3_nrt_rt_env(void)
{
    const char *e = getenv("RTAPI_CPU_NUMBER");
    return e && !strcmp(e, "-1") ? NULL : e;
}

static int tp3_nrt_shared;              /* planner and checker have one processor for both of them */

static inline int tp3_nrt_start_at(const char *root, const char *name,
                                   enum tp3_nrt_role role, int declared_n,
                                   int allow_cpu0, int *best_effort)
{
    cpu_set_t initial;
    uint64_t allowed = 0, refused = 0, lost;
    tp3_nrt_placement p;
    const char *error;
    int cpu;
    if (!tp3_nrt_rt_env() && tp3_nrt_none_isolated(root)) {
        const int left = tp3_nrt_spread(root, name);
        tp3_nrt_shared = left < 2;
        if (best_effort) *best_effort = left < 2;       /* one processor for Linux and for us: no realtime priority there */
        return 0;
    }
    if (sched_getaffinity(0, sizeof initial, &initial)) {
        fprintf(stderr, "%s: initial processor affinity unavailable: %s\n", name, strerror(errno));
        return 1;
    }
    for (int i = 0; i < 64; i++)
        if (CPU_ISSET(i, &initial)) allowed |= 1ull << i;
    /* Planner and checker both try both chosen processors: so both leave out the same ones and agree on who gets which. */
    do {
        error = tp3_nrt_discover(root, tp3_nrt_rt_env(), allowed, refused, allow_cpu0, &p);
        if (error) {
            fprintf(stderr, "%s: %s: refused\n", name, error);
            return 1;
        }
        lost = tp3_nrt_refused(name, p.generator);
        if (p.checker != p.generator) lost |= tp3_nrt_refused(name, p.checker);
        refused |= lost;
    } while (lost);
    if (p.best_effort && declared_n != 24) {
        fprintf(stderr, "%s: TP3 CAUTION: unsupported two-core setup; CPU 0 best-effort requires N=24 ms: refused\n", name);
        return 1;
    }
    if (p.best_effort && sched_getscheduler(0) != SCHED_OTHER) {
        fprintf(stderr, "%s: TP3 CAUTION: CPU 0 best-effort requires SCHED_OTHER: refused\n", name);
        return 1;
    }
    cpu = role == TP3_NRT_GENERATOR ? p.generator : p.checker;
    if (tp3_nrt_pin(name, cpu)) return 1;
    TP3_AFFINITY_SAY("%s: nRT affinity verified CPU %d (RT CPU %d; generator CPU %d; checker CPU %d)\n",
            name, cpu, p.rt, p.generator, p.checker);
    if (p.best_effort)
        fprintf(stderr, "%s: TP3 CAUTION: unsupported two-core setup; nRT on unisolated CPU 0 with N=24 ms guard\n", name);
    else if (p.no_free_isolated)
        fprintf(stderr, "%s: TP3 TIP: isolate a separate nRT core to reduce scheduling jitter\n", name);
    if (best_effort) *best_effort = p.best_effort;
    tp3_nrt_shared = p.generator == p.checker;
    return 0;
}

static inline int tp3_nrt_start(const char *name, enum tp3_nrt_role role,
                                int declared_n, int allow_cpu0, int *best_effort)
{
    return tp3_nrt_start_at(TP3_CPU_SYSFS, name, role, declared_n, allow_cpu0, best_effort);
}

#endif
