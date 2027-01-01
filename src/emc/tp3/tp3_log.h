/* The messages of planner and checker during a session. When the start is over they go into one file, session.txt, which the helper tp3log
 * reads: it writes one log for every NC program and shows on LinuxCNC's own output what a user has to know. (Linux nRT process startup only) */
#ifndef TP3_LOG_H
#define TP3_LOG_H

#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <inifile.h>

/* The folder: [TP3]LOG_DIR of the machine file, else linuxcnc/tp3-logs in the home folder (tp3log.py, folder). first = 1: the file begins
 * anew. [TP3]LOG = 0, or TP3_LOG=0 in the environment: off. Where the file cannot be written everything stays as it was.
 * The figures of the start go into the file while stderr still is the terminal (tp3_log_note); tp3_log_switch() then turns stderr to it.
 * Until then what is said on stderr is on the terminal and, marked "terminal: " (tp3log does not say it a second time), in the file:
 * a start that is refused leaves its reason there for tp3-report */
static int tp3_log_fd = -1;
static FILE *tp3_log_err;               /* stderr as it was, while both get the lines */

static inline ssize_t tp3_log_both(void *none, const char *s, size_t n)
{
    static int inside;                  /* the last piece had no end of line */
    size_t i, k;
    (void)none;
    (void)!write(2, s, n);
    for (i = 0; i < n; i += k) {
        const char *e = (const char *)memchr(s + i, '\n', n - i);
        k = e ? (size_t)(e - (s + i)) + 1 : n - i;
        (void)dprintf(tp3_log_fd, "%s%.*s", inside ? "" : "terminal: ", (int)k, s + i);
        inside = !e;
    }
    return (ssize_t)n;
}

static inline void tp3_log_start(int first)
{
    const char *ini = getenv("INI_FILE_NAME"), *off = getenv("TP3_LOG"), *home = getenv("HOME");
    char word[256], dir[600], path[640], *p;
    int n, fd;
    if ((off && strcmp(off, "0") == 0) || !ini || !*ini || !home) {
        return;
    }
    if (iniFindString(ini, "LOG", "TP3", word, sizeof word) == 0 && strcmp(word, "0") == 0) {
        return;
    }
    if (iniFindString(ini, "LOG_DIR", "TP3", word, sizeof word) != 0) {
        strcpy(word, "~/linuxcnc/tp3-logs");
    }
    n = word[0] == '~' && word[1] == '/' ? snprintf(dir, sizeof dir, "%s%s", home, word + 1) : snprintf(dir, sizeof dir, "%s", word);
    if (n <= 0 || n >= (int)sizeof dir) {
        return;
    }
    for (p = dir + 1; *p; p++) {
        if (*p == '/') {
            *p = '\0';
            (void)mkdir(dir, 0755);
            *p = '/';
        }
    }
    (void)mkdir(dir, 0755);
    snprintf(path, sizeof path, "%s/session.txt", dir);
    fd = open(path, O_WRONLY | O_CREAT | O_APPEND | (first ? O_TRUNC : 0), 0644);
    tp3_log_fd = fd;
    if (first && fd >= 0) {             /* line 1 says when the file was begun, in ms since the PC was started, and in which start of the PC: tp3log tells the run before by it */
        struct timespec t = { 0, 0 };
        char boot[64] = "";
        FILE *f = fopen("/proc/sys/kernel/random/boot_id", "r");
        if (f) {
            if (fgets(boot, sizeof boot, f)) {
                boot[strcspn(boot, "\n")] = '\0';
            }
            fclose(f);
        }
        (void)clock_gettime(CLOCK_BOOTTIME, &t);
        (void)dprintf(fd, "session %llu %s\n", (unsigned long long)t.tv_sec * 1000u + (unsigned long long)t.tv_nsec / 1000000u, boot);
    }
    if (fd >= 0) {
        cookie_io_functions_t both = { .write = tp3_log_both };
        FILE *f = fopencookie(0, "w", both);
        if (f) {
            (void)setvbuf(f, 0, _IOLBF, 4096);
            tp3_log_err = stderr;
            stderr = f;
        }
    }
}

/* a figure of the start: into session.txt, not on the terminal; where no log is written, on stderr as before */
static inline void tp3_log_note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static inline void tp3_log_note(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    (void)vdprintf(tp3_log_fd >= 0 ? tp3_log_fd : 2, fmt, ap);
    va_end(ap);
}

static inline void tp3_log_switch(void)
{
    if (tp3_log_fd < 0) {
        return;
    }
    fflush(stderr);
    if (tp3_log_err) {
        stderr = tp3_log_err;           /* the other stream stays open: a thread may hold it */
    }
    (void)dup2(tp3_log_fd, 2);
    close(tp3_log_fd);
    tp3_log_fd = -1;
}

/* The shared data of tp3mod are not as planner or checker want them.
 * never: realtime has never written a segment (magic 0), so tp3mod is
 * not loaded; else they are of a tp3mod of another build */
static inline void tp3_shm_say(const char *who, int never, unsigned want)
{
    if (never) {
        fputs("tp3: the realtime part tp3mod is not loaded. Is the line TPMOD = tp3mod in [TRAJ] of the machine file?\n", stderr);
    } else {
        fprintf(stderr, "%s: the tp3mod segments have another layout (version %u wanted): the parts of tp3 were built at different times: run scripts/tp3-install again\n", who, want);
    }
}

#endif
