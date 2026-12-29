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
#include <unistd.h>
#include <inifile.h>

/* The folder: [TP3]LOG_DIR of the machine file, else linuxcnc/tp3-logs in the home folder (tp3log.py, folder). first = 1: the file begins
 * anew. [TP3]LOG = 0, or TP3_LOG=0 in the environment: off. Where the file cannot be written everything stays as it was.
 * The figures of the start go into the file while stderr still is the terminal (tp3_log_note); tp3_log_switch() then turns stderr to it */
static int tp3_log_fd = -1;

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
    (void)dup2(tp3_log_fd, 2);
    close(tp3_log_fd);
    tp3_log_fd = -1;
}

#endif
