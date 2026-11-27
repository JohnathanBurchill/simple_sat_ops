/*

    Simple Satellite Operations  satnogs_cache.c

    See satnogs_cache.h. Moved here from utils/satnogs_passes.c.

    Copyright (C) 2026  Johnathan K Burchill

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.
*/

// strptime and timegm are outside the C99 standard set on glibc.
#define _GNU_SOURCE

#include "satnogs_cache.h"

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

time_t satnogs_parse_iso(const char *iso)
{
    struct tm tm = {0};
    if (strptime(iso, "%Y-%m-%dT%H:%M:%S", &tm) == NULL) return (time_t)-1;
    return timegm(&tm);
}

int satnogs_split_tabs(char *line, char **fields, int max)
{
    int n = 0;
    char *p = line;
    while (n < max) {
        fields[n++] = p;
        char *tab = strchr(p, '\t');
        if (tab == NULL) break;
        *tab = '\0';
        p = tab + 1;
    }
    return n;
}

int satnogs_parse_row(char *line, satnogs_obs_t *o)
{
    char *fld[10] = {0};
    if (satnogs_split_tabs(line, fld, 10) < 10) return -1;
    memset(o, 0, sizeof *o);
    o->id = strtol(fld[0], NULL, 10);
    o->t_start = satnogs_parse_iso(fld[1]);
    o->t_end = satnogs_parse_iso(fld[2]);
    if (o->id <= 0 || o->t_start == (time_t)-1) return -1;
    if (o->t_end == (time_t)-1) o->t_end = o->t_start;
    o->station = strtol(fld[5], NULL, 10);
    snprintf(o->station_name, sizeof o->station_name, "%s", fld[6]);
    o->max_el = strtod(fld[7], NULL);
    o->n_frames = (int)strtol(fld[9], NULL, 10);
    return 0;
}

void satnogs_slice_cache_path(const char *archive, long norad, const satnogs_slice_t *d,
                              char *out, size_t outn)
{
    snprintf(out, outn, "%s/.hourcache/%ld/%s.tsv", archive, norad, d->hour);
}

void satnogs_slice_load(satnogs_slice_t *d, const char *archive, long norad, time_t t0)
{
    d->t0 = t0;
    d->n_obs = -1;
    struct tm tm;
    gmtime_r(&t0, &tm);
    strftime(d->hour, sizeof d->hour, "%Y-%m-%dT%H", &tm);
    char path[900];
    satnogs_slice_cache_path(archive, norad, d, path, sizeof path);
    struct stat st;
    d->listed = (stat(path, &st) == 0) ? st.st_mtime : 0;
    if (d->listed == 0) return;
    FILE *f = fopen(path, "r");
    if (f == NULL) return;
    int c, n = 0;
    while ((c = getc(f)) != EOF)
        if (c == '\n') n++;
    fclose(f);
    d->n_obs = n;
}

int satnogs_slice_final(const satnogs_slice_t *d)
{
    return d->listed != 0
        && d->listed >= d->t0 + 3600 + SATNOGS_SETTLE_HOURS * 3600;
}

int satnogs_slice_stale(const satnogs_slice_t *d, time_t now, long ttl_s)
{
    if (d->listed == 0) return 1;
    if (satnogs_slice_final(d)) return 0;
    time_t this_hour = now / 3600 * 3600;
    long ttl = (d->t0 >= this_hour - 3600 && d->t0 <= this_hour)
             ? SATNOGS_RECENT_TTL_S : ttl_s;
    return now - d->listed >= ttl;
}

int satnogs_slice_pages(const satnogs_slice_t *d)
{
    return d->n_obs < 0 ? 2 : d->n_obs / 25 + 1;
}

int satnogs_api_listings_last_hour(const char *archive, time_t now)
{
    char path[800];
    snprintf(path, sizeof path, "%s/.api_stats.txt", archive);
    FILE *f = fopen(path, "r");
    if (f == NULL) return 0;
    long cutoff = (long)now - 3600;
    int n_list = 0;
    char line[256];
    while (fgets(line, sizeof line, f) != NULL) {
        long ts;
        int calls;
        char kind[16] = "list";
        int n = sscanf(line, "%ld %d %15s", &ts, &calls, kind);
        if (n < 2 || ts < cutoff || calls <= 0) continue;
        if (strcmp(kind, "audio") != 0) n_list += calls;
    }
    fclose(f);
    return n_list;
}

int satnogs_api_ceiling(const char *archive)
{
    if (getenv("SATNOGS_API_TOKEN") != NULL) return 240;
    char path[800];
    snprintf(path, sizeof path, "%s/.api_token", archive);
    return access(path, R_OK) == 0 ? 240 : 60;
}

int satnogs_job_start(satnogs_job_t *j, const char *lister, const char *archive,
                      long norad, const satnogs_slice_t *d, int slice_index,
                      char *err, size_t errn)
{
    char lister_arg[800], out_arg[800], norad_arg[64], hour_arg[64];
    snprintf(lister_arg, sizeof lister_arg, "%s", lister);
    snprintf(out_arg,   sizeof out_arg,   "--out=%s", archive);
    snprintf(norad_arg, sizeof norad_arg, "--norad-id=%ld", norad);
    snprintf(hour_arg,  sizeof hour_arg,  "--hour=%s", d->hour);
    char *argv[] = { lister_arg, out_arg, norad_arg, hour_arg, NULL };

    int pipefd[2];
    if (pipe(pipefd) != 0) {
        snprintf(err, errn, "cannot create pipe: %s", strerror(errno));
        return -1;
    }
    pid_t pid = fork();
    if (pid < 0) {
        close(pipefd[0]);
        close(pipefd[1]);
        snprintf(err, errn, "cannot fork: %s", strerror(errno));
        return -1;
    }
    if (pid == 0) {
        // A process group of its own, so quitting stops curl with it.
        setpgid(0, 0);
        dup2(pipefd[1], STDOUT_FILENO);
        dup2(pipefd[1], STDERR_FILENO);
        close(pipefd[0]);
        close(pipefd[1]);
        execvp(argv[0], argv);
        fprintf(stderr, "cannot run %s: %s\n", argv[0], strerror(errno));
        _exit(127);
    }
    close(pipefd[1]);
    fcntl(pipefd[0], F_SETFL, O_NONBLOCK);

    memset(j, 0, sizeof *j);
    j->pid = pid;
    j->fd = pipefd[0];
    j->running = 1;
    j->slice = slice_index;
    j->listed_before = d->listed;
    // Stays as it is if the script never says anything, which is the
    // cue to report its exit status instead.
    snprintf(j->last, sizeof j->last, "listing %s", d->hour);
    return 0;
}

int satnogs_job_poll(satnogs_job_t *j, int *exit_status)
{
    if (!j->running) return 0;

    char buf[1024];
    ssize_t n;
    while ((n = read(j->fd, buf, sizeof buf)) > 0) {
        for (ssize_t i = 0; i < n; i++) {
            char c = buf[i];
            if (c == '\n' || j->partial_len == (int)sizeof j->partial - 1) {
                j->partial[j->partial_len] = '\0';
                if (j->partial_len > 0)
                    snprintf(j->last, sizeof j->last, "%s", j->partial);
                j->partial_len = 0;
            } else if (c != '\r') {
                j->partial[j->partial_len++] = c;
            }
        }
    }

    int st = 0;
    if (waitpid(j->pid, &st, WNOHANG) != j->pid) return 0;
    close(j->fd);
    j->running = 0;
    *exit_status = WIFEXITED(st) ? WEXITSTATUS(st) : -1;
    return 1;
}

void satnogs_job_stop(satnogs_job_t *j)
{
    if (!j->running) return;
    kill(-j->pid, SIGTERM);
    waitpid(j->pid, NULL, 0);
    close(j->fd);
    j->running = 0;
}
