/*

    Simple Satellite Operations  satnogs_cache.h

    The SatNOGS observation listings satnogs_list_hour.sh caches, one UTC
    hour to a file at <archive>/.hourcache/<norad>/<YYYY-MM-DDTHH>.tsv:
    reading their rows, deciding when an hour is worth listing again,
    keeping to the shared request budget, and running the lister in the
    background. Shared by satnogs_passes and mission_planner; neither
    talks to the network itself.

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

#ifndef SATNOGS_CACHE_H
#define SATNOGS_CACHE_H

#include <stddef.h>
#include <sys/types.h>
#include <time.h>

// A listing made this long after its hour ended is final: the audio has
// been uploaded and SatNOGS's frame counts are in.
#define SATNOGS_SETTLE_HOURS    12
// How long to leave an hour alone after a listing of it failed, or
// finished without changing the cache (the listing script exits quietly
// when the cron run holds the archive lock).
#define SATNOGS_RETRY_BACKOFF_S (10 * 60)
// The hour holding now and the one before it are re-listed this often,
// whatever the caller's TTL: their passes are still being uploaded, and
// the count of frames SatNOGS demodulated climbs as they are.
#define SATNOGS_RECENT_TTL_S    (15 * 60)

// One row of an hour cache. The script writes ten tab-separated columns:
// id, start, end, status, waterfall status, station id, station name,
// max elevation, audio URL, and the count of frames SatNOGS demodulated.
typedef struct {
    long   id;
    long   station;
    char   station_name[64];
    time_t t_start;
    time_t t_end;
    double max_el;
    // Frames SatNOGS demodulated from it
    int    n_frames;
} satnogs_obs_t;

// One UTC hour and what is known about its listing.
typedef struct {
    // YYYY-MM-DDTHH, the cache file's name
    char   hour[16];
    // The top of the hour, UTC
    time_t t0;
    // Cache file mtime, 0 if never listed
    time_t listed;
    // No automatic listing before this
    time_t retry_after;
    int    forced;
    // Observations in the cache, -1 if never listed
    int    n_obs;
} satnogs_slice_t;

typedef struct {
    pid_t  pid;
    int    fd;
    int    running;
    // The caller's index of the hour being listed
    int    slice;
    time_t listed_before;
    char   partial[256];
    int    partial_len;
    // The script's latest line
    char   last[256];
} satnogs_job_t;

// "YYYY-MM-DDTHH:MM:SS" (UTC, anything after the seconds ignored) to Unix
// time, or (time_t)-1.
time_t satnogs_parse_iso(const char *iso);

// Split at tabs in place; returns the number of fields, at most max.
int satnogs_split_tabs(char *line, char **fields, int max);

// Parse one cache line (its newline already stripped; the line is
// modified). Returns 0, or -1 for a line that is not an observation.
int satnogs_parse_row(char *line, satnogs_obs_t *o);

// Name the hour holding t0 and look at its cache file: listed time and
// line count (n_obs = -1 when it has never been listed).
void satnogs_slice_load(satnogs_slice_t *d, const char *archive, long norad, time_t t0);

void satnogs_slice_cache_path(const char *archive, long norad, const satnogs_slice_t *d,
                              char *out, size_t outn);
int satnogs_slice_final(const satnogs_slice_t *d);
// Due for another listing: never listed, or not final and older than its
// TTL (SATNOGS_RECENT_TTL_S for the hour holding now and the one before).
int satnogs_slice_stale(const satnogs_slice_t *d, time_t now, long ttl_s);
// Listing requests the hour is expected to cost: a page per 25
// observations, two for an hour never listed.
int satnogs_slice_pages(const satnogs_slice_t *d);

// Listing requests in the hour before `now` from the tally the scripts
// keep at <archive>/.api_stats.txt (audio fetches are not counted).
int satnogs_api_listings_last_hour(const char *archive, time_t now);
// 240 listings an hour with an API token, 60 without.
int satnogs_api_ceiling(const char *archive);

// Run `lister --out=<archive> --norad-id=<norad> --hour=<hour>` in its own
// process group with its output piped back. Returns 0, or -1 with err set.
int satnogs_job_start(satnogs_job_t *j, const char *lister, const char *archive,
                      long norad, const satnogs_slice_t *d, int slice_index,
                      char *err, size_t errn);
// Drain the child's output and reap it. Returns 1 when it has just
// finished (exit_status gets its status, -1 if it did not exit), else 0.
int satnogs_job_poll(satnogs_job_t *j, int *exit_status);
// Stop a running job and its children.
void satnogs_job_stop(satnogs_job_t *j);

#endif // SATNOGS_CACHE_H
