/*

    Simple Satellite Operations  unit_tests/satnogs_cache_selftest.c

    src/ipc/satnogs_cache.c: the hour-cache row parser on lines copied
    from a real cache (a station name with a space, an empty audio URL,
    frames demodulated and not), the re-listing rules at their
    boundaries, the request tally, and the background lister run against
    a stand-in script.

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

#include "tap.h"

// tap_bail reports but carries on; these tests cannot.
#define BAIL(...) do { tap_bail(__VA_ARGS__); exit(1); } while (0)

#include "satnogs_cache.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

// 2026-10-05 23:00:01 UTC
#define T_2300 1791241201L

static void test_rows(void)
{
    char a[] = "15123031\t2026-10-05T23:00:06Z\t2026-10-05T23:07:27Z\tfuture\tunknown"
               "\t3438\tStreetDirt UHF\t81.0\t\t0";
    satnogs_obs_t o;
    tap_okf(satnogs_parse_row(a, &o) == 0, "a scheduled observation parses");
    tap_okf(o.id == 15123031 && o.station == 3438, "id and station");
    tap_okf(strcmp(o.station_name, "StreetDirt UHF") == 0, "station name keeps its space");
    tap_okf(o.t_start == T_2300 + 5 && o.t_end == T_2300 + 7 * 60 + 26, "start and end times");
    tap_okf(o.max_el == 81.0 && o.n_frames == 0, "max elevation, no frames");

    char b[] = "15094761\t2026-10-02T20:25:14Z\t2026-10-02T20:33:53Z\tgood\tunknown\t2937"
               "\tWH6GVF UHF\t38.0\thttps://network-satnogs.freetls.fastly.net/media/"
               "data_obs/2026/10/2/20/15094761/satnogs_15094761_2026-10-02T20-25-14.ogg\t17";
    tap_okf(satnogs_parse_row(b, &o) == 0 && o.n_frames == 17, "frame count is the last column");

    char nine[] = "1\t2026-10-05T23:00:06Z\t2026-10-05T23:07:27Z\tf\tu\t1\tX\t1.0\turl";
    tap_okf(satnogs_parse_row(nine, &o) != 0, "nine columns are refused");
    char zero[] = "0\t2026-10-05T23:00:06Z\t2026-10-05T23:07:27Z\tf\tu\t1\tX\t1.0\t\t0";
    tap_okf(satnogs_parse_row(zero, &o) != 0, "id 0 is refused");
    char bad[] = "5\tyesterday\t2026-10-05T23:07:27Z\tf\tu\t1\tX\t1.0\t\t0";
    tap_okf(satnogs_parse_row(bad, &o) != 0, "an unreadable start is refused");
    char noend[] = "5\t2026-10-05T23:00:06Z\t-\tf\tu\t1\tX\t1.0\t\t0";
    tap_okf(satnogs_parse_row(noend, &o) == 0 && o.t_end == o.t_start,
            "an unreadable end falls back to the start");
}

static void test_staleness(void)
{
    time_t now = T_2300 - 1 + 30 * 60;     // 23:30:00
    satnogs_slice_t d = {0};
    d.t0 = T_2300 - 1;                     // the hour holding now
    tap_okf(satnogs_slice_stale(&d, now, 7200), "never listed is stale");
    d.listed = now - (SATNOGS_RECENT_TTL_S - 1);
    tap_okf(!satnogs_slice_stale(&d, now, 7200), "current hour listed 14:59 ago is fresh");
    d.listed = now - SATNOGS_RECENT_TTL_S;
    tap_okf(satnogs_slice_stale(&d, now, 7200), "current hour listed 15:00 ago is stale");
    d.t0 = T_2300 - 1 - 3600;              // the hour before also uses the short TTL
    tap_okf(satnogs_slice_stale(&d, now, 7200), "previous hour listed 15:00 ago is stale");
    d.t0 = T_2300 - 1 - 3 * 3600;          // older hours use the caller's TTL
    d.listed = now - 7199;
    tap_okf(!satnogs_slice_stale(&d, now, 7200), "older hour listed 1:59:59 ago is fresh");
    d.listed = now - 7200;
    tap_okf(satnogs_slice_stale(&d, now, 7200), "older hour listed 2:00:00 ago is stale");
    // Final once listed at least SETTLE_HOURS after the hour ended
    d.listed = d.t0 + 3600 + SATNOGS_SETTLE_HOURS * 3600;
    tap_okf(satnogs_slice_final(&d) && !satnogs_slice_stale(&d, d.listed + 86400, 60),
            "a listing made 12 h after the hour is final and never stale");
    d.listed -= 1;
    tap_okf(!satnogs_slice_final(&d), "one second earlier it is not final");

    d.n_obs = -1;
    tap_okf(satnogs_slice_pages(&d) == 2, "an unlisted hour is guessed at two pages");
    d.n_obs = 24;
    tap_okf(satnogs_slice_pages(&d) == 1, "24 observations fit one page");
    d.n_obs = 25;
    tap_okf(satnogs_slice_pages(&d) == 2, "25 observations take two");
}

static int write_file(const char *path, const char *text)
{
    FILE *f = fopen(path, "w");
    if (!f) return -1;
    fputs(text, f);
    return fclose(f);
}

static void test_archive(const char *dir)
{
    char path[1024];
    time_t now = time(NULL);
    snprintf(path, sizeof path, "%s/.api_stats.txt", dir);
    char stats[512];
    snprintf(stats, sizeof stats,
             "%ld 3 list\n"         // counted
             "%ld 2\n"              // no kind means a listing: counted
             "%ld 7 audio\n"        // audio is not a listing
             "%ld 0 list\n"         // zero calls
             "%ld 5 list\n"         // just over an hour old
             "garbage\n",
             (long)now - 10, (long)now - 3599, (long)now - 20, (long)now - 5,
             (long)now - 3601);
    if (write_file(path, stats) != 0) BAIL("cannot write %s", path);
    tap_okf(satnogs_api_listings_last_hour(dir, now) == 5,
            "listings in the last hour: 3 + 2, not audio or older");

    unsetenv("SATNOGS_API_TOKEN");
    tap_okf(satnogs_api_ceiling(dir) == 60, "no token: 60 an hour");
    snprintf(path, sizeof path, "%s/.api_token", dir);
    if (write_file(path, "token\n") != 0) BAIL("cannot write %s", path);
    tap_okf(satnogs_api_ceiling(dir) == 240, "a token file: 240 an hour");

    snprintf(path, sizeof path, "%s/.hourcache", dir);
    mkdir(path, 0700);
    snprintf(path, sizeof path, "%s/.hourcache/69015", dir);
    mkdir(path, 0700);
    satnogs_slice_t d = {0};
    satnogs_slice_load(&d, dir, 69015, T_2300);
    tap_okf(strcmp(d.hour, "2026-10-05T23") == 0, "the hour is named from its start");
    tap_okf(d.listed == 0 && d.n_obs == -1, "no cache file: never listed");
    snprintf(path, sizeof path, "%s/.hourcache/69015/2026-10-05T23.tsv", dir);
    if (write_file(path, "a\nb\nc\n") != 0) BAIL("cannot write %s", path);
    satnogs_slice_load(&d, dir, 69015, T_2300);
    tap_okf(d.listed > 0 && d.n_obs == 3, "a three-line cache: listed, three observations");

    // The lister: a stand-in that prints its arguments and exits 3
    snprintf(path, sizeof path, "%s/lister.sh", dir);
    if (write_file(path, "#!/bin/sh\necho \"start\"\necho \"got $1 $2 $3\"\nexit 3\n") != 0)
        BAIL("cannot write %s", path);
    chmod(path, 0755);
    satnogs_job_t j = {0};
    char err[256] = "";
    tap_okf(satnogs_job_start(&j, path, dir, 69015, &d, 4, err, sizeof err) == 0,
            "the lister starts");
    tap_okf(j.running && j.slice == 4 && j.listed_before == d.listed, "the job remembers its hour");
    int status = -99, done = 0;
    for (int k = 0; k < 500 && !done; ++k) {
        done = satnogs_job_poll(&j, &status);
        if (!done) usleep(10000);
    }
    tap_okf(done && !j.running, "the job finishes");
    tap_okf(status == 3, "its exit status comes back (got %d)", status);
    char want[1200];
    snprintf(want, sizeof want, "got --out=%s --norad-id=69015 --hour=2026-10-05T23", dir);
    tap_okf(strcmp(j.last, want) == 0, "its last line is kept: '%s'", j.last);
}

int main(void)
{
    test_rows();
    test_staleness();

    const char *tmp = getenv("TMPDIR");
    char dir[512];
    snprintf(dir, sizeof dir, "%s/satnogs_cache_selftest_XXXXXX", tmp && *tmp ? tmp : "/tmp");
    if (mkdtemp(dir) == NULL) BAIL("mkdtemp failed");
    test_archive(dir);

    char cmd[1100];
    snprintf(cmd, sizeof cmd, "rm -rf '%s'", dir);
    if (system(cmd) != 0) tap_diag("could not remove %s", dir);
    return tap_done();
}
