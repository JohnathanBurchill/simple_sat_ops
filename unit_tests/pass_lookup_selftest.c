/*

    Simple Satellite Operations  unit_tests/pass_lookup_selftest.c

    Coverage for src/control/pass_lookup.c: the pass-folder name for an AOS
    (local date and time, not UTC), reuse of an existing folder within
    PASS_FOLDER_REUSE_MINUTES (the nearest one, the boundary included), and
    the newest-TLE pick across nested day directories. simple_sat_ops and
    pass_folder both rely on these agreeing; a slip makes a second folder
    for the same pass.

    Runs in a scratch FrontierSat tree with TZ pinned to MST7 (UTC-7, no
    daylight time), so the expected names don't depend on the host.

    Exit status: 0 = all tests passed, non-zero = failure.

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

#include "pass_lookup.h"
#include "sso_paths.h"
#include "tap.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

static char g_root[512];

// Julian date of 2026-12-20 hh:mm:ss UTC. 1797724800 is 2026-12-20T00:00Z.
static double jul_utc(int hh, int mm, int ss)
{
    double unix_s = 1797724800.0 + hh * 3600.0 + mm * 60.0 + ss;
    return unix_s / 86400.0 + 2440587.5;
}

static void make_dir(const char *rel)
{
    char path[1024];
    snprintf(path, sizeof path, "%s/%s", g_root, rel);
    sso_mkdir_p(path);
}

static void write_file(const char *rel, const char *text, time_t mtime)
{
    char path[1024];
    snprintf(path, sizeof path, "%s/%s", g_root, rel);
    sso_mkdir_p_for_file(path);
    FILE *f = fopen(path, "w");
    if (f == NULL) return;
    fputs(text, f);
    fclose(f);
    struct timeval tv[2] = {{mtime, 0}, {mtime, 0}};
    utimes(path, tv);
}

// pass_folder_path for an AOS, as the path relative to the scratch root.
static int folder_for(double aos_jul, char *rel, size_t cap)
{
    char out[1024];
    int rc = pass_folder_path(aos_jul, out, sizeof out);
    size_t n = strlen(g_root);
    snprintf(rel, cap, "%s", strncmp(out, g_root, n) == 0 ? out + n + 1 : out);
    return rc;
}

int main(void)
{
    const char *tmp = getenv("TMPDIR");
    snprintf(g_root, sizeof g_root, "%s/pass_lookup_selftest.XXXXXX",
             (tmp && tmp[0]) ? tmp : "/tmp");
    if (mkdtemp(g_root) == NULL) {
        printf("Bail out! mkdtemp failed\n");
        return 1;
    }
    setenv("FRONTIERSAT_ROOT", g_root, 1);
    setenv("TZ", "MST7", 1);
    tzset();

    char rel[1024];
    int rc;

    // --- naming: local date and time of the AOS, seconds dropped ----------
    rc = folder_for(jul_utc(18, 34, 40), rel, sizeof rel);
    tap_okf(rc == 0 && strcmp(rel, "Operations/20261220/1134LT") == 0,
            "18:34:40Z names 20261220/1134LT in UTC-7 (got %d %s)", rc, rel);
    rc = folder_for(jul_utc(3, 5, 0), rel, sizeof rel);
    tap_okf(rc == 0 && strcmp(rel, "Operations/20261219/2005LT") == 0,
            "03:05Z lands on the previous local day, 20261219/2005LT (got %s)", rel);

    // --- reuse: nearest existing folder within 10 minutes, boundary in ----
    make_dir("Operations/20261220/1130LT");
    rc = folder_for(jul_utc(18, 34, 0), rel, sizeof rel);
    tap_okf(rc == 1 && strcmp(rel, "Operations/20261220/1130LT") == 0,
            "AOS 11:34LT reuses 1130LT (got %d %s)", rc, rel);
    rc = folder_for(jul_utc(18, 40, 0), rel, sizeof rel);
    tap_okf(rc == 1 && strcmp(rel, "Operations/20261220/1130LT") == 0,
            "AOS 11:40LT, exactly 10 min away, still reuses 1130LT (got %d %s)",
            rc, rel);
    rc = folder_for(jul_utc(18, 41, 0), rel, sizeof rel);
    tap_okf(rc == 0 && strcmp(rel, "Operations/20261220/1141LT") == 0,
            "AOS 11:41LT, 11 min away, gets a new 1141LT (got %d %s)", rc, rel);
    make_dir("Operations/20261220/1140LT");
    rc = folder_for(jul_utc(18, 36, 0), rel, sizeof rel);
    tap_okf(rc == 1 && strcmp(rel, "Operations/20261220/1140LT") == 0,
            "AOS 11:36LT picks the nearer 1140LT over 1130LT (got %d %s)", rc, rel);
    make_dir("Operations/20261220/1135XX");
    make_dir("Operations/20261220/2460LT");
    rc = folder_for(jul_utc(18, 34, 0), rel, sizeof rel);
    tap_okf(rc == 1 && strcmp(rel, "Operations/20261220/1130LT") == 0,
            "names that aren't HHMMLT are ignored (got %d %s)", rc, rel);

    // --- newest TLE by modification time, through nested day dirs --------
    const char *tle = "FrontierSat\n1 69015U\n2 69015\n";
    write_file("TLEs/20261219/tle-20261219.tle", tle, 1797600000);
    write_file("TLEs/20261220/tle-20261220.tle", tle, 1797700000);
    write_file("TLEs/old.tle", tle, 1797500000);
    write_file("TLEs/20261220/notes.txt", "x", 1797800000);
    write_file("TLEs/20261220/.hidden.tle", tle, 1797900000);
    char path[1024];
    time_t mtime = 0;
    rc = find_newest_tle_recursive(sso_tles_dir(), path, sizeof path, &mtime);
    tap_okf(rc == 0 && strstr(path, "TLEs/20261220/tle-20261220.tle") != NULL,
            "newest *.tle wins, skipping non-.tle and hidden files (got %s)", path);
    write_file("TLEs/old.tle", tle, 1797750000);
    rc = find_newest_tle_recursive(sso_tles_dir(), path, sizeof path, &mtime);
    tap_okf(rc == 0 && strstr(path, "TLEs/old.tle") != NULL,
            "it goes by modification time, not by name (got %s)", path);

    // --- the TLE is copied into the folder under its own name ------------
    char folder[1024];
    char dst[1024];
    char name[64] = "";
    snprintf(folder, sizeof folder, "%s/Operations/20261220/1130LT", g_root);
    rc = pin_tle(folder, path, dst, sizeof dst);
    tap_okf(rc == 0 && read_tle_name(dst, name, sizeof name) == 0
            && strcmp(name, "FrontierSat") == 0
            && strstr(dst, "1130LT/old.tle") != NULL,
            "pin_tle copies the TLE in as old.tle (got %d %s '%s')", rc, dst, name);

    char cmd[1100];
    snprintf(cmd, sizeof cmd, "rm -rf '%s'", g_root);
    if (system(cmd) != 0) tap_diag("could not remove %s", g_root);
    return tap_done();
}
