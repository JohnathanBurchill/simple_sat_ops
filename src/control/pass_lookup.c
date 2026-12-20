/*

   Simple Satellite Operations  control/pass_lookup.c

   Copyright (C) 2026  Johnathan K Burchill

   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/

#include "pass_lookup.h"

#include "sso_paths.h"
#include "tle_io.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

// Recursively scan `dir` for *.tle files, return the path with the
// newest mtime via out_path. Returns 0 on success, -1 if dir is
// unreadable or no .tle file exists in the tree. Caller-allocated
// buffer must be at least PATH_MAX-ish.
int find_newest_tle_recursive(const char *dir,
                                     char *out_path, size_t out_cap,
                                     time_t *out_mtime)
{
    DIR *d = opendir(dir);
    if (d == NULL) return -1;
    int found = 0;
    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        if (de->d_name[0] == '.') continue;
        char child[1024];
        int n = snprintf(child, sizeof child, "%s/%s", dir, de->d_name);
        if (n < 0 || (size_t)n >= sizeof child) continue;
        struct stat st;
        if (stat(child, &st) != 0) continue;
        if (S_ISDIR(st.st_mode)) {
            char nested[1024];
            time_t nested_mtime = 0;
            if (find_newest_tle_recursive(child, nested, sizeof nested,
                                          &nested_mtime) == 0) {
                if (!found || nested_mtime > *out_mtime) {
                    snprintf(out_path, out_cap, "%s", nested);
                    *out_mtime = nested_mtime;
                    found = 1;
                }
            }
        } else if (S_ISREG(st.st_mode)) {
            size_t nlen = strlen(de->d_name);
            if (nlen < 4) continue;
            if (strcmp(de->d_name + nlen - 4, ".tle") != 0) continue;
            if (!found || st.st_mtime > *out_mtime) {
                snprintf(out_path, out_cap, "%s", child);
                *out_mtime = st.st_mtime;
                found = 1;
            }
        }
    }
    closedir(d);
    return found ? 0 : -1;
}

// Pull the satellite name out of a 3-line TLE — the first non-blank
// line that doesn't begin with "1 " or "2 ". Trims trailing
// whitespace. Returns 0 on success, -1 if the file is unreadable or
// has no name line.
int read_tle_name(const char *tle_path,
                         char *out_name, size_t out_cap)
{
    FILE *f = fopen(tle_path, "r");
    if (f == NULL) return -1;
    char line[256];
    int rc = -1;
    while (tle_io_read_line(f, line, sizeof line)) {
        if (tle_io_is_element_line(line, '1') || tle_io_is_element_line(line, '2'))
            continue;
        snprintf(out_name, out_cap, "%s", line);
        rc = 0;
        break;
    }
    fclose(f);
    return rc;
}

// Plain byte-copy. Returns 0 on success, -1 on any I/O error.
static int copy_file(const char *src, const char *dst)
{
    FILE *in = fopen(src, "rb");
    if (in == NULL) return -1;
    FILE *out = fopen(dst, "wb");
    if (out == NULL) { fclose(in); return -1; }
    char buf[4096];
    size_t n;
    int rc = 0;
    while ((n = fread(buf, 1, sizeof buf, in)) > 0) {
        if (fwrite(buf, 1, n, out) != n) { rc = -1; break; }
    }
    if (ferror(in)) rc = -1;
    fclose(in);
    if (fclose(out) != 0) rc = -1;
    return rc;
}

int pin_tle(const char *folder, const char *tle_path, char *dst, size_t dst_cap)
{
    const char *base = strrchr(tle_path, '/');
    base = (base != NULL) ? base + 1 : tle_path;
    int n = snprintf(dst, dst_cap, "%s/%s", folder, base);
    if (n <= 0 || (size_t) n >= dst_cap) {
        errno = ENAMETOOLONG;
        return -1;
    }
    return copy_file(tle_path, dst);
}

// Julian Date -> Unix epoch seconds. Reference: JD 2440587.5 is
// 1970-01-01 00:00:00 UTC, which is what time_t counts from.
static time_t jul_to_unix(double jd)
{
    return (time_t)((jd - 2440587.5) * 86400.0 + 0.5);
}

// Scan a YYYYMMDD parent dir for an existing HHMMLT folder whose
// HHMM is within `window_minutes` of (target_hh, target_mm).
// Restarting simple_sat_ops near a pass time shifts the predicted
// AOS by a minute or two between launches, which would otherwise
// spawn a fresh 1115LT/ alongside the 1114LT/ the operator was
// already writing to. With this lookup the second start reuses
// the existing folder. Returns 0 + fills out_path on a hit; -1 on
// miss (or any I/O failure — caller should fall back to creating
// a fresh folder).
static int find_nearby_pass_folder(const char *parent_dir,
                                   int target_hh, int target_mm,
                                   int window_minutes,
                                   char *out_path, size_t out_path_cap)
{
    DIR *d = opendir(parent_dir);
    if (d == NULL) return -1;
    int best_diff = INT_MAX;
    char best_name[16] = "";
    int target_mod = target_hh * 60 + target_mm;
    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        // HHMMLT name pattern: exactly 6 chars, [0-9]{4} then "LT".
        const char *n = de->d_name;
        if (strlen(n) != 6) continue;
        if (!isdigit((unsigned char) n[0]) || !isdigit((unsigned char) n[1])
         || !isdigit((unsigned char) n[2]) || !isdigit((unsigned char) n[3])
         || n[4] != 'L' || n[5] != 'T') continue;
        int hh = (n[0] - '0') * 10 + (n[1] - '0');
        int mm = (n[2] - '0') * 10 + (n[3] - '0');
        if (hh >= 24 || mm >= 60) continue;
        int mod = hh * 60 + mm;
        int diff = abs(mod - target_mod);
        if (diff > 12 * 60) diff = 24 * 60 - diff;   // wrap across midnight
        if (diff <= window_minutes && diff < best_diff) {
            best_diff = diff;
            // Filter above guarantees strlen(n) == 6, but gcc can't
            // prove that — pin the width to keep -Wformat-truncation
            // satisfied with our 16-byte best_name.
            snprintf(best_name, sizeof best_name, "%.6s", n);
        }
    }
    closedir(d);
    if (best_name[0] == '\0') return -1;
    int n = snprintf(out_path, out_path_cap, "%s/%s", parent_dir, best_name);
    return (n > 0 && (size_t) n < out_path_cap) ? 0 : -1;
}

int pass_folder_path(double aos_jul, char *out, size_t out_cap)
{
    time_t aos = jul_to_unix(aos_jul);
    struct tm aos_local;
    localtime_r(&aos, &aos_local);
    char parent_dir[512];
    int pn = snprintf(parent_dir, sizeof parent_dir,
                      "%s/%04d%02d%02d",
                      sso_operations_dir(),
                      aos_local.tm_year + 1900,
                      aos_local.tm_mon + 1,
                      aos_local.tm_mday);
    if (pn <= 0 || (size_t) pn >= sizeof parent_dir) return -1;
    if (find_nearby_pass_folder(parent_dir,
                                aos_local.tm_hour, aos_local.tm_min,
                                PASS_FOLDER_REUSE_MINUTES, out, out_cap) == 0) {
        return 1;
    }
    int n = snprintf(out, out_cap, "%s/%02d%02dLT",
                     parent_dir, aos_local.tm_hour, aos_local.tm_min);
    return (n > 0 && (size_t) n < out_cap) ? 0 : -1;
}
