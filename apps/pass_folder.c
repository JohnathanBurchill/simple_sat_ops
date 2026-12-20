/*

    Simple Satellite Operations  pass_folder.c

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

// pass_folder: print the folder for the next pass,
// <root>/Operations/<yyyymmdd>/<hhmm>LT, making it first if it isn't there,
// so that a shell function can cd into it:
//
//     cdpass() { local d; d=$(pass_folder "$@") && [ -n "$d" ] && cd "$d"; }
//
// A program can't change its parent shell's directory, hence the function.
// Only the path goes to stdout; the pass list, the prompt and every message
// go to stderr, so they show while the function captures the path.
//
// The pass is predicted with the newest TLE under <root>/TLEs, the file
// simple_sat_ops --control picks, from the RAO, and the folder is named and
// matched by the same rule (pass_lookup.c). A folder made here is therefore
// the one simple_sat_ops records into when it starts for that pass.

#include "pass_lookup.h"
#include "prediction.h"
#include "sso_paths.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>
#include <sgp4sdp4.h>

// How many upcoming passes to list, and how far ahead to look for them.
#define MAX_PASSES 10
#define SEARCH_DAYS 7.0

typedef struct upcoming {
    double aos_jul;
    double max_elevation;
    double minutes_up;
    // 1 if the folder already exists, 0 if not
    int folder_exists;
    char folder[512];
} upcoming_t;

static void usage(void)
{
    fprintf(stderr,
        "usage: pass_folder [N]\n"
        "\n"
        "Prints the folder for the next pass, <root>/Operations/<yyyymmdd>/<hhmm>LT\n"
        "(local time of AOS). If it doesn't exist yet, lists the upcoming passes,\n"
        "asks which one to make a folder for (Enter takes the next), makes it,\n"
        "and copies the TLE into it. A pass in progress counts as the next pass.\n"
        "\n"
        "  N    the Nth upcoming pass instead (1 = next), made without asking\n"
        "\n"
        "Passes are predicted for the RAO with the newest *.tle under\n"
        "<root>/TLEs, the TLE simple_sat_ops --control picks. <root> is\n"
        "$FRONTIERSAT_ROOT, else /FrontierSat.\n"
        "\n"
        "To cd there, put this in ~/.bashrc and run cdpass:\n"
        "\n"
        "  cdpass() { local d; d=$(pass_folder \"$@\") && [ -n \"$d\" ] && cd \"$d\"; }\n");
}

// "in 1h 05m", "in 7m", or "up now" for a pass already in progress.
static void format_until(double minutes, char *out, size_t cap)
{
    if (minutes < 0.0) {
        snprintf(out, cap, "up now");
        return;
    }
    int m = (int) floor(minutes);
    if (m >= 60) {
        snprintf(out, cap, "in %dh %02dm", m / 60, m % 60);
    } else {
        snprintf(out, cap, "in %dm", m);
    }
}

static void print_pass(int index, const upcoming_t *p, double jul_now)
{
    time_t aos = (time_t) floor((p->aos_jul - 2440587.5) * 86400.0 + 0.5);
    struct tm local;
    struct tm utc;
    localtime_r(&aos, &local);
    gmtime_r(&aos, &utc);
    char day[32];
    strftime(day, sizeof day, "%a %b %d", &local);
    char until[32];
    format_until((p->aos_jul - jul_now) * 1440.0, until, sizeof until);
    fprintf(stderr,
            "  %2d  %s  %02d:%02dLT (%02d:%02dZ)  %-10s  max el %4.1f  %3.0f min%s\n",
            index, day, local.tm_hour, local.tm_min, utc.tm_hour, utc.tm_min,
            until, p->max_elevation, p->minutes_up,
            p->folder_exists ? "  (folder exists)" : "");
}

int main(int argc, char **argv)
{
    // 0 means the next pass, asking first if its folder is missing.
    int pick = 0;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-h") == 0 || strcmp(argv[i], "--help") == 0) {
            usage();
            return 0;
        }
        char *end = NULL;
        long n = strtol(argv[i], &end, 10);
        if (pick != 0 || end == argv[i] || *end != '\0'
            || n < 1 || n > MAX_PASSES) {
            fprintf(stderr, "pass_folder: expected a pass number from 1 to %d, "
                            "got '%s'\n", MAX_PASSES, argv[i]);
            return 2;
        }
        pick = (int) n;
    }

    char tle_path[1024];
    time_t tle_mtime = 0;
    if (find_newest_tle_recursive(sso_tles_dir(), tle_path, sizeof tle_path,
                                  &tle_mtime) != 0) {
        fprintf(stderr, "pass_folder: no *.tle found under %s\n", sso_tles_dir());
        return 1;
    }
    char sat_name[64];
    if (read_tle_name(tle_path, sat_name, sizeof sat_name) != 0) {
        fprintf(stderr, "pass_folder: %s has no satellite name line\n", tle_path);
        return 1;
    }

    prediction_t pred = {0};
    pred.tles_filename = tle_path;
    pred.satellite_ephem.name = sat_name;
    pred.observer_ephem.position_geodetic.lat = RAO_LATITUDE * M_PI / 180.0;
    pred.observer_ephem.position_geodetic.lon = RAO_LONGITUDE * M_PI / 180.0;
    pred.observer_ephem.position_geodetic.alt = RAO_ALTITUDE / 1000.0;
    // load_tle says what went wrong.
    if (load_tle(&pred) != 0) return 1;
    ClearFlag(ALL_FLAGS);
    select_ephemeris(&pred.satellite_ephem.tle);

    // Start the search the way simple_sat_ops does, so a pass in progress
    // is found by walking back to its AOS.
    struct tm utc_now;
    struct timeval tv;
    UTC_Calendar_Now(&utc_now, &tv);
    double jul_now = Julian_Date(&utc_now, &tv);
    update_satellite_position(&pred, jul_now);

    upcoming_t passes[MAX_PASSES] = {0};
    int n_passes = 0;
    double jul_from = jul_now;
    double jul_stop = jul_now + SEARCH_DAYS;
    while (n_passes < MAX_PASSES) {
        minutes_until_visible(&pred, jul_from, jul_stop, 1.0);
        double minutes = pred.predicted_minutes_until_visible;
        if (minutes <= -9000.0) break;
        double aos_jul = jul_from + minutes / 1440.0;
        update_pass_predictions(&pred, aos_jul, 0.1);
        upcoming_t *p = &passes[n_passes++];
        p->aos_jul = aos_jul;
        p->max_elevation = pred.predicted_max_elevation;
        p->minutes_up = pred.predicted_minutes_above_0_degrees;
        p->folder_exists = pass_folder_path(aos_jul, p->folder, sizeof p->folder);
        if (p->folder_exists < 0) {
            fprintf(stderr, "pass_folder: pass folder path too long under %s\n",
                    sso_operations_dir());
            return 1;
        }
        // The walk above went on until the satellite was 5 degrees below
        // the horizon, so the next search starts clear of this pass.
        jul_from = aos_jul + pred.predicted_pass_duration_minutes / 1440.0;
    }
    if (n_passes == 0) {
        fprintf(stderr, "pass_folder: no %s pass in the next %.0f days (TLE %s)\n",
                sat_name, SEARCH_DAYS, tle_path);
        return 1;
    }

    int idx = 0;
    if (pick != 0) {
        if (pick > n_passes) {
            fprintf(stderr, "pass_folder: only %d passes in the next %.0f days\n",
                    n_passes, SEARCH_DAYS);
            return 1;
        }
        idx = pick - 1;
    } else if (!passes[0].folder_exists && isatty(STDIN_FILENO)) {
        fprintf(stderr, "%s passes over the RAO, from %s:\n", sat_name, tle_path);
        for (int i = 0; i < n_passes; i++) {
            print_pass(i + 1, &passes[i], jul_now);
        }
        fprintf(stderr, "Make a folder for which pass? [1] ");
        char line[32];
        if (fgets(line, sizeof line, stdin) == NULL) {
            fprintf(stderr, "\n");
            return 1;
        }
        line[strcspn(line, "\r\n")] = '\0';
        if (line[0] != '\0') {
            char *end = NULL;
            long n = strtol(line, &end, 10);
            if (end == line || *end != '\0' || n < 1 || n > n_passes) {
                fprintf(stderr, "pass_folder: no pass '%s'; nothing made\n", line);
                return 1;
            }
            idx = (int) n - 1;
        }
    }

    upcoming_t *p = &passes[idx];
    if (!p->folder_exists) {
        if (sso_mkdir_p(p->folder) != 0) {
            fprintf(stderr, "pass_folder: mkdir -p %s failed: %s\n",
                    p->folder, strerror(errno));
            return 1;
        }
        char dst[1024];
        if (pin_tle(p->folder, tle_path, dst, sizeof dst) != 0) {
            fprintf(stderr, "pass_folder: warning: could not copy %s into %s\n",
                    tle_path, p->folder);
        }
        fprintf(stderr, "pass_folder: made %s\n", p->folder);
    }
    printf("%s\n", p->folder);
    return 0;
}
