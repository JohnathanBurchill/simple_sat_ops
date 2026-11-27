/*

    Simple Satellite Operations  region_crossings.c

    List the UTC intervals when FrontierSat is predicted to cross three
    space-physics regions, each defined as a band of magnetic latitude
    (either hemisphere) within a window of magnetic local time:

      cusp     70-80 deg, 09-15 MLT   the dayside cusp and cleft
      aurora   62-72 deg, 18-06 MLT   the nightside auroral oval
      STEVE    55-62 deg, 18-24 MLT   the pre-midnight subauroral zone

    Magnetic latitude is quasi-dipole (QD) latitude at the satellite's own
    altitude, from IGRF-14 field-line tracing, and MLT follows apexpy (see
    src/orbit/magcoords.h). The orbit is SGP4 from a TLE: by default the
    FrontierSat TLE in the packet database whose epoch is nearest the
    middle of the window, so past and future days both use the most
    relevant elements. Each row gives the start and stop times, the mean
    altitude, local solar time and MLT, and the geographic and magnetic
    latitude at the start and stop.

    The band edges are typical, quiet-to-moderate values: the oval and the
    subauroral zone move equatorward with activity. Each is adjustable.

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

#include "argparse.h"
#include "regions.h"
#include "sso_paths.h"
#include "sso_version.h"

#include <sgp4sdp4.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#define FRONTIERSAT_CATALOG 69015
#define SEC_PER_DAY         86400.0
// Warn when any part of the window is further than this from the TLE epoch
#define TLE_MAX_AGE_DAYS    7.0

enum { R_CUSP = MAG_REGION_CUSP, R_AURORA = MAG_REGION_AURORA, R_STEVE = MAG_REGION_STEVE,
       N_REGIONS = MAG_REGION_COUNT };

typedef struct {
    mag_region_t regions[N_REGIONS];
    char tle_path[512];
    char sat[64];
    char day[16];
    char start[32];
    char stop[32];
    double hours;
    double step_s;
} args_t;

// ---- time -------------------------------------------------------------------

static double now_jd(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return julian_date_from_unix_seconds((double) tv.tv_sec + tv.tv_usec * 1e-6);
}

// "YYYY-MM-DD", "YYYY-MM-DDTHH:MM" or "YYYY-MM-DDTHH:MM:SS" (UTC; a space
// may stand in for the T). Returns 0 and the Julian date, or -1.
static int parse_utc(const char *s, double *jd)
{
    int y, mo, d, h = 0, mi = 0, sec = 0;
    char sep = 0, tail = 0;
    int n = sscanf(s, "%d-%d-%d%c%d:%d:%d%c", &y, &mo, &d, &sep, &h, &mi, &sec, &tail);
    if (n == 3) {
        h = mi = sec = 0;
    } else if (!((n == 6 || n == 7) && (sep == 'T' || sep == ' '))) {
        return -1;
    }
    if (mo < 1 || mo > 12 || d < 1 || d > 31 || h < 0 || h > 23
        || mi < 0 || mi > 59 || sec < 0 || sec > 60)
        return -1;
    struct tm tm = {0};
    tm.tm_year = y - 1900;
    tm.tm_mon = mo - 1;
    tm.tm_mday = d;
    tm.tm_hour = h;
    tm.tm_min = mi;
    tm.tm_sec = sec;
    time_t t = timegm(&tm);
    *jd = julian_date_from_unix_seconds((double) t);
    return 0;
}

// Format a Julian date as "YYYY-MM-DD HH:MM:SS" (date_too) or "HH:MM:SS",
// rounded to the nearest second.
static void fmt_utc(double jd, int date_too, char *buf, size_t n)
{
    time_t t = (time_t) floor((jd - 2440587.5) * SEC_PER_DAY + 0.5);
    struct tm tm;
    gmtime_r(&t, &tm);
    strftime(buf, n, date_too ? "%Y-%m-%d %H:%M:%S" : "%H:%M:%S", &tm);
}

// ---- arguments --------------------------------------------------------------

#define OPTW 22

// "lo,hi" into two doubles
static int parse_pair(const char *s, double *lo, double *hi)
{
    char tail = 0;
    return sscanf(s, "%lf,%lf%c", lo, hi, &tail) == 2 ? 0 : -1;
}

static int region_option(const char *arg, const char *flag, double *lo,
                         double *hi, double max)
{
    size_t L = strlen(flag);
    if (parse_pair(arg + L, lo, hi) != 0 || *lo < 0.0 || *hi > max
        || (max == 90.0 && *lo >= *hi)) {
        fprintf(stderr, "region_crossings: %.*s wants lo,hi within 0..%g, got '%s'\n",
                (int) L - 1, flag, max, arg + L);
        return -1;
    }
    return 0;
}

static int parse_args(args_t *a, int argc, char **argv, int help)
{
    int ntokens = help ? 1 : argc - 1;
    for (int t = 0; t < ntokens; ++t) {
        const char *arg = help ? "" : argv[t + 1];
        int matched = 0;

        if ((a->tle_path[0] == '\0' && (arg[0] != '-' || strcmp(arg, "-") == 0)) || help) {
            if (help) parse_help_line(OPTW, "[tle-file]", "TLE file to use instead of the packet database's FrontierSat TLE nearest the window");
            else snprintf(a->tle_path, sizeof a->tle_path, "%s", arg);
            matched = 1;
        }
        if (strcmp(arg, "-h") == 0 || strcmp(arg, "--help") == 0 || help) {
            if (help) parse_help_line(OPTW, "-h, --help", "show this help and exit");
            else { parse_args(a, argc, argv, HELP_BRIEF); return PARSE_HELP; }
            matched = 1;
        }
        if (strcmp(arg, "-V") == 0 || strcmp(arg, "--version") == 0 || help) {
            // Handled by sso_version_handle in main; listed here for --help.
            if (help) parse_help_line(OPTW, "-V, --version", "print the build commit and exit");
            matched = 1;
        }
        if (strncmp(arg, "--sat=", 6) == 0 || help) {
            if (help) parse_help_line(OPTW, "--sat=<name>", "satellite name in the TLE file, matched from the start of the name line (default FrontierSat)");
            else snprintf(a->sat, sizeof a->sat, "%s", arg + 6);
            matched = 1;
        }
        if (strncmp(arg, "--day=", 6) == 0 || help) {
            if (help) parse_help_line(OPTW, "--day=<YYYY-MM-DD>", "start at 00:00 UTC on that day, past or future (default window 24 h)");
            else snprintf(a->day, sizeof a->day, "%s", arg + 6);
            matched = 1;
        }
        if (strncmp(arg, "--start=", 8) == 0 || help) {
            if (help) parse_help_line(OPTW, "--start=<UTC>", "window start, YYYY-MM-DD[THH:MM[:SS]] (default now)");
            else snprintf(a->start, sizeof a->start, "%s", arg + 8);
            matched = 1;
        }
        if (strncmp(arg, "--stop=", 7) == 0 || help) {
            if (help) parse_help_line(OPTW, "--stop=<UTC>", "window stop, same form (default start + --hours)");
            else snprintf(a->stop, sizeof a->stop, "%s", arg + 7);
            matched = 1;
        }
        if (strncmp(arg, "--hours=", 8) == 0 || help) {
            if (help) parse_help_line(OPTW, "--hours=<h>", "window length from the start or day when there is no --stop (default 24)");
            else a->hours = atof(arg + 8);
            matched = 1;
        }
        if (strncmp(arg, "--step=", 7) == 0 || help) {
            if (help) parse_help_line(OPTW, "--step=<s>", "scan step in seconds; shorter visits can be missed (default 10)");
            else a->step_s = atof(arg + 7);
            matched = 1;
        }
        if (strncmp(arg, "--cusp-mlat=", 12) == 0 || help) {
            if (help) parse_help_line(OPTW, "--cusp-mlat=<lo,hi>", "cusp band of |magnetic latitude|, deg (default 70,80)");
            else if (region_option(arg, "--cusp-mlat=", &a->regions[R_CUSP].mlat_lo, &a->regions[R_CUSP].mlat_hi, 90.0)) return PARSE_ERROR;
            matched = 1;
        }
        if (strncmp(arg, "--cusp-mlt=", 11) == 0 || help) {
            if (help) parse_help_line(OPTW, "--cusp-mlt=<lo,hi>", "cusp MLT window, hours (default 9,15; 0,24 for any MLT)");
            else if (region_option(arg, "--cusp-mlt=", &a->regions[R_CUSP].mlt_lo, &a->regions[R_CUSP].mlt_hi, 24.0)) return PARSE_ERROR;
            matched = 1;
        }
        if (strncmp(arg, "--aurora-mlat=", 14) == 0 || help) {
            if (help) parse_help_line(OPTW, "--aurora-mlat=<lo,hi>", "nightside auroral band, deg (default 62,72)");
            else if (region_option(arg, "--aurora-mlat=", &a->regions[R_AURORA].mlat_lo, &a->regions[R_AURORA].mlat_hi, 90.0)) return PARSE_ERROR;
            matched = 1;
        }
        if (strncmp(arg, "--aurora-mlt=", 13) == 0 || help) {
            if (help) parse_help_line(OPTW, "--aurora-mlt=<lo,hi>", "auroral MLT window, wrapping through midnight (default 18,6)");
            else if (region_option(arg, "--aurora-mlt=", &a->regions[R_AURORA].mlt_lo, &a->regions[R_AURORA].mlt_hi, 24.0)) return PARSE_ERROR;
            matched = 1;
        }
        if (strncmp(arg, "--steve-mlat=", 13) == 0 || help) {
            if (help) parse_help_line(OPTW, "--steve-mlat=<lo,hi>", "subauroral (STEVE) band, deg (default 55,62)");
            else if (region_option(arg, "--steve-mlat=", &a->regions[R_STEVE].mlat_lo, &a->regions[R_STEVE].mlat_hi, 90.0)) return PARSE_ERROR;
            matched = 1;
        }
        if (strncmp(arg, "--steve-mlt=", 12) == 0 || help) {
            if (help) parse_help_line(OPTW, "--steve-mlt=<lo,hi>", "subauroral MLT window (default 18,24, pre-midnight)");
            else if (region_option(arg, "--steve-mlt=", &a->regions[R_STEVE].mlt_lo, &a->regions[R_STEVE].mlt_hi, 24.0)) return PARSE_ERROR;
            matched = 1;
        }

        if (!matched && !help) {
            fprintf(stderr, "region_crossings: unknown option '%s' (try --help)\n", arg);
            return PARSE_ERROR;
        }
    }
    if (help) {
        printf("\nMagnetic latitude is quasi-dipole latitude at the satellite (IGRF-14);\n"
               "MLT follows apexpy; LT is local solar time. A region holds when\n"
               "lo <= |magnetic latitude| < hi and the MLT is inside its window.\n");
    }
    return PARSE_OK;
}

// ---- main -------------------------------------------------------------------

static void print_region_line(const mag_region_t *r)
{
    printf("  %-7s %4.1f-%4.1f deg   MLT %04.1f-%04.1f\n", r->name,
           r->mlat_lo, r->mlat_hi, r->mlt_lo, r->mlt_hi);
}

int main(int argc, char **argv)
{
    if (sso_version_handle(argc, argv, "region_crossings")) return 0;

    args_t a = {0};
    mag_regions_default(a.regions);
    snprintf(a.sat, sizeof a.sat, "FrontierSat");
    a.hours = 24.0;
    a.step_s = 10.0;
    switch (parse_args(&a, argc, argv, HELP_OFF)) {
        case PARSE_HELP:  return 0;
        case PARSE_ERROR: return 1;
    }

    // ---- window
    if (a.day[0] && a.start[0]) {
        fprintf(stderr, "region_crossings: give --day or --start, not both\n");
        return 1;
    }
    double jd0, jd1;
    const char *start_text = a.day[0] ? a.day : a.start;
    if (start_text[0]) {
        if (parse_utc(start_text, &jd0) != 0) {
            fprintf(stderr, "region_crossings: cannot read the date '%s' (YYYY-MM-DD[THH:MM[:SS]])\n", start_text);
            return 1;
        }
    } else {
        jd0 = now_jd();
    }
    if (a.stop[0]) {
        if (parse_utc(a.stop, &jd1) != 0) {
            fprintf(stderr, "region_crossings: cannot read the date '%s' (YYYY-MM-DD[THH:MM[:SS]])\n", a.stop);
            return 1;
        }
    } else {
        jd1 = jd0 + a.hours / 24.0;
    }
    if (jd1 <= jd0) {
        fprintf(stderr, "region_crossings: the window stops before it starts\n");
        return 1;
    }
    if (a.step_s <= 0.0) {
        fprintf(stderr, "region_crossings: --step must be positive\n");
        return 1;
    }

    // ---- orbit
    orbit_ctx_t c;
    memset(&c, 0, sizeof c);
    char tle_src[600];
    if (a.tle_path[0]) {
        c.pred.tles_filename = a.tle_path;
        c.pred.satellite_ephem.name = a.sat;
        if (load_tle(&c.pred) != 0) return 1;
        snprintf(tle_src, sizeof tle_src, "%s", a.tle_path);
    } else {
#ifdef WITH_SQLITE3
        char err[700];
        if (orbit_ctx_tle_from_db(&c, sso_packet_db_path(), FRONTIERSAT_CATALOG,
                                  0.5 * (jd0 + jd1), tle_src, sizeof tle_src,
                                  err, sizeof err) != 0) {
            fprintf(stderr, "%s\n", err);
            return 1;
        }
#else
        fprintf(stderr, "region_crossings: built without SQLite, so give a TLE file\n");
        return 1;
#endif
    }
    orbit_ctx_ready(&c, 0.5 * (jd0 + jd1));
    double jd_epoch = Julian_Date_of_Epoch(c.pred.satellite_ephem.tle.epoch);
    double year = igrf_decimal_year(0.5 * (jd0 + jd1));

    // ---- header
    char t0[32], t1[32], te[32];
    fmt_utc(jd0, 1, t0, sizeof t0);
    fmt_utc(jd1, 1, t1, sizeof t1);
    fmt_utc(jd_epoch, 1, te, sizeof te);
    printf("%s region crossings, %s to %s UTC\n", c.pred.satellite_ephem.tle.sat_name, t0, t1);
    printf("TLE epoch: %s UTC, ", te);
    if (jd_epoch < jd0)
        printf("%.1f days before the window starts", jd0 - jd_epoch);
    else if (jd_epoch > jd1)
        printf("%.1f days after the window ends", jd_epoch - jd1);
    else
        printf("inside the window");
    printf(" (%s)\n", tle_src);
    // How far the TLE is propagated to reach the far end of the window,
    // forward or back: SGP4 accuracy falls off with that distance.
    double reach = fmax(fabs(jd1 - jd_epoch), fabs(jd0 - jd_epoch));
    if (reach > TLE_MAX_AGE_DAYS)
        printf("WARNING: the window reaches %.1f days from the TLE epoch (more than %.0f);"
               " crossing times lose accuracy as a TLE ages.\n", reach, TLE_MAX_AGE_DAYS);
    if (year < IGRF_YEAR_FIRST || year > IGRF_YEAR_LAST)
        printf("Note: %.1f is outside IGRF-14's %.0f-%.0f span; the field is extrapolated.\n",
               year, IGRF_YEAR_FIRST, IGRF_YEAR_LAST);
    printf("Regions (|quasi-dipole latitude|, MLT):\n");
    for (int r = 0; r < N_REGIONS; ++r) print_region_line(&a.regions[r]);
    printf("\n");

    // ---- scan
    region_crossing_t *list = NULL;
    int n = 0;
    if (region_scan(&c, a.regions, N_REGIONS, jd0, jd1, a.step_s, &list, &n, NULL, NULL) != 0) {
        fprintf(stderr, "Out of memory\n");
        return 1;
    }

    // ---- table
    if (n == 0) {
        printf("No crossings in this window.\n");
        free(list);
        return 0;
    }
    printf("%-19s  %-8s  %5s  %-6s  %-4s  %6s  %5s  %5s  %13s  %13s\n",
           "Start (UTC)", "Stop", "Dur", "Region", "Hemi", "Alt km",
           "LT h", "MLT h", "Lat start/end", "MLat start/end");
    for (int i = 0; i < n; ++i) {
        const region_crossing_t *x = &list[i];
        char s0[32], s1[32], dur[48];
        fmt_utc(x->jd0, 1, s0, sizeof s0);
        fmt_utc(x->jd1, 0, s1, sizeof s1);
        long secs = lround((x->jd1 - x->jd0) * SEC_PER_DAY);
        snprintf(dur, sizeof dur, "%ld:%02ld", secs / 60, secs % 60);
        printf("%-19s  %-8s  %5s  %-6s  %-4s  %6.0f  %5.1f  %5.1f  %6.1f %6.1f  %6.1f %6.1f\n",
               s0, s1, dur, a.regions[x->region].name, x->hemi > 0 ? "N" : "S",
               x->alt_mean, x->lt_mean, x->mlt_mean,
               x->s0.lat, x->s1.lat, x->s0.qdlat, x->s1.qdlat);
    }
    free(list);
    return 0;
}
