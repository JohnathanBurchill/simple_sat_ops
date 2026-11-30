/*

    Simple Satellite Operations  unit_tests/regions_selftest.c

    src/orbit/regions.c against three oracles that do not share its code:

    - Region crossings for a fixed TLE and window, as region_crossings
      printed them before the search moved out of it (2026-11-27, the
      36 h listing from 2026-11-27T00:00 with
      unit_tests/fixtures/frontiersat_20261126.tle). Printed times are
      rounded to the second and boundaries are refined to 0.5 s, so each
      must agree to within 1 s.
    - The shadow classification at hand-placed points behind the Earth,
      where similar triangles give the umbra and penumbra radii.
    - The ADCS orbit-parameter arguments against the ones the team typed
      into its sheet from the same CelesTrak set.
    - The length of an eclipse against the closed-form cylindrical shadow
      of a circular orbit at the same beta angle and altitude: the
      penumbra midpoints are where the Sun's centre crosses the limb,
      which is the cylinder's edge.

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

#include "regions.h"

#include <sgp4sdp4.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef FIXTURE_DIR
#error "FIXTURE_DIR must point at unit_tests/fixtures"
#endif

#define SEC_PER_DAY 86400.0
#define R_EARTH 6378.135
#define AU_KM   1.495978707e8

static double jd_of(int y, int mo, int d, int h, int mi, int s)
{
    struct tm tm = {0};
    tm.tm_year = y - 1900;
    tm.tm_mon = mo - 1;
    tm.tm_mday = d;
    tm.tm_hour = h;
    tm.tm_min = mi;
    tm.tm_sec = s;
    return julian_date_from_unix_seconds((double) timegm(&tm));
}

typedef struct {
    int region, hemi;
    int h0, m0, s0, h1, m1, s1;
} expect_t;

static void test_shadow_geometry(void)
{
    // Sun on +x at 1 AU. The umbra and penumbra radii a distance L behind
    // the Earth's centre follow from the cones' half-angles:
    // (Rsun - Re)/AU and (Rsun + Re)/AU.
    const double sun[3] = { AU_KM, 0.0, 0.0 };
    const double L = 7000.0;
    double r_umbra = R_EARTH - L * (696000.0 - R_EARTH) / AU_KM;
    double r_pen = R_EARTH + L * (696000.0 + R_EARTH) / AU_KM;
    tap_diag("at %.0f km behind: umbra radius %.1f km, penumbra %.1f km", L, r_umbra, r_pen);

    double day[3] = { L, 0.0, 0.0 };
    tap_okf(shadow_state(day, sun) == SHADOW_SUNLIT, "sunward point is sunlit");
    double dawn[3] = { 0.0, L, 0.0 };
    tap_okf(shadow_state(dawn, sun) == SHADOW_SUNLIT, "terminator point is sunlit");
    double deep[3] = { -L, 0.0, 0.0 };
    tap_okf(shadow_state(deep, sun) == SHADOW_UMBRA, "anti-sun point is in umbra");
    double in_u[3] = { -L, r_umbra - 5.0, 0.0 };
    tap_okf(shadow_state(in_u, sun) == SHADOW_UMBRA, "5 km inside the umbra edge is umbra");
    double out_u[3] = { -L, r_umbra + 5.0, 0.0 };
    tap_okf(shadow_state(out_u, sun) == SHADOW_PENUMBRA, "5 km outside the umbra edge is penumbra");
    double in_p[3] = { -L, r_pen - 5.0, 0.0 };
    tap_okf(shadow_state(in_p, sun) == SHADOW_PENUMBRA, "5 km inside the penumbra edge is penumbra");
    double out_p[3] = { -L, r_pen + 5.0, 0.0 };
    tap_okf(shadow_state(out_p, sun) == SHADOW_SUNLIT, "5 km outside the penumbra edge is sunlit");
}

// A TLE line's modulo-10 checksum in column 69: digits count their value,
// a minus sign 1.
static void fix_checksum(char *line)
{
    int sum = 0;
    for (int i = 0; i < 68; ++i) {
        if (line[i] >= '0' && line[i] <= '9') sum += line[i] - '0';
        else if (line[i] == '-') sum += 1;
    }
    line[68] = (char) ('0' + sum % 10);
}

// orbit_sgp4_params against the arguments the team typed into its sheet
// (2026-11-29, Midnight #1) from CelesTrak's set with epoch 26332.46764043,
// and B* terms with other signs and exponents worked out by hand.
static void test_sgp4_params(void)
{
    static const char L1[] = "1 69015U 26100AM  26332.46764043  .00005074  00000+0  21335-3 0  9992";
    static const char L2[] = "2 69015  97.3828 227.6668 0007644 171.3515 188.7856 15.23826190 31825";
    orbit_ctx_t c;
    memset(&c, 0, sizeof c);
    char out[200];
    int rc = orbit_ctx_set_elements(&c, "FrontierSat", L1, L2);
    tap_okf(rc == 0, "CelesTrak's 2026-11-28 set loads");
    rc = orbit_sgp4_params(&c, out, sizeof out);
    tap_okf(rc == 0 && strcmp(out, "97.3828,0.0007644,227.6668,171.3515,0.00021335,15.23826190,"
                              "188.7856,26332.46764043") == 0,
            "orbit parameters match the team's sheet: %s", out);

    static const struct { const char *field; const char *want; } BSTAR[] = {
        { "-11606-4", "-0.000011606" },
        { " 12345-5", "0.0000012345" },
        { " 10000-3", "0.0001" },
    };
    for (int k = 0; k < 3; ++k) {
        char l1[70];
        snprintf(l1, sizeof l1, "%s", L1);
        memcpy(l1 + 53, BSTAR[k].field, 8);
        fix_checksum(l1);
        memset(&c, 0, sizeof c);
        if (orbit_ctx_set_elements(&c, "FrontierSat", l1, L2) != 0) BAIL("bad test line %s", l1);
        orbit_sgp4_params(&c, out, sizeof out);
        // The fifth argument
        const char *p = out;
        for (int i = 0; i < 4 && p; ++i) p = strchr(p, ',') ? strchr(p, ',') + 1 : NULL;
        char got[32] = "";
        if (p) snprintf(got, sizeof got, "%.*s", (int) strcspn(p, ","), p);
        tap_okf(strcmp(got, BSTAR[k].want) == 0, "B* '%s' is written %s (got %s)", BSTAR[k].field,
                BSTAR[k].want, got);
    }
    tap_okf(orbit_sgp4_params(&c, out, 20) == -1, "a buffer too small is refused");
}

int main(void)
{
    test_shadow_geometry();
    test_sgp4_params();

    orbit_ctx_t c;
    memset(&c, 0, sizeof c);
    char tle[512];
    snprintf(tle, sizeof tle, "%s/frontiersat_20261126.tle", FIXTURE_DIR);
    char name[] = "FrontierSat";
    c.pred.tles_filename = tle;
    c.pred.satellite_ephem.name = name;
    if (load_tle(&c.pred) != 0) BAIL("cannot load %s", tle);

    double jd0 = jd_of(2026, 11, 27, 0, 0, 0);
    double jd1 = jd0 + 1.5;
    orbit_ctx_ready(&c, 0.5 * (jd0 + jd1));

    mag_region_t regions[MAG_REGION_COUNT];
    mag_regions_default(regions);
    region_crossing_t *x = NULL;
    shadow_span_t *sh = NULL;
    int nx = 0, ns = 0;
    int rc = region_scan(&c, regions, MAG_REGION_COUNT, jd0, jd1, 10.0, &x, &nx, &sh, &ns);
    tap_okf(rc == 0, "scan succeeds");
    tap_okf(nx == 124, "124 crossings in 36 h, as region_crossings listed (got %d)", nx);

    const expect_t want[] = {
        { MAG_REGION_STEVE,  -1,  0,  3, 27,  0,  6, 12 },
        { MAG_REGION_AURORA, -1,  0,  6, 12,  0, 10, 15 },
        { MAG_REGION_CUSP,   -1,  0, 14, 23,  0, 16,  2 },
        { MAG_REGION_AURORA,  1,  1,  0, 54,  1,  3, 46 },
        { MAG_REGION_CUSP,    1,  2, 27, 37,  2, 27, 42 },
        { MAG_REGION_CUSP,    1,  5, 36, 28,  5, 38, 48 },
        { MAG_REGION_STEVE,   1,  5, 49, 44,  5, 51, 38 },
    };
    for (size_t k = 0; k < sizeof want / sizeof want[0]; ++k) {
        const expect_t *e = &want[k];
        double a = jd_of(2026, 11, 27, e->h0, e->m0, e->s0);
        double b = jd_of(2026, 11, 27, e->h1, e->m1, e->s1);
        int found = -1;
        for (int i = 0; i < nx; ++i) {
            if (x[i].region != e->region || x[i].hemi != e->hemi) continue;
            if (fabs(x[i].jd0 - a) * SEC_PER_DAY <= 1.0) { found = i; break; }
        }
        tap_okf(found >= 0, "%s %c starts at %02d:%02d:%02d", regions[e->region].name,
                e->hemi > 0 ? 'N' : 'S', e->h0, e->m0, e->s0);
        if (found >= 0)
            tap_okf(fabs(x[found].jd1 - b) * SEC_PER_DAY <= 1.0,
                    "  and stops at %02d:%02d:%02d (off by %.2f s)", e->h1, e->m1, e->s1,
                    (x[found].jd1 - b) * SEC_PER_DAY);
    }
    // Sorted by start, and every crossing really is inside its region
    // halfway through.
    int sorted = 1, inside = 1;
    for (int i = 0; i < nx; ++i) {
        if (i > 0 && x[i].jd0 < x[i - 1].jd0) sorted = 0;
        orbit_sample_t s;
        orbit_sample(&c, 0.5 * (x[i].jd0 + x[i].jd1), &s);
        if (mag_region_contains(&regions[x[i].region], &s) != x[i].hemi) inside = 0;
    }
    tap_okf(sorted, "crossings are sorted by start");
    tap_okf(inside, "each crossing's midpoint is inside its region");

    // ---- shadow: penumbra, umbra, penumbra, in that order
    int triple = -1;
    for (int i = 0; i + 2 < ns; ++i) {
        if (sh[i].shadow == SHADOW_PENUMBRA && sh[i + 1].shadow == SHADOW_UMBRA
            && sh[i + 2].shadow == SHADOW_PENUMBRA && sh[i].jd0 > jd0) {
            triple = i;
            break;
        }
    }
    tap_okf(triple >= 0, "an eclipse appears as penumbra, umbra, penumbra (%d spans)", ns);
    int pen_ok = 1, contiguous = 1;
    for (int i = 0; i < ns; ++i) {
        double d = (sh[i].jd1 - sh[i].jd0) * SEC_PER_DAY;
        if (sh[i].shadow == SHADOW_PENUMBRA && sh[i].jd0 > jd0 && sh[i].jd1 < jd1
            && (d < 5.0 || d > 30.0)) pen_ok = 0;
        // Spans less than a minute apart belong to one eclipse and must
        // share their edge exactly.
        if (i > 0 && (sh[i].jd0 - sh[i - 1].jd1) * SEC_PER_DAY < 60.0
            && sh[i].jd0 != sh[i - 1].jd1) contiguous = 0;
    }
    tap_okf(pen_ok, "each penumbra lasts 5-30 s");
    tap_okf(contiguous, "penumbra and umbra spans abut without gaps");

    if (triple >= 0) {
        double enter = 0.5 * (sh[triple].jd0 + sh[triple].jd1);
        double leave = 0.5 * (sh[triple + 2].jd0 + sh[triple + 2].jd1);
        double dur = (leave - enter) * SEC_PER_DAY;

        // Closed form: circular orbit of the TLE's semi-major axis, beta
        // angle from the orbit normal at mid-eclipse.
        double mid = 0.5 * (enter + leave);
        update_satellite_position(&c.pred, mid);
        const vector_t *p = &c.pred.satellite_ephem.position;
        const vector_t *v = &c.pred.satellite_ephem.velocity;
        double n[3] = { p->y * v->z - p->z * v->y, p->z * v->x - p->x * v->z,
                        p->x * v->y - p->y * v->x };
        double nn = sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        vector_t s = {0};
        Calculate_Solar_Position(mid, &s);
        double sn = sqrt(s.x * s.x + s.y * s.y + s.z * s.z);
        double beta = asin((n[0] * s.x + n[1] * s.y + n[2] * s.z) / (nn * sn));
        double mm = 15.23810585 * 2.0 * M_PI / SEC_PER_DAY;
        double mu = 398600.4418;
        double a = cbrt(mu / (mm * mm));
        double h = a - R_EARTH;
        double period = 2.0 * M_PI / mm;
        double frac = acos(sqrt(h * h + 2.0 * R_EARTH * h) / (a * cos(beta))) / M_PI;
        double want_dur = frac * period;
        tap_diag("eclipse %.1f s, cylinder %.1f s (beta %.1f deg, h %.0f km)",
                 dur, want_dur, beta * 180.0 / M_PI, h);
        tap_okf(fabs(dur - want_dur) < 15.0, "eclipse length matches the cylindrical shadow within 15 s");
    }

    free(x);
    free(sh);
    return tap_done();
}
