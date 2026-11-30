/*

    Simple Satellite Operations  regions.c

    See regions.h. The region search moved here from region_crossings.c
    unchanged; the shadow classification and the shadow spans are new.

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

#include "regions.h"

#include <sgp4sdp4.h>

#ifdef WITH_SQLITE3
#include <sqlite3.h>
#endif

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TLE_LINE_CHARS 69
#define DEG            (M_PI / 180.0)
#define SEC_PER_DAY    86400.0
// sgp4sdp4's Earth radius (xkmper) and the IAU 76 solar radius, km
#define EARTH_RADIUS_KM 6378.135
#define SUN_RADIUS_KM   696000.0

void mag_regions_default(mag_region_t out[MAG_REGION_COUNT])
{
    out[MAG_REGION_CUSP]   = (mag_region_t) { "cusp",   70.0, 80.0,  9.0, 15.0 };
    out[MAG_REGION_AURORA] = (mag_region_t) { "aurora", 62.0, 72.0, 18.0,  6.0 };
    out[MAG_REGION_STEVE]  = (mag_region_t) { "STEVE",  55.0, 62.0, 18.0, 24.0 };
}

// ---- elements ---------------------------------------------------------------

int orbit_ctx_set_elements(orbit_ctx_t *c, const char *name, const char *l1, const char *l2)
{
    char set[2 * TLE_LINE_CHARS + 1] = {0};
    size_t a = strlen(l1), b = strlen(l2);
    if (a > TLE_LINE_CHARS) a = TLE_LINE_CHARS;
    if (b > TLE_LINE_CHARS) b = TLE_LINE_CHARS;
    memcpy(set, l1, a);
    memcpy(set + TLE_LINE_CHARS, l2, b);
    if (!Good_Elements(set)) return -1;
    memset(&c->pred.satellite_ephem.tle, 0, sizeof c->pred.satellite_ephem.tle);
    snprintf(c->pred.satellite_ephem.tle.sat_name,
             sizeof c->pred.satellite_ephem.tle.sat_name, "%s", name);
    Convert_Satellite_Data(set, &c->pred.satellite_ephem.tle);
    return 0;
}

int orbit_sgp4_params(const orbit_ctx_t *c, char *out, size_t n)
{
    const tle_t *t = &c->pred.satellite_ephem.tle;
    // B* in fixed notation: the TLE's five-digit mantissa needs at most
    // 12 decimals for exponents down to -7; trailing zeros dropped
    char bstar[32];
    snprintf(bstar, sizeof bstar, "%.12f", t->bstar);
    char *e = bstar + strlen(bstar) - 1;
    while (e > bstar && *e == '0' && e[-1] != '.') *e-- = '\0';
    int w = snprintf(out, n, "%.4f,%.7f,%.4f,%.4f,%s,%.8f,%.4f,%.8f", t->xincl, t->eo,
                     t->xnodeo, t->omegao, bstar, t->xno, t->xmo, t->epoch);
    return w > 0 && (size_t) w < n ? 0 : -1;
}

#ifdef WITH_SQLITE3
int orbit_ctx_tle_from_db(orbit_ctx_t *c, const char *path, int catalog,
                          double jd_target, char *src, size_t src_n,
                          char *err, size_t err_n)
{
    sqlite3 *db = NULL;
    if (sqlite3_open_v2(path, &db, SQLITE_OPEN_READONLY, NULL) != SQLITE_OK) {
        snprintf(err, err_n, "Cannot open the packet database %s: %s", path,
                db ? sqlite3_errmsg(db) : "out of memory");
        sqlite3_close(db);
        return -1;
    }
    sqlite3_stmt *st = NULL;
    const char *sql = "SELECT id, line1, line2 FROM tle WHERE catalog_number = ?1";
    if (sqlite3_prepare_v2(db, sql, -1, &st, NULL) != SQLITE_OK) {
        snprintf(err, err_n, "Cannot read TLEs from %s: %s", path, sqlite3_errmsg(db));
        sqlite3_close(db);
        return -1;
    }
    sqlite3_bind_int(st, 1, catalog);

    long long best_id = -1;
    double best_dt = INFINITY;
    char l1[80] = {0}, l2[80] = {0};
    while (sqlite3_step(st) == SQLITE_ROW) {
        const char *a = (const char *) sqlite3_column_text(st, 1);
        const char *b = (const char *) sqlite3_column_text(st, 2);
        if (!a || !b || orbit_ctx_set_elements(c, "FrontierSat", a, b) != 0) continue;
        double dt = fabs(Julian_Date_of_Epoch(c->pred.satellite_ephem.tle.epoch) - jd_target);
        if (dt < best_dt) {
            best_dt = dt;
            best_id = sqlite3_column_int64(st, 0);
            snprintf(l1, sizeof l1, "%s", a);
            snprintf(l2, sizeof l2, "%s", b);
        }
    }
    sqlite3_finalize(st);
    sqlite3_close(db);

    if (best_id < 0) {
        snprintf(err, err_n, "No FrontierSat (catalog %d) TLEs in %s", catalog, path);
        return -1;
    }
    orbit_ctx_set_elements(c, "FrontierSat", l1, l2);
    snprintf(src, src_n, "packet database tle id %lld", best_id);
    return 0;
}
#endif

void orbit_ctx_ready(orbit_ctx_t *c, double jd_mid)
{
    ClearFlag(ALL_FLAGS);
    select_ephemeris(&c->pred.satellite_ephem.tle);
    igrf_init(&c->igrf, igrf_decimal_year(jd_mid));
}

// ---- geometry ---------------------------------------------------------------

// Rotate an inertial (TEME) vector to Earth-fixed by Greenwich sidereal time.
static void eci_to_ecef(double jd, double x, double y, double z, double out[3])
{
    double g = ThetaG_JD(jd);
    double cg = cos(g), sg = sin(g);
    out[0] = cg * x + sg * y;
    out[1] = -sg * x + cg * y;
    out[2] = z;
}

static double norm3(const double v[3])
{
    return sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

int shadow_state(const double sat_km[3], const double sun_km[3])
{
    // Angular radii of the Earth and the Sun seen from the satellite, and
    // the angle between the Sun and the Earth's centre.
    double r = norm3(sat_km);
    double rho[3] = { sun_km[0] - sat_km[0], sun_km[1] - sat_km[1], sun_km[2] - sat_km[2] };
    double d = norm3(rho);
    double sd_earth = asin(EARTH_RADIUS_KM / r);
    double sd_sun = asin(SUN_RADIUS_KM / d);
    double cosang = -(rho[0] * sat_km[0] + rho[1] * sat_km[1] + rho[2] * sat_km[2]) / (d * r);
    if (cosang > 1.0) cosang = 1.0;
    if (cosang < -1.0) cosang = -1.0;
    double delta = acos(cosang);
    if (sd_earth >= sd_sun && delta <= sd_earth - sd_sun) return SHADOW_UMBRA;
    if (delta < sd_earth + sd_sun) return SHADOW_PENUMBRA;
    return SHADOW_SUNLIT;
}

// Propagate to jd and fill the satellite's and the Sun's inertial
// positions, km.
static void positions(orbit_ctx_t *c, double jd, double sat[3], double sun[3])
{
    update_satellite_position(&c->pred, jd);
    const vector_t *p = &c->pred.satellite_ephem.position;
    sat[0] = p->x;
    sat[1] = p->y;
    sat[2] = p->z;
    vector_t s = {0};
    Calculate_Solar_Position(jd, &s);
    sun[0] = s.x;
    sun[1] = s.y;
    sun[2] = s.z;
}

void orbit_sample(orbit_ctx_t *c, double jd, orbit_sample_t *s)
{
    double sat_eci[3], sun_eci[3];
    positions(c, jd, sat_eci, sun_eci);
    double x[3], sun[3];
    eci_to_ecef(jd, sat_eci[0], sat_eci[1], sat_eci[2], x);
    eci_to_ecef(jd, sun_eci[0], sun_eci[1], sun_eci[2], sun);

    s->jd = jd;
    magc_ecef_to_geodetic(x, &s->lat, &s->lon, &s->alt);
    double alon;
    magc_qd(&c->igrf, x, s->alt, &s->qdlat, &alon, NULL);
    s->mlt = magc_mlt(&c->igrf, alon, sun);
    // Local solar time from the subsolar longitude
    double sslon = atan2(sun[1], sun[0]) / DEG;
    s->lt = fmod(12.0 + (s->lon - sslon) / 15.0 + 48.0, 24.0);
    s->shadow = shadow_state(sat_eci, sun_eci);
}

int mag_region_contains(const mag_region_t *r, const orbit_sample_t *s)
{
    double a = fabs(s->qdlat);
    if (a < r->mlat_lo || a >= r->mlat_hi) return 0;
    int in_mlt = r->mlt_lo <= r->mlt_hi
               ? (s->mlt >= r->mlt_lo && s->mlt < r->mlt_hi)
               : (s->mlt >= r->mlt_lo || s->mlt < r->mlt_hi);
    if (!in_mlt) return 0;
    return s->qdlat >= 0.0 ? 1 : -1;
}

// The membership changes between jd_a and jd_b (in_a says whether jd_a is
// inside region r in hemisphere hemi). Bisect to REGIONS_REFINE_S and
// return the boundary sample on the inside.
static void refine(orbit_ctx_t *c, const mag_region_t *r, int hemi, double jd_a, int in_a,
                   double jd_b, orbit_sample_t *inside)
{
    double lo = jd_a, hi = jd_b;
    while ((hi - lo) * SEC_PER_DAY > REGIONS_REFINE_S) {
        double mid = 0.5 * (lo + hi);
        orbit_sample_t s;
        orbit_sample(c, mid, &s);
        int in_mid = mag_region_contains(r, &s) == hemi;
        if (in_mid == in_a) lo = mid;
        else hi = mid;
    }
    orbit_sample(c, in_a ? lo : hi, inside);
}

// Circular mean of hours in [0,24)
static double mean_hours(const double *h, int n)
{
    double sx = 0.0, sy = 0.0;
    for (int i = 0; i < n; ++i) {
        sx += cos(h[i] * 15.0 * DEG);
        sy += sin(h[i] * 15.0 * DEG);
    }
    double m = atan2(sy, sx) / (15.0 * DEG);
    return m < 0.0 ? m + 24.0 : m;
}

// Mean altitude, local time and MLT over a crossing, sampled evenly at no
// coarser than the scan step and always including both ends.
static int crossing_means(orbit_ctx_t *c, region_crossing_t *x, double step_s)
{
    double span_s = (x->jd1 - x->jd0) * SEC_PER_DAY;
    int n = (int) ceil(span_s / step_s) + 1;
    if (n < 2) n = 2;
    double *lt = malloc((size_t) n * sizeof *lt);
    double *mlt = malloc((size_t) n * sizeof *mlt);
    if (!lt || !mlt) {
        free(lt);
        free(mlt);
        return -1;
    }
    double alt = 0.0;
    for (int i = 0; i < n; ++i) {
        orbit_sample_t s;
        if (i == 0) s = x->s0;
        else if (i == n - 1) s = x->s1;
        else orbit_sample(c, x->jd0 + (x->jd1 - x->jd0) * i / (n - 1), &s);
        alt += s.alt;
        lt[i] = s.lt;
        mlt[i] = s.mlt;
    }
    x->alt_mean = alt / n;
    x->lt_mean = mean_hours(lt, n);
    x->mlt_mean = mean_hours(mlt, n);
    free(lt);
    free(mlt);
    return 0;
}

static int by_start(const void *a, const void *b)
{
    const region_crossing_t *x = a, *y = b;
    return (x->jd0 > y->jd0) - (x->jd0 < y->jd0);
}

static int push_crossing(region_crossing_t **list, int *n, int *cap, const region_crossing_t *x)
{
    if (*n == *cap) {
        int nc = *cap ? 2 * *cap : 64;
        region_crossing_t *g = realloc(*list, (size_t) nc * sizeof *g);
        if (!g) return -1;
        *list = g;
        *cap = nc;
    }
    (*list)[(*n)++] = *x;
    return 0;
}

static int push_shadow(shadow_span_t **list, int *n, int *cap, int state, double jd0, double jd1)
{
    if (*n == *cap) {
        int nc = *cap ? 2 * *cap : 64;
        shadow_span_t *g = realloc(*list, (size_t) nc * sizeof *g);
        if (!g) return -1;
        *list = g;
        *cap = nc;
    }
    (*list)[*n].shadow = state;
    (*list)[*n].jd0 = jd0;
    (*list)[*n].jd1 = jd1;
    ++*n;
    return 0;
}

static int shadow_at(orbit_ctx_t *c, double jd)
{
    double sat[3], sun[3];
    positions(c, jd, sat, sun);
    return shadow_state(sat, sun);
}

// Shadow bookkeeping across one scan step from (jd_a, state_a) to
// (jd_b, state_b): several changes may hide inside a step (the penumbra
// lasts seconds), so bisect for the first change, record it, and go on
// from there until the state at the far end is reached.
typedef struct {
    int state;
    double since;
    shadow_span_t *list;
    int n, cap;
} shadow_track_t;

static int shadow_step(orbit_ctx_t *c, shadow_track_t *t, double jd_a, double jd_b, int state_b)
{
    double a = jd_a;
    while (t->state != state_b) {
        double lo = a, hi = jd_b;
        int s_hi = state_b;
        while ((hi - lo) * SEC_PER_DAY > REGIONS_REFINE_S) {
            double mid = 0.5 * (lo + hi);
            int s = shadow_at(c, mid);
            if (s == t->state) lo = mid;
            else { hi = mid; s_hi = s; }
        }
        double edge = 0.5 * (lo + hi);
        if (t->state != SHADOW_SUNLIT
            && push_shadow(&t->list, &t->n, &t->cap, t->state, t->since, edge) != 0)
            return -1;
        t->state = s_hi;
        t->since = edge;
        a = hi;
    }
    return 0;
}

int region_scan(orbit_ctx_t *c, const mag_region_t *regions, int nreg,
                double jd0, double jd1, double step_s,
                region_crossing_t **crossings, int *n_crossings,
                shadow_span_t **shadows, int *n_shadows)
{
    region_crossing_t *list = NULL;
    int n = 0, cap = 0;
    int open[MAG_REGION_COUNT] = {0}, hemi[MAG_REGION_COUNT] = {0};
    region_crossing_t cur[MAG_REGION_COUNT];
    memset(cur, 0, sizeof cur);
    if (nreg > MAG_REGION_COUNT) nreg = MAG_REGION_COUNT;
    shadow_track_t sh = {0};

    double step = step_s / SEC_PER_DAY;
    long nsteps = (long) ceil((jd1 - jd0) / step);
    double jd_prev = jd0;
    for (long i = 0; i <= nsteps; ++i) {
        double jd = (i == nsteps) ? jd1 : jd0 + i * step;
        orbit_sample_t s;
        orbit_sample(c, jd, &s);
        for (int r = 0; r < nreg; ++r) {
            const mag_region_t *rg = &regions[r];
            int h = mag_region_contains(rg, &s);
            if (open[r] && h != hemi[r]) {
                refine(c, rg, hemi[r], jd_prev, 1, jd, &cur[r].s1);
                cur[r].jd1 = cur[r].s1.jd;
                if (push_crossing(&list, &n, &cap, &cur[r]) != 0) goto oom;
                open[r] = 0;
            }
            if (!open[r] && h != 0) {
                memset(&cur[r], 0, sizeof cur[r]);
                cur[r].region = r;
                cur[r].hemi = h;
                if (i == 0) cur[r].s0 = s;
                else refine(c, rg, h, jd_prev, 0, jd, &cur[r].s0);
                cur[r].jd0 = cur[r].s0.jd;
                open[r] = 1;
                hemi[r] = h;
            }
        }
        if (shadows) {
            if (i == 0) {
                sh.state = s.shadow;
                sh.since = jd;
            } else if (shadow_step(c, &sh, jd_prev, jd, s.shadow) != 0) {
                goto oom;
            }
        }
        jd_prev = jd;
        if (i == nsteps) {
            // Close whatever is still open at the window's end
            for (int r = 0; r < nreg; ++r) {
                if (!open[r] || cur[r].jd0 >= jd) continue;
                cur[r].s1 = s;
                cur[r].jd1 = jd;
                if (push_crossing(&list, &n, &cap, &cur[r]) != 0) goto oom;
            }
            if (shadows && sh.state != SHADOW_SUNLIT && sh.since < jd
                && push_shadow(&sh.list, &sh.n, &sh.cap, sh.state, sh.since, jd) != 0)
                goto oom;
        }
    }

    if (n > 0) qsort(list, (size_t) n, sizeof *list, by_start);
    for (int i = 0; i < n; ++i)
        if (crossing_means(c, &list[i], step_s) != 0) goto oom;

    *crossings = list;
    *n_crossings = n;
    if (shadows) {
        *shadows = sh.list;
        *n_shadows = sh.n;
    }
    return 0;

oom:
    free(list);
    free(sh.list);
    return -1;
}
