/*

    Simple Satellite Operations  regions.h

    Where the satellite is, magnetically and in sunlight: SGP4 samples
    turned into quasi-dipole latitude, MLT and local solar time, the
    search for the UTC intervals it spends inside the cusp, the nightside
    auroral oval and the subauroral (STEVE) zone, and the intervals it
    spends in the Earth's shadow. Backs region_crossings and
    mission_planner.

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

#ifndef REGIONS_H
#define REGIONS_H

#include "magcoords.h"
#include "prediction.h"

#include <stddef.h>

// Region boundary times are refined by bisection to this, in seconds
#define REGIONS_REFINE_S 0.5

// A band of |QD latitude| (lo <= |lat| < hi, deg) inside a window of MLT
// (hours; wraps through midnight when lo > hi), in either hemisphere.
typedef struct {
    const char *name;
    double mlat_lo, mlat_hi;
    double mlt_lo, mlt_hi;
} mag_region_t;

enum { MAG_REGION_CUSP, MAG_REGION_AURORA, MAG_REGION_STEVE, MAG_REGION_COUNT };

// Typical quiet-to-moderate bands: cusp 70-80 deg 09-15 MLT, aurora
// 62-72 deg 18-06 MLT, STEVE 55-62 deg 18-24 MLT.
void mag_regions_default(mag_region_t out[MAG_REGION_COUNT]);

// The Earth's shadow, conical: the Sun's disc wholly hidden (umbra),
// partly hidden (penumbra), or not at all.
enum { SHADOW_SUNLIT = 0, SHADOW_PENUMBRA = 1, SHADOW_UMBRA = 2 };

typedef struct {
    double jd;
    // Geodetic latitude, longitude (deg) and altitude (km)
    double lat, lon, alt;
    // QD latitude (deg), magnetic local time and local solar time (h)
    double qdlat, mlt, lt;
    int shadow;
} orbit_sample_t;

typedef struct {
    int region;
    // +1 north, -1 south
    int hemi;
    double jd0, jd1;
    orbit_sample_t s0, s1;
    double alt_mean, lt_mean, mlt_mean;
} region_crossing_t;

typedef struct {
    // SHADOW_PENUMBRA or SHADOW_UMBRA
    int shadow;
    double jd0, jd1;
} shadow_span_t;

// One object's elements and the field model. sgp4sdp4 keeps its
// initialisation in global flags, so only one orbit_ctx_t may be
// propagated at a time, from one thread.
typedef struct {
    prediction_t pred;
    igrf_model_t igrf;
} orbit_ctx_t;

// Elements from two card lines. Returns 0, or -1 if they are not a valid set.
int orbit_ctx_set_elements(orbit_ctx_t *c, const char *name, const char *l1, const char *l2);

#ifdef WITH_SQLITE3
// The elements in the packet database's tle table for `catalog` whose
// epoch is nearest jd_target; `src` describes where they came from.
// Returns 0, or -1 with the reason in err (one line, no newline).
int orbit_ctx_tle_from_db(orbit_ctx_t *c, const char *db_path, int catalog,
                          double jd_target, char *src, size_t src_n,
                          char *err, size_t err_n);
#endif

// The arguments of the flight firmware's adcs_set_sgp4_orbit_params from
// the loaded elements: inclination, eccentricity, RAAN, argument of
// perigee, B*, mean motion, mean anomaly and the epoch as YYDDD.dddddddd,
// with the TLE's own digits and no exponents. Call it before
// orbit_ctx_ready, which converts the elements to other units. Returns
// 0, or -1 when out is too small.
int orbit_sgp4_params(const orbit_ctx_t *c, char *out, size_t n);

// Ready the loaded elements for propagation (select_ephemeris, which
// rewrites the TLE in place, so call this exactly once per load) and load
// the field model for the decimal year of jd_mid.
void orbit_ctx_ready(orbit_ctx_t *c, double jd_mid);

void orbit_sample(orbit_ctx_t *c, double jd, orbit_sample_t *s);

// +1 or -1 (hemisphere) when the sample is inside the region, else 0.
int mag_region_contains(const mag_region_t *r, const orbit_sample_t *s);

// Shadow state from inertial satellite and Sun positions in km.
int shadow_state(const double sat_km[3], const double sun_km[3]);

// Scan [jd0, jd1] at step_s for crossings of the n regions, boundaries
// refined to REGIONS_REFINE_S and sorted by start, with their means
// filled. When `shadows` is not NULL, also collect the penumbra and umbra
// spans (sorted, refined the same way). The arrays are malloc'd; the
// caller frees them. Returns 0, or -1 when out of memory.
int region_scan(orbit_ctx_t *c, const mag_region_t *regions, int n,
                double jd0, double jd1, double step_s,
                region_crossing_t **crossings, int *n_crossings,
                shadow_span_t **shadows, int *n_shadows);

#endif // REGIONS_H
