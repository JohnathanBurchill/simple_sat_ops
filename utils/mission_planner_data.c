/*

    Simple Satellite Operations  utils/mission_planner_data.c

    See mission_planner_data.h.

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

#include "mission_planner_data.h"
#include "plan_export.h"
#include "plan_io.h"
#include "plan_summary.h"
#include "prediction.h"
#include "sso_paths.h"
#include "sso_version.h"

#include <sgp4sdp4.h>

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

// A snapped run whose region or shadow has moved more than this under
// the current TLE is flagged.
#define SNAP_DRIFT_MS 30000
// Passes shallower than this are not offered for the uplink
#define MP_MIN_UPLINK_EL 5.0

static long long now_ms(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (long long) tv.tv_sec * 1000LL + tv.tv_usec / 1000;
}

static long long jd_to_ms(double jd)
{
    return (long long) llround((jd - 2440587.5) * 86400000.0);
}

void mp_init(mp_app_t *a)
{
    memset(a, 0, sizeof *a);
    plan_init(&a->plan);
    plan_check_ctx_default(&a->cctx);
    const char *db = getenv("SSO_PACKET_DB");
    snprintf(a->db_path, sizeof a->db_path, "%s", db && *db ? db : sso_packet_db_path());
    snprintf(a->archive, sizeof a->archive, "%s", sso_satnogs_archive_dir());
    snprintf(a->lister, sizeof a->lister, "satnogs_list_hour.sh");
    pthread_mutex_init(&a->orbit.mu, NULL);
    plan_status_init(&a->status, now_ms());
}

static void orbit_free_results(mp_orbit_t *o)
{
    free(o->passes);
    free(o->xing);
    free(o->shadow);
    o->passes = NULL;
    o->xing = NULL;
    o->shadow = NULL;
    o->n_passes = o->n_xing = o->n_shadow = 0;
}

void mp_free(mp_app_t *a)
{
    mp_orbit_wait(a);
    satnogs_job_stop(&a->job);
    orbit_free_results(&a->orbit);
    pthread_mutex_destroy(&a->orbit.mu);
    plan_rows_free(&a->rows);
    plan_entries_free(&a->entries);
    plan_findings_free(&a->findings);
    plan_spans_free(&a->spans);
    plan_free(&a->plan);
}

// ---- derived state -------------------------------------------------------------

// "aurora N 2026-11-28T06:51:23Z 2026-11-28T06:54:10Z" or "umbra ..."
static void snap_text(const mp_app_t *a, const mp_candidate_t *c, char *out, size_t n)
{
    char t0[32], t1[32];
    plan_format_iso(c->t0, t0, sizeof t0);
    plan_format_iso(c->t1, t1, sizeof t1);
    if (c->region < 0) snprintf(out, n, "umbra %s %s", t0, t1);
    else snprintf(out, n, "%s %c %s %s", a->orbit.regions[c->region].name,
                  c->hemi > 0 ? 'N' : 'S', t0, t1);
}

// Re-find a snapped run's region crossing or umbra under the current orbit.
static void check_snaps(mp_app_t *a)
{
    if (!a->orbit.ready) return;
    for (int i = 0; i < a->plan.n_act; ++i) {
        const plan_activity_t *x = &a->plan.act[i];
        if (strcmp(x->kind->name, "mpi_run") != 0) continue;
        const char *s = plan_get(x, "snapped");
        if (!s[0]) continue;
        char what[16] = "", hemi[4] = "", a0[32] = "", a1[32] = "";
        int region = -2, h = 0;
        if (sscanf(s, "umbra %31s %31s", a0, a1) == 2) region = -1;
        else if (sscanf(s, "%15s %3s %31s %31s", what, hemi, a0, a1) == 4) {
            for (int r = 0; r < MAG_REGION_COUNT; ++r)
                if (strcmp(a->orbit.regions[r].name, what) == 0) region = r;
            h = hemi[0] == 'N' ? 1 : -1;
        }
        long long t0, t1;
        if (region == -2 || plan_parse_iso_ms(a0, &t0) != 0 || plan_parse_iso_ms(a1, &t1) != 0)
            continue;
        if (t0 < a->orbit.t0_ms || t1 > a->orbit.t1_ms) continue;
        long long best0 = 0, best1 = 0, bestd = -1;
        if (region >= 0) {
            for (int k = 0; k < a->orbit.n_xing; ++k) {
                const region_crossing_t *c = &a->orbit.xing[k];
                if (c->region != region || c->hemi != h) continue;
                long long d = llabs(jd_to_ms(c->jd0) - t0);
                if (bestd < 0 || d < bestd) { bestd = d; best0 = jd_to_ms(c->jd0); best1 = jd_to_ms(c->jd1); }
            }
        } else {
            for (int k = 0; k < a->orbit.n_shadow; ++k) {
                const shadow_span_t *c = &a->orbit.shadow[k];
                if (c->shadow != SHADOW_UMBRA) continue;
                long long d = llabs(jd_to_ms(c->jd0) - t0);
                if (bestd < 0 || d < bestd) { bestd = d; best0 = jd_to_ms(c->jd0); best1 = jd_to_ms(c->jd1); }
            }
        }
        if (bestd < 0 || bestd > 600000) {
            plan_findings_add(&a->findings, SEV_WARN, "snap-drift", i, -1, t0,
                              "the %s this run was snapped to is not in the current orbit; "
                              "snap it again (t)", region < 0 ? "umbra" : what);
        } else if (llabs(best0 - t0) > SNAP_DRIFT_MS || llabs(best1 - t1) > SNAP_DRIFT_MS) {
            plan_findings_add(&a->findings, SEV_WARN, "snap-drift", i, -1, t0,
                              "with the current TLE the %s it was snapped to runs %+.0f s / %+.0f s "
                              "from then; snap it again (t)", region < 0 ? "umbra" : what,
                              (best0 - t0) / 1000.0, (best1 - t1) / 1000.0);
        }
    }
}

void mp_recompute(mp_app_t *a)
{
    a->rows.n = 0;
    a->entries.n = 0;
    a->spans.n = 0;
    plan_findings_clear(&a->findings);
    a->build_err[0] = '\0';
    // The orbit's TLE, once one is loaded; until then what the opened
    // agenda carried
    pthread_mutex_lock(&a->orbit.mu);
    if (a->orbit.sgp4_params[0])
        snprintf(a->plan.sgp4_params, sizeof a->plan.sgp4_params, "%s", a->orbit.sgp4_params);
    pthread_mutex_unlock(&a->orbit.mu);
    // The last orbit sent in an earlier pass, for the preamble's new_tle
    plan_status_last_orbit(&a->status,
                           (a->plan.aos_ms ? a->plan.aos_ms : now_ms()) - PLAN_ORBIT_BEFORE_MS,
                           &a->plan);
    char err[256] = "";
    if (plan_build_rows(&a->plan, &a->rows, err, sizeof err) != 0
        || plan_expand(&a->plan, &a->rows, &a->entries, err, sizeof err) != 0) {
        snprintf(a->build_err, sizeof a->build_err, "%s", err);
        plan_findings_add(&a->findings, SEV_ERROR, "build", -1, -1, 0, "%s", err);
        return;
    }
    plan_sim_init_t init;
    int pending;
    plan_status_sim_init(&a->status, &init, &pending);
    a->cctx.now_ms = now_ms();
    a->cctx.pending = pending;
    plan_check(&a->plan, &a->rows, &a->entries, &a->cctx, &a->findings);
    plan_simulate(&a->plan, &a->rows, &a->entries, &init,
                  a->orbit.ready ? a->orbit.t1_ms : 0, &a->findings, &a->spans);
    check_snaps(a);
    plan_findings_sort(&a->findings);
}

void mp_status_reload(mp_app_t *a)
{
    plan_status_init(&a->status, now_ms());
    plan_status_load_db(&a->status, a->db_path);
    plan_status_load_satnogs(&a->status, a->archive, MP_NORAD);
}

// ---- SatNOGS ---------------------------------------------------------------------

static void satnogs_start_next(mp_app_t *a)
{
    if (a->job.running || a->sn_queued == 0) return;
    satnogs_slice_t d = a->sn_queue[0];
    memmove(&a->sn_queue[0], &a->sn_queue[1], sizeof a->sn_queue[0]);
    a->sn_queued--;
    time_t now = time(NULL);
    int used = satnogs_api_listings_last_hour(a->archive, now);
    int ceiling = satnogs_api_ceiling(a->archive);
    if (used + satnogs_slice_pages(&d) > ceiling / 2) {
        snprintf(a->sn_msg, sizeof a->sn_msg, "SatNOGS: waiting for request budget (%d of %d "
                 "used this hour)", used, ceiling);
        a->sn_queued = 0;
        return;
    }
    char err[256];
    if (satnogs_job_start(&a->job, a->lister, a->archive, MP_NORAD, &d, 0, err, sizeof err) != 0) {
        snprintf(a->sn_msg, sizeof a->sn_msg, "SatNOGS: %.200s", err);
        a->sn_queued = 0;
        return;
    }
    snprintf(a->sn_msg, sizeof a->sn_msg, "SatNOGS: listing %s", d.hour);
}

// Queue the next older hour that wants listing, while nothing heard has
// turned up. Returns 1 when a listing started.
static int satnogs_walk(mp_app_t *a)
{
    time_t now = time(NULL);
    time_t this_hour = now / 3600 * 3600;
    plan_status_t tmp;
    plan_status_init(&tmp, (long long) now * 1000);
    plan_status_load_satnogs(&tmp, a->archive, MP_NORAD);
    if (tmp.sn_last_end_ms) a->sn_walk_max = 0;
    while (a->sn_walk_max > 0 && a->sn_walk_hour > this_hour - (time_t) a->sn_walk_max * 3600) {
        satnogs_slice_t d = {0};
        satnogs_slice_load(&d, a->archive, MP_NORAD, a->sn_walk_hour);
        a->sn_walk_hour -= 3600;
        if (satnogs_slice_stale(&d, now, 7200)) {
            a->sn_queue[a->sn_queued++] = d;
            satnogs_start_next(a);
            return a->job.running;
        }
    }
    return 0;
}

void mp_satnogs_refresh(mp_app_t *a, int forced, int max_hours)
{
    if (a->job.running) return;
    time_t now = time(NULL);
    time_t this_hour = now / 3600 * 3600;
    a->sn_queued = 0;
    a->sn_walk_max = max_hours;
    a->sn_walk_hour = this_hour - 2 * 3600;
    for (int k = 0; k < 2; ++k) {
        satnogs_slice_t d = {0};
        satnogs_slice_load(&d, a->archive, MP_NORAD, this_hour - k * 3600);
        if (forced || satnogs_slice_stale(&d, now, 7200)) a->sn_queue[a->sn_queued++] = d;
    }
    if (a->sn_queued == 0) {
        if (!satnogs_walk(a))
            snprintf(a->sn_msg, sizeof a->sn_msg, "SatNOGS: listings are current");
        return;
    }
    satnogs_start_next(a);
}

int mp_satnogs_poll(mp_app_t *a)
{
    int status = 0;
    if (!satnogs_job_poll(&a->job, &status)) return 0;
    if (status == 0) snprintf(a->sn_msg, sizeof a->sn_msg, "SatNOGS: %s", a->job.last);
    else snprintf(a->sn_msg, sizeof a->sn_msg, "SatNOGS: listing failed (%d): %s", status, a->job.last);
    if (status != 0) {
        a->sn_queued = 0;
        a->sn_walk_max = 0;
    }
    satnogs_start_next(a);
    if (!a->job.running && a->sn_queued == 0) satnogs_walk(a);
    return 1;
}

// ---- orbit -----------------------------------------------------------------------

static void *orbit_main(void *arg)
{
    mp_orbit_t *o = arg;
    orbit_ctx_t c;
    memset(&c, 0, sizeof c);
    char name[] = "FrontierSat";
    double jd0 = julian_date_from_unix_seconds(o->t0_ms / 1000.0);
    double jd1 = julian_date_from_unix_seconds(o->t1_ms / 1000.0);
    double mid = 0.5 * (jd0 + jd1);
    char err[256] = "";
    if (o->tle_path[0]) {
        c.pred.tles_filename = o->tle_path;
        c.pred.satellite_ephem.name = name;
        if (load_tle(&c.pred) != 0) snprintf(err, sizeof err, "cannot load a FrontierSat TLE from %.180s", o->tle_path);
        else snprintf(o->tle_src, sizeof o->tle_src, "%.600s", o->tle_path);
    } else {
#ifdef WITH_SQLITE3
        orbit_ctx_tle_from_db(&c, o->db_path, MP_NORAD, mid, o->tle_src, sizeof o->tle_src,
                              err, sizeof err);
#else
        snprintf(err, sizeof err, "built without SQLite: give --tle");
#endif
    }
    if (err[0]) {
        pthread_mutex_lock(&o->mu);
        snprintf(o->err, sizeof o->err, "%s", err);
        o->state = -1;
        pthread_mutex_unlock(&o->mu);
        return NULL;
    }
    // Before orbit_ctx_ready, which converts the elements' units
    char sgp4[sizeof o->sgp4_params] = "";
    orbit_sgp4_params(&c, sgp4, sizeof sgp4);
    orbit_ctx_ready(&c, mid);
    long long epoch = jd_to_ms(Julian_Date_of_Epoch(c.pred.satellite_ephem.tle.epoch));

    // Passes over the station
    c.pred.observer_ephem.position_geodetic.lat = RAO_LATITUDE * M_PI / 180.0;
    c.pred.observer_ephem.position_geodetic.lon = RAO_LONGITUDE * M_PI / 180.0;
    c.pred.observer_ephem.position_geodetic.alt = RAO_ALTITUDE / 1000.0;
    mp_pass_t *passes = NULL;
    int np = 0, cap = 0;
    double off_min = 0.0;
    while (jd0 + off_min / 1440.0 < jd1) {
        if (!get_next_pass(&c.pred, jd0 + off_min / 1440.0, jd1, 1.0)) {
            // Above the horizon at the search start (minutes since AOS come
            // back negative), so step past that pass; -9999 means none rises
            if (c.pred.predicted_minutes_until_visible > -9000.0) {
                off_min += 5.0;
                continue;
            }
            break;
        }
        off_min += c.pred.predicted_minutes_until_visible + 60.0;
        double aos = c.pred.predicted_ascension_jul_utc, los = c.pred.predicted_descent_jul_utc;
        if (c.pred.predicted_minutes_above_0_degrees <= 0.0 || aos <= 0.0 || los <= aos) continue;
        double best = -90.0, best_jd = aos;
        for (double j = aos; j <= los + 1e-9; j += 10.0 / 86400.0) {
            update_satellite_position(&c.pred, j);
            if (c.pred.satellite_ephem.elevation > best) {
                best = c.pred.satellite_ephem.elevation;
                best_jd = j;
            }
        }
        if (np == cap) {
            cap = cap ? 2 * cap : 32;
            mp_pass_t *g = realloc(passes, (size_t) cap * sizeof *g);
            if (!g) break;
            passes = g;
        }
        passes[np].aos_ms = jd_to_ms(aos);
        passes[np].los_ms = jd_to_ms(los);
        passes[np].peak_ms = jd_to_ms(best_jd);
        passes[np].max_el = best;
        np++;
    }

    region_crossing_t *x = NULL;
    shadow_span_t *sh = NULL;
    int nx = 0, ns = 0;
    int rc = region_scan(&c, o->regions, MAG_REGION_COUNT, jd0, jd1, 10.0, &x, &nx, &sh, &ns);

    pthread_mutex_lock(&o->mu);
    o->passes = passes;
    o->n_passes = np;
    o->xing = x;
    o->n_xing = nx;
    o->shadow = sh;
    o->n_shadow = ns;
    o->tle_epoch_ms = epoch;
    snprintf(o->sgp4_params, sizeof o->sgp4_params, "%s", sgp4);
    if (rc != 0) snprintf(o->err, sizeof o->err, "out of memory working out the regions");
    o->state = rc == 0 ? 2 : -1;
    pthread_mutex_unlock(&o->mu);
    return NULL;
}

void mp_orbit_wait(mp_app_t *a)
{
    if (a->orbit.live) {
        pthread_join(a->orbit.thread, NULL);
        a->orbit.live = 0;
        a->orbit.ready = a->orbit.state == 2;
    }
}

int mp_orbit_start(mp_app_t *a, long long t0_ms, long long t1_ms)
{
    mp_orbit_wait(a);
    mp_orbit_t *o = &a->orbit;
    orbit_free_results(o);
    o->err[0] = '\0';
    o->tle_src[0] = '\0';
    snprintf(o->tle_path, sizeof o->tle_path, "%s", a->tle_path);
    snprintf(o->db_path, sizeof o->db_path, "%s", a->db_path);
    o->t0_ms = t0_ms;
    o->t1_ms = t1_ms;
    mag_regions_default(o->regions);
    o->ready = 0;
    o->state = 1;
    if (pthread_create(&o->thread, NULL, orbit_main, o) != 0) {
        o->state = -1;
        snprintf(o->err, sizeof o->err, "cannot start the orbit thread");
        return -1;
    }
    o->live = 1;
    return 0;
}

int mp_orbit_poll(mp_app_t *a)
{
    // The worker sets state last; once it is no longer running the thread
    // has nothing left to do but return.
    if (a->orbit.state == 1 || !a->orbit.live) return 0;
    pthread_join(a->orbit.thread, NULL);
    a->orbit.live = 0;
    a->orbit.ready = a->orbit.state == 2;
    return 1;
}

const mp_pass_t *mp_next_pass(const mp_app_t *a, long long t, double min_el)
{
    if (!a->orbit.ready) return NULL;
    for (int i = 0; i < a->orbit.n_passes; ++i)
        if (a->orbit.passes[i].aos_ms >= t && a->orbit.passes[i].max_el >= min_el)
            return &a->orbit.passes[i];
    return NULL;
}

int mp_is_uplink(const mp_app_t *a, const mp_pass_t *p)
{
    return a->plan.aos_ms != 0 && p->aos_ms / 1000 * 1000 == a->plan.aos_ms;
}

void mp_set_uplink(mp_app_t *a, const mp_pass_t *p)
{
    // Whole seconds, as the plan file keeps them: AOS down, LOS up
    a->plan.aos_ms = p->aos_ms / 1000 * 1000;
    a->plan.los_ms = (p->los_ms + 999) / 1000 * 1000;
    a->dirty = 1;
}

// ---- snapping --------------------------------------------------------------------

static double umbra_overlap(const mp_orbit_t *o, long long t0, long long t1, long long *u0, long long *u1)
{
    double best = 0.0;
    for (int k = 0; k < o->n_shadow; ++k) {
        if (o->shadow[k].shadow != SHADOW_UMBRA) continue;
        long long a = jd_to_ms(o->shadow[k].jd0), b = jd_to_ms(o->shadow[k].jd1);
        long long lo = a > t0 ? a : t0, hi = b < t1 ? b : t1;
        if (hi > lo && (hi - lo) / 1000.0 > best) {
            best = (hi - lo) / 1000.0;
            if (u0) *u0 = lo;
            if (u1) *u1 = hi;
        }
    }
    return best;
}

int mp_candidates(const mp_app_t *a, const plan_activity_t *act, mp_candidate_t *out, int max)
{
    const mp_orbit_t *o = &a->orbit;
    if (!o->ready || max <= 0) return 0;
    const char *target = plan_get(act, "target");
    const char *hemi = plan_get(act, "hemi");
    int dark = strcmp(plan_get(act, "dark"), "umbra") == 0;
    long long after = a->plan.los_ms ? a->plan.los_ms : now_ms();
    int n = 0;
    if (strcmp(target, "umbra") == 0) {
        for (int k = 0; k < o->n_shadow && n < max; ++k) {
            if (o->shadow[k].shadow != SHADOW_UMBRA) continue;
            long long t0 = jd_to_ms(o->shadow[k].jd0), t1 = jd_to_ms(o->shadow[k].jd1);
            if (t0 < after) continue;
            mp_candidate_t c = {0};
            c.region = -1;
            c.t0 = t0;
            c.t1 = t1;
            c.umbra_s = (t1 - t0) / 1000.0;
            out[n++] = c;
        }
        return n;
    }
    int region = -1;
    for (int r = 0; r < MAG_REGION_COUNT; ++r)
        if (strcasecmp(o->regions[r].name, target) == 0) region = r;
    if (region < 0) return 0;
    for (int k = 0; k < o->n_xing && n < max; ++k) {
        const region_crossing_t *x = &o->xing[k];
        if (x->region != region) continue;
        if (strcmp(hemi, "N") == 0 && x->hemi < 0) continue;
        if (strcmp(hemi, "S") == 0 && x->hemi > 0) continue;
        mp_candidate_t c = {0};
        c.region = region;
        c.hemi = x->hemi;
        c.t0 = jd_to_ms(x->jd0);
        c.t1 = jd_to_ms(x->jd1);
        if (c.t0 < after) continue;
        c.mlt = x->mlt_mean;
        c.qd0 = x->s0.qdlat;
        c.qd1 = x->s1.qdlat;
        long long u0 = 0, u1 = 0;
        c.umbra_s = umbra_overlap(o, c.t0, c.t1, &u0, &u1);
        if (dark) {
            if (c.umbra_s <= 0.0) continue;
            c.t0 = u0;
            c.t1 = u1;
        }
        out[n++] = c;
    }
    return n;
}

int mp_snap(mp_app_t *a, int act_index, const mp_candidate_t *c, char *err, size_t errn)
{
    plan_activity_t *x = &a->plan.act[act_index];
    if (strcmp(x->kind->name, "mpi_run") != 0) {
        snprintf(err, errn, "only an MPI run can be snapped to a region");
        return -1;
    }
    // A run with a length starts at the crossing's entry (its stop shown as
    // start plus length); with none it covers the crossing and the margin
    double m = 0.0, len = 0.0;
    plan_dur_s(plan_get(x, "margin"), &m);
    plan_dur_s(plan_get(x, "length"), &len);
    long long mm = (long long) llround(m * 1000.0);
    long long s0 = len > 0.0 ? c->t0 : c->t0 - mm;
    long long s1 = len > 0.0 ? c->t0 + (long long) llround(len * 1000.0) : c->t1 + mm;
    char t0[32], t1[32], what[96];
    plan_format_iso(s0, t0, sizeof t0);
    plan_format_iso(s1, t1, sizeof t1);
    snap_text(a, c, what, sizeof what);
    if (plan_set(x, "start", t0, err, errn) != 0 || plan_set(x, "stop", t1, err, errn) != 0
        || plan_set(x, "snapped", what, err, errn) != 0)
        return -1;
    a->dirty = 1;
    return 0;
}

// ---- export ----------------------------------------------------------------------

int mp_hold_reason(const mp_app_t *a, int allow_errors, int allow_dangers, char *why, size_t n)
{
    why[0] = '\0';
    if (a->build_err[0]) {
        snprintf(why, n, "The plan does not build: %s", a->build_err);
        return MP_HOLD_BUILD;
    }
    int count[4];
    plan_findings_count(&a->findings, count);
    if (count[SEV_ERROR] && !allow_errors) {
        snprintf(why, n, "The checks report %d error(s)", count[SEV_ERROR]);
        return MP_HOLD_ERRORS;
    }
    if (count[SEV_DANGER] && !allow_dangers) {
        snprintf(why, n, "It has %d brick-risk command(s) nobody has let through", count[SEV_DANGER]);
        return MP_HOLD_DANGERS;
    }
    return MP_HOLD_NONE;
}

int mp_agenda_text(const mp_app_t *a, const char *hold, plan_text_t *out)
{
    int built = a->build_err[0] == '\0';
    return plan_agenda_file_render(&a->plan, built ? &a->rows : NULL, built ? &a->entries : NULL,
                                   hold && hold[0] ? hold : NULL, out);
}

int mp_write_agenda(mp_app_t *a, const char *path, const char *hold, char *err, size_t errn)
{
    plan_text_t agenda = {0}, csv = {0};
    int rc = mp_agenda_text(a, hold, &agenda);
    if (rc != 0) snprintf(err, errn, "out of memory");
    if (rc == 0) rc = plan_write_file(path, &agenda, err, errn);
    // The team's sheet beside it ("..._agenda.txt" -> "..._agenda.csv"),
    // only for commands that may be sent: a sheet is turned into an
    // agenda by the team's tool, which holds nothing back
    char csv_path[1200];
    const char *dot = strrchr(path, '.');
    int stem = dot && !strchr(dot, '/') ? (int)(dot - path) : (int) strlen(path);
    snprintf(csv_path, sizeof csv_path, "%.*s.csv", stem, path);
    if (rc == 0 && !(hold && hold[0])) {
        rc = plan_csv_render(&a->plan, &a->rows, &csv);
        if (rc != 0) snprintf(err, errn, "out of memory");
        else rc = plan_write_file(csv_path, &csv, err, errn);
    } else if (rc == 0) {
        // An older sheet would offer what the agenda now holds back
        unlink(csv_path);
    }
    plan_text_free(&agenda);
    plan_text_free(&csv);
    return rc;
}

int mp_open(mp_app_t *a, const char *path, char *err, size_t errn, char *note, size_t nn)
{
    note[0] = '\0';
    char *text = plan_slurp(path, NULL);
    if (!text) {
        snprintf(err, errn, "cannot read %s: %s", path, strerror(errno));
        return -1;
    }
    if (plan_read_agenda(&a->plan, text, path, err, errn) != 0) {
        free(text);
        return -1;
    }
    snprintf(a->plan_path, sizeof a->plan_path, "%s", path);
    // Commands are written from the plan, so changes made to them by hand
    // would be lost at the next save: say so now
    const char *dot = strrchr(path, '.');
    int older = !strstr(text, PLAN_AGENDA_TAG) || (dot && strcmp(dot, ".plan") == 0);
    if (!older && plan_agenda_matches_plan(&a->plan, text) == 0)
        snprintf(note, nn, "the commands in this agenda are not the ones its plan writes (edited "
                 "by hand?); saving writes them from the plan again");
    free(text);
    return 0;
}

int mp_summary_path(const mp_app_t *a, char *path, size_t pn, char *err, size_t errn)
{
    if (a->plan.aos_ms == 0) {
        snprintf(err, errn, "choose the uplink pass first: the picture is named after its agenda");
        return -1;
    }
    char dir[1024], name[64];
    snprintf(dir, sizeof dir, "%s/Agendas", sso_operations_dir());
    if (sso_mkdir_p(dir) != 0) {
        snprintf(err, errn, "cannot make %s: %s", dir, strerror(errno));
        return -1;
    }
    // "..._agenda.txt" -> "..._agenda_summary.png"
    plan_agenda_filename(a->plan.aos_ms, name, sizeof name);
    snprintf(path, pn, "%s/%.*s_summary.png", dir, (int)(strlen(name) - 4), name);
    return 0;
}

int mp_summary(mp_app_t *a, const char *path, char *err, size_t errn)
{
    if (a->build_err[0]) {
        snprintf(err, errn, "%s", a->build_err);
        return -1;
    }
    plan_summary_info_t info = {0};
    info.uplink_s = plan_uplink_seconds(&a->entries, &a->cctx, NULL);
    info.queued_before = a->cctx.pending;
    char maker[96];
    snprintf(maker, sizeof maker, "mission_planner %s", sso_version_string());
    info.maker = maker;
    const char *font = a->font[0] ? a->font : plan_summary_font();
    return plan_summary_png(&a->plan, &a->rows, &a->entries, &a->findings, &info, font, path,
                            err, errn);
}

// Run argv with standard input from in_path (NULL: nothing) and its
// output thrown away; its exit status, or -1.
static int run_quiet(char *const argv[], const char *in_path)
{
    pid_t pid = fork();
    if (pid < 0) return -1;
    if (pid == 0) {
        int in = open(in_path ? in_path : "/dev/null", O_RDONLY);
        int out = open("/dev/null", O_WRONLY);
        if (in < 0 || out < 0) _exit(127);
        dup2(in, 0);
        dup2(out, 1);
        dup2(out, 2);
        execvp(argv[0], argv);
        _exit(127);
    }
    int status;
    while (waitpid(pid, &status, 0) < 0)
        if (errno != EINTR) return -1;
    return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

int mp_clipboard_png(const char *path, char *why, size_t wn)
{
#ifdef __APPLE__
    // An AppleScript string: backslashes and quotes escaped
    char esc[2100];
    size_t j = 0;
    for (const char *s = path; *s && j + 2 < sizeof esc; ++s) {
        if (*s == '"' || *s == '\\') esc[j++] = '\\';
        esc[j++] = *s;
    }
    esc[j] = '\0';
    char script[2300];
    snprintf(script, sizeof script,
             "set the clipboard to (read (POSIX file \"%s\") as \xC2\xAB" "class PNGf\xC2\xBB)", esc);
    char *const argv[] = { "osascript", "-e", script, NULL };
    if (run_quiet(argv, NULL) == 0) return 0;
    snprintf(why, wn, "osascript could not put it on the clipboard");
    return -1;
#else
    if (getenv("WAYLAND_DISPLAY")) {
        char *const argv[] = { "wl-copy", "--type", "image/png", NULL };
        if (run_quiet(argv, path) == 0) return 0;
        snprintf(why, wn, "wl-copy could not put it on the clipboard (is it installed?)");
        return -1;
    }
    if (getenv("DISPLAY")) {
        char *const argv[] = { "xclip", "-selection", "clipboard", "-t", "image/png", "-i",
                               (char *) path, NULL };
        if (run_quiet(argv, NULL) == 0) return 0;
        snprintf(why, wn, "xclip could not put it on the clipboard (is it installed?)");
        return -1;
    }
    snprintf(why, wn, "no clipboard here (no display: over SSH, copy the file instead)");
    return -1;
#endif
}
