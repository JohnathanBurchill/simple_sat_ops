#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "orbit.h"
#include "prediction.h"

long long jd_to_ms(double jd)
{
    return (long long) llround((jd - 2440587.5) * 86400000.0);
}

double ms_to_jd(long long ms)
{
    return julian_date_from_unix_seconds((double) ms / 1000.0);
}

// The catalog number in columns 3-7 of a card line
static int card_catalog(const char *line, char card)
{
    if (line[0] != card || line[1] != ' ') return -1;
    char num[6] = { 0 };
    memcpy(num, line + 2, 5);
    return atoi(num);
}

// The epoch field (columns 19-32, YYDDD.DDDDDDDD) of card 1
static double card_epoch(const char *l1)
{
    char e[15] = { 0 };
    if (strlen(l1) < 32) return 0.0;
    memcpy(e, l1 + 18, 14);
    return atof(e);
}

static void copy_line(char *out, int n, const char *start)
{
    int i = 0;
    while (start[i] && start[i] != '\n' && start[i] != '\r' && i < n - 1) {
        out[i] = start[i];
        i++;
    }
    out[i] = '\0';
}

static void find_rao_passes(State *state)
{
    Orbit *o = &state->orbit;
    prediction_t *pr = &o->ctx.pred;
    pr->observer_ephem.position_geodetic.lat = RAO_LATITUDE * M_PI / 180.0;
    pr->observer_ephem.position_geodetic.lon = RAO_LONGITUDE * M_PI / 180.0;
    pr->observer_ephem.position_geodetic.alt = RAO_ALTITUDE / 1000.0;
    double jd0 = ms_to_jd(o->t0_ms), jd1 = ms_to_jd(o->t1_ms);
    double off_min = 0.0;
    o->n_passes = 0;
    // As mission_planner's orbit worker walks them
    while (jd0 + off_min / 1440.0 < jd1 && o->n_passes < MAX_PASSES) {
        if (!get_next_pass(pr, jd0 + off_min / 1440.0, jd1, 1.0)) {
            // Above the horizon at the search start: step past that pass;
            // -9999 means none rises
            if (pr->predicted_minutes_until_visible > -9000.0) {
                off_min += 5.0;
                continue;
            }
            break;
        }
        off_min += pr->predicted_minutes_until_visible + 60.0;
        double aos = pr->predicted_ascension_jul_utc, los = pr->predicted_descent_jul_utc;
        if (pr->predicted_minutes_above_0_degrees <= 0.0 || aos <= 0.0 || los <= aos) continue;
        double best = -90.0, best_jd = aos;
        for (double j = aos; j <= los + 1e-9; j += 10.0 / 86400.0) {
            update_satellite_position(pr, j);
            if (pr->satellite_ephem.elevation > best) {
                best = pr->satellite_ephem.elevation;
                best_jd = j;
            }
        }
        Pass *p = &o->passes[o->n_passes++];
        p->aos_ms = jd_to_ms(aos);
        p->los_ms = jd_to_ms(los);
        p->peak_ms = jd_to_ms(best_jd);
        p->max_el = best;
    }
    o->passes_ready = 1;
}

// Load the element set for NORAD_ID in text whose epoch is nearest pick_ms
// (the newest, when pick_ms is 0), for the window t0..t1
static int load(State *state, const char *text, long long pick_ms, long long t0, long long t1, int home)
{
    Orbit *o = &state->orbit;
    memset(o, 0, sizeof *o);
    double best = -1.0;
    const char *p = text;
    while (p && *p) {
        if (card_catalog(p, '1') == NORAD_ID) {
            const char *q = strchr(p, '\n');
            if (q && card_catalog(q + 1, '2') == NORAD_ID) {
                char l1[80], l2[80];
                copy_line(l1, sizeof l1, p);
                copy_line(l2, sizeof l2, q + 1);
                // YYDDD: years 57-99 are the 1900s, which never happen here
                double e = card_epoch(l1);
                double score = pick_ms ? 1e15 - fabs((double) (jd_to_ms(Julian_Date_of_Epoch(e)) - pick_ms)) : e;
                if (e > 0 && score > best) {
                    best = score;
                    snprintf(o->l1, sizeof o->l1, "%s", l1);
                    snprintf(o->l2, sizeof o->l2, "%s", l2);
                }
            }
        }
        p = strchr(p, '\n');
        if (p) p++;
    }
    if (best < 0) {
        snprintf(o->err, sizeof o->err, "no elements for catalog number %d in the TLE file", NORAD_ID);
        o->loaded = -1;
        return -1;
    }
    if (orbit_ctx_set_elements(&o->ctx, SAT_NAME, o->l1, o->l2) != 0) {
        snprintf(o->err, sizeof o->err, "the TLE for %d is not a valid element set", NORAD_ID);
        o->loaded = -1;
        return -1;
    }
    o->t0_ms = t0;
    o->t1_ms = t1;
    o->home = home;
    // Before orbit_ctx_ready, which converts the elements' units
    orbit_sgp4_params(&o->ctx, o->sgp4, sizeof o->sgp4);
    // select_ephemeris rewrites the elements in place: exactly once per load
    orbit_ctx_ready(&o->ctx, 0.5 * (ms_to_jd(o->t0_ms) + ms_to_jd(o->t1_ms)));
    o->epoch_ms = jd_to_ms(Julian_Date_of_Epoch(o->ctx.pred.satellite_ephem.tle.epoch));
    mag_regions_default(o->regions);
    o->scanned_ms = o->t0_ms;
    o->loaded = 1;
    find_rao_passes(state);
    return 0;
}

int orbit_load_tle(State *state, const char *text, long long now)
{
    return load(state, text, 0, now - ORBIT_BEFORE_MS, now + ORBIT_AHEAD_MS, 1);
}

int orbit_load_near(State *state, const char *text, long long t)
{
    return load(state, text, t, t - ORBIT_NEAR_MS / 2, t + ORBIT_NEAR_MS / 2, 0);
}

// A crossing or shadow span that the previous slice cut at its end
static int join_xing(Orbit *o, const region_crossing_t *x)
{
    for (int k = o->n_xing - 1; k >= 0 && k >= o->n_xing - 8; k--) {
        region_crossing_t *y = &o->xing[k];
        if (y->region != x->region || y->hemi != x->hemi) continue;
        if (fabs(y->jd1 - x->jd0) * 86400.0 > 2.0 * ORBIT_STEP_S) continue;
        double a = (y->jd1 - y->jd0), b = (x->jd1 - x->jd0);
        if (a + b > 0) {
            y->mlt_mean = (y->mlt_mean * a + x->mlt_mean * b) / (a + b);
            y->lt_mean = (y->lt_mean * a + x->lt_mean * b) / (a + b);
            y->alt_mean = (y->alt_mean * a + x->alt_mean * b) / (a + b);
        }
        y->jd1 = x->jd1;
        y->s1 = x->s1;
        return 1;
    }
    return 0;
}

static int join_shadow(Orbit *o, const shadow_span_t *s)
{
    for (int k = o->n_shadow - 1; k >= 0 && k >= o->n_shadow - 4; k--) {
        shadow_span_t *y = &o->shadow[k];
        if (y->shadow != s->shadow) continue;
        if (fabs(y->jd1 - s->jd0) * 86400.0 > 2.0 * ORBIT_STEP_S) continue;
        y->jd1 = s->jd1;
        return 1;
    }
    return 0;
}

int orbit_step(State *state)
{
    Orbit *o = &state->orbit;
    if (o->loaded != 1 || o->scan_done) return 0;
    long long a = o->scanned_ms, b = a + ORBIT_SLICE_MS;
    if (b > o->t1_ms) b = o->t1_ms;
    region_crossing_t *x = NULL;
    shadow_span_t *sh = NULL;
    int nx = 0, ns = 0;
    if (region_scan(&o->ctx, o->regions, MAG_REGION_COUNT, ms_to_jd(a), ms_to_jd(b), ORBIT_STEP_S, &x, &nx, &sh, &ns) == 0) {
        for (int i = 0; i < nx; i++) {
            if (join_xing(o, &x[i])) continue;
            if (o->n_xing < MAX_XING) o->xing[o->n_xing++] = x[i];
        }
        for (int i = 0; i < ns; i++) {
            if (join_shadow(o, &sh[i])) continue;
            if (o->n_shadow < MAX_SHADOW) o->shadow[o->n_shadow++] = sh[i];
        }
    }
    free(x);
    free(sh);
    o->scanned_ms = b;
    if (b >= o->t1_ms) o->scan_done = 1;
    return 1;
}

const Pass *orbit_next_pass(State *state, long long t, double min_el)
{
    Orbit *o = &state->orbit;
    for (int i = 0; i < o->n_passes; i++)
        if (o->passes[i].aos_ms >= t && o->passes[i].max_el >= min_el) return &o->passes[i];
    return NULL;
}

int orbit_pass_at(State *state, long long aos_ms)
{
    Orbit *o = &state->orbit;
    for (int i = 0; i < o->n_passes; i++)
        if (o->passes[i].aos_ms / 1000 * 1000 == aos_ms) return i;
    return -1;
}

static double umbra_overlap(const Orbit *o, long long t0, long long t1, long long *u0, long long *u1)
{
    double best = 0.0;
    for (int k = 0; k < o->n_shadow; k++) {
        if (o->shadow[k].shadow != SHADOW_UMBRA) continue;
        long long a = jd_to_ms(o->shadow[k].jd0), b = jd_to_ms(o->shadow[k].jd1);
        long long lo = a > t0 ? a : t0, hi = b < t1 ? b : t1;
        if (hi > lo && (double) (hi - lo) / 1000.0 > best) {
            best = (double) (hi - lo) / 1000.0;
            *u0 = lo;
            *u1 = hi;
        }
    }
    return best;
}

int orbit_candidates(State *state, const plan_activity_t *act, Candidate *out, int max)
{
    const Orbit *o = &state->orbit;
    if (o->loaded != 1 || max <= 0) return 0;
    const char *target = plan_get(act, "target");
    const char *hemi = plan_get(act, "hemi");
    int dark = strcmp(plan_get(act, "dark"), "umbra") == 0;
    long long after = state->model.plan.los_ms ? state->model.plan.los_ms : o->t0_ms + ORBIT_BEFORE_MS;
    int n = 0;
    if (strcmp(target, "umbra") == 0) {
        for (int k = 0; k < o->n_shadow && n < max; k++) {
            if (o->shadow[k].shadow != SHADOW_UMBRA) continue;
            Candidate c = { 0 };
            c.region = -1;
            c.t0 = jd_to_ms(o->shadow[k].jd0);
            c.t1 = jd_to_ms(o->shadow[k].jd1);
            if (c.t0 < after) continue;
            c.umbra_s = (double) (c.t1 - c.t0) / 1000.0;
            out[n++] = c;
        }
        return n;
    }
    int region = -1;
    for (int r = 0; r < MAG_REGION_COUNT; r++)
        if (strcasecmp(o->regions[r].name, target) == 0) region = r;
    if (region < 0) return 0;
    for (int k = 0; k < o->n_xing && n < max; k++) {
        const region_crossing_t *x = &o->xing[k];
        if (x->region != region) continue;
        if (strcmp(hemi, "N") == 0 && x->hemi < 0) continue;
        if (strcmp(hemi, "S") == 0 && x->hemi > 0) continue;
        Candidate c = { 0 };
        c.region = region;
        c.hemi = x->hemi;
        c.t0 = jd_to_ms(x->jd0);
        c.t1 = jd_to_ms(x->jd1);
        if (c.t0 < after) continue;
        c.mlt = x->mlt_mean;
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

void orbit_candidate_text(State *state, const Candidate *c, char *out, int n)
{
    char t0[32], t1[32];
    plan_format_iso(c->t0, t0, sizeof t0);
    plan_format_iso(c->t1, t1, sizeof t1);
    if (c->region < 0) snprintf(out, (size_t) n, "umbra %s %s", t0, t1);
    else snprintf(out, (size_t) n, "%s %c %s %s", state->orbit.regions[c->region].name, c->hemi > 0 ? 'N' : 'S', t0, t1);
}

// What lies under a moment: the crossing, the stretch of umbra, the pass
// over RAO (indices into the orbit's lists), or -1
int orbit_xing_at(const Orbit *o, long long t)
{
    double jd = ms_to_jd(t);
    for (int i = 0; i < o->n_xing; i++)
        if (jd >= o->xing[i].jd0 && jd <= o->xing[i].jd1) return i;
    return -1;
}

int orbit_umbra_at(const Orbit *o, long long t)
{
    double jd = ms_to_jd(t);
    for (int i = 0; i < o->n_shadow; i++)
        if (o->shadow[i].shadow == SHADOW_UMBRA && jd >= o->shadow[i].jd0 && jd <= o->shadow[i].jd1) return i;
    return -1;
}

int orbit_shadow_at(const Orbit *o, long long t)
{
    double jd = ms_to_jd(t);
    int best = SHADOW_SUNLIT;
    for (int i = 0; i < o->n_shadow; i++)
        if (jd >= o->shadow[i].jd0 && jd <= o->shadow[i].jd1 && o->shadow[i].shadow > best) best = o->shadow[i].shadow;
    return best;
}

int orbit_pass_during(const Orbit *o, long long t)
{
    for (int i = 0; i < o->n_passes; i++)
        if (t >= o->passes[i].aos_ms && t <= o->passes[i].los_ms) return i;
    return -1;
}
