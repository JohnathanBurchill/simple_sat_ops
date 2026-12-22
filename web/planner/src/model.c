#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "agenda_line.h"
#include "model.h"
#include "orbit.h"
#include "plan_io.h"
#include "record.h"

long long now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    return (long long) ts.tv_sec * 1000LL + ts.tv_nsec / 1000000;
}

// ---- kinds --------------------------------------------------------------------

int kind_index(const plan_kind_t *k)
{
    for (int i = 0; i < PLAN_KIND_COUNT; i++)
        if (PLAN_KINDS[i] == k) return i;
    return PLAN_KIND_COUNT - 1;
}

Clay_Color kind_color(int kind)
{
    static const Clay_Color c[] = { COL_K_PREAMBLE, COL_K_BEACON, COL_K_ADCS, COL_K_MPI,
                                    COL_K_GNSS, COL_K_CAMERA, COL_K_DOWNLINK, COL_K_RAW };
    if (kind < 0 || kind >= (int) (sizeof c / sizeof c[0])) return COL_K_RAW;
    return c[kind];
}

int kind_lane(int kind)
{
    if (kind < 0 || kind > LANE_K_RAW - LANE_K_PREAMBLE) return LANE_K_RAW;
    return LANE_K_PREAMBLE + kind;
}

const char *kind_short(int kind)
{
    static const char *const s[] = { "PRE", "BCN", "ADCS", "MPI", "GNSS", "CAM", "DL", "TC" };
    if (kind < 0 || kind >= (int) (sizeof s / sizeof s[0])) return "TC";
    return s[kind];
}

// ---- time ---------------------------------------------------------------------

// Days since 1970-01-01 of a civil date (proleptic Gregorian)
long long days_from_civil(int y, int m, int d)
{
    y -= m <= 2;
    long long era = (y >= 0 ? y : y - 399) / 400;
    long long yoe = y - era * 400;
    long long doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    long long doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

// The nth Sunday of a month, as days since 1970 (which began on a Thursday)
static long long nth_sunday(int y, int m, int nth)
{
    long long d1 = days_from_civil(y, m, 1);
    long long w = ((d1 + 4) % 7 + 7) % 7;
    return d1 + (7 - w) % 7 + 7 * (nth - 1);
}

int local_offset_s(long long ms)
{
    long long t = ms / 1000;
    // Alberta kept summer time from 2026-11-01 02:00 MDT (08:00 UTC) on
    if (t >= days_from_civil(2026, 11, 1) * 86400 + 8 * 3600) return -6 * 3600;
    time_t tt = (time_t) t;
    struct tm tm;
    gmtime_r(&tt, &tm);
    int y = tm.tm_year + 1900;
    // Before then: MDT from the second Sunday of March 02:00 MST to the
    // first Sunday of November 02:00 MDT
    long long start = nth_sunday(y, 3, 2) * 86400 + 9 * 3600;
    long long end = nth_sunday(y, 11, 1) * 86400 + 8 * 3600;
    return (t >= start && t < end) ? -6 * 3600 : -7 * 3600;
}

void fmt_utc(long long ms, const char *fmt, char *out, int n)
{
    time_t t = (time_t) (ms / 1000);
    struct tm tm;
    gmtime_r(&t, &tm);
    strftime(out, (size_t) n, fmt, &tm);
}

void fmt_local(long long ms, const char *fmt, char *out, int n)
{
    time_t t = (time_t) (ms / 1000 + local_offset_s(ms));
    struct tm tm;
    gmtime_r(&t, &tm);
    strftime(out, (size_t) n, fmt, &tm);
}

void fmt_dur(double s, char *out, int n)
{
    long long v = llround(fabs(s));
    const char *sign = s < 0 ? "-" : "";
    if (v < 60) snprintf(out, (size_t) n, "%s%llds", sign, v);
    else if (v < 3600) snprintf(out, (size_t) n, "%s%lldm %02llds", sign, v / 60, v % 60);
    else if (v < 86400) snprintf(out, (size_t) n, "%s%lldh %02lldm", sign, v / 3600, (v % 3600) / 60);
    else snprintf(out, (size_t) n, "%s%lldd %02lldh", sign, v / 86400, (v % 86400) / 3600);
}

void fmt_relative(const char *base, long long off_ms, char *out, int n)
{
    long long s = llround((double) off_ms / 1000.0);
    if (s == 0) {
        snprintf(out, (size_t) n, "%s", base);
        return;
    }
    char sign = s < 0 ? '-' : '+';
    if (s < 0) s = -s;
    char parts[48] = "";
    int k = 0;
    if (s >= 3600) k += snprintf(parts + k, sizeof parts - (size_t) k, "%lldh", s / 3600);
    if ((s % 3600) / 60) k += snprintf(parts + k, sizeof parts - (size_t) k, "%lldm", (s % 3600) / 60);
    if (s % 60) snprintf(parts + k, sizeof parts - (size_t) k, "%llds", s % 60);
    snprintf(out, (size_t) n, "%s%c%s", base, sign, parts);
}

// ---- plan ---------------------------------------------------------------------

void model_init(State *state)
{
    PlanModel *m = &state->model;
    plan_init(&m->plan);
    plan_check_ctx_default(&m->cctx);
    m->dirty = 1;
}

void model_set_uplink(State *state, const Pass *p)
{
    // Whole seconds, as the plan file keeps them: AOS down, LOS up
    state->model.plan.aos_ms = p->aos_ms / 1000 * 1000;
    state->model.plan.los_ms = (p->los_ms + 999) / 1000 * 1000;
    state->model.dirty = 1;
}

void model_new_plan(State *state)
{
    PlanModel *m = &state->model;
    plan_free(&m->plan);
    plan_init(&m->plan);
    snprintf(m->plan.title, sizeof m->plan.title, "New plan");
    plan_add(&m->plan, plan_kind_find("preamble"));
    const Pass *p = NULL;
    if (state->orbit.passes_ready) p = orbit_next_pass(state, now_ms() + DEFAULT_UPLINK_LEAD_MS, DEFAULT_UPLINK_EL);
    if (p) model_set_uplink(state, p);
    m->dirty = 1;
}

int model_load_text(State *state, const char *text, const char *name, char *err, int errn)
{
    plan_t p;
    plan_init(&p);
    if (plan_read_agenda(&p, text, name, err, (size_t) errn) != 0) {
        plan_free(&p);
        return -1;
    }
    plan_free(&state->model.plan);
    state->model.plan = p;
    state->model.dirty = 1;
    return 0;
}

int model_set_field(State *state, int act, int field, const char *value, char *err, int errn)
{
    plan_t *p = &state->model.plan;
    if (act < 0 || act >= p->n_act) return -1;
    plan_activity_t *a = &p->act[act];
    const plan_field_t *f = &a->kind->fields[field];
    if (plan_field_check(p, f, value, err, (size_t) errn) != 0) return -1;
    if (plan_set(a, f->key, value, err, (size_t) errn) != 0) return -1;
    state->model.dirty = 1;
    return 0;
}

// A time field's new text: the old one moved by delta, kept relative to
// the uplink pass when it was. Returns 0, or -1 when old is not a time
// that moves ("0" runs on arrival and stays).
static int shifted_time(const plan_t *p, const char *old, long long delta, char *out, int n)
{
    long long t;
    if (old[0] == '\0' || strcmp(old, "0") == 0) return -1;
    if (plan_parse_iso_ms(old, &t) == 0) {
        plan_format_iso(t + delta, out, (size_t) n);
        return 0;
    }
    char err[200];
    if ((strncmp(old, "aos", 3) == 0 || strncmp(old, "los", 3) == 0) && plan_time_ms(p, old, &t, err, sizeof err) == 0) {
        int los = old[0] == 'l';
        long long base = los ? p->los_ms : p->aos_ms;
        fmt_relative(los ? "los" : "aos", t + delta - base, out, n);
        return 0;
    }
    return -1;
}

void model_shift_activity(State *state, int act, char orig[PLAN_MAX_FIELDS][PLAN_VAL_MAX], long long delta_ms)
{
    plan_t *p = &state->model.plan;
    if (act < 0 || act >= p->n_act) return;
    plan_activity_t *a = &p->act[act];
    for (int i = 0; i < a->kind->n_fields; i++) {
        if (a->kind->fields[i].type != F_TIME) continue;
        char v[PLAN_VAL_MAX];
        if (shifted_time(p, orig[i], delta_ms, v, sizeof v) == 0) snprintf(a->val[i], sizeof a->val[i], "%s", v);
        else snprintf(a->val[i], sizeof a->val[i], "%s", orig[i]);
    }
    // A run moved by hand is no longer where it was snapped
    if (strcmp(a->kind->name, "mpi_run") == 0 && delta_ms != 0) {
        int s = plan_field_index(a->kind, "snapped");
        if (s >= 0) a->val[s][0] = '\0';
    }
    state->model.dirty = 1;
}

// The first time field of an activity, which the timeline places it by
static int first_time_field(const plan_activity_t *a)
{
    for (int i = 0; i < a->kind->n_fields; i++)
        if (a->kind->fields[i].type == F_TIME) return i;
    return -1;
}

int model_act_window(const State *state, int act, long long *from, long long *to)
{
    const plan_t *p = &state->model.plan;
    if (act < 0 || act >= p->n_act) return 0;
    const plan_activity_t *a = &p->act[act];
    int f = first_time_field(a);
    if (f < 0) return 0;
    char err[200];
    long long t0, t1;
    if (plan_time_ms(p, a->val[f], &t0, err, sizeof err) != 0 || t0 == 0) return 0;
    // The last time field set after the first; "0" is none
    for (int i = a->kind->n_fields - 1; i > f; i--) {
        if (a->kind->fields[i].type != F_TIME) continue;
        if (plan_time_ms(p, a->val[i], &t1, err, sizeof err) != 0 || t1 <= t0) continue;
        *from = t0;
        *to = t1;
        return 1;
    }
    return 0;
}

long long model_act_start(const State *state, int act)
{
    const PlanModel *m = &state->model;
    const plan_t *p = &m->plan;
    if (act < 0 || act >= p->n_act) return 0;
    const plan_activity_t *a = &p->act[act];
    int f = first_time_field(a);
    char err[200];
    long long t;
    if (f >= 0 && plan_time_ms(p, a->val[f], &t, err, sizeof err) == 0 && t != 0) return t;
    return m->ext && m->ext[act].valid ? m->ext[act].t0 : 0;
}

int model_add_activity(State *state, int kind, long long t, char *err, int errn)
{
    plan_t *p = &state->model.plan;
    if (p->aos_ms == 0) {
        snprintf(err, (size_t) errn, "choose an uplink pass first");
        return -1;
    }
    int i = plan_add(p, PLAN_KINDS[kind]);
    if (i < 0) {
        snprintf(err, (size_t) errn, "out of memory");
        return -1;
    }
    plan_activity_t *a = &p->act[i];
    int f = first_time_field(a);
    long long t0;
    char e[200];
    if (t != 0 && f >= 0 && plan_time_ms(p, a->val[f], &t0, e, sizeof e) == 0 && t0 != 0) {
        // Move every default time together, so a downlink keeps its window
        char orig[PLAN_MAX_FIELDS][PLAN_VAL_MAX];
        memcpy(orig, a->val, sizeof orig);
        long long delta = (t / 1000 * 1000) - t0;
        model_shift_activity(state, i, orig, delta);
    }
    state->model.dirty = 1;
    return i;
}

void model_delete_activity(State *state, int act)
{
    if (act < 0 || act >= state->model.plan.n_act) return;
    plan_remove(&state->model.plan, act);
    state->model.dirty = 1;
}

int model_duplicate_activity(State *state, int act)
{
    plan_t *p = &state->model.plan;
    if (act < 0 || act >= p->n_act) return -1;
    // plan_add can move p->act: copy the source out first
    plan_activity_t copy = p->act[act];
    int i = plan_add(p, copy.kind);
    if (i < 0) return -1;
    memcpy(p->act[i].val, copy.val, sizeof copy.val);
    char orig[PLAN_MAX_FIELDS][PLAN_VAL_MAX];
    memcpy(orig, copy.val, sizeof orig);
    model_shift_activity(state, i, orig, 5LL * 60 * 1000);
    state->model.dirty = 1;
    return i;
}

int model_snap(State *state, int act, const Candidate *c, char *err, int errn)
{
    plan_t *p = &state->model.plan;
    plan_activity_t *x = &p->act[act];
    if (strcmp(x->kind->name, "mpi_run") != 0) {
        snprintf(err, (size_t) errn, "only an MPI run can be snapped to a region");
        return -1;
    }
    // A run with a length starts at the crossing's entry; with none it
    // covers the crossing and the margin (as mission_planner's snap)
    double mg = 0.0, len = 0.0;
    plan_dur_s(plan_get(x, "margin"), &mg);
    plan_dur_s(plan_get(x, "length"), &len);
    long long mm = llround(mg * 1000.0);
    long long s0 = len > 0.0 ? c->t0 : c->t0 - mm;
    long long s1 = len > 0.0 ? c->t0 + llround(len * 1000.0) : c->t1 + mm;
    char t0[32], t1[32], what[96];
    plan_format_iso(s0, t0, sizeof t0);
    plan_format_iso(s1, t1, sizeof t1);
    orbit_candidate_text(state, c, what, sizeof what);
    if (plan_set(x, "start", t0, err, (size_t) errn) != 0 || plan_set(x, "stop", t1, err, (size_t) errn) != 0
        || plan_set(x, "snapped", what, err, (size_t) errn) != 0)
        return -1;
    state->model.dirty = 1;
    return 0;
}

// ---- derived ----------------------------------------------------------------------

// Re-find each snapped run's crossing or umbra under the current orbit
// (mission_planner's check_snaps)
static void check_snaps(State *state)
{
    PlanModel *m = &state->model;
    Orbit *o = &state->orbit;
    if (o->loaded != 1) return;
    for (int i = 0; i < m->plan.n_act; i++) {
        const plan_activity_t *x = &m->plan.act[i];
        if (strcmp(x->kind->name, "mpi_run") != 0) continue;
        const char *s = plan_get(x, "snapped");
        if (!s[0]) continue;
        char what[16] = "", hemi[4] = "", a0[32] = "", a1[32] = "";
        int region = -2, h = 0;
        if (sscanf(s, "umbra %31s %31s", a0, a1) == 2) region = -1;
        else if (sscanf(s, "%15s %3s %31s %31s", what, hemi, a0, a1) == 4) {
            for (int r = 0; r < MAG_REGION_COUNT; r++)
                if (strcmp(o->regions[r].name, what) == 0) region = r;
            h = hemi[0] == 'N' ? 1 : -1;
        }
        long long t0, t1;
        if (region == -2 || plan_parse_iso_ms(a0, &t0) != 0 || plan_parse_iso_ms(a1, &t1) != 0) continue;
        // Only once the scan has reached it
        if (t0 < o->t0_ms || t1 > o->scanned_ms) continue;
        long long best0 = 0, best1 = 0, bestd = -1;
        if (region >= 0) {
            for (int k = 0; k < o->n_xing; k++) {
                const region_crossing_t *c = &o->xing[k];
                if (c->region != region || c->hemi != h) continue;
                long long d = llabs(jd_to_ms(c->jd0) - t0);
                if (bestd < 0 || d < bestd) {
                    bestd = d;
                    best0 = jd_to_ms(c->jd0);
                    best1 = jd_to_ms(c->jd1);
                }
            }
        } else {
            for (int k = 0; k < o->n_shadow; k++) {
                const shadow_span_t *c = &o->shadow[k];
                if (c->shadow != SHADOW_UMBRA) continue;
                long long d = llabs(jd_to_ms(c->jd0) - t0);
                if (bestd < 0 || d < bestd) {
                    bestd = d;
                    best0 = jd_to_ms(c->jd0);
                    best1 = jd_to_ms(c->jd1);
                }
            }
        }
        if (bestd < 0 || bestd > 600000) {
            plan_findings_add(&m->findings, SEV_WARN, "snap-drift", i, -1, t0,
                              "the %s this run was snapped to is not in the current orbit; snap it again",
                              region < 0 ? "umbra" : what);
        } else if (llabs(best0 - t0) > SNAP_DRIFT_MS || llabs(best1 - t1) > SNAP_DRIFT_MS) {
            plan_findings_add(&m->findings, SEV_WARN, "snap-drift", i, -1, t0,
                              "with the current TLE the %s it was snapped to runs %+.0f s / %+.0f s from then; snap it again",
                              region < 0 ? "umbra" : what, (double) (best0 - t0) / 1000.0, (double) (best1 - t1) / 1000.0);
        }
    }
}

static void text_reset(plan_text_t *t)
{
    t->n = 0;
    if (t->s) t->s[0] = '\0';
}

static void extent_add(Extent *e, long long t0, long long t1)
{
    if (t1 < t0) t1 = t0;
    if (!e->valid) {
        e->t0 = t0;
        e->t1 = t1;
        e->valid = 1;
        return;
    }
    if (t0 < e->t0) e->t0 = t0;
    if (t1 > e->t1) e->t1 = t1;
}

static void compute_extents(State *state, int built)
{
    PlanModel *m = &state->model;
    plan_t *p = &m->plan;
    if (m->ext_cap < p->n_act) {
        int cap = p->n_act + 16;
        Extent *g = realloc(m->ext, (size_t) cap * sizeof *g);
        if (g == NULL) return;
        m->ext = g;
        m->ext_cap = cap;
    }
    if (p->n_act > 0) memset(m->ext, 0, (size_t) p->n_act * sizeof *m->ext);
    if (built) {
        for (int i = 0; i < m->entries.n; i++) {
            const plan_entry_t *e = &m->entries.v[i];
            if (e->row < 0 || e->row >= m->rows.n) continue;
            int a = m->rows.v[e->row].act;
            if (a < 0 || a >= p->n_act) continue;
            // Lines with no @tsexec run on arrival, during the uplink
            long long t = e->tsexec_ms ? e->tsexec_ms : p->aos_ms;
            extent_add(&m->ext[a], t, t);
        }
        // The on-board spans are drawn on their own: one left open (the
        // extended beacon) would stretch its activity across the week
    }
    // Activities that built nothing still sit at their first time
    for (int a = 0; a < p->n_act; a++) {
        if (m->ext[a].valid) continue;
        int f = first_time_field(&p->act[a]);
        long long t;
        char err[200];
        if (f >= 0 && plan_time_ms(p, p->act[a].val[f], &t, err, sizeof err) == 0 && t != 0) extent_add(&m->ext[a], t, t);
    }
}

// An entry's @tssent and place in the agenda, to gather its copies
typedef struct
{
    long long sent;
    int i;
} SentKey;

static int by_sent(const void *a, const void *b)
{
    const SentKey *x = a, *y = b;
    if (x->sent != y->sent) return x->sent < y->sent ? -1 : 1;
    return (x->i > y->i) - (x->i < y->i);
}

static int by_run(const void *a, const void *b)
{
    const Cmd *x = a, *y = b;
    if (x->t != y->t) return x->t < y->t ? -1 : 1;
    return (x->entry > y->entry) - (x->entry < y->entry);
}

// The plan's commands, in run order, merged with the record's: a command
// of the plan that the record already has (an agenda opened from it) is
// the record's row, and keeps its activity
static void merge_record(State *state, int np)
{
    PlanModel *m = &state->model;
    const Record *r = &state->record;
    Cmd *plan = malloc((size_t) (np ? np : 1) * sizeof *plan);
    int *match = malloc((size_t) r->n_cmds * sizeof *match);
    char *taken = calloc((size_t) (np ? np : 1), 1);
    if (plan == NULL || match == NULL || taken == NULL) {
        free(plan);
        free(match);
        free(taken);
        return;
    }
    memcpy(plan, m->cmds, (size_t) np * sizeof *plan);
    for (int i = 0; i < r->n_cmds; i++) match[i] = -1;
    for (int p = 0; p < np; p++) {
        const char *line = m->entries.v[plan[p].entry].line;
        size_t n;
        agenda_find_inline_comment(line, &n);
        int k = record_find(state, line, n);
        if (k >= 0 && match[k] < 0) {
            match[k] = p;
            taken[p] = 1;
        }
    }
    int i = 0, j = 0, o = 0;
    while (i < r->n_cmds || j < np) {
        if (j < np && taken[j]) {
            j++;
            continue;
        }
        if (j >= np || (i < r->n_cmds && r->cmds[i].t <= plan[j].t)) {
            Cmd c = r->cmds[i];
            if (match[i] >= 0) {
                c.entry = plan[match[i]].entry;
                c.act = plan[match[i]].act;
            }
            m->cmds[o++] = c;
            i++;
        } else {
            m->cmds[o++] = plan[j++];
        }
    }
    m->n_cmds = o;
    free(plan);
    free(match);
    free(taken);
    // The record's rows alternate between two tints from one agenda's run
    // to the next, in the order they run
    int band = 0, last = -1;
    for (int k = 0; k < m->n_cmds; k++) {
        Cmd *c = &m->cmds[k];
        if (c->rec < 0) continue;
        int a = r->lines[c->rec].agenda;
        if (last >= 0 && a != last) band ^= 1;
        last = a;
        c->band = band;
    }
}

// Marks each command that is the first, in the order they run, to have
// gone up in its pass: where the departures board's pass buttons stop. A
// pass's stragglers, run after a later pass's commands, are not marked.
static void mark_pass_firsts(State *state)
{
    PlanModel *m = &state->model;
    const Record *r = &state->record;
    // The passes seen so far, by uplink AOS, in order
    long long *seen = malloc((size_t) (r->n_agendas + 1) * sizeof *seen);
    if (seen == NULL) return;
    int n_seen = 0;
    for (int i = 0; i < m->n_cmds; i++) {
        Cmd *c = &m->cmds[i];
        long long aos = c->rec >= 0 ? r->agendas[r->lines[c->rec].agenda].aos_ms : m->plan.aos_ms;
        int lo = 0, hi = n_seen;
        while (lo < hi) {
            int mid = (lo + hi) / 2;
            if (seen[mid] < aos) lo = mid + 1;
            else hi = mid;
        }
        int known = (lo < n_seen && seen[lo] - aos < SAME_PASS_MS) || (lo > 0 && aos - seen[lo - 1] < SAME_PASS_MS);
        c->pass_first = !known;
        if (!known && n_seen <= r->n_agendas) {
            memmove(seen + lo + 1, seen + lo, (size_t) (n_seen - lo) * sizeof *seen);
            seen[lo] = aos;
            n_seen++;
        }
    }
    free(seen);
}

// The commands as they run: the entries gathered by @tssent, ordered by
// when they run, among the record's
static void compute_cmds(State *state, int built)
{
    PlanModel *m = &state->model;
    m->n_cmds = 0;
    int n = built ? m->entries.n : 0;
    int cap = n + state->record.n_cmds;
    if (cap == 0) return;
    if (m->cmds_cap < cap) {
        Cmd *g = realloc(m->cmds, (size_t) cap * sizeof *g);
        if (g == NULL) return;
        m->cmds = g;
        m->cmds_cap = cap;
    }
    SentKey *k = malloc((size_t) (n ? n : 1) * sizeof *k);
    if (k == NULL) return;
    for (int i = 0; i < n; i++) {
        k[i].sent = m->entries.v[i].tssent_ms;
        k[i].i = i;
    }
    qsort(k, (size_t) n, sizeof *k, by_sent);
    for (int i = 0; i < n;) {
        // An @tssent of 0 always runs: each such entry stands alone
        int j = i + 1;
        if (k[i].sent != 0)
            while (j < n && k[j].sent == k[i].sent) j++;
        Cmd c = { 0 };
        c.entry = -1;
        c.rec = -1;
        for (int q = i; q < j; q++) {
            const plan_entry_t *e = &m->entries.v[k[q].i];
            if (e->random_copy) c.randoms++;
            else if (c.entry < 0) c.entry = k[q].i;
        }
        if (c.entry < 0) c.entry = k[i].i;
        c.copies = j - i;
        const plan_entry_t *e = &m->entries.v[c.entry];
        c.t = e->tsexec_ms ? e->tsexec_ms : m->plan.aos_ms;
        c.act = e->row >= 0 && e->row < m->rows.n ? m->rows.v[e->row].act : -1;
        m->cmds[m->n_cmds++] = c;
        i = j;
    }
    free(k);
    qsort(m->cmds, (size_t) m->n_cmds, sizeof *m->cmds, by_run);
    if (state->record.n_cmds > 0) merge_record(state, m->n_cmds);
    mark_pass_firsts(state);
}

// The last ADCS orbit the record sent in an earlier pass than the plan's,
// for the preamble's new_tle: from the agenda of the latest such pass, its
// last orbit line. Unknown (empty) until the record is read.
static void last_orbit(State *state)
{
    const Record *r = &state->record;
    plan_t *p = &state->model.plan;
    p->last_orbit[0] = '\0';
    p->last_orbit_ms = 0;
    long long before = (p->aos_ms ? p->aos_ms : now_ms()) - PLAN_ORBIT_BEFORE_MS;
    long long best_aos = 0;
    for (int i = 0; i < r->n_lines; ++i) {
        const RecLine *l = &r->lines[i];
        if (l->agenda < 0) continue;
        long long aos = r->agendas[l->agenda].aos_ms;
        if (aos <= 0 || aos >= before || aos < best_aos) continue;
        char args[sizeof p->last_orbit];
        if (!plan_orbit_args(l->line, args, sizeof args)) continue;
        snprintf(p->last_orbit, sizeof p->last_orbit, "%s", args);
        p->last_orbit_ms = l->tsexec_ms ? l->tsexec_ms : aos;
        best_aos = aos;
    }
}

void model_recompute(State *state)
{
    PlanModel *m = &state->model;
    m->rows.n = 0;
    m->entries.n = 0;
    m->spans.n = 0;
    plan_findings_clear(&m->findings);
    m->build_err[0] = '\0';
    // The preamble's ADCS orbit from the latest TLE, once it is loaded;
    // until then what an opened agenda carried. An old week's orbit, loaded
    // to look back at the record, leaves the plan's alone.
    if (state->orbit.loaded == 1 && state->orbit.home && state->orbit.sgp4[0])
        snprintf(m->plan.sgp4_params, sizeof m->plan.sgp4_params, "%s", state->orbit.sgp4);
    last_orbit(state);
    char err[256] = "";
    int built = plan_build_rows(&m->plan, &m->rows, err, sizeof err) == 0
                && plan_expand(&m->plan, &m->rows, &m->entries, err, sizeof err) == 0;
    if (!built) {
        snprintf(m->build_err, sizeof m->build_err, "%s", err);
        plan_findings_add(&m->findings, SEV_ERROR, "build", -1, -1, 0, "%s", err);
    } else {
        // Nothing is known of the spacecraft here: no beacon, no queue count
        plan_sim_init_t init;
        plan_sim_init_unknown(&init);
        m->cctx.now_ms = now_ms();
        m->cctx.pending = -1;
        plan_check(&m->plan, &m->rows, &m->entries, &m->cctx, &m->findings);
        long long horizon = state->orbit.loaded != 1 ? 0 : state->orbit.home ? state->orbit.t1_ms : now_ms() + ORBIT_AHEAD_MS;
        plan_simulate(&m->plan, &m->rows, &m->entries, &init, horizon, &m->findings, &m->spans);
        check_snaps(state);
    }
    plan_findings_sort(&m->findings);
    m->worst = plan_findings_count(&m->findings, m->count);
    text_reset(&m->agenda);
    if (built) plan_agenda_render(&m->rows, &m->entries, &m->agenda);
    // Held, as mission_planner holds them: nothing is sent while the plan
    // fails to build, has an error, or has a brick-risk command (which
    // only mission_planner can let through)
    m->hold[0] = '\0';
    if (!built) snprintf(m->hold, sizeof m->hold, "The plan does not build: %s", m->build_err);
    else if (m->count[SEV_ERROR]) snprintf(m->hold, sizeof m->hold, "The checks report %d error(s)", m->count[SEV_ERROR]);
    else if (m->count[SEV_DANGER]) snprintf(m->hold, sizeof m->hold, "It has %d brick-risk command(s), which only mission_planner can let through", m->count[SEV_DANGER]);
    text_reset(&m->file);
    plan_agenda_file_render(&m->plan, built ? &m->rows : NULL, built ? &m->entries : NULL, m->hold[0] ? m->hold : NULL, &m->file);
    compute_extents(state, built);
    compute_cmds(state, built);
    if (m->plan.aos_ms) fmt_local(m->plan.aos_ms, "%Y-%m-%d-T%H%ML", m->name, sizeof m->name);
    else snprintf(m->name, sizeof m->name, "unscheduled");
    m->built_at_ms = now_ms();
    m->dirty = 0;
}
