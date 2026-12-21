/*

    Simple Satellite Operations  plan.c

    See plan.h. The activity kinds themselves are in plan_kinds.c.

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

// timegm is outside the C99 standard set on glibc.
#define _GNU_SOURCE

#include "plan.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

// An Interval row longer than this is a typo, not a plan.
#define PLAN_MAX_INTERVAL_ENTRIES 20000

// ---- kinds ------------------------------------------------------------------

const plan_kind_t *plan_kind_find(const char *name)
{
    for (int i = 0; i < PLAN_KIND_COUNT; ++i)
        if (strcmp(PLAN_KINDS[i]->name, name) == 0) return PLAN_KINDS[i];
    return NULL;
}

int plan_field_index(const plan_kind_t *k, const char *key)
{
    for (int i = 0; i < k->n_fields; ++i)
        if (strcmp(k->fields[i].key, key) == 0) return i;
    return -1;
}

// ---- plan -------------------------------------------------------------------

void plan_init(plan_t *p)
{
    memset(p, 0, sizeof *p);
    p->tss_policy = TSS_POLICY_TEAM;
    p->seed = 1;
}

void plan_free(plan_t *p)
{
    free(p->act);
    p->act = NULL;
    p->n_act = p->cap_act = 0;
}

int plan_add(plan_t *p, const plan_kind_t *kind)
{
    if (p->n_act == p->cap_act) {
        int nc = p->cap_act ? 2 * p->cap_act : 16;
        plan_activity_t *g = realloc(p->act, (size_t) nc * sizeof *g);
        if (!g) return -1;
        p->act = g;
        p->cap_act = nc;
    }
    plan_activity_t *a = &p->act[p->n_act];
    memset(a, 0, sizeof *a);
    a->kind = kind;
    for (int i = 0; i < kind->n_fields && i < PLAN_MAX_FIELDS; ++i)
        snprintf(a->val[i], sizeof a->val[i], "%s", kind->fields[i].def ? kind->fields[i].def : "");
    return p->n_act++;
}

void plan_remove(plan_t *p, int index)
{
    if (index < 0 || index >= p->n_act) return;
    memmove(&p->act[index], &p->act[index + 1],
            (size_t)(p->n_act - index - 1) * sizeof p->act[0]);
    p->n_act--;
}

const char *plan_get(const plan_activity_t *a, const char *key)
{
    int i = plan_field_index(a->kind, key);
    return i < 0 ? "" : a->val[i];
}

int plan_set(plan_activity_t *a, const char *key, const char *value, char *err, size_t errn)
{
    int i = plan_field_index(a->kind, key);
    if (i < 0) {
        snprintf(err, errn, "%s has no field '%s'", a->kind->name, key);
        return -1;
    }
    if (plan_field_check(NULL, &a->kind->fields[i], value, err, errn) != 0) return -1;
    if (strlen(value) >= sizeof a->val[i]) {
        snprintf(err, errn, "%s is longer than %zu characters", key, sizeof a->val[i] - 1);
        return -1;
    }
    snprintf(a->val[i], sizeof a->val[i], "%s", value);
    return 0;
}

// ---- values -----------------------------------------------------------------

int plan_parse_iso_ms(const char *text, long long *ms)
{
    int y, mo, d, h, mi, s;
    char sep = 0, tail[4] = {0};
    int n = sscanf(text, "%d-%d-%d%c%d:%d:%d%3s", &y, &mo, &d, &sep, &h, &mi, &s, tail);
    if (n < 7 || (sep != 'T' && sep != ' ')) return -1;
    if (n == 8 && strcmp(tail, "Z") != 0) return -1;
    if (mo < 1 || mo > 12 || d < 1 || d > 31 || h < 0 || h > 23 || mi < 0 || mi > 59
        || s < 0 || s > 60)
        return -1;
    struct tm tm = {0};
    tm.tm_year = y - 1900;
    tm.tm_mon = mo - 1;
    tm.tm_mday = d;
    tm.tm_hour = h;
    tm.tm_min = mi;
    tm.tm_sec = s;
    *ms = (long long) timegm(&tm) * 1000LL;
    return 0;
}

void plan_format_iso(long long ms, char *out, size_t n)
{
    time_t t = (time_t)(ms / 1000);
    struct tm tm;
    gmtime_r(&t, &tm);
    strftime(out, n, "%Y-%m-%dT%H:%M:%SZ", &tm);
}

// ---- the ADCS orbit -----------------------------------------------------------

int plan_orbit_args(const char *line, char *out, size_t n)
{
    static const char NAME[] = "+adcs_set_sgp4_orbit_params(";
    const char *a = strstr(line, NAME);
    if (a == NULL) return 0;
    a += sizeof NAME - 1;
    const char *z = strchr(a, ')');
    if (z == NULL || (size_t)(z - a) >= n) return 0;
    snprintf(out, n, "%.*s", (int)(z - a), a);
    return 1;
}

int plan_orbit_epoch_ms(const char *args, long long *ms)
{
    const char *c = strrchr(args, ',');
    if (c == NULL) return -1;
    char *end;
    double e = strtod(c + 1, &end);
    if (end == c + 1 || e < 1.0 || e >= 100000.0) return -1;
    int yy = (int)(e / 1000.0);
    double doy = e - yy * 1000.0;
    if (doy < 1.0 || doy >= 367.0) return -1;
    // The TLE's two-digit year: 57-99 is the 1900s
    struct tm tm = {0};
    tm.tm_year = (yy < 57 ? 2000 + yy : 1900 + yy) - 1900;
    tm.tm_mday = 1;
    *ms = (long long) timegm(&tm) * 1000LL + llround((doy - 1.0) * 86400000.0);
    return 0;
}

int plan_orbit_due(const plan_t *p, const plan_activity_t *preamble)
{
    const char *mode = plan_get(preamble, "adcs_orbit");
    if (p->sgp4_params[0] == '\0' || strcmp(mode, "off") == 0) return 0;
    if (strcmp(mode, "always") == 0 || p->last_orbit[0] == '\0') return 1;
    long long now, last;
    if (plan_orbit_epoch_ms(p->sgp4_params, &now) != 0
        || plan_orbit_epoch_ms(p->last_orbit, &last) != 0)
        return 1;
    return now - last >= PLAN_ORBIT_NEWER_MS;
}

int plan_dur_s(const char *text, double *s)
{
    // "90", "2m", "1.5h", or parts with units run together: "1h30m",
    // "17m30s". A bare number stands alone.
    const char *p = text;
    double total = 0.0;
    int parts = 0, bare = 0;
    while (*p == ' ') p++;
    while (*p) {
        char *end = NULL;
        double v = strtod(p, &end);
        if (end == p || !isfinite(v) || bare) return -1;
        while (*end == ' ') end++;
        double mult = 1.0;
        if (*end == 's') { mult = 1.0; end++; }
        else if (*end == 'm') { mult = 60.0; end++; }
        else if (*end == 'h') { mult = 3600.0; end++; }
        else bare = 1;
        if (bare && parts > 0) return -1;
        total += v * mult;
        parts++;
        p = end;
        while (*p == ' ') p++;
    }
    if (parts == 0) return -1;
    *s = total;
    return 0;
}

// "aos", "los", "aos+90s", "los-2m". Returns 0 and fills base (0 aos,
// 1 los) and the offset, or -1.
static int parse_relative(const char *text, int *base, double *off_s)
{
    if (strncmp(text, "aos", 3) == 0) *base = 0;
    else if (strncmp(text, "los", 3) == 0) *base = 1;
    else return -1;
    const char *r = text + 3;
    *off_s = 0.0;
    if (*r == '\0') return 0;
    if (*r != '+' && *r != '-') return -1;
    double v;
    if (plan_dur_s(r + 1, &v) != 0) return -1;
    *off_s = *r == '-' ? -v : v;
    return 0;
}

int plan_time_ms(const plan_t *p, const char *text, long long *ms, char *err, size_t errn)
{
    if (strcmp(text, "0") == 0) {
        *ms = 0;
        return 0;
    }
    if (plan_parse_iso_ms(text, ms) == 0) return 0;
    int base;
    double off;
    if (parse_relative(text, &base, &off) == 0) {
        long long b = p == NULL ? 0 : (base == 0 ? p->aos_ms : p->los_ms);
        if (p != NULL && b == 0) {
            snprintf(err, errn, "'%s' is relative to the uplink pass, and none is chosen", text);
            return -1;
        }
        *ms = b + (long long) llround(off * 1000.0);
        return 0;
    }
    snprintf(err, errn, "'%s' is not a time (YYYY-MM-DDTHH:MM:SSZ, 0, aos+N, los+N)", text);
    return -1;
}

int plan_field_check(const plan_t *p, const plan_field_t *f, const char *v,
                     char *err, size_t errn)
{
    char *end = NULL;
    double x = 0.0;
    switch (f->type) {
        case F_TIME: {
            long long ms;
            return plan_time_ms(p, v, &ms, err, errn);
        }
        case F_INT:
            x = (double) strtol(v, &end, 10);
            if (end == v || *end != '\0') {
                snprintf(err, errn, "%s: '%s' is not a whole number", f->key, v);
                return -1;
            }
            break;
        case F_NUM:
            x = strtod(v, &end);
            if (end == v || *end != '\0' || !isfinite(x)) {
                snprintf(err, errn, "%s: '%s' is not a number", f->key, v);
                return -1;
            }
            break;
        case F_DUR:
            if (plan_dur_s(v, &x) != 0) {
                snprintf(err, errn, "%s: '%s' is not a duration (30s, 2m, 1h)", f->key, v);
                return -1;
            }
            break;
        case F_ENUM:
            for (int i = 0; f->names && f->names[i]; ++i)
                if (strcmp(f->names[i], v) == 0) return 0;
            snprintf(err, errn, "%s: '%s' is not one of the choices", f->key, v);
            return -1;
        case F_BOOL:
            if (strcmp(v, "0") == 0 || strcmp(v, "1") == 0) return 0;
            snprintf(err, errn, "%s: '%s' should be 0 or 1", f->key, v);
            return -1;
        case F_TEXT:
            return 0;
    }
    if (f->lo <= f->hi && (x < f->lo || x > f->hi)) {
        snprintf(err, errn, "%s: %s is outside %g..%g", f->key, v, f->lo, f->hi);
        return -1;
    }
    return 0;
}

// ---- rows -------------------------------------------------------------------

int plan_rows_push(plan_rows_t *r, const plan_row_t *row)
{
    if (r->n == r->cap) {
        int nc = r->cap ? 2 * r->cap : 64;
        plan_row_t *g = realloc(r->v, (size_t) nc * sizeof *g);
        if (!g) return -1;
        r->v = g;
        r->cap = nc;
    }
    r->v[r->n++] = *row;
    return 0;
}

void plan_rows_free(plan_rows_t *r)
{
    free(r->v);
    r->v = NULL;
    r->n = r->cap = 0;
}

void plan_entries_free(plan_entries_t *e)
{
    free(e->v);
    e->v = NULL;
    e->n = e->cap = 0;
}

int plan_build_rows(const plan_t *p, plan_rows_t *out, char *err, size_t errn)
{
    out->n = 0;
    for (int i = 0; i < p->n_act; ++i) {
        const plan_activity_t *a = &p->act[i];
        char e[256] = "";
        if (a->kind->build(p, a, i, out, e, sizeof e) != 0) {
            snprintf(err, errn, "activity %d (%s): %s", i + 1, a->kind->name, e);
            return -1;
        }
    }
    return 0;
}

// ---- expansion --------------------------------------------------------------

void plan_format_line(const char *cmd, long long tssent_ms, long long tsexec_ms,
                      const char *resp_fname, char *out, size_t n)
{
    // The team tool strips the command and any closing '!' before adding
    // the tags.
    while (*cmd == ' ' || *cmd == '\t') cmd++;
    size_t len = strlen(cmd);
    while (len > 0 && (cmd[len - 1] == ' ' || cmd[len - 1] == '\t' || cmd[len - 1] == '!'))
        len--;
    if (resp_fname && resp_fname[0])
        snprintf(out, n, "%.*s@tssent=%lld@tsexec=%lld@resp_fname=%s!",
                 (int) len, cmd, tssent_ms, tsexec_ms, resp_fname);
    else
        snprintf(out, n, "%.*s@tssent=%lld@tsexec=%lld!", (int) len, cmd, tssent_ms, tsexec_ms);
}

typedef struct {
    plan_entry_t e;
    long long key;
    long seq;
} keyed_t;

static int by_key(const void *a, const void *b)
{
    const keyed_t *x = a, *y = b;
    if (x->key != y->key) return (x->key > y->key) - (x->key < y->key);
    return (x->seq > y->seq) - (x->seq < y->seq);
}

static int entries_push(plan_entries_t *e, const plan_entry_t *x)
{
    if (e->n == e->cap) {
        int nc = e->cap ? 2 * e->cap : 256;
        plan_entry_t *g = realloc(e->v, (size_t) nc * sizeof *g);
        if (!g) return -1;
        e->v = g;
        e->cap = nc;
    }
    e->v[e->n++] = *x;
    return 0;
}

static int keyed_push(keyed_t **v, int *n, int *cap, const keyed_t *x)
{
    if (*n == *cap) {
        int nc = *cap ? 2 * *cap : 256;
        keyed_t *g = realloc(*v, (size_t) nc * sizeof *g);
        if (!g) return -1;
        *v = g;
        *cap = nc;
    }
    (*v)[(*n)++] = *x;
    return 0;
}

// xorshift64*: small, and the same sequence on every platform.
static unsigned long long rng_next(unsigned long long *s)
{
    unsigned long long x = *s;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *s = x;
    return x * 0x2545F4914F6CDD1DULL;
}

int plan_expand(const plan_t *p, const plan_rows_t *rows, plan_entries_t *out,
                char *err, size_t errn)
{
    out->n = 0;
    keyed_t *sorted = NULL, *random = NULL;
    int ns = 0, cs = 0, nr = 0, cr = 0;
    long seq = 0;
    long long counter = p->aos_ms;
    int rc = -1;

    for (int i = 0; i < rows->n; ++i) {
        const plan_row_t *r = &rows->v[i];
        int team_auto = r->tss == TSS_AUTO && p->tss_policy == TSS_POLICY_TEAM;
        if (team_auto && p->aos_ms == 0) {
            snprintf(err, errn, "row %d: the team @tssent counts from the uplink AOS; "
                     "choose the uplink pass", i + 1);
            goto done;
        }
        keyed_t k = {0};
        k.e.row = i;
        if (r->mode == ROW_SINGLE) {
            long long ts = 0;
            if (r->tss == TSS_EXPLICIT) ts = r->tssent_ms;
            else if (team_auto) ts = (counter += 1000);
            else if (r->tss == TSS_AUTO) ts = r->exec_ms;
            k.e.tssent_ms = ts;
            k.e.tsexec_ms = r->exec_ms;
            k.key = ts;
            plan_format_line(r->cmd, ts, r->exec_ms, r->resp_fname, k.e.line, sizeof k.e.line);
            for (int c = 0; c < r->repeat; ++c) {
                k.seq = seq++;
                if (keyed_push(&sorted, &ns, &cs, &k) != 0) goto oom;
            }
            k.e.random_copy = 1;
            for (int c = 0; c < r->random; ++c)
                if (keyed_push(&random, &nr, &cr, &k) != 0) goto oom;
        } else {
            if (r->interval_s <= 0) {
                snprintf(err, errn, "row %d: an Interval row needs a positive interval", i + 1);
                goto done;
            }
            if (r->exec_ms <= 0 || r->end_ms < r->exec_ms) {
                snprintf(err, errn, "row %d: an Interval row needs a start time and an end "
                         "no earlier than it", i + 1);
                goto done;
            }
            long long step = (long long) r->interval_s * 1000LL;
            if ((r->end_ms - r->exec_ms) / step + 1 > PLAN_MAX_INTERVAL_ENTRIES) {
                snprintf(err, errn, "row %d: the Interval row expands to more than %d entries",
                         i + 1, PLAN_MAX_INTERVAL_ENTRIES);
                goto done;
            }
            if (team_auto) counter += 1000;
            long kth = 0;
            for (long long t = r->exec_ms; t <= r->end_ms; t += step, ++kth) {
                long long ts = 0;
                if (r->tss == TSS_EXPLICIT) ts = r->tssent_ms + kth * step;
                else if (team_auto) { ts = counter; counter += 1000; }
                else if (r->tss == TSS_AUTO) ts = t;
                k.e.tssent_ms = ts;
                k.e.tsexec_ms = t;
                k.key = t;
                k.seq = seq++;
                plan_format_line(r->cmd, ts, t, r->resp_fname, k.e.line, sizeof k.e.line);
                if (keyed_push(&sorted, &ns, &cs, &k) != 0) goto oom;
            }
        }
    }

    if (ns > 0) qsort(sorted, (size_t) ns, sizeof *sorted, by_key);
    for (int i = 0; i < ns; ++i)
        if (entries_push(out, &sorted[i].e) != 0) goto oom;
    unsigned long long s = p->seed ? p->seed : 0x9E3779B97F4A7C15ULL;
    for (int i = 0; i < nr; ++i) {
        int pos = (int)(rng_next(&s) % (unsigned long long)(out->n + 1));
        if (entries_push(out, &random[i].e) != 0) goto oom;
        memmove(&out->v[pos + 1], &out->v[pos], (size_t)(out->n - 1 - pos) * sizeof out->v[0]);
        out->v[pos] = random[i].e;
    }
    rc = 0;
    goto done;

oom:
    snprintf(err, errn, "out of memory");
done:
    free(sorted);
    free(random);
    return rc;
}
