/*

    Simple Satellite Operations  plan_io.c

    See plan_io.h.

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

#include "plan_io.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static int put(plan_text_t *t, const char *s)
{
    plan_text_t *x = t;
    size_t len = strlen(s);
    if (x->n + len + 1 > x->cap) {
        size_t nc = x->cap ? x->cap : 4096;
        while (nc < x->n + len + 1) nc *= 2;
        char *g = realloc(x->s, nc);
        if (!g) return -1;
        x->s = g;
        x->cap = nc;
    }
    memcpy(x->s + x->n, s, len + 1);
    x->n += len;
    return 0;
}

// "key value\n", one line per line of the value.
static int put_kv(plan_text_t *t, const char *key, const char *value)
{
    const char *s = value;
    do {
        const char *nl = strchr(s, '\n');
        size_t len = nl ? (size_t)(nl - s) : strlen(s);
        char buf[PLAN_VAL_MAX + 64];
        snprintf(buf, sizeof buf, "%s %.*s\n", key, (int) len, s);
        if (put(t, buf) != 0) return -1;
        s = nl ? nl + 1 : NULL;
    } while (s);
    return 0;
}

int plan_write_text(const plan_t *p, plan_text_t *out)
{
    char buf[256], a[32] = "0", l[32] = "0";
    if (p->aos_ms) plan_format_iso(p->aos_ms, a, sizeof a);
    if (p->los_ms) plan_format_iso(p->los_ms, l, sizeof l);
    snprintf(buf, sizeof buf, "format %d\n", PLAN_FORMAT_VERSION);
    if (put(out, buf) != 0 || put_kv(out, "title", p->title) != 0
        || put_kv(out, "uplink_aos", a) != 0 || put_kv(out, "uplink_los", l) != 0
        || put_kv(out, "tssent_policy", p->tss_policy == TSS_POLICY_EXEC ? "exec" : "team") != 0)
        return -1;
    snprintf(buf, sizeof buf, "seed %llu\n", p->seed);
    if (put(out, buf) != 0) return -1;
    for (int i = 0; i < p->n_act; ++i) {
        const plan_activity_t *x = &p->act[i];
        snprintf(buf, sizeof buf, "\n[%s]\n", x->kind->name);
        if (put(out, buf) != 0) return -1;
        for (int f = 0; f < x->kind->n_fields; ++f)
            if (put_kv(out, x->kind->fields[f].key, x->val[f]) != 0) return -1;
    }
    return 0;
}

// An MPI run that gives a stop and no length records until its stop: how
// every run was written before the length (default 30 s) existed.
static void finish_activity(plan_activity_t *a, const int *seen)
{
    if (!a || strcmp(a->kind->name, "mpi_run") != 0) return;
    int stop = plan_field_index(a->kind, "stop"), length = plan_field_index(a->kind, "length");
    char err[64];
    if (stop >= 0 && length >= 0 && seen[stop] && !seen[length])
        plan_set(a, "length", "0", err, sizeof err);
}

int plan_read_text(plan_t *p, const char *text, const char *name, char *err, size_t errn)
{
    const char *s = text;
    int line_no = 0, have_format = 0;
    plan_activity_t *cur = NULL;
    int seen[PLAN_MAX_FIELDS] = {0};
    char line[PLAN_VAL_MAX + 128];

    while (*s) {
        const char *nl = strchr(s, '\n');
        size_t len = nl ? (size_t)(nl - s) : strlen(s);
        line_no++;
        if (len >= sizeof line) {
            snprintf(err, errn, "%s:%d: line too long", name, line_no);
            return -1;
        }
        memcpy(line, s, len);
        line[len] = '\0';
        if (len > 0 && line[len - 1] == '\r') line[--len] = '\0';
        s = nl ? nl + 1 : s + len;

        const char *b = line;
        while (*b == ' ' || *b == '\t') b++;
        if (*b == '\0' || *b == '#') continue;

        if (*b == '[') {
            const char *e = strchr(b, ']');
            if (!e) {
                snprintf(err, errn, "%s:%d: '[' without ']'", name, line_no);
                return -1;
            }
            char kind[64];
            snprintf(kind, sizeof kind, "%.*s", (int)(e - b - 1), b + 1);
            const plan_kind_t *k = plan_kind_find(kind);
            if (!k) {
                snprintf(err, errn, "%s:%d: unknown activity '%s'", name, line_no, kind);
                return -1;
            }
            // Before plan_add, which may move the activities
            finish_activity(cur, seen);
            int i = plan_add(p, k);
            if (i < 0) {
                snprintf(err, errn, "%s:%d: out of memory", name, line_no);
                return -1;
            }
            cur = &p->act[i];
            memset(seen, 0, sizeof seen);
            continue;
        }

        char key[64];
        size_t kl = strcspn(b, " \t");
        if (kl >= sizeof key) {
            snprintf(err, errn, "%s:%d: key too long", name, line_no);
            return -1;
        }
        memcpy(key, b, kl);
        key[kl] = '\0';
        const char *v = b + kl;
        while (*v == ' ' || *v == '\t') v++;

        if (cur == NULL) {
            if (strcmp(key, "format") == 0) {
                if (atoi(v) != PLAN_FORMAT_VERSION) {
                    snprintf(err, errn, "%s:%d: format %s is not one this build reads (%d)",
                             name, line_no, v, PLAN_FORMAT_VERSION);
                    return -1;
                }
                have_format = 1;
            } else if (strcmp(key, "title") == 0) {
                snprintf(p->title, sizeof p->title, "%s", v);
            } else if (strcmp(key, "uplink_aos") == 0 || strcmp(key, "uplink_los") == 0) {
                long long ms = 0;
                if (strcmp(v, "0") != 0 && plan_parse_iso_ms(v, &ms) != 0) {
                    snprintf(err, errn, "%s:%d: %s '%s' is not a UTC time", name, line_no, key, v);
                    return -1;
                }
                if (key[7] == 'a') p->aos_ms = ms;
                else p->los_ms = ms;
            } else if (strcmp(key, "tssent_policy") == 0) {
                if (strcmp(v, "team") == 0) p->tss_policy = TSS_POLICY_TEAM;
                else if (strcmp(v, "exec") == 0) p->tss_policy = TSS_POLICY_EXEC;
                else {
                    snprintf(err, errn, "%s:%d: tssent_policy is team or exec", name, line_no);
                    return -1;
                }
            } else if (strcmp(key, "seed") == 0) {
                p->seed = strtoull(v, NULL, 10);
            } else {
                snprintf(err, errn, "%s:%d: unknown setting '%s'", name, line_no, key);
                return -1;
            }
            continue;
        }

        int f = plan_field_index(cur->kind, key);
        if (f < 0) {
            snprintf(err, errn, "%s:%d: %s has no field '%s'", name, line_no, cur->kind->name, key);
            return -1;
        }
        char val[PLAN_VAL_MAX];
        if (seen[f]) {
            if (cur->kind->fields[f].type != F_TEXT) {
                snprintf(err, errn, "%s:%d: '%s' given twice", name, line_no, key);
                return -1;
            }
            int n = snprintf(val, sizeof val, "%s\n%s", cur->val[f], v);
            if (n < 0 || (size_t) n >= sizeof val) {
                snprintf(err, errn, "%s:%d: '%s' is too long", name, line_no, key);
                return -1;
            }
        } else {
            snprintf(val, sizeof val, "%s", v);
        }
        // The preamble's ADCS orbit was a switch before 2026-12-20: on sent
        // it every pass
        if (strcmp(cur->kind->name, "preamble") == 0 && strcmp(key, "adcs_orbit") == 0
            && (strcmp(val, "1") == 0 || strcmp(val, "0") == 0))
            snprintf(val, sizeof val, "%s", val[0] == '1' ? "always" : "off");
        char e[200];
        if (plan_set(cur, key, val, e, sizeof e) != 0) {
            snprintf(err, errn, "%s:%d: %s", name, line_no, e);
            return -1;
        }
        seen[f] = 1;
    }
    finish_activity(cur, seen);
    if (!have_format) {
        snprintf(err, errn, "%s: no 'format' line; is this a mission_planner plan?", name);
        return -1;
    }
    return 0;
}

char *plan_slurp(const char *path, size_t *len)
{
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    size_t cap = 65536, n = 0;
    char *buf = malloc(cap);
    while (buf) {
        size_t got = fread(buf + n, 1, cap - n - 1, f);
        n += got;
        if (n + 1 < cap) break;
        cap *= 2;
        char *g = realloc(buf, cap);
        if (!g) { free(buf); buf = NULL; break; }
        buf = g;
    }
    fclose(f);
    if (buf) {
        buf[n] = '\0';
        if (len) *len = n;
    }
    return buf;
}

int plan_write_file(const char *path, const plan_text_t *t, char *err, size_t errn)
{
    char tmp[1100];
    snprintf(tmp, sizeof tmp, "%s.tmp%ld", path, (long) getpid());
    FILE *f = fopen(tmp, "w");
    if (!f) {
        snprintf(err, errn, "cannot write %s: %s", tmp, strerror(errno));
        return -1;
    }
    int ok = fwrite(t->s ? t->s : "", 1, t->n, f) == t->n;
    ok = (fclose(f) == 0) && ok;
    if (!ok || rename(tmp, path) != 0) {
        snprintf(err, errn, "cannot write %s: %s", path, strerror(errno));
        unlink(tmp);
        return -1;
    }
    return 0;
}

// Each line of text with tag in front: "tag line", or the tag alone for
// an empty line.
static int put_tagged(plan_text_t *out, const char *text, const char *tag)
{
    const char *s = text;
    while (*s) {
        const char *nl = strchr(s, '\n');
        size_t len = nl ? (size_t)(nl - s) : strlen(s);
        if (put(out, tag) != 0) return -1;
        if (len > 0 && (put(out, " ") != 0 || plan_text_printf(out, "%.*s", (int) len, s) != 0))
            return -1;
        if (put(out, "\n") != 0) return -1;
        s = nl ? nl + 1 : s + len;
    }
    return 0;
}

int plan_agenda_file_render(const plan_t *p, const plan_rows_t *rows, const plan_entries_t *e,
                            const char *hold, plan_text_t *out)
{
    if (hold && plan_text_printf(out,
            "# HELD: simple_sat_ops will send none of these commands. %s.\n"
            "# mission_planner writes them behind '#! ' until the plan passes its checks.\n#\n",
            hold) != 0)
        return -1;
    if (put(out, "# mission_planner plan: the '#:' lines. Open this agenda in mission_planner\n"
                 "# to change the plan; it writes the table and the commands from them.\n") != 0)
        return -1;
    plan_text_t plan = {0};
    int rc = plan_write_text(p, &plan) == 0 && put_tagged(out, plan.s ? plan.s : "", PLAN_AGENDA_TAG) == 0
             && put(out, "\n") == 0 ? 0 : -1;
    plan_text_free(&plan);
    if (rc != 0 || !rows || !e) return rc;

    plan_text_t body = {0};
    if (plan_agenda_render(rows, e, &body) != 0) {
        plan_text_free(&body);
        return -1;
    }
    if (!hold) {
        rc = put(out, body.s);
    } else {
        // Each command behind the held tag; comments and blank lines as they are
        const char *s = body.s;
        while (rc == 0 && *s) {
            const char *nl = strchr(s, '\n');
            size_t len = nl ? (size_t)(nl - s) : strlen(s);
            if (len > 0 && s[0] != '#') rc = put(out, PLAN_HELD_TAG);
            if (rc == 0) rc = plan_text_printf(out, "%.*s\n", (int) len, s);
            s = nl ? nl + 1 : s + len;
        }
    }
    plan_text_free(&body);
    return rc;
}

// One line of text into line (without its '\r\n'); the next line, or NULL
// at the end.
static const char *take_line(const char *s, char *line, size_t n)
{
    if (!*s) return NULL;
    const char *nl = strchr(s, '\n');
    size_t len = nl ? (size_t)(nl - s) : strlen(s);
    size_t keep = len < n ? len : n - 1;
    memcpy(line, s, keep);
    line[keep] = '\0';
    if (keep > 0 && line[keep - 1] == '\r') line[keep - 1] = '\0';
    return nl ? nl + 1 : s + len;
}

// The arguments of the first adcs_set_sgp4_orbit_params among an agenda's
// commands (held or not) into p->sgp4_params; left alone when there is none.
static void sgp4_from_commands(plan_t *p, const char *text)
{
    char line[PLAN_LINE_MAX + 64];
    for (const char *s = text; (s = take_line(s, line, sizeof line)) != NULL;) {
        const char *c = line;
        while (*c == ' ' || *c == '\t') c++;
        if (strncmp(c, PLAN_HELD_TAG, strlen(PLAN_HELD_TAG)) == 0) c += strlen(PLAN_HELD_TAG);
        else if (*c == '#') continue;
        if (plan_orbit_args(c, p->sgp4_params, sizeof p->sgp4_params)) return;
    }
}

int plan_read_agenda(plan_t *p, const char *text, const char *name, char *err, size_t errn)
{
    size_t tag_len = strlen(PLAN_AGENDA_TAG);
    int tagged = 0, older = 0, decided = 0;
    char line[PLAN_VAL_MAX + 128];
    for (const char *s = text; (s = take_line(s, line, sizeof line)) != NULL;) {
        if (strncmp(line, PLAN_AGENDA_TAG, tag_len) == 0) {
            tagged = 1;
            break;
        }
        // An older plan file: its first line that is not blank or a
        // comment gives the format
        const char *b = line;
        while (*b == ' ' || *b == '\t') b++;
        if (!decided && *b && *b != '#') {
            older = strncmp(b, "format", 6) == 0;
            decided = 1;
        }
    }
    if (!tagged) {
        if (older) return plan_read_text(p, text, name, err, errn);
        snprintf(err, errn, "%s has no plan in it (the '#:' lines mission_planner writes); "
                 "import its table instead", name);
        return -1;
    }
    // The tagged lines without their tags, and every other line empty, so
    // the line numbers in errors are the file's
    char *buf = malloc(strlen(text) + 1);
    if (!buf) {
        snprintf(err, errn, "out of memory");
        return -1;
    }
    size_t n = 0;
    for (const char *s = text; *s;) {
        const char *nl = strchr(s, '\n');
        size_t len = nl ? (size_t)(nl - s) : strlen(s);
        if (len >= tag_len && strncmp(s, PLAN_AGENDA_TAG, tag_len) == 0) {
            size_t from = tag_len;
            if (from < len && s[from] == ' ') from++;
            memcpy(buf + n, s + from, len - from);
            n += len - from;
        }
        buf[n++] = '\n';
        s = nl ? nl + 1 : s + len;
    }
    buf[n] = '\0';
    int rc = plan_read_text(p, buf, name, err, errn);
    free(buf);
    if (rc == 0) sgp4_from_commands(p, text);
    return rc;
}

int plan_agenda_matches_plan(const plan_t *p, const char *text)
{
    plan_rows_t rows = {0};
    plan_entries_t ent = {0};
    char e[256];
    int rc = -1;
    if (plan_build_rows(p, &rows, e, sizeof e) == 0 && plan_expand(p, &rows, &ent, e, sizeof e) == 0)
        rc = plan_agenda_commands_match(text, &ent);
    plan_entries_free(&ent);
    plan_rows_free(&rows);
    return rc;
}

int plan_agenda_commands_match(const char *text, const plan_entries_t *e)
{
    size_t held_len = strlen(PLAN_HELD_TAG);
    int i = 0;
    char line[PLAN_LINE_MAX + 64];
    for (const char *s = text; (s = take_line(s, line, sizeof line)) != NULL;) {
        const char *c = line;
        while (*c == ' ' || *c == '\t') c++;
        if (strncmp(c, PLAN_HELD_TAG, held_len) == 0) c += held_len;
        else if (*c == '\0' || *c == '#') continue;
        if (i >= e->n || strcmp(c, e->v[i].line) != 0) return 0;
        i++;
    }
    return i == e->n;
}

int plan_load(plan_t *p, const char *path, char *err, size_t errn)
{
    char *text = plan_slurp(path, NULL);
    if (!text) {
        snprintf(err, errn, "cannot read %s: %s", path, strerror(errno));
        return -1;
    }
    int rc = plan_read_agenda(p, text, path, err, errn);
    free(text);
    return rc;
}
