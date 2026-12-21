#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "raylib.h"

#include "agenda_line.h"
#include "bridge.h"
#include "model.h"
#include "orbit.h"
#include "plan_io.h"
#include "record.h"
#include "timeline.h"

#define RECORD_PATH "/in/record.txt"
#define TLES_PATH "/in/tles.txt"
#define LATEST_PATH "/in/latest.tle"

void record_tick(State *state)
{
    Record *r = &state->record;
    double t = GetTime();
    if (t < r->next_fetch) return;
    r->next_fetch = t + RECORD_FETCH_S;
    js_fetch_text(RECORD_URL, RECORD_PATH, 1);
    js_fetch_text(TLES_URL, TLES_PATH, 2);
}

// FNV-1a
static unsigned long hash_text(const char *s)
{
    unsigned long h = 2166136261u;
    for (; *s; s++) h = (h ^ (unsigned char) *s) * 16777619u;
    return h;
}

static void clear(Record *r)
{
    for (int i = 0; i < r->n_lines; i++) free(r->lines[i].line);
    r->n_lines = 0;
    r->n_agendas = 0;
    r->n_cmds = 0;
}

// "20261220/1134LT/...": the pass's local date and time, as Unix ms
static long long folder_ms(const char *path)
{
    int y, mo, d, h, mi;
    if (sscanf(path, "%4d%2d%2d/%2d%2d", &y, &mo, &d, &h, &mi) != 5) return 0;
    long long local = (days_from_civil(y, mo, d) * 86400 + h * 3600 + mi * 60) * 1000;
    // Mountain time is 6 or 7 h behind; the offset 7 h on is the one that
    // applies, but near a change of the clocks
    return local - (long long) local_offset_s(local + 7 * 3600 * 1000LL) * 1000;
}

static int add_agenda(Record *r, const char *path)
{
    if (r->n_agendas == r->agendas_cap) {
        int cap = r->agendas_cap ? 2 * r->agendas_cap : 256;
        RecAgenda *g = realloc(r->agendas, (size_t) cap * sizeof *g);
        if (g == NULL) return -1;
        r->agendas = g;
        r->agendas_cap = cap;
    }
    RecAgenda *a = &r->agendas[r->n_agendas];
    memset(a, 0, sizeof *a);
    snprintf(a->path, sizeof a->path, "%s", path);
    a->aos_ms = folder_ms(path);
    return r->n_agendas++;
}

static void add_line(Record *r, const char *s, int agenda)
{
    size_t n;
    agenda_find_inline_comment(s, &n);
    while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\t')) n--;
    if (n == 0) return;
    if (r->n_lines == r->lines_cap) {
        int cap = r->lines_cap ? 2 * r->lines_cap : 4096;
        RecLine *g = realloc(r->lines, (size_t) cap * sizeof *g);
        if (g == NULL) return;
        r->lines = g;
        r->lines_cap = cap;
    }
    RecLine *l = &r->lines[r->n_lines];
    memset(l, 0, sizeof *l);
    l->line = malloc(n + 1);
    if (l->line == NULL) return;
    memcpy(l->line, s, n);
    l->line[n] = '\0';
    agenda_parse_directive_ms(l->line, "@tssent=", &l->tssent_ms);
    agenda_parse_directive_ms(l->line, "@tsexec=", &l->tsexec_ms);
    l->agenda = agenda;
    r->n_lines++;
}

static void parse(Record *r, const char *text)
{
    char buf[1024];
    int agenda = -1;
    const char *p = text;
    while (*p) {
        const char *e = strchr(p, '\n');
        size_t n = e ? (size_t) (e - p) : strlen(p);
        if (n >= sizeof buf) n = sizeof buf - 1;
        memcpy(buf, p, n);
        buf[n] = '\0';
        p = e ? e + 1 : p + strlen(p);
        int y, mo, d, h, mi, s;
        if (strncmp(buf, "#= ", 3) == 0) {
            agenda = add_agenda(r, buf + 3);
        } else if (agenda < 0) {
            continue;
        } else if (sscanf(buf, "# Uplink pass AOS: %d-%d-%d %d:%d:%d", &y, &mo, &d, &h, &mi, &s) == 6) {
            r->agendas[agenda].aos_ms = (days_from_civil(y, mo, d) * 86400 + h * 3600 + mi * 60 + s) * 1000;
        } else if (strncmp(buf, "# Summary:", 10) == 0) {
            const char *v = buf + 10;
            while (*v == ' ') v++;
            snprintf(r->agendas[agenda].summary, sizeof r->agendas[agenda].summary, "%s", v);
        } else if (buf[0] != '#') {
            add_line(r, buf, agenda);
        }
    }
}

// qsort has no context: the record being sorted
static const Record *g_rec;

static int line_order(const void *a, const void *b)
{
    int x = *(const int *) a, y = *(const int *) b;
    int c = strcmp(g_rec->lines[x].line, g_rec->lines[y].line);
    return c ? c : (x > y) - (x < y);
}

static int run_order(const void *a, const void *b)
{
    const Cmd *x = a, *y = b;
    if (x->t != y->t) return x->t < y->t ? -1 : 1;
    return (x->rec > y->rec) - (x->rec < y->rec);
}

static int cmd_text_order(const void *a, const void *b)
{
    int x = *(const int *) a, y = *(const int *) b;
    int c = strcmp(g_rec->lines[g_rec->cmds[x].rec].line, g_rec->lines[g_rec->cmds[y].rec].line);
    return c ? c : (x > y) - (x < y);
}

// The lines gathered into commands: the same text sent again (a copy, or
// the same line in a later agenda) is the same command, but for an
// @tssent of 0, which always runs
static void gather(Record *r)
{
    int n = r->n_lines;
    r->n_cmds = 0;
    if (n == 0) return;
    int *k = malloc((size_t) n * sizeof *k);
    Cmd *c = realloc(r->cmds, (size_t) n * sizeof *c);
    int *bt = realloc(r->by_text, (size_t) n * sizeof *bt);
    if (c) r->cmds = c;
    if (bt) r->by_text = bt;
    if (k == NULL || c == NULL || bt == NULL) {
        free(k);
        return;
    }
    for (int i = 0; i < n; i++) k[i] = i;
    g_rec = r;
    qsort(k, (size_t) n, sizeof *k, line_order);
    for (int i = 0; i < n;) {
        const RecLine *l = &r->lines[k[i]];
        int j = i + 1;
        if (l->tssent_ms != 0)
            while (j < n && strcmp(r->lines[k[j]].line, l->line) == 0) j++;
        Cmd m = { 0 };
        m.entry = -1;
        m.act = -1;
        // The first that sent it; the copies are in the order they were sent
        m.rec = k[i];
        m.copies = j - i;
        m.agendas = 1;
        for (int q = i + 1; q < j; q++)
            if (r->lines[k[q]].agenda != r->lines[k[q - 1]].agenda) m.agendas++;
        m.t = l->tsexec_ms ? l->tsexec_ms : r->agendas[l->agenda].aos_ms;
        r->cmds[r->n_cmds++] = m;
        i = j;
    }
    free(k);
    qsort(r->cmds, (size_t) r->n_cmds, sizeof *r->cmds, run_order);
    for (int i = 0; i < r->n_cmds; i++) r->by_text[i] = i;
    qsort(r->by_text, (size_t) r->n_cmds, sizeof *r->by_text, cmd_text_order);
}

void record_loaded(State *state, int kind, const char *path)
{
    Record *r = &state->record;
    char *text = plan_slurp(path, NULL);
    if (text == NULL) return;
    if (kind == 2) {
        free(r->tles);
        r->tles = text;
        return;
    }
    unsigned long h = hash_text(text);
    if (h == r->hash && r->n_lines > 0) {
        free(text);
        return;
    }
    r->hash = h;
    clear(r);
    parse(r, text);
    free(text);
    gather(r);
    state->model.dirty = 1;
}

int record_find(const State *state, const char *s, size_t n)
{
    const Record *r = &state->record;
    int lo = 0, hi = r->n_cmds - 1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        const char *l = r->lines[r->cmds[r->by_text[mid]].rec].line;
        int c = strncmp(s, l, n);
        if (c == 0 && l[n] != '\0') c = -1;
        if (c == 0) return r->by_text[mid];
        if (c < 0) hi = mid - 1;
        else lo = mid + 1;
    }
    return -1;
}

void record_home(State *state)
{
    Orbit *o = &state->orbit;
    if (o->loaded != 1 || o->home) return;
    char *text = plan_slurp(LATEST_PATH, NULL);
    if (text == NULL) return;
    orbit_load_tle(state, text, now_ms());
    free(text);
    state->model.dirty = 1;
}

void record_goto(State *state, long long t)
{
    Orbit *o = &state->orbit;
    long long now = now_ms();
    int this_week = t >= now - ORBIT_BEFORE_MS && t <= now + ORBIT_AHEAD_MS;
    if (o->loaded == 1 && this_week) {
        record_home(state);
    } else if (o->loaded == 1 && (t < o->t0_ms || t > o->t1_ms)) {
        char *latest = state->record.tles ? NULL : plan_slurp(LATEST_PATH, NULL);
        const char *text = state->record.tles ? state->record.tles : latest;
        if (text) orbit_load_near(state, text, t);
        free(latest);
        // Without an old set to use, this week's again
        if (o->loaded != 1) {
            char *home = plan_slurp(LATEST_PATH, NULL);
            if (home) orbit_load_tle(state, home, now);
            free(home);
        }
        state->model.dirty = 1;
    }
    // The timeline keeps its zoom, with t a fifth of the way in
    double span = state->tl.goal_t1 - state->tl.goal_t0;
    timeline_goto(state, (double) t - span * 0.2, (double) t + span * 0.8);
}
