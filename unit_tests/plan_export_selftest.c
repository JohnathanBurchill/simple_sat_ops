/*

    Simple Satellite Operations  unit_tests/plan_export_selftest.c

    The planner's agenda layout against three agendas the CalgaryToSpace
    team flew (unit_tests/fixtures/agendas, copied from
    Operations/Agendas): their tables were printed by polars from the
    team's spreadsheet tool, and their bodies by that tool's expansion,
    so both are oracles this code does not share.

    For each: the table read back and printed again must be the original,
    byte for byte; the rows expanded must give the original body's lines,
    the same number of times each; and once the Random copies are set
    aside, the rest must appear in the body in the order the team's tool
    sorts them (singles by @tssent, interval entries by @tsexec).

    The plan kept in its agenda: the '#:' lines read back as the plan
    written, the team's table and body after them unchanged, held
    commands invisible to the linter simple_sat_ops sends by, and a
    command changed by hand noticed.

    Also: the team's template CSV read in (its rows carry two
    known faults the import keeps for the checks to find), the CSV written
    back out and read again, the agenda filename in Edmonton time, and
    the same seed giving the same file.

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

#include "plan.h"
#include "plan_export.h"
#include "plan_io.h"
#include "tcmd_lint.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#ifndef FIXTURE_DIR
#error "FIXTURE_DIR must point at unit_tests/fixtures"
#endif

// The text with every '\r' removed.
static char *strip_cr(const char *s)
{
    char *o = malloc(strlen(s) + 1);
    char *q = o;
    for (; *s; ++s)
        if (*s != '\r') *q++ = *s;
    *q = '\0';
    return o;
}

// The lines starting "#", newline-terminated, as one string.
static char *header_of(const char *text)
{
    char *o = calloc(1, strlen(text) + 1);
    size_t n = 0;
    const char *s = text;
    while (*s) {
        const char *e = strchr(s, '\n');
        size_t len = e ? (size_t)(e - s + 1) : strlen(s);
        if (s[0] == '#') {
            memcpy(o + n, s, len);
            n += len;
        }
        s += len;
    }
    o[n] = '\0';
    return o;
}

// The body: non-empty lines that are not comments.
static int body_lines(const char *text, char ***out)
{
    int n = 0, cap = 64;
    char **v = malloc((size_t) cap * sizeof *v);
    const char *s = text;
    while (*s) {
        const char *e = strchr(s, '\n');
        size_t len = e ? (size_t)(e - s) : strlen(s);
        if (len > 0 && s[0] != '#') {
            if (n == cap) {
                cap *= 2;
                v = realloc(v, (size_t) cap * sizeof *v);
            }
            v[n] = malloc(len + 1);
            memcpy(v[n], s, len);
            v[n][len] = '\0';
            n++;
        }
        s += len + (e ? 1 : 0);
    }
    *out = v;
    return n;
}

static int cmp_str(const void *a, const void *b)
{
    return strcmp(*(char *const *) a, *(char *const *) b);
}

static int count_line(char **v, int n, const char *needle)
{
    int c = 0;
    for (int i = 0; i < n; ++i)
        if (strstr(v[i], needle)) c++;
    return c;
}

typedef struct {
    const char *file;
    int rows;
    int body;
    const char *needle;
    int needle_count;
} fixture_t;

// Lines of text that are neither blank nor a whole-line comment: what
// simple_sat_ops would send
static int sendable_lines(const char *text)
{
    int n = 0;
    for (const char *s = text; *s;) {
        const char *nl = strchr(s, '\n');
        size_t len = nl ? (size_t)(nl - s) : strlen(s);
        if (len > 0 && s[0] != '#') n++;
        s = nl ? nl + 1 : s + len;
    }
    return n;
}

// The start of the last sendable or held command line in text
static char *last_command(char *text)
{
    char *last = NULL;
    for (char *s = text; *s;) {
        char *nl = strchr(s, '\n');
        size_t len = nl ? (size_t)(nl - s) : strlen(s);
        if (len > 0 && (s[0] != '#' || strncmp(s, PLAN_HELD_TAG, 3) == 0)) last = s;
        s = nl ? nl + 1 : s + len;
    }
    return last;
}

// The plan kept in its agenda's '#:' lines
static void check_agenda_file(const plan_t *p, const plan_rows_t *rows, const plan_entries_t *ent,
                              const char *file)
{
    char err[512] = "";
    plan_text_t live = {0}, plain = {0}, pt = {0}, pt2 = {0};
    plan_agenda_file_render(p, rows, ent, NULL, &live);
    plan_agenda_render(rows, ent, &plain);
    tap_okf(live.n > plain.n && strcmp(live.s + live.n - plain.n, plain.s) == 0,
            "%s: the agenda file ends in the team's table and body, unchanged", file);
    tap_okf(sendable_lines(live.s) == ent->n,
            "%s: every line before them is a comment (%d sendable lines, %d commands)", file,
            sendable_lines(live.s), ent->n);

    plan_t q;
    plan_init(&q);
    int rd = plan_read_agenda(&q, live.s, file, err, sizeof err);
    plan_write_text(p, &pt);
    plan_write_text(&q, &pt2);
    tap_okf(rd == 0 && pt2.s && strcmp(pt.s, pt2.s) == 0,
            "%s: the plan read back from the agenda is the plan written (%s)", file, err);
    tap_okf(plan_agenda_commands_match(live.s, ent) == 1, "%s: its commands are the plan's", file);

    plan_text_t held = {0};
    plan_agenda_file_render(p, rows, ent, "The checks report 1 error(s)", &held);
    tap_okf(sendable_lines(held.s) == 0, "%s: held, nothing in it can be sent", file);
    tap_okf(plan_agenda_commands_match(held.s, ent) == 1,
            "%s: held, its commands are still the plan's", file);
    tap_okf(strstr(held.s, "The checks report 1 error(s)") != NULL, "%s: held, it says why", file);

    // A command changed by hand, and one removed
    char *edited = strdup(live.s);
    char *c = last_command(edited);
    c[5] = c[5] == 'X' ? 'Y' : 'X';
    tap_okf(plan_agenda_commands_match(edited, ent) == 0, "%s: a command changed by hand is noticed",
            file);
    c = last_command(edited);
    *c = '\0';
    tap_okf(plan_agenda_commands_match(edited, ent) == 0, "%s: a command removed is noticed", file);
    free(edited);

    plan_text_free(&live);
    plan_text_free(&plain);
    plan_text_free(&held);
    plan_text_free(&pt);
    plan_text_free(&pt2);
    plan_free(&q);
}

// Held commands against the linter simple_sat_ops sends by: a command it
// rejects is an error in the agenda as written, and nothing once held
static int lint_text(const char *text)
{
    const char *dir = getenv("TMPDIR");
    char path[1024];
    snprintf(path, sizeof path, "%s/plan_export_selftest_XXXXXX", dir && dir[0] ? dir : "/tmp");
    int fd = mkstemp(path);
    if (fd < 0) BAIL("cannot make a file in %s", path);
    FILE *f = fdopen(fd, "w");
    fputs(text, f);
    fclose(f);
    FILE *devnull = fopen("/dev/null", "w");
    int errors = tcmd_lint_file(path, devnull, NULL, NULL);
    fclose(devnull);
    unlink(path);
    return errors;
}

static void check_held_lint(void)
{
    plan_t p;
    plan_init(&p);
    plan_parse_iso_ms("2026-12-01T05:00:00Z", &p.aos_ms);
    plan_parse_iso_ms("2026-12-01T05:10:00Z", &p.los_ms);
    char err[256] = "";
    int i = plan_add(&p, plan_kind_find("raw"));
    plan_set(&p.act[i], "at", "los+60s", err, sizeof err);
    plan_set(&p.act[i], "cmd", "CTS1+no_such_command()", err, sizeof err);
    plan_rows_t rows = {0};
    plan_entries_t ent = {0};
    plan_build_rows(&p, &rows, err, sizeof err);
    plan_expand(&p, &rows, &ent, err, sizeof err);
    plan_text_t live = {0}, held = {0};
    plan_agenda_file_render(&p, &rows, &ent, NULL, &live);
    plan_agenda_file_render(&p, &rows, &ent, "The checks report 1 error(s)", &held);
    int e_live = lint_text(live.s), e_held = lint_text(held.s);
    tap_okf(e_live > 0 && e_held == 0,
            "an unknown command: an error to simple_sat_ops' linter, and nothing once held "
            "(%d, %d)", e_live, e_held);
    plan_text_free(&live);
    plan_text_free(&held);
    plan_entries_free(&ent);
    plan_rows_free(&rows);
    plan_free(&p);
}

// What plan_read_agenda takes and refuses
static void check_read_agenda(void)
{
    char err[512] = "";
    plan_t p;
    plan_init(&p);
    // A plan file from before the plan moved into the agenda
    int rc = plan_read_agenda(&p, "format 1\ntitle old\n\n[preamble]\n", "old.plan", err, sizeof err);
    tap_okf(rc == 0 && p.n_act == 1 && strcmp(p.title, "old") == 0, "an older plan file reads (%s)",
            err);
    plan_free(&p);

    // An agenda the team's tool wrote has no plan in it
    char path[1024];
    snprintf(path, sizeof path, "%s/agendas/2026-09-16T1136L_agenda.txt", FIXTURE_DIR);
    char *text = plan_slurp(path, NULL);
    if (!text) BAIL("cannot read %s", path);
    plan_init(&p);
    err[0] = '\0';
    rc = plan_read_agenda(&p, text, "team", err, sizeof err);
    tap_okf(rc == -1 && strstr(err, "no plan"), "the team's agenda: no plan in it (%s)", err);
    plan_free(&p);
    free(text);

    // A fault in a '#:' line is reported at the file's line
    plan_init(&p);
    err[0] = '\0';
    rc = plan_read_agenda(&p, "# a\n# b\n#: format 1\n\n#: [nonsense]\n", "f", err, sizeof err);
    tap_okf(rc == -1 && strstr(err, "f:5:"), "a bad '#:' line is reported at its line (%s)", err);
    plan_free(&p);
}

static void check_agenda(const fixture_t *fx)
{
    char path[1024];
    snprintf(path, sizeof path, "%s/agendas/%s", FIXTURE_DIR, fx->file);
    char *raw = plan_slurp(path, NULL);
    if (!raw) BAIL("cannot read %s", path);
    char *text = strip_cr(raw);
    free(raw);

    plan_t p;
    plan_init(&p);
    p.seed = 7;
    long long anchor = 0;
    tap_okf(plan_agenda_anchor(text, &anchor) == 0, "%s: an anchor time in the body", fx->file);
    char err[512] = "";
    int nrows = plan_import_table(&p, text, anchor, err, sizeof err);
    tap_okf(nrows == fx->rows, "%s: %d table rows read (got %d %s)", fx->file, fx->rows, nrows, err);

    plan_rows_t rows = {0};
    plan_entries_t ent = {0};
    int ok = plan_build_rows(&p, &rows, err, sizeof err) == 0;
    tap_okf(ok, "%s: rows build (%s)", fx->file, err);
    ok = ok && plan_expand(&p, &rows, &ent, err, sizeof err) == 0;
    tap_okf(ok, "%s: rows expand (%s)", fx->file, err);

    // ---- the table, byte for byte
    plan_text_t table = {0};
    plan_table_render(&rows, &table);
    char *want = header_of(text);
    int same = table.s && strcmp(table.s, want) == 0;
    tap_okf(same, "%s: the table prints back byte for byte", fx->file);
    if (!same && table.s) {
        const char *a = table.s, *b = want;
        int line = 1;
        while (*a && *a == *b) { if (*a == '\n') line++; a++; b++; }
        tap_diag("first difference on table line %d", line);
        tap_diag("  got:  %.120s", a - 20 > table.s ? a - 20 : table.s);
        tap_diag("  want: %.120s", b - 20 > want ? b - 20 : want);
    }

    // ---- the body as a multiset
    char **orig = NULL;
    int norig = body_lines(text, &orig);
    tap_okf(norig == fx->body && ent.n == fx->body, "%s: %d body lines (file %d, expanded %d)",
            fx->file, fx->body, norig, ent.n);
    char **mine = malloc((size_t)(ent.n ? ent.n : 1) * sizeof *mine);
    for (int i = 0; i < ent.n; ++i) mine[i] = ent.v[i].line;
    qsort(mine, (size_t) ent.n, sizeof *mine, cmp_str);
    char **o2 = malloc((size_t)(norig ? norig : 1) * sizeof *o2);
    memcpy(o2, orig, (size_t) norig * sizeof *o2);
    qsort(o2, (size_t) norig, sizeof *o2, cmp_str);
    int multiset = norig == ent.n;
    for (int i = 0; multiset && i < norig; ++i)
        if (strcmp(o2[i], mine[i]) != 0) {
            multiset = 0;
            tap_diag("first mismatch: got  %s", mine[i]);
            tap_diag("                want %s", o2[i]);
        }
    tap_okf(multiset, "%s: the same lines, each as often", fx->file);
    tap_okf(count_line(orig, norig, fx->needle) == fx->needle_count
            && count_line(mine, ent.n, fx->needle) == fx->needle_count,
            "%s: %d copies of %s", fx->file, fx->needle_count, fx->needle);

    // ---- the order: the scheduled copies are a subsequence of the body
    int pos = 0, in_order = 1;
    for (int i = 0; i < ent.n && in_order; ++i) {
        if (ent.v[i].random_copy) continue;
        while (pos < norig && strcmp(orig[pos], ent.v[i].line) != 0) pos++;
        if (pos == norig) {
            in_order = 0;
            tap_diag("out of order at %s", ent.v[i].line);
        }
        pos++;
    }
    tap_okf(in_order, "%s: scheduled copies appear in the team tool's order", fx->file);

    // ---- the same seed, the same file; the plan file round trip
    plan_text_t a1 = {0}, a2 = {0};
    plan_agenda_render(&rows, &ent, &a1);
    plan_entries_t ent2 = {0};
    plan_expand(&p, &rows, &ent2, err, sizeof err);
    plan_agenda_render(&rows, &ent2, &a2);
    tap_okf(a1.s && a2.s && strcmp(a1.s, a2.s) == 0, "%s: the same seed writes the same agenda",
            fx->file);

    plan_text_t pt = {0}, pt2 = {0};
    plan_write_text(&p, &pt);
    plan_t q;
    plan_init(&q);
    int rd = plan_read_text(&q, pt.s, "roundtrip", err, sizeof err);
    plan_write_text(&q, &pt2);
    tap_okf(rd == 0 && strcmp(pt.s, pt2.s) == 0, "%s: plan file write, read, write is identical (%s)",
            fx->file, rd == 0 ? "" : err);

    check_agenda_file(&p, &rows, &ent, fx->file);

    plan_text_free(&pt);
    plan_text_free(&pt2);
    plan_free(&q);
    plan_text_free(&a1);
    plan_text_free(&a2);
    plan_entries_free(&ent2);
    for (int i = 0; i < norig; ++i) free(orig[i]);
    free(orig);
    free(o2);
    free(mine);
    free(want);
    plan_text_free(&table);
    plan_entries_free(&ent);
    plan_rows_free(&rows);
    plan_free(&p);
    free(text);
}

static void check_template_csv(void)
{
    char path[1024];
    snprintf(path, sizeof path, "%s/agendas/agenda_spreadsheet_template_example.csv", FIXTURE_DIR);
    char *text = plan_slurp(path, NULL);
    if (!text) BAIL("cannot read %s", path);
    plan_t p;
    plan_init(&p);
    char err[512] = "";
    int n = plan_import_csv(&p, text, err, sizeof err);
    tap_okf(n == 12, "template CSV: 12 rows (got %d %s)", n, err);
    long long want_aos = 0;
    plan_parse_iso_ms("2026-10-25T17:10:00Z", &want_aos);
    tap_okf(p.aos_ms == want_aos, "template CSV: Start UTC becomes the uplink AOS");
    tap_okf(strcmp(p.title, "Example Operator - downlink MPI data and take pictures") == 0,
            "template CSV: Notes becomes the title");

    plan_rows_t rows = {0};
    plan_entries_t ent = {0};
    plan_build_rows(&p, &rows, err, sizeof err);
    // Row 3 lacks its '!', row 4 ends in a stray ';': kept as written
    tap_okf(rows.n == 12 && strcmp(rows.v[3].cmd,
            "CTS1+config_set_int_var(STM32_system_reset_interval_sec,2592000);") == 0,
            "template CSV: a stray ';' is kept for the checks to find");
    // The 19:01-0:50 interval crosses midnight
    long long d0 = 0, d1 = 0;
    plan_parse_iso_ms("2026-10-25T19:01:00Z", &d0);
    plan_parse_iso_ms("2026-10-26T00:50:00Z", &d1);
    tap_okf(rows.v[7].exec_ms == d0 && rows.v[7].end_ms == d1,
            "template CSV: an interval to 0:50 ends the next day");
    // 0:54:03 is after midnight too
    long long t2 = 0;
    plan_parse_iso_ms("2026-10-26T00:54:03Z", &t2);
    tap_okf(rows.v[8].exec_ms == t2, "template CSV: 0:54:03 is the next morning");

    // Team @tssent: AOS + 1 s per single row and per interval entry. Row
    // 0 is a single run on arrival: tssent AOS+1 s, tsexec 0.
    plan_expand(&p, &rows, &ent, err, sizeof err);
    char want[256];
    snprintf(want, sizeof want,
             "CTS1+config_set_int_var(TCMD_require_unique_tssent,1)@tssent=%lld@tsexec=0!",
             want_aos + 1000);
    int found = 0;
    for (int i = 0; i < ent.n; ++i)
        if (strcmp(ent.v[i].line, want) == 0) found++;
    tap_okf(found == 6, "template CSV: unique-tssent line at AOS+1 s, 1 + 5 copies (got %d)", found);

    // The counter further on, derived by hand from the rules in the
    // team's cts1_spreadsheet_to_agenda.py (CTS-SAT-1-Ground-Station
    // main, 2026-11-27) -- "state.tssent += 1 s" before every row and
    // after every Interval entry -- since its polars dependency was not
    // installed to run it. Rows 0-5 are singles (AOS+1..6 s); row 6, the
    // 18:41-19:00 interval every 2 min, starts at AOS+7 s and has ten
    // entries (AOS+7..16 s); row 7 then starts at AOS+18 s.
    long long t1841 = 0, t1859 = 0;
    plan_parse_iso_ms("2026-10-25T18:41:00Z", &t1841);
    plan_parse_iso_ms("2026-10-25T18:59:00Z", &t1859);
    const char *photo = "CTS1+exec_blob_from_fs(blobs/bulk_downlink_start_v2.blob,0,"
                        "camera/2026-10-25173606z.img;0;0)";
    char w1[512], w2[512], w3[512];
    snprintf(w1, sizeof w1, "%s@tssent=%lld@tsexec=%lld!", photo, want_aos + 7000, t1841);
    snprintf(w2, sizeof w2, "%s@tssent=%lld@tsexec=%lld!", photo, want_aos + 16000, t1859);
    snprintf(w3, sizeof w3, "CTS1+exec_blob_from_fs(blobs/bulk_downlink_start_v2.blob,0,"
             "mpi_data/2026-10-22_165500Z.mpi;0;280800)@tssent=%lld@tsexec=%lld!",
             want_aos + 18000, d0);
    int f1 = 0, f2 = 0, f3 = 0, n_photo = 0;
    for (int i = 0; i < ent.n; ++i) {
        f1 += strcmp(ent.v[i].line, w1) == 0;
        f2 += strcmp(ent.v[i].line, w2) == 0;
        f3 += strcmp(ent.v[i].line, w3) == 0;
        n_photo += strncmp(ent.v[i].line, photo, strlen(photo)) == 0;
    }
    tap_okf(f1 == 1 && f2 == 1 && n_photo == 10,
            "template CSV: the photo downlink runs AOS+7..16 s, ten entries (got %d)", n_photo);
    tap_okf(f3 == 1, "template CSV: the next interval starts at AOS+18 s");
    // Interval entries come after the singles that run before them, in
    // @tsexec order: the team tool sorts them by @tsexec, singles by @tssent
    int last_scheduled = -1, sorted = 1;
    long long prev = -1;
    for (int i = 0; i < ent.n; ++i) {
        if (ent.v[i].random_copy) continue;
        const plan_row_t *r = &rows.v[ent.v[i].row];
        if (r->mode != ROW_INTERVAL) { last_scheduled = i; continue; }
        if (ent.v[i].tsexec_ms < prev) sorted = 0;
        prev = ent.v[i].tsexec_ms;
    }
    tap_okf(sorted && last_scheduled >= 0, "template CSV: interval entries in @tsexec order");

    // The written CSV reads back to the same rows
    plan_text_t csv = {0};
    plan_csv_render(&p, &rows, &csv);
    plan_t q;
    plan_init(&q);
    int n2 = plan_import_csv(&q, csv.s, err, sizeof err);
    plan_rows_t rows2 = {0};
    plan_build_rows(&q, &rows2, err, sizeof err);
    int same = n2 == 12 && q.aos_ms == p.aos_ms && rows2.n == rows.n;
    for (int i = 0; same && i < rows.n; ++i) {
        const plan_row_t *a = &rows.v[i], *b = &rows2.v[i];
        same = a->mode == b->mode && a->exec_ms == b->exec_ms && a->end_ms == b->end_ms
            && a->interval_s == b->interval_s && strcmp(a->cmd, b->cmd) == 0
            && a->repeat == b->repeat && a->random == b->random && strcmp(a->notes, b->notes) == 0;
        if (!same) tap_diag("row %d differs after the CSV round trip", i);
    }
    tap_okf(same, "template CSV: written and read again gives the same rows");

    plan_rows_free(&rows2);
    plan_free(&q);
    plan_text_free(&csv);
    plan_entries_free(&ent);
    plan_rows_free(&rows);
    plan_free(&p);
    free(text);
}

static void check_filename(void)
{
    // A POSIX rule rather than America/Edmonton: the tz database's
    // Edmonton changes between releases (newer ones hold UTC-6 all year
    // from 2026-11-01), and the point here is that the name is local
    // time, not which release the test machine has.
    setenv("TZ", "MST7MDT,M3.2.0,M11.1.0", 1);
    tzset();
    long long ms = 0;
    char name[64];
    // Daylight time (UTC-6) in September
    plan_parse_iso_ms("2026-09-17T05:41:12Z", &ms);
    plan_agenda_filename(ms, name, sizeof name);
    tap_okf(strcmp(name, "2026-09-16-T2341L_agenda.txt") == 0, "filename in MDT: %s", name);
    // Standard time (UTC-7) under that rule in November
    plan_parse_iso_ms("2026-11-28T05:41:12Z", &ms);
    plan_agenda_filename(ms, name, sizeof name);
    tap_okf(strcmp(name, "2026-11-27-T2241L_agenda.txt") == 0, "filename in MST: %s", name);
}

static int count_of(const char *s, const char *what)
{
    int n = 0;
    for (const char *p = s; (p = strstr(p, what)) != NULL; p += strlen(what)) n++;
    return n;
}

// The block that pastes into the team's tab: its box title by local time,
// the Start / End / Notes rows, the heading row, one row per plan row and
// a closing row, with markup in the text escaped; and the same as
// tab-separated text.
static void check_sheet_block(void)
{
    // UTC-6 all year, as Edmonton keeps from 2026-11-01
    setenv("TZ", "EDM6", 1);
    tzset();
    plan_t p;
    plan_init(&p);
    char err[256];
    plan_parse_iso_ms("2026-11-29T17:17:00Z", &p.aos_ms);
    plan_parse_iso_ms("2026-11-29T17:30:00Z", &p.los_ms);
    snprintf(p.title, sizeof p.title, "John - MPI <STEVE> & beacon");
    int i = plan_add(&p, plan_kind_find("raw"));
    plan_set(&p.act[i], "at", "2026-11-29T17:40:06Z", err, sizeof err);
    plan_set(&p.act[i], "cmd", "CTS1+mpi_disable_active_mode()", err, sizeof err);
    plan_set(&p.act[i], "notes", "two\nlines", err, sizeof err);
    i = plan_add(&p, plan_kind_find("raw"));
    plan_set(&p.act[i], "mode", "interval", err, sizeof err);
    plan_set(&p.act[i], "at", "2026-11-29T18:00:00Z", err, sizeof err);
    plan_set(&p.act[i], "end", "2026-11-29T18:10:00Z", err, sizeof err);
    plan_set(&p.act[i], "every", "2m", err, sizeof err);
    plan_set(&p.act[i], "cmd", "CTS1+exec_blob_from_fs(blobs/x.blob,0,a)", err, sizeof err);
    plan_rows_t rows = {0};
    if (plan_build_rows(&p, &rows, err, sizeof err) != 0) BAIL("%s", err);

    plan_text_t h = {0};
    tap_okf(plan_sheet_html(&p, &rows, &h) == 0, "the sheet block renders as HTML");
    const char *s = h.s ? h.s : "";
    tap_okf(strstr(s, ">Overpass - Noon</td>") != NULL, "an 11:17 local pass is 'Overpass - Noon'");
    tap_okf(strstr(s, ">Start UTC</td>") && strstr(s, ">2026-11-29 17:17:00</td>")
            && strstr(s, ">End UTC</td>") && strstr(s, ">2026-11-29 17:30:00</td>"),
            "Start UTC and End UTC rows");
    tap_okf(strstr(s, ">John - MPI &lt;STEVE&gt; &amp; beacon</td>") != NULL,
            "the title in Notes, its markup escaped");
    tap_okf(strstr(s, ">two<br>lines</td>") != NULL, "a note's line break is a <br>");
    tap_okf(strstr(s, ">CTS1+mpi_disable_active_mode()!</td>") != NULL
            && strstr(s, ">2 min</td>") && strstr(s, ">18:10:00</td>"),
            "the rows' cells as the CSV writes them");
    // Title, three labelled rows, the heading, two rows, the closing row
    tap_okf(count_of(s, "<tr>") == 8, "eight table rows (%d)", count_of(s, "<tr>"));
    tap_okf(count_of(s, "border-left:2px solid #000000") == 7
            && count_of(s, "border-right:2px solid #000000") == 7,
            "a heavy frame down both sides of every row below the title");
    tap_okf(count_of(s, "border-bottom:2px solid #000000") == 2 * PLAN_SHEET_COLS,
            "heavy lines under the heading and along the bottom");
    tap_okf(count_of(s, "background-color:#c9daf8") == 3 + PLAN_SHEET_COLS,
            "the labels and the heading on blue");
    // Notes wrap in their cells instead of running on past the frame:
    // the Start / End / Notes values and each row's TCMD Notes
    tap_okf(count_of(s, "white-space:normal;word-wrap:break-word;wrap-strategy:4") == 3 + rows.n,
            "the notes wrap inside the frame (%d cells)",
            count_of(s, "white-space:normal;word-wrap:break-word;wrap-strategy:4"));
    plan_text_free(&h);

    plan_text_t t = {0};
    tap_okf(plan_sheet_tsv(&p, &rows, &t) == 0, "the sheet block renders as text");
    int lines = 0, tabs_ok = 1;
    for (const char *a = t.s; a && *a;) {
        const char *nl = strchr(a, '\n');
        size_t len = nl ? (size_t)(nl - a) : strlen(a);
        int tabs = 0;
        for (size_t k = 0; k < len; ++k) tabs += a[k] == '\t';
        // The title alone, the labelled rows two cells, the rest nine
        int want = lines == 0 ? 0 : lines <= 3 ? 1 : PLAN_SHEET_COLS - 1;
        if (tabs != want) tabs_ok = 0;
        lines++;
        a = nl ? nl + 1 : a + len;
    }
    tap_okf(lines == 7 && tabs_ok, "seven text lines, each with its cells (%d)", lines);
    tap_okf(t.s && strstr(t.s, "two lines") != NULL, "a note's line break is a space in the text");
    plan_text_free(&t);

    // The box by the local hour of the AOS: 06:00 to 17:59 is Noon
    static const struct { const char *aos; const char *want; } BOX[] = {
        { "2026-11-29T06:36:00Z", "Overpass - Midnight" },
        { "2026-11-29T12:00:00Z", "Overpass - Noon" },
        { "2026-11-29T11:59:00Z", "Overpass - Midnight" },
        { "2026-11-29T23:59:00Z", "Overpass - Noon" },
        { "2026-11-30T00:00:00Z", "Overpass - Midnight" },
    };
    for (size_t k = 0; k < sizeof BOX / sizeof BOX[0]; ++k) {
        char box[64];
        plan_parse_iso_ms(BOX[k].aos, &p.aos_ms);
        plan_sheet_title(&p, box, sizeof box);
        tap_okf(strcmp(box, BOX[k].want) == 0, "AOS %s: %s (got %s)", BOX[k].aos, BOX[k].want, box);
    }
    plan_rows_free(&rows);
    plan_free(&p);
}

// The lines of s: each one's width in UTF-8 characters, the widest
// returned; and s without its spaces and line breaks, into bare
static int widest_line(const char *s, char *bare, size_t bn)
{
    int widest = 0, w = 0;
    size_t b = 0;
    for (const char *p = s;; ++p) {
        if (*p == '\n' || *p == '\0') {
            if (w > widest) widest = w;
            w = 0;
            if (*p == '\0') break;
            continue;
        }
        if (((unsigned char) *p & 0xC0) != 0x80) w++;
        if (*p != ' ' && b + 1 < bn) bare[b++] = *p;
    }
    bare[b] = '\0';
    return widest;
}

// Notes wrapped to a monospaced cell never pass its edge, keep every
// character, and break at spaces where a word fits
static void check_text_wrap(void)
{
    char out[256];
    plan_text_wrap("Prevent double execution of commands", 20, out, sizeof out);
    tap_okf(strcmp(out, "Prevent double\nexecution of\ncommands") == 0,
            "words wrap at spaces: %s", out);
    plan_text_wrap("abcdefghijklmnopqrstuvwxyz", 10, out, sizeof out);
    tap_okf(strcmp(out, "abcdefghij\nklmnopqrst\nuvwxyz") == 0, "a long word is split: %s", out);
    plan_text_wrap("two\nlines", 36, out, sizeof out);
    tap_okf(strcmp(out, "two\nlines") == 0, "line breaks are kept");
    // "Pitch -60deg" with a real minus and degree sign: 13 bytes, 10 wide
    plan_text_wrap("Pitch \xE2\x88\x92" "60\xC2\xB0 hold", 10, out, sizeof out);
    tap_okf(strcmp(out, "Pitch \xE2\x88\x92" "60\xC2\xB0\nhold") == 0,
            "UTF-8 characters count once: 13 bytes fit 10 columns");

    static const char *const NOTES[] = {
        "Switch OBC clock to the higher accuracy HSE",
        "Take picture over North Darfur, Sudan",
        "Indefinite initial Y-Momentum control (which transitions naturally into Mode 4)",
        "Check uplink status of extended beacon v6",
        "MEMS + EKF full-attitude estimation (prep for full control in next pass)",
        "  leading and   doubled  spaces ",
        "blobs/extended_beacon_v6.blob,1944,003443f2d404a3fb0403000a40ea0360101841eb",
    };
    int ok = 1;
    for (size_t i = 0; i < sizeof NOTES / sizeof NOTES[0]; ++i) {
        char want[256];
        widest_line(NOTES[i], want, sizeof want);
        for (int cols = 4; cols <= 40; ++cols) {
            char bare[256];
            plan_text_wrap(NOTES[i], cols, out, sizeof out);
            int widest = widest_line(out, bare, sizeof bare);
            if (widest > cols || strcmp(bare, want) != 0) {
                ok = 0;
                tap_diag("%d columns: widest %d, '%s'", cols, widest, out);
            }
        }
    }
    tap_okf(ok, "the team's notes at 4-40 columns: no line wider, no character lost");
    plan_text_wrap("Prevent double execution of commands", 20, out, 12);
    tap_okf(strlen(out) < 12, "a short buffer is filled and terminated: '%s'", out);
}

// An agenda carries the ADCS orbit parameters it was saved with, so the
// plan read from it writes the same commands until a TLE is loaded
static void check_sgp4_round_trip(void)
{
    static const char SGP4[] =
        "97.3828,0.0007644,227.6668,171.3515,0.00021335,15.23826190,188.7856,26332.46764043";
    plan_t p;
    plan_init(&p);
    char err[256];
    plan_parse_iso_ms("2026-11-29T17:17:00Z", &p.aos_ms);
    plan_parse_iso_ms("2026-11-29T17:30:00Z", &p.los_ms);
    snprintf(p.sgp4_params, sizeof p.sgp4_params, "%s", SGP4);
    plan_add(&p, plan_kind_find("preamble"));
    plan_set(&p.act[0], "adcs_orbit", "always", err, sizeof err);
    plan_rows_t rows = {0};
    plan_entries_t ent = {0};
    plan_text_t file = {0};
    if (plan_build_rows(&p, &rows, err, sizeof err) != 0
        || plan_expand(&p, &rows, &ent, err, sizeof err) != 0
        || plan_agenda_file_render(&p, &rows, &ent, NULL, &file) != 0)
        BAIL("%s", err);

    plan_t q;
    plan_init(&q);
    int rc = plan_read_agenda(&q, file.s, "saved", err, sizeof err);
    tap_okf(rc == 0 && strcmp(q.sgp4_params, SGP4) == 0,
            "the orbit parameters come back from the saved commands (%s)", q.sgp4_params);
    tap_okf(plan_agenda_matches_plan(&q, file.s) == 1, "... so the plan writes the same commands");
    // A newer TLE changes the orbit step, which the comparison sees
    snprintf(q.sgp4_params, sizeof q.sgp4_params, "%s",
             "97.3830,0.0007650,228.6000,170.0000,0.00021000,15.23830000,190.0000,26333.50000000");
    tap_okf(plan_agenda_matches_plan(&q, file.s) == 0, "... and different parameters do not");
    plan_free(&q);
    plan_text_free(&file);
    plan_entries_free(&ent);
    plan_rows_free(&rows);
    plan_free(&p);
}

int main(void)
{
    check_sheet_block();
    check_text_wrap();
    check_sgp4_round_trip();
    const fixture_t fx[] = {
        { "08-27-26T0001_agenda.txt", 10, 128,
          "config_set_int_var(TCMD_require_unique_tssent,1)", 10 },
        { "2026-09-16T1136L_agenda.txt", 27, 148, "mpi_disable_active_mode()", 12 },
        { "2026-09-30-T0122LT_agenda.txt", 18, 137, "exec_blob_from_fs(blobs/get_file_map", 35 },
    };
    for (size_t i = 0; i < sizeof fx / sizeof fx[0]; ++i) check_agenda(&fx[i]);
    check_template_csv();
    check_filename();
    check_held_lint();
    check_read_agenda();
    return tap_done();
}
