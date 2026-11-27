/*

    Simple Satellite Operations  plan_summary_selftest.c

    The review picture (src/plan/plan_summary.c), read back through its
    PNG header: the failures it reports, the telecommand column's 96-
    character cap (wider below it, wrapped above it), one line per
    finding up to 20 and then "and N more", and the same picture for the
    same plan. Skips the drawing tests on a machine with none of the
    monospace fonts it looks for.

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
#include "plan_check.h"
#include "plan_summary.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static char g_png[512];

// The width and height in a PNG's IHDR; -1 when the file is not a PNG.
static int png_size(const char *path, int *w, int *h)
{
    static const unsigned char SIG[8] = { 0x89, 'P', 'N', 'G', 0x0d, 0x0a, 0x1a, 0x0a };
    unsigned char b[24];
    FILE *f = fopen(path, "rb");
    if (!f) return -1;
    size_t n = fread(b, 1, sizeof b, f);
    fclose(f);
    if (n != sizeof b || memcmp(b, SIG, 8) != 0 || memcmp(b + 12, "IHDR", 4) != 0) return -1;
    *w = (b[16] << 24) | (b[17] << 16) | (b[18] << 8) | b[19];
    *h = (b[20] << 24) | (b[21] << 16) | (b[22] << 8) | b[23];
    return 0;
}

// A plan of one Telecommand whose sheet cell ("CTS1+...!") is cell_len
// characters long, with no commas or spaces for the wrap to break at.
static void one_command(plan_t *p, int cell_len)
{
    plan_init(p);
    if (plan_parse_iso_ms("2026-12-01T05:00:00Z", &p->aos_ms) != 0
        || plan_parse_iso_ms("2026-12-01T05:10:00Z", &p->los_ms) != 0)
        BAIL("bad times");
    char cmd[PLAN_CMD_MAX], err[256];
    // "CTS1+hello(" + A... + ")" and the sheet's "!"
    int fill = cell_len - (int) strlen("CTS1+hello()!");
    if (fill < 1 || fill >= PLAN_CMD_MAX - 16) BAIL("cell length %d", cell_len);
    snprintf(cmd, sizeof cmd, "CTS1+hello(%.*s)", fill,
             "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA"
             "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA"
             "AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA");
    int i = plan_add(p, plan_kind_find("raw"));
    if (i < 0 || plan_set(&p->act[i], "at", "los+60s", err, sizeof err) != 0
        || plan_set(&p->act[i], "cmd", cmd, err, sizeof err) != 0
        || plan_set(&p->act[i], "random", "0", err, sizeof err) != 0)
        BAIL("raw activity: %s", err);
}

// Draw p with nfind findings; its size, or -1 when the drawing fails.
static int draw(const plan_t *p, int nfind, const char *font, int *w, int *h)
{
    plan_rows_t rows = {0};
    plan_entries_t e = {0};
    plan_findings_t f = {0};
    char err[256];
    if (plan_build_rows(p, &rows, err, sizeof err) != 0
        || plan_expand(p, &rows, &e, err, sizeof err) != 0)
        BAIL("plan: %s", err);
    for (int i = 0; i < nfind; ++i)
        plan_findings_add(&f, SEV_WARN, "test", -1, -1, 0, "finding %d", i);
    plan_summary_info_t info = {0};
    info.queued_before = -1;
    int rc = plan_summary_png(p, &rows, &e, &f, &info, font, g_png, err, sizeof err);
    if (rc == 0) rc = png_size(g_png, w, h);
    plan_findings_free(&f);
    plan_entries_free(&e);
    plan_rows_free(&rows);
    return rc;
}

static long file_bytes(const char *path, unsigned char **out)
{
    FILE *f = fopen(path, "rb");
    if (!f) return -1;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    *out = malloc((size_t) n);
    if (!*out || fread(*out, 1, (size_t) n, f) != (size_t) n) n = -1;
    fclose(f);
    return n;
}

int main(void)
{
    const char *tmp = getenv("TMPDIR");
    snprintf(g_png, sizeof g_png, "%s/plan_summary_selftest_%ld.png", tmp ? tmp : "/tmp",
             (long) getpid());
    plan_t p;
    one_command(&p, 40);
    plan_rows_t rows = {0};
    plan_entries_t e = {0};
    plan_findings_t f = {0};
    char err[256] = "";
    if (plan_build_rows(&p, &rows, err, sizeof err) != 0
        || plan_expand(&p, &rows, &e, err, sizeof err) != 0)
        BAIL("plan: %s", err);
    plan_summary_info_t info = {0};

    // ---- failures it reports
    tap_ok(plan_summary_png(&p, &rows, &e, &f, &info, NULL, g_png, err, sizeof err) == -1
           && strstr(err, "--font=") != NULL, "no font: refused, naming --font");
    err[0] = '\0';
    tap_ok(plan_summary_png(&p, &rows, &e, &f, &info, "/nonexistent/x.ttf", g_png, err,
                            sizeof err) == -1 && strstr(err, "cannot read the font") != NULL,
           "a missing font file: refused");
    plan_entries_free(&e);
    plan_rows_free(&rows);
    plan_free(&p);

    const char *font = plan_summary_font();
    if (!font) {
        tap_ok(1, "# SKIP no monospace font on this machine");
        return tap_done();
    }

    // ---- the telecommand column: as wide as its text up to 96 characters,
    // then wrapped onto more lines at the same width
    int w95, h95, w96, h96, w97, h97;
    one_command(&p, 95);
    if (draw(&p, 0, font, &w95, &h95) != 0) BAIL("drawing the 95-character plan");
    plan_free(&p);
    one_command(&p, 96);
    if (draw(&p, 0, font, &w96, &h96) != 0) BAIL("drawing the 96-character plan");
    plan_free(&p);
    one_command(&p, 97);
    if (draw(&p, 0, font, &w97, &h97) != 0) BAIL("drawing the 97-character plan");
    plan_free(&p);
    tap_okf(w96 > w95 && h96 == h95, "a 96-character telecommand widens the sheet (%d > %d), "
            "on one line", w96, w95);
    tap_okf(w97 == w96 && h97 > h96, "a 97-character one wraps: same width (%d), taller "
            "(%d > %d)", w97, h97, h96);

    // ---- one line per finding, then "and N more" past 20
    int w, h0, h3, h6, h20, h25;
    one_command(&p, 40);
    if (draw(&p, 0, font, &w, &h0) != 0 || draw(&p, 3, font, &w, &h3) != 0
        || draw(&p, 6, font, &w, &h6) != 0 || draw(&p, 20, font, &w, &h20) != 0
        || draw(&p, 25, font, &w, &h25) != 0)
        BAIL("drawing with findings");
    int line = (h6 - h3) / 3;
    tap_okf(h3 > h0 && line > 0 && h6 - h3 == 3 * line,
            "each finding adds one line (%d px)", line);
    tap_okf(h20 - h6 == 14 * line, "twenty findings, twenty lines");
    tap_okf(h25 - h20 == line, "past twenty, one 'and N more' line (%d px)", h25 - h20);

    // ---- the same plan draws the same picture
    unsigned char *a = NULL, *b = NULL;
    if (draw(&p, 3, font, &w, &h3) != 0) BAIL("drawing");
    long na = file_bytes(g_png, &a);
    if (draw(&p, 3, font, &w, &h3) != 0) BAIL("drawing");
    long nb = file_bytes(g_png, &b);
    tap_ok(na > 0 && na == nb && memcmp(a, b, (size_t) na) == 0, "drawn twice, the same bytes");
    free(a);
    free(b);
    plan_free(&p);
    unlink(g_png);
    return tap_done();
}
