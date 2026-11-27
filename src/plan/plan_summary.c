/*

    Simple Satellite Operations  plan_summary.c

    See plan_summary.h. The picture is laid out on a monospace grid (every
    character one font advance wide), so the columns line up the way the
    team's spreadsheet does. A long telecommand or note wraps inside its
    cell, preferring a break after a space, comma or semicolon.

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

// localtime_r is outside the C99 standard set on glibc.
#define _GNU_SOURCE

#include "plan_summary.h"

#include "plan_export.h"
#include "stb_image_write.h"
#include "stb_truetype.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

// Pixels: the font's height, the padding inside a cell, the margin round
// the picture
#define FONT_PX 22.0f
#define PAD_X 8
#define PAD_Y 5
#define MARGIN 20
// A cell wraps onto at most this many lines, each this many bytes
#define MAX_LINES 16
#define LINE_BYTES 400
// Findings listed under the sheet before "and N more"
#define MAX_FINDINGS 20

typedef struct {
    unsigned char r, g, b;
} rgb_t;

static const rgb_t WHITE = {255, 255, 255}, INK = {0x1d, 0x23, 0x30}, DIM = {0x5f, 0x66, 0x73},
                   GRID = {0x9a, 0xa0, 0xa6}, FRAME = {0x30, 0x36, 0x40},
                   HEAD_BG = {0xc6, 0xd9, 0xf0}, LABEL_BG = {0xdc, 0xe8, 0xf6},
                   OK = {0x2e, 0x7d, 0x32}, WARN = {0xa8, 0x63, 0x00}, ERR = {0xc6, 0x28, 0x28},
                   DANGER = {0x8e, 0x24, 0xaa}, WARN_BG = {0xff, 0xf1, 0xd6},
                   ERR_BG = {0xfd, 0xe2, 0xe1};

typedef char lines_t[MAX_LINES][LINE_BYTES];

typedef struct {
    unsigned char *data;
    stbtt_fontinfo font;
    float scale;
    // Pixels from a line's top to its baseline, a line's height, a character's width
    int ascent, line_h, cw;
    unsigned char *px;
    int w, h;
    // The ASCII glyphs, rendered once
    unsigned char *glyph[128];
    int gw[128], gh[128], gx[128], gy[128], have[128];
} canvas_t;

const char *plan_summary_font(void)
{
    static const char *const FONTS[] = {
        "/System/Library/Fonts/Menlo.ttc",
        "/System/Library/Fonts/Monaco.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf",
        "/usr/share/fonts/dejavu/DejaVuSansMono.ttf",
        "/usr/share/fonts/TTF/DejaVuSansMono.ttf",
        "/usr/share/fonts/dejavu-sans-mono-fonts/DejaVuSansMono.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationMono-Regular.ttf",
        "/usr/share/fonts/liberation-mono/LiberationMono-Regular.ttf",
        "/usr/share/fonts/truetype/freefont/FreeMono.ttf",
        NULL,
    };
    for (int i = 0; FONTS[i]; ++i)
        if (access(FONTS[i], R_OK) == 0) return FONTS[i];
    return NULL;
}

// ---- text ------------------------------------------------------------------------

// The code point at *s (bad UTF-8 reads as '?'), and *s moved past it.
static int u8_next(const char **s, const char *end)
{
    const unsigned char *p = (const unsigned char *) *s;
    int cp, n;
    if (p[0] < 0x80) { cp = p[0]; n = 1; }
    else if ((p[0] & 0xE0) == 0xC0) { cp = p[0] & 0x1F; n = 2; }
    else if ((p[0] & 0xF0) == 0xE0) { cp = p[0] & 0x0F; n = 3; }
    else if ((p[0] & 0xF8) == 0xF0) { cp = p[0] & 0x07; n = 4; }
    else { *s += 1; return '?'; }
    if (*s + n > end) { *s = end; return '?'; }
    for (int i = 1; i < n; ++i) {
        if ((p[i] & 0xC0) != 0x80) { *s += 1; return '?'; }
        cp = (cp << 6) | (p[i] & 0x3F);
    }
    *s += n;
    return cp;
}

static int u8_count(const char *s)
{
    const char *end = s + strlen(s);
    int n = 0;
    while (s < end) {
        u8_next(&s, end);
        n++;
    }
    return n;
}

// Wrap s at maxc characters, on its own line breaks and after a space,
// comma or semicolon where one falls in the line; the line count (at
// least 1; lines past MAX_LINES are dropped).
static int wrap(const char *s, int maxc, lines_t out)
{
    int n = 0;
    const char *p = s;
    if (maxc < 1) maxc = 1;
    for (;;) {
        const char *nl = strchr(p, '\n');
        const char *end = nl ? nl : p + strlen(p);
        do {
            const char *q = p, *brk = NULL;
            int k = 0;
            while (q < end && k < maxc) {
                char c = *q;
                u8_next(&q, end);
                k++;
                if (c == ' ' || c == ',' || c == ';') brk = q;
            }
            const char *cut = q < end && brk ? brk : q;
            if (n < MAX_LINES) {
                size_t len = (size_t)(cut - p);
                if (len >= LINE_BYTES) len = LINE_BYTES - 1;
                memcpy(out[n], p, len);
                out[n][len] = '\0';
                n++;
            }
            p = cut;
            while (p < end && *p == ' ') p++;
        } while (p < end);
        if (!nl) break;
        p = nl + 1;
    }
    return n;
}

// ---- drawing ---------------------------------------------------------------------

static int font_open(canvas_t *c, const char *path, char *err, size_t errn)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        snprintf(err, errn, "cannot read the font %s", path);
        return -1;
    }
    long n = -1;
    if (fseek(f, 0, SEEK_END) == 0) n = ftell(f);
    if (n <= 0 || fseek(f, 0, SEEK_SET) != 0 || !(c->data = malloc((size_t) n))
        || fread(c->data, 1, (size_t) n, f) != (size_t) n) {
        fclose(f);
        snprintf(err, errn, "cannot read the font %s", path);
        return -1;
    }
    fclose(f);
    int off = stbtt_GetFontOffsetForIndex(c->data, 0);
    if (off < 0 || !stbtt_InitFont(&c->font, c->data, off)) {
        snprintf(err, errn, "%s is not a TrueType font", path);
        return -1;
    }
    c->scale = stbtt_ScaleForPixelHeight(&c->font, FONT_PX);
    int asc, desc, gap, adv, lsb;
    stbtt_GetFontVMetrics(&c->font, &asc, &desc, &gap);
    stbtt_GetCodepointHMetrics(&c->font, 'M', &adv, &lsb);
    c->ascent = (int) ceilf(asc * c->scale);
    c->line_h = (int) ceilf((asc - desc + gap) * c->scale);
    c->cw = (int) lroundf(adv * c->scale);
    return 0;
}

static void fill(canvas_t *c, int x, int y, int w, int h, rgb_t k)
{
    for (int j = y < 0 ? 0 : y; j < y + h && j < c->h; ++j)
        for (int i = x < 0 ? 0 : x; i < x + w && i < c->w; ++i) {
            unsigned char *p = c->px + 3 * ((size_t) j * (size_t) c->w + (size_t) i);
            p[0] = k.r;
            p[1] = k.g;
            p[2] = k.b;
        }
}

static void outline(canvas_t *c, int x, int y, int w, int h, int t, rgb_t k)
{
    fill(c, x, y, w, t, k);
    fill(c, x, y + h - t, w, t, k);
    fill(c, x, y, t, h, k);
    fill(c, x + w - t, y, t, h, k);
}

static void blit(canvas_t *c, const unsigned char *bm, int bw, int bh, int x0, int y0, rgb_t k)
{
    for (int j = 0; j < bh; ++j) {
        int y = y0 + j;
        if (y < 0 || y >= c->h) continue;
        for (int i = 0; i < bw; ++i) {
            int x = x0 + i, a = bm[j * bw + i];
            if (x < 0 || x >= c->w || a == 0) continue;
            unsigned char *p = c->px + 3 * ((size_t) y * (size_t) c->w + (size_t) x);
            p[0] = (unsigned char)((p[0] * (255 - a) + k.r * a) / 255);
            p[1] = (unsigned char)((p[1] * (255 - a) + k.g * a) / 255);
            p[2] = (unsigned char)((p[2] * (255 - a) + k.b * a) / 255);
        }
    }
}

// One character at a grid cell whose top-left is x, top; bold strikes it
// twice a pixel apart.
static void draw_cp(canvas_t *c, int cp, int x, int top, rgb_t k, int bold)
{
    if (cp == ' ') return;
    if (!stbtt_FindGlyphIndex(&c->font, cp)) cp = '?';
    unsigned char *bm;
    int bw, bh, xo, yo;
    if (cp < 128) {
        if (!c->have[cp]) {
            c->glyph[cp] = stbtt_GetCodepointBitmap(&c->font, 0, c->scale, cp, &c->gw[cp],
                                                    &c->gh[cp], &c->gx[cp], &c->gy[cp]);
            c->have[cp] = 1;
        }
        bm = c->glyph[cp];
        bw = c->gw[cp];
        bh = c->gh[cp];
        xo = c->gx[cp];
        yo = c->gy[cp];
    } else {
        bm = stbtt_GetCodepointBitmap(&c->font, 0, c->scale, cp, &bw, &bh, &xo, &yo);
    }
    if (bm) {
        blit(c, bm, bw, bh, x + xo, top + c->ascent + yo, k);
        if (bold) blit(c, bm, bw, bh, x + xo + 1, top + c->ascent + yo, k);
    }
    if (cp >= 128) stbtt_FreeBitmap(bm, NULL);
}

static void draw_text(canvas_t *c, const char *s, int x, int top, rgb_t k, int bold)
{
    const char *end = s + strlen(s);
    for (int i = 0; s < end; ++i) draw_cp(c, u8_next(&s, end), x + i * c->cw, top, k, bold);
}

// ---- the picture -----------------------------------------------------------------

// What a cell may hold at most, in characters (0: as wide as it needs)
static const int CAP[PLAN_SHEET_COLS] = { 0, 0, 0, 0, 96, 32, 0, 0, 36 };

typedef struct {
    char prefix[16];
    rgb_t prefix_ink;
    char body[1200];
    rgb_t ink;
    int bold;
} foot_t;

static void tod(long long ms, const char *fmt, int local, char *out, size_t n)
{
    time_t t = (time_t)(ms / 1000);
    struct tm tm;
    if (local) localtime_r(&t, &tm);
    else gmtime_r(&t, &tm);
    strftime(out, n, fmt, &tm);
}

static const char *plural(int n, const char *one, const char *many)
{
    return n == 1 ? one : many;
}

static rgb_t sev_ink(plan_sev_t s)
{
    return s == SEV_DANGER ? DANGER : s == SEV_ERROR ? ERR : s == SEV_WARN ? WARN : DIM;
}

int plan_summary_png(const plan_t *p, const plan_rows_t *rows, const plan_entries_t *e,
                     const plan_findings_t *f, const plan_summary_info_t *info,
                     const char *font_path, const char *png_path, char *err, size_t errn)
{
    canvas_t c = {0};
    int rc = -1, nrow = rows->n;
    lines_t *cell = NULL;
    int *nl = NULL;
    foot_t *foot = NULL;
    if (!font_path) {
        snprintf(err, errn, "no monospace font found; give one with --font=<file.ttf>");
        return -1;
    }
    if (font_open(&c, font_path, err, errn) != 0) goto done;

    // ---- the sheet's cells, wrapped, and the columns' widths
    cell = calloc((size_t)(nrow ? nrow : 1) * PLAN_SHEET_COLS, sizeof *cell);
    nl = calloc((size_t)(nrow ? nrow : 1) * PLAN_SHEET_COLS, sizeof *nl);
    if (!cell || !nl) {
        snprintf(err, errn, "out of memory");
        goto done;
    }
    int colw[PLAN_SHEET_COLS];
    for (int k = 0; k < PLAN_SHEET_COLS; ++k) colw[k] = u8_count(PLAN_SHEET_HEADS[k]);
    static char text[PLAN_SHEET_COLS][PLAN_SHEET_CELL];
    for (int i = 0; i < nrow; ++i) {
        plan_sheet_cells(&rows->v[i], text);
        for (int k = 0; k < PLAN_SHEET_COLS; ++k) {
            int idx = i * PLAN_SHEET_COLS + k;
            nl[idx] = wrap(text[k], CAP[k] ? CAP[k] : PLAN_SHEET_CELL, cell[idx]);
            for (int l = 0; l < nl[idx]; ++l) {
                int w = u8_count(cell[idx][l]);
                if (w > colw[k]) colw[k] = w;
            }
        }
    }
    int table_w = 1, colx[PLAN_SHEET_COLS + 1];
    for (int k = 0; k < PLAN_SHEET_COLS; ++k) {
        colx[k] = table_w;
        table_w += colw[k] * c.cw + 2 * PAD_X + 1;
    }
    colx[PLAN_SHEET_COLS] = table_w;
    int row_h1 = c.line_h + 2 * PAD_Y;

    // ---- the box over the sheet, and Start UTC, End UTC and Notes
    char title[64] = "Overpass (no uplink pass)", start[32] = "", stop[32] = "";
    if (p->aos_ms) {
        char when[40];
        tod(p->aos_ms, "%Y-%m-%d %H:%ML", 1, when, sizeof when);
        snprintf(title, sizeof title, "Overpass %s", when);
        tod(p->aos_ms, "%Y-%m-%d %H:%M:%S", 0, start, sizeof start);
    }
    if (p->los_ms) tod(p->los_ms, "%Y-%m-%d %H:%M:%S", 0, stop, sizeof stop);
    char notes[600] = "";
    if (p->title[0]) {
        snprintf(notes, sizeof notes, "%s", p->title);
    } else {
        // Untitled: what the plan holds
        for (int i = 0; i < p->n_act; ++i) {
            size_t used = strlen(notes);
            snprintf(notes + used, sizeof notes - used, "%s%s", i ? ", " : "",
                     p->act[i].kind->title);
        }
    }
    static const char *const LABELS[3] = { "Start UTC", "End UTC", "Notes" };
    int label_w = 9 * c.cw + 2 * PAD_X + 1;
    int value_chars = (table_w - label_w - 2 * PAD_X) / c.cw;
    static lines_t note_lines;
    int note_n = wrap(notes, value_chars, note_lines);

    // ---- under the sheet: what the checks found, and the agenda
    int count[4];
    plan_findings_count(f, count);
    foot = calloc(MAX_FINDINGS + 6, sizeof *foot);
    if (!foot) {
        snprintf(err, errn, "out of memory");
        goto done;
    }
    int nfoot = 0;
    {
        foot_t *v = &foot[nfoot++];
        v->bold = 1;
        if (count[SEV_DANGER] + count[SEV_ERROR] + count[SEV_WARN] + count[SEV_INFO] == 0) {
            snprintf(v->body, sizeof v->body, "mission_planner's checks found nothing wrong");
            v->ink = OK;
        } else {
            snprintf(v->body, sizeof v->body,
                     "mission_planner's checks: %d %s, %d %s, %d %s, %d %s",
                     count[SEV_DANGER], plural(count[SEV_DANGER], "danger", "dangers"),
                     count[SEV_ERROR], plural(count[SEV_ERROR], "error", "errors"),
                     count[SEV_WARN], plural(count[SEV_WARN], "warning", "warnings"),
                     count[SEV_INFO], plural(count[SEV_INFO], "note", "notes"));
            v->ink = count[SEV_DANGER] ? DANGER : count[SEV_ERROR] ? ERR
                   : count[SEV_WARN] ? WARN : OK;
        }
    }
    for (int i = 0; i < f->n && i < MAX_FINDINGS; ++i) {
        const plan_finding_t *x = &f->v[i];
        foot_t *v = &foot[nfoot++];
        snprintf(v->prefix, sizeof v->prefix, "%-8s", plan_sev_label(x->sev));
        v->prefix_ink = sev_ink(x->sev);
        v->ink = INK;
        char where[64] = "agenda", when[16] = "";
        if (x->act >= 0 && x->act < p->n_act)
            snprintf(where, sizeof where, "%d %s", x->act + 1, p->act[x->act].kind->title);
        if (x->t_ms > 0) tod(x->t_ms, "%H:%M:%SZ", 0, when, sizeof when);
        snprintf(v->body, sizeof v->body, "%s  (%s%s%s)  %s", x->code, where, when[0] ? ", " : "",
                 when, x->msg);
    }
    if (f->n > MAX_FINDINGS) {
        foot_t *v = &foot[nfoot++];
        v->ink = DIM;
        snprintf(v->body, sizeof v->body, "and %d more", f->n - MAX_FINDINGS);
    }
    nfoot++;
    {
        foot_t *v = &foot[nfoot++];
        v->ink = DIM;
        char name[64] = "(no agenda name: no uplink pass)";
        if (p->aos_ms) plan_agenda_filename(p->aos_ms, name, sizeof name);
        int used = snprintf(v->body, sizeof v->body, "%s: %d %s, %d timed for the on-board "
                            "agenda of %d", name, e->n, plural(e->n, "line", "lines"),
                            plan_queue_entries(e), PLAN_AGENDA_SLOTS);
        if (info && info->queued_before >= 0 && used > 0 && (size_t) used < sizeof v->body)
            used += snprintf(v->body + used, sizeof v->body - (size_t) used,
                             " (%d already queued at the last beacon)", info->queued_before);
        if (info && info->uplink_s > 0 && used > 0 && (size_t) used < sizeof v->body)
            snprintf(v->body + used, sizeof v->body - (size_t) used, "; about %.0f s to send",
                     info->uplink_s);
    }
    if (info && info->maker) {
        foot_t *v = &foot[nfoot++];
        v->ink = DIM;
        char now[32];
        tod((long long) time(NULL) * 1000, "%Y-%m-%d %H:%MZ", 0, now, sizeof now);
        snprintf(v->body, sizeof v->body, "drawn by %s at %s", info->maker, now);
    }
    int foot_chars = table_w / c.cw;
    static lines_t foot_lines[MAX_FINDINGS + 6];
    int foot_n[MAX_FINDINGS + 6], foot_total = 0;
    for (int i = 0; i < nfoot; ++i) {
        int indent = (int) strlen(foot[i].prefix);
        foot_n[i] = wrap(foot[i].body, foot_chars - indent, foot_lines[i]);
        foot_total += foot_n[i];
    }

    // ---- sizes
    int title_w = u8_count(title) * c.cw + 2 * PAD_X + 2;
    int body_h = 0;
    for (int i = 0; i < nrow; ++i) {
        int most = 1;
        for (int k = 0; k < PLAN_SHEET_COLS; ++k)
            if (nl[i * PLAN_SHEET_COLS + k] > most) most = nl[i * PLAN_SHEET_COLS + k];
        body_h += most * c.line_h + 2 * PAD_Y + 1;
    }
    int info_h = 2 * (row_h1 + 1) + note_n * c.line_h + 2 * PAD_Y + 1;
    c.w = 2 * MARGIN + (table_w > title_w ? table_w : title_w) + 2;
    c.h = 2 * MARGIN + (row_h1 + 2) + info_h + (row_h1 + 2) + body_h + 2 + 16
        + foot_total * c.line_h;
    c.px = malloc((size_t) c.w * (size_t) c.h * 3);
    if (!c.px) {
        snprintf(err, errn, "out of memory");
        goto done;
    }
    fill(&c, 0, 0, c.w, c.h, WHITE);

    // ---- draw: the box naming the pass
    int x0 = MARGIN, y = MARGIN;
    outline(&c, x0, y, title_w, row_h1 + 2, 2, FRAME);
    draw_text(&c, title, x0 + 1 + PAD_X, y + 1 + PAD_Y, INK, 1);
    y += row_h1 + 2;

    // ---- Start UTC, End UTC, Notes
    int info_top = y;
    for (int r = 0; r < 3; ++r) {
        int h = r < 2 ? row_h1 + 1 : note_n * c.line_h + 2 * PAD_Y + 1;
        fill(&c, x0, y, label_w, h, LABEL_BG);
        draw_text(&c, LABELS[r], x0 + 1 + PAD_X, y + PAD_Y, INK, 1);
        if (r == 0) draw_text(&c, start, x0 + label_w + PAD_X, y + PAD_Y, INK, 0);
        if (r == 1) draw_text(&c, stop, x0 + label_w + PAD_X, y + PAD_Y, INK, 0);
        if (r == 2)
            for (int l = 0; l < note_n; ++l)
                draw_text(&c, note_lines[l], x0 + label_w + PAD_X, y + PAD_Y + l * c.line_h, INK, 0);
        fill(&c, x0, y + h - 1, table_w, 1, GRID);
        y += h;
    }
    fill(&c, x0 + label_w - 1, info_top, 1, y - info_top, GRID);
    outline(&c, x0, info_top, table_w + 1, y - info_top + 1, 2, FRAME);
    y += 1;

    // ---- the sheet: its column names, then the rows
    int sheet_top = y;
    fill(&c, x0, y, table_w, row_h1 + 1, HEAD_BG);
    for (int k = 0; k < PLAN_SHEET_COLS; ++k)
        draw_text(&c, PLAN_SHEET_HEADS[k], x0 + colx[k] + PAD_X, y + PAD_Y, INK, 1);
    y += row_h1 + 1;
    fill(&c, x0, y - 2, table_w, 2, FRAME);
    for (int i = 0; i < nrow; ++i) {
        int most = 1;
        for (int k = 0; k < PLAN_SHEET_COLS; ++k)
            if (nl[i * PLAN_SHEET_COLS + k] > most) most = nl[i * PLAN_SHEET_COLS + k];
        // A row with a finding tinted by the worst, as the Agenda tab colours it
        int worst = -1;
        for (int j = 0; j < f->n; ++j)
            if (f->v[j].row == i && (int) f->v[j].sev > worst) worst = (int) f->v[j].sev;
        if (worst >= SEV_WARN)
            fill(&c, x0, y, table_w, most * c.line_h + 2 * PAD_Y, worst >= SEV_ERROR ? ERR_BG : WARN_BG);
        for (int k = 0; k < PLAN_SHEET_COLS; ++k) {
            int idx = i * PLAN_SHEET_COLS + k;
            for (int l = 0; l < nl[idx]; ++l)
                draw_text(&c, cell[idx][l], x0 + colx[k] + PAD_X, y + PAD_Y + l * c.line_h,
                          INK, 0);
        }
        y += most * c.line_h + 2 * PAD_Y + 1;
        fill(&c, x0, y - 1, table_w, 1, GRID);
    }
    for (int k = 1; k < PLAN_SHEET_COLS; ++k) fill(&c, x0 + colx[k] - 1, sheet_top, 1, y - sheet_top, GRID);
    outline(&c, x0, sheet_top, table_w + 1, y - sheet_top + 1, 2, FRAME);
    y += 2 + 16;

    // ---- under it
    for (int i = 0; i < nfoot; ++i) {
        int indent = (int) strlen(foot[i].prefix);
        if (indent) draw_text(&c, foot[i].prefix, x0, y, foot[i].prefix_ink, 1);
        for (int l = 0; l < foot_n[i]; ++l)
            draw_text(&c, foot_lines[i][l], x0 + indent * c.cw, y + l * c.line_h, foot[i].ink,
                      foot[i].bold);
        y += foot_n[i] * c.line_h;
    }

    if (!stbi_write_png(png_path, c.w, c.h, 3, c.px, c.w * 3)) {
        snprintf(err, errn, "cannot write %s", png_path);
        goto done;
    }
    rc = 0;
done:
    for (int i = 0; i < 128; ++i)
        if (c.glyph[i]) stbtt_FreeBitmap(c.glyph[i], NULL);
    free(c.px);
    free(c.data);
    free(cell);
    free(nl);
    free(foot);
    return rc;
}
