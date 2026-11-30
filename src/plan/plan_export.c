/*

    Simple Satellite Operations  plan_export.c

    See plan_export.h. The table layout is what polars prints with
    ascii_tables=True (the team's cts1_spreadsheet_to_agenda.py): a
    '+---+' border, the column names, a '---' row and a dtype ('str') row,
    a full-width '+===+' rule, the rows (a cell holding several lines
    continues on rows of its own), and the border again; each column as
    wide as its widest line, counted in characters.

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

// timegm and localtime_r are outside the C99 standard set on glibc.
#define _GNU_SOURCE

#include "plan_export.h"

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>

enum {
    C_MODE, C_TSSENT, C_START, C_END, C_INTERVAL, C_CMD, C_RESP, C_REPEAT, C_RANDOM, C_NOTES,
    N_COLS
};

static const char *const COL_NAMES[N_COLS] = {
    "Mode", "tssent (UTC)", "tsexec Start (UTC)", "tsexec End (UTC)", "Interval",
    "Telecommand", "resp_fname", "Repeat", "Random", "TCMD Notes",
};

#define CELL_MAX (PLAN_NOTES_MAX + PLAN_CMD_MAX)

// ---- text -------------------------------------------------------------------

void plan_text_free(plan_text_t *t)
{
    free(t->s);
    t->s = NULL;
    t->n = t->cap = 0;
}

static int text_add(plan_text_t *t, const char *s, size_t len)
{
    if (t->n + len + 1 > t->cap) {
        size_t nc = t->cap ? t->cap : 4096;
        while (nc < t->n + len + 1) nc *= 2;
        char *g = realloc(t->s, nc);
        if (!g) return -1;
        t->s = g;
        t->cap = nc;
    }
    memcpy(t->s + t->n, s, len);
    t->n += len;
    t->s[t->n] = '\0';
    return 0;
}

static int text_puts(plan_text_t *t, const char *s)
{
    return text_add(t, s, strlen(s));
}

static int text_printf(plan_text_t *t, const char *fmt, ...)
{
    char buf[2048];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t) n >= sizeof buf) return -1;
    return text_add(t, buf, (size_t) n);
}

static int text_repeat(plan_text_t *t, char c, int n)
{
    for (int i = 0; i < n; ++i)
        if (text_add(t, &c, 1) != 0) return -1;
    return 0;
}

// Characters (code points) in the first len bytes of UTF-8 text.
static int u8_width(const char *s, size_t len)
{
    int w = 0;
    for (size_t i = 0; i < len; ++i)
        if (((unsigned char) s[i] & 0xC0) != 0x80) w++;
    return w;
}

// ---- cells ------------------------------------------------------------------

static void tod(long long ms, char *out, size_t n)
{
    time_t t = (time_t)(ms / 1000);
    struct tm tm;
    gmtime_r(&t, &tm);
    strftime(out, n, "%H:%M:%S", &tm);
}

static void interval_text(int s, char *out, size_t n)
{
    if (s % 60 == 0) snprintf(out, n, "%d min", s / 60);
    else snprintf(out, n, "%d sec", s);
}

static int row_has_tssent(const plan_rows_t *rows)
{
    for (int i = 0; i < rows->n; ++i)
        if (rows->v[i].tss != TSS_AUTO) return 1;
    return 0;
}

static void row_cells(const plan_row_t *r, char cell[N_COLS][CELL_MAX])
{
    for (int c = 0; c < N_COLS; ++c) cell[c][0] = '\0';
    int interval = r->mode == ROW_INTERVAL;
    snprintf(cell[C_MODE], CELL_MAX, "%s", interval ? "Interval" : "Single");
    switch (r->tss) {
        case TSS_AUTO:     snprintf(cell[C_TSSENT], CELL_MAX, "auto"); break;
        case TSS_PAST:     snprintf(cell[C_TSSENT], CELL_MAX, "past"); break;
        case TSS_ZERO:     snprintf(cell[C_TSSENT], CELL_MAX, "0"); break;
        case TSS_EXPLICIT: tod(r->tssent_ms, cell[C_TSSENT], CELL_MAX); break;
    }
    if (r->exec_ms == 0) snprintf(cell[C_START], CELL_MAX, "0");
    else tod(r->exec_ms, cell[C_START], CELL_MAX);
    if (interval) {
        tod(r->end_ms, cell[C_END], CELL_MAX);
        interval_text(r->interval_s, cell[C_INTERVAL], CELL_MAX);
    }
    const char *cmd = r->cmd;
    if (strncmp(cmd, "CTS1+", 5) == 0) cmd += 5;
    snprintf(cell[C_CMD], CELL_MAX, "%s", cmd);
    snprintf(cell[C_RESP], CELL_MAX, "%s", r->resp_fname);
    if (!interval) {
        snprintf(cell[C_REPEAT], CELL_MAX, "%d", r->repeat);
        snprintf(cell[C_RANDOM], CELL_MAX, "%d", r->random);
    }
    snprintf(cell[C_NOTES], CELL_MAX, "%s", r->notes);
}

// The k-th '\n'-separated line of a cell: start and length; returns 0
// when the cell has fewer lines.
static int cell_line(const char *cell, int k, const char **start, size_t *len)
{
    const char *p = cell;
    for (int i = 0; i < k; ++i) {
        p = strchr(p, '\n');
        if (!p) return 0;
        p++;
    }
    const char *e = strchr(p, '\n');
    *start = p;
    *len = e ? (size_t)(e - p) : strlen(p);
    return 1;
}

static int cell_lines(const char *cell)
{
    int n = 1;
    for (const char *p = cell; *p; ++p)
        if (*p == '\n') n++;
    return n;
}

// ---- render -----------------------------------------------------------------

static int put_border(plan_text_t *t, const int *col, int ncol, const int *w)
{
    if (text_puts(t, "# +") != 0) return -1;
    for (int i = 0; i < ncol; ++i) {
        if (text_repeat(t, '-', w[col[i]] + 2) != 0 || text_puts(t, "+") != 0) return -1;
    }
    return text_puts(t, "\n");
}

static int put_cells(plan_text_t *t, const int *col, int ncol, const int *w,
                     const char *const *text, const size_t *len)
{
    if (text_puts(t, "# |") != 0) return -1;
    for (int i = 0; i < ncol; ++i) {
        int c = col[i];
        if (text_puts(t, " ") != 0 || text_add(t, text[c], len[c]) != 0
            || text_repeat(t, ' ', w[c] - u8_width(text[c], len[c])) != 0
            || text_puts(t, " |") != 0)
            return -1;
    }
    return text_puts(t, "\n");
}

int plan_table_render(const plan_rows_t *rows, plan_text_t *out)
{
    int col[N_COLS], ncol = 0;
    int with_tssent = row_has_tssent(rows);
    for (int c = 0; c < N_COLS; ++c)
        if (c != C_TSSENT || with_tssent) col[ncol++] = c;

    static char cell[N_COLS][CELL_MAX];
    int w[N_COLS];
    for (int c = 0; c < N_COLS; ++c) {
        int h = u8_width(COL_NAMES[c], strlen(COL_NAMES[c]));
        w[c] = h > 3 ? h : 3;
    }
    for (int i = 0; i < rows->n; ++i) {
        row_cells(&rows->v[i], cell);
        for (int c = 0; c < N_COLS; ++c) {
            const char *s;
            size_t len;
            for (int k = 0; cell_line(cell[c], k, &s, &len); ++k) {
                int lw = u8_width(s, len);
                if (lw > w[c]) w[c] = lw;
            }
        }
    }

    const char *text[N_COLS];
    size_t len[N_COLS];
    if (put_border(out, col, ncol, w) != 0) return -1;
    for (int c = 0; c < N_COLS; ++c) { text[c] = COL_NAMES[c]; len[c] = strlen(COL_NAMES[c]); }
    if (put_cells(out, col, ncol, w, text, len) != 0) return -1;
    for (int c = 0; c < N_COLS; ++c) { text[c] = "---"; len[c] = 3; }
    if (put_cells(out, col, ncol, w, text, len) != 0) return -1;
    for (int c = 0; c < N_COLS; ++c) { text[c] = "str"; len[c] = 3; }
    if (put_cells(out, col, ncol, w, text, len) != 0) return -1;
    int total = 1;
    for (int i = 0; i < ncol; ++i) total += w[col[i]] + 3;
    if (text_puts(out, "# +") != 0 || text_repeat(out, '=', total - 2) != 0
        || text_puts(out, "+\n") != 0)
        return -1;

    for (int i = 0; i < rows->n; ++i) {
        row_cells(&rows->v[i], cell);
        int nl = 1;
        for (int c = 0; c < N_COLS; ++c) {
            int k = cell_lines(cell[c]);
            if (k > nl) nl = k;
        }
        for (int k = 0; k < nl; ++k) {
            for (int c = 0; c < N_COLS; ++c) {
                if (!cell_line(cell[c], k, &text[c], &len[c])) { text[c] = ""; len[c] = 0; }
            }
            if (put_cells(out, col, ncol, w, text, len) != 0) return -1;
        }
    }
    return put_border(out, col, ncol, w);
}

int plan_agenda_render(const plan_rows_t *rows, const plan_entries_t *entries, plan_text_t *out)
{
    if (plan_table_render(rows, out) != 0) return -1;
    if (text_puts(out, "\n\n\n") != 0) return -1;
    for (int i = 0; i < entries->n; ++i)
        if (text_puts(out, entries->v[i].line) != 0 || text_puts(out, "\n") != 0) return -1;
    return text_puts(out, "\n");
}

void plan_agenda_filename(long long aos_ms, char *out, size_t n)
{
    time_t t = (time_t)(aos_ms / 1000);
    struct tm tm;
    localtime_r(&t, &tm);
    strftime(out, n, "%Y-%m-%d-T%H%ML_agenda.txt", &tm);
}

// ---- CSV --------------------------------------------------------------------

const char *const PLAN_SHEET_HEADS[PLAN_SHEET_COLS] = {
    "Mode", "tsexec Start (UTC)", "tsexec End (UTC)", "Interval", "Telecommand",
    "resp_fname", "Repeat", "Random", "TCMD Notes",
};

void plan_sheet_cells(const plan_row_t *r, char cells[PLAN_SHEET_COLS][PLAN_SHEET_CELL])
{
    char cell[N_COLS][CELL_MAX];
    row_cells(r, cell);
    static const int FROM[PLAN_SHEET_COLS] = { C_MODE, C_START, C_END, C_INTERVAL, -1,
                                               C_RESP, C_REPEAT, C_RANDOM, C_NOTES };
    for (int k = 0; k < PLAN_SHEET_COLS; ++k) {
        if (FROM[k] < 0) snprintf(cells[k], PLAN_SHEET_CELL, "%s!", r->cmd);
        else snprintf(cells[k], PLAN_SHEET_CELL, "%s", cell[FROM[k]]);
    }
}

static int csv_field(plan_text_t *t, const char *s)
{
    if (strpbrk(s, ",\"\n\r") == NULL) return text_puts(t, s);
    if (text_puts(t, "\"") != 0) return -1;
    for (const char *p = s; *p; ++p) {
        if (*p == '"' && text_puts(t, "\"\"") != 0) return -1;
        if (*p != '"' && text_add(t, p, 1) != 0) return -1;
    }
    return text_puts(t, "\"");
}

int plan_csv_render(const plan_t *p, const plan_rows_t *rows, plan_text_t *out)
{
    char a[32] = "", b[32] = "";
    if (p->aos_ms) {
        time_t t = (time_t)(p->aos_ms / 1000);
        struct tm tm;
        gmtime_r(&t, &tm);
        strftime(a, sizeof a, "%Y-%m-%d %H:%M:%S", &tm);
    }
    if (p->los_ms) {
        time_t t = (time_t)(p->los_ms / 1000);
        struct tm tm;
        gmtime_r(&t, &tm);
        strftime(b, sizeof b, "%Y-%m-%d %H:%M:%S", &tm);
    }
    if (text_printf(out, "Start UTC,%s,,,,,,,\nEnd UTC,%s,,,,,,,\nNotes,", a, b) != 0
        || csv_field(out, p->title) != 0 || text_puts(out, ",,,,,,,\n") != 0)
        return -1;
    for (int k = 0; k < PLAN_SHEET_COLS; ++k)
        if (text_puts(out, k ? "," : "") != 0 || text_puts(out, PLAN_SHEET_HEADS[k]) != 0)
            return -1;
    if (text_puts(out, "\n") != 0) return -1;
    static char cell[PLAN_SHEET_COLS][PLAN_SHEET_CELL];
    for (int i = 0; i < rows->n; ++i) {
        plan_sheet_cells(&rows->v[i], cell);
        for (int k = 0; k < PLAN_SHEET_COLS; ++k) {
            if (k > 0 && text_puts(out, ",") != 0) return -1;
            if (csv_field(out, cell[k]) != 0) return -1;
        }
        if (text_puts(out, "\n") != 0) return -1;
    }
    return 0;
}

// ---- the sheet block to paste ----------------------------------------------------

void plan_sheet_title(const plan_t *p, char *out, size_t n)
{
    if (p->aos_ms == 0) {
        snprintf(out, n, "Overpass (no uplink pass)");
        return;
    }
    time_t t = (time_t)(p->aos_ms / 1000);
    struct tm tm;
    localtime_r(&t, &tm);
    snprintf(out, n, "Overpass - %s", tm.tm_hour >= 6 && tm.tm_hour < 18 ? "Noon" : "Midnight");
}

void plan_sheet_notes(const plan_t *p, char *out, size_t n)
{
    if (p->title[0]) {
        snprintf(out, n, "%s", p->title);
        return;
    }
    out[0] = '\0';
    for (int i = 0; i < p->n_act; ++i) {
        size_t used = strlen(out);
        if (used + 1 >= n) break;
        snprintf(out + used, n - used, "%s%s", i ? ", " : "", p->act[i].kind->title);
    }
}

static void utc_text(long long ms, char *out, size_t n)
{
    out[0] = '\0';
    if (ms == 0) return;
    time_t t = (time_t)(ms / 1000);
    struct tm tm;
    gmtime_r(&t, &tm);
    strftime(out, n, "%Y-%m-%d %H:%M:%S", &tm);
}

// Text for an HTML cell: the markup characters escaped, line breaks <br>
static int html_text(plan_text_t *t, const char *s)
{
    for (; *s; ++s) {
        const char *r = *s == '&' ? "&amp;" : *s == '<' ? "&lt;" : *s == '>' ? "&gt;"
                      : *s == '"' ? "&quot;" : *s == '\n' ? "<br>" : NULL;
        if ((r ? text_puts(t, r) : text_add(t, s, 1)) != 0) return -1;
    }
    return 0;
}

#define SHEET_BLUE  "#c9daf8"
#define SHEET_HEAVY "2px solid #000000"
#define SHEET_LINE  "1px solid #000000"
#define SHEET_GRID  "1px solid #d9d9d9"
// Wrap the text inside the cell rather than run on over the next ones
// (wrap-strategy is Google Sheets' own: 4 is wrap)
#define SHEET_WRAP  ";white-space:normal;word-wrap:break-word;wrap-strategy:4"

// A cell's edges inside the block: the heavy frame on the left of the
// first column and the right of the last
static const char *frame_edge(int k)
{
    return k == 0 ? ";border-left:" SHEET_HEAVY
         : k == PLAN_SHEET_COLS - 1 ? ";border-right:" SHEET_HEAVY : "";
}

int plan_sheet_html(const plan_t *p, const plan_rows_t *rows, plan_text_t *out)
{
    char title[64], notes[PLAN_NOTES_MAX], start[32], stop[32];
    plan_sheet_title(p, title, sizeof title);
    plan_sheet_notes(p, notes, sizeof notes);
    utc_text(p->aos_ms, start, sizeof start);
    utc_text(p->los_ms, stop, sizeof stop);
    const char *labels[3][2] = { { "Start UTC", start }, { "End UTC", stop }, { "Notes", notes } };

    if (text_puts(out, "<meta charset=\"utf-8\"><table style=\"border-collapse:collapse;"
                       "font-family:'Courier New',monospace;font-size:10pt\">\n") != 0
        || text_printf(out, "<tr><td colspan=\"2\" style=\"font-weight:bold;border:%s\">",
                       SHEET_HEAVY) != 0
        || html_text(out, title) != 0 || text_puts(out, "</td></tr>\n") != 0)
        return -1;
    for (int i = 0; i < 3; ++i) {
        if (text_printf(out, "<tr><td style=\"font-weight:bold;background-color:%s;border:%s;"
                        "border-left:%s\">", SHEET_BLUE, SHEET_LINE, SHEET_HEAVY) != 0
            || html_text(out, labels[i][0]) != 0
            || text_printf(out, "</td><td colspan=\"%d\" style=\"border:%s;border-right:%s%s\">",
                           PLAN_SHEET_COLS - 1, SHEET_LINE, SHEET_HEAVY, SHEET_WRAP) != 0
            || html_text(out, labels[i][1]) != 0 || text_puts(out, "</td></tr>\n") != 0)
            return -1;
    }
    if (text_puts(out, "<tr>") != 0) return -1;
    for (int k = 0; k < PLAN_SHEET_COLS; ++k)
        if (text_printf(out, "<td style=\"font-weight:bold;background-color:%s;text-align:center;"
                        "vertical-align:bottom;border:%s;border-bottom:%s%s\">", SHEET_BLUE,
                        SHEET_LINE, SHEET_HEAVY, frame_edge(k)) != 0
            || html_text(out, PLAN_SHEET_HEADS[k]) != 0 || text_puts(out, "</td>") != 0)
            return -1;
    if (text_puts(out, "</tr>\n") != 0) return -1;
    // The telecommand, resp_fname and notes read left to right; the rest
    // are short and centred, as in the team's tabs
    static const int LEFT[PLAN_SHEET_COLS] = { 0, 0, 0, 0, 1, 1, 0, 0, 1 };
    static char cell[PLAN_SHEET_COLS][PLAN_SHEET_CELL];
    for (int i = 0; i < rows->n; ++i) {
        plan_sheet_cells(&rows->v[i], cell);
        if (text_puts(out, "<tr>") != 0) return -1;
        for (int k = 0; k < PLAN_SHEET_COLS; ++k)
            if (text_printf(out, "<td style=\"text-align:%s;border:%s%s%s\">",
                            LEFT[k] ? "left" : "center", SHEET_GRID, frame_edge(k),
                            k == PLAN_SHEET_COLS - 1 ? SHEET_WRAP : "") != 0
                || html_text(out, cell[k]) != 0 || text_puts(out, "</td>") != 0)
                return -1;
        if (text_puts(out, "</tr>\n") != 0) return -1;
    }
    // An empty row closes the frame along the bottom
    if (text_puts(out, "<tr>") != 0) return -1;
    for (int k = 0; k < PLAN_SHEET_COLS; ++k)
        if (text_printf(out, "<td style=\"border:%s;border-bottom:%s%s\"></td>", SHEET_GRID,
                        SHEET_HEAVY, frame_edge(k)) != 0)
            return -1;
    return text_puts(out, "</tr>\n</table>\n");
}

// A tab-separated cell: tabs and line breaks become spaces
static int tsv_text(plan_text_t *t, const char *s)
{
    for (; *s; ++s) {
        char c = *s == '\t' || *s == '\n' || *s == '\r' ? ' ' : *s;
        if (text_add(t, &c, 1) != 0) return -1;
    }
    return 0;
}

int plan_sheet_tsv(const plan_t *p, const plan_rows_t *rows, plan_text_t *out)
{
    char title[64], notes[PLAN_NOTES_MAX], start[32], stop[32];
    plan_sheet_title(p, title, sizeof title);
    plan_sheet_notes(p, notes, sizeof notes);
    utc_text(p->aos_ms, start, sizeof start);
    utc_text(p->los_ms, stop, sizeof stop);
    if (tsv_text(out, title) != 0 || text_printf(out, "\nStart UTC\t%s\nEnd UTC\t%s\nNotes\t",
                                                 start, stop) != 0
        || tsv_text(out, notes) != 0 || text_puts(out, "\n") != 0)
        return -1;
    for (int k = 0; k < PLAN_SHEET_COLS; ++k)
        if (text_puts(out, k ? "\t" : "") != 0 || text_puts(out, PLAN_SHEET_HEADS[k]) != 0)
            return -1;
    if (text_puts(out, "\n") != 0) return -1;
    static char cell[PLAN_SHEET_COLS][PLAN_SHEET_CELL];
    for (int i = 0; i < rows->n; ++i) {
        plan_sheet_cells(&rows->v[i], cell);
        for (int k = 0; k < PLAN_SHEET_COLS; ++k)
            if (text_puts(out, k ? "\t" : "") != 0 || tsv_text(out, cell[k]) != 0) return -1;
        if (text_puts(out, "\n") != 0) return -1;
    }
    return 0;
}

void plan_text_wrap(const char *s, int cols, char *out, size_t n)
{
    if (n == 0) return;
    if (cols < 1) cols = 1;
    size_t k = 0;
    int col = 0;
    while (*s) {
        if (*s == '\n') {
            if (k + 1 >= n) break;
            out[k++] = '\n';
            col = 0;
            s++;
            continue;
        }
        if (*s == ' ') {
            s++;
            if (col == 0) continue;
            // The width of the word after the space
            int wl = 0;
            for (const char *q = s; *q && *q != ' ' && *q != '\n'; ++q)
                if (((unsigned char) *q & 0xC0) != 0x80) wl++;
            if (k + 1 >= n) break;
            // Break before a word that does not fit, unless it is too long
            // for any line and this one has room to start it
            if (col + 1 + wl > cols && (wl <= cols || col + 1 >= cols)) {
                out[k++] = '\n';
                col = 0;
            } else {
                out[k++] = ' ';
                col++;
            }
            continue;
        }
        size_t len = 1;
        while (s[len] && ((unsigned char) s[len] & 0xC0) == 0x80) len++;
        if (k + len + (col >= cols ? 1 : 0) >= n) break;
        if (col >= cols) {
            out[k++] = '\n';
            col = 0;
        }
        memcpy(out + k, s, len);
        k += len;
        s += len;
        col++;
    }
    out[k] = '\0';
}

// ---- import -----------------------------------------------------------------

typedef struct {
    char cell[N_COLS][CELL_MAX];
} raw_row_t;

static void trim(char *s)
{
    size_t n = strlen(s);
    while (n > 0 && isspace((unsigned char) s[n - 1])) s[--n] = '\0';
    size_t i = 0;
    while (s[i] && isspace((unsigned char) s[i])) i++;
    if (i) memmove(s, s + i, n - i + 1);
}

static int col_of(const char *name)
{
    for (int c = 0; c < N_COLS; ++c)
        if (strcmp(COL_NAMES[c], name) == 0) return c;
    return -1;
}

// "H:MM:SS", "HH:MM:SS" or "HH:MM" to seconds of the day, or -1.
static long tod_seconds(const char *s)
{
    int h, m, sec = 0;
    char tail = 0;
    int n = sscanf(s, "%d:%d:%d%c", &h, &m, &sec, &tail);
    if (n == 2) sec = 0;
    else if (n != 3) return -1;
    if (h < 0 || h > 23 || m < 0 || m > 59 || sec < 0 || sec > 60) return -1;
    return (long) h * 3600 + m * 60 + sec;
}

// A time of day placed on the anchor's UTC date, or the next day when
// that falls before the anchor.
static long long place_tod(long secs, long long anchor_ms)
{
    long long day0 = anchor_ms / 86400000LL * 86400000LL;
    long long t = day0 + (long long) secs * 1000LL;
    if (t < anchor_ms) t += 86400000LL;
    return t;
}

// One table or sheet row into a raw activity.
static int add_raw(plan_t *p, const raw_row_t *r, int have_tssent, long long anchor_ms,
                   int line_no, char *err, size_t errn)
{
    const plan_kind_t *k = plan_kind_find("raw");
    int i = plan_add(p, k);
    if (i < 0) {
        snprintf(err, errn, "out of memory");
        return -1;
    }
    plan_activity_t *a = &p->act[i];
    char v[CELL_MAX], e[200];
#define SET(key, val) do { if (plan_set(a, key, val, e, sizeof e) != 0) { \
        snprintf(err, errn, "row at line %d: %s", line_no, e); return -1; } } while (0)

    int interval = strcasecmp(r->cell[C_MODE], "interval") == 0;
    if (!interval && strcasecmp(r->cell[C_MODE], "single") != 0) {
        snprintf(err, errn, "row at line %d: mode '%s' is not Single or Interval",
                 line_no, r->cell[C_MODE]);
        return -1;
    }
    SET("mode", interval ? "interval" : "single");

    const char *ts = r->cell[C_TSSENT];
    if (!have_tssent || ts[0] == '\0' || strcmp(ts, "auto") == 0) SET("tssent", "auto");
    else if (strcasecmp(ts, "past") == 0) SET("tssent", "past");
    else if (strcmp(ts, "0") == 0) SET("tssent", "0");
    else {
        long s = tod_seconds(ts);
        if (s < 0) {
            snprintf(err, errn, "row at line %d: tssent '%s' is not a time", line_no, ts);
            return -1;
        }
        plan_format_iso(place_tod(s, anchor_ms), v, sizeof v);
        SET("tssent", v);
    }

    const char *st = r->cell[C_START];
    if (strcmp(st, "0") == 0 || strcmp(st, "0.0") == 0) {
        SET("at", "0");
    } else {
        long s = tod_seconds(st);
        if (s < 0) {
            snprintf(err, errn, "row at line %d: tsexec '%s' is not a time", line_no, st);
            return -1;
        }
        plan_format_iso(place_tod(s, anchor_ms), v, sizeof v);
        SET("at", v);
    }
    if (interval) {
        long s = tod_seconds(r->cell[C_END]);
        if (s < 0) {
            snprintf(err, errn, "row at line %d: tsexec end '%s' is not a time",
                     line_no, r->cell[C_END]);
            return -1;
        }
        plan_format_iso(place_tod(s, anchor_ms), v, sizeof v);
        SET("end", v);
        double num = 0.0;
        char unit[16] = "";
        if (sscanf(r->cell[C_INTERVAL], "%lf %15s", &num, unit) != 2 || num <= 0.0
            || (strncasecmp(unit, "sec", 3) != 0 && strncasecmp(unit, "min", 3) != 0)) {
            snprintf(err, errn, "row at line %d: interval '%s' is not 'N sec' or 'N min'",
                     line_no, r->cell[C_INTERVAL]);
            return -1;
        }
        snprintf(v, sizeof v, "%.0fs", strncasecmp(unit, "min", 3) == 0 ? num * 60.0 : num);
        SET("every", v);
    }

    const char *cmd = r->cell[C_CMD];
    if (strstr(cmd, "\xE2\x80\xA6")) {
        snprintf(err, errn, "row at line %d: the command was shortened ('...') when the "
                 "table was printed; take it from the agenda body", line_no);
        return -1;
    }
    if (strncmp(cmd, "CTS1+", 5) == 0 || strncmp(cmd, "SSO+", 4) == 0)
        snprintf(v, sizeof v, "%.*s", (int) sizeof v - 1, cmd);
    else
        snprintf(v, sizeof v, "CTS1+%.*s", (int) sizeof v - 6, cmd);
    size_t n = strlen(v);
    while (n > 0 && (v[n - 1] == '!' || isspace((unsigned char) v[n - 1]))) v[--n] = '\0';
    SET("cmd", v);
    SET("resp_fname", r->cell[C_RESP]);
    SET("repeat", r->cell[C_REPEAT][0] ? r->cell[C_REPEAT] : "0");
    SET("random", r->cell[C_RANDOM][0] ? r->cell[C_RANDOM] : "0");
    SET("notes", r->cell[C_NOTES]);
#undef SET
    return 0;
}

// Next line of text (CR stripped) into buf; returns a pointer past it, or
// NULL at the end.
static const char *next_line(const char *s, char *buf, size_t n)
{
    if (*s == '\0') return NULL;
    const char *e = strchr(s, '\n');
    size_t len = e ? (size_t)(e - s) : strlen(s);
    size_t k = len < n - 1 ? len : n - 1;
    memcpy(buf, s, k);
    buf[k] = '\0';
    if (k > 0 && buf[k - 1] == '\r') buf[k - 1] = '\0';
    return e ? e + 1 : s + len;
}

int plan_agenda_anchor(const char *text, long long *anchor_ms)
{
    long long best = 0;
    char line[4096];
    const char *s = text;
    while ((s = next_line(s, line, sizeof line)) != NULL) {
        if (line[0] == '#') continue;
        const char *keys[2] = { "@tssent=", "@tsexec=" };
        for (int k = 0; k < 2; ++k) {
            const char *q = strstr(line, keys[k]);
            if (!q) continue;
            long long v = strtoll(q + 8, NULL, 10);
            if (v > 0 && (best == 0 || v < best)) best = v;
        }
    }
    if (best == 0) return -1;
    *anchor_ms = best;
    return 0;
}

// The text between two '+' columns of the border, in characters.
static void slice_cell(const char *line, int from, int to, char *out, size_t n)
{
    // from/to are character positions in the line after "# "
    const char *p = line;
    int pos = 0;
    while (*p && pos < from) {
        p++;
        while ((*p & 0xC0) == 0x80) p++;
        pos++;
    }
    const char *q = p;
    while (*q && pos < to) {
        q++;
        while ((*q & 0xC0) == 0x80) q++;
        pos++;
    }
    size_t len = (size_t)(q - p);
    if (len >= n) len = n - 1;
    memcpy(out, p, len);
    out[len] = '\0';
    trim(out);
}

int plan_import_table(plan_t *p, const char *text, long long anchor_ms, char *err, size_t errn)
{
    char line[8192];
    const char *s = text;
    int line_no = 0, stage = 0, nplus = 0, cols[N_COLS + 1], map[N_COLS + 1];
    int have_tssent = 0, rows = 0, first_line = 0;
    static raw_row_t cur;
    int open = 0;

    while ((s = next_line(s, line, sizeof line)) != NULL) {
        line_no++;
        if (strncmp(line, "# ", 2) != 0) {
            if (stage > 0) break;
            continue;
        }
        const char *b = line + 2;
        if (stage == 0) {
            if (strncmp(b, "+-", 2) != 0) continue;
            nplus = 0;
            for (int i = 0; b[i] && nplus <= N_COLS; ++i)
                if (b[i] == '+') cols[nplus++] = i;
            if (nplus < 2) continue;
            stage = 1;
            continue;
        }
        if (stage == 1) {
            // Column names
            for (int c = 0; c + 1 < nplus; ++c) {
                char name[64];
                slice_cell(b, cols[c] + 1, cols[c + 1], name, sizeof name);
                map[c] = col_of(name);
                if (map[c] == C_TSSENT) have_tssent = 1;
            }
            stage = 2;
            continue;
        }
        if (stage == 2) {
            if (strncmp(b, "+=", 2) == 0) stage = 3;
            continue;
        }
        // stage 3: rows, until the bottom border
        if (strncmp(b, "+-", 2) == 0) break;
        char cells[N_COLS][CELL_MAX];
        for (int c = 0; c < N_COLS; ++c) cells[c][0] = '\0';
        for (int c = 0; c + 1 < nplus; ++c) {
            if (map[c] < 0) continue;
            slice_cell(b, cols[c] + 1, cols[c + 1], cells[map[c]], CELL_MAX);
        }
        if (cells[C_MODE][0] == '\0') {
            if (!open) continue;
            // A continuation: more lines of the cells above
            for (int c = 0; c < N_COLS; ++c) {
                if (cells[c][0] == '\0') continue;
                size_t used = strlen(cur.cell[c]);
                snprintf(cur.cell[c] + used, CELL_MAX - used, "\n%s", cells[c]);
            }
            continue;
        }
        if (open) {
            if (add_raw(p, &cur, have_tssent, anchor_ms, first_line, err, errn) != 0) return -1;
            rows++;
        }
        memcpy(cur.cell, cells, sizeof cells);
        open = 1;
        first_line = line_no;
    }
    if (stage < 3) {
        snprintf(err, errn, "no command table found ('# +---' header)");
        return -1;
    }
    if (open) {
        if (add_raw(p, &cur, have_tssent, anchor_ms, first_line, err, errn) != 0) return -1;
        rows++;
    }
    return rows;
}

// One CSV record (fields separated by commas, quotes doubled inside
// quoted fields, which may hold newlines). Returns a pointer past it, or
// NULL at the end of the text.
static const char *csv_record(const char *s, char fields[][CELL_MAX], int max, int *n)
{
    if (*s == '\0') return NULL;
    *n = 0;
    int f = 0;
    size_t k = 0;
    int quoted = 0;
    fields[0][0] = '\0';
    for (;;) {
        char c = *s;
        if (c == '\0') break;
        s++;
        if (quoted) {
            if (c == '"' && *s == '"') { c = '"'; s++; }
            else if (c == '"') { quoted = 0; continue; }
        } else if (c == '"') {
            quoted = 1;
            continue;
        } else if (c == ',') {
            if (f < max) fields[f][k] = '\0';
            f++;
            k = 0;
            if (f < max) fields[f][0] = '\0';
            continue;
        } else if (c == '\r') {
            continue;
        } else if (c == '\n') {
            break;
        }
        if (f < max && k + 1 < CELL_MAX) fields[f][k++] = c;
    }
    if (f < max) fields[f][k] = '\0';
    *n = f + 1 < max ? f + 1 : max;
    return s;
}

// "YYYY-MM-DD HH:MM[:SS]" (or with a T) to Unix ms, or -1.
static int parse_sheet_time(const char *s, long long *ms)
{
    int y, mo, d, h, mi, sec = 0;
    char sep = 0;
    int n = sscanf(s, "%d-%d-%d%c%d:%d:%d", &y, &mo, &d, &sep, &h, &mi, &sec);
    if (n < 6 || (sep != ' ' && sep != 'T')) return -1;
    struct tm tm = {0};
    tm.tm_year = y - 1900;
    tm.tm_mon = mo - 1;
    tm.tm_mday = d;
    tm.tm_hour = h;
    tm.tm_min = mi;
    tm.tm_sec = sec;
    *ms = (long long) timegm(&tm) * 1000LL;
    return 0;
}

int plan_import_csv(plan_t *p, const char *text, char *err, size_t errn)
{
    static char f[16][CELL_MAX];
    int n = 0, map[16], have_header = 0, rows = 0, rec = 0;
    long long start = 0, end = 0;
    const char *s = text;
    // A byte-order mark
    if (strncmp(s, "\xEF\xBB\xBF", 3) == 0) s += 3;
    while ((s = csv_record(s, f, 16, &n)) != NULL) {
        rec++;
        for (int i = 0; i < n; ++i) trim(f[i]);
        if (!have_header) {
            if (strcasecmp(f[0], "Start UTC") == 0 && n > 1) {
                if (parse_sheet_time(f[1], &start) != 0) {
                    snprintf(err, errn, "record %d: Start UTC '%s' is not a date and time",
                             rec, f[1]);
                    return -1;
                }
            } else if (strcasecmp(f[0], "End UTC") == 0 && n > 1) {
                parse_sheet_time(f[1], &end);
            } else if (strcasecmp(f[0], "Notes") == 0 && n > 1 && p->title[0] == '\0') {
                snprintf(p->title, sizeof p->title, "%.*s", (int) sizeof p->title - 1, f[1]);
            } else if (strcmp(f[0], "Mode") == 0) {
                for (int i = 0; i < n; ++i) map[i] = col_of(f[i]);
                have_header = 1;
            }
            continue;
        }
        int any = 0;
        for (int i = 0; i < n; ++i) if (f[i][0]) any = 1;
        if (!any) continue;
        if (start == 0) {
            snprintf(err, errn, "the sheet has no Start UTC row to place its times");
            return -1;
        }
        raw_row_t r;
        memset(&r, 0, sizeof r);
        for (int i = 0; i < n; ++i)
            if (map[i] >= 0) snprintf(r.cell[map[i]], CELL_MAX, "%.*s", CELL_MAX - 1, f[i]);
        if (add_raw(p, &r, 0, start, rec, err, errn) != 0) return -1;
        rows++;
    }
    if (!have_header) {
        snprintf(err, errn, "no 'Mode' header row found");
        return -1;
    }
    if (p->aos_ms == 0) {
        p->aos_ms = start;
        p->los_ms = end;
    }
    return rows;
}

int plan_text_puts(plan_text_t *t, const char *s)
{
    return text_puts(t, s);
}

int plan_text_printf(plan_text_t *t, const char *fmt, ...)
{
    char buf[4096];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n < 0) return -1;
    if ((size_t) n >= sizeof buf) n = (int) sizeof buf - 1;
    return text_add(t, buf, (size_t) n);
}
