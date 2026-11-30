/*

    Simple Satellite Operations  plan_export.h

    The files a plan becomes, in the CalgaryToSpace layout: the agenda
    (the rows as a '#'-commented ASCII table the way the team's tool
    prints it with polars, three blank lines, the body, a blank line),
    the team's spreadsheet as CSV, and the agenda's name. And back: the
    table at the top of an existing agenda, or a team CSV, read into raw
    activities.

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

#ifndef PLAN_EXPORT_H
#define PLAN_EXPORT_H

#include "plan.h"

// A growable string.
typedef struct {
    char *s;
    size_t n, cap;
} plan_text_t;

// The team spreadsheet's columns, in its order: Mode, tsexec Start (UTC),
// tsexec End (UTC), Interval, Telecommand, resp_fname, Repeat, Random,
// TCMD Notes.
#define PLAN_SHEET_COLS 9
#define PLAN_SHEET_CELL (PLAN_NOTES_MAX + PLAN_CMD_MAX)
extern const char *const PLAN_SHEET_HEADS[PLAN_SHEET_COLS];

// One row's cells in the team spreadsheet, exactly as the CSV writes them
// (the telecommand with its closing '!'; notes may hold line breaks).
void plan_sheet_cells(const plan_row_t *r, char cells[PLAN_SHEET_COLS][PLAN_SHEET_CELL]);

void plan_text_free(plan_text_t *t);
int plan_text_puts(plan_text_t *t, const char *s);
int plan_text_printf(plan_text_t *t, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

// The rows as the team's table, every line prefixed "# " and ending in a
// newline. The "tssent (UTC)" column is included when any row's @tssent
// is not the plan's policy (AUTO), as in the team's older sheets.
int plan_table_render(const plan_rows_t *rows, plan_text_t *out);

// The whole agenda file.
int plan_agenda_render(const plan_rows_t *rows, const plan_entries_t *entries, plan_text_t *out);

// The team's sheet as CSV: Start UTC / End UTC / Notes rows, then the
// columns their tool reads.
int plan_csv_render(const plan_t *p, const plan_rows_t *rows, plan_text_t *out);

// The section's box in the team's tabs: "Overpass - Noon" or "Overpass -
// Midnight" by the uplink AOS in local time (the caller sets TZ), and its
// Notes: the plan's title, or the activities when it has none.
void plan_sheet_title(const plan_t *p, char *out, size_t n);
void plan_sheet_notes(const plan_t *p, char *out, size_t n);

// The section as an HTML table styled like the team's tabs (the title box,
// Start UTC / End UTC / Notes on blue, the heading row, the rows, a frame
// closed by an empty row), for the clipboard: pasted at column B of a tab,
// Google Sheets keeps the formatting. plan_sheet_tsv is the same block as
// plain tab-separated text. Return 0, or -1 when out of memory.
int plan_sheet_html(const plan_t *p, const plan_rows_t *rows, plan_text_t *out);
int plan_sheet_tsv(const plan_t *p, const plan_rows_t *rows, plan_text_t *out);

// s word-wrapped to at most `cols` characters a line (UTF-8 characters,
// a word longer than a line split), so monospaced text stays inside its
// cell. Line breaks in s are kept; a space where a line breaks is
// dropped. out holds n bytes and is always terminated.
void plan_text_wrap(const char *s, int cols, char *out, size_t n);

// "YYYY-MM-DD-THHMML_agenda.txt" from the uplink AOS in local time (the
// caller sets TZ, America/Edmonton for the team's names).
void plan_agenda_filename(long long aos_ms, char *out, size_t n);

// The earliest non-zero @tssent or @tsexec in an agenda's body, ms. Times
// of day in its table are placed on or after it. Returns 0, or -1 when
// the body has none.
int plan_agenda_anchor(const char *text, long long *anchor_ms);

// Append a raw activity for each row of the table at the top of an agenda
// (times of day placed on or after anchor_ms). Returns the number of rows
// read, or -1 with err set.
int plan_import_table(plan_t *p, const char *text, long long anchor_ms, char *err, size_t errn);

// Append a raw activity for each row of a team CSV and take its Start UTC
// as the uplink AOS (and End UTC as the LOS) when the plan has none.
// Returns the number of rows read, or -1 with err set.
int plan_import_csv(plan_t *p, const char *text, char *err, size_t errn);

#endif // PLAN_EXPORT_H
