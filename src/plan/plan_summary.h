/*

    Simple Satellite Operations  plan_summary.h

    A plan as a picture to post for review: the team's agenda spreadsheet
    as they post it for a second operator's approval (a box naming the
    pass; Start UTC, End UTC and Notes; the rows in the sheet's columns,
    the same cells as the CSV), with what mission_planner's checks found
    under it. Drawn with a monospace TrueType font into a PNG.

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

#ifndef PLAN_SUMMARY_H
#define PLAN_SUMMARY_H

#include <stddef.h>

#include "plan.h"
#include "plan_check.h"

// What goes under the sheet besides the findings.
typedef struct {
    // How long the uplink takes, s (<= 0 leaves it out)
    double uplink_s;
    // Telecommands already queued on board per a recent beacon (< 0: unknown)
    int queued_before;
    // Who drew it, e.g. "mission_planner a1b2c3d4 (2026-11-27)" (NULL: left out)
    const char *maker;
} plan_summary_info_t;

// The first monospace font found in the usual places on macOS and Linux,
// or NULL.
const char *plan_summary_font(void);

// Draw the picture into png_path. Times in the box over the sheet are in
// the process's local time zone. 0, or -1 with err.
int plan_summary_png(const plan_t *p, const plan_rows_t *rows, const plan_entries_t *e,
                     const plan_findings_t *f, const plan_summary_info_t *info,
                     const char *font_path, const char *png_path, char *err, size_t errn);

#endif // PLAN_SUMMARY_H
