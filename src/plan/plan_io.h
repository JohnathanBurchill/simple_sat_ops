/*

    Simple Satellite Operations  plan_io.h

    A plan is kept in its agenda. The agenda's first lines are the plan as
    '#:' comments, which simple_sat_ops skips like any other comment; the
    team's table and the commands follow, built from those lines. Opening
    the agenda in mission_planner reads the plan back from them.

        #: format 1
        #: title Nov 28 aurora-N MPI
        #: uplink_aos 2026-11-28T05:41:12Z
        #: uplink_los 2026-11-28T05:52:40Z
        #: tssent_policy team
        #: seed 20261128
        #:
        #: [preamble]
        #: at los+60s
        ...

    Inside the '#:' lines the plan is plain text, one "key value" per
    line, with "[kind]" opening each activity, so it can be read and
    edited by hand. A key repeated within an activity adds a line to a
    text value (notes run over several lines). Files from before the plan
    moved into the agenda hold the same lines without the '#:'.

    An agenda whose plan fails its checks is still written, but with its
    commands held: each one behind '#! ', so simple_sat_ops sends none of
    them, under a note at the top saying why.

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

#ifndef PLAN_IO_H
#define PLAN_IO_H

#include "plan.h"
#include "plan_export.h"

#define PLAN_FORMAT_VERSION 1

// What starts a plan line in an agenda, and a held command
#define PLAN_AGENDA_TAG "#:"
#define PLAN_HELD_TAG "#! "

// The plan as text, without the '#:' tags.
int plan_write_text(const plan_t *p, plan_text_t *out);
// Parse plan text into p (which plan_init has prepared). `name` labels
// errors: "name:line: message". Returns 0 or -1.
int plan_read_text(plan_t *p, const char *text, const char *name, char *err, size_t errn);

// The agenda file: the plan's lines tagged '#:', then the team's table
// and the commands (plan_agenda_render). `hold`, when not NULL, is why the
// commands are held: they are written behind '#! ' under a note saying
// so, and rows and entries may be NULL (a plan that does not build).
// Returns 0, or -1 when out of memory.
int plan_agenda_file_render(const plan_t *p, const plan_rows_t *rows, const plan_entries_t *e,
                            const char *hold, plan_text_t *out);

// The plan in an agenda's '#:' lines, or in a plan file from before they
// existed. Error line numbers are the file's. The ADCS orbit parameters
// the agenda's commands carry, if any, become p->sgp4_params, so the plan
// writes those commands again until the app loads a TLE of its own.
// Returns 0, or -1 with err set (a file without a plan says so).
int plan_read_agenda(plan_t *p, const char *text, const char *name, char *err, size_t errn);

// Whether an agenda's commands, held or not, are the lines e would write,
// in order: 1 when they are, 0 when they differ (edited by hand since).
int plan_agenda_commands_match(const char *text, const plan_entries_t *e);

// The same for the lines p writes: 1, 0, or -1 when p does not build.
int plan_agenda_matches_plan(const plan_t *p, const char *text);

// Write t to path through a temporary file and a rename, so a crash never
// leaves half a file. Returns 0, or -1 with err set.
int plan_write_file(const char *path, const plan_text_t *t, char *err, size_t errn);
// Read the plan from the agenda (or older plan file) at path.
int plan_load(plan_t *p, const char *path, char *err, size_t errn);

// A whole file into a malloc'd, NUL-terminated buffer, or NULL.
char *plan_slurp(const char *path, size_t *len);

#endif // PLAN_IO_H
