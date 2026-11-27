/*

    Simple Satellite Operations  plan_io.h

    The .plan file: plain text, one "key value" per line, '#' comments,
    and "[kind]" opening each activity, so a plan can be read, diffed and
    edited by hand as well as in mission_planner. A key repeated within an
    activity adds a line to a text value (notes run over several lines).

        format 1
        title Nov 28 aurora-N MPI
        uplink_aos 2026-11-28T05:41:12Z
        uplink_los 2026-11-28T05:52:40Z
        tssent_policy team
        seed 20261128

        [preamble]
        at los+60s
        ...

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

int plan_write_text(const plan_t *p, plan_text_t *out);
// Parse plan text into p (which plan_init has prepared). `name` labels
// errors: "name:line: message". Returns 0 or -1.
int plan_read_text(plan_t *p, const char *text, const char *name, char *err, size_t errn);

// Write through a temporary file and rename, so a crash never leaves half
// a plan. Returns 0 or -1 with err set.
int plan_save(const plan_t *p, const char *path, char *err, size_t errn);
int plan_load(plan_t *p, const char *path, char *err, size_t errn);

// A whole file into a malloc'd, NUL-terminated buffer, or NULL.
char *plan_slurp(const char *path, size_t *len);

#endif // PLAN_IO_H
