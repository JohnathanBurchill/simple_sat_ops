/*

    Simple Satellite Operations  plan_kinds_internal.h

    Helpers the activity builders share (plan_kinds.c, plan_kinds_ops.c).
    Not for use outside src/plan.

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

#ifndef PLAN_KINDS_INTERNAL_H
#define PLAN_KINDS_INTERNAL_H

#include "plan.h"

int    pk_time(const plan_t *p, const plan_activity_t *a, const char *key, long long *ms,
               char *err, size_t errn);
double pk_num(const plan_activity_t *a, const char *key);
int    pk_int(const plan_activity_t *a, const char *key);
double pk_dur(const plan_activity_t *a, const char *key);
int    pk_bool(const plan_activity_t *a, const char *key);
void   pk_row_init(plan_row_t *r, int act, plan_mode_t mode, long long exec_ms);
int    pk_cmd(plan_row_t *r, char *err, size_t errn, const char *fmt, ...);
int    pk_push(plan_rows_t *out, const plan_row_t *r, char *err, size_t errn);
int    pk_single(plan_rows_t *out, int act, long long exec_ms, int repeat, int random,
                 const char *note, char *err, size_t errn, const char *fmt, ...);
int    pk_downlink_step_s(double size_bytes);
// {DATE} -> YYYY-MM-DD and {TIME} -> HHMMSS of ms (UTC)
void   pk_subst(const char *tmpl, long long ms, char *out, size_t n);
int    pk_angles(const char *s, double v[3]);
int    pk_pitch_scan(const char *s, double *pitch, double *dwell, int max);
int    pk_yaw_range(const char *s, double *from, double *to);

extern const plan_kind_t PLAN_KIND_BEACON;
extern const plan_kind_t PLAN_KIND_ADCS;
extern const plan_kind_t PLAN_KIND_MPI;
extern const plan_kind_t PLAN_KIND_GNSS;
extern const plan_kind_t PLAN_KIND_CAMERA;

#endif // PLAN_KINDS_INTERNAL_H
