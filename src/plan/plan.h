/*

    Simple Satellite Operations  plan.h

    The mission planner's model. A plan is a list of activities -- a
    standard preamble, an MPI run with its pointing, a GNSS session, a
    picture, a downlink, a single raw telecommand -- each a kind with a
    table of named fields whose values are kept as text. An activity
    builds rows in the CalgaryToSpace spreadsheet model (Single or
    Interval, Repeat and Random copies), and the rows expand into the
    agenda lines simple_sat_ops uplinks, exactly as the team's
    cts1_spreadsheet_to_agenda.py would expand the same rows.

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

#ifndef PLAN_H
#define PLAN_H

#include <stddef.h>

#define PLAN_CMD_MAX    256
#define PLAN_RESP_MAX   64
#define PLAN_NOTES_MAX  512
#define PLAN_VAL_MAX    512
#define PLAN_MAX_FIELDS 40
#define PLAN_LINE_MAX   512
// An orbit uploaded at least this long before the uplink AOS went up in an
// earlier pass
#define PLAN_ORBIT_BEFORE_MS (20LL * 60 * 1000)
// The preamble's ADCS orbit, on new_tle, goes up when the TLE's epoch is
// at least this much after that of the last orbit uploaded
#define PLAN_ORBIT_NEWER_MS (24LL * 3600 * 1000)

// The MPI answers commands and sends telemetry about this long after its
// power comes on; mpi_enable_active_mode switches the power on itself and
// waits the same 5 s before recording (sat-1-rc3, mpi_command_handling.c).
#define MPI_BOOT_MS 5000

// ---- rows: the team's spreadsheet model -------------------------------------

typedef enum { ROW_SINGLE, ROW_INTERVAL } plan_mode_t;

// Where a row's @tssent comes from. AUTO follows the plan's policy; PAST
// and ZERO both send 0 ("past" and "0" in the team's sheets); EXPLICIT
// is a time the row names.
typedef enum { TSS_AUTO, TSS_PAST, TSS_ZERO, TSS_EXPLICIT } plan_tss_t;

typedef enum {
    // A counter from the uplink AOS, one second per Single row and per
    // Interval entry, as cts1_spreadsheet_to_agenda.py does today.
    TSS_POLICY_TEAM,
    // @tssent equal to each entry's @tsexec.
    TSS_POLICY_EXEC,
} plan_tss_policy_t;

typedef struct {
    plan_mode_t mode;
    plan_tss_t tss;
    // TSS_EXPLICIT: the first entry's @tssent; later Interval entries add
    // the interval to it.
    long long tssent_ms;
    // @tsexec of the (first) entry, ms; 0 runs on arrival, ahead of
    // everything timed.
    long long exec_ms;
    // ROW_INTERVAL: the last @tsexec allowed, and the step
    long long end_ms;
    int interval_s;
    // "CTS1+name(args)" or "SSO+name(args)": no tags, no closing '!'
    char cmd[PLAN_CMD_MAX];
    char resp_fname[PLAN_RESP_MAX];
    // Single rows: copies in schedule order, and copies scattered at
    // random through the file
    int repeat, random;
    // May hold '\n'
    char notes[PLAN_NOTES_MAX];
    // The activity that built it
    int act;
} plan_row_t;

typedef struct {
    plan_row_t *v;
    int n, cap;
} plan_rows_t;

// One line of the agenda body.
typedef struct {
    char line[PLAN_LINE_MAX];
    long long tssent_ms, tsexec_ms;
    // Index of its row; whether it is one of the row's Random copies
    int row;
    int random_copy;
} plan_entry_t;

typedef struct {
    plan_entry_t *v;
    int n, cap;
} plan_entries_t;

// ---- activities ---------------------------------------------------------------

typedef enum {
    // ISO UTC "YYYY-MM-DDTHH:MM:SSZ", "0" (run on arrival), or relative to
    // the uplink pass: "aos+90s", "los+2m", "los-30s"
    F_TIME,
    F_INT,
    F_NUM,
    // Seconds, with an optional s/m/h suffix: "30s", "2m", "1.5h", "45"
    F_DUR,
    F_TEXT,
    F_ENUM,
    F_BOOL,
} plan_ftype_t;

typedef struct {
    const char *key;
    const char *label;
    plan_ftype_t type;
    const char *def;
    // F_INT / F_NUM / F_DUR range (seconds for F_DUR); lo > hi: unbounded
    double lo, hi;
    // F_ENUM: the allowed values, NULL-terminated
    const char *const *names;
    const char *help;
} plan_field_t;

struct plan;
struct plan_activity;

typedef struct {
    // As written in plan files: "preamble", "mpi_run", ...
    const char *name;
    const char *title;
    const char *help;
    const plan_field_t *fields;
    int n_fields;
    // Append this activity's rows. Returns 0, or -1 with err set.
    int (*build)(const struct plan *p, const struct plan_activity *a, int act_index,
                 plan_rows_t *out, char *err, size_t errn);
} plan_kind_t;

typedef struct plan_activity {
    const plan_kind_t *kind;
    // One value per field of the kind, as text
    char val[PLAN_MAX_FIELDS][PLAN_VAL_MAX];
} plan_activity_t;

typedef struct plan {
    char title[128];
    // The uplink pass, Unix ms (0 when not chosen)
    long long aos_ms, los_ms;
    plan_tss_policy_t tss_policy;
    unsigned long long seed;
    // adcs_set_sgp4_orbit_params' arguments from the TLE the planner
    // propagates with (orbit_sgp4_params), for the preamble; empty while
    // none is loaded. The app sets it; plan files do not keep it.
    char sgp4_params[160];
    // The orbit last uploaded before the uplink pass (adcs_set_sgp4_orbit_params'
    // arguments) and when it went up; empty while not known. The app sets
    // them from its record of what was sent; plan files do not keep them.
    char last_orbit[160];
    long long last_orbit_ms;
    plan_activity_t *act;
    int n_act, cap_act;
} plan_t;

// ---- kinds ------------------------------------------------------------------

extern const plan_kind_t *const PLAN_KINDS[];
extern const int PLAN_KIND_COUNT;

const plan_kind_t *plan_kind_find(const char *name);
int plan_field_index(const plan_kind_t *k, const char *key);

// ---- plan -------------------------------------------------------------------

void plan_init(plan_t *p);
void plan_free(plan_t *p);
// Append an activity of `kind` with every field at its default. Returns
// its index, or -1 when out of memory.
int plan_add(plan_t *p, const plan_kind_t *kind);
void plan_remove(plan_t *p, int index);

// The value of field `key` in an activity (the kind's default when the
// activity has no such field), and setting it with the field's check.
const char *plan_get(const plan_activity_t *a, const char *key);
int plan_set(plan_activity_t *a, const char *key, const char *value, char *err, size_t errn);
// Check one value against its field: 0, or -1 with err set.
int plan_field_check(const plan_t *p, const plan_field_t *f, const char *value,
                     char *err, size_t errn);

// ---- values -----------------------------------------------------------------

// F_TIME to Unix ms (0 for "0"). Returns 0, or -1 with err set (a relative
// time when the plan has no uplink pass, or text that is not a time).
int plan_time_ms(const plan_t *p, const char *text, long long *ms, char *err, size_t errn);
// F_DUR to seconds. Returns 0 or -1.
int plan_dur_s(const char *text, double *s);
// "YYYY-MM-DDTHH:MM:SSZ" (also without the Z, or with a space for the T)
// to Unix ms. Returns 0 or -1.
int plan_parse_iso_ms(const char *text, long long *ms);
void plan_format_iso(long long ms, char *out, size_t n);

// ---- the ADCS orbit -----------------------------------------------------------

// The arguments of an adcs_set_sgp4_orbit_params command in a line, into
// out. Returns 1, or 0 when the line has none (or they do not fit).
int plan_orbit_args(const char *line, char *out, size_t n);
// The element set's epoch, as Unix ms, from those arguments: the last one,
// YYDDD.DDDDDDDD. Returns 0 or -1.
int plan_orbit_epoch_ms(const char *args, long long *ms);
// Whether a preamble's ADCS orbit step goes up: never without a TLE; on
// "always", always; on "new_tle", when the TLE's epoch is at least
// PLAN_ORBIT_NEWER_MS after that of the last orbit uploaded, or when that
// one is not known.
int plan_orbit_due(const plan_t *p, const plan_activity_t *preamble);

// ---- rows and entries -------------------------------------------------------

int plan_rows_push(plan_rows_t *r, const plan_row_t *row);
void plan_rows_free(plan_rows_t *r);
void plan_entries_free(plan_entries_t *e);

// Every activity's rows, in plan order. Returns 0, or -1 with err naming
// the activity (1-based) that failed.
int plan_build_rows(const plan_t *p, plan_rows_t *out, char *err, size_t errn);

// The agenda body. Single rows give `repeat` copies and Interval rows an
// entry per step; those are sorted, Single entries by @tssent and
// Interval entries by @tsexec (the team tool's keys), and then each
// Single row's `random` copies are inserted one at a time at a position
// drawn from the plan's seed. Returns 0, or -1 with err set.
int plan_expand(const plan_t *p, const plan_rows_t *rows, plan_entries_t *out,
                char *err, size_t errn);

// The agenda line for a command and its tags.
void plan_format_line(const char *cmd, long long tssent_ms, long long tsexec_ms,
                      const char *resp_fname, char *out, size_t n);

#endif // PLAN_H
