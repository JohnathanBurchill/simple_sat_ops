/*

    Simple Satellite Operations  plan_check.h

    Checks an agenda gets before it is exported, beyond the structural
    lint simple_sat_ops runs at startup (tcmd_lint, which runs here too):
    lines the auto-telecommand run would skip, response files the
    firmware would refuse, blob arguments, camera file names, @tssent
    values that would make the satellite drop a different command, the
    on-board agenda's 750 slots, whether the uplink fits the pass, and
    commands that would run on arrival because their time has passed.

    Findings carry a severity and the activity and row they came from.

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

#ifndef PLAN_CHECK_H
#define PLAN_CHECK_H

#include "plan.h"

// The flight firmware's agenda holds this many telecommands; when it is
// full the next one overwrites slot 0 (telecommand_executor.h, sat-1-rc3).
#define PLAN_AGENDA_SLOTS 750
#define PLAN_AGENDA_SLOTS_WARN 600

typedef enum { SEV_INFO = 0, SEV_WARN = 1, SEV_ERROR = 2, SEV_DANGER = 3 } plan_sev_t;

typedef struct {
    plan_sev_t sev;
    char code[24];
    // The activity and row it came from (-1: the whole agenda)
    int act, row;
    // When it applies (a @tsexec), 0 if not tied to a time
    long long t_ms;
    char msg[320];
} plan_finding_t;

typedef struct {
    plan_finding_t *v;
    int n, cap;
} plan_findings_t;

typedef struct {
    // For "already past"; 0 skips that check
    long long now_ms;
    // Telecommands already queued on board (the last beacon's count), -1
    // when unknown
    int pending;
    // The auto-telecommand run's settings: each line sent `repeats` times
    // in a row, sends at least `interval_s` apart, `preroll_s` of carrier
    // before each (simple_sat_ops' defaults: 1, 1.0 s, 0.2 s)
    int repeats;
    double interval_s;
    double preroll_s;
} plan_check_ctx_t;

void plan_check_ctx_default(plan_check_ctx_t *c);

const char *plan_sev_label(plan_sev_t s);
int plan_findings_add(plan_findings_t *f, plan_sev_t sev, const char *code, int act, int row,
                      long long t_ms, const char *fmt, ...)
    __attribute__((format(printf, 7, 8)));
void plan_findings_clear(plan_findings_t *f);
void plan_findings_free(plan_findings_t *f);
// Counts by severity into count[4], and the worst severity (-1 when none).
int plan_findings_count(const plan_findings_t *f, int count[4]);
// Sort by severity (worst first), then time.
void plan_findings_sort(plan_findings_t *f);

// When the auto-telecommand run first sends each entry, ms after it
// starts, and the whole run's length; send_ms may be NULL.
double plan_uplink_seconds(const plan_entries_t *e, const plan_check_ctx_t *c, long long *send_ms);

// Telecommands the agenda adds to the on-board queue: entries that wait
// for a time (tsexec != 0), counting a repeated @tssent once.
int plan_queue_entries(const plan_entries_t *e);

// Append the findings for a built and expanded plan.
int plan_check(const plan_t *p, const plan_rows_t *rows, const plan_entries_t *e,
               const plan_check_ctx_t *c, plan_findings_t *out);

#endif // PLAN_CHECK_H
