/*

    Simple Satellite Operations  plan_check.c

    See plan_check.h.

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

#include "plan_check.h"
#include "blob_catalog.h"
#include "tcmd_lint.h"
#include "uplink_time.h"

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// The firmware's @resp_fname limit (TCMD_MAX_RESP_FNAME_LEN, sat-1-rc3)
#define RESP_FNAME_MAX 63
// camera_capture's file name buffer is char[32]
#define CAMERA_NAME_MAX 31
// COMMS_BEACON_FRIENDLY_MESSAGE_SIZE is 42 with its terminator
#define BEACON_MESSAGE_MAX 41

void plan_check_ctx_default(plan_check_ctx_t *c)
{
    memset(c, 0, sizeof *c);
    c->pending = -1;
    c->repeats = 1;
    c->interval_s = 1.0;
    c->preroll_s = 0.2;
}

const char *plan_sev_label(plan_sev_t s)
{
    switch (s) {
        case SEV_INFO:   return "note";
        case SEV_WARN:   return "warning";
        case SEV_ERROR:  return "error";
        case SEV_DANGER: return "danger";
    }
    return "?";
}

int plan_findings_add(plan_findings_t *f, plan_sev_t sev, const char *code, int act, int row,
                      long long t_ms, const char *fmt, ...)
{
    if (f->n == f->cap) {
        int nc = f->cap ? 2 * f->cap : 32;
        plan_finding_t *g = realloc(f->v, (size_t) nc * sizeof *g);
        if (!g) return -1;
        f->v = g;
        f->cap = nc;
    }
    plan_finding_t *x = &f->v[f->n++];
    memset(x, 0, sizeof *x);
    x->sev = sev;
    snprintf(x->code, sizeof x->code, "%s", code);
    x->act = act;
    x->row = row;
    x->t_ms = t_ms;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(x->msg, sizeof x->msg, fmt, ap);
    va_end(ap);
    return 0;
}

void plan_findings_clear(plan_findings_t *f)
{
    f->n = 0;
}

void plan_findings_free(plan_findings_t *f)
{
    free(f->v);
    f->v = NULL;
    f->n = f->cap = 0;
}

int plan_findings_count(const plan_findings_t *f, int count[4])
{
    int worst = -1;
    for (int i = 0; i < 4; ++i) count[i] = 0;
    for (int i = 0; i < f->n; ++i) {
        count[f->v[i].sev]++;
        if ((int) f->v[i].sev > worst) worst = (int) f->v[i].sev;
    }
    return worst;
}

static int by_severity(const void *a, const void *b)
{
    const plan_finding_t *x = a, *y = b;
    if (x->sev != y->sev) return (int) y->sev - (int) x->sev;
    if (x->t_ms != y->t_ms) return (x->t_ms > y->t_ms) - (x->t_ms < y->t_ms);
    return x->row - y->row;
}

void plan_findings_sort(plan_findings_t *f)
{
    if (f->n > 1) qsort(f->v, (size_t) f->n, sizeof f->v[0], by_severity);
}

double plan_uplink_seconds(const plan_entries_t *e, const plan_check_ctx_t *c, long long *send_ms)
{
    double t = 0.0, last = 0.0;
    int rep = c->repeats > 0 ? c->repeats : 1;
    for (int i = 0; i < e->n; ++i) {
        if (send_ms) send_ms[i] = (long long)(t * 1000.0);
        double burst = tcmd_burst_seconds(strlen(e->v[i].line), c->preroll_s);
        double slot = burst > c->interval_s ? burst : c->interval_s;
        t += slot * rep;
        last = burst;
    }
    // The run's last send has no interval after it
    if (e->n > 0 && c->interval_s > last) t -= c->interval_s - last;
    return t;
}

static long long entry_tssent_cmp_key(const plan_entry_t *x)
{
    return x->tssent_ms;
}

static int by_tssent(const void *a, const void *b)
{
    const plan_entry_t *const *x = a, *const *y = b;
    long long p = entry_tssent_cmp_key(*x), q = entry_tssent_cmp_key(*y);
    return (p > q) - (p < q);
}

int plan_queue_entries(const plan_entries_t *e)
{
    int n = 0;
    const plan_entry_t **v = malloc((size_t)(e->n ? e->n : 1) * sizeof *v);
    if (!v) return -1;
    int nv = 0;
    for (int i = 0; i < e->n; ++i) {
        if (e->v[i].tsexec_ms == 0) continue;
        if (e->v[i].tssent_ms == 0) n++;
        else v[nv++] = &e->v[i];
    }
    qsort(v, (size_t) nv, sizeof *v, by_tssent);
    for (int i = 0; i < nv; ++i)
        if (i == 0 || v[i]->tssent_ms != v[i - 1]->tssent_ms) n++;
    free(v);
    return n;
}

// The command's name ("camera_capture") and its arguments (the text
// inside the first parentheses).
static void split_cmd(const char *cmd, char *name, size_t nn, char *args, size_t an)
{
    const char *s = cmd;
    const char *plus = strchr(s, '+');
    if (plus) s = plus + 1;
    const char *open = strchr(s, '(');
    size_t len = open ? (size_t)(open - s) : strlen(s);
    snprintf(name, nn, "%.*s", (int) len, s);
    args[0] = '\0';
    if (open) {
        const char *close = strrchr(open, ')');
        size_t al = close ? (size_t)(close - open - 1) : strlen(open + 1);
        snprintf(args, an, "%.*s", (int) al, open + 1);
    }
}

// The n-th comma-separated argument, trimmed.
static void comma_arg(const char *args, int n, char *out, size_t on)
{
    const char *p = args;
    for (int i = 0; i < n; ++i) {
        p = strchr(p, ',');
        if (!p) {
            out[0] = '\0';
            return;
        }
        p++;
    }
    while (*p == ' ') p++;
    size_t len = strcspn(p, ",");
    while (len > 0 && p[len - 1] == ' ') len--;
    snprintf(out, on, "%.*s", (int) len, p);
}

static int idempotent(const char *name)
{
    static const char *const SAFE[] = {
        "config_set_int_var", "config_set_str_var", "eps_set_channel_enabled",
        "mpi_disable_active_mode", "gnss_disable_firehose_storage_mode",
        "adcs_set_commanded_attitude_angles", "adcs_attitude_control_mode",
        "adcs_attitude_estimation_mode", "adcs_set_run_mode", "adcs_set_power_control",
        "obc_set_stm32_sysclk_to_hse", "set_eps_time_based_on_obc_time",
        "adcs_synchronize_unix_time", "log_set_sink_enabled_state", NULL,
    };
    for (int i = 0; SAFE[i]; ++i)
        if (strcmp(SAFE[i], name) == 0) return 1;
    return 0;
}

static void check_row(const plan_t *p, const plan_row_t *row, int r, const char *line,
                      size_t maxlen, plan_findings_t *out)
{
    int act = row->act;
    long long t = row->exec_ms;
    char msg[512] = "";
    tcmd_lint_severity_t ls = tcmd_lint_command(line, msg, sizeof msg);
    if (ls != TCMD_LINT_OK) {
        plan_sev_t s = ls == TCMD_LINT_DANGER ? SEV_DANGER : ls == TCMD_LINT_ERROR ? SEV_ERROR
                                                                                    : SEV_WARN;
        plan_findings_add(out, s, "lint", act, r, t, "%s", msg);
    }
    if (maxlen > TCMD_RF_MAX_LEN)
        plan_findings_add(out, SEV_ERROR, "rf-length", act, r, t,
                          "%zu characters: the auto-telecommand run skips lines over %d",
                          maxlen, TCMD_RF_MAX_LEN);

    if (row->resp_fname[0]) {
        size_t n = strlen(row->resp_fname);
        int bad = 0;
        for (const char *c = row->resp_fname; *c; ++c)
            if (!isalnum((unsigned char) *c) && !strchr("_.-/", *c)) bad = 1;
        if (bad || n > RESP_FNAME_MAX)
            plan_findings_add(out, SEV_ERROR, "resp-fname", act, r, t,
                              "@resp_fname '%s': the firmware takes letters, digits and _.-/, "
                              "at most %d characters", row->resp_fname, RESP_FNAME_MAX);
    }

    char name[64], args[PLAN_CMD_MAX];
    split_cmd(row->cmd, name, sizeof name, args, sizeof args);
    // {DATE} and {TIME} are filled in only where a kind's help says so
    if (strchr(row->cmd, '{') || strchr(row->cmd, '}') || strchr(row->resp_fname, '{'))
        plan_findings_add(out, SEV_ERROR, "template-left", act, r, t,
                          "a {DATE}/{TIME} placeholder is still in the command; this field "
                          "takes the file's real name");
    // The firmware ends the arguments at the first ')', and simple_sat_ops
    // strips a ' #' to the end of the line as a comment.
    if (strpbrk(args, "()@!") || strstr(args, " #"))
        plan_findings_add(out, SEV_ERROR, "arg-chars", act, r, t,
                          "the arguments hold ( ) @ ! or ' #', which end the command early "
                          "on board or on the ground");

    if (strcmp(name, "camera_capture") == 0) {
        char file[PLAN_CMD_MAX], light[16];
        comma_arg(args, 0, file, sizeof file);
        comma_arg(args, 1, light, sizeof light);
        if (strlen(file) > CAMERA_NAME_MAX)
            plan_findings_add(out, SEV_ERROR, "camera-name", act, r, t,
                              "camera file '%s' is %zu characters; camera_capture keeps %d",
                              file, strlen(file), CAMERA_NAME_MAX);
        if (strlen(light) != 1 || !strchr("dmns", light[0]))
            plan_findings_add(out, SEV_ERROR, "camera-light", act, r, t,
                              "camera light '%s' is not d, m, n or s", light);
    } else if (strcmp(name, "exec_blob_from_fs") == 0) {
        char path[256], buffer[16], bargs[PLAN_CMD_MAX];
        if (blob_split_exec(row->cmd, path, sizeof path, buffer, sizeof buffer, bargs,
                            sizeof bargs) == 0) {
            if (strcmp(buffer, "0") != 0 && strcmp(buffer, "1") != 0 && strcmp(buffer, "2") != 0)
                plan_findings_add(out, SEV_ERROR, "blob-buffer", act, r, t,
                                  "the blob's second argument is the load buffer, 0, 1 or 2 "
                                  "(the firmware finds the blob's own arguments by assuming "
                                  "one digit); got '%s'", buffer);
            const blob_info_t *b = blob_find(path);
            char e[256];
            if (!b)
                plan_findings_add(out, SEV_WARN, "blob-unknown", act, r, t,
                                  "%s is not in the blob catalogue; its arguments are unchecked",
                                  path);
            else if (blob_check_args(b, bargs, e, sizeof e) != 0)
                plan_findings_add(out, SEV_ERROR, "blob-args", act, r, t, "%s", e);
        }
    } else if (strcmp(name, "config_set_str_var") == 0) {
        char var[64], val[PLAN_CMD_MAX];
        comma_arg(args, 0, var, sizeof var);
        comma_arg(args, 1, val, sizeof val);
        if (strcmp(var, "COMMS_beacon_friendly_message_str") == 0 && strlen(val) > BEACON_MESSAGE_MAX)
            plan_findings_add(out, SEV_ERROR, "beacon-msg", act, r, t,
                              "the beacon message is %zu characters; it holds %d",
                              strlen(val), BEACON_MESSAGE_MAX);
    }

    int zero = row->tss == TSS_PAST || row->tss == TSS_ZERO
            || (row->tss == TSS_AUTO && p->tss_policy == TSS_POLICY_EXEC && row->exec_ms == 0);
    int copies = row->mode == ROW_SINGLE ? row->repeat + row->random : 1;
    if (zero && copies > 1 && strncmp(row->cmd, "SSO+", 4) != 0 && !idempotent(name))
        plan_findings_add(out, SEV_WARN, "tssent0-copies", act, r, t,
                          "@tssent=0 is never remembered on board, so each of the %d copies of "
                          "%s runs", copies, name);
}

// The command part of an agenda line, before its tags.
static size_t cmd_part_len(const char *line)
{
    const char *at = strstr(line, "@tssent=");
    return at ? (size_t)(at - line) : strlen(line);
}

int plan_check(const plan_t *p, const plan_rows_t *rows, const plan_entries_t *e,
               const plan_check_ctx_t *c, plan_findings_t *out)
{
    int nr = rows->n;
    int *rep = malloc((size_t)(nr ? nr : 1) * sizeof *rep);
    size_t *maxlen = calloc((size_t)(nr ? nr : 1), sizeof *maxlen);
    char *flag_late = calloc((size_t)(nr ? nr : 1), 1);
    char *flag_past = calloc((size_t)(nr ? nr : 1), 1);
    long long *send = malloc((size_t)(e->n ? e->n : 1) * sizeof *send);
    const plan_entry_t **v = malloc((size_t)(e->n ? e->n : 1) * sizeof *v);
    int rc = -1;
    if (!rep || !maxlen || !flag_late || !flag_past || !send || !v) goto done;

    for (int r = 0; r < nr; ++r) rep[r] = -1;
    for (int i = 0; i < e->n; ++i) {
        int r = e->v[i].row;
        if (r < 0 || r >= nr) continue;
        if (rep[r] < 0) rep[r] = i;
        size_t len = strlen(e->v[i].line);
        if (len > maxlen[r]) maxlen[r] = len;
    }
    for (int r = 0; r < nr; ++r) {
        char line[PLAN_LINE_MAX];
        const plan_row_t *row = &rows->v[r];
        if (rep[r] >= 0) snprintf(line, sizeof line, "%s", e->v[rep[r]].line);
        else plan_format_line(row->cmd, 0, row->exec_ms, row->resp_fname, line, sizeof line);
        check_row(p, row, r, line, maxlen[r], out);
    }

    // ---- a preamble whose ADCS orbit step has no TLE to come from (the
    // builder leaves the step out); and one on new_tle that leaves it out
    // because the TLE is not a day newer than the last orbit uploaded
    for (int i = 0; i < p->n_act; ++i) {
        if (strcmp(p->act[i].kind->name, "preamble") != 0) continue;
        const char *mode = plan_get(&p->act[i], "adcs_orbit");
        if (p->sgp4_params[0] == '\0' && strcmp(mode, "always") == 0)
            plan_findings_add(out, SEV_ERROR, "no-tle", i, -1, 0,
                              "no TLE is loaded for the ADCS orbit parameters; load one, or "
                              "set 'ADCS orbit' to new_tle or off");
        long long now_ep, last_ep;
        if (strcmp(mode, "new_tle") == 0 && p->sgp4_params[0] && !plan_orbit_due(p, &p->act[i])
            && plan_orbit_epoch_ms(p->sgp4_params, &now_ep) == 0
            && plan_orbit_epoch_ms(p->last_orbit, &last_ep) == 0) {
            char a[24], b[24], c[24];
            plan_format_iso(now_ep, a, sizeof a);
            plan_format_iso(last_ep, b, sizeof b);
            plan_format_iso(p->last_orbit_ms, c, sizeof c);
            plan_findings_add(out, SEV_INFO, "orbit-current", i, -1, 0,
                              "the ADCS orbit is not sent: the TLE (epoch %.16sZ) is less than "
                              "a day newer than the orbit uploaded %.16sZ (epoch %.16sZ); set "
                              "'ADCS orbit' to always to send it", a, c, b);
        }
    }

    // ---- a @tssent shared by two different commands
    int nv = 0;
    for (int i = 0; i < e->n; ++i)
        if (e->v[i].tssent_ms != 0) v[nv++] = &e->v[i];
    qsort(v, (size_t) nv, sizeof *v, by_tssent);
    for (int i = 1; i < nv; ++i) {
        const plan_entry_t *a = v[i - 1], *b = v[i];
        if (a->tssent_ms != b->tssent_ms) continue;
        size_t la = cmd_part_len(a->line), lb = cmd_part_len(b->line);
        int same_cmd = la == lb && strncmp(a->line, b->line, la) == 0;
        if (same_cmd && a->tsexec_ms == b->tsexec_ms) continue;
        const plan_row_t *rb = &rows->v[b->row];
        plan_findings_add(out, SEV_ERROR, "tssent-clash", rb->act, b->row, b->tsexec_ms,
                          "@tssent=%lld is also used by a different command (%.*s); once "
                          "unique tssent is on, the satellite drops whichever arrives second",
                          b->tssent_ms, (int)(la < 80 ? la : 80), a->line);
    }

    // ---- the on-board agenda's slots
    int q = plan_queue_entries(e);
    int total = q + (c->pending > 0 ? c->pending : 0);
    if (total > PLAN_AGENDA_SLOTS)
        plan_findings_add(out, SEV_ERROR, "capacity", -1, -1, 0,
                          "%d timed telecommands%s, over the %d slots of the on-board agenda: "
                          "the extra ones overwrite the oldest", q,
                          c->pending > 0 ? " plus those already queued" : "", PLAN_AGENDA_SLOTS);
    else if (total > PLAN_AGENDA_SLOTS_WARN)
        plan_findings_add(out, SEV_WARN, "capacity", -1, -1, 0,
                          "%d timed telecommands%s of the %d on-board slots", total,
                          c->pending > 0 ? " (with those already queued)" : "", PLAN_AGENDA_SLOTS);

    // ---- the uplink against the pass, and times already gone
    double up = plan_uplink_seconds(e, c, send);
    if (p->aos_ms && p->los_ms > p->aos_ms) {
        double pass_s = (p->los_ms - p->aos_ms) / 1000.0;
        if (up > pass_s) {
            int cut = 0;
            while (cut < e->n && send[cut] / 1000.0 < pass_s) cut++;
            plan_findings_add(out, SEV_WARN, "uplink-time", -1, -1, 0,
                              "sending takes about %.0f s and the pass lasts %.0f s: the run "
                              "stops at LOS after line %d of %d", up, pass_s, cut, e->n);
        }
        for (int i = 0; i < e->n; ++i) {
            const plan_entry_t *x = &e->v[i];
            if (x->tsexec_ms == 0 || x->row < 0 || x->row >= nr || flag_late[x->row]) continue;
            long long t_send = p->aos_ms + send[i] + 1000;
            if (x->tsexec_ms < t_send) {
                flag_late[x->row] = 1;
                plan_findings_add(out, SEV_WARN, "runs-on-arrival", rows->v[x->row].act, x->row,
                                  x->tsexec_ms, "its time comes before it is sent (about %.0f s "
                                  "into the uplink), so it runs on arrival, out of order",
                                  send[i] / 1000.0);
            }
        }
    }
    if (c->now_ms) {
        if (p->aos_ms && p->aos_ms < c->now_ms)
            plan_findings_add(out, SEV_WARN, "uplink-past", -1, -1, p->aos_ms,
                              "the uplink pass has already begun");
        for (int i = 0; i < e->n; ++i) {
            const plan_entry_t *x = &e->v[i];
            if (x->tsexec_ms == 0 || x->tsexec_ms >= c->now_ms || x->row < 0 || x->row >= nr
                || flag_past[x->row])
                continue;
            flag_past[x->row] = 1;
            plan_findings_add(out, SEV_WARN, "past", rows->v[x->row].act, x->row, x->tsexec_ms,
                              "its time has already passed");
        }
    }
    rc = 0;
done:
    free(rep);
    free(maxlen);
    free(flag_late);
    free(flag_past);
    free(send);
    free(v);
    return rc;
}
