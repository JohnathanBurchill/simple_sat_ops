/*

    Simple Satellite Operations  plan_kinds.c

    The mission planner's activity kinds: each a table of fields and a
    function that turns an activity's values into spreadsheet rows. The
    command sequences follow what the CalgaryToSpace team has flown (see
    the agendas under Operations/Agendas and the sent_tcmd table);
    argument meanings are the firmware's at tag sat-1-rc3.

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

#include "plan.h"
#include "plan_kinds_internal.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ---- helpers shared by the builders -----------------------------------------

int pk_time(const plan_t *p, const plan_activity_t *a, const char *key, long long *ms,
            char *err, size_t errn)
{
    char e[200] = "";
    if (plan_time_ms(p, plan_get(a, key), ms, e, sizeof e) != 0) {
        snprintf(err, errn, "%s: %s", key, e);
        return -1;
    }
    return 0;
}

double pk_num(const plan_activity_t *a, const char *key)
{
    return strtod(plan_get(a, key), NULL);
}

int pk_int(const plan_activity_t *a, const char *key)
{
    return (int) strtol(plan_get(a, key), NULL, 10);
}

double pk_dur(const plan_activity_t *a, const char *key)
{
    double s = 0.0;
    plan_dur_s(plan_get(a, key), &s);
    return s;
}

int pk_bool(const plan_activity_t *a, const char *key)
{
    return strcmp(plan_get(a, key), "1") == 0;
}

void pk_row_init(plan_row_t *r, int act, plan_mode_t mode, long long exec_ms)
{
    memset(r, 0, sizeof *r);
    r->mode = mode;
    r->tss = TSS_AUTO;
    r->exec_ms = exec_ms;
    r->act = act;
    r->repeat = 1;
}

int pk_cmd(plan_row_t *r, char *err, size_t errn, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(r->cmd, sizeof r->cmd, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t) n >= sizeof r->cmd) {
        snprintf(err, errn, "a command is longer than %zu characters", sizeof r->cmd - 1);
        return -1;
    }
    return 0;
}

int pk_push(plan_rows_t *out, const plan_row_t *r, char *err, size_t errn)
{
    if (plan_rows_push(out, r) != 0) {
        snprintf(err, errn, "out of memory");
        return -1;
    }
    return 0;
}

// Push one Single row at exec_ms with the activity's repeat/random and a
// note; the command is printf-formatted.
int pk_single(plan_rows_t *out, int act, long long exec_ms, int repeat, int random,
              const char *note, char *err, size_t errn, const char *fmt, ...)
{
    plan_row_t r;
    pk_row_init(&r, act, ROW_SINGLE, exec_ms);
    r.repeat = repeat;
    r.random = random;
    snprintf(r.notes, sizeof r.notes, "%s", note ? note : "");
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(r.cmd, sizeof r.cmd, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t) n >= sizeof r.cmd) {
        snprintf(err, errn, "a command is longer than %zu characters", sizeof r.cmd - 1);
        return -1;
    }
    return pk_push(out, &r, err, errn);
}

// ---- raw --------------------------------------------------------------------

static const char *const MODE_NAMES[] = { "single", "interval", NULL };

static const plan_field_t RAW_FIELDS[] = {
    { "mode", "Mode", F_ENUM, "single", 0, -1, MODE_NAMES,
      "single: one command (with copies); interval: the command every step from 'at' to 'end'" },
    { "tssent", "tssent", F_TEXT, "auto", 0, -1, NULL,
      "auto (the plan's policy), past or 0 (send 0), or a time" },
    { "at", "tsexec", F_TIME, "los+60s", 0, -1, NULL,
      "when it runs: a UTC time, aos+N / los+N, or 0 to run on arrival" },
    { "end", "tsexec end", F_TIME, "0", 0, -1, NULL, "interval rows: the last time it may run" },
    { "every", "Interval", F_DUR, "2m", 1, 86400, NULL, "interval rows: the step" },
    { "cmd", "Telecommand", F_TEXT, "CTS1+", 0, -1, NULL,
      "CTS1+name(args) or SSO+name(args), without tags or the closing !" },
    { "resp_fname", "resp_fname", F_TEXT, "", 0, -1, NULL,
      "on-board file for the response (optional)" },
    { "repeat", "Repeat", F_INT, "1", 0, 100, NULL, "copies in schedule order (single rows)" },
    { "random", "Random", F_INT, "3", 0, 100, NULL, "copies scattered through the file (single rows)" },
    { "notes", "Notes", F_TEXT, "", 0, -1, NULL, "shown in the agenda's table" },
};

static int build_raw(const plan_t *p, const plan_activity_t *a, int act, plan_rows_t *out,
                     char *err, size_t errn)
{
    plan_row_t r;
    int interval = strcmp(plan_get(a, "mode"), "interval") == 0;
    long long at;
    if (pk_time(p, a, "at", &at, err, errn) != 0) return -1;
    pk_row_init(&r, act, interval ? ROW_INTERVAL : ROW_SINGLE, at);

    const char *tss = plan_get(a, "tssent");
    if (strcmp(tss, "auto") == 0 || tss[0] == '\0') r.tss = TSS_AUTO;
    else if (strcmp(tss, "past") == 0) r.tss = TSS_PAST;
    else if (strcmp(tss, "0") == 0) r.tss = TSS_ZERO;
    else {
        char e[200] = "";
        if (plan_time_ms(p, tss, &r.tssent_ms, e, sizeof e) != 0) {
            snprintf(err, errn, "tssent: %s", e);
            return -1;
        }
        r.tss = TSS_EXPLICIT;
    }
    if (interval) {
        if (pk_time(p, a, "end", &r.end_ms, err, errn) != 0) return -1;
        r.interval_s = (int) lround(pk_dur(a, "every"));
    }
    if (pk_cmd(&r, err, errn, "%s", plan_get(a, "cmd")) != 0) return -1;
    snprintf(r.resp_fname, sizeof r.resp_fname, "%s", plan_get(a, "resp_fname"));
    r.repeat = pk_int(a, "repeat");
    r.random = pk_int(a, "random");
    snprintf(r.notes, sizeof r.notes, "%s", plan_get(a, "notes"));
    return pk_push(out, &r, err, errn);
}

static const plan_kind_t KIND_RAW = {
    "raw", "Telecommand",
    "One telecommand, once (with copies) or at a steady interval.",
    RAW_FIELDS, (int)(sizeof RAW_FIELDS / sizeof RAW_FIELDS[0]), build_raw,
};

// ---- preamble ---------------------------------------------------------------

// What the team sends at the start of a pass. Since December only
// TCMD_require_unique_tssent goes up every pass (30 of the 30 agendas of
// 6-20 December), so it alone is on, with the ADCS orbit when the TLE is a
// day or more newer than the last one uploaded (the team sends one about
// daily). The rest go up when needed, so they are switches, off, sending
// what the team sent last: the setup after a reboot (extended beacon, GNSS
// ring, maximum uptime, MPI cut-out off, HSE clock, AX100 UART FIFO, ADCS
// time and orbit, as on 18 and 19 December). The GNSS ring blob sets
// the OBC, EPS and ADCS clocks from GNSS time itself, at most every 10
// minutes while the receiver is on. The ADCS run mode and power steps have
// not been sent since 2026-12-03; the clock sync, EPS time and UHF logging
// steps of earlier agendas are older still.
static const char *const ORBIT_MODES[] = { "new_tle", "always", "off", NULL };

static const plan_field_t PREAMBLE_FIELDS[] = {
    { "at", "Start", F_TIME, "los+60s", 0, -1, NULL, "when the first timed step runs" },
    { "spacing", "Spacing", F_DUR, "10s", 1, 600, NULL, "between timed steps" },
    { "unique_tssent", "Unique tssent", F_BOOL, "1", 0, -1, NULL,
      "config_set_int_var(TCMD_require_unique_tssent,1) on arrival, so copies run once; "
      "every pass" },
    { "time_sync", "Clock sync", F_BOOL, "0", 0, -1, NULL,
      "SSO+sync_sat_time_to_ground() on arrival (simple_sat_ops fills in the time)" },
    { "ext_beacon", "Extended beacon", F_BOOL, "0", 0, -1, NULL,
      "re-arm the extended-beacon blob (safe to repeat): after a reboot, or if it stopped" },
    { "ext_beacon_blob", "Beacon blob", F_TEXT, "blobs/extended_beacon_v7.blob", 0, -1, NULL, "" },
    { "ext_beacon_args", "Beacon args", F_TEXT, "9000;8", 0, -1, NULL,
      "interval_ms[;history_count] (v5 and later send that many stored beacons per run)" },
    { "gnss_ring", "GNSS ring", F_BOOL, "0", 0, -1, NULL,
      "re-arm the GNSS BESTXYZB ring blob (safe to repeat): after a reboot, or if it stopped" },
    { "gnss_ring_blob", "Ring blob", F_TEXT, "blobs/gnss_bestxyzb_ring_v2.blob", 0, -1, NULL, "" },
    { "gnss_ring_args", "Ring args", F_TEXT, "8000;8;TRACK_MPI", 0, -1, NULL,
      "interval_ms;records[;flags]" },
    { "reset_interval", "Max uptime", F_BOOL, "0", 0, -1, NULL,
      "config_set_int_var(STM32_system_reset_interval_sec,...): after a reboot" },
    { "reset_interval_s", "Max uptime s", F_INT, "1296000", 3600, 31536000, NULL, "15 days" },
    { "mpi_temp_off", "MPI cut-out off", F_BOOL, "0", 0, -1, NULL,
      "config_set_int_var(MPI_max_temperature_shutoff_celcius,0): the firmware's 60 C "
      "cut-out off, after a reboot" },
    { "hse_clock", "HSE clock", F_BOOL, "0", 0, -1, NULL,
      "obc_set_stm32_sysclk_to_hse(): after a reboot" },
    { "ax100_fifo", "AX100 UART FIFO", F_BOOL, "0", 0, -1, NULL,
      "exec_blob_from_fs(blobs/enable_ax100_uart_fifo_v1.blob,0,0): turns on the FIFO the "
      "firmware leaves off, without which uplinked commands can arrive garbled; after a reboot" },
    { "eps_time", "EPS time", F_BOOL, "0", 0, -1, NULL, "set_eps_time_based_on_obc_time()" },
    { "uhf_logging", "UHF logging", F_BOOL, "0", 0, -1, NULL, "log_set_sink_enabled_state(1,1)" },
    { "adcs_on", "ADCS on", F_BOOL, "0", 0, -1, NULL,
      "adcs_set_run_mode(1), then adcs_set_power_control(1,1,0,0,0,1,1,1,0,0): CubeControl "
      "and the three wheels (not sent since 2026-12-03: the ADCS stays on)" },
    { "adcs_time", "ADCS time", F_BOOL, "0", 0, -1, NULL,
      "adcs_synchronize_unix_time(): after a reboot; the GNSS ring blob also sets the ADCS "
      "clock from GNSS time" },
    { "adcs_orbit", "ADCS orbit", F_ENUM, "new_tle", 0, -1, ORBIT_MODES,
      "adcs_set_sgp4_orbit_params from the planner's TLE, so the ADCS propagates a fresh "
      "orbit. new_tle: when that TLE is a day or more newer than the last one uploaded "
      "before this pass (or that one is not known); always: as after a reboot" },
    { "repeat", "Repeat", F_INT, "1", 1, 100, NULL, "" },
    { "random", "Random", F_INT, "3", 0, 100, NULL, "" },
};

static int build_preamble(const plan_t *p, const plan_activity_t *a, int act, plan_rows_t *out,
                          char *err, size_t errn)
{
    long long t;
    if (pk_time(p, a, "at", &t, err, errn) != 0) return -1;
    long long step = (long long) llround(pk_dur(a, "spacing") * 1000.0);
    int rep = pk_int(a, "repeat"), rnd = pk_int(a, "random");

    if (pk_bool(a, "unique_tssent")
        && pk_single(out, act, 0, 5, 5, "Prevent double execution of commands", err, errn,
                     "CTS1+config_set_int_var(TCMD_require_unique_tssent,1)") != 0)
        return -1;
    if (pk_bool(a, "time_sync")
        && pk_single(out, act, 0, 1, 3, "Update satellite time", err, errn,
                     "SSO+sync_sat_time_to_ground()") != 0)
        return -1;
    // The timed steps in the order of the team's sheets
    if (pk_bool(a, "ext_beacon")) {
        if (pk_single(out, act, t, rep, rnd, "Re-enable extended beacon", err, errn,
                      "CTS1+exec_blob_from_fs(%s,0,%s)", plan_get(a, "ext_beacon_blob"),
                      plan_get(a, "ext_beacon_args")) != 0) return -1;
        t += step;
    }
    if (pk_bool(a, "gnss_ring")) {
        if (pk_single(out, act, t, rep, rnd, "GNSS ring blob", err, errn,
                      "CTS1+exec_blob_from_fs(%s,0,%s)", plan_get(a, "gnss_ring_blob"),
                      plan_get(a, "gnss_ring_args")) != 0) return -1;
        t += step;
    }
    if (pk_bool(a, "reset_interval")) {
        if (pk_single(out, act, t, rep, rnd, "Set the maximum uptime", err, errn,
                      "CTS1+config_set_int_var(STM32_system_reset_interval_sec,%d)",
                      pk_int(a, "reset_interval_s")) != 0) return -1;
        t += step;
    }
    if (pk_bool(a, "mpi_temp_off")) {
        if (pk_single(out, act, t, rep, rnd, "MPI over-temperature cut-out off", err, errn,
                      "CTS1+config_set_int_var(MPI_max_temperature_shutoff_celcius,0)") != 0)
            return -1;
        t += step;
    }
    if (pk_bool(a, "hse_clock")) {
        if (pk_single(out, act, t, rep, rnd, "Switch OBC clock to the higher accuracy HSE",
                      err, errn, "CTS1+obc_set_stm32_sysclk_to_hse()") != 0) return -1;
        t += step;
    }
    if (pk_bool(a, "ax100_fifo")) {
        if (pk_single(out, act, t, rep, rnd, "Enable the AX100 UART FIFO", err, errn,
                      "CTS1+exec_blob_from_fs(blobs/enable_ax100_uart_fifo_v1.blob,0,0)") != 0)
            return -1;
        t += step;
    }
    if (pk_bool(a, "eps_time")) {
        if (pk_single(out, act, t, rep, rnd, "Update EPS time", err, errn,
                      "CTS1+set_eps_time_based_on_obc_time()") != 0) return -1;
        t += step;
    }
    if (pk_bool(a, "uhf_logging")) {
        if (pk_single(out, act, t, rep, rnd, "Enable UHF logging", err, errn,
                      "CTS1+log_set_sink_enabled_state(1,1)") != 0) return -1;
        t += step;
    }
    if (pk_bool(a, "adcs_on")) {
        if (pk_single(out, act, t, rep, rnd, "Enable ADCS usage", err, errn,
                      "CTS1+adcs_set_run_mode(1)") != 0) return -1;
        t += step;
        if (pk_single(out, act, t, rep, rnd, "Main power + 3 reaction wheels", err, errn,
                      "CTS1+adcs_set_power_control(1,1,0,0,0,1,1,1,0,0)") != 0) return -1;
        t += step;
    }
    if (pk_bool(a, "adcs_time")) {
        if (pk_single(out, act, t, rep, rnd, "Update ADCS time", err, errn,
                      "CTS1+adcs_synchronize_unix_time()") != 0) return -1;
        t += step;
    }
    // Left out while no TLE is loaded (plan_check holds the commands then if
    // it is set to always), and on new_tle while the TLE is not new
    if (plan_orbit_due(p, a)) {
        if (pk_single(out, act, t, rep, rnd, "ADCS orbit parameters from the latest TLE", err,
                      errn, "CTS1+adcs_set_sgp4_orbit_params(%s)", p->sgp4_params) != 0)
            return -1;
    }
    return 0;
}

static const plan_kind_t KIND_PREAMBLE = {
    "preamble", "Pass preamble",
    "The team's start of a pass: unique tssent, every pass. Switch on the rest when needed: "
    "after a reboot the extended beacon, GNSS ring, maximum uptime, MPI cut-out off, HSE "
    "clock, AX100 UART FIFO, ADCS time, and the ADCS orbit set to always. The ADCS orbit "
    "goes up by itself when the TLE is a day or more newer than the last one uploaded.",
    PREAMBLE_FIELDS, (int)(sizeof PREAMBLE_FIELDS / sizeof PREAMBLE_FIELDS[0]), build_preamble,
};

// ---- downlink ---------------------------------------------------------------

static const plan_field_t DOWNLINK_FIELDS[] = {
    { "file", "File", F_TEXT, "", 0, -1, NULL, "on-board path, e.g. mpi_data/2026-10-22_165500Z.mpi" },
    { "offset", "Offset", F_INT, "0", 0, 1e9, NULL, "first byte" },
    { "length", "Length", F_INT, "0", 0, 1e9, NULL, "bytes to send; 0 sends the whole file" },
    { "size", "Size estimate", F_INT, "0", 0, 1e9, NULL,
      "bytes expected, to pace the repeats at 750 B/s (0: unknown)" },
    { "blob", "Blob", F_TEXT, "blobs/bulk_downlink_start_v2.blob", 0, -1, NULL, "" },
    { "from", "From", F_TIME, "los+60s", 0, -1, NULL, "first request" },
    { "to", "To", F_TIME, "los+20m", 0, -1, NULL, "last request no later than" },
    { "every", "Every", F_DUR, "0", 0, 86400, NULL,
      "between requests; 0 paces it from the size (at least 2 min)" },
    { "notes", "Notes", F_TEXT, "", 0, -1, NULL, "" },
};

// The team's pacing: a request every size / 750 B/s, in whole minutes,
// never closer than two minutes.
int pk_downlink_step_s(double size_bytes)
{
    if (size_bytes <= 0.0) return 120;
    int s = (int) ceil(size_bytes / 750.0);
    s = (s + 59) / 60 * 60;
    return s < 120 ? 120 : s;
}

static int build_downlink(const plan_t *p, const plan_activity_t *a, int act, plan_rows_t *out,
                          char *err, size_t errn)
{
    const char *file = plan_get(a, "file");
    if (file[0] == '\0') {
        snprintf(err, errn, "no file to downlink");
        return -1;
    }
    plan_row_t r;
    long long from, to;
    if (pk_time(p, a, "from", &from, err, errn) != 0) return -1;
    if (pk_time(p, a, "to", &to, err, errn) != 0) return -1;
    pk_row_init(&r, act, ROW_INTERVAL, from);
    r.end_ms = to;
    double every = pk_dur(a, "every");
    r.interval_s = every > 0.0 ? (int) lround(every) : pk_downlink_step_s(pk_num(a, "size"));
    if (pk_cmd(&r, err, errn, "CTS1+exec_blob_from_fs(%s,0,%s;%d;%d)", plan_get(a, "blob"),
               file, pk_int(a, "offset"), pk_int(a, "length")) != 0)
        return -1;
    const char *n = plan_get(a, "notes");
    snprintf(r.notes, sizeof r.notes, "%s", n[0] ? n : "Downlink file");
    return pk_push(out, &r, err, errn);
}

static const plan_kind_t KIND_DOWNLINK = {
    "downlink", "File downlink",
    "Ask for a file again and again with the bulk-downlink blob, so every pass in "
    "the window can catch some of it.",
    DOWNLINK_FIELDS, (int)(sizeof DOWNLINK_FIELDS / sizeof DOWNLINK_FIELDS[0]), build_downlink,
};

// ---- the table --------------------------------------------------------------

const plan_kind_t *const PLAN_KINDS[] = {
    &KIND_PREAMBLE,
    &PLAN_KIND_BEACON,
    &PLAN_KIND_ADCS,
    &PLAN_KIND_MPI,
    &PLAN_KIND_GNSS,
    &PLAN_KIND_CAMERA,
    &KIND_DOWNLINK,
    &KIND_RAW,
};
const int PLAN_KIND_COUNT = (int)(sizeof PLAN_KINDS / sizeof PLAN_KINDS[0]);
