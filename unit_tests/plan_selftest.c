/*

    Simple Satellite Operations  unit_tests/plan_selftest.c

    The activity builders against what the CalgaryToSpace team flew:

    - The whole agenda for 2026-09-17 (fixtures/agendas/
      2026-09-16T1136L_agenda.txt: preamble, ADCS set-up, a picture, an
      MPI run 60 s on / 5 s off, downlinks), rebuilt from activities: every
      row's command, time, mode, end and step must match the agenda's own
      table.
    - The 2026-10-28 MPI pitch scan and the 2026-10-10 GNSS firehose, as
      this station's sent_tcmd table recorded them.
    - The preamble against the standard steps of the team's 2026-11-28
      Noon sheet, and a fixed-pointing MPI run against the agenda flown on
      2026-11-29 (2026-11-29-T1117L_agenda.txt).
    - The yaw sweep: pointed at its first yaw ahead of the run, one turn
      command where the run would stop, the recording on through the turn.

    And the value parsers and field checks at their edges.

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

#include "tap.h"

// tap_bail reports but carries on; these tests cannot.
#define BAIL(...) do { tap_bail(__VA_ARGS__); exit(1); } while (0)

#include "plan.h"
#include "plan_export.h"
#include "plan_io.h"
#include "plan_kinds_internal.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef FIXTURE_DIR
#error "FIXTURE_DIR must point at unit_tests/fixtures"
#endif

static long long T(const char *iso)
{
    long long ms = 0;
    if (plan_parse_iso_ms(iso, &ms) != 0) BAIL("bad time %s", iso);
    return ms;
}

static int add(plan_t *p, const char *kind, const char *const *kv)
{
    int i = plan_add(p, plan_kind_find(kind));
    if (i < 0) BAIL("cannot add %s", kind);
    char err[256];
    for (int k = 0; kv[k]; k += 2)
        if (plan_set(&p->act[i], kv[k], kv[k + 1], err, sizeof err) != 0)
            BAIL("%s.%s: %s", kind, kv[k], err);
    return i;
}

static int same_row(const plan_row_t *a, const plan_row_t *b)
{
    if (a->mode != b->mode || a->exec_ms != b->exec_ms || strcmp(a->cmd, b->cmd) != 0)
        return 0;
    if (a->mode == ROW_INTERVAL && (a->end_ms != b->end_ms || a->interval_s != b->interval_s))
        return 0;
    return 1;
}

static void test_sept17(void)
{
    char path[1024];
    snprintf(path, sizeof path, "%s/agendas/2026-09-16T1136L_agenda.txt", FIXTURE_DIR);
    char *text = plan_slurp(path, NULL);
    if (!text) BAIL("cannot read %s", path);
    plan_t fx;
    plan_init(&fx);
    long long anchor;
    char err[512] = "";
    plan_agenda_anchor(text, &anchor);
    if (plan_import_table(&fx, text, anchor, err, sizeof err) < 0) BAIL("%s", err);
    free(text);
    plan_rows_t want = {0};
    plan_build_rows(&fx, &want, err, sizeof err);

    plan_t p;
    plan_init(&p);
    p.aos_ms = T("2026-09-17T05:30:00Z");
    p.los_ms = T("2026-09-17T05:40:00Z");
    // The preamble follows the team's November order (beacon before the
    // clocks), so September's order takes two of them: the clock steps,
    // then the beacon and the maximum uptime
    add(&p, "preamble", (const char *const[]) {
        "at", "2026-09-17T05:47:00Z", "time_sync", "1", "hse_clock", "1", "eps_time", "1",
        "ext_beacon", "0", "gnss_ring", "0", "reset_interval", "0", "mpi_temp_off", "0",
        "adcs_on", "0", "adcs_time", "1", "adcs_orbit", "off", NULL });
    add(&p, "preamble", (const char *const[]) {
        "at", "2026-09-17T05:47:30Z", "unique_tssent", "0", "gnss_ring", "0",
        "mpi_temp_off", "0", "adcs_on", "0", "adcs_time", "0", "adcs_orbit", "off",
        "ext_beacon", "1", "ext_beacon_blob", "blobs/extended_beacon_v4.blob", "ext_beacon_args", "9000",
        "reset_interval", "1", "reset_interval_s", "2592000", NULL });
    add(&p, "adcs", (const char *const[]) {
        "at", "2026-09-17T05:47:50Z", "run_mode", "enabled", "power", "wheels",
        "est_params", "0.0002,0.000000001,10,0.0001,0.0001,0.001,0.0000001,0,0,0,0,0,0,0,2,0,0",
        "estimation", "full_ekf", "sd_log", "start", "control", "y_thomson", NULL });
    add(&p, "adcs", (const char *const[]) {
        "at", "2026-09-17T06:19:00Z", "control", "y_wheel_steady", NULL });
    add(&p, "camera", (const char *const[]) {
        "at", "2026-09-17T07:11:48Z", "light", "n", NULL });
    add(&p, "mpi_run", (const char *const[]) {
        "start", "2026-09-17T07:11:58Z", "stop", "2026-09-17T07:14:40Z",
        "length", "0", "on_s", "60s", "off_s", "5s", NULL });
    add(&p, "adcs", (const char *const[]) {
        "at", "2026-09-17T07:49:00Z", "sd_log", "stop", NULL });
    add(&p, "downlink", (const char *const[]) {
        "file", "camera/2026-09-17_071148Z.img", "from", "2026-09-17T08:22:26Z",
        "to", "2026-09-17T08:38:10Z", "every", "2m", NULL });
    const char *const sd[][2] = {
        { "2026-09-17T14:41:47Z", "2026-09-17T14:52:08Z" },
        { "2026-09-17T15:07:37Z", "2026-09-17T15:32:52Z" },
        { "2026-09-17T16:09:27Z", "2026-09-17T16:28:59Z" },
    };
    for (int k = 0; k < 3; ++k)
        add(&p, "raw", (const char *const[]) {
            "mode", "interval", "at", sd[k][0], "end", sd[k][1], "every", "3m",
            "cmd", "CTS1+exec_blob_from_fs(blobs/adcs_get_latest_sd_file_v1.blob,0,0)", NULL });

    plan_rows_t got = {0};
    int rc = plan_build_rows(&p, &got, err, sizeof err);
    tap_okf(rc == 0, "2026-09-17 plan builds (%s)", err);
    tap_okf(got.n == want.n, "as many rows as the agenda's table: %d (got %d)", want.n, got.n);
    int matched = 0;
    char used[256] = {0};
    for (int i = 0; i < want.n; ++i) {
        int hit = -1;
        for (int j = 0; j < got.n && hit < 0; ++j)
            if (!used[j] && same_row(&want.v[i], &got.v[j])) hit = j;
        if (hit >= 0) {
            used[hit] = 1;
            matched++;
        } else {
            tap_diag("no activity row for: %s at %lld", want.v[i].cmd, want.v[i].exec_ms);
        }
    }
    tap_okf(matched == want.n, "every row of the 2026-09-17 agenda comes from an activity "
            "(%d of %d)", matched, want.n);

    plan_rows_free(&got);
    plan_rows_free(&want);
    plan_free(&p);
    plan_free(&fx);
}

typedef struct {
    const char *at;
    const char *cmd;
} step_t;

static void expect_steps(const char *what, const plan_rows_t *rows, const step_t *s, int n)
{
    int all = 1;
    for (int k = 0; k < n; ++k) {
        long long t = T(s[k].at);
        int hit = 0;
        for (int i = 0; i < rows->n && !hit; ++i)
            hit = rows->v[i].exec_ms == t && strcmp(rows->v[i].cmd, s[k].cmd) == 0;
        if (!hit) {
            all = 0;
            tap_diag("%s: missing %s %s", what, s[k].at, s[k].cmd);
        }
    }
    tap_okf(all, "%s: every flown step at its time", what);
}

static void test_pitch_scan(void)
{
    plan_t p;
    plan_init(&p);
    add(&p, "mpi_run", (const char *const[]) {
        "start", "2026-10-28T08:04:30Z", "stop", "2026-10-28T08:07:30Z", "length", "0",
        "power_lead", "570s", "power_off", "0", "no_temp_cutout", "1",
        "mpi_cmd_hex", "54 43 05 03 E8", "pointing", "pitch_scan", "pitch_scan", "-30:10,30:170",
        "control", "keep", "point_lead", "0",
        "sd_log", "1", "sd_log_hex", "80 61 00 30 80 00 00 08 00 00 0A 00 00",
        "sd_log_after", "17m30s", NULL });
    plan_rows_t rows = {0};
    char err[256] = "";
    tap_okf(plan_build_rows(&p, &rows, err, sizeof err) == 0, "pitch scan builds (%s)", err);
    const step_t flown[] = {
        { "2026-10-28T07:55:00Z", "CTS1+adcs_generic_command(104,80 61 00 30 80 00 00 08 00 00 0A 00 00)" },
        { "2026-10-28T07:55:10Z", "CTS1+adcs_set_commanded_attitude_angles(0.0,-30.0,0.0)" },
        { "2026-10-28T07:55:20Z", "CTS1+config_set_int_var(MPI_max_temperature_shutoff_celcius,0)" },
        { "2026-10-28T07:55:30Z", "CTS1+eps_set_channel_enabled(mpi_5v,1)" },
        { "2026-10-28T07:55:40Z", "CTS1+eps_set_channel_enabled(mpi_12v,1)" },
        { "2026-10-28T07:55:50Z", "CTS1+mpi_send_command_get_response_hex(54 43 05 03 E8)" },
        { "2026-10-28T08:04:30Z", "CTS1+mpi_enable_active_mode(mpi_data/2026-10-28_080430Z.mpi)" },
        { "2026-10-28T08:04:40Z", "CTS1+adcs_set_commanded_attitude_angles(0.0,30.0,0.0)" },
        { "2026-10-28T08:07:30Z", "CTS1+mpi_disable_active_mode()" },
        { "2026-10-28T08:25:00Z", "CTS1+adcs_set_sd_log_config(1, ,0,0)" },
    };
    expect_steps("2026-10-28 pitch scan", &rows, flown, (int)(sizeof flown / sizeof flown[0]));
    // The team reset the angles at 08:15; the builder resets one step
    // after the stop. Either way, after the run and before the log stops.
    int reset = 0;
    for (int i = 0; i < rows.n; ++i)
        if (strcmp(rows.v[i].cmd, "CTS1+adcs_set_commanded_attitude_angles(0.0,0.0,0.0)") == 0
            && rows.v[i].exec_ms > T("2026-10-28T08:07:30Z")
            && rows.v[i].exec_ms < T("2026-10-28T08:25:00Z"))
            reset = 1;
    tap_okf(reset, "the angles go back to zero between the stop and the log's end");
    tap_okf(rows.n == 11, "nothing else: 11 rows (got %d)", rows.n);

    // A lead too short for the set-up steps is refused
    plan_set(&p.act[0], "power_lead", "30s", err, sizeof err);
    tap_okf(plan_build_rows(&p, &rows, err, sizeof err) != 0, "a 30 s lead for six steps is refused");
    plan_rows_free(&rows);
    plan_free(&p);
}

// mpi_enable_active_mode switches the MPI on and waits its 5 s boot, so a
// run gets power lines only to send the MPI a command first, and that
// command waits the boot after the 12 V line however close the steps are.
static void test_mpi_power(void)
{
    plan_t p;
    plan_init(&p);
    add(&p, "mpi_run", (const char *const[]) {
        "start", "2026-12-01T06:00:00Z", "random", "0", NULL });
    plan_rows_t rows = {0};
    char err[256] = "";
    int rc = plan_build_rows(&p, &rows, err, sizeof err);
    tap_okf(rc == 0 && rows.n == 2 && strstr(rows.v[0].cmd, "mpi_enable_active_mode(")
            && strstr(rows.v[1].cmd, "mpi_disable_active_mode("),
            "a plain run: 30 s by default, the enable and the disable, no power lines (%d rows)",
            rows.n);
    tap_okf(rc == 0 && rows.n == 2 && rows.v[1].exec_ms - rows.v[0].exec_ms == 30000,
            "... the disable 30 s after the enable");
    plan_rows_free(&rows);

    plan_set(&p.act[0], "mpi_cmd_hex", "54 43 05 03 E8", err, sizeof err);
    rc = plan_build_rows(&p, &rows, err, sizeof err);
    const step_t cmd[] = {
        { "2026-12-01T05:59:30Z", "CTS1+eps_set_channel_enabled(mpi_5v,1)" },
        { "2026-12-01T05:59:40Z", "CTS1+eps_set_channel_enabled(mpi_12v,1)" },
        { "2026-12-01T05:59:50Z", "CTS1+mpi_send_command_get_response_hex(54 43 05 03 E8)" },
        { "2026-12-01T06:00:00Z", "CTS1+mpi_enable_active_mode(mpi_data/2026-12-01_060000Z.mpi)" },
        { "2026-12-01T06:00:30Z", "CTS1+mpi_disable_active_mode()" },
    };
    expect_steps("a run with an MPI command", &rows, cmd, (int)(sizeof cmd / sizeof cmd[0]));
    tap_okf(rc == 0 && rows.n == 5, "... power 30 s before the start, no power-off lines "
            "(%d rows)", rows.n);
    plan_rows_free(&rows);

    // Steps 2 s apart: the command still waits the boot
    plan_set(&p.act[0], "spacing", "2s", err, sizeof err);
    rc = plan_build_rows(&p, &rows, err, sizeof err);
    long long t12 = 0, tcmd = 0;
    for (int i = 0; i < rows.n; ++i) {
        if (strcmp(rows.v[i].cmd, "CTS1+eps_set_channel_enabled(mpi_12v,1)") == 0) t12 = rows.v[i].exec_ms;
        if (strstr(rows.v[i].cmd, "mpi_send_command_get_response_hex(")) tcmd = rows.v[i].exec_ms;
    }
    tap_okf(rc == 0 && t12 && tcmd - t12 == MPI_BOOT_MS && tcmd < T("2026-12-01T06:00:00Z"),
            "steps 2 s apart: the command %lld ms after the 12 V line, before the start",
            tcmd - t12);
    plan_rows_free(&rows);

    // Power off after, asked for: both channels off after the stop
    plan_set(&p.act[0], "spacing", "10s", err, sizeof err);
    plan_set(&p.act[0], "power_off", "1", err, sizeof err);
    rc = plan_build_rows(&p, &rows, err, sizeof err);
    int off = 0;
    for (int i = 0; i < rows.n; ++i)
        if (strstr(rows.v[i].cmd, "_enabled(mpi_") && strstr(rows.v[i].cmd, ",0)")
            && rows.v[i].exec_ms > T("2026-12-01T06:00:30Z"))
            off++;
    tap_okf(rc == 0 && off == 2, "power off after: both channels off after the stop (%d)", off);
    plan_rows_free(&rows);
    plan_free(&p);
}

// An MPI run in a plan file: a stop and no length records until the stop (how
// every run was written before the length existed); neither, the 30 s
// default; both, the length.
static void test_length_file(void)
{
    static const char HEAD[] = "format 1\nuplink_aos 2026-12-01T05:00:00Z\n"
                               "uplink_los 2026-12-01T05:10:00Z\n";
    static const struct { const char *body; long long want_ms; const char *what; } C[] = {
        { "[mpi_run]\nstart los+20m\nstop los+23m\n", 180000, "a stop and no length: until the stop" },
        { "[mpi_run]\nstart los+20m\n", 30000, "neither: the 30 s default" },
        { "[mpi_run]\nstart los+20m\nlength 45s\nstop los+23m\n", 45000, "both: the length" },
        { "[mpi_run]\nstart los+20m\nstop los+23m\n[raw]\nat los+1m\ncmd CTS1+hello()\n", 180000,
          "a stop and no length, then another activity: until the stop" },
    };
    for (int k = 0; k < (int)(sizeof C / sizeof C[0]); ++k) {
        char text[512], err[256] = "";
        snprintf(text, sizeof text, "%s%s", HEAD, C[k].body);
        plan_t p;
        plan_init(&p);
        plan_rows_t rows = {0};
        long long t0 = 0, t1 = 0;
        int rc = plan_read_text(&p, text, "test", err, sizeof err);
        if (rc == 0) rc = plan_build_rows(&p, &rows, err, sizeof err);
        for (int i = 0; i < rows.n; ++i) {
            if (strstr(rows.v[i].cmd, "mpi_enable_active_mode(")) t0 = rows.v[i].exec_ms;
            if (strstr(rows.v[i].cmd, "mpi_disable_active_mode(")) t1 = rows.v[i].exec_ms;
        }
        tap_okf(rc == 0 && t1 - t0 == C[k].want_ms, "plan file, %s (%lld s; %s)", C[k].what,
                (t1 - t0) / 1000, err);
        plan_rows_free(&rows);
        plan_free(&p);
    }
}

static void test_firehose(void)
{
    plan_t p;
    plan_init(&p);
    add(&p, "gnss", (const char *const[]) {
        "action", "firehose", "at", "2026-10-10T07:14:20Z", "boot_wait", "10s",
        "file", "gnss_data/{DATE}_rangecmpb.gnss", "duration", "95m", NULL });
    plan_rows_t rows = {0};
    char err[256] = "";
    tap_okf(plan_build_rows(&p, &rows, err, sizeof err) == 0, "firehose builds (%s)", err);
    const step_t flown[] = {
        { "2026-10-10T07:14:20Z", "CTS1+exec_blob_from_fs(blobs/gnss_bestxyzb_ring_v2.blob,0,0;0;STOP)" },
        { "2026-10-10T07:14:30Z", "CTS1+eps_set_channel_enabled(gnss,1)" },
        { "2026-10-10T07:14:40Z", "CTS1+gnss_send_cmd_ascii(log rangecmpb ontime 30)" },
        { "2026-10-10T07:14:50Z", "CTS1+gnss_enable_firehose_storage_mode(gnss_data/2026-10-10_rangecmpb.gnss)" },
        { "2026-10-10T08:49:50Z", "CTS1+gnss_disable_firehose_storage_mode()" },
        { "2026-10-10T08:50:00Z", "CTS1+gnss_send_cmd_ascii(unlogall)" },
        { "2026-10-10T08:50:10Z", "CTS1+eps_set_channel_enabled(gnss,0)" },
        { "2026-10-10T08:50:20Z", "CTS1+exec_blob_from_fs(blobs/gnss_bestxyzb_ring_v2.blob,0,9000;5)" },
    };
    expect_steps("2026-10-10 firehose", &rows, flown, (int)(sizeof flown / sizeof flown[0]));
    tap_okf(rows.n == 8, "nothing else: 8 rows (got %d)", rows.n);

    // The default boot wait puts the log request a minute after power-on
    plan_set(&p.act[0], "boot_wait", "60s", err, sizeof err);
    plan_build_rows(&p, &rows, err, sizeof err);
    int late = 0;
    for (int i = 0; i < rows.n; ++i)
        if (strcmp(rows.v[i].cmd, "CTS1+gnss_send_cmd_ascii(log rangecmpb ontime 30)") == 0)
            late = rows.v[i].exec_ms == T("2026-10-10T07:15:30Z");
    tap_okf(late, "a 60 s boot wait: the log request at 07:15:30");

    // Stopping by deleting the blobs re-arms the beacon right after
    plan_set(&p.act[0], "ring_stop_by", "delete_blobs", err, sizeof err);
    plan_build_rows(&p, &rows, err, sizeof err);
    tap_okf(rows.n == 9 && strcmp(rows.v[0].cmd, "CTS1+agenda_delete_by_name(exec_blob_from_fs)") == 0
            && strcmp(rows.v[1].cmd, "CTS1+exec_blob_from_fs(blobs/extended_beacon_v7.blob,0,9000;8)") == 0
            && rows.v[1].exec_ms == rows.v[0].exec_ms + 10000,
            "delete_blobs: delete, then the beacon re-armed 10 s later");
    plan_rows_free(&rows);
    plan_free(&p);
}

static void test_values(void)
{
    plan_t p;
    plan_init(&p);
    long long ms = 0;
    char err[256] = "";
    tap_okf(plan_time_ms(&p, "los+60s", &ms, err, sizeof err) != 0,
            "a relative time with no uplink pass is refused");
    p.aos_ms = T("2026-11-28T05:41:12Z");
    p.los_ms = T("2026-11-28T05:52:40Z");
    tap_okf(plan_time_ms(&p, "los+2m", &ms, err, sizeof err) == 0 && ms == p.los_ms + 120000,
            "los+2m");
    tap_okf(plan_time_ms(&p, "aos-30s", &ms, err, sizeof err) == 0 && ms == p.aos_ms - 30000,
            "aos-30s");
    tap_okf(plan_time_ms(&p, "aos", &ms, err, sizeof err) == 0 && ms == p.aos_ms, "aos");
    tap_okf(plan_time_ms(&p, "0", &ms, err, sizeof err) == 0 && ms == 0, "0 runs on arrival");
    tap_okf(plan_time_ms(&p, "2026-11-28T06:00:00", &ms, err, sizeof err) == 0
            && ms == T("2026-11-28T06:00:00Z"), "an ISO time without the Z");
    tap_okf(plan_time_ms(&p, "tomorrow", &ms, err, sizeof err) != 0, "'tomorrow' is refused");
    tap_okf(plan_time_ms(&p, "2026-11-28T06:00:00+01", &ms, err, sizeof err) != 0,
            "an offset other than Z is refused");

    double s;
    tap_okf(plan_dur_s("90", &s) == 0 && s == 90.0, "90 is seconds");
    tap_okf(plan_dur_s("1.5h", &s) == 0 && s == 5400.0, "1.5h");
    tap_okf(plan_dur_s("2m", &s) == 0 && s == 120.0, "2m");
    tap_okf(plan_dur_s("2 min", &s) != 0, "'2 min' is not a plan duration");
    tap_okf(plan_dur_s("17m30s", &s) == 0 && s == 1050.0, "17m30s");
    tap_okf(plan_dur_s("1h30m", &s) == 0 && s == 5400.0, "1h30m");
    tap_okf(plan_dur_s("5m 90", &s) != 0, "a bare number after a unit is refused");
    tap_okf(plan_dur_s("", &s) != 0, "empty is not a duration");

    int i = plan_add(&p, plan_kind_find("mpi_run"));
    plan_activity_t *a = &p.act[i];
    tap_okf(plan_set(a, "pointing", "spin", err, sizeof err) != 0, "an unknown pointing is refused");
    tap_okf(plan_set(a, "nth", "0", err, sizeof err) != 0, "crossing 0 is below the range");
    tap_okf(plan_set(a, "nth", "1", err, sizeof err) == 0, "crossing 1 is allowed");
    tap_okf(plan_set(a, "power_off", "yes", err, sizeof err) != 0, "a bool is 0 or 1");
    tap_okf(plan_set(a, "colour", "red", err, sizeof err) != 0, "an unknown field is refused");

    // The team's downlink pacing: size / 750 B/s in whole minutes, >= 2 min
    tap_okf(pk_downlink_step_s(0) == 120, "unknown size: every 2 min");
    tap_okf(pk_downlink_step_s(1000) == 120, "a small file: still 2 min");
    tap_okf(pk_downlink_step_s(280800) == 420, "280800 B (375 s): every 7 min");
    tap_okf(pk_downlink_step_s(90000) == 120, "90000 B (120 s): exactly 2 min");
    tap_okf(pk_downlink_step_s(90750) == 180, "90750 B (121 s): 3 min");

    double pitch[4], dwell[4];
    tap_okf(pk_pitch_scan("-30:10,30:170", pitch, dwell, 4) == 2 && pitch[0] == -30.0
            && dwell[1] == 170.0, "a pitch scan parses");
    tap_okf(pk_pitch_scan("-30:0", pitch, dwell, 4) < 0, "a zero dwell is refused");
    tap_okf(pk_pitch_scan("-30", pitch, dwell, 4) < 0, "a pitch with no dwell is refused");

    char out[64];
    pk_subst("camera/{DATE}_{TIME}Z.img", T("2026-09-17T07:11:48Z"), out, sizeof out);
    tap_okf(strcmp(out, "camera/2026-09-17_071148Z.img") == 0, "{DATE}_{TIME}: %s", out);
    plan_free(&p);
}

// The preamble against the team's sheet of 2026-11-28, section "Overpass -
// Noon" (19:15-19:23 UTC): the steps it sent every pass then, as typed, at
// LOS + 60 s, 10 s apart, with that day's beacon (v5, 9000;5) and ring
// (9000;5) arguments; the orbit parameters are the ones typed there, given
// as the app would give them.
static void test_preamble_team(void)
{
    plan_t p;
    plan_init(&p);
    p.aos_ms = T("2026-11-28T19:15:00Z");
    p.los_ms = T("2026-11-28T19:23:00Z");
    snprintf(p.sgp4_params, sizeof p.sgp4_params, "%s",
             "97.3828,0.0007645,227.6668,171.3515,0.00021335,15.23826190,188.7856,26332.46764043");
    add(&p, "preamble", (const char *const[]) {
        "ext_beacon", "1", "gnss_ring", "1", "reset_interval", "1", "mpi_temp_off", "1",
        "hse_clock", "1", "adcs_on", "1", "adcs_time", "1", "adcs_orbit", "always",
        "reset_interval_s", "1296000", "gnss_ring_args", "9000;5",
        "ext_beacon_blob", "blobs/extended_beacon_v5.blob", "ext_beacon_args", "9000;5", NULL });
    plan_rows_t rows = {0};
    char err[256] = "";
    tap_okf(plan_build_rows(&p, &rows, err, sizeof err) == 0, "the team's preamble builds (%s)", err);
    const step_t sheet[] = {
        { "2026-11-28T19:24:00Z", "CTS1+exec_blob_from_fs(blobs/extended_beacon_v5.blob,0,9000;5)" },
        { "2026-11-28T19:24:10Z", "CTS1+exec_blob_from_fs(blobs/gnss_bestxyzb_ring_v2.blob,0,9000;5)" },
        { "2026-11-28T19:24:20Z", "CTS1+config_set_int_var(STM32_system_reset_interval_sec,1296000)" },
        { "2026-11-28T19:24:30Z", "CTS1+config_set_int_var(MPI_max_temperature_shutoff_celcius,0)" },
        { "2026-11-28T19:24:40Z", "CTS1+obc_set_stm32_sysclk_to_hse()" },
        { "2026-11-28T19:24:50Z", "CTS1+adcs_set_run_mode(1)" },
        { "2026-11-28T19:25:00Z", "CTS1+adcs_set_power_control(1,1,0,0,0,1,1,1,0,0)" },
        { "2026-11-28T19:25:10Z", "CTS1+adcs_synchronize_unix_time()" },
        { "2026-11-28T19:25:20Z", "CTS1+adcs_set_sgp4_orbit_params(97.3828,0.0007645,227.6668,"
                                  "171.3515,0.00021335,15.23826190,188.7856,26332.46764043)" },
    };
    expect_steps("2026-11-28 Noon", &rows, sheet, (int)(sizeof sheet / sizeof sheet[0]));
    int tss = 0;
    for (int i = 0; i < rows.n; ++i)
        tss += rows.v[i].exec_ms == 0
               && strcmp(rows.v[i].cmd, "CTS1+config_set_int_var(TCMD_require_unique_tssent,1)") == 0;
    tap_okf(tss == 1 && rows.n == 10, "... with unique tssent on arrival and nothing else "
            "(%d rows)", rows.n);
    plan_rows_free(&rows);

    // No TLE yet: the orbit step is left out (plan_check holds the commands)
    p.sgp4_params[0] = '\0';
    plan_build_rows(&p, &rows, err, sizeof err);
    int orbit = 0;
    for (int i = 0; i < rows.n; ++i) orbit += strstr(rows.v[i].cmd, "sgp4_orbit_params") != NULL;
    tap_okf(rows.n == 9 && orbit == 0, "without a TLE the orbit step is left out (%d rows)", rows.n);
    plan_rows_free(&rows);
    plan_free(&p);
}

// The preamble's defaults against the team's practice since December: by
// itself, with its TLE already uploaded, only unique tssent on arrival; and with the reboot steps switched
// on, the setup of the agenda for the pass of 2026-12-20 05:19-05:28 UTC
// (Operations/20261219/2319LT), as sent, at LOS + 12 s, 10 s apart, with its
// orbit parameters
static void test_preamble_now(void)
{
    plan_t p;
    plan_init(&p);
    p.aos_ms = T("2026-12-20T05:19:37Z");
    p.los_ms = T("2026-12-20T05:28:25Z");
    snprintf(p.sgp4_params, sizeof p.sgp4_params, "%s",
             "97.3829,0.0009438,247.8394,107.8371,0.00010944,15.24058928,252.3897,26352.95391352");
    snprintf(p.last_orbit, sizeof p.last_orbit, "%s", p.sgp4_params);
    add(&p, "preamble", (const char *const[]) { NULL });
    plan_rows_t rows = {0};
    char err[256] = "";
    tap_okf(plan_build_rows(&p, &rows, err, sizeof err) == 0, "the default preamble builds (%s)", err);
    tap_okf(rows.n == 1 && rows.v[0].exec_ms == 0
            && strcmp(rows.v[0].cmd, "CTS1+config_set_int_var(TCMD_require_unique_tssent,1)") == 0,
            "by default: unique tssent on arrival and nothing else (%d rows)", rows.n);
    plan_rows_free(&rows);

    plan_free(&p);
    plan_init(&p);
    p.aos_ms = T("2026-12-20T05:19:37Z");
    p.los_ms = T("2026-12-20T05:28:25Z");
    snprintf(p.sgp4_params, sizeof p.sgp4_params, "%s",
             "97.3829,0.0009438,247.8394,107.8371,0.00010944,15.24058928,252.3897,26352.95391352");
    add(&p, "preamble", (const char *const[]) {
        "at", "los+12s", "gnss_ring", "1", "reset_interval", "1", "mpi_temp_off", "1",
        "hse_clock", "1", "ax100_fifo", "1", "adcs_time", "1", "adcs_orbit", "always", NULL });
    tap_okf(plan_build_rows(&p, &rows, err, sizeof err) == 0, "the reboot steps build (%s)", err);
    const step_t sent[] = {
        { "2026-12-20T05:28:37Z", "CTS1+exec_blob_from_fs(blobs/gnss_bestxyzb_ring_v2.blob,0,8000;8;TRACK_MPI)" },
        { "2026-12-20T05:28:47Z", "CTS1+config_set_int_var(STM32_system_reset_interval_sec,1296000)" },
        { "2026-12-20T05:28:57Z", "CTS1+config_set_int_var(MPI_max_temperature_shutoff_celcius,0)" },
        { "2026-12-20T05:29:07Z", "CTS1+obc_set_stm32_sysclk_to_hse()" },
        { "2026-12-20T05:29:17Z", "CTS1+exec_blob_from_fs(blobs/enable_ax100_uart_fifo_v1.blob,0,0)" },
        { "2026-12-20T05:29:27Z", "CTS1+adcs_synchronize_unix_time()" },
        { "2026-12-20T05:29:37Z", "CTS1+adcs_set_sgp4_orbit_params(97.3829,0.0009438,247.8394,"
                                  "107.8371,0.00010944,15.24058928,252.3897,26352.95391352)" },
    };
    expect_steps("2026-12-20 05:28 setup", &rows, sent, (int)(sizeof sent / sizeof sent[0]));
    tap_okf(rows.n == 8, "... with unique tssent on arrival (%d rows)", rows.n);
    plan_rows_free(&rows);
    plan_free(&p);
}

// The preamble's ADCS orbit on new_tle, the default, against December's
// uploads: on 2026-12-20 at 05:29Z the team sent the TLE of epoch 352.95,
// 1.5 days after the one it had sent on 12-19 at 07:14Z (epoch 351.44)
static void test_orbit_new_tle(void)
{
    static const char NEW[] =
        "97.3829,0.0009438,247.8394,107.8371,0.00010944,15.24058928,252.3897,26352.95391352";
    static const char PRE[] = "97.3825,0.0009354,246.3524,112.3244,0.00015712,15.24050000,247.8986,";
    static const struct { const char *mode, *last_epoch; int sent; const char *what; } C[] = {
        { "new_tle", "26351.44381266", 1, "1.5 days newer than the last one uploaded: sent" },
        { "new_tle", "26352.95391352", 0, "the one uploaded last: not sent" },
        { "new_tle", "26351.95391352", 1, "exactly a day newer: sent" },
        { "new_tle", "26351.95391353", 0, "just under a day newer: not sent" },
        { "new_tle", "26353.50000000", 0, "older than the last one uploaded: not sent" },
        { "new_tle", NULL, 1, "the last upload not known: sent" },
        { "always", "26352.95391352", 1, "always, the one uploaded last: sent" },
        { "off", NULL, 0, "off: not sent" },
    };
    for (int k = 0; k < (int)(sizeof C / sizeof C[0]); ++k) {
        plan_t p;
        plan_init(&p);
        p.aos_ms = T("2026-12-20T05:19:37Z");
        p.los_ms = T("2026-12-20T05:28:25Z");
        snprintf(p.sgp4_params, sizeof p.sgp4_params, "%s", NEW);
        if (C[k].last_epoch)
            snprintf(p.last_orbit, sizeof p.last_orbit, "%s%s", PRE, C[k].last_epoch);
        add(&p, "preamble", (const char *const[]) { "adcs_orbit", C[k].mode, NULL });
        plan_rows_t rows = {0};
        char err[256] = "";
        int rc = plan_build_rows(&p, &rows, err, sizeof err);
        int sent = 0, at = 0;
        for (int i = 0; i < rows.n; ++i)
            if (strstr(rows.v[i].cmd, "+adcs_set_sgp4_orbit_params(") != NULL) {
                sent++;
                at = rows.v[i].exec_ms == T("2026-12-20T05:29:25Z")
                     && strstr(rows.v[i].cmd, NEW) != NULL;
            }
        tap_okf(rc == 0 && sent == C[k].sent && (!sent || at), "ADCS orbit %s, %s (%d rows%s%s)",
                C[k].mode, C[k].what, rows.n, err[0] ? "; " : "", err);
        plan_rows_free(&rows);
        plan_free(&p);
    }
}

// The epoch in the orbit's arguments, against the TLE: 26352.95391352 is
// day 352 of 2026 (18 December) and 0.95391352 of a day, 82418.128 s
static void test_orbit_epoch(void)
{
    long long ms = 0;
    tap_okf(plan_orbit_epoch_ms("97.3829,0.0009438,247.8394,107.8371,0.00010944,15.24058928,"
                                "252.3897,26352.95391352", &ms) == 0
            && ms == T("2026-12-18T22:53:38Z") + 128, "epoch 26352.95391352 is 2026-12-18 22:53:38.128");
    tap_okf(plan_orbit_epoch_ms("1,2,57001.5", &ms) == 0 && ms == T("1957-01-01T12:00:00Z"),
            "a two-digit year of 57 is 1957");
    tap_okf(plan_orbit_epoch_ms("1,2,26000.5", &ms) != 0, "day 0: not an epoch");
    tap_okf(plan_orbit_epoch_ms("26352.95", &ms) != 0 && plan_orbit_epoch_ms("1,x", &ms) != 0,
            "no arguments before it, or no number: not an epoch");
}

// Plans saved while the ADCS orbit was a switch open with it as always or off
static void test_orbit_old_switch(void)
{
    static const char *const V[][2] = { { "1", "always" }, { "0", "off" } };
    for (int k = 0; k < 2; ++k) {
        char text[256], err[256] = "";
        snprintf(text, sizeof text, "format 1\nuplink_aos 2026-12-01T05:00:00Z\n"
                 "uplink_los 2026-12-01T05:10:00Z\n[preamble]\nadcs_orbit %s\n", V[k][0]);
        plan_t p;
        plan_init(&p);
        int rc = plan_read_text(&p, text, "test", err, sizeof err);
        tap_okf(rc == 0 && p.n_act == 1 && strcmp(plan_get(&p.act[0], "adcs_orbit"), V[k][1]) == 0,
                "an old plan's 'adcs_orbit %s' reads as %s (%s)", V[k][0], V[k][1], err);
        plan_free(&p);
    }
}

// A fixed-pointing run against the agenda flown on 2026-11-29
// (Operations/Agendas/2026-11-29-T1117L_agenda.txt): XYZ wheel control and
// the angles 7 min 6 s ahead, 30 s at the STEVE entry, then back to zero
// and to sun tracking.
static void test_mpi_pointing(void)
{
    plan_t p;
    plan_init(&p);
    add(&p, "mpi_run", (const char *const[]) {
        "start", "2026-11-29T17:40:06Z", "pointing", "fixed", "point_lead", "7m6s",
        "file", "mpi_data/2026-11/{DATE}_{TIME}Z.mpi", NULL });
    plan_rows_t rows = {0};
    char err[256] = "";
    tap_okf(plan_build_rows(&p, &rows, err, sizeof err) == 0, "fixed pointing builds (%s)", err);
    const step_t flown[] = {
        { "2026-11-29T17:33:00Z", "CTS1+adcs_attitude_control_mode(5,0)" },
        { "2026-11-29T17:33:10Z", "CTS1+adcs_set_commanded_attitude_angles(0.0,-60.0,0.0)" },
        { "2026-11-29T17:40:06Z", "CTS1+mpi_enable_active_mode(mpi_data/2026-11/2026-11-29_174006Z.mpi)" },
        { "2026-11-29T17:40:36Z", "CTS1+mpi_disable_active_mode()" },
        { "2026-11-29T17:40:46Z", "CTS1+adcs_set_commanded_attitude_angles(0.0,0.0,0.0)" },
        { "2026-11-29T17:40:56Z", "CTS1+adcs_attitude_control_mode(6,0)" },
    };
    expect_steps("2026-11-29 STEVE run", &rows, flown, (int)(sizeof flown / sizeof flown[0]));
    tap_okf(rows.n == 6, "... and nothing else (%d rows)", rows.n);
    plan_rows_free(&rows);

    // Keep the control mode: no mode commands at all
    plan_set(&p.act[0], "control", "keep", err, sizeof err);
    plan_build_rows(&p, &rows, err, sizeof err);
    int modes = 0;
    for (int i = 0; i < rows.n; ++i) modes += strstr(rows.v[i].cmd, "control_mode(") != NULL;
    tap_okf(modes == 0 && rows.n == 4, "control 'keep': no mode changes (%d rows)", rows.n);
    plan_rows_free(&rows);

    // Control after 'keep' stays in XYZ wheel control
    plan_set(&p.act[0], "control", "xyz_wheel", err, sizeof err);
    plan_set(&p.act[0], "control_after", "keep", err, sizeof err);
    plan_build_rows(&p, &rows, err, sizeof err);
    modes = 0;
    for (int i = 0; i < rows.n; ++i) modes += strstr(rows.v[i].cmd, "control_mode(") != NULL;
    tap_okf(modes == 1 && rows.n == 5, "control after 'keep': only the switch to XYZ (%d rows)",
            rows.n);
    plan_rows_free(&rows);

    // A lead too short for the switch and the angles is refused
    plan_set(&p.act[0], "point_lead", "5s", err, sizeof err);
    tap_okf(plan_build_rows(&p, &rows, err, sizeof err) != 0, "a 5 s pointing lead is refused");
    plan_rows_free(&rows);
    plan_free(&p);
}

// The yaw sweep, pointed first: the lead points at the first yaw (at the
// roll and pitch of the angles), the run holds it for its Length, one
// command then sends the last yaw, and the recording goes on yaw_time (60 s
// by default) through the turn. A 30 s run so records 90 s.
static void test_yaw_sweep(void)
{
    plan_t p;
    plan_init(&p);
    add(&p, "mpi_run", (const char *const[]) {
        "start", "2026-11-30T04:44:54Z", "pointing", "yaw_sweep", NULL });
    plan_rows_t rows = {0};
    char err[256] = "";
    tap_okf(plan_build_rows(&p, &rows, err, sizeof err) == 0, "a yaw sweep builds (%s)", err);
    const step_t want[] = {
        { "2026-11-30T04:41:54Z", "CTS1+adcs_attitude_control_mode(5,0)" },
        { "2026-11-30T04:42:04Z", "CTS1+adcs_set_commanded_attitude_angles(0.0,-60.0,-30.0)" },
        { "2026-11-30T04:44:54Z", "CTS1+mpi_enable_active_mode(mpi_data/2026-11-30_044454Z.mpi)" },
        { "2026-11-30T04:45:24Z", "CTS1+adcs_set_commanded_attitude_angles(0.0,-60.0,30.0)" },
        { "2026-11-30T04:46:24Z", "CTS1+mpi_disable_active_mode()" },
        { "2026-11-30T04:46:34Z", "CTS1+adcs_set_commanded_attitude_angles(0.0,0.0,0.0)" },
        { "2026-11-30T04:46:44Z", "CTS1+adcs_attitude_control_mode(6,0)" },
    };
    expect_steps("default yaw sweep", &rows, want, (int)(sizeof want / sizeof want[0]));
    tap_okf(rows.n == 7, "... and nothing else (%d rows)", rows.n);
    plan_rows_free(&rows);

    // The angles' own yaw plays no part; the sweep runs either way
    plan_set(&p.act[0], "angles", "2,-45,10", err, sizeof err);
    plan_set(&p.act[0], "yaw_sweep", "40:-20", err, sizeof err);
    plan_build_rows(&p, &rows, err, sizeof err);
    const step_t back[] = {
        { "2026-11-30T04:42:04Z", "CTS1+adcs_set_commanded_attitude_angles(2.0,-45.0,40.0)" },
        { "2026-11-30T04:45:24Z", "CTS1+adcs_set_commanded_attitude_angles(2.0,-45.0,-20.0)" },
    };
    expect_steps("a sweep from 40 to -20 at roll 2, pitch -45", &rows, back, 2);
    plan_rows_free(&rows);

    // With Length 0 the turn follows the Stop, and the recording with it
    plan_set(&p.act[0], "length", "0", err, sizeof err);
    plan_set(&p.act[0], "stop", "2026-11-30T04:47:00Z", err, sizeof err);
    plan_set(&p.act[0], "yaw_time", "75s", err, sizeof err);
    plan_build_rows(&p, &rows, err, sizeof err);
    long long off = 0, turn = 0;
    for (int i = 0; i < rows.n; ++i) {
        if (strstr(rows.v[i].cmd, "mpi_disable_active_mode")) off = rows.v[i].exec_ms;
        if (strstr(rows.v[i].cmd, "-45.0,-20.0)")) turn = rows.v[i].exec_ms;
    }
    tap_okf(turn == T("2026-11-30T04:47:00Z") && off == T("2026-11-30T04:48:15Z"),
            "Length 0: the turn at the Stop, the MPI off 75 s later");
    plan_rows_free(&rows);

    plan_set(&p.act[0], "yaw_sweep", "-30", err, sizeof err);
    tap_okf(plan_build_rows(&p, &rows, err, sizeof err) != 0, "a sweep needs from:to (%s)", err);
    plan_rows_free(&rows);
    plan_free(&p);
    double a, b;
    tap_okf(pk_yaw_range("30:-30", &a, &b) == 0 && a == 30.0 && b == -30.0, "30:-30 reads");
    tap_okf(pk_yaw_range("-30:30x", &a, &b) != 0, "trailing text is refused");
}

// Fields past PLAN_MAX_FIELDS would be dropped without a word
static void test_field_room(void)
{
    int worst = 0;
    const char *name = "";
    for (int k = 0; k < PLAN_KIND_COUNT; ++k)
        if (PLAN_KINDS[k]->n_fields > worst) {
            worst = PLAN_KINDS[k]->n_fields;
            name = PLAN_KINDS[k]->name;
        }
    tap_okf(worst <= PLAN_MAX_FIELDS, "every kind's fields fit: %s has %d of %d", name, worst,
            PLAN_MAX_FIELDS);
}

int main(void)
{
    test_sept17();
    test_pitch_scan();
    test_preamble_team();
    test_preamble_now();
    test_orbit_new_tle();
    test_orbit_epoch();
    test_orbit_old_switch();
    test_mpi_pointing();
    test_yaw_sweep();
    test_field_room();
    test_mpi_power();
    test_length_file();
    test_firehose();
    test_values();
    return tap_done();
}
