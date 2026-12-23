/*

    Simple Satellite Operations  unit_tests/plan_check_selftest.c

    The agenda checks (src/plan/plan_check.c) and the subsystem walk
    (src/plan/plan_sim.c). The firmware limits come from sat-1-rc3 and the
    blob argument patterns from the firmware repo's Blobs_List.md; each
    rule is tried just inside and just outside its limit, and each fault
    is put into an otherwise clean agenda so that exactly its own finding
    appears. The team's flown sequences (the 2026-09-17 agenda, the
    2026-10-28 pitch scan) must come through without errors.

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

#include "blob_catalog.h"
#include "plan.h"
#include "plan_check.h"
#include "plan_export.h"
#include "plan_io.h"
#include "plan_sim.h"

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

static void add(plan_t *p, const char *kind, const char *const *kv)
{
    int i = plan_add(p, plan_kind_find(kind));
    char err[256];
    for (int k = 0; kv[k]; k += 2)
        if (plan_set(&p->act[i], kv[k], kv[k + 1], err, sizeof err) != 0)
            BAIL("%s.%s: %s", kind, kv[k], err);
}

static void raw(plan_t *p, const char *at, const char *cmd)
{
    add(p, "raw", (const char *const[]) { "at", at, "cmd", cmd, "random", "0", NULL });
}

static void base_plan(plan_t *p)
{
    plan_init(p);
    p->aos_ms = T("2026-12-01T05:00:00Z");
    p->los_ms = T("2026-12-01T05:10:00Z");
}

typedef struct {
    plan_findings_t f;
    plan_spans_t s;
    plan_entries_t e;
    plan_rows_t r;
} result_t;

// Build, expand, check and simulate. Returns 0, or -1 when the plan does
// not build.
static int run(const plan_t *p, int pending, result_t *res)
{
    memset(res, 0, sizeof *res);
    char err[256];
    if (plan_build_rows(p, &res->r, err, sizeof err) != 0) return -1;
    if (plan_expand(p, &res->r, &res->e, err, sizeof err) != 0) return -1;
    plan_check_ctx_t c;
    plan_check_ctx_default(&c);
    c.pending = pending;
    plan_check(p, &res->r, &res->e, &c, &res->f);
    plan_sim_init_t init;
    plan_sim_init_unknown(&init);
    plan_simulate(p, &res->r, &res->e, &init, 0, &res->f, &res->s);
    return 0;
}

static void done(result_t *res)
{
    plan_findings_free(&res->f);
    plan_spans_free(&res->s);
    plan_entries_free(&res->e);
    plan_rows_free(&res->r);
}

static int count_code(const result_t *res, const char *code)
{
    int n = 0;
    for (int i = 0; i < res->f.n; ++i)
        if (strcmp(res->f.v[i].code, code) == 0) n++;
    return n;
}

static int count_sev(const result_t *res, plan_sev_t s)
{
    int n = 0;
    for (int i = 0; i < res->f.n; ++i)
        if (res->f.v[i].sev == s) n++;
    return n;
}

static void dump(const result_t *res)
{
    for (int i = 0; i < res->f.n; ++i)
        tap_diag("  %s %s: %s", plan_sev_label(res->f.v[i].sev), res->f.v[i].code, res->f.v[i].msg);
}

// One raw command at los+60s: how many findings of `code` it draws.
static int one(const char *cmd, const char *code)
{
    plan_t p;
    base_plan(&p);
    raw(&p, "los+60s", cmd);
    result_t r;
    if (run(&p, -1, &r) != 0) BAIL("does not build: %s", cmd);
    int n = count_code(&r, code);
    done(&r);
    plan_free(&p);
    return n;
}

static void test_line_rules(void)
{
    // camera_capture keeps 31 characters
    tap_okf(one("CTS1+camera_capture(camera/2026-09-17_0711480Z.img,d)", "camera-name") == 0,
            "a 30-character camera name passes");
    tap_okf(one("CTS1+camera_capture(camera/2026-09-17_07114800Z.img,d)", "camera-name") == 0,
            "a 31-character camera name passes");
    tap_okf(one("CTS1+camera_capture(camera/2026-09-17_071148000Z.img,d)", "camera-name") == 1,
            "a 32-character camera name is an error");
    tap_okf(one("CTS1+camera_capture(camera/x.img,x)", "camera-light") == 1,
            "light 'x' is an error");

    // Blob arguments
    tap_okf(one("CTS1+exec_blob_from_fs(blobs/extended_beacon_v5.blob,0,9000;5)", "blob-args") == 0,
            "extended beacon 9000;5 passes");
    tap_okf(one("CTS1+exec_blob_from_fs(blobs/extended_beacon_v5.blob,0,9000;5;7)", "blob-args") == 1,
            "extended beacon with three arguments is an error");
    tap_okf(one("CTS1+exec_blob_from_fs(blobs/gnss_bestxyzb_ring_v2.blob,0,9000;5;TRACK_MPI)", "blob-args") == 0,
            "ring 9000;5;TRACK_MPI passes");
    tap_okf(one("CTS1+exec_blob_from_fs(blobs/gnss_bestxyzb_ring_v2.blob,0,9000;10;NO_EPS_CTRL|good_only)", "blob-args") == 0,
            "ring with two keywords, any case, passes");
    tap_okf(one("CTS1+exec_blob_from_fs(blobs/gnss_bestxyzb_ring_v2.blob,0,9000;5;HALT)", "blob-args") == 1,
            "ring keyword HALT is an error");
    tap_okf(one("CTS1+exec_blob_from_fs(blobs/bulk_downlink_start_v2.blob,0,mpi_data/a.mpi;0)", "blob-args") == 1,
            "a downlink with two of three arguments is an error");
    tap_okf(one("CTS1+exec_blob_from_fs(blobs/bulk_downlink_start_v3.blob,0,mpi_data/a.mpi;0;468000)", "blob-args") == 0,
            "a downlink with offset and length passes");
    tap_okf(one("CTS1+exec_blob_from_fs(blobs/analyze_mpi_data_v1.blob,0,mpi_data/a.mpi;strong_threshold_dn=50)", "blob-args") == 0,
            "analyze with a keyword argument passes");
    tap_okf(one("CTS1+exec_blob_from_fs(blobs/bulk_downlink_start_v2.blob,10,mpi_data/a.mpi;0;0)", "blob-buffer") == 1,
            "load buffer 10 is an error");
#define V3(args) "CTS1+exec_blob_from_fs(blobs/camera_capture_v3.blob,0," args ")"
    tap_okf(one(V3("camera/2026-12-23/2026-12-23_041330Z.img;n"), "blob-unknown") == 0
            && one(V3("camera/2026-12-23/2026-12-23_041330Z.img;n"), "blob-args") == 0,
            "camera v3 as the team sends it passes");
    tap_okf(one(V3("camera/a.img;d;keep_img=true;power_after=off"), "blob-args") == 0,
            "camera v3 with both of its options passes");
    tap_okf(one(V3("camera/a.img;d;power_after=of"), "blob-args") == 1,
            "camera v3 with an option value it refuses is an error");
    tap_okf(one(V3("camera/a.img;x"), "blob-args") == 1, "camera v3 with light x is an error");
    tap_okf(one("CTS1+exec_blob_from_fs(blobs/mystery_v9.blob,0,1)", "blob-unknown") == 1,
            "an unknown blob is a warning");

    // The beacon's message holds 41 characters
    tap_okf(one("CTS1+config_set_str_var(COMMS_beacon_friendly_message_str,"
                "12345678901234567890123456789012345678901)", "beacon-msg") == 0,
            "a 41-character beacon message passes");
    tap_okf(one("CTS1+config_set_str_var(COMMS_beacon_friendly_message_str, "
                "123456789012345678901234567890123456789012)", "beacon-msg") == 1,
            "a 42-character beacon message is an error");

    // Characters that end the command early
    tap_okf(one("CTS1+gnss_send_cmd_ascii(log (x) once)", "arg-chars") == 1,
            "parentheses inside the arguments are an error");
    tap_okf(one("CTS1+gnss_send_cmd_ascii(log #x once)", "arg-chars") == 1,
            "' #' inside the arguments is an error");
    tap_okf(one("CTS1+gnss_send_cmd_ascii(log bestxyzb once)", "arg-chars") == 0,
            "a plain receiver command passes");
    tap_okf(one("CTS1+exec_blob_from_fs(blobs/bulk_downlink_start_v2.blob,0,mpi_data/{DATE}.mpi;0;0)",
                "template-left") == 1, "a {DATE} left in a downlink's file: an error");
    tap_okf(one("CTS1+exec_blob_from_fs(blobs/bulk_downlink_start_v2.blob,0,mpi_data/2026-11-28.mpi;0;0)",
                "template-left") == 0, "a real file name passes");

    // Response file names
    plan_t p;
    base_plan(&p);
    add(&p, "raw", (const char *const[]) {
        "at", "los+60s", "cmd", "CTS1+adcs_get_estimation_params()", "resp_fname", "adcs data/x.run", NULL });
    result_t r;
    run(&p, -1, &r);
    tap_okf(count_code(&r, "resp-fname") == 1, "a response file with a space is an error");
    done(&r);
    plan_free(&p);

    // The radio limit: the whole line at 215 passes, 216 is an error
    char cmd[300];
    for (int len = 215; len <= 216; ++len) {
        plan_t q;
        base_plan(&q);
        // "CTS1+gnss_send_cmd_ascii(" + pad + ")@tssent=<13>@tsexec=<13>!"
        const char *pre = "CTS1+gnss_send_cmd_ascii(";
        int fixed = (int) strlen(pre) + 1 + 8 + 13 + 8 + 13 + 1;
        int pad = len - fixed;
        snprintf(cmd, sizeof cmd, "%s%.*s)", pre, pad,
                 "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"
                 "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx"
                 "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx");
        raw(&q, "los+60s", cmd);
        result_t rr;
        run(&q, -1, &rr);
        size_t got = strlen(rr.e.v[0].line);
        tap_okf(got == (size_t) len, "the line is %d characters (%zu)", len, got);
        tap_okf(count_code(&rr, "rf-length") == (len > 215), "%d characters: rf-length %s",
                len, len > 215 ? "error" : "none");
        done(&rr);
        plan_free(&q);
    }
}

static void test_tssent_and_capacity(void)
{
    // Two different commands sharing an explicit @tssent
    plan_t p;
    base_plan(&p);
    add(&p, "raw", (const char *const[]) { "at", "los+60s", "tssent", "2026-12-01T05:00:01Z",
        "cmd", "CTS1+camera_setup()", "random", "0", NULL });
    add(&p, "raw", (const char *const[]) { "at", "los+90s", "tssent", "2026-12-01T05:00:01Z",
        "cmd", "CTS1+camera_capture(camera/a.img,d)", "random", "0", NULL });
    result_t r;
    run(&p, -1, &r);
    tap_okf(count_code(&r, "tssent-clash") == 1, "two commands on one @tssent: an error");
    done(&r);
    // Copies of one command on one @tssent are the point of the copies
    plan_free(&p);
    base_plan(&p);
    add(&p, "raw", (const char *const[]) { "at", "los+60s", "cmd", "CTS1+camera_setup()",
        "repeat", "3", "random", "5", NULL });
    run(&p, -1, &r);
    tap_okf(r.e.n == 8 && count_code(&r, "tssent-clash") == 0, "eight copies of one line are fine");
    done(&r);
    plan_free(&p);

    // @tssent=0 copies run every time
    base_plan(&p);
    add(&p, "raw", (const char *const[]) { "at", "los+60s", "tssent", "past",
        "cmd", "CTS1+camera_setup()", "repeat", "1", "random", "2", NULL });
    add(&p, "raw", (const char *const[]) { "at", "0", "tssent", "past",
        "cmd", "CTS1+config_set_int_var(TCMD_require_unique_tssent,1)", "repeat", "5", "random", "5", NULL });
    run(&p, -1, &r);
    tap_okf(count_code(&r, "tssent0-copies") == 1,
            "tssent past with copies: a warning for camera_setup, none for config_set");
    done(&r);
    plan_free(&p);

    // The on-board agenda: an interval of N timed entries, plus pending
    for (int k = 0; k < 4; ++k) {
        const int entries[4] = { 600, 601, 750, 751 };
        const char *want[4] = { "none", "warning", "warning", "error" };
        base_plan(&p);
        char end[40];
        plan_format_iso(T("2026-12-01T06:00:00Z") + (long long)(entries[k] - 1) * 60000, end, sizeof end);
        add(&p, "raw", (const char *const[]) { "mode", "interval", "at", "2026-12-01T06:00:00Z",
            "end", end, "every", "1m", "cmd", "CTS1+adcs_get_estimation_params()", NULL });
        run(&p, -1, &r);
        int warn = 0, err = 0;
        for (int i = 0; i < r.f.n; ++i)
            if (strcmp(r.f.v[i].code, "capacity") == 0) {
                warn += r.f.v[i].sev == SEV_WARN;
                err += r.f.v[i].sev == SEV_ERROR;
            }
        const char *got = err ? "error" : warn ? "warning" : "none";
        tap_okf(strcmp(got, want[k]) == 0 && r.e.n == entries[k],
                "%d timed entries: capacity %s (got %s)", entries[k], want[k], got);
        done(&r);
        plan_free(&p);
    }
    // ... and the queue already holding some
    base_plan(&p);
    add(&p, "raw", (const char *const[]) { "mode", "interval", "at", "2026-12-01T06:00:00Z",
        "end", "2026-12-01T06:09:00Z", "every", "1m", "cmd", "CTS1+adcs_get_estimation_params()", NULL });
    run(&p, 745, &r);
    tap_okf(count_code(&r, "capacity") == 1 && r.f.v[0].sev == SEV_ERROR,
            "10 entries with 745 queued on board: an error");
    done(&r);
    plan_free(&p);
}

static void test_uplink(void)
{
    // A command due before it can be sent runs on arrival
    plan_t p;
    base_plan(&p);
    raw(&p, "aos+30s", "CTS1+camera_setup()");
    raw(&p, "los+60s", "CTS1+camera_capture(camera/a.img,d)");
    result_t r;
    run(&p, -1, &r);
    tap_okf(count_code(&r, "runs-on-arrival") == 0, "two lines, both due after they are sent");
    done(&r);
    plan_free(&p);

    base_plan(&p);
    for (int i = 0; i < 40; ++i) raw(&p, "los+60s", "CTS1+adcs_get_estimation_params()");
    raw(&p, "aos+20s", "CTS1+camera_setup()");
    run(&p, -1, &r);
    tap_okf(count_code(&r, "runs-on-arrival") == 1,
            "a line due 20 s into the pass but sent after 40 others runs on arrival");
    done(&r);
    plan_free(&p);

    // The uplink against the pass length: 1 s a line plus the burst
    plan_check_ctx_t c;
    plan_check_ctx_default(&c);
    plan_entries_t e = {0};
    plan_entry_t x = {0};
    snprintf(x.line, sizeof x.line, "CTS1+camera_setup()@tssent=1@tsexec=0!");
    e.v = &x;
    e.n = 1;
    double one_burst = plan_uplink_seconds(&e, &c, NULL);
    // 0.5 start + 0.2 preroll + (80+38)*8/9600 + 0.05
    tap_okf(one_burst > 0.848 && one_burst < 0.849, "one burst: %.4f s", one_burst);
    base_plan(&p);
    p.los_ms = p.aos_ms + 30000;
    for (int i = 0; i < 31; ++i) raw(&p, "los+600s", "CTS1+camera_setup()");
    run(&p, -1, &r);
    tap_okf(count_code(&r, "uplink-time") == 1, "31 lines at 1 s each overrun a 30 s pass");
    done(&r);
    plan_free(&p);
    base_plan(&p);
    p.los_ms = p.aos_ms + 30000;
    for (int i = 0; i < 30; ++i) raw(&p, "los+600s", "CTS1+camera_setup()");
    run(&p, -1, &r);
    tap_okf(count_code(&r, "uplink-time") == 0, "30 lines fit a 30 s pass");
    done(&r);
    plan_free(&p);
}

static void test_simulation(void)
{
    plan_t p;
    result_t r;

    // The ring running when recording starts
    base_plan(&p);
    raw(&p, "los+60s", "CTS1+exec_blob_from_fs(blobs/gnss_bestxyzb_ring_v2.blob,0,9000;5)");
    raw(&p, "los+70s", "CTS1+eps_set_channel_enabled(gnss,1)");
    raw(&p, "los+80s", "CTS1+gnss_enable_firehose_storage_mode(gnss_data/a.gnss)");
    raw(&p, "los+90m", "CTS1+gnss_disable_firehose_storage_mode()");
    raw(&p, "los+91m", "CTS1+eps_set_channel_enabled(gnss,0)");
    run(&p, -1, &r);
    tap_okf(count_code(&r, "firehose-ring") == 1, "recording with the ring started first: an error");
    done(&r);
    plan_free(&p);

    // The firehose activity: flag stop is a note, delete_blobs is clean
    base_plan(&p);
    add(&p, "gnss", (const char *const[]) { "action", "firehose", "at", "los+60s", NULL });
    run(&p, -1, &r);
    tap_okf(count_sev(&r, SEV_ERROR) == 0 && count_sev(&r, SEV_WARN) == 0
            && count_code(&r, "ring-stop-flag") == 1,
            "the firehose activity: no errors or warnings, a note about the STOP flag");
    if (count_sev(&r, SEV_ERROR) || count_sev(&r, SEV_WARN)) dump(&r);
    done(&r);
    plan_set(&p.act[0], "ring_stop_by", "delete_blobs", (char[64]){0}, 64);
    run(&p, -1, &r);
    tap_okf(r.f.n == 0, "the firehose stopping the blobs: no findings at all");
    if (r.f.n) dump(&r);
    int rec = 0, pwr = 0;
    for (int i = 0; i < r.s.n; ++i) {
        rec += r.s.v[i].lane == LANE_GNSS && strcmp(r.s.v[i].label, "REC") == 0;
        pwr += r.s.v[i].lane == LANE_GNSS && strcmp(r.s.v[i].label, "pwr") == 0;
    }
    tap_okf(rec == 1 && pwr == 1, "one recording span and one power span on the GNSS lane");
    done(&r);
    plan_free(&p);

    // The recording switches the MPI on itself (sat-1-rc3): no power lines
    // needed, even with the channels known to be off
    base_plan(&p);
    raw(&p, "los+60s", "CTS1+eps_set_channel_enabled(mpi_12v,0)");
    raw(&p, "los+70s", "CTS1+mpi_enable_active_mode(mpi_data/a.mpi)");
    raw(&p, "los+75s", "CTS1+mpi_send_command_get_response_hex(54 43 05 03 E8)");
    raw(&p, "los+80s", "CTS1+mpi_disable_active_mode()");
    run(&p, -1, &r);
    tap_okf(count_sev(&r, SEV_ERROR) == 0 && count_sev(&r, SEV_WARN) == 0,
            "recording with the channels off beforehand, and a command 5 s into it: clean (the "
            "enable switches them on)");
    if (count_sev(&r, SEV_ERROR) || count_sev(&r, SEV_WARN)) dump(&r);
    done(&r);
    plan_free(&p);

    // ... but a channel switched off in the middle of a recording
    base_plan(&p);
    raw(&p, "los+60s", "CTS1+mpi_enable_active_mode(mpi_data/a.mpi)");
    raw(&p, "los+70s", "CTS1+eps_set_channel_enabled(mpi_12v,0)");
    raw(&p, "los+80s", "CTS1+mpi_disable_active_mode()");
    run(&p, -1, &r);
    tap_okf(count_code(&r, "mpi-power-cut") == 1, "a channel switched off while recording: a warning");
    done(&r);
    plan_free(&p);

    // A command to the MPI needs its power, and the 5 s it takes to boot
    base_plan(&p);
    raw(&p, "los+60s", "CTS1+eps_set_channel_enabled(mpi_5v,0)");
    raw(&p, "los+70s", "CTS1+mpi_send_command_get_response_hex(54 43 05 03 E8)");
    run(&p, -1, &r);
    tap_okf(count_code(&r, "mpi-command-unpowered") == 1, "a command to the MPI switched off: an error");
    done(&r);
    plan_free(&p);
    for (int gap = 4; gap <= 5; ++gap) {
        base_plan(&p);
        char at[16];
        snprintf(at, sizeof at, "los+%ds", 70 + gap);
        raw(&p, "los+60s", "CTS1+eps_set_channel_enabled(mpi_5v,1)");
        raw(&p, "los+70s", "CTS1+eps_set_channel_enabled(mpi_12v,1)");
        raw(&p, at, "CTS1+mpi_send_command_get_response_hex(54 43 05 03 E8)");
        raw(&p, "los+90s", "CTS1+mpi_enable_active_mode(mpi_data/a.mpi)");
        raw(&p, "los+100s", "CTS1+mpi_disable_active_mode()");
        run(&p, -1, &r);
        tap_okf(count_code(&r, "mpi-not-booted") == (gap < 5), "a command %d s after the 12 V "
                "line: %s", gap, gap < 5 ? "a warning" : "fine");
        tap_okf(count_code(&r, "mpi-command-unpowered") == 0 && count_code(&r, "mpi-power-left-on") == 0,
                "... and powered, and switched off by the disable");
        done(&r);
        plan_free(&p);
    }

    // A configured run in segments: each disable switches the MPI off, so
    // the command applies to the first segment only
    for (int seg = 0; seg <= 1; ++seg) {
        base_plan(&p);
        add(&p, "mpi_run", (const char *const[]) { "start", "los+20m", "stop", "los+23m",
            "length", "0", "mpi_cmd_hex", "54 43 05 03 E8", "on_s", seg ? "60s" : "0", NULL });
        run(&p, -1, &r);
        tap_okf(count_code(&r, "mpi-command-lost") == seg, "an MPI command before a %s run: %s",
                seg ? "segmented" : "continuous", seg ? "a warning, once" : "fine");
        tap_okf(count_code(&r, "mpi-not-booted") == 0 && count_code(&r, "mpi-command-unpowered") == 0,
                "... its command sent after the boot");
        done(&r);
        plan_free(&p);
    }

    // An MPI run with power and pitch scan, then a downlink of its file
    base_plan(&p);
    add(&p, "mpi_run", (const char *const[]) { "start", "los+20m", "stop", "los+23m",
        "length", "0", "file", "mpi_data/run.mpi", "pointing", "pitch_scan", "pitch_scan", "-30:60,30:120", NULL });
    add(&p, "downlink", (const char *const[]) { "file", "mpi_data/run.mpi", "from", "los+30m",
        "to", "los+40m", NULL });
    run(&p, -1, &r);
    tap_okf(count_sev(&r, SEV_ERROR) == 0 && count_sev(&r, SEV_WARN) == 0,
            "a powered, pointed MPI run then its downlink: clean");
    if (count_sev(&r, SEV_ERROR) || count_sev(&r, SEV_WARN)) dump(&r);
    int mpi = 0;
    for (int i = 0; i < r.s.n; ++i)
        if (r.s.v[i].lane == LANE_MPI && strcmp(r.s.v[i].label, "MPI") == 0
            && r.s.v[i].t0 == p.los_ms + 20 * 60000 && r.s.v[i].t1 == p.los_ms + 23 * 60000)
            mpi++;
    tap_okf(mpi == 1, "the MPI lane shows the run from start to stop");
    done(&r);
    // ... the same file downlinked during the run
    plan_set(&p.act[1], "from", "los+21m", (char[64]){0}, 64);
    run(&p, -1, &r);
    tap_okf(count_code(&r, "downlink-early") == 1, "downlinking the file while it is written: an error");
    done(&r);
    // ... with a power-on lead and no power-off lines: the disable switches it off
    plan_set(&p.act[1], "from", "los+30m", (char[64]){0}, 64);
    plan_set(&p.act[0], "power_lead", "2m", (char[64]){0}, 64);
    plan_set(&p.act[0], "power_off", "0", (char[64]){0}, 64);
    run(&p, -1, &r);
    tap_okf(count_code(&r, "mpi-power-left-on") == 0, "an early power-on, then the disable: not left on");
    done(&r);
    plan_free(&p);

    // The MPI switched on and never recorded with, or off
    base_plan(&p);
    raw(&p, "los+60s", "CTS1+eps_set_channel_enabled(mpi_5v,1)");
    raw(&p, "los+70s", "CTS1+eps_set_channel_enabled(mpi_12v,1)");
    run(&p, -1, &r);
    tap_okf(count_code(&r, "mpi-power-left-on") == 1, "the MPI left switched on: a warning");
    done(&r);
    plan_free(&p);

    // A picture without its set-up, and with one too early
    base_plan(&p);
    raw(&p, "los+60s", "CTS1+camera_capture(camera/a.img,d)");
    run(&p, -1, &r);
    tap_okf(count_code(&r, "camera-setup") == 1, "a picture with no camera_setup: a warning");
    done(&r);
    plan_free(&p);
    base_plan(&p);
    raw(&p, "los+60s", "CTS1+camera_setup()");
    raw(&p, "los+200s", "CTS1+camera_capture(camera/a.img,d)");
    run(&p, -1, &r);
    tap_okf(count_code(&r, "camera-setup") == 1, "set up 140 s before: a warning");
    done(&r);
    plan_free(&p);
    // camera_capture_v3 sets the camera up itself; v2 does not
    base_plan(&p);
    raw(&p, "los+60s", V3("camera/a.img;n"));
    run(&p, -1, &r);
    tap_okf(r.f.n == 0, "a v3 picture with no camera_setup: clean");
    if (r.f.n) dump(&r);
    done(&r);
    plan_free(&p);
    base_plan(&p);
    raw(&p, "los+60s", "CTS1+camera_setup()");
    raw(&p, "los+68s", V3("camera/a.img;n"));
    raw(&p, "los+390s", V3("camera/b.img;n"));
    run(&p, -1, &r);
    tap_okf(count_code(&r, "camera-setup") == 0, "v3 pictures 8 s and 330 s after a set-up: no warning");
    done(&r);
    plan_free(&p);
    base_plan(&p);
    raw(&p, "los+60s", "CTS1+camera_setup()");
    raw(&p, "los+67s", V3("camera/a.img;n"));
    run(&p, -1, &r);
    tap_okf(count_code(&r, "camera-setup") == 1, "a v3 picture 7 s after a set-up: a warning");
    done(&r);
    plan_free(&p);
    base_plan(&p);
    raw(&p, "los+60s", "CTS1+exec_blob_from_fs(blobs/camera_capture_v2.blob,0,camera/a.img;n)");
    run(&p, -1, &r);
    tap_okf(count_code(&r, "camera-setup") == 1, "a v2 picture with no camera_setup: still a warning");
    done(&r);
    plan_free(&p);
    base_plan(&p);
    add(&p, "camera", (const char *const[]) { "at", "los+5m", NULL });
    run(&p, -1, &r);
    tap_okf(r.f.n == 0, "the camera activity: clean");
    if (r.f.n) dump(&r);
    done(&r);
    plan_free(&p);

    // Deleting the whole agenda ahead of later commands
    base_plan(&p);
    raw(&p, "los+60s", "CTS1+agenda_delete_all()");
    raw(&p, "los+70s", "CTS1+camera_setup()");
    run(&p, -1, &r);
    tap_okf(count_code(&r, "delete-all") == 1, "agenda_delete_all before later commands: an error");
    done(&r);
    plan_free(&p);

    // Stopping the blobs without starting the beacon again
    base_plan(&p);
    add(&p, "beacon", (const char *const[]) { "action", "stop_blobs", NULL });
    run(&p, -1, &r);
    tap_okf(count_code(&r, "beacon-stopped") == 1, "blobs stopped, beacon not re-armed: a warning");
    done(&r);
    add(&p, "beacon", (const char *const[]) { "action", "ext_on", "at", "los+2m", NULL });
    run(&p, -1, &r);
    tap_okf(count_code(&r, "beacon-stopped") == 0, "... and re-armed: none");
    done(&r);
    plan_free(&p);
}

static void test_flown(void)
{
    // The 2026-09-17 agenda as the team flew it
    char path[1024];
    snprintf(path, sizeof path, "%s/agendas/2026-09-16T1136L_agenda.txt", FIXTURE_DIR);
    char *text = plan_slurp(path, NULL);
    if (!text) BAIL("cannot read %s", path);
    plan_t p;
    plan_init(&p);
    long long anchor;
    char err[256];
    plan_agenda_anchor(text, &anchor);
    plan_import_table(&p, text, anchor, err, sizeof err);
    free(text);
    result_t r;
    run(&p, -1, &r);
    tap_okf(count_sev(&r, SEV_ERROR) == 0 && count_sev(&r, SEV_DANGER) == 0,
            "the 2026-09-17 agenda as flown: no errors");
    if (count_sev(&r, SEV_ERROR) || count_sev(&r, SEV_DANGER)) dump(&r);
    // It left the ADCS SD log running past the last command? No: stopped at 07:49.
    tap_okf(count_code(&r, "sd-log-left-on") == 0, "its SD log is stopped");
    done(&r);
    plan_free(&p);

    // The 2026-09-30 agenda: blob upload lines of 209 characters, near
    // the radio's 215, all of which fit
    snprintf(path, sizeof path, "%s/agendas/2026-09-30-T0122LT_agenda.txt", FIXTURE_DIR);
    text = plan_slurp(path, NULL);
    if (!text) BAIL("cannot read %s", path);
    plan_init(&p);
    plan_agenda_anchor(text, &anchor);
    plan_import_table(&p, text, anchor, err, sizeof err);
    free(text);
    run(&p, -1, &r);
    size_t longest = 0;
    for (int i = 0; i < r.e.n; ++i)
        if (strlen(r.e.v[i].line) > longest) longest = strlen(r.e.v[i].line);
    tap_okf(longest == 209 && count_code(&r, "rf-length") == 0,
            "the 2026-09-30 agenda: its longest line is 209 and fits (got %zu)", longest);
    tap_okf(count_sev(&r, SEV_ERROR) == 0 && count_sev(&r, SEV_DANGER) == 0,
            "the 2026-09-30 agenda as flown: no errors");
    if (count_sev(&r, SEV_ERROR) || count_sev(&r, SEV_DANGER)) dump(&r);
    done(&r);
    plan_free(&p);
}

// The preamble's ADCS orbit step needs a TLE: without one the step is
// left out and the plan holds its commands with an error
static void test_no_tle(void)
{
    plan_t p;
    base_plan(&p);
    add(&p, "preamble", (const char *const[]) { "adcs_orbit", "always", NULL });
    result_t r;
    run(&p, 0, &r);
    tap_okf(count_code(&r, "no-tle") == 1 && count_sev(&r, SEV_ERROR) >= 1,
            "a preamble with no TLE loaded: an error");
    done(&r);
    snprintf(p.sgp4_params, sizeof p.sgp4_params, "%s",
             "97.3828,0.0007644,227.6668,171.3515,0.00021335,15.23826190,188.7856,26332.46764043");
    run(&p, 0, &r);
    tap_okf(count_code(&r, "no-tle") == 0, "with a TLE loaded: none");
    done(&r);
    p.sgp4_params[0] = '\0';
    char err[128];
    plan_set(&p.act[0], "adcs_orbit", "off", err, sizeof err);
    run(&p, 0, &r);
    tap_okf(count_code(&r, "no-tle") == 0, "with 'ADCS orbit' off: none");
    done(&r);
    plan_free(&p);
}

// A preamble on new_tle whose TLE is not a day newer than the last orbit
// uploaded leaves the orbit out, and a note says so, with the times
static void test_orbit_note(void)
{
    plan_t p;
    base_plan(&p);
    add(&p, "preamble", (const char *const[]) { NULL });
    snprintf(p.sgp4_params, sizeof p.sgp4_params, "%s",
             "97.3829,0.0009438,247.8394,107.8371,0.00010944,15.24058928,252.3897,26352.95391352");
    snprintf(p.last_orbit, sizeof p.last_orbit, "%s",
             "97.3825,0.0009354,246.3524,112.3244,0.00015712,15.24050000,247.8986,26352.44381266");
    p.last_orbit_ms = T("2026-12-19T07:14:01Z");
    result_t r;
    run(&p, 0, &r);
    const char *msg = "";
    for (int i = 0; i < r.f.n; ++i)
        if (strcmp(r.f.v[i].code, "orbit-current") == 0) msg = r.f.v[i].msg;
    tap_okf(count_code(&r, "orbit-current") == 1 && count_sev(&r, SEV_ERROR) == 0
            && strstr(msg, "2026-12-18T22:53Z") && strstr(msg, "2026-12-19T07:14Z")
            && strstr(msg, "2026-12-18T10:39Z"),
            "half a day newer: a note with the TLE's epoch, the upload and its epoch (%s)", msg);
    done(&r);
    snprintf(p.last_orbit, sizeof p.last_orbit, "%s",
             "97.3825,0.0009354,246.3524,112.3244,0.00015712,15.24050000,247.8986,26351.44381266");
    run(&p, 0, &r);
    tap_okf(count_code(&r, "orbit-current") == 0, "a day and a half newer: sent, no note");
    done(&r);
    plan_free(&p);
}

int main(void)
{
    test_no_tle();
    test_orbit_note();
    test_line_rules();
    test_tssent_and_capacity();
    test_uplink();
    test_simulation();
    test_flown();
    return tap_done();
}
