/*

    Simple Satellite Operations  plan_sim.c

    See plan_sim.h.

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

// gmtime_r is outside the C99 standard set on glibc.
#define _GNU_SOURCE

#include "plan_sim.h"
#include "blob_catalog.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

// A capture this soon after camera_setup() may find the camera not ready,
// and this long after it the camera has been switched off again.
#define CAMERA_SETUP_MIN_MS  20000
#define CAMERA_SETUP_MAX_MS 120000
// camera_capture_v3 sets the camera up itself and waits this long, but
// does neither when it finds the camera on
#define CAMERA_V3_WAIT_MS     8000
#define MAX_FILES 256

void plan_sim_init_unknown(plan_sim_init_t *s)
{
    s->gnss_power = s->mpi_power = s->ring = s->ext_beacon = s->adcs_control = -1;
}

void plan_spans_free(plan_spans_t *s)
{
    free(s->v);
    s->v = NULL;
    s->n = s->cap = 0;
}

static int span_add(plan_spans_t *s, plan_lane_t lane, long long t0, long long t1,
                    const char *label, int act)
{
    if (!s) return 0;
    if (s->n == s->cap) {
        int nc = s->cap ? 2 * s->cap : 64;
        plan_span_t *g = realloc(s->v, (size_t) nc * sizeof *g);
        if (!g) return -1;
        s->v = g;
        s->cap = nc;
    }
    plan_span_t *x = &s->v[s->n++];
    x->lane = lane;
    x->t0 = t0;
    x->t1 = t1;
    x->act = act;
    snprintf(x->label, sizeof x->label, "%s", label);
    return 0;
}

typedef struct {
    char file[200];
    long long t0, t1;     // t1 0 while open
    int act;
    const char *what;
} writer_t;

typedef struct {
    // Open spans: start time (0 = closed) and their activity
    long long mpi_rec, mpi_pwr, gnss_rec, gnss_pwr, ring, beacon, sd_log, ctrl, angles;
    int mpi_rec_act, mpi_pwr_act, gnss_rec_act, gnss_pwr_act, ring_act, beacon_act,
        sd_log_act, ctrl_act, angles_act;
    char ctrl_label[48], angles_label[48];
} open_t;

typedef struct {
    int idx;
    long long key;
} order_t;

static int by_order(const void *a, const void *b)
{
    const order_t *x = a, *y = b;
    if (x->key != y->key) return (x->key > y->key) - (x->key < y->key);
    return x->idx - y->idx;
}

// Name and arguments of an agenda line: "CTS1+name(args)@...!".
static void parse_line(const char *line, char *name, size_t nn, char *args, size_t an)
{
    const char *s = strchr(line, '+');
    s = s ? s + 1 : line;
    const char *open = strchr(s, '(');
    size_t len = open ? (size_t)(open - s) : strcspn(s, "@!");
    snprintf(name, nn, "%.*s", (int) len, s);
    args[0] = '\0';
    if (open) {
        const char *close = strchr(open, ')');
        size_t al = close ? (size_t)(close - open - 1) : 0;
        snprintf(args, an, "%.*s", (int) al, open + 1);
    }
}

static void arg_n(const char *args, int n, char *out, size_t on)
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

static int writer_open(writer_t *w, int nw, const char *file, long long t)
{
    for (int i = 0; i < nw; ++i)
        if (strcmp(w[i].file, file) == 0 && w[i].t0 <= t && (w[i].t1 == 0 || w[i].t1 > t))
            return i;
    return -1;
}

int plan_simulate(const plan_t *p, const plan_rows_t *rows, const plan_entries_t *e,
                  const plan_sim_init_t *init, long long end_ms,
                  plan_findings_t *f, plan_spans_t *spans)
{
    (void) p;
    int n = e->n;
    order_t *ord = malloc((size_t)(n ? n : 1) * sizeof *ord);
    long long *seen = malloc((size_t)(n ? n : 1) * sizeof *seen);
    writer_t *w = calloc(MAX_FILES, sizeof *w);
    struct { char file[200]; long long t; int act, row; } *dl = calloc(MAX_FILES, sizeof *dl);
    if (!ord || !seen || !w || !dl) {
        free(ord);
        free(seen);
        free(w);
        free(dl);
        return -1;
    }

    // Run order: first arrivals only (a repeated @tssent is dropped),
    // @tsexec=0 first in file order, then by time.
    int no = 0, ns = 0;
    long long last_t = 0;
    for (int i = 0; i < n; ++i) {
        long long ts = e->v[i].tssent_ms;
        int dup = 0;
        if (ts != 0)
            for (int k = 0; k < ns && !dup; ++k) dup = seen[k] == ts;
        if (dup) continue;
        if (ts != 0) seen[ns++] = ts;
        ord[no].idx = i;
        ord[no].key = e->v[i].tsexec_ms;
        if (e->v[i].tsexec_ms > last_t) last_t = e->v[i].tsexec_ms;
        no++;
    }
    qsort(ord, (size_t) no, sizeof *ord, by_order);
    long long close_at = end_ms ? end_ms : last_t + 3600000LL;

    int gnss_power = init->gnss_power, mpi5 = init->mpi_power, mpi12 = init->mpi_power;
    int ring = init->ring, beacon = init->ext_beacon, ctrl = init->adcs_control;
    int mpi_active = 0, firehose = 0, sd_log = 0, angles_nonzero = 0;
    int mpi_power_by_plan = 0, gnss_power_by_plan = 0, blobs_deleted = 0;
    // When both MPI channels last came on (0: not known), and a command
    // sent to the MPI: 0 none, 1 in effect, 2 lost to a power-off since
    long long mpi_on_t = 0, mpi_cmd_t = 0;
    int mpi_cmd = 0, warned_cmd_lost = 0;
    long long cam_setup = 0;
    int nw = 0, nd = 0;
    open_t o;
    memset(&o, 0, sizeof o);

    for (int k = 0; k < no; ++k) {
        const plan_entry_t *x = &e->v[ord[k].idx];
        int row = x->row;
        int act = row >= 0 && row < rows->n ? rows->v[row].act : -1;
        long long t = x->tsexec_ms;
        char name[64], args[PLAN_CMD_MAX], a0[200], a1[200];
        parse_line(x->line, name, sizeof name, args, sizeof args);
        arg_n(args, 0, a0, sizeof a0);
        arg_n(args, 1, a1, sizeof a1);

        // A response file is a writer for the moment the command runs
        const char *rf = strstr(x->line, "@resp_fname=");
        if (rf) {
            char file[200];
            size_t fl = strcspn(rf + 12, "@!#");
            if (fl >= sizeof file) fl = sizeof file - 1;
            snprintf(file, sizeof file, "%.*s", (int) fl, rf + 12);
            int busy = writer_open(w, nw, file, t);
            if (busy >= 0)
                plan_findings_add(f, SEV_ERROR, "file-two-writers", act, row, t,
                                  "%s is the response file while %s is still writing it",
                                  file, w[busy].what);
        }

        if (strcmp(name, "eps_set_channel_enabled") == 0) {
            int on = strcmp(a1, "1") == 0;
            if (strcmp(a0, "gnss") == 0) {
                gnss_power = on;
                gnss_power_by_plan = on;
                if (on && !o.gnss_pwr) { o.gnss_pwr = t; o.gnss_pwr_act = act; }
                if (!on && o.gnss_pwr) { span_add(spans, LANE_GNSS, o.gnss_pwr, t, "pwr", o.gnss_pwr_act); o.gnss_pwr = 0; }
            } else if (strcmp(a0, "mpi_5v") == 0 || strcmp(a0, "mpi_12v") == 0) {
                int was_both = mpi5 == 1 && mpi12 == 1;
                if (a0[4] == '5') mpi5 = on;
                else mpi12 = on;
                int both = mpi5 == 1 && mpi12 == 1;
                if (!on && mpi_active)
                    plan_findings_add(f, SEV_WARN, "mpi-power-cut", act, row, t,
                                      "switching %s off cuts the MPI's power in the middle of its "
                                      "recording; stop it with mpi_disable_active_mode", a0);
                if (both && !was_both) mpi_on_t = t;
                if (!on && mpi_cmd == 1) mpi_cmd = 2;
                if (on) mpi_power_by_plan = 1;
                else if (mpi5 != 1 && mpi12 != 1) mpi_power_by_plan = 0;
                if (both && !o.mpi_pwr) { o.mpi_pwr = t; o.mpi_pwr_act = act; }
                if (!both && o.mpi_pwr) { span_add(spans, LANE_MPI, o.mpi_pwr, t, "pwr", o.mpi_pwr_act); o.mpi_pwr = 0; }
            }
        } else if (strcmp(name, "mpi_send_command_get_response_hex") == 0) {
            if (mpi5 == 0 || mpi12 == 0)
                plan_findings_add(f, SEV_ERROR, "mpi-command-unpowered", act, row, t,
                                  "the MPI is switched off, so it cannot take this command; switch "
                                  "mpi_5v and mpi_12v on at least %d s before", MPI_BOOT_MS / 1000);
            else if (mpi5 == 1 && mpi12 == 1 && mpi_on_t && t - mpi_on_t < MPI_BOOT_MS)
                plan_findings_add(f, SEV_WARN, "mpi-not-booted", act, row, t,
                                  "sent %.0f s after the MPI's power came on; it takes about "
                                  "%d s to be ready for commands", (t - mpi_on_t) / 1000.0,
                                  MPI_BOOT_MS / 1000);
            mpi_cmd = 1;
            mpi_cmd_t = t;
        } else if (strcmp(name, "mpi_enable_active_mode") == 0) {
            if (mpi_active)
                plan_findings_add(f, SEV_ERROR, "mpi-twice", act, row, t,
                                  "the MPI is already recording; disable it before starting %s", a0);
            if (mpi_cmd == 2 && !warned_cmd_lost) {
                char when[16];
                time_t ts = (time_t)(mpi_cmd_t / 1000);
                struct tm tm;
                gmtime_r(&ts, &tm);
                strftime(when, sizeof when, "%H:%M:%SZ", &tm);
                plan_findings_add(f, SEV_WARN, "mpi-command-lost", act, row, t,
                                  "the MPI was switched off after the command sent at %s (each "
                                  "mpi_disable_active_mode switches it off), so this recording "
                                  "runs without it", when);
                warned_cmd_lost = 1;
            }
            // The firmware switches both channels on and waits for the boot
            if (!(mpi5 == 1 && mpi12 == 1)) mpi_on_t = t;
            mpi5 = mpi12 = 1;
            int busy = writer_open(w, nw, a0, t);
            if (busy >= 0)
                plan_findings_add(f, SEV_ERROR, "file-two-writers", act, row, t,
                                  "%s is already being written by %s", a0, w[busy].what);
            if (nw < MAX_FILES) {
                snprintf(w[nw].file, sizeof w[nw].file, "%s", a0);
                w[nw].t0 = t;
                w[nw].act = act;
                w[nw].what = "the MPI";
                nw++;
            }
            mpi_active = 1;
            o.mpi_rec = t;
            o.mpi_rec_act = act;
        } else if (strcmp(name, "mpi_disable_active_mode") == 0) {
            if (mpi_active) {
                for (int i = nw - 1; i >= 0; --i)
                    if (w[i].t1 == 0 && strcmp(w[i].what, "the MPI") == 0) { w[i].t1 = t; break; }
                span_add(spans, LANE_MPI, o.mpi_rec, t, "MPI", o.mpi_rec_act);
                o.mpi_rec = 0;
            }
            mpi_active = 0;
            // ... and the firmware switches it off again
            mpi5 = mpi12 = 0;
            mpi_power_by_plan = 0;
            if (mpi_cmd == 1) mpi_cmd = 2;
            if (o.mpi_pwr) {
                span_add(spans, LANE_MPI, o.mpi_pwr, t, "pwr", o.mpi_pwr_act);
                o.mpi_pwr = 0;
            }
        } else if (strcmp(name, "gnss_enable_firehose_storage_mode") == 0) {
            if (ring == 1)
                plan_findings_add(f, SEV_ERROR, "firehose-ring", act, row, t,
                                  "the GNSS ring blob is running: it switches the receiver off in "
                                  "eclipse and below 15 V, and the log requests are lost with it");
            else if (ring == -1)
                plan_findings_add(f, SEV_WARN, "firehose-ring-unknown", act, row, t,
                                  "the GNSS ring blob may be running (it usually is); stop it "
                                  "before recording");
            else if (ring == 2)
                plan_findings_add(f, SEV_INFO, "ring-stop-flag", act, row, t,
                                  "the ring was stopped with its STOP flag, which did not hold on "
                                  "2026-10-10; hear its reply before relying on it");
            if (gnss_power == 0)
                plan_findings_add(f, SEV_ERROR, "firehose-unpowered", act, row, t,
                                  "the GNSS is switched off when recording starts");
            else if (gnss_power < 0)
                plan_findings_add(f, SEV_WARN, "firehose-power-unknown", act, row, t,
                                  "nothing in this agenda switches the GNSS on before recording");
            int busy = writer_open(w, nw, a0, t);
            if (busy >= 0)
                plan_findings_add(f, SEV_ERROR, "file-two-writers", act, row, t,
                                  "%s is already being written by %s", a0, w[busy].what);
            if (nw < MAX_FILES) {
                snprintf(w[nw].file, sizeof w[nw].file, "%s", a0);
                w[nw].t0 = t;
                w[nw].act = act;
                w[nw].what = "the GNSS firehose";
                nw++;
            }
            firehose = 1;
            o.gnss_rec = t;
            o.gnss_rec_act = act;
        } else if (strcmp(name, "gnss_disable_firehose_storage_mode") == 0) {
            if (firehose) {
                for (int i = nw - 1; i >= 0; --i)
                    if (w[i].t1 == 0 && strcmp(w[i].what, "the GNSS firehose") == 0) { w[i].t1 = t; break; }
                span_add(spans, LANE_GNSS, o.gnss_rec, t, "REC", o.gnss_rec_act);
                o.gnss_rec = 0;
            }
            firehose = 0;
        } else if (strcmp(name, "exec_blob_from_fs") == 0) {
            char path[256], buf[16], bargs[PLAN_CMD_MAX];
            if (blob_split_exec(x->line, path, sizeof path, buf, sizeof buf, bargs, sizeof bargs) == 0) {
                const blob_info_t *b = blob_find(path);
                char first[200];
                blob_arg(bargs, 0, first, sizeof first);
                if (strstr(path, "gnss_bestxyzb_ring")) {
                    if (blob_has_keyword(bargs, "STOP")) {
                        ring = 2;
                        if (o.ring) { span_add(spans, LANE_GNSS, o.ring, t, "ring", o.ring_act); o.ring = 0; }
                    } else {
                        ring = 1;
                        if (!blob_has_keyword(bargs, "NO_EPS_CTRL")) gnss_power = -1;
                        gnss_power_by_plan = 0;
                        if (!o.ring) { o.ring = t; o.ring_act = act; }
                    }
                } else if (strstr(path, "extended_beacon")) {
                    int on = strcmp(first, "0") != 0;
                    beacon = on;
                    if (on && !o.beacon) { o.beacon = t; o.beacon_act = act; }
                    span_add(spans, LANE_BEACON, t, t, on ? "xbcn" : "bcn", act);
                } else if (b && (b->effects & BLOB_DOWNLINKS) && (b->effects & BLOB_READS_FILE)) {
                    if (nd < MAX_FILES) {
                        snprintf(dl[nd].file, sizeof dl[nd].file, "%s", first);
                        dl[nd].t = t;
                        dl[nd].act = act;
                        dl[nd].row = row;
                        nd++;
                    }
                    span_add(spans, LANE_DL, t, t, "dl", act);
                } else if (b && (b->effects & BLOB_DOWNLINKS)) {
                    span_add(spans, LANE_DL, t, t, "dl", act);
                } else if (strstr(path, "camera_capture")) {
                    if (strstr(path, "camera_capture_v3")) {
                        if (cam_setup != 0 && t - cam_setup < CAMERA_V3_WAIT_MS)
                            plan_findings_add(f, SEV_WARN, "camera-setup", act, row, t,
                                              "camera_setup() less than %d s before this picture: "
                                              "v3 finds the camera on and does not wait for it",
                                              CAMERA_V3_WAIT_MS / 1000);
                    } else if (cam_setup == 0 || t - cam_setup < CAMERA_SETUP_MIN_MS
                               || t - cam_setup > CAMERA_SETUP_MAX_MS) {
                        plan_findings_add(f, SEV_WARN, "camera-setup", act, row, t,
                                          "no camera_setup() 20-120 s before this picture");
                    }
                    span_add(spans, LANE_CAM, t, t, "cam", act);
                }
            }
        } else if (strcmp(name, "agenda_delete_by_name") == 0 && strcmp(a0, "exec_blob_from_fs") == 0) {
            if (o.ring) { span_add(spans, LANE_GNSS, o.ring, t, "ring", o.ring_act); o.ring = 0; }
            if (o.beacon) { span_add(spans, LANE_BEACON, o.beacon, t, "xbcn", o.beacon_act); o.beacon = 0; }
            if (beacon != 0) blobs_deleted = 1;
            ring = 0;
            beacon = 0;
        } else if (strcmp(name, "agenda_delete_all") == 0) {
            int later = 0;
            for (int j = k + 1; j < no; ++j)
                if (e->v[ord[j].idx].tsexec_ms > t) later++;
            if (later > 0)
                plan_findings_add(f, SEV_ERROR, "delete-all", act, row, t,
                                  "agenda_delete_all() also deletes the %d commands this agenda "
                                  "schedules after it", later);
            ring = 0;
            beacon = 0;
        } else if (strcmp(name, "camera_setup") == 0) {
            cam_setup = t;
        } else if (strcmp(name, "camera_capture") == 0) {
            if (cam_setup == 0 || t - cam_setup < CAMERA_SETUP_MIN_MS
                || t - cam_setup > CAMERA_SETUP_MAX_MS)
                plan_findings_add(f, SEV_WARN, "camera-setup", act, row, t,
                                  "no camera_setup() 20-120 s before this picture");
            span_add(spans, LANE_CAM, t, t, "cam", act);
        } else if (strcmp(name, "adcs_generic_command") == 0 && strcmp(a0, "104") == 0) {
            sd_log = 1;
            if (!o.sd_log) { o.sd_log = t; o.sd_log_act = act; }
        } else if (strcmp(name, "adcs_set_sd_log_config") == 0) {
            if (o.sd_log) { span_add(spans, LANE_ADCS, o.sd_log, t, "log", o.sd_log_act); o.sd_log = 0; }
            sd_log = 0;
        } else if (strcmp(name, "adcs_attitude_control_mode") == 0) {
            if (o.ctrl) span_add(spans, LANE_ADCS, o.ctrl, t, o.ctrl_label, o.ctrl_act);
            ctrl = atoi(a0);
            o.ctrl = t;
            o.ctrl_act = act;
            snprintf(o.ctrl_label, sizeof o.ctrl_label, "ctl %d", ctrl);
        } else if (strcmp(name, "adcs_set_commanded_attitude_angles") == 0) {
            double v[3] = {0, 0, 0};
            sscanf(args, "%lf,%lf,%lf", &v[0], &v[1], &v[2]);
            int nz = fabs(v[0]) > 1e-9 || fabs(v[1]) > 1e-9 || fabs(v[2]) > 1e-9;
            if (nz && ctrl == 0)
                plan_findings_add(f, SEV_WARN, "angles-no-control", act, row, t,
                                  "commanded angles with the ADCS control mode at 0 (none)");
            if (o.angles) span_add(spans, LANE_ADCS, o.angles, t, o.angles_label, o.angles_act);
            o.angles = nz ? t : 0;
            o.angles_act = act;
            snprintf(o.angles_label, sizeof o.angles_label, "%g,%g,%g", v[0], v[1], v[2]);
            angles_nonzero = nz;
        }
    }

    // ---- downlinks against the files' writing
    for (int i = 0; i < nd; ++i) {
        for (int j = 0; j < nw; ++j) {
            if (strcmp(dl[i].file, w[j].file) != 0) continue;
            int during = w[j].t0 <= dl[i].t && (w[j].t1 == 0 || w[j].t1 > dl[i].t);
            int before = dl[i].t < w[j].t0;
            if (during || before) {
                plan_findings_add(f, SEV_ERROR, "downlink-early", dl[i].act, dl[i].row, dl[i].t,
                                  "%s is downlinked %s %s writes it", dl[i].file,
                                  during ? "while" : "before", w[j].what);
                break;
            }
        }
    }

    // ---- what is left on at the end
    if (mpi_active)
        plan_findings_add(f, SEV_WARN, "mpi-left-on", -1, -1, 0, "the MPI is still recording at "
                          "the end of the agenda");
    if (mpi_power_by_plan)
        plan_findings_add(f, SEV_WARN, "mpi-power-left-on", -1, -1, 0,
                          "the agenda switches the MPI on and never off");
    if (firehose)
        plan_findings_add(f, SEV_WARN, "firehose-left-on", -1, -1, 0,
                          "the GNSS is still recording at the end of the agenda");
    if (gnss_power_by_plan && gnss_power == 1)
        plan_findings_add(f, SEV_WARN, "gnss-left-on", -1, -1, 0,
                          "the agenda switches the GNSS on and never off");
    if (sd_log)
        plan_findings_add(f, SEV_WARN, "sd-log-left-on", -1, -1, 0,
                          "ADCS SD logging is started and never stopped");
    if (angles_nonzero)
        plan_findings_add(f, SEV_WARN, "angles-left", -1, -1, 0,
                          "the commanded angles are not back to 0,0,0 at the end");
    if (blobs_deleted && beacon == 0)
        plan_findings_add(f, SEV_WARN, "beacon-stopped", -1, -1, 0,
                          "the blobs are stopped and the extended beacon is not started again");

    // ---- spans still open
    if (o.mpi_rec) span_add(spans, LANE_MPI, o.mpi_rec, close_at, "MPI", o.mpi_rec_act);
    if (o.mpi_pwr) span_add(spans, LANE_MPI, o.mpi_pwr, close_at, "pwr", o.mpi_pwr_act);
    if (o.gnss_rec) span_add(spans, LANE_GNSS, o.gnss_rec, close_at, "REC", o.gnss_rec_act);
    if (o.gnss_pwr) span_add(spans, LANE_GNSS, o.gnss_pwr, close_at, "pwr", o.gnss_pwr_act);
    if (o.ring) span_add(spans, LANE_GNSS, o.ring, close_at, "ring", o.ring_act);
    if (o.beacon) span_add(spans, LANE_BEACON, o.beacon, close_at, "xbcn", o.beacon_act);
    if (o.sd_log) span_add(spans, LANE_ADCS, o.sd_log, close_at, "log", o.sd_log_act);
    if (o.ctrl) span_add(spans, LANE_ADCS, o.ctrl, close_at, o.ctrl_label, o.ctrl_act);
    if (o.angles) span_add(spans, LANE_ADCS, o.angles, close_at, o.angles_label, o.angles_act);

    free(ord);
    free(seen);
    free(w);
    free(dl);
    return 0;
}
