/*

    Simple Satellite Operations  plan_kinds_ops.c

    The operational activity kinds: the beacon, ADCS modes and pointing,
    an MPI run with its pointing strategy, GNSS sessions, and pictures.
    Each turns its fields into the command sequence the team has flown
    (Operations/Agendas and the sent_tcmd table, Sept-Nov 2026); the
    argument meanings are the firmware's at tag sat-1-rc3:

      eps_set_channel_enabled(<gnss|mpi_5v|mpi_12v>,<0|1>)
      adcs_attitude_control_mode(<mode 0-15>,<timeout s, 0 none>)
      adcs_attitude_estimation_mode(<mode 0-7>)
      MPI_max_temperature_shutoff_celcius: 0 turns the 60 C cut-out off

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
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

void pk_subst(const char *tmpl, long long ms, char *out, size_t n)
{
    time_t t = (time_t)(ms / 1000);
    struct tm tm;
    gmtime_r(&t, &tm);
    char date[16], tod[16];
    strftime(date, sizeof date, "%Y-%m-%d", &tm);
    strftime(tod, sizeof tod, "%H%M%S", &tm);
    size_t k = 0;
    for (const char *p = tmpl; *p && k + 1 < n;) {
        const char *rep = NULL;
        size_t skip = 0;
        if (strncmp(p, "{DATE}", 6) == 0) { rep = date; skip = 6; }
        else if (strncmp(p, "{TIME}", 6) == 0) { rep = tod; skip = 6; }
        if (rep) {
            for (const char *r = rep; *r && k + 1 < n; ++r) out[k++] = *r;
            p += skip;
        } else {
            out[k++] = *p++;
        }
    }
    out[k] = '\0';
}

// The index of a value in a NULL-terminated name list, or -1.
static int name_index(const char *const *names, const char *v)
{
    for (int i = 0; names[i]; ++i)
        if (strcmp(names[i], v) == 0) return i;
    return -1;
}

// ---- beacon -----------------------------------------------------------------

static const char *const BEACON_ACTIONS[] = {
    "ext_on", "basic_interval", "message", "stop_blobs", NULL,
};

static const plan_field_t BEACON_FIELDS[] = {
    { "action", "Action", F_ENUM, "ext_on", 0, -1, BEACON_ACTIONS,
      "ext_on: start the extended-beacon blob; basic_interval: the firmware beacon's period; "
      "message: the beacon's friendly text; stop_blobs: agenda_delete_by_name(exec_blob_from_fs), "
      "which stops EVERY self-rescheduling blob (beacon and GNSS ring alike)" },
    { "at", "At", F_TIME, "los+60s", 0, -1, NULL, "" },
    { "blob", "Blob", F_TEXT, "blobs/extended_beacon_v7.blob", 0, -1, NULL, "" },
    { "interval_ms", "Interval ms", F_INT, "9000", 1000, 3600000, NULL,
      "extended beacon or basic beacon period" },
    { "extra_args", "Extra blob args", F_TEXT, "8", 0, -1, NULL,
      "appended after the interval with ';' (v5 and later: stored beacons sent per run)" },
    { "message", "Message", F_TEXT, "Hello from CalgaryToSpace FrontierSat", 0, -1, NULL,
      "at most 41 characters" },
    { "repeat", "Repeat", F_INT, "1", 1, 100, NULL, "" },
    { "random", "Random", F_INT, "3", 0, 100, NULL, "" },
    { "notes", "Notes", F_TEXT, "", 0, -1, NULL, "" },
};

static int build_beacon(const plan_t *p, const plan_activity_t *a, int act, plan_rows_t *out,
                        char *err, size_t errn)
{
    long long t;
    if (pk_time(p, a, "at", &t, err, errn) != 0) return -1;
    int rep = pk_int(a, "repeat"), rnd = pk_int(a, "random");
    const char *note = plan_get(a, "notes");
    int action = name_index(BEACON_ACTIONS, plan_get(a, "action"));
    const char *extra = plan_get(a, "extra_args");
    switch (action) {
        case 0:
            return pk_single(out, act, t, rep, rnd, note[0] ? note : "Extended beacon on",
                             err, errn, "CTS1+exec_blob_from_fs(%s,0,%d%s%s)", plan_get(a, "blob"),
                             pk_int(a, "interval_ms"), extra[0] ? ";" : "", extra);
        case 1:
            return pk_single(out, act, t, rep, rnd, note[0] ? note : "Beacon period", err, errn,
                             "CTS1+config_set_int_var(COMMS_beacon_interval_ms,%d)",
                             pk_int(a, "interval_ms"));
        case 2:
            return pk_single(out, act, t, rep, rnd, note[0] ? note : "Beacon message", err, errn,
                             "CTS1+config_set_str_var(COMMS_beacon_friendly_message_str,%s)",
                             plan_get(a, "message"));
        case 3:
            return pk_single(out, act, t, rep, rnd,
                             note[0] ? note : "Stop every self-rescheduling blob", err, errn,
                             "CTS1+agenda_delete_by_name(exec_blob_from_fs)");
    }
    snprintf(err, errn, "unknown action");
    return -1;
}

const plan_kind_t PLAN_KIND_BEACON = {
    "beacon", "Beacon",
    "The extended-beacon blob, the firmware beacon's period and message, or stopping the blobs.",
    BEACON_FIELDS, (int)(sizeof BEACON_FIELDS / sizeof BEACON_FIELDS[0]), build_beacon,
};

// ---- ADCS -------------------------------------------------------------------

// "keep" first; the rest in firmware order, so index - 1 is the mode.
static const char *const RUN_MODES[] = { "keep", "off", "enabled", "triggered", "sim", NULL };
static const char *const EST_MODES[] = {
    "keep", "none", "mems_rate", "mag_rate", "mag_rate_pitch", "mag_sun_triad", "full_ekf",
    "gyro_ekf", "user", NULL,
};
static const char *const CTRL_MODES[] = {
    "keep", "none", "detumble", "y_thomson", "y_wheel_acq", "y_wheel_steady", "xyz_wheel",
    "sun_track", "target_track", "vfast_detumble", "fast_detumble", "user_1", "user_2",
    "stop_wheels", "user_coded", "sun_track_1ax", "target_track_1ax", NULL,
};
static const char *const POWER_PRESETS[] = { "keep", "wheels", NULL };
static const char *const SD_LOG[] = { "keep", "start", "stop", NULL };

// The SD-log start the team flew on 2026-09-17: every 10 s for 2 hours,
// raw rate sensor, rate sensor rates, fine estimated and estimated
// angular rates, wheel speed and magnetic field vector.
#define SD_LOG_HEX_DEFAULT "00 62 00 40 00 00 00 18 00 00 0A 00 00"

static const plan_field_t ADCS_FIELDS[] = {
    { "at", "At", F_TIME, "los+60s", 0, -1, NULL, "first step" },
    { "spacing", "Spacing", F_DUR, "10s", 1, 600, NULL, "between steps" },
    { "run_mode", "Run mode", F_ENUM, "keep", 0, -1, RUN_MODES, "adcs_set_run_mode" },
    { "power", "Power", F_ENUM, "keep", 0, -1, POWER_PRESETS,
      "wheels: adcs_set_power_control(1,1,0,0,0,1,1,1,0,0), CubeControl signal and motor "
      "power and the three CubeWheels" },
    { "est_params", "Estimation params", F_TEXT, "", 0, -1, NULL,
      "arguments for adcs_set_estimation_params (empty: leave them)" },
    { "estimation", "Estimation", F_ENUM, "keep", 0, -1, EST_MODES,
      "adcs_attitude_estimation_mode" },
    { "sd_log", "SD log", F_ENUM, "keep", 0, -1, SD_LOG,
      "start: adcs_generic_command(104,<hex>); stop: adcs_set_sd_log_config(1, ,0,0)" },
    { "sd_log_hex", "SD log config", F_TEXT, SD_LOG_HEX_DEFAULT, 0, -1, NULL, "" },
    { "control", "Control", F_ENUM, "keep", 0, -1, CTRL_MODES, "adcs_attitude_control_mode" },
    { "control_timeout", "Control timeout s", F_INT, "0", 0, 65535, NULL, "0: none" },
    { "angles", "Commanded angles", F_TEXT, "", 0, -1, NULL,
      "roll,pitch,yaw in degrees (empty: leave them)" },
    { "repeat", "Repeat", F_INT, "1", 1, 100, NULL, "" },
    { "random", "Random", F_INT, "5", 0, 100, NULL, "" },
    { "notes", "Notes", F_TEXT, "", 0, -1, NULL, "" },
};

// "r,p,y" into three numbers; 0 or -1.
int pk_angles(const char *s, double v[3])
{
    char tail = 0;
    return sscanf(s, "%lf,%lf,%lf%c", &v[0], &v[1], &v[2], &tail) == 3 ? 0 : -1;
}

static int build_adcs(const plan_t *p, const plan_activity_t *a, int act, plan_rows_t *out,
                      char *err, size_t errn)
{
    long long t;
    if (pk_time(p, a, "at", &t, err, errn) != 0) return -1;
    long long step = (long long) llround(pk_dur(a, "spacing") * 1000.0);
    int rep = pk_int(a, "repeat"), rnd = pk_int(a, "random");
    int i;

    if ((i = name_index(RUN_MODES, plan_get(a, "run_mode"))) > 0) {
        char note[64];
        snprintf(note, sizeof note, "ADCS run mode %d", i - 1);
        if (pk_single(out, act, t, rep, rnd, note, err, errn, "CTS1+adcs_set_run_mode(%d)",
                      i - 1) != 0) return -1;
        t += step;
    }
    if (name_index(POWER_PRESETS, plan_get(a, "power")) == 1) {
        if (pk_single(out, act, t, rep, rnd, "Wheels and CubeControl on", err, errn,
                      "CTS1+adcs_set_power_control(1,1,0,0,0,1,1,1,0,0)") != 0) return -1;
        t += step;
    }
    if (plan_get(a, "est_params")[0]) {
        if (pk_single(out, act, t, rep, rnd, "Set estimation parameters", err, errn,
                      "CTS1+adcs_set_estimation_params(%s)", plan_get(a, "est_params")) != 0)
            return -1;
        t += step;
    }
    if ((i = name_index(EST_MODES, plan_get(a, "estimation"))) > 0) {
        char note[64];
        snprintf(note, sizeof note, "Estimation mode %d (%s)", i - 1, EST_MODES[i]);
        if (pk_single(out, act, t, rep, rnd, note, err, errn,
                      "CTS1+adcs_attitude_estimation_mode(%d)", i - 1) != 0) return -1;
        t += step;
    }
    int sd = name_index(SD_LOG, plan_get(a, "sd_log"));
    if (sd == 1) {
        if (pk_single(out, act, t, rep, rnd, "ADCS SD logging on", err, errn,
                      "CTS1+adcs_generic_command(104,%s)", plan_get(a, "sd_log_hex")) != 0)
            return -1;
        t += step;
    }
    if ((i = name_index(CTRL_MODES, plan_get(a, "control"))) > 0) {
        char note[64];
        snprintf(note, sizeof note, "Control mode %d (%s)", i - 1, CTRL_MODES[i]);
        if (pk_single(out, act, t, rep, rnd, note, err, errn,
                      "CTS1+adcs_attitude_control_mode(%d,%d)", i - 1,
                      pk_int(a, "control_timeout")) != 0) return -1;
        t += step;
    }
    const char *ang = plan_get(a, "angles");
    if (ang[0]) {
        double v[3];
        if (pk_angles(ang, v) != 0) {
            snprintf(err, errn, "angles: '%s' is not roll,pitch,yaw", ang);
            return -1;
        }
        if (pk_single(out, act, t, rep, rnd, "Commanded attitude", err, errn,
                      "CTS1+adcs_set_commanded_attitude_angles(%.1f,%.1f,%.1f)",
                      v[0], v[1], v[2]) != 0) return -1;
        t += step;
    }
    if (sd == 2) {
        if (pk_single(out, act, t, rep, rnd, "ADCS SD logging off", err, errn,
                      "CTS1+adcs_set_sd_log_config(1, ,0,0)") != 0) return -1;
    }
    const char *note = plan_get(a, "notes");
    if (note[0])
        for (int k = 0; k < out->n; ++k)
            if (out->v[k].act == act)
                snprintf(out->v[k].notes, sizeof out->v[k].notes, "%s", note);
    return 0;
}

const plan_kind_t PLAN_KIND_ADCS = {
    "adcs", "ADCS",
    "ADCS run mode, power, estimation and control modes, commanded angles and SD logging, "
    "in the order the team sets them up.",
    ADCS_FIELDS, (int)(sizeof ADCS_FIELDS / sizeof ADCS_FIELDS[0]), build_adcs,
};

// ---- MPI run ----------------------------------------------------------------

static const char *const MPI_TARGETS[] = { "time", "aurora", "cusp", "steve", "umbra", NULL };
static const char *const HEMIS[] = { "N", "S", "any", NULL };
static const char *const DARK[] = { "any", "umbra", NULL };
static const char *const POINTING[] = { "hold", "fixed", "pitch_scan", "yaw_sweep", NULL };
static const char *const POINT_CONTROL[] = { "keep", "xyz_wheel", NULL };

static const plan_field_t MPI_FIELDS[] = {
    { "target", "Target", F_ENUM, "time", 0, -1, MPI_TARGETS,
      "where to run: a time you give, an auroral, cusp or STEVE crossing, or an umbra. Snap (t) "
      "starts it at the crossing's entry, or with Length 0 covers the crossing (region_crossings' "
      "quasi-dipole bands)" },
    { "hemi", "Hemisphere", F_ENUM, "N", 0, -1, HEMIS, "" },
    { "dark", "Darkness", F_ENUM, "any", 0, -1, DARK, "umbra: only crossings in the Earth's shadow" },
    { "nth", "Which crossing", F_INT, "1", 1, 50, NULL, "1 = the first after the uplink pass" },
    { "margin", "Margin", F_DUR, "30s", 0, 3600, NULL,
      "with Length 0, added before and after the crossing a snap covers" },
    { "start", "Start", F_TIME, "los+30m", 0, -1, NULL, "first MPI enable" },
    { "length", "Length", F_DUR, "30s", 0, 86400, NULL,
      "how long it records from Start; 0: until Stop" },
    { "stop", "Stop", F_TIME, "los+30m30s", 0, -1, NULL, "last MPI disable, when Length is 0" },
    { "snapped", "Snapped to", F_TEXT, "", 0, -1, NULL,
      "what the last snap found (kept to check against newer TLEs)" },
    { "file", "File", F_TEXT, "mpi_data/{DATE}_{TIME}Z.mpi", 0, -1, NULL,
      "per enable; {DATE} and {TIME} are its UTC start" },
    { "on_s", "On", F_DUR, "0", 0, 86400, NULL, "segment length (0: one continuous run)" },
    { "off_s", "Off", F_DUR, "5s", 0, 3600, NULL, "gap between segments" },
    { "power_lead", "Power-on lead", F_DUR, "0", 0, 7200, NULL,
      "0: the recording switches the MPI on itself (mpi_enable_active_mode waits the 5 s it "
      "takes to boot), and an MPI command gets power just long enough before the start; "
      "otherwise switch it on this long before" },
    { "power_off", "Power off after", F_BOOL, "0", 0, -1, NULL,
      "also switch the channels off after the run (mpi_disable_active_mode already does)" },
    { "no_temp_cutout", "No 60 C cut-out", F_BOOL, "0", 0, -1, NULL,
      "config_set_int_var(MPI_max_temperature_shutoff_celcius,0), as the team has done "
      "before runs; it turns the firmware's over-temperature stop off" },
    { "mpi_cmd_hex", "MPI command", F_TEXT, "", 0, -1, NULL,
      "hex for mpi_send_command_get_response_hex after power-on (empty: none)" },
    { "pointing", "Pointing", F_ENUM, "hold", 0, -1, POINTING,
      "hold: no ADCS commands; fixed: hold 'angles'; pitch_scan: step through 'pitch_scan'; "
      "yaw_sweep: point at the sweep's first yaw, then turn once to its last, recording "
      "'yaw_time' longer" },
    { "angles", "Angles", F_TEXT, "0,-60,0", 0, -1, NULL,
      "roll,pitch,yaw for fixed pointing; the yaw sweep takes its roll and pitch" },
    { "pitch_scan", "Pitch scan", F_TEXT, "-30:120,30:120", 0, -1, NULL,
      "pitch:seconds pairs from the start (roll and yaw 0)" },
    { "yaw_sweep", "Yaw sweep", F_TEXT, "-30:30", 0, -1, NULL,
      "from:to yaw in degrees: the spacecraft is pointed at 'from' ahead of the run, held "
      "there for its Length, then sent to 'to' in one command, so the ADCS makes the turn "
      "at its own pace" },
    { "yaw_time", "Yaw time", F_DUR, "60s", 1, 3600, NULL,
      "how long the recording goes on after the turn command: a 60 degree turn came within "
      "1 degree in about 60 s (2026-10-28 pitch scan), and turns peak near 4 deg/s" },
    { "control", "ADCS control", F_ENUM, "xyz_wheel", 0, -1, POINT_CONTROL,
      "xyz_wheel: switch to XYZ wheel control (5) before pointing, since sun tracking does "
      "not follow commanded angles; keep: no mode change" },
    { "point_lead", "Pointing lead", F_DUR, "3m", 0, 3600, NULL,
      "how long before the start the control switch and the first angles go, so the "
      "spacecraft has turned and settled (0: with the set-up steps just before the start)" },
    { "control_after", "Control after", F_ENUM, "sun_track", 0, -1, CTRL_MODES,
      "the control mode to return to after the run, when the pointing switched to xyz_wheel "
      "(keep: stay in XYZ wheel control)" },
    { "reset_angles", "Reset angles after", F_BOOL, "1", 0, -1, NULL, "back to 0,0,0" },
    { "sd_log", "ADCS SD log", F_BOOL, "0", 0, -1, NULL, "log the attitude around the run" },
    { "sd_log_hex", "SD log config", F_TEXT, SD_LOG_HEX_DEFAULT, 0, -1, NULL, "" },
    { "sd_log_after", "Stop log after", F_DUR, "10m", 0, 86400, NULL, "after the stop" },
    { "spacing", "Spacing", F_DUR, "10s", 1, 600, NULL, "between set-up steps" },
    { "repeat", "Repeat", F_INT, "1", 1, 100, NULL, "" },
    { "random", "Random", F_INT, "3", 0, 100, NULL, "" },
    { "notes", "Notes", F_TEXT, "", 0, -1, NULL, "" },
};

// "from:to" yaw degrees; 0, or -1 when s is not two numbers so joined.
int pk_yaw_range(const char *s, double *from, double *to)
{
    char tail = 0;
    return sscanf(s, "%lf:%lf%c", from, to, &tail) == 2 ? 0 : -1;
}

// "p:s,p:s,..." into pitches and dwell seconds; the count, or -1.
int pk_pitch_scan(const char *s, double *pitch, double *dwell, int max)
{
    int n = 0;
    const char *q = s;
    while (*q) {
        if (n == max) return -1;
        char *e = NULL;
        pitch[n] = strtod(q, &e);
        if (e == q || *e != ':') return -1;
        q = e + 1;
        dwell[n] = strtod(q, &e);
        if (e == q || dwell[n] <= 0.0) return -1;
        n++;
        q = e;
        if (*q == ',') q++;
        else if (*q) return -1;
    }
    return n;
}

static int build_mpi(const plan_t *p, const plan_activity_t *a, int act, plan_rows_t *out,
                     char *err, size_t errn)
{
    long long start, stop;
    if (pk_time(p, a, "start", &start, err, errn) != 0) return -1;
    double length = pk_dur(a, "length");
    if (length > 0.0) stop = start + (long long) llround(length * 1000.0);
    else if (pk_time(p, a, "stop", &stop, err, errn) != 0) return -1;
    if (start <= 0 || stop <= start) {
        snprintf(err, errn, "the run needs a start and a later stop");
        return -1;
    }
    int rep = pk_int(a, "repeat"), rnd = pk_int(a, "random");
    long long sp = (long long) llround(pk_dur(a, "spacing") * 1000.0);
    int pointing = name_index(POINTING, plan_get(a, "pointing"));
    const char *hex = plan_get(a, "mpi_cmd_hex");

    double fixed[3] = {0, 0, 0}, pitch[32], dwell[32], yaw_to = 0;
    int npitch = 0;
    long long yaw_ms = 0;
    if ((pointing == 1 || pointing == 3) && pk_angles(plan_get(a, "angles"), fixed) != 0) {
        snprintf(err, errn, "angles: '%s' is not roll,pitch,yaw", plan_get(a, "angles"));
        return -1;
    }
    if (pointing == 3) {
        // Pointed at the first yaw ahead of the run, at the roll and pitch
        // of the angles; turned to the last where the run would have stopped
        if (pk_yaw_range(plan_get(a, "yaw_sweep"), &fixed[2], &yaw_to) != 0) {
            snprintf(err, errn, "yaw_sweep: '%s' is not from:to degrees", plan_get(a, "yaw_sweep"));
            return -1;
        }
        yaw_ms = (long long) llround(pk_dur(a, "yaw_time") * 1000.0);
    }
    // The recording runs on through the turn
    long long rec_stop = stop + yaw_ms;
    // Pointing switches to XYZ wheel control first and, with a lead, goes
    // that long before the start rather than among the set-up steps
    int ctrl = pointing > 0 && name_index(POINT_CONTROL, plan_get(a, "control")) == 1;
    int after = ctrl ? name_index(CTRL_MODES, plan_get(a, "control_after")) : 0;
    long long point_lead = (long long) llround(pk_dur(a, "point_lead") * 1000.0);
    int early = pointing > 0 && point_lead > 0;
    if (pointing == 2) {
        npitch = pk_pitch_scan(plan_get(a, "pitch_scan"), pitch, dwell, 32);
        if (npitch <= 0) {
            snprintf(err, errn, "pitch_scan: '%s' is not pitch:seconds pairs",
                     plan_get(a, "pitch_scan"));
            return -1;
        }
        fixed[1] = pitch[0];
    }

    // ---- set-up, ending before the start. mpi_enable_active_mode switches
    // the MPI on and waits for it to boot, so power lines are written only
    // when a lead is asked for or a command must reach the MPI first; that
    // command waits the boot after the 12 V line, however close the spacing.
    if (early) {
        long long tp = start - point_lead;
        if (tp + (ctrl ? sp : 0) >= start) {
            snprintf(err, errn, "the pointing lead leaves no room for the control switch %g s "
                     "before the angles", sp / 1000.0);
            return -1;
        }
        if (ctrl) {
            if (pk_single(out, act, tp, rep, rnd, "XYZ wheel control for the pointing", err, errn,
                          "CTS1+adcs_attitude_control_mode(5,0)") != 0) return -1;
            tp += sp;
        }
        if (pk_single(out, act, tp, rep, rnd, "Point for the MPI", err, errn,
                      "CTS1+adcs_set_commanded_attitude_angles(%.1f,%.1f,%.1f)",
                      fixed[0], fixed[1], fixed[2]) != 0) return -1;
    }
    int point_setup = pointing > 0 && !early ? 1 + ctrl : 0;
    int nsetup = (pk_bool(a, "sd_log") ? 1 : 0) + point_setup
               + (pk_bool(a, "no_temp_cutout") ? 1 : 0);
    double lead = pk_dur(a, "power_lead");
    int powered = lead > 0.0 || hex[0];
    if (powered) nsetup += 2 + (hex[0] ? 1 : 0);
    long long boot_gap = hex[0] && sp < MPI_BOOT_MS ? MPI_BOOT_MS : sp;
    // From the first set-up step to the last
    long long setup_ms = nsetup > 0 ? (nsetup - 1) * sp + (hex[0] ? boot_gap - sp : 0) : 0;
    long long t = lead > 0.0 ? start - (long long) llround(lead * 1000.0) : start - setup_ms - sp;
    if (t + setup_ms >= start && nsetup > 0) {
        snprintf(err, errn, "the power-on lead leaves no room for %d set-up steps %g s apart "
                 "before the start", nsetup, sp / 1000.0);
        return -1;
    }
    if (pk_bool(a, "sd_log")) {
        if (pk_single(out, act, t, rep, rnd, "ADCS SD logging on", err, errn,
                      "CTS1+adcs_generic_command(104,%s)", plan_get(a, "sd_log_hex")) != 0)
            return -1;
        t += sp;
    }
    if (point_setup) {
        if (ctrl) {
            if (pk_single(out, act, t, rep, rnd, "XYZ wheel control for the pointing", err, errn,
                          "CTS1+adcs_attitude_control_mode(5,0)") != 0) return -1;
            t += sp;
        }
        if (pk_single(out, act, t, rep, rnd, "Point for the MPI", err, errn,
                      "CTS1+adcs_set_commanded_attitude_angles(%.1f,%.1f,%.1f)",
                      fixed[0], fixed[1], fixed[2]) != 0) return -1;
        t += sp;
    }
    if (pk_bool(a, "no_temp_cutout")) {
        if (pk_single(out, act, t, rep, rnd, "MPI over-temperature cut-out off", err, errn,
                      "CTS1+config_set_int_var(MPI_max_temperature_shutoff_celcius,0)") != 0)
            return -1;
        t += sp;
    }
    if (powered) {
        if (pk_single(out, act, t, rep, rnd, "MPI 5 V on", err, errn,
                      "CTS1+eps_set_channel_enabled(mpi_5v,1)") != 0) return -1;
        t += sp;
        if (pk_single(out, act, t, rep, rnd, "MPI 12 V on", err, errn,
                      "CTS1+eps_set_channel_enabled(mpi_12v,1)") != 0) return -1;
        t += boot_gap;
        if (hex[0]) {
            if (pk_single(out, act, t, rep, rnd, "MPI command", err, errn,
                          "CTS1+mpi_send_command_get_response_hex(%s)", hex) != 0) return -1;
        }
    }

    // ---- the run, in segments when on_s is set
    double on = pk_dur(a, "on_s"), off = pk_dur(a, "off_s");
    long long on_ms = (long long) llround(on * 1000.0), off_ms = (long long) llround(off * 1000.0);
    for (long long s = start; s < rec_stop;) {
        long long e = on_ms > 0 && s + on_ms < rec_stop ? s + on_ms : rec_stop;
        char file[PLAN_VAL_MAX];
        pk_subst(plan_get(a, "file"), s, file, sizeof file);
        if (pk_single(out, act, s, rep, rnd, "Enable MPI", err, errn,
                      "CTS1+mpi_enable_active_mode(%s)", file) != 0) return -1;
        if (pk_single(out, act, e, rep, rnd, "Disable MPI", err, errn,
                      "CTS1+mpi_disable_active_mode()") != 0) return -1;
        if (on_ms <= 0) break;
        s = e + off_ms;
    }

    // ---- the pitch scan's later steps
    long long ts = start;
    for (int k = 1; k < npitch; ++k) {
        ts += (long long) llround(dwell[k - 1] * 1000.0);
        if (ts >= stop) break;
        char note[64];
        snprintf(note, sizeof note, "Pitch %.0f deg", pitch[k]);
        if (pk_single(out, act, ts, rep, rnd, note, err, errn,
                      "CTS1+adcs_set_commanded_attitude_angles(0.0,%.1f,0.0)", pitch[k]) != 0)
            return -1;
    }

    // ---- the yaw sweep's one turn, where the run would have stopped
    if (pointing == 3) {
        char note[64];
        snprintf(note, sizeof note, "Turn to yaw %.0f deg", yaw_to);
        if (pk_single(out, act, stop, rep, rnd, note, err, errn,
                      "CTS1+adcs_set_commanded_attitude_angles(%.1f,%.1f,%.1f)", fixed[0],
                      fixed[1], yaw_to) != 0)
            return -1;
    }

    // ---- after
    t = rec_stop + sp;
    if (pointing > 0 && pk_bool(a, "reset_angles")) {
        if (pk_single(out, act, t, rep, rnd, "Back to 0,0,0", err, errn,
                      "CTS1+adcs_set_commanded_attitude_angles(0.0,0.0,0.0)") != 0) return -1;
        t += sp;
    }
    if (after > 0) {
        char note[64];
        snprintf(note, sizeof note, "Control back to %s", CTRL_MODES[after]);
        if (pk_single(out, act, t, rep, rnd, note, err, errn,
                      "CTS1+adcs_attitude_control_mode(%d,0)", after - 1) != 0) return -1;
        t += sp;
    }
    if (powered && pk_bool(a, "power_off")) {
        if (pk_single(out, act, t, rep, rnd, "MPI 12 V off", err, errn,
                      "CTS1+eps_set_channel_enabled(mpi_12v,0)") != 0) return -1;
        t += sp;
        if (pk_single(out, act, t, rep, rnd, "MPI 5 V off", err, errn,
                      "CTS1+eps_set_channel_enabled(mpi_5v,0)") != 0) return -1;
        t += sp;
    }
    if (pk_bool(a, "sd_log")) {
        long long tl = rec_stop + (long long) llround(pk_dur(a, "sd_log_after") * 1000.0);
        if (tl < t) tl = t;
        if (pk_single(out, act, tl, rep, rnd, "ADCS SD logging off", err, errn,
                      "CTS1+adcs_set_sd_log_config(1, ,0,0)") != 0) return -1;
    }
    return 0;
}

const plan_kind_t PLAN_KIND_MPI = {
    "mpi_run", "MPI run",
    "Power the MPI, point the spacecraft, record in segments over a target region, and "
    "tidy up after.",
    MPI_FIELDS, (int)(sizeof MPI_FIELDS / sizeof MPI_FIELDS[0]), build_mpi,
};

// ---- GNSS -------------------------------------------------------------------

static const char *const GNSS_ACTIONS[] = { "ring_start", "ring_stop", "firehose", "command", NULL };
static const char *const RING_FLAGS[] = { "none", "TRACK_MPI", "GOOD_ONLY", NULL };
static const char *const RING_STOP_BY[] = { "flag", "delete_blobs", NULL };

static const plan_field_t GNSS_FIELDS[] = {
    { "action", "Action", F_ENUM, "firehose", 0, -1, GNSS_ACTIONS,
      "ring_start / ring_stop: the BESTXYZB ring blob; firehose: a recording session (stops "
      "the ring first, since it power-cycles the receiver); command: one receiver command" },
    { "at", "At", F_TIME, "los+60s", 0, -1, NULL, "" },
    { "spacing", "Spacing", F_DUR, "10s", 1, 600, NULL, "" },
    { "ring_blob", "Ring blob", F_TEXT, "blobs/gnss_bestxyzb_ring_v2.blob", 0, -1, NULL, "" },
    { "ring_args", "Ring args", F_TEXT, "9000;5", 0, -1, NULL, "interval_ms;records" },
    { "ring_flag", "Ring flag", F_ENUM, "none", 0, -1, RING_FLAGS, "" },
    { "ring_stop_by", "Stop ring by", F_ENUM, "flag", 0, -1, RING_STOP_BY,
      "flag: the ring's own STOP argument (it did not hold on 2026-10-10); delete_blobs: "
      "agenda_delete_by_name(exec_blob_from_fs), which also stops the extended beacon, "
      "then re-arms the beacon" },
    { "beacon_rearm", "Beacon re-arm", F_TEXT,
      "exec_blob_from_fs(blobs/extended_beacon_v7.blob,0,9000;8)", 0, -1, NULL,
      "sent after delete_blobs" },
    { "boot_wait", "Receiver boot wait", F_DUR, "60s", 0, 600, NULL,
      "from power-on to the first log request; OEM7 log requests do not survive a power cycle" },
    { "logs", "Logs", F_TEXT, "log rangecmpb ontime 30", 0, -1, NULL,
      "receiver commands before recording, separated by |" },
    { "file", "File", F_TEXT, "gnss_data/{DATE}_rangecmpb.gnss", 0, -1, NULL,
      "firehose file; {DATE}/{TIME} are the session start" },
    { "duration", "Duration", F_DUR, "90m", 60, 86400, NULL, "recording length" },
    { "time_sync_after", "Clock from GNSS after", F_DUR, "0", 0, 86400, NULL,
      "set_obc_time_based_on_gnss_time this long after power-on (0: no)" },
    { "restart_ring", "Restart ring after", F_BOOL, "1", 0, -1, NULL, "" },
    { "command", "Command", F_TEXT, "log bestxyzb once", 0, -1, NULL, "for action command" },
    { "repeat", "Repeat", F_INT, "1", 1, 100, NULL, "" },
    { "random", "Random", F_INT, "3", 0, 100, NULL, "" },
    { "notes", "Notes", F_TEXT, "", 0, -1, NULL, "" },
};

static int ring_start(plan_rows_t *out, int act, long long t, int rep, int rnd,
                      const plan_activity_t *a, char *err, size_t errn)
{
    const char *flag = plan_get(a, "ring_flag");
    int has = strcmp(flag, "none") != 0;
    return pk_single(out, act, t, rep, rnd, "GNSS ring on", err, errn,
                     "CTS1+exec_blob_from_fs(%s,0,%s%s%s)", plan_get(a, "ring_blob"),
                     plan_get(a, "ring_args"), has ? ";" : "", has ? flag : "");
}

static int ring_stop(plan_rows_t *out, int act, long long t, int rep, int rnd,
                     const plan_activity_t *a, char *err, size_t errn)
{
    return pk_single(out, act, t, rep, rnd, "GNSS ring off", err, errn,
                     "CTS1+exec_blob_from_fs(%s,0,0;0;STOP)", plan_get(a, "ring_blob"));
}

static int build_gnss(const plan_t *p, const plan_activity_t *a, int act, plan_rows_t *out,
                      char *err, size_t errn)
{
    long long t;
    if (pk_time(p, a, "at", &t, err, errn) != 0) return -1;
    long long sp = (long long) llround(pk_dur(a, "spacing") * 1000.0);
    int rep = pk_int(a, "repeat"), rnd = pk_int(a, "random");
    int action = name_index(GNSS_ACTIONS, plan_get(a, "action"));
    if (action == 0) return ring_start(out, act, t, rep, rnd, a, err, errn);
    if (action == 1) return ring_stop(out, act, t, rep, rnd, a, err, errn);
    if (action == 3)
        return pk_single(out, act, t, rep, rnd, "GNSS command", err, errn,
                         "CTS1+gnss_send_cmd_ascii(%s)", plan_get(a, "command"));

    // Firehose
    long long t0 = t;
    if (name_index(RING_STOP_BY, plan_get(a, "ring_stop_by")) == 1) {
        if (pk_single(out, act, t, rep, rnd, "Stop every self-rescheduling blob", err, errn,
                      "CTS1+agenda_delete_by_name(exec_blob_from_fs)") != 0) return -1;
        t += sp;
        if (pk_single(out, act, t, rep, rnd, "Re-arm the extended beacon", err, errn,
                      "CTS1+%s", plan_get(a, "beacon_rearm")) != 0) return -1;
    } else if (ring_stop(out, act, t, rep, rnd, a, err, errn) != 0) {
        return -1;
    }
    t += sp;
    long long t_power = t;
    if (pk_single(out, act, t, rep, rnd, "GNSS on", err, errn,
                  "CTS1+eps_set_channel_enabled(gnss,1)") != 0) return -1;
    double boot = pk_dur(a, "boot_wait");
    t += boot > 0.0 ? (long long) llround(boot * 1000.0) : sp;
    char logs[PLAN_VAL_MAX];
    snprintf(logs, sizeof logs, "%s", plan_get(a, "logs"));
    for (char *save = NULL, *tok = strtok_r(logs, "|", &save); tok; tok = strtok_r(NULL, "|", &save)) {
        while (*tok == ' ') tok++;
        size_t n = strlen(tok);
        while (n > 0 && tok[n - 1] == ' ') tok[--n] = '\0';
        if (!*tok) continue;
        if (pk_single(out, act, t, rep, rnd, "GNSS log", err, errn,
                      "CTS1+gnss_send_cmd_ascii(%s)", tok) != 0) return -1;
        t += sp;
    }
    char file[PLAN_VAL_MAX];
    pk_subst(plan_get(a, "file"), t0, file, sizeof file);
    if (pk_single(out, act, t, rep, rnd, "GNSS recording on", err, errn,
                  "CTS1+gnss_enable_firehose_storage_mode(%s)", file) != 0) return -1;
    long long end = t + (long long) llround(pk_dur(a, "duration") * 1000.0);
    double sync = pk_dur(a, "time_sync_after");
    if (sync > 0.0) {
        long long ts = t_power + (long long) llround(sync * 1000.0);
        if (ts >= end) {
            snprintf(err, errn, "the clock sync falls after the recording ends");
            return -1;
        }
        if (pk_single(out, act, ts, rep, rnd, "OBC clock from GNSS", err, errn,
                      "CTS1+set_obc_time_based_on_gnss_time()") != 0) return -1;
    }
    t = end;
    if (pk_single(out, act, t, rep, rnd, "GNSS recording off", err, errn,
                  "CTS1+gnss_disable_firehose_storage_mode()") != 0) return -1;
    t += sp;
    if (pk_single(out, act, t, rep, rnd, "GNSS logs off", err, errn,
                  "CTS1+gnss_send_cmd_ascii(unlogall)") != 0) return -1;
    t += sp;
    if (pk_single(out, act, t, rep, rnd, "GNSS off", err, errn,
                  "CTS1+eps_set_channel_enabled(gnss,0)") != 0) return -1;
    t += sp;
    if (pk_bool(a, "restart_ring") && ring_start(out, act, t, rep, rnd, a, err, errn) != 0)
        return -1;
    return 0;
}

const plan_kind_t PLAN_KIND_GNSS = {
    "gnss", "GNSS",
    "The BESTXYZB ring blob, or a firehose recording session (RANGECMPB etc.) with the "
    "ring stopped around it.",
    GNSS_FIELDS, (int)(sizeof GNSS_FIELDS / sizeof GNSS_FIELDS[0]), build_gnss,
};

// ---- camera -----------------------------------------------------------------

static const char *const LIGHT[] = { "d", "m", "n", "s", NULL };

static const plan_field_t CAMERA_FIELDS[] = {
    { "at", "Capture at", F_TIME, "los+30m", 0, -1, NULL, "" },
    { "light", "Light", F_ENUM, "d", 0, -1, LIGHT, "d day, m medium, n night, s" },
    { "file", "File", F_TEXT, "camera/{DATE}_{TIME}Z.img", 0, -1, NULL,
      "at most 31 characters; {DATE}/{TIME} are the capture time" },
    { "setup_lead", "Set-up lead", F_DUR, "30s", 1, 3600, NULL, "camera_setup() this long before" },
    { "repeat", "Repeat", F_INT, "1", 1, 100, NULL, "" },
    { "random", "Random", F_INT, "3", 0, 100, NULL, "" },
    { "notes", "Notes", F_TEXT, "", 0, -1, NULL, "" },
};

static int build_camera(const plan_t *p, const plan_activity_t *a, int act, plan_rows_t *out,
                        char *err, size_t errn)
{
    long long t;
    if (pk_time(p, a, "at", &t, err, errn) != 0) return -1;
    int rep = pk_int(a, "repeat"), rnd = pk_int(a, "random");
    long long lead = (long long) llround(pk_dur(a, "setup_lead") * 1000.0);
    char file[PLAN_VAL_MAX];
    pk_subst(plan_get(a, "file"), t, file, sizeof file);
    const char *note = plan_get(a, "notes");
    if (pk_single(out, act, t - lead, rep, rnd, "Set up camera", err, errn,
                  "CTS1+camera_setup()") != 0) return -1;
    return pk_single(out, act, t, rep, rnd, note[0] ? note : "Take picture", err, errn,
                     "CTS1+camera_capture(%s,%s)", file, plan_get(a, "light"));
}

const plan_kind_t PLAN_KIND_CAMERA = {
    "camera", "Picture",
    "Set the boom camera up and take a picture.",
    CAMERA_FIELDS, (int)(sizeof CAMERA_FIELDS / sizeof CAMERA_FIELDS[0]), build_camera,
};
