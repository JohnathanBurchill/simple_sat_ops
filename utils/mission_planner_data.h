/*

    Simple Satellite Operations  utils/mission_planner_data.h

    mission_planner's state outside the screen: the plan and everything
    derived from it (rows, agenda lines, findings, timeline spans), the
    spacecraft's status, the SatNOGS listing refresh, and the orbit --
    passes over the station, auroral, cusp and STEVE crossings, the
    Earth's shadow -- computed on a worker thread, since a day and a half
    of field-line tracing takes a few seconds.

    sgp4sdp4 keeps its state in globals, so the worker is the only thread
    that ever propagates.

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

#ifndef MISSION_PLANNER_DATA_H
#define MISSION_PLANNER_DATA_H

#include "plan.h"
#include "plan_check.h"
#include "plan_export.h"
#include "plan_sim.h"
#include "plan_status.h"
#include "regions.h"
#include "satnogs_cache.h"

#include <pthread.h>

#define MP_NORAD 69015
// The orbit is worked out this far ahead of the window's start
#define MP_ORBIT_HOURS 48

typedef struct {
    long long aos_ms, los_ms, peak_ms;
    double max_el;
} mp_pass_t;

typedef struct {
    // Inputs, set before the worker starts
    char tle_path[1024];
    char db_path[1024];
    long long t0_ms, t1_ms;
    // Results, read once state is 2
    mp_pass_t *passes;
    int n_passes;
    region_crossing_t *xing;
    int n_xing;
    shadow_span_t *shadow;
    int n_shadow;
    mag_region_t regions[MAG_REGION_COUNT];
    long long tle_epoch_ms;
    char tle_src[640];
    // The preamble's ADCS orbit parameters from that TLE (orbit_sgp4_params).
    // Kept from the last good run while the next one works, and read under mu.
    char sgp4_params[160];
    char err[256];
    // 0 idle, 1 running, 2 done, -1 failed
    volatile int state;
    pthread_t thread;
    // A worker has been started and not yet joined
    int live;
    // The results may be read: the worker finished well and was joined
    int ready;
    pthread_mutex_t mu;
} mp_orbit_t;

typedef struct {
    // The MPI-run target a candidate answers
    int region;     // MAG_REGION_* or -1 for umbra
    int hemi;
    long long t0, t1;
    // Seconds of it in umbra, and its mean MLT
    double umbra_s, mlt;
    // QD latitude where it enters and leaves
    double qd0, qd1;
} mp_candidate_t;

typedef struct {
    plan_t plan;
    char plan_path[1024];
    int dirty;

    plan_rows_t rows;
    plan_entries_t entries;
    plan_findings_t findings;
    plan_spans_t spans;
    char build_err[320];
    plan_check_ctx_t cctx;

    plan_status_t status;
    char db_path[1024];
    char archive[1024];
    char lister[1024];
    satnogs_job_t job;
    // The hours waiting to be listed (at most the current and previous)
    satnogs_slice_t sn_queue[2];
    int sn_queued;
    // Walking back from the recent hours while nothing heard is listed:
    // how far, and the next hour to consider
    int sn_walk_max;
    time_t sn_walk_hour;
    char sn_msg[256];

    mp_orbit_t orbit;
    char tle_path[1024];

    // The TrueType font for the review picture ("": the first one found)
    char font[1024];

    // What mp_open found worth saying about the file it read
    char open_note[256];
} mp_app_t;

void mp_init(mp_app_t *a);
void mp_free(mp_app_t *a);

// Rebuild rows, lines, findings and spans from the plan (after any edit).
void mp_recompute(mp_app_t *a);

// Re-read the packet database and the SatNOGS caches.
void mp_status_reload(mp_app_t *a);

// The quick SatNOGS refresh: list the current and previous UTC hours if
// they are stale (or forced) and the request budget allows, one at a time
// in the background; then, while nothing with frames has been found, the
// hours before them, back to max_hours. mp_satnogs_poll returns 1 when a
// listing has finished.
void mp_satnogs_refresh(mp_app_t *a, int forced, int max_hours);
int mp_satnogs_poll(mp_app_t *a);

// Start working out the orbit for [t0, t1]; mp_orbit_poll returns 1 the
// first time it is called after the worker has finished.
int mp_orbit_start(mp_app_t *a, long long t0_ms, long long t1_ms);
int mp_orbit_poll(mp_app_t *a);
void mp_orbit_wait(mp_app_t *a);

// Candidate windows for an mpi_run activity's target after the uplink
// LOS, best first in time. Returns how many (at most max).
int mp_candidates(const mp_app_t *a, const plan_activity_t *act, mp_candidate_t *out, int max);

// Set an mpi_run's start and stop from a candidate (with its margin) and
// record what it was snapped to.
int mp_snap(mp_app_t *a, int act_index, const mp_candidate_t *c, char *err, size_t errn);

// Set the uplink pass.
void mp_set_uplink(mp_app_t *a, const mp_pass_t *p);
// Whether p is the plan's uplink pass (mp_set_uplink rounds to seconds).
int mp_is_uplink(const mp_app_t *a, const mp_pass_t *p);

// The next pass at or after t whose peak is at least min_el, or NULL.
const mp_pass_t *mp_next_pass(const mp_app_t *a, long long t, double min_el);

// Why an agenda's commands must be held (written behind '#! ' so none is
// sent), into why, and which reason: the plan does not build, the checks
// report errors (unless allow_errors), or a brick-risk command (unless
// allow_dangers). MP_HOLD_NONE and an empty why when they may be sent.
enum { MP_HOLD_NONE, MP_HOLD_BUILD, MP_HOLD_ERRORS, MP_HOLD_DANGERS };
int mp_hold_reason(const mp_app_t *a, int allow_errors, int allow_dangers, char *why, size_t n);

// The agenda file as it is saved (see plan_io.h): the plan in '#:' lines,
// the team's table and the commands, held when hold is a reason.
int mp_agenda_text(const mp_app_t *a, const char *hold, plan_text_t *out);

// Save the agenda to path and, when nothing is held, the team CSV beside
// it (an older CSV there is removed when the commands are held). Returns
// 0, or -1 with err set.
int mp_write_agenda(mp_app_t *a, const char *path, const char *hold, char *err, size_t errn);

// Read the plan from an agenda (or an older .plan file) and take path as
// the plan's file. note says when the agenda's commands are not the ones
// its plan writes. Returns 0, or -1 with err set.
int mp_open(mp_app_t *a, const char *path, char *err, size_t errn, char *note, size_t nn);

// The plan as a picture to post for review (see plan_summary.h), drawn
// into path with a->font or the first monospace font found. Where it goes
// by default: <agenda name>_summary.png in the data root's Agendas folder,
// which is made if missing. Both return 0, or -1 with err set.
int mp_summary(mp_app_t *a, const char *path, char *err, size_t errn);
int mp_summary_path(const mp_app_t *a, char *path, size_t pn, char *err, size_t errn);

// Put a PNG on the clipboard: macOS's through osascript, or Wayland's
// (wl-copy) or X11's (xclip) when this session has a display. 0, or -1
// with why set (over SSH there is no clipboard to reach).
int mp_clipboard_png(const char *path, char *why, size_t wn);

#endif // MISSION_PLANNER_DATA_H
