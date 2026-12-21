/*

    Simple Satellite Operations  plan_status.h

    The spacecraft as the ground last heard it, for the mission planner:
    when it was last heard (by this station, by SatNOGS stations whose
    audio was decoded here, and in the SatNOGS network's own listings),
    the newest basic and extended beacons, and a digest of the last 24
    hours -- packets by type and source, passes, telecommands sent,
    reboots, and the minimum, maximum, last value and hourly means of the
    housekeeping that matters when planning.

    It reads the packet database (packet_db.c's schema) and the SatNOGS
    hour caches (satnogs_cache.h); it writes nothing.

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

#ifndef PLAN_STATUS_H
#define PLAN_STATUS_H

#include "plan_export.h"
#include "plan_sim.h"

#include <stddef.h>
#include <stdint.h>

#define STATUS_SERIES   10
#define STATUS_BINS     24
#define STATUS_REBOOTS  8
#define STATUS_ORBITS   200
#define STATUS_WINDOW_MS (24LL * 3600 * 1000)

// Where a packet came from: this station (capture_origin 'cts_ground', or
// none for live decodes), or SatNOGS audio decoded here ('satnogs').
enum { ORIGIN_GROUND, ORIGIN_SATNOGS, ORIGIN_N };
enum { PT_BASIC, PT_EXT, PT_LOG, PT_RESP, PT_BULK, PT_OTHER, PT_N };

typedef struct {
    const char *key, *label, *unit;
    int n;
    double min, max, sum, last;
    // Hourly means across the window, oldest first; bin_n[i] == 0: none
    double bin[STATUS_BINS];
    int bin_n[STATUS_BINS];
} status_series_t;

typedef struct {
    // When it came back up (the first beacon's time less its uptime)
    long long boot_ms;
    int reason;
    // How long it had been up before
    double up_before_h;
} status_reboot_t;

// An ADCS orbit this station sent: when, and adcs_set_sgp4_orbit_params'
// arguments
typedef struct {
    long long ms;
    char args[160];
} status_orbit_t;

typedef struct {
    long long now_ms;

    // ---- packet database
    int db_ok;
    char db_err[256];
    long long last_packet_ms[ORIGIN_N];
    long long last_beacon_ms[ORIGIN_N];
    int counts[PT_N][ORIGIN_N];
    int passes[ORIGIN_N];
    int sent_24h;
    long long last_sent_ms;

    int have_basic, basic_origin;
    long long basic_ms;
    uint8_t basic[256];
    size_t basic_len;
    int have_ext, ext_origin;
    long long ext_ms;
    uint8_t ext[256];
    size_t ext_len;

    status_series_t series[STATUS_SERIES];
    int n_series;
    status_reboot_t reboots[STATUS_REBOOTS];
    int n_reboots;

    // The newest ADCS orbits this station sent, copies and all, newest first
    status_orbit_t orbits[STATUS_ORBITS];
    int n_orbits;

    // ---- SatNOGS hour caches
    int sn_hours_listed;
    long long sn_newest_listing_ms;
    int sn_obs_24h, sn_heard_24h;
    long long sn_last_start_ms, sn_last_end_ms;
    char sn_last_station[64];
    int sn_last_frames;
    long sn_last_id;
} plan_status_t;

void plan_status_init(plan_status_t *s, long long now_ms);

// Read the packet database. Returns 0, or -1 with db_err set (also when
// built without SQLite).
int plan_status_load_db(plan_status_t *s, const char *db_path);

// Read the hour caches for the 24 hours before now.
void plan_status_load_satnogs(plan_status_t *s, const char *archive, long norad);

// What the latest beacons say for the agenda walk and the queue check:
// the MPI's power from the EPS channel bits, the ADCS control mode, the
// extended beacon running, all only when the beacon is recent; and the
// telecommands queued on board (-1 when no beacon in the last 6 hours).
void plan_status_sim_init(const plan_status_t *s, plan_sim_init_t *init, int *pending);

// The newest ADCS orbit this station sent before before_ms, into the plan's
// last_orbit and last_orbit_ms (both cleared when there is none).
void plan_status_last_orbit(const plan_status_t *s, long long before_ms, plan_t *p);

// The newest time anything was heard, from any source (0: never).
long long plan_status_last_heard(const plan_status_t *s);

// A plain-text report, for --status and for tests.
int plan_status_report(const plan_status_t *s, plan_text_t *out);

#endif // PLAN_STATUS_H
