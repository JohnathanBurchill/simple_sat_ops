/*

    Simple Satellite Operations  utils/beacon_attitude.h

    Which way the satellite was facing at a given moment, out of the
    extended beacons and the ADCS's SD-card logs in the packet database.

    The extended-beacon blob downlinks the ADCS's estimated attitude
    angles every half minute or so while it is running, and the ADCS
    fills those angles in four of its eight estimation modes. But a
    beacon is only heard while the satellite is over a ground station,
    and the MPI is run where none can hear it. The SD-card log fills
    that in: the ADCS records the angles on board at a fixed period
    (when the team asks for that frame), and the log comes down later as
    an ADCS/log_XXXX.TLM file, put back together here from its bulk_file
    packets (see adcs_sdlog.h). Either way the record is a scatter of
    moments rather than a continuous history: this loads every one that
    carries a usable attitude, and answers "what was the nearest one to
    this moment, how far away was it, and which kind was it".

    Used by the two raylib viewers to draw the pointing direction over
    the globe -- frontiersat_camera_viewer for the moment a picture was
    taken, mpi_viewer for wherever the playback head is in a recording.

    Timekeeping: a beacon's moment is its ground reception time
    (packet.ts_received), not the satellite's own clock. The beacon
    carries that clock too, but it runs off the EPS real-time clock and
    drifts -- tens of seconds at a time have been seen -- whereas the
    ground clock is good to well under a second. The exception is a
    stored beacon that blob v5 and later send back as history, hours
    after it was made: its moment is the satellite's clock, and it is
    dropped when the same beacon was also heard live. A log record's moment
    is the ADCS's own clock, because nothing on the ground saw it. The
    team sets that clock from the OBC's (adcs_synchronize_unix_time, most
    days since 2026-10-17), and the OBC's is what the MPI's and the
    camera's times are kept on anyway.

    Copyright (C) 2026  Johnathan K Burchill

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.

*/

#ifndef BEACON_ATTITUDE_H
#define BEACON_ATTITUDE_H

#include "sat_globe.h"

// How far from a moment a beacon may sit and still be taken to say
// where the satellite was looking. The satellite turns at a few tenths
// of a degree a second at most in the modes that estimate an attitude,
// so two minutes is a handful of degrees -- worth showing, and the
// caption says how old the beacon was whenever it is not close.
#define BEACON_ATTITUDE_MAX_AGE_S 120.0

// Read every extended beacon and SD-card log record with a usable
// attitude out of the packet database, ordered in time. Returns how many
// were found, or -1 if the database could not be read. Calling it again
// reloads, which is what a viewer's reload key should do.
//
// With a cache name, the attitudes from more than a week ago come out of
// that cache (viewer_cache.h) and only the packets of the last week or so,
// and those added since the cache was written, are read from the
// database; rebuild reads everything from the database and writes the
// cache afresh. Each viewer passes a name of its own, the cache being
// tied to the binary that wrote it. NULL reads everything, every time.
int beacon_attitude_load(const char *db_path, const char *cache_name, int rebuild);

// The attitude nearest unix_ms, if one lies within max_age_s of it.
// Fills *out and returns 1; returns 0 and zeroes *out when there is
// none, which is the case a viewer draws as no pointing direction at
// all.
int beacon_attitude_nearest(double unix_ms, double max_age_s,
                            globe_attitude_t *out);

// Records at most this far apart are taken to be one steady turn, and the
// moments between them are interpolated -- the same two minutes the plots
// join records with a line across.
#define BEACON_ATTITUDE_INTERP_GAP_S 120.0

// As beacon_attitude_nearest, but between two records no more than
// BEACON_ATTITUDE_INTERP_GAP_S apart the attitude is the spherical
// interpolation of the two (attitude_slerp_rpy) at the moment, and interp is
// set. age_s and from_log are still the nearer record's. This is what turns
// a 10 s ADCS log into a smooth turn rather than a step every 10 s.
int beacon_attitude_at(double unix_ms, double max_age_s, globe_attitude_t *out);

// Every attitude from t0_ms to t1_ms, both ends included, in time order,
// for a viewer that plots them against time. The first max of them go into
// ts_ms[] (unix ms) and out[] (age_s zero); pass max 0 and NULLs to count
// them. Returns how many the span holds, which may be more than max.
int beacon_attitude_span(double t0_ms, double t1_ms, int max,
                         double *ts_ms, globe_attitude_t *out);

// How many attitudes are loaded, for a viewer that wants to say so.
int beacon_attitude_count(void);

void beacon_attitude_free(void);

#endif // BEACON_ATTITUDE_H
