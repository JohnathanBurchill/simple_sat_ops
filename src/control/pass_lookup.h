/*

   Simple Satellite Operations  control/pass_lookup.h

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

// Which TLE a pass is tracked with and which folder it records into.
// simple_sat_ops --control and the pass_folder tool both go through these,
// so a folder that pass_folder makes ahead of a pass is the one
// simple_sat_ops later finds and records into.

#ifndef CONTROL_PASS_LOOKUP_H
#define CONTROL_PASS_LOOKUP_H

#include <stddef.h>
#include <time.h>

#ifdef __cplusplus
extern "C" {
#endif

// A restart near a pass shifts the predicted AOS by a minute or two, so an
// existing HHMMLT folder this many minutes either side of it is the same
// pass.
#define PASS_FOLDER_REUSE_MINUTES 10

// Recursively scan `dir` for *.tle files; return the newest-mtime path via
// out_path. Returns 0 on success, -1 if dir is unreadable or empty of TLEs.
int find_newest_tle_recursive(const char *dir, char *out_path, size_t out_cap,
                              time_t *best_mtime);

// Read the satellite name (line 0) from a 3-line TLE file into `out`.
// Returns 0 on success, -1 on read failure.
int read_tle_name(const char *tle_path, char *out, size_t out_cap);

// The folder for the pass whose AOS is `aos_jul` (a Julian date):
// <Operations>/<yyyymmdd>/<hhmm>LT in local time, or an existing HHMMLT
// folder in that day's directory within PASS_FOLDER_REUSE_MINUTES of the
// AOS (the nearest one). Returns 1 when it found an existing folder, 0 when
// `out` names one not made yet, -1 if the path doesn't fit in `out`.
int pass_folder_path(double aos_jul, char *out, size_t out_cap);

// Copy the TLE file at `tle_path` into `folder` under its own file name, so
// the pass keeps the exact elements it was tracked with. `dst` gets the
// copy's path. Returns 0 on success, -1 on any failure (errno set).
int pin_tle(const char *folder, const char *tle_path, char *dst, size_t dst_cap);

#ifdef __cplusplus
}
#endif

#endif // CONTROL_PASS_LOOKUP_H
