/*

    Simple Satellite Operations  plan_sim.h

    Walk an agenda in the order the satellite will run it -- @tsexec=0
    first, then by time, a repeated @tssent run once -- keeping track of
    each subsystem: the GNSS and MPI power channels, the MPI's recording,
    the GNSS ring blob and firehose recording, the extended beacon, the
    ADCS control mode, commanded angles and SD logging, the camera's
    set-up, and the files being written and downlinked. What it finds is
    reported as findings; what it tracks becomes spans for the planner's
    timeline.

    It knows only what the agenda and the last beacon say: a state no
    command has set is unknown, and a finding that depends on it says so.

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

#ifndef PLAN_SIM_H
#define PLAN_SIM_H

#include "plan.h"
#include "plan_check.h"

typedef enum { LANE_MPI, LANE_GNSS, LANE_ADCS, LANE_CAM, LANE_BEACON, LANE_DL, LANE_COUNT } plan_lane_t;

typedef struct {
    plan_lane_t lane;
    long long t0, t1;
    char label[24];
    int act;
} plan_span_t;

typedef struct {
    plan_span_t *v;
    int n, cap;
} plan_spans_t;

// What is known before the agenda runs; -1 for unknown.
typedef struct {
    int gnss_power, mpi_power;
    int ring, ext_beacon;
    int adcs_control;
} plan_sim_init_t;

void plan_sim_init_unknown(plan_sim_init_t *s);
void plan_spans_free(plan_spans_t *s);

// Append findings and spans; spans still open at the end are closed at
// end_ms (or an hour after the last entry when end_ms is 0).
int plan_simulate(const plan_t *p, const plan_rows_t *rows, const plan_entries_t *e,
                  const plan_sim_init_t *init, long long end_ms,
                  plan_findings_t *f, plan_spans_t *spans);

#endif // PLAN_SIM_H
