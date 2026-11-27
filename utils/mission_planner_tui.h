/*

    Simple Satellite Operations  utils/mission_planner_tui.h

    mission_planner's curses screens: Status, Plan (the timeline, the
    activities and their fields), Agenda and Findings.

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

#ifndef MISSION_PLANNER_TUI_H
#define MISSION_PLANNER_TUI_H

#include "mission_planner_data.h"

// Run the screens until the operator quits. Returns the exit status.
int mp_tui_run(mp_app_t *a, int offline);

#endif // MISSION_PLANNER_TUI_H
