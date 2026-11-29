#ifndef TIMELINE_H
#define TIMELINE_H

#include "structs.h"

// Ease the view towards [t0, t1]
void timeline_goto(State *state, double t0, double t1);
// The plan's activities and its uplink pass, with a margin
void timeline_fit_plan(State *state);
// Pointer, wheel and drags, against last frame's layout
void timeline_input(State *state);
// Called from the Clay custom element
void timeline_draw(State *state, Clay_BoundingBox box);
// Tooltip and drag ghosts, over everything else
void timeline_draw_overlay(State *state);
// Add an activity of PLAN_KINDS[kind] at the time the right-click menu
// was opened at; an MPI run opened on a crossing or the umbra snaps to it
void timeline_add_from_menu(State *state, int kind);

#endif // TIMELINE_H
