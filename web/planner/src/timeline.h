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
// A palette card is being dragged
void timeline_begin_palette_drag(State *state, int kind);
// Add the dragged module where it was let go, if that is on the timeline
void timeline_drop_palette(State *state, float x, float y);

#endif // TIMELINE_H
