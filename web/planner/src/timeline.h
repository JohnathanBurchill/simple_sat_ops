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
// Snap the selected MPI run to a crossing (HIT_XING) or a stretch of
// umbra (HIT_SHADOW), by its index in the orbit's lists
void timeline_snap_selected(State *state, HitKind hit, int index);
// A short label for an activity: "MPI aurora N", "Beacon on"
void timeline_act_label(const plan_activity_t *a, char *out, int n);

// A tooltip: up to TIP_LINES lines, the first one bold, wrapped to fit
typedef struct
{
    char line[TIP_LINES][200];
    Clay_Color color[TIP_LINES];
    int n;
} Tip;

void tip_add(Tip *t, Clay_Color c, const char *fmt, const char *a);
// Beside the pointer at (px, py), kept on the page
void tip_draw(State *state, float px, float py, Tip *t);
// An activity's times for its tooltip: the window it sets (From to To)
// when it has one, else its first time; then the commands it sends, first
// to last
void timeline_act_times(State *state, Tip *t, int act);

#endif // TIMELINE_H
