#ifndef ORBIT3D_H
#define ORBIT3D_H

#include "structs.h"

// The 3D orbit view: the Earth, fixed, with FrontierSat's track at its
// height over it for the timeline's window (at least an orbit of it).
// Right-click the track to add an activity there, at the time picked
// rounded to the chosen snap; shift-drag an activity's marker to move it
// along the track; drag to turn the globe, scroll to zoom where the
// pointer is, scroll sideways (or with shift) to move along the orbit.

// Pointer, wheel and drags, against last frame's drawing
void orbit3d_input(State *state);
// Called from the Clay custom element
void orbit3d_draw(State *state, Clay_BoundingBox box);
// The pointer's mark on the track and its tooltip, over everything else
void orbit3d_draw_overlay(State *state);
// Turn the globe about its axis so the Sun, as it stands at the view's
// time (now, when that is on the track shown, else the track's middle),
// is at the left
void orbit3d_sun_left(State *state);
// Turn the globe to put the satellite, where it is now, in the middle
void orbit3d_face_now(State *state);
// Keep the Earth's axis upright in the plane of the screen (or let it go)
void orbit3d_set_axis_lock(State *state, int on);
// The stretch shown moved an orbit earlier (dir < 0) or later
void orbit3d_step(State *state, int dir);
// How many orbits the stretch shown covers, rounded, at least 1; and that
// set to n (1 to O3_MAX_ORBITS), counting on from where it starts
int orbit3d_orbits(const State *state);
void orbit3d_set_orbits(State *state, int n);
// The orbital period from the TLE's mean motion, ms; 0 before one loads
long long orbit3d_period_ms(const State *state);
// "30 s", "1/2 orbit", "day", as the snap buttons show them
const char *orbit3d_snap_label(SnapStep s);

#endif // ORBIT3D_H
