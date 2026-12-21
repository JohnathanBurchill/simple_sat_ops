#ifndef BOARD_H
#define BOARD_H

#include "structs.h"
#include "timeline.h"

// The departures board: the agenda as an airport shows its flights, one
// row per command in the order they run (each @tssent once, however many
// copies the agenda sends), the time in split-flap tiles. What has run
// sits above the line for now, what is coming below it; the board keeps
// now in sight until it is scrolled by hand.

// Pointer and wheel, against last frame's drawing
void board_input(State *state);
// Called from the Clay custom element
void board_draw(State *state, Clay_BoundingBox box);
// The tooltip of the row under the pointer, over everything else
void board_draw_overlay(State *state);
// Open or close it; opening brings now into sight
void board_open(State *state, int open);
// Bring now into sight and keep it there
void board_follow_now(State *state);
// Scroll to the first command of the next uplink pass (dir 1), or back to
// the start of this pass, or the one before when already there (dir -1)
void board_step_pass(State *state, int dir);
// Whether the board can scroll that way at all
int board_can_step(const State *state, int dir);
// A command's tooltip, for the board and the globe alike: what it is,
// when it runs and is sent, what built it and where the satellite is
void board_cmd_tip(State *state, Tip *t, int cmd);
// "exec_blob_from_fs" from the command a Cmd stands for
void board_cmd_name(const State *state, int cmd, char *out, int n);

#endif // BOARD_H
