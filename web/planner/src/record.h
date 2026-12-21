#ifndef RECORD_H
#define RECORD_H

#include <stddef.h>

#include "structs.h"

// The operations record: what rao sent, from the agendas in its pass
// folders (record.sh writes them into record.txt beside the page). Only
// the local server has it; elsewhere the board shows the plan alone.

// Look for the record and the old element sets every RECORD_FETCH_S
void record_tick(State *state);
// The browser has fetched record.txt (kind 1) or tles.txt (kind 2) into path
void record_loaded(State *state, int kind, const char *path);
// The record's command (an index into record.cmds) whose line is s[0..n),
// or -1
int record_find(const State *state, const char *s, size_t n);
// Show time t on the timeline and the globe: an old week's orbit from the
// element set nearest it, or this week's again
void record_goto(State *state, long long t);
// Back to this week's orbit from the newest elements, if an old week is
// loaded
void record_home(State *state);

#endif
