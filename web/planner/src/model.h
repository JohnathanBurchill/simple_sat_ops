#ifndef MODEL_H
#define MODEL_H

#include "structs.h"

long long now_ms(void);

void model_init(State *state);
// A plan with the pass preamble, its uplink the next good pass
void model_new_plan(State *state);
// Replace the plan with the one in an agenda's '#:' lines (or an older
// .plan file). Returns 0 or -1.
int model_load_text(State *state, const char *text, const char *name, char *err, int errn);
// Rows, agenda lines, findings, on-board spans, texts and extents, after
// any change to the plan (as mission_planner's mp_recompute)
void model_recompute(State *state);

void model_set_uplink(State *state, const Pass *p);
// Append an activity of PLAN_KINDS[kind] with its times moved so that its
// first one falls at t (0 leaves them at the kind's own, after the uplink
// pass). Returns its index, or -1 with err set.
int model_add_activity(State *state, int kind, long long t, char *err, int errn);
void model_delete_activity(State *state, int act);
int model_duplicate_activity(State *state, int act);
// Move every time of an activity by delta from the values in orig (its
// fields when a drag began), keeping each one relative to the uplink
// pass when it was.
void model_shift_activity(State *state, int act, char orig[PLAN_MAX_FIELDS][PLAN_VAL_MAX], long long delta_ms);
int model_snap(State *state, int act, const Candidate *c, char *err, int errn);
// The window an activity sets itself, its first time to a later end time
// (From to To, or At to End), Unix ms. Returns 1, or 0 when it sets no end.
int model_act_window(const State *state, int act, long long *from, long long *to);
// When the activity starts: its first time, else its first command; 0
// when it has neither
long long model_act_start(const State *state, int act);
int model_set_field(State *state, int act, int field, const char *value, char *err, int errn);

// The kind's place in PLAN_KINDS, its colour and its timeline lane
int kind_index(const plan_kind_t *k);
Clay_Color kind_color(int kind);
int kind_lane(int kind);
const char *kind_short(int kind);

// Times. Local time is the team's: America/Edmonton, which stays at
// UTC-6 from 2026-11-01.
int local_offset_s(long long ms);
// Days since 1970-01-01 of a civil date
long long days_from_civil(int y, int m, int d);
void fmt_utc(long long ms, const char *fmt, char *out, int n);
void fmt_local(long long ms, const char *fmt, char *out, int n);
void fmt_dur(double s, char *out, int n);
// "los+12m30s", "aos-2m", "los"
void fmt_relative(const char *base, long long off_ms, char *out, int n);

#endif // MODEL_H
