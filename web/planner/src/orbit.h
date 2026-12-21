#ifndef ORBIT_H
#define ORBIT_H

#include "structs.h"

// FrontierSat's elements from a TLE file's text (the newest set for its
// catalog number), and the passes over RAO for the week ahead. Returns 0,
// or -1 with orbit.err set.
int orbit_load_tle(State *state, const char *text, long long now);
// The week around t (ORBIT_NEAR_MS) from the set in text whose epoch is
// nearest t, to look back at an old agenda: orbit.home is 0 until
// orbit_load_tle loads this week again
int orbit_load_near(State *state, const char *text, long long t);
// Scan the next slice for the magnetic regions and the Earth's shadow.
// Returns 1 when it added anything, 0 when the scan is complete.
int orbit_step(State *state);

long long jd_to_ms(double jd);
double ms_to_jd(long long ms);
const Pass *orbit_next_pass(State *state, long long t, double min_el);
int orbit_pass_at(State *state, long long aos_ms);

// What lies under a moment: the crossing, the stretch of umbra, the pass
// over RAO (indices into the orbit's lists), or -1; and the deepest
// shadow (SHADOW_*)
int orbit_xing_at(const Orbit *o, long long t);
int orbit_umbra_at(const Orbit *o, long long t);
int orbit_pass_during(const Orbit *o, long long t);
int orbit_shadow_at(const Orbit *o, long long t);

// An MPI run's candidate windows after the uplink LOS, as mission_planner's
// snap lists them. Returns how many (at most max).
int orbit_candidates(State *state, const plan_activity_t *act, Candidate *out, int max);
// "aurora N 2026-11-28T06:51:23Z 2026-11-28T06:54:10Z" or "umbra ..."
void orbit_candidate_text(State *state, const Candidate *c, char *out, int n);

#endif // ORBIT_H
