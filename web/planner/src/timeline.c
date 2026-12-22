#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "raylib.h"

#include "gfx.h"
#include "model.h"
#include "orbit.h"
#include "timeline.h"
#include "ui.h"

#define MIN_SPAN_MS (2.0 * 60 * 1000)
#define DOUBLE_CLICK_S 0.35

static const char *const LANE_NAMES[LANE_TOTAL] = {
    "RAO passes", "Sunlight", "Regions N", "Regions S",
    "Preamble", "Beacon", "ADCS", "MPI", "GNSS", "Camera", "Downlink", "Telecommand",
};

static float plot_x0(const Timeline *tl)
{
    return tl->box.x + LANE_LABEL_W;
}

static float plot_w(const Timeline *tl)
{
    float w = tl->box.width - LANE_LABEL_W - 12;
    return w > 1 ? w : 1;
}

static float t_to_x(const Timeline *tl, double t)
{
    return plot_x0(tl) + (float) ((t - tl->t0) / (tl->t1 - tl->t0)) * plot_w(tl);
}

static double x_to_t(const Timeline *tl, float x)
{
    return tl->t0 + (double) ((x - plot_x0(tl)) / plot_w(tl)) * (tl->t1 - tl->t0);
}

// The overview strip spans the whole computed window
static float ov_t_to_x(State *state, double t)
{
    Orbit *o = &state->orbit;
    Timeline *tl = &state->tl;
    double span = (double) (o->t1_ms - o->t0_ms);
    if (span <= 0) return plot_x0(tl);
    return plot_x0(tl) + (float) ((t - (double) o->t0_ms) / span) * plot_w(tl);
}

static double ov_x_to_t(State *state, float x)
{
    Orbit *o = &state->orbit;
    Timeline *tl = &state->tl;
    return (double) o->t0_ms + (double) ((x - plot_x0(tl)) / plot_w(tl)) * (double) (o->t1_ms - o->t0_ms);
}

// Drags snap to a grid that suits the zoom
static long long grid_ms(const Timeline *tl)
{
    double span = tl->t1 - tl->t0;
    if (span < 30.0 * 60000) return 5000;
    if (span < 3.0 * 3600000) return 10000;
    if (span < 12.0 * 3600000) return 30000;
    return 60000;
}

static long long snap_to_grid(const Timeline *tl, long long v)
{
    long long g = grid_ms(tl);
    return (long long) llround((double) v / (double) g) * g;
}

static void clamp_goal(State *state)
{
    Timeline *tl = &state->tl;
    Orbit *o = &state->orbit;
    double lo = o->loaded == 1 ? (double) o->t0_ms : now_ms() - 86400000.0;
    double hi = o->loaded == 1 ? (double) o->t1_ms : now_ms() + 7 * 86400000.0;
    double span = tl->goal_t1 - tl->goal_t0;
    if (span < MIN_SPAN_MS) {
        double c = 0.5 * (tl->goal_t0 + tl->goal_t1);
        tl->goal_t0 = c - MIN_SPAN_MS / 2;
        tl->goal_t1 = c + MIN_SPAN_MS / 2;
        span = MIN_SPAN_MS;
    }
    if (span > hi - lo) {
        tl->goal_t0 = lo;
        tl->goal_t1 = hi;
        return;
    }
    if (tl->goal_t0 < lo) {
        tl->goal_t1 += lo - tl->goal_t0;
        tl->goal_t0 = lo;
    }
    if (tl->goal_t1 > hi) {
        tl->goal_t0 -= tl->goal_t1 - hi;
        tl->goal_t1 = hi;
    }
}

void timeline_goto(State *state, double t0, double t1)
{
    Timeline *tl = &state->tl;
    tl->goal_t0 = t0;
    tl->goal_t1 = t1;
    clamp_goal(state);
    if (!tl->inited) {
        tl->t0 = tl->goal_t0;
        tl->t1 = tl->goal_t1;
        tl->inited = 1;
    }
}

void timeline_fit_plan(State *state)
{
    PlanModel *m = &state->model;
    double a = 0, b = 0;
    int any = 0;
    if (m->plan.aos_ms) {
        a = (double) m->plan.aos_ms;
        b = (double) m->plan.los_ms;
        any = 1;
    }
    for (int i = 0; i < m->plan.n_act && m->ext; i++) {
        if (!m->ext[i].valid) continue;
        if (!any || m->ext[i].t0 < a) a = (double) m->ext[i].t0;
        if (!any || m->ext[i].t1 > b) b = (double) m->ext[i].t1;
        any = 1;
    }
    if (!any) {
        a = (double) now_ms();
        b = a + 6 * 3600000.0;
    }
    double pad = (b - a) * 0.12 + 10 * 60000.0;
    timeline_goto(state, a - pad, b + pad);
}

// ---- lanes and hit testing ---------------------------------------------------------

// An activity's lane: its kind's, or the simple view's one lane for all
static int act_lane(const State *state, int kind)
{
    return state->ui.simple ? LANE_K_PREAMBLE : kind_lane(kind);
}

// The simple view has one lane for the plan, the first; the rest have no
// height there
static void layout_lanes(Timeline *tl, int simple)
{
    static const float orbit_h[4] = { 34, 18, 24, 24 };
    float y = OVERVIEW_H + AXIS_H;
    for (int i = 0; i < 4; i++) {
        tl->lane_y[i] = y;
        tl->lane_h[i] = orbit_h[i];
        y += orbit_h[i];
    }
    y += 6;
    int n = simple ? 1 : LANE_TOTAL - 4;
    float avail = tl->box.height - y - 6;
    float h = avail / (float) n;
    if (h < 22) h = 22;
    if (h > 46 && !simple) h = 46;
    for (int i = 4; i < LANE_TOTAL; i++) {
        tl->lane_y[i] = y;
        tl->lane_h[i] = i < 4 + n ? h : 0;
        y += tl->lane_h[i];
    }
    tl->lanes_top = OVERVIEW_H + AXIS_H;
    tl->lanes_bottom = y;
}

static int lane_at(const Timeline *tl, float y)
{
    float ry = y - tl->box.y;
    for (int i = 0; i < LANE_TOTAL; i++)
        if (ry >= tl->lane_y[i] && ry < tl->lane_y[i] + tl->lane_h[i]) return i;
    return -1;
}

static int in_plot(const Timeline *tl, float x, float y)
{
    return x >= plot_x0(tl) && x <= plot_x0(tl) + plot_w(tl) && y >= tl->box.y + tl->lanes_top && y <= tl->box.y + tl->lanes_bottom;
}

static int in_box(const Timeline *tl, float x, float y)
{
    return x >= tl->box.x && x <= tl->box.x + tl->box.width && y >= tl->box.y && y <= tl->box.y + tl->box.height;
}

static int in_overview(const Timeline *tl, float x, float y)
{
    return x >= plot_x0(tl) && x <= plot_x0(tl) + plot_w(tl) && y >= tl->box.y && y < tl->box.y + OVERVIEW_H;
}

// A finding's marker: in its activity's lane, at its time
static int finding_marker(State *state, int i, float *mx, float *my)
{
    Timeline *tl = &state->tl;
    const plan_finding_t *f = &state->model.findings.v[i];
    if (f->t_ms == 0 || f->sev < SEV_WARN) return 0;
    int lane = act_lane(state, LANE_K_RAW - LANE_K_PREAMBLE);
    if (f->act >= 0 && f->act < state->model.plan.n_act) lane = act_lane(state, kind_index(state->model.plan.act[f->act].kind));
    *mx = t_to_x(tl, (double) f->t_ms);
    *my = tl->box.y + tl->lane_y[lane] + 6;
    return 1;
}

static HitKind hit_test(State *state, float x, float y, int *index)
{
    Timeline *tl = &state->tl;
    Orbit *o = &state->orbit;
    PlanModel *m = &state->model;
    *index = -1;
    if (!in_plot(tl, x, y)) return HIT_NONE;
    // Finding markers sit on top
    for (int i = 0; i < m->findings.n; i++) {
        float mx, my;
        if (!finding_marker(state, i, &mx, &my)) continue;
        if (fabsf(x - mx) <= 6 && fabsf(y - my) <= 6) {
            *index = i;
            return HIT_FINDING;
        }
    }
    int lane = lane_at(tl, y);
    double t = x_to_t(tl, x);
    double slop = (tl->t1 - tl->t0) / plot_w(tl) * 4.0;
    if (lane == LANE_PASSES) {
        for (int i = 0; i < o->n_passes; i++)
            if (t >= (double) o->passes[i].aos_ms - slop && t <= (double) o->passes[i].los_ms + slop) {
                *index = i;
                return HIT_PASS;
            }
    } else if (lane == LANE_SUN) {
        // Umbra first: it lies inside its penumbra
        for (int pass = 0; pass < 2; pass++)
            for (int i = 0; i < o->n_shadow; i++) {
                if ((pass == 0) != (o->shadow[i].shadow == SHADOW_UMBRA)) continue;
                if (t >= (double) jd_to_ms(o->shadow[i].jd0) && t <= (double) jd_to_ms(o->shadow[i].jd1)) {
                    *index = i;
                    return HIT_SHADOW;
                }
            }
    } else if (lane == LANE_REGIONS_N || lane == LANE_REGIONS_S) {
        int hemi = lane == LANE_REGIONS_N ? 1 : -1;
        for (int i = 0; i < o->n_xing; i++) {
            if (o->xing[i].hemi != hemi) continue;
            if (t >= (double) jd_to_ms(o->xing[i].jd0) - slop && t <= (double) jd_to_ms(o->xing[i].jd1) + slop) {
                *index = i;
                return HIT_XING;
            }
        }
    } else if (lane >= LANE_K_PREAMBLE && tl->act_rect) {
        // The selected one first, then the topmost (last drawn)
        int sel = state->ui.selected_act;
        if (sel >= 0 && sel < m->plan.n_act && sel < tl->act_rect_cap) {
            Rectangle r = tl->act_rect[sel];
            if (r.width > 0 && CheckCollisionPointRec((Vector2) { x, y }, r)) {
                *index = sel;
                return HIT_ACT;
            }
        }
        for (int i = m->plan.n_act - 1; i >= 0; i--) {
            if (i >= tl->act_rect_cap) continue;
            Rectangle r = tl->act_rect[i];
            if (r.width > 0 && CheckCollisionPointRec((Vector2) { x, y }, r)) {
                *index = i;
                return HIT_ACT;
            }
        }
    }
    return HIT_NONE;
}

// ---- input ----------------------------------------------------------------------------

static void select_activity(State *state, int act)
{
    ui_select(state, act, -1);
}

// The MPI run selected, snapped to a crossing or umbra span that was clicked
void timeline_snap_selected(State *state, HitKind hit, int index)
{
    int act = state->ui.selected_act;
    plan_t *p = &state->model.plan;
    if (act < 0 || act >= p->n_act || strcmp(p->act[act].kind->name, "mpi_run") != 0) return;
    Orbit *o = &state->orbit;
    Candidate c = { 0 };
    char err[200] = "";
    plan_activity_t *a = &p->act[act];
    if (hit == HIT_XING) {
        const region_crossing_t *x = &o->xing[index];
        static const char *const target[MAG_REGION_COUNT] = { "cusp", "aurora", "steve" };
        plan_set(a, "target", target[x->region], err, sizeof err);
        plan_set(a, "hemi", x->hemi > 0 ? "N" : "S", err, sizeof err);
        c.region = x->region;
        c.hemi = x->hemi;
        c.t0 = jd_to_ms(x->jd0);
        c.t1 = jd_to_ms(x->jd1);
    } else if (hit == HIT_SHADOW && o->shadow[index].shadow == SHADOW_UMBRA) {
        plan_set(a, "target", "umbra", err, sizeof err);
        c.region = -1;
        c.t0 = jd_to_ms(o->shadow[index].jd0);
        c.t1 = jd_to_ms(o->shadow[index].jd1);
    } else {
        return;
    }
    if (model_snap(state, act, &c, err, sizeof err) == 0) {
        char what[96];
        orbit_candidate_text(state, &c, what, sizeof what);
        ui_toast(state, COL_K_MPI, "MPI run snapped to %.80s", what);
    } else {
        ui_toast(state, COL_ERROR, "%s", err);
    }
}

static void click(State *state, HitKind hit, int index)
{
    Timeline *tl = &state->tl;
    int dbl = hit == tl->last_click_hit && index == tl->last_click_index && state->in.time_s - tl->last_click_s < DOUBLE_CLICK_S;
    tl->last_click_s = state->in.time_s;
    tl->last_click_hit = hit;
    tl->last_click_index = index;
    switch (hit) {
        case HIT_ACT:
            select_activity(state, index);
            break;
        case HIT_PASS:
            if (dbl) {
                model_set_uplink(state, &state->orbit.passes[index]);
                char t[32];
                fmt_local(state->orbit.passes[index].aos_ms, "%a %d %b %H:%M L", t, sizeof t);
                ui_toast(state, COL_UPLINK, "Uplink pass set: %s", t);
            }
            ui_select(state, -1, index);
            break;
        case HIT_XING:
        case HIT_SHADOW:
            timeline_snap_selected(state, hit, index);
            break;
        case HIT_FINDING: {
            const plan_finding_t *f = &state->model.findings.v[index];
            if (f->act >= 0) select_activity(state, f->act);
            state->ui.tab = TAB_FINDINGS;
            break;
        }
        default:
            ui_select(state, -1, -1);
            break;
    }
}

void timeline_add_from_menu(State *state, int kind)
{
    Ui *u = &state->ui;
    u->menu_open = 0;
    char err[200] = "";
    int i = model_add_activity(state, kind, u->menu_t, err, sizeof err);
    if (i < 0) {
        ui_toast(state, COL_ERROR, "%s", err);
        return;
    }
    select_activity(state, i);
    // An MPI run added on a crossing or the umbra goes straight to it
    if (strcmp(PLAN_KINDS[kind]->name, "mpi_run") == 0 && (u->menu_hit == HIT_XING || u->menu_hit == HIT_SHADOW))
        timeline_snap_selected(state, u->menu_hit, u->menu_index);
    else
        ui_toast(state, kind_color(kind), "Added %s", PLAN_KINDS[kind]->title);
}

void timeline_input(State *state)
{
    Timeline *tl = &state->tl;
    Input *in = &state->in;
    if (!tl->inited || tl->box.width <= 0) return;
    float dt = GetFrameTime();
    float k = 1.0f - expf(-dt * 16.0f);
    if (tl->drag != DRAG_PAN) {
        tl->t0 += (tl->goal_t0 - tl->t0) * k;
        tl->t1 += (tl->goal_t1 - tl->t1) * k;
    }
    int modal = state->ui.modal != MODAL_NONE;
    tl->hover = HIT_NONE;
    tl->hover_index = -1;
    tl->hover_x = -1;
    if (modal) {
        tl->drag = DRAG_NONE;
        state->ui.menu_open = 0;
        return;
    }
    // The 3D orbit view or the board has the timeline's place, and its own
    // input; the timeline only keeps easing to its window
    if (state->o3.open || state->board.open) {
        tl->drag = DRAG_NONE;
        return;
    }
    // A right click on the plot opens the menu of activities to add there
    // (another one moves it); while it is open, the timeline is still
    if (in->right_pressed && tl->drag == DRAG_NONE && in_plot(tl, in->right_x, in->right_y)) {
        Ui *u = &state->ui;
        u->menu_open = 1;
        u->menu_x = in->right_x;
        u->menu_y = in->right_y;
        u->menu_t = snap_to_grid(tl, (long long) x_to_t(tl, in->right_x));
        u->menu_hit = hit_test(state, in->right_x, in->right_y, &u->menu_index);
        // A pass high enough to uplink on, and not the uplink one already
        u->menu_pass = -1;
        if (u->menu_hit == HIT_PASS) {
            const Pass *p = &state->orbit.passes[u->menu_index];
            if (p->max_el >= MIN_UPLINK_EL && p->aos_ms / 1000 * 1000 != state->model.plan.aos_ms) u->menu_pass = u->menu_index;
        }
    }
    if (state->ui.menu_open) return;
    int inside = in_box(tl, in->x, in->y);
    if (inside || tl->drag != DRAG_NONE) {
        tl->hover = hit_test(state, in->x, in->y, &tl->hover_index);
        if (in_plot(tl, in->x, in->y) || tl->drag == DRAG_MOVE_ACT) tl->hover_x = in->x;
    }
    // Wheel: zoom about the pointer; sideways or with shift, pan. One
    // gesture does one or the other: it keeps the axis it began on until
    // the wheel rests, so a sideways swipe never zooms and a zoom never
    // drifts sideways. A pinch (ctrl) always zooms.
    if (in->time_s - tl->wheel_last_s > WHEEL_GESTURE_GAP_S) {
        tl->wheel_axis = 0;
        tl->wheel_acc_x = tl->wheel_acc_y = 0;
    }
    if (inside && tl->drag == DRAG_NONE && (in->wheel_y != 0 || in->wheel_x != 0)) {
        double span = tl->goal_t1 - tl->goal_t0;
        float wx = in->wheel_x, wy = in->wheel_y;
        // Shift turns a wheel's down into later
        if (in->shift && wx == 0) {
            wx = -wy;
            wy = 0;
        }
        tl->wheel_last_s = in->time_s;
        if (in->ctrl) {
            tl->wheel_axis = 2;
        } else if (tl->wheel_axis == 0) {
            // Decide once the gesture has gone far enough to tell
            tl->wheel_acc_x += fabsf(wx);
            tl->wheel_acc_y += fabsf(wy);
            if (tl->wheel_acc_x + tl->wheel_acc_y >= WHEEL_DECIDE_NOTCH) tl->wheel_axis = tl->wheel_acc_y >= tl->wheel_acc_x ? 2 : 1;
        }
        if (tl->wheel_axis != 2) wy = 0;
        if (tl->wheel_axis != 1) wx = 0;
        if (wy != 0) {
            double f = exp(-(double) wy * 0.18);
            double c = x_to_t(tl, in->x);
            if (in->x < plot_x0(tl)) c = 0.5 * (tl->goal_t0 + tl->goal_t1);
            tl->goal_t0 = c - (c - tl->goal_t0) * f;
            tl->goal_t1 = c + (tl->goal_t1 - c) * f;
        }
        if (wx != 0) {
            tl->goal_t0 += (double) wx * span * 0.06;
            tl->goal_t1 += (double) wx * span * 0.06;
        }
        clamp_goal(state);
    }
    if (in->pressed && inside && !in->taken && tl->drag == DRAG_NONE) {
        in->taken = 1;
        tl->press_x = in->x;
        tl->press_y = in->y;
        tl->press_t0 = tl->t0;
        tl->press_t1 = tl->t1;
        tl->drag_act = -1;
        if (in_overview(tl, in->x, in->y)) {
            tl->drag = DRAG_OVERVIEW;
        } else {
            tl->drag = DRAG_PRESS;
            if (tl->hover == HIT_ACT) tl->drag_act = tl->hover_index;
        }
    }
    if (tl->drag == DRAG_OVERVIEW && in->down) {
        double span = tl->goal_t1 - tl->goal_t0;
        double c = ov_x_to_t(state, in->x);
        tl->goal_t0 = c - span / 2;
        tl->goal_t1 = c + span / 2;
        clamp_goal(state);
    }
    // A drag can end in the frame after it began; test it on release too
    if (tl->drag == DRAG_PRESS && (in->down || in->released)) {
        float dx = in->x - tl->press_x, dy = in->y - tl->press_y;
        if (dx * dx + dy * dy > DRAG_THRESHOLD_PX * DRAG_THRESHOLD_PX) {
            if (tl->drag_act >= 0 && tl->drag_act < state->model.plan.n_act) {
                tl->drag = DRAG_MOVE_ACT;
                memcpy(tl->drag_orig, state->model.plan.act[tl->drag_act].val, sizeof tl->drag_orig);
                select_activity(state, tl->drag_act);
            } else {
                tl->drag = DRAG_PAN;
            }
        }
    }
    if (tl->drag == DRAG_PAN && (in->down || in->released)) {
        double span = tl->press_t1 - tl->press_t0;
        double dtm = (double) (in->x - tl->press_x) / plot_w(tl) * span;
        tl->t0 = tl->goal_t0 = tl->press_t0 - dtm;
        tl->t1 = tl->goal_t1 = tl->press_t1 - dtm;
        clamp_goal(state);
        tl->t0 = tl->goal_t0;
        tl->t1 = tl->goal_t1;
    }
    if (tl->drag == DRAG_MOVE_ACT && (in->down || in->released)) {
        double span = tl->t1 - tl->t0;
        long long delta = (long long) ((double) (in->x - tl->press_x) / plot_w(tl) * span);
        delta = snap_to_grid(tl, delta);
        if (delta != tl->drag_delta_ms) {
            tl->drag_delta_ms = delta;
            model_shift_activity(state, tl->drag_act, tl->drag_orig, delta);
        }
    }
    if (in->released) {
        if (tl->drag == DRAG_PRESS) {
            int index;
            HitKind hit = hit_test(state, tl->press_x, tl->press_y, &index);
            click(state, hit, index);
        } else if (tl->drag == DRAG_MOVE_ACT && tl->drag_delta_ms != 0) {
            char d[32];
            fmt_dur((double) tl->drag_delta_ms / 1000.0, d, sizeof d);
            ui_toast(state, COL_ACCENT, "Moved %s %s", tl->drag_delta_ms > 0 ? "later by" : "earlier by", d[0] == '-' ? d + 1 : d);
        }
        tl->drag = DRAG_NONE;
        tl->drag_delta_ms = 0;
    }
}

// ---- drawing ---------------------------------------------------------------------------

static void axis_step(double span_ms, float w, long long *major, long long *minor)
{
    static const long long steps[] = { 60, 120, 300, 600, 900, 1800, 3600, 7200, 10800, 21600, 43200, 86400 };
    static const long long minors[] = { 10, 30, 60, 120, 300, 300, 900, 1800, 3600, 7200, 10800, 21600 };
    int n = (int) (sizeof steps / sizeof steps[0]);
    double px_per_s = w / (span_ms / 1000.0);
    for (int i = 0; i < n; i++) {
        if ((double) steps[i] * px_per_s >= 96.0) {
            *major = steps[i] * 1000;
            *minor = minors[i] * 1000;
            return;
        }
    }
    *major = steps[n - 1] * 1000;
    *minor = minors[n - 1] * 1000;
}

static void draw_axis(State *state)
{
    Timeline *tl = &state->tl;
    float x0 = plot_x0(tl), w = plot_w(tl);
    float y = tl->box.y + OVERVIEW_H;
    long long major, minor;
    axis_step(tl->t1 - tl->t0, w, &major, &minor);
    float top = tl->box.y + tl->lanes_top, bottom = tl->box.y + tl->lanes_bottom;
    gfx_clip_push(state, x0, tl->box.y, w, tl->box.height);
    long long first = (long long) floor(tl->t0 / (double) minor) * minor;
    for (long long t = first; (double) t <= tl->t1; t += minor) {
        float x = t_to_x(tl, (double) t);
        int is_major = t % major == 0;
        int is_day = t % 86400000LL == 0;
        Clay_Color c = is_day ? col_alpha(COL_ACCENT, 0.35f) : is_major ? col_alpha(COL_BORDER_HI, 0.55f) : col_alpha(COL_BORDER, 0.5f);
        gfx_rect(state, x, top, is_day ? 1.5f : 1.0f, bottom - top, c);
        gfx_rect(state, x, y + AXIS_H - (is_major ? 8 : 4), 1, is_major ? 8 : 4, is_major ? COL_MUTED : COL_FAINT);
        if (!is_major) continue;
        char u[32], l[32];
        if (is_day || major >= 86400000LL) fmt_utc(t, "%a %d %b", u, sizeof u);
        else fmt_utc(t, "%H:%MZ", u, sizeof u);
        fmt_local(t, "%H:%M L", l, sizeof l);
        gfx_text(state, is_day ? FONT_SANS_BOLD : FONT_SANS_SEMI, FS_SMALL, x + 4, y + 4, is_day ? COL_ACCENT : COL_TEXT, u, (int) strlen(u));
        gfx_text(state, FONT_SANS, FS_TINY, x + 4, y + 19, COL_MUTED, l, (int) strlen(l));
    }
    gfx_clip_pop(state);
    gfx_rect(state, tl->box.x + 8, y + AXIS_H - 1, tl->box.width - 16, 1, COL_BORDER);
    gfx_text(state, FONT_SANS_SEMI, FS_TINY, tl->box.x + 14, y + 6, COL_FAINT, "UTC", 3);
    gfx_text(state, FONT_SANS_SEMI, FS_TINY, tl->box.x + 14, y + 20, COL_FAINT, "LOCAL", 5);
}

static void draw_overview(State *state)
{
    Timeline *tl = &state->tl;
    Orbit *o = &state->orbit;
    float x0 = plot_x0(tl), w = plot_w(tl);
    float y = tl->box.y + 6, h = OVERVIEW_H - 10;
    gfx_rrect(state, x0, y, w, h, 5, col_alpha(COL_BG0, 0.75f));
    gfx_text(state, FONT_SANS_SEMI, FS_TINY, tl->box.x + 14, y + 2, COL_FAINT, "WEEK", 4);
    if (o->loaded != 1) return;
    // Day boundaries, local midnight
    long long d0 = o->t0_ms - (o->t0_ms + local_offset_s(o->t0_ms) * 1000LL) % 86400000LL + 86400000LL;
    for (long long t = d0; t < o->t1_ms; t += 86400000LL) {
        float x = ov_t_to_x(state, (double) t);
        gfx_rect(state, x, y, 1, h, col_alpha(COL_BORDER_HI, 0.6f));
        char lbl[24];
        fmt_local(t, "%a %d", lbl, sizeof lbl);
        gfx_text(state, FONT_SANS, FS_TINY, x + 3, y + 1, COL_FAINT, lbl, (int) strlen(lbl));
    }
    for (int i = 0; i < o->n_passes; i++) {
        const Pass *p = &o->passes[i];
        float x = ov_t_to_x(state, (double) p->peak_ms);
        float ph = (float) (p->max_el / 90.0) * (h - 2) + 2;
        int up = state->model.plan.aos_ms && p->aos_ms / 1000 * 1000 == state->model.plan.aos_ms;
        gfx_rect(state, x - 0.5f, y + h - ph, up ? 2.5f : 1.5f, ph, up ? COL_UPLINK : col_alpha(COL_PASS, p->max_el >= MIN_UPLINK_EL ? 0.7f : 0.25f));
    }
    PlanModel *m = &state->model;
    for (int i = 0; i < m->plan.n_act && m->ext; i++) {
        if (!m->ext[i].valid) continue;
        float a = ov_t_to_x(state, (double) m->ext[i].t0), b = ov_t_to_x(state, (double) m->ext[i].t1);
        gfx_rect(state, a, y + h - 3, b - a < 2 ? 2 : b - a, 3, kind_color(kind_index(m->plan.act[i].kind)));
    }
    float nx = ov_t_to_x(state, (double) now_ms());
    gfx_rect(state, nx, y - 2, 1.5f, h + 4, COL_NOW);
    if (o->scan_done == 0) {
        float sx = ov_t_to_x(state, (double) o->scanned_ms);
        gfx_rect(state, sx, y + h - 1, x0 + w - sx, 1, col_alpha(COL_ACCENT, 0.6f));
    }
    float va = ov_t_to_x(state, tl->t0), vb = ov_t_to_x(state, tl->t1);
    if (vb - va < 3) vb = va + 3;
    gfx_rrect(state, va, y - 1, vb - va, h + 2, 3, col_alpha(COL_ACCENT, 0.14f));
    gfx_rrect_line(state, va, y - 1, vb - va, h + 2, 3, 1, col_alpha(COL_ACCENT, 0.8f));
}

static void draw_lane_frames(State *state)
{
    Timeline *tl = &state->tl;
    for (int i = 0; i < LANE_TOTAL; i++) {
        float y = tl->box.y + tl->lane_y[i], h = tl->lane_h[i];
        if (h <= 0) continue;
        if (i % 2 == 1) gfx_rect(state, tl->box.x + 6, y, tl->box.width - 12, h, col_alpha(COL_PANEL_HI, 0.35f));
        Clay_Color lc = COL_MUTED;
        if (state->ui.simple && i == LANE_K_PREAMBLE) {
            gfx_text_fit(state, FONT_SANS_SEMI, FS_SMALL, tl->box.x + 14, y + h / 2 - 7, LANE_LABEL_W - 18, lc, "Plan");
        } else if (i >= LANE_K_PREAMBLE) {
            Clay_Color kc = kind_color(i - LANE_K_PREAMBLE);
            gfx_circle(state, tl->box.x + 18, y + h / 2, 3.5f, kc);
            gfx_text_fit(state, FONT_SANS_SEMI, FS_SMALL, tl->box.x + 28, y + h / 2 - 7, LANE_LABEL_W - 32, lc, LANE_NAMES[i]);
        } else {
            gfx_text_fit(state, FONT_SANS_SEMI, FS_SMALL, tl->box.x + 14, y + h / 2 - 7, LANE_LABEL_W - 18, lc, LANE_NAMES[i]);
        }
    }
    gfx_rect(state, tl->box.x + 8, tl->box.y + tl->lane_y[LANE_K_PREAMBLE] - 4, tl->box.width - 16, 1, COL_BORDER);
}

static void draw_passes(State *state)
{
    Timeline *tl = &state->tl;
    Orbit *o = &state->orbit;
    float ly = tl->box.y + tl->lane_y[LANE_PASSES], lh = tl->lane_h[LANE_PASSES];
    for (int i = 0; i < o->n_passes; i++) {
        const Pass *p = &o->passes[i];
        float a = t_to_x(tl, (double) p->aos_ms), b = t_to_x(tl, (double) p->los_ms);
        if (b < plot_x0(tl) - 50 || a > plot_x0(tl) + plot_w(tl) + 50) continue;
        if (b - a < 4) {
            float c = 0.5f * (a + b);
            a = c - 2;
            b = c + 2;
        }
        int up = state->model.plan.aos_ms && p->aos_ms / 1000 * 1000 == state->model.plan.aos_ms;
        int sel = state->ui.selected_pass == i;
        int hov = tl->hover == HIT_PASS && tl->hover_index == i;
        float frac = (float) (p->max_el / 90.0);
        float bh = (lh - 8) * (0.35f + 0.65f * frac);
        float by = ly + lh - 4 - bh;
        Clay_Color c = up ? COL_UPLINK : col_alpha(COL_PASS, p->max_el >= MIN_UPLINK_EL ? 0.55f + 0.45f * frac : 0.25f);
        if (hov) c = col_mix(c, COL_TEXT, 0.25f);
        if (up) gfx_rrect(state, a - 3, by - 3, b - a + 6, bh + 6, 5, col_alpha(COL_UPLINK, 0.18f));
        gfx_rrect(state, a, by, b - a, bh, 3, c);
        if (sel) gfx_rrect_line(state, a - 2, by - 2, b - a + 4, bh + 4, 4, 1.5f, COL_TEXT);
        char lbl[24];
        snprintf(lbl, sizeof lbl, "%.0f\xC2\xB0", p->max_el);
        float tw = gfx_measure(state, FONT_SANS_SEMI, FS_TINY, lbl, (int) strlen(lbl));
        if (b - a > tw + 6) gfx_text(state, FONT_SANS_SEMI, FS_TINY, 0.5f * (a + b) - tw / 2, by + bh / 2 - 6.5f, up ? COL_ACCENT_INK : COL_BG0, lbl, (int) strlen(lbl));
        else if (b - a > 1 && (up || p->max_el >= 30)) gfx_text(state, FONT_SANS_SEMI, FS_TINY, b + 3, by - 2, up ? COL_UPLINK : COL_MUTED, lbl, (int) strlen(lbl));
        if (up && b - a > 40) gfx_text(state, FONT_SANS_BOLD, FS_TINY, a, ly + 1, COL_UPLINK, "UPLINK", 6);
    }
}

static void draw_shadow(State *state)
{
    Timeline *tl = &state->tl;
    Orbit *o = &state->orbit;
    float ly = tl->box.y + tl->lane_y[LANE_SUN], lh = tl->lane_h[LANE_SUN];
    gfx_rect(state, plot_x0(tl), ly + lh / 2 - 1, plot_w(tl), 2, col_alpha(COL_SUNLIT, 0.55f));
    for (int pass = 0; pass < 2; pass++) {
        for (int i = 0; i < o->n_shadow; i++) {
            int umbra = o->shadow[i].shadow == SHADOW_UMBRA;
            if ((pass == 1) != umbra) continue;
            float a = t_to_x(tl, (double) jd_to_ms(o->shadow[i].jd0)), b = t_to_x(tl, (double) jd_to_ms(o->shadow[i].jd1));
            if (b < plot_x0(tl) || a > plot_x0(tl) + plot_w(tl)) continue;
            int hov = tl->hover == HIT_SHADOW && tl->hover_index == i;
            Clay_Color c = umbra ? COL_UMBRA : COL_PENUMBRA;
            if (hov) c = col_mix(c, COL_TEXT, 0.2f);
            gfx_rrect(state, a, ly + 2, b - a, lh - 4, umbra ? 4 : 2, c);
        }
    }
}

static void draw_regions(State *state, int lane, int hemi)
{
    static const Clay_Color rc[MAG_REGION_COUNT] = { COL_CUSP, COL_AURORA, COL_STEVE };
    Timeline *tl = &state->tl;
    Orbit *o = &state->orbit;
    float ly = tl->box.y + tl->lane_y[lane], lh = tl->lane_h[lane];
    for (int i = 0; i < o->n_xing; i++) {
        const region_crossing_t *x = &o->xing[i];
        if (x->hemi != hemi) continue;
        float a = t_to_x(tl, (double) jd_to_ms(x->jd0)), b = t_to_x(tl, (double) jd_to_ms(x->jd1));
        if (b < plot_x0(tl) || a > plot_x0(tl) + plot_w(tl)) continue;
        if (b - a < 3) b = a + 3;
        int hov = tl->hover == HIT_XING && tl->hover_index == i;
        Clay_Color c = col_alpha(rc[x->region], hov ? 1.0f : 0.78f);
        gfx_rrect(state, a, ly + 3, b - a, lh - 6, 4, c);
        const char *name = o->regions[x->region].name;
        float tw = gfx_measure(state, FONT_SANS_SEMI, FS_TINY, name, (int) strlen(name));
        if (b - a > tw + 8) gfx_text(state, FONT_SANS_SEMI, FS_TINY, a + 4, ly + lh / 2 - 6.5f, COL_BG0, name, (int) strlen(name));
    }
}

// A short label for an activity's block
void timeline_act_label(const plan_activity_t *a, char *out, int n)
{
    const char *k = a->kind->name;
    if (strcmp(k, "raw") == 0) snprintf(out, (size_t) n, "%s", plan_get(a, "cmd"));
    else if (strcmp(k, "mpi_run") == 0) snprintf(out, (size_t) n, "MPI %s %s", plan_get(a, "target"), strcmp(plan_get(a, "target"), "time") ? plan_get(a, "hemi") : "");
    else if (strcmp(k, "gnss") == 0) snprintf(out, (size_t) n, "GNSS %s", plan_get(a, "action"));
    else if (strcmp(k, "beacon") == 0) snprintf(out, (size_t) n, "Beacon %s", plan_get(a, "action"));
    else if (strcmp(k, "camera") == 0) snprintf(out, (size_t) n, "Picture (%s)", plan_get(a, "light"));
    else if (strcmp(k, "downlink") == 0) snprintf(out, (size_t) n, "Downlink %s", plan_get(a, "file"));
    else snprintf(out, (size_t) n, "%s", a->kind->title);
}

static void draw_activities(State *state)
{
    Timeline *tl = &state->tl;
    PlanModel *m = &state->model;
    int n = m->plan.n_act;
    if (tl->act_rect_cap < n) {
        int cap = n + 16;
        Rectangle *g = realloc(tl->act_rect, (size_t) cap * sizeof *g);
        if (g == NULL) return;
        tl->act_rect = g;
        tl->act_rect_cap = cap;
    }
    for (int i = 0; i < n; i++) tl->act_rect[i] = (Rectangle) { 0, 0, 0, 0 };
    // What the on-board walk says is on, as a faint band under the blocks;
    // the simple view's one lane has no room for them
    for (int i = 0; i < m->spans.n && !state->ui.simple; i++) {
        const plan_span_t *s = &m->spans.v[i];
        static const int lane_of[LANE_COUNT] = { LANE_K_MPI, LANE_K_GNSS, LANE_K_ADCS, LANE_K_CAMERA, LANE_K_BEACON, LANE_K_DOWNLINK };
        int lane = lane_of[s->lane];
        float a = t_to_x(tl, (double) s->t0), b = t_to_x(tl, (double) s->t1);
        if (b < plot_x0(tl) || a > plot_x0(tl) + plot_w(tl)) continue;
        float ly = tl->box.y + tl->lane_y[lane], lh = tl->lane_h[lane];
        Clay_Color c = kind_color(lane - LANE_K_PREAMBLE);
        gfx_rect(state, a, ly + lh - 6, b - a < 1 ? 1 : b - a, 4, col_alpha(c, 0.35f));
        float tw = gfx_measure(state, FONT_SANS, FS_TINY, s->label, (int) strlen(s->label));
        if (b - a > tw + 10 && lh >= 30) gfx_text(state, FONT_SANS, FS_TINY, a + 3, ly + lh - 19, col_alpha(c, 0.8f), s->label, (int) strlen(s->label));
    }
    // Blocks: packed into up to three rows per lane where they overlap
    float row_end[LANE_TOTAL][3];
    for (int l = 0; l < LANE_TOTAL; l++)
        for (int r = 0; r < 3; r++) row_end[l][r] = -1e9f;
    for (int i = 0; i < n; i++) {
        if (m->ext == NULL || !m->ext[i].valid) continue;
        int kind = kind_index(m->plan.act[i].kind);
        int lane = act_lane(state, kind);
        float a = t_to_x(tl, (double) m->ext[i].t0), b = t_to_x(tl, (double) m->ext[i].t1);
        if (b - a < 10) b = a + 10;
        int row = 0;
        while (row < 2 && row_end[lane][row] > a - 2) row++;
        if (b > row_end[lane][row]) row_end[lane][row] = b;
        float ly = tl->box.y + tl->lane_y[lane], lh = tl->lane_h[lane];
        // Overlapping blocks step down and shrink so each one shows
        float bh = row == 0 ? lh - 10 : (lh - 10) * 0.6f;
        float by = ly + 3 + (float) row * (lh - 10) * 0.2f;
        if (b < plot_x0(tl) - 200 || a > plot_x0(tl) + plot_w(tl) + 200) continue;
        tl->act_rect[i] = (Rectangle) { a, by, b - a, bh };
    }
    for (int i = 0; i < n; i++) {
        Rectangle r = tl->act_rect[i];
        if (r.width <= 0) continue;
        int kind = kind_index(m->plan.act[i].kind);
        Clay_Color c = kind_color(kind);
        int sel = state->ui.selected_act == i;
        int hov = tl->hover == HIT_ACT && tl->hover_index == i;
        int moving = tl->drag == DRAG_MOVE_ACT && tl->drag_act == i;
        if (sel || moving) gfx_rrect(state, r.x - 3, r.y - 3, r.width + 6, r.height + 6, 7, col_alpha(c, 0.25f));
        Clay_Color top = col_mix(c, COL_TEXT, hov ? 0.3f : 0.12f);
        gfx_rrect(state, r.x, r.y, r.width, r.height, 5, col_alpha(c, 0.92f));
        gfx_rrect(state, r.x, r.y, r.width, r.height * 0.5f, 5, col_alpha(top, 0.35f));
        gfx_rect(state, r.x, r.y + 2, 3, r.height - 4, col_mix(c, COL_BG0, 0.45f));
        if (sel) gfx_rrect_line(state, r.x - 1, r.y - 1, r.width + 2, r.height + 2, 6, 1.5f, COL_TEXT);
        char lbl[160];
        timeline_act_label(&m->plan.act[i], lbl, sizeof lbl);
        if (r.width > 24 && r.height >= 12) {
            gfx_clip_push(state, r.x + 5, r.y, r.width - 7, r.height);
            gfx_text(state, FONT_SANS_SEMI, r.height >= 20 ? FS_SMALL : FS_TINY, r.x + 7, r.y + r.height / 2 - (r.height >= 20 ? 7.5f : 6.5f), COL_BG0, lbl, (int) strlen(lbl));
            gfx_clip_pop(state);
        }
    }
    // Each agenda line with a time, as a tick under its activity
    for (int i = 0; i < m->entries.n; i++) {
        const plan_entry_t *e = &m->entries.v[i];
        if (e->tsexec_ms == 0 || e->random_copy) continue;
        if (e->row < 0 || e->row >= m->rows.n) continue;
        int a = m->rows.v[e->row].act;
        if (a < 0 || a >= n) continue;
        int lane = act_lane(state, kind_index(m->plan.act[a].kind));
        float x = t_to_x(tl, (double) e->tsexec_ms);
        if (x < plot_x0(tl) || x > plot_x0(tl) + plot_w(tl)) continue;
        float ly = tl->box.y + tl->lane_y[lane], lh = tl->lane_h[lane];
        gfx_rect(state, x, ly + lh - 6, 1, 5, col_alpha(COL_TEXT, 0.55f));
    }
}

static void draw_findings(State *state)
{
    PlanModel *m = &state->model;
    Timeline *tl = &state->tl;
    for (int i = 0; i < m->findings.n; i++) {
        float x, y;
        if (!finding_marker(state, i, &x, &y)) continue;
        if (x < plot_x0(tl) || x > plot_x0(tl) + plot_w(tl)) continue;
        const plan_finding_t *f = &m->findings.v[i];
        Clay_Color c = f->sev >= SEV_DANGER ? COL_DANGER : f->sev >= SEV_ERROR ? COL_ERROR : COL_WARN;
        int hov = tl->hover == HIT_FINDING && tl->hover_index == i;
        gfx_triangle(state, x, y, hov ? 13 : 11, COL_BG0);
        gfx_triangle(state, x, y + 0.5f, hov ? 10 : 8, c);
    }
}

void timeline_draw(State *state, Clay_BoundingBox box)
{
    Timeline *tl = &state->tl;
    tl->box = box;
    layout_lanes(tl, state->ui.simple);
    if (!tl->inited) return;
    PlanModel *m = &state->model;
    float x0 = plot_x0(tl), w = plot_w(tl);
    float top = box.y + tl->lanes_top, bottom = box.y + tl->lanes_bottom;
    draw_overview(state);
    draw_lane_frames(state);
    draw_axis(state);
    gfx_clip_push(state, x0, box.y + OVERVIEW_H, w, box.height - OVERVIEW_H);
    // The uplink pass, across every lane
    if (m->plan.aos_ms) {
        float a = t_to_x(tl, (double) m->plan.aos_ms), b = t_to_x(tl, (double) m->plan.los_ms);
        gfx_rect(state, a, top, b - a < 2 ? 2 : b - a, bottom - top, col_alpha(COL_UPLINK, 0.07f));
        gfx_rect(state, a, top, 1, bottom - top, col_alpha(COL_UPLINK, 0.5f));
        gfx_rect(state, b, top, 1, bottom - top, col_alpha(COL_UPLINK, 0.25f));
    }
    if (state->orbit.loaded == 1) {
        draw_passes(state);
        draw_shadow(state);
        draw_regions(state, LANE_REGIONS_N, 1);
        draw_regions(state, LANE_REGIONS_S, -1);
        if (!state->orbit.scan_done) {
            float sx = t_to_x(tl, (double) state->orbit.scanned_ms);
            if (sx < x0 + w) {
                float ly = box.y + tl->lane_y[LANE_SUN];
                float lh = tl->lane_y[LANE_REGIONS_S] + tl->lane_h[LANE_REGIONS_S] - tl->lane_y[LANE_SUN];
                float pulse = 0.25f + 0.15f * sinf((float) state->in.time_s * 5.0f);
                gfx_grad_h(state, sx, ly, 60, lh, col_alpha(COL_ACCENT, pulse), col_alpha(COL_ACCENT, 0.0f));
            }
        }
    }
    draw_activities(state);
    draw_findings(state);
    double now = (double) now_ms();
    float nx = t_to_x(tl, now);
    float ty = box.y + OVERVIEW_H + AXIS_H - 14;
    if (nx >= x0 && nx <= x0 + w) {
        gfx_rect(state, nx - 0.5f, box.y + OVERVIEW_H, 1.5f, bottom - box.y - OVERVIEW_H, COL_NOW);
        float tag = nx - 15 < x0 ? x0 : nx + 15 > x0 + w ? x0 + w - 30 : nx - 15;
        gfx_rrect(state, tag, ty, 30, 13, 3, COL_NOW);
        gfx_text(state, FONT_SANS_BOLD, FS_TINY, tag + 3, ty, COL_TEXT, "NOW", 3);
    } else {
        // Now is off to one side: its tag waits at that edge, an arrow
        // pointing the way, with how far past the edge it is
        int dir = nx < x0 ? -1 : 1;
        char d[32];
        fmt_dur((dir < 0 ? tl->t0 - now : now - tl->t1) / 1000.0, d, sizeof d);
        float lw = gfx_measure(state, FONT_SANS_BOLD, FS_TINY, "NOW", 3);
        float dw = gfx_measure(state, FONT_SANS_SEMI, FS_TINY, d, (int) strlen(d));
        float tw = 15 + lw + 5 + dw + 5;
        float tag = dir < 0 ? x0 : x0 + w - tw;
        // The text after the arrow on the left, before it on the right
        float tx = dir < 0 ? tag + 15 : tag + 5;
        gfx_rrect(state, tag, ty, tw, 13, 3, COL_NOW);
        gfx_arrow(state, dir < 0 ? tag + 7.5f : tag + tw - 7.5f, ty + 6.5f, 7, (float) dir, 0, COL_TEXT);
        gfx_text(state, FONT_SANS_BOLD, FS_TINY, tx, ty, COL_TEXT, "NOW", 3);
        gfx_text(state, FONT_SANS_SEMI, FS_TINY, tx + lw + 5, ty, col_alpha(COL_TEXT, 0.85f), d, (int) strlen(d));
    }
    // Where the right-click menu will add
    if (state->ui.menu_open) gfx_rect(state, t_to_x(tl, (double) state->ui.menu_t) - 0.75f, box.y + OVERVIEW_H + AXIS_H, 1.5f, bottom - box.y - OVERVIEW_H - AXIS_H, COL_ACCENT);
    gfx_clip_pop(state);
    if (state->orbit.loaded != 1) {
        const char *msg = state->orbit.loaded == 0 ? "Loading the latest TLE\xE2\x80\xA6" : state->orbit.err;
        float tw = gfx_measure(state, FONT_SANS_SEMI, FS_BODY, msg, (int) strlen(msg));
        gfx_text(state, FONT_SANS_SEMI, FS_BODY, x0 + w / 2 - tw / 2, box.y + tl->lane_y[LANE_SUN], state->orbit.loaded == 0 ? COL_MUTED : COL_ERROR, msg, (int) strlen(msg));
    }
}

// ---- overlay ----------------------------------------------------------------------------

void tip_add(Tip *t, Clay_Color c, const char *fmt, const char *a)
{
    if (t->n >= TIP_LINES) return;
    snprintf(t->line[t->n], sizeof t->line[t->n], fmt, a);
    t->color[t->n++] = c;
}

static void when(long long ms, char *out, int n)
{
    char l[32], u[32];
    fmt_local(ms, "%a %d %b %H:%M:%S L", l, sizeof l);
    fmt_utc(ms, "%H:%M:%SZ", u, sizeof u);
    snprintf(out, (size_t) n, "%s  \xC2\xB7  %s", l, u);
}

void timeline_act_times(State *state, Tip *t, int act)
{
    PlanModel *m = &state->model;
    if (act < 0 || act >= m->plan.n_act) return;
    char a[96], b[32], d[32], s[160];
    long long w0, w1;
    int win = model_act_window(state, act, &w0, &w1);
    const Extent *e = m->ext && m->ext[act].valid ? &m->ext[act] : NULL;
    if (win) {
        when(w0, a, sizeof a);
        tip_add(t, COL_TEXT, "from  %s", a);
        fmt_local(w1, "%H:%M:%S L", b, sizeof b);
        fmt_dur((double) (w1 - w0) / 1000.0, d, sizeof d);
        snprintf(s, sizeof s, "to  %s  \xC2\xB7  %s", b, d);
        tip_add(t, COL_TEXT, "%s", s);
    } else if (e) {
        when(e->t0, a, sizeof a);
        tip_add(t, COL_TEXT, "first  %s", a);
    }
    if (e == NULL) return;
    // The commands it sends, which need not fill its window
    int n = 0;
    for (int i = 0; i < m->entries.n; i++) {
        const plan_entry_t *x = &m->entries.v[i];
        if (!x->random_copy && x->row >= 0 && x->row < m->rows.n && m->rows.v[x->row].act == act) n++;
    }
    if (n == 0) return;
    if (e->t1 == e->t0) {
        if (win) {
            fmt_local(e->t0, "%H:%M:%S L", b, sizeof b);
            snprintf(s, sizeof s, "%d command%s, at %s", n, n == 1 ? "" : "s", b);
            tip_add(t, COL_MUTED, "%s", s);
        }
        return;
    }
    fmt_local(e->t0, "%H:%M:%S", b, sizeof b);
    fmt_local(e->t1, "%H:%M:%S L", a, sizeof a);
    fmt_dur((double) (e->t1 - e->t0) / 1000.0, d, sizeof d);
    snprintf(s, sizeof s, "%d commands, %s to %s  \xC2\xB7  %s", n, b, a, d);
    tip_add(t, COL_MUTED, "%s", s);
}

static void build_tip(State *state, Tip *t)
{
    Timeline *tl = &state->tl;
    Orbit *o = &state->orbit;
    PlanModel *m = &state->model;
    char a[96], b[96], d[32], s[256];
    int i = tl->hover_index;
    switch (tl->hover) {
        case HIT_PASS: {
            const Pass *p = &o->passes[i];
            snprintf(s, sizeof s, "Pass over RAO \xC2\xB7 max %.0f\xC2\xB0", p->max_el);
            tip_add(t, COL_PASS, "%s", s);
            when(p->aos_ms, a, sizeof a);
            tip_add(t, COL_TEXT, "AOS  %s", a);
            when(p->los_ms, b, sizeof b);
            tip_add(t, COL_TEXT, "LOS  %s", b);
            fmt_dur((double) (p->los_ms - p->aos_ms) / 1000.0, d, sizeof d);
            tip_add(t, COL_MUTED, "%s above the horizon", d);
            if (m->plan.aos_ms && p->aos_ms / 1000 * 1000 == m->plan.aos_ms) tip_add(t, COL_UPLINK, "%s", "The plan's uplink pass");
            else tip_add(t, COL_FAINT, "%s", "Double-click to make it the uplink pass");
            break;
        }
        case HIT_SHADOW: {
            const shadow_span_t *sh = &o->shadow[i];
            tip_add(t, COL_STEVE, "%s", sh->shadow == SHADOW_UMBRA ? "Umbra: the Sun wholly hidden" : "Penumbra");
            when(jd_to_ms(sh->jd0), a, sizeof a);
            tip_add(t, COL_TEXT, "from  %s", a);
            fmt_dur((sh->jd1 - sh->jd0) * 86400.0, d, sizeof d);
            tip_add(t, COL_MUTED, "for %s", d);
            if (sh->shadow == SHADOW_UMBRA) tip_add(t, COL_FAINT, "%s", "Click with an MPI run selected to snap it here");
            break;
        }
        case HIT_XING: {
            const region_crossing_t *x = &o->xing[i];
            snprintf(s, sizeof s, "%s %s", o->regions[x->region].name, x->hemi > 0 ? "north" : "south");
            tip_add(t, COL_AURORA, "%s", s);
            when(jd_to_ms(x->jd0), a, sizeof a);
            tip_add(t, COL_TEXT, "enters  %s", a);
            fmt_dur((x->jd1 - x->jd0) * 86400.0, d, sizeof d);
            snprintf(s, sizeof s, "%s inside \xC2\xB7 MLT %.1f h \xC2\xB7 QD lat %.1f\xC2\xB0 to %.1f\xC2\xB0", d, x->mlt_mean, x->s0.qdlat, x->s1.qdlat);
            tip_add(t, COL_MUTED, "%s", s);
            tip_add(t, COL_FAINT, "%s", "Click with an MPI run selected to snap it here");
            break;
        }
        case HIT_ACT: {
            const plan_activity_t *x = &m->plan.act[i];
            tip_add(t, kind_color(kind_index(x->kind)), "%s", x->kind->title);
            timeline_act_times(state, t, i);
            if (strcmp(x->kind->name, "mpi_run") == 0 && plan_get(x, "snapped")[0]) tip_add(t, COL_MUTED, "snapped to %s", plan_get(x, "snapped"));
            tip_add(t, COL_FAINT, "%s", "Drag to move it in time");
            break;
        }
        case HIT_FINDING: {
            const plan_finding_t *f = &m->findings.v[i];
            Clay_Color c = f->sev >= SEV_DANGER ? COL_DANGER : f->sev >= SEV_ERROR ? COL_ERROR : COL_WARN;
            snprintf(s, sizeof s, "%s \xC2\xB7 %s", plan_sev_label(f->sev), f->code);
            tip_add(t, c, "%s", s);
            tip_add(t, COL_TEXT, "%s", f->msg);
            break;
        }
        default:
            break;
    }
}

void tip_draw(State *state, float px, float py, Tip *t)
{
    if (t->n == 0) return;
    float maxw = 340, w = 0, h = 12;
    // Lines longer than maxw wrap on spaces; measure first
    char wrapped[24][200];
    Clay_Color wc[24];
    int wn = 0;
    for (int i = 0; i < t->n && wn < 24; i++) {
        const char *s = t->line[i];
        int len = (int) strlen(s), start = 0;
        while (start < len && wn < 24) {
            int end = len, last_space = -1;
            for (int k = start; k <= len; k++) {
                if (k == len || s[k] == ' ') {
                    if (gfx_measure(state, FONT_SANS, FS_SMALL, s + start, k - start) > maxw && last_space > start) {
                        end = last_space;
                        break;
                    }
                    last_space = k;
                }
            }
            int n = end - start;
            if (n > 199) n = 199;
            memcpy(wrapped[wn], s + start, (size_t) n);
            wrapped[wn][n] = '\0';
            wc[wn] = t->color[i];
            float lw = gfx_measure(state, i == 0 ? FONT_SANS_BOLD : FONT_SANS, FS_SMALL, wrapped[wn], n);
            if (lw > w) w = lw;
            wn++;
            start = end + (end < len ? 1 : 0);
        }
    }
    w += 24;
    h += (float) wn * 17.0f;
    float x = px + 16, y = py + 18;
    if (x + w > state->screen.css_w - 8) x = px - w - 12;
    if (y + h > state->screen.css_h - 8) y = py - h - 12;
    gfx_rrect(state, x + 2, y + 4, w, h, 8, (Clay_Color) { 0, 0, 0, 110 });
    gfx_rrect(state, x, y, w, h, 8, (Clay_Color) { 16, 24, 44, 248 });
    gfx_rrect_line(state, x, y, w, h, 8, 1, COL_BORDER_HI);
    for (int i = 0; i < wn; i++)
        gfx_text(state, i == 0 ? FONT_SANS_BOLD : FONT_SANS, FS_SMALL, x + 12, y + 7 + (float) i * 17.0f, wc[i], wrapped[i], (int) strlen(wrapped[i]));
}

void timeline_draw_overlay(State *state)
{
    Timeline *tl = &state->tl;
    Input *in = &state->in;
    if (!tl->inited || state->ui.modal != MODAL_NONE || state->o3.open || state->board.open) return;
    float top = tl->box.y + OVERVIEW_H, bottom = tl->box.y + tl->lanes_bottom;
    // The right-click menu shows its own time
    if (state->ui.menu_open) return;
    // Crosshair and its time
    if (tl->hover_x >= plot_x0(tl) && tl->hover_x <= plot_x0(tl) + plot_w(tl) && tl->drag != DRAG_PAN) {
        double t = x_to_t(tl, tl->hover_x);
        float x = t_to_x(tl, t);
        gfx_rect(state, x, top + AXIS_H, 1, bottom - top - AXIS_H, col_alpha(COL_TEXT, 0.22f));
        char u[32], l[32], s[80];
        fmt_utc((long long) t, "%H:%M:%SZ", u, sizeof u);
        fmt_local((long long) t, "%H:%M:%S L", l, sizeof l);
        snprintf(s, sizeof s, "%s  %s", l, u);
        float tw = gfx_measure(state, FONT_MONO, FS_TINY, s, (int) strlen(s)) + 12;
        float bx = x - tw / 2;
        if (bx < plot_x0(tl)) bx = plot_x0(tl);
        gfx_rrect(state, bx, top + 2, tw, 16, 4, COL_TEXT);
        gfx_text(state, FONT_MONO, FS_TINY, bx + 6, top + 4, COL_BG0, s, (int) strlen(s));
    }
    if (tl->drag == DRAG_MOVE_ACT && tl->drag_act >= 0 && tl->drag_act < state->model.plan.n_act && state->model.ext) {
        const Extent *e = &state->model.ext[tl->drag_act];
        if (e->valid) {
            char l[32], s[64], d[32];
            fmt_local(e->t0, "%H:%M:%S L", l, sizeof l);
            fmt_dur((double) tl->drag_delta_ms / 1000.0, d, sizeof d);
            snprintf(s, sizeof s, "%s  (%s%s)", l, tl->drag_delta_ms >= 0 ? "+" : "", d);
            gfx_rrect(state, in->x + 14, in->y - 30, gfx_measure(state, FONT_MONO, FS_SMALL, s, (int) strlen(s)) + 14, 20, 5, COL_ACCENT);
            gfx_text(state, FONT_MONO, FS_SMALL, in->x + 21, in->y - 27, COL_ACCENT_INK, s, (int) strlen(s));
        }
        return;
    }
    if (tl->drag == DRAG_NONE && tl->hover != HIT_NONE) {
        Tip t = { 0 };
        build_tip(state, &t);
        tip_draw(state, in->x, in->y, &t);
    }
}
