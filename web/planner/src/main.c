#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include <emscripten/emscripten.h>

#include "raylib.h"

#include "board.h"
#include "bridge.h"
#include "clay_render.h"
#include "gfx.h"
#include "model.h"
#include "orbit.h"
#include "orbit3d.h"
#include "plan_io.h"
#include "record.h"
#include "structs.h"
#include "timeline.h"
#include "ui.h"
#include "version.h"

// Everything lives here; the JavaScript callbacks reach it between frames
static State g_state;

static void clay_error(Clay_ErrorData e)
{
    printf("clay: %.*s\n", (int) e.errorText.length, e.errorText.chars);
}

// The planner lays itself out in its own pixels: CSS pixels, unless the page
// is too small for it (zoomed in, or a small window), when it takes more of
// them and is drawn smaller to fit. The steps keep a window being resized
// from rasterising the fonts afresh every frame.
static float layout_zoom(const float *v)
{
    float z = fminf(v[0] / MIN_LAYOUT_W, v[1] / MIN_LAYOUT_H);
    if (z >= 1.0f) return 1.0f;
    z = floorf(z * 64.0f) / 64.0f;
    return z < 1.0f / 64.0f ? 1.0f / 64.0f : z;
}

static void sync_screen(State *state, const float *v)
{
    Screen *s = &state->screen;
    // The canvas backs every device pixel at every browser zoom: its
    // size in CSS pixels shrinks as the pixel ratio grows
    float page_dpr = v[2] > 0.0f ? v[2] : 1.0f;
    float zoom = layout_zoom(v);
    float dpr = page_dpr * zoom;
    int fw = (int) lroundf(v[0] * page_dpr), fh = (int) lroundf(v[1] * page_dpr);
    if (dpr != s->dpr) {
        s->dpr = dpr;
        gfx_fonts_flush(state);
        Clay_ResetMeasureTextCache();
    }
    if (fw != s->fb_w || fh != s->fb_h) {
        SetWindowSize(fw, fh);
        s->fb_w = fw;
        s->fb_h = fh;
    }
    s->zoom = zoom;
    s->css_w = v[0] / zoom;
    s->css_h = v[1] / zoom;
}

static void read_input(State *state, const float *v)
{
    Input *in = &state->in;
    int down = v[5] > 0.5f, presses = (int) v[9];
    in->pressed = 0;
    in->released = 0;
    if (in->pending_release) {
        in->released = 1;
        in->pending_release = 0;
        in->down = 0;
    } else if (presses > 0 && !in->down) {
        in->pressed = 1;
        in->down = 1;
        // Pressed and let go between frames: down for this one, up the next
        if (!down) in->pending_release = 1;
    } else if (!down && in->down) {
        in->released = 1;
        in->down = 0;
    } else {
        in->down = down;
    }
    // A press is placed where the pointer went down, even when it has
    // moved on since. The page gives CSS pixels; the planner works in its
    // own (sync_screen).
    float z = state->screen.zoom;
    in->x = (in->pressed ? v[11] : v[3]) / z;
    in->y = (in->pressed ? v[12] : v[4]) / z;
    in->wheel_px_x = v[6] / z;
    in->wheel_px_y = v[7] / z;
    // Right and later are positive sideways; up (zoom in) is positive
    in->wheel_x = v[6] / WHEEL_NOTCH_PX;
    in->wheel_y = -v[7] / WHEEL_NOTCH_PX;
    in->ctrl = v[8] > 0.5f;
    in->right_pressed = v[13] > 0.5f;
    in->right_x = v[14] / z;
    in->right_y = v[15] / z;
    // Shift as the pointer last saw it, or as the keyboard has it
    in->shift = v[16] > 0.5f || IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    in->taken = 0;
    in->time_s = GetTime();
}

static void set_default_uplink(State *state)
{
    if (state->model.plan.aos_ms != 0 || !state->orbit.passes_ready) return;
    const Pass *p = orbit_next_pass(state, now_ms() + DEFAULT_UPLINK_LEAD_MS, DEFAULT_UPLINK_EL);
    if (p) model_set_uplink(state, p);
}

EMSCRIPTEN_KEEPALIVE void web_tle_loaded(int ok, const char *path_or_err)
{
    State *state = &g_state;
    Orbit *o = &state->orbit;
    if (!ok) {
        o->loaded = -1;
        snprintf(o->err, sizeof o->err, "Could not fetch %s: %.120s", TLE_URL, path_or_err);
        return;
    }
    char *text = plan_slurp(path_or_err, NULL);
    if (text == NULL) {
        o->loaded = -1;
        snprintf(o->err, sizeof o->err, "Could not read the TLE");
        return;
    }
    orbit_load_tle(state, text, now_ms());
    free(text);
    if (o->loaded == 1) {
        set_default_uplink(state);
        model_recompute(state);
        timeline_fit_plan(state);
    }
}

EMSCRIPTEN_KEEPALIVE void web_text_loaded(int kind, const char *path)
{
    record_loaded(&g_state, kind, path);
}

EMSCRIPTEN_KEEPALIVE void web_copy_failed(const char *why)
{
    ui_toast(&g_state, COL_ERROR, "The browser would not copy: %.160s", why);
}

EMSCRIPTEN_KEEPALIVE void web_file_opened(const char *path, const char *name)
{
    State *state = &g_state;
    char *text = plan_slurp(path, NULL);
    if (text == NULL) {
        ui_toast(state, COL_ERROR, "Could not read %s", name);
        return;
    }
    char err[320] = "";
    ui_select(state, -1, -1);
    if (model_load_text(state, text, name, err, sizeof err) != 0) {
        ui_toast(state, COL_ERROR, "%s", err);
    } else {
        // The commands are written from the plan, so changes made to them by
        // hand would be lost at the next save. Compared before the latest
        // TLE replaces the orbit parameters the agenda was saved with.
        int edited = strstr(text, PLAN_AGENDA_TAG) && plan_agenda_matches_plan(&state->model.plan, text) == 0;
        model_recompute(state);
        timeline_fit_plan(state);
        if (edited)
            ui_toast(state, COL_WARN, "The commands in %s are not the ones its plan writes (edited by hand?); saving writes them from the plan again", name);
        else
            ui_toast(state, COL_OK, "Opened %s", name);
    }
    free(text);
}

// A faint field of stars behind the panels
static void draw_sky(State *state)
{
    Screen *s = &state->screen;
    gfx_grad_v(state, 0, 0, s->css_w, s->css_h, COL_BG1, COL_BG0);
    unsigned int seed = 12345u;
    float t = (float) GetTime();
    for (int i = 0; i < 160; i++) {
        seed = seed * 1103515245u + 12345u;
        float x = (float) (seed % 10000u) / 10000.0f * s->css_w;
        seed = seed * 1103515245u + 12345u;
        float y = (float) (seed % 10000u) / 10000.0f * s->css_h;
        seed = seed * 1103515245u + 12345u;
        float a = 0.15f + 0.25f * (float) (seed % 100u) / 100.0f;
        a *= 0.75f + 0.25f * sinf(t * 0.7f + (float) i);
        gfx_circle(state, x, y, (seed % 7u) == 0 ? 1.1f : 0.6f, (Clay_Color) { 200, 220, 255, 255 * a });
    }
}

static void frame(void *arg)
{
    State *state = arg;
    float v[INPUT_SLOTS] = { 0 };
    js_frame_input(v);
    sync_screen(state, v);
    read_input(state, v);
    // A slice of the orbit scan each frame until the week is done
    if (orbit_step(state)) state->model.dirty = 1;
    record_tick(state);
    Clay_SetLayoutDimensions((Clay_Dimensions) { state->screen.css_w, state->screen.css_h });
    Clay_SetPointerState((Clay_Vector2) { state->in.x, state->in.y }, state->in.down);
    Clay_UpdateScrollContainers(false, (Clay_Vector2) { -state->in.wheel_px_x, -state->in.wheel_px_y }, GetFrameTime());
    timeline_input(state);
    orbit3d_input(state);
    board_input(state);
    ui_keys(state);
    if (state->model.dirty) model_recompute(state);
    ui_model_changed(state);
    Clay_RenderCommandArray cmds = ui_layout(state);
    if (state->model.dirty) model_recompute(state);
    ui_model_changed(state);
    js_set_cursor(state->ui.cursor);
    BeginDrawing();
    ClearBackground(gfx_color(COL_BG0));
    draw_sky(state);
    clay_render(state, cmds);
    ui_draw_overlay(state);
    EndDrawing();
}

int main(void)
{
    State *state = &g_state;
    state->running = 1;
    snprintf(state->version, sizeof state->version, "%s", BUILD_VERSION);
    mkdir(OUT_DIR, 0777);
    mkdir("/in", 0777);
    float v[INPUT_SLOTS] = { 0 };
    js_frame_input(v);
    // As sync_screen has it, before there is a window to resize
    float page_dpr = v[2] > 0.0f ? v[2] : 1.0f;
    float zoom = layout_zoom(v);
    state->screen.zoom = zoom;
    state->screen.dpr = page_dpr * zoom;
    state->screen.css_w = v[0] / zoom;
    state->screen.css_h = v[1] / zoom;
    state->screen.fb_w = (int) lroundf(v[0] * page_dpr);
    state->screen.fb_h = (int) lroundf(v[1] * page_dpr);
    SetTraceLogLevel(LOG_NONE);
    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(state->screen.fb_w, state->screen.fb_h, "FrontierSat Mission Planner");
    gfx_fonts_init(state);
    Clay_SetMaxElementCount(CLAY_MAX_ELEMENTS);
    uint32_t mem = Clay_MinMemorySize();
    Clay_Arena arena = Clay_CreateArenaWithCapacityAndMemory(mem, malloc(mem));
    Clay_Initialize(arena, (Clay_Dimensions) { state->screen.css_w, state->screen.css_h }, (Clay_ErrorHandler) { clay_error, NULL });
    Clay_SetMeasureTextFunction(clay_measure, state);
    model_init(state);
    ui_init(state);
    model_new_plan(state);
    model_recompute(state);
    double t = (double) now_ms();
    timeline_goto(state, t - 3600000.0, t + 11 * 3600000.0);
    js_fetch_tle(TLE_URL);
    emscripten_set_main_loop_arg(frame, state, 0, 1);
    return 0;
}
