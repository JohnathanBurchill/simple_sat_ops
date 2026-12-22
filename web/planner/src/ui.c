#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "raylib.h"

#include "board.h"
#include "bridge.h"
#include "gfx.h"
#include "model.h"
#include "orbit.h"
#include "orbit3d.h"
#include "record.h"
#include "share.h"
#include "timeline.h"
#include "ui.h"
#include "version.h"

// One line under each kind of activity in the right-click menu
static const char *const KIND_BLURB[] = {
    "Unique tssent, and the ADCS orbit when the TLE is new",
    "The extended beacon on or off, its message",
    "Run mode, estimation, control, SD log",
    "Record the MPI over a region; fixed pointing or a yaw sweep",
    "The BESTXYZB ring, or a firehose session",
    "Set the boom camera up and take a picture",
    "Bulk downlink of a file, in requests",
    "One telecommand, once or at intervals",
};

// The kinds the simple view offers to add (PLAN_KINDS order); the pass
// preamble too, when the plan has none (simple_kind)
static const int SIMPLE_KIND[] = { 0, 0, 0, 1, 0, 1, 1, 1 };

// ---- frame arena and text --------------------------------------------------------------

static void *arena(State *state, int n)
{
    n = (n + 7) & ~7;
    if (state->ui.arena_used + n > UI_ARENA_BYTES) return NULL;
    void *p = state->ui.arena + state->ui.arena_used;
    state->ui.arena_used += n;
    return p;
}

static Clay_String str(State *state, const char *s)
{
    int n = (int) strlen(s);
    char *p = arena(state, n + 1);
    if (p == NULL) return CLAY_STRING("");
    memcpy(p, s, (size_t) n + 1);
    Clay_String r = { .isStaticallyAllocated = false, .length = n, .chars = p };
    return r;
}

static Clay_String strf(State *state, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static Clay_String strf(State *state, const char *fmt, ...)
{
    char buf[2048];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    return str(state, buf);
}

static Clay_TextElementConfig *tc(int font, int size, Clay_Color c)
{
    return CLAY_TEXT_CONFIG({ .fontId = (uint16_t) font, .fontSize = (uint16_t) size, .textColor = c, .wrapMode = CLAY_TEXT_WRAP_NONE });
}

static Clay_TextElementConfig *tcw(int font, int size, Clay_Color c)
{
    return CLAY_TEXT_CONFIG({ .fontId = (uint16_t) font, .fontSize = (uint16_t) size, .textColor = c, .wrapMode = CLAY_TEXT_WRAP_WORDS, .lineHeight = (uint16_t) (size + 5) });
}

static void text(State *state, const char *s, int font, int size, Clay_Color c)
{
    CLAY_TEXT(str(state, s), tc(font, size, c));
}

static void text_wrap(State *state, const char *s, int font, int size, Clay_Color c)
{
    CLAY_TEXT(str(state, s), tcw(font, size, c));
}

static Custom *custom(State *state, CustomKind kind, int a, int b, float value, const char *s)
{
    Custom *c = arena(state, (int) sizeof(Custom));
    if (c == NULL) return NULL;
    memset(c, 0, sizeof *c);
    c->kind = kind;
    c->a = a;
    c->b = b;
    c->value = value;
    if (s) c->text = str(state, s).chars;
    return c;
}

void ui_toast(State *state, Clay_Color color, const char *fmt, ...)
{
    Ui *u = &state->ui;
    // Shift the older ones up; the newest goes last
    for (int i = 0; i < MAX_TOASTS - 1; i++) u->toasts[i] = u->toasts[i + 1];
    Toast *t = &u->toasts[MAX_TOASTS - 1];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(t->msg, sizeof t->msg, fmt, ap);
    va_end(ap);
    t->color = color;
    t->until_s = GetTime() + 3.2;
}

// ---- widgets ----------------------------------------------------------------------------

static int clicked(State *state, Clay_ElementId id)
{
    if (!state->in.pressed || state->in.taken) return 0;
    if (!Clay_PointerOver(id)) return 0;
    state->in.taken = 1;
    return 1;
}

static int hovered(State *state, Clay_ElementId id, Cursor cursor)
{
    int h = Clay_PointerOver(id);
    if (h) state->ui.cursor = cursor;
    return h;
}

static int button(State *state, Clay_ElementId id, const char *label, ButtonStyle style, int enabled)
{
    int hov = enabled && hovered(state, id, CURSOR_POINTER);
    Clay_Color bg = COL_NONE, fg = COL_TEXT, border = COL_BORDER;
    int h = style == BTN_SUBTLE ? 26 : 32;
    switch (style) {
        case BTN_PRIMARY:
            bg = hov ? col_mix(COL_ACCENT, COL_TEXT, 0.25f) : COL_ACCENT;
            fg = COL_ACCENT_INK;
            border = bg;
            break;
        case BTN_DANGER:
            bg = hov ? col_alpha(COL_DANGER, 0.25f) : col_alpha(COL_DANGER, 0.1f);
            fg = COL_ERROR;
            border = col_alpha(COL_DANGER, 0.5f);
            break;
        case BTN_SUBTLE:
            bg = hov ? COL_CARD_HI : COL_CARD;
            fg = COL_MUTED;
            border = COL_BORDER;
            break;
        default:
            bg = hov ? COL_CARD_HI : col_alpha(COL_CARD, 0.6f);
            border = hov ? COL_BORDER_HI : COL_BORDER;
            break;
    }
    if (!enabled) {
        bg = col_alpha(bg, 0.4f);
        fg = COL_FAINT;
        border = col_alpha(border, 0.4f);
    }
    CLAY(id, { .layout = { .sizing = { SZ_FIT, SZ_FIXED(h) }, .padding = { 12, 12, 0, 0 }, .childAlignment = { .x = CLAY_ALIGN_X_CENTER, .y = CLAY_ALIGN_Y_CENTER } },
               .backgroundColor = bg, .cornerRadius = CLAY_CORNER_RADIUS(7), .border = { .color = border, .width = CLAY_BORDER_OUTSIDE(1) } }) {
        text(state, label, style == BTN_PRIMARY ? FONT_SANS_BOLD : FONT_SANS_SEMI, style == BTN_SUBTLE ? FS_SMALL : FS_LABEL, fg);
    }
    return enabled && clicked(state, id);
}

// A subtle button with an arrow drawn in it, pointing along (dx, dy):
// the fonts have no arrows
static int arrow_button(State *state, Clay_ElementId id, int dx, int dy, int enabled)
{
    int hov = enabled && hovered(state, id, CURSOR_POINTER);
    Clay_Color bg = hov ? COL_CARD_HI : COL_CARD, border = COL_BORDER;
    if (!enabled) {
        bg = col_alpha(bg, 0.4f);
        border = col_alpha(border, 0.4f);
    }
    CLAY(id, { .layout = { .sizing = { SZ_FIXED(30), SZ_FIXED(26) } }, .backgroundColor = bg, .cornerRadius = CLAY_CORNER_RADIUS(7),
               .border = { .color = border, .width = CLAY_BORDER_OUTSIDE(1) } }) {
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_GROW } }, .custom = { .customData = custom(state, CUSTOM_ARROW, dx, dy, (float) enabled, NULL) } }) {}
    }
    return enabled && clicked(state, id);
}

static void spacer(void)
{
    CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIXED(1) } } }) {}
}

static void divider(void)
{
    CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIXED(1) } }, .backgroundColor = COL_BORDER }) {}
}

static void section(State *state, const char *title, const char *hint)
{
    CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .childGap = 6, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER }, .padding = { 2, 2, 4, 2 } } }) {
        text(state, title, FONT_SANS_BOLD, FS_TINY, COL_FAINT);
        spacer();
        if (hint) text(state, hint, FONT_SANS, FS_TINY, COL_FAINT);
    }
}

static int chip(State *state, Clay_ElementId id, Clay_Color dot, const char *label, int clickable)
{
    int hov = clickable && hovered(state, id, CURSOR_POINTER);
    CLAY(id, { .layout = { .sizing = { SZ_FIT, SZ_FIXED(30) }, .padding = { 10, 12, 0, 0 }, .childGap = 7, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } },
               .backgroundColor = hov ? COL_CARD_HI : COL_CARD, .cornerRadius = CLAY_CORNER_RADIUS(15), .border = { .color = col_alpha(dot, 0.45f), .width = CLAY_BORDER_OUTSIDE(1) } }) {
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(8), SZ_FIXED(8) } }, .backgroundColor = dot, .cornerRadius = CLAY_CORNER_RADIUS(4) }) {}
        text(state, label, FONT_SANS_SEMI, FS_SMALL, COL_TEXT);
    }
    return clickable && clicked(state, id);
}

static void ui_start_edit(State *state, EditTarget target, int field, const char *value)
{
    if (state->edit.target != EDIT_NONE) ui_stop_edit(state, 1);
    TextEdit *e = &state->edit;
    snprintf(e->buf, sizeof e->buf, "%s", value);
    e->len = (int) strlen(e->buf);
    e->caret = e->len;
    e->target = target;
    e->field = field;
    e->blink_t = GetTime();
    state->ui.field_err[0] = '\0';
    state->ui.field_err_index = -1;
}

void ui_stop_edit(State *state, int commit)
{
    TextEdit *e = &state->edit;
    if (e->target == EDIT_NONE) return;
    EditTarget target = e->target;
    e->target = EDIT_NONE;
    if (!commit) return;
    char err[256] = "";
    switch (target) {
        case EDIT_FIELD: {
            int act = state->ui.selected_act;
            if (act < 0 || act >= state->model.plan.n_act) break;
            const plan_activity_t *a = &state->model.plan.act[act];
            if (strcmp(a->val[e->field], e->buf) == 0) break;
            if (model_set_field(state, act, e->field, e->buf, err, sizeof err) != 0) {
                snprintf(state->ui.field_err, sizeof state->ui.field_err, "%s", err);
                state->ui.field_err_index = e->field;
            }
            break;
        }
        case EDIT_TITLE:
            snprintf(state->model.plan.title, sizeof state->model.plan.title, "%s", e->buf);
            state->model.dirty = 1;
            break;
        default:
            break;
    }
}

void ui_select(State *state, int act, int pass)
{
    ui_stop_edit(state, 1);
    if (act != state->ui.selected_act) state->ui.more_fields = 0;
    state->ui.selected_act = act;
    state->ui.selected_pass = pass;
    state->ui.enum_open_field = -1;
    state->ui.field_err[0] = '\0';
    state->ui.field_err_index = -1;
}

static void edit_box(State *state, Clay_ElementId id, EditTarget target, int field, const char *value, int mono)
{
    TextEdit *e = &state->edit;
    int editing = e->target == target && (target != EDIT_FIELD || e->field == field);
    int hov = hovered(state, id, CURSOR_TEXT);
    Custom *c = custom(state, CUSTOM_EDITBOX, editing, 0, (float) mono, editing ? e->buf : value);
    Clay_Color border = editing ? COL_ACCENT : hov ? COL_BORDER_HI : COL_BORDER;
    CLAY(id, { .layout = { .sizing = { SZ_GROW, SZ_FIXED(30) } }, .backgroundColor = editing ? COL_BG0 : hov ? COL_CARD_HI : COL_CARD,
               .cornerRadius = CLAY_CORNER_RADIUS(6), .border = { .color = border, .width = CLAY_BORDER_OUTSIDE(1) }, .custom = { .customData = c } }) {}
    if (clicked(state, id) && !editing) ui_start_edit(state, target, field, value);
}

static int toggle(State *state, Clay_ElementId id, int on)
{
    hovered(state, id, CURSOR_POINTER);
    Custom *c = custom(state, CUSTOM_TOGGLE, on, 0, 0, NULL);
    CLAY(id, { .layout = { .sizing = { SZ_FIXED(40), SZ_FIXED(22) } }, .custom = { .customData = c } }) {}
    return clicked(state, id);
}

// One of a row of choices, lit when chosen
static int seg_chip(State *state, Clay_ElementId id, const char *label, int on)
{
    int hov = hovered(state, id, CURSOR_POINTER);
    CLAY(id, { .layout = { .sizing = { SZ_FIT, SZ_FIXED(24) }, .padding = { 8, 8, 0, 0 }, .childAlignment = { .x = CLAY_ALIGN_X_CENTER, .y = CLAY_ALIGN_Y_CENTER } },
               .backgroundColor = on ? col_alpha(COL_ACCENT, 0.18f) : hov ? COL_CARD_HI : COL_CARD, .cornerRadius = CLAY_CORNER_RADIUS(6),
               .border = { .color = on ? col_alpha(COL_ACCENT, 0.7f) : COL_BORDER, .width = CLAY_BORDER_OUTSIDE(1) } }) {
        text(state, label, on ? FONT_SANS_BOLD : FONT_SANS_SEMI, FS_SMALL, on ? COL_ACCENT : COL_MUTED);
    }
    return clicked(state, id);
}

// Show the timeline (0), the 3D orbit (1) or the departures board (2)
static void set_view(State *state, int view)
{
    state->ui.menu_open = 0;
    state->o3.open = view == 1;
    if ((view == 2) != state->board.open) board_open(state, view == 2);
}

// Widths as Clay lays them out, to choose what shares a row: a label, a
// subtle button's (button) and a choice's (seg_chip, lit, the wider)
static float label_w(State *state, int font, int size, const char *s)
{
    return gfx_measure(state, font, size, s, (int) strlen(s));
}

static float subtle_w(State *state, const char *s)
{
    return label_w(state, FONT_SANS_SEMI, FS_SMALL, s) + 24;
}

static float seg_w(State *state, const char *s)
{
    return label_w(state, FONT_SANS_BOLD, FS_SMALL, s) + 16;
}

// ---- the simple and advanced views --------------------------------------------------------

static void set_simple(State *state, int simple)
{
    Ui *u = &state->ui;
    if (u->simple == simple) return;
    ui_stop_edit(state, 1);
    u->enum_open_field = -1;
    u->more_fields = 0;
    // The simple view has the timeline only
    set_view(state, 0);
    u->simple = simple;
    js_save_simple(simple);
}

// Whether the simple view offers a kind of activity to add
static int simple_kind(const State *state, int kind)
{
    if (SIMPLE_KIND[kind]) return 1;
    if (strcmp(PLAN_KINDS[kind]->name, "preamble") != 0) return 0;
    const plan_t *p = &state->model.plan;
    for (int i = 0; i < p->n_act; i++)
        if (p->act[i].kind == PLAN_KINDS[kind]) return 0;
    return 1;
}

static int is_val(const plan_activity_t *a, const char *key, const char *v)
{
    return strcmp(plan_get(a, key), v) == 0;
}

// Whether the simple view shows a field: the ones a plan usually sets, and
// only where the activity's other settings use them
static int simple_field(const plan_activity_t *a, const char *key)
{
    static const struct { const char *kind, *key; } MAIN[] = {
        { "preamble", "adcs_orbit" },
        { "beacon", "action" }, { "beacon", "at" },
        { "adcs", "at" }, { "adcs", "control" }, { "adcs", "angles" },
        { "mpi_run", "target" }, { "mpi_run", "start" }, { "mpi_run", "length" }, { "mpi_run", "pointing" },
        { "gnss", "action" }, { "gnss", "at" },
        { "camera", "at" }, { "camera", "light" },
        { "downlink", "file" }, { "downlink", "from" }, { "downlink", "to" },
        { "raw", "at" }, { "raw", "cmd" },
    };
    const char *k = a->kind->name;
    for (int i = 0; i < (int) (sizeof MAIN / sizeof MAIN[0]); i++)
        if (strcmp(MAIN[i].kind, k) == 0 && strcmp(MAIN[i].key, key) == 0) return 1;
    if (strcmp(k, "mpi_run") == 0) {
        double len = 0.0;
        plan_dur_s(plan_get(a, "length"), &len);
        if (strcmp(key, "hemi") == 0) return !is_val(a, "target", "time") && !is_val(a, "target", "umbra");
        if (strcmp(key, "stop") == 0) return len <= 0.0;
        if (strcmp(key, "angles") == 0) return is_val(a, "pointing", "fixed") || is_val(a, "pointing", "yaw_sweep");
        if (strcmp(key, "pitch_scan") == 0) return is_val(a, "pointing", "pitch_scan");
        if (strcmp(key, "yaw_sweep") == 0) return is_val(a, "pointing", "yaw_sweep");
    }
    if (strcmp(k, "beacon") == 0) {
        if (strcmp(key, "message") == 0) return is_val(a, "action", "message");
        if (strcmp(key, "interval_ms") == 0) return is_val(a, "action", "basic_interval");
    }
    if (strcmp(k, "gnss") == 0) {
        if (strcmp(key, "duration") == 0) return is_val(a, "action", "firehose");
        if (strcmp(key, "command") == 0) return is_val(a, "action", "command");
    }
    if (strcmp(k, "raw") == 0 && (strcmp(key, "end") == 0 || strcmp(key, "every") == 0)) return is_val(a, "mode", "interval");
    return 0;
}

// How many fields the simple view leaves out, and how many of those are
// not at their defaults. A time left out is one the activity does not use,
// and 'snapped' is a snap's own note.
static int simple_hidden(const plan_activity_t *a, int *changed)
{
    int n = 0;
    *changed = 0;
    for (int i = 0; i < a->kind->n_fields; i++) {
        const plan_field_t *f = &a->kind->fields[i];
        if (simple_field(a, f->key)) continue;
        n++;
        if (f->type != F_TIME && strcmp(f->key, "snapped") != 0 && strcmp(a->val[i], f->def) != 0) (*changed)++;
    }
    return n;
}

static float mode_switch_w(State *state)
{
    return seg_w(state, "Simple") + 3 + seg_w(state, "Advanced");
}

// The window's width less the view switch's: what the rest of the top bar
// has to fit in
static float bar_w(State *state)
{
    return state->screen.css_w - mode_switch_w(state) - 10;
}

// ---- top bar ----------------------------------------------------------------------------

static void top_bar(State *state)
{
    PlanModel *m = &state->model;
    Orbit *o = &state->orbit;
    CLAY(CLAY_ID("top"), { .layout = { .sizing = { SZ_GROW, SZ_FIXED(TOPBAR_H) }, .padding = { 16, GAP, 0, 0 }, .childGap = 10, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } } }) {
        CLAY(CLAY_ID("logo"), { .layout = { .sizing = { SZ_FIXED(34), SZ_FIXED(34) } }, .custom = { .customData = custom(state, CUSTOM_LOGO, 0, 0, 0, NULL) } }) {}
        // What fits shows: the narrower the window, the less of the bar;
        // the simple view has fewer buttons, and room to name them in full
        float w = bar_w(state);
        int simple = state->ui.simple;
        CLAY(CLAY_ID("brand"), { .layout = { .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 0 } }) {
            text(state, w >= 1180 ? "FrontierSat Mission Planner" : "FrontierSat", FONT_SANS_BOLD, FS_BIG, COL_TEXT);
            text(state, w >= 1500 ? "CTS-SAT-1  \xC2\xB7  plans for the RAO ground station" : "CTS-SAT-1 planner", FONT_SANS, FS_SMALL, COL_MUTED);
        }
        CLAY(CLAY_ID("modes"), { .layout = { .sizing = { SZ_FIT, SZ_FIT }, .childGap = 3 } }) {
            if (seg_chip(state, CLAY_ID("msimple"), "Simple", simple)) set_simple(state, 1);
            if (seg_chip(state, CLAY_ID("madv"), "Advanced", !simple)) set_simple(state, 0);
        }
        spacer();
        // The elements, and how old they are
        if (w < 1380) {
            // In the timeline's header instead
        } else if (o->loaded == 1) {
            double age_d = (double) (now_ms() - o->epoch_ms) / 86400000.0;
            Clay_Color c = age_d < 2 ? COL_OK : age_d < 5 ? COL_WARN : COL_ERROR;
            char e[32], s[96];
            fmt_utc(o->epoch_ms, "%d %b %H:%MZ", e, sizeof e);
            if (o->home) snprintf(s, sizeof s, "TLE %s  \xC2\xB7  %.1f d old", e, age_d);
            else snprintf(s, sizeof s, "TLE %s  \xC2\xB7  the nearest to an old week", e);
            if (!o->home) c = COL_UPLINK;
            chip(state, CLAY_ID("tlechip"), c, s, 0);
        } else {
            chip(state, CLAY_ID("tlechip"), o->loaded == 0 ? COL_FAINT : COL_ERROR, o->loaded == 0 ? "Loading TLE\xE2\x80\xA6" : "No TLE", 0);
        }
        if (m->plan.aos_ms) {
            char t[48], s[128], d[32];
            fmt_local(m->plan.aos_ms, "%a %d %b %H:%M L", t, sizeof t);
            fmt_dur((double) (m->plan.los_ms - m->plan.aos_ms) / 1000.0, d, sizeof d);
            int pi = orbit_pass_at(state, m->plan.aos_ms);
            if (pi >= 0 && w >= 1500) snprintf(s, sizeof s, "Uplink %s  \xC2\xB7  %.0f\xC2\xB0  \xC2\xB7  %s", t, o->passes[pi].max_el, d);
            else if (pi >= 0) snprintf(s, sizeof s, "Uplink %s  \xC2\xB7  %.0f\xC2\xB0", t, o->passes[pi].max_el);
            else snprintf(s, sizeof s, "Uplink %s", t);
            if (chip(state, CLAY_ID("upchip"), COL_UPLINK, s, 1)) timeline_goto(state, (double) m->plan.aos_ms - 20 * 60000.0, (double) m->plan.los_ms + 60 * 60000.0);
        } else {
            chip(state, CLAY_ID("upchip"), COL_FAINT, "No uplink pass", 0);
        }
        {
            char s[96];
            int bad = m->count[SEV_ERROR] + m->count[SEV_DANGER];
            Clay_Color c = m->count[SEV_DANGER] ? COL_DANGER : bad ? COL_ERROR : m->count[SEV_WARN] ? COL_WARN : COL_OK;
            if (bad) snprintf(s, sizeof s, "%d error%s  \xC2\xB7  %d warning%s", bad, bad == 1 ? "" : "s", m->count[SEV_WARN], m->count[SEV_WARN] == 1 ? "" : "s");
            else if (m->count[SEV_WARN]) snprintf(s, sizeof s, "No errors  \xC2\xB7  %d warning%s", m->count[SEV_WARN], m->count[SEV_WARN] == 1 ? "" : "s");
            else snprintf(s, sizeof s, "All checks pass");
            if (chip(state, CLAY_ID("checkchip"), c, s, 1)) state->ui.tab = TAB_FINDINGS;
        }
        if (w >= 1640) CLAY(CLAY_ID("clock"), { .layout = { .layoutDirection = CLAY_TOP_TO_BOTTOM, .padding = { 8, 8, 0, 0 }, .childAlignment = { .x = CLAY_ALIGN_X_RIGHT } } }) {
            char l[32], u[32];
            long long t = now_ms();
            fmt_local(t, "%H:%M:%S L", l, sizeof l);
            fmt_utc(t, "%H:%M:%SZ", u, sizeof u);
            text(state, l, FONT_MONO, FS_LABEL, COL_TEXT);
            text(state, u, FONT_MONO, FS_TINY, COL_MUTED);
        }
        if (button(state, CLAY_ID("bnew"), "New", BTN_GHOST, 1)) {
            if (m->plan.n_act > 1 && GetTime() > state->ui.new_armed_until) {
                state->ui.new_armed_until = GetTime() + 3.0;
                ui_toast(state, COL_WARN, "Click New again to drop this plan and start another");
            } else {
                ui_select(state, -1, -1);
                model_new_plan(state);
                state->ui.new_armed_until = 0;
                ui_toast(state, COL_OK, "Started a new plan");
            }
        }
        if (button(state, CLAY_ID("bopen"), "Open\xE2\x80\xA6", BTN_GHOST, 1)) js_pick_file();
        if (!simple && button(state, CLAY_ID("bcsv"), w >= 1380 ? "Team CSV" : "CSV", BTN_GHOST, m->plan.aos_ms != 0)) share_download_csv(state);
        if (button(state, CLAY_ID("bsheet"), simple || w >= 1380 ? "Copy table" : "Table", BTN_GHOST, m->plan.aos_ms != 0)) share_copy_sheet(state);
        state->ui.copy_ok[COPY_SLOT_SHEET] = m->plan.aos_ms != 0;
        if (!simple && button(state, CLAY_ID("bsheetv"), state->ui.sheet_open ? "Hide sheet" : "Sheet", BTN_GHOST, 1)) state->ui.sheet_open = !state->ui.sheet_open;
        if (button(state, CLAY_ID("bprev"), "Preview", BTN_GHOST, m->plan.aos_ms != 0)) ui_open_preview(state);
        if (button(state, CLAY_ID("bsave"), simple || w >= 1380 ? "Save agenda" : "Save", BTN_PRIMARY, m->plan.aos_ms != 0)) share_download_agenda(state);
        if (button(state, CLAY_ID("bhelp"), "?", BTN_GHOST, 1)) state->ui.modal = MODAL_HELP;
    }
}

// ---- left panel ---------------------------------------------------------------------------

static void pass_list(State *state)
{
    Orbit *o = &state->orbit;
    PlanModel *m = &state->model;
    section(state, "UPLINK PASSES", state->ui.simple ? "click to choose" : "double-click to choose");
    CLAY(CLAY_ID("passes"), { .layout = { .sizing = { SZ_GROW, SZ_GROW }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 2 },
                              .clip = { .vertical = true, .childOffset = Clay_GetScrollOffset() } }) {
        long long now = now_ms();
        int shown = 0;
        for (int i = 0; i < o->n_passes && shown < 60; i++) {
            const Pass *p = &o->passes[i];
            if (p->los_ms < now || p->max_el < MIN_UPLINK_EL) continue;
            shown++;
            Clay_ElementId id = CLAY_IDI("pass", i);
            int hov = hovered(state, id, CURSOR_POINTER);
            int up = m->plan.aos_ms && p->aos_ms / 1000 * 1000 == m->plan.aos_ms;
            int sel = state->ui.selected_pass == i;
            Clay_Color bg = up ? col_alpha(COL_UPLINK, 0.12f) : sel ? COL_CARD_HI : hov ? COL_CARD : COL_NONE;
            char day[32], hm[32], d[32], el[16];
            fmt_local(p->aos_ms, "%a %d %b", day, sizeof day);
            fmt_local(p->aos_ms, "%H:%M L", hm, sizeof hm);
            fmt_dur((double) (p->los_ms - p->aos_ms) / 1000.0, d, sizeof d);
            snprintf(el, sizeof el, "%.0f\xC2\xB0", p->max_el);
            CLAY(id, { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .padding = { 8, 10, 5, 5 }, .childGap = 10, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } },
                       .backgroundColor = bg, .cornerRadius = CLAY_CORNER_RADIUS(7),
                       .border = { .color = up ? col_alpha(COL_UPLINK, 0.6f) : sel ? COL_BORDER_HI : COL_NONE, .width = CLAY_BORDER_OUTSIDE(1) } }) {
                CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(86), SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM } }) {
                    text(state, day, FONT_SANS, FS_TINY, up ? COL_UPLINK : COL_MUTED);
                    text(state, hm, FONT_SANS_SEMI, FS_BODY, COL_TEXT);
                }
                CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 4 } }) {
                    text(state, d, FONT_SANS, FS_TINY, COL_MUTED);
                    CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIXED(5) } }, .custom = { .customData = custom(state, CUSTOM_ELBAR, up, 0, (float) p->max_el, NULL) } }) {}
                }
                text(state, el, FONT_SANS_BOLD, FS_BODY, up ? COL_UPLINK : COL_TEXT);
            }
            if (clicked(state, id)) {
                Timeline *tl = &state->tl;
                int dbl = tl->last_click_hit == HIT_PASS && tl->last_click_index == i && GetTime() - tl->last_click_s < 0.35;
                tl->last_click_hit = HIT_PASS;
                tl->last_click_index = i;
                tl->last_click_s = GetTime();
                // The simple view takes one click, and shows the plan again
                ui_select(state, -1, state->ui.simple ? -1 : i);
                if (state->ui.simple ? !up : dbl) {
                    model_set_uplink(state, p);
                    ui_toast(state, COL_UPLINK, "Uplink pass set: %s %s", day, hm);
                }
                double span = state->tl.goal_t1 - state->tl.goal_t0;
                if (span > 12 * 3600000.0) span = 6 * 3600000.0;
                timeline_goto(state, (double) p->peak_ms - span * 0.3, (double) p->peak_ms + span * 0.7);
            }
        }
        if (shown == 0 && o->loaded == 1 && !o->home) text_wrap(state, "An old week's orbit is loaded, to look back: Now brings back the passes to come", FONT_SANS, FS_SMALL, COL_FAINT);
        else if (shown == 0) text(state, o->loaded == 1 ? "No passes above 5\xC2\xB0 this week" : "Waiting for the TLE", FONT_SANS, FS_SMALL, COL_FAINT);
    }
}

static void left_panel(State *state)
{
    CLAY(CLAY_ID("left"), { .layout = { .sizing = { SZ_FIXED(state->ui.left_w), SZ_GROW }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .padding = { 10, 10, 10, 10 }, .childGap = 6 },
                            .backgroundColor = COL_PANEL, .cornerRadius = CLAY_CORNER_RADIUS(RADIUS), .border = { .color = COL_BORDER, .width = CLAY_BORDER_OUTSIDE(1) } }) {
        pass_list(state);
    }
}

// ---- timeline panel -------------------------------------------------------------------------

static void legend_dot(State *state, Clay_Color c, const char *label)
{
    CLAY_AUTO_ID({ .layout = { .childGap = 5, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } } }) {
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(10), SZ_FIXED(10) } }, .backgroundColor = c, .cornerRadius = CLAY_CORNER_RADIUS(3) }) {}
        text(state, label, FONT_SANS, FS_TINY, COL_MUTED);
    }
}

// A slider of whole numbers lo to hi, w wide: pressed anywhere along it,
// then dragged. *dragging keeps it held while the pointer strays off it.
static int slider(State *state, Clay_ElementId id, int value, int lo, int hi, float w, int *dragging)
{
    Input *in = &state->in;
    hovered(state, id, CURSOR_POINTER);
    if (*dragging) state->ui.cursor = CURSOR_GRABBING;
    CLAY(id, { .layout = { .sizing = { SZ_FIXED(w), SZ_FIXED(24) } }, .custom = { .customData = custom(state, CUSTOM_SLIDER, value, hi, (float) lo, NULL) } }) {}
    if (in->pressed && !in->taken && Clay_PointerOver(id)) {
        in->taken = 1;
        *dragging = 1;
    }
    if (!*dragging) return value;
    Clay_ElementData d = Clay_GetElementData(id);
    if (d.found && d.boundingBox.width > 2 * SLIDER_PAD) {
        float f = (in->x - d.boundingBox.x - SLIDER_PAD) / (d.boundingBox.width - 2 * SLIDER_PAD);
        if (f < 0) f = 0;
        if (f > 1) f = 1;
        value = lo + (int) lroundf(f * (float) (hi - lo));
    }
    if (!in->down) *dragging = 0;
    return value;
}

// The uplink moved to the previous (dir < 0) or next pass high enough to
// use. The view moves by as much, so a plan that counts from the pass
// stays in sight as it moves with it.
static void step_uplink(State *state, int dir)
{
    Orbit *o = &state->orbit;
    PlanModel *m = &state->model;
    long long now = now_ms();
    int cur = m->plan.aos_ms ? orbit_pass_at(state, m->plan.aos_ms) : -1;
    const Pass *p = NULL;
    if (cur < 0) {
        p = orbit_next_pass(state, now + DEFAULT_UPLINK_LEAD_MS, MIN_UPLINK_EL);
    } else {
        for (int i = cur + dir; i >= 0 && i < o->n_passes && p == NULL; i += dir)
            if (o->passes[i].max_el >= MIN_UPLINK_EL && o->passes[i].los_ms > now) p = &o->passes[i];
    }
    if (p == NULL) {
        ui_toast(state, COL_MUTED, "No %s pass above %.0f\xC2\xB0 this week", dir < 0 ? "earlier" : "later", MIN_UPLINK_EL);
        return;
    }
    long long old_los = m->plan.los_ms;
    model_set_uplink(state, p);
    if (old_los) {
        double d = (double) (m->plan.los_ms - old_los);
        timeline_goto(state, state->tl.goal_t0 + d, state->tl.goal_t1 + d);
    }
    char t[32];
    fmt_local(p->aos_ms, "%a %d %b %H:%M L", t, sizeof t);
    ui_toast(state, COL_UPLINK, "Uplink pass set: %s, %.0f\xC2\xB0", t, p->max_el);
}

// The middle panel's width
static float center_w(State *state)
{
    return state->screen.css_w - state->ui.left_w - state->ui.right_w - 4 * GAP;
}

static void o3_snaps(State *state)
{
    Orbit3d *v = &state->o3;
    text(state, "SNAP", FONT_SANS_BOLD, FS_TINY, COL_FAINT);
    CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(4), SZ_FIXED(1) } } }) {}
    for (int k = 0; k < SNAP_COUNT; k++)
        if (seg_chip(state, CLAY_IDI("snap", k), orbit3d_snap_label((SnapStep) k), (int) v->snap == k)) v->snap = (SnapStep) k;
}

// The arrows step the stretch shown an orbit; the slider sets how many
// orbits it covers, on from its first. Then the uplink pass, a step
// either way.
static void o3_steps(State *state, const char *uplink)
{
    PlanModel *m = &state->model;
    int loaded = state->orbit.loaded == 1;
    long long per = orbit3d_period_ms(state);
    text(state, "ORBITS", FONT_SANS_BOLD, FS_TINY, COL_FAINT);
    if (button(state, CLAY_ID("o3prev"), "\xE2\x80\xB9", BTN_SUBTLE, per > 0)) orbit3d_step(state, -1);
    if (button(state, CLAY_ID("o3next"), "\xE2\x80\xBA", BTN_SUBTLE, per > 0)) orbit3d_step(state, 1);
    int shown = orbit3d_orbits(state);
    int want = slider(state, CLAY_ID("o3count"), shown, 1, O3_MAX_ORBITS, 72, &state->ui.orbits_drag);
    if (per > 0 && want != shown) orbit3d_set_orbits(state, want);
    CLAY_TEXT(strf(state, "%d", want), tc(FONT_SANS_SEMI, FS_SMALL, COL_MUTED));
    CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(10), SZ_FIXED(1) } } }) {}
    text(state, "UPLINK", FONT_SANS_BOLD, FS_TINY, COL_FAINT);
    if (button(state, CLAY_ID("upprev"), "\xE2\x80\xB9", BTN_SUBTLE, loaded)) step_uplink(state, -1);
    text(state, uplink, FONT_SANS_SEMI, FS_SMALL, m->plan.aos_ms ? COL_UPLINK : COL_FAINT);
    if (button(state, CLAY_ID("upnext"), "\xE2\x80\xBA", BTN_SUBTLE, loaded)) step_uplink(state, 1);
}

// Under the 3D orbit view's header: what a time picked on the track snaps
// to, a step along the orbit, and the uplink pass, on one row when they
// fit and on two when they do not
static void orbit3d_bar(State *state)
{
    PlanModel *m = &state->model;
    char s[64] = "none";
    if (m->plan.aos_ms) {
        char t[32];
        fmt_local(m->plan.aos_ms, "%a %d %b %H:%M L", t, sizeof t);
        int pi = orbit_pass_at(state, m->plan.aos_ms);
        if (pi >= 0) snprintf(s, sizeof s, "%s  %.0f\xC2\xB0", t, state->orbit.passes[pi].max_el);
        else snprintf(s, sizeof s, "%s", t);
    }
    float snaps = label_w(state, FONT_SANS_BOLD, FS_TINY, "SNAP") + 8;
    for (int k = 0; k < SNAP_COUNT; k++) snaps += seg_w(state, orbit3d_snap_label((SnapStep) k)) + 4;
    float arrow = subtle_w(state, "\xE2\x80\xB9") + 4;
    float steps = label_w(state, FONT_SANS_BOLD, FS_TINY, "ORBITS") + 2 * arrow + 76 + label_w(state, FONT_SANS_SEMI, FS_SMALL, "88") + 18
                  + label_w(state, FONT_SANS_BOLD, FS_TINY, "UPLINK") + 2 * arrow + label_w(state, FONT_SANS_SEMI, FS_SMALL, s) + 8;
    int one_row = 24 + snaps + 16 + steps <= center_w(state);
    CLAY(CLAY_ID("o3bar"), { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .padding = { 14, 10, 6, 2 }, .childGap = 4, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } },
                             .clip = { .horizontal = true } }) {
        o3_snaps(state);
        if (one_row) {
            spacer();
            o3_steps(state, s);
        }
    }
    if (!one_row) {
        CLAY(CLAY_ID("o3bar2"), { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .padding = { 14, 10, 4, 2 }, .childGap = 4, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } },
                                  .clip = { .horizontal = true } }) {
            o3_steps(state, s);
        }
    }
}

// The header's buttons for the view shown (timeline_panel)
static void view_buttons(State *state, int o3, int bd, int north_up)
{
    // A switch: the Earth's axis held upright in the plane of the screen
    if (o3 && seg_chip(state, CLAY_ID("axisv"), "Axis vertical", state->o3.axis_lock)) orbit3d_set_axis_lock(state, !state->o3.axis_lock);
    if (o3 && button(state, CLAY_ID("sunleft"), "Sun at left", BTN_SUBTLE, state->orbit.loaded == 1)) orbit3d_sun_left(state);
    // Once the axis leans, a way to stand it up again
    if (north_up && button(state, CLAY_ID("northup"), "North up", BTN_SUBTLE, 1)) state->o3.cam_roll = 0.0;
    if (!bd && button(state, CLAY_ID("zfit"), "Fit plan", BTN_SUBTLE, 1)) timeline_fit_plan(state);
    if (!bd && button(state, CLAY_ID("zweek"), "Week", BTN_SUBTLE, state->orbit.loaded == 1)) timeline_goto(state, (double) state->orbit.t0_ms, (double) state->orbit.t1_ms);
    // The board, a pass's commands at a time
    if (bd) {
        CLAY_AUTO_ID({ .layout = { .childGap = 4, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } } }) {
            text(state, "PASS", FONT_SANS_BOLD, FS_TINY, COL_FAINT);
            CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(2), SZ_FIXED(1) } } }) {}
            if (arrow_button(state, CLAY_ID("bdup"), 0, -1, board_can_step(state, -1))) board_step_pass(state, -1);
            if (arrow_button(state, CLAY_ID("bddown"), 0, 1, board_can_step(state, 1))) board_step_pass(state, 1);
        }
    }
}

static void timeline_panel(State *state)
{
    PlanModel *m = &state->model;
    int bd = state->board.open;
    int o3 = state->o3.open && !bd;
    int simple = state->ui.simple;
    CLAY(CLAY_ID("tlpanel"), { .layout = { .sizing = { SZ_GROW, simple ? SZ_FIT : SZ_GROW }, .layoutDirection = CLAY_TOP_TO_BOTTOM },
                               .backgroundColor = COL_PANEL, .cornerRadius = CLAY_CORNER_RADIUS(RADIUS), .border = { .color = COL_BORDER, .width = CLAY_BORDER_OUTSIDE(1) } }) {
        float cw = center_w(state);
        // The header's row: the title, then the buttons, the view switch
        // last, where it stays as the view changes. This view's own buttons
        // drop to a row of their own when they do not fit beside the rest,
        // and the legend shows only where it fits.
        const char *title = m->plan.title[0] ? m->plan.title : "Untitled plan";
        int tle_chip = bar_w(state) < 1380 && state->orbit.loaded == 1;
        int north_up = o3 && !state->o3.axis_lock && fabs(state->o3.cam_roll) > 0.01;
        float row = 24 + fminf(label_w(state, FONT_SANS_BOLD, FS_TITLE, title), 220) + 12 + subtle_w(state, "Now") + 12;
        if (!simple) row += seg_w(state, "Timeline") + seg_w(state, "3D orbit") + seg_w(state, "Departures") + 6;
        if (tle_chip) row += label_w(state, FONT_SANS_SEMI, FS_SMALL, "TLE 10.0 d old") + 37 + 12;
        float own = 0;
        if (o3) own += seg_w(state, "Axis vertical") + subtle_w(state, "Sun at left") + 24;
        if (north_up) own += subtle_w(state, "North up") + 12;
        if (!bd) own += subtle_w(state, "Fit plan") + subtle_w(state, "Week") + 24;
        if (bd) own += label_w(state, FONT_SANS_BOLD, FS_TINY, "PASS") + 6 + 4 + 30 + 4 + 30 + 12;
        int own_below = row + own > cw;
        if (!own_below) row += own;
        static const char *const LEGEND[5] = { "cusp", "aurora", "STEVE", "umbra", "uplink" };
        float legend_w = 0;
        for (int k = 0; k < 5; k++) legend_w += label_w(state, FONT_SANS, FS_TINY, LEGEND[k]) + 15 + 12;
        int legend = cw >= 1000 && row + legend_w <= cw;
        CLAY(CLAY_ID("tlhead"), { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .padding = { 14, 10, 10, 2 }, .childGap = 6, .layoutDirection = CLAY_TOP_TO_BOTTOM } }) {
            CLAY(CLAY_ID("tlrow"), { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .childGap = 12, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } } }) {
                // A long title is cut short rather than push the buttons off
                CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT } }, .clip = { .horizontal = true } }) {
                    text(state, title, FONT_SANS_BOLD, FS_TITLE, COL_TEXT);
                }
                // The elements' age lives here when the top bar has no room
                if (tle_chip) {
                    double age_d = (double) (now_ms() - state->orbit.epoch_ms) / 86400000.0;
                    char s[48];
                    if (state->orbit.home) snprintf(s, sizeof s, "TLE %.1f d old", age_d);
                    else snprintf(s, sizeof s, "Old week's TLE");
                    chip(state, CLAY_ID("tlechip2"), !state->orbit.home ? COL_UPLINK : age_d < 2 ? COL_OK : age_d < 5 ? COL_WARN : COL_ERROR, s, 0);
                }
                if (legend) {
                    legend_dot(state, COL_CUSP, LEGEND[0]);
                    legend_dot(state, COL_AURORA, LEGEND[1]);
                    legend_dot(state, COL_STEVE, LEGEND[2]);
                    legend_dot(state, o3 || bd ? COL_TRACK_UMBRA : COL_UMBRA, LEGEND[3]);
                    legend_dot(state, COL_UPLINK, LEGEND[4]);
                }
                if (!own_below) view_buttons(state, o3, bd, north_up);
                if (button(state, CLAY_ID("znow"), "Now", BTN_SUBTLE, 1)) {
                    // This week's orbit again, after an old one
                    record_home(state);
                    // The globe turned to the satellite, where it is now
                    orbit3d_face_now(state);
                    if (bd) {
                        board_follow_now(state);
                    } else {
                        double span = state->tl.goal_t1 - state->tl.goal_t0;
                        double t = (double) now_ms();
                        timeline_goto(state, t - span * 0.2, t + span * 0.8);
                    }
                }
                if (!simple) CLAY(CLAY_ID("views"), { .layout = { .sizing = { SZ_FIT, SZ_FIT }, .childGap = 3 } }) {
                    if (seg_chip(state, CLAY_ID("vtl"), "Timeline", !o3 && !bd)) set_view(state, 0);
                    if (seg_chip(state, CLAY_ID("v3d"), "3D orbit", o3)) set_view(state, 1);
                    if (seg_chip(state, CLAY_ID("vbd"), "Departures", bd)) set_view(state, 2);
                }
            }
            if (own_below) {
                CLAY(CLAY_ID("tlrow2"), { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .childGap = 12, .childAlignment = { .x = CLAY_ALIGN_X_RIGHT, .y = CLAY_ALIGN_Y_CENTER } } }) {
                    view_buttons(state, o3, bd, north_up);
                }
            }
            // An old week's orbit, loaded to look back at the record
            if (state->orbit.loaded == 1 && !state->orbit.home) {
                char a[40], b[40], e[40], s[240];
                fmt_local(state->orbit.t0_ms, "%a %d %b", a, sizeof a);
                fmt_local(state->orbit.t1_ms, "%a %d %b", b, sizeof b);
                fmt_utc(state->orbit.epoch_ms, "%d %b %H:%MZ", e, sizeof e);
                snprintf(s, sizeof s, "Looking back: the orbit from %s to %s, from the TLE of %s, the nearest to it \xC2\xB7 Now brings back this week", a, b, e);
                text_wrap(state, s, FONT_SANS_SEMI, FS_TINY, COL_UPLINK);
            }
            // What the view does, across the panel's width
            if (bd)
                text_wrap(state, "What was sent and what is to come: each command once \xC2\xB7 scroll or drag back for the past \xC2\xB7 hover a row for the whole command \xC2\xB7 click it to show it on the timeline and the globe", FONT_SANS, FS_TINY, COL_FAINT);
            else if (o3)
                text_wrap(state, "Right-click the track to add an activity there, at the snapped time \xC2\xB7 shift-drag an activity to move it along the track \xC2\xB7 hover a command's label for the whole command \xC2\xB7 drag to turn the globe \xC2\xB7 scroll to zoom where the pointer is \xC2\xB7 scroll sideways or with shift to move along the orbit \xC2\xB7 double-click a pass to make it the uplink", FONT_SANS, FS_TINY, COL_FAINT);
            else if (simple)
                text_wrap(state, "Click a block to change it \xC2\xB7 drag it to move it \xC2\xB7 right-click to add something at that time \xC2\xB7 scroll to zoom \xC2\xB7 drag to pan", FONT_SANS, FS_TINY, COL_FAINT);
            else
                text_wrap(state, "Right-click to add an activity there \xC2\xB7 scroll to zoom \xC2\xB7 drag to pan \xC2\xB7 drag a block to move it \xC2\xB7 select an MPI run, then click a crossing to snap it", FONT_SANS, FS_TINY, COL_FAINT);
        }
        if (bd) {
            CLAY(CLAY_ID("board"), { .layout = { .sizing = { SZ_GROW, SZ_GROW } }, .custom = { .customData = custom(state, CUSTOM_BOARD, 0, 0, 0, NULL) } }) {}
        } else if (o3) {
            orbit3d_bar(state);
            CLAY(CLAY_ID("orbit3d"), { .layout = { .sizing = { SZ_GROW, SZ_GROW } }, .custom = { .customData = custom(state, CUSTOM_ORBIT3D, 0, 0, 0, NULL) } }) {}
        } else {
            CLAY(CLAY_ID("timeline"), { .layout = { .sizing = { SZ_GROW, simple ? SZ_FIXED(SIMPLE_TIMELINE_H) : SZ_GROW } }, .custom = { .customData = custom(state, CUSTOM_TIMELINE, 0, 0, 0, NULL) } }) {}
        }
    }
    if (bd) {
        Board *b = &state->board;
        if (b->dragging) state->ui.cursor = CURSOR_GRABBING;
        else if (b->hover >= 0) state->ui.cursor = CURSOR_POINTER;
        return;
    }
    if (o3) {
        Orbit3d *v = &state->o3;
        if (v->drag == O3_DRAG_TURN || v->drag == O3_DRAG_MOVE) state->ui.cursor = CURSOR_GRABBING;
        else if (v->hover_act >= 0 && state->in.shift) state->ui.cursor = CURSOR_GRAB;
        else if (v->hover_act >= 0 || v->hover_cmd >= 0 || v->hover_track) state->ui.cursor = CURSOR_POINTER;
        return;
    }
    Timeline *tl = &state->tl;
    if (tl->hover == HIT_ACT) state->ui.cursor = CURSOR_GRAB;
    if (tl->drag == DRAG_MOVE_ACT || tl->drag == DRAG_PAN || tl->drag == DRAG_OVERVIEW) state->ui.cursor = CURSOR_GRABBING;
    else if (tl->hover == HIT_PASS || tl->hover == HIT_FINDING) state->ui.cursor = CURSOR_POINTER;
    else if ((tl->hover == HIT_XING || tl->hover == HIT_SHADOW) && state->ui.selected_act >= 0 && state->ui.selected_act < m->plan.n_act
             && strcmp(m->plan.act[state->ui.selected_act].kind->name, "mpi_run") == 0)
        state->ui.cursor = CURSOR_POINTER;
}

// ---- bottom panel -------------------------------------------------------------------------

static void findings_list(State *state)
{
    PlanModel *m = &state->model;
    if (m->findings.n == 0) {
        text(state, "Nothing to report: the agenda passes every check.", FONT_SANS, FS_BODY, COL_OK);
        return;
    }
    for (int i = 0; i < m->findings.n; i++) {
        const plan_finding_t *f = &m->findings.v[i];
        Clay_Color c = f->sev >= SEV_DANGER ? COL_DANGER : f->sev >= SEV_ERROR ? COL_ERROR : f->sev >= SEV_WARN ? COL_WARN : COL_INFO;
        Clay_ElementId id = CLAY_IDI("find", i);
        int hov = hovered(state, id, CURSOR_POINTER);
        CLAY(id, { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .padding = { 8, 8, 5, 5 }, .childGap = 10 }, .backgroundColor = hov ? COL_CARD : COL_NONE, .cornerRadius = CLAY_CORNER_RADIUS(6) }) {
            CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(64), SZ_FIXED(20) }, .childAlignment = { .x = CLAY_ALIGN_X_CENTER, .y = CLAY_ALIGN_Y_CENTER } },
                           .backgroundColor = col_alpha(c, 0.15f), .cornerRadius = CLAY_CORNER_RADIUS(5), .border = { .color = col_alpha(c, 0.5f), .width = CLAY_BORDER_OUTSIDE(1) } }) {
                text(state, plan_sev_label(f->sev), FONT_SANS_BOLD, FS_TINY, c);
            }
            CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 2 } }) {
                char head[160] = "";
                int k = snprintf(head, sizeof head, "%s", f->code);
                if (f->act >= 0 && f->act < m->plan.n_act) k += snprintf(head + k, sizeof head - (size_t) k, "  \xC2\xB7  %s #%d", m->plan.act[f->act].kind->title, f->act + 1);
                if (f->t_ms) {
                    char t[32];
                    fmt_local(f->t_ms, "%a %H:%M:%S L", t, sizeof t);
                    snprintf(head + k, sizeof head - (size_t) k, "  \xC2\xB7  %s", t);
                }
                text(state, head, FONT_MONO, FS_TINY, COL_MUTED);
                text_wrap(state, f->msg, FONT_SANS, FS_LABEL, COL_TEXT);
            }
        }
        if (clicked(state, id)) {
            if (f->act >= 0 && f->act < m->plan.n_act) ui_select(state, f->act, -1);
            if (f->t_ms) {
                double span = state->tl.goal_t1 - state->tl.goal_t0;
                if (span > 6 * 3600000.0) span = 2 * 3600000.0;
                timeline_goto(state, (double) f->t_ms - span / 2, (double) f->t_ms + span / 2);
            }
        }
    }
}

static void bottom_panel(State *state)
{
    PlanModel *m = &state->model;
    Ui *u = &state->ui;
    // Shorter on a short page, to leave the view above it room
    float h = fminf(BOTTOM_H, fmaxf(180.0f, 0.3f * state->screen.css_h));
    CLAY(CLAY_ID("bottom"), { .layout = { .sizing = { SZ_GROW, SZ_FIXED(h) }, .layoutDirection = CLAY_TOP_TO_BOTTOM },
                              .backgroundColor = COL_PANEL, .cornerRadius = CLAY_CORNER_RADIUS(RADIUS), .border = { .color = COL_BORDER, .width = CLAY_BORDER_OUTSIDE(1) } }) {
        CLAY(CLAY_ID("tabs"), { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .padding = { 10, 10, 8, 6 }, .childGap = 4, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } } }) {
            for (int t = 0; t < TAB_COUNT; t++) {
                char label[64];
                if (t == TAB_AGENDA) snprintf(label, sizeof label, "Agenda  %d", m->entries.n);
                else if (t == TAB_FINDINGS) snprintf(label, sizeof label, "Findings  %d", m->findings.n);
                else snprintf(label, sizeof label, m->hold[0] ? "Agenda file  \xC2\xB7  held" : "Agenda file");
                Clay_ElementId id = CLAY_IDI("tab", t);
                int on = u->tab == (BottomTab) t;
                int hov = hovered(state, id, CURSOR_POINTER);
                CLAY(id, { .layout = { .sizing = { SZ_FIT, SZ_FIXED(28) }, .padding = { 12, 12, 0, 0 }, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } },
                           .backgroundColor = on ? COL_CARD_HI : hov ? COL_CARD : COL_NONE, .cornerRadius = CLAY_CORNER_RADIUS(7) }) {
                    text(state, label, on ? FONT_SANS_BOLD : FONT_SANS_SEMI, FS_LABEL, on ? COL_TEXT : COL_MUTED);
                }
                if (clicked(state, id)) u->tab = (BottomTab) t;
            }
            spacer();
            if (u->tab != TAB_FINDINGS) {
                char nm[96];
                snprintf(nm, sizeof nm, u->tab == TAB_AGENDA ? "table and commands" : "%s_agenda.txt", m->name);
                text(state, nm, FONT_MONO, FS_TINY, COL_FAINT);
                if (button(state, CLAY_ID("bcopy"), "Copy", BTN_SUBTLE, 1)) share_copy_text(state, u->tab == TAB_AGENDA ? 0 : 1);
                u->copy_ok[COPY_SLOT_TEXT] = 1;
            }
        }
        divider();
        CLAY(CLAY_ID("bview"), { .layout = { .sizing = { SZ_GROW, SZ_GROW }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .padding = { 8, 8, 6, 6 }, .childGap = 2 },
                                 .clip = { .horizontal = true, .vertical = true, .childOffset = Clay_GetScrollOffset() } }) {
            if (u->tab == TAB_FINDINGS) {
                findings_list(state);
            } else if (u->tab == TAB_AGENDA && m->build_err[0]) {
                text_wrap(state, "The plan does not build, so there is no agenda yet:", FONT_SANS_SEMI, FS_BODY, COL_ERROR);
                text_wrap(state, m->build_err, FONT_MONO, FS_SMALL, COL_TEXT);
            } else {
                int which = u->tab == TAB_AGENDA ? 0 : 1;
                int lines = which == 0 ? u->agenda_lines : u->file_lines;
                // As wide as its longest line, so the view scrolls sideways
                int cols = which == 0 ? u->agenda_cols : u->file_cols;
                float tw = TEXT_GUTTER_W + 24 + (float) cols * gfx_measure(state, FONT_MONO, FS_SMALL, "0", 1);
                CLAY(CLAY_IDI("textview", which), { .layout = { .sizing = { CLAY_SIZING_GROW(tw), SZ_FIXED((float) (lines * TEXT_LINE_H + 8)) } },
                                                     .custom = { .customData = custom(state, CUSTOM_TEXTVIEW, which, 0, 0, NULL) } }) {}
            }
        }
    }
}

// ---- the simple view's plan list ------------------------------------------------------------

// What an activity does, in a line. Returns 0 when it still lacks
// something it needs, which out then says.
static int act_detail(const plan_activity_t *a, char *out, int n)
{
    const char *k = a->kind->name;
    if (strcmp(k, "preamble") == 0) {
        snprintf(out, (size_t) n, "Set-up at the start of the pass");
    } else if (strcmp(k, "mpi_run") == 0) {
        const char *tg = plan_get(a, "target"), *pt = plan_get(a, "pointing");
        double len = 0.0;
        char d[32] = "until Stop", where[32] = "", point[64] = "no pointing";
        if (plan_dur_s(plan_get(a, "length"), &len) == 0 && len > 0.0) fmt_dur(len, d, sizeof d);
        if (strcmp(tg, "umbra") == 0) snprintf(where, sizeof where, "umbra  \xC2\xB7  ");
        else if (strcmp(tg, "time") != 0) snprintf(where, sizeof where, "%s %s  \xC2\xB7  ", tg, plan_get(a, "hemi"));
        if (strcmp(pt, "fixed") == 0) snprintf(point, sizeof point, "pointed at %.40s", plan_get(a, "angles"));
        else if (strcmp(pt, "pitch_scan") == 0) snprintf(point, sizeof point, "pitch scan");
        else if (strcmp(pt, "yaw_sweep") == 0) snprintf(point, sizeof point, "yaw sweep %.40s", plan_get(a, "yaw_sweep"));
        snprintf(out, (size_t) n, "%s%s  \xC2\xB7  %s", where, d, point);
    } else if (strcmp(k, "camera") == 0) {
        const char *l = plan_get(a, "light");
        snprintf(out, (size_t) n, "%s", l[0] == 'd' ? "Day light" : l[0] == 'm' ? "Medium light" : l[0] == 'n' ? "Night" : "Light setting s");
    } else if (strcmp(k, "downlink") == 0) {
        const char *f = plan_get(a, "file");
        snprintf(out, (size_t) n, "%s", f[0] ? f : "Which file? Click to say");
        return f[0] != '\0';
    } else if (strcmp(k, "raw") == 0) {
        const char *c = plan_get(a, "cmd");
        int blank = c[0] == '\0' || strcmp(c, "CTS1+") == 0;
        snprintf(out, (size_t) n, "%s", blank ? "Which command? Click to say" : c);
        return !blank;
    } else if (strcmp(k, "adcs") == 0) {
        // What it sets: the choices not left at "keep", and the angles
        int o = 0;
        out[0] = '\0';
        for (int i = 0; i < a->kind->n_fields && o < n; i++) {
            const plan_field_t *f = &a->kind->fields[i];
            int angles = strcmp(f->key, "angles") == 0;
            if (angles ? a->val[i][0] == '\0' : f->type != F_ENUM || strcmp(a->val[i], "keep") == 0) continue;
            o += snprintf(out + o, (size_t) (n - o), "%s%s %s", o ? "  \xC2\xB7  " : "", f->label, a->val[i]);
        }
        if (o == 0) snprintf(out, (size_t) n, "Sets nothing yet");
        return o > 0;
    } else {
        timeline_act_label(a, out, n);
    }
    return 1;
}

// One activity: when it starts, what it is and does, and the worst of what
// the checks say of it. Returns 1 when clicked.
static int plan_card(State *state, int act)
{
    PlanModel *m = &state->model;
    const plan_activity_t *a = &m->plan.act[act];
    Clay_Color kc = kind_color(kind_index(a->kind));
    Clay_ElementId id = CLAY_IDI("card", act);
    int hov = hovered(state, id, CURSOR_POINTER);
    int sel = state->ui.selected_act == act;
    // No time: it counts from an uplink pass not chosen yet
    char when[40] = "No time yet", rel[48] = "", what[PLAN_VAL_MAX];
    long long t = model_act_start(state, act);
    if (t) {
        fmt_local(t, "%a %H:%M:%S L", when, sizeof when);
        // What runs on arrival is placed at the uplink's AOS
        if (t == m->plan.aos_ms) snprintf(rel, sizeof rel, "on arrival");
        else if (m->plan.los_ms) fmt_relative("los", t - m->plan.los_ms, rel, sizeof rel);
    }
    int ready = act_detail(a, what, sizeof what);
    int bad = 0, warn = 0;
    for (int i = 0; i < m->findings.n; i++) {
        if (m->findings.v[i].act != act) continue;
        if (m->findings.v[i].sev >= SEV_ERROR) bad++;
        else if (m->findings.v[i].sev == SEV_WARN) warn++;
    }
    CLAY(id, { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .padding = { 10, 12, 7, 7 }, .childGap = 12, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } },
               .backgroundColor = sel ? COL_CARD_HI : hov ? COL_CARD : COL_NONE, .cornerRadius = CLAY_CORNER_RADIUS(8),
               .border = { .color = sel ? col_alpha(kc, 0.8f) : COL_BORDER, .width = CLAY_BORDER_OUTSIDE(1) } }) {
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(108), SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 2 } }) {
            text(state, when, FONT_SANS_SEMI, FS_LABEL, COL_TEXT);
            text(state, rel, FONT_MONO, FS_TINY, COL_FAINT);
        }
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(46), SZ_FIXED(26) }, .childAlignment = { .x = CLAY_ALIGN_X_CENTER, .y = CLAY_ALIGN_Y_CENTER } },
                       .backgroundColor = col_alpha(kc, 0.16f), .cornerRadius = CLAY_CORNER_RADIUS(6), .border = { .color = col_alpha(kc, 0.55f), .width = CLAY_BORDER_OUTSIDE(1) } }) {
            text(state, kind_short(kind_index(a->kind)), FONT_SANS_BOLD, FS_TINY, kc);
        }
        // The second line is drawn cut to fit. A clip here would do it too,
        // but Clay ends an off-screen element's clip without having begun
        // it, which would undo the list's own.
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 2 } }) {
            text(state, a->kind->title, FONT_SANS_BOLD, FS_LABEL, COL_TEXT);
            CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIXED(FS_SMALL + 2) } }, .custom = { .customData = custom(state, CUSTOM_TEXT_FIT, ready, 0, 0, what) } }) {}
        }
        if (bad) CLAY_TEXT(strf(state, "%d error%s", bad, bad == 1 ? "" : "s"), tc(FONT_SANS_SEMI, FS_SMALL, COL_ERROR));
        else if (warn) CLAY_TEXT(strf(state, "%d warning%s", warn, warn == 1 ? "" : "s"), tc(FONT_SANS_SEMI, FS_SMALL, COL_WARN));
    }
    return clicked(state, id);
}

// Add an activity at its kind's own time after the uplink pass, select it
// and bring the whole plan into view
static void add_simple(State *state, int kind)
{
    char err[200] = "";
    int i = model_add_activity(state, kind, 0, err, sizeof err);
    if (i < 0) {
        ui_toast(state, COL_ERROR, "%s", err);
        return;
    }
    ui_select(state, i, -1);
    state->ui.tab = TAB_AGENDA;
    model_recompute(state);
    timeline_fit_plan(state);
    ui_toast(state, kind_color(kind), "Added %s: set it up on the right", PLAN_KINDS[kind]->title);
}

// Under the simple view's timeline: what to add, and the plan in the order
// it starts, or what the checks found
static void plan_panel(State *state)
{
    PlanModel *m = &state->model;
    Ui *u = &state->ui;
    int add = -1, pick = -1, n = m->plan.n_act, checks = u->tab == TAB_FINDINGS;
    CLAY(CLAY_ID("plan"), { .layout = { .sizing = { SZ_GROW, SZ_GROW }, .layoutDirection = CLAY_TOP_TO_BOTTOM },
                            .backgroundColor = COL_PANEL, .cornerRadius = CLAY_CORNER_RADIUS(RADIUS), .border = { .color = COL_BORDER, .width = CLAY_BORDER_OUTSIDE(1) } }) {
        CLAY(CLAY_ID("plantabs"), { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .padding = { 10, 10, 8, 6 }, .childGap = 4, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } } }) {
            for (int t = 0; t < 2; t++) {
                Clay_ElementId id = CLAY_IDI("ptab", t);
                int on = checks == t, hov = hovered(state, id, CURSOR_POINTER);
                CLAY(id, { .layout = { .sizing = { SZ_FIT, SZ_FIXED(28) }, .padding = { 12, 12, 0, 0 }, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } },
                           .backgroundColor = on ? COL_CARD_HI : hov ? COL_CARD : COL_NONE, .cornerRadius = CLAY_CORNER_RADIUS(7) }) {
                    CLAY_TEXT(strf(state, t == 0 ? "Plan  %d" : "Checks  %d", t == 0 ? n : m->findings.n), tc(on ? FONT_SANS_BOLD : FONT_SANS_SEMI, FS_LABEL, on ? COL_TEXT : COL_MUTED));
                }
                if (clicked(state, id)) u->tab = t == 0 ? TAB_AGENDA : TAB_FINDINGS;
            }
        }
        CLAY(CLAY_ID("planadd"), { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .padding = { 14, 10, 0, 8 }, .childGap = 6, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } } }) {
            text(state, "ADD", FONT_SANS_BOLD, FS_TINY, COL_FAINT);
            for (int k = 0; k < PLAN_KIND_COUNT; k++)
                if (simple_kind(state, k) && button(state, CLAY_IDI("padd", k), PLAN_KINDS[k]->title, BTN_SUBTLE, m->plan.aos_ms != 0)) add = k;
        }
        divider();
        CLAY(CLAY_ID("cards"), { .layout = { .sizing = { SZ_GROW, SZ_GROW }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .padding = { 10, 10, 8, 8 }, .childGap = 6 },
                                 .clip = { .vertical = true, .childOffset = Clay_GetScrollOffset() } }) {
            int *order = checks ? NULL : arena(state, (n ? n : 1) * (int) sizeof *order);
            if (checks) findings_list(state);
            else if (n == 0) text(state, "Nothing planned yet: add something above.", FONT_SANS, FS_BODY, COL_FAINT);
            for (int i = 0; i < n && order; i++) {
                long long t = model_act_start(state, i);
                int k = i;
                for (; k > 0 && model_act_start(state, order[k - 1]) > t; k--) order[k] = order[k - 1];
                order[k] = i;
            }
            for (int i = 0; i < n && order; i++)
                if (plan_card(state, order[i])) pick = order[i];
        }
    }
    // Once the panel is laid out: both change what it was drawn from
    if (pick >= 0) ui_select(state, pick, -1);
    if (add >= 0) add_simple(state, add);
}

// ---- inspector ----------------------------------------------------------------------------

static void resolved_time(State *state, const char *v)
{
    long long t;
    char err[200];
    if (plan_time_ms(&state->model.plan, v, &t, err, sizeof err) != 0) return;
    char s[96];
    if (t == 0) {
        snprintf(s, sizeof s, "runs on arrival, during the uplink");
    } else {
        char l[40], u[32];
        fmt_local(t, "%a %d %b %H:%M:%S L", l, sizeof l);
        fmt_utc(t, "%H:%M:%SZ", u, sizeof u);
        snprintf(s, sizeof s, "%s  \xC2\xB7  %s", l, u);
    }
    text(state, s, FONT_MONO, FS_TINY, COL_MUTED);
}

static void enum_control(State *state, int act, int i, const plan_field_t *f, const char *v)
{
    int n = 0;
    while (f->names[n]) n++;
    char err[200] = "";
    if (n <= 4) {
        CLAY(CLAY_IDI("fseg", i), { .layout = { .sizing = { SZ_GROW, SZ_FIXED(30) }, .padding = { 3, 3, 3, 3 }, .childGap = 3 }, .backgroundColor = COL_BG0, .cornerRadius = CLAY_CORNER_RADIUS(7),
                                    .border = { .color = COL_BORDER, .width = CLAY_BORDER_OUTSIDE(1) } }) {
            for (int k = 0; k < n; k++) {
                Clay_ElementId id = CLAY_IDI("fopt", i * 32 + k);
                int on = strcmp(v, f->names[k]) == 0;
                int hov = hovered(state, id, CURSOR_POINTER);
                CLAY(id, { .layout = { .sizing = { SZ_GROW, SZ_GROW }, .childAlignment = { .x = CLAY_ALIGN_X_CENTER, .y = CLAY_ALIGN_Y_CENTER } },
                           .backgroundColor = on ? col_alpha(COL_ACCENT, 0.22f) : hov ? COL_CARD : COL_NONE, .cornerRadius = CLAY_CORNER_RADIUS(5),
                           .border = { .color = on ? col_alpha(COL_ACCENT, 0.7f) : COL_NONE, .width = CLAY_BORDER_OUTSIDE(1) } }) {
                    text(state, f->names[k], on ? FONT_SANS_BOLD : FONT_SANS_SEMI, FS_SMALL, on ? COL_TEXT : COL_MUTED);
                }
                if (clicked(state, id) && !on) model_set_field(state, act, i, f->names[k], err, sizeof err);
            }
        }
        return;
    }
    Clay_ElementId id = CLAY_IDI("fdd", i);
    int open = state->ui.enum_open_field == i;
    int hov = hovered(state, id, CURSOR_POINTER);
    CLAY(id, { .layout = { .sizing = { SZ_GROW, SZ_FIXED(30) }, .padding = { 10, 10, 0, 0 }, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } },
               .backgroundColor = hov || open ? COL_CARD_HI : COL_CARD, .cornerRadius = CLAY_CORNER_RADIUS(6), .border = { .color = open ? COL_ACCENT : COL_BORDER, .width = CLAY_BORDER_OUTSIDE(1) } }) {
        text(state, v, FONT_SANS_SEMI, FS_LABEL, COL_TEXT);
        spacer();
        text(state, open ? "close" : "change", FONT_SANS, FS_TINY, COL_FAINT);
    }
    if (clicked(state, id)) state->ui.enum_open_field = open ? -1 : i;
    if (!open) return;
    CLAY(CLAY_IDI("fddlist", i), { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .padding = { 3, 3, 3, 3 }, .childGap = 1 },
                                   .backgroundColor = COL_BG0, .cornerRadius = CLAY_CORNER_RADIUS(7), .border = { .color = COL_BORDER_HI, .width = CLAY_BORDER_OUTSIDE(1) } }) {
        for (int k = 0; k < n; k++) {
            Clay_ElementId oid = CLAY_IDI("fddo", i * 32 + k);
            int on = strcmp(v, f->names[k]) == 0;
            int oh = hovered(state, oid, CURSOR_POINTER);
            CLAY(oid, { .layout = { .sizing = { SZ_GROW, SZ_FIXED(26) }, .padding = { 8, 8, 0, 0 }, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } },
                        .backgroundColor = on ? col_alpha(COL_ACCENT, 0.2f) : oh ? COL_CARD_HI : COL_NONE, .cornerRadius = CLAY_CORNER_RADIUS(5) }) {
                text(state, f->names[k], on ? FONT_SANS_BOLD : FONT_SANS, FS_LABEL, on ? COL_TEXT : COL_MUTED);
            }
            if (clicked(state, oid)) {
                model_set_field(state, act, i, f->names[k], err, sizeof err);
                state->ui.enum_open_field = -1;
            }
        }
    }
}

static void field_row(State *state, int act, int i)
{
    const plan_activity_t *a = &state->model.plan.act[act];
    const plan_field_t *f = &a->kind->fields[i];
    char v[PLAN_VAL_MAX];
    snprintf(v, sizeof v, "%s", a->val[i]);
    Ui *u = &state->ui;
    // The help is a tooltip over the field's name, after the pointer has
    // rested there a while, so nothing below it moves
    Clay_ElementId lid = CLAY_IDI("flabel", i);
    int on_label = Clay_PointerOver(lid);
    if (on_label) u->tip_now = i;
    int tip = on_label && u->tip_field == i && GetTime() - u->tip_since >= HELP_TIP_DELAY_S && f->help && f->help[0];
    CLAY(CLAY_IDI("frow", i), { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 4 } }) {
        CLAY(lid, { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } } }) {
            text(state, f->label, FONT_SANS_SEMI, FS_SMALL, tip ? COL_TEXT : COL_MUTED);
            spacer();
            if (!u->simple) text(state, f->key, FONT_MONO, FS_TINY, COL_FAINT);
            if (tip) {
                CLAY(CLAY_IDI("ftip", i), { .layout = { .sizing = { SZ_FIXED(u->right_w - 36), SZ_FIT }, .padding = { 10, 10, 7, 8 } },
                                            .backgroundColor = { 16, 24, 44, 250 }, .cornerRadius = CLAY_CORNER_RADIUS(8),
                                            .border = { .color = COL_BORDER_HI, .width = CLAY_BORDER_OUTSIDE(1) },
                                            .floating = { .attachTo = CLAY_ATTACH_TO_PARENT,
                                                          .attachPoints = { .element = CLAY_ATTACH_POINT_LEFT_BOTTOM, .parent = CLAY_ATTACH_POINT_LEFT_TOP },
                                                          .offset = { 0, -4 }, .zIndex = 80, .pointerCaptureMode = CLAY_POINTER_CAPTURE_MODE_PASSTHROUGH } }) {
                    text_wrap(state, f->help, FONT_SANS, FS_SMALL, COL_TEXT);
                }
            }
        }
        if (f->type == F_BOOL) {
            int on = strcmp(v, "1") == 0 || strcmp(v, "yes") == 0 || strcmp(v, "true") == 0;
            CLAY_AUTO_ID({ .layout = { .childGap = 8, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } } }) {
                char err[200];
                if (toggle(state, CLAY_IDI("fbool", i), on)) model_set_field(state, act, i, on ? "0" : "1", err, sizeof err);
                text(state, on ? "on" : "off", FONT_SANS_SEMI, FS_SMALL, on ? COL_TEXT : COL_FAINT);
            }
        } else if (f->type == F_ENUM && f->names) {
            enum_control(state, act, i, f, v);
        } else {
            edit_box(state, CLAY_IDI("fedit", i), EDIT_FIELD, i, v, 1);
            if (f->type == F_TIME) resolved_time(state, v);
        }
        if (state->ui.field_err_index == i && state->ui.field_err[0]) text_wrap(state, state->ui.field_err, FONT_SANS_SEMI, FS_SMALL, COL_ERROR);
    }
}

static void candidates(State *state, int act)
{
    Ui *u = &state->ui;
    const plan_activity_t *a = &state->model.plan.act[act];
    if (strcmp(plan_get(a, "target"), "time") == 0) {
        section(state, "SNAP TO A CROSSING", NULL);
        text_wrap(state, "Set Target to aurora, cusp, steve or umbra to list the windows after the uplink, or click a crossing on the timeline.", FONT_SANS, FS_SMALL, COL_FAINT);
        return;
    }
    u->n_cand = orbit_candidates(state, a, u->cand, MAX_CANDIDATES);
    section(state, "SNAP TO A CROSSING", state->orbit.scan_done ? NULL : "still scanning\xE2\x80\xA6");
    if (u->n_cand == 0) text_wrap(state, "None in the week ahead for this target, hemisphere and darkness.", FONT_SANS, FS_SMALL, COL_FAINT);
    for (int k = 0; k < u->n_cand; k++) {
        const Candidate *c = &u->cand[k];
        Clay_ElementId id = CLAY_IDI("cand", k);
        int hov = hovered(state, id, CURSOR_POINTER);
        static const Clay_Color rc[MAG_REGION_COUNT] = { COL_CUSP, COL_AURORA, COL_STEVE };
        Clay_Color col = c->region < 0 ? COL_PENUMBRA : rc[c->region];
        char what[64], when[48], d[32], extra[64];
        if (c->region < 0) snprintf(what, sizeof what, "umbra");
        else snprintf(what, sizeof what, "%s %c", state->orbit.regions[c->region].name, c->hemi > 0 ? 'N' : 'S');
        fmt_local(c->t0, "%a %d %H:%M:%S L", when, sizeof when);
        fmt_dur((double) (c->t1 - c->t0) / 1000.0, d, sizeof d);
        if (c->region < 0) snprintf(extra, sizeof extra, "%s in the dark", d);
        else snprintf(extra, sizeof extra, "%s  \xC2\xB7  MLT %.1f  \xC2\xB7  %.0f s dark", d, c->mlt, c->umbra_s);
        CLAY(id, { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .padding = { 8, 8, 6, 6 }, .childGap = 8, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } },
                   .backgroundColor = hov ? COL_CARD_HI : COL_CARD, .cornerRadius = CLAY_CORNER_RADIUS(7), .border = { .color = hov ? col_alpha(col, 0.7f) : COL_BORDER, .width = CLAY_BORDER_OUTSIDE(1) } }) {
            CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(4), SZ_FIXED(30) } }, .backgroundColor = col, .cornerRadius = CLAY_CORNER_RADIUS(2) }) {}
            CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 1 } }) {
                CLAY_AUTO_ID({ .layout = { .childGap = 8 } }) {
                    text(state, what, FONT_SANS_BOLD, FS_LABEL, COL_TEXT);
                    text(state, when, FONT_SANS, FS_LABEL, COL_TEXT);
                }
                text(state, extra, FONT_SANS, FS_TINY, COL_MUTED);
            }
        }
        if (clicked(state, id)) {
            char err[200] = "";
            if (model_snap(state, act, c, err, sizeof err) == 0) {
                ui_toast(state, COL_K_MPI, "Snapped to %s, %s", what, when);
                timeline_goto(state, (double) c->t0 - 20 * 60000.0, (double) c->t1 + 20 * 60000.0);
            } else {
                ui_toast(state, COL_ERROR, "%s", err);
            }
        }
    }
}

static void inspector_activity(State *state, int act)
{
    PlanModel *m = &state->model;
    const plan_activity_t *a = &m->plan.act[act];
    int kind = kind_index(a->kind);
    Clay_Color kc = kind_color(kind);
    CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .childGap = 10, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } } }) {
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(46), SZ_FIXED(30) }, .childAlignment = { .x = CLAY_ALIGN_X_CENTER, .y = CLAY_ALIGN_Y_CENTER } },
                       .backgroundColor = col_alpha(kc, 0.18f), .cornerRadius = CLAY_CORNER_RADIUS(7), .border = { .color = col_alpha(kc, 0.6f), .width = CLAY_BORDER_OUTSIDE(1) } }) {
            text(state, kind_short(kind), FONT_SANS_BOLD, FS_SMALL, kc);
        }
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM } }) {
            text(state, a->kind->title, FONT_SANS_BOLD, FS_TITLE, COL_TEXT);
            CLAY_TEXT(strf(state, "activity %d of %d", act + 1, m->plan.n_act), tc(FONT_SANS, FS_SMALL, COL_FAINT));
        }
    }
    // Delete acts once the row is closed: leaving a CLAY block early leaves
    // its element open, and the layout then writes past its arrays
    int del = 0;
    CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .childGap = 6 } }) {
        if (button(state, CLAY_ID("azoom"), "Show", BTN_SUBTLE, m->ext && m->ext[act].valid)) {
            double pad = (double) (m->ext[act].t1 - m->ext[act].t0) * 0.3 + 15 * 60000.0;
            timeline_goto(state, (double) m->ext[act].t0 - pad, (double) m->ext[act].t1 + pad);
        }
        if (button(state, CLAY_ID("adup"), "Duplicate", BTN_SUBTLE, 1)) {
            int i = model_duplicate_activity(state, act);
            if (i >= 0) {
                ui_select(state, i, -1);
                ui_toast(state, kc, "Duplicated, 5 minutes later");
            }
        }
        spacer();
        del = button(state, CLAY_ID("adel"), "Delete", BTN_DANGER, 1);
    }
    if (del) {
        const char *title = a->kind->title;
        ui_stop_edit(state, 0);
        model_delete_activity(state, act);
        state->ui.selected_act = -1;
        ui_toast(state, COL_MUTED, "Deleted the %s", title);
        return;
    }
    // Duplicate can move the plan's activities: look this one up again
    a = &m->plan.act[act];
    Ui *u = &state->ui;
    text_wrap(state, u->simple ? KIND_BLURB[kind] : a->kind->help, FONT_SANS, FS_LABEL, COL_MUTED);
    divider();
    for (int i = 0; i < a->kind->n_fields; i++)
        if (!u->simple || u->more_fields || simple_field(a, a->kind->fields[i].key)) field_row(state, act, i);
    if (u->simple) {
        // What is left out, and that some of it is not as it comes
        int changed, hidden = simple_hidden(a, &changed);
        char s[64];
        if (u->more_fields) snprintf(s, sizeof s, "Fewer settings");
        else if (changed) snprintf(s, sizeof s, "%d more settings, %d changed", hidden, changed);
        else snprintf(s, sizeof s, "%d more settings", hidden);
        if (hidden > 0 && button(state, CLAY_ID("morefields"), s, BTN_SUBTLE, 1)) {
            ui_stop_edit(state, 1);
            u->enum_open_field = -1;
            u->more_fields = !u->more_fields;
        }
    }
    if (strcmp(a->kind->name, "mpi_run") == 0) {
        divider();
        candidates(state, act);
    }
    int any = 0;
    for (int i = 0; i < m->findings.n; i++) {
        const plan_finding_t *f = &m->findings.v[i];
        if (f->act != act) continue;
        if (!any) {
            divider();
            section(state, "FINDINGS", NULL);
            any = 1;
        }
        Clay_Color c = f->sev >= SEV_DANGER ? COL_DANGER : f->sev >= SEV_ERROR ? COL_ERROR : f->sev >= SEV_WARN ? COL_WARN : COL_INFO;
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .padding = { 8, 8, 6, 6 }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 2 },
                       .backgroundColor = col_alpha(c, 0.08f), .cornerRadius = CLAY_CORNER_RADIUS(6), .border = { .color = col_alpha(c, 0.4f), .width = { 3, 0, 0, 0, 0 } } }) {
            CLAY_TEXT(strf(state, "%s  \xC2\xB7  %s", plan_sev_label(f->sev), f->code), tc(FONT_SANS_BOLD, FS_TINY, c));
            text_wrap(state, f->msg, FONT_SANS, FS_LABEL, COL_TEXT);
        }
    }
}

static void kv(State *state, const char *k, const char *v)
{
    CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } } }) {
        text(state, k, FONT_SANS, FS_LABEL, COL_MUTED);
        spacer();
        text(state, v, FONT_SANS_SEMI, FS_LABEL, COL_TEXT);
    }
}

static void inspector_pass(State *state, int i)
{
    const Pass *p = &state->orbit.passes[i];
    char a[48], b[48], u[32], d[32], el[16], pk[48];
    section(state, "PASS OVER RAO", NULL);
    fmt_local(p->aos_ms, "%A %d %B", a, sizeof a);
    text(state, a, FONT_SANS_BOLD, FS_TITLE, COL_TEXT);
    fmt_local(p->aos_ms, "%H:%M:%S L", a, sizeof a);
    fmt_local(p->los_ms, "%H:%M:%S L", b, sizeof b);
    fmt_local(p->peak_ms, "%H:%M:%S L", pk, sizeof pk);
    fmt_dur((double) (p->los_ms - p->aos_ms) / 1000.0, d, sizeof d);
    snprintf(el, sizeof el, "%.1f\xC2\xB0", p->max_el);
    kv(state, "AOS", a);
    fmt_utc(p->aos_ms, "%Y-%m-%dT%H:%M:%SZ", u, sizeof u);
    kv(state, "", u);
    kv(state, "Highest", pk);
    kv(state, "LOS", b);
    kv(state, "Above the horizon", d);
    kv(state, "Maximum elevation", el);
    int up = state->model.plan.aos_ms && p->aos_ms / 1000 * 1000 == state->model.plan.aos_ms;
    if (up) {
        text(state, "This is the plan's uplink pass.", FONT_SANS_SEMI, FS_LABEL, COL_UPLINK);
    } else if (button(state, CLAY_ID("useup"), "Make this the uplink pass", BTN_PRIMARY, 1)) {
        model_set_uplink(state, p);
        ui_toast(state, COL_UPLINK, "Uplink pass set");
    }
    text_wrap(state, "Times relative to the uplink (aos+N, los+N) move with it; times written as UTC stay put.", FONT_SANS, FS_SMALL, COL_FAINT);
}

// The simple view's way through a plan
static void inspector_steps(State *state)
{
    static const char *const steps[][2] = {
        { "1  Choose the pass", "Click the uplink pass in the list on the left." },
        { "2  Add what to do", "Use the ADD buttons under the timeline, or right-click the timeline at the time you want. Click an activity to set it up here." },
        { "3  Clear the errors", "Checks lists what is wrong. While there is an error the commands are held, so none can be sent." },
        { "4  Get it approved", "Copy table, then paste into column B of the day's tab in the team's Google Sheet. Preview has the picture for the Discord post." },
        { "5  Save the agenda", "Save agenda downloads the file simple_sat_ops sends. Open reads it back to change the plan." },
    };
    divider();
    for (int i = 0; i < (int) (sizeof steps / sizeof steps[0]); i++) {
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 3 } }) {
            text(state, steps[i][0], FONT_SANS_BOLD, FS_LABEL, COL_TEXT);
            text_wrap(state, steps[i][1], FONT_SANS, FS_LABEL, COL_MUTED);
        }
    }
    text_wrap(state, "Advanced, at the top, has everything else: a row for each subsystem, every setting, the agenda's own text, the 3D orbit and the departures board.", FONT_SANS, FS_SMALL, COL_FAINT);
}

static void inspector_plan(State *state)
{
    PlanModel *m = &state->model;
    section(state, "PLAN", NULL);
    text(state, "Title", FONT_SANS_SEMI, FS_SMALL, COL_MUTED);
    edit_box(state, CLAY_ID("ptitle"), EDIT_TITLE, 0, m->plan.title, 0);
    if (m->plan.aos_ms) {
        char a[48], u[40], d[32], s[96];
        fmt_local(m->plan.aos_ms, "%a %d %b  %H:%M:%S L", a, sizeof a);
        fmt_utc(m->plan.aos_ms, "%Y-%m-%dT%H:%M:%SZ", u, sizeof u);
        fmt_dur((double) (m->plan.los_ms - m->plan.aos_ms) / 1000.0, d, sizeof d);
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .padding = { 12, 12, 10, 10 }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 3 },
                       .backgroundColor = col_alpha(COL_UPLINK, 0.08f), .cornerRadius = CLAY_CORNER_RADIUS(8), .border = { .color = col_alpha(COL_UPLINK, 0.45f), .width = CLAY_BORDER_OUTSIDE(1) } }) {
            text(state, "UPLINK PASS", FONT_SANS_BOLD, FS_TINY, COL_UPLINK);
            text(state, a, FONT_SANS_BOLD, FS_TITLE, COL_TEXT);
            text(state, u, FONT_MONO, FS_SMALL, COL_MUTED);
            int pi = orbit_pass_at(state, m->plan.aos_ms);
            if (pi >= 0) snprintf(s, sizeof s, "max %.0f\xC2\xB0  \xC2\xB7  %s above the horizon", state->orbit.passes[pi].max_el, d);
            else snprintf(s, sizeof s, "%s above the horizon", d);
            text(state, s, FONT_SANS, FS_LABEL, COL_TEXT);
            CLAY_TEXT(strf(state, "agenda %s_agenda.txt", m->name), tc(FONT_MONO, FS_TINY, COL_FAINT));
        }
    } else {
        text_wrap(state, state->ui.simple ? "No uplink pass yet: click one in the list on the left." : "No uplink pass yet: double-click one in the list or on the timeline.", FONT_SANS, FS_LABEL, COL_WARN);
    }
    if (state->ui.simple) {
        inspector_steps(state);
        return;
    }
    text(state, "@tssent", FONT_SANS_SEMI, FS_SMALL, COL_MUTED);
    CLAY(CLAY_ID("tss"), { .layout = { .sizing = { SZ_GROW, SZ_FIXED(30) }, .padding = { 3, 3, 3, 3 }, .childGap = 3 }, .backgroundColor = COL_BG0, .cornerRadius = CLAY_CORNER_RADIUS(7),
                           .border = { .color = COL_BORDER, .width = CLAY_BORDER_OUTSIDE(1) } }) {
        static const char *const names[2] = { "team counter", "equal to @tsexec" };
        for (int k = 0; k < 2; k++) {
            Clay_ElementId id = CLAY_IDI("tssopt", k);
            int on = (int) m->plan.tss_policy == k;
            int hov = hovered(state, id, CURSOR_POINTER);
            CLAY(id, { .layout = { .sizing = { SZ_GROW, SZ_GROW }, .childAlignment = { .x = CLAY_ALIGN_X_CENTER, .y = CLAY_ALIGN_Y_CENTER } },
                       .backgroundColor = on ? col_alpha(COL_ACCENT, 0.22f) : hov ? COL_CARD : COL_NONE, .cornerRadius = CLAY_CORNER_RADIUS(5) }) {
                text(state, names[k], on ? FONT_SANS_BOLD : FONT_SANS_SEMI, FS_SMALL, on ? COL_TEXT : COL_MUTED);
            }
            if (clicked(state, id) && !on) {
                m->plan.tss_policy = (plan_tss_policy_t) k;
                m->dirty = 1;
            }
        }
    }
    text_wrap(state, "The team counter counts up from the uplink AOS, a second a line, as the team's spreadsheet tool does.", FONT_SANS, FS_SMALL, COL_FAINT);
    divider();
    section(state, "AGENDA", NULL);
    char s[64];
    snprintf(s, sizeof s, "%d", m->plan.n_act);
    kv(state, "Activities", s);
    snprintf(s, sizeof s, "%d", m->entries.n);
    kv(state, "Agenda lines", s);
    snprintf(s, sizeof s, "%d of %d slots", plan_queue_entries(&m->entries), PLAN_AGENDA_SLOTS);
    kv(state, "Queued on board", s);
    fmt_dur(plan_uplink_seconds(&m->entries, &m->cctx, NULL), s, sizeof s);
    kv(state, "Uplink takes", s);
    snprintf(s, sizeof s, "%llu", m->plan.seed);
    kv(state, "Random seed", s);
    divider();
    section(state, "HOW TO", NULL);
    text_wrap(state, "Right-click the timeline to add an activity at that time; an MPI run added on an auroral crossing or the umbra snaps to it. Click a block to edit it; drag it to move it. Select an MPI run and click an auroral crossing or the umbra to snap it there. Save agenda downloads the agenda simple_sat_ops sends, with the plan kept in its #: lines: Open it again to change the plan. While the checks report an error its commands are held. A new plan starts with the team's pass preamble, its ADCS orbit taken from the latest TLE. Copy table puts the section, formatted as the team's tabs are, on the clipboard: click column B of the day's tab in the Google Sheet and paste. Sheet shows that section live, full width under the panels, as the team's tab will show it. Preview draws the picture to post for approval; Copy picture puts it on the clipboard for Discord. Team CSV is the same sheet as a file to import as a new tab.", FONT_SANS, FS_LABEL, COL_MUTED);
}

static void right_panel(State *state)
{
    CLAY(CLAY_ID("right"), { .layout = { .sizing = { SZ_FIXED(state->ui.right_w), SZ_GROW }, .layoutDirection = CLAY_TOP_TO_BOTTOM },
                             .backgroundColor = COL_PANEL, .cornerRadius = CLAY_CORNER_RADIUS(RADIUS), .border = { .color = COL_BORDER, .width = CLAY_BORDER_OUTSIDE(1) } }) {
        CLAY(CLAY_ID("insp"), { .layout = { .sizing = { SZ_GROW, SZ_GROW }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .padding = { 14, 14, 14, 14 }, .childGap = 10 },
                                .clip = { .vertical = true, .childOffset = Clay_GetScrollOffset() } }) {
            int act = state->ui.selected_act;
            if (act >= 0 && act < state->model.plan.n_act) inspector_activity(state, act);
            else if (state->ui.selected_pass >= 0 && state->ui.selected_pass < state->orbit.n_passes) inspector_pass(state, state->ui.selected_pass);
            else inspector_plan(state);
        }
    }
}

// ---- the sheet view: the plan as a section of the team's Google Sheet -----------------------

#define SHEET_PAPER ((Clay_Color) { 255, 255, 255, 255 })
#define SHEET_INK ((Clay_Color) { 32, 33, 36, 255 })
#define SHEET_BLUE ((Clay_Color) { 201, 218, 248, 255 })
#define SHEET_LINE ((Clay_Color) { 0, 0, 0, 255 })
#define SHEET_GRID ((Clay_Color) { 210, 212, 216, 255 })
#define SHEET_FS FS_SMALL
// TCMD Notes is this many characters wide, and notes wrap inside it, so
// nothing runs past the frame on the right
#define SHEET_NOTES_COLS 34
#define SHEET_PAD 5

static int u8_len(const char *s)
{
    int n = 0;
    for (; *s; ++s)
        if (((unsigned char) *s & 0xC0) != 0x80) n++;
    return n;
}

// The widest word of a heading, which wraps at its spaces
static float widest_word(State *state, const char *s, int font)
{
    float best = 0;
    while (*s) {
        int len = (int) strcspn(s, " ");
        float w = gfx_measure(state, font, SHEET_FS, s, len);
        if (w > best) best = w;
        s += len;
        while (*s == ' ') s++;
    }
    return best;
}

// One cell: as wide as its column and as tall as its row, the text at
// the bottom as Sheets puts it. Monospaced cell text arrives already
// wrapped to fit (plan_text_wrap); headings wrap at their spaces.
static void sheet_cell(State *state, float w, const char *s, int font, Clay_Color bg, Clay_Color line, Clay_BorderWidth bw, int centre, int words)
{
    CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(w), SZ_GROW }, .padding = { SHEET_PAD, SHEET_PAD, 3, 3 },
                               .childAlignment = { .x = centre ? CLAY_ALIGN_X_CENTER : CLAY_ALIGN_X_LEFT, .y = CLAY_ALIGN_Y_BOTTOM } },
                   .backgroundColor = bg, .border = { .color = line, .width = bw } }) {
        if (s && s[0])
            CLAY_TEXT(str(state, s), CLAY_TEXT_CONFIG({ .fontId = (uint16_t) font, .fontSize = SHEET_FS, .textColor = SHEET_INK,
                                                        .wrapMode = words ? CLAY_TEXT_WRAP_WORDS : CLAY_TEXT_WRAP_NEWLINES, .lineHeight = SHEET_FS + 5,
                                                        .textAlignment = centre ? CLAY_TEXT_ALIGN_CENTER : CLAY_TEXT_ALIGN_LEFT }));
    }
}

static void sheet_table(State *state)
{
    PlanModel *m = &state->model;
    const plan_rows_t *rows = &m->rows;
    static char cell[PLAN_SHEET_COLS][PLAN_SHEET_CELL];
    static char wrapped[2 * PLAN_SHEET_CELL];
    const int last = PLAN_SHEET_COLS - 1;
    // Columns as wide as their cells, the notes fixed; at least the
    // heading's widest word
    float ch = gfx_measure(state, FONT_MONO, SHEET_FS, "0", 1);
    int chars[PLAN_SHEET_COLS] = { 8, 11, 11, 8, 12, 10, 6, 6, SHEET_NOTES_COLS };
    for (int i = 0; i < rows->n; i++) {
        plan_sheet_cells(&rows->v[i], cell);
        for (int k = 0; k < last; k++) {
            int n = u8_len(cell[k]);
            if (n > chars[k]) chars[k] = n;
        }
    }
    float w[PLAN_SHEET_COLS], total = 0;
    for (int k = 0; k < PLAN_SHEET_COLS; k++) {
        float px = (float) chars[k] * ch, hw = widest_word(state, PLAN_SHEET_HEADS[k], FONT_SANS_BOLD);
        w[k] = (hw > px ? hw : px) + 2 * SHEET_PAD + 1;
        total += w[k];
    }

    char title[64], notes[PLAN_NOTES_MAX], start[32], stop[32];
    plan_sheet_title(&m->plan, title, sizeof title);
    plan_sheet_notes(&m->plan, notes, sizeof notes);
    fmt_utc(m->plan.aos_ms, "%Y-%m-%d %H:%M:%S", start, sizeof start);
    fmt_utc(m->plan.los_ms, "%Y-%m-%d %H:%M:%S", stop, sizeof stop);
    const char *labels[3][2] = { { "Start UTC", start }, { "End UTC", stop }, { "Notes", notes } };
    float title_w = w[0] + w[1], tw = gfx_measure(state, FONT_SANS_BOLD, FS_LABEL, title, (int) strlen(title)) + 20;
    if (tw > title_w) title_w = tw;
    // The values span the other eight columns; the Notes wrap inside them
    int vcols = (int) ((total - w[0] - 2 * SHEET_PAD - 1) / ch);

    CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIT, SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM } }) {
        // The box over the section; the frame's top edge is its bottom
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(title_w), SZ_FIT }, .padding = { 10, 10, 6, 5 } },
                       .backgroundColor = SHEET_PAPER, .border = { .color = SHEET_LINE, .width = { 2, 2, 2, 0, 0 } } }) {
            CLAY_TEXT(str(state, title), CLAY_TEXT_CONFIG({ .fontId = FONT_SANS_BOLD, .fontSize = FS_LABEL, .textColor = SHEET_INK, .wrapMode = CLAY_TEXT_WRAP_NONE }));
        }
        // The frame: heavy all round, closed along the bottom by an empty row
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIT, SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .padding = { 2, 2, 2, 2 } },
                       .border = { .color = SHEET_LINE, .width = { 2, 2, 2, 2, 0 } } }) {
            for (int i = 0; i < 3; i++) {
                plan_text_wrap(labels[i][1], vcols, wrapped, sizeof wrapped);
                CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIT, SZ_FIT } } }) {
                    sheet_cell(state, w[0], labels[i][0], FONT_SANS_BOLD, SHEET_BLUE, SHEET_LINE, (Clay_BorderWidth) { 0, 1, 0, 1, 0 }, 0, 0);
                    sheet_cell(state, total - w[0], wrapped, FONT_MONO, SHEET_PAPER, SHEET_LINE, (Clay_BorderWidth) { 0, 0, 0, 1, 0 }, 0, 0);
                }
            }
            CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIT, SZ_FIT } } }) {
                for (int k = 0; k < PLAN_SHEET_COLS; k++)
                    sheet_cell(state, w[k], PLAN_SHEET_HEADS[k], FONT_SANS_BOLD, SHEET_BLUE, SHEET_LINE, (Clay_BorderWidth) { 0, k < last ? 1 : 0, 0, 2, 0 }, 1, 1);
            }
            // Telecommand, resp_fname and notes read left to right; the rest are centred
            static const int LEFT[PLAN_SHEET_COLS] = { 0, 0, 0, 0, 1, 1, 0, 0, 1 };
            for (int i = 0; i < rows->n; i++) {
                plan_sheet_cells(&rows->v[i], cell);
                plan_text_wrap(cell[last], SHEET_NOTES_COLS, wrapped, sizeof wrapped);
                CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIT, SZ_FIT } } }) {
                    for (int k = 0; k < PLAN_SHEET_COLS; k++)
                        sheet_cell(state, w[k], k == last ? wrapped : cell[k], FONT_MONO, SHEET_PAPER, SHEET_GRID, (Clay_BorderWidth) { 0, k < last ? 1 : 0, 0, 1, 0 }, !LEFT[k], 0);
                }
            }
            CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIT, SZ_FIXED(SHEET_FS + 11) } } }) {
                for (int k = 0; k < PLAN_SHEET_COLS; k++)
                    sheet_cell(state, w[k], "", FONT_MONO, SHEET_PAPER, SHEET_GRID, (Clay_BorderWidth) { 0, k < last ? 1 : 0, 0, 0, 0 }, 0, 0);
            }
        }
    }
}

// Full width under the panels: the plan as it pastes into the team's
// sheet, drawn from the rows every frame, so it follows each edit
static void sheet_panel(State *state)
{
    PlanModel *m = &state->model;
    Ui *u = &state->ui;
    CLAY(CLAY_ID("sheet"), { .layout = { .sizing = { SZ_GROW, SZ_GROW }, .layoutDirection = CLAY_TOP_TO_BOTTOM },
                             .backgroundColor = COL_PANEL, .cornerRadius = CLAY_CORNER_RADIUS(RADIUS), .border = { .color = COL_BORDER, .width = CLAY_BORDER_OUTSIDE(1) } }) {
        CLAY(CLAY_ID("sheethead"), { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .padding = { 14, 10, 8, 6 }, .childGap = 12, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } } }) {
            text(state, "Sheet", FONT_SANS_BOLD, FS_TITLE, COL_TEXT);
            if (m->plan.aos_ms) {
                char day[16], where[160];
                fmt_utc(m->plan.aos_ms, "%Y-%m-%d", day, sizeof day);
                snprintf(where, sizeof where, "as it pastes into tab %s of Mission Operations Telecommand Scheduling Plan", day);
                text(state, where, FONT_SANS, FS_SMALL, COL_MUTED);
            }
            if (m->hold[0]) text(state, "commands held: see Findings", FONT_SANS_SEMI, FS_SMALL, COL_ERROR);
            spacer();
            if (button(state, CLAY_ID("sheetcopy"), "Copy table", BTN_SUBTLE, m->plan.aos_ms != 0)) share_copy_sheet(state);
            u->copy_ok[COPY_SLOT_SHEET_VIEW] = m->plan.aos_ms != 0;
            if (button(state, CLAY_ID("sheethide"), "Hide", BTN_SUBTLE, 1)) u->sheet_open = 0;
        }
        divider();
        CLAY(CLAY_ID("sheetview"), { .layout = { .sizing = { SZ_GROW, SZ_GROW }, .padding = { 18, 18, 14, 18 } },
                                     .backgroundColor = SHEET_PAPER, .cornerRadius = { 0, 0, RADIUS, RADIUS },
                                     .clip = { .horizontal = true, .vertical = true, .childOffset = Clay_GetScrollOffset() } }) {
            if (m->plan.aos_ms == 0) text(state, "Choose the uplink pass: the section is named after it.", FONT_SANS, FS_BODY, SHEET_INK);
            else if (m->build_err[0]) text(state, m->build_err, FONT_MONO, FS_SMALL, SHEET_INK);
            else sheet_table(state);
        }
    }
}

// Where the copy buttons that can take a click are, for the page, which
// must start a clipboard write inside the click's own event (Safari)
static void publish_copy_hot(State *state)
{
    Ui *u = &state->ui;
    Clay_ElementId ids[COPY_SLOT_COUNT] = { CLAY_ID("bcopy"), CLAY_ID("bsheet"), CLAY_ID("sheetcopy"), CLAY_ID("pcopy") };
    for (int k = 0; k < COPY_SLOT_COUNT; k++) {
        // Under a modal or the add menu, only the modal's own button
        int ok = u->copy_ok[k] && !u->menu_open && (u->modal == MODAL_NONE) == (k != COPY_SLOT_PICTURE);
        Clay_ElementData d = { 0 };
        if (ok) d = Clay_GetElementData(ids[k]);
        // The page tests presses in CSS pixels
        float z = state->screen.zoom;
        if (ok && d.found) js_set_copy_hot(k, d.boundingBox.x * z, d.boundingBox.y * z, d.boundingBox.width * z, d.boundingBox.height * z);
        else js_set_copy_hot(k, 0, 0, 0, 0);
    }
}

// ---- modals ---------------------------------------------------------------------------------

void ui_open_preview(State *state)
{
    Ui *u = &state->ui;
    char path[96], err[256] = "";
    snprintf(path, sizeof path, "%s/preview.png", OUT_DIR);
    if (state->model.dirty) model_recompute(state);
    if (share_summary_png(state, path, err, sizeof err) != 0) {
        ui_toast(state, COL_ERROR, "The approval picture failed: %s", err);
        return;
    }
    if (u->preview_ok) UnloadTexture(u->preview);
    u->preview = LoadTexture(path);
    u->preview_ok = u->preview.id != 0;
    if (u->preview_ok) {
        GenTextureMipmaps(&u->preview);
        SetTextureFilter(u->preview, TEXTURE_FILTER_TRILINEAR);
    }
    u->modal = MODAL_PREVIEW;
}

static void preview_body(State *state, float w)
{
    Ui *u = &state->ui;
    if (!u->preview_ok) {
        text(state, "The picture could not be loaded.", FONT_SANS, FS_BODY, COL_ERROR);
        return;
    }
    float iw = w - 40;
    float ih = iw * (float) u->preview.height / (float) u->preview.width;
    CLAY(CLAY_ID("pimgwrap"), { .layout = { .sizing = { SZ_GROW, SZ_GROW }, .padding = { 4, 4, 4, 4 } }, .clip = { .vertical = true, .childOffset = Clay_GetScrollOffset() } }) {
        CLAY(CLAY_ID("pimg"), { .layout = { .sizing = { SZ_FIXED(iw), SZ_FIXED(ih) } }, .image = { .imageData = &u->preview }, .cornerRadius = CLAY_CORNER_RADIUS(6) }) {}
    }
}

static void help_body(State *state)
{
    static const char *const rows[][2] = {
        { "Simple, Advanced", "how much the page shows; the browser remembers which. Simple has the passes, a short timeline, the plan as a list and each activity's main settings; Advanced has the rest. The plan is the same in both" },
        { "Right-click the timeline", "add an activity at that time (control-click or a two-finger click on a Mac); an MPI run added on a crossing or the umbra snaps to it" },
        { "Click a block", "to edit its fields on the right; drag it to move it" },
        { "Rest on a field's name", "for 2 s to see what the field means" },
        { "MPI run + crossing", "select the run, then click an auroral crossing or the umbra" },
        { "Double-click a pass", "to make it the uplink pass, in the list (where one click does in the simple view), on the timeline or on the 3D track; or right-click it and choose \"Make this the uplink pass\"" },
        { "3D orbit  (O)", "the track over the Earth for the timeline's window. Right-click the track to add an activity there, at the time snapped to the step chosen above it (the half orbit, orbit and day count from the uplink LOS); shift-drag an activity's marker to move it along the track, snapped the same way. Each command, once by its @tssent, is a dot where it runs, labelled with its time and name where there is room (zoom in for more); hover one for the whole command, as on the departures board, and Commands at the globe's top right hides them. Drag turns the globe, scrolling zooms in on what is under the pointer, scrolling sideways or with shift moves along the orbit. Beside ORBITS, \xE2\x80\xB9 \xE2\x80\xBA step an orbit earlier or later and the slider sets how many orbits show (1 to 15), on from the first shown; the \xE2\x80\xB9 \xE2\x80\xBA beside UPLINK step to the pass before or after; Now turns the globe to put the satellite, where it is now, in the middle; Axis vertical keeps the Earth's axis upright in the plane of the screen, so a drag only spins the globe; Sun at left puts the Sun straight to the left, the Earth's axis leaning by its declination until North up (or upright, with Axis vertical on)" },
        { "Departures  (B)", "what was sent and what is to come, as an airport departures board: one row per command, in the order they run, each once however many copies were sent (counted beside its @tssent). Served by serve.sh, it shows every agenda in rao's pass folders (~/FrontierSat/Operations) with this plan's own commands marked DRAFT; elsewhere this plan alone. The time is in split-flap tiles; FROM gives the pass it went up in or the activity that built it; OVER what the satellite is over then; the rows of one agenda share a faint tint and the next agenda's rows the other; NEXT marks the next command sent, HELD this plan's when the checks hold them. What is due sits above the red line for now: sent, not confirmed on board. The board keeps now in sight until you scroll, drag or pull its scrollbar; Now brings it back. Hover a row for the whole command; click it to show it on the timeline and the globe, with an old week's orbit from the TLE nearest it" },
        { "Scroll / pinch", "zoom about the pointer; sideways or shift-scroll pans" },
        { "Drag the background", "pan; drag in the week strip to jump" },
        { "F  U  N  W", "fit the plan, the uplink, now, the whole week" },
        { "Delete  D", "delete or duplicate the selected activity" },
        { "Left  Right", "nudge the selected activity 10 s (shift: a minute)" },
        { "Esc", "close, or clear the selection" },
    };
    // The rows scroll once the card is as tall as the page
    CLAY(CLAY_ID("helprows"), { .layout = { .sizing = { SZ_GROW, SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 12 },
                                .clip = { .vertical = true, .childOffset = Clay_GetScrollOffset() } }) {
        for (int i = 0; i < (int) (sizeof rows / sizeof rows[0]); i++) {
            // The views the simple one leaves out
            if (state->ui.simple && (strncmp(rows[i][0], "3D orbit", 8) == 0 || strncmp(rows[i][0], "Departures", 10) == 0)) continue;
            CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .childGap = 12 } }) {
                CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(170), SZ_FIT } } }) {
                    text(state, rows[i][0], FONT_SANS_BOLD, FS_LABEL, COL_TEXT);
                }
                text_wrap(state, rows[i][1], FONT_SANS, FS_LABEL, COL_MUTED);
            }
        }
    }
    divider();
    text_wrap(state, "Everything runs in this page: the orbit (SGP4), the auroral regions (IGRF-14 quasi-dipole), the checks and the agenda are the same C code as mission_planner and simple_sat_ops, compiled to WebAssembly. All it fetches is the latest TLE, and from the local server the record of what was sent.",
              FONT_SANS, FS_SMALL, COL_FAINT);
    CLAY_TEXT(strf(state, "Build %s", BUILD_VERSION), tc(FONT_MONO, FS_TINY, COL_FAINT));
}

static void modal(State *state)
{
    Ui *u = &state->ui;
    if (u->modal == MODAL_NONE) return;
    float sw = state->screen.css_w, sh = state->screen.css_h;
    float w = u->modal == MODAL_PREVIEW ? sw - 120 : 560;
    if (w > 1280) w = 1280;
    if (w > sw - 24) w = sw - 24;
    float h = u->modal == MODAL_PREVIEW ? sh - 100 : 0;
    const char *title = u->modal == MODAL_PREVIEW ? "Approval picture" : "How the planner works";
    const char *sub = u->modal == MODAL_PREVIEW ? "To post for approval: the agenda as the team's sheet, with what the checks found"
                                                : "Mouse, trackpad and keys";
    Clay_ElementId card = CLAY_ID("mcard");
    CLAY(CLAY_ID("scrim"), { .layout = { .sizing = { SZ_FIXED(sw), SZ_FIXED(sh) }, .childAlignment = { .x = CLAY_ALIGN_X_CENTER, .y = CLAY_ALIGN_Y_CENTER } },
                             .backgroundColor = { 2, 5, 12, 170 },
                             .floating = { .attachTo = CLAY_ATTACH_TO_ROOT, .zIndex = 100, .pointerCaptureMode = CLAY_POINTER_CAPTURE_MODE_CAPTURE } }) {
        CLAY(card, { .layout = { .sizing = { SZ_FIXED(w), h > 0 ? SZ_FIXED(h) : CLAY_SIZING_FIT(0, sh - 40) }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .padding = { 20, 20, 16, 18 }, .childGap = 12 },
                     .backgroundColor = { 15, 23, 42, 255 }, .cornerRadius = CLAY_CORNER_RADIUS(14), .border = { .color = COL_BORDER_HI, .width = CLAY_BORDER_OUTSIDE(1) } }) {
            CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER }, .childGap = 10 } }) {
                CLAY_AUTO_ID({ .layout = { .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 2 } }) {
                    text(state, title, FONT_SANS_BOLD, FS_BIG, COL_TEXT);
                    text(state, sub, FONT_SANS, FS_SMALL, COL_MUTED);
                }
                spacer();
                if (u->modal == MODAL_PREVIEW) {
                    if (button(state, CLAY_ID("pcopy"), "Copy picture", BTN_PRIMARY, u->preview_ok)) share_copy_summary(state);
                    u->copy_ok[COPY_SLOT_PICTURE] = u->preview_ok;
                    if (button(state, CLAY_ID("pdl"), "Download", BTN_GHOST, u->preview_ok)) share_download_summary(state);
                }
                if (button(state, CLAY_ID("mclose"), "Close", BTN_GHOST, 1)) u->modal = MODAL_NONE;
            }
            if (u->modal == MODAL_PREVIEW) preview_body(state, w);
            else help_body(state);
        }
    }
    // A press on the dimmed page outside the card closes it
    if (state->in.pressed && !state->in.taken && !Clay_PointerOver(card)) {
        state->in.taken = 1;
        ui_stop_edit(state, 1);
        u->modal = MODAL_NONE;
    }
}

// The right-click menu: every kind of activity, to add at the time the
// timeline or the 3D track was right-clicked at; first, when a pass was
// right-clicked, making it the uplink pass
static void add_menu(State *state)
{
    Ui *u = &state->ui;
    if (!u->menu_open) return;
    int up = u->menu_pass >= 0 && u->menu_pass < state->orbit.n_passes;
    float sw = state->screen.css_w, sh = state->screen.css_h;
    int kinds = 0;
    for (int k = 0; k < PLAN_KIND_COUNT; k++) kinds += !u->simple || simple_kind(state, k);
    float h = 12 + 44 + (float) (kinds + up) * (ADD_MENU_ROW_H + 2);
    // Beside the pointer, kept on the page
    float x = u->menu_x + 6, y = u->menu_y + 6;
    if (x + ADD_MENU_W > sw - 8) x = u->menu_x - ADD_MENU_W - 6;
    if (x < 8) x = 8;
    if (y + h > sh - 8) y = sh - 8 - h;
    if (y < 8) y = 8;
    int snaps = u->menu_hit == HIT_XING || u->menu_hit == HIT_SHADOW;
    CLAY(CLAY_ID("addmenu"), { .layout = { .sizing = { SZ_FIXED(ADD_MENU_W), SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .padding = { 6, 6, 6, 6 }, .childGap = 2 },
                               .backgroundColor = { 15, 23, 42, 250 }, .cornerRadius = CLAY_CORNER_RADIUS(10),
                               .border = { .color = COL_BORDER_HI, .width = CLAY_BORDER_OUTSIDE(1) },
                               .floating = { .attachTo = CLAY_ATTACH_TO_ROOT, .offset = { x, y }, .zIndex = 90, .pointerCaptureMode = CLAY_POINTER_CAPTURE_MODE_CAPTURE } }) {
        CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIXED(44) }, .padding = { 8, 8, 4, 4 }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 2 } }) {
            char l[40], z[32], head[64], r[48], sub[96];
            fmt_local(u->menu_t, "%a %H:%M:%S L", l, sizeof l);
            fmt_utc(u->menu_t, "%H:%M:%SZ", z, sizeof z);
            snprintf(head, sizeof head, "Add at %s", l);
            // And where that is from the uplink pass, as the plan counts
            if (state->model.plan.los_ms) {
                fmt_relative("los", u->menu_t - state->model.plan.los_ms, r, sizeof r);
                snprintf(sub, sizeof sub, "%s  \xC2\xB7  %s", z, r);
            } else {
                snprintf(sub, sizeof sub, "%s", z);
            }
            text(state, head, FONT_SANS_BOLD, FS_LABEL, COL_TEXT);
            text(state, sub, FONT_MONO, FS_TINY, COL_MUTED);
        }
        if (up) {
            const Pass *p = &state->orbit.passes[u->menu_pass];
            Clay_ElementId id = CLAY_ID("addup");
            int hov = hovered(state, id, CURSOR_POINTER);
            char t[48], s[96];
            fmt_local(p->aos_ms, "%a %d %b %H:%M L", t, sizeof t);
            snprintf(s, sizeof s, "AOS %s  \xC2\xB7  %.0f\xC2\xB0 high", t, p->max_el);
            CLAY(id, { .layout = { .sizing = { SZ_GROW, SZ_FIXED(ADD_MENU_ROW_H) }, .padding = { 6, 8, 0, 0 }, .childGap = 10, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } },
                       .backgroundColor = hov ? COL_CARD_HI : COL_NONE, .cornerRadius = CLAY_CORNER_RADIUS(7) }) {
                CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(42), SZ_FIXED(24) }, .childAlignment = { .x = CLAY_ALIGN_X_CENTER, .y = CLAY_ALIGN_Y_CENTER } },
                               .backgroundColor = col_alpha(COL_UPLINK, 0.16f), .cornerRadius = CLAY_CORNER_RADIUS(6), .border = { .color = col_alpha(COL_UPLINK, 0.55f), .width = CLAY_BORDER_OUTSIDE(1) } }) {
                    text(state, "UP", FONT_SANS_BOLD, FS_TINY, COL_UPLINK);
                }
                CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 1 }, .clip = { .horizontal = true } }) {
                    text(state, "Make this the uplink pass", FONT_SANS_SEMI, FS_LABEL, COL_TEXT);
                    text(state, s, FONT_SANS, FS_TINY, COL_UPLINK);
                }
            }
            if (clicked(state, id)) {
                u->menu_open = 0;
                model_set_uplink(state, p);
                ui_toast(state, COL_UPLINK, "Uplink pass set: %s", t);
            }
        }
        for (int k = 0; k < PLAN_KIND_COUNT; k++) {
            if (u->simple && !simple_kind(state, k)) continue;
            Clay_ElementId id = CLAY_IDI("addk", k);
            int hov = hovered(state, id, CURSOR_POINTER);
            Clay_Color kc = kind_color(k);
            int mpi = strcmp(PLAN_KINDS[k]->name, "mpi_run") == 0;
            CLAY(id, { .layout = { .sizing = { SZ_GROW, SZ_FIXED(ADD_MENU_ROW_H) }, .padding = { 6, 8, 0, 0 }, .childGap = 10, .childAlignment = { .y = CLAY_ALIGN_Y_CENTER } },
                       .backgroundColor = hov ? COL_CARD_HI : COL_NONE, .cornerRadius = CLAY_CORNER_RADIUS(7) }) {
                CLAY_AUTO_ID({ .layout = { .sizing = { SZ_FIXED(42), SZ_FIXED(24) }, .childAlignment = { .x = CLAY_ALIGN_X_CENTER, .y = CLAY_ALIGN_Y_CENTER } },
                               .backgroundColor = col_alpha(kc, 0.16f), .cornerRadius = CLAY_CORNER_RADIUS(6), .border = { .color = col_alpha(kc, 0.55f), .width = CLAY_BORDER_OUTSIDE(1) } }) {
                    text(state, kind_short(k), FONT_SANS_BOLD, FS_TINY, kc);
                }
                CLAY_AUTO_ID({ .layout = { .sizing = { SZ_GROW, SZ_FIT }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = 1 }, .clip = { .horizontal = true } }) {
                    text(state, PLAN_KINDS[k]->title, FONT_SANS_SEMI, FS_LABEL, COL_TEXT);
                    if (mpi && snaps) text(state, u->menu_hit == HIT_XING ? "Snaps to this crossing" : "Snaps to this stretch of umbra", FONT_SANS_SEMI, FS_TINY, COL_K_MPI);
                    else text(state, KIND_BLURB[k], FONT_SANS, FS_TINY, COL_MUTED);
                }
            }
            if (clicked(state, id)) timeline_add_from_menu(state, k);
        }
    }
}

// ---- the page ---------------------------------------------------------------------------------

void ui_init(State *state)
{
    Ui *u = &state->ui;
    u->selected_act = -1;
    u->selected_pass = -1;
    u->enum_open_field = -1;
    u->field_err_index = -1;
    u->tip_field = -1;
    u->tab = TAB_AGENDA;
    u->menu_pass = -1;
    u->simple = js_load_simple();
    state->o3.snap = SNAP_1M;
    state->o3.hover_act = -1;
    state->o3.last_click_pass = -1;
}

static int count_lines(const plan_text_t *t, int *cols)
{
    *cols = 0;
    if (t->s == NULL || t->n == 0) return 0;
    int n = 0, run = 0;
    for (size_t i = 0; i < t->n; i++) {
        if (t->s[i] == '\n') {
            n++;
            run = 0;
        } else if ((t->s[i] & 0xC0) != 0x80 && ++run > *cols) {
            *cols = run;
        }
    }
    if (t->s[t->n - 1] != '\n') n++;
    return n;
}

void ui_model_changed(State *state)
{
    state->ui.agenda_lines = count_lines(&state->model.agenda, &state->ui.agenda_cols);
    state->ui.file_lines = count_lines(&state->model.file, &state->ui.file_cols);
    if (state->ui.selected_act >= state->model.plan.n_act) state->ui.selected_act = -1;
}

Clay_RenderCommandArray ui_layout(State *state)
{
    state->ui.arena_used = 0;
    state->ui.cursor = CURSOR_DEFAULT;
    state->ui.tip_now = -1;
    // The side panels give way on narrower windows
    float w = state->screen.css_w;
    state->ui.left_w = w * 0.19f < 224 ? 224 : w * 0.19f > LEFT_W ? LEFT_W : w * 0.19f;
    state->ui.right_w = w * 0.24f < 284 ? 284 : w * 0.24f > RIGHT_W ? RIGHT_W : w * 0.24f;
    // A press outside the right-click menu closes it and does nothing else
    if (state->ui.menu_open && state->in.pressed && !state->in.taken && !Clay_PointerOver(CLAY_ID("addmenu"))) {
        state->in.taken = 1;
        state->ui.menu_open = 0;
    }
    memset(state->ui.copy_ok, 0, sizeof state->ui.copy_ok);
    float sheet_h = 0.42f * state->screen.css_h < 240 ? 240 : 0.42f * state->screen.css_h;
    Clay_BeginLayout();
    CLAY(CLAY_ID("root"), { .layout = { .sizing = { SZ_GROW, SZ_GROW }, .layoutDirection = CLAY_TOP_TO_BOTTOM } }) {
        top_bar(state);
        // After the top bar, whose buttons change both. The sheet takes the
        // lower part of the window, the full width; the agenda tabs give
        // way to it
        int simple = state->ui.simple;
        int sheet = state->ui.sheet_open && !simple;
        CLAY(CLAY_ID("body"), { .layout = { .sizing = { SZ_GROW, SZ_GROW }, .padding = { GAP, GAP, 0, GAP }, .childGap = GAP } }) {
            left_panel(state);
            CLAY(CLAY_ID("center"), { .layout = { .sizing = { SZ_GROW, SZ_GROW }, .layoutDirection = CLAY_TOP_TO_BOTTOM, .childGap = GAP } }) {
                timeline_panel(state);
                if (simple) plan_panel(state);
                else if (!sheet) bottom_panel(state);
            }
            right_panel(state);
        }
        if (sheet) {
            CLAY(CLAY_ID("sheetwrap"), { .layout = { .sizing = { SZ_GROW, SZ_FIXED(sheet_h) }, .padding = { GAP, GAP, 0, GAP } } }) {
                sheet_panel(state);
            }
        }
        modal(state);
        add_menu(state);
    }
    // The field name under the pointer: a new one starts the wait for its help
    if (state->ui.tip_now != state->ui.tip_field) {
        state->ui.tip_field = state->ui.tip_now;
        state->ui.tip_since = GetTime();
    }
    // A press that nothing took ends any text editing
    if (state->in.pressed && !state->in.taken && state->edit.target != EDIT_NONE) ui_stop_edit(state, 1);
    Clay_RenderCommandArray cmds = Clay_EndLayout();
    publish_copy_hot(state);
    return cmds;
}

// ---- keyboard -----------------------------------------------------------------------------------

static void edit_insert(TextEdit *e, const char *s, int n)
{
    if (e->len + n >= (int) sizeof e->buf) n = (int) sizeof e->buf - 1 - e->len;
    if (n <= 0) return;
    memmove(e->buf + e->caret + n, e->buf + e->caret, (size_t) (e->len - e->caret + 1));
    memcpy(e->buf + e->caret, s, (size_t) n);
    e->len += n;
    e->caret += n;
}

static int prev_char(const TextEdit *e, int i)
{
    if (i <= 0) return 0;
    i--;
    while (i > 0 && (e->buf[i] & 0xC0) == 0x80) i--;
    return i;
}

static int next_char(const TextEdit *e, int i)
{
    if (i >= e->len) return e->len;
    i++;
    while (i < e->len && (e->buf[i] & 0xC0) == 0x80) i++;
    return i;
}

// One control key in a text box. Returns 1 when the text changed.
static int edit_key(State *state, int key)
{
    TextEdit *e = &state->edit;
    switch (key) {
        case KEYQ_BACKSPACE:
            if (e->caret == 0) return 0;
            {
                int p = prev_char(e, e->caret);
                memmove(e->buf + p, e->buf + e->caret, (size_t) (e->len - e->caret + 1));
                e->len -= e->caret - p;
                e->caret = p;
            }
            return 1;
        case KEYQ_DELETE:
            if (e->caret >= e->len) return 0;
            {
                int nx = next_char(e, e->caret);
                memmove(e->buf + e->caret, e->buf + nx, (size_t) (e->len - nx + 1));
                e->len -= nx - e->caret;
            }
            return 1;
        case KEYQ_LEFT:
            e->caret = prev_char(e, e->caret);
            break;
        case KEYQ_RIGHT:
            e->caret = next_char(e, e->caret);
            break;
        case KEYQ_HOME:
            e->caret = 0;
            break;
        case KEYQ_END:
            e->caret = e->len;
            break;
        case KEYQ_ENTER:
        case KEYQ_TAB:
            ui_stop_edit(state, 1);
            break;
        case KEYQ_ESCAPE:
            ui_stop_edit(state, 0);
            break;
        default:
            break;
    }
    e->blink_t = GetTime();
    return 0;
}

// One key with no text box open: the shortcuts
static void shortcut(State *state, int key, int shift)
{
    Ui *u = &state->ui;
    PlanModel *m = &state->model;
    if (key == KEYQ_ESCAPE) {
        if (u->menu_open) u->menu_open = 0;
        else if (u->modal != MODAL_NONE) u->modal = MODAL_NONE;
        else ui_select(state, -1, -1);
        return;
    }
    if (u->modal != MODAL_NONE) return;
    int c = key >= KEYQ_CHAR ? key - KEYQ_CHAR : 0;
    if (c == '?') {
        u->modal = MODAL_HELP;
        return;
    }
    int sel = u->selected_act;
    if (sel >= 0 && sel < m->plan.n_act) {
        if (key == KEYQ_DELETE || key == KEYQ_BACKSPACE) {
            const char *t = m->plan.act[sel].kind->title;
            ui_toast(state, COL_MUTED, "Deleted the %s", t);
            model_delete_activity(state, sel);
            u->selected_act = -1;
            return;
        }
        if (c == 'd' || c == 'D') {
            int i = model_duplicate_activity(state, sel);
            if (i >= 0) ui_select(state, i, -1);
        }
        int dir = key == KEYQ_RIGHT ? 1 : key == KEYQ_LEFT ? -1 : 0;
        if (dir) {
            char orig[PLAN_MAX_FIELDS][PLAN_VAL_MAX];
            memcpy(orig, m->plan.act[sel].val, sizeof orig);
            model_shift_activity(state, sel, orig, dir * (shift ? 60000LL : 10000LL));
        }
    }
    if (c == 'f' || c == 'F') timeline_fit_plan(state);
    if (!u->simple && (c == 'o' || c == 'O')) set_view(state, state->o3.open && !state->board.open ? 0 : 1);
    if (!u->simple && (c == 'b' || c == 'B')) set_view(state, state->board.open ? 0 : 2);
    if ((c == 'u' || c == 'U') && m->plan.aos_ms) timeline_goto(state, (double) m->plan.aos_ms - 20 * 60000.0, (double) m->plan.los_ms + 60 * 60000.0);
    if (c == 'n' || c == 'N') {
        record_home(state);
        orbit3d_face_now(state);
        double span = state->tl.goal_t1 - state->tl.goal_t0;
        double t = (double) now_ms();
        timeline_goto(state, t - span * 0.2, t + span * 0.8);
        board_follow_now(state);
    }
    if ((c == 'w' || c == 'W') && state->orbit.loaded == 1) timeline_goto(state, (double) state->orbit.t0_ms, (double) state->orbit.t1_ms);
}

void ui_keys(State *state)
{
    TextEdit *e = &state->edit;
    int changed = 0;
    // Text comes through raylib's character queue
    int ch;
    while ((ch = GetCharPressed()) > 0) {
        if (e->target == EDIT_NONE) continue;
        int n = 0;
        const char *u = CodepointToUTF8(ch, &n);
        edit_insert(e, u, n);
        changed = 1;
    }
    char paste[PLAN_VAL_MAX];
    int pn = js_take_paste(paste, sizeof paste);
    if (pn > 0 && e->target != EDIT_NONE) {
        // One line: line breaks become spaces, and a token loses its
        // surrounding white space
        for (int i = 0; i < pn; i++)
            if (paste[i] == '\n' || paste[i] == '\r' || paste[i] == '\t') paste[i] = ' ';
        int a = 0;
        while (a < pn && paste[a] == ' ') a++;
        while (pn > a && paste[pn - 1] == ' ') pn--;
        edit_insert(e, paste + a, pn - a);
        changed = 1;
    }
    // Control keys and shortcuts through the page's queue, in order
    int keys[32];
    int nk = js_take_keys(keys, 32);
    for (int i = 0; i < nk; i++) {
        int shift = keys[i] >= KEYQ_SHIFT;
        int key = keys[i] % KEYQ_SHIFT;
        if (e->target != EDIT_NONE) {
            // Printable keys are already in the text
            if (key < KEYQ_CHAR && edit_key(state, key)) changed = 1;
        } else {
            shortcut(state, key, shift);
        }
    }
    if (changed) e->blink_t = GetTime();
}

// ---- custom elements --------------------------------------------------------------------------

static void draw_logo(State *state, Clay_BoundingBox b)
{
    float cx = b.x + b.width / 2, cy = b.y + b.height / 2, r = b.width * 0.30f;
    gfx_circle(state, cx, cy, r + 2, col_alpha(COL_ACCENT, 0.15f));
    gfx_circle(state, cx, cy, r, (Clay_Color) { 30, 64, 120, 255 });
    gfx_circle(state, cx - r * 0.25f, cy - r * 0.25f, r * 0.55f, (Clay_Color) { 56, 120, 190, 255 });
    // A tilted orbit and the spacecraft going round it
    float a = 0.42f, rx = b.width * 0.48f, ry = b.width * 0.18f;
    float px = 0, py = 0;
    for (int i = 0; i <= 48; i++) {
        float t = (float) i / 48.0f * 2.0f * PI;
        float x = rx * cosf(t), y = ry * sinf(t);
        float qx = cx + x * cosf(a) - y * sinf(a), qy = cy + x * sinf(a) + y * cosf(a);
        int behind = sinf(t) < 0 && fabsf(x) < r;
        if (i > 0 && !behind) gfx_line(state, px, py, qx, qy, 1.2f, col_alpha(COL_ACCENT, 0.85f));
        px = qx;
        py = qy;
    }
    float t = (float) fmod(GetTime() * 0.6, 2.0 * PI);
    float x = rx * cosf(t), y = ry * sinf(t);
    gfx_circle(state, cx + x * cosf(a) - y * sinf(a), cy + x * sinf(a) + y * cosf(a), 2.6f, COL_UPLINK);
}

static void draw_textview(State *state, int which, Clay_BoundingBox b)
{
    const plan_text_t *t = which == 0 ? &state->model.agenda : &state->model.file;
    if (t->s == NULL) return;
    Screen *s = &state->screen;
    float clip_y0 = 0, clip_y1 = s->css_h;
    if (s->clip_n > 0) {
        clip_y0 = s->clip[s->clip_n - 1][1];
        clip_y1 = clip_y0 + s->clip[s->clip_n - 1][3];
    }
    const char *p = t->s, *end = t->s + t->n;
    int line = 0;
    while (p < end) {
        const char *nl = memchr(p, '\n', (size_t) (end - p));
        int len = (int) (nl ? nl - p : end - p);
        float y = b.y + 4 + (float) line * TEXT_LINE_H;
        if (y > clip_y1) break;
        if (y + TEXT_LINE_H >= clip_y0) {
            char num[16];
            int nn = snprintf(num, sizeof num, "%d", line + 1);
            float nw = gfx_measure(state, FONT_MONO, FS_TINY, num, nn);
            gfx_text(state, FONT_MONO, FS_TINY, b.x + TEXT_GUTTER_W - 12 - nw, y + 2, COL_FAINT, num, nn);
            float x = b.x + TEXT_GUTTER_W;
            int tag = which == 1 && len >= 2 && p[0] == '#' && p[1] == ':';
            if (tag) {
                // A line of the plan: the tag faint, an activity's [kind] in the
                // accent, a key muted and its value bright
                gfx_text(state, FONT_MONO, FS_SMALL, x, y, COL_FAINT, p, 2);
                float x2 = x + gfx_measure(state, FONT_MONO, FS_SMALL, "#: ", 3);
                const char *q = len > 3 ? p + 3 : p + len;
                int ql = len > 3 ? len - 3 : 0;
                if (ql > 0 && q[0] == '[') {
                    gfx_text(state, FONT_MONO, FS_SMALL, x2, y, COL_ACCENT, q, ql);
                } else {
                    const char *sp = memchr(q, ' ', (size_t) ql);
                    int head = sp ? (int) (sp - q) : ql;
                    gfx_text(state, FONT_MONO, FS_SMALL, x2, y, COL_MUTED, q, head);
                    if (sp) gfx_text(state, FONT_MONO, FS_SMALL, x2 + gfx_measure(state, FONT_MONO, FS_SMALL, q, head), y, COL_TEXT, sp, ql - head);
                }
            } else if (which == 1 && len >= 2 && p[0] == '#' && (p[1] == '!' || (len >= 7 && strncmp(p, "# HELD:", 7) == 0))) {
                // A held command, and the note saying why
                gfx_text(state, FONT_MONO, FS_SMALL, x, y, COL_ERROR, p, len);
            } else if (len > 0 && p[0] == '#') {
                // The table muted, each command bright and its tags dim
                gfx_text(state, FONT_MONO, FS_SMALL, x, y, COL_MUTED, p, len);
            } else {
                const char *at = memchr(p, '@', (size_t) len);
                int head = at ? (int) (at - p) : len;
                gfx_text(state, FONT_MONO, FS_SMALL, x, y, COL_TEXT, p, head);
                if (at) gfx_text(state, FONT_MONO, FS_SMALL, x + gfx_measure(state, FONT_MONO, FS_SMALL, p, head), y, COL_FAINT, at, len - head);
            }
        }
        line++;
        p = nl ? nl + 1 : end;
    }
}

static void draw_editbox(State *state, const Custom *c, Clay_BoundingBox b)
{
    int editing = c->a, font = c->value > 0 ? FONT_MONO : FONT_SANS_SEMI;
    const char *s = c->text ? c->text : "";
    int n = (int) strlen(s);
    float pad = 9, w = b.width - 2 * pad;
    int caret = editing ? state->edit.caret : n;
    float cx = gfx_measure(state, font, FS_LABEL, s, caret);
    float off = cx > w - 4 ? cx - (w - 4) : 0;
    gfx_clip_push(state, b.x + 2, b.y, b.width - 4, b.height);
    float ty = b.y + b.height / 2 - FS_LABEL / 2.0f - 1;
    if (n == 0 && !editing) gfx_text(state, FONT_SANS, FS_LABEL, b.x + pad, ty, COL_FAINT, "empty", 5);
    else gfx_text(state, font, FS_LABEL, b.x + pad - off, ty, COL_TEXT, s, (int) strlen(s));
    if (editing && fmod(GetTime() - state->edit.blink_t, 1.0) < 0.6) gfx_rect(state, b.x + pad - off + cx, b.y + 7, 1.5f, b.height - 14, COL_ACCENT);
    gfx_clip_pop(state);
}

void ui_draw_custom(State *state, void *data, Clay_BoundingBox b)
{
    Custom *c = data;
    if (c == NULL) return;
    switch (c->kind) {
        case CUSTOM_TIMELINE:
            timeline_draw(state, b);
            break;
        case CUSTOM_BOARD:
            board_draw(state, b);
            break;
        case CUSTOM_ORBIT3D:
            orbit3d_draw(state, b);
            break;
        case CUSTOM_LOGO:
            draw_logo(state, b);
            break;
        case CUSTOM_TEXTVIEW:
            draw_textview(state, c->a, b);
            break;
        case CUSTOM_EDITBOX:
            draw_editbox(state, c, b);
            break;
        case CUSTOM_SPINNER: {
            float d = state->screen.dpr;
            float a0 = (float) fmod(GetTime() * 360.0, 360.0);
            DrawRing((Vector2) { (b.x + b.width / 2) * d, (b.y + b.height / 2) * d }, (b.width / 2 - 2.5f) * d, (b.width / 2) * d, a0, a0 + 270, 32, gfx_color(COL_ACCENT));
            break;
        }
        case CUSTOM_ELBAR: {
            gfx_rrect(state, b.x, b.y, b.width, b.height, b.height / 2, COL_BG0);
            float f = c->value / 90.0f;
            if (f > 1) f = 1;
            gfx_rrect(state, b.x, b.y, b.width * f, b.height, b.height / 2, c->a ? COL_UPLINK : col_alpha(COL_PASS, 0.5f + 0.5f * f));
            break;
        }
        case CUSTOM_SLIDER: {
            int lo = (int) c->value, hi = c->b, val = c->a;
            float x0 = b.x + SLIDER_PAD, x1 = b.x + b.width - SLIDER_PAD, cy = b.y + b.height / 2;
            float f = hi > lo ? (float) (val - lo) / (float) (hi - lo) : 0.0f;
            if (f > 1) f = 1;
            float kx = x0 + f * (x1 - x0);
            gfx_rrect(state, x0, cy - 2, x1 - x0, 4, 2, COL_BORDER);
            gfx_rrect(state, x0, cy - 2, kx - x0, 4, 2, col_alpha(COL_ACCENT, 0.7f));
            gfx_circle(state, kx, cy, 7.0f, COL_BG0);
            gfx_circle(state, kx, cy, 5.5f, COL_ACCENT);
            break;
        }
        case CUSTOM_TEXT_FIT:
            if (c->text) gfx_text_fit(state, FONT_SANS, FS_SMALL, b.x, b.y, b.width, c->a ? COL_MUTED : COL_WARN, c->text);
            break;
        case CUSTOM_ARROW:
            gfx_arrow(state, b.x + b.width / 2, b.y + b.height / 2, 9, (float) c->a, (float) c->b, c->value > 0.5f ? COL_MUTED : COL_FAINT);
            break;
        case CUSTOM_TOGGLE: {
            int on = c->a;
            gfx_rrect(state, b.x, b.y, b.width, b.height, b.height / 2, on ? COL_ACCENT : COL_BORDER);
            float r = b.height / 2 - 3;
            gfx_circle(state, on ? b.x + b.width - r - 3 : b.x + r + 3, b.y + b.height / 2, r, on ? COL_ACCENT_INK : COL_MUTED);
            break;
        }
        default:
            break;
    }
}

// ---- overlay ------------------------------------------------------------------------------------

void ui_draw_overlay(State *state)
{
    timeline_draw_overlay(state);
    orbit3d_draw_overlay(state);
    board_draw_overlay(state);
    double now = GetTime();
    float y = state->screen.css_h - 24;
    for (int i = MAX_TOASTS - 1; i >= 0; i--) {
        Toast *t = &state->ui.toasts[i];
        if (t->msg[0] == '\0' || now > t->until_s) continue;
        float life = (float) (t->until_s - now);
        float a = life < 0.4f ? life / 0.4f : 1.0f;
        float w = gfx_measure(state, FONT_SANS_SEMI, FS_LABEL, t->msg, (int) strlen(t->msg)) + 44;
        float x = state->screen.css_w / 2 - w / 2;
        y -= 42;
        gfx_rrect(state, x + 2, y + 4, w, 34, 10, (Clay_Color) { 0, 0, 0, 120 * a });
        gfx_rrect(state, x, y, w, 34, 10, (Clay_Color) { 18, 27, 50, 250 * a });
        gfx_rrect_line(state, x, y, w, 34, 10, 1, col_alpha(t->color, 0.6f * a));
        gfx_circle(state, x + 17, y + 17, 4, col_alpha(t->color, a));
        gfx_text(state, FONT_SANS_SEMI, FS_LABEL, x + 30, y + 9, col_alpha(COL_TEXT, a), t->msg, (int) strlen(t->msg));
    }
}
