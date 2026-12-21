#include <math.h>
#include <stdio.h>
#include <string.h>

#include "raylib.h"

#include "board.h"
#include "gfx.h"
#include "model.h"
#include "orbit.h"
#include "prediction.h"
#include "ui.h"

// The columns' left edges and widths; a width of 0 drops the column when
// the board is too narrow for it
typedef struct
{
    float time, utc, cmd, act, where, sent, status;
    float x_time, x_utc, x_cmd, x_act, x_where, x_sent, x_status;
} Cols;

static Cols columns(float x0, float w)
{
    Cols c = { 0 };
    c.time = 8 * (FLAP_W + FLAP_GAP) + 12;
    c.utc = 74;
    c.act = 150;
    c.where = 118;
    c.sent = 96;
    c.status = 124;
    float fixed = c.time + c.utc + c.act + c.where + c.sent + c.status;
    // The command keeps at least this much; narrow boards lose the @tssent,
    // then UTC, then where it runs
    const float cmd_min = 200;
    if (w - fixed < cmd_min) {
        fixed -= c.sent;
        c.sent = 0;
    }
    if (w - fixed < cmd_min) {
        fixed -= c.utc;
        c.utc = 0;
    }
    if (w - fixed < cmd_min) {
        fixed -= c.where;
        c.where = 0;
    }
    c.cmd = w - fixed;
    if (c.cmd < 80) c.cmd = 80;
    float x = x0;
    c.x_time = x;
    x += c.time;
    c.x_utc = x;
    x += c.utc;
    c.x_cmd = x;
    x += c.cmd;
    c.x_act = x;
    x += c.act;
    c.x_where = x;
    x += c.where;
    c.x_sent = x;
    x += c.sent;
    c.x_status = x;
    return c;
}

// How many commands have run by now (the commands are in the order they run)
static int past_count(const PlanModel *m, long long now)
{
    int n = 0;
    while (n < m->n_cmds && m->cmds[n].t <= now) n++;
    return n;
}

// Where row i sits below the top of the rows, before scrolling: the line
// for now opens a gap before the first command still to come
static float row_y(int i, int n_past)
{
    return (float) i * BOARD_ROW_H + (i >= n_past ? BOARD_NOW_GAP : 0.0f);
}

static float content_h(const PlanModel *m)
{
    return (float) m->n_cmds * BOARD_ROW_H + BOARD_NOW_GAP;
}

static float max_scroll(const Board *b, const PlanModel *m)
{
    float s = content_h(m) - b->rows_h + 8.0f;
    return s > 0 ? s : 0;
}

void board_cmd_name(const State *state, int cmd, char *out, int n)
{
    const PlanModel *m = &state->model;
    out[0] = '\0';
    if (cmd < 0 || cmd >= m->n_cmds) return;
    const plan_entry_t *e = &m->entries.v[m->cmds[cmd].entry];
    const char *s = e->row >= 0 && e->row < m->rows.n ? m->rows.v[e->row].cmd : e->line;
    // "CTS1+name(args)": the name; an SSO+ command, which the ground
    // station runs, keeps its prefix
    if (strncmp(s, "CTS1+", 5) == 0) s += 5;
    int k = 0;
    while (s[k] && s[k] != '(' && s[k] != '@' && k < n - 1) {
        out[k] = s[k];
        k++;
    }
    out[k] = '\0';
}

// The command's arguments, "(blobs/x.blob,0,9000;5)", or ""
static const char *cmd_args(const State *state, int cmd)
{
    const PlanModel *m = &state->model;
    const plan_entry_t *e = &m->entries.v[m->cmds[cmd].entry];
    const char *s = e->row >= 0 && e->row < m->rows.n ? m->rows.v[e->row].cmd : "";
    const char *p = strchr(s, '(');
    return p ? p : "";
}

// What the satellite is over when a command runs, as up to three coloured
// words: the pass over RAO, the region it crosses, sunlight or shadow.
// Returns how many.
static int where_parts(State *state, long long t, char part[3][48], Clay_Color col[3])
{
    const Orbit *o = &state->orbit;
    int n = 0;
    if (o->loaded != 1) return 0;
    // The plan keeps the uplink AOS to the second, a little before the pass's
    int p = orbit_pass_during(o, t);
    if (p < 0) p = orbit_pass_during(o, t + 999);
    if (p >= 0) {
        int up = state->model.plan.aos_ms && o->passes[p].aos_ms / 1000 * 1000 == state->model.plan.aos_ms;
        snprintf(part[n], sizeof part[n], "%s %.0f\xC2\xB0", up ? "uplink" : "pass", o->passes[p].max_el);
        col[n++] = up ? COL_UPLINK : COL_PASS;
    }
    // Regions and shadow are known only as far as the scan has got
    if (t > o->scanned_ms) return n;
    int x = orbit_xing_at(o, t);
    if (x >= 0) {
        static const Clay_Color rc[MAG_REGION_COUNT] = { COL_CUSP, COL_AURORA, COL_STEVE };
        snprintf(part[n], sizeof part[n], "%s %s", o->regions[o->xing[x].region].name, o->xing[x].hemi > 0 ? "N" : "S");
        col[n++] = rc[o->xing[x].region];
    }
    int sh = orbit_shadow_at(o, t);
    snprintf(part[n], sizeof part[n], "%s", sh == SHADOW_UMBRA ? "umbra" : sh == SHADOW_PENUMBRA ? "penumbra" : "sunlit");
    col[n++] = sh == SHADOW_UMBRA ? COL_TRACK_UMBRA : sh == SHADOW_PENUMBRA ? COL_TRACK_PENUMBRA : COL_FAINT;
    return n;
}

// "in 5h 12m", "3m 05s ago", "now"
static void countdown(long long dt_ms, char *out, int n)
{
    if (llabs(dt_ms) < 1000) {
        snprintf(out, (size_t) n, "now");
        return;
    }
    char d[32];
    fmt_dur((double) llabs(dt_ms) / 1000.0, d, sizeof d);
    if (dt_ms > 0) snprintf(out, (size_t) n, "in %s", d);
    else snprintf(out, (size_t) n, "%s ago", d);
}

void board_cmd_tip(State *state, Tip *t, int cmd)
{
    PlanModel *m = &state->model;
    if (cmd < 0 || cmd >= m->n_cmds) return;
    const Cmd *c = &m->cmds[cmd];
    const plan_entry_t *e = &m->entries.v[c->entry];
    const plan_row_t *r = e->row >= 0 && e->row < m->rows.n ? &m->rows.v[e->row] : NULL;
    Clay_Color kc = c->act >= 0 && c->act < m->plan.n_act ? kind_color(kind_index(m->plan.act[c->act].kind)) : COL_TEXT;
    char name[96], s[200], a[64], b[64], d[48];
    board_cmd_name(state, cmd, name, sizeof name);
    tip_add(t, kc, "%s", name);
    const char *args = cmd_args(state, cmd);
    if (args[0]) {
        snprintf(s, sizeof s, "%s%s", name, args);
        tip_add(t, COL_TEXT, "%s", s);
    }
    long long now = now_ms();
    countdown(c->t - now, d, sizeof d);
    if (e->tsexec_ms == 0) {
        fmt_local(c->t, "%H:%M:%S L", a, sizeof a);
        snprintf(s, sizeof s, "runs on arrival, in the uplink pass from %s \xC2\xB7 %s", a, d);
    } else {
        fmt_local(c->t, "%a %d %b %H:%M:%S L", a, sizeof a);
        fmt_utc(c->t, "%H:%M:%SZ", b, sizeof b);
        snprintf(s, sizeof s, "runs %s \xC2\xB7 %s \xC2\xB7 %s", a, b, d);
    }
    tip_add(t, COL_ACCENT, "%s", s);
    // How it is sent: @tssent, and the copies that carry it
    if (e->tssent_ms == 0) snprintf(a, sizeof a, "@tssent 0, so every copy runs");
    else fmt_utc(e->tssent_ms, "@tssent %H:%M:%SZ", a, sizeof a);
    if (c->copies == 1) snprintf(b, sizeof b, "sent once");
    else if (c->randoms > 0) snprintf(b, sizeof b, "sent %d times, %d at random", c->copies, c->randoms);
    else snprintf(b, sizeof b, "sent %d times", c->copies);
    snprintf(s, sizeof s, "%s \xC2\xB7 %s", a, b);
    tip_add(t, COL_MUTED, "%s", s);
    if (r && r->mode == ROW_INTERVAL) {
        fmt_utc(r->exec_ms, "%H:%M:%SZ", a, sizeof a);
        fmt_utc(r->end_ms, "%H:%M:%SZ", b, sizeof b);
        snprintf(s, sizeof s, "every %d s from %s to %s", r->interval_s, a, b);
        tip_add(t, COL_MUTED, "%s", s);
    }
    if (c->act >= 0 && c->act < m->plan.n_act) {
        char lbl[160];
        timeline_act_label(&m->plan.act[c->act], lbl, sizeof lbl);
        snprintf(s, sizeof s, "from %s, activity %d", lbl, c->act + 1);
        tip_add(t, kc, "%s", s);
    }
    char part[3][48];
    Clay_Color pc[3];
    int np = where_parts(state, c->t, part, pc);
    if (np > 0) {
        int k = snprintf(s, sizeof s, "over");
        for (int i = 0; i < np && k < (int) sizeof s; i++) k += snprintf(s + k, sizeof s - (size_t) k, "%s %s", i ? " \xC2\xB7" : "", part[i]);
        tip_add(t, COL_MUTED, "%s", s);
    }
    if (r && r->notes[0]) {
        // The first line of its notes
        int k = 0;
        while (r->notes[k] && r->notes[k] != '\n' && k < (int) sizeof s - 1) {
            s[k] = r->notes[k];
            k++;
        }
        s[k] = '\0';
        tip_add(t, COL_FAINT, "%s", s);
    }
}

void board_follow_now(State *state)
{
    state->board.follow = 1;
}

void board_open(State *state, int open)
{
    Board *b = &state->board;
    b->open = open;
    b->hover = -1;
    b->press = -1;
    b->dragging = 0;
    if (open) {
        b->follow = 1;
        b->jump = 1;
    }
}

// ---- input --------------------------------------------------------------------------------

static int in_rows(const Board *b, float x, float y)
{
    return x >= b->box.x && x <= b->box.x + b->box.width && y >= b->rows_y && y <= b->rows_y + b->rows_h;
}

// The command in the row at y, as last drawn, or -1
static int row_at(State *state, float y)
{
    Board *b = &state->board;
    PlanModel *m = &state->model;
    float yy = y - b->rows_y + b->scroll;
    if (yy < 0) return -1;
    int n_past = past_count(m, now_ms());
    float past_h = (float) n_past * BOARD_ROW_H;
    int i;
    if (yy < past_h) i = (int) (yy / BOARD_ROW_H);
    else if (yy < past_h + BOARD_NOW_GAP) return -1;
    else i = n_past + (int) ((yy - past_h - BOARD_NOW_GAP) / BOARD_ROW_H);
    return i >= 0 && i < m->n_cmds ? i : -1;
}

void board_input(State *state)
{
    Board *b = &state->board;
    Input *in = &state->in;
    PlanModel *m = &state->model;
    b->hover = -1;
    if (!b->open || b->box.width <= 0 || state->ui.modal != MODAL_NONE || state->ui.menu_open) {
        b->press = -1;
        b->dragging = 0;
        return;
    }
    int inside = in->x >= b->box.x && in->x <= b->box.x + b->box.width && in->y >= b->box.y && in->y <= b->box.y + b->box.height;
    // Scrolling by hand lets go of now
    if (inside && in->wheel_px_y != 0) {
        b->goal += in->wheel_px_y;
        b->follow = 0;
    }
    if (in->pressed && !in->taken && in_rows(b, in->x, in->y)) {
        in->taken = 1;
        b->press = row_at(state, in->y);
        b->press_x = in->x;
        b->press_y = in->y;
        b->press_scroll = b->scroll;
        b->dragging = 0;
        // Marks the press as the board's, on a row or not
        if (b->press < 0) b->press = -2;
    }
    if (b->press != -1 && in->down) {
        float dx = in->x - b->press_x, dy = in->y - b->press_y;
        if (!b->dragging && dx * dx + dy * dy > DRAG_THRESHOLD_PX * DRAG_THRESHOLD_PX) b->dragging = 1;
        if (b->dragging) {
            b->goal = b->scroll = b->press_scroll - dy;
            b->follow = 0;
        }
    }
    if (in->released && b->press != -1) {
        if (!b->dragging && b->press >= 0 && b->press == row_at(state, in->y)) {
            int a = m->cmds[b->press].act;
            ui_select(state, a >= 0 && a < m->plan.n_act ? a : -1, -1);
        }
        b->press = -1;
        b->dragging = 0;
    }
    if (inside && !b->dragging && in_rows(b, in->x, in->y)) b->hover = row_at(state, in->y);
    // Keep now a row and a half below the top while following it
    int n_past = past_count(m, now_ms());
    if (b->follow) b->goal = row_y(n_past, n_past) - BOARD_NOW_GAP - 1.5f * BOARD_ROW_H;
    float hi = max_scroll(b, m);
    if (b->goal > hi) b->goal = hi;
    if (b->goal < 0) b->goal = 0;
    if (b->jump) {
        b->scroll = b->goal;
        b->jump = 0;
    }
    float k = GetFrameTime() * 14.0f;
    b->scroll += (b->goal - b->scroll) * (k > 1 ? 1 : k);
    if (fabsf(b->goal - b->scroll) < 0.3f) b->scroll = b->goal;
}

// ---- drawing ------------------------------------------------------------------------------

// Characters in split-flap tiles, each with the seam across its middle
static float flaps(State *state, float x, float y, const char *s, Clay_Color ink, float alpha)
{
    for (int i = 0; s[i]; i++) {
        float tx = x + (float) i * (FLAP_W + FLAP_GAP);
        if (s[i] != ':') {
            gfx_rrect(state, tx, y, FLAP_W, FLAP_H, 2, col_alpha(COL_FLAP, alpha));
            gfx_line(state, tx, y + FLAP_H / 2, tx + FLAP_W, y + FLAP_H / 2, 1, col_alpha(COL_BOARD, alpha));
        }
        float cw = gfx_measure(state, FONT_MONO, FS_BODY, s + i, 1);
        gfx_text(state, FONT_MONO, FS_BODY, tx + (FLAP_W - cw) / 2, y + 1, col_alpha(ink, alpha), s + i, 1);
    }
    return x + (float) strlen(s) * (FLAP_W + FLAP_GAP);
}

// Letters spread out, as the board's title
static void spaced(State *state, int font, int size, float x, float y, Clay_Color c, const char *s, float gap)
{
    for (int i = 0; s[i]; i++) {
        gfx_text(state, font, size, x, y, c, s + i, 1);
        x += gfx_measure(state, font, size, s + i, 1) + gap;
    }
}

// A rounded tag with its text, returning its width
static float pill(State *state, float x, float y, const char *s, Clay_Color bg, Clay_Color fg)
{
    float w = gfx_measure(state, FONT_SANS_BOLD, FS_TINY, s, (int) strlen(s)) + 12;
    gfx_rrect(state, x, y, w, 17, 4, bg);
    gfx_text(state, FONT_SANS_BOLD, FS_TINY, x + 6, y + 2, fg, s, (int) strlen(s));
    return w;
}

static void draw_head(State *state, float x0, float x1, float y, int n_past)
{
    PlanModel *m = &state->model;
    long long now = now_ms();
    spaced(state, FONT_SANS_BOLD, FS_BIG, x0, y + 2, COL_FLAP_INK, "DEPARTURES", 3);
    const char *sub = m->hold[0] ? m->hold : "Each command once, by its @tssent, in the order it runs";
    gfx_text_fit(state, FONT_SANS, FS_SMALL, x0, y + 28, x1 - x0 - 240, m->hold[0] ? COL_ERROR : COL_FAINT, sub);
    // The clock, in tiles, and how the plan stands against it
    char l[16], z[24], s[160];
    fmt_local(now, "%H:%M:%S", l, sizeof l);
    float cw = 8 * (FLAP_W + FLAP_GAP);
    float cx = x1 - cw - 14;
    flaps(state, cx, y + 2, l, COL_FLAP_INK, 1.0f);
    gfx_text(state, FONT_SANS_BOLD, FS_SMALL, cx + cw + 3, y + 5, COL_FLAP_INK, "L", 1);
    fmt_utc(now, "%H:%M:%SZ", z, sizeof z);
    int to_come = m->n_cmds - n_past;
    if (to_come > 0) {
        char d[48];
        countdown(m->cmds[n_past].t - now, d, sizeof d);
        snprintf(s, sizeof s, "%s  \xC2\xB7  %d run, %d to come, next %s", z, n_past, to_come, d);
    } else {
        snprintf(s, sizeof s, "%s  \xC2\xB7  %d run, none to come", z, n_past);
    }
    float sw = gfx_measure(state, FONT_SANS, FS_TINY, s, (int) strlen(s));
    gfx_text(state, FONT_SANS, FS_TINY, x1 - sw, y + 29, COL_MUTED, s, (int) strlen(s));
}

static void draw_titles(State *state, const Cols *c, float y)
{
    struct
    {
        float x, w;
        const char *s;
    } t[] = { { c->x_time, c->time, "TIME (L)" }, { c->x_utc, c->utc, "UTC" }, { c->x_cmd, c->cmd, "COMMAND" }, { c->x_act, c->act, "ACTIVITY" },
              { c->x_where, c->where, "OVER" }, { c->x_sent, c->sent, "@TSSENT" }, { c->x_status, c->status, "STATUS" } };
    for (int i = 0; i < (int) (sizeof t / sizeof t[0]); i++)
        if (t[i].w > 0) gfx_text(state, FONT_SANS_BOLD, FS_TINY, t[i].x, y + 4, COL_FAINT, t[i].s, (int) strlen(t[i].s));
}

static void draw_row(State *state, const Cols *c, int i, float y, int n_past, long long now)
{
    PlanModel *m = &state->model;
    Board *b = &state->board;
    const Cmd *cm = &m->cmds[i];
    const plan_entry_t *e = &m->entries.v[cm->entry];
    int past = i < n_past, next = i == n_past, held = !past && m->hold[0];
    int sel = cm->act >= 0 && cm->act == state->ui.selected_act;
    float al = past ? 0.5f : 1.0f;
    float x0 = c->x_time - 6, x1 = c->x_status + c->status;
    Clay_Color bg = i % 2 ? COL_BOARD_ROW : COL_BOARD;
    if (sel) bg = col_alpha(COL_ACCENT, 0.12f);
    if (b->hover == i) bg = COL_CARD_HI;
    gfx_rect(state, x0, y, x1 - x0, BOARD_ROW_H, bg);
    if (sel) gfx_rect(state, x0, y, 2, BOARD_ROW_H, COL_ACCENT);
    float ty = y + (BOARD_ROW_H - FLAP_H) / 2;
    float my = y + 8;
    char s[96], d[48];
    fmt_local(cm->t, "%H:%M:%S", s, sizeof s);
    flaps(state, c->x_time, ty, s, next ? COL_OK : COL_FLAP_INK, al);
    if (c->utc > 0) {
        fmt_utc(cm->t, "%H:%M:%SZ", s, sizeof s);
        gfx_text(state, FONT_MONO, FS_SMALL, c->x_utc, my, col_alpha(COL_MUTED, al), s, (int) strlen(s));
    }
    // The command: its name bright, its arguments after it, dim
    char name[96];
    board_cmd_name(state, i, name, sizeof name);
    float nw = gfx_measure(state, FONT_MONO, FS_SMALL, name, (int) strlen(name));
    float cw = c->cmd - 10;
    gfx_text_fit(state, FONT_MONO, FS_SMALL, c->x_cmd, my, cw, col_alpha(COL_TEXT, al), name);
    if (nw + 20 < cw) gfx_text_fit(state, FONT_MONO, FS_SMALL, c->x_cmd + nw, my, cw - nw, col_alpha(COL_FAINT, al), cmd_args(state, i));
    // What built it
    if (cm->act >= 0 && cm->act < m->plan.n_act) {
        const plan_activity_t *a = &m->plan.act[cm->act];
        int k = kind_index(a->kind);
        Clay_Color kc = kind_color(k);
        gfx_rect(state, c->x_act, y + 7, 3, BOARD_ROW_H - 14, col_alpha(kc, al));
        const char *tag = kind_short(k);
        float tw = gfx_measure(state, FONT_SANS_BOLD, FS_TINY, tag, (int) strlen(tag));
        gfx_text(state, FONT_SANS_BOLD, FS_TINY, c->x_act + 8, my + 1, col_alpha(kc, al), tag, (int) strlen(tag));
        char lbl[160];
        timeline_act_label(a, lbl, sizeof lbl);
        gfx_text_fit(state, FONT_SANS, FS_SMALL, c->x_act + 14 + tw, my, c->act - 22 - tw, col_alpha(COL_MUTED, al), lbl);
    }
    if (c->where > 0) {
        char part[3][48];
        Clay_Color pc[3];
        int np = where_parts(state, cm->t, part, pc);
        float x = c->x_where, xe = c->x_where + c->where - 8;
        for (int k = 0; k < np && x < xe; k++) {
            if (k) {
                gfx_text(state, FONT_SANS, FS_SMALL, x, my, col_alpha(COL_FAINT, al), "\xC2\xB7", 2);
                x += 8;
            }
            gfx_text_fit(state, FONT_SANS_SEMI, FS_SMALL, x, my, xe - x, col_alpha(pc[k], al), part[k]);
            x += gfx_measure(state, FONT_SANS_SEMI, FS_SMALL, part[k], (int) strlen(part[k])) + 4;
        }
    }
    if (c->sent > 0) {
        if (e->tssent_ms) fmt_utc(e->tssent_ms, "%H:%M:%SZ", s, sizeof s);
        else snprintf(s, sizeof s, "0");
        gfx_text(state, FONT_MONO, FS_SMALL, c->x_sent, my, col_alpha(COL_FAINT, al), s, (int) strlen(s));
        if (cm->copies > 1) {
            snprintf(d, sizeof d, "\xC3\x97%d", cm->copies);
            float sw = gfx_measure(state, FONT_MONO, FS_SMALL, s, (int) strlen(s));
            gfx_text(state, FONT_SANS_SEMI, FS_SMALL, c->x_sent + sw + 6, my, col_alpha(COL_MUTED, al), d, (int) strlen(d));
        }
    }
    // Where it stands: run, next, held, on arrival, or how long to go
    float x = c->x_status;
    float py = y + (BOARD_ROW_H - 17) / 2;
    countdown(cm->t - now, d, sizeof d);
    if (held) {
        x += pill(state, x, py, "HELD", col_alpha(COL_ERROR, 0.2f), COL_ERROR) + 6;
    } else if (next) {
        x += pill(state, x, py, "NEXT", COL_OK, COL_ACCENT_INK) + 6;
    } else if (!past && e->tsexec_ms == 0) {
        x += pill(state, x, py, "ON ARRIVAL", col_alpha(COL_UPLINK, 0.2f), COL_UPLINK) + 6;
    }
    gfx_text_fit(state, FONT_SANS_SEMI, FS_SMALL, x, my, c->x_status + c->status - x, past ? col_alpha(COL_MUTED, 0.7f) : next ? COL_OK : COL_TEXT, d);
}

void board_draw(State *state, Clay_BoundingBox box)
{
    Board *b = &state->board;
    PlanModel *m = &state->model;
    b->box = box;
    long long now = now_ms();
    int n_past = past_count(m, now);
    gfx_rrect(state, box.x + 4, box.y, box.width - 8, box.height - 4, 6, COL_BOARD);
    float x0 = box.x + 18, x1 = box.x + box.width - 22;
    draw_head(state, x0, x1, box.y + 10, n_past);
    Cols c = columns(x0, x1 - x0);
    float ty = box.y + 10 + BOARD_HEAD_H;
    draw_titles(state, &c, ty);
    gfx_line(state, x0 - 6, ty + BOARD_COLS_H, x1, ty + BOARD_COLS_H, 1, COL_BORDER);
    b->rows_y = ty + BOARD_COLS_H + 2;
    b->rows_h = box.y + box.height - 10 - b->rows_y;
    if (b->rows_h < BOARD_ROW_H) return;
    if (m->n_cmds == 0) {
        const char *s = m->build_err[0] ? m->build_err : "No commands yet: right-click the timeline or the globe to add an activity.";
        gfx_text_fit(state, FONT_SANS, FS_BODY, x0, b->rows_y + 14, x1 - x0, m->build_err[0] ? COL_ERROR : COL_MUTED, s);
        return;
    }
    gfx_clip_push(state, x0 - 6, b->rows_y, x1 - x0 + 12, b->rows_h);
    // Only the rows in sight
    int first = (int) ((b->scroll - BOARD_NOW_GAP) / BOARD_ROW_H) - 1;
    if (first < 0) first = 0;
    for (int i = first; i < m->n_cmds; i++) {
        float y = b->rows_y + row_y(i, n_past) - b->scroll;
        if (y > b->rows_y + b->rows_h) break;
        if (y + BOARD_ROW_H < b->rows_y) continue;
        draw_row(state, &c, i, y, n_past, now);
    }
    // The line for now, between what has run and what is to come
    float ny = b->rows_y + row_y(n_past, n_past) - BOARD_NOW_GAP / 2 - b->scroll;
    if (n_past == m->n_cmds) ny = b->rows_y + (float) n_past * BOARD_ROW_H + BOARD_NOW_GAP / 2 - b->scroll;
    if (ny > b->rows_y - 12 && ny < b->rows_y + b->rows_h + 12) {
        char l[32], s[48];
        fmt_local(now, "%H:%M:%S L", l, sizeof l);
        snprintf(s, sizeof s, "NOW  %s", l);
        float pw = pill(state, x0, ny - 8.5f, s, COL_NOW, COL_TEXT);
        gfx_line(state, x0 + pw + 6, ny, x1, ny, 1.5f, col_alpha(COL_NOW, 0.8f));
    }
    gfx_clip_pop(state);
    // Where the rows in sight are among them all
    float total = content_h(m);
    if (total > b->rows_h) {
        float th = b->rows_h * b->rows_h / total;
        if (th < 24) th = 24;
        float ms = max_scroll(b, m);
        float tyy = b->rows_y + (ms > 0 ? b->scroll / ms : 0) * (b->rows_h - th);
        gfx_rrect(state, x1 + 8, b->rows_y, 4, b->rows_h, 2, col_alpha(COL_BORDER, 0.6f));
        gfx_rrect(state, x1 + 8, tyy, 4, th, 2, COL_BORDER_HI);
    }
}

void board_draw_overlay(State *state)
{
    Board *b = &state->board;
    if (!b->open || b->hover < 0 || b->hover >= state->model.n_cmds || state->ui.modal != MODAL_NONE || state->ui.menu_open) return;
    Tip t = { 0 };
    board_cmd_tip(state, &t, b->hover);
    tip_add(&t, COL_FAINT, "%s", "Click to select its activity");
    tip_draw(state, state->in.x, state->in.y, &t);
}
