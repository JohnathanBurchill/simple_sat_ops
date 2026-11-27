/*

    Simple Satellite Operations  utils/mission_planner_tui.c

    mission_planner's screens. Four tabs:

      1 Status    when FrontierSat was last heard, its latest beacon and
                  its last 24 hours, with hourly sparklines
      2 Plan      the timeline -- passes over the station, sunlight and
                  shadow, auroral / cusp / STEVE crossings (upper half
                  block north, lower half south), and what the agenda has
                  each subsystem doing -- over the list of activities and
                  the selected one's fields and rows
      3 Agenda    the lines that will be exported, coloured by finding
      4 Findings  everything the checks found, Enter to go to it

    It draws with box and block characters, so it is built against the
    wide-character curses library, and sets the locale before starting.

    Copyright (C) 2026  Johnathan K Burchill

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.
*/

#include "mission_planner_tui.h"
#include "beacon_cts1.h"
#include "plan_export.h"
#include "plan_io.h"
#include "sso_paths.h"
#include "tcmd_lint.h"
#include "tcmd_spec.h"
#include "ui_textfield.h"

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <locale.h>
#include <math.h>
#include <ncurses.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

enum {
    // Chrome: the bars, tabs, frames, text kinds, selection, pop-ups
    C_BAR = 1, C_BAR_DIM, C_BAR_KEY, C_BAR_NAME, C_BAR_OK, C_BAR_WARN, C_BAR_ERR,
    C_TAB, C_TAB_OFF, C_FRAME, C_FOCUS, C_TITLE, C_DIM, C_LABEL, C_SET, C_SEL,
    C_MODAL, C_MODAL_DIM, C_MODAL_FRAME, C_MODAL_OK, C_MODAL_WARN, C_MODAL_ERR,
    // Meaning: severity and the status ages
    C_OK, C_WARN, C_ERR, C_NOTE, C_DANGER, C_ACCENT,
    // The timeline: axis, the orbit's lanes, the subsystems' lanes
    C_AXIS, C_NOW, C_PASS, C_UPLINK, C_SUN, C_PENUMBRA, C_UMBRA, C_AURORA, C_CUSP, C_STEVE,
    C_MPI, C_GNSS, C_ADCS, C_CAM, C_BCN, C_DL, C_HILITE, C_SPARK, C_GRID,
};

// Each pair in a 256-colour terminal (xterm indices) and, where there are
// only the eight basic colours, the nearest of those (the bar's status
// figures become chips there, since red or green on blue cannot be read). Built for a dark
// background: neutral greys for the chrome, a sky-blue accent, a teal-blue
// selection, the severities kept to green, amber, coral and red, and a hue
// of its own for every timeline lane, the north-south light of the aurora
// green and STEVE's mauve among them.
typedef struct {
    short pair, fg, bg, fg8, bg8;
} palette_t;

static const palette_t PALETTE[] = {
    { C_BAR,         252, 236, COLOR_WHITE,   COLOR_BLUE },
    { C_BAR_DIM,     244, 236, COLOR_WHITE,   COLOR_BLUE },
    { C_BAR_KEY,     117, 236, COLOR_YELLOW,  COLOR_BLUE },
    { C_BAR_NAME,    231, 236, COLOR_WHITE,   COLOR_BLUE },
    { C_BAR_OK,      114, 236, COLOR_BLACK,   COLOR_GREEN },
    { C_BAR_WARN,    214, 236, COLOR_BLACK,   COLOR_YELLOW },
    { C_BAR_ERR,     203, 236, COLOR_WHITE,   COLOR_RED },
    { C_TAB,          16, 117, COLOR_BLACK,   COLOR_CYAN },
    { C_TAB_OFF,     248, 236, COLOR_WHITE,   -1 },
    { C_FRAME,       239,  -1, COLOR_BLUE,    -1 },
    { C_FOCUS,        67,  -1, COLOR_CYAN,    -1 },
    { C_TITLE,       117,  -1, COLOR_CYAN,    -1 },
    { C_DIM,         244,  -1, COLOR_WHITE,   -1 },
    { C_LABEL,       109,  -1, COLOR_CYAN,    -1 },
    { C_SET,         230,  -1, COLOR_WHITE,   -1 },
    { C_SEL,         231,  24, COLOR_WHITE,   COLOR_BLUE },
    { C_MODAL,       252, 235, COLOR_WHITE,   -1 },
    { C_MODAL_DIM,   244, 235, COLOR_WHITE,   -1 },
    { C_MODAL_FRAME,  67, 235, COLOR_CYAN,    -1 },
    { C_MODAL_OK,    114, 235, COLOR_GREEN,   -1 },
    { C_MODAL_WARN,  214, 235, COLOR_YELLOW,  -1 },
    { C_MODAL_ERR,   203, 235, COLOR_RED,     -1 },
    { C_OK,          114,  -1, COLOR_GREEN,   -1 },
    { C_WARN,        214,  -1, COLOR_YELLOW,  -1 },
    { C_ERR,         203,  -1, COLOR_RED,     -1 },
    { C_NOTE,        110,  -1, COLOR_CYAN,    -1 },
    { C_DANGER,      231, 124, COLOR_WHITE,   COLOR_RED },
    { C_ACCENT,      117,  -1, COLOR_CYAN,    -1 },
    { C_AXIS,        242,  -1, COLOR_WHITE,   -1 },
    { C_NOW,         203,  -1, COLOR_RED,     -1 },
    { C_PASS,         71,  -1, COLOR_GREEN,   -1 },
    { C_UPLINK,      214,  -1, COLOR_YELLOW,  -1 },
    { C_SUN,         136,  -1, COLOR_YELLOW,  -1 },
    { C_PENUMBRA,     61,  -1, COLOR_BLUE,    -1 },
    { C_UMBRA,        26,  -1, COLOR_BLUE,    -1 },
    { C_AURORA,       48,  -1, COLOR_GREEN,   -1 },
    { C_CUSP,         44,  -1, COLOR_CYAN,    -1 },
    { C_STEVE,       171,  -1, COLOR_MAGENTA, -1 },
    { C_MPI,         211,  -1, COLOR_MAGENTA, -1 },
    { C_GNSS,        179,  -1, COLOR_YELLOW,  -1 },
    { C_ADCS,         75,  -1, COLOR_CYAN,    -1 },
    { C_CAM,         229,  -1, COLOR_YELLOW,  -1 },
    { C_BCN,         103,  -1, COLOR_WHITE,   -1 },
    { C_DL,          152,  -1, COLOR_CYAN,    -1 },
    { C_HILITE,      231,  -1, COLOR_WHITE,   -1 },
    { C_SPARK,       116,  -1, COLOR_CYAN,    -1 },
    { C_GRID,        238,  -1, -1,            -1 },
};

// curses' attributes are unsigned; this file mixes them with colour pairs as int.
#define BOLD ((int) A_BOLD)

typedef enum { TAB_STATUS, TAB_PLAN, TAB_AGENDA, TAB_FINDINGS, TAB_N } tab_t;

typedef struct {
    mp_app_t *a;
    int offline;
    tab_t tab;
    int sel, editing, field;
    int agenda_top;
    int find_sel, find_top;
    long long view_t0, view_span;
    char msg[512];
    int msg_attr;
    int color;
    // 256 colours: faint enough for gridlines
    int rich;
    int act_top;
    // The selected activity's pane: scrolled this far, for this activity,
    // and how many lines a page is
    int detail_top, detail_sel, detail_page;
} ui_t;

static const long long ZOOMS[] = {
    3600000LL, 3 * 3600000LL, 6 * 3600000LL, 12 * 3600000LL, 24 * 3600000LL, 48 * 3600000LL,
};
#define N_ZOOMS ((int)(sizeof ZOOMS / sizeof ZOOMS[0]))

static long long now_ms(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (long long) tv.tv_sec * 1000LL + tv.tv_usec / 1000;
}

// ---- drawing helpers -----------------------------------------------------------

static int A(ui_t *u, int pair)
{
    if (u->color) return (int) COLOR_PAIR(pair);
    // Without colour the bars, tabs, selection and danger still stand out
    switch (pair) {
        case C_BAR: case C_BAR_DIM: case C_BAR_KEY: case C_BAR_NAME: case C_BAR_OK:
        case C_BAR_WARN: case C_BAR_ERR: case C_TAB: case C_SEL: case C_DANGER:
            return A_REVERSE;
        case C_SET: case C_TITLE: case C_HILITE:
            return BOLD;
    }
    return 0;
}

// Bytes of s that fit in w columns.
static size_t u8_fit(const char *s, int w)
{
    size_t i = 0;
    int cols = 0;
    while (s[i]) {
        if (((unsigned char) s[i] & 0xC0) != 0x80) {
            if (cols == w) break;
            cols++;
        }
        i++;
    }
    return i;
}

static void put(int y, int x, int w, int attr, const char *s)
{
    if (y < 0 || y >= LINES || x >= COLS || w <= 0) return;
    if (x + w > COLS) w = COLS - x;
    attron(attr);
    mvaddnstr(y, x, s, (int) u8_fit(s, w));
    attroff(attr);
}

__attribute__((format(printf, 5, 6)))
static void putf(int y, int x, int w, int attr, const char *fmt, ...)
{
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    put(y, x, w, attr, buf);
}

static void fill(int y, int x, int w, int attr)
{
    if (y < 0 || y >= LINES) return;
    attron(attr);
    for (int i = 0; i < w && x + i < COLS; ++i) mvaddch(y, x + i, ' ');
    attroff(attr);
}

// A rounded box. `border` is its colour pair: C_FRAME, C_FOCUS for the
// pane the keys act on, C_MODAL_FRAME for a pop-up.
static void frame_in(ui_t *u, int y, int x, int h, int w, const char *title, int border)
{
    if (h < 2 || w < 2) return;
    int at = A(u, border);
    attron(at);
    mvaddstr(y, x, "╭");
    for (int i = 1; i < w - 1; ++i) mvaddstr(y, x + i, "─");
    mvaddstr(y, x + w - 1, "╮");
    for (int r = 1; r < h - 1; ++r) {
        mvaddstr(y + r, x, "│");
        mvaddstr(y + r, x + w - 1, "│");
    }
    mvaddstr(y + h - 1, x, "╰");
    for (int i = 1; i < w - 1; ++i) mvaddstr(y + h - 1, x + i, "─");
    mvaddstr(y + h - 1, x + w - 1, "╯");
    attroff(at);
    int tat = border == C_MODAL_FRAME ? A(u, C_MODAL_FRAME) : A(u, C_TITLE);
    if (title && *title) putf(y, x + 2, w - 4, tat | BOLD, " %s ", title);
}

static void frame(ui_t *u, int y, int x, int h, int w, const char *title)
{
    frame_in(u, y, x, h, w, title, C_FRAME);
}

// A pop-up: a raised panel with its own frame.
static void panel(ui_t *u, int y, int x, int h, int w, const char *title)
{
    for (int r = 0; r < h; ++r) fill(y + r, x, w, A(u, C_MODAL));
    frame_in(u, y, x, h, w, title, C_MODAL_FRAME);
}

__attribute__((format(strftime, 4, 0)))
static void t_utc(long long ms, char *o, size_t n, const char *fmt)
{
    time_t t = (time_t)(ms / 1000);
    struct tm tm;
    gmtime_r(&t, &tm);
    strftime(o, n, fmt, &tm);
}

__attribute__((format(strftime, 4, 0)))
static void t_local(long long ms, char *o, size_t n, const char *fmt)
{
    time_t t = (time_t)(ms / 1000);
    struct tm tm;
    localtime_r(&t, &tm);
    strftime(o, n, fmt, &tm);
}

static void age_text(long long now, long long t, char *out, size_t n)
{
    if (t <= 0) {
        snprintf(out, n, "never");
        return;
    }
    long long s = (now - t) / 1000;
    if (s < 0) snprintf(out, n, "in %lldm", -s / 60);
    else if (s < 3600) snprintf(out, n, "%lldm ago", s / 60);
    else if (s < 86400) snprintf(out, n, "%lldh %02lldm ago", s / 3600, (s % 3600) / 60);
    else snprintf(out, n, "%lldd %lldh ago", s / 86400, (s % 86400) / 3600);
}

static int age_attr(ui_t *u, long long now, long long t)
{
    if (t <= 0) return A(u, C_ERR);
    long long h = (now - t) / 3600000LL;
    return h < 3 ? A(u, C_OK) : h < 12 ? A(u, C_WARN) : A(u, C_ERR);
}

static int sev_attr(ui_t *u, int sev)
{
    switch (sev) {
        case SEV_DANGER: return A(u, C_DANGER) | BOLD;
        case SEV_ERROR:  return A(u, C_ERR) | BOLD;
        case SEV_WARN:   return A(u, C_WARN);
        case SEV_INFO:   return A(u, C_NOTE);
    }
    return 0;
}

static const char *sev_mark(int sev)
{
    switch (sev) {
        case SEV_DANGER: return "☠";
        case SEV_ERROR:  return "✖";
        case SEV_WARN:   return "▲";
        case SEV_INFO:   return "•";
    }
    return " ";
}

// A message for the bottom bar; kind is C_OK, C_WARN, C_ERR or 0.
__attribute__((format(printf, 3, 4)))
static void say(ui_t *u, int kind, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(u->msg, sizeof u->msg, fmt, ap);
    va_end(ap);
    u->msg_attr = kind;
}

// ---- per-activity summaries ----------------------------------------------------

static int act_worst(const mp_app_t *a, int act)
{
    int w = -1;
    for (int i = 0; i < a->findings.n; ++i)
        if (a->findings.v[i].act == act && (int) a->findings.v[i].sev > w) w = a->findings.v[i].sev;
    return w;
}

static long long act_first_time(const mp_app_t *a, int act)
{
    long long t = 0;
    for (int i = 0; i < a->rows.n; ++i)
        if (a->rows.v[i].act == act && a->rows.v[i].exec_ms > 0
            && (t == 0 || a->rows.v[i].exec_ms < t))
            t = a->rows.v[i].exec_ms;
    return t;
}

static void act_summary(const plan_activity_t *x, char *out, size_t n)
{
    const char *k = x->kind->name;
    if (strcmp(k, "raw") == 0) {
        const char *c = plan_get(x, "cmd");
        snprintf(out, n, "%s", strncmp(c, "CTS1+", 5) == 0 ? c + 5 : c);
    } else if (strcmp(k, "mpi_run") == 0) {
        const char *t = plan_get(x, "target");
        if (strcmp(t, "time") == 0) snprintf(out, n, "pointing %s", plan_get(x, "pointing"));
        else snprintf(out, n, "%s %s%s, %s", t, strcmp(t, "umbra") ? plan_get(x, "hemi") : "",
                      strcmp(plan_get(x, "dark"), "umbra") == 0 ? " dark" : "", plan_get(x, "pointing"));
    } else if (strcmp(k, "gnss") == 0 || strcmp(k, "beacon") == 0) {
        snprintf(out, n, "%s", plan_get(x, "action"));
    } else if (strcmp(k, "downlink") == 0) {
        snprintf(out, n, "%s", plan_get(x, "file"));
    } else if (strcmp(k, "camera") == 0) {
        snprintf(out, n, "light %s", plan_get(x, "light"));
    } else if (strcmp(k, "adcs") == 0) {
        snprintf(out, n, "ctl %s est %s", plan_get(x, "control"), plan_get(x, "estimation"));
    } else {
        out[0] = '\0';
    }
}

// ---- bars ------------------------------------------------------------------------

// Text on a bar from column *x, advancing it; nothing past the screen.
__attribute__((format(printf, 4, 5)))
static void seg(int y, int *x, int attr, const char *fmt, ...)
{
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (*x >= COLS - 1) return;
    put(y, *x, COLS - 1 - *x, attr, buf);
    int cols = 0;
    for (const char *p = buf; *p; ++p)
        if (((unsigned char) *p & 0xC0) != 0x80) cols++;
    *x += cols;
}

static void draw_top(ui_t *u)
{
    mp_app_t *a = u->a;
    fill(0, 0, COLS, A(u, C_BAR));
    // Most important first: a narrow terminal cuts the bar from the right
    int x = 1;
    int sep = A(u, C_BAR_DIM);
    const char *bar = " │ ";

    const char *name = a->plan_path[0] ? strrchr(a->plan_path, '/') : NULL;
    name = name ? name + 1 : (a->plan_path[0] ? a->plan_path : "new plan");
    seg(0, &x, A(u, C_BAR_NAME) | BOLD, "%s", name);
    if (a->dirty) seg(0, &x, A(u, C_BAR_WARN) | BOLD, " ●");
    seg(0, &x, sep, "%s", bar);

    if (a->plan.aos_ms) {
        char s0[24], s1[16], l0[16];
        t_utc(a->plan.aos_ms, s0, sizeof s0, "%m-%d %H:%M");
        t_utc(a->plan.los_ms, s1, sizeof s1, "%H:%MZ");
        t_local(a->plan.aos_ms, l0, sizeof l0, "%H:%ML");
        seg(0, &x, sep, "uplink ");
        seg(0, &x, A(u, C_BAR) | BOLD, "%s–%s", s0, s1);
        seg(0, &x, sep, " %s", l0);
    } else {
        seg(0, &x, A(u, C_BAR_WARN), "no uplink pass");
    }
    seg(0, &x, sep, "%s", bar);

    int count[4];
    plan_findings_count(&a->findings, count);
    int nerr = count[SEV_ERROR] + count[SEV_DANGER];
    seg(0, &x, nerr ? A(u, C_BAR_ERR) | BOLD : sep, "✖ %d", nerr);
    seg(0, &x, sep, " ");
    seg(0, &x, count[SEV_WARN] ? A(u, C_BAR_WARN) : sep, "▲ %d", count[SEV_WARN]);
    seg(0, &x, sep, "%s", bar);

    long long heard = plan_status_last_heard(&a->status);
    char age[32];
    age_text(now_ms(), heard, age, sizeof age);
    long long hh = heard ? (now_ms() - heard) / 3600000LL : 999;
    seg(0, &x, sep, "heard ");
    seg(0, &x, (hh < 3 ? A(u, C_BAR_OK) : hh < 12 ? A(u, C_BAR_WARN) : A(u, C_BAR_ERR)) | BOLD,
        "%s", age);
    seg(0, &x, sep, "%s", bar);

    int queued = plan_queue_entries(&a->entries) + (a->cctx.pending > 0 ? a->cctx.pending : 0);
    seg(0, &x, queued > PLAN_AGENDA_SLOTS ? A(u, C_BAR_ERR) | BOLD
               : queued > PLAN_AGENDA_SLOTS_WARN ? A(u, C_BAR_WARN) : A(u, C_BAR), "%d", queued);
    seg(0, &x, sep, "/750 queued, ");
    double upl = plan_uplink_seconds(&a->entries, &a->cctx, NULL);
    double pass_s = a->plan.los_ms > a->plan.aos_ms ? (a->plan.los_ms - a->plan.aos_ms) / 1000.0 : 0;
    seg(0, &x, pass_s > 0 && upl > pass_s ? A(u, C_BAR_WARN) : A(u, C_BAR), "%.0f s", upl);
    seg(0, &x, sep, " to send");
}

static void draw_tabs(ui_t *u)
{
    static const char *const NAMES[TAB_N] = { "1 Status", "2 Plan", "3 Agenda", "4 Findings" };
    fill(1, 0, COLS, 0);
    int x = 1;
    for (int t = 0; t < TAB_N; ++t) {
        int at = t == (int) u->tab ? A(u, C_TAB) | BOLD : A(u, C_TAB_OFF);
        seg(1, &x, at, " %s ", NAMES[t]);
        x++;
    }
    mp_app_t *a = u->a;
    x += 2;
    if (a->orbit.state == 1) seg(1, &x, A(u, C_WARN), "◌ working out the orbit…");
    else if (a->orbit.state == -1) seg(1, &x, A(u, C_ERR), "✖ %s", a->orbit.err);
    else if (a->sn_msg[0]) seg(1, &x, A(u, C_DIM), "%s", a->sn_msg);
    // The program's name, at the right when there is room for it
    const char *me = "◆ mission_planner";
    int mx = COLS - 1 - 17;
    if (mx > x + 2) {
        put(1, mx, 2, A(u, C_ACCENT) | BOLD, "◆");
        put(1, mx + 2, 15, A(u, C_DIM) | BOLD, me + strlen("◆ "));
    }
}

// Key hints: "keys what  keys what", each key drawn in the key colour.
// Key hints ("key what  key what  ...") from column x, each whole or not
// at all, ending before column limit; the column after the last.
static int hints(ui_t *u, int y, int x, int limit, const char *text)
{
    const char *p = text;
    int first = 1;
    while (*p) {
        const char *end = strstr(p, "  ");
        size_t len = end ? (size_t)(end - p) : strlen(p);
        if (x + (first ? 0 : 2) + (int) len > limit) break;
        if (!first) seg(y, &x, A(u, C_BAR_DIM), "  ");
        size_t kl = 0;
        while (kl < len && p[kl] != ' ') kl++;
        seg(y, &x, A(u, C_BAR_KEY) | BOLD, "%.*s", (int) kl, p);
        seg(y, &x, A(u, C_BAR), "%.*s", (int)(len - kl), p + kl);
        first = 0;
        if (!end) break;
        p = end + 2;
    }
    return x;
}

static void draw_bottom(ui_t *u)
{
    // Each tab's own keys, most used first, and at the right the ones that
    // work on every tab, which a narrow terminal keeps
    static const char *const KEYS[TAB_N] = {
        "r reload  1-4 tabs",
        ("e edit  a add  t snap  c command  u uplink  j/k select  d delete  y copy  J/K move  "
         "h/l pan  +/- zoom  PgUp/PgDn pane"),
        "j/k scroll  PgUp/PgDn page  g/G ends",
        "j/k select  Enter go to it",
    };
    static const char GLOBAL[] = "w save plan  x export agenda  p picture  ? help  q quit";
    fill(LINES - 1, 0, COLS, A(u, C_BAR));
    if (u->msg[0]) {
        int kind = u->msg_attr == C_OK ? C_BAR_OK : u->msg_attr == C_WARN ? C_BAR_WARN
                 : u->msg_attr == C_ERR ? C_BAR_ERR : C_BAR;
        const char *mark = kind == C_BAR_OK ? "✔ " : kind == C_BAR_WARN ? "▲ "
                         : kind == C_BAR_ERR ? "✖ " : "";
        int x = 1;
        seg(LINES - 1, &x, A(u, kind) | BOLD, "%s", mark);
        seg(LINES - 1, &x, A(u, kind == C_BAR ? C_BAR : kind), "%s", u->msg);
    } else if (u->editing) {
        hints(u, LINES - 1, 1, COLS - 1, "j/k field  Enter change  Space toggle  Esc done");
    } else {
        int gx = COLS - 1 - (int) strlen(GLOBAL);
        if (gx < 1) gx = 1;
        hints(u, LINES - 1, gx, COLS - 1, GLOBAL);
        if (gx > 4) hints(u, LINES - 1, 1, gx - 3, KEYS[u->tab]);
    }
}

// ---- status ----------------------------------------------------------------------

static void sparkline(const status_series_t *x, char *out, size_t n)
{
    static const char *const BLOCK[8] = { "▁", "▂", "▃", "▄", "▅", "▆", "▇", "█" };
    double lo = x->min, hi = x->max;
    size_t k = 0;
    out[0] = '\0';
    for (int b = 0; b < STATUS_BINS; ++b) {
        const char *g = " ";
        if (x->bin_n[b] > 0) {
            int lvl = hi > lo ? (int) lround((x->bin[b] - lo) / (hi - lo) * 7.0) : 3;
            if (lvl < 0) lvl = 0;
            if (lvl > 7) lvl = 7;
            g = BLOCK[lvl];
        }
        size_t gl = strlen(g);
        if (k + gl + 1 >= n) break;
        memcpy(out + k, g, gl);
        k += gl;
        out[k] = '\0';
    }
}

static void draw_status(ui_t *u, int y0, int h)
{
    mp_app_t *a = u->a;
    plan_status_t *s = &a->status;
    long long now = now_ms();
    int wide = COLS >= 120;
    int lw = wide ? COLS / 2 : COLS;
    int y = y0, x;
    int lab = A(u, C_LABEL), dim = A(u, C_DIM);
    char t1[48], t2[48];

    frame(u, y, 0, 7, lw, "Last heard");
    x = 2;
    seg(y + 1, &x, lab, "%-17s", "SatNOGS network");
    if (s->sn_last_end_ms) {
        age_text(now, s->sn_last_end_ms, t1, sizeof t1);
        t_utc(s->sn_last_end_ms, t2, sizeof t2, "%Y-%m-%d %H:%MZ");
        seg(y + 1, &x, age_attr(u, now, s->sn_last_end_ms) | BOLD, "%-14s", t1);
        seg(y + 1, &x, dim, " %s  ", t2);
        seg(y + 1, &x, 0, "%s", s->sn_last_station);
        seg(y + 1, &x, dim, ", %d frames", s->sn_last_frames);
    } else {
        seg(y + 1, &x, A(u, C_WARN), "nothing with frames in %d listed hour(s)", s->sn_hours_listed);
    }
    static const char *const ORIG[ORIGIN_N] = { "this station", "SatNOGS decoded" };
    for (int o = 0; o < ORIGIN_N; ++o) {
        x = 2;
        age_text(now, s->last_beacon_ms[o], t1, sizeof t1);
        seg(y + 2 + o, &x, lab, "%-17s", ORIG[o]);
        seg(y + 2 + o, &x, age_attr(u, now, s->last_beacon_ms[o]) | BOLD, "%-14s", t1);
        if (s->last_beacon_ms[o]) {
            t_utc(s->last_beacon_ms[o], t2, sizeof t2, "%Y-%m-%d %H:%MZ");
            seg(y + 2 + o, &x, dim, " %s  beacon", t2);
        }
    }
    age_text(now, s->sn_newest_listing_ms, t1, sizeof t1);
    putf(y + 4, 2, lw - 4, dim, "SatNOGS listings: %d of the last 25 hours cached, newest %s",
         s->sn_hours_listed, t1);
    if (!s->db_ok) putf(y + 5, 2, lw - 4, A(u, C_ERR), "✖ %s", s->db_err);
    else putf(y + 5, 2, lw - 4, dim, "observations in 24 h: %d, %d with frames",
              s->sn_obs_24h, s->sn_heard_24h);
    y += 7;

    int bh = 9;
    frame(u, y, 0, bh, lw, "Latest beacon");
    if (s->have_basic) {
        COMMS_beacon_basic_packet_t b;
        memcpy(&b, s->basic, sizeof b);
        char n1[24], n2[24], n3[24];
        age_text(now, s->basic_ms, t1, sizeof t1);
        x = 2;
        seg(y + 1, &x, age_attr(u, now, s->basic_ms) | BOLD, "%s", t1);
        seg(y + 1, &x, dim, "  from %s", s->basic_origin == ORIGIN_SATNOGS ? "SatNOGS" : "this station");

        x = 2;
        seg(y + 2, &x, lab, "state ");
        seg(y + 2, &x, BOLD, "%-14s",
            beacon_enum_name(BEACON_ENUM_OP_STATE, b.cts1_operation_state, n1, sizeof n1));
        seg(y + 2, &x, lab, "EPS ");
        seg(y + 2, &x, b.eps_mode_enum == 1 ? BOLD : A(u, C_WARN) | BOLD, "%s",
            beacon_enum_name(BEACON_ENUM_EPS_MODE, b.eps_mode_enum, n2, sizeof n2));

        int batt = b.eps_battery_voltage_mV < 14000 ? A(u, C_ERR) : b.eps_battery_voltage_mV < 15000
                   ? A(u, C_WARN) : A(u, C_OK);
        x = 2;
        seg(y + 3, &x, lab, "battery ");
        seg(y + 3, &x, batt | BOLD, "%.2f V %3u%%", b.eps_battery_voltage_mV / 1000.0,
            b.eps_battery_percent);
        seg(y + 3, &x, lab, "    solar in ");
        seg(y + 3, &x, 0, "%.1f W", b.eps_total_pcu_power_input_cW / 100.0);
        seg(y + 3, &x, lab, "  out ");
        seg(y + 3, &x, 0, "%.1f W", b.eps_total_pcu_power_output_cW / 100.0);

        t_utc(s->basic_ms - (long long) b.uptime_ms, t2, sizeof t2, "%m-%d %H:%MZ");
        x = 2;
        seg(y + 4, &x, lab, "up ");
        seg(y + 4, &x, 0, "%.1f h", b.uptime_ms / 3600000.0);
        seg(y + 4, &x, dim, " since %s", t2);
        seg(y + 4, &x, lab, "   last reboot ");
        seg(y + 4, &x, 0, "%s", beacon_enum_name(BEACON_ENUM_REBOOT_REASON, b.reboot_reason, n3, sizeof n3));

        int q = b.total_tcmd_queued_count;
        x = 2;
        seg(y + 5, &x, lab, "agenda ");
        seg(y + 5, &x, q > PLAN_AGENDA_SLOTS_WARN ? A(u, C_WARN) | BOLD : BOLD, "%u", q);
        seg(y + 5, &x, dim, " queued, %u pending", b.pending_queued_tcmd_count);
        seg(y + 5, &x, lab, "   last uplink ");
        seg(y + 5, &x, 0, "%.1f h", b.duration_since_last_uplink_ms / 3600000.0);
        seg(y + 5, &x, dim, " before");

        x = 2;
        seg(y + 6, &x, lab, "clock ");
        seg(y + 6, &x, 0, "%+.1f s", ((long long) b.unix_epoch_time_ms - s->basic_ms) / 1000.0);
        seg(y + 6, &x, lab, "   GNSS ");
        seg(y + 6, &x, 0, "%s", beacon_enum_name(BEACON_ENUM_GNSS_RX_MODE, b.gnss_rx_mode_enum, n1, sizeof n1));
        seg(y + 6, &x, lab, "   MPI ");
        seg(y + 6, &x, 0, "%s",
            beacon_enum_name(BEACON_ENUM_MPI_TRANSCEIVER, b.mpi_transceiver_state_enum, n2, sizeof n2));
        seg(y + 6, &x, lab, "   OBC ");
        seg(y + 6, &x, 0, "%.1f C", b.obc_temperature_cC / 100.0);
        if (s->have_ext) {
            COMMS_beacon_extended_packet_t xb;
            memcpy(&xb, s->ext, sizeof xb);
            beacon_ext_adcs_state_t ad;
            beacon_ext_adcs_state(xb.adcs_current_state_1, &ad);
            x = 2;
            if (ad.reported) {
                seg(y + 7, &x, lab, "ADCS ");
                seg(y + 7, &x, A(u, C_ADCS) | BOLD, "%s",
                    beacon_enum_name(BEACON_ENUM_ADCS_CONTROL_MODE, ad.control_mode, n1, sizeof n1));
                seg(y + 7, &x, lab, "  est ");
                seg(y + 7, &x, A(u, C_ADCS), "%s",
                    beacon_enum_name(BEACON_ENUM_ADCS_ESTIMATION_MODE, ad.estimation_mode, n2, sizeof n2));
                seg(y + 7, &x, dim, "   r %.0f  p %.0f  y %.0f deg",
                    xb.adcs_estimated_roll_angle_cdeg / 100.0, xb.adcs_estimated_pitch_angle_cdeg / 100.0,
                    xb.adcs_estimated_yaw_angle_cdeg / 100.0);
            } else {
                seg(y + 7, &x, dim, "ADCS did not answer the extended beacon's query");
            }
        }
    } else {
        put(y + 1, 2, lw - 4, A(u, C_WARN), "no beacon in the packet database");
    }
    y += bh;

    int x0 = wide ? lw : 0;
    int ry = wide ? y0 : y;
    int rw = wide ? COLS - lw : COLS;
    int rh = y0 + h - ry;
    if (rh < 6) return;
    frame(u, ry, x0, rh, rw, "Last 24 hours");
    static const char *const TYPES[PT_N] = { "basic beacons", "extended beacons", "log messages",
                                             "tcmd responses", "bulk chunks", "other" };
    putf(ry + 1, x0 + 2, rw - 4, dim, "%-18s %8s %8s", "", "here", "SatNOGS");
    int r = ry + 2;
    for (int t = 0; t < PT_N; ++t) {
        x = x0 + 2;
        seg(r, &x, lab, "%-18s", TYPES[t]);
        seg(r, &x, s->counts[t][0] ? 0 : dim, " %8d", s->counts[t][0]);
        seg(r, &x, s->counts[t][1] ? 0 : dim, " %8d", s->counts[t][1]);
        r++;
    }
    x = x0 + 2;
    seg(r, &x, lab | BOLD, "%-18s", "passes");
    seg(r, &x, BOLD, " %8d %8d", s->passes[0], s->passes[1]);
    r++;
    age_text(now, s->last_sent_ms, t1, sizeof t1);
    x = x0 + 2;
    seg(r, &x, lab, "telecommands sent ");
    seg(r, &x, BOLD, "%d", s->sent_24h);
    seg(r, &x, dim, ", last %s", t1);
    r++;
    for (int i = 0; i < s->n_reboots && r < ry + rh - 2; ++i) {
        char n1[24];
        t_utc(s->reboots[i].boot_ms, t2, sizeof t2, "%m-%d %H:%MZ");
        putf(r++, x0 + 2, rw - 4, A(u, C_WARN), "▲ reboot %s (%s) after %.1f h up", t2,
             beacon_enum_name(BEACON_ENUM_REBOOT_REASON, (uint8_t) s->reboots[i].reason, n1, sizeof n1),
             s->reboots[i].up_before_h);
    }
    r++;
    putf(r++, x0 + 2, rw - 4, dim, "%-22s %8s %8s %8s  %s", "", "min", "max", "last",
         "hourly means, oldest left");
    for (int i = 0; i < s->n_series && r < ry + rh - 1; ++i) {
        const status_series_t *xs = &s->series[i];
        x = x0 + 2;
        seg(r, &x, lab, "%-22.22s", xs->label);
        if (xs->n == 0) {
            seg(r, &x, dim, " %8s", "-");
            r++;
            continue;
        }
        seg(r, &x, 0, " %8.2f %8.2f", xs->min, xs->max);
        seg(r, &x, BOLD, " %8.2f", xs->last);
        char sp[128];
        sparkline(xs, sp, sizeof sp);
        put(r, x0 + 2 + 50, rw - 54, A(u, C_SPARK), sp);
        r++;
    }
}

// ---- timeline ----------------------------------------------------------------------

typedef enum {
    L_PASS, L_SUN, L_AURORA, L_CUSP, L_STEVE, L_MPI, L_GNSS, L_ADCS, L_CAM, L_BCN, L_DL, N_LANES,
} lane_t;

static const char *const LANE_NAMES[N_LANES] = {
    "pass", "sun", "aurora", "cusp", "STEVE", "MPI", "GNSS", "ADCS", "camera", "beacon", "dlink",
};

static long long jd_ms(double jd)
{
    return (long long) llround((jd - 2440587.5) * 86400000.0);
}

static int overlaps(long long a0, long long a1, long long b0, long long b1)
{
    if (a1 == a0) return a0 >= b0 && a0 < b1;
    return a0 < b1 && a1 > b0;
}

static void draw_timeline(ui_t *u, int y0, int h)
{
    mp_app_t *a = u->a;
    const mp_orbit_t *o = &a->orbit;
    int lab = 8;
    int W = COLS - 2 - lab - 1;
    if (W < 10 || h < 4) return;
    long long t0 = u->view_t0, span = u->view_span;
    char c0[24], c1[24], cl[16];
    long long centre = t0 + span / 2;
    t_utc(centre, c0, sizeof c0, "%m-%d %H:%M:%SZ");
    t_local(centre, cl, sizeof cl, "%H:%ML");
    snprintf(c1, sizeof c1, "%.0f h", span / 3600000.0);
    char title[128];
    snprintf(title, sizeof title, "Timeline  centre %s (%s)  width %s", c0, cl, c1);
    frame(u, y0, 0, h, COLS, title);

    // Axis: ticks at round times that leave room for their labels
    static const long long STEPS[] = { 600000LL, 1800000LL, 3600000LL, 7200000LL, 10800000LL,
                                       21600000LL, 43200000LL };
    long long step = STEPS[6];
    for (int i = 0; i < 7; ++i)
        if ((double) STEPS[i] / span * W >= 7.0) { step = STEPS[i]; break; }
    int ay = y0 + 1, x0 = 1 + lab;
    fill(ay, x0, W, 0);
    // The tick columns, for faint gridlines down the lanes
    char tick[1024] = {0};
    for (long long t = (t0 / step + 1) * step; t < t0 + span; t += step) {
        int c = (int)((double)(t - t0) / span * W);
        if (c >= 0 && c < (int) sizeof tick) tick[c] = 1;
        char lbl[16];
        t_utc(t, lbl, sizeof lbl, step < 86400000LL && (t % 86400000LL) != 0 ? "%H:%M" : "%m-%d");
        put(ay, x0 + c, W - c, A(u, C_AXIS), "┊");
        put(ay, x0 + c + 1, W - c - 1, A(u, C_DIM), lbl);
    }
    long long now = now_ms();
    if (now >= t0 && now < t0 + span) put(ay, x0 + (int)((double)(now - t0) / span * W), 1, A(u, C_NOW) | BOLD, "◆");
    // The centre, pointed at from the frame above the axis
    put(y0, x0 + W / 2, 1, A(u, C_ACCENT) | BOLD, "▼");

    // Each lane's name in its own colour, so the names are the legend
    static const int LANE_COLOR[N_LANES] = { C_PASS, C_SUN, C_AURORA, C_CUSP, C_STEVE, C_MPI, C_GNSS,
                                             C_ADCS, C_CAM, C_BCN, C_DL };
    for (int l = 0; l < N_LANES && 2 + l < h - 1; ++l) {
        int y = y0 + 2 + l;
        put(y, 1, lab, A(u, l == L_SUN ? C_DIM : LANE_COLOR[l]), LANE_NAMES[l]);
        for (int c = 0; c < W; ++c) {
            long long a0 = t0 + (long long)((double) c / W * span);
            long long a1 = t0 + (long long)((double)(c + 1) / W * span);
            const char *g = " ";
            int at = A(u, LANE_COLOR[l]);
            if (l == L_PASS && o->ready) {
                for (int i = 0; i < o->n_passes; ++i)
                    if (overlaps(o->passes[i].aos_ms, o->passes[i].los_ms, a0, a1)) {
                        g = "█";
                        if (mp_is_uplink(a, &o->passes[i])) at = A(u, C_UPLINK) | BOLD;
                    }
            } else if (l == L_SUN && o->ready) {
                int st = 0;
                for (int i = 0; i < o->n_shadow; ++i)
                    if (overlaps(jd_ms(o->shadow[i].jd0), jd_ms(o->shadow[i].jd1), a0, a1)
                        && o->shadow[i].shadow > st)
                        st = o->shadow[i].shadow;
                g = st == SHADOW_UMBRA ? "█" : st == SHADOW_PENUMBRA ? "▒" : "─";
                at = A(u, st == SHADOW_UMBRA ? C_UMBRA : st == SHADOW_PENUMBRA ? C_PENUMBRA : C_SUN);
            } else if (l >= L_AURORA && l <= L_STEVE && o->ready) {
                int region = l == L_AURORA ? MAG_REGION_AURORA : l == L_CUSP ? MAG_REGION_CUSP : MAG_REGION_STEVE;
                int n = 0, s = 0;
                for (int i = 0; i < o->n_xing; ++i) {
                    const region_crossing_t *x = &o->xing[i];
                    if (x->region != region || !overlaps(jd_ms(x->jd0), jd_ms(x->jd1), a0, a1)) continue;
                    if (x->hemi > 0) n = 1;
                    else s = 1;
                }
                g = n && s ? "█" : n ? "▀" : s ? "▄" : " ";
            } else if (l >= L_MPI) {
                static const plan_lane_t MAP[] = { LANE_MPI, LANE_GNSS, LANE_ADCS, LANE_CAM, LANE_BEACON, LANE_DL };
                plan_lane_t pl = MAP[l - L_MPI];
                for (int i = 0; i < a->spans.n; ++i) {
                    const plan_span_t *sp = &a->spans.v[i];
                    if (sp->lane != pl || !overlaps(sp->t0, sp->t1, a0, a1)) continue;
                    int point = sp->t0 == sp->t1;
                    int weak = strcmp(sp->label, "pwr") == 0 || strcmp(sp->label, "ring") == 0
                            || strcmp(sp->label, "log") == 0 || strncmp(sp->label, "ctl", 3) == 0
                            || strcmp(sp->label, "xbcn") == 0;
                    const char *gg = point ? "▼" : weak ? "░" : "█";
                    if (strcmp(g, " ") == 0 || strcmp(g, "░") == 0) g = gg;
                    if (sp->act == u->sel && u->tab == TAB_PLAN) at = A(u, C_HILITE) | BOLD;
                }
            }
            if (g[0] == ' ' && u->rich && c < (int) sizeof tick && tick[c]) {
                g = "┊";
                at = A(u, C_GRID);
            }
            put(y, x0 + c, 1, at, g);
        }
    }
}

// ---- plan tab -----------------------------------------------------------------------

// The colour an activity shares with its lane on the timeline.
static int kind_color(const plan_kind_t *k)
{
    static const struct { const char *name; int pair; } MAP[] = {
        { "mpi_run", C_MPI }, { "gnss", C_GNSS }, { "adcs", C_ADCS }, { "camera", C_CAM },
        { "beacon", C_BCN }, { "downlink", C_DL }, { "preamble", C_ACCENT },
    };
    for (size_t i = 0; i < sizeof MAP / sizeof MAP[0]; ++i)
        if (strcmp(k->name, MAP[i].name) == 0) return MAP[i].pair;
    return 0;
}

static void draw_activities(ui_t *u, int y0, int x0, int h, int w)
{
    mp_app_t *a = u->a;
    frame_in(u, y0, x0, h, w, "Activities", u->editing ? C_FRAME : C_FOCUS);
    int rows = h - 2;
    if (u->sel < u->act_top) u->act_top = u->sel;
    if (u->sel >= u->act_top + rows) u->act_top = u->sel - rows + 1;
    for (int r = 0; r < rows; ++r) {
        int i = u->act_top + r;
        int y = y0 + 1 + r;
        if (i >= a->plan.n_act) break;
        const plan_activity_t *x = &a->plan.act[i];
        int sel = i == u->sel;
        int base = sel ? A(u, C_SEL) : 0;
        fill(y, x0 + 1, w - 2, base);
        int worst = act_worst(a, i);
        if (worst >= 0) put(y, x0 + 1, 1, sev_attr(u, worst), sev_mark(worst));
        int kc = kind_color(x->kind);
        put(y, x0 + 2, 1, kc ? A(u, kc) : A(u, C_DIM), "▌");
        char when[16] = "";
        long long t = act_first_time(a, i);
        if (t) t_utc(t, when, sizeof when, "%H:%M:%S");
        char sum[96];
        act_summary(x, sum, sizeof sum);
        int right = x0 + w - 1;
        char line[256];
        snprintf(line, sizeof line, "%2d ", i + 1);
        put(y, x0 + 4, right - (x0 + 4), sel ? base | BOLD : A(u, C_DIM), line);
        snprintf(line, sizeof line, "%-14.14s ", x->kind->title);
        put(y, x0 + 7, right - (x0 + 7), sel ? base | BOLD : (kc ? A(u, kc) : 0) | BOLD, line);
        snprintf(line, sizeof line, "%8s ", when);
        put(y, x0 + 22, right - (x0 + 22), sel ? base : A(u, C_LABEL), line);
        put(y, x0 + 31, right - (x0 + 31), sel ? base : 0, sum);
    }
    if (a->plan.n_act == 0)
        put(y0 + 1, x0 + 2, w - 4, A(u, C_DIM), "no activities: a adds one");
}

static void wrap(int y, int x, int w, int maxl, int attr, const char *text)
{
    const char *p = text;
    for (int l = 0; l < maxl && *p; ++l) {
        int len = (int) strlen(p);
        int cut = len <= w ? len : w;
        if (len > w) {
            int sp = cut;
            while (sp > 0 && p[sp] != ' ') sp--;
            if (sp > w / 2) cut = sp;
        }
        char buf[512];
        snprintf(buf, sizeof buf, "%.*s", cut, p);
        put(y + l, x, w, attr, buf);
        p += cut;
        while (*p == ' ') p++;
    }
}

// A field that the others make moot: an MPI run's Stop when it has a Length.
static int field_unused(const plan_activity_t *x, int f)
{
    double len = 0.0;
    return strcmp(x->kind->name, "mpi_run") == 0 && strcmp(x->kind->fields[f].key, "stop") == 0
        && plan_dur_s(plan_get(x, "length"), &len) == 0 && len > 0.0;
}

// One field's label and value on line y; sel highlights the one being changed.
static void draw_field(ui_t *u, const plan_activity_t *x, int f, int y, int x0, int w, int sel)
{
    const plan_field_t *fd = &x->kind->fields[f];
    int lw = 20, iw = w - 4;
    int base = sel ? A(u, C_SEL) : 0;
    fill(y, x0 + 1, w - 2, base);
    put(y, x0 + 2, lw - 1, sel ? base | BOLD : A(u, C_LABEL), fd->label);
    char v[PLAN_VAL_MAX];
    snprintf(v, sizeof v, "%s", x->val[f]);
    for (char *c = v; *c; ++c)
        if (*c == '\n') *c = '/';
    int unused = field_unused(x, f);
    if (unused) snprintf(v, sizeof v, "Start + %s (the Length)", plan_get(x, "length"));
    // A value changed from the kind's default stands out
    int changed = strcmp(x->val[f], fd->def ? fd->def : "") != 0;
    int vat = sel ? base | BOLD : !v[0] || unused ? A(u, C_DIM) : changed ? A(u, C_SET) | BOLD : 0;
    put(y, x0 + 2 + lw, iw - lw, vat, v[0] ? v : "·");
}

static void draw_detail(ui_t *u, int y0, int x0, int h, int w)
{
    mp_app_t *a = u->a;
    if (u->sel >= a->plan.n_act) {
        frame(u, y0, x0, h, w, "");
        return;
    }
    const plan_activity_t *x = &a->plan.act[u->sel];
    char title[96];
    snprintf(title, sizeof title, "%d %s%s", u->sel + 1, x->kind->title, u->editing ? " · editing" : "");
    frame_in(u, y0, x0, h, w, title, u->editing ? C_FOCUS : C_FRAME);
    int y = y0 + 1, iw = w - 4;
    wrap(y, x0 + 2, iw, 2, A(u, C_DIM), x->kind->help);
    y += 2;
    int nf = x->kind->n_fields;
    if (u->editing) {
        // The fields, scrolled to keep the one being changed in view, and its
        // help; back out of editing, the pane starts again at its rows
        u->detail_top = 0;
        int room = h - 2 - 2 - 4;
        if (room < 3) room = 3;
        int top = u->field >= room ? u->field - room + 1 : 0;
        for (int f = top; f < nf && y < y0 + 1 + 2 + room; ++f) draw_field(u, x, f, y++, x0, w, f == u->field);
        if (u->field < nf) {
            const plan_field_t *fd = &x->kind->fields[u->field];
            wrap(y0 + h - 3, x0 + 2, iw, 2, A(u, C_DIM), fd->help && *fd->help ? fd->help : fd->label);
        }
        return;
    }

    // The rest scrolls (PgUp/PgDn): the rows it sends, its findings, then its fields
    int nrow = 0, nfind = 0;
    for (int i = 0; i < a->rows.n; ++i)
        if (a->rows.v[i].act == u->sel) nrow++;
    for (int i = 0; i < a->findings.n; ++i)
        if (a->findings.v[i].act == u->sel) nfind++;
    int total = 1 + nrow + nfind + 1 + nf;
    int y_first = y, H = y0 + h - 1 - y_first;
    if (H < 3) return;
    if (u->detail_sel != u->sel) {
        u->detail_sel = u->sel;
        u->detail_top = 0;
    }
    int top_max = total > H ? total - H + 1 : 0;
    if (u->detail_top > top_max) u->detail_top = top_max;
    if (u->detail_top < 0) u->detail_top = 0;
    int top = u->detail_top;
    int up = top > 0, down = top + (H - up) < total;
    int cap = H - up - down;
    u->detail_page = cap > 1 ? cap - 1 : 1;
    if (up) putf(y_first, x0 + 2, iw, A(u, C_DIM), "▲ %d more above: PgUp", top);
    if (down)
        putf(y_first + H - 1, x0 + 2, iw, A(u, C_DIM), "▼ %d more below: PgDn", total - top - cap);
    int li = 0;
    // The screen line for the next virtual line, or -1 when it is scrolled away
#define NEXT_Y() (li >= top && li < top + cap ? y_first + up + (li++ - top) : (li++, -1))
    int yy = NEXT_Y();
    if (yy >= 0) putf(yy, x0 + 2, iw, A(u, C_DIM), "%d row%s", nrow, nrow == 1 ? "" : "s");
    // In the order they run (on arrival first), not the order they were built
    int *order = malloc((size_t)(nrow ? nrow : 1) * sizeof *order), no = 0;
    for (int i = 0; order && i < a->rows.n; ++i) {
        if (a->rows.v[i].act != u->sel) continue;
        int k = no++;
        while (k > 0 && a->rows.v[order[k - 1]].exec_ms > a->rows.v[i].exec_ms) {
            order[k] = order[k - 1];
            k--;
        }
        order[k] = i;
    }
    for (int j = 0; j < no; ++j) {
        const plan_row_t *r = &a->rows.v[order[j]];
        if ((yy = NEXT_Y()) < 0) continue;
        char t[16] = "on arrival";
        if (r->exec_ms) t_utc(r->exec_ms, t, sizeof t, "%H:%M:%SZ");
        const char *c = strncmp(r->cmd, "CTS1+", 5) == 0 ? r->cmd + 5 : r->cmd;
        int xx = x0 + 2;
        seg(yy, &xx, A(u, C_LABEL), "%-10s ", t);
        seg(yy, &xx, 0, "%.*s", iw - 11, c);
        if (r->mode == ROW_INTERVAL) seg(yy, &xx, A(u, C_DIM), "  every %d s", r->interval_s);
    }
    free(order);
    for (int i = 0; i < a->findings.n; ++i) {
        const plan_finding_t *fd = &a->findings.v[i];
        if (fd->act != u->sel) continue;
        if ((yy = NEXT_Y()) >= 0)
            putf(yy, x0 + 2, iw, sev_attr(u, fd->sev), "%s %s", sev_mark(fd->sev), fd->msg);
    }
    (void) NEXT_Y();
    for (int f = 0; f < nf; ++f)
        if ((yy = NEXT_Y()) >= 0) draw_field(u, x, f, yy, x0, w, 0);
#undef NEXT_Y
}

static void draw_plan(ui_t *u, int y0, int h)
{
    int th = 2 + 1 + N_LANES + 1;
    if (h - th < 8) th = h / 2;
    draw_timeline(u, y0, th);
    int lw = COLS * 2 / 5;
    if (lw < 40) lw = COLS < 80 ? COLS / 2 : 40;
    draw_activities(u, y0 + th, 0, h - th, lw);
    draw_detail(u, y0 + th, lw, h - th, COLS - lw);
}

// ---- agenda and findings --------------------------------------------------------------

static int row_worst(const mp_app_t *a, int row)
{
    int w = -1;
    for (int i = 0; i < a->findings.n; ++i)
        if (a->findings.v[i].row == row && (int) a->findings.v[i].sev > w) w = a->findings.v[i].sev;
    return w;
}

static void draw_agenda(ui_t *u, int y0, int h)
{
    mp_app_t *a = u->a;
    char name[64] = "(no uplink pass)";
    if (a->plan.aos_ms) plan_agenda_filename(a->plan.aos_ms, name, sizeof name);
    char title[160];
    snprintf(title, sizeof title, "%s · %d lines, %d timed", name, a->entries.n,
             plan_queue_entries(&a->entries));
    frame(u, y0, 0, h, COLS, title);
    int rows = h - 2;
    if (u->agenda_top > a->entries.n - rows) u->agenda_top = a->entries.n - rows;
    if (u->agenda_top < 0) u->agenda_top = 0;
    if (a->build_err[0]) {
        putf(y0 + 1, 2, COLS - 4, A(u, C_ERR), "✖ %s", a->build_err);
        return;
    }
    for (int r = 0; r < rows; ++r) {
        int i = u->agenda_top + r;
        if (i >= a->entries.n) break;
        const plan_entry_t *e = &a->entries.v[i];
        char t[16] = "arrival", l[12] = "";
        if (e->tsexec_ms) {
            t_utc(e->tsexec_ms, t, sizeof t, "%H:%M:%SZ");
            t_local(e->tsexec_ms, l, sizeof l, "%H:%ML");
        }
        int w = row_worst(a, e->row);
        int y = y0 + 1 + r, x = 2;
        seg(y, &x, w >= SEV_WARN ? sev_attr(u, w) : A(u, C_DIM), "%s%4d ",
            w >= SEV_WARN ? sev_mark(w) : " ", i + 1);
        seg(y, &x, A(u, C_LABEL), "%-9s ", t);
        seg(y, &x, A(u, C_DIM), "%-6s ", l);
        // The command bright, its tags quieter; a Random copy all quiet
        const char *tags = strstr(e->line, "@tssent=");
        size_t cl = tags ? (size_t)(tags - e->line) : strlen(e->line);
        int cat = w >= SEV_WARN ? sev_attr(u, w) : e->random_copy ? A(u, C_DIM) : 0;
        seg(y, &x, cat, "%.*s", (int) cl, e->line);
        if (tags) seg(y, &x, A(u, C_DIM), "%s", tags);
    }
}

static void draw_findings(ui_t *u, int y0, int h)
{
    mp_app_t *a = u->a;
    int count[4];
    plan_findings_count(&a->findings, count);
    char title[128];
    snprintf(title, sizeof title, "%d danger · %d error · %d warning · %d note", count[SEV_DANGER],
             count[SEV_ERROR], count[SEV_WARN], count[SEV_INFO]);
    frame(u, y0, 0, h, COLS, title);
    int rows = h - 2;
    // The selected finding in full under the list, as its row may cut it off
    int full = a->findings.n > 0 && rows > 6;
    if (full) rows -= 3;
    if (u->find_sel >= a->findings.n) u->find_sel = a->findings.n - 1;
    if (u->find_sel < 0) u->find_sel = 0;
    if (u->find_sel < u->find_top) u->find_top = u->find_sel;
    if (u->find_sel >= u->find_top + rows) u->find_top = u->find_sel - rows + 1;
    if (a->findings.n == 0) put(y0 + 1, 2, COLS - 4, A(u, C_OK) | BOLD, "✔ Nothing found.");
    for (int r = 0; r < rows; ++r) {
        int i = u->find_top + r;
        if (i >= a->findings.n) break;
        const plan_finding_t *f = &a->findings.v[i];
        int sel = i == u->find_sel;
        int y = y0 + 1 + r, x = 2;
        int base = sel ? A(u, C_SEL) : 0;
        if (sel) fill(y, 1, COLS - 2, base);
        char t[16] = "";
        if (f->t_ms > 0) t_utc(f->t_ms, t, sizeof t, "%H:%M:%SZ");
        char where[32] = "agenda";
        if (f->act >= 0 && f->act < a->plan.n_act)
            snprintf(where, sizeof where, "%d %s", f->act + 1, a->plan.act[f->act].kind->name);
        seg(y, &x, sel ? base | BOLD : sev_attr(u, f->sev), "%s %-7s ", sev_mark(f->sev),
            plan_sev_label(f->sev));
        seg(y, &x, sel ? base : A(u, C_DIM), "%-18s ", f->code);
        seg(y, &x, sel ? base : A(u, C_LABEL), "%-14s ", where);
        seg(y, &x, sel ? base : A(u, C_DIM), "%-9s ", t);
        seg(y, &x, sel ? base | BOLD : 0, "%s", f->msg);
    }
    if (full) {
        const plan_finding_t *f = &a->findings.v[u->find_sel];
        int shown = a->findings.n - u->find_top;
        if (shown > rows) shown = rows;
        wrap(y0 + 2 + shown, 2, COLS - 4, 2, sev_attr(u, f->sev), f->msg);
    }
}

// ---- modals -----------------------------------------------------------------------------

static void draw_all(ui_t *u);

// A list to choose from; returns the index or -1.
static int pick(ui_t *u, const char *title, char **items, int n, int sel)
{
    if (n <= 0) return -1;
    if (sel < 0 || sel >= n) sel = 0;
    int top = 0;
    for (;;) {
        draw_all(u);
        int w = COLS - 8, h = n + 2 < LINES - 4 ? n + 2 : LINES - 4;
        int x0 = 4, y0 = (LINES - h) / 2;
        panel(u, y0, x0, h, w, title);
        int rows = h - 2;
        if (sel < top) top = sel;
        if (sel >= top + rows) top = sel - rows + 1;
        for (int r = 0; r < rows && top + r < n; ++r) {
            int at = top + r == sel ? A(u, C_SEL) | BOLD : A(u, C_MODAL);
            fill(y0 + 1 + r, x0 + 1, w - 2, at);
            put(y0 + 1 + r, x0 + 2, w - 4, at, items[top + r]);
        }
        refresh();
        int ch = getch();
        if (ch == 27 || ch == 'q') return -1;
        if (ch == '\n' || ch == '\r' || ch == KEY_ENTER) return sel;
        if ((ch == 'j' || ch == KEY_DOWN) && sel < n - 1) sel++;
        if ((ch == 'k' || ch == KEY_UP) && sel > 0) sel--;
        if (ch == KEY_NPAGE) sel = sel + rows < n ? sel + rows : n - 1;
        if (ch == KEY_PPAGE) sel = sel - rows > 0 ? sel - rows : 0;
        if (ch == 'g' || ch == KEY_HOME) sel = 0;
        if (ch == 'G' || ch == KEY_END) sel = n - 1;
    }
}

typedef void (*check_fn)(const char *text, char *msg, size_t n, int *sev);

// One line of text; returns 1 when accepted with Enter, 0 on Esc.
static int prompt(ui_t *u, const char *title, char *buf, size_t cap, check_fn check)
{
    int cur = (int) strlen(buf);
    curs_set(1);
    int ok = 0;
    for (;;) {
        draw_all(u);
        int w = COLS - 4, x0 = 2, h = check ? 5 : 4, y0 = LINES / 2 - 2;
        panel(u, y0, x0, h, w, title);
        int fw = w - 4;
        int off = cur > fw - 1 ? cur - fw + 1 : 0;
        put(y0 + 1, x0 + 2, fw, A(u, C_MODAL) | BOLD, buf + off);
        if (check) {
            char msg[512] = "";
            int sev = -1;
            check(buf, msg, sizeof msg, &sev);
            int mat = sev >= SEV_ERROR ? A(u, C_MODAL_ERR) | BOLD : sev == SEV_WARN ? A(u, C_MODAL_WARN)
                    : A(u, C_MODAL_OK);
            putf(y0 + 2, x0 + 2, fw, mat, "%s %s", sev >= SEV_ERROR ? "✖" : sev == SEV_WARN ? "▲" : "✔",
                 msg[0] ? msg : "ok");
        }
        put(y0 + h - 2, x0 + 2, fw, A(u, C_MODAL_DIM), "Enter accept   Esc cancel   ^U clear   ^W word");
        move(y0 + 1, x0 + 2 + (cur - off));
        refresh();
        int ch = getch();
        if (ch == ERR) continue;
        if (ch == 27) break;
        if (ch == '\n' || ch == '\r' || ch == KEY_ENTER) { ok = 1; break; }
        if (ch == KEY_LEFT) ui_tf_left(&cur);
        else if (ch == KEY_RIGHT) ui_tf_right(buf, &cur);
        else if (ch == KEY_HOME || ch == 1) ui_tf_home(&cur);
        else if (ch == KEY_END || ch == 5) ui_tf_end(buf, &cur);
        else if (ch == KEY_BACKSPACE || ch == 127 || ch == 8) ui_tf_backspace(buf, &cur);
        else if (ch == KEY_DC) ui_tf_delete(buf, &cur);
        else if (ch == 21) { buf[0] = '\0'; cur = 0; }
        else if (ch == 23) ui_tf_kill_word_back(buf, &cur);
        else if (ch == 11) ui_tf_kill_to_end(buf, &cur);
        else if (ch >= 32 && ch < 127) ui_tf_insert(buf, cap, &cur, ch);
    }
    curs_set(0);
    return ok;
}

static int confirm(ui_t *u, const char *question)
{
    draw_all(u);
    int w = (int) strlen(question) + 12;
    if (w > COLS - 4) w = COLS - 4;
    int x0 = (COLS - w) / 2, y0 = LINES / 2 - 1;
    panel(u, y0, x0, 3, w, "");
    putf(y0 + 1, x0 + 2, w - 4, A(u, C_MODAL) | BOLD, "%s  (y/n)", question);
    refresh();
    for (;;) {
        int ch = getch();
        if (ch == 'y' || ch == 'Y') return 1;
        if (ch == 'n' || ch == 'N' || ch == 27) return 0;
    }
}

static void lint_cmd(const char *text, char *msg, size_t n, int *sev)
{
    char line[PLAN_LINE_MAX];
    plan_format_line(text, 1790000000000LL, 1790000000000LL, "", line, sizeof line);
    tcmd_lint_severity_t s = tcmd_lint_command(line, msg, n);
    *sev = s == TCMD_LINT_OK ? -1 : s == TCMD_LINT_WARN ? SEV_WARN : s == TCMD_LINT_DANGER ? SEV_DANGER : SEV_ERROR;
    if (s == TCMD_LINT_OK) snprintf(msg, n, "%zu characters with its tags; lint clean", strlen(line));
}

static void help_screen(ui_t *u)
{
    static const char *const LINES_[] = {
        "Tabs: 1 Status  2 Plan  3 Agenda  4 Findings  (Tab cycles)",
        "",
        "Plan:  j/k select an activity     e or Enter edit its fields (j/k, Enter, Space, Esc)",
        "       a add      d delete        y duplicate      J/K move down/up",
        "       t snap an MPI run to its target crossing or umbra (needs the orbit)",
        "       u choose the uplink pass    c pick a telecommand (adds a Telecommand activity)",
        "       h/l pan the timeline        +/- zoom          n centre on now   g on the uplink",
        "       PgUp/PgDn scroll the selected activity's rows and fields",
        "",
        "Timeline lanes, each name in its colour: pass (orange: the uplink), sun (─ sunlit,",
        "       ▒ penumbra, █ umbra), aurora / cusp / STEVE (▀ north, ▄ south), then what",
        "       the agenda has each subsystem doing: █ recording or a mode, ░ power, ring,",
        "       logging, ▼ an event. The selected activity's marks are white.",
        "",
        "Times in fields: 2026-11-28T06:51:23Z, 0 (run on arrival), aos+90s, los+2m, los-30s.",
        "Durations: 30s, 2m, 1h30m.  {DATE} and {TIME} in file names are the UTC start.",
        "",
        "On every tab:",
        "w save the plan: the .plan file you open again and change",
        "x export the agenda: the file simple_sat_ops sends, and the team CSV beside it",
        "p the plan as a picture (the team's sheet and the findings) to post for approval:",
        "       written beside the agendas and put on the clipboard where there is one",
        "i import an agenda or team CSV    r re-read the packet database and SatNOGS    q quit",
        "",
        "Severity: ☠ danger (brick risk)  ✖ error (blocks export)  ▲ warning  • note",
    };
    int n = (int)(sizeof LINES_ / sizeof LINES_[0]);
    draw_all(u);
    int h = n + 2 < LINES - 2 ? n + 2 : LINES - 2, w = COLS - 4;
    int y0 = (LINES - h) / 2;
    panel(u, y0, 2, h, w, "mission_planner keys");
    for (int i = 0; i < n && i < h - 2; ++i) put(y0 + 1 + i, 4, w - 4, A(u, C_MODAL), LINES_[i]);
    refresh();
    timeout(-1);
    getch();
    timeout(250);
}

// ---- actions ------------------------------------------------------------------------------

static void recompute(ui_t *u)
{
    mp_recompute(u->a);
}

static void edit_field(ui_t *u)
{
    mp_app_t *a = u->a;
    plan_activity_t *x = &a->plan.act[u->sel];
    const plan_field_t *f = &x->kind->fields[u->field];
    char err[256] = "";
    if (f->type == F_BOOL) {
        plan_set(x, f->key, strcmp(x->val[u->field], "1") == 0 ? "0" : "1", err, sizeof err);
    } else if (f->type == F_ENUM) {
        char *items[64];
        int n = 0, cur = 0;
        for (; f->names[n] && n < 64; ++n) {
            items[n] = (char *) f->names[n];
            if (strcmp(f->names[n], x->val[u->field]) == 0) cur = n;
        }
        int k = pick(u, f->label, items, n, cur);
        if (k < 0) return;
        plan_set(x, f->key, f->names[k], err, sizeof err);
    } else {
        char buf[PLAN_VAL_MAX];
        snprintf(buf, sizeof buf, "%s", x->val[u->field]);
        // Notes keep their line breaks as " / " while edited
        if (strcmp(f->key, "notes") == 0)
            for (char *c = buf; *c; ++c)
                if (*c == '\n') *c = '|';
        for (;;) {
            char title[96];
            snprintf(title, sizeof title, "%s (%s)%s", f->label, f->key,
                     strcmp(f->key, "notes") == 0 ? "  | starts a new line" : "");
            if (!prompt(u, title, buf, sizeof buf, strcmp(f->key, "cmd") == 0 ? lint_cmd : NULL)) return;
            char val[PLAN_VAL_MAX];
            snprintf(val, sizeof val, "%s", buf);
            if (strcmp(f->key, "notes") == 0)
                for (char *c = val; *c; ++c)
                    if (*c == '|') *c = '\n';
            if (plan_field_check(&a->plan, f, val, err, sizeof err) == 0
                && plan_set(x, f->key, val, err, sizeof err) == 0)
                break;
            say(u, C_ERR, "%s", err);
        }
    }
    if (err[0]) {
        say(u, C_ERR, "%s", err);
        return;
    }
    a->dirty = 1;
    recompute(u);
}

static void add_activity(ui_t *u)
{
    char *items[32];
    char bufs[32][160];
    for (int i = 0; i < PLAN_KIND_COUNT && i < 32; ++i) {
        snprintf(bufs[i], sizeof bufs[i], "%-14s %s", PLAN_KINDS[i]->title, PLAN_KINDS[i]->help);
        items[i] = bufs[i];
    }
    int k = pick(u, "Add an activity", items, PLAN_KIND_COUNT, 0);
    if (k < 0) return;
    mp_app_t *a = u->a;
    int i = plan_add(&a->plan, PLAN_KINDS[k]);
    if (i < 0) return;
    // After the selection
    int to = a->plan.n_act ? u->sel + 1 : 0;
    if (to < a->plan.n_act - 1) {
        plan_activity_t tmp = a->plan.act[i];
        memmove(&a->plan.act[to + 1], &a->plan.act[to], (size_t)(i - to) * sizeof tmp);
        a->plan.act[to] = tmp;
        i = to;
    }
    u->sel = i;
    u->editing = 1;
    u->field = 0;
    a->dirty = 1;
    recompute(u);
}

static void pick_command(ui_t *u)
{
    mp_app_t *a = u->a;
    char filter[64] = "";
    int cur = 0, sel = 0, top = 0;
    int *match = malloc(TCMD_SPEC_COUNT * sizeof *match);
    if (!match) return;
    curs_set(1);
    int chosen = -1;
    for (;;) {
        int n = 0;
        for (size_t i = 0; i < TCMD_SPEC_COUNT; ++i)
            if (!filter[0] || strstr(TCMD_SPEC[i].name, filter)) match[n++] = (int) i;
        if (sel >= n) sel = n ? n - 1 : 0;
        draw_all(u);
        int w = COLS - 4, h = LINES - 4, x0 = 2, y0 = 2;
        char title[96];
        snprintf(title, sizeof title, "Telecommands (%s, %d of %zu)", TCMD_SPEC_FW_TAG, n, TCMD_SPEC_COUNT);
        panel(u, y0, x0, h, w, title);
        int fx = x0 + 2;
        seg(y0 + 1, &fx, A(u, C_MODAL_DIM), "filter ");
        seg(y0 + 1, &fx, A(u, C_MODAL) | BOLD, "%s", filter);
        int rows = h - 4;
        if (sel < top) top = sel;
        if (sel >= top + rows) top = sel - rows + 1;
        for (int r = 0; r < rows && top + r < n; ++r) {
            const tcmd_spec_t *sp = &TCMD_SPEC[match[top + r]];
            int on = top + r == sel;
            int base = on ? A(u, C_SEL) : A(u, C_MODAL);
            // Routine commands plain; expert and testing ones amber; ground-only
            // and high-risk ones red
            int risk = sp->readiness == TCMD_READY_OPERATION ? A(u, C_MODAL)
                     : sp->readiness >= TCMD_READY_GROUND_ONLY ? A(u, C_MODAL_ERR) : A(u, C_MODAL_WARN);
            fill(y0 + 2 + r, x0 + 1, w - 2, base);
            int cx = x0 + 2;
            seg(y0 + 2 + r, &cx, on ? base | BOLD : A(u, C_MODAL) | BOLD, "%-48.48s ", sp->name);
            // A long list of argument types cut short, to keep the column
            char types[16];
            if (strlen(sp->arg_types) > 8) snprintf(types, sizeof types, "%.7s…", sp->arg_types);
            else snprintf(types, sizeof types, "%-8s", sp->arg_types);
            seg(y0 + 2 + r, &cx, on ? base : A(u, C_MODAL_DIM), "%2d arg%s %s ", sp->num_args,
                sp->num_args == 1 ? " " : "s", types);
            seg(y0 + 2 + r, &cx, on ? base : risk, "%s", tcmd_readiness_label(sp->readiness));
        }
        put(y0 + h - 2, x0 + 2, w - 4, A(u, C_MODAL_DIM),
            "↑/↓ choose   Enter use   Esc cancel   "
            "types: u int  i signed  d decimal  h hex  b base64  s text");
        move(y0 + 1, x0 + 9 + cur);
        refresh();
        int ch = getch();
        if (ch == ERR) continue;
        if (ch == 27) break;
        if (ch == '\n' || ch == '\r' || ch == KEY_ENTER) {
            if (n > 0) chosen = match[sel];
            break;
        }
        if (ch == KEY_DOWN && sel < n - 1) sel++;
        else if (ch == KEY_UP && sel > 0) sel--;
        else if (ch == KEY_NPAGE) sel = sel + rows < n ? sel + rows : (n ? n - 1 : 0);
        else if (ch == KEY_PPAGE) sel = sel - rows > 0 ? sel - rows : 0;
        else if (ch == KEY_BACKSPACE || ch == 127 || ch == 8) { ui_tf_backspace(filter, &cur); sel = 0; }
        else if (ch >= 32 && ch < 127) { ui_tf_insert(filter, sizeof filter, &cur, ch); sel = 0; }
    }
    curs_set(0);
    free(match);
    if (chosen < 0) return;
    const tcmd_spec_t *sp = &TCMD_SPEC[chosen];
    char cmd[PLAN_CMD_MAX];
    int k = snprintf(cmd, sizeof cmd, "CTS1+%s(", sp->name);
    for (int i = 1; i < sp->num_args && k < (int) sizeof cmd - 2; ++i) cmd[k++] = ',';
    snprintf(cmd + k, sizeof cmd - (size_t) k, ")");

    // Into the selected Telecommand activity, or a new one after it
    int i = u->sel;
    if (i >= a->plan.n_act || strcmp(a->plan.act[i].kind->name, "raw") != 0) {
        int n = plan_add(&a->plan, plan_kind_find("raw"));
        if (n < 0) return;
        int to = a->plan.n_act > 1 ? u->sel + 1 : 0;
        if (to < n) {
            plan_activity_t tmp = a->plan.act[n];
            memmove(&a->plan.act[to + 1], &a->plan.act[to], (size_t)(n - to) * sizeof tmp);
            a->plan.act[to] = tmp;
            n = to;
        }
        i = n;
    }
    u->sel = i;
    char err[256];
    plan_set(&a->plan.act[i], "cmd", cmd, err, sizeof err);
    u->editing = 1;
    u->field = plan_field_index(a->plan.act[i].kind, "cmd");
    a->dirty = 1;
    recompute(u);
    edit_field(u);
}

static void choose_uplink(ui_t *u)
{
    mp_app_t *a = u->a;
    if (!a->orbit.ready) {
        say(u, C_WARN, "the passes are not worked out yet");
        return;
    }
    long long now = now_ms();
    char *items[128];
    char bufs[128][128];
    int idx[128], n = 0, cur = 0;
    for (int i = 0; i < a->orbit.n_passes && n < 128; ++i) {
        const mp_pass_t *p = &a->orbit.passes[i];
        if (p->los_ms < now) continue;
        char s0[32], s1[16], l0[16];
        t_utc(p->aos_ms, s0, sizeof s0, "%a %m-%d %H:%M:%S");
        t_utc(p->los_ms, s1, sizeof s1, "%H:%M:%SZ");
        t_local(p->aos_ms, l0, sizeof l0, "%H:%ML");
        long long d = (p->los_ms - p->aos_ms) / 1000;
        snprintf(bufs[n], sizeof bufs[n], "%s - %s  (%s)  %2lld:%02lld  max %4.1f deg%s", s0, s1, l0,
                 d / 60, d % 60, p->max_el, mp_is_uplink(a, p) ? "   <- uplink" : "");
        if (mp_is_uplink(a, p)) cur = n;
        items[n] = bufs[n];
        idx[n++] = i;
    }
    int k = pick(u, "Uplink pass over the station", items, n, cur);
    if (k < 0) return;
    mp_set_uplink(a, &a->orbit.passes[idx[k]]);
    recompute(u);
    say(u, C_OK, "uplink pass set; times written aos+/los+ moved with it");
}

static void snap(ui_t *u)
{
    mp_app_t *a = u->a;
    if (u->sel >= a->plan.n_act || strcmp(a->plan.act[u->sel].kind->name, "mpi_run") != 0) {
        say(u, C_WARN, "select an MPI run to snap");
        return;
    }
    if (!a->orbit.ready) {
        say(u, C_WARN, "the orbit is not worked out yet");
        return;
    }
    plan_activity_t *x = &a->plan.act[u->sel];
    if (strcmp(plan_get(x, "target"), "time") == 0) {
        say(u, C_WARN, "set its target (aurora, cusp, steve or umbra) first");
        return;
    }
    mp_candidate_t c[64];
    int n = mp_candidates(a, x, c, 64);
    if (n == 0) {
        say(u, C_WARN, "no %s crossing fits after the uplink in the next %d hours",
            plan_get(x, "target"), MP_ORBIT_HOURS);
        return;
    }
    char *items[64];
    char bufs[64][160];
    for (int i = 0; i < n; ++i) {
        char s0[32], s1[16], l0[16];
        t_utc(c[i].t0, s0, sizeof s0, "%a %m-%d %H:%M:%S");
        t_utc(c[i].t1, s1, sizeof s1, "%H:%M:%SZ");
        t_local(c[i].t0, l0, sizeof l0, "%H:%ML");
        long long d = (c[i].t1 - c[i].t0) / 1000;
        if (c[i].region < 0)
            snprintf(bufs[i], sizeof bufs[i], "umbra   %s - %s (%s)  %lld:%02lld", s0, s1, l0, d / 60, d % 60);
        else
            snprintf(bufs[i], sizeof bufs[i], "%-6s %c  %s - %s (%s)  %lld:%02lld  umbra %3.0f s  MLT %4.1f  QD %+.0f to %+.0f",
                     a->orbit.regions[c[i].region].name, c[i].hemi > 0 ? 'N' : 'S', s0, s1, l0,
                     d / 60, d % 60, c[i].umbra_s, c[i].mlt, c[i].qd0, c[i].qd1);
        items[i] = bufs[i];
    }
    int nth = atoi(plan_get(x, "nth"));
    int k = pick(u, "Snap the MPI run to", items, n, nth - 1);
    if (k < 0) return;
    char err[256];
    if (mp_snap(a, u->sel, &c[k], err, sizeof err) != 0) {
        say(u, C_ERR, "%s", err);
        return;
    }
    char nb[16];
    snprintf(nb, sizeof nb, "%d", k + 1);
    plan_set(x, "nth", nb, err, sizeof err);
    recompute(u);
    say(u, C_OK, "snapped to %s", plan_get(x, "snapped"));
}

static int save(ui_t *u)
{
    mp_app_t *a = u->a;
    char path[1024];
    if (a->plan_path[0]) {
        snprintf(path, sizeof path, "%s", a->plan_path);
    } else {
        // A folder per pass, as the pass folders are kept: Plans/yyyymmdd/hhmmL/,
        // the uplink AOS in local time, the clock the agenda is named by
        char name[64] = "plan", sub[48] = "";
        if (a->plan.aos_ms) {
            plan_agenda_filename(a->plan.aos_ms, name, sizeof name);
            char *e = strstr(name, "_agenda.txt");
            if (e) *e = '\0';
            char day[16], hm[16];
            t_local(a->plan.aos_ms, day, sizeof day, "%Y%m%d");
            t_local(a->plan.aos_ms, hm, sizeof hm, "%H%ML");
            snprintf(sub, sizeof sub, "/%s/%s", day, hm);
        }
        snprintf(path, sizeof path, "%s/Plans%s/%s.plan", sso_operations_dir(), sub, name);
        if (!prompt(u, "Save the plan as", path, sizeof path, NULL)) return -1;
        char dir[1024];
        snprintf(dir, sizeof dir, "%s", path);
        char *slash = strrchr(dir, '/');
        if (slash) {
            *slash = '\0';
            sso_mkdir_p(dir);
        }
    }
    char err[512];
    if (plan_save(&a->plan, path, err, sizeof err) != 0) {
        say(u, C_ERR, "%s", err);
        return -1;
    }
    snprintf(a->plan_path, sizeof a->plan_path, "%s", path);
    a->dirty = 0;
    say(u, C_OK, "saved %s", path);
    return 0;
}

// The plan as the team's sheet with what the checks found, as a PNG to
// post for a second operator's approval; on the clipboard where there is one.
static void post_picture(ui_t *u)
{
    mp_app_t *a = u->a;
    recompute(u);
    char path[1200], err[512], why[160];
    if (mp_summary_path(a, path, sizeof path, err, sizeof err) != 0
        || mp_summary(a, path, err, sizeof err) != 0) {
        say(u, C_ERR, "%s", err);
        return;
    }
    if (mp_clipboard_png(path, why, sizeof why) == 0)
        say(u, C_OK, "the plan's picture is on the clipboard to paste, and in %s", path);
    else
        say(u, C_WARN, "wrote %s; %s", path, why);
}

static void export_agenda(ui_t *u)
{
    mp_app_t *a = u->a;
    recompute(u);
    int count[4];
    plan_findings_count(&a->findings, count);
    if (count[SEV_ERROR]) {
        say(u, C_ERR, "not exported: %d error(s) (tab 4). From the command line, "
            "--ignore-at-your-peril-all-tc-errors writes it anyway", count[SEV_ERROR]);
        return;
    }
    if (count[SEV_DANGER]) {
        char word[32] = "";
        if (!prompt(u, "A brick-risk command: type DANGER to export it anyway", word, sizeof word, NULL)
            || strcmp(word, "DANGER") != 0) {
            say(u, C_WARN, "not exported");
            return;
        }
    }
    char dir[1024], path[1200], err[512];
    snprintf(dir, sizeof dir, "%s/Agendas", sso_operations_dir());
    if (mp_export(a, dir, 0, path, sizeof path, err, sizeof err) != 0) {
        if (strstr(err, "exists") && confirm(u, "That agenda exists. Overwrite it?")) {
            if (mp_export(a, dir, 1, path, sizeof path, err, sizeof err) != 0) {
                say(u, C_ERR, "%s", err);
                return;
            }
        } else {
            say(u, C_ERR, "%s", err);
            return;
        }
    }
    int warns = 0, dangers = 0;
    FILE *devnull = fopen("/dev/null", "w");
    int errors = tcmd_lint_file(path, devnull, &warns, &dangers);
    if (devnull) fclose(devnull);
    say(u, errors || dangers ? C_ERR : C_OK,
        "wrote %s (+ .csv); simple_sat_ops' startup lint: %d error(s), %d danger(s), %d warning(s)",
        path, errors, dangers, warns);
}

static void import_file(ui_t *u)
{
    mp_app_t *a = u->a;
    char path[1024] = "";
    snprintf(path, sizeof path, "%s/Agendas/", sso_operations_dir());
    if (!prompt(u, "Import an agenda (.txt) or team sheet (.csv)", path, sizeof path, NULL)) return;
    char *text = plan_slurp(path, NULL);
    if (!text) {
        say(u, C_ERR, "cannot read %s: %s", path, strerror(errno));
        return;
    }
    char err[512] = "";
    int n;
    const char *dot = strrchr(path, '.');
    if (dot && strcasecmp(dot, ".csv") == 0) {
        n = plan_import_csv(&a->plan, text, err, sizeof err);
    } else {
        long long anchor = 0;
        if (plan_agenda_anchor(text, &anchor) != 0) {
            free(text);
            say(u, C_ERR, "%s has no timed telecommands", path);
            return;
        }
        n = plan_import_table(&a->plan, text, anchor, err, sizeof err);
    }
    free(text);
    if (n < 0) {
        say(u, C_ERR, "%s", err);
        return;
    }
    a->dirty = 1;
    recompute(u);
    say(u, C_OK, "%d rows imported as Telecommand activities", n);
}

static void centre_on(ui_t *u, long long t)
{
    u->view_t0 = t - u->view_span / 2;
}

// ---- main loop ------------------------------------------------------------------------

static void draw_all(ui_t *u)
{
    erase();
    draw_top(u);
    draw_tabs(u);
    int y0 = 2, h = LINES - 3;
    switch (u->tab) {
        case TAB_STATUS:   draw_status(u, y0, h); break;
        case TAB_PLAN:     draw_plan(u, y0, h); break;
        case TAB_AGENDA:   draw_agenda(u, y0, h); break;
        case TAB_FINDINGS: draw_findings(u, y0, h); break;
        default: break;
    }
    draw_bottom(u);
}

static void colors(ui_t *u)
{
    if (!has_colors()) return;
    start_color();
    use_default_colors();
    u->color = 1;
    int rich = COLORS >= 256;
    u->rich = rich;
    for (size_t i = 0; i < sizeof PALETTE / sizeof PALETTE[0]; ++i) {
        const palette_t *p = &PALETTE[i];
        init_pair(p->pair, rich ? p->fg : p->fg8, rich ? p->bg : p->bg8);
    }
}

static void start_orbit(ui_t *u)
{
    mp_app_t *a = u->a;
    long long now = now_ms();
    long long t0 = a->plan.aos_ms && a->plan.aos_ms < now ? a->plan.aos_ms : now;
    t0 -= 3600000LL;
    mp_orbit_start(a, t0, t0 + MP_ORBIT_HOURS * 3600000LL);
}

static int handle_plan_key(ui_t *u, int ch)
{
    mp_app_t *a = u->a;
    int n = a->plan.n_act;
    if (u->editing) {
        int nf = u->sel < n ? a->plan.act[u->sel].kind->n_fields : 0;
        if (ch == 27 || ch == 'q') u->editing = 0;
        else if ((ch == 'j' || ch == KEY_DOWN) && u->field < nf - 1) u->field++;
        else if ((ch == 'k' || ch == KEY_UP) && u->field > 0) u->field--;
        else if (ch == '\n' || ch == '\r' || ch == KEY_ENTER || ch == 'e') edit_field(u);
        else if (ch == ' ' && u->sel < n) {
            const plan_field_t *f = &a->plan.act[u->sel].kind->fields[u->field];
            if (f->type == F_BOOL || f->type == F_ENUM) {
                if (f->type == F_ENUM) {
                    plan_activity_t *x = &a->plan.act[u->sel];
                    int k = 0, cnt = 0;
                    while (f->names[cnt]) cnt++;
                    for (int i = 0; i < cnt; ++i)
                        if (strcmp(f->names[i], x->val[u->field]) == 0) k = i;
                    char err[128];
                    plan_set(x, f->key, f->names[(k + 1) % cnt], err, sizeof err);
                    a->dirty = 1;
                    recompute(u);
                } else {
                    edit_field(u);
                }
            }
        }
        return 1;
    }
    switch (ch) {
        case 'j': case KEY_DOWN: if (u->sel < n - 1) u->sel++; break;
        case 'k': case KEY_UP: if (u->sel > 0) u->sel--; break;
        case 'e': case '\n': case '\r': case KEY_ENTER:
            if (u->sel < n) { u->editing = 1; u->field = 0; }
            break;
        case 'a': add_activity(u); break;
        case 'd':
            if (u->sel < n && confirm(u, "Delete this activity?")) {
                plan_remove(&a->plan, u->sel);
                if (u->sel >= a->plan.n_act && u->sel > 0) u->sel--;
                a->dirty = 1;
                recompute(u);
            }
            break;
        case 'y':
            if (u->sel < n) {
                plan_activity_t copy = a->plan.act[u->sel];
                int i = plan_add(&a->plan, copy.kind);
                if (i >= 0) {
                    a->plan.act[i] = copy;
                    memmove(&a->plan.act[u->sel + 2], &a->plan.act[u->sel + 1],
                            (size_t)(i - u->sel - 1) * sizeof copy);
                    a->plan.act[u->sel + 1] = copy;
                    u->sel++;
                    a->dirty = 1;
                    recompute(u);
                }
            }
            break;
        case 'J':
            if (u->sel < n - 1) {
                plan_activity_t t = a->plan.act[u->sel];
                a->plan.act[u->sel] = a->plan.act[u->sel + 1];
                a->plan.act[u->sel + 1] = t;
                u->sel++;
                a->dirty = 1;
                recompute(u);
            }
            break;
        case 'K':
            if (u->sel > 0) {
                plan_activity_t t = a->plan.act[u->sel];
                a->plan.act[u->sel] = a->plan.act[u->sel - 1];
                a->plan.act[u->sel - 1] = t;
                u->sel--;
                a->dirty = 1;
                recompute(u);
            }
            break;
        case 't': snap(u); break;
        case 'u': choose_uplink(u); break;
        case 'c': pick_command(u); break;
        case 'h': case KEY_LEFT: u->view_t0 -= u->view_span / 8; break;
        case 'l': case KEY_RIGHT: u->view_t0 += u->view_span / 8; break;
        case 'H': u->view_t0 -= u->view_span / 2; break;
        case 'L': u->view_t0 += u->view_span / 2; break;
        case '+': case '=': case '-': case '_': {
            long long centre = u->view_t0 + u->view_span / 2;
            int z = 0;
            while (z < N_ZOOMS - 1 && ZOOMS[z] < u->view_span) z++;
            if ((ch == '+' || ch == '=') && z > 0) z--;
            if ((ch == '-' || ch == '_') && z < N_ZOOMS - 1) z++;
            u->view_span = ZOOMS[z];
            centre_on(u, centre);
            break;
        }
        case 'n': centre_on(u, now_ms()); break;
        case KEY_NPAGE: u->detail_top += u->detail_page; break;
        case KEY_PPAGE: u->detail_top -= u->detail_page; break;
        case 'g':
            if (u->sel < n && act_first_time(a, u->sel)) centre_on(u, act_first_time(a, u->sel));
            else if (a->plan.aos_ms) centre_on(u, a->plan.aos_ms);
            break;
        default: return 0;
    }
    return 1;
}

int mp_tui_run(mp_app_t *a, int offline)
{
    ui_t u;
    memset(&u, 0, sizeof u);
    u.a = a;
    u.offline = offline;
    u.tab = TAB_PLAN;
    u.view_span = 12 * 3600000LL;

    if (a->plan.n_act == 0 && !a->plan_path[0]) plan_add(&a->plan, plan_kind_find("preamble"));

    // Libraries that print to stderr would scribble over the screen
    fflush(stderr);
    int saved_err = dup(2);
    int devnull = open("/dev/null", O_WRONLY);
    if (devnull >= 0) dup2(devnull, 2);

    setlocale(LC_ALL, "");
    initscr();
    cbreak();
    noecho();
    nonl();
    keypad(stdscr, TRUE);
    set_escdelay(25);
    curs_set(0);
    timeout(250);
    mousemask(BUTTON1_PRESSED, NULL);
    mouseinterval(0);
    colors(&u);

    say(&u, 0, "reading the packet database...");
    draw_all(&u);
    refresh();
    mp_status_reload(a);
    if (!offline) mp_satnogs_refresh(a, 0, 6);
    start_orbit(&u);
    recompute(&u);
    centre_on(&u, (a->plan.aos_ms ? a->plan.aos_ms : now_ms()) + u.view_span / 2 - 3600000LL);
    say(&u, 0, "%s", a->status.db_ok ? "" : a->status.db_err);

    int quit = 0;
    while (!quit) {
        if (mp_orbit_poll(a)) {
            if (a->orbit.ready) {
                if (a->plan.aos_ms == 0) {
                    const mp_pass_t *p = mp_next_pass(a, now_ms() + 300000LL, 10.0);
                    if (p) {
                        mp_set_uplink(a, p);
                        centre_on(&u, p->aos_ms + u.view_span / 2 - 3600000LL);
                        say(&u, C_OK, "uplink pass: the next one above 10 deg (u to choose another)");
                    }
                }
            } else {
                say(&u, C_ERR, "orbit: %s", a->orbit.err);
            }
            recompute(&u);
        }
        if (mp_satnogs_poll(a)) {
            mp_status_reload(a);
            recompute(&u);
        }
        draw_all(&u);
        refresh();
        int ch = getch();
        if (ch == ERR) continue;
        u.msg[0] = '\0';
        if (ch == KEY_RESIZE) continue;
        if (ch == KEY_MOUSE) {
            MEVENT ev;
            if (getmouse(&ev) == OK && (ev.bstate & BUTTON1_PRESSED)) {
                if (ev.y == 1) {
                    int x = 1;
                    static const int W[TAB_N] = { 10, 8, 10, 12 };
                    for (int t = 0; t < TAB_N; ++t) {
                        if (ev.x >= x && ev.x < x + W[t]) u.tab = (tab_t) t;
                        x += W[t] + 1;
                    }
                }
            }
            continue;
        }
        if (!(u.tab == TAB_PLAN && u.editing)) {
            if (ch >= '1' && ch <= '4') { u.tab = (tab_t)(ch - '1'); continue; }
            if (ch == '\t') { u.tab = (tab_t)((u.tab + 1) % TAB_N); continue; }
            if (ch == '?') { help_screen(&u); continue; }
            if (ch == 'w') { save(&u); continue; }
            if (ch == 'x') { export_agenda(&u); continue; }
            if (ch == 'p') { post_picture(&u); continue; }
            if (ch == 'i') { import_file(&u); continue; }
            if (ch == 'r') {
                mp_status_reload(a);
                if (!u.offline) mp_satnogs_refresh(a, 1, 6);
                recompute(&u);
                say(&u, C_OK, "re-read the packet database%s", u.offline ? "" : "; listing SatNOGS");
                continue;
            }
            if (ch == 'q') {
                if (!a->dirty || confirm(&u, "Quit without saving the plan?")) quit = 1;
                continue;
            }
        }
        switch (u.tab) {
            case TAB_PLAN:
                handle_plan_key(&u, ch);
                break;
            case TAB_AGENDA:
                if (ch == 'j' || ch == KEY_DOWN) u.agenda_top++;
                else if (ch == 'k' || ch == KEY_UP) u.agenda_top--;
                else if (ch == KEY_NPAGE || ch == ' ') u.agenda_top += LINES - 6;
                else if (ch == KEY_PPAGE) u.agenda_top -= LINES - 6;
                else if (ch == 'g') u.agenda_top = 0;
                else if (ch == 'G') u.agenda_top = a->entries.n;
                break;
            case TAB_FINDINGS:
                if (ch == 'j' || ch == KEY_DOWN) u.find_sel++;
                else if (ch == 'k' || ch == KEY_UP) u.find_sel--;
                else if ((ch == '\n' || ch == '\r' || ch == KEY_ENTER) && u.find_sel < a->findings.n) {
                    const plan_finding_t *f = &a->findings.v[u.find_sel];
                    if (f->act >= 0) {
                        u.sel = f->act;
                        u.tab = TAB_PLAN;
                        if (f->t_ms > 0) centre_on(&u, f->t_ms);
                    }
                }
                break;
            default:
                break;
        }
    }
    endwin();
    fflush(stderr);
    if (saved_err >= 0) {
        dup2(saved_err, 2);
        close(saved_err);
    }
    if (devnull >= 0) close(devnull);
    return 0;
}
