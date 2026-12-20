/*

    Simple Satellite Operations  utils/telemetry_browser.c

    The beacons as curves. A small raylib GUI that reads every beacon in
    the packet database -- the satellite's own and the extended-beacon
    blob's -- and plots any of its telemetry fields against time in a
    stack of panels, so a question like "was the battery colder on the
    passes where the solar array dropped out" is a matter of ticking two
    boxes.

    Panels: how many there are is set with the slider (or - and =), and
    their sizes depend on that alone. Click a panel to give it the
    focus; space or a click in the list adds the field to that panel or
    takes it out. Fields in the same unit share the panel's left axis;
    a field in a second unit gets the right axis, and a third unit is
    refused. In follow mode (f) the focused panel shows just the field
    under the list cursor, so walking the list is a way of looking at
    each field in turn.

    The field list on the left is the catalogue in src/beacon/
    beacon_series.c, grouped by subsystem. Fields the basic beacon does
    not carry are marked "ext": only the extended-beacon blob downlinks
    the ADCS state, the attitude and the per-channel solar
    measurements, so those series exist only for the stretch of the
    mission where the blob was running. Fields marked "v5" came with
    blob v5 (2026-11-03, packet type 0x21) -- the wheel speeds, the
    pointing error, the Kalman filter's innovation and gyro bias, the
    ADCS and GNSS power, the fifth solar channel -- and exist from then.

    What is NOT plotted, deliberately: a field whose value in a packet
    is a subsystem's "no reading" marker (the blob's -9999, a dead
    thermistor's INT16_MAX, the MPI's -99 for "not active"). Those are
    dropped rather than drawn, so a gap in a curve means the satellite
    had nothing to tell us rather than that it reported minus ten
    thousand volts.

    Time: the axis is real time, and the beacons heard live arrive in
    clumps -- a few minutes of them per pass, then hours of nothing. So
    no line is drawn across a gap longer than a few minutes, and [ and ]
    jump from one pass to the next, which is the navigation that
    actually matches the data. A live beacon's moment is its ground
    reception time, the same clock the rest of these tools use.

    From blob v5 the satellite also stores its beacons on board and
    sends runs of them back later, so the orbit between passes fills in.
    A stored beacon is placed at the time the satellite's own clock gave
    it, which can be hours before it was heard; one stored before that
    clock was set has no time and is left out, and so is the stored
    copy of a beacon that was also heard live. The passes [ and ] step
    through are found from the live beacons alone. In the CSV the beacon
    column says basic, ext, or history.

    Keys:
      click panel  focus it                      - =          fewer / more panels
      up/down      move in the field list        space/enter  add to / take from
      f            follow mode                                the focused panel
      left/right   pan through time              scroll       zoom about the cursor
      drag         zoom to the stretch dragged   right click  back out of a drag zoom
      shift-drag   measure a stretch             swipe        sideways on a trackpad: pan
      [ ]          previous / next pass          a            a group, into the panel
      g            the whole record in view      n            empty the focused panel
      e            write the visible window to telemetry.csv
      F5           re-read the database          q            quit

    Read-only on the database and safe to run while a receiver fills it.

    Usage:
      telemetry_browser [--db=<packet_db.sqlite>] [--fields=<k,k,...>]

    With no --db the default store is used ($SSO_PACKET_DB, else the
    FrontierSat root's packet_db.sqlite). --fields opens with those
    field keys plotted instead of the default few, one panel per comma,
    with keys joined by + sharing a panel (batt_v+obc_t,pcu_in); the
    key of each field is the first word of its row in the list.

    The view is kept between sessions: quitting writes the panels and
    their fields, the focus, follow mode, the list cursor, the time
    window and the window's size to
    ~/.local/state/simple_sat_ops/telemetry_browser.state, and the next
    start opens on them, with --fields still choosing the panels when it
    is given. A time window that reached the newest beacon is stretched
    to the newest one there is now. Delete the file to come back up on
    the defaults.

    Copyright (C) 2026  Johnathan K Burchill

    This program is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    This program is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with this program.  If not, see <https://www.gnu.org/licenses/>.

*/

#include <raylib.h>

#include "beacon_cts1.h"
#include "beacon_series.h"
#include "packet_db.h"
#include "sso_paths.h"
#include "sso_version.h"

#include <ctype.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef WITH_SQLITE3
int main(int argc, char **argv)
{
    if (sso_version_handle(argc, argv, "telemetry_browser")) return 0;
    (void)argc; (void)argv;
    fprintf(stderr,
            "telemetry_browser: built without sqlite3 support. Install\n"
            "libsqlite3-dev (or `brew install sqlite`) and rebuild.\n");
    return 1;
}
#else

#include <sqlite3.h>

// The left column, the help line along the bottom, and how tall one
// row of the field list is.
#define LEFT_W    270
#define FOOTER_H  26
#define ROW_H     19

// No line is drawn between two samples further apart than this: the
// beacons come a clump per pass, and joining one pass to the next
// draws a straight line across hours of nothing that reads as data.
// Five minutes is longer than any beacon interval seen in flight (the
// satellite's own is about 30 s, the blob's whatever it was started
// with) and far shorter than the gap between passes.
#define GAP_MS    (5.0 * 60.0 * 1000.0)

// Two samples further apart than this belong to different passes, for
// the [ and ] keys. Longer than GAP_MS so a beacon that went missing
// mid-pass does not split it in two.
#define PASS_GAP_MS (20.0 * 60.0 * 1000.0)

// How much of a pass is in view when [ or ] jumps to one, and the
// narrowest and widest the window can be zoomed.
#define PASS_PAD_MS   (4.0 * 60.0 * 1000.0)
#define MIN_SPAN_MS   (10.0 * 1000.0)

// The mouse on the plots, as in mpi_viewer: a drag across them zooms to
// the stretch it covered and a shift-drag measures one. A press must
// move this many points before it is a drag rather than a click. A right
// click walks back out through as many drag zooms as ZOOM_STACK keeps.
#define DRAG_MIN_PX   4
#define ZOOM_STACK    32
#define DRAG_NONE     0
#define DRAG_ZOOM     1
#define DRAG_MEASURE  2

// One beacon: when it was made and its bytes -- the moment it arrived,
// or for a stored one the satellite's own time for it. The whole payload
// is kept rather than the fields pulled out at load time, so ticking a
// new field costs no reload.
typedef struct {
    double   ts_ms;
    uint16_t len;
    uint8_t  is_ext;
    uint8_t  is_hist;        // stored on board and sent back later
    uint8_t  payload[204];   // 198 or 202 for extended, 130 or 134 for basic
} sample_t;

static sample_t *g_s   = NULL;
static int       g_n   = 0;
static int       g_nb  = 0;   // of those: basic beacons
static int       g_nx  = 0;   // of those: extended ones heard live
static int       g_nh  = 0;   // of those: extended ones stored and sent back

// The passes, as the times of their first and last beacon heard live.
typedef struct { double t0, t1; } pass_t;
static pass_t *g_pass  = NULL;
static int     g_npass = 0;

// ---- the font (the pattern the other raylib tools use) ---------------------

static Font  g_font;
static int   g_font_loaded = 0;
static float g_font_spacing = 1.0f;
static char  g_font_path[1024];

static int load_ui_font(void)
{
    const char *home = getenv("HOME");
    const char *xdg = getenv("XDG_DATA_HOME");
    char cands[5][1024];
    int n = 0;
    if (xdg && xdg[0])
        snprintf(cands[n++], sizeof cands[0],
                 "%s/simple_sat_ops/SourceCodePro-Regular.ttf", xdg);
    if (home && home[0]) {
        snprintf(cands[n++], sizeof cands[0],
                 "%s/.local/share/simple_sat_ops/SourceCodePro-Regular.ttf", home);
        snprintf(cands[n++], sizeof cands[0],
                 "%s/src/simple_sat_ops/assets/SourceCodePro-Regular.ttf", home);
    }
    snprintf(cands[n++], sizeof cands[0], "assets/SourceCodePro-Regular.ttf");
    snprintf(cands[n++], sizeof cands[0], "../assets/SourceCodePro-Regular.ttf");

    // The printable-ASCII range at a large base size, kept for a size the
    // per-size fonts below cannot make: mipmapped, so shrinking it samples
    // a level near the size drawn instead of skipping texels.
    int cp[95];
    for (int c = 0x20; c <= 0x7E; c++) cp[c - 0x20] = c;
    for (int i = 0; i < n; i++) {
        if (!FileExists(cands[i])) continue;
        g_font = LoadFontEx(cands[i], 48, cp, 95);
        if (g_font.texture.id != 0) {
            GenTextureMipmaps(&g_font.texture);
            SetTextureFilter(g_font.texture, TEXTURE_FILTER_TRILINEAR);
            snprintf(g_font_path, sizeof g_font_path, "%s", cands[i]);
            return 1;
        }
    }
    fprintf(stderr, "telemetry_browser: TTF font not found; "
                    "using raylib default\n");
    return 0;
}

// Text is drawn from a font made at the size it is drawn at, times the
// display's pixel scale (2 on a Retina screen), so each glyph lands on
// whole screen pixels just as the font's outlines were smoothed into
// them. The one 48-pixel font shrunk to every size, 10 to 18, came out
// ragged: sampling a texture shrunk three or four times skips most of it.
// A size is made the first time it is drawn, and made again when the
// window moves to a screen of another scale.
#define UI_FONT_MAX_SIZE 48
static Font  g_size_font[UI_FONT_MAX_SIZE + 1];
static float g_size_font_scale = 0.0f;

static void unload_size_fonts(void)
{
    for (int i = 0; i <= UI_FONT_MAX_SIZE; i++) {
        if (g_size_font[i].texture.id != 0) UnloadFont(g_size_font[i]);
        g_size_font[i] = (Font){ 0 };
    }
}

// Called once a frame, before anything is measured or drawn: a font made
// for one scale must not be thrown away part-way through a frame that has
// used it.
static void check_font_scale(void)
{
    float scale = GetWindowScaleDPI().x;
    if (scale <= 0.0f) scale = 1.0f;
    if (scale != g_size_font_scale) {
        unload_size_fonts();
        g_size_font_scale = scale;
    }
}

static const Font *font_for(int size)
{
    if (size < 1 || size > UI_FONT_MAX_SIZE || g_size_font_scale <= 0.0f) return &g_font;
    Font *f = &g_size_font[size];
    if (f->texture.id == 0) {
        int cp[95];
        for (int c = 0x20; c <= 0x7E; c++) cp[c - 0x20] = c;
        *f = LoadFontEx(g_font_path, (int) lroundf((float) size * g_size_font_scale), cp, 95);
        if (f->texture.id == 0) {
            *f = (Font){ 0 };
            return &g_font;
        }
        SetTextureFilter(f->texture, TEXTURE_FILTER_BILINEAR);
    }
    return f;
}

static void draw_text(const char *s, int x, int y, int size, Color c)
{
    if (g_font_loaded)
        DrawTextEx(*font_for(size), s, (Vector2){ (float) x, (float) y }, (float) size,
                   g_font_spacing, c);
    else
        DrawText(s, x, y, size, c);
}

static int text_width(const char *s, int size)
{
    if (g_font_loaded)
        return (int) MeasureTextEx(*font_for(size), s, (float) size, g_font_spacing).x;
    return MeasureText(s, size);
}

static void fmt_utc(double ts_ms, char *out, size_t n)
{
    time_t secs = (time_t) (ts_ms / 1000.0);
    struct tm tm;
    gmtime_r(&secs, &tm);
    strftime(out, n, "%Y-%m-%d %H:%M:%S", &tm);
}

static void fmt_utc_short(double ts_ms, char *out, size_t n)
{
    time_t secs = (time_t) (ts_ms / 1000.0);
    struct tm tm;
    gmtime_r(&secs, &tm);
    strftime(out, n, "%m-%d %H:%M", &tm);
}

// ---- loading ---------------------------------------------------------------

static void free_samples(void)
{
    free(g_s);    g_s = NULL;    g_n = 0; g_nb = 0; g_nx = 0; g_nh = 0;
    free(g_pass); g_pass = NULL; g_npass = 0;
}

// Split the beacons heard live into passes: runs of them no further
// apart than PASS_GAP_MS. The stored ones are left out. They fill the
// orbit between passes with hardly a gap, and counted in, they would run
// a week of passes together into one.
static void build_passes(void)
{
    free(g_pass);
    g_pass = NULL;
    g_npass = 0;
    int cap = 0;
    int i = 0;
    while (i < g_n) {
        if (g_s[i].is_hist) { i++; continue; }
        const double t0 = g_s[i].ts_ms;
        double t1 = t0;
        int j = i + 1;
        for (; j < g_n; j++) {
            if (g_s[j].is_hist) continue;
            if (g_s[j].ts_ms - t1 > PASS_GAP_MS) break;
            t1 = g_s[j].ts_ms;
        }
        if (g_npass == cap) {
            int ncap = cap ? cap * 2 : 128;
            pass_t *t = (pass_t *) realloc(g_pass, (size_t) ncap * sizeof *t);
            if (t == NULL) break;
            g_pass = t;
            cap = ncap;
        }
        g_pass[g_npass].t0 = t0;
        g_pass[g_npass].t1 = t1;
        g_npass++;
        i = j;
    }
}

static int cmp_double(const void *a, const void *b)
{
    const double p = *(const double *) a, q = *(const double *) b;
    return (p > q) - (p < q);
}

static int cmp_sample_time(const void *a, const void *b)
{
    return cmp_double(&((const sample_t *) a)->ts_ms,
                      &((const sample_t *) b)->ts_ms);
}

// A stored beacon has the bytes of one that may also have been heard
// live when it was made, bar end_message, and is dated differently: by
// the satellite's clock rather than by its reception. Both carry the
// same moment on the satellite's clock, so drop the stored copy of any
// beacon heard live, as beacon_attitude does. Only blob v5 on stores
// beacons, so only its live ones are looked at.
static void drop_history_heard_live(void)
{
    int nl = 0;
    for (int k = 0; k < g_n; k++)
        if (!g_s[k].is_hist
            && g_s[k].payload[0] == COMMS_PACKET_TYPE_BEACON_EXTENDED_V5PLUS) nl++;
    if (nl == 0) return;
    double *live = (double *) malloc((size_t) nl * sizeof *live);
    if (live == NULL) return;
    nl = 0;
    for (int k = 0; k < g_n; k++) {
        if (g_s[k].is_hist
            || g_s[k].payload[0] != COMMS_PACKET_TYPE_BEACON_EXTENDED_V5PLUS) continue;
        COMMS_beacon_extended_packet_t b;
        memcpy(&b, g_s[k].payload, sizeof b);
        live[nl++] = (double) b.unix_epoch_time_ms;
    }
    qsort(live, (size_t) nl, sizeof *live, cmp_double);

    // A stored beacon's ts_ms is already its satellite clock time.
    int m = 0;
    for (int k = 0; k < g_n; k++) {
        if (g_s[k].is_hist
            && bsearch(&g_s[k].ts_ms, live, (size_t) nl, sizeof *live, cmp_double) != NULL) {
            g_nh--;
            continue;
        }
        if (m != k) g_s[m] = g_s[k];
        m++;
    }
    g_n = m;
    free(live);
}

// Every beacon in the database, in time order. Both kinds: the basic
// beacon is recognised by its stored type, the extended one by its
// shape, because the extended beacons decoded before the ground station
// knew that packet type are stored as "unknown" (the same reason
// packet_browser has its own predicate for them). The extended ones are
// of both types, 0x20 from blob versions 2 to 4 and 0x21 from v5 on,
// live (" X") and, from v5, stored on board and sent back later (" S").
static int load_samples(const char *db_path)
{
    free_samples();

    sqlite3 *db = NULL;
    // Read-write, not read-only: under SQLITE_OPEN_READONLY a WAL
    // database falls back to journal emulation whose read lock blocks
    // the receiver. Nothing here writes.
    if (sqlite3_open_v2(db_path, &db, SQLITE_OPEN_READWRITE, NULL) != SQLITE_OK) {
        fprintf(stderr, "telemetry_browser: cannot open %s: %s\n",
                db_path, db ? sqlite3_errmsg(db) : "?");
        if (db != NULL) sqlite3_close(db);
        return -1;
    }
    sqlite3_busy_timeout(db, 5000);

    // Frames whose decode went wrong are left out. A series is read as
    // numbers, and one frame of noise in it is a spike of twenty
    // million degrees through an otherwise readable temperature curve;
    // the operator's live panel makes the opposite trade on purpose
    // (see beacon_magic_intact). Reed-Solomon giving up and the CSP
    // CRC32 failing are both grounds here, and beacon_magic_intact
    // below catches the rest.
    //
    // The two kinds of beacon are bracketed together so those
    // exclusions apply to both: AND binds tighter than OR, and without
    // the brackets they would have applied only to the second.
    const char *sql =
        "SELECT (julianday(ts_received) - 2440587.5) * 86400000.0, payload "
        "FROM packet "
        "WHERE rs_errs != -2 AND crc_status != 0 "
        "  AND ((packet_type = 1 AND length(payload) IN (130, 134)) "
        "       OR (length(payload) IN (198, 202) "
        "           AND substr(payload, 1, 1) IN (x'20', x'21') "
        "           AND (substr(payload, 2, 4) = x'43545331' "
        "                OR substr(payload, 127, 2) IN (x'2058', x'2053')))) "
        "ORDER BY ts_received";

    sqlite3_stmt *st = NULL;
    if (sqlite3_prepare_v2(db, sql, -1, &st, NULL) != SQLITE_OK) {
        fprintf(stderr, "telemetry_browser: query failed: %s\n",
                sqlite3_errmsg(db));
        sqlite3_close(db);
        return -1;
    }

    int cap = 0;
    while (sqlite3_step(st) == SQLITE_ROW) {
        const uint8_t *pl = (const uint8_t *) sqlite3_column_blob(st, 1);
        int pln = sqlite3_column_bytes(st, 1);
        if (pl == NULL || pln <= 0 || pln > (int) sizeof g_s[0].payload) continue;
        const int is_ext = beacon_is_extended(pl, (size_t) pln);
        const int is_bas = beacon_is_basic(pl, (size_t) pln);
        if (!is_ext && !is_bas) continue;
        // The last of the decode checks: both magic fields exactly as
        // the satellite writes them. This is what keeps the 130 frames
        // in the operational store that are the right length and pass
        // their CRC but hold noise out of the curves.
        if (!beacon_magic_intact(pl, (size_t) pln)) continue;

        // A stored beacon was made up to hours before it was heard, so its
        // time is the satellite's clock -- the only one it carries -- and
        // one stored before that clock was ever set has no time at all.
        const int is_hist = is_ext && beacon_ext_is_history(pl, (size_t) pln);
        double ts_ms = sqlite3_column_double(st, 0);
        if (is_hist) {
            COMMS_beacon_extended_packet_t b;
            memcpy(&b, pl, sizeof b);
            if (b.last_time_sync_source_enum == 0) continue;
            ts_ms = (double) b.unix_epoch_time_ms;
        }

        if (g_n == cap) {
            int ncap = cap ? cap * 2 : 4096;
            sample_t *t = (sample_t *) realloc(g_s, (size_t) ncap * sizeof *t);
            if (t == NULL) break;
            g_s = t;
            cap = ncap;
        }
        sample_t *s = &g_s[g_n++];
        s->ts_ms   = ts_ms;
        s->len     = (uint16_t) pln;
        s->is_ext  = (uint8_t) (is_ext ? 1 : 0);
        s->is_hist = (uint8_t) (is_hist ? 1 : 0);
        memcpy(s->payload, pl, (size_t) pln);
        if (is_hist) g_nh++; else if (is_ext) g_nx++; else g_nb++;
    }
    sqlite3_finalize(st);
    sqlite3_close(db);
    drop_history_heard_live();
    // The stored beacons go in where they were made, not where heard.
    qsort(g_s, (size_t) g_n, sizeof *g_s, cmp_sample_time);
    build_passes();
    return g_n;
}

// ---- the view --------------------------------------------------------------

// The panels. How many are on screen is the slider's setting, and their
// sizes follow from that alone -- adding a series never reflows the
// screen. A panel holds several series; those sharing the first one's
// unit read off the left axis, those in a second unit off the right,
// and a third unit is refused because it would have no axis to read.
// Panels past the slider's setting keep what they hold, so sliding the
// count down and back up loses nothing.
#define MAX_PANELS    8
#define MAX_PER_PANEL 6

typedef struct {
    int field[MAX_PER_PANEL];   // indices into BEACON_SERIES_FIELDS
    int n;
} panel_t;

static panel_t g_panel[MAX_PANELS];
static int     g_npanel = 3;
static int     g_focus  = 0;

// Follow mode: the focused panel shows whatever field the list cursor
// is on, so walking the list with the arrows is a way of looking at
// every field in turn.
static int     g_follow = 0;

static int    g_cursor = 0;
static float  g_list_scroll = 0.0f;

// The time window on screen.
static double g_t0 = 0.0, g_t1 = 0.0;

static char   g_status[200] = "";
static float  g_status_left = 0.0f;

static void set_status(float secs, const char *msg)
{
    snprintf(g_status, sizeof g_status, "%s", msg);
    g_status_left = secs;
}

// Where field k sits in panel p, or -1.
static int panel_slot(const panel_t *p, int k)
{
    for (int i = 0; i < p->n; i++) if (p->field[i] == k) return i;
    return -1;
}

// The panel's two units: the first series' is the left axis, the first
// series in any other unit is the right. NULL when there is none.
static void panel_units(const panel_t *p, const char **left, const char **right)
{
    *left = NULL;
    *right = NULL;
    for (int i = 0; i < p->n; i++) {
        const char *u = BEACON_SERIES_FIELDS[p->field[i]].unit;
        if (*left == NULL) *left = u;
        else if (strcmp(u, *left) != 0 && *right == NULL) *right = u;
    }
}

static const char *unit_name(const char *u)
{
    return u[0] ? u : "no unit";
}

// Add field k to panel p. Returns 1 if it went in.
static int panel_add(panel_t *p, int k)
{
    if (panel_slot(p, k) >= 0) return 1;
    if (p->n >= MAX_PER_PANEL) {
        char msg[120];
        snprintf(msg, sizeof msg, "%d series is as many as one panel takes",
                 MAX_PER_PANEL);
        set_status(4.0f, msg);
        return 0;
    }
    const char *l, *r;
    panel_units(p, &l, &r);
    const char *u = BEACON_SERIES_FIELDS[k].unit;
    if (l != NULL && r != NULL && strcmp(u, l) != 0 && strcmp(u, r) != 0) {
        char msg[160];
        snprintf(msg, sizeof msg,
                 "this panel's axes are %s and %s; %s needs a panel of its own",
                 unit_name(l), unit_name(r), unit_name(u));
        set_status(5.0f, msg);
        return 0;
    }
    p->field[p->n++] = k;
    return 1;
}

static void panel_toggle(panel_t *p, int k)
{
    const int i = panel_slot(p, k);
    if (i < 0) { panel_add(p, k); return; }
    for (int j = i; j + 1 < p->n; j++) p->field[j] = p->field[j + 1];
    p->n--;
}

// Put the cursor's field alone in the focused panel (follow mode).
static void follow_cursor(void)
{
    g_panel[g_focus].n = 1;
    g_panel[g_focus].field[0] = g_cursor;
}

static void view_all(void)
{
    if (g_n == 0) { g_t0 = 0; g_t1 = 1; return; }
    g_t0 = g_s[0].ts_ms;
    g_t1 = g_s[g_n - 1].ts_ms;
    const double pad = (g_t1 - g_t0) * 0.02 + 1000.0;
    g_t0 -= pad;
    g_t1 += pad;
}

// Put pass p in the window. Clamped to the passes that exist, so
// holding ] at the end of the record does nothing rather than walking
// off it.
static void view_pass(int p)
{
    if (g_npass == 0) return;
    if (p < 0) p = 0;
    if (p >= g_npass) p = g_npass - 1;
    g_t0 = g_pass[p].t0 - PASS_PAD_MS;
    g_t1 = g_pass[p].t1 + PASS_PAD_MS;
}

// The pass nearest the middle of the window, which is what [ and ]
// step from.
static int current_pass(void)
{
    if (g_npass == 0) return 0;
    const double mid = 0.5 * (g_t0 + g_t1);
    int best = 0;
    double bestd = 1e30;
    for (int p = 0; p < g_npass; p++) {
        const double c = 0.5 * (g_pass[p].t0 + g_pass[p].t1);
        const double d = fabs(c - mid);
        if (d < bestd) { bestd = d; best = p; }
    }
    return best;
}

// The moment at screen column x, held to the stretch time runs across
// (data_x to data_x + data_w), and the column a moment is drawn at.
static double time_at_x(float x, int data_x, int data_w)
{
    if (x < (float) data_x) x = (float) data_x;
    if (x > (float) (data_x + data_w)) x = (float) (data_x + data_w);
    return g_t0 + (g_t1 - g_t0) * (double) (x - (float) data_x) / (double) data_w;
}

static float x_at_time(double t, int data_x, int data_w)
{
    return (float) data_x + (float) ((t - g_t0) / (g_t1 - g_t0) * (double) data_w);
}

// A length of time in the unit that reads best for it.
static void fmt_span(double ms, char *out, size_t n)
{
    const double s = ms / 1000.0;
    if (s < 180.0)         snprintf(out, n, "%.0f s", s);
    else if (s < 10800.0)  snprintf(out, n, "%.1f min", s / 60.0);
    else if (s < 259200.0) snprintf(out, n, "%.1f h", s / 3600.0);
    else                   snprintf(out, n, "%.1f days", s / 86400.0);
}

// The first sample at or after t. The samples are in time order, and
// with a dozen series on screen each walking the whole record every
// frame, starting at the window instead matters.
static int first_at(double t)
{
    int lo = 0, hi = g_n;
    while (lo < hi) {
        const int mid = lo + (hi - lo) / 2;
        if (g_s[mid].ts_ms < t) lo = mid + 1; else hi = mid;
    }
    return lo;
}

// ---- plotting --------------------------------------------------------------

// The colours a panel's series take, by their place in it. Chosen to
// stay apart on the dark background and to read beside each other.
static const Color SERIES_C[] = {
    { 120, 200, 255, 255 },   // pale blue
    { 255, 180,  90, 255 },   // amber
    { 150, 240, 170, 255 },   // green
    { 240, 140, 200, 255 },   // pink
    { 230, 230, 130, 255 },   // yellow
    { 180, 170, 255, 255 },   // violet
    { 255, 140, 130, 255 },   // salmon
    { 140, 230, 230, 255 },   // cyan
};
#define SERIES_NC ((int) (sizeof SERIES_C / sizeof SERIES_C[0]))

// Room either side of every panel for its axis labels. The same on all
// of them, with or without a right axis, so one moment is at one x all
// the way down the screen.
#define PAD_L 58
#define PAD_R 58

// A rounded step for the y axis: 1, 2 or 5 times a power of ten, the
// largest that still gives at least two labelled lines.
static double nice_step(double span, int want)
{
    if (span <= 0.0 || want < 1) return 1.0;
    const double raw = span / (double) want;
    const double mag = pow(10.0, floor(log10(raw)));
    const double norm = raw / mag;
    if (norm < 1.5) return mag;
    if (norm < 3.5) return 2.0 * mag;
    if (norm < 7.5) return 5.0 * mag;
    return 10.0 * mag;
}

// Where panel i of n sits between top and top + h.
static void panel_rect(int i, int n, int top, int h, int *y, int *ph)
{
    const int gap = 6;
    const int each = (h - gap * (n - 1)) / n;
    *y = top + i * (each + gap);
    *ph = each;
}

// The range of every series in p with unit u, over the window, padded
// so the curve does not touch the panel's edges. Returns how many
// samples it saw.
static int axis_range(const panel_t *p, const char *u, int i0, int i1,
                      double *lo_out, double *hi_out)
{
    double lo = 1e300, hi = -1e300;
    int seen = 0;
    for (int k = 0; k < p->n; k++) {
        const bs_field_t *f = &BEACON_SERIES_FIELDS[p->field[k]];
        if (strcmp(f->unit, u) != 0) continue;
        for (int i = i0; i < i1; i++) {
            double v = 0.0;
            if (!beacon_series_value(f, g_s[i].payload, g_s[i].len, &v)) continue;
            if (v < lo) lo = v;
            if (v > hi) hi = v;
            seen++;
        }
    }
    if (seen == 0) return 0;
    // A flat series would otherwise be a line on the axis with no
    // scale; give it a little room either side so the value reads.
    if (hi - lo < 1e-9) {
        const double pad = (fabs(hi) > 1.0) ? fabs(hi) * 0.05 : 0.5;
        lo -= pad;
        hi += pad;
    } else {
        const double pad = (hi - lo) * 0.08;
        lo -= pad;
        hi += pad;
    }
    *lo_out = lo;
    *hi_out = hi;
    return seen;
}

// The labelled lines of one axis. The left axis draws its grid across
// the panel; the right one only ticks its edge, since two grids on one
// panel are a mesh nobody can read.
static void draw_axis(double lo, double hi, int px, int py, int pw, int ph,
                      int right)
{
    const double step = nice_step(hi - lo, 3);
    // Enough decimals for the step to show, and no more.
    const int dp = step >= 10.0 ? 0 : step >= 1.0 ? 1 : step >= 0.1 ? 2 : 3;
    for (double gv = ceil(lo / step) * step; gv <= hi; gv += step) {
        const int gy = py + ph - (int) ((double) ph * (gv - lo) / (hi - lo));
        if (gy < py || gy > py + ph) continue;
        char lab[32];
        snprintf(lab, sizeof lab, "%.*f", dp, gv);
        if (right) {
            DrawLine(px + pw - 5, gy, px + pw, gy, (Color){ 90, 90, 100, 255 });
            draw_text(lab, px + pw + 6, gy - 5, 11, GRAY);
        } else {
            DrawLine(px, gy, px + pw, gy, (Color){ 44, 44, 54, 255 });
            draw_text(lab, px - 6 - text_width(lab, 11), gy - 5, 11, GRAY);
        }
    }
}

// Draw one panel and every series in it.
static void draw_panel(const panel_t *p, int x, int y, int w, int h,
                       int have_cursor, double cursor_ms)
{
    DrawRectangle(x, y, w, h, (Color){ 26, 26, 32, 255 });
    DrawRectangleLines(x, y, w, h, (Color){ 52, 52, 62, 255 });

    const int pad_t = 17, pad_b = 4;
    const int px = x + PAD_L, py = y + pad_t;
    const int pw = w - PAD_L - PAD_R, ph = h - pad_t - pad_b;
    if (pw < 10 || ph < 10) return;

    if (p->n == 0) {
        draw_text("empty: click here, then pick fields on the left",
                  x + 8, y + 3, 12, (Color){ 90, 90, 100, 255 });
        return;
    }

    // The range is found per frame from what is in the window, which
    // keeps the scaling honest as the window moves -- the point of a
    // plot like this is to see the shape of what is in view, not of
    // the whole four months.
    const int i0 = first_at(g_t0), i1 = first_at(g_t1 + 1e-3);
    const char *ul, *ur;
    panel_units(p, &ul, &ur);
    double llo = 0, lhi = 1, rlo = 0, rhi = 1;
    const int lseen = axis_range(p, ul, i0, i1, &llo, &lhi);
    const int rseen = ur ? axis_range(p, ur, i0, i1, &rlo, &rhi) : 0;
    if (lseen) draw_axis(llo, lhi, px, py, pw, ph, 0);
    if (rseen) draw_axis(rlo, rhi, px, py, pw, ph, 1);

    #define SX(t) (px + (int) ((double) pw * ((t) - g_t0) / (g_t1 - g_t0)))

    // The headings run in from the left for the left axis and in from
    // the right for the right one, so which axis a series reads off is
    // where its name is.
    int hx_l = x + 8, hx_r = x + w - 8;
    for (int k = 0; k < p->n; k++) {
        const bs_field_t *f = &BEACON_SERIES_FIELDS[p->field[k]];
        const Color c = SERIES_C[k % SERIES_NC];
        const int on_right = ur != NULL && strcmp(f->unit, ur) == 0;
        const double lo = on_right ? rlo : llo, hi = on_right ? rhi : lhi;
        const int axis_seen = on_right ? rseen : lseen;
        #define SY(v) (py + ph - (int) ((double) ph * ((v) - lo) / (hi - lo)))

        // The series. A dot per sample, and a line between neighbours
        // close enough in time to belong to the same pass.
        int    have_prev = 0, seen = 0, best = -1;
        double prev_t = 0.0, bestd = 1e300, bestv = 0.0;
        Vector2 prev = {0};
        for (int i = i0; i < i1 && axis_seen; i++) {
            double v = 0.0;
            if (!beacon_series_value(f, g_s[i].payload, g_s[i].len, &v)) {
                have_prev = 0;
                continue;
            }
            seen++;
            const double t = g_s[i].ts_ms;
            const Vector2 q = { (float) SX(t), (float) SY(v) };
            if (have_prev && t - prev_t <= GAP_MS) DrawLineEx(prev, q, 1.6f, c);
            prev = q;
            prev_t = t;
            have_prev = 1;
            const double d = fabs(t - cursor_ms);
            if (d < bestd) { bestd = d; best = i; bestv = v; }
        }
        // At four months in one window the dots would merge into a
        // band; zoomed into a pass they are the individual beacons.
        if (seen > 0 && (double) pw / (double) seen > 3.0) {
            for (int i = i0; i < i1; i++) {
                double v = 0.0;
                if (!beacon_series_value(f, g_s[i].payload, g_s[i].len, &v)) continue;
                DrawCircleV((Vector2){ (float) SX(g_s[i].ts_ms), (float) SY(v) },
                            2.0f, c);
            }
        }

        // The heading: the field and its unit, and at the cursor the
        // reading nearest it -- one the satellite actually sent rather
        // than an interpolation between two.
        char head[120];
        if (seen == 0)
            snprintf(head, sizeof head, "%s (%s): none here", f->label,
                     unit_name(f->unit));
        else if (have_cursor && best >= 0)
            snprintf(head, sizeof head, "%s  %.4g %s", f->label, bestv, f->unit);
        else
            snprintf(head, sizeof head, "%s (%s)", f->label, unit_name(f->unit));
        const int tw = text_width(head, 12);
        const Color hc = seen ? c : GRAY;
        if (on_right) { hx_r -= tw; draw_text(head, hx_r, y + 3, 12, hc); hx_r -= 18; }
        else          { draw_text(head, hx_l, y + 3, 12, hc); hx_l += tw + 18; }

        if (have_cursor && best >= 0)
            DrawCircleLines(SX(g_s[best].ts_ms), SY(bestv), 5.0f, RAYWHITE);
        #undef SY
    }
    #undef SX
}

// ---- export ----------------------------------------------------------------

// The visible window, as one CSV row per beacon and one column per
// field on screen, each once however many panels it is in. A field
// with no reading in that beacon is left empty rather than filled with
// a zero.
static int export_csv(const char *path, const int *cols, int ncol)
{
    FILE *fp = fopen(path, "w");
    if (fp == NULL) return -1;
    fprintf(fp, "ts_utc,beacon");
    for (int k = 0; k < ncol; k++)
        fprintf(fp, ",%s", BEACON_SERIES_FIELDS[cols[k]].key);
    fputc('\n', fp);

    long rows = 0;
    for (int i = 0; i < g_n; i++) {
        if (g_s[i].ts_ms < g_t0 || g_s[i].ts_ms > g_t1) continue;
        char ts[32];
        fmt_utc(g_s[i].ts_ms, ts, sizeof ts);
        fprintf(fp, "%sZ,%s", ts,
                g_s[i].is_hist ? "history" : g_s[i].is_ext ? "ext" : "basic");
        for (int k = 0; k < ncol; k++) {
            double v = 0.0;
            if (beacon_series_value(&BEACON_SERIES_FIELDS[cols[k]],
                                    g_s[i].payload, g_s[i].len, &v))
                fprintf(fp, ",%.6g", v);
            else
                fputc(',', fp);
        }
        fputc('\n', fp);
        rows++;
    }
    fclose(fp);
    return (int) rows;
}

// ---- the view kept between sessions ----------------------------------------

// What was on screen when the last session quit, as "key = value" lines
// beside mpi_viewer's own state file. Fields are named by key rather than
// by their place in the list, so a field added to the catalogue later
// cannot shift a saved panel onto the wrong ones.
#define STATE_RELPATH ".local/state/simple_sat_ops/telemetry_browser.state"

static int state_path(char *out, size_t cap)
{
    const char *home = getenv("HOME");
    if (home == NULL || home[0] == '\0') return -1;
    if (snprintf(out, cap, "%s/%s", home, STATE_RELPATH) >= (int) cap) return -1;
    return 0;
}

// Whitespace off both ends of a line, in place, the newline with it.
static char *trim(char *s)
{
    while (*s != '\0' && isspace((unsigned char) *s)) s++;
    char *e = s + strlen(s);
    while (e > s && isspace((unsigned char) e[-1])) e--;
    *e = '\0';
    return s;
}

// The time window and the window size a saved view asks for; the rest
// of it goes straight into the globals.
typedef struct {
    int    have_window;
    double t0, t1;
    double past_newest;   // how far t1 was past the newest beacon; < 0 if short of it
    int    width, height; // 0 when the file gives none
} saved_view_t;

// Read the saved view. The panels, focus and follow mode are taken only
// when keep_panels is 0, which is when --fields did not choose the
// panels itself. Anything the file does not carry, or carries out of
// range, is left as the caller set it: the file is hand-editable.
static void load_state(int keep_panels, saved_view_t *sv)
{
    memset(sv, 0, sizeof *sv);
    sv->past_newest = -1.0;
    char path[1024];
    if (state_path(path, sizeof path) != 0) return;
    FILE *f = fopen(path, "r");
    if (f == NULL) return;

    int cleared = 0, have_t0 = 0, have_t1 = 0;
    char line[1024];
    while (fgets(line, sizeof line, f) != NULL) {
        char *eq = strchr(line, '=');
        if (line[0] == '#' || eq == NULL) continue;
        *eq = '\0';
        char *key = trim(line), *val = trim(eq + 1);
        int p = 0;
        if (sscanf(key, "panel%d", &p) == 1) {
            if (keep_panels || p < 1 || p > MAX_PANELS) continue;
            // The first panel line replaces the panels the caller set up,
            // so a file that names none leaves the defaults alone.
            if (!cleared) {
                for (int i = 0; i < MAX_PANELS; i++) g_panel[i].n = 0;
                cleared = 1;
            }
            char *save = NULL;
            for (char *tok = strtok_r(val, "+", &save); tok != NULL;
                 tok = strtok_r(NULL, "+", &save)) {
                const bs_field_t *bf = beacon_series_find(tok);
                if (bf == NULL) {
                    fprintf(stderr, "telemetry_browser: the saved view names"
                                    " no field '%s'; left out\n", tok);
                    continue;
                }
                panel_add(&g_panel[p - 1], (int) (bf - BEACON_SERIES_FIELDS));
            }
        } else if (strcmp(key, "panels") == 0) {
            const int n = atoi(val);
            if (!keep_panels && n >= 1 && n <= MAX_PANELS) g_npanel = n;
        } else if (strcmp(key, "focus") == 0) {
            if (!keep_panels) g_focus = atoi(val) - 1;
        } else if (strcmp(key, "follow") == 0) {
            if (!keep_panels) g_follow = atoi(val) != 0;
        } else if (strcmp(key, "cursor") == 0) {
            const bs_field_t *bf = beacon_series_find(val);
            if (bf != NULL) g_cursor = (int) (bf - BEACON_SERIES_FIELDS);
        } else if (strcmp(key, "list_scroll") == 0) {
            const double s = atof(val);
            if (s >= 0.0 && s < 1e6) g_list_scroll = (float) s;
        } else if (strcmp(key, "time_from_ms") == 0) {
            sv->t0 = atof(val);
            have_t0 = 1;
        } else if (strcmp(key, "time_to_ms") == 0) {
            sv->t1 = atof(val);
            have_t1 = 1;
        } else if (strcmp(key, "past_newest_ms") == 0) {
            sv->past_newest = atof(val);
        } else if (strcmp(key, "window_width") == 0) {
            sv->width = atoi(val);
        } else if (strcmp(key, "window_height") == 0) {
            sv->height = atoi(val);
        }
    }
    fclose(f);

    if (g_focus < 0 || g_focus >= g_npanel) g_focus = 0;
    if (g_follow) follow_cursor();
    sv->have_window = have_t0 && have_t1 && isfinite(sv->t0) && isfinite(sv->t1)
                   && sv->t1 - sv->t0 >= MIN_SPAN_MS;
    if (sv->width < 640 || sv->width > 16384
        || sv->height < 400 || sv->height > 16384) sv->width = sv->height = 0;
}

// Put the saved time window on screen, once the beacons are loaded. One
// that reached the newest beacon when it was saved reaches the newest
// one now, so a view of the whole record or of the latest pass takes in
// what has arrived since. Returns 0 if there was none to put up.
static int restore_window(const saved_view_t *sv)
{
    if (!sv->have_window || g_n == 0) return 0;
    double t0 = sv->t0, t1 = sv->t1;
    if (sv->past_newest >= 0.0) t1 = g_s[g_n - 1].ts_ms + sv->past_newest;
    // A different, smaller database can leave the window empty.
    if (t1 - t0 < MIN_SPAN_MS || t0 > g_s[g_n - 1].ts_ms || t1 < g_s[0].ts_ms)
        return 0;
    g_t0 = t0;
    g_t1 = t1;
    return 1;
}

// Write the view on quit, by way of a temporary file so a failed write
// never leaves half a file behind.
static int save_state(int width, int height)
{
    char path[1024], tmp[1100];
    if (state_path(path, sizeof path) != 0) return -1;
    if (sso_mkdir_p_for_file(path) != 0) return -1;
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    if (f == NULL) return -1;

    char a[32] = "", b[32] = "";
    fmt_utc(g_t0, a, sizeof a);
    fmt_utc(g_t1, b, sizeof b);
    fprintf(f, "# telemetry_browser's view, written on quit and read at startup.\n");
    fprintf(f, "# Delete this file to come back up on the defaults.\n");
    fprintf(f, "panels = %d\n", g_npanel);
    fprintf(f, "focus = %d\n", g_focus + 1);
    fprintf(f, "follow = %d\n", g_follow);
    // Every panel, the ones hidden by sliding the count down too, since
    // those come back with what they held when it goes up.
    for (int i = 0; i < MAX_PANELS; i++) {
        if (g_panel[i].n == 0) continue;
        fprintf(f, "panel%d = ", i + 1);
        for (int j = 0; j < g_panel[i].n; j++)
            fprintf(f, "%s%s", j ? "+" : "",
                    BEACON_SERIES_FIELDS[g_panel[i].field[j]].key);
        fputc('\n', f);
    }
    fprintf(f, "cursor = %s\n", BEACON_SERIES_FIELDS[g_cursor].key);
    fprintf(f, "list_scroll = %.0f\n", (double) g_list_scroll);
    fprintf(f, "# time window: %sZ to %sZ\n", a, b);
    fprintf(f, "time_from_ms = %.0f\n", g_t0);
    fprintf(f, "time_to_ms = %.0f\n", g_t1);
    const double newest = g_n > 0 ? g_s[g_n - 1].ts_ms : g_t1;
    fprintf(f, "past_newest_ms = %.0f\n", g_t1 >= newest ? g_t1 - newest : -1.0);
    fprintf(f, "window_width = %d\n", width);
    fprintf(f, "window_height = %d\n", height);

    const int bad = ferror(f);
    if (fclose(f) != 0 || bad) { remove(tmp); return -1; }
    if (rename(tmp, path) != 0) { remove(tmp); return -1; }
    return 0;
}

// ---- main ------------------------------------------------------------------

// Fire once on press, then rapidly while held.
static int key_repeat(int key, float *cooldown)
{
    const float delay = 0.30f, rate = 0.05f;
    if (IsKeyPressed(key)) { *cooldown = delay; return 1; }
    if (!IsKeyDown(key)) return 0;
    *cooldown -= GetFrameTime();
    if (*cooldown <= 0.0f) { *cooldown = rate; return 1; }
    return 0;
}

int main(int argc, char **argv)
{
    if (sso_version_handle(argc, argv, "telemetry_browser")) return 0;

    const char *db_arg = NULL;
    const char *fields_arg = NULL;
    for (int i = 1; i < argc; i++) {
        if (strncmp(argv[i], "--db=", 5) == 0) db_arg = argv[i] + 5;
        else if (strncmp(argv[i], "--fields=", 9) == 0) fields_arg = argv[i] + 9;
        else if (strcmp(argv[i], "--help") == 0) {
            printf("Usage: telemetry_browser [--db=<packet_db.sqlite>]"
                   " [--fields=<key+key,key,...>]\n"
                   "Plot FrontierSat's beacon telemetry against time, out of"
                   " the packet DB.\n"
                   "Both beacons are read: the satellite's own and the"
                   " extended-beacon blob's.\n"
                   "--fields gives one panel per comma; keys joined by + share"
                   " a panel.\n"
                   "The view you quit from is opened next time; it is kept in\n"
                   "~/" STATE_RELPATH " (delete it for the defaults).\n\n"
                   "Fields (key -- what it is):\n");
            bs_group_t last = (bs_group_t) -1;
            for (size_t k = 0; k < BEACON_SERIES_FIELD_N; k++) {
                const bs_field_t *f = &BEACON_SERIES_FIELDS[k];
                if (f->group != last) {
                    printf("\n  %s:\n", beacon_series_group_name(f->group));
                    last = f->group;
                }
                printf("    %-13s %s%s%s%s\n", f->key, f->label,
                       f->unit[0] ? " (" : "", f->unit, f->unit[0] ? ")" : "");
            }
            printf("\nFields marked in the list as \"ext\" come only from the"
                   " extended-beacon blob.\n");
            return 0;
        } else {
            fprintf(stderr, "telemetry_browser: unknown option '%s'"
                            " (try --help)\n", argv[i]);
            return 1;
        }
    }

    char db_default[1024];
    const char *db_path = db_arg;
    if (db_path == NULL) {
        if (packet_db_default_path(db_default, sizeof db_default) != 0) {
            fprintf(stderr, "telemetry_browser: no DB path "
                            "(set $SSO_PACKET_DB or pass --db=)\n");
            return 1;
        }
        db_path = db_default;
    }

    // What to open with: the operator's pick, or a few fields that say
    // most about the satellite's health in one screen.
    char fbuf[512];
    snprintf(fbuf, sizeof fbuf, "%s",
             fields_arg != NULL ? fields_arg : "batt_v,pcu_in,obc_t");
    g_npanel = 0;
    char *save_p = NULL;
    for (char *pt = strtok_r(fbuf, ",", &save_p); pt != NULL;
         pt = strtok_r(NULL, ",", &save_p)) {
        if (g_npanel == MAX_PANELS) {
            fprintf(stderr, "telemetry_browser: at most %d panels\n", MAX_PANELS);
            return 1;
        }
        panel_t *p = &g_panel[g_npanel++];
        char *save_f = NULL;
        for (char *tok = strtok_r(pt, "+", &save_f); tok != NULL;
             tok = strtok_r(NULL, "+", &save_f)) {
            const bs_field_t *f = beacon_series_find(tok);
            if (f == NULL) {
                fprintf(stderr, "telemetry_browser: no field '%s'"
                                " (--help lists them)\n", tok);
                return 1;
            }
            if (!panel_add(p, (int) (f - BEACON_SERIES_FIELDS))) {
                fprintf(stderr, "telemetry_browser: %s: %s\n", tok, g_status);
                return 1;
            }
        }
    }
    if (g_npanel == 0) g_npanel = 1;

    // The last session's view, over those defaults.
    saved_view_t sv;
    load_state(fields_arg != NULL, &sv);

    fprintf(stderr, "telemetry_browser: reading beacons from %s ...\n", db_path);
    if (load_samples(db_path) < 0) return 1;
    if (g_n == 0) {
        fprintf(stderr, "telemetry_browser: no beacons in the database.\n");
        return 1;
    }
    fprintf(stderr, "telemetry_browser: %d beacons (%d basic, %d extended, %d"
                    " extended history) over %d passes.\n",
            g_n, g_nb, g_nx, g_nh, g_npass);

    // Open on the last session's window, or failing that on the last
    // pass: the freshest telemetry is what an operator coming off a pass
    // wants to see, and the whole record is one key away.
    if (!restore_window(&sv)) view_pass(g_npass - 1);

    SetTraceLogLevel(LOG_NONE);
    // HIGHDPI draws at the screen's own resolution on a Retina display, where
    // without it the window is drawn at half that and stretched, and every
    // edge of the text with it. Positions and sizes stay in window points.
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_HIGHDPI);
    InitWindow(sv.width > 0 ? sv.width : 1280, sv.height > 0 ? sv.height : 800,
               "telemetry_browser");
    // A size saved on a bigger screen still has to fit this one.
    {
        const int mon = GetCurrentMonitor();
        const int mw = GetMonitorWidth(mon), mh = GetMonitorHeight(mon);
        if (mw > 0 && mh > 0 && (GetScreenWidth() > mw || GetScreenHeight() > mh))
            SetWindowSize(GetScreenWidth() > mw ? mw : GetScreenWidth(),
                          GetScreenHeight() > mh ? mh : GetScreenHeight());
    }
    SetTargetFPS(60);
    g_font_loaded = load_ui_font();

    float rep_up = 0, rep_down = 0, rep_left = 0, rep_right = 0;
    int   slider_drag = 0;
    // A press that began on the plots keeps control until the button is
    // let go: drag is DRAG_ZOOM or DRAG_MEASURE from the press on, and
    // drag_moved once it has gone far enough to be a drag. press_ms is
    // the moment it landed on. Each drag zoom pushes the window it left
    // onto zoom_stack, for a right click to put back.
    int    drag = DRAG_NONE, drag_moved = 0;
    float  press_x = 0.0f;
    double press_ms = 0.0;
    struct { double t0, t1; } zoom_stack[ZOOM_STACK];
    int    zoom_depth = 0;

    while (!WindowShouldClose()) {
        check_font_scale();
        const int sw = GetScreenWidth(), sh = GetScreenHeight();
        const int plot_x = LEFT_W + 10;
        const int plot_w = sw - plot_x - 12;
        const int plot_top = 62;
        const int plot_bot = sh - FOOTER_H - 20;   // room for the time axis
        const int plot_h = plot_bot - plot_top;
        // Where time runs, inside every panel's axis margins.
        const int data_x = plot_x + PAD_L;
        const int data_w = plot_w - PAD_L - PAD_R;

        // The panel-count slider, top right above the panels.
        const int sl_w = 160, sl_x = plot_x + plot_w - sl_w - 10, sl_y = 16;

        // ---- input ----
        const Vector2 m = GetMousePosition();
        const int over_plots = m.x >= plot_x && m.x < plot_x + plot_w
                            && m.y >= plot_top && m.y < plot_bot;
        const int over_list = m.x < LEFT_W;
        const int cursor_before = g_cursor;

        if (key_repeat(KEY_DOWN, &rep_down)
            && g_cursor < (int) BEACON_SERIES_FIELD_N - 1) g_cursor++;
        if (key_repeat(KEY_UP, &rep_up) && g_cursor > 0) g_cursor--;
        if (!g_follow && (IsKeyPressed(KEY_SPACE) || IsKeyPressed(KEY_ENTER)))
            panel_toggle(&g_panel[g_focus], g_cursor);
        if (IsKeyPressed(KEY_F)) {
            g_follow = !g_follow;
            if (g_follow) follow_cursor();
        }
        if (IsKeyPressed(KEY_N)) g_panel[g_focus].n = 0;
        if (IsKeyPressed(KEY_A) && !g_follow) {
            // Every field of the group the cursor is in, into the
            // focused panel, as far as its axes and room allow.
            const bs_group_t grp = BEACON_SERIES_FIELDS[g_cursor].group;
            int left_out = 0;
            for (size_t k = 0; k < BEACON_SERIES_FIELD_N; k++)
                if (BEACON_SERIES_FIELDS[k].group == grp
                    && !panel_add(&g_panel[g_focus], (int) k)) left_out++;
            if (left_out) {
                char msg[120];
                snprintf(msg, sizeof msg, "%d of the group left out: no axis"
                         " or no room for them in this panel", left_out);
                set_status(5.0f, msg);
            }
        }

        // The number of panels: the slider, or - and =.
        if (IsKeyPressed(KEY_MINUS) && g_npanel > 1) g_npanel--;
        if (IsKeyPressed(KEY_EQUAL) && g_npanel < MAX_PANELS) g_npanel++;
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)
            && m.x >= sl_x - 8 && m.x <= sl_x + sl_w + 8
            && m.y >= sl_y - 8 && m.y <= sl_y + 12) slider_drag = 1;
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) slider_drag = 0;
        if (slider_drag) {
            const float fr = (m.x - (float) sl_x) / (float) sl_w;
            int n = 1 + (int) lroundf(fr * (float) (MAX_PANELS - 1));
            if (n < 1) n = 1;
            if (n > MAX_PANELS) n = MAX_PANELS;
            g_npanel = n;
        }
        if (g_focus >= g_npanel) g_focus = g_npanel - 1;

        // Panning and zooming in time.
        const double span = g_t1 - g_t0;
        if (key_repeat(KEY_LEFT, &rep_left))  { g_t0 -= span * 0.1; g_t1 -= span * 0.1; }
        if (key_repeat(KEY_RIGHT, &rep_right)) { g_t0 += span * 0.1; g_t1 += span * 0.1; }
        if (IsKeyPressed(KEY_LEFT_BRACKET))  view_pass(current_pass() - 1);
        if (IsKeyPressed(KEY_RIGHT_BRACKET)) view_pass(current_pass() + 1);
        if (IsKeyPressed(KEY_G)) view_all();

        if (over_plots) {
            // A click gives the panel under it the focus: the one the
            // list adds to and takes from.
            // A press also starts a drag: across the plots to zoom, with
            // shift held to measure.
            if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                for (int i = 0; i < g_npanel; i++) {
                    int py, ph;
                    panel_rect(i, g_npanel, plot_top, plot_h, &py, &ph);
                    if (m.y >= py && m.y < py + ph) g_focus = i;
                }
                drag = (IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT))
                     ? DRAG_MEASURE : DRAG_ZOOM;
                drag_moved = 0;
                press_x = m.x;
                press_ms = time_at_x(m.x, data_x, data_w);
            }
            // A right click backs out of the last drag zoom, and once
            // there are none left puts the whole record in view.
            if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
                if (zoom_depth > 0) {
                    zoom_depth--;
                    g_t0 = zoom_stack[zoom_depth].t0;
                    g_t1 = zoom_stack[zoom_depth].t1;
                } else {
                    view_all();
                }
            }
            // A sideways swipe on a trackpad pans, the content following
            // the fingers; the wheel, or an up-and-down swipe, zooms.
            // Whichever way a swipe mostly went is the only one taken, so
            // panning does not zoom as well.
            const Vector2 wv = GetMouseWheelMoveV();
            const float wheel = fabsf(wv.x) > fabsf(wv.y) ? 0.0f : wv.y;
            if (fabsf(wv.x) > fabsf(wv.y)) {
                const double d = (double) wv.x * 0.03 * span;
                g_t0 -= d;
                g_t1 -= d;
            }
            if (wheel != 0.0f) {
                // Zoom about the pointer, so the moment under it stays
                // under it.
                const double frac = (double) (m.x - data_x) / (double) data_w;
                const double at = g_t0 + span * frac;
                const double k = exp(-0.18 * (double) wheel);
                double ns = span * k;
                if (ns < MIN_SPAN_MS) ns = MIN_SPAN_MS;
                g_t0 = at - ns * frac;
                g_t1 = g_t0 + ns;
            }
        }
        if (drag != DRAG_NONE) {
            if (fabsf(m.x - press_x) >= (float) DRAG_MIN_PX) drag_moved = 1;
            if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                if (drag == DRAG_ZOOM && drag_moved) {
                    double a = press_ms, b = time_at_x(m.x, data_x, data_w);
                    if (a > b) { const double t = a; a = b; b = t; }
                    if (b - a < MIN_SPAN_MS) {
                        const double c = 0.5 * (a + b);
                        a = c - 0.5 * MIN_SPAN_MS;
                        b = c + 0.5 * MIN_SPAN_MS;
                    }
                    if (zoom_depth == ZOOM_STACK) {
                        memmove(zoom_stack, zoom_stack + 1,
                                (ZOOM_STACK - 1) * sizeof zoom_stack[0]);
                        zoom_depth--;
                    }
                    zoom_stack[zoom_depth].t0 = g_t0;
                    zoom_stack[zoom_depth].t1 = g_t1;
                    zoom_depth++;
                    g_t0 = a;
                    g_t1 = b;
                }
                drag = DRAG_NONE;
            }
        }
        if (over_list) g_list_scroll -= GetMouseWheelMove() * 3.0f * ROW_H;
        if (over_list && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)
            && m.y >= plot_top) {
            const int row = (int) ((m.y - plot_top + g_list_scroll) / ROW_H);
            // The rows carry group headings between them, so the hit
            // test walks the same layout the drawing does.
            int yy = 0;
            bs_group_t last = (bs_group_t) -1;
            for (size_t k = 0; k < BEACON_SERIES_FIELD_N; k++) {
                if (BEACON_SERIES_FIELDS[k].group != last) {
                    last = BEACON_SERIES_FIELDS[k].group;
                    yy++;
                }
                if (yy == row) {
                    g_cursor = (int) k;
                    if (!g_follow) panel_toggle(&g_panel[g_focus], (int) k);
                    break;
                }
                yy++;
            }
        }
        if (g_follow && g_cursor != cursor_before) follow_cursor();

        if (IsKeyPressed(KEY_E)) {
            // Every field on screen, once each, in panel order.
            int cols[MAX_PANELS * MAX_PER_PANEL];
            int ncol = 0;
            for (int i = 0; i < g_npanel; i++)
                for (int j = 0; j < g_panel[i].n; j++) {
                    int dup = 0;
                    for (int c = 0; c < ncol; c++)
                        if (cols[c] == g_panel[i].field[j]) dup = 1;
                    if (!dup) cols[ncol++] = g_panel[i].field[j];
                }
            char msg[160];
            if (ncol == 0) {
                snprintf(msg, sizeof msg, "nothing to write: pick a field first");
            } else {
                const int rows = export_csv("telemetry.csv", cols, ncol);
                if (rows < 0)
                    snprintf(msg, sizeof msg, "could not write telemetry.csv");
                else
                    snprintf(msg, sizeof msg,
                             "wrote telemetry.csv: %d beacons, %d field%s",
                             rows, ncol, ncol == 1 ? "" : "s");
            }
            set_status(6.0f, msg);
        }
        if (IsKeyPressed(KEY_F5)) {
            const double save0 = g_t0, save1 = g_t1;
            const int got = load_samples(db_path);
            char msg[160];
            if (got > 0) {
                g_t0 = save0; g_t1 = save1;
                snprintf(msg, sizeof msg,
                         "reloaded: %d beacons (%d basic, %d extended, %d history)",
                         g_n, g_nb, g_nx, g_nh);
            } else {
                snprintf(msg, sizeof msg, "reload found no beacons");
            }
            set_status(6.0f, msg);
        }
        if (IsKeyPressed(KEY_Q)) break;
        if (g_status_left > 0.0f) g_status_left -= GetFrameTime();

        // Hold the window inside the record, with a screen's worth of
        // slack either side so the ends are reachable.
        if (g_n > 1) {
            const double slack = (g_t1 - g_t0);
            const double lo = g_s[0].ts_ms - slack;
            const double hi = g_s[g_n - 1].ts_ms + slack;
            if (g_t0 < lo) { const double d = lo - g_t0; g_t0 += d; g_t1 += d; }
            if (g_t1 > hi) { const double d = g_t1 - hi; g_t0 -= d; g_t1 -= d; }
        }

        // ---- draw ----
        BeginDrawing();
        ClearBackground((Color){ 18, 18, 22, 255 });

        // The field list. Its markers are the focused panel's: a filled
        // square in the series' colour for a field in it, a hollow one
        // for a field in some other panel on screen.
        const panel_t *fp = &g_panel[g_focus];
        DrawRectangle(0, 0, LEFT_W, sh, (Color){ 28, 28, 34, 255 });
        draw_text("Telemetry fields", 12, 10, 18, RAYWHITE);
        if (g_follow)
            draw_text("follow", LEFT_W - 56, 14, 12, (Color){ 255, 190, 90, 255 });

        BeginScissorMode(0, plot_top - 4, LEFT_W, sh - FOOTER_H - plot_top + 4);
        {
            int y = plot_top - (int) g_list_scroll;
            bs_group_t last = (bs_group_t) -1;
            for (size_t k = 0; k < BEACON_SERIES_FIELD_N; k++) {
                const bs_field_t *f = &BEACON_SERIES_FIELDS[k];
                if (f->group != last) {
                    last = f->group;
                    draw_text(beacon_series_group_name(f->group), 10, y + 3, 12,
                              (Color){ 120, 150, 190, 255 });
                    y += ROW_H;
                }
                const int slot = panel_slot(fp, (int) k);
                int elsewhere = 0;
                for (int i = 0; i < g_npanel; i++)
                    if (i != g_focus && panel_slot(&g_panel[i], (int) k) >= 0)
                        elsewhere = 1;
                if ((int) k == g_cursor)
                    DrawRectangle(0, y, LEFT_W, ROW_H,
                                  g_follow ? (Color){ 110, 76, 30, 255 }
                                           : (Color){ 44, 70, 110, 255 });
                if (slot >= 0)
                    DrawRectangle(8, y + 5, 8, 8, SERIES_C[slot % SERIES_NC]);
                else
                    DrawRectangleLines(8, y + 5, 8, 8,
                                       elsewhere ? (Color){ 170, 170, 185, 255 }
                                                 : (Color){ 70, 70, 80, 255 });
                draw_text(f->key, 24, y + 3, 12,
                          slot >= 0 ? RAYWHITE : (Color){ 170, 170, 180, 255 });
                if (f->ext_only)
                    draw_text(f->ext_only == 2 ? "v5" : "ext", LEFT_W - 30, y + 4, 10,
                              (Color){ 120, 160, 200, 255 });
                y += ROW_H;
            }
            const float max_scroll = (float) y + g_list_scroll
                                   - (float) (sh - FOOTER_H);
            if (g_list_scroll > max_scroll) g_list_scroll = max_scroll;
            if (g_list_scroll < 0.0f) g_list_scroll = 0.0f;
        }
        EndScissorMode();

        // What the cursor row is, spelled out under the list heading --
        // the list itself only has room for the key.
        {
            const bs_field_t *f = &BEACON_SERIES_FIELDS[g_cursor];
            char d[120];
            snprintf(d, sizeof d, "%s%s%s%s", f->label,
                     f->unit[0] ? "  (" : "", f->unit, f->unit[0] ? ")" : "");
            draw_text(d, 12, 32, 12, (Color){ 150, 150, 160, 255 });
        }

        // The slider: one stop per panel count.
        {
            draw_text("panels", sl_x - 58, sl_y - 5, 12, GRAY);
            DrawRectangle(sl_x, sl_y, sl_w, 3, (Color){ 70, 70, 80, 255 });
            for (int n = 1; n <= MAX_PANELS; n++) {
                const int tx = sl_x + sl_w * (n - 1) / (MAX_PANELS - 1);
                DrawRectangle(tx - 1, sl_y - 3, 2, 9, (Color){ 90, 90, 100, 255 });
            }
            const int kx = sl_x + sl_w * (g_npanel - 1) / (MAX_PANELS - 1);
            DrawCircle(kx, sl_y + 1, 7.0f, (Color){ 120, 200, 255, 255 });
            char nlab[8];
            snprintf(nlab, sizeof nlab, "%d", g_npanel);
            draw_text(nlab, sl_x + sl_w + 12, sl_y - 5, 12, RAYWHITE);
        }

        // The plots.
        const int have_cursor = over_plots && m.x >= data_x && m.x < data_x + data_w;
        const double cursor_ms = g_t0 + (g_t1 - g_t0)
                               * (double) (m.x - data_x) / (double) data_w;
        for (int i = 0; i < g_npanel; i++) {
            int py, ph;
            panel_rect(i, g_npanel, plot_top, plot_h, &py, &ph);
            draw_panel(&g_panel[i], plot_x, py, plot_w, ph, have_cursor, cursor_ms);
        }
        // The stretch a drag has marked out, down every panel: blue for
        // one to zoom to, amber for one being measured.
        const int marking = drag != DRAG_NONE && drag_moved;
        const double mark_ms = time_at_x(m.x, data_x, data_w);
        if (marking) {
            float xa = x_at_time(press_ms, data_x, data_w);
            float xb = x_at_time(mark_ms, data_x, data_w);
            if (xa > xb) { const float t = xa; xa = xb; xb = t; }
            if (xa < (float) data_x) xa = (float) data_x;
            if (xb > (float) (data_x + data_w)) xb = (float) (data_x + data_w);
            const Color c = drag == DRAG_ZOOM ? (Color){ 120, 200, 255, 255 }
                                              : (Color){ 255, 190, 90, 255 };
            DrawRectangle((int) xa, plot_top, (int) (xb - xa) + 1, plot_bot - plot_top,
                          Fade(c, 0.15f));
            DrawLine((int) xa, plot_top, (int) xa, plot_bot, Fade(c, 0.7f));
            DrawLine((int) xb, plot_top, (int) xb, plot_bot, Fade(c, 0.7f));
        }
        // The cursor, drawn over every panel at once so values at the
        // same moment line up down the screen.
        if (have_cursor)
            DrawLine((int) m.x, plot_top, (int) m.x, plot_bot,
                     (Color){ 255, 255, 255, 60 });

        // The time axis under the panels: a handful of labelled ticks.
        {
            const int ticks = data_w / 130;
            for (int i = 0; i <= ticks; i++) {
                const double t = g_t0 + (g_t1 - g_t0) * (double) i / (double) (ticks ? ticks : 1);
                const int tx = data_x + data_w * i / (ticks ? ticks : 1);
                DrawLine(tx, plot_bot, tx, plot_bot + 4, (Color){ 90, 90, 100, 255 });
                char lab[32];
                fmt_utc_short(t, lab, sizeof lab);
                draw_text(lab, tx - text_width(lab, 11) / 2, plot_bot + 5, 11, GRAY);
            }
            // How wide the window is, since two dates a minute apart and
            // two a month apart look much the same on the axis.
            char wspan[64];
            fmt_span(g_t1 - g_t0, wspan, sizeof wspan);
            draw_text(wspan, plot_x + plot_w - text_width(wspan, 11), plot_top - 15,
                      11, GRAY);
        }

        // The window, in words, above the panels; and the moment under
        // the pointer while it is over them.
        {
            char a[32], b[32], line[200];
            fmt_utc(g_t0, a, sizeof a);
            fmt_utc(g_t1, b, sizeof b);
            if (marking && drag == DRAG_MEASURE) {
                // A measure reads out its two ends and the time between.
                const double lo = press_ms < mark_ms ? press_ms : mark_ms;
                const double hi = press_ms < mark_ms ? mark_ms : press_ms;
                char ma[32], mb[32], ms[64];
                fmt_utc(lo, ma, sizeof ma);
                fmt_utc(hi, mb, sizeof mb);
                fmt_span(hi - lo, ms, sizeof ms);
                snprintf(line, sizeof line, "measuring %sZ  ..  %sZ        %s",
                         ma, mb, ms);
            } else if (have_cursor) {
                char cur[32];
                fmt_utc(cursor_ms, cur, sizeof cur);
                snprintf(line, sizeof line, "%sZ  ..  %sZ        cursor %sZ",
                         a, b, cur);
            } else {
                snprintf(line, sizeof line, "%sZ  ..  %sZ", a, b);
            }
            draw_text(line, plot_x, plot_top - 16, 12,
                      (Color){ 200, 200, 210, 255 });
        }

        // The footer: the keys, and whatever the last action had to say.
        DrawRectangle(0, sh - FOOTER_H, sw, FOOTER_H, (Color){ 24, 24, 30, 255 });
        if (g_status_left > 0.0f && g_status[0] != '\0') {
            draw_text(g_status, 12, sh - FOOTER_H + 7, 12,
                      (Color){ 255, 210, 130, 255 });
        } else {
            draw_text("click panel focus   up/down field   space add/remove   "
                      "f follow   a group   n clear   - = panels   "
                      "drag zoom   right-click out   shift-drag measure   "
                      "[ ] pass   g all   e csv   "
                      "F5 reload   q quit",
                      12, sh - FOOTER_H + 7, 12, (Color){ 140, 140, 150, 255 });
        }

        EndDrawing();
    }

    if (save_state(GetScreenWidth(), GetScreenHeight()) != 0)
        fprintf(stderr, "telemetry_browser: could not save the view to ~/%s\n",
                STATE_RELPATH);
    unload_size_fonts();
    CloseWindow();
    free_samples();
    return 0;
}

#endif
