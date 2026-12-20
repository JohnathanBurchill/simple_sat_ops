/*

    Simple Satellite Operations  utils/packet_browser.c

    Curses TUI over the packet DB written by the live and offline AX100
    receivers. Reads only — never writes — so it's safe to run alongside
    a receiver that's filling the same DB. Polls the DB at ~1 Hz so live
    decodes appear in the list without the operator hitting reload.

    Layout:

      ┌── filter status (top reverse-video bar) ───────────────────────┐
      ├── scrolling packet list (one line per packet) ─────────────────┤
      │                                                                │
      ├── separator                                                    │
      ├── detail panel (firmware-interpreted body for the selection) ──┤
      │                                                                │
      └── key hints (bottom reverse-video bar) ────────────────────────┘

    Keys:
      q | Q | Esc      quit (in the command group, step back to the list)
      ↑ / ↓            move selection by one row
      PgUp / PgDn      move by a page (list height)
      Home / End       jump to top / bottom
      Enter            on a tcmd_response, open the command group (all
                       packets sharing that command's ts_sent, plus the
                       same-run log/bulk_file packets that follow); Esc /
                       Left / Backspace step back
      r                reload now (auto-poll happens every ~1 s anyway)
      t / T            cycle type filter: all → beacon → tcmd_response →
                       log → bulk_file → all (T cycles the other way)
      o                cycle origin filter: all → cts_ground → satnogs → all
      e                toggle hiding erroneous decodes (RS-uncorrectable,
                       HMAC mismatch, or CRC failure) from the list
      v                cycle the detail-pane payload view: hex → ascii →
                       base64 (a bulk_file's ascii/base64 show the file
                       data after the 5-byte type+offset header)
      /                start a search; Enter applies, Esc cancels,
                       Backspace edits. Substring-matches the firmware-
                       interpreted text and also matches the capture's
                       SatNOGS observation id, so a number finds both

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

#include "argparse.h"
#include "beacon_cts1.h"
#include "browser_timefmt.h"
#include "cam_jpeg.h"
#include "packet_db.h"
#include "sso_paths.h"
#include "tcmd_response.h"
#include "ui_textfield.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <inttypes.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#if !defined(WITH_SQLITE3)
int main(int argc, char **argv)
{
    (void)argc; (void)argv;
    fprintf(stderr,
            "packet_browser: built without sqlite3 support. Install\n"
            "libsqlite3-dev (or `brew install sqlite`) and rebuild.\n");
    return 1;
}
#elif !defined(PACKET_BROWSER_HAVE_NCURSES)
int main(int argc, char **argv)
{
    (void)argc; (void)argv;
    fprintf(stderr,
            "packet_browser: built without ncurses. Install\n"
            "libncurses-dev and rebuild.\n");
    return 1;
}
#else

#include <ncurses.h>
#include <sqlite3.h>

// The mouse wheel reaches ncurses as button 4 (up) and button 5 (down),
// but button 5 only exists in mouse version 2. macOS's own ncurses is
// version 1: it reports wheel-up and cannot report wheel-down at all, so
// there the wheel is left off rather than scrolling one way only. Clicks
// work on both.
#ifdef BUTTON5_PRESSED
#define WHEEL_UP   BUTTON4_PRESSED
#define WHEEL_DOWN BUTTON5_PRESSED
#else
#define WHEEL_UP   0
#define WHEEL_DOWN 0
#endif
#define WHEEL_LINES 3

// The main list holds a window of up to MAX_ROWS packets out of all the
// ones that pass the filters, newest first. When the selection comes
// within WINDOW_EDGE rows of either end of the window, and there are more
// packets past that end, the window moves WINDOW_SLIDE rows that way, so
// scrolling reaches every packet in the database while only one window
// is held in memory. The command-group sub-view keeps the plain cap.
#define MAX_ROWS     1000
#define WINDOW_SLIDE 500
#define WINDOW_EDGE  100

typedef struct {
    sqlite3_int64 id;
    char ts[40];
    char tool[20];
    char type_name[20];
    char satellite[12];
    char origin[16];
    char run[24];
    int  packet_type;
    int  csp_src, csp_dst, csp_dport, csp_sport, csp_prio, csp_flags;
    int  golay_errs, rs_errs, hmac_ok, crc_status;
    int  has_offset;
    double audio_offset_s;
    // Observer-frame geometry at the moment of reception. Any of these
    // can be NULL in the DB (e.g. when the decoder didn't have a TLE
    // bound for the run), so has_geom records whether at least one
    // value was non-NULL — that gates the detail panel line.
    int    has_geom;
    int    geom_az_valid, geom_el_valid;
    int    geom_range_valid, geom_range_rate_valid, geom_doppler_valid;
    double geom_az_deg, geom_el_deg;
    double geom_range_km, geom_range_rate_km_s, geom_doppler_hz;
    char   session_dir[256];
    char summary[3072];
    int      payload_len;   // full payload length
    uint8_t *payload;       // full payload, malloc'd per row (freed on reload/exit)
} row_t;

// Type cycle: NULL means "all", otherwise filter on packet_type_name.
// "beacon_ext" is the odd one out -- see BEACON_EXT_PREDICATE below.
static const char *const TYPE_CYCLE[] = {
    NULL, "beacon", "beacon_ext", "tcmd_response", "log", "bulk_file", "gnss_ring"
};
static const int TYPE_CYCLE_N = sizeof TYPE_CYCLE / sizeof TYPE_CYCLE[0];

// Origin cycle: NULL = all, otherwise filter on capture_origin.
// Mirrors the V4 schema's capture_origin column values; new origins
// (e.g. another partner ground station) get added here.
static const char *const ORIGIN_CYCLE[] = {
    NULL, "cts_ground", "satnogs"
};
static const int ORIGIN_CYCLE_N = sizeof ORIGIN_CYCLE / sizeof ORIGIN_CYCLE[0];

// Two backing stores: the main packet list and the command-group
// sub-view (Enter on a tcmd_response). `rows` points at whichever is
// active, so every render/scroll path that uses rows[]/n_rows/sel/top
// works unchanged for both views. The inactive store keeps its rows and
// payloads alive so returning from the sub-view is instant.
static row_t   main_rows[MAX_ROWS];
static row_t   group_rows[MAX_ROWS];
static row_t  *rows = main_rows;
static int     n_rows = 0;
static int     sel    = 0;
static int     top    = 0;

// Where the main list's window starts. Unanchored, it starts at the
// newest packet that passes the filters, so the 1 Hz poll shows new
// arrivals at the top. Anchored, it starts at the packet whose key is
// (win_ts, win_id) and runs older from there. win_off is how many
// filtered packets are newer than the window, so rows can be numbered
// from the newest; win_more_older says whether any lie past its far end.
static int           win_anchored   = 0;
static char          win_ts[40]     = "";
static sqlite3_int64 win_id         = 0;
static int           win_off        = 0;
static int           win_more_older = 0;

// Command-group sub-view state. `in_group` is 1 while it's up; the main
// view's scroll position is parked in main_* and restored on return.
// group_confirmed_n is how many leading group rows are the ts_sent-exact
// tcmd_response matches (the rest are the same-run/time heuristic set).
static int     in_group = 0;
static int     group_n = 0;
static int     group_confirmed_n = 0;
static int     main_n = 0, main_sel = 0, main_top = 0;
// Big enough to hold the ~512-char resolved command text plus the
// ts_sent / count framing without format-truncation.
static char    group_header[768] = "";
// The 8 raw ts_sent bytes of the command the sub-view is built around,
// kept so a reload (`r`) can rebuild the same group.
static uint8_t group_key[8];
static char    group_run[24] = "";
static char    group_anchor_ts[40] = "";
static int     type_idx = 0;
static int     origin_idx = 0;
static char    like_text[128] = "";
// Hide rows whose decode had trouble — the same test as row_has_error()
// and the "!" list marker: RS-uncorrectable, HMAC mismatch, or CRC
// failure. 0 = show every detected frame (default; this is a forensic
// tool, so bad decodes stay visible), 1 = filter them out of the list.
// Toggled with `e`; applies to the main list only, like type/origin.
static int     hide_errors = 0;
// Display mode: 0 = UTC (storage form, ISO-8601 Z), 1 = local time
// (parsed back to time_t and re-formatted with tzname). Filtering and
// sorting still happens server-side against the UTC strings; only the
// rendered cells change. Toggle with `L`.
static int     show_local_time = 0;

// Payload view mode in the detail pane, cycled by `v`. Hex is the raw
// view (whole payload, every packet type). Ascii and base64 are content
// views: for a bulk_file they interpret the file data (the bytes after
// the 5-byte type+offset header) so a downloaded text file reads as
// text or copies out as base64; for any other type they cover the whole
// payload. Defaults to ascii (`v` cycles ascii -> base64 -> hex).
enum { PV_HEX = 0, PV_ASCII, PV_BASE64 };
static int         payload_view = PV_ASCII;
static const char *PV_NAME[] = { "hex", "ascii", "base64" };

// ----- Reconstruction sub-view -------------------------------------------
// Enter on a bulk_file reassembles the whole download (chunks placed by
// file_offset); Enter on a tcmd_response fragment reassembles the full
// response (fragments placed by response_seq_num). The result shows with
// the same hex/ascii/base64 toggle (`v`); any byte no packet supplied is
// '?'. It's an overlay — the underlying list/group view and its scroll are
// left untouched, so leaving returns exactly where you were. `e` exports
// the reconstructed bytes to disk via a small vim-modal filename prompt. When
// the reassembled bulk_file is a boom-camera image (it starts with
// "START_CAM:"), `c` decodes the JPEG it carries and saves it.
enum { RECON_BULK = 0, RECON_TCMD };
#define RECON_MAX_BYTES (16 * 1024 * 1024)
static int      in_recon = 0;
static int      recon_kind = RECON_BULK;
static uint8_t *recon_buf = NULL;       // reassembled bytes; gaps pre-set '?'
static uint8_t *recon_present = NULL;   // 1 where a packet supplied the byte
static long     recon_len = 0;
static long     recon_scroll = 0;       // index of the first byte shown
static long     recon_gap_bytes = 0;
static int      recon_chunks = 0;       // packets reassembled
static char     recon_title[200] = "";  // shown in the view's top bar
static char     recon_name[256] = "";   // auto filename offered by `e`
static char     recon_status[200] = ""; // export result, shown in the footer
static int      recon_is_cam = 0;       // reassembled bulk_file is a START_CAM image
static char     recon_cam_name[256] = ""; // auto JPEG filename offered by `c`

static int     g_have_color = 0;
// draw_detail adds a "station: ..." line for satnogs rows, pulling the
// station name and lat/lng/alt out of the obs's meta.json on demand. A
// one-entry cache keyed by session_dir keeps the fopen/parse off the
// hot path when the operator dwells on a row.
static char    g_station_cache_dir[256] = "";
static int     g_station_cache_ok = 0;
static char    g_station_cache_name[64] = "";
static int     g_station_cache_id = 0;
static double  g_station_cache_lat = 0.0;
static double  g_station_cache_lng = 0.0;
static double  g_station_cache_alt = 0.0;
enum {
    PAIR_BAR    = 1,
    PAIR_BEACON,
    PAIR_BEACON_EXT,
    PAIR_TCMD,
    PAIR_LOG,
    PAIR_BULK,
    PAIR_ERROR,
    PAIR_SEL,
    PAIR_SEL_ERR,
    PAIR_SEL_BEACON,
    PAIR_SEL_BEACON_EXT,
    PAIR_SEL_TCMD,
    PAIR_SEL_LOG,
    PAIR_SEL_BULK,
    PAIR_DIM,
};

static int starts_with(const char *s, const char *prefix)
{
    return strncmp(s, prefix, strlen(prefix)) == 0;
}

// For a satnogs capture the observation id is the last path component of
// session_dir — satnogs_pull lays out <archive>/<obs-id>/satnogs_<obs-id>_*.
// Returns "" when session_dir is empty.
static const char *satnogs_obs_id(const char *session_dir)
{
    if (session_dir == NULL || session_dir[0] == '\0') return "";
    const char *slash = strrchr(session_dir, '/');
    return slash ? slash + 1 : session_dir;
}

// Minimal JSON helpers — good enough for the flat top-level fields
// of a SatNOGS observation detail JSON (station_lat, station_lng,
// station_alt, station_name, ground_station). Naive strstr matching
// works here because the keys aren't substrings of each other and the
// JSON has no nested object that re-uses the same key names.
static int json_extract_number(const char *json, const char *key,
                               double *out)
{
    char needle[64];
    int n = snprintf(needle, sizeof needle, "\"%s\"", key);
    if (n < 0 || (size_t)n >= sizeof needle) return -1;
    const char *p = strstr(json, needle);
    if (p == NULL) return -1;
    p += n;
    while (*p == ' ' || *p == ':' || *p == '\t'
        || *p == '\n' || *p == '\r') p++;
    if (*p == '\0') return -1;
    char *endp = NULL;
    double v = strtod(p, &endp);
    if (endp == p) return -1;
    *out = v;
    return 0;
}

static int json_extract_string(const char *json, const char *key,
                               char *out, size_t cap)
{
    char needle[64];
    int n = snprintf(needle, sizeof needle, "\"%s\"", key);
    if (n < 0 || (size_t)n >= sizeof needle) return -1;
    const char *p = strstr(json, needle);
    if (p == NULL) return -1;
    p += n;
    while (*p == ' ' || *p == ':' || *p == '\t'
        || *p == '\n' || *p == '\r') p++;
    if (*p != '"') return -1;
    p++;
    size_t i = 0;
    while (*p != '\0' && *p != '"' && i + 1 < cap) {
        if (*p == '\\' && *(p + 1) != '\0') p++;
        out[i++] = *p++;
    }
    out[i] = '\0';
    return 0;
}

// Refresh g_station_cache_* for `session_dir` if it's not already
// the cached entry. Returns 1 if the cache is populated and valid,
// 0 otherwise (no meta.json, unparseable, or missing fields).
static int station_cache_for(const char *session_dir)
{
    if (session_dir == NULL || session_dir[0] == '\0') return 0;
    if (strcmp(g_station_cache_dir, session_dir) == 0) {
        return g_station_cache_ok;
    }
    snprintf(g_station_cache_dir, sizeof g_station_cache_dir,
             "%s", session_dir);
    g_station_cache_ok = 0;

    // Find the obs id from the session dir tail and assemble the
    // meta.json filename satnogs_pull writes.
    const char *base = strrchr(session_dir, '/');
    base = base ? base + 1 : session_dir;
    if (base[0] == '\0') return 0;

    char meta[512];
    int rc = snprintf(meta, sizeof meta, "%s/satnogs_%s.meta.json",
                      session_dir, base);
    if (rc < 0 || (size_t)rc >= sizeof meta) return 0;

    FILE *f = fopen(meta, "rb");
    if (f == NULL) return 0;
    char buf[16384];
    size_t got = fread(buf, 1, sizeof buf - 1, f);
    fclose(f);
    buf[got] = '\0';

    double lat = 0.0, lng = 0.0, alt = 0.0, sid = 0.0;
    if (json_extract_number(buf, "station_lat", &lat) != 0) return 0;
    if (json_extract_number(buf, "station_lng", &lng) != 0) return 0;
    if (json_extract_number(buf, "station_alt", &alt) != 0) return 0;
    if (json_extract_number(buf, "ground_station", &sid) != 0) sid = 0.0;
    if (json_extract_string(buf, "station_name",
                            g_station_cache_name,
                            sizeof g_station_cache_name) != 0) {
        snprintf(g_station_cache_name,
                 sizeof g_station_cache_name, "?");
    }
    g_station_cache_id  = (int)sid;
    g_station_cache_lat = lat;
    g_station_cache_lng = lng;
    g_station_cache_alt = alt;
    g_station_cache_ok  = 1;
    return 1;
}

static const char *type_filter(void)
{
    return TYPE_CYCLE[type_idx];
}

static const char *origin_filter(void)
{
    return ORIGIN_CYCLE[origin_idx];
}

// Extended beacons that were decoded before the ground station knew
// about them are in the database as type "unknown", because nothing
// recognised a packet type of 0x20 at the time -- and there are tens of
// thousands of them, one every half minute of every pass since the blob
// was first uplinked. Rather than rewrite those rows, the type filter
// picks them out the way beacon_is_extended does: by length, by the
// packet-type byte, and by one of the two magic fields. The offsets are
// 1-based here because that is what SQLite's substr wants, and the
// literals are blobs because a blob never compares equal to a text
// string in SQLite however alike they look.
//
//   198 bytes, or 202 with the CSP CRC32 trailer left on
//   byte 1        = 0x20 or 0x21       (COMMS_PACKET_TYPE_BEACON_EXTENDED,
//                                       _V5PLUS from blob v5)
//   bytes 2..5    = "CTS1"             (satellite_name), or
//   bytes 127,128 = " X" or " S"       (end_message's blob version tag)
//
// fill_row relabels those rows as beacon_ext once they are loaded, so
// everything downstream -- the colour, the type column, the decoded
// text -- sees them as what they are.
#define BEACON_EXT_PREDICATE \
    "(packet_type_name = 'beacon_ext' OR (" \
    "length(payload) IN (198, 202) AND substr(payload, 1, 1) IN (x'20', x'21') AND (" \
    "substr(payload, 2, 4) = x'43545331' OR substr(payload, 127, 2) IN (x'2058', x'2053')" \
    ")))"

// The column list every row query selects, in the order fill_row()
// reads them. Shared by the main filter query and the command-group
// query so both feed the same row_t loader.
#define PACKET_SELECT_COLS \
    "SELECT id, ts_received, satellite, packet_type, packet_type_name, " \
    "csp_src, csp_dst, csp_dport, csp_sport, csp_prio, csp_flags, " \
    "payload, golay_errs, rs_errs, hmac_ok, crc_status, " \
    "source_tool, source_run, audio_offset_s, decoded_summary, " \
    "capture_origin, az_deg, el_deg, range_km, range_rate_km_s, " \
    "doppler_hz_offset, session_dir "

// Free the malloc'd payloads of `n` rows in `arr` and zero the pointers,
// so the array can be reloaded or torn down without leaking.
static void free_rows(row_t *arr, int n)
{
    for (int i = 0; i < n; i++) {
        free(arr[i].payload);
        arr[i].payload = NULL;
        arr[i].payload_len = 0;
    }
}

// Fill *r from the current row of `stmt`, which must have selected
// PACKET_SELECT_COLS. Allocates r->payload (NULL on alloc failure).
// Drop the CSP CRC32 trailer the firmware leaves on the wire from the parsed
// tcmd_response text (defined below, after the packet-geometry macros).
static void trim_tcmd_crc_trailer(row_t *r);

static void fill_row(sqlite3_stmt *stmt, row_t *r)
{
    r->id          = sqlite3_column_int64(stmt, 0);
    const char *ts = (const char *)sqlite3_column_text(stmt, 1);
    const char *sat= (const char *)sqlite3_column_text(stmt, 2);
    r->packet_type = sqlite3_column_int(stmt, 3);
    const char *pn = (const char *)sqlite3_column_text(stmt, 4);
    r->csp_src     = sqlite3_column_int(stmt, 5);
    r->csp_dst     = sqlite3_column_int(stmt, 6);
    r->csp_dport   = sqlite3_column_int(stmt, 7);
    r->csp_sport   = sqlite3_column_int(stmt, 8);
    r->csp_prio    = sqlite3_column_int(stmt, 9);
    r->csp_flags   = sqlite3_column_int(stmt, 10);
    const uint8_t *pl = sqlite3_column_blob(stmt, 11);
    int pln           = sqlite3_column_bytes(stmt, 11);
    r->golay_errs  = sqlite3_column_int(stmt, 12);
    r->rs_errs     = sqlite3_column_int(stmt, 13);
    r->hmac_ok     = sqlite3_column_int(stmt, 14);
    r->crc_status  = sqlite3_column_int(stmt, 15);
    const char *tl = (const char *)sqlite3_column_text(stmt, 16);
    const char *rn = (const char *)sqlite3_column_text(stmt, 17);
    r->has_offset  = sqlite3_column_type(stmt, 18) != SQLITE_NULL;
    r->audio_offset_s = r->has_offset ? sqlite3_column_double(stmt, 18) : 0.0;
    const char *sm = (const char *)sqlite3_column_text(stmt, 19);
    const char *og = (const char *)sqlite3_column_text(stmt, 20);

    r->geom_az_valid         = sqlite3_column_type(stmt, 21) != SQLITE_NULL;
    r->geom_el_valid         = sqlite3_column_type(stmt, 22) != SQLITE_NULL;
    r->geom_range_valid      = sqlite3_column_type(stmt, 23) != SQLITE_NULL;
    r->geom_range_rate_valid = sqlite3_column_type(stmt, 24) != SQLITE_NULL;
    r->geom_doppler_valid    = sqlite3_column_type(stmt, 25) != SQLITE_NULL;
    r->geom_az_deg           = r->geom_az_valid         ? sqlite3_column_double(stmt, 21) : 0.0;
    r->geom_el_deg           = r->geom_el_valid         ? sqlite3_column_double(stmt, 22) : 0.0;
    r->geom_range_km         = r->geom_range_valid      ? sqlite3_column_double(stmt, 23) : 0.0;
    r->geom_range_rate_km_s  = r->geom_range_rate_valid ? sqlite3_column_double(stmt, 24) : 0.0;
    r->geom_doppler_hz       = r->geom_doppler_valid    ? sqlite3_column_double(stmt, 25) : 0.0;
    r->has_geom = r->geom_az_valid || r->geom_el_valid
               || r->geom_range_valid || r->geom_range_rate_valid
               || r->geom_doppler_valid;
    const char *sd = (const char *)sqlite3_column_text(stmt, 26);
    snprintf(r->session_dir, sizeof r->session_dir, "%s", sd ? sd : "");

    snprintf(r->ts,        sizeof r->ts,        "%s", ts ? ts : "");
    snprintf(r->satellite, sizeof r->satellite, "%s", sat ? sat : "");
    snprintf(r->type_name, sizeof r->type_name, "%s", pn ? pn : "");
    snprintf(r->tool,      sizeof r->tool,      "%s", tl ? tl : "");
    snprintf(r->run,       sizeof r->run,       "%s", rn ? rn : "");
    snprintf(r->summary,   sizeof r->summary,   "%s", sm ? sm : "");
    snprintf(r->origin,    sizeof r->origin,    "%s", og ? og : "");

    // Store the FULL payload so the detail view can show all of it.
    r->payload     = NULL;
    r->payload_len = 0;
    if (pln > 0 && pl != NULL) {
        r->payload = (uint8_t *) malloc((size_t)pln);
        if (r->payload != NULL) {
            memcpy(r->payload, pl, (size_t)pln);
            r->payload_len = pln;
        }
    }

    // An extended beacon stored before the ground station could name
    // one: relabel it, and decode it here. The database has its bytes
    // but no decoded text, and re-decoding every old row into the
    // database would mean writing to it -- which this tool deliberately
    // never does. Decoding on the way in costs one pass over 198 bytes
    // per row and gives the reader the same text a freshly received
    // extended beacon carries.
    if (beacon_is_extended(r->payload, (size_t) r->payload_len)) {
        r->packet_type = r->payload[0];
        snprintf(r->type_name, sizeof r->type_name, "beacon_ext");
        if (r->satellite[0] == '\0')
            snprintf(r->satellite, sizeof r->satellite, "CTS1");
        if (r->summary[0] == '\0') {
            FILE *mem = fmemopen(r->summary, sizeof r->summary, "w");
            if (mem != NULL) {
                beacon_ext_print(mem, NULL, r->payload,
                                 (size_t) r->payload_len);
                fflush(mem);
                long pos = ftell(mem);
                if (pos < 0) pos = 0;
                if ((size_t) pos >= sizeof r->summary)
                    pos = (long) sizeof r->summary - 1;
                r->summary[pos] = '\0';
                fclose(mem);
            }
        }
    }

    trim_tcmd_crc_trailer(r);
}

// A main-list query being put together: its SQL, and the text bound to
// its ?1, ?2, ... in order. The search pattern lives here too because a
// bound parameter has to outlive the binding.
typedef struct {
    char        sql[2048];
    int         off;
    const char *param[6];
    int         n_params;
    char        like_pattern[256];
} list_sql_t;

static void sql_add(list_sql_t *q, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(q->sql + q->off, sizeof q->sql - (size_t) q->off, fmt, ap);
    va_end(ap);
    // vsnprintf returns the would-be length, so clamp: a truncated write
    // must not leave off past the end of the buffer for the next append.
    if (n < 0 || q->off + n >= (int) sizeof q->sql)
        q->off = (int) sizeof q->sql - 1;
    else
        q->off += n;
}

// Add a text parameter and return its number, for the ?N that uses it.
static int sql_param(list_sql_t *q, const char *text)
{
    q->param[q->n_params++] = text;
    return q->n_params;
}

// Start a query that selects `cols` from the packets passing the main
// list's filters: the type, the capture origin, hidden errors, and the
// search text.
static void sql_filtered(list_sql_t *q, const char *cols)
{
    sql_add(q, "%s FROM packet WHERE 1=1", cols);
    if (type_filter() != NULL) {
        if (strcmp(type_filter(), "beacon_ext") == 0)
            sql_add(q, " AND " BEACON_EXT_PREDICATE);
        else
            sql_add(q, " AND packet_type_name = ?%d", sql_param(q, type_filter()));
    }
    if (origin_filter() != NULL)
        sql_add(q, " AND capture_origin = ?%d", sql_param(q, origin_filter()));
    if (hide_errors) {
        // Mirror row_has_error(): drop RS-uncorrectable / HMAC-mismatch /
        // CRC-fail rows. These columns are always stored as ints (the
        // -1 "not checked" sentinel included), never NULL, so a plain
        // boolean test is safe — no COALESCE needed.
        sql_add(q, " AND NOT (rs_errs = -2 OR hmac_ok = 0 OR crc_status = 0)");
    }
    if (like_text[0] != '\0') {
        // A substring search over the decoded body, OR'd with a match on
        // the capture's SatNOGS observation id — the trailing component of
        // session_dir, anchored on the '/' so a longer number can't
        // partial-match. A bare number isn't special: it searches the
        // decoded text like any other term and also surfaces its
        // observation. The raw text (obs id) is used twice, bound once.
        snprintf(q->like_pattern, sizeof q->like_pattern, "%%%s%%", like_text);
        int pat = sql_param(q, q->like_pattern);
        int raw = sql_param(q, like_text);
        sql_add(q, " AND (decoded_summary LIKE ?%d"
                   " OR session_dir = ?%d OR session_dir LIKE '%%/' || ?%d)",
                pat, raw, raw);
    }
}

// Keep only the packet keyed (ts, id) and those older than it, or, with
// `newer`, only those newer than it. The id breaks ties between packets
// received in the same millisecond; the timestamp test comes first so
// the timestamp index bounds the scan.
static void sql_from_key(list_sql_t *q, const char *ts, sqlite3_int64 id,
                         int newer)
{
    int p = sql_param(q, ts);
    if (newer)
        sql_add(q, " AND ts_received >= ?%d AND (ts_received > ?%d OR id > %lld)",
                p, p, (long long) id);
    else
        sql_add(q, " AND ts_received <= ?%d AND (ts_received < ?%d OR id <= %lld)",
                p, p, (long long) id);
}

static sqlite3_stmt *sql_prepare(sqlite3 *db, const list_sql_t *q)
{
    sqlite3_stmt *stmt = NULL;
    if (sqlite3_prepare_v2(db, q->sql, -1, &stmt, NULL) != SQLITE_OK) {
        sqlite3_finalize(stmt);
        return NULL;
    }
    for (int i = 0; i < q->n_params; i++)
        sqlite3_bind_text(stmt, i + 1, q->param[i], -1, SQLITE_TRANSIENT);
    return stmt;
}

// Run the current filter against the DB and refresh `rows` / `n_rows`
// with the window: from the anchor packet if there is one, else from the
// newest. Selection (`sel`) is preserved by row id where possible — feeling
// like the row "stays in place" across reloads is more important than
// always landing on the freshest packet. If the previously-selected id
// is gone, fall back to position 0. Only ever called for the main view
// (the command-group sub-view has its own loader), so `rows` is
// main_rows here.
static void run_query(sqlite3 *db)
{
    sqlite3_int64 prev_id = (n_rows > 0) ? rows[sel].id : -1;

    list_sql_t q = {0};
    sql_filtered(&q, PACKET_SELECT_COLS);
    if (win_anchored) sql_from_key(&q, win_ts, win_id, 0);
    // One row more than the window holds, to learn whether there are
    // packets past its far end.
    sql_add(&q, " ORDER BY ts_received DESC, id DESC LIMIT %d", MAX_ROWS + 1);

    // On a failure leave the existing rows in place rather than clearing —
    // a transient prepare failure shouldn't blank the screen.
    sqlite3_stmt *stmt = sql_prepare(db, &q);
    if (stmt == NULL) return;

    // Free payloads from the previous load (the rows array is reused
    // across reloads) so re-querying doesn't leak.
    free_rows(rows, n_rows);

    int new_n = 0;
    win_more_older = 0;
    while (sqlite3_step(stmt) == SQLITE_ROW) {
        if (new_n == MAX_ROWS) { win_more_older = 1; break; }
        fill_row(stmt, &rows[new_n]);
        new_n++;
    }
    sqlite3_finalize(stmt);
    n_rows = new_n;
    main_n = new_n;  // keep the main count current for the sub-view save/restore

    // Re-seat the selection on the same id when possible.
    sel = 0;
    if (prev_id >= 0) {
        for (int i = 0; i < n_rows; i++) {
            if (rows[i].id == prev_id) { sel = i; break; }
        }
    }
    if (sel < 0) sel = 0;
    if (sel >= n_rows) sel = n_rows > 0 ? n_rows - 1 : 0;
}

// The key of the filtered packet `skip` places on from the oldest, or,
// given a key (from_ts != NULL), from the packet just newer than that
// one. Returns 0 if the list runs out first.
static int key_from_older_end(sqlite3 *db, const char *from_ts,
                              sqlite3_int64 from_id, int skip,
                              char *ts_out, size_t ts_n, sqlite3_int64 *id_out)
{
    list_sql_t q = {0};
    sql_filtered(&q, "SELECT ts_received, id");
    if (from_ts != NULL) sql_from_key(&q, from_ts, from_id, 1);
    sql_add(&q, " ORDER BY ts_received ASC, id ASC LIMIT 1 OFFSET %d", skip);
    sqlite3_stmt *stmt = sql_prepare(db, &q);
    if (stmt == NULL) return 0;
    int found = 0;
    if (sqlite3_step(stmt) == SQLITE_ROW) {
        const char *ts = (const char *) sqlite3_column_text(stmt, 0);
        snprintf(ts_out, ts_n, "%s", ts ? ts : "");
        *id_out = sqlite3_column_int64(stmt, 1);
        found = 1;
    }
    sqlite3_finalize(stmt);
    return found;
}

// How many filtered packets are newer than the one keyed (ts, id). With
// a type or search filter this reads the whole table, a second or so on
// the operational store, so it is only asked for on a jump to the end.
static int count_newer(sqlite3 *db, const char *ts, sqlite3_int64 id)
{
    list_sql_t q = {0};
    sql_filtered(&q, "SELECT count(*)");
    sql_from_key(&q, ts, id, 1);
    sqlite3_stmt *stmt = sql_prepare(db, &q);
    if (stmt == NULL) return 0;
    int n = (sqlite3_step(stmt) == SQLITE_ROW) ? sqlite3_column_int(stmt, 0) : 0;
    sqlite3_finalize(stmt);
    return n;
}

// Put the window back at the newest packet.
static void window_to_newest(sqlite3 *db)
{
    win_anchored = 0;
    win_off = 0;
    run_query(db);
}

// Put the window at the oldest packet: it starts MAX_ROWS - 1 packets
// newer than the oldest, or at the newest if they all fit in one window.
static void window_to_oldest(sqlite3 *db)
{
    char ts[sizeof win_ts];
    sqlite3_int64 id = 0;
    if (!key_from_older_end(db, NULL, 0, MAX_ROWS - 1, ts, sizeof ts, &id)) {
        window_to_newest(db);
        return;
    }
    snprintf(win_ts, sizeof win_ts, "%s", ts);
    win_id = id;
    win_anchored = 1;
    win_off = count_newer(db, win_ts, win_id);
    run_query(db);
}

// Keep the selection away from the ends of the window: within
// WINDOW_EDGE rows of an end that has more packets past it, move the
// window WINDOW_SLIDE rows that way. run_query keeps the selection on the
// same packet, and the viewport moves with it, so the screen stays put.
// Returns 1 if it re-ran the query.
static int window_follow_selection(sqlite3 *db)
{
    if (n_rows == 0) return 0;
    if (sel >= n_rows - WINDOW_EDGE && win_more_older) {
        // win_more_older means the window is full, so this row exists.
        snprintf(win_ts, sizeof win_ts, "%s", rows[WINDOW_SLIDE].ts);
        win_id = rows[WINDOW_SLIDE].id;
        win_anchored = 1;
        win_off += WINDOW_SLIDE;
    } else if (sel < WINDOW_EDGE && win_anchored) {
        char ts[sizeof win_ts];
        sqlite3_int64 id = 0;
        if (key_from_older_end(db, win_ts, win_id, WINDOW_SLIDE - 1,
                               ts, sizeof ts, &id)) {
            snprintf(win_ts, sizeof win_ts, "%s", ts);
            win_id = id;
            win_off -= WINDOW_SLIDE;
            if (win_off < 0) win_off = 0;
        } else {
            // Fewer than WINDOW_SLIDE newer packets: back to the top,
            // where new arrivals show again.
            win_anchored = 0;
            win_off = 0;
        }
    } else {
        return 0;
    }
    int screen_row = sel - top;
    run_query(db);
    top = sel - screen_row;
    if (top < 0) top = 0;
    return 1;
}

// ---- Command-group sub-view (Enter on a tcmd_response) -----------------

// How long after a command's first response a same-run log / bulk_file
// packet is still considered "possibly part of this command". A generous
// window: the satellite streams a download right after the command, but
// the firmware doesn't tag those packets with the command's ts_sent, so
// this is a heuristic, not a guarantee.
#define GROUP_WINDOW_S 600

// A tcmd_response payload is [type:1][ts_sent:8 LE][...]. Decode the
// little-endian ts_sent (unix-ms). Returns 1 and writes *out_ms on
// success, 0 if the row isn't a tcmd_response with enough bytes.
static int row_ts_sent(const row_t *r, uint64_t *out_ms)
{
    if (r == NULL || r->packet_type != TCMD_RESP_PACKET_TYPE) return 0;
    return tcmd_resp_ts_sent_u64(r->payload, (size_t) r->payload_len, out_ms) == 0;
}


// Search the agenda files under the data root for "@tssent=<ms>" and
// copy the first matching line into `out`. Best-effort fallback used
// when the sent_tcmd table has no row (e.g. a command sent before the
// table existed). Bounded: only files whose name contains "agenda",
// a capped number of files, capped read size. Returns 1 on a hit.
static int scan_agenda_dir(const char *dir, const char *needle,
                           char *out, size_t outn, int depth, int *budget)
{
    if (depth > 4 || *budget <= 0) return 0;
    DIR *d = opendir(dir);
    if (d == NULL) return 0;
    struct dirent *de;
    int found = 0;
    while (!found && (de = readdir(d)) != NULL) {
        if (de->d_name[0] == '.') continue;
        char path[1024];
        if ((size_t)snprintf(path, sizeof path, "%s/%s", dir, de->d_name)
            >= sizeof path) continue;
        struct stat st;
        if (stat(path, &st) != 0) continue;
        if (S_ISDIR(st.st_mode)) {
            found = scan_agenda_dir(path, needle, out, outn, depth + 1, budget);
            continue;
        }
        if (!S_ISREG(st.st_mode)) continue;
        if (strstr(de->d_name, "agenda") == NULL) continue;
        if (--(*budget) < 0) break;
        FILE *f = fopen(path, "rb");
        if (f == NULL) continue;
        char line[2048];
        while (fgets(line, sizeof line, f) != NULL) {
            if (strstr(line, needle) == NULL) continue;
            line[strcspn(line, "\r\n")] = '\0';
            const char *s = line;
            while (*s == ' ' || *s == '\t') s++;
            snprintf(out, outn, "%s", s);
            found = 1;
            break;
        }
        fclose(f);
    }
    closedir(d);
    return found;
}

// Resolve the command (and arguments) that produced ts_sent_ms into
// `out`. Prefers the sent_tcmd table (exact, recorded at transmit), then
// falls back to scanning agenda files on disk, then "(command unknown)".
static void resolve_command_text(sqlite3 *db, uint64_t ts_sent_ms,
                                 char *out, size_t outn)
{
    out[0] = '\0';
    sqlite3_stmt *st = NULL;
    if (sqlite3_prepare_v2(db,
            "SELECT command_text FROM sent_tcmd WHERE ts_sent_ms=?1 LIMIT 1",
            -1, &st, NULL) == SQLITE_OK) {
        sqlite3_bind_int64(st, 1, (sqlite3_int64)ts_sent_ms);
        if (sqlite3_step(st) == SQLITE_ROW) {
            const char *txt = (const char *)sqlite3_column_text(st, 0);
            if (txt != NULL && txt[0] != '\0') snprintf(out, outn, "%s", txt);
        }
        sqlite3_finalize(st);
    }
    if (out[0] != '\0') return;

    char needle[40];
    snprintf(needle, sizeof needle, "@tssent=%" PRIu64, ts_sent_ms);
    int budget = 200;
    if (scan_agenda_dir(sso_frontiersat_root(), needle, out, outn, 0, &budget))
        return;
    snprintf(out, outn, "(command unknown)");
}

// Append rows returned by `sql` (bound via the bind callback's params)
// into group_rows starting at group_n. Helper to keep run_group_query
// readable. Returns the number of rows appended.
static int group_append(sqlite3 *db, const char *sql,
                        void (*bind)(sqlite3_stmt *, void *), void *ctx)
{
    sqlite3_stmt *stmt = NULL;
    if (sqlite3_prepare_v2(db, sql, -1, &stmt, NULL) != SQLITE_OK) return 0;
    if (bind) bind(stmt, ctx);
    int added = 0;
    while (group_n < MAX_ROWS && sqlite3_step(stmt) == SQLITE_ROW) {
        fill_row(stmt, &group_rows[group_n]);
        group_n++;
        added++;
    }
    sqlite3_finalize(stmt);
    return added;
}

static void bind_group_confirmed(sqlite3_stmt *stmt, void *ctx)
{
    (void)ctx;
    // The 8 raw ts_sent bytes match the BLOB slice substr(payload,2,8).
    sqlite3_bind_blob(stmt, 1, group_key, 8, SQLITE_TRANSIENT);
}

static void bind_group_related(sqlite3_stmt *stmt, void *ctx)
{
    char *hi = ctx;
    sqlite3_bind_text(stmt, 1, group_run,        -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(stmt, 2, group_anchor_ts,  -1, SQLITE_TRANSIENT);
    sqlite3_bind_text(stmt, 3, hi,               -1, SQLITE_TRANSIENT);
}

// Build the command-group sub-view into group_rows from the saved
// group_key (8 ts_sent bytes) and group_run: first the ts_sent-exact
// tcmd_response packets (ordered by response seq then time), then the
// same-run log / bulk_file packets in the time window after the command
// (the heuristic set). Main-view filters are ignored. Rebuildable on
// reload because it reads only the saved key/run, not a live row.
static void build_group(sqlite3 *db)
{
    free_rows(group_rows, group_n);
    group_n = 0;
    group_confirmed_n = 0;

    uint64_t ts_ms = tcmd_resp_key_to_u64(group_key);

    // Confirmed: every tcmd_response sharing this exact ts_sent, in
    // response-sequence order (response_seq_num), then by arrival time.
    group_append(db,
        PACKET_SELECT_COLS
        "FROM packet WHERE " TCMD_RESP_SQL_IS " AND " TCMD_RESP_SQL_TS_SENT "=?1 "
        "ORDER BY " TCMD_RESP_SQL_SEQ ", ts_received",
        bind_group_confirmed, NULL);
    group_confirmed_n = group_n;

    // Anchor the heuristic window at the earliest confirmed packet.
    // Entering from a real response guarantees at least one confirmed row.
    group_anchor_ts[0] = '\0';
    if (group_confirmed_n > 0)
        snprintf(group_anchor_ts, sizeof group_anchor_ts, "%s",
                 group_rows[0].ts);
    char hi[40];
    {
        int yr, mo, dd, hh, mm, ss;
        if (sscanf(group_anchor_ts, "%4d-%2d-%2dT%2d:%2d:%2d",
                   &yr, &mo, &dd, &hh, &mm, &ss) == 6) {
            struct tm tm = {0};
            tm.tm_year = yr - 1900; tm.tm_mon = mo - 1; tm.tm_mday = dd;
            tm.tm_hour = hh; tm.tm_min = mm; tm.tm_sec = ss;
            time_t t = timegm(&tm) + GROUP_WINDOW_S;
            struct tm up;
            gmtime_r(&t, &up);
            strftime(hi, sizeof hi, "%Y-%m-%dT%H:%M:%SZ", &up);
        } else {
            snprintf(hi, sizeof hi, "9999");  // no parse -> unbounded upper
        }
    }

    // Possibly related: log (3) + bulk_file (16) from the same run within
    // the window. The firmware doesn't tag these with the command, so
    // this is a time/run heuristic, flagged as such in the header.
    if (group_run[0] != '\0' && group_anchor_ts[0] != '\0') {
        group_append(db,
            PACKET_SELECT_COLS
            "FROM packet WHERE packet_type IN (3,16) AND source_run=?1 "
            "AND ts_received >= ?2 AND ts_received <= ?3 "
            "ORDER BY ts_received",
            bind_group_related, hi);
    }

    // Header: ts_sent (raw + humanized) + resolved command + section
    // counts. Shown in the top bar while the sub-view is up.
    char human[40];
    fmt_epoch_ms(ts_ms, human, sizeof human);
    char cmd_text[512];
    resolve_command_text(db, ts_ms, cmd_text, sizeof cmd_text);
    int related = group_n - group_confirmed_n;
    snprintf(group_header, sizeof group_header,
             "cmd ts_sent=%" PRIu64 " (%s)  %s  | %d response%s, "
             "%d related (same run, <=%dm, unconfirmed)",
             ts_ms, human, cmd_text,
             group_confirmed_n, group_confirmed_n == 1 ? "" : "s",
             related, GROUP_WINDOW_S / 60);
}

// Enter the command-group sub-view for the currently-selected row (must
// be a tcmd_response). Parks the main view's scroll position.
static void enter_group(sqlite3 *db)
{
    uint64_t ts_ms = 0;
    if (!row_ts_sent(&rows[sel], &ts_ms)) return;  // not a decodable response
    // Save the join key + run from the selected response, then build the
    // group from those alone (so a reload doesn't depend on a live row).
    tcmd_resp_ts_sent(rows[sel].payload, (size_t) rows[sel].payload_len, group_key);
    snprintf(group_run, sizeof group_run, "%s", rows[sel].run);
    main_sel = sel; main_top = top; main_n = n_rows;
    build_group(db);
    rows = group_rows; n_rows = group_n; sel = 0; top = 0; in_group = 1;
}

// Return from the sub-view to the main list, restoring its scroll.
static void leave_group(void)
{
    free_rows(group_rows, group_n);
    group_n = 0;
    rows = main_rows; n_rows = main_n; sel = main_sel; top = main_top;
    in_group = 0;
}

// Firmware packet geometry for bulk_file (mirrors beacon_cts1.h; defined
// locally so the browser doesn't pull in the firmware-struct header). The
// tcmd_response geometry lives in the standalone tcmd_response.h, included
// above, as TCMD_RESP_*.
#define BULK_FILE_PACKET_TYPE      0x10
#define BULK_FILE_HEADER_SIZE      5     // packet_type(1) + file_offset(4)
#define BULK_FILE_MAX_DATA         195   // COMMS_BULK_FILE_..._MAX_DATA_..._PER_PACKET
#define BULK_FILE_MAX_PLAUSIBLE    (2 * 1024 * 1024)  // firmware caps a download at 1 MB
#define CSP_CRC32_TRAILER_BYTES    4     // firmware appends, ground leaves in

// The firmware appends a 4-byte CSP CRC32 trailer to every downlink packet and
// the ground leaves it in the stored payload. A tcmd_response fragment that
// fills the whole 186-byte data field carries that trailer as 4 extra bytes,
// which the decoder rendered into the parsed `data (N bytes): "..."` line as
// trailing non-content junk. Drop those bytes from the displayed text. Only a
// fragment whose data exceeds the 186-byte per-packet maximum can carry a
// visible trailer, so "anything past 186" is unambiguously the CRC, never
// real message bytes.
static void trim_tcmd_crc_trailer(row_t *r)
{
    if (r->packet_type != TCMD_RESP_PACKET_TYPE || r->payload == NULL)
        return;
    int data_len = r->payload_len - TCMD_RESP_HDR_LEN;
    if (data_len <= TCMD_RESP_MAX_DATA) return;   // no room for a trailer

    char *line = strstr(r->summary, "tcmd_response: data (");
    if (line == NULL) return;
    int shown = 0;
    if (sscanf(line, "tcmd_response: data (%d bytes): \"", &shown) != 1) return;
    char *content = strstr(line, "): \"");
    if (content == NULL) return;
    content += 4;   // step past `): "`

    int trailer = shown - TCMD_RESP_MAX_DATA;         // trailer bytes that got shown
    if (trailer <= 0) return;
    if (trailer > CSP_CRC32_TRAILER_BYTES) trailer = CSP_CRC32_TRAILER_BYTES;
    if ((int)strlen(content) < shown) return;         // summary was truncated; leave it

    // Rebuild into a scratch buffer so a change in the digit count of N can't
    // corrupt the line, then copy back. content/`tail` are read from r->summary
    // while we write to tmp, so the in-place copy at the end is safe.
    char tmp[sizeof r->summary];
    int prefix = (int)(line - r->summary);
    const char *tail = content + shown;               // closing quote onward
    int w = prefix;
    if (prefix < 0 || prefix >= (int)sizeof tmp) return;
    memcpy(tmp, r->summary, (size_t)prefix);
    w += snprintf(tmp + w, sizeof tmp - w,
                  "tcmd_response: data (%d bytes): \"", shown - trailer);
    int keep = shown - trailer;
    if (w + keep >= (int)sizeof tmp) return;
    memcpy(tmp + w, content, (size_t)keep);
    w += keep;
    snprintf(tmp + w, sizeof tmp - w, "%s", tail);
    memcpy(r->summary, tmp, sizeof r->summary);
}

// Downlink timing model, used to scope a reconstruction to ONE contiguous
// download burst instead of every bulk_file chunk in the run. The firmware
// downlinks 195 file bytes per packet (BULK_FILE_MAX_DATA) and paces packets
// with COMMS_bulk_downlink_delay_per_packet_ms = 208 ms. The AX100 transmits a
// packet (~244 framed bytes, ~203 ms at 9600 baud) *during* that pacing delay
// rather than after it, so transmit and pacing overlap and the observed
// cadence is about 4 packets/second -- ~250 ms/packet on a waterfall -- not
// the sum of the two. So one packet of file_offset progress costs about
// DOWNLINK_PER_PACKET_MS of wall-clock.
#define DOWNLINK_PER_PACKET_MS   250.0
// Two decoded chunks join the same burst when the time between them is within
// (packets-of-offset-between-them) * per-packet time * this margin, plus a
// small floor. Deliberately generous: keeping a real download whole matters
// more than trimming it, and a separate download in the same run is minutes
// away, well outside the window.
#define DOWNLINK_GAP_MARGIN      3.0
#define DOWNLINK_GAP_SLACK_MS    2000.0
// Hard cap on a single inter-chunk gap. A separate download in the same run is
// assumed to be at least this far away, so a large file_offset jump at a
// download boundary (which would otherwise inflate the estimate above) can't
// bridge two downloads across a gap this big.
#define DOWNLINK_MAX_BURST_GAP_MS 30000.0

static void recon_free(void)
{
    free(recon_buf);     recon_buf = NULL;
    free(recon_present); recon_present = NULL;
    recon_len = 0; recon_scroll = 0; recon_gap_bytes = 0; recon_chunks = 0;
}

// Allocate the reconstruction buffers for `size` bytes, every byte a gap
// ('?') until a packet fills it. Returns 0 on success, -1 otherwise.
static int recon_alloc(long size)
{
    if (size <= 0 || size > RECON_MAX_BYTES) return -1;
    recon_buf     = (uint8_t *) malloc((size_t) size);
    recon_present = (uint8_t *) calloc((size_t) size, 1);
    if (recon_buf == NULL || recon_present == NULL) { recon_free(); return -1; }
    memset(recon_buf, '?', (size_t) size);
    recon_len = size;
    return 0;
}

// Copy one chunk's bytes into the buffer at `off`, marking them present.
static void recon_place(long off, const uint8_t *data, long n)
{
    if (off < 0 || data == NULL) return;
    for (long i = 0; i < n && off + i < recon_len; i++) {
        recon_buf[off + i] = data[i];
        recon_present[off + i] = 1;
    }
}

static void recon_count_gaps(void)
{
    recon_gap_bytes = 0;
    for (long i = 0; i < recon_len; i++)
        if (!recon_present[i]) recon_gap_bytes++;
}

// Little-endian uint32 file_offset out of a bulk_file payload.
static long bulk_offset(const uint8_t *pl)
{
    return (long) pl[1] | ((long) pl[2] << 8)
         | ((long) pl[3] << 16) | ((long) pl[4] << 24);
}

// Reassemble ONE bulk_file download from the selected chunk. The unit of a
// download is a contiguous "burst" in TIME, not a source_run: parallel decoders
// split one RF pass into several runs, each catching a different subset of the
// same chunks (and a run may also hold a second, separate download). So we scope
// by the burst the selected chunk belongs to and ignore which run decoded each
// chunk -- otherwise the gaps one run dropped show as holes even though a
// sibling run caught them. Starting from the selected chunk we walk outward in
// time over EVERY bulk_file packet and keep a neighbour only while the gap
// between the two is consistent with the firmware streaming the chunks between
// their file_offsets at 9600 baud (the DOWNLINK_* model above), within a
// generous margin. A different download -- another pass, or a second file after
// the command/response gap -- sits outside the window.
//
// Within the window, chunks are placed by file_offset (they arrive out of
// order and get retransmitted, so arrival order can't define file boundaries).
// A bit error in the 4-byte offset can make it absurd, so offsets past a sane
// cap are dropped. When an offset is received more than once, RS-clean chunks
// win and an uncorrectable chunk only fills bytes still missing.
static void recon_build_bulk(sqlite3 *db)
{
    recon_free();
    recon_kind = RECON_BULK;
    recon_status[0] = '\0';
    recon_is_cam = 0;
    if (rows[sel].payload == NULL) return;
    sqlite3_int64 anchor_id = rows[sel].id;

    // Pass A: load (reception time, file_offset) for every bulk_file chunk in
    // the DB (across all runs) and find the selected one, so we can bound the
    // burst it's in by time. Run boundaries are deliberately ignored here -- see
    // the function comment: parallel decoders scatter one download over runs.
    typedef struct { double ts_ms; long off; } bchunk_t;
    bchunk_t *cs = NULL;
    int n = 0, cap = 0, anchor = -1;
    sqlite3_stmt *st = NULL;
    if (sqlite3_prepare_v2(db,
            "SELECT id, (julianday(ts_received) - 2440587.5) * 86400000.0, payload "
            "FROM packet WHERE packet_type=16 "
            "ORDER BY ts_received, id", -1, &st, NULL) != SQLITE_OK) return;
    while (sqlite3_step(st) == SQLITE_ROW) {
        const uint8_t *pl = (const uint8_t *) sqlite3_column_blob(st, 2);
        int pl_len = sqlite3_column_bytes(st, 2);
        if (pl == NULL || pl_len < BULK_FILE_HEADER_SIZE + 1) continue;
        long off = bulk_offset(pl);
        if (off < 0 || off > BULK_FILE_MAX_PLAUSIBLE) continue;
        if (n == cap) {
            int ncap = cap ? cap * 2 : 256;
            bchunk_t *t = (bchunk_t *) realloc(cs, (size_t) ncap * sizeof *cs);
            if (t == NULL) { free(cs); sqlite3_finalize(st); return; }
            cs = t; cap = ncap;
        }
        if (sqlite3_column_int64(st, 0) == anchor_id) anchor = n;
        cs[n].ts_ms = sqlite3_column_double(st, 1);
        cs[n].off = off;
        n++;
    }
    sqlite3_finalize(st);
    if (n == 0) { free(cs); return; }

    // Wall-clock budget for one chunk of file_offset progress (see the
    // DOWNLINK_PER_PACKET_MS note: ~4 packets/second observed on waterfalls).
    const double per_pkt_ms = DOWNLINK_PER_PACKET_MS;

    int lo, hi;
    if (anchor < 0) {
        // Selected chunk not in the list (e.g. an absurd offset): fall back to
        // the whole run rather than guess a window.
        lo = 0; hi = n - 1;
    } else {
        lo = hi = anchor;
        for (int j = anchor + 1; j < n; j++) {
            long d = labs(cs[j].off - cs[j - 1].off);
            double npk = (double) (d / BULK_FILE_MAX_DATA);
            if (npk < 1.0) npk = 1.0;
            double allowed = npk * per_pkt_ms * DOWNLINK_GAP_MARGIN + DOWNLINK_GAP_SLACK_MS;
            if (allowed > DOWNLINK_MAX_BURST_GAP_MS) allowed = DOWNLINK_MAX_BURST_GAP_MS;
            if (cs[j].ts_ms - cs[j - 1].ts_ms <= allowed) hi = j; else break;
        }
        for (int k = anchor - 1; k >= 0; k--) {
            long d = labs(cs[k + 1].off - cs[k].off);
            double npk = (double) (d / BULK_FILE_MAX_DATA);
            if (npk < 1.0) npk = 1.0;
            double allowed = npk * per_pkt_ms * DOWNLINK_GAP_MARGIN + DOWNLINK_GAP_SLACK_MS;
            if (allowed > DOWNLINK_MAX_BURST_GAP_MS) allowed = DOWNLINK_MAX_BURST_GAP_MS;
            if (cs[k + 1].ts_ms - cs[k].ts_ms <= allowed) lo = k; else break;
        }
    }
    double t_lo = cs[lo].ts_ms, t_hi = cs[hi].ts_ms;
    int total_in_window = hi - lo + 1;
    free(cs);

    // The telecommand that most likely triggered this burst: the latest one
    // sent at or before the burst start. tssent is an absolute unix-ms time,
    // so we can report how long after the command the download began. (No
    // sent_tcmd table, or none before this burst, just leaves it blank.)
    double trigger_ts = -1;
    {
        sqlite3_stmt *tq = NULL;
        if (sqlite3_prepare_v2(db,
                "SELECT MAX(ts_sent_ms) FROM sent_tcmd WHERE ts_sent_ms <= ?1",
                -1, &tq, NULL) == SQLITE_OK) {
            sqlite3_bind_int64(tq, 1, (sqlite3_int64) t_lo);
            if (sqlite3_step(tq) == SQLITE_ROW
                && sqlite3_column_type(tq, 0) != SQLITE_NULL)
                trigger_ts = sqlite3_column_double(tq, 0);
            sqlite3_finalize(tq);
        }
    }

    // Pass B: size the buffer, then place the chunks -- every bulk_file packet
    // inside the burst window [t_lo, t_hi] (widened 1 ms so the edge chunks
    // match), regardless of which run decoded it.
    const char *sql =
        "SELECT payload, rs_errs FROM packet "
        "WHERE packet_type=16 "
        "AND (julianday(ts_received) - 2440587.5) * 86400000.0 BETWEEN ?1 AND ?2 "
        "ORDER BY ts_received, id";
    st = NULL;
    if (sqlite3_prepare_v2(db, sql, -1, &st, NULL) != SQLITE_OK) return;
    sqlite3_bind_double(st, 1, t_lo - 1.0);
    sqlite3_bind_double(st, 2, t_hi + 1.0);

    long size = 0;
    while (sqlite3_step(st) == SQLITE_ROW) {
        const uint8_t *pl = (const uint8_t *) sqlite3_column_blob(st, 0);
        int pl_len = sqlite3_column_bytes(st, 0);
        if (pl == NULL || pl_len < BULK_FILE_HEADER_SIZE + 1) continue;
        long off = bulk_offset(pl);
        long dl = pl_len - BULK_FILE_HEADER_SIZE;
        if (dl > BULK_FILE_MAX_DATA) dl = BULK_FILE_MAX_DATA;
        if (off < 0 || off + dl > BULK_FILE_MAX_PLAUSIBLE) continue;
        if (off + dl > size) size = off + dl;
    }
    if (recon_alloc(size) != 0) { sqlite3_finalize(st); return; }

    // Phase 0: place RS-clean chunks. Phase 1: let uncorrectable chunks
    // fill only the bytes still missing, so good data is never clobbered.
    long min_off = -1; int chunks = 0;
    for (int phase = 0; phase < 2; phase++) {
        sqlite3_reset(st);
        while (sqlite3_step(st) == SQLITE_ROW) {
            const uint8_t *pl = (const uint8_t *) sqlite3_column_blob(st, 0);
            int pl_len = sqlite3_column_bytes(st, 0);
            int rs = sqlite3_column_int(st, 1);
            if (pl == NULL || pl_len < BULK_FILE_HEADER_SIZE + 1) continue;
            long off = bulk_offset(pl);
            long dl = pl_len - BULK_FILE_HEADER_SIZE;
            if (dl > BULK_FILE_MAX_DATA) dl = BULK_FILE_MAX_DATA;
            if (off < 0 || off + dl > recon_len) continue;
            int clean = (rs >= 0);                  // rs_errs == -2 = uncorrectable
            if ((phase == 0) != clean) continue;     // phase 0 clean, phase 1 rest
            const uint8_t *src = pl + BULK_FILE_HEADER_SIZE;
            for (long i = 0; i < dl && off + i < recon_len; i++) {
                if (phase == 1 && recon_present[off + i]) continue;
                recon_buf[off + i] = src[i];
                recon_present[off + i] = 1;
            }
            if (min_off < 0 || off < min_off) min_off = off;
            chunks++;
        }
    }
    sqlite3_finalize(st);
    if (min_off < 0) min_off = 0;
    recon_chunks = chunks;
    recon_count_gaps();

    // Per-file completeness in bytes (exact), not a chunk ratio. Report bytes
    // present out of the file's reconstructed span, the packets used (summed
    // across every run that decoded part of this burst), and -- separately --
    // any bulk_file packets in the window that didn't land in the file.
    long present = recon_len - recon_gap_bytes;
    int other_in_window = total_in_window - chunks;
    char extra[96] = "";
    if (other_in_window > 0)
        snprintf(extra + strlen(extra), sizeof extra - strlen(extra),
                 "  (%d more bulk_file in window)", other_in_window);
    if (trigger_ts >= 0)
        snprintf(extra + strlen(extra), sizeof extra - strlen(extra),
                 "  +%.0fs after cmd", (t_lo - trigger_ts) / 1000.0);
    snprintf(recon_title, sizeof recon_title,
             "bulk_file  run %.16s  off %ld..%ld  %ld/%ld bytes  %d packet%s  span %.0fs%s",
             rows[sel].run, min_off, recon_len, present, recon_len,
             chunks, chunks == 1 ? "" : "s",
             (t_hi - t_lo) / 1000.0, extra);
    // A reception date/time for the export filenames, pulled from the anchor
    // chunk's ISO ts_received ("2026-06-27T17:14:41.417Z" -> "20260627_171441").
    // The bulk download now merges across parallel-decode runs, so the anchor
    // row's source_run no longer identifies the file -- a date is the meaningful
    // label, with the run hash kept only as a fallback when the ts is unusable.
    char dstamp[16] = "";   // "YYYYMMDD_HHMMSS", or "" if the ts has < 14 digits
    {
        char d[15] = "";    // the 14 digits YYYYMMDDHHMMSS
        int n = 0;
        for (const char *s = rows[sel].ts; *s && n < 14; s++)
            if (*s >= '0' && *s <= '9') d[n++] = *s;
        if (n >= 14)
            snprintf(dstamp, sizeof dstamp, "%.8s_%.6s", d, d + 8);
    }
    if (dstamp[0])
        snprintf(recon_name, sizeof recon_name,
                 "bulkfile_%s_%ld-%ld.bin", dstamp, min_off, recon_len);
    else
        snprintf(recon_name, sizeof recon_name,
                 "bulkfile_%.16s_%ld-%ld.bin", rows[sel].run, min_off, recon_len);

    // A boom-camera capture is a file that starts with "START_CAM:" and carries
    // a JPEG as hex camera sentences; offer `c` to decode and save it. Name it
    // from the same reception time: fs_boomcam_YYYYMMDD_HHMMSS.jpg.
    recon_is_cam = cam_jpeg_is_camera_file(recon_buf, recon_len);
    recon_cam_name[0] = '\0';
    if (recon_is_cam) {
        if (dstamp[0])
            snprintf(recon_cam_name, sizeof recon_cam_name,
                     "fs_boomcam_%s.jpg", dstamp);
        else
            snprintf(recon_cam_name, sizeof recon_cam_name, "fs_boomcam.jpg");
    }
}

// Reassemble a multi-packet tcmd_response. All fragments of one response
// share ts_sent (payload bytes 1..8) and carry response_seq_num (1..max) at
// byte 12. Fragment s holds response bytes [(s-1)*186, ...).
static void recon_build_tcmd(sqlite3 *db)
{
    recon_free();
    recon_kind = RECON_TCMD;
    recon_status[0] = '\0';
    recon_is_cam = 0;
    if (rows[sel].payload == NULL || rows[sel].payload_len < TCMD_RESP_HDR_LEN)
        return;
    uint8_t key[8];
    tcmd_resp_ts_sent(rows[sel].payload, (size_t) rows[sel].payload_len, key);  // ts_sent

    const char *sql =
        "SELECT payload FROM packet "
        "WHERE " TCMD_RESP_SQL_IS " AND " TCMD_RESP_SQL_TS_SENT "=?1 "
        "ORDER BY " TCMD_RESP_SQL_SEQ ", ts_received";
    sqlite3_stmt *st = NULL;
    if (sqlite3_prepare_v2(db, sql, -1, &st, NULL) != SQLITE_OK) return;
    sqlite3_bind_blob(st, 1, key, 8, SQLITE_TRANSIENT);

    // Pass 1: size the buffer and read the expected fragment count.
    long size = 0; int maxseq = 0;
    while (sqlite3_step(st) == SQLITE_ROW) {
        const uint8_t *pl = (const uint8_t *) sqlite3_column_blob(st, 0);
        int pl_len = sqlite3_column_bytes(st, 0);
        if (pl == NULL || pl_len < TCMD_RESP_HDR_LEN + 1) continue;
        int seq = tcmd_resp_seq(pl, (size_t) pl_len);
        if (seq < 1) continue;
        long dl = (long) tcmd_resp_data_len((size_t) pl_len);
        long end = (long)(seq - 1) * TCMD_RESP_MAX_DATA + dl;
        if (end > size) size = end;
        int max_seq = tcmd_resp_max_seq(pl, (size_t) pl_len);
        if (max_seq > maxseq) maxseq = max_seq;
    }
    if (recon_alloc(size) != 0) { sqlite3_finalize(st); return; }

    // Pass 2: place each fragment at its sequence slot.
    sqlite3_reset(st);
    int chunks = 0;
    while (sqlite3_step(st) == SQLITE_ROW) {
        const uint8_t *pl = (const uint8_t *) sqlite3_column_blob(st, 0);
        int pl_len = sqlite3_column_bytes(st, 0);
        if (pl == NULL || pl_len < TCMD_RESP_HDR_LEN + 1) continue;
        int seq = tcmd_resp_seq(pl, (size_t) pl_len);
        if (seq < 1) continue;
        long dl = (long) tcmd_resp_data_len((size_t) pl_len);
        recon_place((long)(seq - 1) * TCMD_RESP_MAX_DATA,
                    pl + TCMD_RESP_HDR_LEN, dl);
        chunks++;
    }
    sqlite3_finalize(st);
    uint64_t ts = 0;
    for (int i = 0; i < 8; i++) ts |= (uint64_t) key[i] << (8 * i);
    recon_chunks = chunks;
    recon_count_gaps();
    snprintf(recon_title, sizeof recon_title,
             "tcmd_response  ts_sent=%" PRIu64 "  %d/%d fragment%s  %ld gap byte%s",
             ts, chunks, maxseq, maxseq == 1 ? "" : "s",
             recon_gap_bytes, recon_gap_bytes == 1 ? "" : "s");
    snprintf(recon_name, sizeof recon_name, "tcmd_response_%" PRIu64 ".txt", ts);
}

static void enter_recon(sqlite3 *db)
{
    int pt = rows[sel].packet_type;
    if (pt == BULK_FILE_PACKET_TYPE)        recon_build_bulk(db);
    else if (pt == TCMD_RESP_PACKET_TYPE) recon_build_tcmd(db);
    else return;
    if (recon_buf == NULL || recon_len == 0) { recon_free(); return; }
    recon_scroll = 0;
    in_recon = 1;
}

static void leave_recon(void)
{
    recon_free();
    in_recon = 0;
}

// Bytes per rendered row in the reconstruction view, by current view mode.
static int recon_bpr(int cols)
{
    if (payload_view == PV_HEX) return 16;
    if (payload_view == PV_BASE64) {
        int chars = cols - 2;
        if (chars < 4) chars = 4;
        int q = chars / 4;
        if (q < 1) q = 1;
        return q * 3;
    }
    int w = cols - 2;                 // ascii
    if (w < 8) w = 8;
    return w;
}

// --- Text (ascii) view line navigation over the reconstructed buffer ------
// The ascii view flows bytes as text -- breaking on '\n' and soft-wrapping at
// the window width -- so blank lines and line breaks read like the exported
// file. recon_scroll is the byte offset of the top display line. A gap byte
// (recon_present == 0) shows as '?' and is never treated as a line break,
// since the missing byte's value is unknown.

// Byte where the display line after `pos` begins: the first '\n' at or after
// pos (consumed), or pos + width when the line is longer than the window.
static long recon_text_next(long pos, int width)
{
    if (width < 1) width = 1;
    long i = pos;
    for (int n = 0; i < recon_len && n < width; i++, n++)
        if (recon_present[i] && recon_buf[i] == '\n') return i + 1;
    return i;
}

// Byte where the display line at or before `pos` begins.
static long recon_text_linestart(long pos, int width)
{
    if (pos <= 0) return 0;
    if (pos > recon_len) pos = recon_len;
    long ls = pos;            // back up to just after the previous newline
    while (ls > 0 && !(recon_present[ls - 1] && recon_buf[ls - 1] == '\n')) ls--;
    long s = ls, nxt;         // then advance in wraps to the last start <= pos
    while ((nxt = recon_text_next(s, width)) <= pos && nxt > s) s = nxt;
    return s;
}

// Byte where the display line one above `pos` begins.
static long recon_text_prev(long pos, int width)
{
    if (pos <= 0) return 0;
    return recon_text_linestart(pos - 1, width);
}

// Keep recon_scroll on a row boundary and within range for `body_h` rows.
static void recon_clamp_scroll(int cols, int body_h)
{
    if (payload_view == PV_ASCII) {
        // Text view scrolls by display lines: keep the top on a line start
        // and never past the last screenful.
        if (body_h < 1) body_h = 1;
        if (recon_scroll < 0) recon_scroll = 0;
        if (recon_scroll > recon_len) recon_scroll = recon_len;
        recon_scroll = recon_text_linestart(recon_scroll, cols);
        long maxtop = recon_len;
        for (int i = 0; i < body_h; i++) maxtop = recon_text_prev(maxtop, cols);
        if (recon_scroll > maxtop) recon_scroll = maxtop;
        return;
    }
    int bpr = recon_bpr(cols);
    if (bpr < 1) bpr = 1;
    if (body_h < 1) body_h = 1;
    long total_rows = (recon_len + bpr - 1) / bpr;
    long top_row = recon_scroll / bpr;
    long max_top_row = total_rows - body_h;
    if (max_top_row < 0) max_top_row = 0;
    if (top_row > max_top_row) top_row = max_top_row;
    if (top_row < 0) top_row = 0;
    recon_scroll = top_row * bpr;
}

static int color_for_type(const char *name)
{
    if (!g_have_color || name == NULL) return 0;
    if (strcmp(name, "beacon") == 0)         return PAIR_BEACON;
    if (strcmp(name, "beacon_ext") == 0)     return PAIR_BEACON_EXT;
    if (strcmp(name, "tcmd_response") == 0)  return PAIR_TCMD;
    if (strcmp(name, "log") == 0)            return PAIR_LOG;
    if (strcmp(name, "bulk_file") == 0)      return PAIR_BULK;
    return 0;
}

static int row_has_error(const row_t *r)
{
    return (r->rs_errs == -2)
        || (r->hmac_ok == 0)
        || (r->crc_status == 0);
}

// One-line summary for the list. ~80-column friendly; bigger terminals
// just show more whitespace at the end. The decoded_summary's first
// line, after the leading "<type>: " prefix, is the most useful body
// preview to show inline. `index_1based` is the row's position in the
// whole sorted list, not just the window (1 = newest), so the operator
// can read off how far back it is without computing it. Seven digits
// hold the operational store's million-odd packets.
static void format_list_line(const row_t *r, int index_1based,
                              char *out, size_t outn)
{
    const char *summary_first = r->summary;
    size_t prefix_n = strlen(r->type_name);
    if (prefix_n > 0
        && strncmp(summary_first, r->type_name, prefix_n) == 0
        && summary_first[prefix_n] == ':' && summary_first[prefix_n + 1] == ' ') {
        summary_first += prefix_n + 2;
    }
    const char *eol = strchr(summary_first, '\n');
    int body_len = eol ? (int)(eol - summary_first) : (int)strlen(summary_first);
    char ts_disp[40];
    format_ts(r->ts, show_local_time, ts_disp, sizeof ts_disp);
    snprintf(out, outn, "%7d  %-30.30s  %-13s  %-10s  %-13s  %-9s  %.*s",
             index_1based,
             ts_disp, r->tool,
             r->origin[0] ? r->origin : "-",
             r->type_name,
             r->satellite[0] ? r->satellite : "-",
             body_len, summary_first);
}

static void draw_top_bar(int cols)
{
    if (g_have_color) attron(COLOR_PAIR(PAIR_BAR));
    else              attron(A_REVERSE);
    move(0, 0);
    for (int i = 0; i < cols; i++) addch(' ');
    char buf[820];
    if (in_group) {
        snprintf(buf, sizeof buf, " packet_browser  %s", group_header);
    } else {
        // The total is known only when the window reaches the oldest
        // packet; counting it otherwise would mean reading the table.
        char count[64];
        if (!win_anchored && !win_more_older)
            snprintf(count, sizeof count, "%d row%s", n_rows, n_rows == 1 ? "" : "s");
        else if (win_more_older)
            snprintf(count, sizeof count, "rows %d-%d, more below",
                     win_off + 1, win_off + n_rows);
        else
            snprintf(count, sizeof count, "rows %d-%d of %d",
                     win_off + 1, win_off + n_rows, win_off + n_rows);
        snprintf(buf, sizeof buf,
                 " packet_browser  filter: type=%-13s origin=%-10s errors=%-6s  search=\"%s\"  | %s",
                 type_filter() ? type_filter() : "all",
                 origin_filter() ? origin_filter() : "all",
                 hide_errors ? "hidden" : "shown",
                 like_text, count);
    }
    mvaddnstr(0, 0, buf, cols);
    if (g_have_color) attroff(COLOR_PAIR(PAIR_BAR));
    else              attroff(A_REVERSE);
}

static void draw_list(int list_top, int list_h, int cols)
{
    // Header line for column meaning. In the command-group sub-view it
    // also names the section ordering so the two parts read clearly.
    if (g_have_color) attron(A_DIM);
    char header[256];
    snprintf(header, sizeof header,
             "%7s  %-30s  %-13s  %-10s  %-13s  %-9s  %s",
             "#",
             show_local_time ? "TIMESTAMP (LOCAL)" : "TIMESTAMP (UTC)",
             "TOOL", "ORIGIN", "TYPE", "SATELLITE",
             in_group ? "SUMMARY  (responses first, then same-run/time-window)"
                      : "SUMMARY");
    mvaddnstr(list_top, 0, header, cols);
    if (g_have_color) attroff(A_DIM);

    int data_top = list_top + 1;
    int data_h   = list_h - 1;
    if (data_h < 1) return;
    if (sel < top) top = sel;
    if (sel >= top + data_h) top = sel - data_h + 1;

    for (int i = 0; i < data_h; i++) {
        int ridx = top + i;
        move(data_top + i, 0);
        clrtoeol();
        if (ridx >= n_rows) continue;
        row_t *r = &rows[ridx];
        char line[512];
        format_list_line(r, (in_group ? 0 : win_off) + ridx + 1, line, sizeof line);

        int is_sel = (ridx == sel);
        int color = color_for_type(r->type_name);
        int has_err = row_has_error(r);

        // Selection pair: error wins over type, type wins over the
        // plain black-on-white fallback. Keeps the per-type colour
        // visible when the cursor is on the row, instead of forcing
        // every highlighted row to read as plain black-on-white.
        int sel_pair = PAIR_SEL;
        if (has_err) {
            sel_pair = PAIR_SEL_ERR;
        } else {
            switch (color) {
                case PAIR_BEACON: sel_pair = PAIR_SEL_BEACON; break;
                case PAIR_BEACON_EXT:
                                  sel_pair = PAIR_SEL_BEACON_EXT; break;
                case PAIR_TCMD:   sel_pair = PAIR_SEL_TCMD;   break;
                case PAIR_LOG:    sel_pair = PAIR_SEL_LOG;    break;
                case PAIR_BULK:   sel_pair = PAIR_SEL_BULK;   break;
                default: /* PAIR_SEL — black on white */ break;
            }
        }
        if (is_sel) {
            if (g_have_color) attron(COLOR_PAIR(sel_pair));
            else              attron(A_REVERSE);
        } else if (has_err && g_have_color) {
            attron(COLOR_PAIR(PAIR_ERROR));
        } else if (color != 0) {
            attron(COLOR_PAIR(color));
        }

        // Col 0: "> " marker for the selected row. Col 1: "!" whenever
        // the row decoded with rs/hmac/crc trouble — visible regardless
        // of selection state or whether the terminal has colour.
        char marker[3] = { is_sel ? '>' : ' ',
                           has_err ? '!' : ' ',
                           '\0' };
        mvaddstr(data_top + i, 0, marker);
        addnstr(line, cols - 2);

        if (is_sel) {
            if (g_have_color) attroff(COLOR_PAIR(sel_pair));
            else              attroff(A_REVERSE);
        } else if (has_err && g_have_color) {
            attroff(COLOR_PAIR(PAIR_ERROR));
        } else if (color != 0) {
            attroff(COLOR_PAIR(color));
        }
    }
}

// Standard base64 alphabet for the detail pane's base64 payload view.
static const char B64[] =
    "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

// A bulk_file packet is [type:1][file_offset:4 LE][data...]; only the
// data is file content. The content views (ascii / base64) skip that
// 5-byte header so a downloaded file reads as itself. Other packet types
// have no such framing here, so they are interpreted whole.
// (BULK_FILE_PACKET_TYPE / BULK_FILE_HEADER_SIZE are defined once, above.)

// Point *data / *len at the bytes the content views should interpret for
// row r: the file data for a bulk_file, otherwise the whole payload.
// Returns 1 if the header was skipped (bulk_file), 0 otherwise.
static int payload_content_span(const row_t *r, const uint8_t **data, int *len)
{
    int is_bulk = (r->packet_type == BULK_FILE_PACKET_TYPE
                   && r->payload_len > BULK_FILE_HEADER_SIZE);
    int off = is_bulk ? BULK_FILE_HEADER_SIZE : 0;
    *data = (r->payload != NULL) ? r->payload + off : NULL;
    *len  = r->payload_len - off;
    if (*len < 0) *len = 0;
    return is_bulk;
}

// Render r's payload into the detail pane starting at row *yp, in the
// current payload_view, advancing *yp past what it drew. Hex dumps the
// whole payload (every type); ascii and base64 render the content span
// (see payload_content_span). Each mode stops at max_y and, if bytes
// remain unshown, overwrites its last row with a remainder note.
static void draw_payload(const row_t *r, int *yp, int max_y, int cols)
{
    int y = *yp;

    const uint8_t *data = NULL;
    int len = 0;
    int is_bulk = payload_content_span(r, &data, &len);

    char hdr[128];
    if (payload_view == PV_HEX) {
        snprintf(hdr, sizeof hdr, "payload (%d bytes) [hex]:",
                 r->payload_len);
    } else if (is_bulk) {
        snprintf(hdr, sizeof hdr,
                 "payload (%d bytes) [%s; file data %d B, header skipped]:",
                 r->payload_len, PV_NAME[payload_view], len);
    } else {
        snprintf(hdr, sizeof hdr, "payload (%d bytes) [%s]:",
                 r->payload_len, PV_NAME[payload_view]);
    }
    move(y, 0); clrtoeol();
    mvaddnstr(y, 2, hdr, cols - 2);
    y++;

    if (payload_view == PV_HEX) {
        int per_line = (cols - 6) / 3;          // "xx " per byte
        if (per_line < 8)  per_line = 8;
        if (per_line > 32) per_line = 32;
        int shown = 0;
        while (y < max_y && shown < r->payload_len) {
            char line[128];
            int pos = 0;
            int end = shown + per_line;
            if (end > r->payload_len) end = r->payload_len;
            for (int i = shown; i < end && pos + 3 < (int)sizeof line; i++) {
                pos += snprintf(line + pos, sizeof line - pos, "%02x ",
                                r->payload[i]);
            }
            move(y, 0); clrtoeol();
            mvaddnstr(y, 4, line, cols - 4);
            y++;
            shown = end;
        }
        if (shown < r->payload_len && y > 0) {
            move(y - 1, 0); clrtoeol();
            mvprintw(y - 1, 4,
                     "... %d more bytes (packet_query --format=raw)",
                     r->payload_len - shown);
        }
    } else if (payload_view == PV_ASCII) {
        // Sanitised text: printable bytes verbatim, tab -> space, a
        // newline breaks to the next row (so a text file reads as
        // itself), every other byte -> '.'. Long unbroken runs wrap at
        // the pane width.
        if (len == 0) {
            move(y, 0); clrtoeol();
            mvaddnstr(y, 4, "(no content bytes)", cols - 4);
            y++;
        } else {
            int wrap_w = cols - 4;
            if (wrap_w < 8) wrap_w = 8;
            int col = 0, i = 0;
            move(y, 0); clrtoeol();
            for (; i < len && y < max_y; i++) {
                uint8_t b = data[i];
                if (b == '\n') {
                    y++;
                    if (y < max_y) { move(y, 0); clrtoeol(); }
                    col = 0;
                    continue;
                }
                if (col >= wrap_w) {
                    y++;
                    if (y >= max_y) break;
                    move(y, 0); clrtoeol();
                    col = 0;
                }
                char c = (b >= 0x20 && b < 0x7F) ? (char)b
                       : (b == '\t')             ? ' '
                       :                           '.';
                mvaddch(y, 4 + col, (chtype)c);
                col++;
            }
            if (y < max_y) y++;
            if (i < len && y > 0) {
                move(y - 1, 0); clrtoeol();
                mvprintw(y - 1, 4, "... %d more bytes (packet_query)",
                         len - i);
            }
        }
    } else {  // PV_BASE64
        // Standard base64 of the content bytes, wrapped to whole 4-char
        // quanta per row, so the operator can copy the block out and
        // decode it elsewhere.
        if (len == 0) {
            move(y, 0); clrtoeol();
            mvaddnstr(y, 4, "(no content bytes)", cols - 4);
            y++;
        } else {
            char line[256];
            int per_line = cols - 4;
            if (per_line > (int)sizeof line - 4)
                per_line = (int)sizeof line - 4;
            per_line -= per_line % 4;            // whole base64 quanta per row
            if (per_line < 4) per_line = 4;
            int pos = 0, i = 0;
            for (; i < len && y < max_y; i += 3) {
                int b0 = data[i];
                int b1 = (i + 1 < len) ? data[i + 1] : 0;
                int b2 = (i + 2 < len) ? data[i + 2] : 0;
                uint32_t v = ((uint32_t)b0 << 16)
                           | ((uint32_t)b1 << 8)
                           | (uint32_t)b2;
                line[pos++] = B64[(v >> 18) & 0x3F];
                line[pos++] = B64[(v >> 12) & 0x3F];
                line[pos++] = (i + 1 < len) ? B64[(v >> 6) & 0x3F] : '=';
                line[pos++] = (i + 2 < len) ? B64[v & 0x3F]        : '=';
                if (pos >= per_line) {
                    line[pos] = '\0';
                    move(y, 0); clrtoeol();
                    mvaddnstr(y, 4, line, cols - 4);
                    y++;
                    pos = 0;
                }
            }
            if (pos > 0 && y < max_y) {
                line[pos] = '\0';
                move(y, 0); clrtoeol();
                mvaddnstr(y, 4, line, cols - 4);
                y++;
            }
            if (i < len && y > 0) {
                move(y - 1, 0); clrtoeol();
                mvprintw(y - 1, 4, "... %d more bytes (packet_query)",
                         len - i);
            }
        }
    }

    *yp = y;
}

// Full-screen render of the reconstruction overlay: a scrollable dump of
// recon_buf in the current payload_view. Gap bytes (no packet supplied
// them) show as "??" in hex and '?' in the text/ascii columns.
static void draw_recon(int rows_total, int cols)
{
    int body_h = rows_total - 2;          // title row + footer row
    if (body_h < 1) body_h = 1;
    recon_clamp_scroll(cols, body_h);
    int bpr = recon_bpr(cols);

    long shown_end;
    if (payload_view == PV_ASCII) {
        shown_end = recon_scroll;
        for (int r = 0; r < body_h; r++) shown_end = recon_text_next(shown_end, cols);
    } else {
        shown_end = recon_scroll + (long) bpr * body_h;
    }
    if (shown_end > recon_len) shown_end = recon_len;
    char tb[300];
    snprintf(tb, sizeof tb, " %s   [%s]   bytes %ld-%ld of %ld",
             recon_title, PV_NAME[payload_view],
             recon_scroll, shown_end, recon_len);
    if (g_have_color) attron(COLOR_PAIR(PAIR_BAR)); else attron(A_REVERSE);
    move(0, 0); for (int i = 0; i < cols; i++) addch(' ');
    mvaddnstr(0, 0, tb, cols);
    if (g_have_color) attroff(COLOR_PAIR(PAIR_BAR)); else attroff(A_REVERSE);

    if (payload_view == PV_ASCII) {
        // Text view: flow on '\n' and soft-wrap at the window width, so blank
        // lines and line breaks read like the exported file.
        long pos = recon_scroll;
        for (int r = 0; r < body_h; r++) {
            int y = 1 + r;
            move(y, 0); clrtoeol();
            if (pos >= recon_len) continue;
            long end = recon_text_next(pos, cols);
            int x = 0;
            for (long idx = pos; idx < end; idx++) {
                if (recon_present[idx] && recon_buf[idx] == '\n') break;
                uint8_t b = recon_buf[idx];
                char c = !recon_present[idx] ? '?'
                       : (b >= 0x20 && b < 0x7F) ? (char) b
                       : (b == '\t') ? ' ' : '.';
                if (x < cols) mvaddch(y, x++, (chtype) c);
            }
            pos = end;
        }
    } else for (int r = 0; r < body_h; r++) {
        int y = 1 + r;
        move(y, 0); clrtoeol();
        long base = recon_scroll + (long) r * bpr;
        if (base >= recon_len) continue;
        if (payload_view == PV_HEX) {
            char line[128];
            int pos = snprintf(line, sizeof line, "%08lx  ", base);
            for (int i = 0; i < 16 && pos + 4 < (int) sizeof line; i++) {
                long idx = base + i;
                if (idx >= recon_len)        pos += snprintf(line + pos, sizeof line - pos, "   ");
                else if (recon_present[idx]) pos += snprintf(line + pos, sizeof line - pos, "%02x ", recon_buf[idx]);
                else                         pos += snprintf(line + pos, sizeof line - pos, "?? ");
            }
            if (pos + 1 < (int) sizeof line) line[pos++] = ' ';
            for (int i = 0; i < 16 && base + i < recon_len && pos + 1 < (int) sizeof line; i++) {
                long idx = base + i;
                uint8_t b = recon_buf[idx];
                line[pos++] = !recon_present[idx] ? '?'
                            : (b >= 0x20 && b < 0x7F) ? (char) b : '.';
            }
            line[pos] = '\0';
            mvaddnstr(y, 0, line, cols);
        } else {  // PV_BASE64
            char line[512];
            int pos = 0;
            for (int i = 0; i < bpr && base + i < recon_len
                            && pos + 4 < (int) sizeof line; i += 3) {
                long idx = base + i;
                int b0 = recon_buf[idx];
                int b1 = (idx + 1 < recon_len) ? recon_buf[idx + 1] : 0;
                int b2 = (idx + 2 < recon_len) ? recon_buf[idx + 2] : 0;
                uint32_t v = ((uint32_t) b0 << 16) | ((uint32_t) b1 << 8) | (uint32_t) b2;
                line[pos++] = B64[(v >> 18) & 0x3F];
                line[pos++] = B64[(v >> 12) & 0x3F];
                line[pos++] = (idx + 1 < recon_len) ? B64[(v >> 6) & 0x3F] : '=';
                line[pos++] = (idx + 2 < recon_len) ? B64[v & 0x3F]        : '=';
            }
            line[pos] = '\0';
            mvaddnstr(y, 0, line, cols);
        }
    }

    char fb[300];
    if (recon_status[0] != '\0') {
        snprintf(fb, sizeof fb, " %s", recon_status);
    } else {
        snprintf(fb, sizeof fb,
                 " v:view  e:export %s j/k PgUp/PgDn g/G:scroll  Esc:back"
                 "   (%ld gap byte%s)",
                 recon_is_cam ? " c:save-jpg " : "",
                 recon_gap_bytes, recon_gap_bytes == 1 ? "" : "s");
    }
    if (g_have_color) attron(COLOR_PAIR(PAIR_BAR)); else attron(A_REVERSE);
    move(rows_total - 1, 0); for (int i = 0; i < cols; i++) addch(' ');
    mvaddnstr(rows_total - 1, 0, fb, cols);
    if (g_have_color) attroff(COLOR_PAIR(PAIR_BAR)); else attroff(A_REVERSE);
}

// Write the reconstructed buffer to `path`. Records the outcome in
// recon_status (shown in the overlay footer). Returns 0 on success.
static int recon_export(const char *path)
{
    if (recon_buf == NULL || recon_len <= 0) {
        snprintf(recon_status, sizeof recon_status, "nothing to export");
        return -1;
    }
    FILE *f = fopen(path, "wb");
    if (f == NULL) {
        snprintf(recon_status, sizeof recon_status,
                 "export failed: %s: %s", path, strerror(errno));
        return -1;
    }
    size_t wrote = fwrite(recon_buf, 1, (size_t) recon_len, f);
    int ok = (wrote == (size_t) recon_len);
    if (fclose(f) != 0) ok = 0;
    if (!ok) {
        snprintf(recon_status, sizeof recon_status,
                 "export failed: short write to %s", path);
        return -1;
    }
    snprintf(recon_status, sizeof recon_status,
             "exported %ld bytes to %s%s", recon_len, path,
             recon_gap_bytes ? "  (gaps written as '?')" : "");
    return 0;
}

// Decode the JPEG out of a reassembled boom-camera file and write it to `path`.
// Gaps from lost packets are left at 0x00 so the image stays byte-aligned for a
// tolerant decoder. Records the outcome in recon_status. Returns 0 on success.
static int recon_save_cam_jpeg(const char *path)
{
    if (recon_buf == NULL || recon_len <= 0) {
        snprintf(recon_status, sizeof recon_status, "nothing to decode");
        return -1;
    }
    cam_jpeg_stats_t st = {0};
    long jlen = 0;
    uint8_t *jpg = cam_jpeg_decode(recon_buf, recon_len, 0x00, &st, &jlen);
    if (jpg == NULL) {
        snprintf(recon_status, sizeof recon_status,
                 "no camera sentences found -- not a boom-camera file?");
        return -1;
    }
    FILE *f = fopen(path, "wb");
    if (f == NULL) {
        snprintf(recon_status, sizeof recon_status,
                 "save failed: %s: %s", path, strerror(errno));
        free(jpg);
        return -1;
    }
    size_t wrote = fwrite(jpg, 1, (size_t) jlen, f);
    int ok = (wrote == (size_t) jlen);
    if (fclose(f) != 0) ok = 0;
    free(jpg);
    if (!ok) {
        snprintf(recon_status, sizeof recon_status,
                 "save failed: short write to %s", path);
        return -1;
    }
    double pct = st.image_bytes ? 100.0 * (double) st.recovered_bytes
                                       / (double) st.image_bytes : 0.0;
    snprintf(recon_status, sizeof recon_status,
             "saved JPEG %ld bytes to %s  (%ld/%ld sentences, %.0f%% recovered%s)",
             jlen, path, st.sentences_present, st.n_sentences, pct,
             st.header_supplied ? ", standard header" : "");
    return 0;
}

// Vim-modal filename prompt for the export. Opens in NORMAL mode over a
// centred box pre-filled with `buf`. i/a/I/A enter INSERT (h l 0 $ w b x and
// x are normal-mode motions/delete); Esc leaves INSERT to NORMAL, or cancels
// from NORMAL; Enter saves from either mode. Returns 1 (buf is the chosen
// name) on save, 0 on cancel.
enum { VM_NORMAL = 0, VM_INSERT };
static int prompt_export_filename(int rows_total, int cols, char *buf, size_t bufsz)
{
    long len = (long) strlen(buf);
    long cur = 0;
    int mode = VM_NORMAL;

    int bw = cols - 6; if (bw > 74) bw = 74; if (bw < 24) bw = 24;
    int bx = (cols - bw) / 2; if (bx < 0) bx = 0;
    int bh = 5;
    int by = (rows_total - bh) / 2; if (by < 1) by = 1;
    int field_y = by + 2;
    int field_x = bx + 4;            // after "| > "
    int field_w = bw - 6;
    if (field_w < 4) field_w = 4;

    nodelay(stdscr, FALSE);
    curs_set(1);
    int result = -1;
    while (result < 0) {
        // Box: clear interior, draw an ASCII border.
        for (int r = 0; r < bh; r++) { move(by + r, bx); for (int i = 0; i < bw; i++) addch(' '); }
        mvaddch(by, bx, '+'); mvaddch(by, bx + bw - 1, '+');
        mvaddch(by + bh - 1, bx, '+'); mvaddch(by + bh - 1, bx + bw - 1, '+');
        for (int i = 1; i < bw - 1; i++) { mvaddch(by, bx + i, '-'); mvaddch(by + bh - 1, bx + i, '-'); }
        for (int r = 1; r < bh - 1; r++) { mvaddch(by + r, bx, '|'); mvaddch(by + r, bx + bw - 1, '|'); }
        mvaddnstr(by + 1, bx + 2, "Export reconstructed file", bw - 4);
        char hint[96];
        snprintf(hint, sizeof hint, "%s  i/a edit  Esc %s  Enter save",
                 mode == VM_INSERT ? "-- INSERT --" : "   NORMAL   ",
                 mode == VM_INSERT ? "->normal" : "cancel");
        mvaddnstr(by + 3, bx + 2, hint, bw - 4);
        mvaddch(field_y, bx + 2, '>');
        long start = (cur > field_w - 1) ? cur - field_w + 1 : 0;
        for (int i = 0; i < field_w && start + i < len; i++)
            mvaddch(field_y, field_x + i, (chtype) buf[start + i]);
        move(field_y, field_x + (int) (cur - start));
        refresh();

        int ch = getch();
        if (ch == '\n' || ch == '\r' || ch == KEY_ENTER) { result = 1; break; }

        if (mode == VM_INSERT) {
            if (ch == 27) { mode = VM_NORMAL; if (cur > 0) cur--; continue; }
            if (ch == KEY_LEFT)  { if (cur > 0)   cur--; continue; }
            if (ch == KEY_RIGHT) { if (cur < len) cur++; continue; }
            if (ch == KEY_BACKSPACE || ch == 127 || ch == 8) {
                if (cur > 0) { memmove(buf + cur - 1, buf + cur, (size_t)(len - cur + 1)); cur--; len--; }
                continue;
            }
            if (ch == 23 /* Ctrl-W */) {
                int c = (int) cur;
                ui_tf_kill_word_back(buf, &c);
                cur = c; len = (long) strlen(buf);
                continue;
            }
            if (ch >= 0x20 && ch < 0x7F && len + 1 < (long) bufsz) {
                memmove(buf + cur + 1, buf + cur, (size_t)(len - cur + 1));
                buf[cur] = (char) ch; cur++; len++;
            }
            continue;
        }

        // NORMAL mode
        switch (ch) {
            case 27: result = 0; break;
            case 'i': mode = VM_INSERT; break;
            case 'a': if (cur < len) cur++; mode = VM_INSERT; break;
            case 'I': cur = 0; mode = VM_INSERT; break;
            case 'A': cur = len; mode = VM_INSERT; break;
            case 'h': case KEY_LEFT:  if (cur > 0) cur--; break;
            case 'l': case KEY_RIGHT: if (cur < len - 1) cur++; break;
            case '0': cur = 0; break;
            case '$': cur = (len > 0) ? len - 1 : 0; break;
            case 'x':
                if (cur < len) {
                    memmove(buf + cur, buf + cur + 1, (size_t)(len - cur));
                    len--;
                    if (cur >= len && cur > 0) cur--;
                }
                break;
            case 'w': {
                long i = cur;
                while (i < len &&  isalnum((unsigned char) buf[i])) i++;
                while (i < len && !isalnum((unsigned char) buf[i])) i++;
                cur = (i < len) ? i : (len > 0 ? len - 1 : 0);
                break;
            }
            case 'b': {
                long i = cur;
                if (i > 0) i--;
                while (i > 0 && !isalnum((unsigned char) buf[i]))   i--;
                while (i > 0 &&  isalnum((unsigned char) buf[i - 1])) i--;
                cur = i;
                break;
            }
            default: break;
        }
    }
    curs_set(0);
    nodelay(stdscr, TRUE);
    if (result == 1) buf[len] = '\0';
    return result == 1 ? 1 : 0;
}

// How many rows the detail pane would need to show all of row r: the
// separator, the header, the metadata lines, and the decoded body
// wrapped to the window's width. Used to decide the split between the
// list and the detail pane, so a packet with a long decoded body gets
// the room to show it. Two rows of payload dump are asked for on top,
// since a detail pane with no bytes at all in it reads as broken.
static int detail_rows_needed(const row_t *r, int cols)
{
    int n = 3;                                   // separator, header, metadata
    if (r->has_offset) n++;
    if (r->has_geom)   n++;
    if (strcmp(r->origin, "satnogs") == 0) n++;  // the station line
    int wrap_w = cols - 2;
    if (wrap_w < 1) wrap_w = 1;
    for (const char *p = r->summary; *p != '\0'; ) {
        const char *eol = strchr(p, '\n');
        int len = eol ? (int)(eol - p) : (int)strlen(p);
        n += (len / wrap_w) + 1;                 // a blank line still takes one
        if (eol == NULL) break;
        p = eol + 1;
    }
    return n + 2;
}

static void draw_detail(int top_y, int height, int cols)
{
    move(top_y, 0);
    clrtoeol();
    if (g_have_color) attron(A_DIM);
    for (int i = 0; i < cols; i++) mvaddch(top_y, i, '-');
    if (g_have_color) attroff(A_DIM);
    int y = top_y + 1;
    int max_y = top_y + height;
    if (n_rows == 0 || sel < 0 || sel >= n_rows) {
        for (int i = y; i < max_y; i++) {
            move(i, 0); clrtoeol();
        }
        if (n_rows == 0) {
            mvaddstr(y, 2, "(no packets match the current filter)");
        }
        return;
    }
    row_t *r = &rows[sel];

    // Header row in detail panel.
    char head[512];
    char ts_disp[40];
    format_ts(r->ts, show_local_time, ts_disp, sizeof ts_disp);
    // SatNOGS observation id (when applicable) goes right after origin so a
    // narrow terminal truncates the run id rather than this.
    char obs_field[40] = "";
    if (strcmp(r->origin, "satnogs") == 0) {
        const char *obs = satnogs_obs_id(r->session_dir);
        if (obs[0]) snprintf(obs_field, sizeof obs_field, "  obs=%s", obs);
    }
    snprintf(head, sizeof head,
             "id=%lld  ts=%s  type=%s  tool=%s  origin=%s%s  run=%s",
             (long long)r->id, ts_disp, r->type_name, r->tool,
             r->origin[0] ? r->origin : "-", obs_field, r->run);
    move(y, 0); clrtoeol();
    if (g_have_color) attron(A_BOLD);
    mvaddnstr(y, 2, head, cols - 2);
    if (g_have_color) attroff(A_BOLD);
    y++;

    // Metadata row.
    char meta[256];
    snprintf(meta, sizeof meta,
             "csp src=%d dst=%d dport=%d sport=%d prio=%d flags=0x%02x  "
             "rs=%d golay=%d hmac=%s crc=%s%s",
             r->csp_src, r->csp_dst, r->csp_dport, r->csp_sport,
             r->csp_prio, r->csp_flags,
             r->rs_errs, r->golay_errs,
             r->hmac_ok == 1 ? "ok" : r->hmac_ok == 0 ? "MISMATCH" : "off",
             r->crc_status == 1 ? "ok" : r->crc_status == 0 ? "MISMATCH" : "n/a",
             r->has_offset ? "" : "");
    move(y, 0); clrtoeol();
    mvaddnstr(y, 2, meta, cols - 2);
    y++;
    if (r->has_offset) {
        char ofs[64];
        snprintf(ofs, sizeof ofs, "audio_offset_s=%.3f", r->audio_offset_s);
        move(y, 0); clrtoeol();
        mvaddnstr(y, 2, ofs, cols - 2);
        y++;
    }
    if (r->has_geom) {
        char geom[256];
        int gp = 0;
        gp += snprintf(geom + gp, sizeof geom - gp, "geom:");
        // ASCII only: the degree sign is two UTF-8 bytes but one column,
        // and narrow ncurses (the default over SSH, where the locale
        // falls back to C/POSIX) counts bytes. That desyncs the
        // virtual-screen column accounting from the terminal, so the
        // diff-based refresh leaves stale tail content on the next
        // render — which made range= pick up trailing junk when
        // navigating between packets. Same fix as the bottom bar below.
        if (r->geom_az_valid)
            gp += snprintf(geom + gp, sizeof geom - gp, " az=%.2fdeg", r->geom_az_deg);
        if (r->geom_el_valid)
            gp += snprintf(geom + gp, sizeof geom - gp, " el=%.2fdeg", r->geom_el_deg);
        if (r->geom_range_valid)
            gp += snprintf(geom + gp, sizeof geom - gp, " range=%.1fkm", r->geom_range_km);
        if (r->geom_range_rate_valid)
            gp += snprintf(geom + gp, sizeof geom - gp, " rate=%+.3fkm/s", r->geom_range_rate_km_s);
        if (r->geom_doppler_valid)
            gp += snprintf(geom + gp, sizeof geom - gp, " doppler=%+.0fHz", r->geom_doppler_hz);
        move(y, 0); clrtoeol();
        mvaddnstr(y, 2, geom, cols - 2);
        y++;
    }
    // station line — always shown for a satnogs capture: the recording
    // station's name and coordinates come from the obs's meta.json.
    // Other origins have no meta.json to read, so they're skipped.
    if (strcmp(r->origin, "satnogs") == 0) {
        char st[256];
        if (station_cache_for(r->session_dir)) {
            snprintf(st, sizeof st,
                     "station: %s (id=%d) lat=%.4fdeg lng=%.4fdeg alt=%dm",
                     g_station_cache_name[0] ? g_station_cache_name : "?",
                     g_station_cache_id,
                     g_station_cache_lat, g_station_cache_lng,
                     (int)g_station_cache_alt);
        } else {
            const char *obs_id = satnogs_obs_id(r->session_dir);
            snprintf(st, sizeof st,
                     "station: (no meta.json for obs %.64s)",
                     obs_id[0] ? obs_id : "?");
        }
        move(y, 0); clrtoeol();
        mvaddnstr(y, 2, st, cols - 2);
        y++;
    }

    // Decoded body, line by line. Each logical line is wrapped across
    // as many physical rows as it needs rather than truncated at the
    // right edge — the tcmd_response text in particular routinely runs
    // past the screen width.
    //
    // When there is more of it than the pane can hold, the last row
    // says how much was left off rather than the text just stopping —
    // an extended beacon's block runs to twenty-odd lines and its ADCS
    // and attitude come at the end, so silently clipping would hide
    // exactly the part worth reading. draw_detail's caller sizes the
    // pane to fit where it can (see the layout in main).
    const char *p = r->summary;
    int wrap_w = cols - 2;
    if (wrap_w < 1) wrap_w = 1;
    // Where the line being drawn began. The note below goes on the last
    // row of the pane, covering whatever was drawn there, so that line
    // counts among the ones left off.
    const char *line_start = p;
    while (*p != '\0' && y < max_y) {
        line_start = p;
        const char *eol = strchr(p, '\n');
        int n = eol ? (int)(eol - p) : (int)strlen(p);
        int off = 0;
        do {
            int chunk = n - off;
            if (chunk > wrap_w) chunk = wrap_w;
            move(y, 0); clrtoeol();
            mvaddnstr(y, 2, p + off, chunk);
            y++;
            off += chunk;
        } while (off < n && y < max_y);
        if (!eol) { p += strlen(p); break; }
        p = eol + 1;
    }
    if (*p != '\0') {
        // The note lands on the pane's last row, so the line drawn
        // there is about to be covered: count it as left off too.
        if (y >= max_y) p = line_start;
        int left = 1;
        for (const char *q = p; *q != '\0'; q++) if (*q == '\n') left++;
        if (p[strlen(p) - 1] == '\n') left--;
        char note[80];
        snprintf(note, sizeof note,
                 "... %d more line%s of decoded body (a taller window shows them)",
                 left, left == 1 ? "" : "s");
        int ny = (y < max_y) ? y : max_y - 1;
        move(ny, 0); clrtoeol();
        if (g_have_color) attron(A_DIM);
        mvaddnstr(ny, 2, note, cols - 2);
        if (g_have_color) attroff(A_DIM);
        y = ny + 1;
    }

    // Payload dump filling the rest of the detail pane, in the operator's
    // chosen view mode (hex / ascii / base64; cycle with `v`).
    if (y < max_y - 1) {
        draw_payload(r, &y, max_y, cols);
    }
    while (y < max_y) {
        move(y, 0); clrtoeol(); y++;
    }
}

static void draw_bottom_bar(int cols, int rows_total, int searching)
{
    if (g_have_color) attron(COLOR_PAIR(PAIR_BAR));
    else              attron(A_REVERSE);
    move(rows_total - 1, 0);
    for (int i = 0; i < cols; i++) addch(' ');
    // ASCII only — narrow ncurses' mvaddnstr counts bytes while the
    // terminal renders columns, so multi-byte chars cause stale tail
    // content on the next render.
    const char *hint;
    if (searching) {
        hint = " enter accept   esc cancel   backspace edits ";
    } else if (in_group) {
        hint = " esc/left/bksp back   up/down scroll   r reload   l utc/lt   v view   q quit ";
    } else {
        hint = " q quit   up/down scroll   g/G newest/oldest   enter group   t type   o origin   / search   l utc/lt   v view   r reload ";
    }
    mvaddnstr(rows_total - 1, 0, hint, cols);
    if (g_have_color) attroff(COLOR_PAIR(PAIR_BAR));
    else              attroff(A_REVERSE);
}

static double monotonic_seconds(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

// Modal LIKE-search prompt. Reads a line into like_text, returns 1 if
// the user accepted (Enter) or 0 if cancelled (Esc). Blocks input
// during the prompt — fine since the rest of the UI is read-only and
// the operator's full attention is on the line editor.
static int prompt_search(int rows_total, int cols)
{
    char buf[sizeof like_text];
    snprintf(buf, sizeof buf, "%s", like_text);
    size_t len = strlen(buf);
    nodelay(stdscr, FALSE);
    curs_set(1);
    while (1) {
        if (g_have_color) attron(COLOR_PAIR(PAIR_BAR));
        else              attron(A_REVERSE);
        move(rows_total - 1, 0);
        for (int i = 0; i < cols; i++) addch(' ');
        char line[256];
        snprintf(line, sizeof line, " /%s", buf);
        mvaddnstr(rows_total - 1, 0, line, cols);
        if (g_have_color) attroff(COLOR_PAIR(PAIR_BAR));
        else              attroff(A_REVERSE);
        move(rows_total - 1, 2 + (int)len);
        refresh();

        int ch = getch();
        if (ch == '\n' || ch == '\r' || ch == KEY_ENTER) {
            snprintf(like_text, sizeof like_text, "%s", buf);
            curs_set(0); nodelay(stdscr, TRUE);
            return 1;
        }
        if (ch == 27) {
            // Esc — cancel without changing like_text.
            curs_set(0); nodelay(stdscr, TRUE);
            return 0;
        }
        if (ch == KEY_BACKSPACE || ch == 127 || ch == 8) {
            if (len > 0) buf[--len] = '\0';
        } else if (ch == 23 /* Ctrl-W */) {
            int c = (int) len;
            ui_tf_kill_word_back(buf, &c);
            len = strlen(buf);
        } else if (ch >= 0x20 && ch < 0x7F && len + 1 < sizeof buf) {
            buf[len++] = (char)ch;
            buf[len] = '\0';
        }
        // Anything else: ignore.
    }
}

// Parsed command-line configuration. parse_args() fills this; main() reads it.
typedef struct {
    const char *db_path;
} pbr_args_t;

// Option column width: the widest label below ("--db=<path>") + a small
// margin. See src/cli/argparse.h for the parse_args convention.
#define OPTW 13

// Parse argv into *a (help == 0), or print one right-aligned help line per
// option and return (help != 0). Each option is one self-contained block whose
// test carries "|| help", so help mode falls through and prints them all.
static int parse_args(pbr_args_t *a, int argc, char **argv, int help)
{
    int ntokens = help ? 1 : argc - 1;
    for (int t = 0; t < ntokens; ++t) {
        const char *arg = help ? "" : argv[t + 1];
        int matched = 0;

        if (strcmp(arg, "--help") == 0 || help) {
            if (help) parse_help_line(OPTW, "--help", "show this help and exit");
            else { parse_args(a, argc, argv, HELP_BRIEF); return PARSE_HELP; }
            matched = 1;
        }
        if (strcmp(arg, "--help-full") == 0 || help) {
            if (help) parse_help_line(OPTW, "--help-full", "this help plus the key-binding reference");
            else { parse_args(a, argc, argv, HELP_FULL); return PARSE_HELP; }
            matched = 1;
        }
        if (starts_with(arg, "--db=") || help) {
            if (help) parse_help_line(OPTW, "--db=<path>", "packet DB path (default $SSO_PACKET_DB, else <root>/packet_db.sqlite)");
            else a->db_path = arg + 5;
            matched = 1;
        }

        if (!matched && !help) {
            // Original behaviour: any unrecognized argument prints usage to
            // stderr and fails. The only option is --db=; anything else lands
            // here.
            fprintf(stderr, "usage: %s [--db=<path>]\n", argv[0]);
            return PARSE_ERROR;
        }
    }
    // --help-full appends the key-binding reference (was in the old usage()).
    if (help >= HELP_FULL) {
        printf("\nKeys:\n"
               "  q | Q | Esc      quit (in the command group, step back to the list)\n"
               "  arrows / PgUp / PgDn / Home / End   scroll the list\n"
               "  Enter            bulk_file: open the reconstructed-file viewer -\n"
               "                   the pass's chunks reassembled by file_offset, with\n"
               "                   any missing bytes shown as '?'. tcmd_response:\n"
               "                   open the command group (every packet sharing that\n"
               "                   command's ts_sent, then same-run log/bulk_file in\n"
               "                   the following window - a time heuristic); pressing\n"
               "                   Enter again on a response reassembles its\n"
               "                   fragments. Esc / Left / Backspace step back.\n"
               "  (in the reconstruction view)\n"
               "    v              cycle hex / ascii / base64\n"
               "    j k PgUp PgDn g G   scroll\n"
               "    e              export the reconstructed bytes to a file. A\n"
               "                   vim-modal prompt offers an editable name: i/a to\n"
               "                   edit, Esc to leave insert (then Esc to cancel),\n"
               "                   Enter saves from either mode.\n"
               "    c              boom-camera files only (those starting with\n"
               "                   START_CAM): decode the JPEG they carry and save it\n"
               "                   (offered as fs_boomcam_<date>_<time>.jpg). Lost\n"
               "                   packets leave gaps a tolerant viewer skips past.\n"
               "    Esc / q        back to the list\n"
               "  r                reload (rebuilds the group when one is open)\n"
               "  t / T            cycle type filter (all -> beacon -> tcmd_response\n"
               "                   -> log -> bulk_file -> all; T cycles backward)\n"
               "  o                cycle capture-origin filter (all -> cts_ground\n"
               "                   -> satnogs -> all)\n"
               "  /                start a search. Substring-matches the\n"
               "                   firmware-interpreted text and also matches the\n"
               "                   capture's SatNOGS observation id, so a number\n"
               "                   finds both. Enter applies, Esc cancels.\n"
               "  l                toggle timestamp display: UTC (storage) <-> local\n"
               "  v                cycle the detail-pane payload view: hex -> ascii\n"
               "                   -> base64. A bulk_file's ascii/base64 views show\n"
               "                   the file data (after the 5-byte type+offset\n"
               "                   header); hex always shows the whole payload.\n"
               "\n"
               "For a satnogs capture the detail panel always shows a\n"
               "'station:' line with the recording station's name and\n"
               "coordinates, read from <session>/satnogs_<id>.meta.json.\n");
    }
    return PARSE_OK;
}

// -V / --version support (commit baked in at build time).
#include "sso_version.h"

int main(int argc, char **argv)
{
    if (sso_version_handle(argc, argv, "packet_browser")) return 0;
    pbr_args_t cfg = {0};
    switch (parse_args(&cfg, argc, argv, HELP_OFF)) {
        case PARSE_HELP:  return 0;
        case PARSE_ERROR: return 1;
    }
    const char *db_path = cfg.db_path;

    char default_db[1024];
    if (db_path == NULL) {
        if (packet_db_default_path(default_db, sizeof default_db) != 0) {
            fprintf(stderr, "packet_browser: cannot resolve default DB path "
                    "(set $SSO_PACKET_DB or pass --db=<path>)\n");
            return 1;
        }
        db_path = default_db;
    }

    sqlite3 *db = NULL;
    // Open RW (not READONLY) so SQLite can create/mmap the -shm and -wal
    // sidecar files. Under READONLY a WAL database silently falls back to
    // "rollback-journal emulation", whose SHARED read lock blocks the
    // writer (simple_sat_ops) and causes its inserts to time out with
    // "database is locked". We never issue any UPDATE/INSERT/DELETE here.
    if (sqlite3_open_v2(db_path, &db,
                        SQLITE_OPEN_READWRITE, NULL) != SQLITE_OK) {
        fprintf(stderr, "packet_browser: open(%s) failed: %s\n",
                db_path, db ? sqlite3_errmsg(db) : "?");
        if (db) sqlite3_close(db);
        return 1;
    }
    sqlite3_busy_timeout(db, 5000);

    if (initscr() == NULL) {
        sqlite3_close(db);
        fprintf(stderr, "packet_browser: ncurses initscr failed\n");
        return 1;
    }
    cbreak();
    noecho();
    nonl();
    keypad(stdscr, TRUE);
    nodelay(stdscr, TRUE);
    // A row is selected on the button press. mouseinterval(0) turns off
    // ncurses' click detection, so the press arrives at once rather than
    // after a wait to see whether it becomes a click.
    mousemask(BUTTON1_PRESSED | WHEEL_UP | WHEEL_DOWN, NULL);
    mouseinterval(0);
    // A lone Esc is also the first byte of every arrow/function-key
    // escape sequence, so ncurses waits ESCDELAY (default 1000 ms) for a
    // continuation before reporting a bare Esc. That made Esc-to-back /
    // Esc-to-quit feel sluggish next to an instant 'q'. 25 ms is long
    // enough for a local or SSH terminal to deliver the rest of a real
    // escape sequence, short enough that a deliberate Esc feels immediate.
    set_escdelay(25);
    curs_set(0);
    if (has_colors()) {
        start_color();
        use_default_colors();
        // Selection background: prefer a mid-tone gray from the
        // xterm 256-colour ramp (index 240 ~ Grey35) when the
        // terminal supports it; fall back to COLOR_WHITE on
        // 8/16-colour terminals where there's no gray slot.
        short sel_bg = (COLORS >= 256) ? 240 : COLOR_WHITE;
        short ext_fg = (COLORS >= 256) ? 111 : COLOR_BLUE;
        init_pair(PAIR_BAR,    COLOR_WHITE,   COLOR_BLUE);
        init_pair(PAIR_BEACON, COLOR_CYAN,    -1);
        // The extended beacon reads as a beacon but is a different
        // packet, so it gets a neighbouring colour rather than a
        // contrasting one: a light steel blue from the 256-colour ramp
        // where there is one, since plain COLOR_BLUE is too dark to
        // read on the black background most terminals come with.
        init_pair(PAIR_BEACON_EXT, ext_fg, -1);
        init_pair(PAIR_TCMD,   COLOR_YELLOW,  -1);
        init_pair(PAIR_LOG,    COLOR_GREEN,   -1);
        init_pair(PAIR_BULK,   COLOR_MAGENTA, -1);
        init_pair(PAIR_ERROR,  COLOR_RED,     -1);
        init_pair(PAIR_SEL,        COLOR_WHITE,   sel_bg);
        init_pair(PAIR_SEL_ERR,    COLOR_RED,     sel_bg);
        // Per-type selection pairs preserve the row's type-colour
        // foreground while applying the highlight background.
        init_pair(PAIR_SEL_BEACON, COLOR_CYAN,    sel_bg);
        init_pair(PAIR_SEL_BEACON_EXT, ext_fg, sel_bg);
        init_pair(PAIR_SEL_TCMD,   COLOR_YELLOW,  sel_bg);
        init_pair(PAIR_SEL_LOG,    COLOR_GREEN,   sel_bg);
        init_pair(PAIR_SEL_BULK,   COLOR_MAGENTA, sel_bg);
        g_have_color = 1;
    }

    run_query(db);
    double last_query = monotonic_seconds();
    int quit = 0;
    while (!quit) {
        int rows_total = LINES;
        int cols       = COLS;
        int header_h   = 1;
        int footer_h   = 1;
        int avail      = rows_total - header_h - footer_h;
        if (avail < 6) avail = 6;
        int list_h     = avail / 2;
        if (list_h < 4) list_h = 4;
        // An even split suits most packets, whose decoded body is a
        // line or eight. An extended beacon's runs to twenty-odd, and
        // its ADCS state and attitude come last, so on an ordinary
        // terminal an even split would cut off the part worth reading.
        // Give the detail pane what it needs for the selected row, down
        // to leaving the list its own minimum — enough rows to still
        // browse by, so a long packet cannot squeeze the list away.
        if (n_rows > 0 && sel >= 0 && sel < n_rows) {
            int want = detail_rows_needed(&rows[sel], cols);
            if (want > avail - list_h) {
                const int list_floor = (avail >= 20) ? 8 : 4;
                int give = avail - want;
                if (give < list_floor) give = list_floor;
                if (give < list_h) list_h = give;
            }
        }
        int detail_top = header_h + list_h;
        int detail_h   = rows_total - footer_h - detail_top;

        erase();
        if (in_recon) {
            draw_recon(rows_total, cols);
        } else {
            draw_top_bar(cols);
            draw_list(header_h, list_h, cols);
            draw_detail(detail_top, detail_h, cols);
            draw_bottom_bar(cols, rows_total, /*searching=*/0);
        }
        refresh();

        timeout(250);
        int ch = getch();
        if (ch != ERR && in_recon) {
            // Reconstruction overlay keys: scroll the reassembled buffer,
            // toggle the view (v), export (e), step back (Esc/q/h/Left).
            int body_h = rows_total - 2; if (body_h < 1) body_h = 1;
            int bpr  = recon_bpr(cols);
            int page = (body_h - 1 > 0) ? body_h - 1 : 1;
            int half = (body_h / 2 > 0) ? body_h / 2 : 1;
            if (ch != 'e' && ch != 'c') recon_status[0] = '\0';
            switch (ch) {
            case 'q': case 27: case KEY_LEFT: case KEY_BACKSPACE:
            case 127: case 8: case 'h':   leave_recon();                  break;
            case 'v': payload_view = (payload_view + 1) % 3;              break;
            case KEY_DOWN:  case 'j':
                if (payload_view == PV_ASCII) recon_scroll = recon_text_next(recon_scroll, cols);
                else recon_scroll += bpr;
                break;
            case KEY_UP:    case 'k':
                if (payload_view == PV_ASCII) recon_scroll = recon_text_prev(recon_scroll, cols);
                else recon_scroll -= bpr;
                break;
            case KEY_NPAGE: case 6:
                if (payload_view == PV_ASCII) { for (int i = 0; i < page; i++) recon_scroll = recon_text_next(recon_scroll, cols); }
                else recon_scroll += (long) bpr * page;
                break;
            case KEY_PPAGE: case 2:
                if (payload_view == PV_ASCII) { for (int i = 0; i < page; i++) recon_scroll = recon_text_prev(recon_scroll, cols); }
                else recon_scroll -= (long) bpr * page;
                break;
            case 4:
                if (payload_view == PV_ASCII) { for (int i = 0; i < half; i++) recon_scroll = recon_text_next(recon_scroll, cols); }
                else recon_scroll += (long) bpr * half;
                break;
            case 21:
                if (payload_view == PV_ASCII) { for (int i = 0; i < half; i++) recon_scroll = recon_text_prev(recon_scroll, cols); }
                else recon_scroll -= (long) bpr * half;
                break;
            case 'g': case KEY_HOME:  recon_scroll = 0;                  break;
            case 'G': case KEY_END:   recon_scroll = recon_len;          break;
            case KEY_MOUSE: {
                MEVENT mevent;
                if (getmouse(&mevent) == OK) {
                    if (mevent.bstate & WHEEL_UP) {
                        for (int i = 0; i < WHEEL_LINES; i++) {
                            if (payload_view == PV_ASCII) recon_scroll = recon_text_prev(recon_scroll, cols);
                            else recon_scroll -= bpr;
                        }
                    } else if (mevent.bstate & WHEEL_DOWN) {
                        for (int i = 0; i < WHEEL_LINES; i++) {
                            if (payload_view == PV_ASCII) recon_scroll = recon_text_next(recon_scroll, cols);
                            else recon_scroll += bpr;
                        }
                    }
                }
                break;
            }
            case 'e': {
                char nm[256];
                snprintf(nm, sizeof nm, "%s", recon_name);
                if (prompt_export_filename(rows_total, cols, nm, sizeof nm)
                    && nm[0] != '\0')
                    recon_export(nm);
                break;
            }
            case 'c': {
                // Decode + save the JPEG carried by a boom-camera bulk_file.
                if (!recon_is_cam) {
                    snprintf(recon_status, sizeof recon_status,
                             "not a boom-camera file (no START_CAM header)");
                    break;
                }
                char nm[256];
                snprintf(nm, sizeof nm, "%s", recon_cam_name);
                if (prompt_export_filename(rows_total, cols, nm, sizeof nm)
                    && nm[0] != '\0')
                    recon_save_cam_jpeg(nm);
                break;
            }
            default: break;
            }
            if (recon_scroll < 0) recon_scroll = 0;
        } else if (ch != ERR) {
            switch (ch) {
            case 'q': case 'Q':
                // In the sub-view, q steps back to the main list; in the
                // main list it quits (Esc/Left/Backspace also step back).
                if (in_group) leave_group(); else quit = 1;
                break;
            case 27: case KEY_LEFT: case KEY_BACKSPACE: case 127: case 8:
            case 'h':
                if (in_group) leave_group();
                else if (ch == 27) quit = 1;
                break;
            case '\n': case '\r': case KEY_ENTER: case KEY_RIGHT:
                // Enter / Right: a bulk_file opens the reconstructed-file
                // viewer; a tcmd_response opens its command group, and Enter
                // again inside the group reassembles the full response.
                // No-op on other rows.
                if (rows[sel].packet_type == BULK_FILE_PACKET_TYPE)
                    enter_recon(db);
                else if (rows[sel].packet_type == TCMD_RESP_PACKET_TYPE) {
                    if (in_group) enter_recon(db);
                    else          enter_group(db);
                }
                break;
            case KEY_UP:   case 'k': if (sel > 0) sel--; break;
            case KEY_DOWN: case 'j': if (sel < n_rows - 1) sel++; break;
            case KEY_PPAGE:
            case 2:  // Ctrl-B — vim page up
                sel -= list_h - 1;
                if (sel < 0) sel = 0;
                break;
            case KEY_NPAGE:
            case 6:  // Ctrl-F — vim page down
                sel += list_h - 1;
                if (sel >= n_rows) sel = n_rows - 1;
                if (sel < 0) sel = 0;
                break;
            case 4:  // Ctrl-D — half page down
                sel += (list_h - 1) / 2;
                if (sel >= n_rows) sel = n_rows - 1;
                if (sel < 0) sel = 0;
                break;
            case 21: // Ctrl-U — half page up
                sel -= (list_h - 1) / 2;
                if (sel < 0) sel = 0;
                break;
            case 5:  // Ctrl-E — scroll viewport down (keep sel in view)
                if (top < n_rows - 1) {
                    top++;
                    if (sel < top) sel = top;
                }
                break;
            case 25: // Ctrl-Y — scroll viewport up
                if (top > 0) {
                    top--;
                    int data_h = list_h - 1;
                    if (sel >= top + data_h) sel = top + data_h - 1;
                }
                break;
            case 'H': {  // top of viewport
                int data_h = list_h - 1;
                (void) data_h;
                sel = top;
                if (sel >= n_rows) sel = n_rows - 1;
                if (sel < 0) sel = 0;
                break;
            }
            case 'M': {  // middle of viewport
                int data_h = list_h - 1;
                sel = top + data_h / 2;
                if (sel >= n_rows) sel = n_rows - 1;
                if (sel < 0) sel = 0;
                break;
            }
            case KEY_HOME: case 'g':
                // In the main list, the newest packet of all, not just
                // the first row of the window.
                if (!in_group && win_anchored) {
                    window_to_newest(db);
                    last_query = monotonic_seconds();
                }
                sel = 0;
                break;
            case KEY_END:  case 'G':
                // In the main list, the oldest packet of all.
                if (!in_group && win_more_older) {
                    window_to_oldest(db);
                    last_query = monotonic_seconds();
                }
                sel = n_rows > 0 ? n_rows - 1 : 0;
                break;
            case 'z': {
                // vim z-prefix: zz center, zt top, zb bottom (of viewport).
                // Brief blocking wait so the next keystroke is captured;
                // restore non-blocking mode afterwards.
                timeout(500);
                int next = getch();
                timeout(0);
                int data_h = list_h - 1;
                if (data_h < 1) break;
                if (next == 'z') {
                    top = sel - data_h / 2;
                } else if (next == 't') {
                    top = sel;
                } else if (next == 'b') {
                    top = sel - data_h + 1;
                } else {
                    break;
                }
                if (top < 0) top = 0;
                if (top > n_rows - 1) top = n_rows > 0 ? n_rows - 1 : 0;
                break;
            }
            case 'r': case 'R': case 18: // Ctrl-R
                // Reload: rebuild the group in the sub-view, else re-run
                // the main filter query.
                if (in_group) build_group(db);
                else { run_query(db); last_query = monotonic_seconds(); }
                break;
            case 't':
                // Filter cycles only apply to the main list — the
                // sub-view deliberately ignores filters.
                if (in_group) break;
                type_idx = (type_idx + 1) % TYPE_CYCLE_N;
                window_to_newest(db);
                last_query = monotonic_seconds();
                break;
            case 'T':
                // Same type-filter cycle as 't', but the other way round.
                if (in_group) break;
                type_idx = (type_idx + TYPE_CYCLE_N - 1) % TYPE_CYCLE_N;
                window_to_newest(db);
                last_query = monotonic_seconds();
                break;
            case 'o': case 'O':
                if (in_group) break;
                origin_idx = (origin_idx + 1) % ORIGIN_CYCLE_N;
                window_to_newest(db);
                last_query = monotonic_seconds();
                break;
            case 'e': case 'E':
                // Toggle hiding erroneous decodes. Filters apply to the
                // main list only — the sub-view ignores them.
                if (in_group) break;
                hide_errors = !hide_errors;
                window_to_newest(db);
                last_query = monotonic_seconds();
                break;
            case 'l':
                show_local_time = !show_local_time;
                break;
            case 'v':
                // Cycle the detail-pane payload view: hex -> ascii ->
                // base64. Applies to every row; a bulk_file's ascii /
                // base64 views show the file data after the 5-byte
                // header. No requery — the next redraw renders the mode.
                payload_view = (payload_view + 1) % 3;
                break;
            case 'L': {  // bottom of viewport (vim convention)
                int data_h = list_h - 1;
                sel = top + data_h - 1;
                if (sel >= n_rows) sel = n_rows - 1;
                if (sel < 0) sel = 0;
                break;
            }
            case '/':
                if (in_group) break;  // search applies to the main list only
                if (prompt_search(rows_total, cols)) {
                    window_to_newest(db);
                    last_query = monotonic_seconds();
                }
                break;
            case KEY_RESIZE:
                // ncurses already updated LINES/COLS; the next loop
                // iteration redraws.
                break;
            case KEY_MOUSE: {
                MEVENT mevent;
                if (getmouse(&mevent) == OK) {
                    int data_top = header_h + 1;
                    int data_h   = list_h - 1;
                    if (mevent.bstate & (WHEEL_UP | WHEEL_DOWN)) {
                        // Wheel scroll moves the viewport, keeping sel
                        // clamped into it (same convention as Ctrl-E/Ctrl-Y).
                        if (mevent.bstate & WHEEL_UP) {
                            for (int i = 0; i < WHEEL_LINES && top > 0; i++) {
                                top--;
                                if (sel >= top + data_h) sel = top + data_h - 1;
                            }
                        } else {
                            for (int i = 0; i < WHEEL_LINES && top < n_rows - 1; i++) {
                                top++;
                                if (sel < top) sel = top;
                            }
                        }
                    } else if ((mevent.bstate & BUTTON1_PRESSED)
                               && mevent.y >= data_top && mevent.y < data_top + data_h) {
                        int ridx = top + (mevent.y - data_top);
                        if (ridx >= 0 && ridx < n_rows) {
                            sel = ridx;
                        }
                    }
                }
                break;
            }
            }
        }

        // Whatever moved the selection, bring in more of the list when
        // it nears an end of the window.
        if (!in_group && !in_recon && window_follow_selection(db))
            last_query = monotonic_seconds();

        // 1 Hz auto-poll so live decodes from a running receiver appear
        // without manual reload. The dedup in the DB means we always
        // see the same rows in the same order. Suspended while the
        // command-group sub-view is up so it doesn't clobber group_rows
        // (and so the parked main view stays put for an instant return).
        // While the window is away from the newest packet it re-reads the
        // same stretch, and new arrivals wait above it.
        double now = monotonic_seconds();
        if (!in_group && !in_recon && now - last_query >= 1.0) {
            run_query(db);
            last_query = now;
        }
    }

    endwin();
    // Free both backing stores. While the sub-view is up the main store
    // still holds its parked rows; in the main view group_rows was freed
    // on the last leave_group (group_n == 0). free(NULL) is safe either way.
    free_rows(main_rows, in_group ? main_n : n_rows);
    free_rows(group_rows, group_n);
    recon_free();
    sqlite3_close(db);
    return 0;
}

#endif
