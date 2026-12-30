/*

    Simple Satellite Operations  utils/frontiersat_camera_viewer.c

    A small raylib GUI for looking at FrontierSat's boom-camera pictures
    straight out of the packet DB. The left panel lists captures -- one row per
    picture the camera took -- and the right panel shows that picture. Each
    picture is usually downlinked over several passes, and this tool merges all
    of them back into one image before decoding it.

    Camera files (see cam_jpeg.h): the flight firmware writes a capture to a
    file that starts with the text header "START_CAM:\n" and then a run of
    fixed 67-byte camera sentences, "@IIIITTTThhh...hh\r\n", where IIII is the
    sentence index, TTTT the sentence count, and the 56 hex digits are 28 bytes
    of JPEG. So sentence k always begins at file offset 11 + 67k.

    Finding the camera packets: a download arrives as bulk_file packets, each
    carrying 195 file bytes at a stated file offset, mixed in with every other
    file the satellite sent (science data, logs). Rather than guess which
    download a packet belongs to from its timing, we test each packet against
    the camera-file layout: a packet is camera data when its '@' characters sit
    at file offsets 11 + 67k and its bytes are almost all hex digits. That test
    keeps the real camera packets and rejects the badly decoded ones whose
    "START_CAM:" header survived but whose body is mush.

    Grouping (captures, not downloads): the camera packets are first split into
    download sessions by reception time, and again wherever the sentence count
    the packets declare changes -- one picture's download straight after
    another's, as on 2026-10-22 at 23:22, when the 15:07 picture's packets were
    filed under the 15:44 picture's. Then sessions of the SAME picture are
    merged. Two sessions are the same picture when the bytes they both carry
    agree -- different pictures disagree on about four bytes in five, the same
    picture on at most one in five (its only disagreements come from packets
    Reed-Solomon could not correct) -- or when the ground station's command log
    shows both were downloads of the same file on the satellite. The command
    log covers the case content cannot: a follow-up pass that re-fetches only
    the byte ranges the first pass missed shares no bytes with it at all.

    Merging matters: on the current store it takes seven of the nine pictures
    to every byte recovered, where the best single pass had left holes.

    Pictures made into JPEGs on board: from 2026-11-17 the capture is run by
    a stored blob (blobs/camera_capture_v2.blob) that, besides the .img file
    above, writes the same picture as an ordinary JPEG beside it --
    camera/2026-11/2026-11-29_080016Z.jpg next to ...080016Z.img -- with an
    EXIF header naming the blob, the capture time and the attitude. From
    2026-11-19 that .jpg is what the team downloads. Its bytes are binary, so
    nothing in a packet says which picture it belongs to, and these packets
    are given to a file by when they arrived instead: each goes to the newest
    logged download command, of any file, that could have sent it by then --
    begun no more than a few seconds before its @tsexec (the satellite's
    clock runs fast), and not yet as far into its file as the packet is,
    the firmware sending about five packets a second. The satellite's reply
    to each download states the file's length, which bounds the offsets a
    packet may claim. Every download of one file is merged by its name, and
    each byte takes the value most of its copies carry, the clean copies
    outvoting the damaged ones. The tables after the EXIF segment are the
    same standard header the .img pictures carry, and are put back the same
    way when they came down damaged.

    Of the nine pictures downloaded this way to 2026-12-01, the six this
    rebuilds whole and undamaged match, byte for byte, the SHA-256 checksum
    the satellite reported for each -- the test that corroborates the
    timing rule. Two more are whole but their EXIF text or one block of the
    picture came down only damaged, and one is only 58% downloaded.

    A picture whose first sentences never arrived has no JPEG header, but
    every picture so far has had the same one, so the decoder (cam_jpeg.c)
    puts that standard header in and the picture still shows. The info line
    under the picture then reads "standard header". The 2026-10-22 15:44
    picture was the first that needed it.

    The command log (the sent_tcmd table) also names the file on the satellite
    and, through the camera_capture command that made it, when the picture was
    taken -- which the file itself does not record. Both are best-effort: a
    download commanded from another ground station leaves the row unlabelled.
    The times are when each command was set to run on board (its @tsexec), not
    when it went up: from 2026-10-29 the agendas went up hours ahead, and
    dating pictures by the upload put the globe on the wrong side of the
    Earth, lit for the wrong hour.

    Looking at the picture: scroll or pinch over it to zoom, and drag it to
    move it around. Zoom starts at -- and never goes below -- the whole picture
    fitted to the pane, so scrolling back out always lands on the whole picture
    again, and a picture bigger than the pane cannot be dragged off the edge.

    Brightness: a cycles the range of levels the picture is drawn over --
    the full 0 to 255 as received, autoscaled to the picture's own 1st to
    99th brightness percentiles, or set by hand. z and x lower and raise the
    darkest level shown, c and v the brightest (shift for eight levels at a
    time); they switch to the range set by hand, starting from the one on
    show. Each picture keeps its own hand-set range, in the state file below.
    A GPU shader does the mapping, so a change shows at once.

    Where it was taken: under the capture list is the Earth (utils/sat_globe.c,
    the same panel mpi_viewer carries), NASA's Blue Marble wrapped on a sphere
    and lit from where the Sun actually stood at that moment, so a picture taken
    over the night side has a dark Earth under it. Five minutes of ground track
    either side of the moment is drawn across it, with a dot on the point the
    satellite was over. Drag the globe to turn it, press with two fingers and
    slide to turn it about the satellite, scroll to zoom, g to put it back. When
    no camera_capture command is on record the capture time is not known, and
    the globe falls back to where the satellite was when the picture was first
    downloaded -- a different place entirely, which the panel's heading says.
    When the picture's own header, or else an extended beacon or ADCS log
    record near the moment, carries an attitude, p outlines on the globe the
    patch of ground the picture covered: the camera's field of view projected
    from the satellite along the way it was facing.

    The list runs newest picture first. f tags the picture on show as a
    favourite (a gold star in the list and after the title), and shift-F
    switches the list between every picture and the favourites alone. The
    favourites, that switch, the hand-set brightness ranges, and the picture
    last looked at are kept in
    ~/.local/state/simple_sat_ops/frontiersat_camera_viewer.state, so the next
    run opens where this one left off. Pictures are remembered by the moment
    they belong to (the stamp their exported JPEG is named with), not by their
    place in the list, so a new picture arriving at the top moves nothing.

    Enter puts the picture on the whole screen, by itself: no list, globe or
    panel, the menu bar and Dock hidden on macOS, and the display left at
    its own resolution. Up and Down still change picture, and zooming,
    dragging and the filters work as in the window. Which picture it is
    shows along the bottom for a few seconds after it comes up. Enter or Esc
    goes back to the window.

    Read-only on the DB. Press F5 to re-read it and rebuild the capture list.

    The cache: a picture taken (or, with no capture command on record, first
    downloaded) more than a week ago is not put together again at every
    start. It is kept, as built, in
    ~/.cache/simple_sat_ops/frontiersat_camera_viewer.cache
    (utils/viewer_cache.h has the rules), and only the rest is rebuilt, from
    the last week or so of packets and whatever the DB has gained since the
    cache was written. A JPEG made on board goes into the cache sooner, at
    the first start after it has come down complete: every byte of the
    length the satellite reported, each from a packet that arrived clean,
    but for the standard header's tables, which are put in whole anyway.
    Nothing a later download brings can change it, and its packets are not
    read again. A download of an old picture that comes in later is
    not folded in by itself: the info panel says how many such downloads it
    has left out, and shift-F5 (or --rebuild-cache) rebuilds every picture
    from the whole DB and writes the cache afresh. The attitudes keep a cache
    of their own beside it, by the same rules. A new build of the viewer
    starts with a full rebuild, and deleting the cache files is always safe.

    Usage:
      frontiersat_camera_viewer [--db=<packet_db.sqlite>] [--rebuild-cache]

    With no --db the default store is used ($SSO_PACKET_DB, else the
    FrontierSat root's packet_db.sqlite).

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
#include <rlgl.h>

#include "beacon_attitude.h"
#include "bulk_size.h"
#include "cam_jpeg.h"
#include "packet_db.h"
#include "sat_globe.h"
#include "sso_paths.h"
#include "sso_version.h"
#include "viewer_cache.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef WITH_SQLITE3
int main(int argc, char **argv)
{
    if (sso_version_handle(argc, argv, "frontiersat_camera_viewer")) return 0;
    (void)argc; (void)argv;
    fprintf(stderr,
            "frontiersat_camera_viewer: built without sqlite3 support. Install\n"
            "libsqlite3-dev (or `brew install sqlite`) and rebuild.\n");
    return 1;
}
#else

#include <sqlite3.h>

#ifdef __APPLE__
// Trackpad pinch arrives as NSEventTypeMagnify, which raylib/GLFW don't
// forward. utils/pinch_macos.m installs an NSEvent local monitor that
// accumulates magnification deltas into this global; we read & reset it
// each frame.
extern float g_sso_pinch_delta;
extern void  sso_install_pinch_monitor(void);
// utils/fullscreen_macos.m: the menu bar and the Dock hidden over a
// borderless window the size of the screen, or shown again.
extern void  sso_set_fullscreen_presentation(void *nswindow, int on);
#endif

// Bulk-file packet geometry (mirrors cam_reconstruct.c / mpi_viewer.c). A
// bulk_file payload is [packet_type:1][file_offset:4 LE][data...]; at most 195
// file bytes per packet.
#define BULK_FILE_PACKET_TYPE   16
#define BULK_FILE_HEADER_SIZE   5
#define BULK_FILE_MAX_DATA      195
#define BULK_FILE_MAX_PLAUSIBLE (2 * 1024 * 1024)

// Camera-file layout (see cam_jpeg.h): an 11-byte "START_CAM:\n" header, then
// 67-byte sentences, so sentence k starts at file offset 11 + 67k.
#define CAM_HEADER_LEN   11
#define CAM_SENTENCE_LEN 67

// A packet counts as camera data when at least one '@' sits on the sentence
// grid, no more '@' sit off it, and this fraction of its bytes are hex digits
// (or the sentence punctuation). The header packet spends 8 of its 195 bytes on
// "START_CAM:\n", and downlink bit errors cost a few more, so the bar sits well
// below 1; a wrongly decoded packet scores about 0.02.
#define CAM_MIN_HEX_FRACTION 0.85

// One download session is a run of camera packets no further apart than this.
// The firmware paces a download at about four packets a second, so a five
// minute hole means the download stopped and (usually) a later pass restarted
// it; sessions are merged back into pictures below anyway, so splitting too
// eagerly here costs nothing. A run is also cut where the declared sentence
// count changes (confirmed_total), since a gap alone does not separate two
// pictures downloaded back to back.
#define SESSION_GAP_MS  (5.0 * 60.0 * 1000.0)

// Same-picture test. Two sessions are compared over the bytes they both
// recovered: different pictures disagree on 53%..85% of them, the same picture
// on at most 22%, so the threshold sits in the middle of a wide gap. Fewer than
// MATCH_MIN_BYTES bytes in common is no evidence either way.
#define MATCH_MIN_BYTES      256
#define MATCH_MAX_MISMATCH   0.35

// The test only looks at the image data, from sentence 21 on. Every picture
// opens with the same JPEG tables -- in all 16 pictures from 2026-06-01 to
// 2026-10-11 the image data starts at JPEG byte 589, inside sentence 21 -- so
// two different pictures agree there. A 2026-10-16 download whose only bytes
// in common with the 2026-07-23 one lay in the tables (95% agreement over 390
// bytes) was merged into it before this cut-off existed.
#define MATCH_FIRST_OFFSET   (CAM_HEADER_LEN + 21 * CAM_SENTENCE_LEN)

// How far back of a session's start a bulk-download command may have run and
// still be taken as the command that triggered it.
#define CMD_LOOKBACK_MS (3.0 * 60.0 * 60.0 * 1000.0)

// Which download a packet of a JPEG made on board came in. The satellite's
// reply to a download arrived 0 to 6 s before the command's logged @tsexec
// through November 2026 (its clock runs fast), so a download may have begun
// DL_LEAD_MS before its run time. The firmware then sends the file in order,
// a packet every 0.21 s at the quickest, so packet k of a download cannot
// arrive sooner than k * DL_MIN_PACKET_MS after the download began, give or
// take DL_STATION_MS for the clocks of the stations that heard it. A packet
// goes to the newest download that could have sent it by then: one further
// into its file than a download just begun could have reached is the tail
// of the download before. A JPEG's download is over once the file has had
// time to come down -- DL_PACKET_MS a packet, allowing for other traffic in
// between, and DL_SLACK_MS for a late start; DL_UNSIZED_MS, and offsets up
// to JPG_MAX_PLAUSIBLE, when no reply gave the file's length. No download
// more than DL_MAX_BACK_MS old is considered.
#define DL_LEAD_MS        (8.0 * 1000.0)
#define DL_MIN_PACKET_MS  200.0
#define DL_STATION_MS     (2.0 * 1000.0)
#define DL_PACKET_MS      350.0
#define DL_SLACK_MS       (15.0 * 1000.0)
#define DL_UNSIZED_MS     (120.0 * 1000.0)
#define DL_MAX_BACK_MS    (10.0 * 60.0 * 1000.0)
#define JPG_MAX_PLAUSIBLE (256L * 1024L)

// At most this many different values of one byte are told apart in the vote
// that reassembles a JPEG made on board; more copies than that disagreeing
// is noise, and the extra values are not counted.
#define VOTE_MAX_VALUES 32

// A merged capture must have at least this many camera sentences to be worth
// listing, which drops the odd stray packet that matched the layout by chance.
#define MIN_SENTENCES 4

#define MAX_SESSIONS_SHOWN 6
#define MAX_PATH_LEN 128

// How much ground track the globe draws either side of the moment the picture
// belongs to. A picture is taken in an instant, so unlike an MPI recording it
// has no arc of its own; five minutes of flight each way is about 2000 km of
// track either side, enough to say which way the satellite was going and where
// it had come from without wrapping the arc round the whole Earth.
#define CAM_TRACK_HALF_MS (5.0 * 60.0 * 1000.0)

// The camera's field of view across the picture and down it, for the outline
// of what it covered that p draws on the globe. Measured from the curve of the
// Earth's limb in the 2026-08-06 picture: a focal length of about 705 pixels
// over the 640 x 480 frame. No lens distortion is allowed for.
#define CAM_FOV_ACROSS_DEG 49.0
#define CAM_FOV_DOWN_DEG   38.0

// The help line along the bottom of the window runs the full width, so the
// left column stops above it.
#define FOOTER_H 28

// How the picture is shown: as received, histogram-equalized (e) or with its
// colours stretched (t).
enum { SHOW_AS_RECEIVED, SHOW_EQUALIZED, SHOW_STRETCHED, SHOW_N };

// The range of levels the picture is drawn over, which a cycles: the full
// 0..255 as received, the picture's autoscale range, or its range set by hand
// with z x c v.
enum { RANGE_FIXED, RANGE_AUTO, RANGE_MANUAL, RANGE_N };

typedef struct {
    long long id;               // the packet's row in the DB
    double   ts_ms;
    long     off;
    int      rs;
    long     dlen;
    uint8_t *data;
    long     total;             // sentence count its sentences declare, -1 if unreadable
    int      file;              // the on-board JPEG it is part of, -1 for camera sentences
} chunk_t;

// One download session: the camera packets received in one uninterrupted run,
// reassembled by file offset.
typedef struct {
    int     *idx;               // chunk indices, ascending in time
    int      n;
    uint8_t *buf;
    uint8_t *present;
    long     size;
    double   t0, t1;            // first / last reception time (unix ms)
    int      grp;               // merge group id
    char     sat_path[MAX_PATH_LEN];   // file on the satellite, "" if unknown
} session_t;

// One picture, merged from every session that downloaded it.
typedef struct {
    // What the viewer remembers the picture by between runs: the moment
    // it belongs to (capture, else first downlink) as "20260820_072204",
    // the same stamp its exported JPEG is named with.
    char     id[24];
    int      fav;                      // tagged as a favourite
    int      onboard_jpeg;             // a .jpg made on board, not camera sentences
    char     sat_path[MAX_PATH_LEN];   // "camera/2026-08-20.img", or ""
    double   t_capture_ms;             // when the camera took it, -1 if unknown
    double   t_first_ms;               // when the first pass downloaded it
    char     capture_utc[24];
    char     first_utc[24];
    int      n_sessions;
    double   sess_ms[MAX_SESSIONS_SHOWN];
    int      chunks;
    long long max_id;                  // the newest of its packets' DB rows
    uint8_t *buf;
    uint8_t *present;
    long     size;
    long     recovered;
    int      complete;                 // came down whole: see build_jpg_captures
    cam_jpeg_stats_t st;
    uint8_t *jpg;
    long     jpg_len;
    Texture2D tex;
    // The same picture histogram-equalized (e) and with its colours
    // stretched to full scale (t).
    Texture2D tex_eq;
    Texture2D tex_st;
    // The autoscale range of each of the three, indexed by SHOW_*.
    int      auto_lo[SHOW_N], auto_hi[SHOW_N];
    int      tex_ok;
    int      img_w, img_h;
} capture_t;

// Little-endian uint32 file offset out of a bulk_file payload.
static long bulk_offset(const uint8_t *pl)
{
    return (long) pl[1] | ((long) pl[2] << 8)
         | ((long) pl[3] << 16) | ((long) pl[4] << 24);
}

// "2026-08-09 22:08:04" (UTC) from a unix-ms timestamp.
static void fmt_utc_s(double ts_ms, char *out, size_t n)
{
    time_t secs = (time_t) (ts_ms / 1000.0);
    struct tm tmv;
    gmtime_r(&secs, &tmv);
    snprintf(out, n, "%04d-%02d-%02d %02d:%02d:%02d",
             tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
             tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
}

// "20260809_220804" (UTC) from a unix-ms timestamp, for export filenames.
static void fmt_stamp(double ts_ms, char *out, size_t n)
{
    time_t secs = (time_t) (ts_ms / 1000.0);
    struct tm tmv;
    gmtime_r(&secs, &tmv);
    snprintf(out, n, "%04d%02d%02d_%02d%02d%02d",
             tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
             tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
}

// "08-20 07:22" (UTC), the compact form used in the session list.
static void fmt_utc_short(double ts_ms, char *out, size_t n)
{
    time_t secs = (time_t) (ts_ms / 1000.0);
    struct tm tmv;
    gmtime_r(&secs, &tmv);
    snprintf(out, n, "%02d-%02d %02d:%02d",
             tmv.tm_mon + 1, tmv.tm_mday, tmv.tm_hour, tmv.tm_min);
}

static int is_hex_digit(int c)
{
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
}

// True if a bulk_file packet holding `n` file bytes at file offset `off` is
// camera data: its '@' characters land on the sentence grid (file offsets
// 11 + 67k) and its bytes are hex digits or sentence punctuation. Everything
// else the satellite downlinks -- binary science data, JSON logs -- fails the
// hex test, and a packet whose bits were mangled fails it too.
static int chunk_is_camera(long off, const uint8_t *d, long n)
{
    int on_grid = 0, off_grid = 0, plausible = 0;
    for (long j = 0; j < n; j++) {
        int c = d[j];
        if (c == '@') {
            long phase = ((off + j - CAM_HEADER_LEN) % CAM_SENTENCE_LEN + CAM_SENTENCE_LEN)
                         % CAM_SENTENCE_LEN;
            if (phase == 0) on_grid++;
            else off_grid++;
        }
        if (is_hex_digit(c) || c == '@' || c == '\r' || c == '\n') plausible++;
    }
    return on_grid >= 1 && on_grid > off_grid
           && (double) plausible / (double) n >= CAM_MIN_HEX_FRACTION;
}

// The picture's sentence count, as declared by the sentences that start in a
// camera packet: the TTTT after each on-grid '@'. Every sentence of a picture
// carries the same count, so it tells two pictures apart (unless they happen
// to be the same length). A packet that failed its checksum can carry a
// wrong count, so the packet's sentences vote; with no clear winner, or no
// count readable at all, the result is -1.
static long chunk_declared_total(long off, const uint8_t *d, long n)
{
    long vals[4];
    int nv = 0;
    for (long j = 0; j + 9 <= n && nv < 4; j++) {
        if (d[j] != '@') continue;
        long phase = ((off + j - CAM_HEADER_LEN) % CAM_SENTENCE_LEN + CAM_SENTENCE_LEN)
                     % CAM_SENTENCE_LEN;
        if (phase != 0) continue;
        long v = 0;
        int ok = 1;
        for (int k = 5; k < 9 && ok; k++) {
            int c = d[j + k];
            if (!is_hex_digit(c)) ok = 0;
            else v = v * 16 + (c <= '9' ? c - '0' : (c | 0x20) - 'a' + 10);
        }
        if (ok) vals[nv++] = v;
    }
    long best = -1;
    int best_n = 0, tied = 0;
    for (int a = 0; a < nv; a++) {
        int c = 0;
        for (int b = 0; b < nv; b++) if (vals[b] == vals[a]) c++;
        if (c > best_n) { best_n = c; best = vals[a]; tied = 0; }
        else if (c == best_n && vals[a] != best) tied = 1;
    }
    return tied ? -1 : best;
}

// ---- the JPEGs made on board: which download a packet arrived in ----------
//
// The downloads are read from the command log further down
// (load_jpg_downloads); load_camera_chunks only asks which one, if any, sent
// a packet.

typedef struct {
    char path[MAX_PATH_LEN];    // "camera/2026-11/2026-11-29_080016Z.jpg"
    long size;                  // its length as the satellite reported it, 0 if never
    int  settled;               // the cache holds it whole: its packets are not read
} jpgfile_t;

// One download command of any file.
typedef struct {
    double t0;                  // the earliest it may have begun (unix ms)
    double t1;                  // a JPEG's: when it must be over
    int    file;                // index into jpgdl_t.files, -1 for any other file
    long   start;               // the file offset it was asked to start from
} jpgwin_t;

typedef struct {
    jpgfile_t *files;
    int        nfiles;
    jpgwin_t  *wins;            // every download, in time order
    int        nwins;
} jpgdl_t;

// Whether download `w` could have sent the packet of `dlen` bytes at file
// offset `off` that arrived at ts_ms: on its 195-byte grid from where it
// started, not further into the file than it could have reached by then,
// and, for a JPEG, inside the file and before the download was over.
static int jpg_could_send(const jpgdl_t *dl, const jpgwin_t *w, double ts_ms, long off)
{
    if (off < w->start || (off - w->start) % BULK_FILE_MAX_DATA != 0) return 0;
    long k = (off - w->start) / BULK_FILE_MAX_DATA;
    if ((double) k * DL_MIN_PACKET_MS > ts_ms - w->t0 + DL_STATION_MS) return 0;
    if (w->file < 0) return 1;
    long size = dl->files[w->file].size;
    return ts_ms < w->t1 && off < (size > 0 ? size : JPG_MAX_PLAUSIBLE);
}

// The JPEG made on board that a packet received at ts_ms, `dlen` bytes at
// file offset `off`, is part of: the file of the newest download that could
// have sent it, with *keep set to how many of its bytes fall inside the file.
// -1 when that download fetched some other file, or none could have.
static int jpg_file_of(const jpgdl_t *dl, double ts_ms, long off, long dlen, long *keep)
{
    int lo = 0, hi = dl->nwins - 1, m = -1;
    while (lo <= hi) {
        int mid = (lo + hi) / 2;
        if (dl->wins[mid].t0 <= ts_ms) { m = mid; lo = mid + 1; }
        else hi = mid - 1;
    }
    for (; m >= 0 && ts_ms - dl->wins[m].t0 <= DL_MAX_BACK_MS; m--) {
        const jpgwin_t *w = &dl->wins[m];
        if (!jpg_could_send(dl, w, ts_ms, off)) continue;
        if (w->file < 0) return -1;
        long size = dl->files[w->file].size;
        long end = size > 0 ? size : JPG_MAX_PLAUSIBLE;
        *keep = off + dlen > end ? end - off : dlen;
        return w->file;
    }
    return -1;
}

// ---- DB load / reassembly --------------------------------------------------

// Load every bulk_file packet that is camera data, oldest first: the camera
// sentences, recognised by their layout, and the packets a download of a
// JPEG made on board sent (`dl`). Returns 0 on success; the
// caller frees each chunk's data and the array. The camera packets among
// every bulk_file packet, or with `since` (an ISO time as ts_received writes
// it) among those received from then on plus every row newer than after_id
// -- the part a start with a cache has to rebuild.
static int load_camera_chunks(sqlite3 *db, const char *since, long long after_id,
                              const jpgdl_t *dl, chunk_t **out, int *out_n)
{
    const char *sql = since == NULL
        ? "SELECT (julianday(ts_received) - 2440587.5) * 86400000.0, payload, rs_errs, id "
          "FROM packet WHERE packet_type=16 ORDER BY ts_received, id"
        : "SELECT (julianday(ts_received) - 2440587.5) * 86400000.0, payload, rs_errs, id "
          "FROM packet WHERE packet_type=16 AND (ts_received >= ?1 OR id > ?2) "
          "ORDER BY ts_received, id";
    sqlite3_stmt *st = NULL;
    if (sqlite3_prepare_v2(db, sql, -1, &st, NULL) != SQLITE_OK) {
        fprintf(stderr, "frontiersat_camera_viewer: query failed: %s\n", sqlite3_errmsg(db));
        return -1;
    }
    if (since != NULL) {
        sqlite3_bind_text(st, 1, since, -1, SQLITE_TRANSIENT);
        sqlite3_bind_int64(st, 2, after_id);
    }

    chunk_t *cs = NULL;
    int n = 0, cap = 0;
    while (sqlite3_step(st) == SQLITE_ROW) {
        const uint8_t *pl = (const uint8_t *) sqlite3_column_blob(st, 1);
        int pl_len = sqlite3_column_bytes(st, 1);
        if (pl == NULL || pl_len < BULK_FILE_HEADER_SIZE + 1) continue;
        long off = bulk_offset(pl);
        if (off < 0 || off > BULK_FILE_MAX_PLAUSIBLE) continue;
        long dlen = pl_len - BULK_FILE_HEADER_SIZE;
        if (dlen > BULK_FILE_MAX_DATA) dlen = BULK_FILE_MAX_DATA;
        if (off + dlen > BULK_FILE_MAX_PLAUSIBLE) continue;
        double ts_ms = sqlite3_column_double(st, 0);
        int file = -1;
        if (!chunk_is_camera(off, pl + BULK_FILE_HEADER_SIZE, dlen)) {
            file = jpg_file_of(dl, ts_ms, off, dlen, &dlen);
            if (file < 0 || dl->files[file].settled) continue;
        }

        if (n == cap) {
            int ncap = cap ? cap * 2 : 256;
            chunk_t *t = (chunk_t *) realloc(cs, (size_t) ncap * sizeof *cs);
            if (t == NULL) { fprintf(stderr, "out of memory\n"); goto fail; }
            cs = t; cap = ncap;
        }
        chunk_t *c = &cs[n];
        memset(c, 0, sizeof *c);
        c->id    = sqlite3_column_int64(st, 3);
        c->ts_ms = ts_ms;
        c->off   = off;
        c->rs    = sqlite3_column_int(st, 2);
        c->dlen  = dlen;
        c->file  = file;
        c->total = file < 0 ? chunk_declared_total(off, pl + BULK_FILE_HEADER_SIZE, dlen) : -1;
        c->data  = (uint8_t *) malloc((size_t) dlen);
        if (c->data == NULL) { fprintf(stderr, "out of memory\n"); goto fail; }
        memcpy(c->data, pl + BULK_FILE_HEADER_SIZE, (size_t) dlen);
        n++;
    }
    sqlite3_finalize(st);
    *out = cs; *out_n = n;
    return 0;

fail:
    for (int i = 0; i < n; i++) free(cs[i].data);
    free(cs);
    sqlite3_finalize(st);
    return -1;
}

// Reassemble the chunks named by idx[0..nidx) by absolute file offset. Bytes
// never received stay at the '?' gap fill, matching what packet_browser and
// cam_reconstruct write. RS-clean packets are placed first so an uncorrectable
// packet only ever fills bytes still missing. The file is `known_size` long
// when the satellite said so (a missing tail then counts as missing), and
// otherwise as long as its chunks reach.
static long reassemble(const chunk_t *cs, const int *idx, int nidx, long known_size,
                       uint8_t **out_buf, uint8_t **out_present)
{
    long size = known_size > 0 ? known_size : 0;
    for (int j = 0; j < nidx; j++) {
        const chunk_t *c = &cs[idx[j]];
        if (c->off + c->dlen > size) size = c->off + c->dlen;
    }
    if (size <= 0) return -1;

    uint8_t *buf     = (uint8_t *) malloc((size_t) size);
    uint8_t *present = (uint8_t *) calloc((size_t) size, 1);
    if (buf == NULL || present == NULL) { free(buf); free(present); return -1; }
    memset(buf, '?', (size_t) size);

    for (int phase = 0; phase < 2; phase++) {
        for (int j = 0; j < nidx; j++) {
            const chunk_t *c = &cs[idx[j]];
            int clean = (c->rs >= 0);
            if ((phase == 0) != clean) continue;
            long off = c->off;
            for (long k = 0; k < c->dlen && off + k < size; k++) {
                if (present[off + k] && phase == 1) continue;
                buf[off + k] = c->data[k];
                present[off + k] = 1;
            }
        }
    }
    *out_buf = buf; *out_present = present;
    return size;
}

// Chunks in file-offset order, the earlier arrival first at one offset.
static int by_offset_then_time(const void *a, const void *b)
{
    const chunk_t *x = *(const chunk_t *const *) a, *y = *(const chunk_t *const *) b;
    if (x->off != y->off) return (x->off > y->off) - (x->off < y->off);
    if (x->ts_ms != y->ts_ms) return (x->ts_ms > y->ts_ms) - (x->ts_ms < y->ts_ms);
    return (x->id > y->id) - (x->id < y->id);
}

// Reassemble a JPEG made on board from the chunks named by idx[0..nidx), at
// its reported length `known_size` (or as far as its chunks reach), by vote.
// A file is fetched many times over, so most of its bytes arrive in several
// copies. Each byte takes the value most of its clean copies carry. Where no
// clean copy arrived it takes the value most of its damaged copies carry:
// a packet Reed-Solomon could not correct typically has 12 to 40 of its 195
// bytes wrong, but in different places in each copy, so three copies or
// more usually outvote the errors. A tie goes to the copy that arrived
// first. Bytes never received are left at the '?' gap fill. With out_clean,
// *out_clean flags the bytes some clean copy carried.
static long reassemble_voted(const chunk_t *cs, const int *idx, int nidx, long known_size,
                             uint8_t **out_buf, uint8_t **out_present, uint8_t **out_clean)
{
    long size = known_size > 0 ? known_size : 0;
    if (known_size <= 0)
        for (int j = 0; j < nidx; j++)
            if (cs[idx[j]].off + cs[idx[j]].dlen > size) size = cs[idx[j]].off + cs[idx[j]].dlen;
    if (size <= 0) return -1;

    uint8_t *buf     = (uint8_t *) malloc((size_t) size);
    uint8_t *present = (uint8_t *) calloc((size_t) size, 1);
    const chunk_t **by = (const chunk_t **) malloc((size_t) (nidx > 0 ? nidx : 1) * sizeof *by);
    uint8_t *clean   = out_clean != NULL ? (uint8_t *) calloc((size_t) size, 1) : NULL;
    if (buf == NULL || present == NULL || by == NULL || (out_clean != NULL && clean == NULL)) {
        free(buf); free(present); free(by); free(clean);
        return -1;
    }
    memset(buf, '?', (size_t) size);
    for (int j = 0; j < nidx; j++) by[j] = &cs[idx[j]];
    qsort(by, (size_t) nidx, sizeof *by, by_offset_then_time);

    // The chunks covering byte b start between b - 194 and b; `first` walks
    // up to the earliest of them as b does.
    int first = 0;
    for (long b = 0; b < size; b++) {
        while (first < nidx && by[first]->off + BULK_FILE_MAX_DATA <= b) first++;
        uint8_t vals[2][VOTE_MAX_VALUES];
        int cnt[2][VOTE_MAX_VALUES], nv[2] = { 0, 0 };
        for (int j = first; j < nidx && by[j]->off <= b; j++) {
            const chunk_t *c = by[j];
            if (b >= c->off + c->dlen) continue;
            int q = c->rs >= 0 ? 0 : 1;            // 0 clean, 1 damaged
            uint8_t v = c->data[b - c->off];
            int i = 0;
            while (i < nv[q] && vals[q][i] != v) i++;
            if (i == nv[q]) {
                if (nv[q] == VOTE_MAX_VALUES) continue;
                vals[q][i] = v;
                cnt[q][i] = 0;
                nv[q]++;
            }
            cnt[q][i]++;
        }
        int q = nv[0] > 0 ? 0 : 1;
        if (nv[q] == 0) continue;
        int best = 0;
        for (int i = 1; i < nv[q]; i++) if (cnt[q][i] > cnt[q][best]) best = i;
        buf[b] = vals[q][best];
        present[b] = 1;
        if (clean != NULL) clean[b] = q == 0;
    }
    free(by);
    *out_buf = buf; *out_present = present;
    if (out_clean != NULL) *out_clean = clean;
    return size;
}

// Compare two downloads over the image-data bytes both recovered. Fills
// *n_compared and *n_differ.
static void compare_bytes(const uint8_t *abuf, const uint8_t *apresent, long asize,
                          const uint8_t *bbuf, const uint8_t *bpresent, long bsize,
                          long *n_compared, long *n_differ)
{
    long lim = asize < bsize ? asize : bsize;
    long cmp = 0, differ = 0;
    for (long k = MATCH_FIRST_OFFSET; k < lim; k++) {
        if (!apresent[k] || !bpresent[k]) continue;
        cmp++;
        if (abuf[k] != bbuf[k]) differ++;
    }
    *n_compared = cmp; *n_differ = differ;
}

// Whether two downloads are of the same picture. Content decides when the two
// share enough bytes to judge; otherwise the satellite file path from the
// command log does, which is the only evidence for a follow-up pass that
// fetched exactly the ranges the first pass missed. Content also has a veto:
// if the shared bytes disagree these are different pictures, whatever the log
// says.
static int same_picture(const uint8_t *abuf, const uint8_t *apresent, long asize,
                        const char *apath,
                        const uint8_t *bbuf, const uint8_t *bpresent, long bsize,
                        const char *bpath)
{
    long cmp = 0, differ = 0;
    compare_bytes(abuf, apresent, asize, bbuf, bpresent, bsize, &cmp, &differ);
    int judged = cmp >= MATCH_MIN_BYTES;
    int contradicts = judged && (double) differ / (double) cmp > MATCH_MAX_MISMATCH;
    int same_path = apath[0] != '\0' && strcmp(apath, bpath) == 0;
    return !contradicts && (judged || same_path);
}

// ---- the ground station's command log --------------------------------------
//
// sent_tcmd holds every telecommand this station transmitted. Camera work
// shows up in two forms, the older direct command and the newer stored blob:
//
//   CTS1+comms_bulk_file_downlink_start(camera/2026-07-08_cam.img,0,0)@...
//   CTS1+exec_blob_from_fs(blobs/bulk_downlink_start_v2.blob,0,camera/...img;0;0)@...
//   CTS1+camera_capture(camera/2026-08-20.img,...)@...
//   CTS1+exec_blob_from_fs(blobs/camera_capture_v2.blob,0,camera/2026-11/...img;d)@...
//
// so the file on the satellite is just the "camera/....img" (or, for the
// JPEGs made on board, "camera/....jpg") token in the text, and the command
// is a capture rather than a download when "camera_capture" appears. A
// capture names the .img; the .jpg made from it has the same name but for
// the extension. Everything here is best-effort: a download commanded
// elsewhere, or a store with no sent_tcmd table at all, simply leaves the
// labels blank.
//
// Each command's time is when it ran on board: its @tsexec (tsexec_ms), or
// the send time when it had none and so ran on arrival. Until 2026-10-26 the
// agendas stamped @tssent with the run time too, so the send time served; from
// 2026-10-29 @tssent is the real upload, and pictures are taken and fetched
// one to ten hours after it.

typedef struct {
    double ts_ms;               // when the command ran on board (unix ms)
    char   path[MAX_PATH_LEN];
    int    is_capture;
    int    is_jpg;              // names a JPEG made on board
} camcmd_t;

static int ends_with(const char *s, const char *suffix)
{
    size_t n = strlen(s), m = strlen(suffix);
    return n >= m && strcmp(s + n - m, suffix) == 0;
}

// Copy the "camera/....img" or "camera/....jpg" token out of a command into
// `path`. Returns 1 on success. The token ends at the argument separator (','
// in the direct form, ';' in the blob form) or the closing parenthesis.
static int extract_camera_path(const char *text, char *path, size_t n)
{
    const char *s = strstr(text, "camera/");
    if (s == NULL) return 0;
    size_t k = 0;
    while (s[k] != '\0' && s[k] != ',' && s[k] != ';' && s[k] != ')' && k < n - 1) k++;
    if (k < 5) return 0;
    memcpy(path, s, k);
    path[k] = '\0';
    return ends_with(path, ".img") || ends_with(path, ".jpg");   // a picture file
}

// Whether two satellite paths name the same picture: equal but for the
// extension, as a capture's .img and the .jpg made from it are.
static int same_picture_file(const char *a, const char *b)
{
    const char *da = strrchr(a, '.'), *db = strrchr(b, '.');
    size_t la = da ? (size_t) (da - a) : strlen(a);
    size_t lb = db ? (size_t) (db - b) : strlen(b);
    return la == lb && strncmp(a, b, la) == 0;
}

// Load every camera-related telecommand, in the order they ran. Returns the
// count (0 if the table is absent, which is not an error).
static int load_camera_commands(sqlite3 *db, camcmd_t **out)
{
    *out = NULL;
    sqlite3_stmt *st = NULL;
    if (sqlite3_prepare_v2(db,
            "SELECT COALESCE(tsexec_ms, ts_sent_ms) AS t_run, command_text FROM sent_tcmd "
            "WHERE command_text LIKE '%camera/%' ORDER BY t_run",
            -1, &st, NULL) != SQLITE_OK)
        return 0;

    camcmd_t *cmds = NULL;
    int n = 0, cap = 0;
    while (sqlite3_step(st) == SQLITE_ROW) {
        const char *text = (const char *) sqlite3_column_text(st, 1);
        if (text == NULL) continue;
        char path[MAX_PATH_LEN];
        if (!extract_camera_path(text, path, sizeof path)) continue;
        if (n == cap) {
            cap = cap ? cap * 2 : 64;
            camcmd_t *t = (camcmd_t *) realloc(cmds, (size_t) cap * sizeof *cmds);
            if (t == NULL) break;
            cmds = t;
        }
        cmds[n].ts_ms = (double) sqlite3_column_int64(st, 0);
        snprintf(cmds[n].path, sizeof cmds[n].path, "%s", path);
        cmds[n].is_capture = (strstr(text, "camera_capture") != NULL);
        cmds[n].is_jpg = ends_with(path, ".jpg");
        n++;
    }
    sqlite3_finalize(st);
    *out = cmds;
    return n;
}

// The file this session was downloading, from the last download command run
// before the session ended (and no longer than CMD_LOOKBACK_MS before it
// started). Leaves sat_path empty when nothing matches. A session is camera
// sentences, so a download of a JPEG made on board is never its file.
static void label_session(session_t *s, const camcmd_t *cmds, int ncmds)
{
    double best = -1;
    for (int k = 0; k < ncmds; k++) {
        if (cmds[k].is_capture || cmds[k].is_jpg) continue;
        if (cmds[k].ts_ms > s->t1) break;                    // sorted by time
        if (cmds[k].ts_ms < s->t0 - CMD_LOOKBACK_MS) continue;
        best = cmds[k].ts_ms;
        snprintf(s->sat_path, sizeof s->sat_path, "%s", cmds[k].path);
    }
    if (best < 0) s->sat_path[0] = '\0';
}

// When the camera took `path`: when the capture command that made it (or, for
// a .jpg, the .img it was made from) ran. Returns -1 if the command log
// doesn't have it.
static double capture_time_of(const char *path, const camcmd_t *cmds, int ncmds)
{
    if (path == NULL || path[0] == '\0') return -1;
    for (int k = 0; k < ncmds; k++)
        if (cmds[k].is_capture && same_picture_file(cmds[k].path, path))
            return cmds[k].ts_ms;
    return -1;
}

// ---- the JPEGs made on board: their downloads --------------------------------
//
// Every download command in the log, of any file, in the order they ran.
// The satellite sends one file at a time, so a download of another file --
// science data, logs, the ADCS SD-log blobs, which send bulk_file packets
// too -- takes the packets it could have sent away from the camera files
// (jpg_file_of).

static void free_jpg_downloads(jpgdl_t *dl)
{
    free(dl->files);
    free(dl->wins);
    memset(dl, 0, sizeof *dl);
}

// The file a download command fetches, and the offset it starts from: the
// arguments "path;start;count" after the blob's own name and first argument,
// or "path,start,count" in the direct form. Returns 1 when there is a path
// (an SD-log blob's lone argument reads as one, harmlessly); *start is 0
// when none is given.
static int download_args(const char *text, char *path, size_t n, long *start)
{
    const char *a;
    char sep;
    const char *b = strstr(text, ".blob,");
    if (b != NULL) {
        a = strchr(b + strlen(".blob,"), ',');
        if (a == NULL) return 0;
        a++;
        sep = ';';
    } else if ((a = strstr(text, "downlink_start(")) != NULL) {
        a += strlen("downlink_start(");
        sep = ',';
    } else {
        return 0;
    }
    size_t k = 0;
    while (a[k] != '\0' && a[k] != sep && a[k] != ')' && k + 1 < n) k++;
    memcpy(path, a, k);
    path[k] = '\0';
    *start = a[k] == sep ? strtol(a + k + 1, NULL, 10) : 0;
    if (*start < 0) *start = 0;
    return k > 0;
}

// Feed every CRC-checked reply that names a camera file to the size table:
// the reply to a download states the file's length ("file_size"). A flipped
// digit would read like a real length, hence CRC-checked replies only.
// instr() rather than LIKE, which would stop at the reply header's first zero
// byte.
static void load_jpg_sizes(sqlite3 *db, bulk_size_table_t *sizes)
{
    sqlite3_stmt *st = NULL;
    if (sqlite3_prepare_v2(db,
            "SELECT (julianday(ts_received) - 2440587.5) * 86400000.0, payload "
            "FROM packet WHERE packet_type = 4 AND crc_status = 1 "
            "AND instr(payload, CAST('\"file\":\"camera/' AS BLOB)) > 0 "
            "ORDER BY ts_received, id",
            -1, &st, NULL) != SQLITE_OK)
        return;
    while (sqlite3_step(st) == SQLITE_ROW) {
        const void *pl = sqlite3_column_blob(st, 1);
        int pl_len = sqlite3_column_bytes(st, 1);
        if (pl == NULL || pl_len <= 0) continue;
        // The reply's binary header holds zero bytes; blank them so the JSON
        // after it can be searched as text.
        char text[512];
        int m = pl_len < (int) sizeof text - 1 ? pl_len : (int) sizeof text - 1;
        memcpy(text, pl, (size_t) m);
        for (int i = 0; i < m; i++)
            if (text[i] == '\0') text[i] = ' ';
        text[m] = '\0';
        bulk_size_feed(sizes, text, sqlite3_column_double(st, 0));
    }
    sqlite3_finalize(st);
}

// The index of `path` among dl's files, adding it (with its reported length)
// if it is new. -1 if out of memory.
static int jpg_file_index(jpgdl_t *dl, const char *path, const bulk_size_table_t *sizes)
{
    for (int f = 0; f < dl->nfiles; f++)
        if (strcmp(dl->files[f].path, path) == 0) return f;
    jpgfile_t *t = (jpgfile_t *) realloc(dl->files, (size_t) (dl->nfiles + 1) * sizeof *t);
    if (t == NULL) return -1;
    dl->files = t;
    jpgfile_t *f = &dl->files[dl->nfiles];
    memset(f, 0, sizeof *f);
    snprintf(f->path, sizeof f->path, "%s", path);
    f->size = bulk_size_lookup(sizes, path, NULL);
    return dl->nfiles++;
}

// Read every download command in the log, and the JPEGs made on board they
// fetched, into *dl. Leaves it empty when the log has no JPEG downloads, or
// there is no sent_tcmd table.
static void load_jpg_downloads(sqlite3 *db, jpgdl_t *dl)
{
    memset(dl, 0, sizeof *dl);
    sqlite3_stmt *st = NULL;
    if (sqlite3_prepare_v2(db,
            "SELECT DISTINCT COALESCE(tsexec_ms, ts_sent_ms) AS t_run, command_text "
            "FROM sent_tcmd WHERE command_text LIKE '%downlink_start%' "
            "OR command_text LIKE '%get_latest_sd_file%' ORDER BY t_run",
            -1, &st, NULL) != SQLITE_OK)
        return;

    bulk_size_table_t sizes = {0};
    load_jpg_sizes(db, &sizes);

    int cap = 0, any_jpg = 0;
    while (sqlite3_step(st) == SQLITE_ROW) {
        const char *text = (const char *) sqlite3_column_text(st, 1);
        if (text == NULL) continue;
        char path[MAX_PATH_LEN];
        long start = 0;
        if (!download_args(text, path, sizeof path, &start)) continue;
        if (dl->nwins == cap) {
            cap = cap ? cap * 2 : 256;
            jpgwin_t *t = (jpgwin_t *) realloc(dl->wins, (size_t) cap * sizeof *t);
            if (t == NULL) break;
            dl->wins = t;
        }
        double t_run = (double) sqlite3_column_int64(st, 0);
        jpgwin_t *w = &dl->wins[dl->nwins];
        memset(w, 0, sizeof *w);
        w->t0 = t_run - DL_LEAD_MS;
        w->start = start;
        w->file = -1;
        if (strncmp(path, "camera/", 7) == 0 && ends_with(path, ".jpg")) {
            w->file = jpg_file_index(dl, path, &sizes);
            if (w->file < 0) break;
            long size = dl->files[w->file].size;
            long packets = (size - start + BULK_FILE_MAX_DATA - 1) / BULK_FILE_MAX_DATA;
            w->t1 = size > 0 ? t_run + (double) (packets > 0 ? packets : 0) * DL_PACKET_MS
                                     + DL_SLACK_MS
                             : t_run + DL_UNSIZED_MS;
            any_jpg = 1;
        }
        dl->nwins++;
    }
    sqlite3_finalize(st);
    bulk_size_free(&sizes);
    if (!any_jpg) free_jpg_downloads(dl);
}

// ---- building the capture list ---------------------------------------------

static void free_sessions(session_t *ss, int ns)
{
    for (int k = 0; k < ns; k++) {
        free(ss[k].idx); free(ss[k].buf); free(ss[k].present);
    }
    free(ss);
}

static void free_captures(capture_t *caps, int n)
{
    for (int k = 0; k < n; k++) {
        free(caps[k].buf); free(caps[k].present); free(caps[k].jpg);
    }
    free(caps);
}

// The moment a picture belongs to: when it was taken, or failing that when the
// first pass downloaded it.
static double capture_moment(const capture_t *c)
{
    return c->t_capture_ms > 0 ? c->t_capture_ms : c->t_first_ms;
}

// The attitude in the picture's own header, which the capture blob has written
// into the JPEGs made on board since 2026-11-17. The satellite read it as the
// shutter went, so while it was turning it beats a beacon some seconds off.
// Returns 1 when there is one to use: the ADCS computes the angles only in
// estimation modes 3 to 6 (as beacon_ext_attitude_is_valid has it), and it is
// of no use to a globe showing the downlink because the capture time is unknown.
static int header_attitude(const capture_t *c, globe_attitude_t *att)
{
    int mode;
    double rpy[3];
    if (!c->onboard_jpeg || c->t_capture_ms <= 0
        || !cam_jpeg_onboard_attitude(c->buf, c->size, c->present, &mode, rpy)
        || mode < 3 || mode > 6) return 0;
    memset(att, 0, sizeof *att);
    att->have = 1;
    att->roll_deg = rpy[0];
    att->pitch_deg = rpy[1];
    att->yaw_deg = rpy[2];
    att->from_picture = 1;
    return 1;
}

static int by_newest_first(const void *a, const void *b)
{
    double ta = capture_moment((const capture_t *) a);
    double tb = capture_moment((const capture_t *) b);
    return (ta < tb) - (ta > tb);
}

// Packet k's declared sentence count, when the next packet in the same run
// that declares one agrees with it; otherwise -1. One damaged packet's wrong
// count is never confirmed, so it cannot split a session on its own.
static long confirmed_total(const chunk_t *cs, int n, int k)
{
    if (cs[k].total < 0) return -1;
    for (int m = k + 1; m < n && cs[m].ts_ms - cs[m - 1].ts_ms <= SESSION_GAP_MS; m++)
        if (cs[m].total >= 0) return cs[m].total == cs[k].total ? cs[k].total : -1;
    return -1;
}

// Split the camera packets into download sessions, merge the sessions that
// downloaded the same picture, and build one capture per picture. Returns the
// capture count and fills *out (caller frees via free_captures).
static int build_captures(const chunk_t *cs, int n, const camcmd_t *cmds, int ncmds,
                          capture_t **out)
{
    *out = NULL;
    if (n == 0) return 0;

    // Sessions: runs of packets no more than SESSION_GAP_MS apart, cut again
    // where the picture's declared sentence count changes -- one picture's
    // download following straight on from another's.
    session_t *ss = NULL;
    int ns = 0;
    for (int i = 0; i < n; ) {
        int j = i;
        long picture = confirmed_total(cs, n, i);
        while (j + 1 < n && cs[j + 1].ts_ms - cs[j].ts_ms <= SESSION_GAP_MS) {
            long t = confirmed_total(cs, n, j + 1);
            if (t >= 0 && picture >= 0 && t != picture) break;
            if (picture < 0) picture = t;
            j++;
        }
        session_t *t = (session_t *) realloc(ss, (size_t) (ns + 1) * sizeof *ss);
        if (t == NULL) { free_sessions(ss, ns); return 0; }
        ss = t;
        session_t *s = &ss[ns];
        memset(s, 0, sizeof *s);
        s->n = j - i + 1;
        s->idx = (int *) malloc((size_t) s->n * sizeof(int));
        if (s->idx == NULL) { free_sessions(ss, ns); return 0; }
        for (int k = 0; k < s->n; k++) s->idx[k] = i + k;
        s->size = reassemble(cs, s->idx, s->n, 0, &s->buf, &s->present);
        s->t0 = cs[i].ts_ms;
        s->t1 = cs[j].ts_ms;
        s->grp = ns;
        label_session(s, cmds, ncmds);
        ns++;
        i = j + 1;
    }

    // Merge sessions of the same picture (same_picture says how that is told).
    for (int a = 0; a < ns; a++) {
        for (int b = a + 1; b < ns; b++) {
            if (!same_picture(ss[a].buf, ss[a].present, ss[a].size, ss[a].sat_path,
                              ss[b].buf, ss[b].present, ss[b].size, ss[b].sat_path))
                continue;
            int ga = ss[a].grp, gb = ss[b].grp;
            int lo = ga < gb ? ga : gb, hi = ga < gb ? gb : ga;
            for (int k = 0; k < ns; k++) if (ss[k].grp == hi) ss[k].grp = lo;
        }
    }

    capture_t *caps = (capture_t *) malloc((size_t) ns * sizeof *caps);
    int *idx = (int *) malloc((size_t) n * sizeof(int));
    int nout = 0;
    if (caps == NULL || idx == NULL) {
        free(caps); free(idx); free_sessions(ss, ns);
        return 0;
    }

    for (int g = 0; g < ns; g++) {
        int nidx = 0, nsess = 0;
        capture_t c = {0};
        c.t_capture_ms = -1;
        for (int k = 0; k < ns; k++) {
            if (ss[k].grp != g) continue;
            for (int q = 0; q < ss[k].n; q++) idx[nidx++] = ss[k].idx[q];
            if (nsess < MAX_SESSIONS_SHOWN) c.sess_ms[nsess] = ss[k].t0;
            if (c.sat_path[0] == '\0' && ss[k].sat_path[0] != '\0')
                snprintf(c.sat_path, sizeof c.sat_path, "%s", ss[k].sat_path);
            if (nsess == 0) c.t_first_ms = ss[k].t0;
            nsess++;
        }
        if (nsess == 0) continue;   // group already folded into a lower one

        c.n_sessions = nsess;
        c.chunks = nidx;
        for (int q = 0; q < nidx; q++)
            if (cs[idx[q]].id > c.max_id) c.max_id = cs[idx[q]].id;
        c.size = reassemble(cs, idx, nidx, 0, &c.buf, &c.present);
        if (c.size <= 0) { free(c.buf); free(c.present); continue; }
        for (long b = 0; b < c.size; b++) if (c.present[b]) c.recovered++;

        c.jpg = cam_jpeg_decode(c.buf, c.size, 0x00, &c.st, &c.jpg_len);
        if (c.jpg == NULL || c.st.sentences_present < MIN_SENTENCES) {
            free(c.buf); free(c.present); free(c.jpg);
            continue;
        }

        c.t_capture_ms = capture_time_of(c.sat_path, cmds, ncmds);
        if (c.t_capture_ms > 0) fmt_utc_s(c.t_capture_ms, c.capture_utc, sizeof c.capture_utc);
        fmt_utc_s(c.t_first_ms, c.first_utc, sizeof c.first_utc);
        fmt_stamp(capture_moment(&c), c.id, sizeof c.id);
        caps[nout++] = c;
    }

    free(idx);
    free_sessions(ss, ns);
    // Newest picture at the top of the list, oldest at the bottom.
    qsort(caps, (size_t) nout, sizeof *caps, by_newest_first);
    *out = caps;
    return nout;
}

// One capture per JPEG made on board that any packet arrived for: every
// download of the file merged by its name, at the length the satellite
// reported. `cs` holds only that kind of packet, in time order. Returns the
// count and fills *out (caller frees via free_captures).
static int build_jpg_captures(const chunk_t *cs, int n, const jpgdl_t *dl,
                              const camcmd_t *cmds, int ncmds, capture_t **out)
{
    *out = NULL;
    if (n == 0) return 0;
    capture_t *caps = (capture_t *) malloc((size_t) dl->nfiles * sizeof *caps);
    int *idx = (int *) malloc((size_t) n * sizeof(int));
    if (caps == NULL || idx == NULL) { free(caps); free(idx); return 0; }

    int nout = 0;
    for (int f = 0; f < dl->nfiles; f++) {
        int nidx = 0;
        for (int k = 0; k < n; k++) if (cs[k].file == f) idx[nidx++] = k;
        if (nidx == 0) continue;

        capture_t c = {0};
        c.onboard_jpeg = 1;
        c.t_capture_ms = -1;
        snprintf(c.sat_path, sizeof c.sat_path, "%s", dl->files[f].path);
        // The passes that brought it down: runs of its packets no further
        // apart than SESSION_GAP_MS.
        for (int q = 0; q < nidx; q++) {
            const chunk_t *ch = &cs[idx[q]];
            if (q == 0 || ch->ts_ms - cs[idx[q - 1]].ts_ms > SESSION_GAP_MS) {
                if (c.n_sessions < MAX_SESSIONS_SHOWN) c.sess_ms[c.n_sessions] = ch->ts_ms;
                c.n_sessions++;
            }
            if (ch->id > c.max_id) c.max_id = ch->id;
        }
        c.t_first_ms = cs[idx[0]].ts_ms;
        c.chunks = nidx;
        uint8_t *clean = NULL;
        c.size = reassemble_voted(cs, idx, nidx, dl->files[f].size, &c.buf, &c.present,
                                  &clean);
        if (c.size <= 0) { free(c.buf); free(c.present); free(clean); continue; }

        // The JPEG is the file itself, any byte still missing set to 0, and
        // its header made whole from the standard one when it came down
        // damaged (the info line then says "standard header").
        c.jpg = (uint8_t *) malloc((size_t) c.size);
        if (c.jpg == NULL) { free(c.buf); free(c.present); free(clean); continue; }
        for (long b = 0; b < c.size; b++) {
            if (c.present[b]) c.recovered++;
            c.jpg[b] = c.present[b] ? c.buf[b] : 0x00;
        }
        c.jpg_len = c.size;
        uint8_t *settled = (uint8_t *) calloc((size_t) c.size, 1);
        c.st.header_supplied = cam_jpeg_repair_onboard(c.jpg, c.jpg_len, c.present, settled);

        // It has come down whole when it is the length the satellite
        // reported and each of its bytes came in a packet that arrived
        // clean, or is one the standard header decides. No later download
        // can change it then; a byte that only ever arrived damaged could
        // still be put right by one. The tables the standard header
        // supplies are the very bytes the link loses most: the packets at
        // offsets 585 and 780 came down clean a fifth of the time from
        // 2026-12-11, against half for most of the others.
        c.complete = dl->files[f].size > 0 && settled != NULL;
        for (long b = 0; b < c.size && c.complete; b++)
            if (!clean[b] && !settled[b]) c.complete = 0;
        free(clean);
        free(settled);

        c.t_capture_ms = capture_time_of(c.sat_path, cmds, ncmds);
        if (c.t_capture_ms > 0) fmt_utc_s(c.t_capture_ms, c.capture_utc, sizeof c.capture_utc);
        fmt_utc_s(c.t_first_ms, c.first_utc, sizeof c.first_utc);
        fmt_stamp(capture_moment(&c), c.id, sizeof c.id);
        caps[nout++] = c;
    }
    free(idx);
    *out = caps;
    return nout;
}

// Build the capture list from an open DB: every picture, or with `since` the
// ones the packets load_camera_chunks picks out make. Returns the count.
static int captures_from_db(sqlite3 *db, const char *since, long long after_id,
                            const capture_t *settled, int nsettled, capture_t **out)
{
    *out = NULL;
    jpgdl_t dl;
    load_jpg_downloads(db, &dl);
    // A picture the cache holds whole has nothing left to gain from its
    // packets, so they are passed over.
    for (int k = 0; k < nsettled; k++) {
        if (!settled[k].complete) continue;
        for (int f = 0; f < dl.nfiles; f++)
            if (strcmp(dl.files[f].path, settled[k].sat_path) == 0) dl.files[f].settled = 1;
    }
    chunk_t *cs = NULL;
    int n = 0, ncaps = 0;
    if (load_camera_chunks(db, since, after_id, &dl, &cs, &n) == 0 && n > 0) {
        camcmd_t *cmds = NULL;
        int ncmds = load_camera_commands(db, &cmds);
        // The camera sentences and the JPEGs made on board are put together
        // apart, each from its own packets in time order.
        chunk_t *sent = (chunk_t *) malloc((size_t) n * sizeof *sent);
        chunk_t *jpgs = (chunk_t *) malloc((size_t) n * sizeof *jpgs);
        if (sent != NULL && jpgs != NULL) {
            int ns = 0, nj = 0;
            for (int k = 0; k < n; k++) {
                if (cs[k].file < 0) sent[ns++] = cs[k];
                else jpgs[nj++] = cs[k];
            }
            capture_t *a = NULL, *b = NULL;
            int na = build_captures(sent, ns, cmds, ncmds, &a);
            int nb = build_jpg_captures(jpgs, nj, &dl, cmds, ncmds, &b);
            capture_t *all = (capture_t *) realloc(a, (size_t) (na + nb > 0 ? na + nb : 1)
                                                      * sizeof *all);
            if (all != NULL) {
                if (nb > 0) memcpy(all + na, b, (size_t) nb * sizeof *b);
                ncaps = na + nb;
                qsort(all, (size_t) ncaps, sizeof *all, by_newest_first);
                *out = all;
                free(b);
            } else {
                free_captures(a, na);
                free_captures(b, nb);
            }
        }
        free(sent);
        free(jpgs);
        free(cmds);
    }
    for (int k = 0; k < n; k++) free(cs[k].data);
    free(cs);
    free_jpg_downloads(&dl);
    return ncaps;
}

// ---- the cache -------------------------------------------------------------
//
// Pictures taken (or, with no capture command on record, first downloaded)
// more than a week before the cache was written are kept in it, as built,
// and so is every picture that has come down whole (capture_complete),
// whatever its age; the rest are rebuilt from the DB at every start (see
// viewer_cache.h for the policy). A capture goes into the file as its
// struct followed by its file bytes, which of them arrived, and its JPEG;
// the textures are made from the JPEG once the window is up, as for a
// capture built from the DB.

#define CAM_CACHE_NAME "frontiersat_camera_viewer"
// The attitudes keep a cache of their own (beacon_attitude.h).
#define CAM_ATTITUDE_CACHE_NAME "frontiersat_camera_viewer_attitude"

// What a load says about where its captures came from, for the viewer to
// pass on.
typedef struct {
    int    from_cache;   // captures read out of the cache
    int    newer;        // newer downloads of cached pictures left out
    double cutoff_ms;    // the cache holds pictures from before this
} load_note_t;

// Whether a picture belongs in a cache whose cutoff is cutoff_ms.
static int cacheable(const capture_t *c, double cutoff_ms)
{
    return capture_moment(c) < cutoff_ms || c->complete;
}

static int count_cacheable(const capture_t *caps, int n, double cutoff_ms)
{
    int nc = 0;
    for (int k = 0; k < n; k++) nc += cacheable(&caps[k], cutoff_ms);
    return nc;
}

static void write_cache(const char *db_path, const capture_t *caps, int n,
                        double cutoff_ms, long long max_id)
{
    viewer_cache_info_t info = { .cutoff_ms = cutoff_ms, .max_id = max_id };
    viewer_cache_writer_t w;
    if (viewer_cache_create(&w, CAM_CACHE_NAME, db_path, &info) != 0) {
        fprintf(stderr, "frontiersat_camera_viewer: cannot write the cache; "
                        "every start will rebuild\n");
        return;
    }
    int nc = count_cacheable(caps, n, cutoff_ms);
    viewer_cache_write(&w, &nc, sizeof nc);
    for (int k = 0; k < n; k++) {
        const capture_t *c = &caps[k];
        if (!cacheable(c, cutoff_ms)) continue;
        viewer_cache_write(&w, c, sizeof *c);
        viewer_cache_write(&w, c->buf, (size_t) c->size);
        viewer_cache_write(&w, c->present, (size_t) c->size);
        viewer_cache_write(&w, c->jpg, (size_t) c->jpg_len);
    }
    if (viewer_cache_commit(&w) != 0)
        fprintf(stderr, "frontiersat_camera_viewer: cannot write the cache %s\n", w.path);
}

// The captures in an open cache file. Returns the count, or -1 if the file is
// damaged.
static int read_cache(FILE *f, capture_t **out)
{
    *out = NULL;
    int n = 0;
    if (viewer_cache_read(f, &n, sizeof n) != 0 || n < 0 || n > 100000) return -1;
    capture_t *caps = (capture_t *) calloc((size_t) (n > 0 ? n : 1), sizeof *caps);
    if (caps == NULL) return -1;
    for (int k = 0; k < n; k++) {
        capture_t *c = &caps[k];
        if (viewer_cache_read(f, c, sizeof *c) != 0 || c->size < 0 || c->jpg_len < 0) {
            memset(c, 0, sizeof *c);
            free_captures(caps, k);
            return -1;
        }
        // The writer's pointers and textures mean nothing here.
        c->tex_ok = 0;
        c->fav = 0;
        c->buf = viewer_cache_read_alloc(f, (size_t) c->size);
        c->present = c->buf ? viewer_cache_read_alloc(f, (size_t) c->size) : NULL;
        c->jpg = c->present ? viewer_cache_read_alloc(f, (size_t) c->jpg_len) : NULL;
        if (c->jpg == NULL) {
            free_captures(caps, k + 1);
            return -1;
        }
    }
    *out = caps;
    return n;
}

// Load the captures to show: the cached ones and the rest rebuilt from the
// DB, or with `rebuild` (or no usable cache) every one of them rebuilt, and
// the cache written afresh. Returns the count (0 on any failure). Used at
// startup and on F5 (shift-F5 rebuilds).
static int load_captures(const char *db_path, int rebuild, capture_t **out,
                         load_note_t *note)
{
    *out = NULL;
    memset(note, 0, sizeof *note);
    sqlite3 *db = NULL;
    if (sqlite3_open_v2(db_path, &db, SQLITE_OPEN_READONLY, NULL) != SQLITE_OK) {
        fprintf(stderr, "frontiersat_camera_viewer: cannot open %s: %s\n",
                db_path, db ? sqlite3_errmsg(db) : "open failed");
        if (db) sqlite3_close(db);
        return 0;
    }
    // Read before the packets are, so a row that lands during the load is
    // looked at again next time rather than never.
    long long max_id = viewer_cache_db_max_id(db);
    double cutoff = viewer_cache_now_ms() - VIEWER_CACHE_SETTLED_MS;

    viewer_cache_info_t ci = {0};
    capture_t *cached = NULL;
    int nc = -1;
    FILE *cf = (rebuild || max_id < 0) ? NULL
             : viewer_cache_open(CAM_CACHE_NAME, db_path, max_id, &ci);
    if (cf != NULL) {
        nc = read_cache(cf, &cached);
        fclose(cf);
    }

    if (nc < 0) {
        int n = captures_from_db(db, NULL, 0, NULL, 0, out);
        sqlite3_close(db);
        if (n > 0 && max_id >= 0) write_cache(db_path, *out, n, cutoff, max_id);
        return n;
    }

    char since[32];
    viewer_cache_iso(ci.cutoff_ms - VIEWER_CACHE_MARGIN_MS, since, sizeof since);
    capture_t *fresh = NULL;
    int nf = captures_from_db(db, since, ci.max_id, cached, nc, &fresh);
    sqlite3_close(db);

    // A fresh capture from before the cutoff, or that is one of the cached
    // pictures, is part of one the cache already holds: the stretch of its
    // download that falls inside the window. Only packets the cache has not
    // seen make it worth telling the operator about.
    capture_t *all = (capture_t *) malloc((size_t) (nc + nf > 0 ? nc + nf : 1) * sizeof *all);
    if (all == NULL) {
        free_captures(cached, nc);
        free_captures(fresh, nf);
        return 0;
    }
    int n = 0, whole = 0;
    for (int k = 0; k < nc; k++) all[n++] = cached[k];
    for (int k = 0; k < nf; k++) {
        capture_t *c = &fresh[k];
        int known = 0;
        for (int j = 0; j < nc && !known; j++)
            known = same_picture(c->buf, c->present, c->size, c->sat_path,
                                 cached[j].buf, cached[j].present, cached[j].size,
                                 cached[j].sat_path);
        if (!known && capture_moment(c) >= ci.cutoff_ms) {
            all[n++] = *c;
            whole += c->complete;
            continue;
        }
        if (c->max_id > ci.max_id) note->newer++;
        free(c->buf); free(c->present); free(c->jpg);
    }
    free(cached);
    free(fresh);
    qsort(all, (size_t) n, sizeof *all, by_newest_first);
    note->from_cache = nc;
    note->cutoff_ms = ci.cutoff_ms;

    // Move the cutoff up to a week ago once it has fallen a day behind. The
    // pictures that cross it were rebuilt whole just now, every packet of
    // theirs having come down after the picture was taken. Otherwise write
    // the cache again, at the cutoff it has, when a picture has come down
    // whole since it was written. Either is held back while there are newer
    // downloads the cache has not taken in, which a new cache would forget.
    double keep = cutoff - ci.cutoff_ms >= VIEWER_CACHE_ROLL_MS ? cutoff
                : whole > 0 ? ci.cutoff_ms : -1.0;
    if (note->newer == 0 && keep > 0.0) {
        write_cache(db_path, all, n, keep, max_id);
        note->from_cache = count_cacheable(all, n, keep);
        note->cutoff_ms = keep;
    }
    *out = all;
    return n;
}

// The line that says the DB has downloads of cached pictures the cache has not
// taken in; "" when it has none.
static void newer_note(const load_note_t *note, char *out, size_t n)
{
    out[0] = '\0';
    if (note->newer == 0) return;
    char day[24];
    fmt_utc_s(note->cutoff_ms, day, sizeof day);
    day[10] = '\0';
    snprintf(out, n, "%d newer download%s of pictures from before %s not shown: "
             "shift-F5 rebuilds them", note->newer, note->newer == 1 ? "" : "s", day);
}

// ---- textures --------------------------------------------------------------

// Decode each capture's JPEG into a texture, with a histogram-equalized and a
// colour-stretched copy beside it, so that e and t switch between them at no
// cost, and the autoscale range of each. A picture with too many missing
// bytes can fail to decode; that capture
// keeps tex_ok = 0 and the viewer says so instead of drawing it. Must run
// after InitWindow.
static void build_textures(capture_t *caps, int n)
{
    for (int k = 0; k < n; k++) {
        capture_t *c = &caps[k];
        c->tex_ok = 0;
        if (c->jpg == NULL || c->jpg_len <= 0) continue;
        Image im = LoadImageFromMemory(".jpg", c->jpg, (int) c->jpg_len);
        if (im.width > 0 && im.height > 0) {
            c->tex = LoadTextureFromImage(im);
            SetTextureFilter(c->tex, TEXTURE_FILTER_BILINEAR);
            ImageFormat(&im, PIXELFORMAT_UNCOMPRESSED_R8G8B8);
            long npix = (long) im.width * im.height;
            cam_jpeg_luma_window((const uint8_t *) im.data, npix,
                                 &c->auto_lo[SHOW_AS_RECEIVED], &c->auto_hi[SHOW_AS_RECEIVED]);
            Image st = ImageCopy(im);
            cam_jpeg_stretch_rgb8((uint8_t *) st.data, npix);
            cam_jpeg_luma_window((const uint8_t *) st.data, npix,
                                 &c->auto_lo[SHOW_STRETCHED], &c->auto_hi[SHOW_STRETCHED]);
            c->tex_st = LoadTextureFromImage(st);
            SetTextureFilter(c->tex_st, TEXTURE_FILTER_BILINEAR);
            UnloadImage(st);
            cam_jpeg_equalize_rgb8((uint8_t *) im.data, npix);
            cam_jpeg_luma_window((const uint8_t *) im.data, npix,
                                 &c->auto_lo[SHOW_EQUALIZED], &c->auto_hi[SHOW_EQUALIZED]);
            c->tex_eq = LoadTextureFromImage(im);
            SetTextureFilter(c->tex_eq, TEXTURE_FILTER_BILINEAR);
            c->tex_ok = 1;
            c->img_w = im.width;
            c->img_h = im.height;
        }
        UnloadImage(im);
    }
}

static void unload_textures(capture_t *caps, int n)
{
    for (int k = 0; k < n; k++) {
        if (!caps[k].tex_ok) continue;
        UnloadTexture(caps[k].tex);
        UnloadTexture(caps[k].tex_eq);
        UnloadTexture(caps[k].tex_st);
        caps[k].tex_ok = 0;
    }
}

// ---- TTF font (pattern from mpi_viewer.c / decode_inspector.c) --------------
// Loads the bundled SourceCodePro-Regular.ttf (next to the binary, the project
// assets/ dir, or $XDG_DATA_HOME), falling back to raylib's bitmap default.

static Font  g_ui_font;
static int   g_ui_font_loaded = 0;
static float g_ui_font_spacing = 1.0f;
static char  g_ui_font_path[1024];

static int load_ui_font(void)
{
    const char *home = getenv("HOME");
    const char *xdg = getenv("XDG_DATA_HOME");
    char cands[5][1024];
    int n = 0;
    if (xdg && xdg[0])
        snprintf(cands[n++], sizeof cands[0], "%s/simple_sat_ops/SourceCodePro-Regular.ttf", xdg);
    if (home && home[0]) {
        snprintf(cands[n++], sizeof cands[0], "%s/.local/share/simple_sat_ops/SourceCodePro-Regular.ttf", home);
        snprintf(cands[n++], sizeof cands[0], "%s/src/simple_sat_ops/assets/SourceCodePro-Regular.ttf", home);
    }
    snprintf(cands[n++], sizeof cands[0], "assets/SourceCodePro-Regular.ttf");
    snprintf(cands[n++], sizeof cands[0], "../assets/SourceCodePro-Regular.ttf");

    // The printable-ASCII range at a large base size, for the globe's labels,
    // which come in sizes of their own: mipmapped, so shrinking it to them
    // samples a level near the size drawn instead of skipping texels.
    int cp[95];
    for (int c = 0x20; c <= 0x7E; c++) cp[c - 0x20] = c;
    for (int i = 0; i < n; i++) {
        if (!FileExists(cands[i])) continue;
        g_ui_font = LoadFontEx(cands[i], 48, cp, 95);
        if (g_ui_font.texture.id != 0) {
            GenTextureMipmaps(&g_ui_font.texture);
            SetTextureFilter(g_ui_font.texture, TEXTURE_FILTER_TRILINEAR);
            snprintf(g_ui_font_path, sizeof g_ui_font_path, "%s", cands[i]);
            return 1;
        }
    }
    fprintf(stderr, "frontiersat_camera_viewer: TTF font not found; using raylib default\n");
    return 0;
}

// The viewer's own text is drawn from a font made at the size it is drawn
// at, times the display's pixel scale (2 on a Retina screen), so each glyph
// lands on whole screen pixels just as the font's outlines were smoothed into
// them. The one 48-pixel font shrunk to every size drawn here came out
// ragged: sampling a texture shrunk three or four times skips most of it. A
// size is made the first time it is drawn, and made again when the window
// moves to a screen of another scale.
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

// Called once a frame, before anything is measured or drawn: a font made for
// one scale must not be thrown away part-way through a frame that has used it.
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
    if (size < 1 || size > UI_FONT_MAX_SIZE || g_size_font_scale <= 0.0f) return &g_ui_font;
    Font *f = &g_size_font[size];
    if (f->texture.id == 0) {
        int cp[95];
        for (int c = 0x20; c <= 0x7E; c++) cp[c - 0x20] = c;
        *f = LoadFontEx(g_ui_font_path, (int) lroundf((float) size * g_size_font_scale), cp, 95);
        if (f->texture.id == 0) {
            *f = (Font){ 0 };
            return &g_ui_font;
        }
        SetTextureFilter(f->texture, TEXTURE_FILTER_BILINEAR);
    }
    return f;
}

static void draw_text(const char *s, int x, int y, int size, Color c)
{
    if (g_ui_font_loaded)
        DrawTextEx(*font_for(size), s, (Vector2){ (float) x, (float) y }, (float) size,
                   g_ui_font_spacing, c);
    else
        DrawText(s, x, y, size, c);
}

// Width of a string as draw_text would render it.
static int text_width(const char *s, int size)
{
    if (g_ui_font_loaded)
        return (int) MeasureTextEx(*font_for(size), s, (float) size, g_ui_font_spacing).x;
    return MeasureText(s, size);
}

// The favourite mark: a five-pointed star centred on (cx, cy), r the radius
// of its points. Each of the ten slices is drawn in both windings, since
// raylib drops a triangle whose corners come in the order it culls.
#define FAV_GOLD ((Color){ 240, 196, 64, 255 })

static void draw_star(int cx, int cy, float r, Color col)
{
    Vector2 o = { (float) cx, (float) cy }, p[11];
    for (int k = 0; k <= 10; k++) {
        float a = -PI / 2.0f + (float) k * PI / 5.0f;
        float rr = (k % 2) ? r * 0.42f : r;
        p[k] = (Vector2){ o.x + rr * cosf(a), o.y + rr * sinf(a) };
    }
    for (int k = 0; k < 10; k++) {
        DrawTriangle(o, p[k], p[k + 1], col);
        DrawTriangle(o, p[k + 1], p[k], col);
    }
}

// Fire once on press, then rapidly while the key is held (after a short delay).
// *cooldown carries the time until the next repeat -- pass one float per key.
static int key_repeat(int key, float *cooldown)
{
    const float delay = 0.30f, rate = 0.06f;
    if (IsKeyPressed(key)) { *cooldown = delay; return 1; }
    if (!IsKeyDown(key)) return 0;
    *cooldown -= GetFrameTime();
    if (*cooldown <= 0.0f) { *cooldown = rate; return 1; }
    return 0;
}

// ---- where the picture sits in its pane ------------------------------------
//
// The picture is drawn at "fit" -- the largest scale the whole of it takes in
// the pane -- times the operator's zoom, and slid by pan. Zoom 1 is fit and is
// the floor, so scrolling back out always lands on the whole picture, and pan
// is held to the picture's own edges so a zoomed-in picture always covers the
// pane. The cursor-anchored zoom and the drag both come through here, so the
// clamping lives in one place.
#define CAM_ZOOM_MAX 40.0f

static Rectangle picture_dst(const capture_t *c, int px, int py, int pw, int ph,
                             float zoom, Vector2 *pan)
{
    float fit_x = (float) pw / (float) c->img_w;
    float fit_y = (float) ph / (float) c->img_h;
    float fit = fit_x < fit_y ? fit_x : fit_y;
    float dw = c->img_w * fit * zoom, dh = c->img_h * fit * zoom;
    // Nothing to slide while the whole picture fits.
    float lim_x = dw > pw ? (dw - pw) / 2.0f : 0.0f;
    float lim_y = dh > ph ? (dh - ph) / 2.0f : 0.0f;
    if (pan->x >  lim_x) pan->x =  lim_x;
    if (pan->x < -lim_x) pan->x = -lim_x;
    if (pan->y >  lim_y) pan->y =  lim_y;
    if (pan->y < -lim_y) pan->y = -lim_y;
    Rectangle dst = { px + (pw - dw) / 2.0f + pan->x,
                      py + (ph - dh) / 2.0f + pan->y, dw, dh };
    return dst;
}

// Full screen (on = 1), or back to the window where it was and the size it
// was. A borderless window the size of the screen the window is on, rather
// than raylib's ToggleFullscreen, which on macOS switches the display to
// another resolution (see utils/fullscreen_macos.m). Esc leaves full screen
// rather than quitting while it is on, and quits again once it is off.
static void set_full_screen(int on)
{
#ifdef __APPLE__
    static Vector2 prev_pos = { 0, 0 };
    static int prev_w = 0, prev_h = 0;
    if (on) {
        prev_pos = GetWindowPosition();
        prev_w = GetScreenWidth();
        prev_h = GetScreenHeight();
        int mon = GetCurrentMonitor();
        Vector2 mp = GetMonitorPosition(mon);
        SetWindowState(FLAG_WINDOW_UNDECORATED);
        SetWindowPosition((int) mp.x, (int) mp.y);
        SetWindowSize(GetMonitorWidth(mon), GetMonitorHeight(mon));
    } else {
        ClearWindowState(FLAG_WINDOW_UNDECORATED);
        SetWindowSize(prev_w, prev_h);
        SetWindowPosition((int) prev_pos.x, (int) prev_pos.y);
    }
    sso_set_fullscreen_presentation(GetWindowHandle(), on);
#else
    if (on != (IsWindowState(FLAG_BORDERLESS_WINDOWED_MODE) ? 1 : 0))
        ToggleBorderlessWindowed();
#endif
    SetExitKey(on ? KEY_NULL : KEY_ESCAPE);
}

// Zoom by `step` (a log-scale nudge) about the cursor: note which point of the
// picture the cursor is over, change the scale, then slide the picture so that
// same point is back under the cursor.
static void zoom_at_cursor(const capture_t *c, int px, int py, int pw, int ph,
                           Vector2 m, float step, float *zoom, Vector2 *pan)
{
    Rectangle before = picture_dst(c, px, py, pw, ph, *zoom, pan);
    float ux = (m.x - before.x) / before.width;
    float uy = (m.y - before.y) / before.height;
    float nz = *zoom * expf(step);
    if (nz < 1.0f) nz = 1.0f;
    if (nz > CAM_ZOOM_MAX) nz = CAM_ZOOM_MAX;
    if (nz == *zoom) return;
    *zoom = nz;
    Rectangle after = picture_dst(c, px, py, pw, ph, *zoom, pan);
    pan->x += (m.x - after.x) - ux * after.width;
    pan->y += (m.y - after.y) - uy * after.height;
}

// The export name for a capture: when the picture was taken, or failing that
// when the first pass downloaded it.
static void jpeg_name(const capture_t *c, char *out, size_t n)
{
    snprintf(out, n, "fs_boomcam_%s.jpg", c->id);
}

// Write a capture's JPEG to `path`. Returns 0, or -1 with the reason in
// *status.
static int write_jpeg(const capture_t *c, const char *path, char *status, size_t nstatus)
{
    FILE *f = fopen(path, "wb");
    if (f == NULL) { snprintf(status, nstatus, "cannot write %s", path); return -1; }
    size_t w = fwrite(c->jpg, 1, (size_t) c->jpg_len, f);
    fclose(f);
    if (w != (size_t) c->jpg_len) {
        snprintf(status, nstatus, "short write on %s", path);
        return -1;
    }
    return 0;
}

// Write the selected capture's JPEG to the working directory.
static void save_jpeg(const capture_t *c, char *status, size_t nstatus)
{
    if (c->jpg == NULL || c->jpg_len <= 0) {
        snprintf(status, nstatus, "nothing to save");
        return;
    }
    char path[256];
    jpeg_name(c, path, sizeof path);
    if (write_jpeg(c, path, status, nstatus) == 0)
        snprintf(status, nstatus, "saved %s", path);
}

// Hand the picture to the desktop's image viewer -- Preview on macOS, whatever
// xdg-open picks on Linux. The copy goes to the temporary directory rather than
// the working directory, so this stays a quick look and `s` remains the way to
// keep one. The viewer is launched in the background so a program that does not
// return until its window closes cannot stall the render loop.
static void open_in_system_viewer(const capture_t *c, char *status, size_t nstatus)
{
    if (c->jpg == NULL || c->jpg_len <= 0) {
        snprintf(status, nstatus, "nothing to open");
        return;
    }
    const char *tmp = getenv("TMPDIR");
    if (tmp == NULL || tmp[0] == '\0') tmp = "/tmp";
    size_t tlen = strlen(tmp);
    while (tlen > 1 && tmp[tlen - 1] == '/') tlen--;      // TMPDIR often ends in '/'

    char name[64];
    jpeg_name(c, name, sizeof name);
    char path[512];
    snprintf(path, sizeof path, "%.*s/%s", (int) tlen, tmp, name);
    if (write_jpeg(c, path, status, nstatus) != 0) return;

#if defined(__APPLE__)
    const char *opener = "open";
#else
    const char *opener = "xdg-open";
#endif
    char cmd[640];
    snprintf(cmd, sizeof cmd, "%s '%s' >/dev/null 2>&1 &", opener, path);
    if (system(cmd) != 0) snprintf(status, nstatus, "%s failed on %s", opener, path);
    else snprintf(status, nstatus, "opened %s", name);
}

// ---- what the viewer remembers between runs --------------------------------
//
// A short text file of key=value lines:
//
//   selected=20260820_072204
//   favourites_only=1
//   favourite=20260601_181502
//   favourite=20260820_072204
//   brightness=20260904_051230 12 31
//
// A brightness line is a picture's range set by hand with z x c v: the
// darkest and brightest levels shown, 0 <= low < high <= 255.
//
// Pictures are named by their id (see capture_t), so the file means the same
// thing whichever database is open and however the list is ordered. The
// favourites and ranges are kept as names, not as flags on the open list, so
// one that this database does not hold is carried over untouched rather than
// forgotten the next time the file is written.

#define STATE_RELPATH ".local/state/simple_sat_ops/frontiersat_camera_viewer.state"
#define MAX_FAVOURITES 512
#define MAX_RANGES 512

typedef struct {
    char id[24];
    int  lo, hi;
} pic_range_t;

typedef struct {
    char selected[24];
    int  favourites_only;
    char fav[MAX_FAVOURITES][24];
    int  nfav;
    pic_range_t range[MAX_RANGES];
    int  nrange;
} viewer_state_t;

static int state_path(char *out, size_t n)
{
    const char *home = getenv("HOME");
    if (home == NULL || home[0] == '\0') return -1;
    int w = snprintf(out, n, "%s/%s", home, STATE_RELPATH);
    return (w > 0 && (size_t) w < n) ? 0 : -1;
}

static int state_find_fav(const viewer_state_t *s, const char *id)
{
    for (int k = 0; k < s->nfav; k++)
        if (strcmp(s->fav[k], id) == 0) return k;
    return -1;
}

static int state_find_range(const viewer_state_t *s, const char *id)
{
    for (int k = 0; k < s->nrange; k++)
        if (strcmp(s->range[k].id, id) == 0) return k;
    return -1;
}

// A missing or unreadable file is a first run: everything starts empty.
static void state_load(viewer_state_t *s)
{
    memset(s, 0, sizeof *s);
    char path[1024];
    if (state_path(path, sizeof path) != 0) return;
    FILE *f = fopen(path, "r");
    if (f == NULL) return;
    char line[128];
    while (fgets(line, sizeof line, f) != NULL) {
        line[strcspn(line, "\r\n")] = '\0';
        char *eq = strchr(line, '=');
        if (eq == NULL) continue;
        *eq = '\0';
        const char *val = eq + 1;
        if (strcmp(line, "selected") == 0)
            snprintf(s->selected, sizeof s->selected, "%s", val);
        else if (strcmp(line, "favourites_only") == 0)
            s->favourites_only = atoi(val) != 0;
        else if (strcmp(line, "favourite") == 0 && val[0] != '\0'
                 && s->nfav < MAX_FAVOURITES && state_find_fav(s, val) < 0)
            snprintf(s->fav[s->nfav++], sizeof s->fav[0], "%s", val);
        else if (strcmp(line, "brightness") == 0 && s->nrange < MAX_RANGES) {
            pic_range_t r = {0};
            if (sscanf(val, "%23s %d %d", r.id, &r.lo, &r.hi) == 3
                && r.lo >= 0 && r.lo < r.hi && r.hi <= 255
                && state_find_range(s, r.id) < 0)
                s->range[s->nrange++] = r;
        }
    }
    fclose(f);
}

// Written to a temporary name and renamed over the old file, so a crash
// part-way through never leaves the favourites half written. Returns 0, or -1
// when the file could not be written (the viewer carries on regardless).
static int state_save(const viewer_state_t *s)
{
    char path[1024], tmp[1100];
    if (state_path(path, sizeof path) != 0) return -1;
    if (sso_mkdir_p_for_file(path) != 0) return -1;
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    if (f == NULL) return -1;
    fprintf(f, "# frontiersat_camera_viewer: the last picture looked at, the favourites\n"
               "# and the brightness ranges set by hand\n");
    fprintf(f, "selected=%s\n", s->selected);
    fprintf(f, "favourites_only=%d\n", s->favourites_only);
    for (int k = 0; k < s->nfav; k++) fprintf(f, "favourite=%s\n", s->fav[k]);
    for (int k = 0; k < s->nrange; k++)
        fprintf(f, "brightness=%s %d %d\n", s->range[k].id, s->range[k].lo, s->range[k].hi);
    int bad = ferror(f);
    if (fclose(f) != 0) bad = 1;
    if (bad || rename(tmp, path) != 0) { remove(tmp); return -1; }
    return 0;
}

static void mark_favourites(capture_t *caps, int n, const viewer_state_t *s)
{
    for (int k = 0; k < n; k++) caps[k].fav = state_find_fav(s, caps[k].id) >= 0;
}

// The rows the list shows, as capture indices: every picture, or only the
// favourites. Returns the row count.
static int build_rows(const capture_t *caps, int n, int favourites_only, int *rows)
{
    int nr = 0;
    for (int k = 0; k < n; k++)
        if (!favourites_only || caps[k].fav) rows[nr++] = k;
    return nr;
}

// The row a capture sits on, or -1 when the list is not showing it.
static int row_of(const int *rows, int nrows, int cap)
{
    for (int r = 0; r < nrows; r++) if (rows[r] == cap) return r;
    return -1;
}

static int capture_by_id(const capture_t *caps, int n, const char *id)
{
    for (int k = 0; k < n; k++) if (strcmp(caps[k].id, id) == 0) return k;
    return -1;
}

// ---- brightness range ------------------------------------------------------

// The range of levels picture c is drawn over, shown as `show`: 0..255 when
// fixed, its autoscale range when auto, and its range set by hand when
// manual -- or, until z x c v have set one, its autoscale range.
static void shown_range(const capture_t *c, int show, int mode,
                        const viewer_state_t *vs, int *lo, int *hi)
{
    *lo = 0;
    *hi = 255;
    if (mode == RANGE_FIXED) return;
    int k = mode == RANGE_MANUAL ? state_find_range(vs, c->id) : -1;
    *lo = k >= 0 ? vs->range[k].lo : c->auto_lo[show];
    *hi = k >= 0 ? vs->range[k].hi : c->auto_hi[show];
}

// The shader that maps each colour linearly from the range's darkest level
// (lo) to black and its brightest (hi) to white, clipping beyond. lo and hi
// are in the texture's 0..1 units. GLSL 120 for a GL 2.1 context, 330
// otherwise, as decode_inspector does.
static Shader load_range_shader(void)
{
    static const char *FRAG_330 =
        "#version 330\n"
        "in vec2 fragTexCoord;\n"
        "in vec4 fragColor;\n"
        "uniform sampler2D texture0;\n"
        "uniform float lo;\n"
        "uniform float hi;\n"
        "out vec4 finalColor;\n"
        "void main() {\n"
        "    vec4 t = texture(texture0, fragTexCoord);\n"
        "    finalColor = vec4(clamp((t.rgb - lo) / (hi - lo), 0.0, 1.0), t.a) * fragColor;\n"
        "}\n";
    static const char *FRAG_120 =
        "#version 120\n"
        "varying vec2 fragTexCoord;\n"
        "varying vec4 fragColor;\n"
        "uniform sampler2D texture0;\n"
        "uniform float lo;\n"
        "uniform float hi;\n"
        "void main() {\n"
        "    vec4 t = texture2D(texture0, fragTexCoord);\n"
        "    gl_FragColor = vec4(clamp((t.rgb - lo) / (hi - lo), 0.0, 1.0), t.a) * fragColor;\n"
        "}\n";
    return LoadShaderFromMemory(NULL, rlGetVersion() == RL_OPENGL_21 ? FRAG_120 : FRAG_330);
}

// ---- main ------------------------------------------------------------------

int main(int argc, char **argv)
{
    if (sso_version_handle(argc, argv, "frontiersat_camera_viewer")) return 0;

    const char *db_arg = NULL;
    int rebuild = 0;
    for (int i = 1; i < argc; i++) {
        if (strncmp(argv[i], "--db=", 5) == 0) db_arg = argv[i] + 5;
        else if (strcmp(argv[i], "--rebuild-cache") == 0) rebuild = 1;
        else if (strcmp(argv[i], "--help") == 0) {
            printf("Usage: frontiersat_camera_viewer [--db=<packet_db.sqlite>] [--rebuild-cache]\n"
                   "Look at FrontierSat's boom-camera pictures rebuilt from the packet DB.\n"
                   "The left panel lists captures, newest first, one row per picture; F5 re-reads the DB.\n"
                   "Pictures taken more than a week ago come out of a cache in\n"
                   "~/.cache/simple_sat_ops/ and are rebuilt only by shift-F5 or\n"
                   "--rebuild-cache; the viewer says when the DB has newer downloads\n"
                   "of them than the cache.\n"
                   "e shows the picture histogram-equalized, t with its colours stretched to\n"
                   "full scale; the same key again shows it as received.\n"
                   "a cycles the brightness range: full (as received), autoscaled, set by hand.\n"
                   "z/x lower/raise the darkest level shown, c/v the brightest (shift: 8 levels);\n"
                   "they set this picture's own range and switch to it.\n"
                   "f tags a favourite, shift-F shows the favourites only. Favourites, that\n"
                   "choice, the hand-set ranges and the last picture viewed are kept in\n"
                   "~/" STATE_RELPATH ".\n");
            return 0;
        } else {
            fprintf(stderr, "frontiersat_camera_viewer: unknown option '%s' (try --help)\n", argv[i]);
            return 1;
        }
    }

    char db_default[1024];
    const char *db_path = db_arg;
    if (db_path == NULL) {
        if (packet_db_default_path(db_default, sizeof db_default) != 0) {
            fprintf(stderr, "frontiersat_camera_viewer: no DB path "
                            "(set $SSO_PACKET_DB or pass --db=)\n");
            return 1;
        }
        db_path = db_default;
    }

    fprintf(stderr, "frontiersat_camera_viewer: rebuilding camera captures from %s ...\n", db_path);
    capture_t *caps = NULL;
    load_note_t note;
    int ncaps = load_captures(db_path, rebuild, &caps, &note);
    if (ncaps == 0) {
        fprintf(stderr, "frontiersat_camera_viewer: no boom-camera captures found.\n");
        return 1;
    }
    fprintf(stderr, "frontiersat_camera_viewer: %d capture%s",
            ncaps, ncaps == 1 ? "" : "s");
    if (note.from_cache > 0) fprintf(stderr, ", %d of them from the cache", note.from_cache);
    fprintf(stderr, ".\n");
    char newer[160];
    newer_note(&note, newer, sizeof newer);
    if (newer[0]) fprintf(stderr, "frontiersat_camera_viewer: %s.\n", newer);

    SetTraceLogLevel(LOG_NONE);
    // HIGHDPI draws at the screen's own resolution on a Retina display, where
    // without it the window is drawn at half that and stretched, and every
    // edge of the text with it. Positions and sizes stay in window points.
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_HIGHDPI);
    InitWindow(1280, 800, "frontiersat_camera_viewer");
    SetTargetFPS(60);
    g_ui_font_loaded = load_ui_font();
    build_textures(caps, ncaps);
    Shader range_shader = load_range_shader();
    int loc_lo = GetShaderLocation(range_shader, "lo");
    int loc_hi = GetShaderLocation(range_shader, "hi");

    // The globe under the capture list. The map and the element sets are read
    // once here; the track itself is built the first time round the loop.
    globe_t globe = {0};
    globe.zoom = GLOBE_ZOOM_MIN;
    globe.fov_across_deg = CAM_FOV_ACROSS_DEG;
    globe.fov_down_deg   = CAM_FOV_DOWN_DEG;
    globe_set_font(g_ui_font, g_ui_font_loaded, g_ui_font_spacing);
    globe_load_map(&globe, "frontiersat_camera_viewer");
    if (globe_load_tles(db_path) == 0)
        fprintf(stderr, "frontiersat_camera_viewer: no FrontierSat TLEs in the "
                        "DB; the globe will show no ground track\n");
    // The attitudes the extended beacons and the ADCS's SD-card logs
    // carry, for drawing which way the camera was facing when the picture's
    // own header does not say. With neither near the moment, the globe shows
    // the ground track on its own.
    beacon_attitude_load(db_path, CAM_ATTITUDE_CACHE_NAME, rebuild);

#ifdef __APPLE__
    sso_install_pinch_monitor();
#endif

    const int LEFT_W = 340;

    // What the last run left: the picture it was on, whether it was showing
    // only the favourites, and the favourites themselves. A picture that
    // has gone (another database, say) falls back to the newest.
    viewer_state_t vs;
    state_load(&vs);
    mark_favourites(caps, ncaps, &vs);
    int *rows = (int *) malloc((size_t) ncaps * sizeof(int));
    if (rows == NULL) { fprintf(stderr, "frontiersat_camera_viewer: out of memory\n"); return 1; }
    int nrows = build_rows(caps, ncaps, vs.favourites_only, rows);
    if (nrows == 0) {
        vs.favourites_only = 0;
        nrows = build_rows(caps, ncaps, 0, rows);
    }
    int sel = capture_by_id(caps, ncaps, vs.selected);
    if (sel < 0 || row_of(rows, nrows, sel) < 0) sel = rows[0];
    // How the picture is being looked at: 1 is the whole picture fitted to the
    // pane, pan is how far it has been dragged from the middle. Both go back
    // to the start with every change of picture.
    float zoom = 1.0f;
    Vector2 pan = { 0, 0 };
    int dragging = 0;
    // How the picture is shown: as received, histogram-equalized (e) or with
    // its colours stretched (t), and over which brightness range (a). Both
    // stay as set from one picture to the next, and every run opens on the
    // pictures as received.
    int show = SHOW_AS_RECEIVED;
    int range_mode = RANGE_FIXED;
    // A range set by hand is written to the state file once z x c v are
    // let go, not at every step while one is held.
    int range_unsaved = 0;
    char status[160] = "";
    float status_left = 0.0f;
    float rep_up = 0, rep_down = 0, rep_j = 0, rep_k = 0;
    float rep_z = 0, rep_x = 0, rep_c = 0, rep_v = 0;
    // Where the capture list is scrolled to, in pixels. The reader's, not
    // the selection's: it is pulled back only far enough to keep the
    // selected picture in view, so scrolling away to look at the rest of
    // the list stays where you put it.
    float list_px = 0.0f;
    int   last_sel = -1;
    // Full screen (Enter): the picture alone, filling the screen. What it is
    // shows along the bottom for a few seconds after it comes up.
    int   full = 0;
    float caption_left = 0.0f;

    while (!WindowShouldClose()) {
        check_font_scale();
        capture_t *c = &caps[sel];

        // The picture's pane, which the mouse handling below and the drawing
        // further down both need: the whole screen in full screen.
        int sw = GetScreenWidth(), sh = GetScreenHeight();
        const int info_h = 152;
        int rx = LEFT_W + 20;
        int px = rx, py = 70;
        int pw = sw - rx - 20, ph = sh - py - info_h;
        if (full) { px = 0; py = 0; pw = sw; ph = sh; }
        if (pw < 40) pw = 40;
        if (ph < 40) ph = 40;

        // The left column: the capture list above, the globe below. Worked out
        // before the input, since a press on the globe and a press on the list
        // are told apart by where the two panels are. A window too short to
        // hold the globe gives the whole column to the list.
        const int row_h = 44, list_top = 40;
        int col_bottom = sh - FOOTER_H;
        int globe_h = GLOBE_PANEL_H;
        int room = col_bottom - list_top - 2 * row_h;
        if (globe_h > room) globe_h = room;
        if (globe_h < GLOBE_PANEL_MIN_H) globe_h = 0;
        int globe_y = col_bottom - globe_h;
        int list_h = (globe_h ? globe_y : col_bottom) - list_top;
        if (list_h < 0) list_h = 0;

        // ---- input ----
        // Enter: full screen, or back to the window; Esc leaves it too.
        if (IsKeyPressed(KEY_ENTER) || (full && IsKeyPressed(KEY_ESCAPE))) {
            full = !full;
            set_full_screen(full);
            caption_left = full ? 4.0f : 0.0f;
        }

        // The globe takes its own drags and its own wheel, so scrolling over
        // it zooms rather than running the list underneath it. Neither is on
        // the screen in full screen.
        if (globe_h > 0 && !full) globe_input(&globe, 0, globe_y, LEFT_W, globe_h);

        // The capture list: the wheel scrolls it, a press picks a picture.
        // The same handling mpi_viewer's experiment list has, so the two
        // read alike.
        int moved = 0;
        if (!full) {
            Vector2 lm = GetMousePosition();
            int over_list = lm.x >= 0 && lm.x < LEFT_W && lm.y >= list_top
                            && lm.y < list_top + list_h;
            if (over_list) list_px -= GetMouseWheelMove() * (float) row_h;
            if (over_list && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                int r = (int) ((lm.y - (float) list_top + list_px) / (float) row_h);
                if (r >= 0 && r < nrows && rows[r] != sel) { sel = rows[r]; moved = 1; }
            }
        }
        // Up and Down (or j and k) step through the rows on show, so with
        // the favourites filter on they skip from favourite to favourite.
        int srow = row_of(rows, nrows, sel);
        int go_down = key_repeat(KEY_DOWN, &rep_down) | key_repeat(KEY_J, &rep_j);
        int go_up   = key_repeat(KEY_UP, &rep_up)     | key_repeat(KEY_K, &rep_k);
        if (go_down && srow < nrows - 1) { sel = rows[srow + 1]; moved = 1; }
        if (go_up   && srow > 0)         { sel = rows[srow - 1]; moved = 1; }

        // f tags or untags the picture on show. With only the favourites
        // on show, untagging one takes it off the list, so the selection
        // moves to the row that slid into its place -- and untagging the
        // last one goes back to the whole list rather than to an empty one.
        int shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
        if (IsKeyPressed(KEY_F) && !shift) {
            int k = state_find_fav(&vs, caps[sel].id);
            if (k >= 0) {
                memmove(vs.fav[k], vs.fav[k + 1], (size_t) (vs.nfav - k - 1) * sizeof vs.fav[0]);
                vs.nfav--;
                snprintf(status, sizeof status, "taken off the favourites");
            } else if (vs.nfav < MAX_FAVOURITES) {
                snprintf(vs.fav[vs.nfav++], sizeof vs.fav[0], "%s", caps[sel].id);
                snprintf(status, sizeof status, "added to the favourites");
            } else {
                snprintf(status, sizeof status, "favourites full (%d)", MAX_FAVOURITES);
            }
            mark_favourites(caps, ncaps, &vs);
            nrows = build_rows(caps, ncaps, vs.favourites_only, rows);
            if (nrows == 0) {
                vs.favourites_only = 0;
                nrows = build_rows(caps, ncaps, 0, rows);
                snprintf(status, sizeof status, "no favourites left; showing every picture");
            }
            if (row_of(rows, nrows, sel) < 0) {
                sel = rows[srow < nrows ? srow : nrows - 1];
                moved = 1;
            }
            last_sel = -1;
            if (state_save(&vs) != 0) snprintf(status, sizeof status, "could not write the state file");
            status_left = 6.0f;
        }
        // shift-F switches between every picture and only the favourites.
        if (IsKeyPressed(KEY_F) && shift) {
            int want = !vs.favourites_only;
            if (want && build_rows(caps, ncaps, 1, rows) == 0) {
                snprintf(status, sizeof status, "no favourites yet -- f tags the picture on show");
            } else {
                vs.favourites_only = want;
                snprintf(status, sizeof status, want ? "showing the favourites only"
                                                     : "showing every picture");
                if (state_save(&vs) != 0) snprintf(status, sizeof status, "could not write the state file");
            }
            nrows = build_rows(caps, ncaps, vs.favourites_only, rows);
            if (row_of(rows, nrows, sel) < 0) { sel = rows[0]; moved = 1; }
            last_sel = -1;
            status_left = 6.0f;
        }
        if (moved) {
            c = &caps[sel];
            zoom = 1.0f;
            pan = (Vector2){ 0, 0 };
            if (full) caption_left = 4.0f;
        }

        // Scroll or pinch over the picture to zoom, drag it to move it about.
        Vector2 m = GetMousePosition();
        int over_pic = m.x >= px && m.x < px + pw && m.y >= py && m.y < py + ph;
        float step = 0.0f;
#ifdef __APPLE__
        step += g_sso_pinch_delta;
        g_sso_pinch_delta = 0.0f;
#endif
        if (over_pic) step += 0.14f * GetMouseWheelMove();
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) dragging = 0;
        if (over_pic && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) dragging = 1;
        if (c->tex_ok) {
            if (over_pic && step != 0.0f)
                zoom_at_cursor(c, px, py, pw, ph, m, step, &zoom, &pan);
            if (dragging) {
                Vector2 d = GetMouseDelta();
                pan.x += d.x;
                pan.y += d.y;
            }
        }

        // e: the picture histogram-equalized; t: its colours stretched to
        // full scale. One filter at a time, and the same key again goes back
        // to the picture as received. Only the screen changes; s and o still
        // hand over the JPEG as received.
        if (IsKeyPressed(KEY_E) || IsKeyPressed(KEY_T)) {
            int want = IsKeyPressed(KEY_E) ? SHOW_EQUALIZED : SHOW_STRETCHED;
            show = show == want ? SHOW_AS_RECEIVED : want;
            snprintf(status, sizeof status, "%s",
                     show == SHOW_EQUALIZED ? "showing the picture histogram-equalized"
                     : show == SHOW_STRETCHED ? "showing the picture with its colours stretched"
                     : "showing the picture as received");
            status_left = 6.0f;
        }
        // a: the brightness range, full -> autoscaled -> set by hand -> full.
        if (IsKeyPressed(KEY_A)) {
            range_mode = (range_mode + 1) % RANGE_N;
            snprintf(status, sizeof status, "%s",
                     range_mode == RANGE_AUTO ? "brightness autoscaled, 1st to 99th percentile"
                     : range_mode == RANGE_MANUAL ? "brightness set by hand: z/x darkest, c/v brightest"
                     : "brightness over the full range, as received");
            status_left = 6.0f;
        }
        // z and x lower and raise the darkest level shown, c and v the
        // brightest, one level a step or eight with shift. They work on this
        // picture's own range, starting from whatever range is on show, and
        // switch to it.
        {
            int dz = key_repeat(KEY_Z, &rep_z), dx = key_repeat(KEY_X, &rep_x);
            int dc = key_repeat(KEY_C, &rep_c), dv = key_repeat(KEY_V, &rep_v);
            if ((dz || dx || dc || dv) && c->tex_ok) {
                int lo, hi;
                shown_range(c, show, range_mode, &vs, &lo, &hi);
                int k = state_find_range(&vs, c->id);
                if (k < 0 && vs.nrange < MAX_RANGES) {
                    k = vs.nrange++;
                    snprintf(vs.range[k].id, sizeof vs.range[k].id, "%s", c->id);
                }
                if (k < 0) {
                    snprintf(status, sizeof status, "brightness ranges full (%d)", MAX_RANGES);
                    status_left = 6.0f;
                } else {
                    pic_range_t *r = &vs.range[k];
                    r->lo = lo;
                    r->hi = hi;
                    int step = shift ? 8 : 1;
                    if (dz) r->lo -= step;
                    if (dx) r->lo += step;
                    if (r->lo < 0) r->lo = 0;
                    if (r->lo > r->hi - 1) r->lo = r->hi - 1;
                    if (dc) r->hi -= step;
                    if (dv) r->hi += step;
                    if (r->hi > 255) r->hi = 255;
                    if (r->hi < r->lo + 1) r->hi = r->lo + 1;
                    if (range_mode != RANGE_MANUAL) {
                        snprintf(status, sizeof status, "brightness set by hand for this picture");
                        status_left = 6.0f;
                    }
                    range_mode = RANGE_MANUAL;
                    range_unsaved = 1;
                }
            }
        }
        if (range_unsaved && !IsKeyDown(KEY_Z) && !IsKeyDown(KEY_X)
            && !IsKeyDown(KEY_C) && !IsKeyDown(KEY_V)) {
            if (state_save(&vs) != 0) {
                snprintf(status, sizeof status, "could not write the state file");
                status_left = 6.0f;
            }
            range_unsaved = 0;
        }
        if (IsKeyPressed(KEY_S)) { save_jpeg(c, status, sizeof status); status_left = 6.0f; }
        if (IsKeyPressed(KEY_O)) { open_in_system_viewer(c, status, sizeof status); status_left = 6.0f; }
        // F5 re-reads the DB; shift-F5 rebuilds the cached pictures too, and
        // the cache with them.
        if (IsKeyPressed(KEY_F5)) {
            int full = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            capture_t *nc = NULL;
            load_note_t nnote;
            int nn = load_captures(db_path, full, &nc, &nnote);
            int *nr = nn > 0 ? (int *) realloc(rows, (size_t) nn * sizeof(int)) : NULL;
            if (nr != NULL) {
                // Stay on the same picture, found by name: a new picture at
                // the top of the list moves every row below it down one.
                char keep[24];
                snprintf(keep, sizeof keep, "%s", caps[sel].id);
                unload_textures(caps, ncaps);
                free_captures(caps, ncaps);
                caps = nc; ncaps = nn;
                rows = nr;
                build_textures(caps, ncaps);
                mark_favourites(caps, ncaps, &vs);
                nrows = build_rows(caps, ncaps, vs.favourites_only, rows);
                if (nrows == 0) {
                    vs.favourites_only = 0;
                    nrows = build_rows(caps, ncaps, 0, rows);
                }
                sel = capture_by_id(caps, ncaps, keep);
                if (sel < 0 || row_of(rows, nrows, sel) < 0) sel = rows[0];
                last_sel = -1;
                c = &caps[sel];
                zoom = 1.0f;
                pan = (Vector2){ 0, 0 };
                globe_load_tles(db_path);
                beacon_attitude_load(db_path, CAM_ATTITUDE_CACHE_NAME, full);
                globe.track_key[0] = 0;      // and a fresh ground track
                note = nnote;
                newer_note(&note, newer, sizeof newer);
                snprintf(status, sizeof status, "%s: %d capture%s",
                         full ? "rebuilt from the whole DB" : "reloaded",
                         ncaps, ncaps == 1 ? "" : "s");
            } else {
                if (nc != NULL) free_captures(nc, nn);
                snprintf(status, sizeof status, "reload found no captures; keeping the old list");
            }
            status_left = 6.0f;
        }
        // g: the globe back to how it opens -- the whole Earth, framed on the
        // track -- from wherever turning and zooming left it.
        if (IsKeyPressed(KEY_G)) globe_reset_view(&globe);
        // p: the outline of what the picture covered, on the globe or off.
        // It needs an attitude to project, so say when this picture has none.
        if (IsKeyPressed(KEY_P)) {
            globe.show_fov = !globe.show_fov;
            if (!globe.show_fov)
                snprintf(status, sizeof status, "picture outline off");
            else if (globe.att.have)
                snprintf(status, sizeof status, "picture outline on");
            else
                snprintf(status, sizeof status,
                         "picture outline on -- no attitude on record for this one");
            status_left = 6.0f;
        }
        if (IsKeyPressed(KEY_Q)) break;
        if (status_left > 0.0f) status_left -= GetFrameTime();
        if (caption_left > 0.0f) caption_left -= GetFrameTime();

        // Where the satellite was when this picture was taken -- or, when no
        // camera_capture command is on record to say, when the first pass
        // downloaded it, which is a different place and is labelled as such.
        // Pull the list back to the selected row when the selection moves,
        // and keep whatever the reader scrolled to when it does not.
        if (sel != last_sel) {
            float want_top = (float) (row_of(rows, nrows, sel) * row_h);
            if (list_px > want_top) list_px = want_top;
            if (list_px < want_top + (float) row_h - (float) list_h)
                list_px = want_top + (float) row_h - (float) list_h;
            // Remembered as it changes, so a killed window still opens on
            // this picture next time.
            if (strcmp(vs.selected, caps[sel].id) != 0) {
                snprintf(vs.selected, sizeof vs.selected, "%s", caps[sel].id);
                state_save(&vs);
            }
            last_sel = sel;
        }
        float list_max = (float) (nrows * row_h - list_h);
        if (list_max < 0.0f) list_max = 0.0f;
        if (list_px > list_max) list_px = list_max;
        if (list_px < 0.0f) list_px = 0.0f;

        double dot_ms = c->t_capture_ms > 0 ? c->t_capture_ms : c->t_first_ms;

        // A different picture is a different piece of ground track, a different
        // orbit and a different Sun. Keyed on the row as well as the moment, so
        // two pictures that share a timestamp still each get their own track.
        const char *track_key = TextFormat("%d %.0f", sel, dot_ms);
        if (strcmp(globe.track_key, track_key) != 0) {
            globe_set_track(&globe, track_key,
                            dot_ms - CAM_TRACK_HALF_MS, dot_ms + CAM_TRACK_HALF_MS);
            // Which way it was facing when the shutter went: what the
            // picture's own header says, else slerped between the extended
            // beacons or log records either side of the moment when they are
            // close enough, else the nearest one. Many pictures have none --
            // the ADCS has to have been estimating, and before the blob
            // wrote headers a beacon been heard or a log covering the moment
            // been downloaded -- and then the globe draws the track without
            // a pointing direction.
            globe_attitude_t att = {0};
            if (!header_attitude(c, &att))
                beacon_attitude_at(dot_ms, BEACON_ATTITUDE_MAX_AGE_S, &att);
            globe_set_attitude(&globe, &att);
        }

        // ---- draw ----
        BeginDrawing();
        ClearBackground(full ? BLACK : (Color){ 18, 18, 22, 255 });

        // The window: the capture list and the globe down the left, the
        // title above the picture and its frame. None of it in full screen.
        if (!full) {
            // left: capture list
            DrawRectangle(0, 0, LEFT_W, sh, (Color){ 28, 28, 34, 255 });
            draw_text(vs.favourites_only ? "Favourites" : "Camera captures", 12, 10, 18, RAYWHITE);
            {
                const char *count = vs.favourites_only ? TextFormat("%d of %d", nrows, ncaps)
                                                       : TextFormat("%d", ncaps);
                draw_text(count, LEFT_W - 12 - 8 * (int) strlen(count), 14, 12, GRAY);
            }
            // A row half off the bottom is cut at the globe's edge rather than
            // drawn over it.
            BeginScissorMode(0, list_top, LEFT_W, list_h);
            for (int r = 0; r < nrows; r++) {
                int si = rows[r];
                capture_t *cc = &caps[si];
                int y = list_top + r * row_h - (int) list_px;
                if (y + row_h < list_top || y > list_top + list_h) continue;
                if (si == sel) DrawRectangle(0, y, LEFT_W, row_h, (Color){ 44, 70, 110, 255 });
                double pct = 100.0 * (double) cc->recovered / (double) cc->size;
                if (cc->t_capture_ms > 0)
                    draw_text(TextFormat("%s UTC", cc->capture_utc), 10, y + 4, 15,
                              si == sel ? RAYWHITE : LIGHTGRAY);
                else
                    draw_text(TextFormat("%s UTC (downlink)", cc->first_utc), 10, y + 4, 15,
                              si == sel ? RAYWHITE : LIGHTGRAY);
                if (cc->onboard_jpeg)
                    draw_text(TextFormat("%.1f KB  %.0f%%  jpeg made on board",
                                         cc->jpg_len / 1024.0, pct),
                              10, y + 23, 12, GRAY);
                else
                    draw_text(TextFormat("%.1f KB  %.0f%%  %ld sentences",
                                         cc->jpg_len / 1024.0, pct, cc->st.sentences_present),
                              10, y + 23, 12, GRAY);
                if (cc->fav) draw_star(LEFT_W - 22, y + row_h / 2, 8, FAV_GOLD);
            }
            EndScissorMode();
            // A thumb down the right edge, only while there is more list than
            // room -- the same one mpi_viewer's experiment list carries.
            if (list_max > 0.0f) {
                float frac = (float) list_h / (float) (nrows * row_h);
                int th = (int) ((float) list_h * frac);
                if (th < 20) th = 20;
                int ty = list_top + (int) ((float) (list_h - th) * list_px / list_max);
                DrawRectangle(LEFT_W - 5, ty, 3, th, (Color){ 90, 90, 105, 255 });
            }

            // the globe, under the list
            if (globe_h > 0)
                globe_draw(&globe, 0, globe_y, LEFT_W, globe_h, dot_ms,
                           c->t_capture_ms > 0 ? "Ground track at capture"
                                               : "Ground track at downlink");

            // right: title, with the star after it when this is a favourite
            {
                const char *title = c->sat_path[0] ? c->sat_path : "(satellite file unknown)";
                draw_text(title, rx, 12, 20, RAYWHITE);
                if (c->fav) {
                    int tw = text_width(title, 20);
                    draw_star(rx + tw + 18, 22, 9, FAV_GOLD);
                }
            }
            if (c->t_capture_ms > 0)
                draw_text(TextFormat("taken %s UTC", c->capture_utc), rx, 40, 17,
                          (Color){ 120, 220, 160, 255 });
            else
                draw_text("capture time unknown (no camera_capture command on record)",
                          rx, 40, 17, (Color){ 190, 170, 110, 255 });

            DrawRectangleLines(px - 1, py - 1, pw + 2, ph + 2, (Color){ 70, 70, 80, 255 });
        }

        // the picture, in the pane above the info panel
        float shown_scale = 0.0f;
        int range_lo, range_hi;
        shown_range(c, show, range_mode, &vs, &range_lo, &range_hi);
        int range_by_hand = range_mode == RANGE_MANUAL && state_find_range(&vs, c->id) >= 0;
        if (c->tex_ok) {
            Rectangle src = { 0, 0, (float) c->img_w, (float) c->img_h };
            Rectangle dst = picture_dst(c, px, py, pw, ph, zoom, &pan);
            shown_scale = dst.width / (float) c->img_w;
            BeginScissorMode(px, py, pw, ph);
            Texture2D pic = show == SHOW_EQUALIZED ? c->tex_eq
                          : show == SHOW_STRETCHED ? c->tex_st : c->tex;
            if (range_mode != RANGE_FIXED) {
                float flo = (float) range_lo / 255.0f, fhi = (float) range_hi / 255.0f;
                SetShaderValue(range_shader, loc_lo, &flo, SHADER_UNIFORM_FLOAT);
                SetShaderValue(range_shader, loc_hi, &fhi, SHADER_UNIFORM_FLOAT);
                BeginShaderMode(range_shader);
            }
            DrawTexturePro(pic, src, dst, (Vector2){ 0, 0 }, 0.0f, WHITE);
            if (range_mode != RANGE_FIXED) EndShaderMode();
            EndScissorMode();
            // Said above the corner of the pane for as long as a filter or
            // a brightness range is on, since the picture on show is not
            // what the camera recorded -- in full screen, in the corner of
            // the picture itself, on a dark band.
            char label[96] = "";
            if (show != SHOW_AS_RECEIVED)
                snprintf(label, sizeof label, "%s", show == SHOW_EQUALIZED ? "histogram equalized"
                                                    : "colours stretched to full scale");
            if (range_mode != RANGE_FIXED)
                snprintf(label + strlen(label), sizeof label - strlen(label),
                         "%sbrightness %d to %d%s", label[0] ? ", " : "", range_lo, range_hi,
                         range_by_hand ? " (by hand)" : " (auto)");
            if (label[0]) {
                int lw = text_width(label, 15);
                if (full) {
                    DrawRectangle(sw - lw - 24, 0, lw + 24, 30, (Color){ 0, 0, 0, 170 });
                    draw_text(label, sw - lw - 12, 7, 15, FAV_GOLD);
                } else {
                    draw_text(label, px + pw - lw, 42, 15, FAV_GOLD);
                }
            }
        } else {
            draw_text("JPEG will not decode -- too many bytes missing.",
                      px + 16, py + ph / 2 - 20, 18, (Color){ 220, 140, 140, 255 });
            draw_text("Press s to save the partial file and try another decoder.",
                      px + 16, py + ph / 2 + 6, 15, GRAY);
        }

        if (!full) {
            // info panel below the picture: two columns of counts, then the
            // download sessions across the full width (the list can be long).
            int iy = sh - info_h + 10;
            int col2 = rx + 460;
            double pct = 100.0 * (double) c->recovered / (double) c->size;
            draw_text(TextFormat("file bytes   : %ld of %ld  (%.1f%%)", c->recovered, c->size, pct),
                      rx, iy, 15, LIGHTGRAY);
            if (c->onboard_jpeg)
                draw_text("sentences    : none, a JPEG file made on board", rx, iy + 20, 15, LIGHTGRAY);
            else
                draw_text(TextFormat("sentences    : %ld of %ld%s%s",
                                     c->st.sentences_present, c->st.n_sentences,
                                     c->st.partial_sentences ? TextFormat("  (%ld partial)",
                                                                         c->st.partial_sentences) : "",
                                     c->st.saw_end_sentinel ? ", end marker" : ""),
                          rx, iy + 20, 15, LIGHTGRAY);
            draw_text(TextFormat("jpeg         : %ld bytes%s%s", c->jpg_len,
                                 c->tex_ok ? TextFormat("  %d x %d", c->img_w, c->img_h)
                                           : "  (does not decode)",
                                 c->st.header_supplied ? ", standard header" : ""),
                      rx, iy + 40, 15, LIGHTGRAY);

            draw_text(TextFormat("packets      : %d", c->chunks), col2, iy, 15, LIGHTGRAY);
            draw_text(c->tex_ok ? TextFormat("zoom         : %.0f%%%s", shown_scale * 100.0f,
                                             zoom <= 1.0f ? "  (whole picture)" : "")
                                : "zoom         : -",
                      col2, iy + 20, 15, LIGHTGRAY);
            draw_text(TextFormat("brightness   : %d to %d, %s", range_lo, range_hi,
                                 range_mode == RANGE_FIXED ? "full range"
                                 : range_by_hand ? "set by hand"
                                 : range_mode == RANGE_AUTO ? "autoscaled"
                                 : "autoscaled until z x c v set it"),
                      col2, iy + 40, 15, LIGHTGRAY);
            // The last action's outcome; otherwise whether the cache is behind
            // the DB, which stays up until it is rebuilt.
            if (status_left > 0.0f)
                draw_text(status, rx, iy + 80, 15, (Color){ 120, 220, 160, 255 });
            else if (newer[0])
                draw_text(newer, rx, iy + 80, 15, (Color){ 240, 196, 64, 255 });

            {
                char line[256] = "";
                int shown = c->n_sessions < MAX_SESSIONS_SHOWN ? c->n_sessions : MAX_SESSIONS_SHOWN;
                for (int k = 0; k < shown; k++) {
                    char t[16];
                    fmt_utc_short(c->sess_ms[k], t, sizeof t);
                    snprintf(line + strlen(line), sizeof line - strlen(line),
                             "%s%s", k ? "  " : "", t);
                }
                if (c->n_sessions > shown)
                    snprintf(line + strlen(line), sizeof line - strlen(line),
                             "  +%d more", c->n_sessions - shown);
                draw_text(TextFormat("downloaded   : %d pass%s   %s",
                                     c->n_sessions, c->n_sessions == 1 ? "" : "es", line),
                          rx, iy + 60, 15, LIGHTGRAY);
            }

            // help footer
            draw_text("Up/Down or k/j capture   scroll or pinch zoom   drag to move   e equalize   t stretch colours   "
                      "a brightness   z/x darkest  c/v brightest   "
                      "globe: drag turns, scroll zooms, g resets, p outlines picture   "
                      "f favourite   F favourites only   o open   s save jpeg   Enter full screen   "
                      "F5 refresh   shift-F5 rebuild   q quit",
                      12, sh - 22, 12, (Color){ 150, 150, 160, 255 });
        }

        // Full screen: which picture this is, along the bottom on a dark band,
        // for a few seconds after it comes up and while a key's message is up.
        if (full && (caption_left > 0.0f || status_left > 0.0f)) {
            char cap[320];
            snprintf(cap, sizeof cap, "%s   %s   %s",
                     c->t_capture_ms > 0 ? TextFormat("taken %s UTC", c->capture_utc)
                                         : "capture time unknown",
                     c->sat_path[0] ? c->sat_path : "(satellite file unknown)",
                     status_left > 0.0f ? status : "Enter or Esc: back to the window");
            DrawRectangle(0, sh - 32, sw, 32, (Color){ 0, 0, 0, 170 });
            draw_text(cap, 12, sh - 24, 15, LIGHTGRAY);
        }

        EndDrawing();
    }

    snprintf(vs.selected, sizeof vs.selected, "%s", caps[sel].id);
    state_save(&vs);

    globe_free(&globe);
    beacon_attitude_free();
    unload_textures(caps, ncaps);
    UnloadShader(range_shader);
    unload_size_fonts();
    if (g_ui_font_loaded) UnloadFont(g_ui_font);
    CloseWindow();

    free(rows);
    free_captures(caps, ncaps);
    return 0;
}

#endif // WITH_SQLITE3
