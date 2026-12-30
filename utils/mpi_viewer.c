/*

    Simple Satellite Operations  utils/mpi_viewer.c

    A small raylib GUI for inspecting MPI science imagery straight out of the
    packet DB. The left panel lists MPI *experiments* -- one row per time the MPI
    was run and recorded (a distinct science-data file on the satellite), not per
    download pass. The MPI has been run only a handful of times this mission, but
    each recording is downlinked over many passes; this tool merges all of an
    experiment's passes back into one stream.

    Grouping (experiments, not downloads): the flight firmware writes JSON markers
    into each science file -- a {"mpi_start":...,"timestamp_ms":N} header at
    offset 0 and a {"uptime_ms":...,"timestamp_ms":N} footer after every
    20480-byte buffer flush. Those markers survive into the bulk_file packets. We
    cluster download bursts into experiments by the embedded marker time (all
    markers of one recording fall within its <=15-minute window) and by the run
    command each belongs to in the command log, which tells apart recordings
    made minutes from each other, then reassemble every contributing burst by
    absolute file offset into one stream. Reassembly by offset also deletes
    duplicates: the same byte range re-downloaded on a later pass just overwrites
    the same offsets.

    Capture times (not download times): each footer's timestamp_ms is the wall
    time that ~20 KB block finished filling on the satellite. We locate every
    marker in the reassembled stream (one that lost its timestamp has it worked
    out from its uptime), build an (offset -> time) curve, and assign
    each frame a capture time by interpolating along it. An image's time is the
    time of its first frame.

    Frame finding: the reconstructed byte stream is NOT a clean fixed 152-byte
    grid -- packets from passes on different offset grids leave the frame
    alignment drifting, so a global grid catches only the handful of frames whose
    sync happens to land on it. Instead we locate EVERY occurrence of the sync
    word 0C FF FF 0C; each one starts a 152-byte frame wherever it sits.

    Marker splices: the 20480-byte flush is not frame-aligned, so once per
    ~20 KB (~1 frame in 134) a ~150-byte JSON footer lands in the middle of a
    frame. Read straight off the file, that frame is JSON text plus shifted
    pixels -- a garbage row. But the firmware writes the whole frame either side
    of the footer, so we cut the footer out and join the two halves, and the
    frame comes back intact. Its own CRC is the check: a joined frame that
    fails it (data the firmware lost at the flush, or the last frame of a
    recording, cut short by the stop) is dropped.

    Every other frame is held to its CRC too, and one that fails it is not
    drawn, in the image or the whereogram. Most of those sit beside a downlink
    packet that never came down, so part of the frame reads as zeros; the rest
    carry bytes from a packet whose CSP CRC failed. Drawn, they were the
    one-column streaks through the whereogram and the image columns that stood
    hundreds to tens of thousands of DN off their neighbours -- 55 of the 1266
    frames of the 2026-10-20 19:21 recording.

    Each frame carries aux/housekeeping fields then a strip of image pixels, and
    the two are one frame apart: the pixels were integrated during the previous
    frame's slot, while the aux fields are stamped when the frame is packed, by
    which time the dome has already been commanded to the next setpoint. So a
    frame's bias is the target voltage the frame BEFORE it reported. What gives
    it away is the frame the MPI sends without subtracting its background: it
    comes back around 20700 DN where its neighbours read about 2010, one of the
    bright vertical stripes in the whereogram, and its own aux claims the next
    setpoint down even though it was taken at 0 V. Reading that aux at face
    value drew it one column in from the right instead of at the edge.

    One full inner-dome voltage sweep is one image: fpi frames (the scan period,
    auto-detected, 16) in fpi columns, one for each. The dome sits at 0 V for
    two slots running, straddling the turn of the sweep, and the second of those
    two is the reference: the instrument keeps that frame's counts as its
    no-ion-signal background and takes them off every frame that follows, until
    it estimates again -- every 256 frames, every 16 images, by default, and NOT
    once a sweep. So one image in 16 has its first frame come down raw, being
    the background itself; in the other 15 that frame is the same 0 V dwell with
    the last estimate taken off it, and reads no differently from the rest of
    the sweep (measured at 2012 DN against a sweep average of 2016). Either way
    it is the image's first frame, at the far LEFT. Increasingly negative bias
    voltages run to the right from
    there, most negative (setpoint 4095) next to last, and the far right column
    is the other frame of the dwell: 0 V read again with the background taken
    off it, which is the residue the subtraction leaves. Laying the sweep out in
    the order it was flown means left to right is earliest to latest, the same
    direction as the whereogram below, so an image reads as the stretch of
    whereogram its playback head is sitting on rather than as a mirror of it,
    and consecutive images tile that recording with nothing left over.

    Which image a frame belongs in comes from the frame counter (aux bytes
    4-5), which steps by exactly one a frame: a frame's counter less its column
    is the counter of its sweep's first frame, the same for every frame of that
    sweep, so each frame finds its own image whichever of its neighbours came
    down. Until 2026-10-21 a new image began only at the frame that starts a
    sweep, and when that one frame was missing the next sweep -- or ten of them,
    across a download hole -- ran on into the image before and was drawn over
    its columns. A counter that steps back starts a new image too: it starts
    again from zero when the instrument restarts, as it does once near the
    start of eight of the first thirteen recordings, so no image takes frames
    from both sides of the restart.

    The tool plays the images back like a movie, grayscale, with
    an adjustable DN range and nearest-neighbour zoom, and shows the aux data
    beside each image -- that aux belonging, as above, to the frame after the
    one the pixels were taken in. Between the image and the aux panel is the
    dome voltage of every frame of the image, 1 to N down the table being
    the image's columns left to right: the commanded setpoint and the
    instrument's measurement of it (aux bytes 11-12 and 14-15), both read
    from the frame before, by that same lag, so each row is the voltage its
    column's pixels were taken at. In flight the measurement reads about 3953
    at 0 V and about 3921 at every negative setpoint, raw counts; on the bench
    it follows the sweep, from about 435 at setpoint 4095 to 3640 at 57343
    and 3960 at 0 V.

    Frame by frame: shift-Left and shift-Right step one frame -- one column --
    at a time instead of one image, running on into the next image past the
    last column, and shift-Space plays that way, at the same speed setting
    read as frames a second. F2 turns fine stepping on so the arrows and Space
    do it without shift. The frame stepped to stands out: every other column
    of the image is dimmed, a caret over the image marks its column, its row
    in the dome-voltage table is lit, and the time, the globe's dot and the
    aux panel are that frame's own. Steps go through columns, not only the
    frames that came down, so a missing frame takes its turn as an empty
    column. A plain arrow or Space with fine stepping off goes back to whole
    images.

    Aux frame layout (authoritative, from the MPI storeTelemetryAuxData packer):
        0..3   sync word 0C FF FF 0C
        4..5   frame counter                 (big-endian uint16)
        6..7   temperature (raw ADC)         (big-endian int16, signed)
        8      firmware version              (uint8)
        9..10  camera board CCD ADC          (big-endian uint16)
        11..12 inner dome target voltage     (big-endian uint16)
        13     inner dome scan index         (uint8) -- the image row
        14..15 inner dome ADC reading        (big-endian uint16)
        16     first pixel index             (uint8)
        17     last pixel index              (uint8)
        18..19 integration period            (big-endian uint16)
        20..149 pixels, 65 big-endian uint16
        150..151 checksum                    (not a pixel)
    That is the default pixel range, 48..112. The range is commanded, so a
    recording's frames are 20 aux bytes, last - first + 1 pixels and the
    checksum, as long as most of its frames' bytes 16 and 17 say.

    The pixels start at byte 20, not 22, and the last two bytes are a checksum.
    Both fit the 152 bytes exactly -- 65 words from 20 leaves the last two over,
    65 words from 22 uses them up -- and the First Light notebook's
    [[23;;-1;;2]] reads them from 22, which is where this tool read them until
    2026-08-30. The flight firmware settles it: MPITelemetry.h sets
    TM_AUXDATA_BUFFER_SIZE to 20 and TM_BUFFER_PIXEL_OFFSET to that same 20,
    storeTelemetryAuxData fills TM_buf[0..19] and stops, storeTelemetryPixelData
    writes pixel i to TM_BUFFER_PIXEL_OFFSET + 2*(i - FirstPixelIndex), and
    calculateTelemetryCrc puts a CCITT CRC-16 over everything before it into the
    last two bytes, most significant first. The data says the same: bytes 20..21
    sit at 2057 DN beside neighbours at 2112 and 2100, track the pixel next to
    them across frames at r = +0.99, and jump ninefold to 18695 with the rest of
    the strip on a background frame; bytes 150..151 average 32991 -- uniform
    across the 16-bit range, which is what a checksum looks like -- do not
    correlate with the pixel before them (r = -0.04), and go DOWN on a
    background frame where every pixel goes up. And the CRC itself checks out
    over bytes 0..149 on every whole frame of the 2026-07-21 recording and all
    but 2 of the 2026-08-09 one. Read from 22 the image was one pixel out,
    missing the first and carrying the checksum as its bottom row.

    Cleaning (b): the MPI subtracts a background of its own in the FPGA, and
    this undoes it and puts a better one in its place. Every 256 frames -- 16
    images -- the instrument keeps a 0 V frame as its no-ion-signal background
    and takes those counts off every frame until the next one, landing the
    result on a fixed 2000 DN offset. The frame it kept is sent as measured, so
    it arrives carrying the whole background: the bright vertical stripes across
    the whereogram. Step 1 undoes that exactly -- add the range's background
    frame back on and take the 2000 DN off -- which leaves raw counts, and the
    stripes go, the frame the instrument kept having been raw counts already.
    Step 2 detrends every frame across its own strip: a straight line fitted by
    least squares through its first two and last two pixels (0, 1, 63 and 64)
    comes off the strip pixel by pixel and the 2000 DN goes back on, which takes
    out the block shifts a range corrected with an estimate that had drifted by
    the end of it leaves behind, and any tilt across the strip with them.
    Step 3 subtracts a background again, but a local one: the first frame of an
    image is the 0 V dwell read back and so holds no ion signal, and the
    pixel-by-pixel median (or mean, e) of those over the five images centred on
    this one (n cycles 1..9) comes off every frame of the image, with the 2000
    DN put back on so a cleaned count reads on the scale the frames arrived on.
    Only frames fit to be a sample go into that window -- all their bytes
    arrived, the frame's own CRC checks out, no JSON marker spliced in -- and
    the estimate is normalised by however many survive rather than by the width
    of the window.
    What is left has the same form the instrument sends, raw - background +
    2000, and differs only in the background being one measured a few images
    away instead of one up to 255 frames stale.
    The toggle applies to the image and the whereogram together. shift-B, while
    cleaning is on, stops after step 1 or step 2 instead of running all three,
    which is how you see what each step did rather than only the end of it.

    Night reference (shift-K): the inner dome does not sweep in flight, so the
    MPI is a fixed-voltage analyser, and both the instrument's subtraction and
    steps 2 and 3 take a steady ion signal off along with the background. It
    puts a background measured in the dark in place of steps 2 and 3, one for
    each integration period flown. At 1000: frames from the night side, in the
    Earth's shadow, with the MPI face at least 80 degrees off ram (the
    2026-11-05 and 2026-11-06 recordings, flown backward and pitched round). At
    260: every frame in the Earth's shadow of the twelve night recordings, whatever
    the attitude, none of them showing ions. Each is the pattern across the
    strip as a straight line in the aux temperature, plus a slow drift of the
    whole strip with the frame counter, taken off step 1's raw counts; the level
    each 256-frame range jumps to is matched across the estimate to the range
    before it, and the recording is set on its edge pixels. The frames ahead of
    the first estimate, and ranges whose own estimate was lost, are put back
    too, by matching across where the estimate fell. A frame at a pixel range
    or integration period with no reference is not cleaned, and the status line
    says which it was. shift-B moves
    between step 1 and the reference. The section on the night reference
    background below has the measurements behind each of those choices.

    Whereogram: under the aux panel sits the whole recording as one spectrum,
    every frame a column of its 65 intensities, time left to right and arrival
    direction up the vertical axis -- which is the direction the ions came in
    from, hence the name. The strip's first pixel is the bottom row, in the
    whereogram and the image alike, so the pixel index runs up the screen and
    a spot that moves up raises its first moment; until 2026-12-11 the first
    pixel was the top row and the two ran opposite ways. Five times as wide as
    it is high. Its horizontal axis is the file rather than the frames in hand,
    so a stretch that never came down takes its own width instead of being
    closed up, and is marked by a red rule above the panel. m cycles the colour map, which the image shares, and
    the colour scale is the image's too -- whatever DN window the image on
    screen is drawn with -- so a frame is the same colour in both. Several
    frames share a pixel once the recording is longer than the panel is wide,
    and they are averaged; the wheel over the panel zooms in on the playback
    head, down to three sweeps, and from one pixel a frame on the stretch under
    the head is the image itself. A drag across the panel zooms to the stretch
    it covered, which then stays put rather than following the head until the
    head runs off it, and a right click walks back out one drag zoom at a time
    and then to the whole recording.

    Plots (p): under the whereogram, on its horizontal axis -- the same stretch
    of the file, zoomed with it, the playback head a faint upright through them
    -- the first moment of every frame across its strip, and the satellite's
    roll, pitch and yaw when an attitude falls within the recording. The
    moment is sum C_j (j - 32) / sum C_j over the 65 pixels, j the pixel's
    row in the whereogram from 0 at the bottom, C_j its counts less a threshold
    and never below zero: 2000 DN to start, the pedestal the counts sit on,
    moved with [ and ]. Its strip is drawn the usual way up, larger values
    higher, over a fixed +-10 px to start; the wheel over it zooms that range
    in and out about the value under the pointer, and a right click on it
    puts it back. The attitudes
    are the extended beacons' and the ADCS SD-card logs', a dot at each record
    and a line between records two minutes apart or less. The attitude strips
    are scaled to what they show; every strip's range is printed at its
    right-hand end, and the times of the stretch's two ends are under the
    last. The whereogram keeps its width and gives up height to them. h hides
    the aux panel above them, and the whereogram and the plots move up into
    the room it leaves.

    Keys: F1 puts every key up in a dialog over the window, and F1 or Esc
    takes it down again (Esc quits the viewer only while the dialog is
    closed). The keys go on working behind it; the mouse does not, so a press
    on the dialog lands on nothing under it. The line along the foot of the
    window names only the few keys used most.

    Time ruler: a press on the whereogram jumps to that moment in the recording,
    and a shift-drag scrubs, and while the button is down it also measures.
    The stretch between where the press landed and the pointer is marked on the
    panel, with the times of its two ends read out in UTC and the span between
    them. It measures the recording, not the screen: the ends are the capture
    times of the frames nearest those two bytes, so a stretch that never came
    down costs no time, the same way it takes up no columns.

    Where it was: under the experiment list is the Earth, NASA's Blue Marble
    wrapped on a sphere and lit from where the Sun actually stood while the MPI
    was recording, so the part of the pass that was flown in darkness is drawn
    dark. The satellite's ground track from the recording's first marker to its
    last is drawn across it, with a dot at the point the satellite was over when
    the image on screen was taken; the stretches round the far side of the globe
    are drawn faintly rather than dropped. Drag the globe to turn it about its
    own middle, scroll or pinch to zoom. Press with two fingers and slide and it
    turns about the satellite instead: the dot keeps its place on screen and the
    Earth swings around it, the disc sliding within the panel to make room.
    Zooming holds the dot the same way, so closing in goes to the satellite.
    Where the globe was left -- which way it faces, how far in, and where the
    disc sits -- comes back with the experiment next session, and g puts it back
    to the whole Earth on the whole track.
    The orbit is whichever element set in the DB's own tle table
    has the epoch closest to the recording, propagated by the same SGP4 the pass
    predictor uses, and the caption says which one and how far from its epoch
    the recording sat. The panel itself is utils/sat_globe.c, shared with
    frontiersat_camera_viewer. The experiment list above it scrolls -- with the
    wheel, or by clicking a row to select it.

    The list runs newest experiment first. t tags the experiment on show as a
    favourite (a gold star in the list and beside its name in the aux panel),
    and shift-T switches the list between every experiment and the favourites
    alone. Favourites are remembered by start time, so new experiments arriving
    at the top move nothing, and are written to the state file as they change.

    Between sessions: on exit the viewer writes which experiment was open, where
    the playhead sat, and every view setting to
    ~/.local/state/simple_sat_ops/mpi_viewer.state, and reads it back at
    startup. Plain key = value text, checked on the way in; delete it to come
    back up on the defaults.

    Each recording keeps its own colour map, colour scale and manual DN window,
    zoom, frames-per-sweep override and cleaning, once one of them is changed
    while it is on show; going back to it brings them back, in this session or
    the next. A recording that keeps none opens with whatever the one before it
    was shown with.

    Re-download export: press d to write the telecommands that fetch whatever of
    the selected experiment never came down -- the holes snapped out to the
    file's 195-byte downlink packet grid and merged into the fewest commands, as
    a file for `simple_sat_ops --tc-file=`. The name of the file on the
    satellite comes from the sent_tcmd command log.

    How long the file is: a bulk_file packet carries a byte offset but never the
    file's length, so taking the length to be the largest offset seen hands the
    answer to whichever offset field was worst corrupted. One chunk claiming
    offset 2051784 sized the 2026-07-21 experiment at 2051979 bytes, and a file
    that is complete showed as 27% recovered with a re-download list demanding
    1.5 MB that does not exist. The length is read out of what the satellite
    itself reports instead: its "Bulk downlink complete" log lines, and the
    JSON replies of the download-start, MPI-analysis and file-map blobs, which
    name the file and its size even when no download ever reached the end.

    An offset field is only as good as the packet carrying it, and the same CSP
    CRC32 covers both, so only CRC-verified chunks are trusted to say where they
    belong. A chunk whose CRC failed still fills bytes nothing verified claimed,
    but only if its offset lands on the grid the verified ones establish, and
    every byte it contributes is marked, and any image with a frame resting on
    them is flagged. Both live in
    bulk_size.c.

    Read-only on the DB. Press F5 to re-read it and rebuild the experiment list.

    The cache: a recording that started more than a week ago is not put
    together again at every start. It is kept, as built, in
    ~/.cache/simple_sat_ops/mpi_viewer.cache (utils/viewer_cache.h has the
    rules), and only the rest is rebuilt, from the last week or so of packets
    and whatever the DB has gained since the cache was written. A download of
    an old recording that comes in later -- a re-download of its holes, say --
    is not folded in by itself: the viewer says, above the help line, how
    many such downloads it has left out, and shift-F5 (or --rebuild-cache)
    rebuilds every recording from the whole DB and writes the cache afresh.
    The attitudes the globe draws keep a cache of their own beside it, by the
    same rules. A new build of the viewer starts with a full rebuild, and
    deleting the cache files is always safe.

    A single file: given --file <path> to an MPI science-data file (one that
    mpi_reconstruct wrote, or one copied off the satellite) the viewer shows just
    that file as its one experiment, built the same way as one from the DB but
    from a single chunk covering the whole file. F5 then re-reads the file. The
    experiment cache is neither read nor written. The DB is still read, if there
    is one, for the globe's TLEs and attitudes. A file on disk does not record
    which bytes never arrived -- mpi_reconstruct leaves them as its fill value --
    so every byte counts as received and there is nothing for d to re-download.

    The file can also be a bench recording from the MPI's ground-support
    equipment (FrontierSat_<time>Z.bin), recognised by the GSE record header it
    opens on. Each frame then takes its time from the GSE's own clock, its
    length from the record spacing (the pixel range set that day: 65, 133 or
    16 pixels in the 2025 files), and the globe draws no orbit, the recording
    having been made on the ground. Bench files from instrument firmware 13
    (March to mid-May 2025) use an older frame layout and are refused.

    Usage:
      mpi_viewer [--db=<packet_db.sqlite>] [--file <mpi_file>] [--list] [--rebuild-cache]
      mpi_viewer --help

    With no --db the default store is used ($SSO_PACKET_DB, else the FrontierSat
    root's packet_db.sqlite).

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

#include "adcs_mag.h"
#include "argparse.h"
#include "bulk_size.h"
#include "packet_db.h"
#include "prediction.h"
#include "beacon_attitude.h"
#include "sat_globe.h"
#include "sso_paths.h"
#include "sso_version.h"
#include "viewer_cache.h"

#include <ctype.h>
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifndef WITH_SQLITE3
int main(int argc, char **argv)
{
    if (sso_version_handle(argc, argv, "mpi_viewer")) return 0;
    (void)argc; (void)argv;
    fprintf(stderr,
            "mpi_viewer: built without sqlite3 support. Install\n"
            "libsqlite3-dev (or `brew install sqlite`) and rebuild.\n");
    return 1;
}
#else

#include <sqlite3.h>

// Bulk-file packet geometry (mirrors mpi_reconstruct.c). A bulk_file payload is
// [packet_type:1][file_offset:4 LE][data...]; at most 195 file bytes per packet.
#define BULK_FILE_PACKET_TYPE   16
#define BULK_FILE_HEADER_SIZE   5
#define BULK_FILE_MAX_DATA      195
#define BULK_FILE_CRC_LEN       4    // CSP CRC32 trailer, stripped only when it verified
#define BULK_FILE_MAX_PLAUSIBLE (2 * 1024 * 1024)

// MPI science-data heuristics (mirror mpi_reconstruct.c / the firmware).
#define MPI_MIN_FILE_BYTES  20000
#define MPI_SYNC_WORD       "\x0C\xFF\xFF\x0C"
#define MPI_SYNC_WORD_LEN   4
#define MPI_MIN_SYNC        8
#define MPI_SESSION_GAP_MS  (15.0 * 60.0 * 1000.0)
#define MPI_SESSION_MARGIN_MS (120.0 * 1000.0)

// Experiment grouping: markers of one recording fall within its <=15-minute run,
// so markers more than an hour apart are never one recording's. Closer than
// that they can still be two recordings', when the MPI was run again minutes
// later; the command log tells those apart (see run_command_at).
#define MPI_EXP_GAP_MS      (60.0 * 60.0 * 1000.0)
// A recording lasts at most MPI_max_recording_duration_sec (900 s) in firmware;
// allow a little slack when deciding which markers belong to one experiment.
#define MPI_REC_WINDOW_MS   (30.0 * 60.0 * 1000.0)
// Sane unix-ms range for a marker timestamp (2026-01-01 .. 2027-01-01). A
// bit-flipped timestamp usually lands outside this and is rejected.
#define MPI_MARKER_MIN_MS   1767225600000.0
#define MPI_MARKER_MAX_MS   1798761600000.0

// A single bulk-file download telecommand can fetch at most this much
// contiguous data: the firmware clamps max_bytes to
// COMMS_bulk_file_downlink_max_allowable_total_bytes (1,000,000) in
// bulk_file_downlink.c. The re-download export merges the missing chunks into
// the fewest commands that stay within this span (mirrors mpi_reconstruct.c).
#define COMMS_BULK_DOWNLINK_MAX_BYTES  1000000L

// Every MPI download this station has flown went through the stored blob rather
// than calling the firmware command directly, so the exported commands use the
// same wrapper. The blob forwards its three semicolon-separated arguments
// (file_path;start_offset;byte_count) to COMMS_bulk_file_downlink_start.
#define MPI_BLOB_PATH  "blobs/bulk_downlink_start_v2.blob"

// Room for an on-satellite path like "mpi_data/2026-08-08.mpi".
#define MPI_SAT_PATH_LEN  128

// A recording's first marker is stamped just after its run command executes, and
// by the same clock. The slack is for a command logged without an execution
// time, which carries the ground's clock instead.
#define MPI_CMD_SLACK_MS     (5.0 * 1000.0)

// A download command run this long before a burst's first packet still counts
// as the command that started that download.
#define MPI_CMD_LOOKBACK_MS  (30.0 * 60.0 * 1000.0)

// On-wire MPI data frame geometry (measured; matches the aux packer above).
// The pixel range is commanded, so these are only the default: a frame is 20
// aux bytes, its pixels and a CRC, each recording's frames as long as their
// pixel indexes say (frame_geometry), and everything past the build reads the
// experiment's own stride and npix.
#define FRAME_STRIDE   152   // bytes per frame at the default 65 pixels (sync .. CRC)
#define PIX_START      20    // first pixel byte within a frame
#define NPIX           65    // big-endian uint16 pixels per frame, 48..112 by default
#define MAX_NPIX       256   // most pixels a frame can carry (8-bit pixel indexes)
#define MAX_FPI        64    // largest scan period we render

// The 0 V background frame's target-voltage setpoint. It carries no ion signal
// by construction, so it is not a measurement of where anything came from: the
// whereogram leaves it out, and so does the intensity range scaled for it.
#define MPI_BACKGROUND_TV  65535

typedef struct {
    long long id;       // the packet's row in the DB
    double   ts_ms;
    long     off;
    int      rs;
    int      crc_ok;    // the packet's CSP CRC32 checked out, so its offset is a fact
    long     dlen;
    int      has_sync;
    uint8_t *data;
    char     ts_iso[32];
} chunk_t;

typedef struct {
    char     utc[24];        // experiment start time "2026-07-21 17:23:00" (UTC)
    double   t_start_ms;     // experiment start (unix ms) from the mpi_start marker
    char     sat_path[MPI_SAT_PATH_LEN];  // the file on the satellite, "" if unknown
    char     src_file[256];  // the local file it was read from, "" when it came from the DB
    double   t_first_recv_ms;// receive time of this experiment's earliest packet
    double   t_last_recv_ms; // receive time of its latest packet
    long long max_id;        // the newest of its packets' DB rows
    double   t_end_ms;       // last marker time (unix ms); recording end
    uint8_t *buf;            // reconstructed bytes (all passes merged)
    uint8_t *present;        // 1 where a real byte landed
    uint8_t *verified;       // 1 where that byte came from a CRC-verified packet
    long     size;
    int      size_from_log;  // size is the satellite's own byte count, not a guess
    int      size_exact;     // that byte count came from a download that hit EOF
    long     dropped;        // chunks set aside: off-grid or past the end of the file
    long     recovered;      // present bytes
    long     unverified;     // present bytes that no CRC vouches for
    int      nframes;        // number of sync words found
    int      stride;         // bytes per frame: as its frames say (FRAME_STRIDE by default)
    int      npix;           // pixels per frame: as its frames say (NPIX by default)
    int      bench;          // a ground-support-equipment recording, made on the ground
    long    *fr_off;         // byte offset of each frame's sync word
    int     *fr_ctr;         // running counter (bytes 4-5) per frame
    int     *fr_tv;          // inner dome target voltage (bytes 11-12) per frame
    double  *fr_ts;          // capture time (unix ms) per frame, -1 if unknown
    uint8_t *fr_bytes;       // each frame's stride bytes, any JSON marker spliced into it cut out
    int     *fr_bad;         // 1 if the frame is dropped: it runs past EOF, or fails its own CRC
    int     *fr_spliced;     // 1 if a JSON marker was cut out of the frame
    int     *fr_unver;       // 1 if any of the frame's bytes came from a failed-CRC packet
    int     *fr_gap;         // 1 if any of the frame's bytes never came down
} experiment_t;

// Release one experiment's buffers. Split out of free_experiments because a
// rebuild against the satellite-reported file length has to drop the first,
// shorter-lived reconstruction.
static void free_experiment(experiment_t *e)
{
    free(e->buf); free(e->present); free(e->verified);
    free(e->fr_off); free(e->fr_ctr);
    free(e->fr_tv);
    free(e->fr_ts); free(e->fr_bad); free(e->fr_unver);
    free(e->fr_bytes); free(e->fr_spliced); free(e->fr_gap);
}

// Little-endian uint32 file offset out of a bulk_file payload.
static long bulk_offset(const uint8_t *pl)
{
    return (long) pl[1] | ((long) pl[2] << 8)
         | ((long) pl[3] << 16) | ((long) pl[4] << 24);
}

// Big-endian uint16 at buf+i.
static int be16(const uint8_t *buf, long i)
{
    return (buf[i] << 8) | buf[i + 1];
}

// A frame's temperature reading (aux bytes 6-7). It is signed: on the coldest
// runs it goes below zero and, read unsigned, comes back as 65000 and up --
// 65060 climbing to 65282 over the first minute of 2026-10-20 15:29, which is
// -476 warming to -254, the way every other recording warms.
static int frame_temp(const uint8_t *f)
{
    return (int16_t) be16(f, 6);
}

// Frame k's stride bytes, read with any JSON marker the firmware wrote into the
// middle of it cut out -- so read a frame's contents through this, not
// straight out of the file buffer at its offset.
static const uint8_t *frame_at(const experiment_t *s, int k)
{
    return s->fr_bytes + (long) k * s->stride;
}

// The CCITT CRC-16 the instrument puts in the last two bytes of every frame,
// over every byte before them (avr-libc's _crc_ccitt_update seeded 0xFFFF,
// most significant byte first -- calculateTelemetryCrc in the flight
// MPITelemetry.c). This is the instrument's own word on whether the frame
// arrived intact, and it covers exactly the bytes being read -- which the CSP
// CRC32 on a packet does not, a frame being assembled from whatever packets its
// bytes happened to land in. Measured, it passes on 3611 of 3611 whole frames
// of the 2026-07-21 recording and 9025 of 9027 of the 2026-08-09 one.
static int frame_crc_ok(const experiment_t *s, int k)
{
    const uint8_t *f = frame_at(s, k);
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < s->stride - 2; i++) {
        uint8_t t = f[i] ^ (uint8_t) (crc & 0xFF);
        t ^= (uint8_t) (t << 4);
        crc = (uint16_t) ((crc >> 8) ^ ((uint16_t) t << 8)
                          ^ ((uint16_t) t << 3) ^ ((uint16_t) t >> 4));
    }
    return crc == (uint16_t) be16(f, s->stride - 2);
}

// "2026-08-09 22:08:04.123" (UTC) from a unix-ms timestamp.
static void fmt_utc_ms(double ts_ms, char *out, size_t n)
{
    time_t secs = (time_t) (ts_ms / 1000.0);
    int ms = (int) (ts_ms - (double) secs * 1000.0);
    struct tm tmv;
    gmtime_r(&secs, &tmv);
    snprintf(out, n, "%04d-%02d-%02d %02d:%02d:%02d.%03d",
             tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
             tmv.tm_hour, tmv.tm_min, tmv.tm_sec, ms);
}

// "2026-07-21 17:23:00" (UTC, seconds) from a unix-ms timestamp.
static void fmt_utc_s(double ts_ms, char *out, size_t n)
{
    time_t secs = (time_t) (ts_ms / 1000.0);
    struct tm tmv;
    gmtime_r(&secs, &tmv);
    snprintf(out, n, "%04d-%02d-%02d %02d:%02d:%02d",
             tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
             tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
}

// "17:23:04.1" (UTC) from a unix-ms timestamp: the time of day alone, tenths
// of a second, for the two ends of a drag across the whereogram. The date is
// already on the panel above, and one recording runs for minutes.
static void fmt_tod_ms(double ts_ms, char *out, size_t n)
{
    time_t secs = (time_t) (ts_ms / 1000.0);
    int tenths = (int) ((ts_ms - (double) secs * 1000.0) / 100.0);
    struct tm tmv;
    gmtime_r(&secs, &tmv);
    snprintf(out, n, "%02d:%02d:%02d.%d",
             tmv.tm_hour, tmv.tm_min, tmv.tm_sec, tenths);
}

// How long a stretch of recording lasted: "37.5 s" under a minute, "2 m 05.3 s"
// over one.
static void fmt_span(double ms, char *out, size_t n)
{
    double sec = ms / 1000.0;
    if (sec < 60.0) {
        snprintf(out, n, "%.1f s", sec);
        return;
    }
    int min = (int) (sec / 60.0);
    snprintf(out, n, "%d m %04.1f s", min, sec - 60.0 * (double) min);
}

// "20260721T172300" (UTC) from a unix-ms timestamp, for export filenames.
static void fmt_stamp(double ts_ms, char *out, size_t n)
{
    time_t secs = (time_t) (ts_ms / 1000.0);
    struct tm tmv;
    gmtime_r(&secs, &tmv);
    snprintf(out, n, "%04d%02d%02dT%02d%02d%02d",
             tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
             tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
}

// ---- embedded JSON marker parsing ------------------------------------------
//
// The firmware stamps each science file with JSON markers (see the file header
// comment). Both the mpi_start header and the periodic footers carry the same
// "timestamp_ms":<unix ms> field (the buffer-fill wall time). We read those to
// group and to timestamp frames. The markers are subject to bit-flips like any
// downlinked byte, so parsing validates against a sane mission time range and we
// vote/median across many markers rather than trust one.

// Parse the decimal integer immediately following `key` within buf[start..lim).
// Skips the "": separators. Returns the value (as double, for ms), or -1 if the
// digits are corrupt (a short run) or the value is outside the mission range.
static double parse_uint_after(const uint8_t *buf, long start, long lim,
                               const char *key)
{
    long klen = (long) strlen(key);
    for (long i = start; i + klen <= lim; i++) {
        if (memcmp(buf + i, key, (size_t) klen) != 0) continue;
        long j = i + klen;
        while (j < lim && (buf[j] < '0' || buf[j] > '9')) {
            if (buf[j] == '}') return -1;   // ran off the end of this object
            j++;
        }
        double v = 0; int nd = 0;
        while (j < lim && buf[j] >= '0' && buf[j] <= '9') {
            v = v * 10.0 + (buf[j] - '0'); j++; nd++;
        }
        if (nd >= 13 && v >= MPI_MARKER_MIN_MS && v <= MPI_MARKER_MAX_MS) return v;
        return -1;
    }
    return -1;
}

// Given a hit of the "uptime_ms" key at buf+pos, recover the marker's unix-ms
// time from "timestamp_ms" (the true buffer-fill time). Returns -1 if the digits
// are corrupt. We deliberately do NOT fall back to the "timestamp" base field:
// that is the RTC reference epoch, ~5 minutes before timestamp_ms, so using it
// would bias the experiment start and the time curve early.
static double parse_marker_ts(const uint8_t *buf, long size, long pos)
{
    long lim = pos + 300; if (lim > size) lim = size;
    return parse_uint_after(buf, pos, lim, "timestamp_ms");
}

static int cmp_double(const void *a, const void *b)
{
    double x = *(const double *) a, y = *(const double *) b;
    return (x > y) - (x < y);
}

// Median of n times, or -1 if none. Robust central value for clustering.
static double median_time(const double *t, int n)
{
    if (n <= 0) return -1;
    double *c = (double *) malloc((size_t) n * sizeof *c);
    if (c == NULL) return t[0];
    memcpy(c, t, (size_t) n * sizeof *c);
    qsort(c, (size_t) n, sizeof *c, cmp_double);
    double m = c[n / 2];
    free(c);
    return m;
}

// The uptime in the marker whose "uptime_ms" key is at buf+pos, or -1 unless
// every byte of it came from a packet whose CRC passed. Nothing else in the
// file would show up a wrong digit in it.
static double parse_marker_uptime(const uint8_t *buf, const uint8_t *verified,
                                  long size, long pos)
{
    static const char key[] = "uptime_ms\":";
    long i = pos + (long) sizeof key - 1;
    if (i >= size || memcmp(buf + pos, key, sizeof key - 1) != 0) return -1;
    double v = 0;
    int nd = 0;
    for (; i < size && verified[i] && buf[i] >= '0' && buf[i] <= '9'; i++, nd++)
        v = v * 10.0 + (buf[i] - '0');
    return nd > 0 && i < size && verified[i] && buf[i] == ',' ? v : -1;
}

// Find every MPI JSON marker in buf. Returns count and fills *out_off (byte
// offset of the "uptime_ms" key) and *out_ts (unix ms), ascending by offset.
// Markers later than max_ts are rejected: a capture cannot be downlinked before
// it happens, so a timestamp past the newest packet is a bit-flip. GNSS log
// markers use the same JSON scheme, so a marker with "gnss" just before it is
// skipped. Caller frees *out_off / *out_ts.
//
// A marker is some 100 bytes and often straddles two packets, so its uptime can
// arrive without its timestamp. The satellite works the timestamp out from the
// uptime, by an offset that changes only when its clock is set, so the offset
// the recording's whole markers agree on gives the lost ones back.
static int scan_markers(const uint8_t *buf, const uint8_t *verified, long size,
                        double max_ts, long **out_off, double **out_ts)
{
    long *off = NULL; double *ts = NULL; int n = 0, cap = 0;
    double *up = NULL, *boot = NULL; int nboot = 0;
    for (long i = 0; i + 9 <= size; i++) {
        if (memcmp(buf + i, "uptime_ms", 9) != 0) continue;
        long g0 = i - 16; if (g0 < 0) g0 = 0;
        int is_gnss = 0;
        for (long j = g0; j + 4 <= i; j++)
            if (memcmp(buf + j, "gnss", 4) == 0 || memcmp(buf + j, "gnsq", 4) == 0) { is_gnss = 1; break; }
        if (is_gnss) { i += 8; continue; }
        double t = parse_marker_ts(buf, size, i);
        double u = parse_marker_uptime(buf, verified, size, i);
        if (t > max_ts) t = -1;
        if (t < 0 && u < 0) { i += 8; continue; }
        if (n == cap) {
            cap = cap ? cap * 2 : 16;
            off  = (long *) realloc(off, (size_t) cap * sizeof *off);
            ts   = (double *) realloc(ts, (size_t) cap * sizeof *ts);
            up   = (double *) realloc(up, (size_t) cap * sizeof *up);
            boot = (double *) realloc(boot, (size_t) cap * sizeof *boot);
        }
        if (t >= 0 && u >= 0) boot[nboot++] = t - u;
        off[n] = i; ts[n] = t; up[n] = u; n++;
        i += 8;
    }
    const double boot_ms = median_time(boot, nboot);
    int m = 0;
    for (int k = 0; k < n; k++) {
        if (ts[k] < 0 && boot_ms > 0) ts[k] = boot_ms + up[k];
        if (ts[k] < 0 || ts[k] > max_ts) continue;
        off[m] = off[k]; ts[m] = ts[k]; m++;
    }
    free(up); free(boot);
    *out_off = off; *out_ts = ts;
    return m;
}

// The byte span [*s, *e) occupied by the JSON object around a marker at `mo`
// (the "uptime_ms" position): scan back to the opening '{' and forward to the
// closing '}'. Bounded so corruption can't run away.
static void marker_span(const uint8_t *buf, long size, long mo, long *s, long *e)
{
    long a = mo, alim = mo - 40; if (alim < 0) alim = 0;
    while (a > alim && buf[a] != '{') a--;
    if (buf[a] != '{') a = mo - 2 < 0 ? 0 : mo - 2;   // fallback if '{' flipped
    long b = mo, blim = mo + 256; if (blim > size) blim = size;
    while (b < blim && buf[b] != '}') b++;
    if (b < blim && buf[b] == '}') b++;               // include the '}'
    else b = mo + 180 < size ? mo + 180 : size;       // fallback typical length
    *s = a; *e = b;
}

// Linear interpolation of the (offset -> time) curve at byte offset x. Clamps at
// the ends. off[] is ascending; n >= 1.
static double interp_time(const long *off, const double *ts, int n, long x)
{
    if (n <= 0) return -1;
    if (x <= off[0]) return ts[0];
    if (x >= off[n - 1]) return ts[n - 1];
    int lo = 0, hi = n - 1;
    while (hi - lo > 1) { int m = (lo + hi) / 2; if (off[m] <= x) lo = m; else hi = m; }
    double span = (double) (off[hi] - off[lo]);
    if (span <= 0) return ts[lo];
    return ts[lo] + (ts[hi] - ts[lo]) * (double) (x - off[lo]) / span;
}

// ---- DB load / reassembly --------------------------------------------------

// Load every bulk_file chunk with a sane offset, oldest first (mirrors
// mpi_reconstruct's loader). Returns 0 on success.
// Every bulk_file packet, or with `since` (an ISO time as ts_received writes
// it) only those received from then on plus every row newer than after_id --
// the part a start with a cache has to rebuild.
static int load_chunks(sqlite3 *db, const char *since, long long after_id,
                       chunk_t **out, int *out_n)
{
    const char *sql = since == NULL
        ? "SELECT (julianday(ts_received) - 2440587.5) * 86400000.0, "
          "       ts_received, payload, rs_errs, crc_status, id "
          "FROM packet WHERE packet_type=16 ORDER BY ts_received, id"
        : "SELECT (julianday(ts_received) - 2440587.5) * 86400000.0, "
          "       ts_received, payload, rs_errs, crc_status, id "
          "FROM packet WHERE packet_type=16 AND (ts_received >= ?1 OR id > ?2) "
          "ORDER BY ts_received, id";
    sqlite3_stmt *st = NULL;
    if (sqlite3_prepare_v2(db, sql, -1, &st, NULL) != SQLITE_OK) {
        fprintf(stderr, "mpi_viewer: query failed: %s\n", sqlite3_errmsg(db));
        return -1;
    }
    if (since != NULL) {
        sqlite3_bind_text(st, 1, since, -1, SQLITE_TRANSIENT);
        sqlite3_bind_int64(st, 2, after_id);
    }

    chunk_t *cs = NULL;
    int n = 0, cap = 0;
    while (sqlite3_step(st) == SQLITE_ROW) {
        const uint8_t *pl = (const uint8_t *) sqlite3_column_blob(st, 2);
        int pl_len = sqlite3_column_bytes(st, 2);
        if (pl == NULL || pl_len < BULK_FILE_HEADER_SIZE + 1) continue;
        long off = bulk_offset(pl);
        if (off < 0 || off > BULK_FILE_MAX_PLAUSIBLE) continue;
        // A verified packet had its 4-byte CSP CRC32 trailer stripped on the
        // way in; one that failed still carries it, and those 4 bytes are not
        // file data.
        int crc_ok = (sqlite3_column_int(st, 4) == 1);
        long dlen = pl_len - BULK_FILE_HEADER_SIZE - (crc_ok ? 0 : BULK_FILE_CRC_LEN);
        if (dlen <= 0) continue;
        if (dlen > BULK_FILE_MAX_DATA) dlen = BULK_FILE_MAX_DATA;
        if (off + dlen > BULK_FILE_MAX_PLAUSIBLE) continue;

        if (n == cap) {
            int ncap = cap ? cap * 2 : 256;
            chunk_t *t = (chunk_t *) realloc(cs, (size_t) ncap * sizeof *cs);
            if (t == NULL) { fprintf(stderr, "out of memory\n"); goto fail; }
            cs = t; cap = ncap;
        }
        chunk_t *c = &cs[n];
        memset(c, 0, sizeof *c);
        c->id    = sqlite3_column_int64(st, 5);
        c->ts_ms = sqlite3_column_double(st, 0);
        c->off   = off;
        c->rs    = sqlite3_column_int(st, 3);
        c->crc_ok = crc_ok;
        c->dlen  = dlen;
        c->data  = (uint8_t *) malloc((size_t) dlen);
        if (c->data == NULL) { fprintf(stderr, "out of memory\n"); goto fail; }
        memcpy(c->data, pl + BULK_FILE_HEADER_SIZE, (size_t) dlen);
        c->has_sync = 0;
        for (long k = 0; k + MPI_SYNC_WORD_LEN <= dlen; k++)
            if (memcmp(c->data + k, MPI_SYNC_WORD, MPI_SYNC_WORD_LEN) == 0) { c->has_sync = 1; break; }
        const char *ts = (const char *) sqlite3_column_text(st, 1);
        snprintf(c->ts_iso, sizeof c->ts_iso, "%s", ts ? ts : "");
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

// ---- the ground station's command log --------------------------------------
//
// sent_tcmd holds every telecommand this station transmitted. MPI work shows up
// as a recording command and as download commands:
//
//   CTS1+mpi_enable_active_mode(mpi_data/2026-08-08.mpi)@...
//   CTS1+exec_blob_from_fs(blobs/bulk_downlink_start_v2.blob,0,mpi_data/...;0;0)@...
//   CTS1+comms_bulk_file_downlink_start(mpi_data/2026-08-08.mpi,160485,1170)@...
//
// so the file on the satellite is just the "....mpi" token in the text, and the
// command started a recording rather than a download when
// "mpi_enable_active_mode(" appears. The firmware writes a recording to exactly
// the path it is given, so the token may or may not have a directory: the
// 2026-10 recordings were named "2026-10-05_102334Z.mpi" and live at the top of
// the file system. This is best-effort: a download commanded from elsewhere, or
// a store with no sent_tcmd table, simply leaves an experiment's path blank and
// the export writes a placeholder instead.

typedef struct {
    double ts_ms;       // when it was to run
    char   path[MPI_SAT_PATH_LEN];
    int    is_record;
} mpicmd_t;

// Copy the "....mpi" token out of a command into `path`. Returns 1 on success.
// The token is an argument, so it starts after '(' or the separator before it
// (',' in the direct form, ';' in the blob form) and ends at the next separator
// or the closing parenthesis.
static int extract_mpi_path(const char *text, char *path, size_t n)
{
    for (const char *s = strstr(text, ".mpi"); s != NULL; s = strstr(s + 1, ".mpi")) {
        const char *end = s + 4;
        if (*end != ',' && *end != ';' && *end != ')') continue;   // e.g. ".mpi_x"
        const char *start = s;
        while (start > text && start[-1] != '(' && start[-1] != ','
               && start[-1] != ';') start--;
        size_t k = (size_t) (end - start);
        // ".mpi" alone is not a file name.
        if (k <= 4 || k >= n) continue;
        memcpy(path, start, k);
        path[k] = '\0';
        return 1;
    }
    return 0;
}

// Load every MPI-related telecommand in the order they were to run. That is
// @tsexec; @tssent stood for the same moment until 2026-10-29 and has been the
// upload time since, often hours before the run. Returns the count (0 if the
// table is absent, which is not an error).
static int load_mpi_commands(sqlite3 *db, mpicmd_t **out)
{
    *out = NULL;
    sqlite3_stmt *st = NULL;
    if (sqlite3_prepare_v2(db,
            "SELECT COALESCE(tsexec_ms, ts_sent_ms) AS t_run, command_text "
            "FROM sent_tcmd WHERE command_text LIKE '%.mpi%' ORDER BY t_run",
            -1, &st, NULL) != SQLITE_OK)
        return 0;

    mpicmd_t *cmds = NULL;
    int n = 0, cap = 0;
    while (sqlite3_step(st) == SQLITE_ROW) {
        const char *text = (const char *) sqlite3_column_text(st, 1);
        if (text == NULL) continue;
        char path[MPI_SAT_PATH_LEN];
        if (!extract_mpi_path(text, path, sizeof path)) continue;
        if (n == cap) {
            cap = cap ? cap * 2 : 64;
            mpicmd_t *t = (mpicmd_t *) realloc(cmds, (size_t) cap * sizeof *cmds);
            if (t == NULL) break;
            cmds = t;
        }
        cmds[n].ts_ms = (double) sqlite3_column_int64(st, 0);
        snprintf(cmds[n].path, sizeof cmds[n].path, "%s", path);
        cmds[n].is_record = (strstr(text, "mpi_enable_active_mode(") != NULL);
        n++;
    }
    sqlite3_finalize(st);
    *out = cmds;
    return n;
}

// Feed the payload of every row `sql` selects (reception time in unix ms, then
// payload) to the size table.
static void feed_sizes(sqlite3 *db, const char *sql, bulk_size_table_t *sizes)
{
    sqlite3_stmt *st = NULL;
    if (sqlite3_prepare_v2(db, sql, -1, &st, NULL) != SQLITE_OK) return;

    while (sqlite3_step(st) == SQLITE_ROW) {
        const void *pl = sqlite3_column_blob(st, 1);
        int pl_len = sqlite3_column_bytes(st, 1);
        if (pl == NULL || pl_len <= 0) continue;
        // A payload is raw bytes, not a C string: a reply opens with a binary
        // header full of zero bytes, and a log line holds anything at all once
        // RS has failed on it. Copy it out with the zeros blanked so the text
        // after them can still be searched.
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

// Read everything the satellite said about how long its files are into the size
// table, so each experiment's file can be reconstructed against its real length
// instead of against the largest offset that happened to arrive. Missing or
// unreadable packets are not an error: an experiment whose file is not named
// there falls back to sizing itself from its chunks.
static void load_bulk_log(sqlite3 *db, bulk_size_table_t *sizes)
{
    // Log packets are packet_type 3; both lines of interest mention "downl",
    // which keeps the scan off the rest of the log traffic.
    feed_sizes(db,
        "SELECT (julianday(ts_received) - 2440587.5) * 86400000.0, payload "
        "FROM packet WHERE packet_type = 3 AND payload LIKE '%downl%' "
        "ORDER BY ts_received, id", sizes);

    // Blob replies that name a file and its length (bulk_size.h) are telecommand
    // responses, packet_type 4. A flipped digit in one reads exactly like a real
    // length, so only replies whose CRC32 checked out are believed. instr()
    // rather than LIKE, which would stop at the reply header's first zero byte.
    feed_sizes(db,
        "SELECT (julianday(ts_received) - 2440587.5) * 86400000.0, payload "
        "FROM packet WHERE packet_type = 4 AND crc_status = 1 "
        "AND instr(payload, CAST('\"file\":\"' AS BLOB)) > 0 "
        "ORDER BY ts_received, id", sizes);
}

// The run command whose recording a marker stamped t_ms belongs to: the last
// mpi_enable_active_mode to have run by then, or NULL if none ran in the
// recording window before it.
static const mpicmd_t *run_command_at(const mpicmd_t *cmds, int ncmds, double t_ms)
{
    const mpicmd_t *run = NULL;
    for (int k = 0; k < ncmds && cmds[k].ts_ms <= t_ms + MPI_CMD_SLACK_MS; k++)
        if (cmds[k].is_record) run = &cmds[k];
    return run != NULL && t_ms - run->ts_ms <= MPI_REC_WINDOW_MS ? run : NULL;
}

// Name the file an experiment was written to: the one the run command that
// started it gave. Failing that (the command log predates the recording, or the
// recording was commanded elsewhere) fall back to whatever download command ran
// while this experiment's packets were coming down. Leaves sat_path empty when
// neither matches.
static void label_experiment(experiment_t *e, const mpicmd_t *cmds, int ncmds)
{
    e->sat_path[0] = '\0';
    const mpicmd_t *run = run_command_at(cmds, ncmds, e->t_start_ms);
    if (run != NULL) {
        snprintf(e->sat_path, sizeof e->sat_path, "%s", run->path);
        return;
    }

    for (int k = 0; k < ncmds; k++) {
        if (cmds[k].is_record) continue;
        if (cmds[k].ts_ms > e->t_last_recv_ms) break;            // sorted by time
        if (cmds[k].ts_ms < e->t_first_recv_ms - MPI_CMD_LOOKBACK_MS) continue;
        snprintf(e->sat_path, sizeof e->sat_path, "%s", cmds[k].path);
    }
}

// Reassemble the chunks named by idx[0..nidx) by absolute offset (mirrors
// mpi_reconstruct). RS-clean chunks win; uncorrectable chunks only fill gaps.
// A chunk's offset field is covered by the same CRC32 as its data, so only a
// CRC-verified chunk knows where it belongs. Verified chunks therefore decide
// the file's extent, are laid down first, and are the only ones allowed to
// teach the download's 195-byte offset grid. A chunk that failed its CRC is
// still worth having -- it is often the only copy of those bytes -- so it fills
// bytes nothing verified has claimed, but only if its offset at least lands on
// the grid, and every byte it contributes is marked unverified so the viewer
// can flag the images built from it.
//
// known_size is the satellite-reported file length, or 0 when the log did not
// say. An exact length IS the buffer size, and a chunk claiming to start past
// the end of the file is discarded. A length the satellite could only put a
// floor under is used as a floor: the buffer still stretches to the last
// verified chunk, because truncating there would throw away real data.
// *out_dropped counts the chunks set aside.
static long reassemble(const chunk_t *cs, const int *idx, int nidx,
                       long known_size, int known_exact,
                       uint8_t **out_buf, uint8_t **out_present,
                       uint8_t **out_verified, long *out_dropped)
{
    long size = 0;

    long *offs = (long *) malloc((size_t) (nidx > 0 ? nidx : 1) * sizeof *offs);
    unsigned char *ver = (unsigned char *) malloc((size_t) (nidx > 0 ? nidx : 1));
    unsigned char *keep = (unsigned char *) malloc((size_t) (nidx > 0 ? nidx : 1));
    if (offs == NULL || ver == NULL || keep == NULL) {
        free(offs); free(ver); free(keep); return -1;
    }
    for (int j = 0; j < nidx; j++) {
        offs[j] = cs[idx[j]].off;
        ver[j]  = (unsigned char) (cs[idx[j]].crc_ok != 0);
    }
    unsigned char grid[195];
    bulk_grid_learn(offs, ver, nidx, grid);
    for (int j = 0; j < nidx; j++) keep[j] = ver[j] || bulk_grid_ok(grid, offs[j]);
    free(offs); free(ver);

    if (known_size > 0 && known_exact) {
        size = known_size;
    } else {
        size = known_size;   // 0 when nothing is known, else a floor
        for (int j = 0; j < nidx; j++) {
            const chunk_t *c = &cs[idx[j]];
            if (!c->crc_ok) continue;                 // only a verified offset sets the extent
            if (c->off + c->dlen > size) size = c->off + c->dlen;
        }
    }
    if (size <= 0) { free(keep); return -1; }
    for (int j = 0; j < nidx; j++)
        if (cs[idx[j]].off >= size) keep[j] = 0;

    long dropped = 0;
    for (int j = 0; j < nidx; j++) if (!keep[j]) dropped++;

    uint8_t *buf      = (uint8_t *) malloc((size_t) size);
    uint8_t *present  = (uint8_t *) calloc((size_t) size, 1);
    uint8_t *verified = (uint8_t *) calloc((size_t) size, 1);
    if (buf == NULL || present == NULL || verified == NULL) {
        free(buf); free(present); free(verified); free(keep); return -1;
    }
    memset(buf, 0, (size_t) size);

    for (int phase = 0; phase < 2; phase++) {
        for (int j = 0; j < nidx; j++) {
            if (!keep[j]) continue;
            const chunk_t *c = &cs[idx[j]];
            if ((phase == 0) != (c->crc_ok != 0)) continue;
            long off = c->off;
            for (long k = 0; k < c->dlen && off + k < size; k++) {
                if (present[off + k] && phase == 1) continue;
                buf[off + k] = c->data[k];
                present[off + k] = 1;
                if (phase == 0) verified[off + k] = 1;
            }
        }
    }
    free(keep);
    *out_buf = buf; *out_present = present; *out_verified = verified;
    *out_dropped = dropped;
    return size;
}

static long count_sync(const uint8_t *buf, long size)
{
    long n = 0;
    for (long i = 0; i + MPI_SYNC_WORD_LEN <= size; ) {
        if (memcmp(buf + i, MPI_SYNC_WORD, MPI_SYNC_WORD_LEN) == 0) { n++; i += MPI_SYNC_WORD_LEN; }
        else i++;
    }
    return n;
}

// How many pixels a recording's frames carry, and so how long they are. The
// first and last pixel indexes are commanded -- 48..112, 65 pixels, by default
// -- and every frame says what they were in its aux bytes 16 and 17, so the
// recording's frames are the length most of its frames say they are. A frame
// with a byte that never came down reads zeros there, and is left out of the
// vote. A frame of some other length (the range commanded anew mid-recording,
// or a flipped index byte) then fails its own CRC and is dropped.
static void frame_geometry(const uint8_t *buf, const uint8_t *present, long size,
                           int *stride, int *npix)
{
    int votes[MAX_NPIX + 1] = {0};
    for (long o = 0; o + PIX_START <= size; o++) {
        if (memcmp(buf + o, MPI_SYNC_WORD, MPI_SYNC_WORD_LEN) != 0) continue;
        if (!present[o + 16] || !present[o + 17]) continue;
        int np = buf[o + 17] - buf[o + 16] + 1;
        if (np >= 1) votes[np]++;
    }
    int best = NPIX;
    for (int np = 1; np <= MAX_NPIX; np++)
        if (votes[np] > votes[best]) best = np;
    *npix = best;
    *stride = PIX_START + 2 * best + 2;
}

// Build one experiment from the union of its passes' chunks (idx[0..nidx)).
// start_hint is the experiment's approximate start (unix ms) from the clustering
// pass; max_ts is the newest packet time (upper bound on plausible markers).
// Returns 0 if the merged stream is not valid MPI.
static int build_experiment(const chunk_t *cs, const int *idx, int nidx,
                            double start_hint, double max_ts,
                            long known_size, int known_exact,
                            experiment_t *out)
{
    uint8_t *buf = NULL, *present = NULL, *verified = NULL;
    long dropped = 0;
    long size = reassemble(cs, idx, nidx, known_size, known_exact,
                           &buf, &present, &verified, &dropped);
    if (size < MPI_MIN_FILE_BYTES || count_sync(buf, size) < MPI_MIN_SYNC) {
        free(buf); free(present); free(verified);
        return 0;
    }

    // Find every sync word; each one starts a frame of the recording's own
    // length (drop any whose frame would run past EOF).
    int stride = FRAME_STRIDE, npix = NPIX;
    frame_geometry(buf, present, size, &stride, &npix);
    long *offs = NULL;
    int n = 0, cap = 0;
    for (long o = 0; o + stride <= size; o++) {
        if (buf[o] == 0x0C && buf[o + 1] == 0xFF && buf[o + 2] == 0xFF && buf[o + 3] == 0x0C) {
            if (n == cap) {
                cap = cap ? cap * 2 : 1024;
                offs = (long *) realloc(offs, (size_t) cap * sizeof(long));
            }
            offs[n++] = o;
        }
    }
    if (n < MPI_MIN_SYNC) { free(offs); free(buf); free(present); free(verified); return 0; }

    memset(out, 0, sizeof *out);
    out->buf = buf; out->present = present; out->verified = verified;
    out->size = size;
    out->dropped = dropped;
    out->nframes = n;
    out->stride = stride;
    out->npix = npix;
    out->t_first_recv_ms = cs[idx[0]].ts_ms;
    out->t_last_recv_ms  = cs[idx[0]].ts_ms;
    out->max_id = cs[idx[0]].id;
    for (int j = 1; j < nidx; j++) {
        double t = cs[idx[j]].ts_ms;
        if (t < out->t_first_recv_ms) out->t_first_recv_ms = t;
        if (t > out->t_last_recv_ms)  out->t_last_recv_ms  = t;
        if (cs[idx[j]].id > out->max_id) out->max_id = cs[idx[j]].id;
    }
    out->fr_off = offs;
    out->fr_ctr  = (int *) malloc((size_t) n * sizeof(int));
    out->fr_tv   = (int *) malloc((size_t) n * sizeof(int));
    out->fr_ts   = (double *) malloc((size_t) n * sizeof(double));
    out->fr_bad  = (int *) calloc((size_t) n, sizeof(int));
    out->fr_unver = (int *) calloc((size_t) n, sizeof(int));
    out->fr_gap  = (int *) calloc((size_t) n, sizeof(int));
    out->fr_spliced = (int *) calloc((size_t) n, sizeof(int));
    out->fr_bytes = (uint8_t *) calloc((size_t) n, (size_t) stride);
    if (out->fr_ctr == NULL || out->fr_tv == NULL
        || out->fr_ts == NULL || out->fr_bad == NULL || out->fr_unver == NULL
        || out->fr_gap == NULL || out->fr_spliced == NULL || out->fr_bytes == NULL) {
        free(out->fr_ctr); free(out->fr_tv);
        free(out->fr_ts); free(out->fr_bad); free(out->fr_unver);
        free(out->fr_gap); free(out->fr_spliced); free(out->fr_bytes);
        free(offs); free(buf); free(present); free(verified);
        return 0;
    }

    long recovered = 0, unverified = 0;
    for (long b = 0; b < size; b++) {
        if (!present[b]) continue;
        recovered++;
        if (!verified[b]) unverified++;
    }
    out->recovered = recovered;
    out->unverified = unverified;

    // Locate the JSON markers in the merged stream. They give the (offset ->
    // time) curve, and the byte spans to cut out of the frames they land in.
    long *mo = NULL; double *mt = NULL;
    int nm = scan_markers(buf, verified, size, max_ts, &mo, &mt);
    long *ms = (long *) malloc((size_t) (nm > 0 ? nm : 1) * sizeof(long));
    long *me = (long *) malloc((size_t) (nm > 0 ? nm : 1) * sizeof(long));
    if (ms == NULL || me == NULL) nm = 0;
    for (int m = 0; m < nm; m++) marker_span(buf, size, mo[m], &ms[m], &me[m]);

    // Read each frame's bytes. The 20480-byte flush is not frame-aligned,
    // so once per ~20 KB the firmware writes a JSON marker into the middle of a
    // frame -- but it writes the whole frame either side of it, so cutting the
    // marker out and joining the two halves gives the frame back intact. A frame
    // that would run past the end of the file once the marker is cut out cannot
    // be read whole and is dropped. The frames and the markers both run up the
    // file in order, so one pass over the markers serves every frame.
    int m0 = 0;
    for (int k = 0; k < n; k++) {
        long o = offs[k];
        while (m0 < nm && me[m0] <= o) m0++;
        uint8_t *f = out->fr_bytes + (long) k * stride;
        long p = o;
        int m = m0;
        for (int i = 0; i < stride; i++, p++) {
            for (; m < nm && ms[m] <= p; m++)
                if (p < me[m]) { p = me[m]; out->fr_spliced[k] = 1; }
            if (p >= size) { out->fr_bad[k] = 1; break; }
            f[i] = buf[p];
            // A byte that never came down reads as zero; one from a packet
            // whose CRC failed was placed on an offset nothing vouches for.
            if (!present[p]) out->fr_gap[k] = 1;
            else if (!verified[p]) out->fr_unver[k] = 1;
        }
        out->fr_ctr[k]  = be16(f, 4);
        out->fr_tv[k]   = be16(f, 11);
        out->fr_ts[k]   = -1.0;

        // A frame whose own CRC fails is dropped. Most of these have bytes
        // that never came down, which read as zeros; others carry bytes from a
        // packet whose CSP CRC failed. A rejoined frame fails it too when the
        // firmware lost data at the flush, so that the half after the marker
        // belongs to a later frame (the frame counter jumps across it), and
        // the last frame of a recording fails it, being cut short by the stop.
        if (!out->fr_bad[k] && !frame_crc_ok(out, k))
            out->fr_bad[k] = 1;
    }
    free(ms); free(me);

    // Experiment start = the earliest marker time within a recording window of
    // the marker cluster's centre (rejects a bit-flipped low outlier). Falls
    // back to the clustering hint if no markers parsed here.
    double center = median_time(mt, nm);
    double start = start_hint > 0 ? start_hint : center;
    if (nm > 0 && center > 0) {
        double mn = 0;
        int have = 0;
        for (int k = 0; k < nm; k++) {
            if (fabs(mt[k] - center) > MPI_REC_WINDOW_MS) continue;
            if (!have || mt[k] < mn) { mn = mt[k]; have = 1; }
        }
        if (have) start = mn;
    }
    out->t_start_ms = start;
    if (start > 0) fmt_utc_s(start, out->utc, sizeof out->utc);
    else snprintf(out->utc, sizeof out->utc, "unknown");

    // Recording end = the latest marker still inside the recording window. The
    // firmware writes one every 20 KB it flushes, so the last one lands within
    // a few seconds of the stop, and the span is how long the MPI actually ran.
    out->t_end_ms = start;
    for (int k = 0; k < nm; k++) {
        if (mt[k] < start || mt[k] > start + MPI_REC_WINDOW_MS) continue;
        if (mt[k] > out->t_end_ms) out->t_end_ms = mt[k];
    }

    // Build the (offset -> time) curve: anchor offset 0 to the start, then add
    // each in-window marker keeping the curve strictly increasing in offset and
    // non-decreasing in time (drops corrupted out-of-order points).
    long *coff = (long *) malloc((size_t) (nm + 1) * sizeof(long));
    double *cts = (double *) malloc((size_t) (nm + 1) * sizeof(double));
    int cn = 0;
    if (coff != NULL && cts != NULL && start > 0) {
        coff[cn] = 0; cts[cn] = start; cn++;
        for (int k = 0; k < nm; k++) {
            if (mt[k] < start - 1000.0 || mt[k] > start + MPI_REC_WINDOW_MS) continue;
            if (mo[k] <= coff[cn - 1]) continue;
            if (mt[k] < cts[cn - 1]) continue;
            coff[cn] = mo[k]; cts[cn] = mt[k]; cn++;
        }
        for (int k = 0; k < n; k++)
            out->fr_ts[k] = interp_time(coff, cts, cn, offs[k]);
    }
    free(coff); free(cts);

    free(mo); free(mt);
    return 1;
}

// One download burst: the chunk indices reassembled together in a receive-time
// cluster, plus its embedded experiment time (repr_ms, -1 if none) and the first
// chunk's receive time (recv_ms, for placing marker-less bursts).
typedef struct {
    int   *idx;
    int    nidx;
    double repr_ms;
    double recv_ms;
    int    exp;      // assigned experiment id, -1 until clustered
} burst_t;

// Load the experiments from an open DB: all of them, or with `since` those the
// packets load_chunks picks out make. Returns the experiment count and fills
// *out (caller frees via free_experiments).
static int load_experiments_from_db(sqlite3 *db, const char *since, long long after_id,
                                    experiment_t **out)
{
    *out = NULL;
    chunk_t *cs = NULL; int n = 0;
    if (load_chunks(db, since, after_id, &cs, &n) != 0 || n == 0) { free(cs); return 0; }

    // Newest packet receive time bounds plausible marker timestamps: a capture
    // cannot be downlinked before it happens, so a later timestamp is a bit-flip.
    double max_recv = 0;
    for (int k = 0; k < n; k++) if (cs[k].ts_ms > max_recv) max_recv = cs[k].ts_ms;
    double max_ts = max_recv + 3600000.0;   // +1 h slack

    // Pass 1: cluster chunks into download bursts (sync-bearing, 15-min gap),
    // keep only those that reassemble to valid MPI, and read each burst's
    // embedded experiment time.
    int *idx = (int *) malloc((size_t) n * sizeof(int));
    burst_t *bs = NULL; int nb = 0, bcap = 0;
    if (idx == NULL) goto done;

    int i = 0;
    while (i < n) {
        if (!cs[i].has_sync) { i++; continue; }
        double first_sync = cs[i].ts_ms, last_sync = cs[i].ts_ms;
        int last_i = i;
        for (int k = i + 1; k < n; k++) {
            if (!cs[k].has_sync) continue;
            if (cs[k].ts_ms - last_sync > MPI_SESSION_GAP_MS) break;
            last_sync = cs[k].ts_ms; last_i = k;
        }
        double wlo = first_sync - MPI_SESSION_MARGIN_MS;
        double whi = last_sync + MPI_SESSION_MARGIN_MS;
        int nidx = 0;
        for (int k = 0; k < n; k++) {
            if (cs[k].ts_ms < wlo || cs[k].ts_ms > whi) continue;
            idx[nidx++] = k;
        }
        i = last_i + 1;

        uint8_t *buf = NULL, *present = NULL, *verified = NULL;
        long dropped = 0;
        long size = reassemble(cs, idx, nidx, 0, 0, &buf, &present, &verified, &dropped);
        if (size >= MPI_MIN_FILE_BYTES && count_sync(buf, size) >= MPI_MIN_SYNC) {
            long *mo = NULL; double *mt = NULL;
            int nm = scan_markers(buf, verified, size, max_ts, &mo, &mt);
            double repr = median_time(mt, nm);
            free(mo); free(mt);

            if (nb == bcap) {
                bcap = bcap ? bcap * 2 : 16;
                bs = (burst_t *) realloc(bs, (size_t) bcap * sizeof *bs);
            }
            bs[nb].idx = (int *) malloc((size_t) nidx * sizeof(int));
            memcpy(bs[nb].idx, idx, (size_t) nidx * sizeof(int));
            bs[nb].nidx = nidx;
            bs[nb].repr_ms = repr;
            bs[nb].recv_ms = first_sync;
            bs[nb].exp = -1;
            nb++;
        }
        free(buf); free(present); free(verified);
    }
    free(idx);

    if (nb == 0) goto done;

    // The command log says which run each burst's markers belong to, and names
    // the file each experiment was written to on the satellite, which the
    // re-download export needs. An absent or unreadable sent_tcmd table just
    // leaves the name blank.
    mpicmd_t *cmds = NULL;
    int ncmds = load_mpi_commands(db, &cmds);

    // Pass 2: cluster bursts into experiments by embedded marker time. Sort the
    // bursts that have a marker time, then split whenever the gap exceeds
    // MPI_EXP_GAP_MS, or two bursts were recorded by different run commands.
    // On 2026-09-17 the MPI was run three times, 65 s apart; pieced together
    // as one file, their packets overwrote each other at the same offsets.
    // Experiments come out in time order.
    int *ord = (int *) malloc((size_t) nb * sizeof(int));
    int nord = 0;
    for (int b = 0; b < nb; b++) if (bs[b].repr_ms > 0) ord[nord++] = b;
    // insertion sort ord[] by repr_ms (nb is tiny)
    for (int a = 1; a < nord; a++) {
        int key = ord[a]; double kv = bs[key].repr_ms; int b = a - 1;
        while (b >= 0 && bs[ord[b]].repr_ms > kv) { ord[b + 1] = ord[b]; b--; }
        ord[b + 1] = key;
    }
    int nexp = 0;
    double *exp_hint = (double *) malloc((size_t) (nord + 1) * sizeof(double));
    double prev = -1;
    const mpicmd_t *prev_run = NULL;
    for (int a = 0; a < nord; a++) {
        double t = bs[ord[a]].repr_ms;
        const mpicmd_t *run = run_command_at(cmds, ncmds, t);
        int other_run = run != NULL && prev_run != NULL
                        && strcmp(run->path, prev_run->path) != 0;
        if (a == 0 || t - prev > MPI_EXP_GAP_MS || other_run) {
            exp_hint[nexp] = t;           // first (earliest) marker time of the cluster
            nexp++;
        }
        bs[ord[a]].exp = nexp - 1;
        prev = t;
        prev_run = run;
    }

    // Marker-less bursts (rare) attach to the nearest experiment by receive time.
    for (int b = 0; b < nb; b++) {
        if (bs[b].exp >= 0) continue;
        int best = -1; double bestd = 0;
        for (int c = 0; c < nb; c++) {
            if (bs[c].exp < 0) continue;
            double d = fabs(bs[c].recv_ms - bs[b].recv_ms);
            if (best < 0 || d < bestd) { best = bs[c].exp; bestd = d; }
        }
        bs[b].exp = best;   // -1 if no experiment had markers at all
    }

    // What the satellite said each of those files is actually long.
    bulk_size_table_t sizes = {0};
    load_bulk_log(db, &sizes);

    // Pass 3: for each experiment, union its bursts' chunks (dedup) and build.
    experiment_t *exps = (experiment_t *) malloc((size_t) (nexp > 0 ? nexp : 1) * sizeof *exps);
    int *uidx = (int *) malloc((size_t) n * sizeof(int));
    char *seen = (char *) malloc((size_t) n);
    int nout = 0;
    if (exps != NULL && uidx != NULL && seen != NULL) {
        for (int e = 0; e < nexp; e++) {
            memset(seen, 0, (size_t) n);
            int nu = 0;
            for (int b = 0; b < nb; b++) {
                if (bs[b].exp != e) continue;
                for (int j = 0; j < bs[b].nidx; j++) {
                    int ci = bs[b].idx[j];
                    if (!seen[ci]) { seen[ci] = 1; uidx[nu++] = ci; }
                }
            }
            // Build once to read the markers, which is what names the file;
            // then, if the satellite has told us how long that file is, build
            // again against the real length. The first build's size is only the
            // largest offset that survived the grid filter.
            experiment_t ex;
            if (nu > 0 && build_experiment(cs, uidx, nu, exp_hint[e], max_ts, 0, 0, &ex)) {
                label_experiment(&ex, cmds, ncmds);
                int exact = 0;
                long known = bulk_size_lookup(&sizes, ex.sat_path, &exact);
                if (known > 0 && known != ex.size) {
                    experiment_t re;
                    if (build_experiment(cs, uidx, nu, exp_hint[e], max_ts,
                                         known, exact, &re)) {
                        label_experiment(&re, cmds, ncmds);
                        free_experiment(&ex);
                        ex = re;
                    }
                }
                // Only claim the length came from the satellite if it is the
                // length actually reconstructed against: a floor the chunks
                // already reach past is the chunks' answer, not the log's.
                if (known > 0 && known == ex.size) {
                    ex.size_from_log = 1;
                    ex.size_exact = exact;
                }
                exps[nout++] = ex;
            }
        }
    }
    // Built oldest first; the list shows the newest at the top.
    for (int a = 0, b = nout - 1; a < b; a++, b--) {
        experiment_t t = exps[a];
        exps[a] = exps[b];
        exps[b] = t;
    }
    free(cmds);
    bulk_size_free(&sizes);
    free(uidx); free(seen); free(ord); free(exp_hint);
    *out = exps;

    for (int b = 0; b < nb; b++) free(bs[b].idx);
    free(bs);
    for (int k = 0; k < n; k++) free(cs[k].data);
    free(cs);
    return nout;

done:
    for (int b = 0; b < nb; b++) free(bs[b].idx);
    free(bs);
    for (int k = 0; k < n; k++) free(cs[k].data);
    free(cs);
    return 0;
}

static void free_experiments(experiment_t *exps, int nexp)
{
    for (int k = 0; k < nexp; k++) free_experiment(&exps[k]);
    free(exps);
}

// ---- the cache -------------------------------------------------------------
//
// Recordings that started more than a week before the cache was written are
// kept in it, as built, and the rest are rebuilt from the DB at every start
// (see viewer_cache.h for the policy). An experiment goes into the file as
// its struct followed by every array it points to; reading one back puts
// fresh arrays where the writer's pointers were.

#define MPI_CACHE_NAME "mpi_viewer"
// The attitudes keep a cache of their own (beacon_attitude.h).
#define MPI_ATTITUDE_CACHE_NAME "mpi_viewer_attitude"

// What a load says about where its experiments came from, for the viewer to
// pass on.
typedef struct {
    int    from_cache;   // experiments read out of the cache
    int    newer;        // newer downloads of cached recordings left out
    double cutoff_ms;    // the cache holds recordings started before this
} load_note_t;

static void write_cache(const char *db_path, const experiment_t *exps, int nexp,
                        double cutoff_ms, long long max_id)
{
    viewer_cache_info_t info = { .cutoff_ms = cutoff_ms, .max_id = max_id };
    viewer_cache_writer_t w;
    if (viewer_cache_create(&w, MPI_CACHE_NAME, db_path, &info) != 0) {
        fprintf(stderr, "mpi_viewer: cannot write the cache; every start will rebuild\n");
        return;
    }
    int n = 0;
    for (int k = 0; k < nexp; k++) if (exps[k].t_start_ms < cutoff_ms) n++;
    viewer_cache_write(&w, &n, sizeof n);
    for (int k = 0; k < nexp; k++) {
        const experiment_t *e = &exps[k];
        if (e->t_start_ms >= cutoff_ms) continue;
        size_t size = (size_t) e->size, nf = (size_t) e->nframes;
        viewer_cache_write(&w, e, sizeof *e);
        viewer_cache_write(&w, e->buf, size);
        viewer_cache_write(&w, e->present, size);
        viewer_cache_write(&w, e->verified, size);
        viewer_cache_write(&w, e->fr_off, nf * sizeof *e->fr_off);
        viewer_cache_write(&w, e->fr_ctr, nf * sizeof *e->fr_ctr);
        viewer_cache_write(&w, e->fr_tv, nf * sizeof *e->fr_tv);
        viewer_cache_write(&w, e->fr_ts, nf * sizeof *e->fr_ts);
        viewer_cache_write(&w, e->fr_bytes, nf * (size_t) e->stride);
        viewer_cache_write(&w, e->fr_bad, nf * sizeof *e->fr_bad);
        viewer_cache_write(&w, e->fr_spliced, nf * sizeof *e->fr_spliced);
        viewer_cache_write(&w, e->fr_unver, nf * sizeof *e->fr_unver);
        viewer_cache_write(&w, e->fr_gap, nf * sizeof *e->fr_gap);
    }
    if (viewer_cache_commit(&w) != 0)
        fprintf(stderr, "mpi_viewer: cannot write the cache %s\n", w.path);
}

// The experiments in an open cache file. Returns the count, or -1 if the file
// is damaged.
static int read_cache(FILE *f, experiment_t **out)
{
    *out = NULL;
    int n = 0;
    if (viewer_cache_read(f, &n, sizeof n) != 0 || n < 0 || n > 100000) return -1;
    experiment_t *exps = (experiment_t *) calloc((size_t) (n > 0 ? n : 1), sizeof *exps);
    if (exps == NULL) return -1;
    for (int k = 0; k < n; k++) {
        experiment_t *e = &exps[k];
        if (viewer_cache_read(f, e, sizeof *e) != 0 || e->size < 0 || e->nframes < 0
            || e->npix < 1 || e->npix > MAX_NPIX
            || e->stride != PIX_START + 2 * e->npix + 2) {
            memset(e, 0, sizeof *e);
            free_experiments(exps, k);
            return -1;
        }
        size_t size = (size_t) e->size, nf = (size_t) e->nframes;
        e->buf        = viewer_cache_read_alloc(f, size);
        e->present    = e->buf ? viewer_cache_read_alloc(f, size) : NULL;
        e->verified   = e->present ? viewer_cache_read_alloc(f, size) : NULL;
        e->fr_off     = e->verified ? viewer_cache_read_alloc(f, nf * sizeof *e->fr_off) : NULL;
        e->fr_ctr     = e->fr_off ? viewer_cache_read_alloc(f, nf * sizeof *e->fr_ctr) : NULL;
        e->fr_tv      = e->fr_ctr ? viewer_cache_read_alloc(f, nf * sizeof *e->fr_tv) : NULL;
        e->fr_ts      = e->fr_tv ? viewer_cache_read_alloc(f, nf * sizeof *e->fr_ts) : NULL;
        e->fr_bytes   = e->fr_ts ? viewer_cache_read_alloc(f, nf * (size_t) e->stride) : NULL;
        e->fr_bad     = e->fr_bytes ? viewer_cache_read_alloc(f, nf * sizeof *e->fr_bad) : NULL;
        e->fr_spliced = e->fr_bad ? viewer_cache_read_alloc(f, nf * sizeof *e->fr_spliced) : NULL;
        e->fr_unver   = e->fr_spliced ? viewer_cache_read_alloc(f, nf * sizeof *e->fr_unver) : NULL;
        e->fr_gap     = e->fr_unver ? viewer_cache_read_alloc(f, nf * sizeof *e->fr_gap) : NULL;
        if (e->fr_gap == NULL) {
            free_experiments(exps, k + 1);
            return -1;
        }
    }
    *out = exps;
    return n;
}

static int by_newest_start(const void *a, const void *b)
{
    double ta = ((const experiment_t *) a)->t_start_ms;
    double tb = ((const experiment_t *) b)->t_start_ms;
    return (ta < tb) - (ta > tb);
}

// A freshly built experiment is the same recording as a cached one when their
// start times sit within MPI_EXP_GAP_MS and the command log does not give them
// different files, which is what the clustering pass goes by.
static int is_cached(const experiment_t *e, const experiment_t *cached, int nc)
{
    for (int k = 0; k < nc; k++)
        if (fabs(e->t_start_ms - cached[k].t_start_ms) <= MPI_EXP_GAP_MS
            && (e->sat_path[0] == '\0' || cached[k].sat_path[0] == '\0'
                || strcmp(e->sat_path, cached[k].sat_path) == 0)) return 1;
    return 0;
}

// Load the experiments to show: the cached ones and the rest rebuilt from the
// DB, or with `rebuild` (or no usable cache) every one of them rebuilt, and the
// cache written afresh. Returns the count (0 on any failure). Used at startup
// and on F5 (shift-F5 rebuilds).
static int load_experiments(const char *db_path, int rebuild, experiment_t **out,
                            load_note_t *note)
{
    *out = NULL;
    memset(note, 0, sizeof *note);
    sqlite3 *db = NULL;
    if (sqlite3_open_v2(db_path, &db, SQLITE_OPEN_READONLY, NULL) != SQLITE_OK) {
        fprintf(stderr, "mpi_viewer: cannot open %s: %s\n",
                db_path, db ? sqlite3_errmsg(db) : "open failed");
        if (db) sqlite3_close(db);
        return 0;
    }
    // Read before the packets are, so a row that lands during the load is
    // looked at again next time rather than never.
    long long max_id = viewer_cache_db_max_id(db);
    double cutoff = viewer_cache_now_ms() - VIEWER_CACHE_SETTLED_MS;

    viewer_cache_info_t ci = {0};
    experiment_t *cached = NULL;
    int nc = -1;
    FILE *cf = (rebuild || max_id < 0) ? NULL
             : viewer_cache_open(MPI_CACHE_NAME, db_path, max_id, &ci);
    if (cf != NULL) {
        nc = read_cache(cf, &cached);
        fclose(cf);
    }

    if (nc < 0) {
        int n = load_experiments_from_db(db, NULL, 0, out);
        sqlite3_close(db);
        if (n > 0 && max_id >= 0) write_cache(db_path, *out, n, cutoff, max_id);
        return n;
    }

    char since[32];
    viewer_cache_iso(ci.cutoff_ms - VIEWER_CACHE_MARGIN_MS, since, sizeof since);
    experiment_t *fresh = NULL;
    int nf = load_experiments_from_db(db, since, ci.max_id, &fresh);
    sqlite3_close(db);

    // A fresh experiment that started before the cutoff, or that is one of the
    // cached recordings, is part of one the cache already holds: the
    // stretch of its download that falls inside the window. Only packets
    // the cache has not seen make it worth telling the operator about.
    experiment_t *all = (experiment_t *) malloc((size_t) (nc + nf > 0 ? nc + nf : 1) * sizeof *all);
    if (all == NULL) {
        free_experiments(cached, nc);
        free_experiments(fresh, nf);
        return 0;
    }
    int n = 0;
    for (int k = 0; k < nc; k++) all[n++] = cached[k];
    for (int k = 0; k < nf; k++) {
        if (fresh[k].t_start_ms >= ci.cutoff_ms && !is_cached(&fresh[k], cached, nc)) {
            all[n++] = fresh[k];
            continue;
        }
        if (fresh[k].max_id > ci.max_id) note->newer++;
        free_experiment(&fresh[k]);
    }
    free(cached);
    free(fresh);
    qsort(all, (size_t) n, sizeof *all, by_newest_start);
    note->from_cache = nc;
    note->cutoff_ms = ci.cutoff_ms;

    // Move the cutoff up to a week ago once it has fallen a day behind. The
    // recordings that cross it were rebuilt whole just now, every packet of
    // theirs having come down after they started. Held back while there are
    // newer downloads the cache has not taken in, which moving the cutoff
    // past them would forget.
    if (note->newer == 0 && cutoff - ci.cutoff_ms >= VIEWER_CACHE_ROLL_MS) {
        write_cache(db_path, all, n, cutoff, max_id);
        note->from_cache = 0;
        for (int k = 0; k < n; k++) if (all[k].t_start_ms < cutoff) note->from_cache++;
        note->cutoff_ms = cutoff;
    }
    *out = all;
    return n;
}

// The line that says the DB has downloads of cached recordings the cache has
// not taken in; "" when it has none.
static void newer_note(const load_note_t *note, char *out, size_t n)
{
    out[0] = '\0';
    if (note->newer == 0) return;
    char day[24];
    fmt_utc_s(note->cutoff_ms, day, sizeof day);
    day[10] = '\0';
    snprintf(out, n, "%d newer download%s of recordings from before %s not shown: "
             "shift-F5 rebuilds them", note->newer, note->newer == 1 ? "" : "s", day);
}

// ---- bench recordings ------------------------------------------------------
//
// On the bench the MPI's ground-support equipment records the instrument as a
// run of records, each a 12-byte header and then one MPI frame:
//     0..3   sync 0A 0B 0C 0D
//     4..5   record counter                       (big-endian uint16)
//     6..11  when the GSE logged it, unix ms      (big-endian, 48 bits)
//     12..   the frame, 0C FF FF 0C first
// The frame is laid out as on the satellite -- 20 aux bytes, the pixels, the
// CRC-16 -- but its pixel range is whatever the instrument was set to that day:
// 65 pixels (48..112) as in flight, 133 (0..132), or 16 (70..85) among the 2025
// files. So the frame's length is read off the spacing of the records rather
// than assumed, the same in every record of a file. Frames from instrument
// firmware 15 and 17 pass their own CRC; firmware 13's, in the files from
// March to mid-May 2025, are an older layout and do not.
#define GSE_SYNC        "\x0A\x0B\x0C\x0D"
#define GSE_SYNC_LEN    4
#define GSE_HEADER_LEN  12

// Whether a GSE record carrying an MPI frame starts at byte p.
static int gse_record_at(const uint8_t *d, long size, long p)
{
    return p + GSE_HEADER_LEN + MPI_SYNC_WORD_LEN <= size
        && memcmp(d + p, GSE_SYNC, GSE_SYNC_LEN) == 0
        && memcmp(d + p + GSE_HEADER_LEN, MPI_SYNC_WORD, MPI_SYNC_WORD_LEN) == 0;
}

// Build a bench recording as one experiment, its frames laid end to end as the
// file the rest of the viewer reads, timed by the GSE's own clock. Returns 1, or
// 0 having said why on stderr.
static int build_gse_experiment(const char *path, const uint8_t *d, long size,
                                experiment_t *out)
{
    // Every record start, and the length most records are apart: the record
    // length. A record header can also turn up by chance inside pixel data, so
    // the length is the commonest spacing, not the first one seen.
    long *rec = NULL;
    int nrec = 0, cap = 0;
    for (long p = 0; p + GSE_HEADER_LEN + MPI_SYNC_WORD_LEN <= size; p++) {
        if (!gse_record_at(d, size, p)) continue;
        if (nrec == cap) {
            cap = cap ? cap * 2 : 1024;
            long *nr = (long *) realloc(rec, (size_t) cap * sizeof *rec);
            if (nr == NULL) { free(rec); return 0; }
            rec = nr;
        }
        rec[nrec++] = p;
    }
    long len_val[16] = {0};
    int len_cnt[16] = {0}, nlen = 0;
    for (int i = 1; i < nrec; i++) {
        long L = rec[i] - rec[i - 1];
        int j = 0;
        while (j < nlen && len_val[j] != L) j++;
        if (j == nlen) {
            if (nlen == 16) continue;
            len_val[nlen++] = L;
        }
        len_cnt[j]++;
    }
    long reclen = 0;
    int best = 0;
    for (int j = 0; j < nlen; j++)
        if (len_cnt[j] > best) { best = len_cnt[j]; reclen = len_val[j]; }
    if (nrec < MPI_MIN_SYNC || reclen == 0) {
        fprintf(stderr, "mpi_viewer: %s holds %d bench record%s, too few to show\n",
                path, nrec, nrec == 1 ? "" : "s");
        free(rec);
        return 0;
    }
    int flen = (int) (reclen - GSE_HEADER_LEN);
    int npix = (flen - PIX_START - 2) / 2;
    if (npix < 1 || npix > MAX_NPIX || PIX_START + 2 * npix + 2 != flen) {
        fprintf(stderr, "mpi_viewer: %s: its bench records are %ld bytes apart, "
                        "which holds no MPI frame\n", path, reclen);
        free(rec);
        return 0;
    }

    // The records that hold a whole frame, skipping any start that falls
    // inside the record before it (a header seen in pixel data).
    int n = 0;
    long next = 0;
    for (int i = 0; i < nrec; i++) {
        if (rec[i] < next || rec[i] + reclen > size) continue;
        rec[n++] = rec[i];
        next = rec[i] + reclen;
    }

    memset(out, 0, sizeof *out);
    out->stride = flen;
    out->npix = npix;
    out->bench = 1;
    out->nframes = n;
    out->size = (long) n * flen;
    out->buf      = (uint8_t *) malloc((size_t) out->size);
    out->present  = (uint8_t *) malloc((size_t) out->size);
    out->verified = (uint8_t *) malloc((size_t) out->size);
    out->fr_off   = (long *) malloc((size_t) n * sizeof(long));
    out->fr_ctr   = (int *) malloc((size_t) n * sizeof(int));
    out->fr_tv    = (int *) malloc((size_t) n * sizeof(int));
    out->fr_ts    = (double *) malloc((size_t) n * sizeof(double));
    out->fr_bad   = (int *) calloc((size_t) n, sizeof(int));
    out->fr_unver = (int *) calloc((size_t) n, sizeof(int));
    out->fr_gap   = (int *) calloc((size_t) n, sizeof(int));
    out->fr_spliced = (int *) calloc((size_t) n, sizeof(int));
    out->fr_bytes = (uint8_t *) malloc((size_t) out->size);
    if (out->buf == NULL || out->present == NULL || out->verified == NULL
        || out->fr_off == NULL || out->fr_ctr == NULL || out->fr_tv == NULL
        || out->fr_ts == NULL || out->fr_bad == NULL || out->fr_unver == NULL
        || out->fr_gap == NULL || out->fr_spliced == NULL || out->fr_bytes == NULL) {
        fprintf(stderr, "mpi_viewer: out of memory reading %s\n", path);
        free_experiment(out);
        free(rec);
        return 0;
    }
    // Read off disk, so every byte is there and none came from a failed packet.
    memset(out->present, 1, (size_t) out->size);
    memset(out->verified, 1, (size_t) out->size);

    int good = 0;
    for (int k = 0; k < n; k++) {
        const uint8_t *h = d + rec[k];
        memcpy(out->buf + (long) k * flen, h + GSE_HEADER_LEN, (size_t) flen);
        memcpy(out->fr_bytes + (long) k * flen, h + GSE_HEADER_LEN, (size_t) flen);
        out->fr_off[k] = (long) k * flen;
        const uint8_t *f = frame_at(out, k);
        out->fr_ctr[k] = be16(f, 4);
        out->fr_tv[k]  = be16(f, 11);
        double ms = 0.0;
        for (int i = 6; i < GSE_HEADER_LEN; i++) ms = ms * 256.0 + h[i];
        out->fr_ts[k] = ms;
        out->fr_bad[k] = !frame_crc_ok(out, k);
        if (!out->fr_bad[k]) good++;
    }
    if (good == 0) {
        fprintf(stderr, "mpi_viewer: %s: none of its %d bench frames passes its own "
                        "checksum -- instrument firmware %d, an older frame layout "
                        "than this viewer reads\n", path, n, out->fr_bytes[8]);
        free_experiment(out);
        free(rec);
        return 0;
    }

    out->t_start_ms = out->fr_ts[0];
    out->t_end_ms = out->fr_ts[n - 1];
    fmt_utc_s(out->t_start_ms, out->utc, sizeof out->utc);
    out->recovered = out->size;
    out->t_first_recv_ms = out->t_last_recv_ms = (double) time(NULL) * 1000.0;
    snprintf(out->src_file, sizeof out->src_file, "%s", path);
    free(rec);
    return 1;
}

// Load one MPI science-data file from disk -- a file mpi_reconstruct wrote, or
// one copied straight off the satellite -- as a single experiment. It goes
// through the same build as a DB experiment, as one verified chunk spanning the
// whole file, so frame finding, marker timing and the JSON-splice drop all
// apply unchanged. A file on disk carries no record of which bytes never came
// down (mpi_reconstruct leaves them as its fill value), so every byte counts as
// present. Returns the count, 1 or 0 (caller frees via free_experiments).
static int load_experiment_from_file(const char *path, experiment_t **out)
{
    *out = NULL;
    FILE *f = fopen(path, "rb");
    if (f == NULL) {
        fprintf(stderr, "mpi_viewer: cannot open %s\n", path);
        return 0;
    }
    long size = -1;
    if (fseek(f, 0, SEEK_END) == 0) size = ftell(f);
    if (size < 0 || fseek(f, 0, SEEK_SET) != 0) {
        fprintf(stderr, "mpi_viewer: cannot read %s\n", path);
        fclose(f);
        return 0;
    }
    uint8_t *data = (uint8_t *) malloc((size_t) (size > 0 ? size : 1));
    if (data == NULL || (long) fread(data, 1, (size_t) size, f) != size) {
        fprintf(stderr, "mpi_viewer: cannot read %s\n", path);
        free(data); fclose(f);
        return 0;
    }
    fclose(f);

    // A bench recording opens on a GSE record, and runs as long as the bench
    // session did: the satellite's download limit has nothing to say about it.
    if (gse_record_at(data, size, 0)) {
        experiment_t *e = (experiment_t *) malloc(sizeof *e);
        int ok = e != NULL && build_gse_experiment(path, data, size, e);
        free(data);
        if (!ok) { free(e); return 0; }
        *out = e;
        return 1;
    }
    if (size > BULK_FILE_MAX_PLAUSIBLE) {
        fprintf(stderr, "mpi_viewer: %s is %ld bytes, larger than any MPI file "
                        "the satellite can send\n", path, size);
        free(data);
        return 0;
    }

    // There is no receive time to bound the markers with, so the clock does:
    // a recording cannot have been made after the file holding it was read.
    double now_ms = (double) time(NULL) * 1000.0;
    chunk_t c = {0};
    c.ts_ms = now_ms;
    c.off = 0;
    c.crc_ok = 1;
    c.dlen = size;
    c.has_sync = 1;
    c.data = data;
    int idx = 0;

    experiment_t *exps = (experiment_t *) malloc(sizeof *exps);
    int n = 0;
    if (exps != NULL
        && build_experiment(&c, &idx, 1, 0, now_ms + 3600000.0, size, 1, &exps[0])) {
        exps[0].size_from_log = 0;
        snprintf(exps[0].src_file, sizeof exps[0].src_file, "%s", path);
        n = 1;
    } else {
        fprintf(stderr, "mpi_viewer: %s does not look like MPI science data "
                        "(needs >= %d bytes and the 0C FF FF 0C sync word at least "
                        "%d times)\n", path, MPI_MIN_FILE_BYTES, MPI_MIN_SYNC);
        free(exps);
        exps = NULL;
    }
    free(data);
    *out = exps;
    return n;
}

// Load from the file when one was named, else from the DB and its cache. A
// file never touches the cache, so its note is left empty.
static int load_file_or_db(const char *file_path, const char *db_path, int rebuild,
                           experiment_t **out, load_note_t *note)
{
    if (file_path != NULL) {
        memset(note, 0, sizeof *note);
        return load_experiment_from_file(file_path, out);
    }
    return load_experiments(db_path, rebuild, out, note);
}

// ---- target-voltage setpoints ----------------------------------------------
//
// The inner dome TARGET voltage (aux bytes 11-12) is the commanded bias: a
// setpoint m = m*(65536/N) - 1 for m = 1..N (so 4095, 8191 .. 65535 for N=16),
// where m = N (65535) is the 0 V background and lower m are increasingly
// negative bias. It sets both N (the setpoint count, via detect_n_targets) and
// each frame's column (via col_of). Because the real values sit on a coarse
// grid, a bit-flipped voltage lands off-grid and is rejected -- unlike the raw
// scan-index byte, where any 0..31 looks valid -- which is why the column axis
// is keyed off the voltage. The firmware never commands m = N-1, and it
// commands m = N twice a sweep, so a sweep's N frames fill N-1 columns.

// Setpoint index (0..n-1) of a target voltage on the n-step grid, or -1 if the
// value is off-grid (a corrupted byte).
static int tv_row(int tv, int n)
{
    int step = 65536 / n;
    int m = (tv + 1 + step / 2) / step;              // nearest setpoint
    if (m < 1 || m > n) return -1;
    int nearest = m * step - 1;
    int diff = tv - nearest; if (diff < 0) diff = -diff;
    if (diff > step / 8) return -1;                  // too far from any setpoint
    return m - 1;
}

// Number of target setpoints actually used (8 or 16). The 8-step scan uses only
// the even setpoints of the 16-grid, so if the odd ones (rows 0,2,4,..) show up
// the scan is 16-step.
static int detect_n_targets(const experiment_t *s)
{
    int odd = 0;
    for (int k = 0; k < s->nframes; k++) {
        int r = tv_row(s->fr_tv[k], 16);
        if (r >= 0 && (r & 1) == 0) odd++;           // r even <=> a 16-only setpoint
    }
    return odd >= 4 ? 16 : 8;
}

// ---- viewer state ----------------------------------------------------------

enum { SCALE_AUTO_IMAGE, SCALE_AUTO_SESSION, SCALE_MANUAL };

// A night reference background (see build_reference): pixel by pixel, the
// dark pattern less its own mean, a[j] + b[j] * (temperature - t0), for one
// pixel range and integration period.
typedef struct {
    int    nframes;            // reference frames it was fitted to, 0 = none
    int    nrec;               // reference recordings they came from
    int    npix, first_px;     // the pixel range it covers
    int    intper;             // and the integration period
    int    any_attitude;       // its frames were taken whatever the attitude, in shadow
    double t0, tmin, tmax;     // temperature it is centred on, and the range seen
    double a[MAX_NPIX], b[MAX_NPIX];
    double worst_rms;          // worst 30 s of a reference recording off the fit, DN rms
    double level_per_frame;    // the whole strip's drift, DN per frame counted since a start
} refbg_t;

// The night reference backgrounds, one for each integration period the MPI
// has been flown at.
#define REF_MAX_MODELS 4
typedef struct {
    int     n;
    refbg_t m[REF_MAX_MODELS];
} refset_t;

typedef struct {
    int    sel;            // selected experiment
    int    img_pos;        // position within the selected experiment's image list
    int   *fr_img;         // per-frame image index (<0 = dropped / corrupt frame)
    int    n_img;
    int    n_targets;      // detected setpoints per sweep (8 or 16)
    int    fpi;            // scan period: n_targets or the override (boundary + column map)
    int    ncols;          // image width in columns (== fpi: every frame of the sweep gets one)
    int    fpi_override;   // 0 = use the detected count, else forced 8/16
    int    cmap;           // colour map index, shared by the image and the whereogram
    int    zoom;
    int    scale_mode;
    int    dn_min, dn_max;
    int    sess_min, sess_max;
    int    playing;
    float  ips;
    float  accum;
    int    fine;           // fine stepping on (F2): the arrows and playback go a frame at a time
    int    cur_col;        // the column a frame at a time is on, -1 when stepping whole images
    int    clean_stage;    // how much of the cleaning to apply (see the stage enum)
    int    clean_step;     // the step b comes back on at, and shift-B moves
    int    clean_win;      // images in the sliding background window (odd)
    int    clean_mean;     // background estimator: 0 = median, 1 = mean
    int    clean_ref;      // after step 1: 0 = steps 2 and 3, 1 = the night reference (shift-K)
    const refset_t *ref;   // the night reference backgrounds
    float *clean_pix;      // nframes * npix cleaned counts, NULL until built
    unsigned char *clean_ok;  // per frame: a cleaned value exists
    int   *key_fr;         // the frames that carried a background estimate
    int    n_key;
    int    key_step;       // frames between background estimates (256 by default)
    int    n_pre_key;      // frames ahead of the first background estimate
    int    clean_frames;   // frames a cleaned value was built for
    int    bg_samples;     // images whose first frame was fit to be a sample
    int    bg_short;       // images whose window lost at least one to that test
    int    plots;          // the plots under the whereogram are on (p)
    int    hide_aux;       // the aux panel is hidden, the whereogram moved up (h)
    int    mom_thr;        // DN taken off every pixel before the first moment ([ and ])
    double mom_range;      // the first-moment strip runs mom_mid -/+ mom_range px (wheel)
    double mom_mid;        // the value at its middle, 0 to start
} view_t;

// Column of frame k within its image, from the inner-dome TARGET voltage (the
// commanded bias) -- of the frame BEFORE it, because a frame's pixels were
// integrated during the previous frame's slot while its aux was stamped a slot
// later (see the file header). So the previous frame has to really be the
// previous one: its counter one less than this one's, and its own aux sound.
//
// The columns are the physical scan axis, laid out in the order the sweep runs:
// the 0 V background at the far LEFT, then increasingly negative bias voltages
// to the RIGHT, so the most negative (setpoint 4095, m = 1) is next to last.
// Left to right is therefore also earliest to latest, the same direction the
// whereogram runs, which is what lets an image be read as the stretch of
// whereogram its playback head is sitting on -- and every frame of the sweep is
// drawn, so consecutive images tile that stretch with nothing left over.
//
// The dome sits at 0 V for two slots per sweep, so 0 V is measured at both ends
// of the image: the raw background at the left, and at the far right the same
// 0 V read again with that background taken off it, which is the residue the
// subtraction leaves. Both are real frames of the sweep and both get a column,
// which is why an image is fpi columns wide, not fpi-1.
//
// Returns -1 for an off-grid (bit-flipped) voltage, for the setpoint the
// firmware never commands (m = fpi-1, e.g. 61439 for fpi=16), and for a frame
// whose predecessor did not come down -- without it there is no telling which
// column the frame belongs in.
static int col_of(const view_t *v, const experiment_t *s, int k)
{
    if (k == 0 || s->fr_bad[k - 1]) return -1;
    if (((s->fr_ctr[k - 1] + 1) & 0xFFFF) != s->fr_ctr[k]) return -1;
    int r = tv_row(s->fr_tv[k - 1], v->fpi);  // 0..fpi-1 setpoint index, or -1
    if (r < 0) return -1;
    if (r == v->fpi - 1) {
        // Both frames of the 0 V dwell. The raw one is recognisable because its
        // own aux has already moved on to the first negative setpoint, while
        // the subtracted one still reads 0 V in its own aux; the sweep starts
        // on the first and ends on the second.
        if (tv_row(s->fr_tv[k], v->fpi) == v->fpi - 1) return v->fpi - 1;
        return 0;                              // raw background -> far left
    }
    if (r == v->fpi - 2) return -1;           // never-commanded setpoint
    return v->fpi - 2 - r;                     // rightward = more negative
}

// Detect the setpoint count for the current experiment; fpi is the scan period
// (frames per sweep) and ncols the image width, which is the same thing: every
// frame of the sweep gets a column (see col_of).
static void apply_scan(view_t *v, const experiment_t *s)
{
    v->n_targets = detect_n_targets(s);
    v->fpi = v->fpi_override ? v->fpi_override : v->n_targets;
    if (v->fpi < 2) v->fpi = 16;
    v->ncols = v->fpi;
}

// Assign every frame to an image, one image per sweep, in file order. The
// column within the image comes from the target voltage (see col_of); the
// sweep comes from the frame counter, which steps by exactly one a frame, so a
// frame's counter less its column is the counter of its sweep's first frame
// and names the sweep. Every frame of a sweep works that out for itself, so a
// sweep whose first frame never came down is still one image, and the next
// sweep does not run on into it.
//
// A counter that steps back also starts a new image, even onto a sweep name
// already seen. The counter starts again from zero when the instrument
// restarts, and the sweeps after it reach the counters the sweeps before it
// had. The frame is not the one already drawn in that column, and must not be
// drawn over it.
//
// Frames that are dropped, or whose column cannot be told, get fr_img < 0.
static void rebuild_image_list(view_t *v, const experiment_t *s)
{
    free(v->fr_img);
    v->fr_img = NULL; v->n_img = 0;
    if (s == NULL || s->nframes == 0) return;
    v->fr_img = (int *) malloc((size_t) s->nframes * sizeof(int));
    if (v->fr_img == NULL) return;

    int n = 0, prev_ctr = 0, cur_first = 0;
    for (int k = 0; k < s->nframes; k++) {
        int col = s->fr_bad[k] ? -1 : col_of(v, s, k);
        if (col < 0) { v->fr_img[k] = -1; continue; }
        int ctr = s->fr_ctr[k];
        int first = (ctr - col) & 0xFFFF;
        // The step from the frame before, taken round the 16-bit wrap.
        int step = ((ctr - prev_ctr + 0x8000) & 0xFFFF) - 0x8000;
        if (n == 0 || step <= 0 || first != cur_first) { n++; cur_first = first; }
        prev_ctr = ctr;
        v->fr_img[k] = n - 1;
    }
    v->n_img = n;
    if (v->img_pos >= v->n_img) v->img_pos = v->n_img ? v->n_img - 1 : 0;
}

// ---- image cleaning ---------------------------------------------------------
//
// The MPI subtracts a background of its own in the FPGA, and cleaning undoes
// that and puts a better one in its place.
//
// What the instrument does: every so often -- 256 frames, 16 images, by default
// -- it keeps the frame it takes at the 0 V setpoint as its no-ion-signal
// background, and takes those counts off every frame that follows until the
// next such estimate, landing the result on a fixed offset of about 2000 DN.
// So what arrives is raw - background + 2000, except on the frame it kept,
// which is sent as measured and so arrives carrying the whole background:
// about ten times what its neighbours read, and the bright vertical stripes
// across the whereogram.
//
// Step 1 undoes exactly that, frame by frame: add back the range's background
// frame and take off the 2000 DN offset, which leaves the raw counts. The
// stripes go, because the frame the instrument kept was already raw counts and
// now everything else is too. What is left is close to one level across the
// recording -- depressed where sunlight or an electron beam takes signal away
// and raised where rammed ions add it -- but it steps between one range of 256
// frames and the next: each range was corrected with an estimate of its own,
// and one that has drifted by the end of its range leaves that whole block of
// frames sitting off its neighbours.
//
// Step 2 detrends every frame across its own strip. A straight line is fitted
// by least squares through its first two and last two pixels -- 0, 1, 63 and
// 64 -- and comes off the strip pixel by pixel in floating point, with the 2000
// DN offset put back on. Those four pixels then average 2000 again, so no frame
// sits at a level of its own and the block shifts go with the levels they were
// riding on; a tilt across the strip goes with them.
//
// Step 3 subtracts a background again, but a local one that cannot go stale.
// The first frame of an image is the 0 V dwell read back, so by construction it
// holds no ion signal and is a measurement of the background alone. For each
// image we take the first frames of the clean_win images centred on it (5 by
// default, the window clipped where it runs off either end of the recording),
// combine them pixel by pixel, and subtract that from every frame of the image
// -- then put the same 2000 DN back on, so a cleaned count reads on the scale
// the frames arrived on rather than as a difference around zero.
//
// The result has the same form as what the instrument sends, raw - background
// + 2000, and differs only in the background being one measured a few images
// away rather than one that can be 255 frames stale.
//
// Only frames fit to be a background sample go into that window: every byte of
// them arrived, their own CCITT CRC-16 checks out, and no JSON marker was
// spliced into them. An image whose first frame fails
// any of that contributes nothing, and the estimate is normalised by what is
// left -- four samples over four, not four over five.
//
// Median or mean, by the e key. The median is the default and measures better
// on both recordings. Scoring each frame by how far its own level sits from the
// 2000 DN it should land on, the median leaves 24 and 21 DN across ordinary
// images where the mean leaves 59 and 34; on the one image per range whose
// first frame IS the estimate, and whose window therefore straddles a change of
// level, the median leaves 55 and 31 DN against the mean's 128 and 96. That is
// the median returning the level the middle image is on where the mean returns
// a blend of the two. The mean is kept because it is the better estimator when
// every value in the window really is the same quantity, and because being able
// to put the two side by side is how the above was measured.

// How much of the cleaning is being applied: nothing, or the pipeline stopped
// after any of its steps. b turns cleaning on and off, and shift-B picks which
// step to stop after, which is only a question worth asking while it is on.
// Seeing a step on its own is how you tell which of them did what -- step 1
// alone is the whole recording at its raw level, with the block shifts the
// ranges arrive on still standing, and step 2 is those shifts taken out.
// Adding a step later means one more name here and one more block in
// rebuild_clean; shift-B picks it up on its own.
enum { CLEAN_OFF, CLEAN_STEP1, CLEAN_STEP2, CLEAN_FULL, CLEAN_STAGES };

// Frames after a candidate whose level says what the instrument has been taking
// off them, and how far above that level a real background estimate stands.
#define CLEAN_REF_FRAMES  32
#define CLEAN_REF_RATIO   2
#define CLEAN_WIN_MAX     9

// The fixed offset the instrument's own background subtraction lands on, in DN.
// Step 1 takes it off to recover the raw counts, and steps 2 and 3 put it back
// so a cleaned frame reads on the same scale a raw one does: the same DN window
// serves both modes, and nothing has to go negative to say "less signal than
// the background". Measured at 1930 to 1950 DN on both recordings.
#define CLEAN_PEDESTAL    2000.0

static int cmp_int(const void *a, const void *b)
{
    int x = *(const int *) a, y = *(const int *) b;
    return (x > y) - (x < y);
}

// Median of n values, sorting the array it is handed. An even count takes the
// upper of the two middle values rather than averaging them: averaging would
// blend the two levels a window straddling a boundary holds, which is the one
// thing the median is here to avoid.
static int median_int(int *v, int n)
{
    qsort(v, (size_t) n, sizeof *v, cmp_int);
    return v[n / 2];
}

// The background estimate from the n samples in the window: their median, or
// their mean over however many there are. Either way the normalisation is the
// count that survived the fitness test, not the width of the window.
static double estimate_bg(double *v, int n, int use_mean)
{
    if (use_mean) {
        double sum = 0.0;
        for (int i = 0; i < n; i++) sum += v[i];
        return sum / (double) n;
    }
    qsort(v, (size_t) n, sizeof *v, cmp_double);
    return v[n / 2];
}

// A frame's overall level. The median of its pixels rather than their mean,
// because the last pixel of a frame reads tens of thousands where the other 64
// read a couple of thousand, and one value in 65 does not move a median.
static int frame_level(const experiment_t *s, int k)
{
    int p[MAX_NPIX];
    const uint8_t *f = frame_at(s, k);
    for (int j = 0; j < s->npix; j++) p[j] = be16(f, PIX_START + j * 2);
    return median_int(p, s->npix);
}

// Whether frame k is fit to stand as a background sample. Every byte of it has
// to have arrived -- a byte that never came down reads as zero, and zero is not
// a measurement of no signal -- its own CRC has to check out, and it must be
// readable whole to begin with. A frame that fails any of this is left out of
// the window rather than averaged in.
static int bg_sample_ok(const experiment_t *s, int k)
{
    if (s->fr_bad[k] || s->fr_gap[k]) return 0;
    return frame_crc_ok(s, k);
}

static void free_clean(view_t *v)
{
    free(v->clean_pix); v->clean_pix = NULL;
    free(v->clean_ok);  v->clean_ok  = NULL;
    free(v->key_fr);    v->key_fr    = NULL;
    v->n_key = 0; v->key_step = 0; v->n_pre_key = 0;
    v->clean_frames = 0; v->bg_samples = 0; v->bg_short = 0;
}

// Find the frames the instrument kept as background estimates. A candidate is a
// 0 V frame (column 0, the image's first) standing well above the level the
// frames after it sit at. That test alone also catches a frame that reads high
// for some other reason -- a corrupt body, a bright event -- so the cadence has
// the last word: the estimates run at a fixed interval, so take that interval
// to be the median spacing of the candidates and keep only the beat most of
// them share. Fills keys[] (room for nframes) and returns how many.
//
// A frame whose column cannot be told is a candidate too. Its column comes
// from the frame before it, and when that one failed its CRC the estimate was
// passed over and its whole range of 256 frames was put back with the range
// before's background instead: the 2026-11-14 recording lost the one at
// counter 450 that way, and the frames after it came out a few hundred DN off.
static int find_background_frames(view_t *v, const experiment_t *s,
                                  const int *lvl, int *keys)
{
    int nkey = 0;
    for (int k = 0; k < s->nframes; k++) {
        if (lvl[k] < 0 || col_of(v, s, k) > 0) continue;
        int ref[CLEAN_REF_FRAMES], nr = 0;
        for (int m = k + 1; m < s->nframes && nr < CLEAN_REF_FRAMES; m++)
            if (lvl[m] >= 0) ref[nr++] = lvl[m];
        if (nr == 0) continue;
        if (lvl[k] >= CLEAN_REF_RATIO * median_int(ref, nr)) keys[nkey++] = k;
    }
    if (nkey < 2) return nkey;

    int *d = (int *) malloc((size_t) (nkey - 1) * sizeof *d);
    if (d == NULL) return nkey;
    for (int i = 1; i < nkey; i++)
        d[i - 1] = (s->fr_ctr[keys[i]] - s->fr_ctr[keys[i - 1]]) & 0xFFFF;
    int step = median_int(d, nkey - 1);
    free(d);
    if (step < 2) return nkey;
    v->key_step = step;
    if (nkey < 3) return nkey;

    int phase = 0, most = 0;
    for (int i = 0; i < nkey; i++) {
        int ph = s->fr_ctr[keys[i]] % step, cnt = 0;
        for (int m = 0; m < nkey; m++)
            if (s->fr_ctr[keys[m]] % step == ph) cnt++;
        if (cnt > most) { most = cnt; phase = ph; }
    }
    int w = 0;
    for (int i = 0; i < nkey; i++)
        if (s->fr_ctr[keys[i]] % step == phase) keys[w++] = keys[i];
    return w;
}

// What step 1 does with the frames ahead of the first estimate, which have
// nothing to be added back and are still on the instrument's own scale rather
// than at raw counts: keep them as they are, since step 2 puts them on the
// same footing as everything else, a fit through a frame's own edges caring
// nothing for the scale it came in on; hide them, when step 1 is all there is,
// since beside corrected frames they would read as a tenfold depression that
// never happened; or put them back on raw counts by matching across the first
// estimate (bridge_pre_key), which the reference background needs. The
// bridging mode puts back ranges whose own estimate was lost the same way
// (bridge_lost_keys), and PRE_OWN, for measuring the reference itself, keeps
// only the frames undone with their own range's estimate.
enum { PRE_KEEP, PRE_HIDE, PRE_BRIDGE, PRE_OWN };

// Frames either side of a background estimate that the levels on the two
// sides of it are matched over: about a second, short enough that what the
// instrument sees has not changed, long enough to beat the 40 DN a pixel reads
// from frame to frame down to about 13.
#define CLEAN_MATCH_FRAMES  10

// Frames between the instrument's background estimates, where a recording has
// too few of them to measure it: the flight default.
#define CLEAN_KEY_STEP_DEFAULT  256

// Put the frames ahead of the first estimate back on raw counts. The
// instrument was taking a background off them too -- they arrive at its 2000 DN
// offset like any other -- but one it never sent. It can still be had from the
// frames either side of the first estimate it did send: the counts do not jump
// in the second across it, so the frames before it, with the unknown
// background added back, read what the frames after it read with the known one
// added back. That gives the unknown one pixel by pixel, as the estimate sent
// plus the difference between the two sets of frames. On 2026-11-14 this is
// the first 23 s of the recording, the only stretch of it facing ram.
// It reaches back one range, span frames by the counter: anything further back
// was taken off a background of its own -- the frames ahead of an instrument
// restart, whose counter sits far above the first estimate's -- and is hidden.
// The counter rather than the order in the file says which frames those are,
// since a few recordings carry frames a few counts out of order.
static void bridge_pre_key(const experiment_t *s, float *pix, unsigned char *ok,
                           const int *keys, int nkey, int span)
{
    int k1 = nkey > 0 ? keys[0] : s->nframes;
    int c1 = nkey > 0 ? s->fr_ctr[k1] : 0;
    double before[MAX_NPIX] = {0}, after[MAX_NPIX] = {0};
    int nb = 0, na = 0;
    if (nkey > 0) {
        for (int k = k1 - 1; k >= 0 && nb < CLEAN_MATCH_FRAMES; k--) {
            int back = (c1 - s->fr_ctr[k]) & 0xFFFF;
            if (s->fr_bad[k] || back == 0 || back > span) continue;
            for (int j = 0; j < s->npix; j++) before[j] += be16(frame_at(s, k), PIX_START + j * 2);
            nb++;
        }
        for (int k = k1 + 1; k < s->nframes && na < CLEAN_MATCH_FRAMES; k++) {
            int on = (s->fr_ctr[k] - c1) & 0xFFFF;
            if (s->fr_bad[k] || on == 0 || on >= span) continue;
            for (int j = 0; j < s->npix; j++) after[j] += be16(frame_at(s, k), PIX_START + j * 2);
            na++;
        }
    }
    for (int k = 0; k < k1 && k < s->nframes; k++) {
        if (!ok[k]) continue;
        int back = (c1 - s->fr_ctr[k]) & 0xFFFF;
        if (nb == 0 || na == 0 || back == 0 || back > span) { ok[k] = 0; continue; }
        float *p = pix + (long) k * s->npix;
        for (int j = 0; j < s->npix; j++)
            p[j] += (float) ((double) be16(frame_at(s, k1), PIX_START + j * 2)
                             + after[j] / na - before[j] / nb - CLEAN_PEDESTAL);
    }
}

// The ranges whose own background estimate never came down. Step 1 undoes such
// a frame with the last estimate before it, which is off from the one the
// instrument really took off it by that one frame's noise -- about 40 DN a
// pixel, the same on every frame of the range, a stripe pattern nothing after
// it can tell from the sky -- and by a level step where the lost estimate fell.
// 7% of 2026-10-22 and 20% of 2026-10-05 10:23 came out that way. The
// instrument takes an estimate every key_step frames, so where each lost one
// fell is known from the counter, and the background it took is the one
// before it plus the difference across that spot, as for the frames ahead of
// the first estimate (bridge_pre_key): a chain of them, if several in a row
// were lost. A frame at the very spot is the lost estimate itself if it came
// down at all and is hidden, as is a frame whose counter sits behind the
// range's estimate -- after an instrument restart, which takes the counter
// back to zero and starts a background of its own -- and anything past a spot
// with no frames on one side of it to match. The counter rather than the order
// in the file says which range a frame is in, since a few recordings carry
// frames a few counts out of order. With hide set the ranges
// are hidden instead of put back, which is what measuring the reference wants.
static void bridge_lost_keys(const view_t *v, const experiment_t *s, float *pix,
                             unsigned char *ok, const int *keys, int nkey, int hide)
{
    int step = v->key_step, np = s->npix;
    if (step < 2) return;
    for (int r = 0; r < nkey; r++) {
        int k0 = keys[r], k1 = r + 1 < nkey ? keys[r + 1] : s->nframes;
        int c0 = s->fr_ctr[k0];

        // The frames of the range: those whose counter is at or after its
        // estimate's. One behind it is after a restart, and is hidden.
        int maxm = 0;
        for (int k = k0 + 1; k < k1; k++) {
            int d = (s->fr_ctr[k] - c0) & 0xFFFF;
            if (d >= 0x8000) { ok[k] = 0; continue; }
            if (!s->fr_bad[k] && d / step > maxm) maxm = d / step;
        }
        if (maxm == 0) continue;

        // Each lost estimate in turn, as the last one plus the step across it.
        double corr[MAX_NPIX] = {0};
        int broken = hide;
        for (int m = 1; m <= maxm; m++) {
            double before[MAX_NPIX] = {0}, after[MAX_NPIX] = {0};
            int nb = 0, na = 0;
            for (int k = k1 - 1; k > k0 && nb < CLEAN_MATCH_FRAMES && !broken; k--) {
                int d = (s->fr_ctr[k] - c0) & 0xFFFF;
                if (s->fr_bad[k] || d / step != m - 1 || d % step == 0) continue;
                for (int j = 0; j < np; j++) before[j] += be16(frame_at(s, k), PIX_START + j * 2);
                nb++;
            }
            for (int k = k0 + 1; k < k1 && na < CLEAN_MATCH_FRAMES && !broken; k++) {
                int d = (s->fr_ctr[k] - c0) & 0xFFFF;
                if (s->fr_bad[k] || d / step != m || d % step == 0) continue;
                for (int j = 0; j < np; j++) after[j] += be16(frame_at(s, k), PIX_START + j * 2);
                na++;
            }
            if (nb == 0 || na == 0) broken = 1;
            for (int j = 0; j < np && !broken; j++) corr[j] += before[j] / nb - after[j] / na;
            for (int k = k0 + 1; k < k1; k++) {
                int d = (s->fr_ctr[k] - c0) & 0xFFFF;
                if (!ok[k] || d / step != m) continue;
                if (broken || d % step == 0) { ok[k] = 0; continue; }
                float *p = pix + (long) k * np;
                for (int j = 0; j < np; j++) p[j] += (float) corr[j];
            }
        }
    }
}

// Step 1, for experiment s seen through v (whose scan period col_of needs):
// undo the instrument's subtraction. Fills pix (nframes * npix) with raw
// counts and ok[] where there are some, and keys[] (room for nframes) with the
// background estimates, returning how many there are, or -1 if out of
// memory. The frames ahead of the first estimate are counted into v and dealt
// with as pre says.
static int undo_onboard(view_t *v, const experiment_t *s, float *pix,
                        unsigned char *ok, int *keys, int pre)
{
    int nf = s->nframes;
    int *lvl = (int *) malloc((size_t) nf * sizeof *lvl);
    if (lvl == NULL) return -1;
    for (int k = 0; k < nf; k++) lvl[k] = s->fr_bad[k] ? -1 : frame_level(s, k);
    int nkey = find_background_frames(v, s, lvl, keys);
    free(lvl);

    // A frame belongs to the last background frame at or before it in the
    // file, so a range whose own estimate never came down carries the one
    // before it instead of going uncorrected -- the background drifts only a
    // few hundred DN across a range, and step 3 takes off whatever is left of
    // it either way. The frame the instrument kept is already raw counts and is
    // left alone; every other frame gets its background back and the 2000 DN
    // offset taken off.
    int cur = -1, nx = 0;
    for (int k = 0; k < nf; k++) {
        if (nx < nkey && keys[nx] == k) { cur = k; nx++; }
        if (s->fr_bad[k]) continue;
        const uint8_t *src = frame_at(s, k);
        const uint8_t *bg = cur >= 0 ? frame_at(s, cur) : NULL;
        for (int j = 0; j < s->npix; j++) {
            double p = be16(src, PIX_START + j * 2);
            if (bg != NULL && cur != k)
                p += (double) be16(bg, PIX_START + j * 2) - CLEAN_PEDESTAL;
            pix[(long) k * s->npix + j] = (float) p;
        }
        ok[k] = 1;
        if (cur < 0) {
            v->n_pre_key++;
            if (pre == PRE_HIDE || pre == PRE_OWN) ok[k] = 0;
        }
    }
    if (pre == PRE_BRIDGE)
        bridge_pre_key(s, pix, ok, keys, nkey,
                       v->key_step > 0 ? v->key_step : CLEAN_KEY_STEP_DEFAULT);
    if (pre == PRE_BRIDGE || pre == PRE_OWN)
        bridge_lost_keys(v, s, pix, ok, keys, nkey, pre == PRE_OWN);
    return nkey;
}

// ---- the night reference background ------------------------------------------
//
// The inner dome does not sweep in flight -- its monitor reads the same at
// every setpoint -- so the MPI is a fixed-voltage analyser, and what it is good
// for is how the ions it does see change: where across the strip they land
// (their arrival direction along the slit, cross-track when the face is on
// ram) and how wide they spread. The instrument's own subtraction hides
// exactly that. Its background is a frame it takes every 256, ions and all,
// so every frame comes down as the change since that one, and a steady ion
// signal subtracts itself away. Steps 2 and 3 of the local cleaning do the same
// again in their own way.
//
// The reference background is measured where there can be no ions and no
// sunlight instead: on the night side, in the Earth's shadow, with the MPI face
// turned at least 80 degrees off ram -- the satellite flown backward on
// 2026-11-05 (yaw 180) and pitched -90, over through 180 and on to +90 on
// 2026-11-06. Those frames, after step 1, are the dark counts alone.
//
// What they show. The pattern across the strip -- the counts less the frame's
// own mean, which runs from about -2400 to +2300 DN pixel to pixel -- holds to
// within 2 to 11 DN over each 30 s of a recording, against 40 DN of noise on
// one pixel of one frame. It does drift, though, and with the aux temperature:
// 15 DN rms from the start of 2026-11-05 to its end as the temperature reading
// climbed from 2400 to 2850, and 72 DN rms between the two nights, which sat
// about 1400 counts apart (2300..2900 against 3880..4070). So the model is the
// average pattern plus a straight line in temperature, pixel by pixel, fitted
// by least squares over every reference frame. Every 30 s of both nights then
// sits within 3 to 13 DN of it, against 16 to 53 DN off a plain average of the
// two; fitted only on the warmer frames it still predicts the colder third of
// 2026-11-05 to 8 to 24 DN.
//
// The level of the whole strip is another matter. It jumps by up to 600 DN at
// every background estimate the instrument takes, the same at every pixel,
// while the instrument's own output does not jump at all -- an offset of the
// instrument's, nothing on the sky. So each range of 256 frames is matched to
// the one before it across the estimate between them (CLEAN_MATCH_FRAMES
// either side), and the recording as a whole is set so that its median
// frame's first and last REF_EDGE_PX pixels sit on the 2000 DN pedestal, those
// being the pixels the ions reach least in every recording so far. Between
// the jumps the level drifts down by about the same amount a frame on both
// nights -- 0.045 and 0.044 DN at the edges, 0.040 over the whole strip as
// fitted -- counted from when the instrument last started (the frame
// counter), and not with the temperature, which climbed three times faster on
// 2026-11-05: about 130 DN over that recording. That slope is part of the
// model, fitted over the dark frames once the pattern is off them.
//
// All of that is for the integration period of 1000 the MPI has been run at
// since 2026-10-21. Every recording before that, and those of 2026-10-22, -29
// and -30, ran at 260, and each period has a reference of its own. The dark
// pattern barely depends on the period -- every night recording at 260 matches
// the 1000 reference's pattern with a gain of 0.98 to 1.00, so it is an offset
// the CCD carries, not dark current growing with the exposure -- but what is
// left is 16 to 29 DN pixel to pixel and 8 to 16 DN of a gentle ramp across the
// strip, the same in every one of them, and worth taking out. The strict rule
// finds only one recording at 260, 2026-10-22, flown with roll 90 so the face
// sat 81 to 89 degrees off ram once in shadow; its frames cover temperatures
// 2080 to 2840 and predict the other nights, which ran as cold as 660, to only
// 8 to 92 DN. So the 260 reference takes every frame at 260 in the Earth's
// shadow, whatever the attitude, from the twelve night recordings there are.
// That brings ram-facing frames in, and the case for it is that none of them
// shows ions: each night's pattern is off the 1000 reference by the same small
// ramp and no more (8 to 16 DN broad), where the ions on 2026-11-14 stand 135
// DN broad above it, with the analyser stuck near -15 V needing a strong flow
// to let any through. And it predicts each night left out of the fit to 5 to
// 16 DN, as good as the 1000 reference does its own.
//
// A reference is measured only on frames undone with their own range's
// estimate (PRE_OWN). Two of the 260 nights lost some of theirs -- 7% of
// 2026-10-22 and 20% of 2026-10-05 10:23 -- and step 1 had undone those ranges
// with the estimate before, which drew 30 to 43 DN of stripes into them and
// put the 260 reference 67 DN off its own worst 30 s; without them it is 24.
// When cleaning, those ranges are put back instead (bridge_lost_keys).
//
// A reference belongs to its pixel range (48..112 for both) and integration
// period: a frame of any other is not cleaned. Nor is a frame from before the
// instrument last restarted ahead of its first estimate. The temperature
// reading is signed and is not a plain thermometer -- it jumps at an
// instrument restart, up 550 counts on 2026-11-06 and down 1400 on 2026-10-28,
// and the coldest recordings read below zero -- so a frame whose reading falls
// outside its reference's range is being cleaned on an extrapolation, and the
// aux panel says so.

#define REF_MIN_RAM_DEG  80.0     // the MPI face turned at least this far off ram
#define REF_ATT_AGE_S    10.0     // the attitude record nearest a frame, at most this far
#define REF_GROUP_MS     30000.0  // stretch the stability check averages over
#define REF_GROUP_MIN    50       // frames a stretch needs to count
#define REF_MAX_GROUPS   128
#define REF_EDGE_PX      10       // pixels at each end the recording's level is set on

// The recordings the references are measured on: by start time, the
// integration period whose frames are taken from it, and whether those are
// taken whatever the attitude (in the Earth's shadow either way).
typedef struct {
    const char *utc;
    int         intper;
    int         any_attitude;
} refsrc_t;
static const refsrc_t g_ref_recordings[] = {
    // 1000: the face at least REF_MIN_RAM_DEG off ram
    { "2026-11-05 19:57:00", 1000, 0 },   // yaw turned to 180 within the first 100 s
    { "2026-11-06 18:01:30", 1000, 0 },   // pitched -90, over through 180 to +90
    // 260: every frame in shadow (see above)
    { "2026-08-09 06:33:10", 260, 1 },
    { "2026-09-17 07:11:59", 260, 1 },
    { "2026-09-17 07:13:03", 260, 1 },
    { "2026-09-17 07:14:08", 260, 1 },
    { "2026-10-05 10:23:34", 260, 1 },
    { "2026-10-05 11:58:10", 260, 1 },
    { "2026-10-05 13:33:27", 260, 1 },
    { "2026-10-16 19:08:41", 260, 1 },
    { "2026-10-18 10:33:57", 260, 1 },
    { "2026-10-20 19:21:00", 260, 1 },
    { "2026-10-22 16:55:00", 260, 1 },
    { "2026-10-29 17:59:00", 260, 1 },
};
#define N_REF_RECORDINGS ((int) (sizeof g_ref_recordings / sizeof g_ref_recordings[0]))

// The reference for a frame's pixel range and integration period, or NULL if
// there is none.
static const refbg_t *ref_model_for(const refset_t *rs, const experiment_t *s,
                                    const uint8_t *f)
{
    for (int i = 0; rs != NULL && i < rs->n; i++) {
        const refbg_t *m = &rs->m[i];
        if (m->nframes > 0 && m->npix == s->npix && m->first_px == f[16]
            && m->intper == be16(f, 18)) return m;
    }
    return NULL;
}

// How far the MPI face (+X body) was turned from ram, degrees. Under the 2-1-3
// sequence (attitude.h) the body X axis has the orbit-frame X component
// cos p cos y + sin r sin p sin y, and the orbit frame's X is very nearly the
// direction of flight.
static double face_from_ram_deg(const globe_attitude_t *a)
{
    const double d2r = M_PI / 180.0;
    const double r = a->roll_deg * d2r, p = a->pitch_deg * d2r, y = a->yaw_deg * d2r;
    double c = cos(p) * cos(y) + sin(r) * sin(p) * sin(y);
    if (c > 1.0) c = 1.0;
    if (c < -1.0) c = -1.0;
    return acos(c) * 180.0 / M_PI;
}

// Whether a satellite over (lat, lon) at alt_km is in the Earth's shadow, the
// Sun being over (sun_lat, sun_lon): inside the cylinder the Earth casts,
// penumbra ignored.
static int in_earth_shadow(double lat, double lon, double alt_km,
                           double sun_lat, double sun_lon)
{
    double la = lat * M_PI / 180.0, lo = lon * M_PI / 180.0;
    double sa = sun_lat * M_PI / 180.0, so = sun_lon * M_PI / 180.0;
    double r = GLOBE_EARTH_KM + alt_km;
    double p[3] = { r * cos(la) * cos(lo), r * cos(la) * sin(lo), r * sin(la) };
    double u[3] = { cos(sa) * cos(so), cos(sa) * sin(so), sin(sa) };
    double d = p[0] * u[0] + p[1] * u[1] + p[2] * u[2];
    if (d >= 0.0) return 0;
    return r * r - d * d < GLOBE_EARTH_KM * GLOBE_EARTH_KM;
}

// The reference step: take its reference off every frame of step 1's raw
// counts, match each range's level to the one before it, and set the
// recording's level on its edge pixels (see the section comment above). A
// frame with no reference for its pixel range and integration period loses its
// ok. Returns 0 if nothing is left.
static int subtract_reference(const refset_t *rs, const experiment_t *s, float *pix,
                              unsigned char *ok, const int *keys, int nkey)
{
    if (rs == NULL || rs->n == 0 || nkey == 0) return 0;
    int nf = s->nframes, np = s->npix;
    double *cm = (double *) malloc((size_t) nf * sizeof *cm);
    double *off = (double *) calloc((size_t) nkey + 1, sizeof *off);
    double *edge = (double *) malloc((size_t) nf * sizeof *edge);
    int *rng = (int *) malloc((size_t) nf * sizeof *rng);
    if (cm == NULL || off == NULL || edge == NULL || rng == NULL) {
        free(cm); free(off); free(edge); free(rng);
        return 0;
    }

    // Each frame's reference off, at its own temperature and frame count; and
    // the range each frame is in, 0 being ahead of the first estimate.
    int n_ok = 0;
    for (int k = 0, r = 0; k < nf; k++) {
        while (r < nkey && keys[r] <= k) r++;
        rng[k] = r;
        if (!ok[k]) continue;
        const uint8_t *f = frame_at(s, k);
        const refbg_t *m = ref_model_for(rs, s, f);
        if (m == NULL) { ok[k] = 0; continue; }
        double dt = (double) frame_temp(f) - m->t0, mean = 0.0;
        double drift = m->level_per_frame * s->fr_ctr[k];
        float *p = pix + (long) k * np;
        for (int j = 0; j < np; j++) {
            p[j] = (float) ((double) p[j] - m->a[j] - m->b[j] * dt - drift);
            mean += p[j];
        }
        cm[k] = mean / np;
        n_ok++;
    }

    // Each range's level matched to the one before it across the estimate
    // between them.
    for (int r = 1; r <= nkey && n_ok > 0; r++) {
        int kk = keys[r - 1], nb = 0, na = 0;
        double mb = 0.0, ma = 0.0;
        for (int k = kk - 1; k >= 0 && rng[k] == r - 1 && nb < CLEAN_MATCH_FRAMES; k--)
            if (ok[k]) { mb += cm[k]; nb++; }
        for (int k = kk + 1; k < nf && rng[k] == r && na < CLEAN_MATCH_FRAMES; k++)
            if (ok[k]) { ma += cm[k]; na++; }
        off[r] = off[r - 1] + (nb > 0 && na > 0 ? ma / na - mb / nb : 0.0);
    }

    // The recording's level: its median frame's edge pixels on the pedestal.
    int ne = 0;
    for (int k = 0; k < nf; k++) {
        if (!ok[k]) continue;
        const float *p = pix + (long) k * np;
        double e = 0.0;
        for (int j = 0; j < REF_EDGE_PX; j++) e += p[j] + p[np - 1 - j];
        edge[ne++] = e / (2 * REF_EDGE_PX) - off[rng[k]];
    }
    double anchor = 0.0;
    if (ne > 0) {
        qsort(edge, (size_t) ne, sizeof *edge, cmp_double);
        anchor = edge[ne / 2];
    }
    for (int k = 0; k < nf; k++) {
        if (!ok[k]) continue;
        float *p = pix + (long) k * np;
        for (int j = 0; j < np; j++)
            p[j] = (float) ((double) p[j] - off[rng[k]] - anchor + CLEAN_PEDESTAL);
    }
    free(cm); free(off); free(edge); free(rng);
    return n_ok > 0;
}

// Why the night reference cannot clean experiment s, for the status line:
// its recordings are not loaded, it has no reference for this recording's
// integration period or pixel range (named, against what it does have), or,
// when there is a reference for the frames, that the instrument's own
// background frames -- which step 1 needs -- were not found.
static void reference_refusal(const refset_t *rs, const experiment_t *s,
                              char *out, size_t n)
{
    if (rs == NULL || rs->n == 0) {
        snprintf(out, n, "no night reference: its recordings are not loaded");
        return;
    }
    int ip = -1, fp = -1;
    for (int k = 0; k < s->nframes; k++) {
        if (s->fr_bad[k]) continue;
        const uint8_t *f = frame_at(s, k);
        if (ref_model_for(rs, s, f) != NULL) {
            snprintf(out, n, "nothing to clean: the instrument's own background "
                             "frames were not found in this experiment");
            return;
        }
        ip = be16(f, 18); fp = f[16];
    }
    char have[64] = "";
    int ip_known = 0;
    for (int i = 0; i < rs->n; i++) {
        if (rs->m[i].nframes == 0) continue;
        if (rs->m[i].intper == ip) ip_known = 1;
        size_t l = strlen(have);
        snprintf(have + l, sizeof have - l, "%s%d", l ? " and " : "", rs->m[i].intper);
    }
    if (ip < 0)
        snprintf(out, n, "nothing to clean: no frame of this experiment passed its CRC");
    else if (!ip_known)
        snprintf(out, n, "this recording's integration period is %d; the night "
                         "reference has backgrounds for %s only", ip, have);
    else
        snprintf(out, n, "this recording's pixels are %d..%d; the night reference "
                         "has none for that range", fp, fp + s->npix - 1);
}

// One reference recording as build_reference works through it: its step 1
// counts, and which of its frames are dark ones (the model's index + 1).
typedef struct {
    const experiment_t *s;
    float         *pix;
    unsigned char *ok;
    unsigned char *dark;
    int           *keys;
    int            nkey;
} refrec_t;

// Measure the night reference backgrounds from whichever reference recordings
// are loaded, one for each pixel range and integration period they hold.
// Needs the attitudes (beacon_attitude_load) and the element sets
// (globe_load_tles) in already. Leaves rs->n 0 if there is nothing to fit,
// which is the case with --file.
static void build_reference(refset_t *rs, const experiment_t *exps, int nexp)
{
    memset(rs, 0, sizeof *rs);
    typedef struct { int n; double st; double sp[MAX_NPIX]; } refgrp_t;
    typedef struct {
        double n, st, stt, sp[MAX_NPIX], stp[MAX_NPIX];
        int    base;
    } refacc_t;
    refacc_t *acc = (refacc_t *) calloc(REF_MAX_MODELS, sizeof *acc);
    refgrp_t *grp = (refgrp_t *) calloc((size_t) REF_MAX_MODELS * REF_MAX_GROUPS, sizeof *grp);
    refrec_t rec[N_REF_RECORDINGS];
    memset(rec, 0, sizeof rec);
    if (acc == NULL || grp == NULL) { free(acc); free(grp); return; }

    // The pattern: every dark frame, less its own mean, against temperature.
    for (int r = 0; r < N_REF_RECORDINGS; r++) {
        const refsrc_t *src = &g_ref_recordings[r];
        const experiment_t *s = NULL;
        for (int e = 0; e < nexp; e++)
            if (strcmp(exps[e].utc, src->utc) == 0) s = &exps[e];
        if (s == NULL || s->nframes == 0) continue;
        globe_t g;
        memset(&g, 0, sizeof g);
        g.zoom = 1.0;
        globe_set_track(&g, s->utc, s->t_start_ms, s->t_end_ms);
        if (!g.have_tle) continue;   // no orbit, so no telling it was in shadow

        int nf = s->nframes;
        refrec_t *rc = &rec[r];
        rc->s = s;
        rc->pix = (float *) malloc((size_t) nf * s->npix * sizeof *rc->pix);
        rc->ok = (unsigned char *) calloc((size_t) nf, 1);
        rc->dark = (unsigned char *) calloc((size_t) nf, 1);
        rc->keys = (int *) malloc((size_t) nf * sizeof *rc->keys);
        view_t tv = {0};
        apply_scan(&tv, s);
        rc->nkey = (rc->pix && rc->ok && rc->dark && rc->keys)
                 ? undo_onboard(&tv, s, rc->pix, rc->ok, rc->keys, PRE_OWN) : -1;
        int used[REF_MAX_MODELS] = {0}, last_bin[REF_MAX_MODELS];
        for (int i = 0; i < REF_MAX_MODELS; i++) last_bin[i] = -1;
        for (int k = 0, nx = 0; k < nf && rc->nkey > 0; k++) {
            while (nx < rc->nkey && rc->keys[nx] < k) nx++;
            if (!rc->ok[k] || (nx < rc->nkey && rc->keys[nx] == k) || !bg_sample_ok(s, k))
                continue;
            const uint8_t *f = frame_at(s, k);
            if (be16(f, 18) != src->intper) continue;
            if (!src->any_attitude) {
                globe_attitude_t att = {0};
                if (!beacon_attitude_nearest(s->fr_ts[k], REF_ATT_AGE_S, &att)
                    || face_from_ram_deg(&att) < REF_MIN_RAM_DEG) continue;
            }
            double lat, lon, alt;
            if (!globe_subpoint(&g, s->fr_ts[k], &lat, &lon, &alt)
                || !in_earth_shadow(lat, lon, alt, g.sun_lat, g.sun_lon)) continue;

            // The reference this frame belongs to, started if it is the first.
            int mi = -1;
            for (int i = 0; i < rs->n; i++)
                if (rs->m[i].npix == s->npix && rs->m[i].first_px == f[16]
                    && rs->m[i].intper == src->intper) mi = i;
            if (mi < 0) {
                if (rs->n == REF_MAX_MODELS) continue;
                mi = rs->n++;
                rs->m[mi].npix = s->npix;
                rs->m[mi].first_px = f[16];
                rs->m[mi].intper = src->intper;
                rs->m[mi].any_attitude = src->any_attitude;
            }
            refbg_t *m = &rs->m[mi];
            refacc_t *ac = &acc[mi];

            const float *p = rc->pix + (long) k * s->npix;
            double t = frame_temp(f), mean = 0.0;
            for (int j = 0; j < s->npix; j++) mean += p[j];
            mean /= s->npix;
            int bin = (int) ((s->fr_ts[k] - s->t_start_ms) / REF_GROUP_MS);
            if (bin < 0) bin = 0;
            refgrp_t *gp = ac->base + bin < REF_MAX_GROUPS
                         ? &grp[mi * REF_MAX_GROUPS + ac->base + bin] : NULL;
            ac->n += 1.0; ac->st += t; ac->stt += t * t;
            for (int j = 0; j < s->npix; j++) {
                ac->sp[j] += p[j] - mean;
                ac->stp[j] += t * (p[j] - mean);
                if (gp != NULL) gp->sp[j] += p[j] - mean;
            }
            if (gp != NULL) { gp->n++; gp->st += t; }
            if (ac->n == 1.0 || t < m->tmin) m->tmin = t;
            if (ac->n == 1.0 || t > m->tmax) m->tmax = t;
            if (bin > last_bin[mi]) last_bin[mi] = bin;
            rc->dark[k] = (unsigned char) (mi + 1);
            used[mi]++;
        }
        for (int i = 0; i < rs->n; i++)
            if (used[i] > 0) { rs->m[i].nrec++; acc[i].base += last_bin[i] + 1; }
    }

    for (int i = 0; i < rs->n; i++) {
        refbg_t *m = &rs->m[i];
        refacc_t *ac = &acc[i];
        if (ac->n < 2.0) continue;
        m->nframes = (int) ac->n;
        m->t0 = ac->st / ac->n;
        double vt = ac->stt / ac->n - m->t0 * m->t0;
        for (int j = 0; j < m->npix; j++) {
            m->a[j] = ac->sp[j] / ac->n;
            m->b[j] = vt > 0.0 ? (ac->stp[j] / ac->n - m->t0 * m->a[j]) / vt : 0.0;
        }
        // The check that the background holds still: every 30 s of every
        // recording it was measured on, the mean pattern against the model.
        for (int gi = 0; gi < REF_MAX_GROUPS; gi++) {
            const refgrp_t *gr = &grp[i * REF_MAX_GROUPS + gi];
            if (gr->n < REF_GROUP_MIN) continue;
            double tm = gr->st / gr->n, ss = 0.0;
            for (int j = 0; j < m->npix; j++) {
                double d = gr->sp[j] / gr->n - m->a[j] - m->b[j] * (tm - m->t0);
                ss += d * d;
            }
            double rms = sqrt(ss / m->npix);
            if (rms > m->worst_rms) m->worst_rms = rms;
        }
    }

    // The level: each recording cleaned with the patterns alone, and the slope
    // of its dark frames' mean against the frame counter, pooled over the
    // recordings of each reference, each about its own mean (a recording's
    // level as a whole is set on its edges, so only the slope carries over).
    double sxy[REF_MAX_MODELS] = {0}, sxx[REF_MAX_MODELS] = {0};
    for (int r = 0; r < N_REF_RECORDINGS; r++) {
        refrec_t *rc = &rec[r];
        if (rc->s == NULL || rc->nkey <= 0
            || !subtract_reference(rs, rc->s, rc->pix, rc->ok, rc->keys, rc->nkey))
            continue;
        const experiment_t *s = rc->s;
        double sc[REF_MAX_MODELS] = {0}, sl[REF_MAX_MODELS] = {0}, nn[REF_MAX_MODELS] = {0};
        for (int pass = 0; pass < 2; pass++)
            for (int k = 0; k < s->nframes; k++) {
                int mi = rc->dark[k] - 1;
                if (!rc->ok[k] || mi < 0) continue;
                const float *p = rc->pix + (long) k * s->npix;
                double mean = 0.0;
                for (int j = 0; j < s->npix; j++) mean += p[j];
                mean /= s->npix;
                if (pass == 0) { sc[mi] += s->fr_ctr[k]; sl[mi] += mean; nn[mi] += 1.0; continue; }
                double dc = s->fr_ctr[k] - sc[mi] / nn[mi];
                sxy[mi] += dc * (mean - sl[mi] / nn[mi]);
                sxx[mi] += dc * dc;
            }
    }
    for (int i = 0; i < rs->n; i++)
        rs->m[i].level_per_frame = sxx[i] > 0.0 ? sxy[i] / sxx[i] : 0.0;

    for (int r = 0; r < N_REF_RECORDINGS; r++) {
        free(rec[r].pix); free(rec[r].ok); free(rec[r].dark); free(rec[r].keys);
    }
    free(acc); free(grp);
}

// Build the cleaned pixels for the selected experiment. Returns 0 if there is
// nothing to show, in which case the buffers are left free.
static int rebuild_clean(view_t *v, const experiment_t *s)
{
    free_clean(v);
    if (s == NULL || s->nframes == 0 || v->fr_img == NULL || v->n_img == 0) return 0;

    int nf = s->nframes;
    float *pix = (float *) malloc((size_t) nf * s->npix * sizeof *pix);
    unsigned char *ok = (unsigned char *) calloc((size_t) nf, 1);
    int *keys = (int *) malloc((size_t) nf * sizeof *keys);
    if (pix == NULL || ok == NULL || keys == NULL) {
        free(pix); free(ok); free(keys);
        return 0;
    }

    // Step 1: undo the instrument's subtraction.
    int pre = v->clean_ref ? PRE_BRIDGE
            : v->clean_stage == CLEAN_STEP1 ? PRE_HIDE : PRE_KEEP;
    int nkey = undo_onboard(v, s, pix, ok, keys, pre);
    if (nkey < 0) {
        free(pix); free(ok); free(keys);
        return 0;
    }

    // The reference background in place of steps 2 and 3, when that is the
    // cleaning asked for.
    if (v->clean_ref && v->clean_stage >= CLEAN_STEP2
        && !subtract_reference(v->ref, s, pix, ok, keys, nkey)) {
        free(pix); free(ok); free(keys);
        return 0;
    }

    // Step 2: detrend every frame across its own strip. A straight line is
    // fitted by least squares through the first two and last two pixels -- 0,
    // 1, 63 and 64 -- and that line, evaluated at each pixel in turn, comes off
    // the whole strip in floating point, with the 2000 DN offset put back on.
    // A least-squares fit with an intercept leaves its four residuals summing
    // to zero, so those four pixels average exactly 2000 again, and a frame
    // arriving with a tilt across the strip as well as a level of its own loses
    // both rather than only the level.
    // This is what takes the 256-frame block shifts out: a range whose estimate
    // has gone stale by the end of it, and the frames ahead of the first
    // estimate that never had one, come in a few hundred DN off the ranges
    // either side of them, which the whereogram shows as blocks that begin and
    // end where the estimates do.
    if (!v->clean_ref && v->clean_stage >= CLEAN_STEP2 && s->npix >= 4) {
        const int ex[4] = { 0, 1, s->npix - 2, s->npix - 1 };
        for (int k = 0; k < nf; k++) {
            if (!ok[k]) continue;
            float *p = pix + (long) k * s->npix;
            double sx = 0.0, sy = 0.0;
            for (int i = 0; i < 4; i++) { sx += ex[i]; sy += (double) p[ex[i]]; }
            double mx = sx / 4.0, my = sy / 4.0;
            double num = 0.0, den = 0.0;
            for (int i = 0; i < 4; i++) {
                double dx = (double) ex[i] - mx;
                num += dx * ((double) p[ex[i]] - my);
                den += dx * dx;
            }
            double slope = num / den;
            for (int j = 0; j < s->npix; j++) {
                double fit = my + slope * ((double) j - mx);
                p[j] = (float) ((double) p[j] - fit + CLEAN_PEDESTAL);
            }
        }
    }

    // Stop here if that is all the stage asks for: step 1 on its own is the
    // recording at its raw level, which is what says whether the instrument's
    // own subtraction was all that stood between it and being flat, and step 2
    // on top of it says whether the block shifts have gone with it.
    // The reference background is finished by this point too.
    if (v->clean_stage < CLEAN_FULL || v->clean_ref) {
        for (int k = 0; k < nf; k++) if (ok[k]) v->clean_frames++;
        v->clean_pix = pix; v->clean_ok = ok;
        v->key_fr = keys; v->n_key = nkey;
        if (v->clean_frames == 0) { free_clean(v); return 0; }
        return 1;
    }

    // The first frame of each image, where it is fit to be a background sample:
    // the 0 V dwell read back, which is the background measured with no ion
    // signal on it.
    int *first = (int *) malloc((size_t) v->n_img * sizeof *first);
    double *bgest = (double *) malloc((size_t) v->n_img * s->npix * sizeof *bgest);
    unsigned char *have = (unsigned char *) calloc((size_t) v->n_img, 1);
    if (first == NULL || bgest == NULL || have == NULL) {
        free(first); free(bgest); free(have); free(pix); free(ok); free(keys);
        return 0;
    }
    for (int i = 0; i < v->n_img; i++) first[i] = -1;
    for (int k = 0; k < nf; k++) {
        int im = v->fr_img[k];
        if (im < 0 || im >= v->n_img || !ok[k] || first[im] >= 0) continue;
        if (col_of(v, s, k) == 0 && bg_sample_ok(s, k)) first[im] = k;
    }
    for (int i = 0; i < v->n_img; i++) if (first[i] >= 0) v->bg_samples++;

    // Step 3: the sliding background, one estimate per image.
    int h = (v->clean_win - 1) / 2;
    for (int i = 0; i < v->n_img; i++) {
        int a = i - h < 0 ? 0 : i - h;
        int b = i + h > v->n_img - 1 ? v->n_img - 1 : i + h;
        int src[CLEAN_WIN_MAX], ns = 0, width = 0;
        for (int m = a; m <= b && ns < CLEAN_WIN_MAX; m++) {
            width++;
            if (first[m] >= 0) src[ns++] = first[m];
        }
        have[i] = ns > 0;
        if (ns < width) v->bg_short++;
        double win[CLEAN_WIN_MAX];
        for (int j = 0; j < s->npix; j++) {
            for (int q = 0; q < ns; q++) win[q] = pix[(long) src[q] * s->npix + j];
            bgest[(long) i * s->npix + j] = ns > 0 ? estimate_bg(win, ns, v->clean_mean) : 0.0;
        }
    }
    free(first);

    // Take it off, and put the instrument's own offset back on. A frame the
    // image list left out is cleaned too, on the background of the image it
    // sits in: what it lacks is a column -- the frame before it is missing, or
    // its voltage is off the grid -- which says nothing about its pixels, and
    // leaving it out would open a hole in the whereogram that no gap in the
    // data accounts for.
    int last = -1;
    for (int k = 0; k < nf; k++) {
        if (!ok[k]) continue;
        int im = v->fr_img[k];
        if (im >= 0 && im < v->n_img) last = im;
        int use = im;
        if (use < 0 || use >= v->n_img) use = last < 0 ? 0 : last;
        if (!have[use]) { ok[k] = 0; continue; }
        for (int j = 0; j < s->npix; j++) {
            double p = (double) pix[(long) k * s->npix + j]
                     - bgest[(long) use * s->npix + j] + CLEAN_PEDESTAL;
            pix[(long) k * s->npix + j] = (float) p;
        }
        v->clean_frames++;
    }
    free(bgest); free(have);

    v->clean_pix = pix; v->clean_ok = ok;
    v->key_fr = keys; v->n_key = nkey;
    if (v->clean_frames == 0) { free_clean(v); return 0; }
    return 1;
}

// What the viewer shows for pixel j of frame k: the counts as they came down,
// or the cleaned value when cleaning is on. Only call it for a frame
// frame_shown() has passed -- that is what says there is a cleaned value here.
static double pix_val(const view_t *v, const experiment_t *s, int k, int j)
{
    if (v->clean_stage != CLEAN_OFF) return v->clean_pix[(long) k * s->npix + j];
    return be16(frame_at(s, k), PIX_START + j * 2);
}

// Whether frame k has anything to show in the current mode. Cleaning needs a
// background for the image the frame sits in; without one there is no cleaned
// frame, and drawing the raw one beside cleaned neighbours would read as a
// measurement of something it is not.
static int frame_shown(const view_t *v, const experiment_t *s, int k)
{
    (void) s;
    if (v->clean_stage == CLEAN_OFF) return 1;
    return v->clean_pix != NULL && v->clean_ok[k];
}

// The DN window both auto scales use, sorting the n values handed in: their
// 1st to 99th percentile. The plain minimum and maximum let one pixel set the
// window for every other: across the images of the 2026-10-20 19:21 recording
// they put the top anywhere from 2124 to 23421 DN, and over the whole of it
// they ran 0 .. 65391, which paints every frame one colour. The percentiles
// step past the few extreme pixels to the range the readings occupy -- about
// 1740 .. 2420 on that recording cleaned, where the bulk sits at 2000.
static void auto_window(double *val, long n, int *lo, int *hi)
{
    double mn = 0, mx = 1;
    if (n > 0) {
        qsort(val, (size_t) n, sizeof *val, cmp_double);
        mn = val[(n - 1) / 100];
        mx = val[(n - 1) * 99 / 100];
    }
    *lo = (int) floor(mn);
    *hi = (int) ceil(mx);
    if (*hi <= *lo) *hi = *lo + 1;
}

// Per-experiment DN window (for auto-experiment scaling), over the frames that
// are drawn: a frame that fails its own CRC is in neither the image nor the
// whereogram, so it has no say in their colours. Its missing bytes read as
// zeros and its corrupt ones as anything, which is where the 0 .. 65391 came
// from.
static void compute_session_extent(view_t *v, const experiment_t *s)
{
    double *val = (double *) malloc((size_t) s->nframes * s->npix * sizeof *val);
    long n = 0;
    if (val != NULL)
        for (int k = 0; k < s->nframes; k++) {
            if (s->fr_bad[k] || !frame_shown(v, s, k)) continue;
            for (int j = 0; j < s->npix; j++) val[n++] = pix_val(v, s, k, j);
        }
    auto_window(val, n, &v->sess_min, &v->sess_max);
    free(val);
}

// Move to a cleaning stage and rebuild what it needs. The manual DN window
// carries across every stage that ends on the pedestal, since a cleaned count
// is put back on the level a raw one arrives at (see CLEAN_PEDESTAL); step 1 on
// its own sits at the raw counts, about ten times higher, so the auto scales are
// the ones to be in there. Returns 0 if the experiment has nothing to clean,
// having dropped back to showing it as it came down.
static int set_clean(view_t *v, const experiment_t *s, int stage)
{
    v->clean_stage = stage;
    if (stage != CLEAN_OFF && !rebuild_clean(v, s)) {
        v->clean_stage = CLEAN_OFF;
        free_clean(v);
        compute_session_extent(v, s);
        return 0;
    }
    if (stage == CLEAN_OFF) free_clean(v);
    compute_session_extent(v, s);
    return 1;
}

// Switch to a different experiment and refresh everything derived from it.
// Cleaning is rebuilt against the new experiment, and dropped if that one has
// no background estimates to work from.
static void select_experiment(view_t *v, const experiment_t *s)
{
    v->img_pos = 0;
    v->playing = 0;
    v->cur_col = v->fine ? 0 : -1;
    apply_scan(v, s);
    rebuild_image_list(v, s);
    if (v->clean_stage == CLEAN_OFF) compute_session_extent(v, s);
    else set_clean(v, s, v->clean_stage);
}

// One frame on (dir +1) or back (-1): the next column of the image, and past
// its last column the first of the next image. It steps through columns, not
// only the frames that came down, so playing a frame at a time keeps the
// recording's own pace and a missing frame is passed over in its turn. The
// first step from a whole image picks out its first column (or its last,
// stepping back) rather than moving. wrap goes from the last frame of the
// recording back to the first, for playback; stepping by hand stops there.
static void step_frame(view_t *v, int dir, int wrap)
{
    if (v->n_img == 0) return;
    if (v->cur_col < 0) { v->cur_col = dir > 0 ? 0 : v->ncols - 1; return; }
    int c = v->cur_col + dir;
    if (c >= v->ncols) {
        if (v->img_pos < v->n_img - 1) { v->img_pos++; c = 0; }
        else if (wrap)                 { v->img_pos = 0; c = 0; }
        else c = v->ncols - 1;
    } else if (c < 0) {
        if (v->img_pos > 0) { v->img_pos--; c = v->ncols - 1; }
        else c = 0;
    }
    v->cur_col = c;
}

// ---- TTF font (pattern from decode_inspector.c / ~/src/ved) ----------------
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
    fprintf(stderr, "mpi_viewer: TTF font not found; using raylib default\n");
    return 0;
}

// The viewer's own text is drawn from a font made at the size it is drawn
// at, times the display's pixel scale (2 on a Retina screen), so each glyph
// lands on whole screen pixels just as the font's outlines were smoothed into
// them. The one 48-pixel font shrunk to every size, 11 to 20, came out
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

// Called once a frame, before anything is drawn: a font made for one scale
// must not be thrown away part-way through a frame that has drawn with it.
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

// Width of a string as draw_text would render it, for right-justifying.
static int text_width(const char *s, int size)
{
    if (g_ui_font_loaded)
        return (int) MeasureTextEx(*font_for(size), s, (float) size, g_ui_font_spacing).x;
    return MeasureText(s, size);
}

// The favourite mark: a five-pointed star centred on (cx, cy), r the radius
// of its points -- the same one frontiersat_camera_viewer's list carries. Each
// of the ten slices is drawn in both windings, since raylib drops a triangle
// whose corners come in the order it culls.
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
    const float delay = 0.30f, rate = 0.03f;   // 0.3 s before autorepeat, then ~33/s
    if (IsKeyPressed(key)) { *cooldown = delay; return 1; }
    if (!IsKeyDown(key)) return 0;
    *cooldown -= GetFrameTime();
    if (*cooldown <= 0.0f) { *cooldown = rate; return 1; }
    return 0;
}

// The two lines along the bottom of the window -- the export outcome and the
// help -- run the full width, so the left column stops above them.
#define FOOTER_H          48

// ---- the key reference (F1) ------------------------------------------------
//
// Every key, in a dialog over the window, since one help line along the foot
// ran off the edge of any window narrower than about 2000 pixels. A row with
// no key is a heading; a row with neither starts the second column.
typedef struct {
    const char *key;
    const char *what;
} help_row_t;

static const help_row_t g_help[] = {
    { NULL, "Moving around" },
    { "Up / Down, k / j",  "previous / next experiment" },
    { "Left / Right",      "previous / next image" },
    { "shift-Left/Right",  "a frame at a time" },
    { "F2",                "fine stepping: plain keys go by frame" },
    { "Space",             "play / pause (shift: by frame)" },
    { ", / .",             "slower / faster" },
    { "click whereogram",  "jump there" },
    { "drag whereogram",   "zoom to the stretch dragged across" },
    { "shift-drag",        "scrub and measure the stretch" },
    { "right click",       "walk the zoom back out" },
    { "wheel whereogram",  "zoom about the playback head" },
    { NULL, "Image" },
    { "f",                 "steps per sweep: auto, 8, 16" },
    { "s",                 "zoom" },
    { "a",                 "colour scale: image, experiment, manual" },
    { "r",                 "colour scale back to auto (image)" },
    { "z / x",             "manual minimum down / up (shift: x5)" },
    { "c / v",             "manual maximum down / up (shift: x5)" },
    { "m",                 "colour map" },
    { NULL, "Plots" },
    { "p",                 "plots under the whereogram on / off" },
    { "h",                 "hide the aux panel: more room for them" },
    { "[ / ]",             "first-moment threshold -/+ 50 DN" },
    { "shift-[ / ]",       "the same, 500 DN" },
    { "wheel moment strip", "zoom about the pointer (right click: +-10 px)" },
    { NULL, NULL },
    { NULL, "Cleaning" },
    { "b",                 "cleaning on / off" },
    { "shift-B",           "the step cleaning stops after" },
    { "shift-K",           "night reference background (dark frames)" },
    { "n",                 "images in the sliding background" },
    { "e",                 "sliding background: median or mean" },
    { NULL, "Globe" },
    { "drag",              "turn it" },
    { "two-finger drag",   "turn it about the satellite" },
    { "scroll / pinch",    "zoom" },
    { "g",                 "back to the whole Earth and track" },
    { NULL, "Experiments and data" },
    { "t",                 "tag the experiment as a favourite" },
    { "shift-T",           "favourites only" },
    { "d",                 "write re-download commands for the gaps" },
    { "F5",                "re-read the database (or the file)" },
    { "shift-F5",          "rebuild the cached recordings too" },
    { "F1 / Esc",          "close this" },
    { "q",                 "quit" },
};
#define N_HELP ((int) (sizeof g_help / sizeof g_help[0]))

#define HELP_SIZE   14   // text size of a row
#define HELP_HEAD   15   // and of a heading
#define HELP_LINE   19   // row pitch
#define HELP_PAD    22   // inside the panel's edge
#define HELP_GAP    36   // between the two columns

// The rows of one column, [r0, r1): how tall it is and how wide its keys and
// their descriptions run.
static void help_column(int r0, int r1, int *h, int *kw, int *ww)
{
    *h = 0; *kw = 0; *ww = 0;
    for (int r = r0; r < r1; r++) {
        const help_row_t *e = &g_help[r];
        if (e->key == NULL) {
            int w = text_width(e->what, HELP_HEAD);
            if (w > *kw + *ww) *ww = w - *kw;
            *h += HELP_LINE + (r > r0 ? 8 : 0);
            continue;
        }
        int a = text_width(e->key, HELP_SIZE), b = text_width(e->what, HELP_SIZE);
        if (a > *kw) *kw = a;
        if (b > *ww) *ww = b;
        *h += HELP_LINE;
    }
}

static void draw_help_column(int r0, int r1, int x, int y, int kw)
{
    for (int r = r0; r < r1; r++) {
        const help_row_t *e = &g_help[r];
        if (e->key == NULL) {
            if (r > r0) y += 8;
            draw_text(e->what, x, y, HELP_HEAD, (Color){ 120, 220, 160, 255 });
        } else {
            draw_text(e->key, x, y, HELP_SIZE, RAYWHITE);
            draw_text(e->what, x + kw + 16, y, HELP_SIZE, LIGHTGRAY);
        }
        y += HELP_LINE;
    }
}

// The dialog, centred over a dimmed window: two columns where the window is
// wide enough for them, else one; cut at the window's edge where it is too
// short even for that.
static void draw_help(void)
{
    int split = 0;
    while (split < N_HELP && (g_help[split].key != NULL || g_help[split].what != NULL)) split++;
    int h1, k1, w1, h2, k2, w2;
    help_column(0, split, &h1, &k1, &w1);
    help_column(split + 1, N_HELP, &h2, &k2, &w2);
    int c1 = k1 + 16 + w1, c2 = k2 + 16 + w2;

    int sw = GetScreenWidth(), sh = GetScreenHeight();
    int two = 2 * HELP_PAD + c1 + HELP_GAP + c2 <= sw - 40;
    int title_h = 34, foot_h = 26;
    int kmax = k1 > k2 ? k1 : k2, wmax = w1 > w2 ? w1 : w2;
    int pw = two ? 2 * HELP_PAD + c1 + HELP_GAP + c2
                 : 2 * HELP_PAD + kmax + 16 + wmax;
    int ph = 2 * HELP_PAD + title_h + foot_h + (two ? (h1 > h2 ? h1 : h2) : h1 + 8 + h2);
    int px = (sw - pw) / 2, py = (sh - ph) / 2;
    if (px < 0) px = 0;
    if (py < 0) py = 0;

    DrawRectangle(0, 0, sw, sh, (Color){ 0, 0, 0, 150 });
    DrawRectangle(px, py, pw, ph, (Color){ 28, 28, 34, 250 });
    DrawRectangleLines(px, py, pw, ph, (Color){ 90, 90, 105, 255 });
    BeginScissorMode(px, py, pw, ph);
    int x = px + HELP_PAD, y = py + HELP_PAD;
    draw_text("mpi_viewer keys", x, y, 20, RAYWHITE);
    y += title_h;
    if (two) {
        draw_help_column(0, split, x, y, k1);
        draw_help_column(split + 1, N_HELP, x + c1 + HELP_GAP, y, k2);
    } else {
        draw_help_column(0, split, x, y, kmax);
        draw_help_column(split + 1, N_HELP, x, y + h1 + 8, kmax);
    }
    draw_text("F1 or Esc closes this. The keys still work while it is open; the mouse does not.",
              x, py + ph - HELP_PAD - 14, 13, GRAY);
    EndScissorMode();
}

// ---- re-download telecommand export ----------------------------------------
//
// An experiment is reassembled from whatever came down, and what did not come
// down is a set of holes. This writes the telecommands that fetch exactly those
// holes, as a file the operator can hand to `simple_sat_ops --tc-file=`.
//
// The requests are aligned to the file's fixed 195-byte downlink packet grid
// (mirrors mpi_reconstruct's report, and the reasoning is the same). The file
// is a sequence of 195-byte packets from offset 0; a packet either arrived or
// failed its CRC, and you can only ask for whole packets. So a missing run is
// snapped OUT to packet boundaries -- start rounded down, end rounded up -- and
// every request offset and length is a multiple of 195 (a single missing byte
// pulls its one 195-byte packet). Requests for consecutive needed packets are
// coalesced into one command; a stretch of fully-received packets between two
// gaps is left alone. A request past the firmware's per-command cap is tiled
// into back-to-back whole-packet commands. The one length that can be a
// non-multiple of 195 is the command reaching the reconstructed file's
// genuinely partial last packet. (The chunks came from passes on different
// 195-byte grids, which is why the raw gaps land off-grid; the re-download uses
// the canonical grid.)

// Emit the request that covers [cs, ce), tiled so no single command exceeds the
// firmware's per-command cap. `tile` is a whole number of 195-byte packets, so
// every command's length is a multiple of 195 -- except the one that reaches
// the end. Pass f = NULL to count without writing. Accumulates the byte and
// command totals.
static void emit_run(FILE *f, const char *sat_path, long cs, long ce, long size,
                     long tile, long *download, long *n_cmds)
{
    if (ce > size) ce = size;
    for (long p = cs; p < ce; p += tile) {
        long q = (p + tile < ce) ? p + tile : ce;
        if (f != NULL)
            fprintf(f, "CTS1+exec_blob_from_fs(%s,0,%s;%ld;%ld)!\n",
                    MPI_BLOB_PATH, sat_path, p, q - p);
        *download += q - p;
        (*n_cmds)++;
    }
}

// Walk the experiment's holes and emit one command per coalesced run. Pass
// f = NULL to total the missing bytes, the bytes the commands would fetch and
// the command count without writing anything.
static void plan_redownload(FILE *f, const uint8_t *present, long size,
                            const char *sat_path,
                            long *missing, long *download, long *n_cmds)
{
    const long PKT = BULK_FILE_MAX_DATA;                         // 195 bytes per packet
    long tile = (COMMS_BULK_DOWNLINK_MAX_BYTES / PKT) * PKT;     // per-command cap
    if (tile < PKT) tile = PKT;

    *missing = 0; *download = 0; *n_cmds = 0;
    long run_start = -1;
    long cs = -1, ce = -1;   // pending request [cs, ce), snapped to the packet grid

    // Iterate one past the end so a gap that runs to EOF is closed.
    for (long i = 0; i <= size; i++) {
        int gap = (i < size) && !present[i];
        if (gap && run_start < 0) {
            run_start = i;
        } else if (!gap && run_start >= 0) {
            long a = run_start, b = i;
            *missing += b - a;
            long sa = (a / PKT) * PKT;                 // snap down to a packet start
            long sb = ((b + PKT - 1) / PKT) * PKT;     // snap up to a packet end
            if (sb > size) sb = size;                  // last packet is partial at EOF
            if (cs < 0) {
                cs = sa; ce = sb;
            } else if (sa <= ce) {
                // Same or adjacent packet(s) as the pending request: coalesce.
                // A fully-received packet in between makes sa > ce, so it splits.
                if (sb > ce) ce = sb;
            } else {
                emit_run(f, sat_path, cs, ce, size, tile, download, n_cmds);
                cs = sa; ce = sb;
            }
            run_start = -1;
        }
    }
    if (cs >= 0)
        emit_run(f, sat_path, cs, ce, size, tile, download, n_cmds);
}

// Write the selected experiment's re-download telecommands to the working
// directory. Puts the outcome, good or bad, in *status.
static void export_redownload(const experiment_t *s, const char *db_path,
                              char *status, size_t nstatus)
{
    // The satellite file name comes from the command log; without it the
    // commands still spell out the right offsets, so write them with a
    // placeholder for the operator to fill in rather than refusing.
    int have_path = s->sat_path[0] != '\0';
    const char *sat_path = have_path ? s->sat_path : "<file_path>";

    long missing = 0, download = 0, n_cmds = 0;
    plan_redownload(NULL, s->present, s->size, sat_path, &missing, &download, &n_cmds);
    if (n_cmds == 0) {
        if (s->size_from_log && s->size_exact)
            snprintf(status, nstatus,
                     "complete: all %ld bytes are down; no commands needed", s->size);
        else
            snprintf(status, nstatus,
                     "nothing missing below %ld bytes, but that is only as far as "
                     "the file is known to run; no commands needed", s->size);
        return;
    }

    char stamp[24];
    fmt_stamp(s->t_start_ms, stamp, sizeof stamp);
    char path[256];
    snprintf(path, sizeof path, "mpi_redownload_%s.txt", stamp);

    FILE *f = fopen(path, "w");
    if (f == NULL) { snprintf(status, nstatus, "cannot write %s", path); return; }

    char now[32];
    fmt_utc_s((double) time(NULL) * 1000.0, now, sizeof now);
    fprintf(f,
        "# Re-download telecommands for the MPI experiment recorded %s UTC.\n"
        "# Written by mpi_viewer at %s UTC from %s.\n"
        "#\n"
        "# on-satellite file : %s%s\n"
        "# file length       : %ld bytes (%s)\n"
        "# received          : %ld bytes (%.1f%%)\n"
        "# missing           : %ld bytes\n"
        "# these commands    : %ld, fetching %ld bytes\n"
        "#\n"
        "# Every request is a whole number of 195-byte downlink packets, so a\n"
        "# command can re-fetch a few bytes already in hand where a gap shares a\n"
        "# packet with received data. Runs longer than the firmware's %ld-byte\n"
        "# per-command limit are split.\n"
        "#\n",
        s->utc, now, db_path,
        sat_path, have_path ? "" : "   <-- NOT in the command log; fill this in",
        s->size,
        s->size_from_log
            ? (s->size_exact ? "the satellite's own byte count for this file"
                             : "the satellite's own byte count, a MINIMUM: every download"
                               " of this file so far was stopped by a byte cap")
            : "the largest offset received, a LOWER bound",
        s->recovered, 100.0 * (double) s->recovered / (double) s->size,
        missing, n_cmds, download,
        COMMS_BULK_DOWNLINK_MAX_BYTES);

    if (!s->size_from_log || !s->size_exact)
        fprintf(f,
            "# Nothing here proves the last byte above is the end of the file. To\n"
            "# find out, and to pick up any tail past it, send\n"
            "#   CTS1+exec_blob_from_fs(%s,0,%s;%ld;0)!\n"
            "# and let it run to the end; the satellite's \"Bulk downlink complete\"\n"
            "# log line then gives the length outright.\n"
            "#\n",
            MPI_BLOB_PATH, sat_path, s->size);

    if (s->dropped > 0)
        fprintf(f,
            "# %ld received packet(s) were set aside: their offset field does not\n"
            "# sit on a download grid, or points past the end of the file, so it\n"
            "# was corrupted in flight. The bytes they claimed are listed below as\n"
            "# missing, which they are.\n"
            "#\n",
            s->dropped);

    fprintf(f,
        "# Run this through agenda_check before flying it.\n"
        "\n");

    long m2 = 0, d2 = 0, c2 = 0;
    plan_redownload(f, s->present, s->size, sat_path, &m2, &d2, &c2);

    int bad = ferror(f);
    if (fclose(f) != 0 || bad) {
        snprintf(status, nstatus, "write failed on %s", path);
        return;
    }
    snprintf(status, nstatus, "wrote %s: %ld command%s, %ld bytes%s",
             path, n_cmds, n_cmds == 1 ? "" : "s", download,
             have_path ? "" : " (file path is a placeholder)");
}

// ---- colour maps ------------------------------------------------------------
// An intensity has no colour of its own, so the choice is about what the eye
// picks out. Grey is the honest one; ion is the blue-to-orange these spectra
// are usually shown in; viridis and inferno are the perceptually even maps,
// which bring up faint structure grey flattens. Each is a handful of anchor
// colours with a straight ramp between them.

#define CMAP_STOPS 5

typedef struct {
    const char   *name;
    unsigned char rgb[CMAP_STOPS][3];
} cmap_t;

static const cmap_t g_cmaps[] = {
    { "grey",    { {   0,  0,  0 }, {  64, 64, 64 }, { 128,128,128 }, { 192,192,192 }, { 255,255,255 } } },
    { "ion",     { {  45, 75,200 }, { 110,140,225 }, { 215,225,240 }, { 235,160, 70 }, { 255,228,185 } } },
    { "viridis", { {  68,  1, 84 }, {  59, 82,139 }, {  33,145,140 }, {  94,201, 98 }, { 253,231, 37 } } },
    { "inferno", { {   0,  0,  4 }, {  87, 16,110 }, { 188, 55, 84 }, { 249,142,  9 }, { 252,255,164 } } },
};
#define N_CMAPS ((int) (sizeof g_cmaps / sizeof g_cmaps[0]))

static Color cmap_color(int map, unsigned char val)
{
    const cmap_t *c = &g_cmaps[((map % N_CMAPS) + N_CMAPS) % N_CMAPS];
    double t = (double) val / 255.0 * (CMAP_STOPS - 1);
    int i = (int) t;
    if (i > CMAP_STOPS - 2) i = CMAP_STOPS - 2;
    double f = t - (double) i;
    Color out = { 0, 0, 0, 255 };
    out.r = (unsigned char) (c->rgb[i][0] + f * ((int) c->rgb[i + 1][0] - (int) c->rgb[i][0]));
    out.g = (unsigned char) (c->rgb[i][1] + f * ((int) c->rgb[i + 1][1] - (int) c->rgb[i][1]));
    out.b = (unsigned char) (c->rgb[i][2] + f * ((int) c->rgb[i + 1][2] - (int) c->rgb[i][2]));
    return out;
}

// The window's own background, which is what a column with no data is painted
// in so that nothing reads as a measurement that was never made.
#define MPI_BG  ((Color){ 18, 18, 22, 255 })

// ---- whereogram -------------------------------------------------------------
//
// A column no frame landed in. Columns are fractions once cleaning is on, and a
// cleaned one can land below zero where a raw one never does -- a deep enough
// depression, or a corrupt frame -- so the sentinel has to be a value no
// reading can take.
#define WG_NONE  (-DBL_MAX)

// The playback head under the whereogram: how tall its uprights are, and the
// narrowest it is drawn, which is just enough to keep the two uprights apart:
// the bracket is the image's own span, not a fixed size.
#define WG_HEAD_H      5
#define WG_HEAD_MIN_W  2

// Zooming the whereogram with the wheel: how far one notch goes, and how close
// it goes -- three sweeps, the image on screen and one either side of it, which
// on any panel worth drawing is well past one pixel a frame.
#define WG_ZOOM_RATE     0.25
#define WG_ZOOM_SWEEPS   3
// How many drag zooms a right click can walk back out through.
#define WG_ZOOM_STACK    32
// How far, in screen pixels, a press on the whereogram must move before it is
// a drag that zooms rather than a click that jumps.
#define WG_DRAG_MIN_PX   4
// What a press held on the whereogram is doing.
#define WG_DRAG_ZOOM     1
#define WG_DRAG_MEASURE  2

// The panel columns [*c0, *c1) slot q of the file is drawn across, on a panel w
// columns wide showing the n slots from q0. A slot gets one column when there
// are more slots than columns and a run of them when there are fewer, and the
// runs tile the panel. The whereogram is built through this and the playback
// head placed through it, so the head brackets exactly the columns the image's
// frames went into. (They once used two different roundings, and the head sat
// a pixel left of the image's first frame on up to a third of the images.) A
// slot left of the stretch maps left of the panel, so keep q >= q0.
static void wg_cols_of_slot(long q, long q0, long n, int w, int *c0, int *c1)
{
    q -= q0;
    *c0 = (int) (q * w / n);
    *c1 = (int) ((q + 1) * w / n);
    if (*c1 <= *c0) *c1 = *c0 + 1;
}

// The other direction, for turning a pointer position back into an image: the
// file offset of a slot drawn in column col -- the last of them, when several
// share it.
static long wg_byte_of_col(long q0, long n, int w, int col, int stride)
{
    if (col < 0) col = 0;
    if (col > w - 1) col = w - 1;
    return (q0 + ((long) (col + 1) * n - 1) / w) * stride;
}

// The whole recording at a glance: every frame a column of its 65 pixels, time
// running left to right, arrival direction up the vertical axis. It is the
// spectrum the MPI actually measured, so it doubles as the map of the file --
// which is why it replaced the coverage patch rather than sitting beside it.
//
// The horizontal axis is the file, not the frames we happen to hold: a column
// covers a fixed run of frame-sized slices, so a stretch that never came down
// takes up its own width instead of being closed up. That is what makes a gap
// visible at all. Those columns are painted in the background colour -- a
// colour map has no value that means "no data", and the darkest end of one
// would read as a real, low measurement -- and are marked instead by the red
// rule drawn above the panel. So is a column whose frame came down but was
// dropped for failing its own CRC, which is blank for the same reason.
//
// Several frames share a column once the stretch on the panel is longer than
// the panel is wide, and they are averaged. Taking the brightest instead lets
// the one brightest frame in each column stand for all of them, which at ten
// frames a column paints a picture of the outliers rather than of the data.
// Averaged, the whereogram cannot look like the image under its head -- the
// image's sixteen bias voltages are blended two to twelve at a time, and the
// columns at its two ends take in frames of the images either side -- which is
// what the wheel is for: zoomed in to a pixel or more a frame, each frame has
// columns of its own and the stretch under the head is the image itself.
//
// The panel shows the n slots of the file from slot q0: all of them, or the
// stretch the wheel has zoomed in on.
//
// The colours are the image's: the DN window lo .. hi is the one the image on
// screen was drawn with, whichever scale picked it, so a frame shows in the
// same colour in both. Scaling the whereogram on its own terms -- it once took
// the 1st to 95th percentile of its averaged columns -- left the two never
// agreeing in either auto mode.
static void build_whereogram(const view_t *v, const experiment_t *s,
                             int cmap, int lo, int hi,
                             Color *pix, int w, unsigned char *missing,
                             long q0, long n)
{
    // Which frame, if any, begins in each frame-sized slice of the stretch.
    int *at = (int *) malloc((size_t) n * sizeof *at);
    double *val = (double *) calloc((size_t) w * s->npix, sizeof *val);
    int *nsum = (int *) calloc((size_t) w, sizeof *nsum);
    if (at == NULL || val == NULL || nsum == NULL) { free(at); free(val); free(nsum); return; }
    for (long q = 0; q < n; q++) at[q] = -1;
    for (int k = 0; k < s->nframes; k++) {
        long q = s->fr_off[k] / s->stride - q0;
        if (q >= 0 && q < n) at[q] = k;
    }
    memset(missing, 0, (size_t) w);

    // First pass: add each slice into the columns it is drawn across.
    for (long q = 0; q < n; q++) {
        int c0, c1;
        wg_cols_of_slot(q0 + q, q0, n, w, &c0, &c1);

        int gap = 0;
        long b0 = (q0 + q) * s->stride, b1 = b0 + s->stride;
        if (b1 > s->size) b1 = s->size;
        for (long b = b0; b < b1; b++)
            if (!s->present[b]) { gap = 1; break; }

        // A frame dropped for failing its own CRC is marked the same way as
        // bytes that never came down: either way nothing here is drawn.
        int k = at[q];
        if (k >= 0 && s->fr_bad[k]) gap = 1;
        int use = k >= 0 && !s->fr_bad[k] && frame_shown(v, s, k);
        for (int c = c0; c < c1 && c < w; c++) {
            if (gap) missing[c] = 1;
            if (!use) continue;
            for (int j = 0; j < s->npix; j++) val[(long) j * w + c] += pix_val(v, s, k, j);
            nsum[c]++;
        }
    }
    free(at);

    // Second pass: average and paint it, the strip's first pixel in the
    // bottom row, as in the image.
    if (hi <= lo) hi = lo + 1;
    for (int c = 0; c < w; c++)
        for (int j = 0; j < s->npix; j++) {
            long i = (long) (s->npix - 1 - j) * w + c;
            if (nsum[c] == 0) { pix[i] = MPI_BG; continue; }
            double p = val[(long) j * w + c] / nsum[c];
            int g = p <= lo ? 0 : p >= hi ? 255 : (int) (255.0 * (p - lo) / (hi - lo));
            pix[i] = cmap_color(cmap, (unsigned char) g);
        }
    free(val);
    free(nsum);
}

// The capture time of the frame nearest a byte of the recording, in unix ms,
// or -1 if no frame carries one. Frames whose time never came down are passed
// over rather than answered with: the ruler is reading the recording's own
// clock, and a frame without one has nothing to say about where it sat in
// time. The frames run up the file in order, so the first one past the byte is
// the last that can be nearer than what is already in hand.
static double time_at_byte(const experiment_t *s, long byte)
{
    double best_t = -1.0;
    long best_d = 0;
    for (int k = 0; k < s->nframes; k++) {
        if (s->fr_ts[k] < 0) continue;
        long o = s->fr_off[k];
        long d = byte < o ? o - byte : byte - o;
        if (best_t < 0 || d < best_d) { best_t = s->fr_ts[k]; best_d = d; }
        if (o > byte) break;
    }
    return best_t;
}

// The frame-sized slots of the file, first and last, that the currently shown
// image was reconstructed from, so the whereogram can mark where in the
// recording you are looking. Returns 0 if the image has no frames.
static int image_slot_span(const view_t *v, const experiment_t *s, int img,
                           long *out_q0, long *out_q1)
{
    long q0 = -1, q1 = -1;
    for (int k = 0; k < s->nframes; k++) {
        if (v->fr_img == NULL || v->fr_img[k] != img) continue;
        long q = s->fr_off[k] / s->stride;
        if (q0 < 0 || q < q0) q0 = q;
        if (q1 < 0 || q > q1) q1 = q;
    }
    if (q0 < 0) return 0;
    *out_q0 = q0; *out_q1 = q1;
    return 1;
}

// The image whose bytes sit closest to file offset `byte`, for click-to-seek on
// the whereogram. Returns -1 if there are no images.
static int image_nearest_byte(const view_t *v, const experiment_t *s, long byte)
{
    int best = -1;
    long best_d = 0;
    for (int k = 0; k < s->nframes; k++) {
        if (v->fr_img == NULL || v->fr_img[k] < 0) continue;
        long o = s->fr_off[k];
        long d = byte < o ? o - byte
               : byte >= o + s->stride ? byte - (o + s->stride - 1) : 0;
        if (best < 0 || d < best_d) { best = v->fr_img[k]; best_d = d; }
        if (d == 0) break;
    }
    return best;
}

// ---- plots under the whereogram ----------------------------------------------
//
// p puts time series under the whereogram, on its horizontal axis -- the same
// stretch of the file, zoomed with it, and the playback head drawn through
// them as a faint upright: the first moment of every frame across its strip,
// and the satellite's roll, pitch and yaw whenever an attitude falls within
// the recording. The whereogram keeps its width and gives up height to them.

// The threshold the first moment starts on: the 2000 DN pedestal both the
// instrument's output and the cleaned counts sit on, so only what stands above
// it counts.
#define MOMENT_THR_DEFAULT  2000

// The first-moment strip's vertical range, in pixels either side of its
// middle: a fixed +-10 about zero to start, so one recording reads against
// another, and the wheel over the strip zooms it between these limits about
// the value under the pointer. The strip is 65 pixels, so no moment is ever
// further out than 32, and the middle stays within that.
#define MOMENT_RANGE_DEFAULT  10.0
#define MOMENT_RANGE_MIN       0.5
#define MOMENT_RANGE_MAX      40.0
#define MOMENT_MID_MAX        32.0

// The strips' geometry: the room left under the whereogram for its two lines
// of text, the gap between strips, the most a strip is drawn tall and the
// least worth drawing, the least the whereogram is squeezed to, and how far up
// from the window's foot the last strip stops, leaving a line for the times of
// the two ends of the stretch beneath it.
#define PLOT_UNDER_WG  42
#define PLOT_GAP        4
#define PLOT_MAX_H    240
#define PLOT_MIN_H     20
#define PLOT_WG_MIN_H  20
#define PLOT_BOTTOM    (FOOTER_H + 20)

#define PLOT_BG       ((Color){ 24, 24, 30, 255 })
#define PLOT_FRAME    ((Color){ 70, 70, 80, 255 })
#define PLOT_ZERO     ((Color){ 60, 60, 72, 255 })
#define PLOT_HEAD     ((Color){ 255, 255, 255, 70 })
#define PLOT_MOMENT   ((Color){ 220, 220, 230, 255 })
#define PLOT_ROLL     ((Color){ 232, 128, 104, 255 })
#define PLOT_PITCH    ((Color){ 120, 220, 160, 255 })
#define PLOT_YAW      ((Color){ 120, 170, 240, 255 })

// The first moment of frame k across its strip, in pixels from the middle:
// sum C_j (j - (npix - 1)/2) / sum C_j, with C_j = max(counts_j - thr, 0) and j the
// pixel's row in the whereogram, 0 at the bottom, so a spot higher in the
// whereogram has the larger moment. The middle is 32 on the
// 65-pixel strip flown so far. The counts are whatever the whereogram shows,
// as they came down or cleaned. Returns 0, leaving *out alone, when nothing
// stands above the threshold, there being no centre to give.
static int frame_moment(const view_t *v, const experiment_t *s, int k, double thr,
                        double *out)
{
    const double mid = (s->npix - 1) / 2.0;
    double sum = 0.0, sum_y = 0.0;
    for (int j = 0; j < s->npix; j++) {
        double c = pix_val(v, s, k, j) - thr;
        if (c <= 0.0) continue;
        sum += c;
        sum_y += c * ((double) j - mid);
    }
    if (sum <= 0.0) return 0;
    *out = sum_y / sum;
    return 1;
}

// Every frame's first moment, NAN where the frame is not drawn or nothing in
// it stands above the threshold.
static void compute_moments(const view_t *v, const experiment_t *s, double *mom)
{
    for (int k = 0; k < s->nframes; k++) {
        mom[k] = NAN;
        if (s->fr_bad[k] || !frame_shown(v, s, k)) continue;
        double m;
        if (frame_moment(v, s, k, (double) v->mom_thr, &m)) mom[k] = m;
    }
}

// The recording's clock against its bytes, for setting a moment in time on
// the whereogram's horizontal axis, which is the file: every frame that
// carries a capture time, in file order, less any whose time runs backward
// from the one before.
typedef struct {
    int     n;
    double *byte;   // the frame's offset in the file
    double *ts;     // its capture time, unix ms
} timeline_t;

static void free_timeline(timeline_t *tl)
{
    free(tl->byte);
    free(tl->ts);
    tl->byte = tl->ts = NULL;
    tl->n = 0;
}

static void build_timeline(timeline_t *tl, const experiment_t *s)
{
    free_timeline(tl);
    tl->byte = (double *) malloc((size_t) (s->nframes + 1) * sizeof *tl->byte);
    tl->ts = (double *) malloc((size_t) (s->nframes + 1) * sizeof *tl->ts);
    if (tl->byte == NULL || tl->ts == NULL) { free_timeline(tl); return; }
    for (int k = 0; k < s->nframes; k++) {
        if (s->fr_ts[k] < 0) continue;
        if (tl->n > 0 && (s->fr_ts[k] < tl->ts[tl->n - 1]
                          || (double) s->fr_off[k] <= tl->byte[tl->n - 1]))
            continue;
        tl->byte[tl->n] = (double) s->fr_off[k];
        tl->ts[tl->n] = s->fr_ts[k];
        tl->n++;
    }
}

// Read one column of the timeline against the other: the value in `to` where
// `from` would be x, by straight lines between frames and, past either end,
// at the rate the whole recording ran. Needs two frames with different times.
static double timeline_map(const timeline_t *tl, const double *from, const double *to,
                           double x)
{
    int n = tl->n;
    if (x <= from[0] || x >= from[n - 1]) {
        double r = (to[n - 1] - to[0]) / (from[n - 1] - from[0]);
        return x <= from[0] ? to[0] - (from[0] - x) * r : to[n - 1] + (x - from[n - 1]) * r;
    }
    int lo = 0, hi = n - 1;
    while (hi - lo > 1) {
        int mid = lo + (hi - lo) / 2;
        if (from[mid] <= x) lo = mid;
        else                hi = mid;
    }
    if (from[hi] == from[lo]) return to[lo];
    return to[lo] + (x - from[lo]) * (to[hi] - to[lo]) / (from[hi] - from[lo]);
}

static int timeline_ok(const timeline_t *tl)
{
    return tl->n >= 2 && tl->ts[tl->n - 1] > tl->ts[0];
}

// The range a strip is drawn over: the values' own, opened out to at least
// min_span about their middle, so a steady trace is not blown up into its
// last digit of noise, and then by a tenth either side so no point sits on
// the frame.
static void strip_range(double mn, double mx, double min_span, double *lo, double *hi)
{
    if (mx - mn < min_span) {
        double c = (mn + mx) / 2.0;
        mn = c - min_span / 2.0;
        mx = c + min_span / 2.0;
    }
    double pad = (mx - mn) / 10.0;
    *lo = mn - pad;
    *hi = mx + pad;
}

// Where a value lands in a strip from y, h tall, drawn over lo .. hi, larger
// values higher.
static float strip_y(double val, int y, int h, double lo, double hi)
{
    double f = (val - lo) / (hi - lo);
    return (float) y + (float) h * (float) (1.0 - f);
}

// A strip's frame and words: the quantity at the top left, inside, and the
// values at its top and bottom edges at the right, with a faint rule at zero
// when zero is in range.
static void draw_strip(int x, int y, int w, int h, const char *name,
                       double lo, double hi)
{
    DrawRectangle(x, y, w, h, PLOT_BG);
    if (lo < 0.0 && hi > 0.0) {
        int zy = (int) strip_y(0.0, y, h, lo, hi);
        DrawRectangle(x, zy, w, 1, PLOT_ZERO);
    }
    DrawRectangleLines(x - 1, y - 1, w + 2, h + 2, PLOT_FRAME);
    draw_text(name, x + 4, y + 2, 11, LIGHTGRAY);
    if (h < 2 * 12) return;
    const char *top = TextFormat("%.2f", hi);
    draw_text(top, x + w - 4 - text_width(top, 11), y + 2, 11, GRAY);
    const char *bot = TextFormat("%.2f", lo);
    draw_text(bot, x + w - 4 - text_width(bot, 11), y + h - 13, 11, GRAY);
}

// The first-moment strip: a dot for each frame on show at its own slot, over
// the fixed range the wheel sets, larger values higher. A dot past either
// edge is cut off by the frame.
static void plot_moment(const view_t *v, const experiment_t *s, const double *mom,
                        int x, int y, int w, int h, long q0, long span)
{
    double lo = v->mom_mid - v->mom_range, hi = v->mom_mid + v->mom_range;
    draw_strip(x, y, w, h,
               TextFormat("first moment, px from the middle  (threshold %d DN, [ ];"
                          "  wheel zooms, right click back to +-%g)",
                          v->mom_thr, MOMENT_RANGE_DEFAULT),
               lo, hi);
    BeginScissorMode(x, y, w, h);
    for (int k = 0; k < s->nframes; k++) {
        long q = s->fr_off[k] / s->stride;
        if (q < q0 || q >= q0 + span || isnan(mom[k])) continue;
        float px = (float) x + (float) (((double) (q - q0) + 0.5) * w / (double) span);
        float py = strip_y(mom[k], y, h, lo, hi);
        DrawRectangle((int) px, (int) py - 1, 2, 2, PLOT_MOMENT);
    }
    EndScissorMode();
}

// One attitude angle against the whereogram's axis: a dot at each record and
// a line between records no further apart than the globe trusts one for.
// tl_ms and tr_ms are the times of the stretch's two edges; the records
// handed in run a little past both, so the line reaches the edges.
static void plot_angle(const experiment_t *s, const timeline_t *tl, const double *ts,
                       const globe_attitude_t *att, int na, int which, const char *name,
                       Color col, double tl_ms, double tr_ms,
                       int x, int y, int w, int h, long q0, long span)
{
    const double gap_ms = BEACON_ATTITUDE_MAX_AGE_S * 1000.0;
    double mn = DBL_MAX, mx = -DBL_MAX;
    for (int i = 0; i < na; i++) {
        double a = which == 0 ? att[i].roll_deg : which == 1 ? att[i].pitch_deg : att[i].yaw_deg;
        if (ts[i] >= tl_ms && ts[i] <= tr_ms) {
            if (a < mn) mn = a;
            if (a > mx) mx = a;
        }
        // Where a line crosses an edge of the stretch, its value there counts
        // too, so a stretch between two records is scaled to the line it shows.
        if (i == 0 || ts[i] - ts[i - 1] > gap_ms) continue;
        double b = which == 0 ? att[i - 1].roll_deg : which == 1 ? att[i - 1].pitch_deg
                                                                 : att[i - 1].yaw_deg;
        for (int e = 0; e < 2; e++) {
            double te = e == 0 ? tl_ms : tr_ms;
            if (ts[i - 1] >= te || ts[i] <= te) continue;
            double ve = b + (a - b) * (te - ts[i - 1]) / (ts[i] - ts[i - 1]);
            if (ve < mn) mn = ve;
            if (ve > mx) mx = ve;
        }
    }
    int have = mn <= mx;
    double lo = -1.0, hi = 1.0;
    if (have) strip_range(mn, mx, 1.0, &lo, &hi);
    draw_strip(x, y, w, h, have ? name : TextFormat("%s: no attitude in this stretch", name),
               lo, hi);
    if (!have) return;

    BeginScissorMode(x, y, w, h);
    float px0 = 0.0f, py0 = 0.0f;
    for (int i = 0; i < na; i++) {
        double a = which == 0 ? att[i].roll_deg : which == 1 ? att[i].pitch_deg : att[i].yaw_deg;
        double slot = timeline_map(tl, tl->ts, tl->byte, ts[i]) / s->stride;
        float px = (float) x + (float) ((slot - (double) q0) * w / (double) span);
        float py = strip_y(a, y, h, lo, hi);
        if (i > 0 && ts[i] - ts[i - 1] <= gap_ms)
            DrawLineEx((Vector2){ px0, py0 }, (Vector2){ px, py }, 1.0f, col);
        DrawRectangle((int) px - 1, (int) py - 1, 3, 3, col);
        px0 = px; py0 = py;
    }
    EndScissorMode();
}

// The strips under the whereogram, from sy down, each strip_h tall: the
// first moment, then roll, pitch and yaw when with_att says the recording has
// an attitude. head_slot is the playback head on the file's frame slots, or
// negative for none; q0 and span are the stretch the whereogram shows.
static void draw_plots(const view_t *v, const experiment_t *s, const timeline_t *tl,
                       const double *mom, int with_att, int x, int sy, int w,
                       int strip_h, long q0, long span, double head_slot)
{
    int y = sy;
    plot_moment(v, s, mom, x, y, w, strip_h, q0, span);
    y += strip_h + PLOT_GAP;

    // The times of the stretch's two edges, and the records from a little
    // before the one to a little after the other.
    int clock = timeline_ok(tl);
    double tl_ms = 0.0, tr_ms = 0.0;
    if (clock) {
        tl_ms = timeline_map(tl, tl->byte, tl->ts, (double) q0 * s->stride);
        tr_ms = timeline_map(tl, tl->byte, tl->ts, (double) (q0 + span) * s->stride);
    }
    if (with_att) {
        const double pad_ms = BEACON_ATTITUDE_MAX_AGE_S * 1000.0;
        int na = 0;
        double *ts = NULL;
        globe_attitude_t *att = NULL;
        if (clock) {
            na = beacon_attitude_span(tl_ms - pad_ms, tr_ms + pad_ms, 0, NULL, NULL);
            ts = (double *) malloc((size_t) (na + 1) * sizeof *ts);
            att = (globe_attitude_t *) malloc((size_t) (na + 1) * sizeof *att);
            if (ts == NULL || att == NULL) na = 0;
            else na = beacon_attitude_span(tl_ms - pad_ms, tr_ms + pad_ms, na, ts, att);
        }
        static const char *names[3] = { "roll, deg", "pitch, deg", "yaw, deg" };
        const Color cols[3] = { PLOT_ROLL, PLOT_PITCH, PLOT_YAW };
        for (int a = 0; a < 3; a++) {
            plot_angle(s, tl, ts, att, na, a, names[a], cols[a], tl_ms, tr_ms,
                       x, y, w, strip_h, q0, span);
            y += strip_h + PLOT_GAP;
        }
        free(ts);
        free(att);
    }
    int bottom = y - PLOT_GAP;

    if (head_slot >= (double) q0 && head_slot <= (double) (q0 + span)) {
        int hx = x + (int) ((head_slot - (double) q0) * w / (double) span);
        DrawRectangle(hx, sy, 1, bottom - sy, PLOT_HEAD);
    }

    // The times of the stretch's two ends, under the last strip.
    if (clock) {
        char t0[16], t1[16];
        fmt_tod_ms(tl_ms, t0, sizeof t0);
        fmt_tod_ms(tr_ms, t1, sizeof t1);
        draw_text(TextFormat("%s UTC", t0), x, bottom + 3, 12, GRAY);
        const char *r = TextFormat("%s UTC", t1);
        draw_text(r, x + w - text_width(r, 12), bottom + 3, 12, GRAY);
    }
}

// ---- session state ---------------------------------------------------------
//
// Where the viewer was left: which experiment was open, where the playhead sat
// in it, every view setting, and the size and place of the window. Written
// when the window closes and read back at startup, so opening the viewer again
// carries on from the last look rather than starting at the first experiment
// with the defaults.
//
// Plain "key = value" text under ~/.local/state/simple_sat_ops, beside the
// active TLE and the uplink key simple_sat_ops keeps there, so it reads and
// edits by hand. A key this build does not know is ignored and a key the file
// does not carry keeps its built-in default, which is what lets a file written
// by an older or a newer build still be worth reading. Every value is checked
// on the way in: it is a file on disk, so a stale or hand-edited one must
// still leave the viewer somewhere it could have got to on its own.

#define STATE_RELPATH  ".local/state/simple_sat_ops/mpi_viewer.state"
#define WIN_W_DEFAULT  1280
#define WIN_H_DEFAULT  800

// The window's own geometry, kept out of view_t because it belongs to the
// window rather than to what is being looked at. has_pos says the file carried
// a place to put it; without one the window opens wherever the platform likes.
typedef struct {
    int has_pos;
    int x, y, w, h;
} geom_t;

// The favourite experiments, by start time (experiment_t.utc), and whether the
// list is showing only them. Kept as names rather than as flags on the open
// list, so a favourite this database does not hold is carried over untouched
// rather than forgotten the next time the file is written.
#define MAX_FAVOURITES 256

typedef struct {
    char fav[MAX_FAVOURITES][24];
    int  nfav;
    int  only;
} favs_t;

static int fav_find(const favs_t *fv, const char *utc)
{
    for (int k = 0; k < fv->nfav; k++)
        if (strcmp(fv->fav[k], utc) == 0) return k;
    return -1;
}

// The rows the list shows, as experiment indices: every experiment, or only
// the favourites. Returns the row count.
static int build_rows(const experiment_t *exps, int nexp, const favs_t *fv,
                      int only, int *rows)
{
    int nr = 0;
    for (int k = 0; k < nexp; k++)
        if (!only || fav_find(fv, exps[k].utc) >= 0) rows[nr++] = k;
    return nr;
}

// The row an experiment sits on, or -1 when the list is not showing it.
static int row_of(const int *rows, int nrows, int e)
{
    for (int r = 0; r < nrows; r++) if (rows[r] == e) return r;
    return -1;
}

// How a recording is looked at -- its colour map, colour scale and manual DN
// window, the zoom, the frames-per-sweep override and the cleaning -- is kept
// against that recording, by start time like the favourites, so going back to
// one brings back the window and the cleaning it was left with. A bench file
// at 133 pixels and a flight recording cleaned against the night reference do
// not want the same DN window. A recording gets settings of its own only once
// one of them is changed while it is on show; until then it opens with
// whatever the recording before it was shown with, which is how a new colour
// map or the night reference carries on down the list.
typedef struct {
    int cmap, zoom, scale_mode, dn_min, dn_max, fpi_override;
    int clean_stage, clean_step, clean_win, clean_mean, clean_ref;
} rec_view_t;

typedef struct {
    char       utc[24];   // experiment_t.utc
    rec_view_t rv;
} rec_entry_t;

typedef struct {
    rec_entry_t *e;
    int          n, cap;
} rec_views_t;

static void rec_view_get(const view_t *v, rec_view_t *o)
{
    rec_view_t r = {0};
    r.cmap = v->cmap; r.zoom = v->zoom; r.scale_mode = v->scale_mode;
    r.dn_min = v->dn_min; r.dn_max = v->dn_max; r.fpi_override = v->fpi_override;
    r.clean_stage = v->clean_stage; r.clean_step = v->clean_step;
    r.clean_win = v->clean_win; r.clean_mean = v->clean_mean; r.clean_ref = v->clean_ref;
    *o = r;
}

static void rec_view_put(view_t *v, const rec_view_t *r)
{
    v->cmap = r->cmap; v->zoom = r->zoom; v->scale_mode = r->scale_mode;
    v->dn_min = r->dn_min; v->dn_max = r->dn_max; v->fpi_override = r->fpi_override;
    v->clean_stage = r->clean_stage; v->clean_step = r->clean_step;
    v->clean_win = r->clean_win; v->clean_mean = r->clean_mean; v->clean_ref = r->clean_ref;
}

static int rec_view_find(const rec_views_t *t, const char *utc)
{
    for (int k = 0; k < t->n; k++)
        if (strcmp(t->e[k].utc, utc) == 0) return k;
    return -1;
}

// Set the settings kept for the recording starting at utc, adding it if it has
// none yet. Out of memory, the recording simply keeps none.
static void rec_view_keep(rec_views_t *t, const char *utc, const rec_view_t *r)
{
    int k = rec_view_find(t, utc);
    if (k < 0) {
        if (t->n == t->cap) {
            int cap = t->cap ? 2 * t->cap : 64;
            rec_entry_t *ne = (rec_entry_t *) realloc(t->e, (size_t) cap * sizeof *ne);
            if (ne == NULL) return;
            t->e = ne; t->cap = cap;
        }
        k = t->n++;
        snprintf(t->e[k].utc, sizeof t->e[k].utc, "%s", utc);
    }
    t->e[k].rv = *r;
}

// Keep what the recording s is on show with, if it has changed since s was
// opened (opened) or last kept. Settings a recording came back with and that
// were left alone are not written over: one whose cleaning this session could
// not apply -- no night reference without the DB, say -- keeps asking for it.
static void rec_view_remember(rec_views_t *t, const view_t *v, const experiment_t *s,
                              rec_view_t *opened)
{
    rec_view_t now;
    rec_view_get(v, &now);
    if (memcmp(&now, opened, sizeof now) == 0) return;
    rec_view_keep(t, s->utc, &now);
    *opened = now;
}

// Leave the recording from (NULL for none), keeping whatever was changed on
// it, and open to with its own settings if it has any.
static void switch_experiment(view_t *v, rec_views_t *t, rec_view_t *opened,
                              const experiment_t *from, const experiment_t *to)
{
    if (from != NULL) rec_view_remember(t, v, from, opened);
    int k = rec_view_find(t, to->utc);
    if (k >= 0) rec_view_put(v, &t->e[k].rv);
    select_experiment(v, to);
    rec_view_get(v, opened);
}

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

static int clamp_int(int x, int lo, int hi)
{
    return x < lo ? lo : x > hi ? hi : x;
}

// One of the settings a recording keeps, checked on the way in. Returns 0 for a
// key that is not one of them.
static int rec_view_key(rec_view_t *r, const char *key, int n)
{
    if (strcmp(key, "frames_per_sweep") == 0)
        r->fpi_override = (n == 8 || n == 16) ? n : 0;
    else if (strcmp(key, "zoom") == 0)
        r->zoom = (n == 2 || n == 4 || n == 8 || n == 16) ? n : 8;
    else if (strcmp(key, "colour_map") == 0)
        r->cmap = clamp_int(n, 0, N_CMAPS - 1);
    else if (strcmp(key, "scale_mode") == 0)
        r->scale_mode = clamp_int(n, SCALE_AUTO_IMAGE, SCALE_MANUAL);
    else if (strcmp(key, "dn_min") == 0)
        r->dn_min = clamp_int(n, 0, 65535);
    else if (strcmp(key, "dn_max") == 0)
        r->dn_max = clamp_int(n, 0, 65535);
    else if (strcmp(key, "clean_stage") == 0)
        r->clean_stage = clamp_int(n, CLEAN_OFF, CLEAN_STAGES - 1);
    else if (strcmp(key, "clean_step") == 0)
        r->clean_step = clamp_int(n, CLEAN_STEP1, CLEAN_STAGES - 1);
    else if (strcmp(key, "clean_window") == 0)
        // Odd widths only: the window is the images either side of this one.
        r->clean_win = clamp_int(n, 1, CLEAN_WIN_MAX) | 1;
    else if (strcmp(key, "clean_mean") == 0)
        r->clean_mean = n != 0;
    else if (strcmp(key, "clean_reference") == 0)
        r->clean_ref = n != 0;
    else
        return 0;
    return 1;
}

// One recording's settings: "recording = <start time>; colour_map=1 zoom=8 ...".
// A setting the line leaves out takes the value the file gave it above.
static void read_recording(char *val, const rec_view_t *base, rec_views_t *t)
{
    char *semi = strchr(val, ';');
    if (semi == NULL) return;
    *semi = '\0';
    char *utc = trim(val);
    if (utc[0] == '\0' || strlen(utc) >= sizeof t->e[0].utc) return;
    rec_view_t r = *base;
    for (char *tok = strtok(semi + 1, " \t\r\n"); tok != NULL; tok = strtok(NULL, " \t\r\n")) {
        char *eq = strchr(tok, '=');
        if (eq == NULL) continue;
        *eq = '\0';
        rec_view_key(&r, tok, atoi(eq + 1));
    }
    if (r.dn_max <= r.dn_min) r.dn_max = r.dn_min + 1;
    rec_view_keep(t, utc, &r);
}

// Read the saved state into v, sel_utc (the experiment that was open), g, fv
// and the settings each recording keeps (t). Anything the file does not carry
// is left as the caller set it. The settings outside any recording's line are
// the ones the last session was showing, which a recording that keeps none of
// its own opens with.
static void load_state(view_t *v, char *sel_utc, size_t utc_cap, geom_t *g,
                       globe_t *gl, favs_t *fv, rec_views_t *t)
{
    char path[1024];
    if (state_path(path, sizeof path) != 0) return;
    FILE *f = fopen(path, "r");
    if (f == NULL) return;
    rec_view_t shown;
    rec_view_get(v, &shown);
    char line[512];
    while (fgets(line, sizeof line, f) != NULL) {
        char *eq = strchr(line, '=');
        if (line[0] == '#' || eq == NULL) continue;
        *eq = '\0';
        char *key = trim(line), *val = trim(eq + 1);
        int n = atoi(val);
        if (rec_view_key(&shown, key, n)) continue;
        if (strcmp(key, "recording") == 0)
            read_recording(val, &shown, t);
        else if (strcmp(key, "experiment") == 0)
            snprintf(sel_utc, utc_cap, "%s", val);
        else if (strcmp(key, "favourite") == 0 && val[0] != '\0'
                 && fv->nfav < MAX_FAVOURITES && fav_find(fv, val) < 0)
            snprintf(fv->fav[fv->nfav++], sizeof fv->fav[0], "%s", val);
        else if (strcmp(key, "favourites_only") == 0)
            fv->only = n != 0;
        else if (strcmp(key, "image") == 0)
            v->img_pos = n < 0 ? 0 : n;
        else if (strcmp(key, "playing") == 0)
            v->playing = n != 0;
        else if (strcmp(key, "fine_step") == 0)
            v->fine = n != 0;
        // Checked against the image width once the experiment is open.
        else if (strcmp(key, "frame_column") == 0)
            v->cur_col = n < 0 ? -1 : n;
        else if (strcmp(key, "images_per_second") == 0) {
            double r = atof(val);
            v->ips = (float) (r < 1.0 ? 1.0 : r > 60.0 ? 60.0 : r);
        }
        else if (strcmp(key, "plots") == 0)
            v->plots = n != 0;
        else if (strcmp(key, "hide_aux") == 0)
            v->hide_aux = n != 0;
        else if (strcmp(key, "moment_threshold") == 0)
            v->mom_thr = clamp_int(n, 0, 65535);
        else if (strcmp(key, "moment_range") == 0) {
            double r = atof(val);
            v->mom_range = r < MOMENT_RANGE_MIN ? MOMENT_RANGE_MIN
                         : r > MOMENT_RANGE_MAX ? MOMENT_RANGE_MAX : r;
        }
        else if (strcmp(key, "moment_middle") == 0) {
            double c = atof(val);
            v->mom_mid = c < -MOMENT_MID_MAX ? -MOMENT_MID_MAX
                       : c > MOMENT_MID_MAX ? MOMENT_MID_MAX : c;
        }
        // The globe's view. keep_view says the file carried one at all, which
        // is what stops the resumed experiment framing itself over the top of
        // it; the caller drops it again if the experiment is not the same one.
        else if (strcmp(key, "globe_zoom") == 0) {
            double z = atof(val);
            gl->zoom = z < GLOBE_ZOOM_MIN ? GLOBE_ZOOM_MIN
                     : z > GLOBE_ZOOM_MAX ? GLOBE_ZOOM_MAX : z;
        } else if (strcmp(key, "globe_lat") == 0) {
            double d = atof(val);
            gl->lat0 = d < -89.9 ? -89.9 : d > 89.9 ? 89.9 : d;
            gl->keep_view = 1;
        } else if (strcmp(key, "globe_lon") == 0) {
            double d = fmod(atof(val) + 180.0, 360.0);
            if (d < 0.0) d += 360.0;
            gl->lon0 = d - 180.0;
            gl->keep_view = 1;
        } else if (strcmp(key, "globe_offset_x") == 0) {
            double d = atof(val);
            gl->ox = d < -10000.0 ? -10000.0 : d > 10000.0 ? 10000.0 : d;
        } else if (strcmp(key, "globe_offset_y") == 0) {
            double d = atof(val);
            gl->oy = d < -10000.0 ? -10000.0 : d > 10000.0 ? 10000.0 : d;
        }
        else if (strcmp(key, "window_w") == 0)
            g->w = (n >= 640 && n <= 8192) ? n : WIN_W_DEFAULT;
        else if (strcmp(key, "window_h") == 0)
            g->h = (n >= 400 && n <= 8192) ? n : WIN_H_DEFAULT;
        else if (strcmp(key, "window_x") == 0) { g->x = n; g->has_pos = 1; }
        else if (strcmp(key, "window_y") == 0) g->y = n;
    }
    fclose(f);
    if (shown.dn_max <= shown.dn_min) shown.dn_max = shown.dn_min + 1;
    rec_view_put(v, &shown);
}

// Write the state back: on exit, and whenever the favourites change, so a
// killed window does not lose them. Written to a temporary name and renamed
// over the old file, so a crash part-way through never leaves it half written.
// Returns 0, or -1 when the file could not be written; the caller decides
// whether that is worth saying.
static int save_state(const view_t *v, const experiment_t *s, const geom_t *g,
                      const globe_t *gl, const favs_t *fv, const rec_views_t *t)
{
    char path[1024], tmp[1100];
    if (state_path(path, sizeof path) != 0) return -1;
    if (sso_mkdir_p_for_file(path) != 0) return -1;
    snprintf(tmp, sizeof tmp, "%s.tmp", path);
    FILE *f = fopen(tmp, "w");
    if (f == NULL) return -1;
    fprintf(f, "# mpi_viewer session state -- written on exit and when a favourite\n");
    fprintf(f, "# changes, read at startup.\n");
    fprintf(f, "# Delete this file to come back up on the defaults.\n");
    if (s->sat_path[0] != '\0') fprintf(f, "# file = %s\n", s->sat_path);
    fprintf(f, "experiment = %s\n", s->utc);
    fprintf(f, "image = %d\n", v->img_pos);
    fprintf(f, "playing = %d\n", v->playing);
    fprintf(f, "fine_step = %d\n", v->fine);
    fprintf(f, "frame_column = %d\n", v->cur_col);
    fprintf(f, "images_per_second = %g\n", (double) v->ips);
    fprintf(f, "plots = %d\n", v->plots);
    fprintf(f, "hide_aux = %d\n", v->hide_aux);
    fprintf(f, "moment_threshold = %d\n", v->mom_thr);
    fprintf(f, "moment_range = %g\n", v->mom_range);
    fprintf(f, "moment_middle = %g\n", v->mom_mid);
    fprintf(f, "frames_per_sweep = %d\n", v->fpi_override);
    fprintf(f, "zoom = %d\n", v->zoom);
    fprintf(f, "colour_map = %d\n", v->cmap);
    fprintf(f, "scale_mode = %d\n", v->scale_mode);
    fprintf(f, "dn_min = %d\n", v->dn_min);
    fprintf(f, "dn_max = %d\n", v->dn_max);
    fprintf(f, "clean_stage = %d\n", v->clean_stage);
    fprintf(f, "clean_step = %d\n", v->clean_step);
    fprintf(f, "clean_window = %d\n", v->clean_win);
    fprintf(f, "clean_mean = %d\n", v->clean_mean);
    fprintf(f, "clean_reference = %d\n", v->clean_ref);
    fprintf(f, "globe_zoom = %g\n", gl->zoom);
    fprintf(f, "globe_lat = %g\n", gl->lat0);
    fprintf(f, "globe_lon = %g\n", gl->lon0);
    fprintf(f, "globe_offset_x = %g\n", gl->ox);
    fprintf(f, "globe_offset_y = %g\n", gl->oy);
    fprintf(f, "window_w = %d\n", g->w);
    fprintf(f, "window_h = %d\n", g->h);
    fprintf(f, "window_x = %d\n", g->x);
    fprintf(f, "window_y = %d\n", g->y);
    fprintf(f, "favourites_only = %d\n", fv->only);
    for (int k = 0; k < fv->nfav; k++) fprintf(f, "favourite = %s\n", fv->fav[k]);
    if (t->n > 0) {
        fprintf(f, "# The settings each recording keeps, by start time. The view settings\n");
        fprintf(f, "# above are what was on show, which a recording not listed opens with.\n");
    }
    for (int k = 0; k < t->n; k++) {
        const rec_view_t *r = &t->e[k].rv;
        fprintf(f, "recording = %s; colour_map=%d scale_mode=%d dn_min=%d dn_max=%d "
                   "zoom=%d frames_per_sweep=%d clean_stage=%d clean_step=%d "
                   "clean_window=%d clean_mean=%d clean_reference=%d\n",
                t->e[k].utc, r->cmap, r->scale_mode, r->dn_min, r->dn_max, r->zoom,
                r->fpi_override, r->clean_stage, r->clean_step, r->clean_win,
                r->clean_mean, r->clean_ref);
    }
    int bad = ferror(f);
    if (fclose(f) != 0) bad = 1;
    if (bad || rename(tmp, path) != 0) { remove(tmp); return -1; }
    return 0;
}

// The experiment the last session had open, found by its start time. Returns
// its index, or -1 if this list does not hold it -- a different database, or
// one whose experiments have since been split differently.
static int find_experiment(const experiment_t *exps, int nexp, const char *utc)
{
    if (utc[0] == '\0') return -1;
    for (int k = 0; k < nexp; k++)
        if (strcmp(exps[k].utc, utc) == 0) return k;
    return -1;
}

// Whether a saved window position still lands on a display. Positions are in
// the desktop's own coordinates, which span every monitor, so the test is
// against each monitor's own rectangle rather than against a size: a place on
// a screen that has since been unplugged would open the window where nobody
// can see it.
static int position_on_a_monitor(int x, int y)
{
    for (int m = 0; m < GetMonitorCount(); m++) {
        Vector2 o = GetMonitorPosition(m);
        if (x >= (int) o.x && y >= (int) o.y
            && x < (int) o.x + GetMonitorWidth(m)
            && y < (int) o.y + GetMonitorHeight(m))
            return 1;
    }
    return 0;
}

// ---- main ------------------------------------------------------------------

// Parsed command-line configuration. parse_args() fills this; main() reads it.
typedef struct {
    const char *db_path;    // --db=, else NULL for the default store
    const char *file_path;  // --file, else NULL to list the DB's experiments
    int         list_only;  // --list
    int         rebuild;    // --rebuild-cache
} mv_args_t;

// Option column width: the widest label below ("--rebuild-cache") + a small
// margin. See src/cli/argparse.h for the parse_args convention.
#define OPTW 17

// Parse argv into *a (help == HELP_OFF), or print one right-aligned help line
// per option and return (help != HELP_OFF). Each option is one self-contained
// block whose test carries "|| help", so help mode falls through and prints
// them all.
static int parse_args(mv_args_t *a, int argc, char **argv, int help)
{
    int ntokens = help ? 1 : argc - 1;
    for (int t = 0; t < ntokens; ++t) {
        const char *arg = help ? "" : argv[t + 1];
        int matched = 0;

        if (strcmp(arg, "--help") == 0 || help) {
            if (help) parse_help_line(OPTW, "--help", "show this help, with the key-binding reference, and exit");
            else { parse_args(a, argc, argv, HELP_BRIEF); return PARSE_HELP; }
            matched = 1;
        }
        if (strncmp(arg, "--db=", 5) == 0 || help) {
            if (help) parse_help_line(OPTW, "--db=<path>", "packet DB path (default $SSO_PACKET_DB, else <root>/packet_db.sqlite)");
            else a->db_path = arg + 5;
            matched = 1;
        }
        // A filename option takes the space form (--file <path>) so the shell
        // expands ~ and TAB-completes the path; the --file=<path> spelling is
        // rejected with a hint, as simple_sat_ops does for its own.
        if (strcmp(arg, "--file") == 0 || help) {
            if (help) parse_help_line(OPTW, "--file <path>", "show this one MPI science-data file (or bench recording) instead of the DB's experiments");
            else {
                // arg is argv[t + 1]; its value is the next token,
                // argv[t + 2]. Consume it and step t past it.
                if (t + 2 >= argc) {
                    fprintf(stderr, "mpi_viewer: --file: missing <path>\n");
                    return PARSE_ERROR;
                }
                a->file_path = argv[t + 2];
                ++t;
            }
            matched = 1;
        }
        if (strncmp(arg, "--file=", 7) == 0) {
            fprintf(stderr,
                "mpi_viewer: --file=<path> is not accepted; "
                "use `--file <path>` (TAB-completes the filename)\n");
            return PARSE_ERROR;
        }
        if (strcmp(arg, "--list") == 0 || help) {
            if (help) parse_help_line(OPTW, "--list", "print what each experiment reconstructed to and exit, no window");
            else a->list_only = 1;
            matched = 1;
        }
        if (strcmp(arg, "--rebuild-cache") == 0 || help) {
            if (help) parse_help_line(OPTW, "--rebuild-cache", "rebuild the cached older recordings from the whole DB (as shift-F5)");
            else a->rebuild = 1;
            matched = 1;
        }
        if ((strcmp(arg, "-V") == 0 || strcmp(arg, "--version") == 0) || help) {
            if (help) parse_help_line(OPTW, "-V, --version", "print version and exit");
            // -V is handled in main via sso_version_handle before parsing.
            matched = 1;
        }

        if (!matched && !help) {
            fprintf(stderr, "mpi_viewer: unknown option '%s' (try --help)\n", arg);
            return PARSE_ERROR;
        }
    }
    // The notes and key-binding reference, after the option lines.
    if (help) {
        printf("\nInspect MPI science imagery reconstructed from the packet DB. The\n"
               "left panel lists MPI experiments, newest first; F5 re-reads the DB.\n"
               "Recordings that started more than a week ago come out of a cache in\n"
               "~/.cache/simple_sat_ops/ and are rebuilt only by shift-F5 or\n"
               "--rebuild-cache; the viewer says when the DB has newer downloads\n"
               "of them than the cache.\n"
               "\n"
               "Given --file -- a file mpi_reconstruct wrote, or a science file\n"
               "straight off the satellite -- it shows that one file instead of the\n"
               "DB's experiments, and F5 re-reads the file; the cache is not used.\n"
               "The DB (--db, else the default) is then only read for the globe's\n"
               "TLEs and attitudes. A file records no missing bytes, so every byte\n"
               "counts as received and d has nothing to re-download. A bench\n"
               "recording from the MPI's ground-support equipment\n"
               "(FrontierSat_<time>Z.bin) works too, at whatever pixel range it\n"
               "was taken with, timed by the bench clock and with no orbit drawn.\n"
               "\n"
               "Keys (F1 in the viewer shows every one of them):\n"
               "  shift-Left/Right  step a frame at a time instead of an image,\n"
               "             dimming the rest of the image; shift-Space plays that way\n"
               "  F2         fine stepping: the arrows and Space go a frame at a time\n"
               "             without shift\n"
               "  b          show the cleaned imagery -- the instrument's own background\n"
               "             subtraction undone, every frame detrended across its own\n"
               "             edge pixels, and a sliding local background put in place\n"
               "             of the instrument's\n"
               "  shift-B    while cleaning is on, stop after an earlier one of those steps\n"
               "  shift-K    after the first step, take off the night reference background\n"
               "             (dark frames in the Earth's shadow, one per integration period)\n"
               "             instead of the local one; turns cleaning on if it was off\n"
               "  n          how many images the sliding background is taken over\n"
               "  e          combine those images by median or mean\n"
               "  p          plots under the whereogram, on its time axis: each frame's\n"
               "             first moment across the strip, and roll, pitch and yaw when\n"
               "             the recording has an attitude\n"
               "  [ and ]    move the threshold the first moment is taken over (2000 DN\n"
               "             to start), 50 DN a press, 500 with shift\n"
               "  wheel      over the first-moment strip, zoom its range in and out about\n"
               "             the pointer (+-10 px about zero to start); a right click on\n"
               "             it puts that back\n"
               "  h          hide the aux panel, giving its height to the whereogram and\n"
               "             the plots\n"
               "  d          write the selected experiment's missing data as re-download\n"
               "             telecommands, for simple_sat_ops --tc-file\n"
               "  t          tag the experiment on show as a favourite\n"
               "  shift-T    show the favourites only\n"
               "  g          put the globe back to the whole Earth on the whole track\n"
               "  F5         re-read the DB (or the file)\n"
               "  shift-F5   re-read the DB and rebuild the cached recordings too\n"
               "\n"
               "Under the list is the lit Earth with the recording's ground track on\n"
               "it, from the DB's own TLEs; drag it to turn it and scroll over it to\n"
               "zoom. A two-finger press and slide turns it about the satellite\n"
               "instead of about its own middle.\n"
               "\n"
               "Which experiment was open, where the playhead sat, every view\n"
               "setting and the favourites are kept in\n"
               "~/.local/state/simple_sat_ops/mpi_viewer.state and picked up next\n"
               "time; delete that file to come back up on the defaults. A recording\n"
               "whose colour map, scale, DN window, zoom, steps/sweep or cleaning\n"
               "was changed keeps them, and gets them back when it is opened again.\n");
    }
    return help ? PARSE_HELP : PARSE_OK;
}

int main(int argc, char **argv)
{
    if (sso_version_handle(argc, argv, "mpi_viewer")) return 0;

    mv_args_t args = {0};
    switch (parse_args(&args, argc, argv, HELP_OFF)) {
        case PARSE_HELP:  return 0;   // help already printed to stdout
        case PARSE_ERROR: return 1;   // message already printed to stderr
    }
    const char *db_arg = args.db_path;
    const char *file_arg = args.file_path;
    int list_only = args.list_only;
    int rebuild = args.rebuild;

    char db_default[1024];
    const char *db_path = db_arg;
    if (db_path == NULL) {
        if (packet_db_default_path(db_default, sizeof db_default) == 0)
            db_path = db_default;
        else if (file_arg == NULL) {
            fprintf(stderr, "mpi_viewer: no DB path (set $SSO_PACKET_DB or pass --db=)\n");
            return 1;
        }
        // With a file to show, the DB is only for the globe; without one the
        // globe just has no track.
    }

    if (file_arg != NULL)
        fprintf(stderr, "mpi_viewer: reading MPI science data from %s ...\n", file_arg);
    else
        fprintf(stderr, "mpi_viewer: reconstructing MPI experiments from %s ...\n", db_path);
    experiment_t *exps = NULL;
    load_note_t note;
    int nexp = load_file_or_db(file_arg, db_path, rebuild, &exps, &note);
    if (nexp == 0) {
        if (file_arg == NULL)
            fprintf(stderr, "mpi_viewer: no MPI science-data experiments found.\n");
        return 1;
    }
    fprintf(stderr, "mpi_viewer: %d MPI experiment%s", nexp, nexp == 1 ? "" : "s");
    if (note.from_cache > 0) fprintf(stderr, ", %d of them from the cache", note.from_cache);
    fprintf(stderr, ".\n");
    char newer[160];
    newer_note(&note, newer, sizeof newer);
    if (newer[0]) fprintf(stderr, "mpi_viewer: %s.\n", newer);

    if (list_only) {
        for (int k = 0; k < nexp; k++) {
            const experiment_t *e = &exps[k];
            printf("%s UTC  %s  (%.1f min)\n", e->utc,
                   e->sat_path[0] ? e->sat_path
                   : e->src_file[0] ? "(local file)" : "(file not in the command log)",
                   (e->t_end_ms - e->t_start_ms) / 60000.0);
            if (e->src_file[0] != '\0') printf("  read from : %s\n", e->src_file);
            printf("  file      : %ld bytes (%s)\n", e->size,
                   e->bench ? "its frames, bench record headers taken out"
                   : e->src_file[0] != '\0' ? "length of the file on disk"
                   : e->size_from_log
                       ? (e->size_exact ? "satellite-reported length"
                                        : "satellite-reported minimum")
                       : "largest offset received -- a lower bound");
            printf("  recovered : %ld bytes (%.1f%%), %ld missing\n",
                   e->recovered, 100.0 * (double) e->recovered / (double) e->size,
                   e->size - e->recovered);
            printf("  unverified: %ld bytes from packets whose CRC failed\n", e->unverified);
            // The pixel range is commanded, so say what this recording's was.
            {
                int first = -1;
                for (int f = 0; f < e->nframes && first < 0; f++)
                    if (!e->fr_bad[f]) first = e->fr_bytes[(long) f * e->stride + 16];
                if (first >= 0)
                    printf("  pixels    : %d a frame, %d .. %d (%d-byte frames)\n",
                           e->npix, first, first + e->npix - 1, e->stride);
                else
                    printf("  pixels    : %d a frame (%d-byte frames)\n", e->npix, e->stride);
            }
            printf("  frames    : %d", e->nframes);
            int nunver = 0, nbad = 0;
            for (int f = 0; f < e->nframes; f++) {
                if (e->fr_unver[f]) nunver++;
                if (e->fr_bad[f]) nbad++;
            }
            if (nunver > 0) printf(" (%d touch unverified bytes)", nunver);
            if (nbad > 0) printf(", %d dropped (their own CRC fails, or cut short)", nbad);
            printf("\n");
            int nspl = 0, nspl_kept = 0;
            for (int f = 0; f < e->nframes; f++) {
                if (!e->fr_spliced[f]) continue;
                nspl++;
                if (!e->fr_bad[f]) nspl_kept++;
            }
            if (nspl > 0)
                printf("  rejoined  : %d frame(s) with a JSON marker cut out, %d kept, "
                       "%d dropped (incomplete or failed CRC)\n",
                       nspl, nspl_kept, nspl - nspl_kept);
            if (e->dropped > 0)
                printf("  dropped   : %ld packet(s) with an off-grid or past-the-end offset\n",
                       e->dropped);
        }
        free_experiments(exps, nexp);
        return 0;
    }

    view_t v = {0};
    v.zoom = 8; v.ips = 8.0f;
    v.scale_mode = SCALE_AUTO_IMAGE;
    v.dn_min = 1800; v.dn_max = 2300;
    v.clean_win = 5;
    v.clean_step = CLEAN_FULL;
    v.cur_col = -1;
    v.mom_thr = MOMENT_THR_DEFAULT;
    v.mom_range = MOMENT_RANGE_DEFAULT;

    // What the last session left, over those defaults. The view settings have
    // to be in place before the experiment is selected, since the scan period
    // and the cleaning stage are what select_experiment builds from; the
    // playhead has to wait until after it, because selecting an experiment
    // rewinds it to the first image.
    geom_t geom = { .w = WIN_W_DEFAULT, .h = WIN_H_DEFAULT };
    globe_t globe = {0};
    globe.zoom = 1.0;
    char sel_utc[24] = "";
    favs_t fv;
    memset(&fv, 0, sizeof fv);
    // The settings each recording keeps, and those the one on show opened with,
    // which is how a change made to it is noticed.
    rec_views_t recs = {0};
    rec_view_t opened = {0};
    load_state(&v, sel_utc, sizeof sel_utc, &geom, &globe, &fv, &recs);
    int saved_img = v.img_pos, saved_play = v.playing, saved_col = v.cur_col;
    // The rows the list shows: every experiment, or only the favourites. A
    // favourites-only list with none of them in this database shows them all.
    int *rows = (int *) malloc((size_t) nexp * sizeof(int));
    if (rows == NULL) { fprintf(stderr, "mpi_viewer: out of memory\n"); return 1; }
    int nrows = build_rows(exps, nexp, &fv, fv.only, rows);
    if (nrows == 0) {
        fv.only = 0;
        nrows = build_rows(exps, nexp, &fv, 0, rows);
    }
    int resumed = find_experiment(exps, nexp, sel_utc);
    if (resumed >= 0 && row_of(rows, nrows, resumed) < 0) resumed = -1;
    v.sel = rows[0];
    if (resumed >= 0) v.sel = resumed;
    // A saved globe view belongs to the experiment it was saved for. Opening on
    // a different one frames that one's own track instead.
    else globe.keep_view = 0;

    // The element sets the globe propagates, and the attitudes the extended
    // beacons and the ADCS's SD-card logs carry, for drawing which way the
    // satellite was facing as the recording ran. The MPI is run out of sight
    // of the ground stations, so a log that spans the recording is usually the
    // only record of it. With --file and no DB there are none. Both are read
    // ahead of the experiment being selected: the night reference background
    // is measured with them, and cleaning may already be asking for it.
    if (db_path == NULL || globe_load_tles(db_path) == 0)
        fprintf(stderr, "mpi_viewer: no FrontierSat TLEs in the DB; "
                        "the globe will show no ground track\n");
    if (db_path != NULL) beacon_attitude_load(db_path, MPI_ATTITUDE_CACHE_NAME, rebuild);
    refset_t ref;
    build_reference(&ref, exps, nexp);
    v.ref = &ref;
    for (int i = 0; i < ref.n; i++) {
        const refbg_t *m = &ref.m[i];
        if (m->nframes == 0) continue;
        fprintf(stderr, "mpi_viewer: night reference background, integration period %d: "
                        "%d frames from %d recording%s, temperature %.0f .. %.0f, worst "
                        "30 s %.1f DN rms off the fit, level drift %.4f DN a frame.\n",
                m->intper, m->nframes, m->nrec, m->nrec == 1 ? "" : "s",
                m->tmin, m->tmax, m->worst_rms, m->level_per_frame);
    }
    switch_experiment(&v, &recs, &opened, NULL, &exps[v.sel]);
    if (resumed >= 0) {
        v.img_pos = saved_img >= v.n_img ? (v.n_img ? v.n_img - 1 : 0) : saved_img;
        v.playing = saved_play;
        if (saved_col >= 0) v.cur_col = saved_col < v.ncols ? saved_col : v.ncols - 1;
        fprintf(stderr, "mpi_viewer: resuming %s UTC at image %d of %d.\n",
                exps[v.sel].utc, v.img_pos + 1, v.n_img);
    }

    SetTraceLogLevel(LOG_NONE);
    // HIGHDPI draws at the screen's own resolution on a Retina display, where
    // without it the window is drawn at half that and stretched, and every
    // edge of the text with it. Positions and sizes stay in window points.
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_HIGHDPI);
    InitWindow(geom.w, geom.h, "mpi_viewer");
    if (geom.has_pos && position_on_a_monitor(geom.x, geom.y))
        SetWindowPosition(geom.x, geom.y);
    SetTargetFPS(60);
    g_ui_font_loaded = load_ui_font();
    // The globe panel draws its labels with the same font.
    globe_set_font(g_ui_font, g_ui_font_loaded, g_ui_font_spacing);

    // A fixed texture holding the image rotated 90 CW: the scan rows become
    // columns (width MAX_FPI) and the pixels become rows (height MAX_NPIX). We
    // fill the top-left fpi x npix region and let raylib scale it with
    // nearest-neighbour (POINT) filtering. Full colour rather than grey so the
    // colour map applies here as well as to the whereogram.
    Color imgbuf[MAX_FPI * MAX_NPIX] = {0};
    Image gimg = { .data = imgbuf, .width = MAX_FPI, .height = MAX_NPIX,
                   .mipmaps = 1, .format = PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 };
    Texture2D tex = LoadTextureFromImage(gimg);
    SetTextureFilter(tex, TEXTURE_FILTER_POINT);

    const int LEFT_W = 340;
    const int row_h = 44, list_top = 40;

    // The globe under the experiment list. The map and the element sets are
    // read once here; the track itself is built the first time round the loop,
    // when the experiment on screen is settled.
    globe_load_map(&globe, "mpi_viewer");

    // Where the experiment list is scrolled to, in pixels. Scrolling is the
    // reader's, not the selection's: the list is pulled back to the selected
    // row only when the selection itself moves.
    float list_px = 0.0f;
    int   last_sel = -1;   // so a resumed selection below the fold scrolls into view

    // Per-key autorepeat timers for the arrow keys and j/k (files + image
    // scrubber) and the manual DN-range keys.
    float rep_up = 0, rep_down = 0, rep_left = 0, rep_right = 0, rep_j = 0, rep_k = 0;
    float rep_z = 0, rep_x = 0, rep_c = 0, rep_v = 0;
    float rep_lb = 0, rep_rb = 0;

    // Outcome of the last d export, shown for a few seconds.
    char  status[200] = "";
    float status_left = 0.0f;

    // The key reference dialog (F1) is up.
    int help_open = 0;

    // The whereogram: one texture column per run of frames, npix rows, rebuilt
    // when the experiment, the colour map, the scale, the stretch on show or
    // the panel width change.
    Color    *cov_pix = NULL;
    Texture2D cov_tex = {0};
    // cov_h is the pixel rows it was built for, which a bench file can change.
    int cov_w = 0, cov_h = 0, cov_valid = 0;
    unsigned cov_sig = 0;
    unsigned char *wg_missing = NULL;   // per column: some of its bytes never came down, or a frame was dropped
    // How much of the recording the whereogram shows, in frame-sized slots:
    // 0 for all of it, else the stretch the wheel has zoomed in on, centred on
    // the playback head from wg_q0. Zooming is per experiment, so picking
    // another one (wg_sel) goes back out to the whole of it.
    long wg_span = 0, wg_q0 = 0;
    int wg_sel = -1;
    // A drag zooms to the stretch it covered and pins it there: the stretch
    // then stays put rather than following the playback head, until the head
    // runs off it. Each drag zoom pushes the view it left onto wg_stack, and a
    // right click pops one back, or goes out to the whole recording once the
    // stack is empty.
    typedef struct { long span, q0; int pinned; } wg_view_t;
    wg_view_t wg_stack[WG_ZOOM_STACK];
    int wg_depth = 0, wg_pinned = 0;
    // Set while a press that began on the whereogram is held, so it keeps
    // control until the button is let go -- and a press that began anywhere
    // else never takes it: WG_DRAG_ZOOM for a plain drag, which marks out a
    // stretch to zoom to; WG_DRAG_MEASURE for a shift-drag, which scrubs and
    // measures. cov_anchor is the byte the press landed on, which both measure
    // from, and cov_press_x where on screen it landed. cov_zoom_now is raised
    // for one frame when a zoom drag is let go.
    int cov_drag = 0, cov_zoom_now = 0, cov_press_x = 0;
    long cov_anchor = 0;
    // The plots' data: every frame's first moment and the recording's clock
    // against its bytes, rebuilt with the whereogram when what it shows
    // changes, and on their own when the threshold does.
    double *mom = NULL;
    int mom_n = -1, mom_valid = 0;
    unsigned mom_sig = 0;
    timeline_t tline = {0};

    while (!WindowShouldClose()) {
        experiment_t *s = &exps[v.sel];
        check_font_scale();

        // ---- the left column: the experiment list above, the globe below ----
        // Worked out before the input, since a press on the globe and a press
        // on the list are told apart by where the two panels are. A window too
        // short to hold the globe gives the whole column to the list.
        int col_bottom = GetScreenHeight() - FOOTER_H;
        int globe_h = GLOBE_PANEL_H;
        int room = col_bottom - list_top - 2 * row_h;
        if (globe_h > room) globe_h = room;
        if (globe_h < GLOBE_PANEL_MIN_H) globe_h = 0;
        int globe_y = col_bottom - globe_h;
        int list_h = (globe_h ? globe_y : col_bottom) - list_top;
        if (list_h < 0) list_h = 0;   // a window shorter than its own headings

        // ---- input ----
        // Letting the button go ends a whereogram drag, and a zoom drag zooms
        // as it ends. Checked here rather than beside the panel itself, which
        // is not drawn at all in a window too small for it -- a drag must not
        // survive that.
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
            cov_zoom_now = cov_drag == WG_DRAG_ZOOM;
            cov_drag = 0;
        }

        // F1 opens and closes the key reference, and Esc closes it too -- so
        // while it is open Esc stops being the key that quits the viewer. The
        // keys go on working behind it; the mouse is held back, so a press on
        // the dialog does not land on the list or the whereogram under it.
        if (IsKeyPressed(KEY_F1)) help_open = !help_open;
        else if (help_open && IsKeyPressed(KEY_ESCAPE)) help_open = 0;
        SetExitKey(help_open ? KEY_NULL : KEY_ESCAPE);

        // The globe takes its own drags and its own wheel, so scrolling over it
        // zooms rather than running the list underneath it.
        if (globe_h > 0 && !help_open) globe_input(&globe, 0, globe_y, LEFT_W, globe_h);

        // The experiment list: the wheel scrolls it, a press picks a row.
        {
            Vector2 m = GetMousePosition();
            int over = !help_open && m.x >= 0 && m.x < LEFT_W && m.y >= list_top
                       && m.y < list_top + list_h;
            if (over) list_px -= GetMouseWheelMove() * (float) row_h;
            if (over && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                int r = (int) ((m.y - (float) list_top + list_px) / (float) row_h);
                if (r >= 0 && r < nrows && rows[r] != v.sel) {
                    v.sel = rows[r];
                    switch_experiment(&v, &recs, &opened, s, &exps[v.sel]);
                    s = &exps[v.sel];
                }
            }
        }

        // Up and Down (or j and k) step through the rows on show, so with only
        // the favourites showing they skip from favourite to favourite. With
        // shift held, k is the night reference instead (below).
        int shifted_jk = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
        int srow = row_of(rows, nrows, v.sel);
        int go_down = key_repeat(KEY_DOWN, &rep_down) | (key_repeat(KEY_J, &rep_j) && !shifted_jk);
        int go_up   = key_repeat(KEY_UP, &rep_up)     | (key_repeat(KEY_K, &rep_k) && !shifted_jk);
        if (go_down && srow < nrows - 1) { v.sel = rows[srow + 1]; switch_experiment(&v, &recs, &opened, s, &exps[v.sel]); s = &exps[v.sel]; }
        if (go_up   && srow > 0)         { v.sel = rows[srow - 1]; switch_experiment(&v, &recs, &opened, s, &exps[v.sel]); s = &exps[v.sel]; }
        // Left and Right step an image at a time. With shift held, or with
        // fine stepping on (F2), they step a frame at a time instead, and the
        // frame they are on stands out in the image. Stepping a whole image
        // again lets go of the frame.
        int shifted_lr = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
        int by_frame = v.fine || shifted_lr;
        if (key_repeat(KEY_RIGHT, &rep_right)) {
            if (by_frame) step_frame(&v, +1, 0);
            else { if (v.img_pos < v.n_img - 1) v.img_pos++; v.cur_col = -1; }
        }
        if (key_repeat(KEY_LEFT, &rep_left)) {
            if (by_frame) step_frame(&v, -1, 0);
            else { if (v.img_pos > 0) v.img_pos--; v.cur_col = -1; }
        }
        // Space starts playback the same way: a frame at a time with shift or
        // fine stepping, else an image at a time. Pausing leaves the frame
        // where it stopped.
        if (IsKeyPressed(KEY_SPACE)) {
            v.playing = !v.playing;
            if (v.playing) {
                if (!by_frame) v.cur_col = -1;
                else if (v.cur_col < 0) v.cur_col = 0;
            }
        }
        if (IsKeyPressed(KEY_F2)) {
            v.fine = !v.fine;
            v.cur_col = !v.fine ? -1 : v.cur_col >= 0 ? v.cur_col : 0;
        }
        if (IsKeyPressed(KEY_COMMA)  && v.ips > 1.0f)  v.ips -= 1.0f;
        if (IsKeyPressed(KEY_PERIOD) && v.ips < 60.0f) v.ips += 1.0f;
        if (IsKeyPressed(KEY_F)) {
            v.fpi_override = v.fpi_override == 0 ? 8 : v.fpi_override == 8 ? 16 : 0;
            apply_scan(&v, s);
            rebuild_image_list(&v, s);
            if (v.cur_col >= v.ncols) v.cur_col = v.ncols - 1;
            // Cleaning is built on the images and on which frame of each is the
            // 0 V one, so a different scan period rebuilds it.
            if (v.clean_stage != CLEAN_OFF) set_clean(&v, s, v.clean_stage);
            cov_valid = 0;
        }
        // b turns cleaning on and off, coming back on at whichever step it was
        // left showing. shift-B moves between the steps -- the instrument's own
        // subtraction undone, then every frame detrended across its own edges,
        // then the sliding local background taken off as well -- and is ignored
        // with cleaning off, there being no step to pick then.
        if (IsKeyPressed(KEY_B)) {
            int shifted = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            int want = -1;
            if (!shifted) {
                want = v.clean_stage == CLEAN_OFF ? v.clean_step : CLEAN_OFF;
            } else if (v.clean_stage != CLEAN_OFF) {
                // The reference background is one step after step 1, not two.
                if (v.clean_ref)
                    v.clean_step = v.clean_step == CLEAN_STEP1 ? CLEAN_FULL : CLEAN_STEP1;
                else
                    v.clean_step = v.clean_step + 1 >= CLEAN_STAGES ? CLEAN_STEP1
                                                                   : v.clean_step + 1;
                want = v.clean_step;
            }
            if (want >= 0) {
                if (!set_clean(&v, s, want)) {
                    if (v.clean_ref)
                        reference_refusal(v.ref, s, status, sizeof status);
                    else
                        snprintf(status, sizeof status,
                                 "nothing to clean: no background frames in this experiment");
                    status_left = 6.0f;
                }
                cov_valid = 0;
            }
        }
        // shift-K switches what follows step 1: the local cleaning (steps 2
        // and 3) or the night reference background, and turns cleaning on if
        // it was off. (Plain k steps up the list.) An experiment the reference
        // does not cover stays as it was, and the status line says why: no
        // reference for its integration period or pixel range (naming them),
        // or its recordings not loaded.
        if (IsKeyPressed(KEY_K) && shifted_jk) {
            int was_ref = v.clean_ref, was_stage = v.clean_stage;
            v.clean_ref = !v.clean_ref;
            int want = v.clean_stage == CLEAN_OFF ? v.clean_step : v.clean_stage;
            if (v.clean_ref && want == CLEAN_STEP2) want = CLEAN_FULL;
            if (set_clean(&v, s, want)) {
                snprintf(status, sizeof status, "%s",
                         v.clean_ref ? "cleaning: step 1 + the night reference background"
                                     : "cleaning: steps 1-3, the local background");
            } else {
                if (v.clean_ref)
                    reference_refusal(v.ref, s, status, sizeof status);
                else
                    snprintf(status, sizeof status,
                             "nothing to clean: no background frames in this experiment");
                v.clean_ref = was_ref;
                set_clean(&v, s, was_stage);
            }
            status_left = 6.0f;
            cov_valid = 0;
        }
        // n: how many images the sliding background is taken over.
        if (IsKeyPressed(KEY_N)) {
            v.clean_win = v.clean_win >= CLEAN_WIN_MAX ? 1 : v.clean_win + 2;
            if (v.clean_stage != CLEAN_OFF) set_clean(&v, s, v.clean_stage);
            cov_valid = 0;
        }
        // e: how those images are combined into the estimate.
        if (IsKeyPressed(KEY_E)) {
            v.clean_mean = !v.clean_mean;
            if (v.clean_stage != CLEAN_OFF) set_clean(&v, s, v.clean_stage);
            cov_valid = 0;
        }
        // t tags or untags the experiment on show as a favourite; shift-T
        // switches the list between every experiment and the favourites only.
        // With only the favourites showing, untagging one takes it off the
        // list, so the selection moves to the row that slid into its place --
        // and untagging the last one goes back to the whole list rather than
        // to an empty one.
        int favs_changed = 0;
        if (IsKeyPressed(KEY_T)) {
            int shifted = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            int want_only = fv.only;
            if (shifted) {
                want_only = !fv.only;
                if (want_only && build_rows(exps, nexp, &fv, 1, rows) == 0) {
                    snprintf(status, sizeof status,
                             "no favourites yet -- t tags the experiment on show");
                    want_only = 0;
                } else {
                    snprintf(status, sizeof status, want_only ? "showing the favourites only"
                                                              : "showing every experiment");
                    favs_changed = 1;
                }
            } else {
                int k = fav_find(&fv, s->utc);
                if (k >= 0) {
                    memmove(fv.fav[k], fv.fav[k + 1], (size_t) (fv.nfav - k - 1) * sizeof fv.fav[0]);
                    fv.nfav--;
                    snprintf(status, sizeof status, "taken off the favourites");
                    favs_changed = 1;
                } else if (fv.nfav < MAX_FAVOURITES) {
                    snprintf(fv.fav[fv.nfav++], sizeof fv.fav[0], "%s", s->utc);
                    snprintf(status, sizeof status, "added to the favourites");
                    favs_changed = 1;
                } else {
                    snprintf(status, sizeof status, "favourites full (%d)", MAX_FAVOURITES);
                }
            }
            fv.only = want_only;
            nrows = build_rows(exps, nexp, &fv, fv.only, rows);
            if (nrows == 0) {
                fv.only = 0;
                nrows = build_rows(exps, nexp, &fv, 0, rows);
                snprintf(status, sizeof status, "no favourites left; showing every experiment");
            }
            // Switching to the favourites from one that is not opens the
            // newest of them; untagging moves to the row below.
            if (row_of(rows, nrows, v.sel) < 0) {
                v.sel = rows[shifted ? 0 : srow < nrows ? srow : nrows - 1];
                switch_experiment(&v, &recs, &opened, s, &exps[v.sel]);
                s = &exps[v.sel];
            }
            last_sel = -1;
            status_left = 6.0f;
        }
        if (IsKeyPressed(KEY_S)) { v.zoom = v.zoom == 2 ? 4 : v.zoom == 4 ? 8 : v.zoom == 8 ? 16 : 2; }
        if (IsKeyPressed(KEY_A)) v.scale_mode = (v.scale_mode + 1) % 3;
        if (IsKeyPressed(KEY_D)) {
            if (s->src_file[0] != '\0')
                snprintf(status, sizeof status,
                         "a file on disk does not say which bytes never came down; "
                         "run mpi_reconstruct for re-download commands");
            else
                export_redownload(s, db_path, status, sizeof status);
            status_left = 8.0f;
        }
        if (IsKeyPressed(KEY_R)) v.scale_mode = SCALE_AUTO_IMAGE;
        if (v.scale_mode == SCALE_MANUAL) {
            int step = IsKeyDown(KEY_LEFT_SHIFT) ? 500 : 100;
            if (key_repeat(KEY_Z, &rep_z)) v.dn_min -= step;
            if (key_repeat(KEY_X, &rep_x)) v.dn_min += step;
            if (key_repeat(KEY_C, &rep_c)) v.dn_max -= step;
            if (key_repeat(KEY_V, &rep_v)) v.dn_max += step;
            if (v.dn_min < 0) v.dn_min = 0;
            if (v.dn_max > 65535) v.dn_max = 65535;
            if (v.dn_max <= v.dn_min) v.dn_max = v.dn_min + 1;
        }
        // F5: re-read the DB and rebuild the experiment list, preserving the
        // current selection, image position and view settings where possible.
        // Shift-F5 rebuilds the cached recordings too, and the cache with them.
        if (IsKeyPressed(KEY_F5)) {
            int full = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            int save_img = v.img_pos, save_play = v.playing, save_col = v.cur_col;
            experiment_t *ne = NULL;
            load_note_t nnote;
            int nn = load_file_or_db(file_arg, db_path, full, &ne, &nnote);
            int *nr = nn > 0 ? (int *) realloc(rows, (size_t) nn * sizeof(int)) : NULL;
            if (nr != NULL) {
                // Stay on the same experiment, found by its start time: a new
                // one at the top of the list moves every row below it down one.
                char keep[24];
                snprintf(keep, sizeof keep, "%s", exps[v.sel].utc);
                rec_view_remember(&recs, &v, &exps[v.sel], &opened);
                free_experiments(exps, nexp);
                exps = ne; nexp = nn;
                rows = nr;
                nrows = build_rows(exps, nexp, &fv, fv.only, rows);
                if (nrows == 0) {
                    fv.only = 0;
                    nrows = build_rows(exps, nexp, &fv, 0, rows);
                }
                v.sel = find_experiment(exps, nexp, keep);
                int same = v.sel >= 0 && row_of(rows, nrows, v.sel) >= 0;
                if (!same) v.sel = rows[0];
                last_sel = -1;
                // The element sets, the attitudes and the night reference
                // measured with them, ahead of the cleaning that uses it.
                if (db_path != NULL) {
                    globe_load_tles(db_path);
                    beacon_attitude_load(db_path, MPI_ATTITUDE_CACHE_NAME, full);
                }
                build_reference(&ref, exps, nexp);
                switch_experiment(&v, &recs, &opened, NULL, &exps[v.sel]);
                if (same) {
                    if (save_img >= v.n_img) save_img = v.n_img ? v.n_img - 1 : 0;
                    v.img_pos = save_img;
                    v.playing = save_play;
                    v.cur_col = save_col < v.ncols ? save_col : v.ncols - 1;
                }
                s = &exps[v.sel];
                cov_valid = 0;   // the reloaded experiment needs a fresh whereogram
                globe.track_key[0] = '\0';   // and a fresh ground track
                note = nnote;
                newer_note(&note, newer, sizeof newer);
                if (file_arg != NULL)
                    snprintf(status, sizeof status, "re-read %s", GetFileName(file_arg));
                else
                    snprintf(status, sizeof status, "%s: %d experiment%s",
                             full ? "rebuilt from the whole DB" : "reloaded",
                             nexp, nexp == 1 ? "" : "s");
                status_left = 6.0f;
            } else if (ne != NULL) {
                free_experiments(ne, nn);
            }
        }
        // The favourites are written as they change, so a killed window keeps
        // them; the rest of the state goes with them, as it stands now.
        if (favs_changed) {
            Vector2 wp = GetWindowPosition();
            geom.x = (int) wp.x; geom.y = (int) wp.y;
            geom.w = GetScreenWidth(); geom.h = GetScreenHeight();
            rec_view_remember(&recs, &v, s, &opened);
            if (save_state(&v, s, &geom, &globe, &fv, &recs) != 0)
                snprintf(status, sizeof status, "could not write the state file");
        }
        if (IsKeyPressed(KEY_M)) v.cmap = (v.cmap + 1) % N_CMAPS;
        // p: the plots under the whereogram. [ and ] move the threshold the
        // first moment is taken over, shift for coarse steps.
        if (IsKeyPressed(KEY_P)) v.plots = !v.plots;
        // h: the aux panel hidden, giving its height to the whereogram and the
        // plots.
        if (IsKeyPressed(KEY_H)) v.hide_aux = !v.hide_aux;
        {
            int step = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT) ? 500 : 50;
            if (key_repeat(KEY_LEFT_BRACKET, &rep_lb))  v.mom_thr -= step;
            if (key_repeat(KEY_RIGHT_BRACKET, &rep_rb)) v.mom_thr += step;
            if (v.mom_thr < 0) v.mom_thr = 0;
            if (v.mom_thr > 65535) v.mom_thr = 65535;
        }
        // g: the globe back to how it opens -- framed on the whole track, the
        // whole Earth in view -- from wherever turning and zooming left it.
        if (IsKeyPressed(KEY_G)) globe_reset_view(&globe);
        if (IsKeyPressed(KEY_Q)) break;
        if (status_left > 0.0f) status_left -= GetFrameTime();

        // A different experiment is a different orbit, a different piece of
        // ground track and a different Sun.
        // A bench recording was made on the ground, so it has no track: any
        // element set would be propagated to a time the satellite was not up.
        if (strcmp(globe.track_key, s->utc) != 0) {
            globe_set_track(&globe, s->utc, s->t_start_ms, s->t_end_ms);
            if (s->bench) {
                globe.ntrk = 0;
                globe.have_tle = 0;
                snprintf(globe.tle_note, sizeof globe.tle_note, "bench recording: no orbit");
            }
        }

        // Pull the list back to the selected row when the selection moves, and
        // keep whatever the reader scrolled to when it does not.
        if (v.sel != last_sel) {
            float want_top = (float) (row_of(rows, nrows, v.sel) * row_h);
            if (list_px > want_top) list_px = want_top;
            if (list_px < want_top + (float) row_h - (float) list_h)
                list_px = want_top + (float) row_h - (float) list_h;
            last_sel = v.sel;
        }
        float list_max = (float) (nrows * row_h - list_h);
        if (list_max < 0.0f) list_max = 0.0f;
        if (list_px > list_max) list_px = list_max;
        if (list_px < 0.0f) list_px = 0.0f;

        // ---- playback ----
        if (v.playing && v.n_img > 0) {
            v.accum += GetFrameTime();
            if (v.accum >= 1.0f / v.ips) {
                v.accum = 0;
                // With a frame picked out it plays a frame at a time, and the
                // speed is frames a second rather than images.
                if (v.cur_col >= 0) step_frame(&v, +1, 1);
                else {
                    v.img_pos++;
                    if (v.img_pos >= v.n_img) v.img_pos = 0;   // loop
                }
            }
        }

        // ---- resolve the current image and its DN window ----
        int lo = v.dn_min, hi = v.dn_max;
        if (v.scale_mode == SCALE_AUTO_SESSION) { lo = v.sess_min; hi = v.sess_max; }
        else if (v.scale_mode == SCALE_AUTO_IMAGE) {
            // An image holds one frame a column, so at most MAX_FPI of them.
            double vals[MAX_FPI * MAX_NPIX];
            long n = 0;
            for (int k = 0; k < s->nframes && n + s->npix <= MAX_FPI * MAX_NPIX; k++) {
                if (v.fr_img == NULL || v.fr_img[k] != v.img_pos) continue;
                if (!frame_shown(&v, s, k)) continue;
                for (int j = 0; j < s->npix; j++) vals[n++] = pix_val(&v, s, k, j);
            }
            auto_window(vals, n, &lo, &hi);
        }

        // ---- rasterise the image into the grayscale texture ----
        for (int q = 0; q < MAX_FPI * MAX_NPIX; q++) imgbuf[q] = MPI_BG;
        double frame_time = -1.0;
        int rep_frame = -1, cols_present = 0;
        // The frame in each column, for the dome-voltage table; -1 = none.
        int col_frame[MAX_FPI];
        for (int c = 0; c < MAX_FPI; c++) col_frame[c] = -1;
        for (int k = 0; k < s->nframes; k++) {
            if (v.fr_img == NULL || v.fr_img[k] != v.img_pos) continue;
            int col = col_of(&v, s, k);
            if (col < 0 || col >= v.ncols) continue;
            if (rep_frame < 0) rep_frame = k;
            if (col_frame[col] < 0) col_frame[col] = k;
            if (s->fr_ts[k] >= 0 && (frame_time < 0 || s->fr_ts[k] < frame_time)) frame_time = s->fr_ts[k];
            if (!frame_shown(&v, s, k)) continue;
            cols_present++;
            for (int j = 0; j < s->npix; j++) {
                double p = pix_val(&v, s, k, j);
                int g = p <= lo ? 0 : p >= hi ? 255 : (int) (255.0 * (p - lo) / (hi - lo));
                // Column = bias voltage (background left, most negative right); the
                // strip's first pixel at the bottom, so a positive first moment is
                // the spot moved up.
                imgbuf[(s->npix - 1 - j) * MAX_FPI + col] = cmap_color(v.cmap, (unsigned char) g);
            }
        }
        UpdateTexture(tex, imgbuf);
        // Stepping a frame at a time, the time on show and the globe's dot are
        // that frame's own, and the aux panel shows its aux.
        int cur_frame = v.cur_col >= 0 && v.cur_col < v.ncols ? col_frame[v.cur_col] : -1;
        if (cur_frame >= 0 && s->fr_ts[cur_frame] >= 0) frame_time = s->fr_ts[cur_frame];

        // ---- draw ----
        BeginDrawing();
        ClearBackground((Color){ 18, 18, 22, 255 });

        // left: experiment list
        DrawRectangle(0, 0, LEFT_W, GetScreenHeight(), (Color){ 28, 28, 34, 255 });
        draw_text(fv.only ? "Favourites" : "MPI experiments", 12, 10, 18, RAYWHITE);
        {
            const char *count = fv.only ? TextFormat("%d of %d", nrows, nexp)
                                        : TextFormat("%d run%s", nexp, nexp == 1 ? "" : "s");
            draw_text(count, LEFT_W - 12 - text_width(count, 12), 14, 12, GRAY);
        }
        // The rows are clipped to the list's own height rather than the
        // window's, so a row half off the bottom is cut at the globe's edge
        // instead of drawn over it.
        BeginScissorMode(0, list_top, LEFT_W, list_h);
        int first = (int) (list_px / (float) row_h);
        if (first < 0) first = 0;
        for (int r = first; r < nrows; r++) {
            int si = rows[r];
            int y = list_top + r * row_h - (int) list_px;
            if (y >= list_top + list_h) break;
            experiment_t *ss = &exps[si];
            if (si == v.sel) DrawRectangle(0, y, LEFT_W, row_h, (Color){ 44, 70, 110, 255 });
            double pct = 100.0 * (double) ss->recovered / (double) ss->size;
            draw_text(TextFormat("%s UTC", ss->utc), 10, y + 4, 15, si == v.sel ? RAYWHITE : LIGHTGRAY);
            // How long the MPI actually ran, right-justified on the date line.
            double mins = (ss->t_end_ms - ss->t_start_ms) / 60000.0;
            if (mins > 0) {
                const char *dur = TextFormat("%.1f min", mins);
                draw_text(dur, LEFT_W - 10 - text_width(dur, 12), y + 7, 12,
                          si == v.sel ? LIGHTGRAY : GRAY);
            }
            draw_text(TextFormat("%.0f KB  %.0f%%  %d frames",
                                 ss->size / 1024.0, pct, ss->nframes),
                      10, y + 23, 12, GRAY);
            if (fav_find(&fv, ss->utc) >= 0) draw_star(LEFT_W - 18, y + 29, 7, FAV_GOLD);
        }
        EndScissorMode();
        // A thumb down the right edge, only while there is more list than room.
        if (list_max > 0.0f) {
            float frac = (float) list_h / (float) (nrows * row_h);
            int th = (int) ((float) list_h * frac);
            if (th < 20) th = 20;
            int ty = list_top + (int) ((float) (list_h - th) * list_px / list_max);
            DrawRectangle(LEFT_W - 5, ty, 3, th, (Color){ 90, 90, 105, 255 });
        }

        // The globe, under the list.
        if (globe_h > 0) {
            double dot_ms = frame_time >= 0 ? frame_time : s->t_start_ms;
            // Which way the satellite was facing at the moment the
            // playback head is on: slerped between the extended beacons or
            // log records either side of it when they are close enough,
            // else the nearest one. Looked up every frame,
            // since the head moves through the recording; it is a bisect
            // over a few tens of thousands of moments, so it costs nothing.
            globe_attitude_t att = {0};
            beacon_attitude_at(dot_ms, BEACON_ATTITUDE_MAX_AGE_S, &att);
            globe_set_attitude(&globe, &att);
            globe_draw(&globe, 0, globe_y, LEFT_W, globe_h, dot_ms, "Ground track");
        }

        // Was any part of this image built from packets whose CRC failed?
        int img_unver = 0, img_unver_frames = 0, img_frames = 0;
        for (int k = 0; k < s->nframes; k++) {
            if (v.fr_img == NULL || v.fr_img[k] != v.img_pos) continue;
            img_frames++;
            if (s->fr_unver[k]) { img_unver = 1; img_unver_frames++; }
        }

        // right: title / time
        int rx = LEFT_W + 20, ry = 14;
        if (v.cur_col >= 0)
            draw_text(TextFormat("Image %d / %d   frame %d / %d", v.n_img ? v.img_pos + 1 : 0,
                                 v.n_img, v.cur_col + 1, v.ncols), rx, ry, 20, RAYWHITE);
        else
            draw_text(TextFormat("Image %d / %d", v.n_img ? v.img_pos + 1 : 0, v.n_img), rx, ry, 20, RAYWHITE);
        char tstr[48] = "no timestamp";
        if (frame_time >= 0) fmt_utc_ms(frame_time, tstr, sizeof tstr);
        draw_text(TextFormat("%s UTC", tstr), rx, ry + 26, 20, (Color){ 120, 220, 160, 255 });

        // the image
        int iy = ry + 64;
        // On screen the width is the bias-voltage columns, the height the pixels.
        int dw = v.ncols * v.zoom, dh = s->npix * v.zoom;
        Rectangle src = { 0, 0, (float) v.ncols, (float) s->npix };
        Rectangle dst = { (float) rx, (float) iy, (float) dw, (float) dh };
        DrawRectangleLines(rx - 1, iy - 1, dw + 2, dh + 2,
                           img_unver ? (Color){ 206, 150, 42, 255 } : (Color){ 70, 70, 80, 255 });
        DrawTexturePro(tex, src, dst, (Vector2){ 0, 0 }, 0.0f, WHITE);
        // Stepping a frame at a time, every column but the frame's own is
        // dimmed, so that one stands out, and a caret over the image marks it
        // -- the only mark when no frame came down for that column. Dimmed
        // rather than boxed, since a box at x2 zoom would hide half of each
        // neighbour.
        if (v.cur_col >= 0 && v.cur_col < v.ncols) {
            Color dim = { 18, 18, 22, 170 };
            int cx0 = rx + v.cur_col * v.zoom, cx1 = cx0 + v.zoom;
            if (cx0 > rx)      DrawRectangle(rx, iy, cx0 - rx, dh, dim);
            if (cx1 < rx + dw) DrawRectangle(cx1, iy, rx + dw - cx1, dh, dim);
            Vector2 tip = { (float) (cx0 + cx1) / 2.0f, (float) (iy - 3) };
            Vector2 tl = { tip.x - 5.0f, (float) (iy - 10) }, tr = { tip.x + 5.0f, (float) (iy - 10) };
            // Both windings, as draw_star does: raylib culls one of them.
            DrawTriangle(tip, tl, tr, RAYWHITE);
            DrawTriangle(tip, tr, tl, RAYWHITE);
        }

        // Beside the image, the dome voltage each of its frames was taken at,
        // one row per column, frame 1 at the top being the image's left
        // column: the commanded setpoint and the instrument's own measurement
        // of it (aux bytes 11-12 and 14-15). Both are read from the frame
        // BEFORE the one in the column, the same one-frame lag col_of places
        // the frame by: the measurement is stamped with the aux, by which time
        // the dome has moved on to the next setpoint, and it follows that
        // setpoint -- it reads about 3953 in every frame whose own aux says
        // 0 V and about 3921 at every other setpoint (07-21 and 08-09). col_of
        // has already checked that frame before is there and sound.
        int tx = rx + dw + 24, ty = iy;
        int tw_num = text_width("00", 13), tw_val = text_width("00000", 13);
        int tx_set = tx + tw_num + 16, tx_meas = tx_set + tw_val + 16;
        int tab_w = tx_meas + tw_val - tx;
        draw_text("Dome voltage", tx, ty, 15, RAYWHITE); ty += 20;
        draw_text("#", tx + tw_num - text_width("#", 12), ty, 12, GRAY);
        draw_text("set", tx_set + tw_val - text_width("set", 12), ty, 12, GRAY);
        draw_text("meas", tx_meas + tw_val - text_width("meas", 12), ty, 12, GRAY);
        ty += 17;
        for (int c = 0; c < v.ncols; c++, ty += 16) {
            if (c == v.cur_col) DrawRectangle(tx - 4, ty - 1, tab_w + 8, 16, (Color){ 44, 70, 110, 255 });
            const char *num = TextFormat("%d", c + 1);
            draw_text(num, tx + tw_num - text_width(num, 13), ty, 13, GRAY);
            if (col_frame[c] < 1) {
                draw_text("--", tx_set + tw_val - text_width("--", 13), ty, 13, GRAY);
                draw_text("--", tx_meas + tw_val - text_width("--", 13), ty, 13, GRAY);
                continue;
            }
            const uint8_t *pf = frame_at(s, col_frame[c] - 1);
            const char *set = TextFormat("%d", be16(pf, 11));
            draw_text(set, tx_set + tw_val - text_width(set, 13), ty, 13, LIGHTGRAY);
            const char *meas = TextFormat("%d", be16(pf, 14));
            draw_text(meas, tx_meas + tw_val - text_width(meas, 13), ty, 13, RAYWHITE);
        }

        // Under the image, or under the table when that runs longer.
        if (img_unver)
            draw_text(TextFormat("UNVERIFIED  %d of %d frames rest on packets whose CRC failed",
                                 img_unver_frames, img_frames),
                      rx, (iy + dh > ty ? iy + dh : ty) + 8, 14, (Color){ 206, 150, 42, 255 });

        // aux panel to the right of the image and its table
        int ax = tx + tab_w + 30;
        if (ax < LEFT_W + 360) ax = LEFT_W + 360;
        int ay = iy;
        // h hides all of this, and the whereogram and the plots move up into
        // the room it leaves.
        if (!v.hide_aux) {
            draw_text("Aux data", ax, ay, 18, RAYWHITE); ay += 26;
            int aux_frame = v.cur_col >= 0 ? cur_frame : rep_frame;
            if (aux_frame >= 0) {
                const uint8_t *f = frame_at(s, aux_frame);
                draw_text(TextFormat("frame counter : %d", be16(f, 4)),  ax, ay, 15, LIGHTGRAY); ay += 20;
                draw_text(TextFormat("temperature   : %d (raw ADC, signed)", frame_temp(f)), ax, ay, 15, LIGHTGRAY); ay += 20;
                draw_text(TextFormat("firmware ver  : %d", f[8]),        ax, ay, 15, LIGHTGRAY); ay += 20;
                draw_text(TextFormat("camera CCD ADC: %d", be16(f, 9)),  ax, ay, 15, LIGHTGRAY); ay += 20;
                draw_text(TextFormat("dome target V : %d", be16(f, 11)), ax, ay, 15, LIGHTGRAY); ay += 20;
                draw_text(TextFormat("scan index    : %d", f[13]),       ax, ay, 15, LIGHTGRAY); ay += 20;
                draw_text(TextFormat("dome ADC read : %d", be16(f, 14)), ax, ay, 15, LIGHTGRAY); ay += 20;
                draw_text(TextFormat("pixels        : %d .. %d", f[16], f[17]), ax, ay, 15, LIGHTGRAY); ay += 20;
                draw_text(TextFormat("integration   : %d", be16(f, 18)), ax, ay, 15, LIGHTGRAY); ay += 26;
            } else if (v.cur_col >= 0) {
                // As tall as the lines it stands in for, so the whereogram below
                // holds still while the frames are played through.
                draw_text("no frame in this column", ax, ay, 15, GRAY);
                ay += 8 * 20 + 26;
            } else { ay += 20; }
            draw_text(TextFormat("experiment    : %s UTC", s->utc), ax, ay, 15, LIGHTGRAY);
            if (fav_find(&fv, s->utc) >= 0) {
                const char *el = TextFormat("experiment    : %s UTC", s->utc);
                draw_star(ax + text_width(el, 15) + 12, ay + 8, 7, FAV_GOLD);
            }
            ay += 20;
            if (s->src_file[0] != '\0')
                draw_text(TextFormat("local file    : %s", GetFileName(s->src_file)),
                          ax, ay, 15, LIGHTGRAY);
            else
                draw_text(TextFormat("satellite file: %s", s->sat_path[0] ? s->sat_path : "unknown"),
                          ax, ay, 15, LIGHTGRAY);
            ay += 20;
            draw_text(TextFormat("targets/sweep : %d", v.n_targets), ax, ay, 15, LIGHTGRAY); ay += 20;
            draw_text(TextFormat("columns/image : %d %s  (filled %d)",
                                 v.ncols, v.fpi_override ? "(fixed)" : "(auto)", cols_present),
                      ax, ay, 15, LIGHTGRAY); ay += 20;
            draw_text(TextFormat("zoom          : x%d", v.zoom), ax, ay, 15, LIGHTGRAY); ay += 20;
            const char *sm = v.scale_mode == SCALE_AUTO_IMAGE ? "auto (image)"
                           : v.scale_mode == SCALE_AUTO_SESSION ? "auto (experiment)" : "manual";
            draw_text(TextFormat("color scale   : %s", sm), ax, ay, 15, LIGHTGRAY); ay += 20;
            draw_text(TextFormat("DN window     : %d .. %d", lo, hi), ax, ay, 15, LIGHTGRAY); ay += 20;
            draw_text(TextFormat("playback      : %s  %.0f %s/s%s", v.playing ? "PLAY" : "paused", v.ips,
                                 v.cur_col >= 0 ? "frames" : "img", v.fine ? "  (fine stepping, F2)" : ""),
                      ax, ay, 15, v.playing ? (Color){ 120, 220, 160, 255 } : GRAY); ay += 20;

            draw_text(TextFormat("colour map    : %s  (%d/%d)",
                                 g_cmaps[v.cmap].name, v.cmap + 1, N_CMAPS),
                      ax, ay, 15, LIGHTGRAY); ay += 20;

            // Cleaning: what is being shown, and what it was built from. The
            // background-estimate count and their spacing are the check that the
            // right frames were picked out -- the instrument runs them every 256.
            if (v.clean_stage == CLEAN_OFF) {
                draw_text("cleaning      : off  (counts as they came down)", ax, ay, 15, GRAY);
                ay += 20;
            } else if (v.clean_ref) {
                // The night reference: what it was measured on, and whether this
                // frame's temperature is inside what it saw or extrapolated from it.
                const char *what = v.clean_stage == CLEAN_STEP1
                    ? "cleaning      : step 1  (night reference off with shift-B)"
                    : "cleaning      : step 1 + night reference background  (shift-K)";
                draw_text(what, ax, ay, 15, (Color){ 120, 220, 160, 255 }); ay += 20;
                // The reference for the frame on show, which goes by its own
                // integration period.
                const uint8_t *af = aux_frame >= 0 ? frame_at(s, aux_frame) : NULL;
                const refbg_t *rm = af != NULL ? ref_model_for(v.ref, s, af) : NULL;
                if (rm != NULL) {
                    draw_text(TextFormat("reference     : period %d, %d dark frames from %d "
                                         "night recording%s, %s",
                                         rm->intper, rm->nframes, rm->nrec,
                                         rm->nrec == 1 ? "" : "s",
                                         rm->any_attitude ? "any attitude"
                                         : TextFormat("face >= %.0f deg off ram",
                                                      REF_MIN_RAM_DEG)),
                              ax, ay, 15, LIGHTGRAY); ay += 20;
                    int tf = frame_temp(af);
                    int outside = tf < rm->tmin || tf > rm->tmax;
                    draw_text(TextFormat("                temperature %.0f..%.0f%s, worst 30 s "
                                         "%.0f DN off the fit",
                                         rm->tmin, rm->tmax,
                                         outside ? "  -- this frame outside: extrapolated" : "",
                                         rm->worst_rms),
                              ax, ay, 15, outside ? (Color){ 206, 150, 42, 255 } : LIGHTGRAY);
                    ay += 20;
                } else if (af != NULL) {
                    draw_text(TextFormat("reference     : none for this frame (period %d)",
                                         be16(af, 18)),
                              ax, ay, 15, (Color){ 206, 150, 42, 255 }); ay += 20;
                }
                draw_text(TextFormat("bg estimates  : %d frames%s", v.n_key,
                                     v.key_step > 0 ? TextFormat(", every %d", v.key_step) : ""),
                          ax, ay, 15, LIGHTGRAY); ay += 20;
            } else {
                if (v.clean_stage == CLEAN_STEP1)
                    draw_text("cleaning      : step 1  (the instrument's own subtraction undone)",
                              ax, ay, 15, (Color){ 120, 220, 160, 255 });
                else if (v.clean_stage == CLEAN_STEP2)
                    draw_text("cleaning      : steps 1+2  (frames detrended across their own edges)",
                              ax, ay, 15, (Color){ 120, 220, 160, 255 });
                else
                    draw_text(TextFormat("cleaning      : steps 1+2+3  (%d-image %s)",
                                         v.clean_win, v.clean_mean ? "mean" : "median"),
                              ax, ay, 15, (Color){ 120, 220, 160, 255 });
                ay += 20;
                if (v.clean_stage == CLEAN_FULL) {
                    draw_text(TextFormat("bg samples    : %d of %d images%s",
                                         v.bg_samples, v.n_img,
                                         v.bg_short ? TextFormat(", %d windows short", v.bg_short) : ""),
                              ax, ay, 15, LIGHTGRAY); ay += 20;
                }
                if (v.key_step > 0)
                    draw_text(TextFormat("bg estimates  : %d frames, every %d",
                                         v.n_key, v.key_step),
                              ax, ay, 15, LIGHTGRAY);
                else
                    draw_text(TextFormat("bg estimates  : %d frames", v.n_key),
                              ax, ay, 15, LIGHTGRAY);
                ay += 20;
                if (v.n_pre_key > 0) {
                    draw_text(TextFormat("                %d frames ahead of the first",
                                         v.n_pre_key),
                              ax, ay, 15, (Color){ 206, 150, 42, 255 }); ay += 20;
                }
            }
        }

        // The whereogram, under the aux panel: the whole recording as a
        // spectrum, one column per frame, arrival direction up the vertical
        // axis. Five times as wide as it is high, because the interesting axis
        // is time and 65 pixels is all the other one ever has.
        ay += 8;
        draw_text("Whereogram  (arrival direction against time)", ax, ay, 18, RAYWHITE);
        int title_y = ay;
        ay += 24;
        int cw = GetScreenWidth() - ax - 20;
        int avail_h = GetScreenHeight() - 74 - ay;
        // With the plots on, the strips go under the whereogram on its
        // horizontal axis: the first moment, and roll, pitch and yaw when an
        // attitude falls within the recording or close enough to it for the
        // globe to draw one. The whereogram keeps its width and gives up height
        // to them, keeping a third of the room.
        const double att_pad_ms = BEACON_ATTITUDE_MAX_AGE_S * 1000.0;
        int with_att = v.plots
            && beacon_attitude_span(s->t_start_ms - att_pad_ms, s->t_end_ms + att_pad_ms,
                                    0, NULL, NULL) > 0;
        int nstrip = v.plots ? 1 + 3 * with_att : 0;
        int ch, strip_h = 0;
        if (nstrip == 0) {
            if (cw > avail_h * 5) cw = avail_h * 5;
            ch = cw / 5;
        } else {
            int room = GetScreenHeight() - PLOT_BOTTOM - ay - PLOT_UNDER_WG
                     - (nstrip - 1) * PLOT_GAP;
            ch = room / 3;
            if (ch > cw / 5) ch = cw / 5;
            if (ch < PLOT_WG_MIN_H) ch = PLOT_WG_MIN_H;
            strip_h = (room - ch) / nstrip;
            if (strip_h > PLOT_MAX_H) strip_h = PLOT_MAX_H;
        }
        if (cw >= 80 && ch >= 20) {
            // The stretch on show. The wheel over the panel zooms in and out
            // about the playback head, a drag zooms to the stretch it covered,
            // and a right click walks back out. A wheel-zoomed stretch stays
            // centred on the head; a drag-zoomed one stays where the drag put
            // it until the head leaves it. Neither moves while a drag is under
            // way, which has to read the pointer against the panel it pressed
            // on, not one sliding along under it.
            long nslot = s->size / s->stride;
            if (nslot < 1) nslot = 1;
            long closest = (long) WG_ZOOM_SWEEPS * v.ncols;
            if (v.sel != wg_sel) { wg_span = 0; wg_depth = 0; wg_pinned = 0; wg_sel = v.sel; }
            {
                Vector2 m = GetMousePosition();
                int over = !help_open && m.x >= ax && m.x < ax + cw && m.y >= ay && m.y < ay + ch;
                float wheel = over && !cov_drag ? GetMouseWheelMove() : 0.0f;
                if (wheel != 0.0f) {
                    long span = wg_span > 0 ? wg_span : nslot;
                    span = (long) ((double) span * exp(-WG_ZOOM_RATE * (double) wheel));
                    if (span < closest) span = closest;
                    wg_span = span >= nslot ? 0 : span;
                    wg_pinned = 0;
                }
                if (over && !cov_drag && IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
                    if (wg_depth > 0) {
                        wg_depth--;
                        wg_span = wg_stack[wg_depth].span;
                        wg_q0 = wg_stack[wg_depth].q0;
                        wg_pinned = wg_stack[wg_depth].pinned;
                    } else {
                        wg_span = 0;
                        wg_pinned = 0;
                    }
                }
                // A zoom drag let go: zoom to the slots between where it was
                // pressed and where it was let go, opened out about their
                // middle to the closest zoom the wheel allows. One that moved
                // only a few pixels was a click, which has already jumped.
                if (cov_zoom_now && cov_w > 0) {
                    int mx = (int) m.x - ax;
                    if (mx < 0) mx = 0;
                    if (mx > cw - 1) mx = cw - 1;
                    if (abs(ax + mx - cov_press_x) >= WG_DRAG_MIN_PX) {
                        long qa = cov_anchor / s->stride;
                        long qb = wg_byte_of_col(wg_q0, wg_span > 0 ? wg_span : nslot,
                                                 cov_w, mx * cov_w / cw, s->stride) / s->stride;
                        if (qb < qa) { long t = qa; qa = qb; qb = t; }
                        long span = qb - qa + 1;
                        long q0 = qa;
                        if (span < closest) {
                            q0 = (qa + qb + 1) / 2 - closest / 2;
                            span = closest;
                        }
                        if (wg_depth == WG_ZOOM_STACK) {
                            memmove(wg_stack, wg_stack + 1, (WG_ZOOM_STACK - 1) * sizeof *wg_stack);
                            wg_depth--;
                        }
                        wg_stack[wg_depth].span = wg_span;
                        wg_stack[wg_depth].q0 = wg_q0;
                        wg_stack[wg_depth].pinned = wg_pinned;
                        wg_depth++;
                        wg_span = span >= nslot ? 0 : span;
                        wg_q0 = q0;
                        wg_pinned = 1;
                    }
                }
            }
            cov_zoom_now = 0;
            long span = wg_span > 0 ? wg_span : nslot;
            long hq0 = 0, hq1 = 0;
            int has_head = v.n_img > 0 && image_slot_span(&v, s, v.img_pos, &hq0, &hq1);
            long hmid = (hq0 + hq1 + 1) / 2;
            if (wg_span == 0) wg_q0 = 0;
            else if (cov_drag) {}
            else if (wg_pinned && has_head && hmid >= wg_q0 && hmid < wg_q0 + span) {}
            else if (has_head) { wg_q0 = hmid - span / 2; wg_pinned = 0; }
            if (wg_q0 > nslot - span) wg_q0 = nslot - span;
            if (wg_q0 < 0) wg_q0 = 0;

            // How many frames to a pixel: past one, the frames are averaged
            // and the stretch under the head cannot look like the image.
            const char *zr = span > cw
                ? TextFormat("%s%.1f frames per pixel", wg_span ? "zoomed  " : "",
                             (double) span / cw)
                : TextFormat("%s%.1f pixels per frame", wg_span ? "zoomed  " : "",
                             (double) cw / span);
            draw_text(zr, GetScreenWidth() - 20 - text_width(zr, 13), title_y + 5, 13, GRAY);

            // What the built pixels depend on: any change here rebuilds them.
            // The window is the image's, so in auto-image mode the whereogram
            // is recoloured with every image -- which is what keeps a frame the
            // same colour in both.
            unsigned sig = (unsigned) v.sel;
            sig = sig * 31u + (unsigned) v.cmap;
            sig = sig * 31u + (unsigned) v.clean_stage;
            sig = sig * 31u + (unsigned) v.clean_win;
            sig = sig * 31u + (unsigned) v.clean_mean;
            sig = sig * 31u + (unsigned) v.fpi;
            sig = sig * 31u + (unsigned) lo;
            sig = sig * 31u + (unsigned) hi;
            sig = sig * 31u + (unsigned) wg_q0;
            sig = sig * 31u + (unsigned) span;
            // A forced rebuild -- cleaning changed, the DB re-read -- changes
            // what the moments are taken over too.
            if (!cov_valid) mom_valid = 0;
            if (cw != cov_w || s->npix != cov_h) {
                Color *np = (Color *) realloc(cov_pix, (size_t) cw * s->npix * sizeof *cov_pix);
                unsigned char *nm = (unsigned char *) realloc(wg_missing, (size_t) cw);
                if (np != NULL && nm != NULL) {
                    cov_pix = np; wg_missing = nm; cov_w = cw; cov_h = s->npix;
                    if (cov_tex.id != 0) UnloadTexture(cov_tex);
                    build_whereogram(&v, s, v.cmap, lo, hi, cov_pix, cov_w, wg_missing,
                                     wg_q0, span);
                    cov_sig = sig; cov_valid = 1;
                    Image ci = { .data = cov_pix, .width = cov_w, .height = s->npix,
                                 .mipmaps = 1, .format = PIXELFORMAT_UNCOMPRESSED_R8G8B8A8 };
                    cov_tex = LoadTextureFromImage(ci);
                    SetTextureFilter(cov_tex, TEXTURE_FILTER_POINT);
                }
            } else if (!cov_valid || cov_sig != sig) {
                build_whereogram(&v, s, v.cmap, lo, hi, cov_pix, cov_w, wg_missing,
                                 wg_q0, span);
                cov_sig = sig; cov_valid = 1;
                UpdateTexture(cov_tex, cov_pix);
            }
            if (cov_tex.id != 0) {
                Rectangle wsrc = { 0, 0, (float) cov_w, (float) s->npix };
                Rectangle wdst = { (float) ax, (float) ay, (float) cw, (float) ch };
                DrawTexturePro(cov_tex, wsrc, wdst, (Vector2){ 0, 0 }, 0.0f, WHITE);
                DrawRectangleLines(ax - 1, ay - 1, cw + 2, ch + 2, (Color){ 70, 70, 80, 255 });

                // A red rule above the panel over every stretch that never came
                // down, or came down but was dropped for failing its CRC. Those
                // columns are painted in the background colour, and background
                // is not a reading -- without the rule there would be nothing
                // to tell "no data" from "nothing arriving".
                for (int c = 0; c < cov_w; c++) {
                    if (!wg_missing[c]) continue;
                    int x = ax + c * cw / cov_w;
                    int xe = ax + (c + 1) * cw / cov_w;
                    if (xe <= x) xe = x + 1;
                    DrawRectangle(x, ay - 5, xe - x, 3, (Color){ 220, 60, 60, 255 });
                }

                // Playback head: the stretch of recording the shown image was
                // built from, bracketed just under the whereogram. An upright
                // at each end of its bytes and a rule joining them, open at the
                // top, so the two uprights point up at the first and last
                // frames rather than at one end alone. Sitting below the panel
                // it hides no columns -- unlike the box this once was, drawn
                // around the span, which on a panel holding a whole recording
                // was nearly all outline and covered the little it enclosed.
                //
                // The uprights stand under the first and last columns the
                // image's frames were drawn into -- placed by the same mapping
                // that drew them -- so the bracket is as wide as the image
                // really is and no wider: a pixel or three on a long recording.
                // It is only opened out when the span comes to less than the
                // two uprights need to stand apart at all, and cut at the
                // panel's edge when a scrub on a zoomed panel runs the image
                // part way off it.
                if (has_head && hq1 >= wg_q0 && hq0 < wg_q0 + span) {
                    int c0, c1, d0, d1;
                    wg_cols_of_slot(hq0 < wg_q0 ? wg_q0 : hq0, wg_q0, span, cov_w, &c0, &d0);
                    wg_cols_of_slot(hq1 >= wg_q0 + span ? wg_q0 + span - 1 : hq1,
                                    wg_q0, span, cov_w, &d1, &c1);
                    int x0 = ax + c0 * cw / cov_w;
                    int x1 = ax + c1 * cw / cov_w - 1;
                    if (x1 - x0 < WG_HEAD_MIN_W) {
                        int mid = (x0 + x1) / 2;
                        x0 = mid - WG_HEAD_MIN_W / 2;
                        x1 = x0 + WG_HEAD_MIN_W;
                    }
                    int top = ay + ch + 1, bot = top + WG_HEAD_H;
                    DrawRectangle(x0, top, 1, WG_HEAD_H, RAYWHITE);
                    DrawRectangle(x1, top, 1, WG_HEAD_H, RAYWHITE);
                    DrawRectangle(x0, bot, x1 - x0 + 1, 1, RAYWHITE);
                }

                draw_text(TextFormat("%.1f%% of %.0f KB down, %.0f KB missing  (%s)",
                                     100.0 * (double) s->recovered / (double) s->size,
                                     s->size / 1024.0, (s->size - s->recovered) / 1024.0,
                                     s->size_from_log
                                         ? (s->size_exact ? "length from the satellite"
                                                          : "length is a satellite-reported minimum")
                                         : "length is the largest offset seen"),
                          ax, ay + ch + 8, 13, GRAY);
                if (s->unverified > 0)
                    draw_text(TextFormat("%.0f KB of it rests on packets whose CRC failed",
                                         s->unverified / 1024.0),
                              ax, ay + ch + 24, 13, (Color){ 206, 150, 42, 255 });
            }

            // The plots, on the whereogram's own stretch of the file. The
            // moments are taken again when the frames or their cleaning
            // change, or the threshold moves.
            if (nstrip > 0 && strip_h < PLOT_MIN_H) {
                draw_text("plots: the window is too short for them", ax,
                          ay + ch + PLOT_UNDER_WG, 13, GRAY);
            } else if (nstrip > 0) {
                // The wheel over the first-moment strip zooms its vertical
                // range about the value under the pointer, which stays under
                // it, at the rate the wheel zooms the whereogram; a right
                // click on it puts the range back to +-10 about zero.
                {
                    Vector2 m = GetMousePosition();
                    int sy = ay + ch + PLOT_UNDER_WG;
                    int over = !help_open && m.x >= ax && m.x < ax + cw
                            && m.y >= sy && m.y < sy + strip_h;
                    float wheel = over ? GetMouseWheelMove() : 0.0f;
                    if (wheel != 0.0f) {
                        double r = v.mom_range * exp(-WG_ZOOM_RATE * (double) wheel);
                        if (r < MOMENT_RANGE_MIN) r = MOMENT_RANGE_MIN;
                        if (r > MOMENT_RANGE_MAX) r = MOMENT_RANGE_MAX;
                        // The value under the pointer, larger values higher.
                        double at = v.mom_mid + v.mom_range
                                  * (1.0 - 2.0 * (double) (m.y - (float) sy) / (double) strip_h);
                        double mid = at + (v.mom_mid - at) * r / v.mom_range;
                        if (mid < -MOMENT_MID_MAX) mid = -MOMENT_MID_MAX;
                        if (mid > MOMENT_MID_MAX) mid = MOMENT_MID_MAX;
                        v.mom_range = r;
                        v.mom_mid = mid;
                    }
                    if (over && IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
                        v.mom_range = MOMENT_RANGE_DEFAULT;
                        v.mom_mid = 0.0;
                    }
                }
                unsigned msig = (unsigned) v.sel;
                msig = msig * 31u + (unsigned) v.clean_stage;
                msig = msig * 31u + (unsigned) v.clean_win;
                msig = msig * 31u + (unsigned) v.clean_mean;
                msig = msig * 31u + (unsigned) v.clean_ref;
                msig = msig * 31u + (unsigned) v.fpi;
                msig = msig * 31u + (unsigned) v.mom_thr;
                if (!mom_valid || msig != mom_sig || mom_n != s->nframes) {
                    double *nm = (double *) realloc(mom, (size_t) (s->nframes + 1) * sizeof *mom);
                    if (nm != NULL) {
                        mom = nm;
                        compute_moments(&v, s, mom);
                        build_timeline(&tline, s);
                        mom_n = s->nframes; mom_sig = msig; mom_valid = 1;
                    }
                }
                if (mom_valid) {
                    // The head: the frame stepped to, else the middle of the
                    // image's span.
                    double head_slot = -1.0;
                    if (cur_frame >= 0) head_slot = (double) (s->fr_off[cur_frame] / s->stride) + 0.5;
                    else if (has_head) head_slot = (double) (hq0 + hq1 + 1) / 2.0;
                    draw_plots(&v, s, &tline, mom, with_att, ax, ay + ch + PLOT_UNDER_WG,
                               cw, strip_h, wg_q0, span, head_slot);
                }
            }

            // Press the whereogram to jump to the image at that moment in the
            // recording. A plain drag then marks out a stretch to zoom to; a
            // shift-drag scrubs and measures instead. Only a press that landed
            // on the panel starts either; once one has, the pointer is clamped
            // to the panel, so wandering off an edge carries on along that edge
            // instead of stopping dead.
            if (!help_open && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                Vector2 m = GetMousePosition();
                if (m.x >= ax && m.x < ax + cw && m.y >= ay && m.y < ay + ch) {
                    int shifted = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
                    cov_drag = shifted ? WG_DRAG_MEASURE : WG_DRAG_ZOOM;
                    cov_press_x = (int) m.x;
                    cov_anchor = wg_byte_of_col(wg_q0, span, cov_w,
                                                ((int) m.x - ax) * cov_w / cw, s->stride);
                    int img = v.n_img > 0 ? image_nearest_byte(&v, s, cov_anchor) : -1;
                    if (img >= 0) { v.img_pos = img; v.playing = 0; }
                }
            }
            if (cov_drag == WG_DRAG_ZOOM) {
                // The stretch a zoom drag has marked out so far, once it has
                // moved far enough not to be a click.
                int mx = (int) GetMousePosition().x;
                if (mx < ax) mx = ax;
                if (mx > ax + cw - 1) mx = ax + cw - 1;
                if (abs(mx - cov_press_x) >= WG_DRAG_MIN_PX) {
                    int rx0 = cov_press_x < mx ? cov_press_x : mx;
                    int rx1 = cov_press_x < mx ? mx : cov_press_x;
                    DrawRectangle(rx0, ay, rx1 - rx0, ch, (Color){ 120, 180, 255, 50 });
                    DrawRectangleLines(rx0, ay, rx1 - rx0, ch, (Color){ 120, 180, 255, 200 });
                }
            }
            if (cov_drag == WG_DRAG_MEASURE && v.n_img > 0) {
                Vector2 m = GetMousePosition();
                int mx = (int) m.x - ax;
                if (mx < 0) mx = 0;
                if (mx > cw - 1) mx = cw - 1;
                long here = wg_byte_of_col(wg_q0, span, cov_w, mx * cov_w / cw, s->stride);
                int img = image_nearest_byte(&v, s, here);
                if (img >= 0) { v.img_pos = img; v.playing = 0; }

                // The time ruler: the stretch of recording between where the
                // press landed and where the pointer is now, marked on the
                // whereogram and read out in UTC above it. It measures the
                // recording rather than the screen -- the two ends are the
                // times of the frames nearest those two bytes -- so a stretch
                // where nothing came down costs no time, the same way it takes
                // up no columns.
                int ac0, ac1;
                wg_cols_of_slot(cov_anchor / s->stride, wg_q0, span, cov_w, &ac0, &ac1);
                int rx0 = ax + ac0 * cw / cov_w;
                int rx1 = ax + mx;
                if (rx1 < rx0) { int t = rx0; rx0 = rx1; rx1 = t; }
                DrawRectangle(rx0, ay, rx1 - rx0 < 1 ? 1 : rx1 - rx0, ch,
                              (Color){ 255, 255, 255, 40 });
                DrawLine(rx0, ay, rx0, ay + ch, RAYWHITE);
                DrawLine(rx1, ay, rx1, ay + ch, RAYWHITE);
                double ta = time_at_byte(s, cov_anchor), tb = time_at_byte(s, here);
                if (ta >= 0.0 && tb >= 0.0) {
                    if (tb < ta) { double t = ta; ta = tb; tb = t; }
                    char t0[16], t1[16], sp[32];
                    fmt_tod_ms(ta, t0, sizeof t0);
                    fmt_tod_ms(tb, t1, sizeof t1);
                    fmt_span(tb - ta, sp, sizeof sp);
                    const char *lab = TextFormat("%s to %s UTC   %s", t0, t1, sp);
                    int tw = text_width(lab, 13);
                    int lx = (rx0 + rx1) / 2 - tw / 2;
                    if (lx < ax) lx = ax;
                    if (lx + tw > ax + cw) lx = ax + cw - tw;
                    DrawRectangle(lx - 6, ay + 4, tw + 12, 20, (Color){ 18, 18, 22, 220 });
                    draw_text(lab, lx, ay + 7, 13, RAYWHITE);
                }
            }
        }

        // the d-export or reload outcome, above the help footer; otherwise
        // whether the cache is behind the DB, which stays up until rebuilt
        if (status_left > 0.0f)
            draw_text(status, 12, GetScreenHeight() - 42, 14, (Color){ 120, 220, 160, 255 });
        else if (newer[0])
            draw_text(newer, 12, GetScreenHeight() - 42, 14, (Color){ 240, 196, 64, 255 });

        // help footer: the few keys used most, and where the rest are
        const char *help =
            "F1 all the keys   Up/Down or k/j experiment   Left/Right image   Space play   "
            "b clean   K night bg   p plots   q quit";
        draw_text(help, 12, GetScreenHeight() - 22, 12, (Color){ 150, 150, 160, 255 });

        if (help_open) draw_help();

        EndDrawing();
    }

    // Where this session got to, for the next one. Read while the window is
    // still up, since its size and place are the window's to report.
    Vector2 wpos = GetWindowPosition();
    geom.x = (int) wpos.x; geom.y = (int) wpos.y;
    geom.w = GetScreenWidth(); geom.h = GetScreenHeight();
    rec_view_remember(&recs, &v, &exps[v.sel], &opened);
    save_state(&v, &exps[v.sel], &geom, &globe, &fv, &recs);

    UnloadTexture(tex);
    globe_free(&globe);
    beacon_attitude_free();
    if (cov_tex.id != 0) UnloadTexture(cov_tex);
    if (g_ui_font_loaded) UnloadFont(g_ui_font);
    unload_size_fonts();
    CloseWindow();

    free(rows);
    free(recs.e);
    free_experiments(exps, nexp);
    free(v.fr_img);
    free_clean(&v);
    free(cov_pix);
    free(wg_missing);
    free(mom);
    free_timeline(&tline);
    return 0;
}

#endif // WITH_SQLITE3
