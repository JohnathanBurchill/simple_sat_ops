/*

    Simple Satellite Operations  unit_tests/beacon_attitude_selftest.c

    The viewers' attitude loader (utils/beacon_attitude.c) over a scratch
    packet database holding real extended beacons: that a v5+ beacon (type
    0x21) is read at all; that a stored one the blob sends back as history
    is dated by the satellite's clock, when it was made, rather than when it
    was heard; that a stored copy of a beacon also heard live is dropped, as
    is one sent back twice; that a stored beacon from before the clock was
    ever set is left out; and that the v2-v4 beacons still load.

    The fixtures are rows of the operational packet database. Their times
    were read out of the bytes by hand (see beacon_cts1_selftest.c, which
    checks the decoder against the same two v6 beacons):

      v6 live,    row 1903302: heard 2026-11-30T17:31:20.911Z, its own
                  clock 1796059886612 ms (5.7 s fast), yaw -0.47
      v6 history, row 1925692: heard 2026-12-01T07:32:27.695Z, made
                  1796107601540 ms (06:46:41.540Z), pitch -59.92
      v4,         row 638383:  heard 2026-09-18T01:28:34Z, roll 68.33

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

#include "beacon_attitude.h"
#include "beacon_cts1.h"
#include "tap.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <sqlite3.h>

static const char V6_LIVE_HEX[] =
    "214354533102009BCE1C000E14160014F4822DA201000001012900250059000000"
    "010205380500040BAE3D5E2807A106C60E0000A3000000000000000000000000000"
    "0000000000002080000040201020000000204AC04BCFB02FEEB033100ACFFA3FF48"
    "FFC7FF58FF2400003C000000000000006197AB000000000000002058360019E43C9D"
    "0000000000000000000000000000000000000000000000000080FBFEFC0066310700"
    "0020040404040404040405F47D01B5041700FFFF030003000600FCFFD1FF";

static const char V6_HIST_HEX[] =
    "214354533102003FE3F40291CF260084065B30A20100000101A5006C0029090000"
    "010218F20500040B2B3B4C1708EF08C60E0000B3110000C1010000D0010000A301"
    "0000B5010000A50A000004020101020000020F770016FF69FE01F9EF0977FFF400"
    "B6FFDAFF74FFFDFFC969006F1AF9FF03000000000000000000000020533600194C"
    "3A0C841C41001D00471C4E002700471CAE01D000321A3B001D00008043FE490356"
    "31870000101D1F0E19655D1156B4F899F830F51E00FEFFFDFF1400530098E813F6";

static const char V4_HEX[] =
    "204354533102009EB34D046E5F980166FA21B2A00100000501D7002900730D0000"
    "0102701701000000F13D60A902BA02C60E0000A30000000D000000340000001000"
    "00003600000046050000060201020002000248656C6C6F2066726F6D2043616C67"
    "617279546F53706163652046726F6E7469657253617400000000002058340019463"
    "D0D86221D001300EF28F0FF0300E42506000600E425000006000080BA0004014531"
    "8700000005047B0D050C080BDB0403F0BAFB3A00F7FFFCFF0000B11A7F0A460E";

#define LIVE_RX_MS   1796059880911.0
#define LIVE_OBC_MS  1796059886612.0
#define HIST_RX_MS   1796110347695.0
#define HIST_OBC_MS  1796107601540.0
#define V4_RX_MS     1789694914000.0

static size_t unhex(const char *h, uint8_t *out, size_t cap)
{
    size_t n = 0;
    while (h[0] != '\0' && h[1] != '\0' && n < cap) {
        unsigned v = 0;
        if (sscanf(h, "%2x", &v) != 1) break;
        out[n++] = (uint8_t) v;
        h += 2;
    }
    return n;
}

static void put(sqlite3 *db, const char *ts, const uint8_t *p, size_t n)
{
    sqlite3_stmt *st = NULL;
    sqlite3_prepare_v2(db, "INSERT INTO packet (ts_received, packet_type, payload, "
                           "rs_errs, crc_status) VALUES (?1, 0, ?2, 0, 1)", -1, &st, NULL);
    sqlite3_bind_text(st, 1, ts, -1, SQLITE_STATIC);
    sqlite3_bind_blob(st, 2, p, (int) n, SQLITE_STATIC);
    if (sqlite3_step(st) != SQLITE_DONE) tap_bail("cannot insert a fixture");
    sqlite3_finalize(st);
}

int main(void)
{
    const char *tmp = getenv("TMPDIR");
    char dir[512];
    snprintf(dir, sizeof dir, "%s/beacon_attitude_selftest.XXXXXX",
             tmp != NULL && tmp[0] != '\0' ? tmp : "/tmp");
    if (mkdtemp(dir) == NULL) { tap_bail("cannot make a scratch directory"); return 1; }
    char path[600];
    snprintf(path, sizeof path, "%s/packets.db", dir);

    sqlite3 *db = NULL;
    if (sqlite3_open(path, &db) != SQLITE_OK
        || sqlite3_exec(db, "CREATE TABLE packet (id INTEGER PRIMARY KEY AUTOINCREMENT, "
                            "ts_received TEXT NOT NULL, packet_type INTEGER NOT NULL, "
                            "payload BLOB NOT NULL, rs_errs INTEGER, crc_status INTEGER)",
                        NULL, NULL, NULL) != SQLITE_OK) {
        tap_bail("cannot make the scratch database");
        return 1;
    }

    uint8_t live[256], hist[256], v4[256], t[256];
    const size_t n = unhex(V6_LIVE_HEX, live, sizeof live);
    unhex(V6_HIST_HEX, hist, sizeof hist);
    unhex(V4_HEX, v4, sizeof v4);
    const size_t end = offsetof(COMMS_beacon_extended_packet_t, end_message);
    const size_t clk = offsetof(COMMS_beacon_extended_packet_t, unix_epoch_time_ms);
    const size_t src = offsetof(COMMS_beacon_extended_packet_t, last_time_sync_source_enum);

    // The live beacon, and the stored copy of it the blob sends back
    // later: the same bytes but " S6".
    put(db, "2026-11-30T17:31:20.911Z", live, n);
    memcpy(t, live, n);
    t[end + 1] = 'S';
    put(db, "2026-11-30T21:00:00.000Z", t, n);

    // A stored beacon, heard on two passes.
    put(db, "2026-12-01T07:32:27.695Z", hist, n);
    put(db, "2026-12-01T09:15:09.865Z", hist, n);

    // A stored beacon from a clock never set: sync source NONE, and a time
    // 100 s on from the other so that it would be told apart.
    memcpy(t, hist, n);
    t[src] = 0;
    uint64_t ms = HIST_OBC_MS + 100000.0;
    for (int i = 0; i < 8; i++) t[clk + i] = (uint8_t) (ms >> (8 * i));
    put(db, "2026-12-01T07:33:00.000Z", t, n);

    // A v4 beacon, and one whose type took a bit flip to 0x21.
    put(db, "2026-09-18T01:28:34.000Z", v4, n);
    memcpy(t, v4, n);
    t[0] = COMMS_PACKET_TYPE_BEACON_EXTENDED_V5PLUS;
    put(db, "2026-09-18T01:30:00.000Z", t, n);
    sqlite3_close(db);

    const int got = beacon_attitude_load(path, NULL, 0);
    tap_okf(got == 3, "three attitudes: the live v6, the stored v6 once, the v4 (got %d)", got);

    globe_attitude_t a;
    tap_ok(beacon_attitude_nearest(LIVE_RX_MS, 0.5, &a) == 1
           && fabs(a.yaw_deg - -0.47) < 0.005 && !a.from_log,
           "the live v6 beacon is read, at the moment it was heard");
    tap_ok(beacon_attitude_nearest(LIVE_OBC_MS, 1.0, &a) == 0,
           "its stored copy is dropped (it would sit at the satellite's 5.7 s fast clock)");

    tap_ok(beacon_attitude_nearest(HIST_OBC_MS, 0.5, &a) == 1
           && fabs(a.pitch_deg - -59.92) < 0.005 && fabs(a.age_s) < 0.01,
           "the stored beacon sits at the moment it was made");
    tap_ok(beacon_attitude_nearest(HIST_RX_MS, 60.0, &a) == 0,
           "and not at the moment it was heard, 46 minutes later");
    double ts[4];
    globe_attitude_t as[4];
    tap_ok(beacon_attitude_span(HIST_OBC_MS - 1000.0, HIST_OBC_MS + 1000.0, 4, ts, as) == 1,
           "heard twice, it is there once");
    tap_ok(beacon_attitude_nearest(HIST_OBC_MS + 100000.0, 1.0, &a) == 0,
           "a stored beacon from a clock never set is left out");

    tap_ok(beacon_attitude_nearest(V4_RX_MS, 0.5, &a) == 1
           && fabs(a.roll_deg - 68.33) < 0.005,
           "a v4 beacon still loads");

    beacon_attitude_free();
    unlink(path);
    rmdir(dir);
    return tap_done();
}
