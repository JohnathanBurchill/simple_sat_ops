/*

    Simple Satellite Operations  unit_tests/plan_status_selftest.c

    src/plan/plan_status.c against a packet database written by the
    project's own writer (packet_db.c, so the schema is the real one) and
    SatNOGS caches written as satnogs_list_hour.sh lays them out. The
    beacons are built from COMMS_beacon_basic_packet_t field by field,
    not through beacon_series' offsets, so a wrong offset there shows.

    Checked: the 24-hour edge (a beacon one second outside is left out,
    one second inside is kept), beacons that fail Reed-Solomon or have a
    broken magic field kept out of the numbers, a reboot found from
    uptime going backwards, the newest beacon per source, the queue and
    power the agenda walk starts from, and SatNOGS observations counted
    once across the hour and day caches.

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

#include "tap.h"

// tap_bail reports but carries on; these tests cannot.
#define BAIL(...) do { tap_bail(__VA_ARGS__); exit(1); } while (0)

#include "beacon_cts1.h"
#include "packet_db.h"
#include "plan_status.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

// 2026-11-27 18:00:00 UTC
#define NOW_MS 1795802400000LL
#define H 3600000LL

static void iso(long long ms, char *out, size_t n)
{
    time_t t = (time_t)(ms / 1000);
    struct tm tm;
    gmtime_r(&t, &tm);
    char b[32];
    strftime(b, sizeof b, "%Y-%m-%dT%H:%M:%S", &tm);
    snprintf(out, n, "%s.%03dZ", b, (int)(ms % 1000));
}

static void beacon(COMMS_beacon_basic_packet_t *b, int batt_mv, unsigned uptime_h, int reason,
                   int queued)
{
    memset(b, 0, sizeof *b);
    b->packet_type = 1;
    memcpy(b->satellite_name, "CTS1", 4);
    memcpy(b->end_message, "END", 4);
    b->eps_battery_voltage_mV = (uint16_t) batt_mv;
    b->eps_battery_percent = 90;
    b->uptime_ms = uptime_h * 3600000u;
    b->reboot_reason = (uint8_t) reason;
    b->total_tcmd_queued_count = (uint16_t) queued;
    // MPI 5 V and 12 V channels on (eps_types.h: 4 and 12)
    b->eps_enabled_channels_bitfield = (1u << 4) | (1u << 12);
    b->obc_temperature_cC = 2500;
}

static void insert(packet_db_t *db, long long t, int type, const void *payload, size_t len,
                   int rs_errs, const char *origin, const char *run)
{
    char ts[40];
    iso(t, ts, sizeof ts);
    packet_db_record_t r;
    memset(&r, 0, sizeof r);
    r.ts_received = ts;
    r.satellite = "FrontierSat";
    r.packet_type = type;
    r.packet_type_name = type == 1 ? "beacon" : "log";
    r.payload = payload;
    r.payload_len = len;
    r.golay_errs = 0;
    r.rs_errs = rs_errs;
    r.hmac_ok = -1;
    r.crc_status = 1;
    r.source_tool = "selftest";
    r.source_run = run;
    r.audio_offset_s = NAN;
    r.az_deg = r.el_deg = r.range_km = r.range_rate_km_s = r.doppler_hz_offset = NAN;
    r.capture_origin = origin;
    if (packet_db_insert(db, &r) != 0) BAIL("insert failed");
}

static void write_file(const char *path, const char *text)
{
    FILE *f = fopen(path, "w");
    if (!f) BAIL("cannot write %s", path);
    fputs(text, f);
    fclose(f);
}

int main(void)
{
    const char *tmp = getenv("TMPDIR");
    char dir[512];
    snprintf(dir, sizeof dir, "%s/plan_status_selftest_XXXXXX", tmp && *tmp ? tmp : "/tmp");
    if (!mkdtemp(dir)) BAIL("mkdtemp failed");
    char dbp[600];
    snprintf(dbp, sizeof dbp, "%s/packets.db", dir);

    packet_db_t *db = packet_db_open(dbp);
    if (!db) BAIL("cannot create %s", dbp);
    COMMS_beacon_basic_packet_t b;
    // One second outside the window, then one second inside it
    beacon(&b, 14000, 9, 4, 10);
    insert(db, NOW_MS - 24 * H - 1000, 1, &b, sizeof b, 0, "satnogs", "obs1");
    beacon(&b, 15000, 20, 4, 10);
    insert(db, NOW_MS - 24 * H + 1000, 1, &b, sizeof b, 0, "satnogs", "obs2");
    // A reboot: uptime from 20 h to 1 h, reason 6 (BROWNOUT)
    beacon(&b, 16000, 1, 6, 30);
    insert(db, NOW_MS - 2 * H, 1, &b, sizeof b, 0, "cts_ground", "pass1");
    beacon(&b, 15500, 2, 6, 42);
    insert(db, NOW_MS - 1 * H, 1, &b, sizeof b, 0, "satnogs", "obs3");
    // Reed-Solomon gave up, and a broken magic field: both later, both
    // with numbers that would show if they got in
    beacon(&b, 9000, 0, 0, 999);
    insert(db, NOW_MS - 30 * 60000LL, 1, &b, sizeof b, -2, "cts_ground", "pass2");
    beacon(&b, 9100, 0, 0, 999);
    memcpy(b.satellite_name, "CTSX", 4);
    insert(db, NOW_MS - 20 * 60000LL, 1, &b, sizeof b, 0, "cts_ground", "pass2");
    // A log message is a packet heard, not a beacon
    const char logmsg[] = "\x03" "CTS1 hello";
    insert(db, NOW_MS - 10 * 60000LL, 3, logmsg, sizeof logmsg - 1, 0, "cts_ground", "pass2");
    sent_tcmd_record_t st;
    memset(&st, 0, sizeof st);
    char tx[40];
    iso(NOW_MS - 3 * H, tx, sizeof tx);
    st.ts_sent_ms = NOW_MS - 3 * H;
    st.tsexec_ms = -1;
    st.command_text = "CTS1+camera_setup()@tssent=1!";
    st.tx_gain_db = NAN;
    st.source_tool = "selftest";
    st.source_run = "pass0";
    st.ts_transmitted = tx;
    packet_db_insert_sent_tcmd(db, &st);
    // Two ADCS orbits, before the 24-hour window: the second stamped with a
    // @tssent an hour before it went up, as the pass-start stamp can be
    char tx_a[40], tx_b[40];
    iso(NOW_MS - 50 * H, tx_a, sizeof tx_a);
    st.ts_sent_ms = NOW_MS - 50 * H;
    st.command_text = "CTS1+adcs_set_sgp4_orbit_params(97.3828,0.0009111,242.9257,122.5349,"
                      "0.00017357,15.24017769,237.6770,26347.96396888)@tssent=1!";
    st.source_run = "pass-a";
    st.ts_transmitted = tx_a;
    packet_db_insert_sent_tcmd(db, &st);
    iso(NOW_MS - 26 * H, tx_b, sizeof tx_b);
    st.ts_sent_ms = NOW_MS - 27 * H;
    st.command_text = "CTS1+adcs_set_sgp4_orbit_params(97.3829,0.0009438,247.8394,107.8371,"
                      "0.00010944,15.24058928,252.3897,26352.95391352)@tssent=1!";
    st.source_run = "pass-b";
    st.ts_transmitted = tx_b;
    packet_db_insert_sent_tcmd(db, &st);
    packet_db_close(db);

    plan_status_t s;
    plan_status_init(&s, NOW_MS);
    int rc = plan_status_load_db(&s, dbp);
    tap_okf(rc == 0 && s.db_ok, "the database reads (%s)", s.db_err);

    const status_series_t *bv = NULL;
    for (int i = 0; i < s.n_series; ++i)
        if (strcmp(s.series[i].key, "batt_v") == 0) bv = &s.series[i];
    tap_okf(bv != NULL, "battery voltage is among the series");
    if (bv) {
        tap_okf(bv->n == 3, "three clean beacons in the window (got %d)", bv->n);
        tap_okf(fabs(bv->min - 15.0) < 1e-9 && fabs(bv->max - 16.0) < 1e-9,
                "min 15.0 V (one second inside) and max 16.0 V (got %.3f, %.3f)", bv->min, bv->max);
        tap_okf(fabs(bv->last - 15.5) < 1e-9, "last 15.5 V: the bad beacons after it are out (got %.3f)",
                bv->last);
        // Hour bins: the 18:00-19:00 one holds the inside-edge beacon,
        // the 22nd and 23rd the two recent ones
        tap_okf(bv->bin_n[0] == 1 && bv->bin_n[22] == 1 && bv->bin_n[23] == 1,
                "hourly bins 0, 22 and 23 hold one beacon each");
    }
    tap_okf(s.n_reboots == 1, "one reboot (got %d)", s.n_reboots);
    if (s.n_reboots == 1) {
        tap_okf(s.reboots[0].boot_ms == NOW_MS - 3 * H, "it came back up 3 h ago");
        tap_okf(s.reboots[0].reason == 6 && fabs(s.reboots[0].up_before_h - 20.0) < 1e-9,
                "after 20 h up, for reason 6");
    }
    tap_okf(s.last_beacon_ms[ORIGIN_SATNOGS] == NOW_MS - H, "newest SatNOGS beacon an hour ago");
    tap_okf(s.last_beacon_ms[ORIGIN_GROUND] == NOW_MS - 2 * H,
            "newest clean beacon from here 2 h ago, not the bad ones after it");
    tap_okf(s.last_packet_ms[ORIGIN_GROUND] == NOW_MS - 10 * 60000LL,
            "newest packet from here: the log message 10 min ago");
    tap_okf(s.have_basic && s.basic_ms == NOW_MS - H, "the latest beacon is the SatNOGS one");
    tap_okf(s.counts[PT_LOG][ORIGIN_GROUND] == 1 && s.counts[PT_BASIC][ORIGIN_SATNOGS] == 2,
            "counts: 1 log here, 2 basic beacons from SatNOGS in the window");
    tap_okf(s.passes[ORIGIN_GROUND] == 2 && s.passes[ORIGIN_SATNOGS] == 2,
            "passes: 2 here, 2 SatNOGS in the window (got %d, %d)",
            s.passes[ORIGIN_GROUND], s.passes[ORIGIN_SATNOGS]);
    tap_okf(s.sent_24h == 1 && s.last_sent_ms == NOW_MS - 3 * H, "one telecommand sent, 3 h ago");

    // The last ADCS orbit sent before a time, by when it went up
    plan_t pl;
    plan_init(&pl);
    plan_status_last_orbit(&s, NOW_MS, &pl);
    tap_okf(s.n_orbits == 2 && pl.last_orbit_ms == NOW_MS - 26 * H
            && strcmp(pl.last_orbit, "97.3829,0.0009438,247.8394,107.8371,0.00010944,"
                      "15.24058928,252.3897,26352.95391352") == 0,
            "the last orbit sent: the one that went up 26 h ago (%s)", pl.last_orbit);
    plan_status_last_orbit(&s, NOW_MS - 26 * H - 30 * 60000LL, &pl);
    tap_okf(pl.last_orbit_ms == NOW_MS - 50 * H,
            "half an hour before it went up, the one before (not by its @tssent)");
    plan_status_last_orbit(&s, NOW_MS - 50 * H, &pl);
    tap_okf(pl.last_orbit[0] == '\0' && pl.last_orbit_ms == 0, "before both, none");

    plan_sim_init_t init;
    int pending;
    plan_status_sim_init(&s, &init, &pending);
    tap_okf(pending == 42, "the queue the checks start from: 42 (got %d)", pending);
    tap_okf(init.mpi_power == 1, "the MPI's channels are on in the latest beacon");
    plan_status_t old = s;
    old.now_ms = NOW_MS + 6 * H;
    plan_status_sim_init(&old, &init, &pending);
    tap_okf(pending == -1 && init.mpi_power == -1, "a 7-hour-old beacon says nothing about now");

    // ---- SatNOGS caches: an hour cache and a day cache sharing a row
    char p[700];
    snprintf(p, sizeof p, "%s/.hourcache", dir);
    mkdir(p, 0700);
    snprintf(p, sizeof p, "%s/.hourcache/69015", dir);
    mkdir(p, 0700);
    snprintf(p, sizeof p, "%s/.daycache", dir);
    mkdir(p, 0700);
    snprintf(p, sizeof p, "%s/.daycache/69015", dir);
    mkdir(p, 0700);
    snprintf(p, sizeof p, "%s/.hourcache/69015/2026-11-27T15.tsv", dir);
    write_file(p, "100\t2026-11-27T15:10:00Z\t2026-11-27T15:18:00Z\tgood\tunknown\t1\tAlpha\t40.0\t\t12\n"
                  "101\t2026-11-27T15:40:00Z\t2026-11-27T15:48:00Z\tbad\tunknown\t2\tBeta\t20.0\t\t0\n");
    snprintf(p, sizeof p, "%s/.daycache/69015/2026-11-27.tsv", dir);
    write_file(p, "100\t2026-11-27T15:10:00Z\t2026-11-27T15:18:00Z\tgood\tunknown\t1\tAlpha\t40.0\t\t12\n"
                  "102\t2026-11-27T09:00:00Z\t2026-11-27T09:08:00Z\tgood\tunknown\t3\tGamma\t60.0\t\t5\n"
                  "103\t2026-11-27T19:00:00Z\t2026-11-27T19:08:00Z\tfuture\tunknown\t4\tDelta\t60.0\t\t0\n");
    plan_status_load_satnogs(&s, dir, 69015);
    tap_okf(s.sn_hours_listed == 1, "one hour cache in the window");
    tap_okf(s.sn_obs_24h == 3, "three observations started in the window, the shared one once (got %d)",
            s.sn_obs_24h);
    tap_okf(s.sn_heard_24h == 2, "two of them with frames");
    tap_okf(s.sn_last_end_ms == NOW_MS - 3 * H + 18 * 60000LL && s.sn_last_frames == 12
            && strcmp(s.sn_last_station, "Alpha") == 0,
            "last heard: Alpha's 15:10 observation, 12 frames");

    char cmd[700];
    snprintf(cmd, sizeof cmd, "rm -rf '%s'", dir);
    if (system(cmd) != 0) tap_diag("could not remove %s", dir);
    return tap_done();
}
