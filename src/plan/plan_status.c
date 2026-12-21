/*

    Simple Satellite Operations  plan_status.c

    See plan_status.h.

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

#include "plan_status.h"
#include "beacon_cts1.h"
#include "beacon_series.h"
#include "satnogs_cache.h"

#ifdef WITH_SQLITE3
#include <sqlite3.h>
#endif

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

// A beacon older than this says nothing about the spacecraft's state
// when the agenda runs.
#define STATUS_FRESH_MS (6LL * 3600 * 1000)
// EPS channel numbers (eps_types.h, sat-1-rc3)
#define EPS_CH_MPI_5V   4
#define EPS_CH_GNSS     8
#define EPS_CH_MPI_12V 12

static const char *const SERIES_KEYS[STATUS_SERIES] = {
    "batt_v", "batt_pct", "pcu_avg_in", "pcu_avg_out", "obc_t", "batt_t0", "batt_t1",
    "mpi_t", "tcmd_queued", "rate_norm",
};

void plan_status_init(plan_status_t *s, long long now_ms)
{
    memset(s, 0, sizeof *s);
    s->now_ms = now_ms;
    for (int i = 0; i < STATUS_SERIES; ++i) {
        const bs_field_t *f = beacon_series_find(SERIES_KEYS[i]);
        if (!f) continue;
        status_series_t *x = &s->series[s->n_series++];
        x->key = f->key;
        x->label = f->label;
        x->unit = f->unit;
    }
}

long long plan_status_last_heard(const plan_status_t *s)
{
    long long t = s->sn_last_end_ms;
    for (int o = 0; o < ORIGIN_N; ++o)
        if (s->last_packet_ms[o] > t) t = s->last_packet_ms[o];
    return t;
}

void plan_status_last_orbit(const plan_status_t *s, long long before_ms, plan_t *p)
{
    p->last_orbit[0] = '\0';
    p->last_orbit_ms = 0;
    for (int i = 0; i < s->n_orbits; ++i)
        if (s->orbits[i].ms < before_ms) {
            snprintf(p->last_orbit, sizeof p->last_orbit, "%s", s->orbits[i].args);
            p->last_orbit_ms = s->orbits[i].ms;
            return;
        }
}

// ---- the packet database ------------------------------------------------------

#ifdef WITH_SQLITE3

static void iso_cutoff(long long ms, char *out, size_t n)
{
    time_t t = (time_t)(ms / 1000);
    struct tm tm;
    gmtime_r(&t, &tm);
    strftime(out, n, "%Y-%m-%dT%H:%M:%S.000Z", &tm);
}

static int origin_of(const unsigned char *o)
{
    return o && strcmp((const char *) o, "satnogs") == 0 ? ORIGIN_SATNOGS : ORIGIN_GROUND;
}

static int type_slot(int t, const uint8_t *pl, int n)
{
    switch (t) {
        case 1:    return PT_BASIC;
        case 0x20: return PT_EXT;
        case 3:    return PT_LOG;
        case 4:    return PT_RESP;
        case 0x10: return PT_BULK;
    }
    // Older extended beacons were filed as unknown
    if (pl && n > 0 && beacon_is_extended(pl, (size_t) n)) return PT_EXT;
    return PT_OTHER;
}

// The clean-beacon test telemetry_browser uses: Reed-Solomon and CRC
// good, the right length and type, and (checked by the caller) both
// magic fields intact.
#define CLEAN_BEACON \
    "rs_errs != -2 AND crc_status != 0 " \
    "AND ((packet_type = 1 AND length(payload) IN (130, 134)) " \
    "     OR (length(payload) IN (198, 202) AND substr(payload, 1, 1) = x'20' " \
    "         AND (substr(payload, 2, 4) = x'43545331' OR substr(payload, 127, 2) = x'2058')))"

#define MS_OF_TS "CAST(ROUND((julianday(ts_received) - 2440587.5) * 86400000.0) AS INTEGER)"

static void add_sample(plan_status_t *s, const uint8_t *pl, size_t len, long long t)
{
    long long t0 = s->now_ms - STATUS_WINDOW_MS;
    int bin = (int)((t - t0) / 3600000LL);
    for (int i = 0; i < s->n_series; ++i) {
        status_series_t *x = &s->series[i];
        const bs_field_t *f = beacon_series_find(x->key);
        double v;
        if (!f || !beacon_series_value(f, pl, len, &v)) continue;
        if (x->n == 0 || v < x->min) x->min = v;
        if (x->n == 0 || v > x->max) x->max = v;
        x->sum += v;
        x->last = v;
        x->n++;
        if (bin >= 0 && bin < STATUS_BINS) {
            x->bin[bin] = (x->bin[bin] * x->bin_n[bin] + v) / (x->bin_n[bin] + 1);
            x->bin_n[bin]++;
        }
    }
}

int plan_status_load_db(plan_status_t *s, const char *db_path)
{
    sqlite3 *db = NULL;
    // Read-write like the other readers: on a WAL database a read-only
    // handle can hold the writer up.
    if (sqlite3_open_v2(db_path, &db, SQLITE_OPEN_READWRITE, NULL) != SQLITE_OK) {
        snprintf(s->db_err, sizeof s->db_err, "cannot open %s: %s", db_path,
                 db ? sqlite3_errmsg(db) : "out of memory");
        sqlite3_close(db);
        return -1;
    }
    sqlite3_busy_timeout(db, 5000);
    char cut[40];
    iso_cutoff(s->now_ms - STATUS_WINDOW_MS, cut, sizeof cut);
    sqlite3_stmt *st = NULL;

    // Newest packet of any kind from each source
    if (sqlite3_prepare_v2(db, "SELECT capture_origin, MAX(" MS_OF_TS ") FROM packet "
                           "GROUP BY capture_origin", -1, &st, NULL) == SQLITE_OK) {
        while (sqlite3_step(st) == SQLITE_ROW) {
            int o = origin_of(sqlite3_column_text(st, 0));
            long long t = sqlite3_column_int64(st, 1);
            if (t > s->last_packet_ms[o]) s->last_packet_ms[o] = t;
        }
    }
    sqlite3_finalize(st);

    // Counts by type and source, and passes, over the window
    if (sqlite3_prepare_v2(db, "SELECT packet_type, capture_origin, payload FROM packet "
                           "WHERE ts_received >= ?1", -1, &st, NULL) == SQLITE_OK) {
        sqlite3_bind_text(st, 1, cut, -1, SQLITE_TRANSIENT);
        while (sqlite3_step(st) == SQLITE_ROW) {
            int o = origin_of(sqlite3_column_text(st, 1));
            const uint8_t *pl = sqlite3_column_blob(st, 2);
            s->counts[type_slot(sqlite3_column_int(st, 0), pl, sqlite3_column_bytes(st, 2))][o]++;
        }
    }
    sqlite3_finalize(st);
    if (sqlite3_prepare_v2(db, "SELECT capture_origin, COUNT(DISTINCT COALESCE(session_dir, "
                           "source_run)) FROM packet WHERE ts_received >= ?1 "
                           "GROUP BY capture_origin", -1, &st, NULL) == SQLITE_OK) {
        sqlite3_bind_text(st, 1, cut, -1, SQLITE_TRANSIENT);
        while (sqlite3_step(st) == SQLITE_ROW)
            s->passes[origin_of(sqlite3_column_text(st, 0))] += sqlite3_column_int(st, 1);
    }
    sqlite3_finalize(st);

    // Telecommands this station sent
    if (sqlite3_prepare_v2(db, "SELECT COUNT(*), MAX(ROUND((julianday(ts_transmitted) - 2440587.5) "
                           "* 86400000.0)) FROM sent_tcmd WHERE ts_transmitted >= ?1",
                           -1, &st, NULL) == SQLITE_OK) {
        sqlite3_bind_text(st, 1, cut, -1, SQLITE_TRANSIENT);
        if (sqlite3_step(st) == SQLITE_ROW) {
            s->sent_24h = sqlite3_column_int(st, 0);
            s->last_sent_ms = (long long) sqlite3_column_double(st, 1);
        }
    }
    sqlite3_finalize(st);
    if (s->last_sent_ms == 0
        && sqlite3_prepare_v2(db, "SELECT MAX(ROUND((julianday(ts_transmitted) - 2440587.5) * 86400000.0)) "
                              "FROM sent_tcmd", -1, &st, NULL) == SQLITE_OK) {
        if (sqlite3_step(st) == SQLITE_ROW) s->last_sent_ms = (long long) sqlite3_column_double(st, 0);
        sqlite3_finalize(st);
    }

    // The ADCS orbits it sent
    if (sqlite3_prepare_v2(db, "SELECT ROUND((julianday(ts_transmitted) - 2440587.5) * 86400000.0), "
                           "command_text FROM sent_tcmd WHERE command_text LIKE "
                           "'%+adcs_set_sgp4_orbit_params(%' AND julianday(ts_transmitted) "
                           "IS NOT NULL ORDER BY julianday(ts_transmitted) DESC LIMIT ?1",
                           -1, &st, NULL) == SQLITE_OK) {
        sqlite3_bind_int(st, 1, STATUS_ORBITS);
        while (sqlite3_step(st) == SQLITE_ROW && s->n_orbits < STATUS_ORBITS) {
            status_orbit_t *o = &s->orbits[s->n_orbits];
            const char *text = (const char *) sqlite3_column_text(st, 1);
            if (text == NULL || !plan_orbit_args(text, o->args, sizeof o->args)) continue;
            o->ms = (long long) sqlite3_column_double(st, 0);
            s->n_orbits++;
        }
    }
    sqlite3_finalize(st);

    // The newest clean beacons, whenever they were
    if (sqlite3_prepare_v2(db, "SELECT " MS_OF_TS ", capture_origin, payload FROM packet WHERE "
                           CLEAN_BEACON " ORDER BY ts_received DESC LIMIT 400",
                           -1, &st, NULL) == SQLITE_OK) {
        while (sqlite3_step(st) == SQLITE_ROW) {
            const uint8_t *pl = sqlite3_column_blob(st, 2);
            int n = sqlite3_column_bytes(st, 2);
            if (!pl || n <= 0 || n > 256 || !beacon_magic_intact(pl, (size_t) n)) continue;
            long long t = sqlite3_column_int64(st, 0);
            int o = origin_of(sqlite3_column_text(st, 1));
            if (t > s->last_beacon_ms[o]) s->last_beacon_ms[o] = t;
            if (beacon_is_extended(pl, (size_t) n) && !s->have_ext) {
                s->have_ext = 1;
                s->ext_ms = t;
                s->ext_origin = o;
                memcpy(s->ext, pl, (size_t) n);
                s->ext_len = (size_t) n;
            }
            // The extended beacon begins with the basic one's fields
            if (!s->have_basic) {
                s->have_basic = 1;
                s->basic_ms = t;
                s->basic_origin = o;
                memcpy(s->basic, pl, (size_t) n);
                s->basic_len = (size_t) n;
            }
            if (s->have_basic && s->have_ext && s->last_beacon_ms[0] && s->last_beacon_ms[1]) break;
        }
    }
    sqlite3_finalize(st);

    // The window's beacons in time order: the series and the reboots
    if (sqlite3_prepare_v2(db, "SELECT " MS_OF_TS ", payload FROM packet WHERE ts_received >= ?1 "
                           "AND " CLEAN_BEACON " ORDER BY ts_received", -1, &st, NULL) == SQLITE_OK) {
        sqlite3_bind_text(st, 1, cut, -1, SQLITE_TRANSIENT);
        long long prev_up = -1;
        while (sqlite3_step(st) == SQLITE_ROW) {
            const uint8_t *pl = sqlite3_column_blob(st, 1);
            int n = sqlite3_column_bytes(st, 1);
            if (!pl || n <= 0 || !beacon_magic_intact(pl, (size_t) n)) continue;
            long long t = sqlite3_column_int64(st, 0);
            if (t < s->now_ms - STATUS_WINDOW_MS || t > s->now_ms) continue;
            add_sample(s, pl, (size_t) n, t);
            COMMS_beacon_basic_packet_t b;
            memcpy(&b, pl, sizeof b);
            long long up = b.uptime_ms;
            // Uptime going back by more than a minute is a reboot (the
            // same beacon heard twice repeats it exactly)
            if (prev_up >= 0 && up + 60000 < prev_up && s->n_reboots < STATUS_REBOOTS) {
                status_reboot_t *r = &s->reboots[s->n_reboots++];
                r->boot_ms = t - up;
                r->reason = b.reboot_reason;
                r->up_before_h = prev_up / 3600000.0;
            }
            prev_up = up;
        }
    }
    sqlite3_finalize(st);
    sqlite3_close(db);
    s->db_ok = 1;
    return 0;
}

#else

int plan_status_load_db(plan_status_t *s, const char *db_path)
{
    (void) db_path;
    snprintf(s->db_err, sizeof s->db_err, "built without SQLite");
    return -1;
}

#endif

// ---- SatNOGS -------------------------------------------------------------------

// Observation ids already counted: the hour and day caches overlap.
typedef struct {
    long *v;
    int n, cap;
} id_set_t;

static int id_seen(id_set_t *s, long id)
{
    for (int i = 0; i < s->n; ++i)
        if (s->v[i] == id) return 1;
    if (s->n == s->cap) {
        int nc = s->cap ? 2 * s->cap : 512;
        long *g = realloc(s->v, (size_t) nc * sizeof *g);
        if (!g) return 0;
        s->v = g;
        s->cap = nc;
    }
    s->v[s->n++] = id;
    return 0;
}

static void read_cache(plan_status_t *s, const char *path, id_set_t *ids)
{
    long long t0 = s->now_ms - STATUS_WINDOW_MS;
    FILE *f = fopen(path, "r");
    if (!f) return;
    char line[2048];
    while (fgets(line, sizeof line, f)) {
        line[strcspn(line, "\r\n")] = '\0';
        satnogs_obs_t o;
        if (satnogs_parse_row(line, &o) != 0) continue;
        long long a = (long long) o.t_start * 1000, b = (long long) o.t_end * 1000;
        if (a < t0 || a > s->now_ms || id_seen(ids, o.id)) continue;
        s->sn_obs_24h++;
        if (o.n_frames <= 0) continue;
        s->sn_heard_24h++;
        if (b > s->sn_last_end_ms) {
            s->sn_last_end_ms = b;
            s->sn_last_start_ms = a;
            snprintf(s->sn_last_station, sizeof s->sn_last_station, "%s", o.station_name);
            s->sn_last_frames = o.n_frames;
            s->sn_last_id = o.id;
        }
    }
    fclose(f);
}

void plan_status_load_satnogs(plan_status_t *s, const char *archive, long norad)
{
    id_set_t ids = {0};
    long long t0 = s->now_ms - STATUS_WINDOW_MS;
    time_t first = (time_t)(t0 / 1000) / 3600 * 3600;
    time_t last = (time_t)(s->now_ms / 1000) / 3600 * 3600;
    char path[1024];
    for (time_t h = first; h <= last; h += 3600) {
        satnogs_slice_t d = {0};
        satnogs_slice_load(&d, archive, norad, h);
        if (d.listed == 0) continue;
        s->sn_hours_listed++;
        if ((long long) d.listed * 1000 > s->sn_newest_listing_ms)
            s->sn_newest_listing_ms = (long long) d.listed * 1000;
        satnogs_slice_cache_path(archive, norad, &d, path, sizeof path);
        read_cache(s, path, &ids);
    }
    // satnogs_browser's whole-day listings, for the hours not listed above
    for (time_t day = (time_t)(t0 / 1000) / 86400 * 86400; day <= last; day += 86400) {
        struct tm tm;
        gmtime_r(&day, &tm);
        char name[16];
        strftime(name, sizeof name, "%Y-%m-%d", &tm);
        snprintf(path, sizeof path, "%s/.daycache/%ld/%s.tsv", archive, norad, name);
        read_cache(s, path, &ids);
    }
    free(ids.v);
}


// ---- for the agenda walk ---------------------------------------------------------

void plan_status_sim_init(const plan_status_t *s, plan_sim_init_t *init, int *pending)
{
    plan_sim_init_unknown(init);
    *pending = -1;
    if (s->have_basic && s->now_ms - s->basic_ms < STATUS_FRESH_MS) {
        COMMS_beacon_basic_packet_t b;
        memcpy(&b, s->basic, sizeof b);
        uint32_t ch = b.eps_enabled_channels_bitfield;
        int m5 = (ch >> EPS_CH_MPI_5V) & 1, m12 = (ch >> EPS_CH_MPI_12V) & 1;
        init->mpi_power = m5 && m12;
        *pending = b.total_tcmd_queued_count;
    }
    if (s->have_ext && s->now_ms - s->ext_ms < STATUS_FRESH_MS) {
        COMMS_beacon_extended_packet_t x;
        memcpy(&x, s->ext, sizeof x);
        beacon_ext_adcs_state_t a;
        beacon_ext_adcs_state(x.adcs_current_state_1, &a);
        if (a.reported) init->adcs_control = a.control_mode;
        // The blob sends one every ~9 s, so an hour-old one means it is running
        if (s->now_ms - s->ext_ms < 3600000LL) init->ext_beacon = 1;
    }
}

// ---- report ---------------------------------------------------------------------

static void age_text(long long now, long long t, char *out, size_t n)
{
    if (t <= 0) {
        snprintf(out, n, "never");
        return;
    }
    long long s = (now - t) / 1000;
    if (s < 0) snprintf(out, n, "in the future");
    else if (s < 3600) snprintf(out, n, "%lldm ago", s / 60);
    else if (s < 86400) snprintf(out, n, "%lldh %02lldm ago", s / 3600, (s % 3600) / 60);
    else snprintf(out, n, "%lldd %lldh ago", s / 86400, (s % 86400) / 3600);
}

static void utc_text(long long ms, char *out, size_t n)
{
    if (ms <= 0) {
        snprintf(out, n, "-");
        return;
    }
    time_t t = (time_t)(ms / 1000);
    struct tm tm;
    gmtime_r(&t, &tm);
    strftime(out, n, "%Y-%m-%d %H:%M:%SZ", &tm);
}

int plan_status_report(const plan_status_t *s, plan_text_t *out)
{
    char a[64], u[40], nm[32], n2[16], n3[16], up[40];
    static const char *const ORIGIN[ORIGIN_N] = { "this station", "SatNOGS (decoded here)" };
    plan_text_puts(out, "Last heard\n");
    if (s->sn_last_end_ms) {
        age_text(s->now_ms, s->sn_last_end_ms, a, sizeof a);
        utc_text(s->sn_last_end_ms, u, sizeof u);
        plan_text_printf(out, "  SatNOGS network      %s (%s), %s, %d frames, observation %ld\n",
                         a, u, s->sn_last_station, s->sn_last_frames, s->sn_last_id);
    } else {
        plan_text_printf(out, "  SatNOGS network      nothing with frames in the %d hour(s) listed\n",
                         s->sn_hours_listed);
    }
    for (int o = 0; o < ORIGIN_N; ++o) {
        age_text(s->now_ms, s->last_beacon_ms[o], a, sizeof a);
        utc_text(s->last_beacon_ms[o], u, sizeof u);
        plan_text_printf(out, "  %-22s beacon %s (%s)\n", ORIGIN[o], a, u);
    }
    age_text(s->now_ms, s->sn_newest_listing_ms, a, sizeof a);
    plan_text_printf(out, "  SatNOGS listings: %d of the last 25 hours cached, newest %s\n",
                     s->sn_hours_listed, a);

    if (s->have_basic) {
        COMMS_beacon_basic_packet_t b;
        memcpy(&b, s->basic, sizeof b);
        age_text(s->now_ms, s->basic_ms, a, sizeof a);
        utc_text(s->basic_ms - (long long) b.uptime_ms, up, sizeof up);
        plan_text_printf(out, "\nLatest beacon (%s, %s)\n", a, ORIGIN[s->basic_origin]);
        plan_text_printf(out, "  state %s, EPS %s, battery %.2f V %u%%, PCU in %.1f W out %.1f W\n",
                         beacon_enum_name(BEACON_ENUM_OP_STATE, b.cts1_operation_state, nm, sizeof nm),
                         beacon_enum_name(BEACON_ENUM_EPS_MODE, b.eps_mode_enum, n2, sizeof n2),
                         b.eps_battery_voltage_mV / 1000.0, b.eps_battery_percent,
                         b.eps_total_pcu_power_input_cW / 100.0, b.eps_total_pcu_power_output_cW / 100.0);
        plan_text_printf(out, "  uptime %.1f h (up since %s), last reboot %s\n",
                         b.uptime_ms / 3600000.0,
                         up,
                         beacon_enum_name(BEACON_ENUM_REBOOT_REASON, b.reboot_reason, nm, sizeof nm));
        plan_text_printf(out, "  telecommands queued %u, pending %u; %.1f h since the last uplink\n",
                         b.total_tcmd_queued_count, b.pending_queued_tcmd_count,
                         b.duration_since_last_uplink_ms / 3600000.0);
        plan_text_printf(out, "  clock %+.1f s against the ground; GNSS %s, MPI %s\n",
                         ((long long) b.unix_epoch_time_ms - s->basic_ms) / 1000.0,
                         beacon_enum_name(BEACON_ENUM_GNSS_RX_MODE, b.gnss_rx_mode_enum, nm, sizeof nm),
                         beacon_enum_name(BEACON_ENUM_MPI_TRANSCEIVER, b.mpi_transceiver_state_enum, n2, sizeof n2));
        plan_text_printf(out, "  message \"%.41s\"\n", b.friendly_message);
    }
    if (s->have_ext) {
        COMMS_beacon_extended_packet_t x;
        memcpy(&x, s->ext, sizeof x);
        beacon_ext_adcs_state_t ad;
        beacon_ext_adcs_state(x.adcs_current_state_1, &ad);
        age_text(s->now_ms, s->ext_ms, a, sizeof a);
        if (ad.reported)
            plan_text_printf(out, "  ADCS (%s): run %s, estimation %s, control %s, "
                             "roll %.1f pitch %.1f yaw %.1f deg\n", a,
                             beacon_enum_name(BEACON_ENUM_ADCS_RUN_MODE, ad.run_mode, nm, sizeof nm),
                             beacon_enum_name(BEACON_ENUM_ADCS_ESTIMATION_MODE, ad.estimation_mode, n2, sizeof n2),
                             beacon_enum_name(BEACON_ENUM_ADCS_CONTROL_MODE, ad.control_mode, n3, sizeof n3),
                             x.adcs_estimated_roll_angle_cdeg / 100.0,
                             x.adcs_estimated_pitch_angle_cdeg / 100.0,
                             x.adcs_estimated_yaw_angle_cdeg / 100.0);
        else
            plan_text_printf(out, "  ADCS (%s): no answer to the blob's query\n", a);
    }

    plan_text_puts(out, "\nLast 24 hours        this station   SatNOGS\n");
    static const char *const TYPES[PT_N] = { "basic beacons", "extended beacons", "log messages",
                                             "tcmd responses", "bulk file chunks", "other" };
    for (int t = 0; t < PT_N; ++t)
        plan_text_printf(out, "  %-18s %12d %9d\n", TYPES[t], s->counts[t][0], s->counts[t][1]);
    plan_text_printf(out, "  %-18s %12d %9d\n", "passes", s->passes[0], s->passes[1]);
    age_text(s->now_ms, s->last_sent_ms, a, sizeof a);
    plan_text_printf(out, "  telecommands sent %d (last %s); SatNOGS observations %d, %d with frames\n",
                     s->sent_24h, a, s->sn_obs_24h, s->sn_heard_24h);
    for (int i = 0; i < s->n_reboots; ++i) {
        utc_text(s->reboots[i].boot_ms, u, sizeof u);
        plan_text_printf(out, "  reboot at %s (%s) after %.1f h up\n", u,
                         beacon_enum_name(BEACON_ENUM_REBOOT_REASON, (uint8_t) s->reboots[i].reason,
                                          nm, sizeof nm), s->reboots[i].up_before_h);
    }
    plan_text_puts(out, "\n  housekeeping               n      min      max     last\n");
    for (int i = 0; i < s->n_series; ++i) {
        const status_series_t *x = &s->series[i];
        if (x->n == 0) {
            plan_text_printf(out, "  %-24.24s %4d\n", x->label, 0);
            continue;
        }
        plan_text_printf(out, "  %-24.24s %4d %8.2f %8.2f %8.2f %s\n", x->label, x->n, x->min,
                         x->max, x->last, x->unit);
    }
    return 0;
}
