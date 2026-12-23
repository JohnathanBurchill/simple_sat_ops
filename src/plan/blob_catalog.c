/*

    Simple Satellite Operations  blob_catalog.c

    See blob_catalog.h.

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

#include "blob_catalog.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

static const char *const RING_KEYWORDS[] = {
    "STOP", "FAKE", "TRACK_MPI", "NO_EPS_CTRL", "GOOD_ONLY", NULL,
};

// The key=value arguments camera_capture_v3 takes; it refuses any other
static const char *const CAMERA_V3_OPTIONS[] = {
    "power_after=auto", "power_after=on", "power_after=off",
    "keep_img=true", "keep_img=false", NULL,
};

#define BEACON(v) { "blobs/extended_beacon_" v ".blob", "uu", 1, NULL, BLOB_RESCHEDULES, \
    "<interval_ms>[;<history_count>]", \
    "Extended beacon every interval (0: once; at least 2500 ms); v5 and later also " \
    "downlink history_count stored beacons per run." }

const blob_info_t BLOB_CATALOG[] = {
    { "blobs/hello_world_v1.blob", "*", 0, NULL, 0, "<anything>", "Answers 'Hello world from blob'." },
    { "blobs/copy_file_v1.blob", "ffuu", 4, NULL, BLOB_READS_FILE | BLOB_WRITES_FILE,
      "<in_path>;<out_path>;<start_offset>;<byte_count>", "Copy part of a file (0;0: all)." },
    { "blobs/bulk_downlink_start_v2.blob", "fuu", 3, NULL, BLOB_DOWNLINKS | BLOB_READS_FILE,
      "<file>;<start_offset>;<byte_count>", "Bulk downlink (0;0: up to 1 MB); fixes the "
      "40-use bug of comms_bulk_file_downlink_start." },
    { "blobs/bulk_downlink_start_v3.blob", "fuu", 3, NULL, BLOB_DOWNLINKS | BLOB_READS_FILE,
      "<file>;<start_offset>;<byte_count>", "As v2, with checksums of exactly the bytes sent." },
    BEACON("v2"),
    BEACON("v3"),
    BEACON("v4"),
    BEACON("v5"),
    BEACON("v6"),
    BEACON("v7"),
    { "blobs/enable_ax100_uart_fifo_v1.blob", "*", 0, NULL, 0, "0 (ignored)",
      "Turn on the AX100 UART's FIFO, which the flight firmware leaves off by mistake; "
      "nothing when it is on." },
    { "blobs/adcs_get_latest_sd_file_v1.blob", "u", 1, NULL, BLOB_DOWNLINKS, "0",
      "Copy the newest ADCS SD-card file into LittleFS and downlink it." },
    { "blobs/adcs_get_latest_sd_file_v2.blob", "u", 1, NULL, BLOB_DOWNLINKS, "0",
      "As v1." },
    { "blobs/gnss_bestxyzb_ring_v1.blob", "uu", 2, NULL, BLOB_RESCHEDULES,
      "<interval_ms>;<downlink_n>", "BESTXYZB samples into a RAM ring, downlinked at random." },
    { "blobs/gnss_bestxyzb_ring_v2.blob", "uuk", 2, RING_KEYWORDS,
      BLOB_RESCHEDULES | BLOB_GNSS_POWER,
      "<interval_ms>;<downlink_n>[;STOP|FAKE|TRACK_MPI|NO_EPS_CTRL|GOOD_ONLY]",
      "BESTXYZB fixes into a ring of files; powers the GNSS by battery and sun (off below "
      "14 V, on at 15 V in sun) unless NO_EPS_CTRL; syncs the clock; STOP cancels it." },
    { "blobs/get_file_map_v1.blob", "fv*", 1, NULL, BLOB_READS_FILE,
      "<file>[;minimum_null_length=N][;crc16_chunk_size=N]",
      "Hashes, empty ranges and per-chunk CRC16s of a file." },
    { "blobs/analyze_mpi_data_v1.blob", "fv*", 1, NULL, BLOB_READS_FILE,
      "<file>[;strong_threshold_dn=N][;warmup_frames=N]", "Summarise an MPI data file." },
    { "blobs/analyze_mpi_data_v2.blob", "fv*", 1, NULL, BLOB_READS_FILE,
      "<file>[;strong_threshold_dn=N][;warmup_frames=N]", "Summarise an MPI data file." },
    { "blobs/adcs_tweak_config_v1.blob", "uuuuuww", 7, NULL, 0,
      "<set_id>;<get_id>;<length_bytes>;<offset_bits>;<length_bits>;<encoding>;<value>",
      "Change one field of an ADCS configuration frame." },
    { "blobs/camera_capture_v2.blob", "fl", 2, NULL, BLOB_WRITES_FILE,
      "<img_file>;<d|m|n|s>", "Picture without v1's early cut-off; also writes a .jpg." },
    { "blobs/camera_capture_v3.blob", "flk*", 2, CAMERA_V3_OPTIONS, BLOB_WRITES_FILE,
      "<img_file>;<d|m|n|s>[;power_after=auto|on|off][;keep_img=true|false]",
      "As v2, and sets the camera up itself when it is off; keeps only the .jpg unless "
      "keep_img=true." },
};
const int BLOB_CATALOG_COUNT = (int)(sizeof BLOB_CATALOG / sizeof BLOB_CATALOG[0]);

const blob_info_t *blob_find(const char *path)
{
    for (int i = 0; i < BLOB_CATALOG_COUNT; ++i)
        if (strcmp(BLOB_CATALOG[i].path, path) == 0) return &BLOB_CATALOG[i];
    return NULL;
}

void blob_arg(const char *args, int n, char *out, size_t on)
{
    const char *p = args;
    for (int i = 0; i < n; ++i) {
        p = strchr(p, ';');
        if (!p) {
            out[0] = '\0';
            return;
        }
        p++;
    }
    size_t len = strcspn(p, ";");
    if (len >= on) len = on - 1;
    memcpy(out, p, len);
    out[len] = '\0';
}

static int count_args(const char *args)
{
    if (args[0] == '\0') return 0;
    int n = 1;
    for (const char *p = args; *p; ++p)
        if (*p == ';') n++;
    return n;
}

static int is_uint(const char *s)
{
    if (!*s) return 0;
    for (; *s; ++s)
        if (!isdigit((unsigned char) *s)) return 0;
    return 1;
}

static int keyword_ok(const char *kw, const char *const *allowed)
{
    for (int i = 0; allowed && allowed[i]; ++i)
        if (strcasecmp(kw, allowed[i]) == 0) return 1;
    return 0;
}

int blob_has_keyword(const char *args, const char *kw)
{
    char buf[512];
    snprintf(buf, sizeof buf, "%s", args);
    for (char *save = NULL, *t = strtok_r(buf, ";|", &save); t; t = strtok_r(NULL, ";|", &save))
        if (strcasecmp(t, kw) == 0) return 1;
    return 0;
}

int blob_check_args(const blob_info_t *b, const char *args, char *msg, size_t n)
{
    if (strcmp(b->pattern, "*") == 0) return 0;
    int have = count_args(args);
    size_t plen = strlen(b->pattern);
    int repeats = plen > 0 && b->pattern[plen - 1] == '*';
    int max = repeats ? 1 << 20 : (int) plen;
    if (have < b->required || have > max) {
        snprintf(msg, n, "%s takes %s (%d given)", b->path, b->usage, have);
        return -1;
    }
    for (int i = 0; i < have; ++i) {
        char a[256];
        blob_arg(args, i, a, sizeof a);
        int pi = i < (int) plen - (repeats ? 1 : 0) ? i : (int) plen - 2;
        char kind = b->pattern[pi];
        int ok = 1;
        switch (kind) {
            case 'u': ok = is_uint(a); break;
            case 'f': ok = a[0] != '\0' && strchr(a, ' ') == NULL; break;
            case 'l': ok = strlen(a) == 1 && strchr("dmns", a[0]) != NULL; break;
            case 'v': ok = strchr(a, '=') != NULL && a[0] != '='; break;
            case 'w': ok = a[0] != '\0'; break;
            case 'k': {
                char buf[256];
                snprintf(buf, sizeof buf, "%s", a);
                ok = buf[0] != '\0';
                for (char *save = NULL, *t = strtok_r(buf, "|", &save); ok && t;
                     t = strtok_r(NULL, "|", &save))
                    ok = keyword_ok(t, b->keywords);
                break;
            }
        }
        if (!ok) {
            snprintf(msg, n, "%s argument %d '%s' does not fit %s", b->path, i + 1, a, b->usage);
            return -1;
        }
    }
    return 0;
}

int blob_split_exec(const char *cmd, char *path, size_t pn, char *buffer, size_t bn,
                    char *args, size_t an)
{
    if (strncmp(cmd, "CTS1+", 5) == 0) cmd += 5;
    const char *name = "exec_blob_from_fs(";
    if (strncmp(cmd, name, strlen(name)) != 0) return -1;
    const char *a = cmd + strlen(name);
    const char *close = strchr(a, ')');
    if (!close) return -1;
    const char *c1 = memchr(a, ',', (size_t)(close - a));
    if (!c1) return -1;
    const char *c2 = memchr(c1 + 1, ',', (size_t)(close - c1 - 1));
    if (!c2) return -1;
    if (memchr(c2 + 1, ',', (size_t)(close - c2 - 1))) return -1;
    snprintf(path, pn, "%.*s", (int)(c1 - a), a);
    snprintf(buffer, bn, "%.*s", (int)(c2 - c1 - 1), c1 + 1);
    snprintf(args, an, "%.*s", (int)(close - c2 - 1), c2 + 1);
    return 0;
}
