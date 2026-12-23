/*

    Simple Satellite Operations  blob_catalog.h

    The blobs FrontierSat can run with exec_blob_from_fs(<path>,0,<args>):
    their argument patterns and side effects, from the firmware repo's
    docs/Mission_Operations/Blobs_List.md (main, 2026-11-27; the camera
    blobs, 2026-12-20). The ground linter checks the three telecommand
    arguments; this checks what goes inside the third, where the blob's
    own arguments are separated by ';'.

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

#ifndef BLOB_CATALOG_H
#define BLOB_CATALOG_H

#include <stddef.h>

// What running the blob does beyond answering
enum {
    // Schedules its own reruns (a positive interval)
    BLOB_RESCHEDULES = 1u << 0,
    // Switches the GNSS channel on and off itself
    BLOB_GNSS_POWER  = 1u << 1,
    // Starts a bulk downlink of the file in its first argument
    BLOB_DOWNLINKS   = 1u << 2,
    // Reads the file in its first argument
    BLOB_READS_FILE  = 1u << 3,
    // Writes the file in its first (camera) or second (copy) argument
    BLOB_WRITES_FILE = 1u << 4,
};

typedef struct {
    const char *path;
    // One char per argument: 'u' unsigned integer, 'f' file path,
    // 'l' camera light (d/m/n/s), 'k' keyword list joined by '|', 'w' a
    // word, 'v' key=value; arguments past `required` are optional, and a
    // trailing '*' repeats the one before it.
    const char *pattern;
    int required;
    // Keywords allowed in a 'k' argument, NULL-terminated
    const char *const *keywords;
    unsigned effects;
    const char *usage;
    const char *help;
} blob_info_t;

extern const blob_info_t BLOB_CATALOG[];
extern const int BLOB_CATALOG_COUNT;

const blob_info_t *blob_find(const char *path);

// Check a blob's ';'-separated arguments against its pattern. Returns 0,
// or -1 with msg describing the first problem.
int blob_check_args(const blob_info_t *b, const char *args, char *msg, size_t n);

// The three arguments of an "exec_blob_from_fs(path,buffer,args)" command
// (with or without the CTS1+ prefix and tags). Returns 0, or -1 when cmd
// is not that command or is not three arguments.
int blob_split_exec(const char *cmd, char *path, size_t pn, char *buffer, size_t bn,
                    char *args, size_t an);

// The n-th (0-based) ';'-separated argument, or "" when there is none.
void blob_arg(const char *args, int n, char *out, size_t on);

// Whether a 'k' argument holds keyword kw (case-insensitive).
int blob_has_keyword(const char *args, const char *kw);

#endif // BLOB_CATALOG_H
