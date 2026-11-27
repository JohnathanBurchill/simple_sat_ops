/*

    Simple Satellite Operations  utils/mission_planner.c

    Plan a pass's agenda for FrontierSat: build it from activities -- the
    pass preamble, the beacon, ADCS modes and pointing, an MPI run aimed
    at an auroral, cusp or STEVE crossing or the Earth's shadow, a GNSS
    session, a picture, a downlink, any telecommand -- check it, and
    export it in the CalgaryToSpace layout for simple_sat_ops to uplink
    (--tc-file). The screen shows the orbit (passes over the station,
    sunlight, the regions) alongside what each subsystem will be doing,
    and the spacecraft's status: when it was last heard, its latest
    beacon, and its last 24 hours.

    Without a terminal it imports, checks, prints and exports plans and
    reports the status, for scripts and tests.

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

#include "argparse.h"
#include "mission_planner_data.h"
#include "mission_planner_tui.h"
#include "plan_export.h"
#include "plan_io.h"
#include "sso_paths.h"
#include "sso_version.h"
#include "tcmd_lint.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#define OPTW 40

typedef struct {
    char plan[1024];
    char import[1024];
    char out[1024];
    char tle[1024];
    char db[1024];
    char archive[1024];
    char lister[1024];
    char summary[1024];
    char font[1024];
    int do_check, do_export, do_print, do_status, do_csv;
    int offline, force, allow_errors, allow_dangers;
} args_t;

static int parse_args(args_t *a, int argc, char **argv, int help)
{
    int ntokens = help ? 1 : argc - 1;
    for (int t = 0; t < ntokens; ++t) {
        const char *arg = help ? "" : argv[t + 1];
        int matched = 0;
        if ((a->plan[0] == '\0' && arg[0] != '-') || help) {
            if (help) parse_help_line(OPTW, "[plan]", "the .plan file to open, check or export");
            else snprintf(a->plan, sizeof a->plan, "%s", arg);
            matched = 1;
        }
#define OPT_FLAG(name, field, text) \
        if (strcmp(arg, name) == 0 || help) { \
            if (help) { parse_help_line(OPTW, name, text); } \
            else { a->field = 1; } \
            matched = 1; \
        }
#define OPT_PATH(name, field, shown, text) \
        if (strncmp(arg, name, strlen(name)) == 0 || help) { \
            if (help) { parse_help_line(OPTW, shown, text); } \
            else { snprintf(a->field, sizeof a->field, "%s", arg + strlen(name)); } \
            matched = 1; \
        }
        if (strcmp(arg, "-h") == 0 || strcmp(arg, "--help") == 0 || help) {
            if (help) parse_help_line(OPTW, "-h, --help", "show this help and exit");
            else { parse_args(a, argc, argv, HELP_BRIEF); return PARSE_HELP; }
            matched = 1;
        }
        if (strcmp(arg, "-V") == 0 || strcmp(arg, "--version") == 0 || help) {
            if (help) parse_help_line(OPTW, "-V, --version", "print the build commit and exit");
            matched = 1;
        }
        OPT_FLAG("--check", do_check, "check the plan and list what is wrong; exit 4 on an error")
        OPT_FLAG("--export", do_export, "write the agenda and the team CSV (see --out)")
        OPT_FLAG("--print", do_print, "print the agenda to standard output")
        OPT_FLAG("--status", do_status, "print the spacecraft's status and its last 24 hours")
        OPT_PATH("--summary=", summary, "--summary=<file.png>",
                 "draw the plan as the team's sheet with what the checks found, to post for "
                 "approval, and put it on the clipboard where there is one")
        OPT_PATH("--font=", font, "--font=<file.ttf>",
                 "the monospace TrueType font for --summary and p (default: Menlo, DejaVu Sans "
                 "Mono or Liberation Mono, the first found)")
        OPT_PATH("--import=", import, "--import=<agenda|csv>",
                 "read an agenda's table or a team CSV into a plan (see --out)")
        OPT_PATH("--out=", out, "--out=<path>",
                 "--import: the plan to write (default: standard output); --export: the "
                 "directory (default: the data root's Operations/Agendas)")
        OPT_PATH("--tle=", tle, "--tle=<file>",
                 "TLE file (default: the packet database's FrontierSat TLE nearest the window)")
        OPT_PATH("--db=", db, "--db=<path>", "packet database (default: $SSO_PACKET_DB, then "
                 "the data root's packet_db.sqlite)")
        OPT_PATH("--archive=", archive, "--archive=<dir>", "SatNOGS archive (default: the data "
                 "root's satnogs_archive)")
        OPT_PATH("--list-script=", lister, "--list-script=<path>",
                 "satnogs_list_hour.sh to run (default: found on PATH)")
        OPT_FLAG("--offline", offline, "never ask SatNOGS for listings; read the caches only")
        OPT_FLAG("--force", force, "--export: overwrite an agenda of the same name")
        OPT_FLAG("--ignore-at-your-peril-all-tc-errors", allow_errors,
                 "--export: write the agenda despite errors")
        OPT_FLAG("--ignore-at-your-peril-dangerous-tcmds", allow_dangers,
                 "--export: write it despite brick-risk commands")
#undef OPT_FLAG
#undef OPT_PATH
        if (!matched && !help) {
            fprintf(stderr, "mission_planner: unknown option '%s' (try --help)\n", arg);
            return PARSE_ERROR;
        }
    }
    if (help) {
        printf("\nWith no --check, --export, --print, --summary, --status or --import, opens the\n"
               "planner.\n"
               "Times in a plan: YYYY-MM-DDTHH:MM:SSZ, 0 (run on arrival), or relative to the\n"
               "uplink pass, aos+90s, los+2m, los-30s. Agenda names use Edmonton time.\n");
    }
    return PARSE_OK;
}

// ---- headless ------------------------------------------------------------------

static int load_plan(mp_app_t *a, const char *path)
{
    char err[512];
    if (plan_load(&a->plan, path, err, sizeof err) != 0) {
        fprintf(stderr, "mission_planner: %s\n", err);
        return -1;
    }
    snprintf(a->plan_path, sizeof a->plan_path, "%s", path);
    return 0;
}

// The orbit is needed only to re-check snapped MPI runs.
static int needs_orbit(const plan_t *p)
{
    for (int i = 0; i < p->n_act; ++i)
        if (strcmp(p->act[i].kind->name, "mpi_run") == 0 && plan_get(&p->act[i], "snapped")[0])
            return 1;
    return 0;
}

static void print_findings(const mp_app_t *a, FILE *f)
{
    for (int i = 0; i < a->findings.n; ++i) {
        const plan_finding_t *x = &a->findings.v[i];
        char when[32] = "";
        if (x->t_ms > 0) plan_format_iso(x->t_ms, when, sizeof when);
        char where[64] = "";
        if (x->act >= 0 && x->act < a->plan.n_act)
            snprintf(where, sizeof where, " [%d %s]", x->act + 1, a->plan.act[x->act].kind->name);
        fprintf(f, "%s: %s %s%s%s%s: %s\n", a->plan_path[0] ? a->plan_path : "plan",
                plan_sev_label(x->sev), x->code, where, when[0] ? " " : "", when, x->msg);
    }
}

static int cmd_import(const args_t *g)
{
    size_t len = 0;
    char *text = plan_slurp(g->import, &len);
    if (!text) {
        fprintf(stderr, "mission_planner: cannot read %s: %s\n", g->import, strerror(errno));
        return 1;
    }
    plan_t p;
    plan_init(&p);
    char err[512] = "";
    int n;
    const char *dot = strrchr(g->import, '.');
    if (dot && strcasecmp(dot, ".csv") == 0) {
        n = plan_import_csv(&p, text, err, sizeof err);
    } else {
        long long anchor = 0;
        if (plan_agenda_anchor(text, &anchor) != 0) {
            fprintf(stderr, "mission_planner: %s has no timed telecommands to place its table's "
                    "times by\n", g->import);
            free(text);
            return 1;
        }
        n = plan_import_table(&p, text, anchor, err, sizeof err);
        // The team's current sheets count @tssent from the uplink AOS
        // plus one second, so the earliest one dates the uplink.
        if (n > 0 && p.aos_ms == 0) {
            int any_auto = 0;
            for (int i = 0; i < p.n_act; ++i)
                if (strcmp(plan_get(&p.act[i], "tssent"), "auto") == 0) any_auto = 1;
            if (any_auto) p.aos_ms = anchor - 1000;
        }
    }
    free(text);
    if (n < 0) {
        fprintf(stderr, "mission_planner: %s: %s\n", g->import, err);
        plan_free(&p);
        return 1;
    }
    // A sheet's own Notes row is its title; otherwise say where it came from
    const char *base = strrchr(g->import, '/');
    if (!p.title[0])
        snprintf(p.title, sizeof p.title, "imported from %.100s", base ? base + 1 : g->import);
    int rc = 0;
    if (g->out[0]) {
        if (plan_save(&p, g->out, err, sizeof err) != 0) {
            fprintf(stderr, "mission_planner: %s\n", err);
            rc = 1;
        } else {
            fprintf(stderr, "mission_planner: %d rows from %s into %s\n", n, g->import, g->out);
        }
    } else {
        plan_text_t t = {0};
        plan_write_text(&p, &t);
        fputs(t.s ? t.s : "", stdout);
        plan_text_free(&t);
    }
    plan_free(&p);
    return rc;
}


static int cmd_plan(const args_t *g, mp_app_t *a)
{
    if (load_plan(a, g->plan) != 0) return 1;
    if (!g->do_print) {
        mp_status_reload(a);
        if (!a->status.db_ok) fprintf(stderr, "mission_planner: %s (checking without the "
                                      "spacecraft's status)\n", a->status.db_err);
        if (needs_orbit(&a->plan)) {
            long long t0 = a->plan.aos_ms ? a->plan.aos_ms - 3600000LL : (long long) time(NULL) * 1000;
            mp_orbit_start(a, t0, t0 + MP_ORBIT_HOURS * 3600000LL);
            mp_orbit_wait(a);
            if (!a->orbit.ready) fprintf(stderr, "mission_planner: %s\n", a->orbit.err);
        }
    }
    mp_recompute(a);
    if (g->do_print) {
        if (a->build_err[0]) {
            fprintf(stderr, "mission_planner: %s\n", a->build_err);
            return 1;
        }
        plan_text_t t = {0};
        plan_agenda_render(&a->rows, &a->entries, &t);
        fputs(t.s ? t.s : "", stdout);
        plan_text_free(&t);
        return 0;
    }
    int count[4];
    plan_findings_count(&a->findings, count);
    print_findings(a, stdout);
    printf("%s: %d lines, %d timed for the on-board agenda; %d error(s), %d danger(s), "
           "%d warning(s), %d note(s)\n", a->plan_path, a->entries.n,
           plan_queue_entries(&a->entries), count[SEV_ERROR], count[SEV_DANGER],
           count[SEV_WARN], count[SEV_INFO]);
    if (g->summary[0]) {
        char err[512], why[160];
        if (mp_summary(a, g->summary, err, sizeof err) != 0) {
            fprintf(stderr, "mission_planner: %s\n", err);
            return 1;
        }
        if (mp_clipboard_png(g->summary, why, sizeof why) == 0)
            printf("wrote %s and put it on the clipboard\n", g->summary);
        else
            printf("wrote %s (%s)\n", g->summary, why);
    }
    if (!g->do_export) return count[SEV_ERROR] || count[SEV_DANGER] ? 4 : 0;

    tcmd_gate_decision_t gate = tcmd_lint_gate_decision(count[SEV_ERROR], count[SEV_DANGER],
                                                        g->allow_errors, g->allow_dangers);
    if (gate == TCMD_GATE_BLOCK_DANGER) {
        fprintf(stderr, "mission_planner: not exported: a brick-risk command (pass "
                "--ignore-at-your-peril-dangerous-tcmds to write it anyway)\n");
        return 4;
    }
    if (gate == TCMD_GATE_BLOCK_ERROR) {
        fprintf(stderr, "mission_planner: not exported: fix the errors (or pass "
                "--ignore-at-your-peril-all-tc-errors)\n");
        return 4;
    }
    char dir[1024], path[1200], err[512];
    if (g->out[0]) snprintf(dir, sizeof dir, "%s", g->out);
    else snprintf(dir, sizeof dir, "%s/Agendas", sso_operations_dir());
    if (mp_export(a, dir, g->force, path, sizeof path, err, sizeof err) != 0) {
        fprintf(stderr, "mission_planner: %s\n", err);
        return 1;
    }
    int warns = 0, dangers = 0;
    int errors = tcmd_lint_file(path, stderr, &warns, &dangers);
    printf("wrote %s and its .csv; simple_sat_ops' startup lint: %d error(s), %d danger(s), "
           "%d warning(s)\n", path, errors, dangers, warns);
    return errors || dangers ? 4 : 0;
}

static int cmd_status(const args_t *g, mp_app_t *a)
{
    if (!g->offline) {
        mp_satnogs_refresh(a, 0, 2);
        // At most the two recent hours, a few seconds each
        for (int k = 0; k < 400 && (a->job.running || a->sn_queued); ++k) {
            mp_satnogs_poll(a);
            usleep(50000);
        }
        if (a->sn_msg[0]) fprintf(stderr, "mission_planner: %s\n", a->sn_msg);
    }
    mp_status_reload(a);
    if (!a->status.db_ok) fprintf(stderr, "mission_planner: %s\n", a->status.db_err);
    plan_text_t t = {0};
    plan_status_report(&a->status, &t);
    fputs(t.s ? t.s : "", stdout);
    plan_text_free(&t);
    return 0;
}

int main(int argc, char **argv)
{
    if (sso_version_handle(argc, argv, "mission_planner")) return 0;
    args_t g = {0};
    switch (parse_args(&g, argc, argv, HELP_OFF)) {
        case PARSE_HELP:  return 0;
        case PARSE_ERROR: return 1;
    }
    // The team names agendas in Edmonton time
    setenv("TZ", "America/Edmonton", 1);
    tzset();

    if (g.import[0]) return cmd_import(&g);

    mp_app_t *a = calloc(1, sizeof *a);
    if (!a) return 1;
    mp_init(a);
    if (g.tle[0]) snprintf(a->tle_path, sizeof a->tle_path, "%s", g.tle);
    if (g.db[0]) snprintf(a->db_path, sizeof a->db_path, "%s", g.db);
    if (g.archive[0]) snprintf(a->archive, sizeof a->archive, "%s", g.archive);
    if (g.lister[0]) snprintf(a->lister, sizeof a->lister, "%s", g.lister);
    if (g.font[0]) snprintf(a->font, sizeof a->font, "%s", g.font);

    int rc;
    if (g.do_status) {
        rc = cmd_status(&g, a);
    } else if (g.do_check || g.do_export || g.do_print || g.summary[0]) {
        if (!g.plan[0]) {
            fprintf(stderr, "mission_planner: --check, --export, --print and --summary need a "
                    "plan file\n");
            rc = 1;
        } else {
            rc = cmd_plan(&g, a);
        }
    } else {
        if (g.plan[0] && access(g.plan, F_OK) == 0 && load_plan(a, g.plan) != 0) {
            rc = 1;
        } else {
            if (g.plan[0]) snprintf(a->plan_path, sizeof a->plan_path, "%s", g.plan);
            rc = mp_tui_run(a, g.offline);
        }
    }
    mp_free(a);
    free(a);
    return rc;
}
