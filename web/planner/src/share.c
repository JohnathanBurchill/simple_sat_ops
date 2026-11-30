#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bridge.h"
#include "model.h"
#include "plan_summary.h"
#include "share.h"
#include "ui.h"
#include "version.h"

int share_write_file(const char *path, const char *data, size_t n)
{
    FILE *f = fopen(path, "wb");
    if (f == NULL) return -1;
    size_t w = fwrite(data, 1, n, f);
    fclose(f);
    return w == n ? 0 : -1;
}

int share_summary_png(State *state, const char *path, char *err, int errn)
{
    PlanModel *m = &state->model;
    plan_summary_info_t info = { 0 };
    char maker[160];
    info.uplink_s = plan_uplink_seconds(&m->entries, &m->cctx, NULL);
    info.queued_before = -1;
    snprintf(maker, sizeof maker, "web mission_planner %s", BUILD_VERSION);
    info.maker = maker;
    return plan_summary_png(&m->plan, &m->rows, &m->entries, &m->findings, &info, FONT_PATH_MONO, path, err, (size_t) errn);
}

static void download_text(State *state, const char *name, const plan_text_t *t, const char *mime)
{
    char path[160];
    snprintf(path, sizeof path, "%s/%s", OUT_DIR, name);
    if (share_write_file(path, t->s ? t->s : "", t->n) != 0) {
        ui_toast(state, COL_ERROR, "Could not write %s", name);
        return;
    }
    js_download(path, name, mime);
}

void share_download_agenda(State *state)
{
    PlanModel *m = &state->model;
    char name[96];
    snprintf(name, sizeof name, "%s_agenda.txt", m->name);
    download_text(state, name, &m->file, "text/plain");
    if (m->hold[0]) {
        ui_toast(state, COL_WARN, "Saved %s with its commands held: %s", name, m->hold);
        state->ui.tab = TAB_FINDINGS;
    } else {
        ui_toast(state, COL_OK, "Saved %s", name);
    }
}

void share_download_csv(State *state)
{
    PlanModel *m = &state->model;
    if (m->hold[0]) {
        ui_toast(state, COL_ERROR, "No sheet while the commands are held: %s", m->hold);
        state->ui.tab = TAB_FINDINGS;
        return;
    }
    plan_text_t csv = { 0 };
    if (plan_csv_render(&m->plan, &m->rows, &csv) != 0) {
        plan_text_free(&csv);
        ui_toast(state, COL_ERROR, "Out of memory");
        return;
    }
    char name[96];
    snprintf(name, sizeof name, "%s_agenda.csv", m->name);
    download_text(state, name, &csv, "text/csv");
    plan_text_free(&csv);
    ui_toast(state, COL_OK, "Saved %s: in the Google Sheet, File, Import, Upload, Insert new sheet", name);
}

void share_download_summary(State *state)
{
    char path[160], name[96], err[256] = "";
    snprintf(name, sizeof name, "%s_agenda_summary.png", state->model.name);
    snprintf(path, sizeof path, "%s/%s", OUT_DIR, name);
    if (share_summary_png(state, path, err, sizeof err) != 0) {
        ui_toast(state, COL_ERROR, "%s", err);
        return;
    }
    js_download(path, name, "image/png");
}

void share_copy_sheet(State *state)
{
    PlanModel *m = &state->model;
    if (m->hold[0]) {
        // Let go of the clipboard write the click started
        js_copy_cancel();
        ui_toast(state, COL_ERROR, "No table while the commands are held: %s", m->hold);
        state->ui.tab = TAB_FINDINGS;
        return;
    }
    plan_text_t html = { 0 }, text = { 0 };
    char hp[96], tp[96];
    snprintf(hp, sizeof hp, "%s/sheet.html", OUT_DIR);
    snprintf(tp, sizeof tp, "%s/sheet.txt", OUT_DIR);
    int ok = plan_sheet_html(&m->plan, &m->rows, &html) == 0 && plan_sheet_tsv(&m->plan, &m->rows, &text) == 0
             && share_write_file(hp, html.s ? html.s : "", html.n) == 0
             && share_write_file(tp, text.s ? text.s : "", text.n) == 0;
    plan_text_free(&html);
    plan_text_free(&text);
    if (!ok) {
        js_copy_cancel();
        ui_toast(state, COL_ERROR, "Could not make the table");
        return;
    }
    js_copy_rich(hp, tp);
    ui_toast(state, COL_OK, "Copied the table: in the day's tab of the Google Sheet, click column B where the section starts and paste");
}

void share_copy_summary(State *state)
{
    char path[160], err[256] = "";
    snprintf(path, sizeof path, "%s/summary_clip.png", OUT_DIR);
    if (share_summary_png(state, path, err, sizeof err) != 0) {
        js_copy_cancel();
        ui_toast(state, COL_ERROR, "%s", err);
        return;
    }
    js_copy_png(path);
    ui_toast(state, COL_OK, "Copied the picture: paste it into the approval post on Discord");
}

void share_copy_text(State *state, int which)
{
    const plan_text_t *t = which == 0 ? &state->model.agenda : &state->model.file;
    char path[96];
    snprintf(path, sizeof path, "%s/clip.txt", OUT_DIR);
    if (share_write_file(path, t->s ? t->s : "", t->n) == 0) {
        js_copy_file(path);
        ui_toast(state, COL_OK, "Copied the %s", which == 0 ? "agenda's table and commands" : "agenda file");
    }
}
