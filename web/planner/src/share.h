#ifndef SHARE_H
#define SHARE_H

#include "structs.h"

// Downloads and the approval picture.

int share_write_file(const char *path, const char *data, size_t n);
// The plan drawn as the team's sheet with its findings (mission_planner's
// p key), into path. Returns 0, or -1 with err set.
int share_summary_png(State *state, const char *path, char *err, int errn);

// The agenda as Save writes it: the plan in its '#:' lines, then the
// table and the commands, held while the checks fail
void share_download_agenda(State *state);
// The team's sheet as CSV, to import into the Google Sheet as a new tab;
// refused while the commands are held, as mission_planner writes none
void share_download_csv(State *state);
void share_download_summary(State *state);
// The section as the team's tab shows it, formatted, on the clipboard to
// paste into the Google Sheet (refused while the commands are held), and
// the approval picture on the clipboard to paste into Discord
void share_copy_sheet(State *state);
void share_copy_summary(State *state);
// 0: the table and commands, 1: the whole file
void share_copy_text(State *state, int which);

#endif // SHARE_H
