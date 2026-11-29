#ifndef UI_H
#define UI_H

#include "structs.h"

void ui_init(State *state);
// Lay the page out, acting on this frame's clicks as it goes
Clay_RenderCommandArray ui_layout(State *state);
// Keyboard: the text box being edited, else the shortcuts
void ui_keys(State *state);
void ui_draw_custom(State *state, void *data, Clay_BoundingBox box);
// Toasts, the timeline's tooltip and ghosts
void ui_draw_overlay(State *state);
void ui_toast(State *state, Clay_Color color, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
// Close the text box, keeping what was typed when commit is set
void ui_stop_edit(State *state, int commit);
// Select an activity or a pass (-1 for neither), committing any edit to
// the one selected before
void ui_select(State *state, int act, int pass);
void ui_open_preview(State *state);
// The model changed: refresh what the views keep about it
void ui_model_changed(State *state);

#endif // UI_H
