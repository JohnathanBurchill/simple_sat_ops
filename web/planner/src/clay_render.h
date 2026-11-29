#ifndef CLAY_RENDER_H
#define CLAY_RENDER_H

#include "structs.h"

// Clay's render commands drawn with raylib through gfx (CSS pixels on a
// high-DPI canvas). Adapted from sso_viewers' ui/clay_render_raylib.c,
// itself from Clay 0.14's reference raylib renderer.

Clay_Dimensions clay_measure(Clay_StringSlice text, Clay_TextElementConfig *config, void *user);
void clay_render(State *state, Clay_RenderCommandArray commands);

#endif // CLAY_RENDER_H
