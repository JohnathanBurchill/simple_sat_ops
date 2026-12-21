#ifndef GFX_H
#define GFX_H

#include "structs.h"

// Drawing in CSS pixels on a canvas whose backing store has dpr device
// pixels per CSS pixel. Text is drawn from atlases rasterised at the
// device size, so it is as sharp as the screen allows.

void gfx_fonts_init(State *state);
// Drop every atlas (the pixel ratio changed); they load again on demand.
void gfx_fonts_flush(State *state);
Font *gfx_font(State *state, int family, int css_size);
float gfx_measure(State *state, int family, int css_size, const char *s, int len);
void gfx_text(State *state, int family, int css_size, float x, float y, Clay_Color c, const char *s, int len);
// Text cut to max_w with an ellipsis when it does not fit
void gfx_text_fit(State *state, int family, int css_size, float x, float y, float max_w, Clay_Color c, const char *s);

void gfx_rect(State *state, float x, float y, float w, float h, Clay_Color c);
void gfx_rrect(State *state, float x, float y, float w, float h, float r, Clay_Color c);
void gfx_rrect_line(State *state, float x, float y, float w, float h, float r, float thick, Clay_Color c);
void gfx_grad_h(State *state, float x, float y, float w, float h, Clay_Color a, Clay_Color b);
void gfx_grad_v(State *state, float x, float y, float w, float h, Clay_Color a, Clay_Color b);
void gfx_line(State *state, float x0, float y0, float x1, float y1, float thick, Clay_Color c);
void gfx_circle(State *state, float x, float y, float r, Clay_Color c);
void gfx_triangle(State *state, float x, float y, float size, Clay_Color c);
void gfx_arrow(State *state, float x, float y, float size, float dx, float dy, Clay_Color c);

void gfx_clip_push(State *state, float x, float y, float w, float h);
void gfx_clip_pop(State *state);
void gfx_clip_reset(State *state);

Color gfx_color(Clay_Color c);
Clay_Color col_alpha(Clay_Color c, float a);
Clay_Color col_mix(Clay_Color a, Clay_Color b, float t);

#endif // GFX_H
