#include <math.h>
#include <stdio.h>
#include <string.h>

#include "raylib.h"

#include "gfx.h"

// Printable ASCII plus the few marks the interface uses
static int codepoints[128];
static int n_codepoints;

static const char *const FONT_FILES[FONT_FAMILIES] = {
    FONT_PATH_SANS, FONT_PATH_SANS_SEMI, FONT_PATH_SANS_BOLD, FONT_PATH_MONO,
};

void gfx_fonts_init(State *state)
{
    Fonts *f = &state->fonts;
    n_codepoints = 0;
    for (int c = 32; c < 127; c++) codepoints[n_codepoints++] = c;
    // degree, middle dot, multiplication, en and em dash, ellipsis,
    // plus-minus, one half, single angle quotes
    static const int extra[] = { 0xB0, 0xB7, 0xD7, 0x2013, 0x2014, 0x2026, 0xB1, 0xBD, 0x2039, 0x203A };
    for (int i = 0; i < (int) (sizeof extra / sizeof extra[0]); i++) codepoints[n_codepoints++] = extra[i];
    for (int i = 0; i < FONT_FAMILIES; i++) {
        f->ttf[i] = LoadFileData(FONT_FILES[i], &f->ttf_len[i]);
        f->n[i] = 0;
    }
    f->dpr = state->screen.dpr;
}

void gfx_fonts_flush(State *state)
{
    Fonts *f = &state->fonts;
    for (int i = 0; i < FONT_FAMILIES; i++) {
        for (int k = 0; k < f->n[i]; k++) UnloadFont(f->font[i][k]);
        f->n[i] = 0;
    }
    f->dpr = state->screen.dpr;
}

Font *gfx_font(State *state, int family, int css_size)
{
    Fonts *f = &state->fonts;
    if (family < 0 || family >= FONT_FAMILIES) family = 0;
    for (int k = 0; k < f->n[family]; k++)
        if (f->css_size[family][k] == css_size) return &f->font[family][k];
    if (f->n[family] == FONT_SIZES_MAX || f->ttf[family] == NULL) {
        // Out of slots (never in practice): the nearest one loaded
        if (f->n[family] == 0) return NULL;
        return &f->font[family][0];
    }
    int k = f->n[family]++;
    int px = (int) lroundf((float) css_size * state->screen.dpr);
    if (px < 6) px = 6;
    f->font[family][k] = LoadFontFromMemory(".ttf", f->ttf[family], f->ttf_len[family], px, codepoints, n_codepoints);
    SetTextureFilter(f->font[family][k].texture, TEXTURE_FILTER_BILINEAR);
    f->css_size[family][k] = css_size;
    return &f->font[family][k];
}

float gfx_measure(State *state, int family, int css_size, const char *s, int len)
{
    Font *f = gfx_font(state, family, css_size);
    if (f == NULL || f->glyphs == NULL) return 0.0f;
    float w = 0.0f;
    int i = 0;
    while (i < len) {
        int step = 1;
        int cp = GetCodepointNext(s + i, &step);
        if (step < 1) step = 1;
        i += step;
        if (cp == '\n') break;
        int g = GetGlyphIndex(*f, cp);
        if (f->glyphs[g].advanceX != 0) w += (float) f->glyphs[g].advanceX;
        else w += f->recs[g].width + (float) f->glyphs[g].offsetX;
    }
    return w / state->screen.dpr;
}

void gfx_text(State *state, int family, int css_size, float x, float y, Clay_Color c, const char *s, int len)
{
    Font *f = gfx_font(state, family, css_size);
    if (f == NULL || len <= 0) return;
    char buf[2048];
    if (len > (int) sizeof buf - 1) len = (int) sizeof buf - 1;
    memcpy(buf, s, (size_t) len);
    buf[len] = '\0';
    float d = state->screen.dpr;
    Vector2 p = { roundf(x * d), roundf(y * d) };
    DrawTextEx(*f, buf, p, (float) f->baseSize, 0.0f, gfx_color(c));
}

void gfx_text_fit(State *state, int family, int css_size, float x, float y, float max_w, Clay_Color c, const char *s)
{
    int len = (int) strlen(s);
    if (max_w <= 4.0f) return;
    if (gfx_measure(state, family, css_size, s, len) <= max_w) {
        gfx_text(state, family, css_size, x, y, c, s, len);
        return;
    }
    static const char ell[] = "\xE2\x80\xA6";
    float ew = gfx_measure(state, family, css_size, ell, 3);
    char buf[512];
    int n = len < (int) sizeof buf - 4 ? len : (int) sizeof buf - 4;
    while (n > 0) {
        // Back up to the start of a UTF-8 sequence
        n--;
        while (n > 0 && (s[n] & 0xC0) == 0x80) n--;
        if (gfx_measure(state, family, css_size, s, n) + ew <= max_w) break;
    }
    memcpy(buf, s, (size_t) n);
    memcpy(buf + n, ell, 3);
    gfx_text(state, family, css_size, x, y, c, buf, n + 3);
}

static Rectangle phys(State *state, float x, float y, float w, float h)
{
    float d = state->screen.dpr;
    float x0 = roundf(x * d), y0 = roundf(y * d);
    float x1 = roundf((x + w) * d), y1 = roundf((y + h) * d);
    Rectangle r = { x0, y0, x1 - x0, y1 - y0 };
    return r;
}

void gfx_rect(State *state, float x, float y, float w, float h, Clay_Color c)
{
    if (w <= 0 || h <= 0 || c.a <= 0) return;
    DrawRectangleRec(phys(state, x, y, w, h), gfx_color(c));
}

void gfx_rrect(State *state, float x, float y, float w, float h, float r, Clay_Color c)
{
    if (w <= 0 || h <= 0 || c.a <= 0) return;
    Rectangle p = phys(state, x, y, w, h);
    float m = p.width < p.height ? p.width : p.height;
    if (r <= 0 || m <= 0) {
        DrawRectangleRec(p, gfx_color(c));
        return;
    }
    float roundness = (r * state->screen.dpr * 2.0f) / m;
    if (roundness > 1.0f) roundness = 1.0f;
    DrawRectangleRounded(p, roundness, 10, gfx_color(c));
}

void gfx_rrect_line(State *state, float x, float y, float w, float h, float r, float thick, Clay_Color c)
{
    if (w <= 0 || h <= 0 || c.a <= 0) return;
    Rectangle p = phys(state, x, y, w, h);
    float m = p.width < p.height ? p.width : p.height;
    float roundness = m > 0 ? (r * state->screen.dpr * 2.0f) / m : 0.0f;
    if (roundness > 1.0f) roundness = 1.0f;
    float t = thick * state->screen.dpr;
    if (t < 1.0f) t = 1.0f;
    // raylib draws the line outside the rectangle; pull it inside
    Rectangle q = { p.x + t, p.y + t, p.width - 2 * t, p.height - 2 * t };
    if (q.width <= 0 || q.height <= 0) return;
    DrawRectangleRoundedLinesEx(q, roundness, 10, t, gfx_color(c));
}

void gfx_grad_h(State *state, float x, float y, float w, float h, Clay_Color a, Clay_Color b)
{
    if (w <= 0 || h <= 0) return;
    Rectangle p = phys(state, x, y, w, h);
    DrawRectangleGradientH((int) p.x, (int) p.y, (int) p.width, (int) p.height, gfx_color(a), gfx_color(b));
}

void gfx_grad_v(State *state, float x, float y, float w, float h, Clay_Color a, Clay_Color b)
{
    if (w <= 0 || h <= 0) return;
    Rectangle p = phys(state, x, y, w, h);
    DrawRectangleGradientV((int) p.x, (int) p.y, (int) p.width, (int) p.height, gfx_color(a), gfx_color(b));
}

void gfx_line(State *state, float x0, float y0, float x1, float y1, float thick, Clay_Color c)
{
    float d = state->screen.dpr;
    Vector2 a = { x0 * d, y0 * d }, b = { x1 * d, y1 * d };
    float t = thick * d;
    if (t < 1.0f) t = 1.0f;
    DrawLineEx(a, b, t, gfx_color(c));
}

void gfx_circle(State *state, float x, float y, float r, Clay_Color c)
{
    float d = state->screen.dpr;
    DrawCircleV((Vector2) { x * d, y * d }, r * d, gfx_color(c));
}

void gfx_triangle(State *state, float x, float y, float size, Clay_Color c)
{
    // An upward warning triangle centred on (x, y); raylib wants the
    // corners counter-clockwise
    float d = state->screen.dpr;
    float h = size * 0.88f;
    Vector2 top = { x * d, (y - h / 2) * d };
    Vector2 left = { (x - size / 2) * d, (y + h / 2) * d };
    Vector2 right = { (x + size / 2) * d, (y + h / 2) * d };
    DrawTriangle(top, left, right, gfx_color(c));
}

void gfx_arrow(State *state, float x, float y, float size, float dx, float dy, Clay_Color c)
{
    // A triangle centred on (x, y) pointing along (dx, dy), a unit step;
    // raylib wants the corners counter-clockwise on the screen
    float d = state->screen.dpr;
    float h = size * 0.88f;
    Vector2 tip = { (x + dx * h / 2) * d, (y + dy * h / 2) * d };
    Vector2 a = { (x - dx * h / 2 - dy * size / 2) * d, (y - dy * h / 2 + dx * size / 2) * d };
    Vector2 b = { (x - dx * h / 2 + dy * size / 2) * d, (y - dy * h / 2 - dx * size / 2) * d };
    float cross = (a.x - tip.x) * (b.y - tip.y) - (a.y - tip.y) * (b.x - tip.x);
    if (cross < 0) DrawTriangle(tip, a, b, gfx_color(c));
    else DrawTriangle(tip, b, a, gfx_color(c));
}

static void clip_apply(State *state)
{
    Screen *s = &state->screen;
    if (s->clip_n == 0) {
        EndScissorMode();
        return;
    }
    float *r = s->clip[s->clip_n - 1];
    Rectangle p = phys(state, r[0], r[1], r[2], r[3]);
    BeginScissorMode((int) p.x, (int) p.y, (int) p.width, (int) p.height);
}

void gfx_clip_push(State *state, float x, float y, float w, float h)
{
    Screen *s = &state->screen;
    if (s->clip_n > 0) {
        float *t = s->clip[s->clip_n - 1];
        float x0 = x > t[0] ? x : t[0], y0 = y > t[1] ? y : t[1];
        float x1 = (x + w) < (t[0] + t[2]) ? (x + w) : (t[0] + t[2]);
        float y1 = (y + h) < (t[1] + t[3]) ? (y + h) : (t[1] + t[3]);
        x = x0;
        y = y0;
        w = x1 > x0 ? x1 - x0 : 0;
        h = y1 > y0 ? y1 - y0 : 0;
    }
    if (s->clip_n < 16) {
        s->clip[s->clip_n][0] = x;
        s->clip[s->clip_n][1] = y;
        s->clip[s->clip_n][2] = w;
        s->clip[s->clip_n][3] = h;
        s->clip_n++;
    }
    clip_apply(state);
}

void gfx_clip_pop(State *state)
{
    if (state->screen.clip_n > 0) state->screen.clip_n--;
    clip_apply(state);
}

void gfx_clip_reset(State *state)
{
    state->screen.clip_n = 0;
    EndScissorMode();
}

Color gfx_color(Clay_Color c)
{
    Color r = { (unsigned char) c.r, (unsigned char) c.g, (unsigned char) c.b, (unsigned char) c.a };
    return r;
}

Clay_Color col_alpha(Clay_Color c, float a)
{
    c.a = c.a * a;
    return c;
}

Clay_Color col_mix(Clay_Color a, Clay_Color b, float t)
{
    Clay_Color c = { a.r + (b.r - a.r) * t, a.g + (b.g - a.g) * t, a.b + (b.b - a.b) * t, a.a + (b.a - a.a) * t };
    return c;
}
