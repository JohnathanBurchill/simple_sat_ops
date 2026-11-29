// This translation unit owns the Clay implementation; every other file
// includes clay.h as a header only.
#define CLAY_IMPLEMENTATION
#include "clay.h"

#include <math.h>

#include "raylib.h"
#include "rlgl.h"

#include "clay_render.h"
#include "gfx.h"
#include "ui.h"

Clay_Dimensions clay_measure(Clay_StringSlice text, Clay_TextElementConfig *config, void *user)
{
    State *state = user;
    Clay_Dimensions d = { 0 };
    d.width = gfx_measure(state, config->fontId, config->fontSize, text.chars, text.length);
    d.width += (float) (text.length * config->letterSpacing);
    d.height = (float) config->fontSize;
    return d;
}

void clay_render(State *state, Clay_RenderCommandArray commands)
{
    gfx_clip_reset(state);
    for (int i = 0; i < commands.length; i++) {
        Clay_RenderCommand *cmd = Clay_RenderCommandArray_Get(&commands, i);
        Clay_BoundingBox b = cmd->boundingBox;
        switch (cmd->commandType) {
            case CLAY_RENDER_COMMAND_TYPE_TEXT: {
                Clay_TextRenderData *t = &cmd->renderData.text;
                float y = b.y + (b.height - (float) t->fontSize) * 0.5f;
                gfx_text(state, t->fontId, t->fontSize, b.x, y, t->textColor, t->stringContents.chars, t->stringContents.length);
                break;
            }
            case CLAY_RENDER_COMMAND_TYPE_RECTANGLE: {
                Clay_RectangleRenderData *r = &cmd->renderData.rectangle;
                // Start from the white texture: a fill must not sample the
                // font atlas the last text left bound
                rlSetTexture(rlGetTextureIdDefault());
                gfx_rrect(state, b.x, b.y, b.width, b.height, r->cornerRadius.topLeft, r->backgroundColor);
                break;
            }
            case CLAY_RENDER_COMMAND_TYPE_BORDER: {
                Clay_BorderRenderData *r = &cmd->renderData.border;
                rlSetTexture(rlGetTextureIdDefault());
                int even = r->width.left == r->width.right && r->width.left == r->width.top && r->width.left == r->width.bottom;
                if (even && r->width.left > 0) {
                    gfx_rrect_line(state, b.x, b.y, b.width, b.height, r->cornerRadius.topLeft, (float) r->width.left, r->color);
                    break;
                }
                if (r->width.left > 0) gfx_rect(state, b.x, b.y, r->width.left, b.height, r->color);
                if (r->width.right > 0) gfx_rect(state, b.x + b.width - r->width.right, b.y, r->width.right, b.height, r->color);
                if (r->width.top > 0) gfx_rect(state, b.x, b.y, b.width, r->width.top, r->color);
                if (r->width.bottom > 0) gfx_rect(state, b.x, b.y + b.height - r->width.bottom, b.width, r->width.bottom, r->color);
                break;
            }
            case CLAY_RENDER_COMMAND_TYPE_SCISSOR_START: {
                Clay_ClipRenderData clip = cmd->renderData.clip;
                float x = b.x, y = b.y, w = b.width, h = b.height;
                if (!clip.horizontal) {
                    x = 0;
                    w = state->screen.css_w;
                }
                if (!clip.vertical) {
                    y = 0;
                    h = state->screen.css_h;
                }
                gfx_clip_push(state, x, y, w, h);
                break;
            }
            case CLAY_RENDER_COMMAND_TYPE_SCISSOR_END:
                gfx_clip_pop(state);
                break;
            case CLAY_RENDER_COMMAND_TYPE_CUSTOM: {
                // A custom element's own fill comes with the command
                Clay_CustomRenderData *c = &cmd->renderData.custom;
                rlSetTexture(rlGetTextureIdDefault());
                gfx_rrect(state, b.x, b.y, b.width, b.height, c->cornerRadius.topLeft, c->backgroundColor);
                ui_draw_custom(state, c->customData, b);
                break;
            }
            case CLAY_RENDER_COMMAND_TYPE_IMAGE: {
                Texture2D *tex = cmd->renderData.image.imageData;
                if (tex == NULL || tex->id == 0) break;
                float d = state->screen.dpr;
                Rectangle src = { 0, 0, (float) tex->width, (float) tex->height };
                Rectangle dst = { roundf(b.x * d), roundf(b.y * d), roundf(b.width * d), roundf(b.height * d) };
                DrawTexturePro(*tex, src, dst, (Vector2) { 0, 0 }, 0, WHITE);
                break;
            }
            default:
                break;
        }
    }
    gfx_clip_reset(state);
}
