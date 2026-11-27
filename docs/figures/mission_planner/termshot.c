/*

    termshot.c -- a terminal screen captured by `tmux capture-pane -e -p`
    (256-colour SGR) drawn as SVG, cropped, with callouts: a box around
    part of the screen, a leader line, and a label in a white margin
    beside it. Builds the mission_planner figures in the user manual
    (see make_figures.sh beside it); rsvg-convert turns the SVG into PNG.

        termshot <capture> <spec>  > figure.svg

    The spec, one item per line, fields separated by '|':

        crop|r0|c0|r1|c1             the cells to show (inclusive)
        box|r0|c0|r1|c1|side|label   a callout on those cells
        row|r|side|label             ... on one whole row of the crop
        find|text|n|side|label       ... on the n-th place text appears
        findrow|text|n|side|label    ... on the row where it appears
        segment|text|side|label      ... on the part of its row between
                                     the bars (│) either side of text
        span|from|to|side|label      ... from where `from` first appears
                                     to the end of the next `to` after it

    side is left or right, the margin the label goes in, or a numbered
    badge with the label in a legend under the screen, which keeps a
    full-width screen from growing margins: num puts the badge on the
    box's top-left corner (where a pane's frame is), numl in a gutter
    left of the screen, numt above it and numb below it, each joined to
    the box by a thin line, so the badge covers no text. Rows and
    columns count from 0 in the capture. Lines starting '#' are
    comments.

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

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAX_R 80
#define MAX_C 260
#define MAX_CALLOUTS 32

// One character cell and its colours (-1: the terminal's default)
typedef struct {
    int fg, bg, bold, rev;
    char ch[8];
} cell_t;

typedef struct {
    int r0, c0, r1, c1;
    int right;
    // Numbered: the badge number, 0 for a label in a margin
    int num;
    // Where a numbered one's badge goes
    enum { AT_CORNER, AT_LEFT, AT_TOP, AT_BOTTOM } at;
    char label[256];
    double label_y;
    // Its badge's centre
    double bx, by;
} callout_t;

static cell_t g[MAX_R][MAX_C];
static int g_rows, g_cols;

// Cell size in SVG units, and the colours of a dark terminal
static const double CW = 8.4, CH = 17.0;
static const char *const TERM_BG = "#16181c";
static const char *const TERM_FG = "#dcdcdc";
// Callouts: amber on both the dark screen and the white page
static const char *const CALLOUT = "#e8a400";
static const char *const LABEL_FG = "#1d2330";

static void xterm_rgb(int c, char *out, size_t n)
{
    static const int base[16][3] = {
        {0, 0, 0}, {205, 49, 49}, {13, 188, 121}, {229, 229, 16}, {36, 114, 200},
        {188, 63, 188}, {17, 168, 205}, {229, 229, 229}, {102, 102, 102}, {241, 76, 76},
        {35, 209, 139}, {245, 245, 67}, {59, 142, 234}, {214, 112, 214}, {41, 184, 219},
        {255, 255, 255}};
    int r, gr, b;
    if (c < 16) { r = base[c][0]; gr = base[c][1]; b = base[c][2]; }
    else if (c < 232) {
        static const int lv[6] = {0, 95, 135, 175, 215, 255};
        c -= 16;
        r = lv[c / 36]; gr = lv[(c / 6) % 6]; b = lv[c % 6];
    } else {
        r = gr = b = 8 + 10 * (c - 232);
    }
    snprintf(out, n, "#%02x%02x%02x", r, gr, b);
}

static void colour(int c, int fg, char *out, size_t n)
{
    if (c < 0) snprintf(out, n, "%s", fg ? TERM_FG : TERM_BG);
    else xterm_rgb(c, out, n);
}

static void read_capture(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "termshot: cannot read %s\n", path);
        exit(1);
    }
    for (int i = 0; i < MAX_R; ++i)
        for (int j = 0; j < MAX_C; ++j) {
            g[i][j].fg = g[i][j].bg = -1;
            strcpy(g[i][j].ch, " ");
        }
    int fg = -1, bg = -1, bold = 0, rev = 0, y = 0, x = 0, c;
    while ((c = fgetc(f)) != EOF && y < MAX_R) {
        if (c == 0x1b) {
            if (fgetc(f) != '[') continue;
            char buf[128];
            int n = 0;
            while ((c = fgetc(f)) != EOF && c != 'm' && n < 127) buf[n++] = (char) c;
            buf[n] = '\0';
            if (n == 0) { fg = bg = -1; bold = rev = 0; continue; }
            char *s = buf;
            while (*s) {
                int v = (int) strtol(s, &s, 10);
                if (v == 0) { fg = bg = -1; bold = rev = 0; }
                else if (v == 1) bold = 1;
                else if (v == 22) bold = 0;
                else if (v == 7) rev = 1;
                else if (v == 27) rev = 0;
                else if (v == 39) fg = -1;
                else if (v == 49) bg = -1;
                else if (v >= 30 && v <= 37) fg = v - 30;
                else if (v >= 90 && v <= 97) fg = v - 90 + 8;
                else if (v >= 40 && v <= 47) bg = v - 40;
                else if (v >= 100 && v <= 107) bg = v - 100 + 8;
                else if (v == 38 || v == 48) {
                    if (*s == ';') s++;
                    int k = (int) strtol(s, &s, 10);
                    if (*s == ';') s++;
                    int col = (int) strtol(s, &s, 10);
                    if (k == 5) { if (v == 38) fg = col; else bg = col; }
                }
                if (*s == ';' || *s == ':') s++;
                else if (*s) s++;
            }
            continue;
        }
        if (c == '\n') {
            if (x > g_cols) g_cols = x;
            y++;
            x = 0;
            continue;
        }
        char ch[8] = {0};
        ch[0] = (char) c;
        int extra = (c & 0xE0) == 0xC0 ? 1 : (c & 0xF0) == 0xE0 ? 2 : (c & 0xF8) == 0xF0 ? 3 : 0;
        for (int k = 1; k <= extra; ++k) ch[k] = (char) fgetc(f);
        if (x < MAX_C) {
            cell_t *e = &g[y][x];
            e->fg = fg; e->bg = bg; e->bold = bold; e->rev = rev;
            memcpy(e->ch, ch, sizeof ch);
        }
        x++;
    }
    g_rows = y;
    if (x > g_cols) g_cols = x;
    fclose(f);
}

// The n-th (1-based) place a string appears, cell by cell. 0 or -1.
static int find_text(const char *needle, int nth, int *row, int *col, int *len)
{
    // Split the needle into characters
    char chars[128][8];
    int nc = 0;
    for (const unsigned char *p = (const unsigned char *) needle; *p && nc < 128;) {
        int l = (*p & 0xE0) == 0xC0 ? 2 : (*p & 0xF0) == 0xE0 ? 3 : (*p & 0xF8) == 0xF0 ? 4 : 1;
        memcpy(chars[nc], p, (size_t) l);
        chars[nc][l] = '\0';
        nc++;
        p += l;
    }
    int seen = 0;
    for (int r = 0; r < g_rows; ++r)
        for (int c = 0; c + nc <= MAX_C; ++c) {
            int k = 0;
            while (k < nc && strcmp(g[r][c + k].ch, chars[k]) == 0) k++;
            if (k == nc && ++seen == nth) {
                *row = r;
                *col = c;
                *len = nc;
                return 0;
            }
        }
    return -1;
}

static void xml(const char *s, FILE *o)
{
    for (; *s; ++s) {
        if (*s == '<') fputs("&lt;", o);
        else if (*s == '>') fputs("&gt;", o);
        else if (*s == '&') fputs("&amp;", o);
        else fputc(*s, o);
    }
}

// Split a label into lines of at most `width` characters at spaces.
static int wrap(const char *s, char lines[][128], int max, int width)
{
    int n = 0;
    while (*s && n < max) {
        int len = (int) strlen(s);
        int cut = len;
        if (len > width) {
            cut = width;
            while (cut > 0 && s[cut] != ' ') cut--;
            if (cut == 0) cut = width;
        }
        snprintf(lines[n++], 128, "%.*s", cut, s);
        s += cut;
        while (*s == ' ') s++;
    }
    return n;
}

// A numbered badge centred on (x, y).
static void badge(double x, double y, int n)
{
    printf("<circle cx='%.1f' cy='%.1f' r='9' fill='%s' stroke='#ffffff' "
           "stroke-width='1.5'/>\n", x, y, CALLOUT);
    printf("<text x='%.1f' y='%.1f' font-family='Helvetica, Arial, sans-serif' "
           "font-size='11' font-weight='bold' fill='#16181c' text-anchor='middle'>%d</text>\n",
           x, y + 4, n);
}

static int by_y(const void *a, const void *b)
{
    const callout_t *x = a, *y = b;
    double ya = (x->r0 + x->r1) / 2.0, yb = (y->r0 + y->r1) / 2.0;
    return (ya > yb) - (ya < yb);
}

int main(int argc, char **argv)
{
    if (argc != 3) {
        fprintf(stderr, "usage: termshot <capture> <spec>\n");
        return 2;
    }
    read_capture(argv[1]);
    int cr0 = 0, cc0 = 0, cr1 = g_rows - 1, cc1 = g_cols - 1;
    callout_t co[MAX_CALLOUTS];
    int nco = 0, numbered = 0;

    FILE *sp = fopen(argv[2], "r");
    if (!sp) {
        fprintf(stderr, "termshot: cannot read %s\n", argv[2]);
        return 1;
    }
    char line[1024];
    while (fgets(line, sizeof line, sp)) {
        line[strcspn(line, "\r\n")] = '\0';
        if (!line[0] || line[0] == '#') continue;
        char *f[8] = {0};
        int nf = 0;
        for (char *save = NULL, *t = strtok_r(line, "|", &save); t && nf < 8; t = strtok_r(NULL, "|", &save))
            f[nf++] = t;
        if (strcmp(f[0], "crop") == 0 && nf == 5) {
            cr0 = atoi(f[1]); cc0 = atoi(f[2]); cr1 = atoi(f[3]); cc1 = atoi(f[4]);
            continue;
        }
        if (nco == MAX_CALLOUTS) break;
        callout_t *c = &co[nco];
        memset(c, 0, sizeof *c);
        const char *side = NULL, *label = NULL;
        if (strcmp(f[0], "box") == 0 && nf == 7) {
            c->r0 = atoi(f[1]); c->c0 = atoi(f[2]); c->r1 = atoi(f[3]); c->c1 = atoi(f[4]);
            side = f[5]; label = f[6];
        } else if (strcmp(f[0], "row") == 0 && nf == 4) {
            c->r0 = c->r1 = atoi(f[1]);
            c->c0 = cc0; c->c1 = cc1;
            side = f[2]; label = f[3];
        } else if (strcmp(f[0], "segment") == 0 && nf == 4) {
            int r, col, len;
            if (find_text(f[1], 1, &r, &col, &len) != 0) {
                fprintf(stderr, "termshot: '%s' not on the screen\n", f[1]);
                return 1;
            }
            int a = col, b = col + len - 1;
            while (a > cc0 && strcmp(g[r][a - 1].ch, "│") != 0) a--;
            while (b < cc1 && strcmp(g[r][b + 1].ch, "│") != 0) b++;
            // Not the spaces either side of the text
            while (a < b && strcmp(g[r][a].ch, " ") == 0) a++;
            while (b > a && strcmp(g[r][b].ch, " ") == 0) b--;
            c->r0 = c->r1 = r;
            c->c0 = a;
            c->c1 = b;
            side = f[2]; label = f[3];
        } else if (strcmp(f[0], "span") == 0 && nf == 5) {
            int r, col, len, r2, col2, len2, k = 1;
            if (find_text(f[1], 1, &r, &col, &len) != 0) {
                fprintf(stderr, "termshot: '%s' not on the screen\n", f[1]);
                return 1;
            }
            // The first `to` at or after `from`, on the same row
            for (;;) {
                if (find_text(f[2], k++, &r2, &col2, &len2) != 0) {
                    fprintf(stderr, "termshot: no '%s' after '%s'\n", f[2], f[1]);
                    return 1;
                }
                if (r2 == r && col2 >= col) break;
            }
            c->r0 = c->r1 = r;
            c->c0 = col;
            c->c1 = col2 + len2 - 1;
            side = f[3]; label = f[4];
        } else if ((strcmp(f[0], "find") == 0 || strcmp(f[0], "findrow") == 0) && nf == 5) {
            int r, col, len;
            if (find_text(f[1], atoi(f[2]), &r, &col, &len) != 0) {
                fprintf(stderr, "termshot: '%s' (%s) not on the screen\n", f[1], f[2]);
                return 1;
            }
            c->r0 = c->r1 = r;
            if (strcmp(f[0], "find") == 0) { c->c0 = col; c->c1 = col + len - 1; }
            else { c->c0 = cc0; c->c1 = cc1; }
            side = f[3]; label = f[4];
        } else {
            fprintf(stderr, "termshot: cannot read spec line '%s'\n", f[0]);
            return 1;
        }
        c->right = strcmp(side, "right") == 0;
        if (strncmp(side, "num", 3) == 0) {
            c->num = ++numbered;
            c->at = strcmp(side, "numl") == 0 ? AT_LEFT : strcmp(side, "numt") == 0 ? AT_TOP
                  : strcmp(side, "numb") == 0 ? AT_BOTTOM : AT_CORNER;
        }
        snprintf(c->label, sizeof c->label, "%s", label);
        nco++;
    }
    fclose(sp);

    // Layout: the screen, with a margin for labels on whichever side has any
    int have_l = 0, have_r = 0, gut_l = 0, gut_t = 0, gut_b = 0;
    for (int i = 0; i < nco; ++i) {
        if (co[i].num) {
            gut_l |= co[i].at == AT_LEFT;
            gut_t |= co[i].at == AT_TOP;
            gut_b |= co[i].at == AT_BOTTOM;
            continue;
        }
        if (co[i].right) have_r = 1;
        else have_l = 1;
    }
    const double MARGIN = 300.0, PAD = 14.0, LINE_H = 15.0, TOP = 12.0, GUTTER = 30.0;
    double sw = (cc1 - cc0 + 1) * CW, sh = (cr1 - cr0 + 1) * CH;
    double ox = PAD + (have_l ? MARGIN : gut_l ? GUTTER : 0), oy = TOP + (gut_t ? GUTTER : 0);
    double width = ox + sw + PAD + (have_r ? MARGIN : 0);

    // Labels: wanted level with their target, pushed apart where they crowd
    qsort(co, (size_t) nco, sizeof co[0], by_y);

    // Badges off the screen: level with their box's first row (left) or
    // over its left end (top, bottom), pushed apart where they crowd
    double next_l = -1e9;
    int placed[MAX_CALLOUTS] = {0};
    for (;;) {
        // The left ones from the top down
        int k = -1;
        for (int i = 0; i < nco; ++i)
            if (co[i].num && co[i].at == AT_LEFT && !placed[i]
                && (k < 0 || co[i].r0 < co[k].r0 || (co[i].r0 == co[k].r0 && co[i].num < co[k].num)))
                k = i;
        if (k < 0) break;
        placed[k] = 1;
        co[k].bx = ox - 6 - GUTTER / 2;
        co[k].by = oy + (co[k].r0 - cr0 + 0.5) * CH;
        if (co[k].by < next_l) co[k].by = next_l;
        next_l = co[k].by + 21;
    }
    for (int i = 0; i < nco; ++i) {
        callout_t *c = &co[i];
        if (!c->num || c->at == AT_CORNER || c->at == AT_LEFT) continue;
        c->bx = ox + (c->c0 - cc0) * CW + 10;
        c->by = c->at == AT_TOP ? oy - 6 - GUTTER / 2 : oy + sh + 6 + GUTTER / 2;
    }
    for (int pass = 0; pass < 2; ++pass) {
        int want = pass == 0 ? AT_TOP : AT_BOTTOM;
        for (;;) {
            // Left to right, each at least a badge and a gap from the last
            int moved = 0;
            for (int i = 0; i < nco; ++i) {
                if (!co[i].num || (int) co[i].at != want) continue;
                for (int j = 0; j < nco; ++j) {
                    if (j == i || !co[j].num || (int) co[j].at != want) continue;
                    if (co[j].bx >= co[i].bx && co[j].bx - co[i].bx < 21 && (co[j].bx > co[i].bx || j > i)) {
                        co[j].bx = co[i].bx + 21;
                        moved = 1;
                    }
                }
            }
            if (!moved) break;
        }
    }
    char wrapped[MAX_CALLOUTS][6][128];
    int nlines[MAX_CALLOUTS];
    double bottom_used = sh + oy;
    for (int side = 0; side < 2; ++side) {
        double next = oy;
        for (int i = 0; i < nco; ++i) {
            if (co[i].num || co[i].right != side) continue;
            nlines[i] = wrap(co[i].label, wrapped[i], 6, 40);
            double h = nlines[i] * LINE_H;
            double want = oy + ((co[i].r0 + co[i].r1) / 2.0 - cr0 + 0.5) * CH - h / 2.0;
            if (want < next) want = next;
            co[i].label_y = want;
            next = want + h + 8.0;
            if (next > bottom_used) bottom_used = next;
        }
    }
    // The legend of numbered callouts: under the screen, in two columns
    // when it is wide enough, numbered down the first column then the next
    int ncols = sw > 760 ? 2 : 1;
    double colw = (sw - (ncols - 1) * 28.0) / ncols;
    int wrapw = (int)((colw - 26) / 7.0);
    char lwrap[MAX_CALLOUTS][6][128];
    int lnl[MAX_CALLOUTS] = {0};
    double ly0 = oy + sh + 20 + (gut_b ? GUTTER : 0), colh[2] = {0, 0};
    int per_col = (numbered + ncols - 1) / ncols;
    for (int i = 0; i < nco; ++i)
        if (co[i].num) lnl[i] = wrap(co[i].label, lwrap[i], 6, wrapw);
    for (int k = 1; k <= numbered; ++k)
        for (int i = 0; i < nco; ++i)
            if (co[i].num == k) colh[(k - 1) / per_col] += lnl[i] * LINE_H + 7;
    double legend_h = numbered ? 20 + (gut_b ? GUTTER : 0) + (colh[0] > colh[1] ? colh[0] : colh[1]) : 0;
    if (oy + sh + legend_h > bottom_used) bottom_used = oy + sh + legend_h;
    double height = bottom_used + TOP;

    printf("<svg xmlns='http://www.w3.org/2000/svg' width='%.0f' height='%.0f' "
           "viewBox='0 0 %.0f %.0f'>\n", width, height, width, height);
    printf("<rect width='100%%' height='100%%' fill='#ffffff'/>\n");
    printf("<rect x='%.1f' y='%.1f' width='%.1f' height='%.1f' rx='6' fill='%s'/>\n",
           ox - 6, oy - 6, sw + 12, sh + 12, TERM_BG);

    // Backgrounds, then block characters as rectangles, then the rest as text
    char col[16];
    for (int r = cr0; r <= cr1; ++r)
        for (int c = cc0; c <= cc1; ++c) {
            const cell_t *e = &g[r][c];
            int bgc = e->rev ? e->fg : e->bg, fgc = e->rev ? e->bg : e->fg;
            double x = ox + (c - cc0) * CW, y = oy + (r - cr0) * CH;
            if (bgc >= 0 || e->rev) {
                colour(e->rev && bgc < 0 ? 255 : bgc, 0, col, sizeof col);
                printf("<rect x='%.2f' y='%.2f' width='%.2f' height='%.2f' fill='%s'/>\n",
                       x, y, CW + 0.25, CH + 0.25, col);
            }
            colour(fgc, 1, col, sizeof col);
            const char *ch = e->ch;
            double bx = x, by = y, bw = CW + 0.25, bh = CH + 0.25, op = 1.0;
            int block = 1;
            if (strcmp(ch, "█") == 0) {}
            else if (strcmp(ch, "▀") == 0) bh = CH / 2;
            else if (strcmp(ch, "▄") == 0) { by = y + CH / 2; bh = CH / 2 + 0.25; }
            else if (strcmp(ch, "▌") == 0) bw = CW / 2;
            else if (strcmp(ch, "░") == 0) op = 0.28;
            else if (strcmp(ch, "▒") == 0) op = 0.5;
            else if (strcmp(ch, "▓") == 0) op = 0.75;
            else block = 0;
            if (block) {
                printf("<rect x='%.2f' y='%.2f' width='%.2f' height='%.2f' fill='%s'/>\n",
                       bx, by, bw, bh, col);
                if (op < 1.0) printf("<rect x='%.2f' y='%.2f' width='%.2f' height='%.2f' fill='%s' "
                                     "opacity='%.2f'/>\n", bx, by, bw, bh, TERM_BG, 1.0 - op);
                continue;
            }
            if (strcmp(ch, " ") == 0) continue;
            printf("<text x='%.2f' y='%.2f' font-family='Menlo, DejaVu Sans Mono, monospace' "
                   "font-size='14' fill='%s'%s>", x, y + 13.2, col,
                   e->bold ? " font-weight='bold'" : "");
            xml(ch, stdout);
            printf("</text>\n");
        }

    // Callouts
    for (int i = 0; i < nco; ++i) {
        const callout_t *c = &co[i];
        double x0 = ox + (c->c0 - cc0) * CW - 2, x1 = ox + (c->c1 - cc0 + 1) * CW + 2;
        double y0 = oy + (c->r0 - cr0) * CH - 1, y1 = oy + (c->r1 - cr0 + 1) * CH + 1;
        printf("<rect x='%.1f' y='%.1f' width='%.1f' height='%.1f' rx='4' fill='none' "
               "stroke='%s' stroke-width='2'/>\n", x0, y0, x1 - x0, y1 - y0, CALLOUT);
        if (c->num) {
            if (c->at == AT_CORNER) {
                // On the box's top-left corner, kept on the screen
                co[i].bx = x0 < ox + 9 ? ox + 9 : x0;
                co[i].by = y0 < oy + 9 ? oy + 9 : y0;
                continue;
            }
            // A line from the badge to the box: straight across or down
            // where the badge is level with it, to its middle where not
            double ex, ey, sx = c->bx, sy = c->by;
            if (c->at == AT_LEFT) {
                sx += 9;
                ex = x0;
                ey = c->by >= y0 + 3 && c->by <= y1 - 3 ? c->by : (y0 + y1) / 2.0;
            } else {
                sy += c->at == AT_TOP ? 9 : -9;
                ex = c->bx >= x0 + 3 && c->bx <= x1 - 3 ? c->bx : (x0 + x1) / 2.0;
                ey = c->at == AT_TOP ? y0 : y1;
            }
            printf("<line x1='%.1f' y1='%.1f' x2='%.1f' y2='%.1f' stroke='%s' stroke-width='1.5'/>\n",
                   sx, sy, ex, ey, CALLOUT);
            continue;
        }
        double ty = (y0 + y1) / 2.0;
        double ly = c->label_y + LINE_H * nlines[i] / 2.0 - 4;
        double ex = c->right ? x1 : x0;
        double gutter = c->right ? ox + sw + 10 : ox - 10;
        double lx = c->right ? ox + sw + 22 : ox - 22;
        printf("<polyline points='%.1f,%.1f %.1f,%.1f %.1f,%.1f' fill='none' stroke='%s' "
               "stroke-width='1.5'/>\n", ex, ty, gutter, ty, lx - (c->right ? 6 : -6), ly, CALLOUT);
        printf("<circle cx='%.1f' cy='%.1f' r='3' fill='%s'/>\n", ex, ty, CALLOUT);
        for (int k = 0; k < nlines[i]; ++k) {
            printf("<text x='%.1f' y='%.1f' font-family='Helvetica, Arial, sans-serif' "
                   "font-size='13' fill='%s'%s>", lx, c->label_y + 11.5 + k * LINE_H, LABEL_FG,
                   c->right ? "" : " text-anchor='end'");
            xml(wrapped[i][k], stdout);
            printf("</text>\n");
        }
    }
    // Badges over the boxes and lines
    for (int i = 0; i < nco; ++i)
        if (co[i].num) badge(co[i].bx, co[i].by, co[i].num);
    // The legend
    for (int k = 1; k <= numbered; ++k) {
        int i = 0;
        while (i < nco && co[i].num != k) i++;
        int col = (k - 1) / per_col;
        double x = ox + col * (colw + 28.0);
        double y = ly0;
        for (int j = (col * per_col) + 1; j < k; ++j)
            for (int m = 0; m < nco; ++m)
                if (co[m].num == j) y += lnl[m] * LINE_H + 7;
        badge(x + 9, y + 6, k);
        for (int l = 0; l < lnl[i]; ++l) {
            printf("<text x='%.1f' y='%.1f' font-family='Helvetica, Arial, sans-serif' "
                   "font-size='13' fill='%s'>", x + 24, y + 10.5 + l * LINE_H, LABEL_FG);
            xml(lwrap[i][l], stdout);
            printf("</text>\n");
        }
    }
    printf("</svg>\n");
    return 0;
}
