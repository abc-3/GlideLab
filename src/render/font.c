/*
 * font.c - see font.h
 */
#include "font.h"
#include "font_data.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    int line, ascent;
    const unsigned char *adv;
    const unsigned int *off;
    const unsigned char *bits;
} FontFace;

static const FontFace faces[3];

#ifdef GLIDERLAB_RAYLIB
#define Camera RaylibCamera
#include "raylib.h"
#undef Camera

#define FONT_ATLAS_COLS 16
#define FONT_CELL_W 40
#define FONT_CELL_H 24
static Texture2D font_textures[3];

int text_backend_init(void) {
    const int rows = (FONT_NGLYPHS + FONT_ATLAS_COLS - 1) / FONT_ATLAS_COLS;
    for (int fs = 0; fs < 3; fs++) {
        Image atlas = GenImageColor(FONT_ATLAS_COLS * FONT_CELL_W, rows * FONT_CELL_H, BLANK);
        if (!atlas.data) {
            fprintf(stderr, "GlideLab: could not allocate the raylib font atlas\n");
            return 0;
        }
        Color *pixels = (Color *)atlas.data;
        const FontFace *f = &faces[fs];
        for (int g = 0; g < FONT_NGLYPHS; g++) {
            int gx = (g % FONT_ATLAS_COLS) * FONT_CELL_W;
            int gy = (g / FONT_ATLAS_COLS) * FONT_CELL_H;
            int gw = f->adv[g] + 2;
            const unsigned char *bm = f->bits + f->off[g];
            for (int y = 0; y < f->line; y++)
                for (int x = 0; x < gw; x++) {
                    unsigned char a = bm[y * gw + x];
                    pixels[(gy + y) * atlas.width + gx + x] = (Color){255, 255, 255, a};
                }
        }
        font_textures[fs] = LoadTextureFromImage(atlas);
        UnloadImage(atlas);
        if (!IsTextureValid(font_textures[fs])) {
            fprintf(stderr, "GlideLab: could not upload the raylib font atlas\n");
            text_backend_shutdown();
            return 0;
        }
        SetTextureFilter(font_textures[fs], TEXTURE_FILTER_BILINEAR);
    }
    return 1;
}

void text_backend_shutdown(void) {
    for (int i = 0; i < 3; i++) {
        if (IsTextureValid(font_textures[i])) UnloadTexture(font_textures[i]);
        font_textures[i] = (Texture2D){0};
    }
}
#endif

static const FontFace faces[3] = {
    {14, 11, font_small_adv, font_small_off, font_small_bits},
    {16, 13, font_normal_adv, font_normal_off, font_normal_bits},
    {23, 19, font_large_adv, font_large_off, font_large_bits},
};

static const FontFace *face(FontSize fs) {
    static int init = 0;
    static FontFace f[3];
    if (!init) {
        memcpy(f, faces, sizeof f);
        f[0].line = font_small_line;
        f[0].ascent = font_small_ascent;
        f[1].line = font_normal_line;
        f[1].ascent = font_normal_ascent;
        f[2].line = font_large_line;
        f[2].ascent = font_large_ascent;
        init = 1;
    }
    return &f[fs < 0 || fs > 2 ? 1 : fs];
}

/* decode one UTF-8 codepoint, return glyph index or -1 to skip */
static int next_glyph(const char **ps) {
    const unsigned char *s = (const unsigned char *)*ps;
    unsigned int cp;
    if (s[0] < 0x80) {
        cp = s[0];
        *ps += 1;
    } else if ((s[0] & 0xE0) == 0xC0 && s[1]) {
        cp = ((s[0] & 0x1F) << 6) | (s[1] & 0x3F);
        *ps += 2;
    } else if ((s[0] & 0xF0) == 0xE0 && s[1] && s[2]) {
        cp = ((s[0] & 0x0F) << 12) | ((s[1] & 0x3F) << 6) | (s[2] & 0x3F);
        *ps += 3;
    } else {
        *ps += 1;
        return '?' - 32;
    }
    if (cp >= 32 && cp < 127) return (int)cp - 32;
    for (int i = 0; i < (int)(sizeof font_extra_codepoints / sizeof *font_extra_codepoints); i++)
        if (font_extra_codepoints[i] == cp) return 95 + i;
    if (cp == '\t') return 0;
    return '?' - 32;
}

int text_height(FontSize fs) { return face(fs)->line; }

int text_width(const char *s, FontSize fs) {
    const FontFace *f = face(fs);
    int w = 0;
    while (*s) {
        if (*s == '\n') break;
        int g = next_glyph(&s);
        if (g >= 0 && g < FONT_NGLYPHS) w += f->adv[g];
    }
    return w;
}

int text_draw(Framebuffer *fb, int x, int y, const char *s, uint32_t color, FontSize fs) {
    const FontFace *f = face(fs);
    int x0 = x;
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        int cx0 = fb->cx0 < 0 ? 0 : fb->cx0, cy0 = fb->cy0 < 0 ? 0 : fb->cy0;
        int cx1 = fb->cx1 > GetScreenWidth() ? GetScreenWidth() : fb->cx1;
        int cy1 = fb->cy1 > GetScreenHeight() ? GetScreenHeight() : fb->cy1;
        if (cx1 <= cx0 || cy1 <= cy0) return 0;
        BeginScissorMode(cx0, cy0, cx1 - cx0, cy1 - cy0);
        Color tint = {(unsigned char)(color >> 16), (unsigned char)(color >> 8), (unsigned char)color, 255};
        while (*s) {
            if (*s == '\n') break;
            int g = next_glyph(&s);
            if (g < 0 || g >= FONT_NGLYPHS) continue;
            int adv = f->adv[g], gw = adv + 2;
            int gx = (g % FONT_ATLAS_COLS) * FONT_CELL_W;
            int gy = (g / FONT_ATLAS_COLS) * FONT_CELL_H;
            Rectangle src = {(float)gx, (float)gy, (float)gw, (float)f->line};
            DrawTextureRec(font_textures[fs < 0 || fs > 2 ? FONT_NORMAL : fs], src,
                           (Vector2){(float)(x - 1), (float)y}, tint);
            x += adv;
        }
        EndScissorMode();
        return x - x0;
    }
#endif
    while (*s) {
        if (*s == '\n') break;
        int g = next_glyph(&s);
        if (g < 0 || g >= FONT_NGLYPHS) continue;
        int adv = f->adv[g], gw = adv + 2;
        const unsigned char *bm = f->bits + f->off[g];
        for (int yy = 0; yy < f->line; yy++) {
            int py = y + yy;
            if (py < fb->cy0 || py >= fb->cy1) continue;
            uint32_t *row = &fb->px[py * fb->w];
            for (int xx = 0; xx < gw; xx++) {
                int a = bm[yy * gw + xx];
                if (!a) continue;
                int px = x + xx - 1;
                if (px < fb->cx0 || px >= fb->cx1) continue;
                row[px] = a >= 250 ? color : blend(row[px], color, a);
            }
        }
        x += adv;
    }
    return x - x0;
}

int text_drawf(Framebuffer *fb, int x, int y, uint32_t color, FontSize fs, const char *fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    return text_draw(fb, x, y, buf, color, fs);
}

void text_draw_right(Framebuffer *fb, int xr, int y, const char *s, uint32_t color, FontSize fs) {
    text_draw(fb, xr - text_width(s, fs), y, s, color, fs);
}

void text_draw_center(Framebuffer *fb, int xc, int y, const char *s, uint32_t color, FontSize fs) {
    text_draw(fb, xc - text_width(s, fs) / 2, y, s, color, fs);
}

/* greedy word wrap; calls draw when fb != NULL */
static int wrap(Framebuffer *fb, int x, int y, int w, const char *s, uint32_t color, FontSize fs, int max_lines) {
    int lines = 0;
    char line[512];
    const char *p = s;
    while (*p && (max_lines <= 0 || lines < max_lines)) {
        int n = 0, last_space = -1;
        const char *q = p;
        line[0] = 0;
        while (*q && *q != '\n' && n < (int)sizeof line - 1) {
            line[n] = *q;
            line[n + 1] = 0;
            if (text_width(line, fs) > w) break;
            if (*q == ' ') last_space = n;
            n++;
            q++;
        }
        int newline = (*q == '\n');
        if (*q && !newline && last_space > 0) {
            n = last_space;
            q = p + last_space + 1;
        } else if (newline) {
            q++;
        } else if (n == 0 && *q) { /* a single character wider than the box */
            line[0] = *q;
            n = 1;
            q++;
        }
        line[n] = 0;
        if (fb) text_draw(fb, x, y + lines * text_height(fs), line, color, fs);
        lines++;
        p = q;
    }
    return lines;
}

int text_draw_wrapped(Framebuffer *fb, int x, int y, int w, const char *s, uint32_t color, FontSize fs, int max_lines) {
    return wrap(fb, x, y, w, s, color, fs, max_lines);
}

int text_wrapped_lines(int w, const char *s, FontSize fs) { return wrap(NULL, 0, 0, w, s, 0, FONT_NORMAL == fs ? fs : fs, 0); }
