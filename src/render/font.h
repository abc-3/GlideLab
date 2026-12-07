/*
 * font.h - anti-aliased bitmap text (DejaVu Sans atlases, UTF-8 input).
 */
#ifndef FONT_H
#define FONT_H

#include "raster.h"

typedef enum { FONT_SMALL = 0, FONT_NORMAL, FONT_LARGE } FontSize;

/* Draws text with its top-left at (x, y); returns the advance width. */
int text_draw(Framebuffer *fb, int x, int y, const char *s, uint32_t color, FontSize fs);
int text_width(const char *s, FontSize fs);
int text_height(FontSize fs);
/* printf-style convenience */
int text_drawf(Framebuffer *fb, int x, int y, uint32_t color, FontSize fs, const char *fmt, ...)
    __attribute__((format(printf, 6, 7)));
/* Draw right-aligned / centred */
void text_draw_right(Framebuffer *fb, int xr, int y, const char *s, uint32_t color, FontSize fs);
void text_draw_center(Framebuffer *fb, int xc, int y, const char *s, uint32_t color, FontSize fs);
/* Wrap text into a box; returns number of lines drawn (lines beyond max_lines are dropped). */
int text_draw_wrapped(Framebuffer *fb, int x, int y, int w, const char *s, uint32_t color, FontSize fs, int max_lines);
int text_wrapped_lines(int w, const char *s, FontSize fs);

#ifdef GLIDERLAB_RAYLIB
int text_backend_init(void);
void text_backend_shutdown(void);
#endif

#endif
