/*
 * platform.h - minimal windowing / input / timing interface.
 *
 * Backends: platform_raylib.c (desktop) and platform_headless.c
 * (scripted input, frames written to image files - used
 * for automated UI tests and documentation screenshots).  Porting GlideLab
 * to another OS means implementing these few functions.
 */
#ifndef PLATFORM_H
#define PLATFORM_H

#include "../render/raster.h"

enum {
    PLAT_KEY_NONE = 0,
    PLAT_KEY_ESC = 256, PLAT_KEY_ENTER, PLAT_KEY_TAB, PLAT_KEY_BACKSPACE, PLAT_KEY_DELETE, PLAT_KEY_LEFT,
    PLAT_KEY_RIGHT, PLAT_KEY_UP, PLAT_KEY_DOWN, PLAT_KEY_HOME, PLAT_KEY_END, PLAT_KEY_PGUP, PLAT_KEY_PGDN,
    PLAT_KEY_SPACE, PLAT_KEY_F1, PLAT_KEY_F2, PLAT_KEY_F3, PLAT_KEY_F4, PLAT_KEY_F5, PLAT_KEY_F6, PLAT_KEY_F7,
    PLAT_KEY_F8, PLAT_KEY_F9, PLAT_KEY_F10, PLAT_KEY_F11, PLAT_KEY_F12
    /* printable keys use their lower-case ASCII code */
};

#define INPUT_MAX_KEYS 32

typedef struct {
    int w, h;            /* window size */
    int resized;
    int quit;
    int mx, my;          /* mouse position */
    int mdown[3];        /* left, right, middle currently down */
    int mpressed[3];     /* went down this frame */
    int mreleased[3];    /* went up this frame */
    int wheel;           /* + up / - down notches this frame */
    int nkeys;
    int keys[INPUT_MAX_KEYS]; /* keys pressed this frame (with auto-repeat) */
    int shift, ctrl, alt;
    char text[64];       /* UTF-8 text typed this frame */
} Input;

int plat_init(const char *title, int w, int h);
void plat_shutdown(void);
/* Process pending events into *in (per-frame fields are reset first). */
void plat_poll(Input *in);
void plat_begin_frame(void);
void plat_present(const Framebuffer *fb);
double plat_time(void);
void plat_sleep(double seconds);
void plat_set_title(const char *title);
/* 1 when running without a display (headless backend) */
int plat_is_headless(void);

static inline int input_key(const Input *in, int key) {
    for (int i = 0; i < in->nkeys; i++)
        if (in->keys[i] == key) return 1;
    return 0;
}

#endif
