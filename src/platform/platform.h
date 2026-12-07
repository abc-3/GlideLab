/*
 * platform.h - minimal windowing / input / timing interface.
 *
 * Backends: platform_x11.c (desktop, Xlib + optional MIT-SHM) and
 * platform_headless.c (scripted input, frames written to image files - used
 * for automated UI tests and documentation screenshots).  Porting GliderLab
 * to another OS means implementing these few functions.
 */
#ifndef PLATFORM_H
#define PLATFORM_H

#include "../render/raster.h"

enum {
    KEY_NONE = 0,
    KEY_ESC = 256, KEY_ENTER, KEY_TAB, KEY_BACKSPACE, KEY_DELETE, KEY_LEFT, KEY_RIGHT, KEY_UP, KEY_DOWN,
    KEY_HOME, KEY_END, KEY_PGUP, KEY_PGDN, KEY_SPACE,
    KEY_F1, KEY_F2, KEY_F3, KEY_F4, KEY_F5, KEY_F6, KEY_F7, KEY_F8, KEY_F9, KEY_F10, KEY_F11, KEY_F12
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
