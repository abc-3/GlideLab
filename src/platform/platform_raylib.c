/*
 * platform_raylib.c - raylib desktop window, input, and frame lifecycle.
 */
#include "platform.h"
#include "../render/font.h"
#define Camera RaylibCamera
#include "raylib.h"
#undef Camera
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static char g_screenshot[512];
static int g_screenshot_frames;
static int g_screenshot_done;

int plat_is_headless(void) { return 0; }

int plat_init(const char *title, int w, int h) {
    SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_MSAA_4X_HINT);
    InitWindow(w, h, title);
    if (!IsWindowReady()) {
        fprintf(stderr, "GlideLab: raylib could not create a desktop window\n");
        return 0;
    }
    SetWindowMinSize(960, 640);
    SetExitKey(KEY_NULL);
    const char *screenshot = getenv("GLIDERLAB_SCREENSHOT");
    if (screenshot) snprintf(g_screenshot, sizeof g_screenshot, "%s", screenshot);
    if (!text_backend_init()) {
        CloseWindow();
        return 0;
    }
    return 1;
}

void plat_shutdown(void) {
    if (!IsWindowReady()) return;
    text_backend_shutdown();
    CloseWindow();
}

void plat_set_title(const char *title) {
    if (IsWindowReady()) SetWindowTitle(title);
}

static int map_key(int key) {
    if (key >= KEY_A && key <= KEY_Z) return 'a' + key - KEY_A;
    if (key >= KEY_ZERO && key <= KEY_NINE) return '0' + key - KEY_ZERO;
    if (key >= KEY_F1 && key <= KEY_F12) return PLAT_KEY_F1 + key - KEY_F1;
    switch (key) {
    case KEY_ESCAPE: return PLAT_KEY_ESC;
    case KEY_ENTER: return PLAT_KEY_ENTER;
    case KEY_TAB: return PLAT_KEY_TAB;
    case KEY_BACKSPACE: return PLAT_KEY_BACKSPACE;
    case KEY_DELETE: return PLAT_KEY_DELETE;
    case KEY_LEFT: return PLAT_KEY_LEFT;
    case KEY_RIGHT: return PLAT_KEY_RIGHT;
    case KEY_UP: return PLAT_KEY_UP;
    case KEY_DOWN: return PLAT_KEY_DOWN;
    case KEY_HOME: return PLAT_KEY_HOME;
    case KEY_END: return PLAT_KEY_END;
    case KEY_PAGE_UP: return PLAT_KEY_PGUP;
    case KEY_PAGE_DOWN: return PLAT_KEY_PGDN;
    case KEY_SPACE: return PLAT_KEY_SPACE;
    case KEY_EQUAL: return '=';
    case KEY_MINUS: return '-';
    case KEY_LEFT_BRACKET: return '[';
    case KEY_RIGHT_BRACKET: return ']';
    case KEY_KP_ADD: return '+';
    case KEY_KP_SUBTRACT: return '-';
    default: return PLAT_KEY_NONE;
    }
}

static void append_utf8(char *dst, int cap, int *len, unsigned int cp) {
    unsigned char b[4];
    int n;
    if (cp <= 0x7F) {
        b[0] = (unsigned char)cp;
        n = 1;
    } else if (cp <= 0x7FF) {
        b[0] = (unsigned char)(0xC0 | (cp >> 6));
        b[1] = (unsigned char)(0x80 | (cp & 0x3F));
        n = 2;
    } else if (cp <= 0xFFFF && (cp < 0xD800 || cp > 0xDFFF)) {
        b[0] = (unsigned char)(0xE0 | (cp >> 12));
        b[1] = (unsigned char)(0x80 | ((cp >> 6) & 0x3F));
        b[2] = (unsigned char)(0x80 | (cp & 0x3F));
        n = 3;
    } else if (cp <= 0x10FFFF) {
        b[0] = (unsigned char)(0xF0 | (cp >> 18));
        b[1] = (unsigned char)(0x80 | ((cp >> 12) & 0x3F));
        b[2] = (unsigned char)(0x80 | ((cp >> 6) & 0x3F));
        b[3] = (unsigned char)(0x80 | (cp & 0x3F));
        n = 4;
    } else {
        return;
    }
    if (*len + n >= cap) return;
    memcpy(dst + *len, b, (size_t)n);
    *len += n;
    dst[*len] = 0;
}

void plat_poll(Input *in) {
    in->resized = IsWindowResized();
    in->quit = WindowShouldClose() || g_screenshot_done;
    in->w = GetScreenWidth();
    in->h = GetScreenHeight();
    in->nkeys = 0;
    in->wheel = (int)roundf(GetMouseWheelMove());
    in->text[0] = 0;

    Vector2 mouse = GetMousePosition();
    in->mx = (int)mouse.x;
    in->my = (int)mouse.y;
    const int buttons[] = {MOUSE_BUTTON_LEFT, MOUSE_BUTTON_RIGHT, MOUSE_BUTTON_MIDDLE};
    for (int i = 0; i < 3; i++) {
        in->mdown[i] = IsMouseButtonDown(buttons[i]);
        in->mpressed[i] = IsMouseButtonPressed(buttons[i]);
        in->mreleased[i] = IsMouseButtonReleased(buttons[i]);
    }

    for (int key = KEY_SPACE; key <= KEY_KP_EQUAL && in->nkeys < INPUT_MAX_KEYS; key++) {
        if (!IsKeyPressed(key)) continue;
        int mapped = map_key(key);
        if (mapped != PLAT_KEY_NONE) in->keys[in->nkeys++] = mapped;
    }
    in->shift = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
    in->ctrl = IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL);
    in->alt = IsKeyDown(KEY_LEFT_ALT) || IsKeyDown(KEY_RIGHT_ALT);

    int text_len = 0;
    int codepoint;
    while ((codepoint = GetCharPressed()) > 0) append_utf8(in->text, (int)sizeof in->text, &text_len, (unsigned)codepoint);
}

void plat_begin_frame(void) { BeginDrawing(); }

void plat_present(const Framebuffer *fb) {
    (void)fb;
    EndDrawing();
    if (g_screenshot[0] && ++g_screenshot_frames >= 30) {
        TakeScreenshot(g_screenshot);
        g_screenshot[0] = 0;
        g_screenshot_done = 1;
    }
}

double plat_time(void) { return GetTime(); }

void plat_sleep(double seconds) {
    if (seconds > 0) WaitTime(seconds);
}
