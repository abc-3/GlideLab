/*
 * platform_headless.c - no display.  Input comes from a script (env
 * GLIDERLAB_SCRIPT or file given by GLIDERLAB_SCRIPT_FILE), one command per
 * ';' or line:
 *   wait N            run N frames with no input
 *   move X Y          move the mouse
 *   click X Y         left click (press this frame, release next)
 *   rclick X Y        right click
 *   drag X0 Y0 X1 Y1  left-drag over several frames
 *   wheel N           scroll
 *   key NAME          press a key (esc, enter, tab, space, f1..f12, left, right, up, down, or a letter)
 *   text STRING       type text
 *   shot FILE.ppm     save the current frame
 *   size W H          resize the "window"
 *   quit
 * Time advances a fixed 1/60 s per frame so runs are reproducible.
 */
#include "platform.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

static char *g_script;
static char *g_pos;
static int g_w, g_h, g_wait, g_pending_release[2];
static double g_time;
static int g_frame;
static char g_shot[512];
static int g_drag_frames, g_drag_i;
static int g_dx0, g_dy0, g_dx1, g_dy1;

int plat_is_headless(void) { return 1; }

int plat_init(const char *title, int w, int h) {
    (void)title;
    g_w = w;
    g_h = h;
    const char *s = getenv("GLIDERLAB_SCRIPT");
    const char *fpath = getenv("GLIDERLAB_SCRIPT_FILE");
    if (fpath) {
        FILE *f = fopen(fpath, "r");
        if (f) {
            fseek(f, 0, SEEK_END);
            long n = ftell(f);
            fseek(f, 0, SEEK_SET);
            g_script = calloc((size_t)n + 2, 1);
            if (g_script && fread(g_script, 1, (size_t)n, f) != (size_t)n) g_script[0] = 0;
            fclose(f);
        }
    } else if (s) {
        g_script = strdup(s);
    } else {
        g_script = strdup("wait 5; shot gliderlab_headless.ppm; quit");
    }
    g_pos = g_script;
    return 1;
}

void plat_shutdown(void) {
    free(g_script);
    g_script = NULL;
}

void plat_set_title(const char *t) { (void)t; }

static int parse_key(const char *n) {
    if (!strcmp(n, "esc")) return PLAT_KEY_ESC;
    if (!strcmp(n, "enter")) return PLAT_KEY_ENTER;
    if (!strcmp(n, "tab")) return PLAT_KEY_TAB;
    if (!strcmp(n, "space")) return PLAT_KEY_SPACE;
    if (!strcmp(n, "left")) return PLAT_KEY_LEFT;
    if (!strcmp(n, "right")) return PLAT_KEY_RIGHT;
    if (!strcmp(n, "up")) return PLAT_KEY_UP;
    if (!strcmp(n, "down")) return PLAT_KEY_DOWN;
    if (!strcmp(n, "backspace")) return PLAT_KEY_BACKSPACE;
    if (!strcmp(n, "delete")) return PLAT_KEY_DELETE;
    if (n[0] == 'f' && isdigit((unsigned char)n[1])) return PLAT_KEY_F1 + atoi(n + 1) - 1;
    if (strlen(n) == 1) return (unsigned char)tolower((unsigned char)n[0]);
    return PLAT_KEY_NONE;
}

void plat_poll(Input *in) {
    in->resized = 0;
    in->wheel = 0;
    in->nkeys = 0;
    in->text[0] = 0;
    for (int i = 0; i < 3; i++) in->mpressed[i] = in->mreleased[i] = 0;
    for (int b = 0; b < 2; b++)
        if (g_pending_release[b]) {
            in->mdown[b] = 0;
            in->mreleased[b] = 1;
            g_pending_release[b] = 0;
        }
    g_time += 1.0 / 60.0;
    g_frame++;
    in->w = g_w;
    in->h = g_h;
    if (g_drag_frames > 0) {
        g_drag_i++;
        double t = (double)g_drag_i / g_drag_frames;
        in->mx = (int)(g_dx0 + (g_dx1 - g_dx0) * t);
        in->my = (int)(g_dy0 + (g_dy1 - g_dy0) * t);
        if (g_drag_i >= g_drag_frames) {
            g_drag_frames = 0;
            in->mdown[0] = 0;
            in->mreleased[0] = 1;
        }
        return;
    }
    if (g_wait > 0) {
        g_wait--;
        return;
    }
    /* execute commands until one consumes a frame */
    while (g_pos && *g_pos) {
        while (*g_pos && (isspace((unsigned char)*g_pos) || *g_pos == ';')) g_pos++;
        if (!*g_pos) break;
        char cmd[600];
        int n = 0;
        while (*g_pos && *g_pos != ';' && *g_pos != '\n' && n < (int)sizeof cmd - 1) cmd[n++] = *g_pos++;
        cmd[n] = 0;
        char op[32] = {0}, a1[512] = {0};
        int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
        sscanf(cmd, "%31s", op);
        if (!strcmp(op, "wait")) {
            sscanf(cmd, "%*s %d", &g_wait);
            if (g_wait > 0) g_wait--;
            return;
        } else if (!strcmp(op, "move")) {
            sscanf(cmd, "%*s %d %d", &in->mx, &in->my);
        } else if (!strcmp(op, "click") || !strcmp(op, "rclick")) {
            int b = op[0] == 'r' ? 1 : 0;
            sscanf(cmd, "%*s %d %d", &in->mx, &in->my);
            in->mdown[b] = 1;
            in->mpressed[b] = 1;
            g_pending_release[b] = 1;
            return;
        } else if (!strcmp(op, "drag")) {
            sscanf(cmd, "%*s %d %d %d %d", &x0, &y0, &x1, &y1);
            g_dx0 = x0;
            g_dy0 = y0;
            g_dx1 = x1;
            g_dy1 = y1;
            g_drag_frames = 12;
            g_drag_i = 0;
            in->mx = x0;
            in->my = y0;
            in->mdown[0] = 1;
            in->mpressed[0] = 1;
            return;
        } else if (!strcmp(op, "wheel")) {
            sscanf(cmd, "%*s %d", &in->wheel);
            return;
        } else if (!strcmp(op, "key")) {
            sscanf(cmd, "%*s %511s", a1);
            int k = parse_key(a1);
            if (k) in->keys[in->nkeys++] = k;
            return;
        } else if (!strcmp(op, "text")) {
            const char *t = cmd + 4;
            while (*t == ' ') t++;
            snprintf(in->text, sizeof in->text, "%s", t);
            return;
        } else if (!strcmp(op, "shot")) {
            sscanf(cmd, "%*s %511s", a1);
            snprintf(g_shot, sizeof g_shot, "%s", a1);
            return;
        } else if (!strcmp(op, "size")) {
            sscanf(cmd, "%*s %d %d", &g_w, &g_h);
            in->w = g_w;
            in->h = g_h;
            in->resized = 1;
            return;
        } else if (!strcmp(op, "quit")) {
            in->quit = 1;
            return;
        }
    }
    if (!g_pos || !*g_pos) in->quit = 1;
}

void plat_begin_frame(void) {}

void plat_present(const Framebuffer *fb) {
    if (g_shot[0]) {
        if (fb_save_ppm(fb, g_shot)) fprintf(stderr, "headless: wrote %s\n", g_shot);
        g_shot[0] = 0;
    }
}

double plat_time(void) { return g_time; }
void plat_sleep(double s) { (void)s; }
