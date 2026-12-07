/*
 * platform_x11.c - Xlib backend with MIT-SHM fast path.
 */
#define _GNU_SOURCE
#include "platform.h"
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#include <X11/extensions/XShm.h>
#include <sys/ipc.h>
#include <sys/shm.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

static Display *g_dpy;
static Window g_win;
static GC g_gc;
static Atom g_wm_delete;
static XImage *g_img;
static int g_img_w, g_img_h;
static int g_w, g_h;
static int g_mdown[3];
/* MIT-SHM fast path */
static int g_use_shm = -1;
static XShmSegmentInfo g_shminfo;
static XImage *g_shm_img;
static int g_shm_w, g_shm_h;
static int g_shm_error;

static int shm_error_handler(Display *d, XErrorEvent *e) {
    (void)d;
    (void)e;
    g_shm_error = 1;
    return 0;
}

static void shm_destroy(void) {
    if (!g_shm_img) return;
    XShmDetach(g_dpy, &g_shminfo);
    XDestroyImage(g_shm_img);
    shmdt(g_shminfo.shmaddr);
    g_shm_img = NULL;
}

static int shm_create(int w, int h) {
    shm_destroy();
    int scr = DefaultScreen(g_dpy);
    g_shm_img = XShmCreateImage(g_dpy, DefaultVisual(g_dpy, scr), (unsigned)DefaultDepth(g_dpy, scr), ZPixmap, NULL,
                                &g_shminfo, (unsigned)w, (unsigned)h);
    if (!g_shm_img) return 0;
    g_shminfo.shmid = shmget(IPC_PRIVATE, (size_t)g_shm_img->bytes_per_line * h, IPC_CREAT | 0600);
    if (g_shminfo.shmid < 0) {
        XDestroyImage(g_shm_img);
        g_shm_img = NULL;
        return 0;
    }
    g_shminfo.shmaddr = g_shm_img->data = shmat(g_shminfo.shmid, NULL, 0);
    g_shminfo.readOnly = False;
    g_shm_error = 0;
    XErrorHandler old = XSetErrorHandler(shm_error_handler);
    XShmAttach(g_dpy, &g_shminfo);
    XSync(g_dpy, False);
    XSetErrorHandler(old);
    shmctl(g_shminfo.shmid, IPC_RMID, NULL); /* freed automatically when detached */
    if (g_shm_error) {
        XDestroyImage(g_shm_img);
        shmdt(g_shminfo.shmaddr);
        g_shm_img = NULL;
        return 0;
    }
    g_shm_w = w;
    g_shm_h = h;
    return 1;
}

int plat_is_headless(void) { return 0; }

int plat_init(const char *title, int w, int h) {
    g_dpy = XOpenDisplay(NULL);
    if (!g_dpy) {
        fprintf(stderr, "GliderLab: cannot open X display (is DISPLAY set?)\n");
        return 0;
    }
    int scr = DefaultScreen(g_dpy);
    Visual *vis = DefaultVisual(g_dpy, scr);
    int depth = DefaultDepth(g_dpy, scr);
    if (depth < 24 || vis->red_mask != 0xFF0000 || vis->green_mask != 0xFF00 || vis->blue_mask != 0xFF) {
        fprintf(stderr, "GliderLab: needs a 24/32-bit TrueColor visual (got depth %d)\n", depth);
    }
    g_win = XCreateSimpleWindow(g_dpy, RootWindow(g_dpy, scr), 0, 0, (unsigned)w, (unsigned)h, 0,
                                BlackPixel(g_dpy, scr), BlackPixel(g_dpy, scr));
    XSelectInput(g_dpy, g_win,
                 ExposureMask | KeyPressMask | KeyReleaseMask | ButtonPressMask | ButtonReleaseMask | PointerMotionMask |
                     StructureNotifyMask | FocusChangeMask);
    XStoreName(g_dpy, g_win, title);
    XSizeHints *hints = XAllocSizeHints();
    if (hints) {
        hints->flags = PMinSize;
        hints->min_width = 960;
        hints->min_height = 640;
        XSetWMNormalHints(g_dpy, g_win, hints);
        XFree(hints);
    }
    g_wm_delete = XInternAtom(g_dpy, "WM_DELETE_WINDOW", False);
    XSetWMProtocols(g_dpy, g_win, &g_wm_delete, 1);
    g_gc = XCreateGC(g_dpy, g_win, 0, NULL);
    XMapWindow(g_dpy, g_win);
    XFlush(g_dpy);
    g_w = w;
    g_h = h;
    return 1;
}

void plat_shutdown(void) {
    if (!g_dpy) return;
    shm_destroy();
    if (g_img) {
        g_img->data = NULL; /* framebuffer memory is owned by the app */
        XDestroyImage(g_img);
        g_img = NULL;
    }
    XFreeGC(g_dpy, g_gc);
    XDestroyWindow(g_dpy, g_win);
    XCloseDisplay(g_dpy);
    g_dpy = NULL;
}

void plat_set_title(const char *title) {
    if (g_dpy) XStoreName(g_dpy, g_win, title);
}

static int map_key(KeySym ks) {
    switch (ks) {
    case XK_Escape: return KEY_ESC;
    case XK_Return:
    case XK_KP_Enter: return KEY_ENTER;
    case XK_Tab:
    case XK_ISO_Left_Tab: return KEY_TAB;
    case XK_BackSpace: return KEY_BACKSPACE;
    case XK_Delete: return KEY_DELETE;
    case XK_Left: return KEY_LEFT;
    case XK_Right: return KEY_RIGHT;
    case XK_Up: return KEY_UP;
    case XK_Down: return KEY_DOWN;
    case XK_Home: return KEY_HOME;
    case XK_End: return KEY_END;
    case XK_Page_Up: return KEY_PGUP;
    case XK_Page_Down: return KEY_PGDN;
    case XK_space: return KEY_SPACE;
    default: break;
    }
    if (ks >= XK_F1 && ks <= XK_F12) return KEY_F1 + (int)(ks - XK_F1);
    if (ks >= XK_a && ks <= XK_z) return (int)ks;
    if (ks >= XK_A && ks <= XK_Z) return (int)(ks - XK_A + XK_a);
    if (ks >= XK_0 && ks <= XK_9) return (int)ks;
    if (ks == XK_plus || ks == XK_equal || ks == XK_KP_Add) return '+';
    if (ks == XK_minus || ks == XK_KP_Subtract) return '-';
    if (ks == XK_bracketleft) return '[';
    if (ks == XK_bracketright) return ']';
    return KEY_NONE;
}

void plat_poll(Input *in) {
    in->resized = 0;
    in->wheel = 0;
    in->nkeys = 0;
    in->text[0] = 0;
    for (int i = 0; i < 3; i++) in->mpressed[i] = in->mreleased[i] = 0;
    int tlen = 0;
    while (g_dpy && XPending(g_dpy)) {
        XEvent ev;
        XNextEvent(g_dpy, &ev);
        switch (ev.type) {
        case ClientMessage:
            if ((Atom)ev.xclient.data.l[0] == g_wm_delete) in->quit = 1;
            break;
        case ConfigureNotify:
            if (ev.xconfigure.width != g_w || ev.xconfigure.height != g_h) {
                g_w = ev.xconfigure.width;
                g_h = ev.xconfigure.height;
                in->resized = 1;
            }
            break;
        case MotionNotify:
            in->mx = ev.xmotion.x;
            in->my = ev.xmotion.y;
            break;
        case ButtonPress:
        case ButtonRelease: {
            int down = ev.type == ButtonPress;
            in->mx = ev.xbutton.x;
            in->my = ev.xbutton.y;
            int b = -1;
            if (ev.xbutton.button == Button1) b = 0;
            else if (ev.xbutton.button == Button3) b = 1;
            else if (ev.xbutton.button == Button2) b = 2;
            else if (down && ev.xbutton.button == Button4) in->wheel++;
            else if (down && ev.xbutton.button == Button5) in->wheel--;
            if (b >= 0) {
                if (down && !g_mdown[b]) in->mpressed[b] = 1;
                if (!down && g_mdown[b]) in->mreleased[b] = 1;
                g_mdown[b] = down;
            }
            break;
        }
        case KeyPress: {
            char buf[16];
            KeySym ks;
            int n = XLookupString(&ev.xkey, buf, sizeof buf - 1, &ks, NULL);
            int k = map_key(ks);
            if (k && in->nkeys < INPUT_MAX_KEYS) in->keys[in->nkeys++] = k;
            if (n > 0 && !(ev.xkey.state & ControlMask)) {
                for (int i = 0; i < n; i++) {
                    unsigned char c = (unsigned char)buf[i];
                    if (c >= 32 && c != 127 && tlen < (int)sizeof in->text - 1) in->text[tlen++] = (char)c;
                }
                in->text[tlen] = 0;
            }
            in->shift = (ev.xkey.state & ShiftMask) != 0;
            in->ctrl = (ev.xkey.state & ControlMask) != 0;
            in->alt = (ev.xkey.state & Mod1Mask) != 0;
            break;
        }
        case KeyRelease:
            in->shift = (ev.xkey.state & ShiftMask) != 0 && ev.xkey.keycode != XKeysymToKeycode(g_dpy, XK_Shift_L) &&
                        ev.xkey.keycode != XKeysymToKeycode(g_dpy, XK_Shift_R);
            in->ctrl = (ev.xkey.state & ControlMask) != 0 && ev.xkey.keycode != XKeysymToKeycode(g_dpy, XK_Control_L) &&
                       ev.xkey.keycode != XKeysymToKeycode(g_dpy, XK_Control_R);
            break;
        case FocusOut:
            for (int i = 0; i < 3; i++) g_mdown[i] = 0;
            in->shift = in->ctrl = in->alt = 0;
            break;
        default: break;
        }
    }
    for (int i = 0; i < 3; i++) in->mdown[i] = g_mdown[i];
    in->w = g_w;
    in->h = g_h;
}

void plat_present(const Framebuffer *fb) {
    if (!g_dpy) return;
    if (g_use_shm < 0) g_use_shm = XShmQueryExtension(g_dpy) && !getenv("GLIDERLAB_NO_SHM");
    if (g_use_shm) {
        if ((!g_shm_img || g_shm_w != fb->w || g_shm_h != fb->h) && !shm_create(fb->w, fb->h)) g_use_shm = 0;
        if (g_use_shm) {
            for (int y = 0; y < fb->h; y++)
                memcpy(g_shm_img->data + (size_t)y * g_shm_img->bytes_per_line, fb->px + (size_t)y * fb->w,
                       (size_t)fb->w * 4);
            XShmPutImage(g_dpy, g_win, g_gc, g_shm_img, 0, 0, 0, 0, (unsigned)fb->w, (unsigned)fb->h, False);
            XSync(g_dpy, False); /* the buffer is reused next frame */
            return;
        }
    }
    if (!g_img || g_img_w != fb->w || g_img_h != fb->h || g_img->data != (char *)fb->px) {
        if (g_img) {
            g_img->data = NULL;
            XDestroyImage(g_img);
        }
        int scr = DefaultScreen(g_dpy);
        g_img = XCreateImage(g_dpy, DefaultVisual(g_dpy, scr), (unsigned)DefaultDepth(g_dpy, scr), ZPixmap, 0,
                             (char *)fb->px, (unsigned)fb->w, (unsigned)fb->h, 32, fb->w * 4);
        g_img_w = fb->w;
        g_img_h = fb->h;
    }
    if (g_img) XPutImage(g_dpy, g_win, g_gc, g_img, 0, 0, 0, 0, (unsigned)fb->w, (unsigned)fb->h);
    XFlush(g_dpy);
}

double plat_time(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

void plat_sleep(double s) {
    if (s <= 0) return;
    struct timespec ts;
    ts.tv_sec = (time_t)s;
    ts.tv_nsec = (long)((s - (double)ts.tv_sec) * 1e9);
    nanosleep(&ts, NULL);
}
