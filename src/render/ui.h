/*
 * ui.h - immediate-mode UI toolkit using the shared drawing primitives.
 */
#ifndef UI_H
#define UI_H

#include "raster.h"
#include "font.h"
#include "../platform/platform.h"

typedef struct {
    int x, y, w, h;
} Rect;

static inline Rect rect(int x, int y, int w, int h) {
    Rect r = {x, y, w, h};
    return r;
}
static inline int rect_in(Rect r, int x, int y) { return x >= r.x && y >= r.y && x < r.x + r.w && y < r.y + r.h; }

/* theme */
#define COL_BG 0x161B22
#define COL_PANEL 0x1D232B
#define COL_PANEL2 0x232A34
#define COL_BORDER 0x313B47
#define COL_WIDGET 0x2A323D
#define COL_HOVER 0x35414F
#define COL_TEXT 0xE6EDF3
#define COL_DIM 0x93A1AF
#define COL_ACCENT 0x3FA7FF
#define COL_GOOD 0x49C06F
#define COL_WARN 0xF0B43C
#define COL_BAD 0xE5534B

enum { BTN_NORMAL = 0, BTN_PRIMARY, BTN_DANGER, BTN_ON, BTN_FLAT };

typedef struct {
    Framebuffer *fb;
    Input *in;
    double t;
    int mx, my;
    unsigned hot, active, next_hot;
    int mouse_used;         /* a widget owns the mouse this frame */
    int block_mouse;        /* an overlay swallowed this click */
    Rect modal;             /* if w > 0 a modal dialog is open: only widgets on layer 1 react */
    int layer;              /* 0 = normal UI, 1 = modal dialog being drawn */
    /* drag state */
    int drag_x0, drag_y0, drag_moved;
    double drag_v0;
    /* text editing */
    unsigned edit_id;
    char edit[160];
    int edit_cur;
    int edit_commit;        /* set when Enter pressed / focus lost */
    int edit_select_all;
    /* dropdown */
    unsigned open_id;
    Rect open_rect, open_list;
    const char *const *open_opts;
    int open_n, open_sel, open_scroll;
    unsigned result_id;
    int result_val, has_result;
    /* tooltip */
    char tip[400];
    unsigned tip_id, tip_cand;
    double tip_t0;
    int tip_x, tip_y;
    /* keyboard consumed by a focused text field */
    int keys_captured;
} UI;

unsigned ui_hash(const char *s, const void *p, int n);

void ui_begin(UI *ui, Framebuffer *fb, Input *in, double t);
void ui_end(UI *ui);
int ui_mouse_ok(UI *ui, Rect r); /* mouse is over r and interaction allowed */

void ui_panel(UI *ui, Rect r, const char *title);
void ui_label(UI *ui, int x, int y, const char *s, uint32_t col, FontSize fs);
void ui_labelf(UI *ui, int x, int y, uint32_t col, FontSize fs, const char *fmt, ...) __attribute__((format(printf, 6, 7)));
void ui_tip(UI *ui, Rect r, const char *tip);

int ui_button(UI *ui, Rect r, const char *label, int style);
int ui_button_id(UI *ui, unsigned id, Rect r, const char *label, int style);
int ui_checkbox(UI *ui, Rect r, const char *label, int *v);
int ui_tabs(UI *ui, Rect r, const char *const *labels, int n, int *sel);
/* numeric field: label on the left (label_w px), value box on the right */
int ui_number(UI *ui, Rect r, int label_w, const char *label, double *v, double step, double lo, double hi,
              const char *fmt, const char *unit);
int ui_int(UI *ui, Rect r, int label_w, const char *label, int *v, int lo, int hi);
int ui_choice(UI *ui, Rect r, int label_w, const char *label, int *idx, const char *const *opts, int n);
int ui_text(UI *ui, Rect r, int label_w, const char *label, char *buf, int cap);
int ui_slider(UI *ui, Rect r, int label_w, const char *label, double *v, double lo, double hi, const char *fmt);
int ui_color(UI *ui, Rect r, int label_w, const char *label, unsigned int *col);

/* vertical form layout with scrolling */
typedef struct {
    UI *ui;
    Rect area;
    int x, y, w, y0;
    int label_w, row_h, gap;
    int *scroll;
    int content_h;
} Form;

void form_begin(Form *f, UI *ui, Rect area, int *scroll, int label_w);
Rect form_row(Form *f, int h);
void form_heading(Form *f, const char *title);
void form_text(Form *f, const char *txt, uint32_t col);
void form_end(Form *f);

#endif
