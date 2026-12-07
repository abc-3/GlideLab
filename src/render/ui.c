/*
 * ui.c - see ui.h
 */
#include "ui.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>

unsigned ui_hash(const char *s, const void *p, int n) {
    unsigned h = 2166136261u;
    if (s)
        for (; *s; s++) h = (h ^ (unsigned char)*s) * 16777619u;
    uintptr_t q = (uintptr_t)p;
    for (int i = 0; i < (int)sizeof q; i++) h = (h ^ ((q >> (8 * i)) & 255)) * 16777619u;
    h = (h ^ (unsigned)n) * 16777619u;
    return h ? h : 1;
}

void ui_begin(UI *ui, Framebuffer *fb, Input *in, double t) {
    ui->fb = fb;
    ui->in = in;
    ui->t = t;
    ui->mx = in->mx;
    ui->my = in->my;
    ui->hot = ui->next_hot;
    ui->next_hot = 0;
    ui->block_mouse = 0;
    ui->mouse_used = ui->active != 0 || ui->edit_id != 0;
    ui->tip_cand = 0;
    ui->keys_captured = ui->edit_id != 0;
    ui->layer = 0;
    if (ui->open_id) {
        ui->mouse_used = 1;
        if (in->mpressed[0] || in->mpressed[1]) {
            ui->block_mouse = 1; /* the overlay handles (or dismisses) this click */
        }
    }
}

int ui_mouse_ok(UI *ui, Rect r) {
    if (ui->block_mouse) return 0;
    if (!rect_in(r, ui->mx, ui->my)) return 0;
    if (ui->modal.w > 0 && (ui->layer == 0 || !rect_in(ui->modal, ui->mx, ui->my))) return 0;
    Framebuffer *fb = ui->fb;
    if (ui->mx < fb->cx0 || ui->my < fb->cy0 || ui->mx >= fb->cx1 || ui->my >= fb->cy1) return 0;
    return 1;
}

/* generic press/drag/click behaviour. returns 1 on click (press + release over the widget) */
static int behave(UI *ui, unsigned id, Rect r, int *held, int *hover) {
    int over = ui_mouse_ok(ui, r);
    int clicked = 0;
    if (over) {
        ui->next_hot = id;
        ui->tip_cand = id;
        ui->mouse_used = 1;
    }
    if (over && ui->in->mpressed[0] && (ui->active == 0 || ui->active == id)) {
        ui->active = id;
        ui->drag_x0 = ui->mx;
        ui->drag_y0 = ui->my;
        ui->drag_moved = 0;
    }
    if (ui->active == id) {
        ui->mouse_used = 1;
        if (abs(ui->mx - ui->drag_x0) > 3 || abs(ui->my - ui->drag_y0) > 3) ui->drag_moved = 1;
        if (ui->in->mreleased[0] || !ui->in->mdown[0]) {
            if (over && ui->in->mreleased[0]) clicked = 1;
            ui->active = 0;
        }
    }
    if (held) *held = ui->active == id;
    if (hover) *hover = over;
    return clicked;
}

void ui_panel(UI *ui, Rect r, const char *title) {
    draw_fill_rect(ui->fb, r.x, r.y, r.w, r.h, COL_PANEL);
    draw_rect(ui->fb, r.x, r.y, r.w, r.h, COL_BORDER);
    if (title) {
        draw_fill_rect(ui->fb, r.x + 1, r.y + 1, r.w - 2, 24, COL_PANEL2);
        text_draw(ui->fb, r.x + 8, r.y + 5, title, COL_TEXT, FONT_NORMAL);
    }
}

void ui_label(UI *ui, int x, int y, const char *s, uint32_t col, FontSize fs) { text_draw(ui->fb, x, y, s, col, fs); }

void ui_labelf(UI *ui, int x, int y, uint32_t col, FontSize fs, const char *fmt, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    text_draw(ui->fb, x, y, buf, col, fs);
}

void ui_tip(UI *ui, Rect r, const char *tip) {
    if (!tip || !ui_mouse_ok(ui, r)) return;
    unsigned id = ui_hash(tip, NULL, r.x * 7919 + r.y);
    ui->tip_cand = id;
    if (ui->tip_id != id) {
        ui->tip_id = id;
        ui->tip_t0 = ui->t;
        snprintf(ui->tip, sizeof ui->tip, "%s", tip);
    }
    ui->tip_x = ui->mx;
    ui->tip_y = ui->my;
}

int ui_button_id(UI *ui, unsigned id, Rect r, const char *label, int style) {
    int held, hover;
    int clicked = behave(ui, id, r, &held, &hover);
    uint32_t bg = COL_WIDGET, fg = COL_TEXT;
    switch (style) {
    case BTN_PRIMARY: bg = 0x2B78C2; break;
    case BTN_DANGER: bg = 0x8E3232; break;
    case BTN_ON: bg = 0x2B5D8A; break;
    case BTN_FLAT: bg = COL_PANEL; break;
    default: break;
    }
    if (hover) bg = mix(bg, 0xFFFFFF, 0.12f);
    if (held) bg = mix(bg, 0x000000, 0.2f);
    draw_round_rect(ui->fb, r.x, r.y, r.w, r.h, 4, bg, 255);
    if (style == BTN_ON) draw_fill_rect(ui->fb, r.x + 3, r.y + r.h - 3, r.w - 6, 2, COL_ACCENT);
    int tw = text_width(label, FONT_NORMAL);
    text_draw(ui->fb, r.x + (r.w - tw) / 2, r.y + (r.h - text_height(FONT_NORMAL)) / 2, label, fg, FONT_NORMAL);
    return clicked;
}

int ui_button(UI *ui, Rect r, const char *label, int style) {
    return ui_button_id(ui, ui_hash(label, NULL, r.x * 31 + r.y), r, label, style);
}

int ui_checkbox(UI *ui, Rect r, const char *label, int *v) {
    unsigned id = ui_hash(label, v, 0);
    int hover;
    int clicked = behave(ui, id, r, NULL, &hover);
    int bx = r.x, by = r.y + (r.h - 14) / 2;
    draw_round_rect(ui->fb, bx, by, 14, 14, 3, hover ? COL_HOVER : COL_WIDGET, 255);
    if (*v) {
        draw_thick_line(ui->fb, bx + 3, by + 7, bx + 6, by + 10, 2, COL_ACCENT);
        draw_thick_line(ui->fb, bx + 6, by + 10, bx + 11, by + 3, 2, COL_ACCENT);
    }
    text_draw(ui->fb, bx + 20, r.y + (r.h - text_height(FONT_NORMAL)) / 2, label, COL_TEXT, FONT_NORMAL);
    if (clicked) {
        *v = !*v;
        return 1;
    }
    return 0;
}

int ui_tabs(UI *ui, Rect r, const char *const *labels, int n, int *sel) {
    int changed = 0;
    int x = r.x;
    for (int i = 0; i < n; i++) {
        int w = text_width(labels[i], FONT_NORMAL) + 22;
        Rect b = rect(x, r.y, w, r.h);
        unsigned id = ui_hash(labels[i], sel, i);
        int hover;
        int clicked = behave(ui, id, b, NULL, &hover);
        uint32_t bg = (*sel == i) ? COL_PANEL2 : (hover ? COL_HOVER : COL_PANEL);
        draw_fill_rect(ui->fb, b.x, b.y, b.w, b.h, bg);
        if (*sel == i) draw_fill_rect(ui->fb, b.x, b.y + b.h - 2, b.w, 2, COL_ACCENT);
        text_draw(ui->fb, b.x + 11, b.y + (b.h - text_height(FONT_NORMAL)) / 2, labels[i], *sel == i ? COL_TEXT : COL_DIM,
                  FONT_NORMAL);
        if (clicked && *sel != i) {
            *sel = i;
            changed = 1;
        }
        x += w + 2;
    }
    return changed;
}

/* ---- text editing core ---- */
static void edit_begin(UI *ui, unsigned id, const char *initial) {
    ui->edit_id = id;
    snprintf(ui->edit, sizeof ui->edit, "%s", initial);
    ui->edit_cur = (int)strlen(ui->edit);
    ui->edit_select_all = 1;
    ui->edit_commit = 0;
}

/* returns 1 = commit, -1 = cancel, 0 = still editing */
static int edit_update(UI *ui, Rect box) {
    Input *in = ui->in;
    ui->keys_captured = 1;
    if (in->text[0]) {
        if (ui->edit_select_all) {
            ui->edit[0] = 0;
            ui->edit_cur = 0;
            ui->edit_select_all = 0;
        }
        int len = (int)strlen(ui->edit), add = (int)strlen(in->text);
        if (len + add < (int)sizeof ui->edit - 1) {
            memmove(ui->edit + ui->edit_cur + add, ui->edit + ui->edit_cur, (size_t)(len - ui->edit_cur + 1));
            memcpy(ui->edit + ui->edit_cur, in->text, (size_t)add);
            ui->edit_cur += add;
        }
    }
    for (int k = 0; k < in->nkeys; k++) {
        int key = in->keys[k];
        int len = (int)strlen(ui->edit);
        if (key == PLAT_KEY_BACKSPACE) {
            if (ui->edit_select_all) {
                ui->edit[0] = 0;
                ui->edit_cur = 0;
                ui->edit_select_all = 0;
            } else if (ui->edit_cur > 0) {
                memmove(ui->edit + ui->edit_cur - 1, ui->edit + ui->edit_cur, (size_t)(len - ui->edit_cur + 1));
                ui->edit_cur--;
            }
        } else if (key == PLAT_KEY_DELETE) {
            if (ui->edit_cur < len) memmove(ui->edit + ui->edit_cur, ui->edit + ui->edit_cur + 1, (size_t)(len - ui->edit_cur));
        } else if (key == PLAT_KEY_LEFT) {
            ui->edit_select_all = 0;
            if (ui->edit_cur > 0) ui->edit_cur--;
        } else if (key == PLAT_KEY_RIGHT) {
            ui->edit_select_all = 0;
            if (ui->edit_cur < len) ui->edit_cur++;
        } else if (key == PLAT_KEY_HOME) {
            ui->edit_cur = 0;
        } else if (key == PLAT_KEY_END) {
            ui->edit_cur = len;
        } else if (key == PLAT_KEY_ENTER || key == PLAT_KEY_TAB) {
            return 1;
        } else if (key == PLAT_KEY_ESC) {
            return -1;
        }
    }
    if ((in->mpressed[0] || in->mpressed[1]) && !rect_in(box, ui->mx, ui->my)) return 1;
    return 0;
}

static void edit_draw(UI *ui, Rect box) {
    draw_round_rect(ui->fb, box.x, box.y, box.w, box.h, 3, 0x0F141A, 255);
    draw_rect(ui->fb, box.x, box.y, box.w, box.h, COL_ACCENT);
    int ty = box.y + (box.h - text_height(FONT_NORMAL)) / 2;
    if (ui->edit_select_all && ui->edit[0]) {
        int w = text_width(ui->edit, FONT_NORMAL);
        draw_fill_rect(ui->fb, box.x + 5, ty, w, text_height(FONT_NORMAL), 0x245A8C);
    }
    text_draw(ui->fb, box.x + 5, ty, ui->edit, COL_TEXT, FONT_NORMAL);
    char tmp[160];
    snprintf(tmp, sizeof tmp, "%.*s", ui->edit_cur, ui->edit);
    int cx = box.x + 5 + text_width(tmp, FONT_NORMAL);
    if (fmod(ui->t, 1.0) < 0.6) draw_fill_rect(ui->fb, cx, ty + 1, 1, text_height(FONT_NORMAL) - 2, COL_TEXT);
}

int ui_number(UI *ui, Rect r, int label_w, const char *label, double *v, double step, double lo, double hi,
              const char *fmt, const char *unit) {
    unsigned id = ui_hash(label, v, 1);
    int changed = 0;
    const int bw = 16;
    if (label) text_draw(ui->fb, r.x, r.y + (r.h - text_height(FONT_NORMAL)) / 2, label, COL_DIM, FONT_NORMAL);
    Rect box = rect(r.x + label_w, r.y, r.w - label_w - 2 * bw - 2, r.h);
    Rect bm = rect(box.x + box.w + 1, r.y, bw, r.h), bp = rect(bm.x + bw + 1, r.y, bw, r.h);
    if (ui->edit_id == id) {
        int res = edit_update(ui, box);
        if (res == 1) {
            char *end;
            double nv = strtod(ui->edit, &end);
            if (end != ui->edit) {
                if (nv < lo) nv = lo;
                if (nv > hi) nv = hi;
                if (nv != *v) {
                    *v = nv;
                    changed = 1;
                }
            }
            ui->edit_id = 0;
        } else if (res == -1) {
            ui->edit_id = 0;
        } else {
            edit_draw(ui, box);
            return 0;
        }
    }
    int held, hover;
    int clicked = behave(ui, id, box, &held, &hover);
    if (held && ui->drag_moved) {
        if (!changed && ui->in->mpressed[0]) ui->drag_v0 = *v;
        double k = ui->in->shift ? 0.1 : 1.0;
        double nv = ui->drag_v0 + (ui->mx - ui->drag_x0) / 4.0 * step * k;
        nv = round(nv / (step * k)) * (step * k);
        if (nv < lo) nv = lo;
        if (nv > hi) nv = hi;
        if (nv != *v) {
            *v = nv;
            changed = 1;
        }
    } else if (held) {
        ui->drag_v0 = *v;
    }
    if (clicked && !ui->drag_moved) {
        char buf[64];
        snprintf(buf, sizeof buf, fmt, *v);
        /* strip trailing zeros for editing */
        edit_begin(ui, id, buf);
    }
    if (hover && ui->in->wheel && ui->in->ctrl) {
        double nv = *v + step * ui->in->wheel;
        if (nv < lo) nv = lo;
        if (nv > hi) nv = hi;
        if (nv != *v) {
            *v = nv;
            changed = 1;
        }
        ui->in->wheel = 0;
    }
    uint32_t bg = held ? COL_HOVER : (hover ? COL_HOVER : COL_WIDGET);
    draw_round_rect(ui->fb, box.x, box.y, box.w, box.h, 3, bg, 255);
    char buf[96];
    snprintf(buf, sizeof buf, fmt, *v);
    if (unit && unit[0]) {
        size_t n = strlen(buf);
        snprintf(buf + n, sizeof buf - n, " %s", unit);
    }
    text_draw(ui->fb, box.x + 6, box.y + (box.h - text_height(FONT_NORMAL)) / 2, buf, COL_TEXT, FONT_NORMAL);
    if (ui_button_id(ui, id ^ 0x1111, bm, "-", BTN_NORMAL)) {
        double nv = *v - step * (ui->in->shift ? 10 : 1);
        *v = nv < lo ? lo : nv;
        changed = 1;
    }
    if (ui_button_id(ui, id ^ 0x2222, bp, "+", BTN_NORMAL)) {
        double nv = *v + step * (ui->in->shift ? 10 : 1);
        *v = nv > hi ? hi : nv;
        changed = 1;
    }
    return changed;
}

int ui_int(UI *ui, Rect r, int label_w, const char *label, int *v, int lo, int hi) {
    double d = *v;
    int ch = ui_number(ui, r, label_w, label, &d, 1, lo, hi, "%.0f", "");
    if (ch) *v = (int)lround(d);
    return ch;
}

int ui_choice(UI *ui, Rect r, int label_w, const char *label, int *idx, const char *const *opts, int n) {
    unsigned id = ui_hash(label, idx, 2);
    int changed = 0;
    if (ui->has_result && ui->result_id == id) {
        if (ui->result_val != *idx) {
            *idx = ui->result_val;
            changed = 1;
        }
        ui->has_result = 0;
    }
    if (label) text_draw(ui->fb, r.x, r.y + (r.h - text_height(FONT_NORMAL)) / 2, label, COL_DIM, FONT_NORMAL);
    Rect box = rect(r.x + label_w, r.y, r.w - label_w, r.h);
    int hover;
    int clicked = behave(ui, id, box, NULL, &hover);
    draw_round_rect(ui->fb, box.x, box.y, box.w, box.h, 3, (hover || ui->open_id == id) ? COL_HOVER : COL_WIDGET, 255);
    const char *cur = (*idx >= 0 && *idx < n) ? opts[*idx] : "-";
    Framebuffer *fb = ui->fb;
    int ocx1 = fb->cx1;
    if (box.x + box.w - 18 < fb->cx1) fb->cx1 = box.x + box.w - 18;
    text_draw(fb, box.x + 6, box.y + (box.h - text_height(FONT_NORMAL)) / 2, cur, COL_TEXT, FONT_NORMAL);
    fb->cx1 = ocx1;
    float ax = (float)(box.x + box.w - 12), ay = (float)(box.y + box.h / 2);
    draw_fill_tri2d(fb, ax - 4, ay - 2, ax + 4, ay - 2, ax, ay + 3, COL_DIM, 255);
    if (clicked) {
        if (ui->open_id == id) {
            ui->open_id = 0;
        } else {
            ui->open_id = id;
            ui->open_rect = box;
            ui->open_opts = opts;
            ui->open_n = n;
            ui->open_sel = *idx;
            ui->open_scroll = 0;
            int rows = n < 16 ? n : 16;
            int lh = 20, h = rows * lh + 4;
            int y = box.y + box.h + 1;
            if (y + h > fb->h - 4) y = box.y - h - 1;
            if (y < 4) y = 4;
            int w = box.w;
            for (int i = 0; i < n; i++) {
                int tw = text_width(opts[i], FONT_NORMAL) + 20;
                if (tw > w) w = tw;
            }
            int x = box.x;
            if (x + w > fb->w - 4) x = fb->w - 4 - w;
            ui->open_list = rect(x, y, w, h);
            if (*idx >= 16) ui->open_scroll = *idx - 8;
        }
    }
    if (hover && ui->in->wheel && ui->in->ctrl && ui->open_id != id && n > 0) {
        int ni = *idx - ui->in->wheel;
        if (ni < 0) ni = 0;
        if (ni >= n) ni = n - 1;
        if (ni != *idx) {
            *idx = ni;
            changed = 1;
        }
        ui->in->wheel = 0;
    }
    return changed;
}

int ui_text(UI *ui, Rect r, int label_w, const char *label, char *buf, int cap) {
    unsigned id = ui_hash(label, buf, 3);
    if (label) text_draw(ui->fb, r.x, r.y + (r.h - text_height(FONT_NORMAL)) / 2, label, COL_DIM, FONT_NORMAL);
    Rect box = rect(r.x + label_w, r.y, r.w - label_w, r.h);
    if (ui->edit_id == id) {
        int res = edit_update(ui, box);
        if (res == 1) {
            snprintf(buf, (size_t)cap, "%s", ui->edit);
            ui->edit_id = 0;
            return 1;
        }
        if (res == -1) {
            ui->edit_id = 0;
            return 0;
        }
        edit_draw(ui, box);
        return 0;
    }
    int hover;
    int clicked = behave(ui, id, box, NULL, &hover);
    draw_round_rect(ui->fb, box.x, box.y, box.w, box.h, 3, hover ? COL_HOVER : COL_WIDGET, 255);
    Framebuffer *fb = ui->fb;
    int ocx1 = fb->cx1;
    if (box.x + box.w - 4 < fb->cx1) fb->cx1 = box.x + box.w - 4;
    text_draw(fb, box.x + 6, box.y + (box.h - text_height(FONT_NORMAL)) / 2, buf, COL_TEXT, FONT_NORMAL);
    fb->cx1 = ocx1;
    if (clicked) edit_begin(ui, id, buf);
    return 0;
}

int ui_slider(UI *ui, Rect r, int label_w, const char *label, double *v, double lo, double hi, const char *fmt) {
    unsigned id = ui_hash(label, v, 4);
    if (label) text_draw(ui->fb, r.x, r.y + (r.h - text_height(FONT_NORMAL)) / 2, label, COL_DIM, FONT_NORMAL);
    Rect box = rect(r.x + label_w, r.y, r.w - label_w - 64, r.h);
    int held, hover;
    behave(ui, id, box, &held, &hover);
    int changed = 0;
    if (held) {
        double t = (double)(ui->mx - box.x) / (box.w > 1 ? box.w - 1 : 1);
        if (t < 0) t = 0;
        if (t > 1) t = 1;
        double nv = lo + (hi - lo) * t;
        if (nv != *v) {
            *v = nv;
            changed = 1;
        }
    }
    int cy = box.y + box.h / 2;
    draw_round_rect(ui->fb, box.x, cy - 2, box.w, 4, 2, COL_WIDGET, 255);
    double t = (hi > lo) ? (*v - lo) / (hi - lo) : 0;
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    int kx = box.x + (int)(t * (box.w - 1));
    draw_round_rect(ui->fb, box.x, cy - 2, kx - box.x, 4, 2, COL_ACCENT, 255);
    draw_fill_circle(ui->fb, (float)kx, (float)cy, 6, hover || held ? 0xFFFFFF : 0xD0D8E0, 255);
    char buf[64];
    snprintf(buf, sizeof buf, fmt, *v);
    text_draw(ui->fb, box.x + box.w + 8, r.y + (r.h - text_height(FONT_NORMAL)) / 2, buf, COL_TEXT, FONT_NORMAL);
    return changed;
}

int ui_color(UI *ui, Rect r, int label_w, const char *label, unsigned int *col) {
    static const unsigned int pal[] = {0,        0xF2F2EE, 0x1E1E1E, 0xE8EEF2, 0x1F4E9A, 0xD02A2A, 0xF07F1E,
                                       0xF0D030, 0x3BA545, 0x3B78D6, 0x8A4FC2, 0xE86DA8, 0x8B5A2B, 0x9AA2AA};
    const int n = (int)(sizeof pal / sizeof pal[0]);
    if (label) text_draw(ui->fb, r.x, r.y + (r.h - text_height(FONT_NORMAL)) / 2, label, COL_DIM, FONT_NORMAL);
    int changed = 0;
    int sw = (r.w - label_w) / n;
    if (sw > 20) sw = 20;
    for (int i = 0; i < n; i++) {
        Rect b = rect(r.x + label_w + i * sw, r.y + 2, sw - 2, r.h - 4);
        unsigned id = ui_hash(label, col, 100 + i);
        int hover;
        if (behave(ui, id, b, NULL, &hover)) {
            *col = pal[i];
            changed = 1;
        }
        if (pal[i] == 0) {
            draw_fill_rect(ui->fb, b.x, b.y, b.w, b.h, 0xD8C898);
            draw_line(ui->fb, (float)b.x, (float)(b.y + b.h), (float)(b.x + b.w), (float)b.y, 0x806040);
        } else {
            draw_fill_rect(ui->fb, b.x, b.y, b.w, b.h, pal[i]);
        }
        if (*col == pal[i]) draw_rect(ui->fb, b.x - 1, b.y - 1, b.w + 2, b.h + 2, COL_ACCENT);
        else if (hover) draw_rect(ui->fb, b.x - 1, b.y - 1, b.w + 2, b.h + 2, COL_DIM);
    }
    return changed;
}

/* ---- overlays ---- */
void ui_end(UI *ui) {
    Framebuffer *fb = ui->fb;
    fb_reset_clip(fb);
    Input *in = ui->in;
    if (ui->open_id) {
        Rect L = ui->open_list;
        const int lh = 20;
        int rows = (L.h - 4) / lh;
        if (rect_in(L, ui->mx, ui->my) && in->wheel) {
            ui->open_scroll -= in->wheel;
            in->wheel = 0;
        }
        if (ui->open_scroll > ui->open_n - rows) ui->open_scroll = ui->open_n - rows;
        if (ui->open_scroll < 0) ui->open_scroll = 0;
        draw_fill_rect(fb, L.x + 3, L.y + 3, L.w, L.h, 0x05080B);
        draw_fill_rect(fb, L.x, L.y, L.w, L.h, 0x202833);
        draw_rect(fb, L.x, L.y, L.w, L.h, COL_ACCENT);
        for (int i = 0; i < rows && i + ui->open_scroll < ui->open_n; i++) {
            int k = i + ui->open_scroll;
            Rect it = rect(L.x + 2, L.y + 2 + i * lh, L.w - 4, lh);
            int hov = rect_in(it, ui->mx, ui->my);
            if (hov) draw_fill_rect(fb, it.x, it.y, it.w, it.h, 0x2B5D8A);
            else if (k == ui->open_sel) draw_fill_rect(fb, it.x, it.y, it.w, it.h, 0x27313D);
            text_draw(fb, it.x + 8, it.y + 2, ui->open_opts[k], COL_TEXT, FONT_NORMAL);
            if (hov && in->mpressed[0]) {
                ui->result_id = ui->open_id;
                ui->result_val = k;
                ui->has_result = 1;
                ui->open_id = 0;
            }
        }
        if (ui->open_id && (in->mpressed[0] || in->mpressed[1]) && !rect_in(L, ui->mx, ui->my)) ui->open_id = 0;
        if (ui->open_id && input_key(in, PLAT_KEY_ESC)) ui->open_id = 0;
    }
    /* tooltip */
    if (ui->tip_cand && ui->tip_cand == ui->tip_id && ui->t - ui->tip_t0 > 0.6 && !ui->active && !ui->open_id &&
        ui->tip[0]) {
        int w = 320;
        int lines = text_wrapped_lines(w - 16, ui->tip, FONT_SMALL);
        int h = lines * text_height(FONT_SMALL) + 12;
        int x = ui->tip_x + 16, y = ui->tip_y + 18;
        if (x + w > fb->w - 4) x = fb->w - 4 - w;
        if (y + h > fb->h - 4) y = ui->tip_y - h - 8;
        draw_fill_rect(fb, x + 2, y + 2, w, h, 0x05080B);
        draw_fill_rect(fb, x, y, w, h, 0x2A3340);
        draw_rect(fb, x, y, w, h, 0x4A5868);
        text_draw_wrapped(fb, x + 8, y + 6, w - 16, ui->tip, COL_TEXT, FONT_SMALL, 0);
    }
    if (!ui->tip_cand) ui->tip_id = 0;
}

/* ---- form layout ---- */
void form_begin(Form *f, UI *ui, Rect area, int *scroll, int label_w) {
    memset(f, 0, sizeof *f);
    f->ui = ui;
    f->area = area;
    f->scroll = scroll;
    f->label_w = label_w;
    f->row_h = 22;
    f->gap = 4;
    f->x = area.x + 8;
    f->w = area.w - 20;
    f->y0 = area.y + 6;
    f->y = f->y0 - (scroll ? *scroll : 0);
    if (scroll && rect_in(area, ui->mx, ui->my) && ui->in->wheel && !ui->open_id &&
        (ui->modal.w == 0 || (ui->layer == 1 && rect_in(ui->modal, ui->mx, ui->my)))) {
        *scroll -= ui->in->wheel * 40;
        ui->in->wheel = 0;
    }
    fb_set_clip(ui->fb, area.x, area.y, area.x + area.w, area.y + area.h);
}

Rect form_row(Form *f, int h) {
    if (h <= 0) h = f->row_h;
    Rect r = rect(f->x, f->y, f->w, h);
    f->y += h + f->gap;
    return r;
}

void form_heading(Form *f, const char *title) {
    f->y += 4;
    Rect r = form_row(f, 20);
    text_draw(f->ui->fb, r.x, r.y + 2, title, COL_ACCENT, FONT_NORMAL);
    draw_fill_rect(f->ui->fb, r.x, r.y + r.h - 1, r.w, 1, COL_BORDER);
}

void form_text(Form *f, const char *txt, uint32_t col) {
    int lines = text_wrapped_lines(f->w, txt, FONT_SMALL);
    Rect r = form_row(f, lines * text_height(FONT_SMALL));
    text_draw_wrapped(f->ui->fb, r.x, r.y, r.w, txt, col, FONT_SMALL, 0);
}

void form_end(Form *f) {
    UI *ui = f->ui;
    int content = f->y - (f->y0 - (f->scroll ? *f->scroll : 0)) + 8;
    f->content_h = content;
    if (f->scroll) {
        int maxs = content - f->area.h;
        if (maxs < 0) maxs = 0;
        if (*f->scroll > maxs) *f->scroll = maxs;
        if (*f->scroll < 0) *f->scroll = 0;
        if (maxs > 0) {
            int bh = f->area.h * f->area.h / content;
            if (bh < 24) bh = 24;
            int by = f->area.y + (f->area.h - bh) * *f->scroll / maxs;
            draw_round_rect(ui->fb, f->area.x + f->area.w - 6, by, 4, bh, 2, 0x4A5868, 255);
        }
    }
    fb_reset_clip(ui->fb);
}
