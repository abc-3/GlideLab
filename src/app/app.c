/*
 * app.c - application shell: main frame, top bar, dialogs, undo, analysis
 * worker thread, file handling.
 */
#include "app.h"
#include "../engine/presets.h"
#include "../engine/materials.h"
#include "../engine/export.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <dirent.h>
#include <sys/stat.h>
#include <unistd.h>

/* ------------------------------------------------------------ toast */
void app_toast(App *a, uint32_t col, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(a->toast, sizeof a->toast, fmt, ap);
    va_end(ap);
    a->toast_t = a->now;
    a->toast_col = col;
}

/* ------------------------------------------------------------ worker */
static void *worker_main(void *arg) {
    App *a = arg;
    AnalysisWorker *w = &a->worker;
    Design *d = malloc(sizeof(Design));
    Analysis *res = malloc(sizeof(Analysis));
    if (!d || !res) return NULL;
    for (;;) {
        pthread_mutex_lock(&w->mu);
        while (!w->have_req && !w->quit) pthread_cond_wait(&w->cv, &w->mu);
        if (w->quit) {
            pthread_mutex_unlock(&w->mu);
            break;
        }
        *d = w->req_design;
        char grp[NAME_LEN];
        snprintf(grp, sizeof grp, "%s", w->req_group);
        int all = w->req_all;
        EnvSpec env = w->req_env;
        LaunchSpec ls = w->req_launch;
        unsigned seq = w->req_seq;
        w->have_req = 0;
        pthread_mutex_unlock(&w->mu);

        analyze_design(res, d, all ? NULL : grp, &env, &ls);

        pthread_mutex_lock(&w->mu);
        if (seq == w->req_seq) { /* still the latest request */
            w->result = *res;
            w->result_ready = 1;
            w->done_seq = seq;
        }
        pthread_mutex_unlock(&w->mu);
    }
    free(d);
    free(res);
    return NULL;
}

static void worker_start(App *a) {
    AnalysisWorker *w = &a->worker;
    pthread_mutex_init(&w->mu, NULL);
    pthread_cond_init(&w->cv, NULL);
    w->quit = 0;
    if (!plat_is_headless()) {
        if (pthread_create(&w->thread, NULL, worker_main, a) == 0) w->running = 1;
    }
}

static void worker_stop(App *a) {
    AnalysisWorker *w = &a->worker;
    if (!w->running) return;
    pthread_mutex_lock(&w->mu);
    w->quit = 1;
    pthread_cond_signal(&w->cv);
    pthread_mutex_unlock(&w->mu);
    pthread_join(w->thread, NULL);
    w->running = 0;
}

const char *app_group_name(App *a) {
    if (a->an_group <= 0 || a->an_group > a->ngroups) return NULL;
    return a->groups[a->an_group - 1];
}

void app_request_analysis(App *a) {
    a->an_pending = 1;
    a->an_request_t = a->now;
}

static LaunchSpec analysis_launch(App *a) {
    LaunchSpec ls = a->launch;
    return ls;
}

static void dispatch_analysis(App *a) {
    AnalysisWorker *w = &a->worker;
    const char *g = app_group_name(a);
    if (!w->running) { /* synchronous (headless / no threads) */
        LaunchSpec ls = analysis_launch(a);
        analyze_design(&a->an, &a->design, g, &a->env, &ls);
        a->an_valid = 1;
        a->an_pending = 0;
        return;
    }
    pthread_mutex_lock(&w->mu);
    w->req_design = a->design;
    snprintf(w->req_group, sizeof w->req_group, "%s", g ? g : "");
    w->req_all = g == NULL;
    w->req_env = a->env;
    w->req_launch = analysis_launch(a);
    w->req_seq = ++a->an_seq_req;
    w->have_req = 1;
    pthread_cond_signal(&w->cv);
    pthread_mutex_unlock(&w->mu);
    a->an_pending = 0;
}

static void poll_analysis(App *a) {
    AnalysisWorker *w = &a->worker;
    if (a->an_pending && a->now - a->an_request_t > 0.12) dispatch_analysis(a);
    if (!w->running) return;
    pthread_mutex_lock(&w->mu);
    if (w->result_ready) {
        a->an = w->result;
        a->an_valid = 1;
        w->result_ready = 0;
    }
    pthread_mutex_unlock(&w->mu);
}

static int analysis_busy(App *a) {
    if (a->an_pending) return 1;
    if (!a->worker.running) return 0;
    return a->worker.done_seq != a->an_seq_req;
}

/* ------------------------------------------------------------ design mgmt */
void app_refresh_groups(App *a) {
    a->ngroups = design_group_list(&a->design, a->groups, MAX_GROUPS);
    if (a->an_group > a->ngroups) a->an_group = 0;
    if (a->fly_group > a->ngroups) a->fly_group = 0;
}

void app_design_changed(App *a) {
    a->geom_dirty = 1;
    a->dirty = 1;
    app_refresh_groups(a);
    app_request_analysis(a);
}

static void undo_push(App *a) {
    if (a->undo_pos < a->undo_n - 1) a->undo_n = a->undo_pos + 1; /* drop redo tail */
    if (a->undo_n >= UNDO_MAX) {
        memmove(&a->undo[0], &a->undo[1], sizeof(Design) * (UNDO_MAX - 1));
        a->undo_n--;
    }
    a->undo[a->undo_n++] = a->design;
    a->undo_pos = a->undo_n - 1;
}

static void undo_track(App *a) {
    /* snapshot whenever the design differs from the current undo state and the user is not mid-drag */
    if (a->in.mdown[0] || a->ui.edit_id) return;
    if (a->undo_n == 0 || memcmp(&a->undo[a->undo_pos], &a->design, sizeof(Design)) != 0) {
        if (a->undo_n > 0) app_design_changed(a);
        undo_push(a);
    }
}

static void undo_step(App *a, int dir) {
    int np = a->undo_pos + dir;
    if (np < 0 || np >= a->undo_n) {
        app_toast(a, COL_DIM, dir < 0 ? "Nothing to undo" : "Nothing to redo");
        return;
    }
    a->undo_pos = np;
    a->design = a->undo[np];
    if (a->sel_part >= a->design.nparts) a->sel_part = a->design.nparts - 1;
    if (a->sel_joint >= a->design.njoints) a->sel_joint = -1;
    app_design_changed(a);
    app_toast(a, COL_DIM, dir < 0 ? "Undo" : "Redo");
}

void app_set_design(App *a, const Design *d, const char *path) {
    a->design = *d;
    snprintf(a->path, sizeof a->path, "%s", path ? path : "");
    a->undo_n = 0;
    a->undo_pos = 0;
    undo_push(a);
    a->sel_part = a->design.nparts > 0 ? 0 : -1;
    a->sel_joint = -1;
    a->an_group = 0;
    app_refresh_groups(a);
    app_design_changed(a);
    a->dirty = 0;
    workshop_reset_camera(a);
    app_stop_flight(a);
    /* a carrier design starts on the release challenge, anything else on free flight */
    int has_mag = 0;
    for (int j = 0; j < a->design.njoints; j++)
        if (a->design.joints[j].style == JS_MAGNET) has_mag = 1;
    a->challenge = has_mag ? CH_RELEASE : CH_FREE;
    /* sensible launch defaults for this design */
    Assembly *tmp = calloc(1, sizeof(Assembly));
    if (tmp) {
        assembly_build(tmp, &a->design, NULL);
        double W = tmp->total_mass * G0;
        double V = 0, al = 0, ga = 0;
        int trimmed = analyze_trim(&a->design, NULL, &a->env, &V, &al, &ga);
        if (has_mag) {
            launch_default(&a->launch, LAUNCH_HIGHSTART); /* carriers need height for a mid-air release */
        } else {
            launch_default(&a->launch, LAUNCH_HAND);
            if (trimmed) {
                a->launch.speed = round(V * 1.15 * 4) / 4;
                a->launch.angle = 0;
            }
        }
        a->launch.hs_pull = fmax(0.1, round(4.5 * W * 10) / 10);
        free(tmp);
    }
    char title[160];
    snprintf(title, sizeof title, "GlideLab - %s", a->design.name);
    plat_set_title(title);
}

int app_save(App *a, const char *path) {
    if (!path || !path[0]) return 0;
    if (design_save(&a->design, path)) {
        snprintf(a->path, sizeof a->path, "%s", path);
        a->dirty = 0;
        app_toast(a, COL_GOOD, "Saved %s", path);
        return 1;
    }
    app_toast(a, COL_BAD, "Could not save %s", path);
    return 0;
}

static void list_files(App *a) {
    a->nfiles = 0;
    const char *dirs[2] = {a->designs_dir, "."};
    for (int k = 0; k < 2; k++) {
        DIR *d = opendir(dirs[k]);
        if (!d) continue;
        struct dirent *e;
        while ((e = readdir(d)) && a->nfiles < MAX_FILES) {
            size_t n = strlen(e->d_name);
            if (n > 7 && !strcmp(e->d_name + n - 7, ".glider")) {
                char p[256];
                snprintf(p, sizeof p, "%s/%s", dirs[k], e->d_name);
                int dup = 0;
                for (int i = 0; i < a->nfiles; i++)
                    if (!strcmp(a->files[i], p)) dup = 1;
                if (!dup) snprintf(a->files[a->nfiles++], 256, "%s", p);
            }
        }
        closedir(d);
        if (!strcmp(dirs[k], ".")) break;
    }
    /* sort */
    for (int i = 0; i < a->nfiles; i++)
        for (int j = i + 1; j < a->nfiles; j++)
            if (strcmp(a->files[i], a->files[j]) > 0) {
                char t[256];
                memcpy(t, a->files[i], 256);
                memcpy(a->files[i], a->files[j], 256);
                memcpy(a->files[j], t, 256);
            }
}

static int load_path(App *a, const char *path) {
    Design *d = malloc(sizeof(Design));
    char err[256];
    if (!d) return 0;
    int ok = design_load(d, path, err, sizeof err);
    if (ok) {
        app_set_design(a, d, path);
        app_toast(a, COL_GOOD, "Opened %s", path);
    } else {
        app_toast(a, COL_BAD, "Open failed: %s", err);
    }
    free(d);
    return ok;
}

/* ------------------------------------------------------------ flight lifecycle */
void app_stop_flight(App *a) {
    if (a->world) {
        world_free(a->world);
        free(a->world);
        a->world = NULL;
    }
    free(a->fas);
    a->fas = NULL;
    mesh_free(&a->fmesh);
    a->flight_active = 0;
    a->replay = 0;
    for (int i = 0; i < MAX_BODIES; i++) a->trail_n[i] = 0;
}

void app_start_flight(App *a) {
    app_stop_flight(a);
    a->flight_design = a->design;
    const char *g = (a->fly_group > 0 && a->fly_group <= a->ngroups) ? a->groups[a->fly_group - 1] : NULL;
    a->fas = calloc(1, sizeof(Assembly));
    a->world = calloc(1, sizeof(World));
    if (!a->fas || !a->world) return;
    assembly_build(a->fas, &a->flight_design, g);
    if (a->fas->nparts == 0) {
        app_toast(a, COL_BAD, "Nothing to fly");
        app_stop_flight(a);
        return;
    }
    mesh_init(&a->fmesh);
    mesh_build(&a->fmesh, &a->flight_design, a->fas);
    double V = 0, al = 0, ga = 0;
    if (a->launch.kind == LAUNCH_DROP) analyze_trim(&a->flight_design, g, &a->env, &V, &al, &ga);
    a->env.venue = (Venue)a->venue;
    world_init(a->world, a->fas, &a->env, &a->launch, V, al);
    a->world->max_time = 300;
    a->flight_active = 1;
    a->flight_paused = 0;
    a->sim_accum = 0;
    a->nevents_seen = 0;
    a->rec_saved = 0;
    a->show_result = 0;
    a->replay = 0;
    a->follow = a->world->launch_body;
    for (int i = 0; i < MAX_BODIES; i++) {
        if (!a->trail[i]) a->trail[i] = malloc(sizeof(F3) * TRAIL_MAX);
        a->trail_n[i] = 0;
    }
    a->observer_pos = v3(-4, -6, 1.7);
}

/* ------------------------------------------------------------ top bar */
static const char *k_modes[] = {"Workshop", "Flight test", "Flight log", "Build plans"};

static void top_bar(App *a) {
    UI *ui = &a->ui;
    Framebuffer *fb = &a->fb;
    draw_fill_rect(fb, 0, 0, fb->w, 38, 0x11161C);
    draw_fill_rect(fb, 0, 37, fb->w, 1, COL_BORDER);
    /* logo: a little glider */
    draw_fill_tri2d(fb, 14, 22, 34, 14, 30, 22, COL_ACCENT, 255);
    draw_fill_tri2d(fb, 10, 20, 40, 20, 24, 26, 0x9FD0FF, 255);
    text_draw(fb, 46, 10, "GlideLab", COL_TEXT, FONT_LARGE);
    int mode = a->mode;
    if (ui_tabs(ui, rect(170, 4, 480, 33), k_modes, MODE_COUNT, &mode)) {
        a->mode = (AppMode)mode;
        if (a->mode == MODE_LOG) a->nlog = flightlog_load(a->log_path, a->log, LOG_MAX);
    }
    int x = fb->w - 8;
    x -= 70;
    if (ui_button(ui, rect(x, 7, 64, 24), "Help", BTN_FLAT)) a->modal = MODAL_HELP;
    x -= 70;
    if (ui_button(ui, rect(x, 7, 64, 24), "Redo", BTN_FLAT)) undo_step(a, +1);
    x -= 70;
    if (ui_button(ui, rect(x, 7, 64, 24), "Undo", BTN_FLAT)) undo_step(a, -1);
    x -= 80;
    if (ui_button(ui, rect(x, 7, 74, 24), "Save as", BTN_FLAT)) {
        a->modal = MODAL_SAVEAS;
        if (a->path[0]) snprintf(a->modal_path, sizeof a->modal_path, "%s", a->path);
        else {
            char slug[96];
            export_slug(a->design.name, slug, sizeof slug);
            snprintf(a->modal_path, sizeof a->modal_path, "%s/%s.glider", a->designs_dir, slug);
        }
    }
    x -= 64;
    if (ui_button(ui, rect(x, 7, 58, 24), "Save", BTN_FLAT)) {
        if (a->path[0]) app_save(a, a->path);
        else a->modal = MODAL_SAVEAS;
    }
    x -= 64;
    if (ui_button(ui, rect(x, 7, 58, 24), "Open", BTN_FLAT)) {
        list_files(a);
        a->modal = MODAL_OPEN;
        a->scroll_modal = 0;
    }
    x -= 64;
    if (ui_button(ui, rect(x, 7, 58, 24), "New", BTN_FLAT)) {
        a->modal = MODAL_NEW;
        a->scroll_modal = 0;
    }
    /* design name & status */
    char st[200];
    snprintf(st, sizeof st, "%s%s", a->design.name, a->dirty ? " *" : "");
    int tw = text_width(st, FONT_NORMAL);
    int sx = x - 16 - tw;
    if (sx > 660) text_draw(fb, sx, 12, st, a->dirty ? COL_WARN : COL_DIM, FONT_NORMAL);
}

/* ------------------------------------------------------------ modals */
static Framebuffer g_thumbs[PRESET_COUNT];
static int g_thumbs_ok;

static void make_thumbs(void) {
    if (g_thumbs_ok) return;
    Design *d = malloc(sizeof(Design));
    if (!d) return;
    for (int i = 0; i < PRESET_COUNT; i++) {
        preset_build((PresetId)i, d);
        if (!fb_init(&g_thumbs[i], 216, 120)) continue;
        scene_render_design(&g_thumbs[i], d, (float)(35 * M_PI / 180), (float)(24 * M_PI / 180));
        /* hide the caption drawn by the preview renderer */
        draw_fill_rect(&g_thumbs[i], 0, 0, 216, 52, 0x2F3845);
        draw_vgradient(&g_thumbs[i], 0, 0, 216, 52, 0x3A4452, 0x333D4A);
    }
    free(d);
    g_thumbs_ok = 1;
}

static void blit(Framebuffer *dst, const Framebuffer *src, int x, int y) {
    for (int j = 0; j < src->h; j++) {
        int yy = y + j;
        if (yy < dst->cy0 || yy >= dst->cy1) continue;
        for (int i = 0; i < src->w; i++) {
            int xx = x + i;
            if (xx < dst->cx0 || xx >= dst->cx1) continue;
            dst->px[yy * dst->w + xx] = src->px[j * src->w + i];
        }
    }
}

static Rect modal_rect(App *a, int w, int h) {
    return rect((a->fb.w - w) / 2, (a->fb.h - h) / 2, w, h);
}

static void modal_frame(App *a) {
    if (a->modal == MODAL_NONE) {
        a->ui.modal.w = 0;
        return;
    }
    Framebuffer *fb = &a->fb;
    UI *ui = &a->ui;
    draw_blend_rect(fb, 0, 0, fb->w, fb->h, 0x000000, 150);
    Rect r;
    switch (a->modal) {
    case MODAL_NEW: r = modal_rect(a, 980, 560); break;
    case MODAL_HELP: r = modal_rect(a, 820, 600); break;
    case MODAL_OPEN:
    case MODAL_IMPORT: r = modal_rect(a, 640, 480); break;
    default: r = modal_rect(a, 560, 200); break;
    }
    ui->modal = r;
    ui->layer = 1;
    const char *titles[] = {"", "New design - start from a preset", "Open design", "Save design as", "GlideLab help",
                            "Import a glider into this design", "Scale a glider (sizes)"};
    ui_panel(ui, r, titles[a->modal]);
    if (ui_button(ui, rect(r.x + r.w - 30, r.y + 3, 24, 20), "x", BTN_FLAT) || input_key(&a->in, PLAT_KEY_ESC)) {
        a->modal = MODAL_NONE;
        ui->modal.w = 0;
        return;
    }
    if (a->modal == MODAL_NEW) {
        make_thumbs();
        int cw = 228, ch = 160, cols = 4;
        for (int i = 0; i <= PRESET_COUNT; i++) {
            int cx = r.x + 14 + (i % cols) * (cw + 10), cy = r.y + 36 + (i / cols) * (ch + 12);
            Rect card = rect(cx, cy, cw, ch);
            int hover = ui_mouse_ok(ui, card);
            draw_round_rect(fb, cx, cy, cw, ch, 6, hover ? 0x2E3A48 : COL_PANEL2, 255);
            if (i < PRESET_COUNT) {
                if (g_thumbs_ok) blit(fb, &g_thumbs[i], cx + 6, cy + 6);
                text_draw_wrapped(fb, cx + 8, cy + 128, cw - 16, preset_name((PresetId)i), COL_TEXT, FONT_SMALL, 2);
            } else {
                draw_rect(fb, cx + 6, cy + 6, 216, 120, COL_BORDER);
                text_draw_center(fb, cx + cw / 2, cy + 58, "+ Blank design", COL_DIM, FONT_LARGE);
                text_draw(fb, cx + 8, cy + 132, "Start from scratch", COL_TEXT, FONT_SMALL);
            }
            if (ui_button_id(ui, ui_hash("newcard", NULL, i), card, "", BTN_FLAT) ||
                (hover && a->in.mpressed[0] && 0)) {
                Design *d = malloc(sizeof(Design));
                if (d) {
                    if (i < PRESET_COUNT) preset_build((PresetId)i, d);
                    else {
                        design_init(d, "My glider");
                        Part f = part_default_body(BK_PROFILE);
                        design_add_part(d, &f);
                        d->hook_part = 0;
                        d->hook[0] = 80;
                    }
                    app_set_design(a, d, NULL);
                    a->dirty = 1;
                    free(d);
                }
                a->modal = MODAL_NONE;
                ui->modal.w = 0;
                a->mode = MODE_WORKSHOP;
                return;
            }
            /* redraw card content over the flat button */
            if (i < PRESET_COUNT) {
                if (g_thumbs_ok) blit(fb, &g_thumbs[i], cx + 6, cy + 6);
                text_draw_wrapped(fb, cx + 8, cy + 130, cw - 16, preset_name((PresetId)i), COL_TEXT, FONT_SMALL, 2);
            } else {
                text_draw_center(fb, cx + cw / 2, cy + 58, "+ Blank design", COL_DIM, FONT_LARGE);
                text_draw(fb, cx + 8, cy + 132, "Start from scratch", COL_TEXT, FONT_SMALL);
            }
        }
    } else if (a->modal == MODAL_OPEN || a->modal == MODAL_IMPORT) {
        Rect list = rect(r.x + 10, r.y + 32, r.w - 20, r.h - (a->modal == MODAL_IMPORT ? 150 : 110));
        draw_fill_rect(fb, list.x, list.y, list.w, list.h, 0x141A21);
        Form f;
        form_begin(&f, ui, list, &a->scroll_modal, 0);
        for (int i = 0; i < a->nfiles; i++) {
            Rect row = form_row(&f, 22);
            int sel = !strcmp(a->modal_path, a->files[i]);
            if (ui_button_id(ui, ui_hash(a->files[i], NULL, i), row, "", sel ? BTN_ON : BTN_FLAT))
                snprintf(a->modal_path, sizeof a->modal_path, "%s", a->files[i]);
            text_draw(fb, row.x + 8, row.y + 3, a->files[i], COL_TEXT, FONT_NORMAL);
        }
        if (!a->nfiles) form_text(&f, "No .glider files found in the designs folder.", COL_DIM);
        form_end(&f);
        int y = list.y + list.h + 10;
        ui_text(ui, rect(r.x + 10, y, r.w - 20, 24), 60, "Path", a->modal_path, sizeof a->modal_path);
        y += 32;
        if (a->modal == MODAL_IMPORT) {
            ui_text(ui, rect(r.x + 10, y, 300, 24), 60, "Group", a->import_group, sizeof a->import_group);
            text_draw(fb, r.x + 320, y + 4, "Parts are added as a new glider group", COL_DIM, FONT_SMALL);
            y += 32;
        }
        if (ui_button(ui, rect(r.x + r.w - 130, y, 120, 28), a->modal == MODAL_OPEN ? "Open" : "Import", BTN_PRIMARY) ||
            (input_key(&a->in, PLAT_KEY_ENTER) && !ui->edit_id)) {
            if (a->modal == MODAL_OPEN) {
                if (load_path(a, a->modal_path)) a->modal = MODAL_NONE;
            } else {
                Design *src = malloc(sizeof(Design));
                char err[256];
                if (src && design_load(src, a->modal_path, err, sizeof err)) {
                    if (design_merge(&a->design, src, a->import_group[0] ? a->import_group : src->name, 0, 0, 120)) {
                        app_toast(a, COL_GOOD, "Imported %d parts as '%s' - position it and add a joint",
                                  src->nparts, a->import_group);
                        a->modal = MODAL_NONE;
                    } else app_toast(a, COL_BAD, "Too many parts to import");
                } else app_toast(a, COL_BAD, "Import failed: %s", err);
                free(src);
            }
            ui->modal.w = 0;
        }
    } else if (a->modal == MODAL_SAVEAS) {
        int y = r.y + 44;
        ui_text(ui, rect(r.x + 10, y, r.w - 20, 24), 60, "Path", a->modal_path, sizeof a->modal_path);
        y += 34;
        ui_text(ui, rect(r.x + 10, y, r.w - 20, 24), 60, "Name", a->design.name, sizeof a->design.name);
        y += 40;
        if (ui_button(ui, rect(r.x + r.w - 130, y, 120, 28), "Save", BTN_PRIMARY)) {
            if (app_save(a, a->modal_path)) a->modal = MODAL_NONE;
            ui->modal.w = 0;
        }
    } else if (a->modal == MODAL_SCALE) {
        int y = r.y + 36;
        const char *g = app_group_name(a);
        text_drawf(fb, r.x + 12, y, COL_TEXT, FONT_NORMAL, "Scale %s (sheet thicknesses stay at stock sizes)",
                   g ? g : "the whole design");
        y += 26;
        static const double fac[] = {0.5, 0.67, 0.8, 1.25, 1.5, 2.0};
        static const char *lab[] = {"Mini x0.5", "x0.67", "x0.8", "x1.25", "Large x1.5", "x2"};
        for (int i = 0; i < 6; i++) {
            if (ui_button(ui, rect(r.x + 12 + i * 88, y, 82, 28), lab[i], BTN_NORMAL)) {
                design_scale(&a->design, fac[i], g);
                a->modal = MODAL_NONE;
                ui->modal.w = 0;
                app_toast(a, COL_GOOD, "Scaled by %.2f - re-check balance and weights", fac[i]);
                workshop_reset_camera(a);
                return;
            }
        }
        y += 40;
        text_draw_wrapped(fb, r.x + 12, y, r.w - 24,
                          "Conversation guideline: mini 6-8 in span for indoor, standard 12-16 in, large 20-24 in for "
                          "outdoors. Larger models are more forgiving but need more room.",
                          COL_DIM, FONT_SMALL, 3);
    } else if (a->modal == MODAL_HELP) {
        static const char *help =
            "GlideLab turns a glider design into real, buildable parts and simulates how it will fly.\n\n"
            "WORKFLOW  1) Workshop: pick parts, materials, sheet stock, glue and joints. The analysis panel shows "
            "weight, balance point, trim speed, glide ratio, stability modes and the strength of every joint. "
            "2) Flight test: launch by hand, catapult or high-start in a field, gym or on a hill and watch what "
            "happens - joints can break, magnets release, gliders can collide. 3) Build plans: export 1:1 templates, a "
            "build sheet and STL files. 4) Build it, weigh each part and type the real weights back in (Measured "
            "mass) so the simulator matches your model.\n\n"
            "WORKSHOP  Left drag: orbit.  Right/middle drag: pan.  Wheel: zoom.  Click a part to select it.  "
            "1-4: 3D / top / side / front views.  X: x-ray.  Arrows: nudge the selected part (Shift = 10 mm, "
            "PgUp/PgDn = up/down).  Del: delete part.  Ctrl+Z / Ctrl+Y: undo / redo.  Ctrl+S: save.\n\n"
            "NUMBERS  Drag a value left/right to change it (Shift = fine), click to type, or use - / +.  "
            "Ctrl+wheel also adjusts.\n\n"
            "FLIGHT  Space: launch / pause.  Backspace: reset.  R: radio release (manual release mechanism).  "
            "C: cycle camera views (chase, observer, orbit, map).  Flight test > View lets you follow either main "
            "glider or frame both together.  Tab cycles the telemetry glider.  [ and ]: slow motion / fast forward.  "
            "Drag in the view to look around.\n\n"
            "F1 help,  F2 workshop,  F3 flight,  F4 log,  F5 plans.";
        text_draw_wrapped(fb, r.x + 16, r.y + 38, r.w - 32, help, COL_TEXT, FONT_NORMAL, 0);
    }
}

/* ------------------------------------------------------------ global keys */
static void global_keys(App *a) {
    Input *in = &a->in;
    if (a->ui.keys_captured) return;
    if (in->ctrl) {
        if (input_key(in, 'z')) undo_step(a, -1);
        if (input_key(in, 'y')) undo_step(a, +1);
        if (input_key(in, 's')) {
            if (a->path[0]) app_save(a, a->path);
            else a->modal = MODAL_SAVEAS;
        }
        if (input_key(in, 'o')) {
            list_files(a);
            a->modal = MODAL_OPEN;
        }
        if (input_key(in, 'n')) a->modal = MODAL_NEW;
    }
    if (input_key(in, PLAT_KEY_F1)) a->modal = a->modal == MODAL_HELP ? MODAL_NONE : MODAL_HELP;
    if (a->modal) return;
    if (input_key(in, PLAT_KEY_F2)) a->mode = MODE_WORKSHOP;
    if (input_key(in, PLAT_KEY_F3)) a->mode = MODE_FLIGHT;
    if (input_key(in, PLAT_KEY_F4)) {
        a->mode = MODE_LOG;
        a->nlog = flightlog_load(a->log_path, a->log, LOG_MAX);
    }
    if (input_key(in, PLAT_KEY_F5)) a->mode = MODE_PLANS;
}

/* ------------------------------------------------------------ public */
void app_open_modal(App *a, ModalKind m);
void app_open_modal(App *a, ModalKind m) {
    if (m == MODAL_OPEN || m == MODAL_IMPORT) {
        list_files(a);
        a->scroll_modal = 0;
        if (m == MODAL_IMPORT && !a->import_group[0]) snprintf(a->import_group, sizeof a->import_group, "Glider 2");
    }
    a->modal = m;
}

int app_init(App *a, int argc, char **argv);
int app_init(App *a, int argc, char **argv) {
    memset(a, 0, sizeof *a);
    materials_init();
    snprintf(a->data_dir, sizeof a->data_dir, "data");
    snprintf(a->designs_dir, sizeof a->designs_dir, "designs");
    snprintf(a->log_path, sizeof a->log_path, "flightlog.txt");
    char mp[600];
    snprintf(mp, sizeof mp, "%s/materials.txt", a->data_dir);
    materials_load_file(mp);
    int W = 1440, H = 900;
    const char *open_path = NULL;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--size") && i + 2 < argc) {
            W = atoi(argv[i + 1]);
            H = atoi(argv[i + 2]);
            i += 2;
        } else if (argv[i][0] != '-') open_path = argv[i];
    }
    if (!plat_init("GlideLab", W, H)) return 0;
    if (!fb_init(&a->fb, W, H)) return 0;
#ifdef GLIDERLAB_RAYLIB
    a->fb.accelerated = 1;
#endif
    a->undo = calloc(UNDO_MAX, sizeof(Design));
    a->as = calloc(1, sizeof(Assembly));
    mesh_init(&a->mesh);
    env_default(&a->env);
    launch_default(&a->launch, LAUNCH_HIGHSTART);
    a->launch_kind = LAUNCH_HIGHSTART;
    a->time_scale = 1.0;
    a->challenge = CH_RELEASE;
    a->target_x = 40;
    a->target_y = 0;
    a->show_markers = 1;
    a->fcam = FCAM_CHASE;
    a->fcam_dist = 2.5f;
    a->fcam_pitch = 0.25f;
    a->fcam_yaw = 0;
    a->scale_factor = 1;
    snprintf(a->plans_dir, sizeof a->plans_dir, "plans");
    worker_start(a);
    a->now = plat_time();
    int loaded = 0;
    if (open_path) loaded = load_path(a, open_path);
    if (!loaded) {
        Design *d = malloc(sizeof(Design));
        if (d) {
            preset_build(PRESET_STACK_TRIGGER, d);
            app_set_design(a, d, NULL);
            free(d);
        }
        app_toast(a, COL_ACCENT, "Welcome! This is the 747 + orbiter stack from the NASA glider conversation. Press F3 to fly it, F1 for help.");
    }
    a->running = 1;
    return 1;
}

void app_shutdown(App *a);
void app_shutdown(App *a) {
    worker_stop(a);
    app_stop_flight(a);
    for (int i = 0; i < MAX_BODIES; i++) free(a->trail[i]);
    mesh_free(&a->mesh);
    free(a->as);
    free(a->undo);
    fb_free(&a->fb);
    plat_shutdown();
}

void app_frame(App *a);
void app_frame(App *a) {
    double t = plat_time();
    a->dt = t - a->now;
    if (a->dt > 0.1) a->dt = 0.1;
    if (a->dt < 0) a->dt = 0;
    a->now = t;
    a->fps_acc += a->dt;
    a->fps_frames++;
    if (a->fps_acc > 0.5) {
        a->fps = a->fps_frames / a->fps_acc;
        a->fps_acc = 0;
        a->fps_frames = 0;
    }
    plat_poll(&a->in);
    if (a->in.quit) {
        a->running = 0;
        return;
    }
    if (a->in.resized && a->in.w > 0 && a->in.h > 0 && (a->in.w != a->fb.w || a->in.h != a->fb.h)) {
        fb_free(&a->fb);
        fb_init(&a->fb, a->in.w, a->in.h);
#ifdef GLIDERLAB_RAYLIB
        a->fb.accelerated = 1;
#endif
    }
    poll_analysis(a);
    if (a->geom_dirty) {
        assembly_build(a->as, &a->design, NULL);
        mesh_build(&a->mesh, &a->design, a->as);
        a->geom_dirty = 0;
    }
    plat_begin_frame();
    ui_begin(&a->ui, &a->fb, &a->in, a->now);
    a->ui.modal = rect(0, 0, 0, 0);
    fb_clear(&a->fb, COL_BG);
    fb_clear_depth(&a->fb);
    /* when a modal is open, the rest of the UI must not react */
    if (a->modal) {
        Rect mr;
        switch (a->modal) {
        case MODAL_NEW: mr = modal_rect(a, 980, 560); break;
        case MODAL_HELP: mr = modal_rect(a, 820, 600); break;
        case MODAL_OPEN:
        case MODAL_IMPORT: mr = modal_rect(a, 640, 480); break;
        default: mr = modal_rect(a, 560, 200); break;
        }
        a->ui.modal = mr;
    }
    Rect area = rect(0, 38, a->fb.w, a->fb.h - 38 - 22);
    switch (a->mode) {
    case MODE_WORKSHOP: workshop_frame(a, area); break;
    case MODE_FLIGHT: flight_frame(a, area); break;
    case MODE_LOG: panels_log(a, area); break;
    case MODE_PLANS: panels_plans(a, area); break;
    default: break;
    }
    top_bar(a);
    /* status bar */
    Framebuffer *fb = &a->fb;
    draw_fill_rect(fb, 0, fb->h - 22, fb->w, 22, 0x11161C);
    draw_fill_rect(fb, 0, fb->h - 22, fb->w, 1, COL_BORDER);
    char st[256];
    snprintf(st, sizeof st, "%s   |   %d parts, %d joints   |   %.1f g total%s", a->path[0] ? a->path : "(unsaved design)",
             a->design.nparts, a->design.njoints, a->as->total_mass * 1e3, analysis_busy(a) ? "   |   analysing..." : "");
    text_draw(fb, 8, fb->h - 19, st, COL_DIM, FONT_SMALL);
    char fps[64];
    snprintf(fps, sizeof fps, "%.0f fps", a->fps);
    text_draw_right(fb, fb->w - 8, fb->h - 19, fps, COL_DIM, FONT_SMALL);
    modal_frame(a);
    a->ui.layer = 0;
    /* toast: shown in the status bar so it never covers the workspace */
    if (a->toast[0] && a->now - a->toast_t < 6.0) {
        int w = text_width(a->toast, FONT_NORMAL) + 24;
        int maxw = fb->w - 120;
        if (w > maxw) w = maxw;
        int x = 4, y = fb->h - 22;
        float fade = (float)(6.0 - (a->now - a->toast_t));
        int alpha = fade < 1 ? (int)(255 * fade) : 255;
        draw_blend_rect(fb, x, y + 1, w, 21, 0x0C1116, alpha);
        draw_blend_rect(fb, x, y + 4, 3, 15, a->toast_col, alpha);
        int ocx = fb->cx1;
        fb->cx1 = x + w - 4;
        text_draw(fb, x + 12, y + 3, a->toast, blend(0x0C1116, COL_TEXT, alpha), FONT_NORMAL);
        fb->cx1 = ocx;
    }
    ui_end(&a->ui);
    global_keys(a);
    undo_track(a);
    plat_present(&a->fb);
}
