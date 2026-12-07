/*
 * panels.c - analysis panel, flight log and build plans views, chart helpers.
 */
#include "app.h"
#include "../engine/geometry.h"
#include "../engine/materials.h"
#include "../engine/export.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

/* ------------------------------------------------------------ charts */
void chart_point(Rect r, double x0, double x1, double y0, double y1, double x, double y, float *px, float *py) {
    *px = (float)(r.x + (x - x0) / (x1 - x0) * r.w);
    *py = (float)(r.y + r.h - (y - y0) / (y1 - y0) * r.h);
}

static double nice_step(double range, int n) {
    double raw = range / n, mag = pow(10, floor(log10(raw))), f = raw / mag;
    double s = f < 1.5 ? 1 : (f < 3 ? 2 : (f < 7 ? 5 : 10));
    return s * mag;
}

void draw_chart_frame(Framebuffer *fb, Rect r, const char *title, const char *xl, const char *yl, double x0, double x1,
                      double y0, double y1) {
    draw_fill_rect(fb, r.x, r.y, r.w, r.h, 0x141A21);
    double sx = nice_step(x1 - x0, 6), sy = nice_step(y1 - y0, 4);
    char b[32];
    for (double x = ceil(x0 / sx) * sx; x <= x1 + 1e-9; x += sx) {
        float px, py;
        chart_point(r, x0, x1, y0, y1, x, y0, &px, &py);
        draw_fill_rect(fb, (int)px, r.y, 1, r.h, 0x222B35);
        snprintf(b, sizeof b, "%g", fabs(x) < 1e-9 ? 0.0 : x);
        text_draw_center(fb, (int)px, r.y + r.h + 2, b, COL_DIM, FONT_SMALL);
    }
    for (double y = ceil(y0 / sy) * sy; y <= y1 + 1e-9; y += sy) {
        float px, py;
        chart_point(r, x0, x1, y0, y1, x0, y, &px, &py);
        draw_fill_rect(fb, r.x, (int)py, r.w, 1, 0x222B35);
        snprintf(b, sizeof b, "%g", fabs(y) < 1e-9 ? 0.0 : y);
        text_draw_right(fb, r.x - 4, (int)py - 7, b, COL_DIM, FONT_SMALL);
    }
    draw_rect(fb, r.x, r.y, r.w, r.h, COL_BORDER);
    if (title) text_draw(fb, r.x + 4, r.y - 16, title, COL_TEXT, FONT_SMALL);
    if (xl) text_draw_right(fb, r.x + r.w, r.y + r.h + 14, xl, COL_DIM, FONT_SMALL);
    if (yl) text_draw(fb, r.x + 6, r.y + 3, yl, COL_DIM, FONT_SMALL);
}

static void chart_line(Framebuffer *fb, Rect r, double x0, double x1, double y0, double y1, const double *xs,
                       const double *ys, int n, uint32_t col) {
    int ocx0 = fb->cx0, ocy0 = fb->cy0, ocx1 = fb->cx1, ocy1 = fb->cy1;
    fb_set_clip(fb, r.x, r.y, r.x + r.w, r.y + r.h);
    for (int i = 0; i + 1 < n; i++) {
        float ax, ay, bx, by;
        chart_point(r, x0, x1, y0, y1, xs[i], ys[i], &ax, &ay);
        chart_point(r, x0, x1, y0, y1, xs[i + 1], ys[i + 1], &bx, &by);
        draw_thick_line(fb, ax, ay, bx, by, 2, col);
    }
    fb->cx0 = ocx0;
    fb->cy0 = ocy0;
    fb->cx1 = ocx1;
    fb->cy1 = ocy1;
}

/* ------------------------------------------------------------ analysis panel */
static const char *k_tabs[] = {"Summary", "Polar", "Stability", "Structure", "Release", "Checks", "Weights"};

static uint32_t ucol(double u) { return u >= 1 ? COL_BAD : (u > 0.6 ? COL_WARN : COL_GOOD); }

static void balance_bar(Framebuffer *fb, int x, int y, int w, const Analysis *an) {
    /* MAC from -20% to 80% */
    double lo = -10, hi = 80;
    draw_round_rect(fb, x, y, w, 12, 4, 0x2A323D, 255);
    int ty = y + 16;
    /* recommended zone: CG between NP-30% and NP-5% */
    double z0 = an->np_pct_mac - 30, z1 = an->np_pct_mac - 5;
    int zx0 = x + (int)((z0 - lo) / (hi - lo) * w), zx1 = x + (int)((z1 - lo) / (hi - lo) * w);
    if (zx0 < x) zx0 = x;
    if (zx1 > x + w) zx1 = x + w;
    if (zx1 > zx0) draw_round_rect(fb, zx0, y + 2, zx1 - zx0, 8, 3, 0x2E6E47, 255);
    int lx = x + (int)((0 - lo) / (hi - lo) * w), tx = x + (int)((100 - lo) / (hi - lo) * w);
    draw_fill_rect(fb, lx, y - 3, 2, 18, 0xAAB4BE);
    text_draw(fb, lx - 8, ty, "LE", COL_DIM, FONT_SMALL);
    if (tx <= x + w) draw_fill_rect(fb, tx, y - 3, 2, 18, 0xAAB4BE);
    int npx = x + (int)((an->np_pct_mac - lo) / (hi - lo) * w);
    int cgx = x + (int)((an->cg_pct_mac - lo) / (hi - lo) * w);
    if (npx >= x && npx <= x + w) {
        draw_fill_tri2d(fb, npx - 6, y + 14, npx + 6, y + 14, npx, y, COL_ACCENT, 255);
        text_draw(fb, npx - 6, ty, "NP", COL_ACCENT, FONT_SMALL);
    }
    if (cgx < x) cgx = x;
    if (cgx > x + w) cgx = x + w;
    draw_fill_circle(fb, (float)cgx, (float)(y + 6), 6, 0xFFFFFF, 255);
    draw_fill_circle(fb, (float)cgx, (float)(y + 6), 3, 0x111111, 255);
    text_draw(fb, cgx - 8, ty, "CG", COL_TEXT, FONT_SMALL);
}

static void tab_summary(App *a, Rect r) {
    Framebuffer *fb = &a->fb;
    const Analysis *an = &a->an;
    int x = r.x + 10, y = r.y + 8, col = (r.w - 20) / 3;
    FontSize fs = FONT_NORMAL;
    int lh = 19;
    text_draw(fb, x, y, "Weight & size", COL_ACCENT, fs);
    text_drawf(fb, x, y + lh, COL_TEXT, fs, "Mass  %.1f g", an->mass_g);
    text_drawf(fb, x, y + 2 * lh, COL_TEXT, fs, "Span  %.0f mm (%.1f in)", an->span_mm, an->span_mm / 25.4);
    text_drawf(fb, x, y + 3 * lh, COL_TEXT, fs, "Wing  %.2f dm²,  AR %.1f", an->Sref_dm2, an->AR);
    text_drawf(fb, x, y + 4 * lh, COL_TEXT, fs, "Loading  %.1f g/dm²", an->wing_loading);
    text_drawf(fb, x, y + 5 * lh, COL_TEXT, fs, "Re at trim  %.0f", an->Re_trim);
    x += col;
    text_draw(fb, x, y, "Trimmed glide", COL_ACCENT, fs);
    if (an->trimmed) {
        text_drawf(fb, x, y + lh, COL_TEXT, fs, "Speed  %.1f m/s (%.0f km/h)", an->V, an->V * 3.6);
        text_drawf(fb, x, y + 2 * lh, COL_TEXT, fs, "Glide ratio  %.1f : 1", an->LD);
        text_drawf(fb, x, y + 3 * lh, COL_TEXT, fs, "Sink  %.2f m/s,  glide %.1f°", an->sink, an->glide_deg);
        text_drawf(fb, x, y + 4 * lh, COL_TEXT, fs, "Angle of attack  %.1f°", an->alpha_deg);
        text_drawf(fb, x, y + 5 * lh, COL_TEXT, fs, "From 2 m: ~%.0f m,  %.1f s", 2 * an->LD, 2 / fmax(an->sink, 0.05));
    } else {
        text_draw_wrapped(fb, x, y + lh, col - 10, an->trim_msg, COL_BAD, FONT_NORMAL, 4);
    }
    x += col;
    text_draw(fb, x, y, "Balance", COL_ACCENT, fs);
    text_drawf(fb, x, y + lh, COL_TEXT, fs, "CG  %.0f mm from datum (%.0f%% MAC)", an->cg_x_mm, an->cg_pct_mac);
    text_drawf(fb, x, y + 2 * lh, COL_TEXT, fs, "Neutral point  %.0f mm", an->np_x_mm);
    uint32_t smc = an->static_margin < 0 ? COL_BAD : (an->static_margin < 4 || an->static_margin > 40 ? COL_WARN : COL_GOOD);
    text_drawf(fb, x, y + 3 * lh, smc, fs, "Static margin  %.0f%%", an->static_margin);
    if (fabs(an->ballast_g) > 0.2)
        text_drawf(fb, x, y + 4 * lh, COL_DIM, FONT_SMALL, "For %.0f%%: %+.1f g at x=%.0f mm", an->target_margin, an->ballast_g,
                   an->ballast_x_mm);
    balance_bar(fb, x, y + 5 * lh + 6, col - 30, an);
    UI *ui = &a->ui;
    /* balance & trim assistant */
    Rect tb = rect(x, y + 5 * lh + 34, 150, 24);
    if (ui_button(ui, tb, "Balance & trim", BTN_PRIMARY)) {
        Design *nd = malloc(sizeof(Design));
        if (nd) {
            TrimSuggestion ts;
            suggest_trim(&a->design, app_group_name(a), &a->env, 0, &ts, nd);
            if (ts.ballast_part >= 0 || ts.control_part >= 0) {
                a->design = *nd;
                app_design_changed(a);
            }
            app_toast(a, ts.ok ? COL_GOOD : COL_WARN, "%s", ts.msg);
            free(nd);
        }
    }
    ui_tip(ui, tb, "Adjusts the nose ballast to a healthy static margin and sets the stabiliser incidence (or the "
                   "elevons of a tailless glider) so it trims a little faster than its best glide - the same thing you "
                   "do on the field by adding clay and bending the elevator. Undo with Ctrl+Z.");
    /* advice ticker */
    int ay = y + 6 * lh + 32;
    if (ay < y + 5 * lh + 64) ay = y + 5 * lh + 64;
    for (int i = 0; i < an->nadvice && ay < r.y + r.h - 16; i++) {
        int n = text_draw_wrapped(fb, r.x + 24, ay, r.w - 40, an->advice[i], COL_WARN, FONT_SMALL, 2);
        draw_fill_circle(fb, (float)(r.x + 14), (float)(ay + 7), 3, COL_WARN, 255);
        ay += n * text_height(FONT_SMALL) + 2;
    }
}

static void tab_polar(App *a, Rect r) {
    Framebuffer *fb = &a->fb;
    const Analysis *an = &a->an;
    if (an->npolar < 2) {
        text_draw(fb, r.x + 10, r.y + 10, "No polar (cannot trim)", COL_DIM, FONT_NORMAL);
        return;
    }
    double vmax = 0, smax = 0;
    for (int i = 0; i < an->npolar; i++) {
        vmax = fmax(vmax, an->pol_V[i]);
        smax = fmax(smax, an->pol_sink[i]);
    }
    vmax = fmin(vmax, an->V * 2.8 + 1);
    smax = fmin(smax, an->sink * 3.5 + 0.3);
    Rect c1 = rect(r.x + 46, r.y + 22, r.w / 2 - 70, r.h - 50);
    draw_chart_frame(fb, c1, "Speed polar (sink vs airspeed)", "airspeed m/s", "sink m/s", 0, vmax, 0, smax);
    double xs[AN_POLAR], ys[AN_POLAR];
    for (int i = 0; i < an->npolar; i++) {
        xs[i] = an->pol_V[i];
        ys[i] = an->pol_sink[i];
    }
    chart_line(fb, c1, 0, vmax, 0, smax, xs, ys, an->npolar, COL_ACCENT);
    float px, py;
    if (an->trimmed) {
        chart_point(c1, 0, vmax, 0, smax, an->V, an->sink, &px, &py);
        draw_fill_circle(fb, px, py, 5, COL_WARN, 255);
        text_draw(fb, (int)px + 8, (int)py - 14, "trim", COL_WARN, FONT_SMALL);
        /* best glide tangent from the origin */
        float ox, oy, tx, ty;
        chart_point(c1, 0, vmax, 0, smax, 0, 0, &ox, &oy);
        chart_point(c1, 0, vmax, 0, smax, vmax, vmax / fmax(an->best_LD, 0.1), &tx, &ty);
        draw_line(fb, ox, oy, tx, ty, 0x5A6878);
        chart_point(c1, 0, vmax, 0, smax, an->best_LD_V, an->best_LD_V / an->best_LD, &px, &py);
        draw_fill_circle(fb, px, py, 4, COL_GOOD, 255);
        chart_point(c1, 0, vmax, 0, smax, an->min_sink_V, an->min_sink, &px, &py);
        draw_fill_circle(fb, px, py, 4, 0xC080FF, 255);
    }
    int lx = c1.x + c1.w + 20, ly = r.y + 14;
    text_drawf(fb, lx, ly, COL_GOOD, FONT_SMALL, "best glide %.1f:1 at %.1f m/s", an->best_LD, an->best_LD_V);
    text_drawf(fb, lx, ly + 14, 0xC080FF, FONT_SMALL, "min sink %.2f m/s at %.1f m/s", an->min_sink, an->min_sink_V);
    text_drawf(fb, lx, ly + 28, COL_WARN, FONT_SMALL, "trimmed %.1f m/s", an->V);
    /* Cm vs alpha */
    Rect c2 = rect(r.x + r.w / 2 + 60, r.y + 72, r.w / 2 - 80, r.h - 100);
    double cmin = 0, cmax = 0;
    for (int i = 0; i < an->npolar; i++) {
        cmin = fmin(cmin, an->pol_Cm[i]);
        cmax = fmax(cmax, an->pol_Cm[i]);
    }
    double cr = fmax(fabs(cmin), fabs(cmax)) + 0.01;
    draw_chart_frame(fb, c2, "Pitching moment Cm vs angle of attack", "alpha deg", "Cm", an->pol_alpha[0],
                     an->pol_alpha[an->npolar - 1], -cr, cr);
    for (int i = 0; i < an->npolar; i++) {
        xs[i] = an->pol_alpha[i];
        ys[i] = an->pol_Cm[i];
    }
    chart_line(fb, c2, an->pol_alpha[0], an->pol_alpha[an->npolar - 1], -cr, cr, xs, ys, an->npolar, 0xF08A3C);
    chart_point(c2, an->pol_alpha[0], an->pol_alpha[an->npolar - 1], -cr, cr, an->pol_alpha[0], 0, &px, &py);
    draw_fill_rect(fb, c2.x, (int)py, c2.w, 1, 0x5A6878);
    text_draw_wrapped(fb, c2.x, c2.y + c2.h + 16, c2.w, "Downward slope = stable. It crosses zero at the trim angle.",
                      COL_DIM, FONT_SMALL, 1);
}

static const char *mode_help(const char *name) {
    if (!strcmp(name, "Phugoid")) return "slow swoop: trades height for speed";
    if (!strncmp(name, "Speed", 5)) return "speed settles without swooping";
    if (!strcmp(name, "Short period")) return "quick nose bob after a gust";
    if (!strcmp(name, "Pitch subsidence")) return "pitch disturbances die out";
    if (!strcmp(name, "Dutch roll")) return "wagging yaw + roll";
    if (!strcmp(name, "Roll subsidence")) return "roll rate damping";
    if (!strcmp(name, "Spiral")) return "bank slowly grows (+) or recovers (-)";
    if (!strcmp(name, "Roll-spiral oscillation")) return "slow rocking in bank";
    if (!strcmp(name, "Yaw subsidence")) return "yaw disturbances die out";
    return "";
}

static void tab_stability(App *a, Rect r) {
    Framebuffer *fb = &a->fb;
    const Analysis *an = &a->an;
    int x = r.x + 10, y = r.y + 8;
    text_drawf(fb, x, y, COL_TEXT, FONT_NORMAL, "Static margin %.0f%% MAC   (CG %.0f mm, neutral point %.0f mm)   "
                                               "tail volume %.2f   fin volume %.3f",
               an->static_margin, an->cg_x_mm, an->np_x_mm, an->Vh, an->Vv);
    y += 24;
    if (!an->modes_ok) {
        text_draw(fb, x, y, "Dynamic modes need a trimmed glide.", COL_DIM, FONT_NORMAL);
        return;
    }
    text_draw(fb, x, y, "Mode", COL_DIM, FONT_SMALL);
    text_draw(fb, x + 190, y, "Period / time", COL_DIM, FONT_SMALL);
    text_draw(fb, x + 310, y, "Damping", COL_DIM, FONT_SMALL);
    text_draw(fb, x + 400, y, "What it means", COL_DIM, FONT_SMALL);
    y += 16;
    for (int m = 0; m < an->nmodes; m++) {
        const DynMode *md = &an->modes[m];
        uint32_t c = md->unstable ? COL_BAD : COL_TEXT;
        text_draw(fb, x, y, md->name, c, FONT_NORMAL);
        char b[64];
        if (md->im > 1e-9) snprintf(b, sizeof b, "%.2f s", md->period);
        else if (md->unstable) snprintf(b, sizeof b, "doubles %.1f s", md->t_double);
        else snprintf(b, sizeof b, "halves %.2f s", md->tau * log(2));
        text_draw(fb, x + 190, y, b, c, FONT_NORMAL);
        if (md->im > 1e-9) {
            snprintf(b, sizeof b, "%.2f", md->zeta);
            text_draw(fb, x + 310, y, b, md->zeta < 0 ? COL_BAD : (md->zeta < 0.1 ? COL_WARN : COL_GOOD), FONT_NORMAL);
        } else {
            text_draw(fb, x + 310, y, md->unstable ? "unstable" : "stable", md->unstable ? COL_BAD : COL_GOOD, FONT_NORMAL);
        }
        text_draw(fb, x + 400, y, mode_help(md->name), COL_DIM, FONT_SMALL);
        y += 19;
    }
    text_draw_wrapped(fb, x, y + 6, r.w - 20,
                      "Computed by linearising the full 6-DOF simulation about the trimmed glide (the same aerodynamic, "
                      "mass and downwash models used in flight test).",
                      COL_DIM, FONT_SMALL, 2);
}

static void tab_structure(App *a, Rect r, int *scroll) {
    Framebuffer *fb = &a->fb;
    const Analysis *an = &a->an;
    UI *ui = &a->ui;
    Form f;
    form_begin(&f, ui, r, scroll, 0);
    Rect h = form_row(&f, 16);
    text_draw(fb, h.x, h.y, "Joint", COL_DIM, FONT_SMALL);
    text_draw(fb, h.x + 230, h.y, "In glide", COL_DIM, FONT_SMALL);
    text_draw(fb, h.x + 310, h.y, "Breaks at", COL_DIM, FONT_SMALL);
    char lh[64];
    snprintf(lh, sizeof lh, "At launch (%.0f g)", an->launch_accel_g);
    text_draw(fb, h.x + 390, h.y, lh, COL_DIM, FONT_SMALL);
    text_draw(fb, h.x + 520, h.y, "Limited by", COL_DIM, FONT_SMALL);
    for (int j = 0; j < an->njoints; j++) {
        const JointReport *jr = &an->joints[j];
        Rect row = form_row(&f, 18);
        text_draw(fb, row.x, row.y, jr->name, COL_TEXT, FONT_NORMAL);
        char b[48];
        snprintf(b, sizeof b, "%.0f%%", jr->u_glide * 100);
        text_draw(fb, row.x + 230, row.y, b, ucol(jr->u_glide), FONT_NORMAL);
        if (jr->is_magnet) snprintf(b, sizeof b, "(release)");
        else if (jr->max_g >= 999) snprintf(b, sizeof b, "-");
        else snprintf(b, sizeof b, "%.0f g", jr->max_g);
        text_draw(fb, row.x + 310, row.y, b, jr->is_magnet ? COL_DIM : (jr->max_g < 4 ? COL_WARN : COL_TEXT), FONT_NORMAL);
        /* bar */
        int bw = 100;
        draw_fill_rect(fb, row.x + 390, row.y + 4, bw, 9, 0x2A323D);
        double u = jr->u_launch;
        draw_fill_rect(fb, row.x + 390, row.y + 4, (int)(bw * fmin(u, 1)), 9, jr->is_magnet ? 0xF08A3C : ucol(u));
        snprintf(b, sizeof b, "%.0f%%", u * 100);
        text_draw(fb, row.x + 494, row.y, b, COL_DIM, FONT_SMALL);
        text_draw(fb, row.x + 520, row.y, jr->weak, COL_DIM, FONT_SMALL);
    }
    if (an->nflex) {
        form_heading(&f, "Wing flex in level flight (1 g)");
        for (int i = 0; i < an->nflex; i++) {
            char b[160];
            snprintf(b, sizeof b, "%s: tip deflects %.1f mm (%.1f%% of the %.0f mm semispan)", an->flex[i].name,
                     an->flex[i].tip_defl_mm, an->flex[i].pct, an->flex[i].semispan_mm);
            form_text(&f, b, an->flex[i].pct > 4 ? COL_WARN : COL_TEXT);
        }
    }
    form_text(&f, "Loads come from the same Newton-Euler joint-load solver the flight simulator uses: every part's "
                  "weight, inertia and aerodynamic load is carried through the joint tree. Capacities combine the "
                  "adhesive, the wood's cross-grain strength and the section strength of the parts.",
              COL_DIM);
    form_end(&f);
}

static void tab_release(App *a, Rect r) {
    Framebuffer *fb = &a->fb;
    const Analysis *an = &a->an;
    if (an->nrel == 0) {
        text_draw_wrapped(fb, r.x + 10, r.y + 10, r.w - 20,
                          "No magnetic joint in this glider. Add one (Parts panel: '+ Magnet joint') to carry another "
                          "glider, like the 747 carrying the orbiter. Select 'All' in the analysis group if you are "
                          "looking at one glider of a pair.",
                          COL_DIM, FONT_NORMAL, 4);
        return;
    }
    const ReleaseReport *rr = &an->rel[0];
    int x = r.x + 10, y = r.y + 8;
    text_drawf(fb, x, y, COL_TEXT, FONT_NORMAL, "%s: pull %.2f N (%.0f g-force) at %.1f mm gap", rr->name, rr->pull_N,
               rr->pull_N / G0 * 1e3, rr->gap_mm);
    text_drawf(fb, x, y + 18, COL_TEXT, FONT_NORMAL, "In the trimmed glide the joint carries %.3f N (%s)",
               fabs(rr->tension_glide_N), rr->tension_glide_N < 0 ? "pressing down" : "pulling up");
    const char *mech[] = {"magnets only", "airflow trigger", "timer kicker", "radio servo", "lock + timer + trigger"};
    text_drawf(fb, x, y + 36, COL_TEXT, FONT_NORMAL, "Release: %s", mech[rr->rel]);
    int ty = y + 56;
    if (rr->rel == REL_AERO_TRIGGER || rr->rel == REL_TIMER_TRIGGER) {
        char b[400];
        snprintf(b, sizeof b,
                 "Trigger lift F = ½ρV²ACl = 0.5 × %.2f × V² × %.1f cm² × %.2f.  Spring preload %.2f N·mm at %.0f mm "
                 "-> trips at %.1f m/s (trim %.1f m/s).  Bench test: hang %.1f g at the trigger - it should just trip.",
                 an->rho, rr->trig_area_cm2, rr->trig_cl, rr->preload_Nmm, rr->trig_arm_mm, rr->v_trigger, an->V,
                 rr->calib_grams);
        int n = text_draw_wrapped(fb, x, ty, r.w / 2 - 10, b, COL_ACCENT, FONT_SMALL, 5);
        ty += n * 14 + 4;
    } else if (rr->rel == REL_TIMER) {
        text_drawf(fb, x, ty, COL_ACCENT, FONT_SMALL, "Timer fires the kicker %.1f s after launch (tow release).", rr->timer_s);
        ty += 18;
    }
    if (rr->v_release > 0)
        text_drawf(fb, x, ty, COL_TEXT, FONT_SMALL, "Predicted separation above %.1f m/s in level flight.", rr->v_release);
    else
        text_draw(fb, x, ty, "No separation predicted in level flight below 4x trim speed.", COL_DIM, FONT_SMALL);
    /* pull vs gap */
    Rect c1 = rect(r.x + 60, r.y + r.h - 70, r.w / 2 - 100, 44);
    double gx[6], gy[6], fmax_ = 0;
    for (int i = 0; i < 6; i++) {
        gx[i] = rr->gaps_mm[i];
        gy[i] = rr->gaps_N[i] / G0 * 1e3;
        fmax_ = fmax(fmax_, gy[i]);
    }
    draw_chart_frame(fb, c1, NULL, "gap mm", "g-force/pair", 0, 10, 0, fmax_ * 1.1 + 1);
    chart_line(fb, c1, 0, 10, 0, fmax_ * 1.1 + 1, gx, gy, 6, 0xF08A3C);
    /* utilisation vs speed */
    if (rr->nsweep > 1) {
        double vmax = rr->sw_v[rr->nsweep - 1], umax = 1.3;
        for (int i = 0; i < rr->nsweep; i++) umax = fmax(umax, fmin(rr->sw_u[i], 3));
        Rect c2 = rect(r.x + r.w / 2 + 50, r.y + 30, r.w / 2 - 80, r.h - 70);
        draw_chart_frame(fb, c2, "Magnet joint load vs airspeed (1 g flight)", "airspeed m/s", "load / hold", 0, vmax, 0, umax);
        double ys[AN_SWEEP];
        for (int i = 0; i < rr->nsweep; i++) ys[i] = fmin(rr->sw_u[i], umax);
        chart_line(fb, c2, 0, vmax, 0, umax, rr->sw_v, ys, rr->nsweep, COL_ACCENT);
        float px, py;
        chart_point(c2, 0, vmax, 0, umax, 0, 1, &px, &py);
        draw_fill_rect(fb, c2.x, (int)py, c2.w, 1, COL_BAD);
        text_draw(fb, c2.x + c2.w - 70, (int)py - 14, "releases", COL_BAD, FONT_SMALL);
        if (an->V > 0) {
            chart_point(c2, 0, vmax, 0, umax, an->V, 0, &px, &py);
            draw_fill_rect(fb, (int)px, c2.y, 1, c2.h, COL_WARN);
            text_draw(fb, (int)px + 3, c2.y + 2, "trim", COL_WARN, FONT_SMALL);
        }
    }
}

static void tab_checks(App *a, Rect r, int *scroll) {
    const Analysis *an = &a->an;
    Form f;
    form_begin(&f, &a->ui, r, scroll, 0);
    form_heading(&f, "Guidelines from the conversation");
    for (int i = 0; i < an->nchecks; i++) {
        char b[200];
        snprintf(b, sizeof b, "%s  %s", an->check_ok[i] ? "\xE2\x9C\x93" : "!", an->checks[i]);
        form_text(&f, b, an->check_ok[i] ? COL_TEXT : COL_WARN);
    }
    if (an->nadvice) {
        form_heading(&f, "Advice");
        for (int i = 0; i < an->nadvice; i++) form_text(&f, an->advice[i], COL_WARN);
    }
    if (an->nwarn) {
        form_heading(&f, "Build warnings");
        for (int i = 0; i < an->nwarn; i++) form_text(&f, an->warn[i], COL_BAD);
    }
    if (!an->nadvice && !an->nwarn) form_text(&f, "No problems found.", COL_GOOD);
    form_end(&f);
}

static void tab_weights(App *a, Rect r, int *scroll) {
    Framebuffer *fb = &a->fb;
    Form f;
    form_begin(&f, &a->ui, r, scroll, 0);
    Rect h = form_row(&f, 16);
    text_draw(fb, h.x, h.y, "Part", COL_DIM, FONT_SMALL);
    text_draw(fb, h.x + 220, h.y, "Predicted", COL_DIM, FONT_SMALL);
    text_draw(fb, h.x + 310, h.y, "Measured", COL_DIM, FONT_SMALL);
    text_draw(fb, h.x + 400, h.y, "Share of total", COL_DIM, FONT_SMALL);
    double tot = a->as->total_mass * 1e3;
    for (int i = 0; i < a->design.nparts; i++) {
        const Part *p = &a->design.parts[i];
        double pred = 0;
        for (int k = 0; k < a->as->nparts; k++)
            if (a->as->parts[k].dpart == i) pred += a->as->parts[k].mass_computed;
        double now = assembly_part_mass(a->as, i) * 1e3;
        Rect row = form_row(&f, 18);
        text_draw(fb, row.x, row.y, p->name, COL_TEXT, FONT_NORMAL);
        text_drawf(fb, row.x + 220, row.y, COL_TEXT, FONT_NORMAL, "%.2f g", pred * 1e3);
        if (p->measured_g > 0) text_drawf(fb, row.x + 310, row.y, COL_GOOD, FONT_NORMAL, "%.2f g", p->measured_g);
        else text_draw(fb, row.x + 310, row.y, "-", COL_DIM, FONT_NORMAL);
        int bw = 160;
        draw_fill_rect(fb, row.x + 400, row.y + 4, bw, 9, 0x2A323D);
        draw_fill_rect(fb, row.x + 400, row.y + 4, (int)(bw * now / fmax(tot, 1e-6)), 9, COL_ACCENT);
        text_drawf(fb, row.x + 566, row.y, COL_DIM, FONT_SMALL, "%.0f%%", 100 * now / fmax(tot, 1e-6));
    }
    char b[160];
    snprintf(b, sizeof b, "Total including glue and magnets: %.2f g", tot);
    form_text(&f, b, COL_TEXT);
    form_end(&f);
}

void panels_analysis(App *a, Rect r) {
    UI *ui = &a->ui;
    Framebuffer *fb = &a->fb;
    ui_panel(ui, r, NULL);
    int tab = a->bottom_tab;
    ui_tabs(ui, rect(r.x + 4, r.y + 2, r.w - 230, 26), k_tabs, 7, &tab);
    a->bottom_tab = tab;

    /* group selector */
    static const char *opts[MAX_GROUPS + 1];
    static char labels[MAX_GROUPS + 1][NAME_LEN + 8];
    snprintf(labels[0], sizeof labels[0], a->ngroups > 1 ? "All (mated)" : "Whole glider");
    opts[0] = labels[0];
    for (int g = 0; g < a->ngroups; g++) {
        snprintf(labels[g + 1], sizeof labels[g + 1], "%s", a->groups[g]);
        opts[g + 1] = labels[g + 1];
    }
    int sel = a->an_group;
    if (ui_choice(ui, rect(r.x + r.w - 220, r.y + 3, 212, 22), 56, "Analyse", &sel, opts, a->ngroups + 1)) {
        a->an_group = sel;
        app_request_analysis(a);
    }
    draw_fill_rect(fb, r.x, r.y + 28, r.w, 1, COL_BORDER);
    Rect body = rect(r.x, r.y + 30, r.w, r.h - 30);
    if (!a->an_valid) {
        text_draw(fb, body.x + 12, body.y + 12, "Analysing...", COL_DIM, FONT_NORMAL);
        return;
    }
    fb_set_clip(fb, body.x, body.y, body.x + body.w, body.y + body.h);
    switch (a->bottom_tab) {
    case 0: tab_summary(a, body); break;
    case 1: tab_polar(a, body); break;
    case 2: tab_stability(a, body); break;
    case 3: tab_structure(a, body, &a->scroll_bottom); break;
    case 4: tab_release(a, body); break;
    case 5: tab_checks(a, body, &a->scroll_bottom); break;
    case 6: tab_weights(a, body, &a->scroll_bottom); break;
    default: break;
    }
    fb_reset_clip(fb);
}

/* ------------------------------------------------------------ flight log */
void panels_log(App *a, Rect r) {
    Framebuffer *fb = &a->fb;
    UI *ui = &a->ui;
    ui_panel(ui, r, "Flight log");
    int x = r.x + 14, y = r.y + 34;
    text_drawf(fb, x, y, COL_DIM, FONT_NORMAL, "%d flights recorded in %s", a->nlog, a->log_path);
    if (ui_button(ui, rect(r.x + r.w - 150, r.y + 30, 136, 26), "Reload", BTN_NORMAL))
        a->nlog = flightlog_load(a->log_path, a->log, LOG_MAX);
    y += 28;
    /* personal bests */
    text_draw(fb, x, y, "Personal bests", COL_ACCENT, FONT_NORMAL);
    y += 20;
    for (int c = 1; c < CH_COUNT; c++) {
        double best = -1;
        int bi = -1;
        for (int i = 0; i < a->nlog; i++)
            if (a->log[i].challenge == (Challenge)c && a->log[i].score > best) {
                best = a->log[i].score;
                bi = i;
            }
        char b[240];
        if (bi >= 0) snprintf(b, sizeof b, "%-20s %s - %s", challenge_name((Challenge)c), a->log[bi].design, a->log[bi].verdict);
        else snprintf(b, sizeof b, "%-20s no attempts yet", challenge_name((Challenge)c));
        text_draw(fb, x, y, b, bi >= 0 ? COL_TEXT : COL_DIM, FONT_NORMAL);
        y += 18;
    }
    y += 10;
    Rect tbl = rect(r.x + 8, y, r.w - 16, r.y + r.h - y - 8);
    Form f;
    form_begin(&f, ui, tbl, &a->scroll_log, 0);
    Rect h = form_row(&f, 16);
    const int cx[] = {0, 140, 420, 560, 700};
    text_draw(fb, h.x + cx[0], h.y, "When", COL_DIM, FONT_SMALL);
    text_draw(fb, h.x + cx[1], h.y, "Design", COL_DIM, FONT_SMALL);
    text_draw(fb, h.x + cx[2], h.y, "Launch", COL_DIM, FONT_SMALL);
    text_draw(fb, h.x + cx[3], h.y, "Challenge", COL_DIM, FONT_SMALL);
    text_draw(fb, h.x + cx[4], h.y, "Result", COL_DIM, FONT_SMALL);
    for (int i = a->nlog - 1; i >= 0; i--) {
        const FlightRecord *fr = &a->log[i];
        Rect row = form_row(&f, 18);
        text_draw(fb, row.x + cx[0], row.y, fr->date, COL_DIM, FONT_SMALL);
        text_draw(fb, row.x + cx[1], row.y, fr->design, COL_TEXT, FONT_SMALL);
        text_draw(fb, row.x + cx[2], row.y, fr->launch, COL_TEXT, FONT_SMALL);
        text_draw(fb, row.x + cx[3], row.y, challenge_name(fr->challenge), COL_TEXT, FONT_SMALL);
        text_draw(fb, row.x + cx[4], row.y, fr->verdict, fr->breaks || fr->collisions ? COL_WARN : COL_TEXT, FONT_SMALL);
    }
    if (!a->nlog) form_text(&f, "No flights yet. Fly in Flight test and press 'Save to log' after landing.", COL_DIM);
    form_end(&f);
}

/* ------------------------------------------------------------ plans */
static void draw_outline_2d(Framebuffer *fb, const double *x, const double *y, int n, double ox, double oy, double s,
                            uint32_t col) {
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        draw_line(fb, (float)(ox + x[i] * s), (float)(oy + y[i] * s), (float)(ox + x[j] * s), (float)(oy + y[j] * s), col);
    }
}

void panels_plans(App *a, Rect r) {
    Framebuffer *fb = &a->fb;
    UI *ui = &a->ui;
    Design *d = &a->design;
    Rect left = rect(r.x, r.y, 380, r.h);
    ui_panel(ui, left, "Build plans");
    Form f;
    form_begin(&f, ui, rect(left.x, left.y + 26, left.w, left.h - 26), &a->scroll_plans, 80);
    form_text(&f, "Export everything you need to build this design for real:", COL_TEXT);
    form_text(&f, "• 1:1 SVG cutting templates (grain arrows, hinge lines, dihedral breaks, balance point and magnet marks)", COL_DIM);
    form_text(&f, "• Build sheet: cut list, stock to buy, weigh-in targets, assembly order, balancing, magnet calibration, launching", COL_DIM);
    form_text(&f, "• STL files for any 3D printed parts", COL_DIM);
    form_text(&f, "• The .glider design file", COL_DIM);
    ui_text(ui, form_row(&f, 0), 80, "Folder", a->plans_dir, sizeof a->plans_dir);
    if (ui_button(ui, form_row(&f, 30), "Export build plans", BTN_PRIMARY)) {
        char slug[96], dir[700];
        export_slug(d->name, slug, sizeof slug);
        mkdir(a->plans_dir, 0755);
        snprintf(dir, sizeof dir, "%s/%s", a->plans_dir, slug);
        int n = export_plans(d, dir, &a->env);
        if (n > 0) {
            snprintf(a->plans_msg, sizeof a->plans_msg, "Wrote %d files to %s/", n, dir);
            app_toast(a, COL_GOOD, "%s", a->plans_msg);
        } else {
            snprintf(a->plans_msg, sizeof a->plans_msg, "Export failed (cannot write to %s)", dir);
            app_toast(a, COL_BAD, "%s", a->plans_msg);
        }
    }
    if (a->plans_msg[0]) form_text(&f, a->plans_msg, COL_GOOD);
    form_heading(&f, "Cut list");
    for (int i = 0; i < d->nparts; i++) {
        const Part *p = &d->parts[i];
        char b[200];
        double mg = assembly_part_mass(a->as, i) * 1e3;
        if (p->kind == PK_SURFACE)
            snprintf(b, sizeof b, "%s: %s %.1f mm%s, %.1f g", p->name, mat_by_id(p->s.mat)->name,
                     surf_root_thickness(&p->s), p->s.mirror && p->s.cj != CJ_CONTINUOUS ? ", cut 2" : "", mg);
        else if (p->kind == PK_BODY)
            snprintf(b, sizeof b, "%s: %s %.1f mm, %.1f g", p->name, mat_by_id(p->b.mat)->name, p->b.width, mg);
        else snprintf(b, sizeof b, "%s: %s, %.1f g", p->name, ballast_by_id(p->bl.item)->name, mg);
        form_text(&f, b, COL_TEXT);
    }
    form_end(&f);

    /* template preview */
    Rect pv = rect(r.x + 384, r.y, r.w - 384, r.h);
    draw_fill_rect(fb, pv.x, pv.y, pv.w, pv.h, 0xF4F1EA);
    text_draw(fb, pv.x + 12, pv.y + 8, "Template preview (not to scale on screen - the exported SVG is 1:1)", 0x55606B, FONT_SMALL);
    fb_set_clip(fb, pv.x, pv.y, pv.x + pv.w, pv.y + pv.h);
    /* lay parts out in a grid of cells */
    int n = d->nparts, cols = n > 6 ? 4 : 3;
    int cw = (pv.w - 20) / cols, chh = (pv.h - 40) / ((n + cols - 1) / cols > 0 ? (n + cols - 1) / cols : 1);
    if (chh > 220) chh = 220;
    for (int i = 0; i < n; i++) {
        const Part *p = &d->parts[i];
        int cx = pv.x + 10 + (i % cols) * cw, cy = pv.y + 30 + (i / cols) * chh;
        double xs[128], ys[128];
        int m = 0;
        if (p->kind == PK_SURFACE) {
            Section sec[MAX_SECTIONS];
            int ns = surf_sections(&p->s, sec);
            double acc = 0, yu[MAX_SECTIONS];
            for (int k = 0; k < ns; k++) {
                if (k) acc += p->s.panel[k - 1].span;
                yu[k] = acc;
            }
            for (int k = 0; k < ns; k++) {
                xs[m] = yu[k];
                ys[m++] = sec[k].le.x;
            }
            for (int k = ns - 1; k >= 0; k--) {
                xs[m] = yu[k];
                ys[m++] = sec[k].le.x + sec[k].chord;
            }
        } else if (p->kind == PK_BODY && p->b.kind == BK_PROFILE) {
            for (int k = 0; k < p->b.nprof && m < 128; k++) {
                xs[m] = p->b.prof_x[k];
                ys[m++] = -p->b.prof_z[k];
            }
        } else if (p->kind == PK_BODY) {
            Station st[MAX_STATIONS];
            int ns = body_stations(&p->b, st, 24);
            for (int k = 0; k < ns; k++) {
                xs[m] = st[k].x;
                ys[m++] = -st[k].ztop;
            }
            for (int k = ns - 1; k >= 0; k--) {
                xs[m] = st[k].x;
                ys[m++] = -st[k].zbot;
            }
        }
        text_draw(fb, cx, cy, p->name, 0x222222, FONT_SMALL);
        if (m < 3) {
            text_draw(fb, cx, cy + 16, "(no template - see build sheet)", 0x888888, FONT_SMALL);
            continue;
        }
        double x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
        for (int k = 0; k < m; k++) {
            x0 = fmin(x0, xs[k]);
            x1 = fmax(x1, xs[k]);
            y0 = fmin(y0, ys[k]);
            y1 = fmax(y1, ys[k]);
        }
        double s = fmin((cw - 20) / fmax(x1 - x0, 1), (chh - 36) / fmax(y1 - y0, 1));
        draw_outline_2d(fb, xs, ys, m, cx - x0 * s, cy + 18 - y0 * s, s, 0x202020);
        char dim[64];
        snprintf(dim, sizeof dim, "%.0f x %.0f mm", x1 - x0, y1 - y0);
        text_draw(fb, cx, cy + 18 + (int)((y1 - y0) * s) + 4, dim, 0x6A7480, FONT_SMALL);
    }
    fb_reset_clip(fb);
}
