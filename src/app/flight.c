/*
 * flight.c - flight test mode: launch settings, weather, challenges, the
 * live 3D simulation with HUD, replay and results.
 */
#include "app.h"
#include "../engine/materials.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define PANEL_W 318

static World *g_world_for_ground;
static double ground_cb(double x, double y) { return g_world_for_ground ? world_ground(g_world_for_ground, x, y) : 0; }

static uint32_t group_color(int g) {
    static const uint32_t c[] = {0x3FA7FF, 0xFF8A3C, 0x49C06F, 0xE86DA8, 0xF0D030, 0x8A4FC2, 0x9AA2AA, 0xFFFFFF};
    return c[g & 7];
}

/* ------------------------------------------------------------ settings panel */
static void settings_panel(App *a, Rect r) {
    UI *ui = &a->ui;
    static const char *tabs[] = {"Launch", "Weather", "Challenge", "View"};
    static const char *kinds[] = {"Hand launch", "Rubber-band catapult", "High-start (bungee tow)", "Drop from height"};
    static const char *venues[] = {"Open field", "School gym", "Hill slope"};
    static const char *chs[CH_COUNT];
    for (int i = 0; i < CH_COUNT; i++) chs[i] = challenge_name((Challenge)i);
    ui_panel(ui, r, NULL);
    int tab = a->flight_tab;
    ui_tabs(ui, rect(r.x + 4, r.y + 2, r.w - 8, 26), tabs, 4, &tab);
    a->flight_tab = tab;
    Form f;
    form_begin(&f, ui, rect(r.x, r.y + 30, r.w, r.h - 30 - 150), &a->scroll_flight, 112);
    LaunchSpec *ls = &a->launch;
    if (a->flight_tab == 0) {
        static const char *gopts[MAX_GROUPS + 1];
        static char glab[MAX_GROUPS + 1][NAME_LEN + 8];
        snprintf(glab[0], sizeof glab[0], a->ngroups > 1 ? "Everything (mated)" : "The glider");
        gopts[0] = glab[0];
        for (int g = 0; g < a->ngroups; g++) {
            snprintf(glab[g + 1], sizeof glab[g + 1], "%s only", a->groups[g]);
            gopts[g + 1] = glab[g + 1];
        }
        ui_choice(ui, form_row(&f, 0), f.label_w, "Fly", &a->fly_group, gopts, a->ngroups + 1);
        int k = ls->kind;
        if (ui_choice(ui, form_row(&f, 0), f.label_w, "Launch", &k, kinds, LAUNCH_COUNT)) {
            double hp = ls->hs_pull;
            double hd = ls->heading;
            launch_default(ls, (LaunchKind)k);
            ls->hs_pull = hp;
            ls->heading = hd;
            if (k == LAUNCH_HAND && a->an_valid && a->an.trimmed) ls->speed = fmax(3, a->an.V * 1.15);
        }
        switch (ls->kind) {
        case LAUNCH_HAND:
            ui_number(ui, form_row(&f, 0), f.label_w, "Throw speed", &ls->speed, 0.25, 0, 40, "%.2f", "m/s");
            ui_number(ui, form_row(&f, 0), f.label_w, "Climb angle", &ls->angle, 1, -60, 80, "%.0f", "deg");
            ui_number(ui, form_row(&f, 0), f.label_w, "Release height", &ls->height, 0.1, 0.2, 50, "%.1f", "m");
            ui_number(ui, form_row(&f, 0), f.label_w, "Nose up", &ls->aoa, 0.5, -20, 30, "%.1f", "deg");
            ui_number(ui, form_row(&f, 0), f.label_w, "Bank", &ls->bank, 1, -80, 80, "%.0f", "deg");
            if (a->an_valid && a->an.trimmed) {
                char t[120];
                snprintf(t, sizeof t, "Trim speed is %.1f m/s - a gentle level toss near that speed gives the cleanest glide.", a->an.V);
                form_text(&f, t, COL_DIM);
                if (ui_button(ui, form_row(&f, 24), "Match trim speed", BTN_NORMAL)) {
                    ls->speed = round(a->an.V * 1.1 * 4) / 4;
                    ls->angle = 0;
                    ls->aoa = round(a->an.alpha_deg * 2) / 2;
                }
            }
            break;
        case LAUNCH_CATAPULT: {
            static const char *bands[8];
            int bi = 0;
            for (int i = 0; i < band_count(); i++) {
                bands[i] = band_get(i)->name;
                if (!strcmp(band_get(i)->id, ls->band)) bi = i;
            }
            if (ui_choice(ui, form_row(&f, 0), f.label_w, "Band", &bi, bands, band_count()))
                snprintf(ls->band, sizeof ls->band, "%s", band_get(bi)->id);
            ui_int(ui, form_row(&f, 0), f.label_w, "Strands", &ls->strands, 1, 6);
            double st = ls->stretch * 1000;
            if (ui_number(ui, form_row(&f, 0), f.label_w, "Stretch", &st, 5, 0, 1500, "%.0f", "mm")) ls->stretch = st / 1000;
            ui_number(ui, form_row(&f, 0), f.label_w, "Angle", &ls->angle, 1, -10, 90, "%.0f", "deg");
            ui_number(ui, form_row(&f, 0), f.label_w, "Bank", &ls->bank, 1, -80, 80, "%.0f", "deg");
            ui_number(ui, form_row(&f, 0), f.label_w, "Height", &ls->height, 0.1, 0.2, 10, "%.1f", "m");
            const RubberBand *rb = band_by_id(ls->band);
            char t[200];
            snprintf(t, sizeof t, "Loop %.0f mm; stretched to %.0f%% (bands snap around %.0f%%). Catapult launches load "
                                  "joints hard - check the Structure tab.",
                     rb->loop_length * 1e3, ls->stretch / rb->loop_length * 100 + 100, rb->max_strain * 100 + 100);
            form_text(&f, t, COL_DIM);
            break;
        }
        case LAUNCH_HIGHSTART:
            ui_number(ui, form_row(&f, 0), f.label_w, "Rubber", &ls->hs_rubber, 0.5, 1, 100, "%.1f", "m relaxed");
            ui_number(ui, form_row(&f, 0), f.label_w, "Line", &ls->hs_line, 1, 2, 300, "%.0f", "m");
            ui_number(ui, form_row(&f, 0), f.label_w, "Pull", &ls->hs_pull, 0.1, 0.1, 200, "%.1f", "N at 3x");
            ui_number(ui, form_row(&f, 0), f.label_w, "Toss speed", &ls->speed, 0.25, 0, 20, "%.1f", "m/s");
            ui_number(ui, form_row(&f, 0), f.label_w, "Toss angle", &ls->angle, 1, -10, 60, "%.0f", "deg");
            {
                double W = a->as->total_mass * G0;
                char t[200];
                snprintf(t, sizeof t, "Pull is %.1fx the weight (4-5x is typical). The ring drops off the open hook "
                                      "when the glider passes over the stake.", ls->hs_pull / fmax(W, 1e-6));
                form_text(&f, t, COL_DIM);
            }
            break;
        case LAUNCH_DROP:
            ui_number(ui, form_row(&f, 0), f.label_w, "Height", &ls->height, 0.5, 1, 500, "%.1f", "m");
            ui_number(ui, form_row(&f, 0), f.label_w, "Speed", &ls->speed, 0.25, 0, 40, "%.2f", "m/s (0 = trim)");
            ui_number(ui, form_row(&f, 0), f.label_w, "Path angle", &ls->angle, 1, -60, 30, "%.0f", "deg");
            form_text(&f, "Released in trimmed gliding flight - handy for checking the glide and the release mechanism.", COL_DIM);
            break;
        default: break;
        }
        ui_number(ui, form_row(&f, 0), f.label_w, "Heading", &ls->heading, 5, -180, 180, "%.0f", "deg");
    } else if (a->flight_tab == 1) {
        if (ui_choice(ui, form_row(&f, 0), f.label_w, "Venue", &a->venue, venues, VENUE_COUNT)) a->env.venue = (Venue)a->venue;
        if (a->venue != VENUE_GYM) {
            ui_number(ui, form_row(&f, 0), f.label_w, "Wind", &a->env.wind_speed, 0.25, 0, 15, "%.2f", "m/s at 10 m");
            ui_number(ui, form_row(&f, 0), f.label_w, "Wind from", &a->env.wind_from, 5, -180, 180, "%.0f", "deg (0 = head)");
            ui_number(ui, form_row(&f, 0), f.label_w, "Gustiness", &a->env.turbulence, 0.05, 0, 1, "%.2f", "");
            ui_checkbox(ui, form_row(&f, 0), "Thermal bubble downwind", &a->env.thermal);
            if (a->env.thermal) {
                ui_number(ui, form_row(&f, 0), f.label_w, "Lift", &a->env.thermal_w, 0.1, 0, 6, "%.1f", "m/s");
                ui_number(ui, form_row(&f, 0), f.label_w, "At distance", &a->env.thermal_x, 1, 5, 300, "%.0f", "m");
                ui_number(ui, form_row(&f, 0), f.label_w, "Radius", &a->env.thermal_r, 1, 2, 60, "%.0f", "m");
            }
        } else {
            form_text(&f, "Indoors: still air, walls and a ceiling at 9 m. Great for small light gliders (mini 6-8 in span).", COL_DIM);
        }
        ui_number(ui, form_row(&f, 0), f.label_w, "Temperature", &a->env.temp_c, 1, -20, 45, "%.0f", "°C");
        ui_number(ui, form_row(&f, 0), f.label_w, "Elevation", &a->env.elevation, 50, 0, 4000, "%.0f", "m");
        double seed = a->env.seed;
        if (ui_number(ui, form_row(&f, 0), f.label_w, "Random seed", &seed, 1, 0, 99999, "%.0f", "")) a->env.seed = (unsigned)seed;
        char t[120];
        snprintf(t, sizeof t, "Air density %.3f kg/m³", air_density(a->env.elevation, a->env.temp_c));
        form_text(&f, t, COL_DIM);
    } else if (a->flight_tab == 2) {
        int ch = a->challenge;
        if (ui_choice(ui, form_row(&f, 0), f.label_w, "Challenge", &ch, chs, CH_COUNT)) a->challenge = (Challenge)ch;
        form_text(&f, challenge_help(a->challenge), COL_DIM);
        if (a->challenge == CH_PRECISION) {
            ui_number(ui, form_row(&f, 0), f.label_w, "Target at", &a->target_x, 1, 2, 300, "%.0f", "m");
            ui_number(ui, form_row(&f, 0), f.label_w, "Target side", &a->target_y, 1, -100, 100, "%.0f", "m");
        }
    } else {
        static const char *camera_modes[] = {"Chase", "Observer", "Orbit", "Map"};
        int cm = a->fcam;
        if (ui_choice(ui, form_row(&f, 0), f.label_w, "Camera", &cm, camera_modes, FCAM_COUNT))
            a->fcam = (FlightCam)cm;
        form_heading(&f, "Follow target");
        if (!a->world) {
            form_text(&f, "Start a flight to choose a glider or frame both main gliders.", COL_DIM);
        } else {
            static char labels[MAX_BODIES + 1][NAME_LEN + 24];
            static const char *options[MAX_BODIES + 1];
            int bodies[MAX_BODIES];
            int n = 1;
            options[0] = "Both main gliders";
            snprintf(labels[0], sizeof labels[0], "%s", options[0]);
            for (int i = 0; i < a->world->nbodies && n <= MAX_BODIES; i++) {
                if (!a->world->bodies[i].is_main) continue;
                bodies[n - 1] = i;
                snprintf(labels[n], sizeof labels[n], "%s", a->world->bodies[i].name);
                options[n] = labels[n];
                n++;
            }
            int target = 0;
            if (!a->follow_all)
                for (int i = 1; i < n; i++)
                    if (bodies[i - 1] == a->follow) target = i;
            if (ui_choice(ui, form_row(&f, 0), f.label_w, "Track", &target, options, n)) {
                a->follow_all = target == 0;
                if (target > 0) a->follow = bodies[target - 1];
            }
        }
        form_text(&f, "Mouse-drag to rotate; scroll to zoom. Tab changes the telemetry glider.", COL_DIM);
    }
    form_end(&f);
    /* action buttons */
    int bx = r.x + 10, by = r.y + r.h - 142, bw = r.w - 20;
    if (ui_button(ui, rect(bx, by, bw, 36), a->flight_active ? "Launch again  (Space)" : "LAUNCH  (Space)", BTN_PRIMARY)) app_start_flight(a);
    by += 42;
    int hw = (bw - 6) / 2;
    if (ui_button(ui, rect(bx, by, hw, 28), a->flight_paused ? "Resume (P)" : "Pause (P)", BTN_NORMAL) && a->flight_active)
        a->flight_paused = !a->flight_paused;
    if (ui_button(ui, rect(bx + hw + 6, by, hw, 28), "Reset (Bksp)", BTN_NORMAL)) app_stop_flight(a);
    by += 34;
    int has_manual = 0;
    if (a->world)
        for (int j = 0; j < a->fas->njoints; j++)
            if (a->fas->joints[j].is_magnet && a->fas->joints[j].rel == REL_MANUAL) has_manual = 1;
    if (has_manual && ui_button(ui, rect(bx, by, hw, 28), "Release (R)", BTN_DANGER)) a->world->manual_release = 1;
    if (ui_button(ui, rect(has_manual ? bx + hw + 6 : bx, by, has_manual ? hw : bw, 28), "Back to workshop", BTN_NORMAL)) a->mode = MODE_WORKSHOP;
}

/* ------------------------------------------------------------ camera */
static int follow_valid(App *a) {
    World *w = a->world;
    if (!w) return 0;
    if (a->follow < 0 || a->follow >= w->nbodies || !w->bodies[a->follow].active) a->follow = 0;
    return 1;
}

static void body_pose(App *a, int bi, BodyPose *p, int *ok) {
    World *w = a->world;
    *ok = 0;
    if (a->replay && w->nrec > 0) {
        int fi = 0;
        while (fi + 1 < w->nrec && w->rec[fi + 1].t <= a->replay_t) fi++;
        const RecFrame *fr = &w->rec[fi];
        if (bi >= fr->nb || !fr->active[bi]) return;
        p->pos = v3(fr->pos[bi][0], fr->pos[bi][1], fr->pos[bi][2]);
        p->q = quat_normalize((Quat){fr->q[bi][0], fr->q[bi][1], fr->q[bi][2], fr->q[bi][3]});
        p->cg_asm = v3(fr->cg[bi][0], fr->cg[bi][1], fr->cg[bi][2]);
        *ok = 1;
        return;
    }
    const SimBody *b = &w->bodies[bi];
    if (!b->active) return;
    p->pos = b->pos;
    p->q = b->q;
    p->cg_asm = b->cg_asm;
    *ok = 1;
}

static double body_radius(const World *w, int bi, V3 cg) {
    const SimBody *b = &w->bodies[bi];
    double r = 0.05;
    for (int i = 0; i < b->np; i++) {
        const SimPart *p = &w->as->parts[b->parts[i]];
        r = fmax(r, v3_len(v3_sub(p->bcenter, cg)) + p->bradius);
    }
    return r;
}

static void camera_target(App *a, V3 *target, V3 *velocity, double *radius) {
    World *w = a->world;
    *target = v3(0, 0, a->launch.kind == LAUNCH_DROP ? a->launch.height : 1.5);
    *velocity = v3(1, 0, 0);
    *radius = 0.3;
    if (!w) return;

    if (a->follow_all) {
        V3 lo = v3(1e30, 1e30, 1e30), hi = v3(-1e30, -1e30, -1e30);
        V3 velocity_sum = v3(0, 0, 0);
        int count = 0;
        for (int i = 0; i < w->nbodies; i++) {
            if (!w->bodies[i].is_main) continue;
            BodyPose pose;
            int ok;
            body_pose(a, i, &pose, &ok);
            if (!ok) continue;
            lo.x = fmin(lo.x, pose.pos.x); lo.y = fmin(lo.y, pose.pos.y); lo.z = fmin(lo.z, pose.pos.z);
            hi.x = fmax(hi.x, pose.pos.x); hi.y = fmax(hi.y, pose.pos.y); hi.z = fmax(hi.z, pose.pos.z);
            velocity_sum = v3_add(velocity_sum, w->bodies[i].vel);
            count++;
        }
        if (count > 0) {
            *target = v3_scale(v3_add(lo, hi), 0.5);
            *velocity = v3_scale(velocity_sum, 1.0 / count);
            for (int i = 0; i < w->nbodies; i++) {
                if (!w->bodies[i].is_main) continue;
                BodyPose pose;
                int ok;
                body_pose(a, i, &pose, &ok);
                if (ok)
                    *radius = fmax(*radius, v3_len(v3_sub(pose.pos, *target)) +
                                                   body_radius(w, i, pose.cg_asm));
            }
            return;
        }
    }

    if (follow_valid(a)) {
        BodyPose pose;
        int ok;
        body_pose(a, a->follow, &pose, &ok);
        if (ok) {
            *target = pose.pos;
            *velocity = w->bodies[a->follow].vel;
            *radius = body_radius(w, a->follow, pose.cg_asm);
        }
    }
}

static void setup_flight_camera(App *a, Camera *cam, Rect v) {
    memset(cam, 0, sizeof *cam);
    cam->fov_y = 0.85f;
    cam->znear = 0.05f;
    V3 tgt, vel;
    double track_radius;
    camera_target(a, &tgt, &vel, &track_radius);
    double camera_dist = a->fcam_dist;
    if (a->follow_all) {
        double half_fov = cam->fov_y * 0.5;
        double aspect = (double)v.w / (double)(v.h > 0 ? v.h : 1);
        double half_view = fmin(half_fov, atan(tan(half_fov) * aspect));
        camera_dist = fmax(camera_dist, track_radius / fmax(tan(half_view), 1e-3) * 1.12);
    }
    F3 T = f3((float)tgt.x, (float)tgt.y, (float)tgt.z);
    F3 eye;
    switch (a->fcam) {
    case FCAM_OBSERVER: {
        V3 o = a->observer_pos;
        eye = f3((float)o.x, (float)o.y, (float)o.z);
        double d = v3_len(v3_sub(tgt, o));
        /* zoom so the glider fills a good part of the view (wheel changes the framing) */
        cam->fov_y =
            (float)clampd(2 * atan(3.0 * track_radius * a->fcam_dist / 2.5 / fmax(d, 0.1)), 0.03, 1.2);
        break;
    }
    case FCAM_TOP: {
        cam->ortho = 1;
        cam->ortho_scale = (float)fmax(a->fcam_dist * 4, a->follow_all ? track_radius * 1.12 : 0);
        eye = f3(T.x, T.y, T.z + 200);
        camera_setup(cam, eye, T, f3(1, 0, 0), v.x, v.y, v.w, v.h);
        return;
    }
    case FCAM_ORBIT:
        eye = f3(T.x + (float)camera_dist * cosf(a->fcam_pitch) * cosf(a->fcam_yaw),
                 T.y + (float)camera_dist * cosf(a->fcam_pitch) * sinf(a->fcam_yaw),
                 T.z + (float)camera_dist * sinf(a->fcam_pitch));
        break;
    default: {
        /* chase: behind the direction of travel */
        double hd = atan2(vel.y, vel.x);
        if (v3_len(v3(vel.x, vel.y, 0)) < 0.3) hd = a->launch.heading * DEG2RAD;
        float yaw = (float)hd + (float)M_PI + a->fcam_yaw;
        eye = f3(T.x + (float)camera_dist * cosf(a->fcam_pitch) * cosf(yaw),
                 T.y + (float)camera_dist * cosf(a->fcam_pitch) * sinf(yaw),
                 T.z + (float)camera_dist * sinf(a->fcam_pitch));
        break;
    }
    }
    double g = a->world ? world_ground(a->world, eye.x, eye.y) : 0;
    if (eye.z < g + 0.3) eye.z = (float)(g + 0.3);
    camera_setup(cam, eye, T, f3(0, 0, 1), v.x, v.y, v.w, v.h);
}

/* ------------------------------------------------------------ simulation stepping */
static void advance(App *a) {
    World *w = a->world;
    if (!w || !a->flight_active || a->flight_paused || a->replay) return;
    if (w->finished) return;
    a->sim_accum += a->dt * a->time_scale;
    double max_sim = 0.08 * fmax(a->time_scale, 1);
    if (a->sim_accum > max_sim) a->sim_accum = max_sim;
    double t0 = plat_is_headless() ? 0 : plat_time();
    int steps = 0;
    while (a->sim_accum >= w->dt && !w->finished) {
        world_step(w);
        a->sim_accum -= w->dt;
        steps++;
    }
    if (!plat_is_headless()) {
        double ms = (plat_time() - t0) * 1e3;
        a->sim_cpu_ms = a->sim_cpu_ms * 0.9 + ms * 0.1;
    }
    /* trails */
    for (int i = 0; i < w->nbodies; i++) {
        const SimBody *b = &w->bodies[i];
        if (!b->active || !a->trail[i]) continue;
        int n = a->trail_n[i];
        F3 p = f3((float)b->pos.x, (float)b->pos.y, (float)b->pos.z);
        if (n == 0 || (fabsf(a->trail[i][n - 1].x - p.x) + fabsf(a->trail[i][n - 1].y - p.y) + fabsf(a->trail[i][n - 1].z - p.z)) > 0.15f) {
            if (n < TRAIL_MAX) a->trail[i][a->trail_n[i]++] = p;
        }
    }
    if (w->finished && !a->show_result) {
        a->show_result = 1;
        flight_summarize(w, &a->flight_design, a->challenge, a->target_x, a->target_y, &a->last_rec);
        a->replay_t = w->t;
    }
}

/* ------------------------------------------------------------ HUD */
static void hud(App *a, Rect v, const Camera *cam) {
    Framebuffer *fb = &a->fb;
    UI *ui = &a->ui;
    World *w = a->world;
    /* time controls */
    static const double scales[] = {0.1, 0.25, 0.5, 1, 2, 4};
    static const char *slab[] = {"0.1x", "¼x", "½x", "1x", "2x", "4x"};
    int tx = v.x + v.w / 2 - 150;
    draw_round_rect(fb, tx - 6, v.y + 6, 324, 32, 6, 0x11161C, 200);
    for (int i = 0; i < 6; i++)
        if (ui_button_id(ui, ui_hash("ts", NULL, i), rect(tx + i * 52, v.y + 10, 48, 24), slab[i],
                         fabs(a->time_scale - scales[i]) < 1e-9 ? BTN_ON : BTN_NORMAL))
            a->time_scale = scales[i];
    static const char *cams[] = {"Chase", "Observer", "Orbit", "Map"};
    int cm = a->fcam;
    Rect cr = rect(v.x + v.w - 290, v.y + 8, 282, 26);
    draw_round_rect(fb, cr.x - 4, cr.y - 2, cr.w + 8, cr.h + 4, 5, 0x11161C, 200);
    if (ui_tabs(ui, cr, cams, 4, &cm)) a->fcam = (FlightCam)cm;
    if (!w) {
        const char *msg = "Set up the launch on the right, then press LAUNCH (Space).";
        int tw = text_width(msg, FONT_LARGE);
        draw_round_rect(fb, v.x + (v.w - tw) / 2 - 16, v.y + v.h / 2 - 24, tw + 32, 44, 8, 0x11161C, 200);
        text_draw(fb, v.x + (v.w - tw) / 2, v.y + v.h / 2 - 14, msg, COL_TEXT, FONT_LARGE);
        return;
    }
    /* followed body telemetry */
    if (follow_valid(a)) {
        const SimBody *b = &w->bodies[a->follow];
        int x = v.x + 12, y = v.y + 48;
        draw_round_rect(fb, x - 6, y - 6, 248, 206, 6, 0x0C1116, 190);
        text_draw(fb, x, y, b->name, group_color(b->group), FONT_LARGE);
        text_draw(fb, x, y + 20, a->follow_all ? "Camera frames both gliders" : "Camera follows this glider", COL_DIM,
                  FONT_SMALL);
        y += 38;
        double agl = b->pos.z - world_ground(w, b->pos.x, b->pos.y);
        double dist = hypot(b->pos.x, b->pos.y);
        text_drawf(fb, x, y, COL_TEXT, FONT_NORMAL, "Height   %6.1f m", agl);
        text_drawf(fb, x, y + 18, COL_TEXT, FONT_NORMAL, "Airspeed %6.1f m/s", b->airspeed);
        text_drawf(fb, x, y + 36, b->vel.z < 0 ? COL_TEXT : COL_GOOD, FONT_NORMAL, "Vario    %+6.2f m/s", b->vel.z);
        text_drawf(fb, x, y + 54, COL_TEXT, FONT_NORMAL, "Distance %6.1f m", dist);
        if (b->landed || b->airspeed < 0.8)
            text_draw(fb, x, y + 72, "Alpha         -", COL_DIM, FONT_NORMAL);
        else
            text_drawf(fb, x, y + 72, b->stall > 0.5 ? COL_BAD : COL_TEXT, FONT_NORMAL, "Alpha    %6.1f°%s", b->alpha * RAD2DEG,
                       b->stall > 0.5 ? " STALL" : "");
        text_drawf(fb, x, y + 90, COL_TEXT, FONT_NORMAL, "Load     %6.1f g", b->load_n);
        double tt = b->landed ? b->land_t - fmax(b->t_start, 0) : w->t - fmax(w->t_launch, 0);
        text_drawf(fb, x, y + 108, COL_TEXT, FONT_NORMAL, "Time     %6.1f s%s", fmax(tt, 0), b->landed ? "  (landed)" : "");
        text_drawf(fb, x, y + 126, COL_DIM, FONT_SMALL, "%.1f g  |  Tab: telemetry glider", b->mass * 1e3);
        /* live joint loads */
        int jy = v.y + 262;
        int shown = 0;
        for (int k = 0; k < b->ntj && shown < 10; k++) {
            int j = b->tj[k];
            if (!shown) {
                draw_round_rect(fb, x - 6, jy - 6, 248, 20 + 16 * (b->ntj < 10 ? b->ntj : 10), 6, 0x0C1116, 190);
                text_draw(fb, x, jy, "Joint loads (live)", COL_DIM, FONT_SMALL);
                jy += 16;
            }
            const SimJoint *sj = &w->as->joints[j];
            double u = w->jutil[j];
            text_draw(fb, x, jy, sj->name, COL_TEXT, FONT_SMALL);
            draw_fill_rect(fb, x + 150, jy + 3, 80, 8, 0x2A323D);
            draw_fill_rect(fb, x + 150, jy + 3, (int)(80 * fmin(u, 1)), 8, sj->is_magnet ? 0xF08A3C : (u > 0.8 ? COL_BAD : (u > 0.5 ? COL_WARN : COL_GOOD)));
            jy += 16;
            shown++;
        }
    }
    /* stats */
    text_drawf(fb, v.x + v.w - 290, v.y + 42, COL_DIM, FONT_SMALL, "sim t %.2f s   physics %.0f Hz   %.2f ms/frame", w->t,
               1 / w->dt, a->sim_cpu_ms);
    /* events (above the replay bar once the flight is over) */
    int ey = v.y + v.h - 20 - ((w->finished && w->nrec > 1) ? 46 : 0);
    int shown = 0;
    for (int e = w->nevents - 1; e >= 0 && shown < 7; e--) {
        const SimEvent *ev = &w->events[e];
        if (a->replay && ev->t > a->replay_t) continue;
        uint32_t c = ev->kind == EV_BREAK || ev->kind == EV_COLLIDE || ev->kind == EV_BAND_SNAP ? COL_BAD
                     : ev->kind == EV_RELEASE || ev->kind == EV_TRIGGER ? 0xF08A3C
                     : ev->kind == EV_LAND ? COL_GOOD
                     : ev->kind == EV_STALL ? COL_WARN : COL_TEXT;
        char b[200];
        snprintf(b, sizeof b, "%6.2f s  %s", ev->t, ev->text);
        int tw = text_width(b, FONT_NORMAL);
        draw_round_rect(fb, v.x + 8, ey - 2, tw + 12, 19, 4, 0x0C1116, 170);
        text_draw(fb, v.x + 14, ey, b, c, FONT_NORMAL);
        ey -= 21;
        shown++;
    }
    /* replay timeline */
    if (w->finished && w->nrec > 1) {
        Rect tl = rect(v.x + 280, v.y + v.h - 40, v.w - 560, 28);
        draw_round_rect(fb, tl.x - 90, tl.y - 4, tl.w + 100, 36, 6, 0x0C1116, 200);
        if (ui_button(ui, rect(tl.x - 84, tl.y + 2, 76, 24), a->replay ? "Live" : "Replay", a->replay ? BTN_ON : BTN_NORMAL)) {
            a->replay = !a->replay;
            if (a->replay) a->replay_t = 0;
        }
        double tmax = w->rec[w->nrec - 1].t;
        if (a->replay && !a->flight_paused) {
            a->replay_t += a->dt * a->time_scale;
            if (a->replay_t > tmax) a->replay_t = tmax;
        }
        double rt = a->replay ? a->replay_t : tmax;
        if (ui_slider(ui, tl, 0, NULL, &rt, 0, tmax, "%.1f s")) {
            a->replay = 1;
            a->replay_t = rt;
        }
    }
    (void)cam;
}

static void results_card(App *a, Rect v) {
    Framebuffer *fb = &a->fb;
    UI *ui = &a->ui;
    const FlightRecord *r = &a->last_rec;
    int w = 460;
    char verdict[200];
    snprintf(verdict, sizeof verdict, "%s: %s", challenge_name(r->challenge), r->verdict);
    int vl = text_wrapped_lines(w - 28, verdict, FONT_NORMAL);
    int h = 150 + 20 * r->nb + 16 * vl;
    int x = v.x + v.w - w - 12, y = v.y + 80;
    draw_round_rect(fb, x, y, w, h, 8, 0x0C1116, 225);
    draw_fill_rect(fb, x, y, w, 3, COL_ACCENT);
    text_draw(fb, x + 14, y + 10, "Flight complete", COL_TEXT, FONT_LARGE);
    text_draw_wrapped(fb, x + 14, y + 38, w - 28, verdict, COL_ACCENT, FONT_NORMAL, 3);
    int yy = y + 42 + 16 * vl;
    for (int k = 0; k < r->nb; k++) {
        text_drawf(fb, x + 14, yy, COL_TEXT, FONT_NORMAL, "%-16s %5.1f s aloft   %6.1f m", r->body[k], r->time_aloft[k], r->distance[k]);
        yy += 20;
    }
    text_drawf(fb, x + 14, yy, COL_DIM, FONT_SMALL, "max height %.1f m, max speed %.1f m/s%s%s", r->max_alt, r->max_speed,
               r->breaks ? ", something broke" : "", r->collisions ? ", collision" : "");
    yy += 22;
    if (ui_button(ui, rect(x + 14, yy, 130, 28), a->rec_saved ? "Saved" : "Save to log", a->rec_saved ? BTN_ON : BTN_PRIMARY) && !a->rec_saved) {
        if (flightlog_append(a->log_path, r)) {
            a->rec_saved = 1;
            app_toast(a, COL_GOOD, "Flight saved to %s", a->log_path);
        }
    }
    if (ui_button(ui, rect(x + 150, yy, 130, 28), "Export CSV", BTN_NORMAL)) {
        char p[600];
        snprintf(p, sizeof p, "flight_%ld.csv", (long)time(NULL));
        if (flight_export_csv(a->world, p)) app_toast(a, COL_GOOD, "Telemetry written to %s", p);
    }
    if (ui_button(ui, rect(x + 286, yy, 140, 28), "Tweak design", BTN_NORMAL)) a->mode = MODE_WORKSHOP;
    yy += 34;
    text_draw(fb, x + 14, yy, "Space: fly again.  Try one change at a time, like a real test session.", COL_DIM, FONT_SMALL);
}

/* ------------------------------------------------------------ frame */
void flight_frame(App *a, Rect area) {
    Framebuffer *fb = &a->fb;
    UI *ui = &a->ui;
    Input *in = &a->in;
    Rect panel = rect(area.x + area.w - PANEL_W, area.y, PANEL_W, area.h);
    Rect v = rect(area.x, area.y, area.w - PANEL_W, area.h);
    settings_panel(a, panel);
    advance(a);
    Camera cam;
    setup_flight_camera(a, &cam, v);
    fb_set_clip(fb, v.x, v.y, v.x + v.w, v.y + v.h);
    SceneOpts o;
    scene_opts_default(&o);
    o.ground = a->venue == VENUE_GYM ? GROUND_GYM : (a->venue == VENUE_HILL ? GROUND_HILL : GROUND_FIELD);
    o.show_target = a->challenge == CH_PRECISION;
    o.target_x = a->target_x;
    o.target_y = a->target_y;
    scene_draw_environment(fb, &cam, &o);
    if (a->world) {
        World *w = a->world;
        g_world_for_ground = w;
        BodyPose poses[MAX_BODIES];
        int part_body[MAX_SP];
        int valid[MAX_BODIES];
        for (int i = 0; i < w->nbodies; i++) body_pose(a, i, &poses[i], &valid[i]);
        if (a->replay && w->nrec > 0) {
            int fi = 0;
            while (fi + 1 < w->nrec && w->rec[fi + 1].t <= a->replay_t) fi++;
            for (int k = 0; k < a->fas->nparts; k++) part_body[k] = w->rec[fi].part_body[k];
        } else {
            for (int k = 0; k < a->fas->nparts; k++) part_body[k] = w->part_body[k];
        }
        scene_draw_shadows(fb, &cam, &a->fmesh, a->fas, poses, part_body, &o, ground_cb);
        /* trails */
        for (int i = 0; i < w->nbodies; i++)
            if (a->trail_n[i] > 1 && !a->replay) scene_draw_polyline(fb, &cam, a->trail[i], a->trail_n[i], mix(group_color(w->bodies[i].group), 0xFFFFFF, 0.3f));
        scene_draw_meshes(fb, &cam, &a->fmesh, a->fas, poses, part_body, &o);
        /* launcher line */
        if (w->on_launcher && !a->replay) {
            const Assembly *as = w->as;
            int hp = as->hook_part >= 0 ? as->hook_part : w->bodies[w->launch_body].root;
            V3 hook = as->hook_part >= 0 ? as->hook : as->parts[hp].cg;
            V3 H = world_part_point(w, hp, hook);
            F3 A = f3((float)w->anchor.x, (float)w->anchor.y, (float)w->anchor.z);
            F3 launcher_line[] = {A, f3((float)H.x, (float)H.y, (float)H.z)};
            scene_draw_polyline(fb, &cam, launcher_line, 2,
                                w->launch.kind == LAUNCH_CATAPULT ? 0xD0A060 : 0xF0F0F0);
            if (w->launch.kind == LAUNCH_CATAPULT) {
                F3 post1[] = {f3(A.x, A.y - 0.04f, A.z), f3(A.x, A.y - 0.04f, A.z - 0.35f)};
                F3 post2[] = {f3(A.x, A.y + 0.04f, A.z), f3(A.x, A.y + 0.04f, A.z - 0.35f)};
                scene_draw_polyline(fb, &cam, post1, 2, 0x6A4A2A);
                scene_draw_polyline(fb, &cam, post2, 2, 0x6A4A2A);
            }
        }
        /* distance markers along the launch line (skip ones that would overlap) */
        float last_y = 1e9f, last_x = 1e9f;
        for (int d = 10; d <= 300; d += (d < 50 ? 10 : 50)) {
            float sx, sy, dw;
            double gz = world_ground(w, d, 0);
            if (!camera_project(&cam, f3((float)d, 0, (float)gz + 0.05f), &sx, &sy, &dw) || dw > 160) continue;
            if (fabsf(sy - last_y) < 14 && fabsf(sx - last_x) < 60) continue;
            char b[16];
            snprintf(b, sizeof b, "%d m", d);
            if (rect_in(v, (int)sx, (int)sy) && fb->z[(int)sy * fb->w + (int)sx] <= 1.0f / dw * 1.02f) {
                text_draw_center(fb, (int)sx, (int)sy - 8, b, 0xF0F4F8, FONT_SMALL);
                last_y = sy;
                last_x = sx;
            }
        }
        /* labels over gliders */
        for (int i = 0; i < w->nbodies; i++) {
            if (!valid[i] || !w->bodies[i].is_main) continue;
            float sx, sy, dw;
            F3 p = f3((float)poses[i].pos.x, (float)poses[i].pos.y, (float)poses[i].pos.z + 0.25f);
            if (camera_project(&cam, p, &sx, &sy, &dw) && rect_in(v, (int)sx, (int)sy) && dw > 3)
                text_draw_center(fb, (int)sx, (int)sy - 16, w->bodies[i].name, group_color(w->bodies[i].group), FONT_SMALL);
        }
    } else {
        /* show the glider waiting at the launch point */
        g_world_for_ground = NULL;
        BodyPose pose;
        V3 cg = a->as->cg;
        pose.q = quat_from_euler(a->launch.bank * DEG2RAD, (a->launch.angle + a->launch.aoa) * DEG2RAD, a->launch.heading * DEG2RAD);
        pose.pos = v3(0, 0, a->launch.kind == LAUNCH_DROP ? a->launch.height : a->launch.height);
        pose.cg_asm = cg;
        scene_draw_meshes(fb, &cam, &a->mesh, a->as, &pose, NULL, &o);
    }
    hud(a, v, &cam);
    if (a->show_result && a->world) results_card(a, v);
    fb_reset_clip(fb);
    /* mouse camera control */
    int over = rect_in(v, in->mx, in->my) && !ui->mouse_used && !a->modal && !ui->open_id;
    static int dragging;
    static int lx, ly;
    if (over && in->mpressed[0]) {
        dragging = 1;
        lx = in->mx;
        ly = in->my;
    }
    if (dragging) {
        if (in->mdown[0]) {
            a->fcam_yaw -= (in->mx - lx) * 0.008f;
            a->fcam_pitch += (in->my - ly) * 0.006f;
            if (a->fcam_pitch > 1.45f) a->fcam_pitch = 1.45f;
            if (a->fcam_pitch < -0.3f) a->fcam_pitch = -0.3f;
            lx = in->mx;
            ly = in->my;
        } else dragging = 0;
    }
    if (over && in->wheel) {
        a->fcam_dist *= powf(0.88f, (float)in->wheel);
        a->fcam_dist = clampd(a->fcam_dist, 0.3, 400);
    }
    /* keys */
    if (!ui->keys_captured && !a->modal) {
        if (input_key(in, PLAT_KEY_SPACE)) {
            if (!a->flight_active || (a->world && a->world->finished)) app_start_flight(a);
            else a->flight_paused = !a->flight_paused;
        }
        if (input_key(in, 'p') && a->flight_active) a->flight_paused = !a->flight_paused;
        if (input_key(in, PLAT_KEY_BACKSPACE)) app_stop_flight(a);
        if (input_key(in, 'c')) a->fcam = (FlightCam)((a->fcam + 1) % FCAM_COUNT);
        if (input_key(in, 'r') && a->world) a->world->manual_release = 1;
        if (input_key(in, PLAT_KEY_ESC)) a->mode = MODE_WORKSHOP;
        if (input_key(in, '[')) a->time_scale = fmax(0.1, a->time_scale * 0.5);
        if (input_key(in, ']')) a->time_scale = fmin(4, a->time_scale * 2);
        if (input_key(in, PLAT_KEY_TAB) && a->world) {
            World *w = a->world;
            for (int k = 1; k <= w->nbodies; k++) {
                int c = (a->follow + k) % w->nbodies;
                if (w->bodies[c].active && w->bodies[c].is_main) {
                    a->follow = c;
                    break;
                }
            }
        }
    }
}
