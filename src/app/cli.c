/*
 * cli.c - headless command line front end to the GliderLab engine.
 *
 *   gliderlab-cli presets                       list built-in designs
 *   gliderlab-cli write-presets DIR             write them as .glider files
 *   gliderlab-cli analyze DESIGN [--group G] [launch options]
 *   gliderlab-cli fly DESIGN [--group G] [launch/env options] [--csv FILE]
 *   gliderlab-cli plans DESIGN OUTDIR           build plans: SVG templates, build sheet, STL
 *   gliderlab-cli bench DESIGN                  physics step throughput
 *   gliderlab-cli render DESIGN OUT.ppm         software-render a preview image
 *
 * DESIGN is a .glider file or "preset:N".
 */
#include "../engine/design.h"
#include "../engine/materials.h"
#include "../engine/presets.h"
#include "../engine/analysis.h"
#include "../engine/sim.h"
#include "../engine/export.h"
#include "../render/scene.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static int load_design(const char *spec, Design *d) {
    if (!strncmp(spec, "preset:", 7)) {
        int id = atoi(spec + 7);
        if (id < 0 || id >= PRESET_COUNT) {
            fprintf(stderr, "no such preset %d\n", id);
            return 0;
        }
        preset_build((PresetId)id, d);
        return 1;
    }
    char err[256];
    if (!design_load(d, spec, err, sizeof err)) {
        fprintf(stderr, "error: %s\n", err);
        return 0;
    }
    return 1;
}

typedef struct {
    const char *group;
    EnvSpec env;
    LaunchSpec launch;
    const char *csv;
    double time;
    int quiet;
} Opts;

static void parse_opts(int argc, char **argv, int start, Opts *o) {
    env_default(&o->env);
    launch_default(&o->launch, LAUNCH_HAND);
    o->group = NULL;
    o->csv = NULL;
    o->time = 240;
    o->quiet = 0;
    /* launch kind first, so that per-kind defaults apply before overrides */
    for (int i = start; i < argc - 1; i++)
        if (!strcmp(argv[i], "--launch")) {
            const char *k = argv[i + 1];
            LaunchKind lk = LAUNCH_HAND;
            if (!strcmp(k, "catapult")) lk = LAUNCH_CATAPULT;
            else if (!strcmp(k, "highstart")) lk = LAUNCH_HIGHSTART;
            else if (!strcmp(k, "drop")) lk = LAUNCH_DROP;
            launch_default(&o->launch, lk);
        }
    for (int i = start; i < argc; i++) {
        const char *a = argv[i];
        const char *v = i + 1 < argc ? argv[i + 1] : "0";
#define OPT(name) (!strcmp(a, name) && (i++, 1))
        if (OPT("--group")) o->group = v;
        else if (OPT("--launch")) ;
        else if (OPT("--speed")) o->launch.speed = atof(v);
        else if (OPT("--angle")) o->launch.angle = atof(v);
        else if (OPT("--aoa")) o->launch.aoa = atof(v);
        else if (OPT("--bank")) o->launch.bank = atof(v);
        else if (OPT("--height")) o->launch.height = atof(v);
        else if (OPT("--stretch")) o->launch.stretch = atof(v);
        else if (OPT("--band")) snprintf(o->launch.band, sizeof o->launch.band, "%s", v);
        else if (OPT("--strands")) o->launch.strands = atoi(v);
        else if (OPT("--hs-pull")) o->launch.hs_pull = atof(v);
        else if (OPT("--hs-line")) o->launch.hs_line = atof(v);
        else if (OPT("--hs-rubber")) o->launch.hs_rubber = atof(v);
        else if (OPT("--wind")) o->env.wind_speed = atof(v);
        else if (OPT("--wind-from")) o->env.wind_from = atof(v);
        else if (OPT("--turb")) o->env.turbulence = atof(v);
        else if (OPT("--temp")) o->env.temp_c = atof(v);
        else if (OPT("--thermal")) o->env.thermal = atoi(v);
        else if (OPT("--seed")) o->env.seed = (unsigned)atoi(v);
        else if (OPT("--csv")) o->csv = v;
        else if (OPT("--time")) o->time = atof(v);
        else if (!strcmp(a, "--quiet")) o->quiet = 1;
        else if (OPT("--venue")) {
            if (!strcmp(v, "gym")) o->env.venue = VENUE_GYM;
            else if (!strcmp(v, "hill")) o->env.venue = VENUE_HILL;
            else o->env.venue = VENUE_FIELD;
        }
#undef OPT
    }
}

static void print_analysis(const Analysis *an) {
    printf("== Analysis: %s ==\n", an->group);
    printf("mass %.1f g, CG x=%.1f mm (%.0f%% MAC), wing %.2f dm^2, span %.0f mm, MAC %.0f mm, AR %.2f, loading %.1f g/dm^2\n",
           an->mass_g, an->cg_x_mm, an->cg_pct_mac, an->Sref_dm2, an->span_mm, an->mac_mm, an->AR, an->wing_loading);
    printf("%s\n", an->trim_msg);
    if (an->trimmed)
        printf("  V %.2f m/s  alpha %.2f deg  glide %.2f deg  L/D %.2f  sink %.2f m/s  CL %.3f CD %.4f  pitch %.1f deg  Re %.0f\n",
               an->V, an->alpha_deg, an->glide_deg, an->LD, an->sink, an->CL, an->CD, an->pitch_deg, an->Re_trim);
    printf("neutral point x=%.1f mm (%.0f%% MAC), static margin %.1f%% MAC; ballast for %.0f%%: %+.1f g at x=%.0f\n",
           an->np_x_mm, an->np_pct_mac, an->static_margin, an->target_margin, an->ballast_g, an->ballast_x_mm);
    printf("polar: best L/D %.2f at %.1f m/s, min sink %.2f m/s at %.1f m/s\n", an->best_LD, an->best_LD_V, an->min_sink,
           an->min_sink_V);
    if (an->modes_ok) {
        printf("modes: short period wn %.2f zeta %.2f | phugoid T %.2f s zeta %.3f | roll tau %.3f s | spiral %.3f 1/s | dutch roll T %.2f zeta %.2f%s\n",
               an->sp_wn, an->sp_zeta, an->ph_period, an->ph_zeta, an->roll_tau, an->spiral_lambda, an->dr_period,
               an->dr_zeta, an->dr_oscillatory ? "" : " (non-osc)");
        printf("   lon eig:");
        for (int i = 0; i < 4; i++) printf(" (%.3f%+.3fi)", an->lon_re[i], an->lon_im[i]);
        printf("\n   lat eig:");
        for (int i = 0; i < 4; i++) printf(" (%.3f%+.3fi)", an->lat_re[i], an->lat_im[i]);
        printf("\n");
        for (int m = 0; m < an->nmodes; m++) {
            const DynMode *md = &an->modes[m];
            printf("   %-26s %8.3f%+8.3fi  ", md->name, md->re, md->im);
            if (md->im > 1e-9) printf("period %.2f s, zeta %.3f", md->period, md->zeta);
            else if (md->re < 0) printf("time constant %.3f s", md->tau);
            else printf("DIVERGENT, doubles in %.2f s", md->t_double);
            printf("\n");
        }
    }
    printf("tail volume Vh %.2f Vv %.3f  tail %.0f%% of wing\n", an->Vh, an->Vv, an->tail_area_pct);
    printf("joints (util glide / max g / util launch %.1f g):\n", an->launch_accel_g);
    for (int j = 0; j < an->njoints; j++) {
        const JointReport *jr = &an->joints[j];
        printf("  %-26s %6.1f%%  %7.1f g  %6.1f%%  [%s]\n", jr->name, jr->u_glide * 100, jr->max_g, jr->u_launch * 100,
               jr->weak);
    }
    for (int f = 0; f < an->nflex; f++)
        printf("flex: %s tip %.2f mm (%.1f%% of %.0f mm)\n", an->flex[f].name, an->flex[f].tip_defl_mm, an->flex[f].pct,
               an->flex[f].semispan_mm);
    for (int r = 0; r < an->nrel; r++) {
        const ReleaseReport *rr = &an->rel[r];
        printf("release '%s': pull %.2f N (%.0f gf) at %.2f mm gap; glide tension %.3f N (margin %.1f); "
               "release at %.1f m/s; trigger pushes from %.1f m/s; trigger %.1f cm2 Cl %.2f; calib %.1f g\n",
               rr->name, rr->pull_N, rr->pull_N / G0 * 1e3, rr->gap_mm, rr->tension_glide_N, rr->hold_margin,
               rr->v_release, rr->v_trigger, rr->trig_area_cm2, rr->trig_cl, rr->calib_grams);
    }
    for (int c = 0; c < an->nchecks; c++) printf("  [%s] %s\n", an->check_ok[c] ? "ok" : "!!", an->checks[c]);
    for (int a = 0; a < an->nadvice; a++) printf("  * %s\n", an->advice[a]);
    for (int w = 0; w < an->nwarn; w++) printf("  warning: %s\n", an->warn[w]);
}

static int cmd_fly(const Design *d, Opts *o) {
    Assembly *as = calloc(1, sizeof(Assembly));
    World *w = calloc(1, sizeof(World));
    assembly_build(as, d, o->group);
    double V = 0, al = 0, ga = 0;
    analyze_trim(d, o->group, &o->env, &V, &al, &ga);
    world_init(w, as, &o->env, &o->launch, V, al);
    w->max_time = o->time;
    FILE *csv = o->csv ? fopen(o->csv, "w") : NULL;
    if (csv) fprintf(csv, "t,body,x,y,z,speed,airspeed,alpha_deg,load_n\n");
    int ev = 0;
    clock_t c0 = clock();
    while (!w->finished) {
        world_step(w);
        if (csv && w->step % 20 == 0)
            for (int i = 0; i < w->nbodies; i++) {
                SimBody *b = &w->bodies[i];
                if (!b->active) continue;
                fprintf(csv, "%.3f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.2f,%.2f\n", w->t, i, b->pos.x, b->pos.y, b->pos.z,
                        v3_len(b->vel), b->airspeed, b->alpha * RAD2DEG, b->load_n);
            }
        while (ev < w->nevents) {
            SimEvent *e = &w->events[ev++];
            if (!o->quiet)
                printf("t=%7.3f  %-12s %s  [pos %.1f %.1f %.1f]\n", e->t, event_name(e->kind), e->text, e->pos.x,
                       e->pos.y, e->pos.z);
        }
    }
    double secs = (double)(clock() - c0) / CLOCKS_PER_SEC;
    printf("-- flight finished at t=%.2f s (%ld steps, %.2f s CPU, %.0fx real time)\n", w->t, w->step, secs,
           w->t / fmax(secs, 1e-6));
    for (int i = 0; i < w->nbodies; i++) {
        SimBody *b = &w->bodies[i];
        if (!b->active) continue;
        printf("  %-22s %6.1f g  landed %s t=%.2f  dist %.1f m  max alt %.1f m  max speed %.1f m/s  flight %.1f s\n",
               b->name, b->mass * 1e3, b->landed ? "yes" : "no", b->land_t, hypot(b->pos.x, b->pos.y), b->max_alt,
               b->max_speed, b->land_t - fmax(b->t_start, 0));
    }
    printf("  peak joint loads:");
    for (int j = 0; j < as->njoints; j++)
        printf(" %s=%.0f%%%s", as->joints[j].name, w->jutil_max[j] * 100, w->jbroken[j] ? "(X)" : "");
    printf("\n");
    if (csv) fclose(csv);
    world_free(w);
    free(w);
    free(as);
    return 0;
}

static int cmd_bench(const Design *d) {
    Assembly *as = calloc(1, sizeof(Assembly));
    World *w = calloc(1, sizeof(World));
    assembly_build(as, d, NULL);
    EnvSpec e;
    env_default(&e);
    LaunchSpec l;
    launch_default(&l, LAUNCH_DROP);
    l.height = 500;
    world_init(w, as, &e, &l, 6, 0.05);
    w->max_time = 1e9;
    clock_t c0 = clock();
    int n = 20000;
    for (int i = 0; i < n; i++) world_step(w);
    double s = (double)(clock() - c0) / CLOCKS_PER_SEC;
    printf("%d parts, %d strips, %d stations, %d horseshoes, %d joints\n", as->nparts, as->nstrips, as->nstat, as->nhs,
           as->njoints);
    printf("%d steps in %.3f s: %.1f us/step, %.0f steps/s (%.1fx real time at %.0f Hz)\n", n, s, s / n * 1e6, n / s,
           n / s * w->dt, 1 / w->dt);
    world_free(w);
    free(w);
    free(as);
    return 0;
}

int main(int argc, char **argv) {
    materials_init();
    materials_load_file("data/materials.txt");
    if (argc < 2) {
        fprintf(stderr, "usage: %s presets|write-presets DIR|analyze D|fly D|plans D OUT|bench D|render D OUT.ppm\n",
                argv[0]);
        return 1;
    }
    const char *cmd = argv[1];
    if (!strcmp(cmd, "presets")) {
        for (int i = 0; i < PRESET_COUNT; i++) printf("preset:%d  %-40s %s\n", i, preset_name((PresetId)i), preset_file((PresetId)i));
        return 0;
    }
    if (!strcmp(cmd, "write-presets") && argc >= 3) {
        for (int i = 0; i < PRESET_COUNT; i++) {
            Design d;
            preset_build((PresetId)i, &d);
            char path[512];
            snprintf(path, sizeof path, "%s/%s", argv[2], preset_file((PresetId)i));
            if (!design_save(&d, path)) fprintf(stderr, "cannot write %s\n", path);
            else printf("wrote %s\n", path);
        }
        return 0;
    }
    if (argc < 3) return 1;
    static Design d;
    if (!load_design(argv[2], &d)) return 1;
    Opts o;
    parse_opts(argc, argv, 3, &o);
    if (!strcmp(cmd, "analyze")) {
        static Analysis an;
        analyze_design(&an, &d, o.group, &o.env, &o.launch);
        print_analysis(&an);
        return 0;
    }
    if (!strcmp(cmd, "fly")) return cmd_fly(&d, &o);
    if (!strcmp(cmd, "autotrim")) {
        static Design out;
        TrimSuggestion ts;
        suggest_trim(&d, o.group, &o.env, 0, &ts, &out);
        printf("%s\n", ts.msg);
        if (argc >= 4 && argv[3][0] != '-') design_save(&out, argv[3]);
        return ts.ok ? 0 : 1;
    }
    if (!strcmp(cmd, "bench")) return cmd_bench(&d);
    if (!strcmp(cmd, "plans") && argc >= 4) {
        int n = export_plans(&d, argv[3], &o.env);
        printf("wrote %d files to %s\n", n, argv[3]);
        return n > 0 ? 0 : 1;
    }
    if (!strcmp(cmd, "render") && argc >= 4) {
        return scene_render_design_ppm(&d, argv[3], 1280, 800) ? 0 : 1;
    }
    if (!strcmp(cmd, "save") && argc >= 4) {
        return design_save(&d, argv[3]) ? 0 : 1;
    }
    fprintf(stderr, "unknown command %s\n", cmd);
    return 1;
}
