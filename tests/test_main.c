/*
 * test_main.c - GliderLab engine test suite.
 *
 * Covers numerics, materials, file format, geometry & mass properties, the
 * magnet and airfoil models, physics invariants (free fall, energy, momentum
 * through a joint failure, determinism, static joint loads), the analysis
 * pipeline on the built-in presets, plan export, the flight log and the
 * rasteriser.  Run with `make test`.
 */
#include "../src/core/gmath.h"
#include "../src/core/linalg.h"
#include "../src/engine/materials.h"
#include "../src/engine/design.h"
#include "../src/engine/geometry.h"
#include "../src/engine/airfoil.h"
#include "../src/engine/magnet.h"
#include "../src/engine/assembly.h"
#include "../src/engine/sim.h"
#include "../src/engine/analysis.h"
#include "../src/engine/presets.h"
#include "../src/engine/export.h"
#include "../src/engine/flightlog.h"
#include "../src/render/raster.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/stat.h>

static int g_fail, g_pass;
#define CHECK(cond, ...)                                                                                               \
    do {                                                                                                               \
        if (cond) g_pass++;                                                                                            \
        else {                                                                                                         \
            g_fail++;                                                                                                  \
            printf("  FAIL %s:%d: ", __FILE__, __LINE__);                                                              \
            printf(__VA_ARGS__);                                                                                       \
            printf("\n");                                                                                              \
        }                                                                                                              \
    } while (0)
#define NEAR(a, b, tol) (fabs((a) - (b)) <= (tol))

static double wall(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec * 1e-9;
}

/* ------------------------------------------------------------ numerics */
static void test_math(void) {
    printf("math & linear algebra\n");
    Quat q = quat_from_euler(0.3, -0.2, 1.1);
    double r, p, y;
    quat_to_euler(q, &r, &p, &y);
    CHECK(NEAR(r, 0.3, 1e-9) && NEAR(p, -0.2, 1e-9) && NEAR(y, 1.1, 1e-9), "euler round trip %g %g %g", r, p, y);
    /* nose-up pitch raises the nose (body x) */
    V3 nose = quat_rotate(quat_from_euler(0, 0.5, 0), v3(1, 0, 0));
    CHECK(nose.z > 0.4, "positive pitch is nose up (%g)", nose.z);
    /* right-wing-down roll lowers the right wing (-y) */
    V3 rw = quat_rotate(quat_from_euler(0.5, 0, 0), v3(0, -1, 0));
    CHECK(rw.z < -0.4, "positive roll is right wing down (%g)", rw.z);
    M3 A = m3_from_quat(q), Ai = m3_inverse(A), I3 = m3_mul(A, Ai);
    CHECK(NEAR(I3.m[0][0], 1, 1e-12) && NEAR(I3.m[0][1], 0, 1e-12), "matrix inverse");
    double M[16] = {-0.02, 0.1, 0, -9.81, -0.3, -2, 15, 0, 0.01, -5, -3, 0, 0, 0, 1, 0}, wr[4], wi[4];
    CHECK(eig_real(M, 4, wr, wi), "eig converges");
    int found_sp = 0, found_ph = 0;
    for (int i = 0; i < 4; i++) {
        if (NEAR(wr[i], -2.504624, 1e-5) && NEAR(fabs(wi[i]), 8.638210, 1e-5)) found_sp++;
        if (NEAR(wr[i], -0.005376, 1e-5) && NEAR(fabs(wi[i]), 0.429309, 1e-5)) found_ph++;
    }
    CHECK(found_sp == 2 && found_ph == 2, "eigenvalues match reference (numpy)");
    double vr[4], vi[4];
    CHECK(eigvec_complex(M, 4, wr[0], wi[0], vr, vi), "eigenvector");
    /* check A v = lambda v */
    double err = 0;
    for (int i = 0; i < 4; i++) {
        double sr = 0, si = 0;
        for (int j = 0; j < 4; j++) {
            sr += M[i * 4 + j] * vr[j];
            si += M[i * 4 + j] * vi[j];
        }
        double lr = wr[0] * vr[i] - wi[0] * vi[i], li = wr[0] * vi[i] + wi[0] * vr[i];
        err += fabs(sr - lr) + fabs(si - li);
    }
    CHECK(err < 1e-6, "A v = lambda v (err %g)", err);
}

/* ------------------------------------------------------------ materials */
static void test_materials(void) {
    printf("materials & adhesives\n");
    CHECK(mat_count() > 20, "material table populated (%d)", mat_count());
    const Material *b = mat_by_id("balsa_light"), *c = mat_by_id("cedar");
    CHECK(c->density > 3 * b->density, "cedar is much denser than light balsa");
    const char *why;
    CHECK(adhesive_compat(adh_by_id("ca"), mat_by_id("eps"), &why) == 0, "regular CA dissolves EPS foam");
    CHECK(adhesive_compat(adh_by_id("ca_foamsafe"), mat_by_id("eps"), &why) == 1, "foam-safe CA is fine on EPS");
    CHECK(adhesive_compat(adh_by_id("pva"), mat_by_id("pla"), &why) < 0.5, "PVA does not bond PLA");
    CHECK(adhesive_compat(adh_by_id("pva"), c, &why) < 1.0, "oily cedar weakens PVA bonds");
    CHECK(NEAR(mat_snap_stock(b, 1.5e-3), 1.0 / 16 * 25.4e-3, 1e-6), "snaps 1.5 mm to 1/16 in balsa");
}

/* ------------------------------------------------------------ file format */
static void test_fileformat(void) {
    printf("design file round trip (all presets)\n");
    static Design a, b;
    static char s1[200000], s2[200000];
    for (int i = 0; i < PRESET_COUNT; i++) {
        preset_build((PresetId)i, &a);
        design_to_string(&a, s1, sizeof s1);
        char err[256];
        int ok = design_from_string(&b, s1, err, sizeof err);
        CHECK(ok, "parse preset %d: %s", i, err);
        design_to_string(&b, s2, sizeof s2);
        CHECK(!strcmp(s1, s2), "preset %d re-serialises identically", i);
        CHECK(a.nparts == b.nparts && a.njoints == b.njoints, "preset %d counts", i);
    }
    char err[256];
    CHECK(!design_from_string(&b, "part wing \"x\"\n", err, sizeof err), "bad part kind rejected");
    CHECK(!design_from_string(&b, "joint \"j\"\n parts \"a\" \"b\"\nend\n", err, sizeof err), "unknown joint parts rejected");
}

/* ------------------------------------------------------------ geometry & mass */
static void test_geometry_mass(void) {
    printf("geometry & mass properties\n");
    Design d;
    design_init(&d, "plate");
    Part w = part_default_surface(ROLE_WING);
    surface_apply_template(&w.s, WT_RECT, 400, 100); /* 400 x 100 mm, 1/16 light balsa */
    w.s.panel[0].dihedral = 0;
    w.s.le = w.s.te = EDGE_SQUARE;
    w.s.cj = CJ_CONTINUOUS;
    design_add_part(&d, &w);
    CHECK(NEAR(surface_area(&d.parts[0].s), 40000, 1e-6), "rect area");
    double mac, lx, ly;
    surf_mac(&d.parts[0].s, &mac, &lx, &ly);
    CHECK(NEAR(mac, 100, 0.01) && NEAR(ly, 100, 0.5), "rect MAC = chord at quarter semispan (%g, %g)", mac, ly);
    static Assembly as;
    assembly_build(&as, &d, NULL);
    double expect = 0.4 * 0.1 * (1.0 / 16 * 0.0254) * 100.0; /* area * t * rho */
    CHECK(NEAR(as.total_mass, expect, expect * 0.01), "plate mass %g vs %g", as.total_mass, expect);
    CHECK(NEAR(-as.cg.x, 0.05, 1e-4), "plate CG at half chord (%g)", -as.cg.x);
    /* roll inertia of a thin plate about its centre: m b^2 / 12 */
    M3 I = m3_zero();
    for (int k = 0; k < as.nparts; k++)
        I = m3_add(I, m3_add(as.parts[k].I, m3_point_inertia(as.parts[k].mass, v3_sub(as.parts[k].cg, as.cg))));
    double Ixx = as.total_mass * 0.4 * 0.4 / 12;
    CHECK(NEAR(I.m[0][0], Ixx, Ixx * 0.02), "plate roll inertia %g vs %g", I.m[0][0], Ixx);
    /* measured-mass override */
    d.parts[0].measured_g = 2.0 * expect * 1e3;
    assembly_build(&as, &d, NULL);
    CHECK(NEAR(as.total_mass, 2 * expect, expect * 0.01), "measured mass override");
    /* profile fuselage mass = polygon area * thickness * rho */
    Design e;
    design_init(&e, "profile");
    Part f = part_default_body(BK_PROFILE);
    f.b.length = 300;
    f.b.height = 40;
    body_apply_profile(&f.b, PROF_ORBITER);
    design_add_part(&e, &f);
    assembly_build(&as, &e, NULL);
    double pa = fabs(poly_area(f.b.prof_x, f.b.prof_z, f.b.nprof)) * 1e-6;
    double m2 = pa * f.b.width * 1e-3 * mat_by_id(f.b.mat)->density;
    CHECK(NEAR(as.total_mass, m2, m2 * 0.01), "profile fuselage mass %g vs %g", as.total_mass, m2);
    int tri[128][3];
    int nt = poly_triangulate(f.b.prof_x, f.b.prof_z, f.b.nprof, tri, 128);
    double ta = 0;
    for (int t = 0; t < nt; t++) {
        double x[3] = {f.b.prof_x[tri[t][0]], f.b.prof_x[tri[t][1]], f.b.prof_x[tri[t][2]]};
        double z[3] = {f.b.prof_z[tri[t][0]], f.b.prof_z[tri[t][1]], f.b.prof_z[tri[t][2]]};
        ta += fabs(poly_area(x, z, 3));
    }
    CHECK(nt == f.b.nprof - 2 && NEAR(ta, pa * 1e6, 1e-6 * pa * 1e6 + 1e-6), "ear clipping covers the outline");
}

/* ------------------------------------------------------------ magnets */
static void test_magnets(void) {
    printf("magnet model\n");
    MagnetSpec m = {1.30, 6.35e-3, 3.175e-3, 0, 0};
    double f0 = magnet_force(&m, 0), f1 = magnet_force(&m, 1e-3), f5 = magnet_force(&m, 5e-3);
    CHECK(f0 > f1 && f1 > f5 && f5 > 0, "pull falls with gap");
    CHECK(f0 > 9 && f0 < 18, "1/4x1/8 N42 pair at contact ~13 N (%g)", f0);
    double far = magnet_force_exact(&m, 25e-3), dip = magnet_force_dipole(&m, 25e-3);
    CHECK(NEAR(far, dip, 0.05 * dip), "far field matches dipole (%g vs %g)", far, dip);
    CHECK(NEAR(magnet_force(&m, 2e-3), magnet_force_exact(&m, 2e-3), 0.01 * magnet_force_exact(&m, 2e-3)), "table interpolation");
    MagnetSpec s = m;
    s.steel = 1;
    s.steel_t = 50e-3; /* thick steel: image method */
    CHECK(NEAR(magnet_force_exact(&s, 1e-3), magnet_force_exact(&m, 2e-3), 0.01 * f1), "steel plate = image at twice the gap");
    MagnetSpec big = {1.30, 12.7e-3, 3.175e-3, 1, 20e-3};
    double fb = magnet_force_exact(&big, MAGNET_MIN_GAP) / G0;
    CHECK(fb > 2.5 && fb < 4.5, "1/2x1/8 N42 on steel ~3.4 kgf (%g)", fb);
}

/* ------------------------------------------------------------ airfoil */
static void test_airfoil(void) {
    printf("airfoil model\n");
    SurfaceDef s = part_default_surface(ROLE_WING).s;
    s.af = AF_FLAT_PLATE;
    AeroSurf a;
    aero_surface_setup(&a, &s, 6, 0, 0, 0.08, 30e-6);
    SectionCoeffs c0 = aero_section_eval(&a, 0, 50000, 0), c4 = aero_section_eval(&a, 4 * DEG2RAD, 50000, 0);
    SectionCoeffs cm4 = aero_section_eval(&a, -4 * DEG2RAD, 50000, 0);
    CHECK(NEAR(c0.cl, 0, 1e-9), "flat plate: no lift at zero alpha");
    CHECK(NEAR(c4.cl, -cm4.cl, 1e-9), "flat plate: antisymmetric lift");
    double slope = c4.cl / (4 * DEG2RAD);
    CHECK(slope > 3.5 && slope < 5.0, "AR 6 lift slope %g /rad (lifting line ~4.4)", slope);
    CHECK(c0.cd > 0.008 && c0.cd < 0.04, "low-Re plate drag %g", c0.cd);
    SectionCoeffs c90 = aero_section_eval(&a, M_PI / 2, 50000, 0);
    CHECK(NEAR(c90.cl, 0, 0.02) && c90.cd > 1.0 && c90.cd < 1.5, "broadside plate: Cd %g", c90.cd);
    SectionCoeffs c20 = aero_section_eval(&a, 20 * DEG2RAD, 50000, 0);
    CHECK(c20.stall > 0.9, "stalled at 20 deg");
    /* camber shifts zero lift */
    s.af = AF_CAMBERED_PLATE;
    s.camber_pct = 4;
    aero_surface_setup(&a, &s, 6, 0, 0, 0.08, 30e-6);
    CHECK(aero_section_eval(&a, 0, 50000, 0).cl > 0.2, "cambered plate lifts at zero alpha");
    /* thick smooth sections suffer below critical Re (laminar bubble) */
    s.af = AF_FLAT_BOTTOM;
    s.st = ST_SOLID;
    s.thick_pct = 12;
    s.camber_pct = 3.5;
    aero_surface_setup(&a, &s, 6, 0, 0, 0.08, 5e-6);
    double cd_lo = aero_section_eval(&a, 2 * DEG2RAD, 20000, 0).cd, cd_hi = aero_section_eval(&a, 2 * DEG2RAD, 200000, 0).cd;
    CHECK(cd_lo > 2 * cd_hi, "sub-critical Re drag rise (%g vs %g)", cd_lo, cd_hi);
    /* a square trailing edge costs drag */
    SurfaceDef q = part_default_surface(ROLE_WING).s;
    q.te = EDGE_SQUARE;
    aero_surface_setup(&a, &q, 6, 0, 0, 0.06, 30e-6);
    double cd_sq = aero_section_eval(&a, 0, 40000, 0).cd;
    q.te = EDGE_AIRFOILED;
    aero_surface_setup(&a, &q, 6, 0, 0, 0.06, 30e-6);
    double cd_sand = aero_section_eval(&a, 0, 40000, 0).cd;
    CHECK(cd_sq > cd_sand * 1.1, "sanding the trailing edge reduces drag (%g -> %g)", cd_sq, cd_sand);
    CHECK(NEAR(air_density(0, 15), 1.225, 0.002), "ISA density");
}

/* ------------------------------------------------------------ physics invariants */
static void test_physics(void) {
    printf("physics invariants\n");
    static Design d;
    static Assembly as;
    static World w;
    EnvSpec env;
    env_default(&env);
    env.turbulence = 0;
    LaunchSpec ls;
    launch_default(&ls, LAUNCH_DROP);
    ls.height = 500;
    ls.speed = 0.001;
    ls.angle = 0;

    /* free fall: a lump of lead has negligible drag for 0.5 s */
    design_init(&d, "lead");
    Part b = part_default_ballast();
    snprintf(b.bl.item, sizeof b.bl.item, "lead");
    b.bl.grams = 100;
    design_add_part(&d, &b);
    assembly_build(&as, &d, NULL);
    memset(&w, 0, sizeof w);
    world_init(&w, &as, &env, &ls, 0, 0);
    world_advance(&w, 0.5);
    double dz = 500 - w.bodies[0].pos.z;
    CHECK(NEAR(dz, 0.5 * G0 * 0.25, 0.01), "free fall distance %g", dz);
    world_free(&w);

    /* still-air glide never gains energy */
    preset_build(PRESET_KIDS, &d);
    assembly_build(&as, &d, NULL);
    double V, al, ga;
    CHECK(analyze_trim(&d, NULL, &env, &V, &al, &ga), "kids glider trims");
    launch_default(&ls, LAUNCH_DROP);
    ls.height = 100;
    memset(&w, 0, sizeof w);
    world_init(&w, &as, &env, &ls, V, al);
    double m = as.total_mass, e0 = 0.5 * m * v3_len2(w.bodies[0].vel) + m * G0 * w.bodies[0].pos.z, emax = e0;
    for (int i = 0; i < 20000; i++) {
        world_step(&w);
        double e = 0.5 * m * v3_len2(w.bodies[0].vel) + m * G0 * w.bodies[0].pos.z;
        if (e > emax) emax = e;
    }
    CHECK(emax <= e0 * 1.0005, "no energy gain in still air (%g vs %g)", emax, e0);
    double sink = -w.bodies[0].vel.z;
    CHECK(sink > 0.3 && sink < 2.0, "sensible sink rate %g m/s", sink);
    world_free(&w);

    /* determinism */
    preset_build(PRESET_STACK, &d);
    assembly_build(&as, &d, NULL);
    launch_default(&ls, LAUNCH_HIGHSTART);
    ls.hs_pull = 2.2;
    env.turbulence = 0.3;
    V3 p1, p2;
    memset(&w, 0, sizeof w);
    world_init(&w, &as, &env, &ls, 0, 0);
    world_advance(&w, 6);
    p1 = w.bodies[0].pos;
    world_free(&w);
    memset(&w, 0, sizeof w);
    world_init(&w, &as, &env, &ls, 0, 0);
    world_advance(&w, 6);
    p2 = w.bodies[0].pos;
    world_free(&w);
    CHECK(p1.x == p2.x && p1.y == p2.y && p1.z == p2.z, "bit-identical reruns");

    /* momentum is conserved when a body splits (magnet release) */
    env.turbulence = 0;
    memset(&w, 0, sizeof w);
    world_init(&w, &as, &env, &ls, 0, 0);
    int split_checked = 0;
    while (!w.finished && w.t < 12) {
        int nb = w.nbodies;
        V3 mom = v3(0, 0, 0);
        for (int i = 0; i < w.nbodies; i++)
            if (w.bodies[i].active) mom = v3_madd(mom, w.bodies[i].vel, w.bodies[i].mass);
        world_step(&w);
        if (w.nbodies > nb && !split_checked) {
            /* recompute from the pieces: momentum changes only by one step of external force */
            V3 mom2 = v3(0, 0, 0);
            double mt = 0;
            for (int i = 0; i < w.nbodies; i++)
                if (w.bodies[i].active) {
                    mom2 = v3_madd(mom2, w.bodies[i].vel, w.bodies[i].mass);
                    mt += w.bodies[i].mass;
                }
            double dv = v3_len(v3_sub(mom2, mom)) / mt;
            CHECK(dv < 0.05, "momentum through the split (dv %g m/s)", dv);
            split_checked = 1;
        }
    }
    CHECK(split_checked, "the timer released the orbiter");
    int landed = 0, intact = 1;
    for (int e = 0; e < w.nevents; e++)
        if (w.events[e].kind == EV_BREAK) intact = 0;
    for (int i = 0; i < w.nbodies; i++) landed += w.bodies[i].landed || w.finished;
    world_free(&w);
    CHECK(intact, "no structural failures in the preset flight");
    (void)landed;

    /* joint loads vanish in free fall (no aerodynamics) */
    preset_build(PRESET_KIDS, &d);
    assembly_build(&as, &d, NULL);
    memset(&w, 0, sizeof w);
    world_init_probe(&w, &as, &env);
    V3 F, M;
    static V3 FpA[MAX_SP];
    world_probe_eval(&w, v3(0, 0, 0), v3(0, 0, 0), quat_identity(), 1, &F, &M, FpA);
    int brk[MAX_SJ], nb = 0;
    world_joint_loads(&w, &w.bodies[0], 0, FpA, v3_scale(F, 1.0 / w.bodies[0].mass),
                      m3_mulv(w.bodies[0].Iinv, M), brk, &nb);
    double umax = 0;
    for (int j = 0; j < as.njoints; j++) umax = fmax(umax, w.jutil[j]);
    CHECK(umax < 1e-6, "no joint load in free fall (%g)", umax);
    /* resting on the ground at 1 g: the wing centre joint carries the half-wing weight moment only */
    world_free(&w);
}

/* ------------------------------------------------------------ analysis on presets */
static void test_analysis(void) {
    printf("analysis of the presets\n");
    static Design d;
    static Analysis an;
    EnvSpec env;
    env_default(&env);
    LaunchSpec ls;
    launch_default(&ls, LAUNCH_HAND);
    for (int i = 0; i < PRESET_COUNT; i++) {
        preset_build((PresetId)i, &d);
        analyze_design(&an, &d, NULL, &env, &ls);
        CHECK(an.ok, "preset %d analyses", i);
        CHECK(an.trimmed, "preset %d (%s) trims: %s", i, preset_name((PresetId)i), an.trim_msg);
        CHECK(an.static_margin > 0, "preset %d statically stable (%.1f%%)", i, an.static_margin);
        CHECK(an.LD > 2.5 && an.LD < 16, "preset %d glide ratio %.1f", i, an.LD);
        int unstable_osc = 0;
        for (int m = 0; m < an.nmodes; m++)
            if (an.modes[m].unstable && an.modes[m].im > 0 && an.modes[m].t_double < 2) unstable_osc = 1;
        CHECK(!unstable_osc, "preset %d has no fast oscillatory instability", i);
    }
    /* a tail-heavy glider is reported as unstable and ballast is suggested */
    preset_build(PRESET_KIDS, &d);
    int c = design_find_part(&d, "Nose clay");
    d.parts[c].bl.grams = 0;
    d.parts[c].pos[0] = 300; /* move weight to the tail */
    d.parts[c].bl.grams = 4;
    analyze_design(&an, &d, NULL, &env, &ls);
    CHECK(an.static_margin < 0 || !an.trimmed, "tail-heavy glider flagged (margin %.1f)", an.static_margin);
    CHECK(an.ballast_g > 0, "nose ballast suggested (%.1f g)", an.ballast_g);
    /* the airflow-trigger stack predicts a trip speed above trim */
    preset_build(PRESET_STACK_TRIGGER, &d);
    analyze_design(&an, &d, NULL, &env, &ls);
    CHECK(an.nrel == 1 && an.rel[0].v_trigger > an.V, "trigger trips above trim speed (%.1f > %.1f)", an.rel[0].v_trigger, an.V);
    CHECK(an.rel[0].calib_grams > 0.5 && an.rel[0].calib_grams < 10, "bench calibration weight %.1f g", an.rel[0].calib_grams);
    /* cedar version is heavier and flies faster */
    static Analysis an2;
    preset_build(PRESET_ORBITER, &d);
    analyze_design(&an, &d, NULL, &env, &ls);
    preset_build(PRESET_CEDAR_ORBITER, &d);
    analyze_design(&an2, &d, NULL, &env, &ls);
    CHECK(an2.mass_g > an.mass_g * 1.3, "cedar orbiter heavier (%.1f vs %.1f g)", an2.mass_g, an.mass_g);
}

/* ------------------------------------------------------------ export & log */
static void test_export(void) {
    printf("plans export & flight log\n");
    static Design d;
    EnvSpec env;
    env_default(&env);
    char dir[] = "/tmp/gliderlab_test_XXXXXX";
    if (!mkdtemp(dir)) {
        CHECK(0, "mkdtemp");
        return;
    }
    preset_build(PRESET_PRINTED, &d);
    int n = export_plans(&d, dir, &env);
    CHECK(n == 9, "printed glider exports 9 files (%d)", n);
    char path[512];
    snprintf(path, sizeof path, "%s/3d_printed_lw_pla_glider_templates.svg", dir);
    FILE *f = fopen(path, "r");
    CHECK(f != NULL, "svg written");
    if (f) {
        static char buf[400000];
        size_t len = fread(buf, 1, sizeof buf - 1, f);
        buf[len] = 0;
        fclose(f);
        CHECK(strstr(buf, "<svg") && strstr(buf, "</svg>") && strstr(buf, "100 mm"), "svg is complete with a scale bar");
    }
    snprintf(path, sizeof path, "%s/3d_printed_lw_pla_glider_pod.stl", dir);
    struct stat st;
    CHECK(stat(path, &st) == 0 && st.st_size > 84 && (st.st_size - 84) % 50 == 0, "binary STL size consistent");
    snprintf(path, sizeof path, "%s/3d_printed_lw_pla_glider_build_sheet.md", dir);
    CHECK(stat(path, &st) == 0 && st.st_size > 1000, "build sheet written");
    /* flight log */
    FlightRecord r;
    memset(&r, 0, sizeof r);
    snprintf(r.date, sizeof r.date, "2024-01-01 10:00");
    snprintf(r.design, sizeof r.design, "Test glider");
    r.challenge = CH_DURATION;
    r.score = 12.5;
    r.nb = 2;
    snprintf(r.body[0], sizeof r.body[0], "747");
    r.time_aloft[0] = 12.5;
    r.distance[0] = 80;
    snprintf(r.body[1], sizeof r.body[1], "Orbiter");
    r.time_aloft[1] = 10;
    r.distance[1] = 70;
    snprintf(path, sizeof path, "%s/log.txt", dir);
    flightlog_append(path, &r);
    flightlog_append(path, &r);
    FlightRecord out[4];
    int k = flightlog_load(path, out, 4);
    CHECK(k == 2 && out[1].nb == 2 && NEAR(out[1].time_aloft[1], 10, 1e-6) && !strcmp(out[1].body[1], "Orbiter") &&
              out[1].challenge == CH_DURATION,
          "flight log round trip");
}

/* ------------------------------------------------------------ rasteriser */
static void test_raster(void) {
    printf("rasteriser\n");
    Framebuffer fb;
    fb_init(&fb, 64, 48);
    fb_clear(&fb, 0);
    fb_clear_depth(&fb);
    Camera c;
    memset(&c, 0, sizeof c);
    c.ortho = 1;
    c.ortho_scale = 1;
    camera_setup(&c, f3(0, 0, 5), f3(0, 0, 0), f3(0, 1, 0), 0, 0, 64, 48);
    /* two triangles sharing a diagonal, blended: every pixel must be covered exactly once */
    float hw = 64.0f / 48.0f;
    RVert a = {f3(-hw, -1, 0), 0xFFFFFF}, b = {f3(hw, -1, 0), 0xFFFFFF}, cc = {f3(hw, 1, 0), 0xFFFFFF}, d = {f3(-hw, 1, 0), 0xFFFFFF};
    raster_triangle(&fb, &c, &a, &b, &cc, RF_BLEND, 100, 0);
    raster_triangle(&fb, &c, &a, &cc, &d, RF_BLEND, 100, 0);
    int once = 0, other = 0;
    uint32_t expect = blend(0, 0xFFFFFF, 100);
    for (int i = 0; i < 64 * 48; i++) {
        if (fb.px[i] == expect) once++;
        else other++;
    }
    CHECK(other == 0, "shared edge covered exactly once (%d pixels differ)", other);
    fb_free(&fb);
}

/* ------------------------------------------------------------ end-to-end flights */
static void test_flights(void) {
    printf("end-to-end flights\n");
    static Design d;
    static Assembly as;
    static World w;
    EnvSpec env;
    env_default(&env);
    /* the conversation's goal: the orbiter releases mid-flight and both glide down intact */
    for (int pi = 0; pi < 2; pi++) {
        PresetId id = pi == 0 ? PRESET_STACK : PRESET_STACK_TRIGGER;
        preset_build(id, &d);
        int ok = 0, n = 0;
        for (unsigned seed = 1; seed <= 4; seed++) {
            env.seed = seed;
            LaunchSpec ls;
            launch_default(&ls, LAUNCH_HIGHSTART);
            ls.hs_pull = 2.4;
            assembly_build(&as, &d, NULL);
            memset(&w, 0, sizeof w);
            world_init(&w, &as, &env, &ls, 0, 0);
            while (!w.finished) world_step(&w);
            FlightRecord r;
            flight_summarize(&w, &d, CH_RELEASE, 0, 0, &r);
            if (r.score > 0 && r.release_alt > 5) ok++;
            n++;
            world_free(&w);
        }
        CHECK(ok >= 3, "%s: clean mid-air release in %d/%d gusty flights", preset_name(id), ok, n);
    }
    /* a hand-launched paper dart survives its own landing */
    preset_build(PRESET_PAPER, &d);
    assembly_build(&as, &d, NULL);
    LaunchSpec ls;
    launch_default(&ls, LAUNCH_HAND);
    ls.speed = 7;
    ls.angle = 0;
    env.seed = 1;
    memset(&w, 0, sizeof w);
    world_init(&w, &as, &env, &ls, 0, 0);
    while (!w.finished) world_step(&w);
    int broke = 0;
    for (int e = 0; e < w.nevents; e++)
        if (w.events[e].kind == EV_BREAK) broke = 1;
    double dist = hypot(w.bodies[0].pos.x, w.bodies[0].pos.y);
    CHECK(!broke && dist > 8 && dist < 25, "paper dart glides %.1f m from shoulder height intact", dist);
    world_free(&w);
    /* a catapult launch pulls the glider off the band at realistic speed and keeps the taped clay */
    preset_build(PRESET_KIDS, &d);
    assembly_build(&as, &d, NULL);
    launch_default(&ls, LAUNCH_CATAPULT);
    ls.stretch = 0.15;
    memset(&w, 0, sizeof w);
    world_init(&w, &as, &env, &ls, 0, 0);
    double vmax = 0;
    for (int i = 0; i < 400; i++) {
        world_step(&w);
        vmax = fmax(vmax, v3_len(w.bodies[0].vel));
    }
    broke = 0;
    for (int e = 0; e < w.nevents; e++)
        if (w.events[e].kind == EV_BREAK) broke = 1;
    CHECK(vmax > 10 && vmax < 30 && !broke, "catapult launch %.1f m/s, airframe intact", vmax);
    world_free(&w);
}

/* ------------------------------------------------------------ performance */
static void test_performance(void) {
    printf("performance\n");
    static Design d;
    static Assembly as;
    static World w;
    preset_build(PRESET_STACK, &d);
    assembly_build(&as, &d, NULL);
    EnvSpec env;
    env_default(&env);
    LaunchSpec ls;
    launch_default(&ls, LAUNCH_DROP);
    ls.height = 300;
    memset(&w, 0, sizeof w);
    world_init(&w, &as, &env, &ls, 6, 0.05);
    double t0 = wall();
    for (int i = 0; i < 4000; i++) world_step(&w);
    double s = wall() - t0;
    double rt = 4000 * w.dt / s;
    printf("  stack: %.1f us per 0.5 ms physics step (%.1fx real time)\n", s / 4000 * 1e6, rt);
    CHECK(rt > 3, "physics faster than 3x real time (%.1fx)", rt);
    world_free(&w);
}

int main(void) {
    materials_init();
    test_math();
    test_materials();
    test_fileformat();
    test_geometry_mass();
    test_magnets();
    test_airfoil();
    test_physics();
    test_analysis();
    test_export();
    test_raster();
    test_flights();
    test_performance();
    printf("\n%d checks passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
