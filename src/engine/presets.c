/*
 * presets.c - built-in designs.
 *
 * Scale: the 747 / orbiter pair uses one common scale (1:78) so the models
 * look right together: 747 span 59.6 m -> 764 mm, orbiter span 23.8 m ->
 * 305 mm.  Following the conversation, the carrier's lifting features are
 * "exaggerated" (more wing area, camber, dihedral and tail) for payload.
 */
#include "presets.h"
#include "assembly.h"
#include "materials.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define IN 25.4

static const char *k_names[] = {"NASA Orbiter (balsa)",
                                "747 Shuttle Carrier (balsa)",
                                "747 + Orbiter stack (timer release)",
                                "747 + Orbiter stack (airflow trigger)",
                                "Kids' first glider (balsa, PVA, clay)",
                                "NASA Orbiter (cedar)",
                                "Construction paper dart",
                                "3D printed LW-PLA glider",
                                "Foam & carbon glider"};
static const char *k_files[] = {"orbiter_balsa.glider", "carrier747_balsa.glider", "stack_747_orbiter.glider",
                                "stack_747_orbiter_trigger.glider",
                                "kids_glider.glider",   "orbiter_cedar.glider",    "paper_dart.glider",
                                "printed_lwpla.glider", "foam_carbon.glider"};

const char *preset_name(PresetId id) { return (id >= 0 && id < PRESET_COUNT) ? k_names[id] : "?"; }
const char *preset_file(PresetId id) { return (id >= 0 && id < PRESET_COUNT) ? k_files[id] : "design.glider"; }

static void setname(Part *p, const char *name, const char *group) {
    snprintf(p->name, sizeof p->name, "%s", name);
    snprintf(p->group, sizeof p->group, "%s", group);
}

static int join(Design *d, const char *name, int a, int b, JointStyle st, const char *adh) {
    JointDef j = joint_default(a, b, st);
    snprintf(j.name, sizeof j.name, "%s", name);
    snprintf(j.adh, sizeof j.adh, "%s", adh);
    return design_add_joint(d, &j);
}

/* ----------------------------------------------------------- orbiter */
static void build_orbiter(Design *d, int cedar) {
    const char *G = "Orbiter";
    design_init(d, cedar ? "NASA Orbiter (cedar)" : "NASA Orbiter (balsa)");
    snprintf(d->author, sizeof d->author, "GliderLab preset");
    snprintf(d->notes, sizeof d->notes,
             "Space Shuttle orbiter profile glider at 1:78. Double-delta sheet wing with reflexed elevons, "
             "profile fuselage, nose clay. Magnets in the belly let it ride the 747.");
    const char *wood_l = cedar ? "cedar" : "balsa_light";
    const char *wood_m = cedar ? "cedar" : "balsa_medium";
    const char *glue = cedar ? "epoxy" : "aliphatic";

    Part f = part_default_body(BK_PROFILE);
    setname(&f, "Orbiter fuselage", G);
    f.b.length = 470;
    f.b.height = 60;
    f.b.width = cedar ? 1.0 / 32 * IN : 1.0 / 16 * IN;
    snprintf(f.b.mat, sizeof f.b.mat, "%s", wood_m);
    if (!cedar) snprintf(f.b.mat, sizeof f.b.mat, "balsa_light");
    f.b.nose_blunt = 0.6;
    body_apply_profile(&f.b, PROF_ORBITER);
    if (!cedar) {
        f.color = 0xF2F2EE;  /* white orbiter */
        f.color2 = 0x222222; /* black tiles */
        f.b.stripe_z = 0;
        f.b.stripe_h = 0.16;
    }
    int fi = design_add_part(d, &f);

    Part w = part_default_surface(ROLE_WING);
    setname(&w, "Orbiter wing", G);
    if (!cedar) {
        w.color = 0xF2F2EE;
        w.color2 = 0x1E1E1E;
    }
    w.pos[0] = 110;
    w.pos[2] = 0;
    surface_apply_template(&w.s, WT_DOUBLE_DELTA, 305, 300);
    snprintf(w.s.mat, sizeof w.s.mat, "%s", wood_l);
    w.s.sheet_t = cedar ? 1.0 / 32 * IN : 1.0 / 16 * IN;
    w.s.af = AF_FLAT_PLATE;
    w.s.le = EDGE_ROUNDED;
    w.s.te = EDGE_AIRFOILED;
    w.s.incidence = 0;
    w.s.flap_chord = 0.22;
    w.s.flap_defl = -9.5; /* reflex (up elevons) for tailless pitch trim */
    w.s.flap_from = 0.25;
    w.s.flap_to = 1.0;
    w.s.cj = CJ_BRACE;
    snprintf(w.s.cj_adh, sizeof w.s.cj_adh, "%s", glue);
    int wi = design_add_part(d, &w);

    Part v = part_default_surface(ROLE_FIN);
    setname(&v, "Orbiter fin", G);
    v.pos[0] = 335;
    v.pos[2] = 60;
    v.s.root_chord = 115;
    v.s.npanels = 1;
    v.s.panel[0] = (Panel){80, 45, 45, 0, 0};
    snprintf(v.s.mat, sizeof v.s.mat, "%s", wood_l);
    v.s.sheet_t = cedar ? 1.0 / 32 * IN : 1.0 / 20 * IN;
    if (!cedar) v.color = v.color2 = 0xF2F2EE;
    int vi = design_add_part(d, &v);

    Part c = part_default_ballast();
    setname(&c, "Orbiter nose clay", G);
    c.pos[0] = 14;
    c.pos[2] = 22;
    c.bl.grams = cedar ? 0.5 : 0.2;
    int ci = design_add_part(d, &c);

    join(d, "Orbiter wing mount", fi, wi, JS_SADDLE, glue);
    join(d, "Orbiter fin mount", fi, vi, JS_BUTT, glue);
    join(d, "Orbiter nose clay", fi, ci, JS_LAP, "tape");
    d->hook_part = fi;
    d->hook[0] = 215;
    d->hook[2] = 0;
}

/* ----------------------------------------------------------- 747 */
static void build_carrier(Design *d) {
    const char *G = "747";
    design_init(d, "747 Shuttle Carrier (balsa)");
    snprintf(d->author, sizeof d->author, "GliderLab preset");
    snprintf(d->notes, sizeof d->notes,
             "Boeing 747 SCA profile glider at 1:78 with exaggerated lift: cambered wing, 8 deg dihedral, "
             "oversize stabiliser. The cradle carries magnets for the orbiter.");
    Part f = part_default_body(BK_PROFILE);
    setname(&f, "747 fuselage", G);
    f.b.length = 900;
    f.b.height = 100;
    f.b.width = 3.0 / 32 * IN;
    snprintf(f.b.mat, sizeof f.b.mat, "balsa_light");
    f.b.nose_blunt = 0.7;
    body_apply_profile(&f.b, PROF_747);
    f.color = 0xE8EEF2;  /* NASA SCA white */
    f.color2 = 0x1F4E9A; /* blue cheat line */
    f.b.stripe_z = 0.42;
    f.b.stripe_h = 0.05;
    int fi = design_add_part(d, &f);

    Part w = part_default_surface(ROLE_WING);
    setname(&w, "747 wing", G);
    w.pos[0] = 350;
    w.pos[2] = 14;
    surface_apply_template(&w.s, WT_747, 800, 240);
    for (int k = 0; k < w.s.npanels; k++) w.s.panel[k].dihedral = 8;
    snprintf(w.s.mat, sizeof w.s.mat, "balsa_light");
    w.s.sheet_t = 3.0 / 32 * IN;
    w.s.af = AF_CAMBERED_PLATE;
    w.s.camber_pct = 4;
    w.s.le = EDGE_ROUNDED;
    w.s.te = EDGE_AIRFOILED;
    w.s.incidence = 2.0;
    w.s.cj = CJ_BRACE;
    snprintf(w.s.cj_adh, sizeof w.s.cj_adh, "aliphatic");
    w.color = 0xD8DDE2;
    w.color2 = 0xC8CDD2;
    int wi = design_add_part(d, &w);

    Part h = part_default_surface(ROLE_HSTAB);
    setname(&h, "747 stabiliser", G);
    h.color = h.color2 = 0xD8DDE2;
    h.pos[0] = 760;
    h.pos[2] = 62;
    h.s.root_chord = 95;
    h.s.npanels = 1;
    h.s.panel[0] = (Panel){158, 40, 35, 7, 0};
    snprintf(h.s.mat, sizeof h.s.mat, "balsa_light");
    h.s.sheet_t = 1.0 / 16 * IN;
    h.s.incidence = -2.0;
    h.s.flap_chord = 0.3;
    h.s.flap_defl = 0;
    h.s.cj = CJ_CONTINUOUS; /* one-piece stab through a fuselage slot */
    int hi = design_add_part(d, &h);

    Part v = part_default_surface(ROLE_FIN);
    setname(&v, "747 fin", G);
    v.pos[0] = 700;
    v.pos[2] = 78;
    v.s.root_chord = 170;
    v.s.npanels = 1;
    v.s.panel[0] = (Panel){135, 65, 45, 0, 0};
    snprintf(v.s.mat, sizeof v.s.mat, "balsa_light");
    v.s.sheet_t = 1.0 / 16 * IN;
    v.color = v.color2 = 0xE8EEF2;
    int vi = design_add_part(d, &v);

    Part cr = part_default_body(BK_STICK);
    setname(&cr, "747 cradle", G);
    cr.b.length = 80;
    cr.b.width = 1.0 / 4 * IN;
    cr.b.height = 38;
    cr.pos[0] = 455;
    cr.pos[2] = 80 + 38;
    snprintf(cr.b.mat, sizeof cr.b.mat, "balsa_hard");
    int ci = design_add_part(d, &cr);

    Part c = part_default_ballast();
    setname(&c, "747 nose clay", G);
    c.pos[0] = 22;
    c.pos[2] = 40;
    c.bl.grams = 0.5;
    int bi = design_add_part(d, &c);

    join(d, "747 wing slot", fi, wi, JS_SLOT, "aliphatic");
    join(d, "747 stab slot", fi, hi, JS_SLOT, "aliphatic");
    join(d, "747 fin mount", fi, vi, JS_BUTT, "aliphatic");
    join(d, "747 cradle mount", fi, ci, JS_BUTT, "epoxy");
    join(d, "747 nose clay", fi, bi, JS_LAP, "tape");
    d->hook_part = fi;
    d->hook[0] = 400;
    d->hook[2] = 0;
}

static void build_stack(Design *d, int trigger) {
    Design orb;
    build_orbiter(&orb, 0);
    build_carrier(d);
    snprintf(d->name, sizeof d->name, "747 + Orbiter stack (%s)", trigger ? "airflow trigger" : "timer release");
    snprintf(d->notes, sizeof d->notes,
             "The orbiter rides the 747 on two pairs of 3/16x1/16in N42 magnets. %s",
             trigger ? "A spring-loaded airfoil trigger on the orbiter's back levers the magnets apart above a set "
                       "airspeed (armed at tow release)."
                     : "A viscous timer started at tow release fires a rubber kicker that pushes the magnets apart.");
    /* put the orbiter's CG over the cradle, belly on the cradle top */
    Assembly *as = calloc(1, sizeof(Assembly));
    double ocg = 250;
    if (as) {
        assembly_build(as, &orb, NULL);
        ocg = -as->cg.x * 1e3;
        free(as);
    }
    int cradle = design_find_part(d, "747 cradle");
    double cradle_x = d->parts[cradle].pos[0] + 0.5 * d->parts[cradle].b.length;
    double top = d->parts[cradle].pos[2];
    double dx = cradle_x - ocg + 6, dz = top;
    int base = d->nparts;
    design_merge(d, &orb, "Orbiter", dx, 0, dz);
    /* the orbiter flies at a slightly higher incidence than the carrier, like the real SCA mount */
    int ow = design_find_part(d, "Orbiter wing");
    d->parts[ow].s.incidence = 2.0;
    int of = design_find_part(d, "Orbiter fuselage");
    JointDef j = joint_default(cradle, of, JS_MAGNET);
    snprintf(j.name, sizeof j.name, "Orbiter magnets");
    snprintf(j.adh, sizeof j.adh, "epoxy");
    j.auto_geom = 0;
    j.pos[0] = cradle_x;
    j.pos[1] = 0;
    j.pos[2] = top;
    j.normal[2] = 1;
    j.axis[0] = 1;
    j.bond_len = 60;
    j.bond_w = 6;
    snprintf(j.mag_grade, sizeof j.mag_grade, "N42");
    j.mag_dia = 3.0 / 16 * IN;
    j.mag_thick = 1.0 / 16 * IN;
    j.mag_pairs = 2;
    j.mag_spacing = 60;
    j.cover_a = 0.3;
    j.cover_b = 0.7;
    j.friction = 0.3;
    j.peg_shear = 3.0;
    if (trigger) {
        Part t = part_default_surface(ROLE_TRIGGER);
        setname(&t, "Release trigger", "Orbiter");
        t.pos[0] = cradle_x - 40;
        t.pos[2] = top + 62;
        t.s.mirror = 1;
        t.s.root_chord = 30;
        t.s.panel[0] = (Panel){28, 30, 0, 0, 0};
        t.s.incidence = 10;
        snprintf(t.s.mat, sizeof t.s.mat, "balsa_light");
        t.s.sheet_t = 1.0 / 32 * IN;
        int ti = design_add_part(d, &t);
        join(d, "Trigger pivot", of, ti, JS_BUTT, "ca");
        j.rel = REL_AERO_TRIGGER;
        j.trig_part = ti;
        j.trig_arm = 30;
        j.lever_arm = 3;
        j.spring_preload = 0.45; /* trips ~45% above the stack's trim speed */
        j.trig_kicker = 1;
        j.push_force = 6.0;
    } else {
        j.rel = REL_TIMER;
        j.timer_s = 2.0;
        j.push_force = 6.0;
    }
    design_add_joint(d, &j);
    (void)base;
}

/* ----------------------------------------------------------- kids */
static void build_kids(Design *d) {
    const char *G = "Glider";
    design_init(d, "Kids' first glider");
    snprintf(d->author, sizeof d->author, "GliderLab preset");
    snprintf(d->notes, sizeof d->notes,
             "Child-friendly: rectangular wing and tail slot into a pre-cut profile fuselage; white PVA glue; "
             "modelling clay nose weight. No knives needed if parts are pre-cut.");
    Part f = part_default_body(BK_PROFILE);
    setname(&f, "Fuselage", G);
    f.b.length = 300;
    f.b.height = 28;
    f.b.width = 1.0 / 8 * IN;
    snprintf(f.b.mat, sizeof f.b.mat, "balsa_medium");
    body_apply_profile(&f.b, PROF_GENERIC);
    int fi = design_add_part(d, &f);

    Part w = part_default_surface(ROLE_WING);
    setname(&w, "Wing", G);
    w.pos[0] = 70;
    w.pos[2] = 0;
    surface_apply_template(&w.s, WT_RECT, 320, 70);
    w.s.panel[0].dihedral = 7;
    w.s.sheet_t = 1.0 / 16 * IN;
    snprintf(w.s.mat, sizeof w.s.mat, "balsa_light");
    w.s.incidence = 1.5;
    w.s.cj = CJ_CONTINUOUS;
    w.s.le = EDGE_ROUNDED;
    w.s.te = EDGE_ROUNDED;
    int wi = design_add_part(d, &w);

    Part h = part_default_surface(ROLE_HSTAB);
    setname(&h, "Stabilizer", G);
    h.pos[0] = 245;
    h.pos[2] = 0;
    surface_apply_template(&h.s, WT_RECT, 140, 45);
    h.s.panel[0].dihedral = 0;
    h.s.sheet_t = 1.0 / 20 * IN;
    snprintf(h.s.mat, sizeof h.s.mat, "balsa_light");
    h.s.cj = CJ_CONTINUOUS;
    h.s.incidence = 0;
    h.s.le = EDGE_ROUNDED;
    h.s.te = EDGE_ROUNDED;
    int hi = design_add_part(d, &h);

    Part v = part_default_surface(ROLE_FIN);
    setname(&v, "Fin", G);
    v.pos[0] = 250;
    v.pos[2] = 0;
    v.s.root_chord = 45;
    v.s.panel[0] = (Panel){45, 28, 30, 0, 0};
    v.s.sheet_t = 1.0 / 20 * IN;
    snprintf(v.s.mat, sizeof v.s.mat, "balsa_light");
    v.s.le = EDGE_ROUNDED;
    v.s.te = EDGE_ROUNDED;
    int vi = design_add_part(d, &v);

    Part c = part_default_ballast();
    setname(&c, "Nose clay", G);
    c.pos[0] = 10;
    c.pos[2] = -18;
    c.bl.grams = 2.0;
    int ci = design_add_part(d, &c);

    join(d, "Wing slot", fi, wi, JS_SLOT, "pva");
    join(d, "Stab slot", fi, hi, JS_SLOT, "pva");
    join(d, "Fin tab", fi, vi, JS_BUTT, "pva");
    join(d, "Clay", fi, ci, JS_LAP, "tape");
    d->hook_part = fi;
    d->hook[0] = 60;
    d->hook[2] = -22;
}

/* ----------------------------------------------------------- paper */
static void build_paper(Design *d) {
    const char *G = "Paper";
    design_init(d, "Construction paper dart");
    snprintf(d->author, sizeof d->author, "GliderLab preset");
    snprintf(d->notes, sizeof d->notes,
             "One sheet of construction paper folded into a dart: double-layer delta wing, folded keel, tape "
             "across the top, paper clip on the nose and a little up-elevator folded into the trailing edge.");
    Part k = part_default_body(BK_PROFILE);
    setname(&k, "Keel", G);
    k.b.length = 230;
    k.b.height = 28;
    k.b.width = 0.5;
    snprintf(k.b.mat, sizeof k.b.mat, "construction_paper");
    k.b.nose_blunt = 0.1;
    body_apply_profile(&k.b, PROF_DART);
    int ki = design_add_part(d, &k);

    Part w = part_default_surface(ROLE_WING);
    setname(&w, "Paper wing", G);
    w.pos[0] = 20;
    w.pos[2] = 0;
    surface_apply_template(&w.s, WT_DELTA, 190, 210);
    w.s.panel[0].dihedral = 4;
    w.s.st = ST_FOLDED_PAPER;
    w.s.layers = 2;
    w.s.sheet_t = 0.25;
    snprintf(w.s.mat, sizeof w.s.mat, "construction_paper");
    w.s.le = EDGE_ROUNDED;
    w.s.te = EDGE_SQUARE;
    w.s.cj = CJ_CONTINUOUS;
    w.s.flap_chord = 0.12;
    w.s.flap_defl = -15;
    w.s.flap_from = 0.3;
    w.s.flap_to = 1.0;
    int wi = design_add_part(d, &w);

    Part c = part_default_ballast();
    setname(&c, "Paper clip", G);
    snprintf(c.bl.item, sizeof c.bl.item, "paperclip_jumbo");
    c.bl.count = 3;
    c.pos[0] = 12;
    c.pos[2] = -4;
    int ci = design_add_part(d, &c);
    join(d, "Keel fold", ki, wi, JS_FOLD, "none");
    join(d, "Clip", ki, ci, JS_LAP, "none");
    d->hook_part = ki;
    d->hook[0] = 70;
    d->hook[2] = -10;
}

/* ----------------------------------------------------------- printed */
static void build_printed(Design *d) {
    const char *G = "Printed";
    design_init(d, "3D printed LW-PLA glider");
    snprintf(d->author, sizeof d->author, "GliderLab preset");
    snprintf(d->notes, sizeof d->notes,
             "Single-wall (0.45 mm) LW-PLA wing with a flat-bottom section, printed PLA pod. Parts bonded with CA - "
             "PVA will not bond printed plastic.");
    Part f = part_default_body(BK_LOFT);
    setname(&f, "Pod", G);
    f.b.length = 420;
    f.b.width = 26;
    f.b.height = 30;
    f.b.nose_len = 0.2;
    f.b.tail_len = 0.55;
    f.b.nose_blunt = 0.6;
    f.b.st = BS_PRINTED;
    f.b.wall = 0.6;
    f.b.infill = 0;
    snprintf(f.b.mat, sizeof f.b.mat, "lw_pla");
    f.pos[2] = 0;
    int fi = design_add_part(d, &f);

    Part w = part_default_surface(ROLE_WING);
    setname(&w, "Printed wing", G);
    w.pos[0] = 135;
    w.pos[2] = 15;
    surface_apply_template(&w.s, WT_TAPERED, 700, 115);
    w.s.panel[0].dihedral = 5;
    w.s.st = ST_PRINTED;
    w.s.af = AF_FLAT_BOTTOM;
    w.s.thick_pct = 8;
    w.s.camber_pct = 3;
    w.s.wall = 0.45;
    w.s.infill = 0;
    snprintf(w.s.mat, sizeof w.s.mat, "lw_pla");
    w.s.incidence = 1.5;
    w.s.cj = CJ_BUTT;
    snprintf(w.s.cj_adh, sizeof w.s.cj_adh, "ca");
    int wi = design_add_part(d, &w);

    Part h = part_default_surface(ROLE_HSTAB);
    setname(&h, "Printed stab", G);
    h.pos[0] = 360;
    h.pos[2] = 5;
    surface_apply_template(&h.s, WT_TAPERED, 240, 60);
    h.s.panel[0].dihedral = 0;
    h.s.st = ST_PRINTED;
    h.s.af = AF_SYMMETRIC;
    h.s.thick_pct = 6;
    h.s.wall = 0.45;
    h.s.infill = 0;
    h.s.incidence = -1.0;
    snprintf(h.s.mat, sizeof h.s.mat, "lw_pla");
    h.s.cj = CJ_CONTINUOUS;
    int hi = design_add_part(d, &h);

    Part v = part_default_surface(ROLE_FIN);
    setname(&v, "Printed fin", G);
    v.pos[0] = 355;
    v.pos[2] = 8;
    v.s.root_chord = 65;
    v.s.panel[0] = (Panel){70, 35, 30, 0, 0};
    v.s.st = ST_PRINTED;
    v.s.af = AF_SYMMETRIC;
    v.s.thick_pct = 6;
    v.s.wall = 0.45;
    snprintf(v.s.mat, sizeof v.s.mat, "lw_pla");
    int vi = design_add_part(d, &v);

    Part c = part_default_ballast();
    setname(&c, "Nose weight", G);
    snprintf(c.bl.item, sizeof c.bl.item, "lead");
    c.bl.grams = 12.5;
    c.pos[0] = 20;
    int ci = design_add_part(d, &c);
    join(d, "Wing saddle", fi, wi, JS_SADDLE, "ca");
    join(d, "Stab saddle", fi, hi, JS_SADDLE, "ca");
    join(d, "Fin slot", fi, vi, JS_SLOT, "ca");
    join(d, "Nose weight", fi, ci, JS_LAP, "epoxy");
    d->hook_part = fi;
    d->hook[0] = 110;
    d->hook[2] = -15;
}

/* ----------------------------------------------------------- foam */
static void build_foam(Design *d) {
    const char *G = "Foamie";
    design_init(d, "Foam & carbon glider");
    snprintf(d->author, sizeof d->author, "GliderLab preset");
    snprintf(d->notes, sizeof d->notes,
             "3 mm Depron wing and tail on a 3 mm carbon rod boom, bonded with foam-safe CA. Try switching to "
             "regular CA or hot glue to see why materials must match the adhesive.");
    Part f = part_default_body(BK_STICK);
    setname(&f, "Carbon boom", G);
    f.b.length = 480;
    f.b.width = 3;
    f.b.height = 3;
    snprintf(f.b.mat, sizeof f.b.mat, "carbon_rod");
    int fi = design_add_part(d, &f);

    Part p = part_default_body(BK_STICK);
    setname(&p, "Wing pylon", G);
    p.b.length = 120;
    p.b.width = 3;
    p.b.height = 12;
    p.pos[0] = 30;
    p.pos[2] = 12;
    snprintf(p.b.mat, sizeof p.b.mat, "depron");
    int pi = design_add_part(d, &p);

    Part w = part_default_surface(ROLE_WING);
    setname(&w, "Depron wing", G);
    w.pos[0] = 70;
    w.pos[2] = 12;
    surface_apply_template(&w.s, WT_POLYHEDRAL, 760, 130);
    w.s.st = ST_SHEET;
    w.s.af = AF_CAMBERED_PLATE;
    w.s.camber_pct = 4;
    w.s.sheet_t = 3;
    snprintf(w.s.mat, sizeof w.s.mat, "depron");
    w.s.incidence = 2;
    w.s.le = EDGE_ROUNDED;
    w.s.te = EDGE_AIRFOILED;
    w.s.cj = CJ_TAPE_WRAP;
    snprintf(w.s.cj_adh, sizeof w.s.cj_adh, "ca_foamsafe");
    int wi = design_add_part(d, &w);

    Part h = part_default_surface(ROLE_HSTAB);
    setname(&h, "Depron stab", G);
    h.pos[0] = 410;
    h.pos[2] = 0;
    surface_apply_template(&h.s, WT_TAPERED, 260, 70);
    h.s.panel[0].dihedral = 0;
    h.s.sheet_t = 3;
    snprintf(h.s.mat, sizeof h.s.mat, "depron");
    h.s.cj = CJ_CONTINUOUS;
    h.s.incidence = 1.75;
    int hi = design_add_part(d, &h);

    Part v = part_default_surface(ROLE_FIN);
    setname(&v, "Depron fin", G);
    v.pos[0] = 415;
    v.pos[2] = 0;
    v.s.root_chord = 70;
    v.s.panel[0] = (Panel){80, 40, 30, 0, 0};
    v.s.sheet_t = 3;
    snprintf(v.s.mat, sizeof v.s.mat, "depron");
    int vi = design_add_part(d, &v);

    Part c = part_default_ballast();
    setname(&c, "Nose lead", G);
    snprintf(c.bl.item, sizeof c.bl.item, "lead");
    c.bl.grams = 12;
    c.pos[0] = 5;
    c.pos[2] = -2;
    int ci = design_add_part(d, &c);
    join(d, "Pylon", fi, pi, JS_SLOT, "ca_foamsafe");
    join(d, "Wing on pylon", pi, wi, JS_SADDLE, "uhu_por");
    join(d, "Stab", fi, hi, JS_SADDLE, "ca_foamsafe");
    join(d, "Fin", fi, vi, JS_BUTT, "ca_foamsafe");
    join(d, "Lead", fi, ci, JS_LAP, "epoxy");
    d->hook_part = fi;
    d->hook[0] = 95;
    d->hook[2] = -3;
}

void preset_build(PresetId id, Design *d) {
    switch (id) {
    case PRESET_ORBITER: build_orbiter(d, 0); break;
    case PRESET_CARRIER: build_carrier(d); break;
    case PRESET_STACK: build_stack(d, 0); break;
    case PRESET_STACK_TRIGGER: build_stack(d, 1); break;
    case PRESET_KIDS: build_kids(d); break;
    case PRESET_CEDAR_ORBITER: build_orbiter(d, 1); break;
    case PRESET_PAPER: build_paper(d); break;
    case PRESET_PRINTED: build_printed(d); break;
    case PRESET_FOAM: build_foam(d); break;
    default: build_kids(d); break;
    }
}
