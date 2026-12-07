/*
 * design.c - design model helpers, templates and the .glider text format.
 */
#include "design.h"
#include "materials.h"
#include "../core/gmath.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

/* ------------------------------------------------------------------ names */
static const char *k_partkind[] = {"surface", "body", "ballast"};
static const char *k_role[] = {"wing", "hstab", "fin", "canard", "winglet", "trigger"};
static const char *k_af[] = {"flat_plate", "cambered_plate", "flat_bottom", "symmetric", "undercamber", "reflex"};
static const char *k_st[] = {"sheet", "solid", "built_up", "printed", "folded_paper"};
static const char *k_edge[] = {"square", "rounded", "airfoiled"};
static const char *k_cj[] = {"butt", "brace", "tape_wrap", "continuous"};
static const char *k_bk[] = {"stick", "profile", "loft", "tube"};
static const char *k_bs[] = {"solid", "hollow", "printed"};
static const char *k_js[] = {"butt", "saddle", "slot", "lap", "magnet", "fold"};
static const char *k_rel[] = {"none", "aero_trigger", "timer", "manual", "timer_trigger"};
static const char *k_ctr[] = {"magnet", "steel"};
static const char *k_prof[] = {"Generic glider", "NASA orbiter", "Boeing 747", "Paper dart keel"};
static const char *k_wt[] = {"Rectangular", "Tapered", "Swept", "Delta", "Double delta (orbiter)",
                             "Elliptical", "Polyhedral", "747 swept"};

const char *partkind_name(PartKind k) { return (k >= 0 && k < PK_COUNT) ? k_partkind[k] : "?"; }
const char *role_name(SurfRole r) { return (r >= 0 && r < ROLE_COUNT) ? k_role[r] : "?"; }
const char *airfoil_name(AirfoilType a) { return (a >= 0 && a < AF_COUNT) ? k_af[a] : "?"; }
const char *struct_name(StructKind s) { return (s >= 0 && s < ST_COUNT) ? k_st[s] : "?"; }
const char *edge_name(EdgeFinish e) { return (e >= 0 && e < EDGE_COUNT) ? k_edge[e] : "?"; }
const char *cj_name(CenterJointKind c) { return (c >= 0 && c < CJ_COUNT) ? k_cj[c] : "?"; }
const char *bodykind_name(BodyKind k) { return (k >= 0 && k < BK_COUNT) ? k_bk[k] : "?"; }
const char *bodystruct_name(BodyStruct s) { return (s >= 0 && s < BS_COUNT) ? k_bs[s] : "?"; }
const char *jstyle_name(JointStyle s) { return (s >= 0 && s < JS_COUNT) ? k_js[s] : "?"; }
const char *release_name(ReleaseKind r) { return (r >= 0 && r < REL_COUNT) ? k_rel[r] : "?"; }
const char *profile_template_name(ProfileTemplate t) { return (t >= 0 && t < PROF_COUNT) ? k_prof[t] : "?"; }
const char *wing_template_name(WingTemplate t) { return (t >= 0 && t < WT_COUNT) ? k_wt[t] : "?"; }

static int lookup(const char *const *tab, int n, const char *s) {
    for (int i = 0; i < n; i++)
        if (!strcmp(tab[i], s)) return i;
    return -1;
}

/* ------------------------------------------------------------ construction */
void design_init(Design *d, const char *name) {
    memset(d, 0, sizeof *d);
    snprintf(d->name, sizeof d->name, "%s", name ? name : "Untitled glider");
    d->hook_part = -1;
}

int design_find_part(const Design *d, const char *name) {
    for (int i = 0; i < d->nparts; i++)
        if (!strcmp(d->parts[i].name, name)) return i;
    return -1;
}

void design_unique_name(const Design *d, char *name, int cap) {
    if (design_find_part(d, name) < 0) return;
    char base[NAME_LEN];
    snprintf(base, sizeof base, "%s", name);
    /* strip trailing " N" */
    char *sp = strrchr(base, ' ');
    if (sp && isdigit((unsigned char)sp[1])) *sp = 0;
    for (int n = 2; n < 1000; n++) {
        char tmp[NAME_LEN + 8];
        snprintf(tmp, sizeof tmp, "%.*s %d", NAME_LEN - 6, base, n);
        if (design_find_part(d, tmp) < 0) {
            snprintf(name, cap, "%s", tmp);
            return;
        }
    }
}

int design_add_part(Design *d, const Part *p) {
    if (d->nparts >= MAX_PARTS) return -1;
    Part *np = &d->parts[d->nparts];
    *np = *p;
    design_unique_name(d, np->name, NAME_LEN);
    return d->nparts++;
}

void design_remove_part(Design *d, int idx) {
    if (idx < 0 || idx >= d->nparts) return;
    for (int j = d->njoints - 1; j >= 0; j--)
        if (d->joints[j].a == idx || d->joints[j].b == idx) design_remove_joint(d, j);
    for (int i = idx; i < d->nparts - 1; i++) d->parts[i] = d->parts[i + 1];
    d->nparts--;
    for (int j = 0; j < d->njoints; j++) {
        JointDef *jd = &d->joints[j];
        if (jd->a > idx) jd->a--;
        if (jd->b > idx) jd->b--;
        if (jd->trig_part == idx) jd->trig_part = -1;
        else if (jd->trig_part > idx) jd->trig_part--;
    }
    if (d->hook_part == idx) d->hook_part = -1;
    else if (d->hook_part > idx) d->hook_part--;
}

int design_add_joint(Design *d, const JointDef *j) {
    if (d->njoints >= MAX_JOINTS) return -1;
    d->joints[d->njoints] = *j;
    return d->njoints++;
}

void design_remove_joint(Design *d, int idx) {
    if (idx < 0 || idx >= d->njoints) return;
    for (int i = idx; i < d->njoints - 1; i++) d->joints[i] = d->joints[i + 1];
    d->njoints--;
}

int design_group_list(const Design *d, char groups[][NAME_LEN], int max) {
    int n = 0;
    for (int i = 0; i < d->nparts; i++) {
        int found = 0;
        for (int g = 0; g < n; g++)
            if (!strcmp(groups[g], d->parts[i].group)) found = 1;
        if (!found && n < max) snprintf(groups[n++], NAME_LEN, "%s", d->parts[i].group);
    }
    return n;
}

Part part_default_surface(SurfRole role) {
    Part p;
    memset(&p, 0, sizeof p);
    p.kind = PK_SURFACE;
    snprintf(p.group, sizeof p.group, "Glider");
    SurfaceDef *s = &p.s;
    s->role = role;
    s->mirror = 1;
    s->af = AF_FLAT_PLATE;
    s->thick_pct = 4;
    s->camber_pct = 0;
    s->st = ST_SHEET;
    snprintf(s->mat, sizeof s->mat, "balsa_light");
    snprintf(s->cover, sizeof s->cover, "tissue");
    snprintf(s->spar_mat, sizeof s->spar_mat, "balsa_hard");
    s->sheet_t = 1.0 / 16 * 25.4;
    s->layers = 1;
    s->rib_spacing = 40;
    s->spar_w = 3;
    s->spar_h = 3;
    s->wall = 0.4;
    s->infill = 8;
    s->le = EDGE_ROUNDED;
    s->te = EDGE_AIRFOILED;
    s->flap_from = 0.0;
    s->flap_to = 1.0;
    s->cj = CJ_BUTT;
    snprintf(s->cj_adh, sizeof s->cj_adh, "pva");
    switch (role) {
    case ROLE_WING:
        snprintf(p.name, sizeof p.name, "Wing");
        surface_apply_template(s, WT_TAPERED, 400, 80);
        s->incidence = 1.5;
        break;
    case ROLE_HSTAB:
        snprintf(p.name, sizeof p.name, "Stabilizer");
        surface_apply_template(s, WT_TAPERED, 160, 50);
        s->sheet_t = 1.0 / 20 * 25.4;
        s->panel[0].dihedral = 0;
        break;
    case ROLE_FIN:
        snprintf(p.name, sizeof p.name, "Fin");
        s->mirror = 0;
        s->roll = 90;
        s->root_chord = 55;
        s->npanels = 1;
        s->panel[0] = (Panel){60, 30, 35, 0, 0};
        s->sheet_t = 1.0 / 20 * 25.4;
        break;
    case ROLE_CANARD:
        snprintf(p.name, sizeof p.name, "Canard");
        surface_apply_template(s, WT_RECT, 140, 35);
        break;
    case ROLE_WINGLET:
        snprintf(p.name, sizeof p.name, "Winglet");
        s->roll = 75;
        s->root_chord = 40;
        s->npanels = 1;
        s->panel[0] = (Panel){30, 20, 30, 0, 0};
        s->sheet_t = 0.8;
        break;
    case ROLE_TRIGGER:
        snprintf(p.name, sizeof p.name, "Release trigger");
        s->mirror = 0;
        s->root_chord = 25;
        s->npanels = 1;
        s->panel[0] = (Panel){20, 25, 0, 0, 0};
        s->sheet_t = 0.8;
        s->incidence = 8;
        s->mirror = 1;
        break;
    default: break;
    }
    return p;
}

Part part_default_body(BodyKind kind) {
    Part p;
    memset(&p, 0, sizeof p);
    p.kind = PK_BODY;
    snprintf(p.group, sizeof p.group, "Glider");
    snprintf(p.name, sizeof p.name, "Fuselage");
    BodyDef *b = &p.b;
    b->kind = kind;
    b->length = 300;
    b->width = 6;
    b->height = 9;
    b->nose_len = 0.2;
    b->tail_len = 0.4;
    b->nose_blunt = 0.5;
    b->st = BS_SOLID;
    b->wall = 1.0;
    b->infill = 10;
    snprintf(b->mat, sizeof b->mat, "balsa_medium");
    if (kind == BK_PROFILE) {
        b->width = 1.0 / 8 * 25.4;
        b->height = 40;
        body_apply_profile(b, PROF_GENERIC);
    } else if (kind == BK_LOFT) {
        b->width = 30;
        b->height = 35;
        snprintf(b->mat, sizeof b->mat, "lw_pla");
        b->st = BS_PRINTED;
        b->wall = 0.5;
    } else if (kind == BK_TUBE) {
        b->width = 12;
        b->height = 12;
        b->st = BS_HOLLOW;
        b->wall = 0.25;
        snprintf(b->mat, sizeof b->mat, "construction_paper");
    }
    return p;
}

Part part_default_ballast(void) {
    Part p;
    memset(&p, 0, sizeof p);
    p.kind = PK_BALLAST;
    snprintf(p.group, sizeof p.group, "Glider");
    snprintf(p.name, sizeof p.name, "Nose ballast");
    snprintf(p.bl.item, sizeof p.bl.item, "clay");
    p.bl.grams = 2.0;
    p.bl.count = 1;
    return p;
}

JointDef joint_default(int a, int b, JointStyle style) {
    JointDef j;
    memset(&j, 0, sizeof j);
    snprintf(j.name, sizeof j.name, "Joint");
    j.a = a;
    j.b = b;
    j.style = style;
    j.auto_geom = 1;
    snprintf(j.adh, sizeof j.adh, style == JS_MAGNET ? "epoxy" : "pva");
    j.normal[2] = 1;
    j.axis[0] = 1;
    snprintf(j.mag_grade, sizeof j.mag_grade, "N42");
    j.mag_dia = 6.35;
    j.mag_thick = 3.175;
    j.mag_pairs = 2;
    j.mag_spacing = 60;
    j.cover_a = 0.5;
    j.cover_b = 0.5;
    j.counter = CTR_MAGNET;
    j.steel_thick = 1.0;
    j.friction = 0.25;
    j.peg_shear = 3.0;
    j.rel = REL_NONE;
    j.trig_part = -1;
    j.trig_arm = 25;
    j.lever_arm = 8;
    j.spring_preload = 10;
    j.trig_kicker = 1;
    j.timer_s = 2.0;
    j.push_force = 5.0;
    return j;
}

/* --------------------------------------------------------------- templates */
typedef struct { double x, z; } P2;

static const P2 prof_generic[] = {{0.00, 0.00}, {1.00, 0.00}, {1.00, -0.22}, {0.40, -0.30}, {0.16, -0.85},
                                  {0.04, -1.00}, {0.00, -0.70}};
/* Space Shuttle orbiter side view (z = 0 at the belly, where the delta wing sits) */
static const P2 prof_orbiter[] = {{0.000, 0.30}, {0.020, 0.50}, {0.050, 0.64}, {0.100, 0.77}, {0.140, 0.90},
                                  {0.180, 0.97}, {0.250, 1.00}, {0.800, 1.00}, {0.860, 1.05}, {0.960, 1.02},
                                  {1.000, 0.86}, {1.000, 0.40}, {0.975, 0.24}, {1.000, 0.10}, {0.990, 0.00},
                                  {0.100, 0.00}, {0.050, 0.05}, {0.015, 0.15}};
/* Boeing 747 side view with the upper-deck hump (z = 0 at the belly) */
static const P2 prof_747[] = {{0.000, 0.40}, {0.010, 0.56}, {0.030, 0.72}, {0.060, 0.88}, {0.100, 0.97},
                              {0.160, 1.00}, {0.240, 0.98}, {0.300, 0.84}, {0.360, 0.80}, {0.800, 0.80},
                              {1.000, 0.76}, {1.000, 0.62}, {0.900, 0.48}, {0.780, 0.16}, {0.700, 0.00},
                              {0.150, 0.00}, {0.060, 0.06}, {0.020, 0.20}};
static const P2 prof_dart[] = {{0.00, 0.00}, {1.00, 0.00}, {1.00, -1.00}, {0.70, -0.90}};

void body_apply_profile(BodyDef *b, ProfileTemplate t) {
    const P2 *src;
    int n;
    switch (t) {
    case PROF_ORBITER: src = prof_orbiter; n = (int)(sizeof prof_orbiter / sizeof *src); break;
    case PROF_747: src = prof_747; n = (int)(sizeof prof_747 / sizeof *src); break;
    case PROF_DART: src = prof_dart; n = (int)(sizeof prof_dart / sizeof *src); break;
    default: src = prof_generic; n = (int)(sizeof prof_generic / sizeof *src); break;
    }
    if (n > MAX_PROFILE) n = MAX_PROFILE;
    b->nprof = n;
    for (int i = 0; i < n; i++) {
        b->prof_x[i] = src[i].x * b->length;
        b->prof_z[i] = src[i].z * b->height;
    }
}

static double sweep_for_straight_te(double dc, double span) { return atan2(dc, span) * RAD2DEG; }

void surface_apply_template(SurfaceDef *s, WingTemplate t, double span_mm, double cr) {
    double S = span_mm * 0.5; /* semispan for mirrored surfaces */
    if (!s->mirror) S = span_mm;
    s->root_chord = cr;
    memset(s->panel, 0, sizeof s->panel);
    switch (t) {
    case WT_RECT:
        s->npanels = 1;
        s->panel[0] = (Panel){S, cr, 0, 6, 0};
        break;
    case WT_TAPERED: {
        double tip = 0.6 * cr;
        s->npanels = 1;
        s->panel[0] = (Panel){S, tip, atan2(0.25 * (cr - tip), S) * RAD2DEG, 6, -1.0};
        break;
    }
    case WT_SWEPT: {
        double tip = 0.5 * cr;
        s->npanels = 1;
        s->panel[0] = (Panel){S, tip, 30, 3, -1.5};
        break;
    }
    case WT_DELTA: {
        double tip = 0.12 * cr;
        s->npanels = 1;
        s->panel[0] = (Panel){S, tip, sweep_for_straight_te(cr - tip, S), 2, 0};
        break;
    }
    case WT_DOUBLE_DELTA: {
        /* Space Shuttle: 81/45 deg double delta, straight trailing edge */
        double s1 = 0.20 * S;
        double c1 = cr - s1 * tan(78 * DEG2RAD);
        if (c1 < 0.3 * cr) c1 = 0.3 * cr;
        double tip = c1 - (S - s1) * tan(45 * DEG2RAD);
        if (tip < 0.08 * cr) tip = 0.08 * cr;
        s->npanels = 2;
        s->panel[0] = (Panel){s1, c1, sweep_for_straight_te(cr - c1, s1), 3, 0};
        s->panel[1] = (Panel){S - s1, tip, sweep_for_straight_te(c1 - tip, S - s1), 3, 0};
        break;
    }
    case WT_ELLIPTICAL: {
        const double ys[] = {0.4, 0.7, 0.9, 1.0};
        double prev_y = 0, prev_c = cr;
        s->npanels = 4;
        for (int i = 0; i < 4; i++) {
            double y = ys[i] * S;
            double c = cr * sqrt(fmax(0.0225, 1 - ys[i] * ys[i]));
            double dy = y - prev_y;
            s->panel[i] = (Panel){dy, c, atan2(0.25 * (prev_c - c), dy) * RAD2DEG, 4, 0};
            prev_y = y;
            prev_c = c;
        }
        break;
    }
    case WT_POLYHEDRAL: {
        double tip = 0.7 * cr;
        s->npanels = 2;
        s->panel[0] = (Panel){0.6 * S, cr, 0, 3, 0};
        s->panel[1] = (Panel){0.4 * S, tip, atan2(0.25 * (cr - tip), 0.4 * S) * RAD2DEG, 12, -1.5};
        break;
    }
    case WT_747: {
        /* 747: inboard "yehudi" panel with unswept trailing edge, 37.5 deg swept outer panel */
        double s1 = 0.33 * S;
        double c1 = cr - s1 * tan(40 * DEG2RAD);
        double tip = 0.27 * cr;
        s->npanels = 2;
        s->panel[0] = (Panel){s1, c1, 40, 7, 0};
        s->panel[1] = (Panel){S - s1, tip, 38, 7, -2};
        break;
    }
    default: break;
    }
}

double surface_semispan(const SurfaceDef *s) {
    double y = 0;
    for (int i = 0; i < s->npanels; i++) y += s->panel[i].span * cos(s->panel[i].dihedral * DEG2RAD);
    return y;
}

double surface_area(const SurfaceDef *s) {
    double a = 0, c0 = s->root_chord;
    for (int i = 0; i < s->npanels; i++) {
        a += 0.5 * (c0 + s->panel[i].tip_chord) * s->panel[i].span;
        c0 = s->panel[i].tip_chord;
    }
    return s->mirror ? 2 * a : a;
}

void design_scale(Design *d, double f, const char *group) {
    for (int i = 0; i < d->nparts; i++) {
        Part *p = &d->parts[i];
        if (group && strcmp(p->group, group)) continue;
        for (int k = 0; k < 3; k++) p->pos[k] *= f;
        if (p->kind == PK_SURFACE) {
            p->s.root_chord *= f;
            for (int k = 0; k < p->s.npanels; k++) {
                p->s.panel[k].span *= f;
                p->s.panel[k].tip_chord *= f;
            }
            p->s.rib_spacing *= f;
        } else if (p->kind == PK_BODY) {
            p->b.length *= f;
            p->b.height *= f;
            if (p->b.kind != BK_PROFILE) p->b.width *= f;
            for (int k = 0; k < p->b.nprof; k++) {
                p->b.prof_x[k] *= f;
                p->b.prof_z[k] *= f;
            }
        } else if (p->kind == PK_BALLAST) {
            /* ballast is re-trimmed by the builder; scale clay with volume */
            if (p->bl.grams > 0) p->bl.grams *= f * f * f;
        }
        p->measured_g = 0; /* a scaled part has not been weighed */
    }
    for (int j = 0; j < d->njoints; j++) {
        JointDef *jd = &d->joints[j];
        if (group && (jd->a < 0 || strcmp(d->parts[jd->a].group, group))) continue;
        for (int k = 0; k < 3; k++) jd->pos[k] *= f;
        jd->mag_spacing *= f;
        jd->trig_arm *= f;
        jd->lever_arm *= f;
        if (!jd->auto_geom) {
            jd->bond_len *= f;
        }
    }
    if (d->hook_part >= 0 && (!group || !strcmp(d->parts[d->hook_part].group, group)))
        for (int k = 0; k < 3; k++) d->hook[k] *= f;
}

/* ---------------------------------------------------------------- file IO */
typedef struct {
    char *buf;
    int cap, len;
} SB;

static void sb_printf(SB *sb, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
#include <stdarg.h>
static void sb_printf(SB *sb, const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    int room = sb->cap - sb->len;
    int n = vsnprintf(sb->buf ? sb->buf + sb->len : NULL, room > 0 ? (size_t)room : 0, fmt, ap);
    va_end(ap);
    if (n > 0) sb->len += n;
    if (sb->buf && sb->len >= sb->cap) sb->len = sb->cap - 1;
}

static void put_str(SB *sb, const char *key, const char *v) { sb_printf(sb, "  %s \"%s\"\n", key, v); }

int design_to_string(const Design *d, char *buf, int cap) {
    SB sb = {buf, cap, 0};
    if (buf && cap) buf[0] = 0;
    sb_printf(&sb, "# GliderLab design file - units: mm, degrees, grams\n");
    sb_printf(&sb, "glider \"%s\"\n", d->name);
    if (d->author[0]) sb_printf(&sb, "author \"%s\"\n", d->author);
    if (d->notes[0]) sb_printf(&sb, "notes \"%s\"\n", d->notes);
    if (d->hook_part >= 0 && d->hook_part < d->nparts)
        sb_printf(&sb, "hook \"%s\" %.2f %.2f %.2f\n", d->parts[d->hook_part].name, d->hook[0], d->hook[1],
                  d->hook[2]);
    for (int i = 0; i < d->nparts; i++) {
        const Part *p = &d->parts[i];
        sb_printf(&sb, "\npart %s \"%s\"\n", partkind_name(p->kind), p->name);
        put_str(&sb, "group", p->group);
        sb_printf(&sb, "  pos %.2f %.2f %.2f\n", p->pos[0], p->pos[1], p->pos[2]);
        if (p->measured_g > 0) sb_printf(&sb, "  measured_g %.2f\n", p->measured_g);
        if (p->color || p->color2) sb_printf(&sb, "  color %06X %06X\n", p->color & 0xFFFFFF, p->color2 & 0xFFFFFF);
        if (p->kind == PK_SURFACE) {
            const SurfaceDef *s = &p->s;
            sb_printf(&sb, "  role %s\n  mirror %d\n  roll %.2f\n  incidence %.2f\n  root_chord %.2f\n",
                      role_name(s->role), s->mirror, s->roll, s->incidence, s->root_chord);
            for (int k = 0; k < s->npanels; k++)
                sb_printf(&sb, "  panel %.2f %.2f %.2f %.2f %.2f\n", s->panel[k].span, s->panel[k].tip_chord,
                          s->panel[k].sweep, s->panel[k].dihedral, s->panel[k].twist);
            sb_printf(&sb, "  airfoil %s %.2f %.2f\n", airfoil_name(s->af), s->thick_pct, s->camber_pct);
            sb_printf(&sb, "  structure %s\n", struct_name(s->st));
            put_str(&sb, "material", s->mat);
            sb_printf(&sb, "  sheet_t %.3f\n  layers %d\n", s->sheet_t, s->layers);
            if (s->st == ST_BUILT_UP) {
                put_str(&sb, "cover", s->cover);
                put_str(&sb, "spar_mat", s->spar_mat);
                sb_printf(&sb, "  rib_spacing %.2f\n  spar %.2f %.2f\n", s->rib_spacing, s->spar_w, s->spar_h);
            }
            if (s->st == ST_PRINTED) sb_printf(&sb, "  wall %.2f\n  infill %.1f\n", s->wall, s->infill);
            sb_printf(&sb, "  edges %s %s\n", edge_name(s->le), edge_name(s->te));
            if (s->flap_chord > 0)
                sb_printf(&sb, "  flap %.3f %.2f %.2f %.3f %.3f\n", s->flap_chord, s->flap_defl, s->flap_diff,
                          s->flap_from, s->flap_to);
            if (s->mirror) sb_printf(&sb, "  center_joint %s %s\n", cj_name(s->cj), s->cj_adh);
            if (s->decor_gsm > 0) sb_printf(&sb, "  decor_gsm %.2f\n", s->decor_gsm);
        } else if (p->kind == PK_BODY) {
            const BodyDef *b = &p->b;
            sb_printf(&sb, "  body %s\n  size %.2f %.2f %.2f\n", bodykind_name(b->kind), b->length, b->width,
                      b->height);
            sb_printf(&sb, "  shape %.3f %.3f %.3f\n", b->nose_len, b->tail_len, b->nose_blunt);
            sb_printf(&sb, "  build %s\n", bodystruct_name(b->st));
            put_str(&sb, "material", b->mat);
            sb_printf(&sb, "  wall %.2f\n  infill %.1f\n", b->wall, b->infill);
            if (b->kind == BK_PROFILE) {
                sb_printf(&sb, "  outline");
                for (int k = 0; k < b->nprof; k++) sb_printf(&sb, " %.2f %.2f", b->prof_x[k], b->prof_z[k]);
                sb_printf(&sb, "\n");
            }
            if (b->decor_gsm > 0) sb_printf(&sb, "  decor_gsm %.2f\n", b->decor_gsm);
            if (b->stripe_h > 0) sb_printf(&sb, "  stripe %.3f %.3f\n", b->stripe_z, b->stripe_h);
        } else if (p->kind == PK_BALLAST) {
            sb_printf(&sb, "  item %s %d %.2f\n", p->bl.item, p->bl.count, p->bl.grams);
        }
        sb_printf(&sb, "end\n");
    }
    for (int j = 0; j < d->njoints; j++) {
        const JointDef *jd = &d->joints[j];
        if (jd->a < 0 || jd->b < 0 || jd->a >= d->nparts || jd->b >= d->nparts) continue;
        sb_printf(&sb, "\njoint \"%s\"\n", jd->name);
        sb_printf(&sb, "  parts \"%s\" \"%s\"\n", d->parts[jd->a].name, d->parts[jd->b].name);
        sb_printf(&sb, "  style %s\n", jstyle_name(jd->style));
        sb_printf(&sb, "  adhesive %s\n", jd->adh);
        if (!jd->auto_geom) {
            sb_printf(&sb, "  at %.2f %.2f %.2f\n", jd->pos[0], jd->pos[1], jd->pos[2]);
            sb_printf(&sb, "  normal %.4f %.4f %.4f\n", jd->normal[0], jd->normal[1], jd->normal[2]);
            sb_printf(&sb, "  axis %.4f %.4f %.4f\n", jd->axis[0], jd->axis[1], jd->axis[2]);
            sb_printf(&sb, "  bond %.2f %.2f\n", jd->bond_len, jd->bond_w);
        }
        if (jd->style == JS_MAGNET) {
            sb_printf(&sb, "  magnet %s %.3f %.3f %d %.2f\n", jd->mag_grade, jd->mag_dia, jd->mag_thick,
                      jd->mag_pairs, jd->mag_spacing);
            sb_printf(&sb, "  cover %.3f %.3f\n", jd->cover_a, jd->cover_b);
            sb_printf(&sb, "  counterpart %s %.3f\n", k_ctr[jd->counter], jd->steel_thick);
            if (jd->measured_pull_g > 0) sb_printf(&sb, "  measured_pull_g %.1f\n", jd->measured_pull_g);
            sb_printf(&sb, "  friction %.3f\n  pegs %.3f\n", jd->friction, jd->peg_shear);
            sb_printf(&sb, "  release %s\n", release_name(jd->rel));
            if (jd->trig_part >= 0 && jd->trig_part < d->nparts)
                sb_printf(&sb, "  trigger \"%s\" %.2f %.2f %.2f %d\n", d->parts[jd->trig_part].name, jd->trig_arm,
                          jd->lever_arm, jd->spring_preload, jd->trig_kicker);
            sb_printf(&sb, "  timer %.2f %.2f\n", jd->timer_s, jd->push_force);
        }
        sb_printf(&sb, "end\n");
    }
    return sb.len;
}

int design_save(const Design *d, const char *path) {
    int n = design_to_string(d, NULL, 0) + 16;
    char *buf = malloc((size_t)n);
    if (!buf) return 0;
    design_to_string(d, buf, n);
    FILE *f = fopen(path, "w");
    if (!f) {
        free(buf);
        return 0;
    }
    fputs(buf, f);
    fclose(f);
    free(buf);
    return 1;
}

/* ---- tokenizer ---- */
typedef struct {
    const char *p;
    int line;
} Lex;

/* Reads next token on the current line into tok; returns 0 at end of line. */
static int lex_tok(Lex *lx, char *tok, int cap) {
    while (*lx->p == ' ' || *lx->p == '\t' || *lx->p == '\r') lx->p++;
    if (*lx->p == '#') {
        while (*lx->p && *lx->p != '\n') lx->p++;
    }
    if (!*lx->p || *lx->p == '\n') return 0;
    int n = 0;
    if (*lx->p == '"') {
        lx->p++;
        while (*lx->p && *lx->p != '"' && *lx->p != '\n') {
            if (n < cap - 1) tok[n++] = *lx->p;
            lx->p++;
        }
        if (*lx->p == '"') lx->p++;
    } else {
        while (*lx->p && !isspace((unsigned char)*lx->p)) {
            if (n < cap - 1) tok[n++] = *lx->p;
            lx->p++;
        }
    }
    tok[n] = 0;
    return 1;
}
static void lex_next_line(Lex *lx) {
    while (*lx->p && *lx->p != '\n') lx->p++;
    if (*lx->p == '\n') {
        lx->p++;
        lx->line++;
    }
}
static double lex_num(Lex *lx) {
    char t[64];
    if (!lex_tok(lx, t, sizeof t)) return 0;
    return atof(t);
}

typedef struct {
    char a[NAME_LEN], b[NAME_LEN], trig[NAME_LEN];
} PendingJoint;

int design_from_string(Design *d, const char *text, char *err, int errcap) {
    design_init(d, "Untitled glider");
    Lex lx = {text, 1};
    char tok[256];
    char hookname[NAME_LEN] = {0};
    PendingJoint pend[MAX_JOINTS];
    memset(pend, 0, sizeof pend);
    Part *cp = NULL;
    JointDef *cj = NULL;
    int have_pos = 0;
    if (err && errcap) err[0] = 0;
    while (*lx.p) {
        if (!lex_tok(&lx, tok, sizeof tok)) {
            lex_next_line(&lx);
            continue;
        }
        if (!strcmp(tok, "glider")) {
            lex_tok(&lx, d->name, sizeof d->name);
        } else if (!strcmp(tok, "author")) {
            lex_tok(&lx, d->author, sizeof d->author);
        } else if (!strcmp(tok, "notes")) {
            lex_tok(&lx, d->notes, sizeof d->notes);
        } else if (!strcmp(tok, "hook")) {
            lex_tok(&lx, hookname, sizeof hookname);
            d->hook[0] = lex_num(&lx);
            d->hook[1] = lex_num(&lx);
            d->hook[2] = lex_num(&lx);
        } else if (!strcmp(tok, "part")) {
            char kind[32], name[NAME_LEN];
            lex_tok(&lx, kind, sizeof kind);
            lex_tok(&lx, name, sizeof name);
            int k = lookup(k_partkind, PK_COUNT, kind);
            if (k < 0 || d->nparts >= MAX_PARTS) {
                if (err) snprintf(err, errcap, "line %d: bad part kind '%s'", lx.line, kind);
                return 0;
            }
            Part p = k == PK_SURFACE ? part_default_surface(ROLE_WING)
                                     : (k == PK_BODY ? part_default_body(BK_STICK) : part_default_ballast());
            snprintf(p.name, sizeof p.name, "%s", name);
            if (k == PK_SURFACE) {
                p.s.npanels = 0;
            }
            d->parts[d->nparts] = p;
            cp = &d->parts[d->nparts++];
            cj = NULL;
            have_pos = 0;
        } else if (!strcmp(tok, "joint")) {
            if (d->njoints >= MAX_JOINTS) {
                if (err) snprintf(err, errcap, "too many joints");
                return 0;
            }
            JointDef j = joint_default(-1, -1, JS_BUTT);
            lex_tok(&lx, j.name, sizeof j.name);
            d->joints[d->njoints] = j;
            cj = &d->joints[d->njoints++];
            cp = NULL;
        } else if (!strcmp(tok, "end")) {
            cp = NULL;
            cj = NULL;
        } else if (cp) {
            SurfaceDef *s = &cp->s;
            BodyDef *b = &cp->b;
            if (!strcmp(tok, "group")) lex_tok(&lx, cp->group, sizeof cp->group);
            else if (!strcmp(tok, "pos")) {
                for (int k = 0; k < 3; k++) cp->pos[k] = lex_num(&lx);
                have_pos = 1;
            } else if (!strcmp(tok, "measured_g")) cp->measured_g = lex_num(&lx);
            else if (!strcmp(tok, "color")) {
                char c1[32] = {0}, c2[32] = {0};
                lex_tok(&lx, c1, sizeof c1);
                lex_tok(&lx, c2, sizeof c2);
                cp->color = (unsigned)strtoul(c1[0] == '#' ? c1 + 1 : c1, NULL, 16);
                cp->color2 = (unsigned)strtoul(c2[0] == '#' ? c2 + 1 : c2, NULL, 16);
            }
            /* surface */
            else if (!strcmp(tok, "role")) {
                lex_tok(&lx, tok, sizeof tok);
                int r = lookup(k_role, ROLE_COUNT, tok);
                if (r >= 0) s->role = (SurfRole)r;
            } else if (!strcmp(tok, "mirror")) s->mirror = (int)lex_num(&lx);
            else if (!strcmp(tok, "roll")) s->roll = lex_num(&lx);
            else if (!strcmp(tok, "incidence")) s->incidence = lex_num(&lx);
            else if (!strcmp(tok, "root_chord")) s->root_chord = lex_num(&lx);
            else if (!strcmp(tok, "panel")) {
                if (s->npanels < MAX_PANELS) {
                    Panel *pn = &s->panel[s->npanels++];
                    pn->span = lex_num(&lx);
                    pn->tip_chord = lex_num(&lx);
                    pn->sweep = lex_num(&lx);
                    pn->dihedral = lex_num(&lx);
                    pn->twist = lex_num(&lx);
                }
            } else if (!strcmp(tok, "airfoil")) {
                lex_tok(&lx, tok, sizeof tok);
                int a = lookup(k_af, AF_COUNT, tok);
                if (a >= 0) s->af = (AirfoilType)a;
                s->thick_pct = lex_num(&lx);
                s->camber_pct = lex_num(&lx);
            } else if (!strcmp(tok, "structure")) {
                lex_tok(&lx, tok, sizeof tok);
                int a = lookup(k_st, ST_COUNT, tok);
                if (a >= 0) s->st = (StructKind)a;
            } else if (!strcmp(tok, "material")) {
                lex_tok(&lx, tok, sizeof tok);
                if (cp->kind == PK_BODY) snprintf(b->mat, sizeof b->mat, "%.23s", tok);
                else snprintf(s->mat, sizeof s->mat, "%.23s", tok);
            } else if (!strcmp(tok, "sheet_t")) s->sheet_t = lex_num(&lx);
            else if (!strcmp(tok, "layers")) s->layers = (int)lex_num(&lx);
            else if (!strcmp(tok, "cover")) lex_tok(&lx, s->cover, sizeof s->cover);
            else if (!strcmp(tok, "spar_mat")) lex_tok(&lx, s->spar_mat, sizeof s->spar_mat);
            else if (!strcmp(tok, "rib_spacing")) s->rib_spacing = lex_num(&lx);
            else if (!strcmp(tok, "spar")) {
                s->spar_w = lex_num(&lx);
                s->spar_h = lex_num(&lx);
            } else if (!strcmp(tok, "wall")) {
                double v = lex_num(&lx);
                if (cp->kind == PK_BODY) b->wall = v;
                else s->wall = v;
            } else if (!strcmp(tok, "infill")) {
                double v = lex_num(&lx);
                if (cp->kind == PK_BODY) b->infill = v;
                else s->infill = v;
            } else if (!strcmp(tok, "edges")) {
                lex_tok(&lx, tok, sizeof tok);
                int e = lookup(k_edge, EDGE_COUNT, tok);
                if (e >= 0) s->le = (EdgeFinish)e;
                lex_tok(&lx, tok, sizeof tok);
                e = lookup(k_edge, EDGE_COUNT, tok);
                if (e >= 0) s->te = (EdgeFinish)e;
            } else if (!strcmp(tok, "flap")) {
                s->flap_chord = lex_num(&lx);
                s->flap_defl = lex_num(&lx);
                s->flap_diff = lex_num(&lx);
                s->flap_from = lex_num(&lx);
                s->flap_to = lex_num(&lx);
            } else if (!strcmp(tok, "center_joint")) {
                lex_tok(&lx, tok, sizeof tok);
                int c = lookup(k_cj, CJ_COUNT, tok);
                if (c >= 0) s->cj = (CenterJointKind)c;
                lex_tok(&lx, s->cj_adh, sizeof s->cj_adh);
            } else if (!strcmp(tok, "decor_gsm")) {
                double v = lex_num(&lx);
                if (cp->kind == PK_BODY) b->decor_gsm = v;
                else s->decor_gsm = v;
            }
            /* body */
            else if (!strcmp(tok, "body")) {
                lex_tok(&lx, tok, sizeof tok);
                int k = lookup(k_bk, BK_COUNT, tok);
                if (k >= 0) b->kind = (BodyKind)k;
            } else if (!strcmp(tok, "size")) {
                b->length = lex_num(&lx);
                b->width = lex_num(&lx);
                b->height = lex_num(&lx);
            } else if (!strcmp(tok, "shape")) {
                b->nose_len = lex_num(&lx);
                b->tail_len = lex_num(&lx);
                b->nose_blunt = lex_num(&lx);
            } else if (!strcmp(tok, "stripe")) {
                b->stripe_z = lex_num(&lx);
                b->stripe_h = lex_num(&lx);
            } else if (!strcmp(tok, "build")) {
                lex_tok(&lx, tok, sizeof tok);
                int k = lookup(k_bs, BS_COUNT, tok);
                if (k >= 0) b->st = (BodyStruct)k;
            } else if (!strcmp(tok, "outline")) {
                b->nprof = 0;
                char t1[64];
                while (b->nprof < MAX_PROFILE && lex_tok(&lx, t1, sizeof t1)) {
                    b->prof_x[b->nprof] = atof(t1);
                    b->prof_z[b->nprof] = lex_num(&lx);
                    b->nprof++;
                }
            }
            /* ballast */
            else if (!strcmp(tok, "item")) {
                lex_tok(&lx, cp->bl.item, sizeof cp->bl.item);
                cp->bl.count = (int)lex_num(&lx);
                cp->bl.grams = lex_num(&lx);
            } else {
                if (err) snprintf(err, errcap, "line %d: unknown part key '%s'", lx.line, tok);
                return 0;
            }
        } else if (cj) {
            PendingJoint *pj = &pend[cj - d->joints];
            if (!strcmp(tok, "parts")) {
                lex_tok(&lx, pj->a, sizeof pj->a);
                lex_tok(&lx, pj->b, sizeof pj->b);
            } else if (!strcmp(tok, "style")) {
                lex_tok(&lx, tok, sizeof tok);
                int s = lookup(k_js, JS_COUNT, tok);
                if (s >= 0) cj->style = (JointStyle)s;
            } else if (!strcmp(tok, "adhesive")) lex_tok(&lx, cj->adh, sizeof cj->adh);
            else if (!strcmp(tok, "at")) {
                for (int k = 0; k < 3; k++) cj->pos[k] = lex_num(&lx);
                cj->auto_geom = 0;
            } else if (!strcmp(tok, "normal")) {
                for (int k = 0; k < 3; k++) cj->normal[k] = lex_num(&lx);
            } else if (!strcmp(tok, "axis")) {
                for (int k = 0; k < 3; k++) cj->axis[k] = lex_num(&lx);
            } else if (!strcmp(tok, "bond")) {
                cj->bond_len = lex_num(&lx);
                cj->bond_w = lex_num(&lx);
            } else if (!strcmp(tok, "magnet")) {
                lex_tok(&lx, cj->mag_grade, sizeof cj->mag_grade);
                cj->mag_dia = lex_num(&lx);
                cj->mag_thick = lex_num(&lx);
                cj->mag_pairs = (int)lex_num(&lx);
                cj->mag_spacing = lex_num(&lx);
            } else if (!strcmp(tok, "cover")) {
                cj->cover_a = lex_num(&lx);
                cj->cover_b = lex_num(&lx);
            } else if (!strcmp(tok, "counterpart")) {
                lex_tok(&lx, tok, sizeof tok);
                cj->counter = !strcmp(tok, "steel") ? CTR_STEEL : CTR_MAGNET;
                cj->steel_thick = lex_num(&lx);
            } else if (!strcmp(tok, "measured_pull_g")) cj->measured_pull_g = lex_num(&lx);
            else if (!strcmp(tok, "friction")) cj->friction = lex_num(&lx);
            else if (!strcmp(tok, "pegs")) cj->peg_shear = lex_num(&lx);
            else if (!strcmp(tok, "release")) {
                lex_tok(&lx, tok, sizeof tok);
                int r = lookup(k_rel, REL_COUNT, tok);
                if (r >= 0) cj->rel = (ReleaseKind)r;
            } else if (!strcmp(tok, "trigger")) {
                lex_tok(&lx, pj->trig, sizeof pj->trig);
                cj->trig_arm = lex_num(&lx);
                cj->lever_arm = lex_num(&lx);
                cj->spring_preload = lex_num(&lx);
                {
                    char t2[16];
                    cj->trig_kicker = lex_tok(&lx, t2, sizeof t2) ? atoi(t2) : 1;
                }
            } else if (!strcmp(tok, "timer")) {
                cj->timer_s = lex_num(&lx);
                cj->push_force = lex_num(&lx);
            } else {
                if (err) snprintf(err, errcap, "line %d: unknown joint key '%s'", lx.line, tok);
                return 0;
            }
        } else {
            if (err) snprintf(err, errcap, "line %d: unexpected '%s'", lx.line, tok);
            return 0;
        }
        (void)have_pos;
        lex_next_line(&lx);
    }
    /* resolve names */
    for (int j = 0; j < d->njoints; j++) {
        JointDef *jd = &d->joints[j];
        jd->a = design_find_part(d, pend[j].a);
        jd->b = design_find_part(d, pend[j].b);
        jd->trig_part = pend[j].trig[0] ? design_find_part(d, pend[j].trig) : -1;
        if (jd->a < 0 || jd->b < 0) {
            if (err) snprintf(err, errcap, "joint '%s': unknown part '%s'", jd->name, jd->a < 0 ? pend[j].a : pend[j].b);
            return 0;
        }
        double nl = sqrt(jd->normal[0] * jd->normal[0] + jd->normal[1] * jd->normal[1] + jd->normal[2] * jd->normal[2]);
        if (nl < 1e-9) jd->normal[2] = 1;
    }
    d->hook_part = hookname[0] ? design_find_part(d, hookname) : -1;
    for (int i = 0; i < d->nparts; i++)
        if (d->parts[i].kind == PK_SURFACE && d->parts[i].s.npanels == 0) {
            if (err) snprintf(err, errcap, "surface '%s' has no panels", d->parts[i].name);
            return 0;
        }
    return 1;
}

int design_load(Design *d, const char *path, char *err, int errcap) {
    FILE *f = fopen(path, "rb");
    if (!f) {
        if (err) snprintf(err, errcap, "cannot open %s", path);
        return 0;
    }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (n < 0 || n > 4 * 1024 * 1024) {
        fclose(f);
        if (err) snprintf(err, errcap, "file too large");
        return 0;
    }
    char *buf = malloc((size_t)n + 1);
    if (!buf) {
        fclose(f);
        return 0;
    }
    size_t rd = fread(buf, 1, (size_t)n, f);
    buf[rd] = 0;
    fclose(f);
    int ok = design_from_string(d, buf, err, errcap);
    free(buf);
    return ok;
}

int design_merge(Design *dst, const Design *src, const char *group, double dx, double dy, double dz) {
    int base = dst->nparts;
    if (dst->nparts + src->nparts > MAX_PARTS || dst->njoints + src->njoints > MAX_JOINTS) return 0;
    int map[MAX_PARTS];
    for (int i = 0; i < src->nparts; i++) {
        Part p = src->parts[i];
        if (group) snprintf(p.group, sizeof p.group, "%s", group);
        p.pos[0] += dx;
        p.pos[1] += dy;
        p.pos[2] += dz;
        map[i] = design_add_part(dst, &p);
    }
    for (int j = 0; j < src->njoints; j++) {
        JointDef jd = src->joints[j];
        jd.a = map[jd.a];
        jd.b = map[jd.b];
        if (jd.trig_part >= 0) jd.trig_part = map[jd.trig_part];
        jd.pos[0] += dx;
        jd.pos[1] += dy;
        jd.pos[2] += dz;
        design_add_joint(dst, &jd);
    }
    (void)base;
    return 1;
}
