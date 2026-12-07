/*
 * workshop.c - the design workshop: 3D/orthographic workbench view, part and
 * joint lists, property editors and the live analysis panel.
 */
#include "app.h"
#include "../engine/geometry.h"
#include "../engine/materials.h"
#include "../engine/presets.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LEFT_W 262
#define RIGHT_W 350
#define BOTTOM_H 262

void app_open_modal(App *a, ModalKind m);

/* ------------------------------------------------------------ camera */
void workshop_reset_camera(App *a) {
    Assembly *tmp = calloc(1, sizeof(Assembly));
    if (!tmp) return;
    assembly_build(tmp, &a->design, NULL);
    /* frame all collision spheres */
    V3 lo = v3(1e9, 1e9, 1e9), hi = v3(-1e9, -1e9, -1e9);
    for (int i = 0; i < tmp->ncoll; i++) {
        V3 p = tmp->coll[i].p;
        lo = v3(fmin(lo.x, p.x), fmin(lo.y, p.y), fmin(lo.z, p.z));
        hi = v3(fmax(hi.x, p.x), fmax(hi.y, p.y), fmax(hi.z, p.z));
    }
    if (tmp->ncoll == 0) {
        lo = v3(-0.2, -0.2, -0.05);
        hi = v3(0.2, 0.2, 0.05);
    }
    a->cam_target = v3_scale(v3_add(lo, hi), 0.5);
    a->cam_dist = (float)(v3_len(v3_sub(hi, lo)) * 1.1 + 0.12);
    a->cam_yaw = (float)(35 * DEG2RAD);
    a->cam_pitch = (float)(24 * DEG2RAD);
    free(tmp);
}

static void setup_camera(App *a, Rect v) {
    Camera *c = &a->ws_cam;
    memset(c, 0, sizeof *c);
    c->fov_y = 0.75f;
    c->znear = 0.005f;
    V3 t = a->cam_target;
    F3 target = f3((float)t.x, (float)t.y, (float)t.z);
    F3 eye, up = f3(0, 0, 1);
    float d = a->cam_dist;
    switch (a->view) {
    case VIEW_TOP:
        c->ortho = 1;
        eye = f3(target.x, target.y, target.z + 5);
        up = f3(1, 0, 0);
        break;
    case VIEW_SIDE:
        c->ortho = 1;
        eye = f3(target.x, target.y + 5, target.z);
        break;
    case VIEW_FRONT:
        c->ortho = 1;
        eye = f3(target.x + 5, target.y, target.z);
        break;
    default:
        eye = f3(target.x + d * cosf(a->cam_pitch) * cosf(a->cam_yaw), target.y + d * cosf(a->cam_pitch) * sinf(a->cam_yaw),
                 target.z + d * sinf(a->cam_pitch));
        break;
    }
    c->ortho_scale = d * 0.42f;
    camera_setup(c, eye, target, up, v.x, v.y, v.w, v.h);
}

/* ------------------------------------------------------------ parts */
static int group_main_body(const Design *d, const char *group) {
    int best = -1;
    for (int i = 0; i < d->nparts; i++) {
        const Part *p = &d->parts[i];
        if (p->kind != PK_BODY || strcmp(p->group, group)) continue;
        if (best < 0 || p->b.length > d->parts[best].b.length) best = i;
    }
    return best;
}

void workshop_add_part(App *a, int kind, int role) {
    Design *d = &a->design;
    char group[NAME_LEN] = "Glider";
    if (a->sel_part >= 0 && a->sel_part < d->nparts) snprintf(group, sizeof group, "%s", d->parts[a->sel_part].group);
    else if (d->nparts > 0) snprintf(group, sizeof group, "%s", d->parts[0].group);
    int body = group_main_body(d, group);
    double L = body >= 0 ? d->parts[body].b.length : 300;
    double bx = body >= 0 ? d->parts[body].pos[0] : 0, bz = body >= 0 ? d->parts[body].pos[2] : 0;
    double top = bz;
    if (body >= 0 && d->parts[body].b.kind == BK_PROFILE) {
        double zmax = -1e9;
        for (int i = 0; i < d->parts[body].b.nprof; i++) zmax = fmax(zmax, d->parts[body].b.prof_z[i]);
        top = bz + zmax;
    }
    Part p;
    JointStyle js = JS_SADDLE;
    const char *adh = "pva";
    if (kind == PK_SURFACE) {
        p = part_default_surface((SurfRole)role);
        switch (role) {
        case ROLE_WING:
            p.pos[0] = bx + 0.25 * L;
            p.pos[2] = bz;
            surface_apply_template(&p.s, WT_TAPERED, L * 1.1, L * 0.22);
            js = JS_SADDLE;
            break;
        case ROLE_HSTAB:
            p.pos[0] = bx + 0.8 * L;
            p.pos[2] = bz;
            surface_apply_template(&p.s, WT_TAPERED, L * 0.42, L * 0.13);
            p.s.panel[0].dihedral = 0;
            js = JS_SADDLE;
            break;
        case ROLE_FIN:
            p.pos[0] = bx + 0.8 * L;
            p.pos[2] = top;
            p.s.root_chord = L * 0.16;
            p.s.panel[0] = (Panel){L * 0.16, L * 0.09, 35, 0, 0};
            js = JS_BUTT;
            break;
        case ROLE_TRIGGER:
            p.pos[0] = bx + 0.5 * L;
            p.pos[2] = top + 5;
            js = JS_BUTT;
            adh = "ca";
            break;
        case ROLE_WINGLET:
            p.pos[0] = bx + 0.4 * L;
            p.pos[1] = 150;
            js = JS_BUTT;
            break;
        default:
            p.pos[0] = bx + 0.1 * L;
            js = JS_SADDLE;
            break;
        }
    } else if (kind == PK_BODY) {
        p = part_default_body(role == 1 ? BK_PROFILE : (role == 2 ? BK_LOFT : (role == 3 ? BK_TUBE : BK_STICK)));
        if (body >= 0) {
            /* a small pylon / cradle on top of the fuselage */
            p = part_default_body(BK_STICK);
            snprintf(p.name, sizeof p.name, "Pylon");
            p.b.length = L * 0.12;
            p.b.height = 25;
            p.b.width = 6.35;
            p.pos[0] = bx + 0.4 * L;
            p.pos[2] = top + p.b.height;
            js = JS_BUTT;
            adh = "epoxy";
        }
    } else {
        p = part_default_ballast();
        p.pos[0] = bx + 10;
        p.pos[2] = bz - 5;
        js = JS_LAP;
        adh = "tape";
    }
    snprintf(p.group, sizeof p.group, "%s", group);
    int idx = design_add_part(d, &p);
    if (idx < 0) {
        app_toast(a, COL_BAD, "Too many parts (max %d)", MAX_PARTS);
        return;
    }
    if (body >= 0 && body != idx) {
        JointDef j = joint_default(body, idx, js);
        snprintf(j.name, sizeof j.name, "%.20s joint", d->parts[idx].name);
        snprintf(j.adh, sizeof j.adh, "%s", adh);
        design_add_joint(d, &j);
    }
    a->sel_part = idx;
    a->sel_joint = -1;
    app_design_changed(a);
    app_toast(a, COL_GOOD, "Added '%s' to %s%s", d->parts[idx].name, group, body >= 0 ? " and glued it on" : "");
}

/* ------------------------------------------------------------ option lists */
static const char *g_matnames[MAT_MAX];
static const char *g_adhnames[ADH_MAX];
static const char *g_adhids[ADH_MAX];
static int g_lists_ok;

static void build_lists(void) {
    if (g_lists_ok) return;
    for (int i = 0; i < mat_count(); i++) g_matnames[i] = mat_get(i)->name;
    for (int i = 0; i < adh_count(); i++) {
        g_adhnames[i] = adh_get(i)->name;
        g_adhids[i] = adh_get(i)->id;
    }
    g_lists_ok = 1;
}

static int mat_choice(UI *ui, Rect r, int lw, const char *label, char *matid, int cap) {
    build_lists();
    int idx = mat_find(matid);
    if (idx < 0) idx = 0;
    if (ui_choice(ui, r, lw, label, &idx, g_matnames, mat_count())) {
        snprintf(matid, (size_t)cap, "%s", mat_get(idx)->id);
        return 1;
    }
    return 0;
}

static int adh_choice(UI *ui, Rect r, int lw, const char *label, char *adhid, int cap) {
    build_lists();
    int idx = adh_find(adhid);
    if (idx < 0) idx = 0;
    if (ui_choice(ui, r, lw, label, &idx, g_adhnames, adh_count())) {
        snprintf(adhid, (size_t)cap, "%s", g_adhids[idx]);
        return 1;
    }
    return 0;
}

/* stock thickness selector: stock sizes of the material + "custom" */
static void stock_field(Form *f, const char *label, const char *matid, double *t) {
    const Material *m = mat_by_id(matid);
    static char labels[MAT_STOCK_MAX + 1][48];
    static const char *ptrs[MAT_STOCK_MAX + 1];
    int n = m->nstock, cur = n;
    for (int i = 0; i < n; i++) {
        double mm = m->stock[i] * 1e3, in = mm / 25.4;
        int den = 64, num = (int)lround(in * 64);
        while (num % 2 == 0 && den > 1 && num) {
            num /= 2;
            den /= 2;
        }
        if (m->cls == MC_WOOD && mm > 0.7) snprintf(labels[i], sizeof labels[i], "%.2f mm (%d/%d in)", mm, num, den);
        else snprintf(labels[i], sizeof labels[i], "%.2f mm", mm);
        ptrs[i] = labels[i];
        if (fabs(mm - *t) < 0.01) cur = i;
    }
    snprintf(labels[n], sizeof labels[n], "custom: %.2f mm", *t);
    ptrs[n] = labels[n];
    int sel = cur;
    if (ui_choice(f->ui, form_row(f, 0), f->label_w, label, &sel, ptrs, n + 1) && sel < n) *t = m->stock[sel] * 1e3;
    if (cur == n) ui_number(f->ui, form_row(f, 0), f->label_w, "  custom", t, 0.05, 0.05, 50, "%.2f", "mm");
}

static void names_of_parts(const Design *d, const char **out) {
    for (int i = 0; i < d->nparts; i++) out[i] = d->parts[i].name;
}

/* ------------------------------------------------------------ editors */
static void edit_surface(App *a, Form *f, Part *p) {
    UI *ui = &a->ui;
    SurfaceDef *s = &p->s;
    static const char *roles[] = {"Wing", "Horizontal stabiliser", "Fin (vertical)", "Canard", "Winglet", "Release trigger"};
    static const char *afs[] = {"Flat plate", "Cambered plate", "Flat-bottom (Clark Y)", "Symmetric", "Undercambered", "Reflexed"};
    static const char *sts[] = {"Sheet", "Solid / carved", "Built-up (ribs+tissue)", "3D printed shell", "Folded paper"};
    static const char *edges[] = {"Square (as cut)", "Rounded", "Sanded to airfoil"};
    static const char *cjs[] = {"Butt glued", "Butt + ply brace", "Butt + tape wrap", "One piece (bent/folded)"};
    static const char *wts[WT_COUNT];
    for (int i = 0; i < WT_COUNT; i++) wts[i] = wing_template_name((WingTemplate)i);
    int lw = f->label_w;
    int role = s->role;
    if (ui_choice(ui, form_row(f, 0), lw, "Role", &role, roles, ROLE_COUNT)) s->role = (SurfRole)role;
    form_heading(f, "Position & attitude");
    ui_number(ui, form_row(f, 0), lw, "Station x", &p->pos[0], 1, -2000, 3000, "%.0f", "mm");
    ui_tip(ui, rect(f->x, f->y - 26, f->w, 22), "Distance of the root leading edge behind the datum (usually the nose).");
    ui_number(ui, form_row(f, 0), lw, "Side y", &p->pos[1], 1, -1500, 1500, "%.0f", "mm");
    ui_number(ui, form_row(f, 0), lw, "Height z", &p->pos[2], 1, -500, 500, "%.0f", "mm");
    ui_number(ui, form_row(f, 0), lw, "Incidence", &s->incidence, 0.25, -15, 15, "%.2f", "deg");
    ui_tip(ui, rect(f->x, f->y - 26, f->w, 22),
           "Angle of the root chord to the fuselage datum, leading edge up positive. The difference between wing and "
           "stabiliser incidence (decalage) sets the trim speed.");
    ui_number(ui, form_row(f, 0), lw, "Roll", &s->roll, 5, -180, 180, "%.0f", "deg");
    ui_checkbox(ui, form_row(f, 0), "Mirror left/right (symmetric pair)", &s->mirror);
    form_heading(f, "Planform");
    static int tmpl = 0;
    Rect tr = form_row(f, 0);
    ui_choice(ui, rect(tr.x, tr.y, tr.w - 70, tr.h), lw, "Template", &tmpl, wts, WT_COUNT);
    if (ui_button(ui, rect(tr.x + tr.w - 64, tr.y, 64, tr.h), "Apply", BTN_NORMAL)) {
        double span = (s->mirror ? 2 : 1) * surface_semispan(s);
        surface_apply_template(s, (WingTemplate)tmpl, span, s->root_chord);
    }
    ui_number(ui, form_row(f, 0), lw, "Root chord", &s->root_chord, 1, 5, 1500, "%.0f", "mm");
    int np = s->npanels;
    if (ui_int(ui, form_row(f, 0), lw, "Panels", &np, 1, MAX_PANELS)) {
        while (s->npanels < np) {
            Panel last = s->panel[s->npanels - 1];
            last.span *= 0.5;
            s->panel[s->npanels - 1].span *= 0.5;
            s->panel[s->npanels++] = last;
        }
        s->npanels = np;
    }
    for (int k = 0; k < s->npanels; k++) {
        char h[48];
        snprintf(h, sizeof h, "Panel %d", k + 1);
        Rect hr = form_row(f, 16);
        text_draw(ui->fb, hr.x, hr.y, h, COL_DIM, FONT_SMALL);
        Panel *pn = &s->panel[k];
        ui_number(ui, form_row(f, 0), lw, "  Span", &pn->span, 1, 1, 3000, "%.0f", "mm");
        ui_number(ui, form_row(f, 0), lw, "  Tip chord", &pn->tip_chord, 1, 1, 1500, "%.0f", "mm");
        ui_number(ui, form_row(f, 0), lw, "  LE sweep", &pn->sweep, 1, -45, 85, "%.1f", "deg");
        ui_number(ui, form_row(f, 0), lw, "  Dihedral", &pn->dihedral, 0.5, -30, 60, "%.1f", "deg");
        ui_number(ui, form_row(f, 0), lw, "  Twist", &pn->twist, 0.25, -10, 10, "%.2f", "deg");
    }
    form_heading(f, "Section & structure");
    int af = s->af;
    if (ui_choice(ui, form_row(f, 0), lw, "Airfoil", &af, afs, AF_COUNT)) {
        s->af = (AirfoilType)af;
        if (af == AF_FLAT_BOTTOM) { s->thick_pct = 10; s->camber_pct = 3.5; }
        else if (af == AF_UNDERCAMBER) { s->thick_pct = 6; s->camber_pct = 6; }
        else if (af == AF_CAMBERED_PLATE) { s->camber_pct = 4; }
        else if (af == AF_REFLEX) { s->thick_pct = 9; s->camber_pct = 2; }
        else if (af == AF_SYMMETRIC) { s->thick_pct = 8; s->camber_pct = 0; }
    }
    if (s->af != AF_FLAT_PLATE && s->af != AF_SYMMETRIC)
        ui_number(ui, form_row(f, 0), lw, "Camber", &s->camber_pct, 0.25, 0, 12, "%.2f", "%");
    if (s->st != ST_SHEET && s->st != ST_FOLDED_PAPER)
        ui_number(ui, form_row(f, 0), lw, "Thickness", &s->thick_pct, 0.5, 1, 25, "%.1f", "% chord");
    int st = s->st;
    if (ui_choice(ui, form_row(f, 0), lw, "Build", &st, sts, ST_COUNT)) {
        s->st = (StructKind)st;
        if (st == ST_PRINTED && !mat_by_id(s->mat)->printable) snprintf(s->mat, sizeof s->mat, "lw_pla");
        if (st == ST_FOLDED_PAPER && mat_by_id(s->mat)->cls != MC_PAPER) {
            snprintf(s->mat, sizeof s->mat, "copy_paper");
            s->sheet_t = 0.1;
            s->layers = 2;
        }
        if (st == ST_BUILT_UP && s->thick_pct < 6) s->thick_pct = 9;
    }
    mat_choice(ui, form_row(f, 0), lw, s->st == ST_BUILT_UP ? "Rib stock" : "Material", s->mat, sizeof s->mat);
    if (s->st == ST_SHEET || s->st == ST_FOLDED_PAPER || s->st == ST_BUILT_UP)
        stock_field(f, s->st == ST_BUILT_UP ? "Rib sheet" : "Sheet", s->mat, &s->sheet_t);
    if (s->st == ST_FOLDED_PAPER) ui_int(ui, form_row(f, 0), lw, "Layers", &s->layers, 1, 8);
    if (s->st == ST_BUILT_UP) {
        mat_choice(ui, form_row(f, 0), lw, "Covering", s->cover, sizeof s->cover);
        mat_choice(ui, form_row(f, 0), lw, "Spar stock", s->spar_mat, sizeof s->spar_mat);
        ui_number(ui, form_row(f, 0), lw, "Spar width", &s->spar_w, 0.25, 0.5, 20, "%.2f", "mm");
        ui_number(ui, form_row(f, 0), lw, "Spar depth", &s->spar_h, 0.25, 0.5, 20, "%.2f", "mm");
        ui_number(ui, form_row(f, 0), lw, "Rib spacing", &s->rib_spacing, 1, 10, 200, "%.0f", "mm");
    }
    if (s->st == ST_PRINTED) {
        ui_number(ui, form_row(f, 0), lw, "Wall", &s->wall, 0.05, 0.2, 4, "%.2f", "mm");
        ui_number(ui, form_row(f, 0), lw, "Infill", &s->infill, 1, 0, 100, "%.0f", "%");
    }
    int le = s->le, te = s->te;
    if (ui_choice(ui, form_row(f, 0), lw, "Leading edge", &le, edges, EDGE_COUNT)) s->le = (EdgeFinish)le;
    if (ui_choice(ui, form_row(f, 0), lw, "Trailing edge", &te, edges, EDGE_COUNT)) s->te = (EdgeFinish)te;
    ui_tip(ui, rect(f->x, f->y - 52, f->w, 48),
           "Edge finish changes drag: square sheet edges cost noticeably more drag than edges sanded to a rounded "
           "leading edge and a thin trailing edge ('sand the edges for a smooth finish').");
    if (s->mirror && fabs(p->pos[1]) <= 1) {
        int cj = s->cj;
        if (ui_choice(ui, form_row(f, 0), lw, "Centre joint", &cj, cjs, CJ_COUNT)) s->cj = (CenterJointKind)cj;
        if (s->cj != CJ_CONTINUOUS) adh_choice(ui, form_row(f, 0), lw, "Centre glue", s->cj_adh, sizeof s->cj_adh);
    }
    form_heading(f, "Control surface / trim tab");
    ui_number(ui, form_row(f, 0), lw, "Chord", &s->flap_chord, 0.01, 0, 0.6, "%.2f", "x chord");
    if (s->flap_chord > 0) {
        ui_number(ui, form_row(f, 0), lw, "Deflection", &s->flap_defl, 0.5, -30, 30, "%.1f", "deg TE down");
        ui_tip(ui, rect(f->x, f->y - 26, f->w, 22),
               "Bend the scored control surface: + trailing edge down. On a stabiliser, up-elevator (negative) raises "
               "the nose and slows the glide. On a fin, + turns right.");
        if (s->mirror) ui_number(ui, form_row(f, 0), lw, "Aileron diff", &s->flap_diff, 0.5, -20, 20, "%.1f", "deg roll R");
        ui_number(ui, form_row(f, 0), lw, "From", &s->flap_from, 0.05, 0, 1, "%.2f", "x span");
        ui_number(ui, form_row(f, 0), lw, "To", &s->flap_to, 0.05, 0, 1, "%.2f", "x span");
    }
}

static void edit_body(App *a, Form *f, Part *p) {
    UI *ui = &a->ui;
    BodyDef *b = &p->b;
    static const char *kinds[] = {"Stick (strip)", "Profile (flat sheet)", "Loft (3D pod)", "Tube (rolled)"};
    static const char *builds[] = {"Solid", "Hollow shell", "3D printed"};
    static const char *profs[PROF_COUNT];
    for (int i = 0; i < PROF_COUNT; i++) profs[i] = profile_template_name((ProfileTemplate)i);
    int lw = f->label_w;
    int k = b->kind;
    if (ui_choice(ui, form_row(f, 0), lw, "Type", &k, kinds, BK_COUNT)) {
        b->kind = (BodyKind)k;
        if (k == BK_PROFILE && b->nprof < 3) body_apply_profile(b, PROF_GENERIC);
    }
    form_heading(f, "Position & size");
    ui_number(ui, form_row(f, 0), lw, "Nose x", &p->pos[0], 1, -2000, 3000, "%.0f", "mm");
    ui_number(ui, form_row(f, 0), lw, "Side y", &p->pos[1], 1, -1500, 1500, "%.0f", "mm");
    ui_number(ui, form_row(f, 0), lw, "Height z", &p->pos[2], 1, -500, 500, "%.0f", "mm");
    double oldL = b->length, oldH = b->height;
    ui_number(ui, form_row(f, 0), lw, "Length", &b->length, 1, 10, 3000, "%.0f", "mm");
    ui_number(ui, form_row(f, 0), lw, b->kind == BK_PROFILE ? "Sheet" : "Width", &b->width, 0.1, 0.1, 200, "%.1f", "mm");
    ui_number(ui, form_row(f, 0), lw, "Height", &b->height, 1, 1, 500, "%.0f", "mm");
    if (b->kind == BK_PROFILE && (oldL != b->length || oldH != b->height) && oldL > 0 && oldH > 0) {
        for (int i = 0; i < b->nprof; i++) {
            b->prof_x[i] *= b->length / oldL;
            b->prof_z[i] *= b->height / oldH;
        }
    }
    if (b->kind == BK_PROFILE) {
        static int pt = 0;
        Rect tr = form_row(f, 0);
        ui_choice(ui, rect(tr.x, tr.y, tr.w - 70, tr.h), lw, "Outline", &pt, profs, PROF_COUNT);
        if (ui_button(ui, rect(tr.x + tr.w - 64, tr.y, 64, tr.h), "Apply", BTN_NORMAL)) body_apply_profile(b, (ProfileTemplate)pt);
    } else {
        ui_number(ui, form_row(f, 0), lw, "Nose length", &b->nose_len, 0.01, 0.02, 0.8, "%.2f", "x L");
        ui_number(ui, form_row(f, 0), lw, "Tail taper", &b->tail_len, 0.01, 0, 0.9, "%.2f", "x L");
    }
    ui_number(ui, form_row(f, 0), lw, "Nose shape", &b->nose_blunt, 0.05, 0, 1, "%.2f", "0 sharp - 1 blunt");
    form_heading(f, "Material");
    int bs = b->st;
    if (ui_choice(ui, form_row(f, 0), lw, "Build", &bs, builds, BS_COUNT)) b->st = (BodyStruct)bs;
    mat_choice(ui, form_row(f, 0), lw, "Material", b->mat, sizeof b->mat);
    if (b->kind == BK_PROFILE) stock_field(f, "Sheet stock", b->mat, &b->width);
    if (b->st != BS_SOLID) {
        ui_number(ui, form_row(f, 0), lw, "Wall", &b->wall, 0.05, 0.05, 10, "%.2f", "mm");
        if (b->st == BS_PRINTED) ui_number(ui, form_row(f, 0), lw, "Infill", &b->infill, 1, 0, 100, "%.0f", "%");
    }
    ui_number(ui, form_row(f, 0), lw, "Stripe at", &b->stripe_z, 0.01, 0, 1, "%.2f", "x height");
    ui_number(ui, form_row(f, 0), lw, "Stripe height", &b->stripe_h, 0.01, 0, 1, "%.2f", "x height");
}

static void edit_ballast(App *a, Form *f, Part *p) {
    UI *ui = &a->ui;
    static const char *items[16];
    for (int i = 0; i < ballast_count(); i++) items[i] = ballast_get(i)->name;
    int lw = f->label_w;
    int idx = 0;
    for (int i = 0; i < ballast_count(); i++)
        if (!strcmp(ballast_get(i)->id, p->bl.item)) idx = i;
    if (ui_choice(ui, form_row(f, 0), lw, "Item", &idx, items, ballast_count()))
        snprintf(p->bl.item, sizeof p->bl.item, "%s", ballast_get(idx)->id);
    const BallastItem *it = ballast_by_id(p->bl.item);
    if (it->mass > 0) ui_int(ui, form_row(f, 0), lw, "Count", &p->bl.count, 0, 200);
    else ui_number(ui, form_row(f, 0), lw, "Mass", &p->bl.grams, 0.1, 0, 2000, "%.1f", "g");
    form_heading(f, "Position");
    ui_number(ui, form_row(f, 0), lw, "Station x", &p->pos[0], 1, -2000, 3000, "%.0f", "mm");
    ui_number(ui, form_row(f, 0), lw, "Side y", &p->pos[1], 1, -1500, 1500, "%.0f", "mm");
    ui_number(ui, form_row(f, 0), lw, "Height z", &p->pos[2], 1, -500, 500, "%.0f", "mm");
    form_text(f, "Tip: modelling clay is kid-safe and easy to trim in small amounts; paper clips and washers are handy "
                 "fixed weights.", COL_DIM);
}

static void edit_part(App *a, Form *f) {
    UI *ui = &a->ui;
    Design *d = &a->design;
    Part *p = &d->parts[a->sel_part];
    int lw = f->label_w;
    char oldname[NAME_LEN];
    snprintf(oldname, sizeof oldname, "%s", p->name);
    if (ui_text(ui, form_row(f, 0), lw, "Name", p->name, sizeof p->name)) {
        if (!p->name[0]) snprintf(p->name, sizeof p->name, "%s", oldname);
        /* keep names unique */
        for (int i = 0; i < d->nparts; i++)
            if (i != a->sel_part && !strcmp(d->parts[i].name, p->name)) {
                snprintf(p->name, sizeof p->name, "%s", oldname);
                app_toast(a, COL_WARN, "Another part already has that name");
            }
    }
    ui_text(ui, form_row(f, 0), lw, "Glider", p->group, sizeof p->group);
    ui_tip(ui, rect(f->x, f->y - 26, f->w, 22),
           "Parts with the same group name form one glider. Use separate groups for a carrier and the glider it carries.");
    double mpred = assembly_part_mass(a->as, a->sel_part) * 1e3;
    if (p->kind == PK_SURFACE) edit_surface(a, f, p);
    else if (p->kind == PK_BODY) edit_body(a, f, p);
    else edit_ballast(a, f, p);
    form_heading(f, "Finish & real-world weight");
    ui_color(ui, form_row(f, 0), lw, "Paint", &p->color);
    if (p->kind != PK_BALLAST) ui_color(ui, form_row(f, 0), lw, p->kind == PK_SURFACE ? "Underside" : "Stripe", &p->color2);
    if (p->kind == PK_SURFACE) ui_number(ui, form_row(f, 0), lw, "Paint/decals", &p->s.decor_gsm, 1, 0, 200, "%.0f", "g/m2 per side");
    if (p->kind == PK_BODY) ui_number(ui, form_row(f, 0), lw, "Paint/decals", &p->b.decor_gsm, 1, 0, 200, "%.0f", "g/m2");
    char pred[96];
    snprintf(pred, sizeof pred, "Predicted mass: %.2f g%s", mpred, p->measured_g > 0 ? " (scaled to measured)" : "");
    form_text(f, pred, COL_TEXT);
    ui_number(ui, form_row(f, 0), lw, "Measured", &p->measured_g, 0.01, 0, 5000, "%.2f", p->measured_g > 0 ? "g" : "g (0 = use prediction)");
    ui_tip(ui, rect(f->x, f->y - 26, f->w, 22),
           "Weigh the finished part and enter it here: the simulator scales this part's mass and inertia so balance, "
           "trim and loads match your real model. Balsa density varies a lot from sheet to sheet.");
    Rect br = form_row(f, 26);
    if (ui_button(ui, rect(br.x, br.y, br.w / 2 - 3, br.h), "Duplicate", BTN_NORMAL)) {
        Part c = *p;
        c.pos[0] += 20;
        int ni = design_add_part(d, &c);
        if (ni >= 0) a->sel_part = ni;
    }
    if (ui_button(ui, rect(br.x + br.w / 2 + 3, br.y, br.w / 2 - 3, br.h), "Delete part", BTN_DANGER)) {
        design_remove_part(d, a->sel_part);
        a->sel_part = -1;
    }
}

static void edit_joint(App *a, Form *f) {
    UI *ui = &a->ui;
    Design *d = &a->design;
    JointDef *j = &d->joints[a->sel_joint];
    static const char *styles[] = {"Butt (edge glued)", "Saddle (sits on top)", "Slot (through)", "Lap (overlap)", "Magnetic",
                                   "Fold (same sheet)"};
    static const char *rels[] = {"Magnets only", "Airflow trigger", "Timer kicker", "Radio servo (R key)", "Lock + timer, then trigger"};
    static const char *grades[8];
    static const char *ctrs[] = {"Magnet pair", "Magnet to steel disc"};
    for (int i = 0; i < magnet_grade_count(); i++) grades[i] = magnet_grade_get(i)->id;
    static const char *pn[MAX_PARTS];
    names_of_parts(d, pn);
    int lw = f->label_w;
    ui_text(ui, form_row(f, 0), lw, "Name", j->name, sizeof j->name);
    ui_choice(ui, form_row(f, 0), lw, "Parent part", &j->a, pn, d->nparts);
    ui_choice(ui, form_row(f, 0), lw, "Child part", &j->b, pn, d->nparts);
    int st = j->style;
    if (ui_choice(ui, form_row(f, 0), lw, "Style", &st, styles, JS_COUNT)) j->style = (JointStyle)st;
    /* capacity readout from the compiled assembly */
    const SimJoint *sj = NULL;
    for (int k = 0; k < a->as->njoints; k++)
        if (a->as->joints[k].djoint == a->sel_joint) sj = &a->as->joints[k];
    if (j->style == JS_FOLD) {
        form_text(f, "Both parts are one sheet folded or bent at this line: the material itself carries the load "
                     "(paper darts, cracked-and-bent balsa).", COL_DIM);
        if (sj) {
            char cap[200];
            snprintf(cap, sizeof cap, "Strength: pull %.1f N, bending %.3f N·m. Weak link: %s", sj->T_cap, sj->Ml_cap, sj->weak);
            form_text(f, cap, COL_TEXT);
        }
        return;
    }
    if (j->style != JS_MAGNET) {
        adh_choice(ui, form_row(f, 0), lw, "Adhesive", j->adh, sizeof j->adh);
        const Adhesive *ad = adh_by_id(j->adh);
        const char *w1 = "", *w2 = "";
        const Part *pa = &d->parts[j->a], *pb = &d->parts[j->b];
        const char *ma = pa->kind == PK_SURFACE ? pa->s.mat : (pa->kind == PK_BODY ? pa->b.mat : "clay");
        const char *mb = pb->kind == PK_SURFACE ? pb->s.mat : (pb->kind == PK_BODY ? pb->b.mat : "clay");
        double c1 = adhesive_compat(ad, mat_by_id(ma), &w1), c2 = adhesive_compat(ad, mat_by_id(mb), &w2);
        char note[200];
        snprintf(note, sizeof note, "%s. Cure ~%.0f min.%s%s", ad->notes, ad->cure_min,
                 fmin(c1, c2) < 0.99 ? " Warning: " : "", fmin(c1, c2) < 0.99 ? (c1 < c2 ? w1 : w2) : "");
        form_text(f, note, fmin(c1, c2) < 0.5 ? COL_BAD : (fmin(c1, c2) < 0.99 ? COL_WARN : COL_DIM));
        ui_checkbox(ui, form_row(f, 0), "Automatic position & bond size", &j->auto_geom);
        if (!j->auto_geom) {
            ui_number(ui, form_row(f, 0), lw, "At x", &j->pos[0], 1, -2000, 3000, "%.0f", "mm");
            ui_number(ui, form_row(f, 0), lw, "At z", &j->pos[2], 1, -500, 500, "%.0f", "mm");
            ui_number(ui, form_row(f, 0), lw, "Bond length", &j->bond_len, 1, 1, 2000, "%.0f", "mm");
            ui_number(ui, form_row(f, 0), lw, "Bond width", &j->bond_w, 0.1, 0.1, 200, "%.1f", "mm");
        }
        if (sj) {
            char cap[200];
            snprintf(cap, sizeof cap, "Strength: pull %.1f N, shear %.1f N, bending %.3f / %.3f N·m. Weak link: %s",
                     sj->T_cap, sj->S_cap, sj->Ml_cap, sj->Mw_cap, sj->weak);
            form_text(f, cap, COL_TEXT);
        }
        return;
    }
    /* ---- magnetic joint ---- */
    form_heading(f, "Magnets");
    int gi = 0;
    for (int i = 0; i < magnet_grade_count(); i++)
        if (!strcmp(magnet_grade_get(i)->id, j->mag_grade)) gi = i;
    if (ui_choice(ui, form_row(f, 0), lw, "Grade", &gi, grades, magnet_grade_count()))
        snprintf(j->mag_grade, sizeof j->mag_grade, "%s", magnet_grade_get(gi)->id);
    ui_number(ui, form_row(f, 0), lw, "Diameter", &j->mag_dia, 0.1, 1, 30, "%.2f", "mm");
    ui_number(ui, form_row(f, 0), lw, "Thickness", &j->mag_thick, 0.1, 0.3, 20, "%.2f", "mm");
    ui_int(ui, form_row(f, 0), lw, "Pairs", &j->mag_pairs, 1, 6);
    ui_number(ui, form_row(f, 0), lw, "Spacing", &j->mag_spacing, 1, 0, 500, "%.0f", "mm");
    ui_number(ui, form_row(f, 0), lw, "Cover (carrier)", &j->cover_a, 0.05, 0, 10, "%.2f", "mm");
    ui_number(ui, form_row(f, 0), lw, "Cover (carried)", &j->cover_b, 0.05, 0, 10, "%.2f", "mm");
    ui_tip(ui, rect(f->x, f->y - 52, f->w, 48),
           "Wood, paint or glue between the magnet face and the mating surface. The pull drops very quickly with this "
           "gap - it is the easiest way to tune the hold force.");
    int ct = j->counter;
    if (ui_choice(ui, form_row(f, 0), lw, "Counterpart", &ct, ctrs, 2)) j->counter = (Counterpart)ct;
    if (j->counter == CTR_STEEL) ui_number(ui, form_row(f, 0), lw, "Steel thick", &j->steel_thick, 0.1, 0.1, 10, "%.1f", "mm");
    ui_number(ui, form_row(f, 0), lw, "Measured pull", &j->measured_pull_g, 1, 0, 20000, "%.0f", "g per pair (0 = model)");
    ui_number(ui, form_row(f, 0), lw, "Friction", &j->friction, 0.01, 0, 1.5, "%.2f", "");
    ui_number(ui, form_row(f, 0), lw, "Cradle pegs", &j->peg_shear, 0.1, 0, 100, "%.1f", "N shear");
    ui_number(ui, form_row(f, 0), lw, "At x", &j->pos[0], 1, -2000, 3000, "%.0f", "mm");
    ui_number(ui, form_row(f, 0), lw, "At z", &j->pos[2], 1, -500, 500, "%.0f", "mm");
    j->auto_geom = 0;
    if (sj) {
        char t[160];
        snprintf(t, sizeof t, "Model pull: %.2f N per pair = %.0f g-force; total hold %.2f N", sj->pull / sj->pairs,
                 sj->pull / sj->pairs / G0 * 1e3, sj->pull);
        form_text(f, t, COL_TEXT);
    }
    form_heading(f, "Release mechanism");
    int rl = j->rel;
    if (ui_choice(ui, form_row(f, 0), lw, "Mechanism", &rl, rels, REL_COUNT)) j->rel = (ReleaseKind)rl;
    if (j->rel == REL_AERO_TRIGGER || j->rel == REL_TIMER_TRIGGER) {
        static const char *surfs[MAX_PARTS];
        int map[MAX_PARTS], ns = 0, cur = -1;
        for (int i = 0; i < d->nparts; i++)
            if (d->parts[i].kind == PK_SURFACE) {
                if (i == j->trig_part) cur = ns;
                map[ns] = i;
                surfs[ns++] = d->parts[i].name;
            }
        if (ns > 0) {
            int sel = cur < 0 ? 0 : cur;
            if (ui_choice(ui, form_row(f, 0), lw, "Trigger", &sel, surfs, ns) || cur < 0) j->trig_part = map[sel];
        } else {
            form_text(f, "Add a 'Release trigger' surface first.", COL_WARN);
        }
        ui_number(ui, form_row(f, 0), lw, "Trigger arm", &j->trig_arm, 1, 1, 300, "%.0f", "mm");
        ui_number(ui, form_row(f, 0), lw, "Spring preload", &j->spring_preload, 0.05, 0, 500, "%.2f", "N·mm");
        int kick = j->trig_kicker;
        if (ui_checkbox(ui, form_row(f, 0), "Trips a latch that fires a kicker", &kick)) j->trig_kicker = kick;
        if (!j->trig_kicker) ui_number(ui, form_row(f, 0), lw, "Lever arm", &j->lever_arm, 0.5, 0.5, 100, "%.1f", "mm");
    }
    if (j->rel == REL_TIMER || j->rel == REL_TIMER_TRIGGER)
        ui_number(ui, form_row(f, 0), lw, "Timer", &j->timer_s, 0.1, 0, 120, "%.1f", "s after launch");
    if (j->rel == REL_TIMER || j->rel == REL_MANUAL || ((j->rel == REL_AERO_TRIGGER || j->rel == REL_TIMER_TRIGGER) && j->trig_kicker))
        ui_number(ui, form_row(f, 0), lw, "Kicker force", &j->push_force, 0.1, 0, 200, "%.1f", "N");
    if (a->an_valid) {
        for (int r = 0; r < a->an.nrel; r++) {
            const ReleaseReport *rr = &a->an.rel[r];
            if (strcmp(rr->name, j->name)) continue;
            char t[300];
            if (rr->rel == REL_AERO_TRIGGER || rr->rel == REL_TIMER_TRIGGER)
                snprintf(t, sizeof t, "Trigger trips at %.1f m/s (F = ½ρV²ACl, A = %.1f cm², Cl ≈ %.2f). Bench test: hang %.1f g at the trigger. Glide trim is %.1f m/s.",
                         rr->v_trigger, rr->trig_area_cm2, rr->trig_cl, rr->calib_grams, a->an.V);
            else if (rr->v_release > 0)
                snprintf(t, sizeof t, "Without a mechanism it separates above %.1f m/s in level flight.", rr->v_release);
            else
                snprintf(t, sizeof t, "The magnets hold in level flight up to %.1f m/s (%.1fx the glide tension).",
                         rr->nsweep ? rr->sw_v[rr->nsweep - 1] : 0, rr->hold_margin);
            form_text(f, t, COL_ACCENT);
        }
    }
}

static void edit_design(App *a, Form *f) {
    UI *ui = &a->ui;
    Design *d = &a->design;
    static const char *pn[MAX_PARTS];
    names_of_parts(d, pn);
    int lw = f->label_w;
    ui_text(ui, form_row(f, 0), lw, "Name", d->name, sizeof d->name);
    ui_text(ui, form_row(f, 0), lw, "Author", d->author, sizeof d->author);
    ui_text(ui, form_row(f, 0), lw, "Notes", d->notes, sizeof d->notes);
    form_text(f, d->notes, COL_DIM);
    form_heading(f, "Launch hook");
    if (d->nparts > 0) {
        int hp = d->hook_part < 0 ? 0 : d->hook_part;
        if (ui_choice(ui, form_row(f, 0), lw, "On part", &hp, pn, d->nparts)) d->hook_part = hp;
        if (d->hook_part < 0) d->hook_part = 0;
        ui_number(ui, form_row(f, 0), lw, "Hook x", &d->hook[0], 1, -2000, 3000, "%.0f", "mm");
        ui_number(ui, form_row(f, 0), lw, "Hook z", &d->hook[2], 1, -500, 500, "%.0f", "mm");
        form_text(f, "Catapult bands and high-start lines pull here. A tow hook slightly ahead of the balance point "
                     "tows straight; too far forward and the glider will not climb.", COL_DIM);
    }
    form_heading(f, "Gliders in this design");
    for (int g = 0; g < a->ngroups; g++) {
        char t[120];
        int n = 0;
        for (int i = 0; i < d->nparts; i++)
            if (!strcmp(d->parts[i].group, a->groups[g])) n++;
        snprintf(t, sizeof t, "%s - %d parts", a->groups[g], n);
        form_text(f, t, COL_TEXT);
    }
    Rect br = form_row(f, 26);
    if (ui_button(ui, rect(br.x, br.y, br.w / 2 - 3, br.h), "Import glider...", BTN_NORMAL)) app_open_modal(a, MODAL_IMPORT);
    if (ui_button(ui, rect(br.x + br.w / 2 + 3, br.y, br.w / 2 - 3, br.h), "Scale (sizes)...", BTN_NORMAL)) app_open_modal(a, MODAL_SCALE);
    form_text(f, "Import another .glider as a second glider (e.g. build and test the orbiter and the 747 separately, then "
                 "combine them) and join them with a magnetic joint.", COL_DIM);
}

/* ------------------------------------------------------------ lists */
static void left_panel(App *a, Rect r) {
    UI *ui = &a->ui;
    Design *d = &a->design;
    ui_panel(ui, r, "Parts");
    Rect list = rect(r.x, r.y + 26, r.w, r.h - 26 - 150);
    Form f;
    form_begin(&f, ui, list, &a->scroll_left, 0);
    f.gap = 2;
    for (int g = 0; g < a->ngroups; g++) {
        Rect gr = form_row(&f, 18);
        text_draw(ui->fb, gr.x, gr.y + 2, a->groups[g], COL_ACCENT, FONT_SMALL);
        for (int i = 0; i < d->nparts; i++) {
            const Part *p = &d->parts[i];
            if (strcmp(p->group, a->groups[g])) continue;
            Rect row = form_row(&f, 21);
            int sel = a->sel_part == i && a->sel_joint < 0;
            if (ui_button_id(ui, ui_hash("partrow", NULL, i), row, "", sel ? BTN_ON : BTN_FLAT)) {
                a->sel_part = i;
                a->sel_joint = -1;
            }
            uint32_t kc = p->kind == PK_SURFACE ? 0x6FB6FF : (p->kind == PK_BODY ? 0xE8C07A : 0x5EC27A);
            draw_fill_circle(ui->fb, (float)(row.x + 9), (float)(row.y + 10), 4, kc, 255);
            text_draw(ui->fb, row.x + 20, row.y + 3, p->name, COL_TEXT, FONT_NORMAL);
            char m[32];
            snprintf(m, sizeof m, "%.1f g", assembly_part_mass(a->as, i) * 1e3);
            text_draw_right(ui->fb, row.x + row.w - 6, row.y + 4, m, p->measured_g > 0 ? COL_GOOD : COL_DIM, FONT_SMALL);
        }
    }
    Rect jh = form_row(&f, 22);
    text_draw(ui->fb, jh.x, jh.y + 6, "Joints", COL_ACCENT, FONT_SMALL);
    for (int j = 0; j < d->njoints; j++) {
        const JointDef *jd = &d->joints[j];
        Rect row = form_row(&f, 21);
        int sel = a->sel_joint == j;
        if (ui_button_id(ui, ui_hash("jointrow", NULL, j), row, "", sel ? BTN_ON : BTN_FLAT)) {
            a->sel_joint = j;
            a->sel_part = -1;
        }
        uint32_t jc = jd->style == JS_MAGNET ? 0xF08A3C : 0xB0B8C0;
        /* colour by glide utilisation from the analysis when available */
        if (a->an_valid && a->an_group == 0) {
            for (int k = 0; k < a->an.njoints; k++)
                if (!strcmp(a->an.joints[k].name, jd->name) && !a->an.joints[k].is_magnet) {
                    double u = a->an.joints[k].u_launch;
                    jc = u > 1 ? COL_BAD : (u > 0.6 ? COL_WARN : COL_GOOD);
                }
        }
        draw_fill_rect(ui->fb, row.x + 5, row.y + 6, 8, 8, jc);
        text_draw(ui->fb, row.x + 20, row.y + 3, jd->name, COL_TEXT, FONT_NORMAL);
        text_draw_right(ui->fb, row.x + row.w - 6, row.y + 4, jstyle_name(jd->style), COL_DIM, FONT_SMALL);
    }
    form_end(&f);
    /* add buttons */
    int bx = r.x + 8, by = r.y + r.h - 146, bw = (r.w - 24) / 3, bh = 24;
    text_draw(ui->fb, bx, by, "Add part", COL_DIM, FONT_SMALL);
    by += 16;
    if (ui_button(ui, rect(bx, by, bw, bh), "+ Wing", BTN_NORMAL)) workshop_add_part(a, PK_SURFACE, ROLE_WING);
    if (ui_button(ui, rect(bx + bw + 4, by, bw, bh), "+ Stab", BTN_NORMAL)) workshop_add_part(a, PK_SURFACE, ROLE_HSTAB);
    if (ui_button(ui, rect(bx + 2 * (bw + 4), by, bw, bh), "+ Fin", BTN_NORMAL)) workshop_add_part(a, PK_SURFACE, ROLE_FIN);
    by += bh + 4;
    if (ui_button(ui, rect(bx, by, bw, bh), "+ Body", BTN_NORMAL)) workshop_add_part(a, PK_BODY, 1);
    if (ui_button(ui, rect(bx + bw + 4, by, bw, bh), "+ Ballast", BTN_NORMAL)) workshop_add_part(a, PK_BALLAST, 0);
    if (ui_button(ui, rect(bx + 2 * (bw + 4), by, bw, bh), "+ Trigger", BTN_NORMAL)) workshop_add_part(a, PK_SURFACE, ROLE_TRIGGER);
    by += bh + 4;
    if (ui_button(ui, rect(bx, by, bw * 3 / 2 + 2, bh), "+ Glue joint", BTN_NORMAL) && d->nparts >= 2) {
        int pa = group_main_body(d, d->parts[a->sel_part >= 0 ? a->sel_part : 0].group);
        int pb = a->sel_part >= 0 ? a->sel_part : 1;
        if (pa < 0 || pa == pb) pa = pb == 0 ? 1 : 0;
        JointDef j = joint_default(pa, pb, JS_BUTT);
        snprintf(j.name, sizeof j.name, "Joint %d", d->njoints + 1);
        int ji = design_add_joint(d, &j);
        if (ji >= 0) {
            a->sel_joint = ji;
            a->sel_part = -1;
        }
    }
    if (ui_button(ui, rect(bx + bw * 3 / 2 + 6, by, bw * 3 / 2 + 2, bh), "+ Magnet joint", BTN_NORMAL) && d->nparts >= 2) {
        int pb = a->sel_part >= 0 ? a->sel_part : d->nparts - 1;
        int pa = pb == 0 ? 1 : 0;
        /* prefer a part from another group as the carrier side */
        for (int i = 0; i < d->nparts; i++)
            if (strcmp(d->parts[i].group, d->parts[pb].group) && d->parts[i].kind == PK_BODY) pa = i;
        JointDef j = joint_default(pa, pb, JS_MAGNET);
        snprintf(j.name, sizeof j.name, "Magnets %d", d->njoints + 1);
        j.auto_geom = 0;
        const Part *pp = &d->parts[pb];
        j.pos[0] = pp->pos[0] + (pp->kind == PK_BODY ? pp->b.length * 0.5 : 20);
        j.pos[2] = pp->pos[2];
        int ji = design_add_joint(d, &j);
        if (ji >= 0) {
            a->sel_joint = ji;
            a->sel_part = -1;
        }
    }
    by += bh + 4;
    if (a->sel_joint >= 0 && ui_button(ui, rect(bx, by, r.w - 16, bh), "Delete selected joint", BTN_DANGER)) {
        design_remove_joint(d, a->sel_joint);
        a->sel_joint = -1;
    }
}

static void right_panel(App *a, Rect r) {
    UI *ui = &a->ui;
    Design *d = &a->design;
    const char *title = "Design";
    char t[96];
    if (a->sel_joint >= 0 && a->sel_joint < d->njoints) {
        snprintf(t, sizeof t, "Joint: %s", d->joints[a->sel_joint].name);
        title = t;
    } else if (a->sel_part >= 0 && a->sel_part < d->nparts) {
        snprintf(t, sizeof t, "%s: %s", partkind_name(d->parts[a->sel_part].kind), d->parts[a->sel_part].name);
        title = t;
    }
    ui_panel(ui, r, title);
    Form f;
    form_begin(&f, ui, rect(r.x, r.y + 26, r.w, r.h - 26), &a->scroll_right, 118);
    if (a->sel_joint >= 0 && a->sel_joint < d->njoints) edit_joint(a, &f);
    else if (a->sel_part >= 0 && a->sel_part < d->nparts) edit_part(a, &f);
    else edit_design(a, &f);
    form_end(&f);
}

/* ------------------------------------------------------------ 3D view */
static void marker_cg(Framebuffer *fb, float x, float y, float r, uint32_t c1, uint32_t c2) {
    draw_fill_circle(fb, x, y, r + 1.5f, 0x000000, 200);
    draw_fill_circle(fb, x, y, r, c1, 255);
    /* two opposite quadrants in c2 */
    for (int q = 0; q < 2; q++) {
        float a0 = (float)(q * M_PI), a1 = a0 + (float)(M_PI / 2);
        draw_fill_tri2d(fb, x, y, x + r * cosf(a0), y + r * sinf(a0), x + r * cosf((a0 + a1) / 2) * 1.4f,
                        y + r * sinf((a0 + a1) / 2) * 1.4f, c2, 255);
        draw_fill_tri2d(fb, x, y, x + r * cosf((a0 + a1) / 2) * 1.4f, y + r * sinf((a0 + a1) / 2) * 1.4f,
                        x + r * cosf(a1), y + r * sinf(a1), c2, 255);
    }
    draw_circle(fb, x, y, r, 0x000000);
}

/* The workshop scene is static between edits: cache the rendered view (colour + pick ids) and only
 * re-rasterise when something that affects it changes. */
typedef struct {
    uint32_t *px;
    int16_t *id;
    int w, h;
    unsigned key;
    int valid;
} ViewCache;
static ViewCache g_vc;

static unsigned view_key(App *a, Rect v) {
    unsigned h = 2166136261u;
#define MIXK(ptr, n)                                                                                                   \
    do {                                                                                                               \
        const unsigned char *q_ = (const unsigned char *)(ptr);                                                        \
        for (size_t i_ = 0; i_ < (size_t)(n); i_++) h = (h ^ q_[i_]) * 16777619u;                                      \
    } while (0)
    MIXK(&v, sizeof v);
    MIXK(&a->view, sizeof a->view);
    MIXK(&a->cam_yaw, sizeof a->cam_yaw);
    MIXK(&a->cam_pitch, sizeof a->cam_pitch);
    MIXK(&a->cam_dist, sizeof a->cam_dist);
    MIXK(&a->cam_target, sizeof a->cam_target);
    MIXK(&a->sel_part, sizeof a->sel_part);
    MIXK(&a->sel_joint, sizeof a->sel_joint);
    MIXK(&a->xray, sizeof a->xray);
    MIXK(&a->show_markers, sizeof a->show_markers);
    MIXK(&a->an_valid, sizeof a->an_valid);
    MIXK(&a->an.cg_x_mm, sizeof a->an.cg_x_mm);
    MIXK(&a->an.np_x_mm, sizeof a->an.np_x_mm);
    MIXK(&a->an.cg_z_mm, sizeof a->an.cg_z_mm);
    MIXK(&a->design, sizeof a->design);
#undef MIXK
    return h;
}

static void view3d(App *a, Rect v) {
    UI *ui = &a->ui;
    Framebuffer *fb = &a->fb;
    Input *in = &a->in;
    setup_camera(a, v);
    fb_set_clip(fb, v.x, v.y, v.x + v.w, v.y + v.h);
    unsigned key = view_key(a, v);
    int cached = !fb->accelerated && g_vc.valid && g_vc.key == key && g_vc.w == v.w && g_vc.h == v.h && !a->geom_dirty;
    if (cached) {
        for (int y = 0; y < v.h; y++) {
            memcpy(&fb->px[(v.y + y) * fb->w + v.x], &g_vc.px[y * v.w], sizeof(uint32_t) * (size_t)v.w);
            memcpy(&fb->id[(v.y + y) * fb->w + v.x], &g_vc.id[y * v.w], sizeof(int16_t) * (size_t)v.w);
        }
        goto overlay;
    }
    SceneOpts o;
    scene_opts_default(&o);
    o.ground = GROUND_WORKBENCH;
    o.headlight = 1;
    o.write_ids = 1;
    o.xray = a->xray;
    double zmin = 1e9;
    for (int i = 0; i < a->as->ncoll; i++) zmin = fmin(zmin, a->as->coll[i].p.z - a->as->coll[i].r);
    o.bench_z = (zmin < 1e8 ? zmin : 0) - 0.01;
    o.bench_cx = a->cam_target.x;
    o.bench_cy = a->cam_target.y;
    o.highlight_dpart = a->sel_joint < 0 ? a->sel_part : -1;
    scene_draw_environment(fb, &a->ws_cam, &o);
    BodyPose pose = {v3(0, 0, 0), quat_identity(), v3(0, 0, 0)};
    scene_draw_meshes(fb, &a->ws_cam, &a->mesh, a->as, &pose, NULL, &o);
    {
    Camera *cam = &a->ws_cam;
    /* markers */
    if (a->show_markers) {
        /* joints */
        for (int j = 0; j < a->as->njoints; j++) {
            const SimJoint *sj = &a->as->joints[j];
            float sx, sy, dw;
            F3 p = f3((float)sj->p.x, (float)sj->p.y, (float)sj->p.z);
            if (!camera_project(cam, p, &sx, &sy, &dw)) continue;
            int selj = sj->djoint >= 0 && sj->djoint == a->sel_joint;
            uint32_t c = sj->is_magnet ? 0xF08A3C : 0xC8D0D8;
            if (sj->is_magnet) {
                for (int q = 0; q < sj->pairs; q++) {
                    double off = (q - 0.5 * (sj->pairs - 1)) * sj->spacing;
                    V3 mp = v3_madd(sj->p, sj->l, off);
                    if (camera_project(cam, f3((float)mp.x, (float)mp.y, (float)mp.z), &sx, &sy, &dw))
                        draw_fill_circle(fb, sx, sy, selj ? 6 : 4, c, 255);
                }
            } else {
                draw_fill_rect(fb, (int)sx - (selj ? 4 : 2), (int)sy - (selj ? 4 : 2), selj ? 8 : 5, selj ? 8 : 5, selj ? COL_ACCENT : c);
            }
        }
        /* hook */
        if (a->as->hook_part >= 0) {
            float sx, sy, dw;
            V3 h = a->as->hook;
            if (camera_project(cam, f3((float)h.x, (float)h.y, (float)h.z), &sx, &sy, &dw)) {
                draw_circle(fb, sx, sy, 5, 0xFFE070);
                text_draw(fb, (int)sx + 7, (int)sy - 6, "hook", 0xFFE070, FONT_SMALL);
            }
        }
        /* CG and neutral point */
        if (a->an_valid) {
            V3 cg = design_to_body_pt(v3(a->an.cg_x_mm, 0, a->an.cg_z_mm));
            V3 np = design_to_body_pt(v3(a->an.np_x_mm, 0, a->an.cg_z_mm));
            float sx, sy, dw;
            if (camera_project(cam, f3((float)np.x, (float)np.y, (float)np.z), &sx, &sy, &dw)) {
                draw_fill_tri2d(fb, sx - 7, sy + 6, sx + 7, sy + 6, sx, sy - 7, 0x3FA7FF, 255);
                text_draw(fb, (int)sx + 9, (int)sy - 4, "NP", 0x3FA7FF, FONT_SMALL);
            }
            if (camera_project(cam, f3((float)cg.x, (float)cg.y, (float)cg.z), &sx, &sy, &dw)) {
                marker_cg(fb, sx, sy, 7, 0xFFFFFF, 0x111111);
                text_draw(fb, (int)sx + 10, (int)sy + 2, "CG", 0xFFFFFF, FONT_SMALL);
            }
        }
    }
    }
    /* store the rendered view for the next frames */
    if (g_vc.w != v.w || g_vc.h != v.h) {
        free(g_vc.px);
        free(g_vc.id);
        g_vc.px = malloc(sizeof(uint32_t) * (size_t)v.w * v.h);
        g_vc.id = malloc(sizeof(int16_t) * (size_t)v.w * v.h);
        g_vc.w = v.w;
        g_vc.h = v.h;
    }
    if (g_vc.px && g_vc.id) {
        for (int y = 0; y < v.h; y++) {
            memcpy(&g_vc.px[y * v.w], &fb->px[(v.y + y) * fb->w + v.x], sizeof(uint32_t) * (size_t)v.w);
            memcpy(&g_vc.id[y * v.w], &fb->id[(v.y + y) * fb->w + v.x], sizeof(int16_t) * (size_t)v.w);
        }
        g_vc.key = key;
        g_vc.valid = 1;
    }
overlay:;
    Camera *cam = &a->ws_cam;
    /* view toolbar */
    static const char *views[] = {"3D", "Top", "Side", "Front"};
    int vm = a->view;
    Rect tb = rect(v.x + 8, v.y + 8, 260, 26);
    draw_round_rect(fb, tb.x - 4, tb.y - 3, tb.w + 330, tb.h + 6, 5, 0x11161C, 200);
    if (ui_tabs(ui, tb, views, 4, &vm)) a->view = (ViewMode)vm;
    if (ui_button(ui, rect(v.x + 228, v.y + 8, 64, 26), "X-ray", a->xray ? BTN_ON : BTN_NORMAL)) a->xray = !a->xray;
    if (ui_button(ui, rect(v.x + 296, v.y + 8, 74, 26), "Markers", a->show_markers ? BTN_ON : BTN_NORMAL)) a->show_markers = !a->show_markers;
    if (ui_button(ui, rect(v.x + 374, v.y + 8, 50, 26), "Fit", BTN_NORMAL)) workshop_reset_camera(a);
    if (ui_button(ui, rect(v.x + 428, v.y + 8, 160, 26), "Fly it!  (F3)", BTN_PRIMARY)) {
        a->mode = MODE_FLIGHT;
        app_start_flight(a);
    }
    /* legend */
    if (a->show_markers)
        text_draw(fb, v.x + 10, v.y + v.h - 20, "CG = balance point   NP = neutral point   squares = glue joints   orange = magnets",
                  0xB8C4D0, FONT_SMALL);
    /* interaction */
    int over = rect_in(v, in->mx, in->my) && !a->ui.mouse_used && !a->modal && !a->ui.open_id;
    if (over && in->mpressed[0]) {
        a->orbiting = 1;
        a->last_mx = in->mx;
        a->last_my = in->my;
        a->ui.drag_x0 = in->mx;
        a->ui.drag_y0 = in->my;
    }
    if (over && (in->mpressed[1] || in->mpressed[2])) {
        a->panning = 1;
        a->last_mx = in->mx;
        a->last_my = in->my;
    }
    if (a->orbiting) {
        if (in->mdown[0]) {
            int dx = in->mx - a->last_mx, dy = in->my - a->last_my;
            if (a->view == VIEW_3D) {
                a->cam_yaw -= dx * 0.008f;
                a->cam_pitch += dy * 0.008f;
                if (a->cam_pitch > 1.5f) a->cam_pitch = 1.5f;
                if (a->cam_pitch < -1.2f) a->cam_pitch = -1.2f;
            } else if (dx || dy) {
                a->panning = 1;
            }
            a->last_mx = in->mx;
            a->last_my = in->my;
        } else {
            /* click without drag = pick */
            if (abs(in->mx - a->ui.drag_x0) < 4 && abs(in->my - a->ui.drag_y0) < 4 && rect_in(v, in->mx, in->my)) {
                int id = fb->id[in->my * fb->w + in->mx];
                if (id >= 0 && id < a->as->nparts) {
                    a->sel_part = a->as->parts[id].dpart;
                    a->sel_joint = -1;
                } else {
                    a->sel_part = -1;
                    a->sel_joint = -1;
                }
            }
            a->orbiting = 0;
        }
    }
    if (a->panning) {
        if (in->mdown[1] || in->mdown[2] || in->mdown[0]) {
            int dx = in->mx - a->last_mx, dy = in->my - a->last_my;
            F3 r = f3(cam->view.m[0][0], cam->view.m[0][1], cam->view.m[0][2]);
            F3 u = f3(cam->view.m[1][0], cam->view.m[1][1], cam->view.m[1][2]);
            double k = a->cam_dist * 0.0016;
            a->cam_target = v3_add(a->cam_target, v3(-(r.x * dx - u.x * dy) * k, -(r.y * dx - u.y * dy) * k, -(r.z * dx - u.z * dy) * k));
            a->last_mx = in->mx;
            a->last_my = in->my;
        } else {
            a->panning = 0;
        }
    }
    if (over && in->wheel) {
        a->cam_dist *= powf(0.88f, (float)in->wheel);
        if (a->cam_dist < 0.05f) a->cam_dist = 0.05f;
        if (a->cam_dist > 20) a->cam_dist = 20;
    }
    fb_reset_clip(fb);
}

/* ------------------------------------------------------------ keys */
static void workshop_keys(App *a) {
    Input *in = &a->in;
    if (a->ui.keys_captured || a->modal || in->ctrl) return;
    Design *d = &a->design;
    if (input_key(in, '1')) a->view = VIEW_3D;
    if (input_key(in, '2')) a->view = VIEW_TOP;
    if (input_key(in, '3')) a->view = VIEW_SIDE;
    if (input_key(in, '4')) a->view = VIEW_FRONT;
    if (input_key(in, 'x')) a->xray = !a->xray;
    if (input_key(in, 'm')) a->show_markers = !a->show_markers;
    if (a->sel_part >= 0 && a->sel_part < d->nparts) {
        Part *p = &d->parts[a->sel_part];
        double s = in->shift ? 10 : 1;
        if (input_key(in, PLAT_KEY_LEFT)) p->pos[0] -= s;
        if (input_key(in, PLAT_KEY_RIGHT)) p->pos[0] += s;
        if (input_key(in, PLAT_KEY_UP)) p->pos[2] += s;
        if (input_key(in, PLAT_KEY_DOWN)) p->pos[2] -= s;
        if (input_key(in, PLAT_KEY_PGUP)) p->pos[1] += s;
        if (input_key(in, PLAT_KEY_PGDN)) p->pos[1] -= s;
        if (input_key(in, PLAT_KEY_DELETE)) {
            design_remove_part(d, a->sel_part);
            a->sel_part = -1;
        }
    }
    if (input_key(in, PLAT_KEY_ESC)) {
        a->sel_part = -1;
        a->sel_joint = -1;
    }
}

void workshop_frame(App *a, Rect area) {
    Rect left = rect(area.x, area.y, LEFT_W, area.h);
    Rect right = rect(area.x + area.w - RIGHT_W, area.y, RIGHT_W, area.h);
    int cx = left.x + left.w, cw = right.x - cx;
    Rect bottom = rect(cx, area.y + area.h - BOTTOM_H, cw, BOTTOM_H);
    Rect view = rect(cx, area.y, cw, area.h - BOTTOM_H);
    if (a->sel_part >= a->design.nparts) a->sel_part = -1;
    if (a->sel_joint >= a->design.njoints) a->sel_joint = -1;
    /* panels first so they claim the mouse before the 3D view */
    left_panel(a, left);
    right_panel(a, right);
    panels_analysis(a, bottom);
    view3d(a, view);
    workshop_keys(a);
}
