/*
 * assembly.c - compile a Design into simulation primitives (see assembly.h).
 */
#include "assembly.h"
#include "geometry.h"
#include "materials.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

/* ------------------------------------------------------------ mass accum */
typedef struct {
    double m;
    V3 s1;  /* sum m p */
    M3 io;  /* inertia about assembly origin */
} MassAcc;

static void macc_point(MassAcc *a, double m, V3 p, M3 self) {
    if (m <= 0) return;
    a->m += m;
    a->s1 = v3_madd(a->s1, p, m);
    a->io = m3_add(a->io, m3_add(m3_point_inertia(m, p), self));
}

static void macc_finish(const MassAcc *a, double *m, V3 *cg, M3 *Icg) {
    *m = a->m;
    if (a->m <= 0) {
        *cg = v3(0, 0, 0);
        *Icg = m3_zero();
        return;
    }
    *cg = v3_scale(a->s1, 1.0 / a->m);
    *Icg = m3_add(a->io, m3_scale(m3_point_inertia(a->m, *cg), -1));
}

static void warn(Assembly *as, const char *fmt, ...) {
    if (as->nwarn >= MAX_WARN) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(as->warn[as->nwarn++], 128, fmt, ap);
    va_end(ap);
}

static int group_index(Assembly *as, const char *g) {
    for (int i = 0; i < as->ngroups; i++)
        if (!strcmp(as->groups[i], g)) return i;
    if (as->ngroups < MAX_GROUPS) {
        snprintf(as->groups[as->ngroups], NAME_LEN, "%s", g);
        return as->ngroups++;
    }
    return 0;
}

/* ------------------------------------------------------ surface structure */
static double edge_taper(const SurfaceDef *s, double xi) {
    double f = 1;
    if (s->le == EDGE_AIRFOILED && xi < 0.15) f *= 0.4 + 0.6 * xi / 0.15;
    else if (s->le == EDGE_ROUNDED && xi < 0.03) f *= 0.8;
    if (s->te == EDGE_AIRFOILED && xi > 0.5) f *= 1 - 0.75 * (xi - 0.5) / 0.5;
    else if (s->te == EDGE_ROUNDED && xi > 0.97) f *= 0.8;
    return f;
}

/* areal density kg/m^2 at chord station xi for chord c (m) */
static double surf_areal(const SurfaceDef *s, double xi, double c) {
    const Material *m = mat_by_id(s->mat);
    double zc, yt;
    airfoil_shape(s->af, s->thick_pct * 0.01, s->camber_pct * 0.01, xi, &zc, &yt);
    double tloc = 2 * yt * c; /* m */
    double rho = 0;
    switch (s->st) {
    case ST_SHEET: rho = m->density * s->sheet_t * 1e-3 * edge_taper(s, xi); break;
    case ST_FOLDED_PAPER: rho = m->density * s->sheet_t * 1e-3 * (s->layers > 0 ? s->layers : 1); break;
    case ST_SOLID: rho = m->density * tloc; break;
    case ST_PRINTED: {
        double w = s->wall * 1e-3;
        rho = m->density * (2 * w + s->infill * 0.01 * fmax(0, tloc - 2 * w));
        break;
    }
    case ST_BUILT_UP: {
        const Material *cv = mat_by_id(s->cover);
        double tc = cv->nstock > 0 ? cv->stock[0] : 0.03e-3;
        double cover = 2 * cv->density * tc * 1.04;
        double ribs = m->density * s->sheet_t * 1e-3 * tloc / fmax(s->rib_spacing * 1e-3, 0.005);
        rho = cover + ribs;
        break;
    }
    default: break;
    }
    rho += 2 * s->decor_gsm * 1e-3;
    return rho;
}

/* line mass (kg/m along span) of spars for built-up wings, and their chord position */
static int surf_lines(const SurfaceDef *s, double c, double *mu, double *xi) {
    if (s->st != ST_BUILT_UP) return 0;
    const Material *sp = mat_by_id(s->spar_mat);
    const Material *fr = mat_by_id(s->mat);
    double tmax = s->thick_pct * 0.01 * c;
    mu[0] = sp->density * s->spar_w * 1e-3 * s->spar_h * 1e-3;
    xi[0] = 0.30;
    double le = fmax(0.5 * tmax, 1.5e-3);
    mu[1] = sp->density * le * le;
    xi[1] = 0.02;
    double te = 0.5 * 0.10 * c * fmax(1.5e-3, 0.25 * tmax);
    mu[2] = fr->density * te;
    xi[2] = 0.95;
    return 3;
}

/* bending section modulus (m^3) and allowable stress (Pa) of a surface root */
static double surf_section(const SurfaceDef *s, double c, double *sigma, double *shear, double *tarea) {
    const Material *m = mat_by_id(s->mat);
    double t = surf_section_thickness(s, c * 1e3) * 1e-3;
    *shear = m->shear;
    *tarea = c * t;
    switch (s->st) {
    case ST_SHEET:
        *sigma = m->mor;
        return c * t * t / 6;
    case ST_FOLDED_PAPER:
        *sigma = m->mor;
        return 2.0 * c * t * t / 6;
    case ST_SOLID:
        *sigma = m->mor;
        return 0.10 * c * t * t;
    case ST_PRINTED:
        *sigma = m->mor_cross; /* wings are usually printed standing: bending across layers */
        *tarea = 2 * c * s->wall * 1e-3;
        return s->wall * 1e-3 * c * t * 0.7;
    case ST_BUILT_UP: {
        const Material *sp = mat_by_id(s->spar_mat);
        *sigma = sp->mor;
        *shear = sp->shear;
        *tarea = s->spar_w * s->spar_h * 1e-6;
        return s->spar_w * 1e-3 * sq(s->spar_h * 1e-3) / 6;
    }
    default: *sigma = m->mor; return c * t * t / 6;
    }
}

/* ------------------------------------------------------------ parts */
static void surface_mass(const Part *p, int side, MassAcc *acc, double *area) {
    const SurfaceDef *s = &p->s;
    Section sec[MAX_SECTIONS];
    int ns = surf_sections(s, sec);
    const int NS = 8, NC = 10;
    *area = 0;
    for (int k = 0; k < ns - 1; k++) {
        double e0 = sec[k].eta, e1 = sec[k + 1].eta;
        double pspan = s->panel[k].span * 1e-3;
        for (int js = 0; js < NS; js++) {
            double em = e0 + (js + 0.5) / NS * (e1 - e0);
            V3 le;
            double cmm, tw;
            sec_interp(sec, ns, em, &le, &cmm, &tw, NULL);
            double c = cmm * 1e-3, ds = pspan / NS;
            *area += c * ds;
            for (int ic = 0; ic < NC; ic++) {
                double xi = (ic + 0.5) / NC;
                double zc, yt;
                airfoil_shape(s->af, s->thick_pct * 0.01, s->camber_pct * 0.01, xi, &zc, &yt);
                double dm = surf_areal(s, xi, c) * c * ds / NC;
                V3 pl = surf_point_local(s, sec, ns, em, xi, zc * cmm);
                V3 pd = surf_local_to_design(p, pl, side);
                macc_point(acc, dm, design_to_body_pt(pd), m3_zero());
            }
            double mu[3], xl[3];
            int nl = surf_lines(s, c, mu, xl);
            for (int q = 0; q < nl; q++) {
                V3 pl = surf_point_local(s, sec, ns, em, xl[q], 0);
                macc_point(acc, mu[q] * ds, design_to_body_pt(surf_local_to_design(p, pl, side)), m3_zero());
            }
        }
    }
}

static double ellipse_perim(double a, double b) { /* full axes */
    a *= 0.5;
    b *= 0.5;
    double h = sq(a - b) / fmax(sq(a + b), 1e-18);
    return M_PI * (a + b) * (1 + 3 * h / (10 + sqrt(4 - 3 * h)));
}

static void body_mass(const Part *p, MassAcc *acc) {
    const BodyDef *b = &p->b;
    const Material *m = mat_by_id(b->mat);
    Station st[MAX_STATIONS];
    int n = body_stations(b, st, 32);
    double dx = (n > 1 ? (st[1].x - st[0].x) : b->length) * 1e-3;
    double scale = 1;
    if (b->kind == BK_PROFILE && b->nprof >= 3) {
        double sum = 0;
        for (int i = 0; i < n; i++) sum += (st[i].ztop - st[i].zbot) * 1e-3 * dx;
        double pa = fabs(poly_area(b->prof_x, b->prof_z, b->nprof)) * 1e-6;
        if (sum > 1e-12) scale = pa / sum;
    }
    for (int i = 0; i < n; i++) {
        double h = (st[i].ztop - st[i].zbot) * 1e-3 * (b->kind == BK_PROFILE ? scale : 1);
        double w = 2 * st[i].halfw * 1e-3;
        double A, perim;
        int round = (b->kind == BK_LOFT || b->kind == BK_TUBE);
        perim = round ? ellipse_perim(w, h) : 2 * (w + h);
        double full = round ? M_PI * 0.25 * w * h : w * h;
        double wall = b->wall * 1e-3;
        switch (b->st) {
        case BS_HOLLOW: A = fmin(full, perim * wall); break;
        case BS_PRINTED: A = fmin(full, perim * wall + b->infill * 0.01 * fmax(0, full - perim * wall)); break;
        default: A = full; break;
        }
        double dm = m->density * A * dx + b->decor_gsm * 1e-3 * perim * dx;
        V3 pd = body_local_to_design(p, v3(st[i].x, 0, 0.5 * (st[i].ztop + st[i].zbot)));
        M3 self = m3_zero();
        self.m[0][0] = dm * (w * w + h * h) / 12;
        self.m[1][1] = dm * (dx * dx + h * h) / 12;
        self.m[2][2] = dm * (dx * dx + w * w) / 12;
        macc_point(acc, dm, design_to_body_pt(pd), self);
    }
}

static double ballast_mass_kg(const BallastDef *bl) {
    const BallastItem *it = ballast_by_id(bl->item);
    if (it->mass > 0) return it->mass * (bl->count > 0 ? bl->count : 0);
    return bl->grams * 1e-3;
}

static void ballast_mass(const Part *p, MassAcc *acc) {
    const BallastItem *it = ballast_by_id(p->bl.item);
    double m = ballast_mass_kg(&p->bl);
    const Material *mat = mat_by_id(it->material);
    double r = cbrt(3 * m / (4 * M_PI * fmax(mat->density, 100)));
    M3 self = m3_identity();
    self = m3_scale(self, 0.4 * m * r * r);
    macc_point(acc, m, design_to_body_pt(v3(p->pos[0], p->pos[1], p->pos[2])), self);
}

/* ------------------------------------------------------------ aero setup */
static void surface_aero_params(const Part *p, double *AR, double *sweep_qc, double *sweep_le, double *mean_c) {
    const SurfaceDef *s = &p->s;
    double area_side = surface_area(s) * (s->mirror ? 0.5 : 1) * 1e-6;
    double semi = 0;
    double wq = 0, wl = 0, wa = 0, c0 = s->root_chord;
    for (int k = 0; k < s->npanels; k++) {
        const Panel *pn = &s->panel[k];
        double a = 0.5 * (c0 + pn->tip_chord) * pn->span;
        double dy = pn->span * cos(pn->dihedral * DEG2RAD);
        double dxle = dy * tan(pn->sweep * DEG2RAD);
        double dxqc = dxle + 0.25 * (pn->tip_chord - c0);
        wq += a * atan2(dxqc, fmax(dy, 1e-9));
        wl += a * pn->sweep * DEG2RAD;
        wa += a;
        semi += pn->span;
        c0 = pn->tip_chord;
    }
    semi *= 1e-3;
    *sweep_qc = wa > 0 ? wq / wa : 0;
    *sweep_le = wa > 0 ? wl / wa : 0;
    *mean_c = semi > 0 ? area_side / semi : 0.05;
    int offset_pair = s->mirror && fabs(p->pos[1]) > 1.0;
    if (s->mirror && !offset_pair) {
        *AR = sq(2 * semi) / fmax(2 * area_side, 1e-9);
    } else if (fabs(s->roll) > 45 || offset_pair) {
        *AR = 1.55 * semi * semi / fmax(area_side, 1e-9); /* end-plated by fuselage / stabiliser */
    } else {
        *AR = 2.0 * semi * semi / fmax(area_side, 1e-9); /* root on a body acts as a reflection plane */
    }
}

static void build_surface_strips(Assembly *as, int spi, const Part *p, int side, int surf) {
    SimPart *sp = &as->parts[spi];
    const SurfaceDef *s = &p->s;
    Section sec[MAX_SECTIONS];
    int ns = surf_sections(s, sec);
    double total = 0;
    for (int k = 0; k < s->npanels; k++) total += s->panel[k].span;
    int ntot = s->role == ROLE_TRIGGER ? 3 : (s->role == ROLE_WING ? 14 : 8);
    double semi_proj = surface_semispan(s);
    sp->strip0 = as->nstrips;
    for (int k = 0; k < ns - 1; k++) {
        int nk = (int)lround(ntot * s->panel[k].span / fmax(total, 1e-9));
        if (nk < 2) nk = 2;
        for (int j = 0; j < nk && as->nstrips < MAX_STRIPS; j++) {
            double e0 = sec[k].eta + (double)j / nk * (sec[k + 1].eta - sec[k].eta);
            double e1 = sec[k].eta + (double)(j + 1) / nk * (sec[k + 1].eta - sec[k].eta);
            double em = 0.5 * (e0 + e1);
            V3 q0 = surf_point_local(s, sec, ns, e0, 0.25, 0);
            V3 q1 = surf_point_local(s, sec, ns, e1, 0.25, 0);
            V3 qm = surf_point_local(s, sec, ns, em, 0.25, 0);
            V3 le, cl, nl, sl;
            double c;
            surf_frame_local(s, sec, ns, em, &le, &c, &cl, &nl, &sl);
            V3 cstream = v3_norm(v3_sub(surf_point_local(s, sec, ns, em, 1, 0), surf_point_local(s, sec, ns, em, 0, 0)));
            double cn = c * fabs(v3_dot(cstream, cl));
            Strip *st = &as->strips[as->nstrips++];
            st->part = spi;
            st->surf = surf;
            st->hs = -1;
            st->p = design_to_body_pt(surf_local_to_design(p, qm, side));
            st->ec = v3_neg(design_to_body_dir(surf_dir_to_design(p, cl, side)));
            st->en = design_to_body_dir(surf_dir_to_design(p, nl, side));
            st->es = v3_norm(v3_cross(st->ec, st->en));
            st->chord = cn * 1e-3;
            st->width = v3_len(v3_sub(q1, q0)) * 1e-3;
            st->eta = semi_proj > 0 ? clampd(fabs(qm.y) / semi_proj, 0, 1) : em;
            st->flap = 0;
            if (s->flap_chord > 0 && st->eta >= s->flap_from - 1e-9 && st->eta <= s->flap_to + 1e-9) {
                /* aileron differential: + rolls right (right TE up, left TE down) */
                double d = s->flap_defl - side * s->flap_diff;
                st->flap = d * DEG2RAD;
            }
        }
    }
    sp->nstrip = as->nstrips - sp->strip0;
    /* horseshoe */
    if (as->nhs < MAX_HS && sp->nstrip > 0) {
        Horseshoe *h = &as->hs[as->nhs];
        h->part = spi;
        h->dpart = sp->dpart;
        h->strip0 = sp->strip0;
        h->nstrip = sp->nstrip;
        V3 a = design_to_body_pt(surf_local_to_design(p, surf_point_local(s, sec, ns, 0, 0.25, 0), side));
        V3 b = design_to_body_pt(surf_local_to_design(p, surf_point_local(s, sec, ns, 1, 0.25, 0), side));
        /* tip vortex rolls up slightly inboard */
        b = v3_lerp(a, b, 0.92);
        V3 es = as->strips[sp->strip0].es;
        if (v3_dot(v3_sub(b, a), es) < 0) {
            V3 t = a;
            a = b;
            b = t;
        }
        h->a = a;
        h->b = b;
        h->span = v3_len(v3_sub(b, a));
        h->core = 0.15 * as->surf[surf].mean_chord + 0.002;
        sp->hs = as->nhs;
        for (int i = 0; i < sp->nstrip; i++) as->strips[sp->strip0 + i].hs = as->nhs;
        as->nhs++;
    }
    /* collision spheres: LE and TE of each section + mid tip */
    sp->coll0 = as->ncoll;
    for (int k = 0; k < ns && as->ncoll + 3 <= MAX_COLL; k++) {
        double t = surf_section_thickness(s, sec[k].chord);
        double r = fmax(2.0, 0.5 * t) * 1e-3;
        double xs[3] = {0.0, 1.0, 0.5};
        int nx = (k == ns - 1) ? 3 : 2;
        for (int q = 0; q < nx; q++) {
            CollSphere *cs = &as->coll[as->ncoll++];
            cs->part = spi;
            cs->r = r;
            cs->p = design_to_body_pt(surf_local_to_design(p, surf_point_local(s, sec, ns, sec[k].eta, xs[q], 0), side));
        }
    }
    sp->ncoll = as->ncoll - sp->coll0;
}

static void build_body_stations(Assembly *as, int spi, const Part *p) {
    SimPart *sp = &as->parts[spi];
    const BodyDef *b = &p->b;
    Station st[MAX_STATIONS];
    int n = body_stations(b, st, 16);
    double dx = (n > 1 ? st[1].x - st[0].x : b->length) * 1e-3;
    int round = (b->kind == BK_LOFT || b->kind == BK_TUBE);
    double cdc_y, cdc_z;
    switch (b->kind) {
    case BK_PROFILE: cdc_y = 1.9; cdc_z = 1.2; break;
    case BK_STICK: cdc_y = 2.0; cdc_z = 2.0; break;
    default: cdc_y = 1.2; cdc_z = 1.2; break;
    }
    double frontal = 0;
    for (int i = 0; i < n; i++) {
        double w = 2 * st[i].halfw * 1e-3, h = (st[i].ztop - st[i].zbot) * 1e-3;
        double f = round ? M_PI * 0.25 * w * h : w * h;
        if (f > frontal) frontal = f;
    }
    sp->stat0 = as->nstat;
    double prevSy = 0, prevSz = 0;
    for (int i = 0; i < n && as->nstat < MAX_BSTAT; i++) {
        BodyStation *bs = &as->stat[as->nstat++];
        double w = 2 * st[i].halfw * 1e-3, h = (st[i].ztop - st[i].zbot) * 1e-3;
        bs->part = spi;
        bs->p = design_to_body_pt(body_local_to_design(p, v3(st[i].x, 0, 0.5 * (st[i].ztop + st[i].zbot))));
        bs->ex = v3(1, 0, 0);
        bs->ey = v3(0, 1, 0);
        bs->ez = v3(0, 0, 1);
        bs->dx = dx;
        bs->w = w;
        bs->h = h;
        double Sy = M_PI * 0.25 * h * h, Sz = M_PI * 0.25 * w * w;
        bs->dSa_y = fmax(0, Sy - prevSy);
        bs->dSa_z = fmax(0, Sz - prevSz);
        prevSy = Sy;
        prevSz = Sz;
        bs->perim = round ? ellipse_perim(w, h) : 2 * (w + h);
        bs->cdc_y = cdc_y;
        bs->cdc_z = cdc_z;
        bs->frontal = (i == 0) ? frontal : 0;
        bs->cd_front = 0.05 + 0.75 * sq(clampd(b->nose_blunt, 0, 1));
        bs->length = b->length * 1e-3;
    }
    sp->nstat = as->nstat - sp->stat0;
    /* collision spheres */
    sp->coll0 = as->ncoll;
    for (int i = 0; i < n && as->ncoll + 2 <= MAX_COLL; i += (i == n - 2 ? 1 : 2)) {
        double hh = (st[i].ztop - st[i].zbot);
        double r = fmax(1.5, fmin(fmin(st[i].halfw, 0.5 * hh), 8.0));
        CollSphere *c1 = &as->coll[as->ncoll++];
        c1->part = spi;
        c1->r = r * 1e-3;
        c1->p = design_to_body_pt(body_local_to_design(p, v3(st[i].x, 0, st[i].zbot + r)));
        CollSphere *c2 = &as->coll[as->ncoll++];
        c2->part = spi;
        c2->r = r * 1e-3;
        c2->p = design_to_body_pt(body_local_to_design(p, v3(st[i].x, 0, st[i].ztop - r)));
    }
    /* nose & tail tips */
    if (as->ncoll + 2 <= MAX_COLL) {
        double r = 1.5;
        CollSphere *c = &as->coll[as->ncoll++];
        c->part = spi;
        c->r = r * 1e-3;
        c->p = design_to_body_pt(body_local_to_design(p, v3(st[0].x - 0.5 * dx * 1e3 + r, 0, 0.5 * (st[0].ztop + st[0].zbot))));
        c = &as->coll[as->ncoll++];
        c->part = spi;
        c->r = r * 1e-3;
        c->p = design_to_body_pt(body_local_to_design(p, v3(st[n - 1].x + 0.5 * dx * 1e3 - r, 0, 0.5 * (st[n - 1].ztop + st[n - 1].zbot))));
    }
    sp->ncoll = as->ncoll - sp->coll0;
}

/* ------------------------------------------------------------ joints */
static double part_thickness_mm(const Part *p) {
    if (p->kind == PK_SURFACE) return surf_root_thickness(&p->s);
    if (p->kind == PK_BODY) return p->b.width;
    return 5;
}

static const Material *part_material(const Part *p) {
    if (p->kind == PK_SURFACE) return mat_by_id(p->s.st == ST_BUILT_UP ? p->s.spar_mat : p->s.mat);
    if (p->kind == PK_BODY) return mat_by_id(p->b.mat);
    return mat_by_id(ballast_by_id(p->bl.item)->material);
}

static double body_zbot_at(const Part *p, double xdesign) {
    Station st[MAX_STATIONS];
    int n = body_stations(&p->b, st, 32);
    double lx = xdesign - p->pos[0];
    int best = 0;
    for (int i = 1; i < n; i++)
        if (fabs(st[i].x - lx) < fabs(st[best].x - lx)) best = i;
    return p->pos[2] + st[best].zbot;
}
static double body_width_at(const Part *p, double xdesign) {
    Station st[MAX_STATIONS];
    int n = body_stations(&p->b, st, 32);
    double lx = xdesign - p->pos[0];
    int best = 0;
    for (int i = 1; i < n; i++)
        if (fabs(st[i].x - lx) < fabs(st[best].x - lx)) best = i;
    return 2 * st[best].halfw;
}

/* auto joint geometry in design frame */
static void joint_auto_geom(const Design *d, JointDef *jd, const Assembly *as, const int *d2sp) {
    const Part *pa = &d->parts[jd->a], *pb = &d->parts[jd->b];
    V3 pos, nrm = v3(0, 0, 1);
    double blen = 10, bw = 5;
    V3 cga = v3(0, 0, 0), cgb = v3(0, 0, 0);
    if (d2sp[jd->a] >= 0) cga = body_to_design_pt(as->parts[d2sp[jd->a]].cg);
    if (d2sp[jd->b] >= 0) cgb = body_to_design_pt(as->parts[d2sp[jd->b]].cg);
    if (pb->kind == PK_SURFACE) {
        const SurfaceDef *s = &pb->s;
        pos = surf_local_to_design(pb, v3(0.25 * s->root_chord, 0, 0), +1);
        if (s->mirror && fabs(pb->pos[1]) <= 1.0) pos.y = 0;
        blen = s->root_chord;
        if (fabs(s->roll) >= 45) {
            double dih = s->npanels > 0 ? s->panel[0].dihedral * DEG2RAD : 0;
            nrm = v3_norm(surf_dir_to_design(pb, v3(0, cos(dih), sin(dih)), +1));
        } else {
            nrm = v3(0, 0, cgb.z >= cga.z ? 1 : -1);
        }
        double tchild = surf_root_thickness(s);
        double wpar = pa->kind == PK_BODY ? body_width_at(pa, pos.x) : part_thickness_mm(pa);
        switch (jd->style) {
        case JS_FOLD:
        case JS_BUTT: bw = tchild; break;
        case JS_SADDLE:
        case JS_SLOT: bw = fmax(tchild, fmin(wpar, s->root_chord)); break;
        case JS_LAP: blen = fmin(25, 0.3 * s->root_chord); bw = fmax(tchild, 8); break;
        default: bw = tchild; break;
        }
    } else if (pb->kind == PK_BODY) {
        double xm = pb->pos[0] + 0.5 * pb->b.length;
        pos = v3(xm, pb->pos[1], body_zbot_at(pb, xm));
        nrm = v3(0, 0, cgb.z >= cga.z ? 1 : -1);
        if (nrm.z < 0) pos.z = pb->pos[2]; /* hanging below: top of child */
        blen = pb->b.length;
        bw = pb->b.width;
        if (pa->kind == PK_BODY) bw = fmin(bw, body_width_at(pa, xm));
    } else {
        pos = v3(pb->pos[0], pb->pos[1], pb->pos[2]);
        nrm = v3(0, 0, 1);
        double m = ballast_mass_kg(&pb->bl);
        double side = cbrt(m / 1650.0) * 1e3;
        blen = bw = fmax(6, 1.3 * side);
    }
    if (jd->style == JS_MAGNET) {
        /* magnets at the child's belly above its CG */
        if (pb->kind == PK_BODY) {
            pos = v3(cgb.x, 0, body_zbot_at(pb, cgb.x));
        } else {
            pos = v3(cgb.x, 0, cgb.z);
        }
        nrm = v3(0, 0, cgb.z >= cga.z ? 1 : -1);
    }
    jd->pos[0] = pos.x;
    jd->pos[1] = pos.y;
    jd->pos[2] = pos.z;
    jd->normal[0] = nrm.x;
    jd->normal[1] = nrm.y;
    jd->normal[2] = nrm.z;
    V3 ax = v3(1, 0, 0);
    if (fabs(v3_dot(ax, nrm)) > 0.9) ax = v3(0, 0, 1);
    jd->axis[0] = ax.x;
    jd->axis[1] = ax.y;
    jd->axis[2] = ax.z;
    jd->bond_len = blen;
    jd->bond_w = bw;
}

static void set_frame(SimJoint *sj, V3 pos_d, V3 n_d, V3 l_d) {
    sj->p = design_to_body_pt(pos_d);
    sj->n = v3_norm(design_to_body_dir(n_d));
    V3 l = design_to_body_dir(l_d);
    l = v3_sub(l, v3_scale(sj->n, v3_dot(l, sj->n)));
    if (v3_len(l) < 1e-6) l = fabs(sj->n.x) < 0.9 ? v3(1, 0, 0) : v3(0, 0, 1);
    sj->l = v3_norm(l);
}

static void bonded_caps(SimJoint *sj, JointStyle style, const Adhesive *adh, const Material *ma, const Material *mb,
                        double len, double w, Assembly *as, const char *pa, const char *pb) {
    const char *why_a, *why_b;
    double ca = adhesive_compat(adh, ma, &why_a), cb = adhesive_compat(adh, mb, &why_b);
    double comp = fmin(ca, cb);
    if (comp <= 0.0) warn(as, "%s on %s: %s!", adh->name, ca <= 0 ? pa : pb, ca <= 0 ? why_a : why_b);
    else if (comp < 0.5 && strcmp(adh->id, "none"))
        warn(as, "%s joint %s-%s: %s", adh->id, pa, pb, ca < cb ? why_a : why_b);
    double sig_g = adh->tensile * comp, tau_g = adh->shear * comp;
    double sig_s = fmin(ma->tension_cross, mb->tension_cross), tau_s = fmin(ma->shear, mb->shear);
    double sig = fmin(sig_g, sig_s), tau = fmin(tau_g, tau_s);
    snprintf(sj->weak, sizeof sj->weak, "%s", sig_g < sig_s ? "glue" : "wood across grain");
    if (ma->cls != MC_WOOD && mb->cls != MC_WOOD && sig_g >= sig_s) snprintf(sj->weak, sizeof sj->weak, "substrate");
    double L = len * 1e-3, W = w * 1e-3, A = L * W;
    double kT = 1, kM = 1;
    if (style == JS_SLOT) {
        /* mechanical interlock: load is carried in bearing, glue only locks it */
        double bear = 2.0 * fmin(ma->tension_cross, mb->tension_cross) * 2.5;
        sig = fmax(sig, bear);
        kT = 2.5;
        kM = 2.5;
        snprintf(sj->weak, sizeof sj->weak, "slot bearing");
    } else if (style == JS_LAP) {
        kT = 0.3; /* peel */
    }
    sj->T_cap = kT * sig * A;
    sj->S_cap = tau * A;
    sj->Ml_cap = kM * sig * L * W * W / 6;
    sj->Mw_cap = kM * sig * W * L * L / 6;
    /* in-plane torsion of the bond: tau * J / r_max with J = A (L^2 + W^2) / 12 */
    sj->Mt_cap = kM * tau * A * (L * L + W * W) / (6 * fmax(fmax(L, W), 1e-6));
    sj->brittleness = adh->brittleness;
    sj->glue_mass = adh->film * adh->density * A;
}

/* ------------------------------------------------------------ build */
int assembly_parts_of(const Assembly *as, int dpart, int out[2]) {
    int n = 0;
    for (int i = 0; i < as->nparts && n < 2; i++)
        if (as->parts[i].dpart == dpart) out[n++] = i;
    return n;
}

double assembly_part_mass(const Assembly *as, int dpart) {
    double m = 0;
    for (int i = 0; i < as->nparts; i++)
        if (as->parts[i].dpart == dpart) m += as->parts[i].mass;
    return m;
}

typedef struct {
    int sp;
    double m;
    V3 p;
} ExtraMass;

int assembly_build(Assembly *as, const Design *d, const char *only_group) {
    memset(as, 0, sizeof *as);
    as->hook_part = -1;
    as->ref_part = -1;
    int d2sp[MAX_PARTS], d2sp_left[MAX_PARTS];
    for (int i = 0; i < MAX_PARTS; i++) d2sp[i] = d2sp_left[i] = -1;

    /* --- parts & mass --- */
    for (int i = 0; i < d->nparts; i++) {
        const Part *p = &d->parts[i];
        if (only_group && strcmp(p->group, only_group)) continue;
        int sides = (p->kind == PK_SURFACE && p->s.mirror) ? 2 : 1;
        for (int sdx = 0; sdx < sides; sdx++) {
            if (as->nparts >= MAX_SP) break;
            int side = sdx == 0 ? +1 : -1;
            SimPart *sp = &as->parts[as->nparts];
            memset(sp, 0, sizeof *sp);
            sp->dpart = i;
            sp->side = side;
            sp->kind = p->kind;
            sp->hs = -1;
            sp->surf = -1;
            sp->group = group_index(as, p->group);
            if (sides == 2) snprintf(sp->label, sizeof sp->label, "%s (%s)", p->name, side > 0 ? "R" : "L");
            else snprintf(sp->label, sizeof sp->label, "%s", p->name);
            MassAcc acc;
            memset(&acc, 0, sizeof acc);
            acc.io = m3_zero();
            double area = 0;
            if (p->kind == PK_SURFACE) surface_mass(p, side, &acc, &area);
            else if (p->kind == PK_BODY) body_mass(p, &acc);
            else ballast_mass(p, &acc);
            macc_finish(&acc, &sp->mass, &sp->cg, &sp->I);
            sp->area = area;
            sp->is_trigger = (p->kind == PK_SURFACE && p->s.role == ROLE_TRIGGER);
            if (sdx == 0) d2sp[i] = as->nparts;
            else d2sp_left[i] = as->nparts;
            as->nparts++;
        }
    }
    /* measured mass override (scales mass and inertia of the part's pieces) */
    for (int i = 0; i < d->nparts; i++) {
        if (d2sp[i] < 0) continue;
        double mc = 0;
        for (int k = 0; k < as->nparts; k++)
            if (as->parts[k].dpart == i) {
                as->parts[k].mass_computed = as->parts[k].mass;
                mc += as->parts[k].mass;
            }
        if (d->parts[i].measured_g > 0 && mc > 0) {
            double f = d->parts[i].measured_g * 1e-3 / mc;
            for (int k = 0; k < as->nparts; k++)
                if (as->parts[k].dpart == i) {
                    as->parts[k].mass *= f;
                    as->parts[k].I = m3_scale(as->parts[k].I, f);
                }
            if (f < 0.6 || f > 1.6)
                warn(as, "%s weighs %.0f%% of the prediction - check material grade", d->parts[i].name, f * 100);
        }
    }

    /* --- aero --- */
    for (int k = 0; k < as->nparts; k++) {
        SimPart *sp = &as->parts[k];
        const Part *p = &d->parts[sp->dpart];
        if (p->kind == PK_SURFACE) {
            int surf;
            if (sp->side < 0 && d2sp[sp->dpart] >= 0 && as->parts[d2sp[sp->dpart]].surf >= 0) {
                surf = as->parts[d2sp[sp->dpart]].surf;
            } else {
                surf = as->nsurf++;
                double AR, sq_, sl, mc;
                surface_aero_params(p, &AR, &sq_, &sl, &mc);
                const Material *m = mat_by_id(p->s.st == ST_BUILT_UP ? p->s.cover : p->s.mat);
                aero_surface_setup(&as->surf[surf], &p->s, AR, sq_, sl, mc, m->roughness);
            }
            sp->surf = surf;
            build_surface_strips(as, k, p, sp->side, surf);
        } else if (p->kind == PK_BODY) {
            build_body_stations(as, k, p);
        } else if (p->kind == PK_BALLAST && as->ncoll < MAX_COLL) {
            const Material *bm = mat_by_id(ballast_by_id(p->bl.item)->material);
            double r = cbrt(3 * fmax(sp->mass, 1e-6) / (4 * M_PI * fmax(bm->density, 100)));
            sp->coll0 = as->ncoll;
            CollSphere *cs = &as->coll[as->ncoll++];
            cs->part = k;
            cs->p = sp->cg;
            cs->r = fmax(r, 0.002);
            sp->ncoll = 1;
        }
    }

    /* --- joints --- */
    ExtraMass extra[MAX_SJ * 4];
    int nextra = 0;
    /* wing centre joints */
    for (int i = 0; i < d->nparts; i++) {
        const Part *p = &d->parts[i];
        if (d2sp[i] < 0 || d2sp_left[i] < 0) continue;
        if (fabs(p->pos[1]) > 1.0) continue; /* separated pair (twin fins): no centre joint */
        if (as->njoints >= MAX_SJ) break;
        const SurfaceDef *s = &p->s;
        SimJoint *sj = &as->joints[as->njoints++];
        memset(sj, 0, sizeof *sj);
        sj->a = d2sp[i];
        sj->b = d2sp_left[i];
        sj->djoint = -1;
        sj->style = JS_BUTT;
        snprintf(sj->name, sizeof sj->name, "%s centre", p->name);
        V3 pos = surf_local_to_design(p, v3(0.25 * s->root_chord, 0, 0), +1);
        pos.y = 0;
        V3 spandir = surf_dir_to_design(p, v3(0, 1, 0), -1); /* toward the left half */
        spandir.x = 0;
        set_frame(sj, pos, v3_norm(spandir), v3(1, 0, 0));
        double c = s->root_chord * 1e-3;
        double sigma, shear, tarea;
        double Z = surf_section(s, c, &sigma, &shear, &tarea);
        const Adhesive *adh = adh_by_id(s->cj_adh);
        const Material *m = mat_by_id(s->mat);
        double comp = adhesive_compat(adh, m, NULL);
        double f;
        switch (s->cj) {
        case CJ_BRACE: f = 0.55; snprintf(sj->weak, sizeof sj->weak, "dihedral brace"); break;
        case CJ_TAPE_WRAP: f = 0.70; snprintf(sj->weak, sizeof sj->weak, "tape wrap"); break;
        case CJ_CONTINUOUS: f = 1.0; snprintf(sj->weak, sizeof sj->weak, "%s section", m->name); break;
        default:
            f = fmin(1.0, adh->tensile * comp * 0.5 / fmax(sigma, 1));
            snprintf(sj->weak, sizeof sj->weak, "%s end-grain butt", adh->id);
            break;
        }
        double sig = sigma * f;
        double t = surf_root_thickness(s) * 1e-3;
        sj->T_cap = sig * tarea;
        sj->S_cap = shear * tarea * fmax(f, 0.3);
        sj->Ml_cap = sig * Z;
        sj->Mw_cap = sig * t * c * c / 6;
        sj->Mt_cap = shear * c * t * t / 3 + sig * Z * 0.2;
        sj->brittleness = s->cj == CJ_CONTINUOUS ? 0 : adh->brittleness;
        sj->glue_mass = s->cj == CJ_CONTINUOUS ? 0 : adh->film * adh->density * tarea * 2;
        if (sj->glue_mass > 0 && nextra < MAX_SJ * 4) extra[nextra++] = (ExtraMass){sj->b, sj->glue_mass, sj->p};
    }
    /* design joints */
    for (int j = 0; j < d->njoints; j++) {
        JointDef jd = d->joints[j];
        if (jd.a < 0 || jd.b < 0 || jd.a >= d->nparts || jd.b >= d->nparts) continue;
        if (d2sp[jd.a] < 0 || d2sp[jd.b] < 0) continue; /* other group filtered out */
        if (jd.auto_geom) joint_auto_geom(d, &jd, as, d2sp);
        const Part *pa = &d->parts[jd.a], *pb = &d->parts[jd.b];
        int bparts[2] = {d2sp[jd.b], -1};
        int nb = 1;
        if (d2sp_left[jd.b] >= 0 && fabs(pb->pos[1]) > 1.0) {
            bparts[1] = d2sp_left[jd.b];
            nb = 2;
        }
        for (int q = 0; q < nb && as->njoints < MAX_SJ; q++) {
            SimJoint *sj = &as->joints[as->njoints++];
            memset(sj, 0, sizeof *sj);
            sj->a = d2sp[jd.a];
            sj->b = bparts[q];
            sj->djoint = j;
            sj->style = jd.style;
            sj->trig_sp[0] = sj->trig_sp[1] = -1;
            snprintf(sj->name, sizeof sj->name, "%s", jd.name);
            V3 pos = v3(jd.pos[0], jd.pos[1], jd.pos[2]);
            V3 nrm = v3(jd.normal[0], jd.normal[1], jd.normal[2]);
            if (q == 1) {
                pos.y = -pos.y;
                nrm.y = -nrm.y;
            }
            set_frame(sj, pos, v3_norm(nrm), v3(jd.axis[0], jd.axis[1], jd.axis[2]));
            double blen = jd.bond_len / nb, bw = jd.bond_w;
            if (jd.style == JS_MAGNET) {
                sj->is_magnet = 1;
                const MagnetGrade *g = magnet_grade_by_id(jd.mag_grade);
                sj->mspec.Br = g->Br;
                sj->mspec.dia = jd.mag_dia * 1e-3;
                sj->mspec.thick = jd.mag_thick * 1e-3;
                sj->mspec.steel = jd.counter == CTR_STEEL;
                sj->mspec.steel_t = jd.steel_thick * 1e-3;
                sj->pairs = jd.mag_pairs < 1 ? 1 : jd.mag_pairs;
                sj->spacing = jd.mag_spacing * 1e-3;
                sj->gap0 = (jd.cover_a + jd.cover_b) * 1e-3;
                sj->R = 0.5 * jd.mag_dia * 1e-3;
                double per = jd.measured_pull_g > 0 ? jd.measured_pull_g * 1e-3 * G0 : magnet_force(&sj->mspec, sj->gap0);
                sj->pull = per * sj->pairs;
                sj->friction = jd.friction;
                sj->peg = jd.peg_shear;
                sj->T_cap = sj->pull;
                sj->Ml_cap = sj->pull * sj->R;
                sj->Mw_cap = sj->pull * fmax(sj->R, sj->pairs > 1 ? 0.5 * sj->spacing : 0);
                sj->Mt_cap = sj->friction * sj->pull * fmax(sj->R, 0.5 * sj->spacing) + sj->peg * 0.005;
                sj->S_cap = sj->friction * sj->pull + sj->peg;
                sj->brittleness = 0;
                snprintf(sj->weak, sizeof sj->weak, "magnet pull");
                sj->rel = jd.rel;
                sj->trig_arm = jd.trig_arm * 1e-3;
                sj->lever_arm = fmax(jd.lever_arm, 0.5) * 1e-3;
                sj->preload = jd.spring_preload * 1e-3;
                sj->timer_s = jd.timer_s;
                sj->push_force = jd.push_force;
                sj->kicker = jd.trig_kicker;
                if (jd.trig_part >= 0 && jd.trig_part < d->nparts) {
                    sj->trig_sp[0] = d2sp[jd.trig_part];
                    sj->trig_sp[1] = d2sp_left[jd.trig_part];
                }
                if ((jd.rel == REL_AERO_TRIGGER || jd.rel == REL_TIMER_TRIGGER) && sj->trig_sp[0] < 0)
                    warn(as, "%s: release trigger surface not set", jd.name);
                /* magnets + glue (epoxy) mass */
                double mm = magnet_mass(&sj->mspec);
                const Adhesive *adh = adh_by_id(jd.adh);
                double glue = adh->film * adh->density * M_PI * sq(sj->R) * 1.5;
                double ctr = sj->mspec.steel ? 7850 * M_PI * sq(sj->R * 1.2) * sj->mspec.steel_t : mm;
                for (int k = 0; k < sj->pairs && nextra + 2 <= MAX_SJ * 4; k++) {
                    double off = (k - 0.5 * (sj->pairs - 1)) * sj->spacing;
                    V3 c = v3_madd(sj->p, sj->l, off);
                    V3 pa_ = v3_madd(c, sj->n, -(jd.cover_a * 1e-3 + 0.5 * sj->mspec.thick));
                    V3 pb_ = v3_madd(c, sj->n, (jd.cover_b * 1e-3 + 0.5 * sj->mspec.thick));
                    extra[nextra++] = (ExtraMass){sj->a, mm + glue, pa_};
                    extra[nextra++] = (ExtraMass){sj->b, ctr + glue, pb_};
                }
                sj->mag_pa = v3_madd(sj->p, sj->n, -jd.cover_a * 1e-3);
                sj->mag_pb = v3_madd(sj->p, sj->n, jd.cover_b * 1e-3);
                if (sj->pull < 1e-3) warn(as, "%s: magnets too weak / too far apart", jd.name);
            } else {
                const Adhesive *adh = adh_by_id(jd.adh);
                bonded_caps(sj, jd.style, adh, part_material(pa), part_material(pb), blen, bw, as, pa->name, pb->name);
                if (jd.style == JS_FOLD) {
                    /* the same sheet continues around a crease: the material itself carries the load */
                    const Material *ma = part_material(pa), *mb = part_material(pb);
                    double t = fmin(part_thickness_mm(pa), part_thickness_mm(pb)) * 1e-3, L = blen * 1e-3;
                    double sig = fmin(ma->mor_cross, mb->mor_cross), tau = fmin(ma->shear, mb->shear);
                    sj->T_cap = 0.6 * fmin(ma->mor, mb->mor) * L * t; /* tension along the crease */
                    sj->S_cap = tau * L * t;
                    sj->Ml_cap = sig * L * t * t / 6 * 3; /* a crease is a hinge, but a doubled one */
                    sj->Mw_cap = sig * t * L * L / 6;
                    sj->Mt_cap = tau * L * t * t / 3;
                    sj->glue_mass = 0;
                    sj->brittleness = 0;
                    snprintf(sj->weak, sizeof sj->weak, "crease in %s", ma->name);
                }
                if (pb->kind == PK_BALLAST) {
                    /* ballast is pressed into / moulded over the nose (clay) or glued in a recess, and
                     * often wrapped with tape: the contact is about half its surface */
                    double m = ballast_mass_kg(&pb->bl);
                    const Material *bm = mat_by_id(ballast_by_id(pb->bl.item)->material);
                    double r = cbrt(3 * m / (4 * M_PI * fmax(bm->density, 100)));
                    double A = 2 * M_PI * r * r;
                    double sig = !strcmp(adh->id, "none") ? (bm->cls == MC_CLAY ? 0.02e6 : 0.005e6) : fmin(adh->tensile, 1.0e6);
                    double tau = !strcmp(adh->id, "none") ? sig : fmin(adh->shear, 1.5e6);
                    double floor_ = !strcmp(adh->id, "tape") ? 8.0 : 0.0; /* a wrap of tape holds several newtons */
                    if (!strncmp(pb->bl.item, "paperclip", 9)) floor_ = fmax(floor_, 2.5); /* spring clamp grip */
                    sj->T_cap = fmax(sig * A, floor_);
                    sj->S_cap = fmax(tau * A, floor_);
                    sj->Ml_cap = sj->Mw_cap = sj->T_cap * r;
                    sj->Mt_cap = sj->S_cap * r;
                    snprintf(sj->weak, sizeof sj->weak, "%s", !strncmp(pb->bl.item, "paperclip", 9) ? "clip grip" :
                             (!strcmp(adh->id, "tape") ? "tape wrap" : (!strcmp(adh->id, "none") ? "clay tack" : "ballast bond")));
                }
                /* root section of a surface child limits bending */
                if (pb->kind == PK_SURFACE) {
                    double sigma, shear, tarea;
                    double Z = surf_section(&pb->s, pb->s.root_chord * 1e-3, &sigma, &shear, &tarea);
                    double msec = sigma * Z * (pb->s.mirror && nb == 1 ? 2 : 1);
                    if (msec < sj->Ml_cap) {
                        sj->Ml_cap = msec;
                        snprintf(sj->weak, sizeof sj->weak, "%s root section", pb->name);
                    }
                }
                if (sj->glue_mass > 0 && nextra < MAX_SJ * 4) extra[nextra++] = (ExtraMass){sj->b, sj->glue_mass, sj->p};
            }
        }
    }
    /* fold extra (glue, magnet) masses into parts */
    for (int e = 0; e < nextra; e++) {
        SimPart *sp = &as->parts[extra[e].sp];
        MassAcc acc;
        acc.m = sp->mass;
        acc.s1 = v3_scale(sp->cg, sp->mass);
        acc.io = m3_add(sp->I, m3_point_inertia(sp->mass, sp->cg));
        macc_point(&acc, extra[e].m, extra[e].p, m3_zero());
        macc_finish(&acc, &sp->mass, &sp->cg, &sp->I);
    }

    /* bounding spheres for collision broad phase */
    for (int k = 0; k < as->nparts; k++) {
        SimPart *sp = &as->parts[k];
        V3 c = v3(0, 0, 0);
        for (int q = 0; q < sp->ncoll; q++) c = v3_add(c, as->coll[sp->coll0 + q].p);
        c = sp->ncoll > 0 ? v3_scale(c, 1.0 / sp->ncoll) : sp->cg;
        double r = 0;
        for (int q = 0; q < sp->ncoll; q++)
            r = fmax(r, v3_len(v3_sub(as->coll[sp->coll0 + q].p, c)) + as->coll[sp->coll0 + q].r);
        sp->bcenter = c;
        sp->bradius = r;
    }

    /* hook */
    if (d->hook_part >= 0 && d->hook_part < d->nparts && d2sp[d->hook_part] >= 0) {
        as->hook_part = d2sp[d->hook_part];
        as->hook = design_to_body_pt(v3(d->hook[0], d->hook[1], d->hook[2]));
    }

    /* totals */
    MassAcc tot;
    memset(&tot, 0, sizeof tot);
    tot.io = m3_zero();
    for (int k = 0; k < as->nparts; k++) macc_point(&tot, as->parts[k].mass, as->parts[k].cg, as->parts[k].I);
    M3 Itot;
    macc_finish(&tot, &as->total_mass, &as->cg, &Itot);

    /* connectivity warnings: each group should be one connected piece */
    int comp[MAX_SP];
    for (int k = 0; k < as->nparts; k++) comp[k] = k;
    for (int it = 0; it < as->nparts; it++)
        for (int j = 0; j < as->njoints; j++) {
            int a = as->joints[j].a, b = as->joints[j].b;
            int m = comp[a] < comp[b] ? comp[a] : comp[b];
            comp[a] = comp[b] = m;
        }
    for (int k = 0; k < as->nparts; k++) {
        int grp = as->parts[k].group, root = -1;
        for (int q = 0; q < as->nparts; q++)
            if (as->parts[q].group == grp) {
                root = comp[q];
                break;
            }
        if (comp[k] != root && as->parts[k].side > 0) {
            /* is it attached to something in another group (e.g. carried glider)? then fine */
            int attached = 0;
            for (int j = 0; j < as->njoints; j++)
                if (as->joints[j].a == k || as->joints[j].b == k) attached = 1;
            if (!attached) warn(as, "'%s' is not joined to anything - it will fall off", as->parts[k].label);
        }
    }
    for (int k = 0; k < as->nparts; k++)
        if (as->parts[k].mass <= 0) warn(as, "'%s' has no mass", as->parts[k].label);

    /* reference wing */
    assembly_reference(as, d, only_group, &as->ref_part, &as->Sref, &as->bref, &as->cref, &as->mac_le);
    return 1;
}

void assembly_reference(const Assembly *as, const Design *d, const char *group, int *ref, double *S, double *b,
                        double *mac, V3 *mac_le) {
    (void)as;
    int best = -1;
    double barea = 0;
    for (int i = 0; i < d->nparts; i++) {
        const Part *p = &d->parts[i];
        if (p->kind != PK_SURFACE || p->s.role != ROLE_WING) continue;
        if (group && strcmp(p->group, group)) continue;
        double a = surface_area(&p->s);
        if (a > barea) {
            barea = a;
            best = i;
        }
    }
    if (best < 0) { /* fall back to any surface */
        for (int i = 0; i < d->nparts; i++) {
            const Part *p = &d->parts[i];
            if (p->kind != PK_SURFACE || (group && strcmp(p->group, group))) continue;
            double a = surface_area(&p->s);
            if (a > barea) {
                barea = a;
                best = i;
            }
        }
    }
    *ref = best;
    if (best < 0) {
        *S = 0.01;
        *b = 0.1;
        *mac = 0.1;
        *mac_le = v3(0, 0, 0);
        return;
    }
    const Part *p = &d->parts[best];
    *S = barea * 1e-6;
    double semi = surface_semispan(&p->s);
    *b = (p->s.mirror ? 2 : 1) * semi * 1e-3;
    double m, lx, ly;
    surf_mac(&p->s, &m, &lx, &ly);
    *mac = m * 1e-3;
    V3 le_d = surf_local_to_design(p, v3(lx, ly, 0), +1);
    le_d.y = 0;
    *mac_le = design_to_body_pt(le_d);
}
