/*
 * mesh.c - see mesh.h
 */
#include "mesh.h"
#include "../engine/geometry.h"
#include "../engine/materials.h"
#include <stdlib.h>
#include <string.h>

void mesh_init(Mesh *m) { memset(m, 0, sizeof *m); }
void mesh_free(Mesh *m) {
    free(m->tri);
    memset(m, 0, sizeof *m);
}

static const struct {
    const char *id;
    uint32_t c;
} k_matcol[] = {
    {"balsa_light", 0xEBD9AE}, {"balsa_medium", 0xDEC592}, {"balsa_hard", 0xCDB07C}, {"cedar", 0xB86A3F},
    {"basswood", 0xEADCB8},    {"spruce", 0xE3CC98},       {"birch_ply", 0xD6B487},  {"construction_paper", 0x3B78D6},
    {"copy_paper", 0xF4F4F2},  {"cardstock", 0xF0E4C2},    {"depron", 0xF2F2EE},     {"eps", 0xFAFAF7},
    {"foamboard", 0xFDFDFD},   {"pla", 0xE04A3A},          {"lw_pla", 0xECE5D3},     {"petg", 0x3A9ED6},
    {"abs", 0x454545},         {"carbon_rod", 0x262626},   {"bamboo", 0xD6BF78},     {"tissue", 0xF1E6C8},
    {"mylar", 0xC4CCD4},       {"steel", 0x9AA2AA},        {"brass", 0xC9A246},      {"lead", 0x737B84},
    {"clay", 0x4E9E52},        {"ndfeb", 0xB4B4BC},
};

uint32_t material_color(const char *id) {
    for (size_t i = 0; i < sizeof k_matcol / sizeof *k_matcol; i++)
        if (!strcmp(k_matcol[i].id, id)) return k_matcol[i].c;
    return 0xD0C090;
}

uint32_t part_color(const Part *p, int secondary) {
    if (secondary && p->color2) return p->color2;
    if (p->color) return p->color;
    if (p->kind == PK_SURFACE) return material_color(p->s.st == ST_BUILT_UP ? p->s.cover : p->s.mat);
    if (p->kind == PK_BODY) return material_color(p->b.mat);
    return material_color(ballast_by_id(p->bl.item)->material);
}

static F3 tof(V3 v) { return f3((float)v.x, (float)v.y, (float)v.z); }

static void add_tri(Mesh *m, V3 a, V3 b, V3 c, uint32_t col, int part, int two) {
    if (m->ntri >= m->cap) {
        int nc = m->cap ? m->cap * 2 : 4096;
        MTri *t = realloc(m->tri, (size_t)nc * sizeof(MTri));
        if (!t) return;
        m->tri = t;
        m->cap = nc;
    }
    V3 n = v3_cross(v3_sub(b, a), v3_sub(c, a));
    double l = v3_len(n);
    if (l < 1e-14) return;
    n = v3_scale(n, 1 / l);
    MTri *t = &m->tri[m->ntri++];
    t->p[0] = tof(a);
    t->p[1] = tof(b);
    t->p[2] = tof(c);
    t->n = tof(n);
    t->color = col;
    t->part = (short)part;
    t->two_sided = (unsigned char)two;
}

static void add_quad(Mesh *m, V3 a, V3 b, V3 c, V3 d, uint32_t col, int part, int two) {
    add_tri(m, a, b, c, col, part, two);
    add_tri(m, a, c, d, col, part, two);
}

/* ---------------------------------------------------------- surfaces */
static double vis_taper(const SurfaceDef *s, double xi) {
    double f = 1;
    if (s->le == EDGE_AIRFOILED && xi < 0.15) f *= 0.35 + 0.65 * xi / 0.15;
    else if (s->le == EDGE_ROUNDED && xi < 0.02) f *= 0.6;
    if (s->te == EDGE_AIRFOILED && xi > 0.5) f *= 1 - 0.8 * (xi - 0.5) / 0.5;
    else if (s->te == EDGE_ROUNDED && xi > 0.98) f *= 0.6;
    return f;
}

#define NXI 13
static const double k_xi[NXI] = {0, 0.02, 0.06, 0.12, 0.2, 0.3, 0.42, 0.55, 0.68, 0.8, 0.9, 0.96, 1.0};

static V3 surf_pt(const Part *p, const Section *sec, int ns, double eta, double xi, double z, double flap, double semi,
                  int side) {
    const SurfaceDef *s = &p->s;
    V3 le;
    double c, tw;
    sec_interp(sec, ns, eta, &le, &c, &tw, NULL);
    double yfrac = semi > 0 ? fabs(le.y) / semi : eta;
    if (s->flap_chord > 0 && flap != 0 && xi > 1 - s->flap_chord && yfrac >= s->flap_from - 1e-6 &&
        yfrac <= s->flap_to + 1e-6) {
        double xh = 1 - s->flap_chord;
        double dx = (xi - xh) * c, dz = z;
        double cd = cos(flap), sd = sin(flap);
        double ndx = dx * cd + dz * sd, ndz = -dx * sd + dz * cd;
        xi = xh + ndx / c;
        z = ndz;
    }
    V3 l = surf_point_local(s, sec, ns, eta, xi, z);
    return design_to_body_pt(surf_local_to_design(p, l, side));
}

static void surface_mesh(Mesh *m, const Part *p, int side, int spi) {
    const SurfaceDef *s = &p->s;
    Section sec[MAX_SECTIONS];
    int ns = surf_sections(s, sec);
    double etas[64];
    int ne = 0;
    for (int k = 0; k < ns - 1; k++)
        for (int q = 0; q < 4; q++) etas[ne++] = sec[k].eta + (sec[k + 1].eta - sec[k].eta) * q / 4.0;
    etas[ne++] = 1.0;
    double semi = surface_semispan(s);
    uint32_t ctop = part_color(p, 0), cbot = part_color(p, 1);
    double flap = (s->flap_defl - side * s->flap_diff) * DEG2RAD;
    int sheet = (s->st == ST_SHEET || s->st == ST_FOLDED_PAPER);
    double tsheet = s->sheet_t * (s->st == ST_FOLDED_PAPER ? (s->layers > 0 ? s->layers : 1) : 1);
    V3 up[64][NXI], lo[64][NXI];
    for (int i = 0; i < ne; i++) {
        V3 le;
        double c, tw;
        sec_interp(sec, ns, etas[i], &le, &c, &tw, NULL);
        for (int j = 0; j < NXI; j++) {
            double xi = k_xi[j], zc, yt;
            airfoil_shape(s->af, s->thick_pct * 0.01, s->camber_pct * 0.01, xi, &zc, &yt);
            double th, z0;
            if (sheet) {
                double f = (s->af == AF_CAMBERED_PLATE || s->af == AF_UNDERCAMBER || s->af == AF_REFLEX) ? zc : 0;
                z0 = f * c;
                th = 0.5 * tsheet * vis_taper(s, xi);
                if (th < 0.05) th = 0.05;
            } else {
                z0 = zc * c;
                th = yt * c;
                if (th < 0.05) th = 0.05;
            }
            up[i][j] = surf_pt(p, sec, ns, etas[i], xi, z0 + th, flap, semi, side);
            lo[i][j] = surf_pt(p, sec, ns, etas[i], xi, z0 - th, flap, semi, side);
        }
    }
    for (int i = 0; i + 1 < ne; i++)
        for (int j = 0; j + 1 < NXI; j++) {
            int isflap = s->flap_chord > 0 && k_xi[j] >= 1 - s->flap_chord - 1e-9;
            uint32_t ct = isflap ? shade(ctop, 0.93f) : ctop;
            uint32_t cb = isflap ? shade(cbot, 0.93f) : cbot;
            add_quad(m, up[i][j], up[i][j + 1], up[i + 1][j + 1], up[i + 1][j], ct, spi, 1);
            add_quad(m, lo[i][j], lo[i + 1][j], lo[i + 1][j + 1], lo[i][j + 1], cb, spi, 1);
        }
    /* leading & trailing edges */
    for (int i = 0; i + 1 < ne; i++) {
        add_quad(m, up[i][0], up[i + 1][0], lo[i + 1][0], lo[i][0], ctop, spi, 1);
        add_quad(m, up[i][NXI - 1], lo[i][NXI - 1], lo[i + 1][NXI - 1], up[i + 1][NXI - 1], ctop, spi, 1);
    }
    /* tip (and root) caps */
    for (int j = 0; j + 1 < NXI; j++) {
        add_quad(m, up[ne - 1][j], lo[ne - 1][j], lo[ne - 1][j + 1], up[ne - 1][j + 1], ctop, spi, 1);
        add_quad(m, up[0][j], up[0][j + 1], lo[0][j + 1], lo[0][j], ctop, spi, 1);
    }
}

/* ---------------------------------------------------------- bodies */
static void body_mesh(Mesh *m, const Part *p, int spi) {
    const BodyDef *b = &p->b;
    uint32_t c1 = part_color(p, 0), c2 = part_color(p, 1);
    double hw = 0.5 * b->width;
#define BP(x, y, z) design_to_body_pt(v3(p->pos[0] + (x), p->pos[1] + (y), p->pos[2] + (z)))
    if (b->kind == BK_PROFILE && b->nprof >= 3) {
        int tri[128][3];
        int nt = poly_triangulate(b->prof_x, b->prof_z, b->nprof, tri, 128);
        for (int t = 0; t < nt; t++) {
            int a = tri[t][0], bb = tri[t][1], c = tri[t][2];
            add_tri(m, BP(b->prof_x[a], hw, b->prof_z[a]), BP(b->prof_x[bb], hw, b->prof_z[bb]),
                    BP(b->prof_x[c], hw, b->prof_z[c]), c1, spi, 1);
            add_tri(m, BP(b->prof_x[a], -hw, b->prof_z[a]), BP(b->prof_x[c], -hw, b->prof_z[c]),
                    BP(b->prof_x[bb], -hw, b->prof_z[bb]), c1, spi, 1);
        }
        for (int i = 0; i < b->nprof; i++) {
            int j = (i + 1) % b->nprof;
            add_quad(m, BP(b->prof_x[i], hw, b->prof_z[i]), BP(b->prof_x[i], -hw, b->prof_z[i]),
                     BP(b->prof_x[j], -hw, b->prof_z[j]), BP(b->prof_x[j], hw, b->prof_z[j]), shade(c1, 0.9f), spi, 1);
        }
        /* paint stripe as a thin decal on both sides */
        if (b->stripe_h > 0 && p->color2) {
            Station st[MAX_STATIONS];
            int n = body_stations(b, st, 40);
            double zmin = 1e9, zmax = -1e9;
            for (int i = 0; i < b->nprof; i++) {
                zmin = fmin(zmin, b->prof_z[i]);
                zmax = fmax(zmax, b->prof_z[i]);
            }
            double H = zmax - zmin;
            double z0 = zmin + b->stripe_z * H, z1 = z0 + b->stripe_h * H;
            double dx = n > 1 ? st[1].x - st[0].x : 1;
            for (int i = 0; i < n; i++) {
                double lo_ = fmax(z0, st[i].zbot), hi_ = fmin(z1, st[i].ztop);
                if (hi_ <= lo_) continue;
                double xa = st[i].x - 0.5 * dx, xb = st[i].x + 0.5 * dx;
                for (int sgn = -1; sgn <= 1; sgn += 2) {
                    double yy = sgn * (hw + 0.15);
                    if (sgn > 0)
                        add_quad(m, BP(xa, yy, lo_), BP(xb, yy, lo_), BP(xb, yy, hi_), BP(xa, yy, hi_), c2, spi, 1);
                    else
                        add_quad(m, BP(xa, yy, lo_), BP(xa, yy, hi_), BP(xb, yy, hi_), BP(xb, yy, lo_), c2, spi, 1);
                }
            }
        }
        return;
    }
    if (b->kind == BK_STICK) {
        double L = b->length, zt = 0, zb = -b->height;
        V3 v[8] = {BP(0, -hw, zb), BP(L, -hw, zb), BP(L, hw, zb), BP(0, hw, zb),
                   BP(0, -hw, zt), BP(L, -hw, zt), BP(L, hw, zt), BP(0, hw, zt)};
        add_quad(m, v[0], v[1], v[2], v[3], shade(c1, 0.85f), spi, 0);
        add_quad(m, v[4], v[7], v[6], v[5], c1, spi, 0);
        add_quad(m, v[0], v[4], v[5], v[1], c1, spi, 0);
        add_quad(m, v[2], v[6], v[7], v[3], c1, spi, 0);
        add_quad(m, v[0], v[3], v[7], v[4], c1, spi, 0);
        add_quad(m, v[1], v[5], v[6], v[2], c1, spi, 0);
        return;
    }
    /* loft / tube */
    Station st[MAX_STATIONS];
    int n = body_stations(b, st, 28);
    const int NR = 16;
    V3 ring[MAX_STATIONS + 2][16];
    double xs[MAX_STATIONS + 2], zt[MAX_STATIONS + 2], zb[MAX_STATIONS + 2], hws[MAX_STATIONS + 2];
    int nr = 0;
    xs[nr] = 0;
    zt[nr] = zb[nr] = 0.5 * (st[0].ztop + st[0].zbot);
    hws[nr] = 0.02;
    nr++;
    for (int i = 0; i < n; i++) {
        xs[nr] = st[i].x;
        zt[nr] = st[i].ztop;
        zb[nr] = st[i].zbot;
        hws[nr] = st[i].halfw;
        nr++;
    }
    xs[nr] = b->length;
    zt[nr] = st[n - 1].ztop;
    zb[nr] = st[n - 1].zbot;
    hws[nr] = st[n - 1].halfw;
    nr++;
    for (int i = 0; i < nr; i++) {
        double zc = 0.5 * (zt[i] + zb[i]), rz = 0.5 * (zt[i] - zb[i]);
        for (int k = 0; k < NR; k++) {
            double a = 2 * M_PI * k / NR;
            ring[i][k] = BP(xs[i], hws[i] * cos(a), zc + rz * sin(a));
        }
    }
    for (int i = 0; i + 1 < nr; i++)
        for (int k = 0; k < NR; k++) {
            int k2 = (k + 1) % NR;
            double zc_frac = sin(2 * M_PI * (k + 0.5) / NR);
            uint32_t col = (p->color2 && b->stripe_h > 0 && zc_frac > -1 + 2 * b->stripe_z &&
                            zc_frac < -1 + 2 * (b->stripe_z + b->stripe_h))
                               ? c2
                               : c1;
            add_quad(m, ring[i][k], ring[i + 1][k], ring[i + 1][k2], ring[i][k2], col, spi, 0);
        }
    /* tail cap */
    V3 tc = BP(b->length, 0, 0.5 * (zt[nr - 1] + zb[nr - 1]));
    for (int k = 0; k < NR; k++) add_tri(m, tc, ring[nr - 1][(k + 1) % NR], ring[nr - 1][k], c1, spi, 0);
#undef BP
}

static void ballast_mesh(Mesh *m, const Part *p, const SimPart *sp, int spi) {
    const BallastItem *it = ballast_by_id(p->bl.item);
    const Material *mat = mat_by_id(it->material);
    double r = cbrt(3 * fmax(sp->mass, 1e-5) / (4 * M_PI * mat->density));
    r = fmax(r, 0.0015);
    V3 c = design_to_body_pt(v3(p->pos[0], p->pos[1], p->pos[2]));
    uint32_t col = part_color(p, 0);
    const int NA = 8, NB = 6;
    for (int i = 0; i < NB; i++)
        for (int j = 0; j < NA; j++) {
            double t0 = M_PI * i / NB - M_PI / 2, t1 = M_PI * (i + 1) / NB - M_PI / 2;
            double a0 = 2 * M_PI * j / NA, a1 = 2 * M_PI * (j + 1) / NA;
            V3 p00 = v3_add(c, v3(r * cos(t0) * cos(a0), r * cos(t0) * sin(a0), r * sin(t0)));
            V3 p01 = v3_add(c, v3(r * cos(t0) * cos(a1), r * cos(t0) * sin(a1), r * sin(t0)));
            V3 p10 = v3_add(c, v3(r * cos(t1) * cos(a0), r * cos(t1) * sin(a0), r * sin(t1)));
            V3 p11 = v3_add(c, v3(r * cos(t1) * cos(a1), r * cos(t1) * sin(a1), r * sin(t1)));
            add_quad(m, p00, p01, p11, p10, col, spi, 0);
        }
}

void mesh_build(Mesh *m, const Design *d, const Assembly *as) {
    m->ntri = 0;
    for (int k = 0; k < as->nparts; k++) {
        const SimPart *sp = &as->parts[k];
        const Part *p = &d->parts[sp->dpart];
        m->first[k] = m->ntri;
        if (p->kind == PK_SURFACE) surface_mesh(m, p, sp->side, k);
        else if (p->kind == PK_BODY) body_mesh(m, p, k);
        else ballast_mesh(m, p, sp, k);
        m->count[k] = m->ntri - m->first[k];
    }
}
