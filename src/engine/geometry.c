/*
 * geometry.c - see geometry.h
 */
#include "geometry.h"
#include <string.h>
#include <math.h>

int surf_sections(const SurfaceDef *s, Section out[MAX_SECTIONS]) {
    int n = s->npanels;
    if (n > MAX_PANELS) n = MAX_PANELS;
    double total = 0;
    for (int i = 0; i < n; i++) total += s->panel[i].span;
    if (total <= 0) total = 1;
    out[0].le = v3(0, 0, 0);
    out[0].chord = s->root_chord;
    out[0].twist = 0;
    out[0].eta = 0;
    double acc = 0;
    for (int i = 0; i < n; i++) {
        const Panel *p = &s->panel[i];
        double dih = p->dihedral * DEG2RAD;
        double dy = p->span * cos(dih);
        double dz = p->span * sin(dih);
        double dx = dy * tan(p->sweep * DEG2RAD);
        acc += p->span;
        out[i + 1].le = v3_add(out[i].le, v3(dx, dy, dz));
        out[i + 1].chord = p->tip_chord;
        out[i + 1].twist = p->twist;
        out[i + 1].eta = acc / total;
    }
    return n + 1;
}

static V3 rot_y(V3 v, double a) { /* + = leading edge up (TE at +x goes down) */
    double c = cos(a), s = sin(a);
    return v3(v.x * c + v.z * s, v.y, -v.x * s + v.z * c);
}
static V3 rot_x(V3 v, double a) { /* + = span (y) rotates toward up (z) */
    double c = cos(a), s = sin(a);
    return v3(v.x, v.y * c - v.z * s, v.y * s + v.z * c);
}

V3 surf_dir_to_design(const Part *p, V3 d, int side) {
    const SurfaceDef *s = &p->s;
    V3 r = rot_y(d, s->incidence * DEG2RAD);
    r = rot_x(r, s->roll * DEG2RAD);
    if (side < 0) r.y = -r.y;
    return r;
}

V3 surf_local_to_design(const Part *p, V3 l, int side) {
    V3 r = surf_dir_to_design(p, l, +1);
    r = v3(r.x + p->pos[0], r.y + p->pos[1], r.z + p->pos[2]);
    if (side < 0) r.y = -r.y;
    return r;
}

void sec_interp(const Section *sec, int nsec, double eta, V3 *le, double *chord, double *twist, int *panel) {
    if (eta <= 0) {
        *le = sec[0].le;
        *chord = sec[0].chord;
        *twist = sec[0].twist;
        if (panel) *panel = 0;
        return;
    }
    for (int i = 0; i < nsec - 1; i++) {
        if (eta <= sec[i + 1].eta || i == nsec - 2) {
            double d = sec[i + 1].eta - sec[i].eta;
            double t = d > 1e-12 ? (eta - sec[i].eta) / d : 0;
            t = clampd(t, 0, 1);
            *le = v3_lerp(sec[i].le, sec[i + 1].le, t);
            *chord = lerpd(sec[i].chord, sec[i + 1].chord, t);
            *twist = lerpd(sec[i].twist, sec[i + 1].twist, t);
            if (panel) *panel = i;
            return;
        }
    }
}

V3 surf_point_local(const SurfaceDef *s, const Section *sec, int nsec, double eta, double xi, double zoff) {
    (void)s;
    V3 le;
    double c, tw;
    sec_interp(sec, nsec, eta, &le, &c, &tw, NULL);
    /* dihedral of the panel tilts the section plane about x */
    int pi = 0;
    V3 dummy;
    double dc, dt;
    sec_interp(sec, nsec, eta, &dummy, &dc, &dt, &pi);
    double dih = s->panel[pi < s->npanels ? pi : s->npanels - 1].dihedral * DEG2RAD;
    V3 loc = rot_y(v3(xi * c, 0, zoff), tw * DEG2RAD);
    /* tilt normal offset with dihedral (rotate about x by dihedral) */
    loc = rot_x(loc, dih);
    return v3_add(le, loc);
}

void surf_frame_local(const SurfaceDef *s, const Section *sec, int nsec, double eta, V3 *le, double *chord, V3 *cdir,
                      V3 *ndir, V3 *sdir) {
    double tw;
    int pi = 0;
    sec_interp(sec, nsec, eta, le, chord, &tw, &pi);
    if (pi >= s->npanels) pi = s->npanels - 1;
    const Panel *p = &s->panel[pi < 0 ? 0 : pi];
    double dih = p->dihedral * DEG2RAD;
    /* quarter-chord sweep line of this panel */
    V3 qa = v3_add(sec[pi].le, v3(0.25 * sec[pi].chord, 0, 0));
    V3 qb = v3_add(sec[pi + 1].le, v3(0.25 * sec[pi + 1].chord, 0, 0));
    V3 sd = v3_norm(v3_sub(qb, qa));
    if (v3_len(sd) < 0.5) sd = v3(0, cos(dih), sin(dih));
    V3 cgeo = rot_x(rot_y(v3(1, 0, 0), tw * DEG2RAD), dih);
    V3 n = v3_norm(v3_cross(cgeo, sd));
    V3 c = v3_norm(v3_cross(sd, n));
    *cdir = c;
    *ndir = n;
    *sdir = sd;
}

void airfoil_shape(AirfoilType af, double t, double f, double x, double *zc, double *yt) {
    x = clampd(x, 0, 1);
    double naca = 5 * t * (0.2969 * sqrt(x) - 0.1260 * x - 0.3516 * x * x + 0.2843 * x * x * x - 0.1036 * x * x * x * x);
    const double p = 0.4;
    double nacac = x < p ? f / (p * p) * (2 * p * x - x * x) : f / ((1 - p) * (1 - p)) * ((1 - 2 * p) + 2 * p * x - x * x);
    switch (af) {
    case AF_FLAT_PLATE:
        *zc = 0;
        *yt = 0.5 * t;
        break;
    case AF_CAMBERED_PLATE:
        *zc = 4 * f * x * (1 - x);
        *yt = 0.5 * t;
        break;
    case AF_SYMMETRIC:
        *zc = 0;
        *yt = naca;
        break;
    case AF_REFLEX: {
        /* x(1-x)(b-x) normalised to max camber f; reflexes aft of b */
        const double b = 0.75;
        const double gmax = 0.09475; /* max of x(1-x)(0.75-x) on [0,1], at x~0.29 */
        *zc = f * x * (1 - x) * (b - x) / gmax;
        *yt = naca;
        break;
    }
    case AF_FLAT_BOTTOM:
    case AF_UNDERCAMBER:
    default:
        *zc = nacac;
        *yt = naca;
        break;
    }
}

double surf_section_thickness(const SurfaceDef *s, double chord) {
    if (s->st == ST_SHEET) return s->sheet_t;
    if (s->st == ST_FOLDED_PAPER) return s->sheet_t * (s->layers > 0 ? s->layers : 1);
    return s->thick_pct * 0.01 * chord;
}

double surf_root_thickness(const SurfaceDef *s) { return surf_section_thickness(s, s->root_chord); }

/* ------------------------------------------------------------------ bodies */
static void profile_at(const BodyDef *b, double x, double *ztop, double *zbot) {
    double hi = -1e30, lo = 1e30;
    int n = b->nprof;
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        double x0 = b->prof_x[i], x1 = b->prof_x[j];
        double z0 = b->prof_z[i], z1 = b->prof_z[j];
        if ((x >= fmin(x0, x1)) && (x <= fmax(x0, x1))) {
            double z;
            if (fabs(x1 - x0) < 1e-9) {
                if (z0 > hi) hi = z0;
                if (z1 > hi) hi = z1;
                if (z0 < lo) lo = z0;
                if (z1 < lo) lo = z1;
                continue;
            }
            z = z0 + (z1 - z0) * (x - x0) / (x1 - x0);
            if (z > hi) hi = z;
            if (z < lo) lo = z;
        }
    }
    if (hi < lo) hi = lo = 0;
    *ztop = hi;
    *zbot = lo;
}

static double loft_factor(const BodyDef *b, double xf) {
    double nl = clampd(b->nose_len, 0.02, 0.8), tl = clampd(b->tail_len, 0.0, 0.9);
    if (xf < nl) {
        double u = xf / nl; /* 0 at tip */
        double ell = sqrt(fmax(0, 1 - (1 - u) * (1 - u)));
        double cone = u;
        double ogive = sqrt(fmax(0, u * (2 - u)));
        double sharp = 0.5 * (cone + ogive);
        return lerpd(sharp, ell, clampd(b->nose_blunt, 0, 1)) * 0.999 + 0.001;
    }
    if (tl > 0 && xf > 1 - tl) {
        double u = (xf - (1 - tl)) / tl; /* 0 at start of taper */
        return 1 - 0.8 * u;
    }
    return 1;
}

int body_stations(const BodyDef *b, Station out[MAX_STATIONS], int n) {
    if (n > MAX_STATIONS) n = MAX_STATIONS;
    if (n < 2) n = 2;
    double x0 = 0, x1 = b->length;
    if (b->kind == BK_PROFILE && b->nprof >= 3) {
        x0 = 1e30;
        x1 = -1e30;
        for (int i = 0; i < b->nprof; i++) {
            x0 = fmin(x0, b->prof_x[i]);
            x1 = fmax(x1, b->prof_x[i]);
        }
    }
    double dx = (x1 - x0) / n;
    for (int i = 0; i < n; i++) {
        double x = x0 + (i + 0.5) * dx;
        Station *st = &out[i];
        st->x = x;
        switch (b->kind) {
        case BK_STICK:
            st->ztop = 0;
            st->zbot = -b->height;
            st->halfw = 0.5 * b->width;
            break;
        case BK_PROFILE:
            profile_at(b, x, &st->ztop, &st->zbot);
            st->halfw = 0.5 * b->width;
            break;
        case BK_LOFT:
        case BK_TUBE:
        default: {
            double f = loft_factor(b, x / fmax(b->length, 1e-6));
            st->ztop = 0.5 * b->height * f;
            st->zbot = -0.5 * b->height * f;
            st->halfw = 0.5 * b->width * f;
            break;
        }
        }
    }
    return n;
}

/* ------------------------------------------------------------------ polygons */
double poly_area(const double *x, const double *y, int n) {
    double a = 0;
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        a += x[i] * y[j] - x[j] * y[i];
    }
    return 0.5 * a;
}

static int point_in_tri(double px, double py, double ax, double ay, double bx, double by, double cx, double cy) {
    double d1 = (px - bx) * (ay - by) - (ax - bx) * (py - by);
    double d2 = (px - cx) * (by - cy) - (bx - cx) * (py - cy);
    double d3 = (px - ax) * (cy - ay) - (cx - ax) * (py - ay);
    int neg = (d1 < 0) || (d2 < 0) || (d3 < 0);
    int pos = (d1 > 0) || (d2 > 0) || (d3 > 0);
    return !(neg && pos);
}

int poly_triangulate(const double *x, const double *y, int n, int (*tri)[3], int maxtri) {
    if (n < 3) return 0;
    int idx[256];
    if (n > 256) n = 256;
    double a = poly_area(x, y, n);
    for (int i = 0; i < n; i++) idx[i] = a > 0 ? i : n - 1 - i; /* make CCW */
    int m = n, nt = 0, guard = 0;
    while (m > 3 && nt < maxtri && guard < 10000) {
        guard++;
        int found = 0;
        for (int i = 0; i < m; i++) {
            int i0 = idx[(i + m - 1) % m], i1 = idx[i], i2 = idx[(i + 1) % m];
            double cr = (x[i1] - x[i0]) * (y[i2] - y[i0]) - (y[i1] - y[i0]) * (x[i2] - x[i0]);
            if (cr <= 1e-12) continue; /* reflex or degenerate */
            int inside = 0;
            for (int k = 0; k < m; k++) {
                int ik = idx[k];
                if (ik == i0 || ik == i1 || ik == i2) continue;
                if (point_in_tri(x[ik], y[ik], x[i0], y[i0], x[i1], y[i1], x[i2], y[i2])) {
                    inside = 1;
                    break;
                }
            }
            if (inside) continue;
            tri[nt][0] = i0;
            tri[nt][1] = i1;
            tri[nt][2] = i2;
            nt++;
            for (int k = i; k < m - 1; k++) idx[k] = idx[k + 1];
            m--;
            found = 1;
            break;
        }
        if (!found) { /* degenerate polygon: clip anyway */
            tri[nt][0] = idx[0];
            tri[nt][1] = idx[1];
            tri[nt][2] = idx[2];
            nt++;
            for (int k = 1; k < m - 1; k++) idx[k] = idx[k + 1];
            m--;
        }
    }
    if (m == 3 && nt < maxtri) {
        tri[nt][0] = idx[0];
        tri[nt][1] = idx[1];
        tri[nt][2] = idx[2];
        nt++;
    }
    return nt;
}

void surf_mac(const SurfaceDef *s, double *mac, double *mac_le_x, double *mac_y) {
    Section sec[MAX_SECTIONS];
    int ns = surf_sections(s, sec);
    double A = 0, C2 = 0, CX = 0, CY = 0;
    const int N = 200;
    for (int i = 0; i < N; i++) {
        double e0 = (double)i / N, e1 = (double)(i + 1) / N, em = 0.5 * (e0 + e1);
        V3 le0, le1, le;
        double c0, c1, c, t;
        sec_interp(sec, ns, e0, &le0, &c0, &t, NULL);
        sec_interp(sec, ns, e1, &le1, &c1, &t, NULL);
        sec_interp(sec, ns, em, &le, &c, &t, NULL);
        double dy = sqrt(sq(le1.y - le0.y) + sq(le1.z - le0.z));
        A += c * dy;
        C2 += c * c * dy;
        CX += c * le.x * dy;
        CY += c * le.y * dy;
    }
    if (A <= 0) A = 1;
    *mac = C2 / A;
    *mac_le_x = CX / A;
    *mac_y = CY / A;
}
