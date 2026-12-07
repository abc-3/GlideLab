/*
 * export.c - build plans: SVG templates, build sheet, STL.
 */
#include "export.h"
#include "assembly.h"
#include "analysis.h"
#include "geometry.h"
#include "materials.h"
#include "../render/mesh.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <ctype.h>
#include <time.h>
#include <sys/stat.h>

void export_slug(const char *name, char *out, int cap) {
    int n = 0;
    for (const char *p = name; *p && n < cap - 1; p++) {
        unsigned char c = (unsigned char)*p;
        if (isalnum(c)) out[n++] = (char)tolower(c);
        else if (n > 0 && out[n - 1] != '_') out[n++] = '_';
    }
    while (n > 0 && out[n - 1] == '_') n--;
    out[n] = 0;
    if (!n) snprintf(out, cap, "glider");
}

static const char *inch_frac(double mm, char *buf, int cap) {
    double in = mm / 25.4;
    int best_den = 64, best_num = (int)lround(in * 64);
    for (int den = 2; den <= 64; den *= 2) {
        int num = (int)lround(in * den);
        if (fabs(num / (double)den - in) < 0.004) {
            best_den = den;
            best_num = num;
            break;
        }
    }
    int whole = best_num / best_den, rem = best_num % best_den;
    if (rem == 0) snprintf(buf, cap, "%d\"", whole);
    else if (whole == 0) snprintf(buf, cap, "%d/%d\"", rem, best_den);
    else snprintf(buf, cap, "%d-%d/%d\"", whole, rem, best_den);
    return buf;
}

/* ------------------------------------------------------------ SVG builder */
typedef struct {
    char *s;
    int len, cap;
    double x0, y0, x1, y1; /* bbox (mm) */
} Item;

static void it_init(Item *it) {
    memset(it, 0, sizeof *it);
    it->x0 = it->y0 = 1e30;
    it->x1 = it->y1 = -1e30;
}
static void it_box(Item *it, double x, double y) {
    if (x < it->x0) it->x0 = x;
    if (y < it->y0) it->y0 = y;
    if (x > it->x1) it->x1 = x;
    if (y > it->y1) it->y1 = y;
}
static void it_printf(Item *it, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static void it_printf(Item *it, const char *fmt, ...) {
    va_list ap;
    for (;;) {
        va_start(ap, fmt);
        int room = it->cap - it->len;
        int n = vsnprintf(it->s ? it->s + it->len : NULL, room > 0 ? (size_t)room : 0, fmt, ap);
        va_end(ap);
        if (n < room) {
            it->len += n;
            return;
        }
        int nc = (it->cap + n + 1) * 2;
        char *p = realloc(it->s, (size_t)nc);
        if (!p) return;
        it->s = p;
        it->cap = nc;
    }
}
static void it_text(Item *it, double x, double y, double size, const char *anchor, const char *txt) {
    char esc[512];
    int n = 0;
    for (const char *p = txt; *p && n < 500; p++) {
        if (*p == '<') n += snprintf(esc + n, sizeof esc - n, "&lt;");
        else if (*p == '>') n += snprintf(esc + n, sizeof esc - n, "&gt;");
        else if (*p == '&') n += snprintf(esc + n, sizeof esc - n, "&amp;");
        else esc[n++] = *p;
    }
    esc[n] = 0;
    it_printf(it, "<text x=\"%.2f\" y=\"%.2f\" font-size=\"%.1f\" text-anchor=\"%s\">%s</text>\n", x, y, size, anchor, esc);
    double w = strlen(txt) * size * 0.55;
    double xl = !strcmp(anchor, "middle") ? x - w / 2 : (!strcmp(anchor, "end") ? x - w : x);
    it_box(it, xl, y - size);
    it_box(it, xl + w, y + size * 0.3);
}
static void it_poly(Item *it, const double *x, const double *y, int n, int closed, const char *style) {
    it_printf(it, "<%s points=\"", closed ? "polygon" : "polyline");
    for (int i = 0; i < n; i++) {
        it_printf(it, "%.2f,%.2f ", x[i], y[i]);
        it_box(it, x[i], y[i]);
    }
    it_printf(it, "\" %s/>\n", style);
}
static void it_line(Item *it, double xa, double ya, double xb, double yb, const char *style) {
    it_printf(it, "<line x1=\"%.2f\" y1=\"%.2f\" x2=\"%.2f\" y2=\"%.2f\" %s/>\n", xa, ya, xb, yb, style);
    it_box(it, xa, ya);
    it_box(it, xb, yb);
}
static void it_circle(Item *it, double x, double y, double r, const char *style) {
    it_printf(it, "<circle cx=\"%.2f\" cy=\"%.2f\" r=\"%.2f\" %s/>\n", x, y, r, style);
    it_box(it, x - r, y - r);
    it_box(it, x + r, y + r);
}
static void it_cg_mark(Item *it, double x, double y, const char *label) {
    it_circle(it, x, y, 4, "fill=\"none\" stroke=\"#c00\" stroke-width=\"0.4\"");
    it_printf(it, "<path d=\"M%.2f %.2f A4 4 0 0 1 %.2f %.2f L%.2f %.2f Z M%.2f %.2f A4 4 0 0 1 %.2f %.2f L%.2f %.2f Z\" fill=\"#c00\"/>\n",
              x, y - 4, x + 4, y, x, y, x, y + 4, x - 4, y, x, y);
    it_line(it, x - 7, y, x + 7, y, "stroke=\"#c00\" stroke-width=\"0.3\"");
    it_line(it, x, y - 7, x, y + 7, "stroke=\"#c00\" stroke-width=\"0.3\"");
    if (label) it_text(it, x + 8, y + 9, 3.5, "start", label);
}
static void it_arrow(Item *it, double xa, double ya, double xb, double yb, const char *label) {
    it_line(it, xa, ya, xb, yb, "stroke=\"#777\" stroke-width=\"0.35\"");
    double dx = xb - xa, dy = yb - ya, l = sqrt(dx * dx + dy * dy);
    if (l < 1e-6) return;
    dx /= l;
    dy /= l;
    it_line(it, xb, yb, xb - 4 * dx - 2 * dy, yb - 4 * dy + 2 * dx, "stroke=\"#777\" stroke-width=\"0.35\"");
    it_line(it, xb, yb, xb - 4 * dx + 2 * dy, yb - 4 * dy - 2 * dx, "stroke=\"#777\" stroke-width=\"0.35\"");
    if (label) it_text(it, 0.5 * (xa + xb), 0.5 * (ya + yb) - 1.5, 3.0, "middle", label);
}

static const char *CUT = "fill=\"none\" stroke=\"#000\" stroke-width=\"0.35\"";
static const char *DASH = "stroke=\"#0055cc\" stroke-width=\"0.3\" stroke-dasharray=\"3,2\"";
static const char *THIN = "stroke=\"#999\" stroke-width=\"0.25\"";

static void stock_label(const char *mat, double t, char *buf, int cap) {
    char fr[32];
    const Material *m = mat_by_id(mat);
    if (m->cls == MC_PAPER) snprintf(buf, cap, "%s, %.2f mm", m->name, t);
    else snprintf(buf, cap, "%s, %.1f mm (%s)", m->name, t, inch_frac(t, fr, sizeof fr));
}

/* planform template of a surface (flat, unfolded) */
static void surface_template(const Design *d, int pi, Item *it, double mass_g) {
    const Part *p = &d->parts[pi];
    const SurfaceDef *s = &p->s;
    Section sec[MAX_SECTIONS];
    int ns = surf_sections(s, sec);
    double yu[MAX_SECTIONS], xle[MAX_SECTIONS], ch[MAX_SECTIONS];
    double acc = 0;
    for (int k = 0; k < ns; k++) {
        if (k > 0) acc += s->panel[k - 1].span;
        yu[k] = acc;
        xle[k] = sec[k].le.x;
        ch[k] = sec[k].chord;
    }
    int both = s->mirror && s->cj == CJ_CONTINUOUS && fabs(p->pos[1]) <= 1.0;
    double px[2 * MAX_SECTIONS * 2 + 4], py[2 * MAX_SECTIONS * 2 + 4];
    int n = 0;
    if (both) {
        for (int k = ns - 1; k >= 0; k--) {
            px[n] = -yu[k];
            py[n++] = xle[k];
        }
        for (int k = 1; k < ns; k++) {
            px[n] = yu[k];
            py[n++] = xle[k];
        }
        for (int k = ns - 1; k >= 0; k--) {
            px[n] = yu[k];
            py[n++] = xle[k] + ch[k];
        }
        for (int k = 1; k < ns; k++) {
            px[n] = -yu[k];
            py[n++] = xle[k] + ch[k];
        }
    } else {
        for (int k = 0; k < ns; k++) {
            px[n] = yu[k];
            py[n++] = xle[k];
        }
        for (int k = ns - 1; k >= 0; k--) {
            px[n] = yu[k];
            py[n++] = xle[k] + ch[k];
        }
    }
    it_poly(it, px, py, n, 1, CUT);
    /* panel breaks (dihedral) */
    double raise = 0;
    for (int k = 1; k < ns; k++) {
        raise += s->panel[k - 1].span * sin(s->panel[k - 1].dihedral * DEG2RAD);
        for (int sg = (both ? -1 : 1); sg <= 1; sg += 2) {
            double x = sg * yu[k];
            if (k < ns - 1) it_line(it, x, xle[k], x, xle[k] + ch[k], DASH);
        }
    }
    if (s->mirror) {
        char b[160];
        double tip_raise = 0;
        for (int k = 0; k < s->npanels; k++) tip_raise += s->panel[k].span * sin(s->panel[k].dihedral * DEG2RAD);
        snprintf(b, sizeof b, "Dihedral: block each tip up %.0f mm (%.1f deg) when joining", tip_raise,
                 s->npanels ? s->panel[0].dihedral : 0);
        it_text(it, both ? 0 : yu[ns - 1] * 0.5, xle[0] + ch[0] + 16, 3.5, "middle", b);
        if (both) it_line(it, 0, xle[0] - 3, 0, xle[0] + ch[0] + 3, DASH);
    }
    /* control surface hinge */
    if (s->flap_chord > 0) {
        double semi = 0;
        for (int k = 0; k < s->npanels; k++) semi += s->panel[k].span;
        for (int sg = (both ? -1 : 1); sg <= 1; sg += 2) {
            double ya = s->flap_from * semi, yb = s->flap_to * semi;
            const int N = 12;
            double hx[N + 1], hy[N + 1];
            for (int i = 0; i <= N; i++) {
                double y = ya + (yb - ya) * i / N;
                double eta = y / fmax(semi, 1e-9);
                V3 le;
                double c, tw;
                sec_interp(sec, ns, eta, &le, &c, &tw, NULL);
                hx[i] = sg * y;
                hy[i] = le.x + (1 - s->flap_chord) * c;
            }
            it_poly(it, hx, hy, N + 1, 0, "fill=\"none\" stroke=\"#0055cc\" stroke-width=\"0.3\" stroke-dasharray=\"1.5,1.5\"");
        }
        char b[128];
        snprintf(b, sizeof b, "Hinge line: score lightly, set %+.0f deg (TE down +)%s", s->flap_defl,
                 s->flap_diff != 0 ? ", plus aileron differential" : "");
        it_text(it, both ? 0 : yu[ns - 1] * 0.5, xle[0] + ch[0] + 22, 3.2, "middle", b);
    }
    /* built-up: rib stations and spar */
    if (s->st == ST_BUILT_UP && s->rib_spacing > 1) {
        double semi = yu[ns - 1];
        int nrib = (int)(semi / s->rib_spacing) + 1;
        for (int r = 0; r <= nrib; r++) {
            double y = fmin(r * s->rib_spacing, semi);
            double eta = y / fmax(semi, 1e-9);
            V3 le;
            double c, tw;
            sec_interp(sec, ns, eta, &le, &c, &tw, NULL);
            for (int sg = (both ? -1 : 1); sg <= 1; sg += 2) it_line(it, sg * y, le.x, sg * y, le.x + c, THIN);
        }
        it_text(it, semi * 0.5, xle[0] - 6, 3.2, "middle", "Rib stations (thin lines); main spar at 30% chord");
    }
    /* grain arrow */
    const Material *m = mat_by_id(s->mat);
    if (m->cls == MC_WOOD && (s->st == ST_SHEET)) {
        double y0 = both ? -yu[ns - 1] * 0.35 : yu[ns - 1] * 0.15, y1 = both ? yu[ns - 1] * 0.35 : yu[ns - 1] * 0.6;
        double xm = xle[0] + ch[0] * 0.45;
        it_arrow(it, y0, xm, y1, xm, "GRAIN");
    }
    /* labels */
    char b[200], st[160];
    double t = surf_section_thickness(s, s->root_chord);
    if (s->st == ST_SHEET || s->st == ST_FOLDED_PAPER) stock_label(s->mat, s->sheet_t, st, sizeof st);
    else if (s->st == ST_PRINTED) snprintf(st, sizeof st, "3D print in %s (see STL)", m->name);
    else if (s->st == ST_BUILT_UP) snprintf(st, sizeof st, "Built-up: %s ribs, %s covering", m->name, mat_by_id(s->cover)->name);
    else snprintf(st, sizeof st, "Carve from %s block, %.1f mm thick", m->name, t);
    snprintf(b, sizeof b, "%s%s", p->name, s->mirror && !both ? "  -  cut 2 (one reversed)" : "");
    it_text(it, both ? 0 : yu[ns - 1] * 0.5, xle[0] - 16, 5, "middle", b);
    snprintf(b, sizeof b, "%s  |  target %.1f g%s", st, mass_g, s->st == ST_FOLDED_PAPER ? "  |  fold in layers" : "");
    it_text(it, both ? 0 : yu[ns - 1] * 0.5, xle[0] - 10, 3.5, "middle", b);
    it_text(it, both ? -yu[ns - 1] : 0, xle[0] - 2, 3, "start", "LE");
}

static void rib_template(const SurfaceDef *s, double chord, const char *label, Item *it) {
    const int N = 40;
    double x[2 * N + 2], y[2 * N + 2];
    int n = 0;
    for (int i = 0; i <= N; i++) {
        double xi = 0.5 * (1 - cos(M_PI * i / N)), zc, yt;
        airfoil_shape(s->af, s->thick_pct * 0.01, s->camber_pct * 0.01, xi, &zc, &yt);
        x[n] = xi * chord;
        y[n++] = -(zc + yt) * chord;
    }
    for (int i = N; i >= 0; i--) {
        double xi = 0.5 * (1 - cos(M_PI * i / N)), zc, yt;
        airfoil_shape(s->af, s->thick_pct * 0.01, s->camber_pct * 0.01, xi, &zc, &yt);
        x[n] = xi * chord;
        y[n++] = -(zc - yt) * chord;
    }
    it_poly(it, x, y, n, 1, CUT);
    /* spar notch at 30% */
    double zc, yt;
    airfoil_shape(s->af, s->thick_pct * 0.01, s->camber_pct * 0.01, 0.3, &zc, &yt);
    double top = -(zc + yt) * chord;
    it_printf(it, "<rect x=\"%.2f\" y=\"%.2f\" width=\"%.2f\" height=\"%.2f\" fill=\"none\" stroke=\"#0055cc\" stroke-width=\"0.3\"/>\n",
              0.3 * chord - s->spar_w / 2, top, s->spar_w, s->spar_h);
    it_text(it, chord * 0.5, top - 6, 3.5, "middle", label);
}

static void body_template(const Design *d, int pi, Item *it, double mass_g, double cg_x, int show_cg, double rho,
                          const char *cg_label) {
    const Part *p = &d->parts[pi];
    const BodyDef *b = &p->b;
    const Material *m = mat_by_id(b->mat);
    char buf[200], st[96];
    if (b->kind == BK_PROFILE && b->nprof >= 3) {
        double x[MAX_PROFILE], y[MAX_PROFILE];
        for (int i = 0; i < b->nprof; i++) {
            x[i] = b->prof_x[i];
            y[i] = -b->prof_z[i];
        }
        it_poly(it, x, y, b->nprof, 1, CUT);
    } else {
        Station sts[MAX_STATIONS];
        int n = body_stations(b, sts, 40);
        double x[2 * MAX_STATIONS + 2], y[2 * MAX_STATIONS + 2];
        int k = 0;
        x[k] = 0;
        y[k++] = -0.5 * (sts[0].ztop + sts[0].zbot);
        for (int i = 0; i < n; i++) {
            x[k] = sts[i].x;
            y[k++] = -sts[i].ztop;
        }
        x[k] = b->length;
        y[k++] = -0.5 * (sts[n - 1].ztop + sts[n - 1].zbot);
        for (int i = n - 1; i >= 0; i--) {
            x[k] = sts[i].x;
            y[k++] = -sts[i].zbot;
        }
        it_poly(it, x, y, k, 1, CUT);
    }
    /* where other parts attach */
    for (int j = 0; j < d->njoints; j++) {
        const JointDef *jd = &d->joints[j];
        if (jd->a != pi) continue;
        const Part *c = &d->parts[jd->b];
        double lx0, lx1, lz;
        if (c->kind == PK_SURFACE) {
            lx0 = c->pos[0] - p->pos[0];
            lx1 = lx0 + c->s.root_chord * cos(c->s.incidence * DEG2RAD);
            lz = c->pos[2] - p->pos[2];
            if (jd->style == JS_SLOT && fabs(c->s.roll) < 45) {
                double t = surf_root_thickness(&c->s);
                it_printf(it, "<rect x=\"%.2f\" y=\"%.2f\" width=\"%.2f\" height=\"%.2f\" fill=\"#eef\" stroke=\"#0055cc\" stroke-width=\"0.3\"/>\n",
                          lx0, -lz - t / 2, lx1 - lx0, t);
                snprintf(buf, sizeof buf, "slot for %s (%.1f deg)", c->name, c->s.incidence);
            } else {
                it_line(it, lx0, -lz, lx1, -lz, DASH);
                snprintf(buf, sizeof buf, "%s here", c->name);
            }
            it_text(it, lx0, -lz + 5, 3, "start", buf);
        } else if (c->kind == PK_BALLAST) {
            it_circle(it, c->pos[0] - p->pos[0], -(c->pos[2] - p->pos[2]), 2.5, "fill=\"#4e9e52\" stroke=\"none\"");
            it_text(it, c->pos[0] - p->pos[0] + 4, -(c->pos[2] - p->pos[2]), 3, "start", "ballast");
        } else if (jd->style == JS_MAGNET || c->kind == PK_BODY) {
            /* attached body or magnets: mark */
        }
    }
    for (int j = 0; j < d->njoints; j++) {
        const JointDef *jd = &d->joints[j];
        if (jd->style != JS_MAGNET || (jd->a != pi && jd->b != pi)) continue;
        for (int q = 0; q < jd->mag_pairs; q++) {
            double off = (q - 0.5 * (jd->mag_pairs - 1)) * jd->mag_spacing;
            double mx = jd->pos[0] + off - p->pos[0], mz = jd->pos[2] - p->pos[2];
            it_circle(it, mx, -mz, jd->mag_dia / 2, "fill=\"none\" stroke=\"#c06000\" stroke-width=\"0.35\"");
        }
        snprintf(buf, sizeof buf, "magnets: %d x %.1f mm dia, %.1f mm thick, %.0f mm apart", jd->mag_pairs, jd->mag_dia,
                 jd->mag_thick, jd->mag_spacing);
        it_text(it, jd->pos[0] - p->pos[0], -(jd->pos[2] - p->pos[2]) + 8, 3, "middle", buf);
    }
    if (d->hook_part == pi) {
        it_circle(it, d->hook[0] - p->pos[0], -(d->hook[2] - p->pos[2]), 1.5, "fill=\"#333\"");
        it_text(it, d->hook[0] - p->pos[0] + 3, -(d->hook[2] - p->pos[2]) + 5, 3, "start", "launch hook");
    }
    if (show_cg) it_cg_mark(it, cg_x - p->pos[0], -(it->y1 + 2) * 0 + 6, cg_label);
    if (b->kind == BK_PROFILE || b->kind == BK_STICK) stock_label(b->mat, b->width, st, sizeof st);
    else if (b->st == BS_PRINTED) snprintf(st, sizeof st, "3D print in %s (see STL)", m->name);
    else if (b->kind == BK_TUBE) snprintf(st, sizeof st, "Roll from %s, %.0f mm diameter", m->name, b->width);
    else snprintf(st, sizeof st, "%s (%s)", m->name, bodystruct_name(b->st));
    snprintf(buf, sizeof buf, "%s  |  %s  |  target %.1f g", p->name, st, mass_g);
    it_text(it, 0, it->y0 - 4, 5, "start", buf);
    (void)rho;
}

int export_svg_templates(const Design *d, const char *path) {
    Assembly *as = calloc(1, sizeof(Assembly));
    if (!as) return 0;
    assembly_build(as, d, NULL);
    Item items[MAX_PARTS * 3];
    int ni = 0;
    /* per-group CG (balance point) for fuselage marks */
    char groups[8][NAME_LEN];
    int ng = design_group_list(d, groups, 8);
    double gcg[8] = {0};
    for (int g = 0; g < ng; g++) {
        Assembly *ga = calloc(1, sizeof(Assembly));
        if (!ga) continue;
        assembly_build(ga, d, groups[g]);
        gcg[g] = -ga->cg.x * 1e3;
        free(ga);
    }
    for (int i = 0; i < d->nparts; i++) {
        const Part *p = &d->parts[i];
        double mg = assembly_part_mass(as, i) * 1e3;
        if (p->kind == PK_SURFACE) {
            Item *it = &items[ni++];
            it_init(it);
            surface_template(d, i, it, mg);
            if (p->s.st == ST_BUILT_UP) {
                Section sec[MAX_SECTIONS];
                int ns = surf_sections(&p->s, sec);
                for (int k = 0; k < ns && ni < MAX_PARTS * 3; k += (ns > 2 ? ns - 1 : 1)) {
                    Item *r = &items[ni++];
                    it_init(r);
                    char lab[96];
                    snprintf(lab, sizeof lab, "%s rib, chord %.0f mm", p->name, sec[k].chord);
                    rib_template(&p->s, sec[k].chord, lab, r);
                }
            }
        } else if (p->kind == PK_BODY) {
            Item *it = &items[ni++];
            it_init(it);
            int g = 0;
            for (int q = 0; q < ng; q++)
                if (!strcmp(groups[q], p->group)) g = q;
            /* the main (longest) body of each group carries the balance mark */
            int main_body = 1;
            for (int q = 0; q < d->nparts; q++)
                if (q != i && d->parts[q].kind == PK_BODY && !strcmp(d->parts[q].group, p->group) &&
                    d->parts[q].b.length > p->b.length)
                    main_body = 0;
            char lab[96];
            snprintf(lab, sizeof lab, "BALANCE POINT (%s): %.0f mm from datum", p->group, gcg[g]);
            body_template(d, i, it, mg, gcg[g], main_body, 0, lab);
        }
    }
    /* title block item */
    Item *tb = &items[ni++];
    it_init(tb);
    it_text(tb, 0, 0, 7, "start", d->name);
    it_text(tb, 0, 9, 3.5, "start", "GliderLab 1:1 templates - print at 100% (no 'fit to page'), check the 100 mm bar");
    it_line(tb, 0, 16, 100, 16, "stroke=\"#000\" stroke-width=\"0.6\"");
    for (int k = 0; k <= 10; k++) it_line(tb, k * 10, 14 + (k % 5 ? 1 : 0), k * 10, 18 - (k % 5 ? 1 : 0), "stroke=\"#000\" stroke-width=\"0.3\"");
    it_text(tb, 50, 24, 3.5, "middle", "100 mm");
    it_text(tb, 0, 32, 3.2, "start", "Solid: cut lines.  Blue dashed: panel breaks / hinge lines / attachment lines.  Red: balance point.");

    /* pack rows */
    const double PAGE_W = 1100, GAP = 18, M = 15;
    double x = M, y = M, rowh = 0, maxw = 0;
    double tx[MAX_PARTS * 3], ty[MAX_PARTS * 3];
    for (int i = ni - 1, k = 0; k < ni; k++, i = (i + 1) % ni) {
        Item *it = &items[i];
        double w = it->x1 - it->x0, h = it->y1 - it->y0;
        if (x + w > PAGE_W - M && x > M) {
            x = M;
            y += rowh + GAP;
            rowh = 0;
        }
        tx[i] = x - it->x0;
        ty[i] = y - it->y0;
        x += w + GAP;
        if (h > rowh) rowh = h;
        if (x > maxw) maxw = x;
    }
    double H = y + rowh + M, W = fmax(maxw, 200) + M;
    FILE *f = fopen(path, "w");
    if (!f) {
        for (int i = 0; i < ni; i++) free(items[i].s);
        free(as);
        return 0;
    }
    fprintf(f, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
    fprintf(f, "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"%.1fmm\" height=\"%.1fmm\" viewBox=\"0 0 %.1f %.1f\" "
               "font-family=\"Helvetica, Arial, sans-serif\">\n", W, H, W, H);
    fprintf(f, "<rect x=\"0\" y=\"0\" width=\"%.1f\" height=\"%.1f\" fill=\"#fff\"/>\n", W, H);
    for (int i = 0; i < ni; i++) {
        fprintf(f, "<g transform=\"translate(%.2f %.2f)\">\n", tx[i], ty[i]);
        if (items[i].s) fwrite(items[i].s, 1, (size_t)items[i].len, f);
        fprintf(f, "</g>\n");
        free(items[i].s);
    }
    fprintf(f, "</svg>\n");
    fclose(f);
    free(as);
    return 1;
}

/* ------------------------------------------------------------ build sheet */
int export_build_sheet(const Design *d, const char *path, const EnvSpec *env) {
    FILE *f = fopen(path, "w");
    if (!f) return 0;
    Assembly *as = calloc(1, sizeof(Assembly));
    Analysis *an = calloc(1, sizeof(Analysis));
    if (!as || !an) {
        fclose(f);
        free(as);
        free(an);
        return 0;
    }
    assembly_build(as, d, NULL);
    char groups[8][NAME_LEN];
    int ng = design_group_list(d, groups, 8);
    char fr[32];
    time_t now = time(NULL);
    char date[32];
    strftime(date, sizeof date, "%Y-%m-%d", localtime(&now));
    char slug[96];
    export_slug(d->name, slug, sizeof slug);

    fprintf(f, "# %s - build sheet\n\n", d->name);
    fprintf(f, "_Generated by GliderLab on %s. Templates: `%s_templates.svg` (print at 100%%, check the 100 mm scale bar)._\n\n", date, slug);
    if (d->notes[0]) fprintf(f, "> %s\n\n", d->notes);

    fprintf(f, "## 1. Predicted performance\n\n");
    fprintf(f, "| Glider | Mass | Span | Wing area | Wing loading | Balance point | Trim speed | Glide ratio | Sink | Static margin |\n");
    fprintf(f, "|---|---|---|---|---|---|---|---|---|---|\n");
    for (int g = -1; g < ng; g++) {
        if (g == -1 && ng < 2) continue;
        const char *grp = g < 0 ? NULL : groups[g];
        LaunchSpec ls;
        launch_default(&ls, LAUNCH_HAND);
        analyze_design(an, d, grp, env, &ls);
        char vtxt[32] = "no trim", ldtxt[32] = "-", sinktxt[32] = "-";
        if (an->trimmed) {
            snprintf(vtxt, sizeof vtxt, "%.1f m/s", an->V);
            snprintf(ldtxt, sizeof ldtxt, "%.1f : 1", an->LD);
            snprintf(sinktxt, sizeof sinktxt, "%.2f m/s", an->sink);
        }
        fprintf(f, "| %s | %.1f g | %.0f mm | %.2f dm² | %.1f g/dm² | %.0f mm from datum (%.0f%% MAC) | %s | %s | %s | %.0f%% |\n",
                grp ? grp : "Combined (mated)", an->mass_g, an->span_mm, an->Sref_dm2, an->wing_loading, an->cg_x_mm,
                an->cg_pct_mac, vtxt, ldtxt, sinktxt, an->static_margin);
    }
    fprintf(f, "\n");

    fprintf(f, "## 2. Cut list and weigh-in targets\n\n");
    fprintf(f, "Weigh every finished part on a 0.01 g scale and enter it in GliderLab (Workshop > part > *Measured mass*). "
               "The simulator then re-computes the balance point, trim and strength with your real parts.\n\n");
    fprintf(f, "| # | Part | Group | Material / stock | Size | Qty | Predicted mass | Measured mass |\n|---|---|---|---|---|---|---|---|\n");
    double area_by_stock[64] = {0};
    char stock_name[64][96];
    int nstock = 0;
    for (int i = 0; i < d->nparts; i++) {
        const Part *p = &d->parts[i];
        double mg = assembly_part_mass(as, i) * 1e3;
        char stock[192] = "", size[96] = "";
        int qty = 1;
        double area_mm2 = 0;
        if (p->kind == PK_SURFACE) {
            const SurfaceDef *s = &p->s;
            const Material *m = mat_by_id(s->mat);
            qty = s->mirror && s->cj != CJ_CONTINUOUS ? 2 : 1;
            switch (s->st) {
            case ST_SHEET: snprintf(stock, sizeof stock, "%s sheet %.1f mm (%s)", m->name, s->sheet_t, inch_frac(s->sheet_t, fr, sizeof fr)); break;
            case ST_FOLDED_PAPER: snprintf(stock, sizeof stock, "%s, %d layers", m->name, s->layers); break;
            case ST_PRINTED: snprintf(stock, sizeof stock, "3D print %s, %.2f mm wall, %.0f%% infill", m->name, s->wall, s->infill); break;
            case ST_BUILT_UP: snprintf(stock, sizeof stock, "%s ribs %.1f mm + %s spar %.1fx%.1f + %s", m->name, s->sheet_t,
                                       mat_by_id(s->spar_mat)->name, s->spar_w, s->spar_h, mat_by_id(s->cover)->name); break;
            default: snprintf(stock, sizeof stock, "%s block", m->name); break;
            }
            snprintf(size, sizeof size, "span %.0f, root chord %.0f mm", (s->mirror ? 2 : 1) * surface_semispan(s), s->root_chord);
            area_mm2 = surface_area(s);
            if (s->st == ST_SHEET || s->st == ST_FOLDED_PAPER) {
                char key[96];
                snprintf(key, sizeof key, "%s %.2f mm", m->name, s->sheet_t);
                int k;
                for (k = 0; k < nstock; k++)
                    if (!strcmp(stock_name[k], key)) break;
                if (k == nstock && nstock < 64) snprintf(stock_name[nstock++], 96, "%s", key);
                if (k < 64) area_by_stock[k] += area_mm2 * (s->st == ST_FOLDED_PAPER ? s->layers : 1);
            }
        } else if (p->kind == PK_BODY) {
            const BodyDef *b = &p->b;
            const Material *m = mat_by_id(b->mat);
            if (b->kind == BK_PROFILE) snprintf(stock, sizeof stock, "%s sheet %.1f mm (%s)", m->name, b->width, inch_frac(b->width, fr, sizeof fr));
            else if (b->kind == BK_STICK) snprintf(stock, sizeof stock, "%s strip %.1f x %.1f mm", m->name, b->width, b->height);
            else if (b->st == BS_PRINTED) snprintf(stock, sizeof stock, "3D print %s, %.2f mm wall", m->name, b->wall);
            else snprintf(stock, sizeof stock, "%s, %s", m->name, bodystruct_name(b->st));
            snprintf(size, sizeof size, "%.0f x %.0f mm", b->length, b->height);
            if (b->kind == BK_PROFILE) {
                char key[96];
                snprintf(key, sizeof key, "%s %.2f mm", m->name, b->width);
                int k;
                for (k = 0; k < nstock; k++)
                    if (!strcmp(stock_name[k], key)) break;
                if (k == nstock && nstock < 64) snprintf(stock_name[nstock++], 96, "%s", key);
                if (k < 64) area_by_stock[k] += fabs(poly_area(b->prof_x, b->prof_z, b->nprof));
            }
        } else {
            const BallastItem *it = ballast_by_id(p->bl.item);
            if (it->mass > 0) snprintf(stock, sizeof stock, "%s", it->name);
            else snprintf(stock, sizeof stock, "%s", it->name);
            qty = it->mass > 0 ? p->bl.count : 1;
            snprintf(size, sizeof size, "%.1f g", mg);
        }
        fprintf(f, "| %d | %s | %s | %s | %s | %d | %.2f g | %s |\n", i + 1, p->name, p->group, stock, size, qty, mg,
                p->measured_g > 0 ? (snprintf(fr, sizeof fr, "%.2f g", p->measured_g), fr) : "______ g");
    }
    fprintf(f, "\nMagnets, glue and paint add mass at the joints; the totals above include them.\n\n");
    if (nstock) {
        fprintf(f, "### Sheet stock to buy\n\n| Stock | Area needed | Suggested purchase |\n|---|---|---|\n");
        for (int k = 0; k < nstock; k++) {
            double a = area_by_stock[k] / 0.65; /* nesting waste */
            double sheet = 101.6 * 914.4;
            if (strstr(stock_name[k], "paper") || strstr(stock_name[k], "Paper") || strstr(stock_name[k], "stock"))
                fprintf(f, "| %s | %.0f cm² | %d sheet(s) of A4/Letter |\n", stock_name[k], area_by_stock[k] / 100, (int)ceil(a / (210.0 * 297.0)));
            else
                fprintf(f, "| %s | %.0f cm² | %d sheet(s) of 4 in x 36 in |\n", stock_name[k], area_by_stock[k] / 100, (int)ceil(a / sheet));
        }
        fprintf(f, "\n");
    }

    fprintf(f, "## 3. Assembly order\n\n");
    int step = 1;
    for (int i = 0; i < d->nparts; i++) {
        const Part *p = &d->parts[i];
        if (p->kind != PK_SURFACE || !p->s.mirror || fabs(p->pos[1]) > 1.0) continue;
        const SurfaceDef *s = &p->s;
        double tip = 0;
        for (int k = 0; k < s->npanels; k++) tip += s->panel[k].span * sin(s->panel[k].dihedral * DEG2RAD);
        const Adhesive *a = adh_by_id(s->cj_adh);
        switch (s->cj) {
        case CJ_CONTINUOUS:
            fprintf(f, "%d. **%s**: one piece. %s to %.0f mm tip height each side.\n", step++, p->name,
                    s->st == ST_FOLDED_PAPER ? "Fold the dihedral" : "Crack the centre line and bend", tip);
            break;
        case CJ_BRACE:
            fprintf(f, "%d. **%s**: sand the root edges to the dihedral angle, block each tip up %.0f mm, glue with %s and add a plywood dihedral brace (%.0f min cure).\n",
                    step++, p->name, tip, a->name, a->cure_min);
            break;
        case CJ_TAPE_WRAP:
            fprintf(f, "%d. **%s**: join the halves with %s, tips %.0f mm up, then wrap the joint with glass / paper tape.\n", step++, p->name, a->name, tip);
            break;
        default:
            fprintf(f, "%d. **%s**: butt-join the halves with %s, tips %.0f mm up (%.0f min cure). End-grain joints are weak - consider a brace.\n",
                    step++, p->name, a->name, tip, a->cure_min);
            break;
        }
    }
    for (int j = 0; j < d->njoints; j++) {
        const JointDef *jd = &d->joints[j];
        const Part *pa = &d->parts[jd->a], *pb = &d->parts[jd->b];
        const Adhesive *a = adh_by_id(jd->adh);
        if (jd->style == JS_MAGNET) {
            fprintf(f, "%d. **%s** (%s to %s): epoxy %d pair(s) of %s %.1f x %.1f mm magnets %.0f mm apart, %.1f mm / %.1f mm below the surfaces. "
                       "**Check polarity first** - stack the magnets, mark the touching faces, and glue so marked faces meet.\n",
                    step++, jd->name, pa->name, pb->name, jd->mag_pairs, jd->mag_grade, jd->mag_dia, jd->mag_thick, jd->mag_spacing,
                    jd->cover_a, jd->cover_b);
            continue;
        }
        if (jd->style == JS_FOLD) {
            fprintf(f, "%d. **%s**: fold %s against %s along the marked line and crease it sharply.\n", step++, jd->name, pb->name, pa->name);
            continue;
        }
        const char *how = jd->style == JS_SLOT ? "slide through its slot and glue" :
                          jd->style == JS_SADDLE ? "glue on top (saddle) and add small fillets" :
                          jd->style == JS_LAP ? "overlap and glue" : "butt-glue";
        const char *why;
        double c1 = adhesive_compat(a, mat_by_id(pa->kind == PK_SURFACE ? pa->s.mat : (pa->kind == PK_BODY ? pa->b.mat : "clay")), &why);
        fprintf(f, "%d. **%s**: %s %s to %s with %s (handle after ~%.0f min)%s%s.\n", step++, jd->name, how, pb->name, pa->name,
                a->name, a->cure_min, c1 < 0.9 ? " - note: " : "", c1 < 0.9 ? why : "");
    }
    fprintf(f, "\nCheck alignment after every joint: wings square to the fuselage, stabiliser parallel to the wing when viewed from behind, fin vertical.\n\n");

    fprintf(f, "## 4. Balancing and trimming\n\n");
    for (int g = 0; g < ng; g++) {
        LaunchSpec ls;
        launch_default(&ls, LAUNCH_HAND);
        analyze_design(an, d, groups[g], env, &ls);
        fprintf(f, "### %s\n\n", groups[g]);
        fprintf(f, "* Balance point: **%.0f mm** from the datum (nose), which is %.0f%% of the mean wing chord. "
                   "Support the glider on two fingertips at the red marks; add or remove clay at the nose until it sits level.\n",
                an->cg_x_mm, an->cg_pct_mac);
        fprintf(f, "* Neutral point %.0f mm - keep the balance point ahead of it (static margin now %.0f%%, target ~%.0f%%).\n",
                an->np_x_mm, an->static_margin, an->target_margin);
        if (fabs(an->ballast_g) > 0.2)
            fprintf(f, "* Suggested ballast change for the target margin: **%+.1f g** at %.0f mm.\n", an->ballast_g, an->ballast_x_mm);
        if (an->trimmed)
            fprintf(f, "* Expected glide: %.1f m/s, %.1f deg angle of attack, glide ratio %.1f, sink %.2f m/s. "
                       "Best glide ratio %.1f at %.1f m/s.\n", an->V, an->alpha_deg, an->LD, an->sink, an->best_LD, an->best_LD_V);
        else fprintf(f, "* %s\n", an->trim_msg);
        for (int a = 0; a < an->nadvice; a++) fprintf(f, "* %s\n", an->advice[a]);
        fprintf(f, "* Test glides: launch gently level over long grass. Stalls (nose rises, drops) -> add nose weight or reduce up-trim. "
                   "Dives -> remove nose weight or add a little up-trim. Turns -> check for warps, adjust the rudder tab. "
                   "Change one thing at a time and log each flight.\n\n");
    }

    /* magnets / release */
    int any_mag = 0;
    for (int j = 0; j < d->njoints; j++)
        if (d->joints[j].style == JS_MAGNET) any_mag = 1;
    if (any_mag) {
        LaunchSpec ls;
        launch_default(&ls, LAUNCH_HIGHSTART);
        analyze_design(an, d, NULL, env, &ls);
        fprintf(f, "## 5. Magnetic attachment and release calibration\n\n");
        for (int r = 0; r < an->nrel; r++) {
            const ReleaseReport *rr = &an->rel[r];
            fprintf(f, "**%s** - predicted pull %.2f N (%.0f g-force) total at %.1f mm gap, %.2f N per pair.\n\n", rr->name, rr->pull_N,
                    rr->pull_N / G0 * 1e3, rr->gap_mm, rr->pull_pair_N);
            fprintf(f, "| Gap (mm) |");
            for (int g = 0; g < 6; g++) fprintf(f, " %.1f |", rr->gaps_mm[g]);
            fprintf(f, "\n|---|---|---|---|---|---|---|\n| Pull per pair (g-force) |");
            for (int g = 0; g < 6; g++) fprintf(f, " %.0f |", rr->gaps_N[g] / G0 * 1e3);
            fprintf(f, "\n\n");
            fprintf(f, "1. **Measure the real pull**: hang the carried glider's magnet plate from a kitchen scale / luggage scale, "
                       "pull straight off and note the peak reading. Enter it in GliderLab (joint > *Measured pull*) - magnets vary +-15%%.\n");
            fprintf(f, "2. In the trimmed glide the joint carries %.3f N (%s).\n", fabs(rr->tension_glide_N),
                    rr->tension_glide_N < 0 ? "the orbiter presses down on the cradle" : "the orbiter pulls up");
            if (rr->rel == REL_AERO_TRIGGER || rr->rel == REL_TIMER_TRIGGER) {
                fprintf(f, "3. **Airflow trigger**: area %.1f cm², lift coefficient ~%.2f. Lift F = ½ ρ V² A Cl. With the spring preload of %.2f N·mm "
                           "at %.0f mm arm it trips at **%.1f m/s**.\n", rr->trig_area_cm2, rr->trig_cl, rr->preload_Nmm, rr->trig_arm_mm, rr->v_trigger);
                fprintf(f, "4. **Bench calibration**: hang **%.1f g** (e.g. paper clips) at the trigger's centre of pressure - it should just trip. "
                           "Then test in front of a fan / from a car window at the trip speed.\n", rr->calib_grams);
            } else if (rr->rel == REL_TIMER) {
                fprintf(f, "3. **Timer**: set the timer to %.1f s after launch (tow release). The kicker must push harder than the magnets: test on the bench.\n", rr->timer_s);
            } else if (rr->rel == REL_MANUAL) {
                fprintf(f, "3. **Radio release**: servo pushes the magnets apart on command.\n");
            } else {
                fprintf(f, "3. **No mechanism**: the orbiter only separates if aerodynamic / inertial loads beat the magnets");
                if (rr->v_release > 0) fprintf(f, " (predicted above %.1f m/s in level flight)", rr->v_release);
                fprintf(f, ".\n");
            }
            fprintf(f, "%d. Test the combination low and slow first, over soft grass. Watch that the orbiter climbs away from the carrier without touching its fin.\n\n",
                    (rr->rel == REL_AERO_TRIGGER || rr->rel == REL_TIMER_TRIGGER) ? 5 : 4);
        }
        fprintf(f, "_Safety: neodymium magnets snap together and can pinch fingers or shatter; keep them away from small children (swallowing hazard) and electronics._\n\n");
    }

    fprintf(f, "## 6. Launching\n\n");
    {
        LaunchSpec ls;
        launch_default(&ls, LAUNCH_CATAPULT);
        analyze_design(an, d, NULL, env, &ls);
        fprintf(f, "* **Hand launch**: level or slightly nose-down at about the trim speed (%.1f m/s), wings level.\n", an->V);
        fprintf(f, "* **Catapult** (%s, %.0f mm stretch): ~%.1f m/s off the band, peak %.0f g on the airframe.\n",
                band_by_id(ls.band)->name, ls.stretch * 1e3, an->launch_speed, an->launch_accel_g);
        double worst = 0;
        const char *wn = "";
        for (int j = 0; j < an->njoints; j++)
            if (!an->joints[j].is_magnet && an->joints[j].u_launch > worst) {
                worst = an->joints[j].u_launch;
                wn = an->joints[j].name;
            }
        if (worst > 0) fprintf(f, "  The most loaded joint at launch is *%s* at %.0f%% of its strength.\n", wn, worst * 100);
        fprintf(f, "* **High-start**: rubber pull about 4-5 x the glider weight (%.1f N); the line drops off the open hook at the top.\n",
                4.5 * an->mass_g * 1e-3 * G0);
    }
    fprintf(f, "\n## 7. Flight log\n\n| Date | Launch | Wind | Changes made | Time aloft | Distance | Notes |\n|---|---|---|---|---|---|---|\n");
    for (int i = 0; i < 6; i++) fprintf(f, "| | | | | | | |\n");
    fclose(f);
    free(as);
    free(an);
    return 1;
}

/* ------------------------------------------------------------ STL */
int export_stl_part(const Design *d, int dpart, int side, const char *path) {
    Assembly *as = calloc(1, sizeof(Assembly));
    if (!as) return 0;
    assembly_build(as, d, NULL);
    Mesh m;
    mesh_init(&m);
    mesh_build(&m, d, as);
    int parts[2], np = assembly_parts_of(as, dpart, parts);
    int ntri = 0;
    for (int q = 0; q < np; q++)
        if (side == 0 || as->parts[parts[q]].side == side) ntri += m.count[parts[q]];
    FILE *f = fopen(path, "wb");
    if (!f) {
        mesh_free(&m);
        free(as);
        return 0;
    }
    char hdr[80];
    memset(hdr, 0, sizeof hdr);
    snprintf(hdr, sizeof hdr, "GliderLab %s (mm)", d->parts[dpart].name);
    fwrite(hdr, 1, 80, f);
    uint32_t n = (uint32_t)ntri;
    fwrite(&n, 4, 1, f);
    for (int q = 0; q < np; q++) {
        int k = parts[q];
        if (side != 0 && as->parts[k].side != side) continue;
        for (int i = m.first[k]; i < m.first[k] + m.count[k]; i++) {
            const MTri *t = &m.tri[i];
            float rec[12];
            V3 nn = design_to_body_dir(v3(t->n.x, t->n.y, t->n.z)); /* body->design is the same flip */
            rec[0] = (float)nn.x;
            rec[1] = (float)nn.y;
            rec[2] = (float)nn.z;
            for (int v = 0; v < 3; v++) {
                V3 pd = body_to_design_pt(v3(t->p[v].x, t->p[v].y, t->p[v].z));
                rec[3 + v * 3] = (float)pd.x;
                rec[4 + v * 3] = (float)pd.y;
                rec[5 + v * 3] = (float)pd.z;
            }
            fwrite(rec, 4, 12, f);
            uint16_t attr = 0;
            fwrite(&attr, 2, 1, f);
        }
    }
    fclose(f);
    mesh_free(&m);
    free(as);
    return 1;
}

int export_plans(const Design *d, const char *outdir, const EnvSpec *env) {
    mkdir(outdir, 0755);
    char slug[96], path[1024];
    export_slug(d->name, slug, sizeof slug);
    int n = 0;
    snprintf(path, sizeof path, "%s/%s_templates.svg", outdir, slug);
    n += export_svg_templates(d, path);
    snprintf(path, sizeof path, "%s/%s_build_sheet.md", outdir, slug);
    n += export_build_sheet(d, path, env);
    snprintf(path, sizeof path, "%s/%s.glider", outdir, slug);
    n += design_save(d, path);
    for (int i = 0; i < d->nparts; i++) {
        const Part *p = &d->parts[i];
        int printed = (p->kind == PK_SURFACE && p->s.st == ST_PRINTED) || (p->kind == PK_BODY && p->b.st == BS_PRINTED);
        if (!printed) continue;
        char ps[64];
        export_slug(p->name, ps, sizeof ps);
        if (p->kind == PK_SURFACE && p->s.mirror) {
            snprintf(path, sizeof path, "%s/%s_%s_right.stl", outdir, slug, ps);
            n += export_stl_part(d, i, +1, path);
            snprintf(path, sizeof path, "%s/%s_%s_left.stl", outdir, slug, ps);
            n += export_stl_part(d, i, -1, path);
        } else {
            snprintf(path, sizeof path, "%s/%s_%s.stl", outdir, slug, ps);
            n += export_stl_part(d, i, 0, path);
        }
    }
    return n;
}
