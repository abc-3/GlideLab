/*
 * magnet.c - see magnet.h
 */
#include "magnet.h"
#include "../core/gmath.h"
#include <string.h>

#define MU0 (4e-7 * M_PI)

/* Gauss-Legendre 32-point nodes/weights on [-1,1], generated at init. */
#define NGL 32
static double gl_x[NGL], gl_w[NGL];
static int gl_ready;

static void gl_init(void) {
    if (gl_ready) return;
    /* Newton iteration on Legendre polynomials */
    for (int i = 0; i < NGL; i++) {
        double x = cos(M_PI * (i + 0.75) / (NGL + 0.5));
        for (int it = 0; it < 100; it++) {
            double p0 = 1, p1 = x;
            for (int k = 2; k <= NGL; k++) {
                double p2 = ((2 * k - 1) * x * p1 - (k - 1) * p0) / k;
                p0 = p1;
                p1 = p2;
            }
            double dp = NGL * (x * p1 - p0) / (x * x - 1);
            double dx = p1 / dp;
            x -= dx;
            if (fabs(dx) < 1e-15) break;
        }
        double p0 = 1, p1 = x;
        for (int k = 2; k <= NGL; k++) {
            double p2 = ((2 * k - 1) * x * p1 - (k - 1) * p0) / k;
            p0 = p1;
            p1 = p2;
        }
        double dp = NGL * (x * p1 - p0) / (x * x - 1);
        gl_x[i] = x;
        gl_w[i] = 2 / ((1 - x * x) * dp * dp);
    }
    gl_ready = 1;
}

/* complete elliptic integral of the second kind E(m), m = k^2, via AGM */
static double ellip_e(double m) {
    if (m >= 1) return 1.0;
    double a = 1, b = sqrt(1 - m), s = 0.5 * m, p = 0.5;
    for (int i = 0; i < 40; i++) {
        double c = 0.5 * (a - b);
        double an = 0.5 * (a + b);
        b = sqrt(a * b);
        a = an;
        p *= 2;
        s += p * c * c;
        if (fabs(c) < 1e-16) break;
    }
    double K = M_PI / (2 * a);
    return K * (1 - s);
}

/* Interaction integral of two coaxial unit-charge discs (radii R1,R2) at axial distance d:
 *   I(d) = int int d / |r|^3 dA1 dA2  */
static double disc_integral(double d, double R1, double R2) {
    gl_init();
    double tot = 0;
    for (int i = 0; i < NGL; i++) {
        double s = 0.5 * (gl_x[i] + 1), ws = 0.5 * gl_w[i];
        double r1 = R1 * (1 - (1 - s) * (1 - s));
        double j1 = 2 * R1 * (1 - s);
        double t0 = atan(-r1 / d), t1 = atan((R2 - r1) / d);
        double inner = 0;
        for (int k = 0; k < NGL; k++) {
            double th = t0 + 0.5 * (gl_x[k] + 1) * (t1 - t0);
            double w = 0.5 * gl_w[k] * (t1 - t0);
            double ct = cos(th);
            double r2 = r1 + d * tan(th);
            double dr = d / (ct * ct);
            double A = d * d + r1 * r1 + r2 * r2, B = 2 * r1 * r2;
            double K = d * 4 * ellip_e(2 * B / (A + B)) / ((A - B) * sqrt(A + B));
            inner += w * dr * 2 * M_PI * r1 * r2 * K;
        }
        tot += ws * j1 * inner;
    }
    return tot;
}

static double mm_force(double Br, double R, double h, double g) {
    double pre = Br * Br / MU0 / (4 * M_PI);
    return pre * (disc_integral(g, R, R) - 2 * disc_integral(g + h, R, R) + disc_integral(g + 2 * h, R, R));
}

static double steel_factor(const MagnetSpec *m) {
    /* thin steel saturates; ~1 when steel thickness ~ magnet radius */
    return 1 - exp(-m->steel_t / (0.12 * m->dia));
}

double magnet_force_exact(const MagnetSpec *m, double gap) {
    double g = gap < MAGNET_MIN_GAP ? MAGNET_MIN_GAP : gap;
    double R = 0.5 * m->dia;
    if (m->steel) return mm_force(m->Br, R, m->thick, 2 * g) * steel_factor(m);
    return mm_force(m->Br, R, m->thick, g);
}

double magnet_force_dipole(const MagnetSpec *m, double gap) {
    double R = 0.5 * m->dia;
    double mom = m->Br / MU0 * M_PI * R * R * m->thick;
    double z = gap + m->thick;
    return 3 * MU0 * mom * mom / (2 * M_PI * pow(z, 4));
}

double magnet_mass(const MagnetSpec *m) { return 7500.0 * M_PI * 0.25 * m->dia * m->dia * m->thick; }

/* ---- cache ---- */
#define NTAB 56
#define NCACHE 12
typedef struct {
    MagnetSpec spec;
    double f[NTAB];
    int used;
    unsigned stamp;
} MagTable;
static MagTable g_cache[NCACHE];
static unsigned g_stamp;
static const double TAB_G0 = MAGNET_MIN_GAP, TAB_G1 = 60e-3;

static double tab_gap(int i) { return TAB_G0 * pow(TAB_G1 / TAB_G0, (double)i / (NTAB - 1)); }

static int spec_eq(const MagnetSpec *a, const MagnetSpec *b) {
    return a->Br == b->Br && a->dia == b->dia && a->thick == b->thick && a->steel == b->steel &&
           (!a->steel || a->steel_t == b->steel_t);
}

double magnet_force(const MagnetSpec *m, double gap) {
    if (m->dia <= 0 || m->thick <= 0 || m->Br <= 0) return 0;
    MagTable *t = NULL;
    for (int i = 0; i < NCACHE; i++)
        if (g_cache[i].used && spec_eq(&g_cache[i].spec, m)) {
            t = &g_cache[i];
            break;
        }
    if (!t) {
        int victim = 0;
        for (int i = 0; i < NCACHE; i++) {
            if (!g_cache[i].used) {
                victim = i;
                break;
            }
            if (g_cache[i].stamp < g_cache[victim].stamp) victim = i;
        }
        t = &g_cache[victim];
        t->spec = *m;
        t->used = 1;
        for (int i = 0; i < NTAB; i++) t->f[i] = magnet_force_exact(m, tab_gap(i));
    }
    t->stamp = ++g_stamp;
    double g = gap < TAB_G0 ? TAB_G0 : gap;
    if (g >= TAB_G1) {
        /* dipole tail matched to the last table value */
        double ratio = t->f[NTAB - 1] / fmax(magnet_force_dipole(m, TAB_G1), 1e-30);
        return magnet_force_dipole(m, g) * ratio;
    }
    double u = log(g / TAB_G0) / log(TAB_G1 / TAB_G0) * (NTAB - 1);
    int i = (int)u;
    if (i >= NTAB - 1) i = NTAB - 2;
    double fr = u - i;
    /* interpolate in log space (force is smooth in log-log) */
    double a = log(fmax(t->f[i], 1e-30)), b = log(fmax(t->f[i + 1], 1e-30));
    return exp(a + (b - a) * fr);
}
