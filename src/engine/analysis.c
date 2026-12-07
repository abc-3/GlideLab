/*
 * analysis.c - trim, neutral point, polar, dynamic modes, structure, release.
 */
#include "analysis.h"
#include "assembly.h"
#include "geometry.h"
#include "materials.h"
#include "../core/linalg.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>

typedef struct {
    Assembly *as;
    World *w;
    double m, S, c, b, rho;
    V3 FpA[MAX_SP];
} Probe;

static int probe_open(Probe *p, const Design *d, const char *group, const EnvSpec *env) {
    memset(p, 0, sizeof *p);
    p->as = calloc(1, sizeof(Assembly));
    p->w = calloc(1, sizeof(World));
    if (!p->as || !p->w) return 0;
    assembly_build(p->as, d, group);
    if (p->as->nparts == 0) return 0;
    world_init_probe(p->w, p->as, env);
    p->m = p->w->bodies[0].mass;
    p->S = fmax(p->as->Sref, 1e-4);
    p->c = fmax(p->as->cref, 1e-3);
    p->b = fmax(p->as->bref, 1e-3);
    p->rho = p->w->rho;
    return 1;
}

static void probe_close(Probe *p) {
    free(p->as);
    free(p->w);
    p->as = NULL;
    p->w = NULL;
}

static void coeffs(Probe *p, double a, double V, double *CL, double *CD, double *Cm) {
    V3 F, M;
    V3 vb = v3(V * cos(a), 0, -V * sin(a));
    world_probe_eval(p->w, vb, v3(0, 0, 0), quat_identity(), 0, &F, &M, p->FpA);
    double q = 0.5 * p->rho * V * V;
    V3 vh = v3(cos(a), 0, -sin(a)), lh = v3(sin(a), 0, cos(a));
    double D = -v3_dot(F, vh), L = v3_dot(F, lh);
    if (CL) *CL = L / (q * p->S);
    if (CD) *CD = D / (q * p->S);
    if (Cm) *Cm = -M.y / (q * p->S * p->c);
}

static void addv(Analysis *an, const char *fmt, ...) {
    if (an->nadvice >= AN_ADVICE) return;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(an->advice[an->nadvice++], 160, fmt, ap);
    va_end(ap);
}

static void addcheck(Analysis *an, int ok, const char *fmt, ...) {
    if (an->nchecks >= AN_CHECKS) return;
    va_list ap;
    va_start(ap, fmt);
    an->check_ok[an->nchecks] = ok;
    vsnprintf(an->checks[an->nchecks++], 160, fmt, ap);
    va_end(ap);
}

/* find trimmed alpha at speed V; returns 1 on success */
static int trim_at(Probe *p, double V, double *alpha, int *why) {
    double prev_a = -8 * DEG2RAD, prev_cm, cl;
    coeffs(p, prev_a, V, &cl, NULL, &prev_cm);
    int allneg = prev_cm < 0, allpos = prev_cm > 0, unstable = 0;
    for (double a = -7.5 * DEG2RAD; a <= 24 * DEG2RAD + 1e-9; a += 0.5 * DEG2RAD) {
        double cm;
        coeffs(p, a, V, &cl, NULL, &cm);
        if (cm < 0) allpos = 0;
        if (cm > 0) allneg = 0;
        if (prev_cm > 0 && cm <= 0 && cl > 0.02) {
            double lo = prev_a, hi = a;
            for (int it = 0; it < 28; it++) {
                double mid = 0.5 * (lo + hi), cmm;
                coeffs(p, mid, V, NULL, NULL, &cmm);
                if (cmm > 0) lo = mid;
                else hi = mid;
            }
            *alpha = 0.5 * (lo + hi);
            return 1;
        }
        if (prev_cm < 0 && cm >= 0) unstable = 1;
        prev_a = a;
        prev_cm = cm;
    }
    *why = allneg ? 1 : (allpos ? 2 : (unstable ? 3 : 4));
    return 0;
}

/* static margin (% MAC) = -dCm/dCL fitted over the attached-flow range near alpha */
static double np_margin(Probe *p, double alpha, double V, double *cm_alpha) {
    /* classical (linear-range) neutral point: fixed window well below the stall */
    (void)alpha;
    double lo = 0 * DEG2RAD, hi = 4 * DEG2RAD;
    double sx = 0, sy = 0, sxx = 0, sxy = 0, sa = 0, saa = 0, sam = 0;
    const int N = 7;
    for (int i = 0; i < N; i++) {
        double a = lo + (hi - lo) * i / (N - 1), CL, Cm;
        coeffs(p, a, V, &CL, NULL, &Cm);
        sx += CL;
        sy += Cm;
        sxx += CL * CL;
        sxy += CL * Cm;
        sa += a;
        saa += a * a;
        sam += a * Cm;
    }
    double den = N * sxx - sx * sx;
    double slope = fabs(den) > 1e-12 ? (N * sxy - sx * sy) / den : 0;
    double dena = N * saa - sa * sa;
    if (cm_alpha) *cm_alpha = fabs(dena) > 1e-12 ? (N * sam - sa * sy) / dena : 0;
    return -slope * 100;
}

static int solve_trim(Probe *p, double *alpha, double *V, double *gamma, int *why) {
    double W = p->m * G0;
    double v = sqrt(2 * W / (p->rho * p->S * 0.5));
    double a = 0;
    for (int it = 0; it < 5; it++) {
        if (!trim_at(p, v, &a, why)) return 0;
        double CL, CD;
        coeffs(p, a, v, &CL, &CD, NULL);
        if (CL <= 0.01) {
            *why = 1;
            return 0;
        }
        double g = atan2(CD, CL);
        double vn = sqrt(2 * W * cos(g) / (p->rho * p->S * CL));
        *gamma = g;
        if (fabs(vn - v) < 0.002 * v) {
            v = vn;
            break;
        }
        v = vn;
    }
    *alpha = a;
    *V = v;
    return 1;
}

int analyze_trim(const Design *d, const char *group, const EnvSpec *env, double *V, double *alpha, double *gamma) {
    Probe p;
    int ok = 0, why = 0;
    if (probe_open(&p, d, group, env)) ok = solve_trim(&p, alpha, V, gamma, &why);
    probe_close(&p);
    return ok;
}

/* rigid-body dynamics f(x) for linearisation; x = [v(3), w(3), rotvec(3)] perturbations */
static void dyn(Probe *p, const double *x0v, Quat q0, const double *dx, double *out) {
    SimBody *b = &p->w->bodies[0];
    V3 v = v3(x0v[0] + dx[0], x0v[1] + dx[1], x0v[2] + dx[2]);
    V3 om = v3(dx[3], dx[4], dx[5]);
    V3 rv = v3(dx[6], dx[7], dx[8]);
    double ang = v3_len(rv);
    Quat q = ang > 1e-12 ? quat_mul(q0, quat_axis_angle(rv, ang)) : q0;
    V3 F, M;
    world_probe_eval(p->w, v, om, q, 1, &F, &M, p->FpA);
    V3 vd = v3_sub(v3_scale(F, 1.0 / p->m), v3_cross(om, v));
    V3 wd = m3_mulv(b->Iinv, v3_sub(M, v3_cross(om, m3_mulv(b->I, om))));
    out[0] = vd.x;
    out[1] = vd.y;
    out[2] = vd.z;
    out[3] = wd.x;
    out[4] = wd.y;
    out[5] = wd.z;
    out[6] = om.x;
    out[7] = om.y;
    out[8] = om.z;
}

static void add_mode(Analysis *an, const char *name, double re, double im) {
    if (an->nmodes >= AN_MODES) return;
    DynMode *m = &an->modes[an->nmodes++];
    snprintf(m->name, sizeof m->name, "%s", name);
    m->re = re;
    m->im = im;
    m->wn = hypot(re, im);
    m->zeta = m->wn > 0 ? -re / m->wn : 1;
    m->period = im > 1e-9 ? 2 * M_PI / im : 0;
    m->tau = (im <= 1e-9 && re < 0) ? -1 / re : 0;
    m->t_double = re > 1e-9 ? log(2) / re : 0;
    m->unstable = re > 1e-6;
}

static void modes(Probe *p, Analysis *an, double alpha, double V, double theta) {
    double A[9][9];
    double x0[3] = {V * cos(alpha), 0, -V * sin(alpha)};
    Quat q0 = quat_from_euler(0, theta, 0);
    double h[9] = {0.02 * V, 0.02 * V, 0.02 * V, 0.05, 0.05, 0.05, 0.004, 0.004, 0.004};
    for (int i = 0; i < 9; i++) {
        double dp[9] = {0}, dm[9] = {0}, fp[9], fm[9];
        dp[i] = h[i];
        dm[i] = -h[i];
        dyn(p, x0, q0, dp, fp);
        dyn(p, x0, q0, dm, fm);
        for (int r = 0; r < 9; r++) A[r][i] = (fp[r] - fm[r]) / (2 * h[i]);
    }
    int lon[4] = {0, 2, 4, 7}, lat[5] = {1, 3, 5, 6, 8};
    double Lm[16], Tm[25], wr[5], wi[5];
    for (int r = 0; r < 4; r++)
        for (int c = 0; c < 4; c++) Lm[r * 4 + c] = A[lon[r]][lon[c]];
    for (int r = 0; r < 5; r++)
        for (int c = 0; c < 5; c++) Tm[r * 5 + c] = A[lat[r]][lat[c]];
    an->modes_ok = 1;
    an->nmodes = 0;
    if (!eig_real(Lm, 4, an->lon_re, an->lon_im)) an->modes_ok = 0;
    if (!eig_real(Tm, 5, wr, wi)) an->modes_ok = 0;
    if (!an->modes_ok) return;
    /* drop the neutral heading mode (smallest magnitude real root) */
    int drop = 0;
    double best = 1e30;
    for (int i = 0; i < 5; i++) {
        double mag = hypot(wr[i], wi[i]);
        if (fabs(wi[i]) < 1e-9 && mag < best) {
            best = mag;
            drop = i;
        }
    }
    int k = 0;
    for (int i = 0; i < 5; i++)
        if (i != drop) {
            an->lat_re[k] = wr[i];
            an->lat_im[k] = wi[i];
            k++;
        }

    /* ---- longitudinal: classify by eigenvector (speed vs angle-of-attack participation) ---- */
    an->ph_oscillatory = an->sp_oscillatory = 0;
    an->ph_period = 0;
    an->ph_zeta = 1;
    an->sp_wn = 0;
    an->sp_zeta = 1;
    for (int i = 0; i < 4; i++) {
        double re = an->lon_re[i], im = an->lon_im[i];
        if (im < -1e-9) continue; /* take one of each pair */
        double vr[4], vi[4];
        if (!eigvec_complex(Lm, 4, re, im, vr, vi)) continue;
        double u = hypot(vr[0], vi[0]) / V, w = hypot(vr[1], vi[1]) / V;
        int osc = im > 1e-9;
        if (u > w) {
            add_mode(an, osc ? "Phugoid" : "Speed (phugoid, non-oscillatory)", re, im);
            if (osc || an->ph_period == 0) {
                an->ph_oscillatory = osc;
                an->ph_period = osc ? 2 * M_PI / im : 0;
                an->ph_zeta = -re / hypot(re, im);
            }
        } else {
            add_mode(an, osc ? "Short period" : "Pitch subsidence", re, im);
            if (osc) {
                an->sp_oscillatory = 1;
                an->sp_wn = hypot(re, im);
                an->sp_zeta = -re / an->sp_wn;
            } else if (!an->sp_oscillatory) {
                /* overdamped: report the slowest pitch root as natural frequency scale */
                double wn = fabs(re);
                if (an->sp_wn == 0 || wn < an->sp_wn) an->sp_wn = wn;
                an->sp_zeta = 1;
            }
        }
    }
    /* ---- lateral ---- */
    an->dr_oscillatory = 0;
    an->dr_period = 0;
    an->dr_zeta = 1;
    an->roll_tau = 0;
    an->spiral_lambda = 0;
    int reals[4], nreal = 0;
    for (int i = 0; i < 4; i++) {
        double re = an->lat_re[i], im = an->lat_im[i];
        if (im < -1e-9) continue;
        if (im <= 1e-9) {
            reals[nreal++] = i;
            continue;
        }
        double vr[5], vi[5];
        double beta = 0, phi = 1;
        if (eigvec_complex(Tm, 5, re, im, vr, vi)) {
            beta = hypot(vr[0], vi[0]) / V;
            phi = hypot(vr[3], vi[3]);
        }
        if (beta > 0.35 * phi) {
            add_mode(an, "Dutch roll", re, im);
            an->dr_oscillatory = 1;
            an->dr_period = 2 * M_PI / im;
            an->dr_zeta = -re / hypot(re, im);
        } else {
            add_mode(an, "Roll-spiral oscillation", re, im);
        }
    }
    /* real roots: most negative = roll subsidence, smallest magnitude = spiral, others = yaw damping.
     * If roll and spiral have coalesced into a roll-spiral oscillation there is no separate spiral. */
    int coupled = 0;
    for (int m = 0; m < an->nmodes; m++)
        if (!strcmp(an->modes[m].name, "Roll-spiral oscillation")) coupled = 1;
    int iroll = -1, ispi = -1;
    for (int q = 0; q < nreal; q++) {
        int i = reals[q];
        if (iroll < 0 || an->lat_re[i] < an->lat_re[iroll]) iroll = i;
    }
    for (int q = 0; q < nreal; q++) {
        int i = reals[q];
        if (i == iroll && nreal > 1) continue;
        if (ispi < 0 || fabs(an->lat_re[i]) < fabs(an->lat_re[ispi])) ispi = i;
    }
    for (int q = 0; q < nreal; q++) {
        int i = reals[q];
        const char *nm = (i == iroll && an->lat_re[i] < 0) ? "Roll subsidence"
                                                            : ((i == ispi && !coupled) ? "Spiral" : "Yaw subsidence");
        add_mode(an, nm, an->lat_re[i], 0);
        if (i == iroll && an->lat_re[i] < 0) an->roll_tau = -1 / an->lat_re[i];
        if (i == ispi && !coupled) an->spiral_lambda = an->lat_re[i];
    }
}

/* joint utilisation for current probe forces */
static void probe_joint_util(Probe *p, V3 a_b, V3 al_b) {
    int brk[MAX_SJ], nb = 0;
    for (int j = 0; j < p->as->njoints; j++) p->w->jutil[j] = 0;
    world_joint_loads(p->w, &p->w->bodies[0], 0, p->FpA, a_b, al_b, brk, &nb);
}

static void glide_forces(Probe *p, double alpha, double V, double theta, V3 *a_b, V3 *al_b) {
    V3 F, M;
    Quat q = quat_from_euler(0, theta, 0);
    world_probe_eval(p->w, v3(V * cos(alpha), 0, -V * sin(alpha)), v3(0, 0, 0), q, 1, &F, &M, p->FpA);
    *a_b = v3_scale(F, 1.0 / p->m);
    *al_b = m3_mulv(p->w->bodies[0].Iinv, M);
}

static double section_EI(const SurfaceDef *s, double c, double *E_out) {
    const Material *m = mat_by_id(s->mat);
    double t = surf_section_thickness(s, c * 1e3) * 1e-3;
    double E = m->E, I;
    switch (s->st) {
    case ST_SHEET: I = c * t * t * t / 12; break;
    case ST_FOLDED_PAPER: I = 4 * c * t * t * t / 12; break;
    case ST_SOLID: I = 0.037 * c * t * t * t; break;
    case ST_PRINTED: {
        double wl = s->wall * 1e-3;
        I = 2 * wl * c * sq(0.5 * t) * 0.6;
        E = m->E_cross;
        break;
    }
    case ST_BUILT_UP: {
        const Material *sp = mat_by_id(s->spar_mat);
        E = sp->E;
        I = s->spar_w * 1e-3 * pow(s->spar_h * 1e-3, 3) / 12;
        break;
    }
    default: I = c * t * t * t / 12; break;
    }
    if (E_out) *E_out = E;
    return E * I;
}

static void flex_report(Probe *p, const Design *d, Analysis *an) {
    const Assembly *as = p->as;
    an->nflex = 0;
    for (int k = 0; k < as->nparts && an->nflex < 8; k++) {
        const SimPart *sp = &as->parts[k];
        if (sp->kind != PK_SURFACE || sp->side < 0) continue;
        const Part *pd = &d->parts[sp->dpart];
        if (!pd->s.mirror || pd->s.role == ROLE_TRIGGER) continue;
        /* strips of this half ordered root -> tip (generation order) */
        int n = sp->nstrip;
        if (n < 2) continue;
        double y[64], L[64], EI[64];
        double acc = 0;
        for (int i = 0; i < n && i < 64; i++) {
            const Strip *st = &as->strips[sp->strip0 + i];
            acc += st->width;
            y[i] = acc - 0.5 * st->width;
            L[i] = p->w->slift[sp->strip0 + i] - G0 * sp->mass / n; /* lift minus own weight relief */
            EI[i] = section_EI(&pd->s, st->chord, NULL);
        }
        if (n > 64) n = 64;
        double Mb[64];
        for (int i = 0; i < n; i++) {
            double m = 0;
            for (int j = i; j < n; j++) m += L[j] * (y[j] - y[i] + (j == i ? 0.25 * as->strips[sp->strip0 + j].width : 0));
            Mb[i] = m;
        }
        double slope = 0, defl = 0, prev_k = Mb[0] / fmax(EI[0], 1e-12), prev_y = 0;
        for (int i = 0; i < n; i++) {
            double kk = Mb[i] / fmax(EI[i], 1e-12);
            double dy = y[i] - prev_y;
            double ns = slope + 0.5 * (kk + prev_k) * dy;
            defl += 0.5 * (slope + ns) * dy;
            slope = ns;
            prev_k = kk;
            prev_y = y[i];
        }
        double tipdy = acc - prev_y;
        defl += slope * tipdy;
        FlexReport *fr = &an->flex[an->nflex++];
        snprintf(fr->name, sizeof fr->name, "%s", pd->name);
        fr->tip_defl_mm = defl * 1e3;
        fr->semispan_mm = acc * 1e3;
        fr->pct = 100 * defl / fmax(acc, 1e-6);
    }
}

static double band_energy(const RubberBand *rb, int strands, double stretch, double *Fpeak) {
    double L0 = rb->loop_length;
    double k = 2.0 * strands * rb->width * rb->thickness * rb->E / 3.0;
    double E = 0, L1 = L0 + stretch;
    const int N = 200;
    for (int i = 0; i < N; i++) {
        double La = L0 + (L1 - L0) * (i + 0.5) / N;
        double lam = La / L0;
        E += k * (lam - 1 / (lam * lam)) * (L1 - L0) / N;
    }
    double lam = L1 / L0;
    *Fpeak = k * (lam - 1 / (lam * lam));
    return E * rb->efficiency;
}

static void launch_loads(Probe *p, const Design *d, const LaunchSpec *ls, Analysis *an) {
    const Assembly *as = p->as;
    for (int k = 0; k < as->nparts; k++) {
        p->w->Fp[k] = v3(0, 0, 0);
        p->w->Mp[k] = v3(0, 0, 0);
        p->FpA[k] = v3(0, 0, 0);
    }
    double F = 0;
    an->launch_accel_g = 0;
    an->launch_speed = 0;
    if (!ls) return;
    if (ls->kind == LAUNCH_CATAPULT) {
        const RubberBand *rb = band_by_id(ls->band);
        double E = band_energy(rb, ls->strands < 1 ? 1 : ls->strands, ls->stretch, &F);
        an->launch_speed = sqrt(fmax(0, 2 * E / p->m));
    } else if (ls->kind == LAUNCH_HIGHSTART) {
        F = ls->hs_pull;
    } else if (ls->kind == LAUNCH_HAND) {
        F = 6 * G0 * p->m; /* a firm throw: ~6 g through the fingers at the fuselage */
        an->launch_speed = ls->speed;
    } else {
        return;
    }
    an->launch_accel_g = F / (p->m * G0);
    int hp = as->hook_part >= 0 ? as->hook_part : p->w->bodies[0].root;
    V3 hook = as->hook_part >= 0 ? as->hook : as->parts[hp].cg;
    V3 Fv = v3(F, 0, 0);
    p->w->Fp[hp] = Fv;
    p->w->Mp[hp] = v3_cross(v3_sub(hook, as->parts[hp].cg), Fv);
    V3 a_b = v3_scale(Fv, 1.0 / p->m);
    V3 al_b = m3_mulv(p->w->bodies[0].Iinv, v3_cross(v3_sub(hook, p->w->bodies[0].cg_asm), Fv));
    probe_joint_util(p, a_b, al_b);
    (void)d;
}

static void release_report(Probe *p, const Design *d, Analysis *an, double alpha_trim, double V_trim, double theta) {
    const Assembly *as = p->as;
    an->nrel = 0;
    for (int j = 0; j < as->njoints && an->nrel < 4; j++) {
        const SimJoint *sj = &as->joints[j];
        if (!sj->is_magnet) continue;
        ReleaseReport *r = &an->rel[an->nrel++];
        memset(r, 0, sizeof *r);
        r->present = 1;
        snprintf(r->name, sizeof r->name, "%s", sj->name);
        r->pull_N = sj->pull;
        r->pull_pair_N = sj->pull / sj->pairs;
        r->gap_mm = sj->gap0 * 1e3;
        double gaps[6] = {0.0, 0.5, 1.0, 2.0, 5.0, 10.0};
        for (int g = 0; g < 6; g++) {
            r->gaps_mm[g] = gaps[g];
            r->gaps_N[g] = magnet_force(&sj->mspec, gaps[g] * 1e-3);
        }
        r->rel = sj->rel;
        r->timer_s = sj->timer_s;
        r->preload_Nmm = sj->preload * 1e3;
        r->trig_arm_mm = sj->trig_arm * 1e3;
        /* glide */
        V3 a_b, al_b;
        glide_forces(p, alpha_trim, V_trim, theta, &a_b, &al_b);
        probe_joint_util(p, a_b, al_b);
        r->tension_glide_N = p->w->jT[j];
        r->hold_margin = r->tension_glide_N > 1e-6 ? sj->pull / r->tension_glide_N : 99;
        /* trigger geometry */
        double area = 0;
        for (int t = 0; t < 2; t++)
            if (sj->trig_sp[t] >= 0) area += as->parts[sj->trig_sp[t]].area;
        r->trig_area_cm2 = area * 1e4;
        /* trigger lift coefficient measured in the trimmed glide (the glide_forces call above left the
         * per-part aerodynamic forces of the trim state in p->FpA) */
        if (area > 0) {
            V3 Ft = v3(0, 0, 0);
            for (int t = 0; t < 2; t++)
                if (sj->trig_sp[t] >= 0) Ft = v3_add(Ft, p->FpA[sj->trig_sp[t]]);
            double q = 0.5 * p->rho * V_trim * V_trim;
            r->trig_cl = fabs(v3_dot(Ft, sj->n)) / (q * area);
        }
        /* speed sweep at 1 g */
        double W = p->m * G0;
        r->nsweep = 0;
        for (int i = 0; i < AN_SWEEP; i++) {
            double V = V_trim * (0.8 + 3.2 * i / (AN_SWEEP - 1));
            double CLreq = W / (0.5 * p->rho * V * V * p->S);
            /* secant iteration on CL(alpha) = CLreq (CL is nearly linear below the stall) */
            double a0 = 0, a1 = 6 * DEG2RAD, c0, c1;
            coeffs(p, a0, V, &c0, NULL, NULL);
            coeffs(p, a1, V, &c1, NULL, NULL);
            int okc = 0;
            for (int it = 0; it < 8; it++) {
                if (fabs(c1 - c0) < 1e-9) break;
                double a2 = a1 + (CLreq - c1) * (a1 - a0) / (c1 - c0);
                a2 = clampd(a2, -10 * DEG2RAD, 16 * DEG2RAD);
                a0 = a1;
                c0 = c1;
                a1 = a2;
                coeffs(p, a1, V, &c1, NULL, NULL);
                if (fabs(c1 - CLreq) < 1e-4 * fmax(CLreq, 0.05)) {
                    okc = 1;
                    break;
                }
            }
            if (!okc && fabs(c1 - CLreq) > 0.02 * fmax(CLreq, 0.05)) continue;
            double lo = a1, hi = a1;
            double a = 0.5 * (lo + hi);
            glide_forces(p, a, V, a, &a_b, &al_b);
            al_b = v3(0, 0, 0); /* assume pitch is held balanced */
            a_b.x = 0;          /* and speed is held (steady) */
            /* trigger force along the joint normal */
            V3 Ft = v3(0, 0, 0);
            for (int t = 0; t < 2; t++)
                if (sj->trig_sp[t] >= 0) Ft = v3_add(Ft, p->FpA[sj->trig_sp[t]]);
            double lift = fabs(v3_dot(Ft, sj->n));
            double push = 0;
            if (sj->rel == REL_AERO_TRIGGER || sj->rel == REL_TIMER_TRIGGER) {
                double mom = lift * sj->trig_arm;
                if (mom > sj->preload) push = sj->kicker ? sj->push_force : (mom - sj->preload) / sj->lever_arm;
            }
            probe_joint_util(p, a_b, al_b);
            double U = p->w->jutil[j];
            if (push > 0) U += push / sj->T_cap;
            int k = r->nsweep++;
            r->sw_v[k] = V;
            r->sw_u[k] = U;
            r->sw_push[k] = push;
            if (push > 0 && r->v_trigger == 0) r->v_trigger = V;
            if (U >= 1 && r->v_release == 0) r->v_release = V;
        }
        /* conversation formula: F = 1/2 rho V^2 A Cl; trip when F*arm = preload */
        if (area > 0 && r->trig_cl > 1e-3 && sj->trig_arm > 0) {
            double vt = sqrt(2 * sj->preload / (p->rho * area * r->trig_cl * sj->trig_arm));
            r->trig_force_at_vt = 0.5 * p->rho * vt * vt * area * r->trig_cl;
            if (r->v_trigger == 0) r->v_trigger = vt;
        }
        r->calib_grams = sj->trig_arm > 0 ? sj->preload / sj->trig_arm / G0 * 1e3 : 0;
        (void)d;
    }
}

int analyze_design(Analysis *an, const Design *d, const char *group, const EnvSpec *env, const LaunchSpec *launch) {
    memset(an, 0, sizeof *an);
    snprintf(an->group, sizeof an->group, "%s", group ? group : "All");
    Probe p;
    if (!probe_open(&p, d, group, env)) {
        snprintf(an->err, sizeof an->err, "Nothing to analyse");
        probe_close(&p);
        return 0;
    }
    const Assembly *as = p.as;
    an->nwarn = as->nwarn;
    memcpy(an->warn, as->warn, sizeof an->warn);
    an->rho = p.rho;
    an->mass_g = p.m * 1e3;
    V3 cgd = body_to_design_pt(p.w->bodies[0].cg_asm);
    an->cg_x_mm = cgd.x;
    an->cg_z_mm = cgd.z;
    an->Sref_dm2 = p.S * 100;
    an->span_mm = p.b * 1e3;
    an->mac_mm = p.c * 1e3;
    an->AR = p.b * p.b / p.S;
    an->wing_loading = an->mass_g / an->Sref_dm2;
    an->mac_le_x_mm = -as->mac_le.x * 1e3;
    an->cg_pct_mac = (an->cg_x_mm - an->mac_le_x_mm) / an->mac_mm * 100;

    /* trim */
    double alpha = 0, V = 0, gamma = 0;
    int why = 0;
    an->trimmed = solve_trim(&p, &alpha, &V, &gamma, &why);
    int is_tailless = 1;
    an->has_hstab = an->has_fin = 0;
    for (int i = 0; i < d->nparts; i++) {
        const Part *pp = &d->parts[i];
        if (pp->kind != PK_SURFACE || (group && strcmp(pp->group, group))) continue;
        if (pp->s.role == ROLE_HSTAB || pp->s.role == ROLE_CANARD) {
            is_tailless = 0;
            an->has_hstab = 1;
        }
        if (pp->s.role == ROLE_FIN) an->has_fin = 1;
    }
    an->target_margin = is_tailless ? 8 : 12;
    if (an->trimmed) {
        double CL, CD, Cm;
        coeffs(&p, alpha, V, &CL, &CD, &Cm);
        an->alpha_deg = alpha * RAD2DEG;
        an->V = V;
        an->glide_deg = gamma * RAD2DEG;
        an->CL = CL;
        an->CD = CD;
        an->LD = CL / fmax(CD, 1e-6);
        an->sink = V * sin(gamma);
        an->pitch_deg = (alpha - gamma) * RAD2DEG;
        an->Re_trim = p.rho * V * p.c / air_viscosity(env->temp_c);
        snprintf(an->trim_msg, sizeof an->trim_msg, "Trimmed glide at %.1f m/s, %.1f deg angle of attack", V, an->alpha_deg);
        /* neutral point: least-squares slope dCm/dCL over the linear range around trim */
        an->static_margin = np_margin(&p, alpha, V, &an->cm_alpha);
    } else {
        const char *msg[] = {"", "Cannot trim: nose-down everywhere (too much nose weight or down-elevator)",
                             "Cannot trim: pitches up everywhere (tail heavy, or too much up-elevator)",
                             "Cannot trim: unstable in pitch - centre of gravity is behind the neutral point",
                             "Cannot trim in the normal flight range"};
        snprintf(an->trim_msg, sizeof an->trim_msg, "%s", msg[why < 5 ? why : 4]);
        /* neutral point from a mid-range estimate anyway */
        V = sqrt(2 * p.m * G0 / (p.rho * p.S * 0.5));
        an->static_margin = np_margin(&p, 3 * DEG2RAD, V, &an->cm_alpha);
        an->V = V;
    }
    an->np_x_mm = an->cg_x_mm + an->static_margin * 0.01 * an->mac_mm;
    an->np_pct_mac = (an->np_x_mm - an->mac_le_x_mm) / an->mac_mm * 100;

    /* ballast to reach the target margin */
    {
        double x_target = an->np_x_mm - an->target_margin * 0.01 * an->mac_mm;
        double dx = an->cg_x_mm - x_target; /* >0: CG too far aft */
        double xnose = 1e30;
        for (int i = 0; i < d->nparts; i++) {
            const Part *pp = &d->parts[i];
            if (group && strcmp(pp->group, group)) continue;
            if (pp->kind == PK_BODY && pp->pos[0] < xnose) xnose = pp->pos[0];
        }
        if (xnose > 1e29) xnose = an->mac_le_x_mm - an->mac_mm;
        xnose += 8;
        an->ballast_x_mm = xnose;
        if (fabs(dx) > 0.5) an->ballast_g = an->mass_g * dx / fmax(x_target - xnose, 5);
        else an->ballast_g = 0;
    }

    /* polar */
    {
        double W = p.m * G0;
        an->npolar = 0;
        an->best_LD = 0;
        an->min_sink = 1e9;
        double Vref = an->V > 0 ? an->V : 6;
        for (int i = 0; i < AN_POLAR; i++) {
            double a = (-3 + 19.0 * i / (AN_POLAR - 1)) * DEG2RAD;
            double CL, CD, Cm;
            coeffs(&p, a, Vref, &CL, &CD, &Cm);
            if (CL < 0.05) continue;
            double g = atan2(CD, CL);
            double v = sqrt(2 * W * cos(g) / (p.rho * p.S * CL));
            int k = an->npolar++;
            an->pol_alpha[k] = a * RAD2DEG;
            an->pol_V[k] = v;
            an->pol_sink[k] = v * sin(g);
            an->pol_LD[k] = CL / CD;
            an->pol_CL[k] = CL;
            an->pol_CD[k] = CD;
            an->pol_Cm[k] = Cm;
            if (CL / CD > an->best_LD) {
                an->best_LD = CL / CD;
                an->best_LD_V = v;
            }
            if (v * sin(g) < an->min_sink) {
                an->min_sink = v * sin(g);
                an->min_sink_V = v;
            }
        }
    }

    /* tail volumes & proportions (conversation guidelines) */
    {
        double Sh = 0, lh = 0, Sv = 0, lv = 0, Sw = p.S * 1e6, fus_len = 0, fin_h = 0;
        for (int i = 0; i < d->nparts; i++) {
            const Part *pp = &d->parts[i];
            if (group && strcmp(pp->group, group)) continue;
            if (pp->kind == PK_BODY && pp->b.length > fus_len) fus_len = pp->b.length;
            if (pp->kind != PK_SURFACE) continue;
            double a = surface_area(&pp->s);
            double mac, lx, ly;
            surf_mac(&pp->s, &mac, &lx, &ly);
            V3 qc = surf_local_to_design(pp, v3(lx + 0.25 * mac, ly, 0), +1);
            double arm = qc.x - an->cg_x_mm;
            if (pp->s.role == ROLE_HSTAB) {
                Sh += a;
                lh += a * arm;
            } else if (pp->s.role == ROLE_FIN) {
                Sv += a;
                lv += a * arm;
                fin_h = fmax(fin_h, surface_semispan(&pp->s));
            }
        }
        an->Vh = Sh > 0 ? lh / (Sw * an->mac_mm) : 0;
        an->Vv = Sv > 0 ? lv / (Sw * an->span_mm) : 0;
        an->tail_area_pct = 100 * Sh / fmax(Sw, 1);
        an->fin_height_pct = fus_len > 0 ? 100 * fin_h / fus_len : 0;
        double span_in = an->span_mm / 25.4;
        addcheck(an, span_in >= 6 && span_in <= 40, "Wingspan %.0f mm (%.1f in): hand-launch gliders work best at 12-24 in; "
                 "indoor minis 6-8 in, carriers up to ~40 in", an->span_mm, span_in);
        if (an->has_hstab)
            addcheck(an, an->tail_area_pct >= 17 && an->tail_area_pct <= 30,
                     "Stabiliser area %.0f%% of wing (guideline 20-25%%), tail volume %.2f (0.35-0.6 typical)",
                     an->tail_area_pct, an->Vh);
        else
            addcheck(an, 1, "Tailless delta: pitch trim comes from reflex / up-elevon on the wing trailing edge");
        if (an->has_fin)
            addcheck(an, an->fin_height_pct >= 12 && an->fin_height_pct <= 35,
                     "Fin height %.0f%% of fuselage length (guideline 20-30%%), fin volume %.3f", an->fin_height_pct,
                     an->Vv);
        if (!is_tailless)
            addcheck(an, an->cg_pct_mac >= 15 && an->cg_pct_mac <= 45,
                     "CG at %.0f%% of the wing chord (MAC); classic rule 25-30%%, neutral point at %.0f%%",
                     an->cg_pct_mac, an->np_pct_mac);
        else
            addcheck(an, an->static_margin > 3, "CG at %.0f%% MAC; delta neutral point at %.0f%% MAC", an->cg_pct_mac,
                     an->np_pct_mac);
        addcheck(an, an->wing_loading <= 25, "Wing loading %.1f g/dm^2 (hand-launch gliders: 4-15, carriers up to ~25)",
                 an->wing_loading);
        /* sheet thickness guideline */
        for (int i = 0; i < d->nparts; i++) {
            const Part *pp = &d->parts[i];
            if (group && strcmp(pp->group, group)) continue;
            if (pp->kind == PK_SURFACE && pp->s.role == ROLE_WING && pp->s.st == ST_SHEET) {
                const Material *m = mat_by_id(pp->s.mat);
                if (m->cls == MC_WOOD)
                    addcheck(an, pp->s.sheet_t >= 1.4 && pp->s.sheet_t <= 3.3,
                             "%s: %.1f mm sheet (guideline 1/16-1/8 in = 1.5-3 mm)", pp->name, pp->s.sheet_t);
                break;
            }
        }
    }

    /* dynamic modes */
    if (an->trimmed) modes(&p, an, alpha, V, alpha - gamma);

    /* structure: glide loads */
    an->njoints = as->njoints;
    if (an->trimmed) {
        V3 a_b, al_b;
        glide_forces(&p, alpha, V, alpha - gamma, &a_b, &al_b);
        probe_joint_util(&p, a_b, al_b);
        flex_report(&p, d, an);
    }
    for (int j = 0; j < as->njoints; j++) {
        const SimJoint *sj = &as->joints[j];
        JointReport *jr = &an->joints[j];
        snprintf(jr->name, sizeof jr->name, "%s", sj->name);
        snprintf(jr->weak, sizeof jr->weak, "%s", sj->weak);
        jr->is_magnet = sj->is_magnet;
        jr->centre = sj->djoint < 0;
        jr->u_glide = an->trimmed ? p.w->jutil[j] : 0;
        jr->max_g = jr->u_glide > 1e-4 ? 1.0 / jr->u_glide : 999;
        if (jr->max_g > 999) jr->max_g = 999;
        jr->T_cap = sj->T_cap;
        jr->S_cap = sj->S_cap;
        jr->M_cap = sj->Ml_cap;
    }
    launch_loads(&p, d, launch, an);
    for (int j = 0; j < as->njoints; j++) an->joints[j].u_launch = p.w->jutil[j];

    /* release */
    if (an->trimmed) release_report(&p, d, an, alpha, V, alpha - gamma);

    /* advice */
    if (!an->trimmed) addv(an, "%s.", an->trim_msg);
    if (an->static_margin < 0)
        addv(an, "Unstable in pitch (margin %.0f%%): add %.1f g of nose ballast at x=%.0f mm, or move the wing aft.",
             an->static_margin, fabs(an->ballast_g), an->ballast_x_mm);
    else if (an->static_margin < 4)
        addv(an, "Marginal pitch stability (%.0f%% MAC): ~%.1f g more nose ballast gives a safer %.0f%% margin.",
             an->static_margin, fabs(an->ballast_g), an->target_margin);
    else if (an->static_margin > 35)
        addv(an, "Very stable but nose heavy (margin %.0f%%): it needs extra up-trim, which costs glide. "
                 "Removing ~%.1f g of nose ballast would give a %.0f%% margin.",
             an->static_margin, fabs(an->ballast_g), an->target_margin);
    if (an->trimmed && an->modes_ok) {
        if (an->spiral_lambda > 0.02)
            addv(an, "Spiral divergence: bank doubles every %.1f s. Add dihedral or reduce fin area.",
                 log(2) / an->spiral_lambda);
        if (an->dr_oscillatory && an->dr_zeta < 0.05)
            addv(an, "Dutch roll is lightly damped (zeta %.2f): enlarge the fin or reduce dihedral.", an->dr_zeta);
        for (int m = 0; m < an->nmodes; m++)
            if (an->modes[m].unstable && an->modes[m].im > 1e-9)
                addv(an, "%s is unstable (grows x2 every %.1f s).", an->modes[m].name, an->modes[m].t_double);
        if (an->ph_oscillatory && an->ph_zeta < 0)
            addv(an, "Phugoid diverges: the glide will porpoise and stall; move CG forward a little.");
        if (an->alpha_deg > 9)
            addv(an, "Flies slow and close to the stall (%.1f deg AoA): reduce up-trim or add a little nose weight.",
                 an->alpha_deg);
        if (an->alpha_deg < 1 && an->CL < 0.25)
            addv(an, "Flies fast and steep (CL %.2f): add up-trim (stab incidence / up elevator) for a flatter glide.",
                 an->CL);
    }
    for (int j = 0; j < as->njoints; j++) {
        const JointReport *jr = &an->joints[j];
        if (!jr->is_magnet && jr->u_launch >= 1)
            addv(an, "'%s' will break at launch (%.0f%% of strength) - limited by %s.", jr->name, jr->u_launch * 100, jr->weak);
        else if (!jr->is_magnet && jr->max_g < 4 && an->trimmed)
            addv(an, "'%s' is weak: fails at about %.1f g (%s).", jr->name, jr->max_g, jr->weak);
    }
    for (int f = 0; f < an->nflex; f++)
        if (an->flex[f].pct > 4)
            addv(an, "%s flexes %.1f mm at the tip in level flight (%.0f%% of semispan) - use thicker or stiffer stock.",
                 an->flex[f].name, an->flex[f].tip_defl_mm, an->flex[f].pct);
    for (int r = 0; r < an->nrel; r++) {
        const ReleaseReport *rr = &an->rel[r];
        if (rr->hold_margin < 1.2 && rr->tension_glide_N > 0)
            addv(an, "%s: magnets barely hold in normal glide (margin %.2f) - expect early release.", rr->name,
                 rr->hold_margin);
    }
    probe_close(&p);
    an->ok = 1;
    return 1;
}

/* ------------------------------------------------------------ trim assistant */
static double part_ballast_value(const Part *p) {
    const BallastItem *it = ballast_by_id(p->bl.item);
    return it->mass > 0 ? p->bl.count : p->bl.grams;
}
static void set_ballast_grams(Part *p, double grams) {
    const BallastItem *it = ballast_by_id(p->bl.item);
    if (it->mass > 0) {
        int n = (int)lround(grams * 1e-3 / it->mass);
        p->bl.count = n < 0 ? 0 : n;
    } else {
        p->bl.grams = grams < 0 ? 0 : grams;
    }
}
static double ballast_grams(const Part *p) {
    const BallastItem *it = ballast_by_id(p->bl.item);
    return it->mass > 0 ? it->mass * 1e3 * p->bl.count : p->bl.grams;
}

/* Cm at alpha for a design (probe built from scratch) */
static int cm_at(const Design *d, const char *group, const EnvSpec *env, double alpha, double V, double *Cm,
                 double *CL) {
    Probe p;
    if (!probe_open(&p, d, group, env)) {
        probe_close(&p);
        return 0;
    }
    coeffs(&p, alpha, V, CL, NULL, Cm);
    probe_close(&p);
    return 1;
}

int suggest_trim(const Design *d, const char *group, const EnvSpec *env, double target_margin, TrimSuggestion *ts,
                 Design *out) {
    memset(ts, 0, sizeof *ts);
    ts->ballast_part = ts->control_part = -1;
    *out = *d;
    /* 1. ballast: nose-most ballast part of the group */
    int bp = -1;
    for (int i = 0; i < d->nparts; i++) {
        const Part *p = &d->parts[i];
        if (p->kind != PK_BALLAST || (group && strcmp(p->group, group))) continue;
        if (bp < 0 || p->pos[0] < d->parts[bp].pos[0]) bp = i;
    }
    Analysis *an = malloc(sizeof(Analysis));
    if (!an) return 0;
    int tailless = 1;
    int ctrl = -1, ref = -1;
    for (int i = 0; i < d->nparts; i++) {
        const Part *p = &d->parts[i];
        if (p->kind != PK_SURFACE || (group && strcmp(p->group, group))) continue;
        if (p->s.role == ROLE_HSTAB || p->s.role == ROLE_CANARD) {
            tailless = 0;
            ctrl = i;
        }
        if (p->s.role == ROLE_WING && (ref < 0 || surface_area(&p->s) > surface_area(&d->parts[ref].s))) ref = i;
    }
    int use_flap = 0;
    if (tailless) {
        if (ref >= 0 && d->parts[ref].s.flap_chord > 0) {
            ctrl = ref;
            use_flap = 1;
        } else {
            ctrl = -1;
        }
    }
    if (target_margin <= 0) target_margin = tailless ? 8 : 12;
    /* iterate ballast <-> margin a couple of times (mass changes move the target) */
    if (bp >= 0) {
        ts->ballast_part = bp;
        ts->ballast_before = part_ballast_value(&d->parts[bp]);
        for (int it = 0; it < 3; it++) {
            analyze_design(an, out, group, env, NULL);
            double x_target = an->np_x_mm - target_margin * 0.01 * an->mac_mm;
            double dx = an->cg_x_mm - x_target;
            Part *b = &out->parts[bp];
            double lever = x_target - b->pos[0];
            if (fabs(lever) < 5) break;
            double dm = an->mass_g * dx / lever;
            set_ballast_grams(b, ballast_grams(b) + dm);
            if (fabs(dm) < 0.05) break;
        }
        ts->ballast_after = part_ballast_value(&out->parts[bp]);
    }
    /* 2. pitch trim so that the trimmed alpha sits near best L/D */
    analyze_design(an, out, group, env, NULL);
    if (ctrl >= 0 && an->npolar > 2) {
        /* target: a little faster than best glide (97% of the best L/D on the low-alpha side) */
        double best = 0, a_best = 3;
        int ib = 0;
        for (int i = 0; i < an->npolar; i++)
            if (an->pol_LD[i] > best) {
                best = an->pol_LD[i];
                a_best = an->pol_alpha[i];
                ib = i;
            }
        for (int i = ib; i >= 0; i--)
            if (an->pol_LD[i] >= 0.97 * best) a_best = an->pol_alpha[i];
        a_best = fmin(a_best, 6.5);
        double V = an->best_LD_V > 0 ? an->best_LD_V : (an->V > 0 ? an->V : 5);
        double *ctl = use_flap ? &out->parts[ctrl].s.flap_defl : &out->parts[ctrl].s.incidence;
        ts->control_part = ctrl;
        ts->control_is_flap = use_flap;
        ts->control_before = *ctl;
        double x0 = *ctl, x1 = *ctl + (use_flap ? -2 : -1), f0, f1, cl;
        double lo = use_flap ? -15 : -6, hi = use_flap ? 15 : 6;
        *ctl = x0;
        cm_at(out, group, env, a_best * DEG2RAD, V, &f0, &cl);
        *ctl = x1;
        cm_at(out, group, env, a_best * DEG2RAD, V, &f1, &cl);
        for (int it = 0; it < 10 && fabs(f1 - f0) > 1e-9; it++) {
            double x2 = clampd(x1 - f1 * (x1 - x0) / (f1 - f0), lo, hi);
            x0 = x1;
            f0 = f1;
            x1 = x2;
            *ctl = x1;
            cm_at(out, group, env, a_best * DEG2RAD, V, &f1, &cl);
            if (fabs(f1) < 1e-4) break;
        }
        *ctl = round(x1 * 4) / 4; /* builders can set quarter degrees */
        ts->control_after = *ctl;
    }
    analyze_design(an, out, group, env, NULL);
    ts->V = an->V;
    ts->LD = an->LD;
    ts->margin = an->static_margin;
    ts->ok = an->trimmed;
    char b1[96] = "", b2[96] = "";
    if (ts->ballast_part >= 0)
        snprintf(b1, sizeof b1, "%s %.1f -> %.1f%s. ", out->parts[bp].name, ts->ballast_before, ts->ballast_after,
                 ballast_by_id(out->parts[bp].bl.item)->mass > 0 ? "" : " g");
    if (ts->control_part >= 0)
        snprintf(b2, sizeof b2, "%s %s %.2f -> %.2f deg. ", out->parts[ctrl].name, use_flap ? "elevons" : "incidence",
                 ts->control_before, ts->control_after);
    if (ts->ok)
        snprintf(ts->msg, sizeof ts->msg, "%s%sTrims at %.1f m/s, glide %.1f:1, margin %.0f%%.", b1, b2, ts->V, ts->LD,
                 ts->margin);
    else
        snprintf(ts->msg, sizeof ts->msg, "%s%sStill cannot trim - check the layout.", b1, b2);
    free(an);
    return ts->ok;
}
