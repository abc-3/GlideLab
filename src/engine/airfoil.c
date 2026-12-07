/*
 * airfoil.c - see airfoil.h for the modelling rationale.
 */
#include "airfoil.h"
#include "../core/gmath.h"
#include <math.h>

double skin_friction_cf(double Re) {
    if (Re < 100) Re = 100;
    double lam = 1.328 / sqrt(Re);
    if (Re < 3.16e5) return lam; /* model gliders: laminar almost everywhere */
    double turb = 0.074 / pow(Re, 0.2) - 1742.0 / Re; /* Prandtl-Schlichting w/ transition */
    if (turb < lam) turb = lam;
    /* transition region ~ 3e5 .. 1e6 */
    double t = smoothstep01((log10(Re) - 5.5) / 0.5);
    return lerpd(lam, turb, t);
}

double air_density(double alt_m, double temp_c) {
    /* ISA pressure at altitude, actual temperature */
    double p = 101325.0 * pow(1 - 2.25577e-5 * alt_m, 5.25588);
    double T = temp_c + 273.15;
    return p / (287.05 * T);
}

double air_viscosity(double temp_c) {
    /* Sutherland */
    double T = temp_c + 273.15;
    return 1.458e-6 * pow(T, 1.5) / (T + 110.4);
}

void aero_surface_setup(AeroSurf *a, const SurfaceDef *s, double AR, double sweep_qc, double sweep_le,
                        double mean_chord, double roughness) {
    a->AR = AR < 0.2 ? 0.2 : AR;
    a->sweep_qc = sweep_qc;
    a->sweep_le = sweep_le;
    a->cos_sweep = cos(sweep_qc);
    if (a->cos_sweep < 0.35) a->cos_sweep = 0.35;
    a->mean_chord = mean_chord;
    a->af = s->af;
    double f = s->camber_pct * 0.01;
    if (s->af == AF_FLAT_PLATE || s->af == AF_SYMMETRIC) f = 0;
    a->camber = f;
    /* thickness that the flow sees */
    double t;
    if (s->st == ST_SHEET || s->st == ST_FOLDED_PAPER) {
        double tt = s->sheet_t * (s->st == ST_FOLDED_PAPER ? (s->layers > 0 ? s->layers : 1) : 1);
        t = (tt * 1e-3) / fmax(mean_chord, 1e-3);
        if (s->af != AF_FLAT_PLATE && s->af != AF_CAMBERED_PLATE) {
            /* a sheet sanded to an airfoil shape: limited by sheet thickness */
            double ta = s->thick_pct * 0.01;
            if (ta < t) t = ta;
        }
    } else {
        t = s->thick_pct * 0.01;
    }
    a->thick = clampd(t, 0.001, 0.30);

    int plate = (s->af == AF_FLAT_PLATE || s->af == AF_CAMBERED_PLATE || s->st == ST_SHEET ||
                 s->st == ST_FOLDED_PAPER);
    /* sections with a rounded nose and >5% thickness suffer at sub-critical Re */
    a->thick_factor = plate ? 0.0 : smoothstep01((a->thick - 0.05) / 0.05);

    /* roughness */
    a->rough_rel = roughness / fmax(mean_chord, 1e-3);
    double rough_factor = clampd(a->rough_rel / 3e-3, 0, 1);
    a->re_crit = 70000.0 * sqrt(fmax(a->thick, 0.02) / 0.09) * (1 - 0.6 * rough_factor);

    /* 2D lift curve */
    a->a2 = 2 * M_PI * 0.90;
    a->alpha0 = -2.0 * f * 0.95;
    if (s->af == AF_REFLEX) {
        a->cm0 = 0.0;
        a->alpha0 *= 0.8;
    } else {
        a->cm0 = -M_PI * f * 0.75;
    }
    if (plate) {
        a->clmax = 0.75 + 9.0 * f;
        a->clmin = -fmax(0.25, 0.75 - 10.0 * f);
    } else {
        a->clmax = 0.90 + 8.0 * f + 2.0 * (a->thick - 0.06);
        a->clmin = -fmax(0.30, 0.90 + 2.0 * (a->thick - 0.06) - 9.0 * f);
    }
    if (s->af == AF_UNDERCAMBER) a->clmax += 0.1;
    a->cl_md = 0.1 + 8.0 * f;
    a->k_prof = 0.012;

    /* edges */
    double edge_le, edge_te, clfac = 1.0;
    double tf = a->thick;
    if (plate) {
        switch (s->le) {
        case EDGE_SQUARE: edge_le = 0.15 * tf; clfac = 0.90; break;
        case EDGE_ROUNDED: edge_le = 0.05 * tf; break;
        default: edge_le = 0.02 * tf; break;
        }
        switch (s->te) {
        case EDGE_SQUARE: a->te_height = tf; break;
        case EDGE_ROUNDED: a->te_height = 0.5 * tf; break;
        default: a->te_height = 0.15 * tf; break;
        }
    } else {
        edge_le = 0;
        a->te_height = (s->te == EDGE_SQUARE ? 0.02 : 0.005);
    }
    edge_te = 0; /* computed at eval time (depends on skin friction) */
    (void)edge_te;
    a->te_pow = 0.135 * pow(a->te_height, 4.0 / 3.0);
    a->edge_cd = edge_le;
    a->clmax *= clfac;

    /* 3D lift slope (DATCOM), with sweep of the half chord line ~ quarter chord */
    double kappa = a->a2 / (2 * M_PI);
    double tl = tan(sweep_qc);
    a->a3 = 2 * M_PI * a->AR / (2 + sqrt(a->AR * a->AR / (kappa * kappa) * (1 + tl * tl) + 4));
    double e = 0.92;
    a->k_ind = 1.0 / (M_PI * e * a->AR);
    a->cd90 = 1.98 - 0.81 * (1 - exp(-20.0 / a->AR));

    /* Polhamus vortex lift for slender sharp-edged deltas */
    double slender = clampd((sweep_le - 45 * DEG2RAD) / (30 * DEG2RAD), 0, 1);
    double sharp = plate ? (s->le == EDGE_SQUARE ? 1.0 : (s->le == EDGE_ROUNDED ? 0.6 : 0.4)) : 0.2;
    a->kv = M_PI * slender * sharp;
    /* Thin sheets cannot hold leading-edge suction: the flow separates at the
     * edge.  On slender deltas the lost suction reappears as vortex lift
     * (Polhamus suction analogy); either way drag-due-to-lift rises toward
     * CL*tan(alpha).  Rounded thick sections keep most of it. */
    {
        double le_loss = plate ? (s->le == EDGE_SQUARE ? 0.55 : (s->le == EDGE_ROUNDED ? 0.30 : 0.20)) : 0.05;
        a->suction_loss = clampd(le_loss + (1 - le_loss) * slender * sharp, 0, 1);
    }
    a->stall_extra = slender * 14 * DEG2RAD;
    a->stall_width = (2.5 + 4.0 * slender) * DEG2RAD;

    /* flap (thin airfoil theory) */
    a->flap_chord = clampd(s->flap_chord, 0, 0.6);
    if (a->flap_chord > 0.001) {
        double th = acos(clampd(2 * a->flap_chord - 1, -1, 1));
        a->flap_tau = 1 - (th - sin(th)) / M_PI;
        a->flap_cm = -0.5 * sin(th) * (1 - cos(th));
    } else {
        a->flap_tau = 0;
        a->flap_cm = 0;
    }
}

static double logistic(double x) { return 1.0 / (1.0 + exp(-x)); }

SectionCoeffs aero_section_eval(const AeroSurf *a, double alpha, double Re, double flap) {
    SectionCoeffs r;
    alpha = wrap_pi(alpha);
    if (Re < 500) Re = 500;

    /* Reynolds number effects */
    double xr = Re / a->re_crit;
    double sub = 1.0 / (1.0 + xr * xr * xr); /* 1 = sub-critical */
    double lsb = sub * a->thick_factor;
    /* (Re/1e5)^0.08 clamped to [0.85, 1.10]: Re in ~[13k, 330k] */
    double re_fac = Re <= 13100 ? 0.85 : (Re >= 329000 ? 1.10 : exp(0.08 * log(Re * 1e-5)));

    /* section lift slope in the normal plane so that strip theory with
     * normal-plane velocities reproduces the DATCOM 3D slope */
    double a_s = a->a3 / a->cos_sweep * (1 - 0.25 * lsb);
    double clmax = a->clmax * re_fac * (1 - 0.30 * lsb) / a->cos_sweep;
    double clmin = a->clmin * re_fac * (1 - 0.30 * lsb) / a->cos_sweep;

    /* flap */
    double eta_f = 0.8 * (1 - 0.4 * smoothstep01((fabs(flap) - 15 * DEG2RAD) / (20 * DEG2RAD)));
    double dalpha0 = -a->flap_tau * flap * eta_f;
    double alpha0 = a->alpha0 + dalpha0;
    double dcm_flap = a->flap_cm * flap * eta_f;
    clmax += 0.5 * a->a2 * (-dalpha0) * (flap > 0 ? 1 : 0.3);
    clmin += 0.5 * a->a2 * (-dalpha0) * (flap < 0 ? 1 : 0.3);

    /* attached flow */
    double cl_lin = a_s * (alpha - alpha0);
    double sa = sin(alpha), ca = cos(alpha);
    double cl_vort = a->kv * sa * fabs(sa) * ca / (a->cos_sweep * a->cos_sweep);
    double cl_att = cl_lin + cl_vort;

    double cf = skin_friction_cf(Re);
    double ff = 1 + 2 * a->thick + 60 * pow(a->thick, 4);
    double cd_skin = 2 * cf * ff;
    double cd_te = a->te_pow / sqrt(fmax(cd_skin, 1e-4));
    double cd_rough = 0.003 * clampd(a->rough_rel / 3e-4, 0, 1.5) * (1 - sub * 0.5);
    double cd_lsb = 0.6 * a->thick * lsb;
    double cd0 = cd_skin + cd_te + cd_rough + cd_lsb + a->edge_cd;
    double kprof = a->k_prof + 0.02 * lsb;
    double cs2 = a->cos_sweep * a->cos_sweep;
    double ta = fabs(alpha) < 1.4 ? fabs(tan(alpha - alpha0 * 0.5)) : 0;
    double cd_ind_suction = a->k_ind * cs2 * cl_lin * cl_lin;
    double cd_ind_nosuction = fabs(cl_lin) * ta;
    double cd_ind = lerpd(cd_ind_suction, fmax(cd_ind_suction, cd_ind_nosuction), a->suction_loss);
    double cd_att = cd0 + kprof * sq(cl_att * cs2 - a->cl_md) / cs2 + cd_ind + fabs(cl_vort) * ta;
    double cm_att = a->cm0 + dcm_flap;

    /* stall boundaries */
    double a_pos = alpha0 + clmax / a_s + a->stall_extra;
    double a_neg = alpha0 + clmin / a_s - a->stall_extra;
    double w = a->stall_width;
    double s_pos = logistic((alpha - a_pos) / w * 2.0);
    double s_neg = logistic((a_neg - alpha) / w * 2.0);
    double s = fmax(s_pos, s_neg);
    if (fabs(alpha) > 80 * DEG2RAD) s = 1;

    /* post-stall flat plate */
    double cn = a->cd90 * sa;
    double cl_fp = cn * ca;
    double cd_fp = cn * sa + cd0;
    double aa = fabs(alpha);
    double xcp = aa <= M_PI / 2 ? 0.25 + 0.25 * aa / (M_PI / 2) : 0.75 - 0.25 * (M_PI - aa) / (M_PI / 2);
    double cm_fp = -cn * (xcp - 0.25) + 0.3 * dcm_flap;

    r.cl = (1 - s) * cl_att + s * cl_fp;
    r.cd = (1 - s) * cd_att + s * cd_fp;
    r.cm = (1 - s) * cm_att + s * cm_fp;
    r.cd0 = cd0;
    r.stall = s;
    return r;
}
