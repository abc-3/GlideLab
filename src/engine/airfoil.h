/*
 * airfoil.h - low Reynolds number section + finite-wing aerodynamic model.
 *
 * Model gliders fly at chord Reynolds numbers of roughly 15,000 - 150,000.
 * In that regime:
 *   - thin sheets and cambered plates perform *better* than thick "proper"
 *     airfoils below a critical Re (laminar separation without reattachment);
 *   - surface finish (sanded balsa, printed layer lines, bead foam) and edge
 *     finish (square / rounded / sanded-to-airfoil) change drag noticeably;
 *   - maximum lift is modest (0.7 - 1.4).
 *
 * The section model is a smooth, closed-form polar valid for all angles of
 * attack (-180..180 deg): an attached-flow region (lift slope, zero-lift
 * angle from camber, laminar drag bucket) blended into a flat-plate
 * post-stall model whose broadside drag depends on aspect ratio.
 * Finite-wing effects use the DATCOM lift-slope formula; low aspect ratio
 * sharp-edged deltas (the orbiter) get Polhamus leading-edge vortex lift.
 */
#ifndef AIRFOIL_H
#define AIRFOIL_H

#include "design.h"
#include "materials.h"

typedef struct {
    /* geometry-derived */
    double AR;         /* effective aspect ratio */
    double sweep_qc;   /* rad, quarter-chord sweep */
    double sweep_le;   /* rad, area-weighted leading edge sweep */
    double thick;      /* t/c (structural for sheets) */
    double camber;     /* f/c */
    AirfoilType af;
    /* derived aero constants */
    double a2;         /* 2D lift slope, 1/rad (supercritical) */
    double a3;         /* 3D lift slope (DATCOM), 1/rad */
    double cos_sweep;  /* cos(quarter-chord sweep) */
    double alpha0;     /* zero lift angle, rad */
    double cm0;        /* section pitching moment about c/4 */
    double clmax, clmin;/* 2D, supercritical */
    double cl_md;      /* Cl at minimum drag */
    double k_prof;     /* profile drag quadratic coefficient */
    double k_ind;      /* 1/(pi e AR) */
    double cd90;       /* broadside drag of finite plate */
    double kv;         /* Polhamus vortex lift constant (0 if not a slender sharp delta) */
    double suction_loss; /* 0 = full leading-edge suction (CDi = CL^2/piAR) .. 1 = none (CDi = CL tan a) */
    double stall_extra;/* rad extra stall angle for slender deltas */
    double stall_width;/* rad blending width */
    double edge_cd;    /* extra drag from square / rounded edges */
    double te_height;  /* trailing edge bluntness h/c */
    double te_pow;     /* 0.135 (h/c)^(4/3), Hoerner base drag constant */
    double rough_rel;  /* roughness k/c (at reference chord) */
    double re_crit;    /* critical Re for laminar bubble bursting (thick sections) */
    double thick_factor; /* 0..1 how much the section suffers at sub-critical Re */
    double flap_chord; /* fraction */
    double flap_tau;   /* flap effectiveness dAlpha0/dDelta */
    double flap_cm;    /* dCm/dDelta */
    double mean_chord; /* m */
} AeroSurf;

/* Set up constants for a surface.  AR_eff already includes end-plate effects. */
void aero_surface_setup(AeroSurf *a, const SurfaceDef *s, double AR_eff, double sweep_qc, double sweep_le,
                        double mean_chord_m, double roughness_m);

typedef struct {
    double cl, cd, cm;
    double cd0;     /* zero-lift profile part of cd (skin friction, edges, roughness) */
    double stall;   /* 0 attached .. 1 fully stalled */
} SectionCoeffs;

/* Evaluate coefficients in the strip's normal plane.
 * alpha: rad (any angle), Re: chord Reynolds number, flap: rad deflection. */
SectionCoeffs aero_section_eval(const AeroSurf *a, double alpha, double Re, double flap);

/* Laminar / turbulent flat plate skin friction (average over length) */
double skin_friction_cf(double Re);

/* Atmosphere helpers */
double air_density(double alt_m, double temp_c);
double air_viscosity(double temp_c);

#endif
