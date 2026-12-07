/*
 * analysis.h - static & dynamic analysis of a design, using exactly the same
 * aerodynamic / mass / joint models as the flight simulator (via a probe
 * World), so the numbers on screen are the numbers that fly.
 */
#ifndef ANALYSIS_H
#define ANALYSIS_H

#include "design.h"
#include "sim.h"

#define AN_POLAR 48
#define AN_ADVICE 16
#define AN_CHECKS 12
#define AN_SWEEP 28
#define AN_MODES 10

typedef struct {
    char name[40];
    double re, im, wn, zeta, period, tau, t_double;
    int unstable;
} DynMode;

typedef struct {
    char name[48];
    char weak[64];
    int is_magnet;
    int centre;        /* wing centre joint */
    double u_glide;    /* utilisation in trimmed 1 g glide */
    double max_g;      /* load factor at which it fails (glide load pattern) */
    double u_launch;   /* utilisation at the selected launch */
    double T_cap, S_cap, M_cap;
} JointReport;

typedef struct {
    char name[48];
    double tip_defl_mm;
    double semispan_mm;
    double pct;
} FlexReport;

typedef struct {
    int present;
    char name[48];
    double pull_pair_N;      /* per magnet pair at design gap */
    double pull_N;           /* total */
    double gap_mm;
    double gaps_mm[6], gaps_N[6];
    double tension_glide_N;  /* joint tension in trimmed glide of the mated stack */
    double hold_margin;      /* pull / required */
    double v_release;        /* predicted speed (1 g flight) at which it releases, 0 = none in range */
    double v_trigger;        /* speed at which the trigger starts pushing, 0 = none */
    double trig_area_cm2, trig_cl, trig_force_at_vt;
    double preload_Nmm, trig_arm_mm;
    double calib_grams;      /* weight hung at the trigger CP that should just trip it */
    ReleaseKind rel;
    double timer_s;
    int nsweep;
    double sw_v[AN_SWEEP], sw_u[AN_SWEEP], sw_push[AN_SWEEP];
} ReleaseReport;

typedef struct {
    int ok;
    char group[NAME_LEN];
    char err[160];
    /* mass & geometry */
    double mass_g;
    double cg_x_mm, cg_z_mm;
    double Sref_dm2, span_mm, mac_mm, AR;
    double wing_loading;    /* g / dm^2 */
    double mac_le_x_mm;
    double cg_pct_mac;
    double rho, Re_trim;
    /* trim */
    int trimmed;
    char trim_msg[128];
    double alpha_deg, V, glide_deg, LD, sink, CL, CD, pitch_deg;
    /* stability (static) */
    double np_x_mm, np_pct_mac, static_margin; /* margin in % MAC */
    double cm_alpha;       /* per rad */
    double ballast_g;      /* + add at nose / - remove, to reach target margin */
    double ballast_x_mm;
    double target_margin;
    /* polar */
    int npolar;
    double pol_alpha[AN_POLAR], pol_V[AN_POLAR], pol_sink[AN_POLAR], pol_LD[AN_POLAR], pol_CL[AN_POLAR],
        pol_CD[AN_POLAR], pol_Cm[AN_POLAR];
    double best_LD, best_LD_V, min_sink, min_sink_V;
    /* dynamic modes */
    int modes_ok;
    double lon_re[4], lon_im[4], lat_re[4], lat_im[4];
    double sp_wn, sp_zeta, ph_period, ph_zeta, roll_tau, spiral_lambda, dr_period, dr_zeta;
    int sp_oscillatory, ph_oscillatory, dr_oscillatory;
    int nmodes;
    DynMode modes[AN_MODES];
    /* tail sizing */
    double Vh, Vv, tail_area_pct, fin_height_pct;
    int has_hstab, has_fin;
    /* structure */
    int njoints;
    JointReport joints[MAX_SJ];
    int nflex;
    FlexReport flex[8];
    double launch_accel_g, launch_speed;
    /* release */
    int nrel;
    ReleaseReport rel[4];
    /* advice */
    int nadvice;
    char advice[AN_ADVICE][160];
    int nchecks;
    char checks[AN_CHECKS][160];
    int check_ok[AN_CHECKS];
    /* warnings from the assembly compiler */
    int nwarn;
    char warn[MAX_WARN][128];
} Analysis;

/* Analyse `group` of the design (NULL = whole assembly as one rigid glider).
 * launch: used for launch load cases (may be NULL). */
int analyze_design(Analysis *an, const Design *d, const char *group, const EnvSpec *env, const LaunchSpec *launch);

/* Balance & trim assistant: adjusts nose ballast to reach the target static
 * margin and the pitch trim control (stabiliser incidence, or elevons on a
 * tailless glider) so the glider trims near its best glide angle.
 * Writes the modified design to *out. */
typedef struct {
    int ok;
    char msg[200];
    int ballast_part;      /* design part adjusted (-1 none) */
    double ballast_before, ballast_after; /* g (or item count) */
    int control_part;      /* design part whose incidence / flap was changed */
    int control_is_flap;
    double control_before, control_after; /* deg */
    double V, LD, margin;  /* predicted after the change */
} TrimSuggestion;
int suggest_trim(const Design *d, const char *group, const EnvSpec *env, double target_margin, TrimSuggestion *ts,
                 Design *out);

/* Trim speed/alpha only (fast), for drop launches. Returns 1 if trimmed. */
int analyze_trim(const Design *d, const char *group, const EnvSpec *env, double *V, double *alpha, double *gamma);

#endif
