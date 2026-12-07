/*
 * sim.h - the flight simulation world.
 *
 * Fixed-step (default 2 kHz) semi-implicit integration of 6-DOF rigid bodies.
 * Each body is a connected set of SimParts.  Every step:
 *   1. aerodynamic strip + fuselage forces, gravity, ground / body contacts,
 *      launcher (hand, rubber catapult, high-start) and magnet forces are
 *      accumulated per part;
 *   2. body accelerations are solved;
 *   3. the internal load in every joint is recovered with Newton-Euler on the
 *      sub-assembly it carries (spanning tree of the joint graph), and
 *      compared against the joint's capacity;
 *   4. joints whose utilisation reaches 1 break (or release, for magnets):
 *      the body splits and each piece flies on with the exact velocity field
 *      of the parent.
 * Wing wakes are lifting-line horseshoe vortices (with ground images) so the
 * carrier's downwash acts on the orbiter after separation.
 *
 * The step function is allocation free and deterministic.
 */
#ifndef SIM_H
#define SIM_H

#include "assembly.h"

#define MAX_BODIES 24
#define MAX_EVENTS 256
#define MAX_REC_FRAMES 12000

typedef enum { VENUE_FIELD = 0, VENUE_GYM, VENUE_HILL, VENUE_COUNT } Venue;

typedef struct {
    Venue venue;
    double wind_speed;   /* m/s at 10 m (outdoor) */
    double wind_from;    /* deg, 0 = headwind relative to launch direction, 90 = from the left */
    double turbulence;   /* 0..1 intensity fraction */
    double temp_c;
    double elevation;    /* field elevation m */
    int thermal;         /* 1 = a thermal bubble downwind */
    double thermal_w;    /* m/s core updraft */
    double thermal_x, thermal_y, thermal_r;
    unsigned seed;
} EnvSpec;

typedef enum { LAUNCH_HAND = 0, LAUNCH_CATAPULT, LAUNCH_HIGHSTART, LAUNCH_DROP, LAUNCH_COUNT } LaunchKind;

typedef struct {
    LaunchKind kind;
    double speed;    /* hand / drop: m/s (0 = trim speed for drop) */
    double angle;    /* deg flight path at release (+ climb) */
    double bank;     /* deg, + right wing down */
    double height;   /* m release height (drop: altitude) */
    double heading;  /* deg */
    double aoa;      /* deg nose relative to flight path at release */
    /* catapult */
    char band[16];
    int strands;
    double stretch;  /* m pulled beyond the relaxed loop length */
    /* high start */
    double hs_rubber; /* m relaxed rubber length */
    double hs_line;   /* m line length */
    double hs_pull;   /* N rubber tension at 3x stretch */
} LaunchSpec;

typedef enum {
    EV_LAUNCH = 0, EV_OFF_LAUNCHER, EV_RELEASE, EV_BREAK, EV_TRIGGER, EV_STALL, EV_COLLIDE, EV_LAND, EV_BAND_SNAP,
    EV_INFO
} EventKind;

typedef struct {
    double t;
    EventKind kind;
    int body;
    int joint;
    V3 pos;
    double speed;
    char text[112];
} SimEvent;

typedef struct {
    int active;
    int np;
    int parts[MAX_SP];
    int group;          /* dominant group */
    int is_main;        /* contains the heaviest part of its group */
    char name[48];
    double mass;
    V3 cg_asm;          /* CG in assembly frame */
    M3 I, Iinv;         /* body axes about CG */
    /* state */
    V3 pos;             /* world CG */
    Quat q;             /* body -> world */
    V3 vel;             /* world */
    V3 w;               /* body-frame angular velocity */
    /* joint tree */
    int root;
    int ntj;
    int tj[MAX_SJ];                 /* tree joints */
    unsigned long long sub[MAX_SJ][2]; /* child-side part mask for each tree joint */
    int sub_flip[MAX_SJ];           /* 1 if child side is the joint's parent part */
    /* status */
    int contact;
    int landed;
    double still_t;
    V3 gust;
    /* diagnostics of last step */
    V3 acc;             /* world linear acceleration */
    double airspeed, alpha, beta, load_n, stall;
    /* stats */
    double t_start;     /* time this body started free flight */
    double max_alt, max_speed, land_t, land_speed;
    V3 land_pos;
    double stall_cool;
    V3 start_pos;
} SimBody;

typedef struct {
    float t;
    unsigned char nb;
    unsigned char part_body[MAX_SP];
    float pos[MAX_BODIES][3];
    float q[MAX_BODIES][4];
    float cg[MAX_BODIES][3];
    float speed[MAX_BODIES];
    unsigned char active[MAX_BODIES];
    float util[MAX_SJ];
} RecFrame;

typedef struct {
    Assembly *as;
    EnvSpec env;
    LaunchSpec launch;
    double rho, mu;
    double t, dt;
    long step;
    int nbodies;
    SimBody bodies[MAX_BODIES];
    int part_body[MAX_SP];
    /* joints */
    int jbroken[MAX_SJ];
    double jutil[MAX_SJ];
    double jutil_max[MAX_SJ];
    double jpush[MAX_SJ];
    int jtripped[MAX_SJ];
    double jT[MAX_SJ], jS[MAX_SJ], jM[MAX_SJ];
    int manual_release;
    /* launcher state */
    int on_launcher;   /* 1 while attached to catapult band / tow line */
    int held;          /* 1 before t=0 */
    V3 anchor;         /* catapult fork / high-start anchor (world) */
    double band_k, band_L0, band_eff, band_maxL;
    double t_launch;   /* time the glider left the launcher */
    int launch_body;
    /* per step scratch (body frame) */
    V3 Fp[MAX_SP], Mp[MAX_SP];
    V3 vind[MAX_STRIPS];
    double slift[MAX_STRIPS];   /* signed lift per strip, N */
    double sstall[MAX_STRIPS];
    double salpha[MAX_STRIPS];
    double hs_gamma[MAX_HS];
    V3 hs_a[MAX_HS], hs_b[MAX_HS], hs_u[MAX_HS];
    int hs_on[MAX_HS];
    int contact_part[MAX_SP];
    /* turbulence */
    Rng rng;
    /* events */
    int nevents;
    SimEvent events[MAX_EVENTS];
    /* recording */
    RecFrame *rec;
    int nrec, rec_cap;
    double rec_dt, rec_next;
    /* flags */
    int finished;
    int probe;
    double max_time;
    int collisions;
} World;

void env_default(EnvSpec *e);
void launch_default(LaunchSpec *l, LaunchKind k);
const char *venue_name(Venue v);
const char *launch_name(LaunchKind k);
const char *event_name(EventKind k);

/* Create a world from a compiled assembly (assembly must outlive the world). */
void world_init(World *w, Assembly *as, const EnvSpec *env, const LaunchSpec *ls, double trim_speed,
                double trim_alpha);
void world_free(World *w);
void world_step(World *w);
/* Run n steps, or until finished. */
void world_advance(World *w, double seconds);
/* Air velocity (wind + thermal + turbulence excluded) at a world point */
V3 world_wind(const World *w, V3 p);
/* Ground height at (x,y) */
double world_ground(const World *w, double x, double y);

/* Part world transform helpers */
V3 world_part_point(const World *w, int sp, V3 asm_point);
Quat world_part_quat(const World *w, int sp);

/* Magnet / trigger helpers for the UI */
int world_release_joint(const World *w); /* first magnetic joint or -1 */

void world_record(World *w);

/* ---- analysis probe: one rigid body holding every part, far from the ground ---- */
void world_init_probe(World *w, Assembly *as, const EnvSpec *env);
/* Aero (+ optional gravity) force and moment about the CG, body frame; the
 * induced-velocity field is iterated to convergence.  FpAero receives per-part aero forces. */
void world_probe_eval(World *w, V3 vel_b, V3 omega_b, Quat q, int gravity, V3 *F, V3 *M, V3 FpAero[MAX_SP]);
/* Joint loads for the current per-part forces (w->Fp/Mp) and given body accelerations. */
void world_joint_loads(World *w, SimBody *b, int bi, const V3 *FpAero, V3 a_b, V3 al_b, int *brk, int *nbrk);
void world_update_induced(World *w);
void world_aero_forces(World *w, V3 FpAero[MAX_SP]);

#endif
