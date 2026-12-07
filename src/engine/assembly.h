/*
 * assembly.h - a Design compiled into simulation primitives.
 *
 *  SimPart    : a rigid piece with mass, CG and inertia.  A mirrored wing
 *               becomes two SimParts (left / right halves) joined by a
 *               centre joint, exactly as a real balsa wing is two halves
 *               glued at the dihedral break.
 *  Strip      : a spanwise aerodynamic element of a lifting surface.
 *  BodyStation: a slice of a fuselage (slender-body + crossflow model).
 *  Horseshoe  : one lifting-line vortex per surface half; its wake induces
 *               downwash on tails and on *other gliders* (carrier <-> orbiter).
 *  SimJoint   : a load path between two SimParts with strength capacities
 *               derived from adhesive, substrate and section properties -
 *               or from the magnet model for magnetic joints.
 *
 * Assembly frame: body axes (x fwd, y left, z up), metres, origin at the
 * design datum.  Each rigid body in the simulation uses the same axes with
 * its own CG as origin.
 */
#ifndef ASSEMBLY_H
#define ASSEMBLY_H

#include "design.h"
#include "airfoil.h"
#include "magnet.h"
#include "../core/gmath.h"

#define MAX_SP 96
#define MAX_STRIPS 1024
#define MAX_BSTAT 640
#define MAX_COLL 1024
#define MAX_HS 96
#define MAX_SJ 128
#define MAX_WARN 24
#define MAX_GROUPS 8

typedef struct {
    int dpart;        /* design part index */
    int side;         /* +1 right / single, -1 left half */
    PartKind kind;
    char label[48];
    int group;        /* index into Assembly.groups */
    double mass;      /* kg */
    double mass_computed; /* kg before measured-mass override */
    V3 cg;            /* assembly frame */
    M3 I;             /* about own CG, assembly axes */
    double area;      /* m^2 planform (surfaces) */
    int strip0, nstrip;
    int stat0, nstat;
    int coll0, ncoll;
    int hs;           /* horseshoe index or -1 */
    int surf;         /* AeroSurf index or -1 */
    int is_trigger;
    V3 bcenter;       /* bounding sphere of the collision spheres (assembly frame) */
    double bradius;
} SimPart;

typedef struct {
    int part;
    int surf;      /* AeroSurf index */
    int hs;        /* horseshoe */
    V3 p;          /* quarter-chord point, assembly frame */
    V3 ec, en, es; /* chord (forward, perpendicular to sweep line), normal, span (ec x en) */
    double chord;  /* normal-plane chord, m */
    double width;  /* along sweep line, m */
    double flap;   /* rad */
    double eta;    /* fraction of semispan */
} Strip;

typedef struct {
    int part;
    V3 p;          /* slice centre */
    V3 ex, ey, ez; /* slice axes: axial (fwd), lateral, vertical */
    double dx, w, h;
    double dSa_y, dSa_z; /* d(apparent mass area)/dx, m */
    double perim;
    double cdc_y, cdc_z;
    double frontal, cd_front;
    double length;  /* body length, m */
} BodyStation;

typedef struct {
    int part;
    V3 p;
    double r;
} CollSphere;

typedef struct {
    int part;     /* owning sim part */
    int dpart;    /* design part (self-induction exclusion key) */
    int strip0, nstrip;
    V3 a, b;      /* bound vortex endpoints (assembly), (b-a) parallel to strip es */
    double core;  /* m */
    double span;  /* m */
} Horseshoe;

typedef struct {
    int a, b;        /* sim parts: parent, child */
    int djoint;      /* design joint or -1 for a wing centre joint */
    JointStyle style;
    char name[48];
    V3 p, n, l;      /* position, normal (a->b), length axis */
    double T_cap, S_cap, Ml_cap, Mw_cap, Mt_cap;
    double brittleness;
    double glue_mass;
    char weak[64];   /* what limits the strength */
    /* magnet */
    int is_magnet;
    MagnetSpec mspec;
    int pairs;
    double spacing, gap0, R;
    double pull;     /* N total at rest gap */
    double friction, peg;
    ReleaseKind rel;
    int trig_sp[2];
    double trig_arm, lever_arm, preload, timer_s, push_force;
    int kicker;
    V3 mag_pa, mag_pb; /* representative magnet face centres on each side */
} SimJoint;

typedef struct {
    int nparts;
    SimPart parts[MAX_SP];
    int nstrips;
    Strip strips[MAX_STRIPS];
    int nsurf;
    AeroSurf surf[MAX_SP];
    int nstat;
    BodyStation stat[MAX_BSTAT];
    int ncoll;
    CollSphere coll[MAX_COLL];
    int nhs;
    Horseshoe hs[MAX_HS];
    int njoints;
    SimJoint joints[MAX_SJ];
    int hook_part; /* sim part or -1 */
    V3 hook;       /* assembly frame */
    double total_mass;
    V3 cg;
    int ngroups;
    char groups[MAX_GROUPS][NAME_LEN];
    int nwarn;
    char warn[MAX_WARN][128];
    /* reference wing of the whole assembly (largest wing) */
    int ref_part;   /* design part */
    double Sref, bref, cref; /* m^2, m, m (MAC) */
    V3 mac_le;      /* assembly frame, LE of MAC */
} Assembly;

/* Build. only_group = NULL for everything, else only that group's parts. */
int assembly_build(Assembly *as, const Design *d, const char *only_group);

/* Mass of a design part (both halves), kg - for BOM/UI. */
double assembly_part_mass(const Assembly *as, int dpart);
/* Sim part indices for a design part; returns count (0..2). */
int assembly_parts_of(const Assembly *as, int dpart, int out[2]);

/* Reference wing quantities for a group (NULL = whole). */
void assembly_reference(const Assembly *as, const Design *d, const char *group, int *ref_dpart, double *S,
                        double *b, double *mac, V3 *mac_le);

#endif
