/*
 * geometry.h - geometric expansion of design parts.
 *
 * Everything that needs the physical shape of a part (mass properties,
 * aerodynamics, rendering, plan export) goes through these functions so the
 * simulated, drawn and built glider are guaranteed to be the same object.
 */
#ifndef GEOMETRY_H
#define GEOMETRY_H

#include "design.h"
#include "../core/gmath.h"

#define MAX_SECTIONS (MAX_PANELS + 1)

/* A spanwise section of a surface in the *local* planform frame
 * (x aft, y outboard, z up, mm), before incidence/roll/mirroring. */
typedef struct {
    V3 le;        /* leading edge point */
    double chord; /* mm */
    double twist; /* deg */
    double eta;   /* fraction of total panel length (0 root .. 1 tip) */
} Section;

int surf_sections(const SurfaceDef *s, Section out[MAX_SECTIONS]);
/* Interpolate LE, chord, twist at eta; *panel receives the panel index. */
void sec_interp(const Section *sec, int nsec, double eta, V3 *le, double *chord, double *twist, int *panel);

/* Transform a local planform point to the design frame.
 * side = +1 right (or unmirrored), -1 mirrored left. */
V3 surf_local_to_design(const Part *p, V3 local, int side);
/* Same for a direction vector. */
V3 surf_dir_to_design(const Part *p, V3 dir, int side);

/* Point on the surface in local coords at section-interpolated position:
 * eta in [0,1] along span path, xi in [0,1] along chord, zoff mm normal offset,
 * twist applied about the leading edge. */
V3 surf_point_local(const SurfaceDef *s, const Section *sec, int nsec, double eta, double xi, double zoff);
/* Chord and section frame at eta: le point, chord, twist, local chord dir and normal. */
void surf_frame_local(const SurfaceDef *s, const Section *sec, int nsec, double eta, V3 *le, double *chord,
                      V3 *cdir, V3 *ndir, V3 *sdir);

/* Airfoil shape: camber line and half-thickness at xi (fractions of chord). */
void airfoil_shape(AirfoilType af, double thick, double camber, double xi, double *zc, double *yt);

/* Thickness of the surface structure at the root (mm) - used for joints. */
double surf_root_thickness(const SurfaceDef *s);
/* Structural thickness of section at chord c (mm) */
double surf_section_thickness(const SurfaceDef *s, double chord);

/* Body stations (local: x aft from nose, mm). */
typedef struct {
    double x;
    double ztop, zbot; /* mm */
    double halfw;      /* mm */
} Station;
#define MAX_STATIONS 48
int body_stations(const BodyDef *b, Station out[MAX_STATIONS], int n);

/* Body point: local (x aft, y right, z up) -> design */
static inline V3 body_local_to_design(const Part *p, V3 l) {
    return v3(p->pos[0] + l.x, p->pos[1] + l.y, p->pos[2] + l.z);
}

/* Polygon helpers (2D, for PROFILE bodies and templates). */
double poly_area(const double *x, const double *y, int n); /* signed */
int poly_triangulate(const double *x, const double *y, int n, int (*tri)[3], int maxtri);

/* Mean aerodynamic chord of a surface (one side), mm, and its LE x/y (local). */
void surf_mac(const SurfaceDef *s, double *mac, double *mac_le_x, double *mac_y);

#endif
