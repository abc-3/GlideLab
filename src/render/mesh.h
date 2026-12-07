/*
 * mesh.h - triangle meshes generated from the design geometry.
 *
 * Meshes are built per SimPart in the assembly frame (body axes, metres),
 * using the same geometry code as the physics, so what you see is what is
 * simulated and what the build plans describe.
 */
#ifndef MESH_H
#define MESH_H

#include "raster.h"
#include "../engine/assembly.h"

typedef struct {
    F3 p[3];       /* assembly frame */
    F3 n;          /* face normal */
    uint32_t color;
    short part;    /* sim part */
    unsigned char two_sided;
} MTri;

typedef struct {
    int ntri, cap;
    MTri *tri;
    int first[MAX_SP], count[MAX_SP];
} Mesh;

void mesh_init(Mesh *m);
void mesh_free(Mesh *m);
/* Build meshes for every SimPart of the assembly. */
void mesh_build(Mesh *m, const Design *d, const Assembly *as);

uint32_t material_color(const char *mat_id);
uint32_t part_color(const Part *p, int secondary);

#endif
