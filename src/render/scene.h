/*
 * scene.h - 3D scene rendering: sky, ground / venue, glider meshes, shadows,
 * trails and markers.
 */
#ifndef SCENE_H
#define SCENE_H

#include "raster.h"
#include "mesh.h"
#include "../engine/sim.h"

typedef struct {
    V3 pos;     /* world position of the body CG */
    Quat q;     /* body -> world */
    V3 cg_asm;  /* body CG in assembly coordinates */
} BodyPose;

typedef enum { GROUND_FIELD = 0, GROUND_GYM, GROUND_HILL, GROUND_WORKBENCH } GroundKind;

typedef struct {
    GroundKind ground;
    double bench_z;      /* workbench height (assembly z, m) */
    double bench_cx, bench_cy; /* point of interest on the bench (for grid density) */
    int show_target;
    double target_x, target_y, target_r;
    F3 sun;              /* unit vector toward the sun */
    int highlight_part;  /* sim part to tint (-1 none) */
    int highlight_dpart; /* design part to tint (-1 none) */
    int xray;            /* draw meshes semi-transparent */
    int write_ids;       /* write sim part ids for picking */
    int headlight;       /* light from the camera (workshop) instead of the sun */
} SceneOpts;

void scene_opts_default(SceneOpts *o);

void scene_draw_environment(Framebuffer *fb, const Camera *cam, const SceneOpts *o);
/* Draw meshes.  part_body maps sim part -> pose index. */
void scene_draw_meshes(Framebuffer *fb, const Camera *cam, const Mesh *m, const Assembly *as, const BodyPose *poses,
                       const int *part_body, const SceneOpts *o);
void scene_draw_shadows(Framebuffer *fb, const Camera *cam, const Mesh *m, const Assembly *as, const BodyPose *poses,
                        const int *part_body, const SceneOpts *o, double (*ground)(double x, double y));
void scene_draw_polyline(Framebuffer *fb, const Camera *cam, const F3 *pts, int n, uint32_t col);

static inline F3 pose_apply(const BodyPose *p, V3 asm_pt) {
    V3 w = v3_add(p->pos, quat_rotate(p->q, v3_sub(asm_pt, p->cg_asm)));
    return f3((float)w.x, (float)w.y, (float)w.z);
}

/* Offscreen preview of a design (used by the CLI). */
int scene_render_design_ppm(const Design *d, const char *path, int w, int h);
void scene_render_design(Framebuffer *fb, const Design *d, float yaw, float pitch);

#endif
