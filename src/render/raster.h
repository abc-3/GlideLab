/*
 * raster.h - framebuffer, depth and pick-ID buffers, projection math, and
 * shared drawing primitives. Desktop drawing uses raylib; headless and CLI
 * builds retain the software rasterizer.
 *
 * Pixels are 0x00RRGGBB.  Depth is stored as 1/w (larger = nearer) so the
 * buffer clears to 0 and depth interpolates linearly in screen space.
 */
#ifndef RASTER_H
#define RASTER_H

#include <stdint.h>

typedef struct { float x, y, z; } F3;
typedef struct { float m[4][4]; } M4;

static inline F3 f3(float x, float y, float z) { F3 r = {x, y, z}; return r; }

typedef struct {
    int w, h;
    uint32_t *px;
    float *z;
    int16_t *id;   /* pick id per pixel (-1 = none) */
    int cx0, cy0, cx1, cy1; /* 2D clip rectangle (inclusive-exclusive) */
    int accelerated; /* route interactive drawing through raylib when enabled */
} Framebuffer;

int fb_init(Framebuffer *fb, int w, int h);
void fb_free(Framebuffer *fb);
void fb_clear(Framebuffer *fb, uint32_t color);
void fb_clear_depth(Framebuffer *fb);
void fb_set_clip(Framebuffer *fb, int x0, int y0, int x1, int y1);
void fb_reset_clip(Framebuffer *fb);
int fb_save_ppm(const Framebuffer *fb, const char *path);

/* colours */
static inline uint32_t rgb(int r, int g, int b) {
    r = r < 0 ? 0 : (r > 255 ? 255 : r);
    g = g < 0 ? 0 : (g > 255 ? 255 : g);
    b = b < 0 ? 0 : (b > 255 ? 255 : b);
    return ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
}
static inline uint32_t blend(uint32_t dst, uint32_t src, int a /*0..255*/) {
    uint32_t rb = ((src & 0xFF00FF) * (uint32_t)a + (dst & 0xFF00FF) * (uint32_t)(255 - a)) >> 8;
    uint32_t g = ((src & 0x00FF00) * (uint32_t)a + (dst & 0x00FF00) * (uint32_t)(255 - a)) >> 8;
    return (rb & 0xFF00FF) | (g & 0x00FF00);
}
static inline uint32_t shade(uint32_t c, float k) {
    int r = (int)(((c >> 16) & 255) * k), g = (int)(((c >> 8) & 255) * k), b = (int)((c & 255) * k);
    return rgb(r, g, b);
}
static inline uint32_t mix(uint32_t a, uint32_t b, float t) {
    int ia = (int)(t * 255.0f + 0.5f);
    if (ia < 0) ia = 0;
    if (ia > 255) ia = 255;
    return blend(a, b, ia);
}

/* ---- 2D ---- */
void draw_fill_rect(Framebuffer *fb, int x, int y, int w, int h, uint32_t c);
void draw_blend_rect(Framebuffer *fb, int x, int y, int w, int h, uint32_t c, int alpha);
void draw_rect(Framebuffer *fb, int x, int y, int w, int h, uint32_t c);
void draw_vgradient(Framebuffer *fb, int x, int y, int w, int h, uint32_t top, uint32_t bottom);
void draw_line(Framebuffer *fb, float x0, float y0, float x1, float y1, uint32_t c);     /* anti-aliased */
void draw_thick_line(Framebuffer *fb, float x0, float y0, float x1, float y1, float width, uint32_t c);
void draw_circle(Framebuffer *fb, float cx, float cy, float r, uint32_t c);
void draw_fill_circle(Framebuffer *fb, float cx, float cy, float r, uint32_t c, int alpha);
void draw_fill_tri2d(Framebuffer *fb, float x0, float y0, float x1, float y1, float x2, float y2, uint32_t c, int alpha);
void draw_round_rect(Framebuffer *fb, int x, int y, int w, int h, int r, uint32_t c, int alpha);

/* ---- 3D ---- */
typedef struct {
    M4 view;      /* world -> camera (camera looks down +z, y down? no: y up, x right) */
    M4 proj;      /* camera -> clip */
    M4 vp;        /* proj * view */
    F3 eye;
    int ortho;
    float ortho_scale;
    float fov_y;  /* radians */
    float znear, zfar;
    int vx, vy, vw, vh; /* viewport */
} Camera;

M4 m4_identity(void);
M4 m4_mul(M4 a, M4 b);
M4 m4_lookat(F3 eye, F3 target, F3 up);
M4 m4_perspective(float fovy, float aspect, float znear, float zfar);
M4 m4_ortho(float half_w, float half_h, float znear, float zfar);
void camera_setup(Camera *c, F3 eye, F3 target, F3 up, int vx, int vy, int vw, int vh);
/* project world point: returns 0 if behind the camera */
int camera_project(const Camera *c, F3 p, float *sx, float *sy, float *depth_w);
/* world-space ray through screen pixel */
void camera_ray(const Camera *c, float sx, float sy, F3 *origin, F3 *dir);

typedef struct {
    F3 p;       /* world position */
    uint32_t c; /* colour */
} RVert;

enum {
    RF_DEPTH_TEST = 1,
    RF_DEPTH_WRITE = 2,
    RF_BLEND = 4,      /* alpha blend with 'alpha' */
    RF_GOURAUD = 8,    /* interpolate vertex colours */
    RF_ID = 16,        /* write pick id */
    RF_DEPTH_BIAS = 32, /* slightly closer (decals / outlines) */
    RF_SHADOW = 64      /* darken ground pixels (id == -1) once, marking them id -2 */
};

void raster_triangle(Framebuffer *fb, const Camera *cam, const RVert *a, const RVert *b, const RVert *c, int flags,
                     int alpha, int id);
void raster_line3d(Framebuffer *fb, const Camera *cam, F3 a, F3 b, uint32_t col, int depth_test);

#endif
