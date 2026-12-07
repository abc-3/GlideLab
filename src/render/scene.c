/*
 * scene.c - see scene.h
 */
#include "scene.h"
#include "font.h"
#include "../engine/geometry.h"
#include "../engine/materials.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <pthread.h>

#ifdef GLIDERLAB_RAYLIB
#define Camera RaylibCamera
#define Mesh RaylibMesh
#define Material RaylibMaterial
#include "raylib.h"
#undef Material
#undef Mesh
#undef Camera
#include "rlgl.h"
#include "raymath.h"

static void gpu_scene_begin(const Camera *cam) {
    F3 f = f3(cam->view.m[2][0], cam->view.m[2][1], cam->view.m[2][2]);
    F3 u = f3(cam->view.m[1][0], cam->view.m[1][1], cam->view.m[1][2]);
    Camera3D rc = {
        .position = {cam->eye.x, cam->eye.y, cam->eye.z},
        .target = {cam->eye.x + f.x, cam->eye.y + f.y, cam->eye.z + f.z},
        .up = {u.x, u.y, u.z},
        .fovy = cam->ortho ? cam->ortho_scale * 2.0f : cam->fov_y * RAD2DEG,
        .projection = cam->ortho ? CAMERA_ORTHOGRAPHIC : CAMERA_PERSPECTIVE,
    };
    BeginMode3D(rc);
    float aspect = (float)cam->vw / (float)(cam->vh > 0 ? cam->vh : 1);
    float near = cam->znear > 0 ? cam->znear : 0.01f;
    float far = cam->zfar > near ? cam->zfar : 10000.0f;
    Matrix projection = cam->ortho
                            ? MatrixOrtho(-cam->ortho_scale * aspect, cam->ortho_scale * aspect, -cam->ortho_scale,
                                          cam->ortho_scale, near, far)
                            : MatrixPerspective(cam->fov_y, aspect, near, far);
    rlSetMatrixProjection(projection);
    float sx = (float)GetRenderWidth() / (float)GetScreenWidth();
    float sy = (float)GetRenderHeight() / (float)GetScreenHeight();
    rlViewport((int)(cam->vx * sx), (int)((GetScreenHeight() - cam->vy - cam->vh) * sy),
               (int)(cam->vw * sx), (int)(cam->vh * sy));
}

static void gpu_scene_end(void) {
    EndMode3D();
    rlViewport(0, 0, GetRenderWidth(), GetRenderHeight());
}

static void gpu_ground_plane(Framebuffer *fb, const Camera *cam, float x0, float x1, float z0, float z1,
                             uint32_t color) {
    RVert a = {f3(x0, -1200, z0), color}, b = {f3(x1, -1200, z1), color};
    RVert c = {f3(x1, 1200, z1), color}, d = {f3(x0, 1200, z0), color};
    raster_triangle(fb, cam, &a, &b, &c, RF_DEPTH_TEST | RF_DEPTH_WRITE, 255, -1);
    raster_triangle(fb, cam, &a, &c, &d, RF_DEPTH_TEST | RF_DEPTH_WRITE, 255, -1);
}
#endif

void scene_opts_default(SceneOpts *o) {
    memset(o, 0, sizeof *o);
    o->ground = GROUND_FIELD;
    o->sun = f3(-0.38f, -0.30f, 0.875f);
    o->highlight_part = -1;
    o->highlight_dpart = -1;
    o->target_r = 1.0;
}

static inline float hash2(int x, int y) {
    unsigned int h = (unsigned int)x * 374761393u + (unsigned int)y * 668265263u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return ((h ^ (h >> 16)) & 0xFFFF) / 65535.0f;
}

static inline float line_cov(float v, float spacing, float footprint) {
    float f = v / spacing;
    float d = fabsf(f - floorf(f + 0.5f)) * spacing;
    float w = footprint * 0.9f;
    if (w < 0.02f) w = 0.02f;
    float c = 1.0f - d / w;
    return c < 0 ? 0 : (c > 1 ? 1 : c) * (footprint > spacing * 0.25f ? 0.0f : 1.0f);
}

static uint32_t ground_color(const SceneOpts *o, float X, float Y, float t, float foot, float slope) {
    uint32_t c;
    if (o->ground == GROUND_GYM) {
        int plank = (int)floorf(Y / 0.12f);
        float h = hash2(plank, (int)floorf((X + plank * 0.37f) / 2.4f));
        c = rgb(196 + (int)(h * 22), 150 + (int)(h * 18), 96 + (int)(h * 12));
        /* court lines */
        float lc = 0;
        if (fabsf(X - 14) < 0.03f + foot || fabsf(fabsf(Y) - 7.5f) < 0.03f + foot) lc = 1;
        float r = sqrtf((X - 14) * (X - 14) + Y * Y);
        if (fabsf(r - 1.8f) < 0.03f + foot) lc = 1;
        if (lc > 0) c = mix(c, 0xF4F4F4, 0.85f);
    } else {
        int band = (int)floorf(X / 4.0f);
        float n = hash2((int)floorf(X * 2), (int)floorf(Y * 2));
        float k = 1.0f + ((band & 1) ? 0.06f : -0.04f) + (n - 0.5f) * 0.08f * (foot < 0.3f ? 1 : 0.3f);
        if (slope > 0) k *= 0.93f;
        c = shade(0x5C8E38, k);
        float g = fmaxf(line_cov(X, 10, foot), line_cov(Y, 10, foot));
        if (g > 0) c = mix(c, 0xB8D89A, 0.35f * g);
        float r0 = sqrtf(X * X + Y * Y);
        if (fabsf(r0 - 1.0f) < 0.04f + foot * 0.5f) c = mix(c, 0xFFFFFF, 0.8f);
    }
    if (o->show_target) {
        float r = sqrtf((X - (float)o->target_x) * (X - (float)o->target_x) + (Y - (float)o->target_y) * (Y - (float)o->target_y));
        float R = (float)o->target_r;
        if (r < R * 0.33f) c = mix(c, 0xE03030, 0.85f);
        else if (fabsf(r - R) < 0.05f + foot || fabsf(r - 2 * R) < 0.05f + foot || fabsf(r - 3 * R) < 0.05f + foot)
            c = mix(c, 0xFFFFFF, 0.9f);
    }
    if (o->ground != GROUND_GYM) {
        float fog = 1.0f - expf(-t / 420.0f);
        c = mix(c, 0xC9D9E6, fog);
    }
    return c;
}

static uint32_t sky_color(float el) {
    float k = el / 1.1f;
    if (k < 0) k = 0;
    if (k > 1) k = 1;
    k = sqrtf(k);
    return mix(0xDCE9F4, 0x3C78C4, k);
}

static void draw_box_room(Framebuffer *fb, const Camera *cam) {
    /* gym: walls & ceiling */
    const float x0 = -6, x1 = 34, y0 = -12, y1 = 12, h = 9;
    F3 c[8] = {f3(x0, y0, 0), f3(x1, y0, 0), f3(x1, y1, 0), f3(x0, y1, 0),
               f3(x0, y0, h), f3(x1, y0, h), f3(x1, y1, h), f3(x0, y1, h)};
    int quads[5][4] = {{0, 1, 5, 4}, {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}, {4, 5, 6, 7}};
    uint32_t cols[5] = {0xD8D4CC, 0xCFCBC2, 0xD8D4CC, 0xCFCBC2, 0xEDEBE6};
    for (int q = 0; q < 5; q++) {
        /* split walls into a lower painted band and upper wall */
        if (q < 4) {
            F3 a = c[quads[q][0]], b = c[quads[q][1]];
            float hb = 1.2f;
            for (int band = 0; band < 2; band++) {
                float z0 = band ? hb : 0, z1 = band ? h : hb;
                uint32_t col = band ? cols[q] : 0x4A6FA5;
                RVert v0 = {f3(a.x, a.y, z0), col}, v1 = {f3(b.x, b.y, z0), col}, v2 = {f3(b.x, b.y, z1), col},
                      v3_ = {f3(a.x, a.y, z1), col};
                raster_triangle(fb, cam, &v0, &v1, &v2, RF_DEPTH_TEST | RF_DEPTH_WRITE, 255, -1);
                raster_triangle(fb, cam, &v0, &v2, &v3_, RF_DEPTH_TEST | RF_DEPTH_WRITE, 255, -1);
            }
        } else {
            RVert v0 = {c[4], cols[q]}, v1 = {c[5], cols[q]}, v2 = {c[6], cols[q]}, v3_ = {c[7], cols[q]};
            raster_triangle(fb, cam, &v0, &v1, &v2, RF_DEPTH_TEST | RF_DEPTH_WRITE, 255, -1);
            raster_triangle(fb, cam, &v0, &v2, &v3_, RF_DEPTH_TEST | RF_DEPTH_WRITE, 255, -1);
        }
    }
    /* ceiling lights */
    for (int i = 0; i < 5; i++)
        for (int j = -1; j <= 1; j++) {
            float cx = x0 + 4 + i * 8, cy = j * 7.0f, zz = h - 0.02f;
            RVert a = {f3(cx - 0.8f, cy - 0.3f, zz), 0xFFFFF4}, b = {f3(cx + 0.8f, cy - 0.3f, zz), 0xFFFFF4},
                  cc = {f3(cx + 0.8f, cy + 0.3f, zz), 0xFFFFF4}, d = {f3(cx - 0.8f, cy + 0.3f, zz), 0xFFFFF4};
            raster_triangle(fb, cam, &a, &b, &cc, RF_DEPTH_TEST | RF_DEPTH_WRITE | RF_DEPTH_BIAS, 255, -1);
            raster_triangle(fb, cam, &a, &cc, &d, RF_DEPTH_TEST | RF_DEPTH_WRITE | RF_DEPTH_BIAS, 255, -1);
        }
}

static void draw_workbench(Framebuffer *fb, const Camera *cam, const SceneOpts *o) {
    /* studio background */
    draw_vgradient(fb, cam->vx, cam->vy, cam->vw, cam->vh, 0x3A4452, 0x1C222B);
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) gpu_scene_begin(cam);
#endif
    float z = (float)o->bench_z;
    const float E = 1.2f;
    uint32_t mat = 0x2E6A50;
    RVert a = {f3(-E, -E, z), mat}, b = {f3(E, -E, z), mat}, c = {f3(E, E, z), mat}, d = {f3(-E, E, z), mat};
    raster_triangle(fb, cam, &a, &b, &c, RF_DEPTH_TEST | RF_DEPTH_WRITE, 255, -1);
    raster_triangle(fb, cam, &a, &c, &d, RF_DEPTH_TEST | RF_DEPTH_WRITE, 255, -1);
    /* pick the finest grid that stays legible at this zoom (cutting-mat look) */
    float spp = 1.0f; /* metres per pixel near the centre */
    {
        float sx0, sy0, sx1, sy1, dw;
        F3 cc = f3((float)o->bench_cx, (float)o->bench_cy, z);
        if (camera_project(cam, cc, &sx0, &sy0, &dw) && camera_project(cam, f3(cc.x + 0.1f, cc.y, z), &sx1, &sy1, &dw)) {
            float dpx = hypotf(sx1 - sx0, sy1 - sy0);
            if (dpx > 0.1f) spp = 0.1f / dpx;
        }
    }
    int fine = spp < 0.0025f ? 1 : (spp < 0.006f ? 5 : 10);
    for (int i = -120; i <= 120; i++) {
        if (i % fine) continue;
        float v = i * 0.01f;
        uint32_t col = (i % 10 == 0) ? 0x79BC9B : ((i % 5 == 0) ? 0x4F9376 : 0x3F8064);
        if (i == 0) col = 0xD8F0E2;
        const int NSEG = 24;
        for (int sgi = 0; sgi < NSEG; sgi++) {
            float s0 = -E + 2 * E * sgi / NSEG, s1 = -E + 2 * E * (sgi + 1) / NSEG;
            raster_line3d(fb, cam, f3(v, s0, z + 0.0002f), f3(v, s1, z + 0.0002f), col, 1);
            raster_line3d(fb, cam, f3(s0, v, z + 0.0002f), f3(s1, v, z + 0.0002f), col, 1);
        }
    }
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) gpu_scene_end();
#endif
}

static inline int ifloor(float x) {
    int i = (int)x;
    return i - (x < (float)i);
}
/* scale an RGB colour by k/256 (k up to 511), clamped per channel */
static inline uint32_t scale_rgb(uint32_t c, int k) {
    int r = (int)(((c >> 16) & 255) * (unsigned)k) >> 8, g = (int)(((c >> 8) & 255) * (unsigned)k) >> 8,
        b = (int)((c & 255) * (unsigned)k) >> 8;
    if (r > 255) r = 255;
    if (g > 255) g = 255;
    if (b > 255) b = 255;
    return ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
}
static inline unsigned ihash(int x, int y) {
    unsigned h = (unsigned)x * 374761393u + (unsigned)y * 668265263u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return h ^ (h >> 16);
}

/* fast flat-ground scanline: t (distance), footprint and fog are constant along the row */
static void ground_row_flat(const SceneOpts *o, uint32_t *prow, float *zrow, int16_t *irow, int x0, int n, float X,
                            float Y, float dX, float dY, float t, float foot) {
    const float iz = 1.0f / t;
    const int gym = o->ground == GROUND_GYM;
    const int fog_a = gym ? 0 : (int)(255.0f * (1.0f - expf(-t / 420.0f)));
    const int lines = foot < 2.5f;
    const float lw = fmaxf(foot * 0.9f, 0.02f);
    const int namp = foot < 0.3f ? 20 : 6; /* noise amplitude in 1/256 units */
    /* precomputed band colours (with fog applied later) */
    const uint32_t base = 0x5C8E38;
    const uint32_t light = scale_rgb(base, 256 + 15), dark = scale_rgb(base, 256 - 10);
    float ymin = fminf(Y, Y + dY * n), ymax = fmaxf(Y, Y + dY * n);
    float xmin = fminf(X, X + dX * n), xmax = fmaxf(X, X + dX * n);
    int near_origin = !gym && ymin < 1.2f && ymax > -1.2f && xmin < 1.2f && xmax > -1.2f;
    float tx = (float)o->target_x, ty = (float)o->target_y, TR = (float)o->target_r * 3.2f;
    int near_target = o->show_target && ymin < ty + TR && ymax > ty - TR && xmin < tx + TR && xmax > tx - TR;
    int check_lines = lines;
    /* rows that are nowhere near a grid line can skip the test entirely */
    if (lines && fabsf(dY) < 1e-6f) {
        float fy = Y * 0.1f;
        float dy = fabsf(fy - floorf(fy + 0.5f)) * 10.0f;
        if (dy >= lw && fabsf(dX) * n < 10.0f && ifloor(xmin * 0.1f) == ifloor(xmax * 0.1f)) check_lines = 0;
    }
    const int step = foot < 0.05f ? 1 : 2; /* far away the texture is smoother than a pixel pair */
    for (int i = 0; i < n; i += step, X += dX * step, Y += dY * step) {
        uint32_t c;
        if (gym) {
            int plank = ifloor(Y * (1.0f / 0.12f));
            unsigned h = ihash(plank, ifloor((X + plank * 0.37f) * (1.0f / 2.4f))) & 255;
            c = rgb(196 + (int)(h * 22 >> 8), 150 + (int)(h * 18 >> 8), 96 + (int)(h * 12 >> 8));
            if (fabsf(X - 14) < 0.03f + foot || fabsf(fabsf(Y) - 7.5f) < 0.03f + foot) c = blend(c, 0xF4F4F4, 216);
        } else {
            int band = ifloor(X * 0.25f);
            int nz = (int)(ihash(ifloor(X * 2), ifloor(Y * 2)) & 255) - 128;
            c = scale_rgb((band & 1) ? light : dark, 256 + ((nz * namp) >> 7));
            if (check_lines) {
                float fx = X * 0.1f, fy = Y * 0.1f;
                float dx = fabsf(fx - (float)ifloor(fx + 0.5f)) * 10.0f, dy = fabsf(fy - (float)ifloor(fy + 0.5f)) * 10.0f;
                float d = dx < dy ? dx : dy;
                if (d < lw) c = blend(c, 0xB8D89A, (int)(90.0f * (1.0f - d / lw)));
            }
            if (near_origin) {
                float r2 = X * X + Y * Y;
                if (r2 > 0.8f && r2 < 1.2f && fabsf(sqrtf(r2) - 1.0f) < 0.04f + foot * 0.5f) c = blend(c, 0xFFFFFF, 204);
            }
        }
        if (near_target) {
            float r = sqrtf((X - tx) * (X - tx) + (Y - ty) * (Y - ty));
            float R = (float)o->target_r;
            if (r < R * 0.33f) c = blend(c, 0xE03030, 216);
            else if (fabsf(r - R) < 0.05f + foot || fabsf(r - 2 * R) < 0.05f + foot || fabsf(r - 3 * R) < 0.05f + foot)
                c = blend(c, 0xFFFFFF, 230);
        }
        if (fog_a) c = blend(c, 0xC9D9E6, fog_a);
        prow[x0 + i] = c;
        zrow[x0 + i] = iz;
        irow[x0 + i] = -1;
        if (step == 2 && i + 1 < n) {
            prow[x0 + i + 1] = c;
            zrow[x0 + i + 1] = iz;
            irow[x0 + i + 1] = -1;
        }
    }
}

typedef struct {
    Framebuffer *fb;
    const Camera *cam;
    const SceneOpts *o;
    int ya, yb;
} EnvJob;

static void env_rows(const EnvJob *job) {
    Framebuffer *fb = job->fb;
    const Camera *cam = job->cam;
    const SceneOpts *o = job->o;
    F3 r = f3(cam->view.m[0][0], cam->view.m[0][1], cam->view.m[0][2]);
    F3 u = f3(cam->view.m[1][0], cam->view.m[1][1], cam->view.m[1][2]);
    F3 f = f3(cam->view.m[2][0], cam->view.m[2][1], cam->view.m[2][2]);
    float sx = 1.0f / cam->proj.m[0][0], sy = 1.0f / cam->proj.m[1][1];
    float pix = 2.0f * sy / cam->vh;
    int x0 = cam->vx > fb->cx0 ? cam->vx : fb->cx0, x1 = cam->vx + cam->vw < fb->cx1 ? cam->vx + cam->vw : fb->cx1;
    float ex = cam->eye.x, ey = cam->eye.y, ez = cam->eye.z;
    int n = x1 - x0;
    if (n <= 0) return;
    int y0 = job->ya, y1 = job->yb;
    for (int y = y0; y < y1; y++) {
        float hy = (0.5f - (y + 0.5f - cam->vy) / cam->vh) * 2 * sy;
        float hxl = ((x0 + 0.5f - cam->vx) / cam->vw - 0.5f) * 2 * sx;
        float hxr = ((x1 - 0.5f - cam->vx) / cam->vw - 0.5f) * 2 * sx;
        F3 dl = f3(f.x + r.x * hxl + u.x * hy, f.y + r.y * hxl + u.y * hy, f.z + r.z * hxl + u.z * hy);
        F3 dr = f3(f.x + r.x * hxr + u.x * hy, f.y + r.y * hxr + u.y * hy, f.z + r.z * hxr + u.z * hy);
        uint32_t *prow = &fb->px[y * fb->w];
        float *zrow = &fb->z[y * fb->w];
        int16_t *irow = &fb->id[y * fb->w];
        float inv = n > 1 ? 1.0f / (n - 1) : 0;
        /* orthographic (map / plan views): parallel rays from per-pixel origins */
        if (cam->ortho) {
            float hxl2 = ((x0 + 0.5f - cam->vx) / cam->vw - 0.5f) * 2 / cam->proj.m[0][0];
            float hxr2 = ((x1 - 0.5f - cam->vx) / cam->vw - 0.5f) * 2 / cam->proj.m[0][0];
            float hy2 = (0.5f - (y + 0.5f - cam->vy) / cam->vh) * 2 / cam->proj.m[1][1];
            F3 ol = f3(ex + r.x * hxl2 + u.x * hy2, ey + r.y * hxl2 + u.y * hy2, ez + r.z * hxl2 + u.z * hy2);
            F3 orr = f3(ex + r.x * hxr2 + u.x * hy2, ey + r.y * hxr2 + u.y * hy2, ez + r.z * hxr2 + u.z * hy2);
            if (f.z < -1e-3f && o->ground != GROUND_HILL) {
                float tl = -ol.z / f.z, tr = -orr.z / f.z;
                float X = ol.x + f.x * tl, Y = ol.y + f.y * tl;
                float Xr = orr.x + f.x * tr, Yr = orr.y + f.y * tr;
                float foot = (float)(fabs(Xr - X) + fabs(Yr - Y)) * inv;
                SceneOpts oo = *o;
                oo.ground = o->ground == GROUND_GYM ? GROUND_GYM : GROUND_FIELD;
                /* no distance haze on a map: pass a short distance for the fog, keep the true depth */
                ground_row_flat(&oo, prow, zrow, irow, x0, n, X, Y, (Xr - X) * inv, (Yr - Y) * inv, 1.0f, foot);
                float iz = 1.0f / fmaxf(tl, 1e-3f);
                for (int x = x0; x < x1; x++) zrow[x] = iz;
                continue;
            }
        }
        /* fast paths: whole row is flat ground, or whole row is sky */
        int flat_ok = o->ground != GROUND_HILL && !cam->ortho;
        if (flat_ok && dl.z < -1e-5f && dr.z < -1e-5f && fabsf(dl.z - dr.z) < 1e-6f) {
            float t = -ez / dl.z;
            if (t < 5000) {
                float len = sqrtf(dl.x * dl.x + dl.y * dl.y + dl.z * dl.z);
                float foot = t * len * pix / fmaxf(fabsf(dl.z) / len, 0.05f);
                float X = ex + dl.x * t, Y = ey + dl.y * t;
                float dX = (dr.x - dl.x) * t * inv, dY = (dr.y - dl.y) * t * inv;
                ground_row_flat(o, prow, zrow, irow, x0, n, X, Y, dX, dY, t, foot);
                continue;
            }
        }
        if (dl.z >= 0 && dr.z >= 0 && o->ground != GROUND_HILL) {
            float dx = 0.5f * (dl.x + dr.x), dy = 0.5f * (dl.y + dr.y), dz = 0.5f * (dl.z + dr.z);
            float len = sqrtf(dx * dx + dy * dy + dz * dz);
            uint32_t c = o->ground == GROUND_GYM ? 0xD8D4CC : sky_color(asinf(fmaxf(-1, fminf(1, dz / len))));
            for (int x = x0; x < x1; x++) {
                prow[x] = c;
                zrow[x] = 0;
                irow[x] = -3;
            }
            continue;
        }
        /* general per-pixel path (horizon rows, hill, ortho) */
        for (int x = x0; x < x1; x++) {
            float tt = (float)(x - x0) * inv;
            float dx = dl.x + (dr.x - dl.x) * tt, dy = dl.y + (dr.y - dl.y) * tt, dz = dl.z + (dr.z - dl.z) * tt;
            float t = -1, slope = 0;
            if (dz < -1e-5f) {
                t = -ez / dz;
                if (o->ground == GROUND_HILL) {
                    float hx = ex + dx * t;
                    if (hx > 2.0f) {
                        const float s = 0.2493f; /* tan(14 deg) */
                        float den = dx * s + dz;
                        float t2 = den < 0 ? -((ex - 2.0f) * s + ez) / den : -1;
                        t = t2;
                        slope = 1;
                    }
                }
            } else if (o->ground == GROUND_HILL && dx > 0) {
                const float s = 0.2493f;
                float den = dx * s + dz;
                if (den < 0) {
                    t = -((ex - 2.0f) * s + ez) / den;
                    slope = 1;
                }
            }
            if (t > 0 && t < 5000) {
                float X = ex + dx * t, Y = ey + dy * t;
                float len = sqrtf(dx * dx + dy * dy + dz * dz);
                float foot = t * len * pix / fmaxf(fabsf(dz) / len, 0.05f);
                prow[x] = ground_color(o, X, Y, t, foot, slope);
                zrow[x] = 1.0f / t; /* view depth along f equals t (d . f == 1) */
                irow[x] = -1;
            } else {
                float len = sqrtf(dx * dx + dy * dy + dz * dz);
                float el = asinf(fmaxf(-1, fminf(1, dz / len)));
                prow[x] = o->ground == GROUND_GYM ? 0xD8D4CC : sky_color(el);
                zrow[x] = 0;
                irow[x] = -3;
            }
        }
    }
}

static void *env_thread(void *arg) {
    env_rows((const EnvJob *)arg);
    return NULL;
}

void scene_draw_environment(Framebuffer *fb, const Camera *cam, const SceneOpts *o) {
    if (o->ground == GROUND_WORKBENCH) {
        draw_workbench(fb, cam, o);
        return;
    }
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        BeginScissorMode(cam->vx, cam->vy, cam->vw, cam->vh);
        DrawRectangleGradientV(cam->vx, cam->vy, cam->vw, cam->vh,
                               o->ground == GROUND_GYM ? (Color){216, 212, 204, 255} : (Color){60, 120, 196, 255},
                               o->ground == GROUND_GYM ? (Color){216, 212, 204, 255} : (Color){220, 233, 244, 255});
        EndScissorMode();
    }
#endif
    F3 r = f3(cam->view.m[0][0], cam->view.m[0][1], cam->view.m[0][2]);
    F3 f = f3(cam->view.m[2][0], cam->view.m[2][1], cam->view.m[2][2]);
    float sx = 1.0f / cam->proj.m[0][0];
    int x0 = cam->vx > fb->cx0 ? cam->vx : fb->cx0, x1 = cam->vx + cam->vw < fb->cx1 ? cam->vx + cam->vw : fb->cx1;
    int y0 = cam->vy > fb->cy0 ? cam->vy : fb->cy0, y1 = cam->vy + cam->vh < fb->cy1 ? cam->vy + cam->vh : fb->cy1;
    float ex = cam->eye.x, ey = cam->eye.y;
    (void)ex;
    (void)ey;
    /* rows are independent: split them across a few threads */
    enum { NT = 4 };
    EnvJob jobs[NT];
    pthread_t th[NT];
    int started[NT] = {0};
    int rows = y1 - y0;
    for (int i = 0; i < NT; i++) {
        jobs[i].fb = fb;
        jobs[i].cam = cam;
        jobs[i].o = o;
        jobs[i].ya = y0 + rows * i / NT;
        jobs[i].yb = y0 + rows * (i + 1) / NT;
    }
    for (int i = 1; i < NT; i++) started[i] = pthread_create(&th[i], NULL, env_thread, &jobs[i]) == 0;
    env_rows(&jobs[0]);
    for (int i = 1; i < NT; i++) {
        if (started[i]) pthread_join(th[i], NULL);
        else env_rows(&jobs[i]);
    }
    if (o->ground == GROUND_GYM) {
#ifdef GLIDERLAB_RAYLIB
        if (fb->accelerated) {
            gpu_scene_begin(cam);
            gpu_ground_plane(fb, cam, -1200, 1200, 0, 0, 0xC7A66A);
            draw_box_room(fb, cam);
            gpu_scene_end();
            return;
        }
#endif
        draw_box_room(fb, cam);
        return;
    }
    /* distant treeline */
    const float D = 380.0f;
    for (int x = x0; x < x1; x++) {
        float hx = ((x + 0.5f - cam->vx) / cam->vw - 0.5f) * 2 * sx;
        F3 d = f3(f.x + r.x * hx, f.y + r.y * hx, f.z + r.z * hx);
        float az = atan2f(d.y, d.x);
        float hgt = 9 + 5 * sinf(az * 7.0f) * 0.5f + 4 * hash2((int)floorf(az * 60), 7) + 3 * sinf(az * 23.0f + 1.3f) * 0.5f;
        float px, pyt, pyb, dw;
        F3 top = f3(ex + D * cosf(az), ey + D * sinf(az), hgt);
        F3 base = f3(top.x, top.y, -2);
        if (!camera_project(cam, top, &px, &pyt, &dw)) continue;
        if (!camera_project(cam, base, &px, &pyb, &dw)) continue;
        int ya = (int)floorf(pyt), yb = (int)ceilf(pyb);
        if (ya < y0) ya = y0;
        if (yb > y1) yb = y1;
        float iz = 1.0f / D;
        for (int y = ya; y < yb; y++) {
            int k = y * fb->w + x;
            if (fb->z[k] > iz) continue;
            float shadev = 0.85f + 0.15f * hash2(x / 3, y / 3);
            fb->px[k] = mix(shade(0x35502E, shadev), 0xC9D9E6, 0.55f);
            fb->z[k] = iz;
            fb->id[k] = -3;
        }
    }
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        gpu_scene_begin(cam);
        if (o->ground == GROUND_HILL) {
            gpu_ground_plane(fb, cam, -1200, 2, 0, 0, 0x5C8E38);
            gpu_ground_plane(fb, cam, 2, 1200, 0, 0.2493f * 1198, 0x5C8E38);
        } else {
            gpu_ground_plane(fb, cam, -1200, 1200, 0, 0, 0x5C8E38);
        }
        for (int i = -12; i <= 12; i++) {
            float d = (float)i * 10.0f;
            uint32_t line = i == 0 ? 0xDCE8D0 : 0x7EA35F;
            raster_line3d(fb, cam, f3(d, -1200, 0.002f), f3(d, 1200, 0.002f), line, 0);
            raster_line3d(fb, cam, f3(-1200, d, 0.002f), f3(1200, d, 0.002f), line, 0);
        }
        raster_line3d(fb, cam, f3(-1200, -1200, 0.001f), f3(1200, -1200, 0.001f), 0x7EA35F, 0);
        for (int ring = 1; ring <= 3; ring++) {
            float radius = (float)(o->show_target ? o->target_r * ring : ring);
            float cx = (float)(o->show_target ? o->target_x : 0);
            float cy = (float)(o->show_target ? o->target_y : 0);
            F3 last = f3(cx + radius, cy, 0.003f);
            for (int i = 1; i <= 96; i++) {
                float a = (float)(2.0 * M_PI * i / 96.0);
                F3 next = f3(cx + radius * cosf(a), cy + radius * sinf(a), 0.003f);
                raster_line3d(fb, cam, last, next, o->show_target ? 0xF5F5F0 : 0xC4D8A7, 0);
                last = next;
            }
        }
        if (o->show_target) {
            F3 center = f3((float)o->target_x, (float)o->target_y, 0.004f);
            F3 previous = f3(center.x + (float)o->target_r * 0.33f, center.y, center.z);
            for (int i = 1; i <= 64; i++) {
                float angle = (float)(2.0 * M_PI * i / 64.0);
                F3 next = f3(center.x + (float)o->target_r * 0.33f * cosf(angle),
                             center.y + (float)o->target_r * 0.33f * sinf(angle), center.z);
                RVert a = {center, 0xE03030}, b = {previous, 0xE03030}, c = {next, 0xE03030};
                raster_triangle(fb, cam, &a, &b, &c, RF_DEPTH_TEST | RF_DEPTH_WRITE, 255, -1);
                previous = next;
            }
        }
        gpu_scene_end();
    }
#endif
}

static inline F3 rotm(const float R[3][3], F3 v) {
    return f3(R[0][0] * v.x + R[0][1] * v.y + R[0][2] * v.z, R[1][0] * v.x + R[1][1] * v.y + R[1][2] * v.z,
              R[2][0] * v.x + R[2][1] * v.y + R[2][2] * v.z);
}

static void pose_mat(const BodyPose *p, float R[3][3], F3 *t) {
    M3 m = m3_from_quat(p->q);
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) R[i][j] = (float)m.m[i][j];
    /* world = pos + R (x - cg) = R x + (pos - R cg) */
    V3 rc = m3_mulv(m, p->cg_asm);
    *t = f3((float)(p->pos.x - rc.x), (float)(p->pos.y - rc.y), (float)(p->pos.z - rc.z));
}

void scene_draw_meshes(Framebuffer *fb, const Camera *cam, const Mesh *m, const Assembly *as, const BodyPose *poses,
                       const int *part_body, const SceneOpts *o) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        gpu_scene_begin(cam);
        if (o->xray) {
            BeginBlendMode(BLEND_ALPHA);
            rlDisableDepthMask();
        }
    }
#endif
    F3 L = o->sun;
    if (o->headlight) {
        /* studio key light: from behind the camera, above and to the left */
        F3 f = f3(cam->view.m[2][0], cam->view.m[2][1], cam->view.m[2][2]);
        F3 r = f3(cam->view.m[0][0], cam->view.m[0][1], cam->view.m[0][2]);
        L = f3(-f.x + 0.30f * r.x, -f.y + 0.30f * r.y, -f.z + 0.30f * r.z + 0.45f);
        float l = sqrtf(L.x * L.x + L.y * L.y + L.z * L.z);
        L = f3(L.x / l, L.y / l, L.z / l);
    }
    for (int k = 0; k < as->nparts; k++) {
        const BodyPose *pp = &poses[part_body ? part_body[k] : 0];
        float R[3][3];
        F3 T;
        pose_mat(pp, R, &T);
        int hl = (o->highlight_part == k) || (o->highlight_dpart >= 0 && as->parts[k].dpart == o->highlight_dpart);
        for (int i = m->first[k]; i < m->first[k] + m->count[k]; i++) {
            const MTri *t = &m->tri[i];
            RVert v[3];
            for (int q = 0; q < 3; q++) {
                F3 p = rotm(R, t->p[q]);
                v[q].p = f3(p.x + T.x, p.y + T.y, p.z + T.z);
            }
            F3 n = rotm(R, t->n);
            F3 view = cam->ortho ? f3(-cam->view.m[2][0], -cam->view.m[2][1], -cam->view.m[2][2])
                                 : f3(cam->eye.x - v[0].p.x, cam->eye.y - v[0].p.y, cam->eye.z - v[0].p.z);
            float facing = n.x * view.x + n.y * view.y + n.z * view.z;
            if (facing < 0) {
                if (!t->two_sided && !o->xray) continue;
                n = f3(-n.x, -n.y, -n.z);
            }
            float diff = n.x * L.x + n.y * L.y + n.z * L.z;
            if (diff < 0) diff = 0;
            float fill = -(n.x * L.x + n.y * L.y) * 0.5f; /* soft fill light opposite the sun */
            if (fill < 0) fill = 0;
            float sky = 0.5f + 0.5f * n.z;
            float k_light = 0.42f + 0.50f * diff + 0.12f * sky + 0.12f * fill;
            uint32_t col = shade(t->color, k_light > 1.08f ? 1.08f : k_light);
            if (hl) col = mix(col, 0x2E9BFF, 0.38f);
            v[0].c = v[1].c = v[2].c = col;
            int flags = RF_DEPTH_TEST | RF_DEPTH_WRITE | (o->write_ids ? RF_ID : 0);
            if (o->xray) flags = RF_DEPTH_TEST | RF_BLEND | (o->write_ids ? RF_ID : 0);
            raster_triangle(fb, cam, &v[0], &v[1], &v[2], flags, o->xray ? 120 : 255, k);
        }
    }
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        if (o->xray) {
            rlEnableDepthMask();
            EndBlendMode();
        }
        gpu_scene_end();
    }
#endif
}

void scene_draw_shadows(Framebuffer *fb, const Camera *cam, const Mesh *m, const Assembly *as, const BodyPose *poses,
                        const int *part_body, const SceneOpts *o, double (*ground)(double x, double y)) {
    F3 L = o->sun;
    if (L.z < 0.1f) return;
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        gpu_scene_begin(cam);
        BeginBlendMode(BLEND_ALPHA);
        rlDisableDepthMask();
    }
#endif
    for (int k = 0; k < as->nparts; k++) {
        const BodyPose *pp = &poses[part_body ? part_body[k] : 0];
        float R[3][3];
        F3 T;
        pose_mat(pp, R, &T);
        /* fade the shadow with height */
        F3 c = f3((float)pp->pos.x, (float)pp->pos.y, (float)pp->pos.z);
        float g0 = ground ? (float)ground(c.x, c.y) : 0;
        float hgt = c.z - g0;
        int alpha = (int)(110 * expf(-hgt / 25.0f));
        if (alpha < 12) continue;
        for (int i = m->first[k]; i < m->first[k] + m->count[k]; i++) {
            const MTri *t = &m->tri[i];
            RVert v[3];
            for (int q = 0; q < 3; q++) {
                F3 p = rotm(R, t->p[q]);
                p = f3(p.x + T.x, p.y + T.y, p.z + T.z);
                float g = ground ? (float)ground(p.x, p.y) : 0;
                float s = (p.z - g) / L.z;
                v[q].p = f3(p.x - L.x * s, p.y - L.y * s, g + 0.002f);
                v[q].c = 0;
            }
            raster_triangle(fb, cam, &v[0], &v[1], &v[2], RF_DEPTH_TEST | RF_DEPTH_BIAS | RF_SHADOW, alpha, -2);
        }
    }
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        rlEnableDepthMask();
        EndBlendMode();
        gpu_scene_end();
    }
#endif
}

void scene_draw_polyline(Framebuffer *fb, const Camera *cam, const F3 *pts, int n, uint32_t col) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) gpu_scene_begin(cam);
#endif
    for (int i = 0; i + 1 < n; i++) raster_line3d(fb, cam, pts[i], pts[i + 1], col, 1);
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) gpu_scene_end();
#endif
}

/* ------------------------------------------------------------ preview */
void scene_render_design(Framebuffer *fb, const Design *d, float yaw, float pitch) {
    Assembly *as = calloc(1, sizeof(Assembly));
    Mesh mesh;
    mesh_init(&mesh);
    if (!as) return;
    assembly_build(as, d, NULL);
    mesh_build(&mesh, d, as);
    /* bounding box */
    V3 lo = v3(1e9, 1e9, 1e9), hi = v3(-1e9, -1e9, -1e9);
    for (int i = 0; i < mesh.ntri; i++)
        for (int q = 0; q < 3; q++) {
            F3 p = mesh.tri[i].p[q];
            lo = v3(fmin(lo.x, p.x), fmin(lo.y, p.y), fmin(lo.z, p.z));
            hi = v3(fmax(hi.x, p.x), fmax(hi.y, p.y), fmax(hi.z, p.z));
        }
    V3 ctr = v3_scale(v3_add(lo, hi), 0.5);
    double size = v3_len(v3_sub(hi, lo));
    Camera cam;
    memset(&cam, 0, sizeof cam);
    cam.fov_y = 0.7f;
    cam.znear = 0.01f;
    double dist = size * 1.25 + 0.1;
    F3 eye = f3((float)(ctr.x + dist * cos(pitch) * cos(yaw)), (float)(ctr.y + dist * cos(pitch) * sin(yaw)),
                (float)(ctr.z + dist * sin(pitch)));
    camera_setup(&cam, eye, f3((float)ctr.x, (float)ctr.y, (float)ctr.z), f3(0, 0, 1), 0, 0, fb->w, fb->h);
    fb_clear_depth(fb);
    SceneOpts o;
    scene_opts_default(&o);
    o.ground = GROUND_WORKBENCH;
    o.headlight = 1;
    o.bench_z = lo.z - 0.004;
    o.bench_cx = ctr.x;
    o.bench_cy = ctr.y;
    scene_draw_environment(fb, &cam, &o);
    BodyPose pose = {v3(0, 0, 0), quat_identity(), v3(0, 0, 0)};
    scene_draw_meshes(fb, &cam, &mesh, as, &pose, NULL, &o);
    text_draw(fb, 12, 10, d->name, 0xFFFFFF, FONT_LARGE);
    text_drawf(fb, 12, 36, 0xC8D4E0, FONT_NORMAL, "%d parts, %d joints, %.1f g", d->nparts, d->njoints,
               as->total_mass * 1e3);
    mesh_free(&mesh);
    free(as);
}

int scene_render_design_ppm(const Design *d, const char *path, int w, int h) {
    Framebuffer fb;
    if (!fb_init(&fb, w, h)) return 0;
    scene_render_design(&fb, d, (float)(35 * M_PI / 180), (float)(24 * M_PI / 180));
    int ok = fb_save_ppm(&fb, path);
    fb_free(&fb);
    return ok;
}
