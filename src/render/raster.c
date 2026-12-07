/*
 * raster.c - see raster.h
 */
#include "raster.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <math.h>

#ifdef GLIDERLAB_RAYLIB
#define Camera RaylibCamera
#include "raylib.h"
#undef Camera
#include "rlgl.h"
#include "raymath.h"

static Color gpu_color(uint32_t c, int alpha) {
    return (Color){(unsigned char)(c >> 16), (unsigned char)(c >> 8), (unsigned char)c,
                   (unsigned char)(alpha < 0 ? 0 : (alpha > 255 ? 255 : alpha))};
}

static int gpu_clip_begin(const Framebuffer *fb) {
    int x0 = fb->cx0 < 0 ? 0 : fb->cx0;
    int y0 = fb->cy0 < 0 ? 0 : fb->cy0;
    int x1 = fb->cx1 > GetScreenWidth() ? GetScreenWidth() : fb->cx1;
    int y1 = fb->cy1 > GetScreenHeight() ? GetScreenHeight() : fb->cy1;
    if (x1 <= x0 || y1 <= y0) return 0;
    BeginScissorMode(x0, y0, x1 - x0, y1 - y0);
    return 1;
}

#endif

/* ------------------------------------------------------------ framebuffer */
int fb_init(Framebuffer *fb, int w, int h) {
    memset(fb, 0, sizeof *fb);
    fb->w = w;
    fb->h = h;
    fb->px = malloc((size_t)w * h * sizeof(uint32_t));
    fb->z = malloc((size_t)w * h * sizeof(float));
    fb->id = malloc((size_t)w * h * sizeof(int16_t));
    fb_reset_clip(fb);
    return fb->px && fb->z && fb->id;
}

void fb_free(Framebuffer *fb) {
    free(fb->px);
    free(fb->z);
    free(fb->id);
    memset(fb, 0, sizeof *fb);
}

void fb_clear(Framebuffer *fb, uint32_t c) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) ClearBackground(gpu_color(c, 255));
#endif
    size_t n = (size_t)fb->w * fb->h;
    for (size_t i = 0; i < n; i++) fb->px[i] = c;
}

void fb_clear_depth(Framebuffer *fb) {
    size_t n = (size_t)fb->w * fb->h;
    memset(fb->z, 0, n * sizeof(float));
    memset(fb->id, 0xFF, n * sizeof(int16_t));
}

void fb_set_clip(Framebuffer *fb, int x0, int y0, int x1, int y1) {
    fb->cx0 = x0 < 0 ? 0 : x0;
    fb->cy0 = y0 < 0 ? 0 : y0;
    fb->cx1 = x1 > fb->w ? fb->w : x1;
    fb->cy1 = y1 > fb->h ? fb->h : y1;
}

void fb_reset_clip(Framebuffer *fb) { fb_set_clip(fb, 0, 0, fb->w, fb->h); }

int fb_save_ppm(const Framebuffer *fb, const char *path) {
    FILE *f = fopen(path, "wb");
    if (!f) return 0;
    fprintf(f, "P6\n%d %d\n255\n", fb->w, fb->h);
    unsigned char *row = malloc((size_t)fb->w * 3);
    for (int y = 0; y < fb->h; y++) {
        for (int x = 0; x < fb->w; x++) {
            uint32_t c = fb->px[y * fb->w + x];
            row[x * 3] = (c >> 16) & 255;
            row[x * 3 + 1] = (c >> 8) & 255;
            row[x * 3 + 2] = c & 255;
        }
        fwrite(row, 1, (size_t)fb->w * 3, f);
    }
    free(row);
    fclose(f);
    return 1;
}

/* ------------------------------------------------------------ 2D */
static inline void putb(Framebuffer *fb, int x, int y, uint32_t c, int a) {
    if (x < fb->cx0 || y < fb->cy0 || x >= fb->cx1 || y >= fb->cy1 || a <= 0) return;
    uint32_t *p = &fb->px[y * fb->w + x];
    *p = a >= 255 ? c : blend(*p, c, a);
}

void draw_fill_rect(Framebuffer *fb, int x, int y, int w, int h, uint32_t c) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        if (w > 0 && h > 0 && gpu_clip_begin(fb)) {
            DrawRectangle(x, y, w, h, gpu_color(c, 255));
            EndScissorMode();
        }
        return;
    }
#endif
    int x0 = x < fb->cx0 ? fb->cx0 : x, y0 = y < fb->cy0 ? fb->cy0 : y;
    int x1 = x + w > fb->cx1 ? fb->cx1 : x + w, y1 = y + h > fb->cy1 ? fb->cy1 : y + h;
    for (int yy = y0; yy < y1; yy++) {
        uint32_t *p = &fb->px[yy * fb->w];
        for (int xx = x0; xx < x1; xx++) p[xx] = c;
    }
}

void draw_blend_rect(Framebuffer *fb, int x, int y, int w, int h, uint32_t c, int a) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        if (w > 0 && h > 0 && gpu_clip_begin(fb)) {
            DrawRectangle(x, y, w, h, gpu_color(c, a));
            EndScissorMode();
        }
        return;
    }
#endif
    int x0 = x < fb->cx0 ? fb->cx0 : x, y0 = y < fb->cy0 ? fb->cy0 : y;
    int x1 = x + w > fb->cx1 ? fb->cx1 : x + w, y1 = y + h > fb->cy1 ? fb->cy1 : y + h;
    for (int yy = y0; yy < y1; yy++) {
        uint32_t *p = &fb->px[yy * fb->w];
        for (int xx = x0; xx < x1; xx++) p[xx] = blend(p[xx], c, a);
    }
}

void draw_rect(Framebuffer *fb, int x, int y, int w, int h, uint32_t c) {
    draw_fill_rect(fb, x, y, w, 1, c);
    draw_fill_rect(fb, x, y + h - 1, w, 1, c);
    draw_fill_rect(fb, x, y, 1, h, c);
    draw_fill_rect(fb, x + w - 1, y, 1, h, c);
}

void draw_vgradient(Framebuffer *fb, int x, int y, int w, int h, uint32_t top, uint32_t bottom) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        if (w > 0 && h > 0 && gpu_clip_begin(fb)) {
            DrawRectangleGradientV(x, y, w, h, gpu_color(top, 255), gpu_color(bottom, 255));
            EndScissorMode();
        }
        return;
    }
#endif
    for (int i = 0; i < h; i++) draw_fill_rect(fb, x, y + i, w, 1, mix(top, bottom, h > 1 ? (float)i / (h - 1) : 0));
}

void draw_round_rect(Framebuffer *fb, int x, int y, int w, int h, int r, uint32_t c, int alpha) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        if (w > 0 && h > 0 && gpu_clip_begin(fb)) {
            float roundness = (float)r * 2.0f / (float)(h < w ? h : w);
            DrawRectangleRounded((Rectangle){(float)x, (float)y, (float)w, (float)h}, roundness, 8,
                                 gpu_color(c, alpha));
            EndScissorMode();
        }
        return;
    }
#endif
    if (r * 2 > h) r = h / 2;
    if (r * 2 > w) r = w / 2;
    for (int yy = 0; yy < h; yy++) {
        int inset = 0;
        float cov_edge = 1;
        if (yy < r || yy >= h - r) {
            float dy = yy < r ? (r - yy - 0.5f) : (yy - (h - r) + 0.5f);
            float dx = r - sqrtf(fmaxf(0, (float)r * r - dy * dy));
            inset = (int)dx;
            cov_edge = 1 - (dx - inset);
        }
        int x0 = x + inset, x1 = x + w - inset;
        for (int xx = x0; xx < x1; xx++) {
            int a = alpha;
            if ((xx == x0 || xx == x1 - 1) && inset > 0) a = (int)(alpha * cov_edge);
            putb(fb, xx, y + yy, c, a);
        }
    }
}

static inline float fpart(float x) { return x - floorf(x); }

void draw_line(Framebuffer *fb, float x0, float y0, float x1, float y1, uint32_t c) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        if (gpu_clip_begin(fb)) {
            DrawLineEx((Vector2){x0, y0}, (Vector2){x1, y1}, 1.0f, gpu_color(c, 255));
            EndScissorMode();
        }
        return;
    }
#endif
    /* Xiaolin Wu */
    int steep = fabsf(y1 - y0) > fabsf(x1 - x0);
    if (steep) {
        float t = x0; x0 = y0; y0 = t;
        t = x1; x1 = y1; y1 = t;
    }
    if (x0 > x1) {
        float t = x0; x0 = x1; x1 = t;
        t = y0; y0 = y1; y1 = t;
    }
    float dx = x1 - x0, dy = y1 - y0;
    float g = dx < 1e-6f ? 1 : dy / dx;
    if (x1 - x0 > 20000) return;
    float y = y0 + g * (roundf(x0) - x0);
    for (int x = (int)roundf(x0); x <= (int)roundf(x1); x++) {
        int yi = (int)floorf(y);
        int a1 = (int)(255 * (1 - fpart(y))), a2 = (int)(255 * fpart(y));
        if (steep) {
            putb(fb, yi, x, c, a1);
            putb(fb, yi + 1, x, c, a2);
        } else {
            putb(fb, x, yi, c, a1);
            putb(fb, x, yi + 1, c, a2);
        }
        y += g;
    }
}

void draw_fill_tri2d(Framebuffer *fb, float x0, float y0, float x1, float y1, float x2, float y2, uint32_t c, int alpha) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        if (gpu_clip_begin(fb)) {
            DrawTriangle((Vector2){x0, y0}, (Vector2){x1, y1}, (Vector2){x2, y2}, gpu_color(c, alpha));
            EndScissorMode();
        }
        return;
    }
#endif
    float minx = fminf(x0, fminf(x1, x2)), maxx = fmaxf(x0, fmaxf(x1, x2));
    float miny = fminf(y0, fminf(y1, y2)), maxy = fmaxf(y0, fmaxf(y1, y2));
    int ix0 = (int)floorf(minx), ix1 = (int)ceilf(maxx), iy0 = (int)floorf(miny), iy1 = (int)ceilf(maxy);
    if (ix0 < fb->cx0) ix0 = fb->cx0;
    if (iy0 < fb->cy0) iy0 = fb->cy0;
    if (ix1 > fb->cx1 - 1) ix1 = fb->cx1 - 1;
    if (iy1 > fb->cy1 - 1) iy1 = fb->cy1 - 1;
    float area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
    if (fabsf(area) < 1e-6f) return;
    float s = area > 0 ? 1 : -1;
    for (int y = iy0; y <= iy1; y++)
        for (int x = ix0; x <= ix1; x++) {
            /* 4x coverage sampling for smooth edges */
            int cov = 0;
            for (int k = 0; k < 4; k++) {
                float px = x + 0.25f + 0.5f * (k & 1), py = y + 0.25f + 0.5f * (k >> 1);
                float e0 = ((x1 - x0) * (py - y0) - (y1 - y0) * (px - x0)) * s;
                float e1 = ((x2 - x1) * (py - y1) - (y2 - y1) * (px - x1)) * s;
                float e2 = ((x0 - x2) * (py - y2) - (y0 - y2) * (px - x2)) * s;
                if (e0 >= 0 && e1 >= 0 && e2 >= 0) cov++;
            }
            if (cov) putb(fb, x, y, c, alpha * cov / 4);
        }
}

void draw_thick_line(Framebuffer *fb, float x0, float y0, float x1, float y1, float w, uint32_t c) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        if (gpu_clip_begin(fb)) {
            DrawLineEx((Vector2){x0, y0}, (Vector2){x1, y1}, w, gpu_color(c, 255));
            EndScissorMode();
        }
        return;
    }
#endif
    float dx = x1 - x0, dy = y1 - y0, l = sqrtf(dx * dx + dy * dy);
    if (l < 1e-4f) return;
    float nx = -dy / l * w * 0.5f, ny = dx / l * w * 0.5f;
    draw_fill_tri2d(fb, x0 + nx, y0 + ny, x1 + nx, y1 + ny, x1 - nx, y1 - ny, c, 255);
    draw_fill_tri2d(fb, x0 + nx, y0 + ny, x1 - nx, y1 - ny, x0 - nx, y0 - ny, c, 255);
}

void draw_circle(Framebuffer *fb, float cx, float cy, float r, uint32_t c) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        if (gpu_clip_begin(fb)) {
            DrawCircleLinesV((Vector2){cx, cy}, r, gpu_color(c, 255));
            EndScissorMode();
        }
        return;
    }
#endif
    int n = (int)(r * 1.5f) + 12;
    float px = cx + r, py = cy;
    for (int i = 1; i <= n; i++) {
        float a = 2 * 3.14159265f * i / n;
        float x = cx + r * cosf(a), y = cy + r * sinf(a);
        draw_line(fb, px, py, x, y, c);
        px = x;
        py = y;
    }
}

void draw_fill_circle(Framebuffer *fb, float cx, float cy, float r, uint32_t c, int alpha) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        if (gpu_clip_begin(fb)) {
            DrawCircleV((Vector2){cx, cy}, r, gpu_color(c, alpha));
            EndScissorMode();
        }
        return;
    }
#endif
    int y0 = (int)floorf(cy - r - 1), y1 = (int)ceilf(cy + r + 1);
    int x0 = (int)floorf(cx - r - 1), x1 = (int)ceilf(cx + r + 1);
    for (int y = y0; y <= y1; y++)
        for (int x = x0; x <= x1; x++) {
            float d = sqrtf((x + 0.5f - cx) * (x + 0.5f - cx) + (y + 0.5f - cy) * (y + 0.5f - cy));
            float cov = r + 0.5f - d;
            if (cov <= 0) continue;
            if (cov > 1) cov = 1;
            putb(fb, x, y, c, (int)(alpha * cov));
        }
}

/* ------------------------------------------------------------ matrices */
M4 m4_identity(void) {
    M4 m;
    memset(&m, 0, sizeof m);
    m.m[0][0] = m.m[1][1] = m.m[2][2] = m.m[3][3] = 1;
    return m;
}

M4 m4_mul(M4 a, M4 b) {
    M4 r;
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 4; j++)
            r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j] + a.m[i][3] * b.m[3][j];
    return r;
}

static F3 f3_sub(F3 a, F3 b) { return f3(a.x - b.x, a.y - b.y, a.z - b.z); }
static F3 f3_cross(F3 a, F3 b) { return f3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x); }
static float f3_dot(F3 a, F3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static F3 f3_norm(F3 a) {
    float l = sqrtf(f3_dot(a, a));
    return l > 1e-20f ? f3(a.x / l, a.y / l, a.z / l) : f3(0, 0, 1);
}

/* camera space: x right, y up, z forward */
M4 m4_lookat(F3 eye, F3 target, F3 up) {
    F3 f = f3_norm(f3_sub(target, eye));
    F3 r = f3_norm(f3_cross(f, up));
    F3 u = f3_cross(r, f);
    M4 m = m4_identity();
    m.m[0][0] = r.x; m.m[0][1] = r.y; m.m[0][2] = r.z; m.m[0][3] = -f3_dot(r, eye);
    m.m[1][0] = u.x; m.m[1][1] = u.y; m.m[1][2] = u.z; m.m[1][3] = -f3_dot(u, eye);
    m.m[2][0] = f.x; m.m[2][1] = f.y; m.m[2][2] = f.z; m.m[2][3] = -f3_dot(f, eye);
    return m;
}

/* clip: x' = x*sx, y' = y*sy, w' = z (perspective) */
M4 m4_perspective(float fovy, float aspect, float znear, float zfar) {
    M4 m;
    memset(&m, 0, sizeof m);
    float t = 1.0f / tanf(fovy * 0.5f);
    m.m[0][0] = t / aspect;
    m.m[1][1] = t;
    m.m[2][2] = 1; /* keep view z in the z slot for depth */
    m.m[3][2] = 1; /* w = z */
    (void)znear;
    (void)zfar;
    return m;
}

M4 m4_ortho(float half_w, float half_h, float znear, float zfar) {
    M4 m = m4_identity();
    m.m[0][0] = 1.0f / half_w;
    m.m[1][1] = 1.0f / half_h;
    (void)znear;
    (void)zfar;
    return m;
}

void camera_setup(Camera *c, F3 eye, F3 target, F3 up, int vx, int vy, int vw, int vh) {
    c->eye = eye;
    c->vx = vx;
    c->vy = vy;
    c->vw = vw;
    c->vh = vh;
    c->view = m4_lookat(eye, target, up);
    float aspect = (float)vw / (float)(vh > 0 ? vh : 1);
    if (c->fov_y <= 0) c->fov_y = 0.9f;
    if (c->znear <= 0) c->znear = 0.02f;
    if (c->ortho) c->proj = m4_ortho(c->ortho_scale * aspect, c->ortho_scale, c->znear, c->zfar);
    else c->proj = m4_perspective(c->fov_y, aspect, c->znear, c->zfar);
    c->vp = m4_mul(c->proj, c->view);
}

typedef struct {
    float x, y, w, zc; /* clip x, y, w; camera depth */
    float r, g, b;
} CV;

static CV to_clip(const Camera *c, F3 p) {
    const M4 *m = &c->vp;
    CV v;
    v.x = m->m[0][0] * p.x + m->m[0][1] * p.y + m->m[0][2] * p.z + m->m[0][3];
    v.y = m->m[1][0] * p.x + m->m[1][1] * p.y + m->m[1][2] * p.z + m->m[1][3];
    v.zc = m->m[2][0] * p.x + m->m[2][1] * p.y + m->m[2][2] * p.z + m->m[2][3];
    v.w = c->ortho ? 1.0f : v.zc;
    v.r = v.g = v.b = 0;
    return v;
}

int camera_project(const Camera *c, F3 p, float *sx, float *sy, float *dw) {
    CV v = to_clip(c, p);
    if (v.zc < c->znear) return 0;
    *sx = c->vx + (v.x / v.w * 0.5f + 0.5f) * c->vw;
    *sy = c->vy + (0.5f - v.y / v.w * 0.5f) * c->vh;
    if (dw) *dw = v.zc;
    return 1;
}

void camera_ray(const Camera *c, float sx, float sy, F3 *origin, F3 *dir) {
    float nx = ((sx - c->vx) / c->vw - 0.5f) * 2, ny = (0.5f - (sy - c->vy) / c->vh) * 2;
    /* camera basis from view rows */
    F3 r = f3(c->view.m[0][0], c->view.m[0][1], c->view.m[0][2]);
    F3 u = f3(c->view.m[1][0], c->view.m[1][1], c->view.m[1][2]);
    F3 f = f3(c->view.m[2][0], c->view.m[2][1], c->view.m[2][2]);
    if (c->ortho) {
        float hx = nx / c->proj.m[0][0], hy = ny / c->proj.m[1][1];
        *origin = f3(c->eye.x + r.x * hx + u.x * hy, c->eye.y + r.y * hx + u.y * hy, c->eye.z + r.z * hx + u.z * hy);
        *dir = f;
        return;
    }
    float hx = nx / c->proj.m[0][0], hy = ny / c->proj.m[1][1];
    *origin = c->eye;
    *dir = f3_norm(f3(f.x + r.x * hx + u.x * hy, f.y + r.y * hx + u.y * hy, f.z + r.z * hx + u.z * hy));
}

/* ------------------------------------------------------------ clipping */
static CV cv_lerp(CV a, CV b, float t) {
    CV r;
    r.x = a.x + (b.x - a.x) * t;
    r.y = a.y + (b.y - a.y) * t;
    r.w = a.w + (b.w - a.w) * t;
    r.zc = a.zc + (b.zc - a.zc) * t;
    r.r = a.r + (b.r - a.r) * t;
    r.g = a.g + (b.g - a.g) * t;
    r.b = a.b + (b.b - a.b) * t;
    return r;
}

/* plane: dot(coeffs, (x, y, w, zc)) + d >= 0 inside */
static int clip_poly(CV *in, int n, CV *out, float ax, float ay, float aw, float az, float d) {
    int m = 0;
    for (int i = 0; i < n; i++) {
        CV a = in[i], b = in[(i + 1) % n];
        float da = ax * a.x + ay * a.y + aw * a.w + az * a.zc + d;
        float db = ax * b.x + ay * b.y + aw * b.w + az * b.zc + d;
        if (da >= 0) out[m++] = a;
        if ((da >= 0) != (db >= 0)) out[m++] = cv_lerp(a, b, da / (da - db));
    }
    return m;
}

typedef struct {
    float x, y, iz; /* screen, 1/zc */
    float r, g, b;
} SV;

static void raster_screen_tri(Framebuffer *fb, const Camera *cam, SV v0, SV v1, SV v2, int flags, uint32_t flat,
                              int alpha, int id) {
    float area = (v1.x - v0.x) * (v2.y - v0.y) - (v1.y - v0.y) * (v2.x - v0.x);
    if (fabsf(area) < 1e-8f) return;
    if (area < 0) {
        SV t = v1;
        v1 = v2;
        v2 = t;
        area = -area;
    }
    int cx0 = cam->vx > fb->cx0 ? cam->vx : fb->cx0;
    int cy0 = cam->vy > fb->cy0 ? cam->vy : fb->cy0;
    int cx1 = cam->vx + cam->vw < fb->cx1 ? cam->vx + cam->vw : fb->cx1;
    int cy1 = cam->vy + cam->vh < fb->cy1 ? cam->vy + cam->vh : fb->cy1;
    int x0 = (int)floorf(fminf(v0.x, fminf(v1.x, v2.x))), x1 = (int)ceilf(fmaxf(v0.x, fmaxf(v1.x, v2.x)));
    int y0 = (int)floorf(fminf(v0.y, fminf(v1.y, v2.y))), y1 = (int)ceilf(fmaxf(v0.y, fmaxf(v1.y, v2.y)));
    if (x0 < cx0) x0 = cx0;
    if (y0 < cy0) y0 = cy0;
    if (x1 > cx1 - 1) x1 = cx1 - 1;
    if (y1 > cy1 - 1) y1 = cy1 - 1;
    if (x0 > x1 || y0 > y1) return;
    float inv = 1.0f / area;
    /* edge function coefficients: E(x,y) = A x + B y + C */
    float A0 = v1.y - v2.y, B0 = v2.x - v1.x, C0 = v1.x * v2.y - v2.x * v1.y;
    float A1 = v2.y - v0.y, B1 = v0.x - v2.x, C1 = v2.x * v0.y - v0.x * v2.y;
    float A2 = v0.y - v1.y, B2 = v1.x - v0.x, C2 = v0.x * v1.y - v1.x * v0.y;
    /* top-left rule bias */
    float b0 = (A0 > 0 || (A0 == 0 && B0 < 0)) ? 0 : -1e-6f;
    float b1 = (A1 > 0 || (A1 == 0 && B1 < 0)) ? 0 : -1e-6f;
    float b2 = (A2 > 0 || (A2 == 0 && B2 < 0)) ? 0 : -1e-6f;
    float zbias = (flags & RF_DEPTH_BIAS) ? 1.0005f : 1.0f;
    /* attribute planes: value(x, y) = v0 + (e0*(a0-a2) + e1*(a1-a2)) * inv ... expressed as incremental steps */
    float dz_dx = (A0 * v0.iz + A1 * v1.iz + A2 * v2.iz) * inv * zbias;
    int gour = (flags & RF_GOURAUD) != 0;
    float dr_dx = 0, dg_dx = 0, db_dx = 0;
    if (gour) {
        dr_dx = (A0 * v0.r + A1 * v1.r + A2 * v2.r) * inv;
        dg_dx = (A0 * v0.g + A1 * v1.g + A2 * v2.g) * inv;
        db_dx = (A0 * v0.b + A1 * v1.b + A2 * v2.b) * inv;
    }
    const int dtest = flags & RF_DEPTH_TEST, dwrite = flags & RF_DEPTH_WRITE, wid = flags & RF_ID;
    const int blendf = flags & RF_BLEND, shadow = flags & RF_SHADOW;
    for (int y = y0; y <= y1; y++) {
        float py = y + 0.5f;
        float px = x0 + 0.5f;
        float e0 = A0 * px + B0 * py + C0, e1 = A1 * px + B1 * py + C1, e2 = A2 * px + B2 * py + C2;
        /* skip ahead to the first covered pixel of this row */
        int x = x0;
        while (x <= x1 && (e0 + b0 < 0 || e1 + b1 < 0 || e2 + b2 < 0)) {
            e0 += A0;
            e1 += A1;
            e2 += A2;
            x++;
        }
        if (x > x1) continue;
        float w0 = e0 * inv, w1 = e1 * inv, w2 = 1 - w0 - w1;
        float iz = (w0 * v0.iz + w1 * v1.iz + w2 * v2.iz) * zbias;
        float cr = 0, cg = 0, cb = 0;
        if (gour) {
            cr = w0 * v0.r + w1 * v1.r + w2 * v2.r;
            cg = w0 * v0.g + w1 * v1.g + w2 * v2.g;
            cb = w0 * v0.b + w1 * v1.b + w2 * v2.b;
        }
        uint32_t *prow = &fb->px[y * fb->w];
        float *zrow = &fb->z[y * fb->w];
        int16_t *irow = &fb->id[y * fb->w];
        for (; x <= x1; x++, e0 += A0, e1 += A1, e2 += A2, iz += dz_dx, cr += dr_dx, cg += dg_dx, cb += db_dx) {
            if (e0 + b0 < 0 || e1 + b1 < 0 || e2 + b2 < 0) break; /* convex: once out, done */
            if (dtest && iz <= zrow[x]) continue;
            if (shadow) {
                if (irow[x] != -1) continue;
                prow[x] = blend(prow[x], 0x0A140A, alpha);
                irow[x] = -2;
                continue;
            }
            uint32_t col = gour ? rgb((int)cr, (int)cg, (int)cb) : flat;
            if (blendf) prow[x] = blend(prow[x], col, alpha);
            else prow[x] = col;
            if (dwrite) zrow[x] = iz;
            if (wid) irow[x] = (int16_t)id;
        }
    }
}

void raster_triangle(Framebuffer *fb, const Camera *cam, const RVert *a, const RVert *b, const RVert *c, int flags,
                     int alpha, int id) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        int alpha_a = (flags & (RF_BLEND | RF_SHADOW)) ? alpha : 255;
        rlBegin(RL_TRIANGLES);
        const RVert *v[3] = {a, b, c};
        for (int i = 0; i < 3; i++) {
            uint32_t color = (flags & RF_SHADOW) ? 0x0A140A : v[i]->c;
            rlColor4ub((unsigned char)(color >> 16), (unsigned char)(color >> 8), (unsigned char)color,
                       (unsigned char)alpha_a);
            rlVertex3f(v[i]->p.x, v[i]->p.y, v[i]->p.z);
        }
        rlEnd();
    }
#endif
    CV in[3] = {to_clip(cam, a->p), to_clip(cam, b->p), to_clip(cam, c->p)};
    const RVert *src[3] = {a, b, c};
    for (int i = 0; i < 3; i++) {
        in[i].r = (float)((src[i]->c >> 16) & 255);
        in[i].g = (float)((src[i]->c >> 8) & 255);
        in[i].b = (float)(src[i]->c & 255);
    }
    /* trivial reject */
    int out_near = 0, out_l = 0, out_r = 0, out_t = 0, out_b = 0;
    for (int i = 0; i < 3; i++) {
        if (in[i].zc < cam->znear) out_near++;
        if (in[i].x < -in[i].w) out_l++;
        if (in[i].x > in[i].w) out_r++;
        if (in[i].y < -in[i].w) out_b++;
        if (in[i].y > in[i].w) out_t++;
    }
    if (out_near == 3 || out_l == 3 || out_r == 3 || out_t == 3 || out_b == 3) return;
    CV p1[12], p2[12];
    int n = 3;
    memcpy(p1, in, sizeof in);
    /* near plane: zc - znear >= 0 */
    n = clip_poly(p1, n, p2, 0, 0, 0, 1, -cam->znear);
    if (n < 3) return;
    /* guard band side planes: 2w +- x >= 0 */
    n = clip_poly(p2, n, p1, 1, 0, 2, 0, 0);
    if (n < 3) return;
    n = clip_poly(p1, n, p2, -1, 0, 2, 0, 0);
    if (n < 3) return;
    n = clip_poly(p2, n, p1, 0, 1, 2, 0, 0);
    if (n < 3) return;
    n = clip_poly(p1, n, p2, 0, -1, 2, 0, 0);
    if (n < 3) return;
    SV sv[12];
    for (int i = 0; i < n; i++) {
        sv[i].x = cam->vx + (p2[i].x / p2[i].w * 0.5f + 0.5f) * cam->vw;
        sv[i].y = cam->vy + (0.5f - p2[i].y / p2[i].w * 0.5f) * cam->vh;
        sv[i].iz = 1.0f / p2[i].zc;
        sv[i].r = p2[i].r;
        sv[i].g = p2[i].g;
        sv[i].b = p2[i].b;
    }
    for (int i = 1; i + 1 < n; i++) raster_screen_tri(fb, cam, sv[0], sv[i], sv[i + 1], flags, a->c, alpha, id);
}

void raster_line3d(Framebuffer *fb, const Camera *cam, F3 a, F3 b, uint32_t col, int depth_test) {
#ifdef GLIDERLAB_RAYLIB
    if (fb->accelerated) {
        rlBegin(RL_LINES);
        rlColor4ub((unsigned char)(col >> 16), (unsigned char)(col >> 8), (unsigned char)col, 255);
        rlVertex3f(a.x, a.y, a.z);
        rlVertex3f(b.x, b.y, b.z);
        rlEnd();
    }
#endif
    CV ca = to_clip(cam, a), cb = to_clip(cam, b);
    if (ca.zc < cam->znear && cb.zc < cam->znear) return;
    if (ca.zc < cam->znear) ca = cv_lerp(ca, cb, (cam->znear - ca.zc) / (cb.zc - ca.zc));
    else if (cb.zc < cam->znear) cb = cv_lerp(cb, ca, (cam->znear - cb.zc) / (ca.zc - cb.zc));
    float x0 = cam->vx + (ca.x / ca.w * 0.5f + 0.5f) * cam->vw, y0 = cam->vy + (0.5f - ca.y / ca.w * 0.5f) * cam->vh;
    float x1 = cam->vx + (cb.x / cb.w * 0.5f + 0.5f) * cam->vw, y1 = cam->vy + (0.5f - cb.y / cb.w * 0.5f) * cam->vh;
    float iz0 = 1.0f / ca.zc, iz1 = 1.0f / cb.zc;
    float dx = x1 - x0, dy = y1 - y0;
    float len = fmaxf(fabsf(dx), fabsf(dy));
    if (len > 8000) return;
    int n = (int)len + 1;
    int cx0 = cam->vx > fb->cx0 ? cam->vx : fb->cx0, cy0 = cam->vy > fb->cy0 ? cam->vy : fb->cy0;
    int cx1 = cam->vx + cam->vw < fb->cx1 ? cam->vx + cam->vw : fb->cx1;
    int cy1 = cam->vy + cam->vh < fb->cy1 ? cam->vy + cam->vh : fb->cy1;
    for (int i = 0; i <= n; i++) {
        float t = (float)i / n;
        float x = x0 + dx * t, y = y0 + dy * t;
        int ix = (int)x, iy = (int)y;
        if (ix < cx0 || iy < cy0 || ix >= cx1 || iy >= cy1) continue;
        float iz = (iz0 + (iz1 - iz0) * t) * 1.001f;
        int k = iy * fb->w + ix;
        if (depth_test && iz < fb->z[k]) continue;
        fb->px[k] = col;
    }
}
