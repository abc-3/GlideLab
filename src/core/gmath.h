/*
 * gmath.h - small double-precision vector / quaternion / matrix library.
 *
 * Conventions used across the engine:
 *   World frame : X east, Y north, Z up (right-handed, metres).
 *   Body frame  : x forward, y left, z up (right-handed, metres).
 *   Design frame: x aft from datum, y starboard (right), z up (millimetres).
 *                 (aft, right, up) is also right-handed.
 *   Quaternions rotate body -> world.
 */
#ifndef GMATH_H
#define GMATH_H

#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define DEG2RAD (M_PI / 180.0)
#define RAD2DEG (180.0 / M_PI)
#define G0 9.80665

typedef struct { double x, y, z; } V3;
typedef struct { double w, x, y, z; } Quat;
typedef struct { double m[3][3]; } M3;

static inline V3 v3(double x, double y, double z) { V3 r = {x, y, z}; return r; }
static inline V3 v3_add(V3 a, V3 b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
static inline V3 v3_sub(V3 a, V3 b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static inline V3 v3_scale(V3 a, double s) { return v3(a.x * s, a.y * s, a.z * s); }
static inline V3 v3_neg(V3 a) { return v3(-a.x, -a.y, -a.z); }
static inline double v3_dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline V3 v3_cross(V3 a, V3 b) {
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static inline double v3_len(V3 a) { return sqrt(v3_dot(a, a)); }
static inline double v3_len2(V3 a) { return v3_dot(a, a); }
static inline V3 v3_norm(V3 a) {
    double l = v3_len(a);
    return l > 1e-300 ? v3_scale(a, 1.0 / l) : v3(0, 0, 0);
}
static inline V3 v3_madd(V3 a, V3 b, double s) { return v3(a.x + b.x * s, a.y + b.y * s, a.z + b.z * s); }
static inline V3 v3_lerp(V3 a, V3 b, double t) { return v3_madd(a, v3_sub(b, a), t); }

/* ---- quaternions ---- */
static inline Quat quat_identity(void) { Quat q = {1, 0, 0, 0}; return q; }
static inline Quat quat_mul(Quat a, Quat b) {
    Quat r;
    r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return r;
}
static inline Quat quat_conj(Quat q) { Quat r = {q.w, -q.x, -q.y, -q.z}; return r; }
static inline Quat quat_normalize(Quat q) {
    double l = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (l < 1e-300) return quat_identity();
    Quat r = {q.w / l, q.x / l, q.y / l, q.z / l};
    return r;
}
static inline Quat quat_axis_angle(V3 axis, double ang) {
    V3 a = v3_norm(axis);
    double s = sin(ang * 0.5);
    Quat q = {cos(ang * 0.5), a.x * s, a.y * s, a.z * s};
    return q;
}
static inline V3 quat_rotate(Quat q, V3 v) {
    /* v' = q v q*, optimised form */
    V3 u = v3(q.x, q.y, q.z);
    V3 t = v3_scale(v3_cross(u, v), 2.0);
    return v3_add(v3_add(v, v3_scale(t, q.w)), v3_cross(u, t));
}
static inline V3 quat_rotate_inv(Quat q, V3 v) { return quat_rotate(quat_conj(q), v); }

/* Body (x fwd, y left, z up) -> world, from aerospace Euler angles.
 * yaw psi about world Z (heading, CCW from +X), pitch theta nose-up, roll phi right-wing-down. */
static inline Quat quat_from_euler(double roll, double pitch, double yaw) {
    /* body z up, y left: nose-up pitch is a rotation about -y, right-wing-down roll about +x */
    Quat qy = quat_axis_angle(v3(0, 0, 1), yaw);
    Quat qp = quat_axis_angle(v3(0, 1, 0), -pitch);
    Quat qr = quat_axis_angle(v3(1, 0, 0), roll);
    return quat_mul(qy, quat_mul(qp, qr));
}
static inline void quat_to_euler(Quat q, double *roll, double *pitch, double *yaw) {
    V3 fwd = quat_rotate(q, v3(1, 0, 0));
    V3 left = quat_rotate(q, v3(0, 1, 0));
    V3 up = quat_rotate(q, v3(0, 0, 1));
    double sp = fwd.z;
    if (sp > 1) sp = 1;
    if (sp < -1) sp = -1;
    *pitch = asin(sp);
    *yaw = atan2(fwd.y, fwd.x);
    /* roll: right-wing-down positive -> left wing goes up */
    *roll = atan2(left.z, up.z);
}

/* ---- 3x3 matrices ---- */
static inline M3 m3_zero(void) { M3 r = {{{0}}}; return r; }
static inline M3 m3_identity(void) {
    M3 r = m3_zero();
    r.m[0][0] = r.m[1][1] = r.m[2][2] = 1;
    return r;
}
static inline V3 m3_mulv(M3 a, V3 v) {
    return v3(a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
              a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
              a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z);
}
static inline M3 m3_mul(M3 a, M3 b) {
    M3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            r.m[i][j] = a.m[i][0] * b.m[0][j] + a.m[i][1] * b.m[1][j] + a.m[i][2] * b.m[2][j];
    return r;
}
static inline M3 m3_transpose(M3 a) {
    M3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) r.m[i][j] = a.m[j][i];
    return r;
}
static inline M3 m3_add(M3 a, M3 b) {
    M3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) r.m[i][j] = a.m[i][j] + b.m[i][j];
    return r;
}
static inline M3 m3_scale(M3 a, double s) {
    M3 r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) r.m[i][j] = a.m[i][j] * s;
    return r;
}
static inline double m3_det(M3 a) {
    return a.m[0][0] * (a.m[1][1] * a.m[2][2] - a.m[1][2] * a.m[2][1]) -
           a.m[0][1] * (a.m[1][0] * a.m[2][2] - a.m[1][2] * a.m[2][0]) +
           a.m[0][2] * (a.m[1][0] * a.m[2][1] - a.m[1][1] * a.m[2][0]);
}
static inline M3 m3_inverse(M3 a) {
    double d = m3_det(a);
    M3 r = m3_zero();
    if (fabs(d) < 1e-300) return r;
    double id = 1.0 / d;
    r.m[0][0] = (a.m[1][1] * a.m[2][2] - a.m[1][2] * a.m[2][1]) * id;
    r.m[0][1] = (a.m[0][2] * a.m[2][1] - a.m[0][1] * a.m[2][2]) * id;
    r.m[0][2] = (a.m[0][1] * a.m[1][2] - a.m[0][2] * a.m[1][1]) * id;
    r.m[1][0] = (a.m[1][2] * a.m[2][0] - a.m[1][0] * a.m[2][2]) * id;
    r.m[1][1] = (a.m[0][0] * a.m[2][2] - a.m[0][2] * a.m[2][0]) * id;
    r.m[1][2] = (a.m[0][2] * a.m[1][0] - a.m[0][0] * a.m[1][2]) * id;
    r.m[2][0] = (a.m[1][0] * a.m[2][1] - a.m[1][1] * a.m[2][0]) * id;
    r.m[2][1] = (a.m[0][1] * a.m[2][0] - a.m[0][0] * a.m[2][1]) * id;
    r.m[2][2] = (a.m[0][0] * a.m[1][1] - a.m[0][1] * a.m[1][0]) * id;
    return r;
}
static inline M3 m3_from_quat(Quat q) {
    M3 r;
    double w = q.w, x = q.x, y = q.y, z = q.z;
    r.m[0][0] = 1 - 2 * (y * y + z * z);
    r.m[0][1] = 2 * (x * y - w * z);
    r.m[0][2] = 2 * (x * z + w * y);
    r.m[1][0] = 2 * (x * y + w * z);
    r.m[1][1] = 1 - 2 * (x * x + z * z);
    r.m[1][2] = 2 * (y * z - w * x);
    r.m[2][0] = 2 * (x * z - w * y);
    r.m[2][1] = 2 * (y * z + w * x);
    r.m[2][2] = 1 - 2 * (x * x + y * y);
    return r;
}
/* Inertia of a point mass m at offset r about the origin (parallel-axis term). */
static inline M3 m3_point_inertia(double m, V3 r) {
    M3 I;
    I.m[0][0] = m * (r.y * r.y + r.z * r.z);
    I.m[1][1] = m * (r.x * r.x + r.z * r.z);
    I.m[2][2] = m * (r.x * r.x + r.y * r.y);
    I.m[0][1] = I.m[1][0] = -m * r.x * r.y;
    I.m[0][2] = I.m[2][0] = -m * r.x * r.z;
    I.m[1][2] = I.m[2][1] = -m * r.y * r.z;
    return I;
}
/* Rotate an inertia tensor: I' = R I R^T */
static inline M3 m3_rotate_inertia(M3 R, M3 I) { return m3_mul(m3_mul(R, I), m3_transpose(R)); }

static inline double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline double lerpd(double a, double b, double t) { return a + (b - a) * t; }
static inline double sq(double x) { return x * x; }
static inline double smoothstep01(double t) {
    t = clampd(t, 0, 1);
    return t * t * (3 - 2 * t);
}
static inline double wrap_pi(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}

/* Design frame (mm; x aft, y right, z up) <-> body frame (m; x fwd, y left, z up) */
static inline V3 design_to_body_dir(V3 d) { return v3(-d.x, -d.y, d.z); }
static inline V3 design_to_body_pt(V3 d) { return v3(-d.x * 1e-3, -d.y * 1e-3, d.z * 1e-3); }
static inline V3 body_to_design_pt(V3 b) { return v3(-b.x * 1e3, -b.y * 1e3, b.z * 1e3); }

/* Deterministic RNG (xorshift64*) used by turbulence etc. */
typedef struct { unsigned long long s; } Rng;
static inline void rng_seed(Rng *r, unsigned long long seed) { r->s = seed ? seed : 0x9E3779B97F4A7C15ULL; }
static inline double rng_uniform(Rng *r) {
    r->s ^= r->s >> 12;
    r->s ^= r->s << 25;
    r->s ^= r->s >> 27;
    unsigned long long v = r->s * 2685821657736338717ULL;
    return (double)(v >> 11) * (1.0 / 9007199254740992.0);
}
static inline double rng_gauss(Rng *r) {
    double u1 = rng_uniform(r), u2 = rng_uniform(r);
    if (u1 < 1e-300) u1 = 1e-300;
    return sqrt(-2.0 * log(u1)) * cos(2 * M_PI * u2);
}

#endif
