/*
 * sim.c - flight simulation world (see sim.h)
 */
#include "sim.h"
#include "materials.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>

#define INDUCED_EVERY 8
#define WAKE_LEN 60.0

static const char *k_venue[] = {"Open field", "School gym (indoor)", "Hill slope"};
static const char *k_launch[] = {"Hand launch", "Rubber-band catapult", "High-start (bungee tow)", "Drop from height"};
static const char *k_event[] = {"launch", "off launcher", "release", "break", "trigger", "stall", "collision",
                                "landing", "band snapped", "info"};
const char *venue_name(Venue v) { return (v >= 0 && v < VENUE_COUNT) ? k_venue[v] : "?"; }
const char *launch_name(LaunchKind k) { return (k >= 0 && k < LAUNCH_COUNT) ? k_launch[k] : "?"; }
const char *event_name(EventKind k) { return (k >= 0 && k <= EV_INFO) ? k_event[k] : "?"; }

void env_default(EnvSpec *e) {
    memset(e, 0, sizeof *e);
    e->venue = VENUE_FIELD;
    e->wind_speed = 0;
    e->wind_from = 0;
    e->turbulence = 0.15;
    e->temp_c = 20;
    e->elevation = 0;
    e->thermal = 0;
    e->thermal_w = 1.5;
    e->thermal_x = 40;
    e->thermal_y = 0;
    e->thermal_r = 12;
    e->seed = 12345;
}

void launch_default(LaunchSpec *l, LaunchKind k) {
    memset(l, 0, sizeof *l);
    l->kind = k;
    l->speed = 7;
    l->angle = 5;
    l->bank = 0;
    l->height = 1.8;
    l->heading = 0;
    l->aoa = 2;
    snprintf(l->band, sizeof l->band, "b64");
    l->strands = 1;
    l->stretch = 0.20;
    l->hs_rubber = 6;
    l->hs_line = 24;
    l->hs_pull = 4;
    if (k == LAUNCH_CATAPULT) {
        l->angle = 35;
        l->bank = 40; /* a banked launch turns the loop into a climbing turn */
        l->height = 1.5;
    } else if (k == LAUNCH_HIGHSTART) {
        l->speed = 4;
        l->angle = 15;
        l->height = 1.6;
    } else if (k == LAUNCH_DROP) {
        l->speed = 0;
        l->angle = -8;
        l->height = 15;
        l->aoa = 0;
    }
}

/* ------------------------------------------------------------ helpers */
static void add_event(World *w, EventKind k, int body, int joint, const char *fmt, ...) {
    if (w->nevents >= MAX_EVENTS) return;
    SimEvent *e = &w->events[w->nevents++];
    e->t = w->t;
    e->kind = k;
    e->body = body;
    e->joint = joint;
    e->pos = body >= 0 ? w->bodies[body].pos : v3(0, 0, 0);
    e->speed = body >= 0 ? v3_len(w->bodies[body].vel) : 0;
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(e->text, sizeof e->text, fmt, ap);
    va_end(ap);
}

static inline M3 body_R(const SimBody *b) { return m3_from_quat(b->q); }

double world_ground(const World *w, double x, double y) {
    (void)y;
    if (w->env.venue == VENUE_HILL && x > 2.0) return -(x - 2.0) * tan(14 * DEG2RAD);
    return 0;
}

static V3 ground_normal(const World *w, double x) {
    if (w->env.venue == VENUE_HILL && x > 2.0) {
        double s = tan(14 * DEG2RAD);
        return v3_norm(v3(s, 0, 1));
    }
    return v3(0, 0, 1);
}

V3 world_wind(const World *w, V3 p) {
    if (w->env.venue == VENUE_GYM) return v3(0, 0, 0);
    V3 v = v3(0, 0, 0);
    double U = w->env.wind_speed;
    if (U > 0) {
        double z0 = 0.03;
        double h = p.z - world_ground(w, p.x, p.y);
        if (h < z0 * 1.5) h = z0 * 1.5;
        double prof = log(h / z0) / log(10.0 / z0);
        double a = (w->launch.heading + w->env.wind_from) * DEG2RAD;
        v = v3(-U * prof * cos(a), -U * prof * sin(a), 0);
    }
    if (w->env.thermal) {
        double a = (w->launch.heading + w->env.wind_from) * DEG2RAD;
        double drift = w->env.wind_speed * 0.7 * w->t;
        double cx = w->env.thermal_x - drift * cos(a), cy = w->env.thermal_y - drift * sin(a);
        double r2 = sq(p.x - cx) + sq(p.y - cy);
        double R = fmax(w->env.thermal_r, 2);
        double hz = p.z - world_ground(w, p.x, p.y);
        v.z += w->env.thermal_w * exp(-r2 / (R * R)) * smoothstep01(hz / 8.0);
    }
    return v;
}

V3 world_part_point(const World *w, int sp, V3 asm_point) {
    const SimBody *b = &w->bodies[w->part_body[sp]];
    return v3_add(b->pos, quat_rotate(b->q, v3_sub(asm_point, b->cg_asm)));
}

Quat world_part_quat(const World *w, int sp) { return w->bodies[w->part_body[sp]].q; }

int world_release_joint(const World *w) {
    for (int j = 0; j < w->as->njoints; j++)
        if (w->as->joints[j].is_magnet) return j;
    return -1;
}

/* ------------------------------------------------------------ bodies */
static void body_massprops(World *w, SimBody *b) {
    const Assembly *as = w->as;
    double m = 0;
    V3 s1 = v3(0, 0, 0);
    for (int k = 0; k < b->np; k++) {
        const SimPart *p = &as->parts[b->parts[k]];
        m += p->mass;
        s1 = v3_madd(s1, p->cg, p->mass);
    }
    b->mass = m > 1e-9 ? m : 1e-9;
    b->cg_asm = v3_scale(s1, 1.0 / b->mass);
    M3 I = m3_zero();
    for (int k = 0; k < b->np; k++) {
        const SimPart *p = &as->parts[b->parts[k]];
        I = m3_add(I, m3_add(p->I, m3_point_inertia(p->mass, v3_sub(p->cg, b->cg_asm))));
    }
    /* guard against degenerate inertia (single thin part) */
    for (int i = 0; i < 3; i++)
        if (I.m[i][i] < 1e-9) I.m[i][i] = 1e-9;
    b->I = I;
    b->Iinv = m3_inverse(I);
}

static int joint_intact(const World *w, int j) { return !w->jbroken[j]; }

static void body_tree(World *w, SimBody *b) {
    const Assembly *as = w->as;
    /* root: heaviest fuselage if there is one, else heaviest part */
    int root = b->parts[0];
    for (int k = 1; k < b->np; k++) {
        const SimPart *c = &as->parts[b->parts[k]], *r = &as->parts[root];
        int cb = c->kind == PK_BODY, rb = r->kind == PK_BODY;
        if ((cb && !rb) || (cb == rb && c->mass > r->mass)) root = b->parts[k];
    }
    b->root = root;
    int inbody[MAX_SP] = {0};
    for (int k = 0; k < b->np; k++) inbody[b->parts[k]] = 1;
    int parent_joint[MAX_SP];
    int parent_part[MAX_SP];
    int visited[MAX_SP] = {0};
    int order[MAX_SP], no = 0;
    for (int i = 0; i < MAX_SP; i++) parent_joint[i] = parent_part[i] = -1;
    int queue[MAX_SP], qh = 0, qt = 0;
    queue[qt++] = root;
    visited[root] = 1;
    b->ntj = 0;
    while (qh < qt) {
        int u = queue[qh++];
        order[no++] = u;
        for (int j = 0; j < as->njoints; j++) {
            if (!joint_intact(w, j)) continue;
            const SimJoint *sj = &as->joints[j];
            int v = -1;
            if (sj->a == u) v = sj->b;
            else if (sj->b == u) v = sj->a;
            if (v < 0 || !inbody[v] || visited[v]) continue;
            visited[v] = 1;
            parent_joint[v] = j;
            parent_part[v] = u;
            queue[qt++] = v;
        }
    }
    /* subtree masks, reverse BFS order */
    unsigned long long mask[MAX_SP][2];
    memset(mask, 0, sizeof mask);
    for (int i = no - 1; i >= 0; i--) {
        int u = order[i];
        mask[u][u >> 6] |= 1ULL << (u & 63);
        if (parent_part[u] >= 0) {
            mask[parent_part[u]][0] |= mask[u][0];
            mask[parent_part[u]][1] |= mask[u][1];
        }
    }
    for (int i = 0; i < no; i++) {
        int u = order[i];
        if (parent_joint[u] < 0) continue;
        int j = parent_joint[u];
        b->tj[b->ntj] = j;
        b->sub[b->ntj][0] = mask[u][0];
        b->sub[b->ntj][1] = mask[u][1];
        b->sub_flip[b->ntj] = (as->joints[j].b == u) ? 0 : 1;
        b->ntj++;
    }
}

static void body_name(World *w, SimBody *b, int idx) {
    const Assembly *as = w->as;
    double gm[MAX_GROUPS] = {0};
    for (int k = 0; k < b->np; k++) gm[as->parts[b->parts[k]].group] += as->parts[b->parts[k]].mass;
    int g = 0;
    for (int i = 1; i < as->ngroups; i++)
        if (gm[i] > gm[g]) g = i;
    b->group = g;
    (void)idx;
}

/* The main piece of each glider group is its heaviest connected body; everything else is debris
 * (a part that broke off, or clay that fell out). */
static void refresh_names(World *w) {
    const Assembly *as = w->as;
    for (int g = 0; g < as->ngroups; g++) {
        int best = -1;
        for (int i = 0; i < w->nbodies; i++)
            if (w->bodies[i].active && w->bodies[i].group == g && (best < 0 || w->bodies[i].mass > w->bodies[best].mass))
                best = i;
        for (int i = 0; i < w->nbodies; i++) {
            SimBody *b = &w->bodies[i];
            if (!b->active || b->group != g) continue;
            b->is_main = (i == best);
            if (b->is_main) snprintf(b->name, sizeof b->name, "%s", as->groups[g]);
            else if (b->np == 1) snprintf(b->name, sizeof b->name, "%s", as->parts[b->parts[0]].label);
            else snprintf(b->name, sizeof b->name, "%s debris %d", as->groups[g], i);
        }
    }
}

/* Partition the given parts into connected components over intact joints. */
static int components(World *w, const int *parts, int np, int comp_of[MAX_SP]) {
    const Assembly *as = w->as;
    int in[MAX_SP] = {0};
    for (int k = 0; k < np; k++) {
        in[parts[k]] = 1;
        comp_of[parts[k]] = -1;
    }
    int nc = 0;
    for (int k = 0; k < np; k++) {
        int s = parts[k];
        if (comp_of[s] >= 0) continue;
        int stack[MAX_SP], sp = 0;
        stack[sp++] = s;
        comp_of[s] = nc;
        while (sp) {
            int u = stack[--sp];
            for (int j = 0; j < as->njoints; j++) {
                if (!joint_intact(w, j)) continue;
                int v = -1;
                if (as->joints[j].a == u) v = as->joints[j].b;
                else if (as->joints[j].b == u) v = as->joints[j].a;
                if (v >= 0 && in[v] && comp_of[v] < 0) {
                    comp_of[v] = nc;
                    stack[sp++] = v;
                }
            }
        }
        nc++;
    }
    return nc;
}

static void setup_body(World *w, int bi, const int *parts, int np) {
    SimBody *b = &w->bodies[bi];
    b->active = 1;
    b->np = np;
    for (int k = 0; k < np; k++) {
        b->parts[k] = parts[k];
        w->part_body[parts[k]] = bi;
    }
    body_massprops(w, b);
    body_tree(w, b);
    body_name(w, b, bi);
}

/* split body bi after joint breaks; children inherit the rigid velocity field */
static void split_body(World *w, int bi) {
    SimBody old = w->bodies[bi];
    int comp_of[MAX_SP];
    int nc = components(w, old.parts, old.np, comp_of);
    if (nc <= 1) {
        body_tree(w, &w->bodies[bi]); /* tree changes even without splitting (redundant joints) */
        return;
    }
    M3 R = body_R(&old);
    V3 wworld = m3_mulv(R, old.w);
    /* component containing the old root keeps the slot */
    int rootc = comp_of[old.root];
    for (int c = 0; c < nc; c++) {
        int parts[MAX_SP], np = 0;
        for (int k = 0; k < old.np; k++)
            if (comp_of[old.parts[k]] == c) parts[np++] = old.parts[k];
        int slot;
        if (c == rootc) slot = bi;
        else {
            if (w->nbodies >= MAX_BODIES) continue;
            slot = w->nbodies++;
        }
        SimBody *nb = &w->bodies[slot];
        memset(nb, 0, sizeof *nb);
        setup_body(w, slot, parts, np);
        V3 r = m3_mulv(R, v3_sub(nb->cg_asm, old.cg_asm));
        nb->pos = v3_add(old.pos, r);
        nb->q = old.q;
        nb->vel = v3_add(old.vel, v3_cross(wworld, r));
        nb->w = old.w;
        nb->gust = old.gust;
        if (c == rootc) {
            /* the main piece keeps its flight history */
            nb->t_start = old.t_start;
            nb->start_pos = old.start_pos;
            nb->max_alt = old.max_alt;
            nb->max_speed = old.max_speed;
            nb->stall_cool = old.stall_cool;
        } else {
            nb->t_start = w->t;
            nb->start_pos = nb->pos;
            nb->max_alt = nb->pos.z;
            nb->max_speed = v3_len(nb->vel);
        }
        nb->contact = old.contact;
    }
    refresh_names(w);
}

/* ------------------------------------------------------------ init */
static double band_force(const World *w, double L) {
    if (L <= w->band_L0) return 0;
    double lam = L / w->band_L0;
    return w->band_k * (lam - 1 / (lam * lam)) * w->band_eff;
}

void world_init(World *w, Assembly *as, const EnvSpec *env, const LaunchSpec *ls, double trim_speed,
                double trim_alpha) {
    RecFrame *rec = w->rec;
    int cap = w->rec_cap;
    memset(w, 0, sizeof *w);
    w->rec = rec;
    w->rec_cap = cap;
    if (!w->rec) {
        w->rec_cap = MAX_REC_FRAMES;
        w->rec = calloc((size_t)w->rec_cap, sizeof(RecFrame));
        if (!w->rec) w->rec_cap = 0;
    }
    w->as = as;
    w->env = *env;
    w->launch = *ls;
    w->dt = 1.0 / 2000.0;
    w->rho = air_density(env->elevation, env->temp_c);
    w->mu = air_viscosity(env->temp_c);
    w->rec_dt = 1.0 / 60.0;
    w->max_time = 240;
    rng_seed(&w->rng, env->seed ? env->seed : 1);

    /* bodies from connected components */
    int all[MAX_SP];
    for (int k = 0; k < as->nparts; k++) all[k] = k;
    int comp_of[MAX_SP];
    int nc = components(w, all, as->nparts, comp_of);
    for (int c = 0; c < nc && w->nbodies < MAX_BODIES; c++) {
        int parts[MAX_SP], np = 0;
        for (int k = 0; k < as->nparts; k++)
            if (comp_of[k] == c) parts[np++] = k;
        setup_body(w, w->nbodies++, parts, np);
    }
    refresh_names(w);

    /* launch pose: assembly CG at launch point */
    double speed = ls->speed, angle = ls->angle, aoa = ls->aoa;
    if (ls->kind == LAUNCH_DROP) {
        if (speed <= 0) speed = trim_speed > 0 ? trim_speed : 6;
        if (aoa == 0) aoa = trim_alpha * RAD2DEG;
    }
    Quat q = quat_from_euler(ls->bank * DEG2RAD, (angle + aoa) * DEG2RAD, ls->heading * DEG2RAD);
    V3 dir = v3(cos(angle * DEG2RAD) * cos(ls->heading * DEG2RAD), cos(angle * DEG2RAD) * sin(ls->heading * DEG2RAD),
                sin(angle * DEG2RAD));
    V3 hdir = v3(cos(ls->heading * DEG2RAD), sin(ls->heading * DEG2RAD), 0);
    V3 origin = v3(0, 0, ls->height);
    V3 vel0 = v3_scale(dir, speed);
    w->on_launcher = 0;
    w->launch_body = 0;
    if (ls->kind == LAUNCH_CATAPULT) {
        vel0 = v3(0, 0, 0);
        const RubberBand *rb = band_by_id(ls->band);
        int strands = ls->strands < 1 ? 1 : ls->strands;
        w->band_L0 = rb->loop_length;
        w->band_k = 2.0 * strands * rb->width * rb->thickness * rb->E / 3.0;
        w->band_eff = rb->efficiency;
        double L = w->band_L0 + ls->stretch;
        w->band_maxL = w->band_L0 * (1 + rb->max_strain);
        V3 hook = as->hook_part >= 0 ? as->hook : as->cg;
        V3 hookw = v3_add(origin, quat_rotate(q, v3_sub(hook, as->cg)));
        w->anchor = v3_madd(hookw, dir, L);
        w->on_launcher = 1;
        if (L > w->band_maxL) {
            w->band_k = 0;
            add_event(w, EV_BAND_SNAP, -1, -1, "Band snapped: %.0f%% stretch exceeds the ~%.0f%% limit",
                      (L / w->band_L0 - 1) * 100, rb->max_strain * 100);
        }
    } else if (ls->kind == LAUNCH_HIGHSTART) {
        double L = ls->hs_line + ls->hs_rubber * 3.0;
        w->anchor = v3_madd(v3(0, 0, 0), hdir, L);
        w->anchor.z = world_ground(w, w->anchor.x, w->anchor.y);
        w->band_L0 = ls->hs_rubber;
        w->band_k = ls->hs_pull / (3.0 - 1.0 / 9.0);
        w->band_eff = 1.0;
        w->on_launcher = 1;
    }
    for (int i = 0; i < w->nbodies; i++) {
        SimBody *b = &w->bodies[i];
        b->q = q;
        b->pos = v3_add(origin, quat_rotate(q, v3_sub(b->cg_asm, as->cg)));
        b->vel = vel0;
        b->w = v3(0, 0, 0);
        b->start_pos = b->pos;
        b->max_alt = b->pos.z;
        b->t_start = 0;
    }
    /* the launch body is the one containing the hook part (or the heaviest) */
    if (as->hook_part >= 0) w->launch_body = w->part_body[as->hook_part];
    if (ls->kind == LAUNCH_HAND || ls->kind == LAUNCH_DROP) w->t_launch = 0;
    else w->t_launch = -1;
    add_event(w, EV_LAUNCH, 0, -1, "%s", launch_name(ls->kind));
    if (nc > 1) {
        for (int i = 0; i < w->nbodies; i++)
            if (!w->bodies[i].is_main)
                add_event(w, EV_INFO, i, -1, "'%s' is not attached and falls away", w->bodies[i].name);
    }
    world_record(w);
}

void world_free(World *w) {
    free(w->rec);
    w->rec = NULL;
    w->rec_cap = 0;
}

/* ------------------------------------------------------------ vortices */
static V3 seg_induced(V3 P, V3 A, V3 B, double gamma, double core) {
    V3 r1 = v3_sub(P, A), r2 = v3_sub(P, B), r0 = v3_sub(B, A);
    V3 c = v3_cross(r1, r2);
    double l1 = v3_len(r1), l2 = v3_len(r2);
    if (l1 < 1e-9 || l2 < 1e-9) return v3(0, 0, 0);
    double c2 = v3_len2(c) + sq(core) * v3_len2(r0);
    if (c2 < 1e-18) return v3(0, 0, 0);
    double k = gamma / (4 * M_PI) / c2 * v3_dot(r0, v3_sub(v3_scale(r1, 1 / l1), v3_scale(r2, 1 / l2)));
    return v3_scale(c, k);
}

static V3 horseshoe_induced(V3 P, V3 a, V3 b, V3 u, double g, double core) {
    V3 ai = v3_madd(a, u, WAKE_LEN), bi = v3_madd(b, u, WAKE_LEN);
    V3 v = seg_induced(P, ai, a, g, core);
    v = v3_add(v, seg_induced(P, a, b, g, core));
    v = v3_add(v, seg_induced(P, b, bi, g, core));
    return v;
}

void world_update_induced(World *w) {
    const Assembly *as = w->as;
    /* horseshoe geometry and circulation */
    for (int h = 0; h < as->nhs; h++) {
        const Horseshoe *hs = &as->hs[h];
        const SimBody *b = &w->bodies[w->part_body[hs->part]];
        w->hs_on[h] = 0;
        if (!b->active || b->landed) continue;
        V3 A = world_part_point(w, hs->part, hs->a), B = world_part_point(w, hs->part, hs->b);
        V3 air = v3_sub(world_wind(w, b->pos), b->vel);
        double V = v3_len(air);
        if (V < 0.5) continue;
        V3 u = v3_scale(air, 1.0 / V);
        V3 ab = v3_sub(B, A);
        double lperp = v3_len(v3_sub(ab, v3_scale(u, v3_dot(ab, u))));
        if (lperp < 1e-4) continue;
        double L = 0;
        for (int i = 0; i < hs->nstrip; i++) L += w->slift[hs->strip0 + i];
        w->hs_gamma[h] = L / (w->rho * V * lperp);
        w->hs_a[h] = A;
        w->hs_b[h] = B;
        w->hs_u[h] = u;
        w->hs_on[h] = 1;
    }
    for (int s = 0; s < as->nstrips; s++) {
        const Strip *st = &as->strips[s];
        const SimBody *b = &w->bodies[w->part_body[st->part]];
        if (!b->active || b->landed) {
            w->vind[s] = v3(0, 0, 0);
            continue;
        }
        V3 P = world_part_point(w, st->part, st->p);
        double gz = world_ground(w, P.x, P.y);
        int own_dpart = as->parts[st->part].dpart;
        V3 v = v3(0, 0, 0);
        for (int h = 0; h < as->nhs; h++) {
            if (!w->hs_on[h]) continue;
            const Horseshoe *hs = &as->hs[h];
            double d2 = v3_len2(v3_sub(P, w->hs_a[h]));
            double far = 30 * (hs->span + 0.1);
            if (d2 > far * far) continue;
            if (hs->dpart != own_dpart || w->part_body[hs->part] != w->part_body[st->part])
                v = v3_add(v, horseshoe_induced(P, w->hs_a[h], w->hs_b[h], w->hs_u[h], w->hs_gamma[h], hs->core));
            /* ground image (acts on everything, including its own surface) */
            double hA = w->hs_a[h].z - gz;
            if (hA < 4 * (hs->span + 0.05)) {
                V3 ai = w->hs_a[h], bi = w->hs_b[h], ui = w->hs_u[h];
                ai.z = 2 * gz - ai.z;
                bi.z = 2 * gz - bi.z;
                ui.z = -ui.z;
                v = v3_add(v, horseshoe_induced(P, ai, bi, ui, -w->hs_gamma[h], hs->core));
            }
        }
        /* clamp to something physical */
        double lv = v3_len(v);
        if (lv > 5) v = v3_scale(v, 5 / lv);
        w->vind[s] = v;
    }
}

/* ------------------------------------------------------------ step */
static void apply_world_force(World *w, int sp, V3 Pworld, V3 Fworld) {
    /* convert to body frame, moment about part CG */
    SimBody *b = &w->bodies[w->part_body[sp]];
    V3 Fb = quat_rotate_inv(b->q, Fworld);
    V3 pb = v3_add(b->cg_asm, quat_rotate_inv(b->q, v3_sub(Pworld, b->pos)));
    w->Fp[sp] = v3_add(w->Fp[sp], Fb);
    w->Mp[sp] = v3_add(w->Mp[sp], v3_cross(v3_sub(pb, w->as->parts[sp].cg), Fb));
}

static void contacts(World *w, SimBody *b, int bi) {
    const Assembly *as = w->as;
    double om, zeta, mu;
    if (w->env.venue == VENUE_GYM) {
        om = 260; /* wooden floor */
        zeta = 0.35;
        mu = 0.35;
    } else {
        om = 75; /* grass: a nose or wingtip sinks ~4-6 cm into it at landing speeds */
        zeta = 0.7;
        mu = 0.6;
    }
    int any = 0;
    M3 R = body_R(b);
    V3 ww = m3_mulv(R, b->w);
    M3 Iinv_w = m3_mul(m3_mul(R, b->Iinv), m3_transpose(R));
    for (int k = 0; k < b->np; k++) {
        int sp = b->parts[k];
        const SimPart *p = &as->parts[sp];
        w->contact_part[sp] = 0;
        for (int c = 0; c < p->ncoll; c++) {
            const CollSphere *cs = &as->coll[p->coll0 + c];
            V3 P = v3_add(b->pos, m3_mulv(R, v3_sub(cs->p, b->cg_asm)));
            /* planes: ground (+ gym walls / ceiling) */
            V3 nrm[6];
            double dep[6];
            int np = 0;
            double gz = world_ground(w, P.x, P.y);
            V3 gn = ground_normal(w, P.x);
            dep[np] = cs->r - (P.z - gz) * gn.z;
            nrm[np++] = gn;
            if (w->env.venue == VENUE_GYM) {
                dep[np] = cs->r - (P.x + 6);
                nrm[np++] = v3(1, 0, 0);
                dep[np] = cs->r - (34 - P.x);
                nrm[np++] = v3(-1, 0, 0);
                dep[np] = cs->r - (P.y + 12);
                nrm[np++] = v3(0, 1, 0);
                dep[np] = cs->r - (12 - P.y);
                nrm[np++] = v3(0, -1, 0);
                dep[np] = cs->r - (9.0 - P.z);
                nrm[np++] = v3(0, 0, -1);
            }
            for (int q = 0; q < np; q++) {
                if (dep[q] <= 0) continue;
                any = 1;
                w->contact_part[sp] = 1;
                V3 n = nrm[q];
                V3 r = v3_sub(v3_madd(P, n, -cs->r), b->pos);
                V3 vp = v3_add(b->vel, v3_cross(ww, r));
                double vn = v3_dot(vp, n);
                /* effective mass of the body at this contact point along n: keeps the contact
                 * dynamics the same wherever the glider touches (nose, wingtip or fin) */
                V3 rn = v3_cross(r, n);
                double inv_meff = 1.0 / b->mass + v3_dot(rn, m3_mulv(Iinv_w, rn));
                double meff = 1.0 / fmax(inv_meff, 1e-9);
                double kc = meff * om * om;
                double cdamp = 2 * zeta * meff * om;
                double d = fmin(dep[q], 0.05);
                double Fn = kc * d - cdamp * vn;
                if (Fn < 0) Fn = 0;
                V3 vt = v3_sub(vp, v3_scale(n, vn));
                double lvt = v3_len(vt);
                V3 Ft = v3_scale(vt, -mu * Fn / fmax(lvt, 0.05));
                V3 F = v3_add(v3_scale(n, Fn), Ft);
                apply_world_force(w, sp, v3_madd(P, n, -cs->r), F);
            }
        }
    }
    if (any && !b->contact) b->land_speed = v3_len(b->vel);
    b->contact = any;
    (void)bi;
}

static void body_collisions(World *w) {
    const Assembly *as = w->as;
    for (int i = 0; i < w->nbodies; i++) {
        SimBody *bi = &w->bodies[i];
        if (!bi->active) continue;
        for (int j = i + 1; j < w->nbodies; j++) {
            SimBody *bj = &w->bodies[j];
            if (!bj->active || (bi->landed && bj->landed)) continue;
            if (v3_len(v3_sub(bi->pos, bj->pos)) > 3.0) continue;
            M3 Ri = body_R(bi), Rj = body_R(bj);
            int hit = 0;
            double rel_speed = 0;
            for (int ki = 0; ki < bi->np; ki++) {
                const SimPart *pi = &as->parts[bi->parts[ki]];
                V3 ci_w = v3_add(bi->pos, m3_mulv(Ri, v3_sub(pi->bcenter, bi->cg_asm)));
                int near = 0;
                for (int kj = 0; kj < bj->np && !near; kj++) {
                    const SimPart *pj = &as->parts[bj->parts[kj]];
                    V3 cj_w = v3_add(bj->pos, m3_mulv(Rj, v3_sub(pj->bcenter, bj->cg_asm)));
                    if (v3_len(v3_sub(cj_w, ci_w)) < pi->bradius + pj->bradius) near = 1;
                }
                if (!near) continue;
                for (int ci = 0; ci < pi->ncoll; ci++) {
                    const CollSphere *a = &as->coll[pi->coll0 + ci];
                    V3 Pa = v3_add(bi->pos, m3_mulv(Ri, v3_sub(a->p, bi->cg_asm)));
                    for (int kj = 0; kj < bj->np; kj++) {
                        const SimPart *pj = &as->parts[bj->parts[kj]];
                        V3 cj_w = v3_add(bj->pos, m3_mulv(Rj, v3_sub(pj->bcenter, bj->cg_asm)));
                        if (v3_len(v3_sub(cj_w, Pa)) > pj->bradius + a->r) continue;
                        for (int cj = 0; cj < pj->ncoll; cj++) {
                            const CollSphere *c = &as->coll[pj->coll0 + cj];
                            V3 Pb = v3_add(bj->pos, m3_mulv(Rj, v3_sub(c->p, bj->cg_asm)));
                            V3 d = v3_sub(Pb, Pa);
                            double dist = v3_len(d), rr = a->r + c->r;
                            if (dist >= rr || dist < 1e-9) continue;
                            V3 n = v3_scale(d, 1 / dist);
                            V3 va = v3_add(bi->vel, v3_cross(m3_mulv(Ri, bi->w), v3_sub(Pa, bi->pos)));
                            V3 vb = v3_add(bj->vel, v3_cross(m3_mulv(Rj, bj->w), v3_sub(Pb, bj->pos)));
                            double vn = v3_dot(v3_sub(vb, va), n);
                            double mred = bi->mass * bj->mass / (bi->mass + bj->mass);
                            double om = 250;
                            double Fn = mred * om * om * (rr - dist) - 2 * 0.5 * mred * om * vn;
                            if (Fn < 0) Fn = 0;
                            V3 F = v3_scale(n, Fn);
                            apply_world_force(w, bj->parts[kj], Pb, F);
                            apply_world_force(w, bi->parts[ki], Pa, v3_neg(F));
                            hit = 1;
                            if (-vn > rel_speed) rel_speed = -vn;
                        }
                    }
                }
            }
            if (hit && rel_speed > 0.3) {
                int recent = 0;
                for (int e = w->nevents - 1; e >= 0 && e >= w->nevents - 6; e--)
                    if (w->events[e].kind == EV_COLLIDE && w->t - w->events[e].t < 0.5) recent = 1;
                if (!recent) {
                    add_event(w, EV_COLLIDE, i, -1, "%s and %s collide at %.1f m/s", bi->name, bj->name, rel_speed);
                    w->collisions++;
                }
            }
        }
    }
}

static void launcher_forces(World *w) {
    if (!w->on_launcher) return;
    const Assembly *as = w->as;
    int hp = as->hook_part >= 0 ? as->hook_part : w->bodies[w->launch_body].root;
    V3 hook = as->hook_part >= 0 ? as->hook : as->parts[hp].cg;
    w->launch_body = w->part_body[hp]; /* pieces may have broken off: keep pulling the hook */
    SimBody *b = &w->bodies[w->launch_body];
    V3 H = v3_add(b->pos, quat_rotate(b->q, v3_sub(hook, b->cg_asm)));
    V3 d = v3_sub(w->anchor, H);
    double L = v3_len(d);
    if (L < 1e-6) return;
    V3 u = v3_scale(d, 1 / L);
    if (w->launch.kind == LAUNCH_CATAPULT) {
        double F = band_force(w, L);
        if (F <= 0 || v3_dot(u, quat_rotate(b->q, v3(1, 0, 0))) < 0) {
            w->on_launcher = 0;
            w->t_launch = w->t;
            b->t_start = w->t;
            add_event(w, EV_OFF_LAUNCHER, w->launch_body, -1, "Off the catapult at %.1f m/s", v3_len(b->vel));
            return;
        }
        apply_world_force(w, hp, H, v3_scale(u, F));
    } else if (w->launch.kind == LAUNCH_HIGHSTART) {
        double rub = L - w->launch.hs_line;
        double F = 0;
        if (rub > w->band_L0) {
            double lam = rub / w->band_L0;
            F = w->band_k * (lam - 1 / (lam * lam));
        }
        V3 ub = quat_rotate_inv(b->q, u);
        int off = (ub.x < -0.05) || (F <= 0 && w->t > 0.5) || (w->t > 0.3 && H.z - w->anchor.z < 0.2);
        if (off) {
            w->on_launcher = 0;
            w->t_launch = w->t;
            b->t_start = w->t;
            add_event(w, EV_OFF_LAUNCHER, w->launch_body, -1, "Tow line released at %.1f m altitude", H.z);
            return;
        }
        /* line weight & drag ignored; tension along the line */
        apply_world_force(w, hp, H, v3_scale(u, F));
    }
}

static void magnet_residual(World *w) {
    const Assembly *as = w->as;
    for (int j = 0; j < as->njoints; j++) {
        const SimJoint *sj = &as->joints[j];
        if (!sj->is_magnet || !w->jbroken[j]) continue;
        int ba = w->part_body[sj->a], bb = w->part_body[sj->b];
        if (ba == bb) continue;
        V3 Pa = world_part_point(w, sj->a, sj->mag_pa), Pb = world_part_point(w, sj->b, sj->mag_pb);
        V3 d = v3_sub(Pb, Pa);
        double dist = v3_len(d);
        if (dist > 0.04 || dist < 1e-6) continue;
        V3 n = v3_scale(d, 1 / dist);
        double F = sj->pairs * magnet_force(&sj->mspec, dist);
        /* lever / servo keeps pushing through its stroke */
        if (w->jpush[j] > 0 && dist < sj->gap0 + 0.004) F -= w->jpush[j];
        apply_world_force(w, sj->b, Pb, v3_scale(n, -F));
        apply_world_force(w, sj->a, Pa, v3_scale(n, F));
    }
}

void world_aero_forces(World *w, V3 FpAero[MAX_SP]) {
    const Assembly *as = w->as;
    const double rho = w->rho, mu = w->mu;
    /* per-body frame quantities (computed once per step, not per strip) */
    M3 Rt[MAX_BODIES];
    V3 vb[MAX_BODIES], windb[MAX_BODIES];
    for (int i = 0; i < w->nbodies; i++) {
        SimBody *b = &w->bodies[i];
        if (!b->active || b->landed) continue;
        Rt[i] = m3_transpose(body_R(b));
        vb[i] = m3_mulv(Rt[i], b->vel);
        windb[i] = m3_mulv(Rt[i], v3_add(world_wind(w, b->pos), b->gust));
    }
    /* strips */
    for (int s = 0; s < as->nstrips; s++) {
        const Strip *st = &as->strips[s];
        int sp = st->part;
        int bi = w->part_body[sp];
        SimBody *b = &w->bodies[bi];
        if (!b->active || b->landed) continue;
        V3 r = v3_sub(st->p, b->cg_asm);
        V3 vpt_b = v3_add(vb[bi], v3_cross(b->w, r));
        V3 air_b = v3_add(windb[bi], m3_mulv(Rt[bi], w->vind[s]));
        V3 rel = v3_sub(air_b, vpt_b);
        V3 wp = v3_sub(rel, v3_scale(st->es, v3_dot(rel, st->es)));
        double V2 = v3_len2(wp);
        if (V2 < 1e-8) {
            w->slift[s] = 0;
            continue;
        }
        double V = sqrt(V2);
        double alpha = atan2(v3_dot(wp, st->en), -v3_dot(wp, st->ec));
        double Re = rho * V * st->chord / mu;
        SectionCoeffs c = aero_section_eval(&as->surf[st->surf], alpha, Re, st->flap);
        V3 d = v3_scale(wp, 1 / V);
        V3 l = v3_cross(d, st->es);
        double qS = 0.5 * rho * V2 * st->chord * st->width;
        /* pressure forces follow the velocity normal to the sweep line (simple sweep theory);
         * skin friction acts on the whole velocity along the surface, spanwise flow included */
        V3 vs = v3_sub(rel, v3_scale(st->en, v3_dot(rel, st->en)));
        double Vs2 = v3_len2(vs);
        V3 F = v3_add(v3_scale(l, qS * c.cl), v3_scale(d, qS * (c.cd - c.cd0 * (1 - c.stall))));
        if (Vs2 > 1e-12) F = v3_madd(F, v3_scale(vs, 1 / sqrt(Vs2)), 0.5 * rho * Vs2 * st->chord * st->width * c.cd0 * (1 - c.stall));
        V3 M = v3_scale(st->es, qS * st->chord * c.cm);
        w->Fp[sp] = v3_add(w->Fp[sp], F);
        FpAero[sp] = v3_add(FpAero[sp], F);
        w->Mp[sp] = v3_add(w->Mp[sp], v3_add(M, v3_cross(v3_sub(st->p, as->parts[sp].cg), F)));
        w->slift[s] = qS * c.cl;
        w->sstall[s] = c.stall;
        w->salpha[s] = alpha;
    }
    /* fuselage stations */
    for (int i = 0; i < as->nstat; i++) {
        const BodyStation *bs = &as->stat[i];
        int sp = bs->part;
        int bi = w->part_body[sp];
        SimBody *b = &w->bodies[bi];
        if (!b->active || b->landed) continue;
        V3 r = v3_sub(bs->p, b->cg_asm);
        V3 vpt_b = v3_add(vb[bi], v3_cross(b->w, r));
        V3 rel = v3_sub(windb[bi], vpt_b);
        double V = v3_len(rel);
        if (V < 1e-4) continue;
        double va = v3_dot(rel, bs->ex); /* axial (negative when flying forward) */
        double vy = v3_dot(rel, bs->ey), vz = v3_dot(rel, bs->ez);
        double vperp = sqrt(vy * vy + vz * vz);
        double Re = fmax(rho * V * bs->length / mu, 1000);
        double cf = skin_friction_cf(Re);
        double q = 0.5 * rho;
        V3 F = v3(0, 0, 0);
        /* skin friction along the axis + nose pressure drag */
        double fax = q * fabs(va) * va * (cf * bs->perim * bs->dx * 1.1 + bs->cd_front * bs->frontal);
        F = v3_madd(F, bs->ex, fax);
        /* viscous crossflow (Allen & Perkins) */
        F = v3_madd(F, bs->ey, q * vperp * vy * bs->cdc_y * bs->h * bs->dx);
        F = v3_madd(F, bs->ez, q * vperp * vz * bs->cdc_z * bs->w * bs->dx);
        /* slender-body potential normal force on the growing forebody */
        double vax = fabs(va);
        F = v3_madd(F, bs->ey, rho * vax * vy * bs->dSa_y);
        F = v3_madd(F, bs->ez, rho * vax * vz * bs->dSa_z);
        w->Fp[sp] = v3_add(w->Fp[sp], F);
        FpAero[sp] = v3_add(FpAero[sp], F);
        w->Mp[sp] = v3_add(w->Mp[sp], v3_cross(v3_sub(bs->p, as->parts[sp].cg), F));
    }
}

void world_joint_loads(World *w, SimBody *b, int bi, const V3 *FpAero, V3 a_b, V3 al_b, int *brk, int *nbrk) {
    const Assembly *as = w->as;
    V3 om = b->w;
    double tsince = w->t_launch >= 0 ? w->t - w->t_launch : -1;
    for (int k = 0; k < b->ntj; k++) {
        int j = b->tj[k];
        const SimJoint *sj = &as->joints[j];
        V3 F = v3(0, 0, 0), M = v3(0, 0, 0);
        V3 rJ = v3_sub(sj->p, b->cg_asm);
        int in_contact = 0;
        for (int q = 0; q < b->np; q++) {
            int sp = b->parts[q];
            if (!(b->sub[k][sp >> 6] & (1ULL << (sp & 63)))) continue;
            const SimPart *p = &as->parts[sp];
            V3 ri = v3_sub(p->cg, b->cg_asm);
            V3 ai = v3_add(a_b, v3_add(v3_cross(al_b, ri), v3_cross(om, v3_cross(om, ri))));
            V3 Ri = v3_sub(v3_scale(ai, p->mass), w->Fp[sp]);
            F = v3_add(F, Ri);
            V3 Iw = m3_mulv(p->I, om);
            M = v3_add(M, v3_cross(v3_sub(ri, rJ), Ri));
            M = v3_add(M, v3_add(m3_mulv(p->I, al_b), v3_cross(om, Iw)));
            M = v3_sub(M, w->Mp[sp]);
            if (w->contact_part[sp]) in_contact = 1;
        }
        V3 n = b->sub_flip[k] ? v3_neg(sj->n) : sj->n;
        V3 l = sj->l;
        V3 wv = v3_cross(n, l);
        double T = -v3_dot(F, n);
        double S = v3_len(v3_sub(F, v3_scale(n, v3_dot(F, n))));
        double Ml = fabs(v3_dot(M, l)), Mw = fabs(v3_dot(M, wv)), Mt = fabs(v3_dot(M, n));
        double U;
        if (sj->is_magnet) {
            /* release mechanism push */
            double push = 0;
            int armed = tsince >= 0;
            int locked = (sj->rel == REL_TIMER_TRIGGER) && !w->probe && (!armed || tsince < sj->timer_s);
            if ((sj->rel == REL_AERO_TRIGGER || sj->rel == REL_TIMER_TRIGGER) && (armed || w->probe) && !locked) {
                V3 Ft = v3(0, 0, 0);
                for (int t = 0; t < 2; t++)
                    if (sj->trig_sp[t] >= 0 && w->part_body[sj->trig_sp[t]] == bi) Ft = v3_add(Ft, FpAero[sj->trig_sp[t]]);
                /* lift of the trigger that pulls its side away from the other */
                int trig_on_b = sj->trig_sp[0] >= 0 && (b->sub[k][sj->trig_sp[0] >> 6] & (1ULL << (sj->trig_sp[0] & 63)));
                double lift = v3_dot(Ft, n) * (trig_on_b ? 1 : -1);
                double mom = fmax(0, lift) * sj->trig_arm;
                if (sj->kicker) {
                    if (mom > sj->preload && !w->probe) w->jtripped[j] = 1;
                    if (w->jtripped[j]) push = sj->push_force;
                } else if (mom > sj->preload) {
                    push = (mom - sj->preload) / sj->lever_arm;
                }
            }
            if (sj->rel == REL_TIMER && armed && tsince >= sj->timer_s && !w->probe) push = sj->push_force;
            if (sj->rel == REL_MANUAL && w->manual_release && !w->probe) push = sj->push_force;
            if (push > 0 && w->jpush[j] <= 0 && !w->probe)
                add_event(w, EV_TRIGGER, bi, j, "%s: %s pushes %.2f N", sj->name,
                          sj->rel == REL_TIMER ? "timer kicker" : (sj->rel == REL_MANUAL ? "radio servo" :
                          (sj->kicker ? "airflow trigger tripped, kicker" : "airflow trigger lever")), push);
            w->jpush[j] = push;
            double Tcap = sj->T_cap;
            U = (T + push) / Tcap + Mw / fmax(sj->Mw_cap, 1e-9) + Ml / fmax(sj->Ml_cap, 1e-9);
            double slip = S / (sj->friction * fmax(0, Tcap - T) + sj->peg + 1e-9);
            if (slip > U) U = slip;
            if (locked) U *= 0.1; /* mechanical lock carries the load until the timer frees it */
        } else {
            /* Norris / Tsai-Hill style interaction: normal-stress utilisations (tension and both
             * bending moments act on the same section) add linearly, shear utilisations (shear
             * force and torsion) add linearly, and the two combine quadratically */
            double kb = in_contact ? (1 - 0.4 * sj->brittleness) : 1.0;
            double un = (fmax(0, T) / sj->T_cap + Ml / sj->Ml_cap + Mw / sj->Mw_cap) / kb;
            double us = (S / sj->S_cap + Mt / sj->Mt_cap) / kb;
            U = sqrt(un * un + us * us);
        }
        if (U < 0) U = 0;
        /* 1 ms low-pass: material rate sensitivity / removes single-step contact spikes */
        double a = w->dt / (w->dt + 0.001);
        w->jutil[j] += a * (U - w->jutil[j]);
        w->jT[j] = T;
        w->jS[j] = S;
        w->jM[j] = sqrt(Ml * Ml + Mw * Mw);
        if (w->probe) w->jutil[j] = U;
        if (w->jutil[j] > w->jutil_max[j]) w->jutil_max[j] = w->jutil[j];
        if (w->jutil[j] >= 1.0 && *nbrk < MAX_SJ) brk[(*nbrk)++] = j;
    }
}

void world_step(World *w) {
    if (w->finished) return;
    Assembly *as = w->as;
    const double dt = w->dt;
    static V3 FpAero[MAX_SP];

    /* turbulence per body */
    for (int i = 0; i < w->nbodies; i++) {
        SimBody *b = &w->bodies[i];
        if (!b->active || b->landed) continue;
        double sig = w->env.venue == VENUE_GYM ? 0.03 * w->env.turbulence
                                               : w->env.turbulence * fmax(w->env.wind_speed, 0.8) * 0.5;
        double V = fmax(v3_len(b->vel), 1.0);
        double tau = 15.0 / V;
        double e = exp(-dt / tau), sg = sig * sqrt(1 - e * e);
        b->gust.x = b->gust.x * e + sg * rng_gauss(&w->rng);
        b->gust.y = b->gust.y * e + sg * rng_gauss(&w->rng);
        b->gust.z = b->gust.z * e + 0.6 * sg * rng_gauss(&w->rng);
    }

    /* clear & gravity */
    for (int k = 0; k < as->nparts; k++) {
        SimBody *b = &w->bodies[w->part_body[k]];
        w->Fp[k] = quat_rotate_inv(b->q, v3(0, 0, -G0 * as->parts[k].mass));
        w->Mp[k] = v3(0, 0, 0);
        FpAero[k] = v3(0, 0, 0);
        w->contact_part[k] = 0;
    }
    if (w->step % INDUCED_EVERY == 0) world_update_induced(w);
    world_aero_forces(w, FpAero);
    for (int i = 0; i < w->nbodies; i++)
        if (w->bodies[i].active && !w->bodies[i].landed) contacts(w, &w->bodies[i], i);
    launcher_forces(w);
    magnet_residual(w);
    body_collisions(w);

    int brk[MAX_SJ], nbrk = 0;
    for (int i = 0; i < w->nbodies; i++) {
        SimBody *b = &w->bodies[i];
        if (!b->active || b->landed) continue;
        V3 F = v3(0, 0, 0), M = v3(0, 0, 0);
        for (int k = 0; k < b->np; k++) {
            int sp = b->parts[k];
            F = v3_add(F, w->Fp[sp]);
            M = v3_add(M, v3_add(w->Mp[sp], v3_cross(v3_sub(as->parts[sp].cg, b->cg_asm), w->Fp[sp])));
        }
        V3 a_b = v3_scale(F, 1.0 / b->mass);
        V3 Iw = m3_mulv(b->I, b->w);
        V3 al_b = m3_mulv(b->Iinv, v3_sub(M, v3_cross(b->w, Iw)));
        world_joint_loads(w, b, i, FpAero, a_b, al_b, brk, &nbrk);
        /* integrate (semi-implicit Euler) */
        V3 a_w = quat_rotate(b->q, a_b);
        b->acc = a_w;
        b->vel = v3_madd(b->vel, a_w, dt);
        b->pos = v3_madd(b->pos, b->vel, dt);
        b->w = v3_madd(b->w, al_b, dt);
        Quat wq = {0, b->w.x, b->w.y, b->w.z};
        Quat dq = quat_mul(b->q, wq);
        b->q.w += 0.5 * dt * dq.w;
        b->q.x += 0.5 * dt * dq.x;
        b->q.y += 0.5 * dt * dq.y;
        b->q.z += 0.5 * dt * dq.z;
        b->q = quat_normalize(b->q);
        /* diagnostics */
        V3 air = quat_rotate_inv(b->q, v3_sub(v3_add(world_wind(w, b->pos), b->gust), b->vel));
        b->airspeed = v3_len(air);
        b->alpha = atan2(air.z, -air.x);
        b->beta = atan2(air.y, -air.x);
        b->load_n = (a_b.z + quat_rotate_inv(b->q, v3(0, 0, G0)).z) / G0;
        if (b->pos.z > b->max_alt) b->max_alt = b->pos.z;
        double sp = v3_len(b->vel);
        if (sp > b->max_speed && w->t_launch >= 0) b->max_speed = sp;
    }

    /* joint failures */
    if (nbrk > 0) {
        int touched[MAX_BODIES] = {0};
        for (int k = 0; k < nbrk; k++) {
            int j = brk[k];
            if (w->jbroken[j]) continue;
            const SimJoint *sj = &as->joints[j];
            w->jbroken[j] = 1;
            int bi = w->part_body[sj->a];
            touched[bi] = 1;
            SimBody *b = &w->bodies[bi];
            if (sj->is_magnet) {
                add_event(w, EV_RELEASE, bi, j, "%s released at %.1f m/s, %.1f m up%s", sj->name, v3_len(b->vel),
                          b->pos.z - world_ground(w, b->pos.x, b->pos.y), w->jpush[j] > 0 ? " (mechanism)" : "");
            } else {
                add_event(w, EV_BREAK, bi, j, "%s broke (%s) at %.1f m/s", sj->name, sj->weak, v3_len(b->vel));
            }
        }
        for (int i = 0; i < w->nbodies; i++)
            if (touched[i]) split_body(w, i);
    }

    w->t += dt;
    w->step++;

    /* landing / stall bookkeeping */
    int flying = 0;
    for (int i = 0; i < w->nbodies; i++) {
        SimBody *b = &w->bodies[i];
        if (!b->active) continue;
        if (b->landed) continue;
        flying++;
        double sp = v3_len(b->vel), om = v3_len(b->w);
        if (b->contact && sp < 0.2 && om < 1.0 && !(w->on_launcher && i == w->launch_body)) {
            b->still_t += dt;
            if (b->still_t > 0.35) {
                b->landed = 1;
                b->vel = v3(0, 0, 0);
                b->w = v3(0, 0, 0);
                b->land_t = w->t;
                b->land_pos = b->pos;
                double dx = b->pos.x - b->start_pos.x, dy = b->pos.y - b->start_pos.y;
                add_event(w, EV_LAND, i, -1, "%s landed: %.1f m from launch, %.1f s flight", b->name,
                          sqrt(sq(b->pos.x) + sq(b->pos.y)), w->t - fmax(b->t_start, 0));
                (void)dx;
                (void)dy;
            }
        } else {
            b->still_t = 0;
        }
        /* stall event for main bodies */
        b->stall_cool -= dt;
        if (b->is_main && w->t_launch >= 0 && w->t - w->t_launch > 0.3 && !b->contact) {
            double st = 0, n = 0;
            for (int k = 0; k < b->np; k++) {
                const SimPart *p = &as->parts[b->parts[k]];
                if (p->kind != PK_SURFACE || p->dpart != as->ref_part) continue;
                for (int s = 0; s < p->nstrip; s++) {
                    st += w->sstall[p->strip0 + s];
                    n++;
                }
            }
            b->stall = n > 0 ? st / n : 0;
            if (b->stall > 0.6 && b->stall_cool <= 0) {
                add_event(w, EV_STALL, i, -1, "%s stalled at %.1f m/s", b->name, b->airspeed);
                b->stall_cool = 2.0;
            }
        }
        /* fell through the world? */
        if (b->pos.z < world_ground(w, b->pos.x, b->pos.y) - 5) {
            b->landed = 1;
            b->land_t = w->t;
            b->land_pos = b->pos;
        }
    }
    if (w->t >= w->rec_next) world_record(w);
    if (flying == 0 || w->t > w->max_time) w->finished = 1;
}

void world_record(World *w) {
    w->rec_next = w->t + w->rec_dt;
    if (!w->rec || w->nrec >= w->rec_cap) return;
    RecFrame *f = &w->rec[w->nrec++];
    f->t = (float)w->t;
    f->nb = (unsigned char)w->nbodies;
    for (int k = 0; k < w->as->nparts; k++) f->part_body[k] = (unsigned char)w->part_body[k];
    for (int i = 0; i < w->nbodies && i < MAX_BODIES; i++) {
        const SimBody *b = &w->bodies[i];
        f->pos[i][0] = (float)b->pos.x;
        f->pos[i][1] = (float)b->pos.y;
        f->pos[i][2] = (float)b->pos.z;
        f->q[i][0] = (float)b->q.w;
        f->q[i][1] = (float)b->q.x;
        f->q[i][2] = (float)b->q.y;
        f->q[i][3] = (float)b->q.z;
        f->cg[i][0] = (float)b->cg_asm.x;
        f->cg[i][1] = (float)b->cg_asm.y;
        f->cg[i][2] = (float)b->cg_asm.z;
        f->speed[i] = (float)v3_len(b->vel);
        f->active[i] = (unsigned char)b->active;
    }
    for (int j = 0; j < w->as->njoints; j++) f->util[j] = (float)(w->jbroken[j] ? 1.0 : w->jutil[j]);
}

void world_advance(World *w, double seconds) {
    long n = (long)(seconds / w->dt + 0.5);
    for (long i = 0; i < n && !w->finished; i++) world_step(w);
}

/* ------------------------------------------------------------ probe */
void world_init_probe(World *w, Assembly *as, const EnvSpec *env) {
    EnvSpec e = *env;
    e.turbulence = 0;
    e.wind_speed = 0;
    e.thermal = 0;
    LaunchSpec ls;
    launch_default(&ls, LAUNCH_DROP);
    ls.height = 2000;
    w->rec = NULL;
    w->rec_cap = 1; /* suppress allocation */
    RecFrame dummy;
    w->rec = &dummy;
    world_init(w, as, &e, &ls, 5, 0);
    w->rec = NULL;
    w->rec_cap = 0;
    w->nrec = 0;
    w->probe = 1;
    w->nevents = 0;
    /* force a single rigid body containing every part */
    int all[MAX_SP];
    for (int k = 0; k < as->nparts; k++) all[k] = k;
    memset(w->bodies, 0, sizeof w->bodies);
    w->nbodies = 1;
    setup_body(w, 0, all, as->nparts);
    refresh_names(w);
    w->bodies[0].pos = v3(0, 0, 2000);
    w->bodies[0].q = quat_identity();
    w->t_launch = 0;
    w->t = 10; /* timers considered elapsed only if timer_s < 10 */
}

void world_probe_eval(World *w, V3 vel_b, V3 omega_b, Quat q, int gravity, V3 *F, V3 *M, V3 FpAero[MAX_SP]) {
    const Assembly *as = w->as;
    SimBody *b = &w->bodies[0];
    b->q = q;
    b->vel = quat_rotate(q, vel_b);
    b->w = omega_b;
    b->gust = v3(0, 0, 0);
    b->landed = 0;
    b->active = 1;
    for (int it = 0; it < 3; it++) {
        for (int k = 0; k < as->nparts; k++) {
            w->Fp[k] = gravity ? quat_rotate_inv(q, v3(0, 0, -G0 * as->parts[k].mass)) : v3(0, 0, 0);
            w->Mp[k] = v3(0, 0, 0);
            FpAero[k] = v3(0, 0, 0);
            w->contact_part[k] = 0;
        }
        if (it > 0) world_update_induced(w);
        world_aero_forces(w, FpAero);
    }
    V3 Ft = v3(0, 0, 0), Mt = v3(0, 0, 0);
    for (int k = 0; k < as->nparts; k++) {
        Ft = v3_add(Ft, w->Fp[k]);
        Mt = v3_add(Mt, v3_add(w->Mp[k], v3_cross(v3_sub(as->parts[k].cg, b->cg_asm), w->Fp[k])));
    }
    *F = Ft;
    *M = Mt;
}
