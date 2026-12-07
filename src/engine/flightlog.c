/*
 * flightlog.c - see flightlog.h
 */
#include "flightlog.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

static const char *k_ch[] = {"Free flight", "Longest distance", "Longest airtime", "Precision landing",
                             "Carrier release"};
static const char *k_help[] = {
    "Fly and experiment. Every flight is logged.",
    "Score = metres from the launch point to where the main glider lands.",
    "Score = seconds from launch to landing of the main glider.",
    "Score = 100 - 10 x metres from the target centre (red bullseye).",
    "Release the carried glider in the air; both must land without breaking or colliding. Score = combined airtime."};

const char *challenge_name(Challenge c) { return (c >= 0 && c < CH_COUNT) ? k_ch[c] : "?"; }
const char *challenge_help(Challenge c) { return (c >= 0 && c < CH_COUNT) ? k_help[c] : ""; }

void flight_summarize(const World *w, const Design *d, Challenge ch, double tx, double ty, FlightRecord *r) {
    memset(r, 0, sizeof *r);
    time_t now = time(NULL);
    strftime(r->date, sizeof r->date, "%Y-%m-%d %H:%M", localtime(&now));
    snprintf(r->design, sizeof r->design, "%s", d->name);
    snprintf(r->launch, sizeof r->launch, "%s", launch_name(w->launch.kind));
    snprintf(r->venue, sizeof r->venue, "%s", venue_name(w->env.venue));
    r->wind = w->env.wind_speed;
    r->challenge = ch;
    for (int i = 0; i < w->nbodies && r->nb < FL_MAXB; i++) {
        const SimBody *b = &w->bodies[i];
        if (!b->active || !b->is_main) continue;
        int k = r->nb++;
        snprintf(r->body[k], sizeof r->body[k], "%s", b->name);
        double tend = b->landed ? b->land_t : w->t;
        double t0 = w->t_launch >= 0 ? w->t_launch : 0;
        r->time_aloft[k] = tend - t0;
        r->distance[k] = hypot(b->pos.x, b->pos.y);
        if (b->max_alt > r->max_alt) r->max_alt = b->max_alt;
        if (b->max_speed > r->max_speed) r->max_speed = b->max_speed;
    }
    for (int e = 0; e < w->nevents; e++) {
        const SimEvent *ev = &w->events[e];
        if (ev->kind == EV_RELEASE && !r->released) {
            r->released = 1;
            r->release_t = ev->t;
            r->release_alt = ev->pos.z;
            r->release_speed = ev->speed;
        }
        if (ev->kind == EV_BREAK) r->breaks++;
        if (ev->kind == EV_COLLIDE) r->collisions++;
    }
    /* main glider = first main body */
    double dist0 = r->nb ? r->distance[0] : 0, time0 = r->nb ? r->time_aloft[0] : 0;
    const SimBody *m0 = NULL;
    for (int i = 0; i < w->nbodies; i++)
        if (w->bodies[i].active && w->bodies[i].is_main) {
            m0 = &w->bodies[i];
            break;
        }
    if (m0) r->target_dist = hypot(m0->pos.x - tx, m0->pos.y - ty);
    switch (ch) {
    case CH_DISTANCE:
        r->score = dist0;
        snprintf(r->verdict, sizeof r->verdict, "%.1f m", dist0);
        break;
    case CH_DURATION:
        r->score = time0;
        snprintf(r->verdict, sizeof r->verdict, "%.1f s aloft", time0);
        break;
    case CH_PRECISION:
        r->score = fmax(0, 100 - 10 * r->target_dist);
        snprintf(r->verdict, sizeof r->verdict, "%.2f m from the bullseye: %.0f points", r->target_dist, r->score);
        break;
    case CH_RELEASE: {
        double tot = 0;
        for (int k = 0; k < r->nb; k++) tot += r->time_aloft[k];
        int ok = r->released && r->breaks == 0 && r->collisions == 0 && r->nb >= 2;
        r->score = ok ? tot : 0;
        int has_magnet = 0;
        for (int j = 0; j < w->as->njoints; j++)
            if (w->as->joints[j].is_magnet) has_magnet = 1;
        if (!has_magnet) snprintf(r->verdict, sizeof r->verdict, "No magnetic release in this design - pick another challenge");
        else if (!r->released) snprintf(r->verdict, sizeof r->verdict, "No release - the stack landed together");
        else if (r->collisions) snprintf(r->verdict, sizeof r->verdict, "Released, but the gliders collided");
        else if (r->breaks) snprintf(r->verdict, sizeof r->verdict, "Released, but something broke");
        else snprintf(r->verdict, sizeof r->verdict, "Clean release at %.1f m! Combined airtime %.1f s", r->release_alt, tot);
        break;
    }
    default:
        r->score = time0;
        snprintf(r->verdict, sizeof r->verdict, "%.1f s, %.1f m", time0, dist0);
        break;
    }
}

/* one record per line, tab separated key=value pairs (human readable, easy to grep) */
int flightlog_append(const char *path, const FlightRecord *r) {
    FILE *f = fopen(path, "a");
    if (!f) return 0;
    fprintf(f, "date=%s\tdesign=%s\tlaunch=%s\tvenue=%s\twind=%.1f\tchallenge=%d\tscore=%.2f\tverdict=%s\treleased=%d\t"
               "breaks=%d\tcollisions=%d\tmax_alt=%.1f\tmax_speed=%.1f",
            r->date, r->design, r->launch, r->venue, r->wind, (int)r->challenge, r->score, r->verdict, r->released,
            r->breaks, r->collisions, r->max_alt, r->max_speed);
    for (int k = 0; k < r->nb; k++)
        fprintf(f, "\tbody%d=%s|%.2f|%.2f", k, r->body[k], r->time_aloft[k], r->distance[k]);
    if (r->notes[0]) fprintf(f, "\tnotes=%s", r->notes);
    fprintf(f, "\n");
    fclose(f);
    return 1;
}

static void getfield(const char *line, const char *key, char *out, int cap) {
    char pat[40];
    snprintf(pat, sizeof pat, "%s=", key);
    out[0] = 0;
    const char *p = line;
    while ((p = strstr(p, pat))) {
        if (p == line || p[-1] == '\t') break;
        p++;
    }
    if (!p) return;
    p += strlen(pat);
    int n = 0;
    while (*p && *p != '\t' && *p != '\n' && n < cap - 1) out[n++] = *p++;
    out[n] = 0;
}

int flightlog_load(const char *path, FlightRecord *out, int max) {
    FILE *f = fopen(path, "r");
    if (!f) return 0;
    char line[2048], v[256];
    int n = 0;
    while (fgets(line, sizeof line, f)) {
        FlightRecord r;
        memset(&r, 0, sizeof r);
        getfield(line, "date", r.date, sizeof r.date);
        getfield(line, "design", r.design, sizeof r.design);
        getfield(line, "launch", r.launch, sizeof r.launch);
        getfield(line, "venue", r.venue, sizeof r.venue);
        getfield(line, "verdict", r.verdict, sizeof r.verdict);
        getfield(line, "notes", r.notes, sizeof r.notes);
        getfield(line, "wind", v, sizeof v);
        r.wind = atof(v);
        getfield(line, "challenge", v, sizeof v);
        r.challenge = (Challenge)atoi(v);
        getfield(line, "score", v, sizeof v);
        r.score = atof(v);
        getfield(line, "released", v, sizeof v);
        r.released = atoi(v);
        getfield(line, "breaks", v, sizeof v);
        r.breaks = atoi(v);
        getfield(line, "collisions", v, sizeof v);
        r.collisions = atoi(v);
        getfield(line, "max_alt", v, sizeof v);
        r.max_alt = atof(v);
        for (int k = 0; k < FL_MAXB; k++) {
            char key[16];
            snprintf(key, sizeof key, "body%d", k);
            getfield(line, key, v, sizeof v);
            if (!v[0]) break;
            char *a = strchr(v, '|');
            if (!a) break;
            *a = 0;
            snprintf(r.body[k], sizeof r.body[k], "%.47s", v);
            r.time_aloft[k] = atof(a + 1);
            char *b = strchr(a + 1, '|');
            r.distance[k] = b ? atof(b + 1) : 0;
            r.nb = k + 1;
        }
        if (!r.date[0]) continue;
        if (n < max) out[n++] = r;
        else {
            memmove(out, out + 1, sizeof(FlightRecord) * (size_t)(max - 1));
            out[max - 1] = r;
        }
    }
    fclose(f);
    return n;
}

int flight_export_csv(const World *w, const char *path) {
    FILE *f = fopen(path, "w");
    if (!f) return 0;
    fprintf(f, "t,body,name,x,y,z,speed\n");
    for (int i = 0; i < w->nrec; i++) {
        const RecFrame *fr = &w->rec[i];
        for (int b = 0; b < fr->nb && b < MAX_BODIES; b++) {
            if (!fr->active[b]) continue;
            fprintf(f, "%.3f,%d,%s,%.3f,%.3f,%.3f,%.3f\n", fr->t, b, w->bodies[b].name, fr->pos[b][0], fr->pos[b][1],
                    fr->pos[b][2], fr->speed[b]);
        }
    }
    fclose(f);
    return 1;
}
