/*
 * flightlog.h - flight records, challenges and telemetry export.
 *
 * The conversation suggests a flight log ("record distance flown, flight
 * duration and any adjustments made") and friendly competitions (longest
 * distance, longest airtime, precision landing).  Every simulated flight can
 * be summarised into a FlightRecord, scored against a challenge, appended to
 * a plain-text log and its telemetry exported as CSV.
 */
#ifndef FLIGHTLOG_H
#define FLIGHTLOG_H

#include "sim.h"
#include "design.h"

typedef enum {
    CH_FREE = 0,   /* just fly */
    CH_DISTANCE,   /* furthest landing point of the main glider */
    CH_DURATION,   /* longest time aloft */
    CH_PRECISION,  /* land closest to the target */
    CH_RELEASE,    /* carrier + orbiter: clean mid-air release, both land intact */
    CH_COUNT
} Challenge;

#define FL_MAXB 4

typedef struct {
    char date[24];
    char design[64];
    char launch[40];
    char venue[32];
    double wind;
    Challenge challenge;
    int nb;
    char body[FL_MAXB][48];
    double time_aloft[FL_MAXB];
    double distance[FL_MAXB];
    double max_alt;
    double max_speed;
    int released;
    double release_t, release_alt, release_speed;
    int breaks, collisions;
    double target_dist;
    double score;
    char verdict[96];
    char notes[128];
} FlightRecord;

const char *challenge_name(Challenge c);
const char *challenge_help(Challenge c);

void flight_summarize(const World *w, const Design *d, Challenge ch, double tx, double ty, FlightRecord *r);
int flightlog_append(const char *path, const FlightRecord *r);
int flightlog_load(const char *path, FlightRecord *out, int max);
/* telemetry from the world's recording: t, body, x, y, z, speed */
int flight_export_csv(const World *w, const char *path);

#endif
