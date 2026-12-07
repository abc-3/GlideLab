/*
 * presets.h - built-in starting designs, based on the NASA orbiter / 747
 * conversation plus material variations.
 */
#ifndef PRESETS_H
#define PRESETS_H

#include "design.h"

typedef enum {
    PRESET_ORBITER = 0,   /* balsa Space Shuttle orbiter (double delta) */
    PRESET_CARRIER,       /* balsa 747 Shuttle Carrier with magnet cradle */
    PRESET_STACK,         /* 747 carrying the orbiter on magnets, timed release */
    PRESET_STACK_TRIGGER, /* same, with the spring-loaded airfoil trigger from the conversation */
    PRESET_KIDS,          /* simple child-friendly balsa glider (PVA, clay, slots) */
    PRESET_CEDAR_ORBITER, /* the orbiter built from cedar instead of balsa */
    PRESET_PAPER,         /* construction paper dart */
    PRESET_PRINTED,       /* 3D printed LW-PLA glider */
    PRESET_FOAM,          /* Depron + carbon boom glider */
    PRESET_COUNT
} PresetId;

const char *preset_name(PresetId id);
const char *preset_file(PresetId id); /* suggested file name */
void preset_build(PresetId id, Design *d);

#endif
