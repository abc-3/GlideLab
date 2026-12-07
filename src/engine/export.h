/*
 * export.h - turn a design into things you can build from:
 *   <name>_templates.svg   1:1 cutting templates (print at 100%)
 *   <name>_build_sheet.md  bill of materials, weigh-in targets, assembly
 *                          order, balancing, magnet calibration, launching
 *   <name>_<part>.stl      3D-printable parts (printed structures only)
 *   <name>.glider          the design itself
 */
#ifndef EXPORT_H
#define EXPORT_H

#include "design.h"
#include "sim.h"

/* Returns number of files written (0 on failure). */
int export_plans(const Design *d, const char *outdir, const EnvSpec *env);

int export_svg_templates(const Design *d, const char *path);
int export_build_sheet(const Design *d, const char *path, const EnvSpec *env);
int export_stl_part(const Design *d, int dpart, int side, const char *path);

/* Make a file-system friendly slug from a name. */
void export_slug(const char *name, char *out, int cap);

#endif
