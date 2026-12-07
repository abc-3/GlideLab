/*
 * magnet.h - pull force between coaxial cylindrical NdFeB magnets.
 *
 * Uses the magnetic surface-charge ("Coulombian") model: each axially
 * magnetised cylinder is two uniformly charged discs (sigma = +/-Br/mu0).
 * The disc-disc interaction integral is evaluated with the closed-form
 * azimuthal integral (complete elliptic integral E) and a tangent
 * substitution that removes the near-contact singularity, so the model is
 * accurate from touching faces to the dipole far field.
 *
 * A steel counterpart (washer / disc) is handled with the method of images
 * (magnet vs. its mirror image at twice the gap) derated for thin steel,
 * which saturates.
 *
 * Real magnets have nickel plating (~15-25 um per face) and never touch
 * perfectly; a minimum 0.04 mm air gap is always included.
 */
#ifndef MAGNET_H
#define MAGNET_H

typedef struct {
    double Br;      /* T */
    double dia;     /* m */
    double thick;   /* m */
    int steel;      /* counterpart is steel (1) or an identical magnet (0) */
    double steel_t; /* m */
} MagnetSpec;

#define MAGNET_MIN_GAP 0.04e-3

/* Attraction in newtons at face-to-face air gap (m). Exact (slow-ish: ~0.3 ms). */
double magnet_force_exact(const MagnetSpec *m, double gap);
/* Cached, interpolated (log-spaced table up to 60 mm, then dipole tail). */
double magnet_force(const MagnetSpec *m, double gap);
/* Mass of one magnet, kg */
double magnet_mass(const MagnetSpec *m);
/* Far-field dipole approximation, for testing. */
double magnet_force_dipole(const MagnetSpec *m, double gap);

#endif
