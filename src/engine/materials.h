/*
 * materials.h - real-world modelling materials, adhesives, magnets, ballast
 * and rubber used to build gliders.
 *
 * All values are SI.  Wood data are for air-dry (~12% MC) stock; balsa
 * properties scale strongly with density, so three common grades are listed.
 * Values are typical mid-range figures from the wood handbook / manufacturer
 * datasheets; the app lets the builder override mass with a measured value.
 */
#ifndef MATERIALS_H
#define MATERIALS_H

#define MAT_MAX 64
#define ADH_MAX 16
#define MAT_STOCK_MAX 10

typedef enum {
    MC_WOOD = 0,   /* balsa, cedar, basswood, spruce, ply */
    MC_PAPER,      /* construction paper, copy paper, cardstock */
    MC_FOAM,       /* depron, EPS, foam board */
    MC_PLASTIC,    /* 3D printing filaments, sheet plastic */
    MC_COMPOSITE,  /* carbon rod, bamboo */
    MC_FILM,       /* tissue / mylar covering */
    MC_METAL,      /* steel, brass, lead */
    MC_CLAY,       /* modelling clay */
    MC_MAGNET,     /* sintered NdFeB */
    MC_COUNT
} MatClass;

typedef struct {
    char id[24];
    char name[48];
    MatClass cls;
    double density;      /* kg/m^3 */
    double E;            /* Young's modulus along grain / print lines, Pa */
    double E_cross;      /* across grain / across layers, Pa */
    double mor;          /* bending strength (modulus of rupture) along grain, Pa */
    double mor_cross;    /* bending strength across grain / layers, Pa */
    double shear;        /* shear strength (substrate limit for glue joints), Pa */
    double tension_cross;/* tensile strength perpendicular to grain / layers, Pa */
    double roughness;    /* equivalent sand-grain roughness of the finished surface, m */
    double glue_factor;  /* bond efficiency multiplier (oily cedar < 1) */
    int printable;       /* 1 = FDM printable filament */
    int foam_sensitive;  /* 1 = dissolved by CA / solvent glues */
    double stock[MAT_STOCK_MAX]; /* commonly sold thicknesses, m */
    int nstock;
    char notes[200];
} Material;

typedef struct {
    char id[16];
    char name[40];
    double shear;        /* lap-shear strength, Pa */
    double tensile;      /* butt tensile strength, Pa */
    double film;         /* cured film thickness, m */
    double density;      /* cured density, kg/m^3 (solids) */
    double brittleness;  /* 0 = tough/flexible, 1 = brittle (impact knock-down) */
    int foam_safe;       /* 1 = safe on polystyrene foams */
    int plastic_ok;      /* 1 = bonds PLA/PETG/ABS */
    double cure_min;     /* handling time, minutes */
    char notes[160];
} Adhesive;

typedef struct {
    char id[8];
    double Br;           /* remanence, T */
} MagnetGrade;

typedef struct {
    char id[16];
    char name[40];
    double mass;         /* kg per item (0 => specified by user grams) */
    char material[24];
} BallastItem;

typedef struct {
    char id[16];
    char name[48];
    double width, thickness; /* m (flat band cross-section) */
    double loop_length;      /* relaxed length of the loop (half circumference), m */
    double E;                /* small-strain modulus of latex, Pa */
    double max_strain;       /* strain at which a band typically snaps */
    double efficiency;       /* energy returned / stored (hysteresis) */
} RubberBand;

/* ---- registry ---- */
void materials_init(void);                 /* load built-in tables */
int materials_load_file(const char *path); /* optional user overrides; returns count */
int mat_count(void);
const Material *mat_get(int idx);
int mat_find(const char *id);              /* -1 if not found */
const Material *mat_by_id(const char *id); /* falls back to medium balsa */

int adh_count(void);
const Adhesive *adh_get(int idx);
int adh_find(const char *id);
const Adhesive *adh_by_id(const char *id);

int magnet_grade_count(void);
const MagnetGrade *magnet_grade_get(int idx);
const MagnetGrade *magnet_grade_by_id(const char *id);

int ballast_count(void);
const BallastItem *ballast_get(int idx);
const BallastItem *ballast_by_id(const char *id);

int band_count(void);
const RubberBand *band_get(int idx);
const RubberBand *band_by_id(const char *id);

const char *matclass_name(MatClass c);

/* Bond efficiency of an adhesive on a substrate, 0..1 (0 = will not bond or
 * destroys the substrate).  *why receives a short explanation when < 1. */
double adhesive_compat(const Adhesive *a, const Material *m, const char **why);

/* Nearest commercially available stock thickness (m). */
double mat_snap_stock(const Material *m, double t);

#endif
