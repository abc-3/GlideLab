/*
 * design.h - the glider design data model.
 *
 * A Design is a set of Parts (lifting surfaces, fuselages, ballast) and the
 * Joints that adjoin them (glue joints of various styles, and magnetic
 * joints with optional release mechanisms).  Several gliders can live in one
 * design, separated by "group" (e.g. "747" and "Orbiter"); the magnetic joint
 * between the groups is what releases in flight.
 *
 * Design units: millimetres, degrees, grams.  Design frame: x aft from the
 * datum (usually the nose), y to starboard (right), z up.
 *
 * Everything here is plain-old-data so a Design can be copied with memcpy
 * (undo stack, flight snapshots).
 */
#ifndef DESIGN_H
#define DESIGN_H

#define MAX_PARTS 48
#define MAX_JOINTS 64
#define MAX_PANELS 4
#define MAX_PROFILE 40
#define NAME_LEN 32

typedef enum { PK_SURFACE = 0, PK_BODY, PK_BALLAST, PK_COUNT } PartKind;

typedef enum { ROLE_WING = 0, ROLE_HSTAB, ROLE_FIN, ROLE_CANARD, ROLE_WINGLET, ROLE_TRIGGER, ROLE_COUNT } SurfRole;

typedef enum {
    AF_FLAT_PLATE = 0, /* plain sheet */
    AF_CAMBERED_PLATE, /* sheet bent / steamed to a curve */
    AF_FLAT_BOTTOM,    /* Clark-Y like */
    AF_SYMMETRIC,      /* NACA 00xx like */
    AF_UNDERCAMBER,    /* concave lower surface (slow flyers) */
    AF_REFLEX,         /* reflexed trailing edge (flying wings) */
    AF_COUNT
} AirfoilType;

typedef enum {
    ST_SHEET = 0,    /* cut from sheet stock */
    ST_SOLID,        /* carved / hot-wired solid airfoil */
    ST_BUILT_UP,     /* ribs + spars + covering */
    ST_PRINTED,      /* FDM shell + infill */
    ST_FOLDED_PAPER, /* folded sheet, n layers */
    ST_COUNT
} StructKind;

typedef enum { EDGE_SQUARE = 0, EDGE_ROUNDED, EDGE_AIRFOILED, EDGE_COUNT } EdgeFinish;

typedef enum {
    CJ_BUTT = 0,    /* halves glued edge to edge */
    CJ_BRACE,       /* plus plywood dihedral brace */
    CJ_TAPE_WRAP,   /* plus glass / paper tape wrap */
    CJ_CONTINUOUS,  /* one-piece sheet (cracked & bent, or folded) */
    CJ_COUNT
} CenterJointKind;

typedef enum { BK_STICK = 0, BK_PROFILE, BK_LOFT, BK_TUBE, BK_COUNT } BodyKind;
typedef enum { BS_SOLID = 0, BS_HOLLOW, BS_PRINTED, BS_COUNT } BodyStruct;

typedef enum { JS_BUTT = 0, JS_SADDLE, JS_SLOT, JS_LAP, JS_MAGNET, JS_FOLD, JS_COUNT } JointStyle;
/* JS_FOLD: both parts are the same sheet folded / bent (paper darts, cracked-and-bent balsa) */

typedef enum {
    REL_NONE = 0,     /* magnets alone: releases when aero/inertial load beats the pull */
    REL_AERO_TRIGGER, /* spring-loaded airfoil trigger pushes the magnets apart above a speed */
    REL_TIMER,        /* timer (fuse / viscous timer) pushes the magnets apart */
    REL_MANUAL,       /* radio servo: press R in flight */
    REL_TIMER_TRIGGER,/* mechanical lock until the timer, then the airflow trigger (dual trigger) */
    REL_COUNT
} ReleaseKind;

typedef enum { CTR_MAGNET = 0, CTR_STEEL } Counterpart;

typedef struct {
    double span;      /* mm, measured along the panel (before dihedral) */
    double tip_chord; /* mm */
    double sweep;     /* deg, leading-edge sweep */
    double dihedral;  /* deg */
    double twist;     /* deg at panel tip (+ = leading edge up / wash-in) */
} Panel;

typedef struct {
    SurfRole role;
    int mirror;        /* 1 = symmetric left/right pair */
    double roll;       /* deg: 0 horizontal, 90 vertical fin */
    double incidence;  /* deg, + = leading edge up */
    double root_chord; /* mm */
    int npanels;
    Panel panel[MAX_PANELS];
    AirfoilType af;
    double thick_pct;  /* thickness / chord, % */
    double camber_pct; /* max camber / chord, % */
    StructKind st;
    char mat[24];       /* sheet / solid / frame / filament material */
    double sheet_t;     /* mm: sheet thickness (sheet, folded: per layer; built-up: rib stock) */
    int layers;         /* folded paper layers */
    char cover[24];     /* covering material for built-up */
    double rib_spacing; /* mm */
    double spar_w, spar_h; /* mm, main spar cross-section (built-up) */
    char spar_mat[24];
    double wall;        /* mm, printed wall */
    double infill;      /* %, printed infill */
    EdgeFinish le, te;
    double flap_chord;  /* fraction of chord (0 = no control surface) */
    double flap_defl;   /* deg, + = trailing edge down (elevator: down = nose down) */
    double flap_diff;   /* deg, differential: right +, left - (ailerons) */
    double flap_from, flap_to; /* fraction of semispan */
    CenterJointKind cj;
    char cj_adh[16];
    double decor_gsm;   /* paint / decals / markers, g per m^2 per side */
} SurfaceDef;

typedef struct {
    BodyKind kind;
    double length, width, height; /* mm; for PROFILE width = sheet thickness */
    int nprof;                    /* PROFILE outline, local mm: x aft from nose, z up */
    double prof_x[MAX_PROFILE], prof_z[MAX_PROFILE];
    double nose_len, tail_len; /* fraction of length (LOFT/TUBE) */
    double nose_blunt;         /* 0 sharp .. 1 blunt */
    double stripe_z, stripe_h; /* paint stripe (colour2): bottom and height as fractions of body height */
    BodyStruct st;
    char mat[24];
    double wall;   /* mm (hollow / printed) */
    double infill; /* % printed */
    double decor_gsm;
} BodyDef;

typedef struct {
    char item[16];  /* ballast item id */
    int count;      /* for discrete items */
    double grams;   /* for clay / lead */
} BallastDef;

typedef struct {
    char name[NAME_LEN];
    char group[NAME_LEN];
    PartKind kind;
    double pos[3];      /* mm: surface root leading edge / body nose / ballast centre */
    double measured_g;  /* 0 = use computed mass; >0 = builder's scale reading */
    unsigned int color;  /* paint colour 0xRRGGBB (0 = natural material colour) */
    unsigned int color2; /* secondary: underside of surfaces / stripe on bodies (0 = same) */
    SurfaceDef s;
    BodyDef b;
    BallastDef bl;
} Part;

typedef struct {
    char name[NAME_LEN];
    int a, b;           /* parent part, child part */
    JointStyle style;
    char adh[16];
    int auto_geom;      /* 1 = position, normal and bond size derived automatically */
    double pos[3];      /* mm */
    double normal[3];   /* parent -> child direction (design frame) */
    double axis[3];     /* bond length direction */
    double bond_len, bond_w; /* mm */
    /* magnet joint */
    char mag_grade[8];
    double mag_dia, mag_thick; /* mm */
    int mag_pairs;
    double mag_spacing;        /* mm between pairs (fore-aft) */
    double cover_a, cover_b;   /* mm of wood/paint between magnet faces and the mating plane */
    Counterpart counter;       /* child side: magnet or steel disc */
    double steel_thick;        /* mm */
    double measured_pull_g;    /* builder-measured pull per pair (0 = use model) */
    double friction;           /* face friction coefficient */
    double peg_shear;          /* N, locating pegs / cradle lips resisting sliding */
    ReleaseKind rel;
    int trig_part;             /* trigger surface part (-1 none) */
    double trig_arm;           /* mm pivot -> trigger centre of pressure */
    double lever_arm;          /* mm pivot -> push point on magnets */
    double spring_preload;     /* N*mm spring moment at pivot */
    int trig_kicker;           /* 1 = trigger trips a latch that fires the kicker (push_force);
                                  0 = trigger lift levers the magnets apart directly */
    double timer_s;            /* s after launch */
    double push_force;         /* N from timer / servo */
} JointDef;

typedef struct {
    char name[64];
    char author[48];
    char notes[256];
    int nparts;
    Part parts[MAX_PARTS];
    int njoints;
    JointDef joints[MAX_JOINTS];
    int hook_part;       /* part carrying the launch hook (-1 = none) */
    double hook[3];      /* mm */
} Design;

/* ---- names for UI / file IO ---- */
const char *partkind_name(PartKind k);
const char *role_name(SurfRole r);
const char *airfoil_name(AirfoilType a);
const char *struct_name(StructKind s);
const char *edge_name(EdgeFinish e);
const char *cj_name(CenterJointKind c);
const char *bodykind_name(BodyKind k);
const char *bodystruct_name(BodyStruct s);
const char *jstyle_name(JointStyle s);
const char *release_name(ReleaseKind r);

/* ---- construction helpers ---- */
void design_init(Design *d, const char *name);
int design_add_part(Design *d, const Part *p);          /* returns index or -1 */
void design_remove_part(Design *d, int idx);            /* also removes its joints */
int design_add_joint(Design *d, const JointDef *j);
void design_remove_joint(Design *d, int idx);
int design_find_part(const Design *d, const char *name);
void design_unique_name(const Design *d, char *name, int cap);
int design_group_list(const Design *d, char groups[][NAME_LEN], int max);

Part part_default_surface(SurfRole role);
Part part_default_body(BodyKind kind);
Part part_default_ballast(void);
JointDef joint_default(int a, int b, JointStyle style);

/* Body profile templates (fill prof_x / prof_z for given length/height). */
typedef enum { PROF_GENERIC = 0, PROF_ORBITER, PROF_747, PROF_DART, PROF_COUNT } ProfileTemplate;
void body_apply_profile(BodyDef *b, ProfileTemplate t);
const char *profile_template_name(ProfileTemplate t);

/* Wing planform templates. */
typedef enum {
    WT_RECT = 0, WT_TAPERED, WT_SWEPT, WT_DELTA, WT_DOUBLE_DELTA, WT_ELLIPTICAL, WT_POLYHEDRAL, WT_747,
    WT_COUNT
} WingTemplate;
void surface_apply_template(SurfaceDef *s, WingTemplate t, double span_mm, double root_chord_mm);
const char *wing_template_name(WingTemplate t);

/* Geometric helpers. */
double surface_semispan(const SurfaceDef *s); /* mm, projected */
double surface_area(const SurfaceDef *s);     /* mm^2 total (both halves if mirrored) */

/* Scale all geometry (not sheet thicknesses - stock sizes are discrete). */
void design_scale(Design *d, double factor, const char *group /* NULL = all */);

/* ---- file IO (.glider text format) ---- */
int design_save(const Design *d, const char *path);
int design_load(Design *d, const char *path, char *err, int errcap);
int design_to_string(const Design *d, char *buf, int cap); /* returns length */
int design_from_string(Design *d, const char *text, char *err, int errcap);

/* Merge src into dst, putting src parts into group `group`, offset by (dx,dy,dz) mm. */
int design_merge(Design *dst, const Design *src, const char *group, double dx, double dy, double dz);

#endif
