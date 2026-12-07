/*
 * materials.c - built-in material / adhesive / magnet / ballast / rubber tables.
 *
 * Sources for typical values (mid-range, rounded):
 *  - Balsa: Borrega & Gibson (2015) "Mechanics of balsa wood"; US Forest
 *    Products Lab Wood Handbook; hobby balsa grading (A/B/C grain, 6-12 lb/ft^3).
 *  - Western red cedar, basswood, Sitka spruce: Wood Handbook (FPL-GTR-190).
 *  - Papers: grammage/caliper from common stationery specs.
 *  - Foams: Depron / XPS and EPS manufacturer datasheets.
 *  - Filaments: typical printed-part datasheets (Prusa, Polymaker, ColorFabb LW-PLA).
 *  - NdFeB remanence: IEC 60404-8-1 typical grade mid values.
 */
#include "materials.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>

#define IN (0.0254)
#define MM (0.001)

static Material g_mat[MAT_MAX];
static int g_nmat;
static Adhesive g_adh[ADH_MAX];
static int g_nadh;

static const MagnetGrade g_grades[] = {
    {"N35", 1.19}, {"N38", 1.24}, {"N42", 1.30}, {"N45", 1.34}, {"N48", 1.39}, {"N52", 1.45},
};

static const BallastItem g_ballast[] = {
    {"clay", "Modelling clay (by mass)", 0.0, "clay"},
    {"paperclip", "Paper clip, standard (0.5 g)", 0.0005, "steel"},
    {"paperclip_jumbo", "Paper clip, jumbo (1.0 g)", 0.0010, "steel"},
    {"washer_m3", "Steel washer M3 (0.1 g)", 0.00010, "steel"},
    {"washer_m4", "Steel washer M4 (0.3 g)", 0.00030, "steel"},
    {"washer_m6", "Steel washer M6 (1.1 g)", 0.00110, "steel"},
    {"penny", "US penny (2.5 g)", 0.0025, "brass"},
    {"lead", "Lead strip / shot (by mass)", 0.0, "lead"},
};

static const RubberBand g_bands[] = {
    /* US size numbers; loop_length = flat length of the loop */
    {"b16", "#16 band 1/16in x 2-1/2in", 1.6 * MM, 0.8 * MM, 2.5 * IN, 1.6e6, 6.0, 0.78},
    {"b33", "#33 band 1/8in x 3-1/2in", 3.2 * MM, 0.8 * MM, 3.5 * IN, 1.6e6, 6.0, 0.78},
    {"b64", "#64 band 1/4in x 3-1/2in", 6.4 * MM, 0.8 * MM, 3.5 * IN, 1.6e6, 6.0, 0.78},
    {"b107", "#107 band 5/8in x 7in", 15.9 * MM, 0.8 * MM, 7.0 * IN, 1.6e6, 6.0, 0.78},
    {"tan_1_8", "Tan Super Sport 1/8in flat (per 10in)", 3.2 * MM, 1.1 * MM, 10.0 * IN, 1.4e6, 7.0, 0.85},
};

static void add_mat(const char *id, const char *name, MatClass cls, double rho, double E, double Ex,
                    double mor, double morx, double shear, double tx, double rough, double gf, int printable,
                    int foam_sensitive, const double *stock, int nstock, const char *notes) {
    if (g_nmat >= MAT_MAX) return;
    Material *m = &g_mat[g_nmat++];
    memset(m, 0, sizeof *m);
    snprintf(m->id, sizeof m->id, "%s", id);
    snprintf(m->name, sizeof m->name, "%s", name);
    m->cls = cls;
    m->density = rho;
    m->E = E;
    m->E_cross = Ex;
    m->mor = mor;
    m->mor_cross = morx;
    m->shear = shear;
    m->tension_cross = tx;
    m->roughness = rough;
    m->glue_factor = gf;
    m->printable = printable;
    m->foam_sensitive = foam_sensitive;
    m->nstock = nstock > MAT_STOCK_MAX ? MAT_STOCK_MAX : nstock;
    for (int i = 0; i < m->nstock; i++) m->stock[i] = stock[i];
    snprintf(m->notes, sizeof m->notes, "%s", notes);
}

static void add_adh(const char *id, const char *name, double shear, double tensile, double film, double rho,
                    double brittle, int foam_safe, int plastic_ok, double cure, const char *notes) {
    if (g_nadh >= ADH_MAX) return;
    Adhesive *a = &g_adh[g_nadh++];
    memset(a, 0, sizeof *a);
    snprintf(a->id, sizeof a->id, "%s", id);
    snprintf(a->name, sizeof a->name, "%s", name);
    a->shear = shear;
    a->tensile = tensile;
    a->film = film;
    a->density = rho;
    a->brittleness = brittle;
    a->foam_safe = foam_safe;
    a->plastic_ok = plastic_ok;
    a->cure_min = cure;
    snprintf(a->notes, sizeof a->notes, "%s", notes);
}

void materials_init(void) {
    g_nmat = 0;
    g_nadh = 0;
    /* standard hobby sheet/strip thicknesses */
    static const double balsa_stock[] = {1.0 / 32 * IN, 1.0 / 20 * IN, 1.0 / 16 * IN, 3.0 / 32 * IN,
                                         1.0 / 8 * IN,  3.0 / 16 * IN, 1.0 / 4 * IN,  3.0 / 8 * IN,
                                         1.0 / 2 * IN};
    static const double hardwood_stock[] = {1.0 / 32 * IN, 1.0 / 16 * IN, 3.0 / 32 * IN, 1.0 / 8 * IN,
                                            3.0 / 16 * IN, 1.0 / 4 * IN};
    static const double ply_stock[] = {0.4 * MM, 0.8 * MM, 1.5 * MM, 3.0 * MM};
    static const double constr_paper[] = {0.25 * MM, 0.50 * MM, 0.75 * MM};
    static const double copy_paper[] = {0.10 * MM, 0.20 * MM, 0.30 * MM};
    static const double cardstock[] = {0.30 * MM, 0.60 * MM};
    static const double depron[] = {3 * MM, 6 * MM};
    static const double eps[] = {3 * MM, 5 * MM, 10 * MM, 20 * MM};
    static const double foamboard[] = {5 * MM};
    static const double print[] = {0.4 * MM, 0.6 * MM, 0.8 * MM, 1.2 * MM, 1.6 * MM, 2.0 * MM, 3.0 * MM};
    static const double rod[] = {1 * MM, 1.5 * MM, 2 * MM, 3 * MM, 4 * MM};
    static const double skewer[] = {2.5 * MM, 3 * MM, 4 * MM};
    static const double tissue[] = {0.03 * MM};
    static const double mylar[] = {0.012 * MM, 0.025 * MM};
    static const double none[] = {1 * MM};

    /*       id               name                              class      rho    E        E_x     MOR     MOR_x   shear  tens_x rough    glue pr fs */
    add_mat("balsa_light", "Balsa, light (6 lb/ft3)", MC_WOOD, 100, 2.2e9, 0.07e9, 12e6, 0.5e6, 1.1e6, 0.4e6, 30e-6,
            1.0, 0, 0, balsa_stock, 9, "Contest grade. Best for wings/tails of small gliders. Dents easily.");
    add_mat("balsa_medium", "Balsa, medium (9 lb/ft3)", MC_WOOD, 150, 3.6e9, 0.12e9, 19e6, 0.8e6, 1.8e6, 0.6e6,
            30e-6, 1.0, 0, 0, balsa_stock, 9, "General purpose. Fuselages, sheet wings, ribs.");
    add_mat("balsa_hard", "Balsa, hard (12 lb/ft3)", MC_WOOD, 200, 5.2e9, 0.18e9, 27e6, 1.2e6, 2.5e6, 0.8e6,
            30e-6, 1.0, 0, 0, balsa_stock, 9, "Spars, leading edges, noses and anything that gets knocked.");
    add_mat("cedar", "Western red cedar", MC_WOOD, 370, 7.7e9, 0.5e9, 52e6, 2.5e6, 6.8e6, 1.5e6, 40e-6, 0.70,
            0, 0, hardwood_stock, 6,
            "2.5x denser than balsa; strong and rot resistant. Natural oils weaken glue bonds unless sealed.");
    add_mat("basswood", "Basswood (lime)", MC_WOOD, 420, 10.1e9, 0.6e9, 60e6, 3e6, 6.8e6, 2.4e6, 25e-6, 1.0, 0, 0,
            hardwood_stock, 6, "Fine even grain; good for spars and keels.");
    add_mat("spruce", "Sitka spruce", MC_WOOD, 400, 10.8e9, 0.7e9, 70e6, 3e6, 7.5e6, 2.6e6, 25e-6, 1.0, 0, 0,
            hardwood_stock, 6, "Classic aircraft spar wood.");
    add_mat("birch_ply", "Aircraft birch plywood", MC_WOOD, 680, 9.0e9, 6.0e9, 60e6, 45e6, 9e6, 5e6, 25e-6, 1.0, 0,
            0, ply_stock, 4, "Dihedral braces, hooks, magnet mounts.");
    add_mat("construction_paper", "Construction paper (~120 gsm)", MC_PAPER, 480, 2.5e9, 1.2e9, 15e6, 8e6, 3e6,
            0.3e6, 60e-6, 1.0, 0, 0, constr_paper, 3,
            "Thick, soft fibre paper. 0.25 mm per layer. Folds add stiffness.");
    add_mat("copy_paper", "Copy paper (80 gsm)", MC_PAPER, 800, 4.0e9, 2.0e9, 25e6, 12e6, 4e6, 0.4e6, 20e-6, 1.0, 0,
            0, copy_paper, 3, "Classic paper airplane stock. 0.1 mm per layer.");
    add_mat("cardstock", "Cardstock (250 gsm)", MC_PAPER, 830, 3.5e9, 2.0e9, 25e6, 14e6, 4e6, 0.4e6, 25e-6, 1.0, 0,
            0, cardstock, 2, "Stiff paper for fuselages, fins and tabs.");
    add_mat("depron", "Depron / XPS foam sheet", MC_FOAM, 40, 25e6, 20e6, 0.55e6, 0.45e6, 0.25e6, 0.25e6, 15e-6,
            1.0, 0, 1, depron, 2, "Smooth skinned. Use foam-safe CA or UHU Por.");
    add_mat("eps", "Expanded polystyrene (EPS)", MC_FOAM, 20, 6e6, 6e6, 0.20e6, 0.20e6, 0.10e6, 0.10e6, 200e-6, 1.0,
            0, 1, eps, 4, "Bead foam; rough surface. Dissolved by regular CA.");
    add_mat("foamboard", "Paper-faced foam board", MC_FOAM, 130, 0.6e9, 0.4e9, 3.0e6, 2.5e6, 0.2e6, 0.2e6, 40e-6,
            1.0, 0, 1, foamboard, 1, "Dollar-store foam board, paper skins. Hot glue friendly.");
    add_mat("pla", "PLA (FDM printed)", MC_PLASTIC, 1240, 3.3e9, 2.6e9, 60e6, 25e6, 30e6, 15e6, 60e-6, 1.0, 1, 0,
            print, 7, "Stiff, brittle. Layer lines add roughness; weak across layers.");
    add_mat("lw_pla", "LW-PLA (foaming, printed)", MC_PLASTIC, 560, 1.2e9, 0.9e9, 22e6, 10e6, 10e6, 5e6, 80e-6, 1.0,
            1, 0, print, 7, "Active foaming PLA printed hot; ~45% of PLA density.");
    add_mat("petg", "PETG (FDM printed)", MC_PLASTIC, 1270, 2.0e9, 1.7e9, 55e6, 30e6, 25e6, 18e6, 60e-6, 1.0, 1, 0,
            print, 7, "Tougher than PLA; survives crashes.");
    add_mat("abs", "ABS (FDM printed)", MC_PLASTIC, 1040, 2.1e9, 1.6e9, 55e6, 22e6, 25e6, 14e6, 60e-6, 1.0, 1, 0,
            print, 7, "Light-ish, tough; warps when printing.");
    add_mat("carbon_rod", "Carbon fibre rod (pultruded)", MC_COMPOSITE, 1550, 120e9, 8e9, 1200e6, 60e6, 60e6, 40e6,
            5e-6, 1.0, 0, 0, rod, 5, "Fuselage booms and spars. Very stiff.");
    add_mat("bamboo", "Bamboo skewer", MC_COMPOSITE, 700, 15e9, 1e9, 120e6, 8e6, 10e6, 4e6, 20e-6, 1.0, 0, 0,
            skewer, 3, "Cheap, strong booms for paper/foam gliders.");
    add_mat("tissue", "Japanese tissue, doped", MC_FILM, 600, 2.0e9, 1.5e9, 30e6, 20e6, 5e6, 5e6, 10e-6, 1.0, 0, 0,
            tissue, 1, "~18 g/m2 after dope. Covering for built-up frames.");
    add_mat("mylar", "Mylar film", MC_FILM, 1390, 4.0e9, 4.0e9, 150e6, 150e6, 50e6, 50e6, 1e-6, 0.6, 0, 0, mylar,
            2, "Very smooth covering; needs contact adhesive.");
    add_mat("steel", "Steel", MC_METAL, 7850, 200e9, 200e9, 400e6, 400e6, 250e6, 250e6, 5e-6, 1.0, 0, 0, none, 1,
            "Washers, paper clips, magnet keepers.");
    add_mat("brass", "Brass", MC_METAL, 8500, 100e9, 100e9, 300e6, 300e6, 200e6, 200e6, 5e-6, 1.0, 0, 0, none, 1,
            "Coins, tubing.");
    add_mat("lead", "Lead", MC_METAL, 11340, 16e9, 16e9, 12e6, 12e6, 8e6, 8e6, 5e-6, 1.0, 0, 0, none, 1,
            "Dense ballast. Wash hands after handling.");
    add_mat("clay", "Modelling clay (non-drying)", MC_CLAY, 1650, 1e6, 1e6, 0.02e6, 0.02e6, 0.01e6, 0.01e6, 100e-6,
            1.0, 0, 0, none, 1, "Kid-safe nose ballast; easy to add or remove in small amounts.");
    add_mat("ndfeb", "Neodymium magnet (NdFeB)", MC_MAGNET, 7500, 160e9, 160e9, 250e6, 250e6, 100e6, 80e6, 2e-6, 1.0,
            0, 0, none, 1, "Nickel plated, brittle. Brittle chips if magnets snap together.");

    /*      id          name                           shear   tensile film    rho    brittle foam plastic cure */
    add_adh("pva", "White PVA glue (school glue)", 3.0e6, 2.0e6, 40e-6, 1200, 0.1, 1, 0, 30,
            "Non-toxic, kid safe, slow. Substrate (balsa) usually fails first.");
    add_adh("aliphatic", "Aliphatic wood glue (yellow)", 4.5e6, 3.0e6, 40e-6, 1200, 0.2, 1, 0, 20,
            "Sands well, stronger than PVA.");
    add_adh("ca", "Cyanoacrylate (super glue)", 8.0e6, 5.0e6, 15e-6, 1100, 0.8, 0, 1, 1,
            "Instant, light, brittle. Melts polystyrene foams. Adult use.");
    add_adh("ca_foamsafe", "Foam-safe CA", 6.0e6, 4.0e6, 15e-6, 1100, 0.7, 1, 1, 1, "Odourless CA that spares foam.");
    add_adh("epoxy", "5-minute epoxy", 12e6, 10e6, 100e-6, 1150, 0.4, 1, 1, 5,
            "Strongest, heavier. Use for magnets and hooks.");
    add_adh("hot_glue", "Hot melt glue", 1.5e6, 1.2e6, 500e-6, 950, 0.1, 1, 1, 0.5,
            "Fast and gap filling but heavy. Low-temp guns for foam.");
    add_adh("glue_stick", "Glue stick (paper)", 0.25e6, 0.15e6, 10e-6, 1100, 0.1, 1, 0, 5, "Paper-to-paper only.");
    add_adh("tape", "Clear tape", 0.12e6, 0.06e6, 50e-6, 1000, 0.0, 1, 1, 0,
            "Pressure sensitive; good hinge and paper joint, poor in peel.");
    add_adh("uhu_por", "UHU Por contact cement", 1.2e6, 0.8e6, 30e-6, 1000, 0.1, 1, 1, 10, "Foam safe contact glue.");
    add_adh("none", "No glue (friction fit)", 0.05e6, 0.01e6, 0, 0, 0.0, 1, 1, 0,
            "Tabs and slots only - parts may work loose.");
}

static int parse_kv_line(char *line, char **key, char **val) {
    char *p = line;
    while (*p && isspace((unsigned char)*p)) p++;
    if (!*p || *p == '#') return 0;
    *key = p;
    while (*p && !isspace((unsigned char)*p) && *p != '=') p++;
    if (!*p) return 0;
    *p++ = 0;
    while (*p && (isspace((unsigned char)*p) || *p == '=')) p++;
    *val = p;
    /* strip an unquoted trailing comment */
    int inq = 0;
    for (char *c = p; *c; c++) {
        if (*c == '"') inq = !inq;
        else if (*c == '#' && !inq) {
            *c = 0;
            break;
        }
    }
    char *e = p + strlen(p);
    while (e > p && isspace((unsigned char)e[-1])) *--e = 0;
    if (**val == '"') {
        (*val)++;
        char *q = strchr(*val, '"');
        if (q) *q = 0;
    }
    return 1;
}

/* File format:
 *   material <id>
 *     name = "..."  class = wood|paper|foam|plastic|composite|film|metal|clay|magnet
 *     density = kg/m3  E = GPa  E_cross = GPa  mor = MPa  mor_cross = MPa
 *     shear = MPa  tension_cross = MPa  roughness = um  glue_factor = 0..1
 *     stock_mm = 1.5 3 6 ...
 *   end
 */
int materials_load_file(const char *path) {
    FILE *f = fopen(path, "r");
    if (!f) return 0;
    char line[512];
    Material cur;
    int in = 0, count = 0;
    while (fgets(line, sizeof line, f)) {
        char *s = line;
        while (*s && isspace((unsigned char)*s)) s++;
        if (!strncmp(s, "material", 8) && isspace((unsigned char)s[8])) {
            char id[64] = {0};
            sscanf(s + 8, "%63s", id);
            int existing = mat_find(id);
            if (existing >= 0)
                cur = g_mat[existing];
            else {
                cur = g_mat[mat_find("balsa_medium")];
                snprintf(cur.id, sizeof cur.id, "%s", id);
            }
            in = 1;
            continue;
        }
        if (!strncmp(s, "end", 3) && in) {
            int existing = mat_find(cur.id);
            if (existing >= 0)
                g_mat[existing] = cur;
            else if (g_nmat < MAT_MAX)
                g_mat[g_nmat++] = cur;
            count++;
            in = 0;
            continue;
        }
        if (!in) continue;
        char *k, *v;
        if (!parse_kv_line(s, &k, &v)) continue;
        if (!strcmp(k, "name")) snprintf(cur.name, sizeof cur.name, "%s", v);
        else if (!strcmp(k, "class")) {
            for (int c = 0; c < MC_COUNT; c++)
                if (!strcmp(v, matclass_name((MatClass)c))) cur.cls = (MatClass)c;
        } else if (!strcmp(k, "density")) cur.density = atof(v);
        else if (!strcmp(k, "E")) cur.E = atof(v) * 1e9;
        else if (!strcmp(k, "E_cross")) cur.E_cross = atof(v) * 1e9;
        else if (!strcmp(k, "mor")) cur.mor = atof(v) * 1e6;
        else if (!strcmp(k, "mor_cross")) cur.mor_cross = atof(v) * 1e6;
        else if (!strcmp(k, "shear")) cur.shear = atof(v) * 1e6;
        else if (!strcmp(k, "tension_cross")) cur.tension_cross = atof(v) * 1e6;
        else if (!strcmp(k, "roughness")) cur.roughness = atof(v) * 1e-6;
        else if (!strcmp(k, "glue_factor")) cur.glue_factor = atof(v);
        else if (!strcmp(k, "printable")) cur.printable = atoi(v);
        else if (!strcmp(k, "foam_sensitive")) cur.foam_sensitive = atoi(v);
        else if (!strcmp(k, "notes")) snprintf(cur.notes, sizeof cur.notes, "%s", v);
        else if (!strcmp(k, "stock_mm")) {
            cur.nstock = 0;
            char *p = v;
            while (*p && cur.nstock < MAT_STOCK_MAX) {
                char *end;
                double d = strtod(p, &end);
                if (end == p) break;
                cur.stock[cur.nstock++] = d * 1e-3;
                p = end;
            }
        }
    }
    fclose(f);
    return count;
}

int mat_count(void) { return g_nmat; }
const Material *mat_get(int i) { return (i >= 0 && i < g_nmat) ? &g_mat[i] : &g_mat[0]; }
int mat_find(const char *id) {
    for (int i = 0; i < g_nmat; i++)
        if (!strcmp(g_mat[i].id, id)) return i;
    return -1;
}
const Material *mat_by_id(const char *id) {
    int i = mat_find(id);
    if (i < 0) i = mat_find("balsa_medium");
    return &g_mat[i < 0 ? 0 : i];
}
int adh_count(void) { return g_nadh; }
const Adhesive *adh_get(int i) { return (i >= 0 && i < g_nadh) ? &g_adh[i] : &g_adh[0]; }
int adh_find(const char *id) {
    for (int i = 0; i < g_nadh; i++)
        if (!strcmp(g_adh[i].id, id)) return i;
    return -1;
}
const Adhesive *adh_by_id(const char *id) {
    int i = adh_find(id);
    return &g_adh[i < 0 ? 0 : i];
}
int magnet_grade_count(void) { return (int)(sizeof g_grades / sizeof g_grades[0]); }
const MagnetGrade *magnet_grade_get(int i) {
    if (i < 0 || i >= magnet_grade_count()) i = 2;
    return &g_grades[i];
}
const MagnetGrade *magnet_grade_by_id(const char *id) {
    for (int i = 0; i < magnet_grade_count(); i++)
        if (!strcmp(g_grades[i].id, id)) return &g_grades[i];
    return &g_grades[2];
}
int ballast_count(void) { return (int)(sizeof g_ballast / sizeof g_ballast[0]); }
const BallastItem *ballast_get(int i) {
    if (i < 0 || i >= ballast_count()) i = 0;
    return &g_ballast[i];
}
const BallastItem *ballast_by_id(const char *id) {
    for (int i = 0; i < ballast_count(); i++)
        if (!strcmp(g_ballast[i].id, id)) return &g_ballast[i];
    return &g_ballast[0];
}
int band_count(void) { return (int)(sizeof g_bands / sizeof g_bands[0]); }
const RubberBand *band_get(int i) {
    if (i < 0 || i >= band_count()) i = 0;
    return &g_bands[i];
}
const RubberBand *band_by_id(const char *id) {
    for (int i = 0; i < band_count(); i++)
        if (!strcmp(g_bands[i].id, id)) return &g_bands[i];
    return &g_bands[2];
}

const char *matclass_name(MatClass c) {
    static const char *n[] = {"wood", "paper", "foam", "plastic", "composite", "film", "metal", "clay", "magnet"};
    return (c >= 0 && c < MC_COUNT) ? n[c] : "?";
}

double adhesive_compat(const Adhesive *a, const Material *m, const char **why) {
    const char *dummy;
    if (!why) why = &dummy;
    *why = "";
    if (!a || !m) return 1.0;
    if (!strcmp(a->id, "none")) {
        *why = "friction fit only";
        return 1.0;
    }
    if (m->foam_sensitive && !a->foam_safe) {
        *why = "dissolves foam";
        return 0.0;
    }
    if (m->cls == MC_PLASTIC && !a->plastic_ok) {
        *why = "does not bond printed plastic";
        return 0.1;
    }
    if (m->cls == MC_METAL || m->cls == MC_MAGNET) {
        if (!strcmp(a->id, "epoxy")) return 1.0;
        if (!strcmp(a->id, "ca") || !strcmp(a->id, "ca_foamsafe")) {
            *why = "CA on metal is brittle";
            return 0.6;
        }
        if (!strcmp(a->id, "hot_glue")) return 0.5;
        *why = "poor adhesion to metal";
        return 0.25;
    }
    if (!strcmp(a->id, "glue_stick") && m->cls != MC_PAPER) {
        *why = "glue stick is for paper";
        return 0.2;
    }
    if (m->glue_factor < 0.999) {
        *why = "oily wood - seal before gluing";
        return m->glue_factor;
    }
    return 1.0;
}

double mat_snap_stock(const Material *m, double t) {
    if (!m || m->nstock == 0) return t;
    double best = m->stock[0];
    for (int i = 1; i < m->nstock; i++)
        if (fabs(m->stock[i] - t) < fabs(best - t)) best = m->stock[i];
    return best;
}
