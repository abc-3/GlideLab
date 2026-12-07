/*
 * app.h - GlideLab desktop application state.
 */
#ifndef APP_H
#define APP_H

#include "../engine/design.h"
#include "../engine/assembly.h"
#include "../engine/analysis.h"
#include "../engine/sim.h"
#include "../engine/flightlog.h"
#include "../render/raster.h"
#include "../render/mesh.h"
#include "../render/scene.h"
#include "../render/ui.h"
#include "../platform/platform.h"
#include <pthread.h>

typedef enum { MODE_WORKSHOP = 0, MODE_FLIGHT, MODE_LOG, MODE_PLANS, MODE_COUNT } AppMode;
typedef enum { MODAL_NONE = 0, MODAL_NEW, MODAL_OPEN, MODAL_SAVEAS, MODAL_HELP, MODAL_IMPORT, MODAL_SCALE } ModalKind;
typedef enum { VIEW_3D = 0, VIEW_TOP, VIEW_SIDE, VIEW_FRONT } ViewMode;
typedef enum { FCAM_CHASE = 0, FCAM_OBSERVER, FCAM_ORBIT, FCAM_TOP, FCAM_COUNT } FlightCam;

#define UNDO_MAX 80
#define LOG_MAX 200
#define TRAIL_MAX 4096
#define MAX_FILES 64

/* background analysis worker (keeps the UI responsive while the stability
 * and release analyses run) */
typedef struct {
    pthread_t thread;
    pthread_mutex_t mu;
    pthread_cond_t cv;
    int running, quit;
    int have_req;
    unsigned req_seq, done_seq;
    Design req_design;
    char req_group[NAME_LEN];
    int req_all;
    EnvSpec req_env;
    LaunchSpec req_launch;
    Analysis result;
    int result_ready;
} AnalysisWorker;

typedef struct {
    Framebuffer fb;
    Input in;
    UI ui;
    AppMode mode;
    int running;
    double now, dt, fps, fps_acc;
    int fps_frames;

    /* design being edited */
    Design design;
    char path[512];
    int dirty;
    Design *undo;
    int undo_n, undo_pos;

    /* derived geometry for the workshop */
    Assembly *as;
    Mesh mesh;
    int geom_dirty;

    /* analysis */
    AnalysisWorker worker;
    Analysis an;
    int an_valid;
    unsigned an_seq_req;
    double an_request_t;
    int an_pending;
    int an_group; /* 0 = all/mated, k = group k-1 */
    char groups[MAX_GROUPS][NAME_LEN];
    int ngroups;

    /* workshop UI */
    int sel_part, sel_joint;
    ViewMode view;
    float cam_yaw, cam_pitch, cam_dist;
    V3 cam_target;
    int orbiting, panning;
    int last_mx, last_my;
    int scroll_left, scroll_right, scroll_bottom;
    int bottom_tab;
    int xray, show_markers;
    Camera ws_cam;
    int add_template;
    double scale_factor;

    /* flight test */
    Design flight_design;
    Assembly *fas;
    Mesh fmesh;
    World *world;
    int flight_active;
    int flight_paused;
    double time_scale;
    double sim_accum;
    double sim_cpu_ms;
    FlightCam fcam;
    int follow, follow_all;
    float fcam_yaw, fcam_pitch, fcam_dist;
    V3 observer_pos;
    EnvSpec env;
    LaunchSpec launch;
    int launch_kind;
    int venue;
    int fly_group; /* 0 = everything */
    Challenge challenge;
    double target_x, target_y;
    int scroll_flight;
    FlightRecord last_rec;
    int rec_saved, show_result;
    int replay;
    double replay_t;
    F3 *trail[MAX_BODIES];
    int trail_n[MAX_BODIES];
    int nevents_seen;
    int flight_tab;

    /* flight log */
    FlightRecord log[LOG_MAX];
    int nlog;
    int scroll_log;

    /* plans */
    char plans_dir[512];
    char plans_msg[512];
    int scroll_plans;

    /* modal dialogs */
    ModalKind modal;
    char modal_path[512];
    char files[MAX_FILES][256];
    int nfiles;
    int scroll_modal;
    char import_group[NAME_LEN];

    /* toast */
    char toast[240];
    double toast_t;
    uint32_t toast_col;

    char data_dir[512];
    char designs_dir[512];
    char log_path[512];
} App;

/* app.c */
void app_toast(App *a, uint32_t col, const char *fmt, ...) __attribute__((format(printf, 3, 4)));
void app_design_changed(App *a);     /* geometry + analysis refresh */
void app_set_design(App *a, const Design *d, const char *path);
void app_request_analysis(App *a);
const char *app_group_name(App *a);  /* NULL for whole assembly */
void app_start_flight(App *a);
void app_stop_flight(App *a);
int app_save(App *a, const char *path);
void app_refresh_groups(App *a);

/* workshop.c */
void workshop_frame(App *a, Rect area);
void workshop_reset_camera(App *a);
void workshop_add_part(App *a, int kind, int role);

/* flight.c */
void flight_frame(App *a, Rect area);

/* panels.c */
void panels_analysis(App *a, Rect r);
void panels_log(App *a, Rect r);
void panels_plans(App *a, Rect r);
void draw_chart_frame(Framebuffer *fb, Rect r, const char *title, const char *xl, const char *yl, double x0, double x1,
                      double y0, double y1);
void chart_point(Rect r, double x0, double x1, double y0, double y1, double x, double y, float *px, float *py);

#endif
