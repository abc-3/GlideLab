/*
 * main.c - GliderLab desktop application entry point.
 *
 *   gliderlab [design.glider] [--size W H]
 */
#include "app.h"
#include <stdlib.h>
#include <stdio.h>

int app_init(App *a, int argc, char **argv);
void app_frame(App *a);
void app_shutdown(App *a);

int main(int argc, char **argv) {
    App *a = calloc(1, sizeof(App));
    if (!a) return 1;
    if (!app_init(a, argc, argv)) {
        fprintf(stderr, "GliderLab: initialisation failed\n");
        return 1;
    }
    const double target = 1.0 / 60.0;
    while (a->running) {
        double t0 = plat_time();
        app_frame(a);
        if (!plat_is_headless()) {
            double spent = plat_time() - t0;
            if (spent < target) plat_sleep(target - spent);
        }
    }
    app_shutdown(a);
    free(a);
    return 0;
}
