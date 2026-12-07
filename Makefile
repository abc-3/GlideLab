# GliderLab - glider design workshop & flight simulator
#
#   make            build the desktop app (X11) and the command-line tool
#   make cli        build only the headless command-line tool
#   make test       build and run the test suite
#   make clean
#
# Requires: a C11 compiler, libm, and Xlib (libx11-dev) for the desktop app.

CC      ?= cc
OPT     ?= -O2
CFLAGS  ?= $(OPT) -g -std=c11 -Wall -Wextra -Wno-unused-parameter -Wshadow -Wpointer-arith -Wstrict-prototypes \
           -Wno-missing-field-initializers -Wno-format-truncation -D_DEFAULT_SOURCE -fno-math-errno
LDLIBS  = -lm -lpthread
X11LIBS = -lX11 -lXext

BUILD   = build
ENGINE_SRC = src/core/linalg.c \
             src/engine/materials.c src/engine/design.c src/engine/geometry.c src/engine/airfoil.c \
             src/engine/magnet.c src/engine/assembly.c src/engine/sim.c src/engine/analysis.c \
             src/engine/presets.c src/engine/export.c src/engine/flightlog.c
RENDER_SRC = src/render/raster.c src/render/font.c src/render/mesh.c src/render/scene.c src/render/ui.c
APP_SRC    = src/app/app.c src/app/workshop.c src/app/flight.c src/app/panels.c src/app/main.c
PLAT_X11   = src/platform/platform_x11.c
PLAT_HEAD  = src/platform/platform_headless.c
CLI_SRC    = src/app/cli.c
TEST_SRC   = tests/test_main.c

ENGINE_OBJ = $(ENGINE_SRC:%.c=$(BUILD)/%.o)
RENDER_OBJ = $(RENDER_SRC:%.c=$(BUILD)/%.o)
APP_OBJ    = $(APP_SRC:%.c=$(BUILD)/%.o)

all: gliderlab gliderlab-cli

gliderlab: $(ENGINE_OBJ) $(RENDER_OBJ) $(APP_OBJ) $(BUILD)/$(PLAT_X11:.c=.o)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS) $(X11LIBS)

# headless build of the full app (renders to image files; used for screenshots / CI)
gliderlab-headless: $(ENGINE_OBJ) $(RENDER_OBJ) $(APP_OBJ) $(BUILD)/$(PLAT_HEAD:.c=.o)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

gliderlab-cli: $(ENGINE_OBJ) $(RENDER_OBJ) $(BUILD)/$(CLI_SRC:.c=.o)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

cli: gliderlab-cli

gliderlab-test: $(ENGINE_OBJ) $(RENDER_OBJ) $(BUILD)/$(TEST_SRC:.c=.o)
	$(CC) $(CFLAGS) -o $@ $^ $(LDLIBS)

test: gliderlab-test
	./gliderlab-test

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

-include $(shell find $(BUILD) -name '*.d' 2>/dev/null)

clean:
	rm -rf $(BUILD) gliderlab gliderlab-cli gliderlab-test gliderlab-headless

.PHONY: all cli test clean
