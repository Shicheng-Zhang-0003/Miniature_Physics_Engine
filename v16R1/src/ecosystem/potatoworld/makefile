# PotatoWorld ecosystem — portable headless core + MPI tick module + MEI bundle.
#
# Run from anywhere in-tree:
#   make -C ecosystem/potatoworld all
#   make -C ecosystem/potatoworld test
#   make -C ecosystem/potatoworld loadtest
#
# Engine tree discovery: $(PW)/../.. is v16R1/src in the embedded layout.
# Override with MPE_SRC=/path/to/475-MPE/v16R1/src if copied elsewhere.
#
# Include convention:
#   engine headers -> "core/...", "physics/...", "config/..."  (-I$(MPE_SRC))
#   PW-internal    -> "core/block.h", "core/potatoworld.h", ... (-I$(PW))
# $(MPE_SRC) comes first so "core/math3d.h" resolves to the engine pin.
#
# Build outputs:
#   potatoworld_ecosystem.so        MEI bundle (exports both descriptors;
#                                   loader prefers mpe_ecosystem_desc)
#   plugins/mpe_potatoworld_sim.so  standalone MPI 2 tick module
#   build/*                         objects and headless test binaries
#
# Thin-plugin rule: plugins/bundle contain ONLY PotatoWorld objects. Engine
# symbols resolve against the host at dlopen (Linux host links -rdynamic).
# All shipped plugin objects are built with -O3 -ffp-contract=off -fPIC;
# test binaries/objects use -O0 with the same FP contraction flag.
# -MMD -MP is required: these objects compile against engine struct layouts
# (physics_world/rigidbody) whose sizes can change.

PW := $(patsubst %/,%,$(dir $(abspath $(lastword $(MAKEFILE_LIST)))))
# Engine tree discovery. In the embedded layout (ecosystem/potatoworld/ in
# 475-MPE) $(PW)/../.. is v16R1/src. This folder also lives standalone as
# the 7254-PTWD repo root (two levels above the MPE checkout on this
# machine), so probe candidates for core/math3d.h and take the first hit.
# Override anytime: MPE_SRC=/path/to/475-MPE/v16R1/src (env or command line).
ifeq ($(origin MPE_SRC),undefined)
  MPE_CANDIDATES := $(abspath $(PW)/../..) \
                    $(abspath $(PW)/../../projects/475-MPE/v16R1/src) \
                    $(abspath $(PW)/../../../projects/475-MPE/v16R1/src) \
                    $(abspath $(PW)/../../../../projects/475-MPE/v16R1/src)
  MPE_SRC := $(firstword $(foreach c,$(MPE_CANDIDATES),$(if $(wildcard $(c)/core/math3d.h),$(c))))
  ifeq ($(MPE_SRC),)
    MPE_SRC := $(abspath $(PW)/../..)
  endif
endif
BUILD ?= $(PW)/build

CC ?= gcc
ifeq ($(OS),Windows_NT)
  PLUGIN_EXT := .dll
else
  PLUGIN_EXT := .so
endif

BASE = -g -Wall -Wextra -std=c11 -ffp-contract=off -I$(MPE_SRC) -I$(PW)
# GL render bridge (block_render.c) needs libepoxy headers/lib. The engine
# host is already linked against epoxy, but declare the DT_NEEDED on the
# bundle so headless loader tests (no epoxy in the host) can dlopen it too.
EPOXY_CFLAGS = $(shell pkg-config --cflags epoxy 2>/dev/null)
EPOXY_LIBS = $(shell pkg-config --libs epoxy 2>/dev/null)
ifeq ($(strip $(EPOXY_LIBS)),)
  EPOXY_LIBS = -lepoxy
endif
CFLAGS = -O3 $(BASE) $(EPOXY_CFLAGS) -fPIC -DMPE_MODULE_ABI=2 -DMPE_ECOSYSTEM_ABI=1 -DMPE_GTK4=1 -MMD -MP
TEST_CFLAGS = -O0 $(BASE) -MMD -MP
DL_LIBS = -ldl
PTHREAD = -pthread

PW_CORE_SRCS = \
    core/block.c \
    core/chunk.c \
    core/item_registry.c \
    core/player.c \
    core/potatoworld.c \
    core/raycast.c \
    core/world.c
PW_MOD_SRCS = modules/potatoworld_sim/potatoworld_sim.c
PW_ECO_SRCS = potatoworld_ecosystem.c
# First-person view bridge: bundle-only (the standalone MPI plugin stays a
# pure headless tick module; the engine resolves the view hooks from the
# bundle's exported symbol at ecosystem attach).
PW_RENDER_SRCS = render/block_render.c render/potatoworld_view.c

PW_SHIP_SRCS = $(PW_CORE_SRCS) $(PW_MOD_SRCS) $(PW_ECO_SRCS) $(PW_RENDER_SRCS)
PW_SHIP_OBJS = $(patsubst %.c,$(BUILD)/obj/%.o,$(PW_SHIP_SRCS))
BUNDLE_OBJS = $(patsubst %.c,$(BUILD)/obj/%.o,$(PW_ECO_SRCS) $(PW_MOD_SRCS) $(PW_CORE_SRCS) $(PW_RENDER_SRCS))
MODULE_OBJS = $(patsubst %.c,$(BUILD)/obj/%.o,$(PW_MOD_SRCS) $(PW_CORE_SRCS))

BUNDLE = $(PW)/potatoworld_ecosystem$(PLUGIN_EXT)
MODULE_PLUGIN = $(PW)/plugins/mpe_potatoworld_sim$(PLUGIN_EXT)

# Engine core objects needed by the headless tests (same audited list as
# ecosystem/mfs/build_tests.sh; no render/GTK dependency). The bundle's view
# bridge references main_camera_fov/main_inputs/camera_update_vectors; the
# loader-test host provides those (globals + a stub) itself, since the real
# ui_input/camera.c includes mpe_engine.h/GTK and cannot join this link.
ENGINE_SRCS = \
    core/physics_world.c \
    core/physics_world_hull.c \
    core/physics_world_parallel.c \
    core/physics_world_modules.c \
    core/rigidbody.c \
    core/mpe_registry.c \
    core/mpe_loader.c \
    core/mpe_diag.c \
    core/event_log.c \
    core/det_math.c \
    core/mpe_primary.c \
    core/mig_mass.c \
    core/mig_void.c \
    core/mig_hull.c \
    physics/collision_narrowphase.c \
    physics/collision_cache.c \
    physics/collision_solver.c \
    physics/collision_ccd.c \
    physics/collision_cylinder.c \
    physics/broadphase.c \
    physics/constraint.c \
    physics/revolute_joint.c \
    physics/depenetration.c \
    physics/islands.c \
    config/mpe_config.c \
    config/mpe_config_schema.c \
    scene/boundary.c \
    ecosystem/mpe_ecosystem.c
ENGINE_TEST_OBJS = $(patsubst %.c,$(BUILD)/test/eng/%.o,$(ENGINE_SRCS))

PW_TEST_SRCS = $(PW_CORE_SRCS) $(PW_MOD_SRCS)
PW_TEST_OBJS = $(patsubst %.c,$(BUILD)/test/pw/%.o,$(PW_TEST_SRCS))

CORE_TEST_BIN = $(BUILD)/potatoworld_core_test
LOADER_TEST_BIN = $(BUILD)/potatoworld_loader_test

ALL_DEPS = $(PW_SHIP_OBJS:.o=.d) $(ENGINE_TEST_OBJS:.o=.d) $(PW_TEST_OBJS:.o=.d)

.PHONY: all test loadtest clean

all: $(BUNDLE) $(MODULE_PLUGIN)

$(BUILD)/obj/%.o: $(PW)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/test/pw/%.o: $(PW)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(TEST_CFLAGS) -c $< -o $@

$(BUILD)/test/eng/%.o: $(MPE_SRC)/%.c
	@mkdir -p $(dir $@)
	$(CC) $(TEST_CFLAGS) -c $< -o $@

$(BUNDLE): $(BUNDLE_OBJS)
	$(CC) $(CFLAGS) -shared $(BUNDLE_OBJS) -lm $(EPOXY_LIBS) $(DL_LIBS) $(PTHREAD) -o $@

$(MODULE_PLUGIN): $(MODULE_OBJS)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -shared $(MODULE_OBJS) -lm $(DL_LIBS) $(PTHREAD) -o $@

# Core headless test: links PotatoWorld core + module + engine objects
# directly (no dlopen, no bundle descriptor conflict).
$(CORE_TEST_BIN): $(PW)/tests/potatoworld_core_test.c $(PW_TEST_OBJS) $(ENGINE_TEST_OBJS)
	@mkdir -p $(dir $@)
	$(CC) $(TEST_CFLAGS) $(PW)/tests/potatoworld_core_test.c $(PW_TEST_OBJS) $(ENGINE_TEST_OBJS) \
	    -lm $(DL_LIBS) $(PTHREAD) -o $@

# Loader test: host exports engine symbols (-rdynamic); no PotatoWorld
# objects are linked into the executable so dlopen'ed bundle/plugin symbols
# cannot be interposed by a static copy. Run with CWD = v16R1/src for the
# loader's ecosystem/ jail.
$(LOADER_TEST_BIN): $(PW)/tests/potatoworld_loader_test.c $(ENGINE_TEST_OBJS)
	@mkdir -p $(dir $@)
	$(CC) $(TEST_CFLAGS) $(PW)/tests/potatoworld_loader_test.c $(ENGINE_TEST_OBJS) \
	    -rdynamic -lm $(DL_LIBS) $(PTHREAD) -o $@

test: all $(CORE_TEST_BIN) $(LOADER_TEST_BIN)
	$(CORE_TEST_BIN)
	cd $(MPE_SRC) && $(LOADER_TEST_BIN)

loadtest: all $(LOADER_TEST_BIN)
	@nm -D --defined-only $(BUNDLE) | grep -q ' mpe_ecosystem_desc$$' || \
	    (echo "FAIL: mpe_ecosystem_desc not exported from $(BUNDLE)"; exit 1)
	@nm -D --defined-only $(BUNDLE) | grep -q ' mpe_module_desc$$' || \
	    (echo "FAIL: mpe_module_desc not exported from $(BUNDLE)"; exit 1)
	@nm -D --defined-only $(MODULE_PLUGIN) | grep -q ' mpe_module_desc$$' || \
	    (echo "FAIL: mpe_module_desc not exported from $(MODULE_PLUGIN)"; exit 1)
	@nm -D --defined-only $(BUNDLE) | grep -q ' mpe_ecosystem_view_hooks$$' || \
	    (echo "FAIL: mpe_ecosystem_view_hooks not exported from $(BUNDLE)"; exit 1)
	@nm -D --defined-only $(BUNDLE) | grep -q ' potatoworld_hud_snapshot$$' || \
	    (echo "FAIL: potatoworld_hud_snapshot not exported from $(BUNDLE)"; exit 1)
	@echo "loadtest: descriptors exported"
	cd $(MPE_SRC) && $(LOADER_TEST_BIN)

clean:
	rm -rf $(BUILD) $(PW)/potatoworld_ecosystem.so $(PW)/potatoworld_ecosystem.dll \
	    $(PW)/plugins/mpe_potatoworld_sim.so $(PW)/plugins/mpe_potatoworld_sim.dll

-include $(ALL_DEPS)
