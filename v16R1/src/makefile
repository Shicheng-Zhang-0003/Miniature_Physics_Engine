# MPE engine makefile (MPE-only).
CC ?= gcc
# ---- Windows / MSYS2 / MinGW detection (Linux unchanged when absent) ----
# Auto-detect: OS=Windows_NT (cmd/mingw32-make), uname MINGW/MSYS/CYGWIN,
# or CC containing mingw (cross x86_64-w64-mingw32-gcc). Override with
# `make MPE_WINDOWS=1` (force Windows) or `make MPE_WINDOWS=0` (force POSIX).
MPE_WINDOWS ?= $(strip $(if $(filter Windows_NT,$(OS)),1,$(if $(findstring mingw,$(CC)),1,$(if $(findstring MINGW,$(shell uname -s 2>/dev/null)),1,$(if $(findstring MSYS,$(shell uname -s 2>/dev/null)),1,)))))
ifeq ($(MPE_WINDOWS),1)
  PLUGIN_EXT := .dll
  EXE_EXT := .exe
  # No -ldl/-rdynamic on Windows (LoadLibrary shim in mpe_platform.h);
  # no X11 (Wayland/X11 code is #ifdef GDK_WINDOWING_X11-guarded).
  # winpthreads provides -pthread on MinGW; static-link it + libgcc so
  # .exe/.dll run without MSYS2 DLLs in PATH (system libs stay dynamic).
  MPE_RDYNAMIC :=
  MPE_WIN_LIBS := -lws2_32 -lwinmm -static-libgcc -Wl,-Bstatic -lwinpthread -Wl,-Bdynamic
else
  PLUGIN_EXT := .so
  EXE_EXT :=
  MPE_RDYNAMIC := -rdynamic
  MPE_WIN_LIBS :=
endif
MPE_TEMP := $(abspath ../../temp)
# DESPOT-2026-10-07 ops #5: runner sets per-run TMPDIR=qa_runs/<id> for
# isolation, but this export overwrote it for everything make spawns and
# scene .dat files landed in shared temp/. Only default when unset.
ifeq ($(origin TMPDIR), undefined)
export TMPDIR := $(MPE_TEMP)
endif
ENABLE_NATIVE ?= 0
NATIVE_FLAG := $(if $(filter 1,$(ENABLE_NATIVE)),-march=native,)
# GTK4 only. The GTK3 code path was removed from the tree on 2026-09-29:
# 6,832 lines of never-compiled duplicate across 18 files in ui_input/ (the
# whole directory carried a full GTK3/GTK4 body copy of every handler). The
# v15R3 GTK3 engine is preserved in git history, and RELEASE_POLICY already
# records v15S as the GTK4 port, so keeping a second unbuildable copy in-tree
# only risked the two copies drifting -- which it had, to the point where a
# one-line fix (the never-cleared `e_key_pressed` latch) had to be applied
# twice, once per copy.
# `make GTK_PKG=gtk+-3.0` now fails loudly instead of silently offering a
# build that can no longer link.
GTK_PKG ?= gtk4
ifeq ($(GTK_PKG),gtk4)
   GTK_CFLAGS := $(shell pkg-config --cflags gtk4 epoxy)
   GTK_LIBS   := $(shell pkg-config --libs gtk4 epoxy)
   GTK_DEFINES = -DMPE_GTK4=1 $(GTK_X11_DEFINES) $(WAYLAND_REL)
ifeq ($(MPE_WINDOWS),1)
   X11_LIBS    :=
   GTK_X11_DEFINES :=
else
   X11_LIBS    := -lX11
   # DESPOT-2026-09-29: the X11 pointer re-centre warp was guarded on
   # GDK_WINDOWING_X11, a GTK3 macro that GTK4 does not define, so under
   # v15S the warp was compiled out on X11 as well -- mouse lock was broken
   # on BOTH backends. Restore it behind an explicit define.
   GTK_X11_DEFINES := -DMPE_GTK4_X11_WARP=1
endif
# Wayland relative-pointer lock (DESPOT-2026-09-29): the root fix for mouse
# lock on Wayland. Not available on Windows.
ifeq ($(MPE_WINDOWS),1)
   WAYLAND_REL    :=
   WAYLAND_LIBS   :=
else
   WAYLAND_REL    := -DMPE_WAYLAND_RELATIVE_POINTER=1
   WAYLAND_LIBS   := -lwayland-client
endif
else
   $(error GTK3 support was removed 2026-09-29; the tree is GTK4-only. Use \
     GTK_PKG=gtk4 (the default). The v15R3 GTK3 engine is in git history.)
endif
ifneq (,$(filter 0,$(MPE_WINDOWS)))
   X11_LIBS    :=
endif
BASE_CFLAGS = -g $(GTK_CFLAGS) -I. $(NATIVE_FLAG) $(GTK_DEFINES) -Wall -Wextra -MMD -MP -ffp-contract=off
ifeq ($(MPE_WINDOWS),1)
BASE_LIBS = $(GTK_LIBS) $(X11_LIBS) -lm -pthread $(MPE_WIN_LIBS)
else
BASE_LIBS = $(GTK_LIBS) $(X11_LIBS) $(WAYLAND_LIBS) -lm -ldl -rdynamic
endif
# DESPOT-2026-10-20 (OPERATIONAL): the CFLAGS override below fixed the
# defines; the exact same trap covers LIBS. V-01/V-02 sanitizer gates pass
# LIBS on the command line, and the platform extras (X11 flush/warp in
# ui_input, wayland client protocol stubs, dlopen in the loader, -rdynamic
# for the symbol export plugins resolve against) dropped out of
# $(CFLAGS)+$(LIBS) together, so the link failed on mouse_lock.o 'XFlush'
# with no hint at the real cause. NOTE (learned in the same pass): an
# `override LIBS += ...` on an otherwise-unset LIBS REPLACES the `LIBS ?=`
# default below (the append happens first, LIBS stays defined, `?=` no-op)
# and silently dropped GTK_LIBS on the normal build. So the extras are
# appended at the engine LINK RECIPE ($(HARD_LIBS) at engine:) instead:
# no override-var interaction, platform-specific by construction.
ifeq ($(MPE_WINDOWS),1)
HARD_LIBS = $(X11_LIBS) $(WAYLAND_LIBS)
else
HARD_LIBS = $(X11_LIBS) $(WAYLAND_LIBS) -ldl -rdynamic
endif
# -Werror on by default: every warning is a bug waiting to hide. The DESPOT
 # 2026-10-09 audit found an implicit `localtime_r` in mpe_config.c that
 # survived because warnings were not fatal — it truncated a returned pointer
 # through an int-typed assumption. `make WARNINGS_AS_ERRORS=0` still opts out
 # for legacy toolchains, but CI and shipped builds treat warnings as errors.
 WARNINGS_AS_ERRORS ?= 1
 WERROR_FLAG := $(if $(filter 1,$(WARNINGS_AS_ERRORS)),-Werror,)
BASE_CFLAGS += $(WERROR_FLAG)
# Determinism flags are hard-appended after $(CFLAGS) on every compile/link
# so environment CFLAGS can never silently drop -ffp-contract=off (bitwise
# twins depend on it). NATIVE builds emit a portability warning (see below).
DETERMINISM_FLAGS = -ffp-contract=off -fno-fast-math
# DESPOT-2026-10-07 SIMD: MPE_SIMD=0 forces the scalar fallback (defines
# MPE_SIMD_OFF) even on SSE2 hosts, proving the fallback path stays green.
# Default 1 = accelerate where the header supports it. Bitwise twins hold
# either way (lane ops are exactly rounded; reductions stay scalar).
MPE_SIMD ?= 1
ifeq ($(MPE_SIMD),0)
override CFLAGS += -DMPE_SIMD_OFF
override RELEASE_CFLAGS += -DMPE_SIMD_OFF
endif
# DESPOT-2026-10-08 MSVC scope (LIE-06): GCC/Clang pin above. MSVC (cl) needs
# /fp:strict (no FMA contraction) + /Oi- guard for the same guarantee.
# Bitwise twins are GCC/Clang-only until MSVC flags land in CI. When CC is
# cl, append /fp:strict automatically; cross-check with `nmake /F msvc.mak`.
MSVC_FP_FLAG := $(if $(findstring cl,$(CC)),/fp:strict,)
# DESPOT-2026-11-14 (the user's ruling): TWO optimization policies.
#   TEST builds compile -O0: headless, the canonical suite (+ the scalar
#   SIMD-off proof), all 30 legacy + 15 paranoia batteries, asan/tsan,
#   the MFS test bundle and the MGB test binary. Fast to build, fully
#   debuggable, and determinism-safe: -ffp-contract=off + -fno-fast-math
#   + SSE math pin the FP semantics, so O0 results are bitwise the O3
#   results (the suite itself gates this every run).
#   RELEASE builds compile -O3: the engine, the TUI (both shipped by
#   install) and the engine's runtime plugin artifacts. RELEASE_CFLAGS
#   is the mirror channel of CFLAGS — same BASE_CFLAGS invariants and
#   the same hard-appended traps below, ONLY the -O level differs — so
#   every test recipe keeps its $(CFLAGS) reference untouched.
# Command-line CFLAGS/LIBS (e.g. compile_asan) override these defaults.
MPE_CI_OPT ?= -O0
CFLAGS ?= $(BASE_CFLAGS) $(MPE_CI_OPT)
RELEASE_CFLAGS ?= $(BASE_CFLAGS) -O3
LIBS ?= $(BASE_LIBS)
# TRUTH: hard-append determinism flags so NEITHER environment NOR
# command-line CFLAGS can silently drop -ffp-contract=off (bitwise twins
# depend on it). DESPOT-2026-09-29: plain `CFLAGS +=` is a NO-OP for
# command-line variables, and `CFLAGS ?=` does not assign when CFLAGS comes
# from the ENVIRONMENT -- so both of the ordinary ways a developer or CI sets
# flags (`make CFLAGS="-O2"` and `CFLAGS=-O2 make`) silently disabled FMA
# contraction AND dropped -MMD -MP, breaking header dependency tracking. That
# made the project's headline determinism guarantee opt-out by accident.
# `override` makes the append unconditional, so every one of the 40 recipes
# that reference $(CFLAGS) is covered without touching each of them.
# The RELEASE_CFLAGS mirror channel gets the identical appends (same
# traps, same reason).
override CFLAGS += $(DETERMINISM_FLAGS)
override RELEASE_CFLAGS += $(DETERMINISM_FLAGS)
# DESPOT-2026-09-29: the same trap applied to dependency generation. -MMD -MP
# lives in BASE_CFLAGS, which `CFLAGS ?= $(BASE_CFLAGS) -O3` only reaches when
# CFLAGS is unset -- so `CFLAGS=-O2 make` silently stopped producing .d files,
# and header edits stopped triggering rebuilds. Appended with `override` so it
# survives an environment or command-line CFLAGS.
override CFLAGS += -MMD -MP
override RELEASE_CFLAGS += -MMD -MP
# DESPOT-2026-10-20 (OPERATIONAL): the same trap bit the V-01 sanitizer gate
# (validation/V01.sh passes CFLAGS on the command line): GTK_DEFINES carry
# the build-mode selection for the source tree (-DMPE_GTK4=1,
# MPE_GTK4_X11_WAYLAND, MPE_WAYLAND_RELATIVE_POINTER) but only reached $(CFLAGS)
# through BASE_CFLAGS. A command-line override silently demoted the GTK4
# engine into the removed GTK3 code path (3000+ lines were deleted on
# 2026-09-29) and users saw gtk3-only link/compile errors with no message.
# GTK_DEFINES are idempotent defines; double-defining via BASE_CFLAGS is a
# no-op, and normal builds are untouched.
override CFLAGS += $(GTK_DEFINES)
override RELEASE_CFLAGS += $(GTK_DEFINES)

BUILD_DIR ?= build
# ENGINE_SRCS uses a wildcard (not an explicit list) so new engine TUs are
# picked up automatically; `make check-new-files` surfaces untracked .c
# files that the wildcard would silently absorb without review. Explicit
# exclusions: tests/ (headless mains with their own #ifdef guards must
# never link into the engine binary).
# cad/*.c joins the wildcard as WP4 4.6 (MIG_BUILD_PLAN §6): the CAD editor
# MODEL compiles into the engine but nothing calls it yet — dead code by
# design until the terminal-style shell lands (zero behavior change).
ENGINE_SRCS := $(wildcard *.c cad/*.c config/*.c core/*.c physics/*.c render/*.c scene/*.c ui_input/*.c) ecosystem/mpe_ecosystem.c
ifneq ($(MPE_WINDOWS),1)
  # wayland-scanner output for zwp_relative_pointer_manager_v1 (mouse lock).
  ENGINE_SRCS += $(wildcard ui_input/wayland/*.c)
endif
OBJECTS := $(patsubst %.c,$(BUILD_DIR)/%.o,$(ENGINE_SRCS))
DEPS := $(OBJECTS:.o=.d)

engine: $(OBJECTS)
ifeq ($(MPE_WINDOWS),1)
	$(CC) $(RELEASE_CFLAGS) $(DETERMINISM_FLAGS) $(OBJECTS) $(LIBS) -Wl,--export-all-symbols -Wl,--out-implib,libengine.a -o engine$(EXE_EXT)
else
	$(CC) $(RELEASE_CFLAGS) $(DETERMINISM_FLAGS) $(OBJECTS) $(LIBS) $(HARD_LIBS) -o engine$(EXE_EXT)
endif

# ---- mpe-small: standalone scene CLI (small-engine slice) ----
# Curated link (same pattern as mpe-tui): CLI main + headless-tested core
# + scene v203 sources. NOT part of the engine binary; no renderer,
# prefab, asset.
# scene/scene_init.c is NOT linked: the CLI provides stub TU-bound scene
# hooks (same pattern as tests/scene_roundtrip_test.c) because scene
# loading exercises them.
SMALL_CLI_SRCS := tools/small_engine_cli.c tools/small_engine_cli_stubs.c
SMALL_CLI_CORE = $(MPE_TEST_CORE) $(SCENE_TEST_SRCS)
mpe-small: $(SMALL_CLI_SRCS) $(SMALL_CLI_CORE)
	$(CC) $(RELEASE_CFLAGS) $(DETERMINISM_FLAGS) $(SMALL_CLI_SRCS) $(SMALL_CLI_CORE) $(LIBS) $(HARD_LIBS) -o mpe-small$(EXE_EXT)

# ---- Headless test binary (no GTK/GL deps) ----
headless:
	$(CC) $(CFLAGS) -DMPE_HEADLESS headless_main.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_headless$(EXE_EXT)

.PHONY: headless test_two_world

# Debug build (separate object dir so objects never mix with release).
# Both steer the RELEASE_CFLAGS channel (the object pattern rule reads it):
# debug = -O0 -g, release = -O3 + NDEBUG.
debug:
	$(MAKE) BUILD_DIR=build-debug RELEASE_CFLAGS="$(BASE_CFLAGS) -O0 -g" engine

# Optimised release rebuild from scratch.
release:
	$(MAKE) BUILD_DIR=build-release RELEASE_CFLAGS="$(BASE_CFLAGS) -O3 -DNDEBUG" engine

PREFIX ?= $(HOME)/.local
install: engine mpe-tui ecosystem/capsule/mpe_capsule$(PLUGIN_EXT) potatoworld_ecosystem$(PLUGIN_EXT)
	install -d $(DESTDIR)$(PREFIX)/bin
	install -m 0755 engine$(EXE_EXT) $(DESTDIR)$(PREFIX)/bin/mpe-engine$(EXE_EXT)
	install -m 0755 mpe-tui$(EXE_EXT) $(DESTDIR)$(PREFIX)/bin/mpe-tui$(EXE_EXT)
	install -d $(DESTDIR)$(PREFIX)/share/mpe/shaders
	install -m 0644 render/shaders/*.glsl $(DESTDIR)$(PREFIX)/share/mpe/shaders/ || true
	install -d $(DESTDIR)$(PREFIX)/lib/mpe/ecosystem
	for m in mfs mgb capsule potatoworld; do \
	  for f in $$(find ecosystem/$$m -name '*$(PLUGIN_EXT)'); do \
	    rel=$${f#ecosystem/}; \
	    install -D -m 0755 $$f $(DESTDIR)$(PREFIX)/lib/mpe/ecosystem/$$rel; \
	  done; \
	done; true
	install -d $(DESTDIR)$(PREFIX)/share/mpe/status
	@echo "NOTE: run from v16R1/src or set MPE_SHADER_DIR=$(PREFIX)/share/mpe/shaders"

uninstall:
	rm -f $(DESTDIR)$(PREFIX)/bin/mpe-engine $(DESTDIR)$(PREFIX)/bin/mpe-tui
	rm -rf $(DESTDIR)$(PREFIX)/share/mpe $(DESTDIR)$(PREFIX)/lib/mpe

installcheck:
	@echo "--- installcheck: full MPE verification profile ---"
	python3 ../../tools/test_runner.py --profile full

installcheck-v1:
	@echo "--- installcheck-v1: isolated legacy + paranoia regressions ---"
	python3 ../../tools/test_runner.py --profile physics

check-deps:
	@if [ "$(MPE_WINDOWS)" = "1" ]; then pkg-config --exists gtk4 epoxy || (echo "missing deps (Windows): need gtk4 epoxy (MSYS2: pacman -S mingw-w64-x86_64-gtk4 mingw-w64-x86_64-libepoxy)"; exit 1); else pkg-config --exists gtk4 epoxy x11 || (echo "missing deps: need gtk4 epoxy x11"; exit 1); fi
	@echo "deps OK (engine). For mpe-tui also: pkg-config --exists ncurses"

check-deps-tui:
	@pkg-config --exists ncurses || (echo "missing dep for mpe-tui: need ncurses"; exit 1)
	@echo "tui deps OK"

check-flags:
	@if [ "$(ENABLE_NATIVE)" = "1" ] && [ "$(ALLOW_NONPORTABLE)" != "1" ]; then echo "FAIL: ENABLE_NATIVE=1 breaks bitwise determinism; set ALLOW_NONPORTABLE=1 to override"; exit 1; fi
	@if [ "$(ENABLE_NATIVE)" = "1" ]; then echo "WARNING: NATIVE BUILD - NOT BITWISE PORTABLE"; fi
	@echo "$(CFLAGS)" | grep -q "ffp-contract=off" || (echo "FAIL: -ffp-contract=off missing from CFLAGS"; exit 1)
	@echo "$(RELEASE_CFLAGS)" | grep -q "ffp-contract=off" || (echo "FAIL: -ffp-contract=off missing from RELEASE_CFLAGS"; exit 1)
	@echo "flags OK"

check-new-files:
	@git status --porcelain -- '*.c' '*.h' | grep -q '^??' && { echo "new untracked sources (review ENGINE_SRCS wildcard):"; git status --porcelain -- '*.c' '*.h' | grep '^??'; exit 1; } || echo "no untracked sources"

help:
	@echo "targets: engine (default) | everything (full build-only rebuild: engine, mpe-tui, headless,"
	@echo "         suite+scalar, all 30 legacy + 15 paranoia binaries, capsule/MFS/MGB/PotatoWorld modules; runs nothing)"
	@echo "         optimization: release (engine/mpe-tui/plugins) -O3 | tests -O0 (CFLAGS/RELEASE_CFLAGS channels)"
	@echo "         debug | release | install | installcheck | installcheck-v1 | clean | distclean"
	@echo "         test_<name> (build+run) | build_<name> (build only) | paranoia_*"
	@echo "         test_runner.py --profile quick|physics|full (runner default: full; make default: engine)"
	@echo "           --list | --test NAME | --allow-skip (strict SKIP fails without it)"
	@echo "           MPE_TEST_REGIME=default|light|heavy|brittle|sticky (quick re-runs full suite x5)"
	@echo "         build_suite | build_suite_scalar | headless | test_suite | test_suite_all"
	@echo "           (canonical C suite: 120 registered / 118 blocking, MIN_SUITE_ENTRIES=72)"
	@echo "         mpe-tui (terminal debugger + snapshot suite) | tui-smoke TUI_OUT=<dir> | ecosystem/*/*.so"
	@echo "         mfs_ecosystem.so (delegates to ecosystem/mfs/Makefile; OUTDIR=<dir> for build_tests.sh)"
	@echo "         potatoworld_ecosystem.so (delegates to ecosystem/potatoworld/makefile; auto-loaded at startup)"
	@echo "         check-deps | check-deps-tui | check-flags | check-new-files (wildcard guard)"
	@echo "         WARNINGS_AS_ERRORS=1 for -Werror"
	@echo "         flow: python3 ../../tools/test_runner.py --profile full"

# MFS lives in its distinct folder: ecosystem/mfs/ (see ecosystem/mfs/readme.md).
# It builds itself (ecosystem/mfs/Makefile, objects in ecosystem/mfs/build/);
# the generic $(BUILD_DIR)/%.o rule below is engine-only.

$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(RELEASE_CFLAGS) $(DETERMINISM_FLAGS) -c $< -o $@

clean:
	rm -rf build build-debug build-release engine engine.exe test_* mpe-tui mpe-tui.exe *.so *.dll *.a *.lib ecosystem/capsule/*.so ecosystem/capsule/*.dll
	find . -name '*.d' -delete
	$(MAKE) -C ecosystem/mfs clean
	$(MAKE) -C ecosystem/mgb clean
	$(MAKE) -C ecosystem/potatoworld clean
	@echo "NOTE: user data status/engine.cfg preserved (use distclean to remove)"

distclean: clean
	rm -rf status/engine.cfg status/engine.cfg.backup

# ---- MFS overarching ecosystem (v16R1/src/ecosystem/mfs/) ----
# Single build lives in ecosystem/mfs/Makefile (thin .so files, build/ objs).
# This target delegates the FULL `all` (module_1 + ecosystem bundle + ftc
# plugin — partial delegation once left two of the three stale after clean)
# and stages the bundle artifact here; do NOT duplicate the recipe (a
# duplicated recipe already drifted once: GUI registry linked here,
# excluded there).
mfs_ecosystem$(PLUGIN_EXT):
	$(MAKE) -C ecosystem/mfs all
	cp ecosystem/mfs/mfs_ecosystem$(PLUGIN_EXT) ./mfs_ecosystem$(PLUGIN_EXT)

# ---- PotatoWorld voxel ecosystem (v16R1/src/ecosystem/potatoworld/) ----
# Delegates to its own makefile (bundle + standalone plugin + tests).
# Unlike MFS there is no root copy: the loader only accepts paths jailed
# under ecosystem/, and startup auto-loads
# ecosystem/potatoworld/potatoworld_ecosystem.so directly.
potatoworld_ecosystem$(PLUGIN_EXT):
	$(MAKE) -C ecosystem/potatoworld all

# ---- MPE terminal debugger + snapshot suite (TUI) ----
# Terminal-only executable: live ncurses inspector (overview / object+math /
# joints / graph / help) plus pipeable --snapshot/--stream dumps that serve
# as the scriptable debugging output suite. Links the headless-tested core
# plus springs; never calls GTK/GL at runtime. Built MPE_HEADLESS with no
# epoxy: no graphics output, no GL render path. Terminal CAD is `cad` in shell.
TUI_SRCS := tui/tui_main.c tui/tui_debugger.c tui/tui_dump.c tui/tui_shell.c
TUI_CORE = $(MPE_TEST_CORE) $(SPRING_TEST_SRCS)
TUI_OUT ?= ../../temp/tui_smoke
# no epoxy / no GL: MPE_HEADLESS removes spring render references.
ifeq ($(MPE_WINDOWS),1)
TUI_LIBS := -lm $(shell pkg-config --libs ncursesw 2>/dev/null || pkg-config --libs ncurses 2>/dev/null || echo -lncurses) $(MPE_WIN_LIBS)
else
    TUI_LIBS := -lm $(shell pkg-config --libs ncurses) -ldl -rdynamic
endif
build_tui: $(TUI_SRCS) $(TUI_CORE)
	$(CC) $(RELEASE_CFLAGS) -DMPE_HEADLESS -Dmpe_tui_main $(TUI_SRCS) $(TUI_CORE) $(TUI_LIBS) -o mpe-tui$(EXE_EXT)
mpe-tui: build_tui
tui-smoke: build_tui
	mkdir -p $(TUI_OUT)
	./mpe-tui$(EXE_EXT) --snapshot 60 --scene demo > $(TUI_OUT)/demo_snapshot.log
	./mpe-tui$(EXE_EXT) --stream 120 --every 60 --scene demo > $(TUI_OUT)/demo_stream.log
	./mpe-tui$(EXE_EXT) --snapshot 10 --scene tower > $(TUI_OUT)/tower.log
	./mpe-tui$(EXE_EXT) --snapshot 10 --scene pendulum > $(TUI_OUT)/pendulum.log
	./mpe-tui$(EXE_EXT) --snapshot 10 --scene springlab > $(TUI_OUT)/springlab.log
	./mpe-tui$(EXE_EXT) --snapshot 600 --scene f10 > $(TUI_OUT)/f10.log
	./mpe-tui$(EXE_EXT) --snapshot 600 --scene stress > $(TUI_OUT)/stress.log
	./mpe-tui$(EXE_EXT) --snapshot 60 --scene ccd > $(TUI_OUT)/ccd.log
	./mpe-tui$(EXE_EXT) --snapshot 60 --scene demo --solver seq-impulse --broadphase hash > $(TUI_OUT)/demo_hash.log
	@echo "[PASS] tui-smoke: all scenes dump finite state"

.PHONY: clean distclean debug release install installcheck check-deps check-deps-tui check-flags check-new-files help mpe-tui mpe-small build_tui tui-smoke plugins mfs_ecosystem$(PLUGIN_EXT) ecosystem/mfs/mfs_ecosystem$(PLUGIN_EXT) potatoworld_ecosystem$(PLUGIN_EXT) headless build_suite test_suite test_suite_all

-include $(DEPS)

# ---- MPE-only headless tests ----
# Convention: build_<name> compiles only (used by tools/test_runner.py so a
# failing test is never misreported as a build failure); test_<name> builds
# and runs (human use).
# TRUE god file split: collision_mechanics.c (2305 lines) → 4 focused TUs
MPE_TEST_CORE := core/physics_world.c core/physics_world_hull.c core/physics_world_parallel.c core/physics_world_modules.c core/rigidbody.c core/mpe_registry.c core/mpe_loader.c core/mpe_diag.c core/event_log.c core/det_math.c core/mpe_primary.c core/mig_mass.c core/mig_spec.c core/mig_hull.c core/mig_void.c cad/cad_editor.c cad/cad_view_math.c cad/cad_menu_logic.c \
	physics/collision_narrowphase.c physics/collision_cache.c physics/collision_solver.c physics/collision_ccd.c physics/collision_cylinder.c physics/broadphase.c physics/constraint.c physics/revolute_joint.c physics/depenetration.c physics/islands.c \
	config/mpe_config.c config/mpe_config_schema.c scene/boundary.c ecosystem/mpe_ecosystem.c
ifeq ($(MPE_WINDOWS),1)
MPE_TEST_LIBS := -lm -pthread $(MPE_WIN_LIBS)
else
MPE_TEST_LIBS := -lm -ldl -pthread
endif

build_two_world: tests/two_world_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_two_world_test tests/two_world_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_two_world$(EXE_EXT)
test_two_world: build_two_world
	./test_two_world$(EXE_EXT)

build_revolute: tests/revolute_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_revolute_test tests/revolute_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_revolute$(EXE_EXT)
test_revolute: build_revolute
	./test_revolute$(EXE_EXT)

build_cylinder_drop: tests/cylinder_drop_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_cylinder_drop_test tests/cylinder_drop_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_cylinder_drop$(EXE_EXT)
test_cylinder_drop: build_cylinder_drop
	./test_cylinder_drop$(EXE_EXT)

build_driven_wheel: tests/driven_wheel_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_driven_wheel_test tests/driven_wheel_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_driven_wheel$(EXE_EXT)
test_driven_wheel: build_driven_wheel
	./test_driven_wheel$(EXE_EXT)

build_math3_inverse: tests/math3_inverse_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_math3_inverse_test tests/math3_inverse_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_math3_inverse$(EXE_EXT)
test_math3_inverse: build_math3_inverse
	./test_math3_inverse$(EXE_EXT)

build_floor_collision_diag: tests/floor_collision_diag.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_floor_diag tests/floor_collision_diag.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_floor_collision_diag$(EXE_EXT)
test_floor_collision_diag: build_floor_collision_diag
	./test_floor_collision_diag$(EXE_EXT)

build_cylinder_sphere: tests/cylinder_sphere_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmfs_cyl_sph_test tests/cylinder_sphere_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_cylinder_sphere$(EXE_EXT)
test_cylinder_sphere: build_cylinder_sphere
	./test_cylinder_sphere$(EXE_EXT)

build_cylinder_cube: tests/cylinder_cube_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmfs_cyl_cube_test tests/cylinder_cube_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_cylinder_cube$(EXE_EXT)
test_cylinder_cube: build_cylinder_cube
	./test_cylinder_cube$(EXE_EXT)

build_cylinder_cylinder: tests/cylinder_cylinder_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmfs_cyl_cyl_test tests/cylinder_cylinder_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_cylinder_cylinder$(EXE_EXT)
test_cylinder_cylinder: build_cylinder_cylinder
	./test_cylinder_cylinder$(EXE_EXT)

build_list4_cylinder_floor: tests/list4_cylinder_floor_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dlist4_cylinder_floor_test tests/list4_cylinder_floor_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_list4_cylinder_floor$(EXE_EXT)
test_list4_cylinder_floor: build_list4_cylinder_floor
	./test_list4_cylinder_floor$(EXE_EXT)

SCENE_TEST_SRCS := scene/scene_load.c scene/scene_saving.c scene/scene_id_remap.c scene/scene_crc.c
build_scene_roundtrip: tests/scene_roundtrip_test.c $(MPE_TEST_CORE) $(SCENE_TEST_SRCS)
	$(CC) $(CFLAGS) -Dmpe_scene_roundtrip_test tests/scene_roundtrip_test.c $(MPE_TEST_CORE) $(SCENE_TEST_SRCS) $(MPE_TEST_LIBS) -o test_scene_roundtrip$(EXE_EXT)
test_scene_roundtrip: build_scene_roundtrip
	mkdir -p ../../temp
	./test_scene_roundtrip$(EXE_EXT)

build_static_hold: tests/static_hold_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_static_hold_test tests/static_hold_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_static_hold$(EXE_EXT)
test_static_hold: build_static_hold
	./test_static_hold$(EXE_EXT)

build_rolling_decay: tests/rolling_decay_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_rolling_decay_test tests/rolling_decay_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_rolling_decay$(EXE_EXT)
test_rolling_decay: build_rolling_decay
	./test_rolling_decay$(EXE_EXT)

build_ccd_sweep: tests/ccd_sweep_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_ccd_sweep_test tests/ccd_sweep_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_ccd_sweep$(EXE_EXT)
test_ccd_sweep: build_ccd_sweep
	./test_ccd_sweep$(EXE_EXT)

build_kinematic: tests/kinematic_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_kinematic_test tests/kinematic_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_kinematic$(EXE_EXT)
test_kinematic: build_kinematic
	./test_kinematic$(EXE_EXT)

build_determinism: tests/determinism_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_determinism_test tests/determinism_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_determinism$(EXE_EXT)
test_determinism: build_determinism
	./test_determinism$(EXE_EXT)

build_momentum: tests/momentum_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_momentum_test tests/momentum_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_momentum$(EXE_EXT)
test_momentum: build_momentum
	./test_momentum$(EXE_EXT)

build_angmom: tests/angmom_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_angmom_test tests/angmom_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_angmom$(EXE_EXT)
test_angmom: build_angmom
	./test_angmom$(EXE_EXT)

SPRING_TEST_SRCS := physics/spring_joint.c
build_spring: tests/spring_test.c $(MPE_TEST_CORE) $(SPRING_TEST_SRCS)
	$(CC) $(CFLAGS) -Dmpe_spring_test tests/spring_test.c $(MPE_TEST_CORE) $(SPRING_TEST_SRCS) $(MPE_TEST_LIBS) $(shell pkg-config --libs epoxy) -o test_spring$(EXE_EXT)
test_spring: build_spring
	./test_spring$(EXE_EXT)

build_projectile: tests/projectile_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_projectile_test tests/projectile_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_projectile$(EXE_EXT)
test_projectile: build_projectile
	./test_projectile$(EXE_EXT)

build_incline_accel: tests/incline_accel_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_incline_accel_test tests/incline_accel_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_incline_accel$(EXE_EXT)
test_incline_accel: build_incline_accel
	./test_incline_accel$(EXE_EXT)

build_pendulum: tests/pendulum_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_pendulum_test tests/pendulum_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_pendulum$(EXE_EXT)
test_pendulum: build_pendulum
	./test_pendulum$(EXE_EXT)

build_bounce_series: tests/bounce_series_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_bounce_series_test tests/bounce_series_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_bounce_series$(EXE_EXT)
test_bounce_series: build_bounce_series
	./test_bounce_series$(EXE_EXT)

build_friction_stop: tests/friction_stop_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_friction_stop_test tests/friction_stop_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_friction_stop$(EXE_EXT)
test_friction_stop: build_friction_stop
	./test_friction_stop$(EXE_EXT)

build_stack: tests/stack_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_stack_test tests/stack_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_stack$(EXE_EXT)
test_stack: build_stack
	./test_stack$(EXE_EXT)

build_f10_long_run: tests/f10_long_run_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_f10_long_run_test tests/f10_long_run_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_f10_long_run$(EXE_EXT)
test_f10_long_run: build_f10_long_run
	./test_f10_long_run$(EXE_EXT)

build_sleep_contact_wake: tests/sleep_contact_wake_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_sleep_contact_wake_test tests/sleep_contact_wake_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_sleep_contact_wake$(EXE_EXT)
test_sleep_contact_wake: build_sleep_contact_wake
	./test_sleep_contact_wake$(EXE_EXT)

build_f11_torture: tests/f11_torture_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_f11_torture_test tests/f11_torture_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_f11_torture$(EXE_EXT)
test_f11_torture: build_f11_torture
	./test_f11_torture$(EXE_EXT)
# Pure math4 (header-only): no MPE_TEST_CORE needed, no GL needed.
build_frustum: tests/frustum_test.c
	$(CC) $(CFLAGS) -Dmpe_frustum_test tests/frustum_test.c -lm -o test_frustum$(EXE_EXT)
test_frustum: build_frustum
	./test_frustum$(EXE_EXT)

build_module: tests/module_test.c $(MPE_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_module_test tests/module_test.c $(MPE_TEST_CORE) $(MPE_TEST_LIBS) -o test_module$(EXE_EXT)
test_module: build_module
	./test_module$(EXE_EXT)

# ---- Foreign physics plugins (.so hot-plug) ----
# NOTE: plugins use the engine's registry (no registry objects linked in);
# engine exports symbols via $(MPE_RDYNAMIC) so dlopened .so resolves
# mpe_register_pair_handler at load time.
ecosystem/capsule/mpe_capsule$(PLUGIN_EXT): ecosystem/capsule/mpe_capsule.c core/mpe_module.h core/mpe_registry.h
	mkdir -p ecosystem/capsule
	$(CC) $(BASE_CFLAGS) -O3 -I. -fPIC -shared ecosystem/capsule/mpe_capsule.c -o ecosystem/capsule/mpe_capsule$(PLUGIN_EXT)
# ---- Suite v2: single-binary C regression suite (from-scratch rewrite) ----
# One binary, exact-name dispatch, shared builders (no 30x core recompile).
# Links core + spring physics + scene I/O (stubs for scene_init/camera live
# in tests/mpe_suite_main.c). Replaces the 30-binary v1 layout over time.
MPE_SUITE_SRCS := tests/mpe_suite_main.c tests/mpe_suite_a.c tests/mpe_suite_b.c tests/mpe_suite_c.c tests/mpe_suite_d.c tests/mpe_suite_loader.c tests/mpe_suite_ftc.c tests/mpe_suite_mig.c tests/mpe_suite_cad.c tests/mpe_suite_audit.c
# Header changes used to leave the monolithic suite binary stale — the
# CAD undo/clipboard fields were compiled with an old cad_editor.h until
# a forced -B rebuild. Track the public headers as real prerequisites.
MPE_SUITE_DEPS := $(MPE_TEST_CORE) $(SPRING_TEST_SRCS) $(SCENE_TEST_SRCS) $(wildcard cad/*.h core/*.h)
# The ftc_ecosystem test needs the bundle fixture: build it first.
build_suite: $(MPE_SUITE_SRCS) $(MPE_SUITE_DEPS) ecosystem/mfs/mfs_ecosystem$(PLUGIN_EXT) ecosystem/capsule/mpe_capsule$(PLUGIN_EXT)
	$(CC) $(CFLAGS) -DMPE_HEADLESS $(MPE_RDYNAMIC) $(MPE_SUITE_SRCS) $(MPE_TEST_CORE) $(SPRING_TEST_SRCS) $(SCENE_TEST_SRCS) $(MPE_TEST_LIBS) -o test_mpe_suite$(EXE_EXT)
# DESPOT-2026-10-07 SIMD fallback proof: same suite forced scalar. Green here
# proves the MPE_SIMD_OFF path (ARM/RISC-V shape) holds every gate.
build_suite_scalar: $(MPE_SUITE_SRCS) $(MPE_SUITE_DEPS) ecosystem/mfs/mfs_ecosystem$(PLUGIN_EXT) ecosystem/capsule/mpe_capsule$(PLUGIN_EXT)
	$(CC) $(CFLAGS) -DMPE_HEADLESS -DMPE_SIMD_OFF $(MPE_RDYNAMIC) $(MPE_SUITE_SRCS) $(MPE_TEST_CORE) $(SPRING_TEST_SRCS) $(SCENE_TEST_SRCS) $(MPE_TEST_LIBS) -o test_mpe_suite_scalar$(EXE_EXT)

ecosystem/mfs/mfs_ecosystem$(PLUGIN_EXT):
	$(MAKE) -C ecosystem/mfs mfs_ecosystem$(PLUGIN_EXT)
test_suite: build_suite
	mkdir -p ../../temp
	@echo "NOTE: test_suite runs 47 physics only (no --all); use test_suite_all / runner --profile quick for the 49 registry (47 blocking + 2 diag)."
	./test_mpe_suite$(EXE_EXT)
test_suite_all: build_suite
	mkdir -p ../../temp
	./test_mpe_suite$(EXE_EXT) --all
# DESPOT-2026-10-07 P2-1: static analysis + sanitizer gates (CI should run these).
analyze:
	$(CC) -fanalyzer $(CFLAGS) -DMPE_HEADLESS -fsyntax-only $(MPE_SUITE_SRCS) $(MPE_TEST_CORE)
asan: build_suite
	$(CC) $(CFLAGS) -DMPE_HEADLESS $(MPE_RDYNAMIC) -fsanitize=address,undefined -fno-omit-frame-pointer $(MPE_SUITE_SRCS) $(MPE_TEST_CORE) $(SPRING_TEST_SRCS) $(SCENE_TEST_SRCS) $(MPE_TEST_LIBS) -o test_mpe_suite_asan$(EXE_EXT)
# ThreadSanitizer gate for the process-wide worker pool, concurrent-world
# dispatch, shared-body narrowphase bookkeeping, registry and live-world locks.
# Linux TSan needs a non-randomized address layout on hosts whose PIE mappings
# collide with its shadow range; override TSAN_LAUNCHER to choose another runner.
TSAN_LAUNCHER ?= $(if $(filter Linux,$(shell uname -s)),setarch $(shell uname -m) -R,)
tsan: ecosystem/mfs/mfs_ecosystem$(PLUGIN_EXT) ecosystem/capsule/mpe_capsule$(PLUGIN_EXT)
	mkdir -p ../../temp
	$(CC) $(CFLAGS) -DMPE_HEADLESS $(MPE_RDYNAMIC) -fsanitize=thread -fno-omit-frame-pointer $(MPE_SUITE_SRCS) $(MPE_TEST_CORE) $(SPRING_TEST_SRCS) $(SCENE_TEST_SRCS) $(MPE_TEST_LIBS) -o test_mpe_suite_tsan$(EXE_EXT)
	$(CC) $(CFLAGS) -DMPE_HEADLESS -Dmpe_paranoia_determinism -fsanitize=thread -fno-omit-frame-pointer tests/paranoia_determinism.c $(PARANOIA_TEST_CORE) scene/scene_crc.c $(MPE_TEST_LIBS) -o test_paranoia_determinism_tsan$(EXE_EXT)
	$(TSAN_LAUNCHER) env MPE_THREADS=4 TSAN_OPTIONS=halt_on_error=1 ./test_paranoia_determinism_tsan$(EXE_EXT)
	$(TSAN_LAUNCHER) env MPE_THREADS=4 TSAN_OPTIONS=halt_on_error=1 ./test_mpe_suite_tsan$(EXE_EXT) --all

plugins: ecosystem/capsule/mpe_capsule$(PLUGIN_EXT)

# Optional GCC hardening + portability proof.  Keeps the canonical
# deterministic flags intact; adds only checks/hardening, never fast-math.
# CC need not be literal `gcc` (e.g. x86_64-w64-mingw32-gcc); no x86-only
# -march/-mfpmath flags are added here. Builds `build_suite`, not GTK.
strict-gcc:
	$(MAKE) CC=$(CC) ecosystem/mfs/mfs_ecosystem$(PLUGIN_EXT) ecosystem/capsule/mpe_capsule$(PLUGIN_EXT)
	$(MAKE) CC=$(CC) CFLAGS="$(CFLAGS) -O2 -std=gnu11 -Wformat=2 -Wstrict-prototypes -Wold-style-definition -Wstrict-aliasing=2 -fPIE -fstack-protector-strong -D_FORTIFY_SOURCE=2 -fno-common -fno-strict-overflow -fstrict-aliasing" build_suite

.PHONY: strict-gcc

.PHONY: clean build_two_world test_two_world build_revolute test_revolute \
	analyze asan tsan \
	build_cylinder_drop test_cylinder_drop build_driven_wheel test_driven_wheel \
	build_math3_inverse test_math3_inverse build_floor_collision_diag test_floor_collision_diag \
	build_cylinder_sphere test_cylinder_sphere build_cylinder_cube test_cylinder_cube \
	build_cylinder_cylinder test_cylinder_cylinder build_list4_cylinder_floor test_list4_cylinder_floor \
	build_scene_roundtrip test_scene_roundtrip build_static_hold test_static_hold \
	build_rolling_decay test_rolling_decay build_ccd_sweep test_ccd_sweep \
	build_kinematic test_kinematic build_determinism test_determinism \
	build_momentum test_momentum build_angmom test_angmom build_spring test_spring \
	build_projectile test_projectile build_incline_accel test_incline_accel \
	build_pendulum test_pendulum build_bounce_series test_bounce_series \
	build_friction_stop test_friction_stop build_stack test_stack \
	build_f10_long_run test_f10_long_run build_sleep_contact_wake test_sleep_contact_wake \
	build_f11_torture test_f11_torture \
	build_frustum test_frustum \
	build_paranoia_freeflight_exact test_paranoia_freeflight_exact \
	build_paranoia_depenetration_sleep test_paranoia_depenetration_sleep \
	build_paranoia_contact_solver test_paranoia_contact_solver \
	build_paranoia_constraints test_paranoia_constraints \
	build_paranoia_broadphase test_paranoia_broadphase \
	build_paranoia_energy_momentum test_paranoia_energy_momentum \
	build_paranoia_ccd test_paranoia_ccd \
	build_paranoia_cylinder_collision test_paranoia_cylinder_collision \
	build_paranoia_determinism test_paranoia_determinism \
	build_paranoia_scene_persistence test_paranoia_scene_persistence \
	build_paranoia_spring_joints test_paranoia_spring_joints \
	build_paranoia_integration_edges test_paranoia_integration_edges \
	build_paranoia_fp_edges test_paranoia_fp_edges \
	build_paranoia_config test_paranoia_config

# ---- Paranoia tests (extreme edge cases, mathematical truth verification) ----
PARANOIA_TEST_CORE := $(MPE_TEST_CORE)
PARANOIA_CFLAGS := $(CFLAGS) -DMPE_HEADLESS

build_paranoia_freeflight_exact: tests/paranoia_freeflight_exact.c $(PARANOIA_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_paranoia_freeflight_exact tests/paranoia_freeflight_exact.c $(PARANOIA_TEST_CORE) $(MPE_TEST_LIBS) -o test_paranoia_freeflight_exact$(EXE_EXT)
test_paranoia_freeflight_exact: build_paranoia_freeflight_exact
	./test_paranoia_freeflight_exact$(EXE_EXT)

build_paranoia_depenetration_sleep: tests/paranoia_depenetration_sleep.c $(PARANOIA_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_paranoia_depenetration_sleep tests/paranoia_depenetration_sleep.c $(PARANOIA_TEST_CORE) $(MPE_TEST_LIBS) -o test_paranoia_depenetration_sleep$(EXE_EXT)
test_paranoia_depenetration_sleep: build_paranoia_depenetration_sleep
	./test_paranoia_depenetration_sleep$(EXE_EXT)

build_paranoia_contact_solver: tests/paranoia_contact_solver.c $(PARANOIA_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_paranoia_contact_solver tests/paranoia_contact_solver.c $(PARANOIA_TEST_CORE) $(MPE_TEST_LIBS) -o test_paranoia_contact_solver$(EXE_EXT)
test_paranoia_contact_solver: build_paranoia_contact_solver
	./test_paranoia_contact_solver$(EXE_EXT)

build_paranoia_constraints: tests/paranoia_constraints.c $(PARANOIA_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_paranoia_constraints tests/paranoia_constraints.c $(PARANOIA_TEST_CORE) $(MPE_TEST_LIBS) -o test_paranoia_constraints$(EXE_EXT)
test_paranoia_constraints: build_paranoia_constraints
	./test_paranoia_constraints$(EXE_EXT)

build_paranoia_broadphase: tests/paranoia_broadphase.c $(PARANOIA_TEST_CORE)
	$(CC) $(PARANOIA_CFLAGS) -Dmpe_paranoia_broadphase tests/paranoia_broadphase.c $(PARANOIA_TEST_CORE) $(MPE_TEST_LIBS) -o test_paranoia_broadphase$(EXE_EXT)
test_paranoia_broadphase: build_paranoia_broadphase
	./test_paranoia_broadphase$(EXE_EXT)

build_paranoia_energy_momentum: tests/paranoia_energy_momentum.c $(PARANOIA_TEST_CORE)
	$(CC) $(PARANOIA_CFLAGS) -Dmpe_paranoia_energy_momentum tests/paranoia_energy_momentum.c $(PARANOIA_TEST_CORE) $(SPRING_TEST_SRCS) $(MPE_TEST_LIBS) -o test_paranoia_energy_momentum$(EXE_EXT)
test_paranoia_energy_momentum: build_paranoia_energy_momentum
	./test_paranoia_energy_momentum$(EXE_EXT)

build_paranoia_ccd: tests/paranoia_ccd.c $(PARANOIA_TEST_CORE)
	$(CC) $(PARANOIA_CFLAGS) -Dmpe_paranoia_ccd tests/paranoia_ccd.c $(PARANOIA_TEST_CORE) $(MPE_TEST_LIBS) -o test_paranoia_ccd$(EXE_EXT)
test_paranoia_ccd: build_paranoia_ccd
	./test_paranoia_ccd$(EXE_EXT)

build_paranoia_cylinder_collision: tests/paranoia_cylinder_collision.c $(PARANOIA_TEST_CORE)
	$(CC) $(PARANOIA_CFLAGS) -Dmpe_paranoia_cylinder_collision tests/paranoia_cylinder_collision.c $(PARANOIA_TEST_CORE) $(MPE_TEST_LIBS) -o test_paranoia_cylinder_collision$(EXE_EXT)
test_paranoia_cylinder_collision: build_paranoia_cylinder_collision
	./test_paranoia_cylinder_collision$(EXE_EXT)

build_paranoia_determinism: tests/paranoia_determinism.c $(PARANOIA_TEST_CORE)
	$(CC) $(PARANOIA_CFLAGS) -Dmpe_paranoia_determinism tests/paranoia_determinism.c $(PARANOIA_TEST_CORE) scene/scene_crc.c $(MPE_TEST_LIBS) -o test_paranoia_determinism$(EXE_EXT)
test_paranoia_determinism: build_paranoia_determinism
	./test_paranoia_determinism$(EXE_EXT)

build_paranoia_scene_persistence: tests/paranoia_scene_persistence.c $(PARANOIA_TEST_CORE) physics/spring_joint.c scene/scene_init.c scene/scene_load.c scene/scene_saving.c scene/scene_id_remap.c scene/scene_crc.c
	$(CC) $(PARANOIA_CFLAGS) -Dmpe_paranoia_scene_persistence tests/paranoia_scene_persistence.c $(PARANOIA_TEST_CORE) physics/spring_joint.c scene/scene_init.c scene/scene_load.c scene/scene_saving.c scene/scene_id_remap.c scene/scene_crc.c $(MPE_TEST_LIBS) -o test_paranoia_scene_persistence$(EXE_EXT)
test_paranoia_scene_persistence: build_paranoia_scene_persistence
	mkdir -p ../../temp
	./test_paranoia_scene_persistence$(EXE_EXT)

# Regression gate for the live "robot and view twitch/shiver" report: the
# default sandbox filler must not enclose the origin spawn. Links the REAL
# scene_init_default() path plus the FTC robot/drivetrain that `ftc spawn`
# builds, so it fails on both the scene arrangement and the squeeze itself.
build_paranoia_default_scene_spawn: tests/paranoia_default_scene_spawn.c $(PARANOIA_TEST_CORE) physics/spring_joint.c scene/scene_init.c ecosystem/mfs/modules/ftc/submodules/robot.c ecosystem/mfs/modules/ftc/submodules/drivetrain.c ecosystem/mfs/modules/ftc/submodules/intake.c ecosystem/mfs/modules/ftc/submodules/motor.c ecosystem/mfs/modules/ftc/submodules/motor_presets.c ecosystem/mfs/modules/ftc/submodules/battery.c
	$(CC) $(PARANOIA_CFLAGS) -Iecosystem/mfs -Dmpe_paranoia_default_scene_spawn tests/paranoia_default_scene_spawn.c $(PARANOIA_TEST_CORE) physics/spring_joint.c scene/scene_init.c ecosystem/mfs/modules/ftc/submodules/robot.c ecosystem/mfs/modules/ftc/submodules/drivetrain.c ecosystem/mfs/modules/ftc/submodules/intake.c ecosystem/mfs/modules/ftc/submodules/motor.c ecosystem/mfs/modules/ftc/submodules/motor_presets.c ecosystem/mfs/modules/ftc/submodules/battery.c $(MPE_TEST_LIBS) -o test_paranoia_default_scene_spawn$(EXE_EXT)
test_paranoia_default_scene_spawn: build_paranoia_default_scene_spawn
	./test_paranoia_default_scene_spawn$(EXE_EXT)

build_paranoia_spring_joints: tests/paranoia_spring_joints.c $(PARANOIA_TEST_CORE) physics/spring_joint.c
	$(CC) $(PARANOIA_CFLAGS) -Dmpe_paranoia_spring_joints tests/paranoia_spring_joints.c $(PARANOIA_TEST_CORE) physics/spring_joint.c $(MPE_TEST_LIBS) -o test_paranoia_spring_joints$(EXE_EXT)
test_paranoia_spring_joints: build_paranoia_spring_joints
	./test_paranoia_spring_joints$(EXE_EXT)

build_paranoia_integration_edges: tests/paranoia_integration_edges.c $(PARANOIA_TEST_CORE)
	$(CC) $(PARANOIA_CFLAGS) -Dmpe_paranoia_integration_edges tests/paranoia_integration_edges.c $(PARANOIA_TEST_CORE) $(MPE_TEST_LIBS) -o test_paranoia_integration_edges$(EXE_EXT)
test_paranoia_integration_edges: build_paranoia_integration_edges
	./test_paranoia_integration_edges$(EXE_EXT)

build_paranoia_fp_edges: tests/paranoia_fp_edges.c $(PARANOIA_TEST_CORE)
	$(CC) $(PARANOIA_CFLAGS) -Dmpe_paranoia_fp_edges tests/paranoia_fp_edges.c $(PARANOIA_TEST_CORE) $(MPE_TEST_LIBS) -o test_paranoia_fp_edges$(EXE_EXT)
test_paranoia_fp_edges: build_paranoia_fp_edges
	./test_paranoia_fp_edges$(EXE_EXT)

build_paranoia_config: tests/paranoia_config.c $(PARANOIA_TEST_CORE)
	$(CC) $(CFLAGS) -Dmpe_paranoia_config tests/paranoia_config.c $(PARANOIA_TEST_CORE) $(MPE_TEST_LIBS) -o test_paranoia_config$(EXE_EXT)
test_paranoia_config: build_paranoia_config
	mkdir -p ../../temp
	./test_paranoia_config$(EXE_EXT)

# ---- Full from-scratch rebuild (see ./compile) ----
# BUILD-ONLY: compiles every shippable/testable artifact, runs nothing.
# No test_*, tui-smoke, mgb test/loadtest, asan/tsan-run, or build_tests.sh
# suite invocation lives below: compile must never execute code, only
# produce it. (asan/tsan binaries and temp/ MFS verification binaries
# stay runner-owned: the runner rebuilds them with its own flags/OUTDIR.)
# Optimization policies (DESPOT-2026-11-14): engine + mpe-tui + the
# capsule plugin build -O3 (RELEASE_CFLAGS); every test binary builds
# -O0 (the CFLAGS default). See the ruling comment at the CFLAGS?= lines.
# Drift guard: keep these lists in sync with the build_* rules above AND
# with tools/test_runner.py MIN_LEGACY_ENTRIES=30 / MIN_PARANOIA_ENTRIES=15.
build_all_legacy: build_two_world build_revolute build_cylinder_drop build_driven_wheel build_math3_inverse \
	build_floor_collision_diag build_cylinder_sphere build_cylinder_cube build_cylinder_cylinder \
	build_list4_cylinder_floor build_scene_roundtrip build_static_hold build_rolling_decay build_ccd_sweep \
	build_kinematic build_determinism build_momentum build_angmom build_spring build_projectile \
	build_incline_accel build_pendulum build_bounce_series build_friction_stop build_stack build_f10_long_run \
	build_sleep_contact_wake build_f11_torture build_frustum build_module
build_all_paranoia: build_paranoia_freeflight_exact build_paranoia_depenetration_sleep build_paranoia_contact_solver \
	build_paranoia_constraints build_paranoia_broadphase build_paranoia_energy_momentum build_paranoia_ccd \
	build_paranoia_cylinder_collision build_paranoia_determinism build_paranoia_scene_persistence \
	build_paranoia_default_scene_spawn \
	build_paranoia_spring_joints build_paranoia_integration_edges build_paranoia_fp_edges build_paranoia_config
# MGB bridge (build-only `all`: build dir + mgb_mpe_test + mgb_bridge.so; the
# `test`/`loadtest` targets run code and are never invoked from here).
mgb_bridge:
	$(MAKE) -C ecosystem/mgb
everything: engine mpe-tui headless build_suite build_suite_scalar build_all_legacy build_all_paranoia \
	ecosystem/capsule/mpe_capsule$(PLUGIN_EXT) mfs_ecosystem$(PLUGIN_EXT) mgb_bridge potatoworld_ecosystem$(PLUGIN_EXT)

.PHONY: everything build_all_legacy build_all_paranoia mgb_bridge
