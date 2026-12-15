# What's New — v16R1 (active head)

`v16R1` is the active development head opened from the v15S release. It keeps
the GTK4 modular kernel and adds the MIG composite/hull/void train and CAD
editor model expansion.

## Current head highlights

- **MIG composites (WP1–WP2):** composed rigid bodies with per-part mass
  properties, pool-backed part storage, broadphase/narrowphase part dispatch,
  boundary/CCD/composite stack support, and deterministic composite gates.
- **MIG persistence (WP3):** scene v201 composite records and MIG spec grammar
  round-trip; scene v202 adds per-part `is_void` for void-bearing composites.
- **CAD editor model (WP4/WP8 first slice):** headless design model in
  `v16R1/src/cad/` with typed adds, transforms, snap/rotate, duplicate/array,
  subtract void verbs, spec persistence, build seam to `mig_make_bridge` /
  `mig_void_make_bridge`, plan view, multi-level undo/redo, groups, mirror,
  align/distribute, copy/paste, per-part color/name, and measurement.
- **CAD editor menus (wired):** numeric page menus on keys 7/8/9 while the
  CAD window is open: 7 = selection/placement (1/2 next/prev, 3 clear,
  4 delete, 5 duplicate, 6 place@0, G/H/J/K/U/I move); 8 = add/transform
  (sphere/cube/cylinder, mirror, align min/center/max, distribute); 9 =
  group/clipboard (undo/redo, group/ungroup/join, copy/paste, measure,
  density, snap, A/S/D/F analysis, I/J/K/L/O views). `0` closes; `7/8/9`
  switch pages. Headless menu logic is the source of truth; the GTK/input
  layer is thin glue over the CAD window's own design.
- **CAD editor workspace (Phase 2):** feature tree with multi-select and
  visible/locked toggles, property inspector for name/colour/position/
  dimensions/mass, standard views with ortho, Fit, world axes, Alt+drag
  orbit and MMB-drag pan. Selection, flags and view modes stay editor-only;
  authored properties persist through the MIG spec grammar.
- **CAD authoring/analysis tools (Phase 3):** scrollable inspector tool group
  for cube-target box/sphere subtraction (local void centre, half-extents,
  radius) plus a persistent derived-analysis label for bounds centre/extents,
  signed mass/volume and gap/distance. Tool semantics and report formatting
  live in headless `cad_menu_logic`; no new persisted grammar field.
- **Hulls (WP2.5/2.6):** convex hull point collection, 2D proof hull, mass
  properties, SAT pairs/hull-hull, shape catalog, spawn/render stamp, analytic
  ellipsoid path, ellipsoid spawner default, rotor spin stability.
- **Voids (WP7 complete):** sealed cavity subtraction (7.0a), engine
  consumption (7.0b), CAD void tool (7.0c), scene/spec persistence (7.0d),
  and quality lifts (7.0e: hull ring pieces, part cap 16→64).

## Verification snapshot (2026-12-14, MFS composite parity + docs pass)

- Quick profile: 134/134 checks green, 2 informational, 0 blocking.
- Canonical C suite: 120 total, 118/118 blocking green, 2 diag-informational.
- MFS: 38-gate suite, gated pass=5 fail=0, 12 info-diags; the MIG composite
  robot was rebuilt for parity with the body-based twin (was +113%/+47%
  straight/pivot over-delivery; now +0.8%/+4.1% with bounded strafe and
  half-forward residuals — see `v16R1/src/ecosystem/mfs/docs/KNOWN_FAILURES.md`
  → `[COMPOSITE-PARITY]`).
- Last full-profile record (2026-12-07): 413 checks / 411 passed / 2 xfailed /
  30 informational / 0 blocking failures; MGB 44/0; tui-smoke PASS.
- Earlier gates in place: `cad_hardening`, `cad_phase1`, `cad_phase2`,
  `cad_phase3`, plus the 32 `audit_*` physics-correctness regressions (all
  PASS), including the opt-in policies, hull persistence, n-gonal rings,
  terminal parity, exact-cylinder/rotation-CCD gates, anisotropy cache
  fields, pool grain planning, buckling-guard retirement, and observer-alpha
  scaling.
- Builds: `make -B build_suite` and `make -j4` clean.
- Determinism: `{gcc, clang} × {-O0, -O2} × MPE_THREADS=1/4/8` CI matrix,
  one 12-island hash (`82eb2bde`).
- `make everything` audit: not run in this slice.

## Foundation inherited from v15S

- **GTK4 port** — event controllers, gestures, overlay, dialogs; GTK4 is the
  only supported toolkit.
- **Module system (MPI)** — stable C ABI (`core/mpe_module.h`): shape-pair
  handlers, broadphase, solver, per-world tick modules; hot-load `.so` plugins.
- **Per-world configuration** — hot paths take world config; no kernel global
  simulation state.
- **Multicore solver** — `MPE_THREADS` 1–8; island-based parallelism with
  bitwise-identical determinism twins at 1/4/8.
- **Data structures** — growable pools, O(1) contact-pair/id lookups, small-
  first broadphase nodes, process-wide determinism counters.
- **Diagnostics** — `mpe_diag` names failures with subsystem/code/source/values.
- **Ecosystem** — MFS robotics and MGB/S2 bridge live under `v16R1/src/ecosystem/`.

For detailed MIG history, see `v16R1/docs/MIG_BUILD_PLAN.md` §9 ledger.
