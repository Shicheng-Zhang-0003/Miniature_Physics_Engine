# MPE v16R1 — V1.6-RC1 Release Notes

> **Internal designation:** `v16R1` (codebase/version macros). **External designation:** GitHub tag/release `V1.6-RC1`. Tag pushed 2026-11-22.

## Highlights (v16R1 / V1.6-RC1)

- **CAD editor model menus (WP8)** — Page-driven numeric menus on keys **7/8/9**, scoped to the CAD window:
  - 7 = Selection/placement (1=next, 2=prev, 3=clear, 4=del, 5=dup@0, 6=place@0, G/H=X, J/K=Y, U/I=Z, A=all, V/N/M/O/B=filters, T=vis, L=lock)
  - 8 = Add/transform (1=sphere, 2=cube, 3=cylinder, 4=mirrorX, 5/6=min/maxX, Q=centerX, W=distributeX, E/R/T=rotate, Y/U=scale)
  - 9 = Group/clipboard (1=undo, 2=redo, 3=group, 4=ungroup, 5=copy, 6=paste, Q=measure, W=density, E=join prev, R=snap, A/S/D/F=measure, I/J/K/L=view, O=ortho)
  - `0` closes from any page; `7/8/9` switch pages from any page (the opening digit is never re-read as an action).
  - Headless truth is `v16R1/src/cad/cad_menu_logic.{h,c}`; `v16R1/src/ui_input/cad_menus.{c,h}` is thin GDK/input glue over the window's own design.
- **CAD editor workspace (post-tag Phase 2)** — the GTK window is now a
  three-pane CAD workspace: feature tree with multi-select and V/L flags,
  GL viewport with standard views, ortho, fit, world axes, Alt+drag orbit
  and MMB-drag pan, and a property inspector for name, colour, position,
  dimensions/mass readouts and visibility/lock. Every control is a thin
  view over `cad_window_design()`; navigation never writes design state.
- **CAD authoring/analysis tools (post-tag Phase 3)** — the scrollable
  inspector adds a cube-target subtraction tool (local void centre, box
  half-extents, sphere radius, one undo slot, write-on-success refusals)
  and a persistent derived readout of bounds centre/extents, signed mass/
  volume, X gap and distance. Both are thin views over the headless
  `cad_menu_logic` truth; no new spec tokens are introduced.
- **MIG composites/hulls/voids train** — Composite rigid bodies (WP1–WP2), scene/spec persistence (WP3, v201/v202 plus v203 catalog hulls), CAD editor model (WP4/WP8), voids (WP7 complete 7.0a–7.0e), MFS robotics.
- **GTK4 modular kernel** — event controllers, overlay, dialogs; no kernel global simulation state; per-world config; module system (MPI hot-plug).

## Verification (current head, 2026-11-29)

- Canonical C suite: `test_mpe_suite --all` — 117 total, 115/115 blocking green, 2 diag-informational, blocking 0.
- Quick profile: 131/131 checks green, blocking 0, 2 informational.
- MGB/S2 bridge: PASS 44 FAIL 0 (tier A; tier B skipped sans s2tui).
- MFS robotics suite: 38/38 gates, gated pass 5/5, 12 info-diags.
- TUI smoke: PASS (all scenes).
- `make -j4` — clean; `a3_release_freeze=1`.

## Version macros

- `a3_version_string` = `v16R1` (raised from `v16R1-dev` at this release).
- External tag/release: `V1.6-RC1` (internal designation remains `v16R1`).

## Changelog since last release

- WP8 first slice: CAD editor model (undo/redo, groups, mirror, align/distribute, copy/paste, props, measure) — commit `a8c99a2`.
- CAD editor model menus (7/8/9) — commit `a8c99a2`.
- Docs sweep (readme, VERSION_HISTORY, RELEASE_POLICY, RELEASE_GATES, MIG_BUILD_PLAN, TESTING, etc.) — commits `db334fb`, `c297852`.

## Open items / next steps

- Per-part colour/name authoring is available through the CAD window's
  property inspector and the model API; the numeric menus do not expose
  every model verb.
- The Phase 3 tool group covers box/sphere subtraction and whole-design
  analysis. Arbitrary-parameter transform/property dialogs, selection-scoped
  measures, a two-click measure tool and section views remain deferred.
- `make everything` audit (not run in slice).
- v16S charter: MIG composites + spec grammar + editor (WP4–5), doc sweep + release policy (WP6).

> Note: the verification block above records the tagged state. Work on the
> current head after the tag hardened the same WP8 area: per-design undo/
> clipboard state, faithful copy/paste with group-id remap, spec-persisted
> part properties (v1 `colour`, dated v2 `name`), the wired headless menu
> logic, and the Phase 1/2 selection, flag, lock, view and analysis verbs
> with their GTK workspace, plus the Phase 3 subtract tools/analysis panel.
> `cad_wp8_model`, `cad_hardening`, `cad_phase1`, `cad_phase2` and
> `cad_phase3` now gate these contracts; the current head verifies at
> 115/115 + 2 informational (suite) and 131/131 + 2 informational (quick).

See `v16R1/docs/MIG_BUILD_PLAN.md` STATUS LINE + §9 ledger for the full record.
