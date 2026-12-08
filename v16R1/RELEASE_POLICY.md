# MPE Release Policy (v15R3 record + v16R1 head)

This tree carries the v15R3 release record in git history (tagged there with `a3_release_freeze = 1`). The v16R1 head is tagged and released as **external tag `V1.6-RC1`** (tag pushed 2026-11-22, `a3_release_freeze = 1`, version string "v16R1"). **Internal designation remains `v16R1`**; external GitHub tag/release is `V1.6-RC1` (release notes: `release_notes_v16R1.md`). `a3_version_string` stayed `v16R1-dev` during development and was raised to `v16R1` at the release-cut commit. The v16S charter (MIG composites, spec grammar, editor WP4-5, doc sweep, release policy WP6) remains planned post-v16R1. **Current checked-out head:** dirty post-release development; `a3_version_string` is `v16R1-dev` and `a3_release_freeze=0`. Tagged `V1.6-RC1` uses `v16R1` + `a3_release_freeze=1`.
Accepted changes from here on: correctness, stability, validation,
documentation, and hygiene only — no new features.

`v16R1` is the active evolution head on top of `v15R3`: GTK4 port, module
system (MPI hot-plug), per-world config, data-structure upgrades
(growable pools, O(1) caches), kernel global-state removal, and the TUI
stress suite. It keeps the v15R3 physics-truth contract (defaults
bit-identical unless noted) and extends the suite to 72 registered / 70
blocking green + 2 diag-informational (41 physics + 29 MIG/composite
gates + 2 diag; 2026-11-11 raised the floor 46 -> 61, then 61 -> 65
with the WP2.5 convex-hull gates, 65 -> 66 on 2026-11-12 with WP2.6's
first hull-catalog gate, 66 -> 67 later the same day with the
generic hull-vs-hull SAT gate, 67 -> 68 with the hull-body
spawn/consumption gate, 68 -> 69 with the UV-ellipsoid gate, and
69 -> 70 with the renderer unit-mesh contract gate, WP2.6 2.6.6, and
70 -> 71 on 2026-11-13 with the CAD editor design-model gate, WP4 4.6,
71 -> 72 on 2026-11-14 with the CAD view-math gate, WP4 4.6b).

## What v15 Delivered

The v15 series introduced the centralised configuration system:
1. `src/config/` folder with LOCKED constants manifest and tunable registry.
2. Engine code migration to read from the config store.
3. Permanent storage of tunables to `status/engine.cfg`.
4. In-engine menu toggle (key `6`) for live parameter editing.
5. Terminal `env`/`export` rewire to the registry.

## Change Classes Accepted

Under the v15R3 freeze:

1. Correctness fixes with headless proof (new or extended tests).
2. Stability fixes required by validation (F5–F11, 69-case suite (67 blocking)).
3. Build and repository hygiene.
4. Documentation updates to match the architecture.
5. Validation improvements (tests, TUI snapshot scenes, gates).

## Explicitly Deferred (post-release)

- Multithreading (islands currently skip-only, solve stays single-threaded).
- In-engine creation UI and scene persistence for fixed/distance/prismatic/
  rope creation UI (solver supports all five constraint types + springs; v200 persists
  springs + all five constraint types).
- Complete UI state-machine rewrite (magic-level dispatch split, not yet FSM).
- Per-object config persistence beyond nice_value.
- Quadratic aero drag (current drag is linear-viscous retention).
- SIMD math (scalar core; ~1136-object perf wall stands).

## Landed Since the Original List (no longer deferred)

- Full sim-state global removal (physics_world owns bodies/IDs/joints/caches).
- Continuous collision detection (swept TOI + remainder integration).
- Solver islanding (union-find sleep islands).
- Scene format v200 (stable IDs, joints, CRC32, atomic staged load).
- Poisson restitution, split impulse, rolling resistance, gyroscopic torque.
  **Note (2026-09-29):** the gyroscopic term uses an implicit-midpoint update
  (correct under external torque) and a loose runaway backstop in place of the
  old 0.2*|omega| magnitude cap, which discarded the direction of the
  gyroscopic acceleration. Torque-free angular momentum is still conserved only
  to ~2.7% in 2 s -- that drift is the first-order integrator, not the cap.
- Physics-truth pass: Verlet-exact free flight, post-integration Poisson gate,
  strict warm-start, true cylinder SDF, hysteresis deleted, speed-clamp and
  restitution-cap deleted. Intentional behavior change vs v14S: default
  angular_damping_scale is now 1.0 (truth vacuum; v14S hardcoded 0.97 rotary
  damping) and sleep can be disabled via sleep.enable for truth validation.
- F11 torture guardrails: gravity −17…−1, solver_iterations ≥96 (proven
  envelope for the 10:1 validation column; convergence proof in
  `src/scene/scene_init.c`). F11 verdict is robustness-only by spec.
- Sleep truth: three-gate wake (first-touch pair novelty via the contact
  cache, fast-other velocity gate, deep overlap) — resting stacks settle
  and sleep; slow pushers and kinematic platforms wake sleepers at any
  speed. Fixes the release-cycle F10 10-stack 13 m/s runaway.
- Terminal debugger + snapshot suite (`mpe-tui`, `src/tui/`): live ncurses
  inspector plus deterministic pipeable state dumps; `make tui-smoke`.
- Adversarial headless tests: `f10_long_run` (settle gates incl. run-max),
  `sleep_contact_wake` (first-touch wake + no-churn control), `f11_torture`
  (fixed-seed config extremes, corruption gates). Suite total: 45 registered / 43 blocking
  green on the v15S head; 29/29 on the frozen v15R3 tag. The v15S head is NOT
  fully green across the *whole* runner — see the superseded notice in
  `RELEASE_GATES.md` for the three known reds (f11 torture, MFS CCD margin,
  and the MFS summary contract that reports it).
- Driven-wheel truth: test moved into the resolvable spin regime with
  load-bearing gates (grounded height, rolling coupling, spin cap).

## Release Goal (met)

`v15R3` is tagged:
- all MPE_TASK_24 through MPE_TASK_41 are complete,
- all P0 gates pass (see `RELEASE_GATES.md` release verdict),
- the config system round-trips (save → restart → load),
- the menu and terminal both edit live parameters,
  - and physics behaviour at defaults is identical to v14S except the
  documented truth-fix exceptions (vacuum angular damping, removed clamps).
