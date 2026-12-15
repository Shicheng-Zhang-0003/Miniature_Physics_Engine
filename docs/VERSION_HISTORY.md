# Version History

- **current head — 2026-12-14 (MFS composite parity + documentation truth
  pass):** the MIG composite robot was rebuilt for parity with the body-based
  twin — builder geometry fixed (world-coordinate wheel parts; the old
  assembly-local authoring buried the COM at the origin), motor presets
  actually applied (they were zeroed), tire friction stamped at body level
  (the contact solver reads body-level friction for composite contacts), and
  the drive tick replaced with the child robot's exact per-wheel pipeline on
  an explicit spin state. A/B parity moved from +113%/+47% (straight/pivot
  over-delivery) to +0.8%/+4.1%, with bounded strafe (−6.5%) and half-forward
  (−24.5% launch transient) residuals — `v16R1/src/ecosystem/mfs/docs/KNOWN_FAILURES.md`
  → `[COMPOSITE-PARITY]`, model notes in `MODELS.md` §5a. Documentation pass:
  the stale "separate GUI/headless step paths, driven robots differ ~2.7%"
  claim (false since the 2026-10-23 single-driver unification) corrected in
  `docs/LIMITATIONS.md` + `v16R1/KNOWN_LIMITATIONS.md`; the stale
  `spread>0.05` parallel-edge gate claim corrected to the shipped
  `1e-6` gate (`collision_narrowphase.c:540`) in
  `v16R1/docs/NUMERICAL_GUARANTEES.md`; broken doc links re-pointed
  (v15S-path links, removed release-notes files); verification snapshots
  refreshed with dated numbers. Quick profile 134/134, canonical suite 120
  (118 blocking + 2 diag-informational), MFS 38/38 gated 5/0 (2026-12-14).
  Full profile not re-run in this slice; last record 2026-12-07 (413/411,
  MGB 44/0).
- **2026-12-07 (uncommitted post-V1.6-RC1 audit):** 32 `audit_*`
  regressions plus MIG/CAD/scene/release hardening. Quick profile 134/134
  checks green, canonical suite 120 total (118 blocking + 2
  diag-informational), full profile 413 checks / 411 passed / 2 xfailed /
  30 informational / 0 blocking failures, MGB 44/0. Determinism matrix
  (`gcc`, `clang`, O0/O3, MPE_THREADS=1/4/8; local extended runs also cover
  O1/O2/Os + native) with one 12-island hash (`82eb2bde`).
- **v16R1 — 2026-11-22: external tag V1.6-RC1 pushed (release; internal designation v16R1).** Full v16R1 head:
  MIG composites (WP1–WP2), scene/spec persistence (WP3), CAD editor model
  (WP4/WP8 first slice), CAD editor model menus (7/8/9 pages), voids (WP7
  complete 7.0a–7.0e), MFS robotics, GTK4 port, module system. Verification
  as of tag: suite 81/79 + 2 diag-informational, quick 95/95, mgb 44/0,
  mfs gated 5/0 + 12 info-diags, tui-smoke PASS, make everything audit not run
  in slice. See MIG_BUILD_PLAN STATUS LINE + §9 ledger.

- **v16R1 — 2026-11-19: WP7 void objects complete (7.0a–7.0e).**
  Sealed cavity subtraction, engine consumption, CAD void tool, scene v202
 /spec v2 void persistence, hull ring pieces, and part cap 16→64. See
  MIG_BUILD_PLAN §9.

- **v16R1 — 2026-10-25: train opened — the working head is officially v16R1.**
  The v15S official release committed the stable tree as-is; this head
  re-opens under the v16R1 train. The source tree itself is renamed
  `v15S/` → `v16R1/` (327 tracked paths, pure R100 renames), the version
  macros are bumped (`a3_version_string` → "v16R1-dev" and
  `a3_release_freeze_note` → "v16R1 development head (ex-v15S release
  train)" in **both** `mpe_version.h` and the `mpe_engine.h` duplicate),
  and every living reference re-pointed: `tools/test_runner.py` (SRC_DIR
  chain, the engine-version-contract gate that asserted the literal
  v15S-dev string, the manifest `source_tree` key), the runner contract
  tests, the loader jail error text, the MFS suite banner (`src: v16R1`),
  the MFS twin guard candidates + `build_tests.sh` engine discovery (both
  trees), the Windows install paths, and the living docs (readme title +
  Active head, docs/INDEX title + lineage row, RELEASE_POLICY head label +
  freeze-note pointer, BUILD / ARCHITECTURE / TESTING / KNOWN_LIMITATIONS /
  how_to_use titles, VERIFICATION / VALIDATION command paths, install
  instructions). Dated snapshots intentionally still say v15S — both
  release notes, the history rows above, AUDIT/DESPOT reports,
  RELEASE_GATES — as do the per-commit "port (v15S)" code-history comments
  and measured-baseline prose, so every record keeps naming the exact tree
  it was taken on. Verification: quick profile 60/60 (build + the updated
  version gate on the renamed tree), MFS unified suite 31/32 from the
  standalone 461 build against the renamed sibling 475 engine (the one
  failure is aim_solve, the pre-existing registration, failing identically
  on both trees), twin guard green (`in sync, artifacts ignored`), link
  check 76/0.

- **v15S — 2026-10-20: mathematical, programming, and operational audit.**
  Closed the concurrent-world worker-pool race and narrowphase shared-body
  races; added the prismatic angular lock and exact antipodal recovery;
  corrected cylinder/slab minimal-exit selection, cylinder cap-lens contacts,
  and small parallel-edge support; changed rolling resistance to use
  compression-only support; made MicroVim loads transactional and confined
  unlisted editor targets to direct `status/` files. See the detailed audit
  and current verification record in [`AUDIT_REPORT_2026-10-20.md`](AUDIT_REPORT_2026-10-20.md).

- **v15S — 2026-10-16: stable release candidate — all suites green.**
  Full multicore step pipeline: per-body CCD sweep (disjoint writes, per-pair
  margin replacing the global CCD obstacle margin that perturbed MFS tank /
  drive_directions / odometry_yaw — now unified 30/30 green (2026-10-19 audit)), per-pair narrowphase
  (pre-assigned manifold slots, bitwise identical at 1/4/8 threads), persistent
  pthread thread pool with dynamic load balancing. `legacy-f11_torture` guardrail
  fixed (safety_net is an operational guardrail, not a torture knob). Tank /
  drive_directions baselines rebased on the verified fixed point (heading 3.0639,
  disp 0.0837). Suite 46 registered / 44 blocking green; quick 60/60; all physics
  green under ASan/UBSan; determinism twins bitwise at 1/4/8 threads over 600-tick
  runs. `-Werror` on by default (0 warnings under `-Wall -Wextra -Werror`).
- **v15S — 2026-10-15: comprehensive audit + multicore.**
  Full audit of math, physics, programming, and operations. Island-based
  multicore solver (`MPE_THREADS`): per-island manifolds solved by
  dedicated threads, bitwise identical to serial at 1/4/8 threads
  (verified over 600-tick determinism twins). Damped warm-start
  infrastructure (`solver.warm_start_damping`, default 0.0=cold proven).
  Floor CCD now includes rotational lowest-point velocity (tumbling corners
  clamp before tunneling). S2 Bridge Phase 1: move existing bodies in place
  per refresh tick (`cfg->every > 0`), stable S2-atom → MPE-body mapping,
  zero-force bond lines that follow. `-Werror` on by default (0 warnings
  under `-Wall -Wextra -Werror`). Suite 46 registered / 44 blocking
  green; quick 59/59; determinism twins bitwise at 1/4/8 threads.
- **v15S — 2026-10-14: handling + keyboard drive.**
  Yaw runaway tamed (sustained rotate capped ≈ −4.4 rock-steady, was −13.5
  still creeping: governor + active damper, deadband 3.0–4.5 so green
  gates never see it; gamepad expo x^1.5); keyboard robot drive on
  G V B N C M (M verified free globally; pure mapping + `keydrive_axes`
  gate, pad keeps precedence while connected); FTC footprint into the 18 in
  cube (0.44, was 0.52 — centralized geometry, computed odom arms); aimed
  shots (power + elevation) so hive mouths score from legal spots
  (`shoot_power`, `hive_shot` gates). Suite 46 registered / 44 blocking
  green (floor 45 → 46); quick 60/60; MFS 29/30 (`tank` pre-existing;
  `yaw_stability`, `shoot_power`, `hive_shot` all green).
- **v15S — 2026-10-13: despot sweep (truth + hardening).**
  MGB-MKSTEMPS (P20's `mkstemp` broke every spawn with EINVAL — 32/32
  now); P11 cast recurrence ×4; `mod ls` count guard; v200 joint-commit
  accounting; microvim `:e` whitelist + failure propagation; TUI builder
  guards; solver-clamp + dt-clamp counters; depenetration single-knob
  wake; joint-beta help truth; N1/N2/N3/N4/N5/N6/N7/N9/N10/N11/N12
  honesty notes; runner docstring + makefile NOTE counts; Windows batch
  TMPDIR. Suite 45/43 green; quick 59/59; physics 104/105 (sole red the
  pre-existing `legacy-f11_torture`); tui-smoke PASS; MGB 32/32; MFS
  16/20 gated bit-identical to pristine.
- **v15S — 2026-10-09: diagnostics + S2 bridge.** `core/mpe_diag.h` makes
  every rejection name itself (subsystem, stable code, engine `file:line`,
  runtime values), fanned out to stderr, event log, debug terminal;
  `diag` replays the ring. Distinct return codes for every attach/detach/
  loader rejection — all still `< 0`. Everything modular now lives under
  `ecosystem/` (top-level `plugins/` removed) and the loader jails paths
  there. S2 molecular bridge renders a live petri dish: spawns `s2tui`,
  configures it through the existing shell, and stages strict `S2SAVE1`
  frames as static bodies with zero-force bond lines — display-only and
  stage-once. Suite 45 registered / 43 blocking green (added `diag_naming`,
  floor 44 → 45); runner quick 59/59; runner full 226 checks with 3 known
  pre-existing reds documented above.
- **v15S (through 2026-10-07)** — GTK4 port, module system (MPI hot-plug),
  per-world config, data-structure upgrades (growable pools, O(1) caches),
  kernel global-state removal, TUI stress suite (`stress`/`ccd` scenes,
  backend flags), 44 registered / 42 blocking green plus a 234-check
  verification profile (232 pass + 2 xfail + 6 info) green under ASan+
  UBSan; DESPOT audits 2026-10-01 through 2026-10-07 closed numerous
  findings (floor raised 42→44, F11 torture-leak recurrence closed, every
  physics formula re-verified against textbook statements, `[CLAMP-TAUTOLOGY]`
  closed, `[FRICTION-THRESH]` root-caused and fixed, regime matrix revived,
  FTC streamlined to one field / one robot / one controller).
**2026-10-20 (v15S, post-first-audit second pass):** close-out fixes across
core, physics, GUI parity, UI, scene loaders, plugin unload, MFS/MGB kits,
and the makefile operational gates: per-file markers `DESPOT-2026-10-20`;
V-01/V-02 gates green again after the `GTK_DEFINES`/`$(HARD_LIBS)`
hard-append fix; ledger addendum:
[`AUDIT_REPORT_2026-10-20.md`](AUDIT_REPORT_2026-10-20.md) "Second-pass
fixes". `MPE_THREADS` 1/4/8 twins re-verified md5-identical.

- **v15R3 (release)** — configuration system, physics-truth pass, full
  constraint framework, TUI debugger + snapshot suite, 29/29 headless green.
  Release notes: `release_notes_v15R3.md` (removed from the tree 2026-10-26;
  recover with `git show 7f06d5e:release_notes_v15R3.md`).
- **v15R2** — config-system hardening + MFS robotics (prior RC, parked now
  consolidated in `v15S/src/ecosystem/mfs/`).
- **v1.4 Alpha RC3** — domain-driven restructure, spatial-hash broadphase,
  physics-world encapsulation.
- **v1.4 Alpha 2** — warm-starting solver, multi-point contact manifolds.
- **v1.4 Alpha RC1** — spring joints, joint renderer, color painting, OBB
  raycast selection.
- **v1.3** — established instanced rendering and spatial-hash direction.

See [`v16R1/evolution.txt`](../v16R1/evolution.txt) for the full lineage back
to stage 0.
