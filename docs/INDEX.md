# 📚 Documentation Index — v16R1

Paths are relative to the repository root unless noted. This index covers the
active v16R1 head: GTK4 engine, modular kernel, MIG composite/hull/void train,
and the CAD editor model (WP8 first slice).

## Start here (the five-minute path)

| Document | Contents |
|---|---|
| [`readme.md`](../readme.md) | Status banner, overview, quick start, doc route |
| [`docs/QUICKSTART.md`](QUICKSTART.md) | Build, run, and controls |
| [`v16R1/BUILD.md`](../v16R1/BUILD.md) | Build instructions (Linux / MSYS2-MinGW / headless), make targets, `-Werror` |
| [`v16R1/how_to_use.md`](../v16R1/how_to_use.md) | The using-the-engine manual: keys, menus, debug terminal, workflows |
| [`docs/OVERVIEW.md`](OVERVIEW.md) | Design priorities, modular kernel |
| [`docs/WHATS_NEW.md`](WHATS_NEW.md) | Current head highlights and recent WP7/WP8 changes |
| [`docs/GLOSSARY.md`](GLOSSARY.md) | Project vocabulary + audit-tag decoder (DESPOT-…, E_BUSY, march, up-cell, …) |

## Write code (API & modules)

| Document | Contents |
|---|---|
| [`docs/API_REFERENCE.md`](API_REFERENCE.md) | Public C surface: world lifecycle, config, module ABI, registry, loader, joints, det_math, ownership rules |
| [`docs/MODULE_TUTORIAL.md`](MODULE_TUTORIAL.md) | Worked example: write, build, hot-load, attach, verify, unload a module (+ the pitfalls audit history) |
| [`v16R1/MODULES.md`](../v16R1/MODULES.md) | MPI contract (hot-plug physics), loader jail, rejection codes |
| [`v16R1/CONFIG.md`](../v16R1/CONFIG.md) | 92 tunables in 15 categories, live menu, terminal env/export, round-trip save |
| [`v16R1/DEV_GUIDE.md`](../v16R1/DEV_GUIDE.md) | Contributing, commit style, audit method, definition of done |
| [`v16R1/ARCHITECTURE.md`](../v16R1/ARCHITECTURE.md) | Kernel internals, per-world object, data structures |

## Engine physics & numerics

| Document | Contents |
|---|---|
| [`v16R1/PHYSICS.md`](../v16R1/PHYSICS.md) | Every equation as implemented: integrator, solver, collision, joints |
| [`v16R1/docs/NON_UNIFORM_BODY.md`](../v16R1/docs/NON_UNIFORM_BODY.md) | MIG design charter (what/why frozen) |
| [`v16R1/docs/MIG_BUILD_PLAN.md`](../v16R1/docs/MIG_BUILD_PLAN.md) | MIG execution playbook, status line, and §9 ledger |
| [`v16R1/docs/MIG_SPEC.md`](../v16R1/docs/MIG_SPEC.md) | MIG object spec grammar (frozen v1 core + v2 void extensions): parser/emitter rules, diag codes, round-trip contract |
| [`v16R1/src/ui_input/cad_menus.{c,h}`](../v16R1/src/ui_input/cad_menus.c) | CAD editor model menus (numeric pages on 7/8/9): selection/placement, add/place, group/clipboard; model-level first |
| [`v16R1/docs/NUMERICAL_GUARANTEES.md`](../v16R1/docs/NUMERICAL_GUARANTEES.md) | Precise numerical budgets — what holds, where, and what does not |
| [`v16R1/MULTICORE.md`](../v16R1/MULTICORE.md) | Threading model, island parallelism, determinism guarantees |
| [`v16R1/docs/DIAGNOSTICS.md`](../v16R1/docs/DIAGNOSTICS.md) | Self-reporting diagnostics & how to read them; S2 bridge transcript |

## Limits, gates & policy

| Document | Contents |
|---|---|
| [`v16R1/KNOWN_LIMITATIONS.md`](../v16R1/KNOWN_LIMITATIONS.md) | The complete honest list — measured, tracked, labeled (see also headline-only [`docs/LIMITATIONS.md`](LIMITATIONS.md)) |
| [`v16R1/REMAINING_WORK.md`](../v16R1/REMAINING_WORK.md) | Live TODO and open items |
| [`v16R1/RELEASE_GATES.md`](../v16R1/RELEASE_GATES.md) | Release exit criteria (P0/P1/P2/P3 + v15S addendum) |
| [`v16R1/RELEASE_POLICY.md`](../v16R1/RELEASE_POLICY.md) | Release classes; v15S as evolution head over the frozen v15R3 record |
| [`v16R1/TESTING.md`](../v16R1/TESTING.md) | Test suite, regime matrix, metamorphic tests, oracle discipline |

## Verification, validation & external audits

| Document | Contents |
|---|---|
| [`docs/VERIFICATION.md`](VERIFICATION.md) | Test runner profiles (`quick` / `physics` / `full`), gates, how to run |
| [`docs/VALIDATION.md`](VALIDATION.md) | External physics validation against non-project authorities |
| [`v16R1/docs/EXTERNAL_VERIFICATION.md`](../v16R1/docs/EXTERNAL_VERIFICATION.md) | Consolidated equation-level external truth record |
| [`docs/AUDIT_REPORT_2026-10-20.md`](AUDIT_REPORT_2026-10-20.md) | Full mathematical / programming / operational audit of the v15S head |
| [`v16R1/docs/AUDIT_REPORT_2026-10-21.md`](../v16R1/docs/AUDIT_REPORT_2026-10-21.md) | Second robotics-physics deep dive (traction, CCD resting gate, fleet wiring) |
| [`v16R1/docs/DESPOT_AUDIT_2026-10-01.md`](../v16R1/docs/DESPOT_AUDIT_2026-10-01.md) | External audit — math, programming, operational |
| [`v16R1/docs/DESPOT_AUDIT_2026-10-07.md`](../v16R1/docs/DESPOT_AUDIT_2026-10-07.md) | External audit — full tree; the LIE-ledger round |
| [`v16R1/docs/DESPOT_AUDIT_2026-10-08.md`](../v16R1/docs/DESPOT_AUDIT_2026-10-08.md) | External audit — "Tandem-Helix: everything open" |
| [`v16R1/docs/DESPOT_AUDIT_2026-10-12.md`](../v16R1/docs/DESPOT_AUDIT_2026-10-12.md) | External audit — full sweep |
| [`v16R1/docs/DESPOT_AUDIT_2026-10-13.md`](../v16R1/docs/DESPOT_AUDIT_2026-10-13.md) | External audit — full sweep |
| [`v16R1/docs/DESPOT_AUDIT_2026-10-19.md`](../v16R1/docs/DESPOT_AUDIT_2026-10-19.md) | External audit — engine truth ledger across the twin repos |

## History & records

| Document | Contents |
|---|---|
| [`docs/VERSION_HISTORY.md`](VERSION_HISTORY.md) | Release lineage v1.2-alpha → v16R1 |
| [`release_notes_v16R1.md`](../release_notes_v16R1.md) | Current release notes (V1.6-RC1, 2026-11-22) |
| [`V1.6-RC1_RELEASE_NOTES.md`](../V1.6-RC1_RELEASE_NOTES.md) | External-tag release notes (external designation V1.6-RC1) |
| `fix_log.txt` | Execution history of fix scripts (tracked intentionally; see `.gitignore`) |

## MFS robotics sub-documents (`v16R1/src/ecosystem/mfs/docs/`)

| Document | Contents |
|---|---|
| [`ARCHITECTURE.md`](../v16R1/src/ecosystem/mfs/docs/ARCHITECTURE.md) | MFS internal structure and data flow |
| [`FTC_SPECS.md`](../v16R1/src/ecosystem/mfs/docs/FTC_SPECS.md) | Control scheme and regulation details for the league |
| [`MODELS.md`](../v16R1/src/ecosystem/mfs/docs/MODELS.md) | Motor / drivetrain / physics models behind `ftc/` |
| [`TESTING.md`](../v16R1/src/ecosystem/mfs/docs/TESTING.md) | MFS suite (38 gated cases) and how to run it (`build_tests.sh`) |
| [`VALIDATION.md`](../v16R1/src/ecosystem/mfs/docs/VALIDATION.md) | MFS-level validation records |
| [`KNOWN_FAILURES.md`](../v16R1/src/ecosystem/mfs/docs/KNOWN_FAILURES.md) | Measured failures the MFS layer documents and works around |
| [`SYNC_CONTRACT.md`](../v16R1/src/ecosystem/mfs/docs/SYNC_CONTRACT.md) | Twin-tree sync discipline (461-MFS / 472-MGB), what `sync_mfs_check.sh` governs |

## Keeping this index honest

Adding a document? Add a row here in the same commit. Deleting one? Remove
its row **and** fix anything that points at it (search first:
`grep -rn '<filename>' docs v15S README*`). This file previously missed
`v16R1/docs/AUDIT_REPORT_2026-10-21.md`, `v16R1/docs/EXTERNAL_VERIFICATION.md`,
`v16R1/how_to_use.md`, the whole MFS sub-document section, and link-rotted
`release_notes_v15R3.md` — that is exactly the drift class this rule guards
 against. (The same class struck again twice after that note was written:
`release_notes_v15S.md` was removed at the V1.6-RC1 cutover (`1ce8de2`) and
`release_notes_v15R3.md` was deleted again in `18a413b`; both remain
recoverable from git history, and the rows above now point only at files
that exist.)
