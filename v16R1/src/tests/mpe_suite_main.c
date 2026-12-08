/* MPE Suite v2 — registry + main + link stubs.
 *
 * Single binary `test_mpe_suite`: exact-name dispatch, no substring fan-out.
 * Usage:
 *   ./test_mpe_suite --list      list tests
 *   ./test_mpe_suite <name>      run one test (exact match)
 *   ./test_mpe_suite             run all physics tests (diag excluded)
 *   ./test_mpe_suite --all       run all tests including diag-informational
 *
 * Exit code: number of failing tests (0 = green). Summary splits physics
 * vs diag exactly like tools/test_runner.py so diag never inflates green.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "core/physics_world.h"
#include "core/rigidbody.h"
#include "config/mpe_config.h"
#include "config/mpe_constants.h"
#include "physics/constraint.h"
#include "physics/spring_joint.h"
#include "physics/collision_mechanics.h"
#include "scene/scene_id_remap.h"
#include "ui_input/camera.h"
#include "mpe_test.h" /* MPE_SKIPPED and the shared harness contract */
/* ---- link stubs (same contract as v1 spring/scene tests) ---- */
camera main_camera_fov;
rigidbody *obj_per_scene = NULL;
int object_count = 0;
int object_capacity = 0;
int scene_find_object_index_by_id (uint32_t id) {
    (void) id;
    return -1;
}
rigidbody *scene_resolve_object_by_id (uint32_t id) {
    (void) id;
    return NULL;
}
uint32_t scene_allocate_object_id (void) {
    physics_world *w = physics_world_get_primary ();
    if (w -> next_object_id == 0) { w -> next_object_id = 1; }
    return w -> next_object_id++;
}
void scene_note_loaded_id (uint32_t id) {
    if ((id == 0) || (id == 0xFFFFFFFFu)) { return; }
    physics_world *w = physics_world_get_primary ();
    if (id >= w -> next_object_id) { w -> next_object_id = id + 1; }
}
int scene_ensure_pool_capacity (int n) {
    /* P3 note: stub always succeeds (real scene_init.c grows the pool and can
     * fail). Suite bodies are added via physics_world_add_* (which grows),
     * never via this stub, so the growth-failure path is covered by
     * scene_roundtrip save/load, not here. Do not route suite growth here. */
    (void) n;
    return 1;
}
void scene_clear (void) {
    /* DESPOT-2026-10-12 P3: the old stub zeroed body_count only, leaving
     * spring/constraint pools, contact cache, id-remap and next_object_id
     * stale across 45 in-process tests. Faithful subset of scene_init.c:553:
     * clear both joint pools, contact cache, remap, and bump revision so the
     * id-cache cannot serve a previous test's entries. Pool growth path
     * (scene_load.c:514) is exercised via scene_roundtrip, not here. */
    physics_world *w = physics_world_get_primary ();
    w -> body_count = 0;
    constraint_pool_init (w);
    joint_init_pool (w);
    contact_cache_clear (w);
    scene_id_remap_reset ();
    physics_world_bump_revision (w);
} /* ---- test declarations (suite A/B/C) ---- */
int mpe_t_two_world (void);
int mpe_t_revolute (void);
int mpe_t_revolute_matrix (void);
int mpe_t_cylinder_drop (void);
int mpe_t_driven_wheel (void);
int mpe_t_math3_inverse (void);
int mpe_t_floor_collision_diag (void);
int mpe_t_cylinder_sphere (void);
int mpe_t_cylinder_sphere_inside (void);
int mpe_t_cylinder_cube (void);
int mpe_t_cylinder_platform (void);
int mpe_t_cylinder_cylinder (void);
int mpe_t_list4_cylinder_floor (void);
int mpe_t_scene_roundtrip (void);
int mpe_t_composite_roundtrip (void);
int mpe_t_static_hold (void);
int mpe_t_rolling_decay (void);
int mpe_t_ccd_sweep (void);
int mpe_t_kinematic (void);
int mpe_t_determinism (void);
int mpe_t_momentum (void);
int mpe_t_angmom (void);
int mpe_t_spring (void);
int mpe_t_projectile (void);
int mpe_t_incline_accel (void);
int mpe_t_pendulum (void);
int mpe_t_bounce_series (void);
int mpe_t_friction_stop (void);
int mpe_t_stack (void);
int mpe_t_f10_long_run (void);
int mpe_t_sleep_contact_wake (void);
int mpe_t_f11_torture (void);
int mpe_t_frustum (void);
int mpe_t_frustum_culler (void);
int mpe_t_module (void);
int mpe_t_loader_lifecycle (void);
int mpe_t_diag_naming (void);
int mpe_t_ftc_ecosystem (void);
int mpe_t_mig_mass_composite (void);
int mpe_t_mig_pendulum_physical (void);
int mpe_t_mig_composite_stub (void);
int mpe_t_mig_composite_pool (void);
int mpe_t_mig_composite_world (void);
int mpe_t_mig_composite_cap64 (void);
int mpe_t_mig_composite_broadphase (void);
int mpe_t_mig_composite_narrowphase (void);
int mpe_t_mig_floor_ccd_composite (void);
int mpe_t_mig_composite_stack (void);
int mpe_t_mig_pendulum_com_offset (void);
int mpe_t_mig_determinism_twins (void);
int mpe_t_mig_boundary_rotated_part (void);
int mpe_t_mig_spec_roundtrip (void);
int mpe_t_mig_editor_roundtrip (void);
int mpe_t_mig_hull_point_collection (void);
int mpe_t_mig_hull_2d_proof (void);
int mpe_t_mig_hull_mass_props (void);
int mpe_t_mig_hull_sat_pairs (void);
int mpe_t_mig_hull_shape_catalog (void);
int mpe_t_mig_hull_sat_hulls (void);
int mpe_t_mig_hull_spawn (void);
int mpe_t_mig_hull_ellipsoid (void);
int mpe_t_mig_hull_render_stamp (void);
int mpe_t_mig_hull_analytic_ell (void);
int mpe_t_mig_spawner_ell_default (void); /* MIG WP4 4.6s */
int mpe_t_mig_rotor_spin_stability (void); /* MIG WP4 4.6t */
int mpe_t_mig_void_compose_core (void); /* MIG WP7 7.0a */
int mpe_t_mig_void_hook_composite (void); /* MIG WP7 7.0b */
int mpe_t_cad_editor_model (void);
int mpe_t_cad_void_model (void); /* MIG WP7 7.0b */
int mpe_t_scene_save_v202_void (void); /* MIG WP7 7.0d */
int mpe_t_scene_composite_cap64 (void); /* cap settlement 2026-12-01 */
int mpe_t_cad_subtract_void (void); /* MIG WP7 7.0c */
int mpe_t_cad_subtract_pose (void); /* subtract pose/mass 2026-12-01 */
int mpe_t_cad_view_math (void);
int mpe_t_cad_wp8_model (void); /* MIG WP8 */
int mpe_t_cad_hardening (void); /* Phase 0 correctness gates */
int mpe_t_cad_phase1 (void); /* Phase 1 model/verb gates */
int mpe_t_cad_phase2 (void); /* Phase 2 UI-backed headless gates */
int mpe_t_cad_phase3 (void); /* Phase 3 authoring/analysis tool gates */
/* 2026-11-28 physics-correctness audit regressions (append-only tail). */
int mpe_t_audit_config_snapshot (void);
int mpe_t_audit_broadphase_sweep (void);
int mpe_t_audit_revolute_motor_budget (void);
int mpe_t_audit_ccd_public_parity (void);
int mpe_t_audit_depenetration_units (void);
int mpe_t_audit_floor_gate (void);
int mpe_t_audit_wall_atomicity (void);
int mpe_t_audit_cache_telemetry (void);
int mpe_t_audit_zero_contact_split (void);
int mpe_t_audit_spring_validation (void);
int mpe_t_audit_rotor_and_damping (void);
int mpe_t_audit_manifold_islands (void);
int mpe_t_audit_ccd_remainder_gravity (void);
int mpe_t_audit_dt_warning (void);
int mpe_t_audit_warm_start_compression_policy (void);
int mpe_t_audit_angular_split_policy (void);
int mpe_t_audit_true_substepping (void);
int mpe_t_audit_revolute_cfm_policy (void);
int mpe_t_audit_revolute_warm_start_policy (void);
int mpe_t_audit_hull_cylinder_pair (void);
int mpe_t_audit_ngonal_ring_family (void);
int mpe_t_audit_terminal_hull_parity (void);
int mpe_t_audit_exact_cylinder_sdf (void);
int mpe_t_audit_ccd_rotation_guard (void);
int mpe_t_audit_hull_scene_persistence (void);
int mpe_t_audit_rolling_relative_motion (void);
int mpe_t_audit_hash_state_angular_velocity (void);
int mpe_t_audit_det_reduce_pi4_fallback (void);
int mpe_t_audit_anisotropy_cache_stamp (void);
int mpe_t_audit_anisotropy_cache_fields (void);
int mpe_t_audit_pool_chunk_plan (void);
int mpe_t_audit_buckling_guard_retirement (void);
typedef struct {
    const char *name;
    int (*fn) (void);
    int diag; /* 1 = diag-informational, excluded from default run */
} mpe_entry_t;
/* DESPOT-2026-09-29: metamorphic suite. These carry NO golden numbers -- they
 * assert relations (rotation equivariance, solver convergence monotonicity,
 * sleep thresholds, config reachability) that any correct engine satisfies
 * regardless of what it computes. That is the one property every defect in
 * this audit shared: the code and the expected number were wrong the same
 * way, or the measurement could not express the thing it was checking. */
extern int mpe_t_reference_math (void);
extern int mpe_t_mass_properties (void);
extern int mpe_t_meta_rotation (void);
extern int mpe_t_meta_convergence (void);
extern int mpe_t_meta_config_wiring (void);
extern int mpe_t_sleep_settle (void);
extern int mpe_t_mouse_look_axes (void);
extern int mpe_t_keydrive_axes (void);
extern int mpe_t_body_materials_live (void);
static const mpe_entry_t mpe_registry [] = {
    {"meta_rotation", mpe_t_meta_rotation, 0},
    {"meta_convergence", mpe_t_meta_convergence, 0},
    {"meta_config_wiring", mpe_t_meta_config_wiring, 0},
    {"sleep_settle", mpe_t_sleep_settle, 0},
    {"mouse_look_axes", mpe_t_mouse_look_axes, 0},
    {"keydrive_axes", mpe_t_keydrive_axes, 0},
    {"body_materials_live", mpe_t_body_materials_live, 0},
    {"mass_properties", mpe_t_mass_properties, 0},
    {"reference_math", mpe_t_reference_math, 0},
    {"two_world", mpe_t_two_world, 0},
    {"revolute", mpe_t_revolute, 0},
    {"revolute_matrix", mpe_t_revolute_matrix, 0},
    {"cylinder_drop", mpe_t_cylinder_drop, 0},
    {"driven_wheel", mpe_t_driven_wheel, 0},
    /* DESPOT-2026-09-29: was diag=1 (non-blocking). This is 256 fixed-seed SPD
     * matrices across scales 2^-24..2^24 plus singular-axis and non-finite
     * contracts -- the strongest test in the repo, filed next to two smoke
     * tests. Its failures must be blocking. */
    {"math3_inverse", mpe_t_math3_inverse, 0},
    /* Functionally a duplicate of cylinder_drop; kept informational. */
    {"floor_collision_diag", mpe_t_floor_collision_diag, 1},
    {"cylinder_sphere", mpe_t_cylinder_sphere, 0},
    {"cylinder_sphere_inside", mpe_t_cylinder_sphere_inside, 0},
    {"cylinder_cube", mpe_t_cylinder_cube, 0},
    {"cylinder_platform", mpe_t_cylinder_platform, 0},
    {"cylinder_cylinder", mpe_t_cylinder_cylinder, 0},
    {"list4_cylinder_floor", mpe_t_list4_cylinder_floor, 0},
    {"scene_roundtrip", mpe_t_scene_roundtrip, 0},
    {"composite_roundtrip", mpe_t_composite_roundtrip, 0},
    {"static_hold", mpe_t_static_hold, 0},
    {"rolling_decay", mpe_t_rolling_decay, 0},
    {"ccd_sweep", mpe_t_ccd_sweep, 0},
    {"kinematic", mpe_t_kinematic, 0},
    {"determinism", mpe_t_determinism, 0},
    {"momentum", mpe_t_momentum, 0},
    {"angmom", mpe_t_angmom, 0},
    {"spring", mpe_t_spring, 0},
    {"projectile", mpe_t_projectile, 0},
    {"incline_accel", mpe_t_incline_accel, 0},
    {"pendulum", mpe_t_pendulum, 0},
    {"bounce_series", mpe_t_bounce_series, 0},
    {"friction_stop", mpe_t_friction_stop, 0},
    {"stack", mpe_t_stack, 0},
    {"f10_long_run", mpe_t_f10_long_run, 0},
    {"sleep_contact_wake", mpe_t_sleep_contact_wake, 0},
    {"f11_torture", mpe_t_f11_torture, 0},
    /* DESPOT-2026-09-29: canonical frustum projects ONE point and never runs
     * the shipped culler in render/new_render.c (frustum_test.c re-implements
     * plane extraction locally and links no engine objects), so it proves
     * nothing about the culler. The real legacy frustum_test.c gates
     * 4 poses x 20k samples. Kept informational for the canonical case;
     * the shipped culler remains untested -- tracked, not claimed green. */
    /* DESPOT-2026-09-29: mpe_t_frustum_culler exercises the SHIPPED culler
     * (extracted to math4_special.h, called by the renderer) and is BLOCKING.
     * The old canonical case projected one point and is kept informational. */
    {"frustum_culler", mpe_t_frustum_culler, 0},
    {"frustum", mpe_t_frustum, 1},
    {"module", mpe_t_module, 0},
    {"loader_lifecycle", mpe_t_loader_lifecycle, 0},
    {"ftc_ecosystem", mpe_t_ftc_ecosystem, 0},
    /* Every rejection names itself: distinct codes, source + call site, hook
     * invoked exactly once. See mpe_suite_loader.c mpe_t_diag_naming. */
    {"diag_naming", mpe_t_diag_naming, 0},
    /* MIG stage-0 (v16S charter, docs/NON_UNIFORM_BODY.md WP0): mass/COM/
     * inertia composition against independent closed forms. Blocking from
     * day one — the later body-contract wiring inherits these sticks. */
    {"mig_mass_composite", mpe_t_mig_mass_composite, 0},
    /* WP1 step 1.1 pre-change probe (plan §3): runs against the UNMODIFIED
     * engine — the revolute + hand-authored tensor must already satisfy
     * the physical-pendulum closed form before any body-contract change. */
    {"mig_pendulum_physical", mpe_t_mig_pendulum_physical, 0},
    /* WP1 1.4 stub gate (plan §3; P4 ruling): the FIRST engine-facing
     * composite path — composed mass + full authored inertia tensor on a
     * sphere-backed body, parts recorded inert until WP2. The zero-clamp
     * sweep pins the pre-validation discipline: sanitize must never
     * regenerate what mig_compose authored (mpe_clamp_composite_events
     * stays zero in WP1 by design; it counts the WP2 cap + WP3 gate). */
    {"mig_composite_stub", mpe_t_mig_composite_stub, 0},
    /* WP2 2.1 gate (plan §4): composite TYPE + per-world part pool. Type
     * enum append, contiguous slices with per-body indices, inactive slots
     * never reused, shipped cap 16 counted once (config may opt up to the
     * 64 ceiling), clear as the sole compaction point, write-on-success
     * bad inputs. */
    {"mig_composite_pool", mpe_t_mig_composite_pool, 0},
    /* WP2 2.2 gate (plan §4): world API completion — whole-assembly
     * validation, stored-slice composition under the P2 cap, COM-framed
     * pool slices, effective per-part kg, and the composed-inertia guard
     * through static/kinematic/sanitize/wake. */
    {"mig_composite_world", mpe_t_mig_composite_world, 0},
    /* WP7 7.0e cap settlement: default 16, opt-in 64 must store every part
     * (17 catches the old staged[16] overflow; 64 pins the ceiling). */
    {"mig_composite_cap64", mpe_t_mig_composite_cap64, 0},
    /* WP2 2.3 gate (plan §4): broadphase part dispatch — the authored
     * covering sphere as the scalar bound, and the per-part COM-symmetric
     * AABB hull through the world pool (body rotation + part-local
     * rotation, inactive-part scalar fallback). */
    {"mig_composite_broadphase", mpe_t_mig_composite_broadphase, 0},
    /* WP2 2.4/2.5 gate (plan §4): part-pair ghost-view narrowphase —
     * one manifold per colliding part pair over the per-world pool, parent
     * identities with per-contact part stamps, part-local pose through the
     * AABB prefilter and primitive path, part-scoped warm-start keys, and
     * the plugin ABI bump (2, accepting 1). */
    {"mig_composite_narrowphase", mpe_t_mig_composite_narrowphase, 0},
    /* WP2 2.6 gate (plan §4): per-part floor manifolds (two sphere parts
     * over the infinite plane -> two parent-stamped manifolds) and the
     * floor CCD lowest-point scan over the part pool (tumbling L clamps
     * before tunneling; landing does not pump upward). */
    {"mig_floor_ccd_composite", mpe_t_mig_floor_ccd_composite, 0},
    /* WP2 2.8 gates (plan §4, charter §7): the stack value claim (ten
     * primitives vs one 10-part composite, same mass/materials — both
     * settle asleep, top blocks agree within the documented band), the
     * end-to-end mass contract through the solver (off-COM composite bob
     * vs the parallel-axis closed form, 1.5% house band), and the
     * §4.5 determinism twins (composite scene, 600-tick bitwise at the
     * ambient MPE_THREADS; landing verifies 1/4/8 by three env runs). */
    {"mig_composite_stack", mpe_t_mig_composite_stack, 0},
    {"mig_pendulum_com_offset", mpe_t_mig_pendulum_com_offset, 0},
    {"mig_determinism_twins", mpe_t_mig_determinism_twins, 0},
    /* 2026-11-10 audit gate: the world-edge safety net's composite
     * extrema conjugate the world axis by the part's OWN orientation,
     * not just the body's — a rotated cylinder part used to read its
     * half-length as its radius and sink 0.7 m under the net. */
    {"mig_boundary_rotated_part", mpe_t_mig_boundary_rotated_part, 0},
    /* MIG WP4 4.2: spec grammar reader — round-trip byte-identity plus the
     * reject-code battery (frozen grammar from docs/MIG_SPEC.md). */
    {"mig_spec_roundtrip", mpe_t_mig_spec_roundtrip, 0},
    /* MIG WP4 4.5: editor round-trip — save/load bitwise identity, editor
     * and terminal compose identical bodies, WP2 physics checks pass. */
    {"mig_editor_roundtrip", mpe_t_mig_editor_roundtrip, 0},
    {"mig_hull_point_collection", mpe_t_mig_hull_point_collection, 0},
    {"mig_hull_2d_proof", mpe_t_mig_hull_2d_proof, 0},
    {"mig_hull_mass_props", mpe_t_mig_hull_mass_props, 0},
    {"mig_hull_sat_pairs", mpe_t_mig_hull_sat_pairs, 0},
    /* MIG WP2.6 2.6.1: hull shape catalog — exact prism/pyramids/icosa
     * point sets + exposed face tables, closed-form oracles doubling as
     * the mechanical winding proof. */
    {"mig_hull_shape_catalog", mpe_t_mig_hull_shape_catalog, 0},
    /* MIG WP2.6 2.6.4: generic hull-vs-hull SAT (boolean + MTD) — the
     * side study's pp_sat.c transcription; the study's hand-derived
     * scenario oracles S1–S5 plus the refusal battery and a hull-box
     * depth-parity cross-pin. */
    {"mig_hull_sat_hulls", mpe_t_mig_hull_sat_hulls, 0},
    /* MIG WP2.6 2.6.5: hull bodies + spawn consumption — object_hull
     * bodies on per-world mesh pools, contacts gated on composite.hull,
     * mesh-props spawn consistency, flag-off ghost behavior, floor
     * rest/bounce and hull-hull oracles. */
    {"mig_hull_spawn", mpe_t_mig_hull_spawn, 0},
    {"mig_hull_ellipsoid", mpe_t_mig_hull_ellipsoid, 0},
    /* MIG WP2.6 2.6.6: the renderer unit-mesh contract — unit COM-frame
     * builds scale onto the stored collision verts exactly, and add_hull
     * stamps (kind, s, h) for the renderer's per-kind unit mesh. */
    {"mig_hull_render_stamp", mpe_t_mig_hull_render_stamp, 0},
    /* MIG WP4 4.6q: the analytic ellipsoid — the ell kind's exact O(1)
     * closed forms through the four new mig_hull SAT references, the
     * engine floor detector on a 45°-posed prolate ell, and the
     * add_hull (hull_analytic, hull_semi_axes) stamp. */
    {"mig_hull_analytic_ell", mpe_t_mig_hull_analytic_ell, 0},
    /* MIG WP4 4.6s: the ell spawns 2:1 prolate — the dedicated
     * spawner.ell_height dial (schema default 2) and the (1, 2)
     * spawn stamp the spawner hands add_hull. */
    {"mig_spawner_ell_default", mpe_t_mig_spawner_ell_default, 0},
    /* MIG WP4 4.6t: torque-free rotor spin stability — the spin-pump fix.
     * The L-rotor's fixed point is linearly unstable across a wide band of
     * |w|*dt; the old explicit-gyro fall-through pumped a tilted spinning
     * ellipsoid 60 -> 760 rad/s in flight. Newton on the SAME implicit
     * equation now owns the band: |L| conserved to round-off, |w| inside
     * the exact envelope, rotational energy never grows. */
    {"mig_rotor_spin_stability", mpe_t_mig_rotor_spin_stability, 0},
    {"mig_void_compose_core", mpe_t_mig_void_compose_core, 0},
    /* MIG WP7 7.0b: the hook-in — engine consumption of the tested void
     * core through add_composite: pool-inclusive is_void staging, negative
     * void mass, bound skip, refusals (-1), over-cap tail handling, and
     * the floor-rest skip (void below floor cannot phantom-contact). */
    {"mig_void_hook_composite", mpe_t_mig_void_hook_composite, 0},
    /* MIG WP4 4.6: the miniature CAD editor's DESIGN MODEL (cad/cad_editor.c)
     * — typed adds + full refusal battery (write-on-success, memcmp
     * witness), snap/rotate/dup/array transforms with the left-composition
     * pin, cad_build ≡ direct mig_compose + gap-preserved re-anchor (the
     * "spaces" property), frozen-spec-grammar persistence round trip
     * (bitwise + byte-identical emissions) + load refusals, caller cap,
     * and the deterministic ASCII plan view incl. the stale-glyph
     * regression. Standalone: nothing in the shipped GUI calls the model
     * yet — the terminal-style shell is the next brick. */
    {"cad_editor_model", mpe_t_cad_editor_model, 0},
    /* MIG WP7 7.0b: the void side of the CAD design model — void verbs,
     * density-only mass, twin-matching dims, to_spec grammar refusal,
     * void-aware build routing, void glyphs, net-mass header. */
    {"cad_void_model", mpe_t_cad_void_model, 0},
    /* MIG WP7 7.0b: SVF07 — a void-bearing composite refuses scene save
     * (v201 cannot express void records; reload would silently recompose
     * it heavier). Material-only composites still save. */
    {"scene_save_v202_void", mpe_t_scene_save_v202_void, 0},
    /* Cap settlement: a 17-part composite (legal only under the opt-in 64
     * cap) round-trips; a 16-cap world vetoes the file instead of silently
     * truncating persisted geometry. */
    {"scene_composite_cap64", mpe_t_scene_composite_cap64, 0},
    /* MIG WP7 7.0c: destructive subtract verbs — cad_subtract_box
     * partitions a cube target into up to 6 slabs around a void region,
     * cad_subtract_sphere uses the inscribed cube (disclosed envelope),
     * cad_undo restores the one-level snapshot. */
    {"cad_subtract_void", mpe_t_cad_subtract_void, 0},
    /* Subtract pose/mass: assembly-frame void centres, moved/rotated
     * targets cut in their local frame, explicit mass distributed at the
     * target's effective density (never multiplied by the slab count). */
    {"cad_subtract_pose", mpe_t_cad_subtract_pose, 0},
    /* MIG WP4 4.6b: the CAD window's VIEW MATH (cad/cad_view_math.c) —
     * orbit-camera basis (orthonormal + eye-on-axis), perspective
     * unprojection (center/edge rays), ray-vs-sphere/box/cylinder
     * picking with part-local orientation (quaternion conjugate;
     * cylinder axle LOCAL X per MPE_FTC_090), and the work-plane drag
     * projection (parallel/behind refusals). Every target is a
     * hand-derived closed form in the check comment. Standalone: the
     * window TU is GUI-only and suite-unlinked (the 4.4 panel
     * precedent) — the math that decides which part you clicked must
     * not be. */
    {"cad_view_math", mpe_t_cad_view_math, 0},
    {"cad_wp8_model", mpe_t_cad_wp8_model, 0},
    {"cad_hardening", mpe_t_cad_hardening, 0},
    {"cad_phase1", mpe_t_cad_phase1, 0},
    {"cad_phase2", mpe_t_cad_phase2, 0},
    {"cad_phase3", mpe_t_cad_phase3, 0},
    /* 2026-11-28 physics-correctness audit regressions (append-only tail). */
    {"audit_config_snapshot", mpe_t_audit_config_snapshot, 0},
    {"audit_broadphase_sweep", mpe_t_audit_broadphase_sweep, 0},
    {"audit_revolute_motor_budget", mpe_t_audit_revolute_motor_budget, 0},
    {"audit_ccd_public_parity", mpe_t_audit_ccd_public_parity, 0},
    {"audit_depenetration_units", mpe_t_audit_depenetration_units, 0},
    {"audit_floor_gate", mpe_t_audit_floor_gate, 0},
    {"audit_wall_atomicity", mpe_t_audit_wall_atomicity, 0},
    {"audit_cache_telemetry", mpe_t_audit_cache_telemetry, 0},
    {"audit_zero_contact_split", mpe_t_audit_zero_contact_split, 0},
    {"audit_spring_validation", mpe_t_audit_spring_validation, 0},
    {"audit_rotor_and_damping", mpe_t_audit_rotor_and_damping, 0},
    {"audit_manifold_islands", mpe_t_audit_manifold_islands, 0},
    {"audit_ccd_remainder_gravity", mpe_t_audit_ccd_remainder_gravity, 0},
    {"audit_dt_warning", mpe_t_audit_dt_warning, 0},
    {"audit_warm_start_compression_policy", mpe_t_audit_warm_start_compression_policy, 0},
    {"audit_angular_split_policy", mpe_t_audit_angular_split_policy, 0},
    {"audit_true_substepping", mpe_t_audit_true_substepping, 0},
    {"audit_revolute_cfm_policy", mpe_t_audit_revolute_cfm_policy, 0},
    {"audit_revolute_warm_start_policy", mpe_t_audit_revolute_warm_start_policy, 0},
    {"audit_hull_cylinder_pair", mpe_t_audit_hull_cylinder_pair, 0},
    {"audit_ngonal_ring_family", mpe_t_audit_ngonal_ring_family, 0},
    {"audit_terminal_hull_parity", mpe_t_audit_terminal_hull_parity, 0},
    {"audit_exact_cylinder_sdf", mpe_t_audit_exact_cylinder_sdf, 0},
    {"audit_ccd_rotation_guard", mpe_t_audit_ccd_rotation_guard, 0},
    {"audit_hull_scene_persistence", mpe_t_audit_hull_scene_persistence, 0},
    {"audit_rolling_relative_motion", mpe_t_audit_rolling_relative_motion, 0},
    {"audit_hash_state_angular_velocity", mpe_t_audit_hash_state_angular_velocity, 0},
    {"audit_det_reduce_pi4_fallback", mpe_t_audit_det_reduce_pi4_fallback, 0},
    {"audit_anisotropy_cache_stamp", mpe_t_audit_anisotropy_cache_stamp, 0},
    {"audit_anisotropy_cache_fields", mpe_t_audit_anisotropy_cache_fields, 0},
    {"audit_pool_chunk_plan", mpe_t_audit_pool_chunk_plan, 0},
    {"audit_buckling_guard_retirement", mpe_t_audit_buckling_guard_retirement, 0},
};
#define MPE_NTESTS ((int) (sizeof (mpe_registry) / sizeof (mpe_registry [0])))
/* Returns 0 pass, 1 fail, 2 skipped.
 * DESPOT-2026-09-29: a skipped case used to be indistinguishable from a pass
 * here, so `make test_suite` could report "29/29 green" with two cases having
 * executed nothing (wrong CWD, or a bundle not yet built). Skips are now
 * counted and printed, and excluded from the green count. */
static int mpe_run_one (const mpe_entry_t *e) {
    printf ("  Running %s...\n", e -> name);
    int fails = e -> fn ();
    if (fails == MPE_SKIPPED) {
        printf ("  [SKIP] %s (coverage did not run)\n", e -> name);
        return 2;
    } printf ("  [%s] %s (checks failed: %d)\n", fails == 0 ? "PASS" : "FAIL", e -> name, fails);
    return fails == 0 ? 0 : 1;
}
int main (int argc, char **argv) {
    /* DESPOT-2026-09-29 THE BIG ONE. The suite never loaded the config.
     *
     * g_cfg is a plain global in mpe_config_schema.c, so the C runtime
     * zero-initialises it. mpe_test_begin() only *saves* g_cfg, and nothing
     * in this binary's startup path called mpe_config_init() — so every test
     * that relied on the shared harness ran against an all-zero config:
     *
     *   solver_iterations    0   (real 64)  -> the sequential-impulse solver
     *                                            ran ZERO iterations
     *   solver.bias_factor   0   (real 0.1) -> no Baumgarte positional bias,
     *                                            i.e. no penetration recovery
     *   solver.penetration_slop 0 (real 0.01)
     *   body_defaults restitution/friction all 0 (real 0.5 / 0.3)
     *   world.gravity        0   (real -9.81)
     *   timestep.max_substeps 0  (real 5)
     *
     * The shipped game is fine: root_gtk.c calls mpe_config_init() twice, as
     * do headless_main.c and tui/tui_main.c. The MFS harness calls it in
     * mfs_test_world(). This suite was the one path that did not — so the
     * engine's own comment in physics_world.c about "a world initialised
     * before mpe_config_init() runs sees a zeroed g_cfg" was describing this
     * suite, permanently, and nobody connected the two.
     *
     * Loaded here, once, before any test runs. Individual test files that
     * call mpe_config_init() themselves are unaffected (idempotent). */
    mpe_config_init ();
    /* DESPOT-2026-09-29: print the regime up front so a CI log line records
     * which configuration produced the result. The suite is now expected to be
     * run once per regime (see tools/test_runner.py); a green result without
     * a regime tag is no longer a complete measurement. */
    {
        const char *regime = getenv ("MPE_TEST_REGIME");
        printf ("regime: %s\n", (regime && *regime) ? regime : "default");
    } printf ("MPE Suite v2 — src: v16R1 (single binary, exact dispatch)\n");
    printf ("============================================================\n");
    if (argc >= 2 && strcmp (argv [1], "--list") == 0) {
        printf ("Available tests:\n");
        for (int i = 0; i < MPE_NTESTS; i++) {
            printf ("  %s%s\n", mpe_registry [i].name, mpe_registry [i].diag ? " (diag)" : "");
        } return 0;
    }
    if (argc >= 2 && strcmp (argv [1], "--help") == 0) {
        printf ("usage: test_mpe_suite [--list] [--all] [<exact-name>]\n");
        return 0;
    } int include_diag = (argc >= 2 && strcmp (argv [1], "--all") == 0);
    if (argc >= 3 && argv [1][0] != '-' && argv [2][0] != '-') {
        /* Multi-name sequence in one process (bisection/debugging). */
        int failed = 0;
        for (int a = 1; a < argc; a++) {
            int found = 0;
            for (int i = 0; i < MPE_NTESTS; i++) {
                if (strcmp (mpe_registry [i].name, argv [a]) == 0) {
                    failed += mpe_run_one (&mpe_registry [i]);
                    found = 1;
                    break;
                }
            }
            if (!found) {
                printf ("No tests matching '%s'\n", argv [a]);
                failed++;
            }
        } return failed ? 1 : 0;
    } const char *only = NULL;
    if (argc >= 2 && !include_diag && argv [1][0] != '-') { only = argv [1]; }
    if (only) {
        for (int i = 0; i < MPE_NTESTS; i++) {
            if (strcmp (mpe_registry [i].name, only) == 0) { return mpe_run_one (&mpe_registry [i]); }
        } printf ("No tests matching '%s'\n", only);
        return 1;
    } int phys_pass = 0, phys_total = 0, diag_pass = 0, diag_total = 0, failed = 0;
    int skipped = 0;
    for (int i = 0; i < MPE_NTESTS; i++) {
        if (mpe_registry [i].diag && !include_diag) { continue; }
        int rc = mpe_run_one (&mpe_registry [i]);
        if (rc == 2) {
            /* Not a pass. Counted separately and reported, never green. */
            skipped++;
            continue;
        }
        if (mpe_registry [i].diag) {
            diag_total++;
            diag_pass += (rc == 0);
        } else {
            phys_total++;
            phys_pass += (rc == 0);
        } failed += rc;
    } printf ("\n============================================================\n");
    printf ("TEST SUMMARY\n");
    printf ("============================================================\n");
    printf ("Physics: %d/%d green | Diag/math: %d/%d (informational)\n", phys_pass, phys_total, diag_pass, diag_total);
    if (skipped) { printf ("SKIPPED (coverage did not run, NOT counted green): %d\n", skipped); }
    printf ("Total: %d | Blocking failures: %d\n", phys_total + diag_total, failed);
    return failed ? 1 : 0;
}
