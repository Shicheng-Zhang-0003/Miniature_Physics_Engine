/* MPE_TASK_26_CONFIG_API_BEGIN */
#ifndef mpe_config_h
#define mpe_config_h
#include <stdbool.h>
#include <stddef.h>
/* ==================================================================
 * MPE Tunable Configuration Store
 *
 * This header defines:
 * 1. mpe_config_t — the live struct holding all tunable values
 * 2. mpe_param — metadata describing each tunable (for menu/terminal)
 * 3. The registry API for init/get/set/save/load
 *
 * Hot-path code reads g_cfg.<group>.<field> directly.
 * Cold-path code (menu, terminal, save/load) iterates the registry.
 * ================================================================== */
/* ------------------------------------------------------------------
 * Parameter metadata enums
 * ------------------------------------------------------------------ */
typedef enum { p_float, p_int, p_bool } param_type;
typedef enum {
    cat_world,
    cat_timestep,
    cat_sleep,
    cat_solver,
    cat_depenetration,
    cat_broadphase,
    cat_joints,
    cat_boundary,
    cat_spawner,
    cat_body_defaults,
    cat_camera,
    cat_render,
    cat_ui,
    cat_composite /* MIG WP2 2.1: appended, existing category values stable */,
    cat_mfs /* MIG WP5 5.2: MFS adoption toggle */
} param_category;
/* ------------------------------------------------------------------
 * The live config struct — all tunables grouped by domain
 * ------------------------------------------------------------------ */
/* True substepping bounds. `timestep.max_substeps` is the GUI frame
 * catch-up cap; these macros are for the separate full-step partition knob. */
#define MPE_INTEGRATION_SUBSTEPS_MIN 1
#define MPE_INTEGRATION_SUBSTEPS_MAX 8

typedef struct {
    struct {
        float gravity;
        float drag;
        float floor_friction_s;
        float floor_friction_k;
        float rolling_resistance_coeff; /* MFS_132 */
        float angular_damping_scale; /* FIX-AUDIT: was hardcoded 0.97 */
    } world;
    struct {
        int solver_iterations;
        int max_substeps; /* GUI frame catch-up cap, NOT integration substeps */
        /* 1 = today's single canonical step; 2..8 = N full physics steps
         * inside one physics_world_step() call. Default-off because every
         * pin, hash and trajectory in the suite assumes one 1/60 tick. */
        int integration_substeps;
        float max_linear_speed;
        float max_angular_speed;
    } timestep;
    struct {
        float linear_thresh_sq;
        float angular_thresh_sq;
        float timer_duration;
        float wake_linear_thresh_sq;
        float wake_angular_thresh_sq;
        /* TRUTH: master switch. Sleep is a NON-PHYSICAL optimization (freezes
         * micro-creep/pendulum/rolling tails, zeroes energy). 1=game (sleep),
         * 0=truth validation (never sleeps; solver alone must settle). */
        int enable;
    } sleep;
    struct {
        /* TRUTH (DESPOT-2026-10-01 labelled, was misleading names):
         * penetration_slop = single contact slop (m). bias_factor /
         * max_separation_bias drive ONLY split-impulse positional correction
         * (no velocity Baumgarte anywhere — see collision_solver header).
         * restitution_velocity_thresh is a SPEED (m/s, stored float, sign
         * enforced at use). timestep.max_linear/angular_speed are
         * inform-only (never scale velocities; see rigidbody.c). Names kept
         * for registry stability; physics in comments is authoritative. */
        float penetration_slop;
        float bias_factor;
        float max_separation_bias;
        float restitution_velocity_thresh;
        /* max_restitution_bias REMOVED (dead knob; Newton bound is physical). */
        float static_friction_thresh;
        float warm_start_match_dist_sq;
        /* DESPOT-2026-10-08 damped warm-start experiment: scales cached
         * normal seed (0.0 = cold, current proven behaviour; 1.0 = full
         * restore, measured regression F10 4/27 + f11 0.28 m). Default 0.0
         * so shipped behaviour is byte-identical. Temp harnesses may set
         * 0.1/0.2/0.5 to test the damped hypothesis against f10/f11 gates;
         * promotion requires stability proof, not a knob flip. */
        float warm_start_damping;
        /* Opt-in exact cylinder SDF gate. 0 = shipped capsule-proxy
         * narrowphase (byte-identical trajectories). 1 = reject a
         * cylinder pair when the analytic-support GJK distance proves the
         * two finite solids are separated, before the conservative manifold
         * path runs. Flat caps and arbitrary relative orientations are
         * represented exactly by the support functions, not by a sphere
         * or hemispherical end cap. */
        int exact_cylinder_sdf;
        /* Opt-in conservative rotation-only CCD guard. 0 = shipped:
         * a body with zero linear velocity has no sphere-sweep TOI, so a
         * tumbling cylinder can pass an obstacle during its own spin.
         * 1 = add each body's angular tip travel (|ω|·bounding_radius·dt)
         * to its swept radius and emit an early conservative clamp when
         * that tip travel closes the remaining gap. */
        int ccd_rotation_guard;
    } solver;
    struct {
        float correction_factor;
        float max_correction;
        /* penetration_slop REMOVED (single-slop unification: solver slop rules). */
        float wake_depth_thresh;
        int rebuild_iterations;
    } depenetration;
    struct {
        float cell_size_default;
        float cell_size_min;
        float cell_size_max;
        float cell_size_multiplier;
        int max_cell_span_per_axis;
    } broadphase;
    struct {
        float max_acceleration;
        float default_spring_k;
        float default_damping;
        float soft_spring_k;
        float soft_damping;
        float revolute_beta; /* FIX-AUDIT */
        float revolute_max_bias; /* FIX-AUDIT */
        float revolute_motor_gain; /* FIX-AUDIT */
        /* Opt-in K-space constraint regularization (0 = shipped rigid rows).
         * Dimensionless add to the ACTIVE revolute diagonals only; motor row
         * stays untouched. Default-off: every pinned hinge trajectory/ERP
         * gate assumes perfectly rigid rows. */
        float revolute_cfm;
        /* Opt-in accumulated-impulse warm start for revolute rows 0-4.
         * 0 = shipped cold solve; motor row 5 is NEVER seeded or accumulated. */
        float revolute_warm_start;
    } joints;
    struct {
        float floor_emergency_slop;
        /* DESPOT-2026-10-03: the world-edge safety net is a FAIL-SAFE, and a
         * fail-safe that is always on makes "nothing fell through the world"
         * vacuously true. f10_long_run and f11_torture both gate a `fallen`
         * counter, and with the net hard-wired neither can ever fire --
         * boundary_apply_box_cfg enforces all four sub-conditions, so the
         * check was reporting the clamp, not the physics.
         *
         * Default 1 (unchanged shipped behaviour). A test sets it to 0 to
         * remove the net and prove the CONTACT SOLVER holds bodies up on its
         * own, which is the property the gate claims. An observability
         * mechanism that can never trigger is not one. */
        int safety_net_enabled;
        /* AUDIT: floor_velocity_slop removed — it was registered but never
         * read by any code path (bounce-vs-rest is velocity-gated in the
         * Poisson pass, not depth-gated). */
    } boundary;
    struct {
        float mass;
        float radius;
        float cube_mass;
        float cube_extent;
        float cyl_mass;
        float cyl_radius;
        float cyl_half_length;
        float speed;
        float friction_s;
        float friction_k;
        int overlap_max_attempts;
        float overlap_thresh;
        /* MIG WP2.6 spawn-menu: hull spawner defaults. size = s (prism/
         * pyr4/pyr3 base width, icosa edge, ell equatorial diameter);
         * height = h (prism/pyramid heights, ignored for icosa and ell).
         * MIG WP4 4.6s: the ell spawns its OWN polar diameter ell_height
         * (schema default 2.0 — the visible 2:1 prolate shape; the
         * equatorial diameter stays hull_size s; h below s is oblate).
         * Floor 0.02: the ell spawn's circumradius is max(s, h)/2 and
         * add_hull's window opens at 0.01. */
        float hull_mass;
        float hull_size;
        float hull_height;
        float ell_height; /* MIG WP4 4.6s: the ell's own polar diameter. */
    } spawner;
    struct {
        float sphere_restitution;
        float sphere_fric_s;
        float sphere_fric_k;
        float cube_restitution;
        float cube_fric_s;
        float cube_fric_k;
        float cylinder_restitution; /* MFS_165 */
        float cylinder_fric_s; /* FIX-AUDIT */
        float cylinder_fric_k; /* FIX-AUDIT */
    } body_defaults;
    struct {
        float move_speed;
        float mouse_sensitivity;
        float steer_sensitivity;
        float horizontal_friction;
        float jump_height;
        float ijkl_speed;
    } camera;
    struct {
        float light_x, light_y, light_z;
        float ambient_strength;
        float specular_coeff;
        float specular_exponent;
    } render;
    struct {
        float change_rate_game;
        float change_rate_debug;
        int long_run_ticks;
        float enter_spawn_delay;
        float enter_spawn_interval;
    } ui;
    struct {
        /* MIG WP2 2.1 (charter §4.1, P2 ruling): per-composite part ceiling.
         * An assembly above the cap keeps its first max_parts and counts one
         * mpe_clamp_composite_events substitute. Default 16 preserves the
         * shipped P2 cap; WP7 7.0e raised the frozen MIG/CAD ceiling to 64,
         * so the schema now accepts 1..64 (opt-in raise) while the world's
         * hard ceiling remains MIG_SPEC_MAX_PARTS/CAD_MAX_PARTS = 64. */
        int max_parts;

        /* MIG WP2.5 2.5.0: convex hulls behind this flag. Every hull
         * increment ships behind composite.hull; default 0 = all hull paths
         * OFF, no behavior change unless flipped. Read once at spawn time;
         * not re-read mid-session. Not the load path — scene files do not
         * carry hull state. */
        int hull;
    } composite;
    struct {
        /* MIG WP5 5.2: build the FTC robot as a single object_composite
         * body instead of chassis + separate wheels + revolute joints.
         * 0 = child-body robot (existing, default), 1 = composite robot.
         * Default 0 for the entire WP5 — no behavior change unless flipped.
         * Read once at spawn time in ftc_fleet_spawn; not re-read mid-session. */
        int composite;
    } mfs;
} mpe_config_t;
/* ------------------------------------------------------------------
 * Parameter registry entry — describes one tunable
 * ------------------------------------------------------------------ */
typedef struct {
    const char *key; /* "solver.iterations" — file/terminal key */
    const char *display; /* "Solver Iterations" — menu label       */
    const char *help; /* tooltip / man text                     */
    param_type type;
    param_category category;
    void *storage; /* pointer into g_cfg                     */
    double def; /* default value                          */
    double min; /* clamp lower bound                      */
    double max; /* clamp upper bound                      */
    bool debug_only; /* requires debug mode to mutate          */
} mpe_param;
/* ------------------------------------------------------------------
 * The global config instance — hot path reads this directly
 * ------------------------------------------------------------------ */
extern mpe_config_t g_cfg;
/* DESPOT-2026-09-29: idempotent init. Call before building ANY body, because
 * body materials are stamped from g_cfg at construction time and are never
 * retro-fitted. Building a body while g_cfg is still zero yields a body with
 * zero friction and zero restitution that can never be repaired. */
void mpe_config_ensure_ready (void);
/* True once the config has been initialised. Gated by a suite test so a
 * zero-config world can never be certified again. */
bool mpe_config_is_ready (void);
/* TEST HOOK ONLY: reproduce the "config not yet initialised" precondition. */
void mpe_config_force_unready_for_test (void);
/* ------------------------------------------------------------------
 * The registry table — cold path iterates this
 * Declared in mpe_config_schema.c, extern'd here for iteration.
 * ------------------------------------------------------------------ */
extern const mpe_param *g_registry;
extern const size_t g_registry_count;
/* ------------------------------------------------------------------
 * Registry API
 * ------------------------------------------------------------------ */
/* Initialize g_cfg to compile-time defaults. Call once at startup. */
void mpe_config_init (void);
/* Reset all tunables to their defaults. */
void mpe_config_reset_defaults (void);
/* Typed getters — return false for a missing key, NULL output, or type mismatch. */
bool mpe_config_get_float (const char *key, float *out);
bool mpe_config_get_int (const char *key, int *out);
bool mpe_config_get_bool (const char *key, bool *out);
/* Typed setters — look up by key, clamp to [min,max], write to g_cfg.
 * Returns false for a missing key, type mismatch, non-finite float, or a
 * value that required clamping. */
bool mpe_config_set_float (const char *key, float value);
bool mpe_config_set_int (const char *key, int value);
bool mpe_config_set_bool (const char *key, bool value);
/* Serialization — text INI format to/from disk.
 * load: missing keys keep defaults; unknown keys ignored; returns false on IO error.
 * save: writes all params grouped by category. */
bool mpe_config_load (const char *path);
bool mpe_config_save (const char *path);
/* DESPOT-2026-10-04 (torture-leak closure): guarded save. Refuses (returns
 * false, logs to stderr, bumps the blocked counter) when F11 torture values
 * are live in g_cfg, so no caller can publish torture as the next boot's
 * defaults. Use for EVERY write to status/engine.cfg; the raw mpe_config_save
 * stays for the F11 backup path (which must capture the CLEAN config before
 * randomizing) and for explicit torture dumps. */
bool mpe_config_save_guarded (const char *path);
unsigned long mpe_config_torture_save_blocked_total (void);
/* Iteration helpers for menu/terminal. */
size_t mpe_config_count_by_category (param_category cat);
size_t mpe_config_get_by_category (param_category cat, const mpe_param **out_params, size_t max_params);
/* Find a param by key. Returns NULL if not found. */
const mpe_param *mpe_config_find (const char *key);
/* Category name for display. */
const char *mpe_config_category_name (param_category cat);
/* MPE_TASK_39_FIX_BACKUP_DECL_BEGIN */
bool mpe_config_save_backup (const char *path);
bool mpe_config_load_backup (const char *path);
/* MPE_TASK_39_FIX_BACKUP_DECL_END */
#endif /* mpe_config_h */
/* MPE_TASK_26_CONFIG_API_END */
