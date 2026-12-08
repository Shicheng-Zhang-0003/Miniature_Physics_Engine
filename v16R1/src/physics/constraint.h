/* MPE_FTC_060 header, updated MPE_FTC_063.
 * Per-world pools: every function takes the owning world explicitly (or,
 * for solvers, derives bodies from it). No file-scope pool remains; the
 * legacy global pool is retired. */
#ifndef constraint_h
#define constraint_h
#include "../core/rigidbody.h"
#include <stdint.h>
#include <stdbool.h>
struct physics_world;
typedef enum {
    constraint_spring,
    constraint_revolute,
    constraint_fixed,
    constraint_prismatic,
    constraint_distance,
    constraint_rope
} constraint_type;
typedef struct {
    vector3 anchor_a;
    vector3 anchor_b;
    vector3 axis_a;
    vector3 axis_b; /* FIX-AUDIT: per-body hinge axis. Zero = fall back to axis_a (legacy callers). */
    float motor_target_speed;
    float motor_max_torque;
    /* Per-tick torque budget bookkeeping (N*m applied as feedforward, N*m*s
     * spent by the constraint row). Never persistent drive state. */
    float motor_torque_banked;
    float motor_impulse_budget_used;
    float limit_min_rad;
    float limit_max_rad;
    bool motor_enabled;
    bool limits_enabled;
    /* Persistent angle tracking for limit enforcement (revolute limits). */
    float accumulated_angle;
    bool angle_initialized;
    vector3 reference_axis_a;
    vector3 reference_axis_b;
    /* Opt-in accumulated-impulse warm start (rows 0-4 only; row 5 is the
     * motor and is deliberately never seeded). pre_step promotes acc->seed
     * once per tick; every solve call adds its delta to acc. */
    float warm_acc [5];
    float warm_seed [5];
    bool warm_valid;
    bool warm_pending;
} revolute_params;
typedef struct {
    vector3 anchor_a;
    vector3 anchor_b;
    vector3 axis_a; /* Slide axis in body A's local space */
    vector3 axis_b; /* Slide axis in body B's local space (zero = same as axis_a) */
    float limit_min; /* Minimum translation along axis (meters) */
    float limit_max; /* Maximum translation along axis (meters) */
    bool limits_enabled;
    bool motor_enabled;
    float motor_target_speed; /* Target linear speed along axis (m/s) */
    float motor_max_force; /* Maximum motor force (N) */
    /* Persistent position tracking for limit enforcement. */
    float accumulated_position;
    bool position_initialized;
    vector3 reference_axis_a;
    vector3 reference_axis_b;
} prismatic_params;
typedef struct {
    vector3 anchor_a;
    vector3 anchor_b;
} fixed_params;
typedef struct {
    vector3 anchor_a;
    vector3 anchor_b;
    float rest_length;
} distance_params;
typedef struct {
    vector3 anchor_a;
    vector3 anchor_b;
    float rest_length; /* Maximum distance (rope length) */
} rope_params; /* Inequality distance constraint: pulls only, no push */
typedef struct {
    constraint_type type;
    uint32_t body_id_a;
    uint32_t body_id_b;
    bool is_active;
    union {
        revolute_params revolute;
        fixed_params fixed;
        distance_params distance;
        prismatic_params prismatic;
        rope_params rope;
    } p;
} constraint;
struct physics_world;
/* Single validity/capacity predicates shared by motor feedforward, the
 * revolute constraint row, sleep gating and diagnostics. `is_active` means
 * configured with finite values and non-negative torque; `can_drive` adds
 * strictly positive torque capacity, so a zero-torque motor contributes
 * exactly zero impulse on every path. */
bool constraint_revolute_motor_is_active (const revolute_params *p);
bool constraint_revolute_motor_can_drive (const revolute_params *p);
void constraint_pool_init (struct physics_world *world);
/* Invalidate opt-in joint warm-start state (slot reuse / setter / reset). */
void constraint_revolute_clear_warm (revolute_params *p);
int constraint_add_revolute (struct physics_world *world, uint32_t id_a, uint32_t id_b, vector3 anchor_a,
                             vector3 anchor_b, vector3 axis_a);
int constraint_add_fixed (struct physics_world *world, uint32_t id_a, uint32_t id_b, vector3 anchor_a,
                          vector3 anchor_b);
int constraint_add_distance (struct physics_world *world, uint32_t id_a, uint32_t id_b, vector3 anchor_a,
                             vector3 anchor_b, float rest_length);
void constraint_remove (struct physics_world *world, int index);
int constraint_get_count (const struct physics_world *world);
void constraint_set_revolute_motor (struct physics_world *world, int index, bool enabled, float target_speed,
                                    float max_torque);
/* Scene persistence support (v200): per-body hinge axis, joint limits,
 * and read-only pool access. Setters validate index/type and no-op
 * otherwise, so loading corrupt entries cannot destabilize live joints. */
void constraint_set_revolute_axes (struct physics_world *world, int index, vector3 axis_a, vector3 axis_b);
void constraint_set_revolute_limits (struct physics_world *world, int index, bool enabled, float limit_min_rad,
                                     float limit_max_rad);
/* Prismatic joint (slider) API */
int constraint_add_prismatic (struct physics_world *world, uint32_t id_a, uint32_t id_b, vector3 anchor_a,
                              vector3 anchor_b, vector3 axis_a);
void constraint_set_prismatic_axes (struct physics_world *world, int index, vector3 axis_a, vector3 axis_b);
void constraint_set_prismatic_limits (struct physics_world *world, int index, bool enabled, float limit_min,
                                      float limit_max);
void constraint_set_prismatic_motor (struct physics_world *world, int index, bool enabled, float target_speed,
                                     float max_force);
/* Rope constraint (inequality distance, pull-only) API */
int constraint_add_rope (struct physics_world *world, uint32_t id_a, uint32_t id_b, vector3 anchor_a, vector3 anchor_b,
                         float max_length);
int constraint_pool_capacity (void);
const constraint *constraint_pool_at (const struct physics_world *world, int index);
/* Solve joints — call once per solver iteration inside solver loop. */
void constraint_solve_all (struct physics_world *world, float dt);
/* TRUTH: once-per-tick joint pre-step (angle/slide integration + index cache).
 * Must be called once before the iteration loop; solve() must not integrate. */
void constraint_pre_step_all (struct physics_world *world, float dt);
/* Active joint endpoint ids (for island building). Returns count. */
int constraint_get_active_ids (const struct physics_world *world, uint32_t *ids_a, uint32_t *ids_b, int capacity);
/* Motor drive — call once per tick before velocity integration. */
void constraint_apply_motors (struct physics_world *world, float dt);
/* Axis-drift correction — call exactly ONCE per tick AFTER the solver loop.
 * Never inside it: the positional error is iteration-invariant, so inner
 * calls multiply the correction by the iteration count (energy pump). */
void constraint_correct_axis_drift_all (struct physics_world *world, float dt);
#endif
