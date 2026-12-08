/* MPE_FTC_063: per-world constraint pool (revolute, fixed, distance, prismatic, rope).
 * No file-scope pool remains; every entry point takes the owning world.
 * Solver entry points derive bodies from the world for the same reason. */
#include "constraint.h"
#include "revolute_joint.h"
#include "islands.h"
#include "../core/physics_world.h"
#include "../config/mpe_constants.h"
#include "../core/simd_math.h"
bool constraint_revolute_motor_is_active (const revolute_params *p) {
    return p && p -> motor_enabled && isfinite (p -> motor_target_speed) &&
           isfinite (p -> motor_max_torque) && (p -> motor_max_torque >= 0.0f);
}
bool constraint_revolute_motor_can_drive (const revolute_params *p) {
    return constraint_revolute_motor_is_active (p) && (p -> motor_max_torque > 0.0f);
}
void constraint_revolute_clear_warm (revolute_params *p) {
    if (!p) { return; }
    for (int i = 0; i < 5; i++) { p -> warm_acc [i] = 0.0f; p -> warm_seed [i] = 0.0f; }
    p -> warm_valid = false;
    p -> warm_pending = false;
}
void constraint_pool_init (struct physics_world *world) {
    if (!world) { return; }
    for (int i = 0; i < mpe_max_joints; i++) {
        constraint_revolute_clear_warm (&world -> revolute_constraints [i].p.revolute);
        world -> revolute_constraints [i].is_active = false;
    } world -> revolute_constraint_count = 0;
}
int constraint_add_revolute (struct physics_world *world, uint32_t id_a, uint32_t id_b, vector3 anchor_a,
                             vector3 anchor_b, vector3 axis_a) {
    if (!world) { return -1; }
    if ((id_a == 0) || (id_b == 0) || (id_a == id_b)) { return -1; }
    /* FIX-AUDIT: zero hinge axis used to silently become a ball-joint lock
     * (normalise(0)=0 -> perpendicular = full relative spin killed). Reject. */
    if (vector3_length_squared (axis_a) < 1e-12f) { return -1; }
    for (int i = 0; i < mpe_max_joints; i++) {
        if (!world -> revolute_constraints [i].is_active) {
            world -> revolute_constraints [i].type = constraint_revolute;
            world -> revolute_constraints [i].body_id_a = id_a;
            world -> revolute_constraints [i].body_id_b = id_b;
            world -> revolute_constraints [i].p.revolute.anchor_a = anchor_a;
            world -> revolute_constraints [i].p.revolute.anchor_b = anchor_b;
            /* axis_a is in body A's local space. Transform to body B's local space:
             * axis_world = q_a * axis_a; axis_b = q_b^-1 * axis_world = q_b^-1 * q_a * axis_a */
            vector3 axis_a_norm = vector3_normalisation (axis_a);
            rigidbody *body_a_ptr = NULL, *body_b_ptr = NULL;
            for (int bi = 0; bi < world -> body_count; bi++) {
                if (world -> bodies [bi].object_id == id_a)
                    body_a_ptr = &world -> bodies [bi];
                else if (world -> bodies [bi].object_id == id_b)
                    body_b_ptr = &world -> bodies [bi];
            } vector3 axis_b_local = axis_a_norm;
            if (body_a_ptr && body_b_ptr) {
                vector4 q_a = body_a_ptr -> orientation;
                vector4 q_b = body_b_ptr -> orientation;
                vector3 axis_world = vector4_rotate_to_vector3 (q_a, axis_a_norm);
                vector4 q_b_inv = {q_b.w, -q_b.x, -q_b.y, -q_b.z};
                axis_b_local = vector4_rotate_to_vector3 (q_b_inv, axis_world);
                axis_b_local = vector3_normalisation (axis_b_local);
            } world -> revolute_constraints [i].p.revolute.axis_a = axis_a_norm;
            world -> revolute_constraints [i].p.revolute.axis_b = axis_b_local;
            world -> revolute_constraints [i].p.revolute.motor_enabled = false;
            world -> revolute_constraints [i].p.revolute.limits_enabled = false;
            world -> revolute_constraints [i].p.revolute.motor_target_speed = 0.0f;
            world -> revolute_constraints [i].p.revolute.motor_max_torque = 0.0f;
            world -> revolute_constraints [i].p.revolute.limit_min_rad = 0.0f;
            world -> revolute_constraints [i].p.revolute.limit_max_rad = 0.0f;
            world -> revolute_constraints [i].p.revolute.accumulated_angle = 0.0f;
            world -> revolute_constraints [i].p.revolute.angle_initialized = false;
            world -> revolute_constraints [i].p.revolute.reference_axis_a = vector3_zero ();
            world -> revolute_constraints [i].p.revolute.reference_axis_b = vector3_zero ();
            constraint_revolute_clear_warm (&world -> revolute_constraints [i].p.revolute);
            world -> revolute_constraints [i].is_active = true;
            world -> revolute_constraint_count++;
            return i;
        }
    } return -1;
}
void constraint_remove (struct physics_world *world, int index) {
    if (!world) { return; }
    if ((index < 0) || (index >= mpe_max_joints)) { return; }
    if (!world -> revolute_constraints [index].is_active) { return; }
    if (world -> revolute_constraints [index].type == constraint_revolute) {
        constraint_revolute_clear_warm (&world -> revolute_constraints [index].p.revolute);
    }
    world -> revolute_constraints [index].is_active = false;
    world -> revolute_constraint_count--;
}
int constraint_add_fixed (struct physics_world *world, uint32_t id_a, uint32_t id_b, vector3 anchor_a,
                          vector3 anchor_b) {
    if (!world) { return -1; }
    if ((id_a == 0) || (id_b == 0) || (id_a == id_b)) { return -1; }
    for (int i = 0; i < mpe_max_joints; i++) {
        if (!world -> revolute_constraints [i].is_active) {
            world -> revolute_constraints [i].type = constraint_fixed;
            world -> revolute_constraints [i].body_id_a = id_a;
            world -> revolute_constraints [i].body_id_b = id_b;
            world -> revolute_constraints [i].p.fixed.anchor_a = anchor_a;
            world -> revolute_constraints [i].p.fixed.anchor_b = anchor_b;
            world -> revolute_constraints [i].is_active = true;
            world -> revolute_constraint_count++;
            return i;
        }
    } return -1;
}
int constraint_add_distance (struct physics_world *world, uint32_t id_a, uint32_t id_b, vector3 anchor_a,
                             vector3 anchor_b, float rest_length) {
    if (!world) { return -1; }
    if ((id_a == 0) || (id_b == 0) || (id_a == id_b)) { return -1; }
    if (!isfinite (rest_length) || rest_length < 0.0f) { return -1; }
    for (int i = 0; i < mpe_max_joints; i++) {
        if (!world -> revolute_constraints [i].is_active) {
            world -> revolute_constraints [i].type = constraint_distance;
            world -> revolute_constraints [i].body_id_a = id_a;
            world -> revolute_constraints [i].body_id_b = id_b;
            world -> revolute_constraints [i].p.distance.anchor_a = anchor_a;
            world -> revolute_constraints [i].p.distance.anchor_b = anchor_b;
            world -> revolute_constraints [i].p.distance.rest_length = rest_length;
            world -> revolute_constraints [i].is_active = true;
            world -> revolute_constraint_count++;
            return i;
        }
    } return -1;
} /* Prismatic (slider) joint: single-axis slide. */
int constraint_add_prismatic (struct physics_world *world, uint32_t id_a, uint32_t id_b, vector3 anchor_a,
                              vector3 anchor_b, vector3 axis_a) {
    if (!world) { return -1; }
    if ((id_a == 0) || (id_b == 0) || (id_a == id_b)) { return -1; }
    if (vector3_length_squared (axis_a) < 1e-12f) { return -1; }
    for (int i = 0; i < mpe_max_joints; i++) {
        if (!world -> revolute_constraints [i].is_active) {
            world -> revolute_constraints [i].type = constraint_prismatic;
            world -> revolute_constraints [i].body_id_a = id_a;
            world -> revolute_constraints [i].body_id_b = id_b;
            world -> revolute_constraints [i].p.prismatic.anchor_a = anchor_a;
            world -> revolute_constraints [i].p.prismatic.anchor_b = anchor_b;
            /* DESPOT-2026-09-26: axis_a is in body A's local space. The old
             * code copied it verbatim into axis_b, so a prismatic created
             * between rotated bodies slid along misaligned axes. Same
             * transform as constraint_add_revolute: axis_world = q_a*axis_a,
             * axis_b = q_b^-1*axis_world. Falls back to axis_a when bodies
             * are not yet in the world (creation order). */
            {
                vector3 axis_a_norm = vector3_normalisation (axis_a);
                vector3 axis_b_local = axis_a_norm;
                rigidbody *pa = NULL, *pb = NULL;
                for (int bi = 0; bi < world -> body_count; bi++) {
                    if (world -> bodies [bi].object_id == id_a)
                        pa = &world -> bodies [bi];
                    else if (world -> bodies [bi].object_id == id_b)
                        pb = &world -> bodies [bi];
                }
                if (pa && pb) {
                    vector3 axis_world = vector4_rotate_to_vector3 (pa -> orientation, axis_a_norm);
                    vector4 q_b_inv = {pb -> orientation.w, -pb -> orientation.x, -pb -> orientation.y, -pb -> orientation.z};
                    axis_b_local = vector3_normalisation (vector4_rotate_to_vector3 (q_b_inv, axis_world));
                } world -> revolute_constraints [i].p.prismatic.axis_a = axis_a_norm;
                world -> revolute_constraints [i].p.prismatic.axis_b = axis_b_local;
            } world -> revolute_constraints [i].p.prismatic.limits_enabled = false;
            world -> revolute_constraints [i].p.prismatic.limit_min = 0.0f;
            world -> revolute_constraints [i].p.prismatic.limit_max = 0.0f;
            world -> revolute_constraints [i].p.prismatic.motor_enabled = false;
            world -> revolute_constraints [i].p.prismatic.motor_target_speed = 0.0f;
            world -> revolute_constraints [i].p.prismatic.motor_max_force = 0.0f;
            world -> revolute_constraints [i].p.prismatic.accumulated_position = 0.0f;
            world -> revolute_constraints [i].p.prismatic.position_initialized = false;
            world -> revolute_constraints [i].p.prismatic.reference_axis_a = vector3_zero ();
            world -> revolute_constraints [i].p.prismatic.reference_axis_b = vector3_zero ();
            world -> revolute_constraints [i].is_active = true;
            world -> revolute_constraint_count++;
            return i;
        }
    } return -1;
} /* Rope constraint: inequality distance (pulls only). */
int constraint_add_rope (struct physics_world *world, uint32_t id_a, uint32_t id_b, vector3 anchor_a, vector3 anchor_b,
                         float max_length) {
    if (!world) { return -1; }
    if ((id_a == 0) || (id_b == 0) || (id_a == id_b)) { return -1; }
    if (!isfinite (max_length) || max_length < 0.0f) { return -1; }
    for (int i = 0; i < mpe_max_joints; i++) {
        if (!world -> revolute_constraints [i].is_active) {
            world -> revolute_constraints [i].type = constraint_rope;
            world -> revolute_constraints [i].body_id_a = id_a;
            world -> revolute_constraints [i].body_id_b = id_b;
            world -> revolute_constraints [i].p.rope.anchor_a = anchor_a;
            world -> revolute_constraints [i].p.rope.anchor_b = anchor_b;
            world -> revolute_constraints [i].p.rope.rest_length = max_length;
            world -> revolute_constraints [i].is_active = true;
            world -> revolute_constraint_count++;
            return i;
        }
    } return -1;
}
int constraint_get_count (const struct physics_world *world) {
    if (!world) { return 0; }
    return world -> revolute_constraint_count;
}
void constraint_set_revolute_motor (struct physics_world *world, int index, bool enabled, float target_speed,
                                    float max_torque) {
    if (!world) { return; }
    if ((index < 0) || (index >= mpe_max_joints)) { return; }
    if (!world -> revolute_constraints [index].is_active) { return; }
    if (world -> revolute_constraints [index].type != constraint_revolute) { return; }
    world -> revolute_constraints [index].p.revolute.motor_enabled = enabled;
    /* Reject corrupt persisted/scripted values at the API boundary: NaN and
     * negative torque must never become an unclamped motor row. */
    world -> revolute_constraints [index].p.revolute.motor_target_speed =
        isfinite (target_speed) ? target_speed : 0.0f;
    world -> revolute_constraints [index].p.revolute.motor_max_torque =
        (isfinite (max_torque) && max_torque >= 0.0f) ? max_torque : 0.0f;
    world -> revolute_constraints [index].p.revolute.motor_torque_banked = 0.0f;
    world -> revolute_constraints [index].p.revolute.motor_impulse_budget_used = 0.0f;
    constraint_revolute_clear_warm (&world -> revolute_constraints [index].p.revolute);
}
void constraint_set_revolute_axes (struct physics_world *world, int index, vector3 axis_a, vector3 axis_b) {
    if (!world) { return; }
    if ((index < 0) || (index >= mpe_max_joints)) { return; }
    if (!world -> revolute_constraints [index].is_active) { return; }
    if (world -> revolute_constraints [index].type != constraint_revolute) { return; }
    if (vector3_length_squared (axis_a) < 1e-12f) { return; }
    world -> revolute_constraints [index].p.revolute.axis_a = vector3_normalisation (axis_a);
    /* Zero axis_b means "same as axis_a" (legacy callers). */
    world -> revolute_constraints [index].p.revolute.axis_b = (vector3_length_squared (axis_b) > 1e-12f)
        ? vector3_normalisation (axis_b)
        : world -> revolute_constraints [index].p.revolute.axis_a;
    constraint_revolute_clear_warm (&world -> revolute_constraints [index].p.revolute);
}
void constraint_set_revolute_limits (struct physics_world *world, int index, bool enabled, float limit_min_rad,
                                     float limit_max_rad) {
    if (!world) { return; }
    if ((index < 0) || (index >= mpe_max_joints)) { return; }
    if (!world -> revolute_constraints [index].is_active) { return; }
    if (world -> revolute_constraints [index].type != constraint_revolute) { return; }
    if ((!isfinite (limit_min_rad)) || (!isfinite (limit_max_rad))) { return; }
    world -> revolute_constraints [index].p.revolute.limits_enabled = enabled;
    world -> revolute_constraints [index].p.revolute.limit_min_rad =
        (limit_min_rad < limit_max_rad) ? limit_min_rad : limit_max_rad;
    world -> revolute_constraints [index].p.revolute.limit_max_rad =
        (limit_min_rad < limit_max_rad) ? limit_max_rad : limit_min_rad;
    /* Reset angle tracking when limits are (re)enabled so initial configuration
     * establishes the reference frame. */
    if (enabled) {
        world -> revolute_constraints [index].p.revolute.accumulated_angle = 0.0f;
        world -> revolute_constraints [index].p.revolute.angle_initialized = false;
        world -> revolute_constraints [index].p.revolute.reference_axis_a = vector3_zero ();
        world -> revolute_constraints [index].p.revolute.reference_axis_b = vector3_zero ();
    }
    constraint_revolute_clear_warm (&world -> revolute_constraints [index].p.revolute);
} /* Prismatic joint setters */
void constraint_set_prismatic_axes (struct physics_world *world, int index, vector3 axis_a, vector3 axis_b) {
    if (!world) { return; }
    if ((index < 0) || (index >= mpe_max_joints)) { return; }
    if (!world -> revolute_constraints [index].is_active) { return; }
    if (world -> revolute_constraints [index].type != constraint_prismatic) { return; }
    if (vector3_length_squared (axis_a) < 1e-12f) { return; }
    world -> revolute_constraints [index].p.prismatic.axis_a = vector3_normalisation (axis_a);
    world -> revolute_constraints [index].p.prismatic.axis_b = (vector3_length_squared (axis_b) > 1e-12f)
        ? vector3_normalisation (axis_b)
        : world -> revolute_constraints [index].p.prismatic.axis_a;
    /* Reset position tracking when axes change. */
    world -> revolute_constraints [index].p.prismatic.accumulated_position = 0.0f;
    world -> revolute_constraints [index].p.prismatic.position_initialized = false;
    world -> revolute_constraints [index].p.prismatic.reference_axis_a = vector3_zero ();
    world -> revolute_constraints [index].p.prismatic.reference_axis_b = vector3_zero ();
}
void constraint_set_prismatic_limits (struct physics_world *world, int index, bool enabled, float limit_min,
                                      float limit_max) {
    if (!world) { return; }
    if ((index < 0) || (index >= mpe_max_joints)) { return; }
    if (!world -> revolute_constraints [index].is_active) { return; }
    if (world -> revolute_constraints [index].type != constraint_prismatic) { return; }
    if ((!isfinite (limit_min)) || (!isfinite (limit_max))) { return; }
    world -> revolute_constraints [index].p.prismatic.limits_enabled = enabled;
    world -> revolute_constraints [index].p.prismatic.limit_min = (limit_min < limit_max) ? limit_min : limit_max;
    world -> revolute_constraints [index].p.prismatic.limit_max = (limit_min < limit_max) ? limit_max : limit_min;
    if (enabled) {
        world -> revolute_constraints [index].p.prismatic.accumulated_position = 0.0f;
        world -> revolute_constraints [index].p.prismatic.position_initialized = false;
        world -> revolute_constraints [index].p.prismatic.reference_axis_a = vector3_zero ();
        world -> revolute_constraints [index].p.prismatic.reference_axis_b = vector3_zero ();
    }
}
void constraint_set_prismatic_motor (struct physics_world *world, int index, bool enabled, float target_speed,
                                     float max_force) {
    if (!world) { return; }
    if ((index < 0) || (index >= mpe_max_joints)) { return; }
    if (!world -> revolute_constraints [index].is_active) { return; }
    if (world -> revolute_constraints [index].type != constraint_prismatic) { return; }
    world -> revolute_constraints [index].p.prismatic.motor_enabled = enabled;
    world -> revolute_constraints [index].p.prismatic.motor_target_speed =
        isfinite (target_speed) ? target_speed : 0.0f;
    world -> revolute_constraints [index].p.prismatic.motor_max_force =
        (isfinite (max_force) && max_force >= 0.0f) ? max_force : 0.0f;
}
int constraint_pool_capacity (void) {return mpe_max_joints;}
const constraint *constraint_pool_at (const struct physics_world *world, int index) {
    if (!world) { return NULL; }
    if ((index < 0) || (index >= mpe_max_joints)) { return NULL; }
    if (!world -> revolute_constraints [index].is_active) { return NULL; }
    return &world -> revolute_constraints [index];
} /* Global id cache retired: lookups go through the owning world's
 * per-world cache (physics_world_body_by_id), so interleaved worlds
 * and threads can never alias each other's entries. */
/* Global id cache retired: lookups go through the owning world's
 * per-world cache (physics_world_index_by_id), so interleaved worlds
 * and threads can never alias each other's entries. */
static rigidbody *find_body_by_id_cached (struct physics_world *world, uint32_t id) {
    return physics_world_body_by_id (world, id);
}
static void constraint_dispatch (struct physics_world *world, float dt, bool motors_pass) {
    if ((!world) || (!world -> bodies) || (world -> body_count <= 0) || (world -> revolute_constraint_count <= 0)) { return; }
    if (!(dt > 0.0f) || !isfinite (dt)) { return; }
    for (int i = 0; i < mpe_max_joints; i++) {
        if (!world -> revolute_constraints [i].is_active) { continue; }
        constraint *c = &world -> revolute_constraints [i];
        rigidbody *body_a = find_body_by_id_cached (world, c -> body_id_a);
        rigidbody *body_b = find_body_by_id_cached (world, c -> body_id_b);
        if ((!body_a) || (!body_b)) { continue; }
        /* Island skip (solve pass only): a fully-sleeping island's joint
         * solve is a no-op. Motors always apply (pre-integration drive),
         * and an ENABLED motor keeps its bodies awake: motor torque is
         * written straight to the accumulator (no force-wake trip), so a
         * sleeping robot would otherwise never hear its own drive. */
        if (motors_pass) {
            /* Only a motor that can actually exert torque/force keeps bodies
             * awake; a disabled or zero-capacity motor is a no-op. */
            bool can_drive = false;
            if (c -> type == constraint_revolute) {
                can_drive = constraint_revolute_motor_can_drive (&c -> p.revolute);
            } else if (c -> type == constraint_prismatic) {
                can_drive = c -> p.prismatic.motor_enabled && isfinite (c -> p.prismatic.motor_target_speed) &&
                            isfinite (c -> p.prismatic.motor_max_force) && (c -> p.prismatic.motor_max_force > 0.0f);
            }
            if (can_drive) {
                rigidbody_wake (body_a);
                rigidbody_wake (body_b);
            }
        } else {
            if ((!islands_body_awake (world, body_a)) && (!islands_body_awake (world, body_b))) { continue; }
        }
        if (c -> type == constraint_revolute) {
            if (motors_pass) { revolute_apply_motor (&c -> p.revolute, body_a, body_b, dt, mpe_world_step_cfg (world)); } else { revolute_solve (&c -> p.revolute, body_a, body_b, dt, mpe_world_step_cfg (world)); }
        } else if (c -> type == constraint_fixed) {
            if (!motors_pass) { fixed_solve (&c -> p.fixed, body_a, body_b, dt, mpe_world_step_cfg (world)); }
        } else if (c -> type == constraint_distance) {
            if (!motors_pass) { distance_solve (&c -> p.distance, body_a, body_b, dt, mpe_world_step_cfg (world)); }
        } else if (c -> type == constraint_prismatic) {
            if (motors_pass) { prismatic_apply_motor (&c -> p.prismatic, body_a, body_b, dt, mpe_world_step_cfg (world)); } else { prismatic_solve (&c -> p.prismatic, body_a, body_b, dt, mpe_world_step_cfg (world)); }
        } else if (c -> type == constraint_rope) {
            if (!motors_pass) { rope_solve (&c -> p.rope, body_a, body_b, dt, mpe_world_step_cfg (world)); }
        }
    }
}
void constraint_solve_all (struct physics_world *world, float dt) {
    if (!(dt > 0.0f)) { return; }
    constraint_dispatch (world, dt, false);
}
void constraint_pre_step_all (struct physics_world *world, float dt) {
    if ((!world) || (!world -> bodies) || (world -> body_count <= 0) || (!(dt > 0.0f))) { return; }
    /* id cache rebuilds lazily on revision move inside the lookup. */
    if (world -> revolute_constraint_count <= 0) { return; }
    for (int i = 0; i < mpe_max_joints; i++) {
        if (!world -> revolute_constraints [i].is_active) { continue; }
        constraint *c = &world -> revolute_constraints [i];
        rigidbody *ba = find_body_by_id_cached (world, c -> body_id_a);
        rigidbody *bb = find_body_by_id_cached (world, c -> body_id_b);
        if ((!ba) || (!bb)) { continue; }
        if ((!islands_body_awake (world, ba)) && (!islands_body_awake (world, bb))) {
            /* A sleeping island has no rows to warm: stale seeds must not be
             * promoted on a later wake. */
            if (c -> type == constraint_revolute) { constraint_revolute_clear_warm (&c -> p.revolute); }
            continue;
        }
        if (c -> type == constraint_revolute) { revolute_pre_step (&c -> p.revolute, ba, bb, dt, mpe_world_step_cfg (world)); } else if (c -> type == constraint_prismatic) { prismatic_pre_step (&c -> p.prismatic, ba, bb, dt, mpe_world_step_cfg (world)); }
    }
}
int constraint_get_active_ids (const struct physics_world *world, uint32_t *ids_a, uint32_t *ids_b, int capacity) {
    if ((!world) || (!ids_a) || (!ids_b) || (capacity <= 0)) { return 0; }
    int count = 0;
    for (int i = 0; (i < mpe_max_joints) && (count < capacity); i++) {
        if (!world -> revolute_constraints [i].is_active) { continue; }
        ids_a [count] = world -> revolute_constraints [i].body_id_a;
        ids_b [count] = world -> revolute_constraints [i].body_id_b;
        count++;
    } return count;
}
void constraint_correct_axis_drift_all (struct physics_world *world, float dt) {
    if ((!world) || (!world -> bodies) || (world -> body_count <= 0) || (!(dt > 0.0f)) ||
        (world -> revolute_constraint_count <= 0)) {
        return;
    }
    for (int i = 0; i < mpe_max_joints; i++) {
        if (!world -> revolute_constraints [i].is_active) { continue; }
        constraint *c = &world -> revolute_constraints [i];
        rigidbody *body_a = find_body_by_id_cached (world, c -> body_id_a);
        rigidbody *body_b = find_body_by_id_cached (world, c -> body_id_b);
        if ((!body_a) || (!body_b)) { continue; }
        if ((!islands_body_awake (world, body_a)) && (!islands_body_awake (world, body_b))) { continue; }
        if (c -> type == constraint_revolute) { revolute_correct_axis_drift (&c -> p.revolute, body_a, body_b, dt, mpe_world_step_cfg (world)); } else if (c -> type == constraint_fixed) {
            /* TRUTH: weld angular drift corrected once per tick (see header). */
            fixed_correct_angular_drift (&c -> p.fixed, body_a, body_b, dt, mpe_world_step_cfg (world));
        }
    }
}
void constraint_apply_motors (struct physics_world *world, float dt) {
    if (!world || !(dt > 0.0f) || !isfinite (dt)) { return; }
    /* Reset once per tick, before the feedforward pass. Every subsequent
     * revolute_solve() in this tick draws from the same cumulative budget;
     * resetting later would turn solver iterations into fresh motors. */
    for (int i = 0; i < mpe_max_joints; i++) {
        constraint *c = &world -> revolute_constraints [i];
        if (!c -> is_active || (c -> type != constraint_revolute)) { continue; }
        c -> p.revolute.motor_torque_banked = 0.0f;
        c -> p.revolute.motor_impulse_budget_used = 0.0f;
    }
    constraint_dispatch (world, dt, true);
}
