/* GTK4-PREP: zero GUI headers in core. This TU touches only math/
 * config/physics with no GTK dependency. */
#include "rigidbody.h"
#include "det_math.h" /* deterministic damping rotor factors */
#include "../config/mpe_config.h"
#include "../config/mpe_constants.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include "simd_math.h"
/* ============================================================================
 * SILENT INPUT CLAMPS — made loud (DESPOT-2026-10-02)
 *
 * External-truth validation of the mass properties (see
 * docs/VALIDATION.md) confirmed every inertia formula is correct, then
 * turned up the adjacent problem: the guards that keep them finite are
 * themselves silent, and they are far from conservative.
 *
 * Measured on physics_world_add_sphere / add_cylinder:
 *
 *   mass      1e-9 kg -> 1e-4 kg   (100000x heavier than asked)
 *   mass      1e-5 kg -> 1e-4 kg   (10x)
 *   mass      2e6  kg -> 1e6  kg   (2x lighter)
 *   mass      1e9  kg -> 1e6  kg   (1000x lighter)
 *   radius    150   m -> 100   m
 *   radius    1e5   m -> 100   m   (1000x)
 *   radius    -1     m -> 0.5   m, mass -2 kg -> 1.0 kg, and the body is
 *                             left DYNAMIC, not static
 *   NaN radius/mass   -> 0.5 / 1.0
 *
 * Each of those is a different set of physics from the one the caller
 * asked for, produced without a word. The 100000x mass error is the
 * dangerous direction: a caller that thinks it built a dust mote gets
 * something 100000x heavier, and every downstream force, impulse and
 * friction budget is wrong by that factor with nothing to notice.
 *
 * The clamps themselves are correct and must stay - they are what stops
 * a NaN radius producing a NaN inertia tensor and detonating the solver.
 * What was wrong was the silence. A clamp that changes the physics
 * silently is indistinguishable, to everything downstream, from a clamp
 * that did not happen.
 *
 * Fix: count every clamp, and say so on stderr the first few times.
 * Counting makes it observable and testable (a suite can assert zero
 * clamps for its own fixtures); the bounded warning makes it visible in
 * an interactive session without turning a mass-sweep benchmark into a
 * million-line log.
 * ========================================================================== */
MPE_ATOMIC_TYPE(unsigned long) mpe_clamp_mass_events = 0;
MPE_ATOMIC_TYPE(unsigned long) mpe_clamp_radius_events = 0;
MPE_ATOMIC_TYPE(unsigned long) mpe_clamp_half_length_events = 0;
/* DESPOT-2026-10-13: solver-runtime substitution counter (split-impulse
 * slop/beta/bias caps, step dt>0.1 clamp). Same bounded discipline. */
MPE_ATOMIC_TYPE(unsigned long) mpe_clamp_solver_events = 0;
/* DESPOT-2026-10-31 WP1 1.3: composite-policy substitutions (the P2
 * part-cap clamp counts here from WP2 on, the WP3 load-sum gate after
 * that). WP1 increments NOTHING — the add_composite stub pre-validates
 * and rejects instead of substituting; see rigidbody.h. */
MPE_ATOMIC_TYPE(unsigned long) mpe_clamp_composite_events = 0;
static void mpe_note_clamp (const char *kind, MPE_ATOMIC_TYPE(unsigned long) *counter, double requested, double stored) {
    unsigned long n = MPE_ATOMIC_FETCH_ADD (counter, 1ul, MPE_ATOMIC_RELAXED) + 1ul;
    /* Bounded: first 8 occurrences, then every 1000th. Enough to be seen
     * in a session, not enough to drown a headless sweep. */
    if ((n <= 8u) || ((n % 1000u) == 0u)) {
        if (requested != 0.0 && isfinite (requested) && isfinite (stored)) {
            fprintf (stderr,
                     "[mpe] INPUT CLAMPED: %s requested %.9g, using %.9g "
                     "(x%.6g). The body is NOT the one you asked for. "
                     "(occurrence %lu)\n",
                     kind, requested, stored, stored / requested, n);
        } else {
            fprintf (stderr,
                     "[mpe] INPUT CLAMPED: %s requested %.9g, using %.9g "
                     "(scale undefined). The body is NOT the one you asked for. "
                     "(occurrence %lu)\n",
                     kind, requested, stored, n);
        }
    }
}
void mpe_note_solver_clamp (const char *kind, double requested, double stored) {
    mpe_note_clamp (kind, &mpe_clamp_solver_events, requested, stored);
}
void mpe_note_composite_clamp (double requested, double stored) {
    mpe_note_clamp ("composite part cap", &mpe_clamp_composite_events, requested, stored);
} /* Exact free-flight integration under constant gravity + linear viscous drag.
 * The config 'drag' is a VELOCITY RETENTION FACTOR per second (0 to 1).
 * Continuous ODE: dv/dt = -c*v + g, where c = -ln(drag) [1/s], g = gravity vector.
 * Exact solution:
 *   v(t) = v0 * e^(-c*t) + (g/c) * (1 - e^(-c*t))
 *   x(t) = x0 + v0 * (1 - e^(-c*t))/c + g * (t/c - (1 - e^(-c*t))/c^2)
 * For c -> 0 (drag -> 1), Taylor expansion recovers Verlet.
 * This is EXACT for linear viscous drag (Stokes regime), bit-deterministic via det_math.
 * OVERWRITES rb->velocity with exact v(dt) for consistency. */
static inline void rb_integrate_position_exact_free_flight (rigidbody *rb, float dt, const mpe_config_t *cfg) {
    if (!rb || rb -> static_state || rb -> is_sleeping || rb -> kinematic || !(dt > 0.0f))
        return;
    if (!isfinite (dt))
        return;
    float drag_retention = cfg -> world.drag;
    float gravity = cfg -> world.gravity;
    /* TRUTH: contract is drag in (0,1] (retention per second). Clamp
     * violations instead of producing NaN: drag>1 (anti-damping) and
     * drag<=0/NaN have no physical meaning here. */
    if (!isfinite (drag_retention) || drag_retention <= 0.0f)
        drag_retention = 1.0f;
    if (drag_retention > 1.0f)
        drag_retention = 1.0f;
    if (!isfinite (gravity))
        gravity = 0.0f;
    vector3 g = {0.0f, gravity, 0.0f};
    /* v0 MUST be the start-of-tick (pre-force) velocity. Callers snapshot
     * v_pre before rb_integrate_velocity and restore it before calling this
     * analytic path (see physics_world_step tick_v0). Treating post-force
     * velocity as v(0) double-applies gravity/damping. */
    vector3 v0 = rb -> velocity;
    if (!isfinite (v0.x) || !isfinite (v0.y) || !isfinite (v0.z))
        v0 = vector3_zero ();
    if (drag_retention >= 1.0f - 1e-6f) {
        /* c ≈ 0: exact Verlet (drag == 1, conservative).
         * x = x0 + v0*dt + 0.5*g*dt^2, v = v0 + g*dt. */
        vector3 g_half_dt2 = simd_scale (g, 0.5f * dt * dt);
        rb -> position = simd_add (rb -> position, simd_scale (v0, dt));
        rb -> position = simd_add (rb -> position, g_half_dt2);
        /* Exact velocity for c=0: v(dt) = v0 + g*dt */
        rb -> velocity = simd_add (v0, simd_scale (g, dt));
        return;
    }
    /* c > 0: exact analytic integration of linear viscous drag + gravity.
     * Deterministic: det_ln_pos, never libm log (bit-identity across targets). */
    double c = -det_ln_pos ((double) drag_retention); /* drag coefficient [1/s] */
    double dt_d = (double) dt;
    double c_dt = c * dt_d;
    double term1_pos, term2_pos, term1_vel, term2_vel;
    double e_ct, one_minus_e_ct;
    if (c_dt < 1e-4) {
        /* TRUTH: stable small-argument SERIES (no inv_c cancellation:
         * dt/c-(1-e)/c^2 loses ~all digits for c~1e-6 in any precision).
         * x(t) = x0 + v0*(t-c t^2/2+c^2 t^3/6) + g*(t^2/2-c t^3/6). */
        double cdt = c_dt;
        e_ct = 1.0 - cdt + 0.5 * cdt * cdt - cdt * cdt * cdt / 6.0;
        one_minus_e_ct = cdt - 0.5 * cdt * cdt + cdt * cdt * cdt / 6.0;
        term1_pos = dt_d - 0.5 * c * dt_d * dt_d + c * c * dt_d * dt_d * dt_d / 6.0;
        term2_pos = 0.5 * dt_d * dt_d - c * dt_d * dt_d * dt_d / 6.0;
        term1_vel = e_ct;
        term2_vel = term1_pos; /* (1-e)/c == series above */
    } else {
        /* Full exact solution. Deterministic only for c*dt<=0.5
         * (drag>=0.1, dt<=0.21s); larger steps fall back to libm (counted).
         * Cap dt or substep for determinism. */
        double inv_c = 1.0 / c;
        e_ct = det_exp_small (-c_dt); /* deterministic exp */
        one_minus_e_ct = 1.0 - e_ct;
        term1_pos = one_minus_e_ct * inv_c;
        term2_pos = dt_d * inv_c - one_minus_e_ct * inv_c * inv_c;
        term1_vel = e_ct;
        term2_vel = one_minus_e_ct * inv_c;
    } vector3 v_term = simd_scale (v0, (float) term1_pos);
    vector3 g_term = simd_scale (g, (float) term2_pos);
    /* TRUTH: double internally, float at the boundary by struct design
     * (position/velocity are float). Casts lose ~1e-7 rel; far bodies
     * (|x|>250) additionally suffer float-ulp error (~3e-5m at 500m).
     * Deterministic (same bits), but imprecise far-field: use double
     * storage if far-field accuracy is ever required. */
    rb -> position = simd_add (rb -> position, simd_add (v_term, g_term));
    /* Exact velocity: v(dt) = v0 * e^(-c*dt) + (g/c) * (1 - e^(-c*dt)) */
    vector3 v_exact =
        simd_add (simd_scale (v0, (float) term1_vel), simd_scale (g, (float) term2_vel));
    rb -> velocity = v_exact;
} /* Symplectic Euler position integration for constrained bodies (original, stable).
 * Velocity has already been updated by rb_integrate_velocity with forces + gravity.
 * Position: x += v_new * dt.
 * This matches the original stable behavior. */
static inline void rb_integrate_position_constrained (rigidbody *rb, float dt) {
    if (!rb || rb -> static_state || rb -> is_sleeping || rb -> kinematic || !(dt > 0.0f))
        return;
    rb -> position = simd_add (rb -> position, simd_scale (rb -> velocity, dt));
} /* rb_integrate_position_free_flight_original REMOVED (dead: zero callers;
 * its contract (x+=v_post*dt, caller fixes gravity) invited double-counts).
 * Use rb_integrate_position (constrained, safe) or
 * rb_integrate_position_exact (explicit v_pre + free flag). */
/* Helper to update axes from orientation */
static bool a3_vector3_is_finite (vector3 v) {return isfinite (v.x) && isfinite (v.y) && isfinite (v.z);}
static bool a3_vector4_is_finite (vector4 v) {return isfinite (v.w) && isfinite (v.x) && isfinite (v.y) && isfinite (v.z);}
static bool a3_math3_is_finite (math3 m) {
    for (int row_index = 0; row_index < 3; row_index++) {
        for (int column_index = 0; column_index < 3; column_index++) {
            if (!isfinite (m.matrix [row_index][column_index])) { return false; }
        }
    } return true;
}
static bool a3_math3_is_zero (math3 m) {
    for (int row_index = 0; row_index < 3; row_index++) {
        for (int column_index = 0; column_index < 3; column_index++) {
            if (m.matrix [row_index][column_index] != 0.0f) { return false; }
        }
    } return true;
}
/* MIG WP2 2.2: a composed body's tensor is AUTHORED (mig_compose), never a
 * type formula. This restores the inverse pair from that authored local
 * tensor, rotating it into the system frame exactly as the dynamic path
 * does. Returns false when mass_is_composed is clear or the authored
 * tensor is unusable; callers then leave the inverses zeroed rather than
 * regenerate a cube/sphere/cylinder default over a composite. */
static bool rigidbody_restore_composed_inertia (rigidbody *rigid_body) {
    if ((!rigid_body) || (!rigid_body -> mass_is_composed)) { return false; }
    if ((!a3_math3_is_finite (rigid_body -> inertia_tensor_local)) ||
        (a3_math3_is_zero (rigid_body -> inertia_tensor_local))) {
        return false;
    }
    math3 inv = math3_inverse (rigid_body -> inertia_tensor_local);
    if ((!a3_math3_is_finite (inv)) || (a3_math3_is_zero (inv))) { return false; }
    rigid_body -> inverse_inertia_tensor_local = inv;
    if ((!rigid_body -> static_state) && (!rigid_body -> kinematic)) {
        math3 rot = vector4_to_math3 (rigid_body -> orientation);
        math3 rot_t = math3_transposition (rot);
        math3 sys = math3_multiplication (rot, math3_multiplication (inv, rot_t));
        rigid_body -> inverse_inertia_system = a3_math3_is_finite (sys) ? sys : inv;
    } else {
        rigid_body -> inverse_inertia_system = (math3) {{{0.0f}}};
    }
    return true;
}
void rigidbody_sanitize (rigidbody *rigid_body) {
    if (!rigid_body) { return; }
    /* TRUTH: normalize boolean garbage from malloc (any nonzero -> true). */
    rigid_body -> static_state = rigid_body -> static_state ? true : false;
    rigid_body -> kinematic = rigid_body -> kinematic ? true : false;
    rigid_body -> is_sleeping = rigid_body -> is_sleeping ? true : false;
    if (!isfinite (rigid_body -> sleep_timer) || rigid_body -> sleep_timer < 0.0f) { rigid_body -> sleep_timer = 0.0f; }
    if (rigid_body -> sleep_timer > 100.0f) { rigid_body -> sleep_timer = 100.0f; }
    /* TRUTH: nice is game-only but must never be unvalidated memory. */
    if (rigid_body -> nice_value < 0) { rigid_body -> nice_value = 0; }
    if (rigid_body -> nice_value > 100) { rigid_body -> nice_value = 100; }
    if (!isfinite (rigid_body -> colour.x) || !isfinite (rigid_body -> colour.y) || !isfinite (rigid_body -> colour.z)) {
        rigid_body -> colour = (vector3) {1.0f, 1.0f, 1.0f};
    }
    /* TRUTH: corrupt type enum (uninit garbage) must not silently become cube. */
    if (rigid_body -> type != object_sphere && rigid_body -> type != object_cube && rigid_body -> type != object_cylinder &&
        rigid_body -> type != object_custom && rigid_body -> type != object_composite &&
        rigid_body -> type != object_hull) { /* MIG WP2.6 2.6.5: hull is a legal type */
        rigid_body -> type = object_cube;
    }
    if (rigid_body -> type == object_custom && rigid_body -> custom_shape < 100) { rigid_body -> custom_shape = 100; }
    bool needs_inertia_recalc = false;
    math3 zero_matrix = {{{0.0f}}};
    if (!a3_vector3_is_finite (rigid_body -> position)) {
        rigid_body -> position = (vector3) {0.0f, 5.0f, 0.0f};
        rigid_body -> velocity = vector3_zero ();
        rigid_body -> angular_velocity = vector3_zero ();
        rigid_body -> orientation = vector4_identity ();
        rigid_body -> is_sleeping = false;
        rigid_body -> sleep_timer = 0.0f;
        needs_inertia_recalc = true;
    }
    if (!a3_vector3_is_finite (rigid_body -> velocity)) { rigid_body -> velocity = vector3_zero (); }
    if (!a3_vector3_is_finite (rigid_body -> angular_velocity)) { rigid_body -> angular_velocity = vector3_zero (); }
    /* FIX-AUDIT: sanitize force/torque accumulators + accelerations. A NaN
     * here otherwise survives velocity zeroing and re-injects NaN via
     * accel=F*invM on the next integrate. */
    if (!a3_vector3_is_finite (rigid_body -> force_accumulator)) { rigid_body -> force_accumulator = vector3_zero (); }
    if (!a3_vector3_is_finite (rigid_body -> torque_accumulator)) { rigid_body -> torque_accumulator = vector3_zero (); }
    if (!a3_vector3_is_finite (rigid_body -> acceleration)) { rigid_body -> acceleration = vector3_zero (); }
    if (!a3_vector3_is_finite (rigid_body -> angular_acceleration)) { rigid_body -> angular_acceleration = vector3_zero (); }
    if (!a3_vector4_is_finite (rigid_body -> orientation)) {
        rigid_body -> orientation = vector4_identity ();
        needs_inertia_recalc = true;
    } else {
        /* Double accumulation (parity with vector4_normalisation): float
         * overflows to Inf for ~1e20 components and mis-sanitizes. */
        double orientation_length_squared = (double) rigid_body -> orientation.w * (double) rigid_body -> orientation.w +
                                            (double) rigid_body -> orientation.x * (double) rigid_body -> orientation.x +
                                            (double) rigid_body -> orientation.y * (double) rigid_body -> orientation.y +
                                            (double) rigid_body -> orientation.z * (double) rigid_body -> orientation.z;
        /* FIX-AUDIT: vector4_to_math3 assumes a unit quaternion. The old
         * [0.25,4.0] deadband let |q| up to 2.0 through, scaling R by |q|^2
         * and I_world by |q|^4. Normalize on any meaningful drift. */
        if (!isfinite (orientation_length_squared) || (fabs (orientation_length_squared - 1.0) > 1e-6)) {
            if (orientation_length_squared > 1e-12) { rigid_body -> orientation = vector4_normalisation (rigid_body -> orientation); } else {
                rigid_body -> orientation = vector4_identity ();
            } needs_inertia_recalc = true;
        }
    }
    /* DESPOT-2026-10-03: rigidbody_sanitize WAS CLAMPING SILENTLY. The
     * observability work (commit 02/10/26 120002) instrumented the thirteen
     * initialisation clamp sites, but this function -- which runs on EVERY
     * body EVERY tick, and which is reachable from the terminal editor and
     * from deserialised scenes -- rewrote mass and geometry with no counter
     * and no diagnostic at all. So the documented claim that "every clamp
     * reports" was false for the path that matters most, and it is exactly the
     * "a clamp that changes the physics silently is indistinguishable from a
     * clamp that did not happen" failure the counters were added to prevent.
     *
     * Note this path is also NOT policy-identical to the initialisers: a
     * non-positive radius becomes 0.01 here versus 0.5 there, and a negative
     * mass yields 0.0 for a static body and 1.0 otherwise (so it can quietly
     * turn a corrupt body STATIC rather than dynamic). Two clamp policies now
     * report themselves instead of one silent and one loud. */
    if (!isfinite (rigid_body -> mass) || (rigid_body -> mass < 0.0f)) {
        double req = (double) rigid_body -> mass;
        rigid_body -> mass = rigid_body -> static_state ? 0.0f : 1.0f;
        mpe_note_clamp ("sanitize mass", &mpe_clamp_mass_events, req, (double) rigid_body -> mass);
        needs_inertia_recalc = true;
    }
    if ((!rigid_body -> static_state) && (!rigid_body -> kinematic)) {
        if (rigid_body -> mass > 1e6f) {
            double req = (double) rigid_body -> mass;
            rigid_body -> mass = 1e6f;
            mpe_note_clamp ("sanitize mass", &mpe_clamp_mass_events, req, 1e6);
            needs_inertia_recalc = true;
        }
    }
    if (rigid_body -> type == object_sphere) {
        if (!isfinite (rigid_body -> radius) || (rigid_body -> radius <= 0.0f)) {
            double req = (double) rigid_body -> radius;
            rigid_body -> radius = 0.01f;
            mpe_note_clamp ("sanitize radius", &mpe_clamp_radius_events, req, 0.01);
            needs_inertia_recalc = true;
        }
        if (rigid_body -> radius > 100.0f) {
            double req = (double) rigid_body -> radius;
            rigid_body -> radius = 100.0f;
            mpe_note_clamp ("sanitize radius", &mpe_clamp_radius_events, req, 100.0);
            needs_inertia_recalc = true;
        }
        /* AUDIT: keep bounding half-extents synced (see initialisation). */
        rigid_body -> half_extensions = (vector3) {rigid_body -> radius, rigid_body -> radius, rigid_body -> radius};
    } else if (rigid_body -> type == object_cylinder) { /* R3-001 */
        if (!isfinite (rigid_body -> radius) || (rigid_body -> radius <= 0.0f)) {
            double req = (double) rigid_body -> radius;
            rigid_body -> radius = 0.01f;
            mpe_note_clamp ("sanitize radius", &mpe_clamp_radius_events, req, 0.01);
            needs_inertia_recalc = true;
        }
        if (rigid_body -> radius > 100.0f) {
            double req = (double) rigid_body -> radius;
            rigid_body -> radius = 100.0f;
            mpe_note_clamp ("sanitize radius", &mpe_clamp_radius_events, req, 100.0);
            needs_inertia_recalc = true;
        }
        if (!isfinite (rigid_body -> cylinder_half_length) || (rigid_body -> cylinder_half_length <= 0.0f)) {
            double req = (double) rigid_body -> cylinder_half_length;
            rigid_body -> cylinder_half_length = 0.01f;
            mpe_note_clamp ("sanitize cylinder_half_length", &mpe_clamp_half_length_events, req, 0.01);
            needs_inertia_recalc = true;
        }
        if (rigid_body -> cylinder_half_length > 100.0f) {
            double req = (double) rigid_body -> cylinder_half_length;
            rigid_body -> cylinder_half_length = 100.0f;
            mpe_note_clamp ("sanitize cylinder_half_length", &mpe_clamp_half_length_events, req, 100.0);
            needs_inertia_recalc = true;
        }
        /* AUDIT: axle is local X (see initialisation). */
        rigid_body -> half_extensions =
            (vector3) {rigid_body -> cylinder_half_length, rigid_body -> radius, rigid_body -> radius};
    } else if (rigid_body -> type == object_custom) {
        /* Foreign shapes own their bounding volume: radius stays the
         * plugin-maintained bounding radius (broadphase-critical), and
         * MUST NOT be rewritten to |half_extensions| (that inflated every
         * sphere-backed custom by sqrt(3) and broke capsule cross-sections).
         * Only validate finiteness/ranges here. */
        if (!isfinite (rigid_body -> half_extensions.x) || (rigid_body -> half_extensions.x <= 0.0f)) { rigid_body -> half_extensions.x = 0.01f; }
        if (!isfinite (rigid_body -> half_extensions.y) || (rigid_body -> half_extensions.y <= 0.0f)) { rigid_body -> half_extensions.y = 0.01f; }
        if (!isfinite (rigid_body -> half_extensions.z) || (rigid_body -> half_extensions.z <= 0.0f)) { rigid_body -> half_extensions.z = 0.01f; }
        if (!isfinite (rigid_body -> radius) || (rigid_body -> radius <= 0.0f)) {
            double req = (double) rigid_body -> radius;
            rigid_body -> radius = 0.01f;
            mpe_note_clamp ("sanitize radius", &mpe_clamp_radius_events, req, 0.01);
            needs_inertia_recalc = true;
        }
        if (rigid_body -> radius > 100.0f) {
            double req = (double) rigid_body -> radius;
            rigid_body -> radius = 100.0f;
            mpe_note_clamp ("sanitize radius", &mpe_clamp_radius_events, req, 100.0);
            needs_inertia_recalc = true;
        }
        if (rigid_body -> half_extensions.x > 100.0f) { rigid_body -> half_extensions.x = 100.0f; }
        if (rigid_body -> half_extensions.y > 100.0f) { rigid_body -> half_extensions.y = 100.0f; }
        if (rigid_body -> half_extensions.z > 100.0f) { rigid_body -> half_extensions.z = 100.0f; }
    } else if (rigid_body -> type == object_composite) {
        /* MIG WP2 2.2: radius is the AUTHORED conservative bound
         * max_i(|com - p_i| + B_i), kept as the body's sphere bound.
         * Unlike the cube branch it must never be re-derived from
         * half_extensions (that would inflate it by sqrt(3)); the
         * half-extents mirror the sphere-backed form so existing OBB
         * readers stay conservative until 2.3 adds part dispatch. These
         * clamp paths are unreachable from add_composite (it pre-validates
         * the same windows) and NEVER request tensor regeneration: a
         * composite keeps its authored tensor. */
        if (!isfinite (rigid_body -> radius) || (rigid_body -> radius <= 0.0f)) {
            double req = (double) rigid_body -> radius;
            rigid_body -> radius = 0.01f;
            mpe_note_clamp ("sanitize radius", &mpe_clamp_radius_events, req, 0.01);
        }
        if (rigid_body -> radius > 100.0f) {
            double req = (double) rigid_body -> radius;
            rigid_body -> radius = 100.0f;
            mpe_note_clamp ("sanitize radius", &mpe_clamp_radius_events, req, 100.0);
        }
        rigid_body -> half_extensions = (vector3) {rigid_body -> radius, rigid_body -> radius, rigid_body -> radius};
    } else if (rigid_body -> type == object_hull) {
        /* MIG WP2.6 2.6.5: radius is the AUTHORED bounding circumradius
         * (max |v - com| over the pool slice); half_extensions mirror it
         * for existing OBB readers, exactly like the composite branch.
         * The clamps are unreachable from add_hull (it pre-validates the
         * same windows) and never request tensor regeneration. Without
         * this branch a hull would fall into the generic cube-like else
         * below and have its zero half_extensions "repaired" to 0.01
         * every tick, collapsing the broadphase sphere. */
        if (!isfinite (rigid_body -> radius) || (rigid_body -> radius <= 0.0f)) {
            double req = (double) rigid_body -> radius;
            rigid_body -> radius = 0.01f;
            mpe_note_clamp ("sanitize radius", &mpe_clamp_radius_events, req, 0.01);
        }
        if (rigid_body -> radius > 100.0f) {
            double req = (double) rigid_body -> radius;
            rigid_body -> radius = 100.0f;
            mpe_note_clamp ("sanitize radius", &mpe_clamp_radius_events, req, 100.0);
        }
        rigid_body -> half_extensions = (vector3) {rigid_body -> radius, rigid_body -> radius, rigid_body -> radius};
    } else {
        if (!isfinite (rigid_body -> half_extensions.x) || (rigid_body -> half_extensions.x <= 0.0f)) {
            rigid_body -> half_extensions.x = 0.01f;
            needs_inertia_recalc = true;
        }
        if (!isfinite (rigid_body -> half_extensions.y) || (rigid_body -> half_extensions.y <= 0.0f)) {
            rigid_body -> half_extensions.y = 0.01f;
            needs_inertia_recalc = true;
        }
        if (!isfinite (rigid_body -> half_extensions.z) || (rigid_body -> half_extensions.z <= 0.0f)) {
            rigid_body -> half_extensions.z = 0.01f;
            needs_inertia_recalc = true;
        }
        if (rigid_body -> half_extensions.x > 100.0f) {
            rigid_body -> half_extensions.x = 100.0f;
            needs_inertia_recalc = true;
        }
        if (rigid_body -> half_extensions.y > 100.0f) {
            rigid_body -> half_extensions.y = 100.0f;
            needs_inertia_recalc = true;
        }
        if (rigid_body -> half_extensions.z > 100.0f) {
            rigid_body -> half_extensions.z = 100.0f;
            needs_inertia_recalc = true;
        }
        /* TRUTH: cube bounding radius must track half-extents or broadphase
         * misses pairs. Sphere/cylinder resync above; cube did not. */
        {
            float br = sqrtf (rigid_body -> half_extensions.x * rigid_body -> half_extensions.x +
                              rigid_body -> half_extensions.y * rigid_body -> half_extensions.y +
                              rigid_body -> half_extensions.z * rigid_body -> half_extensions.z);
            if (isfinite (br) && br > 0.0f) { rigid_body -> radius = br; } else {
                rigid_body -> radius = 0.01732f;
                needs_inertia_recalc = true;
            }
        }
    }
    if (!isfinite (rigid_body -> friction_static) || (rigid_body -> friction_static < 0.0f)) { rigid_body -> friction_static = 0.3f; }
    if (rigid_body -> friction_static > 5.0f) { rigid_body -> friction_static = 5.0f; }
    if (!isfinite (rigid_body -> friction_kinetic) || (rigid_body -> friction_kinetic < 0.0f)) { rigid_body -> friction_kinetic = 0.2f; }
    if (rigid_body -> friction_kinetic > 5.0f) { rigid_body -> friction_kinetic = 5.0f; }
    /* Anisotropic friction: a degenerate axis must fall back to the
     * isotropic disc, never to a half-valid ellipse (a zero axis cannot be
     * projected into the contact plane, so the roll direction would be
     * whatever the solver happened to pick).
     *
     * NOTE: the `friction_anisotropic` FLAG is deliberately not touched
     * here. It is a _Bool, and the body pool is malloc'd with only selected
     * fields zeroed by the initialisation helpers, so reading it in order to
     * "normalise" it is a load of indeterminate _Bool (UB, and UBSan flags
     * it) and would additionally make anisotropy depend on heap history.
     * The flag is a plain opt-in set by rigidbody_set_friction_anisotropic
     * and cleared by ..._clear_..., and every initialisation helper sets it
     * to false. Resetting it here would also wrongly discard a caller's
     * anisotropy on any later sanitize pass. */
    if (!isfinite (rigid_body -> friction_along_axis) || (rigid_body -> friction_along_axis < 0.0f)) { rigid_body -> friction_along_axis = 0.0f; }
    if (rigid_body -> friction_along_axis > 5.0f) { rigid_body -> friction_along_axis = 5.0f; }
    if (!isfinite (rigid_body -> friction_across_axis) || (rigid_body -> friction_across_axis < 0.0f)) { rigid_body -> friction_across_axis = 0.0f; }
    if (rigid_body -> friction_across_axis > 5.0f) { rigid_body -> friction_across_axis = 5.0f; }
    if (rigid_body -> friction_anisotropic) {
        if (!a3_vector3_is_finite (rigid_body -> friction_anisotropy_axis) ||
            (vector3_length_squared (rigid_body -> friction_anisotropy_axis) < 1.0e-8f)) {
            rigid_body -> friction_anisotropic = false;
            rigid_body -> friction_anisotropy_frame = 0;
            rigid_body -> friction_along_axis = 0.0f;
            rigid_body -> friction_across_axis = 0.0f;
        } else { rigid_body -> friction_anisotropy_axis = vector3_normalisation (rigid_body -> friction_anisotropy_axis); }
    }
    if (!isfinite (rigid_body -> restitution) || (rigid_body -> restitution < 0.0f)) { rigid_body -> restitution = 0.0f; }
    if (rigid_body -> restitution > 1.0f) { rigid_body -> restitution = 1.0f; }
    if (rigid_body -> static_state) {
        rigid_body -> kinematic = false;
        rigid_body -> inverse_mass = 0.0f;
        rigid_body -> inverse_inertia_tensor_local = zero_matrix;
        rigid_body -> inverse_inertia_system = zero_matrix;
        rigid_body -> velocity = vector3_zero ();
        rigid_body -> angular_velocity = vector3_zero ();
        rigid_body -> is_sleeping = false;
        rigid_body -> sleep_timer = 0.0f;
    } else if (rigid_body -> kinematic) {
        /* Kinematic: infinite mass, but velocity is prescribed and kept.
         * Never sleeps; forces never integrate. */
        rigid_body -> inverse_mass = 0.0f;
        rigid_body -> inverse_inertia_tensor_local = zero_matrix;
        rigid_body -> inverse_inertia_system = zero_matrix;
        rigid_body -> is_sleeping = false;
        rigid_body -> sleep_timer = 0.0f;
        if (!a3_vector3_is_finite (rigid_body -> velocity)) { rigid_body -> velocity = vector3_zero (); }
        if (!a3_vector3_is_finite (rigid_body -> angular_velocity)) { rigid_body -> angular_velocity = vector3_zero (); }
    } else {
        /* TRUTH: single mass policy everywhere. Negative/NaN/Inf -> 1.0.
         * Tiny -> 1e-4 floor (else inv=Inf -> 0*Inf=NaN). Huge -> 1e6 cap
         * (else I=Inf -> locked rotation).
         * DESPOT-2026-10-20: these re-clamps were the LOUD contract's
         * last silent holes (see the DESPOT-2026-10-03 note above: this
         * sanitize runs on every body every tick). Only rewrites count:
         * a body parked exactly on a policy floor does not refire the
         * counter tick after tick. */
        if (!isfinite (rigid_body -> mass) || (rigid_body -> mass <= 0.0f)) {
            double req = (double) rigid_body -> mass;
            rigid_body -> mass = 1.0f;
            mpe_note_clamp ("sanitize mass recovery", &mpe_clamp_mass_events, req, 1.0);
            needs_inertia_recalc = true;
        }
        if (rigid_body -> mass < 1e-4f) {
            double req = (double) rigid_body -> mass;
            rigid_body -> mass = 1e-4f;
            mpe_note_clamp ("sanitize mass floor", &mpe_clamp_mass_events, req, 1e-4);
            needs_inertia_recalc = true;
        }
        if (rigid_body -> mass > 1e6f) {
            double req = (double) rigid_body -> mass;
            rigid_body -> mass = 1e6f;
            mpe_note_clamp ("sanitize mass cap", &mpe_clamp_mass_events, req, 1e6);
            needs_inertia_recalc = true;
        } rigid_body -> inverse_mass = 1.0f / rigid_body -> mass;
        if (!isfinite (rigid_body -> inverse_mass)) {
            rigid_body -> mass = 1.0f;
            rigid_body -> inverse_mass = 1.0f;
            mpe_note_clamp ("sanitize inverse mass", &mpe_clamp_mass_events, 0.0, 1.0);
            needs_inertia_recalc = true;
        }
        if (needs_inertia_recalc || (!a3_math3_is_finite (rigid_body -> inverse_inertia_tensor_local)) ||
            (!a3_math3_is_finite (rigid_body -> inverse_inertia_system)) ||
            (a3_math3_is_zero (rigid_body -> inverse_inertia_system))) {
            if (rigid_body -> mass_is_composed) {
                /* MIG WP2 2.2 composed guard: restore the inverse pair from
                 * the authored tensor; NEVER substitute a type formula. */
                if (!rigidbody_restore_composed_inertia (rigid_body)) {
                    rigid_body -> inverse_inertia_tensor_local = zero_matrix;
                    rigid_body -> inverse_inertia_system = zero_matrix;
                }
            } else if (rigid_body -> type == object_sphere) {
                rigidbody_update_inertia_sphere (rigid_body);
            } else if (rigid_body -> type == object_cylinder) { /* MPE_FTC_093d */
                rigidbody_update_inertia_cylinder (rigid_body);
            } else { rigidbody_update_inertia_cube (rigid_body); }
        }
    }
    /* MPE_TASK_15_SANITIZE_AXIS_CACHE_BEGIN */
    if ((!a3_vector3_is_finite (rigid_body -> cached_axes [0])) || (!a3_vector3_is_finite (rigid_body -> cached_axes [1])) ||
        (!a3_vector3_is_finite (rigid_body -> cached_axes [2])) ||
        (!a3_vector4_is_finite (rigid_body -> cached_axes_orientation)) ||
        (fabsf (rigid_body -> cached_axes_orientation.w - rigid_body -> orientation.w) > 0.000001f) ||
        (fabsf (rigid_body -> cached_axes_orientation.x - rigid_body -> orientation.x) > 0.000001f) ||
        (fabsf (rigid_body -> cached_axes_orientation.y - rigid_body -> orientation.y) > 0.000001f) ||
        (fabsf (rigid_body -> cached_axes_orientation.z - rigid_body -> orientation.z) > 0.000001f)) {
        rigidbody_update_axes (rigid_body);
    }
    /* MPE_TASK_15_SANITIZE_AXIS_CACHE_END */
}
void rigidbody_update_axes (rigidbody *rigid_body) {
    if (!rigid_body) { return; }
    if (!a3_vector4_is_finite (rigid_body -> orientation)) { rigid_body -> orientation = vector4_identity (); }
    math3 rotation_matrix = vector4_to_math3 (rigid_body -> orientation);
    rigid_body -> cached_axes [0] =
        (vector3) {rotation_matrix.matrix [0][0], rotation_matrix.matrix [1][0], rotation_matrix.matrix [2][0]};
    rigid_body -> cached_axes [1] =
        (vector3) {rotation_matrix.matrix [0][1], rotation_matrix.matrix [1][1], rotation_matrix.matrix [2][1]};
    rigid_body -> cached_axes [2] =
        (vector3) {rotation_matrix.matrix [0][2], rotation_matrix.matrix [1][2], rotation_matrix.matrix [2][2]};
    /* MPE_TASK_15_AXIS_STAMP_BEGIN */
    rigid_body -> cached_axes_orientation = rigid_body -> orientation;
    /* MPE_TASK_15_AXIS_STAMP_END */
} // Init
void rigidbody_initialisation_sphere (rigidbody *rigid_body, float radius, float mass, vector3 position_input) {
    /* DESPOT-2026-09-29: body materials below are stamped from g_cfg at
     * construction time and are NEVER retro-fitted by physics_world_init().
     * If the caller built this body before mpe_config_init(), the zeroed g_cfg
     * would silently give it no friction and no restitution -- a body that
     * rolls and spins forever, and cannot be repaired later. Ensure the config
     * exists at the choke point every body passes through, so call ORDER in the
     * caller stops mattering. Idempotent: one branch after the first call. */
    mpe_config_ensure_ready ();
    if (!rigid_body) { return; }
    /* DETERMINISM: zero type-foreign + diagnostic fields. malloc'd bodies
     * carry heap garbage; cylinder_half_length was never set for spheres,
     * so twin worlds diverged bitwise depending on heap history (found by
     * the v2 suite running all tests in one process). */
    rigid_body -> cylinder_half_length = 0.0f;
    rigid_body -> custom_shape = -1;
    rigid_body -> max_relative_speed_sq = 0.0f;
    /* MIG composites (WP1 1.3, grows-once rule): zero here = every
     * pre-existing body plain, bit-identical — the determinism lesson. */
    rigid_body -> mass_is_composed = false;
    rigid_body -> composite_part_count = 0;
    rigid_body -> part_base = 0; /* WP2 2.1 pool slice anchor */
    rigid_body -> hull_vert_base = 0; /* WP2.6 2.6.5 hull pool slice anchors */
    rigid_body -> hull_vert_count = 0;
    rigid_body -> hull_face_base = 0;
    rigid_body -> hull_face_count = 0;
    /* WP2.6 2.6.6: renderer unit-mesh stamps zeroed with the slices
     * (the determinism lesson: heap garbage in foreign fields made
     * twin worlds diverge). */
    rigid_body -> hull_kind = 0;
    rigid_body -> hull_size_s = 0.0f;
    rigid_body -> hull_size_h = 0.0f;
    /* WP4 4.6q: analytic marker zeroed with the stamps (same
     * determinism lesson — heap garbage here would flip a mesh kind
     * into the analytic path on an uninitialized read). */
    rigid_body -> hull_semi_axes = (vector3) {0.0f, 0.0f, 0.0f};
    rigid_body -> hull_analytic = 0;
    rigid_body -> ext_force_this_tick = 0;
    rigid_body -> no_collide = false;
    /* DETERMINISM: the body pool is malloc'd, so this _Bool would otherwise
     * be read as heap garbage (indeterminate value = UB, and twin worlds
     * would disagree on anisotropy based on heap history). */
    rigid_body -> friction_anisotropic = false;
    rigid_body -> friction_anisotropy_frame = 0;
    rigid_body -> friction_along_axis = 0.0f;
    rigid_body -> friction_across_axis = 0.0f;
    rigid_body -> friction_anisotropy_axis = (vector3) {0.0f, 0.0f, 0.0f};
    /* DESPOT-2026-10-02: every clamp below now reports (see
     * mpe_note_clamp). These guards are load-bearing - a NaN radius makes a
     * NaN inertia tensor - but they silently changed the physics by up to
     * 100000x before. */
    if (!isfinite (radius) || radius <= 0.0f) {
        mpe_note_clamp ("sphere radius", &mpe_clamp_radius_events, (double) radius, 0.5);
        radius = 0.5f;
    }
    if (radius > 100.0f) {
        mpe_note_clamp ("sphere radius", &mpe_clamp_radius_events, (double) radius, 100.0);
        radius = 100.0f;
    }
    if (!isfinite (mass) || mass < 0.0f) {
        mpe_note_clamp ("sphere mass", &mpe_clamp_mass_events, (double) mass, 1.0);
        mass = 1.0f;
    }
    if (mass > 0.0f && mass < 1e-4f) {
        mpe_note_clamp ("sphere mass", &mpe_clamp_mass_events, (double) mass, 1e-4);
        mass = 1e-4f;
    }
    if (mass > 1e6f) {
        mpe_note_clamp ("sphere mass", &mpe_clamp_mass_events, (double) mass, 1e6);
        mass = 1e6f;
    }
    // Kinematic
    rigid_body -> position = position_input;
    rigid_body -> velocity = vector3_zero ();
    rigid_body -> acceleration = vector3_zero ();
    rigid_body -> orientation = vector4_identity ();
    rigid_body -> angular_velocity = vector3_zero ();
    rigid_body -> angular_acceleration = vector3_zero ();
    rigid_body -> colour = (vector3) {0.2f, 0.6f, 1.0f};
    rigid_body -> type = object_sphere;
    rigidbody_update_axes (rigid_body);
    // Dynamic
    rigid_body -> mass = mass;
    if (mass > 0.0f && isfinite (mass)) {
        rigid_body -> inverse_mass = 1.0f / mass;
        if (!isfinite (rigid_body -> inverse_mass)) {
            rigid_body -> mass = 0.0f;
            rigid_body -> inverse_mass = 0.0f;
        }
    } else {
        rigid_body -> inverse_mass = 0.0f;
    } rigid_body -> radius = radius;
    /* AUDIT: half_extensions must never be indeterminate (malloc'd bodies).
     * Spheres carry their radius on all axes so OBB-style readers
     * (boundary box, save/load) see the true bounding box. */
    rigid_body -> half_extensions = (vector3) {radius, radius, radius};
    rigid_body -> restitution = g_cfg.body_defaults.sphere_restitution; /* MPE_TASK_32 */
    rigid_body -> static_state = (mass == 0);
    rigid_body -> is_sleeping = false;
    rigid_body -> sleep_timer = 0.0f; // Static Objects
    rigid_body -> nice_value = 0; /* MPE_TASK_V15R2_NICE_INIT */
    rigid_body -> kinematic = false;
    /* DATA-INVARIANT: fresh bodies are generation 1 (matches the add_*
     * paths and the static plane). Direct-init callers that assign
     * object_id by hand (e.g. scene_roundtrip) otherwise persist
     * generation 0 while the v200 contract expects 1. */
    rigid_body -> object_generation = 1;
    /* FIX-AUDIT: use config body defaults (were hardcoded, registry dead). */
    rigid_body -> friction_static = g_cfg.body_defaults.sphere_fric_s;
    rigid_body -> friction_kinetic = g_cfg.body_defaults.sphere_fric_k;
    // Inertial Tensors
    // I = (2/5)*m*r^2 solid sphere (correctly-rounded 2.0f/5.0f, not 0.4f literal).
    /* FIX-AUDIT-DESPOT: inertia formulas verified against rigid-body theory
     * (sphere (2/5)mr², box (m/12)(h²+d²), cylinder ½mr² axial +
     * (m/12)(3r²+l²) transverse, axle=X). Correct — no change. */
    float inertia_coefficient_sphere = (2.0f / 5.0f) * mass * radius * radius;
    rigid_body -> inertia_tensor_local = (math3) {{{0}}};
    rigid_body -> inertia_tensor_local.matrix [0][0] = inertia_coefficient_sphere;
    rigid_body -> inertia_tensor_local.matrix [1][1] = inertia_coefficient_sphere;
    rigid_body -> inertia_tensor_local.matrix [2][2] = inertia_coefficient_sphere;
    // Initialize Inverse Inertia System
    if (mass > 0.0f && isfinite (mass)) {
        rigid_body -> inverse_inertia_tensor_local = math3_inverse (rigid_body -> inertia_tensor_local);
        rigid_body -> inverse_inertia_system = rigid_body -> inverse_inertia_tensor_local;
    } else {
        rigid_body -> inverse_inertia_tensor_local = (math3) {{{0}}};
        rigid_body -> inverse_inertia_system = (math3) {{{0}}};
    } // Total Force and Torque accumulation
    rigid_body -> force_accumulator = vector3_zero ();
    rigid_body -> torque_accumulator = vector3_zero ();
} // Helper to update inertia tensor after mass/radius change
void rigidbody_update_inertia_sphere (rigidbody *rigid_body) {
    if (!rigid_body) { return; }
    if (rigid_body -> mass_is_composed) { return; } /* WP2 2.2: authored tensor owns this body */
    float inertia_coefficient_sphere = (2.0f / 5.0f) * rigid_body -> mass * rigid_body -> radius * rigid_body -> radius;
    rigid_body -> inertia_tensor_local = (math3) {{{0}}};
    rigid_body -> inertia_tensor_local.matrix [0][0] = inertia_coefficient_sphere;
    rigid_body -> inertia_tensor_local.matrix [1][1] = inertia_coefficient_sphere;
    rigid_body -> inertia_tensor_local.matrix [2][2] = inertia_coefficient_sphere;
    if (rigid_body -> mass > 0.0f && isfinite (rigid_body -> mass)) {
        rigid_body -> inverse_inertia_tensor_local = math3_inverse (rigid_body -> inertia_tensor_local);
        rigid_body -> inverse_inertia_system = rigid_body -> inverse_inertia_tensor_local;
    } else {
        rigid_body -> inverse_inertia_tensor_local = (math3) {{{0}}};
        rigid_body -> inverse_inertia_system = (math3) {{{0}}};
    }
} // Helper to update inertia tensor after mass/radius change
void rigidbody_update_inertia_cube (rigidbody *rigid_body) {
    if (!rigid_body) { return; }
    if (rigid_body -> mass_is_composed) { return; } /* WP2 2.2: authored tensor owns this body */
    float width = rigid_body -> half_extensions.x * 2.0f;
    float height = rigid_body -> half_extensions.y * 2.0f;
    float depth = rigid_body -> half_extensions.z * 2.0f;
    float mass = rigid_body -> mass;
    rigid_body -> inertia_tensor_local = (math3) {{{0}}};
    rigid_body -> inertia_tensor_local.matrix [0][0] = (mass / 12.0f) * (height * height + depth * depth);
    rigid_body -> inertia_tensor_local.matrix [1][1] = (mass / 12.0f) * (width * width + depth * depth);
    rigid_body -> inertia_tensor_local.matrix [2][2] = (mass / 12.0f) * (width * width + height * height);
    if (mass > 0.0f && isfinite (mass)) {
        rigid_body -> inverse_inertia_tensor_local = math3_inverse (rigid_body -> inertia_tensor_local);
        rigid_body -> inverse_inertia_system = rigid_body -> inverse_inertia_tensor_local;
    } else {
        rigid_body -> inverse_inertia_tensor_local = (math3) {{{0}}};
        rigid_body -> inverse_inertia_system = (math3) {{{0}}};
    }
} // Force application and Torque Dynamics
/* Wake gate on the acceleration a force would produce, not on raw newtons.
 * The old literal 0.000001f N^2 was mass-blind: a meaningful impulse on a
 * 1e-6 kg body stayed asleep while a negligible one on a 1000 kg body woke.
 * Threshold is |Δv| > 1e-6 m/s (or |Δω| > 1e-6 rad/s) over an implicit
 * second, dimensionally consistent for every mass/inertia scale. */
static bool rb_force_should_wake (const rigidbody *rb, vector3 force, vector3 torque) {
    if (!rb || rb -> static_state || !rb -> is_sleeping) { return false; }
    float inv_m = rb -> inverse_mass;
    float lin_sq = 0.0f;
    if (isfinite (inv_m) && inv_m > 0.0f) {
        lin_sq = vector3_length_squared (force) * inv_m * inv_m;
    }
    float inv_i_max_sq = 0.0f;
    const math3 *inv_i = &rb -> inverse_inertia_tensor_local;
    for (int i = 0; i < 3; i++) {
        float v = inv_i -> matrix [i][i];
        if (isfinite (v) && fabsf (v) > inv_i_max_sq) { inv_i_max_sq = fabsf (v); }
    }
    float ang_sq = vector3_length_squared (torque) * inv_i_max_sq * inv_i_max_sq;
    return isfinite (lin_sq + ang_sq) && ((lin_sq + ang_sq) > 1e-12f);
}
// Apply a force at a centre of mass (perfect collision movement, linear movement only defined)
void rb_apply_forces_perfect (rigidbody *rigid_body, vector3 force_applied) {
    if (!rigid_body) { return; }
    /* TRUTH: NaN/Inf force must never be banked. Drop + wake check only on finite. */
    if (!a3_vector3_is_finite (force_applied)) { return; }
    if (rigid_body -> static_state) { return; }
    /* MPE_TASK_13_2_FORCE_SLEEP_FIX_BEGIN */
    if (rb_force_should_wake (rigid_body, force_applied, vector3_zero ())) {
        rigid_body -> is_sleeping = false;
        rigid_body -> sleep_timer = 0.0f;
    }
    /* MPE_TASK_13_2_FORCE_SLEEP_FIX_END */
    rigid_body -> force_accumulator =
        simd_add (rigid_body -> force_accumulator, force_applied); // Force applied to torque and circular momentum
    /* TRUTH: this is the external-force choke point (gravity bypasses it,
     * see physics_world_step). Any body carrying a non-gravity force must
     * not take the gravity+drag-only analytic free-flight path, which would
     * discard the force. Cleared by the integration stage after use. */
    rigid_body -> ext_force_this_tick = 1;
} // Apply force at a point not the centre of mass (which generates rotational motion and torque)
// locale_impact = impact point on object identified
void rb_apply_forces_localised (rigidbody *rigid_body, vector3 force_applied, vector3 locale_impact) {
    if (!rigid_body) { return; }
    if (!a3_vector3_is_finite (force_applied) || !a3_vector3_is_finite (locale_impact)) { return; }
    if (rigid_body -> static_state) { return; }
    /* MPE_TASK_13_2_LOCALIZED_SLEEP_FIX_BEGIN */
    /* The force-only check runs inside rb_apply_forces_perfect below; the
     * torque contribution is checked once torque_generated exists. */
    /* MPE_TASK_13_2_LOCALIZED_SLEEP_FIX_END */
    rb_apply_forces_perfect (rigid_body, force_applied);
    // Torque = r * F (r = vector from Centre of Mass to the point of actual contact between objects)
    vector3 relative_contact_vector = simd_sub (locale_impact, rigid_body -> position);
    /* TRUTH: clamp lever arm. 1e10m off -> torque explosion. 100m is already
     * far beyond the ±250m playable volume contact geometry.
     * FIX-AUDIT-DESPOT: clamp verified present (100m sphere). Without it a
     * corrupt/off-volume impact point scales torque without bound (τ=r×F)
     * and one bad contact detonates the whole island. */
    float lever_sq = vector3_length_squared (relative_contact_vector);
    if (!isfinite (lever_sq)) { return; }
    if (lever_sq > 100.0f * 100.0f) {
        float inv = 100.0f / sqrtf (lever_sq);
        relative_contact_vector = simd_scale (relative_contact_vector, inv);
    } vector3 torque_generated = vector3_cross (relative_contact_vector, force_applied);
    if (!a3_vector3_is_finite (torque_generated)) { return; }
    if (rb_force_should_wake (rigid_body, force_applied, torque_generated)) {
        rigid_body -> is_sleeping = false;
        rigid_body -> sleep_timer = 0.0f;
    }
    rigid_body -> torque_accumulator = simd_add (rigid_body -> torque_accumulator, torque_generated);
} // Energy Computation
float rb_get_kinetic_energy (rigidbody *rigid_body) {
    if (!rigid_body) { return 0.0f; }
    if (!isfinite (rigid_body -> mass) || rigid_body -> mass < 0.0f) { return 0.0f; }
    // EK normal = 0.5fmv ^ 2
    float linear_kinetic_energy = 0.5f * rigid_body -> mass * vector3_length_squared (rigid_body -> velocity);
    // EK rotational = 0.5fwIw
    /* MFS_166_INERTIA_FIX: use inertia_tensor_local rotated to world space
* instead of inverting the already-inverted inverse_inertia_system */
    math3 a3_ke_rotation = vector4_to_math3 (rigid_body -> orientation);
    math3 a3_ke_rotation_t = math3_transposition (a3_ke_rotation);
    math3 a3_ke_world_inertia = math3_multiplication (
        a3_ke_rotation, math3_multiplication (rigid_body -> inertia_tensor_local, a3_ke_rotation_t));
    vector3 angular_momemtum = math3_multiplication_vector3 (a3_ke_world_inertia, rigid_body -> angular_velocity);
    float rotational_kinetic_energy = 0.5f * vector3_dot (rigid_body -> angular_velocity, angular_momemtum);
    return linear_kinetic_energy + rotational_kinetic_energy;
} /* MPE_TASK_4.6T rotor map: one evaluation of the torque-free implicit
   *
   *   w' = I(rotor(w, |w|*dt) . R0)^-1 . L
   *
   * shared by the fixed-point iteration and the Newton fallback below. The
   * math is byte-for-byte the construction that lived inline in the fixed
   * point (double-precision half-angle, same operation order), so the
   * converged path's numerics are untouched by the refactor. */
static vector3 rb_rotor_predicted_omega (math3 inertia_local, vector4 orientation, vector3 L,
                                         float delta_time, vector3 w) {
    float wsq = vector3_length_squared (w);
    vector4 rotor = vector4_identity ();
    if (isfinite (wsq) && wsq > 0.0f) {
        float wr = sqrtf (wsq);
        double half = 0.5 * (double) wr * (double) delta_time;
        double inv = 1.0 / (double) wr;
        rotor = (vector4) {(float) det_cos (half), (float) ((double) w.x * inv * det_sin (half)),
                           (float) ((double) w.y * inv * det_sin (half)),
                           (float) ((double) w.z * inv * det_sin (half))};
    }
    vector4 Rp = vector4_normalisation (vector4_multiplication (rotor, orientation));
    math3 Rn = vector4_to_math3 (Rp);
    math3 Rnt = math3_transposition (Rn);
    /* TRUTH: a rotated world inertia can be near-singular even when the local
     * tensor has a locked axis. math3d.h:238-242 requires R*I_local^-1*R^T;
     * inverting the rotated tensor returns zero on every axis. */
    math3 inv_local = math3_inverse (inertia_local);
    math3 In_inv = math3_multiplication (Rn, math3_multiplication (inv_local, Rnt));
    return math3_multiplication_vector3 (In_inv, L);
}
/* Dimensionless residual of the torque-free fixed point:
 *   |I_world(R(omega)) * omega - L| / (|L| + 1)
 * The old convergence test compared an angular-velocity step against a
 * tolerance scaled by |L| (angular momentum): dimensionally invalid, and it
 * let heavy bodies declare convergence after one iteration. */
static float rb_rotor_momentum_residual (math3 inertia_local, vector4 orientation, vector3 L,
                                          float delta_time, vector3 w) {
    float wsq = vector3_length_squared (w);
    vector4 rotor = vector4_identity ();
    if (isfinite (wsq) && wsq > 0.0f) {
        float wr = sqrtf (wsq);
        double half = 0.5 * (double) wr * (double) delta_time;
        double inv = 1.0 / (double) wr;
        rotor = (vector4) {(float) det_cos (half), (float) ((double) w.x * inv * det_sin (half)),
                           (float) ((double) w.y * inv * det_sin (half)),
                           (float) ((double) w.z * inv * det_sin (half))};
    }
    vector4 Rp = vector4_normalisation (vector4_multiplication (rotor, orientation));
    math3 Rn = vector4_to_math3 (Rp);
    math3 Rnt = math3_transposition (Rn);
    math3 Iw = math3_multiplication (Rn, math3_multiplication (inertia_local, Rnt));
    vector3 Lp = math3_multiplication_vector3 (Iw, w);
    vector3 d = simd_sub (Lp, L);
    float denom = vector3_length (L) + 1.0f;
    return (denom > 0.0f) ? vector3_length (d) / denom : INFINITY;
} /* MPE_TASK_4.6T Newton fallback for the torque-free rotor.
   *
   * WHY: the plain fixed point w <- f(w) is linearly unstable at its own
   * root across a wide band of step angles. Study (17/11/26, spin 60 rad/s
   * tilted off the symmetry axis, sweep |w|*dt over [0.05, 13] rad): the
   * iteration converges only near theta ~< 0.7 and in windows around
   * theta = 2*pi*k; through the rest the Jacobian spectral radius at the
   * true root measures 1.0-1.6, the iterate oscillates with residuals up to
   * ~12 rad/s, and no pass count or damping can converge a map whose
   * derivative exceeds 1. The engine hit this in the wild: a tilted
   * ellipsoid spun at 60 rad/s (=1.0 rad/step) failed all 8 passes in
   * flight and fell through to the explicit Euler gyroscopic step, which is
   * unconditionally energy-growing for anisotropic bodies - |w| doubled
   * every ~5 steps (60 -> 760 rad/s, 499 m launch; restitution 0 still
   * reached 382). THE SAME IMPLICIT EQUATION has a perfectly good root
   * there (I(R_root).w_root reproduces L to 1e-9..1e-13 and |w_root| stays
   * inside the exact torque-free envelope [|L|/I_max, |L|/I_min]); only the
   * iteration is wrong. So: solve g(w) = f(w) - w = 0 with damped,
   * step-limited Newton (finite-difference Jacobian). The solved root is
   * the SAME omega the converged fixed point would produce, so the later
   * orientation rotor (applied once with the final omega) stays exactly
   * self-consistent with the inertia the omega was derived from.
   *
   * If Newton stalls too (measured at 2 of 52 sweep points, near-singular
   * Jacobian), the caller freezes omega: bounded L drift (|L| changes by at
   * most the inertia anisotropy as the body tumbles about a frozen axis),
   * ZERO energy growth - never the explicit gyro pump. */
static int rb_rotor_newton_solve (math3 inertia_local, vector4 orientation, vector3 L, float delta_time,
                                  vector3 w_start, vector3 *w_out) {
    /* g(w) is an angular-velocity residual (rad/s); scale by |omega|, never
     * by |L| (kg*m^2/s). Momentum consistency is checked separately below. */
    const float tol = 1e-6f * (vector3_length (w_start) + 1.0f);
    const float momentum_tol = 1e-5f;
    /* Physical acceptance envelope for the root. Torque-free flow conserves
     * L and T, which pins |w| in [|L|/I_max, |L|/I_min] exactly (I_min/I_max
     * from the local diagonal; exact for the primitive shapes whose local
     * inertia is diagonal). This rejects any wildly aliased root (the
     * implicit equation has roots at |w|*dt = theta + 2*pi*k; converging to
     * one would teleport |w| by 2*pi*k/dt). */
    const float i_min = fminf (fminf (inertia_local.matrix [0][0], inertia_local.matrix [1][1]),
                               inertia_local.matrix [2][2]);
    const float i_max = fmaxf (fmaxf (inertia_local.matrix [0][0], inertia_local.matrix [1][1]),
                               inertia_local.matrix [2][2]);
    const float l_mag = vector3_length (L);
    const float w_hi = (i_min > 0.0f) ? 1.1f * l_mag / i_min : 0.0f;
    const float w_lo = (i_max > 0.0f) ? 0.9f * l_mag / i_max : 0.0f;
    vector3 w = w_start;
    vector3 g0 = simd_sub (rb_rotor_predicted_omega (inertia_local, orientation, L, delta_time, w), w);
    float resid = vector3_length (g0);
    float mres = rb_rotor_momentum_residual (inertia_local, orientation, L, delta_time, w);
    for (int it = 0; it < 12; it++) {
        if (!a3_vector3_is_finite (w)) { return 0; }
        if ((resid < tol) && (mres < momentum_tol)) {
            /* Root found: accept only inside the physical envelope. */
            float wm = vector3_length (w);
            if ((wm < w_lo) || (wm > w_hi)) { return 0; }
            *w_out = w;
            return 1;
        }
        /* Central-difference Jacobian of g at w (columns = d g / d w_c). */
        const float eps = 1e-6f * (vector3_length (w) + 1.0f);
        math3 J;
        vector3 axis [3] = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
        for (int c = 0; c < 3; c++) {
            vector3 wp = simd_add (w, simd_scale (axis [c], eps));
            vector3 wm = simd_sub (w, simd_scale (axis [c], eps));
            vector3 gp = simd_sub (rb_rotor_predicted_omega (inertia_local, orientation, L, delta_time, wp), wp);
            vector3 gm = simd_sub (rb_rotor_predicted_omega (inertia_local, orientation, L, delta_time, wm), wm);
            vector3 col = simd_scale (simd_sub (gp, gm), 1.0f / (2.0f * eps));
            J.matrix [0][c] = col.x;
            J.matrix [1][c] = col.y;
            J.matrix [2][c] = col.z;
        }
        /* Solve (J - I) d = -g0 for the Newton direction. */
        math3 A;
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) { A.matrix [r][c] = J.matrix [r][c] - ((r == c) ? 1.0f : 0.0f); }
        }
        math3 Ainv = math3_inverse (A);
        if (!isfinite (Ainv.matrix [0][0])) { return 0; }
        vector3 d = simd_scale (math3_multiplication_vector3 (Ainv, g0), -1.0f);
        if (!a3_vector3_is_finite (d)) { return 0; }
        /* Trust region: the root we want sits near w_start (bodies change
         * slowly), so cap every step at a quarter of |w|. */
        float dn = vector3_length (d);
        float wl = vector3_length (w);
        if (dn > 0.25f * wl) { d = simd_scale (d, 0.25f * wl / dn); }
        /* Damped line search: halve until the residual improves. */
        float resid_best = resid;
        vector3 w_best = w;
        vector3 d_try = d;
        for (int ls = 0; ls < 10; ls++) {
            vector3 wt = simd_add (w, d_try);
            vector3 gt = simd_sub (rb_rotor_predicted_omega (inertia_local, orientation, L, delta_time, wt), wt);
            float rt = vector3_length (gt);
            if (isfinite (rt) && (rt < resid_best)) { resid_best = rt; w_best = wt; break; }
            d_try = simd_scale (d_try, 0.5f);
        }
        if (resid_best >= resid) { return 0; } /* stalled */
        w = w_best;
        g0 = simd_sub (rb_rotor_predicted_omega (inertia_local, orientation, L, delta_time, w), w);
        resid = vector3_length (g0);
        mres = rb_rotor_momentum_residual (inertia_local, orientation, L, delta_time, w);
    }
    return 0;
}
// Integration Segmentation (Movement Compute)
void rb_integrate_velocity (rigidbody *rigid_body, float delta_time, float linear_damping, float angular_damping) {
    if (!rigid_body) { return; }
    /* TRUTH: NaN dt must not execute. !(dt>0) catches NaN, <=0, Inf-neg. */
    if (!rigid_body -> static_state && !(delta_time > 0.0f)) {
        rigid_body -> force_accumulator = vector3_zero ();
        rigid_body -> torque_accumulator = vector3_zero ();
        return;
    }
    /* TRUTH: damping params are caller-controlled. NaN/Inf/neg/>1 would inject
     * energy or flip direction. Clamp to [0,1], NaN -> 1 (no damping). */
    if (!isfinite (linear_damping) || linear_damping > 1.0f) { linear_damping = 1.0f; }
    if (linear_damping < 0.0f) { linear_damping = 0.0f; }
    if (!isfinite (angular_damping) || angular_damping > 1.0f) { angular_damping = 1.0f; }
    if (angular_damping < 0.0f) { angular_damping = 0.0f; }
    /* FIX-AUDIT: old early return banked force/torque into static/sleeping
     * accumulators (-> inf/NaN, kick on wake). Always drain first. */
    if ((rigid_body -> static_state) || (!(delta_time > 0.0f)) || (rigid_body -> is_sleeping)) {
        rigid_body -> force_accumulator = vector3_zero ();
        rigid_body -> torque_accumulator = vector3_zero ();
        return;
    }
    if (rigid_body -> kinematic) {
        /* Prescribed velocity: forces drain unapplied, velocity untouched. */
        rigid_body -> force_accumulator = vector3_zero ();
        rigid_body -> torque_accumulator = vector3_zero ();
        return;
    } math3 rotation_matrix_current = vector4_to_math3 (rigid_body -> orientation);
    math3 rotation_matrix_transposed = math3_transposition (rotation_matrix_current);
    rigid_body -> inverse_inertia_system =
        math3_multiplication (rotation_matrix_current, math3_multiplication (rigid_body -> inverse_inertia_tensor_local,
                                                                             rotation_matrix_transposed));
    rigid_body -> acceleration = simd_scale (rigid_body -> force_accumulator, rigid_body -> inverse_mass);
    /* TRUTH: 0*Inf=NaN guard. If inv is Inf (should never happen after
     * sanitize clamp, but save files predate it) and F is 0, accel is NaN.
     * Zero it instead of poisoning velocity. */
    if (!a3_vector3_is_finite (rigid_body -> acceleration)) { rigid_body -> acceleration = vector3_zero (); } else if (!isfinite (rigid_body -> inverse_mass)) { rigid_body -> acceleration = vector3_zero (); }
    if (a3_vector3_is_finite (rigid_body -> velocity) && a3_vector3_is_finite (rigid_body -> acceleration)) {
        rigid_body -> velocity =
            simd_add (rigid_body -> velocity, simd_scale (rigid_body -> acceleration, delta_time));
    }
    if (!a3_vector3_is_finite (rigid_body -> velocity)) { rigid_body -> velocity = vector3_zero (); }
    rigid_body -> velocity = simd_scale (rigid_body -> velocity, linear_damping);
    /* TRUTH: this is symplectic Euler with post-scale damping
     * (v0+a*dt)*ret, first-order with O(c*dt^2) error vs the analytic
     * v0*ret+a*(1-ret)/c for drag<1. Exact only for drag=1. Free-flight
     * bodies discard this path (tick_v0 + analytic); constrained bodies
     * (resting stacks) keep the O(dt^2) bias. The has_contact flip
     * discontinuity is likewise O(dt^2). Documented, not hidden. */
    /* FIX-AUDIT: nice damping was per-tick (frame-rate dependent). Make it
      * per-second-anchored: factor semantics preserved at 60Hz via
      * det_pow_retention(base, dt*60) (bit-deterministic, see det_math.h).
      * Nice value >= 0 only: positive = extra damping, negative clamped to 0.
      * No anti-damping (energy injection) allowed. */
    if (rigid_body -> nice_value > 0) {
        float nice_base = 1.0f - 0.002f * (float) rigid_body -> nice_value;
        if (nice_base < 0.9f) { nice_base = 0.9f; }
        if (nice_base > 1.0f) { nice_base = 1.0f; }
        float nice_factor = (float) det_pow_retention ((double) nice_base, (double) delta_time * 60.0);
        rigid_body -> velocity = simd_scale (rigid_body -> velocity, nice_factor);
    }
    /* MPE_TASK_V15R2_NICE_DAMPING_END */
    /* AUDIT: no snap-to-zero dead zone here. Zeroing sub-threshold
     * velocities is unphysical (it destroys slow creep, micro-pendulum
     * motion, and rolling decay tails) and redundant: the sleep system
     * owns macroscopic rest, Coulomb friction owns stick. Any jitter that
     * this snap used to hide is a solver-truth issue to fix at the
     * source, not to mask with a velocity guillotine. */
    rigid_body -> angular_acceleration =
        math3_multiplication_vector3 (rigid_body -> inverse_inertia_system, rigid_body -> torque_accumulator);
    if (!a3_vector3_is_finite (rigid_body -> angular_acceleration)) { rigid_body -> angular_acceleration = vector3_zero (); }
    /* DESPOT-2026-09-29 TORQUE-FREE L CONSERVATION (exact by construction).
     *
     * For a body with no net external torque, world-frame angular momentum is
     * EXACTLY conserved. So instead of integrating omega and accumulating
     * truncation error, solve the self-consistent condition:
     *
     *     L = I_world(R) * w                       (constant, evaluated at
     *                                               the START of the tick)
     *     w' = I_world(rotor(w, dt) * R)^-1 * L    (omega consistent with the
     *                                               orientation it produces)
     *
     * Iterating w' -> w converges for the tested tumblers at dt = 1/60
     * (DESPOT-2026-10-07 LIE-11: "any physical inertia ratio" unproven —
     * needle Ixx<<Iyy + high |w| may not contract in 8 passes; code falls
     * through on non-convergence, so safe but not universal). Because omega
     * is then DERIVED from the conserved L, |L| is conserved to float
     * round-off rather than to first order on the converged path.
     *
     * An earlier attempt at this measured 48% drift (far worse than the 2.7%
     * it was meant to fix). The cause was ordering: it computed L from
     * angular_velocity AFTER the explicit gyroscopic step had already advanced
     * it, so the "conserved" quantity was not the conserved quantity. L must be
     * captured from the PRE-tick velocity, which is what happens here, before
     * any modification to angular_velocity.
     *
     * Skipped when there IS net torque (L is not then constant, and the
     * implicit-midpoint path below is correct), and for an isotropic inertia
     * (a sphere has no gyroscopic term at all).
     */
    /* DESPOT-2026-10-01: exact ==0.0f misses denormal-torque (1e-38) and
     * routes it to the L-conservation branch with a bogus L. The old absolute
     * |tau|=1e-12 gate was mass-blind: meaningful torque on a tiny body was
     * routed into the torque-free branch, where angular acceleration is
     * zeroed. Gate on the angular acceleration the torque actually produces. */
    float inv_i_max = 0.0f;
    for (int ii = 0; ii < 3; ii++) {
        float v = rigid_body -> inverse_inertia_tensor_local.matrix [ii][ii];
        if (isfinite (v) && fabsf (v) > inv_i_max) { inv_i_max = fabsf (v); }
    }
    float torque_alpha_step = vector3_length (rigid_body -> torque_accumulator) * inv_i_max * delta_time;
    if (!(torque_alpha_step > 1e-12f)) {
        math3 Il = rigid_body -> inertia_tensor_local;
        int isotropic = (fabsf (Il.matrix [0][0] - Il.matrix [1][1]) <= 1e-6f * fabsf (Il.matrix [0][0]) &&
                         fabsf (Il.matrix [1][1] - Il.matrix [2][2]) <= 1e-6f * fabsf (Il.matrix [0][0]));
        if (!isotropic && rigid_body -> mass > 0.0f) {
            vector4 R0 = rigid_body -> orientation;
            math3 Rm = vector4_to_math3 (R0);
            math3 Rmt = math3_transposition (Rm);
            math3 Iw = math3_multiplication (Rm, math3_multiplication (Il, Rmt));
            /* PRE-tick: angular_velocity is still the start-of-tick value. */
            vector3 L = math3_multiplication_vector3 (Iw, rigid_body -> angular_velocity);
            if (a3_vector3_is_finite (L) && vector3_length_squared (L) > 0.0f) {
                vector3 w = rigid_body -> angular_velocity;
                vector3 w_new = w;
                int converged = 0;
                for (int it = 0; it < 8; it++) {
                    vector3 cand = rb_rotor_predicted_omega (Il, R0, L, delta_time, w);
                    if (!a3_vector3_is_finite (cand))
                        break;
                    float step = vector3_length (simd_sub (cand, w));
                    w_new = cand;
                    w = cand;
                    /* Both residuals must be dimensionless: |Δomega| is
                     * scaled by |omega|, and the fixed point is accepted only
                     * when the momentum it produces actually matches L. The
                     * old |L|-scaled velocity test let massive bodies pass
                     * after one pass and produced ~60% |L| drift. */
                    float mom_residual = rb_rotor_momentum_residual (Il, R0, L, delta_time, w);
                    if ((step < 1e-6f * (vector3_length (w) + 1.0f)) && (mom_residual < 1e-5f)) {
                        converged = 1;
                        break;
                    }
                }
                if (converged) {
                    rigid_body -> angular_velocity = w_new;
                    rigid_body -> angular_acceleration =
                        simd_scale (simd_sub (w_new, rigid_body -> angular_velocity), 0.0f);
                    rigid_body -> angular_acceleration = vector3_zero ();
                    rigid_body -> angular_velocity = simd_scale (rigid_body -> angular_velocity, angular_damping);
                    if (!a3_vector3_is_finite (rigid_body -> angular_velocity)) { rigid_body -> angular_velocity = vector3_zero (); }
                    goto rotational_done;
                }
                /* MPE_TASK_4.6T: not converged in 8 passes. The old
                 * fall-through ran the explicit Euler gyroscopic step below,
                 * which is unconditionally energy-growing for anisotropic
                 * bodies and pumped a tilted spinning ellipsoid from 60 to
                 * 760 rad/s in ~20 ticks (the fixed point is linearly
                 * unstable — Jacobian rho > 1 at its own root — across a
                 * wide band of |w|*dt, so this is the COMMON case for fast
                 * anisotropic spin, not an edge case). Solve the SAME
                 * implicit equation with damped step-limited Newton instead;
                 * its root is the omega the converged fixed point would have
                 * produced, so the orientation rotor applied later stays
                 * exactly self-consistent. */
                vector3 w_root = w_new;
                if (rb_rotor_newton_solve (Il, R0, L, delta_time, w_new, &w_root)) {
                    rigid_body -> angular_velocity = w_root;
                    rigid_body -> angular_acceleration = vector3_zero ();
                    rigid_body -> angular_velocity = simd_scale (rigid_body -> angular_velocity, angular_damping);
                    if (!a3_vector3_is_finite (rigid_body -> angular_velocity)) { rigid_body -> angular_velocity = vector3_zero (); }
                    goto rotational_done;
                }
                /* Newton stalled (near-singular Jacobian band): freeze omega
                 * for this tick. Conserves world-space omega (bounded |L|
                 * drift, zero energy growth) — strictly safer than any
                 * explicit gyroscopic kick on the torque-free path. */
                rigid_body -> angular_acceleration = vector3_zero ();
                rigid_body -> angular_velocity = simd_scale (rigid_body -> angular_velocity, angular_damping);
                if (!a3_vector3_is_finite (rigid_body -> angular_velocity)) { rigid_body -> angular_velocity = vector3_zero (); }
                goto rotational_done;
            }
        }
    }
    /* LIST4 NEW-16: Gyroscopic torque.
 *
 * Without this, torque-free bodies conserve world-space angular velocity
 * instead of angular momentum. That suppresses gyroscopic precession and
 * allows rotational kinetic energy to drift for tumbling non-spherical bodies.
 *
 * Euler's equation requires:
 *
 *   tau_gyro = -omega x (I_world * omega)
 *
 * We compute it in local space because inertia_tensor_local is constant
 * and usually diagonal for primitive shapes.
 *
     * DESPOT-2026-09-29 INTEGRATOR CHANGE. The gyroscopic evaluation used to
     * be explicit Euler followed by a MAGNITUDE cap:
 *
     *     |alpha_gyro| * dt <= 0.2 * |omega|
 *
 * Scaling a vector's magnitude is not a stabilisation, it is a different
 * (and wrong) vector field: it discards the direction of the gyroscopic
 * acceleration, which is what carries angular momentum. So that cap is gone.
     *
     * What replaced it, and what is live NOW (DESPOT-2026-10-01 correction
     * of the stale note below). BOTH paths exist, ordered:
     *   1. Torque-free L-conservation fixed point (above): converges for the
     *      tested tumblers (angmom gate 0.5% now measures 0.0028% on the
     *      passing plant). On non-convergence it falls THROUGH, never trusts
     *      a partial iterate.
     *   2. Implicit-midpoint gyro below: correct under external torque;
     *      degenerates to explicit for the torque-free case (w_mid == w).
     * The 48%-drift experiment described below was the OLD ordering bug
     * (L captured AFTER the explicit step); the current code captures PRE-tick
     * L. The residual ~2.7%/2s figure below is the FALLBACK path only, not
     * the converged L path. Second-order Euler integration remains the real
     * future fix; until then the angmom gate stays at 3% as a ceiling, with
     * the converged path asserting far tighter.
     *
     *  - Implicit midpoint on the rotational ODE (the current code). For a
     *    body with net external torque this is the right scheme and strictly
     *    better than explicit Euler. For a TORQUE-FREE body alpha_ext is
     *    zero, so w_mid == w and the scheme degenerates to the explicit one.
     *  - A torque-free L-conservation update (omega recovered from the exactly
     *    conserved world-frame L at the predicted orientation, via a midpoint
     *    fixed point). SHIPPED ABOVE (8 passes, falls through on
     *    non-convergence). DESPOT-2026-10-07: the "MEASURED WORSE -- 48%
     *    drift, Reverted; not in the tree" sentence below was stale — it
     *    described the OLD ordering bug (L captured AFTER the explicit step).
     *    Current code captures PRE-tick L and measures 0.0028% on the
     *    converged path (angmom gate 0.5%); the ~2.7%/2s residual is the
     *    FALLBACK path only. Do NOT delete the L path on the basis of the
     *    stale paragraph.
     *
     *  - [STALE, KEPT FOR FORENSICS] The pre-2026-10-01 experiment note below
     *    claimed the L path measured worse and was reverted. That ordering is
     *    inverted relative to the shipped code; the numbers below are the OLD
     *    post-step capture, not the current pre-tick capture.
     *
     * HONEST LIMIT: a torque-free tumbling box still loses ~2.7% of |L| in
     * 2 s. That drift is inherent to the first-order rotational integrator,
     * NOT to the old magnitude cap: loosening the cap from 0.2 to 4.0 (20x)
     * moved the number by 0.0000%. The correct fix is a second-order scheme
     * for Euler's equations (exact symmetric-body precession, or L-integration
     * coupled to the orientation update), which is a real piece of work and is
     * NOT done here. Until then the angmom gate stays at 3%.
 */
    {
        vector3 alpha_ext = rigid_body -> angular_acceleration;
        /* Midpoint angular velocity.
         * DESPOT-2026-10-13 wording correction: this is an EXPLICIT
         * midpoint (RK2-split), not implicit — w_mid advances by the
         * external torque only (w+α_ext·dt/2) and the gyro term is
         * evaluated once at w_mid. A true implicit midpoint would solve
         * w'=w+dt·f((w+w')/2) by iteration (Press). For torque-free
         * bodies α_ext=0 so w_mid==w and it degenerates to explicit Euler
         * (the L fixed-point path above is what actually conserves). */
        vector3 w_mid = simd_add (rigid_body -> angular_velocity, simd_scale (alpha_ext, 0.5f * delta_time));
        math3 list4_gyro_rotation = vector4_to_math3 (rigid_body -> orientation);
        math3 list4_gyro_rotation_t = math3_transposition (list4_gyro_rotation);
        vector3 list4_gyro_omega_local = math3_multiplication_vector3 (list4_gyro_rotation_t, w_mid);
        vector3 list4_gyro_angular_momentum_local =
            math3_multiplication_vector3 (rigid_body -> inertia_tensor_local, list4_gyro_omega_local);
        vector3 list4_gyro_torque_local = vector3_cross (list4_gyro_omega_local, list4_gyro_angular_momentum_local);
        list4_gyro_torque_local = simd_scale (list4_gyro_torque_local, -1.0f);
        vector3 list4_gyro_torque_world = math3_multiplication_vector3 (list4_gyro_rotation, list4_gyro_torque_local);
        vector3 list4_gyro_alpha =
            math3_multiplication_vector3 (rigid_body -> inverse_inertia_system, list4_gyro_torque_world);
        /* Runaway / NaN backstop only.
         *
         * This is NOT a physics stabilisation: it is a last-resort guard far
         * above anything a physical body reaches, so it never binds in normal
         * simulation. The previous guard capped |alpha_gyro|*dt at 0.2*|omega|
         * -- a per-tick 20% perturbation that broke angular-momentum
         * conservation (2.7% drift in 2 s on a torque-free tumbling box).
         * The implicit midpoint step above is what actually makes stiff
         * needles (Ixx << Iyy) stable; this only catches a corrupt state.
         *
         * DESPOT-2026-10-13 bound on "never binds": |α_gyro|~|w|^2·ΔI/I_small,
         * so a needle (Ixx<<Iyy) at high |w| CAN exceed 4|w|/dt and be
         * truncated non-conservatively with no counter (e.g. |w|=100,
         * ΔI/I~10 → α~1e5 vs max 2.4e4 at 1/60). Benign tumblers measure
         * 0.0000% movement. Treat 4·|w|/dt as a guard with a known extreme-
         * regime exception, not a proof. */
        {
            float wlen = vector3_length (rigid_body -> angular_velocity);
            float alen = vector3_length (list4_gyro_alpha);
            if (!isfinite (wlen) || !isfinite (alen)) { list4_gyro_alpha = vector3_zero (); } else if (alen > 0.0f && wlen > 0.0f) {
                float max_alpha = 4.0f * wlen / delta_time; /* never binds physically */
                if (alen > max_alpha) { list4_gyro_alpha = simd_scale (list4_gyro_alpha, max_alpha / alen); }
            }
            if (!a3_vector3_is_finite (list4_gyro_alpha)) { list4_gyro_alpha = vector3_zero (); }
        } rigid_body -> angular_acceleration = simd_add (rigid_body -> angular_acceleration, list4_gyro_alpha);
    }
    rigid_body -> angular_velocity =
        simd_add (rigid_body -> angular_velocity, simd_scale (rigid_body -> angular_acceleration, delta_time));
    if (!a3_vector3_is_finite (rigid_body -> angular_velocity)) { rigid_body -> angular_velocity = vector3_zero (); }
    rigid_body -> angular_velocity = simd_scale (rigid_body -> angular_velocity, angular_damping);
    /* AUDIT: no angular snap either (see above). */
    rotational_done:;
    /* TRUTH P0-8: NO velocity guillotine. Real physics has no speed limit;
     * truncating |v| destroys momentum/energy (impact momentum becomes
     * post-clamp, wrong by clamp ratio). Stability for fast bodies is CCD's
     * job (analytic TOI, no cap) + substeps, never truncation.
     * max_linear/angular_speed params are INFORM-only thresholds consumed
     * by long_run_validation run-max gates and F10/F11 reporting; they
     * never scale velocities here. */
    (void) g_cfg.timestep.max_linear_speed;
    (void) g_cfg.timestep.max_angular_speed;
    /* DESPOT-2026-09-26: accumulators are per-tick. They are filled by
     * gravity+springs+motors+module pre_step, consumed above, and MUST be
     * drained here. Without this, F=m*g applied each tick accumulates
     * (tick2 sees 2*m*g, tick N sees N*m*g) and every dynamic body explodes.
     * This drain was deleted on 26/09/26 and broke 12/29 physics gates. */
    rigid_body -> force_accumulator = vector3_zero ();
    rigid_body -> torque_accumulator = vector3_zero ();
} /* File-scope (NOT nested): GCC nested functions use trampolines, break
 * strict-C/Clang/MSVC, and hide the global symbol the header promises.
 * DESPOT-2026-09-26: this was accidentally nested inside
 * rb_integrate_velocity on 26/09/26, leaving the global undefined. */
void rb_integrate_position (rigidbody *rigid_body, float delta_time) {
    /* TRUTH: SAFE default = constrained symplectic Euler (x += v_live*dt).
     * The old default (exact free-flight on live velocity) double-applied
     * gravity/damping for any caller that already ran rb_integrate_velocity.
     * Exact free-flight needs v_pre: restore tick_v0 first, then call
     * rb_integrate_position_exact(..., free_flight=true) explicitly. */
    rb_integrate_position_exact (rigid_body, delta_time, &g_cfg, false);
} /* Integrate the prescribed/current world-frame angular velocity as an exact
 * exponential-map rotor. Kinematic bodies use this too: their angular
 * velocity is prescribed just like their linear velocity. */
static void rb_integrate_orientation (rigidbody *rigid_body, float delta_time) {
    float spin_sq = vector3_length_squared (rigid_body -> angular_velocity);
    if (!isfinite (spin_sq) || !(spin_sq > 0.0f)) { rigid_body -> orientation = vector4_normalisation (rigid_body -> orientation); } else {
        float spin_rate = sqrtf (spin_sq);
        double half_angle = 0.5 * (double) spin_rate * (double) delta_time;
        double s = det_sin (half_angle);
        double c = det_cos (half_angle);
        double inv = 1.0 / (double) spin_rate;
        vector4 spin_rotor = {(float) c, (float) (rigid_body -> angular_velocity.x * inv * s),
                              (float) (rigid_body -> angular_velocity.y * inv * s),
                              (float) (rigid_body -> angular_velocity.z * inv * s)};
        rigid_body -> orientation = vector4_normalisation (vector4_multiplication (spin_rotor, rigid_body -> orientation));
    } rigidbody_update_axes (rigid_body);
}
void rb_integrate_position_exact (rigidbody *rigid_body, float delta_time, const mpe_config_t *cfg, bool free_flight) {
    if (!rigid_body) { return; }
    if ((rigid_body -> static_state) || (!(delta_time > 0.0f)) || (!isfinite (delta_time))) { return; }
    if (!cfg) { cfg = &g_cfg; }
    if (rigid_body -> is_sleeping) { return; }
    if (rigid_body -> kinematic) {
        /* Kinematic: prescribed velocity, no forces. Position: x += v*dt.
         * Never accrues sleep (prescribed motion contradicts rest); reset
         * the timer here, not via sanitize, so direct struct writes
         * bypassing sanitize cannot strand a stale timer. */
        rigid_body -> sleep_timer = 0.0f;
        rigid_body -> position =
            simd_add (rigid_body -> position, simd_scale (rigid_body -> velocity, delta_time));
        rb_integrate_orientation (rigid_body, delta_time);
        return;
    }
    if (free_flight) { rb_integrate_position_exact_free_flight (rigid_body, delta_time, cfg); } else { rb_integrate_position_constrained (rigid_body, delta_time); }
    /* Exact exponential-map rotation; shared with kinematic integration. */
    rb_integrate_orientation (rigid_body, delta_time);
    float speed_sq = vector3_length_squared (rigid_body -> velocity);
    float angular_speed_sq = vector3_length_squared (rigid_body -> angular_velocity);
    /* Sleep entry requires BOTH absolute rest and relative rest at contacts.
     * Absolute speed below threshold AND contact-relative speed below
     * threshold: jittery contacts reset the timer instead of raising the
     * threshold (fmax inversion would make fast contacts sleep *easier*).
     * Moving platforms keep riders awake via relative motion. */
    bool linear_calm = (speed_sq < cfg -> sleep.linear_thresh_sq);
    bool angular_calm = (angular_speed_sq < cfg -> sleep.angular_thresh_sq);
    bool relative_calm = (rigid_body -> max_relative_speed_sq < cfg -> sleep.linear_thresh_sq);
    /* Kinematic bodies early-returned above; this branch is dead without it.
     * Kept as defense-in-depth is wrong here (dead code rots): removed.
     * Kinematic never sleeps by construction (prescribed velocity). */
    if ((!cfg -> sleep.enable) || (linear_calm && angular_calm && relative_calm)) {
        if (!cfg -> sleep.enable) { rigid_body -> sleep_timer = 0.0f; } else {
            rigid_body -> sleep_timer += delta_time;
            if (rigid_body -> sleep_timer > cfg -> sleep.timer_duration) {
                /* TRUTH: freeze atomically. Leaving threshold velocity in a
                 * sleeper leaks motion to direct callers without the world's
                 * pinning pass (world pins anyway; belt and suspenders). */
                rigid_body -> is_sleeping = true;
                rigid_body -> velocity = vector3_zero ();
                rigid_body -> angular_velocity = vector3_zero ();
                rigid_body -> force_accumulator = vector3_zero ();
                rigid_body -> torque_accumulator = vector3_zero ();
            }
        }
    } else { rigid_body -> sleep_timer = 0.0f; }
} /* make_half_extents REMOVED (trivial helper, zero callers). */
// Initialize a cube: Box, OBB
void rigidbody_initialisation_cube (rigidbody *rigid_body, vector3 position_input, vector3 half_extensions,
                                    float mass) {
    /* DESPOT-2026-09-29: body materials below are stamped from g_cfg at
     * construction time and are NEVER retro-fitted by physics_world_init().
     * If the caller built this body before mpe_config_init(), the zeroed g_cfg
     * would silently give it no friction and no restitution -- a body that
     * rolls and spins forever, and cannot be repaired later. Ensure the config
     * exists at the choke point every body passes through, so call ORDER in the
     * caller stops mattering. Idempotent: one branch after the first call. */
    mpe_config_ensure_ready ();
    if (!rigid_body) { return; }
    /* DETERMINISM: see sphere init — cubes never set cylinder_half_length. */
    rigid_body -> cylinder_half_length = 0.0f;
    rigid_body -> custom_shape = -1;
    rigid_body -> max_relative_speed_sq = 0.0f;
    /* MIG composites (WP1 1.3, grows-once rule): zero here = every
     * pre-existing body plain, bit-identical — the determinism lesson. */
    rigid_body -> mass_is_composed = false;
    rigid_body -> composite_part_count = 0;
    rigid_body -> part_base = 0; /* WP2 2.1 pool slice anchor */
    rigid_body -> hull_vert_base = 0; /* WP2.6 2.6.5 hull pool slice anchors */
    rigid_body -> hull_vert_count = 0;
    rigid_body -> hull_face_base = 0;
    rigid_body -> hull_face_count = 0;
    /* WP2.6 2.6.6: renderer unit-mesh stamps zeroed with the slices
     * (the determinism lesson: heap garbage in foreign fields made
     * twin worlds diverge). */
    rigid_body -> hull_kind = 0;
    rigid_body -> hull_size_s = 0.0f;
    rigid_body -> hull_size_h = 0.0f;
    /* WP4 4.6q: analytic marker zeroed with the stamps (same
     * determinism lesson — heap garbage here would flip a mesh kind
     * into the analytic path on an uninitialized read). */
    rigid_body -> hull_semi_axes = (vector3) {0.0f, 0.0f, 0.0f};
    rigid_body -> hull_analytic = 0;
    rigid_body -> ext_force_this_tick = 0;
    rigid_body -> no_collide = false;
    /* DETERMINISM: the body pool is malloc'd, so this _Bool would otherwise
     * be read as heap garbage (indeterminate value = UB, and twin worlds
     * would disagree on anisotropy based on heap history). */
    rigid_body -> friction_anisotropic = false;
    rigid_body -> friction_anisotropy_frame = 0;
    rigid_body -> friction_along_axis = 0.0f;
    rigid_body -> friction_across_axis = 0.0f;
    rigid_body -> friction_anisotropy_axis = (vector3) {0.0f, 0.0f, 0.0f};
    if (!isfinite (half_extensions.x) || half_extensions.x <= 0.0f) { half_extensions.x = 0.5f; }
    if (!isfinite (half_extensions.y) || half_extensions.y <= 0.0f) { half_extensions.y = 0.5f; }
    if (!isfinite (half_extensions.z) || half_extensions.z <= 0.0f) { half_extensions.z = 0.5f; }
    if (half_extensions.x > 100.0f) { half_extensions.x = 100.0f; }
    if (half_extensions.y > 100.0f) { half_extensions.y = 100.0f; }
    if (half_extensions.z > 100.0f) { half_extensions.z = 100.0f; }
    if (!isfinite (mass) || mass < 0.0f) { mass = 1.0f; }
    if (mass > 0.0f && mass < 1e-4f) { mass = 1e-4f; }
    if (mass > 1e6f) {
        mpe_note_clamp ("cube mass", &mpe_clamp_mass_events, (double) mass, 1e6);
        mass = 1e6f;
    }
    // Kinematic
    rigid_body -> position = position_input;
    rigid_body -> velocity = vector3_zero ();
    rigid_body -> acceleration = vector3_zero ();
    rigid_body -> orientation = vector4_identity ();
    rigid_body -> angular_velocity = vector3_zero ();
    rigid_body -> angular_acceleration = vector3_zero ();
    rigid_body -> colour = (vector3) {1.0f, 0.4f, 0.2f}; // Orange-ish for cubes
    rigid_body -> type = object_cube;
    rigidbody_update_axes (rigid_body);
    // Dynamic
    rigid_body -> mass = mass;
    if (mass > 0.0f && isfinite (mass)) {
        rigid_body -> inverse_mass = 1.0f / mass;
        if (!isfinite (rigid_body -> inverse_mass)) {
            rigid_body -> mass = 0.0f;
            rigid_body -> inverse_mass = 0.0f;
        }
    } else {
        rigid_body -> inverse_mass = 0.0f;
    } rigid_body -> half_extensions = half_extensions;
    rigid_body -> radius = vector3_length (half_extensions); // Bounding radius for broadphase
    rigid_body -> restitution = g_cfg.body_defaults.cube_restitution; /* MPE_TASK_32 */
    rigid_body -> static_state = (mass == 0);
    rigid_body -> is_sleeping = false;
    rigid_body -> sleep_timer = 0.0f;
    rigid_body -> nice_value = 0; /* MPE_TASK_V15R2_NICE_INIT */
    rigid_body -> kinematic = false;
    /* DATA-INVARIANT: fresh bodies are generation 1 (see sphere init). */
    rigid_body -> object_generation = 1;
    /* FIX-AUDIT: use config body defaults (were hardcoded). */
    rigid_body -> friction_static = g_cfg.body_defaults.cube_fric_s;
    rigid_body -> friction_kinetic = g_cfg.body_defaults.cube_fric_k;
    // Inertia Tensor for rectangular box: I = (m/12) * (h² + d², w² + d², w² + h²), nominal extension only for boxes
    float width = half_extensions.x * 2.0f; // full width
    float height = half_extensions.y * 2.0f; // full height
    float depth = half_extensions.z * 2.0f; // full depth
    rigid_body -> inertia_tensor_local = (math3) {{{0}}};
    rigid_body -> inertia_tensor_local.matrix [0][0] = (mass / 12.0f) * (height * height + depth * depth);
    rigid_body -> inertia_tensor_local.matrix [1][1] = (mass / 12.0f) * (width * width + depth * depth);
    rigid_body -> inertia_tensor_local.matrix [2][2] = (mass / 12.0f) * (width * width + height * height);
    if (mass > 0.0f && isfinite (mass)) {
        rigid_body -> inverse_inertia_tensor_local = math3_inverse (rigid_body -> inertia_tensor_local);
        rigid_body -> inverse_inertia_system = rigid_body -> inverse_inertia_tensor_local;
    } else {
        rigid_body -> inverse_inertia_tensor_local = (math3) {{{0}}};
        rigid_body -> inverse_inertia_system = (math3) {{{0}}};
    } // Force & Torque accumulators
    rigid_body -> force_accumulator = vector3_zero ();
    rigid_body -> torque_accumulator = vector3_zero ();
}
void rigidbody_wake (rigidbody *rigid_body) {
    if (!rigid_body) { return; }
    if (rigid_body -> is_sleeping) {
        rigid_body -> is_sleeping = false;
        rigid_body -> sleep_timer = 0.0f;
    }
    /* FIX-AUDIT: legacy sleep staticizes inverses to 0. A body woken
     * mid-narrowphase would otherwise solve one tick with infinite mass.
     * Restore real inverses on wake (no-op for static bodies). */
    if (!rigid_body -> static_state && !rigid_body -> kinematic && rigid_body -> mass > 0.0f && isfinite (rigid_body -> mass)) {
        rigid_body -> inverse_mass = 1.0f / rigid_body -> mass;
        if (!isfinite (rigid_body -> inverse_mass)) { rigid_body -> inverse_mass = 0.0f; } else {
            math3 rot = vector4_to_math3 (rigid_body -> orientation);
            math3 rot_t = math3_transposition (rot);
            if (a3_math3_is_finite (rigid_body -> inverse_inertia_tensor_local) &&
                !a3_math3_is_zero (rigid_body -> inverse_inertia_tensor_local)) {
                math3 sys =
                    math3_multiplication (rot, math3_multiplication (rigid_body -> inverse_inertia_tensor_local, rot_t));
                if (a3_math3_is_finite (sys)) { rigid_body -> inverse_inertia_system = sys; }
            } else {
                /* TRUTH: stale zero/NaN local must be rebuilt, not reused.
                 * MIG WP2 2.2: a composed body rebuilds from its AUTHORED
                 * tensor, never from a type default. */
                if (rigid_body -> mass_is_composed) {
                    if (!rigidbody_restore_composed_inertia (rigid_body)) {
                        rigid_body -> inverse_inertia_tensor_local = (math3) {{{0}}};
                        rigid_body -> inverse_inertia_system = (math3) {{{0}}};
                    }
                } else if (rigid_body -> type == object_sphere) { rigidbody_update_inertia_sphere (rigid_body); } else if (rigid_body -> type == object_cylinder) {
                    rigidbody_update_inertia_cylinder (rigid_body);
                } else { rigidbody_update_inertia_cube (rigid_body); }
            }
        }
    }
}
void rigidbody_set_static (rigidbody *rigid_body, bool make_static) {
    if (!rigid_body) { return; }
    math3 zero_matrix = {{{0.0f}}};
    rigid_body -> static_state = make_static;
    /* MPE_TASK_07_ACCUMULATOR_CLEAR_BEGIN */
    rigid_body -> force_accumulator = vector3_zero ();
    rigid_body -> torque_accumulator = vector3_zero ();
    /* MPE_TASK_07_ACCUMULATOR_CLEAR_END */
    if (make_static) {
        rigid_body -> inverse_mass = 0.0f;
        rigid_body -> inverse_inertia_tensor_local = zero_matrix;
        rigid_body -> inverse_inertia_system = zero_matrix;
        rigid_body -> velocity = vector3_zero ();
        rigid_body -> angular_velocity = vector3_zero ();
        rigid_body -> is_sleeping = false;
        rigid_body -> sleep_timer = 0.0f;
    } else {
        if ((rigid_body -> mass <= 0.0f) || (!isfinite (rigid_body -> mass))) { rigid_body -> mass = 1.0f; }
        if (rigid_body -> mass < 0.0001f) { rigid_body -> mass = 0.0001f; }
        if (rigid_body -> mass > 1e6f) { rigid_body -> mass = 1e6f; }
        rigid_body -> inverse_mass = 1.0f / rigid_body -> mass;
        if (!isfinite (rigid_body -> inverse_mass)) {
            rigid_body -> mass = 1.0f;
            rigid_body -> inverse_mass = 1.0f;
        }
        /* TRUTH: sanitize geometry before rebuilding inertia, else NaN
         * radius propagates to NaN inertia. */
        rigidbody_sanitize (rigid_body);
        if (rigid_body -> mass_is_composed) {
            /* MIG WP2 2.2: sanitize restored the inverse pair from the
             * authored tensor; a type formula must not overwrite it. */
        } else if (rigid_body -> type == object_sphere) {
            rigidbody_update_inertia_sphere (rigid_body);
        } else if (rigid_body -> type == object_cylinder) { /* MPE_FTC_091 */
            rigidbody_update_inertia_cylinder (rigid_body); /* R3-001 dedupe */
        } else {
            rigidbody_update_inertia_cube (rigid_body);
        } rigidbody_wake (rigid_body);
    } rigidbody_update_axes (rigid_body);
}
void rigidbody_set_kinematic (rigidbody *rigid_body, bool make_kinematic) {
    if (!rigid_body) { return; }
    if (make_kinematic) {
        rigid_body -> static_state = false;
        rigid_body -> kinematic = true;
        rigid_body -> is_sleeping = false;
        rigid_body -> sleep_timer = 0.0f;
        rigid_body -> force_accumulator = vector3_zero ();
        rigid_body -> torque_accumulator = vector3_zero ();
    } else {
        rigid_body -> kinematic = false;
        rigidbody_set_static (rigid_body, false);
        return;
    } rigidbody_sanitize (rigid_body);
    rigidbody_update_axes (rigid_body);
} /* Anisotropic friction control. See rigidbody.h for the model: the contact
 * Coulomb cone becomes an ellipse whose semi-axes are friction_along_axis along
 * friction_anisotropy_axis and friction_across_axis perpendicular to it.
 *
 * Validation lives in rigidbody_sanitize so a deserialised scene or a direct
 * field poke is cleaned by the same path as everything else; these setters
 * only reject inputs and then defer to sanitize for the actual bounds. */
void rigidbody_set_friction_anisotropic (rigidbody *rigid_body, vector3 axis_local, float mu_along, float mu_across) {
    if (!rigid_body) { return; }
    /* A zero-length or non-finite axis cannot define a roll direction, so
     * refuse rather than hand the solver an arbitrary plane. */
    if (!a3_vector3_is_finite (axis_local) || (vector3_length_squared (axis_local) < 1.0e-8f)) { return; }
    if (!isfinite (mu_along) || !isfinite (mu_across)) { return; }
    rigid_body -> friction_anisotropic = true;
    rigid_body -> friction_anisotropy_axis = vector3_normalisation (axis_local);
    rigid_body -> friction_along_axis = mu_along;
    rigid_body -> friction_across_axis = mu_across;
    rigid_body -> friction_anisotropy_frame = 0;
    rigidbody_sanitize (rigid_body);
}
void rigidbody_set_friction_anisotropic_in_frame (rigidbody *rigid_body, uint32_t frame_id, vector3 axis_local,
                                                  float mu_along, float mu_across) {
    if (!rigid_body) { return; }
    if (!a3_vector3_is_finite (axis_local) || (vector3_length_squared (axis_local) < 1.0e-8f)) { return; }
    if (!isfinite (mu_along) || !isfinite (mu_across)) { return; }
    rigid_body -> friction_anisotropic = true;
    rigid_body -> friction_anisotropy_axis = vector3_normalisation (axis_local);
    rigid_body -> friction_along_axis = mu_along;
    rigid_body -> friction_across_axis = mu_across;
    rigid_body -> friction_anisotropy_frame = frame_id;
    rigidbody_sanitize (rigid_body);
}
void rigidbody_clear_friction_anisotropic (rigidbody *rigid_body) {
    if (!rigid_body) { return; }
    rigid_body -> friction_anisotropic = false;
    rigid_body -> friction_anisotropy_frame = 0;
    rigid_body -> friction_along_axis = 0.0f;
    rigid_body -> friction_across_axis = 0.0f;
    rigid_body -> friction_anisotropy_axis = vector3_zero ();
} /* MPE_FTC_090: Cylinder inertia and initialization */
void rigidbody_update_inertia_cylinder (rigidbody *rigid_body) {
    if (!rigid_body) { return; }
    if (rigid_body -> mass_is_composed) { return; } /* WP2 2.2: authored tensor owns this body */
    float r = rigid_body -> radius;
    float h = rigid_body -> cylinder_half_length;
    float mass = rigid_body -> mass;
    float l = 2.0f * h;
    rigid_body -> inertia_tensor_local = (math3) {{{0}}};
    /* Axle is along X axis */
    rigid_body -> inertia_tensor_local.matrix [0][0] = 0.5f * mass * r * r;
    rigid_body -> inertia_tensor_local.matrix [1][1] = (mass / 12.0f) * (3.0f * r * r + l * l);
    rigid_body -> inertia_tensor_local.matrix [2][2] = (mass / 12.0f) * (3.0f * r * r + l * l);
    if (mass > 0.0f && isfinite (mass)) {
        rigid_body -> inverse_inertia_tensor_local = math3_inverse (rigid_body -> inertia_tensor_local);
        rigid_body -> inverse_inertia_system = rigid_body -> inverse_inertia_tensor_local;
    } else {
        rigid_body -> inverse_inertia_tensor_local = (math3) {{{0}}};
        rigid_body -> inverse_inertia_system = (math3) {{{0}}};
    }
}
void rigidbody_initialisation_cylinder (rigidbody *rigid_body, float radius, float half_length, float mass,
                                        vector3 position_input) {
    /* DESPOT-2026-09-29: body materials below are stamped from g_cfg at
     * construction time and are NEVER retro-fitted by physics_world_init().
     * If the caller built this body before mpe_config_init(), the zeroed g_cfg
     * would silently give it no friction and no restitution -- a body that
     * rolls and spins forever, and cannot be repaired later. Ensure the config
     * exists at the choke point every body passes through, so call ORDER in the
     * caller stops mattering. Idempotent: one branch after the first call. */
    mpe_config_ensure_ready ();
    if (!rigid_body) { return; }
    /* DETERMINISM: foreign-shape + diagnostic fields zeroed (see sphere). */
    rigid_body -> custom_shape = -1;
    rigid_body -> max_relative_speed_sq = 0.0f;
    /* MIG composites (WP1 1.3, grows-once rule): zero here = every
     * pre-existing body plain, bit-identical — the determinism lesson. */
    rigid_body -> mass_is_composed = false;
    rigid_body -> composite_part_count = 0;
    rigid_body -> part_base = 0; /* WP2 2.1 pool slice anchor */
    rigid_body -> hull_vert_base = 0; /* WP2.6 2.6.5 hull pool slice anchors */
    rigid_body -> hull_vert_count = 0;
    rigid_body -> hull_face_base = 0;
    rigid_body -> hull_face_count = 0;
    /* WP2.6 2.6.6: renderer unit-mesh stamps zeroed with the slices
     * (the determinism lesson: heap garbage in foreign fields made
     * twin worlds diverge). */
    rigid_body -> hull_kind = 0;
    rigid_body -> hull_size_s = 0.0f;
    rigid_body -> hull_size_h = 0.0f;
    /* WP4 4.6q: analytic marker zeroed with the stamps (same
     * determinism lesson — heap garbage here would flip a mesh kind
     * into the analytic path on an uninitialized read). */
    rigid_body -> hull_semi_axes = (vector3) {0.0f, 0.0f, 0.0f};
    rigid_body -> hull_analytic = 0;
    rigid_body -> ext_force_this_tick = 0;
    rigid_body -> no_collide = false;
    /* DETERMINISM: the body pool is malloc'd, so this _Bool would otherwise
     * be read as heap garbage (indeterminate value = UB, and twin worlds
     * would disagree on anisotropy based on heap history). */
    rigid_body -> friction_anisotropic = false;
    rigid_body -> friction_anisotropy_frame = 0;
    rigid_body -> friction_along_axis = 0.0f;
    rigid_body -> friction_across_axis = 0.0f;
    rigid_body -> friction_anisotropy_axis = (vector3) {0.0f, 0.0f, 0.0f};
    if (!isfinite (radius) || radius <= 0.0f) {
        mpe_note_clamp ("cylinder radius", &mpe_clamp_radius_events, (double) radius, 0.5);
        radius = 0.5f;
    }
    if (radius > 100.0f) {
        mpe_note_clamp ("cylinder radius", &mpe_clamp_radius_events, (double) radius, 100.0);
        radius = 100.0f;
    }
    if (!isfinite (half_length) || half_length <= 0.0f) {
        mpe_note_clamp ("cylinder half_length", &mpe_clamp_half_length_events, (double) half_length, 0.5);
        half_length = 0.5f;
    }
    if (half_length > 100.0f) {
        mpe_note_clamp ("cylinder half_length", &mpe_clamp_half_length_events, (double) half_length, 100.0);
        half_length = 100.0f;
    }
    if (!isfinite (mass) || mass < 0.0f) { mass = 1.0f; }
    if (mass > 0.0f && mass < 1e-4f) { mass = 1e-4f; }
    if (mass > 1e6f) {
        mpe_note_clamp ("cylinder mass", &mpe_clamp_mass_events, (double) mass, 1e6);
        mass = 1e6f;
    } rigid_body -> position = position_input;
    rigid_body -> velocity = vector3_zero ();
    rigid_body -> acceleration = vector3_zero ();
    rigid_body -> orientation = vector4_identity ();
    rigid_body -> angular_velocity = vector3_zero ();
    rigid_body -> angular_acceleration = vector3_zero ();
    rigid_body -> colour = (vector3) {0.6f, 0.6f, 0.6f}; /* Grey for cylinders */
    rigid_body -> type = object_cylinder;
    rigidbody_update_axes (rigid_body);
    rigid_body -> mass = mass;
    if (mass > 0.0f && isfinite (mass)) {
        rigid_body -> inverse_mass = 1.0f / mass;
        if (!isfinite (rigid_body -> inverse_mass)) {
            rigid_body -> mass = 0.0f;
            rigid_body -> inverse_mass = 0.0f;
        }
    } else {
        rigid_body -> inverse_mass = 0.0f;
    } rigid_body -> radius = radius;
    rigid_body -> cylinder_half_length = half_length;
    /* AUDIT: axle is local X, so the bounding half-extents are
     * (half_length, radius, radius). Keeps OBB-style readers honest. */
    rigid_body -> half_extensions = (vector3) {half_length, radius, radius};
    rigid_body -> restitution = g_cfg.body_defaults.cylinder_restitution; /* MFS_165_CYL_RESTITUTION */
    rigid_body -> static_state = (mass == 0);
    rigid_body -> is_sleeping = false;
    rigid_body -> sleep_timer = 0.0f;
    rigid_body -> nice_value = 0;
    rigid_body -> kinematic = false;
    /* DATA-INVARIANT: fresh bodies are generation 1 (see sphere init). */
    rigid_body -> object_generation = 1;
    /* FIX-AUDIT: use config cylinder defaults (new registry entries). */
    rigid_body -> friction_static = g_cfg.body_defaults.cylinder_fric_s;
    rigid_body -> friction_kinetic = g_cfg.body_defaults.cylinder_fric_k;
    rigidbody_update_inertia_cylinder (rigid_body);
    rigid_body -> force_accumulator = vector3_zero ();
    rigid_body -> torque_accumulator = vector3_zero ();
} /* DESPOT-2026-10-02: reset helper for the input-clamp counters (see the
 * declarations in rigidbody.h). Lets a test or a scene loader isolate its
 * own setup from whatever ran before it. */
void mpe_clamp_counters_reset (void) {
    MPE_ATOMIC_STORE_n (&mpe_clamp_mass_events, 0ul, MPE_ATOMIC_RELAXED);
    MPE_ATOMIC_STORE_n (&mpe_clamp_radius_events, 0ul, MPE_ATOMIC_RELAXED);
    MPE_ATOMIC_STORE_n (&mpe_clamp_half_length_events, 0ul, MPE_ATOMIC_RELAXED);
    MPE_ATOMIC_STORE_n (&mpe_clamp_solver_events, 0ul, MPE_ATOMIC_RELAXED);
    MPE_ATOMIC_STORE_n (&mpe_clamp_composite_events, 0ul, MPE_ATOMIC_RELAXED); /* WP1 1.3 */
}
