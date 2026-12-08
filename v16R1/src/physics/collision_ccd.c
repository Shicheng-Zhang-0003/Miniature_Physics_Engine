/* GTK4-PREP: zero GUI headers in physics. */
#include "collision_mechanics.h"
#include "../core/physics_world.h"
#include "../core/rigidbody.h"
#include "../core/det_math.h"
#include "../config/mpe_config.h"
#include "../config/mpe_constants.h"
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include "collision_cylinder.h"
#include "broadphase.h"
#include <float.h>
#include "../core/simd_math.h"
/* DESPOT-2026-10-08 rotational CCD: worst obstacle tip speed in this tick.
 * DESPOT-2026-10-12 P6: this global was written then re-read in the same
 * call, which races when two worlds step on two threads (A writes, B
 * overwrites before A reads). The sweep below now uses the call-local
 * `obstacle_margin`; the global is retained only as last-tick telemetry for
 * debuggers and is never read by physics. */
float g_ccd_obstacle_margin = 0.0f;
static float ccd_support_depth (const rigidbody *body) {
    /* Lowest-point offset below the center along world -Y. */
    if (body -> type == object_sphere) { return body -> radius; }
    if (body -> type == object_custom) {
        /* The core's documented fallback geometry for custom shapes is a
         * bounding sphere until a CCD stage override is attached. */
        return body -> radius;
    }
    if (body -> type == object_cylinder) {
        float ay = body -> cached_axes [0].y;
        if (ay > 1.0f) { ay = 1.0f; }
        if (ay < -1.0f) { ay = -1.0f; }
        return body -> radius * sqrtf (fmaxf (0.0f, 1.0f - ay * ay)) + body -> cylinder_half_length * fabsf (ay);
    }
    vector3 down = {0.0f, -1.0f, 0.0f};
    return body -> half_extensions.x * fabsf (vector3_dot (body -> cached_axes [0], down)) +
           body -> half_extensions.y * fabsf (vector3_dot (body -> cached_axes [1], down)) +
           body -> half_extensions.z * fabsf (vector3_dot (body -> cached_axes [2], down));
}
static float ccd_min_thickness (const rigidbody *body) {
    if (body -> type == object_sphere) { return body -> radius; }
    if (body -> type == object_custom) { return body -> radius; }
    if (body -> type == object_cylinder) { return fminf (body -> radius, body -> cylinder_half_length); }
    return fminf (body -> half_extensions.x, fminf (body -> half_extensions.y, body -> half_extensions.z));
} /* MIG WP2.6 2.6.5: hull CCD support. Same reasoning as the composite
 * walk above: the body-level fields of a hull are its authored
 * covering sphere (radius = bounding circumradius), not its collision
 * surface — reading them as a box both overstates the lowest point and
 * discards the horizontal lever arm. ccd_support_depth/ccd_min_thickness
 * (no world parameter) get NO hull branch on purpose: without the world
 * the pool slice is unreadable, and the hull's zero half_extensions
 * make the body-level fallback return 0, which SKIPS the sweep rather
 * than fabricating one — the same degraded-but-safe posture a composite
 * gets when its part walk fails. */
static bool ccd_hull_support_point (const physics_world *world, const rigidbody *body, vector3 *out) {
    if ((!world) || (!body) || (!out) || (body -> type != object_hull)) { return false; }
    if (body -> hull_analytic) {
        /* MIG WP4 4.6q: the analytic ellipsoid's exact lowest surface
         * point along −ŷ (COM-relative, like the mesh walk below — the
         * caller adds the body position). The pool is not read. */
        const vector4 q = body -> orientation;
        if (!isfinite (q.w) || !isfinite (q.x) || !isfinite (q.y) || !isfinite (q.z)) { return false; }
        const vector3 ex = {1.0f, 0.0f, 0.0f}, ey = {0.0f, 1.0f, 0.0f}, ez = {0.0f, 0.0f, 1.0f};
        const vector3 c0 = vector4_rotate_to_vector3 (q, ex);
        const vector3 c1 = vector4_rotate_to_vector3 (q, ey);
        const vector3 c2 = vector4_rotate_to_vector3 (q, ez);
        const double semi [3] = {(double) body -> hull_semi_axes.x, (double) body -> hull_semi_axes.y,
                                 (double) body -> hull_semi_axes.z};
        const double col [3][3] = {{c0.x, c0.y, c0.z}, {c1.x, c1.y, c1.z}, {c2.x, c2.y, c2.z}};
        double denom = 0.0, t [3];
        for (int i = 0; i < 3; i++) {
            const double w = -col [i][1]; /* (−ŷ)·column_i */
            t [i] = semi [i] * semi [i] * w;
            denom += semi [i] * semi [i] * w * w;
        }
        denom = sqrt (denom);
        if (!isfinite (denom) || denom <= 0.0) { return false; }
        out -> x = (float) ((t [0] * col [0][0] + t [1] * col [1][0] + t [2] * col [2][0]) / denom);
        out -> y = (float) ((t [0] * col [0][1] + t [1] * col [1][1] + t [2] * col [2][1]) / denom);
        out -> z = (float) ((t [0] * col [0][2] + t [1] * col [1][2] + t [2] * col [2][2]) / denom);
        return true;
    }
    if ((body -> hull_vert_base < 0) || (body -> hull_vert_count <= 0)) { return false; }
    if ((long) body -> hull_vert_base + (long) body -> hull_vert_count > (long) world -> hull_vert_count) { return false; }
    const vector4 q = body -> orientation;
    bool found = false;
    float lowest_y = 0.0f;
    vector3 lowest = vector3_zero ();
    for (int i = 0; i < body -> hull_vert_count; i++) {
        const mig_hull_point *v = &world -> hull_verts [body -> hull_vert_base + i];
        vector3 p = vector4_rotate_to_vector3 (q, (vector3) {(float) v -> x, (float) v -> y, (float) v -> z});
        if ((!isfinite (p.x)) || (!isfinite (p.y)) || (!isfinite (p.z))) { continue; }
        if ((!found) || (p.y < lowest_y)) {
            lowest_y = p.y;
            lowest = p;
            found = true;
        }
    }
    if (!found) { return false; }
    *out = lowest;
    return true;
} static float ccd_hull_min_thickness (const physics_world *world, const rigidbody *body) {
    /* Smallest COM-local AABB extent: an honest lower size bound for the
     * catalog shapes (prism: its height axis; pyramids: similar). */
    if ((!world) || (!body) || (body -> type != object_hull)) { return 0.0f; }
    if (body -> hull_analytic) {
        /* MIG WP4 4.6q: the ellipsoid's COM-local AABB is
         * (2a, 2b, 2c) — the same smallest-extent semantics as the mesh
         * walk below, no pool read. */
        const float ax = 2.0f * body -> hull_semi_axes.x;
        const float ay = 2.0f * body -> hull_semi_axes.y;
        const float az = 2.0f * body -> hull_semi_axes.z;
        if ((!isfinite (ax)) || (!isfinite (ay)) || (!isfinite (az))) { return 0.0f; }
        return fminf (ax, fminf (ay, az));
    }
    if ((body -> hull_vert_base < 0) || (body -> hull_vert_count <= 0)) { return 0.0f; }
    if ((long) body -> hull_vert_base + (long) body -> hull_vert_count > (long) world -> hull_vert_count) { return 0.0f; }
    float minx = FLT_MAX, maxx = -FLT_MAX;
    float miny = FLT_MAX, maxy = -FLT_MAX;
    float minz = FLT_MAX, maxz = -FLT_MAX;
    for (int i = 0; i < body -> hull_vert_count; i++) {
        const mig_hull_point *v = &world -> hull_verts [body -> hull_vert_base + i];
        const float x = (float) v -> x, y = (float) v -> y, z = (float) v -> z;
        if (x < minx) { minx = x; } if (x > maxx) { maxx = x; }
        if (y < miny) { miny = y; } if (y > maxy) { maxy = y; }
        if (z < minz) { minz = z; } if (z > maxz) { maxz = z; }
    }
    if ((minx > maxx) || (miny > maxy) || (minz > maxz)) { return 0.0f; }
    return fminf (maxx - minx, fminf (maxy - miny, maxz - minz));
} /* MIG WP2 2.6: composite floor support. The body-level fields of a
 * composite are its authored covering sphere (bound), not its collision
 * surface: reading them as a box both overstates the lowest point and
 * discards the horizontal lever arm, so a tumbling assembly is clamped
 * late (or not at all when the conservative depth makes it look already
 * resting). These helpers walk the active part slice and return the true
 * tick-start support point in parent-COM-relative coordinates. Volume
 * sweeps deliberately keep using broadphase_bounding_radius: per-part
 * swept volumes are not a WP2.6 deliverable. */
static const composite_part *ccd_composite_part_at (const physics_world *world,
                                                    const rigidbody *body, int slot) {
    if ((!world) || (!body) || (body -> type != object_composite)) { return NULL; }
    if ((body -> part_base < 0) || (body -> composite_part_count < 0)) { return NULL; }
    if ((slot < 0) || (slot >= body -> composite_part_count)) { return NULL; }
    long index = (long) body -> part_base + (long) slot;
    if ((index < 0) || (index >= (long) world -> composite_part_count)) { return NULL; }
    return &world -> composite_parts [index];
} static float ccd_down_sign (float y) {
    if (y > 0.0f) { return 1.0f; }
    if (y < 0.0f) { return -1.0f; }
    return 0.0f;
} /* Support point of one part in world -Y, relative to the part centre.
 * Sphere: bottom point. Cube: the corner selected by the world-down
 * direction on each body axis. Cylinder (axle local X): cap term
 * -h*sign(axis.y)*axis plus the radial barrel term. */
static bool ccd_part_support_down (const rigidbody *parent, const composite_part *part, vector3 *out) {
    if ((!parent) || (!part) || (!out)) { return false; }
    if (part -> type == object_sphere) {
        float r = part -> radius;
        if ((!isfinite (r)) || (!(r > 0.0f))) { return false; }
        *out = (vector3) {0.0f, -r, 0.0f};
        return true;
    }
    vector4 q = vector4_normalisation (
        vector4_multiplication (parent -> orientation, part -> local_orientation));
    math3 rotation = vector4_to_math3 (q);
    vector3 axis_x = {rotation.matrix [0][0], rotation.matrix [1][0], rotation.matrix [2][0]};
    vector3 axis_y = {rotation.matrix [0][1], rotation.matrix [1][1], rotation.matrix [2][1]};
    vector3 axis_z = {rotation.matrix [0][2], rotation.matrix [1][2], rotation.matrix [2][2]};
    if (part -> type == object_cube) {
        vector3 h = part -> half_extensions;
        if ((!isfinite (h.x)) || (!isfinite (h.y)) || (!isfinite (h.z)) ||
            (!(h.x > 0.0f)) || (!(h.y > 0.0f)) || (!(h.z > 0.0f))) {
            return false;
        } *out = simd_add (
            simd_add (simd_scale (axis_x, -ccd_down_sign (axis_x.y) * h.x),
                      simd_scale (axis_y, -ccd_down_sign (axis_y.y) * h.y)),
            simd_scale (axis_z, -ccd_down_sign (axis_z.y) * h.z));
        return isfinite (out -> x) && isfinite (out -> y) && isfinite (out -> z);
    }
    if (part -> type == object_cylinder) {
        float r = part -> radius;
        float h = part -> cylinder_half_length;
        if ((!isfinite (r)) || (!isfinite (h)) || (!(r > 0.0f)) || (!(h > 0.0f))) { return false; }
        float axis_len = vector3_length (axis_x);
        if ((!isfinite (axis_len)) || (!(axis_len > 1e-6f))) { return false; }
        vector3 axis = simd_scale (axis_x, 1.0f / axis_len);
        float ay = axis.y;
        if (ay > 1.0f) { ay = 1.0f; }
        if (ay < -1.0f) { ay = -1.0f; }
        vector3 down = {0.0f, -1.0f, 0.0f};
        /* radial = down - axis*(down.axis) = down + ay*axis */
        vector3 radial = simd_add (down, simd_scale (axis, ay));
        float radial_len = vector3_length (radial);
        vector3 side = vector3_zero ();
        if (radial_len > 1e-6f) { side = simd_scale (radial, r / radial_len); }
        vector3 caps = simd_scale (axis, -h * ccd_down_sign (ay));
        *out = simd_add (caps, side);
        return isfinite (out -> x) && isfinite (out -> y) && isfinite (out -> z);
    }
    return false;
} static bool ccd_composite_support_point (const physics_world *world, const rigidbody *body,
                                          vector3 *r_lowest_out) {
    if ((!world) || (!body) || (!r_lowest_out) || (body -> type != object_composite)) { return false; }
    bool found = false;
    float lowest_y = 0.0f;
    vector3 lowest = vector3_zero ();
    for (int slot = 0; slot < body -> composite_part_count; slot++) {
        const composite_part *part = ccd_composite_part_at (world, body, slot);
        /* WP7 7.0b: void parts project no support — the CCD sweeps the
         * MATERIAL surface only (the cavity interior is unreachable). */
        if ((!part) || (!part -> active) || (part -> is_void)) { continue; }
        vector3 support;
        if (!ccd_part_support_down (body, part, &support)) { continue; }
        vector3 center = vector4_rotate_to_vector3 (body -> orientation, part -> local_position);
        vector3 point = simd_add (center, support);
        if ((!isfinite (point.x)) || (!isfinite (point.y)) || (!isfinite (point.z))) { continue; }
        if ((!found) || (point.y < lowest_y)) {
            lowest_y = point.y;
            lowest = point;
            found = true;
        }
    }
    if (!found) { return false; }
    *r_lowest_out = lowest;
    return true;
} static float ccd_part_min_thickness (const composite_part *part) {
    if (!part) { return 0.0f; }
    if (part -> type == object_sphere) { return part -> radius; }
    if (part -> type == object_cylinder) {
        return fminf (part -> radius, part -> cylinder_half_length);
    }
    if (part -> type == object_cube) {
        return fminf (part -> half_extensions.x,
                      fminf (part -> half_extensions.y, part -> half_extensions.z));
    }
    return 0.0f;
} static float ccd_min_thickness_world (const physics_world *world, const rigidbody *body) {
    /* MIG WP2.6 2.6.5: hull branch before the composite guard. */
    if ((body) && (body -> type == object_hull)) {
        float t = ccd_hull_min_thickness (world, body);
        return ((t > 0.0f) && isfinite (t)) ? t : ccd_min_thickness (body);
    }
    if ((!world) || (!body) || (body -> type != object_composite)) { return ccd_min_thickness (body); }
    bool found = false;
    float best = FLT_MAX;
    for (int slot = 0; slot < body -> composite_part_count; slot++) {
        const composite_part *part = ccd_composite_part_at (world, body, slot);
        if ((!part) || (!part -> active)) { continue; }
        float thickness = ccd_part_min_thickness (part);
        if (isfinite (thickness) && (thickness > 0.0f) && (thickness < best)) {
            best = thickness;
            found = true;
        }
    }
    return found ? best : ccd_min_thickness (body);
} /* Earliest positive time at which |dp + dv*t| reaches radius. Compute the
 * quadratic in double and use the cancellation-resistant q formulation; the
 * direct (-b-sqrt(D))/(2a) root loses the near root for distant/high-speed
 * pairs and can silently miss a real sweep. */
static float ccd_sphere_sweep_toi (vector3 dp, vector3 dv, float radius, float dt) {
    if (!isfinite (dp.x) || !isfinite (dp.y) || !isfinite (dp.z) || !isfinite (dv.x) || !isfinite (dv.y) ||
        !isfinite (dv.z) || !isfinite (radius) || !(radius > 0.0f) || !isfinite (dt) || !(dt > 0.0f)) {
        return -1.0f;
    } double dx = (double) dp.x, dy = (double) dp.y, dz = (double) dp.z;
    double vx = (double) dv.x, vy = (double) dv.y, vz = (double) dv.z;
    double r = (double) radius;
    double a = vx * vx + vy * vy + vz * vz;
    double c = dx * dx + dy * dy + dz * dz - r * r;
    if (!(a > 0.0) || !(c > 0.0)) {
        return -1.0f; /* no relative motion, or already overlapping */
    } double b = 2.0 * (dx * vx + dy * vy + dz * vz);
    /* DESPOT-2026-10-01: fma(b,b,-4*a*c) is a libm/hardware-FMA op, not an
     * IEEE-exact +,-,*,/,sqrt sequence. Cross-target contraction differs,
     * so the TOI clamp/no-clamp bifurcation desyncs. Plain double mults
     * are bit-identical under -ffp-contract=off (see det_math.h). */
    double discriminant = b * b - 4.0 * a * c;
    if (!(discriminant >= 0.0)) { return -1.0f; }
    double root = sqrt (discriminant);
    double q = -0.5 * (b + copysign (root, b));
    double t0, t1;
    if (q == 0.0) { t0 = t1 = -b / (2.0 * a); } else {
        t0 = q / a;
        t1 = c / q;
    } double toi = INFINITY;
    if (t0 > 0.0 && t0 < toi)
        toi = t0;
    if (t1 > 0.0 && t1 < toi)
        toi = t1;
    if (!(toi < (double) dt)) { return -1.0f; }
    return (float) toi;
}
/* Opt-in conservative rotation-only guard. A zero-linear-velocity body has
 * no sphere-sweep root even when its own spin sweeps a surface through an
 * obstacle. `tip = |ω|·bounding_radius·dt` is the maximum surface travel in
 * one tick; if the true gap is smaller, an early clamp at gap/tip is a
 * conservative (never late) bound. Default-off keeps shipped TOIs pinned. */
static float ccd_tip_travel (const rigidbody *b, float dt) {
    if ((!b) || (!(dt > 0.0f))) { return 0.0f; }
    float w = vector3_length (b -> angular_velocity);
    float r = broadphase_bounding_radius ((rigidbody *) b);
    if ((!isfinite (w)) || (!isfinite (r)) || (w <= 0.0f) || (r <= 0.0f)) { return 0.0f; }
    return w * r * dt;
}
static bool ccd_rotation_gap_toi (vector3 dp, float radius, float tip, float dt, float *toi_out) {
    if ((tip <= 0.0f) || (!isfinite (tip)) || (!toi_out)) { return false; }
    float gap = vector3_length (dp) - radius;
    if (!(gap > 0.0f) || !(gap < tip)) { return false; }
    float t = dt * (gap / tip);
    if (!(t > 0.0f) || !(t < dt)) { return false; }
    *toi_out = t;
    return true;
}
/* Phase 1 of the symmetric two-phase CCD sweep: pure time-of-impact search
 * over bodies [start, end). Reads every body's tick-start pose and velocity;
 * writes ONLY its own output slots (best_tois_out, hit_flags_out). No body
 * is modified, so disjoint ranges are trivially thread-safe AND every TOI is
 * computed against one identical snapshot: whether some body is clamped
 * later can never change another body's TOI. This is what makes two bodies
 * closing on each other both stop exactly at contact instead of the
 * first-clamped body hiding the second's TOI from an interleaved pass.
 * Returns the number of hits recorded. */
static int ccd_toi_range_internal (const physics_world *world, rigidbody *bodies, int body_count,
                                   int start, int end, float dt, const mpe_config_t *C,
                                   float *best_tois_out, unsigned char *hit_flags_out) {
    if ((!bodies) || (body_count <= 0) || (start < 0) || (end > body_count) || (start >= end) ||
        (!(dt > 0.0f)) || !isfinite (dt) || !C || !best_tois_out || !hit_flags_out) {
        return 0;
    }
    int hits = 0;
    for (int i = start; i < end; i++) {
        best_tois_out [i] = dt;
        hit_flags_out [i] = 0;
        rigidbody *mover = &bodies [i];
        if ((mover -> static_state) || (mover -> is_sleeping) || (mover -> no_collide)) { continue; }
        /* Per-pair margin: a body's CCD sweep is driven by ITS OWN motion
         * (linear + tip speed), not by a global max over all bodies. A global
         * margin perturbs pairs that never touch an obstacle (tank pivots,
         * odometry yaw) by adding unrelated bodies' tip speeds to every sweep.
         * Per-pair: each colliding pair contributes only its own tip speed,
         * computed inside the volume loop below. Fast-blade rotation-only
         * tunneling remains a documented limitation (substep or external
         * tip-speed bounding required). */
        float lin_speed = vector3_length (mover -> velocity);
        float ang_speed = vector3_length (mover -> angular_velocity);
        float bound_r = broadphase_bounding_radius (mover);
        if ((!isfinite (bound_r)) || (bound_r < 0.0f)) { bound_r = 0.0f; }
        const bool rotation_guard = C -> solver.ccd_rotation_guard ? true : false;
        const float mover_tip = rotation_guard ? ccd_tip_travel (mover, dt) : 0.0f;
        float sweep_speed = lin_speed + ang_speed * bound_r;
        if (sweep_speed <= 0.0001f) { continue; }
        float thickness = ccd_min_thickness_world (world, mover);
        if ((thickness <= 0.0f) || (!isfinite (thickness))) { continue; }
        float displacement = sweep_speed * dt;
        bool do_volumes = displacement > fminf (thickness, 0.2f);
        if ((displacement <= C -> solver.penetration_slop) && (!do_volumes)) {
            continue; /* discrete sampling suffices */
        } float best_toi = dt;
        bool hit = false;
        /* 1. Floor plane y = 0. */
        vector3 r_lowest = {0.0f, 0.0f, 0.0f};
        float lowest = 0.0f;
        if ((mover -> type == object_composite) && world &&
            ccd_composite_support_point (world, mover, &r_lowest)) {
            /* WP2 2.6: the actual lowest part point, with its horizontal
             * lever arm for the angular term below. */
            lowest = mover -> position.y + r_lowest.y;
        } else if ((mover -> type == object_hull) && world &&
                   ccd_hull_support_point (world, mover, &r_lowest)) {
            /* WP2.6 2.6.5: the actual lowest COM-rotated vertex, with the
             * same lever-arm benefit. */
            lowest = mover -> position.y + r_lowest.y;
        } else {
            float r_lowest_y = ccd_support_depth (mover);
            r_lowest = (vector3) {0.0f, -r_lowest_y, 0.0f};
            lowest = mover -> position.y - r_lowest_y;
        }
        /* DESPOT-2026-10-21 (RESTING-GATE): a body already resting inside the
         * solver's penetration-slop band is IN contact with the floor, not
         * about to tunnel through it. Its gravity root here is not a real
         * impact but a VIRTUAL BOUNCE: for the robot's preloaded wheels
         * (2 mm press, lowest = -0.0013 m) the quadratic gives toi ~ 0.0163
         * s every tick while rolling awake, so every loaded wheel sat
         * permanently in the clamped set, collected an upward restitution
         * velocity each tick (the y-root flips vy positive), and the
         * revolute joints fought back with per-tick impulses — at cruise
         * the bounce/stall loop destabilised the whole robot (measured:
         * tank cruise collapse at tick ~471, chvy -0.5..-0.8 sawtoothing,
         * wheels buried 2 cm, solver dumping ±30 rad/s per tick into the
         * spin DOF against a positive torque accumulator). The contact
         * solver owns bodies inside the slop band (that is exactly what
         * it is for); the sweep now defers to it instead of manufacturing
         * a bounce. Falling bodies (lowest > slop) are unaffected — their
         * toi computation is unchanged. */
        if (lowest <= C -> solver.penetration_slop) {
            if (do_volumes) { /* volumes still swept: resting bodies can
                               still tunnel sideways into obstacles */ }
            else { continue; }
        } else {
        vector3 w_cross_rlow = vector3_cross (mover -> angular_velocity, r_lowest);
        float v0 = mover -> velocity.y + w_cross_rlow.y;
        {
            float gravity = C -> world.gravity;
            float y0 = lowest;
            float a_lin = 0.5f * gravity;
            if (fabsf (a_lin) < 1e-9f) {
                if (fabsf (v0) > 1e-9f) {
                    float toi = y0 / -v0;
                    if ((toi > 0.0f) && (toi < best_toi)) {
                        best_toi = toi;
                        hit = true;
                    }
                }
            } else {
                double a = 0.5 * (double) gravity;
                double b = (double) v0;
                double c = (double) y0;
                double disc = b * b - 4.0 * a * c;
                if (disc >= 0.0) {
                    double sqrt_disc = sqrt (disc);
                    double denom = 2.0 * a;
                    if (fabs (denom) > 1e-18) {
                        double t1 = (-b - sqrt_disc) / denom;
                        double t2 = (-b + sqrt_disc) / denom;
                        double toi = 1e30;
                        if (t1 > 0.0) { toi = t1; }
                        if (t2 > 0.0 && t2 < toi) { toi = t2; }
                        if (toi > 0.0 && toi < (double) best_toi) {
                            best_toi = (float) toi;
                            hit = true;
                        }
                    }
                }
            }
        }
        }
        /* 2. Volumes. */
        if (do_volumes) {
            for (int j = 0; j < body_count; j++) {
                if (j == i) { continue; }
                rigidbody *other = &bodies [j];
                if (other -> no_collide) { continue; }
                vector3 other_v = ((other -> static_state) || (other -> is_sleeping)) ? vector3_zero () : other -> velocity;
                if ((other -> type == object_sphere) || (other -> type == object_custom) ||
                    (other -> type == object_composite)) {
                    vector3 dp = simd_sub (other -> position, mover -> position);
                    vector3 dv = simd_sub (other_v, mover -> velocity);
                    float mover_radius =
                        (mover -> type == object_sphere) ? mover -> radius : broadphase_bounding_radius (mover);
                    float other_radius =
                        (other -> type == object_sphere) ? other -> radius : broadphase_bounding_radius (other);
                    float radius_sum = mover_radius + other_radius;
                    float toi = ccd_sphere_sweep_toi (dp, dv, radius_sum, dt);
                    if ((toi > 0.0f) && (toi < best_toi)) {
                        best_toi = toi;
                        hit = true;
                    }
                    if (rotation_guard) {
                        float rot_toi;
                        if (ccd_rotation_gap_toi (dp, radius_sum, mover_tip + ccd_tip_travel (other, dt), dt, &rot_toi) &&
                            (rot_toi < best_toi)) {
                            best_toi = rot_toi;
                            hit = true;
                        }
                    }
                } else if (other -> type == object_cylinder) {
                    if (mover -> type == object_sphere) {
                        vector3 ax = other -> cached_axes [0];
                        float ax_len = vector3_length (ax);
                        if (ax_len < 1e-6f) {
                            ax = (vector3) {1.0f, 0.0f, 0.0f};
                        } else {
                            ax = simd_scale (ax, 1.0f / ax_len);
                        } float h = other -> cylinder_half_length;
                        float r_cyl = other -> radius;
                        float r_sph = mover -> radius;
                        float rr = r_cyl + r_sph;
                        vector3 ep1 = simd_add (other -> position, simd_scale (ax, -h));
                        vector3 ep2 = simd_add (other -> position, simd_scale (ax, h));
                        vector3 dp1 = simd_sub (ep1, mover -> position);
                        vector3 dp2 = simd_sub (ep2, mover -> position);
                        vector3 dv = simd_sub (other_v, mover -> velocity);
                        float best_cyl_toi = dt;
                        for (int ep = 0; ep < 2; ep++) {
                            vector3 dp = (ep == 0) ? dp1 : dp2;
                            float toi = ccd_sphere_sweep_toi (dp, dv, rr, dt);
                            if ((toi > 0.0f) && (toi < best_cyl_toi)) { best_cyl_toi = toi; }
                        }
                        float dv_ax = vector3_dot (dv, ax);
                        vector3 dv_perp = simd_sub (dv, simd_scale (ax, dv_ax));
                        float dv_perp_len_sq = vector3_length_squared (dv_perp);
                        if (dv_perp_len_sq > 1e-12f) {
                            vector3 dp_mid = simd_sub (other -> position, mover -> position);
                            float dp_ax = vector3_dot (dp_mid, ax);
                            vector3 dp_perp_local = simd_sub (dp_mid, simd_scale (ax, dp_ax));
                            {
                                float toi = ccd_sphere_sweep_toi (dp_perp_local, dv_perp, rr, dt);
                                if ((toi > 0.0f) && (toi < best_cyl_toi)) {
                                    vector3 rel_pos = simd_add (dp_mid, simd_scale (dv, toi));
                                    float rel_ax = vector3_dot (rel_pos, ax);
                                    if (fabsf (rel_ax) <= h) { best_cyl_toi = toi; }
                                }
                            }
                        }
                        if ((best_cyl_toi > 0.0f) && (best_cyl_toi < best_toi)) {
                            best_toi = best_cyl_toi;
                            hit = true;
                        }
                        if (rotation_guard) {
                            float rot_toi;
                            if (ccd_rotation_gap_toi (simd_sub (other -> position, mover -> position), rr,
                                                      mover_tip + ccd_tip_travel (other, dt), dt, &rot_toi) &&
                                (rot_toi < best_toi)) {
                                best_toi = rot_toi;
                                hit = true;
                            }
                        }
                    } else {
                        /* Cylinder vs cylinder: bounding-sphere conservative. */
                        vector3 dp = simd_sub (other -> position, mover -> position);
                        vector3 dv = simd_sub (other_v, mover -> velocity);
                        float mover_radius = broadphase_bounding_radius (mover);
                        float other_radius = broadphase_bounding_radius (other);
                        float radius_sum = mover_radius + other_radius;
                        float toi = ccd_sphere_sweep_toi (dp, dv, radius_sum, dt);
                        if ((toi > 0.0f) && (toi < best_toi)) {
                            best_toi = toi;
                            hit = true;
                        }
                        if (rotation_guard) {
                            float rot_toi;
                            if (ccd_rotation_gap_toi (dp, radius_sum, mover_tip + ccd_tip_travel (other, dt), dt,
                                                      &rot_toi) &&
                                (rot_toi < best_toi)) {
                                best_toi = rot_toi;
                                hit = true;
                            }
                        }
                    }
                } else if (other -> type == object_cube) {
                    vector3 rel = simd_sub (mover -> position, other -> position);
                    vector3 rel_v = simd_sub (mover -> velocity, other_v);
                    vector3 ax0 = other -> cached_axes [0];
                    vector3 ax1 = other -> cached_axes [1];
                    vector3 ax2 = other -> cached_axes [2];
                    float sr = (mover -> type == object_sphere) ? mover -> radius : broadphase_bounding_radius (mover);
                    float pl [3] = {vector3_dot (rel, ax0), vector3_dot (rel, ax1), vector3_dot (rel, ax2)};
                    float vl [3] = {vector3_dot (rel_v, ax0), vector3_dot (rel_v, ax1), vector3_dot (rel_v, ax2)};
                    float ex [3] = {other -> half_extensions.x + sr, other -> half_extensions.y + sr,
                                   other -> half_extensions.z + sr};
                    float tmin = 0.0f, tmax = dt;
                    bool miss = false;
                    for (int a3 = 0; a3 < 3; a3++) {
                        float p = pl [a3], v = vl [a3], e = ex [a3];
                        if (fabsf (v) < 1e-9f) {
                            if ((p < -e) || (p > e)) { miss = true; break; }
                        } else {
                            float t1 = (-e - p) / v;
                            float t2 = (e - p) / v;
                            if (t1 > t2) { float tmp = t1; t1 = t2; t2 = tmp; }
                            if (t1 > tmin) { tmin = t1; }
                            if (t2 < tmax) { tmax = t2; }
                            if (tmin > tmax) { miss = true; break; }
                        }
                    }
                    if ((!miss) && (tmin > 0.0f) && (tmin < best_toi)) {
                        best_toi = tmin;
                        hit = true;
                    }
                    if (rotation_guard) {
                        /* Conservative bounding-sphere gap to the box; the
                         * slab sweep above remains the exact linear path. */
                        float rot_toi;
                        if (ccd_rotation_gap_toi (rel, broadphase_bounding_radius (other) + sr,
                                                  mover_tip + ccd_tip_travel (other, dt), dt, &rot_toi) &&
                            (rot_toi < best_toi)) {
                            best_toi = rot_toi;
                            hit = true;
                        }
                    }
                }
            }
        } /* do_volumes */
        /* Record only (no move yet — symmetric two-phase). */
        if (hit && best_toi < dt && best_toi > 0.0f) {
            best_tois_out [i] = best_toi;
            hit_flags_out [i] = 1;
            hits++;
        }
    }
    return hits;
}
int collision_ccd_toi_range (rigidbody *bodies, int body_count, int start, int end,
                             float dt, const mpe_config_t *C,
                             float *best_tois_out, unsigned char *hit_flags_out) {
    return ccd_toi_range_internal (NULL, bodies, body_count, start, end, dt, C,
                                   best_tois_out, hit_flags_out);
}
int collision_ccd_toi_range_world (const struct physics_world *world, int start, int end,
                                   float dt, const mpe_config_t *C,
                                   float *best_tois_out, unsigned char *hit_flags_out) {
    if ((!world) || (!world -> bodies) || (world -> body_count <= 0)) { return 0; }
    return ccd_toi_range_internal (world, world -> bodies, world -> body_count, start, end, dt, C,
                                   best_tois_out, hit_flags_out);
}
/* Phase 2 of the symmetric two-phase CCD sweep: apply the recorded TOI
 * clamp for bodies [start, end). MUST run only after phase 1 completed for
 * the WHOLE body set (barrier): the TOIs were computed from tick-start
 * poses and the mover's tick-start velocity is used here. Reads only its
 * own recorded slots; writes only its own body pose/velocity/axes.
 * Initialises time_remaining_out to dt for every body in range. Returns
 * the number of bodies clamped. */
int collision_ccd_apply_range (rigidbody *bodies, int body_count, int start, int end,
                               float dt, const mpe_config_t *C,
                               float *time_remaining_out, const float *best_tois_in,
                               const unsigned char *hit_flags_in) {
    if ((!bodies) || (body_count <= 0) || (start < 0) || (end > body_count) || (start >= end) ||
        (!(dt > 0.0f)) || !isfinite (dt) || !C || !best_tois_in || !hit_flags_in) {
        return 0;
    }
    int clamped = 0;
    for (int i = start; i < end; i++) {
        if (time_remaining_out) { time_remaining_out [i] = dt; }
        if (!hit_flags_in [i]) { continue; }
        rigidbody *mover = &bodies [i];
        if ((mover -> static_state) || (mover -> is_sleeping) || (mover -> no_collide)) { continue; }
        {
            float toi = best_tois_in [i];
            if (!(toi > 0.0f) || !(toi < dt)) { continue; }
            vector3 v_pre = mover -> velocity;
            if (!isfinite (v_pre.x) || !isfinite (v_pre.y) || !isfinite (v_pre.z)) { continue; }
            float drag_c = C -> world.drag;
            float grav_c = C -> world.gravity;
            if (!isfinite (drag_c) || drag_c <= 0.0f) { drag_c = 1.0f; }
            if (drag_c > 1.0f) { drag_c = 1.0f; }
            if (!isfinite (grav_c)) { grav_c = 0.0f; }
            double cdr = (drag_c >= 1.0f - 1e-6f) ? 0.0 : -det_ln_pos ((double) drag_c);
            double e_toi, a_pos, g_pos, v_toi_k;
            if (cdr == 0.0) {
                double t = (double) toi;
                e_toi = 1.0;
                a_pos = t;
                g_pos = 0.5 * t * t;
                v_toi_k = t;
            } else {
                double cdt = cdr * (double) toi;
                double e;
                if (cdt < 1e-4) { e = 1.0 - cdt + 0.5 * cdt * cdt - cdt * cdt * cdt / 6.0; } else {
                    e = det_exp_small (-cdt);
                } e_toi = e;
                a_pos = (1.0 - e) / cdr;
                g_pos = (double) toi / cdr - (1.0 - e) / (cdr * cdr);
                v_toi_k = (1.0 - e) / cdr;
            }
            vector3 grav_vec = {0.0f, grav_c, 0.0f};
            mover -> position =
                simd_add (mover -> position, simd_add (simd_scale (v_pre, (float) a_pos),
                                                                      simd_scale (grav_vec, (float) g_pos)));
            mover -> velocity =
                simd_add (simd_scale (v_pre, (float) e_toi), simd_scale (grav_vec, (float) v_toi_k));
            float spin = vector3_length (mover -> angular_velocity);
            if (spin > 1e-6f && isfinite (spin)) {
                double half = 0.5 * (double) spin * (double) toi;
                double s = det_sin (half);
                double c = det_cos (half);
                double inv = 1.0 / (double) spin;
                vector4 rotor = {(float) c, (float) (mover -> angular_velocity.x * inv * s),
                                 (float) (mover -> angular_velocity.y * inv * s),
                                 (float) (mover -> angular_velocity.z * inv * s)};
                mover -> orientation = vector4_normalisation (vector4_multiplication (rotor, mover -> orientation));
            } rigidbody_wake (mover);
            rigidbody_update_axes (mover);
            clamped++;
            if (time_remaining_out) {
                float rem = dt - toi;
                time_remaining_out [i] = (rem > 0.0f) ? rem : 0.0f;
            }
        }
    }
    return clamped;
}
/* Single-range compatibility sweep (two-phase within the range). NOT safe
 * to call concurrently on another range: this range's phase 2 writes would
 * race the other range's phase 1 reads. The multicore path calls
 * collision_ccd_toi_range for every range, barrier, then
 * collision_ccd_apply_range for every range. */
int collision_ccd_sweep_clamp_range (rigidbody *bodies, int body_count, int start, int end,
                                     float dt, const mpe_config_t *C,
                                     bool record_remainder,
                                     float *time_remaining_out, float *best_tois_out,
                                     unsigned char *hit_flags_out) {
    if ((!bodies) || (body_count <= 0) || (start < 0) || (end > body_count) || (start >= end) ||
        (!(dt > 0.0f)) || !isfinite (dt) || !best_tois_out || !hit_flags_out) {
        return 0;
    }
    if (!C) { C = &g_cfg; }
    collision_ccd_toi_range (bodies, body_count, start, end, dt, C, best_tois_out, hit_flags_out);
    /* record_remainder controls caller-visible output only, never whether the
     * documented sweep-clamp actually applies its clamps. */
    float *remainder_out = time_remaining_out;
    bool remainder_heap = false;
    if (!record_remainder || !remainder_out) {
        remainder_out = (float *) malloc ((size_t) body_count * sizeof (float));
        if (!remainder_out) { return 0; }
        remainder_heap = true;
    }
    int clamped = collision_ccd_apply_range (bodies, body_count, start, end, dt, C, remainder_out,
                                             best_tois_out, hit_flags_out);
    if (remainder_heap) { free (remainder_out); }
    return clamped;
}
static int ccd_sweep_clamp_full_impl (const physics_world *world, rigidbody *bodies, int body_count,
                                      float dt, float *time_remaining_out, const mpe_config_t *cfg,
                                      float *best_tois_out, unsigned char *hit_flags_out) {
    if ((!bodies) || (body_count <= 0) || (!(dt > 0.0f)) || !isfinite (dt)) { return 0; }
    /* Contract (collision_mechanics.h:330-342): NULL cfg means global config.
     * The old early rejection made the documented 3-argument API a no-op. */
    if (!cfg) { cfg = &g_cfg; }
    /* Remainder bookkeeping is internal, not an opt-in for clamping. Callers
     * that do not request it get a heap scratch array for this tick. */
    float *remainder_out = time_remaining_out;
    bool remainder_heap = false;
    if (!remainder_out) {
        remainder_out = (float *) malloc ((size_t) body_count * sizeof (float));
        if (!remainder_out) { return 0; }
        remainder_heap = true;
    }
    for (int k = 0; k < body_count; k++) { remainder_out [k] = dt; }
    /* No global obstacle margin: each body's CCD sweep uses only its own
     * motion (linear + tip speed). A global max tip speed over all bodies
     * perturbed pairs that never touch an obstacle (tank pivots, odometry
     * yaw). Fast-blade rotation-only tunneling remains a documented
     * limitation (substep or external tip-speed bounding required).
     * g_ccd_obstacle_margin is retained as zeroed telemetry only. */
    g_ccd_obstacle_margin = 0.0f;
    /* Scratch arrays: caller-provided or heap. */
    bool use_heap = false;
    float *best_tois = best_tois_out;
    unsigned char *hit_flags = hit_flags_out;
    if (!best_tois || !hit_flags) {
        use_heap = true;
        best_tois = (float *) malloc ((size_t) body_count * sizeof (float));
        hit_flags = (unsigned char *) malloc ((size_t) body_count * sizeof (unsigned char));
        if (!best_tois || !hit_flags) {
            free (best_tois);
            free (hit_flags);
            if (remainder_heap) { free (remainder_out); }
            return 0;
        }
    }
    /* Two-phase over the full body set: every TOI is computed against the
     * tick-start snapshot (phase 1), then every clamp is applied (phase 2).
     * Symmetric pairs (two bodies closing on each other) both stop exactly
     * at contact instead of the first-clamped body hiding the second's TOI
     * from an interleaved pass. */
    ccd_toi_range_internal (world, bodies, body_count, 0, body_count, dt, cfg, best_tois, hit_flags);
    int clamped = collision_ccd_apply_range (bodies, body_count, 0, body_count, dt, cfg,
                                             remainder_out, best_tois, hit_flags);
    if (use_heap) {
        free (best_tois);
        free (hit_flags);
    }
    if (remainder_heap) { free (remainder_out); }
    return clamped;
}
int collision_ccd_sweep_clamp_full (rigidbody *bodies, int body_count, float dt, float *time_remaining_out,
                                    const mpe_config_t *cfg, float *best_tois_out, unsigned char *hit_flags_out) {
    return ccd_sweep_clamp_full_impl (NULL, bodies, body_count, dt, time_remaining_out, cfg,
                                      best_tois_out, hit_flags_out);
}
int collision_ccd_sweep_clamp (rigidbody *bodies, int body_count, float dt) {return collision_ccd_sweep_clamp_full (bodies, body_count, dt, NULL, NULL, NULL, NULL);}
int collision_ccd_sweep_clamp_world (struct physics_world *world, float dt) {
    if (!world || !world -> bodies || world -> body_count <= 0) { return 0; }
    /* Step callers publish a by-value config snapshot on the world; direct
     * callers get the live world/global config exactly as before. */
    const mpe_config_t *C = mpe_world_step_cfg (world);
    return ccd_sweep_clamp_full_impl (world, world -> bodies, world -> body_count, dt,
                                      world -> ccd_time_remaining, C,
                                      world -> ccd_best_tois, world -> ccd_hit_flags);
}
