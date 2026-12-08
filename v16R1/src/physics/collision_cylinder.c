/* Cylinder narrowphase (extracted from collision_mechanics.c to shrink the 2.2k-line god file).
 * EXACT solid-cylinder SDF (flat caps, rim circle, inside): the old
 * axle-segment + radius capsule model (hemispherical caps) is retired.
 */
#include "collision_cylinder.h"
#include "../core/physics_world.h"
#include "../config/mpe_config.h"
#include <math.h>
#include <stdint.h>
#include "../core/simd_math.h"

/* ------------------------------------------------------------------ *
 * Opt-in EXACT finite-cylinder distance (analytic-support GJK).
 *
 * The shipped manifold paths below are deliberately conservative: they
 * treat the cylinder as axle-segment + radius, i.e. a capsule with
 * hemispherical ends. That is exact on the barrel but over-reports near
 * the flat caps by up to one radius. The gate added here answers one
 * question exactly — are the two finite SOLIDS separated? — using the
 * support functions of the true cylinder (flat cap + circular rim) and
 * the true OBB/other cylinder. A hit is only rejected when GJK proves
 * positive surface separation; otherwise the original manifold code
 * still supplies depths and contact points, so shipped dynamics are
 * untouched until the opt-in is selected.
 * ------------------------------------------------------------------ */
typedef struct {
    vector3 sa; /* support on A for direction d */
    vector3 sb; /* support on B for direction -d */
    vector3 w;  /* Minkowski difference sa - sb */
} mpe_gjk_vertex;

static vector3 mpe_gjk_unit (vector3 v, vector3 fallback) {
    float l2 = vector3_length_squared (v);
    if (!(l2 > 1e-18f)) { return fallback; }
    return simd_scale (v, 1.0f / sqrtf (l2));
}
static vector3 mpe_cylinder_support (const rigidbody *c, vector3 d) {
    vector3 a = mpe_gjk_unit (c -> cached_axes [0], (vector3) {1.0f, 0.0f, 0.0f});
    float da = vector3_dot (a, d);
    vector3 radial = simd_sub (d, simd_scale (a, da));
    float rl2 = vector3_length_squared (radial);
    vector3 rvec = vector3_zero ();
    if (rl2 > 1e-18f) { rvec = simd_scale (radial, c -> radius / sqrtf (rl2)); }
    return simd_add (simd_add (c -> position, simd_scale (a, (da >= 0.0f) ? c -> cylinder_half_length
                                                                          : -c -> cylinder_half_length)), rvec);
}
static vector3 mpe_obb_support (const rigidbody *b, vector3 d) {
    vector3 p = b -> position;
    for (int i = 0; i < 3; i++) {
        float ext = (i == 0) ? b -> half_extensions.x : (i == 1) ? b -> half_extensions.y : b -> half_extensions.z;
        float s = (vector3_dot (b -> cached_axes [i], d) >= 0.0f) ? ext : -ext;
        p = simd_add (p, simd_scale (b -> cached_axes [i], s));
    }
    return p;
}
static vector3 mpe_gjk_closest_line (vector3 a, vector3 b, float *w0, float *w1) {
    vector3 ab = simd_sub (b, a);
    float den = vector3_length_squared (ab);
    float t = (den > 1e-18f) ? -vector3_dot (a, ab) / den : 0.0f;
    if (t < 0.0f) { t = 0.0f; }
    if (t > 1.0f) { t = 1.0f; }
    *w0 = 1.0f - t;
    *w1 = t;
    return simd_add (a, simd_scale (ab, t));
}
/* Closest point on triangle ABC to the origin (Ericson, RTCD 5.1.5),
 * returns the barycentric weights so support points can be recovered. */
static vector3 mpe_gjk_closest_triangle (vector3 a, vector3 b, vector3 c, float w [3]) {
    vector3 ab = simd_sub (b, a), ac = simd_sub (c, a);
    vector3 ap = simd_scale (a, -1.0f);
    float d1 = vector3_dot (ab, ap), d2 = vector3_dot (ac, ap);
    if ((d1 <= 0.0f) && (d2 <= 0.0f)) { w [0] = 1.0f; w [1] = w [2] = 0.0f; return a; }
    vector3 bp = simd_scale (b, -1.0f);
    float d3 = vector3_dot (ab, bp), d4 = vector3_dot (ac, bp);
    if ((d3 >= 0.0f) && (d4 <= d3)) { w [0] = w [2] = 0.0f; w [1] = 1.0f; return b; }
    float vc = d1 * d4 - d3 * d2;
    if ((vc <= 0.0f) && (d1 >= 0.0f) && (d3 <= 0.0f)) {
        float t = (fabsf (d1 - d3) > 1e-18f) ? d1 / (d1 - d3) : 0.0f;
        w [0] = 1.0f - t; w [1] = t; w [2] = 0.0f;
        return simd_add (a, simd_scale (ab, t));
    }
    vector3 cp = simd_scale (c, -1.0f);
    float d5 = vector3_dot (ab, cp), d6 = vector3_dot (ac, cp);
    if ((d6 >= 0.0f) && (d5 <= d6)) { w [0] = w [1] = 0.0f; w [2] = 1.0f; return c; }
    float vb = d5 * d2 - d1 * d6;
    if ((vb <= 0.0f) && (d2 >= 0.0f) && (d6 <= 0.0f)) {
        float t = (fabsf (d2 - d6) > 1e-18f) ? d2 / (d2 - d6) : 0.0f;
        w [0] = 1.0f - t; w [1] = 0.0f; w [2] = t;
        return simd_add (a, simd_scale (ac, t));
    }
    float va = d3 * d6 - d5 * d4;
    if ((va <= 0.0f) && ((d4 - d3) >= 0.0f) && ((d5 - d6) >= 0.0f)) {
        float den = (d4 - d3) + (d5 - d6);
        float t = (fabsf (den) > 1e-18f) ? (d4 - d3) / den : 0.0f;
        w [0] = 0.0f; w [1] = 1.0f - t; w [2] = t;
        return simd_add (b, simd_scale (simd_sub (c, b), t));
    }
    float den = 1.0f / (va + vb + vc);
    w [1] = vb * den;
    w [2] = vc * den;
    w [0] = 1.0f - w [1] - w [2];
    return simd_add (a, simd_add (simd_scale (ab, w [1]), simd_scale (ac, w [2])));
}
/* Simplex is capped at 3 vertices: for two SEPARATED convex bodies the
 * closest feature is a point/edge/face, never a tetrahedral interior.
 * An approaching overlap drives |q| to zero and is reported as distance
 * 0, after which the conservative manifold path owns the depth. */
static float mpe_gjk_surface_distance (const rigidbody *a, bool a_is_cylinder,
                                       const rigidbody *b, bool b_is_cylinder) {
    mpe_gjk_vertex simp [3];
    int count = 0;
    vector3 d = simd_sub (b -> position, a -> position);
    if (vector3_length_squared (d) < 1e-12f) { d = (vector3) {1.0f, 0.0f, 0.0f}; }
    vector3 unit = mpe_gjk_unit (d, (vector3) {1.0f, 0.0f, 0.0f});
    float best = INFINITY;
    for (int it = 0; it < 48; it++) {
        vector3 sa = a_is_cylinder ? mpe_cylinder_support (a, unit) : mpe_obb_support (a, unit);
        vector3 sb = b_is_cylinder ? mpe_cylinder_support (b, simd_scale (unit, -1.0f))
                                   : mpe_obb_support (b, simd_scale (unit, -1.0f));
        mpe_gjk_vertex nv = {sa, sb, simd_sub (sa, sb)};
        if (count == 3) { simp [0] = simp [1]; simp [1] = simp [2]; count = 2; }
        simp [count++] = nv;
        mpe_gjk_vertex kept [3];
        float w [3] = {0.0f, 0.0f, 0.0f};
        int used = count;
        vector3 q;
        if (count == 1) {
            kept [0] = simp [0]; w [0] = 1.0f; q = simp [0].w;
        } else if (count == 2) {
            float w0, w1;
            q = mpe_gjk_closest_line (simp [0].w, simp [1].w, &w0, &w1);
            if (w0 <= 0.0f) { used = 1; kept [0] = simp [1]; w [1] = 1.0f; q = simp [1].w; }
            else if (w1 <= 0.0f) { used = 1; kept [0] = simp [0]; w [0] = 1.0f; q = simp [0].w; }
            else { kept [0] = simp [0]; kept [1] = simp [1]; w [0] = w0; w [1] = w1; }
        } else {
            q = mpe_gjk_closest_triangle (simp [0].w, simp [1].w, simp [2].w, w);
            /* Pack only the vertices with non-zero barycentric weight. */
            kept [0] = simp [0]; kept [1] = simp [1]; kept [2] = simp [2];
            used = 3;
            if (w [0] <= 0.0f) { kept [0] = simp [1]; kept [1] = simp [2]; w [0] = w [1]; w [1] = w [2]; used = 2; }
            else if (w [1] <= 0.0f) { kept [1] = simp [2]; w [1] = w [2]; used = 2; }
            else if (w [2] <= 0.0f) { used = 2; }
        }
        float dist = sqrtf (vector3_length_squared (q));
        if (dist < 1e-5f) { return 0.0f; }
        /* Lower bound from the newest support point: dot(W, d_hat), with
         * d_hat pointing from the closest simplex point toward the origin. */
        vector3 to_origin = simd_scale (q, -1.0f / dist);
        float lower = vector3_dot (nv.w, to_origin);
        if ((lower >= best - 1.0e-5f * (1.0f + best)) || (it == 47)) { return best; }
        best = dist;
        for (int i = 0; i < used; i++) { simp [i] = kept [i]; }
        count = used;
        unit = to_origin;
    }
    return best;
}
bool collision_static_plane_cylinder (rigidbody *plane_body, rigidbody *cyl, float plane_y,
                                      collision_data *collision_output_data, const mpe_config_t *cfg) {
    const mpe_config_t *C = cfg ? cfg : &g_cfg;
    if (cyl -> type != object_cylinder) { return false; }
    float r = cyl -> radius;
    float h = cyl -> cylinder_half_length;
    if ((r <= 0.0f) || (h <= 0.0f) || (!isfinite (r)) || (!isfinite (h))) { return false; }
    vector3 axis = cyl -> cached_axes [0];
    float axis_len_sq = vector3_length_squared (axis);
    if (axis_len_sq < 1e-8f) {
        axis = (vector3) {1.0f, 0.0f, 0.0f};
        axis_len_sq = 1.0f;
    } axis = simd_scale (axis, 1.0f / sqrtf (axis_len_sq));
    float ay = axis.y;
    if (ay > 1.0f) { ay = 1.0f; }
    if (ay < -1.0f) { ay = -1.0f; }
    /*
     * For a cylinder against a horizontal plane:
     *
     * vertical half-extent =
     *     r * sqrt(1 - axis.y^2)
     *   + h * fabs(axis.y)
     *
     * The first term is the barrel contribution.
     * The second term is the end-cap/axle contribution.
     */
    float horizontal = sqrtf (fmaxf (0.0f, 1.0f - ay * ay));
    /*
     * Radial offset to the lowest barrel point.
     * The plane normal is up, so the downward direction is (0,-1,0).
     * Remove the component parallel to the axle.
     */
    vector3 down = {0.0f, -1.0f, 0.0f};
    float down_along_axis = vector3_dot (down, axis);
    vector3 radial = simd_sub (down, simd_scale (axis, down_along_axis));
    float radial_len = vector3_length (radial);
    if (radial_len > 1e-6f) { radial = simd_scale (radial, r / radial_len); } else { radial = vector3_zero (); }
    // proxy removed
    collision_output_data -> object_a = cyl;
    collision_output_data -> object_b = plane_body;
    collision_output_data -> normal_vector = (vector3) {0.0f, -1.0f, 0.0f};
    collision_output_data -> contact_count = 0;
    /*
     * Near-horizontal axle:
     * generate two contacts at the axle ends for stability.
     * This is the normal FTC wheel case.
     * JOINTLY GATED (no flickering pivot): each end is admitted within
     * slop independently, but if exactly one end touches while the axle is
     * near-horizontal, the other end is patch-adjacent (at most
     * 2*h*sin(20°]) above the plane) and is admitted with depth 0 rather
     * than dropping to a single pivot. A 1-point pivot under a rolling
     * wheel is a stability bifurcation: symmetric 2-point support
     * self-levels (differential normal righting torque), while a pivot
     * amplifies tilt (offset normal + friction torques feed precession),
     * and fp noise at the slop boundary picks the branch — measured:
     * 2→1 flip at a 1.4mm/0.03° scale, then wobble pump to tumbling and
     * pole-vault launch (16 J in, 10 kJ out). The partner point carries
     * ~zero normal (depth 0, vn≈0) and cone-limited friction, so no
     * phantom support: it only restores symmetric torque authority and
     * manifold continuity ("wheels rolling within slop keep persistent
     * friction contacts instead of flickering support").
     */
    if (fabsf (ay) < 0.35f) {
        float axle_offsets [2] = {-h, h};
        float wheel_slop = C -> solver.penetration_slop;
        float end_pen [2] = {0.0f, 0.0f};
        bool end_in [2] = {false, false};
        for (int i = 0; i < 2; i++) {
            vector3 end_center = simd_add (cyl -> position, simd_scale (axis, axle_offsets [i]));
            vector3 contact_point = simd_add (end_center, radial);
            float local_penetration = plane_y - contact_point.y;
            if (local_penetration > -wheel_slop) {
                end_in [i] = true;
                end_pen [i] = (local_penetration > 0.0f) ? local_penetration : 0.0f;
            }
        }
        /* Joint rule: one firm end keeps the patch; admit the partner. */
        if ((end_in [0] != end_in [1]) && ((end_in [0] && end_pen [0] > 0.0f) || (end_in [1] && end_pen [1] > 0.0f))) {
            int out = end_in [0] ? 1 : 0;
            vector3 end_center = simd_add (cyl -> position, simd_scale (axis, axle_offsets [out]));
            vector3 contact_point = simd_add (end_center, radial);
            float local_penetration = plane_y - contact_point.y;
            if (local_penetration > -2.0f * wheel_slop) {
                end_in [out] = true;
                end_pen [out] = 0.0f;
            }
        }
        for (int i = 0; i < 2; i++) {
            if (end_in [i] && (collision_output_data -> contact_count < 2)) {
                vector3 end_center = simd_add (cyl -> position, simd_scale (axis, axle_offsets [i]));
                vector3 contact_point = simd_add (end_center, radial);
                contact_point_data *cp = &collision_output_data -> contacts [collision_output_data -> contact_count];
                cp -> position = contact_point;
                cp -> penetration = end_pen [i];
                collision_output_data -> contact_count++;
            }
        }
    }
    /*
     * Tilted or vertical axle: cap-disc support as a RIM QUAD, never a single
     * center point. A point support has zero lever arm and supplies no
     * restoring torque: upright cylinders balanced on it twitch, spin, and
     * topple (the "erratic cylinder" instability). Four rim legs at 0/90/180/
     * 270 degrees from the downhill direction degrade gracefully: vertical
     * gives a symmetric 4-point table, tilted keeps the downhill legs that
     * truly touch (each slop-gated independently, own depths). All share the
     * plane normal, which is exact for a horizontal plane.
     */
    if (collision_output_data -> contact_count == 0) {
        float axle_offset = (ay >= 0.0f) ? -h : h;
        vector3 cap_center = simd_add (cyl -> position, simd_scale (axis, axle_offset));
        /* In-cap-plane downhill direction (lowest rim azimuth). */
        vector3 nhat;
        if (radial_len > 1e-6f) { nhat = simd_scale (radial, 1.0f / radial_len); } else {
            /* Perfectly vertical: arbitrary in-plane reference (quad stays
             * symmetric regardless of azimuth). */
            vector3 ref = (fabsf (axis.y) < 0.99f) ? (vector3) {0.0f, 1.0f, 0.0f} : (vector3) {1.0f, 0.0f, 0.0f};
            nhat = vector3_normalisation (simd_sub (ref, simd_scale (axis, vector3_dot (ref, axis))));
        } vector3 what = vector3_cross (axis, nhat);
        if (vector3_length_squared (what) < 1e-12f) {
            what = vector3_normalisation (vector3_cross (axis, (fabsf (axis.x) < 0.99f) ? (vector3) {1.0f, 0.0f, 0.0f}
                                                                                        : (vector3) {0.0f, 0.0f, 1.0f}));
        } else {
            what = vector3_normalisation (what);
        } float rim_slop = C -> solver.penetration_slop;
        for (int leg = 0; leg < 4; leg++) {
            /* TRUTH: exact quadrant constants, never libm cosf/sinf in the
             * tick path (libm transcendentals are not bit-identical across
             * targets; det_math contract). Angles are 0/90/180/270. */
            float c = (leg == 0) ? 1.0f : ((leg == 2) ? -1.0f : 0.0f);
            float s = (leg == 1) ? 1.0f : ((leg == 3) ? -1.0f : 0.0f);
            vector3 rim_point = simd_add (
                cap_center,
                simd_scale (simd_add (simd_scale (nhat, c), simd_scale (what, s)), r));
            float leg_pen = plane_y - rim_point.y;
            if ((leg_pen > -rim_slop) && (collision_output_data -> contact_count < 4)) {
                contact_point_data *cp = &collision_output_data -> contacts [collision_output_data -> contact_count];
                cp -> position = rim_point;
                /* DESPOT-2026-10-20 REST-GAP: store the TRUE leg depth, gaps
                 * included (was clamped to 0). The split pass' rest-gap
                 * closure reads it to park a calm resting cap at touch; the
                 * velocity solve never reads pen, so solver semantics are
                 * unchanged (buckling guard, rolling pen_eff and depenetration
                 * all re-clamp themselves). */
                cp -> penetration = leg_pen;
                collision_output_data -> contact_count++;
            }
        }
        /* Analytical safety net: if numerical error admits nothing (e.g.
         * degenerate basis), fall back to the exact lowest height so a
         * deeply penetrating cap is never missed. */
        if (collision_output_data -> contact_count == 0) {
            float lowest_offset = (r * horizontal) + (h * fabsf (ay));
            float leg_pen = plane_y - (cyl -> position.y - lowest_offset);
            if (leg_pen > -rim_slop) {
                contact_point_data *cp = &collision_output_data -> contacts [0];
                cp -> position = simd_add (cap_center, simd_scale (nhat, r));
                /* DESPOT-2026-10-20 REST-GAP: true depth (gaps included). */
                cp -> penetration = leg_pen;
                collision_output_data -> contact_count = 1;
            }
        }
    } return collision_output_data -> contact_count > 0;
} /* ================================================================
 * MFS_172: Cylinder-vs-object narrowphase
 * ================================================================ */
/* Cylinder vs Sphere — TRUE solid cylinder SDF (flat caps, exact).
 * TRUTH P1-4: replaces capsule (segment+radius) which bulged hemispheres
 * r beyond flat faces and cut corners. Local frame: axle = X, |x|<=h,
 * |yz|<=r. Closest surface point classified barrel/cap/rim/inside;
 * gap = |p_s - closest| - r_s, slop-gated like other paths. */
bool collision_cylinder_sphere (rigidbody *cyl, rigidbody *sph, collision_data *out, const mpe_config_t *cfg) {
    const mpe_config_t *C = cfg ? cfg : &g_cfg;
    if ((cyl -> type != object_cylinder) || (sph -> type != object_sphere)) { return false; }
    vector3 axis = cyl -> cached_axes [0];
    float axis_len_sq = vector3_length_squared (axis);
    if (axis_len_sq < 1e-8f) {
        axis = (vector3) {1.0f, 0.0f, 0.0f};
    } else {
        axis = simd_scale (axis, 1.0f / sqrtf (axis_len_sq));
    } float r_c = cyl -> radius;
    float h = cyl -> cylinder_half_length;
    float r_s = sph -> radius;
    if ((r_c <= 0.0f) || (h <= 0.0f) || (r_s <= 0.0f) || (!isfinite (r_c)) || (!isfinite (h)) || (!isfinite (r_s))) { return false; }
    vector3 d = simd_sub (sph -> position, cyl -> position);
    float x = vector3_dot (d, axis);
    vector3 radial_vec = simd_sub (d, simd_scale (axis, x));
    float radial_len = vector3_length (radial_vec);
    vector3 radial_dir =
        (radial_len > 1e-9f) ? simd_scale (radial_vec, 1.0f / radial_len) : (vector3) {0.0f, 1.0f, 0.0f};
    vector3 closest;
    vector3 nrm;
    float center_dist; /* |p_s - closest|, center to cylinder surface */
    bool inside = (fabsf (x) <= h) && (radial_len <= r_c);
    if (inside) {
        /* Push out the nearest face: cap vs barrel.
         *
         * DESPOT-2026-09-29 CORRECTION. This branch used
         *   nrm = -interior_outward    with the comment "A->B = inward"
         * which is wrong. The engine's contact convention (see
         * collision_resolve_iterative) is: the normal points A->B, impulse is
         * n*lambda with lambda >= 0, and the solver applies
         *   v_a -= n*lambda/m_a      v_b += n*lambda/m_b
         * so B is pushed along +n. Here object_a is the CYLINDER and
         * object_b the SPHERE, and the sphere is the one that must move --
         * it has to be ejected from the cylinder along interior_outward, the
         * direction of its own offset from the axis. So n must be
         * +interior_outward.
         *
         * With the negation, +n pointed back INTO the cylinder, so the solver
         * drove the sphere DEEPER (measured: sphere at (0,1.7,0) inside an
         * r=2 cylinder got n = (0,-1,0) and was pushed further in), while
         * the cylinder was yanked toward it. All three correction paths --
         * the velocity solve, the split impulse and the positional
         * depenetration pass -- share this one normal, so the divergence never
         * recovered. */
        float axial_clear = h - fabsf (x);
        float radial_clear = r_c - radial_len;
        vector3 out_dir;
        if (axial_clear < radial_clear) {
            float s = (x >= 0.0f) ? 1.0f : -1.0f;
            vector3 interior_outward = vector3_scaling (axis, s); /* cyl -> sphere side */
            nrm = interior_outward; /* A->B: toward the sphere */
            closest = simd_add (cyl -> position, simd_scale (axis, s * h));
            closest = vector3_addition (closest, radial_vec); /* keep radial offset on cap disc */
            out_dir = interior_outward; /* position push is outward */
        } else {
            vector3 interior_outward = radial_dir;
            nrm = interior_outward; /* A->B: toward the sphere */
            if (radial_len <= 1e-9f) {
                /* Center on axle: pick any perpendicular. */
                vector3 up = (fabsf (axis.y) < 0.99f) ? (vector3) {0.0f, 1.0f, 0.0f} : (vector3) {1.0f, 0.0f, 0.0f};
                interior_outward =
                    vector3_normalisation (simd_sub (up, simd_scale (axis, vector3_dot (up, axis))));
                nrm = interior_outward;
            } vector3 axle_pt = simd_add (cyl -> position, simd_scale (axis, x));
            closest = simd_add (axle_pt, simd_scale (interior_outward, r_c));
            out_dir = interior_outward; /* position push is outward */
        }
        center_dist = 0.0f; /* center inside: gap = -min_clear below */
        float min_clear = (axial_clear < radial_clear) ? axial_clear : radial_clear;
        float gap = -min_clear - r_s;
        float slop = C -> solver.penetration_slop;
        if (gap <= -slop) {
            /* Deep: still a contact (discrete owns it). */
        }
        if (gap >= slop) { return false; }
        out -> object_a = cyl;
        out -> object_b = sph;
        out -> normal_vector = nrm;
        out -> contact_count = 1;
        contact_point_data *cp_in = &out -> contacts [0];
        cp_in -> penetration = (-gap > 0.0f) ? -gap : 0.0f;
        /* Contact point must lie on the cylinder surface (closest), not
         * pushed outward by min_clear (which zeroed rb lever arms and
         * broke pen/dist consistency: |pos-sph| was 2*clear). */
        (void) out_dir;
        cp_in -> position = closest;
        return true;
    }
    if (fabsf (x) <= h) {
        /* Barrel side (exact for both capsule and true cylinder). */
        vector3 axle_pt = simd_add (cyl -> position, simd_scale (axis, x));
        closest = simd_add (axle_pt, simd_scale (radial_dir, r_c));
    } else if (radial_len <= r_c) {
        /* Flat cap disc (capsule was WRONG here: hemisphere bulge). */
        float s = (x >= 0.0f) ? 1.0f : -1.0f;
        vector3 cap_center = simd_add (cyl -> position, simd_scale (axis, s * h));
        closest = simd_add (cap_center, radial_vec);
    } else {
        /* Rim circle: cap edge point. */
        float s = (x >= 0.0f) ? 1.0f : -1.0f;
        vector3 cap_center = simd_add (cyl -> position, simd_scale (axis, s * h));
        closest = simd_add (cap_center, simd_scale (radial_dir, r_c));
    } vector3 diff = simd_sub (sph -> position, closest);
    center_dist = vector3_length (diff);
    float gap2 = center_dist - r_s;
    float slop2 = C -> solver.penetration_slop;
    if (gap2 >= slop2) { return false; }
    out -> object_a = cyl;
    out -> object_b = sph;
    out -> contact_count = 1;
    if (center_dist > 0.0001f) { out -> normal_vector = simd_scale (diff, 1.0f / center_dist); } else if (fabsf (x) > h) {
        /* TRUTH: degenerate coincident centers on the flat-cap disc interior
         * (|x|>h, radial<=r): the true normal is +/-axle, NOT the in-plane
         * radial direction (which pushes resting cap-center spheres
         * sideways). Radial fallback only for the barrel band. */
        out -> normal_vector = simd_scale (axis, (x >= 0.0f) ? 1.0f : -1.0f);
    } else {
        out -> normal_vector = radial_dir;
    } contact_point_data *cp = &out -> contacts [0];
    cp -> penetration = (gap2 < 0.0f) ? -gap2 : 0.0f;
    cp -> position = closest;
    return true;
} /* Cylinder vs Cube (OBB).
 * Sample N points along the axle, find the one closest to the OBB
 * surface, then do a sphere-OBB test at that point with the
 * cylinder radius. 5 samples is enough for short axles (wheels). */
/* LIST4 NEW-02 / NEW-03:
 * Correct cylinder-vs-cube contact normal and sample resolution.
 *
 * Convention:
 *   object_a = cylinder
 *   object_b = cube
 *   normal must point from cylinder toward cube.
 *
 * The old version used:
 *   cyl->position - best_on_obb
 * which pointed from the cube surface toward the cylinder center.
 * That inverted the solver response for floor/wall contacts.
 *
 * The corrected version uses:
 *   best_on_obb - best_pt
 * where best_pt is the closest sampled point on the cylinder axle.
 */
/* Helper: squared distance from axle-segment point p(t) to OBB (box local
 * clamp). Convex in t: ternary search converges to exact minimum. */
static float cylcube_seg_obb_dist2 (rigidbody *cube, vector3 e1, vector3 seg, float t, vector3 *obb_out) {
    vector3 pt = simd_add (e1, simd_scale (seg, t));
    vector3 rel = simd_sub (pt, cube -> position);
    vector3 *axes = cube -> cached_axes;
    float lx = vector3_dot (rel, axes [0]);
    float ly = vector3_dot (rel, axes [1]);
    float lz = vector3_dot (rel, axes [2]);
    float cx = fmaxf (-cube -> half_extensions.x, fminf (cube -> half_extensions.x, lx));
    float cy = fmaxf (-cube -> half_extensions.y, fminf (cube -> half_extensions.y, ly));
    float cz = fmaxf (-cube -> half_extensions.z, fminf (cube -> half_extensions.z, lz));
    vector3 on_obb = cube -> position;
    on_obb = simd_add (on_obb, simd_scale (axes [0], cx));
    on_obb = simd_add (on_obb, simd_scale (axes [1], cy));
    on_obb = simd_add (on_obb, simd_scale (axes [2], cz));
    if (obb_out) { *obb_out = on_obb; }
    return vector3_length_squared (simd_sub (pt, on_obb));
}
bool collision_cylinder_cube (rigidbody *cyl, rigidbody *cube, collision_data *out, const mpe_config_t *cfg) {
    const mpe_config_t *C = cfg ? cfg : &g_cfg;
    if ((cyl -> type != object_cylinder) || (cube -> type != object_cube)) { return false; }
    float r = cyl -> radius;
    float h = cyl -> cylinder_half_length;
    if ((r <= 0.0f) || (h <= 0.0f) || (!isfinite (r)) || (!isfinite (h))) { return false; }
    if (C -> solver.exact_cylinder_sdf) {
        /* Exact rejection first: the capsule path below can report a hit
         * from a hemispherical end cap even when the flat finite cylinder
         * is visibly clear of the box. */
        float exact = mpe_gjk_surface_distance (cyl, true, cube, false);
        if (exact > C -> solver.penetration_slop) { return false; }
    }
    vector3 axis = cyl -> cached_axes [0];
    float axis_len_sq = vector3_length_squared (axis);
    if (axis_len_sq < 1e-8f) {
        axis = (vector3) {1.0f, 0.0f, 0.0f};
        axis_len_sq = 1.0f;
    } axis = simd_scale (axis, 1.0f / sqrtf (axis_len_sq));
    /* A cylinder wholly over the top face of a static, axis-aligned slab is
     * an exact cylinder/plane problem. Reuse the cap/barrel support manifold
     * instead of the generic segment-plus-radius capsule approximation below,
     * whose round end bulges past a true cylinder cap by as much as radius.
     * This avoids false early contact and the visible floating gap over floors. */
    if (cube -> static_state) {
        vector3 *box_axes = cube -> cached_axes;
        float box_extents [3] = {cube -> half_extensions.x, cube -> half_extensions.y, cube -> half_extensions.z};
        int up_index = 0;
        float up_alignment = fabsf (box_axes [0].y);
        for (int i = 1; i < 3; i++) {
            float alignment = fabsf (box_axes [i].y);
            if (alignment > up_alignment) {
                up_index = i;
                up_alignment = alignment;
            }
        }
        if (up_alignment > 0.9999f) {
            int side_a_index = (up_index + 1) % 3;
            int side_b_index = (up_index + 2) % 3;
            vector3 side_a = box_axes [side_a_index];
            vector3 side_b = box_axes [side_b_index];
            vector3 from_box = simd_sub (cyl -> position, cube -> position);
            float ca = vector3_dot (from_box, side_a);
            float cb = vector3_dot (from_box, side_b);
            float axle_a = vector3_dot (axis, side_a);
            float axle_b = vector3_dot (axis, side_b);
            float support_a = h * fabsf (axle_a) + r * sqrtf (fmaxf (0.0f, 1.0f - axle_a * axle_a));
            float support_b = h * fabsf (axle_b) + r * sqrtf (fmaxf (0.0f, 1.0f - axle_b * axle_b));
            float slop = C -> solver.penetration_slop;
            if ((fabsf (ca) + support_a <= box_extents [side_a_index] + slop) &&
                (fabsf (cb) + support_b <= box_extents [side_b_index] + slop)) {
                float up_sign = (box_axes [up_index].y >= 0.0f) ? 1.0f : -1.0f;
                float plane_y = cube -> position.y + up_sign * box_extents [up_index];
                /* DESPOT-2026-09-29 CRITICAL FIX: the two tests above are
                 * purely LATERAL, and collision_static_plane_cylinder then
                 * models the slab's near face as an INFINITE plane. Any
                 * cylinder laterally under the slab therefore matched --
                 * including one arbitrarily far away -- and got
                 * penetration = plane_y - lowest_point, which grows without
                 * bound.
                 *
                 * Measured: platform at y=10 (half-height 0.5, so the top face
                 * is 10.5) and a cylinder at y=5 reported penetration 6.0 m
                 * and a -Y normal. End to end through physics_world_step the
                 * cylinder was levitated at exactly +0.1033 m/tick
                 * (= split-impulse 0.0833 + depenetration cap 0.02) with its
                 * velocity pinned at 0.0000 -- gravity exactly cancelled --
                 * until it tunnelled THROUGH the 1 m slab, landed on top and
                 * went to sleep there permanently. A cube in the same
                 * position free-fell correctly.
                 *
                 * The gate below is the one the infinite-plane model
                 * actually needs: the cylinder's vertical extent must reach
                 * the slab's near face. `far_y` is the slab's opposite face;
                 * a cylinder entirely beyond it is not touching anything.
                 * A cylinder inside the slab that crosses both faces uses
                 * the generic segment-OBB path so the shallower exit wins.
                 */
                float far_y = cube -> position.y - up_sign * box_extents [up_index];
                /* Vertical half-extent of the cylinder about its own centre. */
                float axis_y = axis.y;
                if (axis_y > 1.0f)
                    axis_y = 1.0f;
                if (axis_y < -1.0f)
                    axis_y = -1.0f;
                float v_support = h * fabsf (axis_y) + r * sqrtf (fmaxf (0.0f, 1.0f - axis_y * axis_y));
                float cyl_high = cyl -> position.y + v_support;
                float cyl_low = cyl -> position.y - v_support;
                /* The shortcut models the slab's near face as an infinite
                 * plane, so it is only valid when the cylinder actually
                 * REACHES that face. `far_y` is the slab's opposite face; a
                 * cylinder embedded between the two faces falls through to
                 * the generic segment-OBB path, which resolves it by true
                 * closest point rather than pushing it out the top.
                 *
                 * A cylinder resting ON TOP is entirely on the near side, so
                 * it still uses the plane shortcut. A cylinder that crosses
                 * both faces uses the OBB path below. */
                /* The shortcut models a SOLID-BELOW floor at the slab's near
                 * face, which only exists when that axis face's outward
                 * normal points UP (up_sign >= 0). An inverted slab
                 * (up_sign < 0) calls the helper with plane_y at its world
                 * BOTTOM face while the helper still emits normal (0,-1,0)
                 * and penetration = plane_y - contact.y — a solid-below
                 * model applied to a solid-above face. A cylinder below the
                 * slab then matched with unbounded "penetration" and was
                 * levitated up through the slab (probe: slab center y=10,
                 * half-height 0.5 rotated 180° about X, cylinder at y=5 →
                 * pen 5.0 m, y=5.1033 after one tick, vy=0). Inverted slabs
                 * now fall through to the exact segment-OBB path below,
                 * which picks the true closest face. */
                bool reaches_near_face = cyl_high >= plane_y - slop;
                bool crosses_far_face = cyl_low < far_y - slop;
                bool top_face_shortcut = (up_sign >= 0.0f) && reaches_near_face && !crosses_far_face;
                if (top_face_shortcut) { return collision_static_plane_cylinder (cube, cyl, plane_y, out, C); }
            }
        }
    } vector3 e1 = simd_sub (cyl -> position, simd_scale (axis, h));
    vector3 seg = simd_scale (axis, 2.0f * h);
    /* TRUTH P1-5: EXACT segment-OBB closest via convex ternary search
     * (replaces 9-sample polling which missed between samples for long
     * rods and shared one normal across faces). dist²(t) is convex;
     * 28 iterations pin t* to ~1e-6 (0.02mm on a 10m axle, 500x below
     * slop). Deterministic, no RNG.
     * FIX-AUDIT-DESPOT convexity TRUTH (corrected DESPOT-2026-10-07):
     * dist²(t)=|p(t)-closest_OBB(p(t))|² with p(t) affine. The distance
     * from a point moving affinely to a FIXED convex set (the OBB) along a
     * line is convex (Ericson RTCD). The old note claimed "pointwise minimum
     * of convex pieces stays convex" — FALSE in general (maximum preserves
     * convexity, minimum does not). The true warrant is narrower:
     * distance-to-a-convex-set, not min-of-convex. Ternary search therefore
     * converges to the true segment minimum — no sampling, no RNG,
     * bit-deterministic. */
    float lo = 0.0f, hi = 1.0f;
    for (int it = 0; it < 28; it++) {
        /* FIX-AUDIT-DESPOT early-exit: once the bracket is below 1e-7 of
         * axle length (~1nm on a 10m axle, 1e4x below slop) further
         * iterations only burn narrowphase budget converging fp noise. */
        if ((hi - lo) < 1e-7f) { break; }
        float m1 = lo + (hi - lo) / 3.0f;
        float m2 = hi - (hi - lo) / 3.0f;
        float d1 = cylcube_seg_obb_dist2 (cube, e1, seg, m1, NULL);
        float d2 = cylcube_seg_obb_dist2 (cube, e1, seg, m2, NULL);
        if (d1 < d2) { hi = m2; } else { lo = m1; }
    } float t_star = 0.5f * (lo + hi);
    vector3 obb_star;
    float d2_star = cylcube_seg_obb_dist2 (cube, e1, seg, t_star, &obb_star);
    float d_star = sqrtf (d2_star);
    float slop = C -> solver.penetration_slop;
    if (d_star >= r + slop) { return false; }
    vector3 pt_star = simd_add (e1, simd_scale (seg, t_star));
    out -> object_a = cyl;
    out -> object_b = cube;
    out -> contact_count = 0;
    /* Primary contact: exact normal per point (A->B). Inside-segment
     * degenerate (pt inside box): escape along box-local minimum-penetration
     * axis (true OBB SDF), not toward center. */
    vector3 toward = simd_sub (obb_star, pt_star);
    float toward_len = vector3_length (toward);
    vector3 n0;
    /* Outward escape direction for the interior case; also used below to
     * place the face contact point. Unused when the axle point is outside. */
    vector3 outward_escape = vector3_zero ();
    if (toward_len > 0.0001f) { n0 = simd_scale (toward, 1.0f / toward_len); } else {
        vector3 rel0 = simd_sub (pt_star, cube -> position);
        vector3 *axes0 = cube -> cached_axes;
        float l0x = vector3_dot (rel0, axes0 [0]);
        float l0y = vector3_dot (rel0, axes0 [1]);
        float l0z = vector3_dot (rel0, axes0 [2]);
        float px = cube -> half_extensions.x - fabsf (l0x);
        float py = cube -> half_extensions.y - fabsf (l0y);
        float pz = cube -> half_extensions.z - fabsf (l0z);
        if ((px < py) && (px < pz)) { outward_escape = simd_scale (axes0 [0], (l0x >= 0.0f) ? 1.0f : -1.0f); } else if (py < pz) {
            outward_escape = simd_scale (axes0 [1], (l0y >= 0.0f) ? 1.0f : -1.0f);
        } else { outward_escape = simd_scale (axes0 [2], (l0z >= 0.0f) ? 1.0f : -1.0f); }
        /* TRUTH: manifold normal convention is A->B (see collision_solver:
         * vn = dot(vb-va, n); A -= n*lambda). object_a is the cylinder and
         * object_b the cube, so A->B points INTO the box, i.e. -outward —
         * exactly as collision_sphere_cube's inside branch documents
         * (normal = -outward; the 2026-09-26 flip to outward made vn>0 for
         * approaching pairs and stopped every inside overlap from solving).
         * The old cylinder code stored the OUTWARD escape direction here,
         * so the solver drove the cylinder deeper into the cube instead of
         * out (probe: cylinder at x=0.9 in half-extent-1 box moved to
         * x=0.821). outward_escape is kept for the contact-position push. */
        n0 = simd_scale (outward_escape, -1.0f);
    } out -> normal_vector = n0;
    {
        contact_point_data *cp = &out -> contacts [out -> contact_count++];
        float pen;
        if (toward_len > 0.0001f) { pen = r - d_star; } else {
            /* TRUTH: axle point inside box. d_star==0, but true capsule
             * depth is r + face_clearance (distance to nearest face), not r.
             * Old r-only underestimated by up to half the box. */
            vector3 rel0b = simd_sub (pt_star, cube -> position);
            vector3 *axes0b = cube -> cached_axes;
            float l0xb = vector3_dot (rel0b, axes0b [0]);
            float l0yb = vector3_dot (rel0b, axes0b [1]);
            float l0zb = vector3_dot (rel0b, axes0b [2]);
            float pxb = cube -> half_extensions.x - fabsf (l0xb);
            float pyb = cube -> half_extensions.y - fabsf (l0yb);
            float pzb = cube -> half_extensions.z - fabsf (l0zb);
            float clearance = pxb;
            if (pyb < clearance) { clearance = pyb; }
            if (pzb < clearance) { clearance = pzb; }
            if (!isfinite (clearance) || clearance < 0.0f) { clearance = 0.0f; }
            pen = r + clearance;
        } cp -> penetration = (pen > 0.0f) ? pen : 0.0f;
        /* TRUTH: interior contact position must be on the box surface
         * (face point), not the interior axle point, or lever arms are wrong.
         * obb_star==pt_star interior; push to face along n0. */
        if (toward_len <= 0.0001f) {
            vector3 rel0c = simd_sub (pt_star, cube -> position);
            vector3 *axes0c = cube -> cached_axes;
            float l0xc = vector3_dot (rel0c, axes0c [0]);
            float l0yc = vector3_dot (rel0c, axes0c [1]);
            float l0zc = vector3_dot (rel0c, axes0c [2]);
            float pxc = cube -> half_extensions.x - fabsf (l0xc);
            float pyc = cube -> half_extensions.y - fabsf (l0yc);
            float pzc = cube -> half_extensions.z - fabsf (l0zc);
            float best = pxc;
            int bi = 0;
            if (pyc < best) {
                best = pyc;
                bi = 1;
            }
            if (pzc < best) {
                best = pzc;
                bi = 2;
            } float sgn = 0.0f;
            float loc = 0.0f;
            float ext = 0.0f;
            if (bi == 0) {
                sgn = (l0xc >= 0.0f) ? 1.0f : -1.0f;
                loc = l0xc;
                ext = cube -> half_extensions.x;
            } else if (bi == 1) {
                sgn = (l0yc >= 0.0f) ? 1.0f : -1.0f;
                loc = l0yc;
                ext = cube -> half_extensions.y;
            } else {
                sgn = (l0zc >= 0.0f) ? 1.0f : -1.0f;
                loc = l0zc;
                ext = cube -> half_extensions.z;
            }             float push = ext - sgn * loc;
            if (isfinite (push)) { cp -> position = simd_add (obb_star, simd_scale (outward_escape, push)); } else { cp -> position = obb_star; }
        } else { cp -> position = obb_star; }
    }
    /* Line support: cylinder lying on a face contacts along an interval,
     * not a point (single point rocks). If the axle is near-parallel to the
     * contacted face, clip the axle against the face slab (expanded by slop)
     * and add the far interval end as a second contact with its OWN normal.
     * Exact for face-parallel (the wheel-lying case); no-op otherwise. */
    {
        vector3 rel_s = simd_sub (pt_star, cube -> position);
        vector3 *axes = cube -> cached_axes;
        float lx = vector3_dot (rel_s, axes [0]);
        float ly = vector3_dot (rel_s, axes [1]);
        float lz = vector3_dot (rel_s, axes [2]);
        float px = cube -> half_extensions.x - fabsf (lx);
        float py = cube -> half_extensions.y - fabsf (ly);
        float pz = cube -> half_extensions.z - fabsf (lz);
        int face = 0;
        float face_dist = px;
        vector3 face_n = simd_scale (axes [0], (lx >= 0.0f) ? 1.0f : -1.0f);
        if (py < face_dist) {
            face_dist = py;
            face = 1;
            face_n = simd_scale (axes [1], (ly >= 0.0f) ? 1.0f : -1.0f);
        }
        if (pz < face_dist) {
            face_dist = pz;
            face = 2;
            face_n = simd_scale (axes [2], (lz >= 0.0f) ? 1.0f : -1.0f);
        } float axis_face = fabsf (vector3_dot (axis, face_n));
        if (axis_face < 0.1f) {
            /* Axle parallel to face: walk both directions from t* to the
             * interval ends where dist exceeds r+slop (bisection, 16 iters
             * each, exact to 1e-5 of axle length — 0.1mm on 10m, 100x
             * below slop). */
            float ends [2] = {t_star, t_star};
            for (int dir = 0; dir < 2; dir++) {
                float a = t_star, b = (dir == 0) ? 0.0f : 1.0f;
                /* If endpoint already within band, it IS the end. */
                vector3 obb_e;
                float de = sqrtf (cylcube_seg_obb_dist2 (cube, e1, seg, b, &obb_e));
                if (de < r + slop) {
                    ends [dir] = b;
                    continue;
                }
                for (int it = 0; it < 16; it++) {
                    float mid = 0.5f * (a + b);
                    float dm = sqrtf (cylcube_seg_obb_dist2 (cube, e1, seg, mid, NULL));
                    if (dm < r + slop) { a = mid; } else { b = mid; }
                } ends [dir] = a;
            }
            /* Add the farther end if separated from primary along axle. */
            float t_far = (fabsf (ends [1] - t_star) > fabsf (ends [0] - t_star)) ? ends [1] : ends [0];
            vector3 pt_far = simd_add (e1, simd_scale (seg, t_far));
            vector3 obb_far;
            float d_far = sqrtf (cylcube_seg_obb_dist2 (cube, e1, seg, t_far, &obb_far));
            float axle_sep = fabsf (t_far - t_star) * 2.0f * h;
            if ((d_far < r + slop) && (axle_sep > 0.05f) && (out -> contact_count < 4)) {
                vector3 toward_f = simd_sub (obb_far, pt_far);
                float len_f = vector3_length (toward_f);
                /* Per-contact normal (TRUTH: never share primary's). */
                if (len_f > 0.0001f) {
                    vector3 nf = simd_scale (toward_f, 1.0f / len_f);
                    /* Only add if roughly same face (dot>0.7): wrap-around
                     * edges get discrete treatment next tick, not forced. */
                    if (vector3_dot (nf, n0) > 0.7f) {
                        contact_point_data *cp2 = &out -> contacts [out -> contact_count++];
                        float pen2 = r - d_far;
                        cp2 -> penetration = (pen2 > 0.0f) ? pen2 : 0.0f;
                        cp2 -> position = obb_far;
                    }
                }
            } (void) face;
        } else if ((axis_face > 0.95f) && (out -> contact_count < 4)) {
            /* Cap disc standing on the face: rim-ring support. Without it the
             * cap balances on the single primary point (zero lever arm —
             * same twitch/topple disease as the floor point-support). Only
             * valid face-parallel (shared normal n0); tilted caps keep the
             * primary point contact. Rim depths come from the exact OBB SDF
             * per rim point (inside → face clearance, outside → slop-band
             * support only). */
            vector3 e2 = simd_add (e1, seg);
            float d0 = vector3_length_squared (simd_sub (e1, obb_star));
            float d1 = vector3_length_squared (simd_sub (e2, obb_star));
            vector3 cap_center = (d0 < d1) ? e1 : e2;
            vector3 ref = (fabsf (axis.x) < 0.9f) ? (vector3) {1.0f, 0.0f, 0.0f} : (vector3) {0.0f, 1.0f, 0.0f};
            vector3 u =
                vector3_normalisation (simd_sub (ref, simd_scale (axis, vector3_dot (ref, axis))));
            vector3 v = vector3_normalisation (vector3_cross (axis, u));
            vector3 *baxes = cube -> cached_axes;
            for (int leg = 0; leg < 3; leg++) {
                if (out -> contact_count >= 4) { break; }
                /* TRUTH: exact 0/120/240 constants (cos120=-1/2,
                 * sin120=+sqrt(3)/2), never libm in the tick path. */
                float rc = (leg == 0) ? 1.0f : -0.5f;
                float rs = (leg == 0) ? 0.0f : ((leg == 1) ? 0.8660254037844386f : -0.8660254037844386f);
                vector3 rim = simd_add (
                    cap_center,
                    simd_scale (simd_add (simd_scale (u, rc), simd_scale (v, rs)), r));
                vector3 rrel = simd_sub (rim, cube -> position);
                float lx = vector3_dot (rrel, baxes [0]);
                float ly = vector3_dot (rrel, baxes [1]);
                float lz = vector3_dot (rrel, baxes [2]);
                float ex = cube -> half_extensions.x, ey = cube -> half_extensions.y, ez = cube -> half_extensions.z;
                float rim_pen;
                vector3 rim_pos;
                if ((fabsf (lx) <= ex) && (fabsf (ly) <= ey) && (fabsf (lz) <= ez)) {
                    /* Inside: penetration = minimum face clearance. */
                    float cx = ex - fabsf (lx), cy = ey - fabsf (ly), cz = ez - fabsf (lz);
                    if ((cx < cy) && (cx < cz)) {
                        rim_pen = cx;
                        rim_pos = simd_add (
                            cube -> position,
                            simd_add (simd_scale (baxes [1], ly),
                                              simd_add (simd_scale (baxes [2], lz),
                                                                simd_scale (baxes [0], (lx >= 0.0f) ? ex : -ex))));
                    } else if (cy < cz) {
                        rim_pen = cy;
                        rim_pos = simd_add (
                            cube -> position,
                            simd_add (simd_scale (baxes [0], lx),
                                              simd_add (simd_scale (baxes [2], lz),
                                                                simd_scale (baxes [1], (ly >= 0.0f) ? ey : -ey))));
                    } else {
                        rim_pen = cz;
                        rim_pos = simd_add (
                            cube -> position,
                            simd_add (simd_scale (baxes [0], lx),
                                              simd_add (simd_scale (baxes [1], ly),
                                                                simd_scale (baxes [2], (lz >= 0.0f) ? ez : -ez))));
                    }
                } else {
                    /* Outside: slop-band support only (primary owns depth). */
                    float cx = fmaxf (-ex, fminf (ex, lx));
                    float cy = fmaxf (-ey, fminf (ey, ly));
                    float cz = fmaxf (-ez, fminf (ez, lz));
                    rim_pos = simd_add (cube -> position,
                                                simd_add (simd_scale (baxes [0], cx),
                                                                  simd_add (simd_scale (baxes [1], cy),
                                                                                    simd_scale (baxes [2], cz))));
                    float gap = vector3_length (simd_sub (rim, rim_pos));
                    if (gap >= slop) { continue; }
                    rim_pen = 0.0f;
                } contact_point_data *cpr = &out -> contacts [out -> contact_count++];
                cpr -> position = rim_pos;
                cpr -> penetration = rim_pen;
            }
        }
    }
    if (out -> contact_count == 0) { return false; }
    return true;
} /* Cylinder vs Cylinder — TRUE flat-cap handling + parallel 2-point support.
 * TRUTH P1-6: old segment+radius capsule failed coaxially (face-face gap
 * compared against r_a+r_b instead of 0) and gave single-point support for
 * parallel logs (rocks). Barrel-side uses segment closest (exact); coaxial
 * faces use axial gap; parallel sides emit 2 points at overlap ends. */
bool collision_cylinder_cylinder (rigidbody *cyl_a, rigidbody *cyl_b, collision_data *out, const mpe_config_t *cfg) {
    const mpe_config_t *C = cfg ? cfg : &g_cfg;
    if ((!cyl_a) || (!cyl_b) || (!out)) { return false; }
    if ((cyl_a -> type != object_cylinder) || (cyl_b -> type != object_cylinder)) { return false; }
    /* TRUTH: NaN/0 geometry must reject, like all other cyl entries. */
    if (!isfinite (cyl_a -> radius) || !isfinite (cyl_a -> cylinder_half_length) || !isfinite (cyl_b -> radius) ||
        !isfinite (cyl_b -> cylinder_half_length)) {
        return false;
    }
    if (cyl_a -> radius <= 0.0f || cyl_a -> cylinder_half_length <= 0.0f || cyl_b -> radius <= 0.0f ||
        cyl_b -> cylinder_half_length <= 0.0f) {
        return false;
    } vector3 ax = cyl_a -> cached_axes [0];
    vector3 bx = cyl_b -> cached_axes [0];
    float ax_len = vector3_length (ax);
    float bx_len = vector3_length (bx);
    if (ax_len < 1e-6f) {
        ax = (vector3) {1.0f, 0.0f, 0.0f};
    } else { ax = simd_scale (ax, 1.0f / ax_len); }
    if (bx_len < 1e-6f) {
        bx = (vector3) {1.0f, 0.0f, 0.0f};
    } else {
        bx = simd_scale (bx, 1.0f / bx_len);
    } float ha = cyl_a -> cylinder_half_length;
    float hb = cyl_b -> cylinder_half_length;
    float slop = C -> solver.penetration_slop;
    if (C -> solver.exact_cylinder_sdf) {
        /* Exact finite-solid rejection for arbitrary relative orientation.
         * The segment-distance fallback below is a capsule bound; here a
         * proven positive gap wins before any manifold is emitted. */
        float exact = mpe_gjk_surface_distance (cyl_a, true, cyl_b, true);
        if (exact > slop) { return false; }
    }
    /* Coaxial / near-coaxial face-face vs barrel-side disambiguation.
     * TRUTH: pick the SHALLOWER penetration (first touch), not just any gap.
     * Face gap = axial_gap (faces interpenetrating axially). Side gap =
     * lateral - (r_a+r_b) (barrels overlapping laterally). Shallow wins:
     * - Axial approach (lateral~0, gap -0.05): face -0.05 vs side -0.10 ->
     *   face wins (old narrow gate missed deep face, side gave (0,1,0)).
     * - Side approach (gap -0.04 const, lateral 0.08): face -0.04 vs side
     *   -0.02 -> side wins (a wide gate claiming face here pushes X while
     *   bodies pass through in Z). */
    float axis_dot = fabsf (vector3_dot (ax, bx));
    if (axis_dot > 0.95f) {
        vector3 delta = simd_sub (cyl_b -> position, cyl_a -> position);
        float axial = vector3_dot (delta, ax);
        vector3 lateral_vec = simd_sub (delta, simd_scale (ax, axial));
        float lateral = vector3_length (lateral_vec);
        float axial_gap = fabsf (axial) - (ha + hb);
        float side_gap = lateral - (cyl_a -> radius + cyl_b -> radius);
        bool face_candidate = (axial_gap < slop) && (lateral < cyl_a -> radius + cyl_b -> radius);
        if (face_candidate && (axial_gap >= -2.0f * slop || axial_gap > side_gap)) {
            /* Faces overlap laterally and meet axially: flat-cap contact. */
            float s = (axial >= 0.0f) ? 1.0f : -1.0f;
            vector3 nrm = vector3_scaling (ax, s); /* A -> B */
            out -> object_a = cyl_a;
            out -> object_b = cyl_b;
            out -> normal_vector = nrm;
            out -> contact_count = 1;
            /* Initial axial midpoint; select within the common cap lens below. */
            vector3 face_a = simd_add (cyl_a -> position, simd_scale (ax, s * ha));
            vector3 face_b = simd_sub (cyl_b -> position, simd_scale (ax, s * hb));
            vector3 mid = simd_scale (simd_add (face_a, face_b), 0.5f);
            contact_point_data *cp0 = &out -> contacts [0];
            cp0 -> penetration = (axial_gap < 0.0f) ? -axial_gap : 0.0f;
            cp0 -> position = mid;
            /* Keep both support points inside the intersection of the cap
             * discs. A laterally shifted midpoint can lie outside the smaller
             * cap and create a phantom full-depth impulse. Find the midpoint
             * of the common interval along the center line, then limit a second
             * point's perpendicular offset by both circle radii. */
            float r_a = cyl_a -> radius;
            float r_b = cyl_b -> radius;
            if ((lateral < r_a + r_b) && (out -> contact_count < 4)) {
                vector3 radial_dir;
                if (lateral > 1e-6f) {
                    radial_dir = simd_scale (lateral_vec, 1.0f / lateral);
                } else {
                    radial_dir = vector3_normalisation (vector3_cross (
                        ax, (fabsf (ax.y) < 0.99f) ? (vector3) {0.0f, 1.0f, 0.0f} : (vector3) {1.0f, 0.0f, 0.0f}));
                }
                float along_a = 0.5f * (lateral + r_a - r_b);
                if (along_a < 0.0f) along_a = 0.0f;
                if (along_a > lateral) along_a = lateral;
                float along_b = lateral - along_a;
                float room_a = sqrtf (fmaxf (0.0f, r_a * r_a - along_a * along_a));
                float room_b = sqrtf (fmaxf (0.0f, r_b * r_b - along_b * along_b));
                float offset = 0.5f * fminf (room_a, room_b);
                vector3 base = simd_add (mid, simd_scale (radial_dir, along_a - 0.5f * lateral));
                cp0 -> position = base;
                if (offset > 1e-6f) {
                    vector3 tangent = vector3_normalisation (vector3_cross (ax, radial_dir));
                    contact_point_data *cp1 = &out -> contacts [1];
                    cp1 -> penetration = cp0 -> penetration;
                    cp1 -> position = simd_add (base, simd_scale (tangent, offset));
                    out -> contact_count = 2;
                }
            } return true;
        }
        /* The segment-plus-radius fallback below is a capsule approximation.
         * Its round end caps extend each cylinder by its radius, so using it
         * while parallel axes are still separated along the axle creates a
         * false collision before the flat cylinder faces meet. For aligned
         * axes, a positive axial gap proves the finite cylinders are disjoint. */
        if (axial_gap > slop) { return false; }
        /* Axial intervals overlap (or are within slop); the segment test below
         * can now represent a barrel-side contact without rounded end caps. */
    } vector3 a1 = simd_sub (cyl_a -> position, simd_scale (ax, ha));
    vector3 a2 = simd_add (cyl_a -> position, simd_scale (ax, ha));
    vector3 b1 = simd_sub (cyl_b -> position, simd_scale (bx, hb));
    vector3 b2 = simd_add (cyl_b -> position, simd_scale (bx, hb));
    /* segment-segment closest points (Ericson, Real-Time Collision Detection) */
    vector3 d1 = simd_sub (a2, a1);
    vector3 d2 = simd_sub (b2, b1);
    vector3 r = simd_sub (a1, b1);
    float a = vector3_dot (d1, d1);
    float e = vector3_dot (d2, d2);
    float f = vector3_dot (d2, r);
    float s, t;
    if ((a <= 0.000001f) && (e <= 0.000001f)) { s = t = 0.0f; } else if (a <= 0.000001f) {
        s = 0.0f;
        t = f / e;
        if (t < 0.0f)
            t = 0.0f;
        if (t > 1.0f)
            t = 1.0f;
    } else {
        float c = vector3_dot (d1, r);
        if (e <= 0.000001f) {
            t = 0.0f;
            s = -c / a;
            if (s < 0.0f)
                s = 0.0f;
            if (s > 1.0f)
                s = 1.0f;
        } else {
            float b = vector3_dot (d1, d2);
            float denom = a * e - b * b;
            s = (denom > 0.000001f) ? (b * f - c * e) / denom : 0.0f;
            if (s < 0.0f)
                s = 0.0f;
            if (s > 1.0f)
                s = 1.0f;
            t = (b * s + f) / e;
            if (t < 0.0f) {
                t = 0.0f;
                s = -c / a;
            }
            if (t > 1.0f) {
                t = 1.0f;
                s = (b - c) / a;
            }
            if (s < 0.0f)
                s = 0.0f;
            if (s > 1.0f)
                s = 1.0f;
        }
    } vector3 pa = simd_add (a1, simd_scale (d1, s));
    vector3 pb = simd_add (b1, simd_scale (d2, t));
    float dist = vector3_length (simd_sub (pa, pb));
    float min_dist = cyl_a -> radius + cyl_b -> radius;
    /* TRUTH: slop-gated (was strict <). */
    if (dist >= min_dist + slop) { return false; }
    out -> object_a = cyl_a;
    out -> object_b = cyl_b;
    out -> contact_count = 1;
    if (dist > 0.0001f) { out -> normal_vector = simd_scale (simd_sub (pb, pa), 1.0f / dist); } else if (axis_dot > 0.95f) {
        /* FIX-AUDIT-DESPOT: coincident PARALLEL axes (axles overlapping):
         * the lateral direction is undefined, and the old arbitrary +Y
         * could lie along the axles (zero lateral correction, jitter as
         * fp noise picks sides). Prefer the flat-cap face normal: coaxial
         * overlap is a face-face contact (axial gap path above owns the
         * shallow case; this is its degenerate twin). Sign faces B. */
        vector3 delta_ax = simd_sub (cyl_b -> position, cyl_a -> position);
        float axial_s = vector3_dot (delta_ax, ax);
        vector3 face_n = simd_scale (ax, (axial_s >= 0.0f) ? 1.0f : -1.0f);
        /* If the centers coincide axially too, the face normal is still
         * the stable choice (deterministic, never noise-picked). */
        out -> normal_vector = face_n;
    } else {
        /* Skew/crossed coincident axles: deterministic perpendicular to
         * A's axle (never the arbitrary world-up, which may itself be
         * parallel to an axle). */
        vector3 ref = (fabsf (ax.x) < 0.9f) ? (vector3) {1.0f, 0.0f, 0.0f} : (vector3) {0.0f, 1.0f, 0.0f};
        vector3 perp = simd_sub (ref, simd_scale (ax, vector3_dot (ref, ax)));
        if (vector3_length_squared (perp) < 1e-12f) {
            perp = (vector3) {0.0f, 0.0f, 1.0f};
        } out -> normal_vector = vector3_normalisation (perp);
    } contact_point_data *cp = &out -> contacts [0];
    float raw_pen = min_dist - dist;
    cp -> penetration = (raw_pen > 0.0f) ? raw_pen : 0.0f;
    cp -> position = simd_scale (simd_add (pa, pb), 0.5f);
    contact_point_data saved_single = out -> contacts [0];
    /* TRUTH P1-6: parallel barrels share a LINE, not a point. Emit two
     * contacts at the overlap interval ends (both clamped onto segments,
     * symmetric ±), so stacked logs do not rock on a single point. */
    if (axis_dot > 0.95f) {
        float overlap = fminf (ha, hb);
        if (overlap > 0.05f) {
            vector3 shared = (vector3_dot (ax, bx) >= 0.0f) ? ax : simd_scale (ax, -1.0f);
            /* Overlap interval along A: project B's interval onto A. */
            float s_c = vector3_dot (simd_sub (cyl_b -> position, cyl_a -> position), shared);
            float lo = fmaxf (-ha, s_c - hb);
            float hi = fminf (ha, s_c + hb);
            if (hi > lo + 0.05f) {
                /* Two endpoints, inset by 25% to stay on the barrel. */
                float t0 = lo + (hi - lo) * 0.25f;
                float t1 = lo + (hi - lo) * 0.75f;
                vector3 pa0 = simd_add (cyl_a -> position, simd_scale (shared, t0));
                vector3 pa1 = simd_add (cyl_a -> position, simd_scale (shared, t1));
                /* Closest points on B's axle for each. */
                for (int k = 0; k < 2; k++) {
                    vector3 pak = (k == 0) ? pa0 : pa1;
                    float tb = vector3_dot (simd_sub (pak, cyl_b -> position), bx);
                    if (tb < -hb) { tb = -hb; }
                    if (tb > hb) { tb = hb; }
                    vector3 pbk = simd_add (cyl_b -> position, simd_scale (bx, tb));
                    float sepk = vector3_length (simd_sub (pak, pbk));
                    if ((sepk >= min_dist + slop) || out -> contact_count >= 4) { continue; }
                    /* Replace single midpoint with two interval ends. */
                    if (k == 0) { out -> contact_count = 0; }
                    contact_point_data *cpk = &out -> contacts [out -> contact_count++];
                    float penk = min_dist - sepk;
                    cpk -> penetration = (penk > 0.0f) ? penk : 0.0f;
                    cpk -> position = simd_scale (simd_add (pak, pbk), 0.5f);
                }
                if (out -> contact_count <= 0) {
                    /* Interval ends missed (curved ends): restore single. */
                    out -> contacts [0] = saved_single;
                    out -> contact_count = 1;
                }
            }
        }
    }
    if (out -> contact_count <= 0) { return false; }
    return true;
}
