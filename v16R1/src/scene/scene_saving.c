/* Portable POSIX scene persistence: expose POSIX.1-2008 + XSI declarations
 * for mkstemp/fchmod/fdopen/fsync/O_DIRECTORY/O_NOFOLLOW when callers use
 * -std=c11/c17/c2x instead of gnu11.  Windows uses mpe_platform shims. */
#ifndef _WIN32
#ifndef _POSIX_C_SOURCE
#define _POSIX_C_SOURCE 200809L
#endif
#ifndef _XOPEN_SOURCE
#define _XOPEN_SOURCE 700
#endif
#ifndef _DEFAULT_SOURCE
#define _DEFAULT_SOURCE
#endif
#endif

/* GTK4-PREP: zero GUI headers in scene. */
#include "scene_saving.h"
#include "core/mpe_platform.h"
#include "scene_crc.h"
#include "../core/physics_world.h"
#include "../core/rigidbody.h"
#include "../core/mig_hull.h"
#include "../config/mpe_config.h"
#include "../config/mpe_constants.h"
#include "../physics/spring_joint_types.h"
#include "../physics/constraint.h"
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <fcntl.h>
#ifndef MPE_OS_WINDOWS
#include <unistd.h>
#endif
#include <sys/stat.h>
/* Scene format v203: v202 plus a hull-bodies section. This codec writes
 * v203; the frozen mpe_version macro in mpe_constants.h stays 202.
 * Layout (all integers/floats LE):
 *   u32 magic ("MPE3"), u32 version (203), u32 body_count,
 *   bodies[]: u32 type, f32 mass, radius, half_length,
 *     half_extents xyz, position xyz, velocity xyz, angular_velocity xyz,
 *     orientation wxyz, colour xyz, restitution, fric_s, fric_k,
 *     u32 static, u32 object_id, i32 nice_value, u32 sleeping, f32 sleep_timer,
 *     u32 kinematic, u32 generation,
 *   u32 spring_count, springs[]: u32 id_a, id_b, f32 eq, k, c,
 *   u32 revolute_count, revolutes[]: u32 type, id_a, id_b,
 *     anchor_a xyz, anchor_b xyz, axis_a xyz, axis_b xyz,
 *     u32 motor_enabled, f32 target, max_torque,
 *     u32 limits_enabled, f32 limit_min, limit_max,
 *   u32 fixed_count, fixeds[]: u32 type, id_a, id_b,
 *     anchor_a xyz, anchor_b xyz,
 *   u32 distance_count, distances[]: u32 type, id_a, id_b,
 *     anchor_a xyz, anchor_b xyz, f32 rest_length,
 *   u32 prismatic_count, prismatics[]: u32 type, id_a, id_b,
 *     anchor_a xyz, anchor_b xyz, axis_a xyz, axis_b xyz,
 *     u32 motor_enabled, f32 target_speed, max_force,
 *     u32 limits_enabled, f32 limit_min, limit_max,
 *   u32 rope_count, ropes[]: u32 type, id_a, id_b,
 *     anchor_a xyz, anchor_b xyz, f32 rest_length,
 *   u32 composite_count (v201+),
 *   composites[]: u32 owner_object_id, u32 active_part_count,
 *     parts[]: u32 part_type, f32 radius, half_length,
 *       half_extents xyz, position xyz (WORLD), orientation wxyz (WORLD),
 *       f32 mass, fric_s, fric_k, restitution,
 *       u32 is_void (v202+),
 *   u32 hull_count (v203 only),
 *   hulls[]: u32 owner_object_id, u32 kind, f32 size_s, f32 size_h,
 *     u32 analytic, f32 radius,
 *     u32 vert_base, vert_count, face_base, face_count,
 *   u32 crc32 (IEEE, over every preceding byte).
 * Hull records carry the body's catalog kind and the (s,h) spawn stamps
 * already stored on it; the loader rebuilds through physics_world_add_hull
 * so mass/COM/inertia/radius are engine truth. The pool slices are saved
 * for audit provenance only — no geometry is invented from them. v200-v202
 * files have no hull section and still reject type 5 as corruption. */
/* Scene-codec-only version bump: mpe_constants.h is frozen for this brick. */
#define MPE_SCENE_VERSION_HULL 203
static int scene_hull_expected_counts (int kind, int *verts, int *faces) {
    switch (kind) {
    case mpe_hull_shape_prism:      *verts = MIG_HULL_PRISM_VERTS;   *faces = MIG_HULL_PRISM_FACES;   return 1;
    case mpe_hull_shape_pyr4:       *verts = MIG_HULL_PYR4_VERTS;    *faces = MIG_HULL_PYR4_FACES;    return 1;
    case mpe_hull_shape_pyr3:       *verts = MIG_HULL_PYR3_VERTS;    *faces = MIG_HULL_PYR3_FACES;    return 1;
    case mpe_hull_shape_icosa:      *verts = MIG_HULL_ICOSA_VERTS;   *faces = MIG_HULL_ICOSA_FACES;   return 1;
    case mpe_hull_shape_ellipsoid:  *verts = MIG_HULL_ELL_VERTS;     *faces = MIG_HULL_ELL_FACES;     return 1;
    default: return 0;
    }
}
static int scene_hull_body_valid (const physics_world *world, const rigidbody *rb) {
    int expected_verts = 0, expected_faces = 0;
    if ((!world) || (!rb) || (rb -> type != object_hull)) { return 0; }
    if (!scene_hull_expected_counts (rb -> hull_kind, &expected_verts, &expected_faces)) { return 0; }
    if ((rb -> hull_vert_count != expected_verts) || (rb -> hull_face_count != expected_faces) ||
        (rb -> hull_vert_base < 0) || (rb -> hull_face_base < 0) ||
        ((long) rb -> hull_vert_base + (long) rb -> hull_vert_count > (long) world -> hull_vert_count) ||
        ((long) rb -> hull_face_base + (long) rb -> hull_face_count > (long) world -> hull_face_count)) {
        return 0;
    }
    if (!isfinite (rb -> hull_size_s) || !isfinite (rb -> hull_size_h) || !(rb -> hull_size_s > 0.0f)) { return 0; }
    /* add_hull ignores h for the icosahedron; every other kind needs it. */
    if ((rb -> hull_kind != mpe_hull_shape_icosa) && !(rb -> hull_size_h > 0.0f)) { return 0; }
    if (rb -> hull_analytic != (rb -> hull_kind == mpe_hull_shape_ellipsoid ? 1 : 0)) { return 0; }
    if (!isfinite (rb -> radius) || (rb -> radius < 0.01f) || (rb -> radius > 100.0f)) { return 0; }
    if (!isfinite (rb -> mass) || (rb -> mass < 1e-4f) || (rb -> mass > 1e6f)) { return 0; }
    return 1;
}
static int save_vec3 (FILE *f, uint32_t *crc, vector3 v) {return scene_wfloat (f, crc, v.x) && scene_wfloat (f, crc, v.y) && scene_wfloat (f, crc, v.z);}
static int save_quat (FILE *f, uint32_t *crc, vector4 q) {
    return scene_wfloat (f, crc, q.w) && scene_wfloat (f, crc, q.x) && scene_wfloat (f, crc, q.y) &&
           scene_wfloat (f, crc, q.z);
}
static int scene_sync_parent_directory (const char *path) {
#ifdef MPE_OS_WINDOWS
    /* Windows has no dir-fsync; file data was already _commit'ed + renamed
     * (atomic on NTFS via MoveFileEx). Treat as success to avoid turning
     * every save into a durability warning on Windows. */
    (void) path;
    return 1;
#else
    char parent [520];
    size_t length = strlen (path);
    if (length >= sizeof (parent)) { return 0; }
    memcpy (parent, path, length + 1);
    char *slash = strrchr (parent, '/');
    if (!slash) { memcpy (parent, ".", 2); } else if (slash == parent) {
        slash [1] = '\0';
    } else {
        *slash = '\0';
    } int dir_fd = open (parent, O_RDONLY | O_DIRECTORY | O_NOFOLLOW);
    /* DESPOT-2026-10-13: O_DIRECTORY|O_NOFOLLOW (mirrors mpe_config.c) — a
     * symlinked dir fails loudly instead of syncing the wrong target. */
    if (dir_fd < 0) { return 0; }
    int ok = (fsync (dir_fd) == 0);
    if (close (dir_fd) != 0) { ok = 0; }
    return ok;
#endif
}
int save_scene (const char *file_destination_path) {
    /* R3-03: Atomic write. mkstemp + 0600 + fsync + rename: no symlink
     * hijack, no partial file on crash. */
#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "v200 scene format is little-endian; big-endian hosts need byteswap (unimplemented)"
#endif
    if (!file_destination_path || !*file_destination_path) {
        fprintf (stderr, "Error SVF01: null/empty path\n");
        return 0;
    } physics_world *world = physics_world_get_primary ();
    if ((!world) || (world -> body_count < 0) || (world -> body_count > mpe_max_bodies) ||
        ((world -> body_count > 0) && (!world -> bodies))) {
        fprintf (stderr, "Error SVF01: invalid primary world\n");
        return 0;
    }
    /* DESPOT-2026-10-04: refuse to persist a NaN live state. A NaN body
     * faithfully written today is a file the loader will (correctly) veto
     * tomorrow — fail at save time with the live scene still intact, not at
     * load time with the only copy poisoned. */
    for (int svf_i = 0; svf_i < world -> body_count; svf_i++) {
        rigidbody *svf_rb = &world -> bodies [svf_i];
        float svf_vals [] = {svf_rb -> mass,
                            svf_rb -> radius,
                            svf_rb -> position.x,
                            svf_rb -> position.y,
                            svf_rb -> position.z,
                            svf_rb -> velocity.x,
                            svf_rb -> velocity.y,
                            svf_rb -> velocity.z,
                            svf_rb -> angular_velocity.x,
                            svf_rb -> angular_velocity.y,
                            svf_rb -> angular_velocity.z,
                            svf_rb -> orientation.w,
                            svf_rb -> orientation.x,
                            svf_rb -> orientation.y,
                            svf_rb -> orientation.z};
        for (size_t svf_vi = 0; svf_vi < sizeof (svf_vals) / sizeof (svf_vals [0]); svf_vi++) {
            if (!isfinite (svf_vals [svf_vi])) {
                fprintf (stderr, "Error SVF05: body %d has non-finite state; scene NOT saved\n", svf_i);
                return 0;
            }
        }
    }
    /* v203 hull preflight: an unsaveable live hull must fail here with the
     * scene intact (SVF convention), not write a file the loader vetoes. */
    for (int svf_i = 0; svf_i < world -> body_count; svf_i++) {
        if ((world -> bodies [svf_i].type == object_hull) && (!scene_hull_body_valid (world, &world -> bodies [svf_i]))) {
            fprintf (stderr, "Error SVF06: body %d has invalid hull state; scene NOT saved\n", svf_i);
            return 0;
        }
    } char tmp_template [520];
    if (snprintf (tmp_template, sizeof (tmp_template), "%s.XXXXXX", file_destination_path) >=
        (int) sizeof (tmp_template)) {
        fprintf (stderr, "Error SVF01: path too long\n");
        return 0;
    } int tmp_fd = mkstemp (tmp_template);
    if (tmp_fd < 0) {
        fprintf (stderr, "Error SVF01: Could not create temp file\n");
        return 0;
    }
    if (fchmod (tmp_fd, 0600) != 0) {
        close (tmp_fd);
        remove (tmp_template);
        fprintf (stderr, "Error SVF03: Could not secure temp file\n");
        return 0;
    } FILE *f = fdopen (tmp_fd, "wb");
    if (!f) {
        close (tmp_fd);
        remove (tmp_template);
        fprintf (stderr, "Error SVF01: Could not open temp file\n");
        return 0;
    } uint32_t crc = 0xFFFFFFFFu;
    int ok = 1;
    ok = ok && scene_w32 (f, &crc, (uint32_t) mpe_magic);
    ok = ok && scene_w32 (f, &crc, (uint32_t) MPE_SCENE_VERSION_HULL);
    ok = ok && scene_w32 (f, &crc, (uint32_t) (physics_world_get_primary () -> body_count));
    for (int i = 0; ok && (i < (physics_world_get_primary () -> body_count)); i++) {
        rigidbody *rb = &(physics_world_get_primary () -> bodies) [i];
        ok = ok && scene_w32 (f, &crc, (uint32_t) rb -> type);
        ok = ok && scene_wfloat (f, &crc, rb -> mass);
        ok = ok && scene_wfloat (f, &crc, rb -> radius);
        ok = ok && scene_wfloat (f, &crc, rb -> cylinder_half_length);
        ok = ok && save_vec3 (f, &crc, rb -> half_extensions);
        ok = ok && save_vec3 (f, &crc, rb -> position);
        ok = ok && save_vec3 (f, &crc, rb -> velocity);
        ok = ok && save_vec3 (f, &crc, rb -> angular_velocity);
        ok = ok && save_quat (f, &crc, rb -> orientation);
        ok = ok && save_vec3 (f, &crc, rb -> colour);
        ok = ok && scene_wfloat (f, &crc, rb -> restitution);
        ok = ok && scene_wfloat (f, &crc, rb -> friction_static);
        ok = ok && scene_wfloat (f, &crc, rb -> friction_kinetic);
        ok = ok && scene_w32 (f, &crc, rb -> static_state ? 1u : 0u);
        ok = ok && scene_w32 (f, &crc, rb -> object_id); /* MPE_FTC_058 */
        ok = ok && scene_w32 (f, &crc, (uint32_t) rb -> nice_value);
        ok = ok && scene_w32 (f, &crc, rb -> is_sleeping ? 1u : 0u);
        ok = ok && scene_wfloat (f, &crc, rb -> sleep_timer);
        ok = ok && scene_w32 (f, &crc, rb -> kinematic ? 1u : 0u);
        ok = ok && scene_w32 (f, &crc, rb -> object_generation);
    }
    /* FIX-AUDIT: scan the FULL pool, not 0..(physics_world_get_primary()->spring_joint_count). Removal
     * leaves holes (active joints above a removed index), which the old
     * bound silently dropped from saves. */
    int active_springs = 0;
    for (int j = 0; j < mpe_max_joints; j++) {
        if ((physics_world_get_primary () -> spring_joints) [j].is_active) { active_springs++; }
    } ok = ok && scene_w32 (f, &crc, (uint32_t) active_springs);
    for (int j = 0; ok && (j < mpe_max_joints); j++) {
        if (!(physics_world_get_primary () -> spring_joints) [j].is_active) { continue; }
        ok = ok && scene_w32 (f, &crc, (physics_world_get_primary () -> spring_joints) [j].object_id_a);
        ok = ok && scene_w32 (f, &crc, (physics_world_get_primary () -> spring_joints) [j].object_id_b);
        ok = ok && scene_wfloat (f, &crc, (physics_world_get_primary () -> spring_joints) [j].equilibrium_length);
        ok = ok && scene_wfloat (f, &crc, (physics_world_get_primary () -> spring_joints) [j].spring_constant);
        ok = ok && scene_wfloat (f, &crc, (physics_world_get_primary () -> spring_joints) [j].damping_coefficient);
    }
    /* Save all constraint types from the unified constraint pool. */
    int constraint_counts [5] = {0}; /* fixed, distance, prismatic, rope (revolute handled separately) */
    for (int j = 0; j < constraint_pool_capacity (); j++) {
        const constraint *c = constraint_pool_at (physics_world_get_primary (), j);
        if ((c) && (c -> type != constraint_revolute) && (c -> type != constraint_spring)) {
            if (c -> type < constraint_fixed || c -> type > constraint_rope) { continue; }
            constraint_counts [c -> type - constraint_fixed]++;
        }
    }
    /* Fixed constraints */
    ok = ok && scene_w32 (f, &crc, (uint32_t) constraint_counts [constraint_fixed - constraint_fixed]);
    for (int j = 0; ok && (j < constraint_pool_capacity ()); j++) {
        const constraint *c = constraint_pool_at (physics_world_get_primary (), j);
        if ((!c) || (c -> type != constraint_fixed))
            continue;
        ok = ok && scene_w32 (f, &crc, (uint32_t) c -> type);
        ok = ok && scene_w32 (f, &crc, c -> body_id_a);
        ok = ok && scene_w32 (f, &crc, c -> body_id_b);
        ok = ok && save_vec3 (f, &crc, c -> p.fixed.anchor_a);
        ok = ok && save_vec3 (f, &crc, c -> p.fixed.anchor_b);
    }
    /* Distance constraints */
    ok = ok && scene_w32 (f, &crc, (uint32_t) constraint_counts [constraint_distance - constraint_fixed]);
    for (int j = 0; ok && (j < constraint_pool_capacity ()); j++) {
        const constraint *c = constraint_pool_at (physics_world_get_primary (), j);
        if ((!c) || (c -> type != constraint_distance))
            continue;
        ok = ok && scene_w32 (f, &crc, (uint32_t) c -> type);
        ok = ok && scene_w32 (f, &crc, c -> body_id_a);
        ok = ok && scene_w32 (f, &crc, c -> body_id_b);
        ok = ok && save_vec3 (f, &crc, c -> p.distance.anchor_a);
        ok = ok && save_vec3 (f, &crc, c -> p.distance.anchor_b);
        ok = ok && scene_wfloat (f, &crc, c -> p.distance.rest_length);
    }
    /* Prismatic constraints */
    ok = ok && scene_w32 (f, &crc, (uint32_t) constraint_counts [constraint_prismatic - constraint_fixed]);
    for (int j = 0; ok && (j < constraint_pool_capacity ()); j++) {
        const constraint *c = constraint_pool_at (physics_world_get_primary (), j);
        if ((!c) || (c -> type != constraint_prismatic))
            continue;
        ok = ok && scene_w32 (f, &crc, (uint32_t) c -> type);
        ok = ok && scene_w32 (f, &crc, c -> body_id_a);
        ok = ok && scene_w32 (f, &crc, c -> body_id_b);
        ok = ok && save_vec3 (f, &crc, c -> p.prismatic.anchor_a);
        ok = ok && save_vec3 (f, &crc, c -> p.prismatic.anchor_b);
        ok = ok && save_vec3 (f, &crc, c -> p.prismatic.axis_a);
        ok = ok && save_vec3 (f, &crc, c -> p.prismatic.axis_b);
        ok = ok && scene_w32 (f, &crc, c -> p.prismatic.motor_enabled ? 1u : 0u);
        ok = ok && scene_wfloat (f, &crc, c -> p.prismatic.motor_target_speed);
        ok = ok && scene_wfloat (f, &crc, c -> p.prismatic.motor_max_force);
        ok = ok && scene_w32 (f, &crc, c -> p.prismatic.limits_enabled ? 1u : 0u);
        ok = ok && scene_wfloat (f, &crc, c -> p.prismatic.limit_min);
        ok = ok && scene_wfloat (f, &crc, c -> p.prismatic.limit_max);
    }
    /* Rope constraints */
    ok = ok && scene_w32 (f, &crc, (uint32_t) constraint_counts [constraint_rope - constraint_fixed]);
    for (int j = 0; ok && (j < constraint_pool_capacity ()); j++) {
        const constraint *c = constraint_pool_at (physics_world_get_primary (), j);
        if ((!c) || (c -> type != constraint_rope))
            continue;
        ok = ok && scene_w32 (f, &crc, (uint32_t) c -> type);
        ok = ok && scene_w32 (f, &crc, c -> body_id_a);
        ok = ok && scene_w32 (f, &crc, c -> body_id_b);
        ok = ok && save_vec3 (f, &crc, c -> p.rope.anchor_a);
        ok = ok && save_vec3 (f, &crc, c -> p.rope.anchor_b);
        ok = ok && scene_wfloat (f, &crc, c -> p.rope.rest_length);
    }
    /* Revolute constraints (kept for backward compatibility) */
    int active_revolutes = 0;
    for (int j = 0; j < constraint_pool_capacity (); j++) {
        const constraint *c = constraint_pool_at (physics_world_get_primary (), j);
        if ((c) && (c -> type == constraint_revolute)) { active_revolutes++; }
    } ok = ok && scene_w32 (f, &crc, (uint32_t) active_revolutes);
    for (int j = 0; ok && (j < constraint_pool_capacity ()); j++) {
        const constraint *c = constraint_pool_at (physics_world_get_primary (), j);
        if ((!c) || (c -> type != constraint_revolute)) { continue; }
        ok = ok && scene_w32 (f, &crc, (uint32_t) c -> type);
        ok = ok && scene_w32 (f, &crc, c -> body_id_a);
        ok = ok && scene_w32 (f, &crc, c -> body_id_b);
        ok = ok && save_vec3 (f, &crc, c -> p.revolute.anchor_a);
        ok = ok && save_vec3 (f, &crc, c -> p.revolute.anchor_b);
        ok = ok && save_vec3 (f, &crc, c -> p.revolute.axis_a);
        ok = ok && save_vec3 (f, &crc, c -> p.revolute.axis_b);
        ok = ok && scene_w32 (f, &crc, c -> p.revolute.motor_enabled ? 1u : 0u);
        ok = ok && scene_wfloat (f, &crc, c -> p.revolute.motor_target_speed);
        ok = ok && scene_wfloat (f, &crc, c -> p.revolute.motor_max_torque);
        ok = ok && scene_w32 (f, &crc, c -> p.revolute.limits_enabled ? 1u : 0u);
        ok = ok && scene_wfloat (f, &crc, c -> p.revolute.limit_min_rad);
        ok = ok && scene_wfloat (f, &crc, c -> p.revolute.limit_max_rad);
    }
    /* MIG WP3 (v201): composite bodies persist as a dedicated section.
     * The envelope record above already carries the body-level state
     * (type tag, id, generation, velocity, colour, materials, flags);
     * this section carries each composite's ACTIVE part slice expanded
     * to the WORLD frame — the same representation
     * physics_world_add_composite consumes at load, so a saved weld
     * rebuilds through the engine's own compose path and mass/COM/
     * inertia are recomputed as truth, never trusted from the file. */
    int wp3_composite_count = 0;
    for (int i = 0; i < (physics_world_get_primary () -> body_count); i++) {
        if ((physics_world_get_primary () -> bodies) [i].type == object_composite) { wp3_composite_count++; }
    }
    ok = ok && scene_w32 (f, &crc, (uint32_t) wp3_composite_count);
    for (int i = 0; ok && (i < (physics_world_get_primary () -> body_count)); i++) {
        rigidbody *rb = &(physics_world_get_primary () -> bodies) [i];
        if (rb -> type != object_composite) { continue; }
        ok = ok && scene_w32 (f, &crc, rb -> object_id);
        /* Count ACTIVE parts first: inactive pool holes are dead state
         * and must not shift the slice on reload. */
        int wp3_active = 0;
        for (int pi = 0; pi < rb -> composite_part_count; pi++) {
            long slot = (long) rb -> part_base + (long) pi;
            if ((slot < 0) || (slot >= (long) physics_world_get_primary () -> composite_part_count)) { continue; }
            if (physics_world_get_primary () -> composite_parts [slot].active) { wp3_active++; }
        }
        ok = ok && scene_w32 (f, &crc, (uint32_t) wp3_active);
        for (int pi = 0; ok && (pi < rb -> composite_part_count); pi++) {
            long slot = (long) rb -> part_base + (long) pi;
            if ((slot < 0) || (slot >= (long) physics_world_get_primary () -> composite_part_count)) { continue; }
            const composite_part *wp3_part = &physics_world_get_primary () -> composite_parts [slot];
            if (!wp3_part -> active) { continue; }
            /* Part pose out to world frame — the renderer's exact math. */
            vector3 part_pos = vector3_addition (
                rb -> position, vector4_rotate_to_vector3 (rb -> orientation, wp3_part -> local_position));
            vector4 part_ori = vector4_normalisation (vector4_multiplication (rb -> orientation,
                                                                              wp3_part -> local_orientation));
            ok = ok && scene_w32 (f, &crc, (uint32_t) wp3_part -> type);
            ok = ok && scene_wfloat (f, &crc, wp3_part -> radius);
            ok = ok && scene_wfloat (f, &crc, wp3_part -> cylinder_half_length);
            ok = ok && save_vec3 (f, &crc, wp3_part -> half_extensions);
            ok = ok && save_vec3 (f, &crc, part_pos);
            ok = ok && save_quat (f, &crc, part_ori);
            ok = ok && scene_wfloat (f, &crc, wp3_part -> mass);
            ok = ok && scene_wfloat (f, &crc, wp3_part -> friction_static);
            ok = ok && scene_wfloat (f, &crc, wp3_part -> friction_kinetic);
            ok = ok && scene_wfloat (f, &crc, wp3_part -> restitution);
            /* MIG WP7 7.0d (scene v202): per-part is_void flag so void
             * records round-trip through save/load. v201 and older files
             * have no such field; the loader gates on version. */
            ok = ok && scene_w32 (f, &crc, wp3_part -> is_void ? 1u : 0u);
        }
    }
    /* MIG hull persistence (scene v203): the envelope already carries type
     * tag, id/generation, pose, materials and flags. This section carries
     * the catalog kind plus the (s,h) stamps add_hull wrote on the body —
     * the only faithful respawn inputs. Pool slices go out verbatim as
     * provenance; the loader never reconstructs geometry from them. */
    int hull_count = 0;
    for (int i = 0; i < (physics_world_get_primary () -> body_count); i++) {
        if ((physics_world_get_primary () -> bodies) [i].type == object_hull) { hull_count++; }
    }
    ok = ok && scene_w32 (f, &crc, (uint32_t) hull_count);
    for (int i = 0; ok && (i < (physics_world_get_primary () -> body_count)); i++) {
        rigidbody *rb = &(physics_world_get_primary () -> bodies) [i];
        if (rb -> type != object_hull) { continue; }
        ok = ok && scene_w32 (f, &crc, rb -> object_id);
        ok = ok && scene_w32 (f, &crc, (uint32_t) rb -> hull_kind);
        ok = ok && scene_wfloat (f, &crc, rb -> hull_size_s);
        ok = ok && scene_wfloat (f, &crc, rb -> hull_size_h);
        ok = ok && scene_w32 (f, &crc, rb -> hull_analytic ? 1u : 0u);
        ok = ok && scene_wfloat (f, &crc, rb -> radius);
        ok = ok && scene_w32 (f, &crc, (uint32_t) rb -> hull_vert_base);
        ok = ok && scene_w32 (f, &crc, (uint32_t) rb -> hull_vert_count);
        ok = ok && scene_w32 (f, &crc, (uint32_t) rb -> hull_face_base);
        ok = ok && scene_w32 (f, &crc, (uint32_t) rb -> hull_face_count);
    }
    /* Footer CRC over every preceding byte (finalize + raw LE append). */
    uint32_t final_crc = crc ^ 0xFFFFFFFFu;
    if (ok) {
        unsigned char footer [4] = {(unsigned char) (final_crc & 0xFFu), (unsigned char) ((final_crc >> 8) & 0xFFu),
                                   (unsigned char) ((final_crc >> 16) & 0xFFu),
                                   (unsigned char) ((final_crc >> 24) & 0xFFu)};
        ok = (fwrite (footer, 1, 4, f) == 4);
    }
    /* Fail the save if any buffered write errored. */
    if ((!ok) || ferror (f)) {
        fprintf (stderr, "Error SVF03: Write failure\n");
        fclose (f);
        remove (tmp_template);
        return 0;
    }
    /* Surface delayed filesystem failures before publishing the staged file. */
    if ((fflush (f) != 0) || ferror (f)) { ok = 0; }
    int fsync_fd = fileno (f);
    if ((fsync_fd < 0) || (fsync (fsync_fd) != 0)) { ok = 0; }
    if (fclose (f) != 0) { ok = 0; }
    if (!ok) {
        fprintf (stderr, "Error SVF03: Flush or sync failure\n");
        remove (tmp_template);
        return 0;
    }
    /* R3-03: Atomic rename over the target */
    if (rename (tmp_template, file_destination_path) != 0) {
        fprintf (stderr, "Error SVF02: Could not rename temp file\n");
        remove (tmp_template);
        return 0;
    }
    if (!scene_sync_parent_directory (file_destination_path)) {
        /* FIX-AUDIT-DESPOT: the scene bytes are durable (fsync'd + renamed);
         * only the directory entry is not. Failing the whole save (return 0)
         * lied to callers and risked retry loops overwriting a good file.
         * Return 2 = success with durability warning (see scene_saving.h). */
        fprintf (stderr,
                 "Error SVF04: Scene replaced, but parent-directory sync failed; crash durability is uncertain\n");
        return 2;
    } return 1;
}
