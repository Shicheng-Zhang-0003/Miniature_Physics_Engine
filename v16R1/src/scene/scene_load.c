/* GTK4-PREP: zero GUI headers in scene. */
#include "scene_load.h"
#include "scene_init.h"
#include "scene_id_remap.h" /* MPE_FTC_058 */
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
#include <limits.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
/* Scene-codec-only version bump: mpe_constants.h is frozen for this brick. */
#define MPE_SCENE_VERSION_HULL 203
/* DESPOT-2026-09-26: legacy (<=v153) structs were written native-order.
 * This is LE-exact because scene_saving.c hard-fails compilation on
 * big-endian hosts (#error), so native == LE on every buildable target.
 * v200+ uses explicit-LE field codecs; do not "fix" these to byteswap
 * without also versioning the legacy files (they are LE dumps). */
static int read_float (FILE *f, float *v) {return fread (v, sizeof (float), 1, f) == 1;}
static int read_int (FILE *f, int32_t *v) {return fread (v, sizeof (int32_t), 1, f) == 1;}
static int read_vec3 (FILE *f, vector3 *v) {return fread (v, sizeof (vector3), 1, f) == 1;}
static int read_vec4 (FILE *f, vector4 *v) {return fread (v, sizeof (vector4), 1, f) == 1;}
/* R3-02: Staged scene load.
 *
 * The previous implementation called scene_clear() before reading the
 * bodies. A truncated or corrupt file would destroy the live scene and
 * replace it with a partial one.
 *
 * This implementation reads everything into a staging buffer first.
 * Only if the entire file reads successfully does it clear the scene
 * and commit. On any failure the live scene is untouched.
 */
/* Staged joint data read from file before committing. */
typedef struct {
    uint32_t id_a;
    uint32_t id_b;
    float eq;
    float k;
    float c;
} staged_joint;
/* Staged v200 revolute data (mirrors (physics_world_get_primary()->revolute_constraints) entries). */
typedef struct {
    uint32_t type;
    uint32_t id_a;
    uint32_t id_b;
    vector3 anchor_a;
    vector3 anchor_b;
    vector3 axis_a;
    vector3 axis_b;
    uint32_t motor_enabled;
    float motor_target;
    float motor_max_torque;
    uint32_t limits_enabled;
    float limit_min;
    float limit_max;
} staged_revolute;
/* Staged fixed constraint data. */
typedef struct {
    uint32_t type;
    uint32_t id_a;
    uint32_t id_b;
    vector3 anchor_a;
    vector3 anchor_b;
} staged_fixed;
/* Staged distance constraint data. */
typedef struct {
    uint32_t type;
    uint32_t id_a;
    uint32_t id_b;
    vector3 anchor_a;
    vector3 anchor_b;
    float rest_length;
} staged_distance;
/* Staged prismatic constraint data. */
typedef struct {
    uint32_t type;
    uint32_t id_a;
    uint32_t id_b;
    vector3 anchor_a;
    vector3 anchor_b;
    vector3 axis_a;
    vector3 axis_b;
    uint32_t motor_enabled;
    float motor_target_speed;
    float motor_max_force;
    uint32_t limits_enabled;
    float limit_min;
    float limit_max;
} staged_prismatic;
/* Staged rope constraint data. */
typedef struct {
    uint32_t type;
    uint32_t id_a;
    uint32_t id_b;
    vector3 anchor_a;
    vector3 anchor_b;
    float rest_length;
} staged_rope;
static int scene_load_vec3 (FILE *f, uint32_t *crc, vector3 *v) {return scene_rfloat (f, crc, &v -> x) && scene_rfloat (f, crc, &v -> y) && scene_rfloat (f, crc, &v -> z);}
static int scene_load_quat (FILE *f, uint32_t *crc, vector4 *q) {
    return scene_rfloat (f, crc, &q -> w) && scene_rfloat (f, crc, &q -> x) && scene_rfloat (f, crc, &q -> y) &&
           scene_rfloat (f, crc, &q -> z);
}
static bool scene_vec3_finite (vector3 v) {return isfinite (v.x) && isfinite (v.y) && isfinite (v.z);}
static bool scene_vec3_axis_valid (vector3 v) {
    float length_squared = vector3_length_squared (v);
    return isfinite (length_squared) && length_squared >= 1e-12f;
}
static bool scene_id_in_staged (const int32_t *staged_ids, int staged_count, uint32_t id) {
    if (id == 0) { return false; }
    for (int i = 0; i < staged_count; i++) {
        if ((uint32_t) staged_ids [i] == id) { return true; }
    } return false;
} /* Scene format v200 reader. The caller has consumed magic+version; the file
 * position is at body_count. Same staged discipline as the legacy path:
 * everything validates (including the CRC32 footer) before the live scene
 * is touched. IDs are preserved verbatim (no remap); the allocator is
 * advanced past them. Returns 1 on commit, 0 leaving the scene untouched. */
/* MIG WP3 (v201): staging record for one composite body. The envelope
 * body record supplies the dynamic state; the composites section
 * supplies the world-frame part slice. The body itself is NEVER trusted
 * from the file — it is rebuilt at commit through
 * physics_world_add_composite, so mass/COM/inertia are recomputed as
 * engine truth. Part cap mirrors the engine's per-assembly cap. */
typedef struct {
    uint32_t owner_id;
    int part_count;   /* from the section; 0 = no usable slice yet */
    int has_parts;    /* section entry matched this envelope */
    mig_part parts [mpe_composite_max_parts];
    float fric_s [mpe_composite_max_parts], fric_k [mpe_composite_max_parts],
          rest_e [mpe_composite_max_parts]; /* per-part carry */
    vector3 velocity, angular_velocity, colour;
    float restitution, friction_static, friction_kinetic, sleep_timer;
    uint32_t nice_value, object_generation;
    int is_static, is_kinematic, is_sleeping;
} staged_composite;

/* MIG hull persistence (scene v203): like composites, the envelope body
 * record supplies dynamic state + identity while the hull section supplies
 * the catalog kind and (s,h) stamps. The body is rebuilt at commit through
 * physics_world_add_hull — mass/COM/inertia/radius are recomputed as engine
 * truth. Pool slices are accepted for provenance but never used as geometry. */
typedef struct {
    uint32_t owner_id;
    int kind;
    float size_s, size_h;
    int analytic;
    float radius;
    int vert_base, vert_count, face_base, face_count;
    int has_record;
    float mass;
    vector3 position, velocity, angular_velocity, colour;
    vector4 orientation;
    float restitution, friction_static, friction_kinetic, sleep_timer;
    uint32_t nice_value, object_generation;
    int is_static, is_kinematic, is_sleeping;
} staged_hull;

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

static int scene_loading_sectioned (FILE *f, uint32_t header_crc, int32_t version) {
    uint32_t crc = header_crc;
    uint32_t body_count_u = 0;
    if (!scene_r32 (f, &crc, &body_count_u)) { return 0; }
    if ((body_count_u > (uint32_t) mpe_max_bodies)) { return 0; }
    int count = (int) body_count_u;
    if (count == 0) {
        /* Empty scene round-trips: valid header + zero bodies + joints + CRC. */
        /* Fall through to section parsing with zero bodies. */
    }
    /* Allocate at least 1 element even for count==0 (malloc(0) may
     * return NULL on some platforms, which would abort the load). */
    int alloc_count = count > 0 ? count : 1;
    rigidbody *staged_bodies = (rigidbody *) malloc ((size_t) alloc_count * sizeof (rigidbody));
    int32_t *staged_ids = (int32_t *) malloc ((size_t) alloc_count * sizeof (int32_t));
    if ((!staged_bodies) || (!staged_ids)) {
        free (staged_bodies);
        free (staged_ids);
        return 0;
    }
    for (int i = 0; i < count; i++) {
        staged_ids [i] = 0;
    } int staged_body_count = 0;
    /* MIG WP3 (v201): composite staging. Worst case every record is a
     * composite; flags map file ordinal -> staged_composite index (-1 =
     * primitive). v200 keeps these empty and vetoes type 4 below. */
    staged_composite *staged_comps = NULL;
    int staged_comp_count = 0;
    int *staged_comp_index = (int *) malloc ((size_t) alloc_count * sizeof (int));
    if (!staged_comp_index) {
        free (staged_bodies);
        free (staged_ids);
        return 0;
    }
    for (int i = 0; i < count; i++) { staged_comp_index [i] = -1; }
    staged_comps = (staged_composite *) malloc ((size_t) alloc_count * sizeof (staged_composite));
    if (!staged_comps) {
        free (staged_bodies);
        free (staged_ids);
        free (staged_comp_index);
        return 0;
    }
    for (int i = 0; i < alloc_count; i++) { memset (&staged_comps [i], 0, sizeof (staged_composite)); }
    /* MIG hull (v203): same ordinal mapping as composites; a v200-v202 file
     * leaves these empty because type 5 is vetoed below. */
    staged_hull *staged_hulls = NULL;
    int staged_hull_count = 0;
    int *staged_hull_index = NULL;
    staged_hull_index = (int *) malloc ((size_t) alloc_count * sizeof (int));
    if (!staged_hull_index) {
        free (staged_bodies);
        free (staged_ids);
        free (staged_comp_index);
        free (staged_comps);
        return 0;
    }
    for (int i = 0; i < count; i++) { staged_hull_index [i] = -1; }
    staged_hulls = (staged_hull *) malloc ((size_t) alloc_count * sizeof (staged_hull));
    if (!staged_hulls) {
        free (staged_bodies);
        free (staged_ids);
        free (staged_comp_index);
        free (staged_comps);
        free (staged_hull_index);
        return 0;
    }
    for (int i = 0; i < alloc_count; i++) { memset (&staged_hulls [i], 0, sizeof (staged_hull)); }
    int body_ok = 1;
    for (int i = 0; (i < count) && body_ok; i++) {
        uint32_t type_u = 0, static_u = 0, id_u = 0, nice_u = 0, sleep_u = 0, kin_u = 0, gen_u = 0;
        float mass = 0.0f, radius = 0.0f, half_len = 0.0f;
        float sleep_timer_f = 0.0f;
        vector3 half_ext = {0.0f, 0.0f, 0.0f};
        vector3 pos = {0.0f, 0.0f, 0.0f}, vel = {0.0f, 0.0f, 0.0f}, ang = {0.0f, 0.0f, 0.0f};
        vector4 orient = {1.0f, 0.0f, 0.0f, 0.0f};
        vector3 colour = {0.0f, 0.0f, 0.0f};
        float rest = 0.0f, fs = 0.0f, fk = 0.0f;
        body_ok = body_ok && scene_r32 (f, &crc, &type_u);
        body_ok = body_ok && scene_rfloat (f, &crc, &mass);
        body_ok = body_ok && scene_rfloat (f, &crc, &radius);
        body_ok = body_ok && scene_rfloat (f, &crc, &half_len);
        body_ok = body_ok && scene_load_vec3 (f, &crc, &half_ext);
        body_ok = body_ok && scene_load_vec3 (f, &crc, &pos);
        body_ok = body_ok && scene_load_vec3 (f, &crc, &vel);
        body_ok = body_ok && scene_load_vec3 (f, &crc, &ang);
        body_ok = body_ok && scene_load_quat (f, &crc, &orient);
        body_ok = body_ok && scene_load_vec3 (f, &crc, &colour);
        body_ok = body_ok && scene_rfloat (f, &crc, &rest);
        body_ok = body_ok && scene_rfloat (f, &crc, &fs);
        body_ok = body_ok && scene_rfloat (f, &crc, &fk);
        body_ok = body_ok && scene_r32 (f, &crc, &static_u);
        body_ok = body_ok && scene_r32 (f, &crc, &id_u);
        body_ok = body_ok && scene_r32 (f, &crc, &nice_u);
        body_ok = body_ok && scene_r32 (f, &crc, &sleep_u);
        body_ok = body_ok && scene_rfloat (f, &crc, &sleep_timer_f);
        body_ok = body_ok && scene_r32 (f, &crc, &kin_u);
        body_ok = body_ok && scene_r32 (f, &crc, &gen_u);
        if (!body_ok) { break; }
        /* Structural validation (CRC gates corruption; this gates logic).
         * object_custom persists as bare type tag (no plugin blob yet):
         * accept and init as sphere placeholder so one custom body never
         * vetoes the whole file. Full blob persistence is future work.
         * MIG WP3: v201 files also accept object_composite (4) — its
         * geometry lives in the composites section, the body is rebuilt
         * at commit. v200 keeps the stricter veto (its files never
         * carried composites; a type 4 there is corruption). v203 adds
         * object_hull (5); v202 and older still veto it as corruption. */
        uint32_t max_type_u = (version >= MPE_SCENE_VERSION_HULL)
            ? (uint32_t) object_hull
            : ((version >= 201) ? (uint32_t) object_composite : (uint32_t) object_custom);
        if ((type_u > max_type_u) || (id_u == 0) || (gen_u == 0) || (static_u > 1u) || (sleep_u > 1u) ||
            (kin_u > 1u) || (nice_u > (uint32_t) INT_MAX) || (!isfinite (mass)) || (mass < 0.0f) ||
            (sleep_timer_f < 0.0f)) {
            body_ok = 0;
            break;
        }
        /* Full float validation: NaN/Inf pos/vel/ang/orient/colour/material
         * must veto the file, never poison the live world. Zero-quat vetoed
         * (normalisation would yield identity, hiding corruption). */
        {
            float vals [] = {pos.x, pos.y, pos.z, vel.x, vel.y, vel.z, ang.x,
                            ang.y, ang.z, orient.w, orient.x, orient.y, orient.z, colour.x,
                            colour.y, colour.z, rest, fs, fk, sleep_timer_f, radius,
                            half_len, half_ext.x, half_ext.y, half_ext.z};
            bool all_fin = true;
            for (size_t vi = 0; vi < sizeof (vals) / sizeof (vals [0]); vi++) {
                if (!isfinite (vals [vi])) {
                    all_fin = false;
                    break;
                }
            }
            double q2 = (double) orient.w * orient.w + (double) orient.x * orient.x + (double) orient.y * orient.y +
                        (double) orient.z * orient.z;
            if (!all_fin || !(q2 > 1e-12) || fabsf (pos.x) > 1e6f || fabsf (pos.y) > 1e6f || fabsf (pos.z) > 1e6f) {
                body_ok = 0;
                break;
            }
            if ((type_u == (uint32_t) object_sphere && !(radius > 0.0f)) ||
                (type_u == (uint32_t) object_cube &&
                 (!(half_ext.x > 0.0f) || !(half_ext.y > 0.0f) || !(half_ext.z > 0.0f))) ||
                (type_u == (uint32_t) object_cylinder && (!(radius > 0.0f) || !(half_len > 0.0f))) ||
                (type_u == (uint32_t) object_custom && !(radius > 0.0f))) {
                body_ok = 0;
                break;
            }
        }
        /* Duplicate-ID veto: staged file with cloned IDs would alias the
         * id_cache and mis-wire joints. */
        for (int di = 0; di < i; di++) {
            if (staged_ids [di] == (int32_t) id_u) {
                body_ok = 0;
                break;
            }
        }
        if (!body_ok) { break; }
        object_type type = (object_type) type_u;
        if (type == object_composite) {
            /* MIG WP3 (v201): stage the ENVELOPE only — dynamic state +
             * identity. No rigidbody is initialised here (the commit
             * rebuilds the body from the composites section through the
             * engine's compose path); staged_bodies [i] stays untouched
             * and the commit skips this ordinal. */
            staged_composite *sc = &staged_comps [staged_comp_count];
            sc -> owner_id = id_u;
            sc -> part_count = 0;
            sc -> has_parts = 0;
            sc -> velocity = vel;
            sc -> angular_velocity = ang;
            sc -> colour = colour;
            sc -> restitution = rest;
            sc -> friction_static = fs;
            sc -> friction_kinetic = fk;
            sc -> sleep_timer = sleep_timer_f;
            sc -> nice_value = nice_u;
            sc -> object_generation = gen_u;
            sc -> is_static = (static_u != 0);
            sc -> is_kinematic = (kin_u != 0);
            sc -> is_sleeping = (sleep_u != 0);
            staged_comp_index [i] = staged_comp_count;
            staged_comp_count++;
            staged_ids [i] = (int32_t) id_u;
            staged_body_count++;
            continue;
        }
        if (type == object_hull) {
            /* v203: stage the ENVELOPE only. The hull section supplies kind
             * + (s,h); the commit rebuilds through physics_world_add_hull so
             * mass/COM/inertia/radius are engine truth, never file truth. */
            staged_hull *sh = &staged_hulls [staged_hull_count];
            sh -> owner_id = id_u;
            sh -> mass = mass;
            sh -> position = pos;
            sh -> orientation = orient;
            sh -> velocity = vel;
            sh -> angular_velocity = ang;
            sh -> colour = colour;
            sh -> restitution = rest;
            sh -> friction_static = fs;
            sh -> friction_kinetic = fk;
            sh -> sleep_timer = sleep_timer_f;
            sh -> nice_value = nice_u;
            sh -> object_generation = gen_u;
            sh -> is_static = (static_u != 0);
            sh -> is_kinematic = (kin_u != 0);
            sh -> is_sleeping = (sleep_u != 0);
            staged_hull_index [i] = staged_hull_count;
            staged_hull_count++;
            staged_ids [i] = (int32_t) id_u;
            staged_body_count++;
            continue;
        }
        if (type == object_cube) { rigidbody_initialisation_cube (&staged_bodies [i], pos, half_ext, mass); } else if (type == object_cylinder) {
            rigidbody_initialisation_cylinder (&staged_bodies [i], radius, half_len, mass, pos);
        } else if (type == object_custom) {
            /* FIX-AUDIT-DESPOT: v200 carries NO custom blob (no custom_shape,
             * no plugin state) — only the bare type tag + radius. There is
             * no faithful restore: this LOUD placeholder keeps the file
             * loadable (one custom never vetoes the whole scene) but says
             * so on stderr per body, with the staged orientation preserved
             * below (the old code forced identity, hiding corruption).
             * Full blob persistence is future work; until then customs do
             * NOT round-trip. */
            fprintf (stderr,
                     "[scene] v200 custom body id %u: no plugin blob in format; "
                     "restored as capsule placeholder (custom_shape=100, radius kept). "
                     "Custom bodies do not round-trip.\n",
                     id_u);
            memset (&staged_bodies [i], 0, sizeof (staged_bodies [i]));
            staged_bodies [i].type = object_custom;
            staged_bodies [i].custom_shape = 100;
            staged_bodies [i].radius = (isfinite (radius) && radius > 0.0f) ? radius : 0.5f;
            staged_bodies [i].mass = mass;
            staged_bodies [i].inverse_mass = (mass > 0.0f) ? 1.0f / mass : 0.0f;
            staged_bodies [i].position = pos;
            staged_bodies [i].orientation = vector4_identity ();
            staged_bodies [i].half_extensions =
                (vector3) {staged_bodies [i].radius, staged_bodies [i].radius, staged_bodies [i].radius};
        } else {
            rigidbody_initialisation_sphere (&staged_bodies [i], radius, mass, pos);
        } staged_bodies [i].velocity = vel;
        staged_bodies [i].angular_velocity = ang;
        staged_bodies [i].orientation = vector4_normalisation (orient);
        staged_bodies [i].colour = colour;
        staged_bodies [i].restitution = rest;
        staged_bodies [i].friction_static = fs;
        staged_bodies [i].friction_kinetic = fk;
        staged_bodies [i].nice_value = (int) nice_u;
        staged_bodies [i].object_id = id_u;
        staged_bodies [i].object_generation = gen_u;
        if (static_u != 0) { rigidbody_set_static (&staged_bodies [i], true); } else { rigidbody_set_static (&staged_bodies [i], false); }
        if (kin_u != 0) { rigidbody_set_kinematic (&staged_bodies [i], true); }
        if ((sleep_u != 0) && (!staged_bodies [i].static_state) && (!staged_bodies [i].kinematic)) {
            staged_bodies [i].is_sleeping = true;
            staged_bodies [i].sleep_timer = sleep_timer_f;
            staged_bodies [i].velocity = vector3_zero ();
            staged_bodies [i].angular_velocity = vector3_zero ();
        } rigidbody_sanitize (&staged_bodies [i]);
        /* Sanitize repairs out-of-range material values but must not
         * renumber a preserved identity. */
        staged_bodies [i].object_id = id_u;
        staged_bodies [i].object_generation = gen_u;
        staged_ids [i] = (int32_t) id_u;
        staged_body_count++;
    }
    /* Springs (validated against staged IDs; dangling entries dropped). */
    uint32_t spring_count_u = 0;
    staged_joint *staged_springs = NULL;
    int staged_spring_count = 0;
    /* DESPOT-2026-10-04: every dropped staged entry across all six sections
     * is counted and reported once before commit (a file that silently
     * sheds joints is corruption the operator must see). */
    int dropped_staged = 0;
    int springs_ok = body_ok;
    if (springs_ok) { springs_ok = springs_ok && scene_r32 (f, &crc, &spring_count_u); }
    if (springs_ok && (spring_count_u > 0) && (spring_count_u <= (uint32_t) mpe_max_joints)) {
        staged_springs = (staged_joint *) malloc ((size_t) spring_count_u * sizeof (staged_joint));
        if (!staged_springs) { springs_ok = 0; }
    } else if (springs_ok && (spring_count_u > (uint32_t) mpe_max_joints)) { springs_ok = 0; }
    for (uint32_t j = 0; springs_ok && (j < spring_count_u); j++) {
        uint32_t id_a = 0, id_b = 0;
        float eq = 0.0f, k = 0.0f, c = 0.0f;
        springs_ok = springs_ok && scene_r32 (f, &crc, &id_a);
        springs_ok = springs_ok && scene_r32 (f, &crc, &id_b);
        springs_ok = springs_ok && scene_rfloat (f, &crc, &eq);
        springs_ok = springs_ok && scene_rfloat (f, &crc, &k);
        springs_ok = springs_ok && scene_rfloat (f, &crc, &c);
        if (!springs_ok) { break; }
        if ((id_a == 0) || (id_a == id_b) || (!scene_id_in_staged (staged_ids, staged_body_count, id_a)) ||
            (!scene_id_in_staged (staged_ids, staged_body_count, id_b)) || (!isfinite (eq)) || (!isfinite (k)) ||
            (!isfinite (c)) || (eq < 0.0f) || (k < 0.0f) || (c < 0.0f)) {
            dropped_staged++;
            continue;
        } staged_springs [staged_spring_count].id_a = id_a;
        staged_springs [staged_spring_count].id_b = id_b;
        staged_springs [staged_spring_count].eq = (eq < 0.0f) ? 0.0f : eq;
        staged_springs [staged_spring_count].k = k;
        staged_springs [staged_spring_count].c = c;
        staged_spring_count++;
    }
    /* Fixed constraints (v200+). */
    uint32_t fixed_count_u = 0;
    staged_fixed *staged_fixeds = NULL;
    int staged_fixed_count = 0;
    int fixed_ok = springs_ok;
    if (fixed_ok) { fixed_ok = fixed_ok && scene_r32 (f, &crc, &fixed_count_u); }
    if (fixed_ok && (fixed_count_u > 0) && (fixed_count_u <= (uint32_t) mpe_max_joints)) {
        staged_fixeds = (staged_fixed *) malloc ((size_t) fixed_count_u * sizeof (staged_fixed));
        if (!staged_fixeds) { fixed_ok = 0; }
    } else if (fixed_ok && (fixed_count_u > (uint32_t) mpe_max_joints)) { fixed_ok = 0; }
    for (uint32_t j = 0; fixed_ok && (j < fixed_count_u); j++) {
        staged_fixed fc;
        fixed_ok = fixed_ok && scene_r32 (f, &crc, &fc.type);
        fixed_ok = fixed_ok && scene_r32 (f, &crc, &fc.id_a);
        fixed_ok = fixed_ok && scene_r32 (f, &crc, &fc.id_b);
        fixed_ok = fixed_ok && scene_load_vec3 (f, &crc, &fc.anchor_a);
        fixed_ok = fixed_ok && scene_load_vec3 (f, &crc, &fc.anchor_b);
        if (!fixed_ok)
            break;
        if ((fc.type != (uint32_t) constraint_fixed) || (fc.id_a == 0) || (fc.id_a == fc.id_b) ||
            (!scene_id_in_staged (staged_ids, staged_body_count, fc.id_a)) ||
            (!scene_id_in_staged (staged_ids, staged_body_count, fc.id_b)) || (!scene_vec3_finite (fc.anchor_a)) ||
            (!scene_vec3_finite (fc.anchor_b))) {
            dropped_staged++;
            continue;
        } staged_fixeds [staged_fixed_count++] = fc;
    }
    /* Distance constraints (v200+). */
    uint32_t dist_count_u = 0;
    staged_distance *staged_dists = NULL;
    int staged_dist_count = 0;
    int dist_ok = fixed_ok;
    if (dist_ok) { dist_ok = dist_ok && scene_r32 (f, &crc, &dist_count_u); }
    if (dist_ok && (dist_count_u > 0) && (dist_count_u <= (uint32_t) mpe_max_joints)) {
        staged_dists = (staged_distance *) malloc ((size_t) dist_count_u * sizeof (staged_distance));
        if (!staged_dists) { dist_ok = 0; }
    } else if (dist_ok && (dist_count_u > (uint32_t) mpe_max_joints)) { dist_ok = 0; }
    for (uint32_t j = 0; dist_ok && (j < dist_count_u); j++) {
        staged_distance dc;
        dist_ok = dist_ok && scene_r32 (f, &crc, &dc.type);
        dist_ok = dist_ok && scene_r32 (f, &crc, &dc.id_a);
        dist_ok = dist_ok && scene_r32 (f, &crc, &dc.id_b);
        dist_ok = dist_ok && scene_load_vec3 (f, &crc, &dc.anchor_a);
        dist_ok = dist_ok && scene_load_vec3 (f, &crc, &dc.anchor_b);
        dist_ok = dist_ok && scene_rfloat (f, &crc, &dc.rest_length);
        if (!dist_ok)
            break;
        if ((dc.type != (uint32_t) constraint_distance) || (dc.id_a == 0) || (dc.id_a == dc.id_b) ||
            (!scene_id_in_staged (staged_ids, staged_body_count, dc.id_a)) ||
            (!scene_id_in_staged (staged_ids, staged_body_count, dc.id_b)) || (!scene_vec3_finite (dc.anchor_a)) ||
            (!scene_vec3_finite (dc.anchor_b)) || (!isfinite (dc.rest_length)) || (dc.rest_length < 0.0f)) {
            dropped_staged++;
            continue;
        } staged_dists [staged_dist_count++] = dc;
    }
    /* Prismatic constraints (v200+). */
    uint32_t prism_count_u = 0;
    staged_prismatic *staged_prisms = NULL;
    int staged_prism_count = 0;
    int prism_ok = dist_ok;
    if (prism_ok) { prism_ok = prism_ok && scene_r32 (f, &crc, &prism_count_u); }
    if (prism_ok && (prism_count_u > 0) && (prism_count_u <= (uint32_t) mpe_max_joints)) {
        staged_prisms = (staged_prismatic *) malloc ((size_t) prism_count_u * sizeof (staged_prismatic));
        if (!staged_prisms) { prism_ok = 0; }
    } else if (prism_ok && (prism_count_u > (uint32_t) mpe_max_joints)) { prism_ok = 0; }
    for (uint32_t j = 0; prism_ok && (j < prism_count_u); j++) {
        staged_prismatic pc;
        uint32_t motor_u = 0, limits_u = 0;
        prism_ok = prism_ok && scene_r32 (f, &crc, &pc.type);
        prism_ok = prism_ok && scene_r32 (f, &crc, &pc.id_a);
        prism_ok = prism_ok && scene_r32 (f, &crc, &pc.id_b);
        prism_ok = prism_ok && scene_load_vec3 (f, &crc, &pc.anchor_a);
        prism_ok = prism_ok && scene_load_vec3 (f, &crc, &pc.anchor_b);
        prism_ok = prism_ok && scene_load_vec3 (f, &crc, &pc.axis_a);
        prism_ok = prism_ok && scene_load_vec3 (f, &crc, &pc.axis_b);
        prism_ok = prism_ok && scene_r32 (f, &crc, &motor_u);
        prism_ok = prism_ok && scene_rfloat (f, &crc, &pc.motor_target_speed);
        prism_ok = prism_ok && scene_rfloat (f, &crc, &pc.motor_max_force);
        prism_ok = prism_ok && scene_r32 (f, &crc, &limits_u);
        prism_ok = prism_ok && scene_rfloat (f, &crc, &pc.limit_min);
        prism_ok = prism_ok && scene_rfloat (f, &crc, &pc.limit_max);
        if (!prism_ok)
            break;
        pc.motor_enabled = motor_u;
        pc.limits_enabled = limits_u;
        if ((pc.type != (uint32_t) constraint_prismatic) || (pc.id_a == 0) || (pc.id_a == pc.id_b) ||
            (!scene_id_in_staged (staged_ids, staged_body_count, pc.id_a)) ||
            (!scene_id_in_staged (staged_ids, staged_body_count, pc.id_b)) || (!scene_vec3_finite (pc.anchor_a)) ||
            (!scene_vec3_finite (pc.anchor_b)) || (!scene_vec3_finite (pc.axis_a)) ||
            (!scene_vec3_finite (pc.axis_b)) || (!scene_vec3_axis_valid (pc.axis_a)) ||
            (!isfinite (pc.motor_target_speed)) || (!isfinite (pc.motor_max_force)) || (pc.motor_max_force < 0.0f) ||
            (!isfinite (pc.limit_min)) || (!isfinite (pc.limit_max)) ||
            (pc.limits_enabled && pc.limit_min > pc.limit_max)) {
            dropped_staged++;
            continue;
        } staged_prisms [staged_prism_count++] = pc;
    }
    /* Rope constraints (v200+). */
    uint32_t rope_count_u = 0;
    staged_rope *staged_ropes = NULL;
    int staged_rope_count = 0;
    int rope_ok = prism_ok;
    if (rope_ok) { rope_ok = rope_ok && scene_r32 (f, &crc, &rope_count_u); }
    if (rope_ok && (rope_count_u > 0) && (rope_count_u <= (uint32_t) mpe_max_joints)) {
        staged_ropes = (staged_rope *) malloc ((size_t) rope_count_u * sizeof (staged_rope));
        if (!staged_ropes) { rope_ok = 0; }
    } else if (rope_ok && (rope_count_u > (uint32_t) mpe_max_joints)) { rope_ok = 0; }
    for (uint32_t j = 0; rope_ok && (j < rope_count_u); j++) {
        staged_rope rc;
        rope_ok = rope_ok && scene_r32 (f, &crc, &rc.type);
        rope_ok = rope_ok && scene_r32 (f, &crc, &rc.id_a);
        rope_ok = rope_ok && scene_r32 (f, &crc, &rc.id_b);
        rope_ok = rope_ok && scene_load_vec3 (f, &crc, &rc.anchor_a);
        rope_ok = rope_ok && scene_load_vec3 (f, &crc, &rc.anchor_b);
        rope_ok = rope_ok && scene_rfloat (f, &crc, &rc.rest_length);
        if (!rope_ok)
            break;
        if ((rc.type != (uint32_t) constraint_rope) || (rc.id_a == 0) || (rc.id_a == rc.id_b) ||
            (!scene_id_in_staged (staged_ids, staged_body_count, rc.id_a)) ||
            (!scene_id_in_staged (staged_ids, staged_body_count, rc.id_b)) || (!scene_vec3_finite (rc.anchor_a)) ||
            (!scene_vec3_finite (rc.anchor_b)) || (!isfinite (rc.rest_length)) || (rc.rest_length < 0.0f)) {
            dropped_staged++;
            continue;
        } staged_ropes [staged_rope_count++] = rc;
    }
    /* Revolute constraints (v200+, kept for backward compatibility). */
    uint32_t rev_count_u = 0;
    staged_revolute *staged_revs = NULL;
    int staged_rev_count = 0;
    int revs_ok = rope_ok;
    if (revs_ok) { revs_ok = revs_ok && scene_r32 (f, &crc, &rev_count_u); }
    if (revs_ok && (rev_count_u > 0) && (rev_count_u <= (uint32_t) mpe_max_joints)) {
        staged_revs = (staged_revolute *) malloc ((size_t) rev_count_u * sizeof (staged_revolute));
        if (!staged_revs) { revs_ok = 0; }
    } else if (revs_ok && (rev_count_u > (uint32_t) mpe_max_joints)) { revs_ok = 0; }
    for (uint32_t j = 0; revs_ok && (j < rev_count_u); j++) {
        staged_revolute r;
        uint32_t motor_u = 0, limits_u = 0;
        revs_ok = revs_ok && scene_r32 (f, &crc, &r.type);
        revs_ok = revs_ok && scene_r32 (f, &crc, &r.id_a);
        revs_ok = revs_ok && scene_r32 (f, &crc, &r.id_b);
        revs_ok = revs_ok && scene_load_vec3 (f, &crc, &r.anchor_a);
        revs_ok = revs_ok && scene_load_vec3 (f, &crc, &r.anchor_b);
        revs_ok = revs_ok && scene_load_vec3 (f, &crc, &r.axis_a);
        revs_ok = revs_ok && scene_load_vec3 (f, &crc, &r.axis_b);
        revs_ok = revs_ok && scene_r32 (f, &crc, &motor_u);
        revs_ok = revs_ok && scene_rfloat (f, &crc, &r.motor_target);
        revs_ok = revs_ok && scene_rfloat (f, &crc, &r.motor_max_torque);
        revs_ok = revs_ok && scene_r32 (f, &crc, &limits_u);
        revs_ok = revs_ok && scene_rfloat (f, &crc, &r.limit_min);
        revs_ok = revs_ok && scene_rfloat (f, &crc, &r.limit_max);
        if (!revs_ok) { break; }
        r.motor_enabled = motor_u;
        r.limits_enabled = limits_u;
        if ((r.type != (uint32_t) constraint_revolute) || (r.id_a == 0) || (r.id_a == r.id_b) ||
            (!scene_id_in_staged (staged_ids, staged_body_count, r.id_a)) ||
            (!scene_id_in_staged (staged_ids, staged_body_count, r.id_b)) || (!scene_vec3_finite (r.anchor_a)) ||
            (!scene_vec3_finite (r.anchor_b)) || (!scene_vec3_finite (r.axis_a)) || (!scene_vec3_finite (r.axis_b)) ||
            (!scene_vec3_axis_valid (r.axis_a)) || (!isfinite (r.motor_target)) || (!isfinite (r.motor_max_torque)) ||
            (r.motor_max_torque < 0.0f) || (!isfinite (r.limit_min)) || (!isfinite (r.limit_max)) ||
            (r.limits_enabled && r.limit_min > r.limit_max)) {
            dropped_staged++;
            continue;
        } staged_revs [staged_rev_count++] = r;
    }
    /* MIG WP3 (v201): composite part slices. v200 files end at the
     * revolute section — this read is skipped for them and the strict
     * EOF check below stays byte-exact for v200. Each section entry
     * must match a staged composite envelope (by saved id); parts are
     * WORLD-frame and go straight into the engine's compose path. */
    int comps_ok = revs_ok;
    if (comps_ok && (version >= 201)) {
        uint32_t comp_count_u = 0;
        comps_ok = comps_ok && scene_r32 (f, &crc, &comp_count_u);
        if (comps_ok && (comp_count_u > (uint32_t) count)) { comps_ok = 0; }
        for (uint32_t ci = 0; comps_ok && (ci < comp_count_u); ci++) {
            uint32_t owner_u = 0, pc_u = 0;
            comps_ok = comps_ok && scene_r32 (f, &crc, &owner_u);
            comps_ok = comps_ok && scene_r32 (f, &crc, &pc_u);
            if (!comps_ok) { break; }
            staged_composite *sc = NULL;
            for (int si = 0; si < staged_comp_count; si++) {
                if (staged_comps [si].owner_id == owner_u) { sc = &staged_comps [si]; break; }
            }
            /* Owner must be a staged composite body; a duplicate entry or
             * an over-cap slice is corruption (CRC passed, so this was
             * either hand-edited or written by a hostile build). */
            if ((!sc) || (owner_u == 0) || (pc_u > (uint32_t) mpe_composite_max_parts) || sc -> has_parts) {
                comps_ok = 0;
                break;
            }
            sc -> part_count = (int) pc_u;
            for (uint32_t pi = 0; comps_ok && (pi < pc_u); pi++) {
                uint32_t pt_u = 0;
                float p_radius = 0.0f, p_half_len = 0.0f, p_mass = 0.0f;
                float p_fs = 0.0f, p_fk = 0.0f, p_rest = 0.0f;
                vector3 p_he = {0.0f, 0.0f, 0.0f}, p_pos = {0.0f, 0.0f, 0.0f};
                vector4 p_ori = {1.0f, 0.0f, 0.0f, 0.0f};
                comps_ok = comps_ok && scene_r32 (f, &crc, &pt_u);
                comps_ok = comps_ok && scene_rfloat (f, &crc, &p_radius);
                comps_ok = comps_ok && scene_rfloat (f, &crc, &p_half_len);
                comps_ok = comps_ok && scene_load_vec3 (f, &crc, &p_he);
                comps_ok = comps_ok && scene_load_vec3 (f, &crc, &p_pos);
                comps_ok = comps_ok && scene_load_quat (f, &crc, &p_ori);
                comps_ok = comps_ok && scene_rfloat (f, &crc, &p_mass);
                comps_ok = comps_ok && scene_rfloat (f, &crc, &p_fs);
                comps_ok = comps_ok && scene_rfloat (f, &crc, &p_fk);
                comps_ok = comps_ok && scene_rfloat (f, &crc, &p_rest);
                /* MIG WP7 7.0d (scene v202): per-part is_void flag.
                 * v201 and older files have no such field; reading it
                 * here keeps the stream aligned for v202+. The type
                 * field already encodes void-ness (void_* >= 3), so
                 * the flag is a consistency copy, not the source of
                 * truth. */
                uint32_t p_void = 0u;
                if (version >= 202) {
                    comps_ok = comps_ok && scene_r32 (f, &crc, &p_void);
                    }
                /* WP7 7.0d: restore void type from the is_void flag — the
                 * save writes the twin type (sphere/cube/cylinder) with
                 * is_void=1 for void records. */
                if (version >= 202 && p_void) {
                    if (pt_u == (uint32_t) mig_part_sphere) { pt_u = (uint32_t) mig_part_void_sphere; }
                    else if (pt_u == (uint32_t) mig_part_cube) { pt_u = (uint32_t) mig_part_void_cube; }
                    else if (pt_u == (uint32_t) mig_part_cylinder) { pt_u = (uint32_t) mig_part_void_cylinder; }
                }
                if (!comps_ok) { break; }
                double pq2 = (double) p_ori.w * p_ori.w + (double) p_ori.x * p_ori.x +
                             (double) p_ori.y * p_ori.y + (double) p_ori.z * p_ori.z;
                bool dims_ok = false;
                bool is_void_type = (pt_u >= (uint32_t) mig_part_void_sphere);
                if (pt_u == (uint32_t) mig_part_sphere) { dims_ok = (p_radius > 0.0f); }
                else if (pt_u == (uint32_t) mig_part_cylinder) { dims_ok = (p_radius > 0.0f) && (p_half_len > 0.0f); }
                else if (pt_u == (uint32_t) mig_part_cube) {
                    dims_ok = (p_he.x > 0.0f) && (p_he.y > 0.0f) && (p_he.z > 0.0f);
                }
                else if (is_void_type) {
                    /* Void types share their twin's dims rules. */
                    uint32_t twin = pt_u - (uint32_t) mig_part_void_sphere;
                    if (twin == 0u) { dims_ok = (p_radius > 0.0f); }                 /* void_sphere */
                    else if (twin == 1u) { dims_ok = (p_he.x > 0.0f) && (p_he.y > 0.0f) && (p_he.z > 0.0f); } /* void_cube */
                    else if (twin == 2u) { dims_ok = (p_radius > 0.0f) && (p_half_len > 0.0f); } /* void_cylinder */
                    else { dims_ok = false; }
                }
                /* v202 accepts void types (3-5); v201 and older reject
                 * anything outside the primitive family (0-2). */
                uint32_t max_type = (version >= 202) ? (uint32_t) mig_part_void_cylinder : (uint32_t) mig_part_cylinder;
                /* Void parts carry NEGATIVE effective mass (the
                 * subtraction), so allow negative mass only for void
                 * types; material parts must stay non-negative. */
                if (pt_u > max_type || !dims_ok || (pq2 <= 1e-12) ||
                    !isfinite (p_mass) ||
                    (!is_void_type && p_mass < 0.0f) ||
                    !isfinite (p_fs) || !isfinite (p_fk) ||
                    !isfinite (p_rest) || fabsf (p_pos.x) > 1e6f || fabsf (p_pos.y) > 1e6f ||
                    fabsf (p_pos.z) > 1e6f) {
                    comps_ok = 0;
                    break;
                }
                mig_part *mp = &sc -> parts [pi];
                mp -> type = (mig_part_type) pt_u;
                mp -> radius = p_radius;
                mp -> cylinder_half_length = p_half_len;
                mp -> half_extensions = p_he;
                mp -> position = p_pos;
                mp -> orientation = vector4_normalisation (p_ori);
                /* WP7 7.0d: void parts carry NEGATIVE effective mass in
                 * the pool. mig_part_mass requires density mode for void
                 * types and returns -density * volume, so restore density
                 * = |mass| / volume so the negated effective mass matches
                 * the saved value. Material parts use explicit mode with
                 * the saved mass directly. */
                if (is_void_type) {
                    float volume;
                    uint32_t twin = pt_u - (uint32_t) mig_part_void_sphere;
                    if (twin == 0u) { /* void_sphere */
                        volume = 4.0f / 3.0f * 3.14159265358979323846f *
                                 p_radius * p_radius * p_radius;
                    } else if (twin == 1u) { /* void_cube */
                        volume = 8.0f * p_he.x * p_he.y * p_he.z;
                    } else { /* void_cylinder */
                        volume = 3.14159265358979323846f *
                                 p_radius * p_radius * (2.0f * p_half_len);
                    }
                    mp -> mass_mode = mig_mass_mode_density;
                    mp -> mass = volume > 0.0f ? fabsf (p_mass) / volume : 1.0f;
                } else {
                    mp -> mass_mode = mig_mass_mode_explicit;
                    mp -> mass = p_mass;
                }
                sc -> fric_s [pi] = p_fs;
                sc -> fric_k [pi] = p_fk;
                sc -> rest_e [pi] = p_rest;
            }
            if (comps_ok) { sc -> has_parts = 1; }
        }
    }
    /* MIG hull persistence (v203): v200-v202 files end at the composites
     * section (or earlier), so their EOF check stays byte-exact. Each hull
     * record must match exactly one staged hull envelope; anything else is
     * corruption and vetoes the whole file before the live scene is touched. */
    int hulls_ok = comps_ok;
    if (hulls_ok && (version >= MPE_SCENE_VERSION_HULL)) {
        uint32_t hull_count_u = 0;
        hulls_ok = hulls_ok && scene_r32 (f, &crc, &hull_count_u);
        if (hulls_ok && (hull_count_u > (uint32_t) count)) { hulls_ok = 0; }
        for (uint32_t hi = 0; hulls_ok && (hi < hull_count_u); hi++) {
            uint32_t owner_u = 0, kind_u = 0, analytic_u = 0;
            uint32_t vb_u = 0, vc_u = 0, fb_u = 0, fc_u = 0;
            float s = 0.0f, h = 0.0f, radius = 0.0f;
            hulls_ok = hulls_ok && scene_r32 (f, &crc, &owner_u);
            hulls_ok = hulls_ok && scene_r32 (f, &crc, &kind_u);
            hulls_ok = hulls_ok && scene_rfloat (f, &crc, &s);
            hulls_ok = hulls_ok && scene_rfloat (f, &crc, &h);
            hulls_ok = hulls_ok && scene_r32 (f, &crc, &analytic_u);
            hulls_ok = hulls_ok && scene_rfloat (f, &crc, &radius);
            hulls_ok = hulls_ok && scene_r32 (f, &crc, &vb_u);
            hulls_ok = hulls_ok && scene_r32 (f, &crc, &vc_u);
            hulls_ok = hulls_ok && scene_r32 (f, &crc, &fb_u);
            hulls_ok = hulls_ok && scene_r32 (f, &crc, &fc_u);
            if (!hulls_ok) { break; }
            staged_hull *sh = NULL;
            for (int si = 0; si < staged_hull_count; si++) {
                if (staged_hulls [si].owner_id == owner_u) { sh = &staged_hulls [si]; break; }
            }
            if ((!sh) || (owner_u == 0) || sh -> has_record) { hulls_ok = 0; break; }
            int expected_verts = 0, expected_faces = 0;
            if ((kind_u > (uint32_t) mpe_hull_shape_ellipsoid) ||
                (!scene_hull_expected_counts ((int) kind_u, &expected_verts, &expected_faces)) ||
                (analytic_u > 1u) ||
                (analytic_u != ((kind_u == (uint32_t) mpe_hull_shape_ellipsoid) ? 1u : 0u)) ||
                (!isfinite (s)) || !(s > 0.0f) || (!isfinite (h)) ||
                ((kind_u != (uint32_t) mpe_hull_shape_icosa) && !(h > 0.0f)) ||
                (!isfinite (radius)) || (radius < 0.01f) || (radius > 100.0f) ||
                (vb_u > (uint32_t) INT_MAX) || (vc_u > (uint32_t) INT_MAX) ||
                (fb_u > (uint32_t) INT_MAX) || (fc_u > (uint32_t) INT_MAX) ||
                (vc_u != (uint32_t) expected_verts) || (fc_u != (uint32_t) expected_faces) ||
                ((long) vb_u + (long) vc_u > (long) INT_MAX) ||
                ((long) fb_u + (long) fc_u > (long) INT_MAX) ||
                (!isfinite (sh -> mass)) || (sh -> mass < 1e-4f) || (sh -> mass > 1e6f)) {
                hulls_ok = 0;
                break;
            }
            sh -> kind = (int) kind_u;
            sh -> size_s = s;
            sh -> size_h = h;
            sh -> analytic = (int) analytic_u;
            sh -> radius = radius;
            sh -> vert_base = (int) vb_u;
            sh -> vert_count = (int) vc_u;
            sh -> face_base = (int) fb_u;
            sh -> face_count = (int) fc_u;
            sh -> has_record = 1;
        }
        /* Every staged hull envelope needs exactly one record; a missing
         * record is as corrupt as a duplicate one. */
        if (hulls_ok && (hull_count_u != (uint32_t) staged_hull_count)) { hulls_ok = 0; }
    }
    /* Footer CRC over every preceding byte (read raw, then compare). */
    int crc_ok = hulls_ok;
    unsigned char footer [4] = {0, 0, 0, 0};
    if (crc_ok) { crc_ok = (fread (footer, 1, 4, f) == 4); }
    if (crc_ok) {
        uint32_t stored = ((uint32_t) footer [0]) | (((uint32_t) footer [1]) << 8) | (((uint32_t) footer [2]) << 16) |
                          (((uint32_t) footer [3]) << 24);
        crc_ok = (stored == (crc ^ 0xFFFFFFFFu));
    }
    if (crc_ok) {
        /* v200 has no extension area: reject concatenated records and other
         * trailing bytes instead of accepting an ambiguous scene. */
        crc_ok = (fgetc (f) == EOF) && !ferror (f);
    }
    /* DESPOT-2026-10-13: springs and constraints live in SEPARATE pools
     * (each mpe_max_joints), so veto each against its own cap. The old check
     * omitted springs entirely: 1024 staged springs filled the spring pool
     * and the excess vanished silently at commit (return ignored below). */
    if (crc_ok && ((uint64_t) staged_spring_count > (uint64_t) mpe_max_joints)) {
        crc_ok = 0;
    }
    if (crc_ok && ((uint64_t) fixed_count_u + (uint64_t) dist_count_u + (uint64_t) prism_count_u +
                        (uint64_t) rope_count_u + (uint64_t) rev_count_u >
                    (uint64_t) mpe_max_joints)) {
        crc_ok = 0;
    }
    if (!crc_ok) {
        fprintf (stderr, "Error LDF04: invalid CRC, trailing data, or corrupt scene file\n");
        free (staged_bodies);
        free (staged_ids);
        free (staged_springs);
        free (staged_revs);
        free (staged_fixeds);
        free (staged_dists);
        free (staged_prisms);
        free (staged_ropes);
        free (staged_comps);
        free (staged_comp_index);
        free (staged_hulls);
        free (staged_hull_index);
        return 0;
    }
    /* Delay world-pool growth until the complete staged file has passed all
     * parsing, structural validation, CRC, and EOF checks. A rejected file
     * must not invalidate existing body pointers via realloc. */
    if (dropped_staged > 0) { fprintf (stderr, "[scene] v200 load: dropped %d dangling/invalid staged joint entries\n", dropped_staged); }
    physics_world *primary = physics_world_get_primary ();
    /* A saved composite is legal up to the structural 64-part ceiling, but
     * loading it into a world configured for fewer parts must veto the
     * whole file, not silently truncate persisted geometry through the
     * runtime clamp. Checked before pool growth and scene_clear so a
     * rejected load leaves the live scene untouched. */
    int comp_cap_ok = 1;
    if (primary) {
        const int part_cap = physics_world_composite_cap (primary);
        for (int si = 0; si < staged_comp_count; si++) {
            if ((staged_comps [si].has_parts) && (staged_comps [si].part_count > part_cap)) {
                fprintf (stderr,
                         "[scene] v201 load: composite id %u has %d parts, above the world cap %d; "
                         "vetoing load (raise composite.max_parts)\n",
                         (unsigned) staged_comps [si].owner_id, staged_comps [si].part_count, part_cap);
                comp_cap_ok = 0;
                break;
            }
        }
    }
    if ((!primary) || (!comp_cap_ok) || (!scene_ensure_pool_capacity (count)) ||
        (count > primary -> body_capacity)) {
        free (staged_bodies);
        free (staged_ids);
        free (staged_springs);
        free (staged_revs);
        free (staged_fixeds);
        free (staged_dists);
        free (staged_prisms);
        free (staged_ropes);
        free (staged_comps);
        free (staged_comp_index);
        free (staged_hulls);
        free (staged_hull_index);
        return 0;
    }
    /* --- Commit: clear scene AND joint pools, install staged data --- */
    scene_clear ();
    constraint_pool_init (physics_world_get_primary ());
    scene_id_remap_reset ();
    contact_cache_clear (physics_world_get_primary ());
    joint_init_pool (physics_world_get_primary ());
    /* Pass 1 (primitives, file order): composite and hull ordinals are
     * skipped — their bodies are rebuilt in passes 2 and 3. */
    int installed = 0;
    for (int i = 0; i < staged_body_count; i++) {
        if ((staged_comp_index [i] >= 0) || (staged_hull_index [i] >= 0)) { continue; }
        int staged_cs = staged_bodies [i].custom_shape;
        (physics_world_get_primary () -> bodies) [installed] = staged_bodies [i];
        (physics_world_get_primary () -> bodies) [installed].body_index = installed;
        /* Preserve foreign custom identity (staged); non-custom bodies
         * keep custom_shape=-1. Clobbering customs to -1 broke dispatch
         * (100/-1 mismatch rejects the capsule handler). */
        if ((physics_world_get_primary () -> bodies) [installed].type == object_custom) {
            if (staged_cs < 100) { staged_cs = 100; }
            (physics_world_get_primary () -> bodies) [installed].custom_shape = staged_cs;
        } else {
            (physics_world_get_primary () -> bodies) [installed].custom_shape = -1;
        }
        (physics_world_get_primary () -> bodies) [installed].max_relative_speed_sq = 0.0f;
        rigidbody_update_axes (&(physics_world_get_primary () -> bodies) [installed]);
        scene_note_loaded_id ((physics_world_get_primary () -> bodies) [installed].object_id);
        installed++;
    }
    (physics_world_get_primary () -> body_count) = installed;
    physics_world_bump_revision (physics_world_get_primary ());
    /* Pass 2 (MIG WP3, v201): rebuild every composite through the
     * engine's own compose path — mass/COM/inertia are recomputed from
     * the world-frame part slice, never trusted from the file. Bodies
     * append after the primitives; saved ids are preserved so joints
     * rewire unchanged below. */
    int composite_dropped = 0;
    for (int si = 0; si < staged_comp_count; si++) {
        staged_composite *sc = &staged_comps [si];
        if ((!sc -> has_parts) || (sc -> part_count < 1)) {
            fprintf (stderr, "[scene] v201 load: composite id %u has no part slice; body dropped\n",
                     (unsigned) sc -> owner_id);
            composite_dropped++;
            continue;
        }
        physics_world *wp3_world = physics_world_get_primary ();
        int new_index = physics_world_add_composite (wp3_world, sc -> parts, sc -> part_count);
        if ((new_index < 0) || (new_index >= wp3_world -> body_count)) {
            fprintf (stderr, "[scene] v201 load: composite id %u rejected by compose (degenerate); body dropped\n",
                     (unsigned) sc -> owner_id);
            composite_dropped++;
            continue;
        }
        rigidbody *rb = &wp3_world -> bodies [new_index];
        rb -> velocity = sc -> velocity;
        rb -> angular_velocity = sc -> angular_velocity;
        rb -> colour = sc -> colour;
        rb -> restitution = sc -> restitution;
        rb -> friction_static = sc -> friction_static;
        rb -> friction_kinetic = sc -> friction_kinetic;
        rb -> nice_value = (int) sc -> nice_value;
        rb -> object_id = sc -> owner_id;
        rb -> object_generation = sc -> object_generation;
        /* Per-part material carry: the add path stamps body_defaults,
         * the file carries what the author set. */
        for (int pi = 0; (pi < rb -> composite_part_count) && (pi < sc -> part_count); pi++) {
            long slot = (long) rb -> part_base + (long) pi;
            if ((slot < 0) || (slot >= (long) wp3_world -> composite_part_count)) { continue; }
            composite_part *cp = &wp3_world -> composite_parts [slot];
            cp -> friction_static = sc -> fric_s [pi];
            cp -> friction_kinetic = sc -> fric_k [pi];
            cp -> restitution = sc -> rest_e [pi];
        }
        if (sc -> is_static) { rigidbody_set_static (rb, true); } else { rigidbody_set_static (rb, false); }
        if (sc -> is_kinematic) { rigidbody_set_kinematic (rb, true); }
        if ((sc -> is_sleeping) && (!rb -> static_state) && (!rb -> kinematic)) {
            rb -> is_sleeping = true;
            rb -> sleep_timer = sc -> sleep_timer;
            rb -> velocity = vector3_zero ();
            rb -> angular_velocity = vector3_zero ();
        }
        rigidbody_sanitize (rb); /* must not renumber a preserved identity */
        rb -> object_id = sc -> owner_id;
        rb -> body_index = new_index;
        scene_note_loaded_id (sc -> owner_id);
    }
    if (composite_dropped > 0) {
        fprintf (stderr, "[scene] v201 load: dropped %d composite body(s) at commit\n", composite_dropped);
        physics_world_bump_revision (physics_world_get_primary ());
    }
    /* Pass 3 (v203): rebuild every hull through the public add_hull path —
     * the saved kind + (s,h) stamps and mass/COM drive the catalog mesh, so
     * inertia/radius come back as engine truth. Pool slices in the file are
     * provenance only; a hostile radius/slice cannot inject geometry. Joint
     * lambda/warm-start state is intentionally NOT carried across the save. */
    int hull_dropped = 0;
    for (int si = 0; si < staged_hull_count; si++) {
        staged_hull *sh = &staged_hulls [si];
        if (!sh -> has_record) {
            fprintf (stderr, "[scene] v203 load: hull id %u has no section record; body dropped\n",
                     (unsigned) sh -> owner_id);
            hull_dropped++;
            continue;
        }
        physics_world *hull_world = physics_world_get_primary ();
        int new_index = physics_world_add_hull (hull_world, (mpe_hull_shape_kind) sh -> kind,
                                                (double) sh -> size_s, (double) sh -> size_h,
                                                sh -> mass, sh -> position);
        if ((new_index < 0) || (new_index >= hull_world -> body_count)) {
            fprintf (stderr, "[scene] v203 load: hull id %u rejected by add_hull; body dropped\n",
                     (unsigned) sh -> owner_id);
            hull_dropped++;
            continue;
        }
        rigidbody *rb = &hull_world -> bodies [new_index];
        rb -> velocity = sh -> velocity;
        rb -> angular_velocity = sh -> angular_velocity;
        rb -> orientation = vector4_normalisation (sh -> orientation);
        rb -> colour = sh -> colour;
        rb -> restitution = sh -> restitution;
        rb -> friction_static = sh -> friction_static;
        rb -> friction_kinetic = sh -> friction_kinetic;
        rb -> nice_value = (int) sh -> nice_value;
        if (sh -> is_static) { rigidbody_set_static (rb, true); } else { rigidbody_set_static (rb, false); }
        if (sh -> is_kinematic) { rigidbody_set_kinematic (rb, true); }
        if ((sh -> is_sleeping) && (!rb -> static_state) && (!rb -> kinematic)) {
            rb -> is_sleeping = true;
            rb -> sleep_timer = sh -> sleep_timer;
            rb -> velocity = vector3_zero ();
            rb -> angular_velocity = vector3_zero ();
        }
        rigidbody_sanitize (rb); /* must not renumber a preserved identity */
        rb -> object_id = sh -> owner_id;
        rb -> object_generation = sh -> object_generation;
        rb -> body_index = new_index;
        scene_note_loaded_id (sh -> owner_id);
    }
    if (hull_dropped > 0) {
        fprintf (stderr, "[scene] v203 load: dropped %d hull body(s) at commit\n", hull_dropped);
        physics_world_bump_revision (physics_world_get_primary ());
    }
    /* DESPOT-2026-10-13: every commit return is checked. The old code ignored
     * spring/fixed/distance/rope returns (only rev/prism checked index>=0,
     * still silent), so a full pool silently dropped joints with return 1.
     * Drops are counted loudly and bump the revision like the legacy path. */
    int commit_dropped = 0;
    for (int j = 0; j < staged_spring_count; j++) {
        int si = add_joint_by_ids (physics_world_get_primary (), staged_springs [j].id_a, staged_springs [j].id_b,
                                   staged_springs [j].eq, staged_springs [j].k, staged_springs [j].c);
        if (si < 0) { commit_dropped++; }
    }
    for (int j = 0; j < staged_rev_count; j++) {
        staged_revolute *r = &staged_revs [j];
        int index = constraint_add_revolute (physics_world_get_primary (), r -> id_a, r -> id_b, r -> anchor_a, r -> anchor_b,
                                             r -> axis_a);
        if (index >= 0) {
            constraint_set_revolute_axes (physics_world_get_primary (), index, r -> axis_a, r -> axis_b);
            constraint_set_revolute_motor (physics_world_get_primary (), index, r -> motor_enabled != 0, r -> motor_target,
                                           r -> motor_max_torque);
            constraint_set_revolute_limits (physics_world_get_primary (), index, r -> limits_enabled != 0, r -> limit_min,
                                            r -> limit_max);
        } else { commit_dropped++; }
    }
    /* Install fixed constraints. */
    for (int j = 0; j < staged_fixed_count; j++) {
        staged_fixed *fc = &staged_fixeds [j];
        int fi = constraint_add_fixed (physics_world_get_primary (), scene_id_remap_resolve (fc -> id_a),
                                       scene_id_remap_resolve (fc -> id_b), fc -> anchor_a, fc -> anchor_b);
        if (fi < 0) { commit_dropped++; }
    }
    /* Install distance constraints. */
    for (int j = 0; j < staged_dist_count; j++) {
        staged_distance *dc = &staged_dists [j];
        int di = constraint_add_distance (physics_world_get_primary (), scene_id_remap_resolve (dc -> id_a),
                                          scene_id_remap_resolve (dc -> id_b), dc -> anchor_a, dc -> anchor_b, dc -> rest_length);
        if (di < 0) { commit_dropped++; }
    }
    /* Install prismatic constraints. */
    for (int j = 0; j < staged_prism_count; j++) {
        staged_prismatic *pc = &staged_prisms [j];
        int index =
            constraint_add_prismatic (physics_world_get_primary (), scene_id_remap_resolve (pc -> id_a),
                                      scene_id_remap_resolve (pc -> id_b), pc -> anchor_a, pc -> anchor_b, pc -> axis_a);
        if (index >= 0) {
            constraint_set_prismatic_axes (physics_world_get_primary (), index, pc -> axis_a, pc -> axis_b);
            constraint_set_prismatic_motor (physics_world_get_primary (), index, pc -> motor_enabled != 0,
                                            pc -> motor_target_speed, pc -> motor_max_force);
            constraint_set_prismatic_limits (physics_world_get_primary (), index, pc -> limits_enabled != 0,
                                             pc -> limit_min, pc -> limit_max);
        } else { commit_dropped++; }
    }
    /* Install rope constraints. */
    for (int j = 0; j < staged_rope_count; j++) {
        staged_rope *rc = &staged_ropes [j];
        int ri = constraint_add_rope (physics_world_get_primary (), scene_id_remap_resolve (rc -> id_a),
                                      scene_id_remap_resolve (rc -> id_b), rc -> anchor_a, rc -> anchor_b, rc -> rest_length);
        if (ri < 0) { commit_dropped++; }
    }
    if (commit_dropped > 0) {
        fprintf (stderr, "[scene] v200 load: dropped %d joint(s) at commit (pool full or dangling id)\n", commit_dropped);
        physics_world_bump_revision (physics_world_get_primary ());
    } free (staged_bodies);
    free (staged_ids);
    free (staged_springs);
    free (staged_revs);
    free (staged_fixeds);
    free (staged_dists);
    free (staged_prisms);
    free (staged_ropes);
    free (staged_comps);
    free (staged_comp_index);
    free (staged_hulls);
    free (staged_hull_index);
    return 1;
}
int scene_loading (const char *file_source_path) {
    if (!file_source_path) {
        fprintf (stderr, "Error LDF01: NULL path\n");
        return 0;
    } FILE *f = fopen (file_source_path, "rb");
    if (!f) {
        fprintf (stderr, "Error LDF01: Could not open %s\n", file_source_path);
        return 0;
    }
    /* --- Read and validate header --- */
    /* Magic and version decode as little-endian: v1 files wrote native
     * order (LE bytes on every supported machine) and v200 writes LE
     * explicitly, so one decoder accepts both. Past this point v200
     * continues in scene_loading_v200; older versions use the native
     * legacy reader below (byte-identical on LE). */
    /* The v200 CRC covers every byte before the footer, magic included:
     * feed the header through the running checksum here and hand it to
     * the v200 reader. (Legacy versions have no checksum.) */
    uint32_t header_crc = 0xFFFFFFFFu;
    uint32_t magic_le = 0, version_le = 0;
    if ((!scene_r32 (f, &header_crc, &magic_le)) || (magic_le != (uint32_t) mpe_magic)) {
        fprintf (stderr, "Error LDF02: Invalid magic number\n");
        fclose (f);
        return 0;
    }
    if (!scene_r32 (f, &header_crc, &version_le)) {
        fprintf (stderr, "Error LDF03: Version mismatch\n");
        fclose (f);
        return 0;
    } int32_t version = (int32_t) version_le;
    int32_t count = 0;
    if ((version == 200) || (version == 201) || (version == 202) || (version == MPE_SCENE_VERSION_HULL)) {
        /* v200 and v201 share the sectioned reader; 201 adds the
         * composite-bodies section and accepts type tag 4. 202 adds the
         * per-part is_void flag on composite part slices and void part
         * types (void_sphere/cube/cylinder). v203 adds the hull-bodies
         * section and accepts type tag 5; older versions still veto it. */
        int sectioned_result = scene_loading_sectioned (f, header_crc, version);
        fclose (f);
        return sectioned_result;
    }
    /* Legacy native-order reader (v130..v153). */
    if ((version != 130) && (version != 140) && (version != 150) && (version != 151) && (version != 152) &&
        (version != 153)) {
        fprintf (stderr, "Error LDF03: Version mismatch\n");
        fclose (f);
        return 0;
    }
    if ((!read_int (f, &count)) || (count < 0)) {
        fclose (f);
        return 0;
    }
    if (count == 0) {
        /* Empty legacy scene is valid: clear and succeed (v200 already
         * handles count==0; legacy malloc(0) could return NULL and
         * misreport OOM). */
        scene_clear ();
        fclose (f);
        return 1;
    }
    /* FIX-AUDIT-DESPOT: veto over-capacity files instead of truncating.
     * Truncation silently dropped bodies AND misaligned the joint section
     * (joints after a truncated body array parse as garbage). A file that
     * claims more than mpe_max_bodies is corrupt or hostile: reject it and
     * leave the live scene untouched. */
    if (count > mpe_max_bodies) {
        fprintf (stderr, "Error LDF05: body count %d exceeds maximum %d; vetoing load\n", count, mpe_max_bodies);
        fclose (f);
        return 0;
    }
    /* FIX-AUDIT-DESPOT: stage into malloc, never realloc the live pool
     * before validation. The old scene_ensure_pool_capacity(count) here
     * grew (realloc'd) the live body array before a single byte was
     * validated, invalidating every live body pointer on a corrupt file.
     * Pool growth happens once, after validation, at commit time below. */
    /* --- Allocate staging buffers --- */
    rigidbody *staged_bodies = (rigidbody *) malloc ((size_t) count * sizeof (rigidbody));
    if (!staged_bodies) {
        fclose (f);
        return 0;
    }
    /* Read joint count to size the joint staging buffer.
     * We need to seek past the bodies to find it, so we read
     * bodies first, then read joints. */
    int32_t staged_joint_count = 0;
    staged_joint *staged_joints = NULL;
    /* Saved object IDs staged separately (v150+). Previously nice_value
     * was abused as a temp holder, which destroyed the persisted value. */
    int32_t *staged_ids = NULL;
    if (count > 0) {
        staged_ids = (int32_t *) malloc ((size_t) count * sizeof (int32_t));
        if (!staged_ids) {
            free (staged_bodies);
            fclose (f);
            return 0;
        }
        for (int i = 0; i < count; i++)
            staged_ids [i] = 0;
    }
    /* --- Stage all bodies --- */
    int staged_body_count = 0;
    for (int i = 0; i < count; i++) {
        rigidbody temp;
        int32_t type_int, static_int, saved_object_id = 0;
        int32_t saved_nice = 0, saved_sleep = 0, saved_kinematic = 0;
        /* Field order must match save_scene: type, mass, radius,
         * half_length (v151+), half extents, position, velocity,
         * angular velocity, orientation, colour, restitution,
         * friction x2, static flag, object id (v150+),
         * nice_value + sleep state (v152+). */
        if (!read_int (f, &type_int))
            break;
        if (!read_float (f, &temp.mass))
            break;
        if (!read_float (f, &temp.radius))
            break;
        /* R3-04: Read cylinder_half_length. Present in version >= 151.
         * For older versions, default to radius/2. */
        if (version >= 151) {
            if (!read_float (f, &temp.cylinder_half_length))
                break;
        } else { temp.cylinder_half_length = temp.radius * 0.5f; }
        if (!read_vec3 (f, &temp.half_extensions))
            break;
        if (!read_vec3 (f, &temp.position))
            break;
        if (!read_vec3 (f, &temp.velocity))
            break;
        if (!read_vec3 (f, &temp.angular_velocity))
            break;
        if (!read_vec4 (f, &temp.orientation))
            break;
        if (!read_vec3 (f, &temp.colour))
            break;
        if (!read_float (f, &temp.restitution))
            break;
        if (!read_float (f, &temp.friction_static))
            break;
        if (!read_float (f, &temp.friction_kinetic))
            break;
        if (!read_int (f, &static_int))
            break;
        saved_object_id = 0;
        if (version >= 150) {
            if (!read_int (f, &saved_object_id))
                break;
        }
        if (version >= 152) {
            if (!read_int (f, &saved_nice))
                break;
            if (!read_int (f, &saved_sleep))
                break;
        }
        if (version >= 153) {
            if (!read_int (f, &saved_kinematic))
                break;
        } temp.type = (object_type) type_int;
        temp.static_state = (static_int != 0);
        /* DESPOT-2026-10-04: the legacy reader had NO finite/range
         * validation (the v200 path vetoes NaN/Inf, bad types, zero quats,
         * wild positions). A hostile legacy file could stage NaN bodies,
         * negative types (falling into the else→sphere branch), or zero
         * quats straight into the live world. Mirror the v200 vetoes here:
         * fail-closed, scene untouched. */
        {
            float ldf_vals [] = {temp.mass,
                                temp.radius,
                                temp.cylinder_half_length,
                                temp.half_extensions.x,
                                temp.half_extensions.y,
                                temp.half_extensions.z,
                                temp.position.x,
                                temp.position.y,
                                temp.position.z,
                                temp.velocity.x,
                                temp.velocity.y,
                                temp.velocity.z,
                                temp.angular_velocity.x,
                                temp.angular_velocity.y,
                                temp.angular_velocity.z,
                                temp.orientation.w,
                                temp.orientation.x,
                                temp.orientation.y,
                                temp.orientation.z,
                                temp.colour.x,
                                temp.colour.y,
                                temp.colour.z,
                                temp.restitution,
                                temp.friction_static,
                                temp.friction_kinetic};
            bool ldf_fin = true;
            for (size_t ldf_vi = 0; ldf_vi < sizeof (ldf_vals) / sizeof (ldf_vals [0]); ldf_vi++) {
                if (!isfinite (ldf_vals [ldf_vi])) {
                    ldf_fin = false;
                    break;
                }
            }
            double ldf_q2 =
                (double) temp.orientation.w * temp.orientation.w + (double) temp.orientation.x * temp.orientation.x +
                (double) temp.orientation.y * temp.orientation.y + (double) temp.orientation.z * temp.orientation.z;
            if (!ldf_fin || (type_int < (int32_t) object_sphere) || (type_int > (int32_t) object_custom) ||
                !(ldf_q2 > 1e-12) || fabsf (temp.position.x) > 1e6f || fabsf (temp.position.y) > 1e6f ||
                fabsf (temp.position.z) > 1e6f || !(temp.mass >= 0.0f)) {
                fprintf (stderr, "Error LDF: legacy body %d failed validation (non-finite/bad type/degenerate)\n", i);
                free (staged_bodies);
                if (staged_ids) { free (staged_ids); }
                fclose (f);
                return 0;
            }
        }
        /* Initialise the staged body */
        if (temp.type == object_cube) { rigidbody_initialisation_cube (&staged_bodies [i], temp.position, temp.half_extensions, temp.mass); } else if (temp.type == object_cylinder) {
            /* R3-04: Cylinder branch. Previously cylinders were silently
             * re-initialised as spheres, corrupting their geometry. */
            rigidbody_initialisation_cylinder (&staged_bodies [i], temp.radius, temp.cylinder_half_length, temp.mass,
                                               temp.position);
        } else {
            rigidbody_initialisation_sphere (&staged_bodies [i], temp.radius, temp.mass, temp.position);
        } staged_bodies [i].velocity = temp.velocity;
        staged_bodies [i].angular_velocity = temp.angular_velocity;
        staged_bodies [i].orientation = vector4_normalisation (temp.orientation);
        staged_bodies [i].colour = temp.colour;
        staged_bodies [i].restitution = temp.restitution;
        staged_bodies [i].friction_static = temp.friction_static;
        staged_bodies [i].friction_kinetic = temp.friction_kinetic;
        staged_bodies [i].static_state = temp.static_state;
        if (staged_bodies [i].static_state) { rigidbody_set_static (&staged_bodies [i], true); } else { rigidbody_set_static (&staged_bodies [i], false); }
        /* Single sanitization point: set_static already refreshed inertia
         * and axes; sanitize once after sleep/kinematic assignment below.
         * (Old code sanitized here AND after update_axes AND inside
         * set_kinematic — triple work per body on every load.) */
        /* nice_value and sleep state persist (v152+); older files load
         * awake with default damping. Saved IDs go to staged_ids. */
        staged_bodies [i].nice_value = saved_nice;
        if (saved_kinematic != 0) { rigidbody_set_kinematic (&staged_bodies [i], true); }
        if ((saved_sleep != 0) && (!staged_bodies [i].static_state) && (!staged_bodies [i].kinematic)) {
            staged_bodies [i].is_sleeping = true;
            staged_bodies [i].sleep_timer = 0.0f;
            staged_bodies [i].velocity = vector3_zero ();
            staged_bodies [i].angular_velocity = vector3_zero ();
        }
        /* Single sanitize covers the whole legacy path (set_kinematic already
         * sanitizes, but non-kinematic bodies need it here). */
        if (saved_kinematic == 0) { rigidbody_sanitize (&staged_bodies [i]); }
        staged_ids [i] = saved_object_id;
        staged_body_count++;
    }
    /* --- Stage all joints --- */
    /* DESPOT-2026-10-01: bound raw int32 from file before malloc/volume loop.
     * Unbounded count = huge alloc / DoS; negative = signed confusion. */
    /* DESPOT-2026-10-20 (VETO): a FAILING count read (truncated file at
     * the joint count slot) fell into the else and committed ZERO joints
     * as success — the same "joints truncate -> partial commit" class the
     * 10-04 fix caught per-JOINT, but at the count header. Negative
     * counts were discarded equally silently. Body truncation vetoes the
     * whole file; joint-count truncation must too. count==0 stays
     * legitimate (no-joints tail is a valid scene). */
    { int joints_read_ok = read_int (f, &staged_joint_count);
        if ((!joints_read_ok) || (staged_joint_count < 0)) {
            fprintf (stderr, "Error LDF: legacy joint count read failed%s\n", staged_joint_count < 0 ? " (negative count)" : "");
            free (staged_bodies);
            if (staged_ids) { free (staged_ids); }
            if (staged_joints) { free (staged_joints); }
            fclose (f);
            return 0;
        } }
    if (staged_joint_count > 0) {
        /* DESPOT-2026-10-12 P8: bound is the live pool (mpe_max_joints=1024),
         * not 4096. The old 4096 admitted 3072 joints that add_joint_by_ids
         * could never install; the commit loop below ignored its return and
         * reported success with joints silently missing. */
        if (staged_joint_count > mpe_max_joints) {
            fprintf (stderr, "Error LDF: joint count %d exceeds live pool %d\n", staged_joint_count, mpe_max_joints);
            free (staged_bodies);
            free (staged_ids);
            fclose (f);
            return 0;
        } staged_joints = (staged_joint *) malloc ((size_t) staged_joint_count * sizeof (staged_joint));
        if (!staged_joints) {
            free (staged_bodies);
            free (staged_ids);
            fclose (f);
            return 0;
        }
        for (int j = 0; j < staged_joint_count; j++) {
            int32_t id_a, id_b;
            float eq, k, c;
            /* DESPOT-2026-10-04: truncated joints used to silently
             * downgrade the count and COMMIT a partial joint set as
             * success (bodies truncate→veto, joints truncate→partial
             * commit). A short joint section is corruption: veto the
             * whole load, scene untouched. */
            if (!read_int (f, &id_a) || !read_int (f, &id_b) || !read_float (f, &eq) || !read_float (f, &k) ||
                !read_float (f, &c)) {
                fprintf (stderr, "Error LDF: legacy joint section truncated at joint %d/%d\n", j, staged_joint_count);
                free (staged_bodies);
                if (staged_ids) { free (staged_ids); }
                if (staged_joints) { free (staged_joints); }
                fclose (f);
                return 0;
            } staged_joints [j].id_a = (uint32_t) id_a;
            staged_joints [j].id_b = (uint32_t) id_b;
            staged_joints [j].eq = eq;
            staged_joints [j].k = k;
            staged_joints [j].c = c;
        }
    } fclose (f);
    /* --- Validate staged data before committing --- */
    if (staged_body_count == 0 || staged_body_count < count) {
        /* Nothing to commit or partial read (truncated file). Do not
         * clear the live scene — a partial load must leave the scene
         * untouched. */
        free (staged_bodies);
        if (staged_ids)
            free (staged_ids);
        if (staged_joints)
            free (staged_joints);
        return 0;
    }
    /* --- Commit: grow the live pool ONLY now that the staged file has
     * fully validated (see FIX-AUDIT-DESPOT note at staging time), then
     * clear the scene and install staged data --- */
    if (!scene_ensure_pool_capacity (staged_body_count)) {
        fprintf (stderr, "Error LDF06: body pool growth failed for %d bodies\n", staged_body_count);
        free (staged_bodies);
        if (staged_ids)
            free (staged_ids);
        if (staged_joints)
            free (staged_joints);
        return 0;
    } scene_clear ();
    /* FIX-AUDIT: stale revolute joints survived every load (only the
     * spring pool was reset), constraining dead IDs. v1 files carry no
     * revolute data, so clearing is strictly more correct there too. */
    constraint_pool_init (physics_world_get_primary ());
    scene_id_remap_reset ();
    contact_cache_clear (physics_world_get_primary ());
    joint_init_pool (physics_world_get_primary ());
    (physics_world_get_primary () -> body_count) = staged_body_count;
    for (int i = 0; i < staged_body_count; i++) {
        (physics_world_get_primary () -> bodies) [i] = staged_bodies [i];
        /* Recover the saved object ID from staging (v150+). */
        int32_t saved_id = staged_ids [i];
        (physics_world_get_primary () -> bodies) [i].object_id = scene_allocate_object_id ();
        if ((version >= 150) && (saved_id > 0)) { scene_id_remap_add ((uint32_t) saved_id, (physics_world_get_primary () -> bodies) [i].object_id); }
        (physics_world_get_primary () -> bodies) [i].object_generation = 1;
    }
    /* Install staged joints */
    {
        int dropped_joints = 0;
        for (int j = 0; j < staged_joint_count; j++) {
            /* DESPOT-2026-10-20 (REMAP-GATE): legacy joints stored RAW SAVED
             * body IDs. scene_id_remap_resolve() identity-falls back for
             * unmapped keys, but at commit time the LIVE allocator has
             * re-assigned ids — an unmapped saved_id collides with a
             * random unrelated live id and welds two strangers if the pool
             * happens to contain either (or quietly fails on nothing).
             * Gate on presence: only wire endpoints that were actually
             * recovered by the id staging above (v150+ remap entries);
             * anything else is a loud drop, matching dangling behavior.
             * Files saved pre-v150 have no saved ids at all (remap empty);
             * their joints (old ids also worthless at commit) drop loudly
             * the same way — the v1 allocator never preserved them. */
            if (!scene_id_remap_has (staged_joints [j].id_a) ||
                !scene_id_remap_has (staged_joints [j].id_b)) {
                dropped_joints++;
                continue;
            }
            int rc = add_joint_by_ids (physics_world_get_primary (), scene_id_remap_resolve (staged_joints [j].id_a),
                                       scene_id_remap_resolve (staged_joints [j].id_b), staged_joints [j].eq,
                                       staged_joints [j].k, staged_joints [j].c);
            if (rc < 0)
                dropped_joints++;
        }
        /* P8: count drops loudly (v200 already counts dropped_staged) and
         * bump the id-cache revision — legacy commit never did, leaving
         * id_cache_revision stale so every lookup silently fell back to
         * linear scan and masked stale-cache bugs. */
        if (dropped_joints > 0)
            fprintf (stderr, "Error LDF: legacy load dropped %d/%d joints (pool full or bad ids)\n", dropped_joints,
                     staged_joint_count);
        physics_world_bump_revision (physics_world_get_primary ());
    } free (staged_bodies);
    if (staged_ids)
        free (staged_ids);
    if (staged_joints)
        free (staged_joints);
    return 1;
}
