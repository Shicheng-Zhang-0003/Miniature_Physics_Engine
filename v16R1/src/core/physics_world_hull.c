/* physics_world_hull.c — hull mesh pools, hull spawn/restamp, and hull
 * collision (analytic ellipsoid + SAT hull pairs).
 *
 * Extracted 2026-12-20 from physics_world.c (god-file split, same
 * pattern as the collision_mechanics.c 4-TU split): the WP2.6 hull
 * block (pools/catalog/spawn/restamp/collide, formerly lines
 * 2102-2980 of physics_world.c) moved verbatim; only file-scope
 * linkage changed (statics here were statics there). Public entries
 * (physics_world_add_hull, physics_world_restamp_hull,
 * physics_world_hull_floor_detect, mpe_hull_collide_*) remain
 * declared in physics_world.h. Behavior is pinned by the hull gate
 * family (audit_hull_*, mig_hull_*, exact-cylinder SDF). */
#include "physics_world.h"
#include "mpe_diag.h"
#include "mpe_platform.h"
#include "../physics/collision_mechanics.h"
#include "det_math.h" /* bit-identical damping factors on all IEEE targets */
#include "simd_math.h" /* DESPOT-2026-10-08 SIMD fast path (SSE2, scalar fallback) */
#include <stdlib.h>
#include <stdio.h>
#include <math.h> /* 2.6.5: sqrt/fabs/fmax on the hull spawn path */
#include <float.h> /* 2.6.5: FLT_MAX in the hull-hull support scan */
#include <string.h> /* opt-in pool/buckling policy env parsing */
/* ---- MIG WP2.6 2.6.5: hull mesh pools + hull bodies ----
 * Pool discipline mirrors the composite parts pool: grow by doubling,
 * contiguous slices anchored on the body, counts reset by
 * physics_world_clear (the only compaction point), storage freed by
 * cleanup, write-on-success appends. Ceiling = mpe_max_bodies * the
 * largest catalog mesh (the 2.6.3 ellipsoid: 86 verts / 504 face
 * indices — the icosa's 12/60 was the previous largest) — the most
 * pool any legal body population can own. The pools grow lazily by
 * doubling from the icosa size, so worlds with a few hulls stay
 * small; the ceiling is the bound, not an allocation. */
static int physics_world_grow_hull_verts (physics_world *world) {
    if (!world) { return -1; }
    const int ceiling = mpe_max_bodies * MIG_HULL_MAX_VERTS;
    if (world -> hull_vert_capacity >= ceiling) { return -1; }
    int want = (world -> hull_vert_capacity > 0) ? world -> hull_vert_capacity * 2 : MIG_HULL_ICOSA_VERTS;
    if (want > ceiling) { want = ceiling; }
    mig_hull_point *grown =
        (mig_hull_point *) realloc (world -> hull_verts, (size_t) want * sizeof (mig_hull_point));
    if (!grown) { return -1; }
    world -> hull_verts = grown;
    world -> hull_vert_capacity = want;
    return 0;
}
static int physics_world_grow_hull_faces (physics_world *world) {
    if (!world) { return -1; }
    const int ceiling = mpe_max_bodies * MIG_HULL_MAX_FACE_INDICES;
    if (world -> hull_face_capacity >= ceiling) { return -1; }
    int want = (world -> hull_face_capacity > 0) ? world -> hull_face_capacity * 2 : (MIG_HULL_ICOSA_FACES * 3);
    if (want > ceiling) { want = ceiling; }
    int *grown = (int *) realloc (world -> hull_faces, (size_t) want * sizeof (int));
    if (!grown) { return -1; }
    world -> hull_faces = grown;
    world -> hull_face_capacity = want;
    return 0;
}
static int physics_world_hull_verts_append (physics_world *world, const mig_hull_point *verts, int count) {
    if (!world || !verts || count <= 0) { return -1; }
    while (world -> hull_vert_count + count > world -> hull_vert_capacity) {
        if (physics_world_grow_hull_verts (world) != 0) { return -1; }
    }
    const int base = world -> hull_vert_count;
    for (int i = 0; i < count; i++) { world -> hull_verts [base + i] = verts [i]; }
    world -> hull_vert_count = base + count;
    return base;
}
static int physics_world_hull_faces_append (physics_world *world, const int *faces, int count) {
    if (!world || !faces || count <= 0) { return -1; }
    while (world -> hull_face_count + count > world -> hull_face_capacity) {
        if (physics_world_grow_hull_faces (world) != 0) { return -1; }
    }
    const int base = world -> hull_face_count;
    for (int i = 0; i < count; i++) { world -> hull_faces [base + i] = faces [i]; }
    world -> hull_face_count = base + count;
    return base;
}
static void physics_world_hull_verts_retreat (physics_world *world, int count) {
    /* Rollback after a failed face append: the vertex slice is unclaimed
     * (no body references it yet), so dropping the tail restores the
     * pool exactly. */
    if (world && (count > 0) && (world -> hull_vert_count >= count)) { world -> hull_vert_count -= count; }
}
/* Catalog kind <-> terminal token. The terminal (touch/find/cat) and the
 * audit suite share these two pure mappings so a new kind cannot be
 * spawnable but unnameable (or vice versa). */
const char *mpe_hull_kind_name (mpe_hull_shape_kind kind) {
    switch (kind) {
        case mpe_hull_shape_prism:      return "prism";
        case mpe_hull_shape_pyr4:       return "pyr4";
        case mpe_hull_shape_pyr3:       return "pyr3";
        case mpe_hull_shape_icosa:      return "icosa";
        case mpe_hull_shape_ellipsoid:  return "ell";
        default:                        return NULL;
    }
}
int mpe_hull_kind_from_name (const char *token) {
    if (!token) { return -1; }
    for (int k = (int) mpe_hull_shape_prism; k <= (int) mpe_hull_shape_ellipsoid; k++) {
        const char *name = mpe_hull_kind_name ((mpe_hull_shape_kind) k);
        if (name && (strcmp (token, name) == 0)) { return k; }
    }
    return -1;
}
const char *mpe_object_type_name (const rigidbody *rigid_body, int compact) {
    if (!rigid_body) { return "?"; }
    switch (rigid_body -> type) {
        case object_sphere:    return compact ? "sph" : "sphere";
        case object_cube:      return "cube";
        case object_cylinder:  return compact ? "cyl" : "cylinder";
        /* Legacy compact terminal labels fall through to "cube" for these
         * types; keep that historical quirk outside hull parity. */
        case object_custom:    return compact ? "cube" : "custom";
        case object_composite: return compact ? "cube" : "composite";
        case object_hull: {
            const char *kind = mpe_hull_kind_name ((mpe_hull_shape_kind) rigid_body -> hull_kind);
            return kind ? kind : "hull";
        }
        default:               return compact ? "?" : "unknown";
    }
}
const char *mpe_object_type_code (const rigidbody *rigid_body) {
    if (!rigid_body) { return "???"; }
    switch (rigid_body -> type) {
        case object_sphere:    return "SPH";
        case object_cube:      return "CUB";
        case object_cylinder:  return "CYL";
        case object_custom:    return "CST";
        case object_composite: return "CMP";
        case object_hull: {
            const char *kind = mpe_hull_kind_name ((mpe_hull_shape_kind) rigid_body -> hull_kind);
            if (!kind) { return "HUL"; }
            if (strcmp (kind, "pyr4") == 0) { return "PY4"; }
            if (strcmp (kind, "pyr3") == 0) { return "PY3"; }
            switch (kind [0]) {
                case 'p': return "PRI";
                case 'i': return "ICO";
                case 'e': return "ELL";
                default:  return "HUL";
            }
        }
        default:               return "???";
    }
}
typedef struct {
    mig_hull_point local [MIG_HULL_MAX_VERTS];
    int count;
    const int *faces;
    int nf;
    double diag [3];
    double unit_mass;
    double bound;
} mpe_hull_catalog_build_t;
/* Build one catalog mesh at (s,h): validate, unit-density props via
 * mig_hull_mesh_props, off-diagonal refusal, COM-rebase, bound check.
 * Shared by physics_world_add_hull and physics_world_restamp_hull so
 * spawn-time and restamp-time geometry can never drift apart. */
static int mpe_hull_catalog_build (mpe_hull_shape_kind kind, double s, double h,
                                   mpe_hull_catalog_build_t *out) {
    if (!out) { return -1; }
    mig_hull_point v [MIG_HULL_MAX_VERTS];
    mig_hull_point_set set;
    if (mig_hull_point_set_init (&set, v, MIG_HULL_MAX_VERTS) != mig_hull_ok) { return -1; }
    const int *faces = NULL;
    int nf = 0;
    switch (kind) {
    case mpe_hull_shape_prism:
        if (!(s > 0.0) || !(h > 0.0)) { return -1; }
        if (mig_hull_build_prism_equilateral (s, h, &set) != mig_hull_ok) { return -1; }
        faces = mig_hull_prism_faces;
        nf = MIG_HULL_PRISM_FACES;
        break;
    case mpe_hull_shape_pyr4:
        if (!(s > 0.0) || !(h > 0.0)) { return -1; }
        if (mig_hull_build_pyr4_square (s, h, &set) != mig_hull_ok) { return -1; }
        faces = mig_hull_pyr4_faces;
        nf = MIG_HULL_PYR4_FACES;
        break;
    case mpe_hull_shape_pyr3:
        if (!(s > 0.0) || !(h > 0.0)) { return -1; }
        if (mig_hull_build_pyr3_equilateral (s, h, &set) != mig_hull_ok) { return -1; }
        faces = mig_hull_pyr3_faces;
        nf = MIG_HULL_PYR3_FACES;
        break;
    case mpe_hull_shape_icosa:
        if (!(s > 0.0)) { return -1; } /* h unused for the icosahedron */
        if (mig_hull_build_icosahedron (s, &set) != mig_hull_ok) { return -1; }
        faces = mig_hull_icosahedron_faces;
        nf = MIG_HULL_ICOSA_FACES;
        break;
    case mpe_hull_shape_ellipsoid:
        if (!(s > 0.0) || !(h > 0.0)) { return -1; }
        if (mig_hull_build_ellipsoid (s / 2.0, s / 2.0, h / 2.0, &set) != mig_hull_ok) { return -1; }
        faces = mig_hull_ell_faces;
        nf = MIG_HULL_ELL_FACES;
        break;
    default:
        return -1;
    }
    if (mig_hull_point_set_validate (&set) != mig_hull_ok) { return -1; }
    mig_hull_mass unit;
    if (mig_hull_mesh_props (set.points, set.count, faces, nf, 1.0, &unit) != mig_hull_ok) { return -1; }
    const double max_diag = fmax (unit.inertia [0][0],
                                  fmax (unit.inertia [1][1], unit.inertia [2][2]));
    if (fabs (unit.inertia [0][1]) > 1e-9 * max_diag ||
        fabs (unit.inertia [0][2]) > 1e-9 * max_diag ||
        fabs (unit.inertia [1][2]) > 1e-9 * max_diag) { return -1; }
    double bound2 = 0.0;
    for (int i = 0; i < set.count; i++) {
        out -> local [i].x = set.points [i].x - unit.com [0];
        out -> local [i].y = set.points [i].y - unit.com [1];
        out -> local [i].z = set.points [i].z - unit.com [2];
        const double d2 = out -> local [i].x * out -> local [i].x + out -> local [i].y * out -> local [i].y +
                          out -> local [i].z * out -> local [i].z;
        if (!isfinite (d2)) { return -1; }
        if (d2 > bound2) { bound2 = d2; }
    }
    const double bound = sqrt (bound2);
    if ((!isfinite (bound)) || (!(bound >= 0.01)) || (bound > 100.0)) { return -1; }
    out -> count = set.count;
    out -> faces = faces;
    out -> nf = nf;
    out -> diag [0] = unit.inertia [0][0];
    out -> diag [1] = unit.inertia [1][1];
    out -> diag [2] = unit.inertia [2][2];
    out -> unit_mass = unit.mass;
    out -> bound = bound;
    return 0;
}
int physics_world_add_hull (physics_world *world, mpe_hull_shape_kind kind,
                            double s, double h, float mass, vector3 position) {
    if ((!world) || (!world -> bodies)) { return -1; }
    mpe_hull_catalog_build_t build;
    if (mpe_hull_catalog_build (kind, s, h, &build) != 0) { return -1; }
    /* Engine policy windows, pre-validated so sanitize substitutes
     * nothing: mass [1e-4, 1e6] (add_composite's windows). */
    if (!(mass >= 1e-4f) || (mass > 1e6f)) { return -1; }
    /* Inertia scales linearly with density: I_real = I_unit · mass / V_unit. */
    const double iscale = (double) mass / build.unit_mass;
    if (!isfinite (iscale) || !(iscale > 0.0)) { return -1; }
    /* Reserve before the pool appends so the only remaining failure is
     * the append itself; a failed append leaves body_count untouched. */
    if (world -> body_count >= world -> body_capacity && physics_world_grow_bodies (world) != 0) { return -1; }
    const int vbase = physics_world_hull_verts_append (world, build.local, build.count);
    if (vbase < 0) { return -1; }
    const int fbase = physics_world_hull_faces_append (world, build.faces, build.nf * 3);
    if (fbase < 0) { physics_world_hull_verts_retreat (world, build.count); return -1; }
    rigidbody *rb = &world -> bodies [world -> body_count];
    rigidbody_initialisation_sphere (rb, (float) build.bound, mass, position);
    /* Per-world material stamp (sphere defaults — a hull material
     * surface is a later brick, same as the composite body level). */
    const mpe_config_t *wcfg = mpe_world_cfg (world);
    rb -> friction_static = wcfg -> body_defaults.sphere_fric_s;
    rb -> friction_kinetic = wcfg -> body_defaults.sphere_fric_k;
    rb -> restitution = wcfg -> body_defaults.sphere_restitution;
    rb -> type = object_hull;
    rb -> inertia_tensor_local = (math3) {{{(float) (iscale * build.diag [0]), 0.0f, 0.0f},
                                           {0.0f, (float) (iscale * build.diag [1]), 0.0f},
                                           {0.0f, 0.0f, (float) (iscale * build.diag [2])}}};
    /* The initializer left the SPHERE inverse for this radius/mass; the
     * composed truth replaces the whole pair (add_composite's convention:
     * both the authored tensor and its inverse come from the mesh, never
     * a type-default formula). */
    rb -> inverse_inertia_tensor_local =
        (math3) {{{1.0f / (float) (iscale * build.diag [0]), 0.0f, 0.0f},
                  {0.0f, 1.0f / (float) (iscale * build.diag [1]), 0.0f},
                  {0.0f, 0.0f, 1.0f / (float) (iscale * build.diag [2])}}};
    /* mass_is_composed: the tensor arrived through mesh_props (authored
     * truth), not a type-default formula — same protection class as the
     * composite's authored tensor (sanitize restores the inverse pair
     * from the authored tensor, never a sphere/cube formula). */
    rb -> mass_is_composed = true;
    rb -> hull_vert_base = vbase;
    rb -> hull_vert_count = build.count;
    rb -> hull_face_base = fbase;
    rb -> hull_face_count = build.nf;
    /* MIG WP2.6 2.6.6: renderer unit-mesh stamps — display-only, the
     * collision truth stays in the pool slices. */
    rb -> hull_kind = (int) kind;
    rb -> hull_size_s = (float) s;
    rb -> hull_size_h = (float) h;
    /* MIG WP4 4.6q: the ell kind is ANALYTIC — stamp the marker and the
     * exact semi-axes (a = b = s/2, c = h/2, poles on body z). The pool
     * slices above stay (the 2.6.5 gates and non-analytic fallbacks
     * read them); mesh kinds keep the marker 0 and the mesh walk. */
    rb -> hull_analytic = (kind == mpe_hull_shape_ellipsoid) ? 1 : 0;
    rb -> hull_semi_axes = (kind == mpe_hull_shape_ellipsoid)
        ? (vector3) {(float) (s / 2.0), (float) (s / 2.0), (float) (h / 2.0)}
        : (vector3) {0.0f, 0.0f, 0.0f};
    if (world -> next_object_id == 0 || world -> next_object_id == 0xFFFFFFFFu) { world -> next_object_id = 1; }
    rb -> object_id = world -> next_object_id++;
    if (world -> next_object_id == 0 || world -> next_object_id == 0xFFFFFFFFu) { world -> next_object_id = 1; }
    rb -> object_generation = 1;
    rb -> body_index = world -> body_count;
    rigidbody_sanitize (rb); /* composed guard: authored tensor passes through */
    rigidbody_update_axes (rb);
    physics_world_bump_revision (world);
    return world -> body_count++;
}
/* ---- MIG WP2.6 2.6.5: hull collision consumption (composite.hull-gated) ----
 * Every entry refuses on flag 0 (one hull_flag_skips each), on pool-slice
 * defects, and on non-finite geometry. Manifold convention matches the
 * builtins: normal points FROM the first argument TOWARD the second;
 * contacts carry world positions only (collision_prepare_solver computes
 * ra/rb). Depths are the SAT MTDs (2.5.4 / 2.6.4); contact points are
 * single-point approximations, documented per function — the manifold
 * brick replaces them with feature-based contact sets. */
static bool mpe_hull_slice_ok (const physics_world *world, const rigidbody *rb) {
    if ((!world) || (!rb) || (rb -> type != object_hull)) { return false; }
    if ((rb -> hull_vert_base < 0) || (rb -> hull_vert_count <= 0) ||
        (rb -> hull_face_base < 0) || (rb -> hull_face_count <= 0)) { return false; }
    if ((long) rb -> hull_vert_base + (long) rb -> hull_vert_count > (long) world -> hull_vert_count) { return false; }
    if ((long) rb -> hull_face_base + (long) rb -> hull_face_count > (long) world -> hull_face_count) { return false; }
    return true;
}

/* Restamp one hull body in place at new catalog sizes (same kind, mass
 * preserved). Rebuilds through the exact spawn-time catalog path so pool
 * vertices, inertia pair, bounding radius and (for the ellipsoid) the
 * analytic semi-axes always agree with a fresh spawn at the new sizes.
 * Vertex/face counts are kind-fixed, so the pool slices are overwritten
 * in place (faces are the same static table). Every refusal (-1) happens
 * before any mutation: bad id, non-hull/slice defect, bad sizes, bound
 * outside [0.01,100], or non-finite/non-positive inertia leaves the body
 * byte-identical. Success wakes the body and bumps the world revision
 * (the part-edit contract: caches must treat it as a new physical
 * object). The icosahedron ignores h, mirroring spawn. */
int physics_world_restamp_hull (physics_world *world, uint32_t object_id, double s, double h) {
    if (!world || !world -> bodies) { return -1; }
    rigidbody *rb = physics_world_body_by_id (world, object_id);
    if (!rb || !mpe_hull_slice_ok (world, rb)) { return -1; }
    const mpe_hull_shape_kind kind = (mpe_hull_shape_kind) rb -> hull_kind;
    if ((kind < mpe_hull_shape_prism) || (kind > mpe_hull_shape_ellipsoid)) { return -1; }
    if (!(rb -> mass >= 1e-4f) || (rb -> mass > 1e6f)) { return -1; }
    mpe_hull_catalog_build_t build;
    if (mpe_hull_catalog_build (kind, s, h, &build) != 0) { return -1; }
    if ((build.count != rb -> hull_vert_count) || (build.nf != rb -> hull_face_count)) { return -1; }
    const double iscale = (double) rb -> mass / build.unit_mass;
    if (!isfinite (iscale) || !(iscale > 0.0)) { return -1; }
    double diag [3];
    for (int i = 0; i < 3; i++) {
        diag [i] = iscale * build.diag [i];
        if (!isfinite (diag [i]) || !(diag [i] > 0.0)) { return -1; }
    }
    for (int i = 0; i < build.count; i++) {
        world -> hull_verts [rb -> hull_vert_base + i] = build.local [i];
    }
    rb -> radius = (float) build.bound;
    rb -> inertia_tensor_local = (math3) {{{(float) diag [0], 0.0f, 0.0f},
                                           {0.0f, (float) diag [1], 0.0f},
                                           {0.0f, 0.0f, (float) diag [2]}}};
    rb -> inverse_inertia_tensor_local =
        (math3) {{{1.0f / (float) diag [0], 0.0f, 0.0f},
                  {0.0f, 1.0f / (float) diag [1], 0.0f},
                  {0.0f, 0.0f, 1.0f / (float) diag [2]}}};
    rb -> hull_size_s = (float) s;
    rb -> hull_size_h = (float) h;
    rb -> hull_analytic = (kind == mpe_hull_shape_ellipsoid) ? 1 : 0;
    rb -> hull_semi_axes = (kind == mpe_hull_shape_ellipsoid)
        ? (vector3) {(float) (s / 2.0), (float) (s / 2.0), (float) (h / 2.0)}
        : (vector3) {0.0f, 0.0f, 0.0f};
    rb -> is_sleeping = false;
    rb -> sleep_timer = 0.0f;
    rigidbody_sanitize (rb); /* composed guard: authored tensor passes through */
    rigidbody_update_axes (rb);
    physics_world_bump_revision (world);
    return 0;
}
/* ---- MIG WP4 4.6q: analytic-ellipsoid pose helpers ----
 * The ell kind's collision truth is the ANALYTIC ellipsoid (semi-axes
 * (a, b, c) on the body frame; a = b = s/2, c = h/2), not its
 * inscribed pool mesh. mpe_ell_body_axes stamps the WORLD-from-body
 * rotation COLUMN-major (column j = rot[3j..3j+2] is the body j-axis
 * in world coords — the convention mig_hull_sat_ellipsoid_*
 * consumes). mpe_ell_support_point is the exact O(1) closed form
 * along a UNIT world direction u: pos + R·S²·Rᵀu / ||S·Rᵀu||, where
 * the denominator ||S·Rᵀu|| is also the support extent (S = diag(semi))
 * — hand-verified and pinned by the 4.6q gate. */
static void mpe_ell_body_axes (const rigidbody *body, double rot [9]) {
    const vector3 ex = {1.0f, 0.0f, 0.0f};
    const vector3 ey = {0.0f, 1.0f, 0.0f};
    const vector3 ez = {0.0f, 0.0f, 1.0f};
    const vector3 c0 = vector4_rotate_to_vector3 (body -> orientation, ex);
    const vector3 c1 = vector4_rotate_to_vector3 (body -> orientation, ey);
    const vector3 c2 = vector4_rotate_to_vector3 (body -> orientation, ez);
    rot [0] = (double) c0.x; rot [1] = (double) c0.y; rot [2] = (double) c0.z;
    rot [3] = (double) c1.x; rot [4] = (double) c1.y; rot [5] = (double) c1.z;
    rot [6] = (double) c2.x; rot [7] = (double) c2.y; rot [8] = (double) c2.z;
}

static void mpe_hull_semi3 (const rigidbody *body, double semi [3]) {
    semi [0] = (double) body -> hull_semi_axes.x;
    semi [1] = (double) body -> hull_semi_axes.y;
    semi [2] = (double) body -> hull_semi_axes.z;
}

static vector3 mpe_ell_support_point (const rigidbody *body, const double rot [9], vector3 dir) {
    const double u [3] = {(double) dir.x, (double) dir.y, (double) dir.z};
    const double semi [3] = {(double) body -> hull_semi_axes.x, (double) body -> hull_semi_axes.y,
                             (double) body -> hull_semi_axes.z};
    double w [3], t [3];
    for (int i = 0; i < 3; i++) {
        w [i] = rot [3 * i] * u [0] + rot [3 * i + 1] * u [1] + rot [3 * i + 2] * u [2];
        t [i] = semi [i] * semi [i] * w [i];
    }
    double denom = 0.0;
    for (int i = 0; i < 3; i++) { denom += semi [i] * semi [i] * w [i] * w [i]; }
    denom = sqrt (denom);
    vector3 out = body -> position;
    if (denom > 0.0) {
        out.x += (float) ((t [0] * rot [0] + t [1] * rot [3] + t [2] * rot [6]) / denom);
        out.y += (float) ((t [0] * rot [1] + t [1] * rot [4] + t [2] * rot [7]) / denom);
        out.z += (float) ((t [0] * rot [2] + t [1] * rot [5] + t [2] * rot [8]) / denom);
    }
    return out;
}

/* Support point of a hull body along the unit world direction dir:
 * analytic ellipsoids use the exact closed form, mesh kinds walk the
 * pool slice (world verts, max p·dir) — the shared contact-point
 * construction for the hull-hull detector. */
static bool mpe_hull_support_along (const physics_world *world, const rigidbody *body,
                                    const double rot [9], vector3 dir, vector3 *out) {
    if ((!body) || (!out)) { return false; }
    if (body -> hull_analytic) {
        if (!rot) { return false; }
        *out = mpe_ell_support_point (body, rot, dir);
        return true;
    }
    if (!world) { return false; }
    if (!mpe_hull_slice_ok (world, body)) { return false; }
    bool found = false;
    float best = -FLT_MAX;
    vector3 best_p = body -> position;
    for (int i = 0; i < body -> hull_vert_count; i++) {
        const mig_hull_point *v = &world -> hull_verts [body -> hull_vert_base + i];
        vector3 p = vector4_rotate_to_vector3 (body -> orientation,
                                               (vector3) {(float) v -> x, (float) v -> y, (float) v -> z});
        p = simd_add (p, body -> position);
        const float d = vector3_dot (p, dir);
        if ((!found) || (d > best)) { best = d; best_p = p; found = true; }
    }
    if (!found) { return false; }
    *out = best_p;
    return true;
}
bool physics_world_hull_floor_detect (physics_world *world, rigidbody *hull,
                                      float plane_y, collision_data *out) {
    if ((!world) || (!hull) || (!out) || (!world -> bodies)) { return false; }
    if (hull -> type != object_hull) { return false; }
    if (!mpe_world_step_cfg (world) -> composite.hull) {
        world -> hull_flag_skips++;
        return false;
    }
    if (!mpe_hull_slice_ok (world, hull)) { return false; }
    const mpe_config_t *cfg = mpe_world_step_cfg (world);
    const vector4 q = hull -> orientation;
    vector3 candidate_positions [MIG_HULL_MAX_VERTS];
    float candidate_penetrations [MIG_HULL_MAX_VERTS];
    int candidate_count = 0;
    if (hull -> hull_analytic) {
        /* WP4 4.6q: the analytic ellipsoid's exact lowest surface
         * point — a smooth body rests on ONE contact, and the
         * inscribed mesh would understate the depth and misplace it. */
        double rot [9];
        mpe_ell_body_axes (hull, rot);
        const vector3 down = {0.0f, -1.0f, 0.0f};
        const vector3 p = mpe_ell_support_point (hull, rot, down);
        if ((!isfinite (p.x)) || (!isfinite (p.y)) || (!isfinite (p.z))) { return false; }
        const float penetration = plane_y - p.y;
        /* Slop-gated like the mesh walk below. */
        if (penetration > -cfg -> solver.penetration_slop) {
            candidate_positions [0] = p;
            candidate_penetrations [0] = (penetration > 0.0f) ? penetration : 0.0f;
            candidate_count = 1;
        }
    } else {
        for (int i = 0; i < hull -> hull_vert_count; i++) {
            const mig_hull_point *v = &world -> hull_verts [hull -> hull_vert_base + i];
            vector3 p = vector4_rotate_to_vector3 (q, (vector3) {(float) v -> x, (float) v -> y, (float) v -> z});
            p = simd_add (p, hull -> position);
            if ((!isfinite (p.x)) || (!isfinite (p.y)) || (!isfinite (p.z))) { return false; }
            const float penetration = plane_y - p.y;
            /* Slop-gated like collision_static_plane_cube: admit within slop
             * as zero-depth for persistent friction, no bounce. */
            if (penetration > -cfg -> solver.penetration_slop) {
                candidate_positions [candidate_count] = p;
                candidate_penetrations [candidate_count] = (penetration > 0.0f) ? penetration : 0.0f;
                candidate_count++;
            }
        }
    }
    if (candidate_count == 0) { return false; }
    out -> object_a = hull;
    out -> object_b = &world -> static_plane_body;
    out -> normal_vector = (vector3) {0.0f, -1.0f, 0.0f};
    out -> contact_count = 0;
    int max_contacts = (candidate_count < 4) ? candidate_count : 4;
    for (int i = 0; i < max_contacts; i++) {
        int best = i;
        for (int j = i + 1; j < candidate_count; j++) {
            if (candidate_penetrations [j] > candidate_penetrations [best]) { best = j; }
        }
        if (best != i) {
            vector3 temp_position = candidate_positions [i];
            candidate_positions [i] = candidate_positions [best];
            candidate_positions [best] = temp_position;
            float temp_pen = candidate_penetrations [i];
            candidate_penetrations [i] = candidate_penetrations [best];
            candidate_penetrations [best] = temp_pen;
        }
        contact_point_data *cp = &out -> contacts [out -> contact_count];
        cp -> position = candidate_positions [i];
        cp -> penetration = candidate_penetrations [i];
        out -> contact_count++;
    }
    return true;
}
bool mpe_hull_collide_sphere (rigidbody *hull, rigidbody *sphere, void *out_p, mpe_world_t *world) {
    collision_data *out = (collision_data *) out_p;
    if ((!hull) || (!sphere) || (!out) || (!world)) { return false; }
    if ((hull -> type != object_hull) || (sphere -> type != object_sphere)) { return false; }
    if (!mpe_world_step_cfg (world) -> composite.hull) { world -> hull_flag_skips++; return false; }
    if (!mpe_hull_slice_ok (world, hull)) { return false; }
    if (!isfinite (sphere -> radius) || sphere -> radius <= 0.0f) { return false; }
    /* Sphere centre in the hull's COM-local frame (conjugate rotation;
     * vector4_rotate_to_vector3 normalises internally). */
    const vector4 q = hull -> orientation;
    const vector4 q_conj = {q.w, -q.x, -q.y, -q.z};
    const vector3 d = simd_sub (sphere -> position, hull -> position);
    const vector3 c_local = vector4_rotate_to_vector3 (q_conj, d);
    if ((!isfinite (c_local.x)) || (!isfinite (c_local.y)) || (!isfinite (c_local.z))) { return false; }
    mig_hull_sat_result r;
    const double center [3] = {(double) c_local.x, (double) c_local.y, (double) c_local.z};
    mig_hull_err e;
    if (hull -> hull_analytic) {
        /* WP4 4.6q: analytic ellipsoid vs sphere — the sphere centre is
         * already in the hull's COM-local frame, where the ellipsoid is
         * axis-aligned at the origin. */
        double semi [3];
        mpe_hull_semi3 (hull, semi);
        e = mig_hull_sat_ellipsoid_sphere (semi, center, (double) sphere -> radius, &r);
    } else {
        e = mig_hull_sat_hull_sphere (&world -> hull_verts [hull -> hull_vert_base],
                                      hull -> hull_vert_count,
                                      &world -> hull_faces [hull -> hull_face_base],
                                      hull -> hull_face_count,
                                      center, (double) sphere -> radius, &r);
    }
    if (e != mig_hull_ok) { return false; }
    if (!r.overlap) { return false; }
    /* Axis: hull-local, FROM the hull TOWARD the sphere → world. */
    const vector3 n_local = {(float) r.axis [0], (float) r.axis [1], (float) r.axis [2]};
    const vector3 n = vector4_rotate_to_vector3 (q, n_local);
    if ((!isfinite (n.x)) || (!isfinite (n.y)) || (!isfinite (n.z))) { return false; }
    float depth = (float) r.depth;
    if (depth < 0.0f) { depth = 0.0f; } /* touching = overlap at depth 0 */
    out -> object_a = hull;
    out -> object_b = sphere;
    out -> normal_vector = n;
    out -> contact_count = 1;
    contact_point_data *cp = &out -> contacts [0];
    /* Deepest sphere point toward the hull (on the sphere surface). */
    cp -> position = simd_sub (sphere -> position, simd_scale (n, sphere -> radius));
    cp -> penetration = depth;
    return true;
}
bool mpe_hull_collide_cube (rigidbody *hull, rigidbody *cube, void *out_p, mpe_world_t *world) {
    collision_data *out = (collision_data *) out_p;
    if ((!hull) || (!cube) || (!out) || (!world)) { return false; }
    if ((hull -> type != object_hull) || (cube -> type != object_cube)) { return false; }
    if (!mpe_world_step_cfg (world) -> composite.hull) { world -> hull_flag_skips++; return false; }
    if (!mpe_hull_slice_ok (world, hull)) { return false; }
    const vector3 he = cube -> half_extensions;
    if ((!isfinite (he.x)) || (!isfinite (he.y)) || (!isfinite (he.z))) { return false; }
    /* Hull vertices into the cube's COM-local frame: there the box is
     * AXIS-ALIGNED by construction (half extensions), so the 2.5.4
     * hull-vs-box reference applies unchanged. Rotations preserve
     * distances, so the SAT depth is frame-independent. */
    const vector4 qc = cube -> orientation;
    const vector4 qc_conj = {qc.w, -qc.x, -qc.y, -qc.z};
    const vector4 qh = hull -> orientation;
    mig_hull_sat_result r;
    mig_hull_err e;
    if (hull -> hull_analytic) {
        /* WP4 4.6q: analytic ellipsoid vs box — pose the ellipsoid in
         * the cube's COM-local frame (there the box is axis-aligned at
         * the origin) and run the 4.6q reference. Rotations preserve
         * distances, so the SAT depth is frame-independent. */
        double semi [3];
        mpe_hull_semi3 (hull, semi);
        const vector3 c_local = vector4_rotate_to_vector3 (qc_conj, simd_sub (hull -> position, cube -> position));
        if ((!isfinite (c_local.x)) || (!isfinite (c_local.y)) || (!isfinite (c_local.z))) { return false; }
        double rot_a [9];
        mpe_ell_body_axes (hull, rot_a);
        for (int k = 0; k < 3; k++) { /* each body column through qc_conj */
            const vector3 col = vector4_rotate_to_vector3 (qc_conj,
                                                           (vector3) {(float) rot_a [3 * k], (float) rot_a [3 * k + 1], (float) rot_a [3 * k + 2]});
            rot_a [3 * k] = (double) col.x;
            rot_a [3 * k + 1] = (double) col.y;
            rot_a [3 * k + 2] = (double) col.z;
        }
        const double ca [3] = {(double) c_local.x, (double) c_local.y, (double) c_local.z};
        const double bc [3] = {0.0, 0.0, 0.0};
        const double bh [3] = {(double) he.x, (double) he.y, (double) he.z};
        e = mig_hull_sat_ellipsoid_box (semi, ca, rot_a, bc, bh, &r);
    } else {
        mig_hull_point local [MIG_HULL_MAX_VERTS];
        for (int i = 0; i < hull -> hull_vert_count; i++) {
            const mig_hull_point *v = &world -> hull_verts [hull -> hull_vert_base + i];
            vector3 p = vector4_rotate_to_vector3 (qh, (vector3) {(float) v -> x, (float) v -> y, (float) v -> z});
            p = simd_add (p, hull -> position);
            p = simd_sub (p, cube -> position);
            p = vector4_rotate_to_vector3 (qc_conj, p);
            if ((!isfinite (p.x)) || (!isfinite (p.y)) || (!isfinite (p.z))) { return false; }
            local [i].x = (double) p.x;
            local [i].y = (double) p.y;
            local [i].z = (double) p.z;
        }
        const double center [3] = {0.0, 0.0, 0.0};
        const double half [3] = {(double) he.x, (double) he.y, (double) he.z};
        e = mig_hull_sat_hull_box (local, hull -> hull_vert_count,
                                   &world -> hull_faces [hull -> hull_face_base],
                                   hull -> hull_face_count, center, half, &r);
    }
    if (e != mig_hull_ok) { return false; }
    if (!r.overlap) { return false; }
    /* Axis: cube-local, FROM the hull TOWARD the box → world. */
    const vector3 n_local = {(float) r.axis [0], (float) r.axis [1], (float) r.axis [2]};
    const vector3 n = vector4_rotate_to_vector3 (qc, n_local);
    if ((!isfinite (n.x)) || (!isfinite (n.y)) || (!isfinite (n.z))) { return false; }
    float depth = (float) r.depth;
    if (depth < 0.0f) { depth = 0.0f; }
    out -> object_a = hull;
    out -> object_b = cube;
    out -> normal_vector = n;
    out -> contact_count = 1;
    contact_point_data *cp = &out -> contacts [0];
    /* Cube-surface point on the hull side: centre − n·(box support along
     * −n). Deterministic and inside the overlap for convex pairs. */
    const vector3 ax0 = vector4_rotate_to_vector3 (qc, (vector3) {1.0f, 0.0f, 0.0f});
    const vector3 ax1 = vector4_rotate_to_vector3 (qc, (vector3) {0.0f, 1.0f, 0.0f});
    const vector3 ax2 = vector4_rotate_to_vector3 (qc, (vector3) {0.0f, 0.0f, 1.0f});
    const float support = he.x * fabsf (vector3_dot (ax0, n)) + he.y * fabsf (vector3_dot (ax1, n)) +
                          he.z * fabsf (vector3_dot (ax2, n));
    cp -> position = simd_sub (cube -> position, simd_scale (n, support));
    cp -> penetration = depth;
    return true;
}
/* Finite-cylinder SAT proxy: a closed convex 16-gon prism in the cylinder's
 * COM frame (axle = local X). No trig in engine coordinates — this is a
 * contact-only convex stand-in, built from the shared deterministic
 * sin/cos used by the rotor integrator. 32 vertices / 60 triangles fit the
 * pure-data hull SAT contract exactly (triangles, outward winding). */
#define MPE_HULL_CYL_SEGS 16
#define MPE_HULL_CYL_VERTS (2 * MPE_HULL_CYL_SEGS)
#define MPE_HULL_CYL_FACES (4 * MPE_HULL_CYL_SEGS - 4)
static void mpe_cylinder_sat_proxy (const rigidbody *cyl, mig_hull_point *verts, int *faces) {
    const double half = (double) cyl -> cylinder_half_length;
    const double radius = (double) cyl -> radius;
    const double tau = 6.28318530717958647692;
    for (int i = 0; i < MPE_HULL_CYL_SEGS; i++) {
        const double angle = tau * (double) i / (double) MPE_HULL_CYL_SEGS;
        const double y = radius * det_cos (angle);
        const double z = radius * det_sin (angle);
        verts [i].x = half; verts [i].y = y; verts [i].z = z;
        verts [MPE_HULL_CYL_SEGS + i].x = -half;
        verts [MPE_HULL_CYL_SEGS + i].y = y;
        verts [MPE_HULL_CYL_SEGS + i].z = z;
    }
    int k = 0;
    for (int i = 0; i < MPE_HULL_CYL_SEGS; i++) {
        const int n = (i + 1) % MPE_HULL_CYL_SEGS;
        /* Side quad [front_i, back_i, back_n, front_n] wound outward. */
        faces [k++] = i; faces [k++] = MPE_HULL_CYL_SEGS + i; faces [k++] = MPE_HULL_CYL_SEGS + n;
        faces [k++] = i; faces [k++] = MPE_HULL_CYL_SEGS + n; faces [k++] = n;
    }
    for (int i = 1; i < MPE_HULL_CYL_SEGS - 1; i++) {
        faces [k++] = 0; faces [k++] = i; faces [k++] = i + 1; /* +X cap */
        faces [k++] = MPE_HULL_CYL_SEGS; faces [k++] = MPE_HULL_CYL_SEGS + i + 1;
        faces [k++] = MPE_HULL_CYL_SEGS + i; /* -X cap */
    }
}
bool mpe_hull_collide_cylinder (rigidbody *hull, rigidbody *cylinder, void *out_p, mpe_world_t *world) {
    collision_data *out = (collision_data *) out_p;
    if ((!hull) || (!cylinder) || (!out) || (!world)) { return false; }
    if ((hull -> type != object_hull) || (cylinder -> type != object_cylinder)) { return false; }
    if (!mpe_world_step_cfg (world) -> composite.hull) { world -> hull_flag_skips++; return false; }
    if (!mpe_hull_slice_ok (world, hull)) { return false; }
    if ((!isfinite (cylinder -> radius)) || (cylinder -> radius <= 0.0f) ||
        (!isfinite (cylinder -> cylinder_half_length)) || (cylinder -> cylinder_half_length <= 0.0f)) { return false; }

    mig_hull_point cyl_verts [MPE_HULL_CYL_VERTS];
    int cyl_faces [MPE_HULL_CYL_FACES * 3];
    mpe_cylinder_sat_proxy (cylinder, cyl_verts, cyl_faces);
    const vector4 qh = hull -> orientation;
    const vector4 qh_conj = {qh.w, -qh.x, -qh.y, -qh.z};
    const vector4 qc = cylinder -> orientation;
    const vector4 qc_conj = {qc.w, -qc.x, -qc.y, -qc.z};

    mig_hull_sat_result r;
    mig_hull_err e;
    if (hull -> hull_analytic) {
        /* Ellipsoid is the reference A at its own origin; pose the cylinder
         * proxy in the ellipsoid's COM-local frame. Axis comes back FROM the
         * hull TOWARD the cylinder, as every hull handler promises. */
        double semi [3];
        mpe_hull_semi3 (hull, semi);
        mig_hull_point local [MPE_HULL_CYL_VERTS];
        for (int i = 0; i < MPE_HULL_CYL_VERTS; i++) {
            vector3 p = vector4_rotate_to_vector3 (qc, (vector3) {(float) cyl_verts [i].x,
                                                                   (float) cyl_verts [i].y,
                                                                   (float) cyl_verts [i].z});
            p = simd_add (p, cylinder -> position);
            p = simd_sub (p, hull -> position);
            p = vector4_rotate_to_vector3 (qh_conj, p);
            if ((!isfinite (p.x)) || (!isfinite (p.y)) || (!isfinite (p.z))) { return false; }
            local [i].x = (double) p.x; local [i].y = (double) p.y; local [i].z = (double) p.z;
        }
        e = mig_hull_sat_ellipsoid_mesh (semi, local, MPE_HULL_CYL_VERTS,
                                         cyl_faces, MPE_HULL_CYL_FACES, &r);
    } else {
        /* Mesh hull vertices into the cylinder's COM frame; there the prism
         * proxy is axis-aligned, so the 2.6.4 hull-hull SAT applies. */
        mig_hull_point local [MIG_HULL_MAX_VERTS];
        for (int i = 0; i < hull -> hull_vert_count; i++) {
            const mig_hull_point *v = &world -> hull_verts [hull -> hull_vert_base + i];
            vector3 p = vector4_rotate_to_vector3 (qh, (vector3) {(float) v -> x, (float) v -> y, (float) v -> z});
            p = simd_add (p, hull -> position);
            p = simd_sub (p, cylinder -> position);
            p = vector4_rotate_to_vector3 (qc_conj, p);
            if ((!isfinite (p.x)) || (!isfinite (p.y)) || (!isfinite (p.z))) { return false; }
            local [i].x = (double) p.x; local [i].y = (double) p.y; local [i].z = (double) p.z;
        }
        e = mig_hull_sat_hull_hull (&world -> hull_verts [hull -> hull_vert_base], hull -> hull_vert_count,
                                    &world -> hull_faces [hull -> hull_face_base], hull -> hull_face_count,
                                    local, MPE_HULL_CYL_VERTS, cyl_faces, MPE_HULL_CYL_FACES, &r);
    }
    if (e != mig_hull_ok) { return false; }
    if (!r.overlap) { return false; }
    /* r.axis is in the reference frame used above (hull-local for analytic,
     * cylinder-local for mesh hulls); both rotate to the same world normal. */
    const vector3 n_local = {(float) r.axis [0], (float) r.axis [1], (float) r.axis [2]};
    const vector3 n = vector4_rotate_to_vector3 (hull -> hull_analytic ? qh : qc, n_local);
    if ((!isfinite (n.x)) || (!isfinite (n.y)) || (!isfinite (n.z))) { return false; }
    float depth = (float) r.depth;
    if (depth < 0.0f) { depth = 0.0f; }
    out -> object_a = hull;
    out -> object_b = cylinder;
    out -> normal_vector = n;
    out -> contact_count = 1;
    contact_point_data *cp = &out -> contacts [0];
    /* Cylinder support on the hull side: exact for the finite solid (not
     * the prism proxy), so the point stays on the analytic axle/cap/rim. */
    const float cross = sqrtf (n.y * n.y + n.z * n.z);
    const float support = cylinder -> cylinder_half_length * fabsf (n.x) + cylinder -> radius * cross;
    cp -> position = simd_sub (cylinder -> position, simd_scale (n, support));
    cp -> penetration = depth;
    return true;
}
bool mpe_hull_collide_hull (rigidbody *a, rigidbody *b, void *out_p, mpe_world_t *world) {
    collision_data *out = (collision_data *) out_p;
    if ((!a) || (!b) || (!out) || (!world)) { return false; }
    if ((a -> type != object_hull) || (b -> type != object_hull)) { return false; }
    if (!mpe_world_step_cfg (world) -> composite.hull) { world -> hull_flag_skips++; return false; }
    if ((!mpe_hull_slice_ok (world, a)) || (!mpe_hull_slice_ok (world, b))) { return false; }
    /* Four pair shapes: BOTH analytic (the exact ellipsoid-pair
     * reference — two exact ellipsoids must not degenerate to one of
     * them vs the other's smaller inscribed mesh), A analytic (B is a
     * mesh kind: B's mesh into A's COM-local frame), B analytic (the
     * reference runs with the ELLIPSOID as its A — axis-aligned at the
     * origin — and A's mesh transformed into B's frame), or the 2.6.4
     * mesh pair unchanged. Rotations preserve distances, so the SAT
     * depth is frame-independent in every branch. */
    const vector4 qa = a -> orientation;
    const vector4 qa_conj = {qa.w, -qa.x, -qa.y, -qa.z};
    const vector4 qb = b -> orientation;
    mig_hull_sat_result r;
    mig_hull_err e;
    if ((a -> hull_analytic) && (b -> hull_analytic)) {
        /* WP4 4.6q: both exact — the ellipsoid-pair reference. B is
         * posed in A's COM-local frame: centre through qa_conj, each
         * stored column re-rotated by qa_conj (columns stay columns). */
        double semi_a [3], semi_b3 [3];
        mpe_hull_semi3 (a, semi_a);
        mpe_hull_semi3 (b, semi_b3);
        const vector3 c_b_local = vector4_rotate_to_vector3 (qa_conj, simd_sub (b -> position, a -> position));
        if ((!isfinite (c_b_local.x)) || (!isfinite (c_b_local.y)) || (!isfinite (c_b_local.z))) { return false; }
        double rot_b_local [9];
        mpe_ell_body_axes (b, rot_b_local);
        for (int k = 0; k < 3; k++) {
            const vector3 col = vector4_rotate_to_vector3 (qa_conj,
                                                           (vector3) {(float) rot_b_local [3 * k], (float) rot_b_local [3 * k + 1], (float) rot_b_local [3 * k + 2]});
            rot_b_local [3 * k] = (double) col.x;
            rot_b_local [3 * k + 1] = (double) col.y;
            rot_b_local [3 * k + 2] = (double) col.z;
        }
        const double cb [3] = {(double) c_b_local.x, (double) c_b_local.y, (double) c_b_local.z};
        e = mig_hull_sat_ellipsoid_pair (semi_a, cb, rot_b_local, semi_b3, &r);
    } else if (a -> hull_analytic) {
        /* WP4 4.6q: A analytic, B a mesh kind — B's mesh into A's
         * frame, where the ellipsoid is axis-aligned at the origin. */
        double semi_a [3];
        mpe_hull_semi3 (a, semi_a);
        mig_hull_point localb [MIG_HULL_MAX_VERTS];
        for (int i = 0; i < b -> hull_vert_count; i++) {
            const mig_hull_point *v = &world -> hull_verts [b -> hull_vert_base + i];
            vector3 p = vector4_rotate_to_vector3 (qb, (vector3) {(float) v -> x, (float) v -> y, (float) v -> z});
            p = simd_add (p, b -> position);
            p = simd_sub (p, a -> position);
            p = vector4_rotate_to_vector3 (qa_conj, p);
            if ((!isfinite (p.x)) || (!isfinite (p.y)) || (!isfinite (p.z))) { return false; }
            localb [i].x = (double) p.x;
            localb [i].y = (double) p.y;
            localb [i].z = (double) p.z;
        }
        e = mig_hull_sat_ellipsoid_mesh (semi_a, localb, b -> hull_vert_count,
                                         &world -> hull_faces [b -> hull_face_base],
                                         b -> hull_face_count, &r);
    } else if (b -> hull_analytic) {
        /* WP4 4.6q: B analytic, A a mesh kind — the reference's A is
         * the ellipsoid (b, axis-aligned at ITS origin); A's mesh is
         * transformed into b's frame. The result axis points FROM the
         * ellipsoid (b) TOWARD the mesh (a) in b-local — negated and
         * re-expressed a-local in the shared consumption below. */
        double semi_b3 [3];
        mpe_hull_semi3 (b, semi_b3);
        const vector4 qb_conj = {qb.w, -qb.x, -qb.y, -qb.z};
        mig_hull_point locala [MIG_HULL_MAX_VERTS];
        for (int i = 0; i < a -> hull_vert_count; i++) {
            const mig_hull_point *v = &world -> hull_verts [a -> hull_vert_base + i];
            vector3 p = vector4_rotate_to_vector3 (qa, (vector3) {(float) v -> x, (float) v -> y, (float) v -> z});
            p = simd_add (p, a -> position);
            p = simd_sub (p, b -> position);
            p = vector4_rotate_to_vector3 (qb_conj, p);
            if ((!isfinite (p.x)) || (!isfinite (p.y)) || (!isfinite (p.z))) { return false; }
            locala [i].x = (double) p.x;
            locala [i].y = (double) p.y;
            locala [i].z = (double) p.z;
        }
        e = mig_hull_sat_ellipsoid_mesh (semi_b3, locala, a -> hull_vert_count,
                                         &world -> hull_faces [a -> hull_face_base],
                                         a -> hull_face_count, &r);
    } else {
        /* B's vertices into A's COM-local frame; A's stored slice is
         * already local, so the 2.6.4 generic pair applies unchanged. */
        mig_hull_point localb [MIG_HULL_MAX_VERTS];
        for (int i = 0; i < b -> hull_vert_count; i++) {
            const mig_hull_point *v = &world -> hull_verts [b -> hull_vert_base + i];
            vector3 p = vector4_rotate_to_vector3 (qb, (vector3) {(float) v -> x, (float) v -> y, (float) v -> z});
            p = simd_add (p, b -> position);
            p = simd_sub (p, a -> position);
            p = vector4_rotate_to_vector3 (qa_conj, p);
            if ((!isfinite (p.x)) || (!isfinite (p.y)) || (!isfinite (p.z))) { return false; }
            localb [i].x = (double) p.x;
            localb [i].y = (double) p.y;
            localb [i].z = (double) p.z;
        }
        e = mig_hull_sat_hull_hull (&world -> hull_verts [a -> hull_vert_base], a -> hull_vert_count,
                                    &world -> hull_faces [a -> hull_face_base], a -> hull_face_count,
                                    localb, b -> hull_vert_count,
                                    &world -> hull_faces [b -> hull_face_base], b -> hull_face_count,
                                    &r);
    }
    if (e != mig_hull_ok) { return false; }
    if (!r.overlap) { return false; }
    /* Axis: A-local, FROM A TOWARD B → world. For the b-analytic
     * branch the SAT ran with the ellipsoid as its A (axis from b
     * toward a, b-local): negate to a→b, then express a-local. */
    vector3 n_local;
    if ((b -> hull_analytic) && (!a -> hull_analytic)) {
        const vector3 nl_b = {(float) r.axis [0], (float) r.axis [1], (float) r.axis [2]};
        const vector3 nl_ba_world = vector4_rotate_to_vector3 (qb, nl_b);
        n_local = vector4_rotate_to_vector3 (qa_conj, vector3_scaling (nl_ba_world, -1.0f));
    } else {
        n_local = (vector3) {(float) r.axis [0], (float) r.axis [1], (float) r.axis [2]};
    }
    const vector3 n = vector4_rotate_to_vector3 (qa, n_local);
    if ((!isfinite (n.x)) || (!isfinite (n.y)) || (!isfinite (n.z))) { return false; }
    float depth = (float) r.depth;
    if (depth < 0.0f) { depth = 0.0f; }
    /* Contact: midpoint of the two SAT support points along ±n (the
     * standard single-point SAT contact approximation). Analytic
     * bodies use the exact closed-form support, mesh kinds walk the
     * pool slice. */
    double rot_a [9], rot_b [9];
    if (a -> hull_analytic) { mpe_ell_body_axes (a, rot_a); }
    if (b -> hull_analytic) { mpe_ell_body_axes (b, rot_b); }
    vector3 pa, pb;
    if (!mpe_hull_support_along (world, a, a -> hull_analytic ? rot_a : NULL, n, &pa)) { return false; }
    if (!mpe_hull_support_along (world, b, b -> hull_analytic ? rot_b : NULL,
                                 vector3_scaling (n, -1.0f), &pb)) { return false; }
    out -> object_a = a;
    out -> object_b = b;
    out -> normal_vector = n;
    out -> contact_count = 1;
    contact_point_data *cp = &out -> contacts [0];
    cp -> position = simd_scale (simd_add (pa, pb), 0.5f);
    cp -> penetration = depth;
    return true;
}
