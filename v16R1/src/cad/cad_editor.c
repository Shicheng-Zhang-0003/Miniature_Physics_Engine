/* MIG WP4/WP8: miniature CAD editor — headless design model. See
 * cad_editor.h for the contract. GTK/input callers reach this model
 * through cad_menu_logic.c and cad_window_design(); persistence uses the
 * MIG spec grammar (v1 colour, v2 name amendment); build uses the
 * mig_bridge seam; every verb is write-on-success with named errors. */
#include "cad_editor.h"
#include "../core/mig_mass.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

/* ---- forward declarations ------------------------------------------ */

static int cad_validate_part (const mig_part *p);
static float cad_snap_component (float value, float step);
static vector3 cad_snap_position (vector3 position, float step);
static char cad_plan_glyph (mig_part_type type);
static void cad_axis_extents (const mig_part *part, float half [3]);

/* ---- quaternion / vector helpers ----------------------------------- */

/* The engine's own unit check, mirrored (mig_mass.c mig_compose pass 0):
 * n2 = |q|^2 in double, reject outside 1 +- 1e-4 or non-finite. */
static bool cad_quat_unit (vector4 q) {
    const double n2 = (double) q.w * (double) q.w +
                      (double) q.x * (double) q.x +
                      (double) q.y * (double) q.y +
                      (double) q.z * (double) q.z;
    const double a = (n2 > 1.0) ? (n2 - 1.0) : (1.0 - n2);
    return isfinite (n2) && isfinite (a) && (a <= 1e-4);
}

static bool cad_finite3 (vector3 v) {
    return isfinite (v.x) && isfinite (v.y) && isfinite (v.z);
}

/* Assembly frame <-> one part's local frame. The conjugate is the inverse
 * rotation for a unit quaternion; vector4_rotate_to_vector3 normalises, so
 * a drifted quat cannot scale the point. Subtractive verbs author voids in
 * the ASSEMBLY frame (the same frame as part positions), then partition in
 * the target's local frame so a moved or rotated target cuts correctly. */
static vector3 cad_to_part_local (const mig_part *part, vector3 world) {
    const vector4 inverse = {part -> orientation.w, -part -> orientation.x,
                             -part -> orientation.y, -part -> orientation.z};
    return vector4_rotate_to_vector3 (inverse,
                                      vector3_subtraction (world, part -> position));
}

static vector3 cad_from_part_local (const mig_part *part, vector3 local) {
    return vector3_addition (part -> position,
                             vector4_rotate_to_vector3 (part -> orientation, local));
}

/* mig_part_tensor_local's dims rules, mirrored for early refusal:
 * per-type subsets, every dimension finite and strictly positive.
 * WP7 7.0b: a VOID record validates by its GEOMETRY TWIN's rules —
 * the same dim fields carry the void's size. */
static bool cad_dims_valid (const mig_part *p) {
    if (!isfinite (p -> radius) || !isfinite (p -> cylinder_half_length) ||
        !cad_finite3 (p -> half_extensions)) {
        return false;
    }
    switch (p -> type) {
        case mig_part_sphere: return p -> radius > 0.0f;
        case mig_part_cube: return (p -> half_extensions.x > 0.0f) &&
                                   (p -> half_extensions.y > 0.0f) &&
                                   (p -> half_extensions.z > 0.0f);
        case mig_part_cylinder: return (p -> radius > 0.0f) &&
                                       (p -> cylinder_half_length > 0.0f);
        case mig_part_void_sphere: return p -> radius > 0.0f;
        case mig_part_void_cube: return (p -> half_extensions.x > 0.0f) &&
                                        (p -> half_extensions.y > 0.0f) &&
                                        (p -> half_extensions.z > 0.0f);
        case mig_part_void_cylinder: return (p -> radius > 0.0f) &&
                                            (p -> cylinder_half_length > 0.0f);
        default: return false;
    }
}

/* One shared validator for every part-entering verb. Returns the
 * same-named cad_err the compose path would surface later — refusing
 * at the door keeps the design always buildable. WP7 7.0b: a VOID
 * record enters on its twin's dims rules with DENSITY interpretation
 * ONLY (explicit mass on a void is meaningless — cad_bad_mass_mode,
 * the same named rule the signed compose enforces); the density value
 * itself still passes the strictly-positive mass check below. */
static int cad_validate_part (const mig_part *p) {
    if (!p) { return cad_null; }
    if ((p -> type != mig_part_sphere) && (p -> type != mig_part_cube) &&
        (p -> type != mig_part_cylinder) &&
        (p -> type != mig_part_void_sphere) && (p -> type != mig_part_void_cube) &&
        (p -> type != mig_part_void_cylinder)) {
        return cad_bad_type;
    }
    if (!cad_dims_valid (p)) { return cad_bad_dims; }
    if (!cad_finite3 (p -> position)) { return cad_bad_pose; }
    if (!cad_quat_unit (p -> orientation)) { return cad_bad_quat; }
    if ((p -> type >= mig_part_void_sphere) &&
        (p -> mass_mode != mig_mass_mode_density)) {
        return cad_bad_mass_mode;
    }
    if (!isfinite (p -> mass) || (p -> mass <= 0.0f)) { return cad_bad_mass; }
    return cad_ok;
}

/* ---- undo/redo stack -------------------------------------------------
 * WP8: multi-level undo/redo. Every mutating verb pushes one snapshot
 * onto the design's OWN stack (cad_undo_push_internal). Stacks are not
 * module statics: initializing a staging/loaded design must not erase
 * the user's history. Snapshots cover authored state only, never the
 * stacks/clipboard, so restoring one cannot corrupt undo bookkeeping. */

static cad_design_state cad_core_snapshot (const cad_design *design) {
    cad_design_state snap;
    memcpy (&snap, design, sizeof (snap));
    return snap;
}

static void cad_core_restore (cad_design *design, const cad_design_state *snap) {
    memcpy (design, snap, sizeof (*snap));
}

/* WP7 7.0c: single-level undo snapshot (legacy cad_undo contract). */
static void cad_undo_snapshot (cad_design *design) {
    design -> legacy_undo_snap = cad_core_snapshot (design);
    design -> legacy_undo_available = 1;
}

/* Push a CALLER-SUPPLIED snapshot. Composite verbs that allocate a group
 * id must snapshot BEFORE the allocation so undo also rolls the id pool
 * back; cad_undo_push_internal is the ordinary "snapshot now" wrapper. */
static void cad_undo_push_state (cad_design *design,
                                 const cad_design_state *snap) {
    if (!design) { return; }
    if (design -> undo_top >= CAD_UNDO_DEPTH - 1) {
        memmove (design -> undo_stack, design -> undo_stack + 1,
                 (size_t) (CAD_UNDO_DEPTH - 1) * sizeof (cad_design_state));
        design -> undo_top = CAD_UNDO_DEPTH - 1;
    } else {
        design -> undo_top++;
    }
    design -> undo_stack [design -> undo_top] = *snap;
    /* A new mutate clears the redo stack. */
    design -> redo_top = -1;
}

static void cad_undo_push_internal (cad_design *design) {
    if (!design) { return; }
    cad_design_state snap = cad_core_snapshot (design);
    cad_undo_push_state (design, &snap);
}

/* ---- group id management --------------------------------------------
 * Group ids are allocated from a per-design pool; -1 means ungrouped.
 * Group 0 is reserved (never allocated). */

static int cad_group_alloc (cad_design *design) {
    for (int i = 0; i < CAD_GROUP_MAX; i++) {
        int id = (design -> group_next_id + i) % CAD_GROUP_MAX;
        if (id == 0) continue;          /* skip reserved */
        if (!design -> group_in_use [id]) {
            design -> group_in_use [id] = 1;
            design -> group_next_id = (id + 1) % CAD_GROUP_MAX;
            return id;
        }
    }
    return -1; /* no free ids */
}

static void cad_group_free (cad_design *design, int id) {
    if (id <= 0 || id >= CAD_GROUP_MAX) return;
    design -> group_in_use [id] = 0;
}

/* ---- Phase 1: effective target set ----------------------------------
 * One rule for every mutating verb: an explicit multi-selection overrides
 * the older "active + group" rule. Both paths are computed from THIS
 * design only — no module statics and no hidden second model. */
typedef struct {
    int index [CAD_MAX_PARTS];
    int count;
} cad_target_set;

static void cad_targets (const cad_design *design, int active,
                         cad_target_set *out) {
    out -> count = 0;
    if (!design) { return; }
    for (int i = 0; i < design -> count; i++) {
        if (design -> selection [i]) { out -> index [out -> count++] = i; }
    }
    if (out -> count > 0) { return; } /* explicit mask wins */
    if ((active < 0) || (active >= design -> count)) { return; }
    out -> index [out -> count++] = active;
    const int gid = design -> group_id [active];
    if (gid < 0) { return; }
    for (int i = 0; i < design -> count; i++) {
        if (i != active && design -> group_id [i] == gid) {
            out -> index [out -> count++] = i;
        }
    }
}

static int cad_targets_locked (const cad_design *design,
                               const cad_target_set *targets) {
    for (int k = 0; k < targets -> count; k++) {
        if (design -> part_locked [targets -> index [k]]) { return cad_locked; }
    }
    return cad_ok;
}

/* Every part slot carries the same three editor flags; an erase/apply
 * path MUST copy all of them, and a vacated slot must look like a fresh
 * part (visible, unlocked, unselected). */
static void cad_reset_slot_flags (cad_design *design, int index) {
    design -> selection [index] = 0;
    design -> part_visible [index] = 1;
    design -> part_locked [index] = 0;
}

/* ---- clipboard -----------------------------------------------------
 * WP8: copy/paste clipboard. Holds full part identity (geometry, group,
 * colour, name) copied via cad_copy. It lives in the design, so two
 * open editors cannot overwrite each other's clipboard. */

/* ---- spec grammar name charset -------------------------------------
 * [A-Za-z0-9_-], 1..63 bytes. */
static bool cad_name_legal (const char *name) {
    if (!name) { return false; }
    size_t len = strlen (name);
    if ((len == 0) || (len >= MIG_SPEC_NAME_LEN)) { return false; }
    for (size_t i = 0; i < len; i++) {
        const char c = name [i];
        if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
              (c >= '0' && c <= '9') || (c == '_') || (c == '-'))) {
            return false;
        }
    }
    return true;
}

/* ---- lifecycle ------------------------------------------------------ */

void cad_design_init (cad_design *design) {
    if (!design) { return; }
    memset (design, 0, sizeof (*design));
    design -> count = 0;
    design -> max_parts = CAD_MAX_PARTS;
    design -> name [0] = '\0';
    design -> selected = -1;
    design -> snap_step = 0.0f;
    design -> rot_snap_deg = 0.0f;
    for (int i = 0; i < CAD_MAX_PARTS; i++) {
        design -> group_id [i] = -1;
        design -> parts [i].orientation = vector4_identity ();
        design -> parts [i].mass_mode = mig_mass_mode_density;
        design -> parts [i].mass = CAD_DEFAULT_DENSITY;
        design -> part_color [i] = (vector3) {0.5f, 0.5f, 0.5f};
        memset (&design -> part_surface [i], 0, sizeof (design -> part_surface [i]));
        design -> part_name [i][0] = '\0';
        cad_reset_slot_flags (design, i);
    }
    /* Transient state is per design; memset above zeroed it, so restore
     * the empty-stack sentinels explicitly. */
    design -> undo_top = -1;
    design -> redo_top = -1;
    design -> legacy_undo_available = 0;
    design -> clipboard_count = 0;
    design -> group_next_id = 1;
}

int cad_set_name (cad_design *design, const char *name) {
    if ((!design) || (!name)) { return cad_null; }
    if (!cad_name_legal (name)) { return cad_bad_name; }
    cad_undo_push_internal (design); /* WP8: snapshot before mutation */
    memset (design -> name, 0, sizeof (design -> name));
    strcpy (design -> name, name);
    return cad_ok;
}

/* ---- part CRUD ------------------------------------------------------ */

/* Append without touching undo history. Used by composite verbs (paste,
 * spec load) that take exactly ONE snapshot for the whole operation. */
static int cad_append_no_undo (cad_design *design, const mig_part *part) {
    int e = cad_validate_part (part);
    if (e != cad_ok) { return e; }
    if (!design) { return cad_null; }
    if (design -> count >= design -> max_parts) { return cad_full; }
    int i = design -> count;
    design -> parts [i] = *part;
    design -> group_id [i] = -1;
    design -> part_color [i] = (vector3) {0.5f, 0.5f, 0.5f};
    memset (&design -> part_surface [i], 0, sizeof (design -> part_surface [i]));
    design -> part_name [i][0] = '\0';
    cad_reset_slot_flags (design, i);
    design -> count++;
    return cad_ok;
}

static int cad_append_validated (cad_design *design, const mig_part *part) {
    if (!design) { return cad_null; }
    int e = cad_validate_part (part);
    if (e != cad_ok) { return e; }
    if (design -> count >= design -> max_parts) { return cad_full; }
    cad_undo_push_internal (design); /* WP8: snapshot before mutation */
    return cad_append_no_undo (design, part);
}

int cad_add_part (cad_design *design, const mig_part *part) {
    return cad_append_validated (design, part);
}

int cad_add_sphere (cad_design *design, float radius, vector3 position) {
    mig_part p;
    memset (&p, 0, sizeof (p));
    p.type = mig_part_sphere;
    p.radius = radius;
    p.position = position;
    p.orientation = vector4_identity ();
    p.mass_mode = mig_mass_mode_density;
    p.mass = CAD_DEFAULT_DENSITY;
    return cad_append_validated (design, &p);
}

int cad_add_cube (cad_design *design, vector3 half_extensions, vector3 position) {
    mig_part p;
    memset (&p, 0, sizeof (p));
    p.type = mig_part_cube;
    p.half_extensions = half_extensions;
    p.position = position;
    p.orientation = vector4_identity ();
    p.mass_mode = mig_mass_mode_density;
    p.mass = CAD_DEFAULT_DENSITY;
    return cad_append_validated (design, &p);
}

int cad_add_cylinder (cad_design *design, float radius, float half_length,
                      vector3 position) {
    mig_part p;
    memset (&p, 0, sizeof (p));
    p.type = mig_part_cylinder;
    p.radius = radius;
    p.cylinder_half_length = half_length;
    p.position = position;
    p.orientation = vector4_identity ();
    p.mass_mode = mig_mass_mode_density;
    p.mass = CAD_DEFAULT_DENSITY;
    return cad_append_validated (design, &p);
}

/* WP7 7.0b typed VOID adds — identical authoring shape to the material
 * adds (identity quat, CAD_DEFAULT_DENSITY) but the record is stored
 * VOID-typed and the mass field is its DENSITY in density mode (a void
 * has no explicit-kilogram meaning). The engine's signed compose
 * subtracts the twin-geometry volume at this density. */
int cad_add_void_sphere (cad_design *design, float radius, vector3 position) {
    mig_part p;
    memset (&p, 0, sizeof (p));
    p.type = mig_part_void_sphere;
    p.radius = radius;
    p.position = position;
    p.orientation = vector4_identity ();
    p.mass_mode = mig_mass_mode_density;
    p.mass = CAD_DEFAULT_DENSITY;
    return cad_append_validated (design, &p);
}

int cad_add_void_cube (cad_design *design, vector3 half_extensions,
                       vector3 position) {
    mig_part p;
    memset (&p, 0, sizeof (p));
    p.type = mig_part_void_cube;
    p.half_extensions = half_extensions;
    p.position = position;
    p.orientation = vector4_identity ();
    p.mass_mode = mig_mass_mode_density;
    p.mass = CAD_DEFAULT_DENSITY;
    return cad_append_validated (design, &p);
}

int cad_add_void_cylinder (cad_design *design, float radius, float half_length,
                           vector3 position) {
    mig_part p;
    memset (&p, 0, sizeof (p));
    p.type = mig_part_void_cylinder;
    p.radius = radius;
    p.cylinder_half_length = half_length;
    p.position = position;
    p.orientation = vector4_identity ();
    p.mass_mode = mig_mass_mode_density;
    p.mass = CAD_DEFAULT_DENSITY;
    return cad_append_validated (design, &p);
}

/* Remove one slot without touching undo history. Composite verbs
 * (multi-select delete, subtract) call it once per target after taking a
 * single snapshot. All parallel arrays shift together. */
static void cad_erase_at (cad_design *design, int index) {
    for (int i = index; i < (design -> count - 1); i++) {
        design -> parts [i] = design -> parts [i + 1];
        design -> group_id [i] = design -> group_id [i + 1];
        design -> part_color [i] = design -> part_color [i + 1];
        design -> part_surface [i] = design -> part_surface [i + 1];
        memset (design -> part_name [i], 0, sizeof (design -> part_name [i]));
        strcpy (design -> part_name [i], design -> part_name [i + 1]);
        design -> part_visible [i] = design -> part_visible [i + 1];
        design -> part_locked [i] = design -> part_locked [i + 1];
        design -> selection [i] = design -> selection [i + 1];
    }
    design -> count--;
    memset (&design -> parts [design -> count], 0, sizeof (mig_part));
    design -> parts [design -> count].orientation = vector4_identity ();
    design -> parts [design -> count].mass_mode = mig_mass_mode_density;
    design -> parts [design -> count].mass = CAD_DEFAULT_DENSITY;
    design -> group_id [design -> count] = -1;
    design -> part_color [design -> count] = (vector3) {0.5f, 0.5f, 0.5f};
    memset (&design -> part_surface [design -> count], 0,
            sizeof (design -> part_surface [design -> count]));
    design -> part_name [design -> count][0] = '\0';
    cad_reset_slot_flags (design, design -> count);
}

/* Release group ids that lost their last member after an erase batch. */
static void cad_release_empty_groups (cad_design *design) {
    for (int gid = 1; gid < CAD_GROUP_MAX; gid++) {
        if (!design -> group_in_use [gid]) { continue; }
        int member = 0;
        for (int i = 0; i < design -> count; i++) {
            if (design -> group_id [i] == gid) { member = 1; break; }
        }
        if (!member) { cad_group_free (design, gid); }
    }
}

int cad_delete (cad_design *design, int index) {
    if (!design) { return cad_null; }
    cad_target_set targets;
    cad_targets (design, index, &targets);
    if (targets.count == 0) { return cad_bad_index; }
    int rc = cad_targets_locked (design, &targets);
    if (rc != cad_ok) { return rc; }
    const int old_selected = design -> selected;
    int below = 0;
    for (int k = 0; k < targets.count; k++) {
        if (old_selected >= 0 && targets.index [k] < old_selected) { below++; }
    }
    cad_undo_push_internal (design);
    /* Descending order keeps the remaining target indices valid. */
    for (int k = targets.count - 1; k >= 0; k--) {
        cad_erase_at (design, targets.index [k]);
    }
    design -> selected = -1;
    if (old_selected >= 0) {
        int now = old_selected - below;
        if (now >= 0 && now < design -> count) { design -> selected = now; }
    }
    cad_release_empty_groups (design);
    return cad_ok;
}

int cad_duplicate (cad_design *design, int index, vector3 offset) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    if (!cad_finite3 (offset)) { return cad_bad_pose; }
    if (design -> count >= design -> max_parts) { return cad_full; }
    cad_undo_push_internal (design); /* one snapshot, only on success path */
    mig_part p = design -> parts [index];
    p.position = cad_snap_position (vector3_addition (p.position, offset),
                                    design -> snap_step);
    return cad_append_no_undo (design, &p);
}

int cad_array (cad_design *design, int index, int n, vector3 step) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    if (n <= 0) { return cad_bad_arg; }
    if (n == 1) { return cad_ok; } /* no-op */
    if (!cad_finite3 (step)) { return cad_bad_pose; }
    /* Every refusal, including capacity, precedes the snapshot. */
    if (design -> count + (n - 1) > design -> max_parts) { return cad_full; }
    cad_undo_push_internal (design);
    mig_part original = design -> parts [index];
    for (int k = 1; k < n; k++) {
        mig_part p = original;
        p.position = cad_snap_position (vector3_addition (
            p.position,
            vector3_scaling (step, (float) k)), design -> snap_step);
        int e = cad_append_no_undo (design, &p);
        if (e != cad_ok) { return e; }
    }
    return cad_ok;
}

/* ---- transforms (positions snap to snap_step multiples when
 * snap_step > 0 — snapping is a mode, not a verb) ---- */

int cad_move (cad_design *design, int index, vector3 delta) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    if (!cad_finite3 (delta)) { return cad_bad_pose; }
    cad_target_set targets;
    cad_targets (design, index, &targets);
    int rc = cad_targets_locked (design, &targets);
    if (rc != cad_ok) { return rc; }
    const vector3 old_pos = design -> parts [index].position;
    const vector3 new_pos = cad_snap_position (
        vector3_addition (old_pos, delta), design -> snap_step);
    const vector3 applied = vector3_subtraction (new_pos, old_pos);
    cad_undo_push_internal (design);
    for (int k = 0; k < targets.count; k++) {
        mig_part *part = &design -> parts [targets.index [k]];
        part -> position = cad_snap_position (
            vector3_addition (part -> position, applied), design -> snap_step);
    }
    return cad_ok;
}

int cad_set_position (cad_design *design, int index, vector3 position) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    if (!cad_finite3 (position)) { return cad_bad_pose; }
    cad_target_set targets;
    cad_targets (design, index, &targets);
    int rc = cad_targets_locked (design, &targets);
    if (rc != cad_ok) { return rc; }
    const vector3 old_pos = design -> parts [index].position;
    const vector3 new_pos = cad_snap_position (position, design -> snap_step);
    const vector3 delta = vector3_subtraction (new_pos, old_pos);
    cad_undo_push_internal (design);
    for (int k = 0; k < targets.count; k++) {
        const int i = targets.index [k];
        if (i == index) {
            design -> parts [i].position = new_pos;
        } else {
            design -> parts [i].position = cad_snap_position (
                vector3_addition (design -> parts [i].position, delta),
                design -> snap_step);
        }
    }
    return cad_ok;
}

/* Rotate part `index` about an ASSEMBLY-frame axis (0=x, 1=y, 2=z) by
 * `degrees` (right-hand rule). Composes q_axis * q_part so the axis
 * stays world-anchored no matter the part's current orientation.
 * rot_snap_deg > 0 rounds the request to its multiples FIRST. */
/* Shared rotation-axis/angle helper. rot_snap_deg rounds the request
 * BEFORE the axis-angle conversion, exactly as the original verb did. */
static void cad_rotation_axis (int axis, float degrees, float rot_snap_deg,
                               vector3 *out_axis, float *out_degrees) {
    const vector3 axes [3] = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f},
                              {0.0f, 0.0f, 1.0f}};
    *out_axis = axes [axis];
    *out_degrees = degrees;
    if (rot_snap_deg > 0.0f) {
        *out_degrees = roundf (degrees / rot_snap_deg) * rot_snap_deg;
    }
}

int cad_rotate_degrees (cad_design *design, int index, int axis, float degrees) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    if ((axis < 0) || (axis > 2)) { return cad_bad_arg; }
    if (!isfinite (degrees)) { return cad_bad_arg; }
    cad_target_set targets;
    cad_targets (design, index, &targets);
    int rc = cad_targets_locked (design, &targets);
    if (rc != cad_ok) { return rc; }
    vector3 axle;
    float d;
    cad_rotation_axis (axis, degrees, design -> rot_snap_deg, &axle, &d);
    const vector4 q_axis = vector4_from_axis_with_angle (
        axle, d * (float) MATH_PI / 180.0f);
    cad_undo_push_internal (design);
    for (int k = 0; k < targets.count; k++) {
        mig_part *part = &design -> parts [targets.index [k]];
        /* Compose on the LEFT: the axis is ASSEMBLY-frame anchored. */
        part -> orientation = vector4_multiplication (q_axis, part -> orientation);
    }
    return cad_ok;
}

int cad_rotate_about (cad_design *design, int index, int axis,
                      float degrees, vector3 pivot) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    if ((axis < 0) || (axis > 2)) { return cad_bad_arg; }
    if (!isfinite (degrees) || !cad_finite3 (pivot)) { return cad_bad_arg; }
    cad_target_set targets;
    cad_targets (design, index, &targets);
    int rc = cad_targets_locked (design, &targets);
    if (rc != cad_ok) { return rc; }
    vector3 axle;
    float d;
    cad_rotation_axis (axis, degrees, design -> rot_snap_deg, &axle, &d);
    const vector4 q_axis = vector4_from_axis_with_angle (
        axle, d * (float) MATH_PI / 180.0f);
    cad_undo_push_internal (design);
    for (int k = 0; k < targets.count; k++) {
        mig_part *part = &design -> parts [targets.index [k]];
        vector3 rel = vector3_subtraction (part -> position, pivot);
        part -> position = vector3_addition (
            pivot, vector4_rotate_to_vector3 (q_axis, rel));
        part -> orientation = vector4_multiplication (q_axis, part -> orientation);
    }
    return cad_ok;
}

int cad_scale (cad_design *design, int index, float factor) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    if (!isfinite (factor) || (factor <= 0.0f)) { return cad_bad_dims; }
    cad_target_set targets;
    cad_targets (design, index, &targets);
    int rc = cad_targets_locked (design, &targets);
    if (rc != cad_ok) { return rc; }
    /* A scale that would overflow a primitive dim into non-finite is a
     * refusal; check every target BEFORE the snapshot. */
    for (int k = 0; k < targets.count; k++) {
        const mig_part *part = &design -> parts [targets.index [k]];
        if (!isfinite (part -> radius * factor) ||
            !isfinite (part -> cylinder_half_length * factor) ||
            !isfinite (part -> half_extensions.x * factor) ||
            !isfinite (part -> half_extensions.y * factor) ||
            !isfinite (part -> half_extensions.z * factor)) {
            return cad_bad_dims;
        }
    }
    cad_undo_push_internal (design);
    for (int k = 0; k < targets.count; k++) {
        mig_part *part = &design -> parts [targets.index [k]];
        part -> radius *= factor;
        part -> cylinder_half_length *= factor;
        part -> half_extensions = vector3_scaling (part -> half_extensions, factor);
    }
    return cad_ok;
}

/* Rewrite either mass mode on a part. WP7 7.0b: a VOID record refuses
 * the explicit mode (cad_bad_mass_mode — a void has no kilogram
 * meaning); its density stays rewritable. */
int cad_set_mass (cad_design *design, int index, mig_mass_mode mode, float value) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    if ((mode != mig_mass_mode_explicit) && (mode != mig_mass_mode_density)) {
        return cad_bad_arg;
    }
    if ((design -> parts [index].type >= mig_part_void_sphere) &&
        (mode != mig_mass_mode_density)) {
        return cad_bad_mass_mode;
    }
    if (!isfinite (value) || (value <= 0.0f)) { return cad_bad_mass; }
    cad_target_set targets;
    cad_targets (design, index, &targets);
    int rc = cad_targets_locked (design, &targets);
    if (rc != cad_ok) { return rc; }
    /* A void target can never take explicit kilograms. */
    for (int k = 0; k < targets.count; k++) {
        if (design -> parts [targets.index [k]].type >= mig_part_void_sphere &&
            mode != mig_mass_mode_density) {
            return cad_bad_mass_mode;
        }
    }
    cad_undo_push_internal (design);
    for (int k = 0; k < targets.count; k++) {
        mig_part *part = &design -> parts [targets.index [k]];
        part -> mass_mode = mode;
        part -> mass = value;
    }
    return cad_ok;
}

/* ---- dims resize (the window's scale verb) ----
 * Resize ONE part through the verb matching its type; a mismatch refuses
 * cad_bad_type (a sphere is not resized by the cube verb). WP7 7.0b: a
 * VOID record is resized through the verb matching its GEOMETRY TWIN
 * (void_sphere resizes via the sphere verb, etc.) — the same dim fields
 * carry the void's geometry. Dims must be finite and strictly positive
 * (the mig_compose rule). Write-on-success: a refused resize leaves the
 * part untouched. */

int cad_set_dims_sphere (cad_design *design, int index, float radius) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    const mig_part_type t = design -> parts [index].type;
    if ((t != mig_part_sphere) && (t != mig_part_void_sphere)) { return cad_bad_type; }
    if (!isfinite (radius) || (radius <= 0.0f)) { return cad_bad_dims; }
    cad_target_set targets;
    cad_targets (design, index, &targets);
    int rc = cad_targets_locked (design, &targets);
    if (rc != cad_ok) { return rc; }
    cad_undo_push_internal (design);
    for (int k = 0; k < targets.count; k++) {
        design -> parts [targets.index [k]].radius = radius;
    }
    return cad_ok;
}

int cad_set_dims_cube (cad_design *design, int index, vector3 half_extensions) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    const mig_part_type t = design -> parts [index].type;
    if ((t != mig_part_cube) && (t != mig_part_void_cube)) { return cad_bad_type; }
    if (!cad_finite3 (half_extensions) || (half_extensions.x <= 0.0f) ||
        (half_extensions.y <= 0.0f) || (half_extensions.z <= 0.0f)) {
        return cad_bad_dims;
    }
    cad_target_set targets;
    cad_targets (design, index, &targets);
    int rc = cad_targets_locked (design, &targets);
    if (rc != cad_ok) { return rc; }
    cad_undo_push_internal (design);
    for (int k = 0; k < targets.count; k++) {
        design -> parts [targets.index [k]].half_extensions = half_extensions;
    }
    return cad_ok;
}

int cad_set_dims_cylinder (cad_design *design, int index, float radius,
                           float half_length) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    const mig_part_type t = design -> parts [index].type;
    if ((t != mig_part_cylinder) && (t != mig_part_void_cylinder)) { return cad_bad_type; }
    if (!isfinite (radius) || (radius <= 0.0f) || !isfinite (half_length) ||
        (half_length <= 0.0f)) {
        return cad_bad_dims;
    }
    cad_target_set targets;
    cad_targets (design, index, &targets);
    int rc = cad_targets_locked (design, &targets);
    if (rc != cad_ok) { return rc; }
    cad_undo_push_internal (design);
    for (int k = 0; k < targets.count; k++) {
        mig_part *part = &design -> parts [targets.index [k]];
        part -> radius = radius;
        part -> cylinder_half_length = half_length;
    }
    return cad_ok;
}

/* ---- WP7 7.0c open voids: destructive subtraction verbs -------------
 * These modify an existing MATERIAL part IN PLACE: the target cube is
 * partitioned into at most 6 slabs around the subtracted void region,
 * replacing the original part with the slabs. A one-level undo snapshot
 * is taken automatically before each subtract (cad_undo restores it).
 * Write-on-success: a refused subtract leaves the design untouched.
 * target_index must index an existing cube part; the void region must
 * lie entirely within the target's bounds; slabs of zero thickness are
 * omitted (so the actual slab count may be < 6). Round targets are
 * refused — subtraction is cube-target-only. */
int cad_subtract_box (cad_design *design, int target_index,
                      vector3 void_center, vector3 void_half_extensions) {
    if (!design) { return cad_null; }
    if ((target_index < 0) || (target_index >= design -> count)) {
        return cad_bad_index;
    }
    mig_part *t = &design -> parts [target_index];
    if (t -> type != mig_part_cube) { return cad_bad_type; }
    if (design -> part_locked [target_index]) { return cad_locked; }
    if (!cad_finite3 (void_center) || !cad_finite3 (void_half_extensions)) {
        return cad_bad_pose;
    }
    if ((void_half_extensions.x <= 0.0f) || (void_half_extensions.y <= 0.0f) ||
        (void_half_extensions.z <= 0.0f)) {
        return cad_bad_dims;
    }
    /* The void region must sit inside the target cube. void_center is in
     * the assembly frame; the comparison is local, so a moved or rotated
     * target is judged in its own frame (the pre-fix code compared world
     * coordinates against local half extents and ignored orientation). */
    const vector3 local_void = cad_to_part_local (t, void_center);
    if ((local_void.x + void_half_extensions.x > t -> half_extensions.x) ||
        (local_void.x - void_half_extensions.x < -t -> half_extensions.x) ||
        (local_void.y + void_half_extensions.y > t -> half_extensions.y) ||
        (local_void.y - void_half_extensions.y < -t -> half_extensions.y) ||
        (local_void.z + void_half_extensions.z > t -> half_extensions.z) ||
        (local_void.z - void_half_extensions.z < -t -> half_extensions.z)) {
        return cad_bad_dims; /* void region pokes out of the target cube */
    }
    /* Build up to 6 slabs around the void region within the target's
     * LOCAL box; centres are rotated back into the assembly frame below.
     * Slabs are cubes; zero-thickness slabs are omitted so the actual
     * slab count may be < 6 (an exactly-filling void removes the target
     * entirely). */
    mig_part slabs [6];
    int n = 0;
    float x_lo = -t -> half_extensions.x;
    float x_hi = +t -> half_extensions.x;
    float y_lo = -t -> half_extensions.y;
    float y_hi = +t -> half_extensions.y;
    float z_lo = -t -> half_extensions.z;
    float z_hi = +t -> half_extensions.z;
    float vx_lo = local_void.x - void_half_extensions.x;
    float vx_hi = local_void.x + void_half_extensions.x;
    /* Slab 1: x in [x_lo, vx_lo] (full Y, full Z). */
    if (vx_lo > x_lo) {
        mig_part s = *t;
        s.type = mig_part_cube;
        s.half_extensions = (vector3) {0.5f * (vx_lo - x_lo), 0.5f * (y_hi - y_lo),
                                       0.5f * (z_hi - z_lo)};
        s.position = (vector3) {0.5f * (x_lo + vx_lo), 0.0f, 0.0f};
        slabs [n++] = s;
    }
    /* Slab 2: x in [vx_hi, x_hi] (full Y, full Z). */
    if (x_hi > vx_hi) {
        mig_part s = *t;
        s.type = mig_part_cube;
        s.half_extensions = (vector3) {0.5f * (x_hi - vx_hi), 0.5f * (y_hi - y_lo),
                                       0.5f * (z_hi - z_lo)};
        s.position = (vector3) {0.5f * (vx_hi + x_hi), 0.0f, 0.0f};
        slabs [n++] = s;
    }
    /* Middle X strip [vx_lo, vx_hi], Y slabs outside void.y. */
    float mx_lo = (vx_lo > x_lo) ? vx_lo : x_lo;
    float mx_hi = (vx_hi < x_hi) ? vx_hi : x_hi;
    if (mx_hi > mx_lo) {
        if (local_void.y - void_half_extensions.y > y_lo) {
            mig_part s = *t;
            s.type = mig_part_cube;
            s.half_extensions = (vector3) {0.5f * (mx_hi - mx_lo),
                                           0.5f * (local_void.y - void_half_extensions.y - y_lo),
                                           0.5f * (z_hi - z_lo)};
            s.position = (vector3) {0.5f * (mx_lo + mx_hi),
                                    0.5f * (y_lo + local_void.y - void_half_extensions.y),
                                    0.0f};
            slabs [n++] = s;
        }
        if (y_hi > local_void.y + void_half_extensions.y) {
            mig_part s = *t;
            s.type = mig_part_cube;
            s.half_extensions = (vector3) {0.5f * (mx_hi - mx_lo),
                                           0.5f * (y_hi - local_void.y - void_half_extensions.y),
                                           0.5f * (z_hi - z_lo)};
            s.position = (vector3) {0.5f * (mx_lo + mx_hi),
                                    0.5f * (local_void.y + void_half_extensions.y + y_hi),
                                    0.0f};
            slabs [n++] = s;
        }
        /* Middle Y strip, Z slabs outside void.z. */
        float my_lo = (local_void.y - void_half_extensions.y > y_lo) ?
            (local_void.y - void_half_extensions.y) : y_lo;
        float my_hi = (y_hi > local_void.y + void_half_extensions.y) ?
            (local_void.y + void_half_extensions.y) : y_hi;
        if (my_hi > my_lo) {
            if (local_void.z - void_half_extensions.z > z_lo) {
                mig_part s = *t;
                s.type = mig_part_cube;
                s.half_extensions = (vector3) {0.5f * (mx_hi - mx_lo),
                                               0.5f * (my_hi - my_lo),
                                               0.5f * (local_void.z - void_half_extensions.z - z_lo)};
                s.position = (vector3) {0.5f * (mx_lo + mx_hi),
                                        0.5f * (my_lo + my_hi),
                                        0.5f * (z_lo + local_void.z - void_half_extensions.z)};
                slabs [n++] = s;
            }
            if (z_hi > local_void.z + void_half_extensions.z) {
                mig_part s = *t;
                s.type = mig_part_cube;
                s.half_extensions = (vector3) {0.5f * (mx_hi - mx_lo),
                                               0.5f * (my_hi - my_lo),
                                               0.5f * (z_hi - local_void.z - void_half_extensions.z)};
                s.position = (vector3) {0.5f * (mx_lo + mx_hi),
                                        0.5f * (my_lo + my_hi),
                                        0.5f * (local_void.z + void_half_extensions.z + z_hi)};
                slabs [n++] = s;
            }
        }
    }
    /* Local centres -> assembly frame. Every slab keeps the target's
     * orientation, so its local axes still line up with the partition. */
    for (int k = 0; k < n; k++) {
        slabs [k].position = cad_from_part_local (t, slabs [k].position);
    }
    /* Explicit mass: spread the target's authored kilograms over the
     * remaining volume at the target's effective density. Copying the
     * whole mass onto every slab multiplied the weight by the slab count.
     * Density mode already behaves this way per unit volume. */
    if ((n > 0) && (t -> mass_mode == mig_mass_mode_explicit)) {
        const double target_volume = 8.0 * (double) t -> half_extensions.x *
                                           (double) t -> half_extensions.y *
                                           (double) t -> half_extensions.z;
        if (!(target_volume > 0.0)) { return cad_bad_dims; }
        for (int k = 0; k < n; k++) {
            const double slab_volume = 8.0 * (double) slabs [k].half_extensions.x *
                                             (double) slabs [k].half_extensions.y *
                                             (double) slabs [k].half_extensions.z;
            const double slab_mass = (double) t -> mass * (slab_volume / target_volume);
            if (!isfinite (slab_mass) || !(slab_mass > 0.0) ||
                !isfinite ((float) slab_mass)) {
                return cad_bad_mass;
            }
            slabs [k].mass = (float) slab_mass;
        }
    }
    /* Refuse on capacity BEFORE taking any snapshot: a refused subtract
     * must leave both the design and its undo history untouched. */
    if (design -> count + n - 1 > design -> max_parts) { return cad_full; }
    cad_undo_snapshot (design);
    cad_undo_push_internal (design);
    /* Replace the target part with the slabs. If n == 0 the void exactly
     * fills the target: remove it (count-1). */
    if (n == 0) {
        for (int i = target_index; i < (design -> count - 1); i++) {
            design -> parts [i] = design -> parts [i + 1];
            design -> group_id [i] = design -> group_id [i + 1];
            design -> part_color [i] = design -> part_color [i + 1];
            memset (design -> part_name [i], 0, sizeof (design -> part_name [i]));
            strcpy (design -> part_name [i], design -> part_name [i + 1]);
            design -> part_visible [i] = design -> part_visible [i + 1];
            design -> part_locked [i] = design -> part_locked [i + 1];
            design -> selection [i] = design -> selection [i + 1];
        }
        design -> count--;
        if (design -> count > 0 && target_index <= design -> count - 1) {
            design -> group_id [design -> count - 1] = -1;
            design -> part_color [design -> count - 1] = (vector3) {0.5f, 0.5f, 0.5f};
            design -> part_name [design -> count - 1][0] = '\0';
            cad_reset_slot_flags (design, design -> count - 1);
        }
        int deleted_group = design -> group_id [target_index];
        if (deleted_group >= 0) {
            int still_members = 0;
            for (int i = 0; i < design -> count; i++) {
                if (design -> group_id [i] == deleted_group) { still_members = 1; break; }
            }
            if (!still_members) { cad_group_free (design, deleted_group); }
        }
        if (design -> selected >= design -> count) {
            design -> selected = design -> count - 1;
        }
        return cad_ok;
    }
    /* Write slabs back starting at target_index, shifting subsequent
     * parts down to make room (slabs replace one part with n parts). */
    if (n > 1) {
        for (int i = design -> count - 1; i > target_index; i--) {
            design -> parts [i + n - 1] = design -> parts [i];
            design -> group_id [i + n - 1] = design -> group_id [i];
            design -> part_color [i + n - 1] = design -> part_color [i];
            memset (design -> part_name [i + n - 1], 0, sizeof (design -> part_name [0]));
            strcpy (design -> part_name [i + n - 1], design -> part_name [i]);
            design -> part_visible [i + n - 1] = design -> part_visible [i];
            design -> part_locked [i + n - 1] = design -> part_locked [i];
            design -> selection [i + n - 1] = design -> selection [i];
        }
    }
    for (int i = 0; i < n; i++) {
        design -> parts [target_index + i] = slabs [i];
        design -> group_id [target_index + i] = -1; /* slabs are ungrouped */
        design -> part_color [target_index + i] = (vector3) {0.5f, 0.5f, 0.5f};
        design -> part_name [target_index + i][0] = '\0';
        cad_reset_slot_flags (design, target_index + i);
    }
    design -> count += n - 1;
    design -> selected = target_index;
    return cad_ok;
}

int cad_subtract_sphere (cad_design *design, int target_index,
                         vector3 void_center, float void_radius) {
    /* Conservative, deterministic approximation: subtract the largest
     * axis-aligned cube inscribed in the authored sphere (half = r/sqrt3).
     * The removed volume is always INSIDE the sphere — never more than the
     * author asked for — and the existing 6-slab box partition does the
     * actual cut. The sphere's centre is honoured in the assembly frame
     * (the old ring code ignored it and always cut at the target centre). */
    if (!design) { return cad_null; }
    if (!isfinite (void_center.x) || !isfinite (void_center.y) ||
        !isfinite (void_center.z) || !isfinite (void_radius) ||
        (void_radius <= 0.0f)) {
        return cad_bad_dims;
    }
    if ((target_index < 0) || (target_index >= design -> count)) {
        return cad_bad_index;
    }
    const mig_part *t = &design -> parts [target_index];
    if (t -> type != mig_part_cube) { return cad_bad_type; }
    /* The sphere must lie wholly inside the target cube. Judge it in the
     * target's own frame so a moved/rotated target is honoured. */
    const vector3 local = cad_to_part_local (t, void_center);
    if (fabsf (local.x) + void_radius > t -> half_extensions.x ||
        fabsf (local.y) + void_radius > t -> half_extensions.y ||
        fabsf (local.z) + void_radius > t -> half_extensions.z) {
        return cad_bad_dims;
    }
    /* sqrt(3) literal keeps the authoring path libm-free. */
    static const float INV_SQRT3 = 0.5773502691896258f;
    const float h = void_radius * INV_SQRT3;
    /* cad_subtract_box validates containment and takes exactly one
     * snapshot, after every refusal path has been cleared. */
    return cad_subtract_box (design, target_index, void_center,
                             (vector3) {h, h, h});
}

/* ---- WP8: multi-level undo/redo ------------------------------------ */

/* Legacy single-step undo (WP7 7.0c contract): restore the most recent
 * snapshot. Returns cad_bad_arg if nothing to undo. Only one level. */
int cad_undo (cad_design *design) {
    if (!design) { return cad_null; }
    if (!design -> legacy_undo_available) { return cad_bad_arg; }
    cad_core_restore (design, &design -> legacy_undo_snap);
    design -> legacy_undo_available = 0;
    return cad_ok;
}

/* Push the current design onto the undo stack. Called automatically by
 * every mutating verb. Returns cad_ok on success. */
int cad_undo_push (cad_design *design) {
    if (!design) { return cad_null; }
    cad_undo_push_internal (design);
    return cad_ok;
}

/* Push a snapshot onto `stack` without clearing the opposite stack —
 * undo/redo themselves are not "new mutations". */
static void cad_stack_push (cad_design_state *stack, int *top,
                            const cad_design *design) {
    if (*top >= CAD_UNDO_DEPTH - 1) {
        memmove (stack, stack + 1,
                 (size_t) (CAD_UNDO_DEPTH - 1) * sizeof (cad_design_state));
        *top = CAD_UNDO_DEPTH - 1;
    } else {
        (*top)++;
    }
    stack [*top] = cad_core_snapshot (design);
}

/* Restore the most recent undo snapshot. Returns cad_ok on success,
 * cad_undo_empty if the undo stack is empty. The current design is
 * pushed onto the redo stack. */
int cad_undo_multi (cad_design *design) {
    if (!design) { return cad_null; }
    if (design -> undo_top < 0) { return cad_undo_empty; }
    cad_stack_push (design -> redo_stack, &design -> redo_top, design);
    cad_core_restore (design, &design -> undo_stack [design -> undo_top]);
    design -> undo_top--;
    return cad_ok;
}

int cad_redo_multi (cad_design *design) {
    if (!design) { return cad_null; }
    if (design -> redo_top < 0) { return cad_redo_empty; }
    cad_stack_push (design -> undo_stack, &design -> undo_top, design);
    cad_core_restore (design, &design -> redo_stack [design -> redo_top]);
    design -> redo_top--;
    return cad_ok;
}

/* ---- WP8: selection groups -----------------------------------------
 * See cad_editor.h for the full contract. The create verb separates the
 * group id from the error code (both used to be positive ints, so a
 * caller could mistake cad_bad_index=3 for group 3). */

int cad_group_create (cad_design *design, int *gid_out) {
    if (gid_out) { *gid_out = -1; }
    if (!design) { return cad_null; }
    if ((design -> selected < 0) || (design -> selected >= design -> count)) {
        return cad_bad_index;
    }
    int selected = design -> selected;
    /* Check BEFORE allocating: re-grouping an already grouped part used
     * to burn a pool slot on every call, exhausting 32 ids in 32 presses. */
    int old_gid = design -> group_id [selected];
    if (old_gid >= 0) {
        if (gid_out) { *gid_out = old_gid; }
        return cad_ok;
    }
    cad_design_state before = cad_core_snapshot (design);
    int gid = cad_group_alloc (design);
    if (gid < 0) { return cad_group_full; }
    /* Snapshot the PRE-allocation state: undo must release gid again. */
    cad_undo_push_state (design, &before);
    design -> group_id [selected] = gid;
    if (gid_out) { *gid_out = gid; }
    return cad_ok;
}

int cad_group (cad_design *design) {
    int gid = -1;
    int rc = cad_group_create (design, &gid);
    return (rc == cad_ok) ? gid : -rc;
}

/* Join an existing part to an existing group. This is the missing
 * authoring half of the group feature: without it the only way to build
 * a multi-member group was to poke design->group_id[] directly. */
int cad_group_join (cad_design *design, int index, int gid) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    if (gid <= 0 || gid >= CAD_GROUP_MAX || !design -> group_in_use [gid]) {
        return cad_bad_arg;
    }
    if (design -> group_id [index] == gid) { return cad_ok; }
    cad_undo_push_internal (design);
    design -> group_id [index] = gid;
    return cad_ok;
}

int cad_ungroup (cad_design *design) {
    if (!design) { return cad_null; }
    if ((design -> selected < 0) || (design -> selected >= design -> count)) {
        return cad_bad_index;
    }
    int selected = design -> selected;
    int gid = design -> group_id [selected];
    if (gid < 0) { return cad_ok; /* already ungrouped */ }
    cad_undo_push_internal (design);
    /* Clear group id from all members. */
    for (int i = 0; i < design -> count; i++) {
        if (design -> group_id [i] == gid) {
            design -> group_id [i] = -1;
        }
    }
    cad_group_free (design, gid);
    return cad_ok;
}

int cad_group_members (const cad_design *design, int index) {
    if (!design) { return 0; }
    if ((index < 0) || (index >= design -> count)) { return 0; }
    int gid = design -> group_id [index];
    if (gid < 0) { return 0; }
    int count = 0;
    for (int i = 0; i < design -> count; i++) {
        if (design -> group_id [i] == gid) { count++; }
    }
    return count;
}

/* ---- WP8: mirror ---------------------------------------------------
 * Mirror selected parts across a cardinal plane through the origin:
 * plane 0 = YZ (negate X), plane 1 = XZ (negate Y), plane 2 = XY
 * (negate Z). A mirror is a proper rigid transform only when BOTH the
 * position and the orientation are reflected: R' = M R M. In w-first
 * quaternion terms that keeps the component along the plane normal and
 * negates the other two vector components. Applies to the selected part
 * and all its group members. Returns cad_ok if at least one part was
 * mirrored, cad_bad_arg for invalid plane, cad_bad_index if nothing
 * selected. */

static vector4 cad_mirror_orientation (vector4 q, int plane) {
    vector4 m = {q.w, q.x, q.y, q.z};
    if (plane == 0) { m.y = -m.y; m.z = -m.z; } /* normal X */
    else if (plane == 1) { m.x = -m.x; m.z = -m.z; } /* normal Y */
    else { m.x = -m.x; m.y = -m.y; } /* normal Z */
    return vector4_normalisation (m);
}

int cad_mirror (cad_design *design, int plane) {
    if (!design) { return cad_null; }
    if (plane < 0 || plane > 2) { return cad_bad_arg; }
    cad_target_set targets;
    cad_targets (design, design -> selected, &targets);
    if (targets.count == 0) { return cad_bad_index; }
    int rc = cad_targets_locked (design, &targets);
    if (rc != cad_ok) { return rc; }
    cad_undo_push_internal (design);
    for (int k = 0; k < targets.count; k++) {
        mig_part *part = &design -> parts [targets.index [k]];
        part -> position = (vector3) {
            plane == 0 ? -part -> position.x : part -> position.x,
            plane == 1 ? -part -> position.y : part -> position.y,
            plane == 2 ? -part -> position.z : part -> position.z
        };
        part -> orientation = cad_mirror_orientation (part -> orientation, plane);
    }
    return cad_ok;
}

/* ---- WP8: alignment -------------------------------------------------
 * Align/distribute operate on the selected part and all its group
 * members along a cardinal axis (0=x,1=y,2=z), using REAL PART FACES:
 *   0 = min  (every member's min face goes to the group's global min)
 *   1 = center (every member's centre goes to the mean centre)
 *   2 = max  (every member's max face goes to the global max)
 * Distribute sorts the members along the axis and makes the gap between
 * adjacent faces equal, preserving the group's global min and max. The
 * face extent is the AABB half-width of the ORIENTED primitive, so a
 * rotated cube aligns by its visible faces, not by its local dims.
 * Both verbs take one undo snapshot, and only when they change something. */

static void cad_axis_extents (const mig_part *part, float half [3]) {
    vector3 local;
    switch (part -> type) {
        case mig_part_sphere:
        case mig_part_void_sphere:
            local = (vector3) {part -> radius, part -> radius, part -> radius};
            break;
        case mig_part_cube:
        case mig_part_void_cube:
            local = part -> half_extensions;
            break;
        case mig_part_cylinder:
        case mig_part_void_cylinder:
            local = (vector3) {part -> cylinder_half_length,
                               part -> radius, part -> radius};
            break;
        default:
            local = vector3_zero ();
            break;
    }
    const float l [3] = {local.x, local.y, local.z};
    math3 r = vector4_to_math3 (part -> orientation);
    for (int a = 0; a < 3; a++) {
        half [a] = fabsf (r.matrix [a][0]) * fabsf (l [0]) +
                   fabsf (r.matrix [a][1]) * fabsf (l [1]) +
                   fabsf (r.matrix [a][2]) * fabsf (l [2]);
    }
}

static float cad_axis_position (const mig_part *part, int axis) {
    if (axis == 0) { return part -> position.x; }
    if (axis == 1) { return part -> position.y; }
    return part -> position.z;
}

static void cad_set_axis_position (mig_part *part, int axis, float value) {
    if (axis == 0) { part -> position.x = value; }
    else if (axis == 1) { part -> position.y = value; }
    else { part -> position.z = value; }
}

static int cad_collect_members (const cad_design *design, int selected,
                                int *members, int *mcount) {
    /* Phase 1: multi-selection overrides the old active+group rule, but
     * align/distribute keep the same array-based body below. */
    cad_target_set targets;
    cad_targets (design, selected, &targets);
    for (int k = 0; k < targets.count; k++) {
        members [k] = targets.index [k];
    }
    *mcount = targets.count;
    return (selected >= 0 && selected < design -> count)
        ? design -> group_id [selected] : -1;
}

int cad_align (cad_design *design, int axis, int mode) {
    if (!design) { return cad_null; }
    if ((design -> selected < 0) || (design -> selected >= design -> count)) {
        return cad_bad_index;
    }
    if (axis < 0 || axis > 2 || mode < 0 || mode > 2) { return cad_bad_arg; }

    int members [CAD_MAX_PARTS], mcount = 0;
    cad_collect_members (design, design -> selected, members, &mcount);
    for (int k = 0; k < mcount; k++) {
        if (design -> part_locked [members [k]]) { return cad_locked; }
    }
    float half [CAD_MAX_PARTS][3];
    float pos [CAD_MAX_PARTS];
    float lo = 0.0f, hi = 0.0f, center_sum = 0.0f;
    for (int k = 0; k < mcount; k++) {
        cad_axis_extents (&design -> parts [members [k]], half [k]);
        pos [k] = cad_axis_position (&design -> parts [members [k]], axis);
        if (k == 0) { lo = pos [k] - half [k][axis]; hi = pos [k] + half [k][axis]; }
        if (pos [k] - half [k][axis] < lo) { lo = pos [k] - half [k][axis]; }
        if (pos [k] + half [k][axis] > hi) { hi = pos [k] + half [k][axis]; }
        center_sum += pos [k];
    }
    /* One member is already aligned by definition — no edit, no undo. */
    if (mcount < 2) { return cad_ok; }
    cad_undo_push_internal (design);
    const float mean_center = center_sum / (float) mcount;
    for (int k = 0; k < mcount; k++) {
        float target;
        if (mode == 0) { target = lo + half [k][axis]; }
        else if (mode == 1) { target = mean_center; }
        else { target = hi - half [k][axis]; }
        cad_set_axis_position (&design -> parts [members [k]], axis, target);
    }
    return cad_ok;
}

int cad_distribute (cad_design *design, int axis) {
    if (!design) { return cad_null; }
    if ((design -> selected < 0) || (design -> selected >= design -> count)) {
        return cad_bad_index;
    }
    if (axis < 0 || axis > 2) { return cad_bad_arg; }

    int members [CAD_MAX_PARTS], mcount = 0;
    cad_collect_members (design, design -> selected, members, &mcount);
    for (int k = 0; k < mcount; k++) {
        if (design -> part_locked [members [k]]) { return cad_locked; }
    }
    if (mcount < 2) { return cad_ok; } /* nothing to distribute */

    /* Sort by centre along the axis (simple insertion sort). */
    for (int i = 1; i < mcount; i++) {
        int key = members [i];
        float key_pos = cad_axis_position (&design -> parts [key], axis);
        int j = i - 1;
        while (j >= 0 &&
               cad_axis_position (&design -> parts [members [j]], axis) > key_pos) {
            members [j + 1] = members [j];
            j--;
        }
        members [j + 1] = key;
    }

    float half [CAD_MAX_PARTS][3];
    float lo = 0.0f, hi = 0.0f, total = 0.0f;
    for (int k = 0; k < mcount; k++) {
        cad_axis_extents (&design -> parts [members [k]], half [k]);
        float p = cad_axis_position (&design -> parts [members [k]], axis);
        if (k == 0) { lo = p - half [k][axis]; hi = p + half [k][axis]; }
        if (p - half [k][axis] < lo) { lo = p - half [k][axis]; }
        if (p + half [k][axis] > hi) { hi = p + half [k][axis]; }
        total += 2.0f * half [k][axis];
    }
    cad_undo_push_internal (design);
    /* Equal FACE gaps, not equal centre gaps: parts of different sizes
     * keep their authored extents and end up visibly evenly spaced. */
    float gap = ((hi - lo) - total) / (float) (mcount - 1);
    float cursor = lo;
    for (int k = 0; k < mcount; k++) {
        cad_set_axis_position (&design -> parts [members [k]], axis,
                               cursor + half [k][axis]);
        cursor += 2.0f * half [k][axis] + gap;
    }
    return cad_ok;
}

/* ---- WP8: copy/paste -----------------------------------------------
 * cad_copy copies the selected part (and its group members) into the
 * design's own clipboard. cad_paste appends a faithful copy — geometry,
 * orientation, colour, name and a FRESH group id — offset by `offset`.
 * The clipboard persists until overwritten by a new copy. */

int cad_copy (cad_design *design) {
    if (!design) { return cad_null; }
    cad_target_set targets;
    cad_targets (design, design -> selected, &targets);
    if (targets.count == 0) { return cad_bad_index; }
    for (int k = 0; k < targets.count; k++) {
        const int i = targets.index [k];
        cad_clip_entry *dst = &design -> clipboard [k];
        dst -> part = design -> parts [i];
        dst -> group_id = design -> group_id [i];
        dst -> color = design -> part_color [i];
        dst -> surface = design -> part_surface [i];
        memcpy (dst -> name, design -> part_name [i], sizeof (dst -> name));
        dst -> visible = design -> part_visible [i];
        dst -> locked = design -> part_locked [i];
    }
    design -> clipboard_count = targets.count;
    return cad_ok;
}

int cad_paste (cad_design *design, vector3 offset) {
    if (!design) { return cad_null; }
    int n = design -> clipboard_count;
    if (n <= 0) { return cad_clipboard_empty; }
    /* ALL refusals happen before the snapshot: a failed paste must not
     * add an undo entry. */
    if (design -> count + n > design -> max_parts) { return cad_full; }
    int group_map [CAD_GROUP_MAX];
    for (int i = 0; i < CAD_GROUP_MAX; i++) { group_map [i] = -1; }
    cad_design_state before = cad_core_snapshot (design);
    for (int i = 0; i < n; i++) {
        int old_gid = design -> clipboard [i].group_id;
        if (old_gid <= 0 || old_gid >= CAD_GROUP_MAX || group_map [old_gid] >= 0) {
            continue;
        }
        int new_gid = cad_group_alloc (design);
        if (new_gid < 0) {
            cad_core_restore (design, &before);
            return cad_group_full;
        }
        group_map [old_gid] = new_gid;
    }
    /* One snapshot for the whole operation, taken BEFORE the group-id
     * allocations so undo frees the remapped ids too. */
    cad_undo_push_state (design, &before);
    for (int i = 0; i < n; i++) {
        const cad_clip_entry *src = &design -> clipboard [i];
        mig_part p = src -> part;
        p.position = vector3_addition (p.position, offset);
        int e = cad_append_no_undo (design, &p);
        if (e != cad_ok) { return e; }
        int idx = design -> count - 1;
        design -> group_id [idx] = (src -> group_id > 0)
                                    ? group_map [src -> group_id] : -1;
        design -> part_color [idx] = src -> color;
        design -> part_surface [idx] = src -> surface;
        memcpy (design -> part_name [idx], src -> name,
                sizeof (design -> part_name [idx]));
        design -> part_visible [idx] = src -> visible ? 1u : 0u;
        design -> part_locked [idx] = src -> locked ? 1u : 0u;
    }
    return cad_ok;
}

/* ---- WP8: part properties ------------------------------------------
 * Color and name are authored state, persisted via the spec grammar's
 * `colour` (v1) and `name` (dated v2, 2026-11-28) part fields. Color is
 * group-aware (a group is styled together); a name identifies ONE part
 * and is deliberately not shared across the group. */

int cad_set_part_color (cad_design *design, int index, vector3 color) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    /* Refuse out-of-range colours here rather than writing a spec file
     * that the grammar would reject on the next load. */
    if (!isfinite (color.x) || !isfinite (color.y) || !isfinite (color.z) ||
        color.x < 0.0f || color.x > 1.0f ||
        color.y < 0.0f || color.y > 1.0f ||
        color.z < 0.0f || color.z > 1.0f) {
        return cad_bad_colour;
    }
    cad_target_set targets;
    cad_targets (design, index, &targets);
    int rc = cad_targets_locked (design, &targets);
    if (rc != cad_ok) { return rc; }
    cad_undo_push_internal (design);
    for (int k = 0; k < targets.count; k++) {
        design -> part_color [targets.index [k]] = color;
    }
    return cad_ok;
}

int cad_get_part_color (const cad_design *design, int index, vector3 *color) {
    if (!design || !color) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    *color = design -> part_color [index];
    return cad_ok;
}

int cad_set_part_name (cad_design *design, int index, const char *name) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    if (!name) { return cad_null; }
    /* An empty string is the documented way to clear an authored name:
     * the grammar then emits no `name` line for this part. */
    if (name [0] != '\0' && !cad_name_legal (name)) { return cad_bad_name; }
    if (design -> part_locked [index]) { return cad_locked; }
    cad_undo_push_internal (design); /* WP8: snapshot before mutation */
    memset (design -> part_name [index], 0, sizeof (design -> part_name [index]));
    if (name [0] != '\0') {
        strcpy (design -> part_name [index], name);
    }
    /* A name identifies one part; unlike colour it is NOT group-shared. */
    return cad_ok;
}

int cad_get_part_name (const cad_design *design, int index, char *buf, int cap) {
    if (!design || !buf) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    if (cap <= 0) { return cad_bad_arg; }
    size_t len = strlen (design -> part_name [index]);
    if ((size_t) cap <= len) { return cad_bad_arg; }
    strcpy (buf, design -> part_name [index]);
    return cad_ok;
}

/* ---- WP8: measurement ----------------------------------------------
 * Returns the distance between the centers of parts `a` and `b`.
 * Returns -1.0f on bad index. */

float cad_measure_distance (const cad_design *design, int a, int b) {
    if (!design) { return -1.0f; }
    if ((a < 0) || (a >= design -> count)) { return -1.0f; }
    if ((b < 0) || (b >= design -> count)) { return -1.0f; }
    vector3 da = design -> parts [a].position;
    vector3 db = design -> parts [b].position;
    vector3 diff = vector3_subtraction (da, db);
    return (float) sqrt (diff.x * diff.x + diff.y * diff.y + diff.z * diff.z);
}

/* ---- snap / select / persist --------------------------------------- */

int cad_snap_all (cad_design *design) {
    if (!design) { return cad_null; }
    if (design -> count <= 0 || design -> snap_step == 0.0f) { return cad_ok; }
    for (int i = 0; i < design -> count; i++) {
        if (design -> part_locked [i]) { return cad_locked; }
    }
    cad_undo_push_internal (design);
    for (int i = 0; i < design -> count; i++) {
        design -> parts [i].position =
            cad_snap_position (design -> parts [i].position, design -> snap_step);
    }
    return cad_ok;
}

int cad_set_snap (cad_design *design, float snap_step) {
    if (!design) { return cad_null; }
    if (!isfinite (snap_step) || (snap_step < 0.0f)) { return cad_bad_arg; }
    if (design -> snap_step == snap_step) { return cad_ok; } /* no-op */
    cad_undo_push_internal (design);
    design -> snap_step = snap_step;
    return cad_ok;
}

int cad_set_rot_snap (cad_design *design, float rot_snap_deg) {
    if (!design) { return cad_null; }
    if (!isfinite (rot_snap_deg) || (rot_snap_deg < 0.0f)) { return cad_bad_arg; }
    if (design -> rot_snap_deg == rot_snap_deg) { return cad_ok; } /* no-op */
    cad_undo_push_internal (design);
    design -> rot_snap_deg = rot_snap_deg;
    return cad_ok;
}

int cad_select (cad_design *design, int index) {
    if (!design) { return cad_null; }
    if ((index != -1) && ((index < 0) || (index >= design -> count))) {
        return cad_bad_index;
    }
    /* Selection is shell state, not authored state: it must NOT consume
     * an undo slot. Snapshots still carry `selected` so undoing a real
     * edit restores the selection that went with it. */
    design -> selected = index;
    return cad_ok;
}


/* ---- Phase 1: explicit multi-selection, flags and modes ------------- */

int cad_select_add (cad_design *design, int index) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    design -> selection [index] = 1;
    design -> selected = index; /* the newly added part becomes active */
    return cad_ok;
}

int cad_select_remove (cad_design *design, int index) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    design -> selection [index] = 0;
    return cad_ok;
}

int cad_select_toggle (cad_design *design, int index) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    if (design -> selection [index]) { design -> selection [index] = 0; }
    else { design -> selection [index] = 1; design -> selected = index; }
    return cad_ok;
}

int cad_select_clear (cad_design *design) {
    if (!design) { return cad_null; }
    for (int i = 0; i < CAD_MAX_PARTS; i++) { design -> selection [i] = 0; }
    design -> selected = -1;
    return cad_ok;
}

static bool cad_part_matches_filter (const cad_design *design, int i,
                                     cad_selection_filter filter) {
    const mig_part_type t = design -> parts [i].type;
    switch (filter) {
        case CAD_SEL_FILTER_ALL: return true;
        case CAD_SEL_FILTER_VISIBLE: return design -> part_visible [i] != 0;
        case CAD_SEL_FILTER_UNLOCKED: return design -> part_locked [i] == 0;
        case CAD_SEL_FILTER_GROUP: {
            if ((design -> selected < 0) ||
                (design -> selected >= design -> count)) { return false; }
            const int gid = design -> group_id [design -> selected];
            return gid >= 0 && design -> group_id [i] == gid;
        }
        case CAD_SEL_FILTER_MATERIAL: return t < mig_part_void_sphere;
        case CAD_SEL_FILTER_VOID: return t >= mig_part_void_sphere;
        case CAD_SEL_FILTER_SPHERE:
            return t == mig_part_sphere || t == mig_part_void_sphere;
        case CAD_SEL_FILTER_CUBE:
            return t == mig_part_cube || t == mig_part_void_cube;
        case CAD_SEL_FILTER_CYLINDER:
            return t == mig_part_cylinder || t == mig_part_void_cylinder;
        default: return false;
    }
}

int cad_select_filter (cad_design *design, cad_selection_filter filter) {
    if (!design) { return cad_null; }
    if (filter < 0 || filter >= CAD_SEL_FILTER_CYLINDER + 1) { return cad_bad_arg; }
    int first = -1;
    for (int i = 0; i < CAD_MAX_PARTS; i++) { design -> selection [i] = 0; }
    for (int i = 0; i < design -> count; i++) {
        if (cad_part_matches_filter (design, i, filter)) {
            design -> selection [i] = 1;
            if (first < 0) { first = i; }
        }
    }
    design -> selected = first;
    return cad_ok;
}

int cad_selection_count (const cad_design *design) {
    if (!design) { return 0; }
    int n = 0;
    for (int i = 0; i < design -> count; i++) {
        if (design -> selection [i]) { n++; }
    }
    return n;
}

int cad_selection_contains (const cad_design *design, int index) {
    if (!design || index < 0 || index >= design -> count) { return 0; }
    return design -> selection [index] ? 1 : 0;
}

int cad_selection_first (const cad_design *design) {
    if (!design) { return -1; }
    for (int i = 0; i < design -> count; i++) {
        if (design -> selection [i]) { return i; }
    }
    return -1;
}

int cad_set_visible (cad_design *design, int index, int visible) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    const unsigned char v = visible ? 1u : 0u;
    if (design -> part_visible [index] == v) { return cad_ok; }
    cad_undo_push_internal (design);
    design -> part_visible [index] = v;
    return cad_ok;
}

int cad_get_visible (const cad_design *design, int index, int *out) {
    if (!design || !out) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    *out = design -> part_visible [index] ? 1 : 0;
    return cad_ok;
}

int cad_set_locked (cad_design *design, int index, int locked) {
    if (!design) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    const unsigned char v = locked ? 1u : 0u;
    if (design -> part_locked [index] == v) { return cad_ok; }
    cad_undo_push_internal (design);
    design -> part_locked [index] = v;
    return cad_ok;
}

int cad_get_locked (const cad_design *design, int index, int *out) {
    if (!design || !out) { return cad_null; }
    if ((index < 0) || (index >= design -> count)) { return cad_bad_index; }
    *out = design -> part_locked [index] ? 1 : 0;
    return cad_ok;
}

int cad_set_ortho (cad_design *design, int ortho) {
    if (!design) { return cad_null; }
    const int v = ortho ? 1 : 0;
    if (design -> ortho_mode == v) { return cad_ok; }
    cad_undo_push_internal (design);
    design -> ortho_mode = v;
    return cad_ok;
}

int cad_get_ortho (const cad_design *design, int *out) {
    if (!design || !out) { return cad_null; }
    *out = design -> ortho_mode ? 1 : 0;
    return cad_ok;
}

int cad_set_view_preset (cad_design *design, int preset) {
    if (!design) { return cad_null; }
    if (preset < 0 || preset >= CAD_VIEW_COUNT) { return cad_bad_arg; }
    if (design -> view_preset == preset) { return cad_ok; }
    cad_undo_push_internal (design);
    design -> view_preset = preset;
    return cad_ok;
}

int cad_get_view_preset (const cad_design *design, int *out) {
    if (!design || !out) { return cad_null; }
    *out = design -> view_preset;
    return cad_ok;
}

/* ---- Phase 1: analysis --------------------------------------------- */

/* Effective volume of one primitive with the void sign already applied. */
static double cad_part_volume (const mig_part *part) {
    double v;
    switch (part -> type) {
        case mig_part_sphere:
        case mig_part_void_sphere:
            v = (4.0 / 3.0) * (double) MATH_PI * (double) part -> radius *
                (double) part -> radius * (double) part -> radius;
            break;
        case mig_part_cube:
        case mig_part_void_cube:
            v = 8.0 * (double) part -> half_extensions.x *
                (double) part -> half_extensions.y *
                (double) part -> half_extensions.z;
            break;
        case mig_part_cylinder:
        case mig_part_void_cylinder:
            v = 2.0 * (double) MATH_PI * (double) part -> radius *
                (double) part -> radius * (double) part -> cylinder_half_length;
            break;
        default: return 0.0;
    }
    return (part -> type >= mig_part_void_sphere) ? -v : v;
}

static float cad_vec_component (vector3 v, int axis) {
    if (axis == 0) { return v.x; }
    if (axis == 1) { return v.y; }
    return v.z;
}

static void cad_vec_set_component (vector3 *v, int axis, float value) {
    if (axis == 0) { v -> x = value; }
    else if (axis == 1) { v -> y = value; }
    else { v -> z = value; }
}

int cad_measure_bounds (const cad_design *design, vector3 *lo, vector3 *hi) {
    if (!design || !lo || !hi) { return cad_null; }
    if (design -> count <= 0) {
        *lo = vector3_zero ();
        *hi = vector3_zero ();
        return cad_ok;
    }
    vector3 lower = design -> parts [0].position;
    vector3 upper = lower;
    for (int i = 0; i < design -> count; i++) {
        float half [3];
        cad_axis_extents (&design -> parts [i], half);
        for (int a = 0; a < 3; a++) {
            const float p = cad_vec_component (design -> parts [i].position, a);
            const float l = p - half [a];
            const float h = p + half [a];
            if (i == 0 || l < cad_vec_component (lower, a)) {
                cad_vec_set_component (&lower, a, l);
            }
            if (i == 0 || h > cad_vec_component (upper, a)) {
                cad_vec_set_component (&upper, a, h);
            }
        }
    }
    *lo = lower;
    *hi = upper;
    return cad_ok;
}

int cad_measure_mass (const cad_design *design, double *out_mass) {
    if (!design || !out_mass) { return cad_null; }
    double sum = 0.0;
    for (int i = 0; i < design -> count; i++) {
        double m = 0.0;
        const int rc = mig_part_mass (&design -> parts [i], &m);
        if (rc != mig_compose_ok) { return cad_bad_mass; }
        sum += m;
    }
    *out_mass = sum;
    return cad_ok;
}

int cad_measure_volume (const cad_design *design, double *out_volume) {
    if (!design || !out_volume) { return cad_null; }
    double sum = 0.0;
    for (int i = 0; i < design -> count; i++) {
        sum += cad_part_volume (&design -> parts [i]);
    }
    *out_volume = sum;
    return cad_ok;
}

int cad_measure_gap (const cad_design *design, int a, int b, int axis,
                     float *out_gap) {
    if (!design || !out_gap) { return cad_null; }
    if ((a < 0) || (a >= design -> count) ||
        (b < 0) || (b >= design -> count)) { return cad_bad_index; }
    if (axis < 0 || axis > 2) { return cad_bad_arg; }
    float ha [3], hb [3];
    cad_axis_extents (&design -> parts [a], ha);
    cad_axis_extents (&design -> parts [b], hb);
    const float pa [3] = {design -> parts [a].position.x,
                          design -> parts [a].position.y,
                          design -> parts [a].position.z};
    const float pb [3] = {design -> parts [b].position.x,
                          design -> parts [b].position.y,
                          design -> parts [b].position.z};
    const float lo_a = pa [axis] - ha [axis], hi_a = pa [axis] + ha [axis];
    const float lo_b = pb [axis] - hb [axis], hi_b = pb [axis] + hb [axis];
    *out_gap = (lo_a > lo_b ? lo_a : lo_b) - (hi_a < hi_b ? hi_a : hi_b);
    return cad_ok;
}

/* ---- persistence: the frozen spec grammar is the file format ---- */

/* Design → mig_spec (name, `frame assembly`, per-part type/dims/pose/
 * mass; no material/colour — the engine stamps body defaults at build).
 * Refuses an empty design (the grammar rejects zero-part files) and a
 * name outside the grammar. WP7 7.0d: void-bearing designs CAN be
 * persisted — the v2 spec grammar expresses void records and the scene
 * v202 format carries the per-part is_void flag. Write-on-success. */
int cad_design_to_spec (const cad_design *design, mig_spec *out) {
    if ((!design) || (!out)) { return cad_null; }
    if (design -> count <= 0) { return cad_empty; }
    if (!cad_name_legal (design -> name)) { return cad_bad_name; }
    /* Write-on-success: build the whole spec in a local first — a late
     * part refusal in the loop must leave *out untouched, not hand the
     * caller a half-written spec. */
    mig_spec staged;
    memset (&staged, 0, sizeof (staged));
    strcpy (staged.name, design -> name);
    staged.has_frame = 1; /* the assembly frame is the design's frame */
    for (int i = 0; i < design -> count; i++) {
        const mig_part *p = &design -> parts [i];
        int e = cad_validate_part (p);
        if (e != cad_ok) { return e; }
        mig_spec_part *s = &staged.parts [i];
        s -> type = (int) p -> type;
        s -> radius = (double) p -> radius;
        s -> cylinder_half_length = (double) p -> cylinder_half_length;
        s -> half_extensions_x = (double) p -> half_extensions.x;
        s -> half_extensions_y = (double) p -> half_extensions.y;
        s -> half_extensions_z = (double) p -> half_extensions.z;
        s -> position_x = (double) p -> position.x;
        s -> position_y = (double) p -> position.y;
        s -> position_z = (double) p -> position.z;
        s -> orientation_w = (double) p -> orientation.w;
        s -> orientation_x = (double) p -> orientation.x;
        s -> orientation_y = (double) p -> orientation.y;
        s -> orientation_z = (double) p -> orientation.z;
        s -> mass_mode = (int) p -> mass_mode;
        s -> mass = (double) p -> mass;
        s -> has_mass = 1;
        s -> has_dims = 1;
        s -> has_pose = 1;
        /* The v1 `material` line is authored CAD state (the parallel
         * part_surface array); emit it only when authored so
         * default-material designs keep their canonical text unchanged. */
        const mig_part_surface *surf = &design -> part_surface [i];
        if (surf -> has_material) {
            s -> has_material = 1;
            s -> mu_s = (double) surf -> friction_static;
            s -> mu_k = (double) surf -> friction_kinetic;
            s -> restitution = (double) surf -> restitution;
        }
        /* WP8 part properties are spec truth, not editor-only truth.
         * `colour` is grammar v1; `name` is the dated 2026-11-28 v2
         * amendment. Emit only when authored, so v1 files stay v1. */
        s -> has_colour = 1;
        s -> colour_r = (double) design -> part_color [i].x;
        s -> colour_g = (double) design -> part_color [i].y;
        s -> colour_b = (double) design -> part_color [i].z;
        if (design -> part_name [i][0] != '\0') {
            s -> has_name = 1;
            memcpy (s -> name, design -> part_name [i],
                    sizeof (s -> name));
        }
    }
    staged.count = design -> count;
    *out = staged;
    return cad_ok;
}

/* Parsed spec → design: validates the part family/dims/quat/mass the
 * parser's grammar guarantees plus the max_parts cap (write-on-success
 * into `out`; `out` may alias nothing — the caller passes a fresh
 * design). Snap/selected state resets to init values (file has none). */
int cad_design_from_spec (const mig_spec *spec, int max_parts, cad_design *out) {
    if ((!spec) || (!out)) { return cad_null; }
    if (max_parts <= 0) { return cad_bad_arg; }
    if ((spec -> count <= 0) || (spec -> count > max_parts)) { return cad_full; }
    if (!cad_name_legal (spec -> name)) { return cad_bad_name; }
    cad_design staged;
    cad_design_init (&staged);
    staged.max_parts = max_parts;
    int e = cad_set_name (&staged, spec -> name);
    if (e != cad_ok) { return e; }
    for (int i = 0; i < spec -> count; i++) {
        const mig_spec_part *s = &spec -> parts [i];
        mig_part p;
        memset (&p, 0, sizeof (p));
        p.type = (mig_part_type) s -> type;
        p.radius = (float) s -> radius;
        p.cylinder_half_length = (float) s -> cylinder_half_length;
        p.half_extensions = (vector3) {(float) s -> half_extensions_x,
                                       (float) s -> half_extensions_y,
                                       (float) s -> half_extensions_z};
        p.position = (vector3) {(float) s -> position_x, (float) s -> position_y,
                                (float) s -> position_z};
        p.orientation = (vector4) {(float) s -> orientation_w, (float) s -> orientation_x,
                                   (float) s -> orientation_y, (float) s -> orientation_z};
        p.mass_mode = (mig_mass_mode) s -> mass_mode;
        p.mass = (float) s -> mass;
        e = cad_append_validated (&staged, &p);
        if (e != cad_ok) { return e; }
        if (s -> has_material) {
            staged.part_surface [i].has_material = 1;
            staged.part_surface [i].friction_static = (float) s -> mu_s;
            staged.part_surface [i].friction_kinetic = (float) s -> mu_k;
            staged.part_surface [i].restitution = (float) s -> restitution;
        }
        if (s -> has_colour) {
            staged.part_color [i] = (vector3) {(float) s -> colour_r,
                                                (float) s -> colour_g,
                                                (float) s -> colour_b};
        }
        if (s -> has_name) {
            memcpy (staged.part_name [i], s -> name,
                    sizeof (staged.part_name [i]));
        }
    }
    /* Whole-design success only now: hand the staged design over. */
    *out = staged;
    return cad_ok;
}

/* Save = to_spec + mig_spec_emit_normalized + write. The file is the
 * canonical normalized text (byte-identical with what `mig save` and
 * the 4.4 panel produce for the same spec). */
int cad_save (const cad_design *design, const char *path) {
    if ((!design) || (!path) || (path [0] == '\0')) { return cad_null; }
    if (design -> count <= 0) { return cad_empty; }
    mig_spec spec;
    int e = cad_design_to_spec (design, &spec);
    if (e != cad_ok) { return e; }
    /* Worst case: 64 parts x a bounded set of grammar lines. The emitter
     * now honours its size-probe contract: when the buffer is too small it
     * returns the required size and writes nothing, so this check can
     * never truncate a saved design into an unloadable file. */
    char text [MIG_SPEC_EMIT_CAP];
    size_t needed = mig_spec_emit_normalized (&spec, text, sizeof (text));
    if (needed >= sizeof (text)) { return cad_io; }
    FILE *f = fopen (path, "w");
    if (!f) { return cad_io; }
    size_t written = fwrite (text, 1, needed, f);
    int closed = fclose (f);
    if ((written != needed) || (closed != 0)) { return cad_io; }
    return cad_ok;
}

/* Load = mig_spec_parse_file + design_from_spec. Write-on-success at
 * the design level: a rejected file leaves `design` untouched and
 * returns cad_spec_reject with the raw mig_spec_err (when the caller
 * passes spec_err_out). */
int cad_load (cad_design *design, const char *path, int max_parts, int *spec_err_out) {
    if ((!design) || (!path) || (path [0] == '\0')) { return cad_null; }
    if (max_parts <= 0) { return cad_bad_arg; }
    if (spec_err_out) { *spec_err_out = mig_spec_ok; }
    mig_spec parsed;
    int rc = mig_spec_parse_file (path, max_parts, &parsed);
    if (rc != mig_spec_ok) {
        if (spec_err_out) { *spec_err_out = rc; }
        return cad_spec_reject; /* design untouched (write-on-success) */
    }
    cad_design staged;
    int e = cad_design_from_spec (&parsed, max_parts, &staged);
    if (e != cad_ok) { return e; }
    *design = staged;
    return cad_ok;
}

/* ---- the engine seam -------------------------------------------------- */

/* mig_make_bridge over the design — WP7 7.0b: the routing is
 * void-aware. A MATERIAL-ONLY design keeps the untouched
 * mig_make_bridge path (bitwise); a VOID-BEARING design routes through
 * mig_void_make_bridge (the tested signed compose, same rebase rule).
 * WP4 4.6e hookup semantics: the CAD window validates through this
 * call, then hands the RAW assembly-frame parts to
 * physics_world_add_composite — the engine composes and re-anchors
 * internally and spawns the body at the parts' COM, so the authored
 * placement survives (the CAD frame is the world frame; handing the
 * pre-rebased copy would subtract the COM twice and drop the body at
 * the origin). The rebased copy still serves callers that want
 * COM-relative geometry. `out_parts` must hold count slots and must
 * NOT alias design->parts. Empty design refuses with cad_empty.
 * Compose errors map to the same-named cad_err values verbatim, plus
 * the signed-compose cases: non-positive totals → cad_nonpositive,
 * not-positive-definite → cad_not_pd, explicit-on-void →
 * cad_bad_mass_mode. */
int cad_build (const cad_design *design, mig_part *out_parts, mig_bridge *out) {
    if ((!design) || (!out_parts) || (!out)) { return cad_null; }
    if (design -> count <= 0) { return cad_empty; }
    /* WP7 7.0b: the routing is void-aware. A material-only design keeps
     * the untouched mig_make_bridge path (bitwise — the pinned parity);
     * a void-bearing design routes through the tested signed module,
     * which partitions by type and composes through mig_void_compose
     * with the SAME rebase rule (mig_rebase_parts, one code path). */
    bool has_void = false;
    for (int i = 0; i < design -> count; i++) {
        if (design -> parts [i].type >= mig_part_void_sphere) { has_void = true; break; }
    }
    int rc;
    if (has_void) {
        rc = mig_void_make_bridge (design -> parts, design -> count, out_parts, out);
    } else {
        rc = mig_make_bridge (design -> parts, design -> count, out_parts, out);
    }
    switch (rc) {
        /* The two compose enums are the same numbered family: 0-6 carry
         * the same values under both name sets (the parity contract),
         * 7-10 are mig_void-only. Cases below use the mig_compose_* names
         * for the shared values and the mig_void_* names for the
         * void-only ones — one switch table, no duplicate case values. */
        case mig_compose_ok: return cad_ok;
        case mig_compose_null: return cad_null;
        case mig_compose_bad_type: return cad_bad_type;
        case mig_compose_bad_dims: return cad_bad_dims;
        case mig_compose_bad_quat: return cad_bad_quat;
        case mig_compose_bad_mass: return cad_bad_mass;
        case mig_compose_bad_mass_mode: return cad_bad_mass_mode;
        /* WP7 7.0b: the signed compose's own cases map to the new
         * same-named cad_err values. */
        case mig_void_bad_density: return cad_bad_mass;   /* non-positive density */
        case mig_void_no_material: return cad_empty;      /* a void alone is no body */
        case mig_void_nonpositive: return cad_nonpositive;/* the voids ate the body */
        case mig_void_not_pd: return cad_not_pd;          /* mis-placed void */
        default: return cad_bad_arg; /* unexpected compose code — refuse loudly */
    }
}

int cad_export_surfaces (const cad_design *design, mig_part_surface *out) {
    if ((!design) || (!out)) { return cad_null; }
    for (int i = 0; i < design -> count; i++) {
        out [i] = design -> part_surface [i];
        out [i].has_colour = 1;
        out [i].colour = design -> part_color [i];
    }
    return cad_ok;
}


/* ---- plan view preview --------------------------------------------- */

int cad_preview (const cad_design *design, char *buffer, int cap) {
    if ((!design) || (!buffer)) { return cad_null; }
    if (cap < CAD_PREVIEW_MIN_CAP) { return cad_bad_arg; }
    const int gw = 64, gh = 24; /* columns x rows */
    const float cells_per_metre = 4.0f; /* 1 cell = 0.25 m */
    const int origin_col = gw / 2, origin_row = gh / 2;
    static char grid [24][65];
    /* Clear EVERY cell including the last row: static storage means a
     * partial memset (all but the final 65 bytes) would let row 23 keep
     * stale glyphs from a previous call after the design mutates. The
     * NUL terminators are re-written below for the same reason. */
    memset (grid, ' ', sizeof (grid));
    for (int r = 0; r < gh; r++) { grid [r][gw] = '\0'; }
    /* Axis ticks through the origin cell (a design always has parts, so
     * the origin is on screen by construction of the fixed window). */
    for (int c = 0; c < gw; c++) { grid [origin_row][c] = (c == origin_col) ? '+' : '-'; }
    for (int r = 0; r < gh; r++) { grid [r][origin_col] = (r == origin_row) ? '+' : '|'; }
    int outside = 0;
    double mass_total = 0.0;
    for (int i = 0; i < design -> count; i++) {
        const mig_part *p = &design -> parts [i];
        double m = 0.0;
        if (mig_part_mass (p, &m) == mig_compose_ok) { mass_total += m; }
        const int col = origin_col + (int) roundf (p -> position.x * cells_per_metre);
        const int row = origin_row + (int) roundf (p -> position.z * cells_per_metre);
        if ((col < 0) || (col >= gw) || (row < 0) || (row >= gh)) {
            outside++;
            continue;
        }
        grid [row][col] = cad_plan_glyph (p -> type);
    }
    int offset = 0;
    offset += snprintf (buffer + offset, (size_t) (cap - offset),
                        "CAD %-63s parts %d/%d mass %.4g kg | %d outside view\n",
                        (design -> name [0]) ? design -> name : "(unnamed)",
                        design -> count, design -> max_parts, mass_total, outside);
    for (int r = 0; r < gh; r++) {
        offset += snprintf (buffer + offset, (size_t) (cap - offset), "%s\n", grid [r]);
    }
    offset += snprintf (buffer + offset, (size_t) (cap - offset),
                        "plan view: 1 cell = 0.25 m, +X right, +Z down "
                        "(top view, heights not shown)\n");
    return cad_ok;
}

/* ---- plan view glyphs ---------------------------------------------- */

static char cad_plan_glyph (mig_part_type type) {
    switch (type) {
        case mig_part_sphere: return 'o';
        case mig_part_cube: return '#';
        case mig_part_cylinder: return '|';
        /* WP7 7.0b adds the VOID glyphs 'O' (void sphere), '%' (void cube), '!'
         * (void cylinder) at the rounded cell of each part position (last
         * part wins a shared cell). */
        case mig_part_void_sphere: return 'O';
        case mig_part_void_cube: return '%';
        case mig_part_void_cylinder: return '!';
        default: return '?';
    }
}

/* ---- snap position helper ------------------------------------------
 * Snaps a position component to the nearest multiple of step. If step
 * <= 0, returns the value unchanged. */

static float cad_snap_component (float value, float step) {
    if (!(step > 0.0f)) { return value; }
    return roundf (value / step) * step;
}

static vector3 cad_snap_position (vector3 position, float step) {
    return (vector3) {cad_snap_component (position.x, step),
                      cad_snap_component (position.y, step),
                      cad_snap_component (position.z, step)};
}