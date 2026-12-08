/* MIG WP4 4.6: miniature CAD editor — the DESIGN MODEL, standalone.
 *
 * "Standalone" means this TU has no GTK/world/config dependencies and is
 * fully headless-testable. It is NOT unused: the CAD window owns one
 * cad_design (cad_window_design()) and the 7/8/9 menus drive it through
 * cad/cad_menu_logic.c, with ui_input/cad_menus.c as thin GDK glue. This
 * file stays the model truth; the window and menu never own a second
 * design, clipboard or undo stack.
 *
 * A cad_design is one composite BODY under construction in the ASSEMBLY
 * frame: an ordered list of primitive parts (mig_part — the exact WP0
 * record the engine's composite path consumes) whose poses may place
 * them anywhere, INCLUDING with deliberate gaps between parts — the
 * "spaces" the weld-flow composites cannot express. One design = one
 * object, matching the spec grammar: one file, one object.
 *
 * The module owns no mutable global state: undo/redo, clipboard and the
 * group-id pool all live inside the caller-owned design struct. No
 * malloc, no engine calls, no world writes, no config reads (defaults
 * live in this header, not in g_cfg — the model stays decoupled).
 *
 * Persistence IS the spec grammar (core/mig_spec.h, docs/MIG_SPEC.md):
 * save emits canonical normalized text, load re-parses it — a saved
 * design is a legal spec file and any legal spec file is loadable, so
 * CAD designs stay compatible with the terminal `mig` store, microvim,
 * and the 4.4 GTK panel. v1 governs sphere/cube/cylinder, per-type dims
 * subsets, assembly frame, mass XOR density and per-part colour; the
 * dated v2 amendment adds `name <token>`. Group ids are deliberately
 * editor-only and are not persisted.
 *
 * The build seam: cad_build() runs mig_make_bridge over the design
 * (compose truth + COM-rebased part copy) and hands the bridge to the
 * caller, which may pass it to physics_world_add_composite(). This TU
 * never includes physics_world.h: the editor model cannot mutate a
 * world BY DESIGN, which is what makes it gateable headless.
 *
 * Determinism: dims/positions are float (the mig_part boundary);
 * rotations compose quaternions via vector4_multiplication (mul/add
 * only); axis-angle→quaternion is vector4_from_axis_with_angle (libm
 * trig — the documented cold-path authoring helper); snap uses roundf
 * (exact). Nothing here feeds the per-tick solver, so the engine-
 * coordinate trig ban is untouched. The suite gate pins every contract
 * below, including the round-trip bitwise rule (float→spec double→
 * shortest-round-trip text→double→float is lossless).
 *
 * WP8 additions:
 *   - Multi-level undo/redo stack (CAD_UNDO_DEPTH snapshots).
 *   - Selection groups: each part carries a group_id; parts sharing a
 *     group id are operated on together by group-aware verbs (move,
 *     set_position, rotate_degrees, set_mass, set_dims_*, mirror,
 *     etc.). Groups are created by cad_group(), extended by
 *     cad_group_join() and destroyed by cad_ungroup(); ids are ephemeral.
 *   - Mirror: mirror parts across YZ/XZ/XY planes through the origin,
 *     reflecting BOTH assembly pose and orientation (R' = M R M).
 *   - Alignment: align selected parts along an axis by real oriented
 *     AABB faces (min/center/max), distribute with equal face gaps.
 *   - Copy/paste: clipboard holds a part list; paste appends copies.
 *   - Part properties: per-part color (vector3), per-part name tag.
 *   - Measurement: distance between two parts' centers.
 *
 * Phase 1 additions (editor-only state, no grammar change):
 *   - Explicit multi-selection mask with filters; it overrides the older
 *     active+group rule for every mutating verb.
 *   - Per-part visibility/lock flags plus axis-aligned and standard-view
 *     modes; all snapshot-tracked, never persisted.
 *   - Uniform scale, pivot-aware rotate, oriented bounds, signed mass and
 *     volume, and signed face-gap measurement.
 *
 * Phase 3 adds parameterized subtract tools and a deterministic analysis
 * report in `cad_menu_logic`, not here: they consume these same verbs and
 * introduce no new design state or persisted field.
 */

#ifndef cad_editor_h
#define cad_editor_h
#include "../core/math3d.h"
#include "../core/mig_mass.h"
#include "../core/mig_void.h"
#include "../core/mig_spec.h"

/* The design part ceiling. The spec parser caps at this same literal
 * (the engine's composite.max_parts default); cad_load passes the
 * caller's max_parts through, so a world configured for a smaller cap
 * can refuse oversized designs at load time, not at build time. */
#define CAD_MAX_PARTS MIG_SPEC_MAX_PARTS

/* Undo/redo depth. One snapshot per mutating verb. The stacks live IN
 * the design (below) — never in module statics: a load/staging design
 * must not wipe the undo history of the design the user is editing. */
#define CAD_UNDO_DEPTH 16
#define CAD_GROUP_MAX 32

/* Typed adds (sphere/cube/cylinder) author parts at water density;
 * cad_set_mass rewrites either mode. The model never reads g_cfg. */
#define CAD_DEFAULT_DENSITY 1000.0f

/* cad_preview buffer contract: refuses a cap below this (a full
 * 64x24 plan view plus header/list lines). */
#define CAD_PREVIEW_MIN_CAP 4096

typedef enum {
    cad_ok = 0,
    cad_null = 1,        /* NULL design / part / buffer */
    cad_full = 2,        /* design at max_parts */
    cad_bad_index = 3,   /* index outside [0, count) */
    cad_bad_type = 4,    /* part type outside the WP0 primitive family */
    cad_bad_dims = 5,    /* non-finite or non-positive dims for the type */
    cad_bad_pose = 6,    /* non-finite position component */
    cad_bad_quat = 7,    /* non-finite or non-unit (|n2-1| > 1e-4) orientation */
    cad_bad_mass = 8,    /* non-finite or <= 0 mass/density */
    cad_bad_name = 9,    /* design name outside the spec grammar's charset/length */
    cad_bad_arg = 10,    /* axis outside 0..2, n <= 0 array, non-finite degrees,
                          * snap cap too small, empty-name set, ... */
    cad_io = 11,         /* fopen/fwrite/close failed (save) */
    cad_empty = 12,      /* build/save with zero parts (compose would reject) */
    cad_spec_reject = 13,/* load: the parser rejected the file; the raw
                          * mig_spec_err lands in the caller's optional
                          * out-int and the design is untouched */
    /* WP7 7.0b appends (append-only, the enum precedent): */
    cad_bad_mass_mode = 14, /* explicit mass on a VOID record (density only) */
    cad_nonpositive = 15,   /* compose totals non-positive after subtraction
                             * (the void ate all the material) */
    cad_not_pd = 16,        /* compose inertia not positive-definite
                             * (mis-placed / oversized void) */
    cad_void_grammar = 17, /* reserved: voids persist via the dated v2
                             * spec amendment, never refused here */
    /* WP8 appends (append-only): */
    cad_undo_empty = 18,    /* undo stack empty — nothing to undo */
    cad_redo_empty = 19,    /* redo stack empty — nothing to redo */
    cad_clipboard_empty = 20, /* clipboard empty — nothing to paste */
    cad_group_empty = 21,   /* selected part's group has no members */
    cad_group_full = 22,    /* too many distinct groups (cap 32) */
    cad_bad_colour = 23,    /* RGB outside [0,1] — the spec grammar range */
    cad_locked = 24,        /* edit refused: part (or group member) locked */
} cad_err;

/* Selection filters used by cad_select_filter. They describe the CURRENT
 * design, never a hidden second model; applying a filter replaces the
 * selection mask but does NOT consume an undo slot. */
typedef enum {
    CAD_SEL_FILTER_ALL = 0,      /* every part */
    CAD_SEL_FILTER_VISIBLE,      /* visible parts only */
    CAD_SEL_FILTER_UNLOCKED,     /* unlocked parts only */
    CAD_SEL_FILTER_GROUP,        /* the active part's group members */
    CAD_SEL_FILTER_MATERIAL,     /* non-void parts */
    CAD_SEL_FILTER_VOID,         /* void parts */
    CAD_SEL_FILTER_SPHERE,       /* sphere + void_sphere */
    CAD_SEL_FILTER_CUBE,         /* cube + void_cube */
    CAD_SEL_FILTER_CYLINDER      /* cylinder + void_cylinder */
} cad_selection_filter;

/* Standard view presets are editor-only state (never persisted). They
 * travel with the design so a window reopening a design can restore the
 * last view without smuggling a second model into the UI layer. */
typedef enum {
    CAD_VIEW_ISO = 0,
    CAD_VIEW_FRONT,
    CAD_VIEW_BACK,
    CAD_VIEW_LEFT,
    CAD_VIEW_RIGHT,
    CAD_VIEW_TOP,
    CAD_VIEW_BOTTOM,
    CAD_VIEW_COUNT
} cad_view_preset;

/* The authored state of a design. Parts keep ASSEMBLY-frame poses — the
 * frame the spec file stores and the compose math consumes; the COM
 * re-anchor is the build seam's job (mig_make_bridge inside cad_build),
 * never the editor's. `selected` is shell state (index or -1) carried
 * with the design so a screen can round-trip it through save/load-free
 * paths. One macro defines the layout twice: once for the snapshot
 * type, once as the leading fields of cad_design. The static assert
 * below pins the prefix contract that the snapshot memcpy relies on. */
/* One macro defines the layout twice (snapshot prefix and design). The
 * editor-only fields below (selection, visible/locked, ortho/view mode)
 * are never persisted, but DO ride in snapshots so undo restores what
 * the editor showed at the time of the edit. */
#define CAD_DESIGN_STATE_FIELDS \
    mig_part parts [CAD_MAX_PARTS]; \
    int count; \
    int max_parts; \
    char name [MIG_SPEC_NAME_LEN]; \
    int selected; \
    float snap_step; \
    float rot_snap_deg; \
    int group_id [CAD_MAX_PARTS]; \
    vector3 part_color [CAD_MAX_PARTS]; \
    mig_part_surface part_surface [CAD_MAX_PARTS]; \
    char part_name [CAD_MAX_PARTS][MIG_SPEC_NAME_LEN]; \
    unsigned char selection [CAD_MAX_PARTS]; \
    unsigned char part_visible [CAD_MAX_PARTS]; \
    unsigned char part_locked [CAD_MAX_PARTS]; \
    int ortho_mode; \
    int view_preset; \
    int group_next_id; \
    unsigned char group_in_use [CAD_GROUP_MAX]

typedef struct {
    CAD_DESIGN_STATE_FIELDS;
} cad_design_state;

/* Clipboard entry. It carries the FULL part identity, not just geometry:
 * group membership, colour and name are part of the copied object and
 * must survive paste (with group ids remapped to fresh local ids). */
typedef struct {
    mig_part part;
    int group_id;
    vector3 color;
    mig_part_surface surface;
    char name [MIG_SPEC_NAME_LEN];
    unsigned char visible;
    unsigned char locked;
} cad_clip_entry;

typedef struct {
    CAD_DESIGN_STATE_FIELDS;

    /* Per-design transient state — all initialized/reset by
     * cad_design_init, all restored by the same snapshot mechanism. */
    cad_design_state undo_stack [CAD_UNDO_DEPTH];
    int undo_top;               /* -1 = empty */
    cad_design_state redo_stack [CAD_UNDO_DEPTH];
    int redo_top;
    cad_design_state legacy_undo_snap; /* WP7 one-shot subtract undo */
    int legacy_undo_available;
    cad_clip_entry clipboard [CAD_MAX_PARTS];
    int clipboard_count;
} cad_design;

_Static_assert (sizeof (cad_design_state) == offsetof (cad_design, undo_stack),
                "cad_design_state must be the exact leading prefix of cad_design");

/* ---- lifecycle ---- */

/* Zeroes everything: count 0, max_parts CAD_MAX_PARTS, name "",
 * selected -1, both snaps 0 (free). All group_ids -1, all colors
 * default gray, all part names empty. No calloc needed — plain struct. */
void cad_design_init (cad_design *design);

/* Design name: the spec grammar's charset ([A-Za-z0-9_-], 1..63 bytes)
 * because the name becomes the `mig <name>` line. Write-on-success. */
int cad_set_name (cad_design *design, const char *name);

/* ---- part CRUD (indices are positions 0..count-1 and SHIFT on
 * delete — the spec grammar's strictly-ordered part indices) ---- */

/* Typed adds: identity orientation, CAD_DEFAULT_DENSITY, caller pose.
 * All go through cad_add_part's full validation (write-on-success). */
int cad_add_sphere (cad_design *design, float radius, vector3 position);
int cad_add_cube (cad_design *design, vector3 half_extensions, vector3 position);
int cad_add_cylinder (cad_design *design, float radius, float half_length,
                      vector3 position);
/* WP7 7.0b typed VOID adds (the subtractive family, same authoring
 * rules as the material adds): identity orientation, the mass field
 * authored at CAD_DEFAULT_DENSITY in DENSITY mode (a void has no
 * explicit-kilogram meaning), caller pose. Validation is the twin's
 * dims rules; the record is stored VOID-typed and the engine's signed
 * compose path subtracts it. Write-on-success. */
int cad_add_void_sphere (cad_design *design, float radius, vector3 position);
int cad_add_void_cube (cad_design *design, vector3 half_extensions,
                       vector3 position);
int cad_add_void_cylinder (cad_design *design, float radius, float half_length,
                           vector3 position);
/* Generic add with the caller-built part: validates type/dims/pose/quat/
 * mass exactly as mig_compose will (the same named errors), refuses a
 * full design, appends at the END (never reorders existing parts). */
int cad_add_part (cad_design *design, const mig_part *part);

/* Remove + shift down (count-1). selected adjusts to stay on the same
 * part (or drops to -1 past the end). If the removed part belongs to a
 * group, the group id is cleared for all remaining members (group
 * becomes empty if only member was removed). */
int cad_delete (cad_design *design, int index);

/* Copy part `index` to the END with `offset` (snapped) added to its
 * position — the primary "spaces" verb: dup a sphere and push the copy
 * 0.8 m away and you have a dumbbell. */
int cad_duplicate (cad_design *design, int index, vector3 offset);

/* Linear pattern: n-1 copies of part `index` appended at cumulative
 * steps (original + step*k for k = 1..n-1, each snapped). n = TOTAL
 * pattern count including the original; n == 1 is a legal no-op. */
int cad_array (cad_design *design, int index, int n, vector3 step);

/* ---- transforms (positions snap to snap_step multiples when
 * snap_step > 0 — snapping is a mode, not a verb) ---- */

int cad_move (cad_design *design, int index, vector3 delta);
int cad_set_position (cad_design *design, int index, vector3 position);

/* Rotate part `index` about an ASSEMBLY-frame axis (0=x, 1=y, 2=z) by
 * `degrees` (right-hand rule). Composes q_axis * q_part so the axis
 * stays world-anchored no matter the part's current orientation.
 * rot_snap_deg > 0 rounds the request to its multiples FIRST. */
int cad_rotate_degrees (cad_design *design, int index, int axis, float degrees);

/* Rewrite either mass mode on a part. WP7 7.0b: a VOID record refuses
 * the explicit mode (cad_bad_mass_mode — a void has no kilogram
 * meaning); its density stays rewritable. */
int cad_set_mass (cad_design *design, int index, mig_mass_mode mode, float value);

/* ---- dims resize (the window's scale verb) ----
 * Resize ONE part through the verb matching its type; a mismatch refuses
 * cad_bad_type (a sphere is not resized by the cube verb). WP7 7.0b: a
 * VOID record is resized through the verb matching its GEOMETRY TWIN
 * (void_sphere resizes via the sphere verb, etc.) — the same dim fields
 * carry the void's geometry. Dims must be finite and strictly positive
 * (the mig_compose rule). Write-on-success: a refused resize leaves the
 * part untouched. */
int cad_set_dims_sphere (cad_design *design, int index, float radius);
int cad_set_dims_cube (cad_design *design, int index, vector3 half_extensions);
int cad_set_dims_cylinder (cad_design *design, int index, float radius,
                           float half_length);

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
                      vector3 void_center, vector3 void_half_extensions);
int cad_subtract_sphere (cad_design *design, int target_index,
                         vector3 void_center, float void_radius);
/* Restore the design to the snapshot taken before the most recent
 * successful subtract. Returns cad_ok if an undo snapshot exists,
 * cad_bad_arg if nothing to undo. Only one level of undo is kept. */
int cad_undo (cad_design *design);

/* ---- WP8: multi-level undo/redo ------------------------------------
 * cad_undo_push saves the current design onto the undo stack (called
 * automatically by every mutating verb). cad_undo_multi restores the
 * most recent snapshot and pushes the current one onto the redo stack.
 * cad_redo_multi restores the most recent redo snapshot and pushes the
 * current one onto the undo stack. Both are write-on-success: the
 * design is untouched on refusal. The undo stack depth is
 * CAD_UNDO_DEPTH; pushing past the depth discards the oldest entry. */
int cad_undo_push (cad_design *design);
int cad_undo_multi (cad_design *design);
int cad_redo_multi (cad_design *design);

/* ---- WP8: selection groups -----------------------------------------
 * Group operations let the shell act on multiple parts at once.
 * cad_group_create assigns the selected part (via design->selected —
 * only one selection at a time in the model; membership is per-part) to
 * a (possibly recycled) group id and returns cad_ok with the id in
 * `gid_out`; errors are cad_err codes, never a fake id. cad_group is the
 * older convenience wrapper: it returns the gid on success and a
 * NEGATED cad_err on failure, so gid > 0 really means a live group.
 * cad_group_join adds an arbitrary part to an existing group — the
 * authoring path for multi-member groups. cad_ungroup clears the group
 * id from all members. cad_group_members returns the count of parts
 * sharing part `index`'s group. Group id 0 is reserved (ungrouped = -1);
 * ids are recycled per design and are never persisted. */
int cad_group_create (cad_design *design, int *gid_out);
int cad_group (cad_design *design);
int cad_group_join (cad_design *design, int index, int gid);
int cad_ungroup (cad_design *design);
int cad_group_members (const cad_design *design, int index);

/* ---- WP8: mirror ---------------------------------------------------
 * Mirror selected parts across a cardinal plane through the origin:
 * plane 0 = YZ (negate X), plane 1 = XZ (negate Y), plane 2 = XY
 * (negate Z). Both the assembly pose and the orientation are mirrored
 * (R' = M R M), so a rotated part keeps its handedness. Applies to the
 * selected part and all its group members. Returns cad_ok if at least
 * one part was mirrored, cad_bad_arg for invalid plane, cad_bad_index
 * if nothing selected. */
int cad_mirror (cad_design *design, int plane);

/* ---- WP8: alignment ------------------------------------------------
 * Align selected parts along axis (0=x,1=y,2=z) to mode:
 *   0 = min (all parts' min face aligns to the global min)
 *   1 = center (all parts' center aligns to the mean center)
 *   2 = max (all parts' max face aligns to the global max)
 * Face extents are the oriented primitive's AABB half-widths, so rotated
 * parts align by visible faces. Distribute sorts the members and makes
 * the gap between adjacent FACES equal while preserving the group's
 * outer min/max. Both operate on the selected part and its group
 * members, take one undo step, and are no-ops for a single member. */
int cad_align (cad_design *design, int axis, int mode);
int cad_distribute (cad_design *design, int axis);

/* ---- WP8: copy/paste -----------------------------------------------
 * cad_copy copies the selected part (and its group members) into THIS
 * DESIGN'S clipboard (no module global). cad_paste appends clipboard
 * contents to the design, offset by `offset` (snapped), remapping group
 * ids. The clipboard persists across calls until overwritten by a new
 * copy; unlike the authored design it is NOT undone by cad_undo_multi. */
int cad_copy (cad_design *design);
int cad_paste (cad_design *design, vector3 offset);

/* ---- WP8: part properties ------------------------------------------
 * Per-part color: authored CAD state, persisted through the grammar's v1
 * `colour r g b` part field (see docs/MIG_SPEC.md §7). Default gray.
 * Per-part name tag (empty string clears it): persisted through the dated
 * 2026-11-28 v2 `name <token>` part field (MIG_SPEC.md §9). Group ids are
 * NOT persisted — they are ephemeral editor selection state. */
int cad_set_part_color (cad_design *design, int index, vector3 color);
int cad_get_part_color (const cad_design *design, int index, vector3 *color);
int cad_set_part_name (cad_design *design, int index, const char *name);
int cad_get_part_name (const cad_design *design, int index, char *buf, int cap);

/* ---- WP8: measurement ----------------------------------------------
 * Returns the distance between the centers of parts `a` and `b`.
 * Returns -1.0f on bad index. */
float cad_measure_distance (const cad_design *design, int a, int b);

/* Snap every part position to snap_step multiples (axis-wise). A
 * no-op while snap_step is 0; refuses cad_bad_arg for step <= 0
 * through cad_set_snap (below). */
int cad_snap_all (cad_design *design);

/* Mode setters (write-on-success; snap values must be finite and > 0,
 * 0 disables). */
int cad_set_snap (cad_design *design, float snap_step);
int cad_set_rot_snap (cad_design *design, float rot_snap_deg);

/* Shell state: index in [0, count) or -1 to deselect. */
int cad_select (cad_design *design, int index);

/* ---- Phase 1: explicit multi-selection ------------------------------
 * `selected` is the single ACTIVE part (the menu cursor). The separate
 * `selection[]` mask is the explicit multi-selection. A mutating verb's
 * EFFECTIVE target set is: the mask when it is non-empty, otherwise the
 * active part plus its group members. That keeps every WP8 group gate
 * valid while adding real multi-select: select several parts, then move,
 * rotate, scale, colour, align or delete them in ONE edit/undo step.
 * Selection changes are shell state and never consume an undo slot; the
 * mask still rides in snapshots so undoing an edit restores what was
 * selected when the edit happened. */
int cad_select_add (cad_design *design, int index);
int cad_select_remove (cad_design *design, int index);
int cad_select_toggle (cad_design *design, int index);
int cad_select_clear (cad_design *design);
int cad_select_filter (cad_design *design, cad_selection_filter filter);
int cad_selection_count (const cad_design *design);
int cad_selection_contains (const cad_design *design, int index);
int cad_selection_first (const cad_design *design); /* -1 when empty */

/* ---- Phase 1: editor-only part flags --------------------------------
 * Visibility and lock are NOT spec fields: they are per-part editor
 * state, carried in snapshots, and reset to visible/unlocked on load.
 * Locks refuse every verb that would edit the part (geometry, mass,
 * dims, pose, colour, name, deletion); toggling the flag itself and
 * grouping/reordering remain available so a locked part can be freed. */
int cad_set_visible (cad_design *design, int index, int visible);
int cad_get_visible (const cad_design *design, int index, int *out);
int cad_set_locked (cad_design *design, int index, int locked);
int cad_get_locked (const cad_design *design, int index, int *out);

/* ---- Phase 1: placement / view modes --------------------------------
 * `ortho_mode` (axis-aligned placement/transform) and `view_preset`
 * (standard view) are editor modes, never persisted. Both are undoable
 * mode changes, like snap/rot-snap, so an undo restores the mode in
 * force when the edit happened. */
int cad_set_ortho (cad_design *design, int ortho);
int cad_get_ortho (const cad_design *design, int *out);
int cad_set_view_preset (cad_design *design, int preset);
int cad_get_view_preset (const cad_design *design, int *out);

/* ---- Phase 1: richer transforms -------------------------------------
 * Uniform scale about each part's own centre keeps every part in its
 * primitive family (sphere radius, cube half-extensions, cylinder
 * radius AND half-length all multiply by `factor`). Rotate-about is the
 * pivot-aware twin of cad_rotate_degrees: positions rotate around an
 * ASSEMBLY-frame pivot while orientations compose q_axis * q_part.
 * Both are effective-target-set verbs and refuse a locked target. */
int cad_scale (cad_design *design, int index, float factor);
int cad_rotate_about (cad_design *design, int index, int axis,
                      float degrees, vector3 pivot);

/* ---- Phase 1: analysis verbs ----------------------------------------
 * Bounds are the union of the target parts' ORIENTED primitive AABBs
 * (exact half-widths from the rotation matrix, not the local dims).
 * Mass uses mig_part_mass per part, so voids contribute their signed
 * NEGATIVE mass; volume is the signed sum of the exact primitive
 * volumes. Empty designs report zero. Gap is the signed face-to-face
 * separation along an axis (negative means the AABBs overlap). */
int cad_measure_bounds (const cad_design *design, vector3 *lo, vector3 *hi);
int cad_measure_mass (const cad_design *design, double *out_mass);
int cad_measure_volume (const cad_design *design, double *out_volume);
int cad_measure_gap (const cad_design *design, int a, int b, int axis,
                     float *out_gap);

/* ---- persistence: the frozen spec grammar is the file format ---- */

/* Design → mig_spec (name, `frame assembly`, per-part type/dims/pose/
 * mass|density, optional v1 material/colour, v2 name — all authored CAD
 * properties; material lives in mig_part, colour in part_color).
 * Refuses an empty design (the grammar rejects zero-part files) and a
 * name outside the grammar. WP7 7.0d: void-bearing designs CAN be
 * persisted — the v2 spec grammar expresses void records and the scene
 * v202 format carries the per-part is_void flag. Write-on-success. */
int cad_design_to_spec (const cad_design *design, mig_spec *out);

/* Parsed spec → design: validates the part family/dims/quat/mass the
 * parser's grammar guarantees plus the max_parts cap (write-on-success
 * into `out`; `out` may alias nothing — the caller passes a fresh
 * design). Snap/selected state resets to init values (file has none). */
int cad_design_from_spec (const mig_spec *spec, int max_parts, cad_design *out);

/* Save = to_spec + mig_spec_emit_normalized + write. The file is the
 * canonical normalized text (byte-identical with what `mig save` and
 * the 4.4 panel produce for the same spec). */
int cad_save (const cad_design *design, const char *path);

/* Load = mig_spec_parse_file + design_from_spec. Write-on-success at
 * the design level: a rejected file leaves `design` untouched and
 * returns cad_spec_reject with the raw mig_spec_err (when the caller
 * passes spec_err_out). */
int cad_load (cad_design *design, const char *path, int max_parts, int *spec_err_out);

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
int cad_build (const cad_design *design, mig_part *out_parts, mig_bridge *out);

/* Copy the design's authored surfaces into engine-facing records:
 * material from part_surface, colour from the parallel part_color array
 * (stamped as authored). Spawn paths pass this array to
 * physics_world_add_composite_surfaced so per-part colour and authored
 * material reach the engine pool. `out` must hold design->count slots. */
int cad_export_surfaces (const cad_design *design, mig_part_surface *out);

/* ---- the ASCII workbench ---- */

/* Top-down plan view (looking down -Y: +X right, +Z down), fixed scale
 * 1 cell = 0.25 m, 64 columns x 24 rows, origin cell (32, 12); part
 * glyphs 'o' (sphere), '#' (cube), '|' (cylinder, axle local X) — WP7
 * 7.0b adds the VOID glyphs 'O' (void sphere), '%' (void cube), '!'
 * (void cylinder) at the rounded cell of each part position (last
 * part wins a shared cell).
 * A header line carries name, part count, total mass (mig_part_mass
 * sum — a void's NEGATIVE mass nets the header naturally, format
 * unchanged) and the count of parts outside the window; fully
 * deterministic — two calls on an unchanged design are byte-identical.
 * Requires cap >= CAD_PREVIEW_MIN_CAP (refuses cad_bad_arg otherwise). */
int cad_preview (const cad_design *design, char *buffer, int cap);

#endif /* cad_editor_h */