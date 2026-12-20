/* MPE_FTC_055: Real physics world — pure simulation state. No camera/input/UI. */
#ifndef physics_world_h
#define physics_world_h
#include "rigidbody.h"
#include "mig_mass.h" /* WP1 1.4: mig_part/mig_totals for add_composite (allowed direction: engine includes the pure module) */
#include "mig_void.h" /* WP7 7.0b: mig_void_compose/mig_void_make_bridge — the void-aware compose seam */
#include "mig_hull.h" /* WP2.6 2.6.5: mig_hull_point records for the per-world hull vertex pool */
#include "../config/mpe_constants.h" /* MFS_131 */
#include "../config/mpe_config.h"
#include "mpe_module.h"
#include "../physics/spring_joint_types.h"
#include "../physics/constraint.h"
#include "../physics/broadphase.h"
#include "../physics/collision_mechanics.h"
#include <stdint.h>
/* MFS_131A: warm-start contact cache entry. Moved here from
 * collision_mechanics.c so physics_world can own a per-world cache
 * (Milestone 3, item 101). */
typedef struct {
    uint32_t object_id_a;
    uint32_t object_id_b;
    vector3 local_position_a;
    vector3 local_position_b;
    float accumulated_normal_impulse;
    float accumulated_tangent_impulse;
    float accumulated_compression_impulse;
    /* NOTE: the second Coulomb-disc tangent is deliberately NOT cached (see
     * prepare): t2 = n×t1 is frame-derived each tick and re-converges in
     * the relaxation sweeps. */
    /* Tangent frame memory: lets a resting contact keep its stick direction
     * across ticks (true Coulomb stick needs direction persistence). */
    vector3 tangent_dir;
    uint32_t property_stamp_a;
    uint32_t property_stamp_b;
    /* Warm-start hash chain link (index into the same cache array, -1 end).
     * Chains are rebuilt every save in array order; lookups walk them
     * instead of linear-scanning the whole cache per contact (was O(n^2)
     * per tick in contact-heavy scenes). */
    int32_t hash_next;
    /* MIG WP2 2.4/2.5: part-scoped warm-start identity. Append-only tail
     * (MPE_MODULE_ABI 1 -> 2). Non-composite contacts carry 0/0. */
    uint8_t part_a;
    uint8_t part_b;
} cached_contact;
/* MIG WP2 2.1 (charter §4.1): one part in a composite body's per-world
 * contiguous pool slice. Poses are body-local about the body COM (the
 * rebase is 2.2's job); materials are copied per part so the 2.4 ghost
 * views never re-read the parent body's body-level materials. part_index
 * is the PER-BODY monotonic index contact-cache keys embed from 2.5; the
 * global pool slot is body.part_base + part_index. active=0 marks a
 * deleted part whose slot is never reused until physics_world_clear
 * compacts the pool. */
typedef struct {
    object_type type; /* primitive only in v16S: sphere/cube/cylinder */
    vector3 local_position; /* part COM relative to the body COM, body-local */
    vector4 local_orientation; /* part orientation relative to the body frame */
    vector3 half_extensions; /* cube half sizes */
    float radius; /* sphere radius / cylinder radius */
    float cylinder_half_length; /* cylinder half length (axle local X) */
    float mass; /* part mass (kg) */
    float friction_static;
    float friction_kinetic;
    float restitution;
    int part_index; /* per-body monotonic, never reused */
    /* MIG WP7 7.0b (DESPOT-2026-11-17): SUBTRACTIVE record marker. Void
     * parts get REAL pool slices (indices stay design-aligned for the
     * contact-cache keys) and every consumer that must not see them
     * checks this flag: the per-part iterate, the floor batch, the CCD
     * support, the boundary extrema and the renderer all skip it — a
     * void's interior is unreachable by collision and invisible to
     * render BY DEFINITION, so the flag is the whole representation.
     * The bound walk (add_composite) ignores the record too: a void
     * cannot extend the covering sphere. */
    int is_void;
    int active; /* 0 = deleted; every system skips inactive parts */
    /* Authored per-part appearance (spec `colour`). has_colour = 0 means
     * the renderer falls back to the parent body's colour, preserving the
     * pre-authoring behaviour for weld/primitive-built composites. */
    int has_colour;
    vector3 colour;
} composite_part;
typedef struct physics_world {
    rigidbody *bodies;
    int body_count;
    int body_capacity;
    uint32_t next_object_id;
    /* MIG WP2 2.1: per-world composite part pool (contiguous slices, one
     * slice per composite body; body.part_base/composite_part_count index
     * it). Grows by doubling on append, count resets on
     * physics_world_clear (the only compaction point), storage freed by
     * cleanup. Zero-initialised by the init memset: no eager allocation. */
    composite_part *composite_parts;
    int composite_part_count;
    int composite_part_capacity;
    /* MIG WP2.6 2.6.5: per-world hull mesh pools (contiguous slices, one
     * vertex slice + one face slice per hull body; body.hull_*_base/
     * hull_*_count index them). Grow by doubling on append; the counts
     * reset on physics_world_clear (the only compaction point, mirroring
     * the composite pool) and the storage is freed by cleanup.
     * Zero-initialised by the init memset: no eager allocation. */
    mig_hull_point *hull_verts;
    int hull_vert_count;
    int hull_vert_capacity;
    int *hull_faces;
    int hull_face_count;
    int hull_face_capacity;
    /* Phase-1 modularisation: per-world config. Defaults to &g_cfg
     * (global singleton, back-compat). Call physics_world_set_config()
     * to bind a foreign/isolated mpe_config_t. Hot path must read
     * via mpe_world_cfg(world), never g_cfg directly, so two worlds
     * can hold different gravity/iters/slop.
     * TRUTH 2026-12-20 (by-value bind): set_config COPIES any non-g_cfg
     * config into cfg_store and points cfg at it, so the caller's struct
     * may be a frame-local temporary — it no longer has to outlive the
     * world (the old borrow contract left w->cfg dangling on a returning
     * frame: red-team stack-use-after-return, patched in tests only).
     * Post-bind edits to the CALLER's struct do not propagate; edit via
     * mpe_world_cfg_mut() or call set_config() again. Binding &g_cfg
     * stays a live pointer: it is process-lifetime, so there is no
     * lifetime hazard, and copying it would decouple registry edits. */
    mpe_config_t cfg_store; /* owned copy backing cfg under by-value bind */
    mpe_config_t *cfg;
    /* Non-NULL only while physics_world_step owns the tick. Points at a
     * BY-VALUE snapshot of cfg, so mid-tick menu/module edits cannot change
     * behaviour halfway through a step. Step-path helpers read this via
     * mpe_world_step_cfg(); direct callers still get the live config. */
    const mpe_config_t *step_cfg;
    /* Experimental solver policies. Neither is a g_registry key: adding a
     * registry row would consume an F11 RNG draw and move every pinned
     * random value. Both default false, so shipped trajectories stay
     * byte-identical until a caller explicitly opts in. */
    bool warm_start_compression_policy;
    bool angular_split_policy;
    /* MFS_131A: per-world warm-start cache. Heap-allocated in
     * physics_world_init (an inline array would be ~3 MB and would
     * overflow the stack of tests that declare worlds locally).
     * NULL-world callers fall back to the global cache. */
    cached_contact *world_contact_cache;
    int world_contact_cache_count;
    /* Growable pools: bodies start small and double to the compile-time
     * ceilings (mpe_max_bodies / max_cached_contacts). Caps are ceilings,
     * not preallocations; overflow still degrades gracefully, never crashes.
     * Do not call the empty world "kilobytes": the fixed scratch below
     * includes a 65,536-entry pair buffer (512 KB), 16K-body index arrays,
     * and a 4K-entry initial contact cache (grows to 64K). Pages fault
     * lazily, but the reserved address footprint is low single-digit MB
     * per world, not KB. */
    int world_contact_cache_capacity;
    /* Warm-start hash heads (4096 buckets, -1 empty), heap-allocated with
     * the cache. Rebuilt on every save; see collision_mechanics.c. */
    int32_t *contact_hash_head;
    /* Joint pools (per-world state; migrated from file-scope globals).
     * Spring joints (Hooke point-to-point) and generic constraints
     * (revolute hinges today). Counts track active entries. */
    spring_joint spring_joints [mpe_max_joints];
    int spring_joint_count;
    constraint revolute_constraints [mpe_max_joints];
    int revolute_constraint_count;
    /* Solver scratch (per-world heap; migrated from file-scope statics so
     * worlds never share mutable solver state).
     * pair_buffer/manifolds: broadphase pairs + narrowphase manifolds for
     * the current tick. awake/order: per-manifold island flags + sweep
     * order. sort_keys: manifold height keys. pair_skipped: sleep-wake
     * revisit marks. island_*: union-find labels + wake flags. */
    broadphase_workspace *broadphase;
    broadphase_pair *pair_buffer;
    collision_data *manifolds;
    unsigned char *manifold_awake;
    int *manifold_order;
    float *manifold_sort_keys;
    unsigned char *pair_skipped;
    int *island_parent;
    int *island_label;
    unsigned char *island_awake_flags;
    rigidbody *island_base;
    int island_body_count;
    int island_total;
    /* Contact-cache diagnostics (per-world; was global).
     * hits = hash coincidence (a prior entry matched this material point).
     * hits_applied = restored impulse actually survived the Coulomb cone.
     * DESPOT-2026-10-07 LIE-02: hits counts matches discarded at
     * collision_solver.c:382 (normal zeroed, tangent cone-killed with fn=0),
     * so hits>0 with hits_applied==0 proves the warm start is dead.
     * Gate hits_applied, not hits. */
    int contact_cache_hits;
    int contact_cache_misses;
    int contact_cache_hits_applied;
    /* TRUTH: manifold overflow (pairs dropped when manifolds full) must be
     * visible, not silent. Legacy path counted via debug counter; world path
     * dropped silently and gave false free-flight gravity. */
    int manifold_overflow_count;
    /* MIG WP2.6 2.6.5: hull diagnostics. composite.hull==0 refuses every
     * hull contact (floor + pair registry) silently-by-COUNT: the refusal
     * is observable here, never silent. Reset by physics_world_clear. */
    int hull_flag_skips;
    /* Last-step telemetry. The GUI/TUI overlays used to read locals owned by
     * the duplicated legacy driver; physics_world_step publishes the same
     * numbers here so there is one step implementation and one source of
     * truth for the readouts. Not simulation state. */
    int last_broadphase_pair_count;
    int last_manifold_count;
    /* Opt-in buckling-guard retirement: deep-overlap sweeps stop after a
     * stalled cross-tick penetration trace, so settled stacks stop paying
     * 32 extra velocity sweeps every tick. Default off = shipped behavior. */
    bool buckling_guard_cooldown_policy;
    /* Opt-in relative-motion rolling resistance. Default false keeps the
     * shipped absolute-spin law (vehicle baselines are calibrated to it);
     * true opposes relative contact spin and keeps legacy damping for
     * revolute-jointed internal contacts. */
    bool rolling_relative_policy;
    float buckling_guard_last_worst_penetration;
    int buckling_guard_stall_ticks;
    int last_buckling_guard_extra_sweeps;
    /* Manifold capacity (growable like bodies and contacts). */
    int manifold_capacity;
    /* TRUTH P0-3: per-body CCD remainder (dt - toi). Allocated mpe_max_bodies
     * floats. CCD pre-clamp consumes toi; post-solve integration must advance
     * only the remainder, else displacement double-counts (toi + dt). */
    float *ccd_time_remaining;
    /* CCD scratch arrays for swept clamp (pre-allocated, no malloc in hot path). */
    float *ccd_best_tois;
    unsigned char *ccd_hit_flags;
    /* TRUTH P0-1: per-body contact flag for gravity-exactness gating.
     * Verlet +1/2*g*dt^2 applies ONLY to contact-free bodies (free flight =
     * exact parabola); constrained bodies stay pure symplectic Euler (their
     * acceleration is canceled by contact impulses post-solve; correcting
     * with pre-solve gravity pumps them out of slop). Reset each tick.
     * (Wake-on-first-touch novelty intentionally does NOT use a per-body
     * prev array — floor contacts blind it. It probes the warm-start cache
     * per id-pair instead; see contact_cache_has_pair.) */
    unsigned char *has_contact;
    /* Start-of-tick linear velocity snapshot for exact free-flight.
     * rb_integrate_velocity runs before position integration, so the live
     * velocity is post-force (v_pre+g*dt). The analytic free-flight solution
     * must start from v_pre; this scratch holds it (capacity tracks bodies). */
    vector3 *tick_v0;
    int tick_v0_capacity;
    /* Static plane (floor at y=0) body - persistent to avoid stack pointer issues.
     * Disabled by default; enable only for scenarios that need an infinite floor at y=0. */
    rigidbody static_plane_body;
    bool static_plane_enabled;
    /* Phase-2 modular slots. NULL = built-in default.
     * broadphase_if/solver_if override the corresponding stage;
     * tick_modules[] are generic pre/post-step hooks (forcefields,
     * motors, loggers). States parallel tick_modules[]. */
    const mpe_broadphase_if_t *broadphase_if;
    const mpe_solver_if_t *solver_if;
    /* Per-stage foreign state (set alongside the iface; passed as the
     * mod_state hook argument instead of NULL). Owned by the module;
     * freed by its detach/unload path, never by the world. */
    void *broadphase_state;
    void *solver_state;
    /* DESPOT-2026-10-03: the tick-module slot ceiling is named ONCE here and
     * the array is sized from it, so physics_world_cleanup's clamp and
     * physics_world_attach_module's bound cannot drift apart again. They
     * already had: cleanup clamped to 8 while the arrays were [16] and attach
     * accepted 16, so 9..16 attached modules were silently never detached. */
#define MPE_MAX_TICK_MODULES 16
    const mpe_module_desc_t *tick_modules [MPE_MAX_TICK_MODULES];
    void *tick_module_state [MPE_MAX_TICK_MODULES];
    int tick_module_count;
    /* id->index cache (replaces the old file-static global in
     * constraint.c, which was shared across worlds and threads).
     * Rebuilt lazily when body_revision moves; every lookup verifies
     * against the live array and falls back to linear scan, so a
     * missed bump costs speed, never correctness. */
    uint32_t *id_cache_keys;
    int *id_cache_vals;
    unsigned char *id_cache_valid;
    int id_cache_size;
    uint64_t body_revision;
    uint64_t id_cache_revision;
} physics_world;
void physics_world_init (physics_world *world);
void physics_world_cleanup (physics_world *world);
/* Bind a per-world config (NULL rebinds global g_cfg).
 * Must be called after physics_world_init; safe any time (takes
 * effect next tick; step snapshots cfg at tick start).
 *
 * Lifetime/ownership: the pointer is borrowed, not copied. The config object
 * must remain valid for as long as the world is bound to it (or until rebound).
 * physics_world_step snapshots the bound config by value for the duration of a
 * tick, so mutating the bound config does not tear a step, but freeing or
 * moving the config while bound is undefined behavior. */
void physics_world_set_config (physics_world *world, const mpe_config_t *cfg);
mpe_config_t *physics_world_get_config (physics_world *world);
/* Opt-in experimental solver policies (see the world fields above). */
void physics_world_set_warm_start_compression_policy (physics_world *world, bool enable);
bool physics_world_get_warm_start_compression_policy (const physics_world *world);
void physics_world_set_angular_split_policy (physics_world *world, bool enable);
bool physics_world_get_angular_split_policy (const physics_world *world);
/* Hot-path accessor: per-world cfg if bound, else global.
 * Never NULL after mpe_config_init() has run once. */
static inline const mpe_config_t *mpe_world_cfg (const physics_world *world) {
    if (world && world -> cfg)
        return world -> cfg;
    return &g_cfg;
} static inline mpe_config_t *mpe_world_cfg_mut (physics_world *world) {
    if (world && world -> cfg)
        return world -> cfg;
    return &g_cfg;
}
/* Config seen by helpers called from physics_world_step. A value snapshot is
 * installed for the duration of the tick; outside a step this is exactly
 * mpe_world_cfg(world). */
static inline const mpe_config_t *mpe_world_step_cfg (const physics_world *world) {
    if (world && world -> step_cfg)
        return world -> step_cfg;
    return mpe_world_cfg (world);
} int physics_world_add_sphere (physics_world *world, float radius, float mass, vector3 position);
int physics_world_add_cube (physics_world *world, vector3 position, vector3 half_extensions, float mass);
int physics_world_add_cylinder (physics_world *world, float radius, float half_length, float mass,
                                vector3 position); /* MPE_FTC_090 */
int physics_world_add_custom (physics_world *world, int custom_shape, vector3 position, float mass, float radius);
/* MIG composite application point (WP1 1.4 stub completed by 2.2): compose
 * an assembly of primitive parts (core/mig_mass.h) into ONE
 * type-object_composite body at the assembly COM, carrying the composed
 * mass and AUTHORED inertia tensor and owning a contiguous slice of the
 * per-world part pool. Parts are re-anchored by mig_rebase_parts into the
 * COM frame before storage; the P2 cap keeps the FIRST max_parts and
 * counts exactly one mpe_clamp_composite_events substitute; mass/inertia
 * are composed over the STORED slice so discarded weight never counts.
 * Whole-assembly invalidation: any compose error or policy violation
 * (mass [1e-4,1e6], bound [0.01,100], unusable tensor) rejects with -1
 * and mutates nothing. Per-part materials are copied from the config
 * defaults for each part's own primitive type. The sanitize pass runs
 * under the composed-inertia guard, so the authored tensor is never
 * regenerated from a type default. Returns the new body index, or -1. */
int physics_world_add_composite (physics_world *world, const mig_part *parts, int count);
/* Same spawn, with an optional per-part authored surface (friction /
 * restitution / colour). `surfaces` may be NULL or a count-long array;
 * NULL keeps the pre-authoring behaviour (per-type body defaults and the
 * body colour). Malformed values fall back per field, never poison the
 * pool. The plain add_composite above is the NULL wrapper. */
int physics_world_add_composite_surfaced (physics_world *world, const mig_part *parts,
                                          const mig_part_surface *surfaces, int count);
/* The runtime per-composite part cap in force for this world:
 * composite.max_parts clamped to [1, mpe_composite_max_parts], with a
 * non-positive config falling back to the structural ceiling. Callers
 * that must refuse BEFORE building an assembly (drag-weld) use this so
 * they never truncate geometry. */
int physics_world_composite_cap (const physics_world *world);
/* MIG WP2 2.1 pool primitive (2.2's add_composite consumes it): append one
 * body's contiguous part slice, copying the first min(count, config
 * composite.max_parts) entries into the pool. Stored parts receive
 * part_index = first_index + i and active = 1; the caller records the
 * returned base on the body's part_base. An over-cap request substitutes
 * the first max_parts (P2 ruling), counts one mpe_clamp_composite_events
 * occurrence and prints the bounded clamp line. Write-on-success: a bad
 * argument or OOM mutates nothing and returns -1. *stored_out (optional)
 * receives the stored count only on success. */
int physics_world_composite_parts_append (physics_world *world, const composite_part *parts, int count,
                                          int first_index, int *stored_out);
/* ---- MIG WP2.6 2.6.5: hull bodies (composite.hull-gated consumption) ----
 * Shape catalog for physics_world_add_hull: the four 2.6.1 builders
 * plus the 2.6.3 ellipsoid. (s, h) means side/height for the prism,
 * base-side/height for the pyramids, edge length in `s` for the
 * icosahedron (h ignored), and equatorial/polar DIAMETER for the
 * ellipsoid (spheroid: a = b = s/2, c = h/2 through the tri-axial
 * builder). All sizes are double-exact (no trig: the builders'
 * literals). */
typedef enum {
    mpe_hull_shape_prism = 0,
    mpe_hull_shape_pyr4 = 1,
    mpe_hull_shape_pyr3 = 2,
    mpe_hull_shape_icosa = 3,
    mpe_hull_shape_ellipsoid = 4
} mpe_hull_shape_kind;
/* Shared terminal/audit mapping: NULL / -1 for an unknown kind. */
const char *mpe_hull_kind_name (mpe_hull_shape_kind kind);
int mpe_hull_kind_from_name (const char *token);
/* Shared display names for terminal/TUI/snapshot tables. `compact` selects
 * the historical short GTK-terminal labels (sph/cyl); code selects the
 * three-column live-TUI labels. Hull bodies use the catalog kind in all
 * three styles instead of masquerading as cubes or printing `?`. */
const char *mpe_object_type_name (const rigidbody *rigid_body, int compact);
const char *mpe_object_type_code (const rigidbody *rigid_body);
/* Spawn one hull body from a catalog shape. The mesh is built at the
 * canonical origin, measured with mig_hull_mesh_props at density 1, the
 * vertices are REBASED to the COM frame (engine invariant: position IS
 * the COM) and stored in the per-world hull pools; the body's inertia is
 * the mesh_props diagonal scaled by mass/V (the catalog shapes are
 * diagonal in their canonical axes — pinned by the 2.6.1 gate — a
 * non-negligible off-diagonal refuses), `radius` carries the bounding
 * circumradius for broadphase/CCD/frustum culling. Policy windows match
 * add_composite: mass [1e-4,1e6], bound [0.01,100]; wrong kind/sizes or
 * any pool failure rejects with -1 and mutates nothing. Spawning is NOT
 * flag-gated: collision consumption is (composite.hull), so a flag-0
 * world can hold hull bodies that simply make no contacts. */
int physics_world_add_hull (physics_world *world, mpe_hull_shape_kind kind,
                            double s, double h, float mass, vector3 position);
/* Restamp one hull body in place at new (s,h) sizes (same catalog kind,
 * mass preserved): pool vertices, inertia pair, bounding radius and the
 * ellipsoid semi-axes are rebuilt through the spawn-time catalog path, so
 * a restamped body matches a fresh spawn at the new sizes exactly.
 * Returns 0 on success (body woken, world revision bumped) and -1 on any
 * refusal (bad id/sizes/slice), in which case nothing is mutated. The
 * icosahedron ignores h, mirroring spawn. Spawn itself is not
 * flag-gated; restamp likewise touches geometry stamps only. */
int physics_world_restamp_hull (physics_world *world, uint32_t object_id, double s, double h);
/* Hull-vs-floor support-vertex manifold: the up-to-4 deepest COM-rotated
 * vertices below `plane_y` (slop-gated like collision_static_plane_cube).
 * Refuses (false) for non-hull bodies, pool-slice defects, and flag-0
 * worlds (counting one hull_flag_skips). */
bool physics_world_hull_floor_detect (physics_world *world, rigidbody *hull,
                                      float plane_y, collision_data *out);
/* Registry pair handlers for hull bodies. Canonical registration order is
 * (hull, other); the dispatcher's swap path feeds mirrored pairs in with
 * the arguments in canonical order, so these see (hull, X) always.
 * Every handler refuses when composite.hull is 0 (one hull_flag_skips).
 * Manifold convention matches the builtins: normal points FROM the first
 * argument TOWARD the second; contacts carry world positions only (the
 * solver computes ra/rb). Single-contact approximations off the 2.5.4/
 * 2.6.4 SAT depths (MTD), so depth is the honest MTD but the contact
 * POINT is a documented approximation until the manifold brick. */
bool mpe_hull_collide_sphere (rigidbody *hull, rigidbody *sphere, void *out, mpe_world_t *world);
/* Hull vs cylinder. Canonical order (hull, cylinder); the dispatcher's
 * swapped retry feeds the same canonical order to this handler. The finite
 * cylinder is posed as a closed convex 16-gon prism SAT proxy; the depth is
 * the honest hull/prism MTD and the single contact point is the cylinder
 * support on the hull side (same documented point approximation as the
 * other hull handlers). Refuses under composite.hull=0. */
bool mpe_hull_collide_cylinder (rigidbody *hull, rigidbody *cylinder, void *out, mpe_world_t *world);
bool mpe_hull_collide_cube (rigidbody *hull, rigidbody *cube, void *out, mpe_world_t *world);
bool mpe_hull_collide_hull (rigidbody *a, rigidbody *b, void *out, mpe_world_t *world);
void physics_world_clear (physics_world *world);
void physics_world_step (physics_world *world, float dt);
/* Shared pair pipeline (narrowphase dispatch + 3-gate wake + solver prep).
 * Used by both step paths so GUI and headless ticks stay identical. */
void physics_world_process_pair (physics_world *world, int index_a, int index_b, float dt, int *manifold_count_ptr);
/* Application-owned primary world (defined in core/mpe_primary.c).
 * The kernel holds no simulation globals; this accessor exists for the
 * scene/UI/render layers of a single-world GUI process. Headless and
 * foreign code should own explicit physics_world instances instead. */
physics_world *physics_world_get_primary (void);
/* Phase-2: modular attach/dispatch.
 *
 * Attach rejects with a DISTINCT negative code per cause (all < 0, so
 * `>= 0` success checks are unchanged). The codes used to collapse to -1,
 * which left the terminal guessing between "table full" and "attach hook"
 * — the two are unrelated and the guess was usually wrong. Never widen a
 * code into a range: the UI switches on these values verbatim. */
#define MPE_ATTACH_E_NULL (-1)  /* null world or descriptor */
#define MPE_ATTACH_E_ABI (-2)   /* descriptor built against another ABI */
#define MPE_ATTACH_E_COUNT (-3) /* world tick-module count out of range */
#define MPE_ATTACH_E_TABLE (-4) /* MPE_MAX_TICK_MODULES slots all in use */
#define MPE_ATTACH_E_HOOK (-5)  /* the module's own attach hook refused */
#define MPE_ATTACH_E_NAME (-6)  /* module name missing (NULL/empty) */
int physics_world_attach_module (physics_world *world, const mpe_module_desc_t *desc);
/* Human, exact text for an attach code — never a guess. */
const char *physics_world_attach_strerror (int code);
/* Resolve a module's CURRENT mod_state from the live attachment table.
 * Returns false when the module is not attached (e.g. a hook detached it
 * earlier in this tick). Tick-hook dispatch must use this rather than a
 * snapshotted state pointer, which detach frees. */
bool physics_world_module_live_state (physics_world *world, const mpe_module_desc_t *desc, void **out_state);
int physics_world_detach_module (physics_world *world, const char *name);
/* Same contract as attach: distinct negative code per cause, zero = ok. */
#define MPE_DETACH_E_NULL (-1)     /* null world or name */
#define MPE_DETACH_E_NOTFOUND (-2) /* nothing with that name is attached */
#define MPE_DETACH_E_COUNT (-3)    /* tick-module count corrupt (DESPOT-2026-10-12 P1) */
void physics_world_set_broadphase (physics_world *world, const mpe_broadphase_if_t *iface);
void physics_world_set_solver (physics_world *world, const mpe_solver_if_t *iface);
void physics_world_set_broadphase_state (physics_world *world, void *state);
void physics_world_set_solver_state (physics_world *world, void *state);
/* Live-world registry (cap MPE_MAX_LIVE_WORLDS=64; worlds beyond the cap
 * step normally but are invisible to auto-purge — unload then requires
 * manual detach first). Returns pointers copied; n = copied count. */
#define MPE_MAX_LIVE_WORLDS 64
int physics_world_live_list (physics_world **out, int cap);
/* Registry/loader unload paths: reset stage slots aliasing dead entries
 * and detach a named tick module in ALL live worlds (hooks run while the
 * .so is still mapped). */
void physics_world_forget_stage_pointers (const mpe_broadphase_if_t *bi, const mpe_solver_if_t *si);
void physics_world_detach_module_everywhere (const char *name);
/* Pool growth (×2 to ceiling). Used by add_* paths and cache save. */
int physics_world_grow_bodies (physics_world *world);
int physics_world_grow_contact_cache (physics_world *world);
int physics_world_grow_manifolds (physics_world *world);
/* Mutation stamp: bumped by every world-owned body-array mutation
 * (add/clear) and by scene-level mutators (remove/load/clear). */
void physics_world_bump_revision (physics_world *world);
/* O(1) id->index via the world cache (linear fallback, always correct).
 * Returns -1 for id 0 / missing. */
int physics_world_index_by_id (physics_world *world, uint32_t id);
rigidbody *physics_world_body_by_id (physics_world *world, uint32_t id);
/* Shape dispatch: registry-first, built-in fallback. Returns true on contact. */
bool mpe_shape_dispatch (physics_world *world, rigidbody *a, rigidbody *b, collision_data *out);
/* MIG WP2 2.4: multi-manifold dispatch for the step pipeline. A composite
 * body emits one manifold per colliding part pair (collision_data carries a
 * single normal, so unlike normals are never merged). Returns the number
 * written (<= max_manifolds); `dropped_out` (optional) counts part-pair
 * manifolds that did not fit. Non-composite pairs write at most one. */
int mpe_shape_dispatch_all (physics_world *world, rigidbody *a, rigidbody *b,
                            collision_data *out, int max_manifolds, int *dropped_out);
/* FIX-AUDIT-DESPOT: per-tick deterministic state hash for lockstep desync
 * detection (CRC32 over body pos/vel/orient/ids in index order; see
 * scene/scene_crc.c). NULL world hashes as 0. */
/* Deterministic pool grain planner (testable policy helper). Returns 0 only
 * for an empty/invalid range; otherwise writes chunk size and task count. */
int mpe_pool_chunk_plan (int n, int threads, int chunked, int *chunk_size, int *tasks);
/* Cross-tick buckling-guard retirement decision. Default-off callers pass
 * policy=false and always run the shipped guard. */
int mpe_buckling_guard_should_run (bool policy, bool any_awake, float worst_pen, float slop,
                                   float *last_worst, int *stall_ticks, int max_stall);
uint32_t physics_world_hash_state (const struct physics_world *world);
/* R3-07: Add four static wall bodies around the playable area.
 * half_width and half_depth define the playable half-extents.
 * wall_height and wall_thickness define the wall geometry.
 * Returns 0 on success, -1 on failure. */
int physics_world_add_boundary_walls (physics_world *world, float half_width, float half_depth, float wall_height,
                                      float wall_thickness);
#endif
