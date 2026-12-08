#ifndef rigidbody_h
#define rigidbody_h
#include <stdio.h>
#include <math.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include "math3d.h"
#include "math4_special.h"
#include "../config/mpe_config.h"
#include "mpe_platform.h" /* MPE_ATOMIC_* shim (rigidbody.h inline helpers) */
/* FIX-AUDIT-DESPOT float-precision TRUTH: position/velocity/mass/dimensions
 * are float (23-bit mantissa, ~1e-7 relative). Consequences, documented so
 * callers stop filing them as bugs:
 * - Far-field ulp: at |x|=250m one ulp is ~3e-5m (30um); at 500m ~6e-5m.
 *   Resting-contact slop (default 1cm) still dwarfs this inside the ±250m
 *   playable volume, but sub-mm stacking truth beyond ~250m is unrepresentable.
 * - double accumulation is used internally where cancellation bites
 *   (orientation length, cell-size averages); the struct boundary stays
 *   float by design (deterministic layout, cache footprint). If far-field
 *   accuracy is ever required, promote STORAGE to double — no local cast
 *   can recover bits the struct never held.
 * Inertia formulas (verified, do not "fix"): sphere (2/5)mr² solid;
 * box (m/12)(h²+d²) per axis; cylinder axle-X ½mr² axial,
 * (m/12)(3r²+l²) transverse. */
typedef enum {
    object_sphere,
    object_cube,
    object_cylinder,
    object_custom,
    object_composite, /* MIG WP2 2.1: fifth value, appended so every existing
                       * numeric value is unchanged; core-owned rigid assembly
                       * whose primitives live in the per-world parts pool. */
    object_hull /* MIG WP2.6 2.6.5: sixth value, appended (append-only ABI like
                 * object_composite); one convex mesh per body, vertices in the
                 * per-world hull pool, COM-local. Collision ships gated on
                 * composite.hull (default 0). */
} object_type; /* MPE_FTC_090 + modular custom + MIG composite + MIG hull */
enum {
    OBJECT_SPHERE = object_sphere,
    OBJECT_CUBE = object_cube,
    OBJECT_CYLINDER = object_cylinder,
    OBJECT_CUSTOM = object_custom,
    OBJECT_COMPOSITE = object_composite,
    OBJECT_HULL = object_hull
};
typedef struct {
    // Linear Kinematics
    vector3 position, velocity, acceleration;
    // Rotational Motion
    vector4 orientation;
    vector3 angular_velocity, angular_acceleration;
    // Dynamics (Properties)
    float mass, inverse_mass, restitution;
    // Inertial Tensor
    math3 inertia_tensor_local, inverse_inertia_tensor_local, inverse_inertia_system;
    // Force and Torque accumulation
    vector3 force_accumulator, torque_accumulator;
    // Dimensions
    float radius;
    float cylinder_half_length; /* MPE_FTC_090: half-length along axle (X) */
    bool static_state;
    float friction_static, friction_kinetic;
    vector3 colour;
    object_type type;
    // Cube Specific Variables
    vector3 half_extensions;
    vector3 cached_axes [3];
    /* MPE_TASK_15_AXIS_CACHE_FIELD_BEGIN */
    vector4 cached_axes_orientation;
    /* MPE_TASK_15_AXIS_CACHE_FIELD_END */
    // v1.2 Sleeping Bodies
    bool is_sleeping;
    float sleep_timer;
    /* Kinematic bodies: infinite mass like static, but move with a
     * user-prescribed velocity (conveyors, platforms). Forces never alter
     * them; contacts treat them as immovable with velocity. */
    bool kinematic;
    /* MPE_TASK_V15R2_NICE_VALUE_BEGIN */
    int nice_value; /* NON-PHYSICAL settle tool (0=truth, off). Positive = extra
                     * numerical damping for rapid game settling, NOT fluid
                     * mechanics. Curve: factor=(1-0.002*nice)^(dt*60).
                     * nice=19 halves every ~18 ticks: intentionally strong for
                     * gameplay; use 0 for physics truth. Negative clamps to 0
                     * (no anti-damping/energy injection, ever). */
    /* MPE_TASK_V15R2_NICE_VALUE_END */
    uint32_t object_id;
    uint32_t object_generation;
    /* Modular custom shape: valid only when type==object_custom.
     * Foreign plugins claim an id (>=100) via mpe_register_pair_handler;
     * core treats the body as a bounding-sphere for broadphase/CCD
     * until the plugin overrides those stages. */
    int custom_shape;
    /* Index in physics_world->bodies array (set on add, updated on remove).
     * Eliminates pointer arithmetic for O(1) body lookup in island building. */
    int body_index;
    /* Maximum relative velocity squared at contacts (for sleep check).
     * Updated during contact processing; used for relative-velocity sleep gating. */
    float max_relative_speed_sq;
    /* Render-only / proxy bodies: excluded from broadphase pairing,
     * narrowphase dispatch, floor contact and CCD (render + dumps still
     * see them). Append-only ABI extension: old plugins ignore it.
     * Default false; set by visual-proxy layers (gui_robot_registry). */
    bool no_collide;
    /* ---- Anisotropic friction (append-only; see collision_mechanics.h) ----
     * Default false => the contact cone is the legacy isotropic DISC and
     * these fields are ignored entirely, so every pre-existing body is
     * bit-for-bit unaffected.
     *
     * When true, the contact's Coulomb cone becomes an ELLIPSE with
     * semi-axis friction_along_axis along friction_anisotropy_axis, and
     * friction_across_axis perpendicular to it (in the contact plane).
     *
     * Mecanum wheels are the motivating case, and the direction is easy to
     * get backwards, so: the rollers let the wheel translate ALONG the
     * roller-spin direction (perpendicular to the roller axis) with the
     * rollers spinning, while the contact can only push ALONG the roller
     * axis. So the roller axis is the GRIPPED direction and its in-plane
     * perpendicular is the FREE one. Point friction_anisotropy_axis at the
     * free direction and give it the LOW coefficient; the gripped roller
     * axis then inherits friction_across_axis (the HIGH one). With the
     * mirrored roller pattern across the four wheels, chassis translation
     * emerges from the contacts instead of being injected at the CoM.
     *
     * friction_anisotropy_axis is BODY-LOCAL and fixed in the body. It does
     * NOT spin with the wheel about its own axle, because the roller axis is
     * perpendicular to that axle. Sanitised to unit length.
     *
     * Anisotropy is strictly SUBTRACTIVE: the ellipse lies inside the disc
     * when both coefficients are <= the isotropic mu, so enabling it can
     * only reduce grip in the chosen direction. It cannot add energy or
     * destabilise a body that was stable without it. */
    bool friction_anisotropic;
    float friction_along_axis; /* Coulomb coefficient along friction_anisotropy_axis */
    float friction_across_axis; /* Coulomb coefficient perpendicular to it, in-plane */
    vector3 friction_anisotropy_axis; /* body-local unit axis (the FREE / roller-spin direction) */
    /* Object id of the body whose frame interprets friction_anisotropy_axis.
     * 0 means "this body" (the default, and what a tyre wants: its material
     * frame spins with the tyre).
     *
     * A driven wheel is the case where the two differ. A mecanum/omni wheel's
     * roller axes are fixed to the WHEEL MOUNT, not to the spinning hub, so a
     * hub-local axis would sweep around as the wheel turns and the contact
     * would have no fixed rail at all. Pointing the frame at the chassis keeps
     * the rail where the hardware keeps it. */
    uint32_t friction_anisotropy_frame;
    /* External-force flag for the exact free-flight gate. Set by every force
     * source EXCEPT the step's own gravity application (rb_apply_forces_perfect
     * and the direct accumulator writers: springs, joint motors, module
     * forcefields). Cleared by the integration stage once consumed.
     * TRUTH: the analytic free-flight integrator solves gravity+drag only;
     * running it from tick_v0 on a body that also carries an external force
     * silently discarded that force (probe: 100 N on 1 kg free sphere gave
     * dv=0 for a whole tick). With this flag, any body with an external
     * force takes the constrained Euler path, which keeps it. */
    unsigned char ext_force_this_tick;
    /* ---- MIG composite body contract (append-only; the struct grows ONCE
     * in this WP1 bridge commit — playbook §4 2.1's grows-once rule) ----
     * mass_is_composed: the body's mass + inertia_tensor_local arrived
     * through mig_compose (authored truth), NOT from a type-default
     * formula. WP1 keeps the authored tensor alive by staying inside
     * every sanitize policy window (no clamp event => the regeneration
     * branch never fires); WP2 2.2 extends the explicit guard for the
     * full composite type. composite_part_count: how many parts the
     * composition consumed — a dead-weight RECORD until WP2's pool
     * attaches actual parts. Both are zeroed at every initializer site:
     * a false/0 body is every pre-existing body, bit-identical. WP1's
     * step path reads neither field. */
    bool mass_is_composed;
    int composite_part_count;
    /* WP2 2.1 pool slice anchor: the first slot of this body's contiguous
     * part slice in physics_world.composite_parts. The WP1 bridge commit
     * carried only the two fields above (the stub needed no base), so this
     * is the one additional internal-struct append 2.1 requires; it is
     * engine-internal, not the plugin ABI (mpe_module.h), and every
     * initializer zeroes it exactly like the WP1 fields. Non-composite
     * bodies keep part_base 0 and are identified by composite_part_count
     * == 0, so slot 0 remains a legal composite base. */
    int part_base;
    /* ---- MIG WP2.6 2.6.5 hull body contract (append-only) ----
     * object_hull bodies index the per-world hull pools: hull_vert_base/
     * hull_vert_count slice the vertex pool (COM-local mig_hull_point
     * records), hull_face_base/hull_face_count the outward-wound face
     * table. Both slices die with the body at physics_world_clear (the
     * only pool compaction point), exactly like composite slices. Zeroed
     * at every initializer: a 0/0 body is every pre-existing body,
     * bit-identical; nothing in the pre-hull step path reads them. */
    int hull_vert_base;
    int hull_vert_count;
    int hull_face_base;
    int hull_face_count;
    /* MIG WP2.6 2.6.6 (renderer unit meshes): the spawn's catalog kind
     * (a mpe_hull_shape_kind value) and (s, h) sizes, stamped by
     * add_hull. Collision never reads these — the pool slices above
     * are the truth — the renderer scales the per-kind unit mesh with
     * them: the unit mesh is the COM-frame s=h=1 build from the same
     * mig_hull builders, and stored verts == unit verts · (s, s, h)
     * (icosa (s, s, s)), so the drawn surface IS the collision
     * surface. Zeroed at every initializer like the slices. */
    int hull_kind;
    float hull_size_s;
    float hull_size_h;
    /* MIG WP4 4.6q: analytic-ellipsoid marker. The ell kind is no
     * longer read as its inscribed 86-vertex pool mesh: hull_analytic
     * = 1 switches every hull consumer (the four detectors, boundary
     * extrema, CCD supports) to the exact O(1) closed forms driven by
     * hull_semi_axes (a = b = s/2 equatorial, c = h/2 polar on body z
     * — the 2.6.3 (s, h) diameters). The pool slice STAYS allocated
     * (the 2.6.5 gates and the mesh-kind walk still read it); mesh
     * kinds keep hull_analytic = 0. Zeroed at every initializer like
     * the slices and stamps. */
    vector3 hull_semi_axes;
    int hull_analytic;
} rigidbody;
void rigidbody_update_axes (rigidbody *rigid_body);
void rigidbody_initialisation_sphere (rigidbody *rigid_body, float radius, float mass, vector3 position_input);
void rigidbody_update_inertia_sphere (rigidbody *rigid_body);
void rigidbody_update_inertia_cube (rigidbody *rigid_body);
void rigidbody_initialisation_cylinder (rigidbody *rigid_body, float radius, float half_length, float mass,
                                        vector3 position_input); /* MPE_FTC_090 */
void rigidbody_update_inertia_cylinder (rigidbody *rigid_body); /* MPE_FTC_090 */
void rb_apply_forces_perfect (rigidbody *rigid_body, vector3 force_applied);
void rb_apply_forces_localised (rigidbody *rigid_body, vector3 force_applied, vector3 locale_impact);
float rb_get_kinetic_energy (rigidbody *rigid_body);
/* make_half_extents REMOVED (trivial helper, zero callers). */
void rigidbody_initialisation_cube (rigidbody *rigid_body, vector3 position_input, vector3 half_extensions, float mass);
void rigidbody_wake (rigidbody *rigid_body);
void rigidbody_sanitize (rigidbody *rigid_body);
void rigidbody_set_static (rigidbody *rigid_body, bool make_static);
void rigidbody_set_kinematic (rigidbody *rigid_body, bool make_kinematic);
/* Enable/disable anisotropic friction. axis_local is body-local and is
 * normalised here (a zero-length axis is rejected and leaves the body
 * isotropic). Coeffs are clamped to [0, 5] like friction_static/_kinetic;
 * non-finite input is rejected. Disabling restores the isotropic disc and
 * zeroes the coefficients so no stale ellipse can be read back. */
/* DESPOT-2026-09-26: param names were mu_roll/mu_lateral, inviting a backwards
 * wiring (roll sounds grippy, lateral sounds free — it is the opposite).
 * mu_along = coefficient ALONG axis_local (the FREE / roller-spin direction,
 * LOW); mu_across = coefficient PERPENDICULAR in-plane (the GRIPPED roller
 * axis, HIGH). Maps 1:1 onto friction_along_axis / friction_across_axis. */
void rigidbody_set_friction_anisotropic (rigidbody *rigid_body, vector3 axis_local, float mu_along, float mu_across);
/* Same, but friction_anisotropy_axis is interpreted in `frame_id`'s frame
 * instead of this body's. Pass 0 to keep the body-local default. */
void rigidbody_set_friction_anisotropic_in_frame (rigidbody *rigid_body, uint32_t frame_id, vector3 axis_local,
                                                  float mu_along, float mu_across);
void rigidbody_clear_friction_anisotropic (rigidbody *rigid_body);
void rb_integrate_velocity (rigidbody *rigid_body, float delta_time, float linear_damping, float angular_damping);
void rb_integrate_position (rigidbody *rigid_body, float delta_time);
void rb_integrate_position_exact (rigidbody *rigid_body, float delta_time, const mpe_config_t *cfg, bool free_flight);
/* rb_integrate_position_free_flight_original REMOVED (was dead, invited double-counts). */
/* Effective-mass helpers: sleeping/static/kinematic bodies behave as infinite
 * mass WITHOUT mutating stored inverse_mass/inertia. Use these in the solver,
 * split impulse, and depenetration instead of zeroing the stored fields
 * (the old staticize hack corrupted observable state mid-tick and blocked
 * multithreading). */
static inline float rigidbody_effective_inv_mass (const rigidbody *rb) {
    if (!rb) { return 0.0f; }
    if (rb -> static_state || rb -> is_sleeping || rb -> kinematic) { return 0.0f; }
    return rb -> inverse_mass;
} static inline bool rigidbody_is_awake_for_solver (const rigidbody *rb) {
    if (!rb) { return false; }
    if (rb -> static_state) { return false; }
    /* TRUTH: kinematic has eff_inv==0 (infinite mass) but still moves with
     * prescribed velocity. It is "awake" for island purposes (floor stacks
     * on moving platforms must stay awake) while solver treats it as
     * immovable via effective_* helpers. Sleeping is the only solver-skip. */
    return !rb -> is_sleeping;
} /* Effective inverse inertia: zero matrix for infinite-mass bodies, otherwise
 * the stored world-space inverse. Avoids mutating the stored field. */
static inline math3 rigidbody_effective_inv_inertia (const rigidbody *rb) {
    math3 zero = {{{0.0f}}};
    if (!rb) { return zero; }
    if (rb -> static_state || rb -> is_sleeping || rb -> kinematic) { return zero; }
    return rb -> inverse_inertia_system;
} /* DESPOT-2026-10-02: input-clamp observability.
 *
 * The engine guards mass / radius / cylinder half-length into finite,
 * physically sane ranges before they reach the inertia tensors (a NaN
 * radius would produce a NaN tensor and detonate the solver). Those guards
 * are correct and stay. They were, however, SILENT, and they are not
 * conservative: a request for 1e-9 kg is served as 1e-4 kg (100000x
 * heavier) and 1e9 kg as 1e6 kg (1000x lighter), with no diagnostic. A
 * caller that believes it built a specific body is wrong, and nothing
 * downstream can tell.
 *
 * These counters make the substitution observable. A test fixture can
 * assert that its own setup clamped nothing; a scene loader can detect a
 * corrupt file; an interactive session gets a bounded stderr warning (see
 * mpe_note_clamp in rigidbody.c). Reset them with
 * mpe_clamp_counters_reset() between phases.
 * DESPOT-2026-10-12 M4: _Atomic — sanitize runs on worker threads under
 * MPE_THREADS>1, and plain ++ is a data race (UB + lost counts). All
 * mutation uses __atomic_fetch_add / store (RELAXED, telemetry); read via
 * mpe_clamp_*_total() or __atomic_load_n. Direct reads still compile (legacy
 * tests) but new code must use the accessors. */
extern MPE_ATOMIC_TYPE(unsigned long) mpe_clamp_mass_events;
extern MPE_ATOMIC_TYPE(unsigned long) mpe_clamp_radius_events;
extern MPE_ATOMIC_TYPE(unsigned long) mpe_clamp_half_length_events;
/* DESPOT-2026-10-13: runtime solver clamps (split-impulse slop/beta/bias,
 * step dt>0.1) used to rewrite config silently with only a code comment.
 * They now count here too, with the same bounded-stderr discipline, so a
 * fixture can assert zero and an operator can see the substitution. */
extern MPE_ATOMIC_TYPE(unsigned long) mpe_clamp_solver_events;
/* DESPOT-2026-10-31 WP1 1.3: composite-policy substitution counter — the
 * shared bus for the P2 part-cap clamp (WP2 keeps the FIRST 16 of an
 * over-cap assembly) and the WP3 load-sum gate. Zero in WP1 BY DESIGN:
 * the add_composite stub pre-validates mass + bounding radius inside the
 * sanitize policy windows and REJECTS malformed assemblies with -1
 * instead of substituting anything, so a zero composite counter next to
 * zero partner counters is the gate's proof the authored-tensor path ran
 * untouched (a clamp would fire needs_inertia_recalc and regenerate the
 * tensor the composition just authored). */
extern MPE_ATOMIC_TYPE(unsigned long) mpe_clamp_composite_events;
void mpe_note_solver_clamp (const char *kind, double requested, double stored);
/* MIG WP2 2.1: counted substitute for the composite part cap (P2): the
 * assembly keeps its first max_parts and this increments the shared
 * composite counter with the same bounded-stderr discipline as every other
 * input clamp. */
void mpe_note_composite_clamp (double requested, double stored);
void mpe_clamp_counters_reset (void);
static inline unsigned long mpe_clamp_mass_total (void)
    { return MPE_ATOMIC_LOAD_n (&mpe_clamp_mass_events, MPE_ATOMIC_RELAXED); }
static inline unsigned long mpe_clamp_radius_total (void)
    { return MPE_ATOMIC_LOAD_n (&mpe_clamp_radius_events, MPE_ATOMIC_RELAXED); }
static inline unsigned long mpe_clamp_half_length_total (void)
    { return MPE_ATOMIC_LOAD_n (&mpe_clamp_half_length_events, MPE_ATOMIC_RELAXED); }
static inline unsigned long mpe_clamp_solver_total (void)
    { return MPE_ATOMIC_LOAD_n (&mpe_clamp_solver_events, MPE_ATOMIC_RELAXED); }
static inline unsigned long mpe_clamp_composite_total (void)
    { return MPE_ATOMIC_LOAD_n (&mpe_clamp_composite_events, MPE_ATOMIC_RELAXED); }
#endif
