/* MPE_FTC_073: FTC robot object implementation */
/* MPE_FTC_094_CLEANUP: wheel_traction removed — real cylinder friction */
#include "robot.h"
#include "physics/constraint.h"
#include "core/det_math.h"
#include "config/mpe_config.h"
#include <math.h>
#include <string.h>
/* Robot dimensions live in robot.h (single source of truth). */
/* ---------------------------------------------------------------------
 * MECANUM ROLLER GEOMETRY (real dimensions, not a force model)
 *
 * A mecanum wheel is NOT a cylinder. It is a hub carrying a ring of small
 * rollers, each on a free bearing, whose axes lie in the wheel's plane at
 * 45 deg to the forward direction. That geometry - not any special force
 * law - is what makes the chassis omnidirectional: each roller can only
 * push along its own roll direction, and the four wheels' differing 45 deg
 * handedness makes the sideways components add instead of cancel.
 *
 * So the rollers are modelled as what they physically are: real rigid
 * bodies on real free revolute bearings, with real contacts against the
 * floor. The lateral thrust is then an emergent consequence of rigid-body
 * dynamics plus Coulomb friction, bounded by the friction cone for free.
 * Nothing projects, scales or invents a lateral force.
 *
 * Dimensions are those of a 100 mm mecanum wheel:
 *   outer radius  R = 0.050 m  (envelope: R_r + r)
 *   roller radius r = 0.006 m  (12 mm rollers)
 *   roller pitch radius R_r = R - r = 0.044 m
 *   hub plate radius 0.030 m  (inside the roller ring, so the hub never
 *                              touches the floor - which is physically
 *                              correct: on a real wheel the rollers stand
 *                              proud of the plate)
 * The hub keeps a 0.030 m collision radius rather than the 0.050 m outer
 * envelope precisely so it cannot reach the ground; obstacle contact is
 * then within ~1 mm of the real rim, which is the honest approximation.
 * --------------------------------------------------------------------- */
#define MECANUM_ROLLER_RADIUS 0.006f
#define MECANUM_ROLLER_PITCH_RADIUS (WHEEL_RADIUS - MECANUM_ROLLER_RADIUS)
#define MECANUM_ROLLER_HALF_LEN 0.008f /* 16 mm long rollers */
#ifndef MECANUM_ROLLERS_PER_ROW
#define MECANUM_ROLLERS_PER_ROW 8 /* around the rim */
#endif
#ifndef MECANUM_ROLLER_ROWS
/* ONE row, not two. Measured on the corrected geometry: 8x1 gives strafe
 * 0.224 m and forward 3.05 m, while 8x2 gives 0.021 m and 1.55 m. Doubling the
 * body count makes the revolute stack worse conditioned, so the rollers stop
 * developing their rail force and the drive loses traction as well - worse on
 * every axis, at twice the cost. A single row already resolves the continuum
 * the wheel actually needs, and the deficit is a conditioning limit, not a
 * geometry one. */
#define MECANUM_ROLLER_ROWS 1
#endif
#define MECANUM_ROLLER_ROW_X 0.010f /* +-10 mm from wheel centre plane */
#define MECANUM_HUB_PLATE_RADIUS 0.030f /* recessed plate: 8 mm clear of rollers */
/* DESPOT-DECISION: the aggregate RAIL contact is PARKED; real rollers are
 * active again (see below for why the rail plates stalled).
 * Model history, measured in this engine:
 * - Real rollers + FROZEN friction frame: strafe ~0.0005 m (no rail force).
 * - Wheel-level rail ellipse in chassis frame: strafe ~0.005 m, forward
 *   peel-out (plate-aggregate mus cannot carry drive: single-roller 0.10
 *   across caps forward at 0.14*N while stall delivers 74 N-equiv).
 * - Real rollers were condemned for "conditioning" (0.002-0.014 m) while
 *   TWO independent bugs strangled them: the revolute P2P effective-mass
 *   sign flip (indefinite K at roller lever arms) and the governor
 *   breakaway starvation (0.385 N.m cap vs 0.97 N.m cone). Both are fixed
 *   now, so the verdict is re-tested rather than trusted.
 * Physics note: a free roller ROLLS across its axle (static grip holds,
 * no slip) and only slides along it — directionality comes from the free
 * BEARING (a kinematic constraint), not from friction coefficients. So
 * rollers are ISOTROPIC rubber (0.9/0.7); anisotropic Coulomb caps would
 * model sliding anisotropy the rollers never exhibit (they roll instead).
 * (MECANUM_USE_RAIL_CONTACT is deliberately UNDEFINED: the aggregate
 * rail model is mathematically insufficient; the real-roller model
 * with free-bearing constraints is the active path.) */
#undef MECANUM_USE_RAIL_CONTACT
/* DESPOT-FIX: lock the storage bound to the builder. If someone raises
 * ROWS/ROW again, this fails at compile time instead of silently overflowing
 * roller_bodies/roller_joints at runtime. */
_Static_assert (MFS_ROLLERS_PER_WHEEL >= MECANUM_ROLLERS_PER_ROW * MECANUM_ROLLER_ROWS,
                "MFS_ROLLERS_PER_WHEEL too small for roller builder");
/* Mecanum contact-patch friction anisotropy.
 *
 * A free roller is a RAIL, not an ellipse. Its bearing is free, so it rolls
 * without resistance in the direction perpendicular to its own axle: the
 * contact point can move that way and no friction is needed, so the
 * perpendicular coefficient is ZERO. Along its axle the roller cannot roll,
 * so it must slide, and that sliding is resisted by ordinary kinetic
 * friction.
 *
 * That is the whole mecanum mechanism, and it is a statement about the
 * DIRECTION of the contact force, not just its size: the contact can only
 * push along the roller axle, limited by mu_slide * N. Four wheels with
 * mirrored axles therefore produce four 45-degree force diagonals that
 * combine into forward, lateral and yaw all at once.
 *
 * Setting the perpendicular coefficient high instead (the intuitive "grip the
 * rolling direction" reading) does NOT work, and it is worth recording why:
 * Coulomb friction always opposes the contact's slip velocity, so raising
 * grip on a diagonal only shrinks the disc along that diagonal and makes the
 * wheel slip MORE, it never rotates the force onto the diagonal. Measured:
 * forward and yaw came out healthy but strafe was 0.002 m, i.e. nothing.
 * The redirection has to come from a real constraint, and the roller's free
 * bearing is that constraint.
 *
 * mu_slide is a real material number: a small steel roller skidding on its own
 * axle across FTC tile. It is deliberately not 0 (then the wheel would have no
 * lateral authority and could not be steered) and not the isotropic 0.9 (then
 * the rollers would grip sideways and it would be an ordinary wheel). */
#ifndef MECANUM_MU_ROLLER_RAIL
#define MECANUM_MU_ROLLER_RAIL 0.9f
#endif
#ifndef MECANUM_MU_ROLLER_ACROSS
/* Small but NOT zero. A real roller is a deforming steel cylinder, not an
 * ideal rail: it has edge rounding, contact-patch shear and slip, so it does
 * transmit a little force across its own axle. Exactly zero is also the
 * knife-edge of the cone, and it measured chaotically - the same build gave
 * +68.7 deg and then -97.3 deg on the isolated wheel. */
#define MECANUM_MU_ROLLER_ACROSS 0.10f
#endif
/* DESPOT-FIX (effective plate aggregate): MECANUM_MU_ROLLER_ACROSS above is
 * the SINGLE-roller across-grip (used by the parked real-roller builder).
 * The active RAIL path puts the ellipse on the hub PLATE, whose contact
 * patch spans many rollers plus rubber deformation: its effective
 * across-grip is rubber-lateral (~0.45), NOT the single-roller 0.10.
 * Using 0.10 at plate level caps forward grip at 0.14*N (ellipse minor
 * projected 45 deg) while stall delivers 74 N-equiv per wheel: permanent
 * burnout (traction cut at 11 N can never re-grip inside a 3 N cone;
 * measured odometry drift 99%). With 0.45 the forward/lateral semi-axes
 * are ~0.57*N — above the cut level so traction regulates instead of
 * sliding forever — while the rail (0.9) still dominates directionally,
 * which is what makes strafe possible at all (symmetric lock without it).
 * Two macros because they are two different physical quantities; the
 * single-roller value is untouched for the parked builder. */
#ifndef MECANUM_MU_PLATE_ACROSS
#define MECANUM_MU_PLATE_ACROSS 0.45f
#endif
#ifndef MECANUM_RAIL_SIGN
#define MECANUM_RAIL_SIGN 1
#endif
/* Vertical component of the roller axis (0 = purely horizontal). Exposed as
 * an override so the roller orientation can be swept empirically rather than
 * asserted. */
/* FIX-AUDIT-DESPOT: the duplicate copy of this block that lived below
 * MECANUM_ROLLER_ANGLE is removed; this is the single definition. */
#ifndef MFS_ROLLER_AXIS_Y
#define MFS_ROLLER_AXIS_Y 0.0f
#endif
#define MECANUM_ROLLER_ANGLE 0.7853981634f /* 45 deg, the defining dimension */
/* Roller mass is DERIVED from its own geometry and a stated material, not
 * picked as a round number. A 4 g "roller" was an untraceable magic value.
 * Steel (7850 kg/m^3) is the standard material for real mecanum rollers:
 *   V = pi * r^2 * L = pi * 0.006^2 * 0.016 = 1.8096e-6 m^3
 *   m = 7850 * 1.8096e-6 = 0.01421 kg  (14.2 g)
 * This also matters numerically: a 4 g roller against an 8 kg chassis is a
 * 2000:1 mass ratio, which the iterative solver cannot converge; 14 g is both
 * more accurate and better conditioned. */
#define MECANUM_ROLLER_DENSITY 7850.0f /* steel, kg/m^3 */
#define MECANUM_ROLLER_LENGTH (2.0f * MECANUM_ROLLER_HALF_LEN)
#define MECANUM_ROLLER_VOLUME (M_PI * MECANUM_ROLLER_RADIUS * MECANUM_ROLLER_RADIUS * MECANUM_ROLLER_LENGTH)
#define MECANUM_ROLLER_MASS (MECANUM_ROLLER_DENSITY * MECANUM_ROLLER_VOLUME)
/* Orient a body so its local +X (the cylinder axis) points along `axis`.
 * Built from the minimal rotation taking +X to the target, so a cylinder is
 * created with its axis already correct instead of being rotated afterwards.
 * quaternion layout here is (w, x, y, z) and identity is w=1 (see math3d.h). */
static vector4 rb_orient_from_axis (vector3 axis) {
    const vector3 from = {1.0f, 0.0f, 0.0f};
    float len = vector3_length (axis);
    if (!(len > 1.0e-6f)) { return vector4_identity (); }
    vector3 a = vector3_scaling (axis, 1.0f / len);
    float d = vector3_dot (from, a);
    if (d > 0.999999f) { return vector4_identity (); }
    if (d < -0.999999f) {
        /* Antiparallel: 180 deg about any axis perpendicular to +X. */
        return vector4_from_axis_with_angle ((vector3) {0.0f, 1.0f, 0.0f}, 3.14159265f);
    }
    /* Shortest-arc quaternion for rotating +X onto a: (cos(t/2), n*sin(t/2))
     * with n = (+X x a) and cos(t) = d gives the half-angle form
     * (1+d, c) which is already unit up to a scale of sqrt(2(1+d)). */
    vector3 c = vector3_cross (from, a);
    return vector4_normalisation ((vector4) {1.0f + d, c.x, c.y, c.z});
} /* MFS-STRAFE-A forensics default (1 = analytic, 0 = articulated).
 * Declared early: creation reads it. */
static int s_mecanum_analytic_default = MFS_MECANUM_ANALYTIC_DEFAULT;
/* MPE_FTC_095: chassis-centre height where the wheels just touch floor y=0 */
float ftc_robot_rest_height (void) {return WHEEL_RADIUS - WHEEL_Y_OFFSET;}
int ftc_world_setup_field (physics_world *world, float mus, float muk) {
    /* DESPOT-FIX: was `return 1` on bad args — the only `1`-on-error in the
     * tree (everyone else uses 0 ok / -1 fail, and callers test `!= 0`).
     * 1 still failed the check, but mixed conventions hide failures from
     * `rc < 0` callers. Now -1 like the rest. */
    if (!world) { return -1; }
    if (mus < 0.0f || muk < 0.0f) { return -1; }
    if (!isfinite (mus) || !isfinite (muk)) { return -1; }
    mpe_config_t *cfg = mpe_world_cfg_mut (world);
    if (cfg) {
        cfg -> world.floor_friction_s = mus;
        cfg -> world.floor_friction_k = muk;
    } world -> static_plane_enabled = true;
    world -> static_plane_body.friction_static = mus;
    world -> static_plane_body.friction_kinetic = muk;
    return 0;
}
int ftc_robot_create_with_drive (physics_world *world, ftc_robot *robot, float x, float y, float z,
                                 motor_preset_id preset, ftc_drivetrain_type drivetrain_type) {
    /* MFS_161_NULL_FIX: null-check FIRST, before any dereference */
    /* DESPOT-FIX: was `return 1` on all fail paths (only 1-on-error in tree).
 * Callers test `!= 0` so behaviour is unchanged, but -1 matches every
 * other MFS fail return and is caught by `rc < 0` checks too. */
    if ((!world) || (!robot)) { return -1; }
    memset (robot, 0, sizeof (ftc_robot));
    /* memset zeroes odom_x/z/theta and wheel_radians — no separate init needed */
    /* Traction scales start open (1.0); memset leaves 0.0 = fully cut. */
    for (int i = 0; i < FTC_MAX_WHEELS; i++) {
        robot -> wheel_traction_scale [i] = 1.0f;
    } robot -> motor_preset = preset;
    robot -> drivetrain_type = drivetrain_type;
    /* MFS-STRAFE-A: analytic lateral defaults ON for mecanum only (tank
     * keeps plain cylinders + engine friction). Read at build time below. */
    robot -> mecanum_analytic = (drivetrain_type == FTC_DRIVETRAIN_MECANUM) && (s_mecanum_analytic_default != 0);
    robot -> axle_axis_x = 1.0f; /* axles point along X (left-right) */
    robot -> axle_axis_y = 0.0f;
    robot -> axle_axis_z = 0.0f;
    battery_init (&robot -> battery);
    /* FLEET PARTIAL-SPAWN UNWIND: bodies form an append-only pool with no
     * removal API, and ftc_robot_create_with_drive can fail part way through
     * (e.g. the joint table is full at wheel 3). Previously every one of
     * those `return 1` paths abandoned the chassis, every wheel already
     * created and every joint already added, all of them still live in the
     * world and still colliding: ftc_fleet_spawn then returned -1 without
     * the robot ever entering the fleet, so a transient failure (one full
     * joint table) permanently polluted the world with an invisible,
     * un-derivable robot. Record the pool watermark and unwind to it.
     * This is sound because the only body-adding calls below are appends
     * and nothing between them can add a body on our behalf. */
    const int body_watermark = world -> body_count;
    /* FIX-AUDIT-DESPOT (CRITICAL unwind bug): joints_made used to interleave
     * wheel+roller joint counts but the fail path removed
     * wheel_joints[0..joints_made) — wrong slots (roller joints never
     * removed, uninitialised wheel slots treated as joints). Every
     * successfully created joint index is recorded here in creation order;
     * the fail path removes exactly these. DESPOT-FIX: 80 covers the true
     * maximum 8 wheels + 8*8=64 roller joints = 72 with margin (a 4-wheel
     * mecanum build makes 4+32=36); creation bails out rather than
     * overflow. The old 64 assumed 16 rollers/wheel and overflowed an
     * 8-wheel build. */
    int created_joints [80];
    int ncreated = 0;
    /* FIX-AUDIT-DESPOT: memset(robot,0) above leaves joint slots at 0, which
     * the old `>= 0` fail-path check mistook for live joint 0. Poison all
     * joint slots to -1 before creation so "not created" is unambiguous. */
    memset (robot -> wheel_joints, 0xFF, sizeof (robot -> wheel_joints));
    memset (robot -> roller_joints, 0xFF, sizeof (robot -> roller_joints));
    /* Chassis: a box at the given position */
    robot -> chassis_body = physics_world_add_cube (
        world, (vector3) {x, y, z}, (vector3) {CHASSIS_HALF_X, CHASSIS_HALF_Y, CHASSIS_HALF_Z}, CHASSIS_MASS);
    if (robot -> chassis_body < 0) { goto fail; }
    uint32_t chassis_id = world -> bodies [robot -> chassis_body].object_id;
    /* 4 wheels at corners.
     * DESPOT-2026-10-20 (label truth): MFS forward is +Z — the contract
     * is enforced by the suite gate (tests/mfs_suite_a.c "Forward must
     * drive +Z", fwd.vz > 0.45). Indices 0,1 sit at z − 0.173 (the
     * -Z end) and are therefore the BACK wheels; 2,3 are front. The old
     * comments labelled them front → the mixer-side "front" naming and
     * the registry nose offset pointed at the REAR nose. Comment-only
     * relabel: indices stay put (friction/motor channel mapping below is
     * ride-height-tuned on the existing arrangement). */
    float wheel_positions [4][3] = {
        {x - WHEEL_OFFSET_X, y + WHEEL_Y_OFFSET, z - WHEEL_OFFSET_Z}, /* back-left (0) */
        {x + WHEEL_OFFSET_X, y + WHEEL_Y_OFFSET, z - WHEEL_OFFSET_Z}, /* back-right (1) */
        {x - WHEEL_OFFSET_X, y + WHEEL_Y_OFFSET, z + WHEEL_OFFSET_Z}, /* front-left (2) */
        {x + WHEEL_OFFSET_X, y + WHEEL_Y_OFFSET, z + WHEEL_OFFSET_Z}, /* front-right (3) */
    };
    robot -> wheel_count = 4;
    for (int i = 0; i < robot -> wheel_count; i++) {
        /* The HUB is the rigid plate the rollers bolt to. Its collision
         * radius is the plate radius, NOT the 0.050 m outer envelope: on a
         * real mecanum wheel the rollers stand proud of the plate, so the
         * plate never reaches the ground. Giving the hub the envelope radius
         * (as this used to) made the plate itself the contact body, which is
         * exactly the "wheel is a cylinder" simplification that has no
         * lateral force at all. Tank wheels keep the full radius - there the
         * tyre IS the contact body. */
        const bool wheel_is_mecanum_w = (drivetrain_type == FTC_DRIVETRAIN_MECANUM);
        /* Both drivetrains contact the ground at the full running radius:
         * for tank that is the tyre, for mecanum the outer surface of the
         * rollers (pitch radius + roller radius = WHEEL_RADIUS numerically, but the
         * sum records the provenance: change the roller and the radius
         * follows); tank contacts on the tyre, i.e. WHEEL_RADIUS.
         * DESPOT-FIX: under MECANUM_USE_RAIL_CONTACT no roller bodies are
         * built, so the hub plate itself must reach the floor: plate radius
         * is WHEEL_RADIUS there (a 44 mm plate would hover 6 mm and the
         * robot would hang off its joints). Rail model → full-radius plate;
         * real-roller model → recessed plate inside the roller ring. */
#if defined(MECANUM_USE_RAIL_CONTACT)
        const float hub_radius = WHEEL_RADIUS;
#else
        /* MFS-STRAFE-A: analytic mode contacts the floor on the hub
         * directly (full running radius, no roller bodies), so the plate
         * is the contact body. Articulated mode recesses it inside the
         * roller ring (DESPOT-FIX, kept: the pitch-radius plate (44 mm)
         * sat exactly on the roller-center circle, half-burying every
         * roller so it ground the plate with 0.9 rubber friction on top
         * of its pin joint — measured chassis jacked +14 mm, 0.42 rad yaw
         * in straight drive, judder. With a 30 mm plate the clearance is
         * 44-30-6 = 8 mm: the only hub-ground path is through rollers on
         * their bearings, as the geometry comment above specifies). */
        const float hub_radius =
            (wheel_is_mecanum_w && !robot -> mecanum_analytic) ? MECANUM_HUB_PLATE_RADIUS : WHEEL_RADIUS;
#endif
        /* Running-surface radius, DERIVED per drivetrain (FIX-AUDIT-DESPOT):
         * mecanum contacts the ground on the roller envelope
         * (pitch radius + roller radius == WHEEL_RADIUS numerically, but the
         * sum records the provenance: change the roller and the radius
         * follows); tank contacts on the tyre, i.e. WHEEL_RADIUS. */
        robot -> wheel_effective_radius [i] =
            wheel_is_mecanum_w ? (MECANUM_ROLLER_PITCH_RADIUS + MECANUM_ROLLER_RADIUS) : WHEEL_RADIUS;
        robot -> wheel_bodies [i] =
            physics_world_add_cylinder (world, hub_radius, WHEEL_HALF_WIDTH, WHEEL_MASS,
                                        (vector3) {wheel_positions [i][0], wheel_positions [i][1], wheel_positions [i][2]});
        if (robot -> wheel_bodies [i] < 0) { goto fail; }
        /* Grippy rubber on tile (was engine defaults ~0.3/0.2: glassy).
         * Contact mu = min(wheel, floor); the drivetrain budgets against
         * these same wheel materials (see drivetrain_update).
         * MFS-STRAFE-A: analytic mode zeroes hub friction (the analytic
         * roller force in drivetrain_update is then the SOLE tangential
         * model — one contact force, never double-counted past the cone).
         * Normal impulse is unaffected (friction 0 still collides).
         * DESPOT-2026-10-04 (idle-tire switch): the zero is now COMMAND-
         * GATED below (see the idle block after the motor setup): driven
         * wheels keep analytic-lateral-only (strafe-validated behaviour
         * untouched); uncommanded wheels get real 0.9/0.7 engine friction.
         * Without this, nothing coupled wheel spin to chassis translation
         * longitudinally at idle — uncommanded wheels held ±25 rad/s and
         * the vehicle glided ~60 s with brake + rolling resistance both
         * engaged. Initial state here is driven-mode (zeroed); the
         * per-tick switch below owns it afterwards. */
        if (wheel_is_mecanum_w && robot -> mecanum_analytic) {
            world -> bodies [robot -> wheel_bodies [i]].friction_static = 0.0f;
            world -> bodies [robot -> wheel_bodies [i]].friction_kinetic = 0.0f;
        } else {
            world -> bodies [robot -> wheel_bodies [i]].friction_static = 0.9f;
            world -> bodies [robot -> wheel_bodies [i]].friction_kinetic = 0.7f;
        } world -> bodies [robot -> wheel_bodies [i]].restitution = 0.0f;
        uint32_t wheel_id = world -> bodies [robot -> wheel_bodies [i]].object_id;
        /* Revolute joint: chassis (body_a) to wheel (body_b), axle along X.
         * Anchor sits WHEEL_PRELOAD below exact touch (see above). */
        vector3 anchor_on_chassis = {wheel_positions [i][0] - x, WHEEL_Y_OFFSET - WHEEL_PRELOAD,
                                     wheel_positions [i][2] - z};
        vector3 anchor_on_wheel = {0.0f, 0.0f, 0.0f}; /* wheel centre */
        vector3 axle_axis = {robot -> axle_axis_x, robot -> axle_axis_y, robot -> axle_axis_z};
        robot -> wheel_joints [i] =
            constraint_add_revolute (world, chassis_id, wheel_id, anchor_on_chassis, anchor_on_wheel, axle_axis);
        if (robot -> wheel_joints [i] < 0) { goto fail; }
        if (ncreated < (int) (sizeof (created_joints) / sizeof (created_joints [0]))) { created_joints [ncreated++] = robot -> wheel_joints [i]; } else {
            goto fail; /* joint untrackable: unwind rather than leak */
        }
        /* MFS_PORT_V15S: roller geometry is robot-local state now (the
         * parked rigidbody is_mecanum/roller_angle_rad fields are gone
         * from the core). Standard layout: FL +45°, FR -45°, BL -45°,
         * BR +45°. Tank robots get 0/false (plain cylinders). */
        float roller_angle = 0.0f;
        bool is_mecanum = false;
        if (robot -> drivetrain_type == FTC_DRIVETRAIN_MECANUM) {
            is_mecanum = true;
            /* M10 GENERALIZATION: was an if/else-if chain hard-coded to
             * i == 0..3, so any 5th+ wheel silently got 0 rad (a plain
             * cylinder inside a mecanum chassis). The X pattern is
             * "mirrored across left/right AND front/back". DESPOT-2026-10-20
             * (label truth, no index changes: forward is +Z per the suite
             * gate, so end labels follow the wheel placement above):
             *   side       = +1 (left wheels 0,2), -1 (right wheels 1,3)
             *   end        = i<2 ? +1 (z<0 END = BACK), -1 (z>0 END = FRONT)
             * which reproduces the original +45, -45, -45, +45 for i=0..3
             * and gives every additional wheel a defined, matching roller angle. */
            float side = (i % 2 == 0) ? 1.0f : -1.0f;
            float front_back = (i < 2) ? 1.0f : -1.0f; /* name kept: 0,1 = the -Z end */
            roller_angle = 0.785398f * side * front_back;
        } robot -> wheel_roller_angle [i] = roller_angle;
        robot -> wheel_is_mecanum [i] = is_mecanum;
        /* Set up motor for this wheel */
        motor_preset_apply (&robot -> wheel_motors [i], preset);
        /* --- Mecanum contact: wheel-level anisotropic Coulomb friction ---
         * The 64-real-roller model (16 free-bearing roller bodies per wheel)
         * was built first and measured. It does not work in this engine, and
         * the reason is structural rather than geometric: a driven roller
         * must satisfy a no-slip constraint that couples ground contact ->
         * roller spin -> revolute bearing -> hub -> revolute bearing ->
         * chassis. That is a 5-link constraint chain per roller, 64 of them,
         * resolved by a Gauss-Seidel solver in 128 iterations. The lateral
         * component simply never converges: an axis sweep (roller axis from
         * horizontal through vertical, 6 positions) gave strafe of
         * 0.002-0.014 m against a >0.3 m requirement, while forward stayed
         * healthy at 0.6-0.7 m. Geometry is not the variable; solver
         * conditioning is.
         *
         * So the rollers are modelled by their AGGREGATE effect on the
         * contact patch, which is what a continuum wheel model does and what
         * the engine's anisotropic Coulomb cone already exists to express.
         *
         * Why this is physics and not another injected force:
         *   - It is a CONTACT constraint on the real wheel body against the
         *     real floor, carrying the real normal force. It is not a
         *     force added to the chassis, so it cannot push the robot
         *     sideways without the wheels being in contact.
         *   - It is clamped to a Coulomb ELLIPSE whose semi-axes are real
         *     friction coefficients. The old hack applied
         *     sin(45)*sum(torque)/radius straight to the chassis, which had
         *     no normal force and no cone, and is why strafe ran 4.3x over
         *     the ceiling. Here the lateral force is bounded by
         *     mu_lateral * N by construction.
         *   - mu_along/mu_across are the roller's real friction anisotropy:
         *     a free roller cannot slide freely, but it also cannot transmit
         *     force along its own axle without slipping, which is precisely
         *     what limits the wheel's lateral grip. The ratio is the roller
         *     geometry's doing, not a tuned gain.
         *
         * The wheel therefore contacts the ground at the roller's OUTER
         * surface (pitch radius + roller radius = WHEEL_RADIUS), which is
         * the same running radius a tyre would have, so the hub reaching the
         * floor is the honest envelope rather than a shortcut. */
        robot -> roller_count [i] = 0;
#if defined(MECANUM_USE_RAIL_CONTACT)
        if (is_mecanum) {
            /* Wheel-level RAIL contact: the free rollers are collapsed into the
             * aggregate they physically are - a contact patch that transmits
             * force ALONG each roller's axle and nothing across it. The
             * engine's anisotropic Coulomb cone expresses exactly that: an
             * ellipse whose across-axis semi-axis is 0 is a line. */
            const float sgn0 = (roller_angle >= 0.0f) ? 1.0f : -1.0f;
            const float sgn = sgn0 * (float) MECANUM_RAIL_SIGN;
            /* DESPOT-FIX: the old code used a hardcoded sgn for X only,
             * leaving Z always positive. The rail axis IS the roller axle
             * direction: X = sin(θ), Z = cos(θ). Angle is measured from +Z. */
            const vector3 rail_axis = {sinf (roller_angle), 0.0f, cosf (roller_angle)};
            /* The rail belongs to the WHEEL MOUNT, not to the spinning hub, so
             * the axis is given in the chassis frame. A hub-local axis would
             * sweep around with the wheel and leave the contact with no fixed
             * direction at all. */
            rigidbody_set_friction_anisotropic_in_frame (&world -> bodies [robot -> wheel_bodies [i]], chassis_id, rail_axis,
                                                         MECANUM_MU_ROLLER_RAIL, MECANUM_MU_PLATE_ACROSS);
        }
#else
        /* MFS-STRAFE-A: analytic mode builds NO roller bodies/joints (the
         * roller geometry survives analytically in wheel_roller_angle +
         * the drivetrain lateral force). Articulated mode below is kept
         * for forensics (ftc_robot_set_mecanum_analytic(robot, 0)). */
        if (is_mecanum && !robot -> mecanum_analytic) {
            /* Real free rollers on real free bearings.
             *
             * Each roller is a genuine body, a genuine cylinder, joined to the
             * hub by a genuine revolute constraint whose axis IS the roller's
             * axle. Nothing about the lateral force is written down anywhere:
             * the roller spins because the hub drags it, the contact friction
             * acting across the roller axle is what the roller cannot
             * transmit, and the redirection falls out of the two constraints.
             *
             * Geometry: the axle is along X, so the rim lies in the Y-Z plane
             * and roller k sits at rim angle phi. The roller's own axle is
             * HORIZONTAL (in the ground plane) at 45 deg to the wheel's
             * rolling direction - which is the defining dimension of a
             * mecanum wheel and is also what makes the roller perpendicular
             * to the radial direction at the contact, so it is geometrically
             * free to spin there. */
            const float sgn0 = (roller_angle >= 0.0f) ? 1.0f : -1.0f;
            (void) sgn0; /* sign carried by roller_axis below (X = sin); kept for readability */
            /* DESPOT-FIX: the old code used a hardcoded sgn for X only,
             * leaving Z always positive. The roller axis must rotate with
             * the actual roller_angle in the XZ plane. Angle is measured
             * from +Z (forward): X = sin(θ), Z = cos(θ). */
            const vector3 roller_axis = {sinf (roller_angle), 0.0f, cosf (roller_angle)};
            const int n_rollers = MECANUM_ROLLERS_PER_ROW * MECANUM_ROLLER_ROWS;
            int roller_count = 0;
            const vector3 wc = {wheel_positions [i][0], wheel_positions [i][1], wheel_positions [i][2]};
            const uint32_t wheel_id_w = world -> bodies [robot -> wheel_bodies [i]].object_id;
            if (n_rollers > MFS_ROLLERS_PER_WHEEL) { goto fail; }
            for (int k = 0; k < n_rollers; k++) {
                const int row = k / MECANUM_ROLLERS_PER_ROW;
                const int rim = k % MECANUM_ROLLERS_PER_ROW;
                /* Stagger the two rows along the axle, as real wheels are. */
                const float row_x =
                    (MECANUM_ROLLER_ROWS == 1) ? 0.0f : ((row & 1) ? MECANUM_ROLLER_ROW_X : -MECANUM_ROLLER_ROW_X);
                /* DESPOT-FIX: phi = 180° (π rad) puts roller 0 at the BOTTOM (0,-R,0).
                 * phi = 0 is top (+Y), π/2 is front (+Z), π is bottom (-Y),
                 * -π/2 is back (-Z). The old code used -90° which placed
                 * rollers at the BACK, not the bottom — they never touched
                 * the ground. */
                const float phi = (float) (3.14159265358979f +
                                           2.0 * 3.14159265358979 * (double) rim / (double) MECANUM_ROLLERS_PER_ROW);
                const vector3 offset = {row_x, MECANUM_ROLLER_PITCH_RADIUS * cosf (phi),
                                        MECANUM_ROLLER_PITCH_RADIUS * sinf (phi)};
                const vector3 rp = vector3_addition (wc, offset);
                const int rb = physics_world_add_cylinder (world, MECANUM_ROLLER_RADIUS, MECANUM_ROLLER_HALF_LEN,
                                                           MECANUM_ROLLER_MASS, rp);
                if (rb < 0) { goto fail; }
                /* Same rubber-on-tile material as the hub, so the contact mu
                 * the engine reduces over is the one the drivetrain budgets. */
                world -> bodies [rb].friction_static = 0.9f;
                world -> bodies [rb].friction_kinetic = 0.7f;
                world -> bodies [rb].restitution = 0.0f;
                /* The roller is what decouples hub spin from contact-force
                 * direction, so the anisotropy belongs on the ROLLER, not on
                 * the hub. A contact modelled on the hub cannot do this job:
                 * a rail force there also torques the hub about its own axle
                 * and stalls it (measured: hub_w = 0 with mu_across = 0), so
                 * the wheel either spins or steers, never both. On the roller,
                 * a rail along its own axle lets it spin freely about that axle
                 * - the force has no moment about the roller's own spin axis -
                 * while the contact still transmits only along that axle. That
                 * is the definition of a free roller, and it is what makes the
                 * four mirrored rails combine into omnidirectional motion.
                 *
                 * The roller's local +X IS its axle (set by rb_orient_from_axis
                 * below), and spinning about X leaves that axis invariant, so
                 * the self frame is stable here - no reference body needed. */
                /* DESPOT-FIX: rollers stay ISOTROPIC (0.9/0.7 set above).
                 * The roller-level anisotropic cap (0.9 along / 0.10 across
                 * its axle) limited across-force to 0.10*N, but a rolling
                 * roller transmits across-force through STATIC grip (it
                 * rolls, not slides) — the 0.10 cap strangled the very
                 * rolling accommodation the free bearing exists to provide.
                 * Directionality lives in the bearing constraint, not in
                 * friction coefficients. Call kept (compiled out) so the
                 * experiment can be re-run by flipping the 0 below. */
#if 0 /* roller anisotropy: parked, see above */
                rigidbody_set_friction_anisotropic (&world -> bodies [rb], (vector3) {1.0f, 0.0f, 0.0f},
                                                   MECANUM_MU_ROLLER_RAIL, MECANUM_MU_ROLLER_ACROSS);
#endif
                /* physics_world_add_cylinder always builds the axis along
                 * local +X, so the roller's own axis has to be turned to the
                 * rail direction or its contact patch is a disc, not a
                 * cylinder lying across the rail. */
                world -> bodies [rb].orientation = rb_orient_from_axis (roller_axis);
                robot -> roller_bodies [i][k] = rb;
                const uint32_t roller_id = world -> bodies [rb].object_id;
                const int rj = constraint_add_revolute (world, wheel_id_w, roller_id, offset,
                                                        (vector3) {0.0f, 0.0f, 0.0f}, roller_axis);
                if (rj < 0) { goto fail; }
                robot -> roller_joints [i][k] = rj;
                if (ncreated < (int) (sizeof (created_joints) / sizeof (created_joints [0]))) { created_joints [ncreated++] = rj; } else {
                    goto fail; /* joint untrackable: unwind rather than leak */
                } roller_count++;
            } robot -> roller_count [i] = roller_count;
        }
#endif
    } return 0;
    fail:
    /* Release exactly the joints this call created (creation order), then
     * rewind the append-only body pool. constraint_remove deactivates by
     * index and is order-independent here; the pool rewind needs the
     * revision bump so any id->index cache built from the abandoned bodies
     * is discarded.
     * FIX-AUDIT-DESPOT: was `wheel_joints[0..joints_made)` where joints_made
     * interleaved wheel+roller counts — roller joints leaked and stale
     * wheel slots (0 from memset) removed joint 0. */
    for (int i = 0; i < ncreated; i++) {
        constraint_remove (world, created_joints [i]);
    }
    for (int i = 0; i < FTC_MAX_WHEELS; i++) {
        robot -> wheel_joints [i] = -1;
    } memset (robot -> roller_joints, 0xFF, sizeof (robot -> roller_joints));
    if (world -> body_count > body_watermark) {
        world -> body_count = body_watermark;
        physics_world_bump_revision (world);
    }
    /* DESPOT-2026-10-02 (programming: stale indices survived the unwind).
     * This path re-poisoned wheel_joints and roller_joints but left
     * wheel_bodies holding whatever partial creation had written. Those
     * indices now point at bodies at/below the rewound watermark — i.e. at
     * whatever ELSE owns those slots after the rewind, or out of range if
     * the pool shrank. A caller that inspected the half-built robot after a
     * -1 return (debug print, retry loop, a fleet that logs and continues)
     * would read another robot's wheel as its own. Poison the body indices
     * in the same breath as the joint indices so every accessor in the
     * struct agrees that the robot does not exist. */
    for (int i = 0; i < FTC_MAX_WHEELS; i++) {
        robot -> wheel_bodies [i] = -1;
    } memset (robot -> roller_bodies, 0xFF, sizeof (robot -> roller_bodies));
    for (int i = 0; i < FTC_MAX_WHEELS; i++) {
        robot -> roller_count [i] = 0;
    } robot -> chassis_body = -1;
    robot -> wheel_count = 0;
    return -1;
}
int ftc_robot_create (physics_world *world, ftc_robot *robot, float x, float y, float z, motor_preset_id preset) {return ftc_robot_create_with_drive (world, robot, x, y, z, preset, FTC_DRIVETRAIN_MECANUM);}

/* MIG WP5 5.1: build one FTC robot as a single object_composite body
 * (chassis + 4 wheel parts + ballast part) instead of chassis + separate
 * wheel bodies + revolute joints. Wheel parts are identity-oriented discs
 * authored in WORLD coordinates; physics_world_add_composite composes
 * mass/COM/inertia, re-anchors to the COM frame, and stores a contiguous
 * pool slice — wheel offsets are read back from the pool's
 * local_position (COM-relative) rather than re-derived here.
 * Motor drive runs through ftc_robot_drive_composite on the explicit
 * composite_wheel_spin[] state; no torque is applied to the composite
 * body directly (see the tick header below). The tire friction pair is
 * stamped on the composite BODY: the contact solver reads body-level
 * friction for composite contacts (collision_solver min(a,b)), and the
 * per-part pool entries are kept in sync for per-part consumers.
 *
 * Returns 0 on success, -1 on failure (world NULL, robot NULL, compose
 * rejected, over-cap). On failure the robot is left in a poisoned state
 * (chassis_body = -1, is_composite = false) matching the child-body
 * fail-path contract. */
int mfs_robot_build_composite (physics_world *world, ftc_robot *robot, float x, float y, float z,
                               motor_preset_id preset) {
    if ((!world) || (!robot)) { return -1; }
    memset (robot, 0, sizeof (*robot));
    for (int i = 0; i < FTC_MAX_WHEELS; i++) {
        robot -> wheel_traction_scale [i] = 1.0f;
    } robot -> motor_preset = preset;
    robot -> drivetrain_type = FTC_DRIVETRAIN_MECANUM;
    robot -> axle_axis_x = 1.0f;
    robot -> axle_axis_y = 0.0f;
    robot -> axle_axis_z = 0.0f;
    battery_init (&robot -> battery);

    /* Build the assembly in WORLD coordinates at the caller's spawn point
     * (x,y,z) = chassis origin. physics_world_add_composite rebases the
     * body to its COM, so the spawn point must be baked into the part
     * positions: authoring them assembly-local (the old behaviour) placed
     * the COM at the assembly origin and born the robot half-buried in
     * whatever floor was below (0,0,0). wheel_local_pos keeps the
     * chassis-origin-relative offsets for documentation; the drive tick
     * reads the engine's COM-relative part records instead. */
    mig_part parts [6];
    int nparts = 0;

    /* Part 0: chassis cube at the spawn point. */
    parts [nparts++] = (mig_part){
        .type = mig_part_cube,
        .half_extensions = {CHASSIS_HALF_X, CHASSIS_HALF_Y, CHASSIS_HALF_Z},
        .position = {x, y, z},
        .orientation = {1.0f, 0.0f, 0.0f, 0.0f},
        .mass_mode = mig_mass_mode_explicit,
        .mass = CHASSIS_MASS,
    };

    /* Parts 1-4: wheel cylinders at corner positions (assembly frame,
     * relative to (x,y,z)). Cylinder axle is local X (MPE_FTC_090) and the
     * child-body wheels also carry their axle along their local X, which at
     * spawn is world X: the part orientation must therefore be IDENTITY.
     * The old 90-deg-about-Z rotation ({hsq,0,hsq,0}) pointed the axle along
     * world Y, i.e. the wheel discs lay flat in the floor plane — geometric
     * discs, not rolling wheels (collision found the flat face, the run
     * radius was meaningless). Identity keeps part local X = assembly X, so
     * the wheel parts roll about the same axis as the child-body wheels and
     * the drive tick can rotate the axle with the body orientation. */
    float wheel_positions [4][3] = {
        {x - WHEEL_OFFSET_X, y + WHEEL_Y_OFFSET, z - WHEEL_OFFSET_Z}, /* back-left (0) */
        {x + WHEEL_OFFSET_X, y + WHEEL_Y_OFFSET, z - WHEEL_OFFSET_Z}, /* back-right (1) */
        {x - WHEEL_OFFSET_X, y + WHEEL_Y_OFFSET, z + WHEEL_OFFSET_Z}, /* front-left (2) */
        {x + WHEEL_OFFSET_X, y + WHEEL_Y_OFFSET, z + WHEEL_OFFSET_Z}, /* front-right (3) */
    };
    robot -> wheel_count = 4;
    for (int i = 0; i < 4; i++) {
        robot -> wheel_local_pos [i] = (vector3){
            wheel_positions [i][0] - x,
            wheel_positions [i][1] - y,
            wheel_positions [i][2] - z
        };
        /* No per-wheel bodies in composite mode: downstream guards key on
         * -1 (zero would silently alias body 0). */
        robot -> wheel_bodies [i] = -1;
        robot -> wheel_joints [i] = -1;
        parts [nparts++] = (mig_part){
            .type = mig_part_cylinder,
            .radius = WHEEL_RADIUS,
            .cylinder_half_length = WHEEL_HALF_WIDTH,
            .position = {wheel_positions [i][0], wheel_positions [i][1], wheel_positions [i][2]},
            .orientation = {1.0f, 0.0f, 0.0f, 0.0f}, /* axle along assembly X, like the child wheels */
            .mass_mode = mig_mass_mode_explicit,
            .mass = WHEEL_MASS,
        };
    }

    /* Part 5: ballast (battery) below chassis, honest inertia. */
    parts [nparts++] = (mig_part){
        .type = mig_part_cube,
        .half_extensions = {0.05f, 0.05f, 0.05f},
        .position = {x, y - 0.1f, z},
        .orientation = {1.0f, 0.0f, 0.0f, 0.0f},
        .mass_mode = mig_mass_mode_explicit,
        .mass = 1.0f,
    };

    int body_idx = physics_world_add_composite (world, parts, nparts);
    if (body_idx < 0) {
        robot -> chassis_body = -1;
        robot -> is_composite = false;
        return -1;
    }

    rigidbody *rb = &world -> bodies [body_idx];
    robot -> chassis_body = body_idx;
    robot -> composite_body = body_idx;
    robot -> is_composite = true;
    /* Drivetrain geometry/state, mirrored from the child-body build so the
     * drive tick and odometry run the same laws:
     * - running radius: mecanum contacts the floor on the roller envelope
     *   (pitch radius + roller radius == WHEEL_RADIUS numerically; the sum
     *   records provenance, same as the child);
     * - roller angles by index (0,1 = the -Z end, 2,3 = the +Z end), the
     *   child's exact formula: side = +1 even / -1 odd, end = +1 for
     *   i < 2, angle = 45deg * side * end;
     * - mecanum_analytic: the analytic roller-closure path is the sole
     *   tangential model when driven (hub friction zeroed then), exactly
     *   like the child. */
    robot -> mecanum_analytic = true;
    for (int i = 0; i < 4 && i < robot -> wheel_count; i++) {
        /* Same motor setup as the child build (kv/kt/gear/limits): without
         * it the motors stay zeroed and produce no torque at all. */
        motor_preset_apply (&robot -> wheel_motors [i], preset);
        robot -> wheel_effective_radius [i] = MECANUM_ROLLER_PITCH_RADIUS + MECANUM_ROLLER_RADIUS;
        float side = (i % 2 == 0) ? 1.0f : -1.0f;
        float front_back = (i < 2) ? 1.0f : -1.0f;
        robot -> wheel_roller_angle [i] = 0.785398f * side * front_back;
        robot -> wheel_is_mecanum [i] = true;
    }

    /* Set per-part friction on the composite part pool entries.
     * Wheel parts (1-4): grippy rubber (0.9/0.7) — this is the IDLE-tire
     * state at spawn, matching the child (whose analytic build also spawns
     * idle: hub friction 0.9/0.7 until first driven tick). The drive tick
     * owns the mode from there: driven parts drop to 0/0 (the analytic
     * closure is then the sole tangential model) and idle parts return to
     * 0.9/0.7 engine friction, the same switch the child applies to its
     * hub bodies. Chassis (0) and ballast (5): isotropic defaults already
     * stamped by add_composite from body_defaults; leave them. */
    for (int i = 1; i <= 4; i++) {
        long slot = (long) rb -> part_base + (long) i;
        if (slot >= 0 && slot < (long) world -> composite_part_count) {
            composite_part *cp = &world -> composite_parts [slot];
            cp -> friction_static = 0.9f;
            cp -> friction_kinetic = 0.7f;
            cp -> restitution = 0.0f;
        }
    }

    return 0;
}

/* Yaw-rate tracking (DESPOT-2026-11-07). The old handling aid was a damper
 * that only woke above 3.0 rad/s and a governor that only cut motor torque
 * above the same band; measured sustained rotate went 7.13 -> 8.03 rad/s
 * after the tire closure fix and was still climbing. A damper alone cannot
 * fix that: the wheels end up UNDER the yaw demand, so the roller force feeds
 * the spin instead of opposing it. This is a rate target instead:
 *   - recover the driver's rotate component from the four wheel commands
 *     (exact mixer inverse: (FR+BR-FL-BL)/4),
 *   - map it to a target yaw rate (±MFS_YAW_RATE_MAX; rotate+ drives -yaw
 *     by the plant convention pinned in drive_directions),
 *   - apply a proportional yaw moment, delivered through the wheels as a
 *     mirrored differential torque (zero net planar force), positive yaw =
 *     even wheels +, odd wheels -.
 * At target the correction is zero; above it the robot is actively braked;
 * with the rotate stick centred the target is zero, so a translational
 * command now bleeds off residual spin instead of preserving it. This is
 * what makes "once it starts spinning" recoverable without dropping every
 * stick. The moment is capped well inside the tire cone (12 N.m -> 0.75 N.m
 * per wheel -> ~15 N/wheel vs the ~19.4 N per-wheel analytic cone; with the
 * arm derived from the real stance, the cap is the moment that actually
 * reaches the floor). Mecanum
 * only: tank pivot is a steel-tyre differential that already has full engine
 * hub friction and a calibrated response; the controller is applied only
 * where the analytic roller contact under-damps yaw (see the gate below). */
/* 3.2 (was 4.5): measured sustained-yaw equilibrium under the
 * 2026-12-21 gated coupled closure sits at 1.8-2.2 rad/s; a 4.5 target
 * overdrives wheels into overspeed slip (odometry over-read). The
 * per-preset ceiling derivation below still applies (26.9: 2.65). */
#define MFS_YAW_RATE_MAX 3.2f
#define MFS_YAW_RATE_KP 6.0f
#define MFS_YAW_MOMENT_MAX 12.0f
/* DESPOT-2026-12-20 [MECANUM-PIVOT bound]: the universal yaw-rate target
 * sat ABOVE the 26.9:1 kinematic ceiling (free wheel 23.35 rad/s x
 * r 0.05 / arm 0.44 = 2.65 rad/s), so full-stick rotate equilibrated at
 * -5.08 rad/s demanding yaw the wheels cannot kinematically produce
 * (probe: wheels near-zero spin in steady pivot — scrubbing, not
 * rolling; that part is the open tire defect, KNOWN_FAILURES
 * MECANUM-PIVOT). The target now saturates at the per-preset ceiling
 * derived from the motor's own free_speed_rad_s and the real stance:
 * no target the tire could ever honor is requested. (2026-12-21: the
 * gated coupled closure in drivetrain.c resolved the underlying
 * scrub state — wheels roll in a pivot, odometry tracks — so this
 * bound is now a backstop, and the universal cap dropped to 3.2 per
 * the measured equilibrium above. See KNOWN_FAILURES MECANUM-PIVOT.) */
static float mfs_yaw_rate_target_max (const ftc_robot *robot, float r_run) {
    float cap = MFS_YAW_RATE_MAX;
    if (robot && robot -> wheel_count > 0) {
        float wf = fabsf (robot -> wheel_motors [0].free_speed_rad_s);
        float arm = WHEEL_OFFSET_X + WHEEL_OFFSET_Z;
        if (isfinite (wf) && wf > 0.0f && isfinite (r_run) && r_run > 0.0f && arm > 0.0f) {
            float ceiling = wf * r_run / arm;
            if (ceiling < cap) { cap = ceiling; }
        }
    }
    return cap;
}
/* FIX-AUDIT 2026-11-09 [STALE-YAW-ARM]: was 0.24f — the pre-2026-10-12
 * wheel stance. The chiral wheel torques become roll-direction contact
 * forces whose yaw arm is the wheel x-offset ONLY, so a hardcoded 0.24
 * against the current WHEEL_OFFSET_X 0.20 delivered 0.20/0.24 = 0.833x of
 * the commanded moment (the 12 N.m cap actually delivered 10). Derive the
 * arm from the single-source-of-truth geometry (robot.h) so the two can
 * never drift apart again. */
#define MFS_YAW_MOMENT_ARM WHEEL_OFFSET_X
/* MIG WP5 5.1 composite drive — rewritten (composite parity fix):
 * the old body read wheel_motors[].output_torque, which nothing ever wrote
 * on the composite branch (motor_update/motor_update_load run only in the
 * child-body loop), so the composite drive force was identically zero. And
 * a zero-torque fix was not the only defect: wheels welded into one rigid
 * body have no per-wheel spin DOF, so torque cannot map to ground force by
 * F = tau/r at all — the slip closure that regulates real traction needs a
 * wheel speed to compare against the rolling demand.
 *
 * What runs now is the child-body per-wheel pipeline carried on an explicit
 * spin state (composite_wheel_spin[i], axle inertia 1/2*m*r^2 — the engine's
 * documented cylinder-about-axle formula, part mass WHEEL_MASS, running
 * radius from the roller envelope), stage by stage identical to the child:
 *
 *   1. Idle-tire hysteresis (engage < 0.03 command, release > 0.08) — the
 *      child's state machine; the engaged bit persists in
 *      composite_idle_tires because the child persists its mode in the hub
 *      friction fields and the composite has no hub bodies. Driven parts
 *      drop to 0/0 friction in the part pool (the analytic closure is then
 *      the sole tangential model — never double-counted past the cone);
 *      idle parts return to 0.9/0.7 engine friction.
 *   2. Per wheel: motor_observe (Q-filtered disturbance observer) ->
 *      traction-cut state machine (slam > 4 rad/s overspeed, recover < 2,
 *      20-tick probe, release below 2 rad/s) -> motor_update at idle /
 *      motor_update_load driven (implicit-Euler electrical solve) ->
 *      traction scale x yaw governor -> chiral yaw-rate correction ->
 *      0.6 N.m/tick slew (driven only) -> free-speed diode at
 *      w_free(V) = Vterm/(kv*gear) * 1.155 -> idle brake (half
 *      stop-in-tick) -> floor-budget brake cap (MU * N_share * r).
 *   3. Driven + grounded: the mecanum impulse closure from
 *      drivetrain_mecanum_analytic, applied to the composite body at the
 *      contact patch: v_slip = (v_patch . a) + dv_a_motor along the roller
 *      axis a (dv_a_motor from this tick's shaped motor torque), one-tick
 *      zero-slip impulse J = m_eff * |v_slip| capped at MU * N_share, with
 *      m_eff = 1/(1/m_share + r^2/I_spin) — the series mass of the
 *      composite translation chain and the wheel spin state.
 *   4. The patch force reacts on the spin state about the axle
 *      (tau = ((0,-r,0) x F) . axle), so the closure drives the spin to
 *      rolling speed exactly as engine contact friction drives a child
 *      wheel; rolling resistance (C_rr * N, free-rolling wheels only, from
 *      the world config) loads the spin the same way; the spin integrates
 *      explicitly: w += dt * tau / I.
 *
 * Wheel-part geometry: the builder spawns the wheel cylinders with IDENTITY
 * orientation (axle along assembly X, matching the child wheels at spawn),
 * so welded wheels roll about body-local X and every axle below is
 * R_body * (1,0,0). The old 90-degree-about-Z part orientation laid the
 * discs flat in the floor plane.
 *
 * Idle parity (measured 2026-12-14, pushed_idle_probe matrix): BOTH twins
 * idle as locked-wheel sliders — the earlier claim here that "a pushed
 * child robot back-drives its idle wheels through engine friction" is
 * RETIRED as false. Measured: shove the child at 0.8 m/s along the roll
 * axis AND along the axle axis — the hub spins stay 0.000 rad/s in both
 * (engine hub friction decelerates the rigid bodies without spinning
 * them), coast 8.2 cm (roll axis) / 3.0 cm (axle axis). The composite
 * idle behaves the same way in kind (spin state decoupled from contact,
 * decays through the half-stop idle brake; body-level 0.9/0.7 friction
 * drags the rigid body): coast 4.0 cm on either axis. An idle back-drive
 * closure (run the analytic impulse closure at idle with dv_a_motor = 0,
 * body friction stood down) was BUILT and MEASURED and REJECTED: it
 * back-drove the composite to true rolling (coast 94.9 cm, spins
 * +/-1.16 rad/s, |wr - v| < 0.015) — 12x the child's shove coast and
 * nothing like it in kind, because the reference does not roll either.
 * Residual measured magnitude gap (composite stops ~2x faster at idle:
 * 4.0 vs 8.2 cm roll-axis shove, 7.8 vs 16.2 cm drive-release coast):
 * the child's hub contacts carry less than m*g/4 each because the
 * chassis weight reaches the floor through the revolute joints, an
 * artifact of the child's own body decomposition — matching it would
 * mean reproducing a joint-solver artifact, not physics. */

static void ftc_robot_drive_composite (physics_world *world, ftc_robot *robot, float dt,
                                       float yaw_gov, float terminal_voltage) {
    if ((!world) || (!robot) || (robot -> composite_body < 0) ||
        (robot -> composite_body >= world -> body_count)) { return; }
    rigidbody *composite = &world -> bodies [robot -> composite_body];
    if (composite -> static_state) { return; }
    const mpe_config_t *cfg = mpe_world_cfg (world);
    float g_mag = fabsf (cfg -> world.gravity);
    if (!(g_mag > 0.0f) || !isfinite (g_mag)) { return; }
    if (!(robot -> wheel_count > 0)) { return; }
    /* Cone budgets from the body's actual mass (chassis + wheels + ballast
     * as built), the same per-wheel share the child's
     * drivetrain_mecanum_analytic derives by summing chassis + wheel
     * bodies. In the cone-limited regime the per-wheel acceleration
     * a = 4 * MU * N_share / m_total = MU * g is mass-independent, so the
     * composite's ballast does not bias drive parity. */
    float total_mass = composite -> mass;
    if (!(total_mass > 0.0f) || !isfinite (total_mass)) { return; }
    float n_share = total_mass * g_mag / (float) robot -> wheel_count;
    float f_max = MFS_MECANUM_ANALYTIC_MU * n_share;
    float m_share = total_mass / (float) robot -> wheel_count;
    if (!(f_max >= 0.0f) || !isfinite (f_max) || !(m_share > 0.0f)) { return; }

    /* ---- 1. idle-tire hysteresis (child's state machine; engaged bit on
     * the robot, friction carried in the part pool) ---- */
    {
        float idle_max = 0.0f;
        for (int ci = 0; ci < robot -> wheel_count; ci++) {
            float a = fabsf (robot -> wheel_motors [ci].command);
            if (a > idle_max) { idle_max = a; }
        }
        int engaged = robot -> composite_idle_tires ? 1 : 0;
        if (!engaged && idle_max < 0.03f) { engaged = 1; }
        else if (engaged && idle_max > 0.08f) { engaged = 0; }
        robot -> composite_idle_tires = engaged ? true : false;
        /* The contact solver reads BODY-level scalar friction for composite
         * contacts (collision_solver.c min(a,b) over object_a/object_b
         * friction fields), not the part pool — so the driven/idle switch
         * must flip the composite body's fields, exactly as the child
         * flips its hub bodies'. The part-pool entries are kept in sync
         * for the per-part consumers (warm-start identity, CCD). */
        composite -> friction_static = engaged ? 0.9f : 0.0f;
        composite -> friction_kinetic = engaged ? 0.7f : 0.0f;
        for (int ci = 1; ci <= 4; ci++) {
            long slot = (long) composite -> part_base + (long) ci;
            if (slot >= 0 && slot < (long) world -> composite_part_count) {
                composite_part *cp = &world -> composite_parts [slot];
                if (engaged) { cp -> friction_static = 0.9f; cp -> friction_kinetic = 0.7f; }
                else { cp -> friction_static = 0.0f; cp -> friction_kinetic = 0.0f; }
            }
        }
    }

    /* ---- 2/3/4. per-wheel pipeline ---- */
    for (int i = 0; i < robot -> wheel_count && i < FTC_MAX_WHEELS; i++) {
        motor *m = &robot -> wheel_motors [i];
        float r_run = (robot -> wheel_effective_radius [i] > 0.001f) ?
                      robot -> wheel_effective_radius [i] : WHEEL_RADIUS;
        if (!(r_run > 0.001f) || !isfinite (r_run)) { continue; }
        /* Spin state about the part axle; inertia = the engine's cylinder-
         * about-axle formula with the part's own mass. */
        float axle_inertia = 0.5f * WHEEL_MASS * r_run * r_run;
        if (!(axle_inertia > 0.0f) || !isfinite (axle_inertia)) { continue; }
        float wheel_speed = robot -> composite_wheel_spin [i];
        if (!isfinite (wheel_speed)) { wheel_speed = 0.0f; }
        /* Axle and roll direction in world space (axle = body-local X). */
        vector3 axle_world = vector4_rotate_to_vector3 (composite -> orientation,
                                                        (vector3) {1.0f, 0.0f, 0.0f});
        vector3 roll_dir = vector3_cross (axle_world, (vector3) {0.0f, 1.0f, 0.0f});
        float roll_len_sq = vector3_length_squared (roll_dir);
        if (!(roll_len_sq > 1e-12f) || !isfinite (roll_len_sq)) { continue; }
        roll_dir = vector3_scaling (roll_dir, 1.0f / sqrtf (roll_len_sq));
        /* Wheel-centre world position: the engine's COM-relative part
         * record (part 0 = chassis, 1..4 = wheels in build order), rotated
         * by the body orientation — the single source of truth for where
         * each welded wheel actually sits relative to the body COM. */
        vector3 wheel_off = robot -> wheel_local_pos [i]; /* fallback */
        {
            long wslot = (long) composite -> part_base + 1 + (long) i;
            if (composite -> type == object_composite &&
                wslot >= 0 && wslot < (long) world -> composite_part_count) {
                wheel_off = world -> composite_parts [wslot].local_position;
            }
        }
        vector3 wheel_center = vector3_addition (composite -> position,
                                                 vector4_rotate_to_vector3 (composite -> orientation,
                                                                            wheel_off));
        int grounded = ((wheel_center.y - r_run) <= 0.05f) ? 1 : 0;

        /* Disturbance observer (both modes, like the child). */
        motor_observe (m, wheel_speed, dt, axle_inertia);

        /* Traction cut: ground-referenced rolling demand vs spin state.
         * Same thresholds, hysteresis, probe and release as the child
         * (cut/recover values are tuned, documented as such there). */
        if (grounded) {
            vector3 r_c_wh = vector3_subtraction (wheel_center, composite -> position);
            vector3 v_contact = vector3_addition (composite -> velocity,
                                                  vector3_cross (composite -> angular_velocity, r_c_wh));
            float w_expected = vector3_dot (v_contact, roll_dir) / r_run;
            float slip = wheel_speed - w_expected;
            float dir = 0.0f;
            if (w_expected > 0.5f) { dir = 1.0f; } else if (w_expected < -0.5f) { dir = -1.0f; }
            float *scale = &robot -> wheel_traction_scale [i];
            int *hold = &robot -> wheel_cut_hold [i];
            float over = slip * dir;
            if (*scale < 1.0f && fabsf (wheel_speed) < 2.0f) {
                *scale = 1.0f;
                *hold = 0;
            } else if (dir != 0.0f && over > 4.0f) {
                *scale = 0.15f;
                *hold = 0;
            } else if (*scale < 1.0f) {
                (*hold)++;
                if (over < 2.0f || *hold >= 20) {
                    *scale += 0.2f;
                    if (*scale > 1.0f) { *scale = 1.0f; }
                    if (*hold >= 20) { *hold = 0; }
                }
            }
        }

        /* Motor electrical solve: idle = passive regen damper, driven =
         * implicit-Euler with the observer-gated load plan (same split as
         * the child; the composite is always mecanum + analytic). */
        int idle_coast;
        if (robot -> brake) { idle_coast = 1; }
        else { idle_coast = robot -> composite_idle_tires ? 1 : 0; }
        if (idle_coast) { motor_update (m, wheel_speed, dt, terminal_voltage); }
        else { motor_update_load (m, wheel_speed, dt, terminal_voltage, axle_inertia); }

        float torque = m -> output_torque;
        if (!idle_coast) {
            /* Chiral yaw-rate correction (rate target, mixer inverse),
             * then traction scale x yaw governor — the child's order
             * (governor floor must not neuter the stability torque). */
            float chiral = 0.0f;
            float yaw_now = composite -> angular_velocity.y;
            if (isfinite (yaw_now) && robot -> wheel_count == 4) {
                float rot_cmd = 0.25f * (robot -> wheel_motors [1].command + robot -> wheel_motors [3].command -
                                         robot -> wheel_motors [0].command - robot -> wheel_motors [2].command);
                /* Plant convention (pinned by drive_directions): rotate+
                 * drives -yaw, hence the sign flip on the target. */
                float yaw_target = -rot_cmd * mfs_yaw_rate_target_max (robot, r_run);
                float yaw_err = yaw_target - yaw_now;
                float moment = MFS_YAW_RATE_KP * yaw_err;
                if (moment > MFS_YAW_MOMENT_MAX) { moment = MFS_YAW_MOMENT_MAX; }
                else if (moment < -MFS_YAW_MOMENT_MAX) { moment = -MFS_YAW_MOMENT_MAX; }
                float dd = moment * r_run / (4.0f * MFS_YAW_MOMENT_ARM);
                chiral = ((i % 2) == 0) ? dd : -dd;
            }
            m -> output_torque *= robot -> wheel_traction_scale [i] * yaw_gov;
            m -> output_torque += chiral;
            torque = m -> output_torque;
            /* Slew (driven only; idle brake values are exact-stop-sized,
             * rate-limiting them produced the documented bang-bang). */
            {
                float prev = robot -> wheel_applied_torque [i];
                if (!isfinite (prev)) { prev = 0.0f; }
                float want = torque;
                float dl = want - prev;
                const float max_slew = 0.6f;
                if (dl > max_slew) { want = prev + max_slew; }
                else if (dl < -max_slew) { want = prev - max_slew; }
                torque = want;
            }
        }
        /* Free-speed diode: no outward push past the voltage-scaled
         * no-load point (spec fallback when Kv is degenerate). */
        {
            float wfree = fabsf (m -> free_speed_rad_s) * 1.155f;
            if (m -> kv > 0.0f && m -> gear_ratio > 0.0f && isfinite (terminal_voltage) &&
                terminal_voltage > 0.0f) {
                float wv = terminal_voltage / (m -> kv * m -> gear_ratio) * 1.155f;
                if (isfinite (wv) && wv > 0.0f) { wfree = wv; }
            }
            if (wfree > 0.0f && torque > 0.0f && wheel_speed > wfree) { torque = 0.0f; }
            else if (wfree > 0.0f && torque < 0.0f && wheel_speed < -wfree) { torque = 0.0f; }
        }
        /* Idle brake: half the stop-in-tick value (geometric decay, no
         * overshoot no matter what the contact adds). */
        if ((fabsf (m -> command) < 0.05f) && ((torque * wheel_speed) < 0.0f)) {
            float mfs_max_brake = 0.5f * axle_inertia * fabsf (wheel_speed) / dt;
            if (fabsf (torque) > mfs_max_brake) { torque = (torque > 0.0f) ? mfs_max_brake : -mfs_max_brake; }
        }
        /* Floor-budget brake cap: a regenerative torque cannot ask the
         * floor for more than the tyre's friction cone. */
        if (torque * wheel_speed < 0.0f) {
            float brake_cap = MFS_MECANUM_ANALYTIC_MU * n_share * r_run;
            if (isfinite (brake_cap) && brake_cap > 0.0f && fabsf (torque) > brake_cap) {
                torque = (torque > 0.0f) ? brake_cap : -brake_cap;
            }
        }
        /* Bank the delivered torque (slew memory = delivered torque). */
        robot -> wheel_applied_torque [i] = isfinite (torque) ? torque : 0.0f;

        /* Spin-state loads this tick. */
        float tau_spin = torque;
        /* Rolling resistance: C_rr * N as an opposing axle torque,
         * free-rolling grounded wheels only (command <= 0.05), coefficient
         * from the world config — same gating as the child-body block in
         * drivetrain_update. */
        float tau_rr = 0.0f;
        {
            const float c_rr = cfg -> world.rolling_resistance_coeff;
            if (grounded && c_rr > 0.0f && fabsf (m -> command) <= 0.05f && fabsf (wheel_speed) >= 0.01f) {
                float f_rr = c_rr * total_mass * g_mag / (float) robot -> wheel_count;
                tau_rr = ((wheel_speed > 0.0f) ? -1.0f : 1.0f) * f_rr * r_run;
            }
        }
        /* Driven + grounded: the mecanum impulse closure at the contact
         * patch (same law as drivetrain_mecanum_analytic; at idle the
         * child's analytic also stands down and engine friction owns the
         * contact — here the part-pool friction). */
        float tau_closure_axle = 0.0f;
        if (!idle_coast && grounded) {
            float theta = robot -> wheel_roller_angle [i];
            if (isfinite (theta)) {
                vector3 a_local = {(float) det_sin ((double) theta), 0.0f, (float) det_cos ((double) theta)};
                vector3 a_world = vector4_rotate_to_vector3 (composite -> orientation, a_local);
                a_world.y = 0.0f; /* contact plane */
                float a_len_sq = vector3_length_squared (a_world);
                if (a_len_sq > 1e-12f && isfinite (a_len_sq)) {
                    a_world = vector3_scaling (a_world, 1.0f / sqrtf (a_len_sq));
                    /* Patch point (world) and its rigid velocity. */
                    vector3 r_patch = vector3_subtraction (wheel_center, composite -> position);
                    vector3 patch_pt = vector3_subtraction (wheel_center,
                                                            vector3_scaling ((vector3) {0.0f, 1.0f, 0.0f}, r_run));
                    vector3 v_patch = vector3_addition (composite -> velocity,
                                                        vector3_cross (composite -> angular_velocity, r_patch));
                    /* The child's closure reads the wheel BODY's velocity at
                     * the patch (v + omega x r_c), which carries the wheel's
                     * spin; the composite's rigid motion does not, so the
                     * spin state's surface velocity at the patch is added
                     * here: v_spin = (w * axle) x (0,-r,0) about the wheel
                     * centre. Without it the closure only ever sees one
                     * tick of fresh motor slip and the spin runs away. */
                    vector3 v_spin = vector3_cross (vector3_scaling (axle_world, wheel_speed),
                                                    (vector3) {0.0f, -r_run, 0.0f});
                    vector3 v_full = vector3_addition (v_patch, v_spin);
                    v_full.y = 0.0f;
                    float v_a = vector3_dot (v_full, a_world);
                    /* Fresh slip from this tick's shaped motor torque (the
                     * child reads its accumulator, which at this point in
                     * the tick holds exactly the motor couple). */
                    float invI_spin = 1.0f / axle_inertia;
                    float dv_a_motor = -r_run * torque * invI_spin * dt * vector3_dot (roll_dir, a_world);
                    if (!isfinite (dv_a_motor)) { dv_a_motor = 0.0f; }
                    float v_slip = v_a + dv_a_motor;
                    /* Series mass: composite translation chain + spin — the
                     * child's exact formula (1/m_share + r^2/I_spin). Kept
                     * identical deliberately: the composite must run the
                     * SAME closure law as the child. A proj^2-corrected
                     * spin term ((r*proj)^2/I, the exact series mass along
                     * the roller axis) was built and measured and REJECTED:
                     * it closes slip so tightly that the traction cut never
                     * engages, and the composite over-delivers vs the child
                     * by ~2x (straight +107%), because the child's own loop
                     * dynamics — its closure force acting on a 0.2 kg
                     * jointed wheel — leave residual slip that cycles the
                     * cut during launches. Matching the law, not "improving"
                     * one side of an A/B pair, is the parity contract.
                     *
                     * Banked-reference parity (2026-12-22): the same shared
                     * MFS_CLOSURE_GAIN 1.2 as the child path, applied to the
                     * scalar and coupled branches, plus the engine rolling
                     * spin-damping mirror at the spin integrate below.
                     * Measured composite vs child on composite_ab_probe:
                     * straight 2.2368 vs 2.2604 (-1.0%), strafe -3.9363 vs
                     * -3.9991 (-1.6%), pivot dyaw -4.0036 vs -4.1331 (-3.1%),
                     * half-fwd 1.7718 vs 1.7702 (+0.1%). Banked composite
                     * without gain/damping measured 1.1010 straight (-45.7%
                     * against the 2026-12-07 child 2.0268): the honest
                     * reference removed the observer's compensation, and the
                     * composite spin state lacked both the child's gain and
                     * its contact-side rolling damping. */
                    float m_eff = 1.0f / (1.0f / m_share + r_run * r_run * invI_spin);
                    float f_eff = (dt > 0.0f && m_eff > 0.0f) ? (m_eff * fabsf (v_slip) / dt) : 0.0f;
                    f_eff *= MFS_CLOSURE_GAIN;
                    if (f_eff > f_max) { f_eff = f_max; }
                    if (isfinite (f_eff)) {
                        float fa_s = (v_slip > 0.0f) ? -f_eff : f_eff;
                        float fr_s = 0.0f;
                        /* DESPOT-2026-12-21 [MECANUM-PIVOT composite
                         * mirror, restored]: regime-gated coupled roll
                         * closure, mirror of the child path in
                         * drivetrain_mecanum_analytic. Commanded-motion
                         * gate: w=0 for translation-dominated commands
                         * (scalar path byte-equivalent), w~1 for pure
                         * rotate. Coupled gain MFS_CLOSURE_GAIN 1.2 (same
                         * as the child coupled branch) + viscous roll 2.0.
                         * Restored after the MOTOR-III landing (9fb1e64)
                         * accidentally replaced robot.c with a pre-mirror
                         * sandbox copy: pivot dyaw_int had regressed to
                         * -6.9010. Mirrors the child's halved Ja blend
                         * (0.5*w_rot): pivot dyaw_int -4.0036 vs child
                         * -4.1331 on composite_ab_probe with the banked
                         * composite reference (2026-12-22). */
                        {
                            float w_rot = 0.0f;
                            if (robot -> wheel_count == 4) {
                                float c0 = robot -> wheel_motors [0].command;
                                float c1 = robot -> wheel_motors [1].command;
                                float c2 = robot -> wheel_motors [2].command;
                                float c3 = robot -> wheel_motors [3].command;
                                float fwd_c = 0.25f * (c0 + c1 + c2 + c3);
                                float rot_c = 0.25f * (c1 + c3 - c0 - c2);
                                float lat_c = 0.25f * (c0 - c1 - c2 + c3);
                                float denom = fabsf (fwd_c) + fabsf (lat_c) + fabsf (rot_c) + 0.05f;
                                if (isfinite (denom) && denom > 0.0f) { w_rot = fabsf (rot_c) / denom; }
                            }
                            if (w_rot > 0.0f && dt > 0.0f) {
                                float v_r = vector3_dot (v_full, roll_dir);
                                float dv_r_motor = -r_run * torque * invI_spin * dt;
                                if (!isfinite (dv_r_motor)) { dv_r_motor = 0.0f; }
                                float v_r_slip = v_r + dv_r_motor;
                                vector3 r_c_g = {0.0f, -r_run, 0.0f};
                                float g_a = vector3_dot (vector3_cross (r_c_g, a_world), axle_world);
                                float g_r = vector3_dot (vector3_cross (r_c_g, roll_dir), axle_world);
                                float ra = vector3_dot (roll_dir, a_world);
                                float inv_m = 1.0f / m_share;
                                float maa = inv_m - r_run * invI_spin * g_a * ra;
                                float mar = -r_run * invI_spin * g_r * ra;
                                float mra = -r_run * invI_spin * g_a;
                                float mrr = inv_m - r_run * invI_spin * g_r;
                                float det = maa * mrr - mar * mra;
                                if (isfinite (det) && det > 1e-6f && isfinite (v_r_slip) && isfinite (maa) && isfinite (mrr)) {
                                    float da = -v_slip;
                                    float dr = -v_r_slip;
                                    float Ja = (mrr * da - mar * dr) / det;
                                    float Jr = (-mra * da + maa * dr) / det;
                                    if (isfinite (Ja) && isfinite (Jr)) {
                                        float fa_c = MFS_CLOSURE_GAIN * Ja / dt;
                                        float fr_c = MFS_CLOSURE_GAIN * Jr / dt;
                                        fa_s = fa_s + (0.5f * w_rot) * (fa_c - fa_s); /* halved Ja blend: mirrors the child's coupled-Ja lateral-leak fix (drive_directions rot- vx 0.157 -> 0.002), measured 2026-12-21 */
                                        fr_s = w_rot * fr_c - w_rot * 2.0f * v_r_slip;
                                    }
                                }
                            }
                        }
                        {
                            float tot_sq = fa_s * fa_s + fr_s * fr_s;
                            if (tot_sq > f_max * f_max && tot_sq > 0.0f) {
                                float scale = f_max / sqrtf (tot_sq);
                                fa_s *= scale;
                                fr_s *= scale;
                            }
                        }
                        if (!isfinite (fa_s)) { fa_s = (v_slip > 0.0f) ? -f_eff : f_eff; fr_s = 0.0f; }
                        if (!isfinite (fr_s)) { fr_s = 0.0f; }
                        vector3 F = vector3_scaling (a_world, fa_s);
                        if (fr_s != 0.0f) {
                            F = vector3_addition (F, vector3_scaling (roll_dir, fr_s));
                        }
                        rb_apply_forces_localised (composite, F, patch_pt);
                        composite -> ext_force_this_tick = 1;
                        /* Axle reaction on the spin state: patch force
                         * about the wheel centre, projected on the axle.
                         * Forward force at the patch spins the wheel DOWN
                         * (opposes the motor) — the same sign engine
                         * contact friction produces on a child wheel. */
                        vector3 r_c = {0.0f, -r_run, 0.0f};
                        vector3 tau_vec = vector3_cross (r_c, F);
                        tau_closure_axle = vector3_dot (tau_vec, axle_world);
                    }
                }
            }
        }
        /* Integrate the spin state: motor torque + closure reaction +
         * rolling resistance. The child's wheel body integrates the same
         * set through the engine (hub friction is zeroed when driven, and
         * normal contact impulses through the patch carry no axle
         * component). What the child ALSO receives for free from the
         * engine is collision_apply_rolling_resistance's absolute-spin
         * damping at every contact manifold holding its wheel body: two
         * floor patch contacts at the axle ends (lever r_floor) and the
         * internal hub/chassis contact (lever r_hub, dynamic-pair share
         * inv_m_wheel/(inv_m_wheel+inv_m_chassis)). That is
         * rolling_mu * normal_force * lever * dt / I per contact, capped
         * at |spin|, applied after the solver step (fixed in the engine,
         * not tunable). The composite spin state is not a rigid body, so
         * the same damping is mirrored here from the static per-wheel
         * load; measured child extra spin loss from the engine step
         * 2.94-3.93 rad/s over launch ticks 1-4 (3.93 on tick 1) against
         * 3.36 from this mirror. Without it the banked composite spin
         * stays above the cut release and the launch loses ~46% of
         * displacement. */
        {
            float w_new = wheel_speed + dt * (tau_spin + tau_closure_axle + tau_rr) / axle_inertia;
            float c_rr_e = cfg -> world.rolling_resistance_coeff;
            if (grounded && c_rr_e > 0.0f && isfinite (c_rr_e) && isfinite (w_new) && w_new != 0.0f) {
                float r_floor = sqrtf (r_run * r_run + WHEEL_HALF_WIDTH * WHEEL_HALF_WIDTH);
                float dx_hub = WHEEL_OFFSET_X - CHASSIS_HALF_X;
                float dy_hub = fabsf (WHEEL_Y_OFFSET) - CHASSIS_HALF_Y + WHEEL_PRELOAD;
                float r_hub = sqrtf (dx_hub * dx_hub + dy_hub * dy_hub);
                float inv_m_wheel = 1.0f / WHEEL_MASS;
                float inv_m_chassis = 1.0f / CHASSIS_MASS;
                float hub_share = inv_m_wheel / (inv_m_wheel + inv_m_chassis);
                float dw_rr = c_rr_e * n_share * (r_floor + r_hub * hub_share) * dt / axle_inertia;
                if (dw_rr > fabsf (w_new)) { dw_rr = fabsf (w_new); }
                w_new -= (w_new > 0.0f) ? dw_rr : -dw_rr;
            }
            robot -> composite_wheel_spin [i] = w_new;
        }
        /* MOTOR-III step (b) on the composite path: the observer reference
         * is the post-shaping DELIVERED torque banked above, not the raw
         * explicit twin motor_update_load republishes. Same banked
         * reference as the child path (DESPOT-2026-12-21); banked composite
         * parity measured 2026-12-22 with the gain + rolling-spin mirror
         * above (see KNOWN_FAILURES MOTOR-III landing record). */
        robot -> wheel_motors [i].tau_exp_prev = robot -> wheel_applied_torque [i];
    }
    /* Keep the composite awake so banked forces integrate this tick. */
    rigidbody_wake (composite);
}

void ftc_robot_update (physics_world *world, ftc_robot *robot, float dt) {
    if ((!world) || (!robot) || (dt <= 0.0f)) { return; }
    /* A commanded robot is awake by definition. Wake the chassis when any
     * wheel is commanded: motor vibration and driver intent keep a real
     * robot active, and the velocity integrator drains forces for sleeping
     * bodies, so a sleeping chassis would swallow traction forever after
     * an idle settle. Wheels are woken below per-wheel. */
    int any_command = 0;
    for (int i = 0; i < robot -> wheel_count; i++) {
        if (fabsf (robot -> wheel_motors [i].command) > 0.01f) {
            any_command = 1;
            break;
        }
    }
    if (any_command && robot -> chassis_body >= 0 && robot -> chassis_body < world -> body_count) { rigidbody_wake (&world -> bodies [robot -> chassis_body]); }
    /* DESPOT-2026-10-04 idle-tire switch (see creation comment above):
     * driven analytic-mecanum wheels keep zeroed hub friction (analytic
     * lateral owns the contact); uncommanded ones get real 0.9/0.7 engine
     * friction so tire-to-ground longitudinal coupling exists at idle.
     * Without this, brake + rolling resistance damped spin while nothing
     * coupled it to translation: measured frozen ±25 rad/s spin with a
     * ~60 s vehicle glide. Tank and articulated builds never zero, so
     * they are untouched (gated on mecanum_analytic + wheel flag).
     * HYSTERESIS 2026-10-04b: the mode lives in the hub friction fields
     * themselves (engaged above 0.45): engage below 0.03 command, release
     * above 0.08. A single threshold flapped the friction, the analytic
     * gate, the motor path and the slew bypass every tick when a stick
     * rode the boundary (rescaled deadzone outputs land exactly there).
     * Hub fields persist the mode with no struct change, and the motor
     * path + analytic gate below read the same mode, so all four switch
     * together or not at all. */
    int idle_tires = 0;
    if (robot -> drivetrain_type == FTC_DRIVETRAIN_MECANUM && robot -> mecanum_analytic) {
        float idle_max = 0.0f;
        for (int ci = 0; ci < robot -> wheel_count; ci++) {
            float a = fabsf (robot -> wheel_motors [ci].command);
            if (a > idle_max)
                idle_max = a;
        } int wi0 = (robot -> wheel_count > 0) ? robot -> wheel_bodies [0] : -1;
        int engaged = (wi0 >= 0 && wi0 < world -> body_count && world -> bodies [wi0].friction_static > 0.45f) ? 1 : 0;
        if (!engaged && idle_max < 0.03f) { engaged = 1; } else if (engaged && idle_max > 0.08f) {
            engaged = 0;
        } idle_tires = engaged;
        for (int ci = 0; ci < robot -> wheel_count; ci++) {
            if (!robot -> wheel_is_mecanum [ci])
                continue;
            int wi = robot -> wheel_bodies [ci];
            if (wi < 0 || wi >= world -> body_count)
                continue;
            if (idle_tires) {
                world -> bodies [wi].friction_static = 0.9f;
                world -> bodies [wi].friction_kinetic = 0.7f;
            } else {
                world -> bodies [wi].friction_static = 0.0f;
                world -> bodies [wi].friction_kinetic = 0.0f;
            }
        }
    }
    /* A sleeping chassis with real velocity is inconsistent state: the
     * velocity integrator drains forces for sleepers, so motion freezes
     * mid-drift (measured T8 hold failure). Truly settled bodies sit
     * below the sleep thresholds; anything above wakes. */
    if (robot -> chassis_body >= 0 && robot -> chassis_body < world -> body_count) {
        rigidbody *chb = &world -> bodies [robot -> chassis_body];
        if (chb -> is_sleeping) {
            const mpe_config_t *sleep_cfg = mpe_world_cfg (world);
            float lv2 = vector3_length_squared (chb -> velocity);
            float av2 = vector3_length_squared (chb -> angular_velocity);
            if (lv2 > sleep_cfg -> sleep.linear_thresh_sq || av2 > sleep_cfg -> sleep.angular_thresh_sq) { rigidbody_wake (chb); }
        }
    }
    /* Sum currents for battery sag.
     * FIX-AUDIT: old fabs() sum doubled sag in turn-in-place (opposing
     * currents cancel on a real pack) and made regen always drain. Use
     * signed sum for sag; drain only net positive (regen credited with
     * 50% efficiency, SoC clamped in battery_drain path). */
    float total_current_signed = 0.0f;
    for (int i = 0; i < robot -> wheel_count; i++) {
        total_current_signed += robot -> wheel_motors [i].current;
    }
    /* Pack fuse sees the absolute bus load (stall sums, regen doesn't
     * cool the fuse). */
    float fuse_load = 0.0f;
    for (int i = 0; i < robot -> wheel_count; i++) {
        float c = robot -> wheel_motors [i].current;
        fuse_load += (c > 0.0f) ? c : -c;
    } battery_fuse_step (&robot -> battery, fuse_load, dt);
    float terminal_voltage = battery_get_voltage (&robot -> battery, total_current_signed);
    float drain_current = (total_current_signed > 0.0f) ? total_current_signed : 0.5f * total_current_signed;
    if (drain_current < 0.0f && robot -> battery.charge_fraction >= 1.0f) { drain_current = 0.0f; }
    battery_drain (&robot -> battery, drain_current, dt);
    /* Update each wheel motor */
    /* DESPOT-2026-10-14 (handling, yaw governor): sustained rotate integrates
     * to unbounded spin — measured -13.5 rad/s over 20 s still creeping, with
     * ~zero passive decay (-6.17 to -3.7 over 8 s unbraked) and a lift
     * feedback past ~3.5-4 rad/s (chassis rises ~1 cm, contacts unload to the
     * slop boundary, damping collapses further). Real yaw authority saturates
     * (back-EMF + tire scrub); here nothing saturates in human timescales.
     * Governor: delivered motor torque scales down past 3.0 rad/s, reaching
     * the traction-cut floor (0.15) at 4.5. Same pattern as the wheel
     * free-speed governor (motors cannot push past equilibrium), applied to
     * ALL wheels equally so mixer directionality/anti-symmetry is preserved:
     * drive_directions gates structure (|om|>0.2, sign flip, dominance), not
     * magnitude — equal scaling preserves all three. Recorded magnitude
     * comments (2.29 ramp average) may shift down; update them from the log
     * if they do, never the gates. Tank peaks (1.2) never reach the band.
     * Alone the governor only HALVED the runaway rate (drive cut to 0.15x
     * leaves wheels spinning at free speed on contact-transmitted yaw) —
     * dissipation, not just excitation cap, is required, hence the active
     * damper below. Stateless (no struct change). */
    float yaw_gov = 1.0f;
    if (robot -> chassis_body >= 0 && robot -> chassis_body < world -> body_count) {
        float yaw_abs = fabsf (world -> bodies [robot -> chassis_body].angular_velocity.y);
        if (isfinite (yaw_abs) && yaw_abs > 3.0f) {
            yaw_gov = 1.0f - (yaw_abs - 3.0f) * (0.85f / 1.5f);
            if (yaw_gov < 0.15f) { yaw_gov = 0.15f; }
        }
    }
    /* MIG WP5 5.1: composite drive. When the robot is a single
     * object_composite body, motor forces are applied at wheel-part world
     * positions via rb_apply_forces_localised on the composite body
     * (ftc_robot_drive_composite). The per-wheel motor torque loop below
     * is skipped - wheels are fixed parts, not independently spinning
     * bodies. */
    if (robot -> is_composite) {
        ftc_robot_drive_composite (world, robot, dt, yaw_gov, terminal_voltage);
    } else {
    for (int i = 0; i < robot -> wheel_count; i++) {
        int wheel_idx = robot -> wheel_bodies [i];
        if ((wheel_idx < 0) || (wheel_idx >= world -> body_count)) { continue; }
        rigidbody *wheel = &world -> bodies [wheel_idx];
        /* DESPOT-FIX: running radius, not plate radius. wheel->radius is
         * the hub PLATE (30 mm recessed on mecanum rollers); every lever
         * below (observer inertia, rolling demand, motor inertia,
         * governor, brake) acts at the RUNNING surface (50 mm envelope).
         * Using the plate radius halved all inertias and broke the
         * observer/governor calibration the moment the plate recessed. */
        float r_run = wheel -> radius;
        if (i >= 0 && i < FTC_MAX_WHEELS && robot -> wheel_effective_radius [i] > 0.001f) { r_run = robot -> wheel_effective_radius [i]; }
        if (!(r_run > 0.001f) || !isfinite (r_run))
            r_run = wheel -> radius;
        /* Read wheel angular velocity about the actual rotated axle axis in world space */
        vector3 axle = wheel -> cached_axes [0];
        if (vector3_length_squared (axle) < 0.0001f) {
            axle = vector4_rotate_to_vector3 (wheel -> orientation, (vector3) {1.0f, 0.0f, 0.0f});
        } float wheel_speed = vector3_dot (wheel -> angular_velocity, axle);
        /* Disturbance observer: external load = measured net torque effect
         * minus last tick's explicit motor torque. At lock this converges
         * to -stall (full stall held); free, to 0. Clamped; NaN-safe.
         * DESPOT-2026-09-26: clamp is ±2x OUTPUT stall, not ±100 N.m. The
         * old ±100 gave the observer 400,000 rad/s² of authority over a
         * 2.5e-4 axle: joint-constraint impulses (to the kinematic chassis)
         * and tick-scale speed jitter read as ±100 N.m "load", the implicit
         * solve planned for a phantom 100 N.m world, and free-spin fell
         * into a limit cycle (motor 86 rpm vs true wheel 799 rpm, current
         * slamming ±stall). Real external load can never exceed what the
         * contact/joint can transmit, and anything above 2x stall is
         * uncorrectable by this motor anyway — capping there keeps full
         * locked-rotor tracking (stall needs 1x) while starving the chaos
         * loop 13x. Same convergence point, stable path. */
        /* DESPOT-2026-09-29: the disturbance observer now lives in motor.c
         * (motor_observe), in the same module as the gate in
         * motor_update_load that consumes it. It used to be inlined here
         * while motor.c only ever READ wprev_valid, so a caller that forgot
         * to set it got a silently dead observer (tau_L == 0) with no
         * diagnostic. That mistake produced a wrong diagnosis of the stall
         * endpoint; see KNOWN_FAILURES.md -> MOTOR-III-2026-09-29. */
        motor_observe (&robot -> wheel_motors [i], wheel_speed, dt, 0.5f * wheel -> mass * r_run * r_run);
        /* MFS_TRACTION_CONTROL: compare against the rolling speed the
         * chassis motion demands at this wheel (rigid-body velocity at
         * the wheel center, projected on the rolling direction). A wheel
         * spinning far from demand is slipping: cut its torque so kinetic
         * friction re-captures it instead of sliding forever. Scales
         * recover toward open when slip clears (hysteresis via margin). */
        /* No contact → no slip: airborne wheels (free-spin rigs, jumps)
         * must not trip the traction cut. Same 0.05 clearance the
         * traction loop uses. */
        float wheel_bottom = wheel -> position.y - r_run;
        if (robot -> chassis_body >= 0 && robot -> chassis_body < world -> body_count && r_run > 0.001f &&
            wheel_bottom <= 0.05f) {
            rigidbody *chassis = &world -> bodies [robot -> chassis_body];
            vector3 r_ch_wh = vector3_subtraction (wheel -> position, chassis -> position);
            vector3 v_contact =
                vector3_addition (chassis -> velocity, vector3_cross (chassis -> angular_velocity, r_ch_wh));
            vector3 roll_dir = vector3_cross (axle, (vector3) {0.0f, 1.0f, 0.0f});
            float w_expected = 0.0f;
            if (vector3_length_squared (roll_dir) > 1e-6f) {
                roll_dir = vector3_scaling (roll_dir, 1.0f / sqrtf (vector3_length_squared (roll_dir)));
                w_expected = vector3_dot (v_contact, roll_dir) / r_run;
            } float slip = wheel_speed - w_expected;
            /* Cut ONLY overspeed (wheel outrunning travel = burnout).
             * Under-speed (skid/drag) keeps full torque so the wheel
             * spins UP to rolling speed; cutting there deadlocks the
             * wheel at zero while traction drags the chassis.
             * DESPOT-FIX (observability gate): demand direction used to
             * resolve at 1e-3 rad/s (0.05 mm/s of chassis motion!), so
             * standstill spin-up — where slip is UNOBSERVABLE (demand
             * ~0 cannot distinguish peel-out from legitimate breakaway)
             * — was cut on chassis jitter, strangling rail-force
             * development to ~0.5 N.m average (measured strafe 0.03 m).
             * Below 0.5 rad/s demand (~2.5 cm/s travel) the loop runs
             * open-loop (full torque, solver decides breakaway); above
             * it, burnout regulation engages. Control theory, not a
             * test hack: never regulate on an unobservable error. */
            float dir = 0.0f;
            if (w_expected > 0.5f) { dir = 1.0f; } else if (w_expected < -0.5f) { dir = -1.0f; }
            /* FIX-AUDIT-DESPOT: cut/recover thresholds (over > 4.0 rad/s
             * cuts to 0.15, recovers above 0.2/step while over < 2.0) are
             * TUNED HYSTERESIS, not derived constants: the 4.0/2.0 split
             * keeps the cut from chattering at the boundary (cut hard,
             * recover gradually). Retune against burnout behaviour, not
             * against a formula.
             * DESPOT-2026-10-04 (proportional engage TRIED AND REVERTED):
             * smoothing the 0.15 slam to a proportional ramp moved the
             * tank pivot 0.0642 -> 0.0397 m (-38%) and broke drive
             * fwd/rev antisymmetry — the slam is load-bearing for
             * calibrated drive behaviour, ugly or not. Do not re-attempt
             * without re-baselining tank + drive_directions first. */
            float *scale = &robot -> wheel_traction_scale [i];
            int *hold = &robot -> wheel_cut_hold [i];
            float over = slip * dir;
            /* DESPOT-2026-10-14 (accuracy, anti-lock pulse): the slam fires
             * immediately on over > 4.0 (directional purity depends on it —
             * debouncing to 3 ticks broke drive_directions cross-talk and
             * partial_throttle heading hold, reverted with cause). The
             * companion defect is the latch: recovery needs over < 2.0, but
             * cut torque itself sustains the spin it condemns, so over never
             * dips and the wheel crawls at 0.15 forever (measured identical
             * 0.690 m at cmd 0.25 and 0.50 — a deadlock, not a tune).
             * hold counts ticks-since-slam while cut; every 20th tick the
             * cut probes +0.2 regardless (re-slams next tick on genuine
             * burnout, climbs out of the trap otherwise). Genuine burnout
             * sees a 1/20 probe duty; the trap escapes in ~5 probes. */
            if (*scale < 1.0f && fabsf (wheel_speed) < 2.0f) {
                *scale = 1.0f;
                *hold = 0;
            } else if (dir != 0.0f && over > 4.0f) {
                *scale = 0.15f;
                *hold = 0;
            } else if (*scale < 1.0f) {
                (*hold)++;
                if (over < 2.0f || *hold >= 20) {
                    *scale += 0.2f;
                    if (*scale > 1.0f) { *scale = 1.0f; }
                    if (*hold >= 20) { *hold = 0; }
                }
            }
            /* DESPOT-2026-10-12 (SKATE cut-trap): the cut regulates overspeed,
             * but a wheel it has strangled sits near zero WITH the cut still
             * engaged, and any torque that can break it away (needs ~cone)
             * also peels a 2.5e-4 featherweight in one tick — so spool
             * attempts re-slam faster than the +0.2 climb recovers, and the
             * weakest wheel in an asymmetric (both-sticks) drive locks at
             * 0.15 indefinitely (measured FR +0.23 cmd pinned 0.15 from tick
             * 40 while drag back-drives it). A slow wheel is stuck, not
             * peeling: release the cut outright below 2 rad/s surface-0.1
             * m/s (slew still feathers delivery at 0.6/tick, so no step;
             * genuine overspeed re-slams next tick by the rule below). Tank
             * pivots spin fast, idle bypasses the cut, standstill starts at
             * scale 1 already — none of the load-bearing slam regimes touch
             * the slow case. NOTE: a further back-drive bypass (full
             * authority whenever spin opposes command) was tried and
             * REVERTED: delivery rose 0.74->1.00 with zero recovery (the
             * implicit plan evaluates current at planned, not measured,
             * speed, so far-from-target recovery torque never materializes
             * — MOTOR-II territory, needs the bigger landing unit, not a
             * cut tweak). The residual back-drive lock under extreme
             * command spread stays open (bounded: thrust flips on at most
             * the dragged wheel, mounts/P2P hold, nothing flips). The *scale
             * release below 2 rad/s and the instant slam above 4.0 live in
             * the pulse block above (with the 20-tick probe escape). */
        }
        /* Update motor electrical state.
         * DESPOT-2026-10-04 (idle/coast split): at ~zero command the wheel
         * is uncommanded rotating mass, not a driven plant. The implicit
         * observer path plans torque against last tick's speed discrepancy,
         * and on light wheels with joint-hammered speed reads that plans
         * alternating ±stall: measured 4-tick ±0.6 slew-rail limit cycle at
         * cmd=0 with wheels ±70 rad/s forever (release never settles). The
         * explicit path is the passive regen damper (exact, memoryless);
         * with the idle brake below it stops the wheel in 1 tick and holds
         * it. Observer state still refreshes above every tick, so re-drive
         * resumes with live state. Driven operation is untouched. */
        float axle_inertia = 0.5f * wheel -> mass * r_run * r_run;
        /* Motor path follows the hysteretic tire mode for analytic
         * mecanum (all four switch together); other builds keep the
         * command threshold (their behavior is already green). */
        int idle_coast;
        if (robot -> brake) { idle_coast = 1; /* motor power = BRAKE: forced idle/regen regardless of the tire hysteresis */ }
        else if (robot -> drivetrain_type == FTC_DRIVETRAIN_MECANUM && robot -> mecanum_analytic) { idle_coast = idle_tires; }
        else { idle_coast = (fabsf (robot -> wheel_motors [i].command) < 0.05f) ? 1 : 0; }
        if (idle_coast) { motor_update (&robot -> wheel_motors [i], wheel_speed, dt, terminal_voltage); } else { motor_update_load (&robot -> wheel_motors [i], wheel_speed, dt, terminal_voltage, axle_inertia); }
        /* Traction cut applies to delivered torque (both the axle drive
         * below and the traction loop in drivetrain_update read
         * output_torque). Electrical readings (current/rpm) stay
         * unscaled: they report the commanded state.
         * DESPOT-2026-10-04: at idle the cut is bypassed. It regulates
         * drive peel-out (propulsive overspeed); strangling the regen
         * brake 0.15-coasts it into uselessness while the contact solver
         * already cone-bounds whatever reaches the ground. */
        if (!idle_coast) {
            /* Yaw-rate tracking (see the MFS_YAW_* block above). Recover the
             * driver's rotate component from the wheel commands, map it to a
             * target yaw rate and deliver a proportional correcting moment
             * through the wheels. Mirrored odd/even pattern = zero net planar
             * force, pure moment. Applied AFTER the motor scaling on purpose:
             * the governor floor (0.15x) would neuter the correction exactly
             * when it is needed most, and the traction cut must not regulate
             * a stability torque (its peel logic reads wheel-vs-ground slip,
             * which a yaw couple intentionally creates). Cone-safe by
             * construction: MOMENT_MAX -> 0.625 N.m/wheel -> ~12.5 N/wheel
             * vs the ~19 N per-wheel analytic cone.
             * MECANUM ONLY (DESPOT-2026-11-07): the feedback source is the
             * mecanum mixer inverse, and the under-damped plant this fixes
             * is the analytic mecanum roller contact. On tank the same
             * left/right differential is a steel-tyre pivot that already has
             * full engine hub friction; mapping it to a 4.5 rad/s target
             * fought the calibrated pivot (measured heading 3.06 -> 0.83,
             * translation 0.156 -> 0.020). Tank keeps the legacy >3 rad/s
             * damper in the else branch below, so its measured baseline is
             * reproduced exactly. */
            float chiral = 0.0f;
            const int yaw_chassis_ok =
                (robot -> chassis_body >= 0 && robot -> chassis_body < world -> body_count);
            if (yaw_chassis_ok && robot -> drivetrain_type == FTC_DRIVETRAIN_MECANUM &&
                robot -> wheel_count == 4) {
                float yaw_now = world -> bodies [robot -> chassis_body].angular_velocity.y;
                if (isfinite (yaw_now)) {
                    float rot_cmd = 0.25f * (robot -> wheel_motors [1].command + robot -> wheel_motors [3].command -
                                             robot -> wheel_motors [0].command - robot -> wheel_motors [2].command);
                    /* Plant convention (pinned by drive_directions): rotate+
                     * drives -yaw, hence the sign flip on the target. */
                    float yaw_target = -rot_cmd * mfs_yaw_rate_target_max (robot, r_run);
                    float yaw_err = yaw_target - yaw_now;
                    float moment = MFS_YAW_RATE_KP * yaw_err;
                    if (moment > MFS_YAW_MOMENT_MAX) {
                        moment = MFS_YAW_MOMENT_MAX;
                    } else if (moment < -MFS_YAW_MOMENT_MAX) {
                        moment = -MFS_YAW_MOMENT_MAX;
                    }
                    float dd = moment * r_run / (4.0f * MFS_YAW_MOMENT_ARM);
                    /* +moment (desired +yaw): even wheels +dd, odd -dd. */
                    chiral = ((i % 2) == 0) ? dd : -dd;
                }
            } else if (yaw_chassis_ok && robot -> wheel_count == 4) {
                /* Legacy handling aid for non-mecanum drivetrains (tank):
                 * deadbanded above 3.0 rad/s and ramping to full by 4.5.
                 * Kept verbatim so the calibrated tank pivot baseline
                 * (0.1555 m / 3.0639 rad at calibration; re-measured
                 * 0.0713 m / 2.8206 rad after the 2026-11-17 4.6t torque-free
                 * rotor fix — coasting governor-cut ticks now take the
                 * rotor's Newton path) is reproduced; the tank plant has
                 * full engine hub friction and does not need the rate target.
                 * Mirrored per side = zero net force, pure moment.
                 * DESPOT-2026-10-20 (constants policy): 0.6 ramp ceiling and
                 * the 3.0/1.5 band are EMPIRICALLY TUNED A/B values, not
                 * derived from a published anti-slip law. Do not "fix" toward
                 * a textbook form without an A/B run. */
                float yaw_now = world -> bodies [robot -> chassis_body].angular_velocity.y;
                if (isfinite (yaw_now)) {
                    float yaw_mag = (yaw_now < 0.0f) ? -yaw_now : yaw_now;
                    if (yaw_mag > 3.0f) {
                        float ramp = (yaw_mag - 3.0f) / 1.5f;
                        if (ramp > 1.0f) { ramp = 1.0f; }
                        float moment = 0.6f * ramp * yaw_mag;
                        /* The 0.24 below is an EMPIRICALLY TUNED GAIN, NOT
                         * the wheel stance: the calibrated tank pivot
                         * baseline (0.1555 m / 3.0639 rad at calibration;
                         * 0.0713 m / 2.8206 rad after the 2026-11-17 4.6t
                         * torque-free rotor fix) was measured with
                         * this literal value, and the tank plant routes yaw
                         * through full engine hub friction, not the analytic
                         * roller path. Do NOT "fix" it toward WHEEL_OFFSET_X
                         * (0.20, which drifted from this number) without an
                         * A/B run — see DESPOT-2026-10-20 above. The mecanum
                         * controller above now DERIVES its arm; this one is
                         * deliberately left a tuned constant. */
                        float dd = moment * 0.05f / (4.0f * 0.24f);
                        float sgn = (yaw_now >= 0.0f) ? 1.0f : -1.0f;
                        chiral = ((i % 2) == 0) ? (-sgn * dd) : (sgn * dd);
                    }
                }
            }
            robot -> wheel_motors [i].output_torque *= robot -> wheel_traction_scale [i] * yaw_gov;
            robot -> wheel_motors [i].output_torque += chiral;
        }
        /* Apply motor torque along the actual physical axle in world space.
         * Free-speed governor: a motor cannot push its wheel past free
         * speed under its own power (measured pathology: +248 rad/s in
         * ONE tick at 10.6x free speed). Below free speed torque is
         * untouched, preserving full stall for breakaway grip; only the
         * overshoot past 1.1x free speed is clipped to land on the bound.
         * (An old no-overshoot-everywhere clamp is NOT used: it capped
         * torque below the static-grip cone and stalled breakaway.)
         * DESPOT-FIX: the old condition fired on PREDICTED speed, so for
         * light wheels (I=2.5e-4: any torque predicts hundreds of rad/s)
         * it clipped from standstill to (wfree-w)*I/dt = 0.385 N.m —
         * below the 0.97 N.m static-grip cone — and the wheel could never
         * break traction: tank turn and strafe locked at om=0 under full
         * stall current while forward (rolling, no breakaway) survived.
         * The gate is now on MEASURED speed: at/past the bound, overshoot
         * is clipped as before; below it, full stall torque is delivered
         * and the contact solver (not the governor) decides breakaway.
         * DESPOT-FIX 2 (diode, not deadbeat) — TRUTH UPDATE 2026-09-28:
         * an exact land-on-bound deadbeat (tau = I*(wfree-w)/dt pull-back)
         * was described here, but what ships below is a DIODE (zero
         * outward push past the bound, no reversing slam). The deadbeat
         * paragraph above is kept as history of what was tried; the diode
         * is what runs because the deadbeat re-introduced limit-cycle
         * chatter in loaded driving. Diode kept intentionally; the
         * unloaded free-spin limit cycle is a separate frontier
         * (bearing-damping model). */
        float torque = robot -> wheel_motors [i].output_torque;
        /* DESPOT-FIX (torque slew): feather standing starts. A 0->stall
         * step in one tick (74 N-equiv vs 19 N cone) outruns the contact:
         * symmetric commands peel all wheels at once and lock into chaos
         * instead of developing rail force (measured strafe 0.03 m).
         * Real ESCs slew-limit current; limit applied-torque slew to
         * 0.6 N.m/tick (~6 ticks to stall) so grip establishes before
         * full torque lands and demand becomes observable for traction
         * regulation. Below the slew, authority is untouched.
         * DESPOT-2026-09-26: an airborne bypass of slew+governor was tried
         * (implicit-solve-rules-alone in air) and REVERTED same-day: wheels
         * fled to ±1900 rpm. The diode+slew are load-bearing even in air
         * (the jointed air-spin plant diverges without them); the residual
         * air-spin limit cycle is a documented frontier, and T6 now tests
         * the motor endpoint isolated (no joints) instead of through it. */
        {
            /* DESPOT-2026-10-04: slew feathers DRIVE steps; at idle it is
             * bypassed. The idle-brake value below is exactly stop-sized,
             * and rate-limiting it to ±0.6/tick is what produced the
             * measured 4-tick bang-bang (brake wants -2.x, slew gives 0,
             * brake sees 0 and skips, repeat forever). An exact stop needs
             * no ramp. */
            if (!idle_coast) {
                float prev = robot -> wheel_applied_torque [i];
                if (!isfinite (prev))
                    prev = 0.0f;
                float want = torque;
                float dl = want - prev;
                /* DESPOT-2026-10-12 (SKATE chatter granularity TRIED AND
                 * REVERTED): 0.2 still clears the cone but kicks 3x softer
                 * was the theory; measured it starves drive authority
                 * instead (drive_directions fwd.vz/str.vx < 0.5 red, tank
                 * pivot blown further to 3.04/0.127) while barely denting
                 * chatter (overspeed fraction 0.36 -> 0.37 — the bursts are
                 * contact stick-slip snaps on featherweight wheels, not
                 * motor steps, so finer delivery cannot calm them). The 0.6
                 * step that reaches stall in ~7 ticks is load-bearing for
                 * launches; chatter amplitude stays an open plant item
                 * (cone-budget feedforward, MOTOR-II). */
                const float max_slew = 0.6f;
                if (dl > max_slew)
                    want = prev + max_slew;
                else if (dl < -max_slew)
                    want = prev - max_slew;
                torque = want;
            }
            /* DESPOT-2026-10-02 (programming lie: the slew state was the
             * wrong number). The store used to happen HERE, before the
             * free-speed governor and the idle brake below, both of which
             * may CUT torque. So the field named wheel_applied_torque did
             * not hold the torque that was applied: it held the largest
             * value the pipeline had passed through this tick. The slew
             * limiter is a rate limit on DELIVERED torque, so its memory
             * has to be delivered torque.
             *
             * Consequence while it was wrong: the governor zeroes torque
             * whenever the wheel sits at/over its free-speed bound, and the
             * idle brake clamps it to exactly stop-in-one-tick. In both
             * cases the stored state stayed high, so the moment the wheel
             * came back under the bound (load rise, or the brake releasing
             * as |w| decayed) the full pre-shaping torque was reinstated in
             * a single tick with no ramp — exactly the 0->stall step the
             * slew exists to prevent, reintroduced through the back door
             * the moment the governor or brake had clipped anything.
             *
             * The store now happens after every shaping stage, immediately
             * before the accumulator write, so the field means what its name
             * says: the torque banked into the axle on the previous tick. */
        }
        /* Free-speed governor: a motor cannot push its wheel past free
         * speed under its own power. Below free speed torque is untouched
         * (breakaway needs full stall). Only OUTWARD push past the bound
         * is clipped (diode): no reversing slam, no limit cycle.
         * DESPOT-FIX: added 5% hysteresis (1.1 * 1.05 = 1.155x free speed)
         * to prevent chatter at the bound — at exactly the bound the
         * implicit solve already pulls back; the diode only catches true
         * runaway. Below wfree, full stall torque for breakaway.
         * DESPOT-2026-09-28 (math lie, was spec-fixed): the bound was
         * |spec_free|*1.155 at every voltage — under sag (10 V) the true
         * no-load point is 0.83x spec, so the diode permitted ~39% past
         * true free before engaging (8% overshoot at fresh pack). The
         * bound is now the voltage-scaled no-load point w_free(V) =
         * Vterm/(kv*gear) with the same 1.155 hysteresis; spec survives
         * only as the fallback when Kv is degenerate. */
        {
            const motor *gov_m = &robot -> wheel_motors [i];
            float wfree = fabsf (gov_m -> free_speed_rad_s) * 1.155f;
            if (gov_m -> kv > 0.0f && gov_m -> gear_ratio > 0.0f && isfinite (terminal_voltage) &&
                terminal_voltage > 0.0f) {
                float wv = terminal_voltage / (gov_m -> kv * gov_m -> gear_ratio) * 1.155f;
                if (isfinite (wv) && wv > 0.0f) { wfree = wv; }
            }
            if (wfree > 0.0f && torque > 0.0f && wheel_speed > wfree) { torque = 0.0f; } else if (wfree > 0.0f && torque < 0.0f && wheel_speed < -wfree) { torque = 0.0f; }
            /* DESPOT-2026-10-04 (governor foldback TRIED AND REVERTED):
             * ramping torque to zero across [wfree/1.155, wfree] instead of
             * the diode bang delayed the harsh-abuse tilt blowup slightly
             * (first 10° at the same tick, flip at 1530 vs 1380) but did not
             * prevent it — the pump is not (only) the governor edge (also
             * tried: reaction projection, beta 0.3, mount-frame axle,
             * observer freeze, proportional cut, finer slew; cut also moved
             * tank/drive gates and was reverted for that). The diode stays
             * by design (see above); the blowup is recorded as a frontier
             * in KNOWN_FAILURES.md, proven pre-existing on the fully
             * pre-change tree. */
        }
        /* MFS_145_IDLE_BRAKE: back-EMF braking is a damper — it brings a coasting
         * wheel to rest and can never reverse it (no back-EMF once stopped).
         * DESPOT-2026-10-04 (ping-pong fix): the clamp used to be sized for
         * an EXACT stop in one tick (I*|w|/dt). That assumes the brake acts
         * alone — but contact friction and joint impulses act in the same
         * tick, so brake-plus-contact overshot past zero every tick and the
         * next tick braked the reversal: measured ±34 rad/s wheel-speed
         * ping-pong forever at zero command, hammering the revolute joints
         * until axles visibly tilted (15°). The clamp is now HALF the
         * stop-in-tick value: geometric decay (no overshoot possible no
         * matter what contact adds — contact itself never overshoots), so
         * the wheel converges instead of alternating. Airborne (no contact
         * help) still stops geometrically in ~10 ticks. */
        if ((fabsf (robot -> wheel_motors [i].command) < 0.05f) && ((torque * wheel_speed) < 0.0f)) {
            float mfs_i_axle = 0.5f * wheel -> mass * r_run * r_run;
            if (mfs_i_axle > 0.0f) {
                float mfs_max_brake = 0.5f * mfs_i_axle * fabsf (wheel_speed) / dt;
                if (fabsf (torque) > mfs_max_brake) { torque = (torque > 0.0f) ? mfs_max_brake : -mfs_max_brake; }
            }
        }
        /* DESPOT-2026-10-21 (FLOOR-BUDGET BRAKE CAP): at/short-stop the
         * passive regen damper planned the full short-circuit torque
         * (measured tq -3.727 N·m at cmd 0 = -74 N of floor demand at
         * r=0.05) while the grounded tyre can only transmit MU*N per
         * wheel-weight-share (~19.4 N = 0.97 N·m): the excess impulsive
         * spin-down kicked the revolute joints and nose-dived the chassis
         * into the floor from a 1.2 m/s cruise (measured pitch -0.37 rad,
         * y 0.182 -> 0.103 skid-on-chassis). A brake cannot ask the floor
         * for more than the tyre's friction cone; clamp the REGENERATIVE
         * (opposing-motion) torque to MU * (total mass·g / wheels) * r.
         * Commanded MOTORIZED torque (driving) is untouched, as is the
         * airborne idle brake above (no floor to cap it). */
        if (torque * wheel_speed < 0.0f) {
            int ch_idx = robot -> chassis_body;
            if ((ch_idx >= 0) && (ch_idx < world -> body_count)) {
                float brake_mass = world -> bodies [ch_idx].mass;
                for (int mk = 0; mk < robot -> wheel_count; mk++) {
                    int wmk = robot -> wheel_bodies [mk];
                    if ((wmk >= 0) && (wmk < world -> body_count)) { brake_mass += world -> bodies [wmk].mass; }
                }
                float g_brake = 9.80665f;
                {
                    const mpe_config_t *wcfg = mpe_world_cfg (world);
                    if (wcfg && isfinite (wcfg -> world.gravity)) { g_brake = fabsf (wcfg -> world.gravity); }
                }
                float n_share = brake_mass * g_brake / (float) (robot -> wheel_count > 0 ? robot -> wheel_count : 1);
                float brake_cap = MFS_MECANUM_ANALYTIC_MU * n_share * r_run;
                if (isfinite (brake_cap) && brake_cap > 0.0f && fabsf (torque) > brake_cap) {
                    torque = (torque > 0.0f) ? brake_cap : -brake_cap;
                }
            }
        }
        /* DESPOT-2026-12-21 (MOTOR-III steps b/c): motoring torque
         * budget at the contact cone, mecanum only. With the banked
         * observer reference (below) the shipped raw-reference
         * feathering is gone, so full electrical torque breaks the
         * cone instantly (13.7:1 stall 1.83 > cone ~0.97 N.m) and the
         * burnout cut duty-cycle loses the haul to any static load
         * (measured thermal_137 phase B mean_I 3.62 -> 0.26 A uncapped).
         * Cap DRIVING torque at the cone-transmissible value while
         * grounded (same contact gate scale as the traction cut);
         * regen/braking keeps its existing floor-budget cap above.
         * Mecanum only: tank stall endpoint is a motor-model gate
         * (engine contact cone owns tank traction), not a tire limit
         * this cap may rewrite. */
        if (robot -> drivetrain_type == FTC_DRIVETRAIN_MECANUM && fabsf (robot -> wheel_motors [i].command) >= 0.05f) {
            float wb = wheel -> position.y - r_run;
            if (wb <= 0.05f) {
                int ch_idx2 = robot -> chassis_body;
                if ((ch_idx2 >= 0) && (ch_idx2 < world -> body_count)) {
                    float drive_mass = world -> bodies [ch_idx2].mass;
                    for (int mk2 = 0; mk2 < robot -> wheel_count; mk2++) {
                        int wmk2 = robot -> wheel_bodies [mk2];
                        if ((wmk2 >= 0) && (wmk2 < world -> body_count)) { drive_mass += world -> bodies [wmk2].mass; }
                    }
                    float g_drive = 9.80665f;
                    {
                        const mpe_config_t *wcfg2 = mpe_world_cfg (world);
                        if (wcfg2 && isfinite (wcfg2 -> world.gravity)) { g_drive = fabsf (wcfg2 -> world.gravity); }
                    }
                    float n_share_d = drive_mass * g_drive / (float) (robot -> wheel_count > 0 ? robot -> wheel_count : 1);
                    float drive_cap = MFS_MECANUM_ANALYTIC_MU * n_share_d * r_run;
                    if (isfinite (drive_cap) && drive_cap > 0.0f && fabsf (torque) > drive_cap) {
                        /* only cap motoring direction (same sign as command) */
                        if ((torque > 0.0f) == (robot -> wheel_motors [i].command > 0.0f)) {
                            torque = (torque > 0.0f) ? drive_cap : -drive_cap;
                        }
                    }
                }
            }
        }
        /* DESPOT-2026-10-02: bank the DELIVERED torque into the slew state
         * here, after the governor diode and the idle brake, not before
         * them (see the slew block above for why the old position made
         * wheel_applied_torque a fiction). This is the value the next tick
         * slews from, so it must be the value that actually reached the
         * axle accumulator below. */
        robot -> wheel_applied_torque [i] = isfinite (torque) ? torque : 0.0f;
        /* DESPOT-2026-12-21 (MOTOR-III step b): banked observer
         * reference — tau_exp_prev is the post-shaping DELIVERED torque
         * (this bank), not the raw explicit twin motor.c publishes.
         * The observer therefore books only true external load, not
         * shaping losses (traction scale / slew / governor / brake
         * caps). The composite path now uses the same banked reference
         * (2026-12-22) with its matching closure gain and rolling-spin
         * damping mirror in ftc_robot_drive_composite: see
         * KNOWN_FAILURES MOTOR-III landing record. */
        robot -> wheel_motors [i].tau_exp_prev = robot -> wheel_applied_torque [i];
        /* Apply the motor torque about the real axle, as a TORQUE COUPLE:
         * +tau on the hub, -tau on the chassis. A motor is two bodies acting
         * on each other, so the reaction is not optional - applying tau to the
         * hub alone (as this did) injects angular momentum from nowhere and
         * lets the chassis yaw for free under straight-line drive. */
        wheel -> torque_accumulator = vector3_addition (wheel -> torque_accumulator, vector3_scaling (axle, torque));
#ifndef MFS_NO_TORQUE_COUPLE
        if ((robot -> chassis_body >= 0) && (robot -> chassis_body < world -> body_count)) {
            rigidbody *chassis = &world -> bodies [robot -> chassis_body];
            chassis -> torque_accumulator =
                vector3_subtraction (chassis -> torque_accumulator, vector3_scaling (axle, torque));
            /* Equal-and-opposite, so the chassis cannot be spun by its own
             * drivetrain any more than a real chassis would be. */
        }
#endif
        /* MFS_PORT_V15S: the parked core wheel-lock loop (and its
         * driven_this_tick gate) is gone; driven wheels are kept awake
         * directly below instead. */
        rigidbody_wake (wheel); /* MPE_FTC_078: keep driven wheels awake so motor torque is applied */
        /* Rollers are the bodies actually in contact, so they must be awake
         * too or sleep freezes the entire traction path while the (lighter,
         * contact-free) hub keeps running. */
        for (int k = 0; k < robot -> roller_count [i]; k++) {
            int rb = robot -> roller_bodies [i][k];
            if (rb >= 0 && rb < world -> body_count) { rigidbody_wake (&world -> bodies [rb]); }
        }
#if !defined(MECANUM_USE_RAIL_CONTACT)
        /* DESPOT-2026-09-26 QUASI-STATIC ROLLER BEARING (honest label).
         * MFS-STRAFE-A 2026-09-28: runs only in ARTICULATED mode
         * (mecanum_analytic false). Analytic mode builds zero rollers,
         * so the loop below no-ops and the wheel-level Coulomb force in
         * drivetrain_mecanum_analytic carries lateral instead. Kept for
         * the forensics build.
         *
         * What this is: the roller spin DOF has time constant ~1ms
         * (I_roller ~2.5e-7 kg.m^2 over bearing/contact stiffness), far below
         * the 16.7ms tick. Explicit integration at 60Hz is unconditionally
         * unstable there (Kp*dt/I ~6.7 for the old Kp=1e-4 corrector), and
         * the Gauss-Seidel contact chain (ground->roller->bearing->hub,
         * 8 rollers x 4 wheels in one island at 128 iters) never converges
         * the lateral component (measured strafe 0.002-0.014m vs >0.3m
         * required). So the bearing spin is solved QUASI-STATICALLY: the
         * massless-roller limit omega_eq = -v_perp/r, imposed kinematically.
         * Contacts still carry ALL force (no chassis force is ever injected;
         * grep for sin45 chassis injection returns nothing) — only the spin
         * VELOCITY about the bearing axis is prescribed, exactly as a
         * singular-perturbation (stiff-DOF-slaved) model does.
         *
         * What was a LIE before: the old comment claimed "emergent from real
         * contacts, nothing computes a lateral force" while this block
         * teleported roller spin every tick AND computed a Kp corrector that
         * was never applied (dead tau_correct variable). The dead corrector
         * is deleted; the prescription below is labeled for what it is.
         *
         * Equilibrium: omega_roller = -v_rim_perp / r_roller,
         * v_rim_perp = (omega_wheel_intended x r_vec) . n_perp.
         * omega_wheel_intended = command * free_speed (open-loop: the
         * prescription cannot feed back through wheel dynamics).
         * DESPOT-2026-09-26: measured-hub-speed prescription was tried and
         * REVERTED same-day (strafe -0.06, wrong sign, same dead magnitude;
         * command-based gives +0.01, correct sign). Neither prescription
         * transmits lateral: the 5-link ground->roller->bearing->hub chain
         * does not converge in GS-128 (measured 0.002-0.014 m across an
         * axis sweep), so strafe magnitude is a SOLVER frontier, not a
         * prescription-source question. Command-based stays (sign-correct,
         * feedback-free); see KNOWN FAILURE note in readme.md. */
        for (int k = 0; k < robot -> roller_count [i]; k++) {
            int rb = robot -> roller_bodies [i][k];
            if (rb < 0 || rb >= world -> body_count)
                continue;
            rigidbody *roller = &world -> bodies [rb];
            /* Roller spin axis in world space: roller's local +X is its cylinder axis. */
            vector3 spin_axis = vector4_rotate_to_vector3 (roller -> orientation, (vector3) {1.0f, 0.0f, 0.0f});
            float spin_len_sq = vector3_length_squared (spin_axis);
            if (!(spin_len_sq > 1e-12f) || !isfinite (spin_len_sq))
                continue;
            spin_axis = vector3_scaling (spin_axis, 1.0f / sqrtf (spin_len_sq));
            /* Perpendicular direction in XZ plane: n_perp = (sin, 0, -cos). */
            vector3 n_perp = {spin_axis.x, 0.0f, -spin_axis.z};
            float n_perp_len_sq = vector3_length_squared (n_perp);
            if (!(n_perp_len_sq > 1e-12f) || !isfinite (n_perp_len_sq))
                continue;
            n_perp = vector3_scaling (n_perp, 1.0f / sqrtf (n_perp_len_sq));
            int wb = robot -> wheel_bodies [i];
            if (wb < 0 || wb >= world -> body_count)
                continue;
            rigidbody *wheel = &world -> bodies [wb];
            vector3 r_vector = vector3_subtraction (roller -> position, wheel -> position);
            /* Intended wheel angular velocity from motor command (open-loop;
             * see block header for why measured-speed was reverted). */
            float intended_speed = robot -> wheel_motors [i].command * robot -> wheel_motors [i].free_speed_rad_s;
            if (!isfinite (intended_speed))
                continue;
            vector3 omega_wheel = vector3_scaling (axle, intended_speed);
            vector3 v_rim = vector3_cross (omega_wheel, r_vector);
            float v_perp = vector3_dot (v_rim, n_perp);
            float omega_eq = -v_perp / MECANUM_ROLLER_RADIUS;
            if (!isfinite (omega_eq))
                continue;
            /* DESPOT-2026-09-26: quasi-static prescription (see block header).
             * Full-vector overwrite (spin + wobble) is kept INTENTIONALLY:
             * a spin-component-only variant was measured and flipped strafe
             * sign with no magnitude gain, so the preserved "wobble" was
             * solver noise, not signal. The old dead Kp corrector
             * (computed, never applied) is deleted, not resurrected: at
             * Kp=1e-4, Kp*dt/I ~6.7 is explicitly unstable, and any smaller
             * gain is irrelevant next to the kinematic prescription. */
            roller -> angular_velocity = vector3_scaling (spin_axis, omega_eq);
        }
#endif
    }  /* close per-wheel for loop (articulated path only) */
    }  /* close else { composite vs articulated drive } */
}
void ftc_robot_set_wheel_commands (ftc_robot *robot, const float *commands, int count) {
    if (!robot) { return; }
    int n = (count < robot -> wheel_count) ? count : robot -> wheel_count;
    for (int i = 0; i < n; i++) {
        float cmd = commands [i];
        if (cmd > 1.0f) { cmd = 1.0f; }
        if (cmd < -1.0f) { cmd = -1.0f; }
        robot -> wheel_motors [i].command = cmd;
    }
}
void ftc_robot_set_brake (ftc_robot *robot, int on) {
    if (!robot) { return; }
    robot -> brake = (on != 0) ? 1 : 0;
    if (robot -> brake) {
        for (int i = 0; i < robot -> wheel_count; i++) {
            robot -> wheel_motors [i].command = 0.0f;
        }
    }
}
void ftc_robot_set_mecanum_analytic_default (int on) {s_mecanum_analytic_default = (on != 0) ? 1 : 0;}
void ftc_robot_get_position (physics_world *world, ftc_robot *robot, float *px, float *py, float *pz) {
    if ((!world) || (!robot)) { return; }
    int idx = robot -> chassis_body;
    if ((idx < 0) || (idx >= world -> body_count)) { return; }
    if (px) { *px = world -> bodies [idx].position.x; }
    if (py) { *py = world -> bodies [idx].position.y; }
    if (pz) { *pz = world -> bodies [idx].position.z; }
}
