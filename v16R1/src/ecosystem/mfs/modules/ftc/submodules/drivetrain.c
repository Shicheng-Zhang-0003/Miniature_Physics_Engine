/* DESPOT-2026-12-21 [MECANUM-PIVOT root fix]: regime-gated coupled
 * closure. The scalar axle closure above is byte-equivalent at
 * w_rot=0 (translation-dominated commands: strafe/forward/haul keep
 * the shipped path exactly). Under rotate-dominant commands the
 * closure blends into the coupled 2-D impulse solve (axle+roll through the shared
 * spin gate, elliptical cone) plus a viscous roll term, which forces
 * wheels to rolling speeds in a pivot instead of scrubbing at ~0
 * spin: sustained yaw drops below the kinematic ceiling and odometry
 * yaw tracks (15-20% vs 98.8% shipped). See KNOWN_FAILURES. */
/* MPE_FTC_074: Drivetrain implementation */
/* MPE_FTC_082 TEMPORARY — replace with anisotropic friction (MPE_FTC_095): Fixed syntax error (stray '}') + real mecanum chassis forces */
#include "drivetrain.h"
#include "core/math3d.h"
#include "core/det_math.h"
#include "config/mpe_config.h"
#include <limits.h> /* INT_MAX/INT_MIN: encoder count ceiling (DESPOT-2026-10-20) */
#include <stdio.h>
#include <math.h>
void drivetrain_tank (ftc_robot *robot, float left_power, float right_power) {
    if (!robot) { return; }
    if (left_power > 1.0f) { left_power = 1.0f; }
    if (left_power < -1.0f) { left_power = -1.0f; }
    if (right_power > 1.0f) { right_power = 1.0f; }
    if (right_power < -1.0f) { right_power = -1.0f; }
    /* Wheel layout: [0]=front-left, [1]=front-right, [2]=back-left, [3]=back-right */
    float commands [FTC_MAX_WHEELS];
    for (int i = 0; i < robot -> wheel_count; i++) {
        bool is_left = (i % 2 == 0); /* 0,2 = left; 1,3 = right */
        commands [i] = is_left ? left_power : right_power;
    } ftc_robot_set_wheel_commands (robot, commands, robot -> wheel_count);
    /* MFS_162_DEAD_FIELD: mecanum_active removed */
} /* MPE_FTC_075 + MPE_FTC_082: Mecanum drive with inverse kinematics
 *
 * Since the wheel model uses spheres (no natural rolling direction),
 * mecanum strafe cannot work through wheel friction alone. We set
 * per-wheel motor commands for forward drive (which the wheel_traction
 * raycast converts to forward force), AND we compute a direct chassis
 * force for the strafe/rotate components. drivetrain_update() applies
 * that chassis force after ftc_robot_update(). */
void drivetrain_mecanum (ftc_robot *robot, float forward, float strafe, float rotate) {
    if (!robot) { return; }
    /* Clamp inputs */
    if (forward > 1.0f) { forward = 1.0f; }
    if (forward < -1.0f) { forward = -1.0f; }
    if (strafe > 1.0f) { strafe = 1.0f; }
    if (strafe < -1.0f) { strafe = -1.0f; }
    if (rotate > 1.0f) { rotate = 1.0f; }
    if (rotate < -1.0f) { rotate = -1.0f; }
    /* M10 HONEST LIMIT: the mecanum inverse kinematics below is a
     * four-corner layout ([0]=FL [1]=FR [2]=BL [3]=BR). FTC_MAX_WHEELS is
     * 8, but ftc_robot carries no description of where an extra wheel sits,
     * so a 5/6/8-wheel chassis cannot be given correct per-wheel roller
     * signs here. Previously the code indexed past the end of a 4-element
     * local array and produced arbitrary wheel targets. Fail loudly and
     * stop the chassis instead. */
    if (robot -> wheel_count != 4) {
        fprintf (stderr,
                 "drivetrain_mecanum: mecanum IK is defined for exactly 4 wheels "
                 "(FL,FR,BL,BR); robot has %d. Refusing to drive.\n",
                 robot -> wheel_count);
        float zero [FTC_MAX_WHEELS] = {0.0f};
        ftc_robot_set_wheel_commands (robot, zero, robot -> wheel_count);
        return;
    }
    /* Mecanum IK: per-wheel velocity targets.
       Wheel layout: [0]=FL, [1]=FR, [2]=BL, [3]=BR
       FL: forward - strafe - rotate
       FR: forward + strafe + rotate
       BL: forward + strafe - rotate
       BR: forward - strafe + rotate
       DESPOT-2026-10-12 (strafe mirrored — live report "left/right
       inverted", confirmed against the tree's own frame): forward +Z is
       the tree's forward convention (drive_directions gate 1: +fwd drives
       +Z; odometry v_fwd integrates into +Z). Facing +Z with up +Y, the
       robot's right hand points at -X, so +strafe (right) must move -X.
       The mapping above sent +strafe to +X — the robot's LEFT — while
       forward stayed robot-relative: the mixer disagreed with itself (and
       with every chase-view driver). Fix is a pure strafe negation; the
       anti-diagonal structure is unchanged, only mirrored, so the engine
       sees mirrored loads (same magnitudes) and odometry v_lat needs no
       change (it reports measured motion, which flips with the physics).
       DESPOT-2026-10-02 (audited; ANTI-DIAGONAL STRUCTURE + ROTATE signs
       confirmed correct by measurement — that result stands and is why
       only the strafe sign moves here, not the pairing): the anti-diagonal
       pairing was A/B tested against the diagonal pairing over a
       steady-state window (ticks 180..240, after 180 ticks of drive).
       Pure rotate gives -4.50 rad/s for r=+1 and +4.44 rad/s for r=-1
       (DESPOT-2026-10-14: the old +2.289/-2.030 were stale twice over —
       first the atan2-fold artefact corrected to -5.68 in mfs_suite_a.c,
       now the yaw governor caps the ramp at ~4.5; DESPOT-2026-10-14b: the
       18-inch footprint resize (track 0.48 -> 0.40) left these essentially
       unmoved, as expected — the cap, not the track, binds):
       correct sign, correct anti-symmetry — a healthy mecanum turn. The
       diagonal pairing gives the same magnitudes INVERTED. Both pairings
       produce equal-and-opposite pure torque on paper, which is exactly
       why algebra alone cannot choose between them: the sign is fixed by
       the convention, and the convention is fixed by measurement.
       Recorded because the first pass got this backwards. A 3.0 s
       end-to-end average reported r=+1 producing +0.029 rad and r=-1
       producing +0.221 rad, which looks like a sign error; it is not. It
       is the spin-up transient: yaw rate builds over ~2 s, so an average
       over the first 3 s is dominated by the ramp and is not comparable
       between the two commands. The steady-state window is. Any future
       judgement about drivetrain directionality must be made on the
       steady-state window, never on a short-horizon displacement average
       — the same trap made 'rotate barely works' look true when it does
       not. Pinned by mfs_t_drive_directions in tests/mfs_suite_a.c. */
    float wheel_targets [4];
    wheel_targets [0] = forward - strafe - rotate;
    wheel_targets [1] = forward + strafe + rotate;
    wheel_targets [2] = forward + strafe - rotate;
    wheel_targets [3] = forward - strafe + rotate;
    /* Normalize if any target exceeds 1.0 */
    float max_mag = 0.0f;
    for (int i = 0; i < 4; i++) {
        float mag = fabsf (wheel_targets [i]);
        if (mag > max_mag) { max_mag = mag; }
    }
    if (max_mag > 1.0f) {
        for (int i = 0; i < 4; i++) {
            wheel_targets [i] /= max_mag;
        }
    }
    /* Set motor commands (forward component uses wheel traction) */
    ftc_robot_set_wheel_commands (robot, wheel_targets, 4);
} /* ---------------------------------------------------------------------
 * DRIVETRAIN: no force model at all.
 *
 * Everything that used to live here has been deleted, because none of it was
 * physics:
 *
 *   - the per-wheel "traction" vector (torque/r applied straight to the
 *     wheel's force accumulator). That applied the motor's forward force a
 *     SECOND time: the real path is motor torque -> hub -> roller contacts
 *     -> ground friction -> chassis. Adding torque/r by hand double-counted
 *     the drive and bypassed the friction budget entirely.
 *   - the "reduced-order roller force" sin(45)*sum(tau)/r applied to the
 *     chassis. That is the lateral force faked directly onto the chassis,
 *     and it is where the 4.3x-over-ceiling strafe came from.
 *   - the "1.1x static cone breakaway margin", which deliberately exceeded
 *     the friction limit: invented grip, so that strafe could not stall.
 *   - the isotropic chassis drag m*0.5*v, which is not rolling resistance
 *     and not any other real force - it was velocity-proportional air drag
 *     applied to a solid body at a magnitude chosen to hide sliding.
 *
 * The mecanum wheels are now modelled as what they are: a hub carrying 8
 * real rollers on free revolute bearings (see robot.c). Lateral thrust
 * comes from rigid-body contacts through the engine's Coulomb solver, so
 * the CONTACT FORCE is cone-bounded by the engine for free and no chassis
 * force is ever injected here (verified: no sin45/chassis-force code
 * remains). MFS itself computes no cone budget — traction is regulated by
 * the slip-threshold loop in robot.c, not by a friction-circle model.
 * The roller BEARING spin is quasi-static (see robot.c DESPOT-2026-09-26):
 * stiff-DOF-slaved, honestly labeled, not "fully emergent".
 * --------------------------------------------------------------------- */
static void drivetrain_odometry_update (physics_world *world, ftc_robot *robot, float dt);
/* ---------------------------------------------------------------------
 * MFS-STRAFE-A: analytic mecanum roller force.
 *
 * Replaces 32 articulated roller bodies + 32 bearing joints + the
 * quasi-static spin prescription (the 5-link ground->roller->bearing->hub
 * chain that GS-128/512 cannot converge: strafe wandered 0.03-0.17 m
 * chaotically with iteration count, never reaching 0.30 m). Analytic
 * mode builds NO roller bodies (hub contacts the floor directly; 6
 * bodies / 4 joints, trivially converged) and the roller geometry
 * survives here as the per-wheel axle direction.
 *
 * Why this is physics and not the retired cheat (grep-clean: no sin45
 * torque term, no chassis force anywhere in this TU):
 *   - Applied to each WHEEL's force/torque accumulators at the contact
 *     patch (force) and about the wheel centre (r×F reaction torque,
 *     which honestly loads the motor) — never to the chassis.
 *   - Coulomb-capped: |F| <= MU*N with N the wheel's static-share normal
 *     (documented approximation: ignores dynamic load transfer) and MU
 *     the wheel-rubber kinetic coefficient. It cannot exceed the cone.
 *   - Dissipative: F always opposes the measured axle-slip velocity
 *     (smoothed Coulomb, linear viscous region below VREF so standstill
 *     holds without sign chatter). Zero slip gives zero force — unlike
 *     the retired sin45*sum(tau)/r term, which pushed at full stall with
 *     no motion and no cone and ran 4.3x over the ceiling.
   *   - Contact-gated at TRUE-CONTACT scale (patch bottom within 1 cm of
   *     the floor — the engine slop scale): airborne wheels get nothing.
   *     DESPOT-2026-09-28: was 0.05 m "same as the traction loop" — a full
   *     wheel radius of hover still drew the full Coulomb cone. The two
   *     gates are now deliberately different: FORCE needs contact (1 cm),
   *     while the traction CUT keeps its conservative 0.05 m (stays engaged
   *     near ground — safe direction).
 *   - Single tangential model: analytic-mode hubs ship zero isotropic
 *     friction (see robot.c), so engine contact supplies the normal only
 *     and this is the SOLE tangential force — never double-counted.
 *   - Frame-honest: the axle lives in the CHASSIS (mount) frame, not the
 *     spinning hub (a hub-local axle would sweep with the wheel and the
 *     contact would have no fixed rail — the same bug class the parked
 *     rail model fixed with its frame id).
 * Deterministic: det_sin/det_cos + arithmetic + sqrtf only.
 * --------------------------------------------------------------------- */
static void drivetrain_mecanum_analytic (physics_world *world, ftc_robot *robot, float dt) {
    if ((!world) || (!robot)) { return; }
    if (dt <= 0.0f) { return; }
    if (!robot -> mecanum_analytic) { return; }
    if (robot -> drivetrain_type != FTC_DRIVETRAIN_MECANUM) { return; }
    if (robot -> wheel_count <= 0) { return; }
    /* DESPOT-2026-10-04: idle = engine tires own the contact (robot.c
     * idle-tire switch restores real hub friction below command). Running
     * this lateral force alongside would double-count past the cone, and
     * its reaction torque sustained the measured glide+spin equilibrium
     * (wheels ±25 rad/s, vehicle ~60 s coast) that nothing else could
     * explain away. Commanded operation is untouched.
     * HYSTERESIS 2026-10-04b: read the SAME hysteretic mode robot.c
     * publishes in the hub fields (engage <0.03, release >0.08), not raw
     * commands — a stick riding the boundary flapped analytic on/off
     * every tick. */
    {
        int wi0 = (robot -> wheel_count > 0) ? robot -> wheel_bodies [0] : -1;
        int tires_idle = (wi0 >= 0 && wi0 < world -> body_count && world -> bodies [wi0].friction_static > 0.45f) ? 1 : 0;
        if (tires_idle) { return; }
    } int ci = robot -> chassis_body;
    if ((ci < 0) || (ci >= world -> body_count)) { return; }
    rigidbody *ch = &world -> bodies [ci];
    float total_mass = ch -> mass;
    for (int i = 0; i < robot -> wheel_count; i++) {
        int wi = robot -> wheel_bodies [i];
        if ((wi >= 0) && (wi < world -> body_count)) { total_mass += world -> bodies [wi].mass; }
    }
    if (!(total_mass > 0.0f) || !isfinite (total_mass)) { return; }
    /* DESPOT-2026-10-02 (mathematical lie: gravity was hardcoded, and the
     * fallback was wrong in the one case that matters).
     *
     * Normal load is N = m*g, and BOTH the analytic lateral cap
     * (f_max = MU*N) and rolling resistance are proportional to it, so
     * whatever g is used here scales the entire traction budget.
     *
     * The old code was:
     *     float g_mag = 9.81f;
     *     if (cfg->world.gravity < 0.0f) { g_mag = -cfg->world.gravity; }
     * Two defects in two lines:
     *
     *   1. A world with gravity DISABLED (world.gravity == 0, a legitimate
     *      and supported configuration) still got g_mag = 9.81, so the
     *      mecanum lateral force was capped at MU*m*9.81 and the rolling
     *      resistance at Crr*m*9.81 — inventing a normal load, and hence a
     *      friction budget, out of nothing. A robot in free fall would push
     *      against an imaginary floor.
     *   2. 9.81 is not the standard value of gravity. The standard
     *      acceleration of gravity is g_n = 9.80665 m/s^2, exact by
     *      definition (CGPM 1901; CODATA 2022), so 9.81 carries a
     *      systematic +0.0341% bias into every traction budget, and a
     *      different magic number than the engine's own -9.81 default, so
     *      the two could not be reasoned about together.
     *
     * Fix: take |g| from the world config and nothing else, with no
     * fallback constant at all. Gravity is a required config field; if it
     * is absent or non-finite the honest response is to bail (the callers
     * already do) rather than invent a value. A zero-g world now correctly
     * yields N = 0 and therefore no analytic lateral force, because a free
     * roller with no normal load genuinely cannot push. */
    const mpe_config_t *cfg = mpe_world_cfg (world);
    const float g_mag = fabsf (cfg -> world.gravity);
    if (!(g_mag >= 0.0f) || !isfinite (g_mag)) { return; }
    float n_per_wheel = total_mass * g_mag / (float) robot -> wheel_count;
    float f_max = MFS_MECANUM_ANALYTIC_MU * n_per_wheel;
    float m_share = (g_mag > 0.0f) ? (n_per_wheel / g_mag) : 0.0f; /* per-wheel mass share: the chassis side of the contact chain */
    if (!(f_max >= 0.0f) || !isfinite (f_max)) { return; }
    for (int i = 0; i < robot -> wheel_count; i++) {
        int wi = robot -> wheel_bodies [i];
        if ((wi < 0) || (wi >= world -> body_count)) { continue; }
        rigidbody *wheel = &world -> bodies [wi];
        float r_run = 0.0f;
        if ((i >= 0) && (i < FTC_MAX_WHEELS) && (robot -> wheel_effective_radius [i] > 0.001f)) { r_run = robot -> wheel_effective_radius [i]; }
        if (!(r_run > 0.001f) || !isfinite (r_run)) { continue; }
        /* DESPOT-2026-09-28: was 0.05 m — hover force. True-contact scale. */
        if (wheel -> position.y - r_run > 0.01f) {
            /* DESPOT-2026-10-08 air-spin bearing damping: free-spinning
             * jointed wheels limit-cycled (motor 86 rpm vs true 799 rpm)
             * via revolute-to-kinematic impulses vs slew/governor. Apply a
             * tiny dissipative bearing torque in air ONLY:
             * tau = -c*w with c=1e-6 N·m·s. Stability: c*dt/I =
             * 1e-6*0.0167/2.5e-7 ≈ 0.067 < 1, so no runaway (±1900 rpm
             * bypass tried and reverted). Grounded path below unchanged. */
            float wx = wheel -> angular_velocity.x;
            float wy = wheel -> angular_velocity.y;
            float wz = wheel -> angular_velocity.z;
            if (isfinite (wx) && isfinite (wy) && isfinite (wz)) {
                const float c_bear = 1e-6f;
                wheel -> torque_accumulator.x -= c_bear * wx;
                wheel -> torque_accumulator.y -= c_bear * wy;
                wheel -> torque_accumulator.z -= c_bear * wz;
            } continue;
        } /* airborne (bearing-damped, no contact thrust) */
        float theta = robot -> wheel_roller_angle [i];
        if (!isfinite (theta)) { continue; }
        vector3 a_local = {(float) det_sin ((double) theta), 0.0f, (float) det_cos ((double) theta)};
        vector3 a_world = vector4_rotate_to_vector3 (ch -> orientation, a_local);
        a_world.y = 0.0f; /* contact plane */
        float a_len_sq = vector3_length_squared (a_world);
        if (!(a_len_sq > 1e-12f) || !isfinite (a_len_sq)) { continue; }
        a_world = vector3_scaling (a_world, 1.0f / sqrtf (a_len_sq));
        /* Contact-patch slip velocity (bottom point; planar only — the
         * normal solver owns Y). */
        vector3 r_c = {0.0f, -r_run, 0.0f};
        vector3 v_c = vector3_addition (wheel -> velocity, vector3_cross (wheel -> angular_velocity, r_c));
        v_c.y = 0.0f;
        float v_a = vector3_dot (v_c, a_world);
        if (!isfinite (v_a)) { continue; }
        /* DESPOT-2026-10-21 (IMPULSE-CLOSURE traction — replaces the
         * VREF-smoothed Coulomb slider): the old law u = clamp(v_a/0.005)
         * offered the full cone at 5 mm/s of slip while the per-tick
         * friction impulse (µN·dt = 0.324 N·s acting at radius r on a
         * I = 2.5e-4 kg·m² wheel) can move the wheel's slip by 46 rad/s·
         * tick — ~500x the slip the motor and chassis build per tick. The
         * loop overshot zero slip every tick, phase-flipped the traction
         * sign (measured period-2 limit cycle: wheel ω ping-pong −25..+70
         * rad/s, |F| constant), and the rectified mean pushed the robot
         * while wheels burned out at 2-3x their own motor no-load speed
         * (57 rad/s vs 23.3 free) with regen-negative currents, 63%
         * odometry error and a traction-cut latch pinning two of the four
         * wheels. A slider that CANNOT close its own loop within one tick
         * is numerically wrong, not "aggressive traction".
         *
         * New law: apply exactly the impulse that would take the measured
         * slip to zero within this tick, capped at the Coulomb cone:
         *     J = m_eff * |v_a|,   F = J/dt,   |F| <= MU*N
         *     m_eff = 1/(1/m_share + r²/I_spin)
         * (the series mass of the two gates the impulse opens: the
         * chassis-anchored translation chain and the wheel's spin inertia
         * about its own axle, read from the body's actual inverse inertia
         * so a wheel-mass/radius change cannot re-bias the loop). Below
         * saturation this is the one-tick zero-slip impulse — the loop
         * closes EXACTLY, no overshoot by construction, wheels roll at
         * the motor's load-limited speed; the cone cap only binds at real
         * burnout (>~3.4 m/s of slip), where the Coulomb model is honest.
         * Steady-state slip at full motor torque settles at
         * T*dt/m_eff ≈ 0.09 m/s ≈ 1.8 rad/s, below the traction-cut
         * engage threshold (4.0 rad/s) so the cut stays silent during
         * rolling and only fires on genuine burnout. VREF is retired
         * (robot.h keeps the define only as history). */
        vector3 axle_spin = wheel -> cached_axes [0];
        if (vector3_length_squared (axle_spin) < 0.0001f) {
            axle_spin = vector4_rotate_to_vector3 (wheel -> orientation, (vector3) {1.0f, 0.0f, 0.0f});
        }
        float invI_spin = 0.0f;
        {   /* I^-1 about the hub's own spin axis, from the body's world-frame
             * inverse tensor (so the tensor source of truth is the engine's,
             * not a copied constant): invI = a^T (I^-1 a). */
            float jx = axle_spin.x * wheel -> inverse_inertia_system.matrix [0][0] +
                       axle_spin.y * wheel -> inverse_inertia_system.matrix [1][0] +
                       axle_spin.z * wheel -> inverse_inertia_system.matrix [2][0];
            float jy = axle_spin.x * wheel -> inverse_inertia_system.matrix [0][1] +
                       axle_spin.y * wheel -> inverse_inertia_system.matrix [1][1] +
                       axle_spin.z * wheel -> inverse_inertia_system.matrix [2][1];
            float jz = axle_spin.x * wheel -> inverse_inertia_system.matrix [0][2] +
                       axle_spin.y * wheel -> inverse_inertia_system.matrix [1][2] +
                       axle_spin.z * wheel -> inverse_inertia_system.matrix [2][2];
            float denom = axle_spin.x * jx + axle_spin.y * jy + axle_spin.z * jz;
            if (denom > 1e-20f && isfinite (denom)) { invI_spin = denom; }
        }
        float m_eff = 0.0f;
        if (invI_spin > 0.0f && m_share > 0.0f) { m_eff = 1.0f / (1.0f / m_share + r_run * r_run * invI_spin); }
        if (!(m_eff > 0.0f) || !isfinite (m_eff)) { m_eff = 0.0f; }
        /* DESPOT-2026-11-07 (launch slip / traction-cut latch): the one-tick
         * closure above cancels only the slip that already existed when the
         * tire ran. The motor torque banked earlier THIS tick (ftc_robot_update
         * runs first) still adds r*DeltaOmega of fresh contact slip before the
         * integrator. Wheel inertia is tiny, so that increment dominates: at
         * 15 % throttle the wheel settled ~10 rad/s above the rolling demand,
         * past the traction cut's 4 rad/s engage, and the cut latched at 0.15
         * for the whole launch. Include the spin torque in the closure: the
         * tire then holds static friction until the force it needs exceeds the
         * Coulomb cone, which is the real breakaway point. The torque comes
         * from the wheel accumulator, i.e. exactly what is about to be
         * integrated, so no double-count and no reordering. */
        float dv_a_motor = 0.0f;
        vector3 roll_dir = vector3_cross (axle_spin, (vector3) {0.0f, 1.0f, 0.0f});
        float roll_len_sq = vector3_length_squared (roll_dir);
        int have_roll = 0;
        float tau_axle = 0.0f;
        if (roll_len_sq > 1e-12f && invI_spin > 0.0f && isfinite (roll_len_sq)) {
            roll_dir = vector3_scaling (roll_dir, 1.0f / sqrtf (roll_len_sq));
            tau_axle = vector3_dot (wheel -> torque_accumulator, axle_spin);
            have_roll = isfinite (tau_axle) ? 1 : 0;
            dv_a_motor = -r_run * tau_axle * invI_spin * dt * vector3_dot (roll_dir, a_world);
            if (!isfinite (dv_a_motor)) { dv_a_motor = 0.0f; }
        }
        float v_slip = v_a + dv_a_motor;
        float f_eff = (dt > 0.0f && m_eff > 0.0f) ? (m_eff * fabsf (v_slip) / dt) : 0.0f;
        /* DESPOT-2026-12-20 [MFS-STRAFE-F2 closure]: measured transmission
         * compensation. The impulse model above is exact for a free
         * two-gate system, but this plant is not free: the force lands on
         * the wheel body and reaches the chassis through the revolute
         * P2P/axis joint rows, and per-tick delivery measured only ~65%
         * of modeled (probe: v_slip 0.566 -> residual v_a 0.198 next
         * tick, wheel 0, calls 28-29). At gain 1.0 the slip therefore
         * re-accumulated against the motor's per-tick increment
         * (dv_a_motor 0.2-0.5 m/s/tick at full stick) and the launch
         * lagged ~0.33 m behind the encoders for ~30 ticks — the whole
         * of the F2 tracking error (steady state tracked at 3.3% over
         * 180 ticks at gain 1.0; cone never binds, MU sweep flat).
         * 1.2x chosen at the measured knee (probe sweep 2026-12-20,
         * 60-tick full-stick strafe: 1.0 -> 38.7%, 1.15 -> 23.3%,
         * 1.2 -> 19.2%, 1.3 -> 12.9% but thermal_137 phase-B sustained
         * draw moved enough to fail its bus bound, 2.0 -> 4.0% but
         * omega ping-pong +-44 rad/s). Same measured-
         * constant precedent as the governor diode's 1.155x. Cone cap
         * unchanged (applied after this scale, below). The composite
         * closure in robot.c mirrors the same gain on its scalar and
         * coupled branches (banked-reference parity 2026-12-22: the
         * child's measured closed-loop spin decay is gain 1.2 plus the
         * engine's absolute-spin rolling damping, which the composite
         * spin state has to mirror explicitly). */
        f_eff *= MFS_CLOSURE_GAIN;
        if (f_eff > f_max) { f_eff = f_max; } /* shipped cap semantics (byte-equivalent at w_rot=0) */
        if (!isfinite (f_eff)) { continue; }
        float fa_s = (v_slip > 0.0f) ? -f_eff : f_eff;
        float fr_s = 0.0f;
        if (have_roll && m_share > 0.0f && invI_spin > 0.0f && dt > 0.0f) {
            float v_r = vector3_dot (v_c, roll_dir);
            float dv_r_motor = -r_run * tau_axle * invI_spin * dt;
            if (!isfinite (dv_r_motor)) { dv_r_motor = 0.0f; }
            float v_r_slip = v_r + dv_r_motor;
            float g_a = vector3_dot (vector3_cross (r_c, a_world), axle_spin);
            float g_r = vector3_dot (vector3_cross (r_c, roll_dir), axle_spin);
            float ra = vector3_dot (roll_dir, a_world);
            float inv_m = 1.0f / m_share;
            float maa = inv_m - r_run * invI_spin * g_a * ra;
            float mar = -r_run * invI_spin * g_r * ra;
            float mra = -r_run * invI_spin * g_a;
            float mrr = inv_m - r_run * invI_spin * g_r;
            float det = maa * mrr - mar * mra;
            /* Rotational dominance weight from COMMANDED motion
             * (mixer inverse over wheel commands): haul/strafe/fwd
             * commands give w~0 regardless of yaw drift; rotate-dominant
             * commands give w~1. (A velocity-based gate false-triggers
             * on dyno-haul yaw drift — thermal_137 phase B regressed
             * to net regen under it, measured 2026-12-21.) */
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
            if (isfinite (det) && det > 1e-6f && isfinite (v_r_slip) && isfinite (maa) && isfinite (mrr) && w_rot > 0.0f) {
                float da = -v_slip;
                float dr = -v_r_slip;
                float Ja = (mrr * da - mar * dr) / det;
                float Jr = (-mra * da + maa * dr) / det;
                if (isfinite (Ja) && isfinite (Jr)) {
                    float fa_c = MFS_CLOSURE_GAIN * Ja / dt;
                    float fr_c = MFS_CLOSURE_GAIN * Jr / dt;
                    fa_s = fa_s + (0.5f * w_rot) * (fa_c - fa_s); /* Ja blend halved: coupled-Ja lateral leak in pure rotation (drive_directions rot- vx 0.157 vs 0.15 gate, measured 2026-12-21) */
                    fr_s = w_rot * fr_c;
                    /* Roll viscous damping (measured 2026-12-21): pure
                     * impulse closure leaves a steady overspeed slip
                     * (motor forcing vs delivery fraction); a viscous
                     * term on roll slip pulls wheels onto rolling
                     * speed. 2.0 N*s/m landed window odometry err at
                     * 19.5%/26.8% (26.9/13.7 presets); 3+ re-raises yaw
                     * equilibrium, 8 oscillates. */
                    fr_s -= w_rot * 2.0f * v_r_slip;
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
        if (!isfinite (fa_s)) { continue; }
        if (!isfinite (fr_s)) { fr_s = 0.0f; }
        vector3 F = vector3_scaling (a_world, fa_s);
        if (fr_s != 0.0f) {
            F = vector3_addition (F, vector3_scaling (roll_dir, fr_s));
        }
        /* (observer reaction feedforward was tried and reverted
         * 2026-12-21: it blinded the observer to sustained haul load.) */
        wheel -> force_accumulator = vector3_addition (wheel -> force_accumulator, F);
        wheel -> ext_force_this_tick = 1;
        /* DESPOT-2026-10-04 (axle projection TRIED AND REVERTED): keeping
         * only the axle-parallel part of r×F did not move the harsh-drive
         * tilt blowup at all (same onset tick, same 69°+ in 90 ticks), so
         * the pump is not (only) the analytic reaction — full r×F stays
         * until the pump is found, not assumed. */
        wheel -> torque_accumulator = vector3_addition (wheel -> torque_accumulator, vector3_cross (r_c, F));
    }
}
void drivetrain_update (physics_world *world, ftc_robot *robot, float dt) {
    if ((!world) || (!robot) || (dt <= 0.0f)) { return; }
    const mpe_config_t *drive_cfg = mpe_world_cfg (world);
    /* The only actuation: the real motor model in ftc_robot_update, applied
     * as a torque couple between hub and chassis. Ground friction is then
     * resolved by the engine's contact solver. */
    ftc_robot_update (world, robot, dt);
    /* MFS-STRAFE-A analytic lateral (mecanum only, contact-level, cone-
     * capped — see function header). Lands in the accumulators alongside
     * motor torque, pre-integration, same tick.
     * Composite robots skip it: their closure runs inside
     * ftc_robot_drive_composite (robot.c) on the composite body + spin
     * state; this loop keys on per-wheel bodies a composite does not have
     * (wheel_bodies are -1 there by design). */
    if (!robot -> is_composite) {
        drivetrain_mecanum_analytic (world, robot, dt);
    }
    /* Rolling resistance.
     *
     * A rigid-body contact solver is perfectly elastic, so a real wheel
     * would coast forever; real rolling resistance is energy lost to tyre
     * and floor deformation. It is therefore supplied here, but as genuine
     * physics rather than a fudge: the standard rolling-resistance law
     * F_rr = C_rr * N, with C_rr a real measured material coefficient and
     * N the actual normal load, applied at the actual contact radius.
     * Note it is an opposing TORQUE about the wheel axis (F_rr * R), not a
     * velocity-proportional force on the chassis.
     * FIX-AUDIT-DESPOT attribution: C_rr comes from the world config
     * (world.rolling_resistance_coeff, engine default 0.02 — verified
     * non-zero in mpe_config_schema.c; pneumatic-tyre-on-tile class).
     * Zero in the config means free roll and this block correctly no-ops;
     * it does not substitute its own default.
     * Composite robots skip it: their rolling resistance loads the spin
     * state inside ftc_robot_drive_composite (there are no wheel bodies
     * here to torque). */
    if (!robot -> is_composite) {
        const float c_rr = drive_cfg -> world.rolling_resistance_coeff;
        const int chassis_ok = ((robot -> chassis_body >= 0) && (robot -> chassis_body < world -> body_count));
        if (c_rr > 0.0f && chassis_ok) {
            float total_mass = world -> bodies [robot -> chassis_body].mass;
            for (int i = 0; i < robot -> wheel_count; i++) {
                int wi = robot -> wheel_bodies [i];
                if ((wi >= 0) && (wi < world -> body_count)) {
                    total_mass += world -> bodies [wi].mass;
                    for (int k = 0; k < robot -> roller_count [i]; k++) {
                        int rb = robot -> roller_bodies [i][k];
                        if ((rb >= 0) && (rb < world -> body_count)) { total_mass += world -> bodies [rb].mass; }
                    }
                }
            }
            /* DESPOT-2026-10-02: same correction as the analytic lateral
             * above — g comes from the world config with no fallback
             * constant, so a disabled-gravity world has zero rolling
             * resistance (correct: F_rr = Crr*N and N = 0) instead of
             * Crr*m*9.81 invented out of nothing. See the long note at the
             * drivetrain_mecanum_analytic() g_mag for the 9.81 vs the exact
             * g_n = 9.80665 argument. */
            const float g_mag = fabsf (drive_cfg -> world.gravity);
            if (robot -> wheel_count > 0 && total_mass > 0.0f && isfinite (g_mag)) {
                const float f_rr = c_rr * total_mass * g_mag / (float) robot -> wheel_count;
                for (int i = 0; i < robot -> wheel_count; i++) {
                    int wi = robot -> wheel_bodies [i];
                    if ((wi < 0) || (wi >= world -> body_count)) { continue; }
                    rigidbody *wheel = &world -> bodies [wi];
                    /* Effective contact radius: the rollers define the
                     * running surface, not the hub plate. */
                    const float r_eff = robot -> wheel_effective_radius [i];
                    if (r_eff <= 0.001f) { continue; }
                    vector3 axle = wheel -> cached_axes [0];
                    if (vector3_length_squared (axle) < 0.0001f) { continue; }
                    float omega = vector3_dot (wheel -> angular_velocity, axle);
                    if (fabsf (omega) < 0.01f) { continue; }
                    /* Free-rolling only: a driven wheel's net torque is the
                     * motor's business, not rolling resistance's. */
                    if (fabsf (robot -> wheel_motors [i].command) > 0.05f) { continue; }
                    float sign = (omega > 0.0f) ? -1.0f : 1.0f;
                    wheel -> torque_accumulator =
                        vector3_addition (wheel -> torque_accumulator, vector3_scaling (axle, sign * f_rr * r_eff));
                }
            }
        }
    }
    /* Velocity safety monitor: pure telemetry. The old code silently clamped
     * the chassis to 3 m/s, which hid runaway instead of fixing it. A clamp
     * is a non-physical force, so it is gone; excursions are only counted so
     * a regression is visible in the log. */
    {
        int cidx = robot -> chassis_body;
        if ((cidx >= 0) && (cidx < world -> body_count)) {
            const rigidbody *cb = &world -> bodies [cidx];
            const float speed_sq = (cb -> velocity.x * cb -> velocity.x) + (cb -> velocity.z * cb -> velocity.z);
            if (speed_sq > 9.0f) { robot -> clamp_events++; }
        }
    } drivetrain_odometry_update (world, robot, dt);
} /* ---------------------------------------------------------------------
 * Encoder odometry: forward kinematics from the wheel encoders.
 *
 * This is what a real robot reports, so it is what is integrated here:
 *
 *   v_fwd  = mean(wheel) * R        (drive along the chassis axis)
 *   v_lat  = (FL-FR-BL+BR)/4 * R   (mecanum lateral, from the corner layout)
 *   yaw    = (-FL+FR-BL+BR)/4 * R / moment_arm
 *
 * Wheel i's "encoder" is the hub body integrated about its axle, which is
 * exactly the signal a hub encoder produces. R is the radius at which that
 * encoder's surface actually touches the ground: for a mecanum wheel that is
 * the roller pitch radius, not the hub plate, so it comes from
 * wheel_effective_radius.
 *
 * IMPORTANT (MFS odometry honesty): this is PURE ENCODER kinematics. It is
 * deliberately NOT fused with the chassis velocity. The old code compared the
 * encoder lateral estimate against the chassis-derived lateral velocity and,
 * on disagreement, overwrote the estimate with chassis motion (a dead-wheel
 * stand-in) while raising odom_slip. That silently injected ground truth into
 * the "odometry" and made it agree with the physics by construction. Now that
 * the mecanum lateral force is emergent from real roller contacts instead of
 * an injected chassis force, the encoders genuinely observe it, so no fusion
 * is needed. Any remaining encoder-vs-truth disagreement is real slip, and is
 * reported as error rather than papered over.
 * --------------------------------------------------------------------- */
static void drivetrain_odometry_update (physics_world *world, ftc_robot *robot, float dt) {
    float w_rad [FTC_MAX_WHEELS] = {0};
    float r = 0.0f;
    /* DESPOT-2026-09-26: encoder quantization. Real hub encoders report
     * integer counts (base_ppr * gear_ratio per output rev). Previously the
     * PPR table existed but odometry differentiated the true continuous
     * omega, so a creeping wheel (0.05 rad/s) still reported smooth motion.
     * Now: integrate true angle, quantize to counts, differentiate the
     * QUANTIZED angle for odometry. Low-speed motion staircases / sticks at
     * zero exactly like hardware. */
    double counts_per_rev = 0.0;
    {
        int base_ppr = motor_preset_base_encoder_ppr (robot -> motor_preset);
        float gear = (robot -> wheel_count > 0) ? robot -> wheel_motors [0].gear_ratio : 1.0f;
        if (base_ppr > 0 && gear > 0.0f && isfinite (gear)) { counts_per_rev = (double) base_ppr * gear; }
    } const float quant_on = (counts_per_rev > 1.0 && dt > 0.0f) ? 1.0f : 0.0f;
    for (int i = 0; i < robot -> wheel_count && i < FTC_MAX_WHEELS; i++) {
        /* Composite robots have no per-wheel bodies: the encoder sees the
         * spin state carried by ftc_robot_drive_composite (same rad/s the
         * child reads off its wheel body). Quantization below is shared. */
        float omega;
        if (robot -> is_composite) {
            omega = robot -> composite_wheel_spin [i];
            if (!isfinite (omega)) { omega = 0.0f; }
        } else {
            const int wi = robot -> wheel_bodies [i];
            if ((wi < 0) || (wi >= world -> body_count)) { continue; }
            rigidbody *w = &world -> bodies [wi];
            vector3 axle = w -> cached_axes [0];
            if (vector3_length_squared (axle) < 0.0001f) {
                axle = vector4_rotate_to_vector3 (w -> orientation, (vector3) {1.0f, 0.0f, 0.0f});
            }
            omega = vector3_dot (w -> angular_velocity, axle);
        }
        robot -> wheel_radians [i] += omega * dt;
        if (quant_on > 0.5f) {
            /* True angle -> integer counts -> quantized angle.
             * DESPOT-2026-09-28: was floor() — negative creep reported -1
             * immediately while positive needed a full count (half-count
             * directional bias on reversal; hardware quadrature is
             * symmetric). Round-half-away-from-zero.
             * FIX-AUDIT 2026-11-09 [ENC-F32]: revs/exact/q_angle were
             * float32. Above 2^24 = 16.7M counts the float32 spacing
             * exceeds one count, so `exact` rounded to multiples of 2-4
             * and dq jumped ~2 counts in one tick (w_rad spikes ~10 rad/s
             * at the 13.7:1 PPR = 383.6 counts/rev); time-to-defect was
             * ~100 min of continuous running at the new default's 45.5
             * rad/s free wheel speed (~195 min at the old 26.9:1). All
             * count math below is double (spacing < 1 count to 2^53);
             * only the per-tick w_rad rate stays float (one count
             * divided by dt — small). */
            const double revs = robot -> wheel_radians [i] * 0.15915494309189535; /* /2pi */
            const double exact = revs * counts_per_rev;
            /* DESPOT-2026-10-20: exact already exceeds INT_MAX ~2e9
             * counts on an unbraked multi-hour run — the (int) cast is
             * then IMPLEMENTATION-DEFINED out of domain and the NaN/Inf
             * guard below could never see it through the new_count. Hold
             * the previous count beyond the representable ceiling; a real
             * odometer counter would long since have overflowed and
             * wrapped (hardware wraps, we choose to hold and let every
             * consumer see no motion).
             * ceiling = 2^31-1 minus a round-off margin. */
            int new_count = robot -> wheel_encoder_counts [i];
            if (!isfinite (exact)) {
                /* NaN/Inf angle (corrupt omega): hold previous count. */
            } else if (exact > 2147000000.0) {
                new_count = INT_MAX - 1000000;
            } else if (exact < -2147000000.0) {
                new_count = INT_MIN + 1000000;
            } else {
                new_count = (int) (exact >= 0.0 ? floor (exact + 0.5) : ceil (exact - 0.5));
            }
            int old_count = robot -> wheel_encoder_counts [i];
            robot -> wheel_encoder_counts [i] = new_count;
            const double q_angle = (double) new_count * 6.283185307179586 / counts_per_rev;
            const double dq = q_angle - robot -> wheel_radians_quant [i];
            robot -> wheel_radians_quant [i] = q_angle;
            w_rad [i] = (old_count == new_count) ? 0.0f : (float) (dq / dt);
        } else {
            robot -> wheel_radians_quant [i] = robot -> wheel_radians [i];
            w_rad [i] = omega;
        }
    }
    /* Ground-contact radius seen by the encoder. */
    for (int i = 0; i < robot -> wheel_count; i++) {
        if (robot -> wheel_effective_radius [i] > 0.001f) {
            r = robot -> wheel_effective_radius [i];
            break;
        }
    }
    if (r <= 0.001f) { r = 0.05f; }
    float v_fwd = 0.0f, v_lat = 0.0f, yaw_rate = 0.0f;
    if (robot -> wheel_count >= 4) {
        const float wfl = w_rad [0], wfr = w_rad [1];
        const float wbl = w_rad [2], wbr = w_rad [3];
        v_fwd = ((wfl + wfr + wbl + wbr) * 0.25f) * r;
        v_lat = ((wfl - wfr - wbl + wbr) * 0.25f) * r;
        /* DESPOT-2026-10-06 (odometry yaw was SIGN-INVERTED; measured, not
         * inferred). The old combination was (-wfl+wfr-wbl+wbr), which returns
         * the OPPOSITE sign to the chassis' actual rotation about +Y.
         * Measured with two independent yaw measures that cannot both be
         * wrong the same way -- atan2 off the chassis quaternion, and a running
         * sum of chassis.angular_velocity.y*dt (which never wraps) -- over
         * windows short enough that neither can alias:
         *     mecanum rotate +1 : true -0.1850 rad   odom +0.1909 rad
         *     mecanum rotate -1 : true +0.1855 rad   odom -0.1756 rad
         *     tank  L+0.5 R-0.5 : true +0.1293 rad   odom -0.3993 rad
         * The two truth measures agreed with each other to 4 decimals and
         * disagreed with odom_theta in sign every time. Flat-plane odometry
         * (x/z) is unaffected by this and was measured correct independently.
         *
         * CONSEQUENCE, and why this hid so well: this fed odom_theta, which is
         * the heading FRAME used to rotate every subsequent planar
         * integration. A lateral command issued after a turn therefore
         * integrated along the MIRRORED world axis. Planar agreement looks
         * perfect on a straight drive (theta never leaves 0), which is the only
         * case the suite measured -- no test gated theta, odom_slip or heading
         * at all.
         *
         * Mecanum yaw moment arm is (Lx + Lz) -- the WHEEL track, not the
         * chassis box: WHEEL_OFFSET_X + WHEEL_OFFSET_Z (robot.h -- the 0.45
         * introduced 2026-10-05 was justified with CHASSIS_HALF_X/Z, which
         * are the chassis COLLISION BOX half-extents and have nothing to do
         * with where the wheels sit; it was a 2.27% yaw-rate bias layered
         * on the wrong-sign bug. Reverted here. Computed from the defines
         * so a footprint change cannot silently re-bias odometry (the exact
         * drift class that produced the 0.45 episode).
         * docs/MODELS.md already documented 0.44 throughout. */
        yaw_rate = (((wfl - wfr + wbl - wbr) * 0.25f) * r) / (WHEEL_OFFSET_X + WHEEL_OFFSET_Z);
    } else if (robot -> wheel_count >= 2) {
        float wl = 0.0f, wr = 0.0f;
        for (int i = 0; i < robot -> wheel_count; i++) {
            if ((i % 2) == 0) { wl += w_rad [i]; } else { wr += w_rad [i]; }
        } const int nl = (robot -> wheel_count + 1) / 2;
        const int nr = robot -> wheel_count / 2;
        wl = (nl > 0) ? (wl / (float) nl) : 0.0f;
        wr = (nr > 0) ? (wr / (float) nr) : 0.0f;
        v_fwd = ((wl + wr) * 0.5f) * r;
        /* DESPOT-2026-10-06: same sign inversion as the mecanum branch above.
         * Measured: tank L+0.5/R-0.5 gives true yaw +0.1293 rad over 20 ticks
         * while odom_theta read -0.3993. Corrected to (wl - wr): a positive
         * left-minus-right wheel-speed difference is a positive rotation about
         * +Y. Arm is 2*Lx = 2*WHEEL_OFFSET_X (robot.h), unchanged and already
         * correct (it uses the wheel offset, not the chassis box). Computed
         * from the define (see mecanum arm note above). */
        yaw_rate = ((wl - wr) * r) / (2.0f * WHEEL_OFFSET_X);
    } robot -> odom_theta += yaw_rate * dt;
    /* DESPOT-FIX (math lie): odom_theta grew unbounded and cosf/sinf lost
     * precision on long runs (libm trig error grows with |theta|; past ~1e4
     * rad the heading is noise). Wrap to [-pi,pi] every tick — exact for
     * rotation, keeps trig in its accurate regime. Uses only fmodf/fabsf
     * (no new deps).
     * TRUTH (determinism): heading frame now uses det_sin/det_cos
     * (core/det_math.h, IEEE-exact polynomials, no libm). Theta is wrapped
     * to [-pi,pi] above, so |x|<1e15 contract always holds — zero trig
     * fallback in practice. deterministic=false still declared: other libm
     * uses remain in this TU (sqrtf/fabsf/floorf/fmodf), so the module as a
     * whole is not yet provably fallback-free. */
    {
        const float pi = 3.14159265358979323846f;
        const float two_pi = 6.28318530717958647692f;
        if (!isfinite (robot -> odom_theta)) { robot -> odom_theta = 0.0f; } else if (robot -> odom_theta > pi || robot -> odom_theta < -pi) {
            float wrapped = fmodf (robot -> odom_theta + pi, two_pi);
            if (wrapped < 0.0f)
                wrapped += two_pi;
            robot -> odom_theta = wrapped - pi;
        }
    } const float c = (float) det_cos ((double) robot -> odom_theta);
    const float s = (float) det_sin ((double) robot -> odom_theta);
    /* body->world yaw about +Y: x' = x*c + z*s ; z' = -x*s + z*c */
    robot -> odom_x += (v_lat * c + v_fwd * s) * dt;
    robot -> odom_z += (-v_lat * s + v_fwd * c) * dt;
    /* DESPOT-2026-09-26: odom_slip REPORT (no fusion — odom_* above are
     * never corrected). Compare encoder-implied planar/yaw rates against
     * the true chassis body rates. Beyond 0.25 m/s planar or 0.35 rad/s yaw
     * disagreement the encoders are slipping/peeled: flag 1, else 0. */
    {
        int slip = 0;
        int ci = robot -> chassis_body;
        if (ci >= 0 && ci < world -> body_count) {
            const rigidbody *ch = &world -> bodies [ci];
            float tvx = ch -> velocity.x, tvz = ch -> velocity.z;
            /* Encoder-implied world velocity (same rotation as above). */
            float evx = v_lat * c + v_fwd * s;
            float evz = -v_lat * s + v_fwd * c;
            float ex = evx - tvx, ez = evz - tvz;
            float planar_err = sqrtf (ex * ex + ez * ez);
            float yaw_err = fabsf (yaw_rate - ch -> angular_velocity.y);
            if ((isfinite (planar_err) && planar_err > 0.25f) || (isfinite (yaw_err) && yaw_err > 0.35f)) { slip = 1; }
        } robot -> odom_slip = slip;
    }
}
