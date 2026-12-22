/* MPE_FTC_073: FTC robot object */
#ifndef robot_h
#define robot_h
#include "motor.h"
#include "motor_presets.h"
#include "battery.h"
#include "intake.h"
#include "core/physics_world.h"
#define FTC_MAX_WHEELS 8
/* Robot dimensions (metres). Single source of truth — robot.c (builder),
 * drivetrain.c (odometry yaw arms) and biobuzz.c (start poses) all read
 * these; no TU keeps a private copy (that is how the 0.44->0.45 arm drift
 * happened once). Regulation target: the whole footprint fits the FTC
 * 18 in (0.4572 m) starting cube with margin.
 *
 * Official anchors (Competition Manual TU04 §12, R102/R103):
 *   STARTING CONFIGURATION: 18 x 18 x 18 in = 0.4572 m cube.
 *   EXPANSION LIMIT:        18 x 24 x 29 in = 0.4572 x 0.6096 x 0.7366 m.
 * Built robot: chassis 0.340 x 0.150 x 0.340 m, wheel envelope 0.440 x
 * 0.255 x 0.380 m (17.3 x 10.0 x 15.0 in) — inside the start cube with
 * ~17 mm of side margin. The squat height is a model choice (a real 18 in
 * robot may be 18 in tall); do NOT shrink the footprint below the pieces
 * or the 20 in CELL opening expects. */
#define FTC_START_CUBE 0.4572f      /* 18 in (R102) */
#define FTC_EXPAND_LONG 0.6096f     /* 24 in */
#define FTC_EXPAND_HIGH 0.7366f     /* 29 in */
#define CHASSIS_HALF_X 0.17f
#define CHASSIS_HALF_Y 0.075f
#define CHASSIS_HALF_Z 0.17f
#define CHASSIS_MASS 8.0f /* ~18 lb robot */
#define WHEEL_RADIUS 0.05f /* 100mm wheels */
#define WHEEL_MASS 0.2f
#define WHEEL_HALF_WIDTH 0.02f /* 40mm wide wheels */
#define WHEEL_OFFSET_X 0.20f /* wheel-centre stance: outer edge 0.22, 10 mm
                              * clear of the chassis (zero interpenetration;
                              * the old 0.24 overlapped the box 5 mm) and
                              * 17 mm inside the 18 in cube */
#define WHEEL_OFFSET_Z 0.17f
#define WHEEL_Y_OFFSET                                                                                                 \
    (-CHASSIS_HALF_Y - WHEEL_RADIUS -                                                                                  \
     0.005f) /* MFS_PORT_V15S: 5mm ground clearance. The old +0.01f tucked wheel tops 10mm INSIDE the chassis box, so the contact solver fought the joint-held pose every tick (sinking, chatter, pitch-unload). Joints hold anchors, not volumes — interpenetrating rest poses are solver poison. */
#define WHEEL_PRELOAD                                                                                                  \
    0.002f /* MFS_PORT_V15S: joint anchors sit 2mm BELOW exact touch so P2P preloads wheels into persistent floor contact. Inside slop (10mm): no positional fight, but the manifold never grazes out to a hover-skid (which starves odometry). Real suspensions run droop/preload the same way. */
/* MFS_DRIVETRAIN_TYPE: explicit wheel/traction model selection. */
typedef enum { FTC_DRIVETRAIN_MECANUM = 0, FTC_DRIVETRAIN_TANK = 1 } ftc_drivetrain_type;
typedef struct {
    /* Body indices in physics_world */
    int chassis_body;
    int wheel_bodies [FTC_MAX_WHEELS];
    int wheel_joints [FTC_MAX_WHEELS]; /* revolute joint indices */
    int wheel_count;
    /* Mecanum rollers: real bodies on real free revolute bearings (see
     * robot.c for geometry). They are what touches the floor and all CONTACT
     * FORCE comes from the engine's Coulomb solver (no chassis force is ever
     * injected). The bearing SPIN velocity is quasi-static (stiff DOF slaved,
     * DESPOT-2026-09-26): roller spin about its axle is prescribed to the
     * massless-roller equilibrium each tick via full-vector overwrite
     * (DESPOT-2026-09-28: the old comment promised "off-axis wobble is
     * preserved with a small dissipative bearing torque" — no such torque
     * exists; the overwrite kills wobble too, INTENTIONALLY per robot.c),
     * because 60Hz explicit integration of the ~1ms roller mode is
     * unconditionally unstable. */
    /* FIX-AUDIT-DESPOT: was MFS_ROLLERS_PER_Wheel (lowercase 'heel' typo).
 * Renamed to MFS_ROLLERS_PER_WHEEL; the old spelling is kept as a
 * backward-compatible alias so out-of-tree code keeps compiling.
 * DESPOT-FIX: was hard-coded (8*2)=16 while the builder makes
 * MECANUM_ROLLERS_PER_ROW(8)*MECANUM_ROLLER_ROWS(1)=8 live rollers, wasting
 * half of every roller array (8 unused ints + joints per wheel). Now sized
 * to the true build count; static assert in robot.c locks them together. */
#define MFS_ROLLERS_PER_WHEEL 8
#define MFS_ROLLERS_PER_Wheel MFS_ROLLERS_PER_WHEEL /* compat alias */
    int roller_bodies [FTC_MAX_WHEELS][MFS_ROLLERS_PER_WHEEL];
    int roller_joints [FTC_MAX_WHEELS][MFS_ROLLERS_PER_WHEEL];
    int roller_count [FTC_MAX_WHEELS];
    /* Radius of the running surface: the roller pitch + roller radius for a
     * mecanum wheel, the tyre radius for a tank wheel. Everything that needs
     * the geometric lever arm (rolling resistance, odometry radius) must use
     * this, not the hub plate radius. */
    float wheel_effective_radius [FTC_MAX_WHEELS];
    /* Motor + electrical */
    motor wheel_motors [FTC_MAX_WHEELS];
    motor_preset_id motor_preset;
    battery battery;
    /* Axle direction in chassis-local space (for reading wheel speed) */
    float axle_axis_x, axle_axis_y, axle_axis_z;
    /* (removed: mecanum_chassis_force/torque dead fields, zero uses) */
    ftc_drivetrain_type drivetrain_type; /* MFS_DRIVETRAIN_TYPE */
    /* MFS_151_ODOMETRY: Wheel encoders and pose estimation.
     * FIX-AUDIT 2026-11-09 [ENC-F32]: wheel_radians and wheel_radians_quant
     * are DOUBLE. float32 spacing is 2 at 2^24 counts (~16.7M) — above
     * that a float accumulator cannot advance by a single count, and the
     * quantized angle lost resolution entirely (sporadic 2-count jumps,
     * ~10 rad/s one-tick w_rad spikes). At the 13.7:1 default's 45.5 rad/s
     * free wheel speed that defect arrived after ~100 min of continuous
     * running (was ~195 min at 26.9:1). double holds <1-count spacing
     * until 2^53. */
    double wheel_radians [FTC_MAX_WHEELS]; /* MFS_163_BOUNDS_FIX: was [4], OOB if wheel_count > 4 */
    /* DESPOT-2026-09-26: encoder quantization state. wheel_radians above is
     * the TRUE continuous hub angle; the counts below are what a real
     * quadrature encoder reports (integer, PPR-limited). Odometry integrates
     * the QUANTIZED deltas (staircase, zero at creep speeds), not the true
     * omegas — previously PPR was plumbed but never consumed, so resolution
     * error was unmodeled. counts_per_rev is derived per robot from the
     * preset (base_ppr * gear_ratio); zero-size memset gives count 0. */
    int wheel_encoder_counts [FTC_MAX_WHEELS];
    double wheel_radians_quant [FTC_MAX_WHEELS];
    float odom_x, odom_z, odom_theta;
    /* odom_slip: slip REPORT flag (no fusion — odometry is never corrected).
     * DESPOT-2026-09-26: was hard-zeroed "ABI only". Now 1 when the
     * encoder-implied chassis motion disagrees with the true chassis motion
     * beyond (0.25 m/s planar or 0.35 rad/s yaw), else 0. Pure reporting:
     * odom_x/z/theta are still integrated from encoders only. */
    int odom_slip;
    /* clamp_events: counts ticks where the velocity safety monitor fired
     * (was a silent 3 m/s hard clamp; now telemetry only). */
    int clamp_events;
    /* MFS_TRACTION_CONTROL: per-wheel torque scale (1 = full). Cut when
     * slip is detected so a spun-up wheel re-grips instead of sliding
     * forever (kinetic friction alone can never re-capture a wheel whose
     * stall torque exceeds the kinetic cone). */
    float wheel_traction_scale [FTC_MAX_WHEELS];
    /* Traction-cut debounce (DESPOT-2026-10-14): consecutive ticks with
     * overspeed past the slam line. The slam needs SUSTAINED burnout, not
     * a breakaway transient. Zero-init via memset; memcpy-safe. */
    int wheel_cut_hold [FTC_MAX_WHEELS];
    /* DESPOT-FIX (torque slew state): previously applied axle torque per
     * wheel (N.m). The driver feathers standing starts in reality (ESC
     * current-slew limits); a 0->stall step in one tick outruns the
     * contact (74 N-equiv vs 19 N cone) and peel-out locks symmetric
     * commands into chaos. Slew-limiting lets grip establish before full
     * torque lands. Zero-init via memset; memcpy-safe like the rest. */
    float wheel_applied_torque [FTC_MAX_WHEELS];
    /* MFS_PORT_V15S: roller geometry used to live on the rigidbody
     * (is_mecanum / roller_angle_rad, removed with the parked solver
     * hooks). It now lives here, owned by the robot that defines it. */
    float wheel_roller_angle [FTC_MAX_WHEELS]; /* radians, +45/-45 layout */
    bool wheel_is_mecanum [FTC_MAX_WHEELS];
    /* MFS-STRAFE-A (analytic lateral, default ON for mecanum only):
     * when true, no roller bodies/joints are built (hub contacts the floor
     * directly at full radius) and drivetrain_update applies the
     * roller-kinematics lateral force analytically at each wheel contact
     * (Coulomb-capped, dissipative, contact-gated — see drivetrain.c).
     * False restores the real-roller articulated build (32 dynamic bodies
     * on free revolute bearings) for forensics. Tank robots always read
     * false: plain cylinders, engine friction only. */
    bool mecanum_analytic;
    /* Fictional intake (arcade league, see submodules/intake.h): possession
     * lives here so it rides with the robot (memcpy-safe plain ints, zero
     * is off-and-empty — create() memsets, so drive behavior with the
     * intake off is bit-identical to before). Balls themselves are world
     * bodies owned by whoever spawned them (fleet game state); these are
     * body ids into that registry. */
    int intake_on;
    int intake_balls [INTAKE_MAX_CARRIED];
    int intake_count;
    /* BRAKE mode (gamepad maps "no stick input" to this): motor power is
     * BRAKE — every wheel commanded 0 and the regenerative idle brake is
     * forced on regardless of the analytic tire hysteresis, so released
     * wheels decelerate to an exact stop and hold (they do not coast or
     * creep while the driver's hands are off). Zero-init off; driving code
     * that never sets it is bit-identical. */
    int brake;

    /* MIG WP5 5.1: composite-robot fields. When composite_body >= 0, the
     * robot is a single object_composite body (chassis + wheel parts as
     * parts of one rigid body) instead of chassis + separate wheel bodies
     * + revolute joints. wheel_bodies/wheel_joints are unused in composite
     * mode; wheel_local_pos holds each wheel part's assembly-frame
     * position for drive force application via rb_apply_forces_localised. */
    int composite_body;               /* -1 = child-body mode; >= 0 = composite body index */
    bool is_composite;                /* true when built as a single object_composite */
    vector3 wheel_local_pos [FTC_MAX_WHEELS]; /* wheel part local positions, assembly frame */
    /* Composite wheel spin state (rad/s about each part's axle) and the
     * idle-tire hysteresis mode. The composite body welds the wheels to the
     * chassis, so there is no per-wheel rigid body for the engine to
     * integrate: ftc_robot_drive_composite carries each wheel's spin DOF
     * here with the same 1/2*m*r^2 axle inertia the child-body wheels have,
     * fed through the same motor/observer/cut/slew pipeline. The idle-tire
     * mode lives here because the child path persists it in the hub
     * friction fields and there are no hub bodies to persist it in.
     * Zero-init via memset; memcpy-safe like the rest of the struct. */
    float composite_wheel_spin [FTC_MAX_WHEELS];
    bool composite_idle_tires;
} ftc_robot;
/* MFS-STRAFE-A analytic constants (shared with drivetrain.c): slide
 * coefficient for roller-axle slip on tile (wheel-rubber kinetic class;
 * tile muk 0.8 binds, so the wheel is the limiting material) and the
 * Coulomb smoothing speed (linear viscous region below it kills sign
 * chatter; saturated Coulomb above it).
 *
 * DESPOT-2026-10-05: v_ref reduced from 0.05 to 0.005 to increase effective
 * stiffness (k = f_max / v_ref) and reduce slip velocity during strafe
 * transients.
 *
 * DESPOT-2026-10-06 CORRECTION -- the 2026-10-05 comment here claimed this
 * "brings odometry tracking error from +43.7% to within the 30% gate". THAT
 * WAS FALSE, and it is the third time a claim of this exact shape has shipped
 * in this file. Measured on this tree, same gate that prints the marker:
 *
 *     v_ref = 0.05  (twin) : physics dx=0.6318  odometry dx=0.9075   = +43.7%  XFAIL
 *     v_ref = 0.005 (here) : physics dx=0.6422  odometry dx=0.8463   = +31.8%  XFAIL
 *
 * 31.8% is still OUTSIDE the 30% band, so the gate is still RED and still
 * prints [XFAIL][MFS-STRAFE-F2]. The change moved the error from 43.7% to
 * 31.8%; it did not close anything. Read the suite log, not this comment.
 *
 * UPDATE 2026-12-20: F2 CLOSED by closure-transmission compensation in
 * drivetrain.c (MFS_CLOSURE_GAIN 1.2x, measured ~65% impulse delivery
 * through the jointed plant). The gate now measures 19.2% at full stick
 * and is hard (no XFAIL branch). The v_ref measurements above remain
 * valid history — v_ref was never the lever. See KNOWN_FAILURES F2.
 *
 * ALSO MEASURED, so nobody re-attempts it: v_ref is NOT the cause of the
 * mecanum pivot runaway ([MECANUM-PIVOT]). A sweep of this constant, pivot
 * held for 300 ticks, chassis |omega_y| at the end:
 *     v_ref 0.005 -> 5.66 rad/s     v_ref 0.05 -> 5.84 rad/s
 *     v_ref 0.01  -> 5.77 rad/s     v_ref 0.2  -> 5.68 rad/s
 * The overrun is flat in v_ref, so tuning the smoothing speed cannot reach
 * it. The cause is structural -- see [MECANUM-PIVOT] in
 * docs/KNOWN_FAILURES.md. */
#ifndef MFS_MECANUM_ANALYTIC_MU
#define MFS_MECANUM_ANALYTIC_MU 0.9f
#endif
#ifndef MFS_MECANUM_ANALYTIC_VREF
#define MFS_MECANUM_ANALYTIC_VREF 0.005f
#endif
/* Shared mecanum closure gain: the child path's transmission compensation
 * (drivetrain.c, measured 2026-12-20) and the composite path's mirror of
 * the same measured loop (robot.c, banked-reference parity 2026-12-22).
 * Kept in one place so the two closure laws cannot drift apart. */
#ifndef MFS_CLOSURE_GAIN
#define MFS_CLOSURE_GAIN 1.2f
#endif
/* Default: ON for mecanum builds, OFF for tank (plain cylinders). */
#define MFS_MECANUM_ANALYTIC_DEFAULT 1
/* Forensics/revert switch for the analytic lateral (creation default ON;
 * tank robots never build rollers regardless). Call BEFORE
 * ftc_robot_create_with_drive (creation memsets the struct, so a per-robot
 * pre-set would not survive): 0 restores the articulated real-roller build
 * for subsequently created mecanum robots, nonzero re-enables analytic. */
void ftc_robot_set_mecanum_analytic_default (int on);
/* Create a 4-wheel robot at the given position. Returns 0 on success. */
/* MPE_FTC_095: chassis-centre height where wheels rest on the floor */
float ftc_robot_rest_height (void);
int ftc_robot_create_with_drive (physics_world *world, ftc_robot *robot, float x, float y, float z,
                                 motor_preset_id preset, ftc_drivetrain_type drivetrain_type);
int ftc_robot_create (physics_world *world, ftc_robot *robot, float x, float y, float z, motor_preset_id preset);
/* MIG WP5 5.1: build one FTC robot as a single object_composite body
 * (chassis + 4 wheel parts + ballast part). Returns 0 on success, -1 on
 * failure (robot left poisoned: chassis_body = -1, is_composite = false). */
int mfs_robot_build_composite (physics_world *world, ftc_robot *robot, float x, float y, float z,
                               motor_preset_id preset);
/* Install the drive field: enable MPE's static ground plane and set its
 * friction. RETURNS 0 on success.
 *
 * This is REQUIRED before a drivetrain means anything. MPE ships
 * `static_plane_enabled = false` in a fresh world, so a world that never
 * calls this has gravity but no ground: the robot free-falls, its wheels
 * generate no contacts, and drivetrain behaviour (traction, rolling
 * resistance, odometry, mecanum lateral) is all unmeasurable. MPE's own
 * suite documents the same trap in tests/mpe_test.h, where three earlier
 * tests silently measured a floorless world.
 *
 * MFS deliberately does NOT enable the plane implicitly inside
 * ftc_robot_create*: it attaches to a host-owned world, and silently
 * turning on a collider in someone else's world would be a side effect
 * the host cannot see or override. Hosts call this explicitly.
 *
 * `mus`/`muk` are the static and kinetic friction coefficients of the
 * field surface (e.g. 0.6 / 0.4 for a typical FTC foam field). They are
 * written to the world config as well as the cached plane body, so the
 * value is honoured regardless of world initialisation order. */
int ftc_world_setup_field (physics_world *world, float mus, float muk);
/* Update all motors for one tick. Reads wheel angular velocity,
   computes electrical state, applies torque to wheel bodies. */
void ftc_robot_update (physics_world *world, ftc_robot *robot, float dt);
/* Set wheel motor commands (-1..1). */
void ftc_robot_set_wheel_commands (ftc_robot *robot, const float *commands, int count);
/* BRAKE: command every wheel to 0 and force the regenerative idle brake
 * (motor power = BRAKE; on=1 engages, 0 resumes normal drive). */
void ftc_robot_set_brake (ftc_robot *robot, int on);
/* Get the chassis body's position (for validation). */
void ftc_robot_get_position (physics_world *world, ftc_robot *robot, float *px, float *py, float *pz);
#endif /* robot_h */
