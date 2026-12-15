/* pushed_idle_probe.c — idle-parity measuring stick, not in any build list.
 *
 * Compares the child-body robot and the composite robot at IDLE with the
 * chassis in motion (zero command throughout after the initial phase).
 * Measures coast distance, end state, and per-wheel spin about the axle,
 * for:
 *
 *   shove-z:  0.8 m/s along the roll axis straight after the settle
 *   shove-x:  0.8 m/s along the axle axis
 *   coast:    60 ticks of full straight drive, then release to zero
 *             command (coast measured from the release point)
 *
 * Recorded result (2026-12-14, both twins, same drivetrain_update):
 * BOTH twins idle as locked-wheel sliders. The child's hub spins stay
 * 0.000 rad/s under shoves along either axis (engine hub friction does
 * not spin the wheels) — coast 8.2 cm roll-axis / 3.0 cm axle-axis. The
 * composite matches in kind (4.0 cm either axis). An idle back-drive
 * closure was measured to roll the composite (94.9 cm) and was rejected:
 * the reference does not roll either. The ~2x stop-distance gap
 * (composite stops faster) is the child's joint-mediated hub normal
 * underload — see docs/KNOWN_FAILURES.md [COMPOSITE-PARITY].
 *
 * Build (from v16R1/src), mirroring composite_ab_probe.c:
 *   gcc -O1 -I. -Iecosystem/mfs -DMPE_HEADLESS \
 *     ecosystem/mfs/tests/pushed_idle_probe.c $(MPE_TEST_CORE) \
 *     physics/spring_joint.c \
 *     ecosystem/mfs/modules/ftc/submodules/robot.c \
 *     ecosystem/mfs/modules/ftc/submodules/drivetrain.c \
 *     ecosystem/mfs/modules/ftc/submodules/intake.c \
 *     ecosystem/mfs/modules/ftc/submodules/motor.c \
 *     ecosystem/mfs/modules/ftc/submodules/motor_presets.c \
 *     ecosystem/mfs/modules/ftc/submodules/battery.c \
 *     -lm -ldl -pthread -o /tmp/pushed_idle_probe
 * $(MPE_TEST_CORE) is printed by: make -s --eval='p:;@echo $(MPE_TEST_CORE)' p
 *
 * Exit: 0 = both arms ran finite; 2 = build failure. Metrics are
 * printed, never gated (measuring stick, not a gate). */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "core/physics_world.h"
#include "physics/constraint.h"
#include "config/mpe_config.h"
#include "modules/ftc/submodules/robot.h"
#include "modules/ftc/submodules/drivetrain.h"

#define DT (1.0f / 60.0f)
#define ITERS 128

static int finite_world (const physics_world *w) {
    for (int i = 0; i < w -> body_count; i++) {
        const rigidbody *b = &w -> bodies [i];
        if (!isfinite (b -> position.x) || !isfinite (b -> position.y) || !isfinite (b -> position.z) ||
            !isfinite (b -> velocity.x) || !isfinite (b -> velocity.y) || !isfinite (b -> velocity.z))
            return 0;
    }
    return 1;
}

static void probe_world (physics_world *w) {
    mpe_config_init ();
    g_cfg.timestep.solver_iterations = ITERS;
    g_cfg.sleep.enable = 0;
    g_cfg.mfs.composite = 0;
    physics_world_init (w);
    constraint_pool_init (w);
    int f = physics_world_add_cube (w, (vector3) {0.0f, -0.5f, 0.0f}, (vector3) {10.0f, 0.5f, 10.0f}, 0.0f);
    if (f >= 0) {
        w -> bodies [f].friction_static = 1.0f;
        w -> bodies [f].friction_kinetic = 0.8f;
        w -> bodies [f].restitution = 0.0f;
    }
}

/* Axle spin of wheel i: child = engine body angular velocity projected on
 * the body-local X rotated to world; composite = the spin state. */
static float wheel_spin (const ftc_robot *robot, const physics_world *w, int i) {
    if (robot -> composite_body >= 0) { return robot -> composite_wheel_spin [i]; }
    int bi = robot -> wheel_bodies [i];
    if (bi < 0 || bi >= w -> body_count) { return 0.0f; }
    const rigidbody *b = &w -> bodies [bi];
    vector3 axle = vector4_rotate_to_vector3 (b -> orientation, (vector3) {1.0f, 0.0f, 0.0f});
    return vector3_dot (b -> angular_velocity, axle);
}

/* mode: 0 = child-body analytic, 1 = composite.
 * axis: 0 = shove along x (the axles), 1 = shove along z (the roll axis). */
static void run (int mode, int phase, int axis) {
    physics_world w;
    probe_world (&w);
    ftc_robot robot;
    memset (&robot, 0, sizeof (robot));
    int rc;
    if (mode == 0) {
        rc = ftc_robot_create_with_drive (&w, &robot, 0.0f, ftc_robot_rest_height (), 0.0f,
                                         MOTOR_GB_5203_13_7, FTC_DRIVETRAIN_MECANUM);
    } else {
        rc = mfs_robot_build_composite (&w, &robot, 0.0f, ftc_robot_rest_height (), 0.0f,
                                       MOTOR_GB_5203_13_7);
    }
    if (rc != 0 || robot.chassis_body < 0) {
        fprintf (stderr, "build fail mode=%d rc=%d\n", mode, rc);
        physics_world_cleanup (&w);
        return;
    }
    rigidbody *ch = &w.bodies [robot.chassis_body];
    for (int k = 0; k < 180; k++) {
        drivetrain_mecanum (&robot, 0.0f, 0.0f, 0.0f);
        drivetrain_update (&w, &robot, DT);
        physics_world_step (&w, DT);
    }
    if (phase == 1) { /* shove */
        ch -> velocity.x = axis ? 0.0f : 0.8f;
        ch -> velocity.y = 0.0f;
        ch -> velocity.z = axis ? 0.8f : 0.0f;
        rigidbody_wake (ch);
    } else { /* coast: drive then release */
        for (int k = 0; k < 60; k++) {
            drivetrain_mecanum (&robot, 1.0f, 0.0f, 0.0f);
            drivetrain_update (&w, &robot, DT);
            physics_world_step (&w, DT);
        }
    }
    const float vx0 = ch -> velocity.x, vz0 = ch -> velocity.z;
    const float rx = ch -> position.x, rz = ch -> position.z;
    for (int k = 0; k < 240; k++) {
        drivetrain_mecanum (&robot, 0.0f, 0.0f, 0.0f);
        drivetrain_update (&w, &robot, DT);
        physics_world_step (&w, DT);
        if (!finite_world (&w)) {
            printf ("mode=%d phase=%d NONFINITE at %d\n", mode, phase, k);
            physics_world_cleanup (&w);
            return;
        }
    }
    float dx = ch -> position.x - rx, dz = ch -> position.z - rz;
    float coast = sqrtf (dx * dx + dz * dz);
    float v_end = sqrtf (ch -> velocity.x * ch -> velocity.x + ch -> velocity.z * ch -> velocity.z);
    float roll_err = 0.0f; /* |w*r - v|: how far from rolling each wheel is */
    for (int i = 0; i < 4; i++) {
        float ws = wheel_spin (&robot, &w, i);
        float verr = fabsf (ws * 0.05f) - v_end;
        if (fabsf (verr) > roll_err) { roll_err = fabsf (verr); }
    }
    printf ("%-7s mode=%d axis=%c v0=%.3f coast=%.4f m v_end=%.4f max|wr-v|=%.4f "
            "spins=[%.2f %.2f %.2f %.2f] rad/s\n",
            phase == 1 ? "shove" : "coast", mode, axis ? 'z' : 'x',
            sqrtf (vx0 * vx0 + vz0 * vz0), coast, v_end, roll_err,
            wheel_spin (&robot, &w, 0), wheel_spin (&robot, &w, 1),
            wheel_spin (&robot, &w, 2), wheel_spin (&robot, &w, 3));
    physics_world_cleanup (&w);
}

int main (void) {
    run (0, 1, 1);
    run (1, 1, 1);
    run (0, 1, 0);
    run (1, 1, 0);
    run (0, 0, 0);
    run (1, 0, 0);
    printf ("pushed-idle probe done\n");
    return 0;
}
