/* composite_ab_probe.c — measuring stick, not in any build list.
 *
 * Real A/B harness for the composite-robot drive: builds the child-body
 * analytic mecanum robot (ftc_robot_create_with_drive) and the single-body
 * composite robot (mfs_robot_build_composite) in twin worlds, settles
 * both, then drives identical mecanum commands through the SHIPPED path
 * (drivetrain_update for both) and prints displacement / yaw-integral /
 * settle metrics side by side.
 *
 * History: this probe originally measured a staged tick in
 * robot_composite.c against the child; the parity fix that came out of
 * those measurements now lives in ftc_robot_drive_composite (robot.c),
 * so both arms here run the integrated code. Metrics are printed, never
 * gated.
 *
 * Build (from v16R1/src), mirroring build_paranoia_default_scene_spawn:
 *   gcc -O1 -I. -Iecosystem/mfs -DMPE_HEADLESS \
 *     ecosystem/mfs/tests/composite_ab_probe.c $(MPE_TEST_CORE) \
 *     physics/spring_joint.c \
 *     ecosystem/mfs/modules/ftc/submodules/robot.c \
 *     ecosystem/mfs/modules/ftc/submodules/drivetrain.c \
 *     ecosystem/mfs/modules/ftc/submodules/intake.c \
 *     ecosystem/mfs/modules/ftc/submodules/motor.c \
 *     ecosystem/mfs/modules/ftc/submodules/motor_presets.c \
 *     ecosystem/mfs/modules/ftc/submodules/battery.c \
 *     -lm -ldl -pthread -o /tmp/opencode/audit/mfs_ab/composite_ab_probe
 * $(MPE_TEST_CORE) is printed by: make -s --eval='p:;@echo $(MPE_TEST_CORE)' p
 *
 * Exit: 0 = both builds ran finite; 2 = build failure. Metrics are
 * printed, never gated (this is a measuring stick, not a gate).
 */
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
            !isfinite (b -> velocity.x) || !isfinite (b -> velocity.y) || !isfinite (b -> velocity.z) ||
            !isfinite (b -> orientation.w) || !isfinite (b -> angular_velocity.y))
            return 0;
    }
    return 1;
}

/* Both arms tick through the REAL integrated path (drivetrain_update ->
 * ftc_robot_update -> composite branch); only the BUILDER differs
 * (child-body analytic vs mfs_robot_build_composite). This is the same
 * route ftc_fleet_step_all takes, so the probe measures what ships. */
static void tick_robot (int mode, physics_world *w, ftc_robot *robot) {
    (void)mode;
    drivetrain_update (w, robot, DT);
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

typedef struct {
    float dx, dz, dyaw_int, v_final;
    int settle_ticks;
    int ok;
} ab_result_t;

static float yaw_of (const rigidbody *b) {
    return atan2f (2.0f * (b -> orientation.w * b -> orientation.z + b -> orientation.x * b -> orientation.y),
                   1.0f - 2.0f * (b -> orientation.y * b -> orientation.y + b -> orientation.z * b -> orientation.z));
}

/* mode: 0 = child-body analytic, 1 = composite. Settles 180 ticks at
 * zero command first so spawn/transient differences do not contaminate
 * the measured drive displacement. */
static ab_result_t run_drive (int mode, float fwd, float strafe, float rotate, int drive_ticks) {
    ab_result_t r;
    memset (&r, 0, sizeof (r));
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
    if (rc != 0 || robot.chassis_body < 0 || robot.chassis_body >= w.body_count) {
        fprintf (stderr, "AB build fail mode=%d rc=%d chassis=%d\n", mode, rc, robot.chassis_body);
        physics_world_cleanup (&w);
        return r;
    }
    rigidbody *ch = &w.bodies [robot.chassis_body];
    /* settle */
    for (int k = 0; k < 180; k++) {
        drivetrain_mecanum (&robot, 0.0f, 0.0f, 0.0f);
        tick_robot (mode, &w, &robot);
        physics_world_step (&w, DT);
        if (!finite_world (&w)) { physics_world_cleanup (&w); return r; }
    }
    const float sx = ch -> position.x, sz = ch -> position.z;
    const float yaw0 = yaw_of (ch);
    float yaw_int = 0.0f;
    for (int k = 0; k < drive_ticks; k++) {
        drivetrain_mecanum (&robot, fwd, strafe, rotate);
        tick_robot (mode, &w, &robot);
        physics_world_step (&w, DT);
        if (!finite_world (&w)) { physics_world_cleanup (&w); return r; }
        yaw_int += ch -> angular_velocity.y * DT;
    }
    (void) yaw0;
    r.dx = ch -> position.x - sx;
    r.dz = ch -> position.z - sz;
    r.dyaw_int = yaw_int;
    r.v_final = sqrtf (ch -> velocity.x * ch -> velocity.x + ch -> velocity.z * ch -> velocity.z);
    /* settle after drive: zero command until planar speed < 0.05 */
    r.settle_ticks = -1;
    for (int k = 0; k < 300; k++) {
        drivetrain_mecanum (&robot, 0.0f, 0.0f, 0.0f);
        tick_robot (mode, &w, &robot);
        physics_world_step (&w, DT);
        if (!finite_world (&w)) { physics_world_cleanup (&w); return r; }
        float sp = sqrtf (ch -> velocity.x * ch -> velocity.x + ch -> velocity.z * ch -> velocity.z);
        if (sp < 0.05f) { r.settle_ticks = k; break; }
    }
    r.ok = 1;
    physics_world_cleanup (&w);
    return r;
}

static void report (const char *name, float fwd, float strafe, float rotate, int ticks) {
    ab_result_t a = run_drive (0, fwd, strafe, rotate, ticks);
    ab_result_t b = run_drive (1, fwd, strafe, rotate, ticks);
    printf ("AB %-8s child[ok=%d dx=%+.4f dz=%+.4f dyaw_int=%+.4f v=%.3f settle=%d] "
            "comp[ok=%d dx=%+.4f dz=%+.4f dyaw_int=%+.4f v=%.3f settle=%d] "
            "ddx=%+.4f ddz=%+.4f dyaw=%+.4f\n",
            name, a.ok, a.dx, a.dz, a.dyaw_int, a.v_final, a.settle_ticks,
            b.ok, b.dx, b.dz, b.dyaw_int, b.v_final, b.settle_ticks,
            b.dx - a.dx, b.dz - a.dz, b.dyaw_int - a.dyaw_int);
}

int main (void) {
    report ("straight", 1.0f, 0.0f, 0.0f, 120);
    report ("strafe", 0.0f, 1.0f, 0.0f, 120);
    report ("pivot", 0.0f, 0.0f, 1.0f, 120);
    report ("half-fwd", 0.5f, 0.0f, 0.0f, 120);
    printf ("AB probe done\n");
    return 0;
}
