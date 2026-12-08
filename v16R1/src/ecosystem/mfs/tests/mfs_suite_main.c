/* MFS Suite v2 — unified registry and main.
 * Exact-name dispatch, config isolation, NaN watchdog, summary. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include "mfs_test.h"
typedef struct {
    const char *name;
    int (*fn) (void);
    bool diag;
} mfs_test_entry_t;
extern int mfs_t_teleop (void);
extern int mfs_t_mecanum (void);
extern int mfs_t_release_settle (void);
extern int mfs_t_tank (void);
extern int mfs_t_odometry (void);
extern int mfs_t_ftc_integration (void);
extern int mfs_t_ftc_hotload (void);
extern int mfs_t_module_1 (void);
extern int mfs_t_physics_truth (void);
extern int mfs_t_drive_directions (void);
extern int mfs_t_odometry_yaw (void);
extern int mfs_t_registry (void);
extern int mfs_t_external_truth (void);
extern int mfs_t_stall_endpoint (void);
extern int mfs_t_intake_stop (void);
extern int mfs_t_shooter_axis (void);
extern int mfs_t_ball_spin (void);
extern int mfs_t_bucket_game (void);
extern int mfs_t_brake_mode (void);
extern int mfs_t_shoot_power (void);
extern int mfs_t_hive_shot (void);
extern int mfs_t_partial_throttle (void);
extern int mfs_t_biobuzz_field (void);
extern int mfs_t_biobuzz_stage (void);
extern int mfs_t_biobuzz_tip (void);
extern int mfs_t_biobuzz_flower (void);
extern int mfs_t_biobuzz_table (void);
extern int mfs_t_aim_solve (void);
extern int mfs_t_module_config (void);
extern int mfs_t_select (void);
extern int mfs_t_yaw_stability (void);
extern int mfs_t_fleet_clear (void);
extern int mfs_t_thermal_137 (void);
extern int mfs_t_composite_build (void);
extern int mfs_t_composite_toggle (void);
extern int mfs_t_composite_ab (void);
extern int mfs_t_composite_odometry (void);
extern int mfs_t_observer_alpha (void);
static const mfs_test_entry_t registry [] = {
    {"teleop", mfs_t_teleop, false},
    {"mecanum", mfs_t_mecanum, false},
    {"release_settle", mfs_t_release_settle, false},
    {"tank", mfs_t_tank, false},
    {"odometry", mfs_t_odometry, false},
    {"ftc_integration", mfs_t_ftc_integration, false},
    {"ftc_hotload", mfs_t_ftc_hotload, false},
    {"module_1", mfs_t_module_1, false},
    {"physics_truth", mfs_t_physics_truth, false},
    {"drive_directions", mfs_t_drive_directions, false},
    {"odometry_yaw", mfs_t_odometry_yaw, false},
    {"registry", mfs_t_registry, false},
    {"external_truth", mfs_t_external_truth, false},
    {"stall_endpoint", mfs_t_stall_endpoint, false},
    {"intake_stop", mfs_t_intake_stop, false},
    {"shooter_axis", mfs_t_shooter_axis, false},
    {"ball_spin", mfs_t_ball_spin, false},
    {"bucket_game", mfs_t_bucket_game, false},
    {"brake_mode", mfs_t_brake_mode, false},
    {"shoot_power", mfs_t_shoot_power, false},
    {"hive_shot", mfs_t_hive_shot, false},
    {"partial_throttle", mfs_t_partial_throttle, false},
    {"biobuzz_field", mfs_t_biobuzz_field, false},
    {"biobuzz_stage", mfs_t_biobuzz_stage, false},
    {"biobuzz_tip", mfs_t_biobuzz_tip, false},
    {"biobuzz_flower", mfs_t_biobuzz_flower, false},
    {"biobuzz_table", mfs_t_biobuzz_table, false},
    {"aim_solve", mfs_t_aim_solve, false},
    {"module_config", mfs_t_module_config, false},
    {"select", mfs_t_select, false},
    {"yaw_stability", mfs_t_yaw_stability, false},
    {"fleet_clear", mfs_t_fleet_clear, false},
    {"thermal_137", mfs_t_thermal_137, false},
    /* MIG WP5 5.1 smoke gate: composite robot build. Smoke only until
     * 5.3 green (A/B battery). Registered diag=false so it runs in --all
     * but counted as blocking per suite contract. */
    {"composite_build", mfs_t_composite_build, false},
    /* MIG WP5 5.2 smoke gate: config toggle mfs robot.composite. Default
     * 0 = child-body, 1 = composite. Registered diag=false. */
    {"composite_toggle", mfs_t_composite_toggle, false},
    /* MIG WP5 5.3 smoke gate: A/B battery — composite vs child-body,
     * straight/strafe/pivot/settle within documented bands. Smoke only
     * until all bands pass; then blocking. */
    {"composite_ab", mfs_t_composite_ab, false},
    /* MIG WP5 5.4: odometry gate -- composite robot odometry theta =
     * integral of body angular velocity about Y. Child-body comparison for
     * reference. Smoke only until 5.3 green. */
    {"composite_odometry", mfs_t_composite_odometry, false},
    {"observer_alpha", mfs_t_observer_alpha, false},
};
int main (int argc, char **argv) {
    if (argc > 1 && strcmp (argv [1], "--list") == 0) {
        printf ("Blocking tests (%zu):\n", sizeof (registry) / sizeof (registry [0]));
        for (size_t i = 0; i < sizeof (registry) / sizeof (registry [0]); i++) {
            printf ("  %s\n", registry [i].name);
        } return 0;
    }
    if (argc > 1 && strcmp (argv [1], "--all") == 0) {
        int total = 0, pass = 0, fail = 0;
        printf ("=== Running all blocking tests ===\n");
        for (size_t i = 0; i < sizeof (registry) / sizeof (registry [0]); i++) {
            printf ("--- %s ---\n", registry [i].name);
            int rc = registry [i].fn ();
            if (rc == 0) {
                printf ("[PASS] %s\n", registry [i].name);
                pass++;
            } else {
                printf ("[FAIL] %s (failures=%d)\n", registry [i].name, rc);
                fail++;
            } total++;
        } printf ("\n=== SUMMARY ===\n");
        printf ("Total: %d\n", total);
        printf ("Pass:  %d\n", pass);
        printf ("Fail:  %d\n", fail);
        return fail > 0 ? 1 : 0;
    }
    if (argc < 2) {
        fprintf (stderr, "Usage: %s [--list|--all|<test_name>]\n", argv [0]);
        return 1;
    }
    for (size_t i = 0; i < sizeof (registry) / sizeof (registry [0]); i++) {
        if (strcmp (argv [1], registry [i].name) == 0) {
            int rc = registry [i].fn ();
            return rc > 0 ? 1 : 0;
        }
    } fprintf (stderr, "Unknown test: %s\n", argv [1]);
    return 1;
}
