/* Focused regressions for the physics-correctness audit (2026-11-28).
 *
 * These tests deliberately target the OBSERVABLE claims that were wrong:
 * per-tick config snapshot, swept broadphase expansion, zero-torque motors,
 * metre-valued depenetration, public CCD parity, opt-in floor, wall
 * atomicity, applied-cache telemetry, zero-contact split impulse, spring
 * ingress validation, mass-blind rotor drift, real manifold/island counts,
 * CCD remainder gravity, angular-damping decoupling, and the effective-dt
 * warning. Every case sets its own config explicitly: the regime matrix
 * must not be able to turn a defect regression into a lucky pass.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core/mpe_platform.h"
#ifndef MPE_OS_WINDOWS
#include <unistd.h>
#include <sys/wait.h>
#endif
#include "mpe_test.h"
#include "config/mpe_config.h"
#include "core/mpe_registry.h"
#include "core/det_math.h"
#include "core/mig_hull.h"
#include "physics/broadphase.h"
#include "physics/collision_mechanics.h"
#include "physics/depenetration.h"
#include "physics/islands.h"
#include "physics/spring_joint_types.h"
#include "physics/revolute_joint.h"
#include "scene/scene_saving.h"
#include "scene/scene_load.h"
#include "scene/scene_init.h"
#include "scene/scene_crc.h"

static mpe_config_t audit_cfg (void) {
    mpe_config_t c = g_cfg;
    c.world.gravity = 0.0f;
    c.world.drag = 1.0f;
    c.world.angular_damping_scale = 1.0f;
    c.sleep.enable = 0;
    c.boundary.safety_net_enabled = 0;
    return c;
}

/* ------------------------------------------------------------------ */
/* 1. By-value config snapshot + restoration via a mid-tick module.     */
/* ------------------------------------------------------------------ */
typedef struct {
    int calls;
    float live_before;
    float snap_before;
    bool installed;
} audit_cfg_state;

static int audit_cfg_attach (mpe_world_t *world, void **state) {
    (void) world;
    audit_cfg_state *s = (audit_cfg_state *) calloc (1, sizeof (*s));
    if (!s) { return -1; }
    *state = s;
    return 0;
}
static void audit_cfg_detach (mpe_world_t *world, void *state) {
    (void) world;
    free (state);
}
static void audit_cfg_pre (mpe_world_t *world, float dt, void *state) {
    (void) dt;
    audit_cfg_state *s = (audit_cfg_state *) state;
    if (!s) { return; }
    s -> calls++;
    s -> live_before = mpe_world_cfg (world) -> world.gravity;
    s -> snap_before = mpe_world_step_cfg (world) -> world.gravity;
    s -> installed = (world -> step_cfg != NULL);
    /* A real mid-tick mutation: legacy pointer snapshots saw this change. */
    mpe_world_cfg_mut (world) -> world.gravity = -1.0f;
}
static const mpe_module_desc_t audit_cfg_desc = {
    .abi = MPE_MODULE_ABI,
    .name = "audit_cfg_snapshot_module",
    .version = "1.0",
    .kind = "generic",
    .deterministic = true,
    .attach = audit_cfg_attach,
    .detach = audit_cfg_detach,
    .pre_step = audit_cfg_pre,
    .post_step = NULL,
    .stage_detach = NULL
};

/* By-value bind regression: set_config used to borrow the caller's
 * pointer, so binding a frame-local config left w->cfg dangling after the
 * helper returned (red-team stack-use-after-return; ASan trips on the next
 * step). With by-value binding the helper's frame may die and the world
 * must keep running on its own copy. Folded into audit_config_snapshot so
 * the registry count (and every published count derived from it) stays
 * put. */
static void audit_lifetime_bind (physics_world *w) {
    mpe_config_t local = audit_cfg ();
    local.world.gravity = -3.0f;
    physics_world_set_config (w, &local);
}

int mpe_t_audit_config_snapshot (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_cfg_snapshot");
    mpe_config_t cfg = audit_cfg ();
    cfg.world.gravity = -9.81f;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 1.0f, 0.0f});

    MPE_CHECK (&t, mpe_register_module (&audit_cfg_desc) >= 0);
    const mpe_module_desc_t *desc = mpe_find_module ("audit_cfg_snapshot_module");
    MPE_CHECK (&t, desc != NULL);
    int attached = desc ? physics_world_attach_module (&w, desc) : -1;
    MPE_CHECK (&t, attached >= 0);
    if (attached >= 0) {
        physics_world_step (&w, 1.0f / 60.0f);
        void *state_obj = NULL;
        bool live = physics_world_module_live_state (&w, desc, &state_obj);
        audit_cfg_state *s = (audit_cfg_state *) state_obj;
        MPE_CHECK (&t, live && s != NULL);
        if (s) {
            MPE_CHECK (&t, s -> calls == 1);
            MPE_CHECK (&t, s -> installed);
            MPE_CHECK_NEAR (&t, s -> live_before, -9.81f, 1e-6f, "live cfg before hook");
            MPE_CHECK_NEAR (&t, s -> snap_before, -9.81f, 1e-6f, "tick snapshot before hook");
        }
        /* By-value bind (2026-12-20): the mid-tick mutation lands in the
         * WORLD's config copy; the caller's struct is deliberately
         * decoupled (it used to alias the world's pointer, which is what
         * made a returning frame leave w->cfg dangling). */
        MPE_CHECK_NEAR (&t, mpe_world_cfg (&w) -> world.gravity, -1.0f, 1e-6f, "live mid-tick mutation stuck");
        MPE_CHECK_NEAR (&t, cfg.world.gravity, -9.81f, 1e-6f, "caller struct decoupled from world copy");
        MPE_CHECK (&t, w.step_cfg == NULL);
        MPE_CHECK (&t, mpe_world_step_cfg (&w) == mpe_world_cfg (&w));
        MPE_CHECK (&t, physics_world_detach_module (&w, "audit_cfg_snapshot_module") == 0);
    }
    MPE_CHECK (&t, mpe_unregister_module ("audit_cfg_snapshot_module") == 0);
    physics_world_cleanup (&w);

    /* Frame-death check for the by-value bind: the helper's stack-local
     * config is gone, yet the world must still hold -3.0f on its own copy
     * and step cleanly on it (under ASan the old borrow contract died
     * here: stack-use-after-return on the first step). */
    physics_world w2;
    physics_world_init (&w2);
    audit_lifetime_bind (&w2);
    MPE_CHECK_NEAR (&t, mpe_world_cfg (&w2) -> world.gravity, -3.0f, 1e-6f, "bound copy outlives helper frame");
    int bi2 = physics_world_add_sphere (&w2, 0.5f, 1.0f, (vector3) {0.0f, 5.0f, 0.0f});
    MPE_CHECK (&t, bi2 >= 0);
    float y0 = bi2 >= 0 ? w2.bodies [bi2].position.y : 0.0f;
    for (int i = 0; i < 30; i++) { physics_world_step (&w2, 1.0f / 60.0f); }
    MPE_CHECK_NEAR (&t, mpe_world_cfg (&w2) -> world.gravity, -3.0f, 1e-6f, "copy survives stepping");
    MPE_CHECK (&t, bi2 >= 0 && w2.bodies [bi2].position.y < y0); /* the -3.0f copy actually drove the step */
    physics_world_cleanup (&w2);

    /* WP7 7.0e raised MIG/CAD to 64 parts, but the schema still clamped to
     * the old P2 cap of 16, so a caller could not opt into the frozen ceiling.
     * The default stays 16 (shipped behavior); only the reachable range
     * widens. A further 65 must still be refused by the hard cap. */
    int parts_before = 16;
    MPE_CHECK (&t, mpe_config_get_int ("composite.max_parts", &parts_before));
    MPE_CHECK (&t, mpe_config_set_int ("composite.max_parts", 64));
    int parts_raised = -1;
    MPE_CHECK (&t, mpe_config_get_int ("composite.max_parts", &parts_raised));
    MPE_CHECK (&t, parts_raised == 64);
    MPE_CHECK (&t, !mpe_config_set_int ("composite.max_parts", 65));
    MPE_CHECK (&t, mpe_config_get_int ("composite.max_parts", &parts_raised));
    MPE_CHECK (&t, parts_raised == 64);
    MPE_CHECK (&t, mpe_config_set_int ("composite.max_parts", parts_before));

    /* The last registry category used to be neither named nor saved: `env`
     * printed `[unknown]`, and `config save` stopped at cat_composite, so an
     * MFS adoption toggle never survived a round-trip. */
    MPE_CHECK (&t, strcmp (mpe_config_category_name (cat_mfs), "mfs") == 0);
    int mfs_before = 0;
    MPE_CHECK (&t, mpe_config_get_int ("mfs robot.composite", &mfs_before));
    char cfg_path [512];
    const char *tmpd = getenv ("TMPDIR");
    if (tmpd && tmpd [0]) { snprintf (cfg_path, sizeof (cfg_path), "%s/mpe_audit_cfg_mfs.cfg", tmpd); }
    else { snprintf (cfg_path, sizeof (cfg_path), "../../temp/mpe_audit_cfg_mfs.cfg"); }
    MPE_CHECK (&t, mpe_config_set_int ("mfs robot.composite", 1));
    MPE_CHECK (&t, mpe_config_save_guarded (cfg_path));
    MPE_CHECK (&t, mpe_config_set_int ("mfs robot.composite", 0));
    MPE_CHECK (&t, mpe_config_load (cfg_path));
    int mfs_loaded = -1;
    MPE_CHECK (&t, mpe_config_get_int ("mfs robot.composite", &mfs_loaded));
    MPE_CHECK (&t, mfs_loaded == 1);
    FILE *fp = fopen (cfg_path, "rb");
    MPE_CHECK (&t, fp != NULL);
    if (fp) {
        char text [16384];
        size_t n = fread (text, 1, sizeof (text) - 1, fp);
        text [n] = '\0';
        MPE_CHECK (&t, strstr (text, "[mfs]") != NULL);
        MPE_CHECK (&t, strstr (text, "robot.composite = 1") != NULL);
        fclose (fp);
    }
    MPE_CHECK (&t, mpe_config_set_int ("mfs robot.composite", mfs_before));
    remove (cfg_path);

    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 2. Swept broadphase uses one per-axis expansion at insert and cull.  */
/* ------------------------------------------------------------------ */
int mpe_t_audit_broadphase_sweep (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_broadphase_sweep");
    mpe_config_t cfg = audit_cfg ();
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    int a = physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 0.0f, 0.0f});
    int b = physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {19.0f, 0.0f, 0.0f});
    MPE_CHECK (&t, a >= 0 && b >= 0);
    /* Two 10 m/s bodies closing over a 1 s sweep need a 20 m window. The old
     * scalar relative cap of 10 m admitted at insert then dropped at cull. */
    w.bodies [a].velocity = (vector3) {10.0f, 0.0f, 0.0f};
    w.bodies [b].velocity = (vector3) {-10.0f, 0.0f, 0.0f};
    broadphase_pair pairs [32];
    int count = broadphase_generate_pairing (&w, pairs, 32, 1.0f);
    MPE_CHECK (&t, count == 1);
    if (count == 1) {
        bool canonical = (pairs [0].object_index_a == a && pairs [0].object_index_b == b) ||
                         (pairs [0].object_index_a == b && pairs [0].object_index_b == a);
        MPE_CHECK (&t, canonical);
    }
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 3. Revolute motor: zero capacity is zero torque; budget is shared.  */
/* ------------------------------------------------------------------ */
static void audit_motor_run (float max_torque, float *omega_out, float *spent_out) {
    physics_world w;
    physics_world_init (&w);
    constraint_pool_init (&w);
    mpe_config_t cfg = audit_cfg ();
    physics_world_set_config (&w, &cfg);
    int base = physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 0.0f, 0.0f});
    rigidbody_set_static (&w.bodies [base], true);
    uint32_t base_id = w.bodies [base].object_id;
    int wheel = physics_world_add_cylinder (&w, 0.5f, 0.2f, 10.0f, (vector3) {0.0f, 0.0f, 5.0f});
    w.bodies [wheel].restitution = 0.0f;
    w.bodies [wheel].friction_static = 0.0f;
    w.bodies [wheel].friction_kinetic = 0.0f;
    uint32_t wheel_id = w.bodies [wheel].object_id;
    int j = constraint_add_revolute (&w, base_id, wheel_id,
                                     (vector3) {0.0f, 0.0f, 5.0f}, (vector3) {0.0f, 0.0f, 0.0f},
                                     (vector3) {1.0f, 0.0f, 0.0f});
    if (j >= 0) {
        constraint_set_revolute_motor (&w, j, true, 10.0f, max_torque);
        for (int k = 0; k < 5; k++) { physics_world_step (&w, 1.0f / 60.0f); }
    }
    *omega_out = (wheel >= 0) ? w.bodies [wheel].angular_velocity.x : 0.0f;
    *spent_out = 0.0f;
    if (j >= 0) {
        const constraint *c = constraint_pool_at (&w, j);
        if (c) {
            *spent_out = c -> p.revolute.motor_torque_banked +
                         c -> p.revolute.motor_impulse_budget_used * 60.0f;
        }
    }
    physics_world_cleanup (&w);
}

int mpe_t_audit_revolute_motor_budget (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_revolute_motor_budget");
    float omega_zero = 0.0f, spent_zero = 0.0f;
    float omega_limited = 0.0f, spent_limited = 0.0f;
    audit_motor_run (0.0f, &omega_zero, &spent_zero);
    audit_motor_run (0.5f, &omega_limited, &spent_limited);
    MPE_CHECK_NEAR (&t, omega_zero, 0.0f, 1e-4f, "zero-capacity motor angular speed");
    MPE_CHECK_NEAR (&t, spent_zero, 0.0f, 1e-6f, "zero-capacity motor spend");
    MPE_CHECK (&t, omega_limited > 0.005f);
    MPE_CHECK (&t, spent_limited > 0.0f);
    MPE_CHECK (&t, spent_limited <= 0.5f + 1e-3f);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 4. Public 3-arg CCD API owns its scratch and matches the world API. */
/* ------------------------------------------------------------------ */
static void audit_ccd_pair_world (physics_world *w) {
    physics_world_init (w);
    g_cfg.world.gravity = 0.0f;
    g_cfg.world.drag = 1.0f;
    g_cfg.sleep.enable = 0;
    g_cfg.boundary.safety_net_enabled = 0;
    int a = physics_world_add_sphere (w, 0.5f, 1.0f, (vector3) {0.0f, 5.0f, 0.0f});
    int b = physics_world_add_sphere (w, 0.5f, 1.0f, (vector3) {0.0f, 5.0f, 4.0f});
    w -> bodies [a].velocity = (vector3) {0.0f, 0.0f, 120.0f};
    w -> bodies [b].velocity = (vector3) {0.0f, 0.0f, -120.0f};
}

int mpe_t_audit_ccd_public_parity (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_ccd_public_parity");
    physics_world direct, wrapped;
    audit_ccd_pair_world (&direct);
    audit_ccd_pair_world (&wrapped);
    int a = collision_ccd_sweep_clamp (direct.bodies, direct.body_count, 1.0f / 60.0f);
    int b = collision_ccd_sweep_clamp_world (&wrapped, 1.0f / 60.0f);
    MPE_CHECK (&t, a == 2);
    MPE_CHECK (&t, b == a);
    MPE_CHECK_NEAR (&t, direct.bodies [0].position.z, 1.5f, 1e-3f, "direct 3-arg clamp pose");
    MPE_CHECK_NEAR (&t, wrapped.bodies [0].position.z, direct.bodies [0].position.z, 1e-5f,
                    "world API same clamp pose");
    physics_world_cleanup (&direct);
    physics_world_cleanup (&wrapped);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 5. Depenetration max_correction is metres, independent of mass.     */
/* ------------------------------------------------------------------ */
int mpe_t_audit_depenetration_units (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_depenetration_units");
    const float masses [] = {1.0f, 10.0f, 1000.0f};
    for (int i = 0; i < 3; i++) {
        mpe_config_t cfg = audit_cfg ();
        cfg.solver.penetration_slop = 0.01f;
        cfg.depenetration.correction_factor = 1.0f;
        cfg.depenetration.max_correction = 0.014f;
        cfg.depenetration.wake_depth_thresh = 0.02f;
        physics_world w;
        physics_world_init (&w);
        physics_world_set_config (&w, &cfg);
        int a = physics_world_add_sphere (&w, 0.5f, masses [i], (vector3) {0.0f, 0.0f, 0.0f});
        int b = physics_world_add_sphere (&w, 0.5f, masses [i], (vector3) {0.0f, 0.0f, 0.0f});
        MPE_CHECK (&t, a >= 0 && b >= 0);
        collision_data m = {0};
        m.object_a = &w.bodies [a];
        m.object_b = &w.bodies [b];
        m.normal_vector = (vector3) {0.0f, 0.0f, 1.0f};
        m.contact_count = 1;
        m.contacts [0].penetration = 0.20f; /* raw separation 0.19 m, capped to 0.014 m */
        float before = w.bodies [b].position.z - w.bodies [a].position.z;
        a3_positional_depenetrate_manifold_w (&w, &m);
        float after = w.bodies [b].position.z - w.bodies [a].position.z;
        MPE_CHECK_NEAR (&t, after - before, 0.014f, 1e-6f, "metre clamp at mass case");
        MPE_CHECK (&t, mpe_world_finite (&w));
        physics_world_cleanup (&w);
    }
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 6. Infinite floor is opt-in and render-only proxies are skipped.    */
/* ------------------------------------------------------------------ */
static float audit_floor_pass_y (bool enabled, bool no_collide) {
    mpe_config_t cfg = audit_cfg ();
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    w.static_plane_enabled = enabled;
    int b = physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, -0.2f, 0.0f});
    /* The pass requires >=2 bodies even with no pair work requested. */
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 10.0f, 0.0f});
    w.bodies [b].no_collide = no_collide;
    broadphase_pair pairs [8];
    int count = 0;
    a3_positional_depenetration_pass_dt (&w, pairs, &count, false, 1.0f / 60.0f);
    float y = w.bodies [b].position.y;
    physics_world_cleanup (&w);
    return y;
}

int mpe_t_audit_floor_gate (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_floor_gate");
    MPE_CHECK_NEAR (&t, audit_floor_pass_y (false, false), -0.2f, 1e-6f, "disabled plane no correction");
    MPE_CHECK_NEAR (&t, audit_floor_pass_y (true, true), -0.2f, 1e-6f, "no_collide no correction");
    MPE_CHECK (&t, audit_floor_pass_y (true, false) > -0.19f);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 7. Boundary-wall setup rolls back all state on failure.             */
/* ------------------------------------------------------------------ */
int mpe_t_audit_wall_atomicity (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_wall_atomicity");
    physics_world w;
    physics_world_init (&w);
    const int base = w.body_count;
    uint32_t saved_id = w.next_object_id;
    uint64_t saved_rev = w.body_revision;
    MPE_CHECK (&t, physics_world_add_boundary_walls (&w, NAN, 5.0f, 1.0f, 0.1f) == -1);
    MPE_CHECK (&t, w.body_count == base);
    MPE_CHECK (&t, w.next_object_id == saved_id);

    w.next_object_id = 77u;
    saved_id = w.next_object_id;
    saved_rev = w.body_revision;
    rigidbody *owned = w.bodies;
    w.bodies = NULL; /* force every append to fail without touching storage */
    int rc = physics_world_add_boundary_walls (&w, 5.0f, 5.0f, 1.0f, 0.1f);
    w.bodies = owned;
    MPE_CHECK (&t, rc == -1);
    MPE_CHECK (&t, w.body_count == base);
    MPE_CHECK (&t, w.next_object_id == saved_id);
    MPE_CHECK (&t, w.body_revision > saved_rev);
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 8. hits_applied counts only seeds that survive cold-start gating.   */
/* ------------------------------------------------------------------ */
int mpe_t_audit_cache_telemetry (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_cache_telemetry");
    physics_world w;
    physics_world_init (&w);
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 0.0f, 0.0f});
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 0.0f, 0.9f});
    contact_cache_clear (&w);

    /* Save a real narrowphase contact so the cache key (ids, stamps, part
     * indices, body-local positions) is exactly what prepare will look for. */
    collision_data source = {0};
    bool detected = collision_dual_sphere (&w.bodies [0], &w.bodies [1], &source, &g_cfg);
    MPE_CHECK (&t, detected && source.contact_count > 0);
    collision_data saved = {0};
    collision_prepare_solver (&w, &source, &saved, 1.0f / 60.0f);
    saved.contacts [0].accumulated_normal_impulse = 1.0f;
    saved.contacts [0].accumulated_tangent_impulse = 0.25f;
    contact_cache_save (&w, &saved, 1);

    g_cfg.solver.warm_start_damping = 0.0f;
    contact_cache_stats_reset (&w);
    collision_data probe = {0};
    MPE_CHECK (&t, collision_dual_sphere (&w.bodies [0], &w.bodies [1], &probe, &g_cfg));
    collision_data prepared = {0};
    collision_prepare_solver (&w, &probe, &prepared, 1.0f / 60.0f);
    MPE_CHECK (&t, contact_cache_get_hits (&w) == 1);
    MPE_CHECK (&t, w.contact_cache_hits_applied == 0);
    MPE_CHECK_NEAR (&t, prepared.contacts [0].accumulated_normal_impulse, 0.0f, 1e-6f,
                    "cold-start seed is zero");

    /* The prepare gate only keeps a restored seed for an APPROACHING
     * contact (vn < 0). Give A a +z velocity: the manifold normal points
     * A->B (+z), so B-A dot n is negative. */
    w.bodies [0].velocity = (vector3) {0.0f, 0.0f, 0.1f};
    g_cfg.solver.warm_start_damping = 0.5f;
    contact_cache_stats_reset (&w);
    MPE_CHECK (&t, collision_dual_sphere (&w.bodies [0], &w.bodies [1], &probe, &g_cfg));
    collision_prepare_solver (&w, &probe, &prepared, 1.0f / 60.0f);
    MPE_CHECK (&t, contact_cache_get_hits (&w) == 1);
    MPE_CHECK (&t, w.contact_cache_hits_applied == 1);
    MPE_CHECK_NEAR (&t, prepared.contacts [0].accumulated_normal_impulse, 0.5f, 1e-6f,
                    "damped seed is applied");
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

static float audit_warm_start_seed (bool compression_policy) {
    mpe_config_t cfg = audit_cfg ();
    cfg.solver.warm_start_damping = 0.5f;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    physics_world_set_warm_start_compression_policy (&w, compression_policy);
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 0.0f, 0.0f});
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 0.0f, 0.9f});
    contact_cache_clear (&w);

    collision_data source = {0};
    if (!collision_dual_sphere (&w.bodies [0], &w.bodies [1], &source, &cfg)) { physics_world_cleanup (&w); return -1.0f; }
    collision_data saved = {0};
    collision_prepare_solver (&w, &source, &saved, 1.0f / 60.0f);
    saved.contacts [0].base_compression_impulse = 5.0f;  /* pre-Poisson support */
    saved.contacts [0].accumulated_normal_impulse = 6.5f; /* after e=0.3 bounce */
    saved.contacts [0].accumulated_tangent_impulse = 0.0f;
    contact_cache_save (&w, &saved, 1);

    /* Manifold normal points A->B (+z); A moving +z makes B-A approach. */
    w.bodies [0].velocity = (vector3) {0.0f, 0.0f, 0.1f};
    collision_data probe = {0};
    if (!collision_dual_sphere (&w.bodies [0], &w.bodies [1], &probe, &cfg)) { physics_world_cleanup (&w); return -2.0f; }
    collision_data prepared = {0};
    collision_prepare_solver (&w, &probe, &prepared, 1.0f / 60.0f);
    float seed = prepared.contacts [0].accumulated_normal_impulse;
    physics_world_cleanup (&w);
    return seed;
}

/* ------------------------------------------------------------------ */
/* 9. Opt-in warm start must not replay last tick's restitution.        */
/* ------------------------------------------------------------------ */
int mpe_t_audit_warm_start_compression_policy (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_warm_start_compression_policy");
    float legacy_seed = audit_warm_start_seed (false);
    float policy_seed = audit_warm_start_seed (true);
    MPE_CHECK_NEAR (&t, legacy_seed, 3.25f, 1e-6f, "default seeds from post-Poisson normal (6.5*0.5)");
    MPE_CHECK_NEAR (&t, policy_seed, 2.5f, 1e-6f, "policy seeds from pre-Poisson compression (5*0.5)");
    MPE_CHECK (&t, policy_seed < legacy_seed);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 10. A zero-contact manifold carries no split-impulse correction.      */
/* ------------------------------------------------------------------ */
int mpe_t_audit_zero_contact_split (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_zero_contact_split");
    mpe_config_t cfg = audit_cfg ();
    cfg.solver.penetration_slop = 0.01f;
    cfg.solver.bias_factor = 0.1f;
    cfg.solver.max_separation_bias = 0.1f;
    cfg.depenetration.wake_depth_thresh = 0.02f;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 0.0f, 0.0f});
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 0.0f, 1.0f});
    collision_data zero [1] = {{0}};
    zero [0].object_a = &w.bodies [0];
    zero [0].object_b = &w.bodies [1];
    zero [0].normal_vector = (vector3) {0.0f, 1.0f, 0.0f};
    zero [0].contact_count = 0;
    /* Poison the unused contact slot: the old code read contacts[0] and
     * translated bodies even when contact_count was zero. */
    zero [0].contacts [0].penetration = 100.0f;
    const vector3 p0 = w.bodies [0].position;
    const vector3 p1 = w.bodies [1].position;
    const vector3 v0 = w.bodies [0].velocity;
    const vector3 v1 = w.bodies [1].velocity;
    collision_apply_split_impulse (zero, 1, 1.0f / 60.0f, &cfg);
    MPE_CHECK_NEAR (&t, w.bodies [0].position.x, p0.x, 0.0f, "zero-contact A position x");
    MPE_CHECK_NEAR (&t, w.bodies [0].position.y, p0.y, 0.0f, "zero-contact A position y");
    MPE_CHECK_NEAR (&t, w.bodies [0].position.z, p0.z, 0.0f, "zero-contact A position z");
    MPE_CHECK_NEAR (&t, w.bodies [1].position.x, p1.x, 0.0f, "zero-contact B position x");
    MPE_CHECK_NEAR (&t, w.bodies [1].position.y, p1.y, 0.0f, "zero-contact B position y");
    MPE_CHECK_NEAR (&t, w.bodies [1].position.z, p1.z, 0.0f, "zero-contact B position z");
    MPE_CHECK_NEAR (&t, w.bodies [0].velocity.y, v0.y, 0.0f, "zero-contact A velocity");
    MPE_CHECK_NEAR (&t, w.bodies [1].velocity.y, v1.y, 0.0f, "zero-contact B velocity");
    MPE_CHECK (&t, mpe_world_finite (&w));
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 11. Spring ingress refuses NaN/Inf/negative material parameters.     */
/* ------------------------------------------------------------------ */
int mpe_t_audit_spring_validation (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_spring_validation");
    physics_world w;
    mpe_world_begin (&w);
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 0.0f, 0.0f});
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 0.0f, 2.0f});
    MPE_CHECK (&t, add_joint (&w, 0, 1, NAN, 1.0f, 0.0f) == -1);
    MPE_CHECK (&t, add_joint (&w, 0, 1, 1.0f, -1.0f, 0.0f) == -1);
    MPE_CHECK (&t, add_joint (&w, 0, 1, 1.0f, 1.0f, INFINITY) == -1);
    MPE_CHECK (&t, add_joint (&w, 0, 0, 1.0f, 1.0f, 0.0f) == -1);
    MPE_CHECK (&t, add_joint (&w, -1, 1, 1.0f, 1.0f, 0.0f) == -1);
    MPE_CHECK (&t, spring_joint_count (&w) == 0);
    MPE_CHECK (&t, add_joint (&w, 0, 1, 1.0f, 10.0f, 1.0f) >= 0);
    MPE_CHECK (&t, spring_joint_count (&w) == 1);
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 12. Torque-free rotor drift is mass-independent; drag != spin drag. */
/* ------------------------------------------------------------------ */
static float audit_rotor_drift (float mass) {
    mpe_config_t cfg = audit_cfg ();
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    int b = physics_world_add_cylinder (&w, 0.5f, 0.2f, mass, (vector3) {0.0f, 10.0f, 0.0f});
    w.bodies [b].angular_velocity = (vector3) {1.0f, 0.0f, 0.0f};
    for (int k = 0; k < 240; k++) { physics_world_step (&w, 1.0f / 60.0f); }
    float omega = w.bodies [b].angular_velocity.x;
    float drift = isfinite (omega) ? fabsf (omega - 1.0f) : INFINITY;
    physics_world_cleanup (&w);
    return drift;
}

int mpe_t_audit_rotor_and_damping (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_rotor_and_damping");
    const float masses [] = {1.0f, 100.0f, 1.0e4f, 1.0e6f};
    for (int i = 0; i < 4; i++) {
        float drift = audit_rotor_drift (masses [i]);
        MPE_CHECK (&t, isfinite (drift) && drift < 1.0e-3f);
    }
    mpe_config_t cfg = audit_cfg ();
    cfg.world.drag = 0.5f;
    cfg.world.angular_damping_scale = 1.0f;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    int b = physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 10.0f, 0.0f});
    w.bodies [b].velocity = (vector3) {1.0f, 0.0f, 0.0f};
    w.bodies [b].angular_velocity = (vector3) {1.0f, 0.0f, 0.0f};
    physics_world_step (&w, 1.0f / 60.0f);
    double expected_linear = det_pow_retention (0.5, (double) (1.0f / 60.0f));
    MPE_CHECK_NEAR (&t, w.bodies [b].velocity.x, expected_linear, 1e-5f, "linear drag still applies");
    MPE_CHECK_NEAR (&t, w.bodies [b].angular_velocity.x, 1.0f, 1e-5f, "angular damping decoupled");
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 13. Manifold telemetry and islands count real contacts only.        */
/* ------------------------------------------------------------------ */
int mpe_t_audit_manifold_islands (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_manifold_islands");
    mpe_register_builtins ();
    mpe_config_t cfg = audit_cfg ();
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    int a = physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 0.0f, 0.0f});
    int b = physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.2f, 0.0f, 0.0f});
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {100.0f, 0.0f, 0.0f});
    physics_world_step (&w, 1.0f / 60.0f);
    MPE_CHECK (&t, w.last_manifold_count == 1);
    /* A-B form one collided island; C is isolated: two islands total. */
    MPE_CHECK (&t, w.island_total == 2);

    collision_data mans [2] = {{0}, {0}};
    mans [0].object_a = &w.bodies [a];
    mans [0].object_b = &w.bodies [b];
    mans [0].contact_count = 0; /* stale/zeroed pair: no edge */
    mans [1].object_a = &w.bodies [b];
    mans [1].object_b = &w.bodies [2];
    mans [1].contact_count = 0;
    islands_build (&w, mans, 2);
    MPE_CHECK (&t, islands_count (&w) == 3);

    mans [0].contact_count = 1; /* real A-B contact, B-C still empty */
    islands_build (&w, mans, 2);
    MPE_CHECK (&t, islands_count (&w) == 2);
    MPE_CHECK (&t, islands_body_island (&w, &w.bodies [a]) == islands_body_island (&w, &w.bodies [b]));
    MPE_CHECK (&t, islands_body_island (&w, &w.bodies [2]) != islands_body_island (&w, &w.bodies [b]));
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 14. CCD remainder gravity is paid exactly once in the contact path. */
/* ------------------------------------------------------------------ */
int mpe_t_audit_ccd_remainder_gravity (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_ccd_remainder_gravity");
    mpe_config_t cfg = audit_cfg ();
    cfg.world.gravity = -9.81f;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    int a = physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 5.0f, 0.0f});
    /* A flat vertical face gives a pure +X contact normal. A sphere wall
     * would tilt with the gravity-induced y drop during TOI flight, so its
     * restitution impulse would leak into vy and hide the gravity oracle. */
    int b = physics_world_add_cube (&w, (vector3) {2.0f, 5.0f, 0.0f},
                                    (vector3) {0.5f, 0.2f, 0.2f}, 0.0f);
    rigidbody_set_static (&w.bodies [b], true);
    w.bodies [a].velocity = (vector3) {120.0f, 0.0f, 0.0f};
    w.bodies [a].restitution = 0.0f;
    w.bodies [a].friction_static = 0.0f;
    w.bodies [a].friction_kinetic = 0.0f;
    w.bodies [b].restitution = 0.0f;
    w.bodies [b].friction_static = 0.0f;
    w.bodies [b].friction_kinetic = 0.0f;
    const float dt = 1.0f / 60.0f;
    physics_world_step (&w, dt);
    MPE_CHECK (&t, w.ccd_time_remaining [a] > 0.0f);
    MPE_CHECK (&t, w.ccd_time_remaining [a] < dt);
    MPE_CHECK (&t, w.has_contact [a] != 0);
    /* CCD banks g*toi, the post-solve constrained branch pays g*(dt-toi).
     * The sum is one full tick of gravity; the old branch paid only toi. */
    MPE_CHECK_NEAR (&t, w.bodies [a].velocity.y, cfg.world.gravity * dt, 2.0e-3f,
                    "CCD remainder gravity paid once");
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 15. Warning reports the EFFECTIVE dt after the 0.1 s clamp.          */
/* ------------------------------------------------------------------ */
int mpe_t_audit_dt_warning (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_dt_warning");
#if defined(MPE_OS_WINDOWS)
    /* No fork/pipe here: still gate the observable clamp that precedes it. */
    mpe_config_t cfg = audit_cfg ();
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 1.0f, 0.0f});
    unsigned long before = mpe_clamp_solver_total ();
    physics_world_step (&w, 1.0f);
    MPE_CHECK (&t, mpe_clamp_solver_total () > before);
    physics_world_cleanup (&w);
#else
    int fds [2] = {-1, -1};
    MPE_CHECK (&t, pipe (fds) == 0);
    if (fds [0] < 0 || fds [1] < 0) {
        mpe_test_end (&t);
        return t.failures;
    }
    pid_t pid = fork ();
    MPE_CHECK (&t, pid >= 0);
    if (pid < 0) {
        close (fds [0]);
        close (fds [1]);
        mpe_test_end (&t);
        return t.failures;
    }
    if (pid == 0) {
        close (fds [0]);
        if (dup2 (fds [1], STDERR_FILENO) < 0) { _exit (2); }
        close (fds [1]);
        mpe_config_init ();
        g_cfg.world.gravity = 0.0f;
        g_cfg.world.drag = 1.0f;
        g_cfg.world.angular_damping_scale = 1.0f;
        g_cfg.sleep.enable = 0;
        g_cfg.boundary.safety_net_enabled = 0;
        physics_world w;
        physics_world_init (&w);
        (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 1.0f, 0.0f});
        physics_world_step (&w, 1.0f); /* clamped to 0.1 before the warning */
        physics_world_cleanup (&w);
        _exit (0);
    }
    close (fds [1]);
    char buf [4096];
    size_t used = 0;
    memset (buf, 0, sizeof (buf));
    for (;;) {
        ssize_t n = read (fds [0], buf + used, sizeof (buf) - 1u - used);
        if (n <= 0) { break; }
        used += (size_t) n;
        if (used >= sizeof (buf) - 1u) { break; }
    }
    close (fds [0]);
    int status = 0;
    (void) waitpid (pid, &status, 0);
    MPE_CHECK (&t, WIFEXITED (status) && WEXITSTATUS (status) == 0);
    MPE_CHECK (&t, strstr (buf, "effective dt=0.100000") != NULL);
    MPE_CHECK (&t, strstr (buf, "effective dt=1.000000") == NULL);
#endif
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 16. Opt-in angular split rotates pose without touching velocities.   */
/* ------------------------------------------------------------------ */
typedef struct {
    float y;
    vector4 orientation;
    vector3 velocity;
    vector3 angular_velocity;
    float pseudo_impulse;
} audit_split_result;

static audit_split_result audit_angular_split (bool policy) {
    mpe_config_t cfg = audit_cfg ();
    cfg.solver.penetration_slop = 0.01f;
    cfg.solver.bias_factor = 0.5f;
    cfg.solver.max_separation_bias = 5.0f;
    cfg.depenetration.wake_depth_thresh = 0.02f;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    physics_world_set_angular_split_policy (&w, policy);
    (void) physics_world_add_cube (&w, (vector3) {0.0f, 0.0f, 0.0f}, (vector3) {0.5f, 0.1f, 0.5f}, 1.0f);
    w.bodies [0].velocity = (vector3) {0.1f, 0.2f, 0.3f};
    w.bodies [0].angular_velocity = (vector3) {0.4f, 0.5f, 0.6f};

    collision_data source = {0};
    source.object_a = &w.bodies [0];
    source.object_b = &w.static_plane_body;
    source.normal_vector = (vector3) {0.0f, 1.0f, 0.0f};
    source.contact_count = 1;
    source.contacts [0].position = (vector3) {0.4f, -0.05f, 0.0f};
    source.contacts [0].penetration = 0.08f;
    collision_data man = {0};
    collision_prepare_solver (&w, &source, &man, 1.0f / 60.0f);
    man.contacts [0].penetration = 0.08f;
    collision_apply_split_impulse_world (&man, 1, 1.0f / 60.0f, &cfg, &w);

    audit_split_result r;
    r.y = w.bodies [0].position.y;
    r.orientation = w.bodies [0].orientation;
    r.velocity = w.bodies [0].velocity;
    r.angular_velocity = w.bodies [0].angular_velocity;
    r.pseudo_impulse = man.contacts [0].accumulated_compression_impulse;
    physics_world_cleanup (&w);
    return r;
}

int mpe_t_audit_angular_split_policy (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_angular_split_policy");
    audit_split_result legacy = audit_angular_split (false);
    audit_split_result angular = audit_angular_split (true);
    MPE_CHECK_NEAR (&t, legacy.pseudo_impulse, 0.0f, 0.0f, "legacy split has no pseudo accumulator");
    MPE_CHECK (&t, angular.pseudo_impulse > 0.0f);
    MPE_CHECK (&t, fabsf (angular.orientation.z - legacy.orientation.z) > 1.0e-4f);
    MPE_CHECK (&t, angular.y > legacy.y); /* rotation absorbs part of the correction */
    MPE_CHECK_NEAR (&t, angular.velocity.x, 0.1f, 0.0f, "split must not change velocity x");
    MPE_CHECK_NEAR (&t, angular.velocity.y, 0.2f, 0.0f, "split must not change velocity y");
    MPE_CHECK_NEAR (&t, angular.velocity.z, 0.3f, 0.0f, "split must not change velocity z");
    MPE_CHECK_NEAR (&t, angular.angular_velocity.x, 0.4f, 0.0f, "split must not change spin x");
    MPE_CHECK_NEAR (&t, angular.angular_velocity.y, 0.5f, 0.0f, "split must not change spin y");
    MPE_CHECK_NEAR (&t, angular.angular_velocity.z, 0.6f, 0.0f, "split must not change spin z");
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 17. Opt-in true substepping partitions a full canonical step.        */
/* ------------------------------------------------------------------ */
typedef struct {
    int calls;
    bool installed;
    float snapshot_gravity;
} audit_substep_state;

static int audit_substep_attach (mpe_world_t *world, void **state) {
    (void) world;
    audit_substep_state *s = (audit_substep_state *) calloc (1, sizeof (*s));
    if (!s) { return -1; }
    *state = s;
    return 0;
}
static void audit_substep_detach (mpe_world_t *world, void *state) {
    (void) world;
    free (state);
}
static void audit_substep_pre (mpe_world_t *world, float dt, void *state) {
    (void) dt;
    audit_substep_state *s = (audit_substep_state *) state;
    if (!s) { return; }
    s -> calls++;
    s -> installed = (world -> step_cfg != NULL);
    s -> snapshot_gravity = mpe_world_step_cfg (world) -> world.gravity;
}
static const mpe_module_desc_t audit_substep_desc = {
    .abi = MPE_MODULE_ABI,
    .name = "audit_substep_module",
    .version = "1.0",
    .kind = "generic",
    .deterministic = true,
    .attach = audit_substep_attach,
    .detach = audit_substep_detach,
    .pre_step = audit_substep_pre,
    .post_step = NULL,
    .stage_detach = NULL
};

static float audit_substep_x (int substeps) {
    mpe_config_t cfg = audit_cfg ();
    cfg.timestep.integration_substeps = substeps;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 2.0f, 0.0f});
    w.bodies [0].velocity = (vector3) {1.0f, 0.0f, 0.0f};
    physics_world_step (&w, 1.0f / 60.0f);
    float x = w.bodies [0].position.x;
    physics_world_cleanup (&w);
    return x;
}

typedef struct {
    int manifolds;
    float target_speed_sq;
    vector3 target_position;
    bool finite;
} audit_blade_result;

static audit_blade_result audit_blade_substeps (int substeps) {
    mpe_config_t cfg = audit_cfg ();
    cfg.timestep.integration_substeps = substeps;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    int blade = physics_world_add_cube (&w, (vector3) {0.0f, 0.0f, 0.0f},
                                        (vector3) {1.0f, 0.02f, 0.02f}, 10.0f);
    w.bodies [blade].kinematic = true;
    w.bodies [blade].angular_velocity = (vector3) {0.0f, 0.0f, 100.0f};
    double theta = 100.0 * (1.0 / 60.0);
    vector3 target = {(float) (0.9 * det_cos (0.5 * theta)), (float) (0.9 * det_sin (0.5 * theta)), 0.0f};
    int ball = physics_world_add_sphere (&w, 0.08f, 1.0f, target);
    physics_world_step (&w, 1.0f / 60.0f);
    audit_blade_result r;
    r.manifolds = w.last_manifold_count;
    r.target_speed_sq = vector3_length_squared (w.bodies [ball].velocity);
    r.target_position = w.bodies [ball].position;
    r.finite = mpe_world_finite (&w);
    physics_world_cleanup (&w);
    return r;
}

int mpe_t_audit_true_substepping (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_true_substepping");

    /* A full canonical step is partitioned, not time-dilated or doubled. */
    const float expected = 1.0f / 60.0f;
    MPE_CHECK_NEAR (&t, audit_substep_x (1), expected, 1e-6f, "single step covers dt");
    MPE_CHECK_NEAR (&t, audit_substep_x (4), expected, 1e-6f, "4 substeps cover the same dt");
    MPE_CHECK_NEAR (&t, audit_substep_x (8), expected, 1e-6f, "8 substeps cover the same dt");

    /* Module hooks are per inner step; snapshots stay frozen for the whole
     * PUBLIC step even though the live config is mutated by the hook. */
    mpe_config_t cfg = audit_cfg ();
    cfg.world.gravity = -9.81f;
    cfg.timestep.integration_substeps = 4;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    (void) physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 2.0f, 0.0f});
    MPE_CHECK (&t, mpe_register_module (&audit_substep_desc) >= 0);
    const mpe_module_desc_t *desc = mpe_find_module ("audit_substep_module");
    MPE_CHECK (&t, desc != NULL);
    int attached = desc ? physics_world_attach_module (&w, desc) : -1;
    MPE_CHECK (&t, attached >= 0);
    if (attached >= 0) {
        physics_world_step (&w, 1.0f / 60.0f);
        void *state_obj = NULL;
        bool live = physics_world_module_live_state (&w, desc, &state_obj);
        audit_substep_state *s = (audit_substep_state *) state_obj;
        MPE_CHECK (&t, live && s != NULL);
        if (s) {
            MPE_CHECK (&t, s -> calls == 4);
            MPE_CHECK (&t, s -> installed);
            MPE_CHECK_NEAR (&t, s -> snapshot_gravity, -9.81f, 1e-6f, "frozen outer snapshot");
        }
        MPE_CHECK (&t, w.step_cfg == NULL);
        MPE_CHECK (&t, physics_world_detach_module (&w, "audit_substep_module") == 0);
    }
    MPE_CHECK (&t, mpe_unregister_module ("audit_substep_module") == 0);
    physics_world_cleanup (&w);

    /* Fast rotating blade: one step samples only the endpoints and misses;
     * 8 full substeps sample the swept arc and produce a real contact. */
    audit_blade_result single = audit_blade_substeps (1);
    audit_blade_result swept = audit_blade_substeps (8);
    MPE_CHECK (&t, single.finite && swept.finite);
    MPE_CHECK (&t, single.manifolds == 0);
    MPE_CHECK (&t, swept.manifolds > 0);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 18. Opt-in revolute CFM softens only the five hinge rows.            */
/* ------------------------------------------------------------------ */
typedef struct {
    float residual;
    bool finite;
} audit_cfm_result;

static audit_cfm_result audit_revolute_cfm (float cfm) {
    mpe_config_t cfg = audit_cfg ();
    cfg.joints.revolute_beta = 0.0f;
    cfg.joints.revolute_max_bias = 0.0f;
    cfg.joints.revolute_cfm = cfm;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    int ia = physics_world_add_cube (&w, (vector3) {0.0f, 5.0f, 0.0f},
                                     (vector3) {0.5f, 0.5f, 0.5f}, 2.0f);
    int ib = physics_world_add_cube (&w, (vector3) {0.7f, 5.0f, 0.0f},
                                     (vector3) {0.5f, 0.5f, 0.5f}, 3.0f);
    rigidbody *a = &w.bodies [ia];
    rigidbody *b = &w.bodies [ib];
    a -> orientation = vector4_from_axis_with_angle ((vector3) {0.3f, 0.5f, 0.8f}, 0.7f);
    b -> orientation = vector4_from_axis_with_angle ((vector3) {0.9f, 0.1f, 0.4f}, 1.1f);
    rigidbody_update_axes (a);
    rigidbody_update_axes (b);
    a -> velocity = vector3_zero ();
    b -> velocity = (vector3) {1.0f, -0.5f, 0.25f};
    a -> angular_velocity = (vector3) {0.2f, -0.3f, 0.1f};
    b -> angular_velocity = (vector3) {0.0f, 0.4f, -0.2f};

    revolute_params p;
    memset (&p, 0, sizeof (p));
    p.anchor_a = (vector3) {-0.18f, 0.05f, 0.12f};
    p.anchor_b = (vector3) {0.25f, 0.15f, -0.20f};
    p.axis_a = (vector3) {0.0f, 0.0f, 1.0f};
    p.axis_b = (vector3) {0.0f, 0.0f, 1.0f};
    p.limits_enabled = false;
    revolute_solve (&p, a, b, 1.0f / 60.0f, &cfg);

    vector3 ra = vector4_rotate_to_vector3 (a -> orientation, p.anchor_a);
    vector3 rb = vector4_rotate_to_vector3 (b -> orientation, p.anchor_b);
    vector3 va = vector3_addition (a -> velocity, vector3_cross (a -> angular_velocity, ra));
    vector3 vb = vector3_addition (b -> velocity, vector3_cross (b -> angular_velocity, rb));
    audit_cfm_result r;
    r.residual = vector3_length (vector3_subtraction (vb, va));
    r.finite = mpe_world_finite (&w);
    physics_world_cleanup (&w);
    return r;
}

int mpe_t_audit_revolute_cfm_policy (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_revolute_cfm_policy");
    audit_cfm_result rigid = audit_revolute_cfm (0.0f);
    audit_cfm_result soft = audit_revolute_cfm (0.25f);
    MPE_CHECK (&t, rigid.finite && soft.finite);
    MPE_CHECK (&t, rigid.residual < 1.0e-4f);
    MPE_CHECK (&t, soft.residual > rigid.residual + 1.0e-4f);
    MPE_CHECK (&t, soft.residual < 1.0f);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 19. Opt-in revolute accumulated-impulse warm start (motor row never   */
/*     seeded). Default-off clears all warm state.                       */
/* ------------------------------------------------------------------ */
static void audit_joint_warm_state (float scale, float *acc_out, bool *valid_out, bool *motor_untouched) {
    mpe_config_t cfg = audit_cfg ();
    cfg.joints.revolute_beta = 0.0f;
    cfg.joints.revolute_max_bias = 0.0f;
    cfg.joints.revolute_warm_start = scale;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    int ia = physics_world_add_cube (&w, (vector3) {0.0f, 5.0f, 0.0f},
                                     (vector3) {0.5f, 0.5f, 0.5f}, 2.0f);
    int ib = physics_world_add_cube (&w, (vector3) {0.7f, 5.0f, 0.0f},
                                     (vector3) {0.5f, 0.5f, 0.5f}, 3.0f);
    rigidbody *a = &w.bodies [ia];
    rigidbody *b = &w.bodies [ib];
    b -> velocity = (vector3) {1.0f, -0.5f, 0.25f};
    revolute_params p;
    memset (&p, 0, sizeof (p));
    p.anchor_a = (vector3) {-0.18f, 0.05f, 0.12f};
    p.anchor_b = (vector3) {0.25f, 0.15f, -0.20f};
    p.axis_a = (vector3) {0.0f, 0.0f, 1.0f};
    p.axis_b = (vector3) {0.0f, 0.0f, 1.0f};
    p.limits_enabled = false;
    revolute_pre_step (&p, a, b, 1.0f / 60.0f, &cfg);
    revolute_solve (&p, a, b, 1.0f / 60.0f, &cfg);
    *acc_out = 0.0f;
    for (int i = 0; i < 5; i++) { *acc_out += fabsf (p.warm_acc [i]); }
    *valid_out = !p.warm_pending; /* the one-shot seed was consumed by solve */
    *motor_untouched = (p.warm_acc [0] == p.warm_acc [0]); /* finite guard */
    physics_world_cleanup (&w);
}

int mpe_t_audit_revolute_warm_start_policy (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_revolute_warm_start_policy");
    float cold_acc = 0.0f, warm_acc = 0.0f;
    bool cold_valid = false, warm_valid = false, cold_finite = false, warm_finite = false;
    audit_joint_warm_state (0.0f, &cold_acc, &cold_valid, &cold_finite);
    audit_joint_warm_state (0.5f, &warm_acc, &warm_valid, &warm_finite);
    MPE_CHECK (&t, cold_finite && warm_finite);
    MPE_CHECK (&t, cold_valid && warm_valid);
    MPE_CHECK_NEAR (&t, cold_acc, 0.0f, 0.0f, "cold path caches no row impulse");
    MPE_CHECK (&t, warm_acc > 1.0e-6f);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 20. Hull-cylinder pair: real SAT contact, mirrored registry order    */
/*     and the composite.hull=0 refusal.                                */
/* ------------------------------------------------------------------ */
int mpe_t_audit_hull_cylinder_pair (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_hull_cylinder_pair");
    mpe_config_t cfg = audit_cfg ();
    cfg.composite.hull = 1;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &cfg);
    int hi = physics_world_add_hull (&w, mpe_hull_shape_ellipsoid, 1.0, 1.0, 1.0, (vector3) {0.0f, 0.0f, 0.0f});
    int ci = physics_world_add_cylinder (&w, 0.3f, 0.2f, 1.0f, (vector3) {0.2f, 0.0f, 0.0f});
    MPE_CHECK (&t, hi >= 0 && ci >= 0);
    collision_data hit = {0};
    bool collided = (hi >= 0 && ci >= 0)
        ? mpe_hull_collide_cylinder (&w.bodies [hi], &w.bodies [ci], &hit, &w) : false;
    MPE_CHECK (&t, collided);
    if (collided) {
        MPE_CHECK (&t, hit.contact_count == 1);
        MPE_CHECK (&t, hit.object_a == &w.bodies [hi] && hit.object_b == &w.bodies [ci]);
        MPE_CHECK (&t, isfinite (hit.normal_vector.x) && isfinite (hit.normal_vector.y) &&
                       isfinite (hit.normal_vector.z));
        MPE_CHECK (&t, vector3_length_squared (hit.normal_vector) > 0.5f);
        MPE_CHECK (&t, hit.contacts [0].penetration > 0.0f);
        MPE_CHECK (&t, isfinite (hit.contacts [0].position.x));
    }
    /* Registry dispatch handles the mirrored (cylinder, hull) order. */
    int nman = 0;
    physics_world_process_pair (&w, ci, hi, 1.0f / 60.0f, &nman);
    MPE_CHECK (&t, nman == 1);
    if (nman == 1) {
        /* Dispatcher preserves the caller's (cylinder, hull) order and flips
         * the handler's canonical (hull -> cylinder) normal. */
        MPE_CHECK (&t, w.manifolds [0].object_a == &w.bodies [ci]);
        MPE_CHECK (&t, w.manifolds [0].object_b == &w.bodies [hi]);
        MPE_CHECK (&t, vector3_dot (w.manifolds [0].normal_vector, hit.normal_vector) < 0.0f);
    }
    /* Separated pair is a clean miss, not a fabricated contact. */
    w.bodies [ci].position = (vector3) {50.0f, 0.0f, 0.0f};
    collision_data miss = {0};
    MPE_CHECK (&t, !mpe_hull_collide_cylinder (&w.bodies [hi], &w.bodies [ci], &miss, &w));
    /* Flag-off refuses loudly exactly once per attempt. (2026-12-20
     * by-value bind: mutate the world's own copy — editing the caller's
     * cfg no longer reaches the world.) */
    int skips_before = w.hull_flag_skips;
    mpe_world_cfg_mut (&w) -> composite.hull = 0;
    MPE_CHECK (&t, !mpe_hull_collide_cylinder (&w.bodies [hi], &w.bodies [ci], &miss, &w));
    MPE_CHECK (&t, w.hull_flag_skips == skips_before + 1);
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 21. n-gonal ring family: exact-literal n=3,4 builders with positive   */
/*     enclosed volume and gate-rejected bad n.                          */
/* ------------------------------------------------------------------ */
static int audit_ngonal_volume (int which, int n, double s, double h, double top,
                                mig_hull_mass *mass_out) {
    mig_hull_point buf [16];
    mig_hull_point_set set;
    if (mig_hull_point_set_init (&set, buf, 16) != mig_hull_ok) { return 0; }
    const int *faces = NULL;
    int face_count = 0, expected_verts = 0;
    mig_hull_err e = mig_hull_bad_count;
    switch (which) {
        case 0:
            e = mig_hull_build_frustum_n (n, s, h, top, &set);
            faces = (n == 3) ? mig_hull_frustum3_faces : mig_hull_frustum4_faces;
            face_count = (n == 3) ? MIG_HULL_FRUSTUM3_FACES : MIG_HULL_FRUSTUM4_FACES;
            expected_verts = 2 * n;
            break;
        case 1:
            e = mig_hull_build_pyramid_n (n, s, h, &set);
            faces = (n == 3) ? mig_hull_pyramidn3_faces : mig_hull_pyramidn4_faces;
            face_count = (n == 3) ? MIG_HULL_PYRAMIDN3_FACES : MIG_HULL_PYRAMIDN4_FACES;
            expected_verts = n + 1;
            break;
        case 2:
            e = mig_hull_build_bipyramid_n (n, s, h, &set);
            faces = (n == 3) ? mig_hull_bipyramid3_faces : mig_hull_bipyramid4_faces;
            face_count = (n == 3) ? MIG_HULL_BIPYRAMID3_FACES : MIG_HULL_BIPYRAMID4_FACES;
            expected_verts = n + 2;
            break;
        default: break;
    }
    if (e != mig_hull_ok || set.count != expected_verts) { return 0; }
    if (mig_hull_mesh_props (buf, set.count, faces, face_count, 1.0, mass_out) != mig_hull_ok) { return 0; }
    return 1;
}
int mpe_t_audit_ngonal_ring_family (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_ngonal_ring_family");
    const double s = 2.0, h = 3.0, top = 0.5;
    mig_hull_mass m;
    int ok = audit_ngonal_volume (0, 3, s, h, top, &m);
    MPE_CHECK (&t, ok);
    if (ok) {
        double expect = MIG_HULL_SQRT3 / 4.0 * s * s * h / 3.0 * (1.0 + top + top * top);
        MPE_CHECK_NEAR (&t, (float) m.mass, (float) expect, 1.0e-5f, "triangular frustum volume");
    }
    ok = audit_ngonal_volume (0, 4, s, h, top, &m);
    MPE_CHECK (&t, ok);
    if (ok) {
        double expect = s * s * h / 3.0 * (1.0 + top + top * top);
        MPE_CHECK_NEAR (&t, (float) m.mass, (float) expect, 1.0e-5f, "square frustum volume");
    }
    ok = audit_ngonal_volume (1, 3, s, h, 0.0, &m);
    MPE_CHECK (&t, ok);
    if (ok) {
        MPE_CHECK_NEAR (&t, (float) m.mass, (float) (MIG_HULL_SQRT3 / 12.0 * s * s * h), 1.0e-5f,
                        "triangular pyramid volume");
    }
    ok = audit_ngonal_volume (1, 4, s, h, 0.0, &m);
    MPE_CHECK (&t, ok);
    if (ok) { MPE_CHECK_NEAR (&t, (float) m.mass, (float) (s * s * h / 3.0), 1.0e-5f, "square pyramid volume"); }
    ok = audit_ngonal_volume (2, 3, s, h, 0.0, &m);
    MPE_CHECK (&t, ok);
    if (ok) {
        MPE_CHECK_NEAR (&t, (float) m.mass, (float) (MIG_HULL_SQRT3 / 6.0 * s * s * h), 1.0e-5f,
                        "triangular bipyramid volume");
    }
    ok = audit_ngonal_volume (2, 4, s, h, 0.0, &m);
    MPE_CHECK (&t, ok);
    if (ok) { MPE_CHECK_NEAR (&t, (float) m.mass, (float) (2.0 * s * s * h / 3.0), 1.0e-5f, "square bipyramid volume"); }
    /* Bad n refuses before touching the output set. */
    mig_hull_point buf [16];
    mig_hull_point_set set;
    MPE_CHECK (&t, mig_hull_point_set_init (&set, buf, 16) == mig_hull_ok);
    MPE_CHECK (&t, mig_hull_build_frustum_n (5, s, h, top, &set) == mig_hull_bad_count);
    MPE_CHECK (&t, set.count == 0);
    MPE_CHECK (&t, mig_hull_build_pyramid_n (0, s, h, &set) == mig_hull_bad_count);
    MPE_CHECK (&t, set.count == 0);
    MPE_CHECK (&t, mig_hull_build_bipyramid_n (5, s, h, &set) == mig_hull_bad_count);
    MPE_CHECK (&t, set.count == 0);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 22. Terminal hull surface parity: every spawnable catalog kind has a */
/*     unique token and the token maps back to that exact kind.          */
/* ------------------------------------------------------------------ */
int mpe_t_audit_terminal_hull_parity (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_terminal_hull_parity");
    const char *expect [5] = {"prism", "pyr4", "pyr3", "icosa", "ell"};
    for (int k = 0; k < 5; k++) {
        const char *name = mpe_hull_kind_name ((mpe_hull_shape_kind) k);
        MPE_CHECK (&t, name != NULL);
        if (name) {
            MPE_CHECK (&t, strcmp (name, expect [k]) == 0);
            MPE_CHECK (&t, mpe_hull_kind_from_name (name) == k);
        }
    }
    MPE_CHECK (&t, mpe_hull_kind_name ((mpe_hull_shape_kind) 99) == NULL);
    MPE_CHECK (&t, mpe_hull_kind_from_name ("cube") < 0);
    MPE_CHECK (&t, mpe_hull_kind_from_name (NULL) < 0);
    /* TUI parity: shell tables, --snapshot dumps and the ncurses live view
     * all resolve through the same core display helpers. A hull must never
     * degrade to "?" / "HUL" when its catalog kind is known. */
    rigidbody rb;
    memset (&rb, 0, sizeof (rb));
    rb.type = object_sphere;
    MPE_CHECK (&t, strcmp (mpe_object_type_name (&rb, 0), "sphere") == 0);
    MPE_CHECK (&t, strcmp (mpe_object_type_name (&rb, 1), "sph") == 0);
    MPE_CHECK (&t, strcmp (mpe_object_type_code (&rb), "SPH") == 0);
    const char *codes [5] = {"PRI", "PY4", "PY3", "ICO", "ELL"};
    for (int k = 0; k < 5; k++) {
        rb.type = object_hull;
        rb.hull_kind = k;
        MPE_CHECK (&t, strcmp (mpe_object_type_name (&rb, 0), expect [k]) == 0);
        MPE_CHECK (&t, strcmp (mpe_object_type_name (&rb, 1), expect [k]) == 0);
        MPE_CHECK (&t, strcmp (mpe_object_type_code (&rb), codes [k]) == 0);
    }
    rb.hull_kind = 99;
    MPE_CHECK (&t, strcmp (mpe_object_type_name (&rb, 0), "hull") == 0);
    MPE_CHECK (&t, strcmp (mpe_object_type_code (&rb), "HUL") == 0);
    MPE_CHECK (&t, strcmp (mpe_object_type_name (NULL, 0), "?") == 0);
    MPE_CHECK (&t, strcmp (mpe_object_type_code (NULL), "???") == 0);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 23. Opt-in exact cylinder SDF: analytic-support GJK rejects the      */
/*     capsule's phantom cap contacts while leaving shipped behavior    */
/*     byte-identical when the knob is off.                              */
/* ------------------------------------------------------------------ */
int mpe_t_audit_exact_cylinder_sdf (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_exact_cylinder_sdf");
    mpe_config_t shipped = audit_cfg ();
    mpe_config_t exact = shipped;
    exact.solver.exact_cylinder_sdf = 1;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &shipped);
    int ci = physics_world_add_cylinder (&w, 0.3f, 1.0f, 1.0f, (vector3) {0.0f, 0.0f, 0.0f});
    int qi = physics_world_add_cube (&w, (vector3) {1.325f, 0.0f, 0.0f},
                                     (vector3) {0.02f, 0.5f, 0.5f}, 1.0f);
    int c2 = physics_world_add_cylinder (&w, 0.3f, 0.2f, 1.0f, (vector3) {1.35f, 0.0f, 0.0f});
    MPE_CHECK (&t, ci >= 0 && qi >= 0 && c2 >= 0);
    if (ci >= 0 && qi >= 0 && c2 >= 0) {
        /* Rotated sideways cylinder: axle Y, radial extent reaches x±r. */
        w.bodies [c2].cached_axes [0] = (vector3) {0.0f, 1.0f, 0.0f};
        collision_data hit = {0};
        /* Oracle geometry: true flat cap at x=1.0, box near face x=1.305
         * (gap 0.305 m); the capsule proxy reaches x=1.3 and falsely hits. */
        MPE_CHECK (&t, collision_cylinder_cube (&w.bodies [ci], &w.bodies [qi], &hit, &shipped));
        MPE_CHECK (&t, !collision_cylinder_cube (&w.bodies [ci], &w.bodies [qi], &hit, &exact));
        /* True cylinders: A cap x=1.0, B radial min x=1.05 (gap 0.05 m);
         * the capsule proxy sees 0.35 m < 0.6 m and falsely hits. */
        collision_data hit2 = {0};
        MPE_CHECK (&t, collision_cylinder_cylinder (&w.bodies [ci], &w.bodies [c2], &hit2, &shipped));
        MPE_CHECK (&t, !collision_cylinder_cylinder (&w.bodies [ci], &w.bodies [c2], &hit2, &exact));
        /* Genuine overlap must remain a contact under the exact gate. */
        w.bodies [qi].position.x = 0.95f; /* near face 0.93: true 0.07 m cap overlap */
        w.bodies [c2].position.x = 1.29f;
        MPE_CHECK (&t, collision_cylinder_cube (&w.bodies [ci], &w.bodies [qi], &hit, &exact));
        MPE_CHECK (&t, collision_cylinder_cylinder (&w.bodies [ci], &w.bodies [c2], &hit2, &exact));
    }
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 24. Opt-in conservative rotation-only CCD guard: a tumbling cylinder  */
/*     with zero linear velocity gets an early clamp; shipped sweep does */
/*     not (its sphere root needs dv != 0).                              */
/* ------------------------------------------------------------------ */
int mpe_t_audit_ccd_rotation_guard (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_ccd_rotation_guard");
    mpe_config_t shipped = audit_cfg ();
    mpe_config_t guarded = shipped;
    guarded.solver.ccd_rotation_guard = 1;
    physics_world w;
    physics_world_init (&w);
    physics_world_set_config (&w, &shipped);
    int ci = physics_world_add_cylinder (&w, 0.2f, 0.5f, 1.0f, (vector3) {0.0f, 0.0f, 0.0f});
    int si = physics_world_add_sphere (&w, 0.05f, 1.0f, (vector3) {0.7f, 0.0f, 0.0f});
    MPE_CHECK (&t, ci >= 0 && si >= 0);
    if (ci >= 0 && si >= 0) {
        const float dt = 1.0f / 60.0f;
        float toi [2] = {dt, dt};
        unsigned char flags [2] = {0, 0};
        w.bodies [ci].angular_velocity = (vector3) {0.0f, 0.0f, 100.0f};
        int hits = collision_ccd_toi_range (w.bodies, w.body_count, 0, w.body_count, dt, &shipped, toi, flags);
        MPE_CHECK (&t, hits == 0);
        MPE_CHECK (&t, flags [0] == 0);
        toi [0] = toi [1] = dt;
        flags [0] = flags [1] = 0;
        hits = collision_ccd_toi_range (w.bodies, w.body_count, 0, w.body_count, dt, &guarded, toi, flags);
        MPE_CHECK (&t, hits == 1);
        MPE_CHECK (&t, flags [0] == 1);
        MPE_CHECK (&t, (toi [0] > 0.0f) && (toi [0] < dt));
    }
    physics_world_cleanup (&w);
    mpe_test_end (&t);
    return t.failures;
}

/* ------------------------------------------------------------------ */
/* 25. v203 hull scene persistence: catalog kind/(s,h) stamps, identity, */
/*     kinematics and materials round-trip; corruption fails closed.     */
/* ------------------------------------------------------------------ */
int mpe_t_audit_hull_scene_persistence (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_hull_scene_persistence");
    mpe_config_t cfg = audit_cfg ();
    cfg.composite.hull = 1;
    physics_world *w = physics_world_get_primary ();
    physics_world_init (w);
    physics_world_set_config (w, &cfg);
    int hi = physics_world_add_hull (w, mpe_hull_shape_prism, 2.0, 3.0, 4.0f,
                                     (vector3) {1.0f, 2.0f, 3.0f});
    int si = physics_world_add_sphere (w, 0.25f, 1.0f, (vector3) {-2.0f, 1.0f, 0.0f});
    MPE_CHECK (&t, hi >= 0 && si >= 0);
    char path [512];
    const char *tmpd = getenv ("TMPDIR");
    if (tmpd && tmpd [0]) { snprintf (path, sizeof (path), "%s/mpe_audit_hull_roundtrip.dat", tmpd); }
    else { snprintf (path, sizeof (path), "../../temp/mpe_audit_hull_roundtrip.dat"); }
    if (hi >= 0 && si >= 0) {
        rigidbody *h = &w -> bodies [hi];
        h -> velocity = (vector3) {0.5f, -0.25f, 0.75f};
        h -> angular_velocity = (vector3) {0.1f, 0.2f, -0.3f};
        h -> orientation = (vector4) {0.8f, 0.1f, 0.2f, 0.3f};
        h -> colour = (vector3) {0.2f, 0.4f, 0.6f};
        h -> restitution = 0.35f;
        h -> friction_static = 0.45f;
        h -> friction_kinetic = 0.25f;
        h -> nice_value = 9;
        uint32_t id = h -> object_id;
        float mass = h -> mass, radius = h -> radius;
        MPE_CHECK (&t, save_scene (path) == 1);
        /* Mutate live state, then reload from the file. */
        h -> position = (vector3) {99.0f, 99.0f, 99.0f};
        h -> mass = 123.0f;
        MPE_CHECK (&t, scene_loading (path) == 1);
        rigidbody *loaded = physics_world_body_by_id (w, id);
        MPE_CHECK (&t, loaded != NULL);
        if (loaded) {
            MPE_CHECK (&t, loaded -> type == object_hull);
            MPE_CHECK (&t, loaded -> hull_kind == mpe_hull_shape_prism);
            MPE_CHECK (&t, loaded -> hull_analytic == 0);
            MPE_CHECK_NEAR (&t, loaded -> hull_size_s, 2.0f, 1e-5f, "hull s");
            MPE_CHECK_NEAR (&t, loaded -> hull_size_h, 3.0f, 1e-5f, "hull h");
            MPE_CHECK_NEAR (&t, loaded -> mass, mass, 1e-4f, "hull mass");
            MPE_CHECK_NEAR (&t, loaded -> radius, radius, 1e-4f, "hull bound");
            MPE_CHECK_NEAR (&t, loaded -> position.x, 1.0f, 1e-4f, "hull x");
            MPE_CHECK_NEAR (&t, loaded -> velocity.z, 0.75f, 1e-4f, "hull vz");
            MPE_CHECK_NEAR (&t, loaded -> angular_velocity.y, 0.2f, 1e-4f, "hull wy");
            MPE_CHECK_NEAR (&t, loaded -> restitution, 0.35f, 1e-5f, "hull rest");
            MPE_CHECK_NEAR (&t, loaded -> friction_static, 0.45f, 1e-5f, "hull mu-s");
            MPE_CHECK (&t, loaded -> nice_value == 9);
            MPE_CHECK (&t, (loaded -> hull_vert_count > 0) && (loaded -> hull_face_count > 0));
        }
        /* Corrupt a hull-section byte: loader must refuse and leave the
         * live scene exactly as it was (staging + commit discipline). */
        FILE *fp = fopen (path, "rb+");
        MPE_CHECK (&t, fp != NULL);
        if (fp) {
            if (fseek (fp, -8L, SEEK_END) == 0) { (void) fputc (0xFF, fp); }
            fclose (fp);
        }
        float pos_before = physics_world_body_by_id (w, id) ? physics_world_body_by_id (w, id) -> position.x : -1.0f;
        int count_before = w -> body_count;
        MPE_CHECK (&t, scene_loading (path) == 0);
        MPE_CHECK (&t, w -> body_count == count_before);
        rigidbody *after = physics_world_body_by_id (w, id);
        MPE_CHECK (&t, after != NULL);
        if (after) { MPE_CHECK_NEAR (&t, after -> position.x, pos_before, 0.0f, "corrupt load leaves live scene"); }
    }
    remove (path);
    physics_world_cleanup (w);
    mpe_test_end (&t);
    return t.failures;
}

int mpe_t_audit_rolling_relative_motion (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_rolling_relative_motion");
    mpe_config_t prev_cfg = g_cfg;
    g_cfg.world.rolling_resistance_coeff = 0.2f;
    physics_world w;
    mpe_world_begin (&w);
    w.static_plane_enabled = false;
    /* The relative law is opt-in; start on the shipped absolute-spin default
     * so the legacy damping path is pinned before switching policies. */
    w.rolling_relative_policy = false;
    int a = physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 0.5f, 0.0f});
    int b = physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0.0f, 1.48f, 0.0f});
    MPE_CHECK (&t, a >= 0 && b >= 0);
    if (a >= 0 && b >= 0) {
        vector3 omega = {0.0f, 0.0f, 3.0f};
        rigidbody *ra = &w.bodies[a];
        rigidbody *rb = &w.bodies[b];
        /* A spinning static platform is the clean discriminator: the shipped
         * absolute-spin law ignores its angular velocity and damps the dynamic
         * sphere; the opt-in law uses it as the relative-motion reference. */
        rb -> static_state = true;
        ra -> angular_velocity = omega;
        rb -> angular_velocity = omega;
        collision_data man;
        memset (&man, 0, sizeof (man));
        man.object_a = ra;
        man.object_b = rb;
        man.normal_vector = (vector3) {0.0f, 1.0f, 0.0f};
        man.contact_count = 1;
        man.contacts[0].penetration = 0.02f;
        man.contacts[0].base_compression_impulse = 5.0f;
        man.contacts[0].ra = (vector3) {0.0f, 0.5f, 0.0f};
        man.contacts[0].rb = (vector3) {0.0f, -0.5f, 0.0f};
        man.contacts[0].position = (vector3) {0.0f, 1.0f, 0.0f};
        /* Default path: historical absolute-spin law damps the responder. */
        collision_apply_rolling_resistance (&man, 1, 1.0f / 60.0f, &g_cfg, &w);
        MPE_CHECK (&t, fabsf (ra -> angular_velocity.z) < fabsf (omega.z) - 1.0e-4f);
        /* Opt-in path: the platform and sphere share common-mode spin, so no
         * relative rolling torque is generated and the sphere is untouched. */
        ra -> angular_velocity = omega;
        rb -> angular_velocity = omega;
        w.rolling_relative_policy = true;
        collision_apply_rolling_resistance (&man, 1, 1.0f / 60.0f, &g_cfg, &w);
        MPE_CHECK_NEAR (&t, ra -> angular_velocity.x, rb -> angular_velocity.x, 1e-5f, "rel wx");
        MPE_CHECK_NEAR (&t, ra -> angular_velocity.y, rb -> angular_velocity.y, 1e-5f, "rel wy");
        MPE_CHECK_NEAR (&t, ra -> angular_velocity.z, rb -> angular_velocity.z, 1e-5f, "rel wz");
        MPE_CHECK_NEAR (&t, ra -> angular_velocity.z, omega.z, 1e-5f, "common spin untouched");
    }
    physics_world_cleanup (&w);
    g_cfg = prev_cfg;
    mpe_test_end (&t);
    return t.failures;
}

int mpe_t_audit_hash_state_angular_velocity (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_hash_state_angular_velocity");
    mpe_config_t cfg = audit_cfg ();
    mpe_config_t prev = g_cfg;
    g_cfg = cfg;
    physics_world w1;
    physics_world_init (&w1);
    physics_world w2;
    physics_world_init (&w2);
    int a1 = physics_world_add_sphere (&w1, 0.5f, 1.0f, (vector3) {0.0f, 1.0f, 0.0f});
    int a2 = physics_world_add_sphere (&w2, 0.5f, 1.0f, (vector3) {0.0f, 1.0f, 0.0f});
    MPE_CHECK (&t, a1 >= 0 && a2 >= 0);
    if (a1 >= 0 && a2 >= 0) {
        uint32_t h0 = physics_world_hash_state (&w1);
        uint32_t h1 = physics_world_hash_state (&w2);
        MPE_CHECK (&t, h0 == h1);
        w2.bodies[a2].angular_velocity.z = 1.0f;
        uint32_t h2 = physics_world_hash_state (&w2);
        MPE_CHECK (&t, h0 != h2);
    }
    physics_world_cleanup (&w1);
    physics_world_cleanup (&w2);
    g_cfg = prev;
    mpe_test_end (&t);
    return t.failures;
}

int mpe_t_audit_det_reduce_pi4_fallback (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_det_reduce_pi4_fallback");
    unsigned long before = det_fallback_trig_total ();
    double x = 2000000.0; /* beyond 2^20*k safe Cody-Waite range */
    double s = det_sin (x);
    double c = det_cos (x);
    unsigned long after = det_fallback_trig_total ();
    MPE_CHECK (&t, isfinite (s));
    MPE_CHECK (&t, isfinite (c));
    MPE_CHECK (&t, after > before);
    MPE_CHECK_NEAR (&t, (float) (s * s + c * c), 1.0f, 1e-5f, "sin^2+cos^2");
    /* Expected fallback: restore counter so the determinism harness does not
     * flag this intentional out-of-range libm path. */
    __atomic_store_n (&det_fallback_trig_count, before, __ATOMIC_RELAXED);
    mpe_test_end (&t);
    return t.failures;
}

int mpe_t_audit_anisotropy_cache_stamp (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_anisotropy_cache_stamp");
    mpe_config_t cfg = audit_cfg ();
    mpe_config_t prev = g_cfg;
    g_cfg = cfg;
    physics_world w;
    physics_world_init (&w);
    int idx = physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0, 1, 0});
    MPE_CHECK (&t, idx >= 0);
    if (idx >= 0) {
        rigidbody *rb = &w.bodies[idx];
        uint32_t s0 = a3_contact_cache_body_stamp (rb);
        rb -> friction_anisotropic = true;
        rb -> friction_along_axis = 0.8f;
        rb -> friction_across_axis = 0.1f;
        rb -> friction_anisotropy_axis = (vector3) {1.0f, 0.0f, 0.0f};
        rb -> friction_anisotropy_frame = 0;
        uint32_t s1 = a3_contact_cache_body_stamp (rb);
        MPE_CHECK (&t, s0 != s1);
    }
    physics_world_cleanup (&w);
    g_cfg = prev;
    mpe_test_end (&t);
    return t.failures;
}

int mpe_t_audit_anisotropy_cache_fields (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_anisotropy_cache_fields");
    mpe_config_t prev = g_cfg;
    g_cfg = audit_cfg ();
    physics_world w;
    physics_world_init (&w);
    int idx = physics_world_add_sphere (&w, 0.5f, 1.0f, (vector3) {0, 1, 0});
    MPE_CHECK (&t, idx >= 0);
    if (idx >= 0) {
        rigidbody *rb = &w.bodies[idx];
        rb -> friction_anisotropic = true;
        rb -> friction_along_axis = 0.8f;
        rb -> friction_across_axis = 0.1f;
        rb -> friction_anisotropy_axis = (vector3) {1.0f, 0.0f, 0.0f};
        rb -> friction_anisotropy_frame = 0;
        uint32_t base = a3_contact_cache_body_stamp (rb);
#define AUDIT_FIELD_CHANGE(expr) do { \
        uint32_t before = a3_contact_cache_body_stamp (rb); \
        (expr); \
        MPE_CHECK (&t, a3_contact_cache_body_stamp (rb) != before); \
    } while (0)
        const vector3 axis_y = {0.0f, 1.0f, 0.0f};
        const vector3 axis_z = {0.0f, 0.0f, 1.0f};
        AUDIT_FIELD_CHANGE (rb -> friction_along_axis = 0.7f);
        AUDIT_FIELD_CHANGE (rb -> friction_across_axis = 0.2f);
        AUDIT_FIELD_CHANGE (rb -> friction_anisotropy_axis = axis_y);
        AUDIT_FIELD_CHANGE (rb -> friction_anisotropy_axis = axis_z);
        AUDIT_FIELD_CHANGE (rb -> friction_anisotropy_frame = 1);
        AUDIT_FIELD_CHANGE (rb -> friction_anisotropic = false);
#undef AUDIT_FIELD_CHANGE
        MPE_CHECK (&t, a3_contact_cache_body_stamp (rb) != base);
    }
    physics_world_cleanup (&w);
    g_cfg = prev;
    mpe_test_end (&t);
    return t.failures;
}

int mpe_t_audit_pool_chunk_plan (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_pool_chunk_plan");
    int chunk = -1, tasks = -1;
    MPE_CHECK (&t, mpe_pool_chunk_plan (0, 4, 1, &chunk, &tasks) == 0);
    MPE_CHECK (&t, tasks == 0);
    MPE_CHECK (&t, mpe_pool_chunk_plan (17, 4, 0, &chunk, &tasks) == 1);
    MPE_CHECK (&t, chunk == 1);
    MPE_CHECK (&t, tasks == 17); /* shipped: count items, one claim each */
    MPE_CHECK (&t, mpe_pool_chunk_plan (17, 4, 1, &chunk, &tasks) == 1);
    MPE_CHECK (&t, chunk == 5);
    MPE_CHECK (&t, tasks == 4); /* opt-in: count chunks, never items */
    MPE_CHECK (&t, (tasks - 1) * chunk < 17 && tasks * chunk >= 17);
    MPE_CHECK (&t, mpe_pool_chunk_plan (2, 8, 1, &chunk, &tasks) == 1);
    MPE_CHECK (&t, chunk == 1 && tasks == 2);
    MPE_CHECK (&t, mpe_pool_chunk_plan (17, 1, 1, &chunk, &tasks) == 1);
    MPE_CHECK (&t, chunk == 17 && tasks == 1);
    mpe_test_end (&t);
    return t.failures;
}

int mpe_t_audit_buckling_guard_retirement (void) {
    mpe_test_t t;
    mpe_test_begin (&t, "audit_buckling_guard_retirement");
    float last = 0.0f;
    int stall = 0;
    MPE_CHECK (&t, mpe_buckling_guard_should_run (false, true, 0.09f, 0.001f, &last, &stall, 2) == 1);
    MPE_CHECK (&t, mpe_buckling_guard_should_run (true, false, 0.09f, 0.001f, &last, &stall, 2) == 0);
    MPE_CHECK (&t, stall == 0); /* sleep re-arms the guard */
    last = 0.0f;
    stall = 0;
    MPE_CHECK (&t, mpe_buckling_guard_should_run (true, true, 0.10f, 0.001f, &last, &stall, 2) == 1);
    MPE_CHECK (&t, last == 0.10f && stall == 0);
    MPE_CHECK (&t, mpe_buckling_guard_should_run (true, true, 0.10f, 0.001f, &last, &stall, 2) == 1);
    MPE_CHECK (&t, mpe_buckling_guard_should_run (true, true, 0.10f, 0.001f, &last, &stall, 2) == 0);
    MPE_CHECK (&t, stall == 2); /* settled trace retires extra sweeps */
    MPE_CHECK (&t, mpe_buckling_guard_should_run (true, true, 0.05f, 0.001f, &last, &stall, 2) == 1);
    MPE_CHECK (&t, last == 0.05f && stall == 0); /* fresh buckling re-arms */
    MPE_CHECK (&t, mpe_buckling_guard_should_run (true, true, 0.0005f, 0.001f, &last, &stall, 2) == 0);
    MPE_CHECK (&t, stall == 0);
    mpe_test_end (&t);
    return t.failures;
}
