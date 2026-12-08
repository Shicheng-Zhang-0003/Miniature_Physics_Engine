/* GTK4-PREP: zero GUI headers in scene — minimal direct includes.
 * This TU still touches UI selection state (selected_object) for legacy
 * shim compatibility; include only the tiny selector/state headers. */
#include "scene_init.h"
#include "../core/physics_world.h"
#include "../core/rigidbody.h"
#include "../config/mpe_config.h"
#include "../config/mpe_constants.h"
#include "../physics/spring_joint_types.h"
#include "../physics/collision_mechanics.h"
#include "../physics/broadphase.h"
#include "../physics/constraint.h"
#include "../ui_input/input_state.h"
#include "../ui_input/object_selector.h"
#include <stdlib.h>
#include <stdio.h>
#include <time.h> /* MPE_TASK_39 srand() */
#include <stdbool.h>
#include <math.h>
#include <string.h>
extern input_status main_inputs;
/* Body storage and the ID allocator live in the primary world (retired:
 * file-scope (physics_world_get_primary()->bodies)/(physics_world_get_primary()->body_count)/(physics_world_get_primary()->body_capacity)/next_object_id).
 * These helpers are primary-world shims (signatures unchanged) so GUI
 * callers keep working during and after the migration. */
static void scene_ensure_primary (void) {
    physics_world *world = physics_world_get_primary ();
    if (!world -> bodies) { physics_world_init (world); }
}
void scene_allocate_pool (void) {scene_ensure_primary ();}
uint32_t scene_allocate_object_id (void) {
    physics_world *world = physics_world_get_primary ();
    scene_ensure_primary ();
    /* DESPOT-2026-10-13: 0 AND 0xFFFFFFFF are both sentinels (floor-body id,
     * cache/test marker, scene_note_loaded_id early-return). The old code
     * skipped only 0, so the allocator could hand out 0xFFFFFFFF and alias
     * the floor/cache through the legacy load path. Mirror add_* skip both. */
    if ((world -> next_object_id == 0) || (world -> next_object_id == 0xFFFFFFFFu)) { world -> next_object_id = 1; }
    uint32_t out = world -> next_object_id++;
    if ((world -> next_object_id == 0) || (world -> next_object_id == 0xFFFFFFFFu)) { world -> next_object_id = 1; }
    return out;
}
void scene_note_loaded_id (uint32_t object_id) {
    /* 0 is never a valid body id; UINT32_MAX cannot advance further. */
    if ((object_id == 0) || (object_id == 0xFFFFFFFFu)) { return; }
    physics_world *world = physics_world_get_primary ();
    if (object_id >= world -> next_object_id) { world -> next_object_id = object_id + 1; }
}
void scene_assign_new_identity (int object_index) {
    if ((object_index < 0) || (object_index >= (physics_world_get_primary () -> body_count))) { return; }
    (physics_world_get_primary () -> bodies) [object_index].object_id = scene_allocate_object_id ();
    (physics_world_get_primary () -> bodies) [object_index].object_generation = 1;
}
int scene_ensure_pool_capacity (int required_capacity) {
    /* Growable pools: grow on demand to the compile-time ceiling. */
    if (required_capacity <= 0) { return 1; }
    scene_ensure_primary ();
    physics_world *world = physics_world_get_primary ();
    if (!world -> bodies) {
        fprintf (stderr, "Error POOL23: Physics heap unavailable.\n");
        return 0;
    }
    while (world -> body_capacity < required_capacity) {
        if (world -> body_capacity >= mpe_max_bodies || physics_world_grow_bodies (world) != 0) {
            fprintf (stderr, "Error POOL23: Physics heap unavailable.\n");
            return 0;
        }
    } return 1;
} /* Spawn-overlap probe: routed through the shape registry so custom
 * shapes separate correctly too (replaces the 3x3 inline chain). */
static bool a3_spawn_collision_dispatch (rigidbody *rigid_body_a, rigidbody *rigid_body_b,
                                         collision_data *collision_output) {
    return mpe_shape_dispatch (physics_world_get_primary (), rigid_body_a, rigid_body_b, collision_output);
}
static void scene_resolve_spawn_overlap (int new_object_index) {
    if ((new_object_index < 0) || (new_object_index >= (physics_world_get_primary () -> body_count))) { return; }
    rigidbody *new_body = &(physics_world_get_primary () -> bodies) [new_object_index];
    if (new_body -> static_state) { return; }
    const int max_attempts = g_cfg.spawner.overlap_max_attempts; /* MPE_TASK_32 */
    const float overlap_threshold = g_cfg.spawner.overlap_thresh; /* MPE_TASK_32 */
    for (int attempt = 0; attempt < max_attempts; attempt++) {
        bool overlap_found = false;
        for (int other_index = 0; other_index < (physics_world_get_primary () -> body_count); other_index++) {
            if (other_index == new_object_index) { continue; }
            rigidbody *other_body = &(physics_world_get_primary () -> bodies) [other_index];
            collision_data overlap_collision = {0};
            if (!a3_spawn_collision_dispatch (new_body, other_body, &overlap_collision)) { continue; }
            float max_depth = 0.0f;
            for (int contact_index = 0; contact_index < overlap_collision.contact_count; contact_index++) {
                float depth = overlap_collision.contacts [contact_index].penetration;
                if (depth > max_depth) { max_depth = depth; }
            }
            if (max_depth <= overlap_threshold) { continue; }
            overlap_found = true;
            float normal_length_squared = vector3_length_squared (overlap_collision.normal_vector);
            vector3 separation_normal;
            if ((!isfinite (normal_length_squared)) || (normal_length_squared < 0.000001f)) {
                separation_normal = (vector3) {0.0f, 1.0f, 0.0f};
            } else {
                separation_normal =
                    vector3_scaling (overlap_collision.normal_vector, 1.0f / sqrtf (normal_length_squared));
            } float move_distance = (max_depth - overlap_threshold) + 0.005f;
            if (move_distance > 1.0f) { move_distance = 1.0f; }
            if (overlap_collision.object_a == new_body) {
                new_body -> position =
                    vector3_subtraction (new_body -> position, vector3_scaling (separation_normal, move_distance));
            } else {
                new_body -> position =
                    vector3_addition (new_body -> position, vector3_scaling (separation_normal, move_distance));
            } rigidbody_wake (new_body);
        }
        if (!overlap_found) { break; }
    }
} /* MPE_TASK_20B_SPAWN_SEPARATION_END */
int scene_add_object (float radius, float mass, vector3 initial_position) {
    scene_allocate_pool ();
    physics_world *world = physics_world_get_primary ();
    if (world -> body_count >= mpe_max_bodies) {
        fprintf (stderr, "Error POOL01: Maximum object capacity reached.\n");
        return -1;
    }
    if (world -> body_count >= world -> body_capacity) {
        if (physics_world_grow_bodies (world) != 0) {
            fprintf (stderr, "Error POOL01: Body pool growth failed.\n");
            return -1;
        }
    }
    rigidbody_initialisation_sphere (
        &(physics_world_get_primary () -> bodies) [(physics_world_get_primary () -> body_count)], radius, mass,
        initial_position);
    int current_object_index = (physics_world_get_primary () -> body_count);
    (physics_world_get_primary () -> body_count) += 1;
    scene_assign_new_identity (current_object_index);
    rigidbody_sanitize (
        &(physics_world_get_primary () -> bodies) [current_object_index]); /* A3_PATCH_47_NAN_SANITIZATION */
    scene_resolve_spawn_overlap (current_object_index); /* MPE_TASK_20B_SPAWN_RESOLVE_CALL */
    return current_object_index;
}
int scene_add_cube (vector3 position, vector3 half_extensions, float mass) {
    scene_allocate_pool ();
    physics_world *cworld = physics_world_get_primary ();
    if (cworld -> body_count >= mpe_max_bodies) {
        fprintf (stderr, "Error POOL01: Maximum object capacity reached.\n");
        return -1;
    }
    if (cworld -> body_count >= cworld -> body_capacity) {
        if (physics_world_grow_bodies (cworld) != 0) {
            fprintf (stderr, "Error POOL01: Body pool growth failed.\n");
            return -1;
        }
    }
    rigidbody_initialisation_cube (&(physics_world_get_primary () -> bodies) [(physics_world_get_primary () -> body_count)],
                                   position, half_extensions, mass);
    int current_object_index = (physics_world_get_primary () -> body_count);
    (physics_world_get_primary () -> body_count) += 1;
    scene_assign_new_identity (current_object_index);
    rigidbody_sanitize (
        &(physics_world_get_primary () -> bodies) [current_object_index]); /* A3_PATCH_47_NAN_SANITIZATION */
    scene_resolve_spawn_overlap (current_object_index); /* MPE_TASK_20B_SPAWN_RESOLVE_CALL */
    return current_object_index;
}
int scene_add_cylinder (float radius, float half_length, float mass, vector3 initial_position) {
    scene_allocate_pool ();
    physics_world *yworld = physics_world_get_primary ();
    if (yworld -> body_count >= mpe_max_bodies) {
        fprintf (stderr, "Error POOL01: Maximum object capacity reached.\n");
        return -1;
    }
    if (yworld -> body_count >= yworld -> body_capacity) {
        if (physics_world_grow_bodies (yworld) != 0) {
            fprintf (stderr, "Error POOL01: Body pool growth failed.\n");
            return -1;
        }
    }
    rigidbody_initialisation_cylinder (
        &(physics_world_get_primary () -> bodies) [(physics_world_get_primary () -> body_count)], radius, half_length, mass,
        initial_position);
    int current_object_index = (physics_world_get_primary () -> body_count);
    (physics_world_get_primary () -> body_count) += 1;
    scene_assign_new_identity (current_object_index);
    rigidbody_sanitize (&(physics_world_get_primary () -> bodies) [current_object_index]);
    scene_resolve_spawn_overlap (current_object_index);
    return current_object_index;
}
void scene_init_default (void) {
    /* DESPOT-2026-09-29: the actual site of the bug.
     *
     * root_gtk.c called this from when_realised() while mpe_config_init() ran
     * 24 lines later in app_activate(). Because g_cfg is a plain global it was
     * still all zero, and every body spawned below took
     * restitution = g_cfg.body_defaults.cube_restitution (0.0) and
     * friction_static = g_cfg.body_defaults.cube_fric_s (0.0) -- permanently,
     * since physics_world_init() does not retro-fit materials.
     *
     * The signature that identified it: physics correct INSIDE the F10
     * validation region, wrong everywhere outside. Runtime-spawned content is
     * born after the config exists; default-scene content was born before it.
     *
     * The guard belongs here as well as in rigidbody.c: this is the function
     * that was called out of order, and being explicit at the scene boundary
     * means the next person who reorders startup cannot silently reintroduce
     * it. The rigidbody guards are the belt to this braces. */
    mpe_config_ensure_ready ();
    scene_clear ();
    /* DESPOT-2026-10-01: default sandbox also needs the Coulomb slab.
     * Without it, every spawned/dropped object rests on the plastic boundary
     * clamp (no friction, no rolling resistance, no bounce) while tests rest
     * on friction — the same mismatch that broke F5/F8. */
    scene_ensure_friction_floor ();
    int object_grey_index = scene_add_object (SCENE_DEFAULT_FILLER_RADIUS, 0.0f, scene_default_filler_position ());
    /* DESPOT-2026-10-20 (GUARD): scene_add_object returns -1 when the pool
     * is exhausted/init fails — the unchecked index indexed bodies[-1]
     * (out-of-bounds write into whatever sits before the array). With
     * mpe_max_bodies at system scale (-b flag) hitting the cap is
     * reachable. Leave the scene without its sandbox filler + say so. */
    if (object_grey_index >= 0) {
        (physics_world_get_primary () -> bodies) [object_grey_index].colour = (vector3) {0.8f, 0.8f, 0.8f};
    } else {
        fprintf (stderr, "[scene] init: sandbox filler object rejected (pool cap); scene starts empty\n");
    }
}
void scene_remove_object_by_index (int object_index) {
    if ((object_index < 0) || (object_index >= (physics_world_get_primary () -> body_count))) { return; }
    uint32_t previous_selected_id = selected_object_id; /* A3_PATCH_08_SELECTION_ID */
    physics_world *world = physics_world_get_primary ();
    /* FIX-AUDIT-DESPOT: capture the doomed id BEFORE the memmove below.
     * Generic constraints key on body ids, not indices: without this pass
     * a removed body left live hinges referencing a recycled id. */
    uint32_t removed_id = world -> bodies [object_index].object_id;
    remove_joints_from_object (world, object_index);
    if (removed_id != 0) {
        for (int ci = constraint_pool_capacity () - 1; ci >= 0; ci--) {
            const constraint *c = constraint_pool_at (world, ci);
            if (c && c -> is_active && (c -> body_id_a == removed_id || c -> body_id_b == removed_id)) { constraint_remove (world, ci); }
        }
    } contact_cache_clear (world);
    for (int i = object_index; i < (physics_world_get_primary () -> body_count) - 1; i++) {
        (physics_world_get_primary () -> bodies) [i] = (physics_world_get_primary () -> bodies) [i + 1];
        (physics_world_get_primary () -> bodies) [i].body_index = i;
    } (physics_world_get_primary () -> body_count) -= 1;
    physics_world_bump_revision (physics_world_get_primary ());
    if (previous_selected_id == 0) { clear_selection (); } else {
        int refreshed_selection_index = scene_find_object_index_by_id (previous_selected_id);
        if (refreshed_selection_index < 0) {
            clear_selection ();
            main_inputs.object_menu_level = 0;
        } else {
            selected_object = refreshed_selection_index;
            selected_object_id = previous_selected_id;
        }
    }
    if (main_inputs.marked_joint_object_index == object_index) { main_inputs.marked_joint_object_index = -1; } else if (main_inputs.marked_joint_object_index > object_index) { main_inputs.marked_joint_object_index -= 1; }
    if ((selected_object < 0) || (selected_object >= (physics_world_get_primary () -> body_count))) { main_inputs.object_menu_level = 0; }
}
int scene_find_object_index_by_id (uint32_t object_id) {
    if (object_id == 0) { return -1; }
    for (int i = 0; i < (physics_world_get_primary () -> body_count); i++) {
        if ((physics_world_get_primary () -> bodies) [i].object_id == object_id) { return i; }
    } return -1;
}
bool scene_object_id_exists (uint32_t object_id) {return scene_find_object_index_by_id (object_id) >= 0;}
rigidbody *scene_resolve_object_by_id (uint32_t object_id) {
    int object_index = scene_find_object_index_by_id (object_id);
    if (object_index < 0) { return NULL; }
    return &(physics_world_get_primary () -> bodies) [object_index];
}
uint32_t scene_get_object_id_at_index (int object_index) {
    if ((object_index < 0) || (object_index >= (physics_world_get_primary () -> body_count))) { return 0; }
    return (physics_world_get_primary () -> bodies) [object_index].object_id;
}
void scene_ensure_friction_floor (void) {
    physics_world *world = physics_world_get_primary ();
    /* DESPOT-2026-10-01 (2nd order): the 60x60 slab fixed friction only
     * INSIDE its area — outside it the boundary clamp still ruled, so F10
     * proved "normal inside the orange box, broken outside". The solver's
     * infinite plane (static_plane_enabled, documented "default for GUI" in
     * physics_world.c but never actually enabled) is the uniform fix:
     * slab-vs-plane settle is equivalent headlessly (run-max 0.0013 vs
     * 0.0000, both all-asleep, KE=0 over 3600 ticks), and the plane's neutral
     * restitution (min() = body e) un-breaks live bounce: e=0 stacks stay
     * dead, e=0.5 spheres bounce. Friction matched to the validated slab
     * (0.8/0.7); GUI scope only — headless tests manage their own flags. */
    world -> static_plane_enabled = true;
    g_cfg.world.floor_friction_s = 0.8f;
    g_cfg.world.floor_friction_k = 0.7f;
    world -> static_plane_body.friction_static = 0.8f;
    world -> static_plane_body.friction_kinetic = 0.7f;
}
void scene_spawn_stability_stack (void) {
    /* DESPOT-2026-10-01: F5/F6/F8 never created a floor. The stack rested on
     * the perfectly-plastic boundary clamp (zero friction, velocity kill, no
     * restitution, no rolling resistance) while the headless suite and F10
     * rest on Coulomb friction — hence "phasing/squirting", "dead then
     * violent bounce" (boundary vs solver fighting over penetration), and
     * "no rolling resistance". The infinite solver plane (see
     * scene_ensure_friction_floor) covers the whole world uniformly, so
     * there is no in/out-of-slab cliff. */
    scene_ensure_friction_floor ();
    for (int i = 0; i < 10; i++) {
        /* DESPOT-2026-10-01: 0.99 spacing baked 1cm overlap into every
         * interface; split+depenetration ejected it as a launch transient.
         * 1.002 leaves a 2mm air gap — tight stack, no initial penetration. */
        float stack_y = 0.5f + (float) i * 1.002f;
        int spawned_object_index = scene_add_cube ((vector3) {20.0f, stack_y, 0.0f}, (vector3) {0.5f, 0.5f, 0.5f}, 1.0f);
        if (spawned_object_index >= 0) {
            (physics_world_get_primary () -> bodies) [spawned_object_index].colour = (vector3) {0.8f, 0.8f, 0.2f};
            (physics_world_get_primary () -> bodies) [spawned_object_index].velocity = vector3_zero ();
            (physics_world_get_primary () -> bodies) [spawned_object_index].angular_velocity = vector3_zero ();
            (physics_world_get_primary () -> bodies) [spawned_object_index].restitution = 0.0f;
            (physics_world_get_primary () -> bodies) [spawned_object_index].friction_static = 0.8f;
            (physics_world_get_primary () -> bodies) [spawned_object_index].friction_kinetic = 0.7f;
        }
    }
}
void scene_spawn_sleep_wake_test (void) {
    scene_ensure_friction_floor ();
    int target_object_index = scene_add_cube ((vector3) {20.0f, 0.5f, 10.0f}, (vector3) {0.5f, 0.5f, 0.5f}, 2.0f);
    if (target_object_index >= 0) {
        (physics_world_get_primary () -> bodies) [target_object_index].colour = (vector3) {0.2f, 0.8f, 0.8f};
        (physics_world_get_primary () -> bodies) [target_object_index].velocity = vector3_zero ();
        (physics_world_get_primary () -> bodies) [target_object_index].angular_velocity = vector3_zero ();
        (physics_world_get_primary () -> bodies) [target_object_index].is_sleeping = true;
        (physics_world_get_primary () -> bodies) [target_object_index].sleep_timer = 1.0f;
        (physics_world_get_primary () -> bodies) [target_object_index].restitution = 0.0f;
        (physics_world_get_primary () -> bodies) [target_object_index].friction_static = 0.8f;
        (physics_world_get_primary () -> bodies) [target_object_index].friction_kinetic = 0.7f;
    }
    int projectile_object_index = scene_add_object (0.35f, 3.0f, (vector3) {20.0f, 0.5f, 16.0f});
    if (projectile_object_index >= 0) {
        (physics_world_get_primary () -> bodies) [projectile_object_index].colour = (vector3) {1.0f, 0.2f, 0.2f};
        (physics_world_get_primary () -> bodies) [projectile_object_index].velocity = (vector3) {0.0f, 0.0f, -18.0f};
        (physics_world_get_primary () -> bodies) [projectile_object_index].angular_velocity = vector3_zero ();
        (physics_world_get_primary () -> bodies) [projectile_object_index].restitution = 0.0f;
    }
}
void scene_editor_torture_test (void) {
    printf ("[A3] Editor torture test: spawning jointed objects at x=-20\n");
    int object_a_index = scene_add_object (0.35f, 1.0f, (vector3) {-20.0f, 2.0f, 0.0f});
    int object_b_index = scene_add_cube ((vector3) {-17.0f, 2.0f, 0.0f}, (vector3) {0.4f, 0.4f, 0.4f}, 1.5f);
    int object_c_index = scene_add_object (0.35f, 1.0f, (vector3) {-14.0f, 2.0f, 0.0f});
    if ((object_a_index < 0) || (object_b_index < 0) || (object_c_index < 0)) {
        printf ("[A3] Editor torture test failed: could not spawn test objects.\n");
        return;
    } (physics_world_get_primary () -> bodies) [object_a_index].restitution = 0.0f;
    (physics_world_get_primary () -> bodies) [object_b_index].restitution = 0.0f;
    (physics_world_get_primary () -> bodies) [object_c_index].restitution = 0.0f;
    selected_object = object_b_index;
    main_inputs.object_menu_level = 1;
    main_inputs.marked_joint_object_index = object_a_index;
    float first_joint_length =
        vector3_length (vector3_subtraction ((physics_world_get_primary () -> bodies) [object_b_index].position,
                                             (physics_world_get_primary () -> bodies) [object_a_index].position));
    add_joint (physics_world_get_primary (), object_a_index, object_b_index, first_joint_length,
               g_cfg.joints.default_spring_k, g_cfg.joints.default_damping); /* MPE_TASK_31 */
    scene_remove_object_by_index (object_b_index);
    int shifted_object_c_index = object_c_index;
    if (shifted_object_c_index > object_b_index) { shifted_object_c_index--; }
    selected_object = object_a_index;
    main_inputs.object_menu_level = 1;
    main_inputs.marked_joint_object_index = shifted_object_c_index;
    if ((shifted_object_c_index >= 0) && (shifted_object_c_index < (physics_world_get_primary () -> body_count))) {
        float second_joint_length = vector3_length (
            vector3_subtraction ((physics_world_get_primary () -> bodies) [shifted_object_c_index].position,
                                 (physics_world_get_primary () -> bodies) [object_a_index].position));
        add_joint (physics_world_get_primary (), object_a_index, shifted_object_c_index, second_joint_length,
                   g_cfg.joints.default_spring_k, g_cfg.joints.default_damping); /* MPE_TASK_31 */
        scene_remove_object_by_index (shifted_object_c_index);
    }
    if ((object_a_index >= 0) && (object_a_index < (physics_world_get_primary () -> body_count))) {
        (physics_world_get_primary () -> bodies) [object_a_index].colour = (vector3) {0.2f, 1.0f, 0.2f};
    } clear_selection ();
    main_inputs.object_menu_level = 0;
    main_inputs.marked_joint_object_index = -1;
    main_inputs.is_menu_open = false;
    main_inputs.spawner_menu_level = 0;
    main_inputs.velocity_menu_level = 0;
    printf (
        "[A3] Editor torture test complete: deleted jointed selected/marked objects; green survivor left at x=-20.\n");
}
void scene_spawn_stress_test (void) {
    scene_ensure_friction_floor ();
    broadphase_reset_overflow_counts (physics_world_get_primary ());
    int objects_to_spawn = 300;
    if ((physics_world_get_primary () -> body_count) + objects_to_spawn > mpe_max_bodies) { objects_to_spawn = mpe_max_bodies - (physics_world_get_primary () -> body_count); }
    if (objects_to_spawn <= 0) { return; }
    /* RESPONSIVENESS: stack each F8 batch ABOVE existing content. Pressing
     * F8 twice used to spawn the second 10x10x3 grid at the identical
     * y=5..10 coordinates while the first batch was still falling through
     * them: 300 bodies buried inside 300 bodies, each triggering up to 24
     * O(n) SAT separation attempts on the GTK thread (millions of SAT
     * tests synchronously) plus deep-penetration solver state every tick
     * afterwards — the "not responding" hang. Dropping the new batch above
     * the pile stresses the same 600-body solver path with clean air
     * between batches (overlap attempts exit on pass 1). Physics truth of
     * the stress (fall, pile, settle, sleep) is unchanged. */
    float batch_base_y = 5.0f;
    {
        float top_y = -1e30f;
        for (int b = 0; b < (physics_world_get_primary () -> body_count); b++) {
            float y = (physics_world_get_primary () -> bodies) [b].position.y +
                      broadphase_bounding_radius (&(physics_world_get_primary () -> bodies) [b]);
            if (y > top_y) { top_y = y; }
        }
        if (top_y > batch_base_y - 3.0f) { batch_base_y = top_y + 3.0f; }
    } int grid_width = 10;
    int grid_depth = 10;
    for (int i = 0; i < objects_to_spawn; i++) {
        int grid_x = i % grid_width;
        int grid_z = (i / grid_width) % grid_depth;
        int layer = i / (grid_width * grid_depth);
        float x = -9.0f + (float) grid_x * 2.0f;
        float z = -9.0f + (float) grid_z * 2.0f;
        float y = batch_base_y + (float) layer * 2.5f;
        float jitter = (float) (i % 7) * 0.05f - 0.15f;
        int spawned_object_index = -1;
        if ((i % 2) == 0) {
            spawned_object_index = scene_add_object (0.35f, 1.0f, (vector3) {x, y, z});
        } else {
            spawned_object_index = scene_add_cube ((vector3) {x, y, z}, (vector3) {0.4f, 0.4f, 0.4f}, 1.5f);
        }
        if (spawned_object_index >= 0) {
            (physics_world_get_primary () -> bodies) [spawned_object_index].velocity = (vector3) {jitter, -1.0f, -jitter};
            (physics_world_get_primary () -> bodies) [spawned_object_index].angular_velocity = vector3_zero ();
            (physics_world_get_primary () -> bodies) [spawned_object_index].colour =
                (vector3) {0.3f + 0.7f * ((float) ((spawned_object_index + 0) % 3) / 2.0f),
                          0.3f + 0.7f * ((float) ((spawned_object_index + 1) % 3) / 2.0f),
                          0.3f + 0.7f * ((float) ((spawned_object_index + 2) % 3) / 2.0f)};
        }
    }
} /* MPE_TASK_13_LONG_RUN_SCENE_BEGIN */
void scene_spawn_long_run_validation (void) {
    /* MPE_TASK_13_LONG_RUN_VALIDATION_SCENE */
    scene_clear ();
    clear_selection ();
    main_inputs.object_menu_level = 0;
    main_inputs.marked_joint_object_index = -1;
    main_inputs.is_menu_open = false;
    main_inputs.spawner_menu_level = 0;
    main_inputs.velocity_menu_level = 0;
    /* TRUTH (2026-09-23 TUI validation): the scene shipped WITHOUT any
     * frictional floor — bodies rested on the frictionless emergency
     * boundary clamp, so the opening transient's outward slide never damped
     * (no stick, no sleep) and the pile dispersed to ±230 m by 60 s while
     * the loose gates (fin<5, runmax<15) still passed. Coulomb floor
     * (DESPOT-2026-10-01: infinite solver plane via
     * scene_ensure_friction_floor, replacing the original 60x60 slab — slab
     * vs plane settle proven equivalent headlessly, and the finite slab left
     * a "normal inside the orange box, broken outside" cliff) restores the
     * documented dead-calm settle: 27/27 asleep, KE=0, run-max 0.0 at 60 s. */
    scene_ensure_friction_floor ();
    /* Stability stack: 10 cubes at x=20 (2mm air gap, no built-in overlap). */
    for (int i = 0; i < 10; i++) {
        float stack_y = 0.5f + (float) i * 1.002f;
        int spawned_object_index = scene_add_cube ((vector3) {20.0f, stack_y, 0.0f}, (vector3) {0.5f, 0.5f, 0.5f}, 1.0f);
        if (spawned_object_index >= 0) {
            (physics_world_get_primary () -> bodies) [spawned_object_index].colour = (vector3) {0.8f, 0.8f, 0.2f};
            (physics_world_get_primary () -> bodies) [spawned_object_index].velocity = vector3_zero ();
            (physics_world_get_primary () -> bodies) [spawned_object_index].angular_velocity = vector3_zero ();
            (physics_world_get_primary () -> bodies) [spawned_object_index].restitution = 0.0f;
            (physics_world_get_primary () -> bodies) [spawned_object_index].friction_static = 0.8f;
            (physics_world_get_primary () -> bodies) [spawned_object_index].friction_kinetic = 0.7f;
        }
    }
    /* Pile base: 3x3 cubes at x=-20. */
    for (int gx = 0; gx < 3; gx++) {
        for (int gz = 0; gz < 3; gz++) {
            float x = -20.0f + ((float) gx - 1.0f) * 1.1f;
            float z = ((float) gz - 1.0f) * 1.1f;
            int spawned_object_index = scene_add_cube ((vector3) {x, 0.5f, z}, (vector3) {0.5f, 0.5f, 0.5f}, 1.0f);
            if (spawned_object_index >= 0) {
                (physics_world_get_primary () -> bodies) [spawned_object_index].colour = (vector3) {0.9f, 0.5f, 0.2f};
                (physics_world_get_primary () -> bodies) [spawned_object_index].velocity = vector3_zero ();
                (physics_world_get_primary () -> bodies) [spawned_object_index].angular_velocity = vector3_zero ();
                (physics_world_get_primary () -> bodies) [spawned_object_index].restitution = 0.0f;
                (physics_world_get_primary () -> bodies) [spawned_object_index].friction_static = 0.8f;
                (physics_world_get_primary () -> bodies) [spawned_object_index].friction_kinetic = 0.7f;
            }
        }
    }
    /* Pile middle: 2x2 cubes. */
    for (int gx = 0; gx < 2; gx++) {
        for (int gz = 0; gz < 2; gz++) {
            float x = -20.0f + ((float) gx - 0.5f) * 1.1f;
            float z = ((float) gz - 0.5f) * 1.1f;
            int spawned_object_index = scene_add_cube ((vector3) {x, 1.49f, z}, (vector3) {0.5f, 0.5f, 0.5f}, 1.0f);
            if (spawned_object_index >= 0) {
                (physics_world_get_primary () -> bodies) [spawned_object_index].colour = (vector3) {0.2f, 0.7f, 0.9f};
                (physics_world_get_primary () -> bodies) [spawned_object_index].velocity = vector3_zero ();
                (physics_world_get_primary () -> bodies) [spawned_object_index].angular_velocity = vector3_zero ();
                (physics_world_get_primary () -> bodies) [spawned_object_index].restitution = 0.0f;
                (physics_world_get_primary () -> bodies) [spawned_object_index].friction_static = 0.8f;
                (physics_world_get_primary () -> bodies) [spawned_object_index].friction_kinetic = 0.7f;
            }
        }
    }
    /* Pile top: one cube. */
    int top_cube_index = scene_add_cube ((vector3) {-20.0f, 2.48f, 0.0f}, (vector3) {0.5f, 0.5f, 0.5f}, 1.0f);
    if (top_cube_index >= 0) {
        (physics_world_get_primary () -> bodies) [top_cube_index].colour = (vector3) {0.9f, 0.9f, 0.9f};
        (physics_world_get_primary () -> bodies) [top_cube_index].velocity = vector3_zero ();
        (physics_world_get_primary () -> bodies) [top_cube_index].angular_velocity = vector3_zero ();
        (physics_world_get_primary () -> bodies) [top_cube_index].restitution = 0.0f;
        (physics_world_get_primary () -> bodies) [top_cube_index].friction_static = 0.8f;
        (physics_world_get_primary () -> bodies) [top_cube_index].friction_kinetic = 0.7f;
    }
    /* A few resting spheres. */
    for (int i = 0; i < 3; i++) {
        int spawned_object_index = scene_add_object (0.35f, 1.0f, (vector3) {-30.0f + (float) i * 3.0f, 0.35f, 8.0f});
        if (spawned_object_index >= 0) {
            (physics_world_get_primary () -> bodies) [spawned_object_index].colour = (vector3) {0.3f, 0.9f, 0.3f};
            (physics_world_get_primary () -> bodies) [spawned_object_index].velocity = vector3_zero ();
            (physics_world_get_primary () -> bodies) [spawned_object_index].angular_velocity = vector3_zero ();
            (physics_world_get_primary () -> bodies) [spawned_object_index].restitution = 0.0f;
            (physics_world_get_primary () -> bodies) [spawned_object_index].friction_static = 0.8f;
            (physics_world_get_primary () -> bodies) [spawned_object_index].friction_kinetic = 0.7f;
        }
    }
} /* MPE_TASK_13_LONG_RUN_SCENE_END */
/* MPE_TASK_39_CONFIG_TORTURE_SCENE_BEGIN */
void scene_spawn_config_torture_test (void) {
    /* Deterministic xorshift32 (fixed seed + run counter) instead of
     * srand(time): torture runs must be reproducible for bisection. The
     * sequence still covers the full [min,max] range per param. */
    static uint32_t torture_run = 0;
    uint32_t rng = 0xC0FFEEu + (++torture_run * 0x9E3779B9u);
#define TORTURE_NEXT() (rng ^= rng << 13, rng ^= rng >> 17, rng ^= rng << 5, rng)
    for (size_t cfg_i = 0; cfg_i < g_registry_count; cfg_i++) {
        const mpe_param *p = &g_registry [cfg_i];
        /* Opt-in keys MUST NOT consume an RNG draw: pinned F11 sequence. */
        if (strcmp (p -> key, "timestep.integration_substeps") == 0) { continue; }
        if (strcmp (p -> key, "joints.revolute_cfm") == 0) { continue; }
        if (strcmp (p -> key, "joints.revolute_warm_start") == 0) { continue; }
        if (strcmp (p -> key, "solver.exact_cylinder_sdf") == 0) { continue; }
        if (strcmp (p -> key, "solver.ccd_rotation_guard") == 0) { continue; }
        if (p -> type == p_float) {
            float range = (float) (p -> max - p -> min);
            float random_value = (float) p -> min + ((float) (TORTURE_NEXT () >> 8) / 16777216.0f) * range;
            *(float *) p -> storage = random_value;
        } else if (p -> type == p_int) {
            int range = (int) (p -> max - p -> min);
            /* TRUTH: %(range+1), not %range. %1==0 always, so binary params
             * (range 1, e.g. sleep.enable) were NEVER randomized here — every
             * F11 run silently forced them to min. The headless suite fixed
             * this same copy in mpe_suite_c.c; the GUI randomizer was the
             * remaining stale copy. */
            int random_value = (int) p -> min + (int) (TORTURE_NEXT () % (uint32_t) ((range >= 0) ? range + 1 : 1));
            *(int *) p -> storage = random_value;
        } else if (p -> type == p_bool) { *(bool *) p -> storage = (TORTURE_NEXT () & 1u) != 0; }
    }
    /* TRUTH guardrails (proven by headless bisection, see note below).
     * Torture randomizes everything, but some knobs are RESOLUTION/LOAD or
     * documented experimental modes, not physics extremes. Settings below
     * what a sequential-impulse solver can converge — or modes that are
     * deliberately not the proven default — are not a physics verdict:
     * - gravity clamped to [-17,-1]: the F11 10:1 column provably stands to
     *   -17.12 at 96 sweeps (topdrift 0.008) and buckles beyond -21 even at
     *   128 (0.184 marginal) — past the column's real stability boundary.
     *   Registry allows -50 (centrifuge territory no 10-stack survives).
     * - solver_iterations floored at 96: support needs ~1 sweep per stack
     *   level per tick; measured falls at 16/32/64 (even perfect seating),
     *   stands at 96/128.
     * - sleep.enable pinned ON: tall-tower equilibrium includes the sleep
     *   optimizer; sleepless towers lean on solver micro-jitter (TESTING.md,
     *   mpe_suite_c.c), and the -17.12 envelope was measured with sleep on.
     *   Randomizing it off turns a documented limitation into a false F11
     *   topple. This is also why the int-modulo fix above matters: the old
     *   %range bug forced sleep.enable to 0 on every GUI run.
     * - solver.warm_start_damping pinned to 0 (cold): nonzero damping is an
     *   experimental knob documented unstable under extreme gravity/
     *   friction/restitution (KNOWN_LIMITATIONS.md, PHYSICS.md); cold is the
     *   proven default across all regimes. mpe_suite_c.c already pins it.
     * - boundary.safety_net_enabled pinned ON: an operational guardrail, not
     *   a physics parameter; randomizing it off makes a world-edge escape a
     *   false corruption verdict. f11_torture_test.c pins it for the same
     *   reason.
     * Material/world extremes (friction, drag, slop, bias, warm-match,
     * joints...) stay fully random. */
    if (g_cfg.world.gravity > -1.0f) { g_cfg.world.gravity = -1.0f - ((float) (TORTURE_NEXT () >> 8) / 16777216.0f) * 16.0f; } else if (g_cfg.world.gravity < -17.0f) { g_cfg.world.gravity = -17.0f; }
    if (g_cfg.timestep.solver_iterations < 96) { g_cfg.timestep.solver_iterations = 96; }
    g_cfg.timestep.integration_substeps = 1;
    if (g_cfg.solver.penetration_slop > 0.02f) { g_cfg.solver.penetration_slop = 0.010f; }
    if (g_cfg.solver.bias_factor < 0.05f) { g_cfg.solver.bias_factor = 0.10f; }
    if (g_cfg.depenetration.correction_factor < 0.1f) { g_cfg.depenetration.correction_factor = 0.35f; }
    if (g_cfg.sleep.linear_thresh_sq > 0.01f) { g_cfg.sleep.linear_thresh_sq = 0.0025f; }
    if (g_cfg.sleep.angular_thresh_sq > 0.01f) { g_cfg.sleep.angular_thresh_sq = 0.0001f; }
    g_cfg.sleep.enable = 1;
    g_cfg.solver.warm_start_damping = 0.0f;
    g_cfg.boundary.safety_net_enabled = 1;
    /* Spawn the standard long-run validation scene */
    scene_spawn_long_run_validation ();
    printf (
        "[A3] Config torture: tunables randomized to bounded extremes (documented guardrails pinned; seed run %u — press F11 again for next seed)\n",
        torture_run);
    fflush (stdout);
} /* MPE_TASK_39_CONFIG_TORTURE_SCENE_END */
void scene_clear (void) {
    (physics_world_get_primary () -> body_count) = 0;
    physics_world_bump_revision (physics_world_get_primary ());
    /* FIX-AUDIT-DESPOT: joint_init_pool clears only the spring pool. The
     * generic constraint pool (revolute/fixed/distance/prismatic/rope) must
     * also reset, or a cleared scene keeps constraining recycled ids. */
    constraint_pool_init (physics_world_get_primary ());
    joint_init_pool (physics_world_get_primary ());
}
