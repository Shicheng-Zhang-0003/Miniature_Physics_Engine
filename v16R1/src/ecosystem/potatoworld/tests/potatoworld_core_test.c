/* PotatoWorld headless core + MPI module tests (single binary, no GTK/GL).
 *
 * Run via `make test` (from v16R1/src/ecosystem/potatoworld). The loader /
 * ecosystem bundle integration lives in potatoworld_loader_test.c so this
 * executable can link the core and module objects directly without exporting
 * a second descriptor image for dlopen to interpose on. */

#include "core/block.h"
#include "core/potatoworld.h"
#include "core/raycast.h"
#include "core/physics_world.h"
#include "core/rigidbody.h"
#include "core/mpe_module.h"
#include "config/mpe_config.h"
#include "physics/constraint.h"
#include "modules/potatoworld_sim/potatoworld_sim.h"

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_fail = 0;
static int g_checks = 0;

#define CHECK(cond, ...)                                                                                               \
    do {                                                                                                               \
        g_checks++;                                                                                                    \
        if (!(cond)) {                                                                                                 \
            g_fail++;                                                                                                  \
            printf ("[FAIL] %s:%d: ", __FILE__, __LINE__);                                                             \
            printf (__VA_ARGS__);                                                                                      \
            printf ("\n");                                                                                             \
        }                                                                                                              \
    } while (0)

#define CHECK_NEAR(a, e, tol, label)                                                                                   \
    do {                                                                                                               \
        double _a = (double) (a), _e = (double) (e);                                                                   \
        g_checks++;                                                                                                    \
        if (!isfinite (_a) || fabs (_a - _e) > (double) (tol)) {                                                       \
            g_fail++;                                                                                                  \
            printf ("[FAIL] %s:%d: %s actual=%.6f expected=%.6f tol=%.6f\n", __FILE__, __LINE__, (label), _a, _e,     \
                    (double) (tol));                                                                                   \
        }                                                                                                              \
    } while (0)

static physics_world *new_world (void) {
    physics_world *w = calloc (1, sizeof (*w));
    if (!w) {
        return NULL;
    }
    physics_world_init (w);
    constraint_pool_init (w);
    return w;
}

static void free_world (physics_world *w) {
    if (!w) {
        return;
    }
    physics_world_cleanup (w);
    free (w);
}

static bool world_all_finite (const physics_world *w) {
    for (int i = 0; i < w->body_count; i++) {
        const rigidbody *b = &w->bodies[i];
        if (!isfinite (b->position.x) || !isfinite (b->position.y) || !isfinite (b->position.z) ||
            !isfinite (b->velocity.x) || !isfinite (b->velocity.y) || !isfinite (b->velocity.z)) {
            return false;
        }
    }
    return true;
}

static void clear_cell (potatoworld_state_t *s, int x, int y, int z) {
    world_set (&s->world, x, y, z, BLOCK_AIR);
}

static void test_world_terrain_and_raycast (void) {
    int failures0 = g_fail;
    potatoworld_state_t *a = potatoworld_create (1337);
    potatoworld_state_t *b = potatoworld_create (1337);
    potatoworld_state_t *c = potatoworld_create (99);
    CHECK (a && b && c, "potatoworld_create returned NULL");
    if (!a || !b || !c) {
        potatoworld_destroy (a);
        potatoworld_destroy (b);
        potatoworld_destroy (c);
        return;
    }

    CHECK (block_type_count () > 30, "block registry count=%d", block_type_count ());
    const block_type *stone = block_type_get (BLOCK_STONE);
    const block_type *water = block_type_get (BLOCK_WATER);
    const block_type *bedrock = block_type_get (BLOCK_BEDROCK);
    CHECK (stone && stone->name && strcmp (stone->name, "stone") == 0 && stone->solid,
           "stone registry entry mismatch");
    CHECK (water && !water->solid, "water must be non-solid");
    CHECK (bedrock && bedrock->hardness < 0.0f, "bedrock must be unbreakable");

    CHECK (a->world.seed == 1337, "state seed=%d", a->world.seed);
    CHECK (a->spawn_x == 64 && a->spawn_z == 64, "spawn xz=(%d,%d)", a->spawn_x, a->spawn_z);

    /* Spawn height rule: top non-air block at spawn column + 3. */
    int top_solid = -100;
    for (int y = WORLD_CHUNKS_Y * CHUNK_SIZE - 1; y >= -3; y--) {
        if (world_get (&a->world, a->spawn_x, y, a->spawn_z) != BLOCK_AIR) {
            top_solid = y;
            break;
        }
    }
    CHECK (top_solid > -100, "spawn column has no solid ground");
    CHECK (a->spawn_y == top_solid + 3, "spawn_y=%d expected=%d", a->spawn_y, top_solid + 3);
    CHECK_NEAR (a->player.position.x, (float) a->spawn_x + 0.5f, 1e-4f, "player x");
    CHECK_NEAR (a->player.position.z, (float) a->spawn_z + 0.5f, 1e-4f, "player z");
    CHECK_NEAR (a->player.position.y, (float) a->spawn_y + PLAYER_HEIGHT, 1e-4f, "player y");
    CHECK_NEAR (a->player.eye_position.y, a->player.position.y - (PLAYER_HEIGHT - PLAYER_EYE_HEIGHT), 1e-4f,
                "eye y sync");
    CHECK (a->player.stats.game_mode == GAME_MODE_SURVIVAL, "default game mode=%d", (int) a->player.stats.game_mode);
    CHECK (inventory_get_count (&a->player, ITEM_COBBLESTONE) == 64, "starting cobblestone=%d",
           inventory_get_count (&a->player, ITEM_COBBLESTONE));

    /* Same seed produces identical terrain; a different seed differs. */
    int same_mismatch = 0;
    int diff_blocks = 0;
    for (int x = 0; x < WORLD_CHUNKS_X * CHUNK_SIZE; x += 17) {
        for (int z = 0; z < WORLD_CHUNKS_Z * CHUNK_SIZE; z += 19) {
            for (int y = 0; y < 32; y += 7) {
                int bid_a = world_get (&a->world, x, y, z);
                if (bid_a != world_get (&b->world, x, y, z)) {
                    same_mismatch++;
                }
                if (bid_a != world_get (&c->world, x, y, z)) {
                    diff_blocks++;
                }
            }
        }
    }
    CHECK (same_mismatch == 0, "same-seed terrain mismatches=%d", same_mismatch);
    CHECK (diff_blocks > 0, "different seeds produced identical sampled terrain");

    /* Block get/set + chunk dirty flag */
    clear_cell (a, 64, 40, 64);
    chunk *ch = world_get_chunk (&a->world, 64 / CHUNK_SIZE, 40 / CHUNK_SIZE, 64 / CHUNK_SIZE);
    CHECK (ch != NULL, "chunk lookup failed");
    if (ch) {
        ch->dirty = false;
        world_set (&a->world, 64, 40, 64, BLOCK_STONE);
        CHECK (world_get (&a->world, 64, 40, 64) == BLOCK_STONE, "world_set/read mismatch");
        CHECK (ch->dirty, "world_set did not dirty the chunk");
    }
    CHECK (world_get (&a->world, -1, 0, 0) == BLOCK_AIR, "out-of-bounds negative x should be air");
    CHECK (world_get (&a->world, 1000, 0, 0) == BLOCK_AIR, "out-of-bounds positive x should be air");

    /* DDA raycast down onto stone at (64,40,64) from (64.5,44.5,64.5). */
    raycast_result r = raycast_voxel (&a->world, 64.5f, 44.5f, 64.5f, 0.0f, -1.0f, 0.0f, 8.0f);
    CHECK (r.hit, "raycast should hit stone at (64,40,64)");
    if (r.hit) {
        CHECK (r.block_x == 64 && r.block_y == 40 && r.block_z == 64, "raycast hit=(%d,%d,%d)", r.block_x, r.block_y,
               r.block_z);
        CHECK (r.normal_x == 0 && r.normal_y == 1 && r.normal_z == 0, "raycast normal=(%d,%d,%d)", r.normal_x,
               r.normal_y, r.normal_z);
        CHECK (r.distance > 3.0f && r.distance <= 8.0f, "raycast distance=%.4f", (double) r.distance);
    }
    raycast_result miss = raycast_voxel (&a->world, 64.5f, 60.5f, 64.5f, 0.0f, -1.0f, 0.0f, 8.0f);
    CHECK (!miss.hit, "raycast maxdist=8 should miss block 19.5 away");
    raycast_result zero = raycast_voxel (&a->world, 64.5f, 44.5f, 64.5f, 0.0f, 0.0f, 0.0f, 8.0f);
    CHECK (!zero.hit, "zero-length ray should miss");

    potatoworld_destroy (a);
    potatoworld_destroy (b);
    potatoworld_destroy (c);
    printf ("%s world_terrain_and_raycast\n", g_fail == failures0 ? "[PASS]" : "[FAIL]");
}

static void test_player_collision_and_movement (void) {
    int failures0 = g_fail;
    potatoworld_state_t *s = potatoworld_create (1337);
    CHECK (s != NULL, "potatoworld_create returned NULL");
    if (!s) {
        return;
    }

    /* Platform top at y=40: stand on it. */
    world_set (&s->world, 64, 39, 64, BLOCK_STONE);
    s->player.position = (vector3) {64.5f, 40.0f + PLAYER_HEIGHT, 64.5f};
    s->player.horizontal_velocity = vector3_zero ();
    s->player.vertical_velocity = 0.0f;
    bool grounded = potatoworld_collide_player (s);
    CHECK (grounded, "player exactly on platform should be grounded");
    CHECK (s->player.on_ground, "on_ground flag not set");
    CHECK_NEAR (s->player.position.y, 40.0f + PLAYER_HEIGHT, 1e-4f, "standing y");

    /* Slightly penetrating platform (0.1 m) pushes up and stays grounded. */
    s->player.position.y = 40.0f + PLAYER_HEIGHT - 0.1f;
    grounded = potatoworld_collide_player (s);
    CHECK (grounded, "penetrating player should resolve grounded");
    CHECK (s->player.position.y >= 40.0f + PLAYER_HEIGHT - 1e-3f, "player y=%.4f not pushed to platform top",
           (double) s->player.position.y);

    /* Wall at x=66, feet at y=40: move +x 0.5 into it; collision pushes back. */
    world_set (&s->world, 66, 40, 64, BLOCK_STONE);
    world_set (&s->world, 66, 41, 64, BLOCK_STONE);
    s->player.position = (vector3) {65.5f, 40.0f + PLAYER_HEIGHT, 64.5f};
    s->player.horizontal_velocity = vector3_zero ();
    s->player.vertical_velocity = 0.0f;
    potatoworld_move_player (s, &s->player.position.x, &s->player.position.y, &s->player.position.z, 1.0f, 0.0f, 0.5f);
    (void) potatoworld_collide_player (s);
    CHECK (s->player.position.x <= 65.701f, "player passed into wall: x=%.4f", (double) s->player.position.x);
    CHECK (s->player.position.x >= 65.60f, "player pushed too far from wall: x=%.4f", (double) s->player.position.x);

    potatoworld_destroy (s);
    printf ("%s player_collision_and_movement\n", g_fail == failures0 ? "[PASS]" : "[FAIL]");
}

static void test_break_place_inventory (void) {
    int failures0 = g_fail;
    potatoworld_state_t *s = potatoworld_create (1337);
    CHECK (s != NULL, "potatoworld_create returned NULL");
    if (!s) {
        return;
    }

    /* Hold-to-break dirt at (64,40,64): hardness 0.5 -> 0.75 s with fist. */
    clear_cell (s, 64, 40, 64);
    world_set (&s->world, 64, 40, 64, BLOCK_DIRT);
    int dirt_before = inventory_get_count (&s->player, ITEM_DIRT);
    potatoworld_set_break_input (s, true, 64.5f, 44.5f, 64.5f, 0.0f, -1.0f, 0.0f);
    const float dt = 1.0f / 60.0f;
    for (int i = 0; i < 10; i++) {
        potatoworld_update (s, dt);
    }
    CHECK (world_get (&s->world, 64, 40, 64) == BLOCK_DIRT, "dirt broke too early");
    float prog = potatoworld_get_break_progress (s, 64, 40, 64);
    CHECK_NEAR (prog, 10.0f * dt / 0.75f, 0.03f, "partial break progress");
    CHECK (s->break_entry_count == 1, "break_entry_count=%d expected 1", s->break_entry_count);
    for (int i = 0; i < 50; i++) {
        potatoworld_update (s, dt);
    }
    CHECK (world_get (&s->world, 64, 40, 64) == BLOCK_AIR, "dirt should be air after 1.0s hold");
    CHECK (s->break_entry_count == 0, "break entry not cleaned up: %d", s->break_entry_count);
    CHECK (potatoworld_get_break_progress (s, 64, 40, 64) < 0.0f, "break progress should be -1 after break");
    CHECK (inventory_get_count (&s->player, ITEM_DIRT) == dirt_before + 1, "dirt drop not added to inventory");

    /* Release resets progress and does not break. */
    world_set (&s->world, 64, 40, 64, BLOCK_DIRT);
    potatoworld_set_break_input (s, true, 64.5f, 44.5f, 64.5f, 0.0f, -1.0f, 0.0f);
    for (int i = 0; i < 5; i++) {
        potatoworld_update (s, dt);
    }
    CHECK (potatoworld_get_break_progress (s, 64, 40, 64) > 0.0f, "progress should be >0 before release");
    potatoworld_set_break_input (s, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    potatoworld_update (s, dt);
    CHECK (s->break_entry_count == 0, "release did not clear break entries");
    CHECK (potatoworld_get_break_progress (s, 64, 40, 64) < 0.0f, "release did not reset progress");
    CHECK (world_get (&s->world, 64, 40, 64) == BLOCK_DIRT, "release should not break the block");

    /* Instant left-click break on leaves; bedrock must survive. */
    world_set (&s->world, 64, 40, 64, BLOCK_OAK_LEAVES);
    potatoworld_on_left_click (s, 64.5f, 44.5f, 64.5f, 0.0f, -1.0f, 0.0f);
    CHECK (world_get (&s->world, 64, 40, 64) == BLOCK_AIR, "leaves should break on left click");
    world_set (&s->world, 64, 40, 64, BLOCK_BEDROCK);
    potatoworld_on_left_click (s, 64.5f, 44.5f, 64.5f, 0.0f, -1.0f, 0.0f);
    CHECK (world_get (&s->world, 64, 40, 64) == BLOCK_BEDROCK, "bedrock must not break");

    /* Survival right-click place: cobblestone consumed from inventory. */
    world_set (&s->world, 64, 40, 64, BLOCK_STONE);
    clear_cell (s, 64, 41, 64);
    s->selected_block = BLOCK_COBBLESTONE;
    int cobble_before = inventory_get_count (&s->player, ITEM_COBBLESTONE);
    potatoworld_on_right_click (s, 64.5f, 44.5f, 64.5f, 0.0f, -1.0f, 0.0f);
    CHECK (world_get (&s->world, 64, 41, 64) == BLOCK_COBBLESTONE, "right click did not place cobblestone");
    CHECK (inventory_get_count (&s->player, ITEM_COBBLESTONE) == cobble_before - 1,
           "cobblestone count=%d expected %d", inventory_get_count (&s->player, ITEM_COBBLESTONE),
           cobble_before - 1);

    /* Creative mode places without consuming. Aim from y=46 so the target
     * cell (64,42,64) is outside the simulated player AABB (feet 44.2). */
    player_set_game_mode (&s->player, GAME_MODE_CREATIVE);
    clear_cell (s, 64, 42, 64);
    cobble_before = inventory_get_count (&s->player, ITEM_COBBLESTONE);
    potatoworld_on_right_click (s, 64.5f, 46.0f, 64.5f, 0.0f, -1.0f, 0.0f);
    CHECK (world_get (&s->world, 64, 42, 64) == BLOCK_COBBLESTONE, "creative place failed");
    CHECK (inventory_get_count (&s->player, ITEM_COBBLESTONE) == cobble_before, "creative place consumed item");

    /* Food consumption (bread is in slot 5; select it and right click).
     * Survival mode consumes the item; creative eating is intentionally free. */
    player_set_game_mode (&s->player, GAME_MODE_SURVIVAL);
    s->selected_block = BLOCK_GRASS;
    inventory_select_hotbar_slot (&s->player, 0);
    int bread_slot = -1;
    for (int i = 0; i < 36; i++) {
        item_stack_t *st = inventory_get_slot (&s->player, i);
        if (st && st->item_id == ITEM_BREAD && st->count > 0) {
            bread_slot = i;
            break;
        }
    }
    CHECK (bread_slot >= 0, "bread missing from initial inventory");
    if (bread_slot >= 0) {
        inventory_select_hotbar_slot (&s->player, bread_slot);
        s->player.stats.hunger = 10.0f;
        s->player.stats.health = 15.0f;
        int bread_before = inventory_get_count (&s->player, ITEM_BREAD);
        potatoworld_on_right_click (s, 64.5f, 44.5f, 64.5f, 0.0f, -1.0f, 0.0f);
        CHECK (s->player.stats.hunger > 10.0f, "eating bread did not restore hunger");
        CHECK (inventory_get_count (&s->player, ITEM_BREAD) == bread_before - 1, "bread not consumed");
    }

    potatoworld_destroy (s);
    printf ("%s break_place_inventory\n", g_fail == failures0 ? "[PASS]" : "[FAIL]");
}

static void test_falling_sand (void) {
    int failures0 = g_fail;
    potatoworld_state_t *s = potatoworld_create (1337);
    CHECK (s != NULL, "potatoworld_create returned NULL");
    if (!s) {
        return;
    }
    world_set (&s->world, 64, 41, 64, BLOCK_AIR);
    world_set (&s->world, 64, 42, 64, BLOCK_SAND);
    potatoworld_update (s, 0.25f); /* fall_accum > 0.2 triggers tick_falling */
    CHECK (world_get (&s->world, 64, 41, 64) == BLOCK_SAND, "sand did not fall one block");
    CHECK (world_get (&s->world, 64, 42, 64) == BLOCK_AIR, "old sand cell not cleared");
    potatoworld_destroy (s);
    printf ("%s falling_sand\n", g_fail == failures0 ? "[PASS]" : "[FAIL]");
}

static void test_rigidbody_voxel_collision (void) {
    int failures0 = g_fail;
    potatoworld_state_t *s = potatoworld_create (1337);
    physics_world *w = new_world ();
    CHECK (s && w, "setup failed");
    if (!s || !w) {
        potatoworld_destroy (s);
        free_world (w);
        return;
    }
    world_set (&s->world, 64, 40, 64, BLOCK_STONE);
    int bi = physics_world_add_cube (w, (vector3) {64.5f, 40.7f, 64.5f}, (vector3) {0.5f, 0.5f, 0.5f}, 1.0f);
    CHECK (bi >= 0, "add_cube failed");
    if (bi >= 0) {
        rigidbody *rb = &w->bodies[bi];
        rb->velocity = (vector3) {0.0f, -2.0f, 0.0f};
        rb->restitution = 0.3f;
        potatoworld_rigidbody_voxel_collide (s, w);
        CHECK (rb->position.y > 41.01f, "cube not pushed above block: y=%.4f", (double) rb->position.y);
        CHECK (rb->position.y - rb->half_extensions.y > 41.0f - 1e-3f, "cube bottom remains inside block: %.4f",
               (double) (rb->position.y - rb->half_extensions.y));
        CHECK (rb->velocity.y >= -1e-4f, "incoming normal velocity not removed: vy=%.4f",
               (double) rb->velocity.y);
        CHECK (isfinite (rb->position.x) && isfinite (rb->position.z), "position corrupted");
    }

    /* Sphere inside a separate block: closest-point push resolves it. */
    world_set (&s->world, 65, 40, 64, BLOCK_STONE);
    int si = physics_world_add_sphere (w, 0.5f, 1.0f, (vector3) {65.5f, 41.2f, 64.5f});
    CHECK (si >= 0, "add_sphere failed");
    if (si >= 0) {
        rigidbody *sp = &w->bodies[si];
        potatoworld_rigidbody_voxel_collide (s, w);
        CHECK (sp->position.y > 41.0f, "sphere not pushed out: y=%.4f", (double) sp->position.y);
    }

    /* Unsupported MPE body types are not approximated as cubes: a cylinder
     * overlapping a voxel must be left for its owning module. */
    world_set (&s->world, 66, 40, 64, BLOCK_STONE);
    int ci = physics_world_add_cylinder (w, 0.5f, 0.5f, 1.0f, (vector3) {66.5f, 40.8f, 64.5f});
    CHECK (ci >= 0, "add_cylinder failed");
    if (ci >= 0) {
        rigidbody *cyl = &w->bodies[ci];
        vector3 before = cyl->position;
        cyl->velocity = (vector3) {0.0f, -2.0f, 0.0f};
        potatoworld_rigidbody_voxel_collide (s, w);
        CHECK_NEAR (cyl->position.x, before.x, 1e-6f, "cylinder x mutated by voxel bridge");
        CHECK_NEAR (cyl->position.y, before.y, 1e-6f, "cylinder y mutated by voxel bridge");
        CHECK_NEAR (cyl->position.z, before.z, 1e-6f, "cylinder z mutated by voxel bridge");
        CHECK_NEAR (cyl->velocity.y, -2.0f, 1e-6f, "cylinder velocity mutated by voxel bridge");
    }

    potatoworld_destroy (s);
    free_world (w);
    printf ("%s rigidbody_voxel_collision\n", g_fail == failures0 ? "[PASS]" : "[FAIL]");
}

static void test_module_descriptor (void) {
    int failures0 = g_fail;
    CHECK (mpe_module_desc.abi == MPE_MODULE_ABI, "module abi=%u", mpe_module_desc.abi);
    CHECK (mpe_module_desc.name && strcmp (mpe_module_desc.name, POTATOWORLD_SIM_MODULE_NAME) == 0,
           "module name=%s", mpe_module_desc.name ? mpe_module_desc.name : "(null)");
    CHECK (mpe_module_desc.kind && strcmp (mpe_module_desc.kind, "generic") == 0, "module kind=%s",
           mpe_module_desc.kind ? mpe_module_desc.kind : "(null)");
    CHECK (mpe_module_desc.deterministic == false, "deterministic must be false (libm not det_math routed)");
    CHECK (mpe_module_desc.attach && mpe_module_desc.detach && mpe_module_desc.pre_step &&
               mpe_module_desc.post_step,
           "module hooks missing");
    CHECK (mpe_module_desc.stage_detach == NULL, "stage_detach should be NULL (no foreign stages)");
    printf ("%s module_descriptor\n", g_fail == failures0 ? "[PASS]" : "[FAIL]");
}

static void test_module_hooks_and_lifecycle (void) {
    int failures0 = g_fail;
    physics_world *w = new_world ();
    CHECK (w != NULL, "world alloc failed");
    if (!w) {
        return;
    }

    /* physics_world_step() early-returns on an empty world (body_count <= 0),
     * so keep one static anchor body in the world for module tick hooks. */
    int anchor = physics_world_add_cube (w, (vector3) {0.0f, -50.0f, 0.0f},
                                         (vector3) {0.5f, 0.5f, 0.5f}, 0.0f);
    CHECK (anchor >= 0, "anchor body add failed");

    int idx = physics_world_attach_module (w, &mpe_module_desc);
    CHECK (idx == 0, "attach returned %d", idx);
    CHECK (w->tick_module_count == 1, "tick_module_count=%d", w->tick_module_count);
    void *live = NULL;
    CHECK (physics_world_module_live_state (w, &mpe_module_desc, &live), "live state lookup failed");
    CHECK (live != NULL, "live state NULL");
    CHECK (potatoworld_sim_state ((mpe_world_t *) w) == live, "potatoworld_sim_state mismatch");

    potatoworld_state_t *sim = (potatoworld_state_t *) live;
    if (sim) {
        /* Tick hooks only run while the first-person view is active; this
         * lifecycle test exercises the in-view gameplay paths. */
        sim->view_active = true;
        /* pre_step: hold-to-break dirt at (64,40,64) via physics_world_step. */
        world_set (&sim->world, 64, 40, 64, BLOCK_DIRT);
        potatoworld_set_break_input (sim, true, 64.5f, 44.5f, 64.5f, 0.0f, -1.0f, 0.0f);
        const float dt = 1.0f / 60.0f;
        for (int i = 0; i < 60; i++) {
            physics_world_step (w, dt);
        }
        CHECK (world_get (&sim->world, 64, 40, 64) == BLOCK_AIR,
               "module pre_step did not break dirt block");
        CHECK (sim->break_entry_count == 0, "module break state not reset: %d", sim->break_entry_count);

        /* post_step: cube overlapping stone at (65,40,64) is pushed out after
         * engine integration on every step. */
        world_set (&sim->world, 65, 40, 64, BLOCK_STONE);
        int bi = physics_world_add_cube (w, (vector3) {65.5f, 40.7f, 64.5f}, (vector3) {0.5f, 0.5f, 0.5f}, 1.0f);
        CHECK (bi >= 0, "add_cube failed");
        if (bi >= 0) {
            w->bodies[bi].velocity = (vector3) {0.0f, -2.0f, 0.0f};
            bool separated = true;
            bool finite = true;
            for (int i = 0; i < 5; i++) {
                physics_world_step (w, dt);
                finite = finite && world_all_finite (w);
                if (w->bodies[bi].position.y - w->bodies[bi].half_extensions.y < 41.0f - 0.06f) {
                    separated = false;
                }
            }
            CHECK (separated, "module post_step did not keep cube above block (y=%.4f)",
                   (double) w->bodies[bi].position.y);
            CHECK (finite, "non-finite body state after steps");
        }

        int before = w->body_count;
        int spawned = potatoworld_spawn_demo_bodies (sim, w);
        CHECK (spawned == 4, "spawn_demo_bodies returned %d", spawned);
        CHECK (w->body_count == before + spawned, "body_count=%d expected %d", w->body_count, before + spawned);
        for (int i = 0; i < 10; i++) {
            physics_world_step (w, dt);
        }
        CHECK (world_all_finite (w), "non-finite demo bodies");
    }

    CHECK (physics_world_detach_module (w, POTATOWORLD_SIM_MODULE_NAME) == 0, "detach failed");
    CHECK (w->tick_module_count == 0, "tick_module_count=%d after detach", w->tick_module_count);
    CHECK (potatoworld_sim_state ((mpe_world_t *) w) == NULL, "module state still resolvable after detach");
    free_world (w);
    printf ("%s module_hooks_and_lifecycle\n", g_fail == failures0 ? "[PASS]" : "[FAIL]");
}

/* Regression gate for the invisible-walls bug: with the module attached
 * but the first-person view inactive, sandbox bodies must be completely
 * untouched by the voxel terrain (which shares their coordinates but is
 * not rendered in sandbox view). The same body must collide with voxels
 * once the view is active. */
static void test_view_inactive_no_voxel_collision (void) {
    int failures0 = g_fail;
    physics_world *w = new_world ();
    CHECK (w != NULL, "world alloc failed");
    if (!w) {
        return;
    }
    CHECK (physics_world_attach_module (w, &mpe_module_desc) == 0, "attach failed");
    void *live = NULL;
    CHECK (physics_world_module_live_state (w, &mpe_module_desc, &live) && live != NULL, "live state missing");
    potatoworld_state_t *sim = (potatoworld_state_t *) live;
    if (!sim) {
        free_world (w);
        return;
    }
    CHECK (!sim->view_active, "view unexpectedly active after attach");

    /* Terrain column the sandbox sphere will fall into. */
    int top = -1;
    for (int y = WORLD_CHUNKS_Y * CHUNK_SIZE - 1; y >= 0; y--) {
        const block_type *bt = block_type_get (world_get (&sim->world, 10, y, 10));
        if (bt && bt->solid) {top = y; break;}
    }
    CHECK (top >= 3, "terrain column (10,10) too shallow for regression test: top=%d", top);

    int si = physics_world_add_sphere (w, 0.5f, 1.0f, (vector3) {10.5f, 1.0f, 10.5f});
    CHECK (si >= 0, "add_sphere failed");
    const float dt = 1.0f / 60.0f;
    for (int i = 0; i < 120; i++) {
        physics_world_step (w, dt);
    }
    rigidbody *rb = &w->bodies[si];
    /* Inactive view: rests on the engine floor at y~0.5, xz untouched. */
    CHECK (rb->position.y > 0.3f && rb->position.y < 0.7f,
           "inactive view: sphere not resting on engine floor (y=%.4f)", (double) rb->position.y);
    CHECK (fabsf (rb->position.x - 10.5f) < 1e-3f && fabsf (rb->position.z - 10.5f) < 1e-3f,
           "inactive view: sphere xz moved (%.4f,%.4f)", (double) rb->position.x, (double) rb->position.z);

    /* Positive control: activate the view, drop the sphere onto the top
     * voxel of the same column — voxel collision must hold it off. */
    sim->view_active = true;
    rb->position = (vector3) {10.5f, (float) top + 1.3f, 10.5f};
    rb->velocity = (vector3) {0.0f, -2.0f, 0.0f};
    if (rb->is_sleeping) {rigidbody_wake (rb);}
    for (int i = 0; i < 30; i++) {
        physics_world_step (w, dt);
    }
    CHECK (rb->position.y - rb->radius >= (float) top + 1.0f - 0.06f,
           "active view: sphere sank into top voxel (y=%.4f top=%d)", (double) rb->position.y, top);
    CHECK (world_all_finite (w), "non-finite state after active-view control");

    CHECK (physics_world_detach_module (w, POTATOWORLD_SIM_MODULE_NAME) == 0, "detach failed");
    free_world (w);
    printf ("%s view_inactive_no_voxel_collision\n", g_fail == failures0 ? "[PASS]" : "[FAIL]");
}

int main (void) {
    mpe_config_init ();
    test_world_terrain_and_raycast ();
    test_player_collision_and_movement ();
    test_break_place_inventory ();
    test_falling_sand ();
    test_rigidbody_voxel_collision ();
    test_module_descriptor ();
    test_module_hooks_and_lifecycle ();
    test_view_inactive_no_voxel_collision ();

    printf ("potatoworld core test: %d checks, %d failure(s)\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
