/* PotatoWorld loader / MEI bundle / MPI plugin integration tests.
 *
 * This executable links only engine core objects (no PotatoWorld objects) so
 * the bundle and thin plugin are exercised exactly as the real terminal does:
 * dlopen -> dlsym descriptor -> registry -> attach -> command/config/tick ->
 * detach -> unload. Run with CWD = v16R1/src (the loader's ecosystem/ jail). */

#include "core/block.h"
#include "core/mpe_loader.h"
#include "core/mpe_module.h"
#include "core/mpe_registry.h"
#include "core/physics_world.h"
#include "core/rigidbody.h"
#include "config/mpe_config.h"
#include "physics/constraint.h"
#include "ecosystem/mpe_ecosystem.h"
#include "ecosystem/potatoworld/core/potatoworld.h"
#include "ecosystem/potatoworld/render/potatoworld_hud.h"
#include "ecosystem/potatoworld/modules/potatoworld_sim/potatoworld_sim.h"
#include "ui_input/camera.h"
#include "ui_input/input_state.h"

/* Host stubs for the bundle's first-person view bridge. In the real engine
 * main_camera_fov/main_inputs live in root_gtk.c and camera_update_vectors
 * in ui_input/camera.c (which pulls GTK via mpe_engine.h, so it cannot link
 * here). The bundle resolves these symbols at dlopen (RTLD_NOW), so the
 * test host must export them; the stub recomputes the basis the same way. */
camera main_camera_fov;
input_status main_inputs;

void camera_update_vectors (camera *c) {
    if (!c) {
        return;
    }
    const float deg = 0.017453292519943295f;
    float yr = c->yaw * deg;
    float pr = c->pitch * deg;
    c->forward_vector = (vector3) {cosf (yr) * cosf (pr), sinf (pr), sinf (yr) * cosf (pr)};
    float fl = sqrtf (c->forward_vector.x * c->forward_vector.x +
                      c->forward_vector.y * c->forward_vector.y +
                      c->forward_vector.z * c->forward_vector.z);
    if (fl > 1e-6f) {
        c->forward_vector.x /= fl;
        c->forward_vector.y /= fl;
        c->forward_vector.z /= fl;
    }
    /* side = forward x world-up (matches ui_input/camera.c convention) */
    c->side_vector = (vector3) {
        c->forward_vector.y * 0.0f - c->forward_vector.z * 1.0f,
        c->forward_vector.z * 0.0f - c->forward_vector.x * 0.0f,
        c->forward_vector.x * 1.0f - c->forward_vector.y * 0.0f};
    float sl = sqrtf (c->side_vector.x * c->side_vector.x +
                      c->side_vector.y * c->side_vector.y +
                      c->side_vector.z * c->side_vector.z);
    if (sl > 1e-6f) {
        c->side_vector.x /= sl;
        c->side_vector.y /= sl;
        c->side_vector.z /= sl;
    } else {
        c->side_vector = (vector3) {1.0f, 0.0f, 0.0f};
    }
    c->vertical_vector = (vector3) {0.0f, 1.0f, 0.0f};
}

#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PW_ECO_PATH "ecosystem/potatoworld/potatoworld_ecosystem.so"
#define PW_MOD_PATH "ecosystem/potatoworld/plugins/mpe_potatoworld_sim.so"

typedef int (*pw_world_get_fn) (const game_world *w, int x, int y, int z);
typedef void (*pw_world_set_fn) (game_world *w, int x, int y, int z, int block_id);
typedef potatoworld_state_t *(*pw_sim_state_fn) (mpe_world_t *world);
typedef int (*pw_hud_snapshot_fn) (mpe_world_t *world, potatoworld_hud_t *out);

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
            !isfinite (b->velocity.x) || !isfinite (b->velocity.y) || !isfinite (b->velocity.z) ||
            !isfinite (b->orientation.w) || !isfinite (b->orientation.x) || !isfinite (b->orientation.y) ||
            !isfinite (b->orientation.z)) {
            return false;
        }
    }
    return true;
}

static int cmd (const mpe_ecosystem_desc_t *ed, void *st, int argc, const char *const *args) {
    char *mutable_argv[16];
    if (argc < 0 || argc > 16) {
        return -2;
    }
    for (int i = 0; i < argc; i++) {
        mutable_argv[i] = (char *) args[i];
    }
    return ed->command (st, argc, mutable_argv);
}

static void test_bundle (void) {
    int failures0 = g_fail;
    char err[512] = {0};
    char buf[256] = {0};

    FILE *probe = fopen (PW_ECO_PATH, "rb");
    CHECK (probe != NULL, "bundle missing at %s (run make all)", PW_ECO_PATH);
    if (probe) {
        fclose (probe);
    } else {
        return;
    }
    probe = fopen (PW_MOD_PATH, "rb");
    CHECK (probe != NULL, "module plugin missing at %s (run make all)", PW_MOD_PATH);
    if (probe) {
        fclose (probe);
    }

    CHECK (mpe_loader_load (PW_ECO_PATH, err, sizeof (err)) == 0, "load bundle failed: %s", err);
    const mpe_ecosystem_desc_t *ed = mpe_ecosystem_find ("potatoworld");
    CHECK (ed != NULL, "ecosystem 'potatoworld' not registered after load");
    if (!ed) {
        return;
    }
    CHECK (ed->abi == MPE_ECOSYSTEM_ABI, "ecosystem abi=%u", ed->abi);
    CHECK (ed->name && strcmp (ed->name, "potatoworld") == 0, "ecosystem name=%s",
           ed->name ? ed->name : "(null)");
    CHECK (ed->deterministic == false, "ecosystem deterministic must be false");
    CHECK (ed->attach && ed->detach && ed->config_get && ed->config_set && ed->command,
           "ecosystem hooks missing");
    CHECK (ed->pre_step == NULL && ed->post_step == NULL, "ecosystem pre/post_step must be NULL (inner module hooks run)");

    pw_sim_state_fn sim_state_fn = (pw_sim_state_fn) mpe_loader_symbol (PW_ECO_PATH, "potatoworld_sim_state");
    pw_world_get_fn pw_get = (pw_world_get_fn) mpe_loader_symbol (PW_ECO_PATH, "world_get");
    CHECK (sim_state_fn != NULL, "potatoworld_sim_state symbol not exported by bundle");
    CHECK (pw_get != NULL, "world_get symbol not exported by bundle");
    CHECK (mpe_loader_symbol (PW_ECO_PATH, "mpe_ecosystem_view_hooks") != NULL,
           "mpe_ecosystem_view_hooks symbol not exported by bundle");
    if (!sim_state_fn || !pw_get) {
        (void) mpe_loader_unload (PW_ECO_PATH);
        return;
    }

    physics_world *w = new_world ();
    CHECK (w != NULL, "world alloc failed");
    if (!w) {
        (void) mpe_loader_unload (PW_ECO_PATH);
        return;
    }
    /* physics_world_step() early-returns while body_count <= 0; keep a static
     * anchor so the module hooks actually fire during command tests. */
    CHECK (physics_world_add_cube (w, (vector3) {0.0f, -50.0f, 0.0f},
                                   (vector3) {0.5f, 0.5f, 0.5f}, 0.0f) >= 0,
           "anchor body add failed");

    CHECK (mpe_ecosystem_attach (w, "potatoworld") == 0, "ecosystem attach failed");
    void *st = mpe_ecosystem_state (w, "potatoworld");
    CHECK (st != NULL, "ecosystem state NULL after attach");
    CHECK (w->tick_module_count == 1, "tick_module_count=%d expected 1", w->tick_module_count);
    CHECK (w->tick_module_count == 1 && w->tick_modules[0]->name &&
               strcmp (w->tick_modules[0]->name, POTATOWORLD_SIM_MODULE_NAME) == 0,
           "inner module not attached");
    potatoworld_state_t *sim = sim_state_fn ((mpe_world_t *) w);
    CHECK (sim != NULL, "potatoworld_sim_state NULL after ecosystem attach");
    CHECK (w->tick_module_count == 1 && sim == w->tick_module_state[0],
           "ecosystem state does not resolve to live module state");
    if (!st || !sim) {
        free_world (w);
        (void) mpe_loader_unload (PW_ECO_PATH);
        return;
    }

    /* Commands + config surface */
    const char *c_help[] = {"help"};
    const char *c_info[] = {"info"};
    CHECK (cmd (ed, st, 1, c_help) == 0, "help command failed");
    CHECK (cmd (ed, st, 1, c_info) == 0, "info command failed");
    CHECK (ed->config_get (st, "seed", buf, sizeof (buf)) == 0 && strcmp (buf, "1337") == 0,
           "default seed config='%s'", buf);
    const char *c_seed_q[] = {"seed"};
    CHECK (cmd (ed, st, 1, c_seed_q) == 0, "seed query command failed");
    const char *c_seed[] = {"seed", "4242"};
    CHECK (cmd (ed, st, 2, c_seed) == 0, "seed set command failed");
    CHECK (sim->world.seed == 4242, "world seed=%d expected 4242", sim->world.seed);
    CHECK (ed->config_get (st, "seed", buf, sizeof (buf)) == 0 && strcmp (buf, "4242") == 0,
           "seed after regen='%s'", buf);
    CHECK (ed->config_get (st, "selected_block", buf, sizeof (buf)) == 0 && strcmp (buf, "1") == 0,
           "default selected_block='%s'", buf);
    CHECK (ed->config_set (st, "selected_block", "stone") == 0, "config_set selected_block stone failed");
    CHECK (sim->selected_block == BLOCK_STONE, "selected_block=%d expected stone", sim->selected_block);
    CHECK (ed->config_get (st, "selected_block", buf, sizeof (buf)) == 0 && strcmp (buf, "3") == 0,
           "selected_block after set='%s'", buf);
    CHECK (ed->config_set (st, "selected_block", "8") == 0 && sim->selected_block == BLOCK_COBBLESTONE,
           "config_set numeric block id failed");
    CHECK (ed->config_set (st, "selected_block", "nope") < 0, "invalid block name accepted");
    CHECK (ed->config_set (st, "selected_block", "0") < 0, "air accepted as selected_block");
    CHECK (ed->config_set (st, "selected_block", "999") < 0, "out-of-range block id accepted");
    CHECK (ed->config_set (st, "seed", "abc") < 0, "invalid seed accepted");
    CHECK (ed->config_set (st, "no_such_key", "1") < 0, "unknown config key accepted");
    CHECK (ed->config_get (st, "no_such_key", buf, sizeof (buf)) < 0, "unknown config get returned success");
    CHECK (ed->command (st, 0, NULL) != 0, "empty command should fail");
    const char *c_bad[] = {"no_such_command"};
    CHECK (cmd (ed, st, 1, c_bad) != 0, "unknown command should fail");

    /* block get/set/raycast */
    const char *c_set_dirt[] = {"set", "64", "40", "64", "dirt"};
    CHECK (cmd (ed, st, 5, c_set_dirt) == 0, "set dirt failed");
    CHECK (pw_get (&sim->world, 64, 40, 64) == BLOCK_DIRT, "set command did not write dirt");
    const char *c_get[] = {"get", "64", "40", "64"};
    CHECK (cmd (ed, st, 4, c_get) == 0, "get command failed");
    const char *c_ray[] = {"raycast", "64.5", "44.5", "64.5", "0", "-1", "0"};
    CHECK (cmd (ed, st, 7, c_ray) == 0, "raycast command failed");
    const char *c_ray_bad[] = {"raycast", "64.5", "44.5"};
    CHECK (cmd (ed, st, 3, c_ray_bad) != 0, "bad raycast args accepted");

    /* Module pre_step via hold-to-break: dirt breaks in 0.75s = 45 ticks. */
    const char *c_hold[] = {"hold", "64.5", "44.5", "64.5", "0", "-1", "0"};
    CHECK (cmd (ed, st, 7, c_hold) == 0, "hold command failed");
    CHECK (sim->break_holding, "hold command did not set break_holding");
    /* Tick hooks are inert until the first-person view is active. */
    sim->view_active = true;
    for (int i = 0; i < 60; i++) {
        physics_world_step (w, 1.0f / 60.0f);
    }
    sim->view_active = false;
    CHECK (pw_get (&sim->world, 64, 40, 64) == BLOCK_AIR, "module pre_step did not break dirt");
    CHECK (sim->break_entry_count == 0, "break entries remain=%d", sim->break_entry_count);
    const char *c_release[] = {"release"};
    CHECK (cmd (ed, st, 1, c_release) == 0 && !sim->break_holding, "release command failed");

    /* Place (creative) + instant break (leaves) + teleport/collide/mode/pos */
    const char *c_teleport[] = {"teleport", "1.5", "2.5", "3.5"};
    CHECK (cmd (ed, st, 4, c_teleport) == 0, "teleport failed");
    CHECK (fabsf (sim->player.position.x - 1.5f) < 1e-4f && fabsf (sim->player.position.y - 2.5f) < 1e-4f &&
               fabsf (sim->player.position.z - 3.5f) < 1e-4f,
           "teleport did not move player");
    CHECK (fabsf (sim->player.eye_position.y - (2.5f - (PLAYER_HEIGHT - PLAYER_EYE_HEIGHT))) < 1e-4f,
           "teleport did not sync eye position");
    CHECK (ed->config_get (st, "player_pos", buf, sizeof (buf)) == 0 && strcmp (buf, "1.500,2.500,3.500") == 0,
           "player_pos config='%s'", buf);
    const char *c_pos[] = {"pos"};
    const char *c_collide[] = {"collide"};
    const char *c_mode_c[] = {"mode", "creative"};
    const char *c_mode_s[] = {"mode", "survival"};
    const char *c_mode_bad[] = {"mode", "nope"};
    CHECK (cmd (ed, st, 1, c_pos) == 0, "pos failed");
    CHECK (cmd (ed, st, 1, c_collide) == 0, "collide failed");
    CHECK (cmd (ed, st, 2, c_mode_c) == 0 && sim->player.stats.game_mode == GAME_MODE_CREATIVE,
           "mode creative failed");
    CHECK (cmd (ed, st, 2, c_mode_bad) != 0, "invalid mode accepted");
    CHECK (cmd (ed, st, 2, c_mode_s) == 0 && sim->player.stats.game_mode == GAME_MODE_SURVIVAL,
           "mode survival failed");

    const char *c_set_stone[] = {"set", "64", "40", "64", "stone"};
    CHECK (cmd (ed, st, 5, c_set_stone) == 0, "set stone failed");
    const char *c_place[] = {"place", "64.5", "44.5", "64.5", "0", "-1", "0"};
    CHECK (cmd (ed, st, 2, c_mode_c) == 0, "mode creative (for place) failed");
    CHECK (cmd (ed, st, 7, c_place) == 0, "place command failed");
    /* selected_block is still cobblestone from config_set above, so the
     * placed block is cobblestone (not the stone used as the ray target). */
    CHECK (pw_get (&sim->world, 64, 41, 64) == BLOCK_COBBLESTONE,
           "place did not place selected cobblestone at (64,41,64)");
    const char *c_set_leaves[] = {"set", "64", "40", "64", "leaves"};
    CHECK (cmd (ed, st, 5, c_set_leaves) == 0, "set leaves failed");
    const char *c_clear_above[] = {"set", "64", "41", "64", "air"};
    CHECK (cmd (ed, st, 5, c_clear_above) == 0, "clear placement failed");
    const char *c_break[] = {"break", "64.5", "44.5", "64.5", "0", "-1", "0"};
    CHECK (cmd (ed, st, 7, c_break) == 0, "break command failed");
    CHECK (pw_get (&sim->world, 64, 40, 64) == BLOCK_AIR, "instant break did not remove leaves");

    /* First-person view bridge: enter owns the camera, the engine view-tick
     * dispatch reports ownership, exit restores the pre-enter snapshot. */
    sim->player.position = (vector3) {(float) sim->spawn_x + 0.5f,
                                      (float) sim->spawn_y + PLAYER_HEIGHT,
                                      (float) sim->spawn_z + 0.5f};
    sim->player.vertical_velocity = 0.0f;
    sim->player.horizontal_velocity = vector3_zero ();
    memset (&main_inputs, 0, sizeof (main_inputs));
    memset (&main_camera_fov, 0, sizeof (main_camera_fov));
    main_camera_fov.position = (vector3) {1.0f, 2.0f, 3.0f};
    main_camera_fov.yaw = 10.0f;
    main_camera_fov.pitch = 5.0f;
    camera_update_vectors (&main_camera_fov);
    const char *c_enter[] = {"enter"};
    const char *c_exit[] = {"exit"};
    const char *c_status[] = {"status"};
    CHECK (cmd (ed, st, 1, c_status) == 0 && !sim->view_active, "status (inactive) failed");
    CHECK (cmd (ed, st, 1, c_enter) == 0 && sim->view_active, "enter did not activate view");
    CHECK (fabsf (main_camera_fov.position.x - sim->player.eye_position.x) < 1e-4f &&
           fabsf (main_camera_fov.position.y - sim->player.eye_position.y) < 1e-4f,
           "enter did not move camera to player eye");
    CHECK (mpe_ecosystem_view_tick ((mpe_world_t *) w, 1.0f / 60.0f) == true,
           "view tick did not claim camera ownership");
    /* Ecosystem-keybind digit delivery: 3 selects hotbar slot 3 and clears. */
    main_inputs.ecosystem_digit_pressed = 3;
    CHECK (mpe_ecosystem_view_tick ((mpe_world_t *) w, 1.0f / 60.0f) == true,
           "view tick with digit did not claim camera");
    CHECK (sim->player.inventory.selected_hotbar_slot == 2,
           "digit 3 did not select hotbar slot 3 (slot=%d)", sim->player.inventory.selected_hotbar_slot);
    CHECK (main_inputs.ecosystem_digit_pressed == 0, "consumed digit latch not cleared");
    /* HUD snapshot: active while in view, describes held/slots honestly. */
    pw_hud_snapshot_fn hud_fn =
        (pw_hud_snapshot_fn) mpe_loader_symbol (PW_ECO_PATH, "potatoworld_hud_snapshot");
    CHECK (hud_fn != NULL, "potatoworld_hud_snapshot symbol not exported by bundle");
    if (hud_fn) {
        potatoworld_hud_t snap;
        memset (&snap, 0, sizeof (snap));
        CHECK (hud_fn ((mpe_world_t *) w, &snap) == 1, "hud snapshot inactive while view active");
        CHECK (snap.health > 0.0f && snap.max_health > 0.0f, "hud health wrong (%.1f/%.1f)",
               (double) snap.health, (double) snap.max_health);
        CHECK (snap.selected_slot == 2, "hud selected_slot=%d expected 2", snap.selected_slot);
        CHECK (snap.held_name && snap.held_name [0] != '\0', "hud held_name empty");
        CHECK (snap.selected_block_name && snap.selected_block_name [0] != '\0',
               "hud selected_block_name empty");
        CHECK (hud_fn ((mpe_world_t *) w, NULL) == 0, "hud snapshot accepted NULL out");
    }
    CHECK (isfinite (sim->player.position.x) && isfinite (sim->player.position.y) &&
           isfinite (sim->player.position.z), "view tick produced non-finite player");
    CHECK (cmd (ed, st, 1, c_status) == 0 && sim->view_active, "status (active) failed");
    CHECK (cmd (ed, st, 1, c_exit) == 0 && !sim->view_active, "exit did not deactivate view");
    CHECK (fabsf (main_camera_fov.position.x - 1.0f) < 1e-4f &&
           fabsf (main_camera_fov.position.y - 2.0f) < 1e-4f &&
           fabsf (main_camera_fov.position.z - 3.0f) < 1e-4f &&
           fabsf (main_camera_fov.yaw - 10.0f) < 1e-4f &&
           fabsf (main_camera_fov.pitch - 5.0f) < 1e-4f,
           "exit did not restore sandbox camera");
    CHECK (mpe_ecosystem_view_tick ((mpe_world_t *) w, 1.0f / 60.0f) == false,
           "view tick still claims camera after exit");
    /* A digit pressed while the view is inactive is discarded, not replayed. */
    main_inputs.ecosystem_digit_pressed = 5;
    CHECK (mpe_ecosystem_view_tick ((mpe_world_t *) w, 1.0f / 60.0f) == false,
           "inactive view tick claimed camera");
    CHECK (main_inputs.ecosystem_digit_pressed == 0 &&
           sim->player.inventory.selected_hotbar_slot == 2,
           "inactive digit not discarded (slot=%d latch=%d)",
           sim->player.inventory.selected_hotbar_slot, main_inputs.ecosystem_digit_pressed);
    if (hud_fn) {
        potatoworld_hud_t snap2;
        CHECK (hud_fn ((mpe_world_t *) w, &snap2) == 0, "hud snapshot active after exit");
    }

    /* Module post_step via engine body overlapping a stone block. */
    CHECK (cmd (ed, st, 5, c_set_stone) == 0, "reset stone block failed");
    int bi = physics_world_add_cube (w, (vector3) {64.5f, 40.7f, 64.5f}, (vector3) {0.5f, 0.5f, 0.5f}, 1.0f);
    CHECK (bi >= 0, "add_cube failed");
    if (bi >= 0) {
        w->bodies[bi].velocity = (vector3) {0.0f, -2.0f, 0.0f};
        /* Post-step voxel collision runs only in the first-person view. */
        sim->view_active = true;
        for (int i = 0; i < 5; i++) {
            physics_world_step (w, 1.0f / 60.0f);
        }
        sim->view_active = false;
        CHECK (w->bodies[bi].position.y - w->bodies[bi].half_extensions.y >= 41.0f - 0.06f,
               "module post_step did not push cube out of block (y=%.4f)", (double) w->bodies[bi].position.y);
        CHECK (world_all_finite (w), "non-finite body state after steps");
    }

    /* spawn command adds the four showcase bodies; stepping stays finite. */
    int before_spawn = w->body_count;
    const char *c_spawn[] = {"spawn"};
    CHECK (cmd (ed, st, 1, c_spawn) == 0, "spawn command failed");
    CHECK (w->body_count == before_spawn + 4, "spawn body_count=%d expected %d", w->body_count, before_spawn + 4);
    for (int i = 0; i < 30; i++) {
        physics_world_step (w, 1.0f / 60.0f);
    }
    CHECK (world_all_finite (w), "non-finite bodies after spawn ticks");

    /* config_set seed regenerates through the live module state. */
    CHECK (ed->config_set (st, "seed", "777") == 0, "config_set seed failed");
    CHECK (sim->world.seed == 777, "world seed=%d expected 777", sim->world.seed);
    CHECK (ed->config_get (st, "seed", buf, sizeof (buf)) == 0 && strcmp (buf, "777") == 0,
           "seed after config_set='%s'", buf);

    /* Unload while attached must be refused (inner module attachment pins
     * the bundle handle); detach releases it, then unload succeeds. */
    CHECK (mpe_loader_unload (PW_ECO_PATH) != 0, "unload should refuse while ecosystem/module attached");
    CHECK (mpe_ecosystem_find ("potatoworld") != NULL, "ecosystem unregistered by refused unload");
    CHECK (mpe_ecosystem_detach (w, "potatoworld") == 0, "ecosystem detach failed");
    CHECK (w->tick_module_count == 0, "tick_module_count=%d after ecosystem detach", w->tick_module_count);
    CHECK (mpe_ecosystem_state (w, "potatoworld") == NULL, "ecosystem state still resolvable after detach");
    CHECK (mpe_loader_unload (PW_ECO_PATH) == 0, "bundle unload failed after detach");
    CHECK (mpe_ecosystem_find ("potatoworld") == NULL, "ecosystem still registered after unload");
    free_world (w);
    printf ("%s bundle_lifecycle\n", g_fail == failures0 ? "[PASS]" : "[FAIL]");
}

static void test_two_worlds_independent (void) {
    int failures0 = g_fail;
    char err[512] = {0};
    char buf[256] = {0};

    CHECK (mpe_loader_load (PW_ECO_PATH, err, sizeof (err)) == 0, "load bundle failed: %s", err);
    const mpe_ecosystem_desc_t *ed = mpe_ecosystem_find ("potatoworld");
    CHECK (ed != NULL, "ecosystem not registered");
    if (!ed) {
        return;
    }
    pw_sim_state_fn sim_state_fn = (pw_sim_state_fn) mpe_loader_symbol (PW_ECO_PATH, "potatoworld_sim_state");
    pw_world_get_fn pw_get = (pw_world_get_fn) mpe_loader_symbol (PW_ECO_PATH, "world_get");
    pw_world_set_fn pw_set = (pw_world_set_fn) mpe_loader_symbol (PW_ECO_PATH, "world_set");
    CHECK (sim_state_fn && pw_get && pw_set, "bundle symbols missing");
    if (!sim_state_fn || !pw_get || !pw_set) {
        (void) mpe_loader_unload (PW_ECO_PATH);
        return;
    }

    physics_world *w1 = new_world ();
    physics_world *w2 = new_world ();
    CHECK (w1 && w2, "world allocation failed");
    if (!w1 || !w2) {
        free_world (w1);
        free_world (w2);
        (void) mpe_loader_unload (PW_ECO_PATH);
        return;
    }
    CHECK (physics_world_add_cube (w1, (vector3) {0.0f, -50.0f, 0.0f},
                                   (vector3) {0.5f, 0.5f, 0.5f}, 0.0f) >= 0, "w1 anchor failed");
    CHECK (physics_world_add_cube (w2, (vector3) {0.0f, -50.0f, 0.0f},
                                   (vector3) {0.5f, 0.5f, 0.5f}, 0.0f) >= 0, "w2 anchor failed");

    CHECK (mpe_ecosystem_attach (w1, "potatoworld") == 0, "w1 ecosystem attach failed");
    CHECK (mpe_ecosystem_attach (w2, "potatoworld") == 0, "w2 ecosystem attach failed");
    void *st1 = mpe_ecosystem_state (w1, "potatoworld");
    void *st2 = mpe_ecosystem_state (w2, "potatoworld");
    potatoworld_state_t *sim1 = sim_state_fn ((mpe_world_t *) w1);
    potatoworld_state_t *sim2 = sim_state_fn ((mpe_world_t *) w2);
    CHECK (st1 && st2 && st1 != st2, "ecosystem states not distinct");
    CHECK (sim1 && sim2 && sim1 != sim2, "simulation states not distinct");
    CHECK (w1->tick_module_count == 1 && w2->tick_module_count == 1, "tick modules not attached per world");
    if (!st1 || !st2 || !sim1 || !sim2) {
        (void) mpe_ecosystem_detach (w1, "potatoworld");
        (void) mpe_ecosystem_detach (w2, "potatoworld");
        free_world (w1);
        free_world (w2);
        (void) mpe_loader_unload (PW_ECO_PATH);
        return;
    }

    /* Independent seed regeneration and world edits. */
    const char *c_seed1[] = {"seed", "111"};
    const char *c_seed2[] = {"seed", "222"};
    CHECK (cmd (ed, st1, 2, c_seed1) == 0, "w1 seed command failed");
    CHECK (cmd (ed, st2, 2, c_seed2) == 0, "w2 seed command failed");
    CHECK (sim1->world.seed == 111 && sim2->world.seed == 222, "seeds crossed: %d / %d",
           sim1->world.seed, sim2->world.seed);
    CHECK (ed->config_get (st1, "seed", buf, sizeof (buf)) == 0 && strcmp (buf, "111") == 0,
           "w1 config seed wrong");
    CHECK (ed->config_get (st2, "seed", buf, sizeof (buf)) == 0 && strcmp (buf, "222") == 0,
           "w2 config seed wrong");

    const char *c_tp1[] = {"teleport", "10.5", "20.5", "30.5"};
    CHECK (cmd (ed, st1, 4, c_tp1) == 0, "w1 teleport failed");
    CHECK (fabsf (sim1->player.position.x - 10.5f) < 1e-4f &&
               fabsf (sim2->player.position.x - ((float) sim2->spawn_x + 0.5f)) < 1e-4f,
           "player positions crossed between worlds");

    /* Same coordinates, different blocks; hold-to-break updates only w1. */
    const char *c_set1[] = {"set", "64", "40", "64", "dirt"};
    const char *c_set2[] = {"set", "64", "40", "64", "sand"};
    CHECK (cmd (ed, st1, 5, c_set1) == 0, "w1 set dirt failed");
    CHECK (cmd (ed, st2, 5, c_set2) == 0, "w2 set sand failed");
    for (int y = 41; y <= 45; y++) {
        pw_set (&sim1->world, 64, y, 64, BLOCK_AIR);
        pw_set (&sim2->world, 64, y, 64, BLOCK_AIR);
    }
    CHECK (pw_get (&sim1->world, 64, 40, 64) == BLOCK_DIRT, "w1 dirt vanished");
    CHECK (pw_get (&sim2->world, 64, 40, 64) == BLOCK_SAND, "w2 sand vanished");

    const char *c_hold[] = {"hold", "64.5", "44.5", "64.5", "0", "-1", "0"};
    CHECK (cmd (ed, st1, 7, c_hold) == 0, "w1 hold failed");
    sim1->view_active = true; /* tick hooks are inert while the view is inactive */
    for (int i = 0; i < 60; i++) {
        physics_world_step (w1, 1.0f / 60.0f);
    }
    CHECK (pw_get (&sim1->world, 64, 40, 64) == BLOCK_AIR, "w1 dirt did not break");
    CHECK (pw_get (&sim2->world, 64, 40, 64) == BLOCK_SAND, "w2 block changed from w1 ticks");
    CHECK (sim2->break_entry_count == 0 && !sim2->break_holding, "w2 break state leaked from w1");

    /* Detach w1 only: w2 stays live and pinned until its own detach. */
    CHECK (mpe_ecosystem_detach (w1, "potatoworld") == 0, "w1 detach failed");
    CHECK (w1->tick_module_count == 0 && sim_state_fn ((mpe_world_t *) w1) == NULL,
           "w1 module still attached after detach");
    CHECK (w2->tick_module_count == 1 && sim_state_fn ((mpe_world_t *) w2) == sim2,
           "w2 state lost when w1 detached");
    CHECK (mpe_ecosystem_state (w2, "potatoworld") == st2, "w2 ecosystem state lost");
    CHECK (mpe_loader_unload (PW_ECO_PATH) != 0, "unload permitted while w2 still attached");
    CHECK (mpe_ecosystem_detach (w2, "potatoworld") == 0, "w2 detach failed");
    CHECK (w2->tick_module_count == 0 && sim_state_fn ((mpe_world_t *) w2) == NULL,
           "w2 module still attached after detach");
    CHECK (mpe_loader_unload (PW_ECO_PATH) == 0, "bundle unload failed after both detaches");

    free_world (w1);
    free_world (w2);
    printf ("%s two_worlds_independent\n", g_fail == failures0 ? "[PASS]" : "[FAIL]");
}

static void test_standalone_module (void) {
    int failures0 = g_fail;
    char err[512] = {0};
    FILE *probe = fopen (PW_MOD_PATH, "rb");
    CHECK (probe != NULL, "module plugin missing at %s", PW_MOD_PATH);
    if (!probe) {
        return;
    }
    fclose (probe);

    CHECK (mpe_loader_load (PW_MOD_PATH, err, sizeof (err)) == 0, "load module plugin failed: %s", err);
    CHECK (mpe_find_module (POTATOWORLD_SIM_MODULE_NAME) != NULL, "module not registered");
    const mpe_module_desc_t *raw =
        (const mpe_module_desc_t *) mpe_loader_symbol (PW_MOD_PATH, "mpe_module_desc");
    CHECK (raw != NULL, "raw mpe_module_desc symbol missing from plugin");
    CHECK (raw && raw->abi == MPE_MODULE_ABI && raw->deterministic == false, "raw descriptor fields wrong");
    pw_sim_state_fn sim_state_fn = (pw_sim_state_fn) mpe_loader_symbol (PW_MOD_PATH, "potatoworld_sim_state");
    CHECK (sim_state_fn != NULL, "potatoworld_sim_state missing from plugin");

    physics_world *w = new_world ();
    CHECK (w != NULL, "world alloc failed");
    if (!w || !raw || !sim_state_fn) {
        free_world (w);
        (void) mpe_loader_unload (PW_MOD_PATH);
        return;
    }
    CHECK (physics_world_add_cube (w, (vector3) {0.0f, -50.0f, 0.0f},
                                   (vector3) {0.5f, 0.5f, 0.5f}, 0.0f) >= 0,
           "standalone anchor body add failed");
    CHECK (physics_world_attach_module (w, raw) == 0, "attach raw module descriptor failed");
    CHECK (w->tick_module_count == 1 && w->tick_modules[0] == raw, "tick module identity mismatch");
    potatoworld_state_t *sim = sim_state_fn ((mpe_world_t *) w);
    CHECK (sim != NULL, "standalone module live state NULL");
    CHECK (sim && sim->world.seed == POTATOWORLD_DEFAULT_SEED, "default seed mismatch");
    for (int i = 0; i < 10; i++) {
        physics_world_step (w, 1.0f / 60.0f);
    }
    CHECK (world_all_finite (w), "non-finite after standalone module ticks");
    CHECK (mpe_loader_unload (PW_MOD_PATH) != 0, "unload should refuse while module attached");
    CHECK (physics_world_detach_module (w, POTATOWORLD_SIM_MODULE_NAME) == 0, "module detach failed");
    CHECK (w->tick_module_count == 0, "tick_module_count=%d after module detach", w->tick_module_count);
    CHECK (sim_state_fn ((mpe_world_t *) w) == NULL, "state resolvable after module detach");
    CHECK (mpe_loader_unload (PW_MOD_PATH) == 0, "module plugin unload failed");
    CHECK (mpe_find_module (POTATOWORLD_SIM_MODULE_NAME) == NULL, "module still registered after unload");
    free_world (w);
    printf ("%s standalone_module\n", g_fail == failures0 ? "[PASS]" : "[FAIL]");
}

int main (void) {
    mpe_config_init ();
    test_bundle ();
    test_two_worlds_independent ();
    test_standalone_module ();
    printf ("potatoworld loader test: %d checks, %d failure(s)\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
