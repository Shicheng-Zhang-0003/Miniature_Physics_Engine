/* PotatoWorld Ecosystem ("potatoworld") — MEI ABI 1 bundle descriptor.
 *
 * Bundle layout:
 *   core/                         portable headless voxel/player/rigidbody core
 *   modules/potatoworld_sim/      MPI tick module ("potatoworld-sim")
 *   render/                       GTK4/OpenGL first-person view bridge
 *                                 (block_render.c mesh cache + potatoworld_view.c)
 *   tests/                        headless core + loader end-to-end tests
 *
 * The bundle links its inner module object directly (thin-plugin rule: only
 * PotatoWorld objects; engine symbols resolve against the host at dlopen).
 * attach registers the module in the engine's per-world tick table through
 * physics_world_attach_module; detach removes it through
 * physics_world_detach_module so the loader's attachment count and the
 * module's heap state are both released before unload.
 *
 * Determinism: marked false (see modules/potatoworld_sim/potatoworld_sim.c;
 * core still uses libm and has not been routed through core/det_math.h).
 * Per-world state: each world attachment owns its own potatoworld_state_t
 * and commands operate on the world that owns the ecosystem state passed to
 * them (never physics_world_get_primary). Legacy block/item registries and
 * the terrain-noise scratch table in core remain static shared tables; see
 * readme.md caveats before concurrent attach/regen.
 */

#include "ecosystem/mpe_ecosystem.h"
#include "core/physics_world.h"
#include "core/block.h"
#include "core/potatoworld.h"
#include "modules/potatoworld_sim/potatoworld_sim.h"
#include "render/potatoworld_view.h"
#include <limits.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    mpe_world_t *world;
    int seed;
    bool module_attached;
} potatoworld_ecosystem_state_t;

/* ------------------------------------------------------------------ */
/* Small argv parsing helpers                                          */
/* ------------------------------------------------------------------ */

static bool pw_parse_int (const char *s, int *out) {
    if (!s || !*s || !out) {
        return false;
    }
    char *end = NULL;
    long v = strtol (s, &end, 10);
    if (end == s || (end && *end != '\0') || v < INT_MIN || v > INT_MAX) {
        return false;
    }
    *out = (int) v;
    return true;
}

static bool pw_parse_float (const char *s, float *out) {
    if (!s || !*s || !out) {
        return false;
    }
    char *end = NULL;
    float v = strtof (s, &end);
    if (end == s || (end && *end != '\0') || !isfinite (v)) {
        return false;
    }
    *out = v;
    return true;
}

/* Block id from either an integer id or a registered block name. Requires
 * the block registry to be initialised (the attached sim guarantees it). */
static int pw_parse_block (const char *s) {
    if (!s || !*s) {
        return -1;
    }
    int id = -1;
    if (pw_parse_int (s, &id)) {
        return (id >= 0 && id < block_type_count ()) ? id : -1;
    }
    int n = block_type_count ();
    for (int i = 0; i < n; i++) {
        const block_type *bt = block_type_get (i);
        if (bt && bt->name && strcmp (bt->name, s) == 0) {
            return i;
        }
    }
    return -1;
}

static potatoworld_state_t *pw_sim (potatoworld_ecosystem_state_t *state) {
    if (!state || !state->world) {
        return NULL;
    }
    return potatoworld_sim_state (state->world);
}

static bool pw_parse_vec3_ints (char **argv, int argc, int base, int *x, int *y, int *z) {
    if (argc < base + 3) {
        return false;
    }
    return pw_parse_int (argv [base], x) &&
           pw_parse_int (argv [base + 1], y) &&
           pw_parse_int (argv [base + 2], z);
}

static bool pw_parse_ray (char **argv, int argc, int base,
                          float *ox, float *oy, float *oz,
                          float *dx, float *dy, float *dz) {
    if (argc < base + 6) {
        return false;
    }
    return pw_parse_float (argv [base], ox) &&
           pw_parse_float (argv [base + 1], oy) &&
           pw_parse_float (argv [base + 2], oz) &&
           pw_parse_float (argv [base + 3], dx) &&
           pw_parse_float (argv [base + 4], dy) &&
           pw_parse_float (argv [base + 5], dz);
}

static bool pw_name_is (const char *a, const char *b) {
    return a && b && strcmp (a, b) == 0;
}

/* ------------------------------------------------------------------ */
/* Ecosystem lifecycle                                                 */
/* ------------------------------------------------------------------ */

static int potatoworld_ecosystem_attach (mpe_world_t *world, void **eco_state) {
    if (!world || !eco_state) {
        return -1;
    }
    *eco_state = NULL;

    potatoworld_ecosystem_state_t *state = calloc (1, sizeof (*state));
    if (!state) {
        return -1;
    }
    state->world = world;
    state->seed = POTATOWORLD_DEFAULT_SEED;

    int rc = physics_world_attach_module ((physics_world *) world, &mpe_module_desc);
    if (rc < 0) {
        fprintf (stderr, "potatoworld: engine attach(%s) failed rc=%d (%s)\n",
                 POTATOWORLD_SIM_MODULE_NAME, rc, physics_world_attach_strerror (rc));
        free (state);
        return -1;
    }
    if (!potatoworld_sim_state (world)) {
        fprintf (stderr, "potatoworld: engine attach(%s) returned %d but no live state\n",
                 POTATOWORLD_SIM_MODULE_NAME, rc);
        (void) physics_world_detach_module ((physics_world *) world, POTATOWORLD_SIM_MODULE_NAME);
        free (state);
        return -1;
    }
    state->module_attached = true;
    *eco_state = state;
    return 0;
}

static void potatoworld_ecosystem_detach (mpe_world_t *world, void *eco_state) {
    (void) world;
    if (!eco_state) {
        return;
    }
    potatoworld_ecosystem_state_t *state = (potatoworld_ecosystem_state_t *) eco_state;
    /* Restore the sandbox camera BEFORE the module frees the sim state;
     * otherwise the engine camera stays parked at the player eye with its
     * pre-enter snapshot freed underneath it. */
    potatoworld_state_t *sim = pw_sim (state);
    if (sim && sim->view_active) {
        (void) potatoworld_view_exit (sim);
    }
    if (state->module_attached && state->world && potatoworld_sim_state (state->world)) {
        (void) physics_world_detach_module ((physics_world *) state->world,
                                            POTATOWORLD_SIM_MODULE_NAME);
    }
    free (state);
}

/* The engine's tick table owns module attach/detach/state; the bundle has
 * no registry-only modules, so pre/post dispatch happens through the module
 * hooks inside physics_world_step. The MEI pre_step/post_step pointers stay
 * NULL to avoid double-stepping. */

/* ------------------------------------------------------------------ */
/* Configuration interface                                             */
/* ------------------------------------------------------------------ */

static int potatoworld_ecosystem_config_get (void *eco_state, const char *key,
                                             char *out, int maxlen) {
    if (!key || !out || maxlen <= 0 || !eco_state) {
        return -1;
    }
    potatoworld_ecosystem_state_t *state = (potatoworld_ecosystem_state_t *) eco_state;
    if (pw_name_is (key, "seed")) {
        snprintf (out, (size_t) maxlen, "%d", state->seed);
        return 0;
    }
    potatoworld_state_t *sim = pw_sim (state);
    if (!sim) {
        return -1;
    }
    if (pw_name_is (key, "selected_block")) {
        snprintf (out, (size_t) maxlen, "%d", sim->selected_block);
        return 0;
    }
    if (pw_name_is (key, "player_pos")) {
        snprintf (out, (size_t) maxlen, "%.3f,%.3f,%.3f",
                  (double) sim->player.position.x, (double) sim->player.position.y,
                  (double) sim->player.position.z);
        return 0;
    }
    return -1; /* unsupported key: honest -1, no silent default */
}

static int potatoworld_ecosystem_config_set (void *eco_state, const char *key,
                                             const char *value) {
    if (!key || !value || !eco_state) {
        return -1;
    }
    potatoworld_ecosystem_state_t *state = (potatoworld_ecosystem_state_t *) eco_state;
    potatoworld_state_t *sim = pw_sim (state);
    if (!sim) {
        return -1;
    }
    if (pw_name_is (key, "seed")) {
        int seed = 0;
        if (!pw_parse_int (value, &seed)) {
            return -1;
        }
        potatoworld_regen (sim, seed);
        state->seed = seed;
        return 0;
    }
    if (pw_name_is (key, "selected_block")) {
        int id = pw_parse_block (value);
        if (id <= BLOCK_AIR) {
            return -1;
        }
        sim->selected_block = id;
        return 0;
    }
    return -1;
}

/* ------------------------------------------------------------------ */
/* Command surface (`eco command potatoworld <cmd> [args...]`)         */
/* ------------------------------------------------------------------ */

static void pw_print_help (void) {
    printf ("potatoworld commands:\n"
            "  help                                  this list\n"
            "  enter                                 take over the camera (first-person voxel view)\n"
            "  exit                                  leave the first-person view, restore sandbox camera\n"
            "  status                                view-active / player summary\n"
            "  info                                  seed/player/block summary\n"
            "  seed [n]                              query or regenerate with seed n\n"
            "  get <x> <y> <z>                       print block id + name\n"
            "  set <x> <y> <z> <block>               set block (id or name)\n"
            "  raycast <ox> <oy> <oz> <dx> <dy> <dz> [maxdist]\n"
            "  break <ox> <oy> <oz> <dx> <dy> <dz>   instant left-click break\n"
            "  hold <ox> <oy> <oz> <dx> <dy> <dz>    hold-to-break aim input\n"
            "  release                               stop hold-to-break\n"
            "  place <ox> <oy> <oz> <dx> <dy> <dz>   right-click place/use\n"
            "  spawn                                 spawn demo showcase bodies\n"
            "  pos                                   print player position/stats\n"
            "  teleport <x> <y> <z>                  move player (camera/head pos)\n"
            "  collide                               resolve player-voxel collision\n"
            "  mode <survival|creative|adventure|spectator>\n");
}

static int pw_cmd_get (potatoworld_state_t *sim, int argc, char **argv) {
    int x, y, z;
    if (!pw_parse_vec3_ints (argv, argc, 1, &x, &y, &z)) {
        fprintf (stderr, "potatoworld: get: usage: get <x> <y> <z>\n");
        return -1;
    }
    int bid = world_get (&sim->world, x, y, z);
    const block_type *bt = block_type_get (bid);
    printf ("potatoworld: block (%d,%d,%d) = %d (%s)\n", x, y, z, bid,
            (bt && bt->name) ? bt->name : "?");
    return 0;
}

static int pw_cmd_set (potatoworld_state_t *sim, int argc, char **argv) {
    int x, y, z, bid;
    if (!pw_parse_vec3_ints (argv, argc, 1, &x, &y, &z) || argc < 5) {
        fprintf (stderr, "potatoworld: set: usage: set <x> <y> <z> <block>\n");
        return -1;
    }
    bid = pw_parse_block (argv [4]);
    if (bid < 0) {
        fprintf (stderr, "potatoworld: set: unknown block '%s'\n", argv [4]);
        return -1;
    }
    world_set (&sim->world, x, y, z, bid);
    printf ("potatoworld: set (%d,%d,%d) = %d\n", x, y, z, bid);
    return 0;
}

static int pw_cmd_raycast (potatoworld_state_t *sim, int argc, char **argv) {
    float ox, oy, oz, dx, dy, dz;
    if (!pw_parse_ray (argv, argc, 1, &ox, &oy, &oz, &dx, &dy, &dz)) {
        fprintf (stderr, "potatoworld: raycast: usage: raycast <ox> <oy> <oz> <dx> <dy> <dz> [maxdist]\n");
        return -1;
    }
    float maxdist = BREAK_MAX_DISTANCE;
    if (argc >= 8) {
        if (!pw_parse_float (argv [7], &maxdist) || maxdist <= 0.0f) {
            fprintf (stderr, "potatoworld: raycast: bad maxdist\n");
            return -1;
        }
    }
    raycast_result r = raycast_voxel (&sim->world, ox, oy, oz, dx, dy, dz, maxdist);
    if (!r.hit) {
        printf ("potatoworld: raycast miss\n");
        return 0;
    }
    printf ("potatoworld: raycast hit (%d,%d,%d) normal (%d,%d,%d) dist=%.3f\n",
            r.block_x, r.block_y, r.block_z, r.normal_x, r.normal_y, r.normal_z,
            (double) r.distance);
    return 0;
}

static int pw_cmd_hold (potatoworld_state_t *sim, int argc, char **argv) {
    float ox, oy, oz, dx, dy, dz;
    if (!pw_parse_ray (argv, argc, 1, &ox, &oy, &oz, &dx, &dy, &dz)) {
        fprintf (stderr, "potatoworld: hold: usage: hold <ox> <oy> <oz> <dx> <dy> <dz>\n");
        return -1;
    }
    potatoworld_set_break_input (sim, true, ox, oy, oz, dx, dy, dz);
    printf ("potatoworld: hold started\n");
    return 0;
}

static int pw_cmd_place (potatoworld_state_t *sim, int argc, char **argv) {
    float ox, oy, oz, dx, dy, dz;
    if (!pw_parse_ray (argv, argc, 1, &ox, &oy, &oz, &dx, &dy, &dz)) {
        fprintf (stderr, "potatoworld: place: usage: place <ox> <oy> <oz> <dx> <dy> <dz>\n");
        return -1;
    }
    potatoworld_on_right_click (sim, ox, oy, oz, dx, dy, dz);
    printf ("potatoworld: placed\n");
    return 0;
}

static int pw_cmd_mode (potatoworld_state_t *sim, int argc, char **argv) {
    if (argc < 2) {
        fprintf (stderr, "potatoworld: mode: usage: mode <survival|creative|adventure|spectator>\n");
        return -1;
    }
    game_mode_t mode;
    if (pw_name_is (argv [1], "survival") || pw_name_is (argv [1], "0")) {
        mode = GAME_MODE_SURVIVAL;
    } else if (pw_name_is (argv [1], "creative") || pw_name_is (argv [1], "1")) {
        mode = GAME_MODE_CREATIVE;
    } else if (pw_name_is (argv [1], "adventure") || pw_name_is (argv [1], "2")) {
        mode = GAME_MODE_ADVENTURE;
    } else if (pw_name_is (argv [1], "spectator") || pw_name_is (argv [1], "3")) {
        mode = GAME_MODE_SPECTATOR;
    } else {
        fprintf (stderr, "potatoworld: mode: unknown mode '%s'\n", argv [1]);
        return -1;
    }
    player_set_game_mode (&sim->player, mode);
    printf ("potatoworld: mode=%d\n", (int) mode);
    return 0;
}

static int potatoworld_ecosystem_command (void *eco_state, int argc, char **argv) {
    if (!eco_state) {
        return -1;
    }
    potatoworld_ecosystem_state_t *state = (potatoworld_ecosystem_state_t *) eco_state;
    if (argc < 1 || !argv || !argv [0]) {
        fprintf (stderr, "potatoworld: missing command (try help)\n");
        return -1;
    }
    if (pw_name_is (argv [0], "help")) {
        pw_print_help ();
        return 0;
    }

    potatoworld_state_t *sim = pw_sim (state);
    if (!sim) {
        fprintf (stderr, "potatoworld: module '%s' is not attached to this world\n",
                 POTATOWORLD_SIM_MODULE_NAME);
        return -1;
    }

    if (pw_name_is (argv [0], "enter")) {
        if (potatoworld_view_enter (sim) == 0) {
            printf ("potatoworld: first-person view active "
                    "(click viewport to lock mouse; WASD move, Space jump, "
                    "Shift sprint, LMB hold break, RMB place, 1-8 hotbar "
                    "with Ecosystem keybinds via 9-menu option 7)\n");
            printf ("potatoworld: exit with 'potatoworld exit' in the debug terminal\n");
            return 0;
        }
        fprintf (stderr, "potatoworld: enter failed\n");
        return -1;
    }
    if (pw_name_is (argv [0], "exit")) {
        if (potatoworld_view_exit (sim) == 0) {
            printf ("potatoworld: first-person view exited (sandbox camera restored)\n");
            return 0;
        }
        fprintf (stderr, "potatoworld: exit failed\n");
        return -1;
    }
    if (pw_name_is (argv [0], "status")) {
        printf ("potatoworld: view=%s player=(%.3f,%.3f,%.3f) ground=%d progress=%.2f selected=%d hotbar=%d\n",
                sim->view_active ? "active" : "inactive",
                (double) sim->player.position.x, (double) sim->player.position.y,
                (double) sim->player.position.z, sim->player.on_ground ? 1 : 0,
                (double) (sim->break_entry_count > 0 ? sim->break_entries[0].progress : 0.0f),
                sim->selected_block, sim->player.inventory.selected_hotbar_slot);
        return 0;
    }
    if (pw_name_is (argv [0], "info")) {
        int bid = sim->selected_block;
        const block_type *bt = block_type_get (bid);
        printf ("potatoworld: seed=%d size=%dx%dx%d blocks=%d player=(%.3f,%.3f,%.3f) "
                "ground=%d health=%.1f hunger=%.1f mode=%d selected=%d(%s) breaks=%d bodies=%d\n",
                state->seed, WORLD_CHUNKS_X * CHUNK_SIZE, WORLD_CHUNKS_Y * CHUNK_SIZE,
                WORLD_CHUNKS_Z * CHUNK_SIZE, block_type_count (),
                (double) sim->player.position.x, (double) sim->player.position.y,
                (double) sim->player.position.z, sim->player.on_ground ? 1 : 0,
                (double) sim->player.stats.health, (double) sim->player.stats.hunger,
                (int) sim->player.stats.game_mode, bid, (bt && bt->name) ? bt->name : "?",
                sim->break_entry_count,
                state->world ? ((physics_world *) state->world)->body_count : 0);
        return 0;
    }
    if (pw_name_is (argv [0], "seed")) {
        if (argc == 1) {
            printf ("potatoworld: seed=%d\n", state->seed);
            return 0;
        }
        if (argc != 2) {
            fprintf (stderr, "potatoworld: seed: usage: seed [n]\n");
            return -1;
        }
        int seed = 0;
        if (!pw_parse_int (argv [1], &seed)) {
            fprintf (stderr, "potatoworld: seed: invalid integer '%s'\n", argv [1]);
            return -1;
        }
        potatoworld_regen (sim, seed);
        state->seed = seed;
        printf ("potatoworld: regenerated seed=%d\n", seed);
        return 0;
    }
    if (pw_name_is (argv [0], "get")) {
        return pw_cmd_get (sim, argc, argv);
    }
    if (pw_name_is (argv [0], "set")) {
        return pw_cmd_set (sim, argc, argv);
    }
    if (pw_name_is (argv [0], "raycast")) {
        return pw_cmd_raycast (sim, argc, argv);
    }
    if (pw_name_is (argv [0], "break")) {
        float ox, oy, oz, dx, dy, dz;
        if (!pw_parse_ray (argv, argc, 1, &ox, &oy, &oz, &dx, &dy, &dz)) {
            fprintf (stderr, "potatoworld: break: usage: break <ox> <oy> <oz> <dx> <dy> <dz>\n");
            return -1;
        }
        potatoworld_on_left_click (sim, ox, oy, oz, dx, dy, dz);
        printf ("potatoworld: break applied\n");
        return 0;
    }
    if (pw_name_is (argv [0], "hold")) {
        return pw_cmd_hold (sim, argc, argv);
    }
    if (pw_name_is (argv [0], "release")) {
        potatoworld_set_break_input (sim, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        printf ("potatoworld: hold released\n");
        return 0;
    }
    if (pw_name_is (argv [0], "place")) {
        return pw_cmd_place (sim, argc, argv);
    }
    if (pw_name_is (argv [0], "spawn")) {
        int n = potatoworld_spawn_demo_bodies (sim, (physics_world *) state->world);
        printf ("potatoworld: spawned %d demo bodies\n", n);
        return (n > 0) ? 0 : -1;
    }
    if (pw_name_is (argv [0], "pos")) {
        printf ("potatoworld: player pos=(%.3f,%.3f,%.3f) vel=(%.3f,%.3f,%.3f) ground=%d "
                "health=%.1f/%.1f hunger=%.1f/%.1f mode=%d dead=%d\n",
                (double) sim->player.position.x, (double) sim->player.position.y,
                (double) sim->player.position.z,
                (double) sim->player.horizontal_velocity.x,
                (double) sim->player.vertical_velocity,
                (double) sim->player.horizontal_velocity.z,
                sim->player.on_ground ? 1 : 0,
                (double) sim->player.stats.health, (double) sim->player.stats.max_health,
                (double) sim->player.stats.hunger, (double) sim->player.stats.max_hunger,
                (int) sim->player.stats.game_mode, sim->player.stats.is_dead ? 1 : 0);
        return 0;
    }
    if (pw_name_is (argv [0], "teleport")) {
        float x, y, z;
        if (argc < 4 || !pw_parse_float (argv [1], &x) ||
            !pw_parse_float (argv [2], &y) || !pw_parse_float (argv [3], &z)) {
            fprintf (stderr, "potatoworld: teleport: usage: teleport <x> <y> <z>\n");
            return -1;
        }
        sim->player.position = (vector3) {x, y, z};
        sim->player.vertical_velocity = 0.0f;
        sim->player.horizontal_velocity = vector3_zero ();
        potatoworld_sync_player_eye (sim);
        printf ("potatoworld: teleported to (%.3f,%.3f,%.3f)\n",
                (double) x, (double) y, (double) z);
        return 0;
    }
    if (pw_name_is (argv [0], "collide")) {
        bool grounded = potatoworld_collide_player (sim);
        printf ("potatoworld: collide grounded=%d pos=(%.3f,%.3f,%.3f)\n",
                grounded ? 1 : 0, (double) sim->player.position.x,
                (double) sim->player.position.y, (double) sim->player.position.z);
        return 0;
    }
    if (pw_name_is (argv [0], "mode")) {
        return pw_cmd_mode (sim, argc, argv);
    }

    fprintf (stderr, "potatoworld: unknown command '%s' (try help)\n", argv [0]);
    return -1;
}

/* ------------------------------------------------------------------ */
/* Ecosystem descriptor                                                */
/* ------------------------------------------------------------------ */

MPE_USED const mpe_ecosystem_desc_t mpe_ecosystem_desc = {
    .abi = MPE_ECOSYSTEM_ABI,
    .name = "potatoworld",
    .version = "1.0",
    .author = "PotatoWorld",
    .description = "PotatoWorld voxel world ecosystem: headless world/player core plus "
                   "potatoworld-sim tick module (falling, hold-to-break, rigidbody-voxel collision) "
                   "and first-person view hooks (enter/exit)",
    /* PHYSICS-TRUTH: core still uses libm and is not routed through det_math.h. */
    .deterministic = false,
    .attach = potatoworld_ecosystem_attach,
    .detach = potatoworld_ecosystem_detach,
    .pre_step = NULL,  /* module pre_step handles gameplay in physics_world_step */
    .post_step = NULL, /* module post_step handles rigidbody-voxel collision */
    .config_get = potatoworld_ecosystem_config_get,
    .config_set = potatoworld_ecosystem_config_set,
    .command = potatoworld_ecosystem_command,
};
