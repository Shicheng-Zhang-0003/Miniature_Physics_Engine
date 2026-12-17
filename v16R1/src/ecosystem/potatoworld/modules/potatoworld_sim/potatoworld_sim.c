/* PotatoWorld simulation tick module ("potatoworld-sim") — MPI ABI 2.
 *
 * Determinism: marked NON-deterministic. The core is still ported from the
 * v10S standalone layer and uses libm floorf/fabsf/sqrtf/fminf/fmaxf; it has
 * not been routed through core/det_math.h yet. Same machine + same libm is
 * stable, but the module makes no cross-libm bit-identical claim.
 *
 * Hook placement in physics_world_step:
 *  - pre_step  fires before integration: gameplay survival/falling/break.
 *  - post_step fires after pose integration + boundary/depenetration:
 *              OBB/sphere rigidbody-voxel collision (mirrors the old
 *              simulation.c call site right after position integration).
 *
 * Both hooks are gated on the first-person view being active. The voxel
 * terrain shares the primary world's coordinates with the sandbox scene,
 * so stepping the gameplay update or the rigidbody-voxel collision while
 * the view is inactive made the (unrendered) terrain collide with sandbox
 * bodies — invisible walls that could trap spheres/cubes inside blocks.
 * Attach alone must be inert: determinism and sandbox physics are then
 * exactly as if the module were absent until `potatoworld enter`.
 */

#include "modules/potatoworld_sim/potatoworld_sim.h"
#include "core/physics_world.h"
#include <stddef.h>

static int potatoworld_sim_attach (mpe_world_t *world, void **mod_state) {
    (void) world;
    if (!mod_state) {
        return -1;
    }
    potatoworld_state_t *state = potatoworld_create (POTATOWORLD_DEFAULT_SEED);
    if (!state) {
        return -1;
    }
    *mod_state = state;
    return 0;
}

static void potatoworld_sim_detach (mpe_world_t *world, void *mod_state) {
    (void) world;
    potatoworld_destroy ((potatoworld_state_t *) mod_state);
}

static void potatoworld_sim_pre_step (mpe_world_t *world, float dt, void *mod_state) {
    (void) world;
    if (!mod_state) {
        return;
    }
    /* Inert until the first-person view owns the world (see header). */
    potatoworld_state_t *state = (potatoworld_state_t *) mod_state;
    if (!state->view_active) {
        return;
    }
    potatoworld_update (state, dt);
}

static void potatoworld_sim_post_step (mpe_world_t *world, float dt, void *mod_state) {
    (void) dt;
    if (!world || !mod_state) {
        return;
    }
    potatoworld_state_t *state = (potatoworld_state_t *) mod_state;
    if (!state->view_active) {
        return;
    }
    potatoworld_rigidbody_voxel_collide (state, (physics_world *) world);
}

potatoworld_state_t *potatoworld_sim_state (mpe_world_t *world) {
    if (!world) {
        return NULL;
    }
    void *live = NULL;
    if (!physics_world_module_live_state ((physics_world *) world, &mpe_module_desc, &live)) {
        return NULL;
    }
    return (potatoworld_state_t *) live;
}

const mpe_module_desc_t mpe_module_desc = {
    .abi = MPE_MODULE_ABI,
    .name = POTATOWORLD_SIM_MODULE_NAME,
    .version = "1.0",
    .kind = "generic",
    .deterministic = false,
    .attach = potatoworld_sim_attach,
    .detach = potatoworld_sim_detach,
    .pre_step = potatoworld_sim_pre_step,
    .post_step = potatoworld_sim_post_step,
    .stage_detach = 0, /* tick-only module: no foreign broadphase/solver state */
};
