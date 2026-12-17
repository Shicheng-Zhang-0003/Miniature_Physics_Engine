/* PotatoWorld simulation tick module ("potatoworld-sim").
 * Pre-step: falling-block accumulator, survival player tick, hold-to-break.
 * Post-step: rigidbody-voxel collision after the engine integrates poses.
 * State is the per-world potatoworld_state_t allocated by attach. */

#ifndef potatoworld_sim_h
#define potatoworld_sim_h

#include "core/mpe_module.h"
#include "core/potatoworld.h"

#define POTATOWORLD_SIM_MODULE_NAME "potatoworld-sim"

/* Exported by the module translation unit (also linked into the ecosystem
 * bundle; loader ecosystem-descriptor precedence handles the bundle). */
extern const mpe_module_desc_t mpe_module_desc;

/* Resolve the attached module's potatoworld_state_t for `world`, or NULL if
 * the module is not attached to that world. */
potatoworld_state_t *potatoworld_sim_state (mpe_world_t *world);

#endif
