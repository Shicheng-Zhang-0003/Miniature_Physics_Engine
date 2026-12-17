/* PotatoWorld first-person view — engine camera/input bridge.
 *
 * The headless core owns the player and voxel world. This layer maps the
 * engine's camera and input onto that player and publishes the optional
 * `mpe_ecosystem_view_hooks` interface the engine resolves at attach time.
 * GL lives in render/block_render.c; this file is safe to compile into the
 * bundle even when no GL context exists (it is only called from the GTK
 * render/tick paths). */

#ifndef potatoworld_view_h
#define potatoworld_view_h

#include "core/mpe_module.h"
#include "core/potatoworld.h"

/* Enter/exit the first-person view. Enter snapshots the engine camera and
 * places it at the player's eye; exit restores the snapshot. Both are
 * idempotent and return 0 on success. */
int potatoworld_view_enter (potatoworld_state_t *state);
int potatoworld_view_exit (potatoworld_state_t *state);

/* Optional engine view hooks (exported as mpe_ecosystem_view_hooks). */
bool potatoworld_view_tick (mpe_world_t *world, float dt, void *eco_state);
void potatoworld_view_render (mpe_world_t *world, const float *projection,
                              const float *view, const float *camera_position,
                              const float *camera_forward, void *eco_state);

#endif
