/* PotatoWorld block renderer — engine-side GL bridge.
 *
 * The headless simulation owns no GL handles. This render layer keeps a
 * mesh cache keyed by chunk index, rebuilds a chunk when its dirty flag is
 * set, and draws with the passed camera matrices. It is called from the
 * bundle's mpe_ecosystem_render hook with the engine GL context current. */

#ifndef block_render_h
#define block_render_h

#include "core/potatoworld.h"

void block_render_init (void);
void block_render_cleanup (void);

/* projection_flat/view_flat are column-major 4x4 arrays (as the engine
 * emits). camera_position/camera_forward are world-space. */
void block_render_world (const potatoworld_state_t *state,
                         const float *projection_flat,
                         const float *view_flat,
                         const float *camera_position,
                         const float *camera_forward);

#endif
