#ifndef MPE_PHYSICS_WORLD_INTERNAL_H
#define MPE_PHYSICS_WORLD_INTERNAL_H

#include "physics_world.h"

/* Internal cross-TU interface between physics_world.c (step pipeline,
 * mount/body management) and physics_world_parallel.c (deterministic
 * thread pool + parallel island/integrate/ccd/narrowphase ranges),
 * split out 2026-12-21 (god-file slice 2, after the hull slice).
 * Not public API: embedders must only use physics_world.h. */

float mpe_step_resolve (physics_world *world, collision_data *m, float dt, bool friction_only, int iter,
                        const mpe_config_t *cfg);
int physics_world_ensure_manifold_capacity (physics_world *world, int needed);
void physics_world_prepare_detected_pair (physics_world *world, int index_a, int index_b,
                                                  float dt, const mpe_config_t *cfg,
                                                  collision_data *source, collision_data *manifold);
void physics_world_process_pair_cfg (physics_world *world, int index_a, int index_b, float dt,
                                     int *manifold_count_ptr, const mpe_config_t *cfg);

void mpe_parallel_sanitize (physics_world *world);
void mpe_parallel_ccd_sweep (physics_world *world, float dt, const mpe_config_t *cfg);
int mpe_parallel_narrowphase (physics_world *world, int pair_count, int slot_count, float dt,
                              const mpe_config_t *cfg);
void mpe_parallel_solve_sweep (physics_world *world, int manifold_count, float dt, int iter,
                               const mpe_config_t *cfg, bool friction_only);
void mpe_parallel_integrate (physics_world *world, float dt, const mpe_config_t *cfg,
                             unsigned char *joint_membership);

bool a3_sanitize_plugin_manifold (collision_data *out, const rigidbody *a, const rigidbody *b);

/* Live-world registry (physics_world_modules.c, slice 3): init/cleanup
 * in physics_world.c register through these. */
void live_world_add (physics_world *world);
bool live_world_contains (const physics_world *world);
void live_world_remove (physics_world *world);

#endif /* MPE_PHYSICS_WORLD_INTERNAL_H */
