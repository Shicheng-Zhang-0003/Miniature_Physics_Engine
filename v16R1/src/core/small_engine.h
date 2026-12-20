/* small_engine.h — proper-small-engine embedding wrapper.
 *
 * Per-instance owned config (copied by value, never borrowed), explicit
 * world lifecycle, shape spawn, fixed-step accumulator with spiral cap,
 * render interpolation alpha, and query APIs.
 *
 * No renderer, scene prefab, asset, scripting or MFS hooks here.
 */
#ifndef small_engine_h
#define small_engine_h
#include <stdbool.h>
#include "physics_world.h"

typedef struct {
    physics_world world;
    mpe_config_t config;      /* owned copy; set_config COPIES it into the world (2026-12-20 by-value bind) */
    float accumulator;        /* unsimulated time carry */
    float last_frame_dt;      /* last advance frame dt (clamped) */
    float last_alpha;         /* alpha returned by last advance */
    int last_steps;           /* fixed steps taken by last advance */
    bool initialized;
} mpe_small_engine;

bool mpe_small_engine_init (mpe_small_engine *e, const mpe_config_t *cfg); /* NULL cfg = defaults */
void mpe_small_engine_destroy (mpe_small_engine *e);

/* Replace world config by VALUE; no caller pointer retention. */
bool mpe_small_engine_set_config (mpe_small_engine *e, const mpe_config_t *cfg);
mpe_config_t mpe_small_engine_get_config (const mpe_small_engine *e); /* copy out */

int mpe_small_engine_add_sphere (mpe_small_engine *e, float radius, float mass, vector3 position);
int mpe_small_engine_add_cube (mpe_small_engine *e, vector3 half_extents, float mass, vector3 position);
int mpe_small_engine_add_cylinder (mpe_small_engine *e, float radius, float half_length, float mass, vector3 position);

/* Advance real time. Fixed `fixed_dt` steps are accumulated; `max_steps`
 * caps work per frame (<=0 uses default 8). `frame_dt` is clamped to
 * [0, max_frame_dt]; invalid dt leaves accumulator/state unchanged.
 * Returns interpolation alpha in [0,1) = accumulator/fixed_dt. */
float mpe_small_engine_advance (mpe_small_engine *e, float frame_dt, float fixed_dt, float max_frame_dt, int max_steps);
/* Alpha returned by last advance + number of fixed steps taken. */
void mpe_small_engine_last_advance_info (const mpe_small_engine *e, float *alpha_out, int *steps_out);

bool mpe_small_engine_body_snapshot (const mpe_small_engine *e, uint32_t object_id,
                                     vector3 *position, vector3 *velocity, vector4 *orientation);
int mpe_small_engine_body_count (const mpe_small_engine *e);

#endif /* small_engine_h */
