#include "small_engine.h"
#include "mpe_platform.h"
#include "../config/mpe_config.h"
#include "../physics/constraint.h"
#include <string.h>
#include <math.h>

static float clampf (float v, float lo, float hi) {return v < lo ? lo : (v > hi ? hi : v);}

bool mpe_small_engine_init (mpe_small_engine *e, const mpe_config_t *cfg) {
    if (!e) { return false; }
    memset (e, 0, sizeof (*e));
    if (cfg) { e -> config = *cfg; }       /* value copy; never borrow caller */
    else { mpe_config_ensure_ready (); e -> config = g_cfg; }
    physics_world_init (&e -> world);
    constraint_pool_init (&e -> world);
    physics_world_set_config (&e -> world, &e -> config); /* owned member */
    e -> accumulator = 0.0f;
    e -> last_frame_dt = 0.0f;
    e -> last_alpha = 0.0f;
    e -> last_steps = 0;
    e -> initialized = true;
    return true;
}
void mpe_small_engine_destroy (mpe_small_engine *e) {
    if (!e || !e -> initialized) { return; }
    physics_world_cleanup (&e -> world);
    memset (e, 0, sizeof (*e));
}
bool mpe_small_engine_set_config (mpe_small_engine *e, const mpe_config_t *cfg) {
    if (!e || !e -> initialized || !cfg) { return false; }
    e -> config = *cfg; /* copy; caller can immediately mutate/free source */
    physics_world_set_config (&e -> world, &e -> config);
    return true;
}
mpe_config_t mpe_small_engine_get_config (const mpe_small_engine *e) {return e ? e -> config : (mpe_config_t){0};}

int mpe_small_engine_add_sphere (mpe_small_engine *e, float radius, float mass, vector3 position) {
    return (e && e -> initialized) ? physics_world_add_sphere (&e -> world, radius, mass, position) : -1;
}
int mpe_small_engine_add_cube (mpe_small_engine *e, vector3 half_extensions, float mass, vector3 position) {
    return (e && e -> initialized) ? physics_world_add_cube (&e -> world, position, half_extensions, mass) : -1;
}
int mpe_small_engine_add_cylinder (mpe_small_engine *e, float radius, float half_length, float mass, vector3 position) {
    return (e && e -> initialized) ? physics_world_add_cylinder (&e -> world, radius, half_length, mass, position) : -1;
}

float mpe_small_engine_advance (mpe_small_engine *e, float frame_dt, float fixed_dt, float max_frame_dt, int max_steps) {
    if (!e || !e -> initialized) { return 0.0f; }
    if (!isfinite (frame_dt) || !isfinite (fixed_dt) || !(fixed_dt > 0.0f)) { return clampf (e -> accumulator / (fixed_dt > 0 ? fixed_dt : 1),0,1); }
    if (!isfinite (max_frame_dt) || max_frame_dt < 0.0f) { max_frame_dt = 0.0f; }
    if (max_frame_dt == 0.0f) { max_frame_dt = fixed_dt; }
    if (max_steps <= 0) { max_steps = 8; }
    if (frame_dt < 0.0f) { return e -> accumulator / fixed_dt; }
    frame_dt = clampf (frame_dt, 0.0f, max_frame_dt);
    e -> last_frame_dt = frame_dt;
    e -> accumulator += frame_dt;
    int steps = 0;
    while (e -> accumulator >= fixed_dt && steps < max_steps) {
        physics_world_step (&e -> world, fixed_dt);
        e -> accumulator -= fixed_dt;
        steps++;
    }
    /* Spiral-of-death guard: on cap, discard excess carry. */
    if (steps >= max_steps && e -> accumulator >= fixed_dt) {
        e -> accumulator = fmodf (e -> accumulator, fixed_dt);
    }
    float alpha = e -> accumulator / fixed_dt;
    if (!(alpha >= 0.0f) || !isfinite (alpha)) { alpha = 0.0f; e -> accumulator = 0.0f; }
    if (alpha >= 1.0f) { alpha = 0.999999f; }
    e -> last_alpha = alpha;
    e -> last_steps = steps;
    return alpha;
}
void mpe_small_engine_last_advance_info (const mpe_small_engine *e, float *alpha_out, int *steps_out) {
    if (alpha_out) { *alpha_out = (e && e -> initialized) ? e -> last_alpha : 0.0f; }
    if (steps_out) { *steps_out = (e && e -> initialized) ? e -> last_steps : 0; }
}
bool mpe_small_engine_body_snapshot (const mpe_small_engine *e, uint32_t object_id,
                                     vector3 *position, vector3 *velocity, vector4 *orientation) {
    if (!e || !e -> initialized) { return false; }
    /* physics_world_body_by_id takes mutable; this query uses a scan (const). */
    for (int i = 0; i < e -> world.body_count; i++) {
        const rigidbody *b = &e -> world.bodies [i];
        if (b -> object_id == object_id) {
            if (position) { *position = b -> position; }
            if (velocity) { *velocity = b -> velocity; }
            if (orientation) { *orientation = b -> orientation; }
            return true;
        }
    } return false;
}
int mpe_small_engine_body_count (const mpe_small_engine *e) {return (e && e -> initialized) ? e -> world.body_count : 0;}
