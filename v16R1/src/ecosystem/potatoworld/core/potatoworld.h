/* v10S — PotatoWorld gameplay core (headless port)
 * World generation, block interaction, player/world collision and the
 * rigidbody-voxel bridge. World/player/break state lives in an explicit
 * per-world potatoworld_state_t — no process-global player or camera/GL/GTK
 * coupling. Legacy block/item registries and the terrain-noise scratch table
 * remain static (see readme.md caveats). Additive layer: no engine physics
 * code modified. */

#ifndef potatoworld_h
#define potatoworld_h

#include <stdbool.h>
#include "core/world.h"
#include "core/raycast.h"
#include "core/player.h"

/* Minecraft player dimensions: 0.6 wide, 1.8 tall, eye 1.62 */
#define PLAYER_WIDTH 0.6f
#define PLAYER_HEIGHT 1.8f
#define PLAYER_EYE_HEIGHT 1.62f
#define PLAYER_HALF_W (PLAYER_WIDTH * 0.5f)
#define PLAYER_HALF_H (PLAYER_HEIGHT * 0.5f)
#define STEP_HEIGHT 0.6f
#define BREAK_MAX_DISTANCE 8.0f
/* Sentinel for "no targeted break block" (last_break_* state). */
#define BREAK_NONE 1000000

/* Default seed used when a module attaches without an explicit seed. */
#define POTATOWORLD_DEFAULT_SEED 1337
#define POTATOWORLD_BREAK_MAX 1024

struct physics_world;

typedef struct {
    int x, y, z;
    float progress;
} potatoworld_break_entry_t;

/* Per-world simulation state. About 1 MiB because game_world embeds the full
 * 128x64x128 voxel grid; allocate on the heap (calloc or potatoworld_create),
 * never on the stack. The renderer reads world/player/break state through
 * this struct or the accessors below. */
typedef struct {
    game_world world;
    player_t player;
    int selected_block;
    int block_type_count;

    potatoworld_break_entry_t break_entries[POTATOWORLD_BREAK_MAX];
    int break_entry_count;
    int last_break_x, last_break_y, last_break_z;

    /* Hold-to-break input stored for the tick module pre_step hook. */
    bool break_holding;
    float break_ox, break_oy, break_oz;
    float break_dx, break_dy, break_dz;

    float fall_accum;
    int spawn_x, spawn_y, spawn_z;

    /* First-person engine-view state (render/potatoworld_view.c). Kept in
     * the portable state so headless tests can enter/exit the view without
     * GL; the camera snapshot lets the engine restore its sandbox view. */
    bool view_active;
    bool view_camera_saved;
    float view_saved_position[3];
    float view_saved_yaw;
    float view_saved_pitch;
    bool view_break_held;
    bool view_pointer_locked;   /* was the pointer locked at the previous tick */
    unsigned int render_generation; /* distinguishes reallocated states in the GL cache */
} potatoworld_state_t;

/* Allocate/free a heap state (convenience wrapper around init/shutdown). */
potatoworld_state_t *potatoworld_create (int seed);
void potatoworld_destroy (potatoworld_state_t *state);

/* Initialise the state in place: registries, terrain, safe spawn, player. */
void potatoworld_init (potatoworld_state_t *state, int seed);
void potatoworld_shutdown (potatoworld_state_t *state);
void potatoworld_regen (potatoworld_state_t *state, int seed);

/* Per-tick gameplay: falling accumulator, player survival tick, hold-to-break.
 * Called from the module's pre_step hook. */
void potatoworld_update (potatoworld_state_t *state, float dt);

void potatoworld_on_left_click (potatoworld_state_t *state,
                                float cam_x, float cam_y, float cam_z,
                                float dir_x, float dir_y, float dir_z);
void potatoworld_on_right_click (potatoworld_state_t *state,
                                 float cam_x, float cam_y, float cam_z,
                                 float dir_x, float dir_y, float dir_z);
void potatoworld_scroll_block (potatoworld_state_t *state, int direction);

/* Hold-to-break tick: call every physics frame while left held. */
void potatoworld_tick_break (potatoworld_state_t *state, float dt,
                             float cam_x, float cam_y, float cam_z,
                             float dir_x, float dir_y, float dir_z,
                             bool is_holding);
/* Store aim/hold input consumed by potatoworld_update() each tick. */
void potatoworld_set_break_input (potatoworld_state_t *state, bool holding,
                                  float cam_x, float cam_y, float cam_z,
                                  float dir_x, float dir_y, float dir_z);
void potatoworld_tick_falling (potatoworld_state_t *state);

/* Player-world collision: AABB (0.6x1.8) player against voxel grid.
 * Modifies cam_x/y/z in place. Returns true if grounded. */
bool potatoworld_player_collide (potatoworld_state_t *state,
                                 float *cam_x, float *cam_y, float *cam_z,
                                 float *vert_vel, float *horiz_vx, float *horiz_vz);

/* State-based wrapper using state->player.position / velocities. Also syncs
 * on_ground and eye_position. */
bool potatoworld_collide_player (potatoworld_state_t *state);

/* Move the player with step-up support (one displacement step). Call before
 * potatoworld_player_collide(). forward_x/forward_z is the movement direction
 * (normalised by the caller); distance is blocks to travel this call (the
 * caller passes speed * dt, matching the original game loop). */
void potatoworld_move_player (potatoworld_state_t *state,
                              float *cam_x, float *cam_y, float *cam_z,
                              float forward_x, float forward_z, float distance);

/* Keep the derived eye_position in sync with player.position. */
void potatoworld_sync_player_eye (potatoworld_state_t *state);

/* Rigidbody-voxel collision: push dynamic sphere/cube rigidbodies out of
 * solid blocks. Other MPE body types (composite/hull/cylinder/custom) are
 * left untouched for their owning modules. Iterates phys->bodies /
 * phys->body_count (the MFS ecosystem precedent; MPE publishes no body
 * iterator and the primary engine stays untouched). */
void potatoworld_rigidbody_voxel_collide (potatoworld_state_t *state,
                                          struct physics_world *phys);

/* Spawn the four old v10S showcase bodies (sphere + 3 cubes) at the spawn
 * area. Returns the number spawned (0..4). */
int potatoworld_spawn_demo_bodies (potatoworld_state_t *state,
                                   struct physics_world *phys);

/* Break progress for a block: -1 when not being broken, otherwise 0..1. */
float potatoworld_get_break_progress (const potatoworld_state_t *state,
                                      int x, int y, int z);

#endif
