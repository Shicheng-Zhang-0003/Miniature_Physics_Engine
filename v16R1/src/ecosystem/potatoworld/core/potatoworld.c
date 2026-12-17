/* v10S — PotatoWorld gameplay core implementation (headless port)
 * Minecraft-like player (0.6x1.8), hold-to-break, OBB voxel collisions.
 * Additive layer: no engine physics code modified. */

#include "core/potatoworld.h"
#include "core/block.h"
#include "core/world.h"
#include "core/raycast.h"
#include "core/player.h"
#include "core/item_registry.h"
#include "core/physics_world.h"
#include "core/rigidbody.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* BREAK_NONE sentinel lives in potatoworld.h (shared with the view bridge). */

potatoworld_state_t *potatoworld_create (int seed) {
    potatoworld_state_t *state = calloc (1, sizeof (*state));
    if (!state) {return NULL;}
    potatoworld_init (state, seed);
    return state;
}

void potatoworld_destroy (potatoworld_state_t *state) {
    if (!state) {return;}
    potatoworld_shutdown (state);
    free (state);
}

static int find_break_entry (const potatoworld_state_t *state, int x, int y, int z) {
    for (int i = 0; i < state->break_entry_count; i++) {
        if (state->break_entries [i].x == x &&
            state->break_entries [i].y == y &&
            state->break_entries [i].z == z) {return i;}
    }
    return -1;
}

static void erase_break_entry (potatoworld_state_t *state, int idx) {
    if (idx < 0 || idx >= state->break_entry_count) {return;}
    for (int i = idx; i < state->break_entry_count - 1; i++) {
        state->break_entries [i] = state->break_entries [i + 1];
    }
    state->break_entry_count--;
}

static int block_to_item (int block_id) {
    switch (block_id) {
        case BLOCK_GRASS: return ITEM_DIRT;
        case BLOCK_DIRT: return ITEM_DIRT;
        case BLOCK_STONE: return ITEM_STONE;
        case BLOCK_OAK_LOG: return ITEM_OAK_LOG;
        case BLOCK_SAND: return ITEM_SAND;
        case BLOCK_OAK_PLANKS: return ITEM_OAK_PLANKS;
        case BLOCK_COBBLESTONE: return ITEM_COBBLESTONE;
        case BLOCK_BRICKS: return ITEM_COBBLESTONE; // fallback
        case BLOCK_GLASS: return ITEM_COBBLESTONE;
        case BLOCK_OAK_LEAVES: return ITEM_OAK_SAPLING;
        case BLOCK_IRON_ORE: return ITEM_COBBLESTONE;
        case BLOCK_GOLD_ORE: return ITEM_COBBLESTONE;
        case BLOCK_DIAMOND_ORE: return ITEM_DIAMOND;
        case BLOCK_COAL_ORE: return ITEM_COAL;
        case BLOCK_GRAVEL: return ITEM_COBBLESTONE;
        case BLOCK_BEDROCK: return ITEM_STONE;
        default: {
            // try to find item whose block_id matches
            for (int i = 0; i < item_type_count (); i++) {
                const item_type *it = item_type_get (i);
                if (it && it->block_id == block_id) {return i;}
            }
            return ITEM_COBBLESTONE;
        }
    }
}

void potatoworld_sync_player_eye (potatoworld_state_t *state) {
    if (!state) {return;}
    state->player.eye_position = state->player.position;
    state->player.eye_position.y -= (PLAYER_HEIGHT - PLAYER_EYE_HEIGHT);
}

void potatoworld_init (potatoworld_state_t *state, int seed) {
    if (!state) {return;}
    /* Cache identity for the GL chunk-mesh store: a detached state can be
     * freed and a new one allocated at the same address with the same seed,
     * which must not reuse the old meshes. */
    static unsigned int init_serial = 0;
    unsigned int render_generation = ++init_serial;
    memset (state, 0, sizeof (*state));
    state->render_generation = render_generation;

    block_registry_init ();
    item_registry_init ();
    player_init (&state->player);
    state->block_type_count = block_type_count ();

    world_init (&state->world, seed);
    world_generate_terrain (&state->world);

    /* Find safe spawn height at 64,64 (same rule as the v10S game layer). */
    int spawn_x = 64, spawn_z = 64;
    int spawn_y = 20;
    for (int y = WORLD_CHUNKS_Y * CHUNK_SIZE - 1; y >= -3; y--) {
        if (world_get (&state->world, spawn_x, y, spawn_z) != BLOCK_AIR) {
            spawn_y = y + 3;
            break;
        }
    }
    state->spawn_x = spawn_x;
    state->spawn_y = spawn_y;
    state->spawn_z = spawn_z;

    state->player.position.x = (float)spawn_x + 0.5f;
    state->player.position.z = (float)spawn_z + 0.5f;
    state->player.position.y = (float)spawn_y + PLAYER_HEIGHT;
    state->player.vertical_velocity = 0.0f;
    state->player.horizontal_velocity = vector3_zero();
    potatoworld_sync_player_eye (state);

    /* sync selected block with hotbar (same rule as v10S). */
    state->selected_block = BLOCK_GRASS;
    int itm = player_get_item_in_hand (&state->player);
    const item_type *it = item_type_get (itm);
    if (it && it->placeable && it->block_id >= 0) {
        state->selected_block = it->block_id;
    }

    state->last_break_x = BREAK_NONE;
    state->last_break_y = BREAK_NONE;
    state->last_break_z = BREAK_NONE;
    state->fall_accum = 0.0f;
}

void potatoworld_shutdown (potatoworld_state_t *state) {
    if (!state) {return;}
    world_destroy (&state->world);
    state->break_entry_count = 0;
    state->break_holding = false;
}

void potatoworld_regen (potatoworld_state_t *state, int seed) {
    if (!state) {return;}
    potatoworld_shutdown (state);
    potatoworld_init (state, seed);
}

static void add_break_progress (potatoworld_state_t *state, int x, int y, int z, float amount) {
    int bid = world_get (&state->world, x, y, z);
    const block_type *bt = block_type_get (bid);
    if (!bt || bt->hardness < 0.0f) {return;}
    int idx = find_break_entry (state, x, y, z);
    if (idx >= 0) {
        state->break_entries [idx].progress += amount;
        if (state->break_entries [idx].progress >= 1.0f) {
            if (state->player.stats.game_mode != GAME_MODE_CREATIVE) {
                int item = block_to_item (bid);
                inventory_add_item (&state->player, item, 1, 0);
            }
            world_set (&state->world, x, y, z, BLOCK_AIR);
            erase_break_entry (state, idx);
            state->last_break_x = BREAK_NONE;
            state->last_break_y = BREAK_NONE;
            state->last_break_z = BREAK_NONE;
        }
    } else if (state->break_entry_count < POTATOWORLD_BREAK_MAX) {
        state->break_entries [state->break_entry_count].x = x;
        state->break_entries [state->break_entry_count].y = y;
        state->break_entries [state->break_entry_count].z = z;
        state->break_entries [state->break_entry_count].progress = amount;
        state->break_entry_count++;
    }
}

void potatoworld_update (potatoworld_state_t *state, float dt) {
    if (!state || !(dt > 0.0f)) {return;}
    potatoworld_sync_player_eye (state);

    state->fall_accum += dt;
    if (state->fall_accum > 0.2f) {
        potatoworld_tick_falling (state);
        state->fall_accum = 0.0f;
    }

    player_update (&state->player, dt);

    potatoworld_tick_break (state, dt,
                            state->break_ox, state->break_oy, state->break_oz,
                            state->break_dx, state->break_dy, state->break_dz,
                            state->break_holding);
    potatoworld_sync_player_eye (state);
}

/* ---- Minecraft-like AABB-vs-world collision ----
 * Player AABB: 0.6 wide (x/z) x 1.8 tall (y). Position is head (camera) at top.
 * Feet at y - PLAYER_HEIGHT, head at y.
 * Iterative multi-axis resolution: resolve smallest penetration per iteration,
 * recompute and repeat up to 4 times. Y resolved first for grounded stability.
 */
static bool aabb_vs_world (const potatoworld_state_t *state,
                           float *pos_x, float *pos_y, float *pos_z) {
    bool grounded = false;
    bool hit_ceiling = false;

    for (int iter = 0; iter < 4; iter++) {
        float min_x = *pos_x - PLAYER_HALF_W;
        float max_x = *pos_x + PLAYER_HALF_W;
        float min_y = *pos_y - PLAYER_HEIGHT;
        float max_y = *pos_y;
        float min_z = *pos_z - PLAYER_HALF_W;
        float max_z = *pos_z + PLAYER_HALF_W;

        int bx_min = (int) floorf (min_x);
        int bx_max = (int) floorf (max_x);
        int bz_min = (int) floorf (min_z);
        int bz_max = (int) floorf (max_z);
        int by_min = (int) floorf (min_y) - 1;
        int by_max = (int) floorf (max_y) + 1;

        float best_pen_x = 0, best_pen_y = 0, best_pen_z = 0;
        float best_overlap = 1e9f;
        int best_axis = -1;

        for (int bx = bx_min; bx <= bx_max; bx++) {
            for (int by = by_min; by <= by_max; by++) {
                for (int bz = bz_min; bz <= bz_max; bz++) {
                    int bid = world_get (&state->world, bx, by, bz);
                    const block_type *bt = block_type_get (bid);
                    if (!bt->solid) {continue;}

                    float ox_min = (float)bx;
                    float ox_max = (float)bx + 1.0f;
                    float oy_min = (float)by;
                    float oy_max = (float)by + 1.0f;
                    float oz_min = (float)bz;
                    float oz_max = (float)bz + 1.0f;

                    float overlap_x = fminf (max_x, ox_max) - fmaxf (min_x, ox_min);
                    float overlap_y = fminf (max_y, oy_max) - fmaxf (min_y, oy_min);
                    float overlap_z = fminf (max_z, oz_max) - fmaxf (min_z, oz_min);

                    if (overlap_x <= 0 || overlap_y <= 0 || overlap_z <= 0) {continue;}

                    float overlap_min = overlap_x;
                    int axis = 0;
                    if (overlap_y < overlap_min) {overlap_min = overlap_y; axis = 1;}
                    if (overlap_z < overlap_min) {overlap_min = overlap_z; axis = 2;}

                    /* Minecraft-style Y priority: if block is directly below/above
                     * feet, prefer Y. */
                    float floor_dist = fabsf (oy_max - min_y);
                    float ceil_dist = fabsf (oy_min - max_y);
                    if (axis != 1 && overlap_y < 0.6f) {
                        if (floor_dist < 0.15f || ceil_dist < 0.15f) {
                            axis = 1;
                            overlap_min = overlap_y;
                        }
                    }

                    if (overlap_min < best_overlap) {
                        best_overlap = overlap_min;
                        best_axis = axis;
                        if (axis == 0) {
                            if (*pos_x < (ox_min + ox_max) * 0.5f) best_pen_x = -overlap_x;
                            else best_pen_x = overlap_x;
                            best_pen_y = 0;
                            best_pen_z = 0;
                        } else if (axis == 1) {
                            best_pen_x = 0;
                            if (min_y < oy_min) best_pen_y = -overlap_y;
                            else best_pen_y = overlap_y;
                            best_pen_z = 0;
                            if (best_pen_y > 0) grounded = true;
                            else hit_ceiling = true;
                        } else {
                            best_pen_x = 0;
                            best_pen_y = 0;
                            if (*pos_z < (oz_min + oz_max) * 0.5f) best_pen_z = -overlap_z;
                            else best_pen_z = overlap_z;
                        }
                    }
                }
            }
        }

        if (best_axis < 0) {break;}

        if (best_axis == 0) {*pos_x += best_pen_x;}
        else if (best_axis == 1) {*pos_y += best_pen_y;}
        else {*pos_z += best_pen_z;}

        if (best_axis == 1 && best_pen_y > 0) {grounded = true;}
        if (best_axis == 1 && best_pen_y < 0) {hit_ceiling = true;}

        if (fabsf (best_pen_x) + fabsf (best_pen_y) + fabsf (best_pen_z) < 0.001f) {break;}
    }

    /* Additional floor snap: if feet within 0.05 of solid block top, snap. */
    {
        float min_y = *pos_y - PLAYER_HEIGHT;
        int bx_min = (int) floorf (*pos_x - PLAYER_HALF_W);
        int bx_max = (int) floorf (*pos_x + PLAYER_HALF_W);
        int bz_min = (int) floorf (*pos_z - PLAYER_HALF_W);
        int bz_max = (int) floorf (*pos_z + PLAYER_HALF_W);
        int by = (int) floorf (min_y - 0.02f);
        for (int bx = bx_min; bx <= bx_max; bx++) {
            for (int bz = bz_min; bz <= bz_max; bz++) {
                int bid = world_get (&state->world, bx, by, bz);
                const block_type *bt = block_type_get (bid);
                if (!bt->solid) {continue;}
                float top = (float)by + 1.0f;
                float dist = min_y - top;
                if (dist >= -0.05f && dist <= 0.05f) {
                    *pos_y = top + PLAYER_HEIGHT;
                    grounded = true;
                }
            }
        }
    }

    return grounded && !hit_ceiling;
}

static bool raycast_forward (const game_world *w,
                             float ox, float oy, float oz,
                             float dx, float dy, float dz, float max_dist,
                             int *hit_x, int *hit_y, int *hit_z) {
    raycast_result r = raycast_voxel (w, ox, oy, oz, dx, dy, dz, max_dist);
    if (r.hit) {
        *hit_x = r.block_x;
        *hit_y = r.block_y;
        *hit_z = r.block_z;
        return true;
    }
    return false;
}

static bool attempt_step_up (const potatoworld_state_t *state,
                             float *pos_x, float *pos_y, float *pos_z,
                             float move_x, float move_z) {
    float new_x = *pos_x + move_x;
    float new_z = *pos_z + move_z;

    // foot position
    float foot_y = *pos_y - PLAYER_HEIGHT + 0.15f;
    float dir_x = (move_x != 0) ? (move_x > 0 ? 1.0f : -1.0f) : 0.0f;
    float dir_z = (move_z != 0) ? (move_z > 0 ? 1.0f : -1.0f) : 0.0f;
    float len = sqrtf (dir_x * dir_x + dir_z * dir_z);
    if (len < 0.001f) {return false;}
    dir_x /= len;
    dir_z /= len;

    int hit_x, hit_y, hit_z;
    if (raycast_forward (&state->world, *pos_x, foot_y, *pos_z, dir_x, 0.0f, dir_z, 0.7f,
                         &hit_x, &hit_y, &hit_z)) {
        if (world_get (&state->world, hit_x, hit_y, hit_z) != BLOCK_AIR) {
            // check step height free: need current block+1 and +2 free
            if (world_get (&state->world, hit_x, hit_y + 1, hit_z) == BLOCK_AIR &&
                world_get (&state->world, hit_x, hit_y + 2, hit_z) == BLOCK_AIR) {
                // ensure space at new position feet+step
                int check_x = (int) floorf (new_x);
                int check_z = (int) floorf (new_z);
                int base_y = (int) floorf (*pos_y - PLAYER_HEIGHT + STEP_HEIGHT);
                if (world_get (&state->world, check_x, base_y, check_z) == BLOCK_AIR &&
                    world_get (&state->world, check_x, base_y + 1, check_z) == BLOCK_AIR) {
                    *pos_y += STEP_HEIGHT;
                    *pos_x = new_x;
                    *pos_z = new_z;
                    return true;
                }
            }
        }
    }
    return false;
}

bool potatoworld_player_collide (potatoworld_state_t *state,
                                 float *cam_x, float *cam_y, float *cam_z,
                                 float *vert_vel, float *horiz_vx, float *horiz_vz) {
    if (!state || !cam_x || !cam_y || !cam_z) {return false;}
    bool grounded = aabb_vs_world (state, cam_x, cam_y, cam_z);

    float min_y = *cam_y - PLAYER_HEIGHT;
    // world bottom safety: keep above bedrock
    if (min_y < -2.5f) {
        *cam_y = -2.5f + PLAYER_HEIGHT;
        if (vert_vel) {*vert_vel = 0.0f;}
        grounded = true;
    }
    if (*cam_x < -250.0f) {*cam_x = -250.0f; if (horiz_vx) *horiz_vx = 0;}
    if (*cam_x > 250.0f) {*cam_x = 250.0f; if (horiz_vx) *horiz_vx = 0;}
    if (*cam_z < -250.0f) {*cam_z = -250.0f; if (horiz_vz) *horiz_vz = 0;}
    if (*cam_z > 250.0f) {*cam_z = 250.0f; if (horiz_vz) *horiz_vz = 0;}

    return grounded;
}

bool potatoworld_collide_player (potatoworld_state_t *state) {
    if (!state) {return false;}
    player_t *p = &state->player;
    bool grounded = potatoworld_player_collide (
        state, &p->position.x, &p->position.y, &p->position.z,
        &p->vertical_velocity, &p->horizontal_velocity.x, &p->horizontal_velocity.z);
    p->on_ground = grounded;
    potatoworld_sync_player_eye (state);
    return grounded;
}

void potatoworld_move_player (potatoworld_state_t *state,
                              float *cam_x, float *cam_y, float *cam_z,
                              float forward_x, float forward_z, float distance) {
    if (!state || !cam_x || !cam_y || !cam_z) {return;}
    float target_x = *cam_x + forward_x * distance;
    float target_z = *cam_z + forward_z * distance;
    float dx = target_x - *cam_x;
    float dz = target_z - *cam_z;

    if (!attempt_step_up (state, cam_x, cam_y, cam_z, dx, dz)) {
        *cam_x = target_x;
        *cam_z = target_z;
    }
}

void potatoworld_on_left_click (potatoworld_state_t *state,
                                float cam_x, float cam_y, float cam_z,
                                float dir_x, float dir_y, float dir_z) {
    if (!state) {return;}
    raycast_result r = raycast_voxel (&state->world, cam_x, cam_y, cam_z,
                                      dir_x, dir_y, dir_z, BREAK_MAX_DISTANCE);
    if (!r.hit) {return;}
    int bid = world_get (&state->world, r.block_x, r.block_y, r.block_z);
    if (bid == BLOCK_AIR) {return;}
    const block_type *bt = block_type_get (bid);
    if (!bt->solid) {return;}
    if (bt->hardness == -1.0f) {return;} // bedrock
    if (bt->hardness <= 0.2f) {
        if (state->player.stats.game_mode != GAME_MODE_CREATIVE) {
            int item = block_to_item (bid);
            inventory_add_item (&state->player, item, 1, 0);
        }
        world_set (&state->world, r.block_x, r.block_y, r.block_z, BLOCK_AIR);
    }
}

void potatoworld_tick_break (potatoworld_state_t *state, float dt,
                             float cam_x, float cam_y, float cam_z,
                             float dir_x, float dir_y, float dir_z,
                             bool is_holding) {
    if (!state) {return;}
    if (!is_holding) {
        // always reset to nil after you stop pressing (as requested)
        if (state->break_entry_count > 0) {
            state->break_entry_count = 0;
            state->last_break_x = BREAK_NONE;
            state->last_break_y = BREAK_NONE;
            state->last_break_z = BREAK_NONE;
        }
        return;
    }
    raycast_result r = raycast_voxel (&state->world, cam_x, cam_y, cam_z,
                                      dir_x, dir_y, dir_z, BREAK_MAX_DISTANCE);
    if (!r.hit) {
        // looking at air — don't reset all, but clear last target timer?
        return;
    }
    int bid = world_get (&state->world, r.block_x, r.block_y, r.block_z);
    const block_type *bt = block_type_get (bid);
    if (bid == BLOCK_AIR || !bt->solid) {return;}

    // if target changed, reset old block's progress (Minecraft-like)
    if (r.block_x != state->last_break_x ||
        r.block_y != state->last_break_y ||
        r.block_z != state->last_break_z) {
        int old_idx = find_break_entry (state, state->last_break_x,
                                        state->last_break_y, state->last_break_z);
        if (old_idx >= 0) {erase_break_entry (state, old_idx);}
        state->last_break_x = r.block_x;
        state->last_break_y = r.block_y;
        state->last_break_z = r.block_z;
    }

    float break_time = bt->hardness * 1.5f; // hardness*1.5 seconds with fist
    if (bt->hardness <= 0.0f) break_time = 0.05f;
    if (break_time < 0.2f) break_time = 0.2f; // minimum hold except instant above

    if (bt->hardness == -1.0f) {return;}
    // leaves/glass handled via instant above, but also allow hold
    if (bt->hardness <= 0.2f) {
        if (state->player.stats.game_mode != GAME_MODE_CREATIVE) {
            int item = block_to_item (bid);
            inventory_add_item (&state->player, item, 1, 0);
        }
        world_set (&state->world, r.block_x, r.block_y, r.block_z, BLOCK_AIR);
        return;
    }

    float add = dt / break_time;
    add_break_progress (state, r.block_x, r.block_y, r.block_z, add);
}

void potatoworld_set_break_input (potatoworld_state_t *state, bool holding,
                                  float cam_x, float cam_y, float cam_z,
                                  float dir_x, float dir_y, float dir_z) {
    if (!state) {return;}
    state->break_holding = holding;
    state->break_ox = cam_x;
    state->break_oy = cam_y;
    state->break_oz = cam_z;
    state->break_dx = dir_x;
    state->break_dy = dir_y;
    state->break_dz = dir_z;
}

void potatoworld_tick_falling (potatoworld_state_t *state) {
    if (!state) {return;}
    world_tick_falling (&state->world);
}

float potatoworld_get_break_progress (const potatoworld_state_t *state,
                                      int x, int y, int z) {
    if (!state) {return -1.0f;}
    int idx = find_break_entry (state, x, y, z);
    if (idx >= 0) {return state->break_entries [idx].progress;}
    return -1.0f;
}

void potatoworld_on_right_click (potatoworld_state_t *state,
                                 float cam_x, float cam_y, float cam_z,
                                 float dir_x, float dir_y, float dir_z) {
    if (!state) {return;}
    player_t *player = &state->player;

    // Eating: if holding food, eat on right-click (even in air)
    {
        int hand = player_get_item_in_hand (player);
        const item_type *it = item_type_get (hand);
        if (it && it->is_food) {
            if (player->stats.hunger < player->stats.max_hunger ||
                player->stats.health < player->stats.max_health ||
                player->stats.game_mode == GAME_MODE_CREATIVE) {
                float new_hunger = player->stats.hunger + it->food_value;
                if (new_hunger > player->stats.max_hunger) new_hunger = player->stats.max_hunger;
                player->stats.hunger = new_hunger;
                player->stats.saturation += it->saturation;
                if (player->stats.saturation > player->stats.hunger) {
                    player->stats.saturation = player->stats.hunger;
                }
                player_heal (player, it->food_value * 0.5f);
                if (player->stats.game_mode != GAME_MODE_CREATIVE) {
                    int slot = player->inventory.selected_hotbar_slot;
                    item_stack_t *stk = inventory_get_slot (player, slot);
                    if (stk && stk->item_id == hand && stk->count > 0) {
                        stk->count--;
                        if (stk->count <= 0) {stk->item_id = ITEM_AIR; stk->damage = 0;}
                    } else {
                        inventory_remove_item (player, hand, 1);
                    }
                }
                // sync selected block after consume
                int nhand = player_get_item_in_hand (player);
                const item_type *nit = item_type_get (nhand);
                if (nit && nit->placeable && nit->block_id >= 0) {
                    state->selected_block = nit->block_id;
                } else if (player->stats.game_mode != GAME_MODE_CREATIVE) {
                    for (int i = 0; i < 9; i++) {
                        item_stack_t *s = inventory_get_slot (player, i);
                        const item_type *t = item_type_get (s ? s->item_id : 0);
                        if (t && t->placeable) {
                            state->selected_block = t->block_id;
                            break;
                        }
                    }
                }
                return; // don't place block when eating
            }
        }
    }
    raycast_result r = raycast_voxel (&state->world,
                                      cam_x, cam_y, cam_z,
                                      dir_x, dir_y, dir_z,
                                      8.0f);
    if (r.hit) {
        int px = r.block_x + r.normal_x;
        int py = r.block_y + r.normal_y;
        int pz = r.block_z + r.normal_z;

        float bx = (float)px + 0.5f;
        float by = (float)py + 0.5f;
        float bz = (float)pz + 0.5f;
        float dx = cam_x - bx;
        float dy = cam_y - by;
        float dz = cam_z - bz;
        if (dx * dx + dy * dy + dz * dz < 1.0f) {return;}

        // prevent placing inside player AABB
        float p_min_x = cam_x - PLAYER_HALF_W, p_max_x = cam_x + PLAYER_HALF_W;
        float p_min_y = cam_y - PLAYER_HEIGHT, p_max_y = cam_y;
        float p_min_z = cam_z - PLAYER_HALF_W, p_max_z = cam_z + PLAYER_HALF_W;
        if (px + 1 > p_min_x && px < p_max_x &&
            py + 1 > p_min_y && py < p_max_y &&
            pz + 1 > p_min_z && pz < p_max_z) {return;}

        if (py < -3) {return;}

        // check target empty
        if (world_get (&state->world, px, py, pz) != BLOCK_AIR) {return;}

        // survival: need item
        if (player->stats.game_mode != GAME_MODE_CREATIVE) {
            int slot = player->inventory.selected_hotbar_slot;
            item_stack_t *stk = inventory_get_slot (player, slot);
            const item_type *it = stk ? item_type_get (stk->item_id) : NULL;
            bool has = false;
            if (stk && stk->item_id != ITEM_AIR && stk->count > 0 && it &&
                it->block_id == state->selected_block) {has = true;}
            if (!has) {
                for (int i = 0; i < 36; i++) {
                    item_stack_t *s = inventory_get_slot (player, i);
                    if (!s) {continue;}
                    const item_type *t = item_type_get (s->item_id);
                    if (t && t->block_id == state->selected_block && s->count > 0) {
                        stk = s;
                        has = true;
                        break;
                    }
                }
            }
            if (!has) {return;}
            stk->count--;
            if (stk->count <= 0) {stk->item_id = ITEM_AIR; stk->damage = 0;}
            int hand = player_get_item_in_hand (player);
            const item_type *hit = item_type_get (hand);
            if (hit && hit->block_id >= 0) {state->selected_block = hit->block_id;}
        }

        world_set (&state->world, px, py, pz, state->selected_block);
    }
}

void potatoworld_scroll_block (potatoworld_state_t *state, int direction) {
    if (!state) {return;}
    state->selected_block += direction;
    if (state->selected_block >= state->block_type_count) {state->selected_block = 1;}
    if (state->selected_block < 1) {state->selected_block = state->block_type_count - 1;}
    if (state->selected_block == BLOCK_AIR) {
        state->selected_block = (direction > 0 ? 1 : state->block_type_count - 1);
    }
}

/* ---- Rigidbody-vs-voxel collision ----
 * Proper OBB vs voxel AABB via closest-point, not sphere approx.
 * Uses cube half_extents + cached_axes for oriented cubes.
 */
static bool obb_voxel_collide (const rigidbody *rb, int bx, int by, int bz,
                               vector3 *out_normal, float *out_pen) {
    // voxel AABB center 0.5, half 0.5
    float vox_cx = (float)bx + 0.5f;
    float vox_cy = (float)by + 0.5f;
    float vox_cz = (float)bz + 0.5f;

    if (rb->type == object_sphere) {
        float closest_x = fmaxf ((float)bx, fminf (rb->position.x, (float)bx + 1.0f));
        float closest_y = fmaxf ((float)by, fminf (rb->position.y, (float)by + 1.0f));
        float closest_z = fmaxf ((float)bz, fminf (rb->position.z, (float)bz + 1.0f));
        float dx = rb->position.x - closest_x;
        float dy = rb->position.y - closest_y;
        float dz = rb->position.z - closest_z;
        float dist_sq = dx * dx + dy * dy + dz * dz;
        float r = rb->radius;
        if (dist_sq >= r * r) {return false;}
        float dist = sqrtf (dist_sq);
        if (dist < 0.0001f) {
            // Center inside the voxel: exit through the nearest face so a
            // body that entered from the side or below is pushed back out
            // the way it came, not teleported on top of the block.
            float d_left = rb->position.x - (float) bx;
            float d_right = ((float) bx + 1.0f) - rb->position.x;
            float d_down = rb->position.y - (float) by;
            float d_up = ((float) by + 1.0f) - rb->position.y;
            float d_back = rb->position.z - (float) bz;
            float d_front = ((float) bz + 1.0f) - rb->position.z;
            float m = d_left;
            *out_normal = (vector3){-1, 0, 0};
            *out_pen = d_left + r;
            if (d_right < m) {m = d_right; *out_normal = (vector3){1, 0, 0}; *out_pen = d_right + r;}
            if (d_down < m) {m = d_down; *out_normal = (vector3){0, -1, 0}; *out_pen = d_down + r;}
            if (d_up < m) {m = d_up; *out_normal = (vector3){0, 1, 0}; *out_pen = d_up + r;}
            if (d_back < m) {m = d_back; *out_normal = (vector3){0, 0, -1}; *out_pen = d_back + r;}
            if (d_front < m) {m = d_front; *out_normal = (vector3){0, 0, 1}; *out_pen = d_front + r;}
            return true;
        }
        *out_normal = (vector3){dx / dist, dy / dist, dz / dist};
        *out_pen = r - dist;
        return true;
    } else {
        // transform voxel center into OBB local space
        vector3 rel = {vox_cx - rb->position.x, vox_cy - rb->position.y, vox_cz - rb->position.z};
        const vector3 *axes = rb->cached_axes;
        float lx = rel.x * axes[0].x + rel.y * axes[0].y + rel.z * axes[0].z;
        float ly = rel.x * axes[1].x + rel.y * axes[1].y + rel.z * axes[1].z;
        float lz = rel.x * axes[2].x + rel.y * axes[2].y + rel.z * axes[2].z;

        vector3 he = rb->half_extensions;
        float clamped_x = fmaxf (-he.x, fminf (lx, he.x));
        float clamped_y = fmaxf (-he.y, fminf (ly, he.y));
        float clamped_z = fmaxf (-he.z, fminf (lz, he.z));

        // closest point on OBB in world space
        vector3 closest_obb = {
            rb->position.x + axes[0].x * clamped_x + axes[1].x * clamped_y + axes[2].x * clamped_z,
            rb->position.y + axes[0].y * clamped_x + axes[1].y * clamped_y + axes[2].y * clamped_z,
            rb->position.z + axes[0].z * clamped_x + axes[1].z * clamped_y + axes[2].z * clamped_z
        };

        // closest point on voxel AABB to closest_obb
        float vox_closest_x = fmaxf ((float)bx, fminf (closest_obb.x, (float)bx + 1.0f));
        float vox_closest_y = fmaxf ((float)by, fminf (closest_obb.y, (float)by + 1.0f));
        float vox_closest_z = fmaxf ((float)bz, fminf (closest_obb.z, (float)bz + 1.0f));

        float dx = closest_obb.x - vox_closest_x;
        float dy = closest_obb.y - vox_closest_y;
        float dz = closest_obb.z - vox_closest_z;
        float dist_sq = dx * dx + dy * dy + dz * dz;
        if (dist_sq > 0.000001f) {return false;}

        float ddx = rb->position.x - vox_cx;
        float ddy = rb->position.y - vox_cy;
        float ddz = rb->position.z - vox_cz;

        float overlap_x = (he.x + 0.5f) - fabsf (lx);
        float overlap_y = (he.y + 0.5f) - fabsf (ly);
        float overlap_z = (he.z + 0.5f) - fabsf (lz);
        if (overlap_x < 0 || overlap_y < 0 || overlap_z < 0) {return false;}

        if (overlap_x < overlap_y && overlap_x < overlap_z) {
            float sign = (lx > 0) ? 1.0f : -1.0f;
            *out_normal = (vector3){axes[0].x * sign, axes[0].y * sign, axes[0].z * sign};
            if ((ddx * out_normal->x + ddy * out_normal->y + ddz * out_normal->z) < 0) {
                out_normal->x = -out_normal->x;
                out_normal->y = -out_normal->y;
                out_normal->z = -out_normal->z;
            }
            *out_pen = overlap_x;
        } else if (overlap_y < overlap_z) {
            float sign = (ly > 0) ? 1.0f : -1.0f;
            *out_normal = (vector3){axes[1].x * sign, axes[1].y * sign, axes[1].z * sign};
            if ((ddx * out_normal->x + ddy * out_normal->y + ddz * out_normal->z) < 0) {
                out_normal->x = -out_normal->x;
                out_normal->y = -out_normal->y;
                out_normal->z = -out_normal->z;
            }
            *out_pen = overlap_y;
        } else {
            float sign = (lz > 0) ? 1.0f : -1.0f;
            *out_normal = (vector3){axes[2].x * sign, axes[2].y * sign, axes[2].z * sign};
            if ((ddx * out_normal->x + ddy * out_normal->y + ddz * out_normal->z) < 0) {
                out_normal->x = -out_normal->x;
                out_normal->y = -out_normal->y;
                out_normal->z = -out_normal->z;
            }
            *out_pen = overlap_z;
        }
        return true;
    }
}

/* Iterative deepest-penetration resolution (mirrors the player's
 * aabb_vs_world): each iteration rescans the voxel neighbourhood from the
 * body's *current* position, resolves only the deepest contact, then
 * repeats. The previous version pushed once per overlapped voxel in
 * scan order with precomputed bounds, which double-pushed bodies at
 * corners, pushed them into voxels that were never tested that tick,
 * and applied friction/angular damping once per touched voxel. */
#define PW_RB_COLLIDE_MAX_ITER 4
#define PW_RB_COLLIDE_MIN_PEN 0.001f

void potatoworld_rigidbody_voxel_collide (potatoworld_state_t *state,
                                          struct physics_world *phys) {
    if (!state || !phys || !phys->bodies) {return;}
    for (int i = 0; i < phys->body_count; i++) {
        rigidbody *rb = &phys->bodies [i];
        if (rb->static_state) {continue;}
        /* v10S only models spheres and cubes. Leave MPE composites, hulls,
         * cylinders and custom bodies to their owning modules instead of
         * applying a cube approximation to a shape this bridge never
         * supported. */
        if (rb->type != object_sphere && rb->type != object_cube) {continue;}
        if (!isfinite (rb->position.x) || !isfinite (rb->position.y) || !isfinite (rb->position.z) ||
            !isfinite (rb->velocity.x) || !isfinite (rb->velocity.y) || !isfinite (rb->velocity.z)) {continue;}
        float radius;
        if (rb->type == object_sphere) {
            radius = rb->radius;
        } else {
            radius = rb->half_extensions.x;
            if (rb->half_extensions.y > radius) radius = rb->half_extensions.y;
            if (rb->half_extensions.z > radius) radius = rb->half_extensions.z;
            radius = sqrtf (radius * radius * 3.0f) + 0.5f;
        }
        if (!(radius > 0.0f) || !isfinite (radius)) {continue;}

        bool touched = false;
        bool friction_applied = false;
        bool ground_damped = false;

        for (int iter = 0; iter < PW_RB_COLLIDE_MAX_ITER; iter++) {
            /* Orientation may have changed during this tick's integration;
             * the engine only refreshes cached_axes at sanitize time, so
             * refresh here or tumbling cubes test against last tick's axes. */
            if (rb->type == object_cube) {rigidbody_update_axes (rb);}

            const int bx_min = (int) floorf (rb->position.x - radius);
            const int bx_max = (int) floorf (rb->position.x + radius);
            const int by_min = (int) floorf (rb->position.y - radius);
            const int by_max = (int) floorf (rb->position.y + radius);
            const int bz_min = (int) floorf (rb->position.z - radius);
            const int bz_max = (int) floorf (rb->position.z + radius);

            /* Deepest contact in the current neighbourhood. Scan order is
             * fixed (x,y,z ascending) so ties resolve deterministically. */
            float best_pen = PW_RB_COLLIDE_MIN_PEN;
            vector3 best_n = {0, 0, 0};
            const block_type *best_bt = NULL;
            bool found = false;
            for (int bx = bx_min; bx <= bx_max; bx++) {
                for (int by = by_min; by <= by_max; by++) {
                    for (int bz = bz_min; bz <= bz_max; bz++) {
                        int bid = world_get (&state->world, bx, by, bz);
                        const block_type *bt = block_type_get (bid);
                        if (!bt || !bt->solid) {continue;}
                        vector3 n;
                        float pen;
                        if (!obb_voxel_collide (rb, bx, by, bz, &n, &pen)) {continue;}
                        if (pen <= PW_RB_COLLIDE_MIN_PEN || pen <= best_pen) {continue;}
                        best_pen = pen;
                        best_n = n;
                        best_bt = bt;
                        found = true;
                    }
                }
            }
            if (!found) {break;}

            const float push = best_pen + 0.001f;
            rb->position.x += best_n.x * push;
            rb->position.y += best_n.y * push;
            rb->position.z += best_n.z * push;
            touched = true;
            if (rb->is_sleeping && best_pen > 0.02f) {rigidbody_wake (rb);}

            /* Velocity response along this contact normal only. Friction
             * is applied once per tick (not once per voxel/iteration):
             * scale the tangential component relative to the normal. */
            float vel_dot_n = rb->velocity.x * best_n.x + rb->velocity.y * best_n.y +
                              rb->velocity.z * best_n.z;
            if (vel_dot_n < 0.0f) {
                float e = fminf (rb->restitution, best_bt->restitution);
                if (fabsf (vel_dot_n) < 0.5f) {e = 0.0f;}
                float j = -(1.0f + e) * vel_dot_n;
                rb->velocity.x += best_n.x * j;
                rb->velocity.y += best_n.y * j;
                rb->velocity.z += best_n.z * j;
                if (!friction_applied) {
                    float mu = fminf (rb->friction_kinetic, best_bt->friction_kinetic);
                    float vn = rb->velocity.x * best_n.x + rb->velocity.y * best_n.y +
                               rb->velocity.z * best_n.z;
                    float tx = (rb->velocity.x - best_n.x * vn) * mu * 0.1f;
                    float ty = (rb->velocity.y - best_n.y * vn) * mu * 0.1f;
                    float tz = (rb->velocity.z - best_n.z * vn) * mu * 0.1f;
                    rb->velocity.x -= tx;
                    rb->velocity.y -= ty;
                    rb->velocity.z -= tz;
                    if (fabsf (rb->velocity.x) < 0.01f) rb->velocity.x = 0;
                    if (fabsf (rb->velocity.y) < 0.01f) rb->velocity.y = 0;
                    if (fabsf (rb->velocity.z) < 0.01f) rb->velocity.z = 0;
                    friction_applied = true;
                }
            }

            /* Angular damping on ground, once per tick. */
            if (best_n.y > 0.5f && !ground_damped) {
                rb->angular_velocity.x *= 0.9f;
                rb->angular_velocity.z *= 0.9f;
                if (fabsf (rb->velocity.y) < 0.2f) rb->velocity.y = 0;
                ground_damped = true;
            }
        }

        if (touched && rb->is_sleeping) {rigidbody_wake (rb);}
    }
}

int potatoworld_spawn_demo_bodies (potatoworld_state_t *state,
                                   struct physics_world *phys) {
    if (!state || !phys) {return 0;}
    int spawned = 0;
    float sy = (float)state->spawn_y;

    int hc1 = physics_world_add_sphere (phys, 0.5f, 1.0f, (vector3){68.0f, sy + 1.0f, 68.0f});
    if (hc1 >= 0) {
        rigidbody *b = &phys->bodies [hc1];
        b->colour = (vector3){1.0f, 0.25f, 0.25f};
        b->restitution = 0.55f;
        b->friction_static = 0.6f;
        spawned++;
    }
    int hc2 = physics_world_add_cube (phys, (vector3){70.0f, sy + 1.0f, 68.0f},
                                      (vector3){0.5f, 0.5f, 0.5f}, 2.0f);
    if (hc2 >= 0) {
        rigidbody *b = &phys->bodies [hc2];
        b->colour = (vector3){0.25f, 1.0f, 0.25f};
        b->friction_static = 0.8f;
        spawned++;
    }
    int hc3 = physics_world_add_cube (phys, (vector3){72.0f, sy + 1.0f, 68.0f},
                                      (vector3){0.5f, 0.5f, 0.5f}, 1.5f);
    if (hc3 >= 0) {
        rigidbody *b = &phys->bodies [hc3];
        b->colour = (vector3){0.25f, 0.25f, 1.0f};
        b->friction_static = 0.9f;
        spawned++;
    }
    int hc4 = physics_world_add_cube (phys, (vector3){69.0f, sy + 4.0f, 70.0f},
                                      (vector3){0.4f, 0.4f, 0.4f}, 1.0f);
    if (hc4 >= 0) {
        rigidbody *b = &phys->bodies [hc4];
        b->colour = (vector3){0.82f, 0.92f, 1.0f};
        spawned++;
    }
    return spawned;
}
