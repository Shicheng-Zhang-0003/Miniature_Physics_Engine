/* PotatoWorld first-person view — engine camera/input bridge.
 *
 * Simulation stays in core/. This file only translates between the engine's
 * camera/input globals and the player state. It intentionally has no GTK
 * dependency: the engine owns the window, pointer lock and GL context.
 *
 * Bindings while the view is active:
 *   WASD      walk/strafe (Shift sprints)
 *   Space     jump
 *   mouse     look (click the viewport first to lock the pointer)
 *   LMB hold  break the targeted block
 *   RMB click place the selected block
 *   Esc       release the pointer (the view stays active)
 *   1-8       hotbar select (needs engine Ecosystem keybinds: Scene
 *             Menu 9 -> option 7; slot 9 stays the engine scene-menu key)
 */

#include "render/potatoworld_view.h"
#include "render/potatoworld_hud.h"
#include "render/block_render.h"
#include "core/potatoworld.h"
#include "core/item_registry.h"
#include "modules/potatoworld_sim/potatoworld_sim.h"
#include "config/mpe_config.h"
#include "ui_input/camera.h"
#include "ui_input/input_state.h"
#include "core/mpe_platform.h"
#include "ecosystem/mpe_ecosystem.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

extern camera main_camera_fov;
extern input_status main_inputs;

/* Minecraft-ish walk dynamics, retuned to this engine's 60 Hz tick. */
#define PW_WALK_SPEED 4.3f
#define PW_SPRINT_MULT 1.30f
#define PW_ACCEL 16.0f
#define PW_AIR_ACCEL 3.0f
#define PW_GRAVITY (-28.0f)
#define PW_JUMP_SPEED 8.4f
#define PW_MAX_FALL (-60.0f)
#define PW_MAX_EYE 89.0f

static void pw_camera_to_player_eye (const potatoworld_state_t *state) {
    main_camera_fov.position = state->player.eye_position;
}

int potatoworld_view_enter (potatoworld_state_t *state) {
    if (!state) {
        return -1;
    }
    if (state->view_active) {
        return 0;
    }

    state->view_camera_saved = true;
    state->view_saved_position[0] = main_camera_fov.position.x;
    state->view_saved_position[1] = main_camera_fov.position.y;
    state->view_saved_position[2] = main_camera_fov.position.z;
    state->view_saved_yaw = main_camera_fov.yaw;
    state->view_saved_pitch = main_camera_fov.pitch;

    /* Settle the player on the voxel terrain before handing over the view;
     * the spawn point is already a safe one chosen by potatoworld_init(). */
    potatoworld_sync_player_eye (state);
    (void) potatoworld_collide_player (state);

    /* Face -Z with a slight downward pitch so the terrain is immediately
     * visible even if the sandbox camera was looking at the sky. */
    main_camera_fov.yaw = -90.0f;
    main_camera_fov.pitch = -12.0f;
    pw_camera_to_player_eye (state);
    camera_update_vectors (&main_camera_fov);

    state->view_active = true;
    state->view_break_held = false;
    state->view_pointer_locked = main_inputs.is_mouse_locked;
    main_inputs.mouse_delta_x = 0.0f;
    main_inputs.mouse_delta_y = 0.0f;
    return 0;
}

int potatoworld_view_exit (potatoworld_state_t *state) {
    if (!state) {
        return -1;
    }
    if (!state->view_active) {
        return 0;
    }

    state->view_active = false;
    state->view_break_held = false;
    state->view_pointer_locked = false;
    state->break_holding = false;
    state->break_entry_count = 0;
    state->last_break_x = BREAK_NONE;
    state->last_break_y = BREAK_NONE;
    state->last_break_z = BREAK_NONE;

    if (state->view_camera_saved) {
        main_camera_fov.position = (vector3) {
            state->view_saved_position[0],
            state->view_saved_position[1],
            state->view_saved_position[2]
        };
        main_camera_fov.yaw = state->view_saved_yaw;
        main_camera_fov.pitch = state->view_saved_pitch;
        main_camera_fov.vertical_velocity = 0.0f;
        main_camera_fov.horizontal_velocity = vector3_zero ();
        camera_update_vectors (&main_camera_fov);
        state->view_camera_saved = false;
    }
    return 0;
}

static void pw_apply_mouse_look (void) {
    if (main_inputs.is_mouse_locked) {
        float sensitivity = g_cfg.camera.steer_sensitivity;
        if (!isfinite (sensitivity) || sensitivity <= 0.0f) {
            sensitivity = 0.15f;
        }
        main_camera_fov.yaw += main_inputs.mouse_delta_x * sensitivity;
        main_camera_fov.pitch += main_inputs.mouse_delta_y * sensitivity;
    }
    main_inputs.mouse_delta_x = 0.0f;
    main_inputs.mouse_delta_y = 0.0f;

    if (main_camera_fov.pitch > PW_MAX_EYE) {
        main_camera_fov.pitch = PW_MAX_EYE;
    }
    if (main_camera_fov.pitch < -PW_MAX_EYE) {
        main_camera_fov.pitch = -PW_MAX_EYE;
    }
    camera_update_vectors (&main_camera_fov);
}

static void pw_move_player (potatoworld_state_t *state, float dt) {
    player_t *p = &state->player;

    vector3 forward = {main_camera_fov.forward_vector.x, 0.0f, main_camera_fov.forward_vector.z};
    vector3 side = {main_camera_fov.side_vector.x, 0.0f, main_camera_fov.side_vector.z};
    float forward_len = sqrtf (forward.x * forward.x + forward.z * forward.z);
    float side_len = sqrtf (side.x * side.x + side.z * side.z);
    if (forward_len > 1e-5f) {
        forward.x /= forward_len;
        forward.z /= forward_len;
    } else {
        forward = (vector3) {0.0f, 0.0f, -1.0f};
    }
    if (side_len > 1e-5f) {
        side.x /= side_len;
        side.z /= side_len;
    } else {
        side = (vector3) {1.0f, 0.0f, 0.0f};
    }

    float wish_x = 0.0f;
    float wish_z = 0.0f;
    if (main_inputs.w_key_pressed) {
        wish_x += forward.x;
        wish_z += forward.z;
    }
    if (main_inputs.s_key_pressed) {
        wish_x -= forward.x;
        wish_z -= forward.z;
    }
    if (main_inputs.d_key_pressed) {
        wish_x += side.x;
        wish_z += side.z;
    }
    if (main_inputs.a_key_pressed) {
        wish_x -= side.x;
        wish_z -= side.z;
    }
    float wish_len = sqrtf (wish_x * wish_x + wish_z * wish_z);
    if (wish_len > 1e-5f) {
        wish_x /= wish_len;
        wish_z /= wish_len;
    } else {
        wish_x = 0.0f;
        wish_z = 0.0f;
    }

    float speed = PW_WALK_SPEED * (main_inputs.shift_key_pressed ? PW_SPRINT_MULT : 1.0f);
    float accel = p->on_ground ? PW_ACCEL : PW_AIR_ACCEL;
    float blend = accel * dt;
    if (blend > 1.0f) {
        blend = 1.0f;
    }
    p->horizontal_velocity.x += (wish_x * speed - p->horizontal_velocity.x) * blend;
    p->horizontal_velocity.z += (wish_z * speed - p->horizontal_velocity.z) * blend;

    if (p->on_ground && main_inputs.space_key_pressed) {
        p->vertical_velocity = PW_JUMP_SPEED;
        p->on_ground = false;
    }
    p->vertical_velocity += PW_GRAVITY * dt;
    if (p->vertical_velocity < PW_MAX_FALL) {
        p->vertical_velocity = PW_MAX_FALL;
    }

    float vel_x = p->horizontal_velocity.x;
    float vel_z = p->horizontal_velocity.z;
    float h_speed = sqrtf (vel_x * vel_x + vel_z * vel_z);
    float hdist = h_speed * dt;
    if (hdist > 1e-6f) {
        potatoworld_move_player (state, &p->position.x, &p->position.y, &p->position.z,
                                 vel_x / h_speed, vel_z / h_speed, hdist);
    }

    p->position.y += p->vertical_velocity * dt;
    bool grounded = potatoworld_collide_player (state);
    if (grounded && p->vertical_velocity < 0.0f) {
        p->vertical_velocity = 0.0f;
    }
}

bool potatoworld_view_tick (mpe_world_t *world, float dt, void *eco_state) {
    (void) eco_state;
    /* Ecosystem-mode digit delivery (engine Scene Menu 9 -> option 7):
     * digits 1-8 arrive here instead of opening engine menus. Consume the
     * latch even when the view is inactive so a press made in the sandbox
     * cannot fire late on a later enter. Slot 9 stays with the engine
     * (9 = scene menu in both keybind modes); scroll reaches it. */
    const int eco_digit = main_inputs.ecosystem_digit_pressed;
    main_inputs.ecosystem_digit_pressed = 0;

    potatoworld_state_t *state = potatoworld_sim_state (world);
    if (!state || !state->view_active) {
        return false;
    }
    if (eco_digit >= 1 && eco_digit <= 8) {
        inventory_select_hotbar_slot (&state->player, eco_digit - 1);
        /* Keep selected_block in sync with the hand item (same rule as
         * potatoworld_init) so RMB places what the hotbar shows. */
        int itm = player_get_item_in_hand (&state->player);
        const item_type *it = itm >= 0 ? item_type_get (itm) : NULL;
        if (it && it->placeable && it->block_id >= 0) {
            state->selected_block = it->block_id;
        }
    }

    pw_apply_mouse_look ();
    if (dt > 0.0f) {
        pw_move_player (state, dt);
        pw_camera_to_player_eye (state);
    }

    /* The click that acquires the pointer lock must not also break/place a
     * block (and it must not reach the sandbox drag dispatcher). */
    const bool just_locked = main_inputs.is_mouse_locked && !state->view_pointer_locked;
    state->view_pointer_locked = main_inputs.is_mouse_locked;
    if (just_locked) {
        main_inputs.lmb_pressed = false;
        main_inputs.lmb_released = false;
        main_inputs.right_mouse_button_clicked = false;
        main_inputs.middle_mouse_button_clicked = false;
        state->view_break_held = false;
    }

    /* Break hold: consume the press/release latches before the engine's
     * rigid-body drag dispatcher sees them. Once the view owns the pointer,
     * those clicks belong to the voxel world, not to scene dragging. */
    if (main_inputs.lmb_pressed) {
        main_inputs.lmb_pressed = false;
        state->view_break_held = true;
    }
    if (main_inputs.lmb_released) {
        main_inputs.lmb_released = false;
        state->view_break_held = false;
    }

    const float eye_x = main_camera_fov.position.x;
    const float eye_y = main_camera_fov.position.y;
    const float eye_z = main_camera_fov.position.z;
    const float dir_x = main_camera_fov.forward_vector.x;
    const float dir_y = main_camera_fov.forward_vector.y;
    const float dir_z = main_camera_fov.forward_vector.z;

    /* The module pre_step runs potatoworld_update() later this frame and
     * consumes this aim/hold pair. */
    potatoworld_set_break_input (state, state->view_break_held,
                                 eye_x, eye_y, eye_z, dir_x, dir_y, dir_z);

    if (main_inputs.right_mouse_button_clicked) {
        main_inputs.right_mouse_button_clicked = false;
        potatoworld_on_right_click (state, eye_x, eye_y, eye_z, dir_x, dir_y, dir_z);
    }
    /* Middle click in the sandbox deletes the selected body; do not let a
     * reflex pick-block click mutate the scene while the voxel view is up. */
    main_inputs.middle_mouse_button_clicked = false;

    return true;
}

void potatoworld_view_render (mpe_world_t *world, const float *projection,
                              const float *view, const float *camera_position,
                              const float *camera_forward, void *eco_state) {
    (void) eco_state;
    potatoworld_state_t *state = potatoworld_sim_state (world);
    if (!state || !state->view_active) {
        return;
    }
    block_render_world (state, projection, view, camera_position, camera_forward);
}

/* HUD icon mapping, ported from the original game's overlay.c hotbar. */
static const char *pw_hud_icon (const item_type *it) {
    if (!it) {
        return "•";
    }
    if (it->tool_type == TOOL_PICKAXE) {
        return "⛏";
    }
    if (it->tool_type == TOOL_AXE) {
        return "🪓";
    }
    if (it->tool_type == TOOL_SHOVEL) {
        return "⛏";
    }
    if (it->is_food) {
        return "🍖";
    }
    if (it->placeable) {
        switch (it->block_id) {
            case BLOCK_GRASS: return "🟩";
            case BLOCK_DIRT: return "🟫";
            case BLOCK_STONE: return "⬜";
            case BLOCK_SAND: return "🟨";
            case BLOCK_OAK_LOG: return "🟫";
            default: return "🧱";
        }
    }
    return "•";
}

int potatoworld_hud_snapshot (mpe_world_t *world, potatoworld_hud_t *out) {
    if (!world || !out) {
        return 0;
    }
    potatoworld_state_t *state = potatoworld_sim_state (world);
    if (!state || !state->view_active) {
        return 0;
    }
    memset (out, 0, sizeof (*out));
    player_t *p = &state->player;

    out->health = p->stats.health;
    out->max_health = p->stats.max_health;
    out->hunger = p->stats.hunger;
    out->max_hunger = p->stats.max_hunger;
    out->game_mode = (int) p->stats.game_mode;
    out->selected_slot = p->inventory.selected_hotbar_slot;
    if (out->selected_slot < 0) {
        out->selected_slot = 0;
    }
    if (out->selected_slot > 8) {
        out->selected_slot = 8;
    }
    out->selected_block = state->selected_block;
    const block_type *sbt = block_type_get (out->selected_block);
    out->selected_block_name = (sbt && sbt->name) ? sbt->name : "?";

    /* Held thing: hand item when present, else the selected block. */
    int held_itm = player_get_item_in_hand (p);
    const item_type *hit = held_itm >= 0 ? item_type_get (held_itm) : NULL;
    if (hit && held_itm != ITEM_AIR) {
        out->held_name = hit->name ? hit->name : "?";
        item_stack_t *hs = inventory_get_slot (p, out->selected_slot);
        out->held_count = hs ? hs->count : 0;
    } else {
        out->held_name = out->selected_block_name;
        out->held_count = 0;
    }

    /* Aimed-at block + break progress (same DDA the renderer/sim use). */
    out->target_name = "";
    out->break_progress = -1.0f;
    raycast_result r = raycast_voxel (&state->world,
                                      main_camera_fov.position.x, main_camera_fov.position.y,
                                      main_camera_fov.position.z,
                                      main_camera_fov.forward_vector.x,
                                      main_camera_fov.forward_vector.y,
                                      main_camera_fov.forward_vector.z,
                                      BREAK_MAX_DISTANCE);
    if (r.hit) {
        const block_type *tbt = block_type_get (world_get (&state->world,
                                                           r.block_x, r.block_y, r.block_z));
        out->target_name = (tbt && tbt->name) ? tbt->name : "";
        out->break_progress = potatoworld_get_break_progress (state,
                                                              r.block_x, r.block_y, r.block_z);
    }

    for (int i = 0; i < 9; i++) {
        potatoworld_hud_slot_t *slot = &out->slots[i];
        slot->name = "";
        slot->icon = " ";
        slot->count = 0;
        slot->block_id = -1;
        item_stack_t *st = inventory_get_slot (p, i);
        if (st && st->item_id != ITEM_AIR && st->count > 0) {
            const item_type *it = item_type_get (st->item_id);
            if (it) {
                slot->name = it->name ? it->name : "?";
                slot->count = st->count;
                slot->block_id = it->block_id;
                slot->icon = pw_hud_icon (it);
            }
        }
    }
    return 1;
}

/* Additive extension symbol (resolved by mpe_loader_symbol at attach). Old
 * MEI 1 bundles do not export it and keep working unchanged. */
MPE_USED const mpe_ecosystem_view_hooks_t mpe_ecosystem_view_hooks = {
    .tick = potatoworld_view_tick,
    .render = potatoworld_view_render,
};
