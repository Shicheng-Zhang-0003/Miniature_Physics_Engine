/* v10S — Player Implementation (headless port)
 * Per-world player state; no process-global g_player or camera coupling.
 * Movement position/velocity live on player_t (see player.h) so respawn and
 * ecosystem commands stay independent per world. */

#include "core/player.h"
#include "core/block.h"
#include "core/item_registry.h"
#include <string.h>
#include <math.h>

#define DAMAGE_GENERIC 0
#define DAMAGE_FALL 1
#define DAMAGE_FIRE 2
#define DAMAGE_DROWN 3
#define DAMAGE_SUFFOCATE 4

static const float BASE_HEALTH = 20.0f;
static const float BASE_HUNGER = 20.0f;
static const float BASE_SATURATION = 5.0f;
static const float WALK_EXHAUSTION = 0.01f;
static const float SPRINT_EXHAUSTION = 0.1f;
static const float JUMP_EXHAUSTION = 0.05f;
static const float BREAK_BLOCK_EXHAUSTION = 0.025f;
static const float ATTACK_EXHAUSTION = 0.3f;
static const float REGEN_HUNGER_THRESHOLD = 18.0f;
static const float REGEN_RATE = 1.0f;
static const float STARVATION_DAMAGE = 1.0f;

void player_init(player_t *player) {
    if (!player) return;
    (void)SPRINT_EXHAUSTION; (void)JUMP_EXHAUSTION; (void)BREAK_BLOCK_EXHAUSTION; (void)ATTACK_EXHAUSTION;
    memset(player, 0, sizeof(player_t));

    player->stats.health = BASE_HEALTH;
    player->stats.max_health = BASE_HEALTH;
    player->stats.hunger = BASE_HUNGER;
    player->stats.max_hunger = BASE_HUNGER;
    player->stats.saturation = BASE_SATURATION;
    player->stats.exhaustion = 0.0f;
    player->stats.experience_level = 0;
    player->stats.experience_progress = 0;
    player->stats.experience_total = 0;
    player->stats.game_mode = GAME_MODE_SURVIVAL;
    player->stats.flying = false;
    player->stats.no_clip = false;
    player->stats.fly_speed = 25.0f;
    player->stats.hurt_time = 0;
    player->stats.death_time = 0;
    player->stats.is_dead = false;
    player->stats.spawn_position = vector3_zero();
    player->stats.spawn_set = false;

    player->eye_height = 1.62f;
    player->air_supply = 300;
    player->max_air = 300;
    player->fire_ticks = 0;
    player->freeze_ticks = 0;
    player->position = vector3_zero();
    player->eye_position = vector3_zero();
    player->vertical_velocity = 0.0f;
    player->horizontal_velocity = vector3_zero();
    player->on_ground = false;

    player->inventory.selected_hotbar_slot = 0;
    player->inventory.inventory_open = false;
    player->inventory.crafting_table_open = false;
    player->inventory.crafting_grid_type = 0;

    for (int i = 0; i < INVENTORY_TOTAL_SLOTS; i++) {
        player->inventory.slots[i].item_id = ITEM_AIR;
        player->inventory.slots[i].count = 0;
        player->inventory.slots[i].damage = 0;
    }

    inventory_add_item(player, ITEM_STONE_PICKAXE, 1, 0);
    inventory_add_item(player, ITEM_STONE_AXE, 1, 0);
    inventory_add_item(player, ITEM_STONE_SHOVEL, 1, 0);
    inventory_add_item(player, ITEM_COBBLESTONE, 64, 0);
    inventory_add_item(player, ITEM_OAK_LOG, 16, 0);
    inventory_add_item(player, ITEM_BREAD, 10, 0);
    inventory_add_item(player, ITEM_STICK, 32, 0);
}

void player_update(player_t *player, float delta_time) {
    if (!player) return;
    if (player->stats.is_dead) {
        player->stats.death_time++;
        if (player->stats.death_time > 100) {
            player_respawn(player);
        }
        return;
    }

    if (player->stats.hurt_time > 0) {
        player->stats.hurt_time--;
    }

    if (player->stats.game_mode != GAME_MODE_CREATIVE && player->stats.game_mode != GAME_MODE_SPECTATOR) {
        if (player->fire_ticks > 0) {
            player->fire_ticks--;
            if (player->fire_ticks % 20 == 0) {
                player_take_damage(player, 1.0f, DAMAGE_FIRE);
            }
        }

        player->stats.exhaustion += WALK_EXHAUSTION * delta_time * 60.0f;

        if (player->stats.exhaustion >= 4.0f) {
            player->stats.exhaustion = 0.0f;
            if (player->stats.saturation > 0.0f) {
                player->stats.saturation = fmaxf(0.0f, player->stats.saturation - 1.0f);
            } else if (player->stats.hunger > 0.0f) {
                player->stats.hunger = fmaxf(0.0f, player->stats.hunger - 1.0f);
            } else {
                player_take_damage(player, STARVATION_DAMAGE, DAMAGE_GENERIC);
            }
        }

        if (player->stats.hunger >= REGEN_HUNGER_THRESHOLD && player->stats.health < player->stats.max_health && player->stats.saturation > 0.0f) {
            player->stats.health = fminf(player->stats.max_health, player->stats.health + REGEN_RATE * delta_time);
            player->stats.saturation = fmaxf(0.0f, player->stats.saturation - REGEN_RATE * delta_time * 2.0f);
        }

        if (player->stats.hunger <= 0.0f) {
            player_take_damage(player, STARVATION_DAMAGE, DAMAGE_GENERIC);
        }

        if (player->eye_position.y < -10.0f) {
            player_take_damage(player, 4.0f, DAMAGE_FALL);
        }
    }

    if (player->stats.game_mode == GAME_MODE_CREATIVE && player->stats.flying) {
        // Creative flight handled in input
    }
}

void player_take_damage(player_t *player, float amount, int damage_type) {
    if (!player) return;
    (void)damage_type;
    if (player->stats.game_mode == GAME_MODE_CREATIVE || player->stats.game_mode == GAME_MODE_SPECTATOR) {
        return;
    }

    if (player->stats.hurt_time > 0) {
        return;
    }

    player->stats.health -= amount;
    player->stats.hurt_time = 10;

    if (player->stats.health <= 0.0f) {
        player->stats.health = 0.0f;
        player->stats.is_dead = true;
        player->stats.death_time = 0;
    }
}

void player_heal(player_t *player, float amount) {
    if (!player) return;
    player->stats.health = fminf(player->stats.max_health, player->stats.health + amount);
}

void player_add_exhaustion(player_t *player, float amount) {
    if (!player) return;
    if (player->stats.game_mode == GAME_MODE_CREATIVE || player->stats.game_mode == GAME_MODE_SPECTATOR) {
        return;
    }
    player->stats.exhaustion += amount;
}

void player_add_experience(player_t *player, int amount) {
    if (!player) return;
    player->stats.experience_progress += amount;
    player->stats.experience_total += amount;

    int xp_for_next = player->stats.experience_level * 7 + (player->stats.experience_level > 15 ? (player->stats.experience_level - 15) * 3 : 0) + (player->stats.experience_level > 30 ? (player->stats.experience_level - 30) * 4 : 0) + 7;

    while (player->stats.experience_progress >= xp_for_next) {
        player->stats.experience_progress -= xp_for_next;
        player->stats.experience_level++;
        xp_for_next = player->stats.experience_level * 7 + (player->stats.experience_level > 15 ? (player->stats.experience_level - 15) * 3 : 0) + (player->stats.experience_level > 30 ? (player->stats.experience_level - 30) * 4 : 0) + 7;
    }
}

void player_set_game_mode(player_t *player, game_mode_t mode) {
    if (!player) return;
    player->stats.game_mode = mode;

    if (mode == GAME_MODE_CREATIVE) {
        player->stats.flying = true;
        player->stats.no_clip = false;
        player->stats.health = BASE_HEALTH;
        player->stats.hunger = BASE_HUNGER;
        player->stats.saturation = BASE_SATURATION;
    } else if (mode == GAME_MODE_SPECTATOR) {
        player->stats.flying = true;
        player->stats.no_clip = true;
    } else {
        player->stats.flying = false;
        player->stats.no_clip = false;
    }
}

void player_toggle_creative(player_t *player) {
    if (!player) return;
    if (player->stats.game_mode == GAME_MODE_CREATIVE) {
        player_set_game_mode(player, GAME_MODE_SURVIVAL);
    } else {
        player_set_game_mode(player, GAME_MODE_CREATIVE);
    }
}

void player_respawn(player_t *player) {
    if (!player) return;
    player->stats.is_dead = false;
    player->stats.health = BASE_HEALTH;
    player->stats.hunger = BASE_HUNGER;
    player->stats.saturation = BASE_SATURATION;
    player->stats.exhaustion = 0.0f;
    player->stats.hurt_time = 0;
    player->stats.death_time = 0;
    player->stats.experience_level = 0;
    player->stats.experience_progress = 0;
    player->stats.experience_total = 0;

    if (player->stats.spawn_set) {
        player->position = player->stats.spawn_position;
    } else {
        player->position = (vector3){64.0f, 12.0f, 64.0f};
    }
    player->vertical_velocity = 0.0f;
    player->horizontal_velocity = vector3_zero();
}

void player_set_spawn(player_t *player, vector3 pos) {
    if (!player) return;
    player->stats.spawn_position = pos;
    player->stats.spawn_set = true;
}

bool inventory_add_item(player_t *player, int item_id, int count, int damage) {
    if (!player || item_id <= 0 || count <= 0) return false;

    const item_type* item = item_type_get(item_id);
    if (!item) return false;
    int max_stack = item->max_stack_size;

    for (int i = INV_SLOT_HOTBAR_START; i <= INV_SLOT_MAIN_END; i++) {
        item_stack_t* slot = &player->inventory.slots[i];
        if (slot->item_id == item_id && slot->damage == damage && slot->count < max_stack) {
            int can_add = max_stack - slot->count;
            int to_add = (count < can_add) ? count : can_add;
            slot->count += to_add;
            count -= to_add;
            if (count <= 0) return true;
        }
    }

    for (int i = INV_SLOT_HOTBAR_START; i <= INV_SLOT_MAIN_END; i++) {
        item_stack_t* slot = &player->inventory.slots[i];
        if (slot->item_id == ITEM_AIR || slot->count <= 0) {
            slot->item_id = item_id;
            slot->damage = damage;
            slot->count = (count < max_stack) ? count : max_stack;
            count -= slot->count;
            if (count <= 0) return true;
        }
    }

    return false;
}

bool inventory_remove_item(player_t *player, int item_id, int count) {
    if (!player || item_id <= 0 || count <= 0) return false;

    for (int i = INV_SLOT_HOTBAR_START; i <= INV_SLOT_MAIN_END; i++) {
        item_stack_t* slot = &player->inventory.slots[i];
        if (slot->item_id == item_id && slot->count > 0) {
            int to_remove = (slot->count < count) ? slot->count : count;
            slot->count -= to_remove;
            count -= to_remove;
            if (slot->count <= 0) {
                slot->item_id = ITEM_AIR;
                slot->damage = 0;
            }
            if (count <= 0) return true;
        }
    }

    return false;
}

int inventory_get_count(const player_t *player, int item_id) {
    if (!player) return 0;
    int total = 0;
    for (int i = INV_SLOT_HOTBAR_START; i <= INV_SLOT_MAIN_END; i++) {
        if (player->inventory.slots[i].item_id == item_id) {
            total += player->inventory.slots[i].count;
        }
    }
    return total;
}

item_stack_t* inventory_get_slot(player_t *player, int slot_index) {
    if (!player || slot_index < 0 || slot_index >= INVENTORY_TOTAL_SLOTS) return NULL;
    return &player->inventory.slots[slot_index];
}

void inventory_swap_slots(player_t *player, int from, int to) {
    if (!player || from < 0 || from >= INVENTORY_TOTAL_SLOTS || to < 0 || to >= INVENTORY_TOTAL_SLOTS) return;
    if (from == to) return;

    item_stack_t temp = player->inventory.slots[from];
    player->inventory.slots[from] = player->inventory.slots[to];
    player->inventory.slots[to] = temp;
}

void inventory_move_to_hotbar(player_t *player, int from_slot) {
    if (!player || from_slot < INV_SLOT_MAIN_START || from_slot > INV_SLOT_MAIN_END) return;

    item_stack_t* from = &player->inventory.slots[from_slot];
    if (from->item_id == ITEM_AIR) return;

    for (int i = INV_SLOT_HOTBAR_START; i <= INV_SLOT_HOTBAR_END; i++) {
        item_stack_t* to = &player->inventory.slots[i];
        if (to->item_id == ITEM_AIR) {
            *to = *from;
            from->item_id = ITEM_AIR;
            from->count = 0;
            from->damage = 0;
            return;
        } else if (to->item_id == from->item_id && to->damage == from->damage) {
            const item_type* item = item_type_get(to->item_id);
            int max_stack = item ? item->max_stack_size : MAX_STACK_SIZE;
            int space = max_stack - to->count;
            if (space > 0) {
                int move = (from->count < space) ? from->count : space;
                to->count += move;
                from->count -= move;
                if (from->count <= 0) {
                    from->item_id = ITEM_AIR;
                    from->damage = 0;
                }
                if (from->count <= 0) return;
            }
        }
    }
}

void inventory_select_hotbar_slot(player_t *player, int slot) {
    if (!player) return;
    if (slot >= 0 && slot <= 8) {
        player->inventory.selected_hotbar_slot = slot;
    }
}

void inventory_open_close(player_t *player) {
    if (!player) return;
    player->inventory.inventory_open = !player->inventory.inventory_open;
    if (!player->inventory.inventory_open) {
        player->inventory.crafting_table_open = false;
    }
}

void inventory_crafting_table_open_close(player_t *player) {
    if (!player) return;
    player->inventory.crafting_table_open = !player->inventory.crafting_table_open;
    if (player->inventory.crafting_table_open) {
        player->inventory.inventory_open = true;
    }
}

void inventory_crafting_grid_craft(player_t *player) {
    (void)player;
    // TODO: Implement crafting logic
}

void inventory_clear_crafting_grid(player_t *player) {
    if (!player) return;
    for (int i = INV_SLOT_CRAFTING_GRID_START; i <= INV_SLOT_CRAFTING_GRID_END; i++) {
        player->inventory.slots[i].item_id = ITEM_AIR;
        player->inventory.slots[i].count = 0;
        player->inventory.slots[i].damage = 0;
    }
    player->inventory.slots[INV_SLOT_CRAFTING_RESULT].item_id = ITEM_AIR;
    player->inventory.slots[INV_SLOT_CRAFTING_RESULT].count = 0;
    player->inventory.slots[INV_SLOT_CRAFTING_RESULT].damage = 0;
}

bool player_can_break_block(int block_id, tool_type_t tool, int tool_tier) {
    (void)tool_tier;
    const block_type* bt = block_type_get(block_id);
    if (!bt) return false;
    if (bt->hardness < 0) return false;
    if (bt->hardness == 0) return true;
    return block_is_tool_effective(block_id, tool);
}

float player_get_break_speed(const player_t *player, int block_id, tool_type_t tool, int tool_tier) {
    (void)tool_tier;
    if (!player) return 0.0f;
    const block_type* bt = block_type_get(block_id);
    if (!bt) return 0.0f;
    if (bt->hardness == 0) return 100.0f;
    if (bt->hardness < 0) return 0.0f;

    float speed = 1.0f / bt->hardness;

    if (tool != TOOL_NONE && block_is_tool_effective(block_id, tool)) {
        float tool_multiplier = 1.0f;
        switch (tool) {
            case TOOL_PICKAXE:
                if (tool_tier >= 0 && tool_tier < 6) tool_multiplier = bt->break_speed_pickaxe[tool_tier];
                break;
            case TOOL_AXE:
                if (tool_tier >= 0 && tool_tier < 6) tool_multiplier = bt->break_speed_axe[tool_tier];
                break;
            case TOOL_SHOVEL:
                if (tool_tier >= 0 && tool_tier < 6) tool_multiplier = bt->break_speed_shovel[tool_tier];
                break;
            case TOOL_HOE:
                if (tool_tier >= 0 && tool_tier < 6) tool_multiplier = bt->break_speed_hoe[tool_tier];
                break;
            case TOOL_SHEARS:
                if (tool_tier >= 0 && tool_tier < 6) tool_multiplier = bt->break_speed_shears[tool_tier];
                break;
            default: break;
        }
        speed *= tool_multiplier;
    }

    if (!player->on_ground) speed /= 5.0f;
    if (player->stats.flying && player->stats.game_mode != GAME_MODE_CREATIVE) speed /= 5.0f;

    return speed;
}

int player_get_item_in_hand(const player_t *player) {
    if (!player) return ITEM_AIR;
    int slot = INV_SLOT_HOTBAR_START + player->inventory.selected_hotbar_slot;
    return player->inventory.slots[slot].item_id;
}

void player_swing_hand(player_t *player) {
    (void)player;
    // TODO: Hand swing animation
}
