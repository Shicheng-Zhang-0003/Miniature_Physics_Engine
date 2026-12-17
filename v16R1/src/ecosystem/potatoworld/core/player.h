#ifndef game_player_h
#define game_player_h

#include <stdbool.h>
#include "core/math3d.h"
#include "core/block.h"

#define INVENTORY_HOTBAR_SIZE 9
#define INVENTORY_MAIN_SIZE 27
#define INVENTORY_CRAFTING_GRID_SIZE 4
#define INVENTORY_CRAFTING_TABLE_SIZE 9
#define INVENTORY_TOTAL_SLOTS (INVENTORY_HOTBAR_SIZE + INVENTORY_MAIN_SIZE + INVENTORY_CRAFTING_GRID_SIZE + 1)
#define MAX_STACK_SIZE 64

typedef enum {
    GAME_MODE_SURVIVAL = 0,
    GAME_MODE_CREATIVE = 1,
    GAME_MODE_ADVENTURE = 2,
    GAME_MODE_SPECTATOR = 3,
} game_mode_t;

typedef struct {
    int item_id;
    int count;
    int damage;
} item_stack_t;

typedef struct {
    item_stack_t slots[INVENTORY_TOTAL_SLOTS];
    int selected_hotbar_slot;
    bool inventory_open;
    bool crafting_table_open;
    int crafting_grid_type;
} player_inventory_t;

typedef struct {
    float health;
    float max_health;
    float hunger;
    float max_hunger;
    float saturation;
    float exhaustion;
    int experience_level;
    int experience_progress;
    int experience_total;
    game_mode_t game_mode;
    bool flying;
    bool no_clip;
    float fly_speed;
    vector3 spawn_position;
    bool spawn_set;
    int hurt_time;
    int death_time;
    bool is_dead;
} player_stats_t;

typedef struct {
    player_stats_t stats;
    player_inventory_t inventory;
    vector3 position;              /* head/camera position (feet at y - height) */
    vector3 horizontal_velocity;
    float vertical_velocity;
    vector3 eye_position;          /* synced derived eye position (older callers) */
    float eye_height;
    bool on_ground;
    int air_supply;
    int max_air;
    int fire_ticks;
    int freeze_ticks;
} player_t;

/* Per-world player instance: the former process-global g_player is now an
 * explicit parameter so multiple worlds remain independent. */
void player_init(player_t *player);
void player_update(player_t *player, float delta_time);
void player_take_damage(player_t *player, float amount, int damage_type);
void player_heal(player_t *player, float amount);
void player_add_exhaustion(player_t *player, float amount);
void player_add_experience(player_t *player, int amount);
void player_set_game_mode(player_t *player, game_mode_t mode);
void player_toggle_creative(player_t *player);
void player_respawn(player_t *player);
void player_set_spawn(player_t *player, vector3 pos);

bool inventory_add_item(player_t *player, int item_id, int count, int damage);
bool inventory_remove_item(player_t *player, int item_id, int count);
int inventory_get_count(const player_t *player, int item_id);
item_stack_t* inventory_get_slot(player_t *player, int slot_index);
void inventory_swap_slots(player_t *player, int from, int to);
void inventory_move_to_hotbar(player_t *player, int from_slot);
void inventory_select_hotbar_slot(player_t *player, int slot);
void inventory_open_close(player_t *player);
void inventory_crafting_table_open_close(player_t *player);
void inventory_crafting_grid_craft(player_t *player);
void inventory_clear_crafting_grid(player_t *player);

bool player_can_break_block(int block_id, tool_type_t tool, int tool_tier);
float player_get_break_speed(const player_t *player, int block_id, tool_type_t tool, int tool_tier);
int player_get_item_in_hand(const player_t *player);
void player_swing_hand(player_t *player);

#define INV_SLOT_HOTBAR_START 0
#define INV_SLOT_HOTBAR_END 8
#define INV_SLOT_MAIN_START 9
#define INV_SLOT_MAIN_END 35
#define INV_SLOT_CRAFTING_GRID_START 36
#define INV_SLOT_CRAFTING_GRID_END 39
#define INV_SLOT_CRAFTING_RESULT 40
#define INV_SLOT_CRAFTING_TABLE_START 41
#define INV_SLOT_CRAFTING_TABLE_END 49
#define INV_SLOT_CRAFTING_TABLE_RESULT 50

#endif