/* PotatoWorld HUD snapshot — data for the engine overlay HUD.
 *
 * The original standalone game drew its HUD (crosshair, hearts, hunger,
 * 9-slot hotbar showing the held thing) in its own overlay.c. In the
 * engine, widgets belong to the engine overlay; the bundle only supplies
 * numbers/strings through this snapshot. The engine resolves
 * potatoworld_hud_snapshot by name at call time (no cached pointers
 * across dlopen/dlclose) and hides the HUD whenever it returns 0.
 * String pointers reference registry/display literals owned by the
 * bundle/core — valid while the bundle stays loaded. */

#ifndef potatoworld_hud_h
#define potatoworld_hud_h

#include "core/mpe_module.h"

typedef struct {
    const char *name;  /* item display name, "" when empty */
    const char *icon;  /* glyph/emoji literal for the slot */
    int count;         /* stack count, 0 when empty */
    int block_id;      /* placeable block id, -1 when not placeable */
} potatoworld_hud_slot_t;

typedef struct {
    float health, max_health;
    float hunger, max_hunger;
    int game_mode; /* player_t game_mode_t: 0 survival, 1 creative, ... */
    int selected_slot; /* 0..8 hotbar index */
    int selected_block;
    const char *selected_block_name;
    const char *held_name; /* hand item name, else selected block name */
    int held_count;        /* hand stack count, 0 when none */
    const char *target_name; /* aimed-at block name, "" when aiming at air */
    float break_progress; /* -1 = not breaking, else 0..1 */
    potatoworld_hud_slot_t slots[9];
} potatoworld_hud_t;

/* Fill *out when the first-person view is active for `world`.
 * Returns 1 when filled, 0 when inactive/absent (HUD hidden). */
int potatoworld_hud_snapshot (mpe_world_t *world, potatoworld_hud_t *out);

#endif
