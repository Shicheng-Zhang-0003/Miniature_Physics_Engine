/* MIG WP8: thin GTK/input wrapper around cad/cad_menu_logic.h.
 *
 * All action semantics, key binding and status text live in the headless
 * logic brick; this file only converts GDK keysyms, owns the level in
 * main_inputs.cad_menu_level, and publishes one-line status events. There
 * is no per-frame printf and no second copy of the CAD design.
 */
#ifndef cad_menus_h
#define cad_menus_h

#include <stdbool.h>
#include "../cad/cad_menu_logic.h"

/* Enter a CAD menu page (0 = close). Refuses to open when the CAD window
 * is not active — the menus edit the window's design, never a private one.
 * Returns true when the level actually changed. */
bool cad_menus_set_level (int level);

/* True when a key was consumed by an open CAD menu. */
bool cad_menus_key_press (int keyval);

/* Apply one headless action to the CAD window's design from GUI buttons
 * as well as menu keys. Publishes ONE status event, updates the status
 * line/panels and syncs the camera only for view/ortho actions. */
bool cad_menus_apply_action (cad_menu_action action);

#endif /* cad_menus_h */
