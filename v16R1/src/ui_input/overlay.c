/* GTK4: Full port — overlay with GL area. GTK3 preserved under #else. */
#include "../mpe_engine.h"
#include "../core/mpe_loader.h"
#include "../ecosystem/potatoworld/render/potatoworld_hud.h"
#include "overlay.h"
#include "object_spawner.h"
#include "resize_panel.h" /* SANDBOX S4a: per-frame slider/selection sync */
#include "mig_editor.h"   /* MIG WP4 4.4: spec editor panel sync */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
static GtkWidget *debug_information_label = NULL;
static GtkWidget *crosshair_label = NULL;
static GtkWidget *menu_label = NULL;
static GtkWidget *spawner_menu_label = NULL;
static GtkWidget *velocity_menu_label = NULL;
static GtkWidget *object_menu_label = NULL;
static GtkWidget *config_menu_label = NULL;
/* PotatoWorld HUD (original-game overlay, restored): crosshair emphasis,
 * hearts/hunger rows and the 9-slot hotbar. Widgets are created hidden;
 * the bundle snapshot (resolved per frame by name) decides visibility,
 * so the sandbox HUD is unchanged when no view is active. */
static GtkWidget *pw_hearts_box = NULL;
static GtkWidget *pw_hearts_labels[10] = {NULL};
static GtkWidget *pw_hunger_box = NULL;
static GtkWidget *pw_hunger_labels[10] = {NULL};
static GtkWidget *pw_hotbar_box = NULL;
static GtkWidget *pw_hotbar_labels[9] = {NULL};
static GtkWidget *pw_held_label = NULL;
static bool pw_hud_was_active = false;
extern input_status main_inputs;
extern camera main_camera_fov;
extern int selected_object;
static void overlay_append_overflow_text (char *buffer, size_t buffer_size);
static void overlay_append_stats_text (char *buffer, size_t buffer_size);
static bool overlay_has_valid_selection (void);
static void overlay_append_overflow_text (char *buffer, size_t buffer_size) {
    int node_overflow_count = broadphase_get_node_overflow_count (physics_world_get_primary ());
    int pair_overflow_count = broadphase_get_pair_overflow_count (physics_world_get_primary ());
    int large_clamp_count = broadphase_get_large_object_clamp_count (physics_world_get_primary ());
    if (large_clamp_count > 0) {
        size_t l = strlen (buffer);
        if (l < buffer_size)
            snprintf (buffer + l, buffer_size - l, " | BP large clamps:%d", large_clamp_count);
    } int dedupe_overflow_count = broadphase_get_pair_dedupe_overflow_count (physics_world_get_primary ());
    if (dedupe_overflow_count > 0) {
        size_t l = strlen (buffer);
        if (l < buffer_size)
            snprintf (buffer + l, buffer_size - l, " | BP dedupe overflow:%d", dedupe_overflow_count);
    }
    if (debug_last_manifold_overflow_count > 0) {
        size_t l = strlen (buffer);
        if (l < buffer_size)
            snprintf (buffer + l, buffer_size - l, " | Manifold overflow:%d", debug_last_manifold_overflow_count);
    }
    /* MIG WP2.6 2.6.6a: hull-spawn refusals are invisible to a GUI user
     * (the event log is terminal-only), so the HUD carries the count. */
    if (spawner_hull_refusal_count > 0) {
        size_t l = strlen (buffer);
        if (l < buffer_size)
            snprintf (buffer + l, buffer_size - l, " | HullRef:%lu", spawner_hull_refusal_count);
    }
    /* MIG WP4 4.6p: spec-spawn refusals, the same discipline. */
    if (spawner_spec_refusal_count > 0) {
        size_t l = strlen (buffer);
        if (l < buffer_size)
            snprintf (buffer + l, buffer_size - l, " | SpecRef:%lu", spawner_spec_refusal_count);
    }
    if ((node_overflow_count > 0) || (pair_overflow_count > 0)) {
        size_t l = strlen (buffer);
        if (l < buffer_size)
            snprintf (buffer + l, buffer_size - l, " | BP overflow N:%d P:%d", node_overflow_count,
                      pair_overflow_count);
    }
}
static bool overlay_has_valid_selection (void) {return (selected_object >= 0) && (selected_object < (physics_world_get_primary () -> body_count));}
GtkWidget *overlay_initialise (GtkWidget *gl_drawing_area_widget) {
    GtkWidget *ui_overlay_container = gtk_overlay_new ();
    gtk_widget_set_hexpand (ui_overlay_container, TRUE);
    gtk_widget_set_vexpand (ui_overlay_container, TRUE);
    gtk_widget_set_hexpand (gl_drawing_area_widget, TRUE);
    gtk_widget_set_vexpand (gl_drawing_area_widget, TRUE);
    gtk_overlay_set_child (GTK_OVERLAY (ui_overlay_container), gl_drawing_area_widget);
    debug_information_label = gtk_label_new ("");
    /* Overlay labels must never intercept clicks — the GL-area
     * GtkGestureClick owns button events. In GTK4 an overlay child
     * with can-target=TRUE eats the press before it reaches the
     * GL area (selection/mouse-lock silently stops working). */
    gtk_widget_set_can_target (debug_information_label, FALSE);
    {
        char version_header [64];
        snprintf (version_header, sizeof (version_header), "- Miniature Physics Engine %s -", a3_version_string);
        gtk_label_set_text (GTK_LABEL (debug_information_label), version_header);
    } gtk_widget_set_halign (debug_information_label, GTK_ALIGN_START);
    gtk_widget_set_valign (debug_information_label, GTK_ALIGN_START);
    gtk_overlay_add_overlay (GTK_OVERLAY (ui_overlay_container), debug_information_label);
    crosshair_label = gtk_label_new ("+");
    gtk_widget_set_can_target (crosshair_label, FALSE);
    gtk_widget_set_halign (crosshair_label, GTK_ALIGN_CENTER);
    gtk_widget_set_valign (crosshair_label, GTK_ALIGN_CENTER);
    gtk_overlay_add_overlay (GTK_OVERLAY (ui_overlay_container), crosshair_label);
    menu_label = gtk_label_new ("");
    gtk_widget_set_can_target (menu_label, FALSE);
    gtk_widget_set_halign (menu_label, GTK_ALIGN_CENTER);
    gtk_widget_set_valign (menu_label, GTK_ALIGN_CENTER);
    gtk_overlay_add_overlay (GTK_OVERLAY (ui_overlay_container), menu_label);
    spawner_menu_label = gtk_label_new ("");
    gtk_widget_set_can_target (spawner_menu_label, FALSE);
    gtk_widget_set_halign (spawner_menu_label, GTK_ALIGN_CENTER);
    gtk_widget_set_valign (spawner_menu_label, GTK_ALIGN_CENTER);
    gtk_overlay_add_overlay (GTK_OVERLAY (ui_overlay_container), spawner_menu_label);
    velocity_menu_label = gtk_label_new ("");
    gtk_widget_set_can_target (velocity_menu_label, FALSE);
    gtk_widget_set_halign (velocity_menu_label, GTK_ALIGN_CENTER);
    gtk_widget_set_valign (velocity_menu_label, GTK_ALIGN_CENTER);
    gtk_overlay_add_overlay (GTK_OVERLAY (ui_overlay_container), velocity_menu_label);
    object_menu_label = gtk_label_new ("");
    gtk_widget_set_can_target (object_menu_label, FALSE);
    gtk_widget_set_halign (object_menu_label, GTK_ALIGN_CENTER);
    gtk_widget_set_valign (object_menu_label, GTK_ALIGN_CENTER);
    gtk_overlay_add_overlay (GTK_OVERLAY (ui_overlay_container), object_menu_label);
    config_menu_label = gtk_label_new ("");
    gtk_widget_set_can_target (config_menu_label, FALSE);
    gtk_widget_set_halign (config_menu_label, GTK_ALIGN_CENTER);
    gtk_widget_set_valign (config_menu_label, GTK_ALIGN_CENTER);
    gtk_overlay_add_overlay (GTK_OVERLAY (ui_overlay_container), config_menu_label);
    /* PotatoWorld HUD widgets (hidden until the bundle snapshot reports an
     * active first-person view). Layout mirrors the original game:
     * hearts top-left under the debug label, hunger below them, held-item
     * label above the bottom-center hotbar. Every widget is
     * can-target=FALSE like the labels above, so clicks still reach the
     * GL area's gesture controller. */
    pw_hearts_box = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 2);
    gtk_widget_set_can_target (pw_hearts_box, FALSE);
    gtk_widget_set_halign (pw_hearts_box, GTK_ALIGN_START);
    gtk_widget_set_valign (pw_hearts_box, GTK_ALIGN_START);
    gtk_widget_set_margin_top (pw_hearts_box, 28);
    gtk_widget_set_margin_start (pw_hearts_box, 6);
    for (int i = 0; i < 10; i++) {
        pw_hearts_labels[i] = gtk_label_new ("♥");
        gtk_widget_set_can_target (pw_hearts_labels[i], FALSE);
        gtk_box_append (GTK_BOX (pw_hearts_box), pw_hearts_labels[i]);
    }
    gtk_overlay_add_overlay (GTK_OVERLAY (ui_overlay_container), pw_hearts_box);
    pw_hunger_box = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 2);
    gtk_widget_set_can_target (pw_hunger_box, FALSE);
    gtk_widget_set_halign (pw_hunger_box, GTK_ALIGN_START);
    gtk_widget_set_valign (pw_hunger_box, GTK_ALIGN_START);
    gtk_widget_set_margin_top (pw_hunger_box, 52);
    gtk_widget_set_margin_start (pw_hunger_box, 6);
    for (int i = 0; i < 10; i++) {
        pw_hunger_labels[i] = gtk_label_new ("🍗");
        gtk_widget_set_can_target (pw_hunger_labels[i], FALSE);
        gtk_box_append (GTK_BOX (pw_hunger_box), pw_hunger_labels[i]);
    }
    gtk_overlay_add_overlay (GTK_OVERLAY (ui_overlay_container), pw_hunger_box);
    pw_held_label = gtk_label_new ("");
    gtk_widget_set_can_target (pw_held_label, FALSE);
    gtk_widget_set_halign (pw_held_label, GTK_ALIGN_CENTER);
    gtk_widget_set_valign (pw_held_label, GTK_ALIGN_END);
    gtk_widget_set_margin_bottom (pw_held_label, 62);
    gtk_overlay_add_overlay (GTK_OVERLAY (ui_overlay_container), pw_held_label);
    pw_hotbar_box = gtk_box_new (GTK_ORIENTATION_HORIZONTAL, 4);
    gtk_widget_set_can_target (pw_hotbar_box, FALSE);
    gtk_widget_set_halign (pw_hotbar_box, GTK_ALIGN_CENTER);
    gtk_widget_set_valign (pw_hotbar_box, GTK_ALIGN_END);
    gtk_widget_set_margin_bottom (pw_hotbar_box, 8);
    for (int i = 0; i < 9; i++) {
        GtkWidget *lbl = gtk_label_new (" ");
        gtk_widget_set_can_target (lbl, FALSE);
        gtk_label_set_justify (GTK_LABEL (lbl), GTK_JUSTIFY_CENTER);
        gtk_widget_set_size_request (lbl, 58, 44);
        gtk_box_append (GTK_BOX (pw_hotbar_box), lbl);
        pw_hotbar_labels[i] = lbl;
    }
    gtk_overlay_add_overlay (GTK_OVERLAY (ui_overlay_container), pw_hotbar_box);
    gtk_widget_set_visible (pw_hearts_box, FALSE);
    gtk_widget_set_visible (pw_hunger_box, FALSE);
    gtk_widget_set_visible (pw_held_label, FALSE);
    gtk_widget_set_visible (pw_hotbar_box, FALSE);
    return ui_overlay_container;
}
static void overlay_append_stats_text (char *buffer, size_t buffer_size) {
    size_t l = strlen (buffer);
    if (l < buffer_size) {
        snprintf (buffer + l, buffer_size - l, " | Obj:%d Pairs:%d Manifolds:%d Cache H:%d M:%d",
                  debug_last_object_count, debug_last_broadphase_pair_count, debug_last_manifold_count,
                  contact_cache_get_hits (physics_world_get_primary ()),
                  contact_cache_get_misses (physics_world_get_primary ()));
        if (long_run_validation_active) {
            size_t ll = strlen (buffer);
            if (ll < buffer_size)
                snprintf (buffer + ll, buffer_size - ll, " | LR:%ds", long_run_validation_ticks_remaining / 60);
        } size_t sl = strlen (buffer);
        if (sl < buffer_size)
            snprintf (buffer + sl, buffer_size - sl, " | Sleep:%d", debug_last_sleeping_object_count);
    }
}
typedef int (*pw_hud_snapshot_fn) (mpe_world_t *world, potatoworld_hud_t *out);

static void overlay_potatoworld_hud_set_visible (bool visible) {
    if (pw_hearts_box) { gtk_widget_set_visible (pw_hearts_box, visible); }
    if (pw_hunger_box) { gtk_widget_set_visible (pw_hunger_box, visible); }
    if (pw_held_label) { gtk_widget_set_visible (pw_held_label, visible); }
    if (pw_hotbar_box) { gtk_widget_set_visible (pw_hotbar_box, visible); }
}

/* Restored original-game HUD, fed by the bundle snapshot (resolved per
 * call by ecosystem name, never cached across dlopen/dlclose — same
 * pattern as the module-config menu). Hidden unless the PotatoWorld
 * first-person view is active on the primary world. */
static void overlay_potatoworld_hud_update (void) {
    pw_hud_snapshot_fn fn =
        (pw_hud_snapshot_fn) mpe_loader_symbol ("potatoworld", "potatoworld_hud_snapshot");
    potatoworld_hud_t snap;
    bool active = fn && fn (physics_world_get_primary (), &snap) == 1;
    if (!active) {
        overlay_potatoworld_hud_set_visible (false);
        if (pw_hud_was_active && crosshair_label) {
            gtk_label_set_text (GTK_LABEL (crosshair_label), "+");
            pw_hud_was_active = false;
        } return;
    }
    const bool creative = (snap.game_mode == 1);
    float per_heart = snap.max_health > 0.0f ? snap.max_health / 10.0f : 2.0f;
    if (per_heart <= 0.0f) { per_heart = 2.0f; }
    float per_food = snap.max_hunger > 0.0f ? snap.max_hunger / 10.0f : 2.0f;
    if (per_food <= 0.0f) { per_food = 2.0f; }
    for (int i = 0; i < 10; i++) {
        const char *markup;
        float h = snap.health - (float) i * per_heart;
        if (creative) {
            markup = "<span foreground='#64b5f6' size='large'>♥</span>";
        } else if (h >= per_heart) {
            markup = "<span foreground='#e53935' size='large'>♥</span>";
        } else if (h >= per_heart * 0.5f) {
            markup = "<span foreground='#ff8a80' size='large'>♥</span>";
        } else if (snap.health > 0.0f) {
            markup = "<span foreground='#424242' size='large'>♡</span>";
        } else {
            markup = "<span foreground='#212121' size='large'>♡</span>";
        }
        if (pw_hearts_labels[i]) { gtk_label_set_markup (GTK_LABEL (pw_hearts_labels[i]), markup); }
    }
    for (int i = 0; i < 10; i++) {
        const char *markup;
        float h = snap.hunger - (float) i * per_food;
        if (creative) {
            markup = "<span foreground='#2e2e2e' size='large'>·</span>";
        } else if (h >= per_food) {
            markup = "<span foreground='#8d6e63' size='large'>🍖</span>";
        } else if (h >= per_food * 0.5f) {
            markup = "<span foreground='#bcaaa4' size='large'>🍖</span>";
        } else {
            markup = "<span foreground='#424242' size='large'>♡</span>";
        }
        if (pw_hunger_labels[i]) { gtk_label_set_markup (GTK_LABEL (pw_hunger_labels[i]), markup); }
    }
    for (int i = 0; i < 9; i++) {
        if (!pw_hotbar_labels[i]) { continue; }
        const potatoworld_hud_slot_t *slot = &snap.slots[i];
        const char *bg = (i == snap.selected_slot) ? "#ffd54f" : "#3e2723";
        char markup [192];
        if (slot->count > 0) {
            snprintf (markup, sizeof (markup),
                      "<span background='%s' foreground='white'><b>%s</b> %s x%d</span>",
                      bg, slot->icon ? slot->icon : " ", slot->name ? slot->name : "?", slot->count);
        } else {
            snprintf (markup, sizeof (markup), "<span background='%s'>   </span>", bg);
        }
        gtk_label_set_markup (GTK_LABEL (pw_hotbar_labels[i]), markup);
    }
    if (pw_held_label) {
        char buf [256];
        int len = snprintf (buf, sizeof (buf), "<b>Holding:</b> %s", snap.held_name ? snap.held_name : "?");
        if (len < 0) { len = 0; }
        if (snap.held_count > 0 && len < (int) sizeof (buf)) {
            len += snprintf (buf + len, sizeof (buf) - (size_t) len, " x%d", snap.held_count);
        }
        if (snap.target_name && snap.target_name[0] && len < (int) sizeof (buf)) {
            len += snprintf (buf + len, sizeof (buf) - (size_t) len, " | <b>Aiming:</b> %s", snap.target_name);
        }
        if (snap.break_progress >= 0.0f && len < (int) sizeof (buf)) {
            snprintf (buf + len, sizeof (buf) - (size_t) len, " (Breaking %.0f%%)",
                      (double) (snap.break_progress * 100.0f));
        }
        gtk_label_set_markup (GTK_LABEL (pw_held_label), buf);
    }
    overlay_potatoworld_hud_set_visible (true);
    if (!pw_hud_was_active && crosshair_label) {
        gtk_label_set_markup (GTK_LABEL (crosshair_label), "<b><span size='large'>+</span></b>");
        pw_hud_was_active = true;
    }
}
void overlay_update (void) {
    resize_panel_sync (); /* SANDBOX S4a: follow selection changes every frame */
    mig_editor_sync ();   /* MIG WP4 4.4: keep the spec editor in sync */
    overlay_potatoworld_hud_update (); /* restored original-game HUD (bundle-fed) */
    float adj = g_cfg.ui.change_rate_game;
    if (menu_label) {
        if (main_inputs.is_menu_open) {
            char buf [512];
            snprintf (buf, sizeof (buf),
                      "-- Scene Menu --\nObjects: %d | Joints: %d\n\n1: Save Scene\n2: Load Scene\n3: Clear Scene\n4: "
                      "Save Config\n5: Reset Config\n6: Exit\n7: Keybinds: %s",
                      (physics_world_get_primary () -> body_count), (physics_world_get_primary () -> spring_joint_count),
                      main_inputs.ecosystem_keybinds_active ? "Ecosystem (module pack)"
                                                            : "Engine");
            gtk_label_set_text (GTK_LABEL (menu_label), buf);
            gtk_widget_set_visible (menu_label, TRUE);
        } else
        gtk_widget_set_visible (menu_label, FALSE);
    }
    if (spawner_menu_label) {
        if (main_inputs.spawner_menu_level == 0)
            gtk_widget_set_visible (spawner_menu_label, FALSE);
        else {
            char buf [512];
            if (main_inputs.spawner_menu_level == 1) {
                snprintf (buf, sizeof (buf),
                          "-- Spawner Menu --\n1: Sphere\n2: Cube\n3: Current Type: %s\n4: Cylinder\n5: Hull Settings",
                          term_spawn_type_name ());
            } else if (main_inputs.spawner_menu_level == 2)
                snprintf (buf, sizeof (buf), "-- Sphere Settings --\n1: Mass\n2: Radius");
            else if (main_inputs.spawner_menu_level == 3)
                snprintf (buf, sizeof (buf),
                          "-- Mass Settings --\nCurrent Mass: %.2f kg\n\nValue dialog active (step %.2f)",
                          g_cfg.spawner.mass, adj);
            else if (main_inputs.spawner_menu_level == 4)
                snprintf (buf, sizeof (buf),
                          "-- Radius Settings --\nCurrent Radius: %.2f m\n\nValue dialog active (step %.2f)",
                          g_cfg.spawner.radius, adj);
            else if (main_inputs.spawner_menu_level == 5)
                snprintf (buf, sizeof (buf), "-- Cube Settings --\n1: Mass\n2: Size");
            else if (main_inputs.spawner_menu_level == 6)
                snprintf (buf, sizeof (buf),
                          "-- Cube Mass --\nCurrent Mass: %.2f kg\n\nValue dialog active (step %.2f)",
                          g_cfg.spawner.cube_mass, adj);
            else if (main_inputs.spawner_menu_level == 7)
                snprintf (buf, sizeof (buf), "-- Cube Size --\nCurrent Size: %.2f m\n\nValue dialog active (step %.2f)",
                          g_cfg.spawner.cube_extent, adj);
            else if (main_inputs.spawner_menu_level == 8)
                snprintf (buf, sizeof (buf),
                          "-- Toggle Spawn Type --\nCurrent: %s\n\nUp/Down: Cycle\nEnter: Save and Close",
                          term_spawn_type_name ());
            else if (main_inputs.spawner_menu_level == 9)
                snprintf (buf, sizeof (buf), "-- Cylinder Settings --\n1: Mass\n2: Radius\n3: Half-Length\nEnter: Close");
            else if (main_inputs.spawner_menu_level == 10)
                snprintf (buf, sizeof (buf),
                          "-- Cylinder Mass --\nCurrent Mass: %.2f kg\n\nValue dialog active (step %.2f)",
                          g_cfg.spawner.cyl_mass, adj);
            else if (main_inputs.spawner_menu_level == 11)
                snprintf (buf, sizeof (buf),
                          "-- Cylinder Radius --\nCurrent Radius: %.2f m\n\nValue dialog active (step %.2f)",
                          g_cfg.spawner.cyl_radius, adj);
            else if (main_inputs.spawner_menu_level == 12)
                snprintf (buf, sizeof (buf),
                          "-- Cylinder Half-Length --\nCurrent: %.2f m\n\nValue dialog active (step %.2f)",
                          g_cfg.spawner.cyl_half_length, adj);
            /* MIG WP2.6 spawn-menu: the hull dial screens (shared by all
             * five catalog kinds). 4 toggles composite.hull in place —
             * the GUI config menu has no Composite page to reach it
             * through. */
            else if (main_inputs.spawner_menu_level == 13)
                snprintf (buf, sizeof (buf),
                          "-- Hull Settings --\n1: Mass\n2: Size (s)\n3: Height (h)\n4: Hull Contacts: %s\n5: Ell Height (h_ell)\nEnter: Close",
                          g_cfg.composite.hull ? "ON" : "OFF");
            else if (main_inputs.spawner_menu_level == 14)
                snprintf (buf, sizeof (buf),
                          "-- Hull Mass --\nCurrent Mass: %.2f kg\n\nValue dialog active (step %.2f)",
                          g_cfg.spawner.hull_mass, adj);
            else if (main_inputs.spawner_menu_level == 15)
                snprintf (buf, sizeof (buf),
                          "-- Hull Size (s) --\nCurrent: %.2f m\n\nValue dialog active (step %.2f)",
                          g_cfg.spawner.hull_size, adj);
            else if (main_inputs.spawner_menu_level == 16)
                snprintf (buf, sizeof (buf),
                          "-- Hull Height (h) --\nCurrent: %.2f m\n\nValue dialog active (step %.2f)",
                          g_cfg.spawner.hull_height, adj);
            /* MIG WP4 4.6s: the ell's own polar diameter screen. */
            else if (main_inputs.spawner_menu_level == 17)
                snprintf (buf, sizeof (buf),
                          "-- Ell Height (h_ell) --\nCurrent: %.2f m\n\nValue dialog active (step %.2f)",
                          g_cfg.spawner.ell_height, adj);
            else
            buf [0] = 0;
            gtk_label_set_text (GTK_LABEL (spawner_menu_label), buf);
            gtk_widget_set_visible (spawner_menu_label, TRUE);
        }
    }
    if (velocity_menu_label) {
        if (main_inputs.velocity_menu_level == 0)
            gtk_widget_set_visible (velocity_menu_label, FALSE);
        else {
            char buf [512];
            if (main_inputs.velocity_menu_level == 1)
                snprintf (buf, sizeof (buf), "-- User Mechanics --\n1: Spawning\n2: Viewpoint\n3: World Modification");
            else if (main_inputs.velocity_menu_level == 2)
                snprintf (buf, sizeof (buf), "-- Spawning Mechanics --\n1: Launch Velocity\n2: Object Friction");
            else if (main_inputs.velocity_menu_level == 3)
                snprintf (buf, sizeof (buf),
                          "-- Launch Velocity --\nCurrent: %.2f m/s\n\nValue dialog active (step %.2f)",
                          g_cfg.spawner.speed, adj);
            else if (main_inputs.velocity_menu_level == 4)
                snprintf (buf, sizeof (buf),
                          "-- Object Friction --\nStatic (u_s): %.2f | Kinetic (u_k): %.2f\n\nValue dialog active "
                          "(step %.2f)",
                          g_cfg.spawner.friction_s, g_cfg.spawner.friction_k, adj);
            else if (main_inputs.velocity_menu_level == 10)
                snprintf (buf, sizeof (buf), "-- Viewpoint Settings --\n1: Movement Speed\n2: Character Jump Height");
            else if (main_inputs.velocity_menu_level == 11)
                snprintf (buf, sizeof (buf),
                          "-- Movement Speed --\nCurrent: %.2f m/s\n\nValue dialog active (step %.2f)",
                          main_camera_fov.movement_speed, adj);
            else if (main_inputs.velocity_menu_level == 12)
                snprintf (buf, sizeof (buf), "-- Jump Height --\nCurrent: %.2f m\n\nValue dialog active (step %.2f)",
                          g_cfg.camera.jump_height, adj);
            else if (main_inputs.velocity_menu_level == 20)
                snprintf (buf, sizeof (buf),
                          "-- World Modification --\n1: Gravity\n2: Air Resistance\n3: Surface Friction\n4: Rolling "
                          "Resistance\n5: Solver Iterations");
            else if (main_inputs.velocity_menu_level == 21)
                snprintf (buf, sizeof (buf),
                          "-- World Gravity --\nCurrent: %.2f m/s^2\n\nValue dialog active (step %.2f)",
                          g_cfg.world.gravity, adj);
            else if (main_inputs.velocity_menu_level == 22)
                snprintf (buf, sizeof (buf),
                          "-- Air Resistance (Drag) --\nCurrent Coeff: %.2f\n\nValue dialog active (step %.2f)",
                          g_cfg.world.drag, adj * 0.01f);
            else if (main_inputs.velocity_menu_level == 23)
                snprintf (buf, sizeof (buf),
                          "-- Surface Friction (Floor) --\nStatic (u_s): %.2f | Kinetic (u_k): %.2f\n\nValue dialog "
                          "active (step %.2f)",
                          g_cfg.world.floor_friction_s, g_cfg.world.floor_friction_k, adj);
            else if (main_inputs.velocity_menu_level == 24)
                snprintf (buf, sizeof (buf),
                          "-- Rolling Resistance --\nCurrent Coeff: %.3f\n\nValue dialog active (step %.2f)",
                          g_cfg.world.rolling_resistance_coeff, adj);
            else if (main_inputs.velocity_menu_level == 25)
                snprintf (buf, sizeof (buf),
                          "-- Solver Iterations --\nCurrent: %d passes/tick\n\nValue dialog active (step %.2f)",
                          g_cfg.timestep.solver_iterations, adj);
            else
            buf [0] = 0;
            gtk_label_set_text (GTK_LABEL (velocity_menu_label), buf);
            gtk_widget_set_visible (velocity_menu_label, TRUE);
        }
    }
    if (object_menu_label) {
        if ((main_inputs.object_menu_level == 0) || (selected_object < 0) ||
            (selected_object >= (physics_world_get_primary () -> body_count))) {
            if (!overlay_has_valid_selection ())
                main_inputs.object_menu_level = 0;
            gtk_widget_set_visible (object_menu_label, FALSE);
        } else {
            char buf [512];
            rigidbody *t = &(physics_world_get_primary () -> bodies) [selected_object];
            if (main_inputs.object_menu_level == 1) {
                const char *tn = t -> type == object_sphere ? "Sphere" : t -> type == object_cylinder ? "Cylinder" : "Cube";
                const char *rl = t -> type == object_cube ? "Radius (N/A)" : "Radius";
                int len = snprintf (
                    buf, sizeof (buf),
                    "-- Object %d (%s) --\n1: Mass\n2: %s\n3: Friction\n4: Situation (static/kinematic/no-collide)\n5: Mark for Joint\n",
                    selected_object, tn, rl);
                if (main_inputs.marked_joint_object_index != -1 &&
                    main_inputs.marked_joint_object_index != selected_object)
                    snprintf (buf + len, sizeof (buf) - len, "6: Link Joint (from Obj %d)\n7: Colour Selection",
                              main_inputs.marked_joint_object_index);
                else
                snprintf (buf + len, sizeof (buf) - len, "6: Colour Selection");
            } else if (main_inputs.object_menu_level == 2)
                snprintf (buf, sizeof (buf),
                          "-- Mass Adjustment --\nCurrent: %.2f kg\n\nValue dialog active (step %.2f)", t -> mass, adj);
            else if (main_inputs.object_menu_level == 3)
                snprintf (buf, sizeof (buf),
                          "-- Radius Adjustment --\nCurrent: %.2f m\n\nValue dialog active (step %.2f)", t -> radius,
                          adj);
            else if (main_inputs.object_menu_level == 4)
                snprintf (buf, sizeof (buf),
                          "-- Friction Adjustment --\nStatic (u_s): %.2f | Kinetic (u_k): %.2f\n\nValue dialog active "
                          "(step %.2f)",
                          t -> friction_static, t -> friction_kinetic, adj);
            else if (main_inputs.object_menu_level == 5) {
                /* SANDBOX S2: the Situation screen. The status bar keeps
                 * showing static/dynamic; this screen is the full truth
                 * (static, kinematic, no-collide — plus sleeping as an
                 * emergent display). */
                snprintf (buf, sizeof (buf),
                          "-- Situation --\n%s Static (immovable): %s\n%s Kinematic: %s\n%s No-collide: %s\n  Sleeping: %s (emergent)\n\nUp/Down: select   Enter: toggle   E: close",
                          main_inputs.situation_cursor == 0 ? ">" : " ",
                          t -> static_state ? "YES" : "NO",
                          main_inputs.situation_cursor == 1 ? ">" : " ",
                          t -> kinematic ? "YES" : "NO",
                          main_inputs.situation_cursor == 2 ? ">" : " ",
                          t -> no_collide ? "YES" : "NO",
                          t -> is_sleeping ? "YES" : "NO");
            } else if (main_inputs.object_menu_level == 8)
                snprintf (buf, sizeof (buf),
                          "-- Preset Colours --\n1: Red\n2: Green\n3: Blue\n4: Orange\n5: Cyan\n6: Magenta\n7: "
                          "Yellow\n8: White");
            else
            buf [0] = 0;
            gtk_label_set_text (GTK_LABEL (object_menu_label), buf);
            gtk_widget_set_visible (object_menu_label, TRUE);
        }
        if (config_menu_label) {
            /* The two numeric menus are mutually exclusive in the input
             * layer; one centered label renders whichever is open. */
            if (module_config_menu_is_open ()) {
                char cb [2048];
                module_config_menu_render (cb, sizeof (cb));
                gtk_label_set_text (GTK_LABEL (config_menu_label), cb);
                gtk_widget_set_visible (config_menu_label, TRUE);
            } else if (config_menu_is_open ()) {
                char cb [2048];
                config_menu_render (cb, sizeof (cb));
                gtk_label_set_text (GTK_LABEL (config_menu_label), cb);
                gtk_widget_set_visible (config_menu_label, TRUE);
            } else
            gtk_widget_set_visible (config_menu_label, FALSE);
        }
    }
    if (!debug_information_label)
        return;
    char ibuf [1024];
    char mode [48];
    /* SANDBOX S1: the frozen state rides the mode badge so it is visible
     * in both the selected and no-selection status bars. */
    snprintf (mode, sizeof (mode), "%s%s", main_inputs.is_debug_mode_active ? "DEBUG MODE" : "GAME MODE",
              physics_is_halted () ? " | FROZEN (P resume, O step)" : "");
    if ((selected_object < 0) || (selected_object >= (physics_world_get_primary () -> body_count))) {
        const char *st = main_inputs.current_spawn_type == 0 ? "sphere"
        : main_inputs.current_spawn_type == 1 ? "cube"
        : "cylinder";
        snprintf (ibuf, sizeof (ibuf), "[%s] | No object selected | Enter: spawn %s | R-Click: select | P: freeze | 0: Toggle Mode",
                  mode, st);
        overlay_append_stats_text (ibuf, sizeof (ibuf));
        overlay_append_overflow_text (ibuf, sizeof (ibuf));
        gtk_label_set_text (GTK_LABEL (debug_information_label), ibuf);
        return;
    } rigidbody *rb = &(physics_world_get_primary () -> bodies) [selected_object];
    float spd = vector3_length (rb -> velocity);
    const char *ot = rb -> type == object_sphere ? "Sphere" : rb -> type == object_cylinder ? "Cylinder" : "Cube";
    const char *stt = rb -> static_state ? "(Static)" : rb -> kinematic ? "(Kinematic)"
                    : rb -> no_collide ? "(Dynamic, no-collide)" : "(Dynamic)";
    snprintf (ibuf, sizeof (ibuf),
              "[%s] | %s [%d] %s | Pos: (%.1f, %.1f, %.1f) | Speed: %.2f | E: Menu | F: Impulse | M-Click: remove",
              mode, ot, selected_object, stt, rb -> position.x, rb -> position.y, rb -> position.z, spd);
    overlay_append_stats_text (ibuf, sizeof (ibuf));
    overlay_append_overflow_text (ibuf, sizeof (ibuf));
    gtk_label_set_text (GTK_LABEL (debug_information_label), ibuf);
}
